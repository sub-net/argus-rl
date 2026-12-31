//! Pan/Tilt (PTZ) hardware abstraction and board backends.
//!
//! Reference: `abi-spec/12-ptz-af-lighting.md` §1–§3, §6.2:
//! - [`PanTiltDriver`]: hardware-agnostic Pan/Tilt trait
//! - [`UartPtzMcu`]: Reolink UART PTZ MCU protocol (`115200 8N1`, `0xFF` + `+0x30`
//!   nibble-encoded `[opcode, payload, sum8]` + `0x0A`, mandatory `Hello -> GetInfo` handshake)
//! - [`Ms32006Ptz`]: Relmon MS32006 dual stepper driver on `/dev/i2c-2` (`0x10`) +
//!   `pwm5` 10 MHz reference clock + integrated IR-cut on reg `0x09`
//! - [`MockPanTilt`]: deterministic host mock for `--dry-run-mock` and `x86_64` tests

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::ircut::MAX_SAFE_PULSE_DURATION;
use crate::pwm::init_boot_pwm5;
use crate::{BoardError, BoardPaths, Result};

/// Motor axis bitmask: Pan (`bit 0`).
pub const PTZ_AXIS_PAN: u8 = 0x01;
/// Motor axis bitmask: Tilt (`bit 1`).
pub const PTZ_AXIS_TILT: u8 = 0x02;
/// Motor axis bitmask: Pan + Tilt (`bits 0..1`).
pub const PTZ_AXIS_BOTH: u8 = PTZ_AXIS_PAN | PTZ_AXIS_TILT;

/// Pan/Tilt step coordinate pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PtzPosition {
    pub pan: u16,
    pub tilt: u16,
}

/// Pan/Tilt axis busy flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PtzBusy {
    pub pan: bool,
    pub tilt: bool,
}

/// Pan directional control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanDir {
    Stop,
    Left,
    Right,
}

/// Tilt directional control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TiltDir {
    Stop,
    Up,
    Down,
}

/// Reported Pan/Tilt axis limits and capabilities.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PtzCapabilities {
    pub has_pan: bool,
    pub has_tilt: bool,
    pub pan_max: u16,
    pub tilt_max: u16,
    pub tilt_min: u16,
    pub pan_home: u16,
    pub tilt_home: u16,
    pub pan_single_step: u16,
    pub tilt_single_step: u16,
    pub firmware_version: Option<String>,
}

/// Hardware-agnostic Pan/Tilt controller trait (`12-ptz-af-lighting.md` §6.2).
pub trait PanTiltDriver {
    fn capabilities(&self) -> PtzCapabilities;
    fn position(&mut self) -> Result<PtzPosition>;
    fn is_busy(&mut self) -> Result<PtzBusy>;
    fn move_to(&mut self, pan: u16, tilt: u16, speed: u8) -> Result<()>;
    fn move_continuous(&mut self, pan_dir: PanDir, tilt_dir: TiltDir, speed: u8) -> Result<()>;
    fn stop(&mut self) -> Result<()>;
    fn home(&mut self) -> Result<()>;
}

impl<T: PanTiltDriver + ?Sized> PanTiltDriver for Box<T> {
    fn capabilities(&self) -> PtzCapabilities {
        (**self).capabilities()
    }

    fn position(&mut self) -> Result<PtzPosition> {
        (**self).position()
    }

    fn is_busy(&mut self) -> Result<PtzBusy> {
        (**self).is_busy()
    }

    fn move_to(&mut self, pan: u16, tilt: u16, speed: u8) -> Result<()> {
        (**self).move_to(pan, tilt, speed)
    }

    fn move_continuous(&mut self, pan_dir: PanDir, tilt_dir: TiltDir, speed: u8) -> Result<()> {
        (**self).move_continuous(pan_dir, tilt_dir, speed)
    }

    fn stop(&mut self) -> Result<()> {
        (**self).stop()
    }

    fn home(&mut self) -> Result<()> {
        (**self).home()
    }
}

// ============================================================================
// UART PTZ MCU Backend (`12-ptz-af-lighting.md` §3)
// ============================================================================

/// Wire start byte for UART PTZ MCU packets (`12` §3.2).
pub const UART_PTZ_START_BYTE: u8 = 0xFF;
/// Wire end byte (`'\n'`) for UART PTZ MCU packets (`12` §3.2).
pub const UART_PTZ_END_BYTE: u8 = 0x0A;
/// Maximum wire frame length (`12` §3.2).
pub const UART_PTZ_MAX_FRAME_LEN: usize = 256;
/// Maximum logical payload length fitting within `UART_PTZ_MAX_FRAME_LEN`.
pub const UART_PTZ_MAX_PAYLOAD_LEN: usize = (UART_PTZ_MAX_FRAME_LEN - 2) / 2 - 2;
/// Default preset/home move speed (`0x40` = 64, `12` §3.3).
pub const UART_PTZ_DEFAULT_SPEED: u8 = 0x40;

/// UART PTZ MCU command opcodes (`12-ptz-af-lighting.md` §3.3).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UartPtzOpcode {
    GetInfo = 0x00,
    Stop = 0x01,
    Replay = 0x02,
    Hello = 0x03,
    MoveTo = 0x04,
    SetPos = 0x05,
    GetPos = 0x06,
    GetState = 0x07,
    Test = 0x08,
    EnterUpdate = 0x09,
    Update = 0x0A,
    ExtPos = 0x0B,
}

/// Decoded 33-byte payload of `GetInfo` (`0x00`, `12` §3.3).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UartPtzInfo {
    pub version: String,
    pub motor_mask: u8,
    pub pan_single_step: u16,
    pub tilt_single_step: u16,
    pub pan_max_pos: u16,
    pub tilt_max_pos: u16,
}

impl UartPtzInfo {
    /// Parse the 33-byte `GetInfo` RX payload (`12` §3.3).
    pub fn from_payload(payload: &[u8]) -> Result<Self> {
        if payload.len() < 33 {
            return Err(BoardError::InvalidArgument(format!(
                "UART GetInfo payload too short: {} bytes (expected >= 33)",
                payload.len()
            )));
        }
        let ver_end = payload[..24].iter().position(|&b| b == 0).unwrap_or(24);
        let version = String::from_utf8_lossy(&payload[..ver_end])
            .trim()
            .to_owned();
        let motor_mask = payload[0x18];
        let pan_single_step = u16::from_le_bytes([payload[0x19], payload[0x1a]]);
        let tilt_single_step = u16::from_le_bytes([payload[0x1b], payload[0x1c]]);
        let pan_max_pos = u16::from_le_bytes([payload[0x1d], payload[0x1e]]);
        let tilt_max_pos = u16::from_le_bytes([payload[0x1f], payload[0x20]]);
        Ok(Self {
            version,
            motor_mask,
            pan_single_step,
            tilt_single_step,
            pan_max_pos,
            tilt_max_pos,
        })
    }
}

/// 8-bit unsigned sum checksum over `opcode` and `payload` (`12` §3.2).
pub fn uart_checksum(opcode: u8, payload: &[u8]) -> u8 {
    payload.iter().fold(opcode, |acc, &b| acc.wrapping_add(b))
}

/// Encode `[opcode, payload..., checksum]` into a `0xFF .. (+0x30 nibbles) .. 0x0A` wire frame.
pub fn encode_uart_frame(opcode: u8, payload: &[u8]) -> Result<Vec<u8>> {
    if payload.len() > UART_PTZ_MAX_PAYLOAD_LEN {
        return Err(BoardError::InvalidArgument(format!(
            "UART PTZ payload {} bytes exceeds max {}",
            payload.len(),
            UART_PTZ_MAX_PAYLOAD_LEN
        )));
    }
    let csum = uart_checksum(opcode, payload);
    let mut out = Vec::with_capacity(2 + 2 * (payload.len() + 2));
    out.push(UART_PTZ_START_BYTE);
    push_nibble_byte(&mut out, opcode);
    for &b in payload {
        push_nibble_byte(&mut out, b);
    }
    push_nibble_byte(&mut out, csum);
    out.push(UART_PTZ_END_BYTE);
    Ok(out)
}

/// Decode and checksum-verify a complete `0xFF .. 0x0A` wire frame (`12` §3.2).
///
/// Strips an optional `0x0D` (`'\r'`) immediately preceding `0x0A`.
pub fn decode_uart_frame(frame: &[u8]) -> Result<(u8, Vec<u8>)> {
    if frame.len() < 6 || frame.len() > UART_PTZ_MAX_FRAME_LEN {
        return Err(BoardError::InvalidArgument(format!(
            "invalid UART PTZ frame length: {}",
            frame.len()
        )));
    }
    if frame[0] != UART_PTZ_START_BYTE || *frame.last().unwrap_or(&0) != UART_PTZ_END_BYTE {
        return Err(BoardError::InvalidArgument(
            "UART PTZ frame missing 0xFF start or 0x0A end byte".to_owned(),
        ));
    }
    let mut body = &frame[1..frame.len() - 1];
    if body.last() == Some(&b'\r') {
        body = &body[..body.len() - 1];
    }
    if body.len() < 4 || !body.len().is_multiple_of(2) {
        return Err(BoardError::InvalidArgument(format!(
            "invalid UART PTZ encoded body length: {}",
            body.len()
        )));
    }
    let mut decoded = Vec::with_capacity(body.len() / 2);
    for pair in body.as_chunks::<2>().0 {
        let hi = decode_nibble(pair[0])?;
        let lo = decode_nibble(pair[1])?;
        decoded.push((hi << 4) | lo);
    }
    let opcode = decoded[0];
    let csum = *decoded.last().unwrap_or(&0);
    let payload = &decoded[1..decoded.len() - 1];
    let expected = uart_checksum(opcode, payload);
    if csum != expected {
        return Err(BoardError::InvalidArgument(format!(
            "UART PTZ checksum mismatch: got 0x{csum:02x}, expected 0x{expected:02x}"
        )));
    }
    Ok((opcode, payload.to_vec()))
}

fn push_nibble_byte(out: &mut Vec<u8>, b: u8) {
    out.push(((b >> 4) & 0x0F) + 0x30);
    out.push((b & 0x0F) + 0x30);
}

fn decode_nibble(enc: u8) -> Result<u8> {
    if !(0x30..=0x3F).contains(&enc) {
        return Err(BoardError::InvalidArgument(format!(
            "UART PTZ nibble byte 0x{enc:02x} outside 0x30..=0x3F"
        )));
    }
    Ok(enc - 0x30)
}

/// Convert [`PanDir`] + [`TiltDir`] to UART `MoveTo (0x04)` direction byte (`0..=7`, `12` §3.3).
pub fn uart_dir_code(pan: PanDir, tilt: TiltDir) -> Option<u8> {
    match (pan, tilt) {
        (PanDir::Left, TiltDir::Stop) => Some(0),
        (PanDir::Right, TiltDir::Stop) => Some(1),
        (PanDir::Stop, TiltDir::Up) => Some(2),
        (PanDir::Stop, TiltDir::Down) => Some(3),
        (PanDir::Left, TiltDir::Up) => Some(4),
        (PanDir::Left, TiltDir::Down) => Some(5),
        (PanDir::Right, TiltDir::Up) => Some(6),
        (PanDir::Right, TiltDir::Down) => Some(7),
        (PanDir::Stop, TiltDir::Stop) => None,
    }
}

/// Raw Linux serial port configured to `115200 8N1` (`12-ptz-af-lighting.md` §3.1).
#[derive(Debug)]
pub struct SerialPort {
    file: File,
    path: PathBuf,
}

impl SerialPort {
    /// Open `tty_path` (`O_RDWR | O_NOCTTY`) and configure `115200 8N1` raw termios.
    pub fn open_115200_8n1(tty_path: impl Into<PathBuf>) -> Result<Self> {
        let path = tty_path.into();
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(&path)
            .map_err(|source| BoardError::Io {
                path: path.clone(),
                source,
            })?;
        configure_raw_115200_8n1(file.as_raw_fd(), &path)?;
        Ok(Self { file, path })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Read for SerialPort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.file.read(buf)
    }
}

impl Write for SerialPort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.file.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.file.flush()
    }
}

fn configure_raw_115200_8n1(fd: libc::c_int, path: &Path) -> Result<()> {
    let mut tio: libc::termios = unsafe { std::mem::zeroed() };
    // SAFETY: `fd` is an open tty descriptor and `tio` is valid memory.
    if unsafe { libc::tcgetattr(fd, &mut tio) } != 0 {
        return Err(BoardError::Io {
            path: path.to_path_buf(),
            source: io::Error::last_os_error(),
        });
    }
    // SAFETY: `tio` is initialized from `tcgetattr`.
    unsafe {
        libc::cfmakeraw(&mut tio);
        libc::cfsetispeed(&mut tio, libc::B115200);
        libc::cfsetospeed(&mut tio, libc::B115200);
    }
    tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CSIZE | libc::CRTSCTS);
    tio.c_cflag |= libc::CS8 | libc::CREAD | libc::CLOCAL;
    tio.c_oflag &= !libc::OPOST;
    tio.c_cc[libc::VTIME] = 128;
    tio.c_cc[libc::VMIN] = 1;

    // SAFETY: `fd` is valid and `tio` is a valid termios struct.
    if unsafe { libc::tcsetattr(fd, libc::TCSANOW, &tio) } != 0 {
        return Err(BoardError::Io {
            path: path.to_path_buf(),
            source: io::Error::last_os_error(),
        });
    }
    Ok(())
}

/// UART serial PTZ MCU driver (`12-ptz-af-lighting.md` §3).
///
/// Enforces the mandatory `Hello (0x03)` -> `GetInfo (0x00)` handshake before
/// allowing any motor commands, and enforces `tilt_floor` on absolute moves.
#[derive(Debug)]
pub struct UartPtzMcu<T> {
    transport: T,
    path: PathBuf,
    tilt_floor: u16,
    use_ext_pos: bool,
    link_online: bool,
    proto_ver: u16,
    info: Option<UartPtzInfo>,
}

impl UartPtzMcu<SerialPort> {
    /// Open `/dev/ttyS*` at `115200 8N1` with optional optical-zoom `tilt_floor`
    /// (`25` on `IPC_NT2NA48MPSD12`, `15` on other optical-zoom PTZ boards, `0` if none).
    pub fn open(tty_path: impl Into<PathBuf>, tilt_floor: u16) -> Result<Self> {
        let path = tty_path.into();
        let port = SerialPort::open_115200_8n1(&path)?;
        Ok(Self::new_with_path(port, path, tilt_floor))
    }
}

impl<T: Read + Write> UartPtzMcu<T> {
    /// Wrap an injectable `Read + Write` transport (for host unit tests).
    pub fn new(transport: T, tilt_floor: u16) -> Self {
        Self::new_with_path(transport, PathBuf::from("uart-ptz"), tilt_floor)
    }

    pub fn new_with_path(transport: T, path: PathBuf, tilt_floor: u16) -> Self {
        Self {
            transport,
            path,
            tilt_floor,
            use_ext_pos: false,
            link_online: false,
            proto_ver: 0,
            info: None,
        }
    }

    /// Use `ExtPos (0x0B)` instead of `GetPos (0x06)` (used on `af_lens in {6, 12}`).
    pub fn set_use_ext_pos(&mut self, enable: bool) {
        self.use_ext_pos = enable;
    }

    pub fn is_online(&self) -> bool {
        self.link_online
    }

    pub fn proto_ver(&self) -> u16 {
        self.proto_ver
    }

    pub fn info(&self) -> Option<&UartPtzInfo> {
        self.info.as_ref()
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    /// Wait for an MCU-initiated `Hello (0x03)` frame and echo back `min(max_proto_ver, mcu_ver)`.
    pub fn handle_hello(&mut self, max_proto_ver: u16) -> Result<u16> {
        let (op, payload) = self.read_frame()?;
        if op != UartPtzOpcode::Hello as u8 || payload.len() < 2 {
            return Err(BoardError::InvalidArgument(format!(
                "expected Hello (0x03) with 2-byte proto_ver, got op=0x{op:02x} len={}",
                payload.len()
            )));
        }
        let mcu_ver = u16::from_le_bytes([payload[0], payload[1]]);
        let negotiated = max_proto_ver.min(mcu_ver);
        self.send_frame(UartPtzOpcode::Hello as u8, &negotiated.to_le_bytes())?;
        self.proto_ver = negotiated;
        self.link_online = true;
        Ok(negotiated)
    }

    /// Send `GetInfo (0x00)` and cache returned limits (`12` §3.3). Requires `Hello` first.
    pub fn query_info(&mut self) -> Result<UartPtzInfo> {
        self.require_online()?;
        self.send_frame(UartPtzOpcode::GetInfo as u8, &[])?;
        let (op, payload) = self.read_frame()?;
        if op != UartPtzOpcode::GetInfo as u8 {
            return Err(BoardError::InvalidArgument(format!(
                "expected GetInfo (0x00) reply, got op=0x{op:02x}"
            )));
        }
        let info = UartPtzInfo::from_payload(&payload)?;
        if info.version.is_empty() {
            return Err(BoardError::InvalidArgument(
                "UART PTZ GetInfo returned empty version string".to_owned(),
            ));
        }
        self.info = Some(info.clone());
        Ok(info)
    }

    /// Perform the complete mandatory `Hello (0x03)` -> `GetInfo (0x00)` startup handshake.
    pub fn handshake(&mut self, max_proto_ver: u16) -> Result<UartPtzInfo> {
        self.handle_hello(max_proto_ver)?;
        self.query_info()
    }

    /// Send `Stop (0x01)` for `motor_mask` (`1` = pan, `2` = tilt, `3` = both; fire-and-forget).
    pub fn stop_axes(&mut self, motor_mask: u8) -> Result<()> {
        self.require_online()?;
        self.send_frame(UartPtzOpcode::Stop as u8, &[motor_mask])
    }

    /// Send `MoveTo (0x04)` directional command (`dir` in `0..=7`, `continuous` = `mode`).
    pub fn send_move_dir(&mut self, dir: u8, speed: u8, continuous: bool) -> Result<()> {
        self.require_online()?;
        if dir > 7 {
            return Err(BoardError::InvalidArgument(format!(
                "UART MoveTo direction {dir} out of range 0..=7"
            )));
        }
        let payload = [dir, speed, u8::from(continuous), 0x00, 0x00];
        self.send_frame(UartPtzOpcode::MoveTo as u8, &payload)
    }

    /// Send `SetPos (0x05)` absolute coordinate command (`12` §3.3).
    ///
    /// Clamps `pan` to `pan_max_pos` and `tilt` to `[tilt_floor..=tilt_max_pos]`
    /// when `GetInfo` has been queried; duplicates single-axis slots per §3.3.
    pub fn set_pos(
        &mut self,
        motor_mask: u8,
        pan: u16,
        pan_speed: u8,
        tilt: u16,
        tilt_speed: u8,
        mode: u8,
    ) -> Result<()> {
        self.require_online()?;
        let (clamped_pan, clamped_tilt) = self.clamp_target(pan, tilt);
        let (slot_pan, slot_pan_spd, slot_tilt, slot_tilt_spd) = match motor_mask {
            PTZ_AXIS_PAN => (clamped_pan, pan_speed, clamped_pan, pan_speed),
            PTZ_AXIS_TILT => (clamped_tilt, tilt_speed, clamped_tilt, tilt_speed),
            _ => (clamped_pan, pan_speed, clamped_tilt, tilt_speed),
        };
        let p = slot_pan.to_le_bytes();
        let t = slot_tilt.to_le_bytes();
        let payload = [
            motor_mask,
            p[0],
            p[1],
            slot_pan_spd,
            t[0],
            t[1],
            slot_tilt_spd,
            mode,
        ];
        self.send_frame(UartPtzOpcode::SetPos as u8, &payload)
    }

    /// Send `GetPos (0x06)` and decode 5-byte reply (`[status, pan_u16, tilt_u16]`).
    pub fn get_pos(&mut self) -> Result<PtzPosition> {
        self.require_online()?;
        self.send_frame(UartPtzOpcode::GetPos as u8, &[])?;
        let (op, payload) = self.read_frame()?;
        if op != UartPtzOpcode::GetPos as u8 || payload.len() < 5 {
            return Err(BoardError::InvalidArgument(format!(
                "invalid GetPos reply: op=0x{op:02x} len={}",
                payload.len()
            )));
        }
        Ok(PtzPosition {
            pan: u16::from_le_bytes([payload[1], payload[2]]),
            tilt: u16::from_le_bytes([payload[3], payload[4]]),
        })
    }

    /// Send `ExtPos (0x0B)` and decode 7-byte reply (`[status, pan_u16, tilt_u16, extra_u16]`).
    pub fn get_ext_pos(&mut self) -> Result<(PtzPosition, u16)> {
        self.require_online()?;
        self.send_frame(UartPtzOpcode::ExtPos as u8, &[])?;
        let (op, payload) = self.read_frame()?;
        if op != UartPtzOpcode::ExtPos as u8 || payload.len() < 7 {
            return Err(BoardError::InvalidArgument(format!(
                "invalid ExtPos reply: op=0x{op:02x} len={}",
                payload.len()
            )));
        }
        let pos = PtzPosition {
            pan: u16::from_le_bytes([payload[1], payload[2]]),
            tilt: u16::from_le_bytes([payload[3], payload[4]]),
        };
        let extra = u16::from_le_bytes([payload[5], payload[6]]);
        Ok((pos, extra))
    }

    /// Send `GetState (0x07)` and decode 3-byte reply (`[status, pan_busy, tilt_busy]`).
    pub fn get_state(&mut self) -> Result<PtzBusy> {
        self.require_online()?;
        self.send_frame(UartPtzOpcode::GetState as u8, &[])?;
        let (op, payload) = self.read_frame()?;
        if op != UartPtzOpcode::GetState as u8 || payload.len() < 3 {
            return Err(BoardError::InvalidArgument(format!(
                "invalid GetState reply: op=0x{op:02x} len={}",
                payload.len()
            )));
        }
        Ok(PtzBusy {
            pan: payload[1] != 0,
            tilt: payload[2] != 0,
        })
    }

    fn require_online(&self) -> Result<()> {
        if !self.link_online {
            return Err(BoardError::InvalidArgument(
                "UART PTZ link offline: mandatory Hello (0x03) handshake has not completed"
                    .to_owned(),
            ));
        }
        Ok(())
    }

    fn clamp_target(&self, pan: u16, tilt: u16) -> (u16, u16) {
        let mut p = pan;
        let mut t = tilt.max(self.tilt_floor);
        if let Some(info) = &self.info {
            if info.pan_max_pos > 0 {
                p = p.min(info.pan_max_pos);
            }
            if info.tilt_max_pos > 0 {
                t = t.min(info.tilt_max_pos);
            }
        }
        (p, t)
    }

    fn send_frame(&mut self, opcode: u8, payload: &[u8]) -> Result<()> {
        let wire = encode_uart_frame(opcode, payload)?;
        self.transport
            .write_all(&wire)
            .and_then(|()| self.transport.flush())
            .map_err(|source| BoardError::Io {
                path: self.path.clone(),
                source,
            })
    }

    fn read_frame(&mut self) -> Result<(u8, Vec<u8>)> {
        let mut buf = Vec::with_capacity(64);
        let mut byte = [0u8; 1];
        let mut in_frame = false;

        loop {
            let n = self
                .transport
                .read(&mut byte)
                .map_err(|source| BoardError::Io {
                    path: self.path.clone(),
                    source,
                })?;
            if n == 0 {
                return Err(BoardError::Io {
                    path: self.path.clone(),
                    source: io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "EOF reading UART PTZ frame",
                    ),
                });
            }
            let b = byte[0];
            if b == UART_PTZ_START_BYTE {
                buf.clear();
                buf.push(b);
                in_frame = true;
                continue;
            }
            if !in_frame {
                continue;
            }
            buf.push(b);
            if b == UART_PTZ_END_BYTE {
                return decode_uart_frame(&buf);
            }
            if buf.len() >= UART_PTZ_MAX_FRAME_LEN {
                return Err(BoardError::InvalidArgument(
                    "UART PTZ RX frame exceeded 256 bytes".to_owned(),
                ));
            }
        }
    }
}

impl<T: Read + Write> PanTiltDriver for UartPtzMcu<T> {
    fn capabilities(&self) -> PtzCapabilities {
        if let Some(info) = &self.info {
            PtzCapabilities {
                has_pan: (info.motor_mask & PTZ_AXIS_PAN) != 0,
                has_tilt: (info.motor_mask & PTZ_AXIS_TILT) != 0,
                pan_max: info.pan_max_pos,
                tilt_max: info.tilt_max_pos,
                tilt_min: self.tilt_floor.min(info.tilt_max_pos),
                pan_home: info.pan_max_pos / 2,
                tilt_home: (info.tilt_max_pos / 2).max(self.tilt_floor.min(info.tilt_max_pos)),
                pan_single_step: info.pan_single_step,
                tilt_single_step: info.tilt_single_step,
                firmware_version: Some(info.version.clone()),
            }
        } else {
            PtzCapabilities {
                has_pan: true,
                has_tilt: true,
                pan_max: 0,
                tilt_max: 0,
                tilt_min: self.tilt_floor,
                pan_home: 0,
                tilt_home: self.tilt_floor,
                pan_single_step: 0,
                tilt_single_step: 0,
                firmware_version: None,
            }
        }
    }

    fn position(&mut self) -> Result<PtzPosition> {
        if self.use_ext_pos {
            self.get_ext_pos().map(|(pos, _)| pos)
        } else {
            self.get_pos()
        }
    }

    fn is_busy(&mut self) -> Result<PtzBusy> {
        self.get_state()
    }

    fn move_to(&mut self, pan: u16, tilt: u16, speed: u8) -> Result<()> {
        let spd = if speed == 0 {
            UART_PTZ_DEFAULT_SPEED
        } else {
            speed
        };
        self.set_pos(PTZ_AXIS_BOTH, pan, spd, tilt, spd, 0)
    }

    fn move_continuous(&mut self, pan_dir: PanDir, tilt_dir: TiltDir, speed: u8) -> Result<()> {
        match uart_dir_code(pan_dir, tilt_dir) {
            Some(dir) => self.send_move_dir(dir, speed, true),
            None => self.stop(),
        }
    }

    fn stop(&mut self) -> Result<()> {
        self.stop_axes(PTZ_AXIS_BOTH)
    }

    fn home(&mut self) -> Result<()> {
        let caps = self.capabilities();
        self.move_to(caps.pan_home, caps.tilt_home, UART_PTZ_DEFAULT_SPEED)
    }
}

// ============================================================================
// Relmon MS32006 I2C Dual Stepper Driver (`12-ptz-af-lighting.md` §2)
// ============================================================================

/// Default I2C bus for MS32006 (`12` §2.1).
pub const MS32006_I2C_DEV: &str = "/dev/i2c-2";
/// Default 7-bit I2C slave address for MS32006 (`12` §2.1).
pub const MS32006_I2C_ADDR: u16 = 0x10;
/// Default step pulse rate when `pps == 0` (`12` §2.2).
pub const MS32006_DEFAULT_PPS: u32 = 600;
/// Maximum step count per MS32006 move command (`12` §2.2).
pub const MS32006_MAX_STEPS_PER_CMD: u16 = 4095;
/// Soft-reset settle delay (`12` §2.2).
pub const MS32006_RESET_DELAY: Duration = Duration::from_millis(50);

/// Linux `i2c-dev` ioctl constants (`12` §2.1).
pub const I2C_TENBIT: u32 = 0x0704;
pub const I2C_SLAVE_FORCE: u32 = 0x0706;
pub const I2C_SMBUS: u32 = 0x0720;
pub const I2C_SMBUS_WRITE: u8 = 0;
pub const I2C_SMBUS_READ: u8 = 1;
pub const I2C_SMBUS_I2C_BLOCK_DATA: u32 = 8;

/// MS32006 register addresses (`12` §2.2).
pub const MS32006_REG_CTRL: u8 = 0x00;
pub const MS32006_REG_CH0_DIV_LO: u8 = 0x01;
pub const MS32006_REG_CH0_DIV_HI_MODE: u8 = 0x02;
pub const MS32006_REG_CH0_STEPS_LO: u8 = 0x03;
pub const MS32006_REG_CH0_STEPS_HI_DIR_EN: u8 = 0x04;
pub const MS32006_REG_CH1_DIV_LO: u8 = 0x05;
pub const MS32006_REG_CH1_DIV_HI_MODE: u8 = 0x06;
pub const MS32006_REG_CH1_STEPS_LO: u8 = 0x07;
pub const MS32006_REG_CH1_STEPS_HI_DIR_EN: u8 = 0x08;
pub const MS32006_REG_TRIGGER_IRCUT: u8 = 0x09;
pub const MS32006_REG_CH0_STATUS: u8 = 0x8B; // 0x0B | 0x80 auto-inc
pub const MS32006_REG_CH1_STATUS: u8 = 0x8D; // 0x0D | 0x80 auto-inc

/// Compute the 14-bit MS32006 speed divider from pulses-per-second (`12` §2.2).
///
/// `pps == 0` clamps to `600` pps; formula is `(15_000_000 / pps) >> 7`, clamped to `0x3FFF`.
pub fn ms32006_speed_divider(pps: u32) -> u16 {
    let eff = if pps == 0 { MS32006_DEFAULT_PPS } else { pps };
    ((15_000_000u32 / eff) >> 7).min(0x3FFF) as u16
}

/// Decode the 2-byte MS32006 status register (`0x8B` / `0x8D`, `12` §2.2).
///
/// Returns `(busy, steps_done)` where `steps_done` is in `0..=4095`.
pub fn ms32006_parse_status(b0: u8, b1: u8) -> (bool, u16) {
    let busy = ((b0 >> 4) & 0x01) != 0;
    let steps_done = (u16::from(b0 & 0x0F) << 8) | u16::from(b1);
    (busy, steps_done)
}

/// Enable the 10 MHz `pwm5` reference clock required by MS32006 (`12` §2.1).
pub fn init_ms32006_refclk(paths: &BoardPaths) -> Result<()> {
    init_boot_pwm5(paths)
}

/// Injectable I2C SMBus block transport for [`Ms32006Ptz`].
pub trait I2cTransport {
    fn smbus_read_block(&mut self, reg: u8, buf: &mut [u8]) -> Result<()>;
    fn smbus_write_block(&mut self, reg: u8, data: &[u8]) -> Result<()>;
}

/// Linux `i2c_smbus_data` union buffer (34 bytes: `block[0] = len`, `block[1..=32]`).
#[repr(C)]
struct I2cSmbusData {
    block: [u8; 34],
}

/// Linux `i2c_smbus_ioctl_data` payload for `I2C_SMBUS` (`0x0720`).
#[repr(C)]
struct I2cSmbusIoctlData {
    read_write: u8,
    command: u8,
    size: u32,
    data: *mut I2cSmbusData,
}

/// Real Linux `/dev/i2c-*` transport using `I2C_SMBUS_I2C_BLOCK_DATA` (`12` §2.1).
#[derive(Debug)]
pub struct LinuxI2cDev {
    file: File,
    path: PathBuf,
}

impl LinuxI2cDev {
    /// Open `dev_path` (e.g. `/dev/i2c-2`), configure 7-bit addressing, and bind `slave_addr`.
    pub fn open(dev_path: impl Into<PathBuf>, slave_addr: u16) -> Result<Self> {
        let path = dev_path.into();
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(&path)
            .map_err(|source| BoardError::Io {
                path: path.clone(),
                source,
            })?;
        let fd = file.as_raw_fd();
        // SAFETY: `fd` is a valid `/dev/i2c-*` descriptor; `I2C_TENBIT` and
        // `I2C_SLAVE_FORCE` take scalar integer arguments.
        if unsafe { libc::ioctl(fd, I2C_TENBIT as libc::Ioctl, 0 as libc::c_ulong) } < 0 {
            return Err(BoardError::Ioctl {
                path: path.clone(),
                cmd: I2C_TENBIT,
                source: io::Error::last_os_error(),
            });
        }
        if unsafe {
            libc::ioctl(
                fd,
                I2C_SLAVE_FORCE as libc::Ioctl,
                libc::c_ulong::from(slave_addr),
            )
        } < 0
        {
            return Err(BoardError::Ioctl {
                path: path.clone(),
                cmd: I2C_SLAVE_FORCE,
                source: io::Error::last_os_error(),
            });
        }
        Ok(Self { file, path })
    }
}

impl I2cTransport for LinuxI2cDev {
    fn smbus_read_block(&mut self, reg: u8, buf: &mut [u8]) -> Result<()> {
        if buf.is_empty() || buf.len() >= 32 {
            return Err(BoardError::InvalidArgument(format!(
                "I2C SMBus block read len {} out of range 1..32",
                buf.len()
            )));
        }
        let mut smbus = I2cSmbusData { block: [0u8; 34] };
        smbus.block[0] = buf.len() as u8;
        let mut args = I2cSmbusIoctlData {
            read_write: I2C_SMBUS_READ,
            command: reg,
            size: I2C_SMBUS_I2C_BLOCK_DATA,
            data: &raw mut smbus,
        };
        // SAFETY: `args` and `smbus` remain live for the duration of the synchronous ioctl.
        let ret = unsafe {
            libc::ioctl(
                self.file.as_raw_fd(),
                I2C_SMBUS as libc::Ioctl,
                &raw mut args,
            )
        };
        if ret < 0 {
            return Err(BoardError::Ioctl {
                path: self.path.clone(),
                cmd: I2C_SMBUS,
                source: io::Error::last_os_error(),
            });
        }
        buf.copy_from_slice(&smbus.block[1..=buf.len()]);
        Ok(())
    }

    fn smbus_write_block(&mut self, reg: u8, data: &[u8]) -> Result<()> {
        if data.is_empty() || data.len() >= 32 {
            return Err(BoardError::InvalidArgument(format!(
                "I2C SMBus block write len {} out of range 1..32",
                data.len()
            )));
        }
        let mut smbus = I2cSmbusData { block: [0u8; 34] };
        smbus.block[0] = data.len() as u8;
        smbus.block[1..=data.len()].copy_from_slice(data);
        let mut args = I2cSmbusIoctlData {
            read_write: I2C_SMBUS_WRITE,
            command: reg,
            size: I2C_SMBUS_I2C_BLOCK_DATA,
            data: &raw mut smbus,
        };
        // SAFETY: `args` and `smbus` remain live for the duration of the synchronous ioctl.
        let ret = unsafe {
            libc::ioctl(
                self.file.as_raw_fd(),
                I2C_SMBUS as libc::Ioctl,
                &raw mut args,
            )
        };
        if ret < 0 {
            return Err(BoardError::Ioctl {
                path: self.path.clone(),
                cmd: I2C_SMBUS,
                source: io::Error::last_os_error(),
            });
        }
        Ok(())
    }
}

/// Hardware profile for an MS32006 Pan/Tilt mechanism (`12-ptz-af-lighting.md` §2.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ms32006Profile {
    /// `reg 0x00[7]`: `false` = bipolar 2-phase (`0`), `true` = unipolar 4-phase (`1`).
    pub unipolar_4phase: bool,
    pub pan_channel: u8,
    pub pan_invert: bool,
    pub pan_max: u16,
    pub pan_home: u16,
    pub pan_min_pps: u32,
    pub pan_max_pps: u32,
    pub tilt_channel: u8,
    pub tilt_invert: bool,
    pub tilt_max: u16,
    pub tilt_home: u16,
    pub tilt_min_pps: u32,
    pub tilt_max_pps: u32,
}

impl Ms32006Profile {
    /// Profile `5` (`board_id = 0x4c`, pan-only `2220` steps, `12` §2.3).
    pub const fn profile_5_board_0x4c() -> Self {
        Self {
            unipolar_4phase: true,
            pan_channel: 0,
            pan_invert: false,
            pan_max: 2220,
            pan_home: 1110,
            pan_min_pps: 600,
            pan_max_pps: 600,
            tilt_channel: 1,
            tilt_invert: false,
            tilt_max: 0,
            tilt_home: 0,
            tilt_min_pps: 600,
            tilt_max_pps: 600,
        }
    }

    /// Profile `6` (`board_id = 0x4e`, `IPC_560SD78MP`: pan `2700`, tilt `1024`, `12` §2.3).
    pub const fn profile_6_sd78mp() -> Self {
        Self {
            unipolar_4phase: false,
            pan_channel: 0,
            pan_invert: false,
            pan_max: 2700,
            pan_home: 1350,
            pan_min_pps: 300,
            pan_max_pps: 900,
            tilt_channel: 1,
            tilt_invert: false,
            tilt_max: 1024,
            tilt_home: 100,
            tilt_min_pps: 300,
            tilt_max_pps: 900,
        }
    }

    /// Profile `7` (`SD8560_V4`: pan `7240`, tilt `1080`, `12` §2.3).
    pub const fn profile_7_sd8560_v4() -> Self {
        Self {
            unipolar_4phase: false,
            pan_channel: 0,
            pan_invert: false,
            pan_max: 7240,
            pan_home: 3620,
            pan_min_pps: 100,
            pan_max_pps: 1750,
            tilt_channel: 1,
            tilt_invert: false,
            tilt_max: 1080,
            tilt_home: 400,
            tilt_min_pps: 600,
            tilt_max_pps: 600,
        }
    }
}

/// Relmon MS32006 I2C dual stepper driver (`12-ptz-af-lighting.md` §2).
///
/// Powers down stepper coils on [`Drop`] so coils are not left energized.
pub struct Ms32006Ptz<T: I2cTransport> {
    i2c: T,
    profile: Ms32006Profile,
    pos: PtzPosition,
    sleep: fn(Duration),
    initialized: bool,
}

impl Ms32006Ptz<LinuxI2cDev> {
    /// Enable `pwm5` 10 MHz refclk, open `/dev/i2c-2` at `0x10`, and initialize MS32006.
    pub fn open(paths: &BoardPaths, profile: Ms32006Profile) -> Result<Self> {
        init_ms32006_refclk(paths)?;
        let dev = LinuxI2cDev::open(MS32006_I2C_DEV, MS32006_I2C_ADDR)?;
        let mut ptz = Self::new(dev, profile);
        ptz.init()?;
        Ok(ptz)
    }
}

impl<T: I2cTransport> Ms32006Ptz<T> {
    pub fn new(i2c: T, profile: Ms32006Profile) -> Self {
        Self::with_sleeper(i2c, profile, std::thread::sleep)
    }

    pub fn with_sleeper(i2c: T, profile: Ms32006Profile, sleep: fn(Duration)) -> Self {
        Self {
            i2c,
            profile,
            pos: PtzPosition {
                pan: profile.pan_home,
                tilt: profile.tilt_home,
            },
            sleep,
            initialized: false,
        }
    }

    pub fn transport(&self) -> &T {
        &self.i2c
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.i2c
    }

    /// Execute the MS32006 startup sequence (`12` §2.2):
    /// soft-reset (`0x00=0x00`, `0x00=0x01`, sleep 50 ms), motor type (`0x00[7]`),
    /// default 600 pps on ch0 & ch1, half-step drive mode (`0x02[7]=1`, `0x06[7]=1`).
    pub fn init(&mut self) -> Result<()> {
        self.write_reg(MS32006_REG_CTRL, 0x00)?;
        self.write_reg(MS32006_REG_CTRL, 0x01)?;
        (self.sleep)(MS32006_RESET_DELAY);

        let ctrl = if self.profile.unipolar_4phase {
            0x81
        } else {
            0x01
        };
        self.write_reg(MS32006_REG_CTRL, ctrl)?;

        self.set_drive_mode(0, true)?;
        self.set_drive_mode(1, true)?;
        self.set_speed(0, MS32006_DEFAULT_PPS)?;
        self.set_speed(1, MS32006_DEFAULT_PPS)?;
        self.initialized = true;
        Ok(())
    }

    /// Set drive mode on `channel` (`0` or `1`): `half_step = true` sets `bit 7` (`0b10`),
    /// `false` clears bits `[7:6]` (`0b00` full-step).
    pub fn set_drive_mode(&mut self, channel: u8, half_step: bool) -> Result<()> {
        let reg = match channel {
            0 => MS32006_REG_CH0_DIV_HI_MODE,
            1 => MS32006_REG_CH1_DIV_HI_MODE,
            _ => {
                return Err(BoardError::InvalidArgument(format!(
                    "invalid MS32006 channel {channel}"
                )));
            }
        };
        let mut val = self.read_reg(reg)? & 0x3F;
        if half_step {
            val |= 0x80;
        }
        self.write_reg(reg, val)
    }

    /// Configure channel speed divider (`div = (15_000_000 / pps) >> 7`, `12` §2.2).
    pub fn set_speed(&mut self, channel: u8, pps: u32) -> Result<()> {
        let (lo_reg, hi_reg) = match channel {
            0 => (MS32006_REG_CH0_DIV_LO, MS32006_REG_CH0_DIV_HI_MODE),
            1 => (MS32006_REG_CH1_DIV_LO, MS32006_REG_CH1_DIV_HI_MODE),
            _ => {
                return Err(BoardError::InvalidArgument(format!(
                    "invalid MS32006 channel {channel}"
                )));
            }
        };
        let div = ms32006_speed_divider(pps);
        let mode_bits = self.read_reg(hi_reg)? & 0xC0;
        self.write_reg(lo_reg, (div & 0xFF) as u8)?;
        self.write_reg(hi_reg, mode_bits | (((div >> 8) as u8) & 0x3F))
    }

    /// Read channel busy state and `steps_done` (`0..=4095`) with §2.2 glitch filter.
    pub fn read_channel_status(&mut self, channel: u8) -> Result<(bool, u16)> {
        let reg = match channel {
            0 => MS32006_REG_CH0_STATUS,
            1 => MS32006_REG_CH1_STATUS,
            _ => {
                return Err(BoardError::InvalidArgument(format!(
                    "invalid MS32006 channel {channel}"
                )));
            }
        };
        let mut b1 = [0u8; 2];
        let mut b2 = [0u8; 2];
        self.i2c.smbus_read_block(reg, &mut b1)?;
        self.i2c.smbus_read_block(reg, &mut b2)?;
        let (_, s1) = ms32006_parse_status(b1[0], b1[1]);
        let (busy2, s2) = ms32006_parse_status(b2[0], b2[1]);
        if s2.saturating_sub(s1) >= 21 {
            let mut b3 = [0u8; 2];
            self.i2c.smbus_read_block(reg, &mut b3)?;
            let (busy3, _) = ms32006_parse_status(b3[0], b3[1]);
            Ok((busy3, s1.max(s2)))
        } else {
            Ok((busy2, s2))
        }
    }

    /// Start a step move on `channel` (`steps <= 4095`), clearing the hardware step
    /// accumulator via a 0-step inverted-direction pulse first (`12` §2.2).
    pub fn start_steps(&mut self, channel: u8, steps: u16, reverse: bool) -> Result<()> {
        if steps > MS32006_MAX_STEPS_PER_CMD {
            return Err(BoardError::InvalidArgument(format!(
                "MS32006 step count {steps} exceeds max {MS32006_MAX_STEPS_PER_CMD}"
            )));
        }
        let (stop_bit, lo_reg, hi_reg, trig_bit) = channel_regs(channel)?;

        // Clear stop/halt bit for this channel
        let ctrl = self.read_reg(MS32006_REG_CTRL)?;
        self.write_reg(MS32006_REG_CTRL, ctrl & !stop_bit)?;

        // Clear hardware step counter with a 0-step move in opposite direction
        self.clear_step_counter(channel)?;

        let dir_bit = if reverse { 0x40 } else { 0x00 };
        self.write_reg(lo_reg, (steps & 0xFF) as u8)?;
        self.write_reg(hi_reg, 0x80 | dir_bit | (((steps >> 8) as u8) & 0x0F))?;
        let trig = self.read_reg(MS32006_REG_TRIGGER_IRCUT)?;
        self.write_reg(MS32006_REG_TRIGGER_IRCUT, trig | trig_bit)
    }

    /// Stop `channel`, read final `steps_done`, zero counter, and power down coils (`12` §2.2).
    pub fn stop_and_power_down(&mut self, channel: u8) -> Result<u16> {
        let (stop_bit, _, hi_reg, trig_bit) = channel_regs(channel)?;

        // 1. Set stop bit in reg 0x00
        let ctrl = self.read_reg(MS32006_REG_CTRL)?;
        self.write_reg(MS32006_REG_CTRL, ctrl | stop_bit)?;

        // 2. Read final steps_done
        let (_, steps_done) = self.read_channel_status(channel)?;

        // 3. Clear step counter
        self.clear_step_counter(channel)?;

        // 4. Write 0x00 to reg 0x04/0x08, trigger reg 0x09, and read back
        self.write_reg(hi_reg, 0x00)?;
        let trig = self.read_reg(MS32006_REG_TRIGGER_IRCUT)?;
        self.write_reg(MS32006_REG_TRIGGER_IRCUT, trig | trig_bit)?;
        let _ = self.read_reg(hi_reg)?;
        Ok(steps_done)
    }

    /// Pulse the MS32006 integrated IR-cut H-bridge on reg `0x09` (`bit 2` = day, `bit 3` = night)
    /// and unconditionally clear bits `[3:2]` to `0` after `pulse_duration <= 300 ms` (`12` §2.2).
    pub fn set_ircut(&mut self, night: bool, pulse_duration: Duration) -> Result<()> {
        if pulse_duration > MAX_SAFE_PULSE_DURATION {
            return Err(BoardError::InvalidArgument(format!(
                "MS32006 IR-cut pulse {pulse_duration:?} exceeds safe max {MAX_SAFE_PULSE_DURATION:?}"
            )));
        }
        let base = self.read_reg(MS32006_REG_TRIGGER_IRCUT)? & !0x0C;
        let pulse_bit = if night { 0x08 } else { 0x04 };
        self.write_reg(MS32006_REG_TRIGGER_IRCUT, base | pulse_bit)?;
        if !pulse_duration.is_zero() {
            (self.sleep)(pulse_duration);
        }
        // Clear IR-cut outputs (never leave coil energized)
        self.write_reg(MS32006_REG_TRIGGER_IRCUT, base)
    }

    fn clear_step_counter(&mut self, channel: u8) -> Result<()> {
        let (_, lo_reg, hi_reg, trig_bit) = channel_regs(channel)?;
        let cur = self.read_reg(hi_reg)?;
        let cur_dir = (cur & 0x40) != 0;
        let inv_dir_bit = if cur_dir { 0x00 } else { 0x40 };
        self.write_reg(lo_reg, 0x00)?;
        self.write_reg(hi_reg, 0x80 | inv_dir_bit)?;
        let trig = self.read_reg(MS32006_REG_TRIGGER_IRCUT)?;
        self.write_reg(MS32006_REG_TRIGGER_IRCUT, trig | trig_bit)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8> {
        let mut buf = [0u8; 1];
        self.i2c.smbus_read_block(reg, &mut buf)?;
        Ok(buf[0])
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<()> {
        self.i2c.smbus_write_block(reg, &[val])
    }

    fn speed_to_pps(speed: u8, min_pps: u32, max_pps: u32) -> u32 {
        if max_pps <= min_pps || speed == 0 {
            return min_pps.max(1);
        }
        let frac = u32::from(speed.min(100));
        min_pps + ((max_pps - min_pps) * frac) / 100
    }
}

impl<T: I2cTransport> Drop for Ms32006Ptz<T> {
    fn drop(&mut self) {
        if let Ok(trig) = self.read_reg(MS32006_REG_TRIGGER_IRCUT)
            && (trig & 0x0C) != 0
        {
            let _ = self.write_reg(MS32006_REG_TRIGGER_IRCUT, trig & !0x0C);
        }
        if self.initialized {
            let _ = self.stop_and_power_down(0);
            let _ = self.stop_and_power_down(1);
        }
    }
}

impl<T: I2cTransport> PanTiltDriver for Ms32006Ptz<T> {
    fn capabilities(&self) -> PtzCapabilities {
        PtzCapabilities {
            has_pan: self.profile.pan_max > 0,
            has_tilt: self.profile.tilt_max > 0,
            pan_max: self.profile.pan_max,
            tilt_max: self.profile.tilt_max,
            tilt_min: 0,
            pan_home: self.profile.pan_home,
            tilt_home: self.profile.tilt_home,
            pan_single_step: 1,
            tilt_single_step: 1,
            firmware_version: Some("MS32006".to_owned()),
        }
    }

    fn position(&mut self) -> Result<PtzPosition> {
        Ok(self.pos)
    }

    fn is_busy(&mut self) -> Result<PtzBusy> {
        let (pan_busy, _) = self.read_channel_status(self.profile.pan_channel)?;
        let (tilt_busy, _) = if self.profile.tilt_max > 0 {
            self.read_channel_status(self.profile.tilt_channel)?
        } else {
            (false, 0)
        };
        Ok(PtzBusy {
            pan: pan_busy,
            tilt: tilt_busy,
        })
    }

    fn move_to(&mut self, pan: u16, tilt: u16, speed: u8) -> Result<()> {
        if self.profile.pan_max > 0 {
            let target_pan = pan.min(self.profile.pan_max);
            let delta = target_pan.abs_diff(self.pos.pan);
            if delta > 0 {
                let rev = (target_pan < self.pos.pan) ^ self.profile.pan_invert;
                let pps =
                    Self::speed_to_pps(speed, self.profile.pan_min_pps, self.profile.pan_max_pps);
                self.set_speed(self.profile.pan_channel, pps)?;
                let steps = delta.min(MS32006_MAX_STEPS_PER_CMD);
                self.start_steps(self.profile.pan_channel, steps, rev)?;
                self.pos.pan = if target_pan >= self.pos.pan {
                    self.pos.pan.saturating_add(steps)
                } else {
                    self.pos.pan.saturating_sub(steps)
                };
            }
        }
        if self.profile.tilt_max > 0 {
            let target_tilt = tilt.min(self.profile.tilt_max);
            let delta = target_tilt.abs_diff(self.pos.tilt);
            if delta > 0 {
                let rev = (target_tilt < self.pos.tilt) ^ self.profile.tilt_invert;
                let pps =
                    Self::speed_to_pps(speed, self.profile.tilt_min_pps, self.profile.tilt_max_pps);
                self.set_speed(self.profile.tilt_channel, pps)?;
                let steps = delta.min(MS32006_MAX_STEPS_PER_CMD);
                self.start_steps(self.profile.tilt_channel, steps, rev)?;
                self.pos.tilt = if target_tilt >= self.pos.tilt {
                    self.pos.tilt.saturating_add(steps)
                } else {
                    self.pos.tilt.saturating_sub(steps)
                };
            }
        }
        Ok(())
    }

    fn move_continuous(&mut self, pan_dir: PanDir, tilt_dir: TiltDir, speed: u8) -> Result<()> {
        if pan_dir == PanDir::Stop && tilt_dir == TiltDir::Stop {
            return self.stop();
        }
        if self.profile.pan_max > 0 && pan_dir != PanDir::Stop {
            let rev = (pan_dir == PanDir::Left) ^ self.profile.pan_invert;
            let pps = Self::speed_to_pps(speed, self.profile.pan_min_pps, self.profile.pan_max_pps);
            self.set_speed(self.profile.pan_channel, pps)?;
            let steps = self.profile.pan_max.min(MS32006_MAX_STEPS_PER_CMD);
            self.start_steps(self.profile.pan_channel, steps, rev)?;
        }
        if self.profile.tilt_max > 0 && tilt_dir != TiltDir::Stop {
            let rev = (tilt_dir == TiltDir::Down) ^ self.profile.tilt_invert;
            let pps =
                Self::speed_to_pps(speed, self.profile.tilt_min_pps, self.profile.tilt_max_pps);
            self.set_speed(self.profile.tilt_channel, pps)?;
            let steps = self.profile.tilt_max.min(MS32006_MAX_STEPS_PER_CMD);
            self.start_steps(self.profile.tilt_channel, steps, rev)?;
        }
        Ok(())
    }

    fn stop(&mut self) -> Result<()> {
        let _ = self.stop_and_power_down(self.profile.pan_channel)?;
        if self.profile.tilt_max > 0 {
            let _ = self.stop_and_power_down(self.profile.tilt_channel)?;
        }
        Ok(())
    }

    fn home(&mut self) -> Result<()> {
        self.move_to(
            self.profile.pan_home,
            self.profile.tilt_home,
            UART_PTZ_DEFAULT_SPEED,
        )
    }
}

fn channel_regs(channel: u8) -> Result<(u8, u8, u8, u8)> {
    match channel {
        // (reg0_stop_bit, steps_lo, steps_hi_dir_en, reg9_trig_bit)
        0 => Ok((
            0x04,
            MS32006_REG_CH0_STEPS_LO,
            MS32006_REG_CH0_STEPS_HI_DIR_EN,
            0x80,
        )),
        1 => Ok((
            0x02,
            MS32006_REG_CH1_STEPS_LO,
            MS32006_REG_CH1_STEPS_HI_DIR_EN,
            0x40,
        )),
        _ => Err(BoardError::InvalidArgument(format!(
            "invalid MS32006 channel {channel}"
        ))),
    }
}

// ============================================================================
// MockPanTilt (Host tests & `--dry-run-mock`)
// ============================================================================

/// Deterministic in-memory mock implementing [`PanTiltDriver`].
#[derive(Debug, Clone)]
pub struct MockPanTilt {
    caps: PtzCapabilities,
    pos: PtzPosition,
    busy: PtzBusy,
    last_continuous: (PanDir, TiltDir, u8),
    stops: u32,
}

impl Default for MockPanTilt {
    fn default() -> Self {
        Self::new(PtzCapabilities {
            has_pan: true,
            has_tilt: true,
            pan_max: 3600,
            tilt_max: 900,
            tilt_min: 15,
            pan_home: 1800,
            tilt_home: 450,
            pan_single_step: 10,
            tilt_single_step: 10,
            firmware_version: Some("mock-ptz".to_owned()),
        })
    }
}

impl MockPanTilt {
    pub fn new(caps: PtzCapabilities) -> Self {
        let pos = PtzPosition {
            pan: caps.pan_home,
            tilt: caps.tilt_home,
        };
        Self {
            caps,
            pos,
            busy: PtzBusy::default(),
            last_continuous: (PanDir::Stop, TiltDir::Stop, 0),
            stops: 0,
        }
    }

    pub fn stop_count(&self) -> u32 {
        self.stops
    }

    pub fn last_continuous(&self) -> (PanDir, TiltDir, u8) {
        self.last_continuous
    }
}

impl PanTiltDriver for MockPanTilt {
    fn capabilities(&self) -> PtzCapabilities {
        self.caps.clone()
    }

    fn position(&mut self) -> Result<PtzPosition> {
        Ok(self.pos)
    }

    fn is_busy(&mut self) -> Result<PtzBusy> {
        Ok(self.busy)
    }

    fn move_to(&mut self, pan: u16, tilt: u16, _speed: u8) -> Result<()> {
        self.pos.pan = pan.min(self.caps.pan_max);
        self.pos.tilt = tilt.clamp(self.caps.tilt_min, self.caps.tilt_max);
        self.busy = PtzBusy::default();
        Ok(())
    }

    fn move_continuous(&mut self, pan_dir: PanDir, tilt_dir: TiltDir, speed: u8) -> Result<()> {
        self.last_continuous = (pan_dir, tilt_dir, speed);
        self.busy = PtzBusy {
            pan: pan_dir != PanDir::Stop,
            tilt: tilt_dir != TiltDir::Stop,
        };
        Ok(())
    }

    fn stop(&mut self) -> Result<()> {
        self.busy = PtzBusy::default();
        self.last_continuous = (PanDir::Stop, TiltDir::Stop, 0);
        self.stops += 1;
        Ok(())
    }

    fn home(&mut self) -> Result<()> {
        self.move_to(
            self.caps.pan_home,
            self.caps.tilt_home,
            UART_PTZ_DEFAULT_SPEED,
        )
    }
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use super::*;

    struct MockSerial {
        rx: VecDeque<u8>,
        tx: Vec<u8>,
    }

    impl MockSerial {
        fn new() -> Self {
            Self {
                rx: VecDeque::new(),
                tx: Vec::new(),
            }
        }

        fn push_rx_frame(&mut self, opcode: u8, payload: &[u8]) {
            let wire = encode_uart_frame(opcode, payload).unwrap();
            self.rx.extend(wire);
        }

        fn take_tx_frames(&mut self) -> Vec<(u8, Vec<u8>)> {
            let mut out = Vec::new();
            let data = std::mem::take(&mut self.tx);
            let mut start = None;
            for (i, &b) in data.iter().enumerate() {
                if b == UART_PTZ_START_BYTE {
                    start = Some(i);
                } else if b == UART_PTZ_END_BYTE
                    && let Some(s) = start.take()
                {
                    out.push(decode_uart_frame(&data[s..=i]).unwrap());
                }
            }
            out
        }
    }

    impl Read for MockSerial {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let mut n = 0;
            while n < buf.len() {
                if let Some(b) = self.rx.pop_front() {
                    buf[n] = b;
                    n += 1;
                } else {
                    break;
                }
            }
            Ok(n)
        }
    }

    impl Write for MockSerial {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.tx.extend_from_slice(buf);
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn uart_nibble_frame_exact_bytes_and_checksum() {
        // Stop (0x01) with payload [0x03] -> sum = 0x04
        // 0x01 -> '0' (0x30), '1' (0x31)
        // 0x03 -> '0' (0x30), '3' (0x33)
        // 0x04 -> '0' (0x30), '4' (0x34)
        let wire = encode_uart_frame(0x01, &[0x03]).unwrap();
        assert_eq!(wire, vec![0xFF, 0x30, 0x31, 0x30, 0x33, 0x30, 0x34, 0x0A]);
        assert_eq!(decode_uart_frame(&wire).unwrap(), (0x01, vec![0x03]));

        // High nibble >= 0xA encodes to 0x3A..=0x3F (NOT ASCII 'A'..'F')!
        // opcode 0x0B, payload [0xAF] -> sum = 0xBA
        let wire2 = encode_uart_frame(0x0B, &[0xAF]).unwrap();
        assert_eq!(wire2, vec![0xFF, 0x30, 0x3B, 0x3A, 0x3F, 0x3B, 0x3A, 0x0A]);
        assert_eq!(decode_uart_frame(&wire2).unwrap(), (0x0B, vec![0xAF]));

        // Accepts optional '\r' before '\n'
        let mut with_cr = wire.clone();
        with_cr.insert(with_cr.len() - 1, b'\r');
        assert_eq!(decode_uart_frame(&with_cr).unwrap(), (0x01, vec![0x03]));

        // Rejects corrupt checksum and out-of-range nibble byte
        let mut bad_csum = wire.clone();
        bad_csum[6] = 0x35;
        assert!(decode_uart_frame(&bad_csum).is_err());

        let mut bad_nibble = wire;
        bad_nibble[2] = b'A';
        assert!(decode_uart_frame(&bad_nibble).is_err());
    }

    #[test]
    fn uart_ptz_enforces_handshake_and_tilt_floor() {
        let mut serial = MockSerial::new();
        // Queue Hello (proto_ver = 2) and GetInfo (33 bytes)
        serial.push_rx_frame(UartPtzOpcode::Hello as u8, &2u16.to_le_bytes());
        let mut info_payload = [0u8; 33];
        info_payload[..9].copy_from_slice(b"MCU_V1.02");
        info_payload[0x18] = PTZ_AXIS_BOTH;
        info_payload[0x19..0x1b].copy_from_slice(&10u16.to_le_bytes());
        info_payload[0x1b..0x1d].copy_from_slice(&5u16.to_le_bytes());
        info_payload[0x1d..0x1f].copy_from_slice(&3600u16.to_le_bytes());
        info_payload[0x1f..0x21].copy_from_slice(&900u16.to_le_bytes());
        serial.push_rx_frame(UartPtzOpcode::GetInfo as u8, &info_payload);

        let mut mcu = UartPtzMcu::new(serial, 25);

        // Commands rejected before Hello handshake
        assert!(mcu.stop().is_err());
        assert!(mcu.move_to(100, 100, 64).is_err());
        assert!(mcu.get_pos().is_err());

        // Handshake negotiates min(3, 2) = 2 and caches GetInfo
        let info = mcu.handshake(3).unwrap();
        assert!(mcu.is_online());
        assert_eq!(mcu.proto_ver(), 2);
        assert_eq!(info.version, "MCU_V1.02");
        assert_eq!(info.pan_max_pos, 3600);
        assert_eq!(info.tilt_max_pos, 900);

        let tx = mcu.transport_mut().take_tx_frames();
        assert_eq!(
            tx,
            vec![
                (UartPtzOpcode::Hello as u8, 2u16.to_le_bytes().to_vec()),
                (UartPtzOpcode::GetInfo as u8, vec![]),
            ]
        );

        // MoveTo with tilt below floor (5 < 25) and pan above max (5000 > 3600) clamps properly
        mcu.move_to(5000, 5, 50).unwrap();
        mcu.move_continuous(PanDir::Right, TiltDir::Up, 32).unwrap();
        mcu.stop().unwrap();

        let tx = mcu.transport_mut().take_tx_frames();
        assert_eq!(tx[0].0, UartPtzOpcode::SetPos as u8);
        assert_eq!(
            tx[0].1,
            vec![
                PTZ_AXIS_BOTH,
                (3600u16 & 0xFF) as u8,
                (3600u16 >> 8) as u8,
                50,
                25,
                0,
                50,
                0,
            ]
        );
        assert_eq!(tx[1], (UartPtzOpcode::MoveTo as u8, vec![6, 32, 1, 0, 0]));
        assert_eq!(tx[2], (UartPtzOpcode::Stop as u8, vec![PTZ_AXIS_BOTH]));

        // GetPos (0x06), ExtPos (0x0B), GetState (0x07)
        mcu.transport_mut()
            .push_rx_frame(UartPtzOpcode::GetPos as u8, &[0, 0x34, 0x01, 0x20, 0x00]);
        assert_eq!(
            mcu.get_pos().unwrap(),
            PtzPosition {
                pan: 0x0134,
                tilt: 0x0020
            }
        );

        mcu.transport_mut().push_rx_frame(
            UartPtzOpcode::ExtPos as u8,
            &[0, 0x10, 0x02, 0x30, 0x00, 0xAB, 0x00],
        );
        assert_eq!(
            mcu.get_ext_pos().unwrap(),
            (
                PtzPosition {
                    pan: 0x0210,
                    tilt: 0x0030
                },
                0x00AB
            )
        );

        mcu.transport_mut()
            .push_rx_frame(UartPtzOpcode::GetState as u8, &[0, 1, 0]);
        assert_eq!(
            mcu.get_state().unwrap(),
            PtzBusy {
                pan: true,
                tilt: false
            }
        );
    }

    struct MockI2c {
        regs: [u8; 256],
        writes: Vec<(u8, Vec<u8>)>,
        status_reads: VecDeque<[u8; 2]>,
    }

    impl MockI2c {
        fn new() -> Self {
            Self {
                regs: [0u8; 256],
                writes: Vec::new(),
                status_reads: VecDeque::new(),
            }
        }
    }

    impl I2cTransport for MockI2c {
        fn smbus_read_block(&mut self, reg: u8, buf: &mut [u8]) -> Result<()> {
            if (reg == MS32006_REG_CH0_STATUS || reg == MS32006_REG_CH1_STATUS)
                && buf.len() == 2
                && let Some(pair) = self.status_reads.pop_front()
            {
                buf.copy_from_slice(&pair);
                return Ok(());
            }
            for (i, slot) in buf.iter_mut().enumerate() {
                *slot = self.regs[(reg as usize + i) & 0xFF];
            }
            Ok(())
        }

        fn smbus_write_block(&mut self, reg: u8, data: &[u8]) -> Result<()> {
            self.writes.push((reg, data.to_vec()));
            for (i, &b) in data.iter().enumerate() {
                self.regs[(reg as usize + i) & 0xFF] = b;
            }
            Ok(())
        }
    }

    #[test]
    fn ms32006_divider_math_and_status_glitch_filter() {
        // pps=0 -> clamps to 600: (15_000_000 / 600) >> 7 = 25000 >> 7 = 195
        assert_eq!(ms32006_speed_divider(0), 195);
        assert_eq!(ms32006_speed_divider(600), 195);
        // pps=1200: (15_000_000 / 1200) >> 7 = 12500 >> 7 = 97
        assert_eq!(ms32006_speed_divider(1200), 97);
        // pps=100: (15_000_000 / 100) >> 7 = 150000 >> 7 = 1171
        assert_eq!(ms32006_speed_divider(100), 1171);

        assert_eq!(ms32006_parse_status(0x1F, 0xFF), (true, 4095));
        assert_eq!(ms32006_parse_status(0x01, 0x23), (false, 0x123));

        let mut i2c = MockI2c::new();
        // Glitch filter: s1=10, s2=40 (diff=30 >= 21) -> triggers 3rd read, returns max(10, 40) = 40
        i2c.status_reads.push_back([0x10, 10]);
        i2c.status_reads.push_back([0x10, 40]);
        i2c.status_reads.push_back([0x00, 42]);
        let mut ptz = Ms32006Ptz::with_sleeper(i2c, Ms32006Profile::profile_6_sd78mp(), |_| {});
        assert_eq!(ptz.read_channel_status(0).unwrap(), (false, 40));
    }

    #[test]
    fn ms32006_init_move_ircut_and_drop_power_down() {
        let i2c = MockI2c::new();
        let mut ptz = Ms32006Ptz::with_sleeper(i2c, Ms32006Profile::profile_6_sd78mp(), |_| {});
        ptz.init().unwrap();

        // Ch0 drive mode bit 7 set + 600 pps divider (195 = 0x00C3)
        assert_eq!(ptz.transport().regs[MS32006_REG_CH0_DIV_LO as usize], 0xC3);
        assert_eq!(
            ptz.transport().regs[MS32006_REG_CH0_DIV_HI_MODE as usize],
            0x80
        );

        // Move pan from home (1350) to 1550 (+200 steps)
        ptz.move_to(1550, 100, 50).unwrap();
        assert_eq!(
            ptz.position().unwrap(),
            PtzPosition {
                pan: 1550,
                tilt: 100
            }
        );
        assert_eq!(ptz.transport().regs[MS32006_REG_CH0_STEPS_LO as usize], 200);
        assert_eq!(
            ptz.transport().regs[MS32006_REG_CH0_STEPS_HI_DIR_EN as usize],
            0x80
        );

        // Integrated IR-cut on reg 0x09 clears bits [3:2] after pulse; rejects > 300 ms
        assert!(ptz.set_ircut(true, Duration::from_millis(301)).is_err());
        ptz.set_ircut(true, Duration::ZERO).unwrap();
        assert_eq!(
            ptz.transport().regs[MS32006_REG_TRIGGER_IRCUT as usize] & 0x0C,
            0
        );

        // Stop powers down coils (reg 0x04 = 0x00)
        ptz.stop().unwrap();
        assert_eq!(
            ptz.transport().regs[MS32006_REG_CH0_STEPS_HI_DIR_EN as usize],
            0x00
        );
        assert_eq!(
            ptz.transport().regs[MS32006_REG_CH1_STEPS_HI_DIR_EN as usize],
            0x00
        );
    }

    #[test]
    fn mock_pan_tilt_clamps_and_tracks_stops() {
        let mut mock = MockPanTilt::default();
        mock.move_to(9999, 0, 50).unwrap();
        assert_eq!(
            mock.position().unwrap(),
            PtzPosition {
                pan: 3600,
                tilt: 15
            }
        );
        mock.move_continuous(PanDir::Left, TiltDir::Stop, 40)
            .unwrap();
        assert!(mock.is_busy().unwrap().pan);
        mock.stop().unwrap();
        assert!(!mock.is_busy().unwrap().pan);
        assert_eq!(mock.stop_count(), 1);
        mock.home().unwrap();
        assert_eq!(
            mock.position().unwrap(),
            PtzPosition {
                pan: 1800,
                tilt: 450
            }
        );
    }
}
