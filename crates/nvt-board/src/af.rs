//! Autofocus and motorized optical zoom lens driver (`/dev/nvt_isp` `ISPT_ITEM_MOTOR_*`
//! and `AFT_ITEM_*`).
//!
//! Reference: `abi-spec/12-ptz-af-lighting.md` §4, §6.2:
//! - CRITICAL ABI rule (§4.2): For `ISPT_ITEM_MOTOR_{IRIS,FOCUS,ZOOM,MISC}`, the
//!   first `u32` at offset `0x00` is `cmd_type` (NOT `isp_id`).
//! - CRITICAL SET rule (§4.2): `nvt_isp.ko` NEVER calls `copy_to_user()` on SET
//!   (`0x4004xxxx`); outputs must always be queried via a subsequent GET ioctl.

use std::sync::Mutex;

use crate::isp::{IspDevice, IspU32Param};
use crate::{BoardError, Result};

// ============================================================================
// `/dev/nvt_isp` Motor Control Ioctls (magic `'c'` = 0x63, `12` §4.2)
// ============================================================================

pub const ISPT_ITEM_MOTOR_IRIS_GET: u32 = 0xc004_6328;
pub const ISPT_ITEM_MOTOR_IRIS_SET: u32 = 0x4004_6328;
pub const ISPT_ITEM_MOTOR_FOCUS_GET: u32 = 0xc004_6329;
pub const ISPT_ITEM_MOTOR_FOCUS_SET: u32 = 0x4004_6329;
pub const ISPT_ITEM_MOTOR_ZOOM_GET: u32 = 0xc004_632a;
pub const ISPT_ITEM_MOTOR_ZOOM_SET: u32 = 0x4004_632a;
pub const ISPT_ITEM_MOTOR_MISC_GET: u32 = 0xc004_632b;
pub const ISPT_ITEM_MOTOR_MISC_SET: u32 = 0x4004_632b;
pub const ISPT_ITEM_VA_DATA_GET: u32 = 0xc004_631e;

/// Exact payload sizes from `nvt_isp.ko` `ispt_info` (`12` §4.2–4.3).
pub const ISPT_MOTOR_CMD_SIZE: usize = 20;
pub const ISPT_MOTOR_MISC_CMD_SIZE: usize = 132;
pub const ISPT_VA_DATA_SIZE: usize = 2052; // 0x804

/// Motor async motion busy kernel error code (`-73` / `0xffffffb7`, `12` §4.2).
pub const MOTOR_ERR_ASYNC_BUSY: i32 = -73;
/// Maximum AN41908-driven IR-cut pulse duration in milliseconds (`12` §4.2C).
pub const MOTOR_IRCUT_MAX_PULSE_MS: u32 = 1000;

/// Focus sub-commands (`ISPT_ITEM_MOTOR_FOCUS`, `12` §4.2A).
pub const MOTOR_FOCUS_GET_SPEED: u32 = 1;
pub const MOTOR_FOCUS_GET_FOCAL_LEN: u32 = 2;
pub const MOTOR_FOCUS_GET_RANGE: u32 = 3;
pub const MOTOR_FOCUS_GET_POS: u32 = 4;
pub const MOTOR_FOCUS_GET_BUSY: u32 = 5;
pub const MOTOR_FOCUS_GET_ASYNC_STATE: u32 = 6;
pub const MOTOR_FOCUS_SET_INIT: u32 = 1;
pub const MOTOR_FOCUS_SET_SPEED: u32 = 2;
pub const MOTOR_FOCUS_SET_ASSIGN_POS: u32 = 3;
pub const MOTOR_FOCUS_SET_FOCAL_LEN: u32 = 4;
pub const MOTOR_FOCUS_SET_POS_SYNC: u32 = 5;
pub const MOTOR_FOCUS_SET_POS_ASYNC: u32 = 6;
pub const MOTOR_FOCUS_SET_CONT_MOVE: u32 = 7;
pub const MOTOR_FOCUS_SET_STOP: u32 = 8;

/// Zoom sub-commands (`ISPT_ITEM_MOTOR_ZOOM`, `12` §4.2B).
pub const MOTOR_ZOOM_GET_SPEED: u32 = 1;
pub const MOTOR_ZOOM_GET_SECTION: u32 = 2;
pub const MOTOR_ZOOM_GET_MAX_SECTION: u32 = 3;
pub const MOTOR_ZOOM_GET_POS: u32 = 4;
pub const MOTOR_ZOOM_GET_BUSY: u32 = 5;
pub const MOTOR_ZOOM_SET_INIT: u32 = 1;
pub const MOTOR_ZOOM_SET_SPEED: u32 = 2;
pub const MOTOR_ZOOM_SET_ASSIGN_POS: u32 = 3;
pub const MOTOR_ZOOM_SET_SECTION: u32 = 4;
pub const MOTOR_ZOOM_SET_POS: u32 = 5;
pub const MOTOR_ZOOM_SET_CONT_MOVE: u32 = 6;
pub const MOTOR_ZOOM_SET_STOP: u32 = 7;
pub const MOTOR_ZOOM_SET_POS_CALIB: u32 = 8;

/// Misc sub-commands (`ISPT_ITEM_MOTOR_MISC`, `12` §4.2C).
pub const MOTOR_MISC_GET_DRIVER_NAME: u32 = 1;
pub const MOTOR_MISC_GET_CAPABILITY: u32 = 2;
pub const MOTOR_MISC_GET_BACKLASH: u32 = 6;
pub const MOTOR_MISC_GET_IRCUT_STATE: u32 = 7;
pub const MOTOR_MISC_SET_IRCUT: u32 = 5;

// ============================================================================
// `/dev/nvt_isp` Autofocus Ioctls (magic `'f'` = 0x66, `12` §4.3)
// ============================================================================

pub const AFT_ITEM_ENABLE_GET: u32 = 0xc004_661f;
pub const AFT_ITEM_ENABLE_SET: u32 = 0x4004_661f;
pub const AFT_ITEM_STEP_SIZE_GET: u32 = 0xc004_6625;
pub const AFT_ITEM_STEP_SIZE_SET: u32 = 0x4004_6625;
pub const AFT_ITEM_RETRIGGER_SET: u32 = 0x4004_6629;
pub const AFT_ITEM_EXEC_STATUS_GET: u32 = 0xc004_662b;
pub const AFT_ITEM_SEN_RESOLUTION_GET: u32 = 0xc004_662c;
pub const AFT_ITEM_SEN_RESOLUTION_SET: u32 = 0x4004_662c;
pub const AFT_ITEM_BACKLASH_COMP_GET: u32 = 0xc004_6630;
pub const AFT_ITEM_BACKLASH_COMP_SET: u32 = 0x4004_6630;

// ============================================================================
// Exact `[V]` `#[repr(C)]` Kernel ABI Structs
// ============================================================================

/// 20-byte (`0x14`) payload for `ISPT_ITEM_MOTOR_{IRIS,FOCUS,ZOOM}` (`12` §4.2).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsptMotorCmd {
    /// `0x00`: Motor sub-command enum (`cmd_type`, NOT `isp_id`).
    pub cmd_type: u32,
    /// `0x04`: Input arguments `arg[0..2]`.
    pub arg: [u32; 2],
    /// `0x0c`: GET output values `data[0..2]` (NOT copied back on SET!).
    pub data: [u32; 2],
}

const _: () = assert!(std::mem::size_of::<IsptMotorCmd>() == ISPT_MOTOR_CMD_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptMotorCmd, cmd_type) == 0x00);
const _: () = assert!(std::mem::offset_of!(IsptMotorCmd, arg) == 0x04);
const _: () = assert!(std::mem::offset_of!(IsptMotorCmd, data) == 0x0c);

/// 132-byte (`0x84`) payload for `ISPT_ITEM_MOTOR_MISC` (`12` §4.2).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsptMotorMiscCmd {
    /// `0x00`: Misc sub-command enum (`cmd_type`, NOT `isp_id`).
    pub cmd_type: u32,
    /// `0x04`: Input words `arg[0..16]`.
    pub arg: [u32; 16],
    /// `0x44`: GET output words `data[0..16]` (NOT copied back on SET!).
    pub data: [u32; 16],
}

const _: () = assert!(std::mem::size_of::<IsptMotorMiscCmd>() == ISPT_MOTOR_MISC_CMD_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptMotorMiscCmd, cmd_type) == 0x00);
const _: () = assert!(std::mem::offset_of!(IsptMotorMiscCmd, arg) == 0x04);
const _: () = assert!(std::mem::offset_of!(IsptMotorMiscCmd, data) == 0x44);

/// 16-byte payload for `AFT_ITEM_STEP_SIZE` (`0x25`, `12` §4.3).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AftStepSize {
    pub id: u32,
    pub rough: u32,
    pub fine: u32,
    pub final_step: u32,
}

const _: () = assert!(std::mem::size_of::<AftStepSize>() == 16);
const _: () = assert!(std::mem::offset_of!(AftStepSize, id) == 0x00);
const _: () = assert!(std::mem::offset_of!(AftStepSize, rough) == 0x04);
const _: () = assert!(std::mem::offset_of!(AftStepSize, fine) == 0x08);
const _: () = assert!(std::mem::offset_of!(AftStepSize, final_step) == 0x0c);

/// 20-byte payload for `AFT_ITEM_EXEC_STATUS` (`0x2b`, `12` §4.3).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AftExecStatus {
    pub id: u32,
    pub status: u32,
    pub reserved: [u32; 3],
}

const _: () = assert!(std::mem::size_of::<AftExecStatus>() == 20);
const _: () = assert!(std::mem::offset_of!(AftExecStatus, id) == 0x00);
const _: () = assert!(std::mem::offset_of!(AftExecStatus, status) == 0x04);
const _: () = assert!(std::mem::offset_of!(AftExecStatus, reserved) == 0x08);

/// 2052-byte (`0x804`) payload for `ISPT_ITEM_VA_DATA` (`0xc004631e`, `12` §4.3).
///
/// Each filter bank spans `0x200` (512) bytes at verified offsets `0x004`, `0x204`,
/// `0x404`, `0x604`, ensuring the full 2052-byte kernel copy never overflows.
// TODO(side-a): `12-ptz-af-lighting.md` §4.3 lists 512-byte bank spans (`0x004..0x203`,
// `0x204..0x403`, `0x404..0x603`, `0x604..0x803`, total 2052 B) while annotating `[u32; 64]`
// (256 B); confirm whether each 512 B bank is `[u32; 128]` (e.g. 2 frames or 16x8) or `[u64; 64]`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsptVaData {
    pub id: u32,
    pub g1_h: [u32; 128],
    pub g1_v: [u32; 128],
    pub g2_h: [u32; 128],
    pub g2_v: [u32; 128],
}

const _: () = assert!(std::mem::size_of::<IsptVaData>() == ISPT_VA_DATA_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptVaData, id) == 0x000);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g1_h) == 0x004);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g1_v) == 0x204);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g2_h) == 0x404);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g2_v) == 0x604);

impl IsptVaData {
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            id: isp_id,
            g1_h: [0; 128],
            g1_v: [0; 128],
            g2_h: [0; 128],
            g2_v: [0; 128],
        }
    }

    /// Compute combined 8x8 VA sharpness score (`g1_h + g1_v + g2_h + g2_v`, `12` §4.3).
    pub fn sharpness_grid(&self) -> [u32; 64] {
        let mut out = [0u32; 64];
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = self.g1_h[i]
                .saturating_add(self.g1_v[i])
                .saturating_add(self.g2_h[i])
                .saturating_add(self.g2_v[i]);
        }
        out
    }
}

// ============================================================================
// High-Level Lens / AF Trait & Types
// ============================================================================

/// Autofocus sweep execution state (`AFT_ITEM_EXEC_STATUS`, `12` §4.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfExecStatus {
    /// `0`: AF sweep running or idle.
    RunningOrIdle,
    /// `1`: AF converged / done.
    Converged,
    /// `0x20`: Exceeded `max_count` iterations.
    MaxCountExceeded,
    /// Any other raw status code.
    Unknown(u32),
}

impl AfExecStatus {
    pub const fn from_raw(raw: u32) -> Self {
        match raw {
            0 => Self::RunningOrIdle,
            1 => Self::Converged,
            0x20 => Self::MaxCountExceeded,
            other => Self::Unknown(other),
        }
    }
}

/// Valid step range for an optical axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LensRange {
    pub min: u16,
    pub max: u16,
}

/// Lens driver capabilities (`ISPT_ITEM_MOTOR_MISC` GET `2`, `12` §4.2C).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LensCapabilities {
    pub has_focus: bool,
    pub has_zoom: bool,
    pub has_iris: bool,
    pub has_ircut: bool,
}

impl LensCapabilities {
    pub const fn from_mask(mask: u32) -> Self {
        Self {
            has_focus: (mask & 0x01) != 0,
            has_zoom: (mask & 0x02) != 0,
            has_iris: (mask & 0x04) != 0,
            has_ircut: (mask & 0x08) != 0,
        }
    }
}

/// Hardware-agnostic motorized optical zoom & autofocus trait (`12-ptz-af-lighting.md` §6.2).
pub trait LensMotor {
    fn zoom_pos(&self) -> Result<u16>;
    fn zoom_to(&self, target_pos: u16) -> Result<()>;
    fn zoom_step(&self, delta: i32) -> Result<u16>;
    fn stop_zoom(&self) -> Result<()>;
    fn focus_pos(&self) -> Result<u16>;
    fn focus_range(&self) -> Result<LensRange>;
    fn focus_to(&self, target_pos: u16) -> Result<()>;
    fn focus_step(&self, delta: i32) -> Result<u16>;
    fn stop_focus(&self) -> Result<()>;
    fn is_zoom_busy(&self) -> Result<bool>;
    fn is_focus_busy(&self) -> Result<bool>;
    fn trigger_autofocus(&self) -> Result<()>;
    fn af_status(&self) -> Result<AfExecStatus>;
}

/// Low-level `/dev/nvt_isp` motor/AF ioctl transport (real [`IspDevice`] or host test double).
pub trait MotorIoctl {
    fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()>;
    fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()>;
    fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()>;
    fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()>;
    fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()>;
    fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()>;
    fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()>;
    fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()>;
    fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()>;
    fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()>;
}

impl MotorIoctl for IspDevice {
    fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()> {
        self.ioctl_raw(cmd, (payload as *mut IsptMotorCmd).cast())
    }

    fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()> {
        // NOTE: `nvt_isp.ko` never calls `copy_to_user` on SET (`0x4004xxxx`).
        // Copy to a local scratch struct so callers can never observe stale SET output fields.
        let mut scratch = *payload;
        self.ioctl_raw(cmd, (&raw mut scratch).cast())
    }

    fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()> {
        self.ioctl_raw(
            ISPT_ITEM_MOTOR_MISC_GET,
            (payload as *mut IsptMotorMiscCmd).cast(),
        )
    }

    fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()> {
        let mut scratch = *payload;
        self.ioctl_raw(ISPT_ITEM_MOTOR_MISC_SET, (&raw mut scratch).cast())
    }

    fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()> {
        self.ioctl_raw(cmd, (payload as *mut IspU32Param).cast())
    }

    fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()> {
        let mut scratch = *payload;
        self.ioctl_raw(cmd, (&raw mut scratch).cast())
    }

    fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()> {
        self.ioctl_raw(AFT_ITEM_STEP_SIZE_GET, (payload as *mut AftStepSize).cast())
    }

    fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()> {
        let mut scratch = *payload;
        self.ioctl_raw(AFT_ITEM_STEP_SIZE_SET, (&raw mut scratch).cast())
    }

    fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()> {
        self.ioctl_raw(
            AFT_ITEM_EXEC_STATUS_GET,
            (payload as *mut AftExecStatus).cast(),
        )
    }

    fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()> {
        self.ioctl_raw(ISPT_ITEM_VA_DATA_GET, (payload as *mut IsptVaData).cast())
    }
}

impl<T: MotorIoctl + ?Sized> MotorIoctl for &T {
    fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()> {
        (**self).motor_cmd_get(cmd, payload)
    }
    fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()> {
        (**self).motor_cmd_set(cmd, payload)
    }
    fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()> {
        (**self).motor_misc_get(payload)
    }
    fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()> {
        (**self).motor_misc_set(payload)
    }
    fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()> {
        (**self).af_u32_get(cmd, payload)
    }
    fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()> {
        (**self).af_u32_set(cmd, payload)
    }
    fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()> {
        (**self).af_step_size_get(payload)
    }
    fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()> {
        (**self).af_step_size_set(payload)
    }
    fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()> {
        (**self).af_exec_status_get(payload)
    }
    fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()> {
        (**self).va_data_get(payload)
    }
}

/// `/dev/nvt_isp` motorized lens & autofocus controller (`nvt_af.ko` + `nvt_mtr_an41908.ko`).
#[derive(Debug)]
pub struct NvtIspMotor<T> {
    dev: T,
    isp_id: u32,
}

impl<T: MotorIoctl> NvtIspMotor<T> {
    /// Wrap an [`IspDevice`] (or `&IspDevice` / test double) for ISP channel `isp_id` (`0`).
    pub fn new(dev: T, isp_id: u32) -> Self {
        Self { dev, isp_id }
    }

    pub fn driver_name(&self) -> Result<String> {
        let mut cmd = IsptMotorMiscCmd {
            cmd_type: MOTOR_MISC_GET_DRIVER_NAME,
            ..IsptMotorMiscCmd::default()
        };
        self.dev.motor_misc_get(&mut cmd)?;
        let mut bytes = Vec::with_capacity(64);
        for word in cmd.data {
            bytes.extend_from_slice(&word.to_ne_bytes());
        }
        let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
        Ok(String::from_utf8_lossy(&bytes[..end]).into_owned())
    }

    pub fn capabilities(&self) -> Result<LensCapabilities> {
        let mut cmd = IsptMotorMiscCmd {
            cmd_type: MOTOR_MISC_GET_CAPABILITY,
            ..IsptMotorMiscCmd::default()
        };
        self.dev.motor_misc_get(&mut cmd)?;
        Ok(LensCapabilities::from_mask(cmd.data[0]))
    }

    /// Home/initialize focus motor (async, `12` §4.2A).
    pub fn init_focus(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_INIT,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    /// Home/initialize zoom motor (async, `12` §4.2B).
    pub fn init_zoom(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_SET_INIT,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_ZOOM_SET, &cmd)
    }

    /// Move focus synchronously to `target_pos` (`cmd_type = 5`, blocking, `12` §4.2A).
    pub fn set_focus_sync(&self, target_pos: u16) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_POS_SYNC,
            arg: [u32::from(target_pos), 0],
            data: [0; 2],
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    /// Move focus asynchronously to `target_pos` (`cmd_type = 6`, `12` §4.2A).
    pub fn set_focus_async(&self, target_pos: u16) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_POS_ASYNC,
            arg: [u32::from(target_pos), 0],
            data: [0; 2],
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    /// Enable or disable `nvt_af.ko` (`AFT_ITEM_ENABLE`, `12` §4.3).
    pub fn set_af_enabled(&self, enable: bool) -> Result<()> {
        let param = IspU32Param {
            id: self.isp_id,
            val: u32::from(enable),
        };
        self.dev.af_u32_set(AFT_ITEM_ENABLE_SET, &param)
    }

    /// Configure 3-stage AF search step sizes (`AFT_ITEM_STEP_SIZE`, `12` §4.3).
    pub fn set_af_step_size(&self, rough: u32, fine: u32, final_step: u32) -> Result<()> {
        let param = AftStepSize {
            id: self.isp_id,
            rough,
            fine,
            final_step,
        };
        self.dev.af_step_size_set(&param)
    }

    /// Configure AF sensor resolution preset (`0..=11`, `AFT_ITEM_SEN_RESOLUTION`, `12` §4.3).
    pub fn set_af_sen_resolution(&self, resolution: u32) -> Result<()> {
        if resolution > 11 {
            return Err(BoardError::InvalidArgument(format!(
                "AF sensor resolution preset {resolution} exceeds 11"
            )));
        }
        let param = IspU32Param {
            id: self.isp_id,
            val: resolution,
        };
        self.dev.af_u32_set(AFT_ITEM_SEN_RESOLUTION_SET, &param)
    }

    /// Read raw 8x8 hardware VA contrast grid (`ISPT_ITEM_VA_DATA`, `12` §4.3).
    pub fn read_va_grid(&self) -> Result<[u32; 64]> {
        let mut va = IsptVaData::zeroed(self.isp_id);
        self.dev.va_data_get(&mut va)?;
        Ok(va.sharpness_grid())
    }

    /// Switch the AN41908/MS41929 integrated IR-cut solenoid (`ISPT_ITEM_MOTOR_MISC` SET `5`, `12` §4.2C).
    pub fn set_ircut(&self, night: bool, pulse_ms: u32) -> Result<()> {
        if pulse_ms > MOTOR_IRCUT_MAX_PULSE_MS {
            return Err(BoardError::InvalidArgument(format!(
                "AN41908 IR-cut pulse {pulse_ms} ms exceeds max {MOTOR_IRCUT_MAX_PULSE_MS} ms"
            )));
        }
        let mut cmd = IsptMotorMiscCmd {
            cmd_type: MOTOR_MISC_SET_IRCUT,
            ..IsptMotorMiscCmd::default()
        };
        cmd.arg[0] = u32::from(night);
        cmd.arg[1] = pulse_ms;
        self.dev.motor_misc_set(&cmd)
    }
}

impl<T: MotorIoctl> LensMotor for NvtIspMotor<T> {
    fn zoom_pos(&self) -> Result<u16> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_GET_POS,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_get(ISPT_ITEM_MOTOR_ZOOM_GET, &mut cmd)?;
        Ok((cmd.data[0] & 0xFFFF) as u16)
    }

    fn zoom_to(&self, target_pos: u16) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_SET_POS,
            arg: [u32::from(target_pos), 0],
            data: [0; 2],
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_ZOOM_SET, &cmd)
    }

    fn zoom_step(&self, delta: i32) -> Result<u16> {
        let cur = i32::from(self.zoom_pos()?);
        let target = cur.saturating_add(delta).clamp(0, i32::from(u16::MAX)) as u16;
        self.zoom_to(target)?;
        Ok(target)
    }

    fn stop_zoom(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_SET_STOP,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_ZOOM_SET, &cmd)
    }

    fn focus_pos(&self) -> Result<u16> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_GET_POS,
            ..IsptMotorCmd::default()
        };
        self.dev
            .motor_cmd_get(ISPT_ITEM_MOTOR_FOCUS_GET, &mut cmd)?;
        Ok((cmd.data[0] & 0xFFFF) as u16)
    }

    fn focus_range(&self) -> Result<LensRange> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_GET_RANGE,
            ..IsptMotorCmd::default()
        };
        self.dev
            .motor_cmd_get(ISPT_ITEM_MOTOR_FOCUS_GET, &mut cmd)?;
        Ok(LensRange {
            min: (cmd.data[0] & 0xFFFF) as u16,
            max: (cmd.data[1] & 0xFFFF) as u16,
        })
    }

    fn focus_to(&self, target_pos: u16) -> Result<()> {
        self.set_focus_async(target_pos)
    }

    fn focus_step(&self, delta: i32) -> Result<u16> {
        let cur = i32::from(self.focus_pos()?);
        let range = self.focus_range()?;
        let target = cur
            .saturating_add(delta)
            .clamp(i32::from(range.min), i32::from(range.max)) as u16;
        self.focus_to(target)?;
        Ok(target)
    }

    fn stop_focus(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_STOP,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    fn is_zoom_busy(&self) -> Result<bool> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_GET_BUSY,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_get(ISPT_ITEM_MOTOR_ZOOM_GET, &mut cmd)?;
        Ok(cmd.data[0] != 0)
    }

    fn is_focus_busy(&self) -> Result<bool> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_GET_BUSY,
            ..IsptMotorCmd::default()
        };
        self.dev
            .motor_cmd_get(ISPT_ITEM_MOTOR_FOCUS_GET, &mut cmd)?;
        Ok(cmd.data[0] != 0)
    }

    fn trigger_autofocus(&self) -> Result<()> {
        let param = IspU32Param {
            id: self.isp_id,
            val: 1,
        };
        self.dev.af_u32_set(AFT_ITEM_RETRIGGER_SET, &param)
    }

    fn af_status(&self) -> Result<AfExecStatus> {
        let mut st = AftExecStatus {
            id: self.isp_id,
            ..AftExecStatus::default()
        };
        self.dev.af_exec_status_get(&mut st)?;
        Ok(AfExecStatus::from_raw(st.status))
    }
}

// ============================================================================
// MockLensMotor (Host tests & `--dry-run-mock`)
// ============================================================================

#[derive(Debug)]
struct MockLensState {
    zoom_pos: u16,
    zoom_max: u16,
    focus_pos: u16,
    focus_range: LensRange,
    af_status: AfExecStatus,
    af_triggers: u32,
}

/// Thread-safe mock implementing [`LensMotor`].
#[derive(Debug)]
pub struct MockLensMotor {
    state: Mutex<MockLensState>,
}

impl Default for MockLensMotor {
    fn default() -> Self {
        Self::new(1171, LensRange { min: 0, max: 3020 })
    }
}

impl MockLensMotor {
    pub fn new(zoom_max: u16, focus_range: LensRange) -> Self {
        Self {
            state: Mutex::new(MockLensState {
                zoom_pos: 0,
                zoom_max,
                focus_pos: focus_range.min,
                focus_range,
                af_status: AfExecStatus::Converged,
                af_triggers: 0,
            }),
        }
    }

    pub fn af_trigger_count(&self) -> u32 {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .af_triggers
    }
}

impl LensMotor for MockLensMotor {
    fn zoom_pos(&self) -> Result<u16> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .zoom_pos)
    }

    fn zoom_to(&self, target_pos: u16) -> Result<()> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.zoom_pos = target_pos.min(st.zoom_max);
        Ok(())
    }

    fn zoom_step(&self, delta: i32) -> Result<u16> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let target = i32::from(st.zoom_pos)
            .saturating_add(delta)
            .clamp(0, i32::from(st.zoom_max)) as u16;
        st.zoom_pos = target;
        Ok(target)
    }

    fn stop_zoom(&self) -> Result<()> {
        Ok(())
    }

    fn focus_pos(&self) -> Result<u16> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .focus_pos)
    }

    fn focus_range(&self) -> Result<LensRange> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .focus_range)
    }

    fn focus_to(&self, target_pos: u16) -> Result<()> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.focus_pos = target_pos.clamp(st.focus_range.min, st.focus_range.max);
        Ok(())
    }

    fn focus_step(&self, delta: i32) -> Result<u16> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let target = i32::from(st.focus_pos)
            .saturating_add(delta)
            .clamp(i32::from(st.focus_range.min), i32::from(st.focus_range.max))
            as u16;
        st.focus_pos = target;
        Ok(target)
    }

    fn stop_focus(&self) -> Result<()> {
        Ok(())
    }

    fn is_zoom_busy(&self) -> Result<bool> {
        Ok(false)
    }

    fn is_focus_busy(&self) -> Result<bool> {
        Ok(false)
    }

    fn trigger_autofocus(&self) -> Result<()> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.af_triggers += 1;
        st.af_status = AfExecStatus::Converged;
        Ok(())
    }

    fn af_status(&self) -> Result<AfExecStatus> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .af_status)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockMotorIoctl {
        zoom_pos: Mutex<u16>,
        focus_pos: Mutex<u16>,
        af_status: Mutex<u32>,
        calls: Mutex<Vec<(u32, u32)>>,
    }

    impl MockMotorIoctl {
        fn new() -> Self {
            Self {
                zoom_pos: Mutex::new(100),
                focus_pos: Mutex::new(500),
                af_status: Mutex::new(1),
                calls: Mutex::new(Vec::new()),
            }
        }
    }

    impl MotorIoctl for MockMotorIoctl {
        fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.cmd_type));
            match (cmd, payload.cmd_type) {
                (ISPT_ITEM_MOTOR_ZOOM_GET, MOTOR_ZOOM_GET_POS) => {
                    payload.data[0] = u32::from(*self.zoom_pos.lock().unwrap()) | (1 << 16);
                }
                (ISPT_ITEM_MOTOR_ZOOM_GET, MOTOR_ZOOM_GET_BUSY) => {
                    payload.data[0] = 0;
                }
                (ISPT_ITEM_MOTOR_FOCUS_GET, MOTOR_FOCUS_GET_POS) => {
                    payload.data[0] = u32::from(*self.focus_pos.lock().unwrap()) | (1 << 16);
                }
                (ISPT_ITEM_MOTOR_FOCUS_GET, MOTOR_FOCUS_GET_RANGE) => {
                    payload.data[0] = 50;
                    payload.data[1] = 2000;
                }
                (ISPT_ITEM_MOTOR_FOCUS_GET, MOTOR_FOCUS_GET_BUSY) => {
                    payload.data[0] = 1;
                }
                _ => {}
            }
            Ok(())
        }

        fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.cmd_type));
            match (cmd, payload.cmd_type) {
                (ISPT_ITEM_MOTOR_ZOOM_SET, MOTOR_ZOOM_SET_POS) => {
                    *self.zoom_pos.lock().unwrap() = payload.arg[0] as u16;
                }
                (
                    ISPT_ITEM_MOTOR_FOCUS_SET,
                    MOTOR_FOCUS_SET_POS_ASYNC | MOTOR_FOCUS_SET_POS_SYNC,
                ) => {
                    *self.focus_pos.lock().unwrap() = payload.arg[0] as u16;
                }
                _ => {}
            }
            Ok(())
        }

        fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((ISPT_ITEM_MOTOR_MISC_GET, payload.cmd_type));
            match payload.cmd_type {
                MOTOR_MISC_GET_DRIVER_NAME => {
                    let name = b"RELMON-MS41929\0\0";
                    for (i, &chunk) in name.as_chunks::<4>().0.iter().enumerate() {
                        payload.data[i] = u32::from_ne_bytes(chunk);
                    }
                }
                MOTOR_MISC_GET_CAPABILITY => {
                    payload.data[0] = 0x0f;
                }
                _ => {}
            }
            Ok(())
        }

        fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((ISPT_ITEM_MOTOR_MISC_SET, payload.cmd_type));
            Ok(())
        }

        fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.id));
            Ok(())
        }

        fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.val));
            if cmd == AFT_ITEM_RETRIGGER_SET && payload.val == 1 {
                *self.af_status.lock().unwrap() = 0;
            }
            Ok(())
        }

        fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((AFT_ITEM_STEP_SIZE_GET, payload.id));
            Ok(())
        }

        fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((AFT_ITEM_STEP_SIZE_SET, payload.rough));
            Ok(())
        }

        fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((AFT_ITEM_EXEC_STATUS_GET, payload.id));
            payload.status = *self.af_status.lock().unwrap();
            Ok(())
        }

        fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((ISPT_ITEM_VA_DATA_GET, payload.id));
            payload.g1_h[0] = 10;
            payload.g1_v[0] = 20;
            payload.g2_h[0] = 30;
            payload.g2_v[0] = 40;
            Ok(())
        }
    }

    #[test]
    fn nvt_isp_motor_issues_verified_ioctls_and_masks_pos_flags() {
        let ioctl = MockMotorIoctl::new();
        let motor = NvtIspMotor::new(&ioctl, 0);

        assert_eq!(motor.driver_name().unwrap(), "RELMON-MS41929");
        let caps = motor.capabilities().unwrap();
        assert!(caps.has_focus && caps.has_zoom && caps.has_iris && caps.has_ircut);

        // Low 16 bits extracted cleanly (upper flag bits stripped)
        assert_eq!(motor.zoom_pos().unwrap(), 100);
        assert_eq!(motor.zoom_step(25).unwrap(), 125);
        assert_eq!(motor.zoom_pos().unwrap(), 125);

        assert_eq!(motor.focus_pos().unwrap(), 500);
        assert_eq!(
            motor.focus_range().unwrap(),
            LensRange { min: 50, max: 2000 }
        );
        assert_eq!(motor.focus_step(-600).unwrap(), 50); // clamped to min
        assert!(motor.is_focus_busy().unwrap());
        assert!(!motor.is_zoom_busy().unwrap());

        motor.set_af_enabled(true).unwrap();
        motor.set_af_step_size(16, 4, 1).unwrap();
        motor.set_af_sen_resolution(5).unwrap();
        assert!(motor.set_af_sen_resolution(12).is_err());

        assert_eq!(motor.af_status().unwrap(), AfExecStatus::Converged);
        motor.trigger_autofocus().unwrap();
        assert_eq!(motor.af_status().unwrap(), AfExecStatus::RunningOrIdle);

        let va = motor.read_va_grid().unwrap();
        assert_eq!(va[0], 100);

        assert!(motor.set_ircut(true, 1001).is_err());
        motor.set_ircut(true, 300).unwrap();
    }

    #[test]
    fn mock_lens_motor_clamps_steps_and_counts_af_triggers() {
        let mock = MockLensMotor::default();
        assert_eq!(mock.zoom_step(100).unwrap(), 100);
        assert_eq!(mock.zoom_step(-500).unwrap(), 0);
        assert_eq!(mock.focus_step(5000).unwrap(), 3020);
        mock.trigger_autofocus().unwrap();
        assert_eq!(mock.af_trigger_count(), 1);
        assert_eq!(mock.af_status().unwrap(), AfExecStatus::Converged);
    }
}
