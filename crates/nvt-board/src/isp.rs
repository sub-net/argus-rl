//! `/dev/nvt_isp` ioctl wrapper for AE / AWB / IQ tuning reload, scalar IQ/AE controls,
//! and `AET_ITEM_STATUS` telemetry.
//!
//! Reference: `abi-spec/09-board-peripherals.md` §3.2–3.5.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use crate::af::{ISPT_ITEM_VA_DATA_GET, ISPT_ITEM_VA_INDEP_DATA_GET, IsptVaData, IsptVaIndepData};
use crate::md::{ISPT_ITEM_MD_DATA, ISPT_ITEM_MD_STA, IsptMdData, IsptMdSta, MD_GRID_BLOCKS};
use crate::sensor::IspProfile;
use crate::{BoardError, BoardPaths, Result};

/// Reload AE tuning from INI `.cfg` (`_IOW('e', 0x02, 4)`, 260 B payload).
pub const AE_IOC_RLD_CONFIG: u32 = 0x4004_6502;
/// Reload AWB tuning from INI `.cfg` (`_IOW('w', 0x02, 4)`, 260 B payload).
pub const AWB_IOC_RLD_CONFIG: u32 = 0x4004_7702;
/// Reload IQ tuning from INI `.cfg` (`_IOW('q', 0x02, 4)`, 260 B payload).
pub const IQ_IOC_RLD_CONFIG: u32 = 0x4004_7102;

/// Reload AE tuning from binary `.dtb` (`_IOW('e', 0x03, 4)`, 520 B `IspDtsiInfo` payload).
pub const AE_IOC_RLD_DTSI: u32 = 0x4004_6503;
/// Reload AF tuning from binary `.dtb` (`_IOW('f', 0x03, 4)`, 520 B `IspDtsiInfo` payload).
pub const AF_IOC_RLD_DTSI: u32 = 0x4004_6603;
/// Reload AWB tuning from binary `.dtb` (`_IOW('w', 0x03, 4)`, 520 B `IspDtsiInfo` payload).
pub const AWB_IOC_RLD_DTSI: u32 = 0x4004_7703;
/// Reload IQ tuning from binary `.dtb` (`_IOW('q', 0x03, 4)`, 520 B `IspDtsiInfo` payload).
pub const IQ_IOC_RLD_DTSI: u32 = 0x4004_7103;

/// Read current AE status block (`AET_ITEM_STATUS`, `_IOWR('e', 0x2b, 4)`, 1096 B payload).
pub const AE_IOC_GET_STATUS: u32 = 0xc004_652b;

/// AE anti-flicker frequency (`0` = 50 Hz, `1` = 60 Hz, `2` = auto/off, 8 B payload, §3.5C).
pub const AET_ITEM_FREQUENCY_GET: u32 = 0xc004_650c;
pub const AET_ITEM_FREQUENCY_SET: u32 = 0x4004_650c;

/// AE exposure value bias (`0..=32`, default `16` = 0 EV, 8 B payload, §3.5C).
pub const AET_ITEM_EV_GET: u32 = 0xc004_650e;
pub const AET_ITEM_EV_SET: u32 = 0x4004_650e;

/// IQ WDR structured parameter block (`744 B / 0x2e8`, Read-Modify-Write, §3.5B).
pub const IQT_ITEM_WDR_PARAM_GET: u32 = 0xc004_712d;
pub const IQT_ITEM_WDR_PARAM_SET: u32 = 0x4004_712d;

/// Payload size in bytes for [`IqtWdrParam`] (`0x2e8`).
pub const IQT_WDR_PARAM_SIZE: usize = 0x2e8;

/// Default neutral AE EV bias (`16` = 0 EV, range `0..=32`, §3.5C).
pub const DEFAULT_AE_EV: u32 = 16;

/// IQ 2D noise reduction level (`0..=200`, default `100`, 8 B payload, §3.5A).
pub const IQT_ITEM_NR_LV_GET: u32 = 0xc004_710a;
pub const IQT_ITEM_NR_LV_SET: u32 = 0x4004_710a;

/// IQ edge/sharpness level (`0..=200`, default `100`, 8 B payload, §3.5A).
pub const IQT_ITEM_SHARPNESS_LV_GET: u32 = 0xc004_710b;
pub const IQT_ITEM_SHARPNESS_LV_SET: u32 = 0x4004_710b;

/// IQ color saturation scalar control (`0..=200`, `0` = grayscale, `100` = neutral, 8 B payload, §3.5A).
pub const IQT_ITEM_SATURATION_LV_GET: u32 = 0xc004_710c;
pub const IQT_ITEM_SATURATION_LV_SET: u32 = 0x4004_710c;

/// IQ luminance contrast level (`0..=200`, default `100`, 8 B payload, §3.5A).
pub const IQT_ITEM_CONTRAST_LV_GET: u32 = 0xc004_710d;
pub const IQT_ITEM_CONTRAST_LV_SET: u32 = 0x4004_710d;

/// IQ brightness offset (`0..=200`, default `100`, 8 B payload, §3.5A).
pub const IQT_ITEM_BRIGHTNESS_LV_GET: u32 = 0xc004_710e;
pub const IQT_ITEM_BRIGHTNESS_LV_SET: u32 = 0x4004_710e;

/// IQ night mode scalar control (`0` = day/color, `1` = night/monochrome, 8 B payload, §3.5A).
pub const IQT_ITEM_NIGHT_MODE_GET: u32 = 0xc004_710f;
pub const IQT_ITEM_NIGHT_MODE_SET: u32 = 0x4004_710f;

/// IQ image effect selector (`0` = off, `1` = B&W, `0..=11`, 8 B payload, §3.5A).
pub const IQT_ITEM_IMAGEEFFECT_GET: u32 = 0xc004_7112;
pub const IQT_ITEM_IMAGEEFFECT_SET: u32 = 0x4004_7112;

/// IQ 3D temporal NR strength (`0..=200`, default `100`, 8 B payload, §3.5A).
pub const IQT_ITEM_3DNR_LV_GET: u32 = 0xc004_7116;
pub const IQT_ITEM_3DNR_LV_SET: u32 = 0x4004_7116;

/// Lightweight synced AE Light Value readout (`0xc0046326`, 8 B payload, §3.5E).
pub const ISPT_ITEM_LV_GET: u32 = 0xc004_6326;

/// Sensor-level H-mirror / V-flip (`12 B`: `{ id, mirror, flip }`, §3.5E).
pub const ISPT_ITEM_SENSOR_DIRECTION_GET: u32 = 0xc004_632c;
pub const ISPT_ITEM_SENSOR_DIRECTION_SET: u32 = 0x4004_632c;

/// Board `dvr.xml` software-CDS mode value (`09-board-peripherals.md` §3.4).
pub const SUPPORT_SOFTWARE_CDS: u32 = 3;

/// Default neutral IQ saturation level (`09-board-peripherals.md` §3.5A).
pub const DEFAULT_SATURATION_LV: u32 = 100;

/// Hardware sequencing delay (ms) between IR-cut switch and IR LED on (Day → Night, §3.4C).
pub const C_TO_BW_DELAY_MS: u64 = 300;
/// Hardware sequencing delay (ms) between IR LED off and IR-cut switch (Night → Day, §3.4C).
pub const BW_TO_C_DELAY_MS: u64 = 50;
/// Hardware day/night sequencing mode on `IPC_56064M8MP` (§3.4C).
pub const BW_TO_C_SEQ: u32 = 1;

/// Maximum length of the NUL-terminated path buffer inside [`IspCfgInfo`] and [`IspDtsiInfo`].
pub const ISP_CFG_PATH_LEN: usize = 256;

/// Payload size in bytes for [`IspCfgInfo`] (`0x104`).
pub const ISP_CFG_INFO_SIZE: usize = 260;

/// Payload size in bytes for [`IspDtsiInfo`] (`0x208`).
pub const ISP_DTSI_INFO_SIZE: usize = 520;

/// Payload size in bytes for [`AetStatusRaw`] (`0x448`).
pub const AET_STATUS_SIZE: usize = 0x448;

/// 8-byte scalar control payload (`09-board-peripherals.md` §3.5).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspU32Param {
    pub id: u32,
    pub val: u32,
}

const _: () = assert!(std::mem::size_of::<IspU32Param>() == 8);
const _: () = assert!(std::mem::offset_of!(IspU32Param, id) == 0);
const _: () = assert!(std::mem::offset_of!(IspU32Param, val) == 4);

/// 12-byte sensor mirror/flip payload for `ISPT_ITEM_SENSOR_DIRECTION` (`09` §3.5E).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspSensorDirection {
    pub id: u32,
    pub mirror: u32,
    pub flip: u32,
}

const _: () = assert!(std::mem::size_of::<IspSensorDirection>() == 12);
const _: () = assert!(std::mem::offset_of!(IspSensorDirection, id) == 0);
const _: () = assert!(std::mem::offset_of!(IspSensorDirection, mirror) == 4);
const _: () = assert!(std::mem::offset_of!(IspSensorDirection, flip) == 8);

/// Per-ISO-step auto WDR entry inside [`IqtWdrParam`] (`09-board-peripherals.md` §3.5B).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IqtWdrAutoParam {
    pub strength: u32,
    pub strength_min: u32,
    pub strength_max: u32,
}

const _: () = assert!(std::mem::size_of::<IqtWdrAutoParam>() == 12);

/// 744-byte (`0x2e8`) Read-Modify-Write payload for `IQT_ITEM_WDR_PARAM` (`09` §3.5B).
///
/// Always GET into a zeroed buffer, modify target fields (`enable`, `mode`,
/// `manual_strength`), and SET back to preserve `.cfg` tuning LUTs.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IqtWdrParam {
    /// `0x000`: ISP channel ID (`0` on `IPC_56064M8MP`).
    pub id: u32,
    /// `0x004`: `0` = off, `1` = on.
    pub enable: u32,
    /// `0x008`: `0` = auto by ISO, `1` = manual.
    pub mode: u32,
    /// `0x00c`: Sub-image horizontal blocks.
    pub subimg_size_h: u32,
    /// `0x010`: Sub-image vertical blocks.
    pub subimg_size_v: u32,
    /// `0x014`: Contrast (`128` = neutral).
    pub contrast: u32,
    /// `0x018`: Max gain.
    pub max_gain: u32,
    /// `0x01c`: Min gain.
    pub min_gain: u32,
    /// `0x020`: LUT indices (128 B).
    pub lut_idx: [u32; 32],
    /// `0x0a0`: LUT split points (128 B).
    pub lut_split: [u32; 32],
    /// `0x120`: LUT values (260 B).
    pub lut_val: [u32; 65],
    /// `0x224`: Manual strength (`0..=128`).
    pub manual_strength: u32,
    /// `0x228`: Per-ISO-gain-step auto parameters (192 B, `0x228..0x2e7`).
    pub auto_param: [IqtWdrAutoParam; 16],
}

const _: () = assert!(std::mem::size_of::<IqtWdrParam>() == IQT_WDR_PARAM_SIZE);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, id) == 0x000);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, enable) == 0x004);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, mode) == 0x008);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, subimg_size_h) == 0x00c);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, subimg_size_v) == 0x010);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, contrast) == 0x014);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, max_gain) == 0x018);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, min_gain) == 0x01c);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, lut_idx) == 0x020);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, lut_split) == 0x0a0);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, lut_val) == 0x120);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, manual_strength) == 0x224);
const _: () = assert!(std::mem::offset_of!(IqtWdrParam, auto_param) == 0x228);

impl IqtWdrParam {
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            id: isp_id,
            enable: 0,
            mode: 0,
            subimg_size_h: 0,
            subimg_size_v: 0,
            contrast: 0,
            max_gain: 0,
            min_gain: 0,
            lut_idx: [0; 32],
            lut_split: [0; 32],
            lut_val: [0; 65],
            manual_strength: 0,
            auto_param: [IqtWdrAutoParam {
                strength: 0,
                strength_min: 0,
                strength_max: 0,
            }; 16],
        }
    }
}

/// AE anti-flicker mains frequency selector (`AET_ITEM_FREQUENCY`, `09` §3.5C).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AntiFlicker {
    /// `0` = 50 Hz (`10000` us exposure base).
    Hz50,
    /// `1` = 60 Hz (`8333` us exposure base).
    Hz60,
    /// `2` = auto / off.
    Off,
}

impl AntiFlicker {
    pub const fn as_raw(self) -> u32 {
        match self {
            Self::Hz50 => 0,
            Self::Hz60 => 1,
            Self::Off => 2,
        }
    }

    pub const fn from_raw(raw: u32) -> Option<Self> {
        match raw {
            0 => Some(Self::Hz50),
            1 => Some(Self::Hz60),
            2 => Some(Self::Off),
            _ => None,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Hz50 => "50hz",
            Self::Hz60 => "60hz",
            Self::Off => "off",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "50" | "50hz" => Some(Self::Hz50),
            "60" | "60hz" => Some(Self::Hz60),
            "off" | "auto" | "0" => Some(Self::Off),
            _ => None,
        }
    }
}

/// Runtime ISP image, noise-reduction, orientation, anti-flicker, exposure, and WDR settings
/// (`09-board-peripherals.md` §3.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageSettings {
    /// `IQT_ITEM_BRIGHTNESS_LV` (`0..=200`, `100` = neutral).
    pub brightness: u32,
    /// `IQT_ITEM_CONTRAST_LV` (`0..=200`, `100` = neutral).
    pub contrast: u32,
    /// `IQT_ITEM_SATURATION_LV` (`0..=200`, `0` = grayscale, `100` = neutral).
    pub saturation: u32,
    /// `IQT_ITEM_SHARPNESS_LV` (`0..=200`, `100` = neutral).
    pub sharpness: u32,
    /// `IQT_ITEM_NR_LV` (`0..=200`, `100` = neutral).
    pub nr_2d: u32,
    /// `IQT_ITEM_3DNR_LV` (`0..=200`, `100` = neutral).
    pub nr_3d: u32,
    /// Sensor-level horizontal mirror (`ISPT_ITEM_SENSOR_DIRECTION`).
    pub mirror: bool,
    /// Sensor-level vertical flip (`ISPT_ITEM_SENSOR_DIRECTION`).
    pub flip: bool,
    /// Anti-flicker mains frequency (`AET_ITEM_FREQUENCY`).
    pub anti_flicker: AntiFlicker,
    /// AE exposure bias (`AET_ITEM_EV`, `0..=32`, `16` = 0 EV).
    pub ev: u32,
    /// WDR enable (`IQT_ITEM_WDR_PARAM.enable`).
    pub wdr_enable: bool,
    /// WDR strength: `None` = auto by ISO (`mode = 0`), `Some(0..=128)` = manual (`mode = 1`).
    pub wdr_strength: Option<u32>,
}

impl Default for ImageSettings {
    fn default() -> Self {
        Self {
            brightness: 100,
            contrast: 100,
            saturation: DEFAULT_SATURATION_LV,
            sharpness: 100,
            nr_2d: 100,
            nr_3d: 100,
            mirror: false,
            flip: false,
            anti_flicker: AntiFlicker::Hz50,
            ev: DEFAULT_AE_EV,
            wdr_enable: false,
            wdr_strength: None,
        }
    }
}

impl ImageSettings {
    /// Validate all fields against `09-board-peripherals.md` §3.5 ranges before touching hardware.
    pub fn validate(&self) -> Result<()> {
        validate_level_200("ISP brightness", self.brightness)?;
        validate_level_200("ISP contrast", self.contrast)?;
        validate_level_200("ISP saturation", self.saturation)?;
        validate_level_200("ISP sharpness", self.sharpness)?;
        validate_level_200("ISP 2D NR", self.nr_2d)?;
        validate_level_200("ISP 3DNR", self.nr_3d)?;
        if self.ev > 32 {
            return Err(BoardError::InvalidArgument(format!(
                "AE EV bias {} exceeds 32",
                self.ev
            )));
        }
        if let Some(strength) = self.wdr_strength
            && strength > 128
        {
            return Err(BoardError::InvalidArgument(format!(
                "ISP WDR manual strength {strength} exceeds 128"
            )));
        }
        Ok(())
    }
}

/// 260-byte (`0x104`) payload for `/dev/nvt_isp` `.cfg` reload ioctls (`09-board-peripherals.md` §3.2).
///
/// Note: The kernel ioctl numbers encode `_IOC_SIZE == 4` and the kernel ignores
/// `_IOC_SIZE`, copying the exact byte count from its internal item-size table.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspCfgInfo {
    /// ISP instance ID (`0..=4`; `0` on single-sensor `IPC_56064M8MP`).
    pub id: u32,
    /// NUL-terminated absolute path to the `.cfg` file.
    pub path: [u8; ISP_CFG_PATH_LEN],
}

const _: () = assert!(std::mem::size_of::<IspCfgInfo>() == ISP_CFG_INFO_SIZE);
const _: () = assert!(std::mem::offset_of!(IspCfgInfo, id) == 0);
const _: () = assert!(std::mem::offset_of!(IspCfgInfo, path) == 4);

impl IspCfgInfo {
    /// Build a NUL-terminated `IspCfgInfo` for `isp_id` and `path`.
    pub fn new(isp_id: u32, path: &Path) -> Result<Self> {
        let buf = encode_path_buf(path)?;
        Ok(Self {
            id: isp_id,
            path: buf,
        })
    }

    /// View the NUL-terminated path bytes (excluding the trailing NUL).
    pub fn path_bytes(&self) -> &[u8] {
        cstr_prefix(&self.path)
    }
}

/// 520-byte (`0x208`) verified payload for `/dev/nvt_isp` `*_IOC_RLD_DTSI` ioctls
/// (`09-board-peripherals.md` §3.2).
///
/// The kernel copies a full 520 bytes for `*_IOC_RLD_DTSI`; passing a smaller
/// 260-byte buffer causes kernel memory corruption or `-EFAULT`.
///
/// Note: Stock firmware never uses `isp.dtb` (all shipped sensors load `.cfg`
/// profiles via `*_IOC_RLD_CONFIG`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspDtsiInfo {
    /// `0x000`: ISP channel ID (`0..=4`; `0` on single-sensor `IPC_56064M8MP`).
    pub id: u32,
    /// `0x004`: NUL-terminated FDT node path inside the `.dtb` (e.g. `"/isp/ae/imx290_ae_0"`).
    pub node_path: [u8; ISP_CFG_PATH_LEN],
    /// `0x104`: NUL-terminated filesystem path to the `.dtb` file (e.g. `"/mnt/src/isp/isp.dtb"`).
    pub file_path: [u8; ISP_CFG_PATH_LEN],
    /// `0x204`: Unused/ignored by all four kernel loaders in this firmware; set to `0`.
    pub buf_addr: u32,
}

const _: () = assert!(std::mem::size_of::<IspDtsiInfo>() == ISP_DTSI_INFO_SIZE);
const _: () = assert!(std::mem::offset_of!(IspDtsiInfo, id) == 0x000);
const _: () = assert!(std::mem::offset_of!(IspDtsiInfo, node_path) == 0x004);
const _: () = assert!(std::mem::offset_of!(IspDtsiInfo, file_path) == 0x104);
const _: () = assert!(std::mem::offset_of!(IspDtsiInfo, buf_addr) == 0x204);

impl IspDtsiInfo {
    /// Build a 520-byte `IspDtsiInfo` for `isp_id`, FDT `node_path`, and `.dtb` `file_path`.
    pub fn new(isp_id: u32, node_path: &str, file_path: &Path) -> Result<Self> {
        let node_buf = encode_str_buf(node_path, "ISP DTSI node path")?;
        let file_buf = encode_path_buf(file_path)?;
        Ok(Self {
            id: isp_id,
            node_path: node_buf,
            file_path: file_buf,
            buf_addr: 0,
        })
    }

    /// View the NUL-terminated FDT node path bytes.
    pub fn node_path_bytes(&self) -> &[u8] {
        cstr_prefix(&self.node_path)
    }

    /// View the NUL-terminated `.dtb` filesystem path bytes.
    pub fn file_path_bytes(&self) -> &[u8] {
        cstr_prefix(&self.file_path)
    }
}

/// 1096-byte (`0x448`) verified `AET_ITEM_STATUS` buffer for `ioctl(fd, 0xc004652b, &mut buf)`
/// (`09-board-peripherals.md` §3.3).
///
/// Zero-initialized with `id = isp_id` at byte offset `0x000`.
#[repr(C, align(4))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AetStatusRaw {
    /// `0x000`: ISP channel ID (`0` on `IPC_56064M8MP`).
    pub id: u32,
    /// `0x004`: Light Value numerator (`LV = lv / lv_base`, micro-LV).
    pub lv: u32,
    /// `0x008`: LV denominator (always `1_000_000`).
    pub lv_base: u32,
    /// `0x00c`: Exposure Value numerator (`EV = ev / ev_base`).
    pub ev: u32,
    /// `0x010`: EV denominator (always `1_000_000`).
    pub ev_base: u32,
    /// `0x014`: Current scene luminance `Y`, scaled `0..255`.
    pub cur_lum: u32,
    /// `0x018`: Unused (`0`).
    pub reserved: u32,
    /// `0x01c`: Exposure time in microseconds (`[0]` linear/long, `[1]` SHDR short).
    pub expotime: [u32; 2],
    /// `0x024`: ISO / sensor gain (`100` = 1x; `[0]` linear/long, `[1]` SHDR short).
    pub iso_gain: [u32; 2],
    /// `0x02c`: Target luminance `Y`, scaled `0..255`.
    pub expect_lum: u32,
    /// `0x030`: Over-exposure adjustment offset, scaled `0..255`.
    pub overexp_adj: u32,
    /// `0x034`: Frame rate x 100 (e.g. `2500` = `25.00` fps).
    pub fps: u32,
    /// `0x038`: AE convergence state (`0`=converged, `1`=adjusting, `2`=fast, `3`=clamped).
    pub state_adj: u32,
    /// `0x03c`: Count of over-exposed LA blocks.
    pub overexp_cnt: u32,
    /// `0x040`: Active multi-frame / SHDR frame count (`1`=linear, `2`=2-frame SHDR).
    pub frame_num: u32,
    /// `0x044`: 8x8 downsampled LA luminance grid (256 B per frame).
    pub lum_block: [[u32; 64]; 2],
    /// `0x244`: 64-bin luminance histogram (256 B per frame).
    pub histo: [[u32; 64]; 2],
    /// `0x444`: Aperture / P-iris position (`0` on fixed-iris `IPC_56064M8MP`).
    pub aperture: u32,
}

const _: () = assert!(std::mem::size_of::<AetStatusRaw>() == AET_STATUS_SIZE);
const _: () = assert!(std::mem::align_of::<AetStatusRaw>() >= 4);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, id) == 0x000);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, lv) == 0x004);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, lv_base) == 0x008);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, ev) == 0x00c);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, ev_base) == 0x010);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, cur_lum) == 0x014);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, reserved) == 0x018);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, expotime) == 0x01c);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, iso_gain) == 0x024);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, expect_lum) == 0x02c);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, overexp_adj) == 0x030);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, fps) == 0x034);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, state_adj) == 0x038);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, overexp_cnt) == 0x03c);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, frame_num) == 0x040);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, lum_block) == 0x044);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, histo) == 0x244);
const _: () = assert!(std::mem::offset_of!(AetStatusRaw, aperture) == 0x444);

impl AetStatusRaw {
    /// Create a zero-initialized status buffer with `id = isp_id`.
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            id: isp_id,
            lv: 0,
            lv_base: 0,
            ev: 0,
            ev_base: 0,
            cur_lum: 0,
            reserved: 0,
            expotime: [0; 2],
            iso_gain: [0; 2],
            expect_lum: 0,
            overexp_adj: 0,
            fps: 0,
            state_adj: 0,
            overexp_cnt: 0,
            frame_num: 0,
            lum_block: [[0; 64]; 2],
            histo: [[0; 64]; 2],
            aperture: 0,
        }
    }

    /// Light Value in LV units (`lv / lv_base`, defaulting denominator to `1_000_000`).
    pub fn lv_float(&self) -> f64 {
        let base = if self.lv_base == 0 {
            1_000_000.0
        } else {
            f64::from(self.lv_base)
        };
        f64::from(self.lv) / base
    }
}

/// Ordered ioctl sequence for reloading INI `.cfg` tuning profiles (`09` §3.2 & §3.4C: IQ → AWB → AE).
const RELOAD_CFG_CMDS: [u32; 3] = [IQ_IOC_RLD_CONFIG, AWB_IOC_RLD_CONFIG, AE_IOC_RLD_CONFIG];

/// Ordered ioctl sequence for reloading binary DTSI tuning profiles (IQ → AWB → AE).
const RELOAD_DTSI_CMDS: [u32; 3] = [IQ_IOC_RLD_DTSI, AWB_IOC_RLD_DTSI, AE_IOC_RLD_DTSI];

/// Abstract ISP control interface for day/night switching and telemetry.
///
/// Implemented by [`IspDevice`] on live hardware and [`MockIspControl`] for
/// `--dry-run-mock` and host `x86_64` tests.
pub trait IspControl {
    fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()>;
    fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()>;
    fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()>;
    fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw>;
    fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta>;
    fn get_image_settings(&self, isp_id: u32) -> Result<ImageSettings>;
    fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()>;
    fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData>;
    fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData>;
}

impl<T: IspControl + ?Sized> IspControl for Box<T> {
    fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()> {
        (**self).reload_profile(isp_id, profile)
    }

    fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()> {
        (**self).set_night_mode(isp_id, night)
    }

    fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()> {
        (**self).set_saturation(isp_id, level)
    }

    fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
        (**self).poll_ae_status(isp_id)
    }

    fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta> {
        (**self).poll_md_sta(isp_id)
    }

    fn get_image_settings(&self, isp_id: u32) -> Result<ImageSettings> {
        (**self).get_image_settings(isp_id)
    }

    fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()> {
        (**self).apply_image_settings(isp_id, settings)
    }

    fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData> {
        (**self).get_va_data(isp_id)
    }

    fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData> {
        (**self).get_va_indep_data(isp_id)
    }
}

impl<T: IspControl + ?Sized> IspControl for std::sync::Arc<T> {
    fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()> {
        (**self).reload_profile(isp_id, profile)
    }

    fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()> {
        (**self).set_night_mode(isp_id, night)
    }

    fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()> {
        (**self).set_saturation(isp_id, level)
    }

    fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
        (**self).poll_ae_status(isp_id)
    }

    fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta> {
        (**self).poll_md_sta(isp_id)
    }

    fn get_image_settings(&self, isp_id: u32) -> Result<ImageSettings> {
        (**self).get_image_settings(isp_id)
    }

    fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()> {
        (**self).apply_image_settings(isp_id, settings)
    }

    fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData> {
        (**self).get_va_data(isp_id)
    }

    fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData> {
        (**self).get_va_indep_data(isp_id)
    }
}

impl<T: IspControl + ?Sized> IspControl for &T {
    fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()> {
        (**self).reload_profile(isp_id, profile)
    }

    fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()> {
        (**self).set_night_mode(isp_id, night)
    }

    fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()> {
        (**self).set_saturation(isp_id, level)
    }

    fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
        (**self).poll_ae_status(isp_id)
    }

    fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta> {
        (**self).poll_md_sta(isp_id)
    }

    fn get_image_settings(&self, isp_id: u32) -> Result<ImageSettings> {
        (**self).get_image_settings(isp_id)
    }

    fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()> {
        (**self).apply_image_settings(isp_id, settings)
    }

    fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData> {
        (**self).get_va_data(isp_id)
    }

    fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData> {
        (**self).get_va_indep_data(isp_id)
    }
}

/// RAII handle to `/dev/nvt_isp`.
#[derive(Debug)]
pub struct IspDevice {
    file: File,
    path: PathBuf,
}

impl IspDevice {
    /// Open `/dev/nvt_isp` (`O_RDWR`) at `paths.isp_dev`.
    pub fn open(paths: &BoardPaths) -> Result<Self> {
        Self::open_path(&paths.isp_dev)
    }

    /// Open an ISP character device at a specific path (`O_RDWR`).
    pub fn open_path(path: impl Into<PathBuf>) -> Result<Self> {
        let path = path.into();
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(&path)
            .map_err(|source| BoardError::Io {
                path: path.clone(),
                source,
            })?;
        Ok(Self { file, path })
    }

    /// Reload IQ → AWB → AE tuning from an INI `.cfg` file (260 B `IspCfgInfo`).
    pub fn reload_cfg(&self, isp_id: u32, cfg_path: &Path) -> Result<()> {
        let mut info = IspCfgInfo::new(isp_id, cfg_path)?;
        reload_with_invoker(&RELOAD_CFG_CMDS, &mut info, |cmd, payload| {
            self.ioctl_raw(cmd, (payload as *mut IspCfgInfo).cast())
        })
    }

    /// Reload IQ → AWB → AE tuning from binary `.dtb` (520 B `IspDtsiInfo`)
    /// using explicit FDT node paths for IQ, AWB, and AE.
    pub fn reload_dtsi_nodes(
        &self,
        isp_id: u32,
        iq_node: &str,
        awb_node: &str,
        ae_node: &str,
        dtb_path: &Path,
    ) -> Result<()> {
        let mut payloads = [
            IspDtsiInfo::new(isp_id, iq_node, dtb_path)?,
            IspDtsiInfo::new(isp_id, awb_node, dtb_path)?,
            IspDtsiInfo::new(isp_id, ae_node, dtb_path)?,
        ];
        reload_dtsi_with_invoker(&mut payloads, |cmd, payload| {
            self.ioctl_raw(cmd, (payload as *mut IspDtsiInfo).cast())
        })
    }

    /// Reload IQ → AWB → AE tuning from binary `isp.dtb` (520 B `IspDtsiInfo`)
    /// using the shipped SDK reference node paths (`/isp/{iq,awb,ae}/imx290_*_0`).
    pub fn reload_dtsi(&self, isp_id: u32, dtb_path: &Path) -> Result<()> {
        self.reload_dtsi_nodes(
            isp_id,
            "/isp/iq/imx290_iq_0",
            "/isp/awb/imx290_awb_0",
            "/isp/ae/imx290_ae_0",
            dtb_path,
        )
    }

    /// Reload either `.cfg` or `.dtb` based on a resolved [`IspProfile`].
    pub fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()> {
        match profile {
            IspProfile::Cfg(path) => self.reload_cfg(isp_id, path),
            IspProfile::Dtsi(path) => self.reload_dtsi(isp_id, path),
        }
    }

    /// Poll `AET_ITEM_STATUS` (`0xc004652b`, 1096 B) for `isp_id`.
    pub fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
        let mut status = AetStatusRaw::zeroed(isp_id);
        self.ioctl_raw(AE_IOC_GET_STATUS, (&raw mut status).cast())?;
        Ok(status)
    }

    /// Poll `ISPT_ITEM_MD_STA` (`0xc0046332`, 264 B) for the `8 x 8` ISP 3DNR MD grid.
    pub fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta> {
        let mut sta = IsptMdSta::zeroed(isp_id);
        self.ioctl_raw(ISPT_ITEM_MD_STA, (&raw mut sta).cast())?;
        Ok(sta)
    }

    /// Poll `ISPT_ITEM_MD_DATA` (`0xc0046331`, 1036 B) for the raw ISP 3DNR MD buffer.
    pub fn poll_md_data(&self, isp_id: u32) -> Result<IsptMdData> {
        let mut data = IsptMdData::zeroed(isp_id);
        self.ioctl_raw(ISPT_ITEM_MD_DATA, (&raw mut data).cast())?;
        Ok(data)
    }

    /// Read `ISPT_ITEM_VA_DATA` (`0xc004631e`, 2052 B) hardware contrast-AF VA grid (`12` §6.3).
    pub fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData> {
        let mut va = IsptVaData::zeroed(isp_id);
        self.ioctl_raw(ISPT_ITEM_VA_DATA_GET, (&raw mut va).cast())?;
        Ok(va)
    }

    /// Read `ISPT_ITEM_VA_INDEP_DATA` (`0xc004631f`, 164 B) 5 independent VA ROI windows (`12` §6.3).
    pub fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData> {
        let mut indep = IsptVaIndepData::zeroed(isp_id);
        self.ioctl_raw(ISPT_ITEM_VA_INDEP_DATA_GET, (&raw mut indep).cast())?;
        Ok(indep)
    }

    /// Read a scalar 8-byte `{ id, val }` ISP parameter.
    pub fn get_u32_param(&self, cmd: u32, isp_id: u32) -> Result<u32> {
        let mut param = IspU32Param { id: isp_id, val: 0 };
        self.ioctl_raw(cmd, (&raw mut param).cast())?;
        Ok(param.val)
    }

    /// Write a scalar 8-byte `{ id, val }` ISP parameter.
    pub fn set_u32_param(&self, cmd: u32, isp_id: u32, val: u32) -> Result<()> {
        let mut param = IspU32Param { id: isp_id, val };
        self.ioctl_raw(cmd, (&raw mut param).cast())
    }

    /// Get `IQT_ITEM_NIGHT_MODE` (`0` = day/color, `1` = night/monochrome, §3.5A).
    pub fn get_night_mode(&self, isp_id: u32) -> Result<bool> {
        Ok(self.get_u32_param(IQT_ITEM_NIGHT_MODE_GET, isp_id)? != 0)
    }

    /// Set `IQT_ITEM_NIGHT_MODE` (`0` = day/color, `1` = night/monochrome, §3.5A).
    pub fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()> {
        self.set_u32_param(IQT_ITEM_NIGHT_MODE_SET, isp_id, u32::from(night))
    }

    /// Get `IQT_ITEM_SATURATION_LV` (`0..=200`, §3.5A).
    pub fn get_saturation(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(IQT_ITEM_SATURATION_LV_GET, isp_id)
    }

    /// Set `IQT_ITEM_SATURATION_LV` (`0..=200`, `0` = grayscale, `100` = neutral, §3.5A).
    pub fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP saturation", level)?;
        self.set_u32_param(IQT_ITEM_SATURATION_LV_SET, isp_id, level)
    }

    /// Get `IQT_ITEM_NR_LV` (`0..=200`, §3.5A).
    pub fn get_nr_level(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(IQT_ITEM_NR_LV_GET, isp_id)
    }

    /// Set `IQT_ITEM_NR_LV` (`0..=200`, `100` = neutral, §3.5A).
    pub fn set_nr_level(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP 2D NR", level)?;
        self.set_u32_param(IQT_ITEM_NR_LV_SET, isp_id, level)
    }

    /// Get `IQT_ITEM_SHARPNESS_LV` (`0..=200`, §3.5A).
    pub fn get_sharpness(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(IQT_ITEM_SHARPNESS_LV_GET, isp_id)
    }

    /// Set `IQT_ITEM_SHARPNESS_LV` (`0..=200`, `100` = neutral, §3.5A).
    pub fn set_sharpness(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP sharpness", level)?;
        self.set_u32_param(IQT_ITEM_SHARPNESS_LV_SET, isp_id, level)
    }

    /// Get `IQT_ITEM_CONTRAST_LV` (`0..=200`, §3.5A).
    pub fn get_contrast(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(IQT_ITEM_CONTRAST_LV_GET, isp_id)
    }

    /// Set `IQT_ITEM_CONTRAST_LV` (`0..=200`, `100` = neutral, §3.5A).
    pub fn set_contrast(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP contrast", level)?;
        self.set_u32_param(IQT_ITEM_CONTRAST_LV_SET, isp_id, level)
    }

    /// Get `IQT_ITEM_BRIGHTNESS_LV` (`0..=200`, §3.5A).
    pub fn get_brightness(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(IQT_ITEM_BRIGHTNESS_LV_GET, isp_id)
    }

    /// Set `IQT_ITEM_BRIGHTNESS_LV` (`0..=200`, `100` = neutral, §3.5A).
    pub fn set_brightness(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP brightness", level)?;
        self.set_u32_param(IQT_ITEM_BRIGHTNESS_LV_SET, isp_id, level)
    }

    /// Get `IQT_ITEM_3DNR_LV` (`0..=200`, §3.5A).
    pub fn get_3dnr_level(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(IQT_ITEM_3DNR_LV_GET, isp_id)
    }

    /// Set `IQT_ITEM_3DNR_LV` (`0..=200`, `100` = neutral, §3.5A).
    pub fn set_3dnr_level(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP 3DNR", level)?;
        self.set_u32_param(IQT_ITEM_3DNR_LV_SET, isp_id, level)
    }

    /// Get `AET_ITEM_FREQUENCY` (`0` = 50 Hz, `1` = 60 Hz, `2` = auto/off, §3.5C).
    pub fn get_ae_frequency(&self, isp_id: u32) -> Result<AntiFlicker> {
        let raw = self.get_u32_param(AET_ITEM_FREQUENCY_GET, isp_id)?;
        Ok(AntiFlicker::from_raw(raw).unwrap_or(AntiFlicker::Off))
    }

    /// Set `AET_ITEM_FREQUENCY` (`0` = 50 Hz, `1` = 60 Hz, `2` = auto/off, §3.5C).
    pub fn set_ae_frequency(&self, isp_id: u32, freq: u32) -> Result<()> {
        if freq > 2 {
            return Err(BoardError::InvalidArgument(format!(
                "AE frequency selector {freq} exceeds 2"
            )));
        }
        self.set_u32_param(AET_ITEM_FREQUENCY_SET, isp_id, freq)
    }

    /// Get `AET_ITEM_EV` (`0..=32`, `16` = 0 EV, §3.5C).
    pub fn get_ev(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(AET_ITEM_EV_GET, isp_id)
    }

    /// Set `AET_ITEM_EV` (`0..=32`, `16` = 0 EV, §3.5C).
    pub fn set_ev(&self, isp_id: u32, ev: u32) -> Result<()> {
        if ev > 32 {
            return Err(BoardError::InvalidArgument(format!(
                "AE EV bias {ev} exceeds 32"
            )));
        }
        self.set_u32_param(AET_ITEM_EV_SET, isp_id, ev)
    }

    /// Read lightweight synced Light Value (`ISPT_ITEM_LV`, `0xc0046326`, micro-LV, §3.5E).
    pub fn get_lv(&self, isp_id: u32) -> Result<u32> {
        self.get_u32_param(ISPT_ITEM_LV_GET, isp_id)
    }

    /// Get sensor-level H-mirror and V-flip (`ISPT_ITEM_SENSOR_DIRECTION`, §3.5E).
    pub fn get_sensor_direction(&self, isp_id: u32) -> Result<(bool, bool)> {
        let mut dir = IspSensorDirection {
            id: isp_id,
            mirror: 0,
            flip: 0,
        };
        self.ioctl_raw(ISPT_ITEM_SENSOR_DIRECTION_GET, (&raw mut dir).cast())?;
        Ok((dir.mirror != 0, dir.flip != 0))
    }

    /// Set sensor-level H-mirror and V-flip (`ISPT_ITEM_SENSOR_DIRECTION`, §3.5E).
    pub fn set_sensor_direction(&self, isp_id: u32, mirror: bool, flip: bool) -> Result<()> {
        let mut dir = IspSensorDirection {
            id: isp_id,
            mirror: u32::from(mirror),
            flip: u32::from(flip),
        };
        self.ioctl_raw(ISPT_ITEM_SENSOR_DIRECTION_SET, (&raw mut dir).cast())
    }

    /// Read full 744-byte `IQT_ITEM_WDR_PARAM` block (`09` §3.5B).
    pub fn get_wdr_param(&self, isp_id: u32) -> Result<IqtWdrParam> {
        let mut param = IqtWdrParam::zeroed(isp_id);
        self.ioctl_raw(IQT_ITEM_WDR_PARAM_GET, (&raw mut param).cast())?;
        Ok(param)
    }

    /// Write full 744-byte `IQT_ITEM_WDR_PARAM` block (`09` §3.5B).
    pub fn set_wdr_param(&self, param: &IqtWdrParam) -> Result<()> {
        let mut copy = *param;
        self.ioctl_raw(IQT_ITEM_WDR_PARAM_SET, (&raw mut copy).cast())
    }

    /// Read-Modify-Write `IQT_ITEM_WDR_PARAM` preserving `.cfg` LUT curves (`09` §3.5B).
    pub fn set_wdr(&self, isp_id: u32, enable: bool, manual_strength: Option<u32>) -> Result<()> {
        if let Some(strength) = manual_strength
            && strength > 128
        {
            return Err(BoardError::InvalidArgument(format!(
                "ISP WDR manual strength {strength} exceeds 128"
            )));
        }
        let mut param = self.get_wdr_param(isp_id)?;
        param.id = isp_id;
        param.enable = u32::from(enable);
        match manual_strength {
            Some(strength) => {
                param.mode = 1;
                param.manual_strength = strength;
            }
            None => {
                param.mode = 0;
            }
        }
        self.set_wdr_param(&param)
    }

    /// Read all runtime [`ImageSettings`] fields from `/dev/nvt_isp` (`09` §3.5).
    pub fn get_image_settings(&self, isp_id: u32) -> Result<ImageSettings> {
        let brightness = self.get_brightness(isp_id)?;
        let contrast = self.get_contrast(isp_id)?;
        let saturation = self.get_saturation(isp_id)?;
        let sharpness = self.get_sharpness(isp_id)?;
        let nr_2d = self.get_nr_level(isp_id)?;
        let nr_3d = self.get_3dnr_level(isp_id)?;
        let (mirror, flip) = self.get_sensor_direction(isp_id)?;
        let anti_flicker = self.get_ae_frequency(isp_id)?;
        let ev = self.get_ev(isp_id)?;
        let wdr = self.get_wdr_param(isp_id)?;
        Ok(ImageSettings {
            brightness,
            contrast,
            saturation,
            sharpness,
            nr_2d,
            nr_3d,
            mirror,
            flip,
            anti_flicker,
            ev,
            wdr_enable: wdr.enable != 0,
            wdr_strength: (wdr.mode != 0).then_some(wdr.manual_strength),
        })
    }

    /// Validate and apply all [`ImageSettings`] fields to `/dev/nvt_isp` (`09` §3.5).
    pub fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()> {
        settings.validate()?;
        self.set_brightness(isp_id, settings.brightness)?;
        self.set_contrast(isp_id, settings.contrast)?;
        self.set_saturation(isp_id, settings.saturation)?;
        self.set_sharpness(isp_id, settings.sharpness)?;
        self.set_nr_level(isp_id, settings.nr_2d)?;
        self.set_3dnr_level(isp_id, settings.nr_3d)?;
        self.set_sensor_direction(isp_id, settings.mirror, settings.flip)?;
        self.set_ae_frequency(isp_id, settings.anti_flicker.as_raw())?;
        self.set_ev(isp_id, settings.ev)?;
        self.set_wdr(isp_id, settings.wdr_enable, settings.wdr_strength)?;
        Ok(())
    }

    pub(crate) fn ioctl_raw(&self, cmd: u32, arg: *mut libc::c_void) -> Result<()> {
        // SAFETY: `self.file` is a valid open fd to `/dev/nvt_isp`; `arg` points to a
        // valid, properly sized & aligned kernel ABI payload for the duration of the
        // synchronous ioctl call. Per `09-board-peripherals.md` §3.2, `nvt_isp.ko`
        // returns `0` on success and standard `-errno` on failure.
        let ret = unsafe { libc::ioctl(self.file.as_raw_fd(), cmd as libc::Ioctl, arg) };
        if ret < 0 {
            return Err(BoardError::Ioctl {
                path: self.path.clone(),
                cmd,
                source: io::Error::last_os_error(),
            });
        }
        Ok(())
    }
}

impl IspControl for IspDevice {
    fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()> {
        IspDevice::reload_profile(self, isp_id, profile)
    }

    fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()> {
        IspDevice::set_night_mode(self, isp_id, night)
    }

    fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()> {
        IspDevice::set_saturation(self, isp_id, level)
    }

    fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
        IspDevice::poll_ae_status(self, isp_id)
    }

    fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta> {
        IspDevice::poll_md_sta(self, isp_id)
    }

    fn get_image_settings(&self, isp_id: u32) -> Result<ImageSettings> {
        IspDevice::get_image_settings(self, isp_id)
    }

    fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()> {
        IspDevice::apply_image_settings(self, isp_id, settings)
    }

    fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData> {
        IspDevice::get_va_data(self, isp_id)
    }

    fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData> {
        IspDevice::get_va_indep_data(self, isp_id)
    }
}

/// Recorded operation on [`MockIspControl`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MockIspOp {
    ReloadProfile(u32, IspProfile),
    SetNightMode(u32, bool),
    SetSaturation(u32, u32),
    PollAeStatus(u32),
    PollMdSta(u32),
    ApplyImageSettings(u32, ImageSettings),
    GetVaData(u32),
    GetVaIndepData(u32),
}

#[derive(Debug)]
struct MockIspState {
    ae_status: AetStatusRaw,
    md_sta: IsptMdSta,
    va_data: IsptVaData,
    va_indep_data: IsptVaIndepData,
    image_settings: ImageSettings,
    ops: Vec<MockIspOp>,
}

/// Thread-safe mock [`IspControl`] for `--dry-run-mock` and host `x86_64` tests.
#[derive(Debug)]
pub struct MockIspControl {
    state: Mutex<MockIspState>,
}

impl Default for MockIspControl {
    fn default() -> Self {
        Self::new(6_000_000)
    }
}

impl MockIspControl {
    /// Create a mock ISP controller reporting `initial_lv_micro` (e.g. `6_000_000` = 6.0 LV)
    /// and a valid all-zero `8 x 8` motion grid.
    pub fn new(initial_lv_micro: u32) -> Self {
        let mut ae_status = AetStatusRaw::zeroed(0);
        ae_status.lv = initial_lv_micro;
        ae_status.lv_base = 1_000_000;
        let mut md_sta = IsptMdSta::zeroed(0);
        md_sta.valid = 1;
        Self {
            state: Mutex::new(MockIspState {
                ae_status,
                md_sta,
                va_data: IsptVaData::zeroed(0),
                va_indep_data: IsptVaIndepData::zeroed(0),
                image_settings: ImageSettings::default(),
                ops: Vec::new(),
            }),
        }
    }

    /// Replace the simulated [`IsptVaData`] returned by `get_va_data`.
    pub fn set_va_data(&self, va: IsptVaData) {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).va_data = va;
    }

    /// Replace the simulated [`IsptVaIndepData`] returned by `get_va_indep_data`.
    pub fn set_va_indep_data(&self, indep: IsptVaIndepData) {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .va_indep_data = indep;
    }

    /// Update the simulated micro-LV returned by `poll_ae_status`.
    pub fn set_lv_micro(&self, lv_micro: u32) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.ae_status.lv = lv_micro;
        st.ae_status.lv_base = 1_000_000;
    }

    /// Update the simulated `8 x 8` ISP 3DNR MD grid returned by `poll_md_sta`.
    pub fn set_md_grid(&self, valid: bool, grid: [u32; MD_GRID_BLOCKS]) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.md_sta.valid = u32::from(valid);
        st.md_sta.grid = grid;
    }

    /// Replace the full simulated [`IsptMdSta`] returned by `poll_md_sta`.
    pub fn set_md_sta(&self, sta: IsptMdSta) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.md_sta = sta;
    }

    /// Snapshot of all recorded ISP operations.
    pub fn ops(&self) -> Vec<MockIspOp> {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .ops
            .clone()
    }

    /// Clear recorded operations.
    pub fn clear_ops(&self) {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .ops
            .clear();
    }
}

impl IspControl for MockIspControl {
    fn reload_profile(&self, isp_id: u32, profile: &IspProfile) -> Result<()> {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .ops
            .push(MockIspOp::ReloadProfile(isp_id, profile.clone()));
        Ok(())
    }

    fn set_night_mode(&self, isp_id: u32, night: bool) -> Result<()> {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .ops
            .push(MockIspOp::SetNightMode(isp_id, night));
        Ok(())
    }

    fn set_saturation(&self, isp_id: u32, level: u32) -> Result<()> {
        validate_level_200("ISP saturation", level)?;
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .ops
            .push(MockIspOp::SetSaturation(isp_id, level));
        Ok(())
    }

    fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.ops.push(MockIspOp::PollAeStatus(isp_id));
        let mut copy = st.ae_status;
        copy.id = isp_id;
        Ok(copy)
    }

    fn poll_md_sta(&self, isp_id: u32) -> Result<IsptMdSta> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.ops.push(MockIspOp::PollMdSta(isp_id));
        let mut copy = st.md_sta;
        copy.isp_id = isp_id;
        Ok(copy)
    }

    fn get_image_settings(&self, _isp_id: u32) -> Result<ImageSettings> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .image_settings)
    }

    fn apply_image_settings(&self, isp_id: u32, settings: &ImageSettings) -> Result<()> {
        settings.validate()?;
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.image_settings = *settings;
        st.ops
            .push(MockIspOp::ApplyImageSettings(isp_id, *settings));
        Ok(())
    }

    fn get_va_data(&self, isp_id: u32) -> Result<IsptVaData> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.ops.push(MockIspOp::GetVaData(isp_id));
        let mut copy = st.va_data;
        copy.id = isp_id;
        Ok(copy)
    }

    fn get_va_indep_data(&self, isp_id: u32) -> Result<IsptVaIndepData> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.ops.push(MockIspOp::GetVaIndepData(isp_id));
        let mut copy = st.va_indep_data;
        copy.id = isp_id;
        Ok(copy)
    }
}

fn validate_level_200(name: &str, level: u32) -> Result<()> {
    if level > 200 {
        return Err(BoardError::InvalidArgument(format!(
            "{name} level {level} exceeds 200"
        )));
    }
    Ok(())
}

fn encode_str_buf(s: &str, label: &str) -> Result<[u8; ISP_CFG_PATH_LEN]> {
    let bytes = s.as_bytes();
    if bytes.is_empty() {
        return Err(BoardError::InvalidPath(format!("{label} is empty")));
    }
    if bytes.contains(&0) {
        return Err(BoardError::InvalidPath(format!(
            "{label} contains interior NUL: {s:?}"
        )));
    }
    if bytes.len() >= ISP_CFG_PATH_LEN {
        return Err(BoardError::InvalidPath(format!(
            "{label} exceeds {} bytes (got {}): {s:?}",
            ISP_CFG_PATH_LEN - 1,
            bytes.len(),
        )));
    }
    let mut buf = [0u8; ISP_CFG_PATH_LEN];
    buf[..bytes.len()].copy_from_slice(bytes);
    Ok(buf)
}

fn encode_path_buf(path: &Path) -> Result<[u8; ISP_CFG_PATH_LEN]> {
    let bytes = path.as_os_str().as_bytes();
    if bytes.is_empty() {
        return Err(BoardError::InvalidPath(
            "ISP config path is empty".to_owned(),
        ));
    }
    if bytes.contains(&0) {
        return Err(BoardError::InvalidPath(format!(
            "ISP config path contains interior NUL: {}",
            path.display()
        )));
    }
    if bytes.len() >= ISP_CFG_PATH_LEN {
        return Err(BoardError::InvalidPath(format!(
            "ISP config path exceeds {} bytes (got {}): {}",
            ISP_CFG_PATH_LEN - 1,
            bytes.len(),
            path.display()
        )));
    }
    let mut buf = [0u8; ISP_CFG_PATH_LEN];
    buf[..bytes.len()].copy_from_slice(bytes);
    Ok(buf)
}

fn cstr_prefix(buf: &[u8; ISP_CFG_PATH_LEN]) -> &[u8] {
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    &buf[..end]
}

/// Shared sequencing helper so host tests can verify IQ → AWB → AE order without `/dev/nvt_isp`.
fn reload_with_invoker<T, F>(cmds: &[u32; 3], info: &mut T, mut invoke: F) -> Result<()>
where
    F: FnMut(u32, &mut T) -> Result<()>,
{
    for &cmd in cmds {
        invoke(cmd, info)?;
    }
    Ok(())
}

/// Shared sequencing helper for per-subsystem 520-byte `IspDtsiInfo` reloads (IQ → AWB → AE).
fn reload_dtsi_with_invoker<F>(payloads: &mut [IspDtsiInfo; 3], mut invoke: F) -> Result<()>
where
    F: FnMut(u32, &mut IspDtsiInfo) -> Result<()>,
{
    for (&cmd, payload) in RELOAD_DTSI_CMDS.iter().zip(payloads.iter_mut()) {
        invoke(cmd, payload)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isp_cfg_info_layout_and_encoding() {
        let info = IspCfgInfo::new(0, Path::new("/usr/isp520_imx415_day.cfg")).expect("valid cfg");
        assert_eq!(info.id, 0);
        assert_eq!(info.path_bytes(), b"/usr/isp520_imx415_day.cfg");
        assert_eq!(info.path[b"/usr/isp520_imx415_day.cfg".len()], 0);
    }

    #[test]
    fn isp_dtsi_info_is_520_bytes_with_verified_offsets() {
        let info = IspDtsiInfo::new(0, "/isp/ae/imx290_ae_0", Path::new("/mnt/src/isp/isp.dtb"))
            .expect("valid dtb");
        assert_eq!(std::mem::size_of_val(&info), 520);
        assert_eq!(info.id, 0);
        assert_eq!(info.node_path_bytes(), b"/isp/ae/imx290_ae_0");
        assert_eq!(info.file_path_bytes(), b"/mnt/src/isp/isp.dtb");
        assert_eq!(info.buf_addr, 0);
    }

    #[test]
    fn isp_cfg_info_rejects_empty_and_overlong_paths() {
        assert!(IspCfgInfo::new(0, Path::new("")).is_err());

        let exact_max = "/".to_owned() + &"a".repeat(ISP_CFG_PATH_LEN - 2);
        assert_eq!(exact_max.len(), 255);
        assert!(IspCfgInfo::new(0, Path::new(&exact_max)).is_ok());

        let too_long = "/".to_owned() + &"a".repeat(ISP_CFG_PATH_LEN - 1);
        assert_eq!(too_long.len(), 256);
        assert!(IspCfgInfo::new(0, Path::new(&too_long)).is_err());
    }

    #[test]
    fn reload_cfg_sequence_invokes_iq_awb_ae_in_order() {
        let mut info = IspCfgInfo::new(0, Path::new("/usr/isp56x_gc8613_day.cfg")).unwrap();
        let mut seen = Vec::new();

        reload_with_invoker(&RELOAD_CFG_CMDS, &mut info, |cmd, payload| {
            assert_eq!(payload.id, 0);
            assert_eq!(payload.path_bytes(), b"/usr/isp56x_gc8613_day.cfg");
            seen.push(cmd);
            Ok(())
        })
        .unwrap();

        assert_eq!(
            seen,
            vec![IQ_IOC_RLD_CONFIG, AWB_IOC_RLD_CONFIG, AE_IOC_RLD_CONFIG]
        );
    }

    #[test]
    fn reload_dtsi_sequence_uses_520b_payload_and_stops_on_error() {
        let dtb = Path::new("/mnt/src/isp/isp.dtb");
        let mut payloads = [
            IspDtsiInfo::new(0, "/isp/iq/imx290_iq_0", dtb).unwrap(),
            IspDtsiInfo::new(0, "/isp/awb/imx290_awb_0", dtb).unwrap(),
            IspDtsiInfo::new(0, "/isp/ae/imx290_ae_0", dtb).unwrap(),
        ];
        let mut seen = Vec::new();

        let res = reload_dtsi_with_invoker(&mut payloads, |cmd, payload| {
            assert_eq!(std::mem::size_of_val(payload), 520);
            assert_eq!(payload.file_path_bytes(), b"/mnt/src/isp/isp.dtb");
            seen.push((cmd, payload.node_path_bytes().to_vec()));
            if cmd == AWB_IOC_RLD_DTSI {
                return Err(BoardError::Ioctl {
                    path: PathBuf::from("/dev/nvt_isp"),
                    cmd,
                    source: io::Error::from_raw_os_error(libc::EINVAL),
                });
            }
            Ok(())
        });

        assert!(res.is_err());
        assert_eq!(
            seen,
            vec![
                (IQ_IOC_RLD_DTSI, b"/isp/iq/imx290_iq_0".to_vec()),
                (AWB_IOC_RLD_DTSI, b"/isp/awb/imx290_awb_0".to_vec()),
            ]
        );
    }

    #[test]
    fn aet_status_zeroed_and_lv_float() {
        let mut status = AetStatusRaw::zeroed(0);
        assert_eq!(status.id, 0);
        assert_eq!(status.lv_float(), 0.0);

        status.lv = 5_000_000;
        status.lv_base = 1_000_000;
        assert!((status.lv_float() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn mock_isp_control_records_ops_and_validates_saturation() {
        let mock = MockIspControl::new(420_000);
        assert!(mock.set_saturation(0, 201).is_err());
        mock.set_night_mode(0, true).unwrap();
        mock.set_saturation(0, 0).unwrap();
        let st = mock.poll_ae_status(0).unwrap();
        assert!((st.lv_float() - 0.42).abs() < 1e-9);
        assert_eq!(
            mock.ops(),
            vec![
                MockIspOp::SetNightMode(0, true),
                MockIspOp::SetSaturation(0, 0),
                MockIspOp::PollAeStatus(0),
            ]
        );
    }

    #[test]
    fn image_settings_validation_and_mock_roundtrip() {
        let mut settings = ImageSettings::default();
        assert!(settings.validate().is_ok());

        // Boundary valid values
        settings.brightness = 200;
        settings.contrast = 0;
        settings.saturation = 150;
        settings.sharpness = 120;
        settings.nr_2d = 80;
        settings.nr_3d = 140;
        settings.mirror = true;
        settings.flip = true;
        settings.anti_flicker = AntiFlicker::Hz60;
        settings.ev = 32;
        settings.wdr_enable = true;
        settings.wdr_strength = Some(128);
        assert!(settings.validate().is_ok());

        let mock = MockIspControl::default();
        mock.apply_image_settings(0, &settings).unwrap();
        assert_eq!(mock.get_image_settings(0).unwrap(), settings);
        assert_eq!(mock.ops(), vec![MockIspOp::ApplyImageSettings(0, settings)]);

        // Out-of-range rejections
        let mut bad = settings;
        bad.brightness = 201;
        assert!(mock.apply_image_settings(0, &bad).is_err());

        let mut bad_ev = settings;
        bad_ev.ev = 33;
        assert!(bad_ev.validate().is_err());

        let mut bad_wdr = settings;
        bad_wdr.wdr_strength = Some(129);
        assert!(bad_wdr.validate().is_err());

        // Unchanged after failed apply
        assert_eq!(mock.get_image_settings(0).unwrap(), settings);
    }

    #[test]
    fn anti_flicker_parse_and_wdr_param_zeroed() {
        for (input, expected) in [
            ("50", AntiFlicker::Hz50),
            ("50Hz", AntiFlicker::Hz50),
            ("60hz", AntiFlicker::Hz60),
            ("off", AntiFlicker::Off),
            ("auto", AntiFlicker::Off),
        ] {
            assert_eq!(AntiFlicker::parse(input), Some(expected));
            assert_eq!(AntiFlicker::from_raw(expected.as_raw()), Some(expected));
        }
        assert_eq!(AntiFlicker::parse("75hz"), None);
        assert_eq!(AntiFlicker::from_raw(3), None);

        let wdr = IqtWdrParam::zeroed(0);
        assert_eq!(std::mem::size_of_val(&wdr), 0x2e8);
        assert_eq!(wdr.id, 0);
        assert_eq!(wdr.enable, 0);
    }
}
