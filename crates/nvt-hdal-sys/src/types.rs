//! Cleanroom Novatek HDAL C ABI types, constants, path ID helpers, and layout assertions.
//!
//! All verified (`[V]`) sizes, offsets, and numeric constants are derived strictly
//! from cleanroom `IPC_56064M8MP` ABI specifications (`04..07` and `09`).

use core::ffi::{CStr, c_void};
use core::mem::{offset_of, size_of};

/// On-device `libhdal.so` filesystem path (`04-nvtmpp-ioctl.md` §4, no `DT_SONAME`). `[V]`
pub const DEFAULT_HDAL_LIB_PATH: &CStr = c"/usr/lib/libhdal.so";
/// Fallback shared library lookup name if `/usr/lib/libhdal.so` is not present. `[V]`
pub const FALLBACK_HDAL_LIB_NAME: &CStr = c"libhdal.so";

/// Flashed FDT (`01_fdt.dts`) `hdal-memory/media` region size: 128 MiB (`09` §1). `[V]`
pub const HDAL_MEDIA_BUDGET_BYTES: u32 = 128 * 1024 * 1024;
/// Legacy `/etc/profile_prjcfg` EVB media region size: 53 MiB (`09` §1). `[V]`
pub const HDAL_MEDIA_EVB_BUDGET_BYTES: u32 = 53 * 1024 * 1024;

/// NA51089 (`NT98566`) max single-stripe IPP width (`ctl_ipp_util_get_max_stripe`; `06` §1, `09` §1.2). `[V]`
///
/// Any capture width `> 2688` px (including 4K `3840x2160`) MUST use DRAM mode (`out_func = 0`,
/// `in_func = 0`) and cannot use SIE->IPP `DIRECT` mode.
pub const NA51089_MAX_DIRECT_STRIPE_WIDTH: u32 = 2688;

// Verified `IPC_56064M8MP` `nvtmpp` pool block sizes (`09-board-peripherals.md` §1.1 & live SIE1) `[V]`
/// 4K uncompressed `RAW12` (`0x410c_0000`) capture block size: 12 MiB (`12,582,912` B >=
/// `3840 * 2160 * 12 / 8 = 12,441,600` B + stride/alignment). Required on NA51089 SIE1, which
/// rejects `RAW12_NRX` (`HD_RESULT=-35`, `SIE1 NOT support RAW compression!`).
pub const POOL_BLK_RAW12_4K: u32 = 0x00c0_0000;
/// 4K `RAW12 NRX` (`0xf10c_0000`) compressed capture block size (`6,242,304` B; kept for reference). `[V]`
pub const POOL_BLK_RAW12_NRX_4K: u32 = 0x005f_4000;
/// 4K `3840x2160` YUV420 block size (`12,442,112` B). `[V]`
pub const POOL_BLK_YUV420_4K: u32 = 0x00bd_da00;
/// Sub `640x360` YUV420 block size (`346,112` B). `[V]`
pub const POOL_BLK_YUV420_640X360: u32 = 0x0005_4800;
/// Stock 4K snapshot/JPEG work buffer size in user pool `0x64` (`4,976,640` B). `[V]`
pub const POOL_BLK_SNAPSHOT_4K: u32 = 0x004b_f000;

// Verified uniform `IPC_56064M8MP` (`board_id = 0x4c`) MIPI-CSI pinmux (`06` §1, `09` §2) `[V]`
pub const IPC_56064M8MP_SENSOR_PINMUX: u32 = 0x220;
/// 4-lane CSI0 on `IPC_56064M8MP` (NOT `0x301` 2-lane reference default). `[V]`
pub const IPC_56064M8MP_SERIAL_IF_PINMUX: u32 = 0xf01;
/// I2C0 on `CHIP_NA51089` / `board_id = 0x4c` (NOT `0x10`). `[V]`
pub const IPC_56064M8MP_CMD_IF_PINMUX: u32 = 0x01;
pub const IPC_56064M8MP_CLK_LANE_SEL: u32 = 0;
pub const IPC_56064M8MP_SEN_2_SERIAL_PIN_MAP: [i32; 8] = [0, 1, 2, 3, -1, -1, -1, -1];

/// HDAL status code (`0` = success, negative = error). `[V]`
pub type HdResult = i32;

/// Packed HDAL path identifier: `(dev_type << 16) | (in_idx << 8) | out_idx`. `[V]`
pub type HdPathId = u32;

/// `/dev/nvtmpp` video buffer block handle. `[V]`
pub type HdCommonMemVbBlk = u32;

// ---------------------------------------------------------------------------
// Return codes (`HD_RESULT`) `[V]` (`07` §6, `11` §2.3/§2.4/§5)
// ---------------------------------------------------------------------------

pub const HD_OK: HdResult = 0;
pub const HD_ERR_FAIL: HdResult = -1;
pub const HD_ERR_GENERIC: HdResult = -2;
pub const HD_ERR_UNINIT_CLEANUP: HdResult = -10;
/// Kernel flow ioctl returned non-zero status. `[V]`
pub const HD_ERR_SYS: HdResult = -11;
pub const HD_ERR_NOMEM: HdResult = -12;
/// Operation not allowed in current state (e.g. changing codec while started). `[V]`
pub const HD_ERR_NOT_ALLOW: HdResult = -13;
pub const HD_ERR_EFAULT: HdResult = -14;
/// Pull timeout / no buffer available (`0xffff_fff1`). `[V]`
pub const HD_ERR_TIMEDOUT: HdResult = -15;
/// `TRIG_SNAPSHOT` produced 0 bytes (`0xffff_ffed`, `05` §4). `[V]`
pub const HD_ERR_SNAP_EMPTY: HdResult = -19;
/// `dev_fd <= 0` or module not initialized. `[V]`
pub const HD_ERR_NOT_INIT: HdResult = -20;
pub const HD_ERR_ALREADY_INIT: HdResult = -21;
pub const HD_ERR_EINVAL: HdResult = -22;
/// Path is OFF (`0`); cannot START, STOP, or CLOSE. `[V]`
pub const HD_ERR_NOT_OPEN: HdResult = -24;
/// Path is already READY (`1`); cannot OPEN again. `[V]`
pub const HD_ERR_ALREADY_OPEN: HdResult = -25;
/// Invalid path state (`BUFINFO` queried before `START`, or `STOP` on `READY`). `[V]`
pub const HD_ERR_NOT_START: HdResult = -26;
/// Path is RUN (`2`); cannot OPEN or CLOSE before STOP. `[V]`
pub const HD_ERR_ALREADY_START: HdResult = -27;
pub const HD_ERR_NOT_BIND: HdResult = -28;
pub const HD_ERR_ALREADY_BIND: HdResult = -29;
pub const HD_ERR_ZERO_ID: HdResult = -30;
/// Invalid / out-of-range `dev_id`. `[V]`
pub const HD_ERR_INV_DEV: HdResult = -31;
pub const HD_ERR_INV_PORT: HdResult = -32;
/// Invalid `param_id`, wrong path type, or `hd_common_mem_init` ioctl failure. `[V]`
pub const HD_ERR_INV_PARAM: HdResult = -34;
pub const HD_ERR_MEM_INIT: HdResult = HD_ERR_INV_PARAM;
pub const HD_ERR_OUT_OF_RANGE: HdResult = -35;
pub const HD_ERR_NULL_PTR: HdResult = -37;
/// Prerequisite parameter not set before `open`/`start`. `[V]`
pub const HD_ERR_NOT_CONFIG: HdResult = -38;
pub const HD_ERR_WRONG_PROC: HdResult = -41;
pub const HD_ERR_HEAP: HdResult = -50;
/// `TRIG_SNAPSHOT` rejected because `PATH_CONFIG.source_output != 1` (`05` §4). `[V]`
pub const HD_ERR_NO_SRCOUT_PATH: HdResult = -51;
/// `TRIG_SNAPSHOT` rejected because `OUT.source_output != 1` (`05` §4). `[V]`
pub const HD_ERR_NO_SRCOUT_OUT: HdResult = -99;

/// Primary single-process config flag for `hd_common_init(u32)` (`11` §2.1). `[V]`
pub const HD_COMMON_INIT_PRIMARY: u32 = 0;

/// Cacheable DDR0 memory type for `hd_common_mem_mmap` (`04` §4, `07` §3.3). `[V]`
///
/// Passing `1` (non-cacheable) is rejected by `libhdal.so` and returns `NULL`.
pub const HD_COMMON_MEM_MEM_TYPE_CACHE: i32 = 0;

/// Returns `true` if a pointer returned by `hd_common_mem_mmap` indicates failure.
///
/// `libhdal.so` returns `NULL` on rejected `mem_type` / invalid args (`04` §4, `07` §3.3)
/// and forwards `mmap(2)` which returns `MAP_FAILED` (`-1`) on kernel failure.
#[inline]
pub fn is_mmap_failed(ptr: *mut c_void) -> bool {
    ptr.is_null() || ptr == libc::MAP_FAILED
}

// ---------------------------------------------------------------------------
// Device type bases & path ID encoding helpers `[V]`
// ---------------------------------------------------------------------------

pub const HD_DAL_VIDEOCAP_BASE: u32 = 0x2000;
pub const HD_DAL_VIDEOOUT_BASE: u32 = 0x2100;
pub const HD_DAL_VIDEOENC_BASE: u32 = 0x2200;
pub const HD_DAL_VIDEODEC_BASE: u32 = 0x2300;
pub const HD_DAL_VIDEOPROC_BASE: u32 = 0x2400;

/// Control handle for a device instance (`(dev_base + dev_idx) << 16 | 0xffff`). `[V]`
#[inline]
pub const fn hd_ctrl_id(dev_base: u32, dev_idx: u32) -> HdPathId {
    ((dev_base + dev_idx) << 16) | 0xffff
}

/// Input port ID (0-based `in_idx` maps to 1-based wire byte `in_idx + 1`). `[V]`
#[inline]
pub const fn hd_in_id(dev_base: u32, dev_idx: u32, in_idx: u32) -> HdPathId {
    ((dev_base + dev_idx) << 16) | ((in_idx + 1) << 8)
}

/// Output port ID (0-based `out_idx` maps to 1-based wire byte `out_idx + 1`). `[V]`
#[inline]
pub const fn hd_out_id(dev_base: u32, dev_idx: u32, out_idx: u32) -> HdPathId {
    ((dev_base + dev_idx) << 16) | (out_idx + 1)
}

/// Combined path handle for a `(dev, in, out)` tuple. `[V]`
#[inline]
pub const fn hd_path_id(dev_base: u32, dev_idx: u32, in_idx: u32, out_idx: u32) -> HdPathId {
    ((dev_base + dev_idx) << 16) | ((in_idx + 1) << 8) | (out_idx + 1)
}

#[inline]
pub const fn hd_videocap_ctrl(dev_idx: u32) -> HdPathId {
    hd_ctrl_id(HD_DAL_VIDEOCAP_BASE, dev_idx)
}
#[inline]
pub const fn hd_videocap_in(dev_idx: u32, in_idx: u32) -> HdPathId {
    hd_in_id(HD_DAL_VIDEOCAP_BASE, dev_idx, in_idx)
}
#[inline]
pub const fn hd_videocap_out(dev_idx: u32, out_idx: u32) -> HdPathId {
    hd_out_id(HD_DAL_VIDEOCAP_BASE, dev_idx, out_idx)
}

#[inline]
pub const fn hd_videoproc_ctrl(dev_idx: u32) -> HdPathId {
    hd_ctrl_id(HD_DAL_VIDEOPROC_BASE, dev_idx)
}
#[inline]
pub const fn hd_videoproc_in(dev_idx: u32, in_idx: u32) -> HdPathId {
    hd_in_id(HD_DAL_VIDEOPROC_BASE, dev_idx, in_idx)
}
#[inline]
pub const fn hd_videoproc_out(dev_idx: u32, out_idx: u32) -> HdPathId {
    hd_out_id(HD_DAL_VIDEOPROC_BASE, dev_idx, out_idx)
}

/// OSG hardware privacy-mask input port ID (`0x2400_00e1 + rgn` for `dev_idx = 0`, `rgn = 0..7`). `[V]`
#[inline]
pub const fn hd_videoproc_in_mask(dev_idx: u32, rgn: u32) -> HdPathId {
    ((HD_DAL_VIDEOPROC_BASE + dev_idx) << 16) | (0x00e1 + (rgn & 0x0f))
}

/// Returns `true` if `path_id` targets a `VIDEOPROC` OSG privacy-mask port (`0xe1..=0xf0`). `[V]`
#[inline]
pub const fn is_hd_videoproc_mask_port(path_id: HdPathId) -> bool {
    let dev = path_id >> 16;
    let port = path_id & 0x00ff;
    dev >= HD_DAL_VIDEOPROC_BASE && dev < HD_DAL_VIDEOPROC_BASE + 16 && port >= 0xe1 && port <= 0xf0
}

/// Extracts `(vid, rgn)` from a `VIDEOPROC` OSG privacy-mask port/path handle (`06` §4.2). `[V]`
#[inline]
pub const fn hd_videoproc_mask_vid_rgn(path_id: HdPathId) -> Option<(u32, u32)> {
    if !is_hd_videoproc_mask_port(path_id) {
        return None;
    }
    let vid = (path_id >> 16) - HD_DAL_VIDEOPROC_BASE;
    let rgn = (path_id & 0x00ff) - 0xe1;
    Some((vid, rgn))
}

#[inline]
pub const fn hd_videoenc_in(dev_idx: u32, in_idx: u32) -> HdPathId {
    hd_in_id(HD_DAL_VIDEOENC_BASE, dev_idx, in_idx)
}
#[inline]
pub const fn hd_videoenc_out(dev_idx: u32, out_idx: u32) -> HdPathId {
    hd_out_id(HD_DAL_VIDEOENC_BASE, dev_idx, out_idx)
}

// Canonical Milestone 1 / Milestone 2 path constants `[V]`
pub const HD_VIDEOCAP_0_CTRL: HdPathId = hd_videocap_ctrl(0);
pub const HD_VIDEOCAP_0_IN_0: HdPathId = hd_videocap_in(0, 0);
pub const HD_VIDEOCAP_0_OUT_0: HdPathId = hd_videocap_out(0, 0);

pub const HD_VIDEOPROC_0_CTRL: HdPathId = hd_videoproc_ctrl(0);
pub const HD_VIDEOPROC_0_IN_0: HdPathId = hd_videoproc_in(0, 0);
pub const HD_VIDEOPROC_0_OUT_0: HdPathId = hd_videoproc_out(0, 0);
pub const HD_VIDEOPROC_0_OUT_1: HdPathId = hd_videoproc_out(0, 1);
pub const HD_VIDEOPROC_0_OUT_2: HdPathId = hd_videoproc_out(0, 2);
pub const HD_VIDEOPROC_0_OUT_3: HdPathId = hd_videoproc_out(0, 3);
pub const HD_VIDEOPROC_0_OUT_4: HdPathId = hd_videoproc_out(0, 4);
/// Extended scaler output paths (`OUT_5..=OUT_7`; `10` §5, `11` §4.1). `[V]`
pub const HD_VIDEOPROC_0_OUT_5: HdPathId = hd_videoproc_out(0, 5);
pub const HD_VIDEOPROC_0_OUT_6: HdPathId = hd_videoproc_out(0, 6);
pub const HD_VIDEOPROC_0_OUT_7: HdPathId = hd_videoproc_out(0, 7);
/// Maximum concurrent hardware IME privacy masks on `VIDEOPROC_0` (`rgn = 0..7`; `06` §4.1). `[V]`
pub const HD_VIDEOPROC_MAX_HW_MASKS: u32 = 8;
pub const HD_VIDEOPROC_0_IN_MASK_0: HdPathId = hd_videoproc_in_mask(0, 0);
pub const HD_VIDEOPROC_0_IN_MASK_1: HdPathId = hd_videoproc_in_mask(0, 1);
pub const HD_VIDEOPROC_0_IN_MASK_2: HdPathId = hd_videoproc_in_mask(0, 2);
pub const HD_VIDEOPROC_0_IN_MASK_3: HdPathId = hd_videoproc_in_mask(0, 3);
pub const HD_VIDEOPROC_0_IN_MASK_4: HdPathId = hd_videoproc_in_mask(0, 4);
pub const HD_VIDEOPROC_0_IN_MASK_5: HdPathId = hd_videoproc_in_mask(0, 5);
pub const HD_VIDEOPROC_0_IN_MASK_6: HdPathId = hd_videoproc_in_mask(0, 6);
pub const HD_VIDEOPROC_0_IN_MASK_7: HdPathId = hd_videoproc_in_mask(0, 7);

pub const HD_VIDEOENC_0_IN_0: HdPathId = hd_videoenc_in(0, 0);
pub const HD_VIDEOENC_0_OUT_0: HdPathId = hd_videoenc_out(0, 0);
pub const HD_VIDEOENC_0_IN_1: HdPathId = hd_videoenc_in(0, 1);
pub const HD_VIDEOENC_0_OUT_1: HdPathId = hd_videoenc_out(0, 1);
pub const HD_VIDEOENC_0_IN_2: HdPathId = hd_videoenc_in(0, 2);
pub const HD_VIDEOENC_0_OUT_2: HdPathId = hd_videoenc_out(0, 2);

/// Frame-rate control ratio `(dst_fps << 16) | src_fps` (`0` = passthrough).
// TODO(side-a): confirm `(dst << 16) | src` applies identically to both `VIDEOCAP_IN`
// (`(25 << 16) | 1`) and `VIDEOPROC_OUT` (`(7 << 16) | 25`).
#[inline]
pub const fn hd_video_frc_ratio(dst_fps: u32, src_fps: u32) -> u32 {
    (dst_fps << 16) | (src_fps & 0xffff)
}

// ---------------------------------------------------------------------------
// Pixel format constants (`HD_VIDEO_PXLFMT_*`) `[V]`
// ---------------------------------------------------------------------------

pub const HD_VIDEO_PXLFMT_RAW12: u32 = 0x410c_0000;
pub const HD_VIDEO_PXLFMT_RAW12_NRX: u32 = 0xf10c_0000;
pub const HD_VIDEO_PXLFMT_RAW12_SHDR2: u32 = 0xf20c_0000;
pub const HD_VIDEO_PXLFMT_YUV420: u32 = 0x520c_0420;
pub const HD_VIDEO_PXLFMT_YUV420_NVX2: u32 = 0x610c_2420;

// ---------------------------------------------------------------------------
// Shared geometry primitives
// ---------------------------------------------------------------------------

#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdDim {
    pub w: u32,
    pub h: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdUrect {
    pub x: u32,
    pub y: u32,
    pub w: u32,
    pub h: u32,
}

/// Signed 2D coordinate used by `HD_OSG_MASK_ATTR` / `HD_OSG_MOSAIC_ATTR` (`06` §4.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdOsgPoint {
    pub x: i32,
    pub y: i32,
}

/// Frame-rate control payload for `HD_VIDEOPROC_PARAM_{IN,OUT}_FRC` (`id 6 / 10`) and
/// `HD_VIDEOENC_PARAM_IN_FRC` (`id 24`) — 4 B (`05` §4, `11` §4.1/§5.1). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoFrc {
    pub frc: u32,
}

impl HdVideoFrc {
    /// Passthrough frame rate (`0`).
    #[inline]
    pub const fn passthrough() -> Self {
        Self { frc: 0 }
    }

    /// Encodes `(dst_fps << 16) | src_fps`.
    #[inline]
    pub const fn ratio(dst_fps: u32, src_fps: u32) -> Self {
        Self {
            frc: hd_video_frc_ratio(dst_fps, src_fps),
        }
    }
}

// ---------------------------------------------------------------------------
// Common memory pool config (`hd_common_mem_init`) `[V]`
// ---------------------------------------------------------------------------

pub const HD_COMMON_MEM_DDR_ID_0: u32 = 0;
pub const HD_COMMON_MEM_COMMON_POOL: u32 = 1;
/// User-defined pool type `100` (`0x64`), used by stock `device` for `TRIG_SNAPSHOT` (`04` §5, `05` §4). `[V]`
pub const HD_COMMON_MEM_USER_DEFINIED_POOL: u32 = 0x64;
/// User-defined pool type `0x65`, used for motion-detect MDBC working buffers (`10` §4). `[V]`
pub const HD_COMMON_MEM_USER_POOL_MD: u32 = 0x65;
pub const HD_COMMON_MEM_CNN_POOL: u32 = 0x6a;
pub const HD_COMMON_MEM_OSG_POOL_0: u32 = 0x71;
pub const HD_COMMON_MEM_OSG_POOL_1: u32 = 0x72;

/// Invalid block handle returned by `hd_common_mem_get_block` on failure (`-1`). `[V]`
pub const HD_COMMON_MEM_VB_INVALID_BLK: HdCommonMemVbBlk = 0xffff_ffff;

/// Returns `true` if a block handle returned by `hd_common_mem_get_block` is invalid.
///
/// Rejects `0` and the negative error/sentinel range `0xffff_f000..=0xffff_ffff` (`-4095..=-1`,
/// covering `HD_COMMON_MEM_VB_INVALID_BLK = 0xffff_ffff`, all `HD_RESULT` errors, and Linux
/// `-errno`), while accepting valid 32-bit ARMv7 kernel virtual address block handles with bit 31
/// set (e.g. `0xc000_0000..0xf000_0000`).
#[inline]
pub const fn is_invalid_vb_blk(blk: HdCommonMemVbBlk) -> bool {
    blk == 0 || blk >= 0xffff_f000
}

/// Returns `true` if a pool handle returned by `NVTMPP_IOC_VB_CREATE_POOL` (`0xc028_5004`) is invalid.
///
/// Mirrors [`is_invalid_vb_blk`]: rejects `0` and `-4095..=-1` (`NVTMPP_VB_INVALID_POOL = -1`
/// and Linux `-errno`), while accepting valid 32-bit ARMv7 kernel VA pool handles with bit 31 set
/// (e.g. `0x88b2_e720` -> negative as `i32`).
#[inline]
pub const fn is_invalid_vb_pool(pool: i32) -> bool {
    is_invalid_vb_blk(pool as u32)
}

pub const HD_COMMON_MEM_MAX_POOL_NUM: usize = 128;
pub const HD_COMMON_MEM_WIRE_MAX_POOLS: usize = 32;

/// Userspace pool descriptor passed inside `HdCommonMemInitConfig` (24 B). `[V]`
///
/// Note: `libhdal.so` swaps `ddr_id` and `pool_type` when packing into the
/// 32 x 20-byte wire slots of ioctl `0xc2885000`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdCommonMemPoolInfo {
    pub ddr_id: u32,
    pub pool_type: u32,
    pub blk_size: u32,
    pub blk_cnt: u32,
    pub reserved: [u32; 2],
}

/// Userspace pool config passed to `hd_common_mem_init` (128 x 24 B = 3072 B). `[V]`
// TODO(side-a): confirm no leading header word precedes `pool_info[0]`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdCommonMemInitConfig {
    pub pool_info: [HdCommonMemPoolInfo; HD_COMMON_MEM_MAX_POOL_NUM],
}

impl HdCommonMemInitConfig {
    pub const fn zeroed() -> Self {
        Self {
            pool_info: [HdCommonMemPoolInfo {
                ddr_id: 0,
                pool_type: 0,
                blk_size: 0,
                blk_cnt: 0,
                reserved: [0; 2],
            }; HD_COMMON_MEM_MAX_POOL_NUM],
        }
    }
}

impl Default for HdCommonMemInitConfig {
    fn default() -> Self {
        Self::zeroed()
    }
}

// ---------------------------------------------------------------------------
// Video capture (`videocap`, dev base `0x2000`) `[V]`
// ---------------------------------------------------------------------------

pub const HD_VIDEOCAP_PARAM_DEVCOUNT: u32 = 0;
pub const HD_VIDEOCAP_PARAM_SYSCAPS: u32 = 1;
pub const HD_VIDEOCAP_PARAM_SYSINFO: u32 = 2;
pub const HD_VIDEOCAP_PARAM_DRV_CONFIG: u32 = 3;
pub const HD_VIDEOCAP_PARAM_FUNC_CONFIG: u32 = 5;
pub const HD_VIDEOCAP_PARAM_IN_CROP: u32 = 7;
pub const HD_VIDEOCAP_PARAM_OUT: u32 = 8;
pub const HD_VIDEOCAP_PARAM_CTRL: u32 = 11;
pub const HD_VIDEOCAP_PARAM_IN: u32 = 12;

pub const HD_VIDEOCAP_SEN_IF_TYPE_MIPI_CSI: u32 = 5;
pub const HD_VIDEOCAP_SEN_MODE_AUTO: u32 = 0xffff_ffff;

pub const HD_VIDEOCAP_CTRL_FUNC_AE: u32 = 0x100;
pub const HD_VIDEOCAP_CTRL_FUNC_AWB: u32 = 0x200;
pub const HD_VIDEOCAP_CTRL_FUNC_SHDR: u32 = 0x1000;

pub const HD_VIDEOCAP_OUTFUNC_DIRECT: u32 = 0x1;
pub const HD_VIDEOCAP_OUTFUNC_ONEBUF: u32 = 0x2;

/// `HD_VIDEOCAP_DRV_CONFIG` (param id 3, ctrl handle) — 148 B (`0x94`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdVideocapDrvConfig {
    pub driver_name: [u8; 32],
    pub if_type: u32,
    pub vx1_en: u32,
    pub if_sel: u32,
    pub ctl_sel: u32,
    pub tx_type: u32,
    pub tge_en: u32,
    pub swap: u32,
    pub vcap_vd_src: u32,
    pub vcap_sync_set: u32,
    pub sensor_pinmux: u32,
    pub serial_if_pinmux: u32,
    pub cmd_if_pinmux: u32,
    pub clk_lane_sel: u32,
    pub sen_2_serial_pin_map: [i32; 8],
    pub ccir_msblsb_switch: u32,
    pub ccir_vd_hd_pin: u32,
    pub vx1_tx241_cko_pin: u32,
    pub vx1_tx241_cfg_2lane_mode: u32,
    pub option_en_mask: u32,
    pub option_sen_map_if: u32,
    pub option_if_time_out: u32,
    pub shdr_map: u32,
}

impl HdVideocapDrvConfig {
    pub const fn zeroed() -> Self {
        Self {
            driver_name: [0; 32],
            if_type: 0,
            vx1_en: 0,
            if_sel: 0,
            ctl_sel: 0,
            tx_type: 0,
            tge_en: 0,
            swap: 0,
            vcap_vd_src: 0,
            vcap_sync_set: 0,
            sensor_pinmux: 0,
            serial_if_pinmux: 0,
            cmd_if_pinmux: 0,
            clk_lane_sel: 0,
            sen_2_serial_pin_map: [0; 8],
            ccir_msblsb_switch: 0,
            ccir_vd_hd_pin: 0,
            vx1_tx241_cko_pin: 0,
            vx1_tx241_cfg_2lane_mode: 0,
            option_en_mask: 0,
            option_sen_map_if: 0,
            option_if_time_out: 0,
            shdr_map: 0,
        }
    }

    /// Creates a MIPI-CSI config populated with verified `IPC_56064M8MP` pinmux (`06` §1, `09` §2). `[V]`
    pub fn mipi_csi_default(driver_name: &str) -> Result<Self, &'static str> {
        let bytes = driver_name.as_bytes();
        if bytes.is_empty() || bytes.len() >= 32 {
            return Err("driver_name must be 1..31 bytes (NUL-terminated)");
        }
        let mut cfg = Self::zeroed();
        cfg.driver_name[..bytes.len()].copy_from_slice(bytes);
        cfg.if_type = HD_VIDEOCAP_SEN_IF_TYPE_MIPI_CSI;
        cfg.sensor_pinmux = IPC_56064M8MP_SENSOR_PINMUX;
        cfg.serial_if_pinmux = IPC_56064M8MP_SERIAL_IF_PINMUX;
        cfg.cmd_if_pinmux = IPC_56064M8MP_CMD_IF_PINMUX;
        cfg.clk_lane_sel = IPC_56064M8MP_CLK_LANE_SEL;
        cfg.sen_2_serial_pin_map = IPC_56064M8MP_SEN_2_SERIAL_PIN_MAP;
        Ok(cfg)
    }
}

impl Default for HdVideocapDrvConfig {
    fn default() -> Self {
        Self::zeroed()
    }
}

/// `HD_VIDEOCAP_CTRL` (param id 11, ctrl handle) — 4 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideocapCtrl {
    pub func: u32,
}

/// `HD_VIDEOCAP_IN` (param id 12, path handle) — 24 B (`0x18`). `[V]`
///
/// For `nvt_sen_gc8613` / 4K sensors on `IPC_56064M8MP` (`06` §1, `09` §2/§5), `pxlfmt` MUST be
/// uncompressed **`HD_VIDEO_PXLFMT_RAW12` (`0x410c_0000`)** (NOT `RAW12_NRX`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideocapIn {
    pub sen_mode: u32,
    pub frc: u32,
    pub dim: HdDim,
    pub pxlfmt: u32,
    pub out_frame_num: u32,
}

/// `HD_VIDEOCAP_CROP` (param id 7, path handle) — 52 B (`0x34`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideocapCrop {
    pub mode: u32,
    // TODO(side-a): words 1..2 (`+0x04..+0x0b`) are unlisted in `06` §1; confirm meaning/zeroing.
    pub reserved: [u32; 2],
    pub win: HdUrect,
    pub auto_ratio_w_h: u32,
    pub auto_factor: u32,
    pub auto_sft_x: u32,
    pub auto_sft_y: u32,
    pub align: HdDim,
}

/// `HD_VIDEOCAP_OUT` (param id 8, path handle) — 24 B (`0x18`). `[V]`
///
/// In DRAM mode (`out_func = 0`) on NA51089 4K (SIE1 rejects `RAW12_NRX` with `-35`),
/// `pxlfmt` uses uncompressed **`HD_VIDEO_PXLFMT_RAW12` (`0x410c_0000`)** (matching
/// `HdVideoprocDevConfig::in_max_pxlfmt`), with `dim = 0x0` (inherits `HD_VIDEOCAP_IN.dim`) or
/// explicit `3840x2160`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideocapOut {
    pub dim: HdDim,
    pub pxlfmt: u32,
    pub dir: u32,
    pub frc: u32,
    pub depth: u32,
}

/// `HD_VIDEOCAP_FUNC_CONFIG` (param id 5, path handle) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideocapFuncConfig {
    pub ddr_id: u32,
    pub out_func: u32,
}

// ---------------------------------------------------------------------------
// Video process (`videoproc`, dev base `0x2400`) `[V]`
// ---------------------------------------------------------------------------

pub const HD_VIDEOPROC_PARAM_DEVCOUNT: u32 = 0;
pub const HD_VIDEOPROC_PARAM_SYSCAPS: u32 = 1;
pub const HD_VIDEOPROC_PARAM_SYSINFO: u32 = 2;
pub const HD_VIDEOPROC_PARAM_DEV_CONFIG: u32 = 3;
pub const HD_VIDEOPROC_PARAM_CTRL: u32 = 4;
pub const HD_VIDEOPROC_PARAM_IN: u32 = 5;
pub const HD_VIDEOPROC_PARAM_IN_FRC: u32 = 6;
pub const HD_VIDEOPROC_PARAM_IN_CROP: u32 = 7;
pub const HD_VIDEOPROC_PARAM_IN_CROP_PSR: u32 = 8;
pub const HD_VIDEOPROC_PARAM_OUT: u32 = 9;
pub const HD_VIDEOPROC_PARAM_OUT_FRC: u32 = 10;
pub const HD_VIDEOPROC_PARAM_OUT_CROP: u32 = 11;
pub const HD_VIDEOPROC_PARAM_OUT_EX: u32 = 13;
pub const HD_VIDEOPROC_PARAM_OUT_EX_CROP: u32 = 14;
pub const HD_VIDEOPROC_PARAM_IN_STAMP_BUF: u32 = 15;
pub const HD_VIDEOPROC_PARAM_IN_STAMP_IMG: u32 = 16;
pub const HD_VIDEOPROC_PARAM_IN_STAMP_ATTR: u32 = 17;
pub const HD_VIDEOPROC_PARAM_IN_MASK_ATTR: u32 = 18;
pub const HD_VIDEOPROC_PARAM_IN_MOSAIC_ATTR: u32 = 19;
pub const HD_VIDEOPROC_PARAM_FUNC_CONFIG: u32 = 24;
pub const HD_VIDEOPROC_PARAM_LL_CONFIG: u32 = 25;

/// `HD_OSG_MASK_ATTR.type` values (`06` §4.2). `[V]`
pub const HD_OSG_MASK_TYPE_SOLID: u32 = 1;
pub const HD_OSG_MASK_TYPE_HOLLOW: u32 = 2;
pub const HD_OSG_MASK_TYPE_EX: u32 = 0x0f;

/// `HD_OSG_MOSAIC_ATTR.mosaic_blk_size` block sizes (`06` §4.2). `[V]`
pub const HD_OSG_MOSAIC_BLK_SIZE_8: u32 = 8;
pub const HD_OSG_MOSAIC_BLK_SIZE_16: u32 = 16;
pub const HD_OSG_MOSAIC_BLK_SIZE_32: u32 = 32;
pub const HD_OSG_MOSAIC_BLK_SIZE_64: u32 = 64;

/// Pipeline mode constants for `HdVideoprocDevConfig::pipe` (`06` §2, verified `[V]` from
/// `kflow_videoprocess.ko` `_isf_vdoprc_do_open`).
///
/// NOTE: Values like `0xf5`/`0xf1`/`0xf2` are rejected with `-11` (`not support pipe`) on
/// NA51089 (`NT98566`). Use `HD_VIDEOPROC_PIPE_RAWALL` (`0xfe`) for live 4K RAW streaming.
pub const HD_VIDEOPROC_PIPE_DEWARP: u32 = 0x0000_0010;
pub const HD_VIDEOPROC_PIPE_COLOR: u32 = 0x0000_0020;
pub const HD_VIDEOPROC_PIPE_SCALE: u32 = 0x0000_0040;
pub const HD_VIDEOPROC_PIPE_YUVAUX: u32 = 0x0000_00c2;
pub const HD_VIDEOPROC_PIPE_YUVALL: u32 = 0x0000_00e0;
pub const HD_VIDEOPROC_PIPE_YUVCAP: u32 = 0x0000_00e1;
pub const HD_VIDEOPROC_PIPE_RAWALL: u32 = 0x0000_00fe;
pub const HD_VIDEOPROC_PIPE_RAWCAP: u32 = 0x0000_00ff;
/// Bit 11 OR'd with a base pipe mode (e.g. `HD_VIDEOPROC_PIPE_RAWALL | HD_VIDEOPROC_PIPE_DIS = 0x8fe`).
pub const HD_VIDEOPROC_PIPE_DIS: u32 = 0x0000_0800;

/// `HD_VIDEOPROC_CTRL.func` / `DEV_CONFIG.ctrl_max.func` feature flags (`06` §2). `[V]`
pub const HD_VIDEOPROC_CTRL_FUNC_3DNR: u32 = 0x0001_0000;
pub const HD_VIDEOPROC_CTRL_FUNC_WDR: u32 = 0x0002_0000;
pub const HD_VIDEOPROC_CTRL_FUNC_SHDR: u32 = 0x0004_0000;
/// Rejected on NA51089 (`NT98566`); retained for completeness.
pub const HD_VIDEOPROC_CTRL_FUNC_DEFOG: u32 = 0x0008_0000;
pub const HD_VIDEOPROC_CTRL_FUNC_MOSAIC_YUV_SUBOUT: u32 = 0x0040_0000;
pub const HD_VIDEOPROC_CTRL_FUNC_YUV_SUBOUT: u32 = 0x0080_0000;
pub const HD_VIDEOPROC_CTRL_FUNC_3DNR_STA: u32 = 0x0100_0000;
pub const HD_VIDEOPROC_CTRL_FUNC_VA_SUBOUT: u32 = 0x0200_0000;

pub const HD_VIDEOPROC_INFUNC_DIRECT: u32 = 0x1;
pub const HD_VIDEOPROC_INFUNC_SHDR: u32 = 0x2;
pub const HD_VIDEOPROC_OUTFUNC_ONEBUF: u32 = 0x10;
pub const HD_VIDEOPROC_OUTFUNC_LOWLATENCY: u32 = 0x20;

/// `HD_VIDEOPROC_DEV_CONFIG` (param id 3, ctrl handle) — 120 B (`0x78`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdVideoprocDevConfig {
    pub pipe: u32,
    pub isp_id: u32,
    pub ctrl_max_func: u32,
    pub ctrl_max_ref_path_3dnr: HdPathId,
    pub in_max_func: u32,
    pub in_max_dim: HdDim,
    pub in_max_pxlfmt: u32,
    pub reserved: [u32; 22],
}

impl HdVideoprocDevConfig {
    pub const fn zeroed() -> Self {
        Self {
            pipe: 0,
            isp_id: 0,
            ctrl_max_func: 0,
            ctrl_max_ref_path_3dnr: 0,
            in_max_func: 0,
            in_max_dim: HdDim { w: 0, h: 0 },
            in_max_pxlfmt: 0,
            reserved: [0; 22],
        }
    }
}

impl Default for HdVideoprocDevConfig {
    fn default() -> Self {
        Self::zeroed()
    }
}

/// `HD_VIDEOPROC_CTRL` (param id 4, ctrl handle) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoprocCtrl {
    pub func: u32,
    pub ref_path_3dnr: HdPathId,
}

/// `HD_VIDEOPROC_IN` (param id 5, path handle) — 24 B (`0x18`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoprocIn {
    pub func: u32,
    pub dim: HdDim,
    pub pxlfmt: u32,
    pub dir: u32,
    pub frc: u32,
}

/// `HD_VIDEOPROC_OUT` (param id 9, path handle) — 52 B (`0x34`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoprocOut {
    pub func: u32,
    pub dim: HdDim,
    pub pxlfmt: u32,
    pub dir: u32,
    pub frc: u32,
    pub depth: u32,
    pub bg: HdDim,
    pub rect: HdUrect,
}

/// `HD_VIDEOPROC_FUNC_CONFIG` on ctrl handle (`0x2400ffff`) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoprocFuncConfigCtrl {
    pub ddr_id: u32,
    pub in_func: u32,
}

/// `HD_VIDEOPROC_FUNC_CONFIG` on path handle (`0x2400010x`) — 16 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoprocFuncConfigPath {
    pub ddr_id: u32,
    pub in_func: u32,
    pub out_func: u32,
    pub out_order: u32,
}

/// `HD_OSG_MASK_ATTR` (`HD_VIDEOPROC_PARAM_IN_MASK_ATTR`, param id `0x12`) — 48 B (`0x30`, 12 words). `[V]`
///
/// Userspace HDAL layout uses **interleaved** `(x, y)` pairs (`position[0..4]` = TL, TR, BR, BL).
/// Note that the direct `/proc/nvt_videosprite` kernel wire (`VDS_USER_CMD_SET_MASK_ATTR`)
/// expects **planar** `x[0..3]` followed by `y[0..3]`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdOsgMaskAttr {
    /// `HD_OSG_MASK_TYPE_SOLID` (`1`), `HOLLOW` (`2`), or `EX` (`0x0f`).
    pub r#type: u32,
    /// `0x00RRGGBB` (e.g. `0x0000_0000` for black).
    pub color: u32,
    /// Opacity `0..=255` (`255` = opaque).
    pub alpha: u32,
    /// Four convex quad vertices in `VIDEOPROC` input coordinates: `[TL, TR, BR, BL]`.
    pub position: [HdOsgPoint; 4],
    /// Border thickness in pixels (`0` for `SOLID`, even `>= 2` for `HOLLOW`).
    pub thick: u32,
}

impl HdOsgMaskAttr {
    /// Builds an axis-aligned solid rectangle privacy mask in sensor/input coordinates.
    #[inline]
    pub const fn solid_rect(
        x: i32,
        y: i32,
        width: u32,
        height: u32,
        color_rgb: u32,
        alpha: u32,
    ) -> Self {
        let x2 = x.saturating_add(width as i32);
        let y2 = y.saturating_add(height as i32);
        Self {
            r#type: HD_OSG_MASK_TYPE_SOLID,
            color: color_rgb & 0x00ff_ffff,
            alpha: if alpha > 255 { 255 } else { alpha },
            position: [
                HdOsgPoint { x, y },
                HdOsgPoint { x: x2, y },
                HdOsgPoint { x: x2, y: y2 },
                HdOsgPoint { x, y: y2 },
            ],
            thick: 0,
        }
    }
}

/// `HD_OSG_MOSAIC_ATTR` (`HD_VIDEOPROC_PARAM_IN_MOSAIC_ATTR`, param id `0x13`) — 48 B (`0x30`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdOsgMosaicAttr {
    pub position: [HdOsgPoint; 4],
    pub mosaic_blk_size: u32,
    pub reserved: [u32; 3],
}

// ---------------------------------------------------------------------------
// Video encoder (`videoenc`, dev base `0x2200`) `[V]`
// ---------------------------------------------------------------------------

pub const HD_VIDEOENC_PARAM_DEVCOUNT: u32 = 0;
pub const HD_VIDEOENC_PARAM_SYSCAPS: u32 = 1;
pub const HD_VIDEOENC_PARAM_PATH_CONFIG: u32 = 2;
pub const HD_VIDEOENC_PARAM_BUFINFO: u32 = 3;
pub const HD_VIDEOENC_PARAM_IN: u32 = 4;
pub const HD_VIDEOENC_PARAM_OUT_ENC_PARAM: u32 = 5;
pub const HD_VIDEOENC_PARAM_OUT_VUI: u32 = 6;
pub const HD_VIDEOENC_PARAM_OUT_DEBLOCK: u32 = 7;
pub const HD_VIDEOENC_PARAM_OUT_RATE_CONTROL: u32 = 8;
pub const HD_VIDEOENC_PARAM_OUT_USR_QP: u32 = 9;
pub const HD_VIDEOENC_PARAM_OUT_SLICE_SPLIT: u32 = 10;
pub const HD_VIDEOENC_PARAM_OUT_ENC_GDR: u32 = 11;
pub const HD_VIDEOENC_PARAM_OUT_ROI: u32 = 12;
pub const HD_VIDEOENC_PARAM_OUT_ROW_RC: u32 = 13;
pub const HD_VIDEOENC_PARAM_OUT_AQ: u32 = 14;
pub const HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME: u32 = 15;
pub const HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT: u32 = 16;
pub const HD_VIDEOENC_PARAM_IN_FRC: u32 = 24;
pub const HD_VIDEOENC_PARAM_FUNC_CONFIG: u32 = 26;
pub const HD_VIDEOENC_PARAM_OUT_ENC_PARAM2: u32 = 27;
pub const HD_VIDEOENC_PARAM_OUT_RATE_CONTROL2: u32 = 28;

pub const HD_CODEC_TYPE_JPEG: u32 = 0;
pub const HD_CODEC_TYPE_H264: u32 = 1;
pub const HD_CODEC_TYPE_H265: u32 = 2;

pub const HD_H264E_BASELINE_PROFILE: u32 = 66;
pub const HD_H264E_MAIN_PROFILE: u32 = 77;
pub const HD_H264E_HIGH_PROFILE: u32 = 100;
pub const HD_H265E_MAIN_PROFILE: u32 = 1;

pub const HD_H264E_LEVEL_3_1: u32 = 31;
pub const HD_H264E_LEVEL_4_0: u32 = 40;
pub const HD_H264E_LEVEL_5_0: u32 = 50;
pub const HD_H265E_LEVEL_4_0: u32 = 120;
pub const HD_H265E_LEVEL_5_0: u32 = 150;
pub const HD_H265E_LEVEL_5_1: u32 = 153;

pub const HD_H264E_CAVLC_CODING: u32 = 0;
pub const HD_H264E_CABAC_CODING: u32 = 1;
pub const HD_H265E_CABAC_CODING: u32 = 2;

pub const HD_RC_MODE_CBR: u32 = 1;
pub const HD_RC_MODE_VBR: u32 = 2;
pub const HD_RC_MODE_FIXQP: u32 = 3;
pub const HD_RC_MODE_EVBR: u32 = 4;

pub const HD_VIDEOENC_ISP_ID_IGNORE: u32 = 0xffff_ffff;
pub const HD_VIDEOENC_BS_SIGN: u32 = 0x4d54_5356; // "VSTM" little-endian

// `HD_VIDEOENC_BS.frame_type` enum (`11-isf-flow-direct-params.md` §6.2) `[V]`
pub const HD_FRAME_TYPE_IDR: u32 = 0;
pub const HD_FRAME_TYPE_P: u32 = 1;
pub const HD_FRAME_TYPE_B: u32 = 2; // [I]
pub const HD_FRAME_TYPE_KP: u32 = 3; // [I]

// Verified `video_pack[i].pack_type` NAL unit type values `[V]`
pub const H264_NALU_SLICE: u32 = 1;
pub const H264_NALU_IDR: u32 = 5;
pub const H264_NALU_SPS: u32 = 7;
pub const H264_NALU_PPS: u32 = 8;

pub const H265_NALU_TRAIL_R: u32 = 1;
pub const H265_NALU_IDR_W_RADL: u32 = 0x13; // 19
pub const H265_NALU_IDR_N_LP: u32 = 0x14; // 20
pub const H265_NALU_VPS: u32 = 0x20; // 32
pub const H265_NALU_SPS: u32 = 0x21; // 33
pub const H265_NALU_PPS: u32 = 0x22; // 34

/// `HD_VIDEOENC_PATH_CONFIG` (param id 2) — 120 B (`0x78`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdVideoencPathConfig {
    pub codec_type: u32,
    pub max_dim: HdDim,
    pub max_bitrate: u32,
    pub enc_buf_ms: u32,
    pub svc_layer: u32,
    pub ltr: u32,
    pub rotate: u32,
    pub source_output: u32,
    pub isp_id: u32,
    pub reserved: [u32; 20],
}

impl HdVideoencPathConfig {
    pub const fn zeroed() -> Self {
        Self {
            codec_type: 0,
            max_dim: HdDim { w: 0, h: 0 },
            max_bitrate: 0,
            enc_buf_ms: 0,
            svc_layer: 0,
            ltr: 0,
            rotate: 0,
            source_output: 0,
            isp_id: 0,
            reserved: [0; 20],
        }
    }
}

impl Default for HdVideoencPathConfig {
    fn default() -> Self {
        Self::zeroed()
    }
}

/// `HD_VIDEOENC_BUFINFO` (param id 3, `hd_videoenc_get` after `START`) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencBufInfo {
    pub phy_addr: u32,
    pub buf_size: u32,
}

/// `HD_VIDEOENC_IN` (param id 4) — 20 B (`0x14`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencIn {
    pub dim: HdDim,
    pub pxl_fmt: u32,
    pub dir: u32,
    pub frc: u32,
}

/// `HD_VIDEOENC_OUT` / `OUT2` (param id 5 / 27) for H.264/H.265 — 44 B (`0x2c`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencOutH26x {
    pub codec_type: u32,
    pub gop_num: u32,
    pub reserved: u32,
    pub ltr_interval: u32,
    pub ltr_pre_ref: u32,
    pub gray_en: u32,
    pub source_output: u32,
    pub profile: u32,
    pub level_idc: u32,
    pub svc_layer: u32,
    pub entropy_mode: u32,
}

/// `HD_VIDEOENC_OUT` / `OUT2` (param id 5 / 27) for JPEG — 44 B (`0x2c`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencOutJpeg {
    pub codec_type: u32,
    pub retstart_interval: u32,
    pub image_quality: u32,
    pub bitrate: u32,
    pub frame_rate_base: u32,
    pub frame_rate_incr: u32,
    pub reserved: [u32; 5],
}

/// `HD_H26XENC_RATE_CONTROL` / `RATE_CONTROL2` (param id 8 / 28) for CBR — 80 B (`0x50`). `[V]`
///
/// Zero-padded to the full `0x50`-byte union size so passing to either `id 8`
/// or `id 28` never reads out of bounds.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdH26xEncRcCbr {
    pub rc_mode: u32,
    pub bitrate: u32,
    pub frame_rate_base: u32,
    pub frame_rate_incr: u32,
    pub init_i_qp: u8,
    /// Note: `max_i_qp` precedes `min_i_qp` in the verified ABI. `[V]`
    pub max_i_qp: u8,
    pub min_i_qp: u8,
    pub init_p_qp: u8,
    /// Note: `max_p_qp` precedes `min_p_qp` in the verified ABI. `[V]`
    pub max_p_qp: u8,
    pub min_p_qp: u8,
    pub pad: [u8; 2],
    pub static_time: u32,
    pub ip_weight: i32,
    pub key_p_period: u32,
    pub kp_weight: i32,
    pub p2_weight: i32,
    pub p3_weight: i32,
    pub lt_weight: i32,
    pub motion_aq_str: i32,
    pub max_frame_size: u32,
    pub reserved: [u32; 5],
}

/// `HD_H26XENC_RATE_CONTROL` / `RATE_CONTROL2` (param id 8 / 28) for VBR — 80 B (`0x50`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdH26xEncRcVbr {
    pub rc_mode: u32,
    pub bitrate: u32,
    pub frame_rate_base: u32,
    pub frame_rate_incr: u32,
    pub init_i_qp: u8,
    pub max_i_qp: u8,
    pub min_i_qp: u8,
    pub init_p_qp: u8,
    pub max_p_qp: u8,
    pub min_p_qp: u8,
    pub pad: [u8; 2],
    pub static_time: u32,
    pub ip_weight: i32,
    pub change_pos: u32,
    pub key_p_period: u32,
    pub kp_weight: i32,
    pub p2_weight: i32,
    pub p3_weight: i32,
    pub lt_weight: i32,
    pub motion_aq_str: i32,
    pub max_frame_size: u32,
    pub reserved: [u32; 4],
}

/// `HD_H26XENC_RATE_CONTROL` / `RATE_CONTROL2` for FIXQP — 80 B (`0x50`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdH26xEncRcFixQp {
    pub rc_mode: u32,
    pub frame_rate_base: u32,
    pub frame_rate_incr: u32,
    pub fix_i_qp: u8,
    pub fix_p_qp: u8,
    pub pad: [u8; 2],
    pub reserved: [u32; 16],
}

/// `HD_H26XENC_VUI` (param id 6) — 24 B (`0x18`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdH26xEncVui {
    pub vui_en: u32,
    pub sar_width: u32,
    pub sar_height: u32,
    pub video_format: u32,
    pub color_range: u8,
    pub pad: [u8; 3],
    pub timing_present_flag: u32,
}

/// `HD_H26XENC_REQUEST_IFRAME` (param id 15) — 4 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdH26xEncRequestIframe {
    pub enable: u32,
}

/// `HD_H26XENC_TRIG_SNAPSHOT` (param id 16) — 12 B (`size` is IN/OUT; `05` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdH26xEncTrigSnapshot {
    pub phy_addr: u32,
    pub size: u32,
    pub image_quality: u32,
}

/// Minimum destination buffer size enforced by `libhdal.so` for `TRIG_SNAPSHOT` (`05` §4). `[V]`
#[inline]
pub const fn hd_videoenc_min_snapshot_buf_size(width: u32, height: u32) -> u32 {
    (width * height * 3) / 20
}

/// `HD_VIDEOENC_FUNC_CONFIG` (param id 26) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencFuncConfig {
    pub ddr_id: u32,
    pub in_func: u32,
}

/// Single NAL/bitstream pack inside `HdVideoencBs` — 12 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencPack {
    pub pack_type: u32,
    pub phy_addr: u32,
    pub size: u32,
}

/// `HD_VIDEOENC_BS` (pull / release bitstream struct) — 144 B (`0x90`). `[V]`
///
/// Both `u64` fields (`count` at `0x10`, `timestamp` at `0x50`) are naturally
/// 8-byte aligned on ARMv7 AAPCS and x86_64 SysV ABI.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoencBs {
    pub sign: u32,
    pub ddr_id: u32,
    pub vcodec_format: u32,
    pub pack_num: u32,
    pub count: u64,
    /// `HD_FRAME_TYPE_*` (`0` = IDR/I, `1` = P, `2` = B, `3` = KP; `11` §6.2). `[V]`
    pub frame_type: u32,
    pub svc_layer: u32,
    pub video_pack: [HdVideoencPack; 4],
    pub timestamp: u64,
    pub meta_qp: u32,
    pub reserved0: [u32; 8],
    pub meta_c: u32,
    pub meta_a: u32,
    pub reserved1: u32,
    pub blk: HdCommonMemVbBlk,
    pub meta_b: u32,
}

// ---------------------------------------------------------------------------
// Compile-time ABI size & field-offset assertions (verified against abi-spec/)
// ---------------------------------------------------------------------------

const _: () = {
    // Path ID encoding & key verified constants (`04`, `06` §1–2, `07` §6, `09` §1–2/5, `11`)
    assert!(HDAL_MEDIA_BUDGET_BYTES == 0x0800_0000);
    assert!(HDAL_MEDIA_EVB_BUDGET_BYTES == 0x0350_0000);
    assert!(POOL_BLK_RAW12_4K == 0x00c0_0000);
    assert!(POOL_BLK_RAW12_4K >= 3840 * 2160 * 12 / 8);
    assert!(POOL_BLK_SNAPSHOT_4K == 0x004b_f000);
    assert!(is_invalid_vb_blk(0));
    assert!(is_invalid_vb_blk(HD_COMMON_MEM_VB_INVALID_BLK));
    assert!(is_invalid_vb_blk((-12i32) as u32));
    assert!(is_invalid_vb_blk((-35i32) as u32));
    assert!(!is_invalid_vb_blk(0xc000_1000));
    assert!(!is_invalid_vb_blk(0x8000_0001));
    assert!(!is_invalid_vb_blk(1));
    assert!(is_invalid_vb_pool(0));
    assert!(is_invalid_vb_pool(-1));
    assert!(is_invalid_vb_pool(-22));
    assert!(!is_invalid_vb_pool(0x88b2_e720_u32 as i32));
    assert!(!is_invalid_vb_pool(0xc000_0001_u32 as i32));
    assert!(NA51089_MAX_DIRECT_STRIPE_WIDTH == 2688);
    assert!(IPC_56064M8MP_SENSOR_PINMUX == 0x220);
    assert!(IPC_56064M8MP_SERIAL_IF_PINMUX == 0xf01);
    assert!(IPC_56064M8MP_CMD_IF_PINMUX == 0x01);
    assert!(HD_ERR_TIMEDOUT == -15);
    assert!(HD_COMMON_MEM_MEM_TYPE_CACHE == 0);
    assert!(HD_VIDEOPROC_PIPE_DEWARP == 0x0000_0010);
    assert!(HD_VIDEOPROC_PIPE_COLOR == 0x0000_0020);
    assert!(HD_VIDEOPROC_PIPE_SCALE == 0x0000_0040);
    assert!(HD_VIDEOPROC_PIPE_YUVAUX == 0x0000_00c2);
    assert!(HD_VIDEOPROC_PIPE_YUVALL == 0x0000_00e0);
    assert!(HD_VIDEOPROC_PIPE_YUVCAP == 0x0000_00e1);
    assert!(HD_VIDEOPROC_PIPE_RAWALL == 0x0000_00fe);
    assert!(HD_VIDEOPROC_PIPE_RAWCAP == 0x0000_00ff);
    assert!(HD_VIDEOPROC_PIPE_DIS == 0x0000_0800);
    assert!(HD_VIDEOPROC_CTRL_FUNC_3DNR == 0x0001_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_WDR == 0x0002_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_SHDR == 0x0004_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_DEFOG == 0x0008_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_MOSAIC_YUV_SUBOUT == 0x0040_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_YUV_SUBOUT == 0x0080_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_3DNR_STA == 0x0100_0000);
    assert!(HD_VIDEOPROC_CTRL_FUNC_VA_SUBOUT == 0x0200_0000);
    assert!(HD_VIDEOCAP_0_CTRL == 0x2000_ffff);
    assert!(HD_VIDEOCAP_0_IN_0 == 0x2000_0100);
    assert!(HD_VIDEOCAP_0_OUT_0 == 0x2000_0001);
    assert!(HD_VIDEOPROC_0_CTRL == 0x2400_ffff);
    assert!(HD_VIDEOPROC_0_IN_0 == 0x2400_0100);
    assert!(HD_VIDEOPROC_0_OUT_0 == 0x2400_0001);
    assert!(HD_VIDEOPROC_0_OUT_4 == 0x2400_0005);
    assert!(HD_VIDEOENC_0_IN_0 == 0x2200_0100);
    assert!(HD_VIDEOENC_0_OUT_0 == 0x2200_0001);
    assert!(HD_VIDEOENC_0_IN_1 == 0x2200_0200);
    assert!(HD_VIDEOENC_0_OUT_1 == 0x2200_0002);
    assert!(HD_VIDEOENC_0_IN_2 == 0x2200_0300);
    assert!(HD_VIDEOENC_0_OUT_2 == 0x2200_0003);

    // Common mem init config (`04-nvtmpp-ioctl.md` §4)
    assert!(size_of::<HdCommonMemPoolInfo>() == 24);
    assert!(offset_of!(HdCommonMemPoolInfo, ddr_id) == 0x00);
    assert!(offset_of!(HdCommonMemPoolInfo, pool_type) == 0x04);
    assert!(offset_of!(HdCommonMemPoolInfo, blk_size) == 0x08);
    assert!(offset_of!(HdCommonMemPoolInfo, blk_cnt) == 0x0c);
    assert!(offset_of!(HdCommonMemPoolInfo, reserved) == 0x10);
    assert!(size_of::<HdCommonMemInitConfig>() == 128 * 24);

    // Videocap structs (`06-hdal-videocap-videoproc-videoout-gfx.md` §1)
    assert!(size_of::<HdVideocapDrvConfig>() == 0x94);
    assert!(offset_of!(HdVideocapDrvConfig, driver_name) == 0x00);
    assert!(offset_of!(HdVideocapDrvConfig, if_type) == 0x20);
    assert!(offset_of!(HdVideocapDrvConfig, vx1_en) == 0x24);
    assert!(offset_of!(HdVideocapDrvConfig, tge_en) == 0x34);
    assert!(offset_of!(HdVideocapDrvConfig, sensor_pinmux) == 0x44);
    assert!(offset_of!(HdVideocapDrvConfig, serial_if_pinmux) == 0x48);
    assert!(offset_of!(HdVideocapDrvConfig, cmd_if_pinmux) == 0x4c);
    assert!(offset_of!(HdVideocapDrvConfig, clk_lane_sel) == 0x50);
    assert!(offset_of!(HdVideocapDrvConfig, sen_2_serial_pin_map) == 0x54);
    assert!(offset_of!(HdVideocapDrvConfig, ccir_msblsb_switch) == 0x74);
    assert!(offset_of!(HdVideocapDrvConfig, vx1_tx241_cko_pin) == 0x7c);
    assert!(offset_of!(HdVideocapDrvConfig, option_en_mask) == 0x84);
    assert!(offset_of!(HdVideocapDrvConfig, shdr_map) == 0x90);

    assert!(size_of::<HdVideocapCtrl>() == 4);
    assert!(size_of::<HdVideocapIn>() == 0x18);
    assert!(offset_of!(HdVideocapIn, sen_mode) == 0x00);
    assert!(offset_of!(HdVideocapIn, frc) == 0x04);
    assert!(offset_of!(HdVideocapIn, dim) == 0x08);
    assert!(offset_of!(HdVideocapIn, pxlfmt) == 0x10);
    assert!(offset_of!(HdVideocapIn, out_frame_num) == 0x14);

    assert!(size_of::<HdVideocapCrop>() == 0x34);
    assert!(offset_of!(HdVideocapCrop, mode) == 0x00);
    assert!(offset_of!(HdVideocapCrop, win) == 0x0c);
    assert!(offset_of!(HdVideocapCrop, auto_ratio_w_h) == 0x1c);
    assert!(offset_of!(HdVideocapCrop, align) == 0x2c);

    assert!(size_of::<HdVideocapOut>() == 0x18);
    assert!(offset_of!(HdVideocapOut, dim) == 0x00);
    assert!(offset_of!(HdVideocapOut, pxlfmt) == 0x08);
    assert!(offset_of!(HdVideocapOut, dir) == 0x0c);
    assert!(offset_of!(HdVideocapOut, frc) == 0x10);
    assert!(offset_of!(HdVideocapOut, depth) == 0x14);

    assert!(size_of::<HdVideocapFuncConfig>() == 8);
    assert!(offset_of!(HdVideocapFuncConfig, ddr_id) == 0x00);
    assert!(offset_of!(HdVideocapFuncConfig, out_func) == 0x04);

    // Videoproc structs (`06-hdal-videocap-videoproc-videoout-gfx.md` §2)
    assert!(size_of::<HdVideoprocDevConfig>() == 0x78);
    assert!(offset_of!(HdVideoprocDevConfig, pipe) == 0x00);
    assert!(offset_of!(HdVideoprocDevConfig, isp_id) == 0x04);
    assert!(offset_of!(HdVideoprocDevConfig, ctrl_max_func) == 0x08);
    assert!(offset_of!(HdVideoprocDevConfig, ctrl_max_ref_path_3dnr) == 0x0c);
    assert!(offset_of!(HdVideoprocDevConfig, in_max_func) == 0x10);
    assert!(offset_of!(HdVideoprocDevConfig, in_max_dim) == 0x14);
    assert!(offset_of!(HdVideoprocDevConfig, in_max_pxlfmt) == 0x1c);

    assert!(size_of::<HdVideoprocCtrl>() == 8);
    assert!(offset_of!(HdVideoprocCtrl, func) == 0x00);
    assert!(offset_of!(HdVideoprocCtrl, ref_path_3dnr) == 0x04);

    assert!(size_of::<HdVideoprocIn>() == 0x18);
    assert!(offset_of!(HdVideoprocIn, func) == 0x00);
    assert!(offset_of!(HdVideoprocIn, dim) == 0x04);
    assert!(offset_of!(HdVideoprocIn, pxlfmt) == 0x0c);
    assert!(offset_of!(HdVideoprocIn, dir) == 0x10);
    assert!(offset_of!(HdVideoprocIn, frc) == 0x14);

    assert!(size_of::<HdVideoprocOut>() == 0x34);
    assert!(offset_of!(HdVideoprocOut, func) == 0x00);
    assert!(offset_of!(HdVideoprocOut, dim) == 0x04);
    assert!(offset_of!(HdVideoprocOut, pxlfmt) == 0x0c);
    assert!(offset_of!(HdVideoprocOut, dir) == 0x10);
    assert!(offset_of!(HdVideoprocOut, frc) == 0x14);
    assert!(offset_of!(HdVideoprocOut, depth) == 0x18);
    assert!(offset_of!(HdVideoprocOut, bg) == 0x1c);
    assert!(offset_of!(HdVideoprocOut, rect) == 0x24);

    assert!(size_of::<HdVideoprocFuncConfigCtrl>() == 8);
    assert!(size_of::<HdVideoprocFuncConfigPath>() == 16);
    assert!(offset_of!(HdVideoprocFuncConfigPath, out_func) == 0x08);
    assert!(offset_of!(HdVideoprocFuncConfigPath, out_order) == 0x0c);

    // OSG hardware privacy masks & FRC (`06` §4.2, `05` §4)
    assert!(hd_videoproc_in_mask(0, 0) == 0x2400_00e1);
    assert!(hd_videoproc_in_mask(0, 7) == 0x2400_00e8);
    assert!(is_hd_videoproc_mask_port(0x2400_00e1));
    assert!(is_hd_videoproc_mask_port(0x2400_01e7));
    assert!(!is_hd_videoproc_mask_port(0x2400_0001));
    assert!(matches!(
        hd_videoproc_mask_vid_rgn(0x2400_01e5),
        Some((0, 4))
    ));
    assert!(size_of::<HdOsgPoint>() == 8);
    assert!(size_of::<HdVideoFrc>() == 4);
    assert!(size_of::<HdOsgMaskAttr>() == 0x30);
    assert!(offset_of!(HdOsgMaskAttr, r#type) == 0x00);
    assert!(offset_of!(HdOsgMaskAttr, color) == 0x04);
    assert!(offset_of!(HdOsgMaskAttr, alpha) == 0x08);
    assert!(offset_of!(HdOsgMaskAttr, position) == 0x0c);
    assert!(offset_of!(HdOsgMaskAttr, thick) == 0x2c);
    assert!(size_of::<HdOsgMosaicAttr>() == 0x30);
    assert!(offset_of!(HdOsgMosaicAttr, mosaic_blk_size) == 0x20);

    // Videoenc structs (`05-hdal-videoenc-videodec.md` §4)
    assert!(size_of::<HdVideoencPathConfig>() == 0x78);
    assert!(offset_of!(HdVideoencPathConfig, codec_type) == 0x00);
    assert!(offset_of!(HdVideoencPathConfig, max_dim) == 0x04);
    assert!(offset_of!(HdVideoencPathConfig, max_bitrate) == 0x0c);
    assert!(offset_of!(HdVideoencPathConfig, enc_buf_ms) == 0x10);
    assert!(offset_of!(HdVideoencPathConfig, svc_layer) == 0x14);
    assert!(offset_of!(HdVideoencPathConfig, ltr) == 0x18);
    assert!(offset_of!(HdVideoencPathConfig, rotate) == 0x1c);
    assert!(offset_of!(HdVideoencPathConfig, source_output) == 0x20);
    assert!(offset_of!(HdVideoencPathConfig, isp_id) == 0x24);

    assert!(size_of::<HdVideoencBufInfo>() == 8);
    assert!(offset_of!(HdVideoencBufInfo, phy_addr) == 0x00);
    assert!(offset_of!(HdVideoencBufInfo, buf_size) == 0x04);

    assert!(size_of::<HdVideoencIn>() == 0x14);
    assert!(offset_of!(HdVideoencIn, dim) == 0x00);
    assert!(offset_of!(HdVideoencIn, pxl_fmt) == 0x08);
    assert!(offset_of!(HdVideoencIn, dir) == 0x0c);
    assert!(offset_of!(HdVideoencIn, frc) == 0x10);

    assert!(size_of::<HdVideoencOutH26x>() == 0x2c);
    assert!(offset_of!(HdVideoencOutH26x, codec_type) == 0x00);
    assert!(offset_of!(HdVideoencOutH26x, gop_num) == 0x04);
    assert!(offset_of!(HdVideoencOutH26x, ltr_interval) == 0x0c);
    assert!(offset_of!(HdVideoencOutH26x, ltr_pre_ref) == 0x10);
    assert!(offset_of!(HdVideoencOutH26x, gray_en) == 0x14);
    assert!(offset_of!(HdVideoencOutH26x, source_output) == 0x18);
    assert!(offset_of!(HdVideoencOutH26x, profile) == 0x1c);
    assert!(offset_of!(HdVideoencOutH26x, level_idc) == 0x20);
    assert!(offset_of!(HdVideoencOutH26x, svc_layer) == 0x24);
    assert!(offset_of!(HdVideoencOutH26x, entropy_mode) == 0x28);

    assert!(size_of::<HdVideoencOutJpeg>() == 0x2c);
    assert!(offset_of!(HdVideoencOutJpeg, codec_type) == 0x00);
    assert!(offset_of!(HdVideoencOutJpeg, retstart_interval) == 0x04);
    assert!(offset_of!(HdVideoencOutJpeg, image_quality) == 0x08);
    assert!(offset_of!(HdVideoencOutJpeg, bitrate) == 0x0c);
    assert!(offset_of!(HdVideoencOutJpeg, frame_rate_base) == 0x10);
    assert!(offset_of!(HdVideoencOutJpeg, frame_rate_incr) == 0x14);

    assert!(size_of::<HdH26xEncRcCbr>() == 0x50);
    assert!(offset_of!(HdH26xEncRcCbr, rc_mode) == 0x00);
    assert!(offset_of!(HdH26xEncRcCbr, bitrate) == 0x04);
    assert!(offset_of!(HdH26xEncRcCbr, frame_rate_base) == 0x08);
    assert!(offset_of!(HdH26xEncRcCbr, frame_rate_incr) == 0x0c);
    assert!(offset_of!(HdH26xEncRcCbr, init_i_qp) == 0x10);
    assert!(offset_of!(HdH26xEncRcCbr, max_i_qp) == 0x11);
    assert!(offset_of!(HdH26xEncRcCbr, min_i_qp) == 0x12);
    assert!(offset_of!(HdH26xEncRcCbr, init_p_qp) == 0x13);
    assert!(offset_of!(HdH26xEncRcCbr, max_p_qp) == 0x14);
    assert!(offset_of!(HdH26xEncRcCbr, min_p_qp) == 0x15);
    assert!(offset_of!(HdH26xEncRcCbr, static_time) == 0x18);
    assert!(offset_of!(HdH26xEncRcCbr, ip_weight) == 0x1c);
    assert!(offset_of!(HdH26xEncRcCbr, key_p_period) == 0x20);
    assert!(offset_of!(HdH26xEncRcCbr, max_frame_size) == 0x38);

    assert!(size_of::<HdH26xEncRcVbr>() == 0x50);
    assert!(offset_of!(HdH26xEncRcVbr, change_pos) == 0x20);
    assert!(offset_of!(HdH26xEncRcVbr, key_p_period) == 0x24);
    assert!(offset_of!(HdH26xEncRcVbr, max_frame_size) == 0x3c);

    assert!(size_of::<HdH26xEncRcFixQp>() == 0x50);
    assert!(offset_of!(HdH26xEncRcFixQp, fix_i_qp) == 0x0c);
    assert!(offset_of!(HdH26xEncRcFixQp, fix_p_qp) == 0x0d);

    assert!(size_of::<HdH26xEncVui>() == 0x18);
    assert!(offset_of!(HdH26xEncVui, color_range) == 0x10);
    assert!(offset_of!(HdH26xEncVui, timing_present_flag) == 0x14);

    assert!(size_of::<HdH26xEncRequestIframe>() == 4);
    assert!(size_of::<HdH26xEncTrigSnapshot>() == 12);
    assert!(size_of::<HdVideoencFuncConfig>() == 8);

    assert!(size_of::<HdVideoencPack>() == 12);
    assert!(offset_of!(HdVideoencPack, pack_type) == 0x00);
    assert!(offset_of!(HdVideoencPack, phy_addr) == 0x04);
    assert!(offset_of!(HdVideoencPack, size) == 0x08);

    assert!(size_of::<HdVideoencBs>() == 0x90);
    assert!(offset_of!(HdVideoencBs, sign) == 0x00);
    assert!(offset_of!(HdVideoencBs, ddr_id) == 0x04);
    assert!(offset_of!(HdVideoencBs, vcodec_format) == 0x08);
    assert!(offset_of!(HdVideoencBs, pack_num) == 0x0c);
    assert!(offset_of!(HdVideoencBs, count) == 0x10);
    assert!(offset_of!(HdVideoencBs, frame_type) == 0x18);
    assert!(offset_of!(HdVideoencBs, svc_layer) == 0x1c);
    assert!(offset_of!(HdVideoencBs, video_pack) == 0x20);
    assert!(offset_of!(HdVideoencBs, timestamp) == 0x50);
    assert!(offset_of!(HdVideoencBs, meta_qp) == 0x58);
    assert!(offset_of!(HdVideoencBs, meta_c) == 0x7c);
    assert!(offset_of!(HdVideoencBs, meta_a) == 0x80);
    assert!(offset_of!(HdVideoencBs, blk) == 0x88);
    assert!(offset_of!(HdVideoencBs, meta_b) == 0x8c);
};
