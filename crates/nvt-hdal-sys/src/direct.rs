//! Direct `/dev/isf_flowN` and `/dev/nvtmpp` kernel-wire ABI definitions.
//!
//! Enables driving Novatek HDAL kernel flow modules directly without `libhdal.so`.
//! Derived strictly from cleanroom `IPC_56064M8MP` kernel-wire specifications
//! (`abi-spec/03-isf-flow-ioctl.md`, `04-nvtmpp-ioctl.md`, `05`, `06`, `07`, `11`).
//!
//! All wire integers are little-endian. Fixed 32-bit ILP32 pointer-bearing ioctl structs
//! carry explicit `32` suffixes (`IsfFlowParamIoctl32`, `IsfFlowDataIoctl32`,
//! `NvtmppCacheSyncIoctl32`) so future 64-bit AArch64 `LP64` variants (`IPC_NT18`) can
//! coexist cleanly once verified.

use core::ffi::CStr;
use core::mem::{offset_of, size_of};

use crate::audio::{
    HD_DAL_AUDIOCAP_BASE, HD_DAL_AUDIODEC_BASE, HD_DAL_AUDIOENC_BASE, HD_DAL_AUDIOOUT_BASE,
};
use crate::types::{
    HD_CODEC_TYPE_H264, HD_CODEC_TYPE_H265, HD_CODEC_TYPE_JPEG, HD_COMMON_MEM_MAX_POOL_NUM,
    HD_DAL_VIDEOCAP_BASE, HD_DAL_VIDEODEC_BASE, HD_DAL_VIDEOENC_BASE, HD_DAL_VIDEOOUT_BASE,
    HD_DAL_VIDEOPROC_BASE, HD_FRAME_TYPE_B, HD_FRAME_TYPE_IDR, HD_FRAME_TYPE_KP, HD_FRAME_TYPE_P,
    HD_H264E_BASELINE_PROFILE, HD_H264E_CABAC_CODING, HD_H264E_CAVLC_CODING, HD_H264E_HIGH_PROFILE,
    HD_H264E_MAIN_PROFILE, HD_H265E_CABAC_CODING, HD_H265E_MAIN_PROFILE,
    HD_VIDEOPROC_CTRL_FUNC_3DNR, HD_VIDEOPROC_CTRL_FUNC_3DNR_STA, HD_VIDEOPROC_CTRL_FUNC_DEFOG,
    HD_VIDEOPROC_CTRL_FUNC_MOSAIC_YUV_SUBOUT, HD_VIDEOPROC_CTRL_FUNC_SHDR,
    HD_VIDEOPROC_CTRL_FUNC_VA_SUBOUT, HD_VIDEOPROC_CTRL_FUNC_WDR,
    HD_VIDEOPROC_CTRL_FUNC_YUV_SUBOUT, HdOsgMaskAttr, HdPathId, HdVideocapDrvConfig,
};

// ---------------------------------------------------------------------------
// Kernel device paths (`03` §1, `04` §2, `06` §4.4, `11` §2.1) `[V]`
// ---------------------------------------------------------------------------

pub const ISF_FLOW0_DEV_PATH: &CStr = c"/dev/isf_flow0";
pub const NVTMPP_DEV_PATH: &CStr = c"/dev/nvtmpp";
pub const NVT_VIDEOSPRITE_DEV_PATH: &CStr = c"/proc/nvt_videosprite";

// ---------------------------------------------------------------------------
// `/proc/nvt_videosprite` OSG hardware privacy-mask protocol (`06` §4.4) `[V]`
// ---------------------------------------------------------------------------

/// Magic header word (`+0x00`) required by `vds_user_ioctl` (`06` §4.4). `[V]`
pub const VDS_USER_MAGIC: u32 = 0x0133_ef57;

pub const VDS_USER_CMD_START: u32 = 0x04;
pub const VDS_USER_CMD_STOP: u32 = 0x05;
pub const VDS_USER_CMD_GET_MASK_ATTR: u32 = 0x0c;
pub const VDS_USER_CMD_SET_MASK_ATTR: u32 = 0x0d;
pub const VDS_USER_CMD_GET_MOSAIC_ATTR: u32 = 0x0e;
pub const VDS_USER_CMD_SET_MOSAIC_ATTR: u32 = 0x0f;
pub const VDS_USER_CMD_CLOSE: u32 = 0x10;
pub const VDS_USER_CMD_RESET: u32 = 0x11;
pub const VDS_USER_CMD_CFG_MAX: u32 = 0x13;
pub const VDS_USER_CMD_SET_ENC_MASK_ATTR: u32 = 0x17;
pub const VDS_USER_CMD_OPEN: u32 = 0x19;

/// Phase selector for hardware IME masks on `VIDEOPROC` (`06` §4.4). `[V]`
pub const VDS_PHASE_IME_MASK: u32 = 2;
/// Phase selector for encoder masks on `VIDEOENC` (`06` §4.4). `[V]`
pub const VDS_PHASE_ENC_MASK: u32 = 1;

/// Default 16-word `VDS_USER_CMD_CFG_MAX` (`0x13`) limits table (`06` §4.4). `[V]`
///
/// Words `[0..16]` = `[vdoprc_maxdev=2, vdoenc_maxpath=8, vdoout_maxdev=1, stamp_maximg=16,
/// vdoprc_stamp_ext=4, vdoprc_stamp_hw=16, vdoprc_mask_hw=8, vdoprc_mask_ext=64,
/// vdoenc_stamp_hw=32, vdoenc_stamp_ext=16, vdoenc_mask_hw=0, vdoenc_mask_ext=64,
/// vdoout_stamp_hw=0, vdoout_stamp_ext=16, vdoout_mask_hw=0, vdoout_mask_ext=64]`.
pub const VDS_CFG_MAX_DEFAULT: [u32; 16] = [2, 8, 1, 16, 4, 16, 8, 64, 32, 16, 0, 64, 0, 16, 0, 64];

/// 84-byte (`0x54`, 21 × `u32`) `/proc/nvt_videosprite` ioctl wire buffer (`06` §4.4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VdsUserIoctl {
    pub magic: u32,
    pub cmd: u32,
    pub phase: u32,
    pub rgn: u32,
    pub vid: u32,
    pub payload: [u32; 16],
}

impl VdsUserIoctl {
    #[inline]
    pub const fn new(cmd: u32, phase: u32, rgn: u32, vid: u32) -> Self {
        Self {
            magic: VDS_USER_MAGIC,
            cmd,
            phase,
            rgn,
            vid,
            payload: [0; 16],
        }
    }

    #[inline]
    pub const fn reset() -> Self {
        Self::new(VDS_USER_CMD_RESET, 0, 0, 0)
    }

    #[inline]
    pub const fn cfg_max(limits: [u32; 16]) -> Self {
        Self {
            magic: VDS_USER_MAGIC,
            cmd: VDS_USER_CMD_CFG_MAX,
            phase: 0,
            rgn: 0,
            vid: 0,
            payload: limits,
        }
    }

    #[inline]
    pub const fn open(phase: u32, rgn: u32, vid: u32) -> Self {
        Self::new(VDS_USER_CMD_OPEN, phase, rgn, vid)
    }

    #[inline]
    pub const fn start(phase: u32, rgn: u32, vid: u32) -> Self {
        Self::new(VDS_USER_CMD_START, phase, rgn, vid)
    }

    #[inline]
    pub const fn stop(phase: u32, rgn: u32, vid: u32) -> Self {
        Self::new(VDS_USER_CMD_STOP, phase, rgn, vid)
    }

    #[inline]
    pub const fn close(phase: u32, rgn: u32, vid: u32) -> Self {
        Self::new(VDS_USER_CMD_CLOSE, phase, rgn, vid)
    }

    /// Encodes `HdOsgMaskAttr` (interleaved `x, y` pairs) into the `/proc/nvt_videosprite`
    /// `SET_MASK_ATTR` (`0x0d`) **planar** wire format (`x[0..3]` at words `8..11`,
    /// `y[0..3]` at words `12..15`, `thick` at word `16`; `06` §4.4 `[V]`).
    #[inline]
    pub const fn set_mask_attr(phase: u32, rgn: u32, vid: u32, attr: &HdOsgMaskAttr) -> Self {
        let mut req = Self::new(VDS_USER_CMD_SET_MASK_ATTR, phase, rgn, vid);
        req.payload[0] = attr.r#type;
        req.payload[1] = attr.color;
        req.payload[2] = attr.alpha;
        req.payload[3] = attr.position[0].x as u32;
        req.payload[4] = attr.position[1].x as u32;
        req.payload[5] = attr.position[2].x as u32;
        req.payload[6] = attr.position[3].x as u32;
        req.payload[7] = attr.position[0].y as u32;
        req.payload[8] = attr.position[1].y as u32;
        req.payload[9] = attr.position[2].y as u32;
        req.payload[10] = attr.position[3].y as u32;
        req.payload[11] = attr.thick;
        req
    }
}

impl Default for VdsUserIoctl {
    fn default() -> Self {
        Self::new(0, 0, 0, 0)
    }
}

// ---------------------------------------------------------------------------
// `/dev/isf_flowN` ioctl commands (`'I'` = 0x49; `03` §2, `11` §2) `[V]`
// ---------------------------------------------------------------------------

pub const ISF_FLOW_IOC_SET_BIND: u32 = 0xc00c_4901;
pub const ISF_FLOW_IOC_GET_BIND: u32 = 0xc00c_4902;
pub const ISF_FLOW_IOC_SET_STATE: u32 = 0xc00c_4903;
pub const ISF_FLOW_IOC_GET_STATE: u32 = 0xc00c_4904;
pub const ISF_FLOW_IOC_SET_PARAM: u32 = 0xc014_4905;
pub const ISF_FLOW_IOC_GET_PARAM: u32 = 0xc014_4906;
pub const ISF_FLOW_IOC_RELEASE_DATA: u32 = 0xc018_490a;
pub const ISF_FLOW_IOC_PUSH_DATA: u32 = 0xc018_490b;
pub const ISF_FLOW_IOC_PULL_DATA: u32 = 0xc018_490c;
pub const ISF_FLOW_IOC_GET_TIMESTAMP: u32 = 0xc008_4910;
pub const ISF_FLOW_IOC_GET_MAXPATH: u32 = 0xc078_4911;
pub const ISF_FLOW_IOC_INIT: u32 = 0xc014_491f;
pub const ISF_FLOW_IOC_EXIT: u32 = 0xc014_4920;
pub const ISF_FLOW_IOC_CMD: u32 = 0xc014_4921;

// AArch64 LP64 `/dev/isf_flow0` ioctl commands (`NS02302` / `IPC_NT18`; `[V-NT18-REF]`)
pub const ISF_FLOW_IOC_SET_PARAM_64: u32 = 0xc020_4905;
pub const ISF_FLOW_IOC_GET_PARAM_64: u32 = 0xc020_4906;
pub const ISF_FLOW_IOC_RELEASE_DATA_64: u32 = 0xc020_490a;
pub const ISF_FLOW_IOC_PUSH_DATA_64: u32 = 0xc020_490b;
pub const ISF_FLOW_IOC_PULL_DATA_64: u32 = 0xc020_490c;
pub const ISF_FLOW_IOC_POLL_LIST_64: u32 = 0xc0a4_4911;

/// `ISF_FLOW_IOC_CMD` (`0xc014_4921`) command words (`11` §2.2). `[V]`
pub const ISF_CMD_UNIT_UNINIT: u32 = 0;
pub const ISF_CMD_UNIT_INIT: u32 = 1;

/// `ISF_FLOW_IOC_CMD` (`cmd = ISF_CMD_UNIT_INIT`, `dest = 0x008b_ffff`) `p2` flag for `VIDEOPROC`:
/// setting bit 16 (`CNN_SRAM_EN = 0`) stops `kdrv_videoprocess` from switching `cnn_shared_sram`
/// (`CG+0x18[29:28]`) away from `cnn_sram_cnn` to DCE and runs 4K DCE in 2-stripe LV2 so CNN0
/// NPU inference runs concurrently without shared-SRAM corruption (`13` §4). `[V]`
pub const VDOPRC_INIT_P2_KEEP_CNN_SRAM: u32 = 0x0001_0000;

/// Mask passed to `hd_common_sysconfig(0, VDOPRC_INIT_P2_KEEP_CNN_SRAM, 0, mask)` when using
/// `libhdal.so` (`09` §1.1, `13` §4). `[V]`
pub const HD_COMMON_SYSCONFIG_VDOPRC_CNN_MASK: u32 = 0x000f_0000;

/// `ISF_FLOW_IOC_SET_STATE` (`0xc00c_4903`) wire state commands (`11` §2.4). `[V]`
pub const ISF_STATE_CMD_OPEN: u32 = 0;
pub const ISF_STATE_CMD_START: u32 = 1;
pub const ISF_STATE_CMD_STOP: u32 = 2;
pub const ISF_STATE_CMD_CLOSE: u32 = 3;

/// `ISF_FLOW_IOC_GET_STATE` (`0xc00c_4904`) returned port states (`11` §2.4). `[V]`
pub const ISF_PORT_STATE_OFF: u32 = 0;
pub const ISF_PORT_STATE_READY: u32 = 1;
pub const ISF_PORT_STATE_RUN: u32 = 2;

/// Maximum struct payload size accepted by `isf_flow_drv_ioctl` (`11` §2.5). `[V]`
pub const ISF_FLOW_MAX_STRUCT_SIZE: usize = 0x1000;

/// FOURCC tags inside 176-byte `ISF_DATA` blobs (`03` §3.3, `11` §8.3). `[V]`
pub const ISF_DATA_SIGN: u32 = 0x4446_5349; // "ISFD"
pub const ISF_DATA_VDOENC_SIGN: u32 = 0x4d54_4556; // "VETM"
pub const ISF_DATA_AUDENC_SIGN: u32 = 0x434e_4541; // "AENC"
pub const ISF_DATA_SLICE_SIGN: u32 = 0x4349_4c53; // "SLIC"

// ---------------------------------------------------------------------------
// `/dev/nvtmpp` ioctl commands (`'P'` = 0x50; `04` §3–§4) `[V]`
// ---------------------------------------------------------------------------

pub const NVTMPP_IOC_VB_CONF: u32 = 0xc288_5000;
pub const NVTMPP_IOC_VB_INIT: u32 = 0x8004_5002;
pub const NVTMPP_IOC_VB_EXIT: u32 = 0x8004_5003;
pub const NVTMPP_IOC_VB_ALLOC: u32 = 0xc028_5004;
pub const NVTMPP_IOC_VB_CREATE_POOL: u32 = NVTMPP_IOC_VB_ALLOC;
pub const NVTMPP_IOC_VB_FREE_BLK: u32 = 0xc008_5005;
pub const NVTMPP_IOC_VB_DESTROY_POOL: u32 = NVTMPP_IOC_VB_FREE_BLK;
pub const NVTMPP_IOC_VB_GET_BLOCK: u32 = 0xc010_5006;
pub const NVTMPP_IOC_VB_REL_BLOCK: u32 = 0xc008_5007;
pub const NVTMPP_IOC_VB_BLK2PA: u32 = 0xc008_5008;
pub const NVTMPP_IOC_VB_CACHE_SYNC: u32 = 0xc010_5009;
pub const NVTMPP_IOC_VB_FREE: u32 = 0xc00c_500a;
pub const NVTMPP_IOC_VB_PA2VA: u32 = 0xc008_500b;
pub const NVTMPP_IOC_VB_VA2PA: u32 = 0xc008_5011;

// AArch64 LP64 `/dev/nvtmpp` ioctl commands (`NS02302` / `IPC_NT18`; `[V-NT18-REF]`)
pub const NVTMPP_IOC_VB_SET_CONF_64: u32 = 0xcc10_5000;
pub const NVTMPP_IOC_VB_GET_CONF_64: u32 = 0xcc10_5001;
pub const NVTMPP_IOC_VB_CREATE_POOL_64: u32 = 0xc030_5004;
pub const NVTMPP_IOC_VB_GET_BLOCK_64: u32 = 0xc018_5006;
pub const NVTMPP_IOC_VB_REL_BLOCK_64: u32 = 0xc010_5007;
pub const NVTMPP_IOC_VB_BLK2PA_64: u32 = 0xc010_5008;
pub const NVTMPP_IOC_VB_PA2VA_64: u32 = 0xc010_500b;
/// Note: command number `0x0c` on 64-bit `NS02302` (vs `0x09` on 32-bit `NA51089`). `[V-NT18-REF]`
pub const NVTMPP_IOC_VB_CACHE_SYNC_64: u32 = 0xc018_500c;
pub const NVTMPP_IOC_VB_VA2PA_64: u32 = 0xc010_5011;
pub const NVTMPP_IOC_VB_GET_COMM_POOL_RANGE_64: u32 = 0xc018_5012;

/// Header constant written at word 0 of `NVTMPP_IOC_VB_CONF` (`04` §4). `[V]`
pub const NVTMPP_WIRE_MAX_POOLS_HDR: u32 = 0x60;

/// DMA cache sync directions for `NVTMPP_IOC_VB_CACHE_SYNC` (`04` §4). `[V]`
pub const NVTMPP_CACHE_SYNC_BIDIR: u32 = 0;
pub const NVTMPP_CACHE_SYNC_TO_DEVICE: u32 = 1;
pub const NVTMPP_CACHE_SYNC_FROM_DEVICE: u32 = 2;

// ---------------------------------------------------------------------------
// Kernel `unit_id` & `port_id` encoding (`11` §1) `[V]`
// ---------------------------------------------------------------------------

pub const ISF_UNIT_VIDEOCAP_BASE: u32 = 0x81;
pub const ISF_UNIT_VIDEOOUT_BASE: u32 = 0x89;
pub const ISF_UNIT_VIDEOPROC_BASE: u32 = 0x8b;
pub const ISF_UNIT_VIDEOENC: u32 = 0x10b;
pub const ISF_UNIT_VIDEODEC: u32 = 0x11b;
pub const ISF_UNIT_AUDIOCAP_BASE: u32 = 0x12b;
pub const ISF_UNIT_AUDIOOUT_BASE: u32 = 0x12d;
pub const ISF_UNIT_AUDIOENC: u32 = 0x12f;
pub const ISF_UNIT_AUDIODEC: u32 = 0x13f;

pub const ISF_PORT_CTRL: u32 = 0xffff;
pub const ISF_PORT_UNBIND: u32 = 0xfff0;
pub const ISF_PORT_IN_BASE: u32 = 0x0080;

#[inline]
pub const fn isf_wire_path(unit_id: u32, port_id: u32) -> u32 {
    (unit_id << 16) | (port_id & 0xffff)
}

/// Converts an HDAL device ID (high 16 bits of `HdPathId`) into a kernel `unit_id` (`11` §1.1). `[V]`
#[inline]
pub const fn hdal_dev_to_unit_id(hdal_dev: u32) -> Option<u32> {
    if hdal_dev >= HD_DAL_VIDEOCAP_BASE && hdal_dev < HD_DAL_VIDEOCAP_BASE + 8 {
        Some(ISF_UNIT_VIDEOCAP_BASE + (hdal_dev - HD_DAL_VIDEOCAP_BASE))
    } else if hdal_dev >= HD_DAL_VIDEOOUT_BASE && hdal_dev < HD_DAL_VIDEOOUT_BASE + 2 {
        Some(ISF_UNIT_VIDEOOUT_BASE + (hdal_dev - HD_DAL_VIDEOOUT_BASE))
    } else if hdal_dev >= HD_DAL_VIDEOPROC_BASE && hdal_dev < HD_DAL_VIDEOPROC_BASE + 16 {
        Some(ISF_UNIT_VIDEOPROC_BASE + (hdal_dev - HD_DAL_VIDEOPROC_BASE))
    } else if hdal_dev == HD_DAL_VIDEOENC_BASE {
        Some(ISF_UNIT_VIDEOENC)
    } else if hdal_dev == HD_DAL_VIDEODEC_BASE {
        Some(ISF_UNIT_VIDEODEC)
    } else if hdal_dev >= HD_DAL_AUDIOCAP_BASE && hdal_dev < HD_DAL_AUDIOCAP_BASE + 2 {
        Some(ISF_UNIT_AUDIOCAP_BASE + (hdal_dev - HD_DAL_AUDIOCAP_BASE))
    } else if hdal_dev >= HD_DAL_AUDIOOUT_BASE && hdal_dev < HD_DAL_AUDIOOUT_BASE + 2 {
        Some(ISF_UNIT_AUDIOOUT_BASE + (hdal_dev - HD_DAL_AUDIOOUT_BASE))
    } else if hdal_dev == HD_DAL_AUDIOENC_BASE {
        Some(ISF_UNIT_AUDIOENC)
    } else if hdal_dev == HD_DAL_AUDIODEC_BASE {
        Some(ISF_UNIT_AUDIODEC)
    } else {
        None
    }
}

/// Returns `true` if `path_id` is a control path (`low 16 bits == 0xffff`).
#[inline]
pub const fn is_hdal_ctrl_path(path_id: HdPathId) -> bool {
    (path_id & 0xffff) == ISF_PORT_CTRL
}

/// Converts an HDAL path handle to its kernel control-port wire ID `(unit_id << 16) | 0xffff`. `[V]`
#[inline]
pub const fn hdal_path_to_wire_ctrl(path_id: HdPathId) -> Option<u32> {
    match hdal_dev_to_unit_id(path_id >> 16) {
        Some(unit) => Some(isf_wire_path(unit, ISF_PORT_CTRL)),
        None => None,
    }
}

/// Converts an HDAL path handle (combined or output-only) to its kernel output-port wire ID
/// `(unit_id << 16) | (out_id - 1)` (`11` §1.2). `[V]`
#[inline]
pub const fn hdal_path_to_wire_out(path_id: HdPathId) -> Option<u32> {
    if is_hdal_ctrl_path(path_id) {
        return None;
    }
    let out_1based = path_id & 0xff;
    if out_1based == 0 || out_1based > 0x80 {
        return None;
    }
    match hdal_dev_to_unit_id(path_id >> 16) {
        Some(unit) => Some(isf_wire_path(unit, out_1based - 1)),
        None => None,
    }
}

/// Converts an HDAL path handle (combined or input-only) to its kernel input-port wire ID
/// `(unit_id << 16) | (0x80 + (in_id - 1))` (`11` §1.2). `[V]`
#[inline]
pub const fn hdal_path_to_wire_in(path_id: HdPathId) -> Option<u32> {
    if is_hdal_ctrl_path(path_id) {
        return None;
    }
    let in_1based = (path_id >> 8) & 0xff;
    if in_1based == 0 || in_1based > 0x80 {
        return None;
    }
    match hdal_dev_to_unit_id(path_id >> 16) {
        Some(unit) => Some(isf_wire_path(unit, ISF_PORT_IN_BASE + (in_1based - 1))),
        None => None,
    }
}

// ---------------------------------------------------------------------------
// Common `kflow_common` parameter IDs (`11` §2.6) `[V]`
// ---------------------------------------------------------------------------

pub const ISF_PARAM_BIND_CAPS: u32 = 0x1001;
pub const ISF_PARAM_DDR_ID: u32 = 0x1002;
pub const ISF_PARAM_MULTI_BATCH: u32 = 0x100f;
pub const ISF_PARAM_VDO_MAX: u32 = 0x1010;
pub const ISF_PARAM_VDO_INFO: u32 = 0x1011;
pub const ISF_PARAM_VDO_WIN: u32 = 0x1012;
pub const ISF_PARAM_VDO_FPS: u32 = 0x1013;
pub const ISF_PARAM_VDO_SRC: u32 = 0x101f;
pub const ISF_PARAM_AUD_MAX_FRAME: u32 = 0x1020;
pub const ISF_PARAM_AUD_FRAME: u32 = 0x1021;
pub const ISF_PARAM_AUD_FPS: u32 = 0x1023;

// ---------------------------------------------------------------------------
// `kflow_audiocap` (`0x12b`) & `kflow_audioenc` (`0x12f`) kernel param IDs (`07` §3, `11` §8) `[V]`
// ---------------------------------------------------------------------------

pub const AUDCAP_PARAM_VOLUME: u32 = 0x19001;
pub const AUDCAP_PARAM_MONO_SEL: u32 = 0x19003;
pub const AUDCAP_PARAM_FRAME_NUM_MAX: u32 = 0x19005;
pub const AUDCAP_PARAM_FRAME_SAMPLE: u32 = 0x19010;
pub const AUDCAP_PARAM_OUT_AEC: u32 = 0x19011;
pub const AUDCAP_PARAM_OUT_ANR: u32 = 0x19012;
pub const AUDCAP_PARAM_BUFINFO_PHY_ADDR: u32 = 0x19014;
pub const AUDCAP_PARAM_BUFINFO_BUF_SIZE: u32 = 0x19015;
pub const AUDCAP_PARAM_FRAME_SAMPLE_MAX: u32 = 0x19016;
pub const AUDCAP_PARAM_DUAL_MONO: u32 = 0x19018;
pub const AUDCAP_PARAM_AEC_MAX: u32 = 0x19019;

pub const AUDENC_PARAM_CODEC: u32 = 0xf000;
pub const AUDENC_PARAM_CHANNELS: u32 = 0xf002;
pub const AUDENC_PARAM_SAMPLE_RATE: u32 = 0xf003;
pub const AUDENC_PARAM_SAMPLE_BIT: u32 = 0xf004;
pub const AUDENC_PARAM_AAC_ADTS: u32 = 0xf005;
pub const AUDENC_PARAM_REC_FORMAT: u32 = 0xf007;
pub const AUDENC_PARAM_MAX_MEM: u32 = 0xf008;
pub const AUDENC_PARAM_BUFINFO_PHY_ADDR: u32 = 0xf00b;
pub const AUDENC_PARAM_BUFINFO_BUF_SIZE: u32 = 0xf00c;
pub const AUDENC_PARAM_ENC_BUF_MS: u32 = 0xf00d;
pub const AUDENC_PARAM_PULL_QUEUE_MODE: u32 = 0xff00;

/// Encodes raw `ISF_DATA.h_data` (`+0x08`) into `HD_AUDIO_BS.blk` (`11` §8.3 `[V]`).
#[inline]
pub const fn audioenc_hdata_to_blk(h_data: u32) -> u32 {
    ((h_data & 0xffff_0000).wrapping_add(0x1200_0000)) | (h_data & 0xffff)
}

/// Decodes `HD_AUDIO_BS.blk` back to raw `ISF_DATA.h_data` (`+0x08`) for release (`11` §8.3 `[V]`).
#[inline]
pub const fn audioenc_blk_to_hdata(blk: u32) -> u32 {
    (blk & 0xffff) | ((blk >> 16).wrapping_sub(0x1200) << 16)
}

// ---------------------------------------------------------------------------
// `kflow_videocap` kernel parameter IDs (`11` §3.1) `[V]`
// ---------------------------------------------------------------------------

pub const VDOCAP_PARAM_PATTERN_GEN: u32 = 0x8000_1010;
pub const VDOCAP_PARAM_SHDR_ROLE: u32 = 0x8000_1011;
pub const VDOCAP_PARAM_CTRL_FUNC: u32 = 0x8000_1014;
pub const VDOCAP_PARAM_DRV_CONFIG: u32 = 0x8000_1015;
pub const VDOCAP_PARAM_IN_CONFIG: u32 = 0x8000_1016;
pub const VDOCAP_PARAM_CROP_ALIGN: u32 = 0x8000_1018;
pub const VDOCAP_PARAM_SYSINFO: u32 = 0x8000_101a;
pub const VDOCAP_PARAM_SYSCAPS: u32 = 0x8000_101b;
pub const VDOCAP_PARAM_OUT_DEPTH: u32 = 0x8000_101c;
/// Inverted vs HDAL `out_func & 1`: `0` = DIRECT, `1` = DRAM (`11` §3.1). `[V]`
pub const VDOCAP_PARAM_FLOW_MODE: u32 = 0x8000_101d;
pub const VDOCAP_PARAM_ONEBUF: u32 = 0x8000_101e;
pub const VDOCAP_PARAM_SHDR_MAP: u32 = 0x8000_1028;

// ---------------------------------------------------------------------------
// `kflow_videoproc` kernel parameter IDs (`11` §4.1) `[V]`
// ---------------------------------------------------------------------------

pub const VDOPRC_PARAM_PIPE: u32 = 0x8000_1010;
pub const VDOPRC_PARAM_CTRL_FUNC: u32 = 0x8000_101d;
pub const VDOPRC_PARAM_CTRL_MAX_FUNC: u32 = 0x8000_101f;
pub const VDOPRC_PARAM_ISP_ID: u32 = 0x8000_1027;
pub const VDOPRC_PARAM_REF_3DNR: u32 = 0x8000_1028;
pub const VDOPRC_PARAM_OUT_FRC_IMM: u32 = 0x8000_1029;
pub const VDOPRC_PARAM_IN_FRC_IMM: u32 = 0x8000_102a;
pub const VDOPRC_PARAM_POLL_LIST: u32 = 0x8000_102b;
pub const VDOPRC_PARAM_IN_FUNC: u32 = 0x8000_102c;
pub const VDOPRC_PARAM_OUT_FUNC: u32 = 0x8000_102d;
pub const VDOPRC_PARAM_LL_DELAY: u32 = 0x8000_102e;
pub const VDOPRC_PARAM_INIT_CAPS: u32 = 0x8000_1034;
pub const VDOPRC_PARAM_OUT_ORDER: u32 = 0x8000_1036;

// ---------------------------------------------------------------------------
// `kflow_videoenc` kernel parameter IDs (`11` §5.1) `[V]`
// ---------------------------------------------------------------------------

pub const VDOENC_PARAM_CODEC: u32 = 0xf000;
pub const VDOENC_PARAM_PROFILE: u32 = 0xf001;
pub const VDOENC_PARAM_MAX_MEM: u32 = 0xf004;
pub const VDOENC_PARAM_ENC_BUF_MS: u32 = 0xf005;
pub const VDOENC_PARAM_GOP_TYPE: u32 = 0xf008;
pub const VDOENC_PARAM_GOP_NUM: u32 = 0xf009;
pub const VDOENC_PARAM_REC_FORMAT: u32 = 0xf00a;
pub const VDOENC_PARAM_MIN_I_RATIO: u32 = 0xf00f;
pub const VDOENC_PARAM_MIN_P_RATIO: u32 = 0xf010;
pub const VDOENC_PARAM_SVC_LAYER: u32 = 0xf014;
pub const VDOENC_PARAM_LTR: u32 = 0xf015;
pub const VDOENC_PARAM_MULTI_TEMP_LAYER: u32 = 0xf016;
pub const VDOENC_PARAM_CBR: u32 = 0xf018;
pub const VDOENC_PARAM_EVBR: u32 = 0xf019;
pub const VDOENC_PARAM_VBR: u32 = 0xf01a;
pub const VDOENC_PARAM_FIXQP: u32 = 0xf01b;
pub const VDOENC_PARAM_AQ: u32 = 0xf01c;
pub const VDOENC_PARAM_RESET_IFRAME: u32 = 0xf02b;
pub const VDOENC_PARAM_ALLOC_SNAPSHOT_BUF: u32 = 0xf030;
pub const VDOENC_PARAM_TRIG_SNAPSHOT: u32 = 0xf032;
pub const VDOENC_PARAM_FPS_IMM: u32 = 0xf034;
pub const VDOENC_PARAM_FUNC: u32 = 0xf035;
pub const VDOENC_PARAM_BUFINFO_PHY_ADDR: u32 = 0xf037;
pub const VDOENC_PARAM_BUFINFO_BUF_SIZE: u32 = 0xf038;
pub const VDOENC_PARAM_ISP_ID: u32 = 0xf039;
pub const VDOENC_PARAM_LEVEL_IDC: u32 = 0xf03a;
pub const VDOENC_PARAM_ENTROPY: u32 = 0xf03b;
pub const VDOENC_PARAM_GRAY_EN: u32 = 0xf03c;
pub const VDOENC_PARAM_DEBLOCK: u32 = 0xf03d;
pub const VDOENC_PARAM_VUI: u32 = 0xf03f;
pub const VDOENC_PARAM_JPG_QUALITY: u32 = 0xf042;
pub const VDOENC_PARAM_JPG_RESTART_INTERVAL: u32 = 0xf043;
pub const VDOENC_PARAM_JPG_BITRATE: u32 = 0xf044;
pub const VDOENC_PARAM_JPG_FRAMERATE: u32 = 0xf045;
pub const VDOENC_PARAM_JPG_VBR_MODE: u32 = 0xf046;
pub const VDOENC_PARAM_POLL_LIST: u32 = 0xf047;
pub const VDOENC_PARAM_ROW_RC: u32 = 0xf048;
pub const VDOENC_PARAM_GOP_ONSTART: u32 = 0xf04e;
pub const VDOENC_PARAM_COLMV_EN: u32 = 0xf053;
pub const VDOENC_PARAM_TIMER_TRIG_COMP: u32 = 0xf064;

/// Default `rec_format` (`MEDIAREC_LIVEVIEW` / streaming; `11` §5.1–§5.2). `[V]`
pub const VDOENC_REC_FORMAT_LIVEVIEW: u32 = 7;

// ---------------------------------------------------------------------------
// HDAL <-> kernel unit enum translations (`11` §3.2, §4.2, §6) `[V]`
// ---------------------------------------------------------------------------

/// Translates `HD_VIDEOCAP_DRV_CONFIG.if_type` to kernel wire `if_type_wire` (`11` §3.2). `[V]`
#[inline]
pub const fn videocap_if_type_hdal2unit(if_type: u32) -> u32 {
    match if_type {
        5 | 10 => 2,     // MIPI-CSI
        6 => 1,          // LVDS
        7 => 3,          // SLVS-EC
        8 | 9 | 11 => 0, // PARALLEL / CCIR
        other => other,
    }
}

/// Translates HDAL `VIDEOPROC_CTRL.func` / `ctrl_max.func` bits to kernel wire bits (`11` §4.2). `[V]`
#[inline]
pub const fn videoproc_func_hdal2unit(hdal_func: u32) -> u32 {
    let mut wire = 0u32;
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_3DNR) != 0 {
        wire |= 0x0008;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_WDR) != 0 {
        wire |= 0x0001;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_SHDR) != 0 {
        wire |= 0x0002;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_DEFOG) != 0 {
        wire |= 0x0004;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_MOSAIC_YUV_SUBOUT) != 0 {
        wire |= 0x00c0;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_YUV_SUBOUT) != 0 {
        wire |= 0x0080;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_3DNR_STA) != 0 {
        wire |= 0x0200;
    }
    if (hdal_func & HD_VIDEOPROC_CTRL_FUNC_VA_SUBOUT) != 0 {
        wire |= 0x0100;
    }
    if (hdal_func & 0x0400_0000) != 0 {
        wire |= 0x0800;
    }
    wire
}

/// Translates HDAL `HD_CODEC_TYPE_*` (`0..=2`) to kernel unit codec ID (`1..=3`) (`11` §6.1). `[V]`
#[inline]
pub const fn videoenc_codec_hdal2unit(hdal_codec: u32) -> u32 {
    match hdal_codec {
        HD_CODEC_TYPE_JPEG => 1,
        HD_CODEC_TYPE_H264 => 2,
        HD_CODEC_TYPE_H265 => 3,
        _ => 0xffff_ffff,
    }
}

/// Translates kernel unit codec ID (`1..=3`) to HDAL `HD_CODEC_TYPE_*` (`0..=2`) (`11` §6.1). `[V]`
#[inline]
pub const fn videoenc_codec_unit2hdal(unit_codec: u32) -> u32 {
    match unit_codec {
        1 => HD_CODEC_TYPE_JPEG,
        2 => HD_CODEC_TYPE_H264,
        3 => HD_CODEC_TYPE_H265,
        _ => 0xffff_ffff,
    }
}

/// Translates HDAL `HD_FRAME_TYPE_*` to kernel `ISF_DATA.unit_frame_type` (`11` §6.2). `[V]`
#[inline]
pub const fn videoenc_frametype_hdal2unit(hdal_ft: u32) -> u32 {
    match hdal_ft {
        HD_FRAME_TYPE_IDR => 3,
        HD_FRAME_TYPE_P => 2,
        HD_FRAME_TYPE_B => 0,
        HD_FRAME_TYPE_KP => 4,
        _ => 0xffff_ffff,
    }
}

/// Translates kernel `ISF_DATA.unit_frame_type` to HDAL `HD_FRAME_TYPE_*` (`11` §6.2). `[V]`
#[inline]
pub const fn videoenc_frametype_unit2hdal(unit_ft: u32) -> u32 {
    match unit_ft {
        3 => HD_FRAME_TYPE_IDR,
        2 => HD_FRAME_TYPE_P,
        0 => HD_FRAME_TYPE_B,
        4 => HD_FRAME_TYPE_KP,
        _ => 0xffff_ffff,
    }
}

/// Translates HDAL H.264/H.265 `profile` to kernel unit `0xf001` (`11` §6.3). `[V]`
#[inline]
pub const fn videoenc_profile_hdal2unit(hdal_profile: u32) -> u32 {
    match hdal_profile {
        HD_H264E_BASELINE_PROFILE => 0,
        HD_H264E_MAIN_PROFILE | HD_H265E_MAIN_PROFILE => 1,
        HD_H264E_HIGH_PROFILE => 2,
        _ => 0xffff_ffff,
    }
}

/// Translates HDAL `svc_layer` (`0..=2`) to kernel unit `0xf014` (`11` §6.4). `[V]`
#[inline]
pub const fn videoenc_svc_hdal2unit(svc: u32) -> u32 {
    if svc <= 2 { svc } else { 0xffff_ffff }
}

/// Translates HDAL `entropy_mode` (`0`=CAVLC, `1`=H.264 CABAC, `2`=H.265 CABAC) to kernel `0xf03b` (`11` §6.5). `[V]`
#[inline]
pub const fn videoenc_entropy_hdal2unit(entropy: u32) -> u32 {
    match entropy {
        HD_H264E_CAVLC_CODING => 0,
        HD_H264E_CABAC_CODING | HD_H265E_CABAC_CODING => 1,
        _ => 0xffff_ffff,
    }
}

// ---------------------------------------------------------------------------
// `/dev/nvtmpp` wire structs (`04` §4)
// ---------------------------------------------------------------------------

/// Single 20-byte packed pool slot inside `NVTMPP_IOC_VB_CONF` (`04` §4). `[V]`
///
/// Note: `pool_type` precedes `ddr_id` on the kernel wire (swapped vs `HdCommonMemPoolInfo`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppWirePool {
    pub pool_type: u32,
    pub ddr_id: u32,
    pub blk_size: u32,
    pub blk_cnt: u32,
    pub reserved: u32,
}

/// 648-byte (`0x288`) pool config record for `NVTMPP_IOC_VB_CONF` (`0xc288_5000`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NvtmppWireInitConfig {
    pub max_pools_hdr: u32,
    pub pools: [NvtmppWirePool; 32],
    pub status: i32,
}

impl NvtmppWireInitConfig {
    pub const fn new() -> Self {
        Self {
            max_pools_hdr: NVTMPP_WIRE_MAX_POOLS_HDR,
            pools: [NvtmppWirePool {
                pool_type: 0,
                ddr_id: 0,
                blk_size: 0,
                blk_cnt: 0,
                reserved: 0,
            }; 32],
            status: 0,
        }
    }
}

impl Default for NvtmppWireInitConfig {
    fn default() -> Self {
        Self::new()
    }
}

/// 16-byte (`0x10`) ILP32 cache-sync record for `NVTMPP_IOC_VB_CACHE_SYNC` (`0xc010_5009`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppCacheSyncIoctl32 {
    pub virt_addr: u32,
    pub size: u32,
    pub dir: u32,
    pub reserved: u32,
}

/// 16-byte (`0x10`) `VB_GET_BLOCK` record for `NVTMPP_IOC_VB_GET_BLOCK` (`0xc010_5006`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppGetBlockIoctl {
    /// IN: pool handle (`-1` = common pool, or user pool type e.g. `0x64`).
    pub pool: i32,
    /// IN: requested block size in bytes.
    pub blk_size: u32,
    /// IN: DDR bank index (`0` = DDR0 on NT98566).
    pub ddr_id: u32,
    /// OUT: allocated block handle (`0xcxxxxxxx`, or `0`/error on failure).
    pub out_blk: u32,
}

/// 8-byte `VB_REL_BLOCK` record for `NVTMPP_IOC_VB_REL_BLOCK` (`0xc008_5007`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppRelBlockIoctl {
    pub blk: u32,
    pub out_status: i32,
}

/// 8-byte `VB_BLK2PA` record for `NVTMPP_IOC_VB_BLK2PA` (`0xc008_5008`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppBlk2PaIoctl {
    pub blk: u32,
    pub out_pa: u32,
}

/// 40-byte (`0x28`) `VB_CREATE_POOL` record for `NVTMPP_IOC_VB_ALLOC` (`0xc028_5004`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppCreatePoolIoctl32 {
    pub pool_name: [u8; 24],
    pub blk_size: u32,
    pub blk_cnt: u32,
    pub ddr_id: u32,
    /// OUT: created pool handle, or `-1` on failure.
    pub out_pool: i32,
}

/// 8-byte `VB_DESTROY_POOL` record for `NVTMPP_IOC_VB_FREE_BLK` (`0xc008_5005`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppDestroyPoolIoctl32 {
    pub pool: i32,
    pub out_status: i32,
}

/// 12-byte `VB_PA_TO_POOL` record for `NVTMPP_IOC_VB_FREE` (`0xc00c_500a`; `04` §4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppPaToPoolIoctl32 {
    pub phy_addr: u32,
    pub out_pool: i32,
    pub out_size: u32,
}

// ---------------------------------------------------------------------------
// AArch64 LP64 `/dev/nvtmpp` & `/dev/isf_flow0` wire structs (`NS02302` `[V-NT18-REF]`)
// ---------------------------------------------------------------------------

/// 24-byte LP64 pool entry inside `NVTMPP_IOC_VB_SET_CONF_64` (`0xcc10_5000`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppWirePool64 {
    pub pool_type: u32,
    pub ddr_id: u32,
    pub blk_size: u64,
    pub blk_cnt: u32,
    pub reserved: u32,
}

/// 3088-byte (`0xc10`) LP64 pool config record for `NVTMPP_IOC_VB_SET_CONF_64` (`0xcc10_5000`)
/// and `VB_GET_CONF_64` (`0xcc10_5001`), with `status` at `+0xc08`. `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NvtmppWireInitConfig64 {
    pub max_pools_hdr: u32,
    pub pad0: u32,
    pub pools: [NvtmppWirePool64; HD_COMMON_MEM_MAX_POOL_NUM],
    pub status: i32,
    pub pad1: u32,
}

impl NvtmppWireInitConfig64 {
    pub const fn new() -> Self {
        Self {
            max_pools_hdr: NVTMPP_WIRE_MAX_POOLS_HDR,
            pad0: 0,
            pools: [NvtmppWirePool64 {
                pool_type: 0,
                ddr_id: 0,
                blk_size: 0,
                blk_cnt: 0,
                reserved: 0,
            }; HD_COMMON_MEM_MAX_POOL_NUM],
            status: 0,
            pad1: 0,
        }
    }
}

impl Default for NvtmppWireInitConfig64 {
    fn default() -> Self {
        Self::new()
    }
}

/// 48-byte (`0x30`) LP64 `VB_CREATE_POOL` record (`0xc030_5004`, `out_pool` at `+0x28`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppCreatePoolIoctl64 {
    pub pool_name: [u8; 24],
    pub blk_size: u64,
    pub blk_cnt: u32,
    pub ddr_id: u32,
    pub out_pool: u64,
}

/// 24-byte (`0x18`) LP64 `VB_GET_BLOCK` record (`0xc018_5006`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppGetBlockIoctl64 {
    pub pool: u64,
    pub blk_size: u32,
    pub ddr_id: u32,
    pub out_blk: u64,
}

/// 16-byte (`0x10`) LP64 `VB_REL_BLOCK` record (`0xc010_5007`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppRelBlockIoctl64 {
    pub blk: u64,
    pub out_status: i32,
    pub pad: u32,
}

/// 16-byte (`0x10`) LP64 `VB_BLK2PA` / `PA2VA` / `VA2PA` record (`0xc010_5008`/`500b`/`5011`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppBlk2PaIoctl64 {
    pub blk: u64,
    pub out_pa: u64,
}

/// 24-byte (`0x18`) LP64 `CACHE_SYNC` record (`0xc018_500c`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppCacheSyncIoctl64 {
    pub virt_addr: u64,
    pub len: u64,
    pub dma_dir: u32,
    pub pad: u32,
}

/// 24-byte (`0x18`) LP64 `GET_COMM_POOL_RANGE` record (`0xc018_5012`). `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppCommPoolRangeIoctl64 {
    pub ddr_id: u32,
    pub pad: u32,
    pub start_pa: u64,
    pub size: u64,
}

/// 32-byte (`0x20`) LP64 `SET_PARAM` (`0xc020_4905`) / `GET_PARAM` (`0xc020_4906`) record. `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowParamIoctl64 {
    pub status: i32,
    pub path_id: u32,
    pub param_id: u32,
    pub pad0: u32,
    pub value: u64,
    pub size: u32,
    pub pad1: u32,
}

/// 32-byte (`0x20`) LP64 `RELEASE_DATA`/`PUSH_DATA`/`PULL_DATA` (`0xc020_490a..490c`) record. `[V-NT18-REF]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowDataIoctl64 {
    pub status: i32,
    pub path_id: u32,
    pub data_ptr: u64,
    pub wait_ms: i32,
    pub pad: [u32; 3],
}

/// 296-byte (`0x128`) LP64 `ISF_DATA` blob (`NS02302` / `IPC_NT18`). `[V-NT18-REF]`
///
/// NOTE: Internal LP64 field offsets beyond the 296-byte total size are pending exact
/// `IPC_NT18NA58MP` kernel verification (`[V-NT18-REF]`).
#[repr(C, align(8))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsfDataBlob64 {
    pub raw: [u8; 296],
}

impl IsfDataBlob64 {
    #[inline]
    pub const fn zeroed() -> Self {
        Self { raw: [0; 296] }
    }
}

impl Default for IsfDataBlob64 {
    fn default() -> Self {
        Self::zeroed()
    }
}

// ---------------------------------------------------------------------------
// `/dev/isf_flowN` ioctl wire structs (`03` §3, `11` §2) `[V]`
// ---------------------------------------------------------------------------

/// 20-byte record for `ISF_FLOW_IOC_INIT` (`0xc014_491f`) and `EXIT` (`0xc014_4920`) (`11` §2.1). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowInitIoctl {
    pub status: i32,
    pub w1: u32,
    pub w2: u32,
    pub w3: u32,
    pub cfg: u32,
}

/// 20-byte record for `ISF_FLOW_IOC_CMD` (`0xc014_4921`; `11` §2.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowCmdIoctl {
    pub status: i32,
    pub cmd: u32,
    pub path_id: u32,
    pub p1: u32,
    pub p2: u32,
}

/// 12-byte record for `SET_BIND`/`GET_BIND`/`SET_STATE`/`GET_STATE` (`0xc00c_4901..4904`; `11` §2.3–§2.4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowBindStateIoctl {
    pub status: i32,
    pub path_id: u32,
    pub arg: u32,
}

/// 20-byte ILP32 record for `SET_PARAM` (`0xc014_4905`) and `GET_PARAM` (`0xc014_4906`) (`11` §2.5). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowParamIoctl32 {
    pub status: i32,
    pub path_id: u32,
    pub param_id: u32,
    pub value: u32,
    pub size: u32,
}

/// 24-byte ILP32 record for `RELEASE_DATA`/`PUSH_DATA`/`PULL_DATA` (`0xc018_490a..490c`; `03` §3.3). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowDataIoctl32 {
    pub status: i32,
    pub path_id: u32,
    pub data_ptr: u32,
    pub flags: u32,
    pub reserved_a: u32,
    pub reserved_b: u32,
}

/// 120-byte (`0x78`) DT maxpath query record for `ISF_FLOW_IOC_GET_MAXPATH` (`0xc078_4911`; `03` §3.4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfFlowMaxPathIoctl {
    pub vdocap_active_list: [u32; 8],
    pub vdoprc_maxdevice: u32,
    pub vdoenc_maxpath: u32,
    pub vdodec_maxpath: u32,
    pub vdoout_maxdevice: u32,
    pub adocap_maxdevice: u32,
    pub adoout_maxdevice: u32,
    pub adoenc_maxpath: u32,
    pub adodec_maxpath: u32,
    pub gfx_maxjob: u32,
    pub stamp_maximg: u32,
    pub vdoprc_maxstamp: u32,
    pub vdoprc_maxmask: u32,
    pub vdoenc_maxstamp: u32,
    pub vdoenc_maxmask: u32,
    pub vdoout_maxstamp: u32,
    pub vdoout_maxmask: u32,
    pub reserved: [u32; 6],
}

/// 176-byte (`0xb0`) kernel `ISF_DATA` video-encoder bitstream blob (`03` §3.3). `[V]`
///
/// Uses split `u32` halves for `count` (`0x38`) and `timestamp` (`0x94`, 4-byte aligned on wire)
/// so the layout is exact 176 B with zero compiler alignment padding on both ILP32 and LP64 hosts.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsfDataBlob {
    pub sign: u32,            // 0x00 ("ISFD")
    pub pad0: u32,            // 0x04
    pub blk: u32,             // 0x08
    pub pad1: [u32; 3],       // 0x0c..0x18
    pub data_sign: u32,       // 0x18 ("VETM")
    pub pad2: [u32; 4],       // 0x1c..0x2c
    pub unit_codec: u32,      // 0x2c (1=JPEG, 2=H.264, 3=H.265)
    pub pad3: [u32; 2],       // 0x30..0x38
    pub count_lo: u32,        // 0x38
    pub count_hi: u32,        // 0x3c
    pub pad4: u32,            // 0x40
    pub main_size: u32,       // 0x44
    pub pad5: [u32; 3],       // 0x48..0x54
    pub sps_size: u32,        // 0x54
    pub pad6: u32,            // 0x58
    pub pps_size: u32,        // 0x5c
    pub pad7: u32,            // 0x60
    pub vps_size: u32,        // 0x64
    pub unit_frame_type: u32, // 0x68
    pub pad8: [u32; 2],       // 0x6c..0x74
    pub svc_layer: u32,       // 0x74
    pub is_keyframe: u32,     // 0x78
    pub main_phy_addr: u32,   // 0x7c
    pub sps_phy_addr: u32,    // 0x80
    pub pps_phy_addr: u32,    // 0x84
    pub vps_phy_addr: u32,    // 0x88
    pub meta_a: u32,          // 0x8c
    pub meta_b: u32,          // 0x90
    pub timestamp_lo: u32,    // 0x94 (4-byte aligned on wire!)
    pub timestamp_hi: u32,    // 0x98
    pub qp_or_meta: u32,      // 0x9c
    pub ddr_id: u32,          // 0xa0
    pub slice_sign: u32,      // 0xa4
    pub slice_size: u32,      // 0xa8
    pub meta_c: u32,          // 0xac
}

impl IsfDataBlob {
    pub const fn zeroed() -> Self {
        Self {
            sign: 0,
            pad0: 0,
            blk: 0,
            pad1: [0; 3],
            data_sign: 0,
            pad2: [0; 4],
            unit_codec: 0,
            pad3: [0; 2],
            count_lo: 0,
            count_hi: 0,
            pad4: 0,
            main_size: 0,
            pad5: [0; 3],
            sps_size: 0,
            pad6: 0,
            pps_size: 0,
            pad7: 0,
            vps_size: 0,
            unit_frame_type: 0,
            pad8: [0; 2],
            svc_layer: 0,
            is_keyframe: 0,
            main_phy_addr: 0,
            sps_phy_addr: 0,
            pps_phy_addr: 0,
            vps_phy_addr: 0,
            meta_a: 0,
            meta_b: 0,
            timestamp_lo: 0,
            timestamp_hi: 0,
            qp_or_meta: 0,
            ddr_id: 0,
            slice_sign: 0,
            slice_size: 0,
            meta_c: 0,
        }
    }

    /// Minimal video-encoder release descriptor (`"ISFD"`, `blk`, `"VETM"`; `03` §3.3). `[V]`
    pub const fn for_vdoenc_release(blk: u32) -> Self {
        let mut b = Self::zeroed();
        b.sign = ISF_DATA_SIGN;
        b.blk = blk;
        b.data_sign = ISF_DATA_VDOENC_SIGN;
        b
    }

    /// Minimal `videoproc` NV12 frame release descriptor (`"ISFD"`, `blk`, `"VFRM"`; `10` §5). `[V]`
    pub const fn for_videoproc_release(blk: u32) -> Self {
        let mut b = Self::zeroed();
        b.sign = ISF_DATA_SIGN;
        b.blk = blk;
        b.data_sign = crate::md::HD_VIDEO_FRAME_SIGN;
        b
    }

    /// Minimal audio-encoder release descriptor (`"ISFD"`, decoded `h_data`, `"AENC"` or `"ASTM"`;
    /// `11` §8.3). `[V]`
    pub const fn for_audioenc_release(blk: u32) -> Self {
        let mut b = Self::zeroed();
        b.sign = ISF_DATA_SIGN;
        if blk == 0 {
            b.blk = 0;
            b.data_sign = crate::audio::HD_AUDIO_BS_SIGN; // "ASTM"
        } else {
            b.blk = audioenc_blk_to_hdata(blk);
            b.data_sign = ISF_DATA_AUDENC_SIGN; // "AENC"
        }
        b
    }

    /// Audio-encoder unit codec ID at `+0x24` (`pad2[2]` -> `HD_AUDIO_BS +0x08`; `07` §3.3, `11` §8.3). `[V]`
    #[inline]
    pub const fn audio_unit_codec(&self) -> u32 {
        self.pad2[2]
    }

    #[inline]
    pub fn set_audio_unit_codec(&mut self, codec: u32) {
        self.pad2[2] = codec;
    }

    /// Audio-encoder 64-bit microsecond timestamp at `+0x30..+0x37` (`pad3[0..2]` -> `HD_AUDIO_BS +0x10`;
    /// `07` §3.3, `11` §8.3). `[V]`
    #[inline]
    pub const fn audio_timestamp(&self) -> u64 {
        (self.pad3[0] as u64) | ((self.pad3[1] as u64) << 32)
    }

    #[inline]
    pub fn set_audio_timestamp(&mut self, ts: u64) {
        self.pad3[0] = ts as u32;
        self.pad3[1] = (ts >> 32) as u32;
    }

    /// Audio-encoder bitstream size in bytes at `+0x3c` (`count_hi` -> `HD_AUDIO_BS +0x18`;
    /// `07` §3.3, `11` §8.3). `[V]`
    #[inline]
    pub const fn audio_size(&self) -> u32 {
        self.count_hi
    }

    #[inline]
    pub fn set_audio_size(&mut self, size: u32) {
        self.count_hi = size;
    }

    /// Audio-encoder bitstream physical address at `+0x7c` (`main_phy_addr` -> `HD_AUDIO_BS +0x20`;
    /// `07` §3.3, `11` §8.3). `[V]`
    #[inline]
    pub const fn audio_phy_addr(&self) -> u32 {
        self.main_phy_addr
    }

    #[inline]
    pub fn set_audio_phy_addr(&mut self, pa: u32) {
        self.main_phy_addr = pa;
    }

    #[inline]
    pub const fn count(&self) -> u64 {
        (self.count_lo as u64) | ((self.count_hi as u64) << 32)
    }

    #[inline]
    pub fn set_count(&mut self, count: u64) {
        self.count_lo = count as u32;
        self.count_hi = (count >> 32) as u32;
    }

    #[inline]
    pub const fn timestamp(&self) -> u64 {
        (self.timestamp_lo as u64) | ((self.timestamp_hi as u64) << 32)
    }

    #[inline]
    pub fn set_timestamp(&mut self, ts: u64) {
        self.timestamp_lo = ts as u32;
        self.timestamp_hi = (ts >> 32) as u32;
    }
}

impl Default for IsfDataBlob {
    fn default() -> Self {
        Self::zeroed()
    }
}

// ---------------------------------------------------------------------------
// Common & unit parameter wire structs (`11` §2.6, §3, §5) `[V]`
// ---------------------------------------------------------------------------

/// 8-byte `{ param_id, value }` entry for `ISF_PARAM_MULTI_BATCH` (`0x100f`; `11` §2.6). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfParamPair {
    pub param_id: u32,
    pub value: u32,
}

/// 16-byte `ISF_VDO_MAX` (`0x1010`; `11` §2.6). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfVdoMax {
    pub max_frame: u32,
    pub max_pxlfmt: u32,
    pub max_w: u32,
    pub max_h: u32,
}

/// 16-byte `ISF_VDO_INFO` (`0x1011`; `11` §2.6). Note: `dir` precedes `pxlfmt`, `w`, `h`. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfVdoInfo {
    pub dir: u32,
    pub pxlfmt: u32,
    pub w: u32,
    pub h: u32,
}

/// 24-byte `ISF_VDO_WIN` (`0x1012`; `11` §2.6). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfVdoWin {
    pub aspect_x: u32,
    pub aspect_y: u32,
    pub x: u32,
    pub y: u32,
    pub w: u32,
    pub h: u32,
}

/// 4-byte `ISF_VDO_FPS` (`0x1013`; `11` §2.6). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfVdoFps {
    pub frc: u32,
}

/// 16-byte `ISF_AUD_PARAM_MAX_FRAME` (`0x1020`; `11` §8.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfAudMaxFrame {
    pub frame_num: u32,
    pub bit_per_sample: u32,
    pub channel_count: u32,
    pub sample_per_second: u32,
}

/// 12-byte `ISF_AUD_PARAM_FRAME` (`0x1021`; `11` §8.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfAudFrame {
    pub bit_per_sample: u32,
    pub channel_count: u32,
    pub reserved: u32,
}

/// 4-byte `ISF_AUD_PARAM_FPS` / sample rate (`0x1023`; `11` §8.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IsfAudFps {
    pub sample_rate: u32,
}

/// 28-byte (`0x1c`, 7 × `u32`) `kflow_audioenc` `MAX_MEM` alloc/release struct (`0xf008`; `11` §8.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowAudioencMaxMem {
    pub codec_type: u32,
    pub rec_format: u32,
    pub channel_cnt: u32,
    pub sample_rate: u32,
    pub bit_width: u32,
    pub b_release: u32,
    pub max_mem_size: u32,
}

impl KflowAudioencMaxMem {
    /// Teardown descriptor sent on `hd_audioenc_close` before `set_state(CLOSE)` (`11` §8.2). `[V]`
    pub const fn release() -> Self {
        Self {
            codec_type: 0,
            rec_format: 0,
            channel_cnt: 0,
            sample_rate: 0,
            bit_width: 0,
            b_release: 1,
            max_mem_size: 0,
        }
    }
}

/// 144-byte (`0x90`) reordered `kflow_videocap` driver config (`0x8000_1015`; `11` §3.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KflowVideocapDrvConfig {
    pub driver_name: [u8; 32],
    pub sensor_pinmux: u32,
    pub serial_if_pinmux: u32,
    pub cmd_if_pinmux: u32,
    pub clk_lane_sel: u32,
    pub sen_2_serial_pin_map: [i32; 8],
    pub ccir_msblsb_switch: u32,
    pub ccir_vd_hd_pin: u32,
    pub vx1_tx241_cko_pin: u32,
    pub vx1_tx241_cfg_2lane_mode: u32,
    pub if_type_wire: u32,
    pub tge_en: u32,
    pub swap: u32,
    pub vcap_vd_src: u32,
    pub vcap_sync_set: u32,
    pub vx1_en: u32,
    pub if_sel: u32,
    pub ctl_sel: u32,
    pub tx_type: u32,
    pub option_en_mask: u32,
    pub option_sen_map_if: u32,
    pub option_if_time_out: u32,
}

impl KflowVideocapDrvConfig {
    /// Translates `HdVideocapDrvConfig` (`06` §1) to reordered 144-byte kernel wire layout (`11` §3.2). `[V]`
    pub const fn from_hdal(src: &HdVideocapDrvConfig) -> Self {
        Self {
            driver_name: src.driver_name,
            sensor_pinmux: src.sensor_pinmux,
            serial_if_pinmux: src.serial_if_pinmux,
            cmd_if_pinmux: src.cmd_if_pinmux,
            clk_lane_sel: src.clk_lane_sel,
            sen_2_serial_pin_map: src.sen_2_serial_pin_map,
            ccir_msblsb_switch: src.ccir_msblsb_switch,
            ccir_vd_hd_pin: src.ccir_vd_hd_pin,
            vx1_tx241_cko_pin: src.vx1_tx241_cko_pin,
            vx1_tx241_cfg_2lane_mode: src.vx1_tx241_cfg_2lane_mode,
            if_type_wire: videocap_if_type_hdal2unit(src.if_type),
            tge_en: src.tge_en,
            swap: src.swap,
            vcap_vd_src: src.vcap_vd_src,
            vcap_sync_set: src.vcap_sync_set,
            vx1_en: src.vx1_en,
            if_sel: src.if_sel,
            ctl_sel: src.ctl_sel,
            tx_type: src.tx_type,
            option_en_mask: src.option_en_mask,
            option_sen_map_if: src.option_sen_map_if,
            option_if_time_out: src.option_if_time_out,
        }
    }
}

/// 76-byte (`0x4c`) `kflow_videoenc` max memory alloc/release struct (`0xf004`; `11` §5.2). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencPathConfig {
    pub codec: u32,
    pub max_w: u32,
    pub max_h: u32,
    pub max_byterate: u32,
    pub enc_buf_ms: u32,
    pub rec_format: u32,
    pub svc_layer: u32,
    pub ltr: u32,
    pub rotate: u32,
    pub source_output: u32,
    pub is_release: u32,
    pub out_snapshot_size: u32,
    pub out_codec_size: u32,
    pub out_enc_buf_size: u32,
    pub colmv_en: u32,
    pub comm_recfrm_en: u32,
    pub fit_work_memory: u32,
    pub quality_base_mode_en: u32,
    pub comm_srcout_en: u32,
}

impl KflowVideoencPathConfig {
    pub const fn release() -> Self {
        Self {
            codec: 0,
            max_w: 0,
            max_h: 0,
            max_byterate: 0,
            enc_buf_ms: 0,
            rec_format: 0,
            svc_layer: 0,
            ltr: 0,
            rotate: 0,
            source_output: 0,
            is_release: 1,
            out_snapshot_size: 0,
            out_codec_size: 0,
            out_enc_buf_size: 0,
            colmv_en: 0,
            comm_recfrm_en: 0,
            fit_work_memory: 0,
            quality_base_mode_en: 0,
            comm_srcout_en: 0,
        }
    }
}

/// 8-byte LTR struct (`0xf015`; `11` §5.1). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencLtr {
    pub ltr_interval: u32,
    pub ltr_pre_ref: u32,
}

/// 80-byte (`0x50`) CBR rate-control wire struct (`0xf018`; `11` §5.3). `[V]`
///
/// Note: `min_i_qp` precedes `max_i_qp` and `min_p_qp` precedes `max_p_qp` (swapped vs `HdH26xEncRcCbr`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencRcCbr {
    pub enable: u32,
    pub static_time: u32,
    pub byte_rate: u32,
    pub frame_rate: u32,
    pub gop: u32,
    pub init_i_qp: u32,
    pub min_i_qp: u32,
    pub max_i_qp: u32,
    pub init_p_qp: u32,
    pub min_p_qp: u32,
    pub max_p_qp: u32,
    pub ip_weight: i32,
    pub key_p_period: u32,
    pub kp_weight: i32,
    pub p2_weight: i32,
    pub p3_weight: i32,
    pub lt_weight: i32,
    pub motion_aq_str: i32,
    pub max_frame_size: u32,
    pub reserved: u32,
}

/// 88-byte (`0x58`) VBR rate-control wire struct (`0xf01a`; `11` §5.4). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencRcVbr {
    pub enable: u32,
    pub static_time: u32,
    pub byte_rate: u32,
    pub frame_rate: u32,
    pub gop: u32,
    pub init_i_qp: u32,
    pub min_i_qp: u32,
    pub max_i_qp: u32,
    pub init_p_qp: u32,
    pub min_p_qp: u32,
    pub max_p_qp: u32,
    pub ip_weight: i32,
    pub change_pos: u32,
    pub key_p_period: u32,
    pub kp_weight: i32,
    pub p2_weight: i32,
    pub p3_weight: i32,
    pub lt_weight: i32,
    pub motion_aq_str: i32,
    pub max_frame_size: u32,
    pub reserved: [u32; 2],
}

/// 16-byte (`0x10`) FIXQP rate-control wire struct (`0xf01b`; `11` §5.6). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencRcFixQp {
    pub enable: u32,
    pub fix_i_qp: u32,
    pub fix_p_qp: u32,
    pub frame_rate: u32,
}

/// 24-byte (`0x18`) `TRIG_SNAPSHOT` wire struct (`0xf032`; `11` §5.9). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencTrigSnapshot {
    pub phy_addr: u32,
    pub size: u32,
    pub image_quality: u32,
    pub timeout_or_reserved: u32,
    pub ts_or_meta_lo: u32,
    pub ts_or_meta_hi: u32,
}

/// 8-byte `videoenc` poll-list request (`0xf047`; `11` §5.1). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KflowVideoencPollList {
    pub path_mask: u32,
    pub timeout_ms: i32,
}

// ---------------------------------------------------------------------------
// Compile-time size & field-offset assertions (`03`, `04`, `11` `[V]`)
// ---------------------------------------------------------------------------

const _: () = {
    // Wire path conversions (`11` §1.3)
    assert!(matches!(
        hdal_path_to_wire_ctrl(0x2000_ffff),
        Some(0x0081_ffff)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x2000_0001),
        Some(0x0081_0000)
    ));
    assert!(matches!(
        hdal_path_to_wire_ctrl(0x2400_ffff),
        Some(0x008b_ffff)
    ));
    assert!(matches!(
        hdal_path_to_wire_in(0x2400_0100),
        Some(0x008b_0080)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x2400_0001),
        Some(0x008b_0000)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x2400_0005),
        Some(0x008b_0004)
    ));
    assert!(matches!(
        hdal_path_to_wire_ctrl(0x2200_ffff),
        Some(0x010b_ffff)
    ));
    assert!(matches!(
        hdal_path_to_wire_in(0x2200_0100),
        Some(0x010b_0080)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x2200_0001),
        Some(0x010b_0000)
    ));
    assert!(matches!(
        hdal_path_to_wire_in(0x2200_0200),
        Some(0x010b_0081)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x2200_0002),
        Some(0x010b_0001)
    ));
    assert!(matches!(
        hdal_path_to_wire_ctrl(0x1000_ffff),
        Some(0x012b_ffff)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x1000_0001),
        Some(0x012b_0000)
    ));
    assert!(matches!(
        hdal_path_to_wire_in(0x1200_0100),
        Some(0x012f_0080)
    ));
    assert!(matches!(
        hdal_path_to_wire_out(0x1200_0001),
        Some(0x012f_0000)
    ));

    // Enum conversions (`11` §3.2, §4.2, §6)
    assert!(videocap_if_type_hdal2unit(5) == 2);
    assert!(videocap_if_type_hdal2unit(6) == 1);
    assert!(videocap_if_type_hdal2unit(7) == 3);
    assert!(videoproc_func_hdal2unit(HD_VIDEOPROC_CTRL_FUNC_3DNR) == 0x0008);
    assert!(videoproc_func_hdal2unit(HD_VIDEOPROC_CTRL_FUNC_WDR) == 0x0001);
    assert!(videoproc_func_hdal2unit(HD_VIDEOPROC_CTRL_FUNC_SHDR) == 0x0002);
    assert!(videoenc_codec_hdal2unit(HD_CODEC_TYPE_JPEG) == 1);
    assert!(videoenc_codec_hdal2unit(HD_CODEC_TYPE_H264) == 2);
    assert!(videoenc_codec_hdal2unit(HD_CODEC_TYPE_H265) == 3);
    assert!(videoenc_codec_unit2hdal(2) == HD_CODEC_TYPE_H264);
    assert!(videoenc_codec_unit2hdal(3) == HD_CODEC_TYPE_H265);
    assert!(videoenc_frametype_unit2hdal(3) == HD_FRAME_TYPE_IDR);
    assert!(videoenc_frametype_unit2hdal(2) == HD_FRAME_TYPE_P);
    assert!(videoenc_profile_hdal2unit(HD_H264E_BASELINE_PROFILE) == 0);
    assert!(videoenc_profile_hdal2unit(HD_H264E_MAIN_PROFILE) == 1);
    assert!(videoenc_profile_hdal2unit(HD_H265E_MAIN_PROFILE) == 1);
    assert!(videoenc_profile_hdal2unit(HD_H264E_HIGH_PROFILE) == 2);
    assert!(videoenc_entropy_hdal2unit(HD_H264E_CAVLC_CODING) == 0);
    assert!(videoenc_entropy_hdal2unit(HD_H264E_CABAC_CODING) == 1);
    assert!(videoenc_entropy_hdal2unit(HD_H265E_CABAC_CODING) == 1);

    // `/dev/nvtmpp` structs (`04` §4)
    assert!(size_of::<NvtmppWirePool>() == 20);
    assert!(offset_of!(NvtmppWirePool, pool_type) == 0x00);
    assert!(offset_of!(NvtmppWirePool, ddr_id) == 0x04);
    assert!(offset_of!(NvtmppWirePool, blk_size) == 0x08);
    assert!(offset_of!(NvtmppWirePool, blk_cnt) == 0x0c);
    assert!(size_of::<NvtmppWireInitConfig>() == 0x288);
    assert!(offset_of!(NvtmppWireInitConfig, max_pools_hdr) == 0x000);
    assert!(offset_of!(NvtmppWireInitConfig, pools) == 0x004);
    assert!(offset_of!(NvtmppWireInitConfig, status) == 0x284);
    assert!(size_of::<NvtmppCacheSyncIoctl32>() == 16);
    assert!(size_of::<NvtmppGetBlockIoctl>() == 16);
    assert!(offset_of!(NvtmppGetBlockIoctl, pool) == 0x00);
    assert!(offset_of!(NvtmppGetBlockIoctl, blk_size) == 0x04);
    assert!(offset_of!(NvtmppGetBlockIoctl, ddr_id) == 0x08);
    assert!(offset_of!(NvtmppGetBlockIoctl, out_blk) == 0x0c);
    assert!(size_of::<NvtmppRelBlockIoctl>() == 8);
    assert!(offset_of!(NvtmppRelBlockIoctl, blk) == 0x00);
    assert!(offset_of!(NvtmppRelBlockIoctl, out_status) == 0x04);
    assert!(size_of::<NvtmppBlk2PaIoctl>() == 8);
    assert!(offset_of!(NvtmppBlk2PaIoctl, blk) == 0x00);
    assert!(offset_of!(NvtmppBlk2PaIoctl, out_pa) == 0x04);
    assert!(size_of::<NvtmppCreatePoolIoctl32>() == 0x28);
    assert!(offset_of!(NvtmppCreatePoolIoctl32, pool_name) == 0x00);
    assert!(offset_of!(NvtmppCreatePoolIoctl32, blk_size) == 0x18);
    assert!(offset_of!(NvtmppCreatePoolIoctl32, blk_cnt) == 0x1c);
    assert!(offset_of!(NvtmppCreatePoolIoctl32, ddr_id) == 0x20);
    assert!(offset_of!(NvtmppCreatePoolIoctl32, out_pool) == 0x24);
    assert!(size_of::<NvtmppDestroyPoolIoctl32>() == 8);
    assert!(offset_of!(NvtmppDestroyPoolIoctl32, pool) == 0x00);
    assert!(offset_of!(NvtmppDestroyPoolIoctl32, out_status) == 0x04);
    assert!(size_of::<NvtmppPaToPoolIoctl32>() == 12);
    assert!(offset_of!(NvtmppPaToPoolIoctl32, phy_addr) == 0x00);
    assert!(offset_of!(NvtmppPaToPoolIoctl32, out_pool) == 0x04);
    assert!(offset_of!(NvtmppPaToPoolIoctl32, out_size) == 0x08);

    // `/dev/isf_flowN` structs (`03` §3, `11` §2)
    assert!(size_of::<IsfFlowInitIoctl>() == 20);
    assert!(size_of::<IsfFlowCmdIoctl>() == 20);
    assert!(offset_of!(IsfFlowCmdIoctl, cmd) == 0x04);
    assert!(offset_of!(IsfFlowCmdIoctl, path_id) == 0x08);
    assert!(size_of::<IsfFlowBindStateIoctl>() == 12);
    assert!(size_of::<IsfFlowParamIoctl32>() == 20);
    assert!(offset_of!(IsfFlowParamIoctl32, value) == 0x0c);
    assert!(offset_of!(IsfFlowParamIoctl32, size) == 0x10);
    assert!(size_of::<IsfFlowDataIoctl32>() == 24);
    assert!(offset_of!(IsfFlowDataIoctl32, data_ptr) == 0x08);
    assert!(offset_of!(IsfFlowDataIoctl32, flags) == 0x0c);
    assert!(size_of::<IsfFlowMaxPathIoctl>() == 120);

    // 176-byte `ISF_DATA` bitstream blob (`03` §3.3)
    assert!(size_of::<IsfDataBlob>() == 0xb0);
    assert!(offset_of!(IsfDataBlob, sign) == 0x00);
    assert!(offset_of!(IsfDataBlob, blk) == 0x08);
    assert!(offset_of!(IsfDataBlob, data_sign) == 0x18);
    assert!(offset_of!(IsfDataBlob, unit_codec) == 0x2c);
    assert!(offset_of!(IsfDataBlob, count_lo) == 0x38);
    assert!(offset_of!(IsfDataBlob, main_size) == 0x44);
    assert!(offset_of!(IsfDataBlob, sps_size) == 0x54);
    assert!(offset_of!(IsfDataBlob, pps_size) == 0x5c);
    assert!(offset_of!(IsfDataBlob, vps_size) == 0x64);
    assert!(offset_of!(IsfDataBlob, unit_frame_type) == 0x68);
    assert!(offset_of!(IsfDataBlob, svc_layer) == 0x74);
    assert!(offset_of!(IsfDataBlob, is_keyframe) == 0x78);
    assert!(offset_of!(IsfDataBlob, main_phy_addr) == 0x7c);
    assert!(offset_of!(IsfDataBlob, sps_phy_addr) == 0x80);
    assert!(offset_of!(IsfDataBlob, pps_phy_addr) == 0x84);
    assert!(offset_of!(IsfDataBlob, vps_phy_addr) == 0x88);
    assert!(offset_of!(IsfDataBlob, meta_a) == 0x8c);
    assert!(offset_of!(IsfDataBlob, meta_b) == 0x90);
    assert!(offset_of!(IsfDataBlob, timestamp_lo) == 0x94);
    assert!(offset_of!(IsfDataBlob, qp_or_meta) == 0x9c);
    assert!(offset_of!(IsfDataBlob, ddr_id) == 0xa0);
    assert!(offset_of!(IsfDataBlob, slice_sign) == 0xa4);
    assert!(offset_of!(IsfDataBlob, slice_size) == 0xa8);
    assert!(offset_of!(IsfDataBlob, meta_c) == 0xac);

    // Audio wire structs & handle encoding (`11` §8)
    assert!(size_of::<IsfAudMaxFrame>() == 16);
    assert!(offset_of!(IsfAudMaxFrame, frame_num) == 0x00);
    assert!(offset_of!(IsfAudMaxFrame, bit_per_sample) == 0x04);
    assert!(offset_of!(IsfAudMaxFrame, channel_count) == 0x08);
    assert!(offset_of!(IsfAudMaxFrame, sample_per_second) == 0x0c);
    assert!(size_of::<IsfAudFrame>() == 12);
    assert!(size_of::<IsfAudFps>() == 4);
    assert!(size_of::<KflowAudioencMaxMem>() == 0x1c);
    assert!(offset_of!(KflowAudioencMaxMem, codec_type) == 0x00);
    assert!(offset_of!(KflowAudioencMaxMem, rec_format) == 0x04);
    assert!(offset_of!(KflowAudioencMaxMem, channel_cnt) == 0x08);
    assert!(offset_of!(KflowAudioencMaxMem, sample_rate) == 0x0c);
    assert!(offset_of!(KflowAudioencMaxMem, bit_width) == 0x10);
    assert!(offset_of!(KflowAudioencMaxMem, b_release) == 0x14);
    assert!(offset_of!(KflowAudioencMaxMem, max_mem_size) == 0x18);
    assert!(audioenc_hdata_to_blk(0x0001_0007) == 0x1201_0007);
    assert!(audioenc_blk_to_hdata(0x1201_0007) == 0x0001_0007);
    // Audio offsets inside 176-byte `IsfDataBlob` (`07` §3.3, `11` §8.3):
    // +0x24 codec, +0x30..+0x37 timestamp (u64), +0x3c size, +0x7c phy_addr
    assert!(offset_of!(IsfDataBlob, pad2) + 8 == 0x24);
    assert!(offset_of!(IsfDataBlob, pad3) == 0x30);
    assert!(offset_of!(IsfDataBlob, pad3) + 4 == 0x34);
    assert!(offset_of!(IsfDataBlob, count_hi) == 0x3c);
    assert!(offset_of!(IsfDataBlob, main_phy_addr) == 0x7c);

    // Common & unit parameter wire structs (`11` §2.6, §3.2, §5)
    assert!(size_of::<IsfParamPair>() == 8);
    assert!(size_of::<IsfVdoMax>() == 16);
    assert!(size_of::<IsfVdoInfo>() == 16);
    assert!(size_of::<IsfVdoWin>() == 24);
    assert!(size_of::<IsfVdoFps>() == 4);

    assert!(size_of::<KflowVideocapDrvConfig>() == 0x90);
    assert!(offset_of!(KflowVideocapDrvConfig, sensor_pinmux) == 0x20);
    assert!(offset_of!(KflowVideocapDrvConfig, sen_2_serial_pin_map) == 0x30);
    assert!(offset_of!(KflowVideocapDrvConfig, if_type_wire) == 0x60);
    assert!(offset_of!(KflowVideocapDrvConfig, option_if_time_out) == 0x8c);

    assert!(size_of::<KflowVideoencPathConfig>() == 0x4c);
    assert!(offset_of!(KflowVideoencPathConfig, max_byterate) == 0x0c);
    assert!(offset_of!(KflowVideoencPathConfig, source_output) == 0x24);
    assert!(offset_of!(KflowVideoencPathConfig, is_release) == 0x28);
    assert!(offset_of!(KflowVideoencPathConfig, colmv_en) == 0x38);

    assert!(size_of::<KflowVideoencLtr>() == 8);
    assert!(size_of::<KflowVideoencRcCbr>() == 0x50);
    assert!(offset_of!(KflowVideoencRcCbr, min_i_qp) == 0x18);
    assert!(offset_of!(KflowVideoencRcCbr, max_i_qp) == 0x1c);
    assert!(offset_of!(KflowVideoencRcCbr, min_p_qp) == 0x24);
    assert!(offset_of!(KflowVideoencRcCbr, max_p_qp) == 0x28);
    assert!(size_of::<KflowVideoencRcVbr>() == 0x58);
    assert!(offset_of!(KflowVideoencRcVbr, change_pos) == 0x30);
    assert!(size_of::<KflowVideoencRcFixQp>() == 0x10);
    assert!(size_of::<KflowVideoencTrigSnapshot>() == 0x18);
    assert!(offset_of!(KflowVideoencTrigSnapshot, timeout_or_reserved) == 0x0c);
    assert!(size_of::<KflowVideoencPollList>() == 8);

    // `/proc/nvt_videosprite` 84-byte wire record (`06` §4.4 `[V]`)
    assert!(size_of::<VdsUserIoctl>() == 0x54);
    assert!(offset_of!(VdsUserIoctl, magic) == 0x00);
    assert!(offset_of!(VdsUserIoctl, cmd) == 0x04);
    assert!(offset_of!(VdsUserIoctl, phase) == 0x08);
    assert!(offset_of!(VdsUserIoctl, rgn) == 0x0c);
    assert!(offset_of!(VdsUserIoctl, vid) == 0x10);
    assert!(offset_of!(VdsUserIoctl, payload) == 0x14);

    // AArch64 LP64 wire structs (`NS02302` / `IPC_NT18` `[V-NT18-REF]`)
    assert!(size_of::<NvtmppWirePool64>() == 24);
    assert!(offset_of!(NvtmppWirePool64, pool_type) == 0x00);
    assert!(offset_of!(NvtmppWirePool64, ddr_id) == 0x04);
    assert!(offset_of!(NvtmppWirePool64, blk_size) == 0x08);
    assert!(offset_of!(NvtmppWirePool64, blk_cnt) == 0x10);
    assert!(size_of::<NvtmppWireInitConfig64>() == 0xc10);
    assert!(offset_of!(NvtmppWireInitConfig64, max_pools_hdr) == 0x000);
    assert!(offset_of!(NvtmppWireInitConfig64, pools) == 0x008);
    assert!(offset_of!(NvtmppWireInitConfig64, status) == 0xc08);
    assert!(size_of::<NvtmppCreatePoolIoctl64>() == 0x30);
    assert!(offset_of!(NvtmppCreatePoolIoctl64, out_pool) == 0x28);
    assert!(size_of::<NvtmppGetBlockIoctl64>() == 0x18);
    assert!(offset_of!(NvtmppGetBlockIoctl64, pool) == 0x00);
    assert!(offset_of!(NvtmppGetBlockIoctl64, blk_size) == 0x08);
    assert!(offset_of!(NvtmppGetBlockIoctl64, ddr_id) == 0x0c);
    assert!(offset_of!(NvtmppGetBlockIoctl64, out_blk) == 0x10);
    assert!(size_of::<NvtmppRelBlockIoctl64>() == 0x10);
    assert!(offset_of!(NvtmppRelBlockIoctl64, blk) == 0x00);
    assert!(offset_of!(NvtmppRelBlockIoctl64, out_status) == 0x08);
    assert!(size_of::<NvtmppBlk2PaIoctl64>() == 0x10);
    assert!(offset_of!(NvtmppBlk2PaIoctl64, blk) == 0x00);
    assert!(offset_of!(NvtmppBlk2PaIoctl64, out_pa) == 0x08);
    assert!(size_of::<NvtmppCacheSyncIoctl64>() == 0x18);
    assert!(offset_of!(NvtmppCacheSyncIoctl64, virt_addr) == 0x00);
    assert!(offset_of!(NvtmppCacheSyncIoctl64, len) == 0x08);
    assert!(offset_of!(NvtmppCacheSyncIoctl64, dma_dir) == 0x10);
    assert!(size_of::<NvtmppCommPoolRangeIoctl64>() == 0x18);
    assert!(size_of::<IsfFlowParamIoctl64>() == 0x20);
    assert!(offset_of!(IsfFlowParamIoctl64, status) == 0x00);
    assert!(offset_of!(IsfFlowParamIoctl64, path_id) == 0x04);
    assert!(offset_of!(IsfFlowParamIoctl64, param_id) == 0x08);
    assert!(offset_of!(IsfFlowParamIoctl64, value) == 0x10);
    assert!(offset_of!(IsfFlowParamIoctl64, size) == 0x18);
    assert!(size_of::<IsfFlowDataIoctl64>() == 0x20);
    assert!(offset_of!(IsfFlowDataIoctl64, status) == 0x00);
    assert!(offset_of!(IsfFlowDataIoctl64, path_id) == 0x04);
    assert!(offset_of!(IsfFlowDataIoctl64, data_ptr) == 0x08);
    assert!(offset_of!(IsfFlowDataIoctl64, wait_ms) == 0x10);
    assert!(size_of::<IsfDataBlob64>() == 0x128);
};
