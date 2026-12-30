//! Verified `/dev/kdrv_md0` MDBC hardware motion-detection ioctl constants & `#[repr(C)]` types,
//! plus `HD_VIDEOPROC_PARAM_OUT_EX` and `HD_VIDEO_FRAME` (`10-motion-detect-md.md` `[V]`).
//!
//! Note: `/dev/nvt_isp` 3DNR MD statistics (`ISPT_ITEM_MD_STA`, `0xc004_6332`) live in `nvt-board`.

use core::mem::{offset_of, size_of};

use crate::types::{HdCommonMemVbBlk, HdDim, HdPathId};

/// `/dev/kdrv_md0` raw ioctl command constants (`_IOC_SIZE` is hardcoded to 4; pass the
/// actual struct size documented in `10-motion-detect-md.md` §2). `[V]`
pub const KDRV_MD_IOC_OPEN: libc::c_ulong = 0xc004_4d07;
pub const KDRV_MD_IOC_CLOSE: libc::c_ulong = 0xc004_4d08;
pub const KDRV_MD_IOC_SET_OPENCFG: libc::c_ulong = 0xc004_4d09;
pub const KDRV_MD_IOC_SET_PARAM: libc::c_ulong = 0xc004_4d0a;
pub const KDRV_MD_IOC_GET_PARAM: libc::c_ulong = 0xc004_4d0b;
pub const KDRV_MD_IOC_TRIGGER: libc::c_ulong = 0xc004_4d0c;
pub const KDRV_MD_IOC_GET_REG_DATA: libc::c_ulong = 0xc004_4d0d;
pub const KDRV_MD_IOC_SET_DMA_ABORT: libc::c_ulong = 0xc004_4d0e;
pub const KDRV_MD_IOC_GET_DMA_ABORT: libc::c_ulong = 0xc004_4d0f;

/// `/dev/nvtmpp` ioctl translating `nvtmpp` PA -> kernel VA required by `KdrvMdParam` (`10` §3.1). `[V]`
pub const NVTMPP_IOC_PA2VA: libc::c_ulong = 0xc008_500b;

pub const HD_VIDEO_FRAME_SIGN: u32 = 0x4d52_4656; // "VFRM" little-endian

/// Payload for `/dev/nvtmpp` `0xc008_500b` (`pa -> kernel va`) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NvtmppPa2Va {
    pub pa: u32,
    pub va: u32,
}

/// Payload for `KDRV_MD_IOC_TRIGGER` (`0xc004_4d0c`) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KdrvMdTrig {
    pub ll_mode: u32,
    pub reserved: u32,
}

/// Payload for `KDRV_MD_IOC_GET_REG_DATA` (`0xc004_4d0d`) — 12 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KdrvMdRegData {
    pub lum_diff: u32,
    pub frm_id: u32,
    pub rnd: u32,
}

/// Single MDBC hardware ROI override block (`10` §3.6) — 52 B (`0x34`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KdrvMdRoi {
    pub roi_x: u32,
    pub roi_y: u32,
    pub roi_w: u32,
    pub roi_h: u32,
    pub roi_uv_thres: u32,
    pub roi_lbsp_th: u32,
    pub roi_d_colour: u32,
    pub roi_r_colour: u32,
    pub roi_d_lbsp: u32,
    pub roi_r_lbsp: u32,
    pub roi_t_en: u32,
    pub roi_min_t: u32,
    pub roi_max_t: u32,
}

/// `KdrvMdParam` payload for `0xc004_4d0a` / `0xc004_4d0b` (`10` §3) — 688 B (`0x2b0`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KdrvMdParam {
    pub mode: u32,
    pub update_en: u32,
    pub s1_en: u32,
    pub roi_en: [u32; 8],
    pub sub_en: u32,
    pub uv_en: u32,
    pub out_fmt_sel: u32,
    pub int_en: u32,
    pub in_y_va: u32,
    pub in_uv_va: u32,
    pub in_uv_pre_va: u32,
    pub in_bg_yuv_va: u32,
    pub in_var1_va: u32,
    pub in_var2_va: u32,
    pub y_lineofs: u32,
    pub uv_lineofs: u32,
    pub out_s1_va: u32,
    pub out_bg_yuv_va: u32,
    pub out_var1_va: u32,
    pub out_var2_va: u32,
    pub ll_addr_va: u32,
    pub width: u32,
    pub height: u32,
    pub lbsp_th: u32,
    pub d_colour: u32,
    pub r_colour: u32,
    pub d_lbsp: u32,
    pub r_lbsp: u32,
    pub model_num: u32,
    pub t_alpha: u32,
    pub dw_shift: u32,
    pub dlast_alpha: u32,
    pub min_match: u32,
    pub dlt_alpha: u32,
    pub dst_alpha: u32,
    pub uv_thres: u32,
    pub s_alpha: u32,
    pub dbg_lum_diff: u32,
    pub dbg_lum_diff_en: u32,
    pub mor_th: [u32; 4],
    pub mor_op_mask: u32,
    pub mor_sel: [u32; 4],
    pub min_t: u32,
    pub max_t: u32,
    pub max_fg_frm: u32,
    pub deghost_dth: u32,
    pub deghost_sth: u32,
    pub stable_frm: u32,
    pub update_dyn: u32,
    pub va_distth: u32,
    pub t_distth: u32,
    pub dbg_frm_id: u32,
    pub dbg_frm_id_en: u32,
    pub dbg_rnd: u32,
    pub dbg_rnd_en: u32,
    pub roi: [KdrvMdRoi; 8],
}

/// `HD_VIDEOPROC_PARAM_OUT_EX` (param id 13) — 28 B (`0x1c`, `10` §5). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoprocOutEx {
    pub src_path: HdPathId,
    pub dim: HdDim,
    pub pxlfmt: u32,
    pub dir: u32,
    pub frc: u32,
    pub depth: u32,
}

/// `HD_VIDEO_FRAME` (returned by `hd_videoproc_pull_out_buf`, `10` §5) — 144 B (`0x90`). `[V]`
///
/// Both `u64` fields (`count` at `0x18`, `timestamp` at `0x20`) are naturally 8-byte aligned
/// on ARMv7 AAPCS and x86_64 SysV ABI.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdVideoFrame {
    pub sign: u32,
    pub p_next: u32,
    pub ddr_id: u32,
    pub pxlfmt: u32,
    pub dim: HdDim,
    pub count: u64,
    pub timestamp: u64,
    pub pw: [u32; 4],
    pub ph: [u32; 4],
    pub loff: [u32; 4],
    pub phy_addr: [u32; 4],
    pub reserved: [u32; 8],
    pub blk: HdCommonMemVbBlk,
    pub pad: u32,
}

const _: () = {
    assert!(size_of::<NvtmppPa2Va>() == 8);
    assert!(size_of::<KdrvMdTrig>() == 8);
    assert!(size_of::<KdrvMdRegData>() == 12);
    assert!(size_of::<KdrvMdRoi>() == 0x34);
    assert!(size_of::<KdrvMdParam>() == 0x2b0);
    assert!(offset_of!(KdrvMdParam, in_y_va) == 0x03c);
    assert!(offset_of!(KdrvMdParam, out_s1_va) == 0x05c);
    assert!(offset_of!(KdrvMdParam, width) == 0x070);
    assert!(offset_of!(KdrvMdParam, lbsp_th) == 0x078);
    assert!(offset_of!(KdrvMdParam, mor_th) == 0x0b8);
    assert!(offset_of!(KdrvMdParam, min_t) == 0x0dc);
    assert!(offset_of!(KdrvMdParam, dbg_rnd_en) == 0x10c);
    assert!(offset_of!(KdrvMdParam, roi) == 0x110);

    assert!(size_of::<HdVideoprocOutEx>() == 0x1c);
    assert!(offset_of!(HdVideoprocOutEx, src_path) == 0x00);
    assert!(offset_of!(HdVideoprocOutEx, dim) == 0x04);
    assert!(offset_of!(HdVideoprocOutEx, pxlfmt) == 0x0c);
    assert!(offset_of!(HdVideoprocOutEx, depth) == 0x18);

    assert!(size_of::<HdVideoFrame>() == 0x90);
    assert!(offset_of!(HdVideoFrame, sign) == 0x00);
    assert!(offset_of!(HdVideoFrame, p_next) == 0x04);
    assert!(offset_of!(HdVideoFrame, ddr_id) == 0x08);
    assert!(offset_of!(HdVideoFrame, pxlfmt) == 0x0c);
    assert!(offset_of!(HdVideoFrame, dim) == 0x10);
    assert!(offset_of!(HdVideoFrame, count) == 0x18);
    assert!(offset_of!(HdVideoFrame, timestamp) == 0x20);
    assert!(offset_of!(HdVideoFrame, pw) == 0x28);
    assert!(offset_of!(HdVideoFrame, ph) == 0x38);
    assert!(offset_of!(HdVideoFrame, loff) == 0x48);
    assert!(offset_of!(HdVideoFrame, phy_addr) == 0x58);
    assert!(offset_of!(HdVideoFrame, reserved) == 0x68);
    assert!(offset_of!(HdVideoFrame, blk) == 0x88);
    assert!(offset_of!(HdVideoFrame, pad) == 0x8c);
};
