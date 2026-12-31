//! Pure-Rust direct kernel-wire `HdalBackend` driving `/dev/isf_flow0` and `/dev/nvtmpp`
//! without `libhdal.so`.
//!
//! Derived strictly from cleanroom `IPC_56064M8MP` kernel-wire specifications
//! (`abi-spec/03-isf-flow-ioctl.md`, `04-nvtmpp-ioctl.md`, `05`, `06`, `07`, `11`).
//!
//! Transport is abstracted via [`KernelIoctlTransport`]:
//! - [`LinuxKernelTransport`] opens `/dev/isf_flow0` + `/dev/nvtmpp` and issues raw `libc::ioctl`
//!   / `libc::mmap` calls on 32-bit ILP32 targets (future 64-bit AArch64 `LP64` support plugs
//!   into the transport layer without changing `DirectIoctlBackend`).
//! - [`MockKernelTransport`] emulates the kernel flow/nvtmpp dispatchers in memory and records
//!   every raw wire ioctl for deterministic host unit tests.

use core::ffi::c_void;
use core::ptr;
use core::slice;
use std::collections::HashMap;
use std::sync::Mutex;
#[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
use std::sync::atomic::{AtomicI32, Ordering};

use nvt_hdal_sys::{
    AUDCAP_PARAM_AEC_MAX, AUDCAP_PARAM_BUFINFO_BUF_SIZE, AUDCAP_PARAM_BUFINFO_PHY_ADDR,
    AUDCAP_PARAM_DUAL_MONO, AUDCAP_PARAM_FRAME_NUM_MAX, AUDCAP_PARAM_FRAME_SAMPLE,
    AUDCAP_PARAM_FRAME_SAMPLE_MAX, AUDCAP_PARAM_MONO_SEL, AUDCAP_PARAM_OUT_AEC,
    AUDCAP_PARAM_OUT_ANR, AUDCAP_PARAM_VOLUME, AUDENC_PARAM_AAC_ADTS,
    AUDENC_PARAM_BUFINFO_BUF_SIZE, AUDENC_PARAM_BUFINFO_PHY_ADDR, AUDENC_PARAM_CHANNELS,
    AUDENC_PARAM_CODEC, AUDENC_PARAM_ENC_BUF_MS, AUDENC_PARAM_MAX_MEM,
    AUDENC_PARAM_PULL_QUEUE_MODE, AUDENC_PARAM_REC_FORMAT, AUDENC_PARAM_SAMPLE_BIT,
    AUDENC_PARAM_SAMPLE_RATE, H264_NALU_IDR, H264_NALU_PPS, H264_NALU_SLICE, H264_NALU_SPS,
    H265_NALU_IDR_W_RADL, H265_NALU_PPS, H265_NALU_SPS, H265_NALU_TRAIL_R, H265_NALU_VPS,
    HD_AUDIO_BS_SIGN, HD_AUDIO_CODEC_AAC, HD_AUDIO_CODEC_ALAW, HD_AUDIO_CODEC_PCM,
    HD_AUDIO_CODEC_ULAW, HD_AUDIOCAP_PARAM_BUFINFO, HD_AUDIOCAP_PARAM_DEV_CONFIG,
    HD_AUDIOCAP_PARAM_DRV_CONFIG, HD_AUDIOCAP_PARAM_IN, HD_AUDIOCAP_PARAM_OUT,
    HD_AUDIOCAP_PARAM_OUT_AEC, HD_AUDIOCAP_PARAM_OUT_ANR, HD_AUDIOCAP_PARAM_VOLUME,
    HD_AUDIOENC_PARAM_BUFINFO, HD_AUDIOENC_PARAM_IN, HD_AUDIOENC_PARAM_OUT,
    HD_AUDIOENC_PARAM_PATH_CONFIG, HD_AUDIOENC_PARAM_PATH_CONFIG2, HD_CODEC_TYPE_H264,
    HD_CODEC_TYPE_H265, HD_CODEC_TYPE_JPEG, HD_COMMON_MEM_COMMON_POOL, HD_COMMON_MEM_MAX_POOL_NUM,
    HD_COMMON_MEM_MEM_TYPE_CACHE, HD_COMMON_MEM_VB_INVALID_BLK, HD_COMMON_MEM_WIRE_MAX_POOLS,
    HD_ERR_EINVAL, HD_ERR_FAIL, HD_ERR_NOT_ALLOW, HD_ERR_NOT_OPEN, HD_ERR_NOT_START,
    HD_ERR_TIMEDOUT, HD_OK, HD_RC_MODE_CBR, HD_RC_MODE_FIXQP, HD_RC_MODE_VBR,
    HD_VIDEOCAP_PARAM_CTRL, HD_VIDEOCAP_PARAM_DRV_CONFIG, HD_VIDEOCAP_PARAM_FUNC_CONFIG,
    HD_VIDEOCAP_PARAM_IN, HD_VIDEOCAP_PARAM_IN_CROP, HD_VIDEOCAP_PARAM_OUT,
    HD_VIDEOCAP_PARAM_SYSCAPS, HD_VIDEOCAP_PARAM_SYSINFO, HD_VIDEOENC_BS_SIGN,
    HD_VIDEOENC_PARAM_BUFINFO, HD_VIDEOENC_PARAM_FUNC_CONFIG, HD_VIDEOENC_PARAM_IN,
    HD_VIDEOENC_PARAM_IN_FRC, HD_VIDEOENC_PARAM_OUT_ENC_PARAM, HD_VIDEOENC_PARAM_OUT_ENC_PARAM2,
    HD_VIDEOENC_PARAM_OUT_RATE_CONTROL, HD_VIDEOENC_PARAM_OUT_RATE_CONTROL2,
    HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME, HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT,
    HD_VIDEOENC_PARAM_PATH_CONFIG, HD_VIDEOPROC_MAX_HW_MASKS, HD_VIDEOPROC_PARAM_CTRL,
    HD_VIDEOPROC_PARAM_DEV_CONFIG, HD_VIDEOPROC_PARAM_FUNC_CONFIG, HD_VIDEOPROC_PARAM_IN,
    HD_VIDEOPROC_PARAM_IN_FRC, HD_VIDEOPROC_PARAM_IN_MASK_ATTR, HD_VIDEOPROC_PARAM_OUT,
    HD_VIDEOPROC_PARAM_OUT_EX, HD_VIDEOPROC_PARAM_OUT_FRC, HdAudioBs, HdAudioFrame,
    HdAudiocapBufInfo, HdAudiocapDevConfig, HdAudiocapDrvConfig, HdAudiocapIn, HdAudiocapOut,
    HdAudiocapOutAec, HdAudiocapOutAnr, HdAudiocapVolume, HdAudioencBufInfo, HdAudioencIn,
    HdAudioencOut, HdAudioencPathConfig, HdAudioencPathConfig2, HdCommonMemInitConfig,
    HdCommonMemVbBlk, HdDim, HdH26xEncRcCbr, HdH26xEncRcFixQp, HdH26xEncRcVbr,
    HdH26xEncRequestIframe, HdH26xEncTrigSnapshot, HdOsgMaskAttr, HdPathId, HdResult, HdVideoFrc,
    HdVideocapCrop, HdVideocapCtrl, HdVideocapDrvConfig, HdVideocapFuncConfig, HdVideocapIn,
    HdVideocapOut, HdVideoencBs, HdVideoencBufInfo, HdVideoencFuncConfig, HdVideoencIn,
    HdVideoencOutH26x, HdVideoencOutJpeg, HdVideoencPack, HdVideoencPathConfig, HdVideoprocCtrl,
    HdVideoprocDevConfig, HdVideoprocFuncConfigCtrl, HdVideoprocFuncConfigPath, HdVideoprocIn,
    HdVideoprocOut, ISF_CMD_UNIT_INIT, ISF_CMD_UNIT_UNINIT, ISF_DATA_AUDENC_SIGN, ISF_DATA_SIGN,
    ISF_DATA_VDOENC_SIGN, ISF_FLOW_IOC_CMD, ISF_FLOW_IOC_EXIT, ISF_FLOW_IOC_GET_MAXPATH,
    ISF_FLOW_IOC_GET_PARAM, ISF_FLOW_IOC_INIT, ISF_FLOW_IOC_PULL_DATA, ISF_FLOW_IOC_RELEASE_DATA,
    ISF_FLOW_IOC_SET_BIND, ISF_FLOW_IOC_SET_PARAM, ISF_FLOW_IOC_SET_STATE, ISF_PARAM_AUD_FPS,
    ISF_PARAM_AUD_FRAME, ISF_PARAM_AUD_MAX_FRAME, ISF_PARAM_DDR_ID, ISF_PARAM_MULTI_BATCH,
    ISF_PARAM_VDO_FPS, ISF_PARAM_VDO_INFO, ISF_PARAM_VDO_MAX, ISF_PARAM_VDO_SRC, ISF_PARAM_VDO_WIN,
    ISF_PORT_CTRL, ISF_PORT_IN_BASE, ISF_PORT_UNBIND, ISF_STATE_CMD_CLOSE, ISF_STATE_CMD_OPEN,
    ISF_STATE_CMD_START, ISF_STATE_CMD_STOP, ISF_UNIT_AUDIOCAP_BASE, ISF_UNIT_AUDIOENC,
    ISF_UNIT_VIDEOCAP_BASE, ISF_UNIT_VIDEOENC, ISF_UNIT_VIDEOPROC_BASE, IsfAudFps, IsfAudFrame,
    IsfAudMaxFrame, IsfDataBlob, IsfFlowBindStateIoctl, IsfFlowCmdIoctl, IsfFlowInitIoctl,
    IsfFlowMaxPathIoctl, IsfFlowParamIoctl32, IsfParamPair, IsfVdoFps, IsfVdoInfo, IsfVdoMax,
    IsfVdoWin, KflowAudioencMaxMem, KflowVideocapDrvConfig, KflowVideoencLtr,
    KflowVideoencPathConfig, KflowVideoencRcCbr, KflowVideoencRcFixQp, KflowVideoencRcVbr,
    KflowVideoencTrigSnapshot, NVTMPP_CACHE_SYNC_BIDIR, NVTMPP_IOC_VB_BLK2PA, NVTMPP_IOC_VB_CONF,
    NVTMPP_IOC_VB_EXIT, NVTMPP_IOC_VB_GET_BLOCK, NVTMPP_IOC_VB_INIT, NVTMPP_IOC_VB_REL_BLOCK,
    NvtmppBlk2PaIoctl, NvtmppGetBlockIoctl, NvtmppRelBlockIoctl, NvtmppWireInitConfig,
    NvtmppWireInitConfig64, NvtmppWirePool, NvtmppWirePool64, VDOCAP_PARAM_CROP_ALIGN,
    VDOCAP_PARAM_CTRL_FUNC, VDOCAP_PARAM_DRV_CONFIG, VDOCAP_PARAM_FLOW_MODE,
    VDOCAP_PARAM_IN_CONFIG, VDOCAP_PARAM_ONEBUF, VDOCAP_PARAM_OUT_DEPTH, VDOCAP_PARAM_SHDR_MAP,
    VDOCAP_PARAM_SHDR_ROLE, VDOCAP_PARAM_SYSCAPS, VDOCAP_PARAM_SYSINFO,
    VDOENC_PARAM_ALLOC_SNAPSHOT_BUF, VDOENC_PARAM_BUFINFO_BUF_SIZE, VDOENC_PARAM_BUFINFO_PHY_ADDR,
    VDOENC_PARAM_CBR, VDOENC_PARAM_CODEC, VDOENC_PARAM_COLMV_EN, VDOENC_PARAM_ENC_BUF_MS,
    VDOENC_PARAM_ENTROPY, VDOENC_PARAM_FIXQP, VDOENC_PARAM_FUNC, VDOENC_PARAM_GOP_NUM,
    VDOENC_PARAM_GOP_ONSTART, VDOENC_PARAM_GOP_TYPE, VDOENC_PARAM_GRAY_EN, VDOENC_PARAM_ISP_ID,
    VDOENC_PARAM_JPG_BITRATE, VDOENC_PARAM_JPG_FRAMERATE, VDOENC_PARAM_JPG_QUALITY,
    VDOENC_PARAM_JPG_RESTART_INTERVAL, VDOENC_PARAM_JPG_VBR_MODE, VDOENC_PARAM_LEVEL_IDC,
    VDOENC_PARAM_LTR, VDOENC_PARAM_MAX_MEM, VDOENC_PARAM_MIN_I_RATIO, VDOENC_PARAM_MIN_P_RATIO,
    VDOENC_PARAM_MULTI_TEMP_LAYER, VDOENC_PARAM_PROFILE, VDOENC_PARAM_REC_FORMAT,
    VDOENC_PARAM_RESET_IFRAME, VDOENC_PARAM_SVC_LAYER, VDOENC_PARAM_TIMER_TRIG_COMP,
    VDOENC_PARAM_TRIG_SNAPSHOT, VDOENC_PARAM_VBR, VDOENC_REC_FORMAT_LIVEVIEW,
    VDOPRC_INIT_P2_KEEP_CNN_SRAM, VDOPRC_PARAM_CTRL_FUNC, VDOPRC_PARAM_CTRL_MAX_FUNC,
    VDOPRC_PARAM_IN_FUNC, VDOPRC_PARAM_INIT_CAPS, VDOPRC_PARAM_ISP_ID, VDOPRC_PARAM_OUT_FUNC,
    VDOPRC_PARAM_OUT_ORDER, VDOPRC_PARAM_PIPE, VDOPRC_PARAM_REF_3DNR, VDS_CFG_MAX_DEFAULT,
    VDS_PHASE_IME_MASK, VDS_USER_CMD_CFG_MAX, VDS_USER_CMD_CLOSE, VDS_USER_CMD_OPEN,
    VDS_USER_CMD_RESET, VDS_USER_CMD_SET_MASK_ATTR, VDS_USER_CMD_START, VDS_USER_CMD_STOP,
    VDS_USER_MAGIC, VdsUserIoctl, audioenc_hdata_to_blk, hd_videoenc_min_snapshot_buf_size,
    hd_videoproc_mask_vid_rgn, hdal_path_to_wire_ctrl, hdal_path_to_wire_in, hdal_path_to_wire_out,
    is_hd_videoproc_mask_port, is_hdal_ctrl_path, isf_wire_path,
    md::{HD_VIDEO_FRAME_SIGN, HdVideoFrame, HdVideoprocOutEx},
    videoenc_codec_hdal2unit, videoenc_codec_unit2hdal, videoenc_entropy_hdal2unit,
    videoenc_frametype_unit2hdal, videoenc_profile_hdal2unit, videoenc_svc_hdal2unit,
    videoproc_func_hdal2unit,
};

#[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
use nvt_hdal_sys::{HD_ERR_SYS, ISF_FLOW_MAX_STRUCT_SIZE};

use crate::backend::HdalBackend;

// ---------------------------------------------------------------------------
// Kernel device transport abstraction (zero-UB pointer-width clean)
// ---------------------------------------------------------------------------

/// Low-level kernel ioctl/mmap transport for [`DirectIoctlBackend`].
///
/// Struct-pointer ioctls (`flow_param_struct`, `flow_data_ioctl`, `nvtmpp_cache_sync`) pass
/// native Rust slices/pointers so host `x86_64` tests never truncate 64-bit pointers into 32-bit
/// wire fields, while [`LinuxKernelTransport`] packs the exact architecture-native ioctl record.
pub trait KernelIoctlTransport: Send + Sync + 'static {
    fn open_flow(&self) -> HdResult;
    fn close_flow(&self) -> HdResult;
    fn open_nvtmpp(&self) -> HdResult;
    fn close_nvtmpp(&self) -> HdResult;

    /// Raw self-contained ioctl on `/dev/isf_flow0` (no inner userspace pointer).
    fn flow_ioctl_raw(&self, cmd: u32, payload: &mut [u8]) -> HdResult;

    /// `SET_PARAM` (`0xc014_4905`) or `GET_PARAM` (`0xc014_4906`) with struct payload (`1..=4096 B`).
    fn flow_param_struct(
        &self,
        is_get: bool,
        path_id: u32,
        param_id: u32,
        buf: &mut [u8],
    ) -> HdResult;

    /// `RELEASE_DATA` / `PUSH_DATA` / `PULL_DATA` (`0xc018_490a..490c`) carrying 176-byte `ISF_DATA`.
    fn flow_data_ioctl(
        &self,
        cmd: u32,
        path_id: u32,
        data: &mut IsfDataBlob,
        flags: u32,
    ) -> HdResult;

    /// Raw ioctl on `/dev/nvtmpp`.
    fn nvtmpp_ioctl_raw(&self, cmd: u32, payload: &mut [u8]) -> HdResult;

    /// `NVTMPP_IOC_VB_CACHE_SYNC` (`0xc010_5009`) on `/dev/nvtmpp`.
    ///
    /// # Safety
    /// `vir_addr..vir_addr + size` must be a valid mapped DMA region.
    unsafe fn nvtmpp_cache_sync(&self, vir_addr: *mut c_void, size: u32, dir: u32) -> HdResult;

    /// Cacheable `mmap(PROT_READ | PROT_WRITE, MAP_SHARED)` on `/dev/nvtmpp` at `phy_addr`.
    fn nvtmpp_mmap(&self, phy_addr: u32, size: usize) -> *mut c_void;

    /// `munmap` for a mapping returned by `nvtmpp_mmap`.
    ///
    /// # Safety
    /// `vir_addr` must be a live mapping returned by `nvtmpp_mmap` with length `size`.
    unsafe fn nvtmpp_munmap(&self, vir_addr: *mut c_void, size: usize) -> HdResult;

    /// Opens `/proc/nvt_videosprite` for OSG hardware privacy-mask ioctls (`06` §4.4).
    fn open_videosprite(&self) -> HdResult;
    /// Closes `/proc/nvt_videosprite`.
    fn close_videosprite(&self) -> HdResult;
    /// Issues an 84-byte `VdsUserIoctl` command to `/proc/nvt_videosprite`.
    fn videosprite_ioctl(&self, req: &mut VdsUserIoctl) -> HdResult;
}

// ---------------------------------------------------------------------------
// Live Linux kernel transport (32-bit ILP32 & 64-bit AArch64 LP64)
// ---------------------------------------------------------------------------

/// Live Linux `/dev/isf_flow0` + `/dev/nvtmpp` + `/proc/nvt_videosprite` transport using raw
/// `libc` syscalls.
///
/// - On 32-bit `ILP32` targets (`NA51089` / `IPC_56064M8MP`), emits the verified 32-bit ioctl
///   records directly.
/// - On 64-bit `LP64` targets (`NS02302` / `IPC_NT18`), automatically translates pointer-bearing
///   `/dev/isf_flow0` and `/dev/nvtmpp` wire ioctls to their LP64 command numbers and struct
///   layouts (`IsfFlowParamIoctl64`, `IsfFlowDataIoctl64`, `NvtmppWireInitConfig64`, etc.).
pub struct LinuxKernelTransport {
    #[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
    flow_fd: AtomicI32,
    #[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
    mem_fd: AtomicI32,
    #[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
    vds_fd: AtomicI32,
}

impl LinuxKernelTransport {
    pub const fn new() -> Self {
        Self {
            #[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
            flow_fd: AtomicI32::new(-1),
            #[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
            mem_fd: AtomicI32::new(-1),
            #[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
            vds_fd: AtomicI32::new(-1),
        }
    }
}

impl Default for LinuxKernelTransport {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
impl Drop for LinuxKernelTransport {
    fn drop(&mut self) {
        let _ = self.close_videosprite();
        let _ = self.close_nvtmpp();
        let _ = self.close_flow();
    }
}

#[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
impl LinuxKernelTransport {
    fn flow_ioctl_direct(&self, cmd: u32, payload: &mut [u8]) -> HdResult {
        let fd = self.flow_fd.load(Ordering::Acquire);
        if fd < 0 {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        let rc = unsafe { libc::ioctl(fd, cmd as libc::Ioctl, payload.as_mut_ptr()) };
        if rc == 0 {
            return HD_OK;
        }
        // `03` §3.3 & `11` §2.5 [V]: whenever a unit handler returns non-zero (including normal
        // `PULL_DATA` timeout `-15`), the kernel writes the unit `HD_RESULT` to `record.status`
        // (`+0x00`), copies the record back, and returns `-EFAULT` (`-14`) from `ioctl()`.
        if payload.len() >= 4
            && cmd != ISF_FLOW_IOC_GET_MAXPATH
            && cmd != nvt_hdal_sys::ISF_FLOW_IOC_GET_TIMESTAMP
            && cmd != nvt_hdal_sys::ISF_FLOW_IOC_POLL_LIST_64
        {
            let status = i32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
            if status != 0 {
                return status;
            }
        }
        HD_ERR_SYS
    }

    fn nvtmpp_ioctl_direct(&self, cmd: u32, payload: &mut [u8]) -> HdResult {
        let fd = self.mem_fd.load(Ordering::Acquire);
        if fd < 0 {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        let rc = unsafe { libc::ioctl(fd, cmd as libc::Ioctl, payload.as_mut_ptr()) };
        if rc == 0 { HD_OK } else { HD_ERR_SYS }
    }
}

#[cfg(any(target_pointer_width = "32", target_pointer_width = "64"))]
impl KernelIoctlTransport for LinuxKernelTransport {
    fn open_flow(&self) -> HdResult {
        if self.flow_fd.load(Ordering::Acquire) >= 0 {
            return HD_OK;
        }
        // `11` §2.1 [V]: `O_RDWR | O_CLOEXEC | O_SYNC` = 0x101002
        let fd = unsafe {
            libc::open(
                nvt_hdal_sys::ISF_FLOW0_DEV_PATH.as_ptr(),
                libc::O_RDWR | libc::O_CLOEXEC | libc::O_SYNC,
            )
        };
        if fd < 0 {
            return HD_ERR_SYS;
        }
        self.flow_fd.store(fd, Ordering::Release);
        HD_OK
    }

    fn close_flow(&self) -> HdResult {
        let fd = self.flow_fd.swap(-1, Ordering::AcqRel);
        if fd >= 0 {
            unsafe {
                libc::close(fd);
            }
        }
        HD_OK
    }

    fn open_nvtmpp(&self) -> HdResult {
        if self.mem_fd.load(Ordering::Acquire) >= 0 {
            return HD_OK;
        }
        let fd = unsafe {
            libc::open(
                nvt_hdal_sys::NVTMPP_DEV_PATH.as_ptr(),
                libc::O_RDWR | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            return HD_ERR_SYS;
        }
        self.mem_fd.store(fd, Ordering::Release);
        HD_OK
    }

    fn close_nvtmpp(&self) -> HdResult {
        let fd = self.mem_fd.swap(-1, Ordering::AcqRel);
        if fd >= 0 {
            unsafe {
                libc::close(fd);
            }
        }
        HD_OK
    }

    fn open_videosprite(&self) -> HdResult {
        if self.vds_fd.load(Ordering::Acquire) >= 0 {
            return HD_OK;
        }
        let fd = unsafe {
            libc::open(
                nvt_hdal_sys::NVT_VIDEOSPRITE_DEV_PATH.as_ptr(),
                libc::O_RDWR | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            return HD_ERR_SYS;
        }
        self.vds_fd.store(fd, Ordering::Release);
        HD_OK
    }

    fn close_videosprite(&self) -> HdResult {
        let fd = self.vds_fd.swap(-1, Ordering::AcqRel);
        if fd >= 0 {
            unsafe {
                libc::close(fd);
            }
        }
        HD_OK
    }

    fn videosprite_ioctl(&self, req: &mut VdsUserIoctl) -> HdResult {
        let fd = self.vds_fd.load(Ordering::Acquire);
        if fd < 0 {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        let rc = unsafe {
            libc::ioctl(
                fd,
                req.cmd as libc::Ioctl,
                (req as *mut VdsUserIoctl).cast::<c_void>(),
            )
        };
        if rc == 0 { HD_OK } else { HD_ERR_SYS }
    }

    fn flow_ioctl_raw(&self, cmd: u32, payload: &mut [u8]) -> HdResult {
        #[cfg(target_pointer_width = "32")]
        {
            self.flow_ioctl_direct(cmd, payload)
        }
        #[cfg(target_pointer_width = "64")]
        {
            // Translate ILP32 scalar SET_PARAM/GET_PARAM records to 32-byte LP64 wire records.
            if (cmd == ISF_FLOW_IOC_SET_PARAM || cmd == ISF_FLOW_IOC_GET_PARAM)
                && payload.len() == core::mem::size_of::<IsfFlowParamIoctl32>()
            {
                let mut rec64 = nvt_hdal_sys::IsfFlowParamIoctl64 {
                    status: i32::from_le_bytes(payload[0..4].try_into().unwrap()),
                    path_id: u32::from_le_bytes(payload[4..8].try_into().unwrap()),
                    param_id: u32::from_le_bytes(payload[8..12].try_into().unwrap()),
                    pad0: 0,
                    value: u64::from(u32::from_le_bytes(payload[12..16].try_into().unwrap())),
                    size: u32::from_le_bytes(payload[16..20].try_into().unwrap()),
                    pad1: 0,
                };
                let cmd64 = if cmd == ISF_FLOW_IOC_GET_PARAM {
                    nvt_hdal_sys::ISF_FLOW_IOC_GET_PARAM_64
                } else {
                    nvt_hdal_sys::ISF_FLOW_IOC_SET_PARAM_64
                };
                let rc = self.flow_ioctl_direct(cmd64, unsafe { pod_as_bytes_mut(&mut rec64) });
                payload[0..4].copy_from_slice(&rec64.status.to_le_bytes());
                payload[12..16].copy_from_slice(&(rec64.value as u32).to_le_bytes());
                return rc;
            }
            self.flow_ioctl_direct(cmd, payload)
        }
    }

    fn flow_param_struct(
        &self,
        is_get: bool,
        path_id: u32,
        param_id: u32,
        buf: &mut [u8],
    ) -> HdResult {
        if buf.is_empty() || buf.len() > ISF_FLOW_MAX_STRUCT_SIZE {
            return HD_ERR_EINVAL;
        }
        #[cfg(target_pointer_width = "32")]
        {
            let mut rec = IsfFlowParamIoctl32 {
                status: 0,
                path_id,
                param_id,
                value: buf.as_mut_ptr() as usize as u32,
                size: buf.len() as u32,
            };
            let cmd = if is_get {
                ISF_FLOW_IOC_GET_PARAM
            } else {
                ISF_FLOW_IOC_SET_PARAM
            };
            let rc = self.flow_ioctl_direct(cmd, unsafe { pod_as_bytes_mut(&mut rec) });
            if rc != HD_OK {
                return rc;
            }
            rec.status
        }
        #[cfg(target_pointer_width = "64")]
        {
            let mut rec = nvt_hdal_sys::IsfFlowParamIoctl64 {
                status: 0,
                path_id,
                param_id,
                pad0: 0,
                value: buf.as_mut_ptr() as usize as u64,
                size: buf.len() as u32,
                pad1: 0,
            };
            let cmd = if is_get {
                nvt_hdal_sys::ISF_FLOW_IOC_GET_PARAM_64
            } else {
                nvt_hdal_sys::ISF_FLOW_IOC_SET_PARAM_64
            };
            let rc = self.flow_ioctl_direct(cmd, unsafe { pod_as_bytes_mut(&mut rec) });
            if rc != HD_OK {
                return rc;
            }
            rec.status
        }
    }

    fn flow_data_ioctl(
        &self,
        cmd: u32,
        path_id: u32,
        data: &mut IsfDataBlob,
        flags: u32,
    ) -> HdResult {
        #[cfg(target_pointer_width = "32")]
        {
            let mut rec = nvt_hdal_sys::IsfFlowDataIoctl32 {
                status: 0,
                path_id,
                data_ptr: (data as *mut IsfDataBlob) as usize as u32,
                flags,
                reserved_a: 0,
                reserved_b: 0,
            };
            let rc = self.flow_ioctl_direct(cmd, unsafe { pod_as_bytes_mut(&mut rec) });
            if rc != HD_OK {
                return rc;
            }
            rec.status
        }
        #[cfg(target_pointer_width = "64")]
        {
            let cmd64 = match cmd {
                ISF_FLOW_IOC_RELEASE_DATA => nvt_hdal_sys::ISF_FLOW_IOC_RELEASE_DATA_64,
                nvt_hdal_sys::ISF_FLOW_IOC_PUSH_DATA => nvt_hdal_sys::ISF_FLOW_IOC_PUSH_DATA_64,
                ISF_FLOW_IOC_PULL_DATA => nvt_hdal_sys::ISF_FLOW_IOC_PULL_DATA_64,
                other => other,
            };
            // Pack/unpack the 296-byte LP64 `ISF_DATA` blob (`[V-NT18-REF]`).
            let mut blob64 = nvt_hdal_sys::IsfDataBlob64::zeroed();
            let blob32_bytes = unsafe { pod_as_bytes_mut(data) };
            blob64.raw[..blob32_bytes.len()].copy_from_slice(blob32_bytes);
            let mut rec = nvt_hdal_sys::IsfFlowDataIoctl64 {
                status: 0,
                path_id,
                data_ptr: (&raw mut blob64) as usize as u64,
                wait_ms: flags as i32,
                pad: [0; 3],
            };
            let rc = self.flow_ioctl_direct(cmd64, unsafe { pod_as_bytes_mut(&mut rec) });
            if rc != HD_OK {
                return rc;
            }
            blob32_bytes.copy_from_slice(&blob64.raw[..blob32_bytes.len()]);
            rec.status
        }
    }

    fn nvtmpp_ioctl_raw(&self, cmd: u32, payload: &mut [u8]) -> HdResult {
        #[cfg(target_pointer_width = "32")]
        {
            self.nvtmpp_ioctl_direct(cmd, payload)
        }
        #[cfg(target_pointer_width = "64")]
        {
            match cmd {
                NVTMPP_IOC_VB_CONF
                    if payload.len() == core::mem::size_of::<NvtmppWireInitConfig>() =>
                {
                    let mut wire64 = NvtmppWireInitConfig64::new();
                    wire64.max_pools_hdr = u32::from_le_bytes(payload[0..4].try_into().unwrap());
                    for (i, pool) in wire64
                        .pools
                        .iter_mut()
                        .enumerate()
                        .take(HD_COMMON_MEM_WIRE_MAX_POOLS)
                    {
                        let base = 4 + i * 20;
                        *pool = NvtmppWirePool64 {
                            pool_type: u32::from_le_bytes(
                                payload[base..base + 4].try_into().unwrap(),
                            ),
                            ddr_id: u32::from_le_bytes(
                                payload[base + 4..base + 8].try_into().unwrap(),
                            ),
                            blk_size: u64::from(u32::from_le_bytes(
                                payload[base + 8..base + 12].try_into().unwrap(),
                            )),
                            blk_cnt: u32::from_le_bytes(
                                payload[base + 12..base + 16].try_into().unwrap(),
                            ),
                            reserved: u32::from_le_bytes(
                                payload[base + 16..base + 20].try_into().unwrap(),
                            ),
                        };
                    }
                    let rc = self
                        .nvtmpp_ioctl_direct(nvt_hdal_sys::NVTMPP_IOC_VB_SET_CONF_64, unsafe {
                            pod_as_bytes_mut(&mut wire64)
                        });
                    payload[0x284..0x288].copy_from_slice(&wire64.status.to_le_bytes());
                    rc
                }
                NVTMPP_IOC_VB_GET_BLOCK
                    if payload.len() == core::mem::size_of::<NvtmppGetBlockIoctl>() =>
                {
                    let pool_i32 = i32::from_le_bytes(payload[0..4].try_into().unwrap());
                    let mut rec64 = nvt_hdal_sys::NvtmppGetBlockIoctl64 {
                        pool: i64::from(pool_i32) as u64,
                        blk_size: u32::from_le_bytes(payload[4..8].try_into().unwrap()),
                        ddr_id: u32::from_le_bytes(payload[8..12].try_into().unwrap()),
                        out_blk: 0,
                    };
                    let rc = self
                        .nvtmpp_ioctl_direct(nvt_hdal_sys::NVTMPP_IOC_VB_GET_BLOCK_64, unsafe {
                            pod_as_bytes_mut(&mut rec64)
                        });
                    payload[12..16].copy_from_slice(&(rec64.out_blk as u32).to_le_bytes());
                    rc
                }
                NVTMPP_IOC_VB_REL_BLOCK
                    if payload.len() == core::mem::size_of::<NvtmppRelBlockIoctl>() =>
                {
                    let mut rec64 = nvt_hdal_sys::NvtmppRelBlockIoctl64 {
                        blk: u64::from(u32::from_le_bytes(payload[0..4].try_into().unwrap())),
                        out_status: 0,
                        pad: 0,
                    };
                    let rc = self
                        .nvtmpp_ioctl_direct(nvt_hdal_sys::NVTMPP_IOC_VB_REL_BLOCK_64, unsafe {
                            pod_as_bytes_mut(&mut rec64)
                        });
                    payload[4..8].copy_from_slice(&rec64.out_status.to_le_bytes());
                    rc
                }
                NVTMPP_IOC_VB_BLK2PA
                    if payload.len() == core::mem::size_of::<NvtmppBlk2PaIoctl>() =>
                {
                    let mut rec64 = nvt_hdal_sys::NvtmppBlk2PaIoctl64 {
                        blk: u64::from(u32::from_le_bytes(payload[0..4].try_into().unwrap())),
                        out_pa: 0,
                    };
                    let rc = self
                        .nvtmpp_ioctl_direct(nvt_hdal_sys::NVTMPP_IOC_VB_BLK2PA_64, unsafe {
                            pod_as_bytes_mut(&mut rec64)
                        });
                    payload[4..8].copy_from_slice(&(rec64.out_pa as u32).to_le_bytes());
                    rc
                }
                _ => self.nvtmpp_ioctl_direct(cmd, payload),
            }
        }
    }

    unsafe fn nvtmpp_cache_sync(&self, vir_addr: *mut c_void, size: u32, dir: u32) -> HdResult {
        #[cfg(target_pointer_width = "32")]
        {
            let mut rec = nvt_hdal_sys::NvtmppCacheSyncIoctl32 {
                virt_addr: (vir_addr as usize) as u32,
                size,
                dir,
                reserved: 0,
            };
            self.nvtmpp_ioctl_direct(nvt_hdal_sys::NVTMPP_IOC_VB_CACHE_SYNC, unsafe {
                pod_as_bytes_mut(&mut rec)
            })
        }
        #[cfg(target_pointer_width = "64")]
        {
            let mut rec = nvt_hdal_sys::NvtmppCacheSyncIoctl64 {
                virt_addr: (vir_addr as usize) as u64,
                len: u64::from(size),
                dma_dir: dir,
                pad: 0,
            };
            self.nvtmpp_ioctl_direct(nvt_hdal_sys::NVTMPP_IOC_VB_CACHE_SYNC_64, unsafe {
                pod_as_bytes_mut(&mut rec)
            })
        }
    }

    fn nvtmpp_mmap(&self, phy_addr: u32, size: usize) -> *mut c_void {
        let fd = self.mem_fd.load(Ordering::Acquire);
        if fd < 0 || size == 0 {
            return ptr::null_mut();
        }
        // `04` §4 [V]: phy_addr must be page-aligned (4 KiB).
        if (phy_addr & 0xfff) != 0 {
            return ptr::null_mut();
        }
        let ptr = unsafe {
            libc::mmap(
                ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                phy_addr as libc::off_t,
            )
        };
        if ptr == libc::MAP_FAILED {
            ptr::null_mut()
        } else {
            ptr
        }
    }

    unsafe fn nvtmpp_munmap(&self, vir_addr: *mut c_void, size: usize) -> HdResult {
        if vir_addr.is_null() || size == 0 {
            return HD_ERR_EINVAL;
        }
        let rc = unsafe { libc::munmap(vir_addr, size) };
        if rc == 0 { HD_OK } else { HD_ERR_FAIL }
    }
}

#[cfg(not(any(target_pointer_width = "32", target_pointer_width = "64")))]
impl KernelIoctlTransport for LinuxKernelTransport {
    fn open_flow(&self) -> HdResult {
        HD_ERR_FAIL
    }
    fn close_flow(&self) -> HdResult {
        HD_OK
    }
    fn open_nvtmpp(&self) -> HdResult {
        HD_ERR_FAIL
    }
    fn close_nvtmpp(&self) -> HdResult {
        HD_OK
    }
    fn open_videosprite(&self) -> HdResult {
        HD_ERR_FAIL
    }
    fn close_videosprite(&self) -> HdResult {
        HD_OK
    }
    fn videosprite_ioctl(&self, _req: &mut VdsUserIoctl) -> HdResult {
        HD_ERR_FAIL
    }
    fn flow_ioctl_raw(&self, _cmd: u32, _payload: &mut [u8]) -> HdResult {
        HD_ERR_FAIL
    }
    fn flow_param_struct(
        &self,
        _is_get: bool,
        _path_id: u32,
        _param_id: u32,
        _buf: &mut [u8],
    ) -> HdResult {
        HD_ERR_FAIL
    }
    fn flow_data_ioctl(
        &self,
        _cmd: u32,
        _path_id: u32,
        _data: &mut IsfDataBlob,
        _flags: u32,
    ) -> HdResult {
        HD_ERR_FAIL
    }
    fn nvtmpp_ioctl_raw(&self, _cmd: u32, _payload: &mut [u8]) -> HdResult {
        HD_ERR_FAIL
    }
    unsafe fn nvtmpp_cache_sync(&self, _vir_addr: *mut c_void, _size: u32, _dir: u32) -> HdResult {
        HD_ERR_FAIL
    }
    fn nvtmpp_mmap(&self, _phy_addr: u32, _size: usize) -> *mut c_void {
        ptr::null_mut()
    }
    unsafe fn nvtmpp_munmap(&self, _vir_addr: *mut c_void, _size: usize) -> HdResult {
        HD_ERR_FAIL
    }
}

// ---------------------------------------------------------------------------
// Pure translation helpers (`03` §3.3, `04` §4, `11` §5–§6)
// ---------------------------------------------------------------------------

/// Translates userspace `HdCommonMemInitConfig` (128 × 24 B) into the 648-byte
/// `NvtmppWireInitConfig` (`04` §4 `[V]`): skips `blk_size == 0` entries, enforces the
/// 32-slot wire limit, writes header `0x60`, and swaps `ddr_id`/`pool_type` order.
pub fn translate_mem_init_config(
    cfg: &HdCommonMemInitConfig,
) -> std::result::Result<NvtmppWireInitConfig, HdResult> {
    let mut wire = NvtmppWireInitConfig::new();
    let mut out_idx = 0usize;
    for entry in &cfg.pool_info {
        if entry.blk_size == 0 {
            continue;
        }
        if out_idx >= HD_COMMON_MEM_WIRE_MAX_POOLS {
            return Err(HD_ERR_EINVAL);
        }
        wire.pools[out_idx] = NvtmppWirePool {
            pool_type: entry.pool_type,
            ddr_id: entry.ddr_id,
            blk_size: entry.blk_size,
            blk_cnt: entry.blk_cnt,
            reserved: 0,
        };
        out_idx += 1;
    }
    Ok(wire)
}

/// Translates userspace `HdCommonMemInitConfig` (128 × 24 B) into the 3088-byte (`0xc10`)
/// AArch64 LP64 `NvtmppWireInitConfig64` (`NVTMPP_IOC_VB_SET_CONF_64`, `0xcc10_5000`; `[V-NT18-REF]`).
pub fn translate_mem_init_config_64(
    cfg: &HdCommonMemInitConfig,
) -> std::result::Result<NvtmppWireInitConfig64, HdResult> {
    let mut wire = NvtmppWireInitConfig64::new();
    let mut out_idx = 0usize;
    for entry in &cfg.pool_info {
        if entry.blk_size == 0 {
            continue;
        }
        if out_idx >= HD_COMMON_MEM_MAX_POOL_NUM {
            return Err(HD_ERR_EINVAL);
        }
        wire.pools[out_idx] = NvtmppWirePool64 {
            pool_type: entry.pool_type,
            ddr_id: entry.ddr_id,
            blk_size: u64::from(entry.blk_size),
            blk_cnt: entry.blk_cnt,
            reserved: 0,
        };
        out_idx += 1;
    }
    Ok(wire)
}

/// Converts a pulled 176-byte kernel `IsfDataBlob` (`03` §3.3 `[V]`) into an HDAL
/// `HdVideoencBs` (`05` §4 `[V]`), populating VPS/SPS/PPS/IDR or slice packs.
pub fn isf_data_to_videoenc_bs(blob: &IsfDataBlob) -> std::result::Result<HdVideoencBs, HdResult> {
    let hdal_codec = videoenc_codec_unit2hdal(blob.unit_codec);
    if hdal_codec == 0xffff_ffff {
        return Err(HD_ERR_FAIL);
    }
    let hdal_ft = videoenc_frametype_unit2hdal(blob.unit_frame_type);

    let mut packs = [HdVideoencPack::default(); 4];
    let mut pack_num = 0usize;

    let mut push_pack = |pack_type: u32, phy_addr: u32, size: u32| {
        if size > 0 && pack_num < packs.len() {
            packs[pack_num] = HdVideoencPack {
                pack_type,
                phy_addr,
                size,
            };
            pack_num += 1;
        }
    };

    match hdal_codec {
        HD_CODEC_TYPE_H265 => {
            if blob.is_keyframe != 0 {
                push_pack(H265_NALU_VPS, blob.vps_phy_addr, blob.vps_size);
                push_pack(H265_NALU_SPS, blob.sps_phy_addr, blob.sps_size);
                push_pack(H265_NALU_PPS, blob.pps_phy_addr, blob.pps_size);
                push_pack(H265_NALU_IDR_W_RADL, blob.main_phy_addr, blob.main_size);
            } else {
                push_pack(H265_NALU_TRAIL_R, blob.main_phy_addr, blob.main_size);
            }
        }
        HD_CODEC_TYPE_H264 => {
            if blob.is_keyframe != 0 {
                push_pack(H264_NALU_SPS, blob.sps_phy_addr, blob.sps_size);
                push_pack(H264_NALU_PPS, blob.pps_phy_addr, blob.pps_size);
                push_pack(H264_NALU_IDR, blob.main_phy_addr, blob.main_size);
            } else {
                push_pack(H264_NALU_SLICE, blob.main_phy_addr, blob.main_size);
            }
        }
        HD_CODEC_TYPE_JPEG => {
            push_pack(0, blob.main_phy_addr, blob.main_size);
        }
        _ => return Err(HD_ERR_FAIL),
    }

    Ok(HdVideoencBs {
        sign: HD_VIDEOENC_BS_SIGN,
        ddr_id: blob.ddr_id,
        vcodec_format: hdal_codec,
        pack_num: pack_num as u32,
        count: blob.count(),
        frame_type: hdal_ft,
        svc_layer: blob.svc_layer,
        video_pack: packs,
        timestamp: blob.timestamp(),
        meta_qp: blob.qp_or_meta,
        reserved0: [0; 8],
        meta_c: blob.meta_c,
        meta_a: blob.meta_a,
        reserved1: 0,
        blk: blob.blk,
        meta_b: blob.meta_b,
    })
}

/// Converts a pulled 176-byte kernel `IsfDataBlob` (`07` §3.3, `11` §8.3 `[V]`) into an HDAL
/// `HdAudioBs` (`+0x24` codec -> `+0x08`, `+0x30..+0x37` ts u64 -> `+0x10`, `+0x3c` size -> `+0x18`,
/// `+0x7c` phy_addr -> `+0x20`, `+0x08` h_data -> `+0x24` blk).
pub fn isf_data_to_audioenc_bs(blob: &IsfDataBlob) -> std::result::Result<HdAudioBs, HdResult> {
    let codec = blob.audio_unit_codec();
    if !matches!(
        codec,
        HD_AUDIO_CODEC_PCM | HD_AUDIO_CODEC_AAC | HD_AUDIO_CODEC_ULAW | HD_AUDIO_CODEC_ALAW
    ) {
        return Err(HD_ERR_FAIL);
    }
    Ok(HdAudioBs {
        sign: HD_AUDIO_BS_SIGN,
        p_next: 0,
        acodec_format: codec,
        pad: 0,
        timestamp: blob.audio_timestamp(),
        size: blob.audio_size(),
        ddr_id: 0,
        phy_addr: blob.audio_phy_addr(),
        blk: audioenc_hdata_to_blk(blob.blk),
    })
}

/// Converts a pulled 176-byte kernel `IsfDataBlob` (`10` §5 `[V]`) into an HDAL `HdVideoFrame`
/// (`sign == "VFRM"`, `pxlfmt`, `dim`, `count`, `timestamp`, `pw/ph/loff/phy_addr`, `blk`).
pub fn isf_data_to_video_frame(blob: &IsfDataBlob) -> std::result::Result<HdVideoFrame, HdResult> {
    // SAFETY: `IsfDataBlob` is 176 bytes of 44 contiguous `u32` fields with no padding.
    let w: &[u32; 44] = unsafe { &*(blob as *const IsfDataBlob).cast::<[u32; 44]>() };
    if w[6] != HD_VIDEO_FRAME_SIGN {
        return Err(HD_ERR_FAIL);
    }
    Ok(HdVideoFrame {
        sign: w[6],
        p_next: w[7],
        ddr_id: 0,
        pxlfmt: w[9],
        dim: HdDim { w: w[10], h: w[11] },
        count: u64::from(w[12]) | (u64::from(w[13]) << 32),
        timestamp: u64::from(w[14]) | (u64::from(w[15]) << 32),
        pw: [w[16], w[17], w[18], w[19]],
        ph: [w[20], w[21], w[22], w[23]],
        loff: [w[24], w[25], w[26], w[27]],
        phy_addr: [w[32], w[33], w[34], w[35]],
        reserved: [w[36], w[37], w[38], w[39], w[40], w[41], w[42], w[43]],
        blk: w[2],
        pad: 0,
    })
}

/// # Safety
/// `val` must be an initialized `#[repr(C)]` plain-old-data value with no uninitialized padding.
#[inline]
unsafe fn pod_as_bytes_mut<T>(val: &mut T) -> &mut [u8] {
    unsafe { slice::from_raw_parts_mut((val as *mut T).cast::<u8>(), core::mem::size_of::<T>()) }
}

/// # Safety
/// `slice` must contain initialized `#[repr(C)]` plain-old-data elements with no padding.
#[inline]
unsafe fn pod_slice_as_bytes_mut<T>(vals: &mut [T]) -> &mut [u8] {
    unsafe {
        slice::from_raw_parts_mut(vals.as_mut_ptr().cast::<u8>(), core::mem::size_of_val(vals))
    }
}

#[inline]
const fn combine_open_id(in_id: HdPathId, out_id: HdPathId) -> HdPathId {
    if is_hdal_ctrl_path(out_id) {
        out_id
    } else {
        (in_id & 0xffff_ff00) | (out_id & 0x00ff)
    }
}

#[inline]
const fn fps_to_milli(base: u32, incr: u32) -> u32 {
    let denom = if incr == 0 { 1 } else { incr };
    base.saturating_mul(1000) / denom
}

// ---------------------------------------------------------------------------
// DirectIoctlBackend implementing `HdalBackend`
// ---------------------------------------------------------------------------

#[derive(Debug, Default)]
struct VideoEncChannelState {
    path_cfg_configured: bool,
    started: bool,
    codec_type: u32,
    path_source_output: u32,
    out_source_output: u32,
    gop_num: u32,
    in_dim: HdDim,
    max_dim: HdDim,
}

#[derive(Debug, Default)]
struct AudioEncChannelState {
    max_mem_configured: bool,
    started: bool,
    codec_type: u32,
}

#[derive(Debug)]
struct DirectState {
    vdocap_active_mask: u32,
    vdoprc_maxdevice: u32,
    vdoenc_maxpath: u32,
    adocap_maxpath: u32,
    adoenc_maxpath: u32,
    vds_initialized: bool,
    vds_cfg_max: [u32; 16],
    vdoenc_ch: HashMap<u32, VideoEncChannelState>,
    adoenc_ch: HashMap<u32, AudioEncChannelState>,
}

impl Default for DirectState {
    fn default() -> Self {
        Self {
            vdocap_active_mask: 0x1,
            vdoprc_maxdevice: 1,
            vdoenc_maxpath: 8,
            adocap_maxpath: 2,
            adoenc_maxpath: 4,
            vds_initialized: false,
            vds_cfg_max: VDS_CFG_MAX_DEFAULT,
            vdoenc_ch: HashMap::new(),
            adoenc_ch: HashMap::new(),
        }
    }
}

/// Pure-Rust [`HdalBackend`] driving `/dev/isf_flow0` and `/dev/nvtmpp` directly without `libhdal.so`.
pub struct DirectIoctlBackend<T: KernelIoctlTransport = LinuxKernelTransport> {
    transport: T,
    state: Mutex<DirectState>,
}

impl DirectIoctlBackend<LinuxKernelTransport> {
    /// Creates a live Linux direct-ioctl backend targeting `/dev/isf_flow0` and `/dev/nvtmpp`.
    pub fn linux() -> Self {
        Self::new(LinuxKernelTransport::new())
    }

    /// Convenience constructor matching `LibHdalBackend::load(...) -> Result<Self>`.
    ///
    /// Device descriptors (`/dev/isf_flow0`, `/dev/nvtmpp`) are opened during `common_init`
    /// and `common_mem_init` in strict HDAL bring-up order (`11` §7).
    pub fn open() -> crate::error::Result<Self> {
        Ok(Self::linux())
    }
}

impl<T: KernelIoctlTransport> DirectIoctlBackend<T> {
    pub fn new(transport: T) -> Self {
        Self {
            transport,
            state: Mutex::new(DirectState::default()),
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn set_state(&self, wire_out: u32, state_cmd: u32) -> HdResult {
        let mut rec = IsfFlowBindStateIoctl {
            status: 0,
            path_id: wire_out,
            arg: state_cmd,
        };
        let rc = self
            .transport
            .flow_ioctl_raw(ISF_FLOW_IOC_SET_STATE, unsafe {
                pod_as_bytes_mut(&mut rec)
            });
        if rc != HD_OK { rc } else { rec.status }
    }

    fn set_bind(&self, wire_out: u32, wire_dest: u32) -> HdResult {
        let mut rec = IsfFlowBindStateIoctl {
            status: 0,
            path_id: wire_out,
            arg: wire_dest,
        };
        let rc = self
            .transport
            .flow_ioctl_raw(ISF_FLOW_IOC_SET_BIND, unsafe { pod_as_bytes_mut(&mut rec) });
        if rc != HD_OK { rc } else { rec.status }
    }

    fn set_param_scalar(&self, wire_path: u32, param_id: u32, value: u32) -> HdResult {
        let mut rec = IsfFlowParamIoctl32 {
            status: 0,
            path_id: wire_path,
            param_id,
            value,
            size: 0,
        };
        let rc = self
            .transport
            .flow_ioctl_raw(ISF_FLOW_IOC_SET_PARAM, unsafe {
                pod_as_bytes_mut(&mut rec)
            });
        if rc != HD_OK { rc } else { rec.status }
    }

    fn get_param_scalar(
        &self,
        wire_path: u32,
        param_id: u32,
    ) -> std::result::Result<u32, HdResult> {
        let mut rec = IsfFlowParamIoctl32 {
            status: 0,
            path_id: wire_path,
            param_id,
            value: 0,
            size: 0,
        };
        let rc = self
            .transport
            .flow_ioctl_raw(ISF_FLOW_IOC_GET_PARAM, unsafe {
                pod_as_bytes_mut(&mut rec)
            });
        if rc != HD_OK {
            return Err(rc);
        }
        if rec.status != HD_OK {
            return Err(rec.status);
        }
        Ok(rec.value)
    }

    fn set_param_struct<P>(&self, wire_path: u32, param_id: u32, val: &mut P) -> HdResult {
        self.transport
            .flow_param_struct(false, wire_path, param_id, unsafe { pod_as_bytes_mut(val) })
    }

    fn get_param_struct<P>(&self, wire_path: u32, param_id: u32, val: &mut P) -> HdResult {
        self.transport
            .flow_param_struct(true, wire_path, param_id, unsafe { pod_as_bytes_mut(val) })
    }

    fn set_param_batch(&self, wire_path: u32, pairs: &mut [IsfParamPair]) -> HdResult {
        self.transport
            .flow_param_struct(false, wire_path, ISF_PARAM_MULTI_BATCH, unsafe {
                pod_slice_as_bytes_mut(pairs)
            })
    }

    fn unit_cmd(&self, cmd: u32, ctrl_path: u32, p1: u32, p2: u32) -> HdResult {
        let mut rec = IsfFlowCmdIoctl {
            status: 0,
            cmd,
            path_id: ctrl_path,
            p1,
            p2,
        };
        let rc = self
            .transport
            .flow_ioctl_raw(ISF_FLOW_IOC_CMD, unsafe { pod_as_bytes_mut(&mut rec) });
        if rc != HD_OK { rc } else { rec.status }
    }

    /// Lazily opens `/proc/nvt_videosprite` and executes the cold-boot `RESET(0x11)` +
    /// `CFG_MAX(0x13)` sequence (`06` §4.4 `[V]`) once per session before the first mask `OPEN`.
    fn ensure_videosprite_ready(&self) -> HdResult {
        let limits = {
            let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if st.vds_initialized {
                return HD_OK;
            }
            st.vds_cfg_max
        };
        let rc = self.transport.open_videosprite();
        if rc != HD_OK {
            return rc;
        }
        let mut reset_req = VdsUserIoctl::reset();
        let rc = self.transport.videosprite_ioctl(&mut reset_req);
        if rc != HD_OK {
            let _ = self.transport.close_videosprite();
            return rc;
        }
        let mut cfg_req = VdsUserIoctl::cfg_max(limits);
        let rc = self.transport.videosprite_ioctl(&mut cfg_req);
        if rc != HD_OK {
            let _ = self.transport.close_videosprite();
            return rc;
        }
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .vds_initialized = true;
        HD_OK
    }
}

impl<T: KernelIoctlTransport> HdalBackend for DirectIoctlBackend<T> {
    fn common_init(&self, sys_config_id: u32) -> HdResult {
        let rc = self.transport.open_flow();
        if rc != HD_OK {
            return rc;
        }
        // `11` §2.1 [V]: `0xc014_491f` (isf_init) first, then `0xc078_4911` (DT maxpath).
        let mut init_rec = IsfFlowInitIoctl {
            status: 0,
            w1: 0,
            w2: 0,
            w3: 0,
            cfg: sys_config_id,
        };
        let rc = self.transport.flow_ioctl_raw(ISF_FLOW_IOC_INIT, unsafe {
            pod_as_bytes_mut(&mut init_rec)
        });
        if rc != HD_OK {
            let _ = self.transport.close_flow();
            return rc;
        }
        if init_rec.status != HD_OK {
            let _ = self.transport.close_flow();
            return init_rec.status;
        }

        let mut maxpath = IsfFlowMaxPathIoctl::default();
        if self
            .transport
            .flow_ioctl_raw(ISF_FLOW_IOC_GET_MAXPATH, unsafe {
                pod_as_bytes_mut(&mut maxpath)
            })
            == HD_OK
        {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            let mut mask = 0u32;
            for (i, &active) in maxpath.vdocap_active_list.iter().take(3).enumerate() {
                if active != 0 {
                    mask |= 1u32 << i;
                }
            }
            if mask != 0 {
                st.vdocap_active_mask = mask;
            }
            if maxpath.vdoprc_maxdevice != 0 {
                st.vdoprc_maxdevice = maxpath.vdoprc_maxdevice.clamp(1, 2);
                st.vds_cfg_max[0] = maxpath.vdoprc_maxdevice;
            }
            if maxpath.vdoenc_maxpath != 0 {
                st.vdoenc_maxpath = maxpath.vdoenc_maxpath.clamp(1, 8);
                st.vds_cfg_max[1] = maxpath.vdoenc_maxpath;
            }
            if maxpath.vdoout_maxdevice != 0 {
                st.vds_cfg_max[2] = maxpath.vdoout_maxdevice;
            }
            if maxpath.stamp_maximg != 0 {
                st.vds_cfg_max[3] = maxpath.stamp_maximg;
            }
            if maxpath.vdoprc_maxmask != 0 {
                st.vds_cfg_max[6] = maxpath.vdoprc_maxmask;
            }
        }
        HD_OK
    }

    fn common_uninit(&self) -> HdResult {
        {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            st.vds_initialized = false;
        }
        let _ = self.transport.close_videosprite();
        let mut exit_rec = IsfFlowInitIoctl::default();
        let rc = self.transport.flow_ioctl_raw(ISF_FLOW_IOC_EXIT, unsafe {
            pod_as_bytes_mut(&mut exit_rec)
        });
        let _ = self.transport.close_flow();
        if rc != HD_OK { rc } else { exit_rec.status }
    }

    fn common_mem_init(&self, cfg: &HdCommonMemInitConfig) -> HdResult {
        let mut wire = match translate_mem_init_config(cfg) {
            Ok(w) => w,
            Err(e) => return e,
        };
        let rc = self.transport.open_nvtmpp();
        if rc != HD_OK {
            return rc;
        }
        let rc = self
            .transport
            .nvtmpp_ioctl_raw(NVTMPP_IOC_VB_CONF, unsafe { pod_as_bytes_mut(&mut wire) });
        if rc != HD_OK {
            let _ = self.transport.close_nvtmpp();
            return rc;
        }
        if wire.status < 0 {
            let _ = self.transport.close_nvtmpp();
            return -34; // `04` §4 [V]: status < 0 -> -34 (0xffffffde)
        }
        let mut status: i32 = 0;
        let rc = self
            .transport
            .nvtmpp_ioctl_raw(NVTMPP_IOC_VB_INIT, unsafe { pod_as_bytes_mut(&mut status) });
        if rc != HD_OK {
            let _ = self.transport.close_nvtmpp();
            return rc;
        }
        if status < 0 {
            let _ = self.transport.close_nvtmpp();
            return status;
        }
        HD_OK
    }

    fn common_mem_uninit(&self) -> HdResult {
        let mut status: i32 = 0;
        let rc = self
            .transport
            .nvtmpp_ioctl_raw(NVTMPP_IOC_VB_EXIT, unsafe { pod_as_bytes_mut(&mut status) });
        let _ = self.transport.close_nvtmpp();
        if rc != HD_OK { rc } else { status }
    }

    fn common_mem_mmap(&self, mem_type: i32, phy_addr: u32, size: usize) -> *mut c_void {
        // `04` §4 [V]: only `HD_COMMON_MEM_MEM_TYPE_CACHE` (0) is accepted.
        if mem_type != HD_COMMON_MEM_MEM_TYPE_CACHE || size == 0 {
            return ptr::null_mut();
        }
        self.transport.nvtmpp_mmap(phy_addr, size)
    }

    unsafe fn common_mem_munmap(&self, vir_addr: *mut c_void, size: usize) -> HdResult {
        unsafe { self.transport.nvtmpp_munmap(vir_addr, size) }
    }

    unsafe fn common_mem_flush_cache(&self, vir_addr: *mut c_void, size: u32) -> HdResult {
        // `04` §4 [V]: size == 0 returns -35.
        if size == 0 {
            return -35;
        }
        unsafe {
            self.transport
                .nvtmpp_cache_sync(vir_addr, size, NVTMPP_CACHE_SYNC_BIDIR)
        }
    }

    fn common_mem_get_block(&self, pool_type: u32, blk_size: u32, ddr_id: u32) -> HdCommonMemVbBlk {
        if blk_size == 0 {
            return HD_COMMON_MEM_VB_INVALID_BLK;
        }
        // `04` §4 [V]: +0x00 pool (`-1` = common pool, else pool handle e.g. `0x64`),
        // +0x04 blk_size, +0x08 ddr_id, +0x0c out_blk.
        let pool = if pool_type == HD_COMMON_MEM_COMMON_POOL {
            -1
        } else {
            pool_type as i32
        };
        let mut rec = NvtmppGetBlockIoctl {
            pool,
            blk_size,
            ddr_id,
            out_blk: 0,
        };
        let rc = self
            .transport
            .nvtmpp_ioctl_raw(NVTMPP_IOC_VB_GET_BLOCK, unsafe {
                pod_as_bytes_mut(&mut rec)
            });
        if rc != HD_OK {
            return HD_COMMON_MEM_VB_INVALID_BLK;
        }
        rec.out_blk
    }

    fn common_mem_blk2pa(&self, blk: HdCommonMemVbBlk) -> u32 {
        let mut rec = NvtmppBlk2PaIoctl { blk, out_pa: 0 };
        let rc = self
            .transport
            .nvtmpp_ioctl_raw(NVTMPP_IOC_VB_BLK2PA, unsafe { pod_as_bytes_mut(&mut rec) });
        if rc != HD_OK { 0 } else { rec.out_pa }
    }

    fn common_mem_release_block(&self, blk: HdCommonMemVbBlk) -> HdResult {
        let mut rec = NvtmppRelBlockIoctl { blk, out_status: 0 };
        let rc = self
            .transport
            .nvtmpp_ioctl_raw(NVTMPP_IOC_VB_REL_BLOCK, unsafe {
                pod_as_bytes_mut(&mut rec)
            });
        if rc != HD_OK { rc } else { rec.out_status }
    }

    // -----------------------------------------------------------------------
    // `kflow_videocap` (`unit_id = 0x81 + dev`; `11` §3)
    // -----------------------------------------------------------------------

    fn videocap_init(&self) -> HdResult {
        let mask = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .vdocap_active_mask;
        self.unit_cmd(
            ISF_CMD_UNIT_INIT,
            isf_wire_path(ISF_UNIT_VIDEOCAP_BASE, ISF_PORT_CTRL),
            mask,
            0,
        )
    }

    fn videocap_uninit(&self) -> HdResult {
        self.unit_cmd(
            ISF_CMD_UNIT_UNINIT,
            isf_wire_path(ISF_UNIT_VIDEOCAP_BASE, ISF_PORT_CTRL),
            0,
            0,
        )
    }

    fn videocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        if is_hdal_ctrl_path(out_id) {
            if hdal_path_to_wire_ctrl(out_id).is_none() {
                return HD_ERR_EINVAL;
            }
            *path_id = out_id;
            return HD_OK;
        }
        let combined = combine_open_id(in_id, out_id);
        let Some(wire_out) = hdal_path_to_wire_out(combined) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_OPEN);
        if rc == HD_OK {
            *path_id = combined;
        }
        rc
    }

    fn videocap_close(&self, path_id: HdPathId) -> HdResult {
        if is_hdal_ctrl_path(path_id) {
            return HD_OK;
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_CLOSE)
    }

    unsafe fn videocap_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_ctrl) = hdal_path_to_wire_ctrl(path_id) else {
            return HD_ERR_EINVAL;
        };
        match param_id {
            HD_VIDEOCAP_PARAM_DRV_CONFIG => {
                let cfg = unsafe { &*val.cast::<HdVideocapDrvConfig>() };
                let rc = self.set_param_scalar(wire_ctrl, VDOCAP_PARAM_SHDR_MAP, cfg.shdr_map);
                if rc != HD_OK {
                    return rc;
                }
                let shdr_role = if cfg.shdr_map == 0 { 0 } else { 1 };
                let rc = self.set_param_scalar(wire_ctrl, VDOCAP_PARAM_SHDR_ROLE, shdr_role);
                if rc != HD_OK {
                    return rc;
                }
                let mut wire = KflowVideocapDrvConfig::from_hdal(cfg);
                self.set_param_struct(wire_ctrl, VDOCAP_PARAM_DRV_CONFIG, &mut wire)
            }
            HD_VIDEOCAP_PARAM_CTRL => {
                let cfg = unsafe { &*val.cast::<HdVideocapCtrl>() };
                self.set_param_scalar(wire_ctrl, VDOCAP_PARAM_CTRL_FUNC, cfg.func)
            }
            HD_VIDEOCAP_PARAM_IN => {
                let mut cfg = unsafe { *val.cast::<HdVideocapIn>() };
                self.set_param_struct(wire_ctrl, VDOCAP_PARAM_IN_CONFIG, &mut cfg)
            }
            HD_VIDEOCAP_PARAM_IN_CROP => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdVideocapCrop>() };
                let mut win = match cfg.mode {
                    2 => IsfVdoWin {
                        aspect_x: cfg.auto_ratio_w_h >> 16,
                        aspect_y: cfg.auto_ratio_w_h & 0xffff,
                        x: cfg.auto_sft_x,
                        y: cfg.auto_sft_y,
                        w: cfg.auto_factor,
                        h: 0,
                    },
                    1 => IsfVdoWin {
                        aspect_x: 0,
                        aspect_y: 0,
                        x: cfg.win.x,
                        y: cfg.win.y,
                        w: cfg.win.w,
                        h: cfg.win.h,
                    },
                    _ => IsfVdoWin::default(),
                };
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_WIN, &mut win);
                if rc != HD_OK {
                    return rc;
                }
                let mut align = [cfg.align.w, cfg.align.h];
                self.set_param_struct(wire_ctrl, VDOCAP_PARAM_CROP_ALIGN, &mut align)
            }
            HD_VIDEOCAP_PARAM_OUT => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdVideocapOut>() };
                let mut info = IsfVdoInfo {
                    dir: cfg.dir,
                    pxlfmt: cfg.pxlfmt,
                    w: cfg.dim.w,
                    h: cfg.dim.h,
                };
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_INFO, &mut info);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(wire_out, VDOCAP_PARAM_OUT_DEPTH, cfg.depth.min(4));
                if rc != HD_OK {
                    return rc;
                }
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_out, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOCAP_PARAM_FUNC_CONFIG => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdVideocapFuncConfig>() };
                // `11` §3.1 [V]: 0x8000101d is INVERTED vs HDAL `out_func & 1` (0 = DIRECT, 1 = DRAM).
                let flow_mode = if (cfg.out_func & 1) != 0 { 0 } else { 1 };
                let rc = self.set_param_scalar(wire_ctrl, VDOCAP_PARAM_FLOW_MODE, flow_mode);
                if rc != HD_OK {
                    return rc;
                }
                let onebuf = (cfg.out_func & 3) >> 1;
                let rc = self.set_param_scalar(wire_ctrl, VDOCAP_PARAM_ONEBUF, onebuf);
                if rc != HD_OK {
                    return rc;
                }
                let mut ddr = cfg.ddr_id;
                self.set_param_struct(wire_out, ISF_PARAM_DDR_ID, &mut ddr)
            }
            _ => -34,
        }
    }

    unsafe fn videocap_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_ctrl) = hdal_path_to_wire_ctrl(path_id) else {
            return HD_ERR_EINVAL;
        };
        match param_id {
            HD_VIDEOCAP_PARAM_SYSINFO => {
                let buf = unsafe { slice::from_raw_parts_mut(val.cast::<u8>(), 24) };
                self.transport
                    .flow_param_struct(true, wire_ctrl, VDOCAP_PARAM_SYSINFO, buf)
            }
            HD_VIDEOCAP_PARAM_SYSCAPS => {
                let buf = unsafe { slice::from_raw_parts_mut(val.cast::<u8>(), 16) };
                self.transport
                    .flow_param_struct(true, wire_ctrl, VDOCAP_PARAM_SYSCAPS, buf)
            }
            _ => -34,
        }
    }

    fn videocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        let (Some(src), Some(dst)) = (
            hdal_path_to_wire_out(out_id),
            hdal_path_to_wire_in(dest_in_id),
        ) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, dst)
    }

    fn videocap_unbind(&self, out_id: HdPathId) -> HdResult {
        let Some(src) = hdal_path_to_wire_out(out_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, ISF_PORT_UNBIND)
    }

    fn videocap_start(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_START)
    }

    fn videocap_stop(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_STOP)
    }

    // -----------------------------------------------------------------------
    // `kflow_videoproc` (`unit_id = 0x8b + dev`; `11` §4)
    // -----------------------------------------------------------------------

    fn videoproc_init(&self) -> HdResult {
        let max_dev = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .vdoprc_maxdevice;
        let ctrl = isf_wire_path(ISF_UNIT_VIDEOPROC_BASE, ISF_PORT_CTRL);
        // `13` §4 [V]: pass `p2 = VDOPRC_INIT_P2_KEEP_CNN_SRAM` (`0x0001_0000`, bit 16 set) so
        // `kflow_videoprocess` keeps `CNN_SRAM_EN = 0` (`CG+0x18[29:28]` stays `cnn_sram_cnn`
        // instead of stealing CNN0's shared SRAM for DCE) and runs 4K DCE cleanly in 2-stripe LV2.
        let rc = self.unit_cmd(
            ISF_CMD_UNIT_INIT,
            ctrl,
            max_dev,
            VDOPRC_INIT_P2_KEEP_CNN_SRAM,
        );
        if rc != HD_OK {
            return rc;
        }
        // `11` §2.2 [V]: libhdal follows videoproc init with `get_struct(0x008bffff, 0x80001034, 8 B)`.
        let mut caps = [0u32; 2];
        let _ = self.get_param_struct(ctrl, VDOPRC_PARAM_INIT_CAPS, &mut caps);
        HD_OK
    }

    fn videoproc_uninit(&self) -> HdResult {
        self.unit_cmd(
            ISF_CMD_UNIT_UNINIT,
            isf_wire_path(ISF_UNIT_VIDEOPROC_BASE, ISF_PORT_CTRL),
            0,
            0,
        )
    }

    fn videoproc_open(
        &self,
        in_id: HdPathId,
        out_id: HdPathId,
        path_id: &mut HdPathId,
    ) -> HdResult {
        if is_hdal_ctrl_path(out_id) {
            if hdal_path_to_wire_ctrl(out_id).is_none() {
                return HD_ERR_EINVAL;
            }
            *path_id = out_id;
            return HD_OK;
        }
        if is_hd_videoproc_mask_port(out_id) {
            let Some((vid, rgn)) = hd_videoproc_mask_vid_rgn(out_id) else {
                return HD_ERR_EINVAL;
            };
            if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
                return HD_ERR_EINVAL;
            }
            let rc = self.ensure_videosprite_ready();
            if rc != HD_OK {
                return rc;
            }
            let mut req = VdsUserIoctl::open(VDS_PHASE_IME_MASK, rgn, vid);
            let rc = self.transport.videosprite_ioctl(&mut req);
            if rc == HD_OK {
                *path_id = combine_open_id(in_id, out_id);
            }
            return rc;
        }
        let combined = combine_open_id(in_id, out_id);
        let Some(wire_out) = hdal_path_to_wire_out(combined) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_OPEN);
        if rc == HD_OK {
            *path_id = combined;
        }
        rc
    }

    fn videoproc_close(&self, path_id: HdPathId) -> HdResult {
        if is_hdal_ctrl_path(path_id) {
            return HD_OK;
        }
        if is_hd_videoproc_mask_port(path_id) {
            let Some((vid, rgn)) = hd_videoproc_mask_vid_rgn(path_id) else {
                return HD_ERR_EINVAL;
            };
            if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
                return HD_ERR_EINVAL;
            }
            let mut req = VdsUserIoctl::close(VDS_PHASE_IME_MASK, rgn, vid);
            return self.transport.videosprite_ioctl(&mut req);
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_CLOSE)
    }

    unsafe fn videoproc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_ctrl) = hdal_path_to_wire_ctrl(path_id) else {
            return HD_ERR_EINVAL;
        };
        let wire_in0 = (wire_ctrl & 0xffff_0000) | nvt_hdal_sys::ISF_PORT_IN_BASE;

        match param_id {
            HD_VIDEOPROC_PARAM_DEV_CONFIG => {
                let cfg = unsafe { &*val.cast::<HdVideoprocDevConfig>() };
                let mut in_max = IsfVdoMax {
                    max_frame: 0,
                    max_pxlfmt: cfg.in_max_pxlfmt,
                    max_w: cfg.in_max_dim.w,
                    max_h: cfg.in_max_dim.h,
                };
                let rc = self.set_param_struct(wire_in0, ISF_PARAM_VDO_MAX, &mut in_max);
                if rc != HD_OK {
                    return rc;
                }
                let max_func_wire = videoproc_func_hdal2unit(cfg.ctrl_max_func);
                let mut batch = [
                    IsfParamPair {
                        param_id: VDOPRC_PARAM_PIPE,
                        value: cfg.pipe,
                    },
                    IsfParamPair {
                        param_id: VDOPRC_PARAM_ISP_ID,
                        value: cfg.isp_id,
                    },
                    IsfParamPair {
                        param_id: VDOPRC_PARAM_CTRL_MAX_FUNC,
                        value: max_func_wire,
                    },
                ];
                self.set_param_batch(wire_ctrl, &mut batch)
            }
            HD_VIDEOPROC_PARAM_CTRL => {
                let cfg = unsafe { &*val.cast::<HdVideoprocCtrl>() };
                let func_wire = videoproc_func_hdal2unit(cfg.func);
                let ref_idx = (cfg.ref_path_3dnr & 0xff).saturating_sub(1);
                if (cfg.func & nvt_hdal_sys::HD_VIDEOPROC_CTRL_FUNC_3DNR) != 0 {
                    let mut batch = [
                        IsfParamPair {
                            param_id: VDOPRC_PARAM_CTRL_FUNC,
                            value: func_wire,
                        },
                        IsfParamPair {
                            param_id: VDOPRC_PARAM_REF_3DNR,
                            value: ref_idx,
                        },
                    ];
                    self.set_param_batch(wire_ctrl, &mut batch)
                } else {
                    let mut batch = [IsfParamPair {
                        param_id: VDOPRC_PARAM_CTRL_FUNC,
                        value: func_wire,
                    }];
                    self.set_param_batch(wire_ctrl, &mut batch)
                }
            }
            HD_VIDEOPROC_PARAM_FUNC_CONFIG => {
                if is_hdal_ctrl_path(path_id) {
                    let cfg = unsafe { &*val.cast::<HdVideoprocFuncConfigCtrl>() };
                    let mut ddr = cfg.ddr_id;
                    let rc = self.set_param_struct(wire_ctrl, ISF_PARAM_DDR_ID, &mut ddr);
                    if rc != HD_OK {
                        return rc;
                    }
                    let mut batch = [IsfParamPair {
                        param_id: VDOPRC_PARAM_IN_FUNC,
                        value: cfg.in_func,
                    }];
                    self.set_param_batch(wire_in0, &mut batch)
                } else {
                    let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                        return HD_ERR_EINVAL;
                    };
                    let cfg = unsafe { &*val.cast::<HdVideoprocFuncConfigPath>() };
                    let mut ddr = cfg.ddr_id;
                    let rc = self.set_param_struct(wire_out, ISF_PARAM_DDR_ID, &mut ddr);
                    if rc != HD_OK {
                        return rc;
                    }
                    let mut batch = [
                        IsfParamPair {
                            param_id: VDOPRC_PARAM_OUT_FUNC,
                            value: cfg.out_func,
                        },
                        IsfParamPair {
                            param_id: VDOPRC_PARAM_OUT_ORDER,
                            value: cfg.out_order,
                        },
                    ];
                    self.set_param_batch(wire_out, &mut batch)
                }
            }
            HD_VIDEOPROC_PARAM_IN => {
                let cfg = unsafe { &*val.cast::<HdVideoprocIn>() };
                let mut info = IsfVdoInfo {
                    dir: cfg.dir,
                    pxlfmt: cfg.pxlfmt,
                    w: cfg.dim.w,
                    h: cfg.dim.h,
                };
                let rc = self.set_param_struct(wire_in0, ISF_PARAM_VDO_INFO, &mut info);
                if rc != HD_OK {
                    return rc;
                }
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_in0, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOPROC_PARAM_OUT => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdVideoprocOut>() };
                let mut max = IsfVdoMax {
                    max_frame: cfg.depth.min(15),
                    max_pxlfmt: 0,
                    max_w: 0,
                    max_h: 0,
                };
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_MAX, &mut max);
                if rc != HD_OK {
                    return rc;
                }
                let mut info = IsfVdoInfo {
                    dir: cfg.dir,
                    pxlfmt: cfg.pxlfmt,
                    w: cfg.dim.w,
                    h: cfg.dim.h,
                };
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_INFO, &mut info);
                if rc != HD_OK {
                    return rc;
                }
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_out, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOPROC_PARAM_IN_FRC => {
                let cfg = unsafe { &*val.cast::<HdVideoFrc>() };
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_in0, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOPROC_PARAM_OUT_FRC => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdVideoFrc>() };
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_out, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOPROC_PARAM_OUT_EX => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdVideoprocOutEx>() };
                let src_idx = (cfg.src_path & 0xff).saturating_sub(1);
                let mut src = [src_idx, 0u32];
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_SRC, &mut src);
                if rc != HD_OK {
                    return rc;
                }
                let mut max = IsfVdoMax {
                    max_frame: cfg.depth.min(15),
                    max_pxlfmt: 0,
                    max_w: 0,
                    max_h: 0,
                };
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_MAX, &mut max);
                if rc != HD_OK {
                    return rc;
                }
                let mut info = IsfVdoInfo {
                    dir: cfg.dir,
                    pxlfmt: cfg.pxlfmt,
                    w: cfg.dim.w,
                    h: cfg.dim.h,
                };
                let rc = self.set_param_struct(wire_out, ISF_PARAM_VDO_INFO, &mut info);
                if rc != HD_OK {
                    return rc;
                }
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_out, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOPROC_PARAM_IN_MASK_ATTR => {
                let Some((vid, rgn)) = hd_videoproc_mask_vid_rgn(path_id) else {
                    return HD_ERR_EINVAL;
                };
                if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
                    return HD_ERR_EINVAL;
                }
                let attr = unsafe { &*val.cast::<HdOsgMaskAttr>() };
                let mut req = VdsUserIoctl::set_mask_attr(VDS_PHASE_IME_MASK, rgn, vid, attr);
                self.transport.videosprite_ioctl(&mut req)
            }
            _ => -34,
        }
    }

    unsafe fn videoproc_get(
        &self,
        _path_id: HdPathId,
        _param_id: u32,
        _val: *mut c_void,
    ) -> HdResult {
        -34
    }

    fn videoproc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        let (Some(src), Some(dst)) = (
            hdal_path_to_wire_out(out_id),
            hdal_path_to_wire_in(dest_in_id),
        ) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, dst)
    }

    fn videoproc_unbind(&self, out_id: HdPathId) -> HdResult {
        let Some(src) = hdal_path_to_wire_out(out_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, ISF_PORT_UNBIND)
    }

    fn videoproc_start(&self, path_id: HdPathId) -> HdResult {
        if is_hd_videoproc_mask_port(path_id) {
            let Some((vid, rgn)) = hd_videoproc_mask_vid_rgn(path_id) else {
                return HD_ERR_EINVAL;
            };
            if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
                return HD_ERR_EINVAL;
            }
            let mut req = VdsUserIoctl::start(VDS_PHASE_IME_MASK, rgn, vid);
            return self.transport.videosprite_ioctl(&mut req);
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_START)
    }

    fn videoproc_stop(&self, path_id: HdPathId) -> HdResult {
        if is_hd_videoproc_mask_port(path_id) {
            let Some((vid, rgn)) = hd_videoproc_mask_vid_rgn(path_id) else {
                return HD_ERR_EINVAL;
            };
            if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
                return HD_ERR_EINVAL;
            }
            let mut req = VdsUserIoctl::stop(VDS_PHASE_IME_MASK, rgn, vid);
            return self.transport.videosprite_ioctl(&mut req);
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_STOP)
    }

    fn videoproc_pull_out_buf(
        &self,
        path_id: HdPathId,
        frame: &mut HdVideoFrame,
        wait_ms: i32,
    ) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let mut blob = IsfDataBlob::zeroed();
        let rc = self.transport.flow_data_ioctl(
            ISF_FLOW_IOC_PULL_DATA,
            wire_out,
            &mut blob,
            wait_ms as u32,
        );
        if rc != HD_OK {
            return rc;
        }
        match isf_data_to_video_frame(&blob) {
            Ok(converted) => {
                *frame = converted;
                HD_OK
            }
            Err(e) => {
                let mut rel = IsfDataBlob::for_videoproc_release(blob.blk);
                let _ = self.transport.flow_data_ioctl(
                    ISF_FLOW_IOC_RELEASE_DATA,
                    wire_out,
                    &mut rel,
                    0,
                );
                e
            }
        }
    }

    fn videoproc_release_out_buf(&self, path_id: HdPathId, frame: &HdVideoFrame) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let mut blob = IsfDataBlob::for_videoproc_release(frame.blk);
        self.transport
            .flow_data_ioctl(ISF_FLOW_IOC_RELEASE_DATA, wire_out, &mut blob, 0)
    }

    // -----------------------------------------------------------------------
    // `kflow_videoenc` (`unit_id = 0x10b`; `11` §5–§6)
    // -----------------------------------------------------------------------

    fn videoenc_init(&self) -> HdResult {
        let max_path = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .vdoenc_maxpath;
        self.unit_cmd(
            ISF_CMD_UNIT_INIT,
            isf_wire_path(ISF_UNIT_VIDEOENC, ISF_PORT_CTRL),
            max_path,
            0,
        )
    }

    fn videoenc_uninit(&self) -> HdResult {
        self.unit_cmd(
            ISF_CMD_UNIT_UNINIT,
            isf_wire_path(ISF_UNIT_VIDEOENC, ISF_PORT_CTRL),
            0,
            0,
        )
    }

    fn videoenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        if is_hdal_ctrl_path(out_id) {
            *path_id = out_id;
            return HD_OK;
        }
        let combined = combine_open_id(in_id, out_id);
        let Some(wire_out) = hdal_path_to_wire_out(combined) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_OPEN);
        if rc == HD_OK {
            self.state
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .vdoenc_ch
                .insert(wire_out, VideoEncChannelState::default());
            *path_id = combined;
        }
        rc
    }

    fn videoenc_close(&self, path_id: HdPathId) -> HdResult {
        if is_hdal_ctrl_path(path_id) {
            return HD_OK;
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let had_max_mem = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .vdoenc_ch
            .remove(&wire_out)
            .is_some_and(|ch| ch.path_cfg_configured);
        // `11` §5.2 [V]: release encoder max work buffer before CLOSE (`0xf004` `is_release = 1`).
        if had_max_mem {
            let mut rel = KflowVideoencPathConfig::release();
            let _ = self.set_param_struct(wire_out, VDOENC_PARAM_MAX_MEM, &mut rel);
        }
        self.set_state(wire_out, ISF_STATE_CMD_CLOSE)
    }

    unsafe fn videoenc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        unsafe { self.videoenc_set_mut(path_id, param_id, val.cast_mut()) }
    }

    unsafe fn videoenc_set_mut(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *mut c_void,
    ) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let (Some(wire_out), Some(wire_in)) = (
            hdal_path_to_wire_out(path_id),
            hdal_path_to_wire_in(path_id),
        ) else {
            return HD_ERR_EINVAL;
        };

        match param_id {
            HD_VIDEOENC_PARAM_PATH_CONFIG => {
                let cfg = unsafe { &*val.cast::<HdVideoencPathConfig>() };
                let unit_codec = videoenc_codec_hdal2unit(cfg.codec_type);
                if unit_codec == 0xffff_ffff {
                    return HD_ERR_FAIL;
                }
                let rc = self.set_param_scalar(wire_out, VDOENC_PARAM_CODEC, unit_codec);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(wire_out, VDOENC_PARAM_ENC_BUF_MS, cfg.enc_buf_ms);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(wire_out, VDOENC_PARAM_ISP_ID, cfg.isp_id);
                if rc != HD_OK {
                    return rc;
                }
                let mut wire_cfg = KflowVideoencPathConfig {
                    codec: unit_codec,
                    max_w: cfg.max_dim.w,
                    max_h: cfg.max_dim.h,
                    max_byterate: cfg.max_bitrate >> 3,
                    enc_buf_ms: cfg.enc_buf_ms,
                    rec_format: VDOENC_REC_FORMAT_LIVEVIEW,
                    svc_layer: videoenc_svc_hdal2unit(cfg.svc_layer),
                    ltr: cfg.ltr,
                    rotate: cfg.rotate,
                    source_output: cfg.source_output,
                    is_release: 0,
                    out_snapshot_size: 0,
                    out_codec_size: 0,
                    out_enc_buf_size: 0,
                    colmv_en: 1,
                    comm_recfrm_en: 0,
                    fit_work_memory: 0,
                    quality_base_mode_en: 0,
                    comm_srcout_en: 0,
                };
                let rc = self.set_param_struct(wire_out, VDOENC_PARAM_MAX_MEM, &mut wire_cfg);
                if rc != HD_OK {
                    return rc;
                }
                let mut in_max = IsfVdoMax {
                    max_frame: 2,
                    max_pxlfmt: 0,
                    max_w: 0,
                    max_h: 0,
                };
                let rc = self.set_param_struct(wire_in, ISF_PARAM_VDO_MAX, &mut in_max);
                if rc != HD_OK {
                    return rc;
                }
                let mut ddr = 0u32;
                let rc = self.set_param_struct(wire_out, ISF_PARAM_DDR_ID, &mut ddr);
                if rc == HD_OK {
                    let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    let ch = st.vdoenc_ch.entry(wire_out).or_default();
                    ch.path_cfg_configured = true;
                    ch.codec_type = cfg.codec_type;
                    ch.path_source_output = cfg.source_output;
                    ch.max_dim = cfg.max_dim;
                }
                rc
            }
            HD_VIDEOENC_PARAM_IN => {
                let cfg = unsafe { &*val.cast::<HdVideoencIn>() };
                let mut info = IsfVdoInfo {
                    dir: cfg.dir,
                    pxlfmt: cfg.pxl_fmt,
                    w: cfg.dim.w,
                    h: cfg.dim.h,
                };
                let rc = self.set_param_struct(wire_in, ISF_PARAM_VDO_INFO, &mut info);
                if rc != HD_OK {
                    return rc;
                }
                let mut fps = IsfVdoFps { frc: cfg.frc };
                let rc = self.set_param_struct(wire_in, ISF_PARAM_VDO_FPS, &mut fps);
                if rc == HD_OK {
                    let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    st.vdoenc_ch.entry(wire_out).or_default().in_dim = cfg.dim;
                }
                rc
            }
            HD_VIDEOENC_PARAM_IN_FRC => {
                let cfg = unsafe { &*val.cast::<HdVideoFrc>() };
                let mut fps = IsfVdoFps { frc: cfg.frc };
                self.set_param_struct(wire_in, ISF_PARAM_VDO_FPS, &mut fps)
            }
            HD_VIDEOENC_PARAM_OUT_ENC_PARAM | HD_VIDEOENC_PARAM_OUT_ENC_PARAM2 => {
                let codec_type = unsafe { *val.cast::<u32>() };
                match codec_type {
                    HD_CODEC_TYPE_H264 | HD_CODEC_TYPE_H265 => {
                        let cfg = unsafe { &*val.cast::<HdVideoencOutH26x>() };
                        let already_started = self
                            .state
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .vdoenc_ch
                            .get(&wire_out)
                            .is_some_and(|ch| ch.started);
                        if already_started {
                            // Live GOP update on a running encoder (`11` §5.1 `[V]`: `0xf04e`).
                            let rc = self.set_param_scalar(
                                wire_out,
                                VDOENC_PARAM_GOP_ONSTART,
                                cfg.gop_num,
                            );
                            if rc == HD_OK {
                                let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                                let ch = st.vdoenc_ch.entry(wire_out).or_default();
                                ch.gop_num = cfg.gop_num;
                            }
                            return rc;
                        }
                        let unit_codec = videoenc_codec_hdal2unit(cfg.codec_type);
                        let unit_profile = videoenc_profile_hdal2unit(cfg.profile);
                        let unit_entropy = videoenc_entropy_hdal2unit(cfg.entropy_mode);
                        let unit_svc = videoenc_svc_hdal2unit(cfg.svc_layer);
                        if unit_codec == 0xffff_ffff
                            || unit_profile == 0xffff_ffff
                            || unit_entropy == 0xffff_ffff
                            || unit_svc == 0xffff_ffff
                        {
                            return HD_ERR_EINVAL;
                        }
                        let mut ltr = KflowVideoencLtr {
                            ltr_interval: cfg.ltr_interval,
                            ltr_pre_ref: cfg.ltr_pre_ref,
                        };
                        let rc = self.set_param_struct(wire_out, VDOENC_PARAM_LTR, &mut ltr);
                        if rc != HD_OK {
                            return rc;
                        }
                        let mut batch = [
                            IsfParamPair {
                                param_id: VDOENC_PARAM_CODEC,
                                value: unit_codec,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_PROFILE,
                                value: unit_profile,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_GOP_TYPE,
                                value: 0,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_GOP_NUM,
                                value: cfg.gop_num,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_REC_FORMAT,
                                value: VDOENC_REC_FORMAT_LIVEVIEW,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_MIN_I_RATIO,
                                value: 150,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_MIN_P_RATIO,
                                value: 100,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_SVC_LAYER,
                                value: unit_svc,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_MULTI_TEMP_LAYER,
                                value: 1,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_ALLOC_SNAPSHOT_BUF,
                                value: cfg.source_output,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_LEVEL_IDC,
                                value: cfg.level_idc,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_ENTROPY,
                                value: unit_entropy,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_GRAY_EN,
                                value: cfg.gray_en,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_COLMV_EN,
                                value: 1,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_TIMER_TRIG_COMP,
                                value: 1,
                            },
                        ];
                        let rc = self.set_param_batch(wire_out, &mut batch);
                        if rc == HD_OK {
                            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                            let ch = st.vdoenc_ch.entry(wire_out).or_default();
                            ch.codec_type = cfg.codec_type;
                            ch.gop_num = cfg.gop_num;
                            ch.out_source_output = cfg.source_output;
                        }
                        rc
                    }
                    HD_CODEC_TYPE_JPEG => {
                        let cfg = unsafe { &*val.cast::<HdVideoencOutJpeg>() };
                        let mut batch = [
                            IsfParamPair {
                                param_id: VDOENC_PARAM_CODEC,
                                value: 1,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_JPG_QUALITY,
                                value: cfg.image_quality,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_JPG_RESTART_INTERVAL,
                                value: cfg.retstart_interval,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_JPG_BITRATE,
                                value: cfg.bitrate,
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_JPG_FRAMERATE,
                                value: if cfg.frame_rate_base == 0 {
                                    0
                                } else {
                                    fps_to_milli(cfg.frame_rate_base, cfg.frame_rate_incr)
                                },
                            },
                            IsfParamPair {
                                param_id: VDOENC_PARAM_JPG_VBR_MODE,
                                value: 0,
                            },
                        ];
                        let rc = self.set_param_batch(wire_out, &mut batch);
                        if rc == HD_OK {
                            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                            st.vdoenc_ch.entry(wire_out).or_default().codec_type =
                                HD_CODEC_TYPE_JPEG;
                        }
                        rc
                    }
                    _ => HD_ERR_FAIL,
                }
            }
            HD_VIDEOENC_PARAM_OUT_RATE_CONTROL | HD_VIDEOENC_PARAM_OUT_RATE_CONTROL2 => {
                let rc_mode = unsafe { *val.cast::<u32>() };
                let gop = self
                    .state
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .vdoenc_ch
                    .get(&wire_out)
                    .map_or(0, |c| c.gop_num);
                match rc_mode {
                    HD_RC_MODE_CBR => {
                        let cfg = unsafe { &*val.cast::<HdH26xEncRcCbr>() };
                        let mut wire = KflowVideoencRcCbr {
                            enable: 1,
                            static_time: cfg.static_time,
                            byte_rate: cfg.bitrate >> 3,
                            frame_rate: fps_to_milli(cfg.frame_rate_base, cfg.frame_rate_incr),
                            gop,
                            init_i_qp: u32::from(cfg.init_i_qp),
                            // `11` §5.3 [V]: min precedes max on wire (swapped vs userspace!).
                            min_i_qp: u32::from(cfg.min_i_qp),
                            max_i_qp: u32::from(cfg.max_i_qp),
                            init_p_qp: u32::from(cfg.init_p_qp),
                            min_p_qp: u32::from(cfg.min_p_qp),
                            max_p_qp: u32::from(cfg.max_p_qp),
                            ip_weight: cfg.ip_weight,
                            key_p_period: cfg.key_p_period,
                            kp_weight: cfg.kp_weight,
                            p2_weight: cfg.p2_weight,
                            p3_weight: cfg.p3_weight,
                            lt_weight: cfg.lt_weight,
                            motion_aq_str: cfg.motion_aq_str,
                            max_frame_size: cfg.max_frame_size,
                            reserved: 0,
                        };
                        self.set_param_struct(wire_out, VDOENC_PARAM_CBR, &mut wire)
                    }
                    HD_RC_MODE_VBR => {
                        let cfg = unsafe { &*val.cast::<HdH26xEncRcVbr>() };
                        let mut wire = KflowVideoencRcVbr {
                            enable: 1,
                            static_time: cfg.static_time,
                            byte_rate: cfg.bitrate >> 3,
                            frame_rate: fps_to_milli(cfg.frame_rate_base, cfg.frame_rate_incr),
                            gop,
                            init_i_qp: u32::from(cfg.init_i_qp),
                            min_i_qp: u32::from(cfg.min_i_qp),
                            max_i_qp: u32::from(cfg.max_i_qp),
                            init_p_qp: u32::from(cfg.init_p_qp),
                            min_p_qp: u32::from(cfg.min_p_qp),
                            max_p_qp: u32::from(cfg.max_p_qp),
                            ip_weight: cfg.ip_weight,
                            change_pos: cfg.change_pos,
                            key_p_period: cfg.key_p_period,
                            kp_weight: cfg.kp_weight,
                            p2_weight: cfg.p2_weight,
                            p3_weight: cfg.p3_weight,
                            lt_weight: cfg.lt_weight,
                            motion_aq_str: cfg.motion_aq_str,
                            max_frame_size: cfg.max_frame_size,
                            reserved: [0; 2],
                        };
                        self.set_param_struct(wire_out, VDOENC_PARAM_VBR, &mut wire)
                    }
                    HD_RC_MODE_FIXQP => {
                        let cfg = unsafe { &*val.cast::<HdH26xEncRcFixQp>() };
                        let mut wire = KflowVideoencRcFixQp {
                            enable: 1,
                            fix_i_qp: u32::from(cfg.fix_i_qp),
                            fix_p_qp: u32::from(cfg.fix_p_qp),
                            frame_rate: fps_to_milli(cfg.frame_rate_base, cfg.frame_rate_incr),
                        };
                        self.set_param_struct(wire_out, VDOENC_PARAM_FIXQP, &mut wire)
                    }
                    _ => HD_ERR_EINVAL,
                }
            }
            HD_VIDEOENC_PARAM_FUNC_CONFIG => {
                let cfg = unsafe { &*val.cast::<HdVideoencFuncConfig>() };
                let mut ddr = cfg.ddr_id;
                let rc = self.set_param_struct(wire_out, ISF_PARAM_DDR_ID, &mut ddr);
                if rc != HD_OK {
                    return rc;
                }
                let mut in_max = IsfVdoMax {
                    max_frame: if (cfg.in_func & 0x6) != 0 { 1 } else { 2 },
                    max_pxlfmt: 0,
                    max_w: 0,
                    max_h: 0,
                };
                let rc = self.set_param_struct(wire_in, ISF_PARAM_VDO_MAX, &mut in_max);
                if rc != HD_OK {
                    return rc;
                }
                self.set_param_scalar(wire_out, VDOENC_PARAM_FUNC, (cfg.in_func & 7) >> 1)
            }
            HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME => {
                let req = unsafe { &*val.cast::<HdH26xEncRequestIframe>() };
                self.set_param_scalar(wire_out, VDOENC_PARAM_RESET_IFRAME, req.enable)
            }
            HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT => {
                let snap = unsafe { &mut *val.cast::<HdH26xEncTrigSnapshot>() };
                // Enforce exact `libhdal.so` preconditions (`05` §4 [V]).
                let (started, codec_type, path_src_out, out_src_out, dim) = {
                    let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    match st.vdoenc_ch.get(&wire_out) {
                        Some(ch) => {
                            let dim = if ch.in_dim.w > 0 && ch.in_dim.h > 0 {
                                ch.in_dim
                            } else {
                                ch.max_dim
                            };
                            (
                                ch.started,
                                ch.codec_type,
                                ch.path_source_output,
                                ch.out_source_output,
                                dim,
                            )
                        }
                        None => return HD_ERR_NOT_OPEN,
                    }
                };
                if !started {
                    snap.size = 0;
                    return HD_ERR_NOT_START;
                }
                if codec_type != HD_CODEC_TYPE_H264 && codec_type != HD_CODEC_TYPE_H265 {
                    snap.size = 0;
                    return HD_ERR_FAIL;
                }
                if path_src_out != 1 {
                    snap.size = 0;
                    return -51;
                }
                if out_src_out != 1 {
                    snap.size = 0;
                    return -99;
                }
                if snap.phy_addr == 0 {
                    snap.size = 0;
                    return -37;
                }
                let min_size = hd_videoenc_min_snapshot_buf_size(dim.w, dim.h);
                if snap.size < min_size {
                    snap.size = 0;
                    return -34;
                }
                if snap.image_quality == 0 || snap.image_quality > 100 {
                    snap.size = 0;
                    return -35;
                }

                let mut wire = KflowVideoencTrigSnapshot {
                    phy_addr: snap.phy_addr,
                    size: snap.size,
                    image_quality: snap.image_quality,
                    timeout_or_reserved: 0xffff_ffff,
                    ts_or_meta_lo: 0,
                    ts_or_meta_hi: 0,
                };
                let rc = self.set_param_struct(wire_out, VDOENC_PARAM_TRIG_SNAPSHOT, &mut wire);
                if rc != HD_OK {
                    snap.size = 0;
                    return rc;
                }
                // `05` §4 & `11` §5.9 [V]: read back scalar `0xf032` for encoded JPEG length.
                match self.get_param_scalar(wire_out, VDOENC_PARAM_TRIG_SNAPSHOT) {
                    Ok(written) => {
                        snap.size = written;
                        HD_OK
                    }
                    Err(e) => {
                        snap.size = 0;
                        e
                    }
                }
            }
            _ => -34,
        }
    }

    unsafe fn videoenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        match param_id {
            HD_VIDEOENC_PARAM_BUFINFO => {
                let started = self
                    .state
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .vdoenc_ch
                    .get(&wire_out)
                    .is_some_and(|ch| ch.started);
                if !started {
                    return HD_ERR_NOT_START;
                }
                let phy_addr = match self.get_param_scalar(wire_out, VDOENC_PARAM_BUFINFO_PHY_ADDR)
                {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                let buf_size = match self.get_param_scalar(wire_out, VDOENC_PARAM_BUFINFO_BUF_SIZE)
                {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                unsafe {
                    *val.cast::<HdVideoencBufInfo>() = HdVideoencBufInfo { phy_addr, buf_size };
                }
                HD_OK
            }
            _ => -34,
        }
    }

    fn videoenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        let (Some(src), Some(dst)) = (
            hdal_path_to_wire_out(out_id),
            hdal_path_to_wire_in(dest_in_id),
        ) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, dst)
    }

    fn videoenc_unbind(&self, out_id: HdPathId) -> HdResult {
        let Some(src) = hdal_path_to_wire_out(out_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, ISF_PORT_UNBIND)
    }

    fn videoenc_start(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_START);
        if rc == HD_OK {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            st.vdoenc_ch.entry(wire_out).or_default().started = true;
        }
        rc
    }

    fn videoenc_stop(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_STOP);
        if rc == HD_OK {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(ch) = st.vdoenc_ch.get_mut(&wire_out) {
                ch.started = false;
            }
        }
        rc
    }

    fn videoenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdVideoencBs,
        wait_ms: i32,
    ) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let mut blob = IsfDataBlob::zeroed();
        let rc = self.transport.flow_data_ioctl(
            ISF_FLOW_IOC_PULL_DATA,
            wire_out,
            &mut blob,
            wait_ms as u32,
        );
        if rc != HD_OK {
            return rc;
        }
        match isf_data_to_videoenc_bs(&blob) {
            Ok(converted) => {
                *bs = converted;
                HD_OK
            }
            Err(e) => {
                // Release the pulled kernel block if conversion fails so it never leaks.
                let mut rel = IsfDataBlob::for_vdoenc_release(blob.blk);
                let _ = self.transport.flow_data_ioctl(
                    ISF_FLOW_IOC_RELEASE_DATA,
                    wire_out,
                    &mut rel,
                    0,
                );
                e
            }
        }
    }

    fn videoenc_release_out_buf(&self, path_id: HdPathId, bs: &HdVideoencBs) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let mut blob = IsfDataBlob::for_vdoenc_release(bs.blk);
        self.transport
            .flow_data_ioctl(ISF_FLOW_IOC_RELEASE_DATA, wire_out, &mut blob, 0)
    }

    // -----------------------------------------------------------------------
    // Direct Audio (`kflow_audiocap` `0x12b` & `kflow_audioenc` `0x12f`; `07` §3, `11` §8 `[V]`)
    // -----------------------------------------------------------------------

    fn audiocap_init(&self) -> HdResult {
        let max_path = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .adocap_maxpath;
        // `11` §8.1 [V]: `{ cmd: 1, path_id: 0x012bffff, p1: 2, p2: 0 }`.
        self.unit_cmd(
            ISF_CMD_UNIT_INIT,
            isf_wire_path(ISF_UNIT_AUDIOCAP_BASE, ISF_PORT_CTRL),
            max_path,
            0,
        )
    }

    fn audiocap_uninit(&self) -> HdResult {
        self.unit_cmd(
            ISF_CMD_UNIT_UNINIT,
            isf_wire_path(ISF_UNIT_AUDIOCAP_BASE, ISF_PORT_CTRL),
            0,
            0,
        )
    }

    fn audiocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        if is_hdal_ctrl_path(out_id) {
            if hdal_path_to_wire_ctrl(out_id).is_none() {
                return HD_ERR_EINVAL;
            }
            *path_id = out_id;
            return HD_OK;
        }
        let combined = combine_open_id(in_id, out_id);
        let Some(wire_out) = hdal_path_to_wire_out(combined) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_OPEN);
        if rc == HD_OK {
            *path_id = combined;
        }
        rc
    }

    fn audiocap_close(&self, path_id: HdPathId) -> HdResult {
        if is_hdal_ctrl_path(path_id) {
            return HD_OK;
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_CLOSE)
    }

    unsafe fn audiocap_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_ctrl) = hdal_path_to_wire_ctrl(path_id) else {
            return HD_ERR_EINVAL;
        };
        let unit_base = wire_ctrl & 0xffff_0000;
        let wire_in0 = unit_base | ISF_PORT_IN_BASE;
        let wire_out0 = unit_base;

        match param_id {
            HD_AUDIOCAP_PARAM_DEV_CONFIG => {
                if !is_hdal_ctrl_path(path_id) {
                    return -34;
                }
                let cfg = unsafe { &*val.cast::<HdAudiocapDevConfig>() };
                let ch_cnt = if cfg.in_max_mode == 1 { 1 } else { 2 };
                let mut in_max = IsfAudMaxFrame {
                    frame_num: cfg.frame_num_max,
                    bit_per_sample: cfg.in_max_sample_bit,
                    channel_count: ch_cnt,
                    sample_per_second: cfg.in_max_sample_rate,
                };
                let rc = self.set_param_struct(wire_in0, ISF_PARAM_AUD_MAX_FRAME, &mut in_max);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(
                    wire_ctrl,
                    AUDCAP_PARAM_FRAME_SAMPLE_MAX,
                    cfg.in_max_frame_sample,
                );
                if rc != HD_OK {
                    return rc;
                }
                let rc =
                    self.set_param_scalar(wire_in0, AUDCAP_PARAM_FRAME_NUM_MAX, cfg.frame_num_max);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(
                    wire_in0,
                    AUDCAP_PARAM_DUAL_MONO,
                    u32::from(cfg.in_max_mode == 3),
                );
                if rc != HD_OK {
                    return rc;
                }
                let mut aec = cfg.aec_max;
                let rc = self.set_param_struct(wire_out0, AUDCAP_PARAM_AEC_MAX, &mut aec);
                if rc != HD_OK {
                    return rc;
                }
                let mut anr = cfg.anr_max;
                let rc = self.set_param_struct(wire_out0, AUDCAP_PARAM_OUT_ANR, &mut anr);
                if rc != HD_OK {
                    return rc;
                }
                let mut out_max = IsfAudMaxFrame {
                    frame_num: cfg.frame_num_max,
                    bit_per_sample: cfg.in_max_sample_bit,
                    channel_count: ch_cnt,
                    sample_per_second: cfg.out_max_sample_rate,
                };
                self.set_param_struct(wire_out0, ISF_PARAM_AUD_MAX_FRAME, &mut out_max)
            }
            HD_AUDIOCAP_PARAM_DRV_CONFIG => {
                if !is_hdal_ctrl_path(path_id) {
                    return -34;
                }
                let cfg = unsafe { &*val.cast::<HdAudiocapDrvConfig>() };
                self.set_param_scalar(wire_in0, AUDCAP_PARAM_MONO_SEL, u32::from(cfg.mono != 0))
            }
            HD_AUDIOCAP_PARAM_IN => {
                let cfg = unsafe { &*val.cast::<HdAudiocapIn>() };
                let ch_cnt = if cfg.mode == 1 { 1 } else { 2 };
                let mut sr = IsfAudFps {
                    sample_rate: cfg.sample_rate,
                };
                let rc = self.set_param_struct(wire_in0, ISF_PARAM_AUD_FPS, &mut sr);
                if rc != HD_OK {
                    return rc;
                }
                let mut frame = IsfAudFrame {
                    bit_per_sample: cfg.sample_bit,
                    channel_count: ch_cnt,
                    reserved: 0,
                };
                let rc = self.set_param_struct(wire_in0, ISF_PARAM_AUD_FRAME, &mut frame);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(
                    wire_in0,
                    AUDCAP_PARAM_DUAL_MONO,
                    u32::from(cfg.mode == 3),
                );
                if rc != HD_OK {
                    return rc;
                }
                self.set_param_scalar(wire_ctrl, AUDCAP_PARAM_FRAME_SAMPLE, cfg.frame_sample)
            }
            HD_AUDIOCAP_PARAM_OUT => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let cfg = unsafe { &*val.cast::<HdAudiocapOut>() };
                let mut sr = IsfAudFps {
                    sample_rate: cfg.sample_rate,
                };
                self.set_param_struct(wire_out, ISF_PARAM_AUD_FPS, &mut sr)
            }
            HD_AUDIOCAP_PARAM_OUT_AEC => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let mut cfg = unsafe { *val.cast::<HdAudiocapOutAec>() };
                self.set_param_struct(wire_out, AUDCAP_PARAM_OUT_AEC, &mut cfg)
            }
            HD_AUDIOCAP_PARAM_OUT_ANR => {
                let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
                    return HD_ERR_EINVAL;
                };
                let mut cfg = unsafe { *val.cast::<HdAudiocapOutAnr>() };
                self.set_param_struct(wire_out, AUDCAP_PARAM_OUT_ANR, &mut cfg)
            }
            HD_AUDIOCAP_PARAM_VOLUME => {
                if !is_hdal_ctrl_path(path_id) {
                    return -34;
                }
                let cfg = unsafe { &*val.cast::<HdAudiocapVolume>() };
                self.set_param_scalar(wire_ctrl, AUDCAP_PARAM_VOLUME, cfg.volume)
            }
            _ => -34,
        }
    }

    unsafe fn audiocap_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_ctrl) = hdal_path_to_wire_ctrl(path_id) else {
            return HD_ERR_EINVAL;
        };
        match param_id {
            HD_AUDIOCAP_PARAM_BUFINFO => {
                let phy_addr = match self.get_param_scalar(wire_ctrl, AUDCAP_PARAM_BUFINFO_PHY_ADDR)
                {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                let buf_size = match self.get_param_scalar(wire_ctrl, AUDCAP_PARAM_BUFINFO_BUF_SIZE)
                {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                unsafe {
                    *val.cast::<HdAudiocapBufInfo>() = HdAudiocapBufInfo { phy_addr, buf_size };
                }
                HD_OK
            }
            _ => -34,
        }
    }

    fn audiocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        let (Some(src), Some(dst)) = (
            hdal_path_to_wire_out(out_id),
            hdal_path_to_wire_in(dest_in_id),
        ) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, dst)
    }

    fn audiocap_unbind(&self, out_id: HdPathId) -> HdResult {
        let Some(src) = hdal_path_to_wire_out(out_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, ISF_PORT_UNBIND)
    }

    fn audiocap_start(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_START)
    }

    fn audiocap_stop(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_state(wire_out, ISF_STATE_CMD_STOP)
    }

    fn audiocap_pull_out_buf(
        &self,
        _path_id: HdPathId,
        _frame: &mut HdAudioFrame,
        _wait_ms: i32,
    ) -> HdResult {
        HD_ERR_FAIL
    }

    fn audiocap_release_out_buf(&self, _path_id: HdPathId, _frame: &HdAudioFrame) -> HdResult {
        HD_ERR_FAIL
    }

    fn audioenc_init(&self) -> HdResult {
        let max_path = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .adoenc_maxpath;
        // `11` §8.1 [V]: `{ cmd: 1, path_id: 0x012fffff, p1: 4, p2: 0 }`.
        self.unit_cmd(
            ISF_CMD_UNIT_INIT,
            isf_wire_path(ISF_UNIT_AUDIOENC, ISF_PORT_CTRL),
            max_path,
            0,
        )
    }

    fn audioenc_uninit(&self) -> HdResult {
        self.unit_cmd(
            ISF_CMD_UNIT_UNINIT,
            isf_wire_path(ISF_UNIT_AUDIOENC, ISF_PORT_CTRL),
            0,
            0,
        )
    }

    fn audioenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        if is_hdal_ctrl_path(out_id) {
            *path_id = out_id;
            return HD_OK;
        }
        let combined = combine_open_id(in_id, out_id);
        let Some(wire_out) = hdal_path_to_wire_out(combined) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_OPEN);
        if rc == HD_OK {
            self.state
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .adoenc_ch
                .insert(wire_out, AudioEncChannelState::default());
            *path_id = combined;
        }
        rc
    }

    fn audioenc_close(&self, path_id: HdPathId) -> HdResult {
        if is_hdal_ctrl_path(path_id) {
            return HD_OK;
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let had_max_mem = self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .adoenc_ch
            .remove(&wire_out)
            .is_some_and(|ch| ch.max_mem_configured);
        // `11` §8.2 [V]: release audioenc max memory (`0xf008` 28 B `b_release = 1`) before CLOSE.
        if had_max_mem {
            let mut rel = KflowAudioencMaxMem::release();
            let _ = self.set_param_struct(wire_out, AUDENC_PARAM_MAX_MEM, &mut rel);
        }
        self.set_state(wire_out, ISF_STATE_CMD_CLOSE)
    }

    unsafe fn audioenc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let (Some(wire_out), Some(wire_in)) = (
            hdal_path_to_wire_out(path_id),
            hdal_path_to_wire_in(path_id),
        ) else {
            return HD_ERR_EINVAL;
        };

        match param_id {
            HD_AUDIOENC_PARAM_PATH_CONFIG | HD_AUDIOENC_PARAM_PATH_CONFIG2 => {
                let (codec, sr, bit, mode, buf_ms) = if param_id == HD_AUDIOENC_PARAM_PATH_CONFIG2 {
                    let c = unsafe { &*val.cast::<HdAudioencPathConfig2>() };
                    (c.codec_type, c.sample_rate, c.sample_bit, c.mode, c.buf_ms)
                } else {
                    let c = unsafe { &*val.cast::<HdAudioencPathConfig>() };
                    (c.codec_type, c.sample_rate, c.sample_bit, c.mode, 0)
                };
                if !matches!(
                    codec,
                    HD_AUDIO_CODEC_PCM
                        | HD_AUDIO_CODEC_AAC
                        | HD_AUDIO_CODEC_ULAW
                        | HD_AUDIO_CODEC_ALAW
                ) {
                    return HD_ERR_FAIL;
                }
                {
                    let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(ch) = st.adoenc_ch.get(&wire_out)
                        && ch.started
                        && ch.codec_type != 0
                        && ch.codec_type != codec
                    {
                        return HD_ERR_NOT_ALLOW;
                    }
                }
                let rc = self.set_param_scalar(wire_out, AUDENC_PARAM_CODEC, codec);
                if rc != HD_OK {
                    return rc;
                }
                let rc = self.set_param_scalar(wire_out, AUDENC_PARAM_ENC_BUF_MS, buf_ms);
                if rc != HD_OK {
                    return rc;
                }
                let ch_cnt = if mode == 1 { 1 } else { 2 };
                // `11` §8.2 [V]: 28-byte `0xf008` `MAX_MEM` struct on OUT port (`0x012f_0000 | ch`).
                let mut max_mem = KflowAudioencMaxMem {
                    codec_type: codec,
                    rec_format: 7,
                    channel_cnt: ch_cnt,
                    sample_rate: sr,
                    bit_width: bit,
                    b_release: 0,
                    max_mem_size: 0,
                };
                let rc = self.set_param_struct(wire_out, AUDENC_PARAM_MAX_MEM, &mut max_mem);
                if rc == HD_OK {
                    let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    let ch = st.adoenc_ch.entry(wire_out).or_default();
                    ch.max_mem_configured = true;
                    ch.codec_type = codec;
                }
                rc
            }
            HD_AUDIOENC_PARAM_IN => {
                let cfg = unsafe { &*val.cast::<HdAudioencIn>() };
                let ch_cnt = if cfg.mode == 1 { 1 } else { 2 };
                let mut batch = [
                    IsfParamPair {
                        param_id: AUDENC_PARAM_SAMPLE_RATE,
                        value: cfg.sample_rate,
                    },
                    IsfParamPair {
                        param_id: AUDENC_PARAM_CHANNELS,
                        value: ch_cnt,
                    },
                    IsfParamPair {
                        param_id: AUDENC_PARAM_SAMPLE_BIT,
                        value: cfg.sample_bit,
                    },
                ];
                self.set_param_batch(wire_in, &mut batch)
            }
            HD_AUDIOENC_PARAM_OUT => {
                let cfg = unsafe { &*val.cast::<HdAudioencOut>() };
                if !matches!(
                    cfg.codec_type,
                    HD_AUDIO_CODEC_PCM
                        | HD_AUDIO_CODEC_AAC
                        | HD_AUDIO_CODEC_ULAW
                        | HD_AUDIO_CODEC_ALAW
                ) {
                    return HD_ERR_FAIL;
                }
                {
                    let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(ch) = st.adoenc_ch.get(&wire_out)
                        && ch.started
                        && ch.codec_type != 0
                        && ch.codec_type != cfg.codec_type
                    {
                        return HD_ERR_NOT_ALLOW;
                    }
                }
                // `11` §8.2 [V]: `0xff00` is 1 for PCM, 2 for compressed codecs (AAC/ULAW/ALAW).
                let pull_mode = if cfg.codec_type == HD_AUDIO_CODEC_PCM {
                    1
                } else {
                    2
                };
                let mut batch = [
                    IsfParamPair {
                        param_id: AUDENC_PARAM_CODEC,
                        value: cfg.codec_type,
                    },
                    IsfParamPair {
                        param_id: AUDENC_PARAM_AAC_ADTS,
                        value: cfg.aac_adts,
                    },
                    IsfParamPair {
                        param_id: AUDENC_PARAM_REC_FORMAT,
                        value: 7,
                    },
                    IsfParamPair {
                        param_id: AUDENC_PARAM_PULL_QUEUE_MODE,
                        value: pull_mode,
                    },
                ];
                let rc = self.set_param_batch(wire_out, &mut batch);
                if rc == HD_OK {
                    let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    st.adoenc_ch.entry(wire_out).or_default().codec_type = cfg.codec_type;
                }
                rc
            }
            _ => -34,
        }
    }

    unsafe fn audioenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        if val.is_null() {
            return -37;
        }
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        match param_id {
            HD_AUDIOENC_PARAM_BUFINFO => {
                let started = self
                    .state
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .adoenc_ch
                    .get(&wire_out)
                    .is_some_and(|ch| ch.started);
                if !started {
                    return HD_ERR_NOT_START;
                }
                let phy_addr = match self.get_param_scalar(wire_out, AUDENC_PARAM_BUFINFO_PHY_ADDR)
                {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                let buf_size = match self.get_param_scalar(wire_out, AUDENC_PARAM_BUFINFO_BUF_SIZE)
                {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                unsafe {
                    *val.cast::<HdAudioencBufInfo>() = HdAudioencBufInfo { phy_addr, buf_size };
                }
                HD_OK
            }
            _ => -34,
        }
    }

    fn audioenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        let (Some(src), Some(dst)) = (
            hdal_path_to_wire_out(out_id),
            hdal_path_to_wire_in(dest_in_id),
        ) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, dst)
    }

    fn audioenc_unbind(&self, out_id: HdPathId) -> HdResult {
        let Some(src) = hdal_path_to_wire_out(out_id) else {
            return HD_ERR_EINVAL;
        };
        self.set_bind(src, ISF_PORT_UNBIND)
    }

    fn audioenc_start(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_START);
        if rc == HD_OK {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            st.adoenc_ch.entry(wire_out).or_default().started = true;
        }
        rc
    }

    fn audioenc_stop(&self, path_id: HdPathId) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let rc = self.set_state(wire_out, ISF_STATE_CMD_STOP);
        if rc == HD_OK {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(ch) = st.adoenc_ch.get_mut(&wire_out) {
                ch.started = false;
            }
        }
        rc
    }

    fn audioenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdAudioBs,
        wait_ms: i32,
    ) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let mut blob = IsfDataBlob::zeroed();
        let rc = self.transport.flow_data_ioctl(
            ISF_FLOW_IOC_PULL_DATA,
            wire_out,
            &mut blob,
            wait_ms as u32,
        );
        if rc != HD_OK {
            return rc;
        }
        match isf_data_to_audioenc_bs(&blob) {
            Ok(converted) => {
                *bs = converted;
                HD_OK
            }
            Err(e) => {
                let mut rel = IsfDataBlob::for_audioenc_release(audioenc_hdata_to_blk(blob.blk));
                let _ = self.transport.flow_data_ioctl(
                    ISF_FLOW_IOC_RELEASE_DATA,
                    wire_out,
                    &mut rel,
                    0,
                );
                e
            }
        }
    }

    fn audioenc_release_out_buf(&self, path_id: HdPathId, bs: &HdAudioBs) -> HdResult {
        let Some(wire_out) = hdal_path_to_wire_out(path_id) else {
            return HD_ERR_EINVAL;
        };
        let mut blob = IsfDataBlob::for_audioenc_release(bs.blk);
        self.transport
            .flow_data_ioctl(ISF_FLOW_IOC_RELEASE_DATA, wire_out, &mut blob, 0)
    }
}

// ---------------------------------------------------------------------------
// Deterministic MockKernelTransport for host unit tests
// ---------------------------------------------------------------------------

/// Target kernel character device for a recorded [`KernelIoctlRecord`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KernelDev {
    IsfFlow,
    Nvtmpp,
    VideoSprite,
}

/// Recorded raw wire ioctl captured by [`MockKernelTransport`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KernelIoctlRecord {
    pub dev: KernelDev,
    pub cmd: u32,
    pub path_id: u32,
    pub param_id: u32,
    pub payload: Vec<u8>,
}

struct MockRingBacking {
    phy_addr: u32,
    buf: Box<[u8]>,
    write_cursor: usize,
    mapped: bool,
}

struct MockKernelState {
    flow_open: bool,
    nvtmpp_open: bool,
    vds_open: bool,
    vds_cfg_max_done: bool,
    vds_masks: HashMap<(u32, u32), (VdsUserIoctl, bool)>,
    records: Vec<KernelIoctlRecord>,
    port_states: HashMap<u32, u32>,
    binds: HashMap<u32, u32>,
    rings: HashMap<u32, MockRingBacking>,
    user_blocks: HashMap<u32, MockRingBacking>,
    next_phy: u32,
    next_blk: u32,
    pull_queues: HashMap<u32, std::collections::VecDeque<IsfDataBlob>>,
    held_blks: HashMap<u32, u32>,
    last_snap_size: HashMap<u32, u32>,
    audenc_max_mem_armed: HashMap<u32, bool>,
    cache_sync_count: usize,
}

impl MockKernelState {
    fn new() -> Self {
        Self {
            flow_open: false,
            nvtmpp_open: false,
            vds_open: false,
            vds_cfg_max_done: false,
            vds_masks: HashMap::new(),
            records: Vec::new(),
            port_states: HashMap::new(),
            binds: HashMap::new(),
            rings: HashMap::new(),
            user_blocks: HashMap::new(),
            next_phy: 0x0900_0000,
            next_blk: 1,
            pull_queues: HashMap::new(),
            held_blks: HashMap::new(),
            last_snap_size: HashMap::new(),
            audenc_max_mem_armed: HashMap::new(),
            cache_sync_count: 0,
        }
    }

    fn ensure_ring(&mut self, wire_out: u32) -> &mut MockRingBacking {
        let next_phy = &mut self.next_phy;
        self.rings.entry(wire_out).or_insert_with(|| {
            let phy_addr = *next_phy;
            *next_phy += 0x0010_0000;
            MockRingBacking {
                phy_addr,
                buf: vec![0u8; 64 * 1024].into_boxed_slice(),
                write_cursor: 0,
                mapped: false,
            }
        })
    }

    fn write_to_ring(&mut self, wire_out: u32, bytes: &[u8]) -> u32 {
        let ring = self.ensure_ring(wire_out);
        let off = ring.write_cursor;
        ring.buf[off..off + bytes.len()].copy_from_slice(bytes);
        ring.write_cursor = (off + bytes.len() + 63) & !63;
        ring.phy_addr + off as u32
    }
}

/// Thread-safe, in-memory kernel ioctl emulator + recorder for host tests of [`DirectIoctlBackend`].
#[derive(Clone)]
pub struct MockKernelTransport {
    state: std::sync::Arc<Mutex<MockKernelState>>,
}

impl MockKernelTransport {
    pub fn new() -> Self {
        Self {
            state: std::sync::Arc::new(Mutex::new(MockKernelState::new())),
        }
    }

    pub fn records(&self) -> Vec<KernelIoctlRecord> {
        self.state.lock().unwrap().records.clone()
    }

    pub fn cache_sync_count(&self) -> usize {
        self.state.lock().unwrap().cache_sync_count
    }

    pub fn held_block_count(&self) -> usize {
        self.state.lock().unwrap().held_blks.len()
    }

    pub fn active_user_block_count(&self) -> usize {
        self.state.lock().unwrap().user_blocks.len()
    }

    pub fn active_mmap_count(&self) -> usize {
        let st = self.state.lock().unwrap();
        st.rings.values().filter(|r| r.mapped).count()
            + st.user_blocks.values().filter(|b| b.mapped).count()
    }

    /// Enqueues a synthetic H.265 IDR frame (`VPS + SPS + PPS + IDR`) into kernel wire channel `wire_out`.
    pub fn enqueue_h265_idr(&self, wire_out: u32, count: u64, ts_us: u64) {
        let mut st = self.state.lock().unwrap();
        let vps = [0x00, 0x00, 0x00, 0x01, 0x40, 0x01, 0x0c, 0x01];
        let sps = [0x00, 0x00, 0x00, 0x01, 0x42, 0x01, 0x01, 0x01];
        let pps = [0x00, 0x00, 0x00, 0x01, 0x44, 0x01, 0xc0, 0xf2];
        let idr = [0x00, 0x00, 0x00, 0x01, 0x26, 0x01, 0xaf, 0x00, 0xaa, 0xbb];

        let vps_pa = st.write_to_ring(wire_out, &vps);
        let sps_pa = st.write_to_ring(wire_out, &sps);
        let pps_pa = st.write_to_ring(wire_out, &pps);
        let idr_pa = st.write_to_ring(wire_out, &idr);

        let blk = 0xc000_0000 | st.next_blk;
        st.next_blk += 1;

        let mut blob = IsfDataBlob::zeroed();
        blob.sign = ISF_DATA_SIGN;
        blob.blk = blk;
        blob.data_sign = ISF_DATA_VDOENC_SIGN;
        blob.unit_codec = 3; // H.265
        blob.set_count(count);
        blob.main_size = idr.len() as u32;
        blob.sps_size = sps.len() as u32;
        blob.pps_size = pps.len() as u32;
        blob.vps_size = vps.len() as u32;
        blob.unit_frame_type = 3; // IDR
        blob.is_keyframe = 1;
        blob.main_phy_addr = idr_pa;
        blob.sps_phy_addr = sps_pa;
        blob.pps_phy_addr = pps_pa;
        blob.vps_phy_addr = vps_pa;
        blob.set_timestamp(ts_us);
        st.pull_queues.entry(wire_out).or_default().push_back(blob);
    }

    /// Enqueues a synthetic H.264 IDR frame (`SPS + PPS + IDR`) into kernel wire channel `wire_out`.
    pub fn enqueue_h264_idr(&self, wire_out: u32, count: u64, ts_us: u64) {
        let mut st = self.state.lock().unwrap();
        let sps = [0x00, 0x00, 0x00, 0x01, 0x67, 0x4d, 0x00, 0x1f];
        let pps = [0x00, 0x00, 0x00, 0x01, 0x68, 0xee, 0x3c, 0x80];
        let idr = [0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21];

        let sps_pa = st.write_to_ring(wire_out, &sps);
        let pps_pa = st.write_to_ring(wire_out, &pps);
        let idr_pa = st.write_to_ring(wire_out, &idr);

        let blk = 0xc000_0000 | st.next_blk;
        st.next_blk += 1;

        let mut blob = IsfDataBlob::zeroed();
        blob.sign = ISF_DATA_SIGN;
        blob.blk = blk;
        blob.data_sign = ISF_DATA_VDOENC_SIGN;
        blob.unit_codec = 2; // H.264
        blob.set_count(count);
        blob.main_size = idr.len() as u32;
        blob.sps_size = sps.len() as u32;
        blob.pps_size = pps.len() as u32;
        blob.unit_frame_type = 3; // IDR
        blob.is_keyframe = 1;
        blob.main_phy_addr = idr_pa;
        blob.sps_phy_addr = sps_pa;
        blob.pps_phy_addr = pps_pa;
        blob.set_timestamp(ts_us);
        st.pull_queues.entry(wire_out).or_default().push_back(blob);
    }
    /// Enqueues a synthetic 16 kHz mono AAC-LC frame into kernel audioenc wire channel `wire_out`.
    pub fn enqueue_aac_frame(&self, wire_out: u32, ts_us: u64) {
        let mut st = self.state.lock().unwrap();
        let payload = crate::mock::MOCK_AAC_RAW_PAYLOAD;
        let pa = st.write_to_ring(wire_out, payload);
        let h_data = 0x0001_0000 | (st.next_blk & 0xffff);
        st.next_blk += 1;

        let mut blob = IsfDataBlob::zeroed();
        blob.sign = ISF_DATA_SIGN;
        blob.blk = h_data;
        blob.data_sign = ISF_DATA_AUDENC_SIGN;
        blob.set_audio_unit_codec(HD_AUDIO_CODEC_AAC);
        blob.set_audio_timestamp(ts_us);
        blob.set_audio_size(payload.len() as u32);
        blob.set_audio_phy_addr(pa);
        st.pull_queues.entry(wire_out).or_default().push_back(blob);
    }
}

impl Default for MockKernelTransport {
    fn default() -> Self {
        Self::new()
    }
}

impl KernelIoctlTransport for MockKernelTransport {
    fn open_flow(&self) -> HdResult {
        self.state.lock().unwrap().flow_open = true;
        HD_OK
    }

    fn close_flow(&self) -> HdResult {
        self.state.lock().unwrap().flow_open = false;
        HD_OK
    }

    fn open_nvtmpp(&self) -> HdResult {
        self.state.lock().unwrap().nvtmpp_open = true;
        HD_OK
    }

    fn close_nvtmpp(&self) -> HdResult {
        self.state.lock().unwrap().nvtmpp_open = false;
        HD_OK
    }

    fn open_videosprite(&self) -> HdResult {
        self.state.lock().unwrap().vds_open = true;
        HD_OK
    }

    fn close_videosprite(&self) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.vds_open = false;
        st.vds_cfg_max_done = false;
        st.vds_masks.clear();
        HD_OK
    }

    fn videosprite_ioctl(&self, req: &mut VdsUserIoctl) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if !st.vds_open {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        if req.magic != VDS_USER_MAGIC {
            return HD_ERR_EINVAL;
        }
        match req.cmd {
            VDS_USER_CMD_RESET => {
                st.vds_masks.clear();
                st.vds_cfg_max_done = false;
            }
            VDS_USER_CMD_CFG_MAX => {
                st.vds_cfg_max_done = true;
            }
            VDS_USER_CMD_OPEN => {
                if !st.vds_cfg_max_done {
                    return HD_ERR_NOT_ALLOW;
                }
                st.vds_masks
                    .entry((req.vid, req.rgn))
                    .or_insert((*req, false));
            }
            VDS_USER_CMD_SET_MASK_ATTR => {
                let Some(entry) = st.vds_masks.get_mut(&(req.vid, req.rgn)) else {
                    return HD_ERR_NOT_OPEN;
                };
                entry.0 = *req;
            }
            VDS_USER_CMD_START => {
                let Some(entry) = st.vds_masks.get_mut(&(req.vid, req.rgn)) else {
                    return HD_ERR_NOT_OPEN;
                };
                entry.1 = true;
            }
            VDS_USER_CMD_STOP => {
                let Some(entry) = st.vds_masks.get_mut(&(req.vid, req.rgn)) else {
                    return HD_ERR_NOT_OPEN;
                };
                entry.1 = false;
            }
            VDS_USER_CMD_CLOSE => {
                if st.vds_masks.remove(&(req.vid, req.rgn)).is_none() {
                    return HD_ERR_NOT_OPEN;
                }
            }
            _ => return HD_ERR_EINVAL,
        }
        st.records.push(KernelIoctlRecord {
            dev: KernelDev::VideoSprite,
            cmd: req.cmd,
            path_id: (req.vid << 16) | req.rgn,
            param_id: req.phase,
            payload: unsafe { pod_as_bytes_mut(req) }.to_vec(),
        });
        HD_OK
    }

    fn flow_ioctl_raw(&self, cmd: u32, payload: &mut [u8]) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if !st.flow_open {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        let mut rec_path = 0u32;
        let mut rec_param = 0u32;
        match cmd {
            ISF_FLOW_IOC_GET_MAXPATH
                if payload.len() == core::mem::size_of::<IsfFlowMaxPathIoctl>() =>
            {
                let mut mp = IsfFlowMaxPathIoctl::default();
                mp.vdocap_active_list[0] = 1;
                mp.vdoprc_maxdevice = 2;
                mp.vdoenc_maxpath = 8;
                payload.copy_from_slice(unsafe { pod_as_bytes_mut(&mut mp) });
            }
            ISF_FLOW_IOC_SET_STATE if payload.len() == 12 => {
                let path = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                let arg = u32::from_le_bytes(payload[8..12].try_into().unwrap());
                rec_path = path;
                let cur = *st.port_states.get(&path).unwrap_or(&0);
                let next = match (cur, arg) {
                    (0, ISF_STATE_CMD_OPEN) => Ok(1),
                    (1, ISF_STATE_CMD_START) | (2, ISF_STATE_CMD_START) => {
                        if (path >> 16) == ISF_UNIT_VIDEOENC {
                            let _ = st.ensure_ring(path);
                        } else if (path >> 16) == ISF_UNIT_AUDIOENC {
                            // Mirror live `kflow_audioenc` `_ISF_AudEnc_Start()`: only allocate
                            // ring if 28-byte `0xf008` `MAX_MEM` was armed first!
                            if st.audenc_max_mem_armed.get(&path).copied().unwrap_or(false) {
                                let _ = st.ensure_ring(path);
                            }
                        }
                        Ok(2)
                    }
                    (2, ISF_STATE_CMD_STOP) => Ok(1),
                    (1, ISF_STATE_CMD_CLOSE) => Ok(0),
                    (0, _) => Err(HD_ERR_NOT_OPEN),
                    (1, ISF_STATE_CMD_OPEN) => Err(-25),
                    (1, ISF_STATE_CMD_STOP) => Err(HD_ERR_NOT_START),
                    (2, ISF_STATE_CMD_OPEN) | (2, ISF_STATE_CMD_CLOSE) => Err(-27),
                    _ => Err(-14),
                };
                match next {
                    Ok(ns) => {
                        st.port_states.insert(path, ns);
                        payload[0..4].copy_from_slice(&0i32.to_le_bytes());
                    }
                    Err(e) => {
                        payload[0..4].copy_from_slice(&e.to_le_bytes());
                    }
                }
            }
            ISF_FLOW_IOC_SET_BIND if payload.len() == 12 => {
                let path = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                let arg = u32::from_le_bytes(payload[8..12].try_into().unwrap());
                rec_path = path;
                if arg == ISF_PORT_UNBIND {
                    st.binds.remove(&path);
                } else {
                    st.binds.insert(path, arg);
                }
                payload[0..4].copy_from_slice(&0i32.to_le_bytes());
            }
            ISF_FLOW_IOC_SET_PARAM if payload.len() == 20 => {
                rec_path = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                rec_param = u32::from_le_bytes(payload[8..12].try_into().unwrap());
                payload[0..4].copy_from_slice(&0i32.to_le_bytes());
            }
            ISF_FLOW_IOC_GET_PARAM if payload.len() == 20 => {
                rec_path = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                rec_param = u32::from_le_bytes(payload[8..12].try_into().unwrap());
                let val = match rec_param {
                    VDOENC_PARAM_BUFINFO_PHY_ADDR | AUDENC_PARAM_BUFINFO_PHY_ADDR => {
                        st.rings.get(&rec_path).map_or(0, |r| r.phy_addr)
                    }
                    VDOENC_PARAM_BUFINFO_BUF_SIZE | AUDENC_PARAM_BUFINFO_BUF_SIZE => {
                        st.rings.get(&rec_path).map_or(0, |r| r.buf.len() as u32)
                    }
                    VDOENC_PARAM_TRIG_SNAPSHOT => *st.last_snap_size.get(&rec_path).unwrap_or(&0),
                    _ => 0,
                };
                payload[0..4].copy_from_slice(&0i32.to_le_bytes());
                payload[12..16].copy_from_slice(&val.to_le_bytes());
            }
            ISF_FLOW_IOC_CMD if payload.len() == 20 => {
                rec_path = u32::from_le_bytes(payload[8..12].try_into().unwrap());
                payload[0..4].copy_from_slice(&0i32.to_le_bytes());
            }
            _ => {
                if payload.len() >= 4 {
                    payload[0..4].copy_from_slice(&0i32.to_le_bytes());
                }
            }
        }
        st.records.push(KernelIoctlRecord {
            dev: KernelDev::IsfFlow,
            cmd,
            path_id: rec_path,
            param_id: rec_param,
            payload: payload.to_vec(),
        });
        HD_OK
    }

    fn flow_param_struct(
        &self,
        is_get: bool,
        path_id: u32,
        param_id: u32,
        buf: &mut [u8],
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if !st.flow_open {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        let cmd = if is_get {
            ISF_FLOW_IOC_GET_PARAM
        } else {
            ISF_FLOW_IOC_SET_PARAM
        };
        if !is_get
            && (path_id >> 16) == ISF_UNIT_AUDIOENC
            && param_id == AUDENC_PARAM_MAX_MEM
            && buf.len() == core::mem::size_of::<KflowAudioencMaxMem>()
        {
            let ch_cnt = u32::from_le_bytes(buf[0x08..0x0c].try_into().unwrap());
            let sr = u32::from_le_bytes(buf[0x0c..0x10].try_into().unwrap());
            let b_release = u32::from_le_bytes(buf[0x14..0x18].try_into().unwrap());
            if b_release != 0 {
                st.audenc_max_mem_armed.insert(path_id, false);
            } else if ch_cnt > 0 && sr > 0 {
                st.audenc_max_mem_armed.insert(path_id, true);
            }
        }
        if !is_get
            && param_id == VDOENC_PARAM_TRIG_SNAPSHOT
            && buf.len() == core::mem::size_of::<KflowVideoencTrigSnapshot>()
        {
            let phy = u32::from_le_bytes(buf[0..4].try_into().unwrap());
            let cap = u32::from_le_bytes(buf[4..8].try_into().unwrap()) as usize;
            let jpeg = crate::mock::MOCK_JPEG_BYTES;
            let blk_hit = st.user_blocks.values_mut().find(|b| b.phy_addr == phy);
            match blk_hit {
                Some(b) if cap >= jpeg.len() && b.buf.len() >= jpeg.len() => {
                    b.buf[..jpeg.len()].copy_from_slice(jpeg);
                    st.last_snap_size.insert(path_id, jpeg.len() as u32);
                }
                _ => return -34,
            }
        }
        st.records.push(KernelIoctlRecord {
            dev: KernelDev::IsfFlow,
            cmd,
            path_id,
            param_id,
            payload: buf.to_vec(),
        });
        HD_OK
    }

    fn flow_data_ioctl(
        &self,
        cmd: u32,
        path_id: u32,
        data: &mut IsfDataBlob,
        _flags: u32,
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if !st.flow_open {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        let rc = match cmd {
            ISF_FLOW_IOC_PULL_DATA => {
                if let Some(blob) = st.pull_queues.get_mut(&path_id).and_then(|q| q.pop_front()) {
                    st.held_blks.insert(blob.blk, path_id);
                    *data = blob;
                    HD_OK
                } else {
                    HD_ERR_TIMEDOUT
                }
            }
            ISF_FLOW_IOC_RELEASE_DATA => {
                let valid_sign = data.sign == ISF_DATA_SIGN
                    && (data.data_sign == ISF_DATA_VDOENC_SIGN
                        || data.data_sign == ISF_DATA_AUDENC_SIGN
                        || data.data_sign == HD_AUDIO_BS_SIGN
                        || data.data_sign == HD_VIDEO_FRAME_SIGN);
                if !valid_sign {
                    HD_ERR_EINVAL
                } else if st.held_blks.remove(&data.blk).is_some() {
                    HD_OK
                } else {
                    HD_ERR_EINVAL
                }
            }
            _ => HD_ERR_FAIL,
        };
        st.records.push(KernelIoctlRecord {
            dev: KernelDev::IsfFlow,
            cmd,
            path_id,
            param_id: 0,
            payload: unsafe { pod_as_bytes_mut(data) }.to_vec(),
        });
        rc
    }

    fn nvtmpp_ioctl_raw(&self, cmd: u32, payload: &mut [u8]) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if !st.nvtmpp_open {
            return nvt_hdal_sys::HD_ERR_NOT_INIT;
        }
        match cmd {
            NVTMPP_IOC_VB_CONF if payload.len() == core::mem::size_of::<NvtmppWireInitConfig>() => {
                payload[0x284..0x288].copy_from_slice(&0i32.to_le_bytes());
            }
            NVTMPP_IOC_VB_GET_BLOCK if payload.len() == 16 => {
                // `04` §4 [V]: +0x00 pool (i32), +0x04 blk_size (u32), +0x08 ddr_id (u32), +0x0c out_blk (u32).
                let blk_size = u32::from_le_bytes(payload[4..8].try_into().unwrap()) as usize;
                let blk = 0xc000_0000 | st.next_blk;
                st.next_blk += 1;
                let phy_addr = st.next_phy;
                st.next_phy += (blk_size as u32).saturating_add(0xffff) & !0xffff;
                st.user_blocks.insert(
                    blk,
                    MockRingBacking {
                        phy_addr,
                        buf: vec![0u8; blk_size].into_boxed_slice(),
                        write_cursor: 0,
                        mapped: false,
                    },
                );
                payload[12..16].copy_from_slice(&blk.to_le_bytes());
            }
            NVTMPP_IOC_VB_BLK2PA if payload.len() == 8 => {
                let blk = u32::from_le_bytes(payload[0..4].try_into().unwrap());
                let pa = st.user_blocks.get(&blk).map_or(0, |b| b.phy_addr);
                payload[4..8].copy_from_slice(&pa.to_le_bytes());
            }
            NVTMPP_IOC_VB_REL_BLOCK if payload.len() == 8 => {
                let blk = u32::from_le_bytes(payload[0..4].try_into().unwrap());
                let rc = if st.user_blocks.remove(&blk).is_some() {
                    HD_OK
                } else {
                    HD_ERR_EINVAL
                };
                payload[4..8].copy_from_slice(&rc.to_le_bytes());
            }
            _ => {}
        }
        st.records.push(KernelIoctlRecord {
            dev: KernelDev::Nvtmpp,
            cmd,
            path_id: 0,
            param_id: 0,
            payload: payload.to_vec(),
        });
        HD_OK
    }

    unsafe fn nvtmpp_cache_sync(&self, _vir_addr: *mut c_void, size: u32, dir: u32) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.cache_sync_count += 1;
        st.records.push(KernelIoctlRecord {
            dev: KernelDev::Nvtmpp,
            cmd: nvt_hdal_sys::NVTMPP_IOC_VB_CACHE_SYNC,
            path_id: 0,
            param_id: dir,
            payload: size.to_le_bytes().to_vec(),
        });
        HD_OK
    }

    fn nvtmpp_mmap(&self, phy_addr: u32, size: usize) -> *mut c_void {
        let mut st = self.state.lock().unwrap();
        for ring in st.rings.values_mut() {
            if ring.phy_addr == phy_addr && ring.buf.len() >= size {
                ring.mapped = true;
                return ring.buf.as_mut_ptr().cast();
            }
        }
        for blk in st.user_blocks.values_mut() {
            if blk.phy_addr == phy_addr && blk.buf.len() >= size {
                blk.mapped = true;
                return blk.buf.as_mut_ptr().cast();
            }
        }
        ptr::null_mut()
    }

    unsafe fn nvtmpp_munmap(&self, vir_addr: *mut c_void, _size: usize) -> HdResult {
        let mut st = self.state.lock().unwrap();
        for ring in st.rings.values_mut() {
            if ring.buf.as_mut_ptr().cast::<c_void>() == vir_addr {
                ring.mapped = false;
                return HD_OK;
            }
        }
        for blk in st.user_blocks.values_mut() {
            if blk.buf.as_mut_ptr().cast::<c_void>() == vir_addr {
                blk.mapped = false;
                return HD_OK;
            }
        }
        HD_ERR_EINVAL
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::{
        DEFAULT_SNAPSHOT_QUALITY, HdalContext, MemPools, SnapshotConfig, VideoCap, VideoEnc,
        VideoProc, dual_stream_pools_for_sensor,
    };
    use nvt_hdal_sys::{
        HD_H264E_CABAC_CODING, HD_H264E_LEVEL_3_1, HD_H264E_MAIN_PROFILE, HD_H265E_CABAC_CODING,
        HD_H265E_LEVEL_5_0, HD_H265E_MAIN_PROFILE, HD_VIDEO_PXLFMT_RAW12, HD_VIDEO_PXLFMT_YUV420,
        HD_VIDEOCAP_0_CTRL, HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0, HD_VIDEOCAP_CTRL_FUNC_AE,
        HD_VIDEOCAP_CTRL_FUNC_AWB, HD_VIDEOCAP_SEN_MODE_AUTO, HD_VIDEOENC_0_IN_0,
        HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_0, HD_VIDEOENC_0_OUT_1, HD_VIDEOPROC_0_CTRL,
        HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, HD_VIDEOPROC_0_OUT_4,
        HD_VIDEOPROC_CTRL_FUNC_3DNR, HD_VIDEOPROC_PIPE_RAWALL, NVTMPP_WIRE_MAX_POOLS_HDR,
        POOL_BLK_RAW12_4K, POOL_BLK_SNAPSHOT_4K, hd_video_frc_ratio,
    };

    #[test]
    fn mem_init_config_swaps_ddr_and_pool_type_and_enforces_32_slot_cap() {
        let mut cfg = HdCommonMemInitConfig::zeroed();
        // Put non-zero entry at slot 2 (skipping 0..1) to verify compaction + swap.
        cfg.pool_info[2].ddr_id = 1;
        cfg.pool_info[2].pool_type = 0x64;
        cfg.pool_info[2].blk_size = POOL_BLK_SNAPSHOT_4K;
        cfg.pool_info[2].blk_cnt = 1;

        let wire = translate_mem_init_config(&cfg).unwrap();
        assert_eq!(wire.max_pools_hdr, NVTMPP_WIRE_MAX_POOLS_HDR);
        assert_eq!(wire.pools[0].pool_type, 0x64);
        assert_eq!(wire.pools[0].ddr_id, 1);
        assert_eq!(wire.pools[0].blk_size, POOL_BLK_SNAPSHOT_4K);
        assert_eq!(wire.pools[0].blk_cnt, 1);
        assert_eq!(wire.pools[1].blk_size, 0);

        // 33 active pools must fail with HD_ERR_EINVAL.
        let mut too_many = HdCommonMemInitConfig::zeroed();
        for p in too_many.pool_info.iter_mut().take(33) {
            p.blk_size = 4096;
            p.blk_cnt = 1;
        }
        assert_eq!(translate_mem_init_config(&too_many), Err(HD_ERR_EINVAL));
    }

    #[test]
    fn isf_data_to_videoenc_bs_converts_h265_h264_and_rejects_bad_codec() {
        let mut blob = IsfDataBlob::zeroed();
        blob.sign = ISF_DATA_SIGN;
        blob.blk = 0xc000_0042;
        blob.data_sign = ISF_DATA_VDOENC_SIGN;
        blob.unit_codec = 3; // H.265
        blob.set_count(7);
        blob.set_timestamp(0x0001_0002_0003_0004);
        blob.unit_frame_type = 3; // IDR
        blob.is_keyframe = 1;
        blob.vps_phy_addr = 0x0900_0000;
        blob.vps_size = 24;
        blob.sps_phy_addr = 0x0900_0040;
        blob.sps_size = 40;
        blob.pps_phy_addr = 0x0900_0080;
        blob.pps_size = 12;
        blob.main_phy_addr = 0x0900_0100;
        blob.main_size = 4096;
        blob.ddr_id = 0;

        let bs = isf_data_to_videoenc_bs(&blob).unwrap();
        assert_eq!(bs.sign, HD_VIDEOENC_BS_SIGN);
        assert_eq!(bs.vcodec_format, HD_CODEC_TYPE_H265);
        assert_eq!(bs.pack_num, 4);
        assert_eq!(bs.count, 7);
        assert_eq!(bs.timestamp, 0x0001_0002_0003_0004);
        assert_eq!(bs.frame_type, nvt_hdal_sys::HD_FRAME_TYPE_IDR);
        assert_eq!(bs.blk, 0xc000_0042);
        assert_eq!(bs.video_pack[0].pack_type, H265_NALU_VPS);
        assert_eq!(bs.video_pack[1].pack_type, H265_NALU_SPS);
        assert_eq!(bs.video_pack[2].pack_type, H265_NALU_PPS);
        assert_eq!(bs.video_pack[3].pack_type, H265_NALU_IDR_W_RADL);

        // Inter P-frame
        blob.is_keyframe = 0;
        blob.unit_frame_type = 2; // P
        let p_bs = isf_data_to_videoenc_bs(&blob).unwrap();
        assert_eq!(p_bs.pack_num, 1);
        assert_eq!(p_bs.frame_type, nvt_hdal_sys::HD_FRAME_TYPE_P);
        assert_eq!(p_bs.video_pack[0].pack_type, H265_NALU_TRAIL_R);

        // Unknown unit codec rejected
        blob.unit_codec = 99;
        assert_eq!(isf_data_to_videoenc_bs(&blob), Err(HD_ERR_FAIL));
    }

    #[test]
    fn direct_backend_full_dual_stream_bringup_pull_iframe_snapshot_and_teardown() {
        let transport = MockKernelTransport::new();
        let backend = DirectIoctlBackend::new(transport.clone());

        // Pre-enqueue H.265 IDR on main (`0x010b_0000`) and H.264 IDR on sub (`0x010b_0001`).
        transport.enqueue_h265_idr(0x010b_0000, 1, 100_000);
        transport.enqueue_h264_idr(0x010b_0001, 1, 100_000);

        {
            let ctx = HdalContext::init(std::sync::Arc::new(backend)).unwrap();
            let snap_cfg = SnapshotConfig::for_dimensions(3840, 2160, DEFAULT_SNAPSHOT_QUALITY);
            assert_eq!(snap_cfg.buf_size, POOL_BLK_SNAPSHOT_4K);
            let pool_cfg =
                dual_stream_pools_for_sensor("nvt_sen_gc8613", Some(snap_cfg.buf_size)).unwrap();
            let _mem = MemPools::init(&ctx, &pool_cfg).unwrap();

            let cap = VideoCap::init(&ctx).unwrap();
            let proc = VideoProc::init(&ctx).unwrap();
            let enc = VideoEnc::init(&ctx).unwrap();

            // 1. Videocap (DRAM mode, uncompressed RAW12)
            let cap_ctrl = cap.open_ctrl(HD_VIDEOCAP_0_CTRL).unwrap();
            let drv = HdVideocapDrvConfig::mipi_csi_default("nvt_sen_gc8613").unwrap();
            cap_ctrl.set_drv_config(&drv).unwrap();
            cap_ctrl
                .set_ctrl(&HdVideocapCtrl {
                    func: HD_VIDEOCAP_CTRL_FUNC_AE | HD_VIDEOCAP_CTRL_FUNC_AWB,
                })
                .unwrap();

            let cap_path = cap
                .open_path(HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0)
                .unwrap();
            cap_path
                .set_in(&HdVideocapIn {
                    sen_mode: HD_VIDEOCAP_SEN_MODE_AUTO,
                    frc: hd_video_frc_ratio(25, 1),
                    dim: HdDim { w: 3840, h: 2160 },
                    pxlfmt: HD_VIDEO_PXLFMT_RAW12,
                    out_frame_num: 1,
                })
                .unwrap();
            cap_path
                .set_out(&HdVideocapOut {
                    dim: HdDim { w: 0, h: 0 },
                    pxlfmt: HD_VIDEO_PXLFMT_RAW12,
                    dir: 0,
                    frc: 0,
                    depth: 0,
                })
                .unwrap();
            cap_path
                .set_func_config(&HdVideocapFuncConfig {
                    ddr_id: 0,
                    out_func: 0, // DRAM -> kernel 0x8000_101d = 1 (inverted!)
                })
                .unwrap();

            // 2. Videoproc (RAWALL 0xfe + 3DNR ref OUT_4)
            let proc_ctrl = proc.open_ctrl(HD_VIDEOPROC_0_CTRL).unwrap();
            let mut dev_cfg = HdVideoprocDevConfig::zeroed();
            dev_cfg.pipe = HD_VIDEOPROC_PIPE_RAWALL;
            dev_cfg.isp_id = 0;
            dev_cfg.ctrl_max_func = HD_VIDEOPROC_CTRL_FUNC_3DNR;
            dev_cfg.ctrl_max_ref_path_3dnr = HD_VIDEOPROC_0_OUT_4;
            dev_cfg.in_max_dim = HdDim { w: 3840, h: 2160 };
            dev_cfg.in_max_pxlfmt = HD_VIDEO_PXLFMT_RAW12;
            proc_ctrl.set_dev_config(&dev_cfg).unwrap();
            proc_ctrl
                .set_ctrl(&HdVideoprocCtrl {
                    func: HD_VIDEOPROC_CTRL_FUNC_3DNR,
                    ref_path_3dnr: HD_VIDEOPROC_0_OUT_4,
                })
                .unwrap();
            proc_ctrl
                .set_func_config(&HdVideoprocFuncConfigCtrl {
                    ddr_id: 0,
                    in_func: 0,
                })
                .unwrap();

            let proc_main = proc
                .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_4)
                .unwrap();
            proc_main
                .set_out(&HdVideoprocOut {
                    dim: HdDim { w: 3840, h: 2160 },
                    pxlfmt: HD_VIDEO_PXLFMT_YUV420,
                    ..Default::default()
                })
                .unwrap();
            let proc_sub = proc
                .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0)
                .unwrap();
            proc_sub
                .set_out(&HdVideoprocOut {
                    dim: HdDim { w: 640, h: 360 },
                    pxlfmt: HD_VIDEO_PXLFMT_YUV420,
                    frc: hd_video_frc_ratio(7, 25),
                    ..Default::default()
                })
                .unwrap();

            // 3. Videoenc (main H.265 + source_output=1, sub H.264)
            let enc_main = enc
                .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
                .unwrap();
            let mut main_pcfg = HdVideoencPathConfig::zeroed();
            main_pcfg.codec_type = HD_CODEC_TYPE_H265;
            main_pcfg.max_dim = HdDim { w: 3840, h: 2160 };
            main_pcfg.max_bitrate = 8_000_000;
            main_pcfg.enc_buf_ms = 3000;
            main_pcfg.source_output = 1;
            enc_main.set_path_config(&main_pcfg).unwrap();
            enc_main
                .set_in(&HdVideoencIn {
                    dim: HdDim { w: 3840, h: 2160 },
                    pxl_fmt: HD_VIDEO_PXLFMT_YUV420,
                    dir: 0,
                    frc: hd_video_frc_ratio(1, 1),
                })
                .unwrap();
            enc_main
                .set_out_h26x(&HdVideoencOutH26x {
                    codec_type: HD_CODEC_TYPE_H265,
                    gop_num: 50,
                    source_output: 1,
                    profile: HD_H265E_MAIN_PROFILE,
                    level_idc: HD_H265E_LEVEL_5_0,
                    entropy_mode: HD_H265E_CABAC_CODING,
                    ..Default::default()
                })
                .unwrap();
            enc_main
                .set_rate_control_cbr(&HdH26xEncRcCbr {
                    rc_mode: HD_RC_MODE_CBR,
                    bitrate: 6_144_000,
                    frame_rate_base: 25,
                    frame_rate_incr: 1,
                    init_i_qp: 26,
                    max_i_qp: 45,
                    min_i_qp: 15,
                    init_p_qp: 28,
                    max_p_qp: 45,
                    min_p_qp: 15,
                    ..Default::default()
                })
                .unwrap();

            let enc_sub = enc
                .open_path(HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_1)
                .unwrap();
            let mut sub_pcfg = HdVideoencPathConfig::zeroed();
            sub_pcfg.codec_type = HD_CODEC_TYPE_H264;
            sub_pcfg.max_dim = HdDim { w: 640, h: 360 };
            sub_pcfg.max_bitrate = 1_000_000;
            sub_pcfg.enc_buf_ms = 3000;
            enc_sub.set_path_config(&sub_pcfg).unwrap();
            enc_sub
                .set_in(&HdVideoencIn {
                    dim: HdDim { w: 640, h: 360 },
                    pxl_fmt: HD_VIDEO_PXLFMT_YUV420,
                    dir: 0,
                    frc: hd_video_frc_ratio(1, 1),
                })
                .unwrap();
            enc_sub
                .set_out_h26x(&HdVideoencOutH26x {
                    codec_type: HD_CODEC_TYPE_H264,
                    gop_num: 14,
                    profile: HD_H264E_MAIN_PROFILE,
                    level_idc: HD_H264E_LEVEL_3_1,
                    entropy_mode: HD_H264E_CABAC_CODING,
                    ..Default::default()
                })
                .unwrap();

            // 4. Bind & Start
            let _b0 = cap.bind(HD_VIDEOCAP_0_OUT_0, HD_VIDEOPROC_0_IN_0).unwrap();
            let _b1 = proc.bind(HD_VIDEOPROC_0_OUT_4, HD_VIDEOENC_0_IN_0).unwrap();
            let _b2 = proc.bind(HD_VIDEOPROC_0_OUT_0, HD_VIDEOENC_0_IN_1).unwrap();

            let _rcap = cap_path.start().unwrap();
            let _rproc_m = proc_main.start().unwrap();
            let _rproc_s = proc_sub.start().unwrap();
            let renc_m = enc_main.start_and_mmap().unwrap();
            let renc_s = enc_sub.start_and_mmap().unwrap();

            // 5. Pull H.265 IDR & H.264 IDR through mapped ring buffers
            let g_main = renc_m.pull_frame(500).unwrap();
            assert_eq!(g_main.pack_count(), 4);
            assert_eq!(g_main.pack_type(0), Some(H265_NALU_VPS));
            assert_eq!(g_main.pack_type(3), Some(H265_NALU_IDR_W_RADL));
            let p0 = g_main.pack_data(0).unwrap();
            assert_eq!(p0.as_slices().0[..5], [0x00, 0x00, 0x00, 0x01, 0x40]);
            drop(g_main);

            let g_sub = renc_s.pull_frame(500).unwrap();
            assert_eq!(g_sub.pack_count(), 3);
            assert_eq!(g_sub.pack_type(0), Some(H264_NALU_SPS));
            assert_eq!(g_sub.pack_type(2), Some(H264_NALU_IDR));
            drop(g_sub);

            // 6. Request IDR & Hardware JPEG snapshot (`TRIG_SNAPSHOT` + cache sync)
            renc_m.request_iframe().unwrap();
            let jpeg = renc_m
                .capture_snapshot(snap_cfg.with_quality(95).unwrap())
                .unwrap();
            assert_eq!(jpeg, crate::mock::MOCK_JPEG_BYTES);
            assert_eq!(transport.cache_sync_count(), 1);
        }

        // Teardown verified: zero leaked blocks or mmaps.
        assert_eq!(transport.held_block_count(), 0);
        assert_eq!(transport.active_user_block_count(), 0);
        assert_eq!(transport.active_mmap_count(), 0);

        let recs = transport.records();
        // Verify `NVTMPP_IOC_VB_CONF` pool 0 carries `POOL_BLK_RAW12_4K` with swapped `(pool_type=1, ddr_id=0)`.
        let vb_conf = recs
            .iter()
            .find(|r| r.dev == KernelDev::Nvtmpp && r.cmd == NVTMPP_IOC_VB_CONF)
            .expect("NVTMPP_IOC_VB_CONF recorded");
        assert_eq!(
            u32::from_le_bytes(vb_conf.payload[0..4].try_into().unwrap()),
            NVTMPP_WIRE_MAX_POOLS_HDR
        );
        assert_eq!(
            u32::from_le_bytes(vb_conf.payload[4..8].try_into().unwrap()),
            1 // pool_type = COMMON
        );
        assert_eq!(
            u32::from_le_bytes(vb_conf.payload[8..12].try_into().unwrap()),
            0 // ddr_id = 0
        );
        assert_eq!(
            u32::from_le_bytes(vb_conf.payload[12..16].try_into().unwrap()),
            POOL_BLK_RAW12_4K
        );

        // Verify `VIDEOPROC` `ISF_CMD_UNIT_INIT` (`0x008b_ffff`) sets `p2 = 0x0001_0000` so DCE
        // keeps `cnn_shared_sram` on `cnn_sram_cnn` for concurrent CNN0 inference (`13` §4 `[V]`).
        assert!(recs.iter().any(|r| {
            r.dev == KernelDev::IsfFlow
                && r.cmd == ISF_FLOW_IOC_CMD
                && r.path_id == 0x008b_ffff
                && u32::from_le_bytes(r.payload[4..8].try_into().unwrap()) == ISF_CMD_UNIT_INIT
                && u32::from_le_bytes(r.payload[16..20].try_into().unwrap())
                    == VDOPRC_INIT_P2_KEEP_CNN_SRAM
        }));

        // Verify inverted DRAM mode (`0x8000_101d = 1`) on `videocap` ctrl `0x0081_ffff`.
        assert!(recs.iter().any(|r| {
            r.dev == KernelDev::IsfFlow
                && r.cmd == ISF_FLOW_IOC_SET_PARAM
                && r.path_id == 0x0081_ffff
                && r.param_id == VDOCAP_PARAM_FLOW_MODE
                && u32::from_le_bytes(r.payload[12..16].try_into().unwrap()) == 1
        }));

        // Verify reordered `KflowVideocapDrvConfig` (`if_type_wire = 2` at offset `0x60`).
        let drv_rec = recs
            .iter()
            .find(|r| r.param_id == VDOCAP_PARAM_DRV_CONFIG)
            .expect("DRV_CONFIG recorded");
        assert_eq!(drv_rec.payload.len(), 0x90);
        assert_eq!(
            u32::from_le_bytes(drv_rec.payload[0x60..0x64].try_into().unwrap()),
            2 // MIPI-CSI wire enum
        );

        // Verify `0xf018` CBR wire struct has `byte_rate = 6_144_000 >> 3`, `frame_rate = 25000`,
        // `gop = 50`, and swapped `min_i_qp = 15` @ 0x18, `max_i_qp = 45` @ 0x1c!
        let cbr_rec = recs
            .iter()
            .find(|r| r.param_id == VDOENC_PARAM_CBR)
            .expect("CBR recorded");
        assert_eq!(cbr_rec.payload.len(), 0x50);
        assert_eq!(
            u32::from_le_bytes(cbr_rec.payload[0x08..0x0c].try_into().unwrap()),
            6_144_000 >> 3
        );
        assert_eq!(
            u32::from_le_bytes(cbr_rec.payload[0x0c..0x10].try_into().unwrap()),
            25_000
        );
        assert_eq!(
            u32::from_le_bytes(cbr_rec.payload[0x10..0x14].try_into().unwrap()),
            50
        );
        assert_eq!(
            u32::from_le_bytes(cbr_rec.payload[0x18..0x1c].try_into().unwrap()),
            15
        );
        assert_eq!(
            u32::from_le_bytes(cbr_rec.payload[0x1c..0x20].try_into().unwrap()),
            45
        );

        // Verify `0xf004` max-mem release (`is_release = 1` at `0x28`) sent during teardown!
        assert!(recs.iter().any(|r| {
            r.param_id == VDOENC_PARAM_MAX_MEM
                && r.payload.len() == 0x4c
                && u32::from_le_bytes(r.payload[0x28..0x2c].try_into().unwrap()) == 1
        }));

        // Verify unbind sent `0xfff0` on `0xc00c_4901`.
        assert!(recs.iter().any(|r| {
            r.cmd == ISF_FLOW_IOC_SET_BIND
                && r.path_id == 0x008b_0004
                && u32::from_le_bytes(r.payload[8..12].try_into().unwrap()) == ISF_PORT_UNBIND
        }));
    }

    #[test]
    fn direct_backend_enforces_mmap_and_snapshot_preconditions() {
        let transport = MockKernelTransport::new();
        let backend = DirectIoctlBackend::new(transport);
        assert_eq!(backend.common_init(0), HD_OK);
        let pool_cfg =
            dual_stream_pools_for_sensor("nvt_sen_gc8613", Some(POOL_BLK_SNAPSHOT_4K)).unwrap();
        assert_eq!(backend.common_mem_init(&pool_cfg), HD_OK);

        // Non-cache mmap (`mem_type = 1`) rejected with NULL (`04` §4 [V]).
        assert!(backend.common_mem_mmap(1, 0x0900_0000, 4096).is_null());
        // Zero-length flush_cache returns -35 (`04` §4 [V]).
        assert_eq!(
            unsafe { backend.common_mem_flush_cache(ptr::null_mut(), 0) },
            -35
        );

        // Snapshot preconditions (`05` §4 [V]): NOT_START (-26), source_output missing (-51 / -99).
        assert_eq!(backend.videoenc_init(), HD_OK);
        let mut p = 0u32;
        assert_eq!(
            backend.videoenc_open(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0, &mut p),
            HD_OK
        );
        let mut pcfg = HdVideoencPathConfig::zeroed();
        pcfg.codec_type = HD_CODEC_TYPE_H265;
        pcfg.max_dim = HdDim { w: 3840, h: 2160 };
        pcfg.max_bitrate = 4_000_000;
        pcfg.enc_buf_ms = 2000;
        pcfg.source_output = 0; // intentionally disabled
        assert_eq!(
            unsafe {
                backend.videoenc_set(
                    p,
                    HD_VIDEOENC_PARAM_PATH_CONFIG,
                    (&pcfg as *const HdVideoencPathConfig).cast(),
                )
            },
            HD_OK
        );
        let mut snap = HdH26xEncTrigSnapshot {
            phy_addr: 0x0900_0000,
            size: POOL_BLK_SNAPSHOT_4K,
            image_quality: 90,
        };
        assert_eq!(
            unsafe {
                backend.videoenc_set_mut(
                    p,
                    HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT,
                    (&mut snap as *mut HdH26xEncTrigSnapshot).cast(),
                )
            },
            HD_ERR_NOT_START
        );
        assert_eq!(backend.videoenc_start(p), HD_OK);
        snap.size = POOL_BLK_SNAPSHOT_4K;
        assert_eq!(
            unsafe {
                backend.videoenc_set_mut(
                    p,
                    HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT,
                    (&mut snap as *mut HdH26xEncTrigSnapshot).cast(),
                )
            },
            -51
        );
        assert_eq!(backend.videoenc_stop(p), HD_OK);
        assert_eq!(backend.videoenc_close(p), HD_OK);
        assert_eq!(backend.videoenc_uninit(), HD_OK);
        assert_eq!(backend.common_mem_uninit(), HD_OK);
        assert_eq!(backend.common_uninit(), HD_OK);
    }

    #[test]
    fn direct_backend_audio_aac_16k_mono_bringup_pull_timeout_release_and_teardown() {
        use crate::audio::{AudioCap, AudioEnc, AudioPreset};
        use crate::error::HdalError;
        use nvt_hdal_sys::{
            HD_AUDIOCAP_0_CTRL, HD_AUDIOCAP_0_IN_0, HD_AUDIOCAP_0_OUT_0, HD_AUDIOENC_0_IN_0,
            HD_AUDIOENC_0_OUT_0, audioenc_blk_to_hdata,
        };

        let transport = MockKernelTransport::new();
        let backend = DirectIoctlBackend::new(transport.clone());

        // Enqueue one 16 kHz mono AAC frame (64-bit timestamp > 2^32 us to verify hi/lo split!).
        let test_ts_us: u64 = 0x0000_0002_0000_fa00;
        transport.enqueue_aac_frame(0x012f_0000, test_ts_us);
        let preset = AudioPreset::default_aac_16k_mono(false);

        {
            let ctx = HdalContext::init(std::sync::Arc::new(backend)).unwrap();
            let pool_cfg = dual_stream_pools_for_sensor("nvt_sen_gc8613", None).unwrap();
            let _mem = MemPools::init(&ctx, &pool_cfg).unwrap();

            let acap = AudioCap::init(&ctx).unwrap();
            let aenc = AudioEnc::init(&ctx).unwrap();

            let cap_ctrl = acap.open_ctrl(HD_AUDIOCAP_0_CTRL).unwrap();
            cap_ctrl.set_dev_config(&preset.cap_dev_cfg).unwrap();
            cap_ctrl.set_drv_config(&preset.cap_drv_cfg).unwrap();

            let cap_path = acap
                .open_path(HD_AUDIOCAP_0_IN_0, HD_AUDIOCAP_0_OUT_0)
                .unwrap();
            cap_path.set_in(&preset.cap_in).unwrap();
            cap_path.set_out_anr(&preset.cap_anr).unwrap();

            let enc_path = aenc
                .open_path(HD_AUDIOENC_0_IN_0, HD_AUDIOENC_0_OUT_0)
                .unwrap();
            enc_path.set_path_config(&preset.enc_path_cfg).unwrap();
            enc_path.set_in(&preset.enc_in).unwrap();
            enc_path.set_out(&preset.enc_out).unwrap();
            cap_ctrl.set_volume(&preset.cap_volume).unwrap();

            let _bind = acap.bind(HD_AUDIOCAP_0_OUT_0, HD_AUDIOENC_0_IN_0).unwrap();
            let _rcap = cap_path.start().unwrap();
            let renc = enc_path.start_and_mmap().unwrap();

            // Pull the AAC frame and verify payload, codec, 64-bit timestamp, and blk encoding.
            let g = renc.pull_frame(500).unwrap();
            assert_eq!(g.codec(), HD_AUDIO_CODEC_AAC);
            assert_eq!(g.timestamp_us(), test_ts_us);
            assert_eq!(
                g.data().unwrap().as_slices().0,
                crate::mock::MOCK_AAC_RAW_PAYLOAD
            );
            let pulled_blk = g.raw().blk;
            assert_eq!(pulled_blk >> 16, 0x1201);
            assert_eq!(audioenc_blk_to_hdata(pulled_blk) >> 16, 0x0001);
            drop(g);

            // Second pull with empty queue returns -15 -> `HdalError::TimedOut`.
            let err = renc
                .pull_frame(10)
                .err()
                .expect("second pull must time out");
            assert!(matches!(err, HdalError::TimedOut));
        }

        // Teardown verified: zero leaked blocks or mmaps.
        assert_eq!(transport.held_block_count(), 0);
        assert_eq!(transport.active_mmap_count(), 0);

        let recs = transport.records();
        // Verify `0xc014_4921` unit init: audiocap `0x012b_ffff` p1=2, audioenc `0x012f_ffff` p1=4.
        assert!(recs.iter().any(|r| {
            r.cmd == ISF_FLOW_IOC_CMD
                && r.path_id == 0x012b_ffff
                && u32::from_le_bytes(r.payload[4..8].try_into().unwrap()) == ISF_CMD_UNIT_INIT
                && u32::from_le_bytes(r.payload[12..16].try_into().unwrap()) == 2
        }));
        assert!(recs.iter().any(|r| {
            r.cmd == ISF_FLOW_IOC_CMD
                && r.path_id == 0x012f_ffff
                && u32::from_le_bytes(r.payload[4..8].try_into().unwrap()) == ISF_CMD_UNIT_INIT
                && u32::from_le_bytes(r.payload[12..16].try_into().unwrap()) == 4
        }));
        // Verify `0x1020` (`ISF_AUD_PARAM_MAX_FRAME`, 16 B) sent on `0x012b_0080`.
        assert!(recs.iter().any(|r| {
            r.path_id == 0x012b_0080
                && r.param_id == ISF_PARAM_AUD_MAX_FRAME
                && r.payload.len() == 16
                && u32::from_le_bytes(r.payload[12..16].try_into().unwrap()) == 16_000
        }));
        // Verify 28-byte `0xf008` `MAX_MEM` armed on `0x012f_0000` with `[2, 7, 1, 16000, 16, 0, 0]`.
        let aud_max_mem = recs
            .iter()
            .find(|r| {
                r.path_id == 0x012f_0000
                    && r.param_id == AUDENC_PARAM_MAX_MEM
                    && r.payload.len() == 0x1c
                    && u32::from_le_bytes(r.payload[0x14..0x18].try_into().unwrap()) == 0
            })
            .expect("28-byte audioenc 0xf008 MAX_MEM alloc recorded");
        assert_eq!(
            u32::from_le_bytes(aud_max_mem.payload[0x00..0x04].try_into().unwrap()),
            HD_AUDIO_CODEC_AAC
        );
        assert_eq!(
            u32::from_le_bytes(aud_max_mem.payload[0x04..0x08].try_into().unwrap()),
            7
        );
        assert_eq!(
            u32::from_le_bytes(aud_max_mem.payload[0x08..0x0c].try_into().unwrap()),
            1
        );
        assert_eq!(
            u32::from_le_bytes(aud_max_mem.payload[0x0c..0x10].try_into().unwrap()),
            16_000
        );
        assert_eq!(
            u32::from_le_bytes(aud_max_mem.payload[0x10..0x14].try_into().unwrap()),
            16
        );
        // Verify 28-byte `0xf008` `b_release = 1` sent on close.
        assert!(recs.iter().any(|r| {
            r.path_id == 0x012f_0000
                && r.param_id == AUDENC_PARAM_MAX_MEM
                && r.payload.len() == 0x1c
                && u32::from_le_bytes(r.payload[0x14..0x18].try_into().unwrap()) == 1
        }));
        // Verify `0x100f` OUT batch (32 B) sent `[0xf000=2, 0xf005=0, 0xf007=7, 0xff00=2]`.
        assert!(recs.iter().any(|r| {
            r.path_id == 0x012f_0000
                && r.param_id == ISF_PARAM_MULTI_BATCH
                && r.payload.len() == 32
                && u32::from_le_bytes(r.payload[24..28].try_into().unwrap())
                    == AUDENC_PARAM_PULL_QUEUE_MODE
                && u32::from_le_bytes(r.payload[28..32].try_into().unwrap()) == 2
        }));
        // Verify `0xc018_490a` release echoed `"ISFD"` + raw `h_data` + `"AENC"`.
        assert!(recs.iter().any(|r| {
            r.cmd == ISF_FLOW_IOC_RELEASE_DATA
                && r.path_id == 0x012f_0000
                && u32::from_le_bytes(r.payload[0..4].try_into().unwrap()) == ISF_DATA_SIGN
                && u32::from_le_bytes(r.payload[0x18..0x1c].try_into().unwrap())
                    == ISF_DATA_AUDENC_SIGN
        }));
    }

    #[test]
    fn direct_privacy_mask_cold_boot_planar_packing_and_cleanup() {
        use crate::pipeline::{HdalContext, PrivacyMaskRect, VideoProc};
        use std::sync::Arc;

        let transport = MockKernelTransport::new();
        let backend = Arc::new(DirectIoctlBackend::new(transport.clone()));
        {
            let ctx = HdalContext::init(Arc::clone(&backend)).unwrap();
            let proc = VideoProc::init(&ctx).unwrap();
            let masks = proc.privacy_mask_controller(0);

            // Reject invalid slot >= 8 and zero-area rect.
            assert!(
                masks
                    .set_rect(
                        8,
                        PrivacyMaskRect {
                            x: 0,
                            y: 0,
                            width: 100,
                            height: 100,
                            color_rgb: 0,
                            alpha: 255,
                        },
                    )
                    .is_err()
            );
            assert!(
                masks
                    .set_rect(
                        0,
                        PrivacyMaskRect {
                            x: 0,
                            y: 0,
                            width: 0,
                            height: 100,
                            color_rgb: 0,
                            alpha: 255,
                        },
                    )
                    .is_err()
            );

            // Slot 2: 400x300 black box at (100, 200) -> corners (100,200), (500,200), (500,500), (100,500).
            masks
                .set_rect(
                    2,
                    PrivacyMaskRect {
                        x: 100,
                        y: 200,
                        width: 400,
                        height: 300,
                        color_rgb: 0x0011_2233,
                        alpha: 200,
                    },
                )
                .unwrap();

            // Live coordinate update on slot 2 must not re-run RESET/CFG_MAX/OPEN.
            masks
                .set_rect(
                    2,
                    PrivacyMaskRect {
                        x: 10,
                        y: 20,
                        width: 50,
                        height: 60,
                        color_rgb: 0x0000_0000,
                        alpha: 255,
                    },
                )
                .unwrap();
            assert_eq!(masks.active_regions().len(), 1);
            masks.clear(2).unwrap();
            assert!(masks.active_regions().is_empty());
        }

        let vds_recs: Vec<_> = transport
            .records()
            .into_iter()
            .filter(|r| r.dev == KernelDev::VideoSprite)
            .collect();
        let cmds: Vec<u32> = vds_recs.iter().map(|r| r.cmd).collect();
        assert_eq!(
            cmds,
            vec![
                VDS_USER_CMD_RESET,
                VDS_USER_CMD_CFG_MAX,
                VDS_USER_CMD_OPEN,
                VDS_USER_CMD_SET_MASK_ATTR,
                VDS_USER_CMD_START,
                VDS_USER_CMD_SET_MASK_ATTR,
                VDS_USER_CMD_START,
                VDS_USER_CMD_STOP,
                VDS_USER_CMD_CLOSE,
            ]
        );

        // Verify planar X/Y packing on first SET_MASK_ATTR (`0x0d`, 84 B):
        // word 5=type(1), word 6=color, word 7=alpha, words 8..11=x[0..3], words 12..15=y[0..3], word 16=thick(0).
        let set0 = &vds_recs[3];
        assert_eq!(set0.payload.len(), 0x54);
        assert_eq!(set0.param_id, VDS_PHASE_IME_MASK);
        let word = |idx: usize| -> u32 {
            u32::from_le_bytes(set0.payload[idx * 4..(idx + 1) * 4].try_into().unwrap())
        };
        assert_eq!(word(0), VDS_USER_MAGIC);
        assert_eq!(word(1), VDS_USER_CMD_SET_MASK_ATTR);
        assert_eq!(word(2), VDS_PHASE_IME_MASK);
        assert_eq!(word(3), 2); // rgn
        assert_eq!(word(4), 0); // vid
        assert_eq!(word(5), nvt_hdal_sys::HD_OSG_MASK_TYPE_SOLID);
        assert_eq!(word(6), 0x0011_2233);
        assert_eq!(word(7), 200);
        // Planar X: [100, 500, 500, 100]
        assert_eq!([word(8), word(9), word(10), word(11)], [100, 500, 500, 100]);
        // Planar Y: [200, 200, 500, 500]
        assert_eq!(
            [word(12), word(13), word(14), word(15)],
            [200, 200, 500, 500]
        );
        assert_eq!(word(16), 0); // thick
    }

    #[test]
    fn direct_live_reconfigure_rc_gop_and_frc() {
        use crate::pipeline::{HdalContext, LiveRateControl, VideoEnc, VideoProc};
        use nvt_hdal_sys::{
            HD_CODEC_TYPE_H265, HD_H265E_CABAC_CODING, HD_H265E_LEVEL_5_0, HD_H265E_MAIN_PROFILE,
            HD_VIDEO_PXLFMT_YUV420, HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0, HD_VIDEOPROC_0_IN_0,
            HD_VIDEOPROC_0_OUT_4, HdVideoencOutH26x, hd_video_frc_ratio,
        };
        use std::sync::Arc;

        let transport = MockKernelTransport::new();
        let backend = Arc::new(DirectIoctlBackend::new(transport.clone()));
        {
            let ctx = HdalContext::init(Arc::clone(&backend)).unwrap();
            let proc = VideoProc::init(&ctx).unwrap();
            let enc = VideoEnc::init(&ctx).unwrap();

            let proc_main = proc
                .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_4)
                .unwrap();
            let r_proc = proc_main.start().unwrap();
            let proc_ctrl = r_proc.control_handle();

            let enc_main = enc
                .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
                .unwrap();
            enc_main
                .set_path_config(&HdVideoencPathConfig {
                    codec_type: HD_CODEC_TYPE_H265,
                    max_dim: HdDim { w: 3840, h: 2160 },
                    max_bitrate: 8_000_000,
                    enc_buf_ms: 3000,
                    isp_id: nvt_hdal_sys::HD_VIDEOENC_ISP_ID_IGNORE,
                    ..Default::default()
                })
                .unwrap();
            enc_main
                .set_in(&HdVideoencIn {
                    dim: HdDim { w: 3840, h: 2160 },
                    pxl_fmt: HD_VIDEO_PXLFMT_YUV420,
                    dir: 0,
                    frc: 0,
                })
                .unwrap();
            enc_main
                .set_out_h26x(&HdVideoencOutH26x {
                    codec_type: HD_CODEC_TYPE_H265,
                    gop_num: 50,
                    profile: HD_H265E_MAIN_PROFILE,
                    level_idc: HD_H265E_LEVEL_5_0,
                    entropy_mode: HD_H265E_CABAC_CODING,
                    ..Default::default()
                })
                .unwrap();
            let r_enc = enc_main.start_and_mmap().unwrap();
            let enc_ctrl = r_enc.control_handle();

            // Live output FPS decimation on videoproc OUT_4 (`0x008b_0004`): 15/25 fps.
            proc_ctrl.update_out_frc(15, 25).unwrap();
            // Live atomic GOP=30 + IN_FRC(15/25) + CBR(4 Mbps @ 15 fps) on videoenc OUT_0.
            enc_ctrl
                .reconfigure_stream(
                    Some(LiveRateControl::cbr(4_000_000, 15)),
                    Some(30),
                    Some((15, 25)),
                )
                .unwrap();
        }

        let recs = transport.records();
        // Verify videoproc OUT_4 received `0x1013` with `(15 << 16) | 25`.
        let expected_frc = hd_video_frc_ratio(15, 25);
        assert!(recs.iter().any(|r| {
            r.path_id == 0x008b_0004
                && r.param_id == ISF_PARAM_VDO_FPS
                && r.payload.len() == 4
                && u32::from_le_bytes(r.payload[0..4].try_into().unwrap()) == expected_frc
        }));
        // Verify live GOP update issued `VDOENC_PARAM_GOP_ONSTART` (`0xf04e`) = 30.
        assert!(recs.iter().any(|r| {
            r.cmd == ISF_FLOW_IOC_SET_PARAM
                && r.path_id == 0x010b_0000
                && r.param_id == VDOENC_PARAM_GOP_ONSTART
                && u32::from_le_bytes(r.payload[12..16].try_into().unwrap()) == 30
        }));
        // Verify `HD_VIDEOENC_PARAM_IN_FRC` issued `0x1013` on `0x010b_0080`.
        assert!(recs.iter().any(|r| {
            r.path_id == 0x010b_0080
                && r.param_id == ISF_PARAM_VDO_FPS
                && r.payload.len() == 4
                && u32::from_le_bytes(r.payload[0..4].try_into().unwrap()) == expected_frc
        }));
        // Verify `VDOENC_PARAM_CBR` (`0xf018`, 80 B) picked up new byte_rate (500_000), frame_rate (15_000), gop (30).
        let cbr = recs
            .iter()
            .rev()
            .find(|r| r.path_id == 0x010b_0000 && r.param_id == VDOENC_PARAM_CBR)
            .expect("CBR struct recorded");
        assert_eq!(cbr.payload.len(), 0x50);
        assert_eq!(
            u32::from_le_bytes(cbr.payload[0x08..0x0c].try_into().unwrap()),
            500_000
        );
        assert_eq!(
            u32::from_le_bytes(cbr.payload[0x0c..0x10].try_into().unwrap()),
            15_000
        );
        assert_eq!(
            u32::from_le_bytes(cbr.payload[0x10..0x14].try_into().unwrap()),
            30
        );
    }

    #[test]
    fn lp64_mem_init_config_translation_and_wire_constants() {
        let cfg = crate::pipeline::default_dual_stream_pools();
        let wire64 = translate_mem_init_config_64(&cfg).unwrap();
        assert_eq!(core::mem::size_of_val(&wire64), 0xc10);
        assert_eq!(
            wire64.max_pools_hdr,
            nvt_hdal_sys::NVTMPP_WIRE_MAX_POOLS_HDR
        );
        assert_eq!(wire64.pools[0].pool_type, HD_COMMON_MEM_COMMON_POOL);
        assert_eq!(wire64.pools[0].ddr_id, 0);
        assert_eq!(
            wire64.pools[0].blk_size,
            u64::from(nvt_hdal_sys::POOL_BLK_RAW12_4K)
        );
        assert_eq!(wire64.pools[0].blk_cnt, 3);

        // Verify verified NS02302 LP64 ioctl numbers (`[V-NT18-REF]`).
        assert_eq!(nvt_hdal_sys::ISF_FLOW_IOC_SET_PARAM_64, 0xc020_4905);
        assert_eq!(nvt_hdal_sys::ISF_FLOW_IOC_GET_PARAM_64, 0xc020_4906);
        assert_eq!(nvt_hdal_sys::ISF_FLOW_IOC_RELEASE_DATA_64, 0xc020_490a);
        assert_eq!(nvt_hdal_sys::ISF_FLOW_IOC_PULL_DATA_64, 0xc020_490c);
        assert_eq!(nvt_hdal_sys::NVTMPP_IOC_VB_SET_CONF_64, 0xcc10_5000);
        assert_eq!(nvt_hdal_sys::NVTMPP_IOC_VB_GET_BLOCK_64, 0xc018_5006);
        assert_eq!(nvt_hdal_sys::NVTMPP_IOC_VB_REL_BLOCK_64, 0xc010_5007);
        assert_eq!(nvt_hdal_sys::NVTMPP_IOC_VB_BLK2PA_64, 0xc010_5008);
        assert_eq!(nvt_hdal_sys::NVTMPP_IOC_VB_CACHE_SYNC_64, 0xc018_500c);
    }
}
