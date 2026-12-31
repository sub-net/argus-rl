//! Backend trait abstracting raw HDAL calls, plus the dynamic `libhdal.so` implementation.

use core::ffi::{CStr, c_void};
use std::ffi::CString;
use std::os::unix::ffi::OsStrExt;
use std::path::Path;

use nvt_hdal_sys::{
    HdAudioBs, HdAudioFrame, HdCommonMemInitConfig, HdCommonMemVbBlk, HdPathId, HdResult,
    HdVideoencBs, HdalApi, md::HdVideoFrame,
};

use crate::error::{HdalError, Result};

/// Low-level HDAL backend contract implemented by `LibHdalBackend` and `MockBackend`.
///
/// # Safety
/// Implementations must uphold the C ABI pointer validity requirements of the
/// underlying HDAL functions.
pub trait HdalBackend: Send + Sync + 'static {
    fn common_init(&self, sys_config_id: u32) -> HdResult;
    fn common_uninit(&self) -> HdResult;
    fn common_mem_init(&self, cfg: &HdCommonMemInitConfig) -> HdResult;
    fn common_mem_uninit(&self) -> HdResult;
    fn common_mem_mmap(&self, mem_type: i32, phy_addr: u32, size: usize) -> *mut c_void;
    /// # Safety
    /// `vir_addr` must be a mapping returned by `common_mem_mmap` with length `size`.
    unsafe fn common_mem_munmap(&self, vir_addr: *mut c_void, size: usize) -> HdResult;
    /// # Safety
    /// `vir_addr..vir_addr + size` must be a valid mapped DMA range.
    unsafe fn common_mem_flush_cache(&self, vir_addr: *mut c_void, size: u32) -> HdResult;
    fn common_mem_get_block(&self, pool_type: u32, blk_size: u32, ddr_id: u32) -> HdCommonMemVbBlk;
    fn common_mem_blk2pa(&self, blk: HdCommonMemVbBlk) -> u32;
    fn common_mem_release_block(&self, blk: HdCommonMemVbBlk) -> HdResult;

    fn videocap_init(&self) -> HdResult;
    fn videocap_uninit(&self) -> HdResult;
    fn videocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult;
    fn videocap_close(&self, path_id: HdPathId) -> HdResult;
    /// # Safety
    /// `val` must point to a valid struct matching `param_id`.
    unsafe fn videocap_set(&self, path_id: HdPathId, param_id: u32, val: *const c_void)
    -> HdResult;
    /// # Safety
    /// `val` must point to writable memory matching `param_id`.
    unsafe fn videocap_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
    fn videocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult;
    fn videocap_unbind(&self, out_id: HdPathId) -> HdResult;
    fn videocap_start(&self, path_id: HdPathId) -> HdResult;
    fn videocap_stop(&self, path_id: HdPathId) -> HdResult;

    fn videoproc_init(&self) -> HdResult;
    fn videoproc_uninit(&self) -> HdResult;
    fn videoproc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId)
    -> HdResult;
    fn videoproc_close(&self, path_id: HdPathId) -> HdResult;
    /// # Safety
    /// `val` must point to a valid struct matching `param_id`.
    unsafe fn videoproc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult;
    /// # Safety
    /// `val` must point to writable memory matching `param_id`.
    unsafe fn videoproc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
    fn videoproc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult;
    fn videoproc_unbind(&self, out_id: HdPathId) -> HdResult;
    fn videoproc_start(&self, path_id: HdPathId) -> HdResult;
    fn videoproc_stop(&self, path_id: HdPathId) -> HdResult;
    fn videoproc_pull_out_buf(
        &self,
        path_id: HdPathId,
        frame: &mut HdVideoFrame,
        wait_ms: i32,
    ) -> HdResult;
    fn videoproc_release_out_buf(&self, path_id: HdPathId, frame: &HdVideoFrame) -> HdResult;

    fn videoenc_init(&self) -> HdResult;
    fn videoenc_uninit(&self) -> HdResult;
    fn videoenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult;
    fn videoenc_close(&self, path_id: HdPathId) -> HdResult;
    /// # Safety
    /// `val` must point to a valid struct matching `param_id`.
    unsafe fn videoenc_set(&self, path_id: HdPathId, param_id: u32, val: *const c_void)
    -> HdResult;
    /// Mutable `videoenc_set` for IN/OUT parameters such as `HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT`.
    ///
    /// # Safety
    /// `val` must point to a valid, writable struct matching `param_id`.
    unsafe fn videoenc_set_mut(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *mut c_void,
    ) -> HdResult;
    /// # Safety
    /// `val` must point to writable memory matching `param_id`.
    unsafe fn videoenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
    fn videoenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult;
    fn videoenc_unbind(&self, out_id: HdPathId) -> HdResult;
    fn videoenc_start(&self, path_id: HdPathId) -> HdResult;
    fn videoenc_stop(&self, path_id: HdPathId) -> HdResult;
    fn videoenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdVideoencBs,
        wait_ms: i32,
    ) -> HdResult;
    fn videoenc_release_out_buf(&self, path_id: HdPathId, bs: &HdVideoencBs) -> HdResult;

    fn audiocap_init(&self) -> HdResult;
    fn audiocap_uninit(&self) -> HdResult;
    fn audiocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult;
    fn audiocap_close(&self, path_id: HdPathId) -> HdResult;
    /// # Safety
    /// `val` must point to a valid struct matching `param_id`.
    unsafe fn audiocap_set(&self, path_id: HdPathId, param_id: u32, val: *const c_void)
    -> HdResult;
    /// # Safety
    /// `val` must point to writable memory matching `param_id`.
    unsafe fn audiocap_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
    fn audiocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult;
    fn audiocap_unbind(&self, out_id: HdPathId) -> HdResult;
    fn audiocap_start(&self, path_id: HdPathId) -> HdResult;
    fn audiocap_stop(&self, path_id: HdPathId) -> HdResult;
    fn audiocap_pull_out_buf(
        &self,
        path_id: HdPathId,
        frame: &mut HdAudioFrame,
        wait_ms: i32,
    ) -> HdResult;
    fn audiocap_release_out_buf(&self, path_id: HdPathId, frame: &HdAudioFrame) -> HdResult;

    fn audioenc_init(&self) -> HdResult;
    fn audioenc_uninit(&self) -> HdResult;
    fn audioenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult;
    fn audioenc_close(&self, path_id: HdPathId) -> HdResult;
    /// # Safety
    /// `val` must point to a valid struct matching `param_id`.
    unsafe fn audioenc_set(&self, path_id: HdPathId, param_id: u32, val: *const c_void)
    -> HdResult;
    /// # Safety
    /// `val` must point to writable memory matching `param_id`.
    unsafe fn audioenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
    fn audioenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult;
    fn audioenc_unbind(&self, out_id: HdPathId) -> HdResult;
    fn audioenc_start(&self, path_id: HdPathId) -> HdResult;
    fn audioenc_stop(&self, path_id: HdPathId) -> HdResult;
    fn audioenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdAudioBs,
        wait_ms: i32,
    ) -> HdResult;
    fn audioenc_release_out_buf(&self, path_id: HdPathId, bs: &HdAudioBs) -> HdResult;
}

/// Live backend backed by dynamically loaded `libhdal.so`.
pub struct LibHdalBackend {
    api: HdalApi,
}

impl LibHdalBackend {
    /// Loads `libhdal.so` (or a custom filesystem path if `Some`).
    pub fn load(path: Option<&Path>) -> Result<Self> {
        let cpath = match path {
            Some(p) => Some(
                CString::new(p.as_os_str().as_bytes())
                    .map_err(|_| HdalError::InvalidPath(p.display().to_string()))?,
            ),
            None => None,
        };
        Self::load_cstr(cpath.as_deref())
    }

    /// Loads `libhdal.so` from an optional `&CStr`.
    pub fn load_cstr(path: Option<&CStr>) -> Result<Self> {
        Ok(Self {
            api: HdalApi::load(path)?,
        })
    }

    /// Returns the underlying loaded `HdalApi` symbol table.
    pub fn api(&self) -> &HdalApi {
        &self.api
    }
}

impl HdalBackend for LibHdalBackend {
    fn common_init(&self, sys_config_id: u32) -> HdResult {
        let rc = unsafe { (self.api.hd_common_init)(sys_config_id) };
        if rc == nvt_hdal_sys::HD_OK
            && let Some(sysconfig) = self.api.hd_common_sysconfig
        {
            // Keep `cnn_shared_sram` on `cnn_sram_cnn` so CNN0 NPU can run concurrently
            // with 4K `VIDEOPROC` DCE (`09` §1.1, `13` §4 `[V]`).
            let _ = unsafe {
                sysconfig(
                    0,
                    nvt_hdal_sys::VDOPRC_INIT_P2_KEEP_CNN_SRAM,
                    0,
                    nvt_hdal_sys::HD_COMMON_SYSCONFIG_VDOPRC_CNN_MASK,
                )
            };
        }
        rc
    }
    fn common_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_common_uninit)() }
    }
    fn common_mem_init(&self, cfg: &HdCommonMemInitConfig) -> HdResult {
        unsafe { (self.api.hd_common_mem_init)(cfg as *const _) }
    }
    fn common_mem_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_common_mem_uninit)() }
    }
    fn common_mem_mmap(&self, mem_type: i32, phy_addr: u32, size: usize) -> *mut c_void {
        unsafe { (self.api.hd_common_mem_mmap)(mem_type, phy_addr, size) }
    }
    unsafe fn common_mem_munmap(&self, vir_addr: *mut c_void, size: usize) -> HdResult {
        unsafe { (self.api.hd_common_mem_munmap)(vir_addr, size) }
    }
    unsafe fn common_mem_flush_cache(&self, vir_addr: *mut c_void, size: u32) -> HdResult {
        unsafe { (self.api.hd_common_mem_flush_cache)(vir_addr, size) }
    }
    fn common_mem_get_block(&self, pool_type: u32, blk_size: u32, ddr_id: u32) -> HdCommonMemVbBlk {
        unsafe { (self.api.hd_common_mem_get_block)(pool_type, blk_size, ddr_id) }
    }
    fn common_mem_blk2pa(&self, blk: HdCommonMemVbBlk) -> u32 {
        unsafe { (self.api.hd_common_mem_blk2pa)(blk) }
    }
    fn common_mem_release_block(&self, blk: HdCommonMemVbBlk) -> HdResult {
        unsafe { (self.api.hd_common_mem_release_block)(blk) }
    }

    fn videocap_init(&self) -> HdResult {
        unsafe { (self.api.hd_videocap_init)() }
    }
    fn videocap_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_videocap_uninit)() }
    }
    fn videocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        unsafe { (self.api.hd_videocap_open)(in_id, out_id, path_id as *mut _) }
    }
    fn videocap_close(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videocap_close)(path_id) }
    }
    unsafe fn videocap_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        unsafe { (self.api.hd_videocap_set)(path_id, param_id, val.cast_mut()) }
    }
    unsafe fn videocap_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        unsafe { (self.api.hd_videocap_get)(path_id, param_id, val) }
    }
    fn videocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videocap_bind)(out_id, dest_in_id) }
    }
    fn videocap_unbind(&self, out_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videocap_unbind)(out_id) }
    }
    fn videocap_start(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videocap_start)(path_id) }
    }
    fn videocap_stop(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videocap_stop)(path_id) }
    }

    fn videoproc_init(&self) -> HdResult {
        unsafe { (self.api.hd_videoproc_init)() }
    }
    fn videoproc_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_videoproc_uninit)() }
    }
    fn videoproc_open(
        &self,
        in_id: HdPathId,
        out_id: HdPathId,
        path_id: &mut HdPathId,
    ) -> HdResult {
        unsafe { (self.api.hd_videoproc_open)(in_id, out_id, path_id as *mut _) }
    }
    fn videoproc_close(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoproc_close)(path_id) }
    }
    unsafe fn videoproc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        unsafe { (self.api.hd_videoproc_set)(path_id, param_id, val.cast_mut()) }
    }
    unsafe fn videoproc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        unsafe { (self.api.hd_videoproc_get)(path_id, param_id, val) }
    }
    fn videoproc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoproc_bind)(out_id, dest_in_id) }
    }
    fn videoproc_unbind(&self, out_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoproc_unbind)(out_id) }
    }
    fn videoproc_start(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoproc_start)(path_id) }
    }
    fn videoproc_stop(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoproc_stop)(path_id) }
    }
    fn videoproc_pull_out_buf(
        &self,
        path_id: HdPathId,
        frame: &mut HdVideoFrame,
        wait_ms: i32,
    ) -> HdResult {
        unsafe { (self.api.hd_videoproc_pull_out_buf)(path_id, frame as *mut _, wait_ms) }
    }
    fn videoproc_release_out_buf(&self, path_id: HdPathId, frame: &HdVideoFrame) -> HdResult {
        unsafe { (self.api.hd_videoproc_release_out_buf)(path_id, frame as *const _) }
    }

    fn videoenc_init(&self) -> HdResult {
        unsafe { (self.api.hd_videoenc_init)() }
    }
    fn videoenc_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_videoenc_uninit)() }
    }
    fn videoenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoenc_open)(in_id, out_id, path_id as *mut _) }
    }
    fn videoenc_close(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoenc_close)(path_id) }
    }
    unsafe fn videoenc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        unsafe { (self.api.hd_videoenc_set)(path_id, param_id, val.cast_mut()) }
    }
    unsafe fn videoenc_set_mut(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *mut c_void,
    ) -> HdResult {
        unsafe { (self.api.hd_videoenc_set)(path_id, param_id, val) }
    }
    unsafe fn videoenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        unsafe { (self.api.hd_videoenc_get)(path_id, param_id, val) }
    }
    fn videoenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoenc_bind)(out_id, dest_in_id) }
    }
    fn videoenc_unbind(&self, out_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoenc_unbind)(out_id) }
    }
    fn videoenc_start(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoenc_start)(path_id) }
    }
    fn videoenc_stop(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_videoenc_stop)(path_id) }
    }
    fn videoenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdVideoencBs,
        wait_ms: i32,
    ) -> HdResult {
        unsafe { (self.api.hd_videoenc_pull_out_buf)(path_id, bs as *mut _, wait_ms) }
    }
    fn videoenc_release_out_buf(&self, path_id: HdPathId, bs: &HdVideoencBs) -> HdResult {
        unsafe { (self.api.hd_videoenc_release_out_buf)(path_id, bs as *const _) }
    }

    fn audiocap_init(&self) -> HdResult {
        unsafe { (self.api.hd_audiocap_init)() }
    }
    fn audiocap_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_audiocap_uninit)() }
    }
    fn audiocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        unsafe { (self.api.hd_audiocap_open)(in_id, out_id, path_id as *mut _) }
    }
    fn audiocap_close(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audiocap_close)(path_id) }
    }
    unsafe fn audiocap_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        unsafe { (self.api.hd_audiocap_set)(path_id, param_id, val.cast_mut()) }
    }
    unsafe fn audiocap_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        unsafe { (self.api.hd_audiocap_get)(path_id, param_id, val) }
    }
    fn audiocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audiocap_bind)(out_id, dest_in_id) }
    }
    fn audiocap_unbind(&self, out_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audiocap_unbind)(out_id) }
    }
    fn audiocap_start(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audiocap_start)(path_id) }
    }
    fn audiocap_stop(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audiocap_stop)(path_id) }
    }
    fn audiocap_pull_out_buf(
        &self,
        path_id: HdPathId,
        frame: &mut HdAudioFrame,
        wait_ms: i32,
    ) -> HdResult {
        unsafe { (self.api.hd_audiocap_pull_out_buf)(path_id, frame as *mut _, wait_ms) }
    }
    fn audiocap_release_out_buf(&self, path_id: HdPathId, frame: &HdAudioFrame) -> HdResult {
        unsafe { (self.api.hd_audiocap_release_out_buf)(path_id, frame as *const _) }
    }

    fn audioenc_init(&self) -> HdResult {
        unsafe { (self.api.hd_audioenc_init)() }
    }
    fn audioenc_uninit(&self) -> HdResult {
        unsafe { (self.api.hd_audioenc_uninit)() }
    }
    fn audioenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        unsafe { (self.api.hd_audioenc_open)(in_id, out_id, path_id as *mut _) }
    }
    fn audioenc_close(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audioenc_close)(path_id) }
    }
    unsafe fn audioenc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        unsafe { (self.api.hd_audioenc_set)(path_id, param_id, val.cast_mut()) }
    }
    unsafe fn audioenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        unsafe { (self.api.hd_audioenc_get)(path_id, param_id, val) }
    }
    fn audioenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audioenc_bind)(out_id, dest_in_id) }
    }
    fn audioenc_unbind(&self, out_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audioenc_unbind)(out_id) }
    }
    fn audioenc_start(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audioenc_start)(path_id) }
    }
    fn audioenc_stop(&self, path_id: HdPathId) -> HdResult {
        unsafe { (self.api.hd_audioenc_stop)(path_id) }
    }
    fn audioenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdAudioBs,
        wait_ms: i32,
    ) -> HdResult {
        unsafe { (self.api.hd_audioenc_pull_out_buf)(path_id, bs as *mut _, wait_ms) }
    }
    fn audioenc_release_out_buf(&self, path_id: HdPathId, bs: &HdAudioBs) -> HdResult {
        unsafe { (self.api.hd_audioenc_release_out_buf)(path_id, bs as *const _) }
    }
}
