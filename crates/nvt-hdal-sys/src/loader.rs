//! Runtime dynamic loader for `libhdal.so` via raw `libc::dlopen` / `libc::dlsym`.

use core::ffi::{CStr, c_void};
use core::fmt;

use crate::audio::{HdAudioBs, HdAudioFrame};
use crate::md::HdVideoFrame;
use crate::types::{
    DEFAULT_HDAL_LIB_PATH, FALLBACK_HDAL_LIB_NAME, HdCommonMemInitConfig, HdCommonMemVbBlk,
    HdPathId, HdResult, HdVideoencBs,
};

/// Error returned when `libhdal.so` cannot be opened or lacks a required symbol.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HdalLoadError {
    DlOpenFailed {
        library: String,
        message: String,
    },
    MissingSymbol {
        symbol: &'static str,
        message: String,
    },
}

impl fmt::Display for HdalLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DlOpenFailed { library, message } => {
                write!(f, "dlopen({library}) failed: {message}")
            }
            Self::MissingSymbol { symbol, message } => {
                write!(f, "dlsym({symbol}) failed: {message}")
            }
        }
    }
}

impl std::error::Error for HdalLoadError {}

// ---------------------------------------------------------------------------
// Function pointer typedefs
// ---------------------------------------------------------------------------

// Verified against `04` §4, `07` §1/§3.3/§4, and `11` §2.1/§2.3 `[V]`.
pub type FnHdCommonInit = unsafe extern "C" fn(sys_config_id: u32) -> HdResult;
pub type FnHdCommonUninit = unsafe extern "C" fn() -> HdResult;
/// Configures global HDAL system flags (e.g. `VIDEOPROC` shared CNN/DCE SRAM mux; `09` §1.1, `13` §4). `[V]`
pub type FnHdCommonSysconfig =
    unsafe extern "C" fn(vcap_cfg: u32, vprc_cfg: u32, reserved: u32, vprc_mask: u32) -> HdResult;
pub type FnHdCommonMemInit = unsafe extern "C" fn(cfg: *const HdCommonMemInitConfig) -> HdResult;
pub type FnHdCommonMemUninit = unsafe extern "C" fn() -> HdResult;
pub type FnHdCommonMemMmap =
    unsafe extern "C" fn(mem_type: i32, phy_addr: u32, size: usize) -> *mut c_void;
pub type FnHdCommonMemMunmap = unsafe extern "C" fn(vir_addr: *mut c_void, size: usize) -> HdResult;
pub type FnHdCommonMemFlushCache =
    unsafe extern "C" fn(vir_addr: *mut c_void, size: u32) -> HdResult;
/// Allocates a block from an initialized `nvtmpp` pool (`04` §3, `05` §4, `10` §4). `[V]`
pub type FnHdCommonMemGetBlock =
    unsafe extern "C" fn(pool_type: u32, blk_size: u32, ddr_id: u32) -> HdCommonMemVbBlk;
/// Translates an `nvtmpp` block handle to its physical address (`04` §3, `05` §4, `10` §4). `[V]`
pub type FnHdCommonMemBlk2Pa = unsafe extern "C" fn(blk: HdCommonMemVbBlk) -> u32;
/// Releases an `nvtmpp` block handle back to its pool (`04` §3, `05` §4, `10` §4). `[V]`
pub type FnHdCommonMemReleaseBlock = unsafe extern "C" fn(blk: HdCommonMemVbBlk) -> HdResult;
// TODO(side-a): confirm exact C parameter order/types of `hd_common_mem_alloc` / `free` if needed
// (stock `IPC_56064M8MP` snapshots use `get_block` + `blk2pa` + `mmap` + `release_block`).
pub type FnHdCommonMemAlloc = unsafe extern "C" fn(
    name: *const libc::c_char,
    phy_addr: *mut u32,
    vir_addr: *mut *mut c_void,
    size: u32,
    ddr_id: u32,
) -> HdResult;
pub type FnHdCommonMemFree = unsafe extern "C" fn(phy_addr: u32, vir_addr: *mut c_void) -> HdResult;
pub type FnHdGetTimeMs = unsafe extern "C" fn() -> u64;
pub type FnHdGetTimeUs = unsafe extern "C" fn() -> u64;

pub type FnHdModInit = unsafe extern "C" fn() -> HdResult;
pub type FnHdModUninit = unsafe extern "C" fn() -> HdResult;
pub type FnHdPathOpen =
    unsafe extern "C" fn(in_id: HdPathId, out_id: HdPathId, path_id: *mut HdPathId) -> HdResult;
pub type FnHdPathClose = unsafe extern "C" fn(path_id: HdPathId) -> HdResult;
/// Matches C `void *value` (`05` §1, `07` §1); required for IN/OUT params like `TRIG_SNAPSHOT`. `[V]`
pub type FnHdPathSet =
    unsafe extern "C" fn(path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
pub type FnHdPathGet =
    unsafe extern "C" fn(path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult;
/// Connects `src_out_id` to `dst_in_id` (`07` §1, `09` §5, `11` §2.3). `[V]`
pub type FnHdPathBind = unsafe extern "C" fn(src_out_id: HdPathId, dst_in_id: HdPathId) -> HdResult;
/// Disconnects `src_out_id` (1-arg C ABI; sends `0xfff0` on `0xc00c4901`; `07` §1/§4, `11` §2.3). `[V]`
pub type FnHdPathUnbind = unsafe extern "C" fn(src_out_id: HdPathId) -> HdResult;
pub type FnHdPathStart = unsafe extern "C" fn(path_id: HdPathId) -> HdResult;
pub type FnHdPathStop = unsafe extern "C" fn(path_id: HdPathId) -> HdResult;

pub type FnHdVideoprocPullOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, frame: *mut HdVideoFrame, wait_ms: i32) -> HdResult;
pub type FnHdVideoprocReleaseOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, frame: *const HdVideoFrame) -> HdResult;

pub type FnHdVideoencPullOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, bs: *mut HdVideoencBs, wait_ms: i32) -> HdResult;
pub type FnHdVideoencReleaseOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, bs: *const HdVideoencBs) -> HdResult;

pub type FnHdAudiocapPullOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, frame: *mut HdAudioFrame, wait_ms: i32) -> HdResult;
pub type FnHdAudiocapReleaseOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, frame: *const HdAudioFrame) -> HdResult;
pub type FnHdAudioencPushInBuf = unsafe extern "C" fn(
    path_id: HdPathId,
    in_frame: *const HdAudioFrame,
    user_out_bs: *mut HdAudioBs,
    wait_ms: i32,
) -> HdResult;
pub type FnHdAudioencPullOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, bs: *mut HdAudioBs, wait_ms: i32) -> HdResult;
pub type FnHdAudioencReleaseOutBuf =
    unsafe extern "C" fn(path_id: HdPathId, bs: *const HdAudioBs) -> HdResult;

/// Loaded `libhdal.so` symbol table. Closed automatically on `Drop`.
pub struct HdalApi {
    handle: *mut c_void,

    // Common & memory
    pub hd_common_init: FnHdCommonInit,
    pub hd_common_uninit: FnHdCommonUninit,
    pub hd_common_sysconfig: Option<FnHdCommonSysconfig>,
    pub hd_common_mem_init: FnHdCommonMemInit,
    pub hd_common_mem_uninit: FnHdCommonMemUninit,
    pub hd_common_mem_mmap: FnHdCommonMemMmap,
    pub hd_common_mem_munmap: FnHdCommonMemMunmap,
    pub hd_common_mem_flush_cache: FnHdCommonMemFlushCache,
    pub hd_common_mem_get_block: FnHdCommonMemGetBlock,
    pub hd_common_mem_blk2pa: FnHdCommonMemBlk2Pa,
    pub hd_common_mem_release_block: FnHdCommonMemReleaseBlock,
    pub hd_common_mem_alloc: FnHdCommonMemAlloc,
    pub hd_common_mem_free: FnHdCommonMemFree,
    pub hd_gettime_ms: FnHdGetTimeMs,
    pub hd_gettime_us: FnHdGetTimeUs,

    // Videocap
    pub hd_videocap_init: FnHdModInit,
    pub hd_videocap_uninit: FnHdModUninit,
    pub hd_videocap_open: FnHdPathOpen,
    pub hd_videocap_close: FnHdPathClose,
    pub hd_videocap_set: FnHdPathSet,
    pub hd_videocap_get: FnHdPathGet,
    pub hd_videocap_bind: FnHdPathBind,
    pub hd_videocap_unbind: FnHdPathUnbind,
    pub hd_videocap_start: FnHdPathStart,
    pub hd_videocap_stop: FnHdPathStop,

    // Videoproc
    pub hd_videoproc_init: FnHdModInit,
    pub hd_videoproc_uninit: FnHdModUninit,
    pub hd_videoproc_open: FnHdPathOpen,
    pub hd_videoproc_close: FnHdPathClose,
    pub hd_videoproc_set: FnHdPathSet,
    pub hd_videoproc_get: FnHdPathGet,
    pub hd_videoproc_bind: FnHdPathBind,
    pub hd_videoproc_unbind: FnHdPathUnbind,
    pub hd_videoproc_start: FnHdPathStart,
    pub hd_videoproc_stop: FnHdPathStop,
    pub hd_videoproc_pull_out_buf: FnHdVideoprocPullOutBuf,
    pub hd_videoproc_release_out_buf: FnHdVideoprocReleaseOutBuf,

    // Videoenc
    pub hd_videoenc_init: FnHdModInit,
    pub hd_videoenc_uninit: FnHdModUninit,
    pub hd_videoenc_open: FnHdPathOpen,
    pub hd_videoenc_close: FnHdPathClose,
    pub hd_videoenc_set: FnHdPathSet,
    pub hd_videoenc_get: FnHdPathGet,
    pub hd_videoenc_bind: FnHdPathBind,
    pub hd_videoenc_unbind: FnHdPathUnbind,
    pub hd_videoenc_start: FnHdPathStart,
    pub hd_videoenc_stop: FnHdPathStop,
    pub hd_videoenc_pull_out_buf: FnHdVideoencPullOutBuf,
    pub hd_videoenc_release_out_buf: FnHdVideoencReleaseOutBuf,

    // Audiocap (`07` §1)
    pub hd_audiocap_init: FnHdModInit,
    pub hd_audiocap_uninit: FnHdModUninit,
    pub hd_audiocap_open: FnHdPathOpen,
    pub hd_audiocap_close: FnHdPathClose,
    pub hd_audiocap_set: FnHdPathSet,
    pub hd_audiocap_get: FnHdPathGet,
    pub hd_audiocap_bind: FnHdPathBind,
    pub hd_audiocap_unbind: FnHdPathUnbind,
    pub hd_audiocap_start: FnHdPathStart,
    pub hd_audiocap_stop: FnHdPathStop,
    pub hd_audiocap_pull_out_buf: FnHdAudiocapPullOutBuf,
    pub hd_audiocap_release_out_buf: FnHdAudiocapReleaseOutBuf,

    // Audioenc (`07` §1)
    pub hd_audioenc_init: FnHdModInit,
    pub hd_audioenc_uninit: FnHdModUninit,
    pub hd_audioenc_open: FnHdPathOpen,
    pub hd_audioenc_close: FnHdPathClose,
    pub hd_audioenc_set: FnHdPathSet,
    pub hd_audioenc_get: FnHdPathGet,
    pub hd_audioenc_bind: FnHdPathBind,
    pub hd_audioenc_unbind: FnHdPathUnbind,
    pub hd_audioenc_start: FnHdPathStart,
    pub hd_audioenc_stop: FnHdPathStop,
    pub hd_audioenc_push_in_buf: FnHdAudioencPushInBuf,
    pub hd_audioenc_pull_out_buf: FnHdAudioencPullOutBuf,
    pub hd_audioenc_release_out_buf: FnHdAudioencReleaseOutBuf,
}

// SAFETY: `HdalApi` holds immutable function pointers and a process-wide dlopen handle
// released only once in `Drop` after all users have dropped their `Arc<HdalApi>`.
unsafe impl Send for HdalApi {}
unsafe impl Sync for HdalApi {}

impl Drop for HdalApi {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: `self.handle` was returned by `libc::dlopen` and is closed once here.
            unsafe {
                libc::dlclose(self.handle);
            }
            self.handle = core::ptr::null_mut();
        }
    }
}

fn last_dlerror() -> String {
    // SAFETY: `libc::dlerror()` returns either NULL or a NUL-terminated static/thread-local string.
    let err = unsafe { libc::dlerror() };
    if err.is_null() {
        "unknown dlerror".to_owned()
    } else {
        // SAFETY: non-null pointer returned by `dlerror` is a valid C string until next dl* call.
        unsafe { CStr::from_ptr(err) }
            .to_string_lossy()
            .into_owned()
    }
}

struct DlHandleGuard(*mut c_void);

impl Drop for DlHandleGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: valid dlopen handle owned exclusively by this guard.
            unsafe {
                libc::dlclose(self.0);
            }
        }
    }
}

/// Resolves a single function pointer from an open `dlopen` handle.
///
/// # Safety
/// `T` must be a function pointer type whose ABI matches the C symbol `name`.
unsafe fn load_sym<T: Copy>(handle: *mut c_void, name: &'static CStr) -> Result<T, HdalLoadError> {
    const {
        assert!(core::mem::size_of::<T>() == core::mem::size_of::<*mut c_void>());
    }
    // Clear any stale error, then look up symbol.
    // SAFETY: `handle` is a valid dlopen handle and `name` is NUL-terminated.
    let ptr = unsafe {
        let _ = libc::dlerror();
        libc::dlsym(handle, name.as_ptr())
    };
    if ptr.is_null() {
        return Err(HdalLoadError::MissingSymbol {
            symbol: name.to_str().unwrap_or("<non-utf8>"),
            message: last_dlerror(),
        });
    }
    // SAFETY: POSIX guarantees `dlsym` returns a function pointer castable from `*mut c_void`
    // and caller guarantees `T` matches the symbol's C signature.
    Ok(unsafe { core::mem::transmute_copy::<*mut c_void, T>(&ptr) })
}

impl HdalApi {
    /// Dynamically loads `/usr/lib/libhdal.so` (falling back to `"libhdal.so"`, or using an
    /// explicit `path` override) with `RTLD_NOW | RTLD_LOCAL` and resolves every required symbol.
    pub fn load(path: Option<&CStr>) -> Result<Self, HdalLoadError> {
        let raw = match path {
            Some(lib) => {
                // SAFETY: `lib` is a valid NUL-terminated C string.
                let h = unsafe { libc::dlopen(lib.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
                if h.is_null() {
                    return Err(HdalLoadError::DlOpenFailed {
                        library: lib.to_string_lossy().into_owned(),
                        message: last_dlerror(),
                    });
                }
                h
            }
            None => {
                // `04` §4 [V]: `/usr/lib/libhdal.so` has no `DT_SONAME`; try absolute path first,
                // then fall back to `"libhdal.so"` via `LD_LIBRARY_PATH` / default search dirs.
                let h = unsafe {
                    libc::dlopen(
                        DEFAULT_HDAL_LIB_PATH.as_ptr(),
                        libc::RTLD_NOW | libc::RTLD_LOCAL,
                    )
                };
                if !h.is_null() {
                    h
                } else {
                    let first_err = last_dlerror();
                    let h2 = unsafe {
                        libc::dlopen(
                            FALLBACK_HDAL_LIB_NAME.as_ptr(),
                            libc::RTLD_NOW | libc::RTLD_LOCAL,
                        )
                    };
                    if h2.is_null() {
                        let second_err = last_dlerror();
                        return Err(HdalLoadError::DlOpenFailed {
                            library: DEFAULT_HDAL_LIB_PATH.to_string_lossy().into_owned(),
                            message: format!("{first_err}; fallback libhdal.so: {second_err}"),
                        });
                    }
                    h2
                }
            }
        };
        // Ensures handle is closed if any `load_sym` call fails.
        let mut guard = DlHandleGuard(raw);
        let h = guard.0;

        // SAFETY: Each C symbol name is paired with its matching HDAL C ABI signature
        // verified in `abi-spec/data/hdal-exports.tsv` and `05..07`, `09`.
        let api = unsafe {
            Self {
                handle: h,
                hd_common_init: load_sym(h, c"hd_common_init")?,
                hd_common_uninit: load_sym(h, c"hd_common_uninit")?,
                hd_common_sysconfig: load_sym(h, c"hd_common_sysconfig").ok(),
                hd_common_mem_init: load_sym(h, c"hd_common_mem_init")?,
                hd_common_mem_uninit: load_sym(h, c"hd_common_mem_uninit")?,
                hd_common_mem_mmap: load_sym(h, c"hd_common_mem_mmap")?,
                hd_common_mem_munmap: load_sym(h, c"hd_common_mem_munmap")?,
                hd_common_mem_flush_cache: load_sym(h, c"hd_common_mem_flush_cache")?,
                hd_common_mem_get_block: load_sym(h, c"hd_common_mem_get_block")?,
                hd_common_mem_blk2pa: load_sym(h, c"hd_common_mem_blk2pa")?,
                hd_common_mem_release_block: load_sym(h, c"hd_common_mem_release_block")?,
                hd_common_mem_alloc: load_sym(h, c"hd_common_mem_alloc")?,
                hd_common_mem_free: load_sym(h, c"hd_common_mem_free")?,
                hd_gettime_ms: load_sym(h, c"hd_gettime_ms")?,
                hd_gettime_us: load_sym(h, c"hd_gettime_us")?,

                hd_videocap_init: load_sym(h, c"hd_videocap_init")?,
                hd_videocap_uninit: load_sym(h, c"hd_videocap_uninit")?,
                hd_videocap_open: load_sym(h, c"hd_videocap_open")?,
                hd_videocap_close: load_sym(h, c"hd_videocap_close")?,
                hd_videocap_set: load_sym(h, c"hd_videocap_set")?,
                hd_videocap_get: load_sym(h, c"hd_videocap_get")?,
                hd_videocap_bind: load_sym(h, c"hd_videocap_bind")?,
                hd_videocap_unbind: load_sym(h, c"hd_videocap_unbind")?,
                hd_videocap_start: load_sym(h, c"hd_videocap_start")?,
                hd_videocap_stop: load_sym(h, c"hd_videocap_stop")?,

                hd_videoproc_init: load_sym(h, c"hd_videoproc_init")?,
                hd_videoproc_uninit: load_sym(h, c"hd_videoproc_uninit")?,
                hd_videoproc_open: load_sym(h, c"hd_videoproc_open")?,
                hd_videoproc_close: load_sym(h, c"hd_videoproc_close")?,
                hd_videoproc_set: load_sym(h, c"hd_videoproc_set")?,
                hd_videoproc_get: load_sym(h, c"hd_videoproc_get")?,
                hd_videoproc_bind: load_sym(h, c"hd_videoproc_bind")?,
                hd_videoproc_unbind: load_sym(h, c"hd_videoproc_unbind")?,
                hd_videoproc_start: load_sym(h, c"hd_videoproc_start")?,
                hd_videoproc_stop: load_sym(h, c"hd_videoproc_stop")?,
                hd_videoproc_pull_out_buf: load_sym(h, c"hd_videoproc_pull_out_buf")?,
                hd_videoproc_release_out_buf: load_sym(h, c"hd_videoproc_release_out_buf")?,

                hd_videoenc_init: load_sym(h, c"hd_videoenc_init")?,
                hd_videoenc_uninit: load_sym(h, c"hd_videoenc_uninit")?,
                hd_videoenc_open: load_sym(h, c"hd_videoenc_open")?,
                hd_videoenc_close: load_sym(h, c"hd_videoenc_close")?,
                hd_videoenc_set: load_sym(h, c"hd_videoenc_set")?,
                hd_videoenc_get: load_sym(h, c"hd_videoenc_get")?,
                hd_videoenc_bind: load_sym(h, c"hd_videoenc_bind")?,
                hd_videoenc_unbind: load_sym(h, c"hd_videoenc_unbind")?,
                hd_videoenc_start: load_sym(h, c"hd_videoenc_start")?,
                hd_videoenc_stop: load_sym(h, c"hd_videoenc_stop")?,
                hd_videoenc_pull_out_buf: load_sym(h, c"hd_videoenc_pull_out_buf")?,
                hd_videoenc_release_out_buf: load_sym(h, c"hd_videoenc_release_out_buf")?,

                hd_audiocap_init: load_sym(h, c"hd_audiocap_init")?,
                hd_audiocap_uninit: load_sym(h, c"hd_audiocap_uninit")?,
                hd_audiocap_open: load_sym(h, c"hd_audiocap_open")?,
                hd_audiocap_close: load_sym(h, c"hd_audiocap_close")?,
                hd_audiocap_set: load_sym(h, c"hd_audiocap_set")?,
                hd_audiocap_get: load_sym(h, c"hd_audiocap_get")?,
                hd_audiocap_bind: load_sym(h, c"hd_audiocap_bind")?,
                hd_audiocap_unbind: load_sym(h, c"hd_audiocap_unbind")?,
                hd_audiocap_start: load_sym(h, c"hd_audiocap_start")?,
                hd_audiocap_stop: load_sym(h, c"hd_audiocap_stop")?,
                hd_audiocap_pull_out_buf: load_sym(h, c"hd_audiocap_pull_out_buf")?,
                hd_audiocap_release_out_buf: load_sym(h, c"hd_audiocap_release_out_buf")?,

                hd_audioenc_init: load_sym(h, c"hd_audioenc_init")?,
                hd_audioenc_uninit: load_sym(h, c"hd_audioenc_uninit")?,
                hd_audioenc_open: load_sym(h, c"hd_audioenc_open")?,
                hd_audioenc_close: load_sym(h, c"hd_audioenc_close")?,
                hd_audioenc_set: load_sym(h, c"hd_audioenc_set")?,
                hd_audioenc_get: load_sym(h, c"hd_audioenc_get")?,
                hd_audioenc_bind: load_sym(h, c"hd_audioenc_bind")?,
                hd_audioenc_unbind: load_sym(h, c"hd_audioenc_unbind")?,
                hd_audioenc_start: load_sym(h, c"hd_audioenc_start")?,
                hd_audioenc_stop: load_sym(h, c"hd_audioenc_stop")?,
                hd_audioenc_push_in_buf: load_sym(h, c"hd_audioenc_push_in_buf")?,
                hd_audioenc_pull_out_buf: load_sym(h, c"hd_audioenc_pull_out_buf")?,
                hd_audioenc_release_out_buf: load_sym(h, c"hd_audioenc_release_out_buf")?,
            }
        };

        // Transfer ownership of handle from guard to `api`.
        guard.0 = core::ptr::null_mut();
        Ok(api)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dlopen_missing_library_returns_clear_error() {
        let err = HdalApi::load(Some(c"/nonexistent/libhdal_does_not_exist.so"))
            .err()
            .expect("loading nonexistent shared object must fail");
        match err {
            HdalLoadError::DlOpenFailed { library, message } => {
                assert!(library.contains("libhdal_does_not_exist.so"));
                assert!(!message.is_empty());
            }
            other => panic!("unexpected error variant: {other:?}"),
        }
    }
}
