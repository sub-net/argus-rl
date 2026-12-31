//! Safe RAII HDAL pipeline wrappers enforcing strict teardown order.
//!
//! Recommended declaration order (Rust drops local variables in reverse order,
//! matching `09-board-peripherals.md` §5 step 11):
//! 1. `HdalContext` (`common_init` / Drop: `common_uninit`)
//! 2. `MemPools` (`common_mem_init` / Drop: `common_mem_uninit`)
//! 3. `VideoCapModule`, `VideoProcModule`, `VideoEncModule` (`init` / Drop: `uninit`)
//! 4. `VideoCapCtrl`, `VideoCapPath`, `VideoProcCtrl`, `VideoProcPath`, `VideoEncPath` (`open` / Drop: `close`)
//! 5. `VideoCapBind`, `VideoProcBind`, `VideoEncBind` (`bind` / Drop: `unbind`)
//! 6. `StartedVideoCap`, `StartedVideoProc`, `StartedVideoEnc` (`start` [+ `BUFINFO`/`mmap`] / Drop: `stop` [+ `munmap`])

use core::ffi::c_void;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use nvt_hdal_sys::{
    HD_COMMON_INIT_PRIMARY, HD_COMMON_MEM_COMMON_POOL, HD_COMMON_MEM_DDR_ID_0,
    HD_COMMON_MEM_USER_DEFINIED_POOL, HD_COMMON_MEM_WIRE_MAX_POOLS, HD_ERR_NOT_START,
    HD_RC_MODE_CBR, HD_RC_MODE_FIXQP, HD_RC_MODE_VBR, HD_VIDEOCAP_PARAM_CTRL,
    HD_VIDEOCAP_PARAM_DRV_CONFIG, HD_VIDEOCAP_PARAM_FUNC_CONFIG, HD_VIDEOCAP_PARAM_IN,
    HD_VIDEOCAP_PARAM_IN_CROP, HD_VIDEOCAP_PARAM_OUT, HD_VIDEOENC_BS_SIGN,
    HD_VIDEOENC_PARAM_BUFINFO, HD_VIDEOENC_PARAM_FUNC_CONFIG, HD_VIDEOENC_PARAM_IN,
    HD_VIDEOENC_PARAM_IN_FRC, HD_VIDEOENC_PARAM_OUT_ENC_PARAM, HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
    HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME, HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT,
    HD_VIDEOENC_PARAM_PATH_CONFIG, HD_VIDEOPROC_MAX_HW_MASKS, HD_VIDEOPROC_PARAM_CTRL,
    HD_VIDEOPROC_PARAM_DEV_CONFIG, HD_VIDEOPROC_PARAM_FUNC_CONFIG, HD_VIDEOPROC_PARAM_IN,
    HD_VIDEOPROC_PARAM_IN_MASK_ATTR, HD_VIDEOPROC_PARAM_OUT, HD_VIDEOPROC_PARAM_OUT_EX,
    HD_VIDEOPROC_PARAM_OUT_FRC, HDAL_MEDIA_BUDGET_BYTES, HdCommonMemInitConfig,
    HdCommonMemPoolInfo, HdCommonMemVbBlk, HdH26xEncRcCbr, HdH26xEncRcFixQp, HdH26xEncRcVbr,
    HdH26xEncRequestIframe, HdH26xEncTrigSnapshot, HdOsgMaskAttr, HdPathId, HdVideoFrc,
    HdVideocapCrop, HdVideocapCtrl, HdVideocapDrvConfig, HdVideocapFuncConfig, HdVideocapIn,
    HdVideocapOut, HdVideoencBs, HdVideoencBufInfo, HdVideoencFuncConfig, HdVideoencIn,
    HdVideoencOutH26x, HdVideoencOutJpeg, HdVideoencPathConfig, HdVideoprocCtrl,
    HdVideoprocDevConfig, HdVideoprocFuncConfigCtrl, HdVideoprocFuncConfigPath, HdVideoprocIn,
    HdVideoprocOut, POOL_BLK_AUDIO_SMALL, POOL_BLK_RAW12_4K, POOL_BLK_YUV420_4K,
    POOL_BLK_YUV420_640X360, hd_videoenc_min_snapshot_buf_size, hd_videoproc_in,
    hd_videoproc_in_mask, is_invalid_vb_blk,
    md::{HD_VIDEO_FRAME_SIGN, HdVideoFrame, HdVideoprocOutEx},
};

use crate::backend::HdalBackend;
use crate::error::{HdalError, Result, check};
use crate::ring::{MmapRingBuf, PackData};

// ---------------------------------------------------------------------------
// Memory pool config builder (53 MiB budget-aware)
// ---------------------------------------------------------------------------

/// Builder for `HdCommonMemInitConfig` enforcing wire slot (`<= 32`) and DDR0 budget constraints.
#[derive(Debug, Clone)]
pub struct MemPoolBuilder {
    cfg: HdCommonMemInitConfig,
    count: usize,
    total_bytes: u64,
}

impl MemPoolBuilder {
    pub fn new() -> Self {
        Self {
            cfg: HdCommonMemInitConfig::zeroed(),
            count: 0,
            total_bytes: 0,
        }
    }

    /// Adds a pool entry (`blk_size > 0`, `blk_cnt > 0`).
    pub fn add_pool(
        &mut self,
        ddr_id: u32,
        pool_type: u32,
        blk_size: u32,
        blk_cnt: u32,
    ) -> Result<&mut Self> {
        if blk_size == 0 || blk_cnt == 0 {
            return Err(HdalError::InvalidConfig(
                "pool blk_size and blk_cnt must be non-zero",
            ));
        }
        if self.count >= HD_COMMON_MEM_WIRE_MAX_POOLS {
            return Err(HdalError::InvalidConfig(
                "exceeded 32 packed nvtmpp wire pool slots",
            ));
        }
        self.cfg.pool_info[self.count] = HdCommonMemPoolInfo {
            ddr_id,
            pool_type,
            blk_size,
            blk_cnt,
            reserved: [0; 2],
        };
        self.count += 1;
        self.total_bytes += u64::from(blk_size) * u64::from(blk_cnt);
        Ok(self)
    }

    /// Convenience wrapper adding a DDR0 `HD_COMMON_MEM_COMMON_POOL` entry.
    pub fn add_common_pool(&mut self, blk_size: u32, blk_cnt: u32) -> Result<&mut Self> {
        self.add_pool(
            HD_COMMON_MEM_DDR_ID_0,
            HD_COMMON_MEM_COMMON_POOL,
            blk_size,
            blk_cnt,
        )
    }

    /// Convenience wrapper adding a DDR0 user pool (`0x64`) for `TRIG_SNAPSHOT` (`05` §4). `[V]`
    pub fn add_snapshot_pool(&mut self, blk_size: u32, blk_cnt: u32) -> Result<&mut Self> {
        self.add_pool(
            HD_COMMON_MEM_DDR_ID_0,
            HD_COMMON_MEM_USER_DEFINIED_POOL,
            blk_size,
            blk_cnt,
        )
    }

    /// Convenience wrapper adding the stock 96 KiB x 2 audio/small common pool (`09` §1.1). `[V]`
    pub fn add_audio_pool(&mut self) -> Result<&mut Self> {
        self.add_common_pool(POOL_BLK_AUDIO_SMALL, 2)
    }

    pub fn pool_count(&self) -> usize {
        self.count
    }

    pub fn total_bytes(&self) -> u64 {
        self.total_bytes
    }

    /// Builds the config, verifying total common-pool bytes stay strictly below the 53 MiB region
    /// so kernel encoder recon/ref + ring buffers retain headroom.
    pub fn build_within_budget(&self, max_bytes: u64) -> Result<HdCommonMemInitConfig> {
        if self.count == 0 {
            return Err(HdalError::InvalidConfig("at least one pool is required"));
        }
        if self.total_bytes > max_bytes {
            return Err(HdalError::InvalidConfig(
                "pool config exceeds configured HDAL media memory budget",
            ));
        }
        Ok(self.cfg)
    }

    pub fn build(&self) -> HdCommonMemInitConfig {
        self.cfg
    }
}

impl Default for MemPoolBuilder {
    fn default() -> Self {
        Self::new()
    }
}

/// Returns the verified stock `VIDEOCAP` RAW12 NRX buffer count for `driver_name` (`09` §1.1/§2). `[V]`
///
/// `os12d40`, `imx678`, and `os08c10` use `4` RAW buffers at 8MP; all other `IPC_56064M8MP`
/// sensors (`imx415`, `sc830ai`, `gc8613`, `sc850sl`) use `3`.
pub fn raw_blk_cnt_for_sensor(driver_name: &str) -> u32 {
    if driver_name.contains("os12d40")
        || driver_name.contains("imx678")
        || driver_name.contains("os08c10")
    {
        4
    } else {
        3
    }
}

/// Verified DRAM-mode dual-stream common-pool layout for 4K H.265 + 640x360 H.264 (`09` §1.1–1.2). `[V]`
///
/// NA51089 (`NT98566`) enforces a 2688 px max single-stripe width, so 4K (`3840x2160`) MUST run
/// in **DRAM mode** (`out_func = 0`, `in_func = 0`) — NEVER `DIRECT` — and SIE1 rejects compressed
/// `RAW12_NRX` (`HD_RESULT=-35`), so capture uses uncompressed `HD_VIDEO_PXLFMT_RAW12` (`0x410c_0000`).
/// - Pool 0 (`COMMON`): Uncompressed `RAW12` 4K `0x00c0_0000` (`12,582,912` B = 12 MiB) x 3 = `36.00 MiB`
/// - Pool 1 (`COMMON`): Main 4K YUV420 `0x00bd_da00` (`12,442,112` B) x 4 = `47.46 MiB` (prevents 3DNR ref `OUT_4` starvation at 25 fps; stock uses >= 3)
/// - Pool 2 (`COMMON`): Sub 640x360 YUV420 `0x0005_4800` (`346,112` B) x 3 = `0.99 MiB`
/// - Total: `84.45 MiB` — well within the flashed **128 MiB** media region (`01_fdt.dts`, `0x0800_0000`),
///   leaving `> 38 MiB` free with audio + `POOL_BLK_SNAPSHOT_4K` for H.265 recon/ring buffers.
pub fn default_dual_stream_pools() -> HdCommonMemInitConfig {
    let mut b = MemPoolBuilder::new();
    let _ = b.add_common_pool(POOL_BLK_RAW12_4K, 3);
    let _ = b.add_common_pool(POOL_BLK_YUV420_4K, 4);
    let _ = b.add_common_pool(POOL_BLK_YUV420_640X360, 3);
    debug_assert!(b.total_bytes() < u64::from(HDAL_MEDIA_BUDGET_BYTES));
    b.build()
}

/// Verified DRAM-mode dual-stream pools plus one user pool (`0x64`) block for `TRIG_SNAPSHOT`.
///
/// `snap_buf_size` must be page-aligned and `>= (w * h * 3) / 20` for the target encoder path
/// (use `SnapshotConfig::for_dimensions(w, h, q).buf_size` or `POOL_BLK_SNAPSHOT_4K`).
pub fn default_dual_stream_with_snapshot_pools(
    snap_buf_size: u32,
) -> Result<HdCommonMemInitConfig> {
    dual_stream_pools_for_sensor("nvt_sen_gc8613", Some(snap_buf_size))
}

/// Builds a sensor-aware DRAM-mode dual-stream pool config (`3` or `4` uncompressed 12 MiB RAW12
/// buffers per `09` §1.1/§2 & live SIE1, `4` 4K YUV420 buffers for full-rate 3DNR ref + encode +
/// snapshot, `3` sub YUV420 buffers, 96 KiB x 2 audio pool, plus optional `0x64` snapshot pool)
/// checked against the 128 MiB FDT media region.
pub fn dual_stream_pools_for_sensor(
    driver_name: &str,
    snap_buf_size: Option<u32>,
) -> Result<HdCommonMemInitConfig> {
    let mut b = MemPoolBuilder::new();
    b.add_common_pool(POOL_BLK_RAW12_4K, raw_blk_cnt_for_sensor(driver_name))?;
    b.add_common_pool(POOL_BLK_YUV420_4K, 4)?;
    b.add_common_pool(POOL_BLK_YUV420_640X360, 3)?;
    b.add_audio_pool()?;
    if let Some(sz) = snap_buf_size {
        b.add_snapshot_pool(sz, 1)?;
    }
    b.build_within_budget(u64::from(HDAL_MEDIA_BUDGET_BYTES))
}

/// Default JPEG quality for `/snapshot.jpg` (`1..=100`).
pub const DEFAULT_SNAPSHOT_QUALITY: u32 = 90;

/// Configuration for hardware JPEG snapshot capture via `HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SnapshotConfig {
    /// `nvtmpp` pool type (default: `HD_COMMON_MEM_USER_DEFINIED_POOL` = `0x64`).
    pub pool_type: u32,
    /// Destination DMA buffer capacity in bytes (page-aligned, `>= (w * h * 3) / 20`).
    pub buf_size: u32,
    /// JPEG quality `1..=100` (stock `device` uses `50`; `90` default for `/snapshot.jpg`).
    pub quality: u32,
}

impl SnapshotConfig {
    /// Builds a page-aligned `SnapshotConfig` using stock `2/5` of YUV420 (`(w * h * 3) / 5`,
    /// which equals `POOL_BLK_SNAPSHOT_4K = 0x004b_f000` / `4.75 MiB` for `3840x2160` per `09`
    /// §1.1 idx 10, giving ample headroom for `quality = 95..=100` 4K JPEGs).
    pub fn for_dimensions(width: u32, height: u32, quality: u32) -> Self {
        let min_bytes = u64::from(hd_videoenc_min_snapshot_buf_size(width, height));
        let stock_bytes = (u64::from(width) * u64::from(height) * 3) / 5;
        let target = stock_bytes.max(min_bytes).max(256 * 1024);
        let page_aligned = ((target.saturating_add(4095)) & !4095).min(u64::from(u32::MAX)) as u32;
        Self {
            pool_type: HD_COMMON_MEM_USER_DEFINIED_POOL,
            buf_size: page_aligned,
            quality: quality.clamp(1, 100),
        }
    }

    /// Returns a copy of this config with a validated per-request JPEG quality (`1..=100`).
    ///
    /// Keeps `pool_type` and `buf_size` unchanged so `VideoEncControl::capture_snapshot` reuses
    /// its cached mapped DMA block across calls with different quality settings.
    pub fn with_quality(self, quality: u32) -> Result<Self> {
        if quality == 0 || quality > 100 {
            return Err(HdalError::InvalidConfig(
                "snapshot quality must be in 1..=100",
            ));
        }
        Ok(Self { quality, ..self })
    }
}

/// RAII guard for a single `/dev/nvtmpp` block allocated with `hd_common_mem_get_block`.
struct VbBlockGuard<B: HdalBackend> {
    backend: Arc<B>,
    blk: HdCommonMemVbBlk,
}

impl<B: HdalBackend> VbBlockGuard<B> {
    fn alloc(backend: Arc<B>, pool_type: u32, blk_size: u32, ddr_id: u32) -> Result<Self> {
        let blk = backend.common_mem_get_block(pool_type, blk_size, ddr_id);
        if is_invalid_vb_blk(blk) {
            return Err(HdalError::Api {
                op: "hd_common_mem_get_block",
                code: blk as i32,
            });
        }
        Ok(Self { backend, blk })
    }

    fn phy_addr(&self) -> Result<u32> {
        let pa = self.backend.common_mem_blk2pa(self.blk);
        if pa == 0 {
            return Err(HdalError::InvalidBitstream(
                "hd_common_mem_blk2pa returned 0",
            ));
        }
        Ok(pa)
    }
}

impl<B: HdalBackend> Drop for VbBlockGuard<B> {
    fn drop(&mut self) {
        let _ = self.backend.common_mem_release_block(self.blk);
    }
}

// ---------------------------------------------------------------------------
// HdalContext & MemPools
// ---------------------------------------------------------------------------

/// RAII guard for `hd_common_init` / `hd_common_uninit`.
pub struct HdalContext<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> HdalContext<B> {
    pub fn init(backend: Arc<B>) -> Result<Self> {
        Self::init_with_id(backend, HD_COMMON_INIT_PRIMARY)
    }

    pub fn init_with_id(backend: Arc<B>, sys_config_id: u32) -> Result<Self> {
        check("hd_common_init", backend.common_init(sys_config_id))?;
        Ok(Self { backend })
    }

    pub fn backend(&self) -> &Arc<B> {
        &self.backend
    }
}

impl<B: HdalBackend> Drop for HdalContext<B> {
    fn drop(&mut self) {
        let _ = self.backend.common_uninit();
    }
}

/// RAII guard for `hd_common_mem_init` / `hd_common_mem_uninit`.
pub struct MemPools<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> MemPools<B> {
    pub fn init(ctx: &HdalContext<B>, cfg: &HdCommonMemInitConfig) -> Result<Self> {
        let backend = Arc::clone(ctx.backend());
        check("hd_common_mem_init", backend.common_mem_init(cfg))?;
        Ok(Self { backend })
    }
}

impl<B: HdalBackend> Drop for MemPools<B> {
    fn drop(&mut self) {
        let _ = self.backend.common_mem_uninit();
    }
}

// ---------------------------------------------------------------------------
// VideoCap RAII wrappers
// ---------------------------------------------------------------------------

pub struct VideoCap<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> VideoCap<B> {
    pub fn init(ctx: &HdalContext<B>) -> Result<Self> {
        let backend = Arc::clone(ctx.backend());
        check("hd_videocap_init", backend.videocap_init())?;
        Ok(Self { backend })
    }

    pub fn open_ctrl(&self, ctrl_id: HdPathId) -> Result<VideoCapCtrl<B>> {
        let mut path_id = 0;
        check(
            "hd_videocap_open(ctrl)",
            self.backend.videocap_open(0, ctrl_id, &mut path_id),
        )?;
        Ok(VideoCapCtrl {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }

    pub fn open_path(&self, in_id: HdPathId, out_id: HdPathId) -> Result<VideoCapPath<B>> {
        let mut path_id = 0;
        check(
            "hd_videocap_open",
            self.backend.videocap_open(in_id, out_id, &mut path_id),
        )?;
        Ok(VideoCapPath {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }

    pub fn bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> Result<VideoCapBind<B>> {
        check(
            "hd_videocap_bind",
            self.backend.videocap_bind(out_id, dest_in_id),
        )?;
        Ok(VideoCapBind {
            backend: Arc::clone(&self.backend),
            out_id,
        })
    }
}

impl<B: HdalBackend> Drop for VideoCap<B> {
    fn drop(&mut self) {
        let _ = self.backend.videocap_uninit();
    }
}

pub struct VideoCapCtrl<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> VideoCapCtrl<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_drv_config(&self, cfg: &HdVideocapDrvConfig) -> Result<()> {
        // SAFETY: `cfg` matches `HD_VIDEOCAP_PARAM_DRV_CONFIG` layout (148 B).
        let rc = unsafe {
            self.backend.videocap_set(
                self.path_id,
                HD_VIDEOCAP_PARAM_DRV_CONFIG,
                (cfg as *const HdVideocapDrvConfig).cast::<c_void>(),
            )
        };
        check("hd_videocap_set(DRV_CONFIG)", rc)
    }

    pub fn set_ctrl(&self, ctrl: &HdVideocapCtrl) -> Result<()> {
        // SAFETY: `ctrl` matches `HD_VIDEOCAP_PARAM_CTRL` layout (4 B).
        let rc = unsafe {
            self.backend.videocap_set(
                self.path_id,
                HD_VIDEOCAP_PARAM_CTRL,
                (ctrl as *const HdVideocapCtrl).cast::<c_void>(),
            )
        };
        check("hd_videocap_set(CTRL)", rc)
    }
}

impl<B: HdalBackend> Drop for VideoCapCtrl<B> {
    fn drop(&mut self) {
        let _ = self.backend.videocap_close(self.path_id);
    }
}

pub struct VideoCapPath<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> VideoCapPath<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_in(&self, cfg: &HdVideocapIn) -> Result<()> {
        let rc = unsafe {
            self.backend.videocap_set(
                self.path_id,
                HD_VIDEOCAP_PARAM_IN,
                (cfg as *const HdVideocapIn).cast::<c_void>(),
            )
        };
        check("hd_videocap_set(IN)", rc)
    }

    pub fn set_out(&self, cfg: &HdVideocapOut) -> Result<()> {
        let rc = unsafe {
            self.backend.videocap_set(
                self.path_id,
                HD_VIDEOCAP_PARAM_OUT,
                (cfg as *const HdVideocapOut).cast::<c_void>(),
            )
        };
        check("hd_videocap_set(OUT)", rc)
    }

    pub fn set_crop(&self, cfg: &HdVideocapCrop) -> Result<()> {
        let rc = unsafe {
            self.backend.videocap_set(
                self.path_id,
                HD_VIDEOCAP_PARAM_IN_CROP,
                (cfg as *const HdVideocapCrop).cast::<c_void>(),
            )
        };
        check("hd_videocap_set(IN_CROP)", rc)
    }

    pub fn set_func_config(&self, cfg: &HdVideocapFuncConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.videocap_set(
                self.path_id,
                HD_VIDEOCAP_PARAM_FUNC_CONFIG,
                (cfg as *const HdVideocapFuncConfig).cast::<c_void>(),
            )
        };
        check("hd_videocap_set(FUNC_CONFIG)", rc)
    }

    pub fn start(&self) -> Result<StartedVideoCap<'_, B>> {
        check(
            "hd_videocap_start",
            self.backend.videocap_start(self.path_id),
        )?;
        Ok(StartedVideoCap { path: self })
    }
}

impl<B: HdalBackend> Drop for VideoCapPath<B> {
    fn drop(&mut self) {
        let _ = self.backend.videocap_close(self.path_id);
    }
}

pub struct VideoCapBind<B: HdalBackend> {
    backend: Arc<B>,
    out_id: HdPathId,
}

impl<B: HdalBackend> Drop for VideoCapBind<B> {
    fn drop(&mut self) {
        let _ = self.backend.videocap_unbind(self.out_id);
    }
}

pub struct StartedVideoCap<'a, B: HdalBackend> {
    path: &'a VideoCapPath<B>,
}

impl<B: HdalBackend> Drop for StartedVideoCap<'_, B> {
    fn drop(&mut self) {
        let _ = self.path.backend.videocap_stop(self.path.path_id);
    }
}

// ---------------------------------------------------------------------------
// VideoProc RAII wrappers
// ---------------------------------------------------------------------------

pub struct VideoProc<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> VideoProc<B> {
    pub fn init(ctx: &HdalContext<B>) -> Result<Self> {
        let backend = Arc::clone(ctx.backend());
        check("hd_videoproc_init", backend.videoproc_init())?;
        Ok(Self { backend })
    }

    pub fn open_ctrl(&self, ctrl_id: HdPathId) -> Result<VideoProcCtrl<B>> {
        let mut path_id = 0;
        check(
            "hd_videoproc_open(ctrl)",
            self.backend.videoproc_open(0, ctrl_id, &mut path_id),
        )?;
        Ok(VideoProcCtrl {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }

    pub fn open_path(&self, in_id: HdPathId, out_id: HdPathId) -> Result<VideoProcPath<B>> {
        let mut path_id = 0;
        check(
            "hd_videoproc_open",
            self.backend.videoproc_open(in_id, out_id, &mut path_id),
        )?;
        Ok(VideoProcPath {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }

    pub fn bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> Result<VideoProcBind<B>> {
        check(
            "hd_videoproc_bind",
            self.backend.videoproc_bind(out_id, dest_in_id),
        )?;
        Ok(VideoProcBind {
            backend: Arc::clone(&self.backend),
            out_id,
        })
    }

    /// Creates a thread-safe, cloneable hardware privacy-mask controller for `VIDEOPROC_<dev_idx>`
    /// (up to 8 concurrent IME hardware masks covering main, sub, and snapshot at 0% CPU cost;
    /// `06` §4 `[V]`).
    pub fn privacy_mask_controller(&self, dev_idx: u32) -> PrivacyMaskController<B> {
        PrivacyMaskController::new(Arc::clone(&self.backend), dev_idx)
    }
}

/// Axis-aligned rectangle specification for a hardware IME privacy mask (`06` §4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrivacyMaskRect {
    /// Left X coordinate in sensor/VIDEOPROC input pixels.
    pub x: i32,
    /// Top Y coordinate in sensor/VIDEOPROC input pixels.
    pub y: i32,
    /// Width in pixels (must be `> 0`).
    pub width: u32,
    /// Height in pixels (must be `> 0`).
    pub height: u32,
    /// Fill color as `0x00RRGGBB` (e.g. `0x0000_0000` for solid black).
    pub color_rgb: u32,
    /// Opacity `0..=255` (`255` = fully opaque).
    pub alpha: u32,
}

impl PrivacyMaskRect {
    #[inline]
    pub const fn into_attr(self) -> HdOsgMaskAttr {
        HdOsgMaskAttr::solid_rect(
            self.x,
            self.y,
            self.width,
            self.height,
            self.color_rgb,
            self.alpha,
        )
    }
}

struct ActivePrivacyMask {
    path_id: HdPathId,
    attr: HdOsgMaskAttr,
}

struct PrivacyMaskInner<B: HdalBackend> {
    backend: Arc<B>,
    dev_idx: u32,
    regions: Mutex<BTreeMap<u32, ActivePrivacyMask>>,
}

impl<B: HdalBackend> Drop for PrivacyMaskInner<B> {
    fn drop(&mut self) {
        let mut map = self.regions.lock().unwrap_or_else(|e| e.into_inner());
        for slot in map.values() {
            let _ = self.backend.videoproc_stop(slot.path_id);
            let _ = self.backend.videoproc_close(slot.path_id);
        }
        map.clear();
    }
}

/// Thread-safe, `'static`, cloneable controller for up to 8 hardware IME privacy masks
/// (`rgn = 0..7`) on `VIDEOPROC_<dev_idx>` (`06` §4 `[V]`).
///
/// Works identically across `LibHdalBackend`, `DirectIoctlBackend` (`/proc/nvt_videosprite`),
/// and `MockBackend`. Automatically stops and closes any remaining active regions when the last
/// clone drops.
pub struct PrivacyMaskController<B: HdalBackend> {
    inner: Arc<PrivacyMaskInner<B>>,
}

impl<B: HdalBackend> Clone for PrivacyMaskController<B> {
    fn clone(&self) -> Self {
        Self {
            inner: Arc::clone(&self.inner),
        }
    }
}

impl<B: HdalBackend> PrivacyMaskController<B> {
    /// Maximum concurrent hardware IME privacy mask slots (`0..8`).
    pub const MAX_REGIONS: usize = HD_VIDEOPROC_MAX_HW_MASKS as usize;

    fn new(backend: Arc<B>, dev_idx: u32) -> Self {
        Self {
            inner: Arc::new(PrivacyMaskInner {
                backend,
                dev_idx,
                regions: Mutex::new(BTreeMap::new()),
            }),
        }
    }

    /// Enables or live-updates a solid rectangular privacy mask in slot `rgn` (`0..8`).
    pub fn set_rect(&self, rgn: u32, rect: PrivacyMaskRect) -> Result<()> {
        if rect.width == 0 || rect.height == 0 {
            return Err(HdalError::InvalidConfig(
                "PrivacyMaskRect width and height must be > 0",
            ));
        }
        self.set_mask(rgn, rect.into_attr())
    }

    /// Enables or live-updates an arbitrary convex quad `HdOsgMaskAttr` in slot `rgn` (`0..8`).
    pub fn set_mask(&self, rgn: u32, attr: HdOsgMaskAttr) -> Result<()> {
        if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
            return Err(HdalError::InvalidConfig(
                "privacy mask region index out of range 0..8",
            ));
        }
        let mut map = self.inner.regions.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(existing) = map.get_mut(&rgn) {
            let rc = unsafe {
                self.inner.backend.videoproc_set(
                    existing.path_id,
                    HD_VIDEOPROC_PARAM_IN_MASK_ATTR,
                    (&raw const attr).cast::<c_void>(),
                )
            };
            check("hd_videoproc_set(IN_MASK_ATTR)", rc)?;
            check(
                "hd_videoproc_start(mask update)",
                self.inner.backend.videoproc_start(existing.path_id),
            )?;
            existing.attr = attr;
            return Ok(());
        }

        let in_id = hd_videoproc_in(self.inner.dev_idx, 0);
        let mask_port = hd_videoproc_in_mask(self.inner.dev_idx, rgn);
        let mut path_id = 0;
        check(
            "hd_videoproc_open(mask)",
            self.inner
                .backend
                .videoproc_open(in_id, mask_port, &mut path_id),
        )?;
        let set_rc = unsafe {
            self.inner.backend.videoproc_set(
                path_id,
                HD_VIDEOPROC_PARAM_IN_MASK_ATTR,
                (&raw const attr).cast::<c_void>(),
            )
        };
        if let Err(e) = check("hd_videoproc_set(IN_MASK_ATTR)", set_rc) {
            let _ = self.inner.backend.videoproc_close(path_id);
            return Err(e);
        }
        if let Err(e) = check(
            "hd_videoproc_start(mask)",
            self.inner.backend.videoproc_start(path_id),
        ) {
            let _ = self.inner.backend.videoproc_close(path_id);
            return Err(e);
        }
        map.insert(rgn, ActivePrivacyMask { path_id, attr });
        Ok(())
    }

    /// Disables and closes privacy mask slot `rgn` (`0..8`). Idempotent if already cleared.
    pub fn clear(&self, rgn: u32) -> Result<()> {
        if rgn >= HD_VIDEOPROC_MAX_HW_MASKS {
            return Err(HdalError::InvalidConfig(
                "privacy mask region index out of range 0..8",
            ));
        }
        let mut map = self.inner.regions.lock().unwrap_or_else(|e| e.into_inner());
        let Some(slot) = map.remove(&rgn) else {
            return Ok(());
        };
        let stop_res = check(
            "hd_videoproc_stop(mask)",
            self.inner.backend.videoproc_stop(slot.path_id),
        );
        let close_res = check(
            "hd_videoproc_close(mask)",
            self.inner.backend.videoproc_close(slot.path_id),
        );
        stop_res.and(close_res)
    }

    /// Disables and closes all active privacy mask slots.
    pub fn clear_all(&self) -> Result<()> {
        let mut map = self.inner.regions.lock().unwrap_or_else(|e| e.into_inner());
        let mut first_err: Option<HdalError> = None;
        let drained: Vec<ActivePrivacyMask> = map
            .values()
            .map(|s| ActivePrivacyMask {
                path_id: s.path_id,
                attr: s.attr,
            })
            .collect();
        map.clear();
        for slot in drained {
            if let Err(e) = check(
                "hd_videoproc_stop(mask)",
                self.inner.backend.videoproc_stop(slot.path_id),
            ) && first_err.is_none()
            {
                first_err = Some(e);
            }
            if let Err(e) = check(
                "hd_videoproc_close(mask)",
                self.inner.backend.videoproc_close(slot.path_id),
            ) && first_err.is_none()
            {
                first_err = Some(e);
            }
        }
        match first_err {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// Returns the currently configured mask attributes for `rgn`, if active.
    pub fn get(&self, rgn: u32) -> Option<HdOsgMaskAttr> {
        self.inner
            .regions
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(&rgn)
            .map(|s| s.attr)
    }

    /// Lists all active `(rgn, attr)` privacy masks sorted by region index.
    pub fn active_regions(&self) -> Vec<(u32, HdOsgMaskAttr)> {
        self.inner
            .regions
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .iter()
            .map(|(&rgn, s)| (rgn, s.attr))
            .collect()
    }
}

impl<B: HdalBackend> Drop for VideoProc<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoproc_uninit();
    }
}

pub struct VideoProcCtrl<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> VideoProcCtrl<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_dev_config(&self, cfg: &HdVideoprocDevConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_DEV_CONFIG,
                (cfg as *const HdVideoprocDevConfig).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(DEV_CONFIG)", rc)
    }

    pub fn set_ctrl(&self, ctrl: &HdVideoprocCtrl) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_CTRL,
                (ctrl as *const HdVideoprocCtrl).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(CTRL)", rc)
    }

    pub fn set_func_config(&self, cfg: &HdVideoprocFuncConfigCtrl) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_FUNC_CONFIG,
                (cfg as *const HdVideoprocFuncConfigCtrl).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(FUNC_CONFIG ctrl)", rc)
    }
}

impl<B: HdalBackend> Drop for VideoProcCtrl<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoproc_close(self.path_id);
    }
}

pub struct VideoProcPath<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> VideoProcPath<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_in(&self, cfg: &HdVideoprocIn) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_IN,
                (cfg as *const HdVideoprocIn).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(IN)", rc)
    }

    pub fn set_out(&self, cfg: &HdVideoprocOut) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_OUT,
                (cfg as *const HdVideoprocOut).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(OUT)", rc)
    }

    /// Configures an extended scaler output path (`HD_VIDEOPROC_PARAM_OUT_EX`, id 13; `10` §5 `[V]`).
    pub fn set_out_ex(&self, cfg: &HdVideoprocOutEx) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_OUT_EX,
                (cfg as *const HdVideoprocOutEx).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(OUT_EX)", rc)
    }

    pub fn set_func_config(&self, cfg: &HdVideoprocFuncConfigPath) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_FUNC_CONFIG,
                (cfg as *const HdVideoprocFuncConfigPath).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(FUNC_CONFIG path)", rc)
    }

    /// Sets output frame-rate control (`HD_VIDEOPROC_PARAM_OUT_FRC`, id 10; `05` §4 `[V]`).
    pub fn set_out_frc(&self, frc: HdVideoFrc) -> Result<()> {
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_OUT_FRC,
                (&raw const frc).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(OUT_FRC)", rc)
    }

    pub fn start(&self) -> Result<StartedVideoProc<'_, B>> {
        check(
            "hd_videoproc_start",
            self.backend.videoproc_start(self.path_id),
        )?;
        Ok(StartedVideoProc {
            path: self,
            ctrl_lock: Arc::new(Mutex::new(())),
            active: Arc::new(AtomicBool::new(true)),
        })
    }
}

impl<B: HdalBackend> Drop for VideoProcPath<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoproc_close(self.path_id);
    }
}

pub struct VideoProcBind<B: HdalBackend> {
    backend: Arc<B>,
    out_id: HdPathId,
}

impl<B: HdalBackend> Drop for VideoProcBind<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoproc_unbind(self.out_id);
    }
}

/// Thread-safe, `'static`, cloneable control handle for a running `VideoProc` output path.
///
/// Supports live output FPS decimation updates (`HD_VIDEOPROC_PARAM_OUT_FRC` + `start()` flush;
/// `05` §4 `[V]`) serialized cleanly against `StartedVideoProc::Drop`.
pub struct VideoProcControl<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
    ctrl_lock: Arc<Mutex<()>>,
    active: Arc<AtomicBool>,
}

impl<B: HdalBackend> Clone for VideoProcControl<B> {
    fn clone(&self) -> Self {
        Self {
            backend: Arc::clone(&self.backend),
            path_id: self.path_id,
            ctrl_lock: Arc::clone(&self.ctrl_lock),
            active: Arc::clone(&self.active),
        }
    }
}

impl<B: HdalBackend> VideoProcControl<B> {
    #[inline]
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.active.load(Ordering::Acquire)
    }

    /// Updates output FPS decimation live (`HD_VIDEOPROC_PARAM_OUT_FRC` + `hd_videoproc_start`).
    ///
    /// Pass `dst_fps == 0 || src_fps == 0` for passthrough (`frc = 0`), or e.g. `(15, 25)` to
    /// decimate a 25 fps sensor stream to 15 fps without stopping the pipeline (`05` §4 `[V]`).
    pub fn update_out_frc(&self, dst_fps: u32, src_fps: u32) -> Result<()> {
        let _guard = self.ctrl_lock.lock().unwrap_or_else(|e| e.into_inner());
        if !self.active.load(Ordering::Acquire) {
            return Err(HdalError::Api {
                op: "update_out_frc",
                code: HD_ERR_NOT_START,
            });
        }
        let frc = if dst_fps == 0 || src_fps == 0 {
            HdVideoFrc::passthrough()
        } else {
            HdVideoFrc::ratio(dst_fps, src_fps)
        };
        let rc = unsafe {
            self.backend.videoproc_set(
                self.path_id,
                HD_VIDEOPROC_PARAM_OUT_FRC,
                (&raw const frc).cast::<c_void>(),
            )
        };
        check("hd_videoproc_set(OUT_FRC)", rc)?;
        check(
            "hd_videoproc_start(commit OUT_FRC)",
            self.backend.videoproc_start(self.path_id),
        )
    }
}

pub struct StartedVideoProc<'a, B: HdalBackend> {
    path: &'a VideoProcPath<B>,
    ctrl_lock: Arc<Mutex<()>>,
    active: Arc<AtomicBool>,
}

impl<B: HdalBackend> StartedVideoProc<'_, B> {
    #[inline]
    pub fn path_id(&self) -> HdPathId {
        self.path.path_id
    }

    /// Returns a cloneable, `'static` control handle for live `OUT_FRC` updates.
    pub fn control_handle(&self) -> VideoProcControl<B> {
        VideoProcControl {
            backend: Arc::clone(&self.path.backend),
            path_id: self.path.path_id,
            ctrl_lock: Arc::clone(&self.ctrl_lock),
            active: Arc::clone(&self.active),
        }
    }

    /// Updates output FPS decimation live (`OUT_FRC` + `start()` flush; `05` §4 `[V]`).
    pub fn update_out_frc(&self, dst_fps: u32, src_fps: u32) -> Result<()> {
        self.control_handle().update_out_frc(dst_fps, src_fps)
    }

    /// Pulls a decoded YUV frame (e.g. NV12 from an `OUT_EX` path with `depth >= 1`; `10` §5 `[V]`).
    ///
    /// Returned [`VideoFrameGuard`] guarantees `hd_videoproc_release_out_buf` on `Drop`.
    pub fn pull_frame(&self, wait_ms: i32) -> Result<VideoFrameGuard<'_, B>> {
        let mut frame = HdVideoFrame::default();
        check(
            "hd_videoproc_pull_out_buf",
            self.path
                .backend
                .videoproc_pull_out_buf(self.path.path_id, &mut frame, wait_ms),
        )?;
        let guard = VideoFrameGuard {
            backend: Arc::clone(&self.path.backend),
            path_id: self.path.path_id,
            frame,
            released: false,
            _marker: core::marker::PhantomData,
        };
        if guard.frame.sign != HD_VIDEO_FRAME_SIGN {
            return Err(HdalError::InvalidBitstream(
                "unexpected HD_VIDEO_FRAME sign",
            ));
        }
        Ok(guard)
    }
}

/// RAII guard for a pulled `HdVideoFrame` (`10` §5 `[V]`). Always releases via
/// `hd_videoproc_release_out_buf` on drop.
pub struct VideoFrameGuard<'a, B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
    frame: HdVideoFrame,
    released: bool,
    _marker: core::marker::PhantomData<&'a ()>,
}

impl<'a, B: HdalBackend> VideoFrameGuard<'a, B> {
    #[inline]
    pub fn raw(&self) -> &HdVideoFrame {
        &self.frame
    }

    #[inline]
    pub fn width(&self) -> u32 {
        self.frame.dim.w
    }

    #[inline]
    pub fn height(&self) -> u32 {
        self.frame.dim.h
    }

    #[inline]
    pub fn pxlfmt(&self) -> u32 {
        self.frame.pxlfmt
    }

    #[inline]
    pub fn timestamp_us(&self) -> u64 {
        self.frame.timestamp
    }

    /// Maps the pulled NV12 (`HD_VIDEO_PXLFMT_YUV420`) Y+UV planes into userspace for CPU read
    /// and flushes CPU cache (`04` §4, `10` §5).
    ///
    /// Returned [`MappedNv12Frame`] borrows `self`, guaranteeing `munmap` runs strictly BEFORE
    /// `hd_videoproc_release_out_buf`.
    pub fn map_nv12(&self) -> Result<MappedNv12Frame<'_, B>> {
        if self.frame.pxlfmt != nvt_hdal_sys::HD_VIDEO_PXLFMT_YUV420 {
            return Err(HdalError::InvalidConfig(
                "VideoFrameGuard::map_nv12 requires HD_VIDEO_PXLFMT_YUV420 (NV12)",
            ));
        }
        let w = self.frame.dim.w;
        let h = self.frame.dim.h;
        if w == 0 || h == 0 || (h & 1) != 0 {
            return Err(HdalError::InvalidBitstream("invalid NV12 frame dimensions"));
        }
        let y_pa = self.frame.phy_addr[0];
        let uv_pa = self.frame.phy_addr[1];
        let y_stride = if self.frame.loff[0] >= w {
            self.frame.loff[0]
        } else {
            w
        };
        let uv_stride = if self.frame.loff[1] >= w {
            self.frame.loff[1]
        } else {
            w
        };
        if y_pa == 0 || uv_pa < y_pa {
            return Err(HdalError::InvalidBitstream(
                "invalid NV12 physical plane addresses",
            ));
        }
        let uv_off = (uv_pa - y_pa) as usize;
        let y_len = (y_stride as usize)
            .checked_mul(h as usize)
            .ok_or(HdalError::InvalidBitstream("NV12 Y plane overflow"))?;
        let uv_len = (uv_stride as usize)
            .checked_mul((h / 2) as usize)
            .ok_or(HdalError::InvalidBitstream("NV12 UV plane overflow"))?;
        let total_len = uv_off
            .checked_add(uv_len)
            .ok_or(HdalError::InvalidBitstream("NV12 total size overflow"))?
            .max(y_len);
        let total_u32 = u32::try_from(total_len)
            .map_err(|_| HdalError::InvalidBitstream("NV12 frame exceeds u32"))?;

        // `/dev/nvtmpp` `mmap()` requires a 4 KiB page-aligned physical offset (`04` §4 `[V]`).
        // Pulled `HD_VIDEO_FRAME.phy_addr[0]` can sit at a sub-page offset (e.g. `0x800` inside
        // `POOL_BLK_YUV420_640X360` or after a `nvtmpp` frame header), so align the map base
        // down to the page boundary; `MmapRingBuf::slice` indexes relative to `map_base_pa`.
        let map_base_pa = y_pa & !0xfff;
        let page_off = (y_pa - map_base_pa) as usize;
        let map_len = page_off
            .checked_add(total_len)
            .ok_or(HdalError::InvalidBitstream(
                "NV12 page-aligned length overflow",
            ))?;
        let map_len_u32 = u32::try_from(map_len)
            .map_err(|_| HdalError::InvalidBitstream("NV12 mapped length exceeds u32"))?;

        let mapped = MmapRingBuf::map(
            Arc::clone(&self.backend),
            HdVideoencBufInfo {
                phy_addr: map_base_pa,
                buf_size: map_len_u32,
            },
        )?;
        let flush_pa = y_pa & !63;
        let flush_start_off = flush_pa - map_base_pa;
        let flush_end_off = ((y_pa - map_base_pa)
            .saturating_add(total_u32)
            .saturating_add(63)
            & !63)
            .min(map_len_u32);
        let flush_len = flush_end_off.saturating_sub(flush_start_off);
        if flush_len > 0 {
            // Double cache flush for ARMv7 PL310 L1/L2 ordering safety (`04` §4 `[V]`):
            // 1st call flushes/invalidates PL310 L2; 2nd clears any Cortex-A9 L1 speculative
            // prefetch pulled from stale L2 before CPU reads the NV12 planes.
            let _ = mapped.flush_cache_range(flush_pa, flush_len);
            let _ = mapped.flush_cache_range(flush_pa, flush_len);
        }

        #[cfg(all(target_os = "linux", not(test)))]
        {
            static NV12_DIAG_COUNT: std::sync::atomic::AtomicU32 =
                std::sync::atomic::AtomicU32::new(0);
            let n = NV12_DIAG_COUNT.fetch_add(1, Ordering::Relaxed);
            if n < 3 {
                eprintln!(
                    "nvt-hdal: [nv12] diag #{} dim={}x{} stride={}/{} y_pa={:#010x} uv_pa={:#010x}",
                    n + 1,
                    w,
                    h,
                    y_stride,
                    uv_stride,
                    y_pa,
                    uv_pa
                );
            }
        }

        Ok(MappedNv12Frame {
            mapped,
            y_pa,
            uv_pa,
            width: w,
            height: h,
            y_stride,
            uv_stride,
            y_len,
            uv_len,
            _guard: self,
        })
    }

    /// Explicitly releases the video frame back to `videoproc`.
    pub fn release(mut self) -> Result<()> {
        self.released = true;
        check(
            "hd_videoproc_release_out_buf",
            self.backend
                .videoproc_release_out_buf(self.path_id, &self.frame),
        )
    }
}

impl<B: HdalBackend> Drop for VideoFrameGuard<'_, B> {
    fn drop(&mut self) {
        if !self.released {
            self.released = true;
            let _ = self
                .backend
                .videoproc_release_out_buf(self.path_id, &self.frame);
        }
    }
}

/// Temporarily `mmap`'d NV12 frame borrowed from [`VideoFrameGuard`].
pub struct MappedNv12Frame<'a, B: HdalBackend> {
    mapped: MmapRingBuf<B>,
    y_pa: u32,
    uv_pa: u32,
    width: u32,
    height: u32,
    y_stride: u32,
    uv_stride: u32,
    y_len: usize,
    uv_len: usize,
    _guard: &'a VideoFrameGuard<'a, B>,
}

impl<B: HdalBackend> MappedNv12Frame<'_, B> {
    #[inline]
    pub fn width(&self) -> u32 {
        self.width
    }
    #[inline]
    pub fn height(&self) -> u32 {
        self.height
    }
    #[inline]
    pub fn y_stride(&self) -> u32 {
        self.y_stride
    }
    #[inline]
    pub fn uv_stride(&self) -> u32 {
        self.uv_stride
    }
    pub fn y_plane(&self) -> Result<&[u8]> {
        let data = self.mapped.slice(self.y_pa, self.y_len as u32)?;
        let (first, second) = data.as_slices();
        if !second.is_empty() {
            return Err(HdalError::InvalidBitstream("unexpected NV12 wrap"));
        }
        Ok(first)
    }
    pub fn uv_plane(&self) -> Result<&[u8]> {
        let data = self.mapped.slice(self.uv_pa, self.uv_len as u32)?;
        let (first, second) = data.as_slices();
        if !second.is_empty() {
            return Err(HdalError::InvalidBitstream("unexpected NV12 UV wrap"));
        }
        Ok(first)
    }
}

impl<B: HdalBackend> Drop for StartedVideoProc<'_, B> {
    fn drop(&mut self) {
        {
            let _guard = self.ctrl_lock.lock().unwrap_or_else(|e| e.into_inner());
            self.active.store(false, Ordering::Release);
        }
        let _ = self.path.backend.videoproc_stop(self.path.path_id);
    }
}

// ---------------------------------------------------------------------------
// VideoEnc RAII wrappers + BitstreamGuard
// ---------------------------------------------------------------------------

pub struct VideoEnc<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> VideoEnc<B> {
    pub fn init(ctx: &HdalContext<B>) -> Result<Self> {
        let backend = Arc::clone(ctx.backend());
        check("hd_videoenc_init", backend.videoenc_init())?;
        Ok(Self { backend })
    }

    pub fn open_path(&self, in_id: HdPathId, out_id: HdPathId) -> Result<VideoEncPath<B>> {
        let mut path_id = 0;
        check(
            "hd_videoenc_open",
            self.backend.videoenc_open(in_id, out_id, &mut path_id),
        )?;
        Ok(VideoEncPath {
            backend: Arc::clone(&self.backend),
            path_id,
            last_out_h26x: Arc::new(Mutex::new(None)),
        })
    }

    pub fn bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> Result<VideoEncBind<B>> {
        check(
            "hd_videoenc_bind",
            self.backend.videoenc_bind(out_id, dest_in_id),
        )?;
        Ok(VideoEncBind {
            backend: Arc::clone(&self.backend),
            out_id,
        })
    }
}

impl<B: HdalBackend> Drop for VideoEnc<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoenc_uninit();
    }
}

pub struct VideoEncPath<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
    last_out_h26x: Arc<Mutex<Option<HdVideoencOutH26x>>>,
}

impl<B: HdalBackend> VideoEncPath<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_path_config(&self, cfg: &HdVideoencPathConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_PATH_CONFIG,
                (cfg as *const HdVideoencPathConfig).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(PATH_CONFIG)", rc)
    }

    pub fn set_in(&self, cfg: &HdVideoencIn) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_IN,
                (cfg as *const HdVideoencIn).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(IN)", rc)
    }

    pub fn set_out_h26x(&self, cfg: &HdVideoencOutH26x) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_ENC_PARAM,
                (cfg as *const HdVideoencOutH26x).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(OUT_ENC_PARAM h26x)", rc)?;
        *self.last_out_h26x.lock().unwrap_or_else(|e| e.into_inner()) = Some(*cfg);
        Ok(())
    }

    /// Sets encoder input frame-rate control (`HD_VIDEOENC_PARAM_IN_FRC`, id 24; `05` §4 `[V]`).
    pub fn set_in_frc(&self, frc: HdVideoFrc) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_IN_FRC,
                (&raw const frc).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(IN_FRC)", rc)
    }

    pub fn set_out_jpeg(&self, cfg: &HdVideoencOutJpeg) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_ENC_PARAM,
                (cfg as *const HdVideoencOutJpeg).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(OUT_ENC_PARAM jpeg)", rc)
    }

    pub fn set_rate_control_cbr(&self, cfg: &HdH26xEncRcCbr) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
                (cfg as *const HdH26xEncRcCbr).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(RATE_CONTROL CBR)", rc)
    }

    pub fn set_rate_control_vbr(&self, cfg: &HdH26xEncRcVbr) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
                (cfg as *const HdH26xEncRcVbr).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(RATE_CONTROL VBR)", rc)
    }

    pub fn set_rate_control_fixqp(&self, cfg: &HdH26xEncRcFixQp) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
                (cfg as *const HdH26xEncRcFixQp).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(RATE_CONTROL FIXQP)", rc)
    }

    pub fn set_func_config(&self, cfg: &HdVideoencFuncConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_FUNC_CONFIG,
                (cfg as *const HdVideoencFuncConfig).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(FUNC_CONFIG)", rc)
    }

    /// Marks `HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME` dirty (`05` §4).
    ///
    /// Note: per `05-hdal-videoenc-videodec.md` §4 `[V]`, `hd_videoenc_set(path, 15, &1)` alone
    /// does not issue an ioctl; callers on a running stream must follow with `hd_videoenc_start`
    /// (use `StartedVideoEnc::request_iframe` or `VideoEncControl::request_iframe`).
    pub fn set_request_iframe(&self) -> Result<()> {
        let req = HdH26xEncRequestIframe { enable: 1 };
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME,
                (&req as *const HdH26xEncRequestIframe).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(REQUEST_IFRAME)", rc)
    }

    /// Queries `HD_VIDEOENC_BUFINFO` (only valid once path is in `START` state).
    pub fn get_bufinfo(&self) -> Result<HdVideoencBufInfo> {
        let mut info = HdVideoencBufInfo::default();
        let rc = unsafe {
            self.backend.videoenc_get(
                self.path_id,
                HD_VIDEOENC_PARAM_BUFINFO,
                (&mut info as *mut HdVideoencBufInfo).cast::<c_void>(),
            )
        };
        check("hd_videoenc_get(BUFINFO)", rc)?;
        Ok(info)
    }

    /// Starts the encoder path, fetches `BUFINFO`, and maps its bitstream ring buffer.
    ///
    /// On `Drop` (including error/panic unwind), stops the encoder **before** unmapping
    /// the ring buffer (`09-board-peripherals.md` §5 step 11).
    pub fn start_and_mmap(&self) -> Result<StartedVideoEnc<'_, B>> {
        check(
            "hd_videoenc_start",
            self.backend.videoenc_start(self.path_id),
        )?;
        // If `get_bufinfo` or `MmapRingBuf::map` fails, stop the path cleanly before returning.
        let info = match self.get_bufinfo() {
            Ok(info) => info,
            Err(e) => {
                let _ = self.backend.videoenc_stop(self.path_id);
                return Err(e);
            }
        };
        let ring = match MmapRingBuf::map(Arc::clone(&self.backend), info) {
            Ok(ring) => ring,
            Err(e) => {
                let _ = self.backend.videoenc_stop(self.path_id);
                return Err(e);
            }
        };
        Ok(StartedVideoEnc {
            path: self,
            ring,
            ctrl_lock: Arc::new(Mutex::new(())),
            active: Arc::new(AtomicBool::new(true)),
            snap_slot: Arc::new(Mutex::new(None)),
            last_out_h26x: Arc::clone(&self.last_out_h26x),
        })
    }
}

impl<B: HdalBackend> Drop for VideoEncPath<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoenc_close(self.path_id);
    }
}

pub struct VideoEncBind<B: HdalBackend> {
    backend: Arc<B>,
    out_id: HdPathId,
}

impl<B: HdalBackend> Drop for VideoEncBind<B> {
    fn drop(&mut self) {
        let _ = self.backend.videoenc_unbind(self.out_id);
    }
}

/// Reusable mapped DMA block for `TRIG_SNAPSHOT` (`04` §4, `05` §4).
///
/// Field declaration order ensures `mapped` (`hd_common_mem_munmap`) drops **before** `_blk`
/// (`hd_common_mem_release_block`).
struct ReusableSnapshotSlot<B: HdalBackend> {
    pool_type: u32,
    buf_size: u32,
    phy_addr: u32,
    mapped: MmapRingBuf<B>,
    _blk: VbBlockGuard<B>,
}

impl<B: HdalBackend> ReusableSnapshotSlot<B> {
    fn alloc(backend: Arc<B>, pool_type: u32, buf_size: u32) -> Result<Self> {
        let blk = VbBlockGuard::alloc(
            Arc::clone(&backend),
            pool_type,
            buf_size,
            HD_COMMON_MEM_DDR_ID_0,
        )?;
        let phy_addr = blk.phy_addr()?;
        let mapped = MmapRingBuf::map(backend, HdVideoencBufInfo { phy_addr, buf_size })?;
        Ok(Self {
            pool_type,
            buf_size,
            phy_addr,
            mapped,
            _blk: blk,
        })
    }
}

/// Rate-control configuration for live H.264/H.265 stream reconfiguration (`05` §4 `[V]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LiveRateControl {
    Cbr(HdH26xEncRcCbr),
    Vbr(HdH26xEncRcVbr),
    FixQp(HdH26xEncRcFixQp),
}

impl LiveRateControl {
    /// Builds a CBR rate-control struct with balanced QP bounds for live reconfiguration.
    pub const fn cbr(bitrate_bps: u32, fps: u32) -> Self {
        Self::Cbr(HdH26xEncRcCbr {
            rc_mode: HD_RC_MODE_CBR,
            bitrate: bitrate_bps,
            frame_rate_base: fps,
            frame_rate_incr: 1,
            init_i_qp: 26,
            max_i_qp: 45,
            min_i_qp: 10,
            init_p_qp: 28,
            max_p_qp: 45,
            min_p_qp: 10,
            pad: [0; 2],
            static_time: 4,
            ip_weight: 0,
            key_p_period: 0,
            kp_weight: 0,
            p2_weight: 0,
            p3_weight: 0,
            lt_weight: 0,
            motion_aq_str: 0,
            max_frame_size: 0,
            reserved: [0; 5],
        })
    }

    /// Builds a VBR rate-control struct with balanced QP bounds for live reconfiguration.
    pub const fn vbr(bitrate_bps: u32, fps: u32, change_pos: u32) -> Self {
        Self::Vbr(HdH26xEncRcVbr {
            rc_mode: HD_RC_MODE_VBR,
            bitrate: bitrate_bps,
            frame_rate_base: fps,
            frame_rate_incr: 1,
            init_i_qp: 26,
            max_i_qp: 45,
            min_i_qp: 10,
            init_p_qp: 28,
            max_p_qp: 45,
            min_p_qp: 10,
            pad: [0; 2],
            static_time: 4,
            ip_weight: 0,
            change_pos: if change_pos > 100 { 100 } else { change_pos },
            key_p_period: 0,
            kp_weight: 0,
            p2_weight: 0,
            p3_weight: 0,
            lt_weight: 0,
            motion_aq_str: 0,
            max_frame_size: 0,
            reserved: [0; 4],
        })
    }

    /// Builds a fixed-QP rate-control struct for live reconfiguration.
    pub const fn fix_qp(fps: u32, fix_i_qp: u8, fix_p_qp: u8) -> Self {
        Self::FixQp(HdH26xEncRcFixQp {
            rc_mode: HD_RC_MODE_FIXQP,
            frame_rate_base: fps,
            frame_rate_incr: 1,
            fix_i_qp: if fix_i_qp > 51 { 51 } else { fix_i_qp },
            fix_p_qp: if fix_p_qp > 51 { 51 } else { fix_p_qp },
            pad: [0; 2],
            reserved: [0; 16],
        })
    }
}

/// Thread-safe, `'static` control handle for a started `VideoEnc` path.
///
/// Can be cloned into RTSP `on_play` callbacks (`request_iframe`), HTTP `/snapshot.jpg`
/// handlers (`capture_snapshot`), and live stream control endpoints (`update_rate_control`,
/// `update_gop`, `update_in_frc`, `reconfigure_stream`) safely. Serializes control calls with
/// `StartedVideoEnc::Drop` so no control ioctl can race with or run after `hd_videoenc_stop`,
/// and caches a single reusable DMA snapshot buffer (`04` §4: flushed via
/// `hd_common_mem_flush_cache` before each CPU read, unmapped & released strictly before
/// `videoenc_stop` on drop).
pub struct VideoEncControl<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
    ctrl_lock: Arc<Mutex<()>>,
    active: Arc<AtomicBool>,
    snap_slot: Arc<Mutex<Option<ReusableSnapshotSlot<B>>>>,
    last_out_h26x: Arc<Mutex<Option<HdVideoencOutH26x>>>,
}

impl<B: HdalBackend> Clone for VideoEncControl<B> {
    fn clone(&self) -> Self {
        Self {
            backend: Arc::clone(&self.backend),
            path_id: self.path_id,
            ctrl_lock: Arc::clone(&self.ctrl_lock),
            active: Arc::clone(&self.active),
            snap_slot: Arc::clone(&self.snap_slot),
            last_out_h26x: Arc::clone(&self.last_out_h26x),
        }
    }
}

impl<B: HdalBackend> VideoEncControl<B> {
    #[inline]
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.active.load(Ordering::Acquire)
    }

    /// Requests an immediate one-shot IDR frame on this running H.264/H.265 encoder path.
    ///
    /// Executes the verified two-step sequence (`05-hdal-videoenc-videodec.md` §4 `[V]`):
    /// `hd_videoenc_set(path, 15, &{ enable: 1 })` followed immediately by `hd_videoenc_start(path)`
    /// to flush dirty kernel param `0xf02b`.
    pub fn request_iframe(&self) -> Result<()> {
        let _guard = self.ctrl_lock.lock().unwrap_or_else(|e| e.into_inner());
        if !self.active.load(Ordering::Acquire) {
            return Err(HdalError::Api {
                op: "request_iframe",
                code: HD_ERR_NOT_START,
            });
        }
        let req = HdH26xEncRequestIframe { enable: 1 };
        // SAFETY: `req` matches 4-byte `HD_H26XENC_REQUEST_IFRAME` layout.
        let rc = unsafe {
            self.backend.videoenc_set(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME,
                (&req as *const HdH26xEncRequestIframe).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(REQUEST_IFRAME)", rc)?;
        check(
            "hd_videoenc_start(commit REQUEST_IFRAME)",
            self.backend.videoenc_start(self.path_id),
        )
    }

    /// Updates encoder rate-control parameters (`CBR` / `VBR` / `FIXQP`) live without stopping
    /// the stream (`05` §4 `[V]`: `hd_videoenc_set(OUT_RATE_CONTROL)` + `hd_videoenc_start()`).
    pub fn update_rate_control(&self, rc: LiveRateControl) -> Result<()> {
        self.reconfigure_stream(Some(rc), None, None)
    }

    /// Updates the encoder GOP interval live without stopping the stream (`05` §4, `11` §5.1 `[V]`).
    ///
    /// Requires `set_out_h26x` to have been configured on this path before starting.
    pub fn update_gop(&self, gop_num: u32) -> Result<()> {
        if gop_num == 0 || gop_num > 4096 {
            return Err(HdalError::InvalidConfig(
                "gop_num must be in range 1..=4096",
            ));
        }
        self.reconfigure_stream(None, Some(gop_num), None)
    }

    /// Updates encoder input FPS decimation live (`HD_VIDEOENC_PARAM_IN_FRC`, id 24 + `start()`
    /// flush; `05` §4 `[V]`). Pass `(0, 0)` for passthrough.
    pub fn update_in_frc(&self, dst_fps: u32, src_fps: u32) -> Result<()> {
        self.reconfigure_stream(None, None, Some((dst_fps, src_fps)))
    }

    /// Atomically applies any combination of live GOP, input FRC, and rate-control updates under
    /// a single control lock and commits with one `hd_videoenc_start(path)` flush (`05` §4 `[V]`).
    pub fn reconfigure_stream(
        &self,
        rc: Option<LiveRateControl>,
        gop_num: Option<u32>,
        in_frc: Option<(u32, u32)>,
    ) -> Result<()> {
        if let Some(g) = gop_num
            && (g == 0 || g > 4096)
        {
            return Err(HdalError::InvalidConfig(
                "gop_num must be in range 1..=4096",
            ));
        }
        if let Some(LiveRateControl::Cbr(ref c)) = rc
            && (c.bitrate == 0 || c.frame_rate_base == 0 || c.frame_rate_incr == 0)
        {
            return Err(HdalError::InvalidConfig(
                "CBR requires non-zero bitrate, frame_rate_base, and frame_rate_incr",
            ));
        }
        if let Some(LiveRateControl::Vbr(ref v)) = rc
            && (v.bitrate == 0 || v.frame_rate_base == 0 || v.frame_rate_incr == 0)
        {
            return Err(HdalError::InvalidConfig(
                "VBR requires non-zero bitrate, frame_rate_base, and frame_rate_incr",
            ));
        }
        if let Some(LiveRateControl::FixQp(ref f)) = rc
            && (f.frame_rate_base == 0 || f.frame_rate_incr == 0)
        {
            return Err(HdalError::InvalidConfig(
                "FIXQP requires non-zero frame_rate_base and frame_rate_incr",
            ));
        }
        if rc.is_none() && gop_num.is_none() && in_frc.is_none() {
            return Ok(());
        }

        let _guard = self.ctrl_lock.lock().unwrap_or_else(|e| e.into_inner());
        if !self.active.load(Ordering::Acquire) {
            return Err(HdalError::Api {
                op: "reconfigure_stream",
                code: HD_ERR_NOT_START,
            });
        }

        if let Some(new_gop) = gop_num {
            let mut cached = self.last_out_h26x.lock().unwrap_or_else(|e| e.into_inner());
            let mut out = cached.ok_or(HdalError::InvalidConfig(
                "update_gop requires set_out_h26x before start",
            ))?;
            out.gop_num = new_gop;
            let res = unsafe {
                self.backend.videoenc_set(
                    self.path_id,
                    HD_VIDEOENC_PARAM_OUT_ENC_PARAM,
                    (&raw const out).cast::<c_void>(),
                )
            };
            check("hd_videoenc_set(OUT_ENC_PARAM gop)", res)?;
            *cached = Some(out);
        }

        if let Some((dst_fps, src_fps)) = in_frc {
            let frc = if dst_fps == 0 || src_fps == 0 {
                HdVideoFrc::passthrough()
            } else {
                HdVideoFrc::ratio(dst_fps, src_fps)
            };
            let res = unsafe {
                self.backend.videoenc_set(
                    self.path_id,
                    HD_VIDEOENC_PARAM_IN_FRC,
                    (&raw const frc).cast::<c_void>(),
                )
            };
            check("hd_videoenc_set(IN_FRC)", res)?;
        }

        if let Some(live_rc) = rc {
            let res = match live_rc {
                LiveRateControl::Cbr(cfg) => unsafe {
                    self.backend.videoenc_set(
                        self.path_id,
                        HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
                        (&raw const cfg).cast::<c_void>(),
                    )
                },
                LiveRateControl::Vbr(cfg) => unsafe {
                    self.backend.videoenc_set(
                        self.path_id,
                        HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
                        (&raw const cfg).cast::<c_void>(),
                    )
                },
                LiveRateControl::FixQp(cfg) => unsafe {
                    self.backend.videoenc_set(
                        self.path_id,
                        HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
                        (&raw const cfg).cast::<c_void>(),
                    )
                },
            };
            check("hd_videoenc_set(OUT_RATE_CONTROL)", res)?;
        }

        check(
            "hd_videoenc_start(commit live reconfigure)",
            self.backend.videoenc_start(self.path_id),
        )
    }

    /// Captures a synchronous hardware JPEG snapshot from this running H.264/H.265 encoder path
    /// via `HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT` (`id 16`; `05` §4 `[V]`).
    ///
    /// Preconditions: encoder path configured with `source_output = 1` on both `PATH_CONFIG` and
    /// `OUT_ENC_PARAM`, and `cfg.pool_type` (default `0x64`) initialized with a block of size
    /// `>= cfg.buf_size >= (w * h * 3) / 20`.
    pub fn capture_snapshot(&self, cfg: SnapshotConfig) -> Result<Vec<u8>> {
        let mut out = Vec::new();
        let _ = self.capture_snapshot_into(cfg, &mut out)?;
        Ok(out)
    }

    /// Captures a hardware JPEG snapshot into a caller-provided buffer (clearing `out` first),
    /// reusing the mapped DMA buffer across calls and invalidating CPU cache before reading.
    pub fn capture_snapshot_into(&self, cfg: SnapshotConfig, out: &mut Vec<u8>) -> Result<usize> {
        if cfg.buf_size == 0 || cfg.quality == 0 || cfg.quality > 100 {
            return Err(HdalError::InvalidConfig(
                "SnapshotConfig requires buf_size > 0 and quality in 1..=100",
            ));
        }

        let _guard = self.ctrl_lock.lock().unwrap_or_else(|e| e.into_inner());
        if !self.active.load(Ordering::Acquire) {
            return Err(HdalError::Api {
                op: "capture_snapshot",
                code: HD_ERR_NOT_START,
            });
        }

        let mut slot_guard = self.snap_slot.lock().unwrap_or_else(|e| e.into_inner());
        let needs_alloc = match slot_guard.as_ref() {
            Some(s) => s.pool_type != cfg.pool_type || s.buf_size != cfg.buf_size,
            None => true,
        };
        if needs_alloc {
            *slot_guard = None;
            *slot_guard = Some(ReusableSnapshotSlot::alloc(
                Arc::clone(&self.backend),
                cfg.pool_type,
                cfg.buf_size,
            )?);
        }
        let slot = slot_guard.as_ref().expect("slot populated above");

        let mut snap = HdH26xEncTrigSnapshot {
            phy_addr: slot.phy_addr,
            size: cfg.buf_size,
            image_quality: cfg.quality,
        };
        // SAFETY: `snap` is a writable 12-byte `HD_H26XENC_TRIG_SNAPSHOT`; `libhdal.so` writes
        // actual JPEG byte count back into `snap.size` (`05` §4 `[V]`).
        let rc = unsafe {
            self.backend.videoenc_set_mut(
                self.path_id,
                HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT,
                (&raw mut snap).cast::<c_void>(),
            )
        };
        check("hd_videoenc_set(TRIG_SNAPSHOT)", rc)?;

        if snap.size == 0 || snap.size > cfg.buf_size {
            return Err(HdalError::InvalidBitstream(
                "TRIG_SNAPSHOT returned invalid JPEG byte length",
            ));
        }

        // `04` §4 [V]: kernel JPEG driver does not post-DMA invalidate; flush cache (64 B aligned)
        // before CPU read so reused cacheable `mmap` buffers never return stale lines.
        let flush_len = (snap.size.saturating_add(63) & !63).min(slot.buf_size);
        slot.mapped.flush_cache_range(slot.phy_addr, flush_len)?;

        let data = slot.mapped.slice(slot.phy_addr, snap.size)?;
        out.clear();
        out.reserve(data.len());
        let (first, second) = data.as_slices();
        out.extend_from_slice(first);
        if !second.is_empty() {
            out.extend_from_slice(second);
        }
        Ok(out.len())
    }
}

/// A running encoder path paired with its mapped bitstream ring buffer.
///
/// Safe to share across `std::thread::scope` via `&StartedVideoEnc<'_, B>`.
/// `Drop::drop` releases any cached snapshot buffer and runs `hd_videoenc_stop` **before**
/// field `ring` drops (`hd_common_mem_munmap`).
pub struct StartedVideoEnc<'a, B: HdalBackend> {
    path: &'a VideoEncPath<B>,
    ring: MmapRingBuf<B>,
    ctrl_lock: Arc<Mutex<()>>,
    active: Arc<AtomicBool>,
    snap_slot: Arc<Mutex<Option<ReusableSnapshotSlot<B>>>>,
    last_out_h26x: Arc<Mutex<Option<HdVideoencOutH26x>>>,
}

impl<'a, B: HdalBackend> StartedVideoEnc<'a, B> {
    #[inline]
    pub fn path_id(&self) -> HdPathId {
        self.path.path_id
    }

    #[cfg(test)]
    #[inline]
    pub(crate) fn ring_buf(&self) -> &MmapRingBuf<B> {
        &self.ring
    }

    /// Returns a cloneable, `'static`, `Send + Sync` control handle for RTSP `PLAY` IDR requests,
    /// HTTP `/snapshot.jpg` triggers, and live bitrate/GOP/FPS reconfiguration.
    pub fn control_handle(&self) -> VideoEncControl<B> {
        VideoEncControl {
            backend: Arc::clone(&self.path.backend),
            path_id: self.path.path_id,
            ctrl_lock: Arc::clone(&self.ctrl_lock),
            active: Arc::clone(&self.active),
            snap_slot: Arc::clone(&self.snap_slot),
            last_out_h26x: Arc::clone(&self.last_out_h26x),
        }
    }

    /// Requests an immediate one-shot IDR frame (`set(15)` + `start()`, `05` §4 `[V]`).
    pub fn request_iframe(&self) -> Result<()> {
        self.control_handle().request_iframe()
    }

    /// Updates encoder rate control (`CBR`/`VBR`/`FIXQP`) live without stopping (`05` §4 `[V]`).
    pub fn update_rate_control(&self, rc: LiveRateControl) -> Result<()> {
        self.control_handle().update_rate_control(rc)
    }

    /// Updates encoder GOP interval live without stopping (`05` §4 `[V]`).
    pub fn update_gop(&self, gop_num: u32) -> Result<()> {
        self.control_handle().update_gop(gop_num)
    }

    /// Updates encoder input FPS decimation live (`HD_VIDEOENC_PARAM_IN_FRC`, `05` §4 `[V]`).
    pub fn update_in_frc(&self, dst_fps: u32, src_fps: u32) -> Result<()> {
        self.control_handle().update_in_frc(dst_fps, src_fps)
    }

    /// Atomically reconfigures rate control, GOP, and/or input FRC on a running encoder.
    pub fn reconfigure_stream(
        &self,
        rc: Option<LiveRateControl>,
        gop_num: Option<u32>,
        in_frc: Option<(u32, u32)>,
    ) -> Result<()> {
        self.control_handle()
            .reconfigure_stream(rc, gop_num, in_frc)
    }

    /// Captures a synchronous hardware JPEG snapshot via `TRIG_SNAPSHOT` (`id 16`, `05` §4 `[V]`).
    pub fn capture_snapshot(&self, cfg: SnapshotConfig) -> Result<Vec<u8>> {
        self.control_handle().capture_snapshot(cfg)
    }

    /// Captures a synchronous hardware JPEG snapshot into `out`.
    pub fn capture_snapshot_into(&self, cfg: SnapshotConfig, out: &mut Vec<u8>) -> Result<usize> {
        self.control_handle().capture_snapshot_into(cfg, out)
    }

    /// Pulls the next encoded frame with zero heap allocations.
    ///
    /// Returns `Err(HdalError::TimedOut)` if `wait_ms >= 0` expires without a frame.
    /// Returned `BitstreamGuard` guarantees `hd_videoenc_release_out_buf` on `Drop`.
    /// Note (`04` §4 `[V]`): kernel codec drivers already invalidate L1 + PL310 L2 before
    /// returning, so no `hd_common_mem_flush_cache` is needed here.
    pub fn pull_frame(&self, wait_ms: i32) -> Result<BitstreamGuard<'_, B>> {
        let mut bs = HdVideoencBs::default();
        check(
            "hd_videoenc_pull_out_buf",
            self.path
                .backend
                .videoenc_pull_out_buf(self.path.path_id, &mut bs, wait_ms),
        )?;
        // Immediately construct the RAII guard so even validation errors release the block.
        let guard = BitstreamGuard {
            backend: self.path.backend.as_ref(),
            path_id: self.path.path_id,
            bs,
            ring: &self.ring,
            released: false,
        };
        if guard.bs.sign != HD_VIDEOENC_BS_SIGN {
            return Err(HdalError::InvalidBitstream(
                "unexpected HD_VIDEOENC_BS sign",
            ));
        }
        if guard.bs.pack_num == 0 || guard.bs.pack_num as usize > guard.bs.video_pack.len() {
            return Err(HdalError::InvalidBitstream(
                "HD_VIDEOENC_BS pack_num out of range 1..=4",
            ));
        }
        Ok(guard)
    }
}

impl<B: HdalBackend> Drop for StartedVideoEnc<'_, B> {
    fn drop(&mut self) {
        // Prevent any in-flight or future `VideoEncControl` call from racing with `videoenc_stop`,
        // and unmap/release any cached snapshot block before stopping the encoder.
        {
            let _guard = self.ctrl_lock.lock().unwrap_or_else(|e| e.into_inner());
            self.active.store(false, Ordering::Release);
            *self.snap_slot.lock().unwrap_or_else(|e| e.into_inner()) = None;
        }
        // Runs BEFORE `self.ring` is dropped, guaranteeing `stop` precedes `munmap`.
        let _ = self.path.backend.videoenc_stop(self.path.path_id);
    }
}

/// RAII guard for a pulled `HdVideoencBs`. Always calls `hd_videoenc_release_out_buf` on drop.
pub struct BitstreamGuard<'a, B: HdalBackend> {
    backend: &'a B,
    path_id: HdPathId,
    bs: HdVideoencBs,
    ring: &'a MmapRingBuf<B>,
    released: bool,
}

impl<'a, B: HdalBackend> BitstreamGuard<'a, B> {
    #[inline]
    pub fn raw(&self) -> &HdVideoencBs {
        &self.bs
    }

    #[inline]
    pub fn codec_type(&self) -> u32 {
        self.bs.vcodec_format
    }

    #[inline]
    pub fn frame_count(&self) -> u64 {
        self.bs.count
    }

    #[inline]
    pub fn timestamp_us(&self) -> u64 {
        self.bs.timestamp
    }

    #[inline]
    pub fn pack_count(&self) -> usize {
        self.bs.pack_num as usize
    }

    #[inline]
    pub fn pack_type(&self, idx: usize) -> Option<u32> {
        if idx < self.pack_count() {
            Some(self.bs.video_pack[idx].pack_type)
        } else {
            None
        }
    }

    #[inline]
    pub fn pack_size(&self, idx: usize) -> Option<u32> {
        if idx < self.pack_count() {
            Some(self.bs.video_pack[idx].size)
        } else {
            None
        }
    }

    /// Returns a zero-allocation view into the ring buffer for `video_pack[idx]`.
    #[inline]
    pub fn pack_data(&self, idx: usize) -> Result<PackData<'_>> {
        if idx >= self.pack_count() {
            return Err(HdalError::InvalidBitstream("pack index out of bounds"));
        }
        let pack = self.bs.video_pack[idx];
        self.ring.slice(pack.phy_addr, pack.size)
    }

    /// Explicitly flushes/invalidates CPU cache for `video_pack[idx]` in the cacheable ring buffer.
    pub fn flush_pack_cache(&self, idx: usize) -> Result<()> {
        if idx >= self.pack_count() {
            return Err(HdalError::InvalidBitstream("pack index out of bounds"));
        }
        let pack = self.bs.video_pack[idx];
        self.ring.flush_cache_range(pack.phy_addr, pack.size)
    }

    /// Explicitly releases the bitstream buffer and propagates any release error.
    pub fn release(mut self) -> Result<()> {
        self.released = true;
        check(
            "hd_videoenc_release_out_buf",
            self.backend
                .videoenc_release_out_buf(self.path_id, &self.bs),
        )
    }
}

impl<B: HdalBackend> Drop for BitstreamGuard<'_, B> {
    fn drop(&mut self) {
        if !self.released {
            self.released = true;
            let _ = self
                .backend
                .videoenc_release_out_buf(self.path_id, &self.bs);
        }
    }
}
