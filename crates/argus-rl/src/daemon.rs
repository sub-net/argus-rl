//! Core `argus-rl` dual-stream camera daemon orchestration (Milestone 3 + Recovery/OTA).
//!
//! Generic over `nvt_hdal::HdalBackend` and `nvt_board::IspControl` so the exact same
//! startup, RTSP video+audio fanout, HTTP server, day/night CDS + 3DNR motion + optional
//! watchdog loop, degraded recovery mode, streaming OTA, clean reboot, and reverse-order
//! RAII teardown run on both live Novatek hardware and host `--dry-run-mock` / E2E tests.

use std::fs;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, RwLock};
use std::time::{Duration, Instant};

use nvt_board::{
    AfCoordinatorState, AfPtzCoordinator, AfSweepOutcome, AntiFlicker, BoardError, BoardPaths,
    ContrastAfConfig, DEFAULT_IR_AF_SETTLE_DELAY, DEFAULT_ISP_DTB_PATH,
    DEFAULT_RESET_HOLD_DURATION, DayNightConfig, DayNightController, DayNightStatus,
    FocusScoreSource, IR_LED_PWM_CHANNEL, ImageSettings, IrCutController, IrLedPwm, IrMode,
    IrState, IspControl, LensMotor, LiveDayNightController, MockIspControl, MockLensMotor,
    MockPanTilt, MockSpotlight, MotionConfig, MotionDetector, NvtIspVaStats, PanDir, PanTiltDriver,
    PtzBusy, PtzCapabilities, PtzPosition, RESET_BUTTON_GPIO, ResetButton, ResetButtonEvent,
    SAR_ADC_IIO_REL, SarAdc, SpotlightPwm, THERMAL_ZONE0_TEMP_REL, TiltDir, VaFocusMetrics,
    Watchdog, detect_sensor, try_read_soc_temp_celsius,
};
use nvt_hdal::sys::{
    H264_NALU_IDR, H265_NALU_IDR_N_LP, H265_NALU_IDR_W_RADL, HD_AUDIOCAP_0_CTRL,
    HD_AUDIOCAP_0_IN_0, HD_AUDIOCAP_0_OUT_0, HD_AUDIOENC_0_IN_0, HD_AUDIOENC_0_OUT_0,
    HD_CODEC_TYPE_H264, HD_CODEC_TYPE_H265, HD_COMMON_MEM_DDR_ID_0, HD_FRAME_TYPE_IDR,
    HD_H264E_CABAC_CODING, HD_H264E_LEVEL_3_1, HD_H264E_MAIN_PROFILE, HD_H265E_CABAC_CODING,
    HD_H265E_LEVEL_5_0, HD_H265E_MAIN_PROFILE, HD_RC_MODE_CBR, HD_VIDEO_PXLFMT_RAW12,
    HD_VIDEO_PXLFMT_YUV420, HD_VIDEOCAP_0_CTRL, HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0,
    HD_VIDEOCAP_CTRL_FUNC_AE, HD_VIDEOCAP_CTRL_FUNC_AWB, HD_VIDEOCAP_SEN_MODE_AUTO,
    HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_0, HD_VIDEOENC_0_OUT_1,
    HD_VIDEOPROC_0_CTRL, HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, HD_VIDEOPROC_0_OUT_4,
    HD_VIDEOPROC_CTRL_FUNC_3DNR, HD_VIDEOPROC_PIPE_RAWALL, HdDim, HdH26xEncRcCbr, HdVideocapCtrl,
    HdVideocapDrvConfig, HdVideocapFuncConfig, HdVideocapIn, HdVideocapOut, HdVideoencIn,
    HdVideoencOutH26x, HdVideoencPathConfig, HdVideoprocCtrl, HdVideoprocDevConfig,
    HdVideoprocFuncConfigCtrl, HdVideoprocOut, POOL_BLK_YUV420_640X360, hd_video_frc_ratio,
};
use nvt_hdal::{
    AudioCap, AudioEnc, AudioPreset, DEFAULT_SNAPSHOT_QUALITY, HdalBackend, HdalContext,
    LiveRateControl, MemPools, PrivacyMaskController, PrivacyMaskRect, SnapshotConfig,
    StartedAudioEnc, StartedVideoEnc, VideoCap, VideoEnc, VideoEncControl, VideoProc,
    VideoProcControl, dual_stream_pools_for_sensor,
};
use onvif_lite::{OnvifCredentials, OnvifRequest, OnvifResponse, OnvifService};
use rtsp_server::{
    AudioCodec, AudioTrackHandle, BasicAuth, Codec, DEFAULT_CLIENT_QUEUE_CAPACITY,
    DEFAULT_MAX_CLIENTS, DEFAULT_MTU, RtspConfig, RtspMetrics, RtspServer, TrackHandle,
};

use crate::api_json::{
    AuthUpdate, ImageUpdate, MaskRegionView, MaskSetRequest, MotionConfigUpdate, MotionConfigView,
    RcModeArg, VideoConfigView, VideoStreamTarget, VideoStreamView, VideoUpdate,
};
use crate::cli::{CliArgs, DEFAULT_PULL_TIMEOUT_MS, IrModeArg};
use crate::diag::{DiagPaths, collect_diagnostics};
use crate::http::{
    AfSweepView, CapabilityError, FocusStatsView, HttpHooks, HttpServerHandle, IrStatusView,
};
use crate::ir_json::IrUpdate;
use crate::metrics::{DaemonMetrics, HardwareCapabilities, StreamCounters};
use crate::npu_runner::{
    MAX_NPU_MODEL_BYTES, NpuBackendMode, NpuLoadError, NpuRunner, NpuSnapshot, fetch_nvtm_over_http,
};
use crate::onvif_bridge::DaemonOnvifBackend;
use crate::persist::{
    DEFAULT_AUTH_ENV_PATH, DEFAULT_CONF_PATH, MAX_PRIVACY_MASKS, PersistedConfig, PersistedMask,
    factory_reset_wipe, write_auth_env_atomic,
};
use crate::ptz_json::{LightStatusView, PtzCommand, PtzStatusView, ZoomCommand, ZoomStatusView};
use crate::smoke::{default_smoke_candidates, run_smoke_binary};
use crate::sntp::{SntpWake, run_sntp_loop};

/// Main stream geometry & codec parameters (4K H.265 @ 25 fps -> RTSP `/main`).
pub const MAIN_WIDTH: u32 = 3840;
pub const MAIN_HEIGHT: u32 = 2160;
pub const MAIN_FPS: u32 = 25;
pub const MAIN_GOP: u32 = 50;
pub const MAIN_MAX_BITRATE_BPS: u32 = 6_000_000;
pub const MAIN_TARGET_BITRATE_BPS: u32 = 4_000_000;

/// Sub stream geometry & codec parameters (640x360 H.264 @ 7 fps -> RTSP `/sub`).
pub const SUB_WIDTH: u32 = 640;
pub const SUB_HEIGHT: u32 = 360;
pub const SUB_FPS: u32 = 7;
pub const SUB_GOP: u32 = 14;
pub const SUB_MAX_BITRATE_BPS: u32 = 512_000;
pub const SUB_TARGET_BITRATE_BPS: u32 = 384_000;

/// Encoder bitstream ring-buffer duration in milliseconds.
pub const ENC_BUF_MS: u32 = 3000;

/// Default JPEG quality for `/snapshot.jpg` (`TRIG_SNAPSHOT`).
pub const SNAPSHOT_JPEG_QUALITY: u32 = DEFAULT_SNAPSHOT_QUALITY;

/// Default 1 Hz day/night CDS polling interval.
pub const DEFAULT_IR_POLL_INTERVAL: Duration = Duration::from_secs(1);

/// Default 4 Hz ISP 3DNR hardware motion polling interval.
pub const DEFAULT_MOTION_POLL_INTERVAL: Duration = Duration::from_millis(250);

/// Default 1 Hz hardware watchdog keepalive interval when `--watchdog` is enabled.
pub const DEFAULT_WATCHDOG_PET_INTERVAL: Duration = Duration::from_secs(1);

/// Default minimum elapsed timeout window (`10 s`, paired with `>= 20` consecutive
/// timeouts) before a video stream is marked stalled / `/healthz` reports `"degraded"`.
pub const DEFAULT_STREAM_STALL_DURATION: Duration = Duration::from_secs(10);

/// Consecutive pull timeouts required (alongside `stream_stall_duration`) to flag an
/// encoder stream stall.
const STREAM_STALL_TIMEOUT_THRESHOLD: u32 = 20;

/// Exact 16 kHz mono AAC-LC frame duration (1024 samples = `64_000 us` = exact 1024 RTP ticks).
const AUDIO_FRAME_STEP_US: u64 = 64_000;

/// Injectable reboot callback (live default runs `sync()` + `libc::reboot(RB_AUTOBOOT)`).
pub type RebootHook = Arc<dyn Fn() + Send + Sync>;

/// Single-mutex Pan/Tilt + Lens/AF coordinator shared between HTTP REST, ONVIF PTZ,
/// and the day/night background thread.
pub struct AfPtzHandle {
    coord: AfPtzCoordinator<Box<dyn PanTiltDriver + Send>, Box<dyn LensMotor + Send>>,
    has_ptz: bool,
    has_lens: bool,
}

impl AfPtzHandle {
    pub fn new(
        ptz: Option<Box<dyn PanTiltDriver + Send>>,
        lens: Option<Box<dyn LensMotor + Send>>,
    ) -> Self {
        let has_ptz = ptz.is_some();
        let has_lens = lens.is_some();
        Self {
            coord: AfPtzCoordinator::new(ptz, lens),
            has_ptz,
            has_lens,
        }
    }

    pub fn none() -> Self {
        Self::new(None, None)
    }

    #[inline]
    pub fn has_ptz(&self) -> bool {
        self.has_ptz
    }

    #[inline]
    pub fn has_lens(&self) -> bool {
        self.has_lens
    }

    pub fn af_state_str(&self) -> &'static str {
        match self.coord.af_state() {
            AfCoordinatorState::Idle => "idle",
            AfCoordinatorState::Sweeping => "sweeping",
            AfCoordinatorState::Converged { .. } => "converged",
            AfCoordinatorState::Preempted => "preempted",
        }
    }

    pub fn notify_day_night_transition(&self, now: Instant, settle_delay: Duration) {
        self.coord.notify_day_night_transition(now, settle_delay);
    }

    pub fn take_deferred_af_due(&self, now: Instant) -> bool {
        self.coord.take_deferred_af_due(now)
    }

    pub fn ptz_capabilities(&self) -> Result<PtzCapabilities, BoardError> {
        self.coord
            .ptz_capabilities()
            .ok_or_else(|| BoardError::InvalidArgument("PTZ driver not present".to_owned()))
    }

    pub fn ptz_position(&self) -> Result<PtzPosition, BoardError> {
        self.coord
            .ptz_position()?
            .ok_or_else(|| BoardError::InvalidArgument("PTZ driver not present".to_owned()))
    }

    pub fn ptz_is_busy(&self) -> Result<PtzBusy, BoardError> {
        self.coord
            .ptz_is_busy()?
            .ok_or_else(|| BoardError::InvalidArgument("PTZ driver not present".to_owned()))
    }

    pub fn ptz_move_to(&self, pan: u16, tilt: u16, speed: u8) -> Result<(), BoardError> {
        self.coord.ptz_move_to(pan, tilt, speed)
    }

    pub fn ptz_move_continuous(
        &self,
        pan_dir: PanDir,
        tilt_dir: TiltDir,
        speed: u8,
    ) -> Result<(), BoardError> {
        self.coord.ptz_move_continuous(pan_dir, tilt_dir, speed)
    }

    pub fn ptz_home(&self) -> Result<(), BoardError> {
        self.coord.ptz_home()
    }

    pub fn stop_all(&self) -> Result<(), BoardError> {
        self.coord.stop_all()
    }

    pub fn zoom_pos(&self) -> Result<u16, BoardError> {
        self.coord
            .zoom_pos()?
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))
    }

    pub fn focus_pos(&self) -> Result<u16, BoardError> {
        self.coord
            .focus_pos()?
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))
    }

    pub fn is_zoom_busy(&self) -> Result<bool, BoardError> {
        if !self.has_lens {
            return Err(BoardError::InvalidArgument(
                "lens motor not present".to_owned(),
            ));
        }
        Ok(false)
    }

    pub fn is_focus_busy(&self) -> Result<bool, BoardError> {
        if !self.has_lens {
            return Err(BoardError::InvalidArgument(
                "lens motor not present".to_owned(),
            ));
        }
        Ok(matches!(
            self.coord.af_state(),
            AfCoordinatorState::Sweeping
        ))
    }

    pub fn zoom_to(&self, pos: u16) -> Result<(), BoardError> {
        self.coord.zoom_to(pos)
    }

    pub fn zoom_step(&self, delta: i32) -> Result<u16, BoardError> {
        self.coord.zoom_step(delta)
    }

    pub fn focus_to(&self, pos: u16) -> Result<(), BoardError> {
        self.coord.focus_to(pos)
    }

    pub fn focus_step(&self, delta: i32) -> Result<u16, BoardError> {
        self.coord.focus_step(delta)
    }

    pub fn trigger_hardware_af(&self) -> Result<(), BoardError> {
        self.coord.trigger_hardware_af()
    }

    pub fn run_contrast_af<S: FocusScoreSource>(
        &self,
        score_src: &S,
        cfg: &ContrastAfConfig,
    ) -> Result<AfSweepOutcome, BoardError> {
        self.coord.run_contrast_af(score_src, cfg)
    }
}

/// Optional shared warm-white spotlight PWM handle.
pub type SpotlightHandle = Arc<Mutex<Box<dyn SpotlightPwm + Send>>>;

/// Optional board-specific peripheral capabilities attached to the daemon.
///
/// Fixed cameras leave `af_ptz` empty and `spotlight: None` (zero threads, zero overhead;
/// `/api/v1/{ptz,zoom,light,af/sweep}` return `501 Not Implemented`).
#[derive(Clone)]
pub struct BoardCapabilities {
    pub af_ptz: Arc<AfPtzHandle>,
    pub spotlight: Option<SpotlightHandle>,
}

impl Default for BoardCapabilities {
    fn default() -> Self {
        Self::none()
    }
}

impl BoardCapabilities {
    pub fn none() -> Self {
        Self {
            af_ptz: Arc::new(AfPtzHandle::none()),
            spotlight: None,
        }
    }

    /// Construct deterministic mock PTZ, zoom/AF, and spotlight handles (`--dry-run-mock` / `--mock-ptz`).
    pub fn mock_all() -> Self {
        Self {
            af_ptz: Arc::new(AfPtzHandle::new(
                Some(Box::new(MockPanTilt::default())),
                Some(Box::new(MockLensMotor::default())),
            )),
            spotlight: Some(Arc::new(Mutex::new(Box::new(MockSpotlight::default())))),
        }
    }

    pub fn summary(&self) -> HardwareCapabilities {
        HardwareCapabilities {
            ptz: self.af_ptz.has_ptz(),
            zoom: self.af_ptz.has_lens(),
            light: self.spotlight.is_some(),
        }
    }

    /// Best-effort hardware safety teardown on graceful daemon shutdown:
    /// turns spotlight off and stops any active PTZ/lens movement.
    pub fn shutdown(&self) {
        if let Some(ref light) = self.spotlight {
            let mut guard = light.lock().unwrap_or_else(|e| e.into_inner());
            if let Err(err) = guard.off() {
                eprintln!("argus-rl: spotlight shutdown warning: {err}");
            }
        }
        if (self.af_ptz.has_ptz() || self.af_ptz.has_lens())
            && let Err(err) = self.af_ptz.stop_all()
        {
            eprintln!("argus-rl: ptz/lens stop warning: {err}");
        }
    }
}

/// Bound socket endpoints reported once RTSP (if live) and HTTP listeners are active.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoundEndpoints {
    /// Active RTSP listen address (`None` in degraded recovery mode).
    pub rtsp_addr: Option<SocketAddr>,
    /// Active HTTP/1.1 listen address.
    pub http_addr: SocketAddr,
    /// `true` when running in degraded recovery mode without HDAL.
    pub degraded: bool,
}

/// Runtime tuning knobs for `run_daemon` (injectable in tests for fast polls/delays).
#[derive(Clone)]
pub struct DaemonRuntime {
    pub board_paths: BoardPaths,
    pub diag_paths: DiagPaths,
    pub conf_path: PathBuf,
    pub auth_env_path: PathBuf,
    pub smoke_candidates: Vec<PathBuf>,
    pub capabilities: BoardCapabilities,
    pub pull_timeout_ms: i32,
    pub ir_poll_interval: Duration,
    pub motion_poll_interval: Duration,
    pub watchdog_pet_interval: Duration,
    pub stream_stall_duration: Duration,
    pub reset_hold_duration: Duration,
    pub fast_ir_delays: bool,
    pub mock_ircut_pulse: Duration,
    pub contrast_af_cfg: ContrastAfConfig,
    pub reboot_hook: Option<RebootHook>,
    #[cfg(test)]
    pub use_file_ota_test_sink: bool,
}

impl Default for DaemonRuntime {
    fn default() -> Self {
        Self {
            board_paths: BoardPaths::default(),
            diag_paths: DiagPaths::default(),
            conf_path: PathBuf::from(DEFAULT_CONF_PATH),
            auth_env_path: PathBuf::from(DEFAULT_AUTH_ENV_PATH),
            smoke_candidates: default_smoke_candidates(),
            capabilities: BoardCapabilities::none(),
            pull_timeout_ms: DEFAULT_PULL_TIMEOUT_MS,
            ir_poll_interval: DEFAULT_IR_POLL_INTERVAL,
            motion_poll_interval: DEFAULT_MOTION_POLL_INTERVAL,
            watchdog_pet_interval: DEFAULT_WATCHDOG_PET_INTERVAL,
            stream_stall_duration: DEFAULT_STREAM_STALL_DURATION,
            reset_hold_duration: DEFAULT_RESET_HOLD_DURATION,
            fast_ir_delays: false,
            mock_ircut_pulse: Duration::from_millis(1),
            contrast_af_cfg: ContrastAfConfig::default(),
            reboot_hook: None,
            #[cfg(test)]
            use_file_ota_test_sink: false,
        }
    }
}

/// Execute `sync()` + `libc::reboot(RB_AUTOBOOT)` (or the test-injected `reboot_hook`).
///
/// Under `--dry-run-mock` without a custom `reboot_hook`, this ALWAYS acts as a safe
/// no-op and never invokes `libc::reboot` on the host.
fn perform_reboot(dry_run_mock: bool, runtime: &DaemonRuntime) {
    if let Some(ref hook) = runtime.reboot_hook {
        hook();
        return;
    }
    if dry_run_mock {
        eprintln!("argus-rl: --dry-run-mock: skipping host libc::reboot");
        return;
    }
    eprintln!("argus-rl: syncing filesystems and rebooting...");
    // SAFETY: POSIX `sync()` and Linux `reboot(RB_AUTOBOOT)` are standard syscalls.
    unsafe {
        libc::sync();
    }
    let rc = unsafe { libc::reboot(libc::RB_AUTOBOOT) };
    if rc != 0 {
        let err = std::io::Error::last_os_error();
        eprintln!("argus-rl: libc::reboot(RB_AUTOBOOT) failed (rc={rc}): {err}");
    }
}

/// Convert CLI/HTTP `IrModeArg` to `nvt_board::IrMode`.
pub fn to_board_ir_mode(mode: IrModeArg) -> IrMode {
    match mode {
        IrModeArg::Auto => IrMode::Auto,
        IrModeArg::Day => IrMode::Day,
        IrModeArg::Night => IrMode::Night,
    }
}

/// Convert `nvt_board::IrMode` back to CLI/HTTP `IrModeArg`.
pub fn from_board_ir_mode(mode: IrMode) -> IrModeArg {
    match mode {
        IrMode::Auto => IrModeArg::Auto,
        IrMode::Day => IrModeArg::Day,
        IrMode::Night => IrModeArg::Night,
    }
}

fn status_to_view(st: DayNightStatus) -> IrStatusView {
    IrStatusView {
        mode: from_board_ir_mode(st.mode),
        is_night: st.state == IrState::Night,
        led_percent: st.led_percent,
        pwm_duty_ns: st.led_duty_ns,
    }
}

fn sync_ir_metrics(metrics: &DaemonMetrics, st: DayNightStatus) {
    metrics.set_ir_snapshot(
        from_board_ir_mode(st.mode),
        st.state == IrState::Night,
        st.led_percent,
        st.led_duty_ns,
    );
}

/// Shared mutex + wakeup condvar wrapping `DayNightController` across HTTP and board background threads.
struct IrBridge<I: IspControl + Send> {
    ctrl: Mutex<DayNightController<I, IrCutController, IrLedPwm, Option<SarAdc>>>,
    wake_lock: Mutex<()>,
    wake_cvar: Condvar,
    metrics: Arc<DaemonMetrics>,
    af_ptz: Arc<AfPtzHandle>,
}

impl<I: IspControl + Send> IrBridge<I> {
    fn new(
        ctrl: DayNightController<I, IrCutController, IrLedPwm, Option<SarAdc>>,
        metrics: Arc<DaemonMetrics>,
        af_ptz: Arc<AfPtzHandle>,
    ) -> Self {
        let initial = ctrl.status();
        sync_ir_metrics(&metrics, initial);
        Self {
            ctrl: Mutex::new(ctrl),
            wake_lock: Mutex::new(()),
            wake_cvar: Condvar::new(),
            metrics,
            af_ptz,
        }
    }

    fn status(&self) -> IrStatusView {
        let guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
        let st = guard.status();
        sync_ir_metrics(&self.metrics, st);
        status_to_view(st)
    }

    fn apply_update(&self, update: IrUpdate) -> Result<IrStatusView, String> {
        let (st, transitioned) = {
            let mut guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
            let prev_state = guard.status().state;
            // Apply LED brightness before switching to Night so PWM starts directly at requested level.
            if let Some(pct) = update.led_percent {
                guard.set_led_percent(pct).map_err(|e| e.to_string())?;
            }
            if let Some(mode) = update.mode {
                guard
                    .set_mode(to_board_ir_mode(mode))
                    .map_err(|e| e.to_string())?;
            }
            let st = guard.status();
            sync_ir_metrics(&self.metrics, st);
            (st, st.state != prev_state)
        };
        if transitioned && self.af_ptz.has_lens() {
            self.af_ptz
                .notify_day_night_transition(Instant::now(), DEFAULT_IR_AF_SETTLE_DELAY);
        }
        self.notify();
        Ok(status_to_view(st))
    }

    fn poll_ir_once(&self) {
        let transitioned = {
            let mut guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
            if guard.mode() == IrMode::Auto {
                let prev_state = guard.status().state;
                if let Err(err) = guard.poll() {
                    eprintln!("argus-rl: day/night poll warning: {err}");
                }
                let st = guard.status();
                sync_ir_metrics(&self.metrics, st);
                st.state != prev_state
            } else {
                false
            }
        };
        if transitioned && self.af_ptz.has_lens() {
            self.af_ptz
                .notify_day_night_transition(Instant::now(), DEFAULT_IR_AF_SETTLE_DELAY);
        }
    }

    fn poll_motion_with(&self, motion: &MotionBridge) {
        let guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
        motion.poll_with(guard.isp(), &self.metrics);
    }

    fn measure_focus_stats(&self) -> Result<VaFocusMetrics, BoardError> {
        let guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
        NvtIspVaStats::new(guard.isp(), 0).measure_focus_score()
    }

    fn get_image_settings(&self) -> Result<ImageSettings, String> {
        let guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
        guard.isp().get_image_settings(0).map_err(|e| e.to_string())
    }

    fn apply_image_settings(&self, settings: &ImageSettings) -> Result<ImageSettings, String> {
        let guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
        guard
            .isp()
            .apply_image_settings(0, settings)
            .map_err(|e| e.to_string())?;
        Ok(*settings)
    }

    fn shutdown(&self) {
        let mut guard = self.ctrl.lock().unwrap_or_else(|e| e.into_inner());
        if let Err(err) = guard.shutdown() {
            eprintln!("argus-rl: day/night shutdown warning: {err}");
        }
        let st = guard.status();
        sync_ir_metrics(&self.metrics, st);
    }

    fn wait_interval(&self, interval: Duration, stop: &AtomicBool) {
        let guard = self.wake_lock.lock().unwrap_or_else(|e| e.into_inner());
        if stop.load(Ordering::Acquire) {
            return;
        }
        let _ = self.wake_cvar.wait_timeout(guard, interval);
    }

    fn notify(&self) {
        let _g = self.wake_lock.lock().unwrap_or_else(|e| e.into_inner());
        self.wake_cvar.notify_all();
    }
}

struct IrBridgeFocusScore<'a, I: IspControl + Send>(&'a IrBridge<I>);

impl<I: IspControl + Send> FocusScoreSource for IrBridgeFocusScore<'_, I> {
    fn measure_score(&self) -> nvt_board::Result<u64> {
        Ok(self.0.measure_focus_stats()?.weighted_score)
    }
}

fn map_board_cap_err(err: BoardError) -> CapabilityError {
    match err {
        BoardError::InvalidArgument(msg) => CapabilityError::InvalidInput(msg),
        other => CapabilityError::Hardware(other.to_string()),
    }
}

fn read_ptz_view(af_ptz: &AfPtzHandle) -> Result<PtzStatusView, CapabilityError> {
    let caps = af_ptz.ptz_capabilities().map_err(map_board_cap_err)?;
    let pos = af_ptz.ptz_position().map_err(map_board_cap_err)?;
    let busy = af_ptz.ptz_is_busy().map_err(map_board_cap_err)?;
    Ok(PtzStatusView {
        pan: pos.pan,
        tilt: pos.tilt,
        busy: busy.pan || busy.tilt,
        pan_max: caps.pan_max,
        tilt_min: caps.tilt_min,
        tilt_max: caps.tilt_max,
    })
}

fn read_zoom_view(af_ptz: &AfPtzHandle) -> Result<ZoomStatusView, CapabilityError> {
    let zoom = af_ptz.zoom_pos().map_err(map_board_cap_err)?;
    let focus = af_ptz.focus_pos().map_err(map_board_cap_err)?;
    let zoom_busy = af_ptz.is_zoom_busy().map_err(map_board_cap_err)?;
    let focus_busy = af_ptz.is_focus_busy().map_err(map_board_cap_err)?;
    Ok(ZoomStatusView {
        zoom,
        focus,
        zoom_busy,
        focus_busy,
    })
}

fn read_light_view(drv: &dyn SpotlightPwm) -> LightStatusView {
    let st = drv.status();
    LightStatusView {
        enabled: st.enabled,
        percent: st.percent,
        duty_ns: st.duty_ns,
    }
}

/// Shared live motion-detector handle updated by `POST /api/v1/motion/config` and polled at 4 Hz.
struct MotionBridge {
    config: Mutex<MotionConfig>,
    detector: Mutex<MotionDetector>,
}

impl MotionBridge {
    fn new(config: MotionConfig) -> Self {
        let detector =
            MotionDetector::new(config.clone()).unwrap_or_else(|_| MotionDetector::with_defaults());
        Self {
            config: Mutex::new(config),
            detector: Mutex::new(detector),
        }
    }

    fn view(&self) -> MotionConfigView {
        let cfg = self.config.lock().unwrap_or_else(|e| e.into_inner());
        MotionConfigView {
            block_threshold: cfg.block_threshold,
            min_active_blocks: cfg.min_active_blocks,
            cooldown_ms: cfg.cooldown.as_millis().min(u128::from(u64::MAX)) as u64,
        }
    }

    fn apply_update(&self, update: MotionConfigUpdate) -> Result<MotionConfigView, String> {
        let mut cfg = self.config.lock().unwrap_or_else(|e| e.into_inner());
        let mut next = cfg.clone();
        if let Some(bt) = update.block_threshold {
            next.block_threshold = bt;
        }
        if let Some(min_b) = update.min_active_blocks {
            next.min_active_blocks = min_b;
        }
        if let Some(cd) = update.cooldown_ms {
            next.cooldown = Duration::from_millis(cd);
        }
        let next_detector = MotionDetector::new(next.clone()).map_err(|e| e.to_string())?;
        *self.detector.lock().unwrap_or_else(|e| e.into_inner()) = next_detector;
        *cfg = next;
        Ok(MotionConfigView {
            block_threshold: cfg.block_threshold,
            min_active_blocks: cfg.min_active_blocks,
            cooldown_ms: cfg.cooldown.as_millis().min(u128::from(u64::MAX)) as u64,
        })
    }

    fn poll_with<I: IspControl>(&self, isp: &I, metrics: &DaemonMetrics) {
        let mut det = self.detector.lock().unwrap_or_else(|e| e.into_inner());
        match det.poll(isp) {
            Ok(st) => {
                metrics.update_motion(st.active, st.score, st.active_blocks, st.total_blocks);
            }
            Err(err) => {
                eprintln!("argus-rl: motion poll warning: {err}");
            }
        }
    }
}

fn build_live_rc(rc_mode: RcModeArg, bitrate_bps: u32, fps: u32) -> LiveRateControl {
    match rc_mode {
        RcModeArg::Cbr => LiveRateControl::cbr(bitrate_bps, fps),
        RcModeArg::Vbr => LiveRateControl::vbr(bitrate_bps, fps, 80),
        RcModeArg::FixQp => LiveRateControl::fix_qp(fps, 26, 28),
    }
}

fn mask_attr_to_view(region: u32, attr: nvt_hdal::sys::HdOsgMaskAttr) -> MaskRegionView {
    let tl = attr.position[0];
    let br = attr.position[2];
    let width = (br.x - tl.x).max(0) as u32;
    let height = (br.y - tl.y).max(0) as u32;
    MaskRegionView {
        region,
        x: tl.x,
        y: tl.y,
        width,
        height,
        color_rgb: attr.color & 0x00ff_ffff,
        alpha: attr.alpha.min(255),
    }
}

fn apply_persisted_image(base: &mut ImageSettings, cfg: &PersistedConfig) -> bool {
    let mut changed = false;
    if let Some(v) = cfg.image_brightness {
        base.brightness = v;
        changed = true;
    }
    if let Some(v) = cfg.image_contrast {
        base.contrast = v;
        changed = true;
    }
    if let Some(v) = cfg.image_saturation {
        base.saturation = v;
        changed = true;
    }
    if let Some(v) = cfg.image_sharpness {
        base.sharpness = v;
        changed = true;
    }
    if let Some(v) = cfg.image_nr_level {
        base.nr_2d = v;
        changed = true;
    }
    if let Some(v) = cfg.image_3dnr_level {
        base.nr_3d = v;
        changed = true;
    }
    if let Some(v) = cfg.image_mirror {
        base.mirror = v;
        changed = true;
    }
    if let Some(v) = cfg.image_flip {
        base.flip = v;
        changed = true;
    }
    if let Some(hz) = cfg.image_flicker_hz {
        base.anti_flicker = match hz {
            50 => AntiFlicker::Hz50,
            60 => AntiFlicker::Hz60,
            _ => AntiFlicker::Off,
        };
        changed = true;
    }
    if let Some(v) = cfg.image_ev {
        base.ev = v;
        changed = true;
    }
    if let Some(v) = cfg.image_wdr_enable {
        base.wdr_enable = v;
        changed = true;
    }
    if let Some(v) = cfg.image_wdr_level {
        base.wdr_strength = Some(v);
        changed = true;
    }
    changed
}

fn store_image_to_persisted(dst: &mut PersistedConfig, st: &ImageSettings) {
    dst.image_brightness = Some(st.brightness);
    dst.image_contrast = Some(st.contrast);
    dst.image_saturation = Some(st.saturation);
    dst.image_sharpness = Some(st.sharpness);
    dst.image_nr_level = Some(st.nr_2d);
    dst.image_3dnr_level = Some(st.nr_3d);
    dst.image_mirror = Some(st.mirror);
    dst.image_flip = Some(st.flip);
    dst.image_flicker_hz = Some(match st.anti_flicker {
        AntiFlicker::Hz50 => 50,
        AntiFlicker::Hz60 => 60,
        AntiFlicker::Off => 0,
    });
    dst.image_ev = Some(st.ev);
    dst.image_wdr_enable = Some(st.wdr_enable);
    dst.image_wdr_level = st.wdr_strength;
}

struct DaemonHttpHooks<B: HdalBackend + 'static, I: IspControl + Send + 'static> {
    snapshot_ctrl: VideoEncControl<B>,
    snapshot_cfg: SnapshotConfig,
    main_enc_ctrl: VideoEncControl<B>,
    sub_enc_ctrl: VideoEncControl<B>,
    sub_proc_ctrl: VideoProcControl<B>,
    video_state: Arc<Mutex<VideoConfigView>>,
    masks: PrivacyMaskController<B>,
    npu: Arc<NpuRunner<B>>,
    onvif: Option<Arc<OnvifService<DaemonOnvifBackend>>>,
    onvif_creds: Arc<RwLock<Option<OnvifCredentials>>>,
    onvif_pending_reboot: Arc<AtomicBool>,
    contrast_af_cfg: ContrastAfConfig,
    rtsp_metrics: Arc<RtspMetrics>,
    ir: Arc<IrBridge<I>>,
    motion: Arc<MotionBridge>,
    persisted: Arc<Mutex<PersistedConfig>>,
    conf_path: PathBuf,
    auth_env_path: PathBuf,
    current_auth_user: Mutex<String>,
    capabilities: BoardCapabilities,
    diag_paths: DiagPaths,
    smoke_candidates: Vec<PathBuf>,
    ota_mtd9_path: Option<PathBuf>,
    #[cfg(test)]
    use_file_ota_test_sink: bool,
    shutdown: Arc<AtomicBool>,
    reboot_requested: Arc<AtomicBool>,
}

impl<B: HdalBackend + 'static, I: IspControl + Send + 'static> HttpHooks for DaemonHttpHooks<B, I> {
    fn capture_snapshot(&self, quality: u32) -> Result<Vec<u8>, String> {
        let cfg = self
            .snapshot_cfg
            .with_quality(quality)
            .map_err(|e| e.to_string())?;
        self.snapshot_ctrl
            .capture_snapshot(cfg)
            .map_err(|e| e.to_string())
    }

    fn rtsp_stats(&self) -> (u64, u64) {
        (
            self.rtsp_metrics.active_clients() as u64,
            self.rtsp_metrics.dropped_frames(),
        )
    }

    fn rtcp_sr_sent(&self) -> u64 {
        self.rtsp_metrics.rtcp_sr_sent()
    }

    fn get_ir(&self) -> Result<IrStatusView, String> {
        Ok(self.ir.status())
    }

    fn set_ir(&self, update: IrUpdate) -> Result<IrStatusView, String> {
        let view = self.ir.apply_update(update)?;
        let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
        cfg.ir_mode = Some(view.mode);
        cfg.ir_led_percent = Some(view.led_percent);
        if let Err(err) = cfg.save_atomic(&self.conf_path) {
            eprintln!(
                "argus-rl: warning: failed persisting IR config to {}: {err}",
                self.conf_path.display()
            );
        }
        Ok(view)
    }

    fn get_image(&self) -> Result<ImageSettings, String> {
        self.ir.get_image_settings()
    }

    fn set_image(&self, update: ImageUpdate) -> Result<ImageSettings, String> {
        let mut cur = self.ir.get_image_settings()?;
        if let Some(v) = update.brightness {
            cur.brightness = v;
        }
        if let Some(v) = update.contrast {
            cur.contrast = v;
        }
        if let Some(v) = update.saturation {
            cur.saturation = v;
        }
        if let Some(v) = update.sharpness {
            cur.sharpness = v;
        }
        if let Some(v) = update.nr_2d {
            cur.nr_2d = v;
        }
        if let Some(v) = update.nr_3d {
            cur.nr_3d = v;
        }
        if let Some(v) = update.mirror {
            cur.mirror = v;
        }
        if let Some(v) = update.flip {
            cur.flip = v;
        }
        if let Some(v) = update.anti_flicker {
            cur.anti_flicker = v;
        }
        if let Some(v) = update.ev {
            cur.ev = v;
        }
        if let Some(v) = update.wdr_enable {
            cur.wdr_enable = v;
        }
        if let Some(v) = update.wdr_strength {
            cur.wdr_strength = v;
        }
        let applied = self.ir.apply_image_settings(&cur)?;
        let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
        store_image_to_persisted(&mut cfg, &applied);
        cfg.save_atomic(&self.conf_path)
            .map_err(|e| format!("failed persisting image settings: {e}"))?;
        Ok(applied)
    }

    fn get_video(&self) -> Result<VideoConfigView, String> {
        Ok(*self.video_state.lock().unwrap_or_else(|e| e.into_inner()))
    }

    fn set_video(&self, update: VideoUpdate) -> Result<VideoConfigView, String> {
        let mut st = self.video_state.lock().unwrap_or_else(|e| e.into_inner());
        let (target_view, enc_ctrl, is_sub) = match update.stream {
            VideoStreamTarget::Main => (&mut st.main, &self.main_enc_ctrl, false),
            VideoStreamTarget::Sub => (&mut st.sub, &self.sub_enc_ctrl, true),
        };
        let next_bitrate = update.bitrate_bps.unwrap_or(target_view.bitrate_bps);
        let next_gop = update.gop.unwrap_or(target_view.gop);
        let next_fps = update.fps.unwrap_or(target_view.fps);
        let next_rc_mode = update.rc_mode.unwrap_or(target_view.rc_mode);

        let rc = build_live_rc(next_rc_mode, next_bitrate, next_fps);
        let frc = if update.fps.is_some() {
            if is_sub {
                self.sub_proc_ctrl
                    .update_out_frc(next_fps, MAIN_FPS)
                    .map_err(|e| e.to_string())?;
                None
            } else if next_fps == MAIN_FPS {
                Some((1, 1))
            } else {
                Some((next_fps, MAIN_FPS))
            }
        } else {
            None
        };

        enc_ctrl
            .reconfigure_stream(Some(rc), Some(next_gop), frc)
            .map_err(|e| e.to_string())?;

        target_view.bitrate_bps = next_bitrate;
        target_view.gop = next_gop;
        target_view.fps = next_fps;
        target_view.rc_mode = next_rc_mode;
        let snapshot = *st;
        drop(st);

        let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
        cfg.main_bitrate_bps = Some(snapshot.main.bitrate_bps);
        cfg.main_gop = Some(snapshot.main.gop);
        cfg.main_fps = Some(snapshot.main.fps);
        cfg.main_rc_mode = Some(snapshot.main.rc_mode.as_str().to_owned());
        cfg.sub_bitrate_bps = Some(snapshot.sub.bitrate_bps);
        cfg.sub_gop = Some(snapshot.sub.gop);
        cfg.sub_fps = Some(snapshot.sub.fps);
        cfg.sub_rc_mode = Some(snapshot.sub.rc_mode.as_str().to_owned());
        cfg.save_atomic(&self.conf_path)
            .map_err(|e| format!("failed persisting video config: {e}"))?;
        Ok(snapshot)
    }

    fn get_masks(&self) -> Result<Vec<MaskRegionView>, String> {
        Ok(self
            .masks
            .active_regions()
            .into_iter()
            .map(|(rgn, attr)| mask_attr_to_view(rgn, attr))
            .collect())
    }

    fn set_mask(&self, req: MaskSetRequest) -> Result<Vec<MaskRegionView>, String> {
        let rect = PrivacyMaskRect {
            x: req.x,
            y: req.y,
            width: req.width,
            height: req.height,
            color_rgb: req.color_rgb,
            alpha: req.alpha,
        };
        self.masks
            .set_rect(req.region, rect)
            .map_err(|e| e.to_string())?;

        let x0 = req.x.max(0) as u32;
        let y0 = req.y.max(0) as u32;
        let x1 = x0.saturating_add(req.width);
        let y1 = y0.saturating_add(req.height);
        let color_argb = ((req.alpha & 0xff) << 24) | (req.color_rgb & 0x00ff_ffff);
        let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
        if (req.region as usize) < MAX_PRIVACY_MASKS {
            cfg.masks[req.region as usize] = Some(PersistedMask {
                enabled: true,
                color_argb,
                points: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
            });
        }
        cfg.save_atomic(&self.conf_path)
            .map_err(|e| format!("failed persisting mask config: {e}"))?;
        self.get_masks()
    }

    fn clear_mask(&self, region: Option<u32>) -> Result<Vec<MaskRegionView>, String> {
        match region {
            Some(rgn) => {
                self.masks.clear(rgn).map_err(|e| e.to_string())?;
                let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
                if (rgn as usize) < MAX_PRIVACY_MASKS {
                    cfg.masks[rgn as usize] = None;
                }
                cfg.save_atomic(&self.conf_path)
                    .map_err(|e| format!("failed persisting mask clear: {e}"))?;
            }
            None => {
                self.masks.clear_all().map_err(|e| e.to_string())?;
                let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
                cfg.masks = [None; MAX_PRIVACY_MASKS];
                cfg.save_atomic(&self.conf_path)
                    .map_err(|e| format!("failed persisting mask clear_all: {e}"))?;
            }
        }
        self.get_masks()
    }

    fn get_motion_config(&self) -> Result<MotionConfigView, String> {
        Ok(self.motion.view())
    }

    fn set_motion_config(&self, update: MotionConfigUpdate) -> Result<MotionConfigView, String> {
        let view = self.motion.apply_update(update)?;
        let mut cfg = self.persisted.lock().unwrap_or_else(|e| e.into_inner());
        cfg.motion_block_threshold = Some(view.block_threshold);
        cfg.motion_min_active_blocks = Some(view.min_active_blocks);
        cfg.motion_cooldown_ms = Some(view.cooldown_ms);
        cfg.save_atomic(&self.conf_path)
            .map_err(|e| format!("failed persisting motion config: {e}"))?;
        Ok(view)
    }

    fn load_npu_model(&self, name: String, bytes: &[u8]) -> Result<NpuSnapshot, NpuLoadError> {
        self.npu.load_model_bytes(name, bytes)
    }

    fn unload_npu_model(&self) -> Result<(), String> {
        self.npu.unload();
        Ok(())
    }

    fn get_npu_detections(&self) -> NpuSnapshot {
        self.npu.snapshot()
    }

    fn get_focus_stats(&self) -> Result<FocusStatsView, String> {
        let stats = self.ir.measure_focus_stats().map_err(|e| e.to_string())?;
        Ok(FocusStatsView {
            weighted_score: stats.weighted_score,
            total_score: stats.total_score,
            peak_cell: stats.peak_cell,
            af_state: self.capabilities.af_ptz.af_state_str(),
        })
    }

    fn trigger_af_sweep(&self) -> Result<AfSweepView, CapabilityError> {
        if !self.capabilities.af_ptz.has_lens() {
            return Err(CapabilityError::NotSupported);
        }
        let score_src = IrBridgeFocusScore(&self.ir);
        let outcome = self
            .capabilities
            .af_ptz
            .run_contrast_af(&score_src, &self.contrast_af_cfg)
            .map_err(map_board_cap_err)?;
        Ok(match outcome {
            AfSweepOutcome::Converged {
                focus_pos,
                best_score,
                steps_taken,
            } => AfSweepView {
                outcome: "converged",
                best_pos: focus_pos,
                best_score,
                steps: steps_taken,
            },
            AfSweepOutcome::Preempted {
                last_best_pos,
                steps_taken,
            } => AfSweepView {
                outcome: "preempted",
                best_pos: last_best_pos,
                best_score: 0,
                steps: steps_taken,
            },
        })
    }

    fn handle_onvif(&self, req: &OnvifRequest<'_>) -> Option<(OnvifResponse, bool)> {
        let svc = self.onvif.as_ref()?;
        let resp = svc.handle_http(req);
        let reboot = self.onvif_pending_reboot.swap(false, Ordering::AcqRel);
        Some((resp, reboot))
    }

    fn rotate_auth(&self, update: AuthUpdate) -> Result<(String, BasicAuth), String> {
        let mut user_guard = self
            .current_auth_user
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let user = update.user.unwrap_or_else(|| user_guard.clone());
        write_auth_env_atomic(&self.auth_env_path, &user, &update.pass)
            .map_err(|e| format!("failed persisting {}: {e}", self.auth_env_path.display()))?;
        *user_guard = user.clone();
        *self.onvif_creds.write().unwrap_or_else(|e| e.into_inner()) = Some(OnvifCredentials {
            username: user.clone(),
            password: update.pass.clone(),
        });
        let new_auth = BasicAuth::new(&user, &update.pass);
        Ok((user, new_auth))
    }

    fn has_ptz(&self) -> bool {
        self.capabilities.af_ptz.has_ptz()
    }

    fn get_ptz(&self) -> Result<PtzStatusView, CapabilityError> {
        if !self.capabilities.af_ptz.has_ptz() {
            return Err(CapabilityError::NotSupported);
        }
        read_ptz_view(&self.capabilities.af_ptz)
    }

    fn apply_ptz(&self, cmd: PtzCommand) -> Result<PtzStatusView, CapabilityError> {
        if !self.capabilities.af_ptz.has_ptz() {
            return Err(CapabilityError::NotSupported);
        }
        match cmd {
            PtzCommand::Stop => self
                .capabilities
                .af_ptz
                .stop_all()
                .map_err(map_board_cap_err)?,
            PtzCommand::Home => self
                .capabilities
                .af_ptz
                .ptz_home()
                .map_err(map_board_cap_err)?,
            PtzCommand::Goto { pan, tilt, speed } => self
                .capabilities
                .af_ptz
                .ptz_move_to(pan, tilt, speed)
                .map_err(map_board_cap_err)?,
            PtzCommand::Move {
                pan_dir,
                tilt_dir,
                speed,
            } => self
                .capabilities
                .af_ptz
                .ptz_move_continuous(pan_dir, tilt_dir, speed)
                .map_err(map_board_cap_err)?,
        }
        read_ptz_view(&self.capabilities.af_ptz)
    }

    fn has_zoom(&self) -> bool {
        self.capabilities.af_ptz.has_lens()
    }

    fn get_zoom(&self) -> Result<ZoomStatusView, CapabilityError> {
        if !self.capabilities.af_ptz.has_lens() {
            return Err(CapabilityError::NotSupported);
        }
        read_zoom_view(&self.capabilities.af_ptz)
    }

    fn apply_zoom(&self, cmd: ZoomCommand) -> Result<ZoomStatusView, CapabilityError> {
        if !self.capabilities.af_ptz.has_lens() {
            return Err(CapabilityError::NotSupported);
        }
        match cmd {
            ZoomCommand::ZoomTo { pos } => self
                .capabilities
                .af_ptz
                .zoom_to(pos)
                .map_err(map_board_cap_err)?,
            ZoomCommand::ZoomStep { delta } => {
                let _ = self
                    .capabilities
                    .af_ptz
                    .zoom_step(delta)
                    .map_err(map_board_cap_err)?;
            }
            ZoomCommand::FocusTo { pos } => self
                .capabilities
                .af_ptz
                .focus_to(pos)
                .map_err(map_board_cap_err)?,
            ZoomCommand::FocusStep { delta } => {
                let _ = self
                    .capabilities
                    .af_ptz
                    .focus_step(delta)
                    .map_err(map_board_cap_err)?;
            }
            ZoomCommand::Autofocus => self
                .capabilities
                .af_ptz
                .trigger_hardware_af()
                .map_err(map_board_cap_err)?,
            ZoomCommand::Stop => self
                .capabilities
                .af_ptz
                .stop_all()
                .map_err(map_board_cap_err)?,
        }
        read_zoom_view(&self.capabilities.af_ptz)
    }

    fn has_light(&self) -> bool {
        self.capabilities.spotlight.is_some()
    }

    fn get_light(&self) -> Result<LightStatusView, CapabilityError> {
        let Some(ref light) = self.capabilities.spotlight else {
            return Err(CapabilityError::NotSupported);
        };
        let guard = light.lock().unwrap_or_else(|e| e.into_inner());
        Ok(read_light_view(&**guard))
    }

    fn set_light(&self, percent: u8) -> Result<LightStatusView, CapabilityError> {
        let Some(ref light) = self.capabilities.spotlight else {
            return Err(CapabilityError::NotSupported);
        };
        let mut guard = light.lock().unwrap_or_else(|e| e.into_inner());
        if percent == 0 {
            guard.off().map_err(map_board_cap_err)?;
        } else {
            guard.set_percent(percent).map_err(map_board_cap_err)?;
        }
        Ok(read_light_view(&**guard))
    }

    fn collect_diag(&self) -> String {
        collect_diagnostics(&self.diag_paths)
    }

    fn run_smoke(&self) -> Result<String, String> {
        run_smoke_binary(&self.smoke_candidates)
    }

    fn ota_mtd9_path(&self) -> Option<&Path> {
        self.ota_mtd9_path.as_deref()
    }

    #[cfg(test)]
    fn stage_ota(
        &self,
        content_length: u64,
        reader: &mut dyn std::io::Read,
    ) -> Result<crate::ota::OtaOutcome, crate::ota::OtaError> {
        let Some(path) = self.ota_mtd9_path.as_deref() else {
            return Err(crate::ota::OtaError::Internal(
                "OTA staging disabled".to_owned(),
            ));
        };
        if self.use_file_ota_test_sink {
            crate::ota::stage_ota_pak_to_file_for_test(path, content_length, &mut *reader)
        } else {
            crate::ota::stage_ota_pak(path, content_length, &mut *reader)
        }
    }

    fn request_reboot(&self) {
        self.reboot_requested.store(true, Ordering::Release);
        self.shutdown.store(true, Ordering::SeqCst);
        self.ir.notify();
    }
}

struct DegradedHttpHooks {
    diag_paths: DiagPaths,
    smoke_candidates: Vec<PathBuf>,
    ota_mtd9_path: Option<PathBuf>,
    auth_env_path: PathBuf,
    current_auth_user: Mutex<String>,
    #[cfg(test)]
    use_file_ota_test_sink: bool,
    shutdown: Arc<AtomicBool>,
    reboot_requested: Arc<AtomicBool>,
}

impl HttpHooks for DegradedHttpHooks {
    fn is_degraded(&self) -> bool {
        true
    }

    fn capture_snapshot(&self, _quality: u32) -> Result<Vec<u8>, String> {
        Err("HDAL unavailable in degraded recovery mode".to_owned())
    }

    fn rtsp_stats(&self) -> (u64, u64) {
        (0, 0)
    }

    fn get_ir(&self) -> Result<IrStatusView, String> {
        Err("IR controller unavailable in degraded recovery mode".to_owned())
    }

    fn set_ir(&self, _update: IrUpdate) -> Result<IrStatusView, String> {
        Err("IR controller unavailable in degraded recovery mode".to_owned())
    }

    fn rotate_auth(&self, update: AuthUpdate) -> Result<(String, BasicAuth), String> {
        let mut user_guard = self
            .current_auth_user
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let user = update.user.unwrap_or_else(|| user_guard.clone());
        write_auth_env_atomic(&self.auth_env_path, &user, &update.pass)
            .map_err(|e| format!("failed persisting {}: {e}", self.auth_env_path.display()))?;
        *user_guard = user.clone();
        let new_auth = BasicAuth::new(&user, &update.pass);
        Ok((user, new_auth))
    }

    fn collect_diag(&self) -> String {
        collect_diagnostics(&self.diag_paths)
    }

    fn run_smoke(&self) -> Result<String, String> {
        run_smoke_binary(&self.smoke_candidates)
    }

    fn ota_mtd9_path(&self) -> Option<&Path> {
        self.ota_mtd9_path.as_deref()
    }

    #[cfg(test)]
    fn stage_ota(
        &self,
        content_length: u64,
        reader: &mut dyn std::io::Read,
    ) -> Result<crate::ota::OtaOutcome, crate::ota::OtaError> {
        let Some(path) = self.ota_mtd9_path.as_deref() else {
            return Err(crate::ota::OtaError::Internal(
                "OTA staging disabled".to_owned(),
            ));
        };
        if self.use_file_ota_test_sink {
            crate::ota::stage_ota_pak_to_file_for_test(path, content_length, &mut *reader)
        } else {
            crate::ota::stage_ota_pak(path, content_length, &mut *reader)
        }
    }

    fn request_reboot(&self) {
        self.reboot_requested.store(true, Ordering::Release);
        self.shutdown.store(true, Ordering::SeqCst);
    }
}

/// Run HTTP-only degraded recovery mode so the camera stays reachable for `/healthz`,
/// `/api/v1/diag`, `/api/v1/smoke`, `/api/v1/ota/pak`, and `/api/v1/reboot` even if
/// HDAL or sensor initialization failed at startup.
pub fn run_degraded_recovery<R>(
    hdal_error: String,
    args: &CliArgs,
    runtime: &DaemonRuntime,
    shutdown: Arc<AtomicBool>,
    external_stop: Option<fn() -> bool>,
    on_ready: R,
) -> Result<(), String>
where
    R: FnOnce(BoundEndpoints),
{
    eprintln!("argus-rl: entering degraded recovery mode (HDAL init error: {hdal_error})");
    let sensor_name = detect_sensor(&runtime.board_paths)
        .map(|s| s.driver_name)
        .unwrap_or_else(|_| "unknown".to_owned());
    let metrics = Arc::new(DaemonMetrics::new_degraded(
        sensor_name,
        hdal_error,
        args.ir_mode,
        args.ir_led_percent,
    ));
    let auth = args
        .auth_pass
        .as_deref()
        .map(|pass| BasicAuth::new(&args.auth_user, pass));
    let reboot_requested = Arc::new(AtomicBool::new(false));

    let hooks = Arc::new(DegradedHttpHooks {
        diag_paths: runtime.diag_paths.clone(),
        smoke_candidates: runtime.smoke_candidates.clone(),
        ota_mtd9_path: args.ota_mtd9_device.clone(),
        auth_env_path: runtime.auth_env_path.clone(),
        current_auth_user: Mutex::new(args.auth_user.clone()),
        #[cfg(test)]
        use_file_ota_test_sink: runtime.use_file_ota_test_sink,
        shutdown: Arc::clone(&shutdown),
        reboot_requested: Arc::clone(&reboot_requested),
    });

    let http_handle = HttpServerHandle::start(
        args.http_bind,
        metrics,
        auth,
        args.allow_unauthenticated_admin,
        hooks,
        Arc::clone(&shutdown),
    )
    .map_err(|e| format!("HTTP bind {} in degraded mode: {e}", args.http_bind))?;
    let http_addr = http_handle.local_addr();

    on_ready(BoundEndpoints {
        rtsp_addr: None,
        http_addr,
        degraded: true,
    });

    while !shutdown.load(Ordering::Relaxed) {
        if external_stop.is_some_and(|f| f()) {
            shutdown.store(true, Ordering::SeqCst);
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }

    http_handle.stop_and_join();

    if reboot_requested.load(Ordering::Acquire) {
        perform_reboot(args.dry_run_mock, runtime);
    }
    Ok(())
}

/// Run the live hardware daemon (`LibHdalBackend` + `LiveDayNightController`), falling
/// back to degraded HTTP recovery mode if `--recovery-on-hdal-error` is enabled and init fails.
pub fn run_live_daemon<B, R>(
    backend: Arc<B>,
    args: &CliArgs,
    runtime: &DaemonRuntime,
    shutdown: Arc<AtomicBool>,
    external_stop: Option<fn() -> bool>,
    on_ready: R,
) -> Result<(), String>
where
    B: HdalBackend + 'static,
    R: FnOnce(BoundEndpoints),
{
    run_daemon_with_recovery(
        backend,
        args,
        runtime,
        shutdown,
        external_stop,
        on_ready,
        |paths, cfg| LiveDayNightController::open(paths, cfg).map_err(|e| e.to_string()),
    )
}

/// Run the daemon with mock ISP + tempdir board sysfs (`--dry-run-mock` & E2E tests).
pub fn run_mock_isp_daemon<B, R>(
    backend: Arc<B>,
    args: &CliArgs,
    runtime: &DaemonRuntime,
    shutdown: Arc<AtomicBool>,
    external_stop: Option<fn() -> bool>,
    on_ready: R,
) -> Result<(), String>
where
    B: HdalBackend + 'static,
    R: FnOnce(BoundEndpoints),
{
    run_mock_isp_daemon_with_isp(
        backend,
        Arc::new(MockIspControl::default()),
        args,
        runtime,
        shutdown,
        external_stop,
        on_ready,
    )
}

/// Run the mock-ISP daemon with an externally retained `Arc<MockIspControl>` so tests can
/// inject synthetic ISP 3DNR motion grids dynamically at runtime.
pub fn run_mock_isp_daemon_with_isp<B, R>(
    backend: Arc<B>,
    mock_isp: Arc<MockIspControl>,
    args: &CliArgs,
    runtime: &DaemonRuntime,
    shutdown: Arc<AtomicBool>,
    external_stop: Option<fn() -> bool>,
    on_ready: R,
) -> Result<(), String>
where
    B: HdalBackend + 'static,
    R: FnOnce(BoundEndpoints),
{
    let pulse = runtime.mock_ircut_pulse;
    run_daemon_with_recovery(
        backend,
        args,
        runtime,
        shutdown,
        external_stop,
        on_ready,
        move |paths, cfg| {
            let ircut =
                IrCutController::init_with_pulse(paths, pulse).map_err(|e| e.to_string())?;
            let ir_led = IrLedPwm::init(paths).map_err(|e| e.to_string())?;
            let adc = SarAdc::try_init(paths);
            let mut ctrl = DayNightController::new(cfg, mock_isp, ircut, ir_led, adc)
                .map_err(|e| e.to_string())?;
            ctrl.apply_initial().map_err(|e| e.to_string())?;
            Ok(ctrl)
        },
    )
}

#[allow(clippy::too_many_arguments)]
fn run_daemon_with_recovery<B, I, F, R>(
    backend: Arc<B>,
    args: &CliArgs,
    runtime: &DaemonRuntime,
    shutdown: Arc<AtomicBool>,
    external_stop: Option<fn() -> bool>,
    on_ready: R,
    open_ir: F,
) -> Result<(), String>
where
    B: HdalBackend + 'static,
    I: IspControl + Send + 'static,
    F: FnOnce(
        &BoardPaths,
        DayNightConfig,
    )
        -> Result<DayNightController<I, IrCutController, IrLedPwm, Option<SarAdc>>, String>,
    R: FnOnce(BoundEndpoints),
{
    let mut ready_cb = Some(on_ready);
    let reboot_requested = Arc::new(AtomicBool::new(false));

    let res = run_daemon_inner(
        backend,
        args,
        runtime,
        Arc::clone(&shutdown),
        Arc::clone(&reboot_requested),
        external_stop,
        &mut ready_cb,
        open_ir,
    );

    // All HDAL, IR, and Watchdog RAII guards have been dropped cleanly by this point!
    if reboot_requested.load(Ordering::Acquire) {
        perform_reboot(args.dry_run_mock, runtime);
        return res;
    }

    match res {
        Ok(()) => Ok(()),
        Err(err) if args.recovery_on_hdal_error && ready_cb.is_some() => {
            // Startup failed before listeners came up -> stay alive in degraded HTTP recovery mode!
            let cb = ready_cb.take().expect("checked is_some");
            run_degraded_recovery(err, args, runtime, shutdown, external_stop, cb)
        }
        Err(err) => Err(err),
    }
}

/// Full Milestone 3 camera daemon lifecycle with strict RAII teardown order.
#[allow(clippy::too_many_arguments)]
fn run_daemon_inner<B, I, F, R>(
    backend: Arc<B>,
    args: &CliArgs,
    runtime: &DaemonRuntime,
    shutdown: Arc<AtomicBool>,
    reboot_requested: Arc<AtomicBool>,
    external_stop: Option<fn() -> bool>,
    on_ready: &mut Option<R>,
    open_ir: F,
) -> Result<(), String>
where
    B: HdalBackend + 'static,
    I: IspControl + Send + 'static,
    F: FnOnce(
        &BoardPaths,
        DayNightConfig,
    )
        -> Result<DayNightController<I, IrCutController, IrLedPwm, Option<SarAdc>>, String>,
    R: FnOnce(BoundEndpoints),
{
    let sensor = detect_sensor(&runtime.board_paths).map_err(|e| format!("detect_sensor: {e}"))?;
    let loaded_persisted = match PersistedConfig::load_or_default(&runtime.conf_path) {
        Ok(cfg) => cfg,
        Err(err) => {
            eprintln!(
                "argus-rl: warning: ignoring invalid {}: {err}",
                runtime.conf_path.display()
            );
            PersistedConfig::default()
        }
    };
    let mut initial_motion_cfg = MotionConfig::default();
    if let Some(bt) = loaded_persisted.motion_block_threshold {
        initial_motion_cfg.block_threshold = bt;
    }
    if let Some(min_b) = loaded_persisted.motion_min_active_blocks {
        initial_motion_cfg.min_active_blocks = min_b;
    }
    if let Some(cd_ms) = loaded_persisted.motion_cooldown_ms {
        initial_motion_cfg.cooldown = Duration::from_millis(cd_ms);
    }
    let motion_bridge = Arc::new(MotionBridge::new(initial_motion_cfg));
    let persisted = Arc::new(Mutex::new(loaded_persisted));

    let metrics = Arc::new(DaemonMetrics::new_with_capabilities(
        sensor.driver_name.clone(),
        runtime.capabilities.summary(),
        args.ir_mode,
        args.ir_led_percent,
    ));
    metrics.set_soc_temp_celsius(try_read_soc_temp_celsius(&runtime.board_paths));

    // Optional `/dev/watchdog` — strictly opt-in via `--watchdog` so manual RAM testing
    // never arms a hardware watchdog unintentionally. `Drop` writes magic-close `'V'`.
    let mut watchdog = if args.watchdog {
        let mut wdt =
            Watchdog::open(&runtime.board_paths).map_err(|e| format!("open watchdog: {e}"))?;
        wdt.keepalive()
            .map_err(|e| format!("initial watchdog keepalive: {e}"))?;
        Some(wdt)
    } else {
        None
    };

    // -----------------------------------------------------------------------
    // 1. Common init & DRAM-mode dual-stream + snapshot (0x64) + audio memory pools
    // -----------------------------------------------------------------------
    // Declared in strict bring-up order so Rust drops in exact reverse order:
    // stop -> munmap -> unbind -> close -> uninit -> mem_uninit -> common_uninit.
    let ctx = HdalContext::init(backend).map_err(|e| e.to_string())?;
    let snap_cfg = SnapshotConfig::for_dimensions(MAIN_WIDTH, MAIN_HEIGHT, SNAPSHOT_JPEG_QUALITY);
    let mut pool_cfg = dual_stream_pools_for_sensor(&sensor.driver_name, Some(snap_cfg.buf_size))
        .map_err(|e| e.to_string())?;
    // Reserve +2 blk_cnt headroom on the 640x360 YUV420 sub pool so opt-in VIDEOPROC
    // OUT_5 (NPU inference) never starves `/sub` H.264 when a model is loaded.
    for pool in &mut pool_cfg.pool_info {
        if pool.blk_size == POOL_BLK_YUV420_640X360 && pool.blk_cnt > 0 {
            pool.blk_cnt = pool.blk_cnt.saturating_add(2);
        }
    }
    let _mem = MemPools::init(&ctx, &pool_cfg).map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 2. Module init (video + optional audio)
    // -----------------------------------------------------------------------
    let cap = VideoCap::init(&ctx).map_err(|e| e.to_string())?;
    let proc = Arc::new(VideoProc::init(&ctx).map_err(|e| e.to_string())?);
    let enc = VideoEnc::init(&ctx).map_err(|e| e.to_string())?;

    let audio_enabled = !args.no_audio;
    let acap = if audio_enabled {
        Some(AudioCap::init(&ctx).map_err(|e| e.to_string())?)
    } else {
        None
    };
    let aenc = if audio_enabled {
        Some(AudioEnc::init(&ctx).map_err(|e| e.to_string())?)
    } else {
        None
    };

    // -----------------------------------------------------------------------
    // 3. Configure videocap CTRL (verified IPC_56064M8MP pinmux) + DayNightController
    // -----------------------------------------------------------------------
    let cap_ctrl = cap
        .open_ctrl(HD_VIDEOCAP_0_CTRL)
        .map_err(|e| e.to_string())?;
    let drv_cfg = HdVideocapDrvConfig::mipi_csi_default(&sensor.driver_name)
        .map_err(|e| format!("invalid sensor driver name: {e}"))?;
    cap_ctrl
        .set_drv_config(&drv_cfg)
        .map_err(|e| e.to_string())?;
    cap_ctrl
        .set_ctrl(&HdVideocapCtrl {
            func: HD_VIDEOCAP_CTRL_FUNC_AE | HD_VIDEOCAP_CTRL_FUNC_AWB,
        })
        .map_err(|e| e.to_string())?;

    let mut ir_cfg =
        DayNightConfig::for_sensor(&sensor, &args.isp_cfg_dir, Path::new(DEFAULT_ISP_DTB_PATH));
    ir_cfg.initial_mode = to_board_ir_mode(args.ir_mode);
    ir_cfg.led_percent = args.ir_led_percent;
    if runtime.fast_ir_delays {
        ir_cfg = ir_cfg.with_fast_delays();
    }
    let ir_ctrl = open_ir(&runtime.board_paths, ir_cfg)?;
    let ir_bridge = Arc::new(IrBridge::new(
        ir_ctrl,
        Arc::clone(&metrics),
        Arc::clone(&runtime.capabilities.af_ptz),
    ));

    // Restore persisted ISP image controls AFTER initial day/night `.cfg` load.
    {
        let cfg_guard = persisted.lock().unwrap_or_else(|e| e.into_inner());
        if let Ok(mut img) = ir_bridge.get_image_settings()
            && apply_persisted_image(&mut img, &cfg_guard)
            && let Err(err) = ir_bridge.apply_image_settings(&img)
        {
            eprintln!("argus-rl: warning: failed applying persisted image settings: {err}");
        }
    }

    // -----------------------------------------------------------------------
    // 4. Configure videocap path in verified DRAM mode (uncompressed RAW12):
    //    NA51089 SIE1 rejects RAW12_NRX compression (`HD_RESULT=-35`).
    //    IN = RAW12 (`0x410c_0000`), OUT = RAW12 (`0x410c_0000`, dim = 0x0 inherits 3840x2160),
    //    out_func = 0 (DRAM; NEVER DIRECT at 4K).
    // -----------------------------------------------------------------------
    let cap_path = cap
        .open_path(HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0)
        .map_err(|e| e.to_string())?;
    cap_path
        .set_in(&HdVideocapIn {
            sen_mode: HD_VIDEOCAP_SEN_MODE_AUTO,
            frc: hd_video_frc_ratio(MAIN_FPS, 1),
            dim: HdDim {
                w: MAIN_WIDTH,
                h: MAIN_HEIGHT,
            },
            pxlfmt: HD_VIDEO_PXLFMT_RAW12,
            out_frame_num: 1,
        })
        .map_err(|e| e.to_string())?;
    cap_path
        .set_out(&HdVideocapOut {
            dim: HdDim { w: 0, h: 0 }, // inherits input 3840x2160 (`06` §1 `[V]`)
            pxlfmt: HD_VIDEO_PXLFMT_RAW12,
            dir: 0,
            frc: 0,
            depth: 0,
        })
        .map_err(|e| e.to_string())?;
    cap_path
        .set_func_config(&HdVideocapFuncConfig {
            ddr_id: HD_COMMON_MEM_DDR_ID_0,
            out_func: 0, // DRAM mode (verified IPC_56064M8MP)
        })
        .map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 5. Configure videoproc in DRAM mode (in_func = 0, RAW12 -> 4K YUV420 + 640x360 YUV420)
    // -----------------------------------------------------------------------
    let proc_ctrl = proc
        .open_ctrl(HD_VIDEOPROC_0_CTRL)
        .map_err(|e| e.to_string())?;
    let mut proc_dev_cfg = HdVideoprocDevConfig::zeroed();
    proc_dev_cfg.pipe = HD_VIDEOPROC_PIPE_RAWALL;
    proc_dev_cfg.isp_id = 0;
    proc_dev_cfg.ctrl_max_func = HD_VIDEOPROC_CTRL_FUNC_3DNR;
    proc_dev_cfg.ctrl_max_ref_path_3dnr = HD_VIDEOPROC_0_OUT_4;
    proc_dev_cfg.in_max_dim = HdDim {
        w: MAIN_WIDTH,
        h: MAIN_HEIGHT,
    };
    proc_dev_cfg.in_max_pxlfmt = HD_VIDEO_PXLFMT_RAW12;
    proc_ctrl
        .set_dev_config(&proc_dev_cfg)
        .map_err(|e| e.to_string())?;
    proc_ctrl
        .set_ctrl(&HdVideoprocCtrl {
            func: HD_VIDEOPROC_CTRL_FUNC_3DNR,
            ref_path_3dnr: HD_VIDEOPROC_0_OUT_4,
        })
        .map_err(|e| e.to_string())?;
    proc_ctrl
        .set_func_config(&HdVideoprocFuncConfigCtrl {
            ddr_id: HD_COMMON_MEM_DDR_ID_0,
            in_func: 0, // DRAM mode matching videocap
        })
        .map_err(|e| e.to_string())?;

    let proc_main = proc
        .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_4)
        .map_err(|e| e.to_string())?;
    proc_main
        .set_out(&HdVideoprocOut {
            func: 0,
            dim: HdDim {
                w: MAIN_WIDTH,
                h: MAIN_HEIGHT,
            },
            pxlfmt: HD_VIDEO_PXLFMT_YUV420,
            dir: 0,
            frc: 0,
            depth: 0,
            bg: HdDim::default(),
            rect: Default::default(),
        })
        .map_err(|e| e.to_string())?;

    let proc_sub = proc
        .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0)
        .map_err(|e| e.to_string())?;
    proc_sub
        .set_out(&HdVideoprocOut {
            func: 0,
            dim: HdDim {
                w: SUB_WIDTH,
                h: SUB_HEIGHT,
            },
            pxlfmt: HD_VIDEO_PXLFMT_YUV420,
            dir: 0,
            frc: hd_video_frc_ratio(SUB_FPS, MAIN_FPS),
            depth: 0,
            bg: HdDim::default(),
            rect: Default::default(),
        })
        .map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 6. Configure videoenc:
    //    - main: 3840x2160@25fps H.265 with `source_output = 1` (for TRIG_SNAPSHOT)
    //    - sub:  640x360@7fps H.264
    // -----------------------------------------------------------------------
    let enc_main = enc
        .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
        .map_err(|e| e.to_string())?;
    let mut main_path_cfg = HdVideoencPathConfig::zeroed();
    main_path_cfg.codec_type = HD_CODEC_TYPE_H265;
    main_path_cfg.max_dim = HdDim {
        w: MAIN_WIDTH,
        h: MAIN_HEIGHT,
    };
    main_path_cfg.max_bitrate = MAIN_MAX_BITRATE_BPS;
    main_path_cfg.enc_buf_ms = ENC_BUF_MS;
    main_path_cfg.source_output = 1; // Required by libhdal.so for TRIG_SNAPSHOT
    main_path_cfg.isp_id = 0;
    enc_main
        .set_path_config(&main_path_cfg)
        .map_err(|e| e.to_string())?;
    enc_main
        .set_in(&HdVideoencIn {
            dim: HdDim {
                w: MAIN_WIDTH,
                h: MAIN_HEIGHT,
            },
            pxl_fmt: HD_VIDEO_PXLFMT_YUV420,
            dir: 0,
            frc: hd_video_frc_ratio(1, 1),
        })
        .map_err(|e| e.to_string())?;
    enc_main
        .set_out_h26x(&HdVideoencOutH26x {
            codec_type: HD_CODEC_TYPE_H265,
            gop_num: MAIN_GOP,
            source_output: 1, // Required by libhdal.so for TRIG_SNAPSHOT
            profile: HD_H265E_MAIN_PROFILE,
            level_idc: HD_H265E_LEVEL_5_0,
            entropy_mode: HD_H265E_CABAC_CODING,
            ..Default::default()
        })
        .map_err(|e| e.to_string())?;
    enc_main
        .set_rate_control_cbr(&HdH26xEncRcCbr {
            rc_mode: HD_RC_MODE_CBR,
            bitrate: MAIN_TARGET_BITRATE_BPS,
            frame_rate_base: MAIN_FPS,
            frame_rate_incr: 1,
            init_i_qp: 26,
            max_i_qp: 45,
            min_i_qp: 15,
            init_p_qp: 28,
            max_p_qp: 45,
            min_p_qp: 15,
            ..Default::default()
        })
        .map_err(|e| e.to_string())?;

    let enc_sub = enc
        .open_path(HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_1)
        .map_err(|e| e.to_string())?;
    let mut sub_path_cfg = HdVideoencPathConfig::zeroed();
    sub_path_cfg.codec_type = HD_CODEC_TYPE_H264;
    sub_path_cfg.max_dim = HdDim {
        w: SUB_WIDTH,
        h: SUB_HEIGHT,
    };
    sub_path_cfg.max_bitrate = SUB_MAX_BITRATE_BPS;
    sub_path_cfg.enc_buf_ms = ENC_BUF_MS;
    sub_path_cfg.isp_id = 0;
    enc_sub
        .set_path_config(&sub_path_cfg)
        .map_err(|e| e.to_string())?;
    enc_sub
        .set_in(&HdVideoencIn {
            dim: HdDim {
                w: SUB_WIDTH,
                h: SUB_HEIGHT,
            },
            pxl_fmt: HD_VIDEO_PXLFMT_YUV420,
            dir: 0,
            frc: hd_video_frc_ratio(1, 1),
        })
        .map_err(|e| e.to_string())?;
    enc_sub
        .set_out_h26x(&HdVideoencOutH26x {
            codec_type: HD_CODEC_TYPE_H264,
            gop_num: SUB_GOP,
            profile: HD_H264E_MAIN_PROFILE,
            level_idc: HD_H264E_LEVEL_3_1,
            entropy_mode: HD_H264E_CABAC_CODING,
            ..Default::default()
        })
        .map_err(|e| e.to_string())?;
    enc_sub
        .set_rate_control_cbr(&HdH26xEncRcCbr {
            rc_mode: HD_RC_MODE_CBR,
            bitrate: SUB_TARGET_BITRATE_BPS,
            frame_rate_base: SUB_FPS,
            frame_rate_incr: 1,
            init_i_qp: 26,
            max_i_qp: 45,
            min_i_qp: 15,
            init_p_qp: 28,
            max_p_qp: 45,
            min_p_qp: 15,
            ..Default::default()
        })
        .map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 6b. Configure optional 16 kHz mono AAC-LC audio pipeline (`audiocap` -> `audioenc`)
    //     Declared as separate locals in strict bring-up order -> exact reverse Drop.
    // -----------------------------------------------------------------------
    let audio_preset = AudioPreset::default_aac_16k_mono(false);
    let acap_ctrl = if let Some(ref cap_mod) = acap {
        let ctrl = cap_mod
            .open_ctrl(HD_AUDIOCAP_0_CTRL)
            .map_err(|e| e.to_string())?;
        ctrl.set_dev_config(&audio_preset.cap_dev_cfg)
            .map_err(|e| e.to_string())?;
        ctrl.set_drv_config(&audio_preset.cap_drv_cfg)
            .map_err(|e| e.to_string())?;
        Some(ctrl)
    } else {
        None
    };
    let acap_path = if let Some(ref cap_mod) = acap {
        let path = cap_mod
            .open_path(HD_AUDIOCAP_0_IN_0, HD_AUDIOCAP_0_OUT_0)
            .map_err(|e| e.to_string())?;
        path.set_in(&audio_preset.cap_in)
            .map_err(|e| e.to_string())?;
        path.set_out_anr(&audio_preset.cap_anr)
            .map_err(|e| e.to_string())?;
        Some(path)
    } else {
        None
    };
    let aenc_path = if let Some(ref enc_mod) = aenc {
        let path = enc_mod
            .open_path(HD_AUDIOENC_0_IN_0, HD_AUDIOENC_0_OUT_0)
            .map_err(|e| e.to_string())?;
        path.set_path_config(&audio_preset.enc_path_cfg)
            .map_err(|e| e.to_string())?;
        path.set_in(&audio_preset.enc_in)
            .map_err(|e| e.to_string())?;
        path.set_out(&audio_preset.enc_out)
            .map_err(|e| e.to_string())?;
        Some(path)
    } else {
        None
    };
    if let Some(ref ctrl) = acap_ctrl {
        ctrl.set_volume(&audio_preset.cap_volume)
            .map_err(|e| e.to_string())?;
    }

    // -----------------------------------------------------------------------
    // 7. Bind graph & start paths + mmap encoder ring buffers
    // -----------------------------------------------------------------------
    let _bind_cap = cap
        .bind(HD_VIDEOCAP_0_OUT_0, HD_VIDEOPROC_0_IN_0)
        .map_err(|e| e.to_string())?;
    let _bind_main = proc
        .bind(HD_VIDEOPROC_0_OUT_4, HD_VIDEOENC_0_IN_0)
        .map_err(|e| e.to_string())?;
    let _bind_sub = proc
        .bind(HD_VIDEOPROC_0_OUT_0, HD_VIDEOENC_0_IN_1)
        .map_err(|e| e.to_string())?;
    let _bind_audio = if let Some(ref cap_mod) = acap {
        Some(
            cap_mod
                .bind(HD_AUDIOCAP_0_OUT_0, HD_AUDIOENC_0_IN_0)
                .map_err(|e| e.to_string())?,
        )
    } else {
        None
    };

    let _run_cap = cap_path.start().map_err(|e| e.to_string())?;
    let _run_proc_main = proc_main.start().map_err(|e| e.to_string())?;
    let run_proc_sub = proc_sub.start().map_err(|e| e.to_string())?;
    let run_enc_main = enc_main.start_and_mmap().map_err(|e| e.to_string())?;
    let run_enc_sub = enc_sub.start_and_mmap().map_err(|e| e.to_string())?;
    let _run_acap = if let Some(ref path) = acap_path {
        Some(path.start().map_err(|e| e.to_string())?)
    } else {
        None
    };
    let run_aenc = if let Some(ref path) = aenc_path {
        Some(path.start_and_mmap().map_err(|e| e.to_string())?)
    } else {
        None
    };

    let main_ctrl = run_enc_main.control_handle();
    let sub_ctrl = run_enc_sub.control_handle();
    let sub_proc_ctrl = run_proc_sub.control_handle();
    let masks = proc.privacy_mask_controller(0);

    // Restore persisted video RC/GOP/FPS and hardware privacy masks on startup.
    let mut initial_video_view = VideoConfigView {
        main: VideoStreamView {
            width: MAIN_WIDTH,
            height: MAIN_HEIGHT,
            codec: "h265",
            bitrate_bps: MAIN_TARGET_BITRATE_BPS,
            gop: MAIN_GOP,
            fps: MAIN_FPS,
            rc_mode: RcModeArg::Cbr,
        },
        sub: VideoStreamView {
            width: SUB_WIDTH,
            height: SUB_HEIGHT,
            codec: "h264",
            bitrate_bps: SUB_TARGET_BITRATE_BPS,
            gop: SUB_GOP,
            fps: SUB_FPS,
            rc_mode: RcModeArg::Cbr,
        },
    };
    {
        let cfg_guard = persisted.lock().unwrap_or_else(|e| e.into_inner());
        if cfg_guard.main_bitrate_bps.is_some()
            || cfg_guard.main_gop.is_some()
            || cfg_guard.main_fps.is_some()
            || cfg_guard.main_rc_mode.is_some()
        {
            let br = cfg_guard
                .main_bitrate_bps
                .unwrap_or(initial_video_view.main.bitrate_bps);
            let gop = cfg_guard.main_gop.unwrap_or(initial_video_view.main.gop);
            let fps = cfg_guard
                .main_fps
                .unwrap_or(initial_video_view.main.fps)
                .clamp(1, MAIN_FPS);
            let rc_mode = cfg_guard
                .main_rc_mode
                .as_deref()
                .and_then(RcModeArg::parse)
                .unwrap_or(RcModeArg::Cbr);
            let frc = if fps == MAIN_FPS {
                None
            } else {
                Some((fps, MAIN_FPS))
            };
            if let Err(err) =
                main_ctrl.reconfigure_stream(Some(build_live_rc(rc_mode, br, fps)), Some(gop), frc)
            {
                eprintln!("argus-rl: warning: failed restoring main video config: {err}");
            } else {
                initial_video_view.main.bitrate_bps = br;
                initial_video_view.main.gop = gop;
                initial_video_view.main.fps = fps;
                initial_video_view.main.rc_mode = rc_mode;
            }
        }
        if cfg_guard.sub_bitrate_bps.is_some()
            || cfg_guard.sub_gop.is_some()
            || cfg_guard.sub_fps.is_some()
            || cfg_guard.sub_rc_mode.is_some()
        {
            let br = cfg_guard
                .sub_bitrate_bps
                .unwrap_or(initial_video_view.sub.bitrate_bps);
            let gop = cfg_guard.sub_gop.unwrap_or(initial_video_view.sub.gop);
            let fps = cfg_guard
                .sub_fps
                .unwrap_or(initial_video_view.sub.fps)
                .clamp(1, MAIN_FPS);
            let rc_mode = cfg_guard
                .sub_rc_mode
                .as_deref()
                .and_then(RcModeArg::parse)
                .unwrap_or(RcModeArg::Cbr);
            let mut ok = true;
            if fps != SUB_FPS
                && let Err(err) = sub_proc_ctrl.update_out_frc(fps, MAIN_FPS)
            {
                eprintln!("argus-rl: warning: failed restoring sub video FPS: {err}");
                ok = false;
            }
            if ok {
                if let Err(err) = sub_ctrl.reconfigure_stream(
                    Some(build_live_rc(rc_mode, br, fps)),
                    Some(gop),
                    None,
                ) {
                    eprintln!("argus-rl: warning: failed restoring sub video config: {err}");
                } else {
                    initial_video_view.sub.bitrate_bps = br;
                    initial_video_view.sub.gop = gop;
                    initial_video_view.sub.fps = fps;
                    initial_video_view.sub.rc_mode = rc_mode;
                }
            }
        }
        for (slot, entry) in cfg_guard.masks.iter().enumerate() {
            if let Some(m) = entry
                && m.enabled
            {
                let x = m.points[0].0 as i32;
                let y = m.points[0].1 as i32;
                let width = m.points[2].0.saturating_sub(m.points[0].0);
                let height = m.points[2].1.saturating_sub(m.points[0].1);
                if width > 0 && height > 0 {
                    let rect = PrivacyMaskRect {
                        x,
                        y,
                        width,
                        height,
                        color_rgb: m.color_argb & 0x00ff_ffff,
                        alpha: (m.color_argb >> 24) & 0xff,
                    };
                    if let Err(err) = masks.set_rect(slot as u32, rect) {
                        eprintln!("argus-rl: warning: failed restoring privacy mask {slot}: {err}");
                    }
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // 8. Start RTSP server (`/main` H.265 [+ AAC] + `/sub` H.264) & HTTP/1.1 server
    // -----------------------------------------------------------------------
    let auth = args
        .auth_pass
        .as_deref()
        .map(|pass| BasicAuth::new(&args.auth_user, pass));

    let rtsp_cfg = RtspConfig {
        bind_addr: args.rtsp_bind.to_string(),
        auth: auth.clone(),
        max_clients: DEFAULT_MAX_CLIENTS,
        client_queue_capacity: DEFAULT_CLIENT_QUEUE_CAPACITY,
        mtu: DEFAULT_MTU,
    };
    let mut rtsp_builder = RtspServer::builder(rtsp_cfg);

    let main_on_play_ctrl = main_ctrl.clone();
    let main_on_play = Some(Arc::new(move || {
        let _ = main_on_play_ctrl.request_iframe();
    }) as rtsp_server::OnPlayCallback);

    let (main_track, main_audio_track) = if audio_enabled {
        let (v, a) = rtsp_builder.add_track_with_audio(
            "/main",
            Codec::H265,
            main_on_play,
            AudioCodec::aac_lc_16k_mono(),
        );
        (v, Some(a))
    } else {
        (
            rtsp_builder.add_track("/main", Codec::H265, main_on_play),
            None,
        )
    };

    let sub_on_play_ctrl = sub_ctrl.clone();
    let sub_track = rtsp_builder.add_track(
        "/sub",
        Codec::H264,
        Some(Arc::new(move || {
            let _ = sub_on_play_ctrl.request_iframe();
        })),
    );

    let rtsp_handle = rtsp_builder
        .bind(Arc::clone(&shutdown))
        .map_err(|e| format!("RTSP bind {}: {e}", args.rtsp_bind))?
        .spawn()
        .map_err(|e| format!("RTSP spawn: {e}"))?;
    let rtsp_addr = rtsp_handle.local_addr();
    let rtsp_metrics = rtsp_handle.metrics();

    // Opt-in NPU runner: zero threads, zero OUT_5, and zero CMA pool unless a `.nvtm`
    // model is loaded via `--npu-model`, `--npu-model-url`, or `POST /api/v1/npu/model`.
    let npu_mode = if args.dry_run_mock {
        NpuBackendMode::Mock
    } else {
        NpuBackendMode::LinuxHardware
    };
    let npu_runner = Arc::new(NpuRunner::new(
        Arc::clone(&proc),
        Arc::clone(&metrics),
        npu_mode,
        args.npu_fps(),
    ));
    if let Some(ref model_path) = args.npu_model {
        match fs::metadata(model_path) {
            Ok(meta) if meta.len() > MAX_NPU_MODEL_BYTES as u64 => {
                eprintln!(
                    "argus-rl: warning: --npu-model {} exceeds {} bytes (skipping)",
                    model_path.display(),
                    MAX_NPU_MODEL_BYTES
                );
            }
            Ok(_) => match fs::read(model_path) {
                Ok(bytes) => {
                    let name = model_path
                        .file_name()
                        .map(|n| n.to_string_lossy().into_owned())
                        .unwrap_or_else(|| "model.nvtm".to_owned());
                    if let Err(err) = npu_runner.load_model_bytes(name, &bytes) {
                        eprintln!(
                            "argus-rl: warning: failed loading --npu-model {}: {err:?}",
                            model_path.display()
                        );
                    }
                }
                Err(err) => {
                    eprintln!(
                        "argus-rl: warning: failed reading --npu-model {}: {err}",
                        model_path.display()
                    );
                }
            },
            Err(err) => {
                eprintln!(
                    "argus-rl: warning: failed stating --npu-model {}: {err}",
                    model_path.display()
                );
            }
        }
    } else if let Some(ref url) = args.npu_model_url {
        match fetch_nvtm_over_http(url) {
            Ok((name, bytes)) => {
                if let Err(err) = npu_runner.load_model_bytes(name, &bytes) {
                    eprintln!("argus-rl: warning: failed loading --npu-model-url {url}: {err:?}");
                }
            }
            Err(err) => {
                eprintln!("argus-rl: warning: failed fetching --npu-model-url {url}: {err}");
            }
        }
    }

    let video_state = Arc::new(Mutex::new(initial_video_view));
    let onvif_creds = Arc::new(RwLock::new(args.auth_pass.as_ref().map(|pass| {
        OnvifCredentials {
            username: args.auth_user.clone(),
            password: pass.clone(),
        }
    })));
    let onvif_pending_reboot = Arc::new(AtomicBool::new(false));
    let onvif_service = if args.onvif_enabled {
        Some(DaemonOnvifBackend::new(
            Arc::clone(&onvif_creds),
            sensor.driver_name.clone(),
            runtime.board_paths.sys_root.clone(),
            rtsp_addr.port(),
            audio_enabled,
            Arc::clone(&video_state),
            Arc::clone(&runtime.capabilities.af_ptz),
            Arc::clone(&onvif_pending_reboot),
        ))
    } else {
        None
    };

    let http_hooks = Arc::new(DaemonHttpHooks {
        snapshot_ctrl: main_ctrl.clone(),
        snapshot_cfg: snap_cfg,
        main_enc_ctrl: main_ctrl,
        sub_enc_ctrl: sub_ctrl,
        sub_proc_ctrl,
        video_state,
        masks,
        npu: Arc::clone(&npu_runner),
        onvif: onvif_service,
        onvif_creds,
        onvif_pending_reboot,
        contrast_af_cfg: runtime.contrast_af_cfg,
        rtsp_metrics,
        ir: Arc::clone(&ir_bridge),
        motion: Arc::clone(&motion_bridge),
        persisted,
        conf_path: runtime.conf_path.clone(),
        auth_env_path: runtime.auth_env_path.clone(),
        current_auth_user: Mutex::new(args.auth_user.clone()),
        capabilities: runtime.capabilities.clone(),
        diag_paths: runtime.diag_paths.clone(),
        smoke_candidates: runtime.smoke_candidates.clone(),
        ota_mtd9_path: args.ota_mtd9_device.clone(),
        #[cfg(test)]
        use_file_ota_test_sink: runtime.use_file_ota_test_sink,
        shutdown: Arc::clone(&shutdown),
        reboot_requested: Arc::clone(&reboot_requested),
    });
    let http_handle = match HttpServerHandle::start(
        args.http_bind,
        Arc::clone(&metrics),
        auth,
        args.allow_unauthenticated_admin,
        http_hooks,
        Arc::clone(&shutdown),
    ) {
        Ok(handle) => handle,
        Err(e) => {
            shutdown.store(true, Ordering::SeqCst);
            rtsp_handle.shutdown_and_join();
            return Err(format!("HTTP bind {}: {e}", args.http_bind));
        }
    };
    let http_addr = http_handle.local_addr();

    if let Some(cb) = on_ready.take() {
        cb(BoundEndpoints {
            rtsp_addr: Some(rtsp_addr),
            http_addr,
            degraded: false,
        });
    }

    // -----------------------------------------------------------------------
    // 9. Run dedicated HDAL pull threads (main, sub, optional audio) + board background thread
    //    (ISP 3DNR motion + 1 Hz day/night CDS + optional `/dev/watchdog` petting)
    // -----------------------------------------------------------------------
    let timeout_ms = if runtime.pull_timeout_ms > 0 {
        runtime.pull_timeout_ms
    } else {
        DEFAULT_PULL_TIMEOUT_MS
    };
    let ir_poll_interval = runtime.ir_poll_interval;
    let motion_poll_interval = runtime.motion_poll_interval;
    let watchdog_pet_interval = runtime.watchdog_pet_interval;
    let stream_stall_duration = runtime.stream_stall_duration;
    let tick_interval = motion_poll_interval
        .min(ir_poll_interval)
        .min(watchdog_pet_interval);

    let pipeline_epoch = Instant::now();
    // Shared latch between `/main` video and `/main` audio: when `/main` video sees
    // `raw_us == 0` (or non-increasing) and latches onto `pipeline_epoch`, `/main`
    // audio immediately latches onto the SAME `pipeline_epoch` (with exact 64 ms
    // sample-clock steps) instead of staying on an independent HDAL uptime epoch.
    let main_wallclock_latch = Arc::new(AtomicBool::new(false));
    // Separate stop flag for `t_board` so `/dev/watchdog` stays petted while HTTP,
    // RTSP, and HDAL pull threads drain during shutdown, and is only stopped right
    // before `wdt.disarm()` magic-close `'V'`.
    let board_stop = AtomicBool::new(false);
    let sntp_wake = Arc::new(SntpWake::new());

    let (main_res, sub_res, audio_res) = std::thread::scope(|s| {
        let t_main = s.spawn(|| {
            let res = pull_stream_loop(
                "main",
                &run_enc_main,
                &main_track,
                &metrics.main,
                pipeline_epoch,
                Some(Arc::clone(&main_wallclock_latch)),
                timeout_ms,
                stream_stall_duration,
                &shutdown,
            );
            if res.is_err() {
                shutdown.store(true, Ordering::SeqCst);
            }
            res
        });

        let t_sub = s.spawn(|| {
            let res = pull_stream_loop(
                "sub",
                &run_enc_sub,
                &sub_track,
                &metrics.sub,
                pipeline_epoch,
                None,
                timeout_ms,
                stream_stall_duration,
                &shutdown,
            );
            if res.is_err() {
                shutdown.store(true, Ordering::SeqCst);
            }
            res
        });

        let t_audio = match (run_aenc.as_ref(), main_audio_track.as_ref()) {
            (Some(aenc_ref), Some(audio_track)) => Some(s.spawn(|| {
                let res = pull_audio_loop(
                    aenc_ref,
                    audio_track,
                    &metrics,
                    pipeline_epoch,
                    Some(Arc::clone(&main_wallclock_latch)),
                    timeout_ms,
                    &shutdown,
                );
                if res.is_err() {
                    shutdown.store(true, Ordering::SeqCst);
                }
                res
            })),
            _ => None,
        };

        let t_board = s.spawn(|| {
            let mut reset_btn = match ResetButton::init_with_hold(
                &runtime.board_paths,
                runtime.reset_hold_duration,
            ) {
                Ok(btn) => Some(btn),
                Err(err) => {
                    eprintln!(
                        "argus-rl: reset button GPIO {RESET_BUTTON_GPIO} unavailable (skipping): {err}"
                    );
                    None
                }
            };
            let mut last_ir_poll = Instant::now();
            let mut last_motion_poll = Instant::now() - motion_poll_interval;
            let mut last_wdt_pet = Instant::now();

            while !board_stop.load(Ordering::Acquire) {
                if !shutdown.load(Ordering::Relaxed) {
                    if last_motion_poll.elapsed() >= motion_poll_interval {
                        ir_bridge.poll_motion_with(&motion_bridge);
                        if runtime.capabilities.af_ptz.has_lens()
                            && runtime
                                .capabilities
                                .af_ptz
                                .take_deferred_af_due(Instant::now())
                            && let Err(err) = runtime.capabilities.af_ptz.trigger_hardware_af()
                        {
                            eprintln!("argus-rl: deferred post-IR AF warning: {err}");
                        }
                        if let Some(btn) = reset_btn.as_mut() {
                            match btn.poll() {
                                Ok(ResetButtonEvent::Triggered) => {
                                    eprintln!(
                                        "argus-rl: hardware reset button held >= {} ms — wiping persistent config/auth and rebooting",
                                        runtime.reset_hold_duration.as_millis()
                                    );
                                    if let Err(err) = factory_reset_wipe(
                                        &runtime.conf_path,
                                        &runtime.auth_env_path,
                                    ) {
                                        eprintln!("argus-rl: factory_reset_wipe warning: {err}");
                                    }
                                    reboot_requested.store(true, Ordering::Release);
                                    shutdown.store(true, Ordering::SeqCst);
                                }
                                Ok(ResetButtonEvent::Holding(_) | ResetButtonEvent::Released) => {}
                                Err(err) => {
                                    eprintln!("argus-rl: reset button poll warning: {err}");
                                }
                            }
                        }
                        last_motion_poll = Instant::now();
                    }
                    if last_ir_poll.elapsed() >= ir_poll_interval {
                        ir_bridge.poll_ir_once();
                        metrics.set_soc_temp_celsius(try_read_soc_temp_celsius(
                            &runtime.board_paths,
                        ));
                        last_ir_poll = Instant::now();
                    }
                }
                if let Some(wdt) = watchdog.as_mut()
                    && last_wdt_pet.elapsed() >= watchdog_pet_interval
                {
                    if let Err(err) = wdt.keepalive() {
                        eprintln!("argus-rl: watchdog keepalive warning: {err}");
                    }
                    last_wdt_pet = Instant::now();
                }
                ir_bridge.wait_interval(tick_interval, &board_stop);
            }
        });

        let apply_sntp_clock = !args.dry_run_mock;
        let t_sntp = args.ntp_server.as_deref().map(|server| {
            let sntp_metrics = &metrics;
            let sntp_shutdown = &shutdown;
            let wake = &sntp_wake;
            s.spawn(move || {
                run_sntp_loop(server, apply_sntp_clock, sntp_metrics, wake, sntp_shutdown);
            })
        });

        // Wait until shutdown is triggered (by signal handler, reboot endpoint, test, or error).
        while !shutdown.load(Ordering::Relaxed) {
            if external_stop.is_some_and(|f| f()) {
                shutdown.store(true, Ordering::SeqCst);
                break;
            }
            std::thread::sleep(Duration::from_millis(25));
        }

        // Wake SNTP thread immediately, then stop network servers and pull threads while
        // `t_board` continues petting `/dev/watchdog` so slow teardown cannot trigger a reset.
        sntp_wake.notify();
        http_handle.stop_and_join();
        rtsp_handle.shutdown_and_join();

        if let Some(h) = t_sntp {
            let _ = h.join();
        }

        let r_main = t_main
            .join()
            .unwrap_or_else(|_| Err("main pull thread panicked".to_owned()));
        let r_sub = t_sub
            .join()
            .unwrap_or_else(|_| Err("sub pull thread panicked".to_owned()));
        let r_audio = match t_audio {
            Some(h) => h
                .join()
                .unwrap_or_else(|_| Err("audio pull thread panicked".to_owned())),
            None => Ok(()),
        };

        // Now wake and join `t_board` immediately before `wdt.disarm()` (`'V'`).
        board_stop.store(true, Ordering::SeqCst);
        ir_bridge.notify();
        let _ = t_board.join();

        (r_main, r_sub, r_audio)
    });

    // -----------------------------------------------------------------------
    // 10. Unload opt-in NPU worker (stop/close OUT_5 + destroy CMA pool BEFORE
    //     HDAL module teardown), disarm watchdog with `'V'`, and run IR/PTZ/light
    //     safety shutdown before exact reverse-order RAII HDAL teardown on return.
    // -----------------------------------------------------------------------
    npu_runner.unload();
    drop(npu_runner);
    if let Some(mut wdt) = watchdog
        && let Err(err) = wdt.disarm()
    {
        eprintln!("argus-rl: watchdog disarm warning: {err}");
    }
    runtime.capabilities.shutdown();
    ir_bridge.shutdown();

    main_res?;
    sub_res?;
    audio_res?;
    Ok(())
}

/// Minimum timestamp step in microseconds (`1 ms`) when synthesizing fallback
/// timestamps. At `90 kHz` video clock this advances by `>= 90` ticks and at
/// `16 kHz` audio clock by `>= 16` ticks, guaranteeing strictly increasing RTP
/// timestamps even for back-to-back burst frames.
const MIN_MONOTONIC_STEP_US: u64 = 1_000;

/// Per-stream monotonic microsecond timestamp sanitizer with zero heap allocation.
///
/// Passes valid, strictly increasing hardware timestamps (`raw_us > 0` and
/// `raw_us > last_raw_us`) through verbatim. If the hardware encoder leaves
/// `timestamp` stuck at `0` (observed on live Novatek HDAL video encoders) or
/// ever stops advancing / jumps backwards, this permanently latches onto fallback
/// mode:
/// - **Wall-clock mode (`new`):** monotonic offset from the shared `pipeline_epoch`
///   clamped to `>= last_emitted_us + 1_000` (never `0`).
/// - **Fixed sample-clock mode (`new_fixed_step`):** anchors the first fallback frame
///   to `pipeline_epoch` (or `last_emitted_us + step_us` if switching mid-stream), then
///   advances by exact `step_us` per frame (e.g. `64_000 us` = exact 1024 samples @
///   16 kHz AAC) so MP4/HLS audio duration stays sample-accurate with zero drift.
struct MonotonicTimestamp {
    epoch: Instant,
    last_raw_us: u64,
    last_emitted_us: u64,
    using_fallback: bool,
    fallback_offset_us: u64,
    fixed_fallback_step_us: Option<u64>,
    shared_latch: Option<Arc<AtomicBool>>,
}

impl MonotonicTimestamp {
    fn new(epoch: Instant, shared_latch: Option<Arc<AtomicBool>>) -> Self {
        Self {
            epoch,
            last_raw_us: 0,
            last_emitted_us: 0,
            using_fallback: false,
            fallback_offset_us: 0,
            fixed_fallback_step_us: None,
            shared_latch,
        }
    }

    fn new_fixed_step(epoch: Instant, step_us: u64, shared_latch: Option<Arc<AtomicBool>>) -> Self {
        Self {
            epoch,
            last_raw_us: 0,
            last_emitted_us: 0,
            using_fallback: false,
            fallback_offset_us: 0,
            fixed_fallback_step_us: Some(step_us.max(MIN_MONOTONIC_STEP_US)),
            shared_latch,
        }
    }

    #[inline]
    fn next(&mut self, raw_us: u64) -> u64 {
        let elapsed_us = self.epoch.elapsed().as_micros().min(u128::from(u64::MAX)) as u64;
        self.next_at(raw_us, elapsed_us)
    }

    #[inline]
    fn next_at(&mut self, raw_us: u64, elapsed_us: u64) -> u64 {
        let peer_latched = self
            .shared_latch
            .as_ref()
            .is_some_and(|flag| flag.load(Ordering::Acquire));

        if !self.using_fallback && !peer_latched && raw_us > 0 && raw_us > self.last_raw_us {
            self.last_raw_us = raw_us;
            self.last_emitted_us = raw_us;
            return raw_us;
        }

        if let Some(ref flag) = self.shared_latch {
            flag.store(true, Ordering::Release);
        }

        if let Some(step_us) = self.fixed_fallback_step_us {
            let emitted = if !self.using_fallback {
                self.using_fallback = true;
                if self.last_emitted_us > 0 {
                    self.last_emitted_us.saturating_add(step_us)
                } else {
                    elapsed_us.max(MIN_MONOTONIC_STEP_US)
                }
            } else {
                self.last_emitted_us.saturating_add(step_us)
            };
            self.last_emitted_us = emitted;
            return emitted;
        }

        if !self.using_fallback {
            self.using_fallback = true;
            // If we already emitted valid hardware timestamps before switching
            // to fallback, anchor the monotonic clock just above the last
            // emitted value so timestamps never jump backwards and still pace
            // at real wall-clock speed. If `raw_us` was 0 from frame 0, offset
            // stays 0 so main, sub, and audio share the exact `pipeline_epoch`.
            self.fallback_offset_us = if self.last_emitted_us > 0 {
                self.last_emitted_us
                    .saturating_add(MIN_MONOTONIC_STEP_US)
                    .saturating_sub(elapsed_us)
            } else {
                0
            };
        }

        let min_next = self.last_emitted_us.saturating_add(MIN_MONOTONIC_STEP_US);
        let emitted = elapsed_us
            .saturating_add(self.fallback_offset_us)
            .max(min_next);
        self.last_emitted_us = emitted;
        emitted
    }
}

/// Tracks consecutive video encoder pull timeouts to flag stalls in `/healthz`
/// and auto-recover cleanly when frames resume.
struct StreamStallTracker {
    consecutive_timeouts: u32,
    first_timeout_at: Option<Instant>,
    min_timeouts: u32,
    min_duration: Duration,
    stalled: bool,
}

impl StreamStallTracker {
    fn new(min_timeouts: u32, min_duration: Duration) -> Self {
        Self {
            consecutive_timeouts: 0,
            first_timeout_at: None,
            min_timeouts,
            min_duration,
            stalled: false,
        }
    }

    /// Record a successfully pulled frame. Returns `true` if recovering from a stall.
    #[inline]
    fn on_frame(&mut self) -> bool {
        self.consecutive_timeouts = 0;
        self.first_timeout_at = None;
        let was_stalled = self.stalled;
        self.stalled = false;
        was_stalled
    }

    /// Record a pull timeout at `now`. Returns `true` on the transition into stalled state.
    #[inline]
    fn on_timeout(&mut self, now: Instant) -> bool {
        self.consecutive_timeouts = self.consecutive_timeouts.saturating_add(1);
        let first = *self.first_timeout_at.get_or_insert(now);
        if !self.stalled
            && self.consecutive_timeouts >= self.min_timeouts
            && now.saturating_duration_since(first) >= self.min_duration
        {
            self.stalled = true;
            return true;
        }
        false
    }
}

/// Dedicated video encoder pull loop: zero per-frame heap allocations on the hot path.
#[allow(clippy::too_many_arguments)]
fn pull_stream_loop<B: HdalBackend>(
    name: &'static str,
    enc: &StartedVideoEnc<'_, B>,
    track: &TrackHandle,
    counters: &StreamCounters,
    pipeline_epoch: Instant,
    shared_latch: Option<Arc<AtomicBool>>,
    timeout_ms: i32,
    stall_duration: Duration,
    shutdown: &AtomicBool,
) -> Result<(), String> {
    let mut ts = MonotonicTimestamp::new(pipeline_epoch, shared_latch);
    let mut stall = StreamStallTracker::new(STREAM_STALL_TIMEOUT_THRESHOLD, stall_duration);
    while !shutdown.load(Ordering::Relaxed) {
        let t0 = Instant::now();
        match enc.pull_frame(timeout_ms) {
            Ok(guard) => {
                if stall.on_frame() {
                    eprintln!("argus-rl: [{name}] encoder stream recovered");
                }
                let pack_count = guard.pack_count().min(4);
                let mut packs: [(&[u8], &[u8]); 4] = [(&[], &[]); 4];
                let mut total_bytes = 0u64;
                let mut is_idr = guard.raw().frame_type == HD_FRAME_TYPE_IDR;

                for (i, slot) in packs.iter_mut().enumerate().take(pack_count) {
                    let pack = guard
                        .pack_data(i)
                        .map_err(|e| format!("[{name}] pack {i} read failed: {e}"))?;
                    total_bytes += pack.len() as u64;
                    *slot = pack.as_slices();
                    if !is_idr && let Some(pt) = guard.pack_type(i) {
                        is_idr = matches!(
                            pt,
                            H265_NALU_IDR_W_RADL | H265_NALU_IDR_N_LP | H264_NALU_IDR
                        );
                    }
                }

                let timestamp_us = ts.next(guard.timestamp_us());
                track.push_annexb_frame(timestamp_us, &packs[..pack_count]);
                counters.record_frame(total_bytes, is_idr);

                guard
                    .release()
                    .map_err(|e| format!("[{name}] release_out_buf failed: {e}"))?;
            }
            Err(err) if err.is_timeout() => {
                if stall.on_timeout(Instant::now()) {
                    counters.set_stalled(true);
                    eprintln!(
                        "argus-rl: [{name}] encoder stall detected ({} consecutive timeouts)",
                        stall.consecutive_timeouts
                    );
                }
                if t0.elapsed() < Duration::from_millis(5) {
                    std::thread::sleep(Duration::from_millis(10));
                }
            }
            Err(err) => {
                return Err(format!("[{name}] pull_frame failed: {err}"));
            }
        }
    }
    Ok(())
}

/// Dedicated 16 kHz mono AAC audio pull loop: zero per-frame heap allocations on the hot path.
fn pull_audio_loop<B: HdalBackend>(
    aenc: &StartedAudioEnc<'_, B>,
    track: &AudioTrackHandle,
    metrics: &DaemonMetrics,
    pipeline_epoch: Instant,
    shared_latch: Option<Arc<AtomicBool>>,
    timeout_ms: i32,
    shutdown: &AtomicBool,
) -> Result<(), String> {
    let mut ts =
        MonotonicTimestamp::new_fixed_step(pipeline_epoch, AUDIO_FRAME_STEP_US, shared_latch);
    while !shutdown.load(Ordering::Relaxed) {
        let t0 = Instant::now();
        match aenc.pull_frame(timeout_ms) {
            Ok(guard) => {
                let pack = guard
                    .data()
                    .map_err(|e| format!("[audio] pack read failed: {e}"))?;
                let (first, second) = pack.as_slices();
                let bytes = guard.size() as u64;
                let timestamp_us = ts.next(guard.timestamp_us());
                track.push_aac_slices(timestamp_us, first, second);
                metrics.record_audio_frame(bytes);

                guard
                    .release()
                    .map_err(|e| format!("[audio] release_out_buf failed: {e}"))?;
            }
            Err(err) if err.is_timeout() => {
                if t0.elapsed() < Duration::from_millis(5) {
                    std::thread::sleep(Duration::from_millis(10));
                }
            }
            Err(err) => {
                return Err(format!("[audio] pull_frame failed: {err}"));
            }
        }
    }
    Ok(())
}

/// Temporary sysfs/procfs/watchdog tree for `--dry-run-mock` and host E2E tests (removed on `Drop`).
pub struct MockBoardDir {
    root: PathBuf,
    paths: BoardPaths,
    diag_paths: DiagPaths,
}

static MOCK_DIR_SEQ: AtomicU64 = AtomicU64::new(0);

impl MockBoardDir {
    /// Populate synthetic `/proc/sen_det/sen_name`, GPIO34/35, PWM1, SAR-ADC, and watchdog files.
    pub fn create(tag: &str, sensor_name: &str) -> Result<Self, String> {
        let seq = MOCK_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let root =
            std::env::temp_dir().join(format!("argus-rl-{tag}-{}-{seq}", std::process::id()));
        let proc_root = root.join("proc");
        let sys_root = root.join("sys");

        let sen_dir = proc_root.join("sen_det");
        fs::create_dir_all(&sen_dir).map_err(|e| format!("create {}: {e}", sen_dir.display()))?;
        fs::write(sen_dir.join("sen_name"), format!("{sensor_name}\n"))
            .map_err(|e| format!("write sen_name: {e}"))?;

        let dt_dir = proc_root.join("device-tree/hdal-memory/media");
        fs::create_dir_all(&dt_dir).map_err(|e| format!("create {}: {e}", dt_dir.display()))?;
        fs::write(
            dt_dir.join("reg"),
            [0x04, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00],
        )
        .map_err(|e| format!("write media/reg: {e}"))?;

        for pin in [34u32, 35u32] {
            let dir = sys_root.join(format!("class/gpio/gpio{pin}"));
            fs::create_dir_all(&dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
            fs::write(dir.join("direction"), "in").map_err(|e| format!("write direction: {e}"))?;
            fs::write(dir.join("value"), "0").map_err(|e| format!("write value: {e}"))?;
        }
        // Reset button GPIO 49 (active-low: "1" = released, "0" = pressed).
        let reset_dir = sys_root.join(format!("class/gpio/gpio{RESET_BUTTON_GPIO}"));
        fs::create_dir_all(&reset_dir)
            .map_err(|e| format!("create {}: {e}", reset_dir.display()))?;
        fs::write(reset_dir.join("direction"), "in")
            .map_err(|e| format!("write reset direction: {e}"))?;
        fs::write(reset_dir.join("value"), "1").map_err(|e| format!("write reset value: {e}"))?;

        // Synthetic SoC die temperature node (whole degrees Celsius, matching nvt_adc.ko).
        let thermal_file = sys_root.join(THERMAL_ZONE0_TEMP_REL);
        if let Some(parent) = thermal_file.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("create {}: {e}", parent.display()))?;
        }
        fs::write(&thermal_file, "48\n").map_err(|e| format!("write thermal temp: {e}"))?;

        let pwm_dir = sys_root.join(format!("class/pwm/pwmchip0/pwm{IR_LED_PWM_CHANNEL}"));
        fs::create_dir_all(&pwm_dir).map_err(|e| format!("create {}: {e}", pwm_dir.display()))?;
        for attr in ["period", "duty_cycle", "enable", "reload"] {
            fs::write(pwm_dir.join(attr), "0").map_err(|e| format!("write pwm {attr}: {e}"))?;
        }

        let iio_dir = sys_root.join(SAR_ADC_IIO_REL);
        fs::create_dir_all(&iio_dir).map_err(|e| format!("create {}: {e}", iio_dir.display()))?;
        fs::write(iio_dir.join("enable"), "0").map_err(|e| format!("write iio enable: {e}"))?;
        fs::write(iio_dir.join("in_voltage0_raw"), "900")
            .map_err(|e| format!("write iio raw: {e}"))?;

        let watchdog_dev = root.join("watchdog");
        fs::write(&watchdog_dev, "").map_err(|e| format!("create watchdog mock: {e}"))?;

        let log_file = root.join("argus-rl.log");
        fs::write(&log_file, "argus-rl mock boot log\n")
            .map_err(|e| format!("create log mock: {e}"))?;

        let sd_mount = root.join("sd");
        fs::create_dir_all(sd_mount.join("argus-rl"))
            .map_err(|e| format!("create sd mock: {e}"))?;

        let diag_paths = DiagPaths {
            proc_root: proc_root.clone(),
            sys_root: sys_root.clone(),
            isp_cfg_dir: root.join("usr"),
            sd_mount,
            para_env: root.join("para/argus-rl.env"),
            log_file,
        };
        let paths = BoardPaths::new(proc_root, sys_root, PathBuf::from("/dev/null"))
            .with_watchdog_dev(watchdog_dev);
        Ok(Self {
            root,
            paths,
            diag_paths,
        })
    }

    pub fn board_paths(&self) -> &BoardPaths {
        &self.paths
    }

    pub fn diag_paths(&self) -> &DiagPaths {
        &self.diag_paths
    }

    pub fn conf_path(&self) -> PathBuf {
        self.root.join("para/argus-rl.conf")
    }

    pub fn auth_env_path(&self) -> PathBuf {
        self.root.join("para/auth.env")
    }

    #[cfg(test)]
    pub fn root(&self) -> &Path {
        &self.root
    }

    #[cfg(test)]
    pub fn gpio_value(&self, pin: u32) -> String {
        fs::read_to_string(
            self.paths
                .sys_root
                .join(format!("class/gpio/gpio{pin}/value")),
        )
        .unwrap()
    }

    #[cfg(test)]
    pub fn pwm_attr(&self, attr: &str) -> String {
        fs::read_to_string(
            self.paths
                .sys_root
                .join(format!("class/pwm/pwmchip0/pwm{IR_LED_PWM_CHANNEL}/{attr}")),
        )
        .unwrap()
    }

    #[cfg(test)]
    pub fn set_adc_raw(&self, raw: u32) {
        fs::write(
            self.paths
                .sys_root
                .join(SAR_ADC_IIO_REL)
                .join("in_voltage0_raw"),
            raw.to_string(),
        )
        .unwrap();
    }

    #[cfg(test)]
    pub fn watchdog_log(&self) -> String {
        fs::read_to_string(&self.paths.watchdog_dev).unwrap()
    }
}

impl Drop for MockBoardDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.root);
    }
}

#[cfg(test)]
mod e2e_tests {
    use super::*;
    use std::io::{BufRead, BufReader, Read, Write};
    use std::net::TcpStream;
    use std::os::unix::fs::PermissionsExt;
    use std::sync::mpsc;

    use nvt_board::MD_GRID_BLOCKS;
    use nvt_hdal::sys::{HD_DAL_AUDIOENC_BASE, HD_DAL_VIDEOENC_BASE, hd_path_id};
    use nvt_hdal::{MockBackend, MockOp};
    use nvt_pak::{
        MTD9_PARTITION_SIZE, MTD9_PAYLOAD_FLASH_BASE, MTD9_PAYLOAD_OFFSET, PAK_HEADER_SIZE,
        PakBuilder, PartitionSlot, UpgradeInfo,
    };

    use crate::http::is_valid_jpeg;

    fn http_req(addr: SocketAddr, req: &str) -> (u16, String, Vec<u8>) {
        http_req_bytes(addr, req.as_bytes())
    }

    fn http_req_bytes(addr: SocketAddr, raw: &[u8]) -> (u16, String, Vec<u8>) {
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        s.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
        s.write_all(raw).unwrap();
        let mut resp = Vec::new();
        s.read_to_end(&mut resp).unwrap();
        let split = resp
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .expect("HTTP response boundary");
        let head = String::from_utf8(resp[..split].to_vec()).unwrap();
        let body = resp[split + 4..].to_vec();
        let status: u16 = head
            .lines()
            .next()
            .unwrap()
            .split_whitespace()
            .nth(1)
            .unwrap()
            .parse()
            .unwrap();
        (status, head, body)
    }

    fn read_rtsp_response(reader: &mut BufReader<TcpStream>) -> (u16, String, String) {
        let mut status_line = String::new();
        reader.read_line(&mut status_line).unwrap();
        let code: u16 = status_line
            .split_whitespace()
            .nth(1)
            .expect("RTSP status code")
            .parse()
            .unwrap();

        let mut headers = String::new();
        let mut content_len = 0usize;
        let mut line = String::new();
        loop {
            line.clear();
            reader.read_line(&mut line).unwrap();
            if line.trim().is_empty() {
                break;
            }
            if let Some((k, v)) = line.split_once(':')
                && k.trim().eq_ignore_ascii_case("content-length")
            {
                content_len = v.trim().parse().unwrap();
            }
            headers.push_str(&line);
        }

        let mut body = vec![0u8; content_len];
        if content_len > 0 {
            reader.read_exact(&mut body).unwrap();
        }
        (code, headers, String::from_utf8(body).unwrap())
    }

    fn read_interleaved_rtp(reader: &mut BufReader<TcpStream>) -> (u8, Vec<u8>) {
        let mut hdr = [0u8; 4];
        reader.read_exact(&mut hdr).unwrap();
        assert_eq!(hdr[0], b'$', "expected RFC 2326 interleaved '$' framing");
        let ch = hdr[1];
        let len = usize::from(u16::from_be_bytes([hdr[2], hdr[3]]));
        let mut pkt = vec![0u8; len];
        reader.read_exact(&mut pkt).unwrap();
        (ch, pkt)
    }

    fn extract_session(headers: &str) -> String {
        for line in headers.lines() {
            if let Some((k, v)) = line.split_once(':')
                && k.trim().eq_ignore_ascii_case("session")
            {
                return v.trim().split(';').next().unwrap().to_owned();
            }
        }
        panic!("missing Session header in {headers:?}");
    }

    fn exercise_rtsp_video_only(
        addr: SocketAddr,
        track: &str,
        expected_codec: &str,
        auth_header: Option<&str>,
    ) {
        let stream = TcpStream::connect(addr).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        stream
            .set_write_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut writer = stream.try_clone().unwrap();
        let mut reader = BufReader::new(stream);

        let auth_line = auth_header
            .map(|h| format!("Authorization: {h}\r\n"))
            .unwrap_or_default();

        if auth_header.is_some() {
            write!(
                writer,
                "DESCRIBE rtsp://127.0.0.1{track} RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n\r\n"
            )
            .unwrap();
            let (code, head, _) = read_rtsp_response(&mut reader);
            assert_eq!(code, 401);
            assert!(head.contains("WWW-Authenticate: Basic"));
        }

        write!(
            writer,
            "DESCRIBE rtsp://127.0.0.1{track} RTSP/1.0\r\nCSeq: 2\r\nAccept: application/sdp\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, _, sdp) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200, "DESCRIBE {track} failed");
        assert!(
            sdp.contains(expected_codec),
            "SDP missing {expected_codec}: {sdp}"
        );
        assert!(
            !sdp.contains("m=audio"),
            "video-only track {track} must not advertise audio: {sdp}"
        );

        write!(
            writer,
            "SETUP rtsp://127.0.0.1{track}/trackID=0 RTSP/1.0\r\nCSeq: 3\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, hdrs, _) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200, "SETUP {track} failed");
        let session = extract_session(&hdrs);

        write!(
            writer,
            "PLAY rtsp://127.0.0.1{track} RTSP/1.0\r\nCSeq: 4\r\nSession: {session}\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, _, _) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200, "PLAY {track} failed");

        let (ch, pkt) = read_interleaved_rtp(&mut reader);
        assert_eq!(ch, 0);
        assert!(pkt.len() >= 12);
        assert_eq!(pkt[0] >> 6, 2);
        assert_eq!(pkt[1] & 0x7f, 96);

        write!(
            writer,
            "TEARDOWN rtsp://127.0.0.1{track} RTSP/1.0\r\nCSeq: 5\r\nSession: {session}\r\n{auth_line}\r\n"
        )
        .unwrap();
    }

    fn exercise_rtsp_main_with_audio(
        addr: SocketAddr,
        mock: &MockBackend,
        audio_enc_id: u32,
        auth_header: &str,
    ) {
        let stream = TcpStream::connect(addr).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        stream
            .set_write_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut writer = stream.try_clone().unwrap();
        let mut reader = BufReader::new(stream);

        let auth_line = format!("Authorization: {auth_header}\r\n");

        write!(
            writer,
            "DESCRIBE rtsp://127.0.0.1/main RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n\r\n"
        )
        .unwrap();
        let (code, head, _) = read_rtsp_response(&mut reader);
        assert_eq!(code, 401);
        assert!(head.contains("WWW-Authenticate: Basic"));

        write!(
            writer,
            "DESCRIBE rtsp://127.0.0.1/main RTSP/1.0\r\nCSeq: 2\r\nAccept: application/sdp\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, _, sdp) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200);
        assert!(sdp.contains("H265/90000"), "SDP missing H265: {sdp}");
        assert!(
            sdp.contains("mpeg4-generic/16000/1"),
            "SDP missing AAC audio: {sdp}"
        );
        assert!(
            sdp.contains("config=1408"),
            "SDP missing config=1408: {sdp}"
        );
        assert!(sdp.contains("a=control:trackID=0"), "{sdp}");
        assert!(sdp.contains("a=control:trackID=1"), "{sdp}");

        write!(
            writer,
            "SETUP rtsp://127.0.0.1/main/trackID=0 RTSP/1.0\r\nCSeq: 3\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, hdrs, _) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200);
        let session = extract_session(&hdrs);

        write!(
            writer,
            "SETUP rtsp://127.0.0.1/main/trackID=1 RTSP/1.0\r\nCSeq: 4\r\nSession: {session}\r\nTransport: RTP/AVP/TCP;unicast;interleaved=2-3\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, _, _) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200);

        write!(
            writer,
            "PLAY rtsp://127.0.0.1/main RTSP/1.0\r\nCSeq: 5\r\nSession: {session}\r\n{auth_line}\r\n"
        )
        .unwrap();
        let (code, _, _) = read_rtsp_response(&mut reader);
        assert_eq!(code, 200);

        mock.enqueue_synthetic_aac_16k_mono(audio_enc_id, 4, false);

        let mut got_video = false;
        let mut got_audio = false;
        for _ in 0..16 {
            let (ch, pkt) = read_interleaved_rtp(&mut reader);
            assert!(pkt.len() >= 12);
            assert_eq!(pkt[0] >> 6, 2);
            let pt = pkt[1] & 0x7f;
            if ch == 0 && pt == 96 {
                got_video = true;
            } else if ch == 2 && pt == 97 {
                assert!(pkt.len() > 16);
                assert_eq!(&pkt[12..14], &[0x00, 0x10]);
                got_audio = true;
            }
            if got_video && got_audio {
                break;
            }
        }
        assert!(got_video, "did not receive H.265 video RTP packet on $0");
        assert!(got_audio, "did not receive RFC 3640 AAC RTP packet on $2");

        write!(
            writer,
            "TEARDOWN rtsp://127.0.0.1/main RTSP/1.0\r\nCSeq: 6\r\nSession: {session}\r\n{auth_line}\r\n"
        )
        .unwrap();
    }

    #[test]
    fn e2e_full_daemon_http_ir_motion_audio_rtsp_watchdog_and_shutdown() {
        let board = MockBoardDir::create("e2e-full-m3", "nvt_sen_imx415").unwrap();
        let mock = MockBackend::with_synthetic_dual_stream(8);
        let mock_isp = Arc::new(MockIspControl::default());
        let shutdown = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            hdal_lib: None,
            direct_ioctl: false,
            ntp_server: None,
            isp_cfg_dir: PathBuf::from("/usr"),
            ir_mode: IrModeArg::Auto,
            ir_led_percent: 100,
            no_audio: false,
            watchdog: true,
            recovery_on_hdal_error: false,
            ota_mtd9_device: None,
            allow_unauthenticated_admin: false,
            mock_ptz: false,
            dry_run_mock: true,
            npu_model: None,
            npu_model_url: None,
            npu_fps_tenths: crate::cli::DEFAULT_NPU_FPS_TENTHS,
            onvif_enabled: true,
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            conf_path: board.conf_path(),
            auth_env_path: board.auth_env_path(),
            smoke_candidates: Vec::new(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(20),
            motion_poll_interval: Duration::from_millis(20),
            watchdog_pet_interval: Duration::from_millis(20),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            ..DaemonRuntime::default()
        };

        let mock_run = mock.clone();
        let isp_run = Arc::clone(&mock_isp);
        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon_with_isp(
                mock_run,
                isp_run,
                &args,
                &runtime,
                shutdown_run,
                None,
                move |ep| {
                    let _ = ready_tx.send(ep);
                },
            )
        });

        let endpoints = ready_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("daemon bound endpoints");
        assert!(!endpoints.degraded);
        let rtsp_addr = endpoints.rtsp_addr.expect("RTSP bound");

        let deadline = Instant::now() + Duration::from_secs(3);
        let mut health_body = String::new();
        while Instant::now() < deadline {
            let (code, _, body) = http_req(
                endpoints.http_addr,
                "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n",
            );
            assert_eq!(code, 200);
            health_body = String::from_utf8(body).unwrap();
            if health_body.contains("\"main_frames\":8") && health_body.contains("\"sub_frames\":8")
            {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(health_body.contains("\"status\":\"ok\""), "{health_body}");
        assert!(
            health_body.contains("\"sensor\":\"nvt_sen_imx415\""),
            "{health_body}"
        );
        assert!(
            health_body.contains("\"motion_active\":false"),
            "{health_body}"
        );

        let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

        // 1. Snapshot: 401 without auth, 200 valid JPEG (FFD8..FFD9) with auth.
        let (code, _, _) = http_req(
            endpoints.http_addr,
            "GET /snapshot.jpg HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 401);

        let (code, head, jpeg) = http_req(
            endpoints.http_addr,
            &format!(
                "GET /snapshot.jpg?quality=95 HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(head.contains("Content-Type: image/jpeg"));
        assert!(is_valid_jpeg(&jpeg), "invalid JPEG returned");

        // Out-of-range ?quality= returns 400 Bad Request.
        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "GET /snapshot.jpg?quality=0 HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 400);
        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "GET /snapshot.jpg?quality=101 HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 400);

        // 2. /api/v1/motion: 401 without auth, idle initially, then active when ISP MD grid spikes.
        let (code, _, _) = http_req(
            endpoints.http_addr,
            "GET /api/v1/motion HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 401);

        let (code, _, mot_idle) = http_req(
            endpoints.http_addr,
            &format!(
                "GET /api/v1/motion HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        let mot_idle_str = String::from_utf8(mot_idle).unwrap();
        assert!(mot_idle_str.contains("\"active\":false"), "{mot_idle_str}");
        assert!(
            mot_idle_str.contains("\"events_total\":0"),
            "{mot_idle_str}"
        );
        assert!(
            mot_idle_str.contains("\"last_event_uptime_s\":null"),
            "{mot_idle_str}"
        );

        let mut grid = [0u32; MD_GRID_BLOCKS];
        grid[10] = 65;
        grid[11] = 80;
        grid[18] = 55;
        mock_isp.set_md_grid(true, grid);

        let deadline = Instant::now() + Duration::from_secs(2);
        let mut mot_active_str = String::new();
        while Instant::now() < deadline {
            let (code, _, body) = http_req(
                endpoints.http_addr,
                &format!(
                    "GET /api/v1/motion HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
                ),
            );
            assert_eq!(code, 200);
            mot_active_str = String::from_utf8(body).unwrap();
            if mot_active_str.contains("\"active\":true") {
                break;
            }
            std::thread::sleep(Duration::from_millis(15));
        }
        assert!(
            mot_active_str.contains("\"active\":true"),
            "expected active motion: {mot_active_str}"
        );
        assert!(
            mot_active_str.contains("\"active_blocks\":3"),
            "{mot_active_str}"
        );
        assert!(
            mot_active_str.contains("\"total_blocks\":64"),
            "{mot_active_str}"
        );
        assert!(
            mot_active_str.contains("\"events_total\":1"),
            "{mot_active_str}"
        );
        assert!(
            !mot_active_str.contains("\"last_event_uptime_s\":null"),
            "{mot_active_str}"
        );

        let (code, _, body) = http_req(
            endpoints.http_addr,
            "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(body)
                .unwrap()
                .contains("\"motion_active\":true")
        );

        // 3. /api/v1/ir: auth 401, bad input 400, night -> auto -> night.
        let (code, _, _) = http_req(
            endpoints.http_addr,
            "GET /api/v1/ir HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 401);

        let bad_body = r#"{"mode":"invalid"}"#;
        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{bad_body}",
                bad_body.len()
            ),
        );
        assert_eq!(code, 400);

        let night_body = r#"{"mode":"night","led_percent":60}"#;
        let (code, _, body) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{night_body}",
                night_body.len()
            ),
        );
        assert_eq!(code, 200);
        let txt = String::from_utf8(body).unwrap();
        assert!(txt.contains("\"mode\":\"night\"") && txt.contains("\"pwm_duty_ns\":6000"));
        assert_eq!(board.pwm_attr("enable"), "1");
        assert_eq!(board.pwm_attr("duty_cycle"), "6000");

        let auto_body = r#"{"mode":"auto"}"#;
        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{auto_body}",
                auto_body.len()
            ),
        );
        assert_eq!(code, 200);
        board.set_adc_raw(900);
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut ir_txt = String::new();
        while Instant::now() < deadline {
            let (code, _, body) = http_req(
                endpoints.http_addr,
                &format!(
                    "GET /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
                ),
            );
            assert_eq!(code, 200);
            ir_txt = String::from_utf8(body).unwrap();
            if ir_txt.contains("\"state\":\"day\"") {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(ir_txt.contains("\"state\":\"day\""), "{ir_txt}");

        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{night_body}",
                night_body.len()
            ),
        );
        assert_eq!(code, 200);

        // 4. Dual-track RTSP `/main` (H.265 $0 + AAC $2) and video-only `/sub` (H.264 $0).
        let audio_enc_id = hd_path_id(HD_DAL_AUDIOENC_BASE, 0, 0, 0);
        exercise_rtsp_main_with_audio(rtsp_addr, &mock, audio_enc_id, auth_hdr);
        exercise_rtsp_video_only(rtsp_addr, "/sub", "H264/90000", Some(auth_hdr));

        // 5. Verify /metrics Prometheus exposition (video + audio + motion + IR + RSS).
        let (code, head, prom_bytes) = http_req(
            endpoints.http_addr,
            "GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        assert!(head.contains("text/plain; version=0.0.4"));
        let prom = String::from_utf8(prom_bytes).unwrap();
        assert!(prom.contains("argus_rl_frames_total{stream=\"main\"} "));
        assert!(prom.contains("argus_rl_frames_total{stream=\"sub\"} "));
        assert!(prom.contains("argus_rl_audio_frames_total "));
        assert!(!prom.contains("argus_rl_audio_frames_total 0\n"));
        assert!(prom.contains("argus_rl_audio_bytes_total "));
        assert!(!prom.contains("argus_rl_audio_bytes_total 0\n"));
        assert!(prom.contains("argus_rl_snapshots_total 1\n"));
        assert!(prom.contains("argus_rl_ir_state 1\n"));
        assert!(prom.contains("argus_rl_ir_pwm_duty 6000\n"));
        assert!(prom.contains("argus_rl_motion_active 1\n"));
        assert!(prom.contains("argus_rl_motion_score "));
        assert!(prom.contains("argus_rl_motion_events_total 1\n"));
        assert!(prom.contains("argus_rl_rss_bytes "));

        // 6. Trigger graceful shutdown & verify hardware safety + exact reverse teardown!
        shutdown.store(true, Ordering::SeqCst);
        daemon_thread.join().unwrap().unwrap();

        let wdt_log = board.watchdog_log();
        assert!(
            wdt_log.starts_with('1'),
            "expected watchdog keepalive: {wdt_log:?}"
        );
        assert!(
            wdt_log.ends_with('V'),
            "expected watchdog magic-close 'V': {wdt_log:?}"
        );

        assert_eq!(board.pwm_attr("duty_cycle"), "0");
        assert_eq!(board.pwm_attr("enable"), "0");
        assert_eq!(board.gpio_value(34), "0");
        assert_eq!(board.gpio_value(35), "0");

        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);

        let ops = mock.ops();
        let main_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let sub_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 1, 1);

        assert!(ops.contains(&MockOp::VideoencRequestIframe(main_id)));
        assert!(ops.contains(&MockOp::VideoencRequestIframe(sub_id)));
        assert!(ops.iter().any(
            |op| matches!(op, MockOp::VideoencTrigSnapshot(id, sz) if *id == main_id && *sz > 0)
        ));

        let pos = |target: MockOp| {
            ops.iter()
                .position(|op| *op == target)
                .unwrap_or_else(|| panic!("missing {target:?}"))
        };
        let stop_aenc = pos(MockOp::AudioencStop(audio_enc_id));
        let stop_sub = pos(MockOp::VideoencStop(sub_id));
        let stop_main = pos(MockOp::VideoencStop(main_id));
        let unbind_audio = pos(MockOp::AudiocapUnbind(HD_AUDIOCAP_0_OUT_0));
        let unbind_sub = pos(MockOp::VideoprocUnbind(HD_VIDEOPROC_0_OUT_0));
        let unbind_cap = pos(MockOp::VideocapUnbind(HD_VIDEOCAP_0_OUT_0));
        let close_aenc = pos(MockOp::AudioencClose(audio_enc_id));
        let close_main = pos(MockOp::VideoencClose(main_id));
        let uninit_aenc = pos(MockOp::AudioencUninit);
        let uninit_enc = pos(MockOp::VideoencUninit);
        let uninit_mem = pos(MockOp::MemUninit);
        let uninit_common = pos(MockOp::CommonUninit);

        let last_munmap = ops
            .iter()
            .enumerate()
            .filter_map(|(i, op)| matches!(op, MockOp::MemMunmap(_, _)).then_some(i))
            .next_back()
            .expect("munmap ops");

        assert!(stop_aenc < last_munmap);
        assert!(stop_sub < last_munmap);
        assert!(stop_main < last_munmap);
        assert!(last_munmap < unbind_audio);
        assert!(unbind_audio < unbind_sub);
        assert!(unbind_sub < unbind_cap);
        assert!(unbind_cap < close_aenc);
        assert!(close_aenc < close_main);
        assert!(close_main < uninit_aenc);
        assert!(uninit_aenc < uninit_enc);
        assert!(uninit_enc < uninit_mem);
        assert!(uninit_mem < uninit_common);
    }

    #[test]
    fn e2e_daemon_without_auth_no_audio_and_no_watchdog() {
        let board = MockBoardDir::create("e2e-noauth-m3", "nvt_sen_gc8613").unwrap();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: None,
            hdal_lib: None,
            direct_ioctl: false,
            ntp_server: None,
            isp_cfg_dir: PathBuf::from("/usr"),
            ir_mode: IrModeArg::Day,
            ir_led_percent: 50,
            no_audio: true,
            watchdog: false,
            recovery_on_hdal_error: false,
            ota_mtd9_device: None,
            allow_unauthenticated_admin: false,
            mock_ptz: false,
            dry_run_mock: true,
            npu_model: None,
            npu_model_url: None,
            npu_fps_tenths: crate::cli::DEFAULT_NPU_FPS_TENTHS,
            onvif_enabled: true,
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            conf_path: board.conf_path(),
            auth_env_path: board.auth_env_path(),
            smoke_candidates: Vec::new(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            ..DaemonRuntime::default()
        };

        let mock_run = mock.clone();
        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock_run, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let rtsp_addr = endpoints.rtsp_addr.expect("RTSP bound");

        let (code, _, jpeg) = http_req(
            endpoints.http_addr,
            "GET /snapshot.jpg HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        assert!(is_valid_jpeg(&jpeg));

        let (code, _, ir_body) = http_req(
            endpoints.http_addr,
            "GET /api/v1/ir HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(ir_body)
                .unwrap()
                .contains("\"led_percent\":50")
        );

        let (code, _, mot_body) = http_req(
            endpoints.http_addr,
            "GET /api/v1/motion HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(mot_body)
                .unwrap()
                .contains("\"active\":false")
        );

        exercise_rtsp_video_only(rtsp_addr, "/main", "H265/90000", None);
        exercise_rtsp_video_only(rtsp_addr, "/sub", "H264/90000", None);

        shutdown.store(true, Ordering::SeqCst);
        daemon_thread.join().unwrap().unwrap();

        assert_eq!(board.watchdog_log(), "");
        assert!(!mock.ops().contains(&MockOp::AudiocapInit));
        assert!(!mock.ops().contains(&MockOp::AudioencInit));
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
        assert_eq!(board.pwm_attr("enable"), "0");
        assert_eq!(board.gpio_value(34), "0");
        assert_eq!(board.gpio_value(35), "0");
    }

    #[test]
    fn e2e_degraded_recovery_diag_smoke_ota_and_reboot() {
        let board = MockBoardDir::create("e2e-recovery", "nvt_sen_imx415").unwrap();
        // Remove sen_name so startup fails in `detect_sensor` and enters degraded recovery mode!
        fs::remove_file(board.board_paths().proc_root.join("sen_det/sen_name")).unwrap();

        // Create a mock executable smoke script so `POST /api/v1/smoke` exercises real execution.
        let fake_smoke = board.root().join("fake-smoke.sh");
        fs::write(&fake_smoke, "#!/bin/sh\necho \"hdal-smoke: PASS ($*)\"\n").unwrap();
        let mut perms = fs::metadata(&fake_smoke).unwrap().permissions();
        perms.set_mode(0o755);
        fs::set_permissions(&fake_smoke, perms).unwrap();

        let ota_sink = board.root().join("mtd9-mock.bin");
        let mock = MockBackend::with_synthetic_dual_stream(2);
        let shutdown = Arc::new(AtomicBool::new(false));
        let reboot_called = Arc::new(AtomicBool::new(false));
        let reboot_called_hook = Arc::clone(&reboot_called);
        let (ready_tx, ready_rx) = mpsc::channel();

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            hdal_lib: None,
            direct_ioctl: false,
            ntp_server: None,
            isp_cfg_dir: PathBuf::from("/usr"),
            ir_mode: IrModeArg::Auto,
            ir_led_percent: 100,
            no_audio: false,
            watchdog: false,
            recovery_on_hdal_error: true,
            ota_mtd9_device: Some(ota_sink.clone()),
            allow_unauthenticated_admin: false,
            mock_ptz: false,
            dry_run_mock: false,
            npu_model: None,
            npu_model_url: None,
            npu_fps_tenths: crate::cli::DEFAULT_NPU_FPS_TENTHS,
            onvif_enabled: true,
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            smoke_candidates: vec![fake_smoke],
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            reboot_hook: Some(Arc::new(move || {
                reboot_called_hook.store(true, Ordering::SeqCst);
            })),
            use_file_ota_test_sink: true,
            ..DaemonRuntime::default()
        };

        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert!(endpoints.degraded);
        assert!(endpoints.rtsp_addr.is_none());

        let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

        // 1. /healthz reports degraded + hdal_error
        let (code, _, body) = http_req(
            endpoints.http_addr,
            "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        let health = String::from_utf8(body).unwrap();
        assert!(health.contains("\"status\":\"degraded\""), "{health}");
        assert!(
            health.contains("\"hdal_error\":\"detect_sensor:"),
            "{health}"
        );

        // 2. /api/v1/diag requires auth and returns diagnostics bundle
        let (code, _, _) = http_req(
            endpoints.http_addr,
            "GET /api/v1/diag HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 401);

        let (code, _, body) = http_req(
            endpoints.http_addr,
            &format!(
                "GET /api/v1/diag HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        let diag = String::from_utf8(body).unwrap();
        assert!(diag.contains("argus-rl diagnostics"), "{diag}");
        assert!(diag.contains("04 00 00 00 08 00 00 00"), "{diag}");
        assert!(diag.contains("argus-rl mock boot log"), "{diag}");

        // 3. /api/v1/smoke works in degraded mode
        let (code, _, body) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/smoke HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        let smoke_out = String::from_utf8(body).unwrap();
        assert!(smoke_out.contains("exit_code: 0"), "{smoke_out}");
        assert!(
            smoke_out.contains("hdal-smoke: PASS (--frames 50)"),
            "{smoke_out}"
        );

        // 4. POST /api/v1/ota/pak: unauthorized -> 401, oversize -> 413, bad CRC -> 400 + erased, valid -> 200 + SPUB!
        let mut app_ubi = vec![0x5Au8; 128 * 1024];
        app_ubi[..4].copy_from_slice(b"UBI#");
        let mut builder = PakBuilder::new();
        builder
            .set_partition(PartitionSlot::App, app_ubi.clone())
            .unwrap();
        let (valid_pak, _) = builder.build_vec().unwrap();

        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/ota/pak HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\n\r\n",
                valid_pak.len()
            ),
        );
        assert_eq!(code, 401);

        let oversize = u64::from(MTD9_PARTITION_SIZE) + 1;
        let (code, _, _) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/ota/pak HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {oversize}\r\n\r\n"
            ),
        );
        assert_eq!(code, 413);

        // Corrupted payload byte -> 400 AND sink file MUST be erased (0 bytes)
        let mut corrupt_pak = valid_pak.clone();
        corrupt_pak[PAK_HEADER_SIZE + 512] ^= 0xFF;
        let mut raw_bad = format!(
            "POST /api/v1/ota/pak HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n",
            corrupt_pak.len()
        )
        .into_bytes();
        raw_bad.extend_from_slice(&corrupt_pak);
        let (code, _, _) = http_req_bytes(endpoints.http_addr, &raw_bad);
        assert_eq!(code, 400);
        assert_eq!(fs::metadata(&ota_sink).unwrap().len(), 0);

        // Valid app-only `.pak` with `Expect: 100-continue` (matching `curl --data-binary @file`):
        // receives `HTTP/1.1 100 Continue` BEFORE body upload, then `200 OK` JSON + SPUB PEB 0!
        {
            let mut s = TcpStream::connect(endpoints.http_addr).unwrap();
            s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            s.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
            let req_head = format!(
                "POST /api/v1/ota/pak HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nExpect: 100-continue\r\nContent-Length: {}\r\n\r\n",
                valid_pak.len()
            );
            s.write_all(req_head.as_bytes()).unwrap();
            s.flush().unwrap();

            let mut cont_buf = [0u8; 25]; // "HTTP/1.1 100 Continue\r\n\r\n"
            s.read_exact(&mut cont_buf).unwrap();
            assert_eq!(&cont_buf, b"HTTP/1.1 100 Continue\r\n\r\n");

            s.write_all(&valid_pak).unwrap();
            s.flush().unwrap();

            let mut resp = Vec::new();
            s.read_to_end(&mut resp).unwrap();
            let split = resp.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
            let head = String::from_utf8(resp[..split].to_vec()).unwrap();
            let ota_json = String::from_utf8(resp[split + 4..].to_vec()).unwrap();
            assert!(head.starts_with("HTTP/1.1 200 OK"), "{head}");
            assert!(ota_json.contains("\"status\":\"staged\""), "{ota_json}");
            assert!(
                ota_json.contains("\"next\":\"POST /api/v1/reboot\""),
                "{ota_json}"
            );
        }

        let staged = fs::read(&ota_sink).unwrap();
        let info = UpgradeInfo::from_bytes(&staged).unwrap();
        assert_eq!(info.entries.len(), 1);
        assert_eq!(info.entries[0].name, "app");
        assert_eq!(info.entries[0].start, MTD9_PAYLOAD_FLASH_BASE);
        let off = MTD9_PAYLOAD_OFFSET as usize;
        assert_eq!(&staged[off..off + app_ubi.len()], app_ubi.as_slice());

        // 5. POST /api/v1/reboot -> 200 OK {"status":"rebooting"} -> clean shutdown -> mock reboot hook fires!
        let (code, _, _) = http_req(
            endpoints.http_addr,
            "POST /api/v1/reboot HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 401);

        let (code, _, body) = http_req(
            endpoints.http_addr,
            &format!(
                "POST /api/v1/reboot HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert_eq!(
            String::from_utf8(body).unwrap(),
            "{\"status\":\"rebooting\"}"
        );

        daemon_thread.join().unwrap().unwrap();
        assert!(reboot_called.load(Ordering::SeqCst));
    }

    #[test]
    fn e2e_live_reboot_tears_down_hdal_and_ir_before_calling_reboot_hook() {
        let board = MockBoardDir::create("e2e-live-reboot", "nvt_sen_imx415").unwrap();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let reboot_verified = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let mock_check = mock.clone();
        let pwm_path = board
            .board_paths()
            .sys_root
            .join(format!("class/pwm/pwmchip0/pwm{IR_LED_PWM_CHANNEL}/enable"));
        let gpio34_path = board.board_paths().sys_root.join("class/gpio/gpio34/value");
        let wdt_path = board.board_paths().watchdog_dev.clone();
        let reboot_verified_hook = Arc::clone(&reboot_verified);

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: None,
            hdal_lib: None,
            direct_ioctl: false,
            ntp_server: None,
            isp_cfg_dir: PathBuf::from("/usr"),
            ir_mode: IrModeArg::Night,
            ir_led_percent: 80,
            no_audio: false,
            watchdog: true,
            recovery_on_hdal_error: false,
            ota_mtd9_device: None,
            allow_unauthenticated_admin: true,
            mock_ptz: false,
            dry_run_mock: true,
            npu_model: None,
            npu_model_url: None,
            npu_fps_tenths: crate::cli::DEFAULT_NPU_FPS_TENTHS,
            onvif_enabled: true,
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            conf_path: board.conf_path(),
            auth_env_path: board.auth_env_path(),
            smoke_candidates: Vec::new(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            reboot_hook: Some(Arc::new(move || {
                // Verify ALL hardware teardown has already completed BEFORE reboot fires!
                assert_eq!(mock_check.unreleased_blocks(), 0);
                assert_eq!(mock_check.active_mmap_count(), 0);
                assert!(mock_check.ops().contains(&MockOp::CommonUninit));
                assert_eq!(fs::read_to_string(&pwm_path).unwrap(), "0");
                assert_eq!(fs::read_to_string(&gpio34_path).unwrap(), "0");
                assert!(fs::read_to_string(&wdt_path).unwrap().ends_with('V'));
                reboot_verified_hook.store(true, Ordering::SeqCst);
            })),
            ..DaemonRuntime::default()
        };

        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock, &args, &runtime, shutdown, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(board.pwm_attr("enable"), "1");

        let (code, _, body) = http_req(
            endpoints.http_addr,
            "POST /api/v1/reboot HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        assert_eq!(
            String::from_utf8(body).unwrap(),
            "{\"status\":\"rebooting\"}"
        );

        daemon_thread.join().unwrap().unwrap();
        assert!(reboot_verified.load(Ordering::SeqCst));
    }

    #[test]
    fn monotonic_timestamp_all_zero_raw_is_strictly_increasing_and_nonzero() {
        let epoch = Instant::now();
        let mut ts = MonotonicTimestamp::new(epoch, None);

        // Even at elapsed == 0 and bursty sub-ms deltas, emitted timestamps are
        // never 0 and always strictly advance by at least MIN_MONOTONIC_STEP_US.
        let t0 = ts.next_at(0, 0);
        let t1 = ts.next_at(0, 200);
        let t2 = ts.next_at(0, 40_000);
        let t3 = ts.next_at(0, 80_000);

        assert_eq!(t0, MIN_MONOTONIC_STEP_US);
        assert_eq!(t1, 2 * MIN_MONOTONIC_STEP_US);
        assert_eq!(t2, 40_000);
        assert_eq!(t3, 80_000);
        assert!(t0 > 0 && t1 > t0 && t2 > t1 && t3 > t2);

        // Exercise the live `Instant::elapsed()` path as well.
        let mut live = MonotonicTimestamp::new(Instant::now(), None);
        let a = live.next(0);
        let b = live.next(0);
        let c = live.next(0);
        assert!(a >= MIN_MONOTONIC_STEP_US);
        assert!(b >= a + MIN_MONOTONIC_STEP_US);
        assert!(c >= b + MIN_MONOTONIC_STEP_US);
    }

    #[test]
    fn monotonic_timestamp_stuck_or_backwards_raw_latches_to_monotonic_fallback() {
        let epoch = Instant::now();
        let mut ts = MonotonicTimestamp::new(epoch, None);

        // Valid strictly increasing hardware timestamps pass through verbatim.
        assert_eq!(ts.next_at(1_000_000, 10_000), 1_000_000);
        assert_eq!(ts.next_at(1_040_000, 50_000), 1_040_000);

        // Stuck raw timestamp (equal to previous) switches permanently to
        // wall-clock fallback without jumping backwards.
        let t_stuck = ts.next_at(1_040_000, 90_000);
        assert_eq!(t_stuck, 1_041_000);

        // Subsequent frames keep advancing at real wall-clock pace (+40 ms)
        // even if raw_us jumps backwards or later resumes a different sequence.
        let t_back = ts.next_at(500_000, 130_000);
        assert_eq!(t_back, 1_081_000);
        let t_resumed = ts.next_at(9_999_999, 170_000);
        assert_eq!(t_resumed, 1_121_000);
        assert!(t_stuck > 1_040_000 && t_back > t_stuck && t_resumed > t_back);
    }

    #[test]
    fn monotonic_timestamp_valid_increasing_raw_preserved_verbatim() {
        let epoch = Instant::now();
        let mut ts = MonotonicTimestamp::new(epoch, None);

        for i in 1..=5u64 {
            let raw = i * 40_000;
            // Even when wall-clock elapsed differs from raw_us, valid strictly
            // increasing hardware timestamps are preserved verbatim.
            assert_eq!(ts.next_at(raw, i * 1_000), raw);
        }
    }

    #[test]
    fn monotonic_timestamp_shared_epoch_aligns_video_and_audio_on_fallback() {
        let epoch = Instant::now();
        let latch = Arc::new(AtomicBool::new(false));
        let mut video = MonotonicTimestamp::new(epoch, Some(Arc::clone(&latch)));
        let mut audio = MonotonicTimestamp::new_fixed_step(
            epoch,
            AUDIO_FRAME_STEP_US,
            Some(Arc::clone(&latch)),
        );

        // Video sees raw_us == 0 and trips the shared wall-clock latch.
        assert_eq!(video.next_at(0, 40_000), 40_000);
        assert!(latch.load(Ordering::Acquire));

        // Even when audio receives a non-zero HDAL uptime timestamp (e.g. 99 s),
        // the shared latch forces audio onto the SAME `pipeline_epoch`, advancing
        // by exact sample-clock 64_000 us (= 1024 samples @ 16 kHz) regardless of jitter!
        assert_eq!(audio.next_at(99_000_000, 64_000), 64_000);
        assert_eq!(video.next_at(0, 80_000), 80_000);
        assert_eq!(audio.next_at(99_064_000, 125_500), 128_000);
        assert_eq!(audio.next_at(99_128_000, 199_900), 192_000);

        // Mid-stream switch from valid raw_us advances by exact +64_000 us too.
        let mut audio_mid = MonotonicTimestamp::new_fixed_step(epoch, AUDIO_FRAME_STEP_US, None);
        assert_eq!(audio_mid.next_at(500_000, 10_000), 500_000);
        assert_eq!(audio_mid.next_at(500_000, 75_000), 564_000);
        assert_eq!(audio_mid.next_at(500_000, 130_000), 628_000);
    }

    #[test]
    fn stream_stall_tracker_detects_stall_and_auto_recovers() {
        let t0 = Instant::now();
        let mut tracker = StreamStallTracker::new(20, Duration::from_secs(10));

        // 19 timeouts over 10+ s is not enough.
        for i in 0..19u64 {
            assert!(!tracker.on_timeout(t0 + Duration::from_millis(i * 600)));
        }
        assert!(!tracker.stalled);

        // 20th timeout past 10 s triggers stall transition once.
        assert!(tracker.on_timeout(t0 + Duration::from_secs(11)));
        assert!(tracker.stalled);
        // Subsequent timeouts stay stalled without re-firing transition.
        assert!(!tracker.on_timeout(t0 + Duration::from_secs(12)));

        // Receiving a frame clears stall and reports recovery.
        assert!(tracker.on_frame());
        assert!(!tracker.stalled);
        assert!(!tracker.on_frame());
    }

    #[test]
    fn e2e_fixed_camera_returns_501_for_ptz_zoom_light_and_advertises_false_capabilities() {
        let board = MockBoardDir::create("e2e-fixed-caps", "nvt_sen_imx415").unwrap();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            dry_run_mock: true,
            ..CliArgs::default()
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            capabilities: BoardCapabilities::none(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            ..DaemonRuntime::default()
        };

        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

        let (code, _, body) = http_req(
            endpoints.http_addr,
            "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        let health = String::from_utf8(body).unwrap();
        assert!(
            health.contains("\"capabilities\":{\"ptz\":false,\"zoom\":false,\"light\":false}"),
            "{health}"
        );

        for ep in ["/api/v1/ptz", "/api/v1/zoom", "/api/v1/light"] {
            // Unauthenticated -> 401
            let (code, _, _) = http_req(
                endpoints.http_addr,
                &format!("GET {ep} HTTP/1.1\r\nHost: localhost\r\n\r\n"),
            );
            assert_eq!(code, 401, "expected 401 for unauth GET {ep}");

            // Authenticated GET -> 501
            let (code, _, body) = http_req(
                endpoints.http_addr,
                &format!(
                    "GET {ep} HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
                ),
            );
            assert_eq!(code, 501, "expected 501 for GET {ep}");
            assert_eq!(
                String::from_utf8(body).unwrap(),
                "{\"error\":\"not supported on this hardware\"}"
            );

            // Authenticated POST -> 501
            let (code, _, body) = http_req(
                endpoints.http_addr,
                &format!(
                    "POST {ep} HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: 2\r\n\r\n{{}}"
                ),
            );
            assert_eq!(code, 501, "expected 501 for POST {ep}");
            assert_eq!(
                String::from_utf8(body).unwrap(),
                "{\"error\":\"not supported on this hardware\"}"
            );
        }

        shutdown.store(true, Ordering::SeqCst);
        daemon_thread.join().unwrap().unwrap();
    }

    #[test]
    fn e2e_ptz_zoom_and_light_endpoints_auth_control_and_shutdown_off() {
        let board = MockBoardDir::create("e2e-ptz-caps", "nvt_sen_imx415").unwrap();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let caps = BoardCapabilities::mock_all();
        let spotlight_check = Arc::clone(caps.spotlight.as_ref().unwrap());

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            mock_ptz: true,
            dry_run_mock: true,
            ..CliArgs::default()
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            capabilities: caps,
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            ..DaemonRuntime::default()
        };

        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let addr = endpoints.http_addr;
        let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

        // /healthz advertises all 3 capabilities = true
        let (code, _, body) = http_req(addr, "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        let health = String::from_utf8(body).unwrap();
        assert!(
            health.contains("\"capabilities\":{\"ptz\":true,\"zoom\":true,\"light\":true}"),
            "{health}"
        );

        // PTZ: unauth -> 401, GET -> 200, goto -> 200, move -> 200, stop -> 200, home -> 200, bad -> 400
        let (code, _, _) = http_req(addr, "POST /api/v1/ptz HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 401);

        let (code, _, body) = http_req(
            addr,
            &format!(
                "GET /api/v1/ptz HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        let ptz_get = String::from_utf8(body).unwrap();
        assert!(ptz_get.contains("\"supported\":true"), "{ptz_get}");
        assert!(ptz_get.contains("\"pan_max\":3600"), "{ptz_get}");
        assert!(ptz_get.contains("\"tilt_min\":15"), "{ptz_get}");
        assert!(ptz_get.contains("\"tilt_max\":900"), "{ptz_get}");

        let post_json = |path: &str, payload: &str| {
            http_req(
                addr,
                &format!(
                    "POST {path} HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{payload}",
                    payload.len()
                ),
            )
        };

        let (code, _, body) = post_json(
            "/api/v1/ptz",
            r#"{"action":"goto","pan":1200,"tilt":300,"speed":40}"#,
        );
        assert_eq!(code, 200);
        let txt = String::from_utf8(body).unwrap();
        assert!(txt.contains("\"pan\":1200,\"tilt\":300"), "{txt}");

        let (code, _, body) = post_json(
            "/api/v1/ptz",
            r#"{"action":"move","pan_dir":"left","tilt_dir":"up","speed":20}"#,
        );
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"busy\":true"));

        let (code, _, body) = post_json("/api/v1/ptz", r#"{"action":"stop"}"#);
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"busy\":false"));

        let (code, _, body) = post_json("/api/v1/ptz", r#"{"action":"home"}"#);
        assert_eq!(code, 200);
        let txt = String::from_utf8(body).unwrap();
        assert!(txt.contains("\"pan\":1800,\"tilt\":450"), "{txt}");

        let (code, _, _) = post_json(
            "/api/v1/ptz",
            r#"{"action":"goto","pan":10,"tilt":10,"speed":65}"#,
        );
        assert_eq!(code, 400);

        // Zoom/AF: GET -> 200, zoom_to -> 200, zoom_step -> 200, focus_to -> 200, autofocus -> 200, stop -> 200, bad -> 400
        let (code, _, body) = http_req(
            addr,
            &format!(
                "GET /api/v1/zoom HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(body)
                .unwrap()
                .contains("\"supported\":true")
        );

        let (code, _, body) = post_json("/api/v1/zoom", r#"{"action":"zoom_to","pos":400}"#);
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"zoom\":400"));

        let (code, _, body) = post_json("/api/v1/zoom", r#"{"action":"zoom_step","delta":50}"#);
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"zoom\":450"));

        let (code, _, body) = post_json("/api/v1/zoom", r#"{"action":"focus_to","pos":1000}"#);
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"focus\":1000"));

        let (code, _, _) = post_json("/api/v1/zoom", r#"{"action":"autofocus"}"#);
        assert_eq!(code, 200);

        let (code, _, _) = post_json("/api/v1/zoom", r#"{"action":"stop"}"#);
        assert_eq!(code, 200);

        let (code, _, _) = post_json("/api/v1/zoom", r#"{"action":"bogus"}"#);
        assert_eq!(code, 400);

        // Light: GET -> 200, POST 75 -> 200, POST 101 -> 400, leaves light ON before shutdown
        let (code, _, body) = http_req(
            addr,
            &format!(
                "GET /api/v1/light HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"percent\":0"));

        let (code, _, body) = post_json("/api/v1/light", r#"{"percent":75}"#);
        assert_eq!(code, 200);
        let txt = String::from_utf8(body).unwrap();
        assert!(txt.contains("\"enabled\":true,\"percent\":75"), "{txt}");

        let (code, _, _) = post_json("/api/v1/light", r#"{"percent":101}"#);
        assert_eq!(code, 400);

        // Shutdown MUST turn spotlight off!
        assert!(spotlight_check.lock().unwrap().status().enabled);
        shutdown.store(true, Ordering::SeqCst);
        daemon_thread.join().unwrap().unwrap();
        let final_light = spotlight_check.lock().unwrap().status();
        assert!(!final_light.enabled, "spotlight must be off after shutdown");
        assert_eq!(final_light.percent, 0);
    }

    #[test]
    fn e2e_auth_rotation_and_motion_config_persistence() {
        let board = MockBoardDir::create("e2e-auth-motion", "nvt_sen_imx415").unwrap();
        let conf_path = board.conf_path();
        let auth_env_path = board.auth_env_path();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            dry_run_mock: true,
            ..CliArgs::default()
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            conf_path: conf_path.clone(),
            auth_env_path: auth_env_path.clone(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            ..DaemonRuntime::default()
        };

        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let addr = endpoints.http_addr;
        // "admin:testpass" -> base64 "YWRtaW46dGVzdHBhc3M="
        let old_auth = "Basic YWRtaW46dGVzdHBhc3M=";
        // "admin:newpass" -> base64 "YWRtaW46bmV3cGFzcw=="
        let new_auth = "Basic YWRtaW46bmV3cGFzcw==";

        // 1. GET /api/v1/motion/config returns defaults; POST updates live & persists to conf_path.
        let (code, _, body) = http_req(
            addr,
            &format!(
                "GET /api/v1/motion/config HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert_eq!(
            String::from_utf8(body).unwrap(),
            "{\"block_threshold\":15,\"min_active_blocks\":2,\"cooldown_ms\":5000}"
        );

        let mc_body = r#"{"block_threshold":30,"min_active_blocks":5,"cooldown_ms":9000}"#;
        let (code, _, body) = http_req(
            addr,
            &format!(
                "POST /api/v1/motion/config HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\nContent-Length: {}\r\n\r\n{mc_body}",
                mc_body.len()
            ),
        );
        assert_eq!(code, 200);
        assert_eq!(
            String::from_utf8(body).unwrap(),
            "{\"block_threshold\":30,\"min_active_blocks\":5,\"cooldown_ms\":9000}"
        );
        let persisted_cfg = PersistedConfig::load_or_default(&conf_path).unwrap();
        assert_eq!(persisted_cfg.motion_block_threshold, Some(30));
        assert_eq!(persisted_cfg.motion_min_active_blocks, Some(5));
        assert_eq!(persisted_cfg.motion_cooldown_ms, Some(9000));

        // 2. POST /api/v1/auth rotates password atomically to auth.env AND swaps live HTTP BasicAuth!
        let auth_body = r#"{"pass":"newpass"}"#;
        let (code, _, body) = http_req(
            addr,
            &format!(
                "POST /api/v1/auth HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\nContent-Length: {}\r\n\r\n{auth_body}",
                auth_body.len()
            ),
        );
        assert_eq!(code, 200);
        assert_eq!(
            String::from_utf8(body).unwrap(),
            "{\"status\":\"updated\",\"user\":\"admin\"}"
        );
        let auth_env = fs::read_to_string(&auth_env_path).unwrap();
        assert_eq!(auth_env, "ARGUS_RL_USER='admin'\nARGUS_RL_PASS='newpass'\n");

        // Old password MUST now fail with 401; new password MUST succeed with 200!
        let (code, _, _) = http_req(
            addr,
            &format!(
                "GET /api/v1/motion/config HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\n\r\n"
            ),
        );
        assert_eq!(code, 401);
        let (code, _, body) = http_req(
            addr,
            &format!(
                "GET /api/v1/motion/config HTTP/1.1\r\nHost: localhost\r\nAuthorization: {new_auth}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(body)
                .unwrap()
                .contains("\"block_threshold\":30")
        );

        shutdown.store(true, Ordering::SeqCst);
        daemon_thread.join().unwrap().unwrap();
    }

    #[test]
    fn e2e_image_video_masks_thermal_and_reset_button_factory_wipe() {
        let board = MockBoardDir::create("e2e-wave2", "nvt_sen_imx415").unwrap();
        let conf_path = board.conf_path();
        let auth_env_path = board.auth_env_path();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let reboot_triggered = Arc::new(AtomicBool::new(false));
        let reboot_hook_flag = Arc::clone(&reboot_triggered);
        let (ready_tx, ready_rx) = mpsc::channel();

        // Pre-seed auth.env so we can verify GPIO 49 factory reset wipes BOTH conf & auth.env.
        write_auth_env_atomic(&auth_env_path, "admin", "testpass").unwrap();
        assert!(auth_env_path.exists());

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            dry_run_mock: true,
            ..CliArgs::default()
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            conf_path: conf_path.clone(),
            auth_env_path: auth_env_path.clone(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(25),
            motion_poll_interval: Duration::from_millis(20),
            watchdog_pet_interval: Duration::from_millis(50),
            reset_hold_duration: Duration::from_millis(60),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            reboot_hook: Some(Arc::new(move || {
                reboot_hook_flag.store(true, Ordering::SeqCst);
            })),
            ..DaemonRuntime::default()
        };

        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let addr = endpoints.http_addr;
        let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

        // 1. Thermal + RTCP SR metrics exposed in /healthz and /metrics.
        let (code, _, body) = http_req(addr, "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        let health = String::from_utf8(body).unwrap();
        assert!(health.contains("\"soc_temp_celsius\":48.0"), "{health}");

        let (code, _, body) = http_req(addr, "GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        let prom = String::from_utf8(body).unwrap();
        assert!(prom.contains("argus_rl_soc_temp_celsius 48.0\n"), "{prom}");
        assert!(prom.contains("argus_rl_rtcp_sr_sent_total "), "{prom}");

        let post_json = |path: &str, payload: &str| {
            http_req(
                addr,
                &format!(
                    "POST {path} HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{payload}",
                    payload.len()
                ),
            )
        };

        // 2. GET/POST /api/v1/image updates ISP controls & persists to argus-rl.conf.
        let (code, _, body) = post_json(
            "/api/v1/image",
            r#"{"brightness":125,"mirror":true,"anti_flicker":"60hz","ev":20,"wdr_enable":true,"wdr_strength":64}"#,
        );
        assert_eq!(code, 200);
        let img_txt = String::from_utf8(body).unwrap();
        assert!(img_txt.contains("\"brightness\":125"), "{img_txt}");
        assert!(img_txt.contains("\"mirror\":true"), "{img_txt}");
        assert!(img_txt.contains("\"anti_flicker\":\"60hz\""), "{img_txt}");
        assert!(img_txt.contains("\"wdr_strength\":64"), "{img_txt}");

        // 3. GET/POST /api/v1/video reconfigures main & sub live and persists.
        let (code, _, body) = post_json(
            "/api/v1/video",
            r#"{"stream":"main","bitrate_bps":5000000,"gop":75,"fps":20,"rc_mode":"vbr"}"#,
        );
        assert_eq!(code, 200);
        let vid_txt = String::from_utf8(body).unwrap();
        assert!(vid_txt.contains("\"bitrate_bps\":5000000"), "{vid_txt}");
        assert!(vid_txt.contains("\"rc_mode\":\"vbr\""), "{vid_txt}");

        let (code, _, body) = post_json(
            "/api/v1/video",
            r#"{"stream":"sub","bitrate_bps":512000,"fps":10}"#,
        );
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"fps\":10"));

        // 4. GET/POST/DELETE /api/v1/mask sets regions 0 & 2, deletes region 0, persists.
        let (code, _, body) = post_json(
            "/api/v1/mask",
            r#"{"region":0,"x":100,"y":100,"width":300,"height":200,"color_rgb":0,"alpha":255}"#,
        );
        assert_eq!(code, 200);
        assert!(String::from_utf8(body).unwrap().contains("\"region\":0"));

        let (code, _, body) = post_json(
            "/api/v1/mask",
            r#"{"region":2,"x":500,"y":400,"width":200,"height":150}"#,
        );
        assert_eq!(code, 200);
        let masks_txt = String::from_utf8(body).unwrap();
        assert!(masks_txt.contains("\"region\":0") && masks_txt.contains("\"region\":2"));

        let (code, _, body) = http_req(
            addr,
            &format!(
                "DELETE /api/v1/mask/0 HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        let masks_after = String::from_utf8(body).unwrap();
        assert!(!masks_after.contains("\"region\":0"));
        assert!(masks_after.contains("\"region\":2"));

        // Verify persisted conf holds image, video, and mask 2 before factory reset!
        let saved = PersistedConfig::load_or_default(&conf_path).unwrap();
        assert_eq!(saved.image_brightness, Some(125));
        assert_eq!(saved.main_bitrate_bps, Some(5_000_000));
        assert!(saved.masks[0].is_none());
        assert!(saved.masks[2].is_some());

        // 5. Hold GPIO 49 active-low ("0") >= 60 ms -> triggers factory_reset_wipe + clean reboot!
        fs::write(
            board
                .board_paths()
                .sys_root
                .join(format!("class/gpio/gpio{RESET_BUTTON_GPIO}/value")),
            "0",
        )
        .unwrap();

        daemon_thread.join().unwrap().unwrap();
        assert!(
            reboot_triggered.load(Ordering::SeqCst),
            "reset button hold must trigger reboot hook"
        );
        assert!(!conf_path.exists(), "factory reset must wipe argus-rl.conf");
        assert!(!auth_env_path.exists(), "factory reset must wipe auth.env");
    }

    #[test]
    fn e2e_npu_upload_infer_metrics_unload_and_clean_teardown() {
        let board = MockBoardDir::create("e2e-npu-v060", "nvt_sen_imx415").unwrap();
        let mock = MockBackend::with_synthetic_dual_stream(4);
        let shutdown = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = mpsc::channel();

        let args = CliArgs {
            rtsp_bind: "127.0.0.1:0".parse().unwrap(),
            http_bind: "127.0.0.1:0".parse().unwrap(),
            auth_user: "admin".to_owned(),
            auth_pass: Some("testpass".to_owned()),
            npu_fps_tenths: 100, // 10.0 fps for fast test inference
            dry_run_mock: true,
            ..CliArgs::default()
        };
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            conf_path: board.conf_path(),
            auth_env_path: board.auth_env_path(),
            pull_timeout_ms: 50,
            ir_poll_interval: Duration::from_millis(50),
            motion_poll_interval: Duration::from_millis(50),
            watchdog_pet_interval: Duration::from_millis(50),
            fast_ir_delays: true,
            mock_ircut_pulse: Duration::from_millis(1),
            ..DaemonRuntime::default()
        };

        let mock_run = mock.clone();
        let shutdown_run = Arc::clone(&shutdown);
        let daemon_thread = std::thread::spawn(move || {
            run_mock_isp_daemon(mock_run, &args, &runtime, shutdown_run, None, move |ep| {
                let _ = ready_tx.send(ep);
            })
        });

        let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        let addr = endpoints.http_addr;
        let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

        // 1. Default idle state: zero OUT_5, loaded=false, metric=0.
        let (code, _, body) = http_req(
            addr,
            &format!(
                "GET /api/v1/npu/detections HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(body)
                .unwrap()
                .contains("\"loaded\":false"),
            "expected unloaded default"
        );
        let (code, _, prom_bytes) =
            http_req(addr, "GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        let prom = String::from_utf8(prom_bytes).unwrap();
        assert!(prom.contains("argus_rl_npu_loaded 0\n"), "{prom}");
        assert!(prom.contains("argus_rl_npu_inferences_total 0\n"), "{prom}");

        // 2. Auth enforcement & invalid `.nvtm` rejection -> 401 / 400.
        let (code, _, _) = http_req(
            addr,
            "POST /api/v1/npu/model HTTP/1.1\r\nHost: localhost\r\nContent-Length: 4\r\n\r\nNOPE",
        );
        assert_eq!(code, 401);

        let (code, _, _) = http_req(
            addr,
            &format!(
                "POST /api/v1/npu/model HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: 8\r\n\r\nBADMAGIC"
            ),
        );
        assert_eq!(code, 400);

        // 3. Valid `.nvtm` upload with Expect: 100-continue -> 100 Continue + 200 loaded=true.
        let nvtm = crate::npu_runner::tests::build_synthetic_nvtm();
        {
            let mut s = TcpStream::connect(addr).unwrap();
            s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            s.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
            let req_head = format!(
                "POST /api/v1/npu/model HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nExpect: 100-continue\r\nContent-Length: {}\r\n\r\n",
                nvtm.len()
            );
            s.write_all(req_head.as_bytes()).unwrap();
            s.flush().unwrap();

            let mut cont = [0u8; 25];
            s.read_exact(&mut cont).unwrap();
            assert_eq!(&cont, b"HTTP/1.1 100 Continue\r\n\r\n");

            s.write_all(&nvtm).unwrap();
            s.flush().unwrap();
            let mut resp = Vec::new();
            s.read_to_end(&mut resp).unwrap();
            let split = resp.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
            let head = String::from_utf8(resp[..split].to_vec()).unwrap();
            let json = String::from_utf8(resp[split + 4..].to_vec()).unwrap();
            assert!(head.starts_with("HTTP/1.1 200 OK"), "{head}");
            assert!(json.contains("\"loaded\":true"), "{json}");
            assert!(json.contains("\"input_w\":32"), "{json}");
            assert!(json.contains("\"arena_bytes\":131072"), "{json}");
        }

        // 4. Push synthetic 640x360 NV12 frame onto OUT_5 and verify worker infers + updates metrics.
        let out5_path_id = hd_path_id(nvt_hdal::sys::HD_DAL_VIDEOPROC_BASE, 0, 0, 5);
        let nv12 = vec![128u8; (SUB_WIDTH * SUB_HEIGHT * 3 / 2) as usize];
        mock.enqueue_synthetic_nv12(out5_path_id, SUB_WIDTH, SUB_HEIGHT, 1_000_000, &nv12);

        let deadline = Instant::now() + Duration::from_secs(3);
        let mut det_json = String::new();
        while Instant::now() < deadline {
            let (code, _, body) = http_req(
                addr,
                &format!(
                    "GET /api/v1/npu/detections HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
                ),
            );
            assert_eq!(code, 200);
            det_json = String::from_utf8(body).unwrap();
            if !det_json.contains("\"frame_ts_ms\":0") {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(det_json.contains("\"loaded\":true"), "{det_json}");
        assert!(!det_json.contains("\"frame_ts_ms\":0"), "{det_json}");

        let (code, _, prom_bytes) =
            http_req(addr, "GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        let prom = String::from_utf8(prom_bytes).unwrap();
        assert!(prom.contains("argus_rl_npu_loaded 1\n"), "{prom}");
        assert!(
            !prom.contains("argus_rl_npu_inferences_total 0\n"),
            "expected >= 1 inference: {prom}"
        );

        // 5. Unload model -> 200 loaded=false, metric=0, OUT_5 stopped & closed.
        let (code, _, body) = http_req(
            addr,
            &format!(
                "DELETE /api/v1/npu/model HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert_eq!(String::from_utf8(body).unwrap(), "{\"loaded\":false}");

        let (code, _, prom_bytes) =
            http_req(addr, "GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        let prom = String::from_utf8(prom_bytes).unwrap();
        assert!(prom.contains("argus_rl_npu_loaded 0\n"), "{prom}");

        shutdown.store(true, Ordering::SeqCst);
        daemon_thread.join().unwrap().unwrap();

        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
        let ops = mock.ops();
        let stop_out5 = ops
            .iter()
            .position(|op| *op == MockOp::VideoprocStop(out5_path_id))
            .expect("OUT_5 stop");
        let close_out5 = ops
            .iter()
            .position(|op| *op == MockOp::VideoprocClose(out5_path_id))
            .expect("OUT_5 close");
        let uninit_proc = ops
            .iter()
            .position(|op| *op == MockOp::VideoprocUninit)
            .expect("VideoprocUninit");
        assert!(stop_out5 < close_out5 && close_out5 < uninit_proc);
    }

    #[test]
    fn e2e_va_focus_stats_af_sweep_and_onvif_profile_s() {
        // Part A: Fixed camera -> VA focus stats work, AF sweep returns 501, ONVIF Device+Media work, PTZ returns ActionNotSupported.
        {
            let board = MockBoardDir::create("e2e-onvif-fixed", "nvt_sen_imx415").unwrap();
            let mock = MockBackend::with_synthetic_dual_stream(4);
            let mock_isp = Arc::new(MockIspControl::default());
            let mut va = nvt_board::IsptVaData::zeroed(0);
            va.g1_h[27] = 1000;
            mock_isp.set_va_data(va);

            let shutdown = Arc::new(AtomicBool::new(false));
            let (ready_tx, ready_rx) = mpsc::channel();
            let args = CliArgs {
                rtsp_bind: "127.0.0.1:0".parse().unwrap(),
                http_bind: "127.0.0.1:0".parse().unwrap(),
                auth_user: "admin".to_owned(),
                auth_pass: Some("testpass".to_owned()),
                dry_run_mock: true,
                ..CliArgs::default()
            };
            let runtime = DaemonRuntime {
                board_paths: board.board_paths().clone(),
                diag_paths: board.diag_paths().clone(),
                conf_path: board.conf_path(),
                auth_env_path: board.auth_env_path(),
                capabilities: BoardCapabilities::none(),
                pull_timeout_ms: 50,
                ir_poll_interval: Duration::from_millis(50),
                motion_poll_interval: Duration::from_millis(50),
                watchdog_pet_interval: Duration::from_millis(50),
                fast_ir_delays: true,
                mock_ircut_pulse: Duration::from_millis(1),
                ..DaemonRuntime::default()
            };
            let shutdown_run = Arc::clone(&shutdown);
            let daemon_thread = std::thread::spawn(move || {
                run_mock_isp_daemon_with_isp(
                    mock,
                    mock_isp,
                    &args,
                    &runtime,
                    shutdown_run,
                    None,
                    move |ep| {
                        let _ = ready_tx.send(ep);
                    },
                )
            });

            let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
            let addr = endpoints.http_addr;
            let auth_hdr = "Basic YWRtaW46dGVzdHBhc3M=";

            // VA focus stats work on fixed camera
            let (code, _, body) = http_req(
                addr,
                &format!(
                    "GET /api/v1/focus/stats HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
                ),
            );
            assert_eq!(code, 200);
            let stats = String::from_utf8(body).unwrap();
            assert!(stats.contains("\"weighted_score\":4000"), "{stats}");
            assert!(stats.contains("\"total_score\":1000"), "{stats}");
            assert!(stats.contains("\"peak_cell\":1000"), "{stats}");
            assert!(stats.contains("\"af_state\":\"idle\""), "{stats}");

            // AF sweep returns 501 on fixed camera
            let (code, _, _) = http_req(
                addr,
                &format!(
                    "POST /api/v1/af/sweep HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: 0\r\n\r\n"
                ),
            );
            assert_eq!(code, 501);

            let soap_post = |path: &str, auth: Option<&str>, xml: &str| {
                let auth_line = auth
                    .map(|a| format!("Authorization: {a}\r\n"))
                    .unwrap_or_default();
                http_req(
                    addr,
                    &format!(
                        "POST {path} HTTP/1.1\r\nHost: 127.0.0.1:8080\r\nContent-Type: application/soap+xml; charset=utf-8\r\n{auth_line}Content-Length: {}\r\n\r\n{xml}",
                        xml.len()
                    ),
                )
            };

            // ONVIF GetSystemDateAndTime works UNAUTHENTICATED
            let dt_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><tds:GetSystemDateAndTime xmlns:tds="http://www.onvif.org/ver10/device/wsdl"/></s:Body></s:Envelope>"#;
            let (code, _, body) = soap_post("/onvif/device_service", None, dt_xml);
            assert_eq!(code, 200);
            let dt_resp = String::from_utf8(body).unwrap();
            assert!(
                dt_resp.contains("GetSystemDateAndTimeResponse"),
                "{dt_resp}"
            );

            // ONVIF GetDeviceInformation requires auth (401 without, 200 with Basic)
            let dev_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><tds:GetDeviceInformation xmlns:tds="http://www.onvif.org/ver10/device/wsdl"/></s:Body></s:Envelope>"#;
            let (code, _, _) = soap_post("/onvif/device_service", None, dev_xml);
            assert_eq!(code, 401);
            let (code, _, body) = soap_post("/onvif/device_service", Some(auth_hdr), dev_xml);
            assert_eq!(code, 200);
            let dev_resp = String::from_utf8(body).unwrap();
            assert!(dev_resp.contains("nvt_sen_imx415"), "{dev_resp}");

            // ONVIF Media GetProfiles + GetStreamUri
            let prof_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><trt:GetProfiles xmlns:trt="http://www.onvif.org/ver10/media/wsdl"/></s:Body></s:Envelope>"#;
            let (code, _, body) = soap_post("/onvif/media_service", Some(auth_hdr), prof_xml);
            assert_eq!(code, 200);
            let prof_resp = String::from_utf8(body).unwrap();
            assert!(
                prof_resp.contains("profile_main") && prof_resp.contains("profile_sub"),
                "{prof_resp}"
            );

            let uri_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><trt:GetStreamUri xmlns:trt="http://www.onvif.org/ver10/media/wsdl"><trt:ProfileToken>profile_main</trt:ProfileToken></trt:GetStreamUri></s:Body></s:Envelope>"#;
            let (code, _, body) = soap_post("/onvif/media_service", Some(auth_hdr), uri_xml);
            assert_eq!(code, 200);
            let uri_resp = String::from_utf8(body).unwrap();
            assert!(uri_resp.contains("/main"), "{uri_resp}");

            // ONVIF PTZ on fixed camera returns ActionNotSupported SOAP Fault
            let ptz_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><tptz:GetStatus xmlns:tptz="http://www.onvif.org/ver20/ptz/wsdl"><tptz:ProfileToken>profile_main</tptz:ProfileToken></tptz:GetStatus></s:Body></s:Envelope>"#;
            let (code, _, body) = soap_post("/onvif/ptz_service", Some(auth_hdr), ptz_xml);
            assert_eq!(code, 400);
            assert!(
                String::from_utf8(body)
                    .unwrap()
                    .contains("ActionNotSupported")
            );

            shutdown.store(true, Ordering::SeqCst);
            daemon_thread.join().unwrap().unwrap();
        }

        // Part B: Mock-PTZ/AF camera -> contrast AF sweep converges, ONVIF PTZ works,
        // live auth rotation updates ONVIF creds, and ONVIF SystemReboot flushes 200 before reboot hook.
        {
            let board = MockBoardDir::create("e2e-onvif-ptz", "nvt_sen_imx415").unwrap();
            let mock = MockBackend::with_synthetic_dual_stream(4);
            let mock_isp = Arc::new(MockIspControl::default());
            let mut va = nvt_board::IsptVaData::zeroed(0);
            va.g1_h[27] = 500;
            mock_isp.set_va_data(va);

            let shutdown = Arc::new(AtomicBool::new(false));
            let reboot_called = Arc::new(AtomicBool::new(false));
            let reboot_flag = Arc::clone(&reboot_called);
            let (ready_tx, ready_rx) = mpsc::channel();
            let args = CliArgs {
                rtsp_bind: "127.0.0.1:0".parse().unwrap(),
                http_bind: "127.0.0.1:0".parse().unwrap(),
                auth_user: "admin".to_owned(),
                auth_pass: Some("testpass".to_owned()),
                mock_ptz: true,
                dry_run_mock: true,
                ..CliArgs::default()
            };
            let runtime = DaemonRuntime {
                board_paths: board.board_paths().clone(),
                diag_paths: board.diag_paths().clone(),
                conf_path: board.conf_path(),
                auth_env_path: board.auth_env_path(),
                capabilities: BoardCapabilities::mock_all(),
                contrast_af_cfg: ContrastAfConfig {
                    settle_delay: Duration::ZERO,
                    ..ContrastAfConfig::default()
                },
                pull_timeout_ms: 50,
                ir_poll_interval: Duration::from_millis(50),
                motion_poll_interval: Duration::from_millis(50),
                watchdog_pet_interval: Duration::from_millis(50),
                fast_ir_delays: true,
                mock_ircut_pulse: Duration::from_millis(1),
                reboot_hook: Some(Arc::new(move || {
                    reboot_flag.store(true, Ordering::SeqCst);
                })),
                ..DaemonRuntime::default()
            };
            let shutdown_run = Arc::clone(&shutdown);
            let daemon_thread = std::thread::spawn(move || {
                run_mock_isp_daemon_with_isp(
                    mock,
                    mock_isp,
                    &args,
                    &runtime,
                    shutdown_run,
                    None,
                    move |ep| {
                        let _ = ready_tx.send(ep);
                    },
                )
            });

            let endpoints = ready_rx.recv_timeout(Duration::from_secs(5)).unwrap();
            let addr = endpoints.http_addr;
            let old_auth = "Basic YWRtaW46dGVzdHBhc3M=";
            let new_auth = "Basic YWRtaW46bmV3cGFzcw==";

            // Contrast-AF sweep converges cleanly
            let (code, _, body) = http_req(
                addr,
                &format!(
                    "POST /api/v1/af/sweep HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\nContent-Length: 0\r\n\r\n"
                ),
            );
            assert_eq!(code, 200);
            let af_json = String::from_utf8(body).unwrap();
            assert!(af_json.contains("\"outcome\":\"converged\""), "{af_json}");

            // Rotate password live and confirm ONVIF follows immediately
            let rot_body = r#"{"pass":"newpass"}"#;
            let (code, _, _) = http_req(
                addr,
                &format!(
                    "POST /api/v1/auth HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\nContent-Length: {}\r\n\r\n{rot_body}",
                    rot_body.len()
                ),
            );
            assert_eq!(code, 200);

            let ptz_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><tptz:GetStatus xmlns:tptz="http://www.onvif.org/ver20/ptz/wsdl"><tptz:ProfileToken>profile_main</tptz:ProfileToken></tptz:GetStatus></s:Body></s:Envelope>"#;
            let (code, _, _) = http_req(
                addr,
                &format!(
                    "POST /onvif/ptz_service HTTP/1.1\r\nHost: localhost\r\nAuthorization: {old_auth}\r\nContent-Length: {}\r\n\r\n{ptz_xml}",
                    ptz_xml.len()
                ),
            );
            assert_eq!(code, 401);
            let (code, _, body) = http_req(
                addr,
                &format!(
                    "POST /onvif/ptz_service HTTP/1.1\r\nHost: localhost\r\nAuthorization: {new_auth}\r\nContent-Length: {}\r\n\r\n{ptz_xml}",
                    ptz_xml.len()
                ),
            );
            assert_eq!(code, 200);
            assert!(
                String::from_utf8(body)
                    .unwrap()
                    .contains("GetStatusResponse")
            );

            // ONVIF SystemReboot returns 200 SOAP response and triggers clean reboot hook
            let reb_xml = r#"<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><tds:SystemReboot xmlns:tds="http://www.onvif.org/ver10/device/wsdl"/></s:Body></s:Envelope>"#;
            let (code, _, body) = http_req(
                addr,
                &format!(
                    "POST /onvif/device_service HTTP/1.1\r\nHost: localhost\r\nAuthorization: {new_auth}\r\nContent-Length: {}\r\n\r\n{reb_xml}",
                    reb_xml.len()
                ),
            );
            assert_eq!(code, 200);
            assert!(
                String::from_utf8(body)
                    .unwrap()
                    .contains("SystemRebootResponse")
            );

            daemon_thread.join().unwrap().unwrap();
            assert!(reboot_called.load(Ordering::SeqCst));
        }
    }
}
