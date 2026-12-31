//! Shared atomic counters, `/proc/self/statm` RSS reader, `/healthz` JSON,
//! `/api/v1/motion` JSON, and Prometheus exposition (`text/plain; version=0.0.4`).

use std::fmt::Write as _;
use std::fs;
use std::sync::atomic::{
    AtomicBool, AtomicI32, AtomicI64, AtomicU8, AtomicU32, AtomicU64, Ordering,
};
use std::time::Instant;

use crate::cli::IrModeArg;

/// Sentinel value indicating no motion event has occurred yet.
const NO_MOTION_EVENT_UPTIME: u64 = u64::MAX;

/// Per-stream atomic telemetry updated directly on the HDAL pull hot path.
#[derive(Debug, Default)]
pub struct StreamCounters {
    pub frames: AtomicU64,
    pub bytes: AtomicU64,
    pub idr: AtomicU64,
    pub stalled: AtomicBool,
}

impl StreamCounters {
    #[inline]
    pub fn record_frame(&self, bytes: u64, is_idr: bool) {
        self.frames.fetch_add(1, Ordering::Relaxed);
        self.bytes.fetch_add(bytes, Ordering::Relaxed);
        if is_idr {
            self.idr.fetch_add(1, Ordering::Relaxed);
        }
        self.stalled.store(false, Ordering::Relaxed);
    }

    #[inline]
    pub fn set_stalled(&self, stalled: bool) {
        self.stalled.store(stalled, Ordering::Relaxed);
    }

    #[inline]
    pub fn is_stalled(&self) -> bool {
        self.stalled.load(Ordering::Relaxed)
    }
}

/// Optional hardware capabilities advertised in `/healthz` for auto-discovery.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HardwareCapabilities {
    pub ptz: bool,
    pub zoom: bool,
    pub light: bool,
}

/// Shared daemon state read by HTTP `/healthz`, `/metrics`, `/api/v1/ir`, and `/api/v1/motion`.
#[derive(Debug)]
pub struct DaemonMetrics {
    start_time: Instant,
    sensor_name: String,
    degraded_error: Option<String>,
    capabilities: HardwareCapabilities,
    pub main: StreamCounters,
    pub sub: StreamCounters,
    pub audio_frames: AtomicU64,
    pub audio_bytes: AtomicU64,
    pub snapshots_total: AtomicU64,
    ir_mode: AtomicU8,
    ir_state: AtomicU8,
    ir_led_percent: AtomicU8,
    ir_pwm_duty_ns: AtomicU32,
    motion_active: AtomicBool,
    motion_score: AtomicU32,
    motion_active_blocks: AtomicU32,
    motion_total_blocks: AtomicU32,
    motion_events_total: AtomicU64,
    motion_last_event_uptime_s: AtomicU64,
    ntp_synced: AtomicBool,
    ntp_offset_us: AtomicI64,
    soc_temp_valid: AtomicBool,
    soc_temp_mc: AtomicI32,
    npu_loaded: AtomicBool,
    npu_inferences_total: AtomicU64,
    npu_last_infer_us: AtomicU64,
    npu_detections_count: AtomicU64,
}

impl DaemonMetrics {
    #[cfg(test)]
    pub fn new(sensor_name: String, initial_mode: IrModeArg, initial_led_percent: u8) -> Self {
        Self::with_status(
            sensor_name,
            None,
            HardwareCapabilities::default(),
            initial_mode,
            initial_led_percent,
        )
    }

    pub fn new_with_capabilities(
        sensor_name: String,
        capabilities: HardwareCapabilities,
        initial_mode: IrModeArg,
        initial_led_percent: u8,
    ) -> Self {
        Self::with_status(
            sensor_name,
            None,
            capabilities,
            initial_mode,
            initial_led_percent,
        )
    }

    pub fn new_degraded(
        sensor_name: String,
        hdal_error: String,
        initial_mode: IrModeArg,
        initial_led_percent: u8,
    ) -> Self {
        Self::with_status(
            sensor_name,
            Some(hdal_error),
            HardwareCapabilities::default(),
            initial_mode,
            initial_led_percent,
        )
    }

    fn with_status(
        sensor_name: String,
        degraded_error: Option<String>,
        capabilities: HardwareCapabilities,
        initial_mode: IrModeArg,
        initial_led_percent: u8,
    ) -> Self {
        Self {
            start_time: Instant::now(),
            sensor_name,
            degraded_error,
            capabilities,
            main: StreamCounters::default(),
            sub: StreamCounters::default(),
            audio_frames: AtomicU64::new(0),
            audio_bytes: AtomicU64::new(0),
            snapshots_total: AtomicU64::new(0),
            ir_mode: AtomicU8::new(encode_ir_mode(initial_mode)),
            ir_state: AtomicU8::new(0),
            ir_led_percent: AtomicU8::new(initial_led_percent.min(100)),
            ir_pwm_duty_ns: AtomicU32::new(0),
            motion_active: AtomicBool::new(false),
            motion_score: AtomicU32::new(0),
            motion_active_blocks: AtomicU32::new(0),
            motion_total_blocks: AtomicU32::new(0),
            motion_events_total: AtomicU64::new(0),
            motion_last_event_uptime_s: AtomicU64::new(NO_MOTION_EVENT_UPTIME),
            ntp_synced: AtomicBool::new(false),
            ntp_offset_us: AtomicI64::new(0),
            soc_temp_valid: AtomicBool::new(false),
            soc_temp_mc: AtomicI32::new(0),
            npu_loaded: AtomicBool::new(false),
            npu_inferences_total: AtomicU64::new(0),
            npu_last_infer_us: AtomicU64::new(0),
            npu_detections_count: AtomicU64::new(0),
        }
    }

    pub fn uptime_secs(&self) -> u64 {
        self.start_time.elapsed().as_secs()
    }

    #[inline]
    pub fn record_audio_frame(&self, bytes: u64) {
        self.audio_frames.fetch_add(1, Ordering::Relaxed);
        self.audio_bytes.fetch_add(bytes, Ordering::Relaxed);
    }

    pub fn set_ntp_sync(&self, offset_us: i64) {
        self.ntp_offset_us.store(offset_us, Ordering::Relaxed);
        self.ntp_synced.store(true, Ordering::Relaxed);
    }

    pub fn set_npu_loaded(&self, loaded: bool) {
        self.npu_loaded.store(loaded, Ordering::Relaxed);
        if !loaded {
            self.npu_detections_count.store(0, Ordering::Relaxed);
        }
    }

    pub fn record_npu_inference(&self, infer_us: u64, detections_count: u64) {
        self.npu_inferences_total.fetch_add(1, Ordering::Relaxed);
        self.npu_last_infer_us.store(infer_us, Ordering::Relaxed);
        self.npu_detections_count
            .store(detections_count, Ordering::Relaxed);
    }

    pub fn set_soc_temp_celsius(&self, temp: Option<f64>) {
        match temp {
            Some(c) if c.is_finite() => {
                let mc = (c * 1000.0)
                    .round()
                    .clamp(f64::from(i32::MIN), f64::from(i32::MAX))
                    as i32;
                self.soc_temp_mc.store(mc, Ordering::Relaxed);
                self.soc_temp_valid.store(true, Ordering::Relaxed);
            }
            _ => {
                self.soc_temp_valid.store(false, Ordering::Relaxed);
            }
        }
    }

    pub fn soc_temp_celsius(&self) -> Option<f64> {
        if self.soc_temp_valid.load(Ordering::Relaxed) {
            Some(f64::from(self.soc_temp_mc.load(Ordering::Relaxed)) / 1000.0)
        } else {
            None
        }
    }

    pub fn set_ir_snapshot(&self, mode: IrModeArg, is_night: bool, led_percent: u8, duty_ns: u32) {
        self.ir_mode.store(encode_ir_mode(mode), Ordering::Relaxed);
        self.ir_state.store(u8::from(is_night), Ordering::Relaxed);
        self.ir_led_percent
            .store(led_percent.min(100), Ordering::Relaxed);
        self.ir_pwm_duty_ns.store(duty_ns, Ordering::Relaxed);
    }

    pub fn ir_mode(&self) -> IrModeArg {
        decode_ir_mode(self.ir_mode.load(Ordering::Relaxed))
    }

    pub fn is_night(&self) -> bool {
        self.ir_state.load(Ordering::Relaxed) != 0
    }

    pub fn ir_state_str(&self) -> &'static str {
        if self.is_night() { "night" } else { "day" }
    }

    pub fn ir_pwm_duty_ns(&self) -> u32 {
        self.ir_pwm_duty_ns.load(Ordering::Relaxed)
    }

    /// Update hardware motion status and count rising-edge motion events.
    pub fn update_motion(&self, active: bool, score: u32, active_blocks: u32, total_blocks: u32) {
        let was_active = self.motion_active.swap(active, Ordering::Relaxed);
        self.motion_score.store(score, Ordering::Relaxed);
        self.motion_active_blocks
            .store(active_blocks, Ordering::Relaxed);
        self.motion_total_blocks
            .store(total_blocks, Ordering::Relaxed);
        if active && !was_active {
            self.motion_events_total.fetch_add(1, Ordering::Relaxed);
            self.motion_last_event_uptime_s
                .store(self.uptime_secs(), Ordering::Relaxed);
        }
    }

    pub fn motion_active(&self) -> bool {
        self.motion_active.load(Ordering::Relaxed)
    }

    /// Render `GET /api/v1/motion` JSON body.
    pub fn format_motion_json(&self) -> String {
        let active = self.motion_active();
        let score = self.motion_score.load(Ordering::Relaxed);
        let active_blocks = self.motion_active_blocks.load(Ordering::Relaxed);
        let total_blocks = self.motion_total_blocks.load(Ordering::Relaxed);
        let events_total = self.motion_events_total.load(Ordering::Relaxed);
        let last_event = self.motion_last_event_uptime_s.load(Ordering::Relaxed);

        let mut out = String::with_capacity(160);
        if last_event == NO_MOTION_EVENT_UPTIME {
            let _ = write!(
                out,
                "{{\"active\":{active},\"score\":{score},\"active_blocks\":{active_blocks},\"total_blocks\":{total_blocks},\"events_total\":{events_total},\"last_event_uptime_s\":null}}"
            );
        } else {
            let _ = write!(
                out,
                "{{\"active\":{active},\"score\":{score},\"active_blocks\":{active_blocks},\"total_blocks\":{total_blocks},\"events_total\":{events_total},\"last_event_uptime_s\":{last_event}}}"
            );
        }
        out
    }

    /// Render `GET /healthz` JSON body.
    pub fn format_healthz_json(&self, rtsp_clients: u64) -> String {
        let mut out = String::with_capacity(416);
        let sensor = escape_json_str(&self.sensor_name);
        let caps = self.capabilities;
        let temp_field = match self.soc_temp_celsius() {
            Some(c) => format!("{c:.1}"),
            None => "null".to_owned(),
        };
        if let Some(ref err) = self.degraded_error {
            let escaped_err = escape_json_str(err);
            let _ = write!(
                out,
                "{{\"status\":\"degraded\",\"hdal_error\":\"{escaped_err}\",\"sensor\":\"{sensor}\",\"uptime_s\":{},\"main_frames\":{},\"sub_frames\":{},\"ir_mode\":\"{}\",\"ir_state\":\"{}\",\"motion_active\":{},\"rtsp_clients\":{},\"soc_temp_celsius\":{temp_field},\"capabilities\":{{\"ptz\":{},\"zoom\":{},\"light\":{}}}}}",
                self.uptime_secs(),
                self.main.frames.load(Ordering::Relaxed),
                self.sub.frames.load(Ordering::Relaxed),
                self.ir_mode().as_str(),
                self.ir_state_str(),
                self.motion_active(),
                rtsp_clients,
                caps.ptz,
                caps.zoom,
                caps.light,
            );
        } else {
            let main_stalled = self.main.is_stalled();
            let sub_stalled = self.sub.is_stalled();
            let stall_label = match (main_stalled, sub_stalled) {
                (true, true) => Some("main,sub"),
                (true, false) => Some("main"),
                (false, true) => Some("sub"),
                (false, false) => None,
            };
            if let Some(stalled) = stall_label {
                let _ = write!(
                    out,
                    "{{\"status\":\"degraded\",\"stalled_streams\":\"{stalled}\",\"sensor\":\"{sensor}\",\"uptime_s\":{},\"main_frames\":{},\"sub_frames\":{},\"ir_mode\":\"{}\",\"ir_state\":\"{}\",\"motion_active\":{},\"rtsp_clients\":{},\"soc_temp_celsius\":{temp_field},\"capabilities\":{{\"ptz\":{},\"zoom\":{},\"light\":{}}}}}",
                    self.uptime_secs(),
                    self.main.frames.load(Ordering::Relaxed),
                    self.sub.frames.load(Ordering::Relaxed),
                    self.ir_mode().as_str(),
                    self.ir_state_str(),
                    self.motion_active(),
                    rtsp_clients,
                    caps.ptz,
                    caps.zoom,
                    caps.light,
                );
            } else {
                let _ = write!(
                    out,
                    "{{\"status\":\"ok\",\"sensor\":\"{sensor}\",\"uptime_s\":{},\"main_frames\":{},\"sub_frames\":{},\"ir_mode\":\"{}\",\"ir_state\":\"{}\",\"motion_active\":{},\"rtsp_clients\":{},\"soc_temp_celsius\":{temp_field},\"capabilities\":{{\"ptz\":{},\"zoom\":{},\"light\":{}}}}}",
                    self.uptime_secs(),
                    self.main.frames.load(Ordering::Relaxed),
                    self.sub.frames.load(Ordering::Relaxed),
                    self.ir_mode().as_str(),
                    self.ir_state_str(),
                    self.motion_active(),
                    rtsp_clients,
                    caps.ptz,
                    caps.zoom,
                    caps.light,
                );
            }
        }
        out
    }

    /// Render `GET /metrics` Prometheus exposition (`text/plain; version=0.0.4`).
    pub fn format_prometheus(
        &self,
        rtsp_clients: u64,
        rtsp_dropped_frames: u64,
        rtcp_sr_sent: u64,
    ) -> String {
        let mut out = String::with_capacity(2048);

        let main_frames = self.main.frames.load(Ordering::Relaxed);
        let sub_frames = self.sub.frames.load(Ordering::Relaxed);
        let main_bytes = self.main.bytes.load(Ordering::Relaxed);
        let sub_bytes = self.sub.bytes.load(Ordering::Relaxed);
        let main_idr = self.main.idr.load(Ordering::Relaxed);
        let sub_idr = self.sub.idr.load(Ordering::Relaxed);
        let audio_frames = self.audio_frames.load(Ordering::Relaxed);
        let audio_bytes = self.audio_bytes.load(Ordering::Relaxed);
        let snapshots = self.snapshots_total.load(Ordering::Relaxed);
        let ir_state = u8::from(self.is_night());
        let ir_pwm_duty = self.ir_pwm_duty_ns();
        let motion_active = u8::from(self.motion_active());
        let motion_score = self.motion_score.load(Ordering::Relaxed);
        let motion_events = self.motion_events_total.load(Ordering::Relaxed);
        let uptime_s = self.uptime_secs();
        let rss_bytes = read_rss_bytes();

        let _ = writeln!(
            out,
            "# HELP argus_rl_frames_total Total encoded video frames pulled from HDAL."
        );
        let _ = writeln!(out, "# TYPE argus_rl_frames_total counter");
        let _ = writeln!(
            out,
            "argus_rl_frames_total{{stream=\"main\"}} {main_frames}"
        );
        let _ = writeln!(out, "argus_rl_frames_total{{stream=\"sub\"}} {sub_frames}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_bytes_total Total encoded video bytes pulled from HDAL."
        );
        let _ = writeln!(out, "# TYPE argus_rl_bytes_total counter");
        let _ = writeln!(out, "argus_rl_bytes_total{{stream=\"main\"}} {main_bytes}");
        let _ = writeln!(out, "argus_rl_bytes_total{{stream=\"sub\"}} {sub_bytes}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_idr_total Total IDR keyframes pulled from HDAL."
        );
        let _ = writeln!(out, "# TYPE argus_rl_idr_total counter");
        let _ = writeln!(out, "argus_rl_idr_total{{stream=\"main\"}} {main_idr}");
        let _ = writeln!(out, "argus_rl_idr_total{{stream=\"sub\"}} {sub_idr}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_stream_stalled Video encoder stream stall state (1 = stalled, 0 = healthy)."
        );
        let _ = writeln!(out, "# TYPE argus_rl_stream_stalled gauge");
        let _ = writeln!(
            out,
            "argus_rl_stream_stalled{{stream=\"main\"}} {}",
            u8::from(self.main.is_stalled())
        );
        let _ = writeln!(
            out,
            "argus_rl_stream_stalled{{stream=\"sub\"}} {}",
            u8::from(self.sub.is_stalled())
        );

        let _ = writeln!(
            out,
            "# HELP argus_rl_audio_frames_total Total encoded audio frames pulled from HDAL."
        );
        let _ = writeln!(out, "# TYPE argus_rl_audio_frames_total counter");
        let _ = writeln!(out, "argus_rl_audio_frames_total {audio_frames}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_audio_bytes_total Total encoded audio bytes pulled from HDAL."
        );
        let _ = writeln!(out, "# TYPE argus_rl_audio_bytes_total counter");
        let _ = writeln!(out, "argus_rl_audio_bytes_total {audio_bytes}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_rtsp_clients Currently connected RTSP clients."
        );
        let _ = writeln!(out, "# TYPE argus_rl_rtsp_clients gauge");
        let _ = writeln!(out, "argus_rl_rtsp_clients {rtsp_clients}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_rtsp_dropped_frames_total Total video frames dropped for slow RTSP clients."
        );
        let _ = writeln!(out, "# TYPE argus_rl_rtsp_dropped_frames_total counter");
        let _ = writeln!(
            out,
            "argus_rl_rtsp_dropped_frames_total {rtsp_dropped_frames}"
        );

        let _ = writeln!(
            out,
            "# HELP argus_rl_snapshots_total Total JPEG snapshots served via HTTP."
        );
        let _ = writeln!(out, "# TYPE argus_rl_snapshots_total counter");
        let _ = writeln!(out, "argus_rl_snapshots_total {snapshots}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_ir_state Current IR day/night state (0=day, 1=night)."
        );
        let _ = writeln!(out, "# TYPE argus_rl_ir_state gauge");
        let _ = writeln!(out, "argus_rl_ir_state {ir_state}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_ir_pwm_duty Current IR illuminator LED PWM duty cycle in nanoseconds."
        );
        let _ = writeln!(out, "# TYPE argus_rl_ir_pwm_duty gauge");
        let _ = writeln!(out, "argus_rl_ir_pwm_duty {ir_pwm_duty}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_motion_active Current ISP 3DNR hardware motion detection state (0=idle, 1=active)."
        );
        let _ = writeln!(out, "# TYPE argus_rl_motion_active gauge");
        let _ = writeln!(out, "argus_rl_motion_active {motion_active}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_motion_score Current ISP 3DNR motion score."
        );
        let _ = writeln!(out, "# TYPE argus_rl_motion_score gauge");
        let _ = writeln!(out, "argus_rl_motion_score {motion_score}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_motion_events_total Total hardware motion detection events (rising edges)."
        );
        let _ = writeln!(out, "# TYPE argus_rl_motion_events_total counter");
        let _ = writeln!(out, "argus_rl_motion_events_total {motion_events}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_uptime_seconds Daemon uptime in seconds."
        );
        let _ = writeln!(out, "# TYPE argus_rl_uptime_seconds gauge");
        let _ = writeln!(out, "argus_rl_uptime_seconds {uptime_s}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_rss_bytes Process resident set size in bytes from /proc/self/statm."
        );
        let _ = writeln!(out, "# TYPE argus_rl_rss_bytes gauge");
        let _ = writeln!(out, "argus_rl_rss_bytes {rss_bytes}");

        let ntp_synced = u8::from(self.ntp_synced.load(Ordering::Relaxed));
        let ntp_offset_s = self.ntp_offset_us.load(Ordering::Relaxed) as f64 / 1_000_000.0;
        let _ = writeln!(
            out,
            "# HELP argus_rl_ntp_synced Whether SNTP clock synchronization has succeeded (1 = synced, 0 = unsynced)."
        );
        let _ = writeln!(out, "# TYPE argus_rl_ntp_synced gauge");
        let _ = writeln!(out, "argus_rl_ntp_synced {ntp_synced}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_ntp_offset_seconds Last measured SNTP clock offset in seconds."
        );
        let _ = writeln!(out, "# TYPE argus_rl_ntp_offset_seconds gauge");
        let _ = writeln!(out, "argus_rl_ntp_offset_seconds {ntp_offset_s:.6}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_rtcp_sr_sent_total Total RTCP Sender Reports transmitted."
        );
        let _ = writeln!(out, "# TYPE argus_rl_rtcp_sr_sent_total counter");
        let _ = writeln!(out, "argus_rl_rtcp_sr_sent_total {rtcp_sr_sent}");

        if let Some(temp_c) = self.soc_temp_celsius() {
            let _ = writeln!(
                out,
                "# HELP argus_rl_soc_temp_celsius SoC die temperature in degrees Celsius."
            );
            let _ = writeln!(out, "# TYPE argus_rl_soc_temp_celsius gauge");
            let _ = writeln!(out, "argus_rl_soc_temp_celsius {temp_c:.1}");
        }

        let npu_loaded = u8::from(self.npu_loaded.load(Ordering::Relaxed));
        let npu_inferences = self.npu_inferences_total.load(Ordering::Relaxed);
        let npu_last_ms = self.npu_last_infer_us.load(Ordering::Relaxed) as f64 / 1_000.0;
        let npu_dets = self.npu_detections_count.load(Ordering::Relaxed);
        let _ = writeln!(
            out,
            "# HELP argus_rl_npu_loaded Whether an .nvtm NPU model is currently loaded (1 = loaded, 0 = unloaded)."
        );
        let _ = writeln!(out, "# TYPE argus_rl_npu_loaded gauge");
        let _ = writeln!(out, "argus_rl_npu_loaded {npu_loaded}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_npu_inferences_total Total NPU inference runs completed."
        );
        let _ = writeln!(out, "# TYPE argus_rl_npu_inferences_total counter");
        let _ = writeln!(out, "argus_rl_npu_inferences_total {npu_inferences}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_npu_last_infer_ms Duration of the latest NPU inference in milliseconds."
        );
        let _ = writeln!(out, "# TYPE argus_rl_npu_last_infer_ms gauge");
        let _ = writeln!(out, "argus_rl_npu_last_infer_ms {npu_last_ms:.3}");

        let _ = writeln!(
            out,
            "# HELP argus_rl_npu_detections_count Number of detections in the latest NPU frame."
        );
        let _ = writeln!(out, "# TYPE argus_rl_npu_detections_count gauge");
        let _ = writeln!(out, "argus_rl_npu_detections_count {npu_dets}");

        out
    }
}

fn encode_ir_mode(mode: IrModeArg) -> u8 {
    match mode {
        IrModeArg::Auto => 0,
        IrModeArg::Day => 1,
        IrModeArg::Night => 2,
    }
}

fn decode_ir_mode(raw: u8) -> IrModeArg {
    match raw {
        1 => IrModeArg::Day,
        2 => IrModeArg::Night,
        _ => IrModeArg::Auto,
    }
}

pub(crate) fn escape_json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {}
            c => out.push(c),
        }
    }
    out
}

/// Read current process RSS in bytes from `/proc/self/statm`.
pub fn read_rss_bytes() -> u64 {
    let Ok(content) = fs::read_to_string("/proc/self/statm") else {
        return 0;
    };
    // SAFETY: `sysconf(_SC_PAGESIZE)` is always safe to call.
    let page_size = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
    if page_size <= 0 {
        return 0;
    }
    parse_statm_rss_bytes(&content, page_size as u64).unwrap_or(0)
}

/// Parse the 2nd field (`resident` pages) of `/proc/self/statm` and multiply by `page_size`.
pub fn parse_statm_rss_bytes(statm: &str, page_size: u64) -> Option<u64> {
    let resident_pages: u64 = statm.split_whitespace().nth(1)?.parse().ok()?;
    resident_pages.checked_mul(page_size)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_statm_rss_bytes() {
        assert_eq!(
            parse_statm_rss_bytes("1024 512 200 10 0 120 0\n", 4096),
            Some(512 * 4096)
        );
        assert_eq!(parse_statm_rss_bytes("1024\n", 4096), None);
        assert_eq!(parse_statm_rss_bytes("bad data", 4096), None);
        assert!(read_rss_bytes() > 0);
    }

    #[test]
    fn renders_healthz_motion_and_prometheus() {
        let m = DaemonMetrics::new("nvt_sen_imx415".to_owned(), IrModeArg::Auto, 100);
        m.main.record_frame(1200, true);
        m.main.record_frame(800, false);
        m.sub.record_frame(300, true);
        m.record_audio_frame(64);
        m.record_audio_frame(64);
        m.snapshots_total.fetch_add(3, Ordering::Relaxed);
        m.set_ir_snapshot(IrModeArg::Night, true, 75, 7500);

        assert!(m.format_motion_json().contains(
            "\"active\":false,\"score\":0,\"active_blocks\":0,\"total_blocks\":0,\"events_total\":0,\"last_event_uptime_s\":null"
        ));

        m.update_motion(true, 420, 12, 1024);
        m.update_motion(true, 450, 15, 1024);
        let mot = m.format_motion_json();
        assert!(mot.contains("\"active\":true"));
        assert!(mot.contains("\"score\":450"));
        assert!(mot.contains("\"active_blocks\":15"));
        assert!(mot.contains("\"total_blocks\":1024"));
        assert!(mot.contains("\"events_total\":1"));
        assert!(!mot.contains("\"last_event_uptime_s\":null"));

        let health = m.format_healthz_json(2);
        assert!(health.contains("\"status\":\"ok\""));
        assert!(health.contains("\"sensor\":\"nvt_sen_imx415\""));
        assert!(health.contains("\"main_frames\":2"));
        assert!(health.contains("\"sub_frames\":1"));
        assert!(health.contains("\"ir_mode\":\"night\""));
        assert!(health.contains("\"ir_state\":\"night\""));
        assert!(health.contains("\"motion_active\":true"));
        assert!(health.contains("\"rtsp_clients\":2"));

        let prom = m.format_prometheus(2, 5, 7);
        assert!(prom.contains("argus_rl_frames_total{stream=\"main\"} 2\n"));
        assert!(prom.contains("argus_rl_frames_total{stream=\"sub\"} 1\n"));
        assert!(prom.contains("argus_rl_bytes_total{stream=\"main\"} 2000\n"));
        assert!(prom.contains("argus_rl_bytes_total{stream=\"sub\"} 300\n"));
        assert!(prom.contains("argus_rl_idr_total{stream=\"main\"} 1\n"));
        assert!(prom.contains("argus_rl_idr_total{stream=\"sub\"} 1\n"));
        assert!(prom.contains("argus_rl_audio_frames_total 2\n"));
        assert!(prom.contains("argus_rl_audio_bytes_total 128\n"));
        assert!(prom.contains("argus_rl_rtsp_clients 2\n"));
        assert!(prom.contains("argus_rl_rtsp_dropped_frames_total 5\n"));
        assert!(prom.contains("argus_rl_rtcp_sr_sent_total 7\n"));
        assert!(prom.contains("argus_rl_snapshots_total 3\n"));
        assert!(prom.contains("argus_rl_ir_state 1\n"));
        assert!(prom.contains("argus_rl_ir_pwm_duty 7500\n"));
        assert!(prom.contains("argus_rl_motion_active 1\n"));
        assert!(prom.contains("argus_rl_motion_score 450\n"));
        assert!(prom.contains("argus_rl_motion_events_total 1\n"));
        assert!(prom.contains("argus_rl_uptime_seconds "));
        assert!(prom.contains("argus_rl_rss_bytes "));
        assert!(prom.contains("argus_rl_stream_stalled{stream=\"main\"} 0\n"));
        assert!(prom.contains("argus_rl_stream_stalled{stream=\"sub\"} 0\n"));
        assert!(!prom.contains("argus_rl_soc_temp_celsius"));

        m.set_soc_temp_celsius(Some(48.5));
        assert!(
            m.format_prometheus(2, 5, 7)
                .contains("argus_rl_soc_temp_celsius 48.5\n")
        );
        assert!(
            m.format_healthz_json(2)
                .contains("\"soc_temp_celsius\":48.5")
        );

        // Stream stall degrades `/healthz`, and receiving a frame auto-recovers to `"ok"`.
        m.main.set_stalled(true);
        let degraded = m.format_healthz_json(2);
        assert!(degraded.contains("\"status\":\"degraded\""));
        assert!(degraded.contains("\"stalled_streams\":\"main\""));
        assert!(
            m.format_prometheus(2, 5, 7)
                .contains("argus_rl_stream_stalled{stream=\"main\"} 1\n")
        );

        m.main.record_frame(1000, false);
        let recovered = m.format_healthz_json(2);
        assert!(recovered.contains("\"status\":\"ok\""));
        assert!(!recovered.contains("stalled_streams"));
    }
}
