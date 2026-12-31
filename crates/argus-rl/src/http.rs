//! Lightweight bounded-concurrency HTTP/1.1 server for `argus-rl`.
//!
//! Zero third-party dependencies (`std::net::TcpListener` + `libc::poll`).
//! Endpoints:
//! - `GET /snapshot.jpg` (optional Basic auth, validates `FFD8..FFD9` & `< 25 MiB`, `503` on error)
//! - `GET /healthz` (`200 OK`, `application/json`, `"ok"` or `"degraded"`)
//! - `GET /metrics` (`200 OK`, `text/plain; version=0.0.4`)
//! - `GET /api/v1/ir` & `POST /api/v1/ir` (optional Basic auth, strict hand-rolled JSON)
//! - `GET /api/v1/motion` (optional Basic auth, ISP 3DNR hardware motion status JSON)
//! - `GET /api/v1/diag` (optional Basic auth, bounded `text/plain` device diagnostics)
//! - `POST /api/v1/smoke` (optional Basic auth, degraded recovery mode only; `409` when live)
//! - `POST /api/v1/ota/pak` (optional Basic auth, constant-RAM streaming `.pak` -> `/dev/mtd9`)
//! - `POST /api/v1/reboot` (optional Basic auth, graceful teardown + `sync()` + `reboot`)

use std::collections::VecDeque;
use std::io::{self, Cursor, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream};
use std::os::fd::AsRawFd;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use nvt_board::ImageSettings;
use onvif_lite::{
    MAX_SOAP_BODY_BYTES, ONVIF_DEVICE_PATH, ONVIF_MEDIA_PATH, ONVIF_PTZ_PATH, OnvifRequest,
    OnvifResponse,
};
use rtsp_server::BasicAuth;

use crate::api_json::{
    AuthUpdate, ImageUpdate, MaskRegionView, MaskSetRequest, MotionConfigUpdate, MotionConfigView,
    VideoConfigView, VideoUpdate, format_image_settings_json, format_masks_json,
    format_motion_config_json, format_video_config_json, parse_auth_update, parse_image_update,
    parse_mask_set, parse_motion_config_update, parse_video_update,
};
use crate::cli::IrModeArg;
use crate::ir_json::{IrUpdate, format_ir_status_json, parse_ir_update};
use crate::metrics::{DaemonMetrics, escape_json_str};
use crate::net::{bind_tcp_with_ipv6_fallback, configure_client_socket, poll_readable};
use crate::npu_runner::{MAX_NPU_MODEL_BYTES, NpuLoadError, NpuSnapshot};
use crate::ota::{OtaError, OtaOutcome, stage_ota_pak, validate_ota_content_length};
use crate::ptz_json::{
    LightStatusView, PtzCommand, PtzStatusView, ZoomCommand, ZoomStatusView,
    format_light_status_json, format_ptz_status_json, format_zoom_status_json, parse_light_percent,
    parse_ptz_command, parse_zoom_command,
};

/// `WWW-Authenticate` header value returned on `401 Unauthorized`.
const WWW_AUTHENTICATE: &str = "Basic realm=\"argus-rl\"";

/// Maximum allowed JPEG snapshot size (strictly `< 25 MiB`).
pub const MAX_SNAPSHOT_BYTES: usize = 25 * 1024 * 1024;

/// Maximum HTTP request header size (bytes).
const MAX_HEADER_BYTES: usize = 8 * 1024;

/// Maximum HTTP request body size for non-streaming endpoints (`/api/v1/ir`).
const MAX_BODY_BYTES: usize = 4 * 1024;

/// Socket read/write timeout per standard HTTP client connection.
const CLIENT_IO_TIMEOUT: Duration = Duration::from_secs(5);

/// Socket read timeout while streaming a multi-MiB `.pak` OTA upload into NAND.
const OTA_IO_TIMEOUT: Duration = Duration::from_secs(60);

/// Socket read timeout while uploading a `.nvtm` NPU model (`<= 16 MiB`).
const NPU_UPLOAD_IO_TIMEOUT: Duration = Duration::from_secs(30);

/// Poll interval for the accept loop so graceful shutdown completes promptly.
const ACCEPT_POLL_MS: i32 = 100;

/// Fixed worker pool size (bounded threads & RAM for single-core Cortex-A9).
const HTTP_WORKERS: usize = 2;

/// Small thread stack (192 KiB) matching `rtsp-server` for 75 MiB RAM ARMv7 targets.
const HTTP_THREAD_STACK_BYTES: usize = 192 * 1024;

/// Maximum queued connections waiting for a worker before shedding load with `503`.
const MAX_QUEUED_CONNS: usize = 8;

/// Snapshot of IR controller state returned by `/api/v1/ir`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrStatusView {
    pub mode: IrModeArg,
    pub is_night: bool,
    pub led_percent: u8,
    pub pwm_duty_ns: u32,
}

impl IrStatusView {
    pub fn state_str(self) -> &'static str {
        if self.is_night { "night" } else { "day" }
    }
}

/// Error returned by optional hardware capability hooks (`/api/v1/{ptz,zoom,light,af}`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CapabilityError {
    NotSupported,
    InvalidInput(String),
    Hardware(String),
}

/// Live VA sharpness/focus telemetry returned by `GET /api/v1/focus/stats`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FocusStatsView {
    pub weighted_score: u64,
    pub total_score: u64,
    pub peak_cell: u32,
    pub af_state: &'static str,
}

/// Result of a contrast-AF sweep returned by `POST /api/v1/af/sweep`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AfSweepView {
    pub outcome: &'static str,
    pub best_pos: u16,
    pub best_score: u64,
    pub steps: u32,
}

/// Runtime callbacks wired into the HTTP server by the daemon.
pub trait HttpHooks: Send + Sync + 'static {
    /// Returns `true` when running in degraded recovery mode (no live HDAL pipeline).
    fn is_degraded(&self) -> bool {
        false
    }

    /// Capture a JPEG snapshot from HDAL at the requested quality (`1..=100`).
    fn capture_snapshot(&self, quality: u32) -> Result<Vec<u8>, String>;

    /// Return `(active_rtsp_clients, rtsp_dropped_frames_total)`.
    fn rtsp_stats(&self) -> (u64, u64);

    /// Return total RTCP Sender Reports transmitted by `rtsp-server`.
    fn rtcp_sr_sent(&self) -> u64 {
        0
    }

    /// Read current IR state.
    fn get_ir(&self) -> Result<IrStatusView, String>;

    /// Apply an IR mode and/or LED brightness update and return the updated state.
    fn set_ir(&self, update: IrUpdate) -> Result<IrStatusView, String>;

    /// Read current ISP image controls (`GET /api/v1/image`).
    fn get_image(&self) -> Result<ImageSettings, String> {
        Err("image controls unavailable".to_owned())
    }

    /// Patch and persist ISP image controls (`POST /api/v1/image`).
    fn set_image(&self, _update: ImageUpdate) -> Result<ImageSettings, String> {
        Err("image controls unavailable".to_owned())
    }

    /// Read current main/sub video encoder configuration (`GET /api/v1/video`).
    fn get_video(&self) -> Result<VideoConfigView, String> {
        Err("video controls unavailable".to_owned())
    }

    /// Reconfigure live main/sub video bitrate, GOP, RC mode, or FPS (`POST /api/v1/video`).
    fn set_video(&self, _update: VideoUpdate) -> Result<VideoConfigView, String> {
        Err("video controls unavailable".to_owned())
    }

    /// List active hardware privacy masks (`GET /api/v1/mask`).
    fn get_masks(&self) -> Result<Vec<MaskRegionView>, String> {
        Err("privacy masks unavailable".to_owned())
    }

    /// Create/update a hardware privacy mask region `0..=7` (`POST /api/v1/mask`).
    fn set_mask(&self, _req: MaskSetRequest) -> Result<Vec<MaskRegionView>, String> {
        Err("privacy masks unavailable".to_owned())
    }

    /// Clear one privacy mask region (`Some(0..=7)`) or all regions (`None`) (`DELETE /api/v1/mask`).
    fn clear_mask(&self, _region: Option<u32>) -> Result<Vec<MaskRegionView>, String> {
        Err("privacy masks unavailable".to_owned())
    }

    /// Load a binary `.nvtm` v1 model into the opt-in NPU engine (`POST /api/v1/npu/model`).
    fn load_npu_model(&self, _name: String, _bytes: &[u8]) -> Result<NpuSnapshot, NpuLoadError> {
        Err(NpuLoadError::Hardware("NPU unavailable".to_owned()))
    }

    /// Unload the active NPU model and release `OUT_5` + CMA pool (`DELETE /api/v1/npu/model`).
    fn unload_npu_model(&self) -> Result<(), String> {
        Err("NPU unavailable".to_owned())
    }

    /// Read latest NPU state & detections (`GET /api/v1/npu/detections`).
    fn get_npu_detections(&self) -> NpuSnapshot {
        NpuSnapshot::default()
    }

    /// Read live ISP VA sharpness/focus telemetry (`GET /api/v1/focus/stats`).
    fn get_focus_stats(&self) -> Result<FocusStatsView, String> {
        Err("VA focus stats unavailable".to_owned())
    }

    /// Run a contrast-AF focus sweep (`POST /api/v1/af/sweep`, `501` if board has no lens motor).
    fn trigger_af_sweep(&self) -> Result<AfSweepView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Dispatch an ONVIF Profile S SOAP request (`/onvif/{device,media,ptz}_service`).
    /// Returns `Some((response, reboot_requested))` when ONVIF is enabled, or `None` if disabled.
    fn handle_onvif(&self, _req: &OnvifRequest<'_>) -> Option<(OnvifResponse, bool)> {
        None
    }

    /// Read current motion-detector configuration (`GET /api/v1/motion/config`).
    fn get_motion_config(&self) -> Result<MotionConfigView, String> {
        Err("motion config unavailable".to_owned())
    }

    /// Update motion-detector configuration live and persist (`POST /api/v1/motion/config`).
    fn set_motion_config(&self, _update: MotionConfigUpdate) -> Result<MotionConfigView, String> {
        Err("motion config unavailable".to_owned())
    }

    /// Rotate Basic auth credentials: persist `/mnt/para/auth.env` atomically (with read-back)
    /// and return `(effective_user, new_BasicAuth)` for live in-memory swap.
    fn rotate_auth(&self, _update: AuthUpdate) -> Result<(String, BasicAuth), String> {
        Err("auth rotation unavailable".to_owned())
    }

    /// Whether a Pan/Tilt PTZ driver is attached on this camera.
    fn has_ptz(&self) -> bool {
        false
    }

    /// Query current PTZ position, busy state, and axis limits.
    fn get_ptz(&self) -> Result<PtzStatusView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Execute a PTZ command and return updated status.
    fn apply_ptz(&self, _cmd: PtzCommand) -> Result<PtzStatusView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Whether a motorized optical zoom/AF lens driver is attached on this camera.
    fn has_zoom(&self) -> bool {
        false
    }

    /// Query current zoom/focus positions and busy flags.
    fn get_zoom(&self) -> Result<ZoomStatusView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Execute a zoom/focus/AF command and return updated status.
    fn apply_zoom(&self, _cmd: ZoomCommand) -> Result<ZoomStatusView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Whether a warm-white spotlight PWM driver is attached on this camera.
    fn has_light(&self) -> bool {
        false
    }

    /// Query current spotlight brightness and duty cycle.
    fn get_light(&self) -> Result<LightStatusView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Set spotlight brightness (`0..=100`) and return updated status.
    fn set_light(&self, _percent: u8) -> Result<LightStatusView, CapabilityError> {
        Err(CapabilityError::NotSupported)
    }

    /// Collect a bounded `text/plain` device diagnostics bundle.
    fn collect_diag(&self) -> String;

    /// Run `hdal-smoke --frames 50` (invoked only in degraded recovery mode).
    fn run_smoke(&self) -> Result<String, String>;

    /// Target `/dev/mtd9` device for `POST /api/v1/ota/pak` (`None` disables OTA).
    fn ota_mtd9_path(&self) -> Option<&Path>;

    /// Stream and stage a `.pak` payload to the configured OTA target.
    ///
    /// Production hooks always use the live MTD character-device sink (`stage_ota_pak`).
    fn stage_ota(
        &self,
        content_length: u64,
        reader: &mut dyn Read,
    ) -> Result<OtaOutcome, OtaError> {
        let Some(mtd9_path) = self.ota_mtd9_path() else {
            return Err(OtaError::Internal("OTA staging disabled".to_owned()));
        };
        stage_ota_pak(mtd9_path, content_length, reader)
    }

    /// Trigger graceful daemon shutdown followed by `sync()` + `reboot`.
    fn request_reboot(&self);
}

/// Validate a JPEG buffer: starts with SOI (`FF D8`), ends with EOI (`FF D9`), and `< 25 MiB`.
pub fn is_valid_jpeg(bytes: &[u8]) -> bool {
    bytes.len() >= 4
        && bytes.len() < MAX_SNAPSHOT_BYTES
        && bytes[0] == 0xFF
        && bytes[1] == 0xD8
        && bytes[bytes.len() - 2] == 0xFF
        && bytes[bytes.len() - 1] == 0xD9
}

struct ServerState<H: HttpHooks> {
    metrics: Arc<DaemonMetrics>,
    auth: RwLock<Option<BasicAuth>>,
    allow_unauthenticated_admin: bool,
    hooks: Arc<H>,
    ota_in_progress: AtomicBool,
}

struct OtaBusyGuard<'a>(&'a AtomicBool);
impl Drop for OtaBusyGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

struct WorkQueue {
    queue: Mutex<VecDeque<TcpStream>>,
    cvar: Condvar,
    closed: AtomicBool,
}

impl WorkQueue {
    fn new() -> Self {
        Self {
            queue: Mutex::new(VecDeque::with_capacity(MAX_QUEUED_CONNS)),
            cvar: Condvar::new(),
            closed: AtomicBool::new(false),
        }
    }

    fn try_push(&self, stream: TcpStream) -> Result<(), TcpStream> {
        let mut q = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        if self.closed.load(Ordering::Acquire) || q.len() >= MAX_QUEUED_CONNS {
            return Err(stream);
        }
        q.push_back(stream);
        self.cvar.notify_one();
        Ok(())
    }

    fn pop(&self) -> Option<TcpStream> {
        let mut q = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            if self.closed.load(Ordering::Acquire) {
                return None;
            }
            if let Some(s) = q.pop_front() {
                return Some(s);
            }
            q = self.cvar.wait(q).unwrap_or_else(|e| e.into_inner());
        }
    }

    fn close(&self) {
        let mut q = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        self.closed.store(true, Ordering::Release);
        for stream in q.drain(..) {
            let _ = stream.shutdown(Shutdown::Both);
        }
        self.cvar.notify_all();
    }
}

/// Running HTTP/1.1 server handle. Stops cleanly on shutdown flag or `stop_and_join()`.
pub struct HttpServerHandle {
    local_addr: SocketAddr,
    shutdown: Arc<AtomicBool>,
    work_queue: Arc<WorkQueue>,
    accept_thread: Option<JoinHandle<()>>,
    workers: Vec<JoinHandle<()>>,
}

impl HttpServerHandle {
    /// Bind and spawn the bounded-pool HTTP/1.1 server.
    pub fn start<H: HttpHooks>(
        bind_addr: SocketAddr,
        metrics: Arc<DaemonMetrics>,
        auth: Option<BasicAuth>,
        allow_unauthenticated_admin: bool,
        hooks: Arc<H>,
        shutdown: Arc<AtomicBool>,
    ) -> io::Result<Self> {
        let (listener, local_addr) = bind_tcp_with_ipv6_fallback(bind_addr)?;
        listener.set_nonblocking(true)?;

        let state = Arc::new(ServerState {
            metrics,
            auth: RwLock::new(auth),
            allow_unauthenticated_admin,
            hooks,
            ota_in_progress: AtomicBool::new(false),
        });
        let work_queue = Arc::new(WorkQueue::new());

        let mut workers = Vec::with_capacity(HTTP_WORKERS);
        for idx in 0..HTTP_WORKERS {
            let q = Arc::clone(&work_queue);
            let st = Arc::clone(&state);
            match thread::Builder::new()
                .name(format!("http-w{idx}"))
                .stack_size(HTTP_THREAD_STACK_BYTES)
                .spawn(move || {
                    while let Some(stream) = q.pop() {
                        handle_connection(stream, &st);
                    }
                }) {
                Ok(handle) => workers.push(handle),
                Err(err) => {
                    shutdown.store(true, Ordering::SeqCst);
                    work_queue.close();
                    for w in workers {
                        let _ = w.join();
                    }
                    return Err(err);
                }
            }
        }

        let accept_shutdown = Arc::clone(&shutdown);
        let accept_queue = Arc::clone(&work_queue);
        let accept_thread = match thread::Builder::new()
            .name("http-accept".to_owned())
            .stack_size(HTTP_THREAD_STACK_BYTES)
            .spawn(move || accept_loop(listener, accept_shutdown, accept_queue))
        {
            Ok(handle) => handle,
            Err(err) => {
                shutdown.store(true, Ordering::SeqCst);
                work_queue.close();
                for w in workers {
                    let _ = w.join();
                }
                return Err(err);
            }
        };

        Ok(Self {
            local_addr,
            shutdown,
            work_queue,
            accept_thread: Some(accept_thread),
            workers,
        })
    }

    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    /// Signal stop (if not already set) and join the accept thread and all workers.
    pub fn stop_and_join(mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        self.work_queue.close();
        if let Some(t) = self.accept_thread.take() {
            let _ = t.join();
        }
        for w in self.workers.drain(..) {
            let _ = w.join();
        }
    }
}

impl Drop for HttpServerHandle {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        self.work_queue.close();
        if let Some(t) = self.accept_thread.take() {
            let _ = t.join();
        }
        for w in self.workers.drain(..) {
            let _ = w.join();
        }
    }
}

fn accept_loop(listener: TcpListener, shutdown: Arc<AtomicBool>, queue: Arc<WorkQueue>) {
    let fd = listener.as_raw_fd();
    while !shutdown.load(Ordering::Relaxed) {
        match poll_readable(fd, ACCEPT_POLL_MS) {
            Ok(true) => loop {
                if shutdown.load(Ordering::Relaxed) {
                    break;
                }
                match listener.accept() {
                    Ok((stream, _peer)) => {
                        let _ = stream.set_nonblocking(false);
                        configure_client_socket(&stream, CLIENT_IO_TIMEOUT);
                        if let Err(mut rejected) = queue.try_push(stream) {
                            let _ = write_response(
                                &mut rejected,
                                503,
                                "Service Unavailable",
                                "text/plain",
                                None,
                                b"server busy\n",
                            );
                            let _ = rejected.shutdown(Shutdown::Both);
                        }
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            },
            Ok(false) => {}
            Err(_) => break,
        }
    }
    queue.close();
}

struct ParsedHead {
    method: String,
    path: String,
    query: Option<String>,
    host: Option<String>,
    content_type: Option<String>,
    soap_action: Option<String>,
    authorization: Option<String>,
    content_length: Option<u64>,
    expect_continue: bool,
    buffered_body: Vec<u8>,
}

enum ParseError {
    BadRequest(&'static str),
    PayloadTooLarge,
    HeaderTooLarge,
    Closed,
}

fn handle_connection<H: HttpHooks>(mut stream: TcpStream, state: &ServerState<H>) {
    let mut trigger_reboot = false;
    match read_http_head(&mut stream) {
        Ok(head) => {
            trigger_reboot = dispatch_request(&mut stream, head, state);
        }
        Err(ParseError::Closed) => {}
        Err(ParseError::BadRequest(msg)) => {
            let body = format!("{{\"error\":\"{msg}\"}}\n");
            let _ = write_response(
                &mut stream,
                400,
                "Bad Request",
                "application/json",
                None,
                body.as_bytes(),
            );
        }
        Err(ParseError::PayloadTooLarge) => {
            let _ = write_response(
                &mut stream,
                413,
                "Payload Too Large",
                "application/json",
                None,
                b"{\"error\":\"request body too large\"}\n",
            );
        }
        Err(ParseError::HeaderTooLarge) => {
            let _ = write_response(
                &mut stream,
                431,
                "Request Header Fields Too Large",
                "application/json",
                None,
                b"{\"error\":\"request headers too large\"}\n",
            );
        }
    }
    let _ = stream.flush();
    let _ = stream.shutdown(Shutdown::Both);

    // Trigger reboot ONLY AFTER the HTTP 200 response has been flushed & closed cleanly.
    if trigger_reboot {
        state.hooks.request_reboot();
    }
}

fn read_http_head(stream: &mut TcpStream) -> Result<ParsedHead, ParseError> {
    let deadline = Instant::now() + CLIENT_IO_TIMEOUT;
    let res = read_http_head_with_deadline(stream, deadline, |s, rem| {
        let _ = s.set_read_timeout(Some(rem));
    });
    // Restore standard client I/O timeout for any subsequent body reads.
    let _ = stream.set_read_timeout(Some(CLIENT_IO_TIMEOUT));
    res
}

fn read_http_head_with_deadline<R: Read>(
    stream: &mut R,
    deadline: Instant,
    mut set_timeout: impl FnMut(&mut R, Duration),
) -> Result<ParsedHead, ParseError> {
    let mut buf = Vec::with_capacity(1024);
    let mut tmp = [0u8; 1024];

    let header_end = loop {
        if let Some(pos) = find_crlf_crlf(&buf) {
            if pos + 4 > MAX_HEADER_BYTES {
                return Err(ParseError::HeaderTooLarge);
            }
            break pos;
        }
        if buf.len() >= MAX_HEADER_BYTES {
            return Err(ParseError::HeaderTooLarge);
        }
        // Enforce a total per-header wall-clock deadline so slowloris trickling
        // (e.g. 1 byte every 4 s) cannot wedge HTTP worker threads indefinitely.
        let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
            return Err(ParseError::Closed);
        };
        if remaining.is_zero() {
            return Err(ParseError::Closed);
        }
        set_timeout(stream, remaining);

        match stream.read(&mut tmp) {
            Ok(0) => return Err(ParseError::Closed),
            Ok(n) => {
                // Keep all `n` bytes (`buf.len()` stays <= MAX_HEADER_BYTES + 1024)
                // so body bytes arriving in the same read past byte 8192 are never
                // discarded when `\r\n\r\n` finishes within `MAX_HEADER_BYTES`.
                buf.extend_from_slice(&tmp[..n]);
                if let Some(pos) = find_crlf_crlf(&buf) {
                    if pos + 4 > MAX_HEADER_BYTES {
                        return Err(ParseError::HeaderTooLarge);
                    }
                    break pos;
                }
                if buf.len() >= MAX_HEADER_BYTES {
                    return Err(ParseError::HeaderTooLarge);
                }
            }
            Err(_) => return Err(ParseError::Closed),
        }
    };

    let head_bytes = &buf[..header_end];
    let head_str = std::str::from_utf8(head_bytes)
        .map_err(|_| ParseError::BadRequest("non-UTF-8 HTTP header"))?;
    let mut lines = head_str.split("\r\n");
    let request_line = lines
        .next()
        .ok_or(ParseError::BadRequest("missing request line"))?;

    let mut parts = request_line.split_whitespace();
    let method = parts
        .next()
        .ok_or(ParseError::BadRequest("missing HTTP method"))?
        .to_owned();
    let raw_target = parts
        .next()
        .ok_or(ParseError::BadRequest("missing request target"))?;
    let version = parts
        .next()
        .ok_or(ParseError::BadRequest("missing HTTP version"))?;
    if !version.starts_with("HTTP/1.") || parts.next().is_some() {
        return Err(ParseError::BadRequest("unsupported HTTP request line"));
    }

    let (path, query) = match raw_target.split_once('?') {
        Some((p, q)) => (p.to_owned(), Some(q.to_owned())),
        None => (raw_target.to_owned(), None),
    };

    let mut host: Option<String> = None;
    let mut content_type: Option<String> = None;
    let mut soap_action: Option<String> = None;
    let mut authorization: Option<String> = None;
    let mut content_length: Option<u64> = None;
    let mut expect_continue = false;

    for line in lines {
        if line.is_empty() {
            continue;
        }
        let Some((name, value)) = line.split_once(':') else {
            return Err(ParseError::BadRequest("malformed HTTP header"));
        };
        let name = name.trim();
        let value = value.trim();
        if name.eq_ignore_ascii_case("host") {
            host = Some(value.to_owned());
        } else if name.eq_ignore_ascii_case("content-type") {
            content_type = Some(value.to_owned());
        } else if name.eq_ignore_ascii_case("soapaction") {
            soap_action = Some(value.to_owned());
        } else if name.eq_ignore_ascii_case("authorization") {
            authorization = Some(value.to_owned());
        } else if name.eq_ignore_ascii_case("content-length") {
            let parsed: u64 = value
                .parse()
                .map_err(|_| ParseError::BadRequest("invalid Content-Length"))?;
            content_length = Some(parsed);
        } else if name.eq_ignore_ascii_case("expect")
            && value.to_ascii_lowercase().contains("100-continue")
        {
            expect_continue = true;
        }
    }

    let buffered_body = buf[header_end + 4..].to_vec();
    Ok(ParsedHead {
        method,
        path,
        query,
        host,
        content_type,
        soap_action,
        authorization,
        content_length,
        expect_continue,
        buffered_body,
    })
}

fn read_small_body(stream: &mut TcpStream, head: &ParsedHead) -> Result<Vec<u8>, ParseError> {
    read_bounded_body(stream, head, MAX_BODY_BYTES)
}

fn read_bounded_body(
    stream: &mut TcpStream,
    head: &ParsedHead,
    max_bytes: usize,
) -> Result<Vec<u8>, ParseError> {
    let content_length = head.content_length.unwrap_or(0);
    if content_length > max_bytes as u64 {
        return Err(ParseError::PayloadTooLarge);
    }
    let content_length = content_length as usize;
    let mut body = Vec::with_capacity(content_length);
    if content_length > 0 {
        let take = head.buffered_body.len().min(content_length);
        body.extend_from_slice(&head.buffered_body[..take]);
        let mut tmp = [0u8; 4096];
        while body.len() < content_length {
            let remaining = content_length - body.len();
            let to_read = remaining.min(tmp.len());
            match stream.read(&mut tmp[..to_read]) {
                Ok(0) => return Err(ParseError::BadRequest("truncated request body")),
                Ok(n) => body.extend_from_slice(&tmp[..n]),
                Err(_) => return Err(ParseError::BadRequest("failed reading request body")),
            }
        }
    }
    Ok(body)
}

fn find_crlf_crlf(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

fn check_auth<H: HttpHooks>(head: &ParsedHead, state: &ServerState<H>) -> bool {
    let guard = state.auth.read().unwrap_or_else(|e| e.into_inner());
    let Some(expected) = guard.as_ref() else {
        return true;
    };
    expected.verify_header(head.authorization.as_deref())
}

/// Fail-closed gate for mutating/admin endpoints (`POST /api/v1/ota/pak`,
/// `POST /api/v1/reboot`, `POST /api/v1/smoke`, `POST /api/v1/ir`, `GET /api/v1/diag`,
/// `POST /api/v1/auth`, `POST /api/v1/motion/config`, `POST /api/v1/{ptz,zoom,light}`).
///
/// - When Basic auth is configured: validates credentials (`401 Unauthorized` on failure).
/// - When Basic auth is unset and `--allow-unauthenticated-admin` is false: rejects with
///   `403 Forbidden` so unauthenticated deployments never expose flash/reboot/diag control.
fn check_admin_auth<H: HttpHooks>(
    stream: &mut TcpStream,
    head: &ParsedHead,
    state: &ServerState<H>,
) -> bool {
    let guard = state.auth.read().unwrap_or_else(|e| e.into_inner());
    if let Some(expected) = guard.as_ref() {
        if !expected.verify_header(head.authorization.as_deref()) {
            let _ = write_unauthorized(stream);
            return false;
        }
        return true;
    }
    if !state.allow_unauthenticated_admin {
        let _ = write_json_error(
            stream,
            403,
            "Forbidden",
            "authentication required; set ARGUS_RL_PASS or pass --allow-unauthenticated-admin",
        );
        return false;
    }
    true
}

/// Dispatch a parsed HTTP request. Returns `true` if the caller should trigger reboot after flush.
fn dispatch_request<H: HttpHooks>(
    stream: &mut TcpStream,
    head: ParsedHead,
    state: &ServerState<H>,
) -> bool {
    match head.path.as_str() {
        "/healthz" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            let (rtsp_clients, _) = state.hooks.rtsp_stats();
            let body = state.metrics.format_healthz_json(rtsp_clients);
            let _ = write_response(stream, 200, "OK", "application/json", None, body.as_bytes());
        }
        "/metrics" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            let (rtsp_clients, rtsp_dropped) = state.hooks.rtsp_stats();
            let rtcp_sr = state.hooks.rtcp_sr_sent();
            let body = state
                .metrics
                .format_prometheus(rtsp_clients, rtsp_dropped, rtcp_sr);
            let _ = write_response(
                stream,
                200,
                "OK",
                "text/plain; version=0.0.4",
                None,
                body.as_bytes(),
            );
        }
        "/snapshot.jpg" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_auth(&head, state) {
                let _ = write_unauthorized(stream);
                return false;
            }
            let quality = match parse_snapshot_quality(head.query.as_deref()) {
                Ok(q) => q,
                Err(msg) => {
                    let _ = write_json_error(stream, 400, "Bad Request", msg);
                    return false;
                }
            };
            match state.hooks.capture_snapshot(quality) {
                Ok(jpeg) if is_valid_jpeg(&jpeg) => {
                    state
                        .metrics
                        .snapshots_total
                        .fetch_add(1, Ordering::Relaxed);
                    let _ = write_response(stream, 200, "OK", "image/jpeg", None, &jpeg);
                }
                Ok(jpeg) => {
                    eprintln!(
                        "[http] /snapshot.jpg (quality={quality}) rejected invalid JPEG payload (len={})",
                        jpeg.len()
                    );
                    let _ = write_response(
                        stream,
                        503,
                        "Service Unavailable",
                        "text/plain",
                        None,
                        b"snapshot unavailable\n",
                    );
                }
                Err(err) => {
                    eprintln!("[http] /snapshot.jpg (quality={quality}) failed: {err}");
                    let _ = write_response(
                        stream,
                        503,
                        "Service Unavailable",
                        "text/plain",
                        None,
                        b"snapshot unavailable\n",
                    );
                }
            }
        }
        "/api/v1/motion" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_auth(&head, state) {
                let _ = write_unauthorized(stream);
                return false;
            }
            let body = state.metrics.format_motion_json();
            let _ = write_response(stream, 200, "OK", "application/json", None, body.as_bytes());
        }
        "/api/v1/motion/config" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_motion_config() {
                    Ok(view) => {
                        let body = format_motion_config_json(view);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let update = match parse_motion_config_update(&body) {
                    Ok(u) => u,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.set_motion_config(update) {
                    Ok(view) => {
                        let body = format_motion_config_json(view);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            }
        }
        "/api/v1/auth" => {
            if head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_admin_auth(stream, &head, state) {
                return false;
            }
            let Some(body) = read_json_body_or_respond(stream, &head) else {
                return false;
            };
            let update = match parse_auth_update(&body) {
                Ok(u) => u,
                Err(msg) => {
                    let _ = write_json_error(stream, 400, "Bad Request", msg);
                    return false;
                }
            };
            match state.hooks.rotate_auth(update) {
                Ok((user, new_auth)) => {
                    *state.auth.write().unwrap_or_else(|e| e.into_inner()) = Some(new_auth);
                    let escaped = escape_json_str(&user);
                    let body = format!("{{\"status\":\"updated\",\"user\":\"{escaped}\"}}");
                    let _ = write_response(
                        stream,
                        200,
                        "OK",
                        "application/json",
                        None,
                        body.as_bytes(),
                    );
                }
                Err(err) => {
                    let _ = write_json_error(stream, 500, "Internal Server Error", &err);
                }
            }
        }
        "/api/v1/ir" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_ir() {
                    Ok(view) => {
                        let body = format_ir_status_json(
                            view.mode.as_str(),
                            view.state_str(),
                            view.led_percent,
                            view.pwm_duty_ns,
                        );
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let body = match read_small_body(stream, &head) {
                    Ok(b) => b,
                    Err(ParseError::PayloadTooLarge) => {
                        let _ = write_json_error(
                            stream,
                            413,
                            "Payload Too Large",
                            "request body too large",
                        );
                        return false;
                    }
                    Err(ParseError::BadRequest(msg)) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                    Err(_) => return false,
                };
                let update = match parse_ir_update(&body) {
                    Ok(u) => u,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.set_ir(update) {
                    Ok(view) => {
                        let body = format_ir_status_json(
                            view.mode.as_str(),
                            view.state_str(),
                            view.led_percent,
                            view.pwm_duty_ns,
                        );
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            }
        }
        "/api/v1/image" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_image() {
                    Ok(st) => {
                        let body = format_image_settings_json(&st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let update = match parse_image_update(&body) {
                    Ok(u) => u,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.set_image(update) {
                    Ok(st) => {
                        let body = format_image_settings_json(&st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            }
        }
        "/api/v1/video" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_video() {
                    Ok(view) => {
                        let body = format_video_config_json(view);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let update = match parse_video_update(&body) {
                    Ok(u) => u,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.set_video(update) {
                    Ok(view) => {
                        let body = format_video_config_json(view);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            }
        }
        path if path == "/api/v1/mask" || path.starts_with("/api/v1/mask/") => {
            let path_region = path.strip_prefix("/api/v1/mask/");
            if head.method == "GET" && path_region.is_none() {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_masks() {
                    Ok(masks) => {
                        let body = format_masks_json(&masks);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else if head.method == "POST" && path_region.is_none() {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let req = match parse_mask_set(&body) {
                    Ok(r) => r,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.set_mask(req) {
                    Ok(masks) => {
                        let body = format_masks_json(&masks);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else if head.method == "DELETE" {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let region_opt = match parse_mask_delete_region(path_region, head.query.as_deref())
                {
                    Ok(r) => r,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.clear_mask(region_opt) {
                    Ok(masks) => {
                        let body = format_masks_json(&masks);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else {
                let _ = write_method_not_allowed(stream);
                return false;
            }
        }
        "/api/v1/npu/model" => {
            if head.method == "POST" {
                // Fail-closed auth BEFORE reading up to 16 MiB body!
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                let Some(content_length) = head.content_length else {
                    let _ = write_json_error(
                        stream,
                        400,
                        "Bad Request",
                        "missing Content-Length header",
                    );
                    return false;
                };
                if content_length == 0 {
                    let _ = write_json_error(stream, 400, "Bad Request", "empty .nvtm upload");
                    return false;
                }
                if content_length > MAX_NPU_MODEL_BYTES as u64 {
                    let _ = write_json_error(
                        stream,
                        413,
                        "Payload Too Large",
                        "NPU model exceeds 16 MiB limit",
                    );
                    return false;
                }
                let _ = stream.set_read_timeout(Some(NPU_UPLOAD_IO_TIMEOUT));
                if head.expect_continue
                    && head.buffered_body.is_empty()
                    && (stream.write_all(b"HTTP/1.1 100 Continue\r\n\r\n").is_err()
                        || stream.flush().is_err())
                {
                    return false;
                }
                let body = match read_bounded_body(stream, &head, MAX_NPU_MODEL_BYTES) {
                    Ok(b) => b,
                    Err(ParseError::PayloadTooLarge) => {
                        let _ = write_json_error(
                            stream,
                            413,
                            "Payload Too Large",
                            "NPU model exceeds 16 MiB limit",
                        );
                        return false;
                    }
                    Err(ParseError::BadRequest(msg)) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                    Err(_) => return false,
                };
                let model_name = parse_npu_model_name(head.query.as_deref());
                match state.hooks.load_npu_model(model_name, &body) {
                    Ok(snap) => {
                        let json = snap.to_json();
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            json.as_bytes(),
                        );
                    }
                    Err(NpuLoadError::BadModel(msg)) => {
                        let _ = write_json_error(stream, 400, "Bad Request", &msg);
                    }
                    Err(NpuLoadError::Hardware(msg)) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &msg);
                    }
                }
            } else if head.method == "DELETE" {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                match state.hooks.unload_npu_model() {
                    Ok(()) => {
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            b"{\"loaded\":false}",
                        );
                    }
                    Err(err) => {
                        let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                    }
                }
            } else {
                let _ = write_method_not_allowed(stream);
                return false;
            }
        }
        "/api/v1/npu/detections" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_auth(&head, state) {
                let _ = write_unauthorized(stream);
                return false;
            }
            let json = state.hooks.get_npu_detections().to_json();
            let _ = write_response(stream, 200, "OK", "application/json", None, json.as_bytes());
        }
        "/api/v1/focus/stats" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_auth(&head, state) {
                let _ = write_unauthorized(stream);
                return false;
            }
            match state.hooks.get_focus_stats() {
                Ok(st) => {
                    let body = format!(
                        "{{\"weighted_score\":{},\"total_score\":{},\"peak_cell\":{},\"af_state\":\"{}\"}}",
                        st.weighted_score, st.total_score, st.peak_cell, st.af_state
                    );
                    let _ = write_response(
                        stream,
                        200,
                        "OK",
                        "application/json",
                        None,
                        body.as_bytes(),
                    );
                }
                Err(err) => {
                    let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                }
            }
        }
        "/api/v1/af/sweep" => {
            if head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_admin_auth(stream, &head, state) {
                return false;
            }
            match state.hooks.trigger_af_sweep() {
                Ok(st) => {
                    let body = format!(
                        "{{\"outcome\":\"{}\",\"best_pos\":{},\"best_score\":{},\"steps\":{}}}",
                        st.outcome, st.best_pos, st.best_score, st.steps
                    );
                    let _ = write_response(
                        stream,
                        200,
                        "OK",
                        "application/json",
                        None,
                        body.as_bytes(),
                    );
                }
                Err(err) => write_capability_error(stream, err),
            }
        }
        ONVIF_DEVICE_PATH | ONVIF_MEDIA_PATH | ONVIF_PTZ_PATH => {
            if head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            // Pass straight to `onvif-lite` WITHOUT HTTP Basic middleware so
            // `GetSystemDateAndTime` stays unauthenticated per ONVIF Core Spec §5.12.2
            // and WS-Security `UsernameToken` `PasswordDigest` is verified cleanly.
            let body = match read_bounded_body(stream, &head, MAX_SOAP_BODY_BYTES) {
                Ok(b) => b,
                Err(ParseError::PayloadTooLarge) => {
                    let _ = write_json_error(
                        stream,
                        413,
                        "Payload Too Large",
                        "SOAP request body exceeds 64 KiB limit",
                    );
                    return false;
                }
                Err(ParseError::BadRequest(msg)) => {
                    let _ = write_json_error(stream, 400, "Bad Request", msg);
                    return false;
                }
                Err(_) => return false,
            };
            let req = OnvifRequest {
                path: head.path.as_str(),
                host: head.host.as_deref().unwrap_or(""),
                content_type: head.content_type.as_deref(),
                soap_action: head.soap_action.as_deref(),
                authorization: head.authorization.as_deref(),
                body: &body,
            };
            match state.hooks.handle_onvif(&req) {
                Some((resp, trigger_reboot)) => {
                    let reason = http_reason(resp.status);
                    let _ = write_response(
                        stream,
                        resp.status,
                        reason,
                        resp.content_type,
                        resp.www_authenticate,
                        resp.body.as_bytes(),
                    );
                    return trigger_reboot;
                }
                None => {
                    let _ = write_response(
                        stream,
                        404,
                        "Not Found",
                        "application/json",
                        None,
                        b"{\"error\":\"ONVIF disabled\"}\n",
                    );
                }
            }
        }
        "/api/v1/ptz" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_ptz() {
                    Ok(st) => {
                        let body = format_ptz_status_json(st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => write_capability_error(stream, err),
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                if !state.hooks.has_ptz() {
                    write_capability_error(stream, CapabilityError::NotSupported);
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let cmd = match parse_ptz_command(&body) {
                    Ok(c) => c,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.apply_ptz(cmd) {
                    Ok(st) => {
                        let body = format_ptz_status_json(st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => write_capability_error(stream, err),
                }
            }
        }
        "/api/v1/zoom" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_zoom() {
                    Ok(st) => {
                        let body = format_zoom_status_json(st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => write_capability_error(stream, err),
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                if !state.hooks.has_zoom() {
                    write_capability_error(stream, CapabilityError::NotSupported);
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let cmd = match parse_zoom_command(&body) {
                    Ok(c) => c,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.apply_zoom(cmd) {
                    Ok(st) => {
                        let body = format_zoom_status_json(st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => write_capability_error(stream, err),
                }
            }
        }
        "/api/v1/light" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if head.method == "GET" {
                if !check_auth(&head, state) {
                    let _ = write_unauthorized(stream);
                    return false;
                }
                match state.hooks.get_light() {
                    Ok(st) => {
                        let body = format_light_status_json(st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => write_capability_error(stream, err),
                }
            } else {
                if !check_admin_auth(stream, &head, state) {
                    return false;
                }
                if !state.hooks.has_light() {
                    write_capability_error(stream, CapabilityError::NotSupported);
                    return false;
                }
                let Some(body) = read_json_body_or_respond(stream, &head) else {
                    return false;
                };
                let pct = match parse_light_percent(&body) {
                    Ok(p) => p,
                    Err(msg) => {
                        let _ = write_json_error(stream, 400, "Bad Request", msg);
                        return false;
                    }
                };
                match state.hooks.set_light(pct) {
                    Ok(st) => {
                        let body = format_light_status_json(st);
                        let _ = write_response(
                            stream,
                            200,
                            "OK",
                            "application/json",
                            None,
                            body.as_bytes(),
                        );
                    }
                    Err(err) => write_capability_error(stream, err),
                }
            }
        }
        "/api/v1/diag" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_admin_auth(stream, &head, state) {
                return false;
            }
            let report = state.hooks.collect_diag();
            let _ = write_response(
                stream,
                200,
                "OK",
                "text/plain; charset=utf-8",
                None,
                report.as_bytes(),
            );
        }
        "/api/v1/smoke" => {
            if head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_admin_auth(stream, &head, state) {
                return false;
            }
            if !state.hooks.is_degraded() {
                let _ = write_json_error(
                    stream,
                    409,
                    "Conflict",
                    "hdal-smoke is only allowed in degraded recovery mode",
                );
                return false;
            }
            match state.hooks.run_smoke() {
                Ok(report) => {
                    let _ = write_response(
                        stream,
                        200,
                        "OK",
                        "text/plain; charset=utf-8",
                        None,
                        report.as_bytes(),
                    );
                }
                Err(err) => {
                    let _ = write_json_error(stream, 503, "Service Unavailable", &err);
                }
            }
        }
        "/api/v1/ota/pak" => {
            if head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_admin_auth(stream, &head, state) {
                return false;
            }
            if state.hooks.ota_mtd9_path().is_none() {
                let _ = write_json_error(
                    stream,
                    501,
                    "Not Implemented",
                    "OTA staging disabled (--ota-mtd9-device not configured)",
                );
                return false;
            }
            let Some(content_length) = head.content_length else {
                let _ =
                    write_json_error(stream, 400, "Bad Request", "missing Content-Length header");
                return false;
            };
            if let Err(err) = validate_ota_content_length(content_length) {
                write_ota_error(stream, err);
                return false;
            }
            if state
                .ota_in_progress
                .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
            {
                let _ = write_json_error(
                    stream,
                    409,
                    "Conflict",
                    "another OTA upload is already in progress",
                );
                return false;
            }
            let _busy = OtaBusyGuard(&state.ota_in_progress);
            let _ = stream.set_read_timeout(Some(OTA_IO_TIMEOUT));

            // Honor RFC 9110 `Expect: 100-continue` (sent by `curl --data-binary @file`
            // for bodies > 1 KiB) only after auth, mtd9 config, Content-Length, and busy
            // checks all succeed.
            if head.expect_continue
                && head.buffered_body.is_empty()
                && (stream.write_all(b"HTTP/1.1 100 Continue\r\n\r\n").is_err()
                    || stream.flush().is_err())
            {
                return false;
            }

            let prefix_len = (head.buffered_body.len() as u64).min(content_length) as usize;
            let remaining = content_length - prefix_len as u64;
            let mut body_reader =
                Cursor::new(&head.buffered_body[..prefix_len]).chain(stream.take(remaining));

            match state.hooks.stage_ota(content_length, &mut body_reader) {
                Ok(outcome) => {
                    let body = format!(
                        "{{\"status\":\"staged\",\"crc32\":\"0x{:08x}\",\"bytes\":{},\"partitions\":{},\"next\":\"POST /api/v1/reboot\"}}",
                        outcome.crc32, outcome.bytes, outcome.partitions
                    );
                    let _ = write_response(
                        stream,
                        200,
                        "OK",
                        "application/json",
                        None,
                        body.as_bytes(),
                    );
                }
                Err(err) => {
                    write_ota_error(stream, err);
                }
            }
        }
        "/api/v1/reboot" => {
            if head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_admin_auth(stream, &head, state) {
                return false;
            }
            let _ = write_response(
                stream,
                200,
                "OK",
                "application/json",
                None,
                b"{\"status\":\"rebooting\"}",
            );
            return true;
        }
        _ => {
            let _ = write_response(
                stream,
                404,
                "Not Found",
                "application/json",
                None,
                b"{\"error\":\"not found\"}\n",
            );
        }
    }
    false
}

/// Default JPEG quality for `GET /snapshot.jpg` when `?quality=` is omitted.
pub const DEFAULT_SNAPSHOT_QUALITY: u32 = 90;

/// Parse optional `?quality=<1..=100>` query parameter for `/snapshot.jpg`.
pub fn parse_snapshot_quality(query: Option<&str>) -> Result<u32, &'static str> {
    let Some(q) = query else {
        return Ok(DEFAULT_SNAPSHOT_QUALITY);
    };
    let mut found: Option<u32> = None;
    for pair in q.split('&') {
        if pair.is_empty() {
            continue;
        }
        let (k, v) = pair.split_once('=').unwrap_or((pair, ""));
        if k == "quality" {
            let parsed: u32 = v
                .parse()
                .map_err(|_| "invalid quality parameter (expected integer 1..=100)")?;
            if !(1..=100).contains(&parsed) {
                return Err("quality parameter out of range (expected 1..=100)");
            }
            found = Some(parsed);
        }
    }
    Ok(found.unwrap_or(DEFAULT_SNAPSHOT_QUALITY))
}

/// Parse optional region (`0..=7`) from `DELETE /api/v1/mask/<id>` or `DELETE /api/v1/mask?region=<id>`.
fn parse_npu_model_name(query: Option<&str>) -> String {
    if let Some(q) = query {
        for pair in q.split('&') {
            if let Some((k, v)) = pair.split_once('=')
                && k == "name"
                && !v.is_empty()
                && v.len() <= 64
                && v.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
            {
                return v.to_owned();
            }
        }
    }
    "uploaded.nvtm".to_owned()
}

fn http_reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        400 => "Bad Request",
        401 => "Unauthorized",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        413 => "Payload Too Large",
        500 => "Internal Server Error",
        501 => "Not Implemented",
        503 => "Service Unavailable",
        _ => "Error",
    }
}

fn parse_mask_delete_region(
    path_suffix: Option<&str>,
    query: Option<&str>,
) -> Result<Option<u32>, &'static str> {
    if let Some(raw) = path_suffix {
        let r: u32 = raw
            .parse()
            .map_err(|_| "invalid mask region in path (expected 0..=7)")?;
        if r > 7 {
            return Err("mask region out of range (expected 0..=7)");
        }
        return Ok(Some(r));
    }
    if let Some(q) = query {
        for pair in q.split('&') {
            if pair.is_empty() {
                continue;
            }
            let (k, v) = pair.split_once('=').unwrap_or((pair, ""));
            if k == "region" {
                let r: u32 = v
                    .parse()
                    .map_err(|_| "invalid region query parameter (expected 0..=7)")?;
                if r > 7 {
                    return Err("mask region out of range (expected 0..=7)");
                }
                return Ok(Some(r));
            }
        }
    }
    Ok(None)
}

fn read_json_body_or_respond(stream: &mut TcpStream, head: &ParsedHead) -> Option<Vec<u8>> {
    match read_small_body(stream, head) {
        Ok(b) => Some(b),
        Err(ParseError::PayloadTooLarge) => {
            let _ = write_json_error(stream, 413, "Payload Too Large", "request body too large");
            None
        }
        Err(ParseError::BadRequest(msg)) => {
            let _ = write_json_error(stream, 400, "Bad Request", msg);
            None
        }
        Err(_) => None,
    }
}

fn write_capability_error(stream: &mut TcpStream, err: CapabilityError) {
    match err {
        CapabilityError::NotSupported => {
            let _ = write_json_error(
                stream,
                501,
                "Not Implemented",
                "not supported on this hardware",
            );
        }
        CapabilityError::InvalidInput(msg) => {
            let _ = write_json_error(stream, 400, "Bad Request", &msg);
        }
        CapabilityError::Hardware(msg) => {
            let _ = write_json_error(stream, 503, "Service Unavailable", &msg);
        }
    }
}

fn write_ota_error(stream: &mut TcpStream, err: OtaError) {
    match err {
        OtaError::BadRequest(msg) => {
            let _ = write_json_error(stream, 400, "Bad Request", &msg);
        }
        OtaError::PayloadTooLarge(msg) => {
            let _ = write_json_error(stream, 413, "Payload Too Large", &msg);
        }
        OtaError::Internal(msg) => {
            let _ = write_json_error(stream, 500, "Internal Server Error", &msg);
        }
    }
}

fn write_json_error(
    stream: &mut TcpStream,
    status: u16,
    reason: &str,
    msg: &str,
) -> io::Result<()> {
    let escaped = escape_json_str(msg);
    let body = format!("{{\"error\":\"{escaped}\"}}");
    write_response(
        stream,
        status,
        reason,
        "application/json",
        None,
        body.as_bytes(),
    )
}

fn write_unauthorized(stream: &mut TcpStream) -> io::Result<()> {
    write_response(
        stream,
        401,
        "Unauthorized",
        "application/json",
        Some(WWW_AUTHENTICATE),
        b"{\"error\":\"unauthorized\"}\n",
    )
}

fn write_method_not_allowed(stream: &mut TcpStream) -> io::Result<()> {
    write_response(
        stream,
        405,
        "Method Not Allowed",
        "application/json",
        None,
        b"{\"error\":\"method not allowed\"}\n",
    )
}

fn write_response(
    stream: &mut TcpStream,
    status: u16,
    reason: &str,
    content_type: &str,
    www_authenticate: Option<&str>,
    body: &[u8],
) -> io::Result<()> {
    let mut header = String::with_capacity(256);
    use std::fmt::Write as _;
    let _ = write!(
        header,
        "HTTP/1.1 {status} {reason}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n",
        body.len()
    );
    if let Some(auth_hdr) = www_authenticate {
        let _ = write!(header, "WWW-Authenticate: {auth_hdr}\r\n");
    }
    header.push_str("\r\n");
    stream.write_all(header.as_bytes())?;
    stream.write_all(body)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FakeHooks {
        jpeg: Mutex<Result<Vec<u8>, String>>,
        last_quality: Mutex<Option<u32>>,
        ir: Mutex<IrStatusView>,
    }

    impl HttpHooks for FakeHooks {
        fn capture_snapshot(&self, quality: u32) -> Result<Vec<u8>, String> {
            *self.last_quality.lock().unwrap() = Some(quality);
            self.jpeg.lock().unwrap().clone()
        }

        fn rtsp_stats(&self) -> (u64, u64) {
            (1, 2)
        }

        fn get_ir(&self) -> Result<IrStatusView, String> {
            Ok(*self.ir.lock().unwrap())
        }

        fn set_ir(&self, update: IrUpdate) -> Result<IrStatusView, String> {
            let mut st = self.ir.lock().unwrap();
            if let Some(m) = update.mode {
                st.mode = m;
                st.is_night = m == IrModeArg::Night;
            }
            if let Some(p) = update.led_percent {
                st.led_percent = p;
            }
            st.pwm_duty_ns = if st.is_night {
                u32::from(st.led_percent) * 100
            } else {
                0
            };
            Ok(*st)
        }

        fn collect_diag(&self) -> String {
            "diag-ok\n".to_owned()
        }

        fn run_smoke(&self) -> Result<String, String> {
            Ok("smoke-ok\n".to_owned())
        }

        fn ota_mtd9_path(&self) -> Option<&Path> {
            None
        }

        fn request_reboot(&self) {}
    }

    fn http_raw(addr: SocketAddr, req: &str) -> (u16, String, Vec<u8>) {
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        s.write_all(req.as_bytes()).unwrap();
        let mut resp = Vec::new();
        s.read_to_end(&mut resp).unwrap();
        let split = find_crlf_crlf(&resp).expect("response has header/body boundary");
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

    #[test]
    fn validates_jpeg_bounds_and_markers() {
        assert!(is_valid_jpeg(&[0xFF, 0xD8, 0xFF, 0xD9]));
        assert!(!is_valid_jpeg(&[0xFF, 0xD8, 0xFF]));
        assert!(!is_valid_jpeg(&[0x00, 0xD8, 0xFF, 0xD9]));
        assert!(!is_valid_jpeg(&[0xFF, 0xD8, 0x00, 0xD9]));
    }

    #[test]
    fn http_endpoints_auth_and_error_handling() {
        let metrics = Arc::new(DaemonMetrics::new(
            "nvt_sen_imx415".to_owned(),
            IrModeArg::Auto,
            100,
        ));
        let hooks = Arc::new(FakeHooks {
            jpeg: Mutex::new(Ok(vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x02, 0xFF, 0xD9])),
            last_quality: Mutex::new(None),
            ir: Mutex::new(IrStatusView {
                mode: IrModeArg::Auto,
                is_night: false,
                led_percent: 100,
                pwm_duty_ns: 0,
            }),
        });
        let shutdown = Arc::new(AtomicBool::new(false));
        let auth = Some(BasicAuth::new("admin", "secret"));
        let srv = HttpServerHandle::start(
            "127.0.0.1:0".parse().unwrap(),
            metrics,
            auth,
            false,
            hooks.clone(),
            shutdown,
        )
        .unwrap();
        let addr = srv.local_addr();
        // "admin:secret" in base64 = "YWRtaW46c2VjcmV0"
        let auth_hdr = "Basic YWRtaW46c2VjcmV0";

        let (code, _, body) = http_raw(addr, "GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        assert!(
            String::from_utf8(body)
                .unwrap()
                .contains("\"status\":\"ok\"")
        );

        let (code, head, body) = http_raw(addr, "GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 200);
        assert!(head.contains("text/plain; version=0.0.4"));
        assert!(
            String::from_utf8(body)
                .unwrap()
                .contains("argus_rl_rss_bytes ")
        );

        let (code, head, _) = http_raw(
            addr,
            "GET /snapshot.jpg HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 401);
        assert!(head.contains("WWW-Authenticate: Basic realm=\"argus-rl\""));

        let (code, head, body) = http_raw(
            addr,
            &format!(
                "GET /snapshot.jpg HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(head.contains("Content-Type: image/jpeg"));
        assert!(is_valid_jpeg(&body));
        assert_eq!(*hooks.last_quality.lock().unwrap(), Some(90));

        // Explicit ?quality=95 passes through; invalid quality returns 400.
        let (code, _, body) = http_raw(
            addr,
            &format!(
                "GET /snapshot.jpg?quality=95 HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 200);
        assert!(is_valid_jpeg(&body));
        assert_eq!(*hooks.last_quality.lock().unwrap(), Some(95));

        for bad_q in ["0", "101", "abc", ""] {
            let (code, _, _) = http_raw(
                addr,
                &format!(
                    "GET /snapshot.jpg?quality={bad_q} HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
                ),
            );
            assert_eq!(code, 400, "expected 400 for quality={bad_q}");
        }

        *hooks.jpeg.lock().unwrap() = Ok(vec![1, 2, 3, 4]);
        let (code, _, _) = http_raw(
            addr,
            &format!(
                "GET /snapshot.jpg HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 503);

        // /api/v1/smoke in live (non-degraded) mode -> 409 Conflict
        let (code, _, _) = http_raw(
            addr,
            &format!(
                "POST /api/v1/smoke HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\n\r\n"
            ),
        );
        assert_eq!(code, 409);

        // /api/v1/ota/pak when unconfigured -> 501 Not Implemented
        let (code, _, _) = http_raw(
            addr,
            &format!(
                "POST /api/v1/ota/pak HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: 2048\r\n\r\n"
            ),
        );
        assert_eq!(code, 501);

        let (code, _, _) = http_raw(addr, "GET /api/v1/ir HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert_eq!(code, 401);

        let payload = r#"{"mode":"night","led_percent":60}"#;
        let (code, _, body) = http_raw(
            addr,
            &format!(
                "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{payload}",
                payload.len()
            ),
        );
        assert_eq!(code, 200);
        let txt = String::from_utf8(body).unwrap();
        assert!(txt.contains("\"mode\":\"night\""));
        assert!(txt.contains("\"led_percent\":60"));
        assert!(txt.contains("\"pwm_duty_ns\":6000"));

        let bad = r#"{"mode":"bogus"}"#;
        let (code, _, _) = http_raw(
            addr,
            &format!(
                "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nAuthorization: {auth_hdr}\r\nContent-Length: {}\r\n\r\n{bad}",
                bad.len()
            ),
        );
        assert_eq!(code, 400);

        srv.stop_and_join();
    }

    #[test]
    fn read_http_head_preserves_body_crossing_max_header_bytes() {
        // Construct a valid header ending just below MAX_HEADER_BYTES (8192)
        // followed by a 400-byte body so the final 1024-byte read crosses 8192.
        let body = vec![b'X'; 400];
        let prefix = format!(
            "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\nX-Pad: ",
            body.len()
        );
        // Header total length including `\r\n\r\n` = 8100 (<= 8192).
        let pad_len = 8100 - prefix.len() - 4;
        let mut raw = Vec::with_capacity(8100 + body.len());
        raw.extend_from_slice(prefix.as_bytes());
        raw.resize(raw.len() + pad_len, b'A');
        raw.extend_from_slice(b"\r\n\r\n");
        assert_eq!(raw.len(), 8100);
        raw.extend_from_slice(&body);

        let mut cursor = Cursor::new(raw);
        let deadline = Instant::now() + Duration::from_secs(5);
        let head = match read_http_head_with_deadline(&mut cursor, deadline, |_, _| {}) {
            Ok(h) => h,
            Err(_) => panic!("valid 8100-byte header must parse"),
        };
        assert_eq!(head.method, "POST");
        assert_eq!(head.path, "/api/v1/ir");
        assert_eq!(head.content_length, Some(400));

        // Combine buffered body + any remaining unread bytes from the stream:
        // zero body bytes may be lost!
        let mut full_body = head.buffered_body;
        cursor.read_to_end(&mut full_body).unwrap();
        assert_eq!(full_body, body);

        // A header whose `\r\n\r\n` ends at byte 8193 (> MAX_HEADER_BYTES) must still be rejected.
        let mut oversize = Vec::new();
        oversize.extend_from_slice(b"GET /healthz HTTP/1.1\r\nX-Pad: ");
        oversize.resize(MAX_HEADER_BYTES - 3, b'B');
        oversize.extend_from_slice(b"\r\n\r\n");
        assert!(oversize.len() > MAX_HEADER_BYTES);
        assert!(matches!(
            read_http_head_with_deadline(&mut Cursor::new(oversize), deadline, |_, _| {}),
            Err(ParseError::HeaderTooLarge)
        ));
    }

    #[test]
    fn read_http_head_enforces_total_header_deadline_against_slowloris() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();

        let client = thread::spawn(move || {
            let mut c = TcpStream::connect(addr).unwrap();
            // Trickle 1 byte every 40 ms — would bypass a per-read timeout > 40 ms,
            // but MUST fail promptly under a 120 ms total header deadline!
            for &b in b"GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n" {
                if c.write_all(&[b]).is_err() {
                    break;
                }
                thread::sleep(Duration::from_millis(40));
            }
        });

        let (mut srv_stream, _) = listener.accept().unwrap();
        let t0 = Instant::now();
        let deadline = t0 + Duration::from_millis(120);
        let res = read_http_head_with_deadline(&mut srv_stream, deadline, |s, rem| {
            let _ = s.set_read_timeout(Some(rem));
        });
        let elapsed = t0.elapsed();
        drop(srv_stream);
        let _ = client.join();

        assert!(matches!(res, Err(ParseError::Closed)));
        assert!(
            elapsed < Duration::from_millis(500),
            "slowloris header read should abort near 120 ms deadline, took {elapsed:?}"
        );
    }

    #[test]
    fn unauthenticated_admin_endpoints_fail_closed_unless_explicitly_allowed() {
        let metrics = Arc::new(DaemonMetrics::new(
            "nvt_sen_imx415".to_owned(),
            IrModeArg::Auto,
            100,
        ));
        let hooks = Arc::new(FakeHooks {
            jpeg: Mutex::new(Ok(vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x02, 0xFF, 0xD9])),
            last_quality: Mutex::new(None),
            ir: Mutex::new(IrStatusView {
                mode: IrModeArg::Auto,
                is_night: false,
                led_percent: 100,
                pwm_duty_ns: 0,
            }),
        });
        let shutdown = Arc::new(AtomicBool::new(false));
        let srv = HttpServerHandle::start(
            "127.0.0.1:0".parse().unwrap(),
            Arc::clone(&metrics),
            None,
            false,
            Arc::clone(&hooks),
            Arc::clone(&shutdown),
        )
        .unwrap();
        let addr = srv.local_addr();

        // Read-only endpoints remain accessible when auth is unset.
        for path in [
            "/healthz",
            "/metrics",
            "/snapshot.jpg",
            "/api/v1/motion",
            "/api/v1/ir",
        ] {
            let (code, _, _) = http_raw(
                addr,
                &format!("GET {path} HTTP/1.1\r\nHost: localhost\r\n\r\n"),
            );
            assert_eq!(
                code, 200,
                "read-only GET {path} should succeed without auth"
            );
        }

        // All 18 admin/mutating endpoints MUST fail closed with 403 Forbidden.
        let admin_reqs = [
            "GET /api/v1/diag HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "POST /api/v1/smoke HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "POST /api/v1/ota/pak HTTP/1.1\r\nHost: localhost\r\nContent-Length: 2048\r\n\r\n",
            "POST /api/v1/reboot HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "POST /api/v1/ir HTTP/1.1\r\nHost: localhost\r\nContent-Length: 16\r\n\r\n{\"mode\":\"night\"}",
            "POST /api/v1/auth HTTP/1.1\r\nHost: localhost\r\nContent-Length: 16\r\n\r\n{\"pass\":\"newpw\"}",
            "POST /api/v1/motion/config HTTP/1.1\r\nHost: localhost\r\nContent-Length: 22\r\n\r\n{\"block_threshold\":25}",
            "POST /api/v1/image HTTP/1.1\r\nHost: localhost\r\nContent-Length: 18\r\n\r\n{\"brightness\":110}",
            "POST /api/v1/video HTTP/1.1\r\nHost: localhost\r\nContent-Length: 32\r\n\r\n{\"stream\":\"main\",\"gop\":50}",
            "POST /api/v1/mask HTTP/1.1\r\nHost: localhost\r\nContent-Length: 52\r\n\r\n{\"region\":0,\"x\":0,\"y\":0,\"width\":10,\"height\":10}",
            "DELETE /api/v1/mask HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "DELETE /api/v1/mask/0 HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "POST /api/v1/npu/model HTTP/1.1\r\nHost: localhost\r\nContent-Length: 32\r\n\r\n",
            "DELETE /api/v1/npu/model HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "POST /api/v1/af/sweep HTTP/1.1\r\nHost: localhost\r\n\r\n",
            "POST /api/v1/ptz HTTP/1.1\r\nHost: localhost\r\nContent-Length: 17\r\n\r\n{\"action\":\"stop\"}",
            "POST /api/v1/zoom HTTP/1.1\r\nHost: localhost\r\nContent-Length: 17\r\n\r\n{\"action\":\"stop\"}",
            "POST /api/v1/light HTTP/1.1\r\nHost: localhost\r\nContent-Length: 14\r\n\r\n{\"percent\":50}",
        ];
        for req in admin_reqs {
            let (code, _, body) = http_raw(addr, req);
            assert_eq!(code, 403, "expected 403 for {req}");
            let body_str = String::from_utf8(body).unwrap();
            assert!(
                body_str.contains("--allow-unauthenticated-admin"),
                "expected clear hint in 403 body: {body_str}"
            );
        }

        srv.stop_and_join();

        // With `allow_unauthenticated_admin = true`, admin endpoints are allowed.
        let srv_allow = HttpServerHandle::start(
            "127.0.0.1:0".parse().unwrap(),
            metrics,
            None,
            true,
            hooks,
            Arc::new(AtomicBool::new(false)),
        )
        .unwrap();
        let addr_allow = srv_allow.local_addr();
        let (code, _, _) = http_raw(
            addr_allow,
            "GET /api/v1/diag HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        let (code, _, _) = http_raw(
            addr_allow,
            "POST /api/v1/reboot HTTP/1.1\r\nHost: localhost\r\n\r\n",
        );
        assert_eq!(code, 200);
        srv_allow.stop_and_join();
    }

    #[test]
    fn work_queue_close_aborts_queued_connections_instead_of_draining() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let _client = TcpStream::connect(addr).unwrap();
        let (server_stream, _) = listener.accept().unwrap();

        let q = WorkQueue::new();
        q.try_push(server_stream).unwrap();
        q.close();
        assert!(
            q.pop().is_none(),
            "closed WorkQueue must abort queued connections instead of serving them"
        );
    }
}
