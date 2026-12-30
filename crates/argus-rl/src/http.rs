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
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use rtsp_server::BasicAuth;

use crate::cli::IrModeArg;
use crate::ir_json::{IrUpdate, format_ir_status_json, parse_ir_update};
use crate::metrics::{DaemonMetrics, escape_json_str};
use crate::net::{bind_tcp_with_ipv6_fallback, configure_client_socket, poll_readable};
use crate::ota::{OtaError, stage_ota_pak, validate_ota_content_length};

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

    /// Read current IR state.
    fn get_ir(&self) -> Result<IrStatusView, String>;

    /// Apply an IR mode and/or LED brightness update and return the updated state.
    fn set_ir(&self, update: IrUpdate) -> Result<IrStatusView, String>;

    /// Collect a bounded `text/plain` device diagnostics bundle.
    fn collect_diag(&self) -> String;

    /// Run `hdal-smoke --frames 50` (invoked only in degraded recovery mode).
    fn run_smoke(&self) -> Result<String, String>;

    /// Target `/dev/mtd9` device (or host test file) for `POST /api/v1/ota/pak`.
    fn ota_mtd9_path(&self) -> Option<&Path>;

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
    auth: Option<BasicAuth>,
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
            if let Some(s) = q.pop_front() {
                return Some(s);
            }
            if self.closed.load(Ordering::Acquire) {
                return None;
            }
            q = self.cvar.wait(q).unwrap_or_else(|e| e.into_inner());
        }
    }

    fn close(&self) {
        let _q = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        self.closed.store(true, Ordering::Release);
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
        hooks: Arc<H>,
        shutdown: Arc<AtomicBool>,
    ) -> io::Result<Self> {
        let (listener, local_addr) = bind_tcp_with_ipv6_fallback(bind_addr)?;
        listener.set_nonblocking(true)?;

        let state = Arc::new(ServerState {
            metrics,
            auth,
            hooks,
            ota_in_progress: AtomicBool::new(false),
        });
        let work_queue = Arc::new(WorkQueue::new());

        let mut workers = Vec::with_capacity(HTTP_WORKERS);
        for idx in 0..HTTP_WORKERS {
            let q = Arc::clone(&work_queue);
            let st = Arc::clone(&state);
            let handle = thread::Builder::new()
                .name(format!("http-w{idx}"))
                .stack_size(HTTP_THREAD_STACK_BYTES)
                .spawn(move || {
                    while let Some(stream) = q.pop() {
                        handle_connection(stream, &st);
                    }
                })?;
            workers.push(handle);
        }

        let accept_shutdown = Arc::clone(&shutdown);
        let accept_queue = Arc::clone(&work_queue);
        let accept_thread = thread::Builder::new()
            .name("http-accept".to_owned())
            .stack_size(HTTP_THREAD_STACK_BYTES)
            .spawn(move || accept_loop(listener, accept_shutdown, accept_queue))?;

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
        if let Some(t) = self.accept_thread.take() {
            let _ = t.join();
        }
        self.work_queue.close();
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
    let mut buf = Vec::with_capacity(1024);
    let mut tmp = [0u8; 1024];

    let header_end = loop {
        if let Some(pos) = find_crlf_crlf(&buf) {
            break pos;
        }
        if buf.len() >= MAX_HEADER_BYTES {
            return Err(ParseError::HeaderTooLarge);
        }
        match stream.read(&mut tmp) {
            Ok(0) => return Err(ParseError::Closed),
            Ok(n) => {
                let to_take = n.min(MAX_HEADER_BYTES - buf.len());
                buf.extend_from_slice(&tmp[..to_take]);
                if to_take < n && find_crlf_crlf(&buf).is_none() {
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
        if name.eq_ignore_ascii_case("authorization") {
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
        authorization,
        content_length,
        expect_continue,
        buffered_body,
    })
}

fn read_small_body(stream: &mut TcpStream, head: &ParsedHead) -> Result<Vec<u8>, ParseError> {
    let content_length = head.content_length.unwrap_or(0);
    if content_length > MAX_BODY_BYTES as u64 {
        return Err(ParseError::PayloadTooLarge);
    }
    let content_length = content_length as usize;
    let mut body = Vec::with_capacity(content_length);
    if content_length > 0 {
        let take = head.buffered_body.len().min(content_length);
        body.extend_from_slice(&head.buffered_body[..take]);
        let mut tmp = [0u8; 1024];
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

fn check_auth(head: &ParsedHead, auth: Option<&BasicAuth>) -> bool {
    let Some(expected) = auth else {
        return true;
    };
    expected.verify_header(head.authorization.as_deref())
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
            let body = state.metrics.format_prometheus(rtsp_clients, rtsp_dropped);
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
            if !check_auth(&head, state.auth.as_ref()) {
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
            if !check_auth(&head, state.auth.as_ref()) {
                let _ = write_unauthorized(stream);
                return false;
            }
            let body = state.metrics.format_motion_json();
            let _ = write_response(stream, 200, "OK", "application/json", None, body.as_bytes());
        }
        "/api/v1/ir" => {
            if head.method != "GET" && head.method != "POST" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_auth(&head, state.auth.as_ref()) {
                let _ = write_unauthorized(stream);
                return false;
            }
            if head.method == "GET" {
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
        "/api/v1/diag" => {
            if head.method != "GET" {
                let _ = write_method_not_allowed(stream);
                return false;
            }
            if !check_auth(&head, state.auth.as_ref()) {
                let _ = write_unauthorized(stream);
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
            if !check_auth(&head, state.auth.as_ref()) {
                let _ = write_unauthorized(stream);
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
            if !check_auth(&head, state.auth.as_ref()) {
                let _ = write_unauthorized(stream);
                return false;
            }
            let Some(mtd9_path) = state.hooks.ota_mtd9_path() else {
                let _ = write_json_error(
                    stream,
                    501,
                    "Not Implemented",
                    "OTA staging disabled (--ota-mtd9-device not configured)",
                );
                return false;
            };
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

            match stage_ota_pak(mtd9_path, content_length, &mut body_reader) {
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
            if !check_auth(&head, state.auth.as_ref()) {
                let _ = write_unauthorized(stream);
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
}
