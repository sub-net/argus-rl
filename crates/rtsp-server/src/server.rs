//! RFC 2326 RTSP 1.0 over TCP interleaved server (`OPTIONS`, `DESCRIBE`, `SETUP`,
//! `PLAY`, `TEARDOWN`, `GET_PARAMETER`) with multi-track (`trackID=0` video +
//! optional `trackID=1` RFC 3640 AAC audio) session support.

use std::collections::HashMap;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Shutdown, SocketAddr, SocketAddrV4, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::annexb::Codec;
use crate::auth::BasicAuth;
use crate::rtcp::{DEFAULT_RTCP_SR_INTERVAL, NtpClockAnchor, encode_interleaved_sr};
use crate::rtp::{
    AacRtpPacketizer, DEFAULT_MTU, RtpPacketizer, timestamp_us_to_rtp_90khz,
    timestamp_us_to_rtp_clock,
};
use crate::sdp::AudioCodec;
use crate::track::{
    AudioTrackHandle, DEFAULT_CLIENT_QUEUE_CAPACITY, OnPlayCallback, PopItem, RtspMetrics,
    TrackHandle, TrackState, TrackSubscription,
};

/// Default maximum concurrent RTSP client connections.
pub const DEFAULT_MAX_CLIENTS: usize = 8;

/// Maximum allowed RTSP request header size (8 KiB) to guard 75 MiB RAM.
const MAX_HEADER_BYTES: usize = 8 * 1024;

/// Maximum allowed RTSP request body size (4 KiB).
const MAX_BODY_BYTES: usize = 4 * 1024;

/// Socket read/write timeouts during handshake and streaming.
const HANDSHAKE_READ_TIMEOUT: Duration = Duration::from_secs(10);
const PLAY_READ_TIMEOUT: Duration = Duration::from_millis(500);
const SOCKET_WRITE_TIMEOUT: Duration = Duration::from_secs(5);
const ACCEPT_POLL_INTERVAL: Duration = Duration::from_millis(25);
const SENDER_WAIT_INTERVAL: Duration = Duration::from_millis(50);

/// Small thread stack (192 KiB) appropriate for single-core Cortex-A9 / 75 MiB RAM.
const WORKER_STACK_BYTES: usize = 192 * 1024;

/// Configuration for `RtspServer`.
#[derive(Debug, Clone)]
pub struct RtspConfig {
    /// Listen address (e.g. `"[::]:554"` — automatically falls back to `0.0.0.0:554`
    /// if IPv6 is unavailable on the kernel).
    pub bind_addr: String,
    /// Optional HTTP Basic authentication credentials.
    pub auth: Option<BasicAuth>,
    /// Maximum concurrent client TCP connections (default `8`).
    pub max_clients: usize,
    /// Per-client bounded frame queue capacity (default `16`).
    pub client_queue_capacity: usize,
    /// Maximum RTP packet size in bytes (default `1400`).
    pub mtu: usize,
}

impl Default for RtspConfig {
    fn default() -> Self {
        Self {
            bind_addr: "[::]:554".to_owned(),
            auth: None,
            max_clients: DEFAULT_MAX_CLIENTS,
            client_queue_capacity: DEFAULT_CLIENT_QUEUE_CAPACITY,
            mtu: DEFAULT_MTU,
        }
    }
}

/// Bind a TCP listener, automatically falling back from IPv6 (`[::]:port`) to IPv4
/// (`0.0.0.0:port`) if IPv6 is unavailable on the host kernel.
pub fn bind_tcp_with_v6_fallback(addr: &str) -> io::Result<TcpListener> {
    if let Ok(SocketAddr::V6(v6)) = addr.parse::<SocketAddr>() {
        match TcpListener::bind(v6) {
            Ok(listener) => return Ok(listener),
            Err(err) if is_v6_unavailable(&err) => {
                let v4 = SocketAddrV4::new(std::net::Ipv4Addr::UNSPECIFIED, v6.port());
                return TcpListener::bind(v4);
            }
            Err(err) => return Err(err),
        }
    }
    TcpListener::bind(addr)
}

fn is_v6_unavailable(err: &io::Error) -> bool {
    if matches!(
        err.kind(),
        io::ErrorKind::AddrNotAvailable | io::ErrorKind::Unsupported
    ) {
        return true;
    }
    // Linux errno: EAFNOSUPPORT = 97, EPROTONOSUPPORT = 93
    matches!(err.raw_os_error(), Some(97 | 93))
}

/// Builder for configuring streams and binding an `RtspServer`.
pub struct RtspServerBuilder {
    config: RtspConfig,
    rtcp_sr_interval: Duration,
    metrics: Arc<RtspMetrics>,
    tracks: HashMap<String, Arc<TrackState>>,
}

impl RtspServerBuilder {
    pub fn new(config: RtspConfig) -> Self {
        Self {
            config,
            rtcp_sr_interval: DEFAULT_RTCP_SR_INTERVAL,
            metrics: Arc::new(RtspMetrics::new()),
            tracks: HashMap::new(),
        }
    }

    /// Override the periodic RFC 3550 RTCP Sender Report interval (default `5 s`).
    ///
    /// Video SRs are always also emitted on every IDR keyframe, and audio SRs are
    /// emitted on the first audio frame so clients achieve immediate A/V sync.
    pub fn with_rtcp_sr_interval(mut self, interval: Duration) -> Self {
        self.rtcp_sr_interval = interval.max(Duration::from_millis(1));
        self
    }

    /// Register a video-only stream (e.g. `"sub"` for H.264).
    ///
    /// Returns a cloneable, thread-safe `TrackHandle` for the video encoder pull thread.
    pub fn add_track(
        &mut self,
        name: impl AsRef<str>,
        codec: Codec,
        on_play: Option<OnPlayCallback>,
    ) -> TrackHandle {
        let normalized = normalize_track_name(name.as_ref());
        let state = Arc::new(TrackState::new(
            normalized.clone(),
            codec,
            self.config.client_queue_capacity,
            on_play,
            None,
            Arc::clone(&self.metrics),
        ));
        self.tracks.insert(normalized, Arc::clone(&state));
        TrackHandle { inner: state }
    }

    /// Register a dual-track stream carrying video (`trackID=0`) AND RFC 3640 AAC audio
    /// (`trackID=1`, e.g. `AudioCodec::aac_lc_16k_mono()` on `"/main"`).
    ///
    /// Single-track clients that only `SETUP` `trackID=0` (e.g. `go2rtc` with `?video`)
    /// continue to work seamlessly.
    pub fn add_track_with_audio(
        &mut self,
        name: impl AsRef<str>,
        codec: Codec,
        on_play: Option<OnPlayCallback>,
        audio_codec: AudioCodec,
    ) -> (TrackHandle, AudioTrackHandle) {
        let normalized = normalize_track_name(name.as_ref());
        let state = Arc::new(TrackState::new(
            normalized.clone(),
            codec,
            self.config.client_queue_capacity,
            on_play,
            Some(audio_codec),
            Arc::clone(&self.metrics),
        ));
        let audio = AudioTrackHandle {
            inner: Arc::clone(state.audio_state().expect("audio track configured")),
        };
        self.tracks.insert(normalized, Arc::clone(&state));
        (TrackHandle { inner: state }, audio)
    }

    /// Return the shared server metrics before binding.
    pub fn metrics(&self) -> Arc<RtspMetrics> {
        Arc::clone(&self.metrics)
    }

    /// Bind the TCP listener and construct a ready-to-run `RtspServer`.
    pub fn bind(self, shutdown: Arc<AtomicBool>) -> io::Result<RtspServer> {
        let listener = bind_tcp_with_v6_fallback(&self.config.bind_addr)?;
        listener.set_nonblocking(true)?;
        let local_addr = listener.local_addr()?;

        let shared = Arc::new(ServerShared {
            auth: self.config.auth,
            max_clients: self.config.max_clients.max(1),
            mtu: self.config.mtu,
            rtcp_sr_interval: self.rtcp_sr_interval,
            tracks: self.tracks,
            metrics: self.metrics,
            shutdown,
            active_conns: AtomicUsize::new(0),
            next_session: AtomicU32::new(0x1000_0001),
            next_ssrc: AtomicU32::new(0x4152_4701), // "ARG\x01"
        });

        Ok(RtspServer {
            listener,
            local_addr,
            shared,
        })
    }
}

struct ServerShared {
    auth: Option<BasicAuth>,
    max_clients: usize,
    mtu: usize,
    rtcp_sr_interval: Duration,
    tracks: HashMap<String, Arc<TrackState>>,
    metrics: Arc<RtspMetrics>,
    shutdown: Arc<AtomicBool>,
    active_conns: AtomicUsize,
    next_session: AtomicU32,
    next_ssrc: AtomicU32,
}

impl ServerShared {
    fn try_acquire_conn(self: &Arc<Self>) -> Option<ConnSlotGuard> {
        let mut cur = self.active_conns.load(Ordering::Relaxed);
        loop {
            if cur >= self.max_clients {
                return None;
            }
            match self.active_conns.compare_exchange_weak(
                cur,
                cur + 1,
                Ordering::AcqRel,
                Ordering::Relaxed,
            ) {
                Ok(_) => {
                    return Some(ConnSlotGuard {
                        shared: Arc::clone(self),
                    });
                }
                Err(actual) => cur = actual,
            }
        }
    }
}

struct ConnSlotGuard {
    shared: Arc<ServerShared>,
}

impl Drop for ConnSlotGuard {
    fn drop(&mut self) {
        self.shared.active_conns.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Bound RTSP 1.0 over TCP interleaved server.
pub struct RtspServer {
    listener: TcpListener,
    local_addr: SocketAddr,
    shared: Arc<ServerShared>,
}

impl RtspServer {
    pub fn builder(config: RtspConfig) -> RtspServerBuilder {
        RtspServerBuilder::new(config)
    }

    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    pub fn metrics(&self) -> Arc<RtspMetrics> {
        Arc::clone(&self.shared.metrics)
    }

    /// Spawn the accept loop on a dedicated OS thread and return a join handle.
    pub fn spawn(self) -> io::Result<RtspServerHandle> {
        let local_addr = self.local_addr;
        let metrics = self.metrics();
        let shutdown = Arc::clone(&self.shared.shutdown);
        let thread = thread::Builder::new()
            .name("rtsp-accept".to_owned())
            .stack_size(WORKER_STACK_BYTES)
            .spawn(move || self.run())?;
        Ok(RtspServerHandle {
            local_addr,
            metrics,
            shutdown,
            thread: Some(thread),
        })
    }

    /// Run the blocking accept loop until `shutdown` becomes `true`.
    ///
    /// Cleanly closes all active subscribers and joins all client worker threads
    /// before returning.
    pub fn run(self) {
        let mut workers: Vec<JoinHandle<()>> = Vec::new();

        while !self.shared.shutdown.load(Ordering::Relaxed) {
            workers.retain(|h| !h.is_finished());

            match self.listener.accept() {
                Ok((stream, _peer)) => {
                    // Acquire connection slot BEFORE spawning a worker thread to prevent
                    // thread-burst stack OOM DoS on low-RAM embedded targets (Grok H3).
                    let Some(slot) = self.shared.try_acquire_conn() else {
                        drop(stream);
                        continue;
                    };
                    let shared = Arc::clone(&self.shared);
                    match thread::Builder::new()
                        .name("rtsp-client".to_owned())
                        .stack_size(WORKER_STACK_BYTES)
                        .spawn(move || handle_client(stream, shared, slot))
                    {
                        Ok(h) => workers.push(h),
                        Err(_) => {
                            // Closure (and its owned `stream` + `slot`) is dropped here.
                        }
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    thread::sleep(ACCEPT_POLL_INTERVAL);
                }
                Err(_) => {
                    thread::sleep(ACCEPT_POLL_INTERVAL);
                }
            }
        }

        for track in self.shared.tracks.values() {
            track.close_all_subscribers();
        }
        for w in workers {
            let _ = w.join();
        }
    }
}

/// Handle to a background `RtspServer` thread.
pub struct RtspServerHandle {
    local_addr: SocketAddr,
    metrics: Arc<RtspMetrics>,
    shutdown: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl RtspServerHandle {
    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    pub fn metrics(&self) -> Arc<RtspMetrics> {
        Arc::clone(&self.metrics)
    }

    /// Request shutdown and wait for the accept loop and all client connections to close.
    pub fn shutdown_and_join(mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for RtspServerHandle {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

// ---------------------------------------------------------------------------
// Per-client RTSP 1.0 session state machine
// ---------------------------------------------------------------------------

struct RtspRequest {
    method: String,
    uri: String,
    headers: HashMap<String, String>,
}

impl RtspRequest {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers.get(name).map(String::as_str)
    }

    fn cseq(&self) -> &str {
        self.header("cseq").unwrap_or("0")
    }
}

enum ReadReqResult {
    Request(RtspRequest),
    Timeout,
    Eof,
    BadRequest,
}

#[derive(Debug, Clone)]
struct TrackSetup {
    control_url: String,
    rtp_channel: u8,
    rtcp_channel: u8,
    ssrc: u32,
}

#[inline]
fn channels_overlap(rtp: u8, rtcp: u8, other: &TrackSetup) -> bool {
    rtp == other.rtp_channel
        || rtp == other.rtcp_channel
        || rtcp == other.rtp_channel
        || rtcp == other.rtcp_channel
}

#[inline]
fn session_header_matches(req: &RtspRequest, expected_sid: &str) -> bool {
    match req.header("session") {
        None => true,
        Some(raw) => raw.split(';').next().unwrap_or("").trim() == expected_sid,
    }
}

fn handle_client(stream: TcpStream, shared: Arc<ServerShared>, _slot: ConnSlotGuard) {
    let _ = stream.set_nonblocking(false);
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(HANDSHAKE_READ_TIMEOUT));
    let _ = stream.set_write_timeout(Some(SOCKET_WRITE_TIMEOUT));

    let Ok(read_stream) = stream.try_clone() else {
        let _ = stream.shutdown(Shutdown::Both);
        return;
    };
    let mut reader = BufReader::with_capacity(4096, read_stream);
    let writer = Arc::new(Mutex::new(stream));

    let mut setup_stream: Option<Arc<TrackState>> = None;
    let mut session_id: Option<String> = None;
    let mut video_setup: Option<TrackSetup> = None;
    let mut audio_setup: Option<TrackSetup> = None;

    while !shared.shutdown.load(Ordering::Relaxed) {
        let req = match read_rtsp_request(&mut reader) {
            ReadReqResult::Request(r) => r,
            // Close idle pre-PLAY connections on the first read timeout so slow/idle
            // peers cannot pin worker slots indefinitely (Grok H3).
            ReadReqResult::Timeout | ReadReqResult::Eof => break,
            ReadReqResult::BadRequest => {
                if let Ok(mut w) = writer.lock() {
                    let _ = write_simple_response(&mut w, 400, "Bad Request", "0", None, &[]);
                }
                break;
            }
        };

        let cseq = req.cseq().to_owned();

        // Allow OPTIONS without auth (standard RTSP discovery); enforce Basic auth on all other methods.
        if req.method != "OPTIONS"
            && let Some(ref auth) = shared.auth
            && !auth.verify_header(req.header("authorization"))
        {
            if let Ok(mut w) = writer.lock() {
                let _ = write_simple_response(
                    &mut w,
                    401,
                    "Unauthorized",
                    &cseq,
                    None,
                    &[("WWW-Authenticate", "Basic realm=\"argus-rl\"")],
                );
            }
            continue;
        }

        match req.method.as_str() {
            "OPTIONS" => {
                if let Ok(mut w) = writer.lock()
                    && write_simple_response(
                        &mut w,
                        200,
                        "OK",
                        &cseq,
                        session_id.as_deref(),
                        &[(
                            "Public",
                            "OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN, GET_PARAMETER",
                        )],
                    )
                    .is_err()
                {
                    break;
                }
            }
            "DESCRIBE" => {
                let (track_name, _) = extract_stream_and_track_id(&req.uri);
                let Some(track) = shared.tracks.get(&track_name) else {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(&mut w, 404, "Not Found", &cseq, None, &[]);
                    }
                    continue;
                };
                let sdp = track.build_sdp();
                let content_base = if req.uri.ends_with('/') {
                    req.uri.clone()
                } else {
                    format!("{}/", req.uri)
                };
                let resp = format!(
                    "RTSP/1.0 200 OK\r\nCSeq: {cseq}\r\nContent-Base: {content_base}\r\nContent-Type: application/sdp\r\nContent-Length: {}\r\n\r\n{sdp}",
                    sdp.len()
                );
                if let Ok(mut w) = writer.lock()
                    && w.write_all(resp.as_bytes()).is_err()
                {
                    break;
                }
            }
            "SETUP" => {
                let (track_name, control_id) = extract_stream_and_track_id(&req.uri);
                let Some(track) = shared.tracks.get(&track_name) else {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(&mut w, 404, "Not Found", &cseq, None, &[]);
                    }
                    continue;
                };

                // Reject mixing tracks from different stream paths in one session.
                if let Some(ref existing) = setup_stream
                    && existing.name() != track.name()
                {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            459,
                            "Aggregate Operation Not Allowed",
                            &cseq,
                            session_id.as_deref(),
                            &[],
                        );
                    }
                    continue;
                }

                // Track 0 (or omitted) = video; Track 1 = optional audio; anything else = 404.
                let is_audio = match control_id {
                    None | Some(0) => false,
                    Some(1) if track.audio_state().is_some() => true,
                    _ => {
                        if let Ok(mut w) = writer.lock() {
                            let _ =
                                write_simple_response(&mut w, 404, "Not Found", &cseq, None, &[]);
                        }
                        continue;
                    }
                };

                let Some((ch_rtp, ch_rtcp)) = req.header("transport").and_then(parse_tcp_transport)
                else {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            461,
                            "Unsupported Transport",
                            &cseq,
                            None,
                            &[],
                        );
                    }
                    continue;
                };

                // Reject colliding interleaved RTP or RTCP channels between video and audio (M4).
                let channel_conflict = if is_audio {
                    video_setup
                        .as_ref()
                        .is_some_and(|v| channels_overlap(ch_rtp, ch_rtcp, v))
                } else {
                    audio_setup
                        .as_ref()
                        .is_some_and(|a| channels_overlap(ch_rtp, ch_rtcp, a))
                };
                if channel_conflict {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            461,
                            "Unsupported Transport",
                            &cseq,
                            session_id.as_deref(),
                            &[],
                        );
                    }
                    continue;
                }

                let sid = session_id.get_or_insert_with(|| {
                    format!(
                        "{:08X}",
                        shared.next_session.fetch_add(1, Ordering::Relaxed)
                    )
                });
                let ssrc = shared.next_ssrc.fetch_add(1, Ordering::Relaxed);
                let control_url = canonical_track_url(&req.uri, if is_audio { 1 } else { 0 });
                let ts = TrackSetup {
                    control_url,
                    rtp_channel: ch_rtp,
                    rtcp_channel: ch_rtcp,
                    ssrc,
                };
                if is_audio {
                    audio_setup = Some(ts);
                } else {
                    video_setup = Some(ts);
                }
                setup_stream = Some(Arc::clone(track));

                let transport_hdr =
                    format!("RTP/AVP/TCP;unicast;interleaved={ch_rtp}-{ch_rtcp};ssrc={ssrc:08X}");
                let session_hdr = format!("{sid};timeout=60");
                if let Ok(mut w) = writer.lock()
                    && write_simple_response(
                        &mut w,
                        200,
                        "OK",
                        &cseq,
                        None,
                        &[("Session", &session_hdr), ("Transport", &transport_hdr)],
                    )
                    .is_err()
                {
                    break;
                }
            }
            "PLAY" => {
                let (Some(track), Some(sid)) = (setup_stream.as_ref(), session_id.as_ref()) else {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            455,
                            "Method Not Valid in This State",
                            &cseq,
                            None,
                            &[],
                        );
                    }
                    continue;
                };
                if video_setup.is_none() && audio_setup.is_none() {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            455,
                            "Method Not Valid in This State",
                            &cseq,
                            Some(sid),
                            &[],
                        );
                    }
                    continue;
                }
                if !session_header_matches(&req, sid) {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            454,
                            "Session Not Found",
                            &cseq,
                            None,
                            &[],
                        );
                    }
                    continue;
                }
                // Validate PLAY presentation URI matches the set-up session path (M5).
                let (play_stream, play_track_id) = extract_stream_and_track_id(&req.uri);
                let play_track_valid = match play_track_id {
                    None => true,
                    Some(0) => video_setup.is_some(),
                    Some(1) => audio_setup.is_some(),
                    Some(_) => false,
                };
                if play_stream != track.name() || !play_track_valid {
                    if let Ok(mut w) = writer.lock() {
                        let _ =
                            write_simple_response(&mut w, 404, "Not Found", &cseq, Some(sid), &[]);
                    }
                    continue;
                }

                // Subscribe BEFORE sending 200 OK & invoking on_play so the immediate IDR
                // lands cleanly in this client's subscriber queue.
                let sub = track.subscribe(video_setup.is_some(), audio_setup.is_some());
                let init_seq: u16 = 1;

                // RFC 2326 §12.33 RTP-Info: derive every track's `rtptime` from one shared
                // microsecond instant (`ref_us`) so multi-track `PLAY` reports zero initial
                // A/V clock skew across 90 kHz video and 16 kHz audio.
                let v_us = if video_setup.is_some() {
                    track.latest_timestamp_us()
                } else {
                    None
                };
                let a_us = if audio_setup.is_some() {
                    track.audio_state().and_then(|a| a.latest_timestamp_us())
                } else {
                    None
                };
                let ref_us = match (v_us, a_us) {
                    (Some(v), Some(a)) => v.max(a),
                    (Some(v), None) => v,
                    (None, Some(a)) => a,
                    (None, None) => 0,
                };

                let mut rtp_info_parts: Vec<String> = Vec::with_capacity(2);
                if let Some(ref v) = video_setup
                    && matches!(play_track_id, None | Some(0))
                {
                    let vts = timestamp_us_to_rtp_90khz(ref_us);
                    rtp_info_parts.push(format!(
                        "url={};seq={init_seq};rtptime={vts}",
                        v.control_url
                    ));
                }
                if let Some(ref a) = audio_setup
                    && matches!(play_track_id, None | Some(1))
                    && let Some(audio) = track.audio_state()
                {
                    let ats = timestamp_us_to_rtp_clock(ref_us, audio.codec().sample_rate());
                    rtp_info_parts.push(format!(
                        "url={};seq={init_seq};rtptime={ats}",
                        a.control_url
                    ));
                }
                let rtp_info = rtp_info_parts.join(",");

                let sent_ok = writer.lock().is_ok_and(|mut w| {
                    write_simple_response(
                        &mut w,
                        200,
                        "OK",
                        &cseq,
                        Some(sid),
                        &[("Range", "npt=0.000-"), ("RTP-Info", &rtp_info)],
                    )
                    .is_ok()
                });
                if !sent_ok {
                    break;
                }

                if video_setup.is_some() {
                    track.notify_on_play();
                }

                run_playing_session(
                    &shared,
                    track,
                    sub,
                    reader,
                    Arc::clone(&writer),
                    sid.clone(),
                    video_setup,
                    audio_setup,
                    init_seq,
                );
                break;
            }
            "GET_PARAMETER" => {
                if let Ok(mut w) = writer.lock()
                    && write_simple_response(&mut w, 200, "OK", &cseq, session_id.as_deref(), &[])
                        .is_err()
                {
                    break;
                }
            }
            "TEARDOWN" => {
                if let Some(ref sid) = session_id
                    && !session_header_matches(&req, sid)
                {
                    if let Ok(mut w) = writer.lock() {
                        let _ = write_simple_response(
                            &mut w,
                            454,
                            "Session Not Found",
                            &cseq,
                            None,
                            &[],
                        );
                    }
                    continue;
                }
                if let Some(ref track) = setup_stream {
                    let (td_stream, td_track_id) = extract_stream_and_track_id(&req.uri);
                    if td_stream != track.name() {
                        if let Ok(mut w) = writer.lock() {
                            let _ = write_simple_response(
                                &mut w,
                                404,
                                "Not Found",
                                &cseq,
                                session_id.as_deref(),
                                &[],
                            );
                        }
                        continue;
                    }
                    match td_track_id {
                        Some(0) => {
                            video_setup = None;
                            if let Ok(mut w) = writer.lock() {
                                let _ = write_simple_response(
                                    &mut w,
                                    200,
                                    "OK",
                                    &cseq,
                                    session_id.as_deref(),
                                    &[],
                                );
                            }
                            if audio_setup.is_some() {
                                continue;
                            }
                            break;
                        }
                        Some(1) => {
                            audio_setup = None;
                            if let Ok(mut w) = writer.lock() {
                                let _ = write_simple_response(
                                    &mut w,
                                    200,
                                    "OK",
                                    &cseq,
                                    session_id.as_deref(),
                                    &[],
                                );
                            }
                            if video_setup.is_some() {
                                continue;
                            }
                            break;
                        }
                        Some(_) => {
                            if let Ok(mut w) = writer.lock() {
                                let _ = write_simple_response(
                                    &mut w,
                                    404,
                                    "Not Found",
                                    &cseq,
                                    session_id.as_deref(),
                                    &[],
                                );
                            }
                            continue;
                        }
                        None => {}
                    }
                }
                if let Ok(mut w) = writer.lock() {
                    let _ =
                        write_simple_response(&mut w, 200, "OK", &cseq, session_id.as_deref(), &[]);
                }
                break;
            }
            _ => {
                if let Ok(mut w) = writer.lock() {
                    let _ = write_simple_response(
                        &mut w,
                        405,
                        "Method Not Allowed",
                        &cseq,
                        session_id.as_deref(),
                        &[],
                    );
                }
            }
        }
    }

    if let Ok(w) = writer.lock() {
        let _ = w.shutdown(Shutdown::Both);
    }
}

#[allow(clippy::too_many_arguments)]
fn run_playing_session(
    shared: &Arc<ServerShared>,
    track: &Arc<TrackState>,
    sub: TrackSubscription,
    mut reader: BufReader<TcpStream>,
    writer: Arc<Mutex<TcpStream>>,
    session_id: String,
    video_setup: Option<TrackSetup>,
    audio_setup: Option<TrackSetup>,
    init_seq: u16,
) {
    let _ = reader.get_ref().set_read_timeout(Some(PLAY_READ_TIMEOUT));

    let stop_client = Arc::new(AtomicBool::new(false));
    let video_active = Arc::new(AtomicBool::new(video_setup.is_some()));
    let audio_active = Arc::new(AtomicBool::new(audio_setup.is_some()));
    let reader_stop = Arc::clone(&stop_client);
    let reader_video_active = Arc::clone(&video_active);
    let reader_audio_active = Arc::clone(&audio_active);
    let reader_stream_name = track.name().to_owned();
    let reader_shared = Arc::clone(shared);
    let reader_writer = Arc::clone(&writer);
    let reader_inbox = Arc::clone(sub.inbox());

    let reader_handle = thread::Builder::new()
        .name("rtsp-rx".to_owned())
        .stack_size(WORKER_STACK_BYTES)
        .spawn(move || {
            while !reader_stop.load(Ordering::Relaxed)
                && !reader_shared.shutdown.load(Ordering::Relaxed)
            {
                match read_rtsp_request(&mut reader) {
                    ReadReqResult::Request(req) => {
                        let cseq = req.cseq().to_owned();
                        if req.method != "OPTIONS"
                            && let Some(ref auth) = reader_shared.auth
                            && !auth.verify_header(req.header("authorization"))
                        {
                            if let Ok(mut w) = reader_writer.lock() {
                                let _ = write_simple_response(
                                    &mut w,
                                    401,
                                    "Unauthorized",
                                    &cseq,
                                    None,
                                    &[("WWW-Authenticate", "Basic realm=\"argus-rl\"")],
                                );
                            }
                            continue;
                        }
                        if req.method != "OPTIONS" && !session_header_matches(&req, &session_id) {
                            if let Ok(mut w) = reader_writer.lock() {
                                let _ = write_simple_response(
                                    &mut w,
                                    454,
                                    "Session Not Found",
                                    &cseq,
                                    None,
                                    &[],
                                );
                            }
                            continue;
                        }
                        match req.method.as_str() {
                            "GET_PARAMETER" | "OPTIONS" => {
                                if let Ok(mut w) = reader_writer.lock()
                                    && write_simple_response(
                                        &mut w,
                                        200,
                                        "OK",
                                        &cseq,
                                        Some(&session_id),
                                        &[],
                                    )
                                    .is_err()
                                {
                                    break;
                                }
                            }
                            "TEARDOWN" => {
                                let (td_stream, td_track_id) =
                                    extract_stream_and_track_id(&req.uri);
                                if td_stream != reader_stream_name {
                                    if let Ok(mut w) = reader_writer.lock() {
                                        let _ = write_simple_response(
                                            &mut w,
                                            404,
                                            "Not Found",
                                            &cseq,
                                            Some(&session_id),
                                            &[],
                                        );
                                    }
                                    continue;
                                }
                                match td_track_id {
                                    Some(0) => {
                                        reader_video_active.store(false, Ordering::SeqCst);
                                        if let Ok(mut w) = reader_writer.lock()
                                            && write_simple_response(
                                                &mut w,
                                                200,
                                                "OK",
                                                &cseq,
                                                Some(&session_id),
                                                &[],
                                            )
                                            .is_err()
                                        {
                                            break;
                                        }
                                        if !reader_audio_active.load(Ordering::SeqCst) {
                                            break;
                                        }
                                    }
                                    Some(1) => {
                                        reader_audio_active.store(false, Ordering::SeqCst);
                                        if let Ok(mut w) = reader_writer.lock()
                                            && write_simple_response(
                                                &mut w,
                                                200,
                                                "OK",
                                                &cseq,
                                                Some(&session_id),
                                                &[],
                                            )
                                            .is_err()
                                        {
                                            break;
                                        }
                                        if !reader_video_active.load(Ordering::SeqCst) {
                                            break;
                                        }
                                    }
                                    Some(_) => {
                                        if let Ok(mut w) = reader_writer.lock() {
                                            let _ = write_simple_response(
                                                &mut w,
                                                404,
                                                "Not Found",
                                                &cseq,
                                                Some(&session_id),
                                                &[],
                                            );
                                        }
                                    }
                                    None => {
                                        if let Ok(mut w) = reader_writer.lock() {
                                            let _ = write_simple_response(
                                                &mut w,
                                                200,
                                                "OK",
                                                &cseq,
                                                Some(&session_id),
                                                &[],
                                            );
                                        }
                                        break;
                                    }
                                }
                            }
                            _ => {
                                if let Ok(mut w) = reader_writer.lock() {
                                    let _ = write_simple_response(
                                        &mut w,
                                        501,
                                        "Not Implemented",
                                        &cseq,
                                        Some(&session_id),
                                        &[],
                                    );
                                }
                            }
                        }
                    }
                    ReadReqResult::Timeout => continue,
                    ReadReqResult::Eof | ReadReqResult::BadRequest => break,
                }
            }
            reader_stop.store(true, Ordering::SeqCst);
            reader_inbox.close();
        })
        .ok();

    let video_rtcp_ch = video_setup.as_ref().map(|v| v.rtcp_channel);
    let audio_rtcp_ch = audio_setup.as_ref().map(|a| a.rtcp_channel);
    let mut video_pkt = video_setup
        .as_ref()
        .map(|v| RtpPacketizer::new(track.codec(), v.ssrc, init_seq, v.rtp_channel, shared.mtu));
    let mut audio_pkt = audio_setup
        .as_ref()
        .map(|a| AacRtpPacketizer::new(a.ssrc, init_seq, a.rtp_channel, shared.mtu));

    let scratch_cap = video_pkt
        .as_ref()
        .map_or(0, RtpPacketizer::max_interleaved_packet_len)
        .max(
            audio_pkt
                .as_ref()
                .map_or(0, AacRtpPacketizer::max_interleaved_packet_len),
        );
    let mut scratch = Vec::with_capacity(scratch_cap);
    let mut ntp_anchor: Option<NtpClockAnchor> = None;
    let mut last_video_sr: Option<Instant> = None;
    let mut last_audio_sr: Option<Instant> = None;
    let sr_interval = shared.rtcp_sr_interval;

    while !stop_client.load(Ordering::Relaxed) && !shared.shutdown.load(Ordering::Relaxed) {
        match sub.inbox().pop_wait(SENDER_WAIT_INTERVAL) {
            PopItem::Video(frame) => {
                if !video_active.load(Ordering::Relaxed) {
                    continue;
                }
                let Some(ref mut pkt) = video_pkt else {
                    continue;
                };
                let nal_count = frame.nal_count();
                let mut write_failed = false;
                let mut emitted_pkts = 0usize;

                for idx in 0..nal_count {
                    let nal = frame.nal(idx);
                    let is_last = idx + 1 == nal_count;
                    match pkt.packetize_nal(
                        nal,
                        frame.rtp_timestamp,
                        is_last,
                        &mut scratch,
                        |packet| write_interleaved_packet(&writer, &shared.metrics, packet),
                    ) {
                        Ok(n) => emitted_pkts += n,
                        Err(_) => {
                            write_failed = true;
                            break;
                        }
                    }
                }
                if write_failed {
                    break;
                }

                // Emit RFC 3550 compound RTCP SR+SDES on every IDR keyframe and
                // periodically every `sr_interval` (~5 s) on the negotiated RTCP channel.
                if emitted_pkts > 0
                    && let Some(rtcp_ch) = video_rtcp_ch
                    && (frame.is_keyframe
                        || last_video_sr.is_none_or(|t| t.elapsed() >= sr_interval))
                {
                    let anchor =
                        *ntp_anchor.get_or_insert_with(|| NtpClockAnchor::now(frame.timestamp_us));
                    let ntp = anchor.ntp_for_media_us(frame.timestamp_us);
                    let sr = encode_interleaved_sr(
                        rtcp_ch,
                        pkt.ssrc(),
                        ntp,
                        frame.rtp_timestamp,
                        pkt.packets_sent(),
                        pkt.octets_sent(),
                    );
                    if write_interleaved_rtcp(&writer, &shared.metrics, &sr).is_err() {
                        break;
                    }
                    last_video_sr = Some(Instant::now());
                }
            }
            PopItem::Audio(frame) => {
                if !audio_active.load(Ordering::Relaxed) {
                    continue;
                }
                let Some(ref mut pkt) = audio_pkt else {
                    continue;
                };
                let emitted = match pkt.packetize_au(
                    &frame.data,
                    frame.rtp_timestamp,
                    &mut scratch,
                    |packet| write_interleaved_packet(&writer, &shared.metrics, packet),
                ) {
                    Ok(n) => n,
                    Err(_) => break,
                };

                // Emit RFC 3550 compound RTCP SR+SDES on the first audio frame (for instant
                // A/V lip-sync lock) and periodically every `sr_interval` (~5 s).
                if emitted > 0
                    && let Some(rtcp_ch) = audio_rtcp_ch
                    && last_audio_sr.is_none_or(|t| t.elapsed() >= sr_interval)
                {
                    let anchor =
                        *ntp_anchor.get_or_insert_with(|| NtpClockAnchor::now(frame.timestamp_us));
                    let ntp = anchor.ntp_for_media_us(frame.timestamp_us);
                    let sr = encode_interleaved_sr(
                        rtcp_ch,
                        pkt.ssrc(),
                        ntp,
                        frame.rtp_timestamp,
                        pkt.packets_sent(),
                        pkt.octets_sent(),
                    );
                    if write_interleaved_rtcp(&writer, &shared.metrics, &sr).is_err() {
                        break;
                    }
                    last_audio_sr = Some(Instant::now());
                }
            }
            PopItem::Timeout => continue,
            PopItem::Closed => break,
        }
    }

    stop_client.store(true, Ordering::SeqCst);
    sub.close();
    if let Ok(w) = writer.lock() {
        let _ = w.shutdown(Shutdown::Both);
    }
    if let Some(h) = reader_handle {
        let _ = h.join();
    }
}

#[inline]
fn write_interleaved_packet(
    writer: &Mutex<TcpStream>,
    metrics: &RtspMetrics,
    packet: &[u8],
) -> io::Result<()> {
    let mut w = writer
        .lock()
        .map_err(|_| io::Error::other("writer mutex poisoned"))?;
    w.write_all(packet)?;
    metrics.packets_sent.fetch_add(1, Ordering::Relaxed);
    metrics
        .bytes_sent
        .fetch_add(packet.len() as u64, Ordering::Relaxed);
    Ok(())
}

#[inline]
fn write_interleaved_rtcp(
    writer: &Mutex<TcpStream>,
    metrics: &RtspMetrics,
    packet: &[u8],
) -> io::Result<()> {
    write_interleaved_packet(writer, metrics, packet)?;
    metrics.rtcp_sr_sent.fetch_add(1, Ordering::Relaxed);
    Ok(())
}

/// Build the canonical track control URL for RFC 2326 `RTP-Info` from a `SETUP` URI.
///
/// Strips query parameters and trailing slashes, and ensures a single `/trackID=<N>`
/// suffix without duplicating it when `SETUP` already included `trackID=<N>` or `track<N>`.
fn canonical_track_url(setup_uri: &str, track_id: u32) -> String {
    let without_query = setup_uri
        .split('?')
        .next()
        .unwrap_or(setup_uri)
        .trim_end_matches('/');
    if let Some((_, last)) = without_query.rsplit_once('/')
        && (last.starts_with("trackID=")
            || (last.starts_with("track")
                && last[5..].chars().all(|c| c.is_ascii_digit())
                && last.len() > 5))
    {
        return without_query.to_owned();
    }
    format!("{without_query}/trackID={track_id}")
}

fn write_simple_response(
    w: &mut TcpStream,
    code: u16,
    reason: &str,
    cseq: &str,
    session: Option<&str>,
    extra: &[(&str, &str)],
) -> io::Result<()> {
    let mut resp = String::with_capacity(256);
    resp.push_str(&format!("RTSP/1.0 {code} {reason}\r\nCSeq: {cseq}\r\n"));
    if let Some(sid) = session {
        resp.push_str(&format!("Session: {sid}\r\n"));
    }
    for (k, v) in extra {
        resp.push_str(&format!("{k}: {v}\r\n"));
    }
    resp.push_str("\r\n");
    w.write_all(resp.as_bytes())
}

/// Read the next RTSP text request, transparently skipping any client-sent interleaved
/// binary `$` frames (e.g. RTCP Receiver Reports).
fn read_rtsp_request(reader: &mut BufReader<TcpStream>) -> ReadReqResult {
    loop {
        let first_byte = match peek_first_byte(reader) {
            Ok(Some(b)) => b,
            Ok(None) => return ReadReqResult::Eof,
            Err(e) if is_timeout_err(&e) => return ReadReqResult::Timeout,
            Err(_) => return ReadReqResult::Eof,
        };

        // Interleaved binary packet (`$` + ch + u16_be len + payload) from client (RTCP).
        if first_byte == b'$' {
            let mut hdr = [0u8; 4];
            if reader.read_exact(&mut hdr).is_err() {
                return ReadReqResult::Eof;
            }
            let payload_len = usize::from(u16::from_be_bytes([hdr[2], hdr[3]]));
            let mut discard = [0u8; 512];
            let mut remaining = payload_len;
            while remaining > 0 {
                let step = remaining.min(discard.len());
                if reader.read_exact(&mut discard[..step]).is_err() {
                    return ReadReqResult::Eof;
                }
                remaining -= step;
            }
            continue;
        }

        // Skip stray blank lines between requests.
        if first_byte == b'\r' || first_byte == b'\n' {
            let mut dummy = [0u8; 1];
            if reader.read_exact(&mut dummy).is_err() {
                return ReadReqResult::Eof;
            }
            continue;
        }

        // Read request line + headers up to `\r\n\r\n`, bounded to MAX_HEADER_BYTES
        // so a peer sending data without `\n` cannot OOM the 75 MiB camera.
        let mut total_bytes = 0usize;
        let mut req_line = String::new();
        match read_bounded_line(reader, &mut req_line, MAX_HEADER_BYTES + 1) {
            Ok(0) => return ReadReqResult::Eof,
            Ok(n) => total_bytes += n,
            Err(e) if is_timeout_err(&e) => return ReadReqResult::Timeout,
            Err(_) => return ReadReqResult::Eof,
        }
        if total_bytes > MAX_HEADER_BYTES || !req_line.ends_with('\n') {
            return ReadReqResult::BadRequest;
        }

        let mut parts = req_line.split_whitespace();
        let (Some(method), Some(uri), Some(version)) = (parts.next(), parts.next(), parts.next())
        else {
            return ReadReqResult::BadRequest;
        };
        if !version.starts_with("RTSP/") {
            return ReadReqResult::BadRequest;
        }
        let method = method.to_ascii_uppercase();
        let uri = uri.to_owned();

        let mut headers = HashMap::new();
        let mut line = String::new();
        loop {
            line.clear();
            let remaining = (MAX_HEADER_BYTES - total_bytes) + 1;
            match read_bounded_line(reader, &mut line, remaining) {
                Ok(0) => return ReadReqResult::Eof,
                Ok(n) => {
                    total_bytes += n;
                    if total_bytes > MAX_HEADER_BYTES || !line.ends_with('\n') {
                        return ReadReqResult::BadRequest;
                    }
                }
                Err(e) if is_timeout_err(&e) => return ReadReqResult::Timeout,
                Err(_) => return ReadReqResult::Eof,
            }
            let trimmed = line.trim();
            if trimmed.is_empty() {
                break;
            }
            if let Some((k, v)) = trimmed.split_once(':') {
                headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_owned());
            }
        }

        if let Some(cl_str) = headers.get("content-length") {
            let Ok(cl) = cl_str.parse::<usize>() else {
                return ReadReqResult::BadRequest;
            };
            if cl > MAX_BODY_BYTES {
                return ReadReqResult::BadRequest;
            }
            if cl > 0 {
                let mut body = vec![0u8; cl];
                if reader.read_exact(&mut body).is_err() {
                    return ReadReqResult::Eof;
                }
            }
        }

        return ReadReqResult::Request(RtspRequest {
            method,
            uri,
            headers,
        });
    }
}

fn read_bounded_line(
    reader: &mut BufReader<TcpStream>,
    buf: &mut String,
    max_bytes: usize,
) -> io::Result<usize> {
    reader.by_ref().take(max_bytes as u64).read_line(buf)
}

fn peek_first_byte(reader: &mut BufReader<TcpStream>) -> io::Result<Option<u8>> {
    let buf = reader.fill_buf()?;
    Ok(buf.first().copied())
}

fn is_timeout_err(err: &io::Error) -> bool {
    matches!(
        err.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
    )
}

/// Normalize a registered stream name (strip leading/trailing `/`).
pub(crate) fn normalize_track_name(name: &str) -> String {
    name.trim().trim_matches('/').to_owned()
}

/// Extract normalized stream name and optional `trackID=<N>` / `track<N>` index from an RTSP URI.
///
/// Examples:
/// - `rtsp://10.0.0.1:554/main` -> `("main", None)`
/// - `rtsp://[::1]:554/main/trackID=0` -> `("main", Some(0))`
/// - `rtsp://[::1]:554/main/trackID=1` -> `("main", Some(1))`
/// - `rtsp://host/sub/?token=1` -> `("sub", None)`
pub(crate) fn extract_stream_and_track_id(uri: &str) -> (String, Option<u32>) {
    let without_query = uri.split('?').next().unwrap_or(uri);
    let path = if let Some(rest) = without_query.strip_prefix("rtsp://") {
        match rest.find('/') {
            Some(idx) => &rest[idx + 1..],
            None => "",
        }
    } else if let Some(rest) = without_query.strip_prefix("rtsps://") {
        match rest.find('/') {
            Some(idx) => &rest[idx + 1..],
            None => "",
        }
    } else {
        without_query.trim_start_matches('/')
    };

    let trimmed = path.trim_matches('/');
    if let Some((prefix, last)) = trimmed.rsplit_once('/') {
        if let Some(id_str) = last.strip_prefix("trackID=")
            && let Ok(id) = id_str.parse::<u32>()
        {
            return (prefix.trim_matches('/').to_owned(), Some(id));
        }
        if let Some(id_str) = last.strip_prefix("track")
            && !id_str.is_empty()
            && let Ok(id) = id_str.parse::<u32>()
        {
            return (prefix.trim_matches('/').to_owned(), Some(id));
        }
    }
    (trimmed.to_owned(), None)
}

/// Parse an RTSP `Transport` header for TCP interleaved mode (`RTP/AVP/TCP`).
///
/// Returns `Some((rtp_channel, rtcp_channel))` or `None` if only UDP is offered.
pub(crate) fn parse_tcp_transport(header: &str) -> Option<(u8, u8)> {
    for spec in header.split(',') {
        let spec = spec.trim();
        let upper = spec.to_ascii_uppercase();
        if !upper.contains("RTP/AVP/TCP") {
            continue;
        }
        let mut rtp_ch: u8 = 0;
        let mut rtcp_ch: u8 = 1;
        for param in spec.split(';') {
            let param = param.trim();
            if let Some((k, v)) = param.split_once('=')
                && k.trim().eq_ignore_ascii_case("interleaved")
            {
                let v = v.trim();
                if let Some((a, b)) = v.split_once('-') {
                    rtp_ch = a.trim().parse().ok()?;
                    rtcp_ch = b.trim().parse().ok()?;
                } else {
                    rtp_ch = v.parse().ok()?;
                    rtcp_ch = rtp_ch.checked_add(1)?;
                }
            }
        }
        if rtp_ch == rtcp_ch {
            return None;
        }
        return Some((rtp_ch, rtcp_ch));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extracts_stream_and_track_ids_from_various_rtsp_uris() {
        assert_eq!(
            extract_stream_and_track_id("rtsp://192.0.2.10:554/main"),
            ("main".to_owned(), None)
        );
        assert_eq!(
            extract_stream_and_track_id("rtsp://[::1]:554/main/trackID=0"),
            ("main".to_owned(), Some(0))
        );
        assert_eq!(
            extract_stream_and_track_id("rtsp://[::1]:554/main/trackID=1"),
            ("main".to_owned(), Some(1))
        );
        assert_eq!(
            extract_stream_and_track_id("rtsp://camera.local/sub/?foo=bar"),
            ("sub".to_owned(), None)
        );
        assert_eq!(
            extract_stream_and_track_id("/sub/track0"),
            ("sub".to_owned(), Some(0))
        );
    }

    #[test]
    fn parses_tcp_transport_and_rejects_udp_only() {
        assert_eq!(
            parse_tcp_transport("RTP/AVP/TCP;unicast;interleaved=0-1"),
            Some((0, 1))
        );
        assert_eq!(
            parse_tcp_transport(
                "RTP/AVP;unicast;client_port=5000-5001, RTP/AVP/TCP;interleaved=2-3"
            ),
            Some((2, 3))
        );
        assert_eq!(parse_tcp_transport("RTP/AVP/TCP;unicast"), Some((0, 1)));
        assert_eq!(
            parse_tcp_transport("RTP/AVP;unicast;client_port=5000-5001"),
            None
        );
    }

    #[test]
    fn canonical_track_url_avoids_duplicate_track_id_and_strips_query() {
        assert_eq!(
            canonical_track_url("rtsp://10.0.0.1:554/main/trackID=0", 0),
            "rtsp://10.0.0.1:554/main/trackID=0"
        );
        assert_eq!(
            canonical_track_url("rtsp://10.0.0.1:554/main/trackID=1?token=abc", 1),
            "rtsp://10.0.0.1:554/main/trackID=1"
        );
        assert_eq!(
            canonical_track_url("rtsp://10.0.0.1:554/main/?video=1", 0),
            "rtsp://10.0.0.1:554/main/trackID=0"
        );
    }
}
