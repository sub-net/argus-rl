//! Opt-in zero-idle-overhead NPU inference runner for `.nvtm` v1 models.
//!
//! When no model is loaded (the default), zero threads, zero `VIDEOPROC` `OUT_5`
//! paths, and zero `nvtmpp` CMA pools are allocated. Loading a `.nvtm` model via
//! `POST /api/v1/npu/model`, `--npu-model`, or `--npu-model-url` dynamically opens
//! `HD_VIDEOPROC_0_OUT_5` (`640x360` NV12, `depth = 1`, `src_path = OUT_0`),
//! allocates the exact CMA arena, and runs throttled YOLOv8 inference (`--npu-fps`,
//! default `2.0`, max `10.0`). Unloading (`DELETE /api/v1/npu/model`) or shutting
//! down cleanly stops the worker, closes `OUT_5`, and destroys the CMA pool.

use std::fmt::Write as _;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use nvt_hdal::sys::md::HdVideoprocOutEx;
use nvt_hdal::sys::{
    HD_VIDEO_PXLFMT_YUV420, HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, HD_VIDEOPROC_0_OUT_5, HdDim,
};
use nvt_hdal::{
    DEFAULT_NPU_TIMEOUT_MS, Detection, HdalBackend, LinuxNpuTransport, MockNpuTransport, NpuEngine,
    NpuError, NpuTransport, NvtmModel, VideoProc, YoloV8DecodeConfig, decode_yolov8_outputs,
};

use crate::daemon::{SUB_HEIGHT, SUB_WIDTH};
use crate::metrics::{DaemonMetrics, escape_json_str};

/// Maximum accepted `.nvtm` v1 binary upload size (`16 MiB`).
pub const MAX_NPU_MODEL_BYTES: usize = 16 * 1024 * 1024;

/// Default NPU inference rate (frames per second).
pub const DEFAULT_NPU_FPS: f32 = 2.0;

/// Maximum permitted `--npu-fps` rate.
pub const MAX_NPU_FPS: f32 = 10.0;

/// Small thread stack (`256 KiB`) for the NPU worker thread on 75 MiB RAM ARMv7 targets.
const NPU_THREAD_STACK_BYTES: usize = 256 * 1024;

/// Timeout per `VIDEOPROC` `OUT_5` frame pull so unload/shutdown wakes promptly.
const NPU_PULL_TIMEOUT_MS: i32 = 200;

/// Read/write timeout for `--npu-model-url` HTTP/1.1 downloads.
const MODEL_URL_IO_TIMEOUT: Duration = Duration::from_secs(10);

/// Categorized NPU model load error mapped to HTTP status codes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NpuLoadError {
    BadModel(String),
    Hardware(String),
}

/// Latest NPU state and detection results returned by `GET /api/v1/npu/detections`.
#[derive(Debug, Clone, Default)]
pub struct NpuSnapshot {
    pub loaded: bool,
    pub model_name: Option<String>,
    pub input_w: u32,
    pub input_h: u32,
    pub arena_bytes: u32,
    pub infer_ms: f64,
    pub frame_ts_ms: u64,
    pub detections: Vec<Detection>,
}

impl NpuSnapshot {
    /// Format `GET /api/v1/npu/detections` (and `POST /api/v1/npu/model`) JSON response.
    pub fn to_json(&self) -> String {
        let mut out = String::with_capacity(192 + self.detections.len() * 88);
        let name_field = match self.model_name.as_deref() {
            Some(n) => format!("\"{}\"", escape_json_str(n)),
            None => "null".to_owned(),
        };
        let _ = write!(
            out,
            "{{\"loaded\":{},\"model_name\":{name_field},\"input_w\":{},\"input_h\":{},\"arena_bytes\":{},\"infer_ms\":{:.3},\"frame_ts_ms\":{},\"detections\":[",
            self.loaded,
            self.input_w,
            self.input_h,
            self.arena_bytes,
            self.infer_ms,
            self.frame_ts_ms
        );
        for (i, d) in self.detections.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            let _ = write!(
                out,
                "{{\"class_id\":{},\"score\":{:.4},\"x1\":{:.4},\"y1\":{:.4},\"x2\":{:.4},\"y2\":{:.4}}}",
                d.class_id, d.score, d.x1, d.y1, d.x2, d.y2
            );
        }
        out.push_str("]}");
        out
    }
}

/// Transport mode selected for `NpuRunner`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NpuBackendMode {
    LinuxHardware,
    Mock,
}

struct ActiveWorker {
    stop: Arc<AtomicBool>,
    wake_lock: Arc<Mutex<()>>,
    wake_cvar: Arc<Condvar>,
    handle: Option<JoinHandle<()>>,
}

impl ActiveWorker {
    fn stop_and_join(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        {
            let _g = self.wake_lock.lock().unwrap_or_else(|e| e.into_inner());
            self.wake_cvar.notify_all();
        }
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

/// Thread-safe, zero-idle-overhead NPU model lifecycle manager.
pub struct NpuRunner<B: HdalBackend + 'static> {
    proc: Arc<VideoProc<B>>,
    metrics: Arc<DaemonMetrics>,
    mode: NpuBackendMode,
    max_fps: f32,
    latest: Arc<Mutex<NpuSnapshot>>,
    worker: Mutex<Option<ActiveWorker>>,
}

impl<B: HdalBackend + 'static> NpuRunner<B> {
    pub fn new(
        proc: Arc<VideoProc<B>>,
        metrics: Arc<DaemonMetrics>,
        mode: NpuBackendMode,
        max_fps: f32,
    ) -> Self {
        let clamped_fps = if max_fps.is_finite() {
            max_fps.clamp(0.1, MAX_NPU_FPS)
        } else {
            DEFAULT_NPU_FPS
        };
        Self {
            proc,
            metrics,
            mode,
            max_fps: clamped_fps,
            latest: Arc::new(Mutex::new(NpuSnapshot::default())),
            worker: Mutex::new(None),
        }
    }

    /// Return the latest detection snapshot (safe to call when unloaded).
    pub fn snapshot(&self) -> NpuSnapshot {
        self.latest
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// Validate and load a `.nvtm` v1 binary model, open `OUT_5`, and start the throttled worker.
    pub fn load_model_bytes(
        &self,
        model_name: String,
        bytes: &[u8],
    ) -> Result<NpuSnapshot, NpuLoadError> {
        if bytes.is_empty() || bytes.len() > MAX_NPU_MODEL_BYTES {
            return Err(NpuLoadError::BadModel(format!(
                ".nvtm model size {} out of range 1..={MAX_NPU_MODEL_BYTES}",
                bytes.len()
            )));
        }
        let model = NvtmModel::parse(bytes).map_err(|e| NpuLoadError::BadModel(e.to_string()))?;
        let in_t = model.input_tensor();
        let input_w = u32::from(in_t.w);
        let input_h = u32::from(in_t.h);
        let arena_bytes = model.arena_size();

        let mut worker_slot = self.worker.lock().unwrap_or_else(|e| e.into_inner());
        // Stop any existing worker + destroy old CMA pool + close old OUT_5 first!
        if let Some(mut old) = worker_slot.take() {
            old.stop_and_join();
            self.metrics.set_npu_loaded(false);
        }

        match self.mode {
            NpuBackendMode::LinuxHardware => {
                let engine =
                    NpuEngine::load(LinuxNpuTransport::new(), model).map_err(map_npu_load_err)?;
                self.start_worker_locked(
                    &mut worker_slot,
                    engine,
                    model_name,
                    input_w,
                    input_h,
                    arena_bytes,
                )
            }
            NpuBackendMode::Mock => {
                let engine =
                    NpuEngine::load(MockNpuTransport::new(), model).map_err(map_npu_load_err)?;
                self.start_worker_locked(
                    &mut worker_slot,
                    engine,
                    model_name,
                    input_w,
                    input_h,
                    arena_bytes,
                )
            }
        }
    }

    fn start_worker_locked<T: NpuTransport>(
        &self,
        worker_slot: &mut Option<ActiveWorker>,
        engine: NpuEngine<T>,
        model_name: String,
        input_w: u32,
        input_h: u32,
        arena_bytes: u32,
    ) -> Result<NpuSnapshot, NpuLoadError> {
        // Open and start opt-in VIDEOPROC OUT_5 (640x360 NV12, depth = 1, src = OUT_0 sub path).
        let out5 = self
            .proc
            .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_5)
            .map_err(|e| NpuLoadError::Hardware(format!("open VIDEOPROC OUT_5: {e}")))?;
        out5.set_out_ex(&HdVideoprocOutEx {
            src_path: HD_VIDEOPROC_0_OUT_0,
            dim: HdDim {
                w: SUB_WIDTH,
                h: SUB_HEIGHT,
            },
            pxlfmt: HD_VIDEO_PXLFMT_YUV420,
            dir: 0,
            frc: 0,
            depth: 1,
        })
        .map_err(|e| NpuLoadError::Hardware(format!("set_out_ex VIDEOPROC OUT_5: {e}")))?;
        let initial = NpuSnapshot {
            loaded: true,
            model_name: Some(model_name),
            input_w,
            input_h,
            arena_bytes,
            infer_ms: 0.0,
            frame_ts_ms: 0,
            detections: Vec::new(),
        };
        let initial_for_worker = initial.clone();

        let stop = Arc::new(AtomicBool::new(false));
        let wake_lock = Arc::new(Mutex::new(()));
        let wake_cvar = Arc::new(Condvar::new());
        let interval = Duration::from_secs_f64(1.0 / f64::from(self.max_fps));

        let w_stop = Arc::clone(&stop);
        let w_lock = Arc::clone(&wake_lock);
        let w_cvar = Arc::clone(&wake_cvar);
        let w_latest = Arc::clone(&self.latest);
        let w_metrics = Arc::clone(&self.metrics);
        let (start_tx, start_rx) = mpsc::sync_channel::<Result<(), String>>(1);

        let handle = thread::Builder::new()
            .name("npu-worker".to_owned())
            .stack_size(NPU_THREAD_STACK_BYTES)
            .spawn(move || {
                let mut engine = engine;
                let out5 = out5;
                let started_out5 = match out5.start() {
                    Ok(s) => {
                        *w_latest.lock().unwrap_or_else(|e| e.into_inner()) = initial_for_worker;
                        w_metrics.set_npu_loaded(true);
                        let _ = start_tx.send(Ok(()));
                        s
                    }
                    Err(err) => {
                        let _ = start_tx.send(Err(format!("start VIDEOPROC OUT_5: {err}")));
                        return;
                    }
                };
                let decode_cfg = YoloV8DecodeConfig::default();

                while !w_stop.load(Ordering::Acquire) {
                    let loop_start = Instant::now();
                    match started_out5.pull_frame(NPU_PULL_TIMEOUT_MS) {
                        Ok(frame) => {
                            let infer_res = (|| -> Result<(Vec<Detection>, u64), String> {
                                let mapped = frame.map_nv12().map_err(|e| e.to_string())?;
                                let y = mapped.y_plane().map_err(|e| e.to_string())?;
                                let uv = mapped.uv_plane().map_err(|e| e.to_string())?;
                                let t0 = Instant::now();
                                let (outputs, letterbox) = engine
                                    .infer_nv12(
                                        y,
                                        uv,
                                        mapped.width(),
                                        mapped.height(),
                                        mapped.y_stride(),
                                        mapped.uv_stride(),
                                        DEFAULT_NPU_TIMEOUT_MS,
                                    )
                                    .map_err(|e| e.to_string())?;
                                let infer_us =
                                    t0.elapsed().as_micros().min(u128::from(u64::MAX)) as u64;
                                let in_t = engine.model().input_tensor();
                                let dets = decode_yolov8_outputs(
                                    &outputs,
                                    u32::from(in_t.w),
                                    u32::from(in_t.h),
                                    &letterbox,
                                    decode_cfg,
                                );
                                Ok((dets, infer_us))
                            })();

                            match infer_res {
                                Ok((dets, infer_us)) => {
                                    let ts_ms = SystemTime::now()
                                        .duration_since(UNIX_EPOCH)
                                        .map_or(0, |d| {
                                            d.as_millis().min(u128::from(u64::MAX)) as u64
                                        });
                                    w_metrics.record_npu_inference(infer_us, dets.len() as u64);
                                    let mut snap =
                                        w_latest.lock().unwrap_or_else(|e| e.into_inner());
                                    snap.infer_ms = infer_us as f64 / 1_000.0;
                                    snap.frame_ts_ms = ts_ms;
                                    snap.detections = dets;
                                }
                                Err(err) => {
                                    eprintln!("argus-rl: [npu] inference warning: {err}");
                                }
                            }
                        }
                        Err(err) if err.is_timeout() => {
                            if loop_start.elapsed() < Duration::from_millis(5) {
                                wait_interruptible(
                                    &w_lock,
                                    &w_cvar,
                                    &w_stop,
                                    Duration::from_millis(20),
                                );
                            }
                        }
                        Err(err) => {
                            eprintln!("argus-rl: [npu] OUT_5 pull warning: {err}");
                            wait_interruptible(
                                &w_lock,
                                &w_cvar,
                                &w_stop,
                                Duration::from_millis(100),
                            );
                        }
                    }

                    if let Some(rem) = interval.checked_sub(loop_start.elapsed())
                        && !rem.is_zero()
                    {
                        wait_interruptible(&w_lock, &w_cvar, &w_stop, rem);
                    }
                }
                // Drops in strict reverse order: `started_out5` (stop OUT_5) -> `out5` (close OUT_5) -> `engine` (destroy CMA pool).
            })
            .map_err(|e| NpuLoadError::Hardware(format!("spawn npu-worker: {e}")))?;

        match start_rx.recv() {
            Ok(Ok(())) => {}
            Ok(Err(err)) => {
                let _ = handle.join();
                return Err(NpuLoadError::Hardware(err));
            }
            Err(_) => {
                let _ = handle.join();
                return Err(NpuLoadError::Hardware(
                    "npu-worker exited before starting OUT_5".to_owned(),
                ));
            }
        }

        *worker_slot = Some(ActiveWorker {
            stop,
            wake_lock,
            wake_cvar,
            handle: Some(handle),
        });
        Ok(initial)
    }

    /// Stop the worker thread, close `OUT_5`, and unload `NpuEngine` (freeing the CMA arena).
    pub fn unload(&self) {
        let mut worker_slot = self.worker.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(mut active) = worker_slot.take() {
            active.stop_and_join();
        }
        *self.latest.lock().unwrap_or_else(|e| e.into_inner()) = NpuSnapshot::default();
        self.metrics.set_npu_loaded(false);
    }
}

impl<B: HdalBackend + 'static> Drop for NpuRunner<B> {
    fn drop(&mut self) {
        self.unload();
    }
}

fn wait_interruptible(lock: &Mutex<()>, cvar: &Condvar, stop: &AtomicBool, dur: Duration) {
    let guard = lock.lock().unwrap_or_else(|e| e.into_inner());
    if stop.load(Ordering::Acquire) {
        return;
    }
    let _ = cvar.wait_timeout(guard, dur);
}

fn map_npu_load_err(err: NpuError) -> NpuLoadError {
    match err {
        NpuError::InvalidModel(msg) => NpuLoadError::BadModel(msg.to_owned()),
        other => NpuLoadError::Hardware(other.to_string()),
    }
}

/// Minimal zero-dependency HTTP/1.1 GET downloader for `--npu-model-url` (`http://host[:port]/path`, `<= 16 MiB`).
pub fn fetch_nvtm_over_http(url: &str) -> Result<(String, Vec<u8>), String> {
    let rest = url
        .strip_prefix("http://")
        .ok_or_else(|| "only http:// URLs are supported for --npu-model-url".to_owned())?;
    let (host_port, path) = match rest.find('/') {
        Some(idx) => (&rest[..idx], &rest[idx..]),
        None => (rest, "/"),
    };
    if host_port.is_empty() {
        return Err("missing host in --npu-model-url".to_owned());
    }
    let target = if host_port.starts_with('[') {
        if host_port.contains("]:") {
            host_port.to_owned()
        } else {
            format!("{host_port}:80")
        }
    } else if host_port.contains(':') {
        host_port.to_owned()
    } else {
        format!("{host_port}:80")
    };

    let addr = target
        .to_socket_addrs()
        .map_err(|e| format!("resolve {target}: {e}"))?
        .next()
        .ok_or_else(|| format!("no address resolved for {target}"))?;

    let mut stream = TcpStream::connect_timeout(&addr, MODEL_URL_IO_TIMEOUT)
        .map_err(|e| format!("connect {addr}: {e}"))?;
    let _ = stream.set_read_timeout(Some(MODEL_URL_IO_TIMEOUT));
    let _ = stream.set_write_timeout(Some(MODEL_URL_IO_TIMEOUT));

    let req = format!(
        "GET {path} HTTP/1.1\r\nHost: {host_port}\r\nConnection: close\r\nUser-Agent: argus-rl/{}\r\n\r\n",
        env!("CARGO_PKG_VERSION")
    );
    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("send GET {url}: {e}"))?;

    let mut raw = Vec::new();
    stream
        .take((MAX_NPU_MODEL_BYTES + 16 * 1024) as u64)
        .read_to_end(&mut raw)
        .map_err(|e| format!("read response from {url}: {e}"))?;

    let header_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| format!("malformed HTTP response from {url}"))?;
    let head = std::str::from_utf8(&raw[..header_end])
        .map_err(|_| format!("non-UTF-8 HTTP response header from {url}"))?;
    let status_code: u16 = head
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse().ok())
        .ok_or_else(|| format!("missing HTTP status from {url}"))?;
    if status_code != 200 {
        return Err(format!("HTTP {status_code} fetching {url}"));
    }

    let body = raw[header_end + 4..].to_vec();
    if body.is_empty() || body.len() > MAX_NPU_MODEL_BYTES {
        return Err(format!(
            "downloaded model size {} out of range 1..={MAX_NPU_MODEL_BYTES}",
            body.len()
        ));
    }

    let name = path
        .rsplit('/')
        .next()
        .filter(|s| !s.is_empty())
        .unwrap_or("model.nvtm")
        .to_owned();
    Ok((name, body))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::net::TcpListener;

    /// Build a minimal valid `.nvtm` v1 binary image for host unit/E2E tests.
    pub fn build_synthetic_nvtm() -> Vec<u8> {
        let mut buf = Vec::new();
        // Header (32 B): magic, ver=1, arena=131072, prog_off=65536, prog_size=64, 2 tensors, 1 blob, 0 relocs
        buf.extend_from_slice(b"NVTM");
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&(128 * 1024u32).to_le_bytes());
        buf.extend_from_slice(&(64 * 1024u32).to_le_bytes());
        buf.extend_from_slice(&64u32.to_le_bytes());
        buf.extend_from_slice(&2u32.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());

        // Tensor 0: input 3x32x32 planar RGB u8 at offset 0 (3072 B)
        let mut t0_name = [0u8; 32];
        t0_name[..6].copy_from_slice(b"images");
        buf.extend_from_slice(&t0_name);
        buf.extend_from_slice(&0u32.to_le_bytes()); // arena_offset
        buf.extend_from_slice(&3u16.to_le_bytes()); // c
        buf.extend_from_slice(&32u16.to_le_bytes()); // h
        buf.extend_from_slice(&32u16.to_le_bytes()); // w
        buf.push(1); // elem_bytes
        buf.push(0x01 | 0x04); // INPUT | PLANAR_RGB_U8
        buf.extend_from_slice(&1.0f32.to_le_bytes());

        // Tensor 1: output 65x1x1 i8 at offset 8192 (65 B: 64 DFL + 1 class)
        let mut t1_name = [0u8; 32];
        t1_name[..4].copy_from_slice(b"out0");
        buf.extend_from_slice(&t1_name);
        buf.extend_from_slice(&8192u32.to_le_bytes());
        buf.extend_from_slice(&65u16.to_le_bytes());
        buf.extend_from_slice(&1u16.to_le_bytes());
        buf.extend_from_slice(&1u16.to_le_bytes());
        buf.push(1); // elem_bytes
        buf.push(0x02); // SIGNED
        buf.extend_from_slice(&0.1f32.to_le_bytes());

        // Blob 0: 64-byte dummy program at arena_offset = 65536
        let blob_data_offset = (buf.len() + 12) as u32;
        buf.extend_from_slice(&(64 * 1024u32).to_le_bytes());
        buf.extend_from_slice(&64u32.to_le_bytes());
        buf.extend_from_slice(&blob_data_offset.to_le_bytes());
        buf.extend_from_slice(&[0u8; 64]);
        buf
    }

    #[test]
    fn fetch_nvtm_over_http_downloads_valid_payload() {
        let payload = build_synthetic_nvtm();
        let expected = payload.clone();
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();

        let srv = thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut req_buf = [0u8; 512];
            let _ = s.read(&mut req_buf);
            let hdr = format!(
                "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                payload.len()
            );
            s.write_all(hdr.as_bytes()).unwrap();
            s.write_all(&payload).unwrap();
        });

        let url = format!("http://{addr}/models/yolov8n.nvtm");
        let (name, got) = fetch_nvtm_over_http(&url).unwrap();
        srv.join().unwrap();
        assert_eq!(name, "yolov8n.nvtm");
        assert_eq!(got, expected);
    }
}
