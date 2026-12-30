//! Dual-stream HDAL smoke-test pipeline (main 4K H.265 + sub 640x360 H.264).
//!
//! Generic over `nvt_hdal::HdalBackend` so the exact same startup, concurrent pull,
//! Annex-B validation, and reverse-order RAII teardown code runs on both live
//! `libhdal.so` hardware and host `MockBackend` unit tests / `--dry-run-mock`.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use nvt_board::{BoardPaths, DEFAULT_ISP_DTB_PATH, IspDevice, IspMode, resolve_isp_profile};
use nvt_hdal::sys::{
    HD_CODEC_TYPE_H264, HD_CODEC_TYPE_H265, HD_COMMON_MEM_DDR_ID_0, HD_H264E_CABAC_CODING,
    HD_H264E_LEVEL_3_1, HD_H264E_MAIN_PROFILE, HD_H265E_CABAC_CODING, HD_H265E_LEVEL_5_0,
    HD_H265E_MAIN_PROFILE, HD_RC_MODE_CBR, HD_VIDEO_PXLFMT_RAW12, HD_VIDEO_PXLFMT_YUV420,
    HD_VIDEO_PXLFMT_YUV420_NVX2, HD_VIDEOCAP_0_CTRL, HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0,
    HD_VIDEOCAP_CTRL_FUNC_AE, HD_VIDEOCAP_CTRL_FUNC_AWB, HD_VIDEOCAP_SEN_MODE_AUTO,
    HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_0, HD_VIDEOENC_0_OUT_1,
    HD_VIDEOPROC_0_CTRL, HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, HD_VIDEOPROC_0_OUT_4,
    HD_VIDEOPROC_CTRL_FUNC_3DNR, HD_VIDEOPROC_PIPE_RAWALL, HdDim, HdH26xEncRcCbr, HdVideocapCtrl,
    HdVideocapDrvConfig, HdVideocapFuncConfig, HdVideocapIn, HdVideocapOut, HdVideoencIn,
    HdVideoencOutH26x, HdVideoencPathConfig, HdVideoprocCtrl, HdVideoprocDevConfig,
    HdVideoprocFuncConfigCtrl, HdVideoprocOut, hd_video_frc_ratio,
};
use nvt_hdal::{
    HdalBackend, HdalContext, MemPools, StartedVideoEnc, VideoCap, VideoEnc, VideoProc,
    dual_stream_pools_for_sensor,
};

use crate::annexb::Codec;
use crate::cli::DEFAULT_PULL_TIMEOUT_MS;
use crate::stats::StreamStats;

/// Main stream geometry & codec parameters (4K H.265 @ 25 fps).
pub const MAIN_WIDTH: u32 = 3840;
pub const MAIN_HEIGHT: u32 = 2160;
pub const MAIN_FPS: u32 = 25;
pub const MAIN_GOP: u32 = 50;
pub const MAIN_MAX_BITRATE_BPS: u32 = 6_000_000;
pub const MAIN_TARGET_BITRATE_BPS: u32 = 4_000_000;

/// Sub stream geometry & codec parameters (640x360 H.264 @ 7 fps).
pub const SUB_WIDTH: u32 = 640;
pub const SUB_HEIGHT: u32 = 360;
pub const SUB_FPS: u32 = 7;
pub const SUB_GOP: u32 = 14;
pub const SUB_MAX_BITRATE_BPS: u32 = 512_000;
pub const SUB_TARGET_BITRATE_BPS: u32 = 384_000;

/// Encoder bitstream ring-buffer duration in milliseconds.
pub const ENC_BUF_MS: u32 = 3000;

/// Maximum consecutive 500 ms pull timeouts before aborting a stalled stream (10 s).
pub const MAX_CONSECUTIVE_TIMEOUTS: u32 = 20;

/// Configuration for a smoke-test pipeline run.
pub struct PipelineConfig<'a> {
    /// Active sensor driver name (e.g. `"nvt_sen_imx415"`).
    pub sensor_driver_name: &'a str,
    /// Number of frames to pull per stream.
    pub target_frames: usize,
    /// Per-pull timeout in milliseconds.
    pub pull_timeout_ms: i32,
    /// Optional ISP day profile loader hook invoked right after `videocap` `CTRL`.
    pub isp_cfg_dir: Option<&'a Path>,
    /// Board paths for `/dev/nvt_isp` when `isp_cfg_dir` is `Some`.
    pub board_paths: &'a BoardPaths,
    /// Optional directory to dump raw `main.h265` and `sub.h264`.
    pub dump_dir: Option<&'a Path>,
}

/// Completed smoke-test report for both streams.
#[derive(Debug, Clone)]
pub struct SmokeReport {
    pub main: StreamStats,
    pub sub: StreamStats,
    pub interrupted: bool,
}

/// Execute the complete Milestone 1 dual-stream bring-up, concurrent pull, Annex-B
/// validation, and exact reverse-order RAII teardown.
pub fn run_smoke_pipeline<B, F>(
    backend: Arc<B>,
    cfg: &PipelineConfig<'_>,
    shutdown_check: F,
) -> Result<SmokeReport, String>
where
    B: HdalBackend,
    F: Fn() -> bool + Sync,
{
    if cfg.target_frames == 0 {
        return Err("target_frames must be >= 1".to_owned());
    }

    // Prepare optional dump files before entering the hot pull loop (zero hot-path allocs).
    let (mut main_dump, mut sub_dump) = if let Some(dir) = cfg.dump_dir {
        fs::create_dir_all(dir)
            .map_err(|e| format!("failed to create dump dir {}: {e}", dir.display()))?;
        let main_path = dir.join("main.h265");
        let sub_path = dir.join("sub.h264");
        let f_main = File::create(&main_path)
            .map_err(|e| format!("failed to create {}: {e}", main_path.display()))?;
        let f_sub = File::create(&sub_path)
            .map_err(|e| format!("failed to create {}: {e}", sub_path.display()))?;
        (
            Some(BufWriter::with_capacity(64 * 1024, f_main)),
            Some(BufWriter::with_capacity(16 * 1024, f_sub)),
        )
    } else {
        (None, None)
    };

    // -----------------------------------------------------------------------
    // 1. Common init & verified DRAM memory pools (128 MiB FDT media region)
    // -----------------------------------------------------------------------
    // Declared in strict bring-up order so Rust drops in exact reverse order:
    // stop -> munmap -> unbind -> close -> uninit -> mem_uninit -> common_uninit.
    let ctx = HdalContext::init(backend).map_err(|e| e.to_string())?;
    let pool_cfg =
        dual_stream_pools_for_sensor(cfg.sensor_driver_name, None).map_err(|e| e.to_string())?;
    let _mem = MemPools::init(&ctx, &pool_cfg).map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 2. Module init
    // -----------------------------------------------------------------------
    let cap = VideoCap::init(&ctx).map_err(|e| e.to_string())?;
    let proc = VideoProc::init(&ctx).map_err(|e| e.to_string())?;
    let enc = VideoEnc::init(&ctx).map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 3. Configure videocap & load day ISP .cfg
    // -----------------------------------------------------------------------
    let cap_ctrl = cap
        .open_ctrl(HD_VIDEOCAP_0_CTRL)
        .map_err(|e| e.to_string())?;
    let drv_cfg = HdVideocapDrvConfig::mipi_csi_default(cfg.sensor_driver_name)
        .map_err(|e| format!("invalid sensor driver name: {e}"))?;
    cap_ctrl
        .set_drv_config(&drv_cfg)
        .map_err(|e| e.to_string())?;
    cap_ctrl
        .set_ctrl(&HdVideocapCtrl {
            func: HD_VIDEOCAP_CTRL_FUNC_AE | HD_VIDEOCAP_CTRL_FUNC_AWB,
        })
        .map_err(|e| e.to_string())?;

    if let Some(isp_cfg_dir) = cfg.isp_cfg_dir {
        let sensor = nvt_board::SensorInfo::from_raw(cfg.sensor_driver_name)
            .map_err(|e| format!("parse sensor name: {e}"))?;
        let profile = resolve_isp_profile(
            &sensor,
            IspMode::Day,
            isp_cfg_dir,
            Path::new(DEFAULT_ISP_DTB_PATH),
        );
        let profile_path = match &profile {
            nvt_board::IspProfile::Cfg(p) | nvt_board::IspProfile::Dtsi(p) => p,
        };
        eprintln!(
            "Loading day ISP profile for {}: {}",
            sensor.driver_name,
            profile_path.display()
        );
        let isp = IspDevice::open(cfg.board_paths).map_err(|e| e.to_string())?;
        isp.reload_profile(0, &profile).map_err(|e| e.to_string())?;
    }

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
    // NA51089 SIE1 does not support RAW compression (`RAW12_NRX` fails `hd_videocap_start` with -35).
    cap_path
        .set_out(&HdVideocapOut {
            dim: HdDim {
                w: MAIN_WIDTH,
                h: MAIN_HEIGHT,
            },
            pxlfmt: HD_VIDEO_PXLFMT_RAW12,
            dir: 0,
            frc: 0,
            depth: 0,
        })
        .map_err(|e| e.to_string())?;
    // Verified DRAM mode (`out_func = 0`): 4K exceeds NA51089 2688 px max DIRECT stripe width.
    cap_path
        .set_func_config(&HdVideocapFuncConfig {
            ddr_id: HD_COMMON_MEM_DDR_ID_0,
            out_func: 0,
        })
        .map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 4. Configure videoproc (main 4K NVX2 on OUT_4 + 3DNR ref, sub 640x360@7fps NV12 on OUT_0)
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
    // Verified DRAM mode (`in_func = 0`) matching videocap DRAM output.
    proc_ctrl
        .set_func_config(&HdVideoprocFuncConfigCtrl {
            ddr_id: HD_COMMON_MEM_DDR_ID_0,
            in_func: 0,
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
            pxlfmt: HD_VIDEO_PXLFMT_YUV420_NVX2,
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
    // 5. Configure videoenc (main 4K H.265 + sub 640x360@7fps H.264)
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
            pxl_fmt: HD_VIDEO_PXLFMT_YUV420_NVX2,
            dir: 0,
            frc: hd_video_frc_ratio(1, 1),
        })
        .map_err(|e| e.to_string())?;
    enc_main
        .set_out_h26x(&HdVideoencOutH26x {
            codec_type: HD_CODEC_TYPE_H265,
            gop_num: MAIN_GOP,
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
    // 6. Bind graph & start paths + mmap encoder ring buffers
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

    let _run_cap = cap_path.start().map_err(|e| e.to_string())?;
    let _run_proc_main = proc_main.start().map_err(|e| e.to_string())?;
    let _run_proc_sub = proc_sub.start().map_err(|e| e.to_string())?;
    let run_enc_main = enc_main.start_and_mmap().map_err(|e| e.to_string())?;
    let run_enc_sub = enc_sub.start_and_mmap().map_err(|e| e.to_string())?;

    // -----------------------------------------------------------------------
    // 7. Concurrent pull loop (one OS thread per stream, zero hot-path allocs)
    // -----------------------------------------------------------------------
    let abort_flag = AtomicBool::new(false);
    let stop_now = || shutdown_check() || abort_flag.load(Ordering::Relaxed);
    let target = cfg.target_frames as u64;
    let timeout_ms = if cfg.pull_timeout_ms > 0 {
        cfg.pull_timeout_ms
    } else {
        DEFAULT_PULL_TIMEOUT_MS
    };

    let (main_res, sub_res) = std::thread::scope(|s| {
        let t_main = s.spawn(|| {
            let res = pull_stream_loop(
                "main",
                Codec::H265,
                &run_enc_main,
                target,
                timeout_ms,
                &stop_now,
                main_dump.as_mut(),
            );
            if res.is_err() {
                abort_flag.store(true, Ordering::SeqCst);
            }
            res
        });

        let t_sub = s.spawn(|| {
            let res = pull_stream_loop(
                "sub",
                Codec::H264,
                &run_enc_sub,
                target,
                timeout_ms,
                &stop_now,
                sub_dump.as_mut(),
            );
            if res.is_err() {
                abort_flag.store(true, Ordering::SeqCst);
            }
            res
        });

        let r_main = t_main
            .join()
            .unwrap_or_else(|_| Err("main pull thread panicked".to_owned()));
        let r_sub = t_sub
            .join()
            .unwrap_or_else(|_| Err("sub pull thread panicked".to_owned()));
        (r_main, r_sub)
    });

    if let Some(mut w) = main_dump {
        w.flush()
            .map_err(|e| format!("failed to flush main.h265: {e}"))?;
    }
    if let Some(mut w) = sub_dump {
        w.flush()
            .map_err(|e| format!("failed to flush sub.h264: {e}"))?;
    }

    let main_stats = main_res?;
    let sub_stats = sub_res?;
    let interrupted = shutdown_check();

    // RAII teardown executes automatically as locals drop in exact reverse order:
    // run_enc_sub -> run_enc_main -> _run_proc_sub -> _run_proc_main -> _run_cap
    // -> _bind_sub -> _bind_main -> _bind_cap -> paths/ctrls -> modules -> _mem -> ctx.
    Ok(SmokeReport {
        main: main_stats,
        sub: sub_stats,
        interrupted,
    })
}

/// Pull `target_frames` encoded frames from a single encoder path.
///
/// Hot path performs zero heap allocations: `HdVideoencBs` lives on the stack,
/// `MmapRingBuf::slice` returns borrowed slices (`(&[u8], &[u8])`), `StreamValidator`
/// updates stack counters, and `BitstreamGuard` releases the encoder buffer immediately.
fn pull_stream_loop<B, F, W>(
    name: &'static str,
    codec: Codec,
    enc: &StartedVideoEnc<'_, B>,
    target_frames: u64,
    timeout_ms: i32,
    stop_now: &F,
    mut dump_writer: Option<&mut W>,
) -> Result<StreamStats, String>
where
    B: HdalBackend,
    F: Fn() -> bool,
    W: Write,
{
    let mut stats = StreamStats::new(name, codec);
    let mut consecutive_timeouts = 0u32;
    let start_time = Instant::now();

    while stats.frames < target_frames && !stop_now() {
        let t0 = Instant::now();
        match enc.pull_frame(timeout_ms) {
            Ok(guard) => {
                stats.record_pull_latency(t0.elapsed());
                consecutive_timeouts = 0;

                let pack_count = guard.pack_count();
                for i in 0..pack_count {
                    let pack = guard
                        .pack_data(i)
                        .map_err(|e| format!("[{name}] pack {i} read failed: {e}"))?;
                    let (first, second) = pack.as_slices();
                    stats.bytes += pack.len() as u64;
                    let _ = stats.validator.inspect_pack(first, second);
                    if let Some(ref mut writer) = dump_writer {
                        pack.write_to(&mut **writer)
                            .map_err(|e| format!("[{name}] dump write failed: {e}"))?;
                    }
                }

                stats.frames += 1;
                guard
                    .release()
                    .map_err(|e| format!("[{name}] release_out_buf failed: {e}"))?;
            }
            Err(err) if err.is_timeout() => {
                stats.timeouts += 1;
                consecutive_timeouts += 1;
                if consecutive_timeouts >= MAX_CONSECUTIVE_TIMEOUTS {
                    return Err(format!(
                        "[{name}] timed out {consecutive_timeouts} consecutive times ({} ms each) after {} frames",
                        timeout_ms, stats.frames
                    ));
                }
            }
            Err(err) => {
                return Err(format!("[{name}] pull_frame failed: {err}"));
            }
        }
    }

    stats.elapsed = start_time.elapsed();
    Ok(stats)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;

    use nvt_hdal::sys::{
        H264_NALU_IDR, H264_NALU_PPS, H264_NALU_SPS, H265_NALU_IDR_W_RADL, H265_NALU_PPS,
        H265_NALU_SPS, H265_NALU_VPS, HD_DAL_VIDEOENC_BASE, hd_path_id,
    };
    use nvt_hdal::{MockBackend, MockOp};

    use crate::annexb::StreamValidator;

    static TMP_SEQ: AtomicU64 = AtomicU64::new(0);

    struct TempDir(std::path::PathBuf);
    impl TempDir {
        fn new(tag: &str) -> Self {
            let n = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
            let dir =
                std::env::temp_dir().join(format!("hdal-smoke-{tag}-{}-{n}", std::process::id()));
            fs::create_dir_all(&dir).unwrap();
            Self(dir)
        }
    }
    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn e2e_mock_dual_stream_pipeline_verifies_50_frames_and_teardown() {
        let mock = MockBackend::with_synthetic_dual_stream(50);
        let dump = TempDir::new("e2e-50");
        let board_paths = BoardPaths::default();
        let cfg = PipelineConfig {
            sensor_driver_name: "nvt_sen_imx415",
            target_frames: 50,
            pull_timeout_ms: 100,
            isp_cfg_dir: None,
            board_paths: &board_paths,
            dump_dir: Some(&dump.0),
        };

        let report = run_smoke_pipeline(mock.clone(), &cfg, || false).unwrap();
        assert!(!report.interrupted);
        assert_eq!(report.main.frames, 50);
        assert_eq!(report.sub.frames, 50);
        assert!(
            report
                .main
                .validator
                .verify_complete(report.main.frames)
                .is_ok()
        );
        assert!(
            report
                .sub
                .validator
                .verify_complete(report.sub.frames)
                .is_ok()
        );
        assert!(report.main.validator.vps_count >= 1);
        assert!(report.main.validator.sps_count >= 1);
        assert!(report.main.validator.pps_count >= 1);
        assert!(report.main.validator.idr_count >= 1);
        assert!(report.sub.validator.sps_count >= 1);
        assert!(report.sub.validator.pps_count >= 1);
        assert!(report.sub.validator.idr_count >= 1);
        assert_eq!(report.main.validator.malformed_packs, 0);
        assert_eq!(report.sub.validator.malformed_packs, 0);

        // Verify dumped bitstreams are non-empty valid Annex-B files.
        let main_bytes = fs::read(dump.0.join("main.h265")).unwrap();
        let sub_bytes = fs::read(dump.0.join("sub.h264")).unwrap();
        assert_eq!(main_bytes.len() as u64, report.main.bytes);
        assert_eq!(sub_bytes.len() as u64, report.sub.bytes);

        let mut recheck_main = StreamValidator::new(Codec::H265);
        recheck_main.inspect_pack(&main_bytes, &[]).unwrap();
        assert!(recheck_main.verify_complete(50).is_ok());

        let mut recheck_sub = StreamValidator::new(Codec::H264);
        recheck_sub.inspect_pack(&sub_bytes, &[]).unwrap();
        assert!(recheck_sub.verify_complete(50).is_ok());

        // Verify zero leaked blocks/mmaps and exact reverse-order teardown.
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);

        let ops = mock.ops();
        let enc_main_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let enc_sub_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 1, 1);
        let pos = |op: MockOp| ops.iter().position(|x| *x == op).unwrap();

        let stop_sub = pos(MockOp::VideoencStop(enc_sub_id));
        let stop_main = pos(MockOp::VideoencStop(enc_main_id));
        let unbind_sub = pos(MockOp::VideoprocUnbind(HD_VIDEOPROC_0_OUT_0));
        let unbind_cap = pos(MockOp::VideocapUnbind(HD_VIDEOCAP_0_OUT_0));
        let close_main = pos(MockOp::VideoencClose(enc_main_id));
        let uninit_enc = pos(MockOp::VideoencUninit);
        let uninit_mem = pos(MockOp::MemUninit);
        let uninit_common = pos(MockOp::CommonUninit);

        let munmaps: Vec<usize> = ops
            .iter()
            .enumerate()
            .filter_map(|(i, op)| matches!(op, MockOp::MemMunmap(_, _)).then_some(i))
            .collect();
        assert_eq!(munmaps.len(), 2);
        assert!(stop_sub < munmaps[0]);
        assert!(stop_main < munmaps[1]);
        assert!(munmaps[1] < unbind_sub);
        assert!(unbind_sub < unbind_cap);
        assert!(unbind_cap < close_main);
        assert!(close_main < uninit_enc);
        assert!(uninit_enc < uninit_mem);
        assert!(uninit_mem < uninit_common);
    }

    #[test]
    fn e2e_mock_wrapped_ring_buffer_frames_validate_cleanly() {
        let mock = MockBackend::new();
        let main_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let sub_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 1, 1);

        // Concatenate valid Annex-B H.265 VPS+SPS+PPS+IDR in a single wrapped ring pack.
        let hevc_wrapped = [
            0, 0, 0, 1, 0x40, 0x01, 0xaa, // VPS (32)
            0, 0, 0, 1, 0x42, 0x01, 0xbb, // SPS (33)
            0, 0, 1, 0x44, 0x01, 0xcc, // PPS (34)
            0, 0, 0, 1, 0x26, 0x01, 0xdd, 0xee, // IDR_W_RADL (19)
        ];
        mock.enqueue_wrapped_pack(
            main_id,
            HD_CODEC_TYPE_H265,
            H265_NALU_IDR_W_RADL,
            &hevc_wrapped,
        );

        let avc_wrapped = [
            0, 0, 0, 1, 0x67, 0x4d, 0x00, 0x1f, // SPS (7)
            0, 0, 1, 0x68, 0xee, 0x3c, // PPS (8)
            0, 0, 0, 1, 0x65, 0x88, 0x84, // IDR (5)
        ];
        mock.enqueue_wrapped_pack(sub_id, HD_CODEC_TYPE_H264, H264_NALU_IDR, &avc_wrapped);

        let board_paths = BoardPaths::default();
        let cfg = PipelineConfig {
            sensor_driver_name: "nvt_sen_gc8613",
            target_frames: 1,
            pull_timeout_ms: 100,
            isp_cfg_dir: None,
            board_paths: &board_paths,
            dump_dir: None,
        };

        let report = run_smoke_pipeline(mock.clone(), &cfg, || false).unwrap();
        assert!(
            report
                .main
                .validator
                .verify_complete(report.main.frames)
                .is_ok()
        );
        assert!(
            report
                .sub
                .validator
                .verify_complete(report.sub.frames)
                .is_ok()
        );
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
    }

    #[test]
    fn e2e_mock_detects_malformed_bitstream_and_releases_resources() {
        let mock = MockBackend::new();
        let main_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let sub_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 1, 1);

        // Missing Annex-B start code on main stream
        mock.enqueue_wrapped_pack(
            main_id,
            HD_CODEC_TYPE_H265,
            H265_NALU_VPS,
            &[0xde, 0xad, 0xbe, 0xef],
        );
        // Valid sub stream frame
        let avc_ok = [
            0, 0, 0, 1, 0x67, 1, 0, 0, 0, 1, 0x68, 2, 0, 0, 0, 1, 0x65, 3,
        ];
        mock.enqueue_wrapped_pack(sub_id, HD_CODEC_TYPE_H264, H264_NALU_SPS, &avc_ok);
        let _ = (H265_NALU_SPS, H265_NALU_PPS, H264_NALU_PPS);

        let board_paths = BoardPaths::default();
        let cfg = PipelineConfig {
            sensor_driver_name: "nvt_sen_imx415",
            target_frames: 1,
            pull_timeout_ms: 100,
            isp_cfg_dir: None,
            board_paths: &board_paths,
            dump_dir: None,
        };

        let report = run_smoke_pipeline(mock.clone(), &cfg, || false).unwrap();
        assert_eq!(report.main.validator.malformed_packs, 1);
        assert!(
            report
                .main
                .validator
                .verify_complete(report.main.frames)
                .is_err()
        );
        assert!(
            report
                .sub
                .validator
                .verify_complete(report.sub.frames)
                .is_ok()
        );
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
    }

    #[test]
    fn e2e_mock_honors_shutdown_flag_cleanly() {
        let mock = MockBackend::with_synthetic_dual_stream(10);
        let board_paths = BoardPaths::default();
        let cfg = PipelineConfig {
            sensor_driver_name: "nvt_sen_imx415",
            target_frames: 10,
            pull_timeout_ms: 100,
            isp_cfg_dir: None,
            board_paths: &board_paths,
            dump_dir: None,
        };

        let report = run_smoke_pipeline(mock.clone(), &cfg, || true).unwrap();
        assert!(report.interrupted);
        assert_eq!(report.main.frames, 0);
        assert_eq!(report.sub.frames, 0);
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
    }
}
