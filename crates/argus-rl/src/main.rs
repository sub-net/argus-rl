//! `argus-rl` — Lightweight Novatek HDAL camera daemon for Argus.
//!
//! Serves dual-stream RTSP-over-TCP (`/main` 4K H.265 + optional 16 kHz mono AAC audio,
//! `/sub` 640x360 H.264), hardware JPEG snapshots (`/snapshot.jpg`), `/healthz`,
//! Prometheus `/metrics`, day/night IR control (`/api/v1/ir`), ISP 3DNR hardware
//! motion status (`/api/v1/motion`), optional `/dev/watchdog` petting, degraded
//! recovery mode (`--recovery-on-hdal-error`), diagnostics (`/api/v1/diag`),
//! `hdal-smoke` trigger (`/api/v1/smoke`), constant-RAM streaming OTA (`/api/v1/ota/pak`),
//! and clean reboot (`/api/v1/reboot`).

mod cli;
mod daemon;
mod diag;
mod http;
mod ir_json;
mod metrics;
mod net;
mod ota;
mod ptz_json;
mod signal;
mod smoke;

use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::Duration;

use nvt_board::{BoardPaths, IrCutController};
use nvt_hdal::{DirectIoctlBackend, LibHdalBackend, MockBackend};

use crate::cli::{ParseOutcome, USAGE, parse_args};
use crate::daemon::{
    BoardCapabilities, BoundEndpoints, DaemonRuntime, MockBoardDir, run_degraded_recovery,
    run_live_daemon, run_mock_isp_daemon,
};

fn main() -> ExitCode {
    let args = match parse_args(std::env::args_os().skip(1)) {
        Ok(ParseOutcome::Run(args)) => args,
        Ok(ParseOutcome::Help) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Ok(ParseOutcome::Version) => {
            println!("argus-rl {}", env!("CARGO_PKG_VERSION"));
            return ExitCode::SUCCESS;
        }
        Err(err) => {
            eprintln!("error: {err}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    if !args.dry_run_mock {
        // Under release `panic = "abort"`, Rust does not unwind `Drop` guards.
        // Install a panic hook before hardware init so IR-cut H-bridge coils
        // (`gpio34`/`gpio35`) are always de-energized to `(0, 0)` on any panic.
        let prev_hook = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            let _ = IrCutController::deenergize_paths(&BoardPaths::default());
            prev_hook(info);
        }));
    }

    if let Err(err) = signal::install_signal_handlers() {
        eprintln!("error: failed to install signal handlers: {err}");
        return ExitCode::FAILURE;
    }

    let shutdown = Arc::new(AtomicBool::new(false));
    let res = if args.dry_run_mock {
        run_dry_run_mock(&args, shutdown)
    } else {
        run_live(&args, shutdown)
    };

    match res {
        Ok(()) => {
            eprintln!("argus-rl: clean shutdown complete");
            ExitCode::SUCCESS
        }
        Err(err) => {
            eprintln!("argus-rl: fatal error: {err}");
            ExitCode::FAILURE
        }
    }
}

fn log_listening(mode_label: &str, ep: BoundEndpoints) {
    if ep.degraded {
        eprintln!(
            "argus-rl {} ({mode_label}, DEGRADED RECOVERY) listening: http={}",
            env!("CARGO_PKG_VERSION"),
            ep.http_addr
        );
    } else if let Some(rtsp) = ep.rtsp_addr {
        eprintln!(
            "argus-rl {} ({mode_label}) listening: rtsp={rtsp} http={}",
            env!("CARGO_PKG_VERSION"),
            ep.http_addr
        );
    }
}

fn run_dry_run_mock(args: &cli::CliArgs, shutdown: Arc<AtomicBool>) -> Result<(), String> {
    if args.ota_mtd9_device.is_some() {
        return Err("--ota-mtd9-device cannot be combined with --dry-run-mock".to_owned());
    }
    let mock_board = MockBoardDir::create("dry-run", "nvt_sen_imx415")?;
    let mock_backend = MockBackend::with_synthetic_dual_stream(25);
    let runtime = DaemonRuntime {
        board_paths: mock_board.board_paths().clone(),
        diag_paths: mock_board.diag_paths().clone(),
        capabilities: BoardCapabilities::mock_all(),
        fast_ir_delays: true,
        mock_ircut_pulse: Duration::from_millis(1),
        reboot_hook: Some(Arc::new(|| {
            eprintln!("argus-rl: --dry-run-mock: skipping host libc::reboot");
        })),
        ..DaemonRuntime::default()
    };

    run_mock_isp_daemon(
        mock_backend,
        args,
        &runtime,
        shutdown,
        Some(signal::shutdown_requested),
        |ep| log_listening("dry-run-mock", ep),
    )
}

fn run_live(args: &cli::CliArgs, shutdown: Arc<AtomicBool>) -> Result<(), String> {
    let runtime = DaemonRuntime {
        capabilities: if args.mock_ptz {
            BoardCapabilities::mock_all()
        } else {
            BoardCapabilities::none()
        },
        ..DaemonRuntime::default()
    };

    if args.direct_ioctl {
        let backend = match DirectIoctlBackend::open() {
            Ok(b) => Arc::new(b),
            Err(e) => {
                let err_msg = format!("failed to open direct ioctl backend: {e}");
                if args.recovery_on_hdal_error {
                    return run_degraded_recovery(
                        err_msg,
                        args,
                        &runtime,
                        shutdown,
                        Some(signal::shutdown_requested),
                        |ep| log_listening("direct-ioctl", ep),
                    );
                }
                return Err(err_msg);
            }
        };
        return run_live_daemon(
            backend,
            args,
            &runtime,
            shutdown,
            Some(signal::shutdown_requested),
            |ep| log_listening("direct-ioctl", ep),
        );
    }

    let backend = match LibHdalBackend::load(args.hdal_lib.as_deref()) {
        Ok(b) => Arc::new(b),
        Err(e) => {
            let err_msg = format!("failed to load libhdal.so: {e}");
            if args.recovery_on_hdal_error {
                return run_degraded_recovery(
                    err_msg,
                    args,
                    &runtime,
                    shutdown,
                    Some(signal::shutdown_requested),
                    |ep| log_listening("live", ep),
                );
            }
            return Err(err_msg);
        }
    };

    run_live_daemon(
        backend,
        args,
        &runtime,
        shutdown,
        Some(signal::shutdown_requested),
        |ep| log_listening("live", ep),
    )
}
