//! `argus-rl` — Lightweight Novatek HDAL camera daemon for Argus.
//!
//! Serves dual-stream RTSP-over-TCP (`/main` 4K H.265 + optional 16 kHz mono AAC audio,
//! `/sub` 640x360 H.264), hardware JPEG snapshots (`/snapshot.jpg`), `/healthz`,
//! Prometheus `/metrics`, day/night IR control (`/api/v1/ir`), ISP 3DNR hardware
//! motion status (`/api/v1/motion`), optional `/dev/watchdog` petting, degraded
//! recovery mode (`--recovery-on-hdal-error`), diagnostics (`/api/v1/diag`),
//! `hdal-smoke` trigger (`/api/v1/smoke`), constant-RAM streaming OTA (`/api/v1/ota/pak`),
//! and clean reboot (`/api/v1/reboot`).

mod api_json;
mod cli;
mod daemon;
mod diag;
mod http;
mod ir_json;
mod metrics;
mod net;
mod npu_runner;
mod onvif_bridge;
mod ota;
mod persist;
mod ptz_json;
mod signal;
mod smoke;
mod sntp;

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
        conf_path: mock_board.conf_path(),
        auth_env_path: mock_board.auth_env_path(),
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
        let res = run_live_daemon(
            backend,
            args,
            &runtime,
            shutdown,
            Some(signal::shutdown_requested),
            |ep| log_listening("direct-ioctl", ep),
        );
        return recover_runtime_error(res, args, &runtime, signal::shutdown_requested, |ep| {
            log_listening("direct-ioctl", ep)
        });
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

    let res = run_live_daemon(
        backend,
        args,
        &runtime,
        shutdown,
        Some(signal::shutdown_requested),
        |ep| log_listening("live", ep),
    );
    recover_runtime_error(res, args, &runtime, signal::shutdown_requested, |ep| {
        log_listening("live", ep)
    })
}

/// If `--recovery-on-hdal-error` is enabled and a fatal runtime error occurs after
/// bring-up (and was NOT triggered by an external SIGINT/SIGTERM), stay alive in
/// HTTP-only degraded recovery mode so `:8080` (`/api/v1/diag`, `/api/v1/ota/pak`)
/// remains stably reachable without a crash-restart loop.
fn recover_runtime_error<R>(
    res: Result<(), String>,
    args: &cli::CliArgs,
    runtime: &DaemonRuntime,
    external_stop: fn() -> bool,
    on_ready: R,
) -> Result<(), String>
where
    R: FnOnce(BoundEndpoints),
{
    match res {
        Ok(()) => Ok(()),
        Err(err) if args.recovery_on_hdal_error && !external_stop() => {
            eprintln!(
                "argus-rl: fatal runtime HDAL error ({err}); switching to degraded recovery mode"
            );
            // Use a fresh shutdown flag because the failing pull thread set the
            // live pipeline's `shutdown` flag to tear down HDAL cleanly.
            let recovery_shutdown = Arc::new(AtomicBool::new(false));
            run_degraded_recovery(
                err,
                args,
                runtime,
                recovery_shutdown,
                Some(external_stop),
                on_ready,
            )
        }
        Err(err) => Err(err),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::TcpStream;
    use std::sync::atomic::Ordering;
    use std::sync::mpsc;

    static TEST_RECOVERY_STOP: AtomicBool = AtomicBool::new(false);

    fn test_stop_flag() -> bool {
        TEST_RECOVERY_STOP.load(Ordering::Acquire)
    }

    #[test]
    fn runtime_error_enters_degraded_recovery_when_enabled_and_not_signaled() {
        let board = MockBoardDir::create("runtime-recovery", "nvt_sen_imx415").unwrap();
        let runtime = DaemonRuntime {
            board_paths: board.board_paths().clone(),
            diag_paths: board.diag_paths().clone(),
            ..DaemonRuntime::default()
        };
        let args = cli::CliArgs {
            http_bind: "127.0.0.1:0".parse().unwrap(),
            recovery_on_hdal_error: true,
            ..cli::CliArgs::default()
        };

        // When signal is already requested, do NOT enter recovery.
        TEST_RECOVERY_STOP.store(true, Ordering::Release);
        let err = recover_runtime_error(
            Err("simulated pull error".to_owned()),
            &args,
            &runtime,
            test_stop_flag,
            |_| panic!("should not start degraded recovery when signal requested"),
        )
        .unwrap_err();
        assert!(err.contains("simulated pull error"));

        // When recovery is disabled, return Err directly.
        TEST_RECOVERY_STOP.store(false, Ordering::Release);
        let disabled_args = cli::CliArgs {
            recovery_on_hdal_error: false,
            ..args.clone()
        };
        assert!(
            recover_runtime_error(
                Err("simulated pull error".to_owned()),
                &disabled_args,
                &runtime,
                test_stop_flag,
                |_| panic!("should not start degraded recovery when flag disabled"),
            )
            .is_err()
        );

        // When recovery is enabled and no signal arrived, hold HTTP stably open in degraded mode!
        let (tx, rx) = mpsc::channel();
        let args_run = args.clone();
        let runtime_run = runtime.clone();
        let handle = std::thread::spawn(move || {
            recover_runtime_error(
                Err("[audio] pull_frame failed: zero size".to_owned()),
                &args_run,
                &runtime_run,
                test_stop_flag,
                move |ep| {
                    let _ = tx.send(ep);
                },
            )
        });

        let ep = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert!(ep.degraded);
        assert!(ep.rtsp_addr.is_none());

        let mut stream = TcpStream::connect(ep.http_addr).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        stream
            .write_all(b"GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n")
            .unwrap();
        let mut resp = String::new();
        stream.read_to_string(&mut resp).unwrap();
        assert!(resp.contains("\"status\":\"degraded\""), "{resp}");
        assert!(
            resp.contains("\"hdal_error\":\"[audio] pull_frame failed: zero size\""),
            "{resp}"
        );

        TEST_RECOVERY_STOP.store(true, Ordering::Release);
        handle.join().unwrap().unwrap();
        TEST_RECOVERY_STOP.store(false, Ordering::Release);
    }
}
