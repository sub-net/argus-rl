mod annexb;
mod cli;
mod pipeline;
mod signal;
mod stats;

use std::process::ExitCode;
use std::sync::Arc;

use nvt_board::{BoardPaths, detect_sensor};
use nvt_hdal::{DirectIoctlBackend, LibHdalBackend, MockBackend};

use crate::cli::{CliArgs, DEFAULT_PULL_TIMEOUT_MS, ParseOutcome, USAGE, parse_args};
use crate::pipeline::{PipelineConfig, SmokeReport, run_smoke_pipeline};
use crate::signal::{install_signal_handlers, shutdown_requested};

fn main() -> ExitCode {
    let outcome = match parse_args(std::env::args_os().skip(1)) {
        Ok(o) => o,
        Err(err) => {
            eprintln!("error: {err}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    let args = match outcome {
        ParseOutcome::Help => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        ParseOutcome::Version => {
            println!("hdal-smoke {}", env!("CARGO_PKG_VERSION"));
            return ExitCode::SUCCESS;
        }
        ParseOutcome::Run(args) => args,
    };

    if let Err(err) = install_signal_handlers() {
        eprintln!("error: failed to install SIGINT/SIGTERM handlers: {err}");
        return ExitCode::FAILURE;
    }

    match run(args) {
        Ok(report) => {
            println!("{}", report.main);
            println!("{}", report.sub);
            if report.interrupted {
                eprintln!("hdal-smoke: interrupted by signal; clean teardown complete");
                return ExitCode::from(130);
            }
            let main_check = report.main.validator.verify_complete(report.main.frames);
            let sub_check = report.sub.validator.verify_complete(report.sub.frames);
            match (main_check, sub_check) {
                (Ok(()), Ok(())) => {
                    println!("hdal-smoke: PASS");
                    ExitCode::SUCCESS
                }
                (r1, r2) => {
                    if let Err(e) = r1 {
                        eprintln!("hdal-smoke: main stream validation failed: {e}");
                    }
                    if let Err(e) = r2 {
                        eprintln!("hdal-smoke: sub stream validation failed: {e}");
                    }
                    ExitCode::FAILURE
                }
            }
        }
        Err(err) => {
            eprintln!("hdal-smoke: error: {err}");
            ExitCode::FAILURE
        }
    }
}

fn run(args: CliArgs) -> Result<SmokeReport, String> {
    let board_paths = BoardPaths::default();

    if args.dry_run_mock {
        let mock = MockBackend::with_synthetic_dual_stream(args.frames);
        let cfg = PipelineConfig {
            sensor_driver_name: "nvt_sen_imx415",
            target_frames: args.frames,
            pull_timeout_ms: DEFAULT_PULL_TIMEOUT_MS,
            isp_cfg_dir: None,
            board_paths: &board_paths,
            dump_dir: args.dump_dir.as_deref(),
        };
        return run_smoke_pipeline(mock, &cfg, shutdown_requested);
    }

    let sensor = detect_sensor(&board_paths).map_err(|e| format!("sensor detect failed: {e}"))?;
    eprintln!(
        "Detected sensor: {} (short: {})",
        sensor.driver_name, sensor.short_name
    );

    let cfg = PipelineConfig {
        sensor_driver_name: &sensor.driver_name,
        target_frames: args.frames,
        pull_timeout_ms: DEFAULT_PULL_TIMEOUT_MS,
        isp_cfg_dir: (!args.no_isp).then_some(args.isp_cfg_dir.as_path()),
        board_paths: &board_paths,
        dump_dir: args.dump_dir.as_deref(),
    };

    if args.direct_ioctl {
        let backend = Arc::new(
            DirectIoctlBackend::open()
                .map_err(|e| format!("failed to open direct kernel ioctl backend: {e}"))?,
        );
        return run_smoke_pipeline(backend, &cfg, shutdown_requested);
    }

    let backend = Arc::new(
        LibHdalBackend::load(args.hdal_lib.as_deref())
            .map_err(|e| format!("failed to load libhdal.so: {e}"))?,
    );

    run_smoke_pipeline(backend, &cfg, shutdown_requested)
}
