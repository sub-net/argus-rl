use std::ffi::OsString;
use std::path::PathBuf;

/// Default number of frames to pull per encoder stream.
pub const DEFAULT_FRAMES: usize = 50;

/// Default directory containing shipped Novatek ISP `.cfg` profiles.
pub const DEFAULT_ISP_CFG_DIR: &str = "/usr";

/// Default pull timeout in milliseconds (must stay finite so SIGINT/SIGTERM is noticed).
pub const DEFAULT_PULL_TIMEOUT_MS: i32 = 500;

/// Parsed CLI options for `hdal-smoke`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CliArgs {
    /// Optional override path for `libhdal.so`.
    pub hdal_lib: Option<PathBuf>,
    /// Number of encoded frames to pull per stream (default 50).
    pub frames: usize,
    /// Directory containing day ISP `.cfg` profiles (default `/usr`).
    pub isp_cfg_dir: PathBuf,
    /// Optional directory to dump raw `.h265` and `.h264` Annex-B bitstreams.
    pub dump_dir: Option<PathBuf>,
    /// Skip `/dev/nvt_isp` profile reload.
    pub no_isp: bool,
    /// Run pipeline against `nvt-hdal`'s `MockBackend` (no hardware / `libhdal.so` required).
    pub dry_run_mock: bool,
    /// Use pure-Rust `DirectIoctlBackend` (`/dev/isf_flow0` + `/dev/nvtmpp`, no `libhdal.so`).
    pub direct_ioctl: bool,
}

impl Default for CliArgs {
    fn default() -> Self {
        Self {
            hdal_lib: None,
            frames: DEFAULT_FRAMES,
            isp_cfg_dir: PathBuf::from(DEFAULT_ISP_CFG_DIR),
            dump_dir: None,
            no_isp: false,
            dry_run_mock: false,
            direct_ioctl: false,
        }
    }
}

/// Outcome of CLI parsing.
#[derive(Debug, PartialEq, Eq)]
pub enum ParseOutcome {
    Run(CliArgs),
    Help,
    Version,
}

/// Usage help text.
pub const USAGE: &str = "\
Usage: hdal-smoke [OPTIONS]

Milestone 1 dual-stream HDAL smoke test (main 4K H.265 + sub 640x360 H.264).

Options:
  --hdal-lib <PATH>     Override libhdal.so path
  --frames <N>          Number of frames to pull per stream (default: 50)
  --isp-cfg-dir <DIR>   Directory containing ISP .cfg files (default: /usr)
  --dump-dir <DIR>      Dump raw main.h265 and sub.h264 streams to DIR
  --no-isp              Skip /dev/nvt_isp day profile reload
  --dry-run-mock        Run end-to-end smoke pipeline using MockBackend
  --direct-ioctl        Use pure-Rust DirectIoctlBackend (/dev/isf_flow0 + /dev/nvtmpp)
  -h, --help            Print this help message
  -V, --version         Print version information";

/// Parse CLI arguments from an iterator (excluding `argv[0]`).
pub fn parse_args<I, T>(iter: I) -> Result<ParseOutcome, String>
where
    I: IntoIterator<Item = T>,
    T: Into<OsString>,
{
    let mut args = CliArgs::default();
    let mut it = iter.into_iter().map(Into::into);

    while let Some(raw) = it.next() {
        let s = raw
            .to_str()
            .ok_or_else(|| format!("non-UTF-8 argument: {raw:?}"))?;

        if s == "-h" || s == "--help" {
            return Ok(ParseOutcome::Help);
        }
        if s == "-V" || s == "--version" {
            return Ok(ParseOutcome::Version);
        }
        if s == "--no-isp" {
            args.no_isp = true;
            continue;
        }
        if s == "--dry-run-mock" {
            args.dry_run_mock = true;
            continue;
        }
        if s == "--direct-ioctl" {
            args.direct_ioctl = true;
            continue;
        }

        if let Some((flag, val)) = split_eq_arg(s) {
            apply_value_flag(&mut args, flag, OsString::from(val))?;
            continue;
        }

        match s {
            "--hdal-lib" | "--frames" | "--isp-cfg-dir" | "--dump-dir" => {
                let val = it.next().ok_or_else(|| format!("missing value for {s}"))?;
                apply_value_flag(&mut args, s, val)?;
            }
            other => {
                return Err(format!("unknown argument: {other}"));
            }
        }
    }

    if args.direct_ioctl && args.dry_run_mock {
        return Err("--direct-ioctl cannot be combined with --dry-run-mock".to_owned());
    }
    if args.direct_ioctl && args.hdal_lib.is_some() {
        return Err("--direct-ioctl cannot be combined with --hdal-lib".to_owned());
    }

    Ok(ParseOutcome::Run(args))
}

fn split_eq_arg(arg: &str) -> Option<(&str, &str)> {
    let (flag, val) = arg.split_once('=')?;
    match flag {
        "--hdal-lib" | "--frames" | "--isp-cfg-dir" | "--dump-dir" => Some((flag, val)),
        _ => None,
    }
}

fn apply_value_flag(args: &mut CliArgs, flag: &str, val: OsString) -> Result<(), String> {
    match flag {
        "--hdal-lib" => {
            if val.is_empty() {
                return Err("--hdal-lib must not be empty".to_owned());
            }
            args.hdal_lib = Some(PathBuf::from(val));
        }
        "--frames" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--frames value must be UTF-8".to_owned())?;
            let n: usize = s
                .parse()
                .map_err(|_| format!("invalid --frames value: {s:?}"))?;
            if n == 0 {
                return Err("--frames must be >= 1".to_owned());
            }
            args.frames = n;
        }
        "--isp-cfg-dir" => {
            if val.is_empty() {
                return Err("--isp-cfg-dir must not be empty".to_owned());
            }
            args.isp_cfg_dir = PathBuf::from(val);
        }
        "--dump-dir" => {
            if val.is_empty() {
                return Err("--dump-dir must not be empty".to_owned());
            }
            args.dump_dir = Some(PathBuf::from(val));
        }
        _ => return Err(format!("unknown argument: {flag}")),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_when_empty() {
        let out = parse_args(Vec::<&str>::new()).unwrap();
        assert_eq!(out, ParseOutcome::Run(CliArgs::default()));
    }

    #[test]
    fn parses_all_flags_space_and_equals() {
        let out = parse_args([
            "--hdal-lib",
            "/mnt/app/libhdal.so",
            "--frames=120",
            "--isp-cfg-dir=/tmp/isp",
            "--dump-dir",
            "/tmp/dump",
            "--no-isp",
            "--dry-run-mock",
        ])
        .unwrap();

        assert_eq!(
            out,
            ParseOutcome::Run(CliArgs {
                hdal_lib: Some(PathBuf::from("/mnt/app/libhdal.so")),
                frames: 120,
                isp_cfg_dir: PathBuf::from("/tmp/isp"),
                dump_dir: Some(PathBuf::from("/tmp/dump")),
                no_isp: true,
                dry_run_mock: true,
                direct_ioctl: false,
            })
        );
    }

    #[test]
    fn parses_direct_ioctl_and_rejects_conflicts() {
        let out = parse_args(["--direct-ioctl", "--frames", "25", "--no-isp"]).unwrap();
        assert_eq!(
            out,
            ParseOutcome::Run(CliArgs {
                frames: 25,
                no_isp: true,
                direct_ioctl: true,
                ..CliArgs::default()
            })
        );

        let err_mock = parse_args(["--direct-ioctl", "--dry-run-mock"]).unwrap_err();
        assert!(err_mock.contains("--direct-ioctl") && err_mock.contains("--dry-run-mock"));

        let err_lib =
            parse_args(["--direct-ioctl", "--hdal-lib", "/usr/lib/libhdal.so"]).unwrap_err();
        assert!(err_lib.contains("--direct-ioctl") && err_lib.contains("--hdal-lib"));
    }

    #[test]
    fn rejects_zero_frames_and_unknown_flags() {
        assert!(parse_args(["--frames", "0"]).is_err());
        assert!(parse_args(["--frames", "abc"]).is_err());
        assert!(parse_args(["--frames"]).is_err());
        assert!(parse_args(["--bogus"]).is_err());
    }

    #[test]
    fn parses_help_and_version() {
        assert_eq!(parse_args(["--help"]).unwrap(), ParseOutcome::Help);
        assert_eq!(parse_args(["-h"]).unwrap(), ParseOutcome::Help);
        assert_eq!(parse_args(["--version"]).unwrap(), ParseOutcome::Version);
        assert_eq!(parse_args(["-V"]).unwrap(), ParseOutcome::Version);
    }
}
