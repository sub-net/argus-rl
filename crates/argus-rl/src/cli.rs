//! Zero-dependency CLI and environment configuration parser for `argus-rl`.

use std::ffi::OsString;
use std::net::SocketAddr;
use std::path::PathBuf;

/// Default RTSP listen address (IPv6 dual-stack with automatic IPv4 fallback).
pub const DEFAULT_RTSP_BIND: &str = "[::]:554";

/// Default HTTP listen address (IPv6 dual-stack with automatic IPv4 fallback).
pub const DEFAULT_HTTP_BIND: &str = "[::]:8080";

/// Default Basic auth username (auth is only enabled when a password is supplied).
pub const DEFAULT_AUTH_USER: &str = "admin";

/// Environment variable providing the optional Basic auth username (default `admin`).
pub const ENV_AUTH_USER: &str = "ARGUS_RL_USER";

/// Environment variable providing the optional Basic auth password.
pub const ENV_AUTH_PASS: &str = "ARGUS_RL_PASS";

/// Environment variable toggling direct-ioctl backend (`0`/`false`/`no` -> `libhdal.so` rollback).
pub const ENV_DIRECT_IOCTL: &str = "CAM_DIRECT_IOCTL";

/// Environment variable providing an optional SNTP server (`host` or `host:port`, disabled when unset).
pub const ENV_NTP_SERVER: &str = "CAM_NTP_SERVER";

/// Environment variable providing an optional local `.nvtm` NPU model path.
pub const ENV_NPU_MODEL: &str = "CAM_NPU_MODEL";

/// Environment variable providing an optional HTTP URL to download a `.nvtm` NPU model on startup.
pub const ENV_NPU_MODEL_URL: &str = "CAM_NPU_MODEL_URL";

/// Environment variable overriding NPU inference rate (`0.1..=10.0`, default `2.0`).
pub const ENV_NPU_FPS: &str = "CAM_NPU_FPS";

/// Environment variable toggling ONVIF Profile S (`0`/`false`/`no` disables ONVIF).
pub const ENV_ONVIF: &str = "CAM_ONVIF";

/// Default NPU inference rate stored in tenths of FPS (`20` = `2.0 fps`).
pub const DEFAULT_NPU_FPS_TENTHS: u16 = 20;

/// Default directory containing Novatek ISP `.cfg` profiles.
pub const DEFAULT_ISP_CFG_DIR: &str = "/usr";

/// Default IR LED brightness percentage (0..=100).
pub const DEFAULT_IR_LED_PERCENT: u8 = 100;

/// Default HDAL encoder pull timeout in milliseconds (finite so shutdown wakes promptly).
pub const DEFAULT_PULL_TIMEOUT_MS: i32 = 250;

/// Desired day/night IR operating mode from CLI or HTTP API.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrModeArg {
    Auto,
    Day,
    Night,
}

impl IrModeArg {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Day => "day",
            Self::Night => "night",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        if s.eq_ignore_ascii_case("auto") {
            Some(Self::Auto)
        } else if s.eq_ignore_ascii_case("day") {
            Some(Self::Day)
        } else if s.eq_ignore_ascii_case("night") {
            Some(Self::Night)
        } else {
            None
        }
    }
}

/// Parsed runtime options for `argus-rl`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CliArgs {
    /// RTSP TCP bind address (default `[::]:554`, falls back to `0.0.0.0:554`).
    pub rtsp_bind: SocketAddr,
    /// HTTP/1.1 bind address (default `[::]:8080`, falls back to `0.0.0.0:8080`).
    pub http_bind: SocketAddr,
    /// Basic auth username (default `admin`).
    pub auth_user: String,
    /// Optional Basic auth password (`--auth-pass` or `ARGUS_RL_PASS`). Disabled when `None`.
    pub auth_pass: Option<String>,
    /// Optional override path for `libhdal.so` (implies `--libhdal`).
    pub hdal_lib: Option<PathBuf>,
    /// Use pure-Rust direct `/dev/isf_flow0` + `/dev/nvtmpp` ioctls (default: `true`; disable via `--libhdal` or `CAM_DIRECT_IOCTL=0`).
    pub direct_ioctl: bool,
    /// Optional SNTP server (`--ntp-server` or `CAM_NTP_SERVER`; disabled when `None`).
    pub ntp_server: Option<String>,
    /// Optional local `.nvtm` v1 NPU model path (`--npu-model` or `CAM_NPU_MODEL`).
    pub npu_model: Option<PathBuf>,
    /// Optional HTTP `.nvtm` v1 NPU model URL (`--npu-model-url` or `CAM_NPU_MODEL_URL`).
    pub npu_model_url: Option<String>,
    /// NPU inference rate cap in tenths of FPS (`1..=100` = `0.1..=10.0 fps`, default `20` = `2.0 fps`).
    pub npu_fps_tenths: u16,
    /// Enable ONVIF Profile S SOAP endpoints on HTTP `:8080` (default: `true`; disable via `--no-onvif` / `CAM_ONVIF=0`).
    pub onvif_enabled: bool,
    /// Directory containing ISP `.cfg` profiles (default `/usr`).
    pub isp_cfg_dir: PathBuf,
    /// Initial IR day/night mode (default `auto`).
    pub ir_mode: IrModeArg,
    /// Initial IR illuminator LED brightness percent `0..=100` (default `100`).
    pub ir_led_percent: u8,
    /// Disable 16 kHz mono AAC audio capture/streaming on `/main` (default: enabled).
    pub no_audio: bool,
    /// Enable `/dev/watchdog` petting and magic-close `'V'` on graceful shutdown (default: off).
    pub watchdog: bool,
    /// Stay alive in HTTP degraded recovery mode if HDAL/sensor/board init fails at startup.
    pub recovery_on_hdal_error: bool,
    /// Target MTD device (or host test file) for streaming `POST /api/v1/ota/pak` staging.
    pub ota_mtd9_device: Option<PathBuf>,
    /// Explicitly allow mutating/admin HTTP endpoints when Basic auth is disabled.
    pub allow_unauthenticated_admin: bool,
    /// Enable mock PTZ, optical zoom/AF, and spotlight endpoints for host/dev testing.
    pub mock_ptz: bool,
    /// Run full daemon with `nvt-hdal`'s `MockBackend` and a temporary board sysfs directory.
    pub dry_run_mock: bool,
}

impl CliArgs {
    /// Configured NPU inference rate limit in frames per second (`0.1..=10.0`).
    pub fn npu_fps(&self) -> f32 {
        f32::from(self.npu_fps_tenths) / 10.0
    }
}

impl Default for CliArgs {
    fn default() -> Self {
        Self {
            rtsp_bind: DEFAULT_RTSP_BIND
                .parse()
                .expect("DEFAULT_RTSP_BIND is a valid SocketAddr"),
            http_bind: DEFAULT_HTTP_BIND
                .parse()
                .expect("DEFAULT_HTTP_BIND is a valid SocketAddr"),
            auth_user: DEFAULT_AUTH_USER.to_owned(),
            auth_pass: None,
            hdal_lib: None,
            direct_ioctl: true,
            ntp_server: None,
            npu_model: None,
            npu_model_url: None,
            npu_fps_tenths: DEFAULT_NPU_FPS_TENTHS,
            onvif_enabled: true,
            isp_cfg_dir: PathBuf::from(DEFAULT_ISP_CFG_DIR),
            ir_mode: IrModeArg::Auto,
            ir_led_percent: DEFAULT_IR_LED_PERCENT,
            no_audio: false,
            watchdog: false,
            recovery_on_hdal_error: false,
            ota_mtd9_device: None,
            allow_unauthenticated_admin: false,
            mock_ptz: false,
            dry_run_mock: false,
        }
    }
}

/// Outcome of CLI argument parsing.
#[derive(Debug, PartialEq, Eq)]
#[allow(clippy::large_enum_variant)]
pub enum ParseOutcome {
    Run(CliArgs),
    Help,
    Version,
}

/// Usage help text.
pub const USAGE: &str = "\
Usage: argus-rl [OPTIONS]

Lightweight Novatek HDAL camera daemon (RTSP H.265/H.264 + HTTP snapshot/metrics/IR).

Options:
  --rtsp-bind <ADDR>       RTSP bind address (default: [::]:554, IPv4 fallback)
  --http-bind <ADDR>       HTTP bind address (default: [::]:8080, IPv4 fallback)
  --auth-user <USER>       Basic auth username (or env ARGUS_RL_USER; default: admin)
  --auth-pass <PASS>       Basic auth password (or env ARGUS_RL_PASS; disabled if unset)
  --hdal-lib <PATH>        Override libhdal.so path (implies --libhdal)
  --direct-ioctl           Use pure-Rust /dev/isf_flow0 + /dev/nvtmpp ioctls (default)
  --libhdal                Roll back to vendor libhdal.so backend (or env CAM_DIRECT_IOCTL=0)
  --ntp-server <HOST[:P]>  Optional SNTP server for periodic clock sync (or env CAM_NTP_SERVER)
  --npu-model <PATH>       Optional local .nvtm v1 NPU model loaded on startup (or env CAM_NPU_MODEL)
  --npu-model-url <URL>    Optional http:// URL to download .nvtm model on startup (or env CAM_NPU_MODEL_URL)
  --npu-fps <0.1..10.0>    NPU inference rate cap in FPS (or env CAM_NPU_FPS; default: 2.0)
  --no-onvif               Disable ONVIF Profile S SOAP endpoints on HTTP (or env CAM_ONVIF=0)
  --isp-cfg-dir <DIR>      Directory containing ISP .cfg files (default: /usr)
  --ir-mode <MODE>         IR mode: auto|day|night (default: auto)
  --ir-led-percent <0..100> IR LED brightness percent (default: 100)
  --no-audio               Disable 16 kHz mono AAC audio track on /main
  --watchdog               Enable /dev/watchdog petting (magic-close on clean shutdown)
  --recovery-on-hdal-error Keep HTTP running in degraded recovery mode if HDAL init fails
  --ota-mtd9-device <PATH> Enable POST /api/v1/ota/pak staging to MTD device (e.g. /dev/mtd9)
  --allow-unauthenticated-admin Allow admin/mutating HTTP endpoints when auth is unset
  --mock-ptz               Enable mock PTZ, zoom/AF, and spotlight controllers
  --dry-run-mock           Run full daemon with MockBackend + temporary board sysfs
  -h, --help               Print this help message
  -V, --version            Print version information";

/// Parse CLI arguments from an iterator (excluding `argv[0]`), reading `ARGUS_RL_USER`,
/// `ARGUS_RL_PASS`, `CAM_DIRECT_IOCTL`, and `CAM_NTP_SERVER` from env.
pub fn parse_args<I, T>(iter: I) -> Result<ParseOutcome, String>
where
    I: IntoIterator<Item = T>,
    T: Into<OsString>,
{
    let env_user = std::env::var(ENV_AUTH_USER).ok();
    let env_pass = std::env::var(ENV_AUTH_PASS).ok();
    let env_direct = std::env::var(ENV_DIRECT_IOCTL).ok();
    let env_ntp = std::env::var(ENV_NTP_SERVER).ok();
    let env_npu_model = std::env::var(ENV_NPU_MODEL).ok();
    let env_npu_url = std::env::var(ENV_NPU_MODEL_URL).ok();
    let env_npu_fps = std::env::var(ENV_NPU_FPS).ok();
    let env_onvif = std::env::var(ENV_ONVIF).ok();
    parse_args_with_env_v6(
        iter,
        env_user,
        env_pass,
        env_direct,
        env_ntp,
        env_npu_model,
        env_npu_url,
        env_npu_fps,
        env_onvif,
    )
}

/// Parse CLI arguments with explicit optional `ARGUS_RL_USER` and `ARGUS_RL_PASS` values (test-friendly).
#[cfg(test)]
pub fn parse_args_with_env<I, T>(
    iter: I,
    env_user: Option<String>,
    env_pass: Option<String>,
) -> Result<ParseOutcome, String>
where
    I: IntoIterator<Item = T>,
    T: Into<OsString>,
{
    parse_args_with_env_all(iter, env_user, env_pass, None, None)
}

/// Parse CLI arguments with explicit optional environment variables.
#[cfg(test)]
pub fn parse_args_with_env_all<I, T>(
    iter: I,
    env_user: Option<String>,
    env_pass: Option<String>,
    env_direct_ioctl: Option<String>,
    env_ntp_server: Option<String>,
) -> Result<ParseOutcome, String>
where
    I: IntoIterator<Item = T>,
    T: Into<OsString>,
{
    parse_args_with_env_v6(
        iter,
        env_user,
        env_pass,
        env_direct_ioctl,
        env_ntp_server,
        None,
        None,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn parse_args_with_env_v6<I, T>(
    iter: I,
    env_user: Option<String>,
    env_pass: Option<String>,
    env_direct_ioctl: Option<String>,
    env_ntp_server: Option<String>,
    env_npu_model: Option<String>,
    env_npu_model_url: Option<String>,
    env_npu_fps: Option<String>,
    env_onvif: Option<String>,
) -> Result<ParseOutcome, String>
where
    I: IntoIterator<Item = T>,
    T: Into<OsString>,
{
    let mut args = CliArgs::default();
    if let Some(u) = env_user
        && !u.is_empty()
    {
        if u.contains(':') {
            return Err("ARGUS_RL_USER must not contain ':'".to_owned());
        }
        args.auth_user = u;
    }
    if let Some(p) = env_pass
        && !p.is_empty()
    {
        args.auth_pass = Some(p);
    }
    if let Some(d) = env_direct_ioctl {
        let trimmed = d.trim();
        if !trimmed.is_empty() {
            args.direct_ioctl = parse_env_bool(ENV_DIRECT_IOCTL, trimmed)?;
        }
    }
    if let Some(ntp) = env_ntp_server {
        let trimmed = ntp.trim();
        if !trimmed.is_empty() {
            args.ntp_server = Some(trimmed.to_owned());
        }
    }
    if let Some(m) = env_npu_model {
        let trimmed = m.trim();
        if !trimmed.is_empty() {
            args.npu_model = Some(PathBuf::from(trimmed));
        }
    }
    if let Some(u) = env_npu_model_url {
        let trimmed = u.trim();
        if !trimmed.is_empty() {
            args.npu_model_url = Some(trimmed.to_owned());
        }
    }
    if let Some(fps) = env_npu_fps {
        let trimmed = fps.trim();
        if !trimmed.is_empty() {
            args.npu_fps_tenths = parse_npu_fps_tenths(trimmed)?;
        }
    }
    if let Some(onv) = env_onvif {
        let trimmed = onv.trim();
        if !trimmed.is_empty() {
            args.onvif_enabled = parse_env_bool(ENV_ONVIF, trimmed)?;
        }
    }

    let mut explicit_direct_ioctl = false;
    let mut explicit_libhdal = false;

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
        if s == "--no-audio" {
            args.no_audio = true;
            continue;
        }
        if s == "--no-onvif" {
            args.onvif_enabled = false;
            continue;
        }
        if s == "--direct-ioctl" {
            args.direct_ioctl = true;
            explicit_direct_ioctl = true;
            continue;
        }
        if s == "--libhdal" {
            args.direct_ioctl = false;
            explicit_libhdal = true;
            continue;
        }
        if s == "--watchdog" {
            args.watchdog = true;
            continue;
        }
        if s == "--recovery-on-hdal-error" {
            args.recovery_on_hdal_error = true;
            continue;
        }
        if s == "--allow-unauthenticated-admin" {
            args.allow_unauthenticated_admin = true;
            continue;
        }
        if s == "--mock-ptz" {
            args.mock_ptz = true;
            continue;
        }
        if s == "--dry-run-mock" {
            args.dry_run_mock = true;
            continue;
        }

        if let Some((flag, val)) = split_eq_arg(s) {
            apply_value_flag(&mut args, flag, OsString::from(val))?;
            continue;
        }

        match s {
            "--rtsp-bind" | "--http-bind" | "--auth-user" | "--auth-pass" | "--hdal-lib"
            | "--ntp-server" | "--npu-model" | "--npu-model-url" | "--npu-fps"
            | "--isp-cfg-dir" | "--ir-mode" | "--ir-led-percent" | "--ota-mtd9-device" => {
                let val = it.next().ok_or_else(|| format!("missing value for {s}"))?;
                apply_value_flag(&mut args, s, val)?;
            }
            other => {
                return Err(format!("unknown argument: {other}"));
            }
        }
    }

    if args.dry_run_mock && args.ota_mtd9_device.is_some() {
        return Err("--ota-mtd9-device cannot be combined with --dry-run-mock".to_owned());
    }
    if args.npu_model.is_some() && args.npu_model_url.is_some() {
        return Err("--npu-model cannot be combined with --npu-model-url".to_owned());
    }
    if explicit_direct_ioctl && explicit_libhdal {
        return Err("--direct-ioctl cannot be combined with --libhdal".to_owned());
    }
    if explicit_direct_ioctl && args.dry_run_mock {
        return Err("--direct-ioctl cannot be combined with --dry-run-mock".to_owned());
    }
    if explicit_direct_ioctl && args.hdal_lib.is_some() {
        return Err("--direct-ioctl cannot be combined with --hdal-lib".to_owned());
    }
    if args.hdal_lib.is_some() {
        args.direct_ioctl = false;
    }

    Ok(ParseOutcome::Run(args))
}

fn split_eq_arg(arg: &str) -> Option<(&str, &str)> {
    let (flag, val) = arg.split_once('=')?;
    match flag {
        "--rtsp-bind" | "--http-bind" | "--auth-user" | "--auth-pass" | "--hdal-lib"
        | "--ntp-server" | "--npu-model" | "--npu-model-url" | "--npu-fps" | "--isp-cfg-dir"
        | "--ir-mode" | "--ir-led-percent" | "--ota-mtd9-device" => Some((flag, val)),
        _ => None,
    }
}

fn parse_env_bool(name: &str, trimmed: &str) -> Result<bool, String> {
    match trimmed.to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" => Ok(true),
        "0" | "false" | "no" => Ok(false),
        _ => Err(format!("invalid {name} value {trimmed:?} (expected 0|1)")),
    }
}

fn parse_npu_fps_tenths(raw: &str) -> Result<u16, String> {
    let v: f32 = raw
        .parse()
        .map_err(|_| format!("invalid --npu-fps value {raw:?} (expected 0.1..=10.0)"))?;
    if !v.is_finite() || !(0.1..=10.0).contains(&v) {
        return Err(format!(
            "--npu-fps value {raw:?} out of range (expected 0.1..=10.0)"
        ));
    }
    Ok((v * 10.0).round().clamp(1.0, 100.0) as u16)
}

fn apply_value_flag(args: &mut CliArgs, flag: &str, val: OsString) -> Result<(), String> {
    match flag {
        "--rtsp-bind" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--rtsp-bind value must be UTF-8".to_owned())?;
            args.rtsp_bind = s
                .parse()
                .map_err(|_| format!("invalid --rtsp-bind address: {s:?}"))?;
        }
        "--http-bind" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--http-bind value must be UTF-8".to_owned())?;
            args.http_bind = s
                .parse()
                .map_err(|_| format!("invalid --http-bind address: {s:?}"))?;
        }
        "--auth-user" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--auth-user value must be UTF-8".to_owned())?;
            if s.is_empty() || s.contains(':') {
                return Err("--auth-user must be non-empty and must not contain ':'".to_owned());
            }
            args.auth_user = s.to_owned();
        }
        "--auth-pass" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--auth-pass value must be UTF-8".to_owned())?;
            if s.is_empty() {
                return Err("--auth-pass must not be empty".to_owned());
            }
            args.auth_pass = Some(s.to_owned());
        }
        "--hdal-lib" => {
            if val.is_empty() {
                return Err("--hdal-lib must not be empty".to_owned());
            }
            args.hdal_lib = Some(PathBuf::from(val));
        }
        "--ntp-server" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--ntp-server value must be UTF-8".to_owned())?;
            let trimmed = s.trim();
            if trimmed.is_empty() {
                args.ntp_server = None;
            } else {
                args.ntp_server = Some(trimmed.to_owned());
            }
        }
        "--npu-model" => {
            if val.is_empty() {
                return Err("--npu-model must not be empty".to_owned());
            }
            args.npu_model = Some(PathBuf::from(val));
        }
        "--npu-model-url" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--npu-model-url value must be UTF-8".to_owned())?;
            let trimmed = s.trim();
            if trimmed.is_empty() {
                return Err("--npu-model-url must not be empty".to_owned());
            }
            args.npu_model_url = Some(trimmed.to_owned());
        }
        "--npu-fps" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--npu-fps value must be UTF-8".to_owned())?;
            args.npu_fps_tenths = parse_npu_fps_tenths(s.trim())?;
        }
        "--isp-cfg-dir" => {
            if val.is_empty() {
                return Err("--isp-cfg-dir must not be empty".to_owned());
            }
            args.isp_cfg_dir = PathBuf::from(val);
        }
        "--ir-mode" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--ir-mode value must be UTF-8".to_owned())?;
            args.ir_mode = IrModeArg::parse(s)
                .ok_or_else(|| format!("invalid --ir-mode {s:?} (expected auto|day|night)"))?;
        }
        "--ir-led-percent" => {
            let s = val
                .to_str()
                .ok_or_else(|| "--ir-led-percent value must be UTF-8".to_owned())?;
            let pct: u8 = s
                .parse()
                .map_err(|_| format!("invalid --ir-led-percent: {s:?}"))?;
            if pct > 100 {
                return Err("--ir-led-percent must be in 0..=100".to_owned());
            }
            args.ir_led_percent = pct;
        }
        "--ota-mtd9-device" => {
            if val.is_empty() {
                return Err("--ota-mtd9-device must not be empty".to_owned());
            }
            args.ota_mtd9_device = Some(PathBuf::from(val));
        }
        _ => return Err(format!("unknown argument: {flag}")),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_and_env_password() {
        let out = parse_args_with_env(Vec::<&str>::new(), None, None).unwrap();
        assert_eq!(out, ParseOutcome::Run(CliArgs::default()));

        let out_env = parse_args_with_env(
            Vec::<&str>::new(),
            Some("camuser".to_owned()),
            Some("s3cr3t".to_owned()),
        )
        .unwrap();
        match out_env {
            ParseOutcome::Run(a) => {
                assert_eq!(a.auth_user, "camuser");
                assert_eq!(a.auth_pass.as_deref(), Some("s3cr3t"));
            }
            other => panic!("unexpected: {other:?}"),
        }

        // Empty env vars keep default user and auth disabled.
        let out_empty =
            parse_args_with_env(Vec::<&str>::new(), Some(String::new()), Some(String::new()))
                .unwrap();
        assert_eq!(out_empty, ParseOutcome::Run(CliArgs::default()));
    }

    #[test]
    fn parses_all_flags_and_cli_overrides_env() {
        let out = parse_args_with_env(
            [
                "--rtsp-bind",
                "127.0.0.1:8554",
                "--http-bind=127.0.0.1:18080",
                "--auth-user",
                "argus",
                "--auth-pass=cli-pass",
                "--hdal-lib",
                "/usr/lib/libhdal.so",
                "--ntp-server=192.0.2.1",
                "--npu-model=/mnt/tmp/yolov8n.nvtm",
                "--npu-fps=2.5",
                "--no-onvif",
                "--isp-cfg-dir=/mnt/isp",
                "--ir-mode=night",
                "--ir-led-percent",
                "75",
                "--no-audio",
                "--watchdog",
                "--recovery-on-hdal-error",
                "--ota-mtd9-device=/dev/mtd9",
                "--allow-unauthenticated-admin",
                "--mock-ptz",
            ],
            Some("env-user".to_owned()),
            Some("env-pass".to_owned()),
        )
        .unwrap();

        assert_eq!(
            out,
            ParseOutcome::Run(CliArgs {
                rtsp_bind: "127.0.0.1:8554".parse().unwrap(),
                http_bind: "127.0.0.1:18080".parse().unwrap(),
                auth_user: "argus".to_owned(),
                auth_pass: Some("cli-pass".to_owned()),
                hdal_lib: Some(PathBuf::from("/usr/lib/libhdal.so")),
                direct_ioctl: false,
                ntp_server: Some("192.0.2.1".to_owned()),
                npu_model: Some(PathBuf::from("/mnt/tmp/yolov8n.nvtm")),
                npu_model_url: None,
                npu_fps_tenths: 25,
                onvif_enabled: false,
                isp_cfg_dir: PathBuf::from("/mnt/isp"),
                ir_mode: IrModeArg::Night,
                ir_led_percent: 75,
                no_audio: true,
                watchdog: true,
                recovery_on_hdal_error: true,
                ota_mtd9_device: Some(PathBuf::from("/dev/mtd9")),
                allow_unauthenticated_admin: true,
                mock_ptz: true,
                dry_run_mock: false,
            })
        );

        let mock_out = parse_args_with_env(["--dry-run-mock"], None, None).unwrap();
        assert_eq!(
            mock_out,
            ParseOutcome::Run(CliArgs {
                dry_run_mock: true,
                ..CliArgs::default()
            })
        );

        let direct_out = parse_args_with_env(["--direct-ioctl", "--no-audio"], None, None).unwrap();
        assert_eq!(
            direct_out,
            ParseOutcome::Run(CliArgs {
                direct_ioctl: true,
                no_audio: true,
                ..CliArgs::default()
            })
        );

        // Default is direct_ioctl=true; `--libhdal` and `CAM_DIRECT_IOCTL=0` roll back cleanly.
        assert!(CliArgs::default().direct_ioctl);
        let libhdal_cli = parse_args_with_env(["--libhdal"], None, None).unwrap();
        assert_eq!(
            libhdal_cli,
            ParseOutcome::Run(CliArgs {
                direct_ioctl: false,
                ..CliArgs::default()
            })
        );
        let libhdal_env = parse_args_with_env_all(
            Vec::<&str>::new(),
            None,
            None,
            Some("0".to_owned()),
            Some("pool.ntp.org".to_owned()),
        )
        .unwrap();
        assert_eq!(
            libhdal_env,
            ParseOutcome::Run(CliArgs {
                direct_ioctl: false,
                ntp_server: Some("pool.ntp.org".to_owned()),
                ..CliArgs::default()
            })
        );
    }

    #[test]
    fn rejects_invalid_values() {
        assert!(parse_args_with_env(["--rtsp-bind", "not-an-addr"], None, None).is_err());
        assert!(parse_args_with_env(["--http-bind", "999.0.0.1:80"], None, None).is_err());
        assert!(parse_args_with_env(["--auth-user", "bad:user"], None, None).is_err());
        assert!(parse_args_with_env(Vec::<&str>::new(), Some("bad:env".to_owned()), None).is_err());
        assert!(parse_args_with_env(["--auth-pass", ""], None, None).is_err());
        assert!(parse_args_with_env(["--ir-mode", "twilight"], None, None).is_err());
        assert!(parse_args_with_env(["--ir-led-percent", "101"], None, None).is_err());
        assert!(parse_args_with_env(["--ir-led-percent", "-1"], None, None).is_err());
        assert!(parse_args_with_env(["--unknown"], None, None).is_err());
        assert!(
            parse_args_with_env(
                ["--dry-run-mock", "--ota-mtd9-device=/dev/mtd9"],
                None,
                None
            )
            .is_err()
        );
        assert!(parse_args_with_env(["--direct-ioctl", "--dry-run-mock"], None, None).is_err());
        assert!(parse_args_with_env(["--direct-ioctl", "--libhdal"], None, None).is_err());
        assert!(
            parse_args_with_env(
                ["--direct-ioctl", "--hdal-lib", "/usr/lib/libhdal.so"],
                None,
                None
            )
            .is_err()
        );
        assert!(parse_args_with_env(["--npu-fps", "10.5"], None, None).is_err());
        assert!(parse_args_with_env(["--npu-fps", "0"], None, None).is_err());
        assert!(
            parse_args_with_env(
                [
                    "--npu-model",
                    "/tmp/a.nvtm",
                    "--npu-model-url",
                    "http://127.0.0.1/a.nvtm"
                ],
                None,
                None
            )
            .is_err()
        );
    }

    #[test]
    fn parses_help_and_version() {
        assert_eq!(
            parse_args_with_env(["--help"], None, None).unwrap(),
            ParseOutcome::Help
        );
        assert_eq!(
            parse_args_with_env(["-V"], None, None).unwrap(),
            ParseOutcome::Version
        );
    }
}
