//! Atomic `/mnt/para/argus-rl.conf` persistence and `/mnt/para/auth.env` writer.
//!
//! Uses strict zero-dependency `KEY=VALUE` formatting with `.tmp` + `fsync` + `rename`
//! + parent-directory `fsync` so power loss mid-write never leaves truncated config files.

use std::fmt::Write as _;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::PermissionsExt;
use std::path::Path;

use crate::cli::IrModeArg;

/// Default persistent runtime settings file on `/mnt/para`.
pub const DEFAULT_CONF_PATH: &str = "/mnt/para/argus-rl.conf";

/// Default persistent Basic auth file on `/mnt/para` (sourced by `vg_boot.sh`).
pub const DEFAULT_AUTH_ENV_PATH: &str = "/mnt/para/auth.env";

/// Maximum hardware privacy mask regions supported on `VIDEOPROC_0` (`rgn=0..7`).
pub const MAX_PRIVACY_MASKS: usize = 8;

/// Persisted quadrilateral privacy mask entry (`rgn = 0..7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistedMask {
    pub enabled: bool,
    pub color_argb: u32,
    pub points: [(u32, u32); 4],
}

/// Runtime settings persisted atomically to `/mnt/para/argus-rl.conf`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PersistedConfig {
    // IR day/night
    pub ir_mode: Option<IrModeArg>,
    pub ir_led_percent: Option<u8>,

    // ISP 3DNR hardware motion config
    pub motion_block_threshold: Option<u32>,
    pub motion_min_active_blocks: Option<u32>,
    pub motion_cooldown_ms: Option<u64>,

    // ISP image controls
    pub image_brightness: Option<u32>,
    pub image_contrast: Option<u32>,
    pub image_saturation: Option<u32>,
    pub image_sharpness: Option<u32>,
    pub image_nr_level: Option<u32>,
    pub image_3dnr_level: Option<u32>,
    pub image_mirror: Option<bool>,
    pub image_flip: Option<bool>,
    pub image_flicker_hz: Option<u32>,
    pub image_ev: Option<u32>,
    pub image_wdr_enable: Option<bool>,
    pub image_wdr_level: Option<u32>,

    // Video encoder RC / FPS (Wave 2 wiring)
    pub main_bitrate_bps: Option<u32>,
    pub main_gop: Option<u32>,
    pub main_fps: Option<u32>,
    pub main_rc_mode: Option<String>,
    pub sub_bitrate_bps: Option<u32>,
    pub sub_gop: Option<u32>,
    pub sub_fps: Option<u32>,
    pub sub_rc_mode: Option<String>,

    // Hardware privacy masks 0..7 (Wave 2 wiring)
    pub masks: [Option<PersistedMask>; MAX_PRIVACY_MASKS],
}

impl PersistedConfig {
    /// Load and parse `path`; returns `Default` if the file does not exist yet.
    pub fn load_or_default(path: &Path) -> io::Result<Self> {
        let text = match fs::read_to_string(path) {
            Ok(s) => s,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(Self::default()),
            Err(e) => return Err(e),
        };
        Self::parse(&text).map_err(|msg| io::Error::new(io::ErrorKind::InvalidData, msg))
    }

    /// Parse strict `KEY=VALUE` lines into a `PersistedConfig`.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut cfg = Self::default();
        for (idx, raw_line) in text.lines().enumerate() {
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                return Err(format!("line {}: missing '=' in {line:?}", idx + 1));
            };
            let key = k.trim();
            let val = v.trim();
            match key {
                "ir_mode" => {
                    cfg.ir_mode = Some(
                        IrModeArg::parse(val)
                            .ok_or_else(|| format!("line {}: invalid ir_mode {val:?}", idx + 1))?,
                    );
                }
                "ir_led_percent" => {
                    let pct: u8 = parse_u8(val, idx, key)?;
                    if pct > 100 {
                        return Err(format!("line {}: ir_led_percent out of 0..=100", idx + 1));
                    }
                    cfg.ir_led_percent = Some(pct);
                }
                "motion_block_threshold" => {
                    let v = parse_u32(val, idx, key)?;
                    if !(1..=100).contains(&v) {
                        return Err(format!(
                            "line {}: motion_block_threshold out of 1..=100",
                            idx + 1
                        ));
                    }
                    cfg.motion_block_threshold = Some(v);
                }
                "motion_min_active_blocks" => {
                    let v = parse_u32(val, idx, key)?;
                    if !(1..=64).contains(&v) {
                        return Err(format!(
                            "line {}: motion_min_active_blocks out of 1..=64",
                            idx + 1
                        ));
                    }
                    cfg.motion_min_active_blocks = Some(v);
                }
                "motion_cooldown_ms" => {
                    let v: u64 = val
                        .parse()
                        .map_err(|_| format!("line {}: invalid {key}", idx + 1))?;
                    if v > 600_000 {
                        return Err(format!(
                            "line {}: motion_cooldown_ms out of 0..=600000",
                            idx + 1
                        ));
                    }
                    cfg.motion_cooldown_ms = Some(v);
                }
                "image_brightness" => {
                    cfg.image_brightness = Some(parse_u32_range(val, idx, key, 0, 200)?)
                }
                "image_contrast" => {
                    cfg.image_contrast = Some(parse_u32_range(val, idx, key, 0, 200)?)
                }
                "image_saturation" => {
                    cfg.image_saturation = Some(parse_u32_range(val, idx, key, 0, 200)?)
                }
                "image_sharpness" => {
                    cfg.image_sharpness = Some(parse_u32_range(val, idx, key, 0, 200)?)
                }
                "image_nr_level" => {
                    cfg.image_nr_level = Some(parse_u32_range(val, idx, key, 0, 200)?)
                }
                "image_3dnr_level" => {
                    cfg.image_3dnr_level = Some(parse_u32_range(val, idx, key, 0, 200)?)
                }
                "image_mirror" => cfg.image_mirror = Some(parse_bool(val, idx, key)?),
                "image_flip" => cfg.image_flip = Some(parse_bool(val, idx, key)?),
                "image_flicker_hz" => {
                    let v = parse_u32(val, idx, key)?;
                    if !matches!(v, 0 | 50 | 60) {
                        return Err(format!(
                            "line {}: image_flicker_hz must be 0, 50, or 60",
                            idx + 1
                        ));
                    }
                    cfg.image_flicker_hz = Some(v);
                }
                "image_ev" => cfg.image_ev = Some(parse_u32_range(val, idx, key, 0, 32)?),
                "image_wdr_enable" => cfg.image_wdr_enable = Some(parse_bool(val, idx, key)?),
                "image_wdr_level" => {
                    cfg.image_wdr_level = Some(parse_u32_range(val, idx, key, 0, 128)?)
                }
                "main_bitrate_bps" => cfg.main_bitrate_bps = Some(parse_u32(val, idx, key)?),
                "main_gop" => cfg.main_gop = Some(parse_u32(val, idx, key)?),
                "main_fps" => cfg.main_fps = Some(parse_u32(val, idx, key)?),
                "main_rc_mode" => cfg.main_rc_mode = Some(parse_rc_mode(val, idx, key)?),
                "sub_bitrate_bps" => cfg.sub_bitrate_bps = Some(parse_u32(val, idx, key)?),
                "sub_gop" => cfg.sub_gop = Some(parse_u32(val, idx, key)?),
                "sub_fps" => cfg.sub_fps = Some(parse_u32(val, idx, key)?),
                "sub_rc_mode" => cfg.sub_rc_mode = Some(parse_rc_mode(val, idx, key)?),
                other if other.starts_with("mask_") => {
                    let slot: usize = other[5..]
                        .parse()
                        .map_err(|_| format!("line {}: invalid mask key {other:?}", idx + 1))?;
                    if slot >= MAX_PRIVACY_MASKS {
                        return Err(format!("line {}: mask slot {slot} out of 0..7", idx + 1));
                    }
                    cfg.masks[slot] = Some(parse_mask_entry(val, idx)?);
                }
                other => {
                    return Err(format!("line {}: unknown config key {other:?}", idx + 1));
                }
            }
        }
        Ok(cfg)
    }

    /// Serialize into canonical `KEY=VALUE` format.
    pub fn serialize(&self) -> String {
        let mut out = String::with_capacity(512);
        out.push_str("# argus-rl persistent runtime configuration\n");
        if let Some(m) = self.ir_mode {
            let _ = writeln!(out, "ir_mode={}", m.as_str());
        }
        if let Some(v) = self.ir_led_percent {
            let _ = writeln!(out, "ir_led_percent={v}");
        }
        if let Some(v) = self.motion_block_threshold {
            let _ = writeln!(out, "motion_block_threshold={v}");
        }
        if let Some(v) = self.motion_min_active_blocks {
            let _ = writeln!(out, "motion_min_active_blocks={v}");
        }
        if let Some(v) = self.motion_cooldown_ms {
            let _ = writeln!(out, "motion_cooldown_ms={v}");
        }
        if let Some(v) = self.image_brightness {
            let _ = writeln!(out, "image_brightness={v}");
        }
        if let Some(v) = self.image_contrast {
            let _ = writeln!(out, "image_contrast={v}");
        }
        if let Some(v) = self.image_saturation {
            let _ = writeln!(out, "image_saturation={v}");
        }
        if let Some(v) = self.image_sharpness {
            let _ = writeln!(out, "image_sharpness={v}");
        }
        if let Some(v) = self.image_nr_level {
            let _ = writeln!(out, "image_nr_level={v}");
        }
        if let Some(v) = self.image_3dnr_level {
            let _ = writeln!(out, "image_3dnr_level={v}");
        }
        if let Some(v) = self.image_mirror {
            let _ = writeln!(out, "image_mirror={}", u8::from(v));
        }
        if let Some(v) = self.image_flip {
            let _ = writeln!(out, "image_flip={}", u8::from(v));
        }
        if let Some(v) = self.image_flicker_hz {
            let _ = writeln!(out, "image_flicker_hz={v}");
        }
        if let Some(v) = self.image_ev {
            let _ = writeln!(out, "image_ev={v}");
        }
        if let Some(v) = self.image_wdr_enable {
            let _ = writeln!(out, "image_wdr_enable={}", u8::from(v));
        }
        if let Some(v) = self.image_wdr_level {
            let _ = writeln!(out, "image_wdr_level={v}");
        }
        if let Some(v) = self.main_bitrate_bps {
            let _ = writeln!(out, "main_bitrate_bps={v}");
        }
        if let Some(v) = self.main_gop {
            let _ = writeln!(out, "main_gop={v}");
        }
        if let Some(v) = self.main_fps {
            let _ = writeln!(out, "main_fps={v}");
        }
        if let Some(ref v) = self.main_rc_mode {
            let _ = writeln!(out, "main_rc_mode={v}");
        }
        if let Some(v) = self.sub_bitrate_bps {
            let _ = writeln!(out, "sub_bitrate_bps={v}");
        }
        if let Some(v) = self.sub_gop {
            let _ = writeln!(out, "sub_gop={v}");
        }
        if let Some(v) = self.sub_fps {
            let _ = writeln!(out, "sub_fps={v}");
        }
        if let Some(ref v) = self.sub_rc_mode {
            let _ = writeln!(out, "sub_rc_mode={v}");
        }
        for (slot, entry) in self.masks.iter().enumerate() {
            if let Some(m) = entry {
                let _ = writeln!(
                    out,
                    "mask_{slot}={},{:08x},{},{},{},{},{},{},{},{}",
                    u8::from(m.enabled),
                    m.color_argb,
                    m.points[0].0,
                    m.points[0].1,
                    m.points[1].0,
                    m.points[1].1,
                    m.points[2].0,
                    m.points[2].1,
                    m.points[3].0,
                    m.points[3].1,
                );
            }
        }
        out
    }

    /// Atomically write `path` via `<path>.tmp` + `0600` + `fsync` + `rename` + parent dir `fsync`.
    pub fn save_atomic(&self, path: &Path) -> io::Result<()> {
        let content = self.serialize();
        atomic_write_file(path, content.as_bytes(), 0o600)
    }
}

/// Atomically persist Basic auth credentials into `/mnt/para/auth.env` (`0600`) in
/// `vg_boot.sh`-compatible POSIX single-quoted `KEY='VALUE'` format, and read back
/// the written file to verify durability before returning `Ok(())`.
pub fn write_auth_env_atomic(path: &Path, user: &str, pass: &str) -> io::Result<()> {
    let encoded_user = single_quote_posix(user);
    let encoded_pass = single_quote_posix(pass);
    let payload = format!("ARGUS_RL_USER={encoded_user}\nARGUS_RL_PASS={encoded_pass}\n");
    atomic_write_file(path, payload.as_bytes(), 0o600)?;

    // Read back and verify persisted credential file before caller swaps live auth state.
    let readback = fs::read_to_string(path)?;
    if readback != payload {
        return Err(io::Error::other(
            "auth.env read-back verification mismatch after atomic write",
        ));
    }
    Ok(())
}

/// Factory-reset helper: remove persistent config and auth files cleanly (ignoring `NotFound`)
/// and fsync their parent directories.
pub fn factory_reset_wipe(conf_path: &Path, auth_env_path: &Path) -> io::Result<()> {
    for path in [conf_path, auth_env_path] {
        match fs::remove_file(path) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            sync_dir(parent)?;
        }
    }
    Ok(())
}

fn single_quote_posix(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('\'');
    for ch in s.chars() {
        if ch == '\'' {
            out.push_str("'\\''");
        } else {
            out.push(ch);
        }
    }
    out.push('\'');
    out
}

fn atomic_write_file(path: &Path, bytes: &[u8], mode: u32) -> io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }

    let mut tmp_os = path.as_os_str().to_os_string();
    tmp_os.push(".tmp");
    let tmp_path = std::path::PathBuf::from(tmp_os);

    let write_res = (|| -> io::Result<()> {
        let mut file = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&tmp_path)?;
        file.set_permissions(fs::Permissions::from_mode(mode))?;
        file.write_all(bytes)?;
        file.sync_all()?;
        Ok(())
    })();

    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }

    if let Err(err) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        sync_dir(parent)?;
    }
    Ok(())
}

fn sync_dir(dir: &Path) -> io::Result<()> {
    if let Ok(f) = File::open(dir) {
        let _ = f.sync_all();
    }
    Ok(())
}

fn parse_u8(val: &str, idx: usize, key: &str) -> Result<u8, String> {
    val.parse::<u8>()
        .map_err(|_| format!("line {}: invalid {key} {val:?}", idx + 1))
}

fn parse_u32(val: &str, idx: usize, key: &str) -> Result<u32, String> {
    val.parse::<u32>()
        .map_err(|_| format!("line {}: invalid {key} {val:?}", idx + 1))
}

fn parse_u32_range(val: &str, idx: usize, key: &str, min: u32, max: u32) -> Result<u32, String> {
    let v = parse_u32(val, idx, key)?;
    if v < min || v > max {
        return Err(format!("line {}: {key} out of {min}..={max}", idx + 1));
    }
    Ok(v)
}

fn parse_bool(val: &str, idx: usize, key: &str) -> Result<bool, String> {
    match val {
        "1" | "true" => Ok(true),
        "0" | "false" => Ok(false),
        _ => Err(format!("line {}: invalid boolean {key} {val:?}", idx + 1)),
    }
}

fn parse_rc_mode(val: &str, idx: usize, key: &str) -> Result<String, String> {
    if val == "cbr" || val == "vbr" || val == "fixqp" {
        Ok(val.to_owned())
    } else {
        Err(format!(
            "line {}: invalid {key} {val:?} (expected cbr|vbr|fixqp)",
            idx + 1
        ))
    }
}

fn parse_mask_entry(val: &str, idx: usize) -> Result<PersistedMask, String> {
    let parts: Vec<&str> = val.split(',').collect();
    if parts.len() != 10 {
        return Err(format!(
            "line {}: mask requires 10 comma-separated fields",
            idx + 1
        ));
    }
    let enabled = parse_bool(parts[0], idx, "mask.enabled")?;
    let color_argb = u32::from_str_radix(parts[1], 16)
        .map_err(|_| format!("line {}: invalid mask hex color {:?}", idx + 1, parts[1]))?;
    let mut coords = [0u32; 8];
    for (i, s) in parts[2..10].iter().enumerate() {
        coords[i] = parse_u32(s, idx, "mask.coord")?;
    }
    Ok(PersistedMask {
        enabled,
        color_argb,
        points: [
            (coords[0], coords[1]),
            (coords[2], coords[3]),
            (coords[4], coords[5]),
            (coords[6], coords[7]),
        ],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_full_persisted_config_atomically() {
        let dir = std::env::temp_dir().join(format!("argus-rl-persist-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let conf_path = dir.join("argus-rl.conf");
        let auth_path = dir.join("auth.env");

        // Missing file loads default cleanly.
        assert_eq!(
            PersistedConfig::load_or_default(&conf_path).unwrap(),
            PersistedConfig::default()
        );

        let mut cfg = PersistedConfig {
            ir_mode: Some(IrModeArg::Night),
            ir_led_percent: Some(65),
            motion_block_threshold: Some(25),
            motion_min_active_blocks: Some(4),
            motion_cooldown_ms: Some(8000),
            image_brightness: Some(110),
            image_contrast: Some(100),
            image_saturation: Some(95),
            image_sharpness: Some(120),
            image_nr_level: Some(80),
            image_3dnr_level: Some(90),
            image_mirror: Some(true),
            image_flip: Some(false),
            image_flicker_hz: Some(50),
            image_ev: Some(18),
            image_wdr_enable: Some(true),
            image_wdr_level: Some(40),
            main_bitrate_bps: Some(5_000_000),
            main_gop: Some(50),
            main_fps: Some(25),
            main_rc_mode: Some("cbr".to_owned()),
            sub_bitrate_bps: Some(384_000),
            sub_gop: Some(14),
            sub_fps: Some(7),
            sub_rc_mode: Some("vbr".to_owned()),
            masks: [None; MAX_PRIVACY_MASKS],
        };
        cfg.masks[0] = Some(PersistedMask {
            enabled: true,
            color_argb: 0xff00_0000,
            points: [(100, 100), (400, 100), (400, 300), (100, 300)],
        });
        cfg.masks[7] = Some(PersistedMask {
            enabled: false,
            color_argb: 0x80ff_00ff,
            points: [(0, 0), (10, 0), (10, 10), (0, 10)],
        });

        cfg.save_atomic(&conf_path).unwrap();
        assert!(!dir.join("argus-rl.conf.tmp").exists());
        assert_eq!(
            fs::metadata(&conf_path).unwrap().permissions().mode() & 0o777,
            0o600
        );

        let loaded = PersistedConfig::load_or_default(&conf_path).unwrap();
        assert_eq!(loaded, cfg);

        // Auth env atomic write + read-back verification + POSIX single-quote escaping.
        write_auth_env_atomic(&auth_path, "admin", "p'a$s$(cmd)").unwrap();
        let auth_raw = fs::read_to_string(&auth_path).unwrap();
        assert_eq!(
            auth_raw,
            "ARGUS_RL_USER='admin'\nARGUS_RL_PASS='p'\\''a$s$(cmd)'\n"
        );
        assert_eq!(
            fs::metadata(&auth_path).unwrap().permissions().mode() & 0o777,
            0o600
        );

        // Factory-reset wipe removes both files and is idempotent.
        factory_reset_wipe(&conf_path, &auth_path).unwrap();
        assert!(!conf_path.exists());
        assert!(!auth_path.exists());
        factory_reset_wipe(&conf_path, &auth_path).unwrap();

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn rejects_invalid_config_lines() {
        assert!(PersistedConfig::parse("no_equals_sign\n").is_err());
        assert!(PersistedConfig::parse("unknown_key=123\n").is_err());
        assert!(PersistedConfig::parse("ir_led_percent=101\n").is_err());
        assert!(PersistedConfig::parse("motion_block_threshold=0\n").is_err());
        assert!(PersistedConfig::parse("motion_min_active_blocks=65\n").is_err());
        assert!(PersistedConfig::parse("mask_8=1,ff000000,0,0,1,0,1,1,0,1\n").is_err());
        assert!(PersistedConfig::parse("mask_0=1,badhex,0,0,1,0,1,1,0,1\n").is_err());
    }
}
