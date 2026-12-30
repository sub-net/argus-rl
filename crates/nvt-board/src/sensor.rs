//! Sensor detection (`/proc/sen_det/sen_name`) and ISP `.cfg` profile resolution.
//!
//! Reference: `abi-spec/01-system.md` (step 21) and `abi-spec/09-board-peripherals.md` §2, §3.1.

use std::fs;
use std::path::{Path, PathBuf};

use crate::{BoardError, BoardPaths, Result};

/// Relative path under `/proc` exposing the detected sensor driver name.
pub const PROC_SEN_NAME_REL: &str = "sen_det/sen_name";

/// Default rootfs directory containing shipped ISP `.cfg` tuning profiles.
pub const DEFAULT_ISP_CFG_DIR: &str = "/usr";

/// Fallback binary ISP DTSI file path on device (`09-board-peripherals.md` §3.1).
pub const DEFAULT_ISP_DTB_PATH: &str = "/mnt/src/isp/isp.dtb";

/// Candidate sensor driver names loaded by `S10_SysInit2` (`09-board-peripherals.md` §2).
pub const KNOWN_SENSORS: &[&str] = &[
    "nvt_sen_imx415",
    "nvt_sen_imx678",
    "nvt_sen_sc830ai",
    "nvt_sen_os12d40",
    "nvt_sen_os08c10",
    "nvt_sen_sc850sl",
    "nvt_sen_gc8613",
];

/// Day (color, IR-cut engaged) vs. Night (IR B&W, IR-cut open) ISP tuning mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IspMode {
    Day,
    Night,
}

/// Resolved ISP tuning source for a detected sensor.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IspProfile {
    /// Text INI `.cfg` file (loaded via `*_IOC_RLD_CONFIG`).
    Cfg(PathBuf),
    /// Binary DTSI fallback (loaded via `*_IOC_RLD_DTSI`).
    Dtsi(PathBuf),
}

/// Active image sensor detected by `nvt_sen_det.ko`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SensorInfo {
    /// Full Novatek driver name (e.g. `"nvt_sen_imx415"`), passed to
    /// `HD_VIDEOCAP_DRV_CONFIG.driver_name`.
    pub driver_name: String,
    /// Sensor model suffix without the `"nvt_sen_"` prefix (e.g. `"imx415"`).
    pub short_name: String,
}

impl SensorInfo {
    /// Parse raw contents read from `/proc/sen_det/sen_name`.
    ///
    /// Trims leading/trailing ASCII whitespace and NUL bytes, and strips any
    /// leading `[<digits>]` index prefix emitted by `nvt_sen_det.ko` on live
    /// hardware (e.g. `"[1] nvt_sen_gc8613\n"` -> `driver_name = "nvt_sen_gc8613"`,
    /// `short_name = "gc8613"`).
    pub fn from_raw(raw: &str) -> Result<Self> {
        let trimmed =
            strip_sen_det_prefix(raw.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\0'));
        if trimmed.is_empty() {
            return Err(BoardError::InvalidSensorName(
                "empty /proc/sen_det/sen_name".to_owned(),
            ));
        }
        if trimmed.contains('\0') {
            return Err(BoardError::InvalidSensorName(format!(
                "interior NUL byte in sensor name: {trimmed:?}"
            )));
        }
        if trimmed.bytes().any(|b| b.is_ascii_control()) {
            return Err(BoardError::InvalidSensorName(format!(
                "control character in sensor name: {trimmed:?}"
            )));
        }
        let short_name = trimmed
            .strip_prefix("nvt_sen_")
            .unwrap_or(trimmed)
            .to_owned();
        if short_name.is_empty() {
            return Err(BoardError::InvalidSensorName(format!(
                "missing model suffix in sensor name: {trimmed:?}"
            )));
        }
        Ok(Self {
            driver_name: trimmed.to_owned(),
            short_name,
        })
    }

    /// Stock `VIDEOCAP` RAW12 NRX `blk_cnt` for this sensor on `IPC_56064M8MP`
    /// (`09-board-peripherals.md` §1.1 & §2: `4` for `imx678`/`os12d40`/`os08c10`,
    /// `3` for `imx415`/`sc830ai`/`gc8613`/`sc850sl`).
    pub fn stock_raw_blk_cnt(&self) -> u32 {
        match self.short_name.as_str() {
            "imx678" | "os12d40" | "os08c10" => 4,
            _ => 3,
        }
    }

    /// Resolve the ISP `.cfg` filename (without directory prefix) if this sensor
    /// has a shipped `.cfg` profile in `09-board-peripherals.md` §3.1.
    pub fn isp_cfg_filename(&self, mode: IspMode) -> Option<&'static str> {
        resolve_isp_cfg_filename(&self.short_name, mode)
    }

    /// Resolve full ISP profile (`.cfg` under `cfg_dir`, falling back to `dtb_path`).
    pub fn resolve_isp_profile(
        &self,
        mode: IspMode,
        cfg_dir: &Path,
        dtb_path: &Path,
    ) -> IspProfile {
        resolve_isp_profile(self, mode, cfg_dir, dtb_path)
    }
}

/// Read and parse `/proc/sen_det/sen_name` under `paths.proc_root`.
pub fn detect_sensor(paths: &BoardPaths) -> Result<SensorInfo> {
    let sen_path = paths.proc_root.join(PROC_SEN_NAME_REL);
    let raw = fs::read_to_string(&sen_path).map_err(|source| BoardError::Io {
        path: sen_path,
        source,
    })?;
    SensorInfo::from_raw(&raw)
}

/// Strip a leading `[<digits>]` + ASCII whitespace prefix (e.g. `"[1] nvt_sen_gc8613"`).
fn strip_sen_det_prefix(s: &str) -> &str {
    if let Some(after_open) = s.strip_prefix('[')
        && let Some((digits, rest)) = after_open.split_once(']')
        && !digits.is_empty()
        && digits.bytes().all(|b| b.is_ascii_digit())
    {
        return rest.trim_start_matches(|c: char| c.is_ascii_whitespace());
    }
    s
}

/// Map a sensor name (either `"nvt_sen_<model>"` or `"<model>"`, with or without
/// a `[<idx>] ` prefix) and [`IspMode`] to its shipped rootfs ISP `.cfg` filename
/// (`09-board-peripherals.md` §3.1).
///
/// Returns `None` if no shipped `.cfg` filename is known for the sensor.
pub fn resolve_isp_cfg_filename(sensor_name: &str, mode: IspMode) -> Option<&'static str> {
    let trimmed = strip_sen_det_prefix(
        sensor_name.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\0'),
    );
    let short = trimmed.strip_prefix("nvt_sen_").unwrap_or(trimmed);

    // Verified table from abi-spec/09-board-peripherals.md §3.1 (`af_lens = -1`).
    // Newer sensors (`imx678`, `sc850sl`) omit the `isp520_`/`isp56x_` prefix.
    // `os08c10` has no fixed-lens (`af_lens = -1`) `.cfg` shipped in this rootfs
    // (only motorized-AF sibling profiles via `resolve_os08c10_af_cfg_filename`).
    match (short, mode) {
        ("gc8613", IspMode::Day) => Some("isp56x_gc8613_day.cfg"),
        ("gc8613", IspMode::Night) => Some("isp56x_gc8613_night.cfg"),
        ("imx415", IspMode::Day) => Some("isp520_imx415_day.cfg"),
        ("imx415", IspMode::Night) => Some("isp520_imx415_night.cfg"),
        ("imx678", IspMode::Day) => Some("imx678_day.cfg"),
        ("imx678", IspMode::Night) => Some("imx678_night.cfg"),
        ("sc830ai", IspMode::Day) => Some("isp520_sc830ai_day.cfg"),
        ("sc830ai", IspMode::Night) => Some("isp520_sc830ai_night.cfg"),
        ("sc850sl", IspMode::Day) => Some("sc850sl_day.cfg"),
        ("sc850sl", IspMode::Night) => Some("sc850sl_night.cfg"),
        ("os12d40", IspMode::Day) => Some("isp520_os12d40_day.cfg"),
        ("os12d40", IspMode::Night) => Some("isp520_os12d40_night.cfg"),
        ("os05a10", IspMode::Day) => Some("isp520_os05a10_day.cfg"),
        ("os05a10", IspMode::Night) => Some("isp520_os05a10_night.cfg"),
        ("sc8238", IspMode::Day) => Some("isp520_sc8238_day.cfg"),
        ("sc8238", IspMode::Night) => Some("isp520_sc8238_night.cfg"),
        _ => None,
    }
}

/// Resolve motorized-AF `os08c10` `.cfg` filename for sibling boards (`09-board-peripherals.md` §3.1):
/// `af_lens = 1` (`yt3005`) or `af_lens = 9` (`t5792`).
pub fn resolve_os08c10_af_cfg_filename(af_lens: i32, mode: IspMode) -> Option<&'static str> {
    match (af_lens, mode) {
        (1, IspMode::Day) => Some("os08c10_yt3005_day.cfg"),
        (1, IspMode::Night) => Some("os08c10_yt3005_night.cfg"),
        (9, IspMode::Day) => Some("os08c10_t5792_day.cfg"),
        (9, IspMode::Night) => Some("os08c10_t5792_night.cfg"),
        _ => None,
    }
}

/// Resolve the full `.cfg` path under `cfg_dir` (typically `/usr`), if mapped.
pub fn resolve_isp_cfg_path(sensor_name: &str, mode: IspMode, cfg_dir: &Path) -> Option<PathBuf> {
    resolve_isp_cfg_filename(sensor_name, mode).map(|file| cfg_dir.join(file))
}

/// Resolve the ISP profile for `sensor`: returns [`IspProfile::Cfg`] when a
/// shipped `.cfg` filename is mapped, otherwise falls back to [`IspProfile::Dtsi`]
/// (`dtb_path`, typically `/mnt/src/isp/isp.dtb`).
pub fn resolve_isp_profile(
    sensor: &SensorInfo,
    mode: IspMode,
    cfg_dir: &Path,
    dtb_path: &Path,
) -> IspProfile {
    match resolve_isp_cfg_path(&sensor.short_name, mode, cfg_dir) {
        Some(cfg) => IspProfile::Cfg(cfg),
        None => IspProfile::Dtsi(dtb_path.to_path_buf()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::TempDir;

    #[test]
    fn parse_sensor_name_trims_whitespace_and_nuls() {
        let info = SensorInfo::from_raw("  nvt_sen_imx415\n\0\0").expect("valid sensor");
        assert_eq!(info.driver_name, "nvt_sen_imx415");
        assert_eq!(info.short_name, "imx415");

        let bare = SensorInfo::from_raw("gc8613\r\n").expect("valid bare sensor");
        assert_eq!(bare.driver_name, "gc8613");
        assert_eq!(bare.short_name, "gc8613");
    }

    #[test]
    fn parse_sensor_name_strips_sen_det_index_prefix() {
        let gc = SensorInfo::from_raw("[1] nvt_sen_gc8613\n").expect("valid [1] gc8613");
        assert_eq!(gc.driver_name, "nvt_sen_gc8613");
        assert_eq!(gc.short_name, "gc8613");
        assert_eq!(
            gc.resolve_isp_profile(
                IspMode::Day,
                Path::new(DEFAULT_ISP_CFG_DIR),
                Path::new(DEFAULT_ISP_DTB_PATH),
            ),
            IspProfile::Cfg(PathBuf::from("/usr/isp56x_gc8613_day.cfg"))
        );

        let imx = SensorInfo::from_raw("[0] nvt_sen_imx415").expect("valid [0] imx415");
        assert_eq!(imx.driver_name, "nvt_sen_imx415");
        assert_eq!(imx.short_name, "imx415");
        assert_eq!(
            resolve_isp_cfg_filename("[1] nvt_sen_gc8613", IspMode::Night),
            Some("isp56x_gc8613_night.cfg")
        );
    }

    #[test]
    fn parse_sensor_name_rejects_empty_and_malformed() {
        assert!(SensorInfo::from_raw("").is_err());
        assert!(SensorInfo::from_raw(" \n\t\0 ").is_err());
        assert!(SensorInfo::from_raw("[1] ").is_err());
        assert!(SensorInfo::from_raw("[1] nvt_sen_").is_err());
        assert!(SensorInfo::from_raw("nvt_sen_").is_err());
        assert!(SensorInfo::from_raw("nvt_sen_imx\x00415").is_err());
        assert!(SensorInfo::from_raw("nvt_sen_imx\n415").is_err());
    }

    #[test]
    fn detect_sensor_reads_injected_proc_root() {
        let tmp = TempDir::new("sensor");
        let proc_root = tmp.path().join("proc");
        fs::create_dir_all(proc_root.join("sen_det")).unwrap();
        fs::write(proc_root.join("sen_det/sen_name"), "[1] nvt_sen_gc8613\n").unwrap();

        let paths = BoardPaths::new(&proc_root, tmp.path().join("sys"), tmp.path().join("isp"));
        let info = detect_sensor(&paths).expect("detect_sensor");
        assert_eq!(info.driver_name, "nvt_sen_gc8613");
        assert_eq!(info.short_name, "gc8613");
    }

    #[test]
    fn resolve_shipped_isp_cfg_paths() {
        let cfg_dir = Path::new(DEFAULT_ISP_CFG_DIR);
        let dtb = Path::new(DEFAULT_ISP_DTB_PATH);

        let cases = [
            (
                "nvt_sen_gc8613",
                "/usr/isp56x_gc8613_day.cfg",
                "/usr/isp56x_gc8613_night.cfg",
            ),
            (
                "nvt_sen_imx415",
                "/usr/isp520_imx415_day.cfg",
                "/usr/isp520_imx415_night.cfg",
            ),
            (
                "nvt_sen_imx678",
                "/usr/imx678_day.cfg",
                "/usr/imx678_night.cfg",
            ),
            (
                "nvt_sen_sc830ai",
                "/usr/isp520_sc830ai_day.cfg",
                "/usr/isp520_sc830ai_night.cfg",
            ),
            (
                "nvt_sen_sc850sl",
                "/usr/sc850sl_day.cfg",
                "/usr/sc850sl_night.cfg",
            ),
            (
                "nvt_sen_os12d40",
                "/usr/isp520_os12d40_day.cfg",
                "/usr/isp520_os12d40_night.cfg",
            ),
            (
                "os05a10",
                "/usr/isp520_os05a10_day.cfg",
                "/usr/isp520_os05a10_night.cfg",
            ),
            (
                "sc8238",
                "/usr/isp520_sc8238_day.cfg",
                "/usr/isp520_sc8238_night.cfg",
            ),
        ];

        for (name, expected_day, expected_night) in cases {
            let info = SensorInfo::from_raw(name).unwrap();
            assert_eq!(
                info.resolve_isp_profile(IspMode::Day, cfg_dir, dtb),
                IspProfile::Cfg(PathBuf::from(expected_day))
            );
            assert_eq!(
                info.resolve_isp_profile(IspMode::Night, cfg_dir, dtb),
                IspProfile::Cfg(PathBuf::from(expected_night))
            );
        }
    }

    #[test]
    fn os08c10_has_af_variants_only_and_raw_blk_counts_match_spec() {
        let info = SensorInfo::from_raw("nvt_sen_os08c10").unwrap();
        assert_eq!(
            resolve_isp_cfg_filename("nvt_sen_os08c10", IspMode::Day),
            None
        );
        assert_eq!(
            resolve_isp_cfg_filename("nvt_sen_os08c10", IspMode::Night),
            None
        );
        assert_eq!(
            resolve_os08c10_af_cfg_filename(1, IspMode::Day),
            Some("os08c10_yt3005_day.cfg")
        );
        assert_eq!(
            resolve_os08c10_af_cfg_filename(1, IspMode::Night),
            Some("os08c10_yt3005_night.cfg")
        );
        assert_eq!(
            resolve_os08c10_af_cfg_filename(9, IspMode::Day),
            Some("os08c10_t5792_day.cfg")
        );
        assert_eq!(
            resolve_os08c10_af_cfg_filename(9, IspMode::Night),
            Some("os08c10_t5792_night.cfg")
        );
        assert_eq!(resolve_os08c10_af_cfg_filename(-1, IspMode::Day), None);

        let profile = info.resolve_isp_profile(
            IspMode::Day,
            Path::new("/usr"),
            Path::new(DEFAULT_ISP_DTB_PATH),
        );
        assert_eq!(
            profile,
            IspProfile::Dtsi(PathBuf::from(DEFAULT_ISP_DTB_PATH))
        );

        assert_eq!(info.stock_raw_blk_cnt(), 4);
        assert_eq!(
            SensorInfo::from_raw("nvt_sen_imx678")
                .unwrap()
                .stock_raw_blk_cnt(),
            4
        );
        assert_eq!(
            SensorInfo::from_raw("nvt_sen_imx415")
                .unwrap()
                .stock_raw_blk_cnt(),
            3
        );
    }
}
