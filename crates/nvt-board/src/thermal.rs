//! Read-only SoC die temperature reader (`/sys/class/thermal/thermal_zone0/temp`).
//!
//! Reference: `abi-spec/09-board-peripherals.md` §4.4:
//! - On NT98566 (`NA51089`), `nvt_adc.ko` registers thermal zone `"nvt_thermal"` at
//!   `/sys/class/thermal/thermal_zone0/temp` returning **whole degrees Celsius**
//!   directly (e.g. `"48\n"` = `48.0 °C`, NOT millidegrees).
//! - Standard Linux / AArch64 thermal drivers return **millidegrees Celsius**
//!   (e.g. `"48500\n"` = `48.5 °C`).
//! - [`parse_thermal_temp_celsius`] handles both formats cleanly (`|raw| >= 1000`
//!   divides by `1000.0`, otherwise treats as whole °C) and rejects absurd values
//!   outside `[-50.0, 150.0] °C`.

use std::fs;
use std::path::{Path, PathBuf};

use crate::{BoardError, BoardPaths, Result};

/// Relative sysfs path under `/sys` for thermal zone 0 temperature (`09` §4.4).
pub const THERMAL_ZONE0_TEMP_REL: &str = "class/thermal/thermal_zone0/temp";

/// Relative sysfs path under `/sys` for thermal zone 0 type (`"nvt_thermal"`).
pub const THERMAL_ZONE0_TYPE_REL: &str = "class/thermal/thermal_zone0/type";

/// Minimum plausible SoC die temperature in degrees Celsius.
pub const MIN_VALID_TEMP_C: f64 = -50.0;

/// Maximum plausible SoC die temperature in degrees Celsius.
pub const MAX_VALID_TEMP_C: f64 = 150.0;

/// Parse an ASCII thermal sysfs integer into degrees Celsius.
///
/// Handles both NT98566 `nvt_adc.ko` whole-°C integers (`48` -> `48.0 °C`) and
/// standard Linux millidegree-°C integers (`48500` -> `48.5 °C`), rejecting values
/// outside `[MIN_VALID_TEMP_C, MAX_VALID_TEMP_C]`.
pub fn parse_thermal_temp_celsius(raw_text: &str) -> Result<f64> {
    let trimmed = raw_text.trim();
    let raw = trimmed.parse::<i64>().map_err(|_| {
        BoardError::InvalidArgument(format!("invalid thermal temperature integer: {trimmed:?}"))
    })?;

    let celsius = if raw.unsigned_abs() >= 1000 {
        (raw as f64) / 1000.0
    } else {
        raw as f64
    };

    if !(MIN_VALID_TEMP_C..=MAX_VALID_TEMP_C).contains(&celsius) {
        return Err(BoardError::InvalidArgument(format!(
            "thermal temperature {celsius:.1} C out of plausible range {MIN_VALID_TEMP_C}..={MAX_VALID_TEMP_C}"
        )));
    }
    Ok(celsius)
}

/// Safe read-only SoC thermal zone reader.
#[derive(Debug, Clone)]
pub struct ThermalSensor {
    temp_path: PathBuf,
}

impl ThermalSensor {
    /// Bind to `<sys_root>/class/thermal/thermal_zone0/temp`.
    pub fn new(paths: &BoardPaths) -> Self {
        Self::from_path(paths.sys_root.join(THERMAL_ZONE0_TEMP_REL))
    }

    /// Bind to an explicit sysfs temperature attribute path.
    pub fn from_path(temp_path: impl Into<PathBuf>) -> Self {
        Self {
            temp_path: temp_path.into(),
        }
    }

    /// Read and parse the current SoC die temperature in degrees Celsius.
    pub fn read_celsius(&self) -> Result<f64> {
        let raw = fs::read_to_string(&self.temp_path).map_err(|source| BoardError::Io {
            path: self.temp_path.clone(),
            source,
        })?;
        parse_thermal_temp_celsius(&raw)
    }

    /// Best-effort read returning `None` if the thermal sysfs node is absent or invalid.
    pub fn try_read_celsius(&self) -> Option<f64> {
        self.read_celsius().ok()
    }

    /// Configured sysfs path.
    pub fn path(&self) -> &Path {
        &self.temp_path
    }
}

/// Convenience helper: read SoC die temperature in °C under `paths.sys_root`.
pub fn read_soc_temp_celsius(paths: &BoardPaths) -> Result<f64> {
    ThermalSensor::new(paths).read_celsius()
}

/// Best-effort helper returning `None` if thermal sysfs is absent or unreadable.
pub fn try_read_soc_temp_celsius(paths: &BoardPaths) -> Option<f64> {
    ThermalSensor::new(paths).try_read_celsius()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::TempDir;

    #[test]
    fn parses_whole_celsius_and_millicelsius_formats() {
        // NT98566 `nvt_adc.ko` whole degrees C
        assert!((parse_thermal_temp_celsius("48\n").unwrap() - 48.0).abs() < 1e-9);
        assert!((parse_thermal_temp_celsius("0").unwrap() - 0.0).abs() < 1e-9);
        assert!((parse_thermal_temp_celsius("-12\r\n").unwrap() - (-12.0)).abs() < 1e-9);

        // Standard Linux / AArch64 millidegrees C
        assert!((parse_thermal_temp_celsius("48500\n").unwrap() - 48.5).abs() < 1e-9);
        assert!((parse_thermal_temp_celsius("1000").unwrap() - 1.0).abs() < 1e-9);
        assert!((parse_thermal_temp_celsius("-15250").unwrap() - (-15.25)).abs() < 1e-9);
    }

    #[test]
    fn rejects_non_integer_and_absurd_temperatures() {
        assert!(parse_thermal_temp_celsius("").is_err());
        assert!(parse_thermal_temp_celsius("not-a-temp").is_err());
        assert!(parse_thermal_temp_celsius("151").is_err());
        assert!(parse_thermal_temp_celsius("-51").is_err());
        assert!(parse_thermal_temp_celsius("200000").is_err());
        assert!(parse_thermal_temp_celsius("-60000").is_err());
        assert!(parse_thermal_temp_celsius("999999999").is_err());
    }

    #[test]
    fn reads_from_injected_board_paths_sys_root() {
        let tmp = TempDir::new("thermal");
        let sys_root = tmp.path().join("sys");
        let zone_dir = sys_root.join("class/thermal/thermal_zone0");
        fs::create_dir_all(&zone_dir).unwrap();
        fs::write(zone_dir.join("type"), "nvt_thermal\n").unwrap();
        fs::write(zone_dir.join("temp"), "52\n").unwrap();

        let paths = BoardPaths::new(tmp.path().join("proc"), &sys_root, tmp.path().join("isp"));
        assert!((read_soc_temp_celsius(&paths).unwrap() - 52.0).abs() < 1e-9);

        // Update to millidegree format
        fs::write(zone_dir.join("temp"), "61250\n").unwrap();
        assert!((try_read_soc_temp_celsius(&paths).unwrap() - 61.25).abs() < 1e-9);
    }

    #[test]
    fn missing_thermal_node_returns_err_and_try_none() {
        let tmp = TempDir::new("thermal-missing");
        let paths = BoardPaths::new(
            tmp.path().join("proc"),
            tmp.path().join("sys"),
            tmp.path().join("isp"),
        );
        assert!(read_soc_temp_celsius(&paths).is_err());
        assert_eq!(try_read_soc_temp_celsius(&paths), None);
    }
}
