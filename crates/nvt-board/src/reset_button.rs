//! Hardware reset button monitor (`GPIO 49`, active-low, Linux GPIO sysfs).
//!
//! Reference: `abi-spec/09-board-peripherals.md` §4.4 (`IPC_56064M8MP`, board id `0x4c`):
//! - `01_fdt.dts` defines no `gpio-keys` node; userspace polls GPIO 49 (`P_GPIO[17]`)
//!   directly via `/sys/class/gpio/gpio49`.
//! - No stock init script pre-exports GPIO 49 at boot, so [`ResetButton::init`] exports
//!   it (tolerating `EBUSY`/`EEXIST` if already exported) and sets `direction = "in"`.
//! - Value semantics: `"0"` = pressed (active-low), `"1"` = released.
//! - Stock hold threshold: `> 5000 ms` (`5 s`) continuous hold triggers factory reset.

use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::{BoardError, BoardPaths, Result, is_already_exported_err, write_sysfs};

/// Hardware reset button GPIO number (`P_GPIO[17]`, `09-board-peripherals.md` §4.4).
pub const RESET_BUTTON_GPIO: u32 = 49;

/// Default continuous hold duration required to trigger a factory reset (`5 s`, `09` §4.4).
pub const DEFAULT_RESET_HOLD_DURATION: Duration = Duration::from_secs(5);

/// Result of polling [`ResetButton`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetButtonEvent {
    /// Button is currently released (`value == "1"`).
    Released,
    /// Button is currently pressed (`value == "0"`), held for the given duration.
    /// Also returned on subsequent polls after [`Self::Triggered`] until released.
    Holding(Duration),
    /// Button crossed the configured hold threshold; fires once per continuous press.
    Triggered,
}

/// Active-low hardware reset button monitor backed by `/sys/class/gpio/gpio49`.
#[derive(Debug)]
pub struct ResetButton {
    value_path: PathBuf,
    hold_duration: Duration,
    pressed_since: Option<Instant>,
    triggered: bool,
}

impl ResetButton {
    /// Export GPIO 49 (if needed), set `direction = "in"`, and configure the default
    /// 5-second hold threshold.
    pub fn init(paths: &BoardPaths) -> Result<Self> {
        Self::init_with_hold(paths, DEFAULT_RESET_HOLD_DURATION)
    }

    /// Export GPIO 49 (if needed), set `direction = "in"`, and configure a custom
    /// hold threshold (e.g. shorter in unit tests).
    pub fn init_with_hold(paths: &BoardPaths, hold_duration: Duration) -> Result<Self> {
        Self::init_gpio_with_hold(paths, RESET_BUTTON_GPIO, hold_duration)
    }

    /// Export an explicit active-low GPIO pin as input with a custom hold threshold.
    pub fn init_gpio_with_hold(
        paths: &BoardPaths,
        pin: u32,
        hold_duration: Duration,
    ) -> Result<Self> {
        let gpio_root = paths.sys_root.join("class/gpio");
        export_gpio(&gpio_root, pin)?;

        let pin_dir = gpio_root.join(format!("gpio{pin}"));
        clear_active_low_if_present(&pin_dir.join("active_low"))?;
        write_sysfs(&pin_dir.join("direction"), "in")?;

        Ok(Self {
            value_path: pin_dir.join("value"),
            hold_duration,
            pressed_since: None,
            triggered: false,
        })
    }

    /// Read raw button state (`true` when `value == "0"` active-low, `false` when `"1"`).
    pub fn is_pressed(&self) -> Result<bool> {
        let text = fs::read_to_string(&self.value_path).map_err(|source| BoardError::Io {
            path: self.value_path.clone(),
            source,
        })?;
        match text.trim() {
            "0" => Ok(true),
            "1" => Ok(false),
            other => Err(BoardError::InvalidArgument(format!(
                "unexpected reset button GPIO value in {}: {other:?}",
                self.value_path.display()
            ))),
        }
    }

    /// Poll the button at `Instant::now()` and advance hold/trigger state.
    pub fn poll(&mut self) -> Result<ResetButtonEvent> {
        self.poll_at(Instant::now())
    }

    /// Deterministic poll at an explicit timestamp (ideal for host unit tests).
    pub fn poll_at(&mut self, now: Instant) -> Result<ResetButtonEvent> {
        if !self.is_pressed()? {
            self.pressed_since = None;
            self.triggered = false;
            return Ok(ResetButtonEvent::Released);
        }

        let start = *self.pressed_since.get_or_insert(now);
        let held = now.saturating_duration_since(start);
        if held >= self.hold_duration && !self.triggered {
            self.triggered = true;
            return Ok(ResetButtonEvent::Triggered);
        }
        Ok(ResetButtonEvent::Holding(held))
    }

    /// Configured hold threshold duration.
    pub const fn hold_duration(&self) -> Duration {
        self.hold_duration
    }

    /// Update the required hold duration.
    pub fn set_hold_duration(&mut self, hold_duration: Duration) {
        self.hold_duration = hold_duration;
    }

    /// Path to the GPIO sysfs `value` attribute.
    pub fn value_path(&self) -> &Path {
        &self.value_path
    }
}

fn export_gpio(gpio_root: &Path, pin: u32) -> Result<()> {
    let pin_dir = gpio_root.join(format!("gpio{pin}"));
    if pin_dir.exists() {
        return Ok(());
    }
    let export_path = gpio_root.join("export");
    match fs::write(&export_path, pin.to_string()) {
        Ok(()) => Ok(()),
        Err(err) if is_already_exported_err(&err) => Ok(()),
        Err(source) => Err(BoardError::Io {
            path: export_path,
            source,
        }),
    }
}

fn clear_active_low_if_present(path: &Path) -> Result<()> {
    match OpenOptions::new().write(true).open(path) {
        Ok(mut file) => file.write_all(b"0").map_err(|source| BoardError::Io {
            path: path.to_path_buf(),
            source,
        }),
        Err(err) if err.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(source) => Err(BoardError::Io {
            path: path.to_path_buf(),
            source,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::TempDir;

    fn setup_mock_reset_gpio(tmp: &TempDir) -> BoardPaths {
        let sys_root = tmp.path().join("sys");
        let pin_dir = sys_root.join(format!("class/gpio/gpio{RESET_BUTTON_GPIO}"));
        fs::create_dir_all(&pin_dir).unwrap();
        fs::write(pin_dir.join("direction"), "out").unwrap();
        fs::write(pin_dir.join("active_low"), "1").unwrap();
        fs::write(pin_dir.join("value"), "1\n").unwrap();
        BoardPaths::new(tmp.path().join("proc"), sys_root, tmp.path().join("isp"))
    }

    #[test]
    fn init_sets_direction_in_clears_active_low_and_reads_polarity() {
        let tmp = TempDir::new("reset-init");
        let paths = setup_mock_reset_gpio(&tmp);
        let btn = ResetButton::init(&paths).unwrap();

        let pin_dir = paths.sys_root.join("class/gpio/gpio49");
        assert_eq!(fs::read_to_string(pin_dir.join("direction")).unwrap(), "in");
        assert_eq!(fs::read_to_string(pin_dir.join("active_low")).unwrap(), "0");
        assert_eq!(btn.hold_duration(), Duration::from_secs(5));
        assert!(!btn.is_pressed().unwrap());

        fs::write(pin_dir.join("value"), "0\n").unwrap();
        assert!(btn.is_pressed().unwrap());
    }

    #[test]
    fn hold_triggers_once_after_threshold_and_resets_on_release() {
        let tmp = TempDir::new("reset-hold");
        let paths = setup_mock_reset_gpio(&tmp);
        let val_path = paths.sys_root.join("class/gpio/gpio49/value");

        let mut btn = ResetButton::init_with_hold(&paths, Duration::from_secs(5)).unwrap();
        let t0 = Instant::now();

        // Released initially
        assert_eq!(btn.poll_at(t0).unwrap(), ResetButtonEvent::Released);

        // Short press (3s) then release must NOT trigger
        fs::write(&val_path, "0").unwrap();
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(1)).unwrap(),
            ResetButtonEvent::Holding(Duration::ZERO)
        );
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(4)).unwrap(),
            ResetButtonEvent::Holding(Duration::from_secs(3))
        );
        fs::write(&val_path, "1").unwrap();
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(5)).unwrap(),
            ResetButtonEvent::Released
        );

        // Full >= 5s continuous hold triggers exactly once
        fs::write(&val_path, "0").unwrap();
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(10)).unwrap(),
            ResetButtonEvent::Holding(Duration::ZERO)
        );
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(14)).unwrap(),
            ResetButtonEvent::Holding(Duration::from_secs(4))
        );
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(15)).unwrap(),
            ResetButtonEvent::Triggered
        );
        // Still held at +16s -> Holding (not Triggered again)
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(16)).unwrap(),
            ResetButtonEvent::Holding(Duration::from_secs(6))
        );

        // Release re-arms for future holds
        fs::write(&val_path, "1").unwrap();
        assert_eq!(
            btn.poll_at(t0 + Duration::from_secs(17)).unwrap(),
            ResetButtonEvent::Released
        );
    }

    #[test]
    fn exports_gpio49_when_dir_missing_and_rejects_bad_value() {
        let tmp = TempDir::new("reset-export");
        let sys_root = tmp.path().join("sys");
        let gpio_root = sys_root.join("class/gpio");
        fs::create_dir_all(&gpio_root).unwrap();
        let paths = BoardPaths::new(tmp.path().join("proc"), &sys_root, tmp.path().join("isp"));

        // Export writes "49" before direction fails on missing synthetic dir
        assert!(ResetButton::init(&paths).is_err());
        assert_eq!(fs::read_to_string(gpio_root.join("export")).unwrap(), "49");

        // Rejects garbage value
        let tmp2 = TempDir::new("reset-badval");
        let paths2 = setup_mock_reset_gpio(&tmp2);
        let btn = ResetButton::init(&paths2).unwrap();
        fs::write(paths2.sys_root.join("class/gpio/gpio49/value"), "2").unwrap();
        assert!(matches!(
            btn.is_pressed(),
            Err(BoardError::InvalidArgument(_))
        ));
    }
}
