//! Safe IR-cut filter latching solenoid controller (`gpio34` / `gpio35`).
//!
//! Reference: `abi-spec/09-board-peripherals.md` §4.2 (`IPC_56064M8MP`, board id `0x4c`):
//! - Day (IR-cut engaged, state `0`): `gpio34 = 0`, `gpio35 = 1`
//! - Night (IR-cut open, state `1`):  `gpio34 = 1`, `gpio35 = 0`
//! - Mandatory coil de-energize after `<= 300 ms`: `gpio34 = 0`, `gpio35 = 0`
//!
//! Safety invariants enforced by this module:
//! 1. `(1, 1)` is never written under any code path (the inactive pin is always
//!    driven low before the active pin is driven high).
//! 2. `active_low` is explicitly forced to `"0"` on both GPIOs when present in sysfs.
//! 3. `pulse_duration` defaults to `220 ms` (80 ms scheduler/sysfs margin) and is
//!    hard-capped at [`MAX_SAFE_PULSE_DURATION`] (300 ms).
//! 4. In-process concurrency is prevented by a per-`gpio_root` singleton registry and
//!    a process-wide drive `Mutex`.
//! 5. An RAII guard guarantees both pins are driven low (`0`, `0`) on normal
//!    completion, early error return, and stack unwinding (`Drop`).
//!    **Release `panic = "abort"` caveat:** when compiled with `panic = "abort"`,
//!    Rust aborts without running `Drop`. The energized window in [`IrCutController::set_state`]
//!    contains zero panicking operations; callers should still invoke
//!    [`IrCutController::deenergize_paths`] on shutdown/signal cleanup paths.

use std::fs::OpenOptions;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Duration;

use crate::{BoardError, BoardPaths, Result, is_already_exported_err, write_sysfs};

/// Process-wide serialization lock for all IR-cut GPIO writes (`gpio34`/`gpio35`).
static IRCUT_DRIVE_LOCK: Mutex<()> = Mutex::new(());

/// Active `sys_root/class/gpio` roots currently owned by a live [`IrCutController`].
static ACTIVE_GPIO_ROOTS: Mutex<Vec<PathBuf>> = Mutex::new(Vec::new());

/// IR-cut H-bridge GPIO pin A (`0x22`).
pub const IRCUT_GPIO_A: u32 = 34;
/// IR-cut H-bridge GPIO pin B (`0x23`).
pub const IRCUT_GPIO_B: u32 = 35;

/// Default solenoid energize pulse duration (`220 ms`, leaving 80 ms scheduler/sysfs
/// margin under the `300 ms` coil limit in `09-board-peripherals.md` §4.2).
pub const DEFAULT_PULSE_DURATION: Duration = Duration::from_millis(220);

/// Hard upper bound on coil energize duration to prevent solenoid overheating.
pub const MAX_SAFE_PULSE_DURATION: Duration = Duration::from_millis(300);

/// Target mechanical position of the latching IR-cut filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrCutState {
    /// Day mode (state `0`): IR-cut filter engaged (`gpio34 = 0`, `gpio35 = 1`).
    Day,
    /// Night mode (state `1`): IR-cut filter open (`gpio34 = 1`, `gpio35 = 0`).
    Night,
}

/// Safe controller for the `IPC_56064M8MP` IR-cut H-bridge GPIOs (`gpio34`/`gpio35`).
///
/// Only one controller per `sys_root/class/gpio` may be active in-process at a time,
/// and all pin transitions are serialized by a process-wide mutex. De-energizes both
/// pins on [`Drop`] as an extra safeguard (note: `Drop` does not run on `panic = "abort"`).
#[derive(Debug)]
pub struct IrCutController {
    gpio_root: PathBuf,
    gpio34_value: PathBuf,
    gpio35_value: PathBuf,
    pulse_duration: Duration,
    last_state: Option<IrCutState>,
}

impl IrCutController {
    /// Export `gpio34` and `gpio35` (if needed), force `active_low = 0` if present,
    /// set both directions to `"out"`, and immediately drive both pins low (`0`, `0`).
    pub fn init(paths: &BoardPaths) -> Result<Self> {
        Self::init_with_pulse(paths, DEFAULT_PULSE_DURATION)
    }

    /// Initialize with a custom pulse duration (`<= 300 ms`).
    ///
    /// Returns [`BoardError::InvalidArgument`] if another `IrCutController` is already
    /// active for the same `sys_root/class/gpio` path in this process.
    pub fn init_with_pulse(paths: &BoardPaths, pulse_duration: Duration) -> Result<Self> {
        validate_pulse_duration(pulse_duration)?;

        let gpio_root = paths.sys_root.join("class/gpio");
        acquire_gpio_root(&gpio_root)?;
        let mut root_guard = ActiveRootGuard::new(gpio_root.clone());

        export_gpio(&gpio_root, IRCUT_GPIO_A)?;
        export_gpio(&gpio_root, IRCUT_GPIO_B)?;

        let gpio34_dir = gpio_root.join(format!("gpio{IRCUT_GPIO_A}"));
        let gpio35_dir = gpio_root.join(format!("gpio{IRCUT_GPIO_B}"));

        // Explicitly ensure non-inverted polarity when sysfs exposes `active_low`.
        clear_active_low_if_present(&gpio34_dir.join("active_low"))?;
        clear_active_low_if_present(&gpio35_dir.join("active_low"))?;

        write_sysfs(&gpio34_dir.join("direction"), "out")?;
        write_sysfs(&gpio35_dir.join("direction"), "out")?;

        let ctrl = Self {
            gpio_root,
            gpio34_value: gpio34_dir.join("value"),
            gpio35_value: gpio35_dir.join("value"),
            pulse_duration,
            last_state: None,
        };
        ctrl.deenergize()?;
        root_guard.disarm();
        Ok(ctrl)
    }

    /// Override the energize pulse duration (must be `<= 300 ms`).
    pub fn set_pulse_duration(&mut self, pulse_duration: Duration) -> Result<()> {
        validate_pulse_duration(pulse_duration)?;
        self.pulse_duration = pulse_duration;
        Ok(())
    }

    /// Current configured pulse duration.
    pub fn pulse_duration(&self) -> Duration {
        self.pulse_duration
    }

    /// Last successfully latched state, if switched by this controller.
    pub fn last_state(&self) -> Option<IrCutState> {
        self.last_state
    }

    /// Drive the IR-cut solenoid to `state`, hold for `pulse_duration` (`<= 300 ms`),
    /// and unconditionally de-energize both pins (`0`, `0`).
    pub fn set_state(&mut self, state: IrCutState) -> Result<()> {
        self.set_state_with_wait(state, std::thread::sleep)
    }

    /// Drive both `gpio34 = 0` and `gpio35 = 0` immediately.
    ///
    /// Attempts both writes even if the first fails so neither half of the
    /// H-bridge is left energized.
    pub fn deenergize(&self) -> Result<()> {
        let _lock = IRCUT_DRIVE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        deenergize_pin_files(&self.gpio34_value, &self.gpio35_value)
    }

    /// Static emergency helper to drive `gpio34 = 0` and `gpio35 = 0` directly
    /// from shutdown/signal/panic-hook cleanup paths without owning an [`IrCutController`].
    ///
    /// Intentionally does **not** acquire `IRCUT_DRIVE_LOCK` so it is safe to call
    /// from a `std::panic::set_hook` even if the panicking thread holds the drive lock
    /// (writing `"0"` to both pins is always safe and can never produce `(1, 1)`).
    pub fn deenergize_paths(paths: &BoardPaths) -> Result<()> {
        let gpio_root = paths.sys_root.join("class/gpio");
        let g34 = gpio_root.join(format!("gpio{IRCUT_GPIO_A}/value"));
        let g35 = gpio_root.join(format!("gpio{IRCUT_GPIO_B}/value"));
        deenergize_pin_files(&g34, &g35)
    }

    /// Internal driver with injectable sleep closure for deterministic panic/timing tests.
    fn set_state_with_wait<F>(&mut self, state: IrCutState, wait: F) -> Result<()>
    where
        F: FnOnce(Duration),
    {
        let _lock = IRCUT_DRIVE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // RAII guard ensures both pins are driven low even on early `?` or unwind panic
        // (runs before `_lock` drops, keeping pin writes serialized).
        let mut guard = CoilEnergizeGuard::new(&self.gpio34_value, &self.gpio35_value);

        // Always drive the inactive pin low FIRST so `(1, 1)` can never occur transiently.
        match state {
            IrCutState::Day => {
                write_sysfs(&self.gpio34_value, "0")?;
                write_sysfs(&self.gpio35_value, "1")?;
            }
            IrCutState::Night => {
                write_sysfs(&self.gpio35_value, "0")?;
                write_sysfs(&self.gpio34_value, "1")?;
            }
        }

        wait(self.pulse_duration);

        guard.deenergize()?;
        self.last_state = Some(state);
        Ok(())
    }
}

impl Drop for IrCutController {
    fn drop(&mut self) {
        let _ = self.deenergize();
        release_gpio_root(&self.gpio_root);
    }
}

struct ActiveRootGuard {
    gpio_root: PathBuf,
    armed: bool,
}

impl ActiveRootGuard {
    fn new(gpio_root: PathBuf) -> Self {
        Self {
            gpio_root,
            armed: true,
        }
    }

    fn disarm(&mut self) {
        self.armed = false;
    }
}

impl Drop for ActiveRootGuard {
    fn drop(&mut self) {
        if self.armed {
            release_gpio_root(&self.gpio_root);
        }
    }
}

fn acquire_gpio_root(gpio_root: &Path) -> Result<()> {
    let mut active = ACTIVE_GPIO_ROOTS.lock().unwrap_or_else(|e| e.into_inner());
    if active.iter().any(|p| p == gpio_root) {
        return Err(BoardError::InvalidArgument(format!(
            "IR-cut controller already active for {}",
            gpio_root.display()
        )));
    }
    active.push(gpio_root.to_path_buf());
    Ok(())
}

fn release_gpio_root(gpio_root: &Path) {
    let mut active = ACTIVE_GPIO_ROOTS.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(idx) = active.iter().position(|p| p == gpio_root) {
        active.swap_remove(idx);
    }
}

/// Write `"0"` to an existing sysfs `active_low` file; ignore `ENOENT` when absent.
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

/// RAII guard that guarantees both IR-cut GPIO pins are driven low on exit or unwind.
struct CoilEnergizeGuard<'a> {
    gpio34_value: &'a Path,
    gpio35_value: &'a Path,
    armed: bool,
}

impl<'a> CoilEnergizeGuard<'a> {
    fn new(gpio34_value: &'a Path, gpio35_value: &'a Path) -> Self {
        Self {
            gpio34_value,
            gpio35_value,
            armed: true,
        }
    }

    fn deenergize(&mut self) -> Result<()> {
        let res = deenergize_pin_files(self.gpio34_value, self.gpio35_value);
        if res.is_ok() {
            self.armed = false;
        }
        res
    }
}

impl Drop for CoilEnergizeGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            let _ = deenergize_pin_files(self.gpio34_value, self.gpio35_value);
        }
    }
}

fn validate_pulse_duration(pulse_duration: Duration) -> Result<()> {
    if pulse_duration > MAX_SAFE_PULSE_DURATION {
        return Err(BoardError::InvalidArgument(format!(
            "IR-cut pulse duration {:?} exceeds safe maximum {:?}",
            pulse_duration, MAX_SAFE_PULSE_DURATION
        )));
    }
    Ok(())
}

fn export_gpio(gpio_root: &Path, pin: u32) -> Result<()> {
    let pin_dir = gpio_root.join(format!("gpio{pin}"));
    if pin_dir.exists() {
        return Ok(());
    }
    let export_path = gpio_root.join("export");
    match std::fs::write(&export_path, pin.to_string()) {
        Ok(()) => Ok(()),
        Err(err) if is_already_exported_err(&err) => Ok(()),
        Err(source) => Err(BoardError::Io {
            path: export_path,
            source,
        }),
    }
}

fn deenergize_pin_files(gpio34_value: &Path, gpio35_value: &Path) -> Result<()> {
    let r34 = write_sysfs(gpio34_value, "0");
    let r35 = write_sysfs(gpio35_value, "0");
    r34.and(r35)
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::panic::{AssertUnwindSafe, catch_unwind};

    use super::*;
    use crate::test_support::TempDir;

    fn setup_mock_gpio_sysfs(tmp: &TempDir) -> BoardPaths {
        let sys_root = tmp.path().join("sys");
        let gpio_root = sys_root.join("class/gpio");
        for pin in [IRCUT_GPIO_A, IRCUT_GPIO_B] {
            let dir = gpio_root.join(format!("gpio{pin}"));
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("direction"), "in").unwrap();
            fs::write(dir.join("value"), "0").unwrap();
        }
        BoardPaths::new(tmp.path().join("proc"), sys_root, tmp.path().join("isp"))
    }

    fn read_pins(paths: &BoardPaths) -> (String, String) {
        let gpio_root = paths.sys_root.join("class/gpio");
        let v34 = fs::read_to_string(gpio_root.join("gpio34/value")).unwrap();
        let v35 = fs::read_to_string(gpio_root.join("gpio35/value")).unwrap();
        (v34, v35)
    }

    #[test]
    fn init_sets_direction_out_and_deenergizes() {
        let tmp = TempDir::new("ircut-init");
        let paths = setup_mock_gpio_sysfs(&tmp);
        // Simulate pins left high before startup
        fs::write(paths.sys_root.join("class/gpio/gpio34/value"), "1").unwrap();

        let _ctrl = IrCutController::init_with_pulse(&paths, Duration::from_millis(1)).unwrap();

        assert_eq!(
            fs::read_to_string(paths.sys_root.join("class/gpio/gpio34/direction")).unwrap(),
            "out"
        );
        assert_eq!(
            fs::read_to_string(paths.sys_root.join("class/gpio/gpio35/direction")).unwrap(),
            "out"
        );
        assert_eq!(read_pins(&paths), ("0".to_owned(), "0".to_owned()));
    }

    #[test]
    fn day_and_night_polarity_and_deenergize_after_pulse() {
        let tmp = TempDir::new("ircut-switch");
        let paths = setup_mock_gpio_sysfs(&tmp);
        let mut ctrl = IrCutController::init_with_pulse(&paths, Duration::from_millis(5)).unwrap();

        // Day: gpio34=0, gpio35=1 while energized, then (0, 0) after pulse.
        ctrl.set_state_with_wait(IrCutState::Day, |dur| {
            assert_eq!(dur, Duration::from_millis(5));
            let pins = read_pins(&paths);
            assert_eq!(pins, ("0".to_owned(), "1".to_owned()));
            assert_ne!(pins, ("1".to_owned(), "1".to_owned()));
        })
        .unwrap();
        assert_eq!(read_pins(&paths), ("0".to_owned(), "0".to_owned()));
        assert_eq!(ctrl.last_state(), Some(IrCutState::Day));

        // Night: gpio34=1, gpio35=0 while energized, then (0, 0) after pulse.
        ctrl.set_state_with_wait(IrCutState::Night, |dur| {
            assert_eq!(dur, Duration::from_millis(5));
            let pins = read_pins(&paths);
            assert_eq!(pins, ("1".to_owned(), "0".to_owned()));
            assert_ne!(pins, ("1".to_owned(), "1".to_owned()));
        })
        .unwrap();
        assert_eq!(read_pins(&paths), ("0".to_owned(), "0".to_owned()));
        assert_eq!(ctrl.last_state(), Some(IrCutState::Night));
    }

    #[test]
    fn panic_during_pulse_still_deenergizes_both_pins() {
        let tmp = TempDir::new("ircut-panic");
        let paths = setup_mock_gpio_sysfs(&tmp);
        let mut ctrl = IrCutController::init_with_pulse(&paths, Duration::from_millis(1)).unwrap();

        let result = catch_unwind(AssertUnwindSafe(|| {
            let _ = ctrl.set_state_with_wait(IrCutState::Night, |_| {
                assert_eq!(read_pins(&paths), ("1".to_owned(), "0".to_owned()));
                panic!("simulated panic while coil is energized");
            });
        }));

        assert!(result.is_err());
        assert_eq!(read_pins(&paths), ("0".to_owned(), "0".to_owned()));
    }

    #[test]
    fn partial_write_error_deenergizes_via_guard() {
        let tmp = TempDir::new("ircut-err");
        let paths = setup_mock_gpio_sysfs(&tmp);
        let mut ctrl = IrCutController::init_with_pulse(&paths, Duration::from_millis(1)).unwrap();

        // Replace gpio35/value with a directory so writing gpio35 fails during Day drive,
        // while gpio34 remains writable and must end up at "0".
        let g35_val = paths.sys_root.join("class/gpio/gpio35/value");
        fs::remove_file(&g35_val).unwrap();
        fs::create_dir(&g35_val).unwrap();

        let err = ctrl.set_state_with_wait(IrCutState::Day, |_| {});
        assert!(err.is_err());
        assert_eq!(
            fs::read_to_string(paths.sys_root.join("class/gpio/gpio34/value")).unwrap(),
            "0"
        );
    }

    #[test]
    fn rejects_pulse_exceeding_300ms() {
        let tmp = TempDir::new("ircut-max-pulse");
        let paths = setup_mock_gpio_sysfs(&tmp);
        let err = IrCutController::init_with_pulse(&paths, Duration::from_millis(301));
        assert!(matches!(err, Err(BoardError::InvalidArgument(_))));
    }

    #[test]
    fn exports_when_gpio_dir_missing() {
        let tmp = TempDir::new("ircut-export");
        let sys_root = tmp.path().join("sys");
        let gpio_root = sys_root.join("class/gpio");
        fs::create_dir_all(&gpio_root).unwrap();
        // `export` file writable, but gpio34/direction won't exist after plain file write:
        // verify export itself writes "34" before failing on direction.
        let paths = BoardPaths::new(tmp.path().join("proc"), &sys_root, tmp.path().join("isp"));
        let res = IrCutController::init(&paths);
        assert!(res.is_err());
        // export_gpio wrote "34" and then "35" to export file
        let exported = fs::read_to_string(gpio_root.join("export")).unwrap();
        assert_eq!(exported, "35");
    }

    #[test]
    fn init_clears_active_low_and_rejects_duplicate_controller() {
        let tmp = TempDir::new("ircut-singleton");
        let paths = setup_mock_gpio_sysfs(&tmp);
        fs::write(paths.sys_root.join("class/gpio/gpio34/active_low"), "1").unwrap();
        fs::write(paths.sys_root.join("class/gpio/gpio35/active_low"), "1").unwrap();

        {
            let _ctrl1 =
                IrCutController::init_with_pulse(&paths, Duration::from_millis(1)).unwrap();
            assert_eq!(
                fs::read_to_string(paths.sys_root.join("class/gpio/gpio34/active_low")).unwrap(),
                "0"
            );
            assert_eq!(
                fs::read_to_string(paths.sys_root.join("class/gpio/gpio35/active_low")).unwrap(),
                "0"
            );
            assert!(DEFAULT_PULSE_DURATION < MAX_SAFE_PULSE_DURATION);

            // Second live controller for the same gpio_root is rejected
            assert!(matches!(
                IrCutController::init_with_pulse(&paths, Duration::from_millis(1)),
                Err(BoardError::InvalidArgument(_))
            ));
        }

        // After first controller drops, re-acquiring succeeds
        let _ctrl2 = IrCutController::init_with_pulse(&paths, Duration::from_millis(1)).unwrap();
    }

    #[test]
    fn deenergize_paths_does_not_deadlock_while_drive_lock_held() {
        let tmp = TempDir::new("ircut-panic-hook");
        let paths = setup_mock_gpio_sysfs(&tmp);
        let mut ctrl = IrCutController::init_with_pulse(&paths, Duration::from_millis(1)).unwrap();

        // Simulate a panic hook calling `deenergize_paths` on the same thread
        // while `set_state_with_wait` holds `IRCUT_DRIVE_LOCK`.
        ctrl.set_state_with_wait(IrCutState::Night, |_| {
            assert_eq!(read_pins(&paths), ("1".to_owned(), "0".to_owned()));
            IrCutController::deenergize_paths(&paths).unwrap();
            assert_eq!(read_pins(&paths), ("0".to_owned(), "0".to_owned()));
        })
        .unwrap();
        assert_eq!(read_pins(&paths), ("0".to_owned(), "0".to_owned()));
    }
}
