//! IR illuminator LED PWM (`pwmchip0/pwm1`) and boot-time `pwm5` helpers.
//!
//! Reference: `abi-spec/09-board-peripherals.md` §4.1, §4.3.

use std::path::{Path, PathBuf};

use crate::{BoardError, BoardPaths, Result, is_already_exported_err, write_sysfs};

/// PWM sysfs chip name on `IPC_56064M8MP`.
pub const PWM_CHIP: &str = "pwmchip0";

/// IR illuminator LED PWM channel (`led0_pwm_ctl_pwm = 1`).
pub const IR_LED_PWM_CHANNEL: u32 = 1;
/// IR illuminator PWM period in nanoseconds (100 kHz).
pub const IR_LED_PWM_PERIOD_NS: u32 = 10_000;

/// Boot-time PWM5 channel configured by `start_app` (`09-board-peripherals.md` §4.1).
///
/// Generates a 10 MHz, 50% duty-cycle reference clock (`period = 100 ns`, `duty = 50 ns`)
/// for the Relmon MS32006 PTZ stepping-motor driver on PTZ sibling models sharing board ID
/// `0x4c`. Unused on fixed-bullet RLC-820A (`support_ptz = 0`).
pub const BOOT_PWM5_CHANNEL: u32 = 5;
/// Boot-time PWM5 period (`09-board-peripherals.md` §4.1).
pub const BOOT_PWM5_PERIOD_NS: u32 = 100;
/// Boot-time PWM5 duty cycle (`09-board-peripherals.md` §4.1).
pub const BOOT_PWM5_DUTY_NS: u32 = 50;

/// Controller for the IR illuminator LEDs on `/sys/class/pwm/pwmchip0/pwm1`.
///
/// Turns the IR LEDs off (`duty_cycle = 0`, `enable = 0`) on [`Drop`].
#[derive(Debug)]
pub struct IrLedPwm {
    period_path: PathBuf,
    duty_path: PathBuf,
    enable_path: PathBuf,
    reload_path: PathBuf,
    duty_ns: u32,
    enabled: bool,
}

impl IrLedPwm {
    /// Export `pwm1` (if not already exported), set `period = 10000` ns,
    /// and leave the illuminator turned off (`duty_cycle = 0`, `enable = 0`).
    pub fn init(paths: &BoardPaths) -> Result<Self> {
        let chip_dir = paths.sys_root.join("class/pwm").join(PWM_CHIP);
        export_pwm(&chip_dir, IR_LED_PWM_CHANNEL)?;

        let pwm_dir = chip_dir.join(format!("pwm{IR_LED_PWM_CHANNEL}"));
        let mut pwm = Self {
            period_path: pwm_dir.join("period"),
            duty_path: pwm_dir.join("duty_cycle"),
            enable_path: pwm_dir.join("enable"),
            reload_path: pwm_dir.join("reload"),
            duty_ns: 0,
            enabled: false,
        };

        write_sysfs(&pwm.period_path, &IR_LED_PWM_PERIOD_NS.to_string())?;
        pwm.off()?;
        Ok(pwm)
    }

    /// Set IR LED duty cycle in nanoseconds (`0..=10000`, active-high normal polarity,
    /// `led_pwm_policy = 0`: `0` = off, `10000` = 100% brightness).
    ///
    /// - `0` turns the LEDs off (`duty_cycle = 0`, `enable = 0`).
    /// - `1..=10000` writes `duty_cycle`; on initial turn-on (`enable: 0 -> 1`),
    ///   `reload` is not required (hardware latches on `PWM_EN`). On live duty updates
    ///   while already enabled (`enable == 1`), writes `"1"` to `reload` (`09` §4.3).
    pub fn set_duty_ns(&mut self, duty_ns: u32) -> Result<()> {
        if duty_ns > IR_LED_PWM_PERIOD_NS {
            return Err(BoardError::InvalidArgument(format!(
                "IR PWM duty_ns {duty_ns} exceeds period {IR_LED_PWM_PERIOD_NS}"
            )));
        }
        if duty_ns == 0 {
            return self.off();
        }

        write_sysfs(&self.duty_path, &duty_ns.to_string())?;
        if self.enabled {
            write_sysfs(&self.reload_path, "1")?;
        } else {
            write_sysfs(&self.enable_path, "1")?;
            self.enabled = true;
        }
        self.duty_ns = duty_ns;
        Ok(())
    }

    /// Set IR LED brightness as an integer percentage (`0..=100`).
    pub fn set_brightness_percent(&mut self, percent: u8) -> Result<()> {
        if percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "IR brightness percent {percent} exceeds 100"
            )));
        }
        self.set_duty_ns(u32::from(percent) * (IR_LED_PWM_PERIOD_NS / 100))
    }

    /// Turn off the IR illuminator (`duty_cycle = 0`, `enable = 0`).
    pub fn off(&mut self) -> Result<()> {
        let r_duty = write_sysfs(&self.duty_path, "0");
        let r_en = write_sysfs(&self.enable_path, "0");
        if r_duty.is_ok() && r_en.is_ok() {
            self.duty_ns = 0;
            self.enabled = false;
        }
        r_duty.and(r_en)
    }

    /// Current configured duty cycle in nanoseconds.
    pub fn duty_ns(&self) -> u32 {
        self.duty_ns
    }

    /// Whether PWM output is currently enabled.
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }
}

impl Drop for IrLedPwm {
    fn drop(&mut self) {
        let _ = self.off();
    }
}

/// Apply boot-time `pwm5` initialization from `/etc/init.d/start_app`
/// (`09-board-peripherals.md` §4.1: `period = 100`, `duty_cycle = 50`, `enable = 1`).
pub fn init_boot_pwm5(paths: &BoardPaths) -> Result<()> {
    let chip_dir = paths.sys_root.join("class/pwm").join(PWM_CHIP);
    export_pwm(&chip_dir, BOOT_PWM5_CHANNEL)?;

    let pwm_dir = chip_dir.join(format!("pwm{BOOT_PWM5_CHANNEL}"));
    write_sysfs(&pwm_dir.join("period"), &BOOT_PWM5_PERIOD_NS.to_string())?;
    write_sysfs(&pwm_dir.join("duty_cycle"), &BOOT_PWM5_DUTY_NS.to_string())?;
    write_sysfs(&pwm_dir.join("enable"), "1")?;
    Ok(())
}

fn export_pwm(chip_dir: &Path, channel: u32) -> Result<()> {
    let ch_dir = chip_dir.join(format!("pwm{channel}"));
    if ch_dir.exists() {
        return Ok(());
    }
    let export_path = chip_dir.join("export");
    match std::fs::write(&export_path, channel.to_string()) {
        Ok(()) => Ok(()),
        Err(err) if is_already_exported_err(&err) => Ok(()),
        Err(source) => Err(BoardError::Io {
            path: export_path,
            source,
        }),
    }
}

#[cfg(test)]
mod tests {
    use std::fs;

    use super::*;
    use crate::test_support::TempDir;

    fn setup_mock_pwm(tmp: &TempDir, channel: u32) -> BoardPaths {
        let sys_root = tmp.path().join("sys");
        let pwm_dir = sys_root
            .join("class/pwm")
            .join(PWM_CHIP)
            .join(format!("pwm{channel}"));
        fs::create_dir_all(&pwm_dir).unwrap();
        for attr in ["period", "duty_cycle", "enable", "reload"] {
            fs::write(pwm_dir.join(attr), "0").unwrap();
        }
        BoardPaths::new(tmp.path().join("proc"), sys_root, tmp.path().join("isp"))
    }

    fn read_attr(paths: &BoardPaths, channel: u32, attr: &str) -> String {
        fs::read_to_string(
            paths
                .sys_root
                .join("class/pwm")
                .join(PWM_CHIP)
                .join(format!("pwm{channel}"))
                .join(attr),
        )
        .unwrap()
    }

    #[test]
    fn pwm1_init_enable_live_reload_off_and_drop() {
        let tmp = TempDir::new("pwm1-lifecycle");
        let paths = setup_mock_pwm(&tmp, IR_LED_PWM_CHANNEL);

        {
            let mut pwm = IrLedPwm::init(&paths).unwrap();
            assert_eq!(read_attr(&paths, 1, "period"), "10000");
            assert_eq!(read_attr(&paths, 1, "duty_cycle"), "0");
            assert_eq!(read_attr(&paths, 1, "enable"), "0");
            assert_eq!(read_attr(&paths, 1, "reload"), "0");
            assert!(!pwm.is_enabled());

            // Initial turn-on enables PWM without needing reload
            pwm.set_brightness_percent(50).unwrap();
            assert_eq!(pwm.duty_ns(), 5000);
            assert!(pwm.is_enabled());
            assert_eq!(read_attr(&paths, 1, "duty_cycle"), "5000");
            assert_eq!(read_attr(&paths, 1, "enable"), "1");
            assert_eq!(read_attr(&paths, 1, "reload"), "0");

            // Live duty update while already enabled writes "1" to reload
            pwm.set_duty_ns(8500).unwrap();
            assert_eq!(pwm.duty_ns(), 8500);
            assert_eq!(read_attr(&paths, 1, "duty_cycle"), "8500");
            assert_eq!(read_attr(&paths, 1, "reload"), "1");

            // Setting 0 turns off cleanly
            pwm.set_duty_ns(0).unwrap();
            assert!(!pwm.is_enabled());
            assert_eq!(pwm.duty_ns(), 0);
            assert_eq!(read_attr(&paths, 1, "duty_cycle"), "0");
            assert_eq!(read_attr(&paths, 1, "enable"), "0");

            // Re-enable before Drop to verify Drop turns IR LEDs off
            pwm.set_brightness_percent(100).unwrap();
            assert_eq!(read_attr(&paths, 1, "duty_cycle"), "10000");
            assert_eq!(read_attr(&paths, 1, "enable"), "1");
        }

        // After Drop: guaranteed off
        assert_eq!(read_attr(&paths, 1, "duty_cycle"), "0");
        assert_eq!(read_attr(&paths, 1, "enable"), "0");
    }

    #[test]
    fn pwm1_rejects_out_of_range_values() {
        let tmp = TempDir::new("pwm1-bounds");
        let paths = setup_mock_pwm(&tmp, IR_LED_PWM_CHANNEL);
        let mut pwm = IrLedPwm::init(&paths).unwrap();

        assert!(matches!(
            pwm.set_duty_ns(10_001),
            Err(BoardError::InvalidArgument(_))
        ));
        assert!(matches!(
            pwm.set_brightness_percent(101),
            Err(BoardError::InvalidArgument(_))
        ));
        assert!(!pwm.is_enabled());
    }

    #[test]
    fn boot_pwm5_configures_expected_values() {
        let tmp = TempDir::new("pwm5-boot");
        let paths = setup_mock_pwm(&tmp, BOOT_PWM5_CHANNEL);
        init_boot_pwm5(&paths).unwrap();

        assert_eq!(read_attr(&paths, 5, "period"), "100");
        assert_eq!(read_attr(&paths, 5, "duty_cycle"), "50");
        assert_eq!(read_attr(&paths, 5, "enable"), "1");
    }
}
