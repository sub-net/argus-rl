//! Warm-white spotlight PWM controller (`/sys/class/pwm/pwmchip0/pwmN`).
//!
//! Reference: `abi-spec/12-ptz-af-lighting.md` §5.1, §6.2:
//! - Period: `10000` ns (100 kHz, `white_light_pwm_period`)
//! - Polarity policy (`led_pwm_policy`): `0` = active-high, `1` = active-low
//!   (hardware `pwmN/polarity` stays `"normal"`)
//! - Live brightness updates while enabled require writing `"1"` to `pwmN/reload`
//! - Optional paired enable GPIO: driven `1` 30 ms AFTER `pwm/enable = 1`,
//!   driven `0` 30 ms BEFORE `pwm/enable = 0`
//! - Guaranteed off on [`Drop`]

use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::pwm::PWM_CHIP;
use crate::{BoardError, BoardPaths, Result, is_already_exported_err, write_sysfs};

/// Primary white-light spotlight PWM channel (`white_light0_pwm_ctl_pwm = 0`, `12` §5.1).
pub const DEFAULT_SPOTLIGHT_PWM_CHANNEL: u32 = 0;
/// Secondary white-light spotlight PWM channel (`white_light1_pwm_ctl_pwm = 1`, `12` §5.1).
pub const SECONDARY_SPOTLIGHT_PWM_CHANNEL: u32 = 1;
/// Default white-light PWM period in nanoseconds (100 kHz, `12` §5.1).
pub const DEFAULT_SPOTLIGHT_PWM_PERIOD_NS: u32 = 10_000;
/// Power sequencing delay for optional paired enable GPIO (`12` §5.1).
pub const SPOTLIGHT_GPIO_SEQ_DELAY: Duration = Duration::from_millis(30);

/// Software polarity policy (`led_pwm_policy`, `12` §5.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PwmPolarityPolicy {
    /// `led_pwm_policy = 0`: `duty_pct = percent`.
    ActiveHigh,
    /// `led_pwm_policy = 1`: `duty_pct = 100 - percent`.
    ActiveLow,
}

/// Snapshot of spotlight state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SpotlightStatus {
    pub enabled: bool,
    pub percent: u8,
    pub duty_ns: u32,
}

/// Configuration for [`SysfsSpotlightPwm`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpotlightConfig {
    /// PWM channel index under `/sys/class/pwm/pwmchip0/pwm<N>`.
    pub channel: u32,
    /// PWM period in nanoseconds (`0` defaults to `10000` ns = 100 kHz).
    pub period_ns: u32,
    /// Software polarity policy (`ActiveHigh` or `ActiveLow`).
    pub polarity: PwmPolarityPolicy,
    /// Hardware minimum duty ratio percentage (`0..=99`, `white_lightN_pwm_min_ratio`).
    pub min_ratio_pct: u8,
    /// Hardware maximum duty ratio percentage (`1..=100`, `white_lightN_pwm_max_ratio`).
    pub max_ratio_pct: u8,
    /// Minimum logical brightness percentage when turned on (`percent > 0`, e.g. `6`).
    pub min_percent: u8,
    /// Maximum logical brightness percentage cap (e.g. `100`, or `69`/`85` on power-capped boards).
    pub max_percent: u8,
    /// Optional paired power-enable GPIO (`white_lightN_pwm_ctl_gpio >= 0`).
    pub enable_gpio: Option<u32>,
    /// Sequencing delay around optional paired enable GPIO (default 30 ms; `ZERO` in tests).
    pub gpio_seq_delay: Duration,
}

impl Default for SpotlightConfig {
    fn default() -> Self {
        Self {
            channel: DEFAULT_SPOTLIGHT_PWM_CHANNEL,
            period_ns: DEFAULT_SPOTLIGHT_PWM_PERIOD_NS,
            polarity: PwmPolarityPolicy::ActiveHigh,
            min_ratio_pct: 0,
            max_ratio_pct: 100,
            min_percent: 0,
            max_percent: 100,
            enable_gpio: None,
            gpio_seq_delay: SPOTLIGHT_GPIO_SEQ_DELAY,
        }
    }
}

impl SpotlightConfig {
    fn effective_period_ns(&self) -> u32 {
        if self.period_ns == 0 {
            DEFAULT_SPOTLIGHT_PWM_PERIOD_NS
        } else {
            self.period_ns
        }
    }

    fn validate(&self) -> Result<()> {
        if self.min_ratio_pct >= 100 {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight min_ratio_pct {} must be < 100",
                self.min_ratio_pct
            )));
        }
        if self.max_ratio_pct == 0 || self.max_ratio_pct > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight max_ratio_pct {} out of range 1..=100",
                self.max_ratio_pct
            )));
        }
        if self.min_ratio_pct >= self.max_ratio_pct {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight min_ratio_pct {} must be < max_ratio_pct {}",
                self.min_ratio_pct, self.max_ratio_pct
            )));
        }
        if self.max_percent == 0 || self.max_percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight max_percent {} out of range 1..=100",
                self.max_percent
            )));
        }
        if self.min_percent > self.max_percent {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight min_percent {} exceeds max_percent {}",
                self.min_percent, self.max_percent
            )));
        }
        Ok(())
    }

    /// Map a logical brightness percentage (`1..=100`) to hardware `duty_cycle` in ns (`12` §5.1).
    ///
    /// Enforces `min_percent` floor, `max_percent` cap, `polarity`, and `[min_ratio..=max_ratio]`.
    pub fn compute_duty_ns(&self, percent: u8) -> Result<(u8, u32)> {
        if percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight percent {percent} exceeds 100"
            )));
        }
        if percent == 0 {
            return Ok((0, 0));
        }
        let clamped_pct = percent.clamp(self.min_percent, self.max_percent);
        let eff_pct = match self.polarity {
            PwmPolarityPolicy::ActiveHigh => u32::from(clamped_pct),
            PwmPolarityPolicy::ActiveLow => u32::from(100 - clamped_pct),
        };
        let period = self.effective_period_ns();
        let min_ns = (u32::from(self.min_ratio_pct) * period) / 100;
        let max_ns = (u32::from(self.max_ratio_pct) * period) / 100;
        let duty_ns = (eff_pct * (max_ns - min_ns)) / 100 + min_ns;
        Ok((clamped_pct, duty_ns))
    }
}

/// Hardware-agnostic white-light spotlight trait (`12-ptz-af-lighting.md` §6.2).
pub trait SpotlightPwm {
    fn set_percent(&mut self, percent: u8) -> Result<()>;
    fn off(&mut self) -> Result<()>;
    fn status(&self) -> SpotlightStatus;
}

/// Sysfs white-light spotlight PWM driver (`/sys/class/pwm/pwmchip0/pwmN`).
///
/// Guarantees the spotlight is turned off on [`Drop`].
#[derive(Debug)]
pub struct SysfsSpotlightPwm {
    config: SpotlightConfig,
    period_path: PathBuf,
    duty_path: PathBuf,
    enable_path: PathBuf,
    reload_path: PathBuf,
    gpio_value_path: Option<PathBuf>,
    sleep: fn(Duration),
    status: SpotlightStatus,
}

impl SysfsSpotlightPwm {
    /// Export the configured PWM channel (and optional enable GPIO), configure
    /// `period`, and leave the spotlight safely off.
    pub fn init(paths: &BoardPaths, config: SpotlightConfig) -> Result<Self> {
        Self::init_with_sleeper(paths, config, std::thread::sleep)
    }

    pub fn init_with_sleeper(
        paths: &BoardPaths,
        config: SpotlightConfig,
        sleep: fn(Duration),
    ) -> Result<Self> {
        config.validate()?;
        let chip_dir = paths.sys_root.join("class/pwm").join(PWM_CHIP);
        export_pwm(&chip_dir, config.channel)?;

        let pwm_dir = chip_dir.join(format!("pwm{}", config.channel));
        let gpio_value_path = if let Some(pin) = config.enable_gpio {
            let gpio_root = paths.sys_root.join("class/gpio");
            export_gpio(&gpio_root, pin)?;
            let gpio_dir = gpio_root.join(format!("gpio{pin}"));
            write_sysfs(&gpio_dir.join("direction"), "out")?;
            Some(gpio_dir.join("value"))
        } else {
            None
        };

        let mut light = Self {
            period_path: pwm_dir.join("period"),
            duty_path: pwm_dir.join("duty_cycle"),
            enable_path: pwm_dir.join("enable"),
            reload_path: pwm_dir.join("reload"),
            gpio_value_path,
            sleep,
            status: SpotlightStatus::default(),
            config,
        };

        write_sysfs(
            &light.period_path,
            &light.config.effective_period_ns().to_string(),
        )?;
        light.off()?;
        Ok(light)
    }

    pub fn config(&self) -> &SpotlightConfig {
        &self.config
    }
}

impl SpotlightPwm for SysfsSpotlightPwm {
    fn set_percent(&mut self, percent: u8) -> Result<()> {
        if percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight percent {percent} exceeds 100"
            )));
        }
        if percent == 0 {
            return self.off();
        }
        let (effective_pct, duty_ns) = self.config.compute_duty_ns(percent)?;
        write_sysfs(&self.duty_path, &duty_ns.to_string())?;
        if self.status.enabled {
            write_sysfs(&self.reload_path, "1")?;
        } else {
            write_sysfs(&self.enable_path, "1")?;
            if let Some(gpio_val) = &self.gpio_value_path {
                if !self.config.gpio_seq_delay.is_zero() {
                    (self.sleep)(self.config.gpio_seq_delay);
                }
                write_sysfs(gpio_val, "1")?;
            }
        }
        self.status = SpotlightStatus {
            enabled: true,
            percent: effective_pct,
            duty_ns,
        };
        Ok(())
    }

    fn off(&mut self) -> Result<()> {
        let mut r_gpio = Ok(());
        if let Some(gpio_val) = &self.gpio_value_path {
            r_gpio = write_sysfs(gpio_val, "0");
            if !self.config.gpio_seq_delay.is_zero() {
                (self.sleep)(self.config.gpio_seq_delay);
            }
        }
        let off_duty = match self.config.polarity {
            PwmPolarityPolicy::ActiveHigh => 0,
            PwmPolarityPolicy::ActiveLow => self.config.effective_period_ns(),
        };
        let r_duty = write_sysfs(&self.duty_path, &off_duty.to_string());
        let r_en = write_sysfs(&self.enable_path, "0");
        if r_gpio.is_ok() && r_duty.is_ok() && r_en.is_ok() {
            self.status = SpotlightStatus {
                enabled: false,
                percent: 0,
                duty_ns: off_duty,
            };
        }
        r_gpio.and(r_duty).and(r_en)
    }

    fn status(&self) -> SpotlightStatus {
        self.status
    }
}

impl Drop for SysfsSpotlightPwm {
    fn drop(&mut self) {
        let _ = self.off();
    }
}

/// Deterministic in-memory mock implementing [`SpotlightPwm`].
#[derive(Debug, Clone)]
pub struct MockSpotlight {
    config: SpotlightConfig,
    status: SpotlightStatus,
}

impl Default for MockSpotlight {
    fn default() -> Self {
        Self::new(SpotlightConfig::default())
    }
}

impl MockSpotlight {
    pub fn new(config: SpotlightConfig) -> Self {
        Self {
            config,
            status: SpotlightStatus::default(),
        }
    }
}

impl SpotlightPwm for MockSpotlight {
    fn set_percent(&mut self, percent: u8) -> Result<()> {
        if percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "spotlight percent {percent} exceeds 100"
            )));
        }
        if percent == 0 {
            return self.off();
        }
        let (effective_pct, duty_ns) = self.config.compute_duty_ns(percent)?;
        self.status = SpotlightStatus {
            enabled: true,
            percent: effective_pct,
            duty_ns,
        };
        Ok(())
    }

    fn off(&mut self) -> Result<()> {
        self.status = SpotlightStatus::default();
        Ok(())
    }

    fn status(&self) -> SpotlightStatus {
        self.status
    }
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

#[cfg(test)]
mod tests {
    use std::fs;

    use super::*;
    use crate::test_support::TempDir;

    fn setup_mock_spotlight(tmp: &TempDir, channel: u32, gpio: Option<u32>) -> BoardPaths {
        let sys_root = tmp.path().join("sys");
        let pwm_dir = sys_root
            .join("class/pwm")
            .join(PWM_CHIP)
            .join(format!("pwm{channel}"));
        fs::create_dir_all(&pwm_dir).unwrap();
        for attr in ["period", "duty_cycle", "enable", "reload"] {
            fs::write(pwm_dir.join(attr), "0").unwrap();
        }
        if let Some(pin) = gpio {
            let gpio_dir = sys_root.join("class/gpio").join(format!("gpio{pin}"));
            fs::create_dir_all(&gpio_dir).unwrap();
            fs::write(gpio_dir.join("direction"), "in").unwrap();
            fs::write(gpio_dir.join("value"), "0").unwrap();
        }
        BoardPaths::new(tmp.path().join("proc"), sys_root, tmp.path().join("isp"))
    }

    fn read_pwm(paths: &BoardPaths, channel: u32, attr: &str) -> String {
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
    fn duty_math_handles_polarity_floor_cap_and_ratios() {
        let cfg = SpotlightConfig {
            min_percent: 6,
            max_percent: 85,
            ..SpotlightConfig::default()
        };
        assert_eq!(cfg.compute_duty_ns(1).unwrap(), (6, 600));
        assert_eq!(cfg.compute_duty_ns(50).unwrap(), (50, 5000));
        assert_eq!(cfg.compute_duty_ns(100).unwrap(), (85, 8500));
        assert!(cfg.compute_duty_ns(101).is_err());

        let inv = SpotlightConfig {
            polarity: PwmPolarityPolicy::ActiveLow,
            min_ratio_pct: 10,
            max_ratio_pct: 90,
            ..SpotlightConfig::default()
        };
        // 100% logical -> eff=0 -> min_ns = 1000
        assert_eq!(inv.compute_duty_ns(100).unwrap(), (100, 1000));
        // 25% logical -> eff=75 -> 1000 + (75 * 8000)/100 = 7000
        assert_eq!(inv.compute_duty_ns(25).unwrap(), (25, 7000));
    }

    #[test]
    fn sysfs_spotlight_lifecycle_reload_gpio_and_drop_off() {
        let tmp = TempDir::new("spotlight");
        let paths = setup_mock_spotlight(&tmp, 0, Some(39));
        let cfg = SpotlightConfig {
            channel: 0,
            min_percent: 6,
            max_percent: 85,
            enable_gpio: Some(39),
            gpio_seq_delay: Duration::ZERO,
            ..SpotlightConfig::default()
        };

        {
            let mut light = SysfsSpotlightPwm::init_with_sleeper(&paths, cfg, |_| {}).unwrap();
            assert_eq!(read_pwm(&paths, 0, "period"), "10000");
            assert_eq!(read_pwm(&paths, 0, "enable"), "0");
            assert_eq!(
                fs::read_to_string(paths.sys_root.join("class/gpio/gpio39/direction")).unwrap(),
                "out"
            );
            assert_eq!(
                fs::read_to_string(paths.sys_root.join("class/gpio/gpio39/value")).unwrap(),
                "0"
            );

            // Initial turn-on enables PWM without reload and drives paired GPIO high
            light.set_percent(50).unwrap();
            assert_eq!(
                light.status(),
                SpotlightStatus {
                    enabled: true,
                    percent: 50,
                    duty_ns: 5000
                }
            );
            assert_eq!(read_pwm(&paths, 0, "duty_cycle"), "5000");
            assert_eq!(read_pwm(&paths, 0, "enable"), "1");
            assert_eq!(read_pwm(&paths, 0, "reload"), "0");
            assert_eq!(
                fs::read_to_string(paths.sys_root.join("class/gpio/gpio39/value")).unwrap(),
                "1"
            );

            // Live update writes reload=1 and enforces max_percent=85 cap
            light.set_percent(100).unwrap();
            assert_eq!(
                light.status(),
                SpotlightStatus {
                    enabled: true,
                    percent: 85,
                    duty_ns: 8500
                }
            );
            assert_eq!(read_pwm(&paths, 0, "duty_cycle"), "8500");
            assert_eq!(read_pwm(&paths, 0, "reload"), "1");
        }

        // Drop guarantees spotlight OFF and paired GPIO LOW
        assert_eq!(read_pwm(&paths, 0, "duty_cycle"), "0");
        assert_eq!(read_pwm(&paths, 0, "enable"), "0");
        assert_eq!(
            fs::read_to_string(paths.sys_root.join("class/gpio/gpio39/value")).unwrap(),
            "0"
        );
    }

    #[test]
    fn mock_spotlight_enforces_bounds_and_off() {
        let mut mock = MockSpotlight::new(SpotlightConfig {
            min_percent: 10,
            max_percent: 80,
            ..SpotlightConfig::default()
        });
        assert!(mock.set_percent(101).is_err());
        mock.set_percent(5).unwrap();
        assert_eq!(
            mock.status(),
            SpotlightStatus {
                enabled: true,
                percent: 10,
                duty_ns: 1000
            }
        );
        mock.set_percent(95).unwrap();
        assert_eq!(
            mock.status(),
            SpotlightStatus {
                enabled: true,
                percent: 80,
                duty_ns: 8000
            }
        );
        mock.off().unwrap();
        assert!(!mock.status().enabled);
    }
}
