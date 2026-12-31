//! Day/Night CDS state machine and hardware transition sequencer.
//!
//! Reference: `abi-spec/09-board-peripherals.md` §3.4 (`IPC_56064M8MP`, `bw_to_c_seq = 1`):
//!
//! - **Day (Color) → Night (B&W):**
//!   1. Reload Night ISP profile + `IQT_ITEM_NIGHT_MODE = 1` + `IQT_ITEM_SATURATION_LV = 0`.
//!   2. Switch IR-cut solenoid to `IrCutState::Night` (auto de-energizes after `<= 300 ms`).
//!   3. Wait `c_to_bw_delay` (`300 ms`).
//!   4. Enable IR LEDs on PWM1 (`led_percent`).
//!
//! - **Night (B&W) → Day (Color):**
//!   1. Turn IR LEDs off (`duty_cycle = 0`, `enable = 0`).
//!   2. Wait `bw_to_c_delay` (`50 ms`).
//!   3. Switch IR-cut solenoid to `IrCutState::Day` (auto de-energizes after `<= 300 ms`).
//!   4. Reload Day ISP profile + `IQT_ITEM_NIGHT_MODE = 0` + `IQT_ITEM_SATURATION_LV = 100`.

use std::path::Path;
use std::str::FromStr;
use std::time::Duration;

use crate::adc::{AdcReader, SAR_ADC_BW2COLOR_THRESHOLD, SAR_ADC_COLOR2BW_THRESHOLD, SarAdc};
use crate::ircut::{IrCutController, IrCutState};
use crate::isp::{
    BW_TO_C_DELAY_MS, C_TO_BW_DELAY_MS, DEFAULT_SATURATION_LV, IspControl, IspDevice,
    MockIspControl,
};
use crate::pwm::IrLedPwm;
use crate::sensor::{IspMode, IspProfile, SensorInfo, resolve_isp_profile};
use crate::{BoardError, BoardPaths, Result};

/// Default ISP-LV Day threshold (LV units, level 5 in `09-board-peripherals.md` §3.4B).
pub const DEFAULT_LV_DAY_THRESHOLD: f64 = 5.0;

/// Default ISP-LV Night threshold (LV units, level 5 in `09-board-peripherals.md` §3.4B).
pub const DEFAULT_LV_NIGHT_THRESHOLD: f64 = 0.5;

/// Default consecutive CDS readings required before switching in `Auto` mode.
pub const DEFAULT_DEBOUNCE_SAMPLES: u32 = 3;

/// Default post-transition settle polls for the IR self-blinding guard (`09` §3.4B).
pub const DEFAULT_IR_SETTLE_POLLS: u32 = 10;

/// User-selected IR / day-night operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrMode {
    Auto,
    Day,
    Night,
}

impl IrMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Day => "day",
            Self::Night => "night",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim() {
            "auto" => Some(Self::Auto),
            "day" => Some(Self::Day),
            "night" => Some(Self::Night),
            _ => None,
        }
    }
}

impl FromStr for IrMode {
    type Err = BoardError;

    fn from_str(s: &str) -> Result<Self> {
        Self::parse(s).ok_or_else(|| {
            BoardError::InvalidArgument(format!(
                "invalid ir mode {s:?} (expected auto, day, or night)"
            ))
        })
    }
}

/// Active physical day/night state of the camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrState {
    Day,
    Night,
}

impl IrState {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Day => "day",
            Self::Night => "night",
        }
    }

    /// Numeric state matching `09` §4.2 (`0` = Day, `1` = Night) for Prometheus metrics.
    pub const fn as_metric_u8(self) -> u8 {
        match self {
            Self::Day => 0,
            Self::Night => 1,
        }
    }
}

/// Snapshot of the controller's current state for `/healthz`, `/metrics`, and `/api/v1/ir`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DayNightStatus {
    pub mode: IrMode,
    pub state: IrState,
    pub led_percent: u8,
    pub led_duty_ns: u32,
}

/// Abstract IR-cut driver for [`DayNightController`] (implemented by [`IrCutController`]).
pub trait IrCutDriver {
    fn set_state(&mut self, state: IrCutState) -> Result<()>;
    fn deenergize(&self) -> Result<()>;
}

impl IrCutDriver for IrCutController {
    fn set_state(&mut self, state: IrCutState) -> Result<()> {
        IrCutController::set_state(self, state)
    }

    fn deenergize(&self) -> Result<()> {
        IrCutController::deenergize(self)
    }
}

/// Abstract IR LED PWM driver for [`DayNightController`] (implemented by [`IrLedPwm`]).
pub trait IrLedDriver {
    fn set_brightness_percent(&mut self, percent: u8) -> Result<()>;
    fn off(&mut self) -> Result<()>;
    fn duty_ns(&self) -> u32;
}

impl IrLedDriver for IrLedPwm {
    fn set_brightness_percent(&mut self, percent: u8) -> Result<()> {
        IrLedPwm::set_brightness_percent(self, percent)
    }

    fn off(&mut self) -> Result<()> {
        IrLedPwm::off(self)
    }

    fn duty_ns(&self) -> u32 {
        IrLedPwm::duty_ns(self)
    }
}

/// Configuration for [`DayNightController`].
#[derive(Debug, Clone, PartialEq)]
pub struct DayNightConfig {
    pub isp_id: u32,
    pub day_profile: IspProfile,
    pub night_profile: IspProfile,
    pub initial_mode: IrMode,
    pub led_percent: u8,
    pub day_saturation: u32,
    pub adc_color2bw_threshold: u32,
    pub adc_bw2color_threshold: u32,
    pub lv_day_threshold: f64,
    pub lv_night_threshold: f64,
    pub debounce_samples: u32,
    pub ir_settle_polls: u32,
    pub c_to_bw_delay: Duration,
    pub bw_to_c_delay: Duration,
}

impl DayNightConfig {
    /// Build default `IPC_56064M8MP` config for a detected sensor.
    pub fn for_sensor(sensor: &SensorInfo, cfg_dir: &Path, dtb_path: &Path) -> Self {
        Self {
            isp_id: 0,
            day_profile: resolve_isp_profile(sensor, IspMode::Day, cfg_dir, dtb_path),
            night_profile: resolve_isp_profile(sensor, IspMode::Night, cfg_dir, dtb_path),
            initial_mode: IrMode::Auto,
            led_percent: 100,
            day_saturation: DEFAULT_SATURATION_LV,
            adc_color2bw_threshold: SAR_ADC_COLOR2BW_THRESHOLD,
            adc_bw2color_threshold: SAR_ADC_BW2COLOR_THRESHOLD,
            lv_day_threshold: DEFAULT_LV_DAY_THRESHOLD,
            lv_night_threshold: DEFAULT_LV_NIGHT_THRESHOLD,
            debounce_samples: DEFAULT_DEBOUNCE_SAMPLES,
            ir_settle_polls: DEFAULT_IR_SETTLE_POLLS,
            c_to_bw_delay: Duration::from_millis(C_TO_BW_DELAY_MS),
            bw_to_c_delay: Duration::from_millis(BW_TO_C_DELAY_MS),
        }
    }

    /// Zero out transition sleep delays (for deterministic host tests / `--dry-run-mock`).
    pub fn with_fast_delays(mut self) -> Self {
        self.c_to_bw_delay = Duration::ZERO;
        self.bw_to_c_delay = Duration::ZERO;
        self
    }

    fn validate(&self) -> Result<()> {
        if self.led_percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "IR LED percent {} exceeds 100",
                self.led_percent
            )));
        }
        if self.day_saturation > 200 {
            return Err(BoardError::InvalidArgument(format!(
                "day saturation {} exceeds 200",
                self.day_saturation
            )));
        }
        if self.debounce_samples == 0 {
            return Err(BoardError::InvalidArgument(
                "debounce_samples must be >= 1".to_owned(),
            ));
        }
        if !matches!(
            self.lv_day_threshold.partial_cmp(&self.lv_night_threshold),
            Some(std::cmp::Ordering::Greater)
        ) {
            return Err(BoardError::InvalidArgument(format!(
                "lv_day_threshold ({}) must exceed lv_night_threshold ({})",
                self.lv_day_threshold, self.lv_night_threshold
            )));
        }
        Ok(())
    }
}

/// Live hardware day/night controller (`IspDevice` + sysfs GPIO/PWM + optional `SarAdc`).
pub type LiveDayNightController =
    DayNightController<IspDevice, IrCutController, IrLedPwm, Option<SarAdc>>;

/// Host/mock-ISP controller driving real sysfs tempdirs (`MockIspControl` + sysfs GPIO/PWM + optional `SarAdc`).
pub type MockIspDayNightController =
    DayNightController<MockIspControl, IrCutController, IrLedPwm, Option<SarAdc>>;

/// Day/night CDS state machine and hardware sequencer.
///
/// Guarantees IR LEDs are off and IR-cut coils are de-energized on [`shutdown`](Self::shutdown)
/// and on [`Drop`].
pub struct DayNightController<I, C, L, A>
where
    I: IspControl,
    C: IrCutDriver,
    L: IrLedDriver,
    A: AdcReader,
{
    config: DayNightConfig,
    isp: I,
    ircut: C,
    ir_led: L,
    adc: A,
    sleep: fn(Duration),
    mode: IrMode,
    state: IrState,
    initialized: bool,
    debounce_target: Option<IrState>,
    debounce_count: u32,
    ir_settle_remaining: u32,
    ir_exclusion_band: Option<(f64, f64)>,
}

impl LiveDayNightController {
    /// Open live board peripherals under `paths`, initialize IR-cut/PWM/ISP (and
    /// optional SAR-ADC with graceful fallback to ISP-LV CDS), and apply the initial mode.
    pub fn open(paths: &BoardPaths, config: DayNightConfig) -> Result<Self> {
        let isp = IspDevice::open(paths)?;
        let ircut = IrCutController::init(paths)?;
        let ir_led = IrLedPwm::init(paths)?;
        let adc = SarAdc::try_init(paths);
        let mut ctrl = Self::new(config, isp, ircut, ir_led, adc)?;
        ctrl.apply_initial()?;
        Ok(ctrl)
    }
}

impl MockIspDayNightController {
    /// Open sysfs peripherals under a tempdir `paths` with an injectable [`MockIspControl`]
    /// and short `ircut_pulse` (ideal for `--dry-run-mock` and host E2E tests).
    pub fn open_with_mock_isp(
        paths: &BoardPaths,
        config: DayNightConfig,
        isp: MockIspControl,
        ircut_pulse: Duration,
    ) -> Result<Self> {
        let ircut = IrCutController::init_with_pulse(paths, ircut_pulse)?;
        let ir_led = IrLedPwm::init(paths)?;
        let adc = SarAdc::try_init(paths);
        let mut ctrl = Self::new(config, isp, ircut, ir_led, adc)?;
        ctrl.apply_initial()?;
        Ok(ctrl)
    }
}

impl<I, C, L, A> DayNightController<I, C, L, A>
where
    I: IspControl,
    C: IrCutDriver,
    L: IrLedDriver,
    A: AdcReader,
{
    /// Construct a controller with the standard `std::thread::sleep` waiter.
    pub fn new(config: DayNightConfig, isp: I, ircut: C, ir_led: L, adc: A) -> Result<Self> {
        Self::with_sleeper(config, isp, ircut, ir_led, adc, std::thread::sleep)
    }

    /// Construct a controller with a custom `sleep` function (for deterministic tests).
    pub fn with_sleeper(
        config: DayNightConfig,
        isp: I,
        ircut: C,
        ir_led: L,
        adc: A,
        sleep: fn(Duration),
    ) -> Result<Self> {
        config.validate()?;
        let mode = config.initial_mode;
        let initial_state = match mode {
            IrMode::Night => IrState::Night,
            IrMode::Day | IrMode::Auto => IrState::Day,
        };
        Ok(Self {
            config,
            isp,
            ircut,
            ir_led,
            adc,
            sleep,
            mode,
            state: initial_state,
            initialized: false,
            debounce_target: None,
            debounce_count: 0,
            ir_settle_remaining: 0,
            ir_exclusion_band: None,
        })
    }

    /// Apply the initial hardware state (`Day` for `Auto`/`Day`, `Night` for `Night`).
    pub fn apply_initial(&mut self) -> Result<IrState> {
        let target = match self.mode {
            IrMode::Night => IrState::Night,
            IrMode::Day | IrMode::Auto => IrState::Day,
        };
        self.apply_state(target)?;
        self.initialized = true;
        Ok(self.state)
    }

    /// Current operating mode (`Auto` / `Day` / `Night`).
    pub fn mode(&self) -> IrMode {
        self.mode
    }

    /// Current active physical state (`Day` / `Night`).
    pub fn state(&self) -> IrState {
        self.state
    }

    /// Configured IR LED brightness percentage (`0..=100`).
    pub fn led_percent(&self) -> u8 {
        self.config.led_percent
    }

    /// Active IR LED PWM duty cycle in nanoseconds (`0..=10000`).
    pub fn led_duty_ns(&self) -> u32 {
        self.ir_led.duty_ns()
    }

    /// Snapshot of mode, physical state, and PWM duty for HTTP/metrics endpoints.
    pub fn status(&self) -> DayNightStatus {
        DayNightStatus {
            mode: self.mode,
            state: self.state,
            led_percent: self.config.led_percent,
            led_duty_ns: self.ir_led.duty_ns(),
        }
    }

    /// Switch operating mode (`Auto` / `Day` / `Night`), immediately executing a
    /// hardware transition when forced to `Day` or `Night`.
    ///
    /// Commits `self.mode` only after the hardware transition succeeds. On partial
    /// transition failure, clears `self.initialized` so a subsequent `set_mode`
    /// (including restoring the previous mode) re-applies the full hardware sequence.
    pub fn set_mode(&mut self, mode: IrMode) -> Result<IrState> {
        match mode {
            IrMode::Day => {
                if !self.initialized || self.state != IrState::Day {
                    if let Err(err) = self.apply_state(IrState::Day) {
                        self.initialized = false;
                        return Err(err);
                    }
                    self.initialized = true;
                }
            }
            IrMode::Night => {
                if !self.initialized || self.state != IrState::Night {
                    if let Err(err) = self.apply_state(IrState::Night) {
                        self.initialized = false;
                        return Err(err);
                    }
                    self.initialized = true;
                }
            }
            IrMode::Auto => {}
        }
        self.mode = mode;
        self.reset_debounce();
        Ok(self.state)
    }

    /// Update IR LED brightness percentage (`0..=100`).
    ///
    /// If currently in [`IrState::Night`], immediately applies the new duty cycle
    /// to PWM1 (using `reload` when already enabled) before committing `led_percent`.
    pub fn set_led_percent(&mut self, percent: u8) -> Result<()> {
        if percent > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "IR LED percent {percent} exceeds 100"
            )));
        }
        if self.state == IrState::Night {
            self.ir_led.set_brightness_percent(percent)?;
        }
        self.config.led_percent = percent;
        Ok(())
    }

    /// Poll CDS once (typically at 1 Hz in `Auto` mode) and execute a transition if
    /// hysteresis + debounce thresholds are met.
    ///
    /// Prefers hardware SAR-ADC (`/sys/devices/iio:device0/in_voltage0_raw`) when
    /// available; gracefully falls back to `AET_ITEM_STATUS.lv` (micro-LV) with the
    /// IR self-blinding guard (`09-board-peripherals.md` §3.4B) if ADC is absent or unreadable.
    pub fn poll(&mut self) -> Result<IrState> {
        if self.mode != IrMode::Auto {
            return Ok(self.state);
        }

        let candidate = match self.adc.read_raw() {
            Ok(Some(adc_val)) => self.evaluate_adc(adc_val),
            Ok(None) | Err(_) => {
                let status = self.isp.poll_ae_status(self.config.isp_id)?;
                self.evaluate_isp_lv(status.lv_float())
            }
        };

        if let Some(target) = candidate {
            if self.debounce_target == Some(target) {
                self.debounce_count = self.debounce_count.saturating_add(1);
            } else {
                self.debounce_target = Some(target);
                self.debounce_count = 1;
            }
            if self.debounce_count >= self.config.debounce_samples {
                self.reset_debounce();
                self.apply_state(target)?;
                self.initialized = true;
            }
        } else {
            self.reset_debounce();
        }

        Ok(self.state)
    }

    /// Safe shutdown: turns IR LEDs off AND de-energizes IR-cut coils `(0, 0)`.
    ///
    /// Always attempts both operations even if the first fails.
    pub fn shutdown(&mut self) -> Result<()> {
        let r_led = self.ir_led.off();
        let r_cut = self.ircut.deenergize();
        r_led.and(r_cut)
    }

    /// Borrow the underlying ISP driver (handy for test inspection).
    pub fn isp(&self) -> &I {
        &self.isp
    }

    /// Borrow the underlying ADC reader.
    pub fn adc(&self) -> &A {
        &self.adc
    }

    fn reset_debounce(&mut self) {
        self.debounce_target = None;
        self.debounce_count = 0;
    }

    fn evaluate_adc(&self, adc: u32) -> Option<IrState> {
        let c2bw = self.config.adc_color2bw_threshold;
        let bw2c = self.config.adc_bw2color_threshold;
        let higher_is_darker = c2bw >= bw2c;

        match self.state {
            IrState::Day => {
                let dark = if higher_is_darker {
                    adc >= c2bw
                } else {
                    adc <= c2bw
                };
                dark.then_some(IrState::Night)
            }
            IrState::Night => {
                let bright = if higher_is_darker {
                    adc <= bw2c
                } else {
                    adc >= bw2c
                };
                bright.then_some(IrState::Day)
            }
        }
    }

    fn evaluate_isp_lv(&mut self, lv_f: f64) -> Option<IrState> {
        match self.state {
            IrState::Day => (lv_f < self.config.lv_night_threshold).then_some(IrState::Night),
            IrState::Night => {
                // IR self-blinding guard (`09-board-peripherals.md` §3.4B):
                if self.ir_settle_remaining > 0 {
                    self.ir_settle_remaining -= 1;
                    if self.ir_settle_remaining == 0 {
                        if lv_f > self.config.lv_day_threshold {
                            self.ir_exclusion_band = Some(((lv_f - 0.5).max(0.0), lv_f + 0.1));
                        } else {
                            self.ir_exclusion_band = None;
                        }
                    }
                    return None;
                }

                if let Some((low, high)) = self.ir_exclusion_band {
                    if lv_f >= high || lv_f <= low || lv_f < 0.15 {
                        self.ir_exclusion_band = None;
                    } else {
                        return None;
                    }
                }

                (lv_f > self.config.lv_day_threshold).then_some(IrState::Day)
            }
        }
    }

    fn apply_state(&mut self, target: IrState) -> Result<()> {
        match target {
            IrState::Night => self.transition_to_night(),
            IrState::Day => self.transition_to_day(),
        }
    }

    /// `09-board-peripherals.md` §3.4C (`bw_to_c_seq = 1`):
    /// Night ISP `.cfg` + night_mode=1 + sat=0 → IR-cut Night → delay 300 ms → IR LED on.
    fn transition_to_night(&mut self) -> Result<()> {
        self.isp
            .reload_profile(self.config.isp_id, &self.config.night_profile)?;
        self.isp.set_night_mode(self.config.isp_id, true)?;
        self.isp.set_saturation(self.config.isp_id, 0)?;
        self.ircut.set_state(IrCutState::Night)?;
        if !self.config.c_to_bw_delay.is_zero() {
            (self.sleep)(self.config.c_to_bw_delay);
        }
        self.ir_led
            .set_brightness_percent(self.config.led_percent)?;
        self.state = IrState::Night;
        self.ir_settle_remaining = self.config.ir_settle_polls;
        self.ir_exclusion_band = None;
        Ok(())
    }

    /// `09-board-peripherals.md` §3.4C (`bw_to_c_seq = 1`):
    /// IR LED off → delay 50 ms → IR-cut Day → Day ISP `.cfg` + night_mode=0 + sat=100.
    fn transition_to_day(&mut self) -> Result<()> {
        self.ir_led.off()?;
        if !self.config.bw_to_c_delay.is_zero() {
            (self.sleep)(self.config.bw_to_c_delay);
        }
        self.ircut.set_state(IrCutState::Day)?;
        self.isp
            .reload_profile(self.config.isp_id, &self.config.day_profile)?;
        self.isp.set_night_mode(self.config.isp_id, false)?;
        self.isp
            .set_saturation(self.config.isp_id, self.config.day_saturation)?;
        self.state = IrState::Day;
        self.ir_settle_remaining = 0;
        self.ir_exclusion_band = None;
        Ok(())
    }
}

impl<I, C, L, A> Drop for DayNightController<I, C, L, A>
where
    I: IspControl,
    C: IrCutDriver,
    L: IrLedDriver,
    A: AdcReader,
{
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::fs;
    use std::path::PathBuf;
    use std::rc::Rc;
    use std::sync::atomic::{AtomicU32, Ordering};

    use super::*;
    use crate::adc::{NoAdc, SAR_ADC_IIO_REL};
    use crate::ircut::{IRCUT_GPIO_A, IRCUT_GPIO_B};
    use crate::isp::AetStatusRaw;
    use crate::pwm::{IR_LED_PWM_CHANNEL, PWM_CHIP};
    use crate::sensor::{DEFAULT_ISP_CFG_DIR, DEFAULT_ISP_DTB_PATH};
    use crate::test_support::TempDir;

    type EventLog = Rc<RefCell<Vec<String>>>;

    struct TraceIsp {
        log: EventLog,
        lv_micro: AtomicU32,
    }

    impl IspControl for TraceIsp {
        fn reload_profile(&self, _isp_id: u32, profile: &IspProfile) -> Result<()> {
            let tag = match profile {
                IspProfile::Cfg(p) => p.file_name().unwrap().to_string_lossy().into_owned(),
                IspProfile::Dtsi(p) => p.file_name().unwrap().to_string_lossy().into_owned(),
            };
            self.log.borrow_mut().push(format!("isp:reload:{tag}"));
            Ok(())
        }

        fn set_night_mode(&self, _isp_id: u32, night: bool) -> Result<()> {
            self.log
                .borrow_mut()
                .push(format!("isp:night_mode:{night}"));
            Ok(())
        }

        fn set_saturation(&self, _isp_id: u32, level: u32) -> Result<()> {
            self.log.borrow_mut().push(format!("isp:sat:{level}"));
            Ok(())
        }

        fn poll_ae_status(&self, isp_id: u32) -> Result<AetStatusRaw> {
            let mut st = AetStatusRaw::zeroed(isp_id);
            st.lv = self.lv_micro.load(Ordering::Relaxed);
            st.lv_base = 1_000_000;
            Ok(st)
        }

        fn poll_md_sta(&self, isp_id: u32) -> Result<crate::md::IsptMdSta> {
            Ok(crate::md::IsptMdSta::zeroed(isp_id))
        }

        fn get_image_settings(&self, _isp_id: u32) -> Result<crate::isp::ImageSettings> {
            Ok(crate::isp::ImageSettings::default())
        }

        fn apply_image_settings(
            &self,
            _isp_id: u32,
            settings: &crate::isp::ImageSettings,
        ) -> Result<()> {
            settings.validate()
        }

        fn get_va_data(&self, isp_id: u32) -> Result<crate::af::IsptVaData> {
            Ok(crate::af::IsptVaData::zeroed(isp_id))
        }

        fn get_va_indep_data(&self, isp_id: u32) -> Result<crate::af::IsptVaIndepData> {
            Ok(crate::af::IsptVaIndepData::zeroed(isp_id))
        }
    }

    struct TraceIrCut {
        log: EventLog,
    }

    impl IrCutDriver for TraceIrCut {
        fn set_state(&mut self, state: IrCutState) -> Result<()> {
            self.log.borrow_mut().push(format!("ircut:{state:?}"));
            Ok(())
        }

        fn deenergize(&self) -> Result<()> {
            self.log.borrow_mut().push("ircut:deenergize".to_owned());
            Ok(())
        }
    }

    struct TraceIrLed {
        log: EventLog,
        duty: u32,
    }

    impl IrLedDriver for TraceIrLed {
        fn set_brightness_percent(&mut self, percent: u8) -> Result<()> {
            self.duty = u32::from(percent) * 100;
            self.log.borrow_mut().push(format!("led:on:{percent}"));
            Ok(())
        }

        fn off(&mut self) -> Result<()> {
            self.duty = 0;
            self.log.borrow_mut().push("led:off".to_owned());
            Ok(())
        }

        fn duty_ns(&self) -> u32 {
            self.duty
        }
    }

    struct MockAdc {
        val: AtomicU32,
    }

    impl AdcReader for MockAdc {
        fn read_raw(&self) -> Result<Option<u32>> {
            Ok(Some(self.val.load(Ordering::Relaxed)))
        }
    }

    fn test_config() -> DayNightConfig {
        let sensor = SensorInfo::from_raw("nvt_sen_imx415").unwrap();
        DayNightConfig::for_sensor(
            &sensor,
            Path::new(DEFAULT_ISP_CFG_DIR),
            Path::new(DEFAULT_ISP_DTB_PATH),
        )
        .with_fast_delays()
    }

    #[test]
    fn transition_order_matches_spec_3_4c() {
        let log: EventLog = Rc::new(RefCell::new(Vec::new()));
        let isp = TraceIsp {
            log: Rc::clone(&log),
            lv_micro: AtomicU32::new(6_000_000),
        };
        let ircut = TraceIrCut {
            log: Rc::clone(&log),
        };
        let ir_led = TraceIrLed {
            log: Rc::clone(&log),
            duty: 0,
        };

        let mut ctrl = DayNightController::new(test_config(), isp, ircut, ir_led, NoAdc).unwrap();
        ctrl.apply_initial().unwrap();
        log.borrow_mut().clear();

        // Day -> Night (§3.4C): Night ISP -> night_mode=1 -> sat=0 -> IR-cut Night -> IR LED on
        ctrl.set_mode(IrMode::Night).unwrap();
        assert_eq!(ctrl.state(), IrState::Night);
        assert_eq!(ctrl.led_duty_ns(), 10_000);
        assert_eq!(
            *log.borrow(),
            vec![
                "isp:reload:isp520_imx415_night.cfg",
                "isp:night_mode:true",
                "isp:sat:0",
                "ircut:Night",
                "led:on:100",
            ]
        );

        log.borrow_mut().clear();

        // Night -> Day (§3.4C): IR LED off -> IR-cut Day -> Day ISP -> night_mode=0 -> sat=100
        ctrl.set_mode(IrMode::Day).unwrap();
        assert_eq!(ctrl.state(), IrState::Day);
        assert_eq!(ctrl.led_duty_ns(), 0);
        assert_eq!(
            *log.borrow(),
            vec![
                "led:off",
                "ircut:Day",
                "isp:reload:isp520_imx415_day.cfg",
                "isp:night_mode:false",
                "isp:sat:100",
            ]
        );

        log.borrow_mut().clear();
        drop(ctrl);
        assert_eq!(*log.borrow(), vec!["led:off", "ircut:deenergize"]);
    }

    #[test]
    fn sar_adc_hysteresis_and_debounce() {
        let log: EventLog = Rc::new(RefCell::new(Vec::new()));
        let isp = TraceIsp {
            log: Rc::clone(&log),
            lv_micro: AtomicU32::new(6_000_000),
        };
        let ircut = TraceIrCut {
            log: Rc::clone(&log),
        };
        let ir_led = TraceIrLed {
            log: Rc::clone(&log),
            duty: 0,
        };
        let adc = MockAdc {
            val: AtomicU32::new(1500), // inside hysteresis band (1200..1800)
        };

        let mut cfg = test_config();
        cfg.debounce_samples = 3;
        let mut ctrl = DayNightController::new(cfg, isp, ircut, ir_led, adc).unwrap();
        ctrl.apply_initial().unwrap();
        assert_eq!(ctrl.state(), IrState::Day);

        // Deadband never switches
        for _ in 0..5 {
            assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        }

        // Two dark samples then one deadband sample resets debounce
        ctrl.adc().val.store(1800, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        ctrl.adc().val.store(1500, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);

        // Three consecutive >= 1800 samples trigger Day -> Night
        ctrl.adc().val.store(1900, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night);
        assert_eq!(ctrl.led_duty_ns(), 10_000);

        // Live LED percent update in Night mode takes effect immediately
        ctrl.set_led_percent(40).unwrap();
        assert_eq!(ctrl.led_duty_ns(), 4000);

        // Deadband in Night holds Night; 3 consecutive <= 1200 return to Day
        ctrl.adc().val.store(1300, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night);
        ctrl.adc().val.store(1200, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night);
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        assert_eq!(ctrl.led_duty_ns(), 0);
    }

    #[test]
    fn isp_lv_fallback_and_ir_self_blinding_guard() {
        let log: EventLog = Rc::new(RefCell::new(Vec::new()));
        let isp = TraceIsp {
            log: Rc::clone(&log),
            lv_micro: AtomicU32::new(300_000), // 0.30 LV (< 0.5 night thr)
        };
        let ircut = TraceIrCut {
            log: Rc::clone(&log),
        };
        let ir_led = TraceIrLed {
            log: Rc::clone(&log),
            duty: 0,
        };

        let mut cfg = test_config();
        cfg.debounce_samples = 2;
        cfg.ir_settle_polls = 2;
        let mut ctrl = DayNightController::new(cfg, isp, ircut, ir_led, NoAdc).unwrap();
        ctrl.apply_initial().unwrap();

        // 2 dark polls -> Night
        assert_eq!(ctrl.poll().unwrap(), IrState::Day);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night);

        // Simulate IR self-blinding raising LV to 5.5 LV (> 5.0 day thr) during settle
        ctrl.isp().lv_micro.store(5_500_000, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night); // settle 2 -> 1
        assert_eq!(ctrl.poll().unwrap(), IrState::Night); // settle 1 -> 0, latches [5.0, 5.6]

        // Inside IR exclusion band (5.5 LV): stays Night despite > 5.0 LV
        for _ in 0..5 {
            assert_eq!(ctrl.poll().unwrap(), IrState::Night);
        }

        // True daylight rise above 5.6 LV clears latch and after debounce switches to Day
        ctrl.isp().lv_micro.store(6_000_000, Ordering::Relaxed);
        assert_eq!(ctrl.poll().unwrap(), IrState::Night); // debounce 1
        assert_eq!(ctrl.poll().unwrap(), IrState::Day); // debounce 2 -> Day
    }

    #[test]
    fn tempdir_sysfs_e2e_and_drop_safety() {
        let tmp = TempDir::new("daynight-e2e");
        let sys_root = tmp.path().join("sys");

        // Setup GPIO34/35
        let gpio_root = sys_root.join("class/gpio");
        for pin in [IRCUT_GPIO_A, IRCUT_GPIO_B] {
            let dir = gpio_root.join(format!("gpio{pin}"));
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("direction"), "in").unwrap();
            fs::write(dir.join("value"), "0").unwrap();
        }
        // Setup PWM1
        let pwm_dir = sys_root
            .join("class/pwm")
            .join(PWM_CHIP)
            .join(format!("pwm{IR_LED_PWM_CHANNEL}"));
        fs::create_dir_all(&pwm_dir).unwrap();
        for attr in ["period", "duty_cycle", "enable", "reload"] {
            fs::write(pwm_dir.join(attr), "0").unwrap();
        }
        // Setup SAR-ADC
        let iio_dir = sys_root.join(SAR_ADC_IIO_REL);
        fs::create_dir_all(&iio_dir).unwrap();
        fs::write(iio_dir.join("enable"), "0").unwrap();
        fs::write(iio_dir.join("in_voltage0_raw"), "900").unwrap();

        let paths = BoardPaths::new(
            tmp.path().join("proc"),
            &sys_root,
            PathBuf::from("/dev/null"),
        );
        let mut cfg = test_config();
        cfg.led_percent = 75;

        {
            let mut ctrl = MockIspDayNightController::open_with_mock_isp(
                &paths,
                cfg,
                MockIspControl::default(),
                Duration::from_millis(1),
            )
            .unwrap();
            assert_eq!(ctrl.state(), IrState::Day);
            assert_eq!(fs::read_to_string(pwm_dir.join("enable")).unwrap(), "0");

            ctrl.set_mode(IrMode::Night).unwrap();
            assert_eq!(ctrl.state(), IrState::Night);
            assert_eq!(
                fs::read_to_string(pwm_dir.join("duty_cycle")).unwrap(),
                "7500"
            );
            assert_eq!(fs::read_to_string(pwm_dir.join("enable")).unwrap(), "1");
            // IR-cut pins must already be de-energized after switching
            assert_eq!(
                fs::read_to_string(gpio_root.join("gpio34/value")).unwrap(),
                "0"
            );
            assert_eq!(
                fs::read_to_string(gpio_root.join("gpio35/value")).unwrap(),
                "0"
            );
        }

        // After Drop: IR LED guaranteed OFF and IR-cut pins guaranteed (0, 0)
        assert_eq!(fs::read_to_string(pwm_dir.join("duty_cycle")).unwrap(), "0");
        assert_eq!(fs::read_to_string(pwm_dir.join("enable")).unwrap(), "0");
        assert_eq!(
            fs::read_to_string(gpio_root.join("gpio34/value")).unwrap(),
            "0"
        );
        assert_eq!(
            fs::read_to_string(gpio_root.join("gpio35/value")).unwrap(),
            "0"
        );
    }

    #[test]
    fn ir_mode_parse_roundtrip() {
        for mode in [IrMode::Auto, IrMode::Day, IrMode::Night] {
            assert_eq!(IrMode::from_str(mode.as_str()).unwrap(), mode);
        }
        assert!(IrMode::from_str("bogus").is_err());
    }

    #[test]
    fn transition_sequencing_sleeps_exact_spec_delays() {
        thread_local! {
            static SLEEPS: RefCell<Vec<Duration>> = const { RefCell::new(Vec::new()) };
        }
        fn record_sleep(dur: Duration) {
            SLEEPS.with(|s| s.borrow_mut().push(dur));
        }

        let log: EventLog = Rc::new(RefCell::new(Vec::new()));
        let isp = TraceIsp {
            log: Rc::clone(&log),
            lv_micro: AtomicU32::new(6_000_000),
        };
        let ircut = TraceIrCut {
            log: Rc::clone(&log),
        };
        let ir_led = TraceIrLed {
            log: Rc::clone(&log),
            duty: 0,
        };
        let sensor = SensorInfo::from_raw("nvt_sen_imx415").unwrap();
        let cfg = DayNightConfig::for_sensor(
            &sensor,
            Path::new(DEFAULT_ISP_CFG_DIR),
            Path::new(DEFAULT_ISP_DTB_PATH),
        );

        let mut ctrl =
            DayNightController::with_sleeper(cfg, isp, ircut, ir_led, NoAdc, record_sleep).unwrap();
        SLEEPS.with(|s| s.borrow_mut().clear());

        ctrl.set_mode(IrMode::Night).unwrap();
        ctrl.set_mode(IrMode::Day).unwrap();

        SLEEPS.with(|s| {
            assert_eq!(
                *s.borrow(),
                vec![
                    Duration::from_millis(C_TO_BW_DELAY_MS),
                    Duration::from_millis(BW_TO_C_DELAY_MS),
                ]
            );
        });
    }

    #[test]
    fn set_mode_keeps_previous_mode_on_partial_failure_and_allows_recovery() {
        struct FailOnceIrCut {
            log: EventLog,
            fail_next: bool,
        }

        impl IrCutDriver for FailOnceIrCut {
            fn set_state(&mut self, state: IrCutState) -> Result<()> {
                if self.fail_next {
                    self.fail_next = false;
                    return Err(BoardError::InvalidArgument(
                        "simulated ircut failure".to_owned(),
                    ));
                }
                self.log.borrow_mut().push(format!("ircut:{state:?}"));
                Ok(())
            }

            fn deenergize(&self) -> Result<()> {
                Ok(())
            }
        }

        let log: EventLog = Rc::new(RefCell::new(Vec::new()));
        let isp = TraceIsp {
            log: Rc::clone(&log),
            lv_micro: AtomicU32::new(6_000_000),
        };
        let ircut = FailOnceIrCut {
            log: Rc::clone(&log),
            fail_next: false,
        };
        let ir_led = TraceIrLed {
            log: Rc::clone(&log),
            duty: 0,
        };

        let mut cfg = test_config();
        cfg.initial_mode = IrMode::Day;
        let mut ctrl = DayNightController::new(cfg, isp, ircut, ir_led, NoAdc).unwrap();
        ctrl.apply_initial().unwrap();
        assert_eq!(ctrl.mode(), IrMode::Day);
        assert_eq!(ctrl.state(), IrState::Day);

        // Inject failure during Day -> Night after ISP already switched to Night
        ctrl.ircut.fail_next = true;
        log.borrow_mut().clear();
        assert!(ctrl.set_mode(IrMode::Night).is_err());

        // Mode & state remain Day (not prematurely mutated to Night)
        assert_eq!(ctrl.mode(), IrMode::Day);
        assert_eq!(ctrl.state(), IrState::Day);

        // Re-applying Day re-runs full Day transition because `initialized` was cleared
        log.borrow_mut().clear();
        ctrl.set_mode(IrMode::Day).unwrap();
        assert_eq!(ctrl.mode(), IrMode::Day);
        assert_eq!(ctrl.state(), IrState::Day);
        assert!(
            log.borrow()
                .iter()
                .any(|e| e == "isp:reload:isp520_imx415_day.cfg")
        );
    }
}
