//! Cleanroom board peripheral drivers for Novatek `IPC_56064M8MP` (`D7560_V1`,
//! Reolink RLC-820A, NT98566 / NA51089).
//!
//! Interfaces are implemented strictly from `abi-spec/01-system.md` and
//! `abi-spec/09-board-peripherals.md`:
//! - Sensor detection (`/proc/sen_det/sen_name`) and ISP `.cfg` profile lookup
//! - `/dev/nvt_isp` AE / AWB / IQ reload, scalar UI controls & `AET_ITEM_STATUS` telemetry
//! - Hardware SAR-ADC reader (`/sys/devices/iio:device0/in_voltage0_raw`)
//! - Safe IR-cut filter solenoid control (`gpio34` / `gpio35`, <= 300 ms pulse)
//! - IR illuminator LED PWM control (`/sys/class/pwm/pwmchip0/pwm1`)
//! - Day/night CDS state machine and transition sequencer (`DayNightController`)
//! - ISP 3DNR hardware motion detection (`ISPT_ITEM_MD_STA`, `MotionDetector`)
//! - Safe Linux `/dev/watchdog` RAII helper with magic-close (`Watchdog`)
//! - Pan/Tilt PTZ drivers (`PanTiltDriver`: UART MCU, MS32006 I2C, mock)
//! - Motorized optical zoom & autofocus drivers (`LensMotor`: `/dev/nvt_isp` `nvt_af`/`nvt_mtr_*`, mock)
//! - Warm-white spotlight PWM controller (`SpotlightPwm`: sysfs `pwmchip0`, mock)
//! - Hardware reset button monitor (`GPIO 49`, active-low, `ResetButton`)
//! - Read-only SoC die temperature reader (`/sys/class/thermal/thermal_zone0/temp`, `ThermalSensor`)

pub mod adc;
pub mod af;
pub mod daynight;
pub mod ircut;
pub mod isp;
pub mod light;
pub mod md;
pub mod ptz;
pub mod pwm;
pub mod reset_button;
pub mod sensor;
pub mod thermal;
pub mod watchdog;

use std::fmt;
use std::io;
use std::path::PathBuf;

pub use adc::{
    AdcReader, NoAdc, SAR_ADC_BW2COLOR_THRESHOLD, SAR_ADC_CDS_CHANNEL, SAR_ADC_COLOR2BW_THRESHOLD,
    SAR_ADC_IIO_REL, SarAdc,
};
pub use af::{
    AFT_ITEM_BACKLASH_COMP_GET, AFT_ITEM_BACKLASH_COMP_SET, AFT_ITEM_ENABLE_GET,
    AFT_ITEM_ENABLE_SET, AFT_ITEM_EXEC_STATUS_GET, AFT_ITEM_RETRIGGER_SET,
    AFT_ITEM_SEN_RESOLUTION_GET, AFT_ITEM_SEN_RESOLUTION_SET, AFT_ITEM_STEP_SIZE_GET,
    AFT_ITEM_STEP_SIZE_SET, AfCoordinatorState, AfExecStatus, AfPtzCoordinator, AfSweepOutcome,
    AftExecStatus, AftStepSize, ContrastAfConfig, DEFAULT_IR_AF_SETTLE_DELAY,
    DEFAULT_VA_CENTER_WEIGHTS, FocusScoreSource, ISPT_ITEM_MOTOR_FOCUS_GET,
    ISPT_ITEM_MOTOR_FOCUS_SET, ISPT_ITEM_MOTOR_IRIS_GET, ISPT_ITEM_MOTOR_IRIS_SET,
    ISPT_ITEM_MOTOR_MISC_GET, ISPT_ITEM_MOTOR_MISC_SET, ISPT_ITEM_MOTOR_ZOOM_GET,
    ISPT_ITEM_MOTOR_ZOOM_SET, ISPT_ITEM_VA_DATA_GET, ISPT_ITEM_VA_INDEP_DATA_GET,
    ISPT_MOTOR_CMD_SIZE, ISPT_MOTOR_MISC_CMD_SIZE, ISPT_VA_DATA_SIZE, ISPT_VA_INDEP_DATA_SIZE,
    IsptMotorCmd, IsptMotorMiscCmd, IsptVaData, IsptVaIndepData, LensCapabilities, LensMotor,
    LensRange, MOTOR_ERR_ASYNC_BUSY, MOTOR_IRCUT_MAX_PULSE_MS, MockLensMotor, MotorIoctl,
    NvtIspMotor, NvtIspVaStats, VaFocusMetrics,
};
pub use daynight::{
    DEFAULT_DEBOUNCE_SAMPLES, DEFAULT_IR_SETTLE_POLLS, DEFAULT_LV_DAY_THRESHOLD,
    DEFAULT_LV_NIGHT_THRESHOLD, DayNightConfig, DayNightController, DayNightStatus, IrCutDriver,
    IrLedDriver, IrMode, IrState, LiveDayNightController, MockIspDayNightController,
};
pub use ircut::{DEFAULT_PULSE_DURATION, IrCutController, IrCutState, MAX_SAFE_PULSE_DURATION};
pub use isp::{
    AE_IOC_GET_STATUS, AE_IOC_RLD_CONFIG, AE_IOC_RLD_DTSI, AET_ITEM_EV_GET, AET_ITEM_EV_SET,
    AET_ITEM_FREQUENCY_GET, AET_ITEM_FREQUENCY_SET, AET_STATUS_SIZE, AF_IOC_RLD_DTSI,
    AWB_IOC_RLD_CONFIG, AWB_IOC_RLD_DTSI, AetStatusRaw, AntiFlicker, BW_TO_C_DELAY_MS, BW_TO_C_SEQ,
    C_TO_BW_DELAY_MS, DEFAULT_AE_EV, DEFAULT_SATURATION_LV, IQ_IOC_RLD_CONFIG, IQ_IOC_RLD_DTSI,
    IQT_ITEM_3DNR_LV_GET, IQT_ITEM_3DNR_LV_SET, IQT_ITEM_BRIGHTNESS_LV_GET,
    IQT_ITEM_BRIGHTNESS_LV_SET, IQT_ITEM_CONTRAST_LV_GET, IQT_ITEM_CONTRAST_LV_SET,
    IQT_ITEM_IMAGEEFFECT_GET, IQT_ITEM_IMAGEEFFECT_SET, IQT_ITEM_NIGHT_MODE_GET,
    IQT_ITEM_NIGHT_MODE_SET, IQT_ITEM_NR_LV_GET, IQT_ITEM_NR_LV_SET, IQT_ITEM_SATURATION_LV_GET,
    IQT_ITEM_SATURATION_LV_SET, IQT_ITEM_SHARPNESS_LV_GET, IQT_ITEM_SHARPNESS_LV_SET,
    IQT_ITEM_WDR_PARAM_GET, IQT_ITEM_WDR_PARAM_SET, IQT_WDR_PARAM_SIZE, ISP_CFG_INFO_SIZE,
    ISP_DTSI_INFO_SIZE, ISPT_ITEM_LV_GET, ISPT_ITEM_SENSOR_DIRECTION_GET,
    ISPT_ITEM_SENSOR_DIRECTION_SET, ImageSettings, IqtWdrAutoParam, IqtWdrParam, IspCfgInfo,
    IspControl, IspDevice, IspDtsiInfo, IspSensorDirection, IspU32Param, MockIspControl, MockIspOp,
    SUPPORT_SOFTWARE_CDS,
};
pub use light::{
    DEFAULT_SPOTLIGHT_PWM_CHANNEL, DEFAULT_SPOTLIGHT_PWM_PERIOD_NS, MockSpotlight,
    PwmPolarityPolicy, SECONDARY_SPOTLIGHT_PWM_CHANNEL, SPOTLIGHT_GPIO_SEQ_DELAY, SpotlightConfig,
    SpotlightPwm, SpotlightStatus, SysfsSpotlightPwm,
};
pub use md::{
    DEFAULT_MD_BLOCK_THRESHOLD, DEFAULT_MD_COOLDOWN, DEFAULT_MD_MIN_ACTIVE_BLOCKS,
    ISPT_ITEM_MD_DATA, ISPT_ITEM_MD_STA, ISPT_MD_DATA_SIZE, ISPT_MD_STA_SIZE, IsptMdData,
    IsptMdSta, MD_GRID_BLOCKS, MD_GRID_COLS, MD_GRID_ROWS, MotionConfig, MotionDetector,
    MotionStatus,
};
pub use ptz::{
    I2C_SLAVE_FORCE, I2C_SMBUS, I2C_SMBUS_I2C_BLOCK_DATA, I2C_TENBIT, I2cTransport, LinuxI2cDev,
    MS32006_DEFAULT_PPS, MS32006_I2C_ADDR, MS32006_I2C_DEV, MS32006_MAX_STEPS_PER_CMD,
    MS32006_REG_CH0_DIV_HI_MODE, MS32006_REG_CH0_DIV_LO, MS32006_REG_CH0_STATUS,
    MS32006_REG_CH0_STEPS_HI_DIR_EN, MS32006_REG_CH0_STEPS_LO, MS32006_REG_CH1_DIV_HI_MODE,
    MS32006_REG_CH1_DIV_LO, MS32006_REG_CH1_STATUS, MS32006_REG_CH1_STEPS_HI_DIR_EN,
    MS32006_REG_CH1_STEPS_LO, MS32006_REG_CTRL, MS32006_REG_TRIGGER_IRCUT, MockPanTilt,
    Ms32006Profile, Ms32006Ptz, PTZ_AXIS_BOTH, PTZ_AXIS_PAN, PTZ_AXIS_TILT, PanDir, PanTiltDriver,
    PtzBusy, PtzCapabilities, PtzPosition, SerialPort, TiltDir, UART_PTZ_DEFAULT_SPEED,
    UART_PTZ_END_BYTE, UART_PTZ_MAX_FRAME_LEN, UART_PTZ_START_BYTE, UartPtzInfo, UartPtzMcu,
    UartPtzOpcode, decode_uart_frame, encode_uart_frame, init_ms32006_refclk, ms32006_parse_status,
    ms32006_speed_divider, uart_checksum, uart_dir_code,
};
pub use pwm::{
    BOOT_PWM5_CHANNEL, BOOT_PWM5_DUTY_NS, BOOT_PWM5_PERIOD_NS, IR_LED_PWM_CHANNEL,
    IR_LED_PWM_PERIOD_NS, IrLedPwm, init_boot_pwm5,
};
pub use reset_button::{
    DEFAULT_RESET_HOLD_DURATION, RESET_BUTTON_GPIO, ResetButton, ResetButtonEvent,
};
pub use sensor::{
    DEFAULT_ISP_CFG_DIR, DEFAULT_ISP_DTB_PATH, IspMode, IspProfile, KNOWN_SENSORS, SensorInfo,
    detect_sensor, resolve_isp_cfg_filename, resolve_isp_cfg_path, resolve_isp_profile,
    resolve_os08c10_af_cfg_filename,
};
pub use thermal::{
    MAX_VALID_TEMP_C, MIN_VALID_TEMP_C, THERMAL_ZONE0_TEMP_REL, THERMAL_ZONE0_TYPE_REL,
    ThermalSensor, parse_thermal_temp_celsius, read_soc_temp_celsius, try_read_soc_temp_celsius,
};
pub use watchdog::{
    DEFAULT_WATCHDOG_DEV, WDIOC_GETTIMEOUT, WDIOC_KEEPALIVE, WDIOC_SETTIMEOUT, Watchdog,
};

/// Result alias for `nvt-board` operations.
pub type Result<T> = std::result::Result<T, BoardError>;

/// Injectable filesystem roots for `/proc`, `/sys`, `/dev/nvt_isp`, and `/dev/watchdog`.
///
/// Defaults to the live target paths; override in tests with temporary
/// directories to exercise sysfs/procfs/watchdog logic on `x86_64`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BoardPaths {
    pub proc_root: PathBuf,
    pub sys_root: PathBuf,
    pub isp_dev: PathBuf,
    pub watchdog_dev: PathBuf,
}

impl Default for BoardPaths {
    fn default() -> Self {
        Self {
            proc_root: PathBuf::from("/proc"),
            sys_root: PathBuf::from("/sys"),
            isp_dev: PathBuf::from("/dev/nvt_isp"),
            watchdog_dev: PathBuf::from(DEFAULT_WATCHDOG_DEV),
        }
    }
}

impl BoardPaths {
    /// Create custom roots (typically for host unit tests).
    pub fn new(
        proc_root: impl Into<PathBuf>,
        sys_root: impl Into<PathBuf>,
        isp_dev: impl Into<PathBuf>,
    ) -> Self {
        Self {
            proc_root: proc_root.into(),
            sys_root: sys_root.into(),
            isp_dev: isp_dev.into(),
            watchdog_dev: PathBuf::from(DEFAULT_WATCHDOG_DEV),
        }
    }

    /// Override the watchdog device path (for tempdir host tests).
    pub fn with_watchdog_dev(mut self, watchdog_dev: impl Into<PathBuf>) -> Self {
        self.watchdog_dev = watchdog_dev.into();
        self
    }
}

/// Errors returned by board peripheral drivers.
#[derive(Debug)]
pub enum BoardError {
    /// Filesystem read/write failure on a procfs, sysfs, or device path.
    Io { path: PathBuf, source: io::Error },
    /// `ioctl(2)` call failed on `/dev/nvt_isp`.
    Ioctl {
        path: PathBuf,
        cmd: u32,
        source: io::Error,
    },
    /// `/proc/sen_det/sen_name` was empty or contained invalid characters.
    InvalidSensorName(String),
    /// Path cannot be encoded into the fixed-size kernel ABI buffer.
    InvalidPath(String),
    /// Caller supplied an out-of-range or unsafe parameter.
    InvalidArgument(String),
}

impl fmt::Display for BoardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io { path, source } => {
                write!(f, "I/O error on {}: {}", path.display(), source)
            }
            Self::Ioctl { path, cmd, source } => {
                write!(
                    f,
                    "ioctl 0x{cmd:08x} failed on {}: {}",
                    path.display(),
                    source
                )
            }
            Self::InvalidSensorName(msg) => write!(f, "invalid sensor name: {msg}"),
            Self::InvalidPath(msg) => write!(f, "invalid path: {msg}"),
            Self::InvalidArgument(msg) => write!(f, "invalid argument: {msg}"),
        }
    }
}

impl std::error::Error for BoardError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io { source, .. } | Self::Ioctl { source, .. } => Some(source),
            Self::InvalidSensorName(_) | Self::InvalidPath(_) | Self::InvalidArgument(_) => None,
        }
    }
}

/// Write a short ASCII control value to a sysfs attribute file.
pub(crate) fn write_sysfs(path: &std::path::Path, value: &str) -> Result<()> {
    std::fs::write(path, value).map_err(|source| BoardError::Io {
        path: path.to_path_buf(),
        source,
    })
}

/// Returns `true` if `err` is `EBUSY` or `EEXIST` (typical when a sysfs GPIO/PWM
/// channel was already exported before startup).
pub(crate) fn is_already_exported_err(err: &io::Error) -> bool {
    matches!(err.raw_os_error(), Some(libc::EBUSY | libc::EEXIST))
}

#[cfg(test)]
pub(crate) mod test_support {
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicU64, Ordering};

    static COUNTER: AtomicU64 = AtomicU64::new(0);

    /// Minimal std-only temporary directory removed on Drop (keeps zero extra dev-deps).
    pub(crate) struct TempDir {
        path: PathBuf,
    }

    impl TempDir {
        pub(crate) fn new(prefix: &str) -> Self {
            let n = COUNTER.fetch_add(1, Ordering::Relaxed);
            let pid = std::process::id();
            let path = std::env::temp_dir().join(format!("nvt-board-{prefix}-{pid}-{n}"));
            std::fs::create_dir_all(&path).expect("create test tempdir");
            Self { path }
        }

        pub(crate) fn path(&self) -> &Path {
            &self.path
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.path);
        }
    }
}
