//! Hardware SAR-ADC reader (`/sys/devices/iio:device0/in_voltage0_raw`).
//!
//! Reference: `abi-spec/09-board-peripherals.md` §3.4A.

use std::fs;
use std::path::PathBuf;

use crate::{BoardError, BoardPaths, Result, write_sysfs};

/// Relative sysfs path under `/sys` for the Novatek SAR-ADC IIO device (`09` §3.4A).
pub const SAR_ADC_IIO_REL: &str = "devices/iio:device0";

/// Default SAR-ADC channel used for hardware CDS on `IPC_56064M8MP`.
pub const SAR_ADC_CDS_CHANNEL: u8 = 0;

/// Hardware SAR-ADC CDS count threshold for Day → Night (`adc >= 1800`, `09` §3.4A).
pub const SAR_ADC_COLOR2BW_THRESHOLD: u32 = 1800;

/// Hardware SAR-ADC CDS count threshold for Night → Day (`adc <= 1200`, `09` §3.4A).
pub const SAR_ADC_BW2COLOR_THRESHOLD: u32 = 1200;

/// Abstraction for reading raw SAR-ADC CDS counts (real sysfs or mock in tests).
pub trait AdcReader {
    /// Read a raw SAR-ADC sample. Returns `Ok(None)` when no hardware ADC is configured.
    fn read_raw(&self) -> Result<Option<u32>>;
}

/// Sysfs reader for `/sys/devices/iio:device0/in_voltage<N>_raw`.
#[derive(Debug, Clone)]
pub struct SarAdc {
    raw_path: PathBuf,
}

impl SarAdc {
    /// Enable `/sys/devices/iio:device0` by writing `"1"` to `enable` and prepare
    /// to read channel `0` (`in_voltage0_raw`).
    pub fn init(paths: &BoardPaths) -> Result<Self> {
        Self::init_channel(paths, SAR_ADC_CDS_CHANNEL)
    }

    /// Enable the SAR-ADC IIO device and bind to `channel` (`0`, `1`, or `2`).
    pub fn init_channel(paths: &BoardPaths, channel: u8) -> Result<Self> {
        let iio_dir = paths.sys_root.join(SAR_ADC_IIO_REL);
        write_sysfs(&iio_dir.join("enable"), "1")?;
        Ok(Self {
            raw_path: iio_dir.join(format!("in_voltage{channel}_raw")),
        })
    }

    /// Try to initialize the hardware SAR-ADC, returning `None` if the IIO sysfs
    /// node is absent or unavailable (allowing graceful fallback to ISP-LV CDS).
    pub fn try_init(paths: &BoardPaths) -> Option<Self> {
        Self::init(paths).ok()
    }

    /// Read and parse the current raw ADC count.
    pub fn read_raw_value(&self) -> Result<u32> {
        let text = fs::read_to_string(&self.raw_path).map_err(|source| BoardError::Io {
            path: self.raw_path.clone(),
            source,
        })?;
        let trimmed = text.trim();
        trimmed.parse::<u32>().map_err(|_| {
            BoardError::InvalidArgument(format!(
                "invalid SAR-ADC integer in {}: {trimmed:?}",
                self.raw_path.display()
            ))
        })
    }
}

impl AdcReader for SarAdc {
    fn read_raw(&self) -> Result<Option<u32>> {
        self.read_raw_value().map(Some)
    }
}

impl<A: AdcReader> AdcReader for Option<A> {
    fn read_raw(&self) -> Result<Option<u32>> {
        match self {
            Some(adc) => adc.read_raw(),
            None => Ok(None),
        }
    }
}

/// No-op ADC reader that always reports hardware ADC absent (forces ISP-LV CDS).
#[derive(Debug, Clone, Copy, Default)]
pub struct NoAdc;

impl AdcReader for NoAdc {
    fn read_raw(&self) -> Result<Option<u32>> {
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::TempDir;

    #[test]
    fn sar_adc_enables_and_reads_counts() {
        let tmp = TempDir::new("sar-adc");
        let sys_root = tmp.path().join("sys");
        let iio_dir = sys_root.join(SAR_ADC_IIO_REL);
        fs::create_dir_all(&iio_dir).unwrap();
        fs::write(iio_dir.join("enable"), "0").unwrap();
        fs::write(iio_dir.join("in_voltage0_raw"), "1850\n").unwrap();

        let paths = BoardPaths::new(tmp.path().join("proc"), &sys_root, tmp.path().join("isp"));
        let adc = SarAdc::init(&paths).unwrap();
        assert_eq!(fs::read_to_string(iio_dir.join("enable")).unwrap(), "1");
        assert_eq!(adc.read_raw_value().unwrap(), 1850);
        assert_eq!(adc.read_raw().unwrap(), Some(1850));
    }

    #[test]
    fn sar_adc_missing_sysfs_returns_err_and_try_init_none() {
        let tmp = TempDir::new("sar-adc-missing");
        let paths = BoardPaths::new(
            tmp.path().join("proc"),
            tmp.path().join("sys"),
            tmp.path().join("isp"),
        );
        assert!(SarAdc::init(&paths).is_err());
        assert!(SarAdc::try_init(&paths).is_none());
    }

    #[test]
    fn sar_adc_rejects_non_integer() {
        let tmp = TempDir::new("sar-adc-bad");
        let sys_root = tmp.path().join("sys");
        let iio_dir = sys_root.join(SAR_ADC_IIO_REL);
        fs::create_dir_all(&iio_dir).unwrap();
        fs::write(iio_dir.join("enable"), "0").unwrap();
        fs::write(iio_dir.join("in_voltage0_raw"), "not-a-num\n").unwrap();

        let paths = BoardPaths::new(tmp.path().join("proc"), &sys_root, tmp.path().join("isp"));
        let adc = SarAdc::init(&paths).unwrap();
        assert!(matches!(
            adc.read_raw_value(),
            Err(BoardError::InvalidArgument(_))
        ));
    }
}
