//! Safe Linux `/dev/watchdog` RAII helper with magic-close (`'V'`) on [`Drop`].
//!
//! Hardware block: `wdt@f0050000` (`nvt,nvt_wdt`, `abi-spec/01-system.md`).
//!
//! Standard Linux watchdog UAPI:
//! - Keepalive: `write(fd, b"1", 1)` (universal across Linux watchdog drivers & test files)
//!   or `ioctl(fd, WDIOC_KEEPALIVE, &mut dummy)`
//! - Timeout: `ioctl(fd, WDIOC_SETTIMEOUT, &mut secs)` / `WDIOC_GETTIMEOUT`
//! - Magic close: `write(fd, b"V", 1)` before `close(fd)` cleanly disarms the hardware
//!   watchdog (when `CONFIG_WATCHDOG_NOWAYOUT` is not set).
//!
//! **Release `panic = "abort"` caveat:** `Drop` does not run when a release binary
//! aborts on panic (which is desirable for an unrecoverable crash so the hardware
//! watchdog reboots the device). Always call [`Watchdog::disarm`] explicitly during
//! orderly `SIGINT`/`SIGTERM` shutdown.

use std::fs::{File, OpenOptions};
use std::io::{self, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use crate::{BoardError, BoardPaths, Result};

/// Default Linux watchdog character device path.
pub const DEFAULT_WATCHDOG_DEV: &str = "/dev/watchdog";

/// Linux watchdog keepalive ioctl (`_IOR('W', 5, int)`).
pub const WDIOC_KEEPALIVE: u32 = 0x8004_5705;
/// Linux watchdog set-timeout ioctl (`_IOWR('W', 6, int)`).
pub const WDIOC_SETTIMEOUT: u32 = 0xc004_5706;
/// Linux watchdog get-timeout ioctl (`_IOR('W', 7, int)`).
pub const WDIOC_GETTIMEOUT: u32 = 0x8004_5707;

/// RAII handle to `/dev/watchdog` (or an injected test file).
///
/// Writes the Linux magic-close byte `'V'` before closing the file descriptor
/// on [`disarm`](Self::disarm) or [`Drop`].
#[derive(Debug)]
pub struct Watchdog {
    file: File,
    path: PathBuf,
    disarmed: bool,
}

impl Watchdog {
    /// Open the watchdog device configured in `paths.watchdog_dev`.
    pub fn open(paths: &BoardPaths) -> Result<Self> {
        Self::open_path(&paths.watchdog_dev)
    }

    /// Open a watchdog device (or test file) at `path` for writing.
    pub fn open_path(path: impl Into<PathBuf>) -> Result<Self> {
        let path = path.into();
        let file = OpenOptions::new()
            .write(true)
            .open(&path)
            .map_err(|source| BoardError::Io {
                path: path.clone(),
                source,
            })?;
        Ok(Self {
            file,
            path,
            disarmed: false,
        })
    }

    /// Pet the watchdog by writing `b"1"`.
    pub fn keepalive(&mut self) -> Result<()> {
        if self.disarmed {
            return Err(BoardError::InvalidArgument(
                "cannot keepalive a disarmed watchdog".to_owned(),
            ));
        }
        self.file.write_all(b"1").map_err(|source| BoardError::Io {
            path: self.path.clone(),
            source,
        })?;
        self.file.flush().map_err(|source| BoardError::Io {
            path: self.path.clone(),
            source,
        })
    }

    /// Pet the watchdog using `WDIOC_KEEPALIVE` (`ioctl`).
    pub fn keepalive_ioctl(&self) -> Result<()> {
        if self.disarmed {
            return Err(BoardError::InvalidArgument(
                "cannot keepalive a disarmed watchdog".to_owned(),
            ));
        }
        let mut dummy: libc::c_int = 0;
        self.ioctl_int(WDIOC_KEEPALIVE, &mut dummy)
    }

    /// Set the hardware watchdog timeout in seconds via `WDIOC_SETTIMEOUT`,
    /// returning the actual timeout applied by the kernel.
    pub fn set_timeout(&self, secs: u32) -> Result<u32> {
        if secs == 0 || secs > libc::c_int::MAX as u32 {
            return Err(BoardError::InvalidArgument(format!(
                "watchdog timeout {secs}s out of valid range 1..={}",
                libc::c_int::MAX
            )));
        }
        let mut val = secs as libc::c_int;
        self.ioctl_int(WDIOC_SETTIMEOUT, &mut val)?;
        Ok(val.max(0) as u32)
    }

    /// Query the active hardware watchdog timeout in seconds via `WDIOC_GETTIMEOUT`.
    pub fn get_timeout(&self) -> Result<u32> {
        let mut val: libc::c_int = 0;
        self.ioctl_int(WDIOC_GETTIMEOUT, &mut val)?;
        Ok(val.max(0) as u32)
    }

    /// Write the magic-close byte `'V'` so closing the handle cleanly disarms
    /// the watchdog. Idempotent if called multiple times.
    pub fn disarm(&mut self) -> Result<()> {
        if self.disarmed {
            return Ok(());
        }
        self.file.write_all(b"V").map_err(|source| BoardError::Io {
            path: self.path.clone(),
            source,
        })?;
        self.file.flush().map_err(|source| BoardError::Io {
            path: self.path.clone(),
            source,
        })?;
        self.disarmed = true;
        Ok(())
    }

    /// Path of the opened watchdog device.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Returns `true` if magic-close `'V'` has already been written.
    pub const fn is_disarmed(&self) -> bool {
        self.disarmed
    }

    fn ioctl_int(&self, cmd: u32, arg: &mut libc::c_int) -> Result<()> {
        // SAFETY: `self.file` is an open fd and `arg` points to a valid `c_int`
        // for the duration of the synchronous Linux watchdog ioctl.
        let ret = unsafe { libc::ioctl(self.file.as_raw_fd(), cmd as libc::Ioctl, arg) };
        if ret < 0 {
            return Err(BoardError::Ioctl {
                path: self.path.clone(),
                cmd,
                source: io::Error::last_os_error(),
            });
        }
        Ok(())
    }
}

impl Drop for Watchdog {
    fn drop(&mut self) {
        if !self.disarmed {
            let _ = self.disarm();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::panic::{AssertUnwindSafe, catch_unwind};

    use super::*;
    use crate::test_support::TempDir;

    #[test]
    fn keepalive_and_drop_writes_magic_close_v() {
        let tmp = TempDir::new("wdt");
        let wdt_path = tmp.path().join("watchdog");
        fs::write(&wdt_path, b"").unwrap();

        let paths = BoardPaths::default().with_watchdog_dev(&wdt_path);
        {
            let mut wdt = Watchdog::open(&paths).unwrap();
            assert!(!wdt.is_disarmed());
            wdt.keepalive().unwrap();
            wdt.keepalive().unwrap();
        }

        let content = fs::read_to_string(&wdt_path).unwrap();
        assert_eq!(content, "11V");
    }

    #[test]
    fn explicit_disarm_is_idempotent_and_blocks_further_keepalive() {
        let tmp = TempDir::new("wdt-disarm");
        let wdt_path = tmp.path().join("watchdog");
        fs::write(&wdt_path, b"").unwrap();

        {
            let mut wdt = Watchdog::open_path(&wdt_path).unwrap();
            wdt.keepalive().unwrap();
            wdt.disarm().unwrap();
            wdt.disarm().unwrap();
            assert!(wdt.is_disarmed());
            assert!(matches!(
                wdt.keepalive(),
                Err(BoardError::InvalidArgument(_))
            ));
        }

        assert_eq!(fs::read_to_string(&wdt_path).unwrap(), "1V");
    }

    #[test]
    fn panic_unwind_still_writes_magic_close() {
        let tmp = TempDir::new("wdt-panic");
        let wdt_path = tmp.path().join("watchdog");
        fs::write(&wdt_path, b"").unwrap();

        let res = catch_unwind(AssertUnwindSafe(|| {
            let mut wdt = Watchdog::open_path(&wdt_path).unwrap();
            wdt.keepalive().unwrap();
            panic!("simulated daemon panic");
        }));

        assert!(res.is_err());
        assert_eq!(fs::read_to_string(&wdt_path).unwrap(), "1V");
    }

    #[test]
    fn set_timeout_rejects_zero() {
        let tmp = TempDir::new("wdt-zero");
        let wdt_path = tmp.path().join("watchdog");
        fs::write(&wdt_path, b"").unwrap();
        let wdt = Watchdog::open_path(&wdt_path).unwrap();
        assert!(matches!(
            wdt.set_timeout(0),
            Err(BoardError::InvalidArgument(_))
        ));
    }
}
