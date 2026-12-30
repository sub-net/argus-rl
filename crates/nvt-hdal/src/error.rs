//! Error types for `nvt-hdal`.

use core::fmt;

use nvt_hdal_sys::{HD_ERR_TIMEDOUT, HD_OK, HdResult, HdalLoadError};

pub type Result<T> = std::result::Result<T, HdalError>;

#[derive(Debug)]
pub enum HdalError {
    Load(HdalLoadError),
    Api { op: &'static str, code: HdResult },
    TimedOut,
    MmapFailed { phy_addr: u32, size: u32 },
    InvalidPath(String),
    InvalidConfig(&'static str),
    InvalidBitstream(&'static str),
}

impl HdalError {
    /// Returns `true` if this error represents a `pull_out_buf` timeout.
    #[inline]
    pub fn is_timeout(&self) -> bool {
        matches!(self, Self::TimedOut)
    }
}

impl fmt::Display for HdalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Load(e) => write!(f, "failed to load HDAL library: {e}"),
            Self::Api { op, code } => write!(
                f,
                "{op} failed with HD_RESULT={code} (0x{:08x})",
                *code as u32
            ),
            Self::TimedOut => write!(f, "HDAL pull_out_buf timed out"),
            Self::MmapFailed { phy_addr, size } => {
                write!(
                    f,
                    "hd_common_mem_mmap(phy=0x{phy_addr:08x}, size={size}) failed"
                )
            }
            Self::InvalidPath(p) => write!(f, "invalid library path: {p}"),
            Self::InvalidConfig(msg) => write!(f, "invalid HDAL config: {msg}"),
            Self::InvalidBitstream(msg) => write!(f, "invalid HDAL bitstream: {msg}"),
        }
    }
}

impl std::error::Error for HdalError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Load(e) => Some(e),
            _ => None,
        }
    }
}

impl From<HdalLoadError> for HdalError {
    fn from(err: HdalLoadError) -> Self {
        Self::Load(err)
    }
}

#[inline]
pub(crate) fn check(op: &'static str, code: HdResult) -> Result<()> {
    if code == HD_OK {
        Ok(())
    } else if code == HD_ERR_TIMEDOUT {
        Err(HdalError::TimedOut)
    } else {
        Err(HdalError::Api { op, code })
    }
}
