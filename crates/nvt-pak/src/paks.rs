//! Cleanroom v2 `.paks` multi-board firmware container encoder and constant-RAM
//! streaming verifier (`PAKS` / `REOL` -> `BDID` -> `IMGS`).
//!
//! Strictly derived from `abi-spec/01-system.md` (`[V]`):
//! - All multi-byte integers are little-endian.
//! - All three CRC32 layers (outer `.paks`, per-board `BDID`, per-image `IMGS`)
//!   use the same un-inverted IEEE 802.3 CRC32 (`init = 0`, `xorout = 0`).

use std::fmt;
use std::io::{self, Read, Write};

use crate::crc32::UninvertedCrc32;
use crate::format::{
    MAGIC_BCL1, MAGIC_FDT, MAGIC_SQUASHFS, MAGIC_UBI, MAGIC_UIMAGE, PAK_MAGIC_OFFLINE,
    PAK_MAGIC_STANDARD, PayloadFormat,
};

/// Standard v2 `.paks` outer magic (`0x5041_4b53`, `"PAKS"` little-endian). `[V]`
pub const PAKS_MAGIC_STANDARD: u32 = 0x5041_4b53;

/// Alternate v2 `.paks` outer magic (`0x5245_4f4c`, `"REOL"` little-endian). `[V]`
pub const PAKS_MAGIC_REOL: u32 = 0x5245_4f4c;

/// Board record header magic (`0x4244_4944`, `"BDID"` little-endian). `[V]`
pub const PAKS_BOARD_MAGIC: u32 = 0x4244_4944;

/// Image record header magic (`0x494d_4753`, `"IMGS"` little-endian). `[V]`
pub const PAKS_IMAGE_MAGIC: u32 = 0x494d_4753;

/// Fixed outer `.paks` header length (`0x14` = 20 bytes). `[V]`
pub const PAKS_HEADER_LEN: usize = 0x14;

/// Fixed board record header length (`0x54` = 84 bytes). `[V]`
pub const PAKS_BOARD_HEADER_LEN: usize = 0x54;

/// Number of board header bytes covered by board `crc32` (`+0x08..0x54` = `0x4c` = 76 bytes). `[V]`
pub const PAKS_BOARD_CRC_HEADER_LEN: usize = PAKS_BOARD_HEADER_LEN - 8;

/// Fixed image record header length (`0x58` = 88 bytes). `[V]`
pub const PAKS_IMAGE_HEADER_LEN: usize = 0x58;

/// Fixed length of `board_id` NUL-terminated buffer in `BDID` header (`+0x08..+0x28`). `[V-NT18-REF]`
pub const PAKS_BOARD_ID_LEN: usize = 32;

/// Fixed length of `board_version` NUL-terminated buffer in `BDID` header (`+0x28..+0x48`). `[V-NT18-REF]`
pub const PAKS_BOARD_VERSION_LEN: usize = 32;

/// Fixed length of `name` NUL-terminated buffer in `IMGS` header. `[V]`
pub const PAKS_IMAGE_NAME_LEN: usize = 32;

/// Fixed length of `version` NUL-terminated buffer in `IMGS` header. `[V]`
pub const PAKS_IMAGE_VERSION_LEN: usize = 32;

/// `dst_addr` sentinel indicating an external (non-flash) MCU payload. `[V]`
pub const PAKS_DST_ADDR_EXTERNAL_MCU: u32 = 0xffff_ffff;

/// Upper bound on board records accepted in a single `.paks` container (DoS guard).
pub const PAKS_MAX_BOARDS: u32 = 256;

/// Upper bound on image records accepted per board section (DoS guard).
pub const PAKS_MAX_IMAGES_PER_BOARD: u32 = 64;

/// Upper bound on any single `ext_len` extension header (16 MiB DoS guard).
pub const PAKS_MAX_EXT_LEN: u32 = 16 * 1024 * 1024;

const STREAM_BUF_LEN: usize = 64 * 1024;

const _: () = {
    assert!(PAKS_HEADER_LEN == 20);
    assert!(PAKS_BOARD_HEADER_LEN == 84);
    assert!(PAKS_BOARD_CRC_HEADER_LEN == 0x4c);
    assert!(PAKS_IMAGE_HEADER_LEN == 88);
    assert!(
        4 + 4 + PAKS_BOARD_ID_LEN + PAKS_BOARD_VERSION_LEN + 4 + 4 + 4 == PAKS_BOARD_HEADER_LEN
    );
    assert!(
        4 + 4 + PAKS_IMAGE_NAME_LEN + PAKS_IMAGE_VERSION_LEN + 4 + 4 + 4 + 4
            == PAKS_IMAGE_HEADER_LEN
    );
};

/// Container format detected from the first 4 little-endian magic bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContainerKind {
    /// Legacy v1 `.pak` (`0x3272_5913` or `0x3272_5923`).
    V1Pak,
    /// Multi-board v2 `.paks` (`0x5041_4b53` or `0x5245_4f4c`).
    V2Paks,
    /// Unrecognized leading magic word.
    Unknown(u32),
}

/// Inspect the first 4 bytes of a container to distinguish v1 `.pak` from v2 `.paks`.
#[inline]
pub const fn detect_container_magic(first4: [u8; 4]) -> ContainerKind {
    let magic = u32::from_le_bytes(first4);
    match magic {
        PAK_MAGIC_STANDARD | PAK_MAGIC_OFFLINE => ContainerKind::V1Pak,
        PAKS_MAGIC_STANDARD | PAKS_MAGIC_REOL => ContainerKind::V2Paks,
        other => ContainerKind::Unknown(other),
    }
}

/// Errors returned by v2 `.paks` building or verification.
#[derive(Debug)]
pub enum PaksError {
    Io(io::Error),
    Truncated {
        context: &'static str,
        expected: u64,
        actual: u64,
    },
    TrailingBytes {
        extra_sample_len: usize,
    },
    InvalidOuterMagic(u32),
    InvalidBoardMagic {
        board_index: usize,
        got: u32,
    },
    InvalidImageMagic {
        board_index: usize,
        image_index: usize,
        got: u32,
    },
    OuterCrcMismatch {
        expected: u32,
        actual: u32,
    },
    BoardCrcMismatch {
        board_index: usize,
        board_id: String,
        expected: u32,
        actual: u32,
    },
    ImageCrcMismatch {
        board_index: usize,
        board_id: String,
        image_index: usize,
        name: String,
        expected: u32,
        actual: u32,
    },
    InvalidCount {
        field: &'static str,
        value: u32,
        max: u32,
    },
    ExtLenTooLarge {
        context: &'static str,
        value: u32,
        max: u32,
    },
    StringTooLong {
        field: &'static str,
        max: usize,
    },
    EmptyString {
        field: &'static str,
    },
    EmbeddedNul {
        field: &'static str,
    },
    InvalidUtf8 {
        field: &'static str,
    },
    EmptyPayload {
        board_id: String,
        name: String,
    },
    ZeroPartitionSize {
        board_id: String,
        name: String,
        dst_addr: u32,
    },
    PayloadTooLarge {
        board_id: String,
        name: String,
        size: u64,
        partition_size: u32,
    },
    BoardDataSizeMismatch {
        board_index: usize,
        board_id: String,
        expected: u32,
        actual: u64,
    },
    PayloadTooShort {
        name: String,
        size: usize,
    },
    InvalidPayloadMagic {
        name: String,
        expected: &'static str,
        got: [u8; 4],
    },
    SizeOverflow(&'static str),
}

impl fmt::Display for PaksError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::Truncated {
                context,
                expected,
                actual,
            } => write!(
                f,
                "truncated v2 .paks while reading {context}: expected {expected} B, got {actual} B"
            ),
            Self::TrailingBytes { extra_sample_len } => write!(
                f,
                "v2 .paks has unexpected trailing bytes ({extra_sample_len}+ B) after final board record"
            ),
            Self::InvalidOuterMagic(m) => write!(
                f,
                "invalid v2 .paks magic 0x{m:08x} (expected 0x{PAKS_MAGIC_STANDARD:08x} or 0x{PAKS_MAGIC_REOL:08x})"
            ),
            Self::InvalidBoardMagic { board_index, got } => write!(
                f,
                "board[{board_index}] invalid magic 0x{got:08x} (expected 0x{PAKS_BOARD_MAGIC:08x})"
            ),
            Self::InvalidImageMagic {
                board_index,
                image_index,
                got,
            } => write!(
                f,
                "board[{board_index}].image[{image_index}] invalid magic 0x{got:08x} (expected 0x{PAKS_IMAGE_MAGIC:08x})"
            ),
            Self::OuterCrcMismatch { expected, actual } => write!(
                f,
                "outer .paks CRC32 mismatch: header has 0x{expected:08x}, computed 0x{actual:08x}"
            ),
            Self::BoardCrcMismatch {
                board_index,
                board_id,
                expected,
                actual,
            } => write!(
                f,
                "board[{board_index}] ({board_id:?}) CRC32 mismatch: header has 0x{expected:08x}, computed 0x{actual:08x}"
            ),
            Self::ImageCrcMismatch {
                board_index,
                board_id,
                image_index,
                name,
                expected,
                actual,
            } => write!(
                f,
                "board[{board_index}] ({board_id:?}) image[{image_index}] ({name:?}) CRC32 mismatch: header has 0x{expected:08x}, computed 0x{actual:08x}"
            ),
            Self::InvalidCount { field, value, max } => {
                write!(f, "invalid {field} count {value} (expected 1..={max})")
            }
            Self::ExtLenTooLarge {
                context,
                value,
                max,
            } => write!(f, "{context} ext_len {value} exceeds limit {max}"),
            Self::StringTooLong { field, max } => {
                write!(
                    f,
                    "{field} exceeds maximum length of {max} bytes (including NUL)"
                )
            }
            Self::EmptyString { field } => write!(f, "{field} must not be empty"),
            Self::EmbeddedNul { field } => write!(f, "{field} must not contain NUL bytes"),
            Self::InvalidUtf8 { field } => write!(f, "{field} contains invalid UTF-8"),
            Self::EmptyPayload { board_id, name } => {
                write!(f, "board {board_id:?} image {name:?} has empty payload")
            }
            Self::ZeroPartitionSize {
                board_id,
                name,
                dst_addr,
            } => write!(
                f,
                "board {board_id:?} flash image {name:?} (dst_addr=0x{dst_addr:08x}) has partition_size=0"
            ),
            Self::PayloadTooLarge {
                board_id,
                name,
                size,
                partition_size,
            } => write!(
                f,
                "board {board_id:?} image {name:?} payload ({size} B) exceeds partition_size ({partition_size} B / 0x{partition_size:x})"
            ),
            Self::BoardDataSizeMismatch {
                board_index,
                board_id,
                expected,
                actual,
            } => write!(
                f,
                "board[{board_index}] ({board_id:?}) data_size mismatch: header declares {expected} B, image records span {actual} B"
            ),
            Self::PayloadTooShort { name, size } => {
                write!(f, "image {name:?} payload too short ({size} B < 4 B)")
            }
            Self::InvalidPayloadMagic {
                name,
                expected,
                got,
            } => write!(
                f,
                "image {name:?} has invalid payload magic {:02x} {:02x} {:02x} {:02x} (expected {expected})",
                got[0], got[1], got[2], got[3]
            ),
            Self::SizeOverflow(ctx) => write!(f, "size overflow computing {ctx}"),
        }
    }
}

impl std::error::Error for PaksError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for PaksError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// Outer v2 `.paks` container header (`0x14` = 20 bytes). `[V]`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PaksOuterHeader {
    pub magic: u32,
    pub crc32: u32,
    pub version_flags: u32,
    pub bd_num: u32,
    pub ext_len: u32,
}

impl PaksOuterHeader {
    pub fn to_bytes(&self) -> [u8; PAKS_HEADER_LEN] {
        let mut buf = [0u8; PAKS_HEADER_LEN];
        buf[0x00..0x04].copy_from_slice(&self.magic.to_le_bytes());
        buf[0x04..0x08].copy_from_slice(&self.crc32.to_le_bytes());
        buf[0x08..0x0c].copy_from_slice(&self.version_flags.to_le_bytes());
        buf[0x0c..0x10].copy_from_slice(&self.bd_num.to_le_bytes());
        buf[0x10..0x14].copy_from_slice(&self.ext_len.to_le_bytes());
        buf
    }

    pub fn from_bytes(buf: &[u8; PAKS_HEADER_LEN]) -> Result<Self, PaksError> {
        let magic = read_u32_le(buf, 0x00);
        if magic != PAKS_MAGIC_STANDARD && magic != PAKS_MAGIC_REOL {
            return Err(PaksError::InvalidOuterMagic(magic));
        }
        let crc32 = read_u32_le(buf, 0x04);
        let version_flags = read_u32_le(buf, 0x08);
        let bd_num = read_u32_le(buf, 0x0c);
        let ext_len = read_u32_le(buf, 0x10);
        if bd_num == 0 || bd_num > PAKS_MAX_BOARDS {
            return Err(PaksError::InvalidCount {
                field: "bd_num",
                value: bd_num,
                max: PAKS_MAX_BOARDS,
            });
        }
        if ext_len > PAKS_MAX_EXT_LEN {
            return Err(PaksError::ExtLenTooLarge {
                context: "outer .paks header",
                value: ext_len,
                max: PAKS_MAX_EXT_LEN,
            });
        }
        Ok(Self {
            magic,
            crc32,
            version_flags,
            bd_num,
            ext_len,
        })
    }
}

/// Per-board record header (`0x54` = 84 bytes, magic `"BDID"` / wire `"DIDB"`). `[V-NT18-REF]`
///
/// The 64 bytes at `+0x08..+0x48` hold two 32-byte NUL-padded ASCII strings:
/// `board_id` (`+0x08..+0x28`) and `board_version` (`+0x28..+0x48`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PaksBoardHeader {
    pub magic: u32,
    pub crc32: u32,
    pub board_id: String,
    pub board_version: String,
    pub data_size: u32,
    pub img_num: u32,
    pub ext_len: u32,
}

impl PaksBoardHeader {
    pub fn to_bytes(&self) -> Result<[u8; PAKS_BOARD_HEADER_LEN], PaksError> {
        let mut buf = [0u8; PAKS_BOARD_HEADER_LEN];
        buf[0x00..0x04].copy_from_slice(&self.magic.to_le_bytes());
        buf[0x04..0x08].copy_from_slice(&self.crc32.to_le_bytes());
        write_cstr(&mut buf[0x08..0x28], &self.board_id, "board_id", false)?;
        write_cstr(
            &mut buf[0x28..0x48],
            &self.board_version,
            "board_version",
            true,
        )?;
        buf[0x48..0x4c].copy_from_slice(&self.data_size.to_le_bytes());
        buf[0x4c..0x50].copy_from_slice(&self.img_num.to_le_bytes());
        buf[0x50..0x54].copy_from_slice(&self.ext_len.to_le_bytes());
        Ok(buf)
    }

    pub fn from_bytes(
        board_index: usize,
        buf: &[u8; PAKS_BOARD_HEADER_LEN],
    ) -> Result<Self, PaksError> {
        let magic = read_u32_le(buf, 0x00);
        if magic != PAKS_BOARD_MAGIC {
            return Err(PaksError::InvalidBoardMagic {
                board_index,
                got: magic,
            });
        }
        let crc32 = read_u32_le(buf, 0x04);
        let board_id = decode_cstr(&buf[0x08..0x28], "board_id")?;
        if board_id.is_empty() {
            return Err(PaksError::EmptyString { field: "board_id" });
        }
        let board_version = decode_cstr(&buf[0x28..0x48], "board_version")?;
        let data_size = read_u32_le(buf, 0x48);
        let img_num = read_u32_le(buf, 0x4c);
        let ext_len = read_u32_le(buf, 0x50);
        if img_num == 0 || img_num > PAKS_MAX_IMAGES_PER_BOARD {
            return Err(PaksError::InvalidCount {
                field: "img_num",
                value: img_num,
                max: PAKS_MAX_IMAGES_PER_BOARD,
            });
        }
        if ext_len > PAKS_MAX_EXT_LEN {
            return Err(PaksError::ExtLenTooLarge {
                context: "board header",
                value: ext_len,
                max: PAKS_MAX_EXT_LEN,
            });
        }
        Ok(Self {
            magic,
            crc32,
            board_id,
            board_version,
            data_size,
            img_num,
            ext_len,
        })
    }
}

/// Per-image record header (`0x58` = 88 bytes, magic `"IMGS"`). `[V]`
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PaksImageHeader {
    pub magic: u32,
    pub crc32: u32,
    pub name: String,
    pub version: String,
    pub size: u32,
    pub dst_addr: u32,
    pub partition_size: u32,
    pub ext_len: u32,
}

impl PaksImageHeader {
    pub fn to_bytes(&self) -> Result<[u8; PAKS_IMAGE_HEADER_LEN], PaksError> {
        let mut buf = [0u8; PAKS_IMAGE_HEADER_LEN];
        buf[0x00..0x04].copy_from_slice(&self.magic.to_le_bytes());
        buf[0x04..0x08].copy_from_slice(&self.crc32.to_le_bytes());
        write_cstr(&mut buf[0x08..0x28], &self.name, "image.name", false)?;
        write_cstr(&mut buf[0x28..0x48], &self.version, "image.version", true)?;
        buf[0x48..0x4c].copy_from_slice(&self.size.to_le_bytes());
        buf[0x4c..0x50].copy_from_slice(&self.dst_addr.to_le_bytes());
        buf[0x50..0x54].copy_from_slice(&self.partition_size.to_le_bytes());
        buf[0x54..0x58].copy_from_slice(&self.ext_len.to_le_bytes());
        Ok(buf)
    }

    pub fn from_bytes(
        board_index: usize,
        image_index: usize,
        buf: &[u8; PAKS_IMAGE_HEADER_LEN],
    ) -> Result<Self, PaksError> {
        let magic = read_u32_le(buf, 0x00);
        if magic != PAKS_IMAGE_MAGIC {
            return Err(PaksError::InvalidImageMagic {
                board_index,
                image_index,
                got: magic,
            });
        }
        let crc32 = read_u32_le(buf, 0x04);
        let name = decode_cstr(&buf[0x08..0x28], "image.name")?;
        if name.is_empty() {
            return Err(PaksError::EmptyString {
                field: "image.name",
            });
        }
        let version = decode_cstr(&buf[0x28..0x48], "image.version")?;
        let size = read_u32_le(buf, 0x48);
        let dst_addr = read_u32_le(buf, 0x4c);
        let partition_size = read_u32_le(buf, 0x50);
        let ext_len = read_u32_le(buf, 0x54);
        if ext_len > PAKS_MAX_EXT_LEN {
            return Err(PaksError::ExtLenTooLarge {
                context: "image header",
                value: ext_len,
                max: PAKS_MAX_EXT_LEN,
            });
        }
        Ok(Self {
            magic,
            crc32,
            name,
            version,
            size,
            dst_addr,
            partition_size,
            ext_len,
        })
    }
}

/// Verified image entry inside a verified v2 `.paks` board section.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedPaksImage {
    pub index: usize,
    pub header: PaksImageHeader,
    pub payload_offset: u64,
    pub format: PayloadFormat,
    pub computed_crc32: u32,
}

/// Verified board section inside a verified v2 `.paks` container.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedPaksBoard {
    pub index: usize,
    pub header: PaksBoardHeader,
    pub record_offset: u64,
    pub computed_crc32: u32,
    pub images: Vec<VerifiedPaksImage>,
}

/// Result of verifying a complete v2 `.paks` container.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedPaks {
    pub header: PaksOuterHeader,
    pub total_size: u64,
    pub computed_crc32: u32,
    pub boards: Vec<VerifiedPaksBoard>,
}

/// Input specification for a single image record inside a [`PaksBoardBuilder`].
#[derive(Debug, Clone)]
pub struct PaksImageInput {
    pub name: String,
    pub version: String,
    pub dst_addr: u32,
    pub partition_size: u32,
    pub ext: Vec<u8>,
    pub payload: Vec<u8>,
}

impl PaksImageInput {
    pub fn new(
        name: impl Into<String>,
        version: impl Into<String>,
        dst_addr: u32,
        partition_size: u32,
        payload: Vec<u8>,
    ) -> Self {
        Self {
            name: name.into(),
            version: version.into(),
            dst_addr,
            partition_size,
            ext: Vec::new(),
            payload,
        }
    }

    pub fn with_ext(mut self, ext: Vec<u8>) -> Self {
        self.ext = ext;
        self
    }
}

/// Builder for a single `BDID` board section inside [`PaksBuilder`].
#[derive(Debug, Clone)]
pub struct PaksBoardBuilder {
    pub board_id: String,
    pub board_version: String,
    pub ext: Vec<u8>,
    pub images: Vec<PaksImageInput>,
}

impl PaksBoardBuilder {
    pub fn new(board_id: impl Into<String>) -> Self {
        Self {
            board_id: board_id.into(),
            board_version: String::new(),
            ext: Vec::new(),
            images: Vec::new(),
        }
    }

    pub fn with_board_version(mut self, version: impl Into<String>) -> Self {
        self.board_version = version.into();
        self
    }

    pub fn with_ext(mut self, ext: Vec<u8>) -> Self {
        self.ext = ext;
        self
    }

    pub fn add_image(&mut self, image: PaksImageInput) -> &mut Self {
        self.images.push(image);
        self
    }
}

/// Builder for cleanroom v2 `.paks` multi-board firmware containers.
///
/// Computes exact nested un-inverted IEEE 802.3 CRC32 checksums from inside out:
/// image payload CRC32 -> board section CRC32 -> outer `.paks` CRC32.
///
/// By default, outer header `+0x08` (`version_flags`) is populated with the exact
/// total `.paks` byte length, matching `IPC_NT18` `v3.2.0` (`[V-NT18-REF]`); call
/// [`PaksBuilder::with_version_flags`] to override it explicitly.
#[derive(Debug, Clone)]
pub struct PaksBuilder {
    magic: u32,
    version_flags_override: Option<u32>,
    ext: Vec<u8>,
    boards: Vec<PaksBoardBuilder>,
}

impl Default for PaksBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl PaksBuilder {
    pub fn new() -> Self {
        Self {
            magic: PAKS_MAGIC_STANDARD,
            version_flags_override: None,
            ext: Vec::new(),
            boards: Vec::new(),
        }
    }

    pub fn with_magic(mut self, magic: u32) -> Result<Self, PaksError> {
        if magic != PAKS_MAGIC_STANDARD && magic != PAKS_MAGIC_REOL {
            return Err(PaksError::InvalidOuterMagic(magic));
        }
        self.magic = magic;
        Ok(self)
    }

    pub fn with_version_flags(mut self, version_flags: u32) -> Self {
        self.version_flags_override = Some(version_flags);
        self
    }

    pub fn with_ext(mut self, ext: Vec<u8>) -> Result<Self, PaksError> {
        let len = u32::try_from(ext.len()).map_err(|_| PaksError::SizeOverflow("outer ext_len"))?;
        if len > PAKS_MAX_EXT_LEN {
            return Err(PaksError::ExtLenTooLarge {
                context: "outer .paks header",
                value: len,
                max: PAKS_MAX_EXT_LEN,
            });
        }
        self.ext = ext;
        Ok(self)
    }

    pub fn add_board(&mut self, board: PaksBoardBuilder) -> &mut Self {
        self.boards.push(board);
        self
    }

    /// Encode the complete v2 `.paks` image into an in-memory buffer.
    pub fn build_vec(&self) -> Result<(Vec<u8>, VerifiedPaks), PaksError> {
        let mut out = Vec::new();
        let verified = self.write_to(&mut out)?;
        Ok((out, verified))
    }

    /// Validate all sections, compute nested CRC32s, and stream the `.paks` container to `writer`.
    pub fn write_to<W: Write>(&self, writer: &mut W) -> Result<VerifiedPaks, PaksError> {
        let bd_num =
            u32::try_from(self.boards.len()).map_err(|_| PaksError::SizeOverflow("bd_num"))?;
        if bd_num == 0 || bd_num > PAKS_MAX_BOARDS {
            return Err(PaksError::InvalidCount {
                field: "bd_num",
                value: bd_num,
                max: PAKS_MAX_BOARDS,
            });
        }
        let outer_ext_len =
            u32::try_from(self.ext.len()).map_err(|_| PaksError::SizeOverflow("outer ext_len"))?;
        if outer_ext_len > PAKS_MAX_EXT_LEN {
            return Err(PaksError::ExtLenTooLarge {
                context: "outer .paks header",
                value: outer_ext_len,
                max: PAKS_MAX_EXT_LEN,
            });
        }

        // Pre-validate and encode per-board and per-image headers so every CRC layer is exact
        // before writing the outer header.
        struct PreparedImage<'a> {
            header: PaksImageHeader,
            header_bytes: [u8; PAKS_IMAGE_HEADER_LEN],
            ext: &'a [u8],
            payload: &'a [u8],
            format: PayloadFormat,
        }
        struct PreparedBoard<'a> {
            header: PaksBoardHeader,
            header_bytes: [u8; PAKS_BOARD_HEADER_LEN],
            ext: &'a [u8],
            images: Vec<PreparedImage<'a>>,
        }

        let mut prepared_boards = Vec::with_capacity(self.boards.len());
        let mut total_size: u64 = (PAKS_HEADER_LEN as u64)
            .checked_add(u64::from(outer_ext_len))
            .ok_or(PaksError::SizeOverflow("outer header"))?;

        for board in &self.boards {
            validate_cstr_input(&board.board_id, PAKS_BOARD_ID_LEN, "board_id", false)?;
            validate_cstr_input(
                &board.board_version,
                PAKS_BOARD_VERSION_LEN,
                "board_version",
                true,
            )?;
            let img_num = u32::try_from(board.images.len())
                .map_err(|_| PaksError::SizeOverflow("img_num"))?;
            if img_num == 0 || img_num > PAKS_MAX_IMAGES_PER_BOARD {
                return Err(PaksError::InvalidCount {
                    field: "img_num",
                    value: img_num,
                    max: PAKS_MAX_IMAGES_PER_BOARD,
                });
            }
            let bd_ext_len = u32::try_from(board.ext.len())
                .map_err(|_| PaksError::SizeOverflow("board ext_len"))?;
            if bd_ext_len > PAKS_MAX_EXT_LEN {
                return Err(PaksError::ExtLenTooLarge {
                    context: "board header",
                    value: bd_ext_len,
                    max: PAKS_MAX_EXT_LEN,
                });
            }

            let mut prepared_images = Vec::with_capacity(board.images.len());
            let mut data_size_u64: u64 = 0;

            for img in &board.images {
                validate_cstr_input(&img.name, PAKS_IMAGE_NAME_LEN, "image.name", false)?;
                validate_cstr_input(&img.version, PAKS_IMAGE_VERSION_LEN, "image.version", true)?;
                if img.payload.is_empty() {
                    return Err(PaksError::EmptyPayload {
                        board_id: board.board_id.clone(),
                        name: img.name.clone(),
                    });
                }
                let size_u32 = u32::try_from(img.payload.len())
                    .map_err(|_| PaksError::SizeOverflow("image payload size"))?;
                validate_image_bounds(
                    &board.board_id,
                    &img.name,
                    size_u32,
                    img.dst_addr,
                    img.partition_size,
                )?;
                let img_ext_len = u32::try_from(img.ext.len())
                    .map_err(|_| PaksError::SizeOverflow("image ext_len"))?;
                if img_ext_len > PAKS_MAX_EXT_LEN {
                    return Err(PaksError::ExtLenTooLarge {
                        context: "image header",
                        value: img_ext_len,
                        max: PAKS_MAX_EXT_LEN,
                    });
                }
                let format = validate_paks_payload_magic(&img.name, &img.payload)?;

                // Image CRC32 covers the `size` payload bytes starting after `0x58 + ext_len`.
                let mut img_crc = UninvertedCrc32::new();
                img_crc.update(&img.payload);
                let img_crc_val = img_crc.finalize();

                let header = PaksImageHeader {
                    magic: PAKS_IMAGE_MAGIC,
                    crc32: img_crc_val,
                    name: img.name.clone(),
                    version: img.version.clone(),
                    size: size_u32,
                    dst_addr: img.dst_addr,
                    partition_size: img.partition_size,
                    ext_len: img_ext_len,
                };
                let header_bytes = header.to_bytes()?;

                data_size_u64 = data_size_u64
                    .checked_add(PAKS_IMAGE_HEADER_LEN as u64)
                    .and_then(|v| v.checked_add(u64::from(img_ext_len)))
                    .and_then(|v| v.checked_add(u64::from(size_u32)))
                    .ok_or(PaksError::SizeOverflow("board data_size"))?;

                prepared_images.push(PreparedImage {
                    header,
                    header_bytes,
                    ext: &img.ext,
                    payload: &img.payload,
                    format,
                });
            }

            let data_size = u32::try_from(data_size_u64)
                .map_err(|_| PaksError::SizeOverflow("board data_size"))?;

            let mut bd_header = PaksBoardHeader {
                magic: PAKS_BOARD_MAGIC,
                crc32: 0,
                board_id: board.board_id.clone(),
                board_version: board.board_version.clone(),
                data_size,
                img_num,
                ext_len: bd_ext_len,
            };
            let mut bd_header_bytes = bd_header.to_bytes()?;

            // Board CRC32 covers `0x4c + ext_len + data_size` bytes starting at `+0x08`.
            let mut bd_crc = UninvertedCrc32::new();
            bd_crc.update(&bd_header_bytes[0x08..PAKS_BOARD_HEADER_LEN]);
            bd_crc.update(&board.ext);
            for img in &prepared_images {
                bd_crc.update(&img.header_bytes);
                bd_crc.update(img.ext);
                bd_crc.update(img.payload);
            }
            let bd_crc_val = bd_crc.finalize();
            bd_header.crc32 = bd_crc_val;
            bd_header_bytes[0x04..0x08].copy_from_slice(&bd_crc_val.to_le_bytes());

            total_size = total_size
                .checked_add(PAKS_BOARD_HEADER_LEN as u64)
                .and_then(|v| v.checked_add(u64::from(bd_ext_len)))
                .and_then(|v| v.checked_add(u64::from(data_size)))
                .ok_or(PaksError::SizeOverflow("total .paks size"))?;

            prepared_boards.push(PreparedBoard {
                header: bd_header,
                header_bytes: bd_header_bytes,
                ext: &board.ext,
                images: prepared_images,
            });
        }

        // Outer CRC32 covers bytes `+0x08..EOF`.
        let outer_version_flags = match self.version_flags_override {
            Some(v) => v,
            None => u32::try_from(total_size)
                .map_err(|_| PaksError::SizeOverflow("outer total_size"))?,
        };
        let mut outer_header = PaksOuterHeader {
            magic: self.magic,
            crc32: 0,
            version_flags: outer_version_flags,
            bd_num,
            ext_len: outer_ext_len,
        };
        let mut outer_bytes = outer_header.to_bytes();
        let mut outer_crc = UninvertedCrc32::new();
        outer_crc.update(&outer_bytes[0x08..PAKS_HEADER_LEN]);
        outer_crc.update(&self.ext);
        for bd in &prepared_boards {
            outer_crc.update(&bd.header_bytes);
            outer_crc.update(bd.ext);
            for img in &bd.images {
                outer_crc.update(&img.header_bytes);
                outer_crc.update(img.ext);
                outer_crc.update(img.payload);
            }
        }
        let outer_crc_val = outer_crc.finalize();
        outer_header.crc32 = outer_crc_val;
        outer_bytes[0x04..0x08].copy_from_slice(&outer_crc_val.to_le_bytes());

        // Stream container out and record exact offsets for the VerifiedPaks summary.
        writer.write_all(&outer_bytes)?;
        writer.write_all(&self.ext)?;

        let mut offset: u64 = (PAKS_HEADER_LEN as u64) + u64::from(outer_ext_len);
        let mut verified_boards = Vec::with_capacity(prepared_boards.len());
        for (bd_idx, bd) in prepared_boards.into_iter().enumerate() {
            let record_offset = offset;
            writer.write_all(&bd.header_bytes)?;
            writer.write_all(bd.ext)?;
            offset += (PAKS_BOARD_HEADER_LEN as u64) + u64::from(bd.header.ext_len);

            let mut verified_images = Vec::with_capacity(bd.images.len());
            for (img_idx, img) in bd.images.into_iter().enumerate() {
                writer.write_all(&img.header_bytes)?;
                writer.write_all(img.ext)?;
                let payload_offset =
                    offset + (PAKS_IMAGE_HEADER_LEN as u64) + u64::from(img.header.ext_len);
                writer.write_all(img.payload)?;
                offset = payload_offset + u64::from(img.header.size);

                verified_images.push(VerifiedPaksImage {
                    index: img_idx,
                    computed_crc32: img.header.crc32,
                    header: img.header,
                    payload_offset,
                    format: img.format,
                });
            }

            verified_boards.push(VerifiedPaksBoard {
                index: bd_idx,
                computed_crc32: bd.header.crc32,
                header: bd.header,
                record_offset,
                images: verified_images,
            });
        }

        debug_assert_eq!(offset, total_size);

        Ok(VerifiedPaks {
            header: outer_header,
            total_size,
            computed_crc32: outer_crc_val,
            boards: verified_boards,
        })
    }
}

/// Verify an in-memory v2 `.paks` container (magics, bounds, all 3 CRC32 layers, payload magics).
pub fn verify_paks_bytes(data: &[u8]) -> Result<VerifiedPaks, PaksError> {
    let mut slice = data;
    verify_paks_reader(&mut slice)
}

/// Verify a v2 `.paks` container from any [`Read`] stream using constant ~64 KiB RAM.
///
/// Validates:
/// 1. Outer header magic (`PAKS` / `REOL`), bounded `bd_num` / `ext_len`, and outer CRC32 (`+0x08..EOF`).
/// 2. Every board record magic (`BDID`), non-empty `board_id`, exact `data_size` byte accounting,
///    and board CRC32 (`0x4c + ext_len + data_size` starting at `+0x08`).
/// 3. Every image record magic (`IMGS`), non-empty `name`, partition size bounds, payload magic
///    (`UBI#` / `FDT` / `uImage` / `BCL1`), and image CRC32 (over `size` payload bytes after `0x58 + ext_len`).
/// 4. Strict EOF after the final board record (no unverified trailing bytes).
pub fn verify_paks_reader<R: Read>(reader: &mut R) -> Result<VerifiedPaks, PaksError> {
    let mut outer_buf = [0u8; PAKS_HEADER_LEN];
    read_exact_counted(reader, &mut outer_buf, "outer .paks header")?;
    let outer_header = PaksOuterHeader::from_bytes(&outer_buf)?;

    let mut outer_crc = UninvertedCrc32::new();
    outer_crc.update(&outer_buf[0x08..PAKS_HEADER_LEN]);

    let mut scratch = vec![0u8; STREAM_BUF_LEN];
    let mut offset: u64 = PAKS_HEADER_LEN as u64;

    if outer_header.ext_len > 0 {
        stream_and_hash(
            reader,
            u64::from(outer_header.ext_len),
            &mut scratch,
            "outer .paks ext",
            |chunk| outer_crc.update(chunk),
        )?;
        offset = offset
            .checked_add(u64::from(outer_header.ext_len))
            .ok_or(PaksError::SizeOverflow("outer ext offset"))?;
    }

    let mut boards = Vec::with_capacity(outer_header.bd_num as usize);

    for bd_idx in 0..(outer_header.bd_num as usize) {
        let record_offset = offset;
        let mut bd_buf = [0u8; PAKS_BOARD_HEADER_LEN];
        read_exact_counted(reader, &mut bd_buf, "board header")?;
        outer_crc.update(&bd_buf);
        let bd_header = PaksBoardHeader::from_bytes(bd_idx, &bd_buf)?;

        let mut bd_crc = UninvertedCrc32::new();
        bd_crc.update(&bd_buf[0x08..PAKS_BOARD_HEADER_LEN]);

        offset = offset
            .checked_add(PAKS_BOARD_HEADER_LEN as u64)
            .ok_or(PaksError::SizeOverflow("board header offset"))?;

        if bd_header.ext_len > 0 {
            stream_and_hash(
                reader,
                u64::from(bd_header.ext_len),
                &mut scratch,
                "board ext",
                |chunk| {
                    outer_crc.update(chunk);
                    bd_crc.update(chunk);
                },
            )?;
            offset = offset
                .checked_add(u64::from(bd_header.ext_len))
                .ok_or(PaksError::SizeOverflow("board ext offset"))?;
        }

        let mut board_data_consumed: u64 = 0;
        let mut images = Vec::with_capacity(bd_header.img_num as usize);

        for img_idx in 0..(bd_header.img_num as usize) {
            let mut img_buf = [0u8; PAKS_IMAGE_HEADER_LEN];
            read_exact_counted(reader, &mut img_buf, "image header")?;
            outer_crc.update(&img_buf);
            bd_crc.update(&img_buf);

            let img_header = PaksImageHeader::from_bytes(bd_idx, img_idx, &img_buf)?;
            if img_header.size == 0 {
                return Err(PaksError::EmptyPayload {
                    board_id: bd_header.board_id,
                    name: img_header.name,
                });
            }
            validate_image_bounds(
                &bd_header.board_id,
                &img_header.name,
                img_header.size,
                img_header.dst_addr,
                img_header.partition_size,
            )?;

            board_data_consumed = board_data_consumed
                .checked_add(PAKS_IMAGE_HEADER_LEN as u64)
                .ok_or(PaksError::SizeOverflow("board data_size"))?;
            offset = offset
                .checked_add(PAKS_IMAGE_HEADER_LEN as u64)
                .ok_or(PaksError::SizeOverflow("image header offset"))?;

            if img_header.ext_len > 0 {
                stream_and_hash(
                    reader,
                    u64::from(img_header.ext_len),
                    &mut scratch,
                    "image ext",
                    |chunk| {
                        outer_crc.update(chunk);
                        bd_crc.update(chunk);
                    },
                )?;
                board_data_consumed = board_data_consumed
                    .checked_add(u64::from(img_header.ext_len))
                    .ok_or(PaksError::SizeOverflow("board data_size"))?;
                offset = offset
                    .checked_add(u64::from(img_header.ext_len))
                    .ok_or(PaksError::SizeOverflow("image ext offset"))?;
            }

            let payload_offset = offset;
            let mut img_crc = UninvertedCrc32::new();
            let mut first4 = [0u8; 4];
            let mut first4_filled = 0usize;

            stream_and_hash(
                reader,
                u64::from(img_header.size),
                &mut scratch,
                "image payload",
                |chunk| {
                    if first4_filled < 4 {
                        let take = (4 - first4_filled).min(chunk.len());
                        first4[first4_filled..first4_filled + take].copy_from_slice(&chunk[..take]);
                        first4_filled += take;
                    }
                    outer_crc.update(chunk);
                    bd_crc.update(chunk);
                    img_crc.update(chunk);
                },
            )?;

            board_data_consumed = board_data_consumed
                .checked_add(u64::from(img_header.size))
                .ok_or(PaksError::SizeOverflow("board data_size"))?;
            offset = offset
                .checked_add(u64::from(img_header.size))
                .ok_or(PaksError::SizeOverflow("image payload offset"))?;

            if board_data_consumed > u64::from(bd_header.data_size) {
                return Err(PaksError::BoardDataSizeMismatch {
                    board_index: bd_idx,
                    board_id: bd_header.board_id,
                    expected: bd_header.data_size,
                    actual: board_data_consumed,
                });
            }

            let computed_img_crc = img_crc.finalize();
            if computed_img_crc != img_header.crc32 {
                return Err(PaksError::ImageCrcMismatch {
                    board_index: bd_idx,
                    board_id: bd_header.board_id,
                    image_index: img_idx,
                    name: img_header.name,
                    expected: img_header.crc32,
                    actual: computed_img_crc,
                });
            }

            let format = validate_paks_payload_magic(&img_header.name, &first4[..first4_filled])?;

            images.push(VerifiedPaksImage {
                index: img_idx,
                header: img_header,
                payload_offset,
                format,
                computed_crc32: computed_img_crc,
            });
        }

        if board_data_consumed != u64::from(bd_header.data_size) {
            return Err(PaksError::BoardDataSizeMismatch {
                board_index: bd_idx,
                board_id: bd_header.board_id,
                expected: bd_header.data_size,
                actual: board_data_consumed,
            });
        }

        let computed_bd_crc = bd_crc.finalize();
        if computed_bd_crc != bd_header.crc32 {
            return Err(PaksError::BoardCrcMismatch {
                board_index: bd_idx,
                board_id: bd_header.board_id,
                expected: bd_header.crc32,
                actual: computed_bd_crc,
            });
        }

        boards.push(VerifiedPaksBoard {
            index: bd_idx,
            header: bd_header,
            record_offset,
            computed_crc32: computed_bd_crc,
            images,
        });
    }

    // Reject unverified trailing bytes after the final board record.
    let mut tail = [0u8; 64];
    loop {
        match reader.read(&mut tail) {
            Ok(0) => break,
            Ok(n) => {
                return Err(PaksError::TrailingBytes {
                    extra_sample_len: n,
                });
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(PaksError::Io(e)),
        }
    }

    let computed_outer_crc = outer_crc.finalize();
    if computed_outer_crc != outer_header.crc32 {
        return Err(PaksError::OuterCrcMismatch {
            expected: outer_header.crc32,
            actual: computed_outer_crc,
        });
    }

    Ok(VerifiedPaks {
        header: outer_header,
        total_size: offset,
        computed_crc32: computed_outer_crc,
        boards,
    })
}

/// Validate a v2 `.paks` image's leading magic bytes according to its partition name.
pub fn validate_paks_payload_magic(name: &str, data: &[u8]) -> Result<PayloadFormat, PaksError> {
    if data.len() < 4 {
        return Err(PaksError::PayloadTooShort {
            name: name.to_owned(),
            size: data.len(),
        });
    }
    let first4: [u8; 4] = [data[0], data[1], data[2], data[3]];
    match name {
        "loader" => Ok(PayloadFormat::LoaderRaw),
        "fdt" => {
            if first4 != MAGIC_FDT {
                return Err(PaksError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "FDT (d0 0d fe ed)",
                    got: first4,
                });
            }
            Ok(PayloadFormat::Fdt)
        }
        "kernel" => {
            if first4 == MAGIC_UIMAGE {
                Ok(PayloadFormat::LegacyUImage)
            } else if first4 == MAGIC_FDT {
                Ok(PayloadFormat::Fdt)
            } else {
                Err(PaksError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "uImage (27 05 19 56) or FIT FDT (d0 0d fe ed)",
                    got: first4,
                })
            }
        }
        "rootfs" | "app" => {
            if first4 == MAGIC_UBI {
                Ok(PayloadFormat::Ubi)
            } else if first4 == MAGIC_SQUASHFS {
                Ok(PayloadFormat::SquashFs)
            } else {
                Err(PaksError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "UBI# (55 42 49 23) or SquashFS 4.0 (68 73 71 73)",
                    got: first4,
                })
            }
        }
        "uboot" => match first4 {
            MAGIC_BCL1 => Ok(PayloadFormat::Bcl1Uboot),
            MAGIC_UIMAGE => Ok(PayloadFormat::LegacyUImage),
            MAGIC_FDT => Ok(PayloadFormat::Fdt),
            _ => Ok(PayloadFormat::Other),
        },
        _ => match first4 {
            MAGIC_UBI => Ok(PayloadFormat::Ubi),
            MAGIC_SQUASHFS => Ok(PayloadFormat::SquashFs),
            MAGIC_FDT => Ok(PayloadFormat::Fdt),
            MAGIC_UIMAGE => Ok(PayloadFormat::LegacyUImage),
            MAGIC_BCL1 => Ok(PayloadFormat::Bcl1Uboot),
            _ => Ok(PayloadFormat::Other),
        },
    }
}

fn validate_image_bounds(
    board_id: &str,
    name: &str,
    size: u32,
    dst_addr: u32,
    partition_size: u32,
) -> Result<(), PaksError> {
    if dst_addr != PAKS_DST_ADDR_EXTERNAL_MCU {
        if partition_size == 0 {
            return Err(PaksError::ZeroPartitionSize {
                board_id: board_id.to_owned(),
                name: name.to_owned(),
                dst_addr,
            });
        }
        if size > partition_size {
            return Err(PaksError::PayloadTooLarge {
                board_id: board_id.to_owned(),
                name: name.to_owned(),
                size: u64::from(size),
                partition_size,
            });
        }
    } else if partition_size > 0 && size > partition_size {
        return Err(PaksError::PayloadTooLarge {
            board_id: board_id.to_owned(),
            name: name.to_owned(),
            size: u64::from(size),
            partition_size,
        });
    }
    Ok(())
}

fn validate_cstr_input(
    s: &str,
    max_len: usize,
    field: &'static str,
    allow_empty: bool,
) -> Result<(), PaksError> {
    if !allow_empty && s.is_empty() {
        return Err(PaksError::EmptyString { field });
    }
    if s.as_bytes().contains(&0) {
        return Err(PaksError::EmbeddedNul { field });
    }
    if s.len() >= max_len {
        return Err(PaksError::StringTooLong {
            field,
            max: max_len,
        });
    }
    Ok(())
}

fn write_cstr(
    dst: &mut [u8],
    s: &str,
    field: &'static str,
    allow_empty: bool,
) -> Result<(), PaksError> {
    validate_cstr_input(s, dst.len(), field, allow_empty)?;
    dst.fill(0);
    dst[..s.len()].copy_from_slice(s.as_bytes());
    Ok(())
}

fn decode_cstr(src: &[u8], field: &'static str) -> Result<String, PaksError> {
    let nul = src.iter().position(|&b| b == 0).unwrap_or(src.len());
    let s = std::str::from_utf8(&src[..nul]).map_err(|_| PaksError::InvalidUtf8 { field })?;
    Ok(s.to_owned())
}

#[inline]
fn read_u32_le(buf: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        buf[offset],
        buf[offset + 1],
        buf[offset + 2],
        buf[offset + 3],
    ])
}

fn read_exact_counted<R: Read>(
    reader: &mut R,
    buf: &mut [u8],
    context: &'static str,
) -> Result<(), PaksError> {
    let mut filled = 0usize;
    while filled < buf.len() {
        match reader.read(&mut buf[filled..]) {
            Ok(0) => {
                return Err(PaksError::Truncated {
                    context,
                    expected: buf.len() as u64,
                    actual: filled as u64,
                });
            }
            Ok(n) => filled += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(PaksError::Io(e)),
        }
    }
    Ok(())
}

fn stream_and_hash<R: Read, F: FnMut(&[u8])>(
    reader: &mut R,
    len: u64,
    scratch: &mut [u8],
    context: &'static str,
    mut on_chunk: F,
) -> Result<(), PaksError> {
    let mut remaining = len;
    let mut done = 0u64;
    while remaining > 0 {
        let want = (remaining as usize).min(scratch.len());
        match reader.read(&mut scratch[..want]) {
            Ok(0) => {
                return Err(PaksError::Truncated {
                    context,
                    expected: len,
                    actual: done,
                });
            }
            Ok(n) => {
                on_chunk(&scratch[..n]);
                done += n as u64;
                remaining -= n as u64;
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(PaksError::Io(e)),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::crc32::crc32_uninverted;

    fn fake_ubi(size: usize) -> Vec<u8> {
        let mut buf = vec![0x5au8; size];
        buf[0..4].copy_from_slice(&MAGIC_UBI);
        buf
    }

    fn fake_fdt(size: usize) -> Vec<u8> {
        let mut buf = vec![0x11u8; size];
        buf[0..4].copy_from_slice(&MAGIC_FDT);
        buf
    }

    fn fake_uimage(size: usize) -> Vec<u8> {
        let mut buf = vec![0x22u8; size];
        buf[0..4].copy_from_slice(&MAGIC_UIMAGE);
        buf
    }

    #[test]
    fn round_trip_single_board_app_only_paks_and_crc_layout() {
        let app_payload = fake_ubi(4096);
        let mut board = PaksBoardBuilder::new("IPC_NT18NA58MP");
        board.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0148_0000,
            0x00b0_0000,
            app_payload.clone(),
        ));

        let mut builder = PaksBuilder::new().with_version_flags(0x0001_0002);
        builder.add_board(board);

        let (bytes, built) = builder.build_vec().unwrap();
        let expected_len = PAKS_HEADER_LEN + PAKS_BOARD_HEADER_LEN + PAKS_IMAGE_HEADER_LEN + 4096;
        assert_eq!(bytes.len(), expected_len);
        assert_eq!(built.total_size as usize, expected_len);
        assert_eq!(
            detect_container_magic(bytes[0..4].try_into().unwrap()),
            ContainerKind::V2Paks
        );

        // Verify exact spec CRC scopes directly on the wire bytes:
        // 1) outer crc32 at +0x04 covers +0x08..EOF
        assert_eq!(read_u32_le(&bytes, 0x04), crc32_uninverted(&bytes[0x08..]));
        // 2) board crc32 at 0x14+0x04 covers 0x4c + ext_len(0) + data_size starting at 0x14+0x08
        let bd_off = PAKS_HEADER_LEN;
        assert_eq!(
            read_u32_le(&bytes, bd_off + 0x04),
            crc32_uninverted(&bytes[bd_off + 0x08..])
        );
        // 3) image crc32 at 0x14+0x54+0x04 covers `size` payload bytes starting after 0x58
        let img_off = bd_off + PAKS_BOARD_HEADER_LEN;
        let payload_off = img_off + PAKS_IMAGE_HEADER_LEN;
        assert_eq!(
            read_u32_le(&bytes, img_off + 0x04),
            crc32_uninverted(&bytes[payload_off..payload_off + 4096])
        );

        let verified = verify_paks_bytes(&bytes).unwrap();
        assert_eq!(verified, built);
        assert_eq!(verified.header.magic, PAKS_MAGIC_STANDARD);
        assert_eq!(verified.header.version_flags, 0x0001_0002);
        assert_eq!(verified.header.bd_num, 1);
        assert_eq!(verified.boards.len(), 1);
        assert_eq!(verified.boards[0].header.board_id, "IPC_NT18NA58MP");
        assert_eq!(verified.boards[0].images.len(), 1);
        assert_eq!(verified.boards[0].images[0].header.name, "app");
        assert_eq!(verified.boards[0].images[0].header.version, "v0.4.1");
        assert_eq!(verified.boards[0].images[0].format, PayloadFormat::Ubi);
        assert_eq!(
            verified.boards[0].images[0].payload_offset as usize,
            payload_off
        );
    }

    #[test]
    fn round_trip_multi_board_with_extensions_and_reol_magic() {
        let mut b0 = PaksBoardBuilder::new("IPC_NT18NA58MP").with_ext(vec![0xaa, 0xbb, 0xcc, 0xdd]);
        b0.add_image(
            PaksImageInput::new("fdt", "v1.0", 0x0004_0000, 0x0004_0000, fake_fdt(256))
                .with_ext(vec![1, 2, 3, 4]),
        );
        b0.add_image(PaksImageInput::new(
            "kernel",
            "v1.0",
            0x0018_0000,
            0x0040_0000,
            fake_uimage(1024),
        ));
        b0.add_image(PaksImageInput::new(
            "ptzmcu",
            "v2.1",
            PAKS_DST_ADDR_EXTERNAL_MCU,
            0,
            vec![0xde, 0xad, 0xbe, 0xef, 0x01, 0x02],
        ));

        let mut b1 = PaksBoardBuilder::new("IPC_56064M8MP");
        b1.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0148_0000,
            0x00b0_0000,
            fake_ubi(2048),
        ));

        let mut builder = PaksBuilder::new()
            .with_magic(PAKS_MAGIC_REOL)
            .unwrap()
            .with_ext(vec![0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80])
            .unwrap();
        builder.add_board(b0).add_board(b1);

        let (bytes, built) = builder.build_vec().unwrap();
        assert_eq!(
            detect_container_magic(bytes[0..4].try_into().unwrap()),
            ContainerKind::V2Paks
        );

        let verified = verify_paks_reader(&mut &bytes[..]).unwrap();
        assert_eq!(verified, built);
        assert_eq!(verified.header.magic, PAKS_MAGIC_REOL);
        assert_eq!(verified.boards.len(), 2);
        assert_eq!(verified.boards[0].images[0].format, PayloadFormat::Fdt);
        assert_eq!(
            verified.boards[0].images[1].format,
            PayloadFormat::LegacyUImage
        );
        assert_eq!(verified.boards[0].images[2].format, PayloadFormat::Other);
        assert_eq!(verified.boards[1].images[0].format, PayloadFormat::Ubi);
    }

    #[test]
    fn rejects_outer_board_and_image_bit_flips() {
        let mut board = PaksBoardBuilder::new("IPC_NT18NA58MP");
        board.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0148_0000,
            0x00b0_0000,
            fake_ubi(512),
        ));
        let mut builder = PaksBuilder::new();
        builder.add_board(board);
        let (orig, _) = builder.build_vec().unwrap();

        // 1. Flip a byte in the image payload -> ImageCrcMismatch (caught at innermost layer first)
        let mut flipped_img = orig.clone();
        let last = flipped_img.len() - 1;
        flipped_img[last] ^= 0x01;
        assert!(matches!(
            verify_paks_bytes(&flipped_img),
            Err(PaksError::ImageCrcMismatch { .. })
        ));

        // 2. Flip a byte in the image version string (covered by board & outer CRC, NOT image CRC) -> BoardCrcMismatch
        let mut flipped_bd = orig.clone();
        let ver_off = PAKS_HEADER_LEN + PAKS_BOARD_HEADER_LEN + 0x28;
        flipped_bd[ver_off] ^= 0x01;
        assert!(matches!(
            verify_paks_bytes(&flipped_bd),
            Err(PaksError::BoardCrcMismatch { .. })
        ));

        // 3. Flip a byte in outer version_flags (covered by outer CRC only) -> OuterCrcMismatch
        let mut flipped_outer = orig.clone();
        flipped_outer[0x08] ^= 0x01;
        assert!(matches!(
            verify_paks_bytes(&flipped_outer),
            Err(PaksError::OuterCrcMismatch { .. })
        ));
    }

    #[test]
    fn rejects_truncation_trailing_bytes_oversize_and_bad_payload_magic() {
        let mut board = PaksBoardBuilder::new("IPC_NT18NA58MP");
        board.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0148_0000,
            0x00b0_0000,
            fake_ubi(256),
        ));
        let mut builder = PaksBuilder::new();
        builder.add_board(board);
        let (orig, _) = builder.build_vec().unwrap();

        // Truncated outer header
        assert!(matches!(
            verify_paks_bytes(&orig[..12]),
            Err(PaksError::Truncated { .. })
        ));
        // Truncated payload
        assert!(matches!(
            verify_paks_bytes(&orig[..orig.len() - 10]),
            Err(PaksError::Truncated { .. })
        ));
        // Trailing unverified bytes
        let mut trailing = orig.clone();
        trailing.push(0x00);
        assert!(matches!(
            verify_paks_bytes(&trailing),
            Err(PaksError::TrailingBytes { .. })
        ));

        // Oversize payload (> partition_size) rejected at build time
        let mut over_board = PaksBoardBuilder::new("IPC_NT18NA58MP");
        over_board.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0148_0000,
            128,
            fake_ubi(256),
        ));
        let mut over_builder = PaksBuilder::new();
        over_builder.add_board(over_board);
        assert!(matches!(
            over_builder.build_vec(),
            Err(PaksError::PayloadTooLarge { .. })
        ));

        // Invalid payload magic for `app` (missing `UBI#`) rejected
        let mut bad_magic_board = PaksBoardBuilder::new("IPC_NT18NA58MP");
        bad_magic_board.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0148_0000,
            4096,
            vec![0xde, 0xad, 0xbe, 0xef, 0x00, 0x01],
        ));
        let mut bad_magic_builder = PaksBuilder::new();
        bad_magic_builder.add_board(bad_magic_board);
        assert!(matches!(
            bad_magic_builder.build_vec(),
            Err(PaksError::InvalidPayloadMagic { .. })
        ));
    }

    #[test]
    fn round_trip_nt18_squashfs_board_version_and_default_total_size() {
        let mut sqfs = vec![0x77u8; 8192];
        sqfs[0..4].copy_from_slice(&MAGIC_SQUASHFS);
        let mut board =
            PaksBoardBuilder::new("IPC_NT18NA58MP").with_board_version("v3.2.0.6399_26042741");
        board.add_image(PaksImageInput::new(
            "app",
            "v0.4.1",
            0x0698_0000,
            0x0140_0000,
            sqfs,
        ));
        let mut builder = PaksBuilder::new();
        builder.add_board(board);
        let (bytes, built) = builder.build_vec().unwrap();

        // Matches `00-ipc-nt18-family-preliminary.md` §2 `[V-NT18-REF]` wire layout byte-for-byte:
        assert_eq!(&bytes[0x00..0x04], b"SKAP");
        assert_eq!(read_u32_le(&bytes, 0x08) as usize, bytes.len()); // total_size
        assert_eq!(read_u32_le(&bytes, 0x0c), 1); // hdr_ver / bd_num
        assert_eq!(read_u32_le(&bytes, 0x10), 0); // flags / ext_len
        assert_eq!(&bytes[0x14..0x18], b"DIDB");
        assert_eq!(&bytes[0x1c..0x1c + 14], b"IPC_NT18NA58MP");
        assert_eq!(&bytes[0x3c..0x3c + 20], b"v3.2.0.6399_26042741");
        assert_eq!(read_u32_le(&bytes, 0x5c) as usize, bytes.len() - 0x68);
        assert_eq!(read_u32_le(&bytes, 0x60), 1);
        assert_eq!(&bytes[0x68..0x6c], b"SGMI");

        let verified = verify_paks_bytes(&bytes).unwrap();
        assert_eq!(verified, built);
        assert_eq!(
            verified.boards[0].header.board_version,
            "v3.2.0.6399_26042741"
        );
        assert_eq!(verified.boards[0].images[0].format, PayloadFormat::SquashFs);
    }

    #[test]
    fn detects_v1_pak_v2_paks_and_unknown_magics() {
        assert_eq!(
            detect_container_magic(PAK_MAGIC_STANDARD.to_le_bytes()),
            ContainerKind::V1Pak
        );
        assert_eq!(
            detect_container_magic(PAK_MAGIC_OFFLINE.to_le_bytes()),
            ContainerKind::V1Pak
        );
        assert_eq!(
            detect_container_magic(PAKS_MAGIC_STANDARD.to_le_bytes()),
            ContainerKind::V2Paks
        );
        assert_eq!(
            detect_container_magic(PAKS_MAGIC_REOL.to_le_bytes()),
            ContainerKind::V2Paks
        );
        assert_eq!(
            detect_container_magic([0x00, 0x11, 0x22, 0x33]),
            ContainerKind::Unknown(0x3322_1100)
        );
    }
}
