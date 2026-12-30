//! Cleanroom v1 `.pak` firmware container encoder, parser, and constant-RAM streaming verifier
//! for Novatek `IPC_56064M8MP` (Reolink RLC-820A).
//!
//! Strictly derived from `abi-spec/01-system.md`.

use std::fmt;
use std::io::{self, Read, Write};

use crate::crc32::UninvertedCrc32;
use crate::upgrade_info::{
    MTD9_FLASH_BASE, MTD9_MAX_STAGING_BYTES, MTD9_PAYLOAD_OFFSET, NAND_PEB_SIZE, UpgradeInfo,
    UpgradeInfoEntry, align_up_4, align_up_peb,
};

/// Standard v1 `.pak` magic (`0x3272_5913`, little-endian). `[V]`
pub const PAK_MAGIC_STANDARD: u32 = 0x3272_5913;

/// Offline-flag v1 `.pak` magic (`0x3272_5923`, little-endian). `[V]`
pub const PAK_MAGIC_OFFLINE: u32 = 0x3272_5923;

/// Default `board_ver` for `IPC_56064M8MP` (board ID `0x40`, version `0x02`). `[V]`
pub const BOARD_VER_IPC_56064M8MP: u32 = 0x0000_4002;

/// Expected board ID `(board_ver & 0xffff) >> 8` for `IPC_56064M8MP`. `[V]`
pub const BOARD_ID_IPC_56064M8MP: u8 = 0x40;

/// Wildcard board ID accepted by `upgrade`. `[V]`
pub const BOARD_ID_WILDCARD: u8 = 0x01;

/// Default version string written into populated image descriptor slots. `[V]`
pub const DEFAULT_IMAGE_VERSION: &str = "v1.0.0.1";

/// Fixed 4-byte little-endian domain word hashed between payloads and image table. `[V]`
pub const CRC_DOMAIN_WORD: u32 = 0x0000_0002;

/// Number of image and partition descriptor slots in the v1 `.pak` header. `[V]`
pub const NUM_SLOTS: usize = 11;

/// File header length in bytes (`magic + crc32 + board_ver`). `[V]`
pub const FILE_HEADER_LEN: usize = 12;

/// Single image descriptor entry size in bytes (`0x40`). `[V]`
pub const IMAGE_DESC_LEN: usize = 64;

/// Single flash partition descriptor entry size in bytes (`0x4c`). `[V]`
pub const PART_DESC_LEN: usize = 76;

/// Byte offset where the image descriptor table begins (`0x000c`). `[V]`
pub const IMAGE_TABLE_OFFSET: usize = FILE_HEADER_LEN;

/// Byte offset where the image descriptor table ends / partition table begins (`0x02cc`). `[V]`
pub const PART_TABLE_OFFSET: usize = IMAGE_TABLE_OFFSET + NUM_SLOTS * IMAGE_DESC_LEN;

/// Fixed total v1 `.pak` header length (`0x0610` = 1,552 bytes). `[V]`
pub const PAK_HEADER_LEN: usize = PART_TABLE_OFFSET + NUM_SLOTS * PART_DESC_LEN;

/// Alias for `PAK_HEADER_LEN` (`0x0610` = 1,552 bytes).
pub const PAK_HEADER_SIZE: usize = PAK_HEADER_LEN;

/// Safe UBI `.ubi` ceiling for `mtd5` (`app`): 83 PEBs = 10,878,976 B (`0x00a6_0000`),
/// matching stock `reserved_pebs = 81` and keeping 3 spare bad-block PEBs (`01-system.md` `[V]`).
pub const APP_SAFE_MAX_BYTES: u32 = 0x00a6_0000;

/// Hard U-Boot ceiling for `mtd5` (`app`): strictly `< 0x00b0_0000` (11 MiB = 88 PEBs). `[V]`
pub const APP_HARD_LIMIT_BYTES: u32 = 0x00b0_0000;

const _: () = {
    assert!(IMAGE_TABLE_OFFSET == 0x000c);
    assert!(PART_TABLE_OFFSET == 0x02cc);
    assert!(PAK_HEADER_LEN == 0x0610);
    assert!(PAK_HEADER_LEN == 1552);
};

/// Verified payload magic bytes (`abi-spec/01-system.md` & `00-ipc-nt18-family-preliminary.md`).
pub const MAGIC_FDT: [u8; 4] = [0xd0, 0x0d, 0xfe, 0xed];
pub const MAGIC_BCL1: [u8; 4] = *b"BCL1";
pub const MAGIC_UIMAGE: [u8; 4] = [0x27, 0x05, 0x19, 0x56];
pub const MAGIC_UBI: [u8; 4] = *b"UBI#";
pub const MAGIC_SQUASHFS: [u8; 4] = *b"hsqs";

/// Named flash partition slots in the `IPC_56064M8MP` v1 `.pak` layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum PartitionSlot {
    Loader = 0,
    Fdt = 1,
    Uboot = 2,
    Kernel = 3,
    Rootfs = 4,
    App = 5,
    Para = 6,
    Sp = 7,
    ExtPara = 8,
    PtzMcu = 9,
    NoUse = 10,
}

impl PartitionSlot {
    pub const fn index(self) -> usize {
        self as usize
    }

    pub const fn name(self) -> &'static str {
        IPC_56064M8MP_PARTITIONS[self as usize].name
    }

    pub const fn max_size(self) -> u32 {
        IPC_56064M8MP_PARTITIONS[self as usize].partition_size
    }
}

/// Static template for one `IPC_56064M8MP` flash partition table entry (`0x4c` B).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaticPartitionSpec {
    pub name: &'static str,
    pub flash_addr: u32,
    pub mtd_dev: &'static str,
    pub dst_addr: u32,
    pub partition_size: u32,
}

/// Exact 11 `IPC_56064M8MP` flash partition entries (`abi-spec/01-system.md` `[V]`).
pub const IPC_56064M8MP_PARTITIONS: [StaticPartitionSpec; NUM_SLOTS] = [
    StaticPartitionSpec {
        name: "loader",
        flash_addr: 0x0000_0000,
        mtd_dev: "/dev/mtd0",
        dst_addr: 0x0000_0000,
        partition_size: 0x0004_0000,
    },
    StaticPartitionSpec {
        name: "fdt",
        flash_addr: 0x0004_0000,
        mtd_dev: "/dev/mtd1",
        dst_addr: 0x0004_0000,
        partition_size: 0x0004_0000,
    },
    StaticPartitionSpec {
        name: "uboot",
        flash_addr: 0x0008_0000,
        mtd_dev: "/dev/mtd2",
        dst_addr: 0x0008_0000,
        partition_size: 0x0010_0000,
    },
    StaticPartitionSpec {
        name: "kernel",
        flash_addr: 0x0018_0000,
        mtd_dev: "/dev/mtd3",
        dst_addr: 0x0018_0000,
        partition_size: 0x0040_0000,
    },
    StaticPartitionSpec {
        name: "rootfs",
        flash_addr: 0x0058_0000,
        mtd_dev: "/dev/mtd4",
        dst_addr: 0x0058_0000,
        partition_size: 0x00f0_0000,
    },
    StaticPartitionSpec {
        name: "app",
        flash_addr: 0x0148_0000,
        mtd_dev: "/dev/mtd5",
        dst_addr: 0x0148_0000,
        partition_size: 0x00b0_0000,
    },
    StaticPartitionSpec {
        name: "para",
        flash_addr: 0x01f8_0000,
        mtd_dev: "/dev/mtd6",
        dst_addr: 0x01f8_0000,
        partition_size: 0x0040_0000,
    },
    StaticPartitionSpec {
        name: "sp",
        flash_addr: 0x0238_0000,
        mtd_dev: "/dev/mtd7",
        dst_addr: 0x0238_0000,
        partition_size: 0x0008_0000,
    },
    StaticPartitionSpec {
        name: "ext_para",
        flash_addr: 0x0240_0000,
        mtd_dev: "/dev/mtd8",
        dst_addr: 0x0240_0000,
        partition_size: 0x0008_0000,
    },
    StaticPartitionSpec {
        name: "ptzmcu",
        flash_addr: 0xffff_ffff,
        mtd_dev: "/dev/mtd10",
        dst_addr: 0xffff_ffff,
        partition_size: 0x0002_0000,
    },
    StaticPartitionSpec {
        name: "NOUSE",
        flash_addr: 0xffff_ffff,
        mtd_dev: "/dev/mtd10",
        dst_addr: 0xffff_ffff,
        partition_size: 0x0000_0000,
    },
];

/// Errors returned by `.pak` building, streaming, or verification.
#[derive(Debug)]
pub enum PakError {
    Io(io::Error),
    TruncatedHeader {
        actual: usize,
    },
    InvalidMagic(u32),
    InvalidBoardId {
        board_ver: u32,
        board_id: u8,
    },
    CrcMismatch {
        expected: u32,
        actual: u32,
    },
    EmptyBuild,
    StringTooLong {
        field: &'static str,
        max: usize,
    },
    PayloadTooLarge {
        name: String,
        size: u64,
        max: u32,
    },
    AppExceedsSafeUbiLimit {
        size: u64,
        safe_max: u32,
    },
    UnalignedUbiPayload {
        name: String,
        size: u64,
    },
    PartitionTableMismatch {
        idx: usize,
        field: &'static str,
    },
    InvalidPayloadMagic {
        name: String,
        expected: &'static str,
        got: [u8; 4],
    },
    PayloadTooShort {
        name: String,
        size: usize,
    },
    SlotNameMismatch {
        idx: usize,
        image: String,
        part: String,
    },
    UnusedSlotHasName {
        idx: usize,
        name: String,
    },
    OutOfBounds {
        idx: usize,
        name: String,
        start: u32,
        size: u32,
        file_len: u64,
    },
    OverlappingRanges {
        a_idx: usize,
        b_idx: usize,
    },
    NonContiguousPayload {
        idx: usize,
        expected_start: u64,
        actual_start: u32,
    },
    StreamLengthMismatch {
        expected: u64,
        actual: u64,
    },
    ExceedsMtd9Staging {
        needed: u64,
        max: u32,
    },
    FileTooLarge(u64),
    InvalidUpgradeInfo(&'static str),
}

impl fmt::Display for PakError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::TruncatedHeader { actual } => {
                write!(
                    f,
                    "file too short for v1 .pak header: {actual} < {PAK_HEADER_LEN} bytes"
                )
            }
            Self::InvalidMagic(m) => write!(
                f,
                "invalid .pak magic 0x{m:08x} (expected 0x{PAK_MAGIC_STANDARD:08x} or 0x{PAK_MAGIC_OFFLINE:08x})"
            ),
            Self::InvalidBoardId {
                board_ver,
                board_id,
            } => write!(
                f,
                "unsupported board_ver 0x{board_ver:08x} (board ID 0x{board_id:02x}; expected 0x{BOARD_ID_IPC_56064M8MP:02x} or wildcard 0x{BOARD_ID_WILDCARD:02x})"
            ),
            Self::CrcMismatch { expected, actual } => write!(
                f,
                "CRC32 mismatch: header has 0x{expected:08x}, computed 0x{actual:08x}"
            ),
            Self::EmptyBuild => f.write_str("at least one partition payload must be provided"),
            Self::StringTooLong { field, max } => {
                write!(
                    f,
                    "{field} exceeds maximum length of {max} bytes (including NUL)"
                )
            }
            Self::PayloadTooLarge { name, size, max } => write!(
                f,
                "partition {name:?} payload ({size} B) must be strictly < MTD partition size ({max} B / 0x{max:x})"
            ),
            Self::AppExceedsSafeUbiLimit { size, safe_max } => write!(
                f,
                "app payload ({size} B) exceeds safe 83-PEB UBI limit ({safe_max} B / 0x{safe_max:x}, preserving 3 bad-block PEBs); pass allow_unsafe_app_size to override up to < 0x{APP_HARD_LIMIT_BYTES:x}"
            ),
            Self::UnalignedUbiPayload { name, size } => write!(
                f,
                "UBI partition {name:?} payload ({size} B) must be a multiple of 128 KiB SPI-NAND PEB size (0x{NAND_PEB_SIZE:x})"
            ),
            Self::PartitionTableMismatch { idx, field } => write!(
                f,
                "unauthenticated v1 .pak partition table slot {idx} field {field:?} does not match authoritative IPC_56064M8MP partition table"
            ),
            Self::InvalidPayloadMagic {
                name,
                expected,
                got,
            } => write!(
                f,
                "partition {name:?} has invalid payload magic {:02x} {:02x} {:02x} {:02x} (expected {expected})",
                got[0], got[1], got[2], got[3]
            ),
            Self::PayloadTooShort { name, size } => {
                write!(f, "partition {name:?} payload too short ({size} B < 4 B)")
            }
            Self::SlotNameMismatch { idx, image, part } => write!(
                f,
                "slot {idx} name mismatch: image descriptor {image:?} != partition table {part:?}"
            ),
            Self::UnusedSlotHasName { idx, name } => write!(
                f,
                "unused slot {idx} (size=0) must have empty image name (found {name:?}; U-Boot rejects 0-size named entries)"
            ),
            Self::OutOfBounds {
                idx,
                name,
                start,
                size,
                file_len,
            } => write!(
                f,
                "slot {idx} ({name}) range 0x{start:x}..0x{:x} out of bounds for file length 0x{file_len:x}",
                u64::from(*start) + u64::from(*size)
            ),
            Self::OverlappingRanges { a_idx, b_idx } => {
                write!(
                    f,
                    "payload ranges overlap between slot {a_idx} and slot {b_idx}"
                )
            }
            Self::NonContiguousPayload {
                idx,
                expected_start,
                actual_start,
            } => write!(
                f,
                "slot {idx} starts at 0x{actual_start:x}, expected tightly concatenated 0x{expected_start:x}"
            ),
            Self::StreamLengthMismatch { expected, actual } => write!(
                f,
                "payload stream length mismatch: expected {expected} B, received {actual} B"
            ),
            Self::ExceedsMtd9Staging { needed, max } => write!(
                f,
                "PEB-aligned staging size ({needed} B) exceeds mtd9 staging capacity ({max} B)"
            ),
            Self::FileTooLarge(len) => write!(f, "total .pak size {len} exceeds u32::MAX"),
            Self::InvalidUpgradeInfo(msg) => write!(f, "invalid upgrade_info_t: {msg}"),
        }
    }
}

impl std::error::Error for PakError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for PakError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// Parsed 64-byte image descriptor entry (`0x000c..0x02cb`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ImageDescriptor {
    pub name: String,
    pub version: String,
    pub start: u32,
    pub size: u32,
}

/// Parsed 76-byte flash partition descriptor entry (`0x02cc..0x060f`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PartitionDescriptor {
    pub name: String,
    pub flash_addr: u32,
    pub mtd_dev: String,
    pub dst_addr: u32,
    pub partition_size: u32,
}

impl From<StaticPartitionSpec> for PartitionDescriptor {
    fn from(s: StaticPartitionSpec) -> Self {
        Self {
            name: s.name.to_owned(),
            flash_addr: s.flash_addr,
            mtd_dev: s.mtd_dev.to_owned(),
            dst_addr: s.dst_addr,
            partition_size: s.partition_size,
        }
    }
}

/// Parsed 1,552-byte (`0x0610`) v1 `.pak` header.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PakHeader {
    pub magic: u32,
    pub crc32: u32,
    pub board_ver: u32,
    pub images: [ImageDescriptor; NUM_SLOTS],
    pub partitions: [PartitionDescriptor; NUM_SLOTS],
}

impl PakHeader {
    /// Board ID `(board_ver & 0xffff) >> 8` (`0x40` for `IPC_56064M8MP`).
    #[inline]
    pub const fn board_id(&self) -> u8 {
        ((self.board_ver & 0xffff) >> 8) as u8
    }

    /// Header version low byte `board_ver & 0xff` (`0x02`).
    #[inline]
    pub const fn header_version(&self) -> u8 {
        (self.board_ver & 0xff) as u8
    }

    /// Parse an exact 1,552-byte (`0x0610`) fixed-size v1 `.pak` header array.
    pub fn parse(header_bytes: &[u8; PAK_HEADER_SIZE]) -> Result<Self, PakError> {
        Self::from_bytes(header_bytes)
    }

    /// Validate every slot in the unauthenticated partition table (`0x02cc..0x060f`,
    /// which is excluded from the v1 `.pak` CRC32 domain) against the authoritative
    /// `IPC_56064M8MP_PARTITIONS` table.
    pub fn validate_partition_table_against_spec(&self) -> Result<(), PakError> {
        for (idx, (part, spec)) in self
            .partitions
            .iter()
            .zip(IPC_56064M8MP_PARTITIONS.iter())
            .enumerate()
        {
            if part.name != spec.name {
                return Err(PakError::PartitionTableMismatch { idx, field: "name" });
            }
            if part.flash_addr != spec.flash_addr {
                return Err(PakError::PartitionTableMismatch {
                    idx,
                    field: "flash_addr",
                });
            }
            if part.mtd_dev != spec.mtd_dev {
                return Err(PakError::PartitionTableMismatch {
                    idx,
                    field: "mtd_dev",
                });
            }
            if part.dst_addr != spec.dst_addr {
                return Err(PakError::PartitionTableMismatch {
                    idx,
                    field: "dst_addr",
                });
            }
            if part.partition_size != spec.partition_size {
                return Err(PakError::PartitionTableMismatch {
                    idx,
                    field: "partition_size",
                });
            }
        }
        Ok(())
    }

    /// Validate header metadata against an expected total `.pak` file length BEFORE
    /// touching `/dev/mtd9`, enforcing the safe 83-PEB `app` ceiling (`0x00a6_0000`).
    pub fn validate_for_total_len(
        &self,
        total_len: u64,
    ) -> Result<Vec<ActiveSlotLayout>, PakError> {
        self.validate_for_total_len_with_options(total_len, false)
    }

    /// Validate header metadata against an expected total `.pak` file length BEFORE
    /// touching `/dev/mtd9`.
    ///
    /// Enforces:
    /// - `total_len > PAK_HEADER_LEN`
    /// - `board_id` is `0x40` (`IPC_56064M8MP`) or wildcard `0x01`
    /// - Unauthenticated partition table (`0x02cc..0x060f`) matches authoritative
    ///   `IPC_56064M8MP_PARTITIONS` verbatim
    /// - At least 1 active slot (`size > 0`)
    /// - Every unused slot (`size == 0`) has empty `image.name == ""` (critical U-Boot rule)
    /// - Every active slot has matching `image.name == spec.name`, strictly
    ///   `0 < size < spec.partition_size`, 128 KiB PEB alignment for UBI (`app`/`rootfs`),
    ///   `size <= APP_SAFE_MAX_BYTES` for `app` (unless `allow_unsafe_app_size`),
    ///   tightly concatenated sequential `start` offsets from `0x0610` summing to
    ///   `total_len - 0x0610`, and total PEB-aligned size fitting in `mtd9`
    pub fn validate_for_total_len_with_options(
        &self,
        total_len: u64,
        allow_unsafe_app_size: bool,
    ) -> Result<Vec<ActiveSlotLayout>, PakError> {
        if total_len < PAK_HEADER_LEN as u64 {
            return Err(PakError::TruncatedHeader {
                actual: total_len as usize,
            });
        }

        let bid = self.board_id();
        if bid != BOARD_ID_IPC_56064M8MP && bid != BOARD_ID_WILDCARD {
            return Err(PakError::InvalidBoardId {
                board_ver: self.board_ver,
                board_id: bid,
            });
        }

        // Critical (B3): partition table `0x02cc..0x060f` is OUTSIDE the v1 `.pak` CRC32.
        // Reject any tampered entry before computing layout or building `"SPUB"`.
        self.validate_partition_table_against_spec()?;

        let mut active = Vec::new();
        let mut cursor = PAK_HEADER_LEN as u64;
        let mut mtd9_offset: u64 = u64::from(MTD9_PAYLOAD_OFFSET);

        for (idx, spec) in IPC_56064M8MP_PARTITIONS.iter().enumerate() {
            let img = &self.images[idx];

            if img.size == 0 {
                // Critical U-Boot gate (`01-system.md`): if an unused slot keeps a name matching
                // `partition_table[idx].name`, `upgrade` stages it with `size = 0` and U-Boot
                // aborts the entire flash!
                if !img.name.is_empty() && img.name == spec.name {
                    return Err(PakError::UnusedSlotHasName {
                        idx,
                        name: img.name.clone(),
                    });
                }
                continue;
            }

            if img.name != spec.name {
                return Err(PakError::SlotNameMismatch {
                    idx,
                    image: img.name.clone(),
                    part: spec.name.to_owned(),
                });
            }
            if spec.flash_addr == 0xffff_ffff {
                return Err(PakError::PartitionTableMismatch {
                    idx,
                    field: "flash_addr",
                });
            }
            // U-Boot enforces strictly `0 < size < partition_size`.
            if spec.partition_size == 0 || img.size >= spec.partition_size {
                return Err(PakError::PayloadTooLarge {
                    name: img.name.clone(),
                    size: u64::from(img.size),
                    max: spec.partition_size,
                });
            }
            // Safe UBI bad-block reserve & 128 KiB PEB alignment gates (H4).
            if matches!(spec.name, "app" | "rootfs") && !img.size.is_multiple_of(NAND_PEB_SIZE) {
                return Err(PakError::UnalignedUbiPayload {
                    name: img.name.clone(),
                    size: u64::from(img.size),
                });
            }
            if idx == PartitionSlot::App.index()
                && !allow_unsafe_app_size
                && img.size > APP_SAFE_MAX_BYTES
            {
                return Err(PakError::AppExceedsSafeUbiLimit {
                    size: u64::from(img.size),
                    safe_max: APP_SAFE_MAX_BYTES,
                });
            }
            if u64::from(img.start) != cursor {
                return Err(PakError::NonContiguousPayload {
                    idx,
                    expected_start: cursor,
                    actual_start: img.start,
                });
            }
            let end = cursor
                .checked_add(u64::from(img.size))
                .ok_or(PakError::FileTooLarge(total_len))?;
            if end > total_len {
                return Err(PakError::OutOfBounds {
                    idx,
                    name: img.name.clone(),
                    start: img.start,
                    size: img.size,
                    file_len: total_len,
                });
            }

            let aligned4 = align_up_4(img.size).ok_or(PakError::FileTooLarge(total_len))?;
            let peb_span = align_up_peb(aligned4).ok_or(PakError::FileTooLarge(total_len))?;
            let staging_end = mtd9_offset + u64::from(peb_span);
            if staging_end > u64::from(MTD9_PAYLOAD_OFFSET) + u64::from(MTD9_MAX_STAGING_BYTES) {
                return Err(PakError::ExceedsMtd9Staging {
                    needed: staging_end - u64::from(MTD9_PAYLOAD_OFFSET),
                    max: MTD9_MAX_STAGING_BYTES,
                });
            }

            // Copy authoritative flash geometry from `IPC_56064M8MP_PARTITIONS`, never the
            // unauthenticated header copy.
            active.push(ActiveSlotLayout {
                index: idx,
                name: spec.name.to_owned(),
                mtd_dev: spec.mtd_dev.to_owned(),
                pak_offset: img.start,
                size: img.size,
                aligned_size: aligned4,
                peb_span,
                mtd9_rel_offset: mtd9_offset as u32,
                flash_addr: spec.flash_addr,
                partition_size: spec.partition_size,
            });

            cursor = end;
            mtd9_offset = staging_end;
        }

        if active.is_empty() {
            return Err(PakError::EmptyBuild);
        }
        if cursor != total_len {
            return Err(PakError::StreamLengthMismatch {
                expected: cursor - PAK_HEADER_LEN as u64,
                actual: total_len - PAK_HEADER_LEN as u64,
            });
        }

        Ok(active)
    }

    /// Serialize this header into its exact 1,552-byte (`0x0610`) little-endian wire layout.
    pub fn to_bytes(&self) -> Result<[u8; PAK_HEADER_LEN], PakError> {
        let mut out = [0u8; PAK_HEADER_LEN];
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..8].copy_from_slice(&self.crc32.to_le_bytes());
        out[8..12].copy_from_slice(&self.board_ver.to_le_bytes());

        for (i, img) in self.images.iter().enumerate() {
            let base = IMAGE_TABLE_OFFSET + i * IMAGE_DESC_LEN;
            write_cstr(&mut out[base..base + 32], &img.name, "image.name")?;
            write_cstr(
                &mut out[base + 32..base + 56],
                &img.version,
                "image.version",
            )?;
            out[base + 56..base + 60].copy_from_slice(&img.start.to_le_bytes());
            out[base + 60..base + 64].copy_from_slice(&img.size.to_le_bytes());
        }

        for (i, part) in self.partitions.iter().enumerate() {
            let base = PART_TABLE_OFFSET + i * PART_DESC_LEN;
            write_cstr(&mut out[base..base + 32], &part.name, "partition.name")?;
            out[base + 32..base + 36].copy_from_slice(&part.flash_addr.to_le_bytes());
            write_cstr(
                &mut out[base + 36..base + 68],
                &part.mtd_dev,
                "partition.mtd_dev",
            )?;
            out[base + 68..base + 72].copy_from_slice(&part.dst_addr.to_le_bytes());
            out[base + 72..base + 76].copy_from_slice(&part.partition_size.to_le_bytes());
        }

        Ok(out)
    }

    /// Parse a 1,552-byte (`0x0610`) little-endian v1 `.pak` header.
    pub fn from_bytes(buf: &[u8]) -> Result<Self, PakError> {
        if buf.len() < PAK_HEADER_LEN {
            return Err(PakError::TruncatedHeader { actual: buf.len() });
        }
        let magic = read_u32_le(buf, 0);
        if magic != PAK_MAGIC_STANDARD && magic != PAK_MAGIC_OFFLINE {
            return Err(PakError::InvalidMagic(magic));
        }
        let crc32 = read_u32_le(buf, 4);
        let board_ver = read_u32_le(buf, 8);

        let images: [ImageDescriptor; NUM_SLOTS] = std::array::from_fn(|i| {
            let base = IMAGE_TABLE_OFFSET + i * IMAGE_DESC_LEN;
            ImageDescriptor {
                name: read_cstr(&buf[base..base + 32]),
                version: read_cstr(&buf[base + 32..base + 56]),
                start: read_u32_le(buf, base + 56),
                size: read_u32_le(buf, base + 60),
            }
        });

        let partitions: [PartitionDescriptor; NUM_SLOTS] = std::array::from_fn(|i| {
            let base = PART_TABLE_OFFSET + i * PART_DESC_LEN;
            PartitionDescriptor {
                name: read_cstr(&buf[base..base + 32]),
                flash_addr: read_u32_le(buf, base + 32),
                mtd_dev: read_cstr(&buf[base + 36..base + 68]),
                dst_addr: read_u32_le(buf, base + 68),
                partition_size: read_u32_le(buf, base + 72),
            }
        });

        Ok(Self {
            magic,
            crc32,
            board_ver,
            images,
            partitions,
        })
    }
}

/// Validated layout of one active partition inside a streaming `.pak` upload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActiveSlotLayout {
    pub index: usize,
    pub name: String,
    pub mtd_dev: String,
    pub pak_offset: u32,
    pub size: u32,
    /// 4-byte-aligned payload length (U-Boot `upgrade_info_t.size`).
    pub aligned_size: u32,
    /// 128 KiB PEB-rounded span reserved in `mtd9`.
    pub peb_span: u32,
    /// Relative byte offset inside `/dev/mtd9` (starting at `0x0010_0000` = PEB 8).
    pub mtd9_rel_offset: u32,
    pub flash_addr: u32,
    pub partition_size: u32,
}

impl ActiveSlotLayout {
    /// Absolute SPI-NAND address of this staged payload inside `mtd9` (`0x0258_0000+`).
    #[inline]
    pub const fn mtd9_flash_addr(&self) -> u32 {
        MTD9_FLASH_BASE + self.mtd9_rel_offset
    }
}

/// Detected format tag for a populated partition payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadFormat {
    LoaderRaw,
    Fdt,
    Bcl1Uboot,
    LegacyUImage,
    Ubi,
    SquashFs,
    Other,
}

impl fmt::Display for PayloadFormat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::LoaderRaw => f.write_str("Novatek IPL (raw)"),
            Self::Fdt => f.write_str("FDT (0xd00dfeed)"),
            Self::Bcl1Uboot => f.write_str("BCL1 U-Boot"),
            Self::LegacyUImage => f.write_str("uImage (0x27051956)"),
            Self::Ubi => f.write_str("UBI# v1"),
            Self::SquashFs => f.write_str("SquashFS 4.0 (hsqs)"),
            Self::Other => f.write_str("raw"),
        }
    }
}

/// Summary of one verified slot in a `.pak` image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedSlot {
    pub index: usize,
    pub name: String,
    pub mtd_dev: String,
    pub version: String,
    pub start: u32,
    pub size: u32,
    pub flash_addr: u32,
    pub partition_size: u32,
    pub format: Option<PayloadFormat>,
}

/// Result of verifying a complete v1 `.pak` container in memory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedPak {
    pub header: PakHeader,
    pub total_size: u64,
    pub computed_crc32: u32,
    pub slots: Vec<VerifiedSlot>,
}

/// Per-partition verification record produced by `StreamingPakVerifier::finish()`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StreamedPartition {
    pub layout: ActiveSlotLayout,
    pub format: PayloadFormat,
    /// Per-image un-inverted IEEE 802.3 CRC32 (over `aligned_size` bytes with `0xFF` pad).
    pub image_crc32: u32,
}

/// Result of a completed constant-RAM streaming `.pak` verification.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StreamedPakVerified {
    pub header: PakHeader,
    pub total_size: u64,
    pub computed_crc32: u32,
    pub partitions: Vec<StreamedPartition>,
}

impl StreamedPakVerified {
    /// Build the verified U-Boot `upgrade_info_t` (`"SPUB"`) descriptor block for
    /// `/dev/mtd9` PEB 0 (`0x0248_0000`) using each partition's staged absolute SPI-NAND
    /// `start` offset (`layout.mtd9_flash_addr()`).
    pub fn build_upgrade_info(&self) -> Result<UpgradeInfo, PakError> {
        let entries = self
            .partitions
            .iter()
            .map(|p| UpgradeInfoEntry {
                name: p.layout.name.clone(),
                size: p.layout.aligned_size,
                start: p.layout.mtd9_flash_addr(),
                crc32: p.image_crc32,
                addr: p.layout.flash_addr,
                partition_size: p.layout.partition_size,
            })
            .collect();
        UpgradeInfo::new(entries)
    }

    /// Build `upgrade_info_t` using caller-supplied actual bad-block-adjusted absolute
    /// SPI-NAND start addresses (one per partition in `self.partitions`).
    pub fn build_upgrade_info_with_starts(
        &self,
        flash_starts: &[u32],
    ) -> Result<UpgradeInfo, PakError> {
        if flash_starts.len() != self.partitions.len() {
            return Err(PakError::InvalidUpgradeInfo(
                "flash_starts length must match verified partitions count",
            ));
        }
        let entries = self
            .partitions
            .iter()
            .zip(flash_starts.iter().copied())
            .map(|(p, start)| UpgradeInfoEntry {
                name: p.layout.name.clone(),
                size: p.layout.aligned_size,
                start,
                crc32: p.image_crc32,
                addr: p.layout.flash_addr,
                partition_size: p.layout.partition_size,
            })
            .collect();
        UpgradeInfo::new(entries)
    }
}

struct SlotStreamState {
    layout: ActiveSlotLayout,
    crc: UninvertedCrc32,
    head: [u8; 4],
    head_len: usize,
    bytes_seen: u64,
    format: Option<PayloadFormat>,
}

/// Constant-RAM (< 4 KiB state) streaming verifier for v1 `.pak` uploads (`POST /api/v1/ota/pak`).
///
/// Validates the 1,552-byte header and total length up front, then accepts payload chunks
/// (`file[0x0610..EOF]`) of arbitrary size while computing:
/// - Whole-file un-inverted IEEE 802.3 CRC32 (`payloads || LE32(2) || header[0x000c..0x02cb]`)
/// - Per-partition magic validation (`UBI#`, `FDT`, `BCL1`, `uImage`)
/// - Per-partition un-inverted CRC32 (4-byte-aligned with `0xFF` pad) for U-Boot `upgrade_info_t`
pub struct StreamingPakVerifier {
    header: PakHeader,
    image_table_raw: [u8; NUM_SLOTS * IMAGE_DESC_LEN],
    total_size: u64,
    expected_payload_bytes: u64,
    bytes_fed: u64,
    whole_crc: UninvertedCrc32,
    slots: Vec<SlotStreamState>,
    cur_slot: usize,
}

impl StreamingPakVerifier {
    /// Construct a streaming verifier from the first `0x0610` (1,552) header bytes and
    /// expected total `.pak` file length (`Content-Length`), enforcing the safe 83-PEB `app` ceiling.
    pub fn new(header_bytes: &[u8; PAK_HEADER_SIZE], total_len: u64) -> Result<Self, PakError> {
        Self::new_with_options(header_bytes, total_len, false)
    }

    /// Construct a streaming verifier with explicit `allow_unsafe_app_size` override.
    pub fn new_with_options(
        header_bytes: &[u8; PAK_HEADER_SIZE],
        total_len: u64,
        allow_unsafe_app_size: bool,
    ) -> Result<Self, PakError> {
        let header = PakHeader::parse(header_bytes)?;
        let active =
            header.validate_for_total_len_with_options(total_len, allow_unsafe_app_size)?;

        let mut image_table_raw = [0u8; NUM_SLOTS * IMAGE_DESC_LEN];
        image_table_raw.copy_from_slice(&header_bytes[IMAGE_TABLE_OFFSET..PART_TABLE_OFFSET]);

        let slots = active
            .into_iter()
            .map(|layout| SlotStreamState {
                layout,
                crc: UninvertedCrc32::new(),
                head: [0u8; 4],
                head_len: 0,
                bytes_seen: 0,
                format: None,
            })
            .collect();

        Ok(Self {
            header,
            image_table_raw,
            total_size: total_len,
            expected_payload_bytes: total_len - PAK_HEADER_LEN as u64,
            bytes_fed: 0,
            whole_crc: UninvertedCrc32::new(),
            slots,
            cur_slot: 0,
        })
    }

    /// Parsed `.pak` header validated at construction time.
    pub fn header(&self) -> &PakHeader {
        &self.header
    }

    /// Total payload bytes expected after the `0x0610` header (`total_len - 0x0610`).
    pub const fn expected_payload_bytes(&self) -> u64 {
        self.expected_payload_bytes
    }

    /// Payload bytes fed so far.
    pub const fn bytes_fed(&self) -> u64 {
        self.bytes_fed
    }

    /// Active partition layouts in exact streaming order.
    pub fn active_layouts(&self) -> Vec<&ActiveSlotLayout> {
        self.slots.iter().map(|s| &s.layout).collect()
    }

    /// Feed the next payload chunk (`file[0x0610..EOF]`), validating per-partition header
    /// magics as each partition starts and updating both whole-file and per-partition CRC32s.
    pub fn feed(&mut self, chunk: &[u8]) -> Result<(), PakError> {
        let new_total = self
            .bytes_fed
            .checked_add(chunk.len() as u64)
            .ok_or(PakError::FileTooLarge(u64::MAX))?;
        if new_total > self.expected_payload_bytes {
            return Err(PakError::StreamLengthMismatch {
                expected: self.expected_payload_bytes,
                actual: new_total,
            });
        }

        self.whole_crc.update(chunk);
        self.bytes_fed = new_total;

        let mut offset = 0usize;
        while offset < chunk.len() && self.cur_slot < self.slots.len() {
            let slot = &mut self.slots[self.cur_slot];
            let slot_size = u64::from(slot.layout.size);
            let remaining = (slot_size - slot.bytes_seen) as usize;
            let take = remaining.min(chunk.len() - offset);
            let slice = &chunk[offset..offset + take];

            if slot.head_len < 4 {
                let copy_n = (4 - slot.head_len).min(slice.len());
                slot.head[slot.head_len..slot.head_len + copy_n].copy_from_slice(&slice[..copy_n]);
                slot.head_len += copy_n;
                if slot.head_len == 4 {
                    slot.format = Some(validate_payload_magic(&slot.layout.name, &slot.head)?);
                }
            }

            slot.crc.update(slice);
            slot.bytes_seen += take as u64;
            offset += take;

            if slot.bytes_seen == slot_size {
                // U-Boot pads 1..=3 trailing bytes with 0xFF for 4-byte-aligned per-image CRC.
                let pad_len = (slot.layout.aligned_size - slot.layout.size) as usize;
                if pad_len > 0 {
                    let ff = [0xffu8; 3];
                    slot.crc.update(&ff[..pad_len]);
                }
                self.cur_slot += 1;
            }
        }

        Ok(())
    }

    /// Finalize streaming verification: checks exact byte count, checks whole-file CRC32
    /// (`payloads || LE32(2) || header[0x000c..0x02cb]`), and returns verified per-partition
    /// metadata ready to generate U-Boot `upgrade_info_t`.
    pub fn finish(mut self) -> Result<StreamedPakVerified, PakError> {
        if self.bytes_fed != self.expected_payload_bytes {
            return Err(PakError::StreamLengthMismatch {
                expected: self.expected_payload_bytes,
                actual: self.bytes_fed,
            });
        }

        self.whole_crc.update(&CRC_DOMAIN_WORD.to_le_bytes());
        self.whole_crc.update(&self.image_table_raw);
        let computed = self.whole_crc.finalize();

        if computed != self.header.crc32 {
            return Err(PakError::CrcMismatch {
                expected: self.header.crc32,
                actual: computed,
            });
        }

        let mut partitions = Vec::with_capacity(self.slots.len());
        for s in self.slots {
            let format = match s.format {
                Some(f) => f,
                None => {
                    return Err(PakError::PayloadTooShort {
                        name: s.layout.name,
                        size: s.bytes_seen as usize,
                    });
                }
            };
            partitions.push(StreamedPartition {
                layout: s.layout,
                format,
                image_crc32: s.crc.finalize(),
            });
        }

        Ok(StreamedPakVerified {
            header: self.header,
            total_size: self.total_size,
            computed_crc32: computed,
            partitions,
        })
    }
}

/// Validate a payload's header magic bytes according to its partition name.
pub fn validate_payload_magic(name: &str, data: &[u8]) -> Result<PayloadFormat, PakError> {
    if data.len() < 4 {
        return Err(PakError::PayloadTooShort {
            name: name.to_owned(),
            size: data.len(),
        });
    }
    let first4: [u8; 4] = [data[0], data[1], data[2], data[3]];
    match name {
        "loader" => Ok(PayloadFormat::LoaderRaw),
        "fdt" => {
            if first4 != MAGIC_FDT {
                return Err(PakError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "FDT (d0 0d fe ed)",
                    got: first4,
                });
            }
            Ok(PayloadFormat::Fdt)
        }
        "uboot" => {
            if first4 != MAGIC_BCL1 {
                return Err(PakError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "BCL1",
                    got: first4,
                });
            }
            Ok(PayloadFormat::Bcl1Uboot)
        }
        "kernel" => {
            if first4 != MAGIC_UIMAGE {
                return Err(PakError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "uImage (27 05 19 56)",
                    got: first4,
                });
            }
            Ok(PayloadFormat::LegacyUImage)
        }
        "rootfs" | "app" => {
            if first4 != MAGIC_UBI {
                return Err(PakError::InvalidPayloadMagic {
                    name: name.to_owned(),
                    expected: "UBI# (55 42 49 23)",
                    got: first4,
                });
            }
            Ok(PayloadFormat::Ubi)
        }
        _ => Ok(PayloadFormat::Other),
    }
}

/// Builder for a cleanroom v1 `.pak` container targeting `IPC_56064M8MP`.
#[derive(Debug, Clone)]
pub struct PakBuilder {
    magic: u32,
    board_ver: u32,
    version: String,
    allow_unsafe_app_size: bool,
    payloads: [Option<Vec<u8>>; NUM_SLOTS],
}

impl Default for PakBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl PakBuilder {
    pub fn new() -> Self {
        Self {
            magic: PAK_MAGIC_STANDARD,
            board_ver: BOARD_VER_IPC_56064M8MP,
            version: DEFAULT_IMAGE_VERSION.to_owned(),
            allow_unsafe_app_size: false,
            payloads: std::array::from_fn(|_| None),
        }
    }

    pub fn with_magic(mut self, magic: u32) -> Result<Self, PakError> {
        if magic != PAK_MAGIC_STANDARD && magic != PAK_MAGIC_OFFLINE {
            return Err(PakError::InvalidMagic(magic));
        }
        self.magic = magic;
        Ok(self)
    }

    pub fn with_board_ver(mut self, board_ver: u32) -> Self {
        self.board_ver = board_ver;
        self
    }

    pub fn with_version(mut self, version: impl Into<String>) -> Result<Self, PakError> {
        let version = version.into();
        if version.len() >= 24 {
            return Err(PakError::StringTooLong {
                field: "image.version",
                max: 23,
            });
        }
        self.version = version;
        Ok(self)
    }

    /// Allow `app` (`mtd5`) payloads larger than the safe 83-PEB UBI reserve (`0x00a6_0000`),
    /// still enforcing U-Boot's hard `< 0x00b0_0000` ceiling.
    pub fn allow_unsafe_app_size(mut self, allow: bool) -> Self {
        self.allow_unsafe_app_size = allow;
        self
    }

    /// Attach a validated payload to a specific `IPC_56064M8MP` partition slot.
    pub fn set_partition(
        &mut self,
        slot: PartitionSlot,
        data: Vec<u8>,
    ) -> Result<&mut Self, PakError> {
        let spec = IPC_56064M8MP_PARTITIONS[slot.index()];
        if data.is_empty() {
            return Err(PakError::PayloadTooShort {
                name: spec.name.to_owned(),
                size: 0,
            });
        }
        // U-Boot requires strictly `0 < size < partition_size`.
        if data.len() as u64 >= u64::from(spec.partition_size) {
            return Err(PakError::PayloadTooLarge {
                name: spec.name.to_owned(),
                size: data.len() as u64,
                max: spec.partition_size,
            });
        }
        if matches!(slot, PartitionSlot::App | PartitionSlot::Rootfs)
            && !(data.len() as u64).is_multiple_of(u64::from(NAND_PEB_SIZE))
        {
            return Err(PakError::UnalignedUbiPayload {
                name: spec.name.to_owned(),
                size: data.len() as u64,
            });
        }
        if slot == PartitionSlot::App
            && !self.allow_unsafe_app_size
            && data.len() as u64 > u64::from(APP_SAFE_MAX_BYTES)
        {
            return Err(PakError::AppExceedsSafeUbiLimit {
                size: data.len() as u64,
                safe_max: APP_SAFE_MAX_BYTES,
            });
        }
        validate_payload_magic(spec.name, &data)?;
        self.payloads[slot.index()] = Some(data);
        Ok(self)
    }

    /// Build the complete v1 `.pak` file into memory and return `(bytes, header)`.
    pub fn build_vec(&self) -> Result<(Vec<u8>, PakHeader), PakError> {
        let mut out = Vec::new();
        let header = self.write_to(&mut out)?;
        Ok((out, header))
    }

    /// Stream the complete v1 `.pak` file to `writer` and return the finalized `PakHeader`.
    pub fn write_to<W: Write>(&self, writer: &mut W) -> Result<PakHeader, PakError> {
        let mut total_payload_bytes: u64 = 0;
        let mut any_payload = false;
        for (idx, opt) in self.payloads.iter().enumerate() {
            if let Some(bytes) = opt {
                let spec = IPC_56064M8MP_PARTITIONS[idx];
                if bytes.len() as u64 >= u64::from(spec.partition_size) {
                    return Err(PakError::PayloadTooLarge {
                        name: spec.name.to_owned(),
                        size: bytes.len() as u64,
                        max: spec.partition_size,
                    });
                }
                if matches!(spec.name, "app" | "rootfs")
                    && !(bytes.len() as u64).is_multiple_of(u64::from(NAND_PEB_SIZE))
                {
                    return Err(PakError::UnalignedUbiPayload {
                        name: spec.name.to_owned(),
                        size: bytes.len() as u64,
                    });
                }
                if idx == PartitionSlot::App.index()
                    && !self.allow_unsafe_app_size
                    && bytes.len() as u64 > u64::from(APP_SAFE_MAX_BYTES)
                {
                    return Err(PakError::AppExceedsSafeUbiLimit {
                        size: bytes.len() as u64,
                        safe_max: APP_SAFE_MAX_BYTES,
                    });
                }
                validate_payload_magic(spec.name, bytes)?;
                total_payload_bytes += bytes.len() as u64;
                any_payload = true;
            }
        }
        if !any_payload {
            return Err(PakError::EmptyBuild);
        }

        let total_size_u64 = PAK_HEADER_LEN as u64 + total_payload_bytes;
        let _total_size =
            u32::try_from(total_size_u64).map_err(|_| PakError::FileTooLarge(total_size_u64))?;

        // Match `01-system.md` `[V]` exact slot start convention:
        // - Leading unused slots (e.g. `0..4` in `app`-only `.pak`): `name = ""`, `start = 0x0610`, `size = 0`
        // - Active slots: `name = part.name`, `version`, `start = cursor`, `size = len`
        // - Trailing unused slots (e.g. `6..10`): `name = ""`, `start = cursor` (EOF), `size = 0`
        let mut cursor = PAK_HEADER_LEN as u32;
        let images: [ImageDescriptor; NUM_SLOTS] = std::array::from_fn(|idx| {
            if let Some(ref bytes) = self.payloads[idx] {
                let start = cursor;
                let size = bytes.len() as u32;
                cursor += size;
                ImageDescriptor {
                    name: IPC_56064M8MP_PARTITIONS[idx].name.to_owned(),
                    version: self.version.clone(),
                    start,
                    size,
                }
            } else {
                ImageDescriptor {
                    name: String::new(),
                    version: String::new(),
                    start: cursor,
                    size: 0,
                }
            }
        });

        let partitions: [PartitionDescriptor; NUM_SLOTS] =
            std::array::from_fn(|idx| PartitionDescriptor::from(IPC_56064M8MP_PARTITIONS[idx]));

        let mut header = PakHeader {
            magic: self.magic,
            crc32: 0,
            board_ver: self.board_ver,
            images,
            partitions,
        };

        let mut raw_header = header.to_bytes()?;

        // Verified v1 CRC32 order (`01-system.md`):
        // file[0x0610..EOF] || LE32(0x00000002) || file[0x000c..0x02cb]
        let mut crc = UninvertedCrc32::new();
        for bytes in self.payloads.iter().flatten() {
            crc.update(bytes);
        }
        crc.update(&CRC_DOMAIN_WORD.to_le_bytes());
        crc.update(&raw_header[IMAGE_TABLE_OFFSET..PART_TABLE_OFFSET]);
        let computed = crc.finalize();

        header.crc32 = computed;
        raw_header[4..8].copy_from_slice(&computed.to_le_bytes());

        writer.write_all(&raw_header)?;
        for bytes in self.payloads.iter().flatten() {
            writer.write_all(bytes)?;
        }

        Ok(header)
    }
}

/// Verify a v1 `.pak` byte slice completely (authoritative partition table, board ID,
/// safe app ceiling, UBI PEB alignment, contiguous layout, mtd9 staging bounds, payload
/// magics, and CRC32).
pub fn verify_pak_bytes(data: &[u8]) -> Result<VerifiedPak, PakError> {
    verify_pak_bytes_with_options(data, false)
}

/// Verify a v1 `.pak` byte slice with explicit `allow_unsafe_app_size` override.
pub fn verify_pak_bytes_with_options(
    data: &[u8],
    allow_unsafe_app_size: bool,
) -> Result<VerifiedPak, PakError> {
    let header = PakHeader::from_bytes(data)?;
    let file_len = data.len() as u64;

    // Unified header/layout/partition-table/board-ID/staging verification (B3, H4, M10).
    let active = header.validate_for_total_len_with_options(file_len, allow_unsafe_app_size)?;

    let mut formats = [None; NUM_SLOTS];
    for layout in &active {
        let start = layout.pak_offset as usize;
        let end = start + layout.size as usize;
        formats[layout.index] = Some(validate_payload_magic(&layout.name, &data[start..end])?);
    }

    let mut slots = Vec::with_capacity(NUM_SLOTS);
    for (idx, spec) in IPC_56064M8MP_PARTITIONS.iter().enumerate() {
        let img = &header.images[idx];
        slots.push(VerifiedSlot {
            index: idx,
            name: if img.size > 0 {
                img.name.clone()
            } else {
                spec.name.to_owned()
            },
            mtd_dev: spec.mtd_dev.to_owned(),
            version: img.version.clone(),
            start: img.start,
            size: img.size,
            flash_addr: spec.flash_addr,
            partition_size: spec.partition_size,
            format: formats[idx],
        });
    }

    let mut crc = UninvertedCrc32::new();
    crc.update(&data[PAK_HEADER_LEN..]);
    crc.update(&CRC_DOMAIN_WORD.to_le_bytes());
    crc.update(&data[IMAGE_TABLE_OFFSET..PART_TABLE_OFFSET]);
    let computed = crc.finalize();

    if computed != header.crc32 {
        return Err(PakError::CrcMismatch {
            expected: header.crc32,
            actual: computed,
        });
    }

    Ok(VerifiedPak {
        header,
        total_size: file_len,
        computed_crc32: computed,
        slots,
    })
}

/// Verify a v1 `.pak` from any `Read` source (e.g. `std::fs::File`).
pub fn verify_pak_reader<R: Read>(reader: &mut R) -> Result<VerifiedPak, PakError> {
    let mut buf = Vec::new();
    reader.read_to_end(&mut buf)?;
    verify_pak_bytes(&buf)
}

#[inline]
fn read_u32_le(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

fn read_cstr(slice: &[u8]) -> String {
    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    String::from_utf8_lossy(&slice[..end]).into_owned()
}

fn write_cstr(dst: &mut [u8], s: &str, field: &'static str) -> Result<(), PakError> {
    let bytes = s.as_bytes();
    if bytes.len() >= dst.len() {
        return Err(PakError::StringTooLong {
            field,
            max: dst.len().saturating_sub(1),
        });
    }
    dst.fill(0);
    dst[..bytes.len()].copy_from_slice(bytes);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::crc32::crc32_uninverted;
    use crate::upgrade_info::{MTD9_PAYLOAD_FLASH_BASE, UpgradeInfo};

    fn fake_ubi(len: usize) -> Vec<u8> {
        let mut v = vec![0xaa; len];
        v[..4].copy_from_slice(&MAGIC_UBI);
        v
    }

    fn fake_fdt(len: usize) -> Vec<u8> {
        let mut v = vec![0x11; len];
        v[..4].copy_from_slice(&MAGIC_FDT);
        v
    }

    fn fake_uboot(len: usize) -> Vec<u8> {
        let mut v = vec![0x22; len];
        v[..4].copy_from_slice(&MAGIC_BCL1);
        v
    }

    fn fake_kernel(len: usize) -> Vec<u8> {
        let mut v = vec![0x33; len];
        v[..4].copy_from_slice(&MAGIC_UIMAGE);
        v
    }

    #[test]
    fn header_size_and_mtd5_only_unused_slot_starts_and_empty_names() {
        let peb = NAND_PEB_SIZE as usize;
        let mut b = PakBuilder::new();
        b.set_partition(PartitionSlot::App, fake_ubi(peb)).unwrap();
        let (bytes, hdr) = b.build_vec().unwrap();

        assert_eq!(bytes.len(), PAK_HEADER_LEN + peb);
        assert_eq!(hdr.magic, PAK_MAGIC_STANDARD);
        assert_eq!(hdr.board_ver, BOARD_VER_IPC_56064M8MP);
        assert_eq!(hdr.board_id(), 0x40);
        assert_eq!(hdr.header_version(), 0x02);

        // Verify `01-system.md` `[V]` exact `mtd5`-only layout:
        // slots 0..4: name="", start=0x0610, size=0
        // slot 5:     name="app", start=0x0610, size=128 KiB
        // slots 6..10: name="", start=0x0610+128 KiB (EOF), size=0
        for (idx, img) in hdr.images.iter().enumerate() {
            if idx < PartitionSlot::App.index() {
                assert_eq!(img.name, "");
                assert_eq!(img.version, "");
                assert_eq!(img.start, PAK_HEADER_LEN as u32);
                assert_eq!(img.size, 0);
            } else if idx == PartitionSlot::App.index() {
                assert_eq!(img.name, "app");
                assert_eq!(img.version, DEFAULT_IMAGE_VERSION);
                assert_eq!(img.start, PAK_HEADER_LEN as u32);
                assert_eq!(img.size, NAND_PEB_SIZE);
            } else {
                assert_eq!(img.name, "");
                assert_eq!(img.version, "");
                assert_eq!(img.start, bytes.len() as u32);
                assert_eq!(img.size, 0);
            }
        }

        let header_arr: &[u8; PAK_HEADER_SIZE] = bytes[..PAK_HEADER_SIZE].try_into().unwrap();
        let reparsed = PakHeader::parse(header_arr).unwrap();
        assert_eq!(reparsed, hdr);
        assert_eq!(reparsed.to_bytes().unwrap(), bytes[..PAK_HEADER_LEN]);
    }

    #[test]
    fn round_trip_build_and_verify_app_only_and_multi_partition() {
        let peb = NAND_PEB_SIZE as usize;
        let mut b1 = PakBuilder::new()
            .with_version("v2.0.0.1")
            .unwrap()
            .with_board_ver(0x0000_4002);
        b1.set_partition(PartitionSlot::App, fake_ubi(peb)).unwrap();
        let (pak1, _) = b1.build_vec().unwrap();
        let v1 = verify_pak_bytes(&pak1).unwrap();
        assert_eq!(v1.computed_crc32, v1.header.crc32);
        assert_eq!(v1.slots[5].format, Some(PayloadFormat::Ubi));
        assert_eq!(v1.slots[5].size, NAND_PEB_SIZE);
        assert_eq!(v1.slots[0].size, 0);

        let mut b2 = PakBuilder::new().with_magic(PAK_MAGIC_OFFLINE).unwrap();
        b2.set_partition(PartitionSlot::Loader, vec![0x55; 2048])
            .unwrap();
        b2.set_partition(PartitionSlot::Fdt, fake_fdt(1024))
            .unwrap();
        b2.set_partition(PartitionSlot::Uboot, fake_uboot(8192))
            .unwrap();
        b2.set_partition(PartitionSlot::Kernel, fake_kernel(12_288))
            .unwrap();
        b2.set_partition(PartitionSlot::Rootfs, fake_ubi(2 * peb))
            .unwrap();
        b2.set_partition(PartitionSlot::App, fake_ubi(peb)).unwrap();
        let (pak2, _) = b2.build_vec().unwrap();
        let v2 = verify_pak_bytes(&pak2).unwrap();
        assert_eq!(v2.header.magic, PAK_MAGIC_OFFLINE);
        assert_eq!(v2.slots[0].format, Some(PayloadFormat::LoaderRaw));
        assert_eq!(v2.slots[1].format, Some(PayloadFormat::Fdt));
        assert_eq!(v2.slots[2].format, Some(PayloadFormat::Bcl1Uboot));
        assert_eq!(v2.slots[3].format, Some(PayloadFormat::LegacyUImage));
        assert_eq!(v2.slots[4].format, Some(PayloadFormat::Ubi));
        assert_eq!(v2.slots[5].format, Some(PayloadFormat::Ubi));
        assert_eq!(v2.slots[6].size, 0);
    }

    #[test]
    fn detects_bit_flip_crc_failure_and_rejects_tampered_partition_table() {
        let peb = NAND_PEB_SIZE as usize;
        let mut b = PakBuilder::new();
        b.set_partition(PartitionSlot::App, fake_ubi(peb)).unwrap();
        let (pak, hdr) = b.build_vec().unwrap();

        let mut bad_payload = pak.clone();
        bad_payload[PAK_HEADER_LEN + 100] ^= 0x01;
        assert!(matches!(
            verify_pak_bytes(&bad_payload),
            Err(PakError::CrcMismatch { .. })
        ));

        let mut bad_img_tbl = pak.clone();
        let ver_off = IMAGE_TABLE_OFFSET + 5 * IMAGE_DESC_LEN + 32;
        bad_img_tbl[ver_off] ^= 0x01;
        assert!(matches!(
            verify_pak_bytes(&bad_img_tbl),
            Err(PakError::CrcMismatch { .. })
        ));

        // B3 critical security regression: `0x02cc..0x060f` is outside the v1 `.pak` CRC32
        // domain, so tampering with `flash_addr` or `partition_size` leaves CRC32 valid —
        // both `verify_pak_bytes` and `StreamingPakVerifier` MUST still reject it!
        let mut tampered_addr = pak.clone();
        let slot5_flash_addr_off = PART_TABLE_OFFSET + 5 * PART_DESC_LEN + 0x20;
        tampered_addr[slot5_flash_addr_off..slot5_flash_addr_off + 4]
            .copy_from_slice(&0x0008_0000u32.to_le_bytes()); // redirect mtd5 -> uboot!
        // Confirm CRC32 itself is unchanged (proving partition table is outside CRC domain)
        let mut check_crc = UninvertedCrc32::new();
        check_crc.update(&tampered_addr[PAK_HEADER_LEN..]);
        check_crc.update(&CRC_DOMAIN_WORD.to_le_bytes());
        check_crc.update(&tampered_addr[IMAGE_TABLE_OFFSET..PART_TABLE_OFFSET]);
        assert_eq!(check_crc.finalize(), hdr.crc32);

        assert!(matches!(
            verify_pak_bytes(&tampered_addr),
            Err(PakError::PartitionTableMismatch {
                idx: 5,
                field: "flash_addr"
            })
        ));
        let h_tampered: &[u8; PAK_HEADER_SIZE] =
            tampered_addr[..PAK_HEADER_SIZE].try_into().unwrap();
        assert!(matches!(
            StreamingPakVerifier::new(h_tampered, tampered_addr.len() as u64),
            Err(PakError::PartitionTableMismatch {
                idx: 5,
                field: "flash_addr"
            })
        ));

        // Tampered `partition_size` on slot 5 is also rejected
        let mut tampered_psize = pak.clone();
        let slot5_psize_off = PART_TABLE_OFFSET + 5 * PART_DESC_LEN + 0x48;
        tampered_psize[slot5_psize_off..slot5_psize_off + 4]
            .copy_from_slice(&0x00f0_0000u32.to_le_bytes());
        assert!(matches!(
            verify_pak_bytes(&tampered_psize),
            Err(PakError::PartitionTableMismatch {
                idx: 5,
                field: "partition_size"
            })
        ));

        // Tampered `mtd_dev` on slot 5 is also rejected
        let mut tampered_mtd = pak.clone();
        let slot5_mtd_off = PART_TABLE_OFFSET + 5 * PART_DESC_LEN + 0x24;
        tampered_mtd[slot5_mtd_off..slot5_mtd_off + 9].copy_from_slice(b"/dev/mtd2");
        assert!(matches!(
            verify_pak_bytes(&tampered_mtd),
            Err(PakError::PartitionTableMismatch {
                idx: 5,
                field: "mtd_dev"
            })
        ));

        // Invalid board_id rejected by unified `verify_pak_bytes` (M10)
        let mut bad_board = pak;
        bad_board[8..12].copy_from_slice(&0x0000_9902u32.to_le_bytes());
        assert!(matches!(
            verify_pak_bytes(&bad_board),
            Err(PakError::InvalidBoardId { board_id: 0x99, .. })
        ));
    }

    #[test]
    fn rejects_safe_and_hard_app_size_limits_peb_alignment_and_bad_magic() {
        let peb = NAND_PEB_SIZE as usize;
        // Unaligned UBI payload (not a multiple of 128 KiB PEB) rejected at build & verify (H4)
        let mut b = PakBuilder::new();
        assert!(matches!(
            b.set_partition(PartitionSlot::App, fake_ubi(4096)),
            Err(PakError::UnalignedUbiPayload { .. })
        ));
        assert!(matches!(
            b.set_partition(PartitionSlot::Rootfs, fake_ubi(4096)),
            Err(PakError::UnalignedUbiPayload { .. })
        ));

        // Exceeds safe 83-PEB UBI ceiling (0x00a6_0000) by default (84 PEBs = 0x00a8_0000)
        let over_safe = fake_ubi(APP_SAFE_MAX_BYTES as usize + peb);
        assert!(matches!(
            b.set_partition(PartitionSlot::App, over_safe.clone()),
            Err(PakError::AppExceedsSafeUbiLimit { .. })
        ));

        // Explicit opt-in allows between safe ceiling and hard `< 0x00b0_0000`,
        // while default verifiers still reject > APP_SAFE_MAX_BYTES (H4)!
        let mut b_unsafe = PakBuilder::new().allow_unsafe_app_size(true);
        b_unsafe
            .set_partition(PartitionSlot::App, over_safe)
            .unwrap();
        let (unsafe_pak, _) = b_unsafe.build_vec().unwrap();
        assert!(matches!(
            verify_pak_bytes(&unsafe_pak),
            Err(PakError::AppExceedsSafeUbiLimit { .. })
        ));
        let h_unsafe: &[u8; PAK_HEADER_SIZE] = unsafe_pak[..PAK_HEADER_SIZE].try_into().unwrap();
        assert!(matches!(
            StreamingPakVerifier::new(h_unsafe, unsafe_pak.len() as u64),
            Err(PakError::AppExceedsSafeUbiLimit { .. })
        ));
        assert!(verify_pak_bytes_with_options(&unsafe_pak, true).is_ok());

        // Equal to 0x00b0_0000 is ALWAYS rejected (U-Boot requires strictly `< partition_size`)
        let at_hard = fake_ubi(APP_HARD_LIMIT_BYTES as usize);
        assert!(matches!(
            b_unsafe.set_partition(PartitionSlot::App, at_hard),
            Err(PakError::PayloadTooLarge { .. })
        ));

        // Bad UBI# magic on app
        assert!(matches!(
            b.set_partition(PartitionSlot::App, vec![0xde; peb]),
            Err(PakError::InvalidPayloadMagic { .. })
        ));

        // Bad FDT magic on fdt
        assert!(matches!(
            b.set_partition(PartitionSlot::Fdt, vec![0x00, 0x01, 0x02, 0x03]),
            Err(PakError::InvalidPayloadMagic { .. })
        ));

        assert!(matches!(b.build_vec(), Err(PakError::EmptyBuild)));
    }

    #[test]
    fn streaming_verifier_handles_app_only_and_6part_and_upgrade_info() {
        let peb = NAND_PEB_SIZE as usize;
        // 1. App-only .pak streamed in tiny 4093-byte chunks
        let app_payload = fake_ubi(peb);
        let mut b1 = PakBuilder::new();
        b1.set_partition(PartitionSlot::App, app_payload.clone())
            .unwrap();
        let (pak1, hdr1) = b1.build_vec().unwrap();

        let h1: &[u8; PAK_HEADER_SIZE] = pak1[..PAK_HEADER_SIZE].try_into().unwrap();
        let mut sv1 = StreamingPakVerifier::new(h1, pak1.len() as u64).unwrap();
        for chunk in pak1[PAK_HEADER_SIZE..].chunks(4093) {
            sv1.feed(chunk).unwrap();
        }
        let res1 = sv1.finish().unwrap();
        assert_eq!(res1.computed_crc32, hdr1.crc32);
        assert_eq!(res1.partitions.len(), 1);
        assert_eq!(res1.partitions[0].layout.name, "app");
        assert_eq!(
            res1.partitions[0].layout.mtd9_flash_addr(),
            MTD9_PAYLOAD_FLASH_BASE
        );
        assert_eq!(
            res1.partitions[0].image_crc32,
            crc32_uninverted(&app_payload)
        );

        let uinfo = res1.build_upgrade_info().unwrap();
        let ubytes = uinfo.to_bytes().unwrap();
        let reparsed = UpgradeInfo::from_bytes(&ubytes).unwrap();
        assert_eq!(reparsed.entries.len(), 1);
        assert_eq!(reparsed.entries[0].name, "app");
        assert_eq!(reparsed.entries[0].start, MTD9_PAYLOAD_FLASH_BASE);

        // 2. Full 6-partition .pak streamed in arbitrary chunks (including unaligned fdt length)
        let mut b6 = PakBuilder::new();
        b6.set_partition(PartitionSlot::Loader, vec![0x55; 1024])
            .unwrap();
        b6.set_partition(PartitionSlot::Fdt, fake_fdt(513)).unwrap(); // unaligned (+3B 0xFF pad)
        b6.set_partition(PartitionSlot::Uboot, fake_uboot(4096))
            .unwrap();
        b6.set_partition(PartitionSlot::Kernel, fake_kernel(6144))
            .unwrap();
        b6.set_partition(PartitionSlot::Rootfs, fake_ubi(peb))
            .unwrap();
        b6.set_partition(PartitionSlot::App, fake_ubi(peb)).unwrap();
        let (pak6, hdr6) = b6.build_vec().unwrap();

        let h6: &[u8; PAK_HEADER_SIZE] = pak6[..PAK_HEADER_SIZE].try_into().unwrap();
        let mut sv6 = StreamingPakVerifier::new(h6, pak6.len() as u64).unwrap();
        for chunk in pak6[PAK_HEADER_SIZE..].chunks(4099) {
            sv6.feed(chunk).unwrap();
        }
        let res6 = sv6.finish().unwrap();
        assert_eq!(res6.computed_crc32, hdr6.crc32);
        assert_eq!(res6.partitions.len(), 6);
        assert_eq!(res6.partitions[1].layout.size, 513);
        assert_eq!(res6.partitions[1].layout.aligned_size, 516);
        let uinfo6 = res6.build_upgrade_info().unwrap();
        assert_eq!(uinfo6.entries.len(), 6);
        assert!(UpgradeInfo::from_bytes(&uinfo6.to_bytes().unwrap()).is_ok());
    }

    #[test]
    fn streaming_verifier_detects_bit_flip_truncation_and_named_zero_slot() {
        let peb = NAND_PEB_SIZE as usize;
        let mut b = PakBuilder::new();
        b.set_partition(PartitionSlot::App, fake_ubi(peb)).unwrap();
        let (pak, _) = b.build_vec().unwrap();

        // Bit flip -> CrcMismatch on finish
        let mut flipped = pak.clone();
        flipped[PAK_HEADER_SIZE + 77] ^= 0x80;
        let hf: &[u8; PAK_HEADER_SIZE] = flipped[..PAK_HEADER_SIZE].try_into().unwrap();
        let mut sv_flip = StreamingPakVerifier::new(hf, flipped.len() as u64).unwrap();
        sv_flip.feed(&flipped[PAK_HEADER_SIZE..]).unwrap();
        assert!(matches!(
            sv_flip.finish(),
            Err(PakError::CrcMismatch { .. })
        ));

        // Truncated stream -> StreamLengthMismatch on finish
        let h: &[u8; PAK_HEADER_SIZE] = pak[..PAK_HEADER_SIZE].try_into().unwrap();
        let mut sv_trunc = StreamingPakVerifier::new(h, pak.len() as u64).unwrap();
        sv_trunc
            .feed(&pak[PAK_HEADER_SIZE..pak.len() - 10])
            .unwrap();
        assert!(matches!(
            sv_trunc.finish(),
            Err(PakError::StreamLengthMismatch { .. })
        ));

        // Named zero-size slot (U-Boot trap) -> rejected up front by validate_for_total_len
        let mut bad_named = pak;
        let slot0_name_off = IMAGE_TABLE_OFFSET;
        bad_named[slot0_name_off..slot0_name_off + 6].copy_from_slice(b"loader");
        let h_bad: &[u8; PAK_HEADER_SIZE] = bad_named[..PAK_HEADER_SIZE].try_into().unwrap();
        assert!(matches!(
            StreamingPakVerifier::new(h_bad, bad_named.len() as u64),
            Err(PakError::UnusedSlotHasName { idx: 0, .. })
        ));
    }
}
