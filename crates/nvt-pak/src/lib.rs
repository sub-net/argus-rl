//! Cleanroom Novatek / Reolink v1 `.pak` and v2 `.paks` firmware container library
//! and U-Boot `upgrade_info_t` (`"SPUB"`) staging support.
//!
//! Zero external dependencies — pure Rust `std`, derived strictly from `abi-spec/01-system.md`.

pub mod crc32;
pub mod format;
pub mod paks;
pub mod upgrade_info;

pub use crc32::{IEEE_POLY_REFLECTED, UninvertedCrc32, crc32_uninverted};
pub use format::{
    APP_HARD_LIMIT_BYTES, APP_SAFE_MAX_BYTES, ActiveSlotLayout, BOARD_ID_IPC_56064M8MP,
    BOARD_ID_WILDCARD, BOARD_VER_IPC_56064M8MP, CRC_DOMAIN_WORD, DEFAULT_IMAGE_VERSION,
    FILE_HEADER_LEN, IMAGE_DESC_LEN, IMAGE_TABLE_OFFSET, IPC_56064M8MP_PARTITIONS, ImageDescriptor,
    MAGIC_BCL1, MAGIC_FDT, MAGIC_SQUASHFS, MAGIC_UBI, MAGIC_UIMAGE, NUM_SLOTS, PAK_HEADER_LEN,
    PAK_HEADER_SIZE, PAK_MAGIC_OFFLINE, PAK_MAGIC_STANDARD, PART_DESC_LEN, PART_TABLE_OFFSET,
    PakBuilder, PakError, PakHeader, PartitionDescriptor, PartitionSlot, PayloadFormat,
    StaticPartitionSpec, StreamedPakVerified, StreamedPartition, StreamingPakVerifier, VerifiedPak,
    VerifiedSlot, validate_payload_magic, verify_pak_bytes, verify_pak_bytes_with_options,
    verify_pak_reader,
};
pub use paks::{
    ContainerKind, PAKS_BOARD_CRC_HEADER_LEN, PAKS_BOARD_HEADER_LEN, PAKS_BOARD_ID_LEN,
    PAKS_BOARD_MAGIC, PAKS_BOARD_VERSION_LEN, PAKS_DST_ADDR_EXTERNAL_MCU, PAKS_HEADER_LEN,
    PAKS_IMAGE_HEADER_LEN, PAKS_IMAGE_MAGIC, PAKS_IMAGE_NAME_LEN, PAKS_IMAGE_VERSION_LEN,
    PAKS_MAGIC_REOL, PAKS_MAGIC_STANDARD, PAKS_MAX_BOARDS, PAKS_MAX_EXT_LEN,
    PAKS_MAX_IMAGES_PER_BOARD, PaksBoardBuilder, PaksBoardHeader, PaksBuilder, PaksError,
    PaksImageHeader, PaksImageInput, PaksOuterHeader, VerifiedPaks, VerifiedPaksBoard,
    VerifiedPaksImage, detect_container_magic, validate_paks_payload_magic, verify_paks_bytes,
    verify_paks_reader,
};
pub use upgrade_info::{
    MTD9_FLASH_BASE, MTD9_MAX_STAGING_BYTES, MTD9_PARTITION_SIZE, MTD9_PAYLOAD_FLASH_BASE,
    MTD9_PAYLOAD_OFFSET, NAND_PEB_SIZE, UPGRADE_INFO_ENTRY_LEN, UPGRADE_INFO_HEADER_LEN,
    UPGRADE_INFO_MAGIC, UPGRADE_INFO_MAX_ENTRIES, UpgradeInfo, UpgradeInfoEntry, align_up_4,
    align_up_peb,
};
