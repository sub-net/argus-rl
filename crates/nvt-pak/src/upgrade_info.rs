//! Staged `upgrade_info_t` (`"SPUB"`) descriptor block written to `/dev/mtd9` PEB 0
//! (`0x0248_0000`) for U-Boot's `upgrade all 0x1800000 0x2480000`.
//!
//! Strictly derived from `abi-spec/01-system.md` `[V]`.

use crate::crc32::crc32_uninverted;
use crate::format::{IPC_56064M8MP_PARTITIONS, PakError};

/// `upgrade_info_t` header magic (`0x4255_5053`, `"SPUB"` little-endian). `[V]`
pub const UPGRADE_INFO_MAGIC: u32 = 0x4255_5053;

/// `upgrade_info_t` fixed header size in bytes (`0x18`). `[V]`
pub const UPGRADE_INFO_HEADER_LEN: usize = 24;

/// `upgrade_info_t` per-image descriptor size in bytes (`0x3c`). `[V]`
pub const UPGRADE_INFO_ENTRY_LEN: usize = 60;

/// Maximum entries accepted by U-Boot (`1..=19`). `[V]`
pub const UPGRADE_INFO_MAX_ENTRIES: usize = 19;

/// SPI-NAND physical eraseblock size (128 KiB). `[V]`
pub const NAND_PEB_SIZE: u32 = 0x0002_0000;

/// SPI-NAND physical base of `mtd9` (`download`). `[V]`
pub const MTD9_FLASH_BASE: u32 = 0x0248_0000;

/// Total size of `mtd9` (`download`, 27.5 MiB = 220 PEBs). `[V]`
pub const MTD9_PARTITION_SIZE: u32 = 0x01b8_0000;

/// Offset within `mtd9` where staged partition payloads begin (8 reserved PEBs = 1 MiB). `[V]`
pub const MTD9_PAYLOAD_OFFSET: u32 = 0x0010_0000;

/// Absolute SPI-NAND address of the first staged payload (`0x0258_0000`). `[V]`
pub const MTD9_PAYLOAD_FLASH_BASE: u32 = MTD9_FLASH_BASE + MTD9_PAYLOAD_OFFSET;

/// Maximum available staging bytes in `mtd9` after the 8 reserved PEBs (26.5 MiB = 212 PEBs). `[V]`
pub const MTD9_MAX_STAGING_BYTES: u32 = MTD9_PARTITION_SIZE - MTD9_PAYLOAD_OFFSET;

/// Single 60-byte (`0x3c`) staged partition descriptor inside `upgrade_info_t`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpgradeInfoEntry {
    pub name: String,
    /// 4-byte-aligned payload length (`0 < size < partition_size`).
    pub size: u32,
    /// Absolute SPI-NAND offset inside `mtd9` (e.g. `0x0258_0000`).
    pub start: u32,
    /// Un-inverted IEEE 802.3 CRC32 over `size` bytes (with `0xFF` alignment pad if needed).
    pub crc32: u32,
    /// Target SPI-NAND flash address (e.g. `0x0148_0000` for `mtd5`).
    pub addr: u32,
    /// Target MTD partition size (e.g. `0x00b0_0000` for `mtd5`).
    pub partition_size: u32,
}

/// Complete U-Boot `upgrade_info_t` descriptor block written to `/dev/mtd9` PEB 0.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpgradeInfo {
    pub update: u32,
    pub entries: Vec<UpgradeInfoEntry>,
}

impl UpgradeInfo {
    /// Create a new active `upgrade_info_t` (`update = 1`) from staged partition entries.
    pub fn new(entries: Vec<UpgradeInfoEntry>) -> Result<Self, PakError> {
        if entries.is_empty() || entries.len() > UPGRADE_INFO_MAX_ENTRIES {
            return Err(PakError::InvalidUpgradeInfo(
                "entry count must be in 1..=19",
            ));
        }
        for e in &entries {
            if e.name.is_empty() || e.name.len() >= 32 {
                return Err(PakError::InvalidUpgradeInfo(
                    "entry name must be 1..=31 bytes",
                ));
            }
            if e.partition_size == 0 || e.size == 0 || e.size >= e.partition_size {
                return Err(PakError::InvalidUpgradeInfo(
                    "entry requires strictly 0 < size < partition_size",
                ));
            }
            if !e.size.is_multiple_of(4) {
                return Err(PakError::InvalidUpgradeInfo(
                    "entry size must be 4-byte aligned",
                ));
            }
            if e.start <= 0x024a_0000 || e.start >= MTD9_FLASH_BASE + MTD9_PARTITION_SIZE {
                return Err(PakError::InvalidUpgradeInfo(
                    "entry start outside mtd9 staging window (0x024a0000..0x04000000)",
                ));
            }
            if e.addr >= MTD9_FLASH_BASE {
                return Err(PakError::InvalidUpgradeInfo(
                    "entry target addr must be below mtd9 (0x02480000)",
                ));
            }
            // Defense-in-depth (B3): require every staged flash target to match the
            // authoritative IPC_56064M8MP partition table (`0x02cc..0x060f` in v1 .pak is
            // outside the CRC32 domain and must never be trusted blindly).
            let spec = IPC_56064M8MP_PARTITIONS
                .iter()
                .find(|p| p.name == e.name && p.flash_addr != 0xffff_ffff)
                .ok_or(PakError::InvalidUpgradeInfo(
                    "entry name is not a known IPC_56064M8MP flash partition",
                ))?;
            if e.addr != spec.flash_addr || e.partition_size != spec.partition_size {
                return Err(PakError::InvalidUpgradeInfo(
                    "entry addr/partition_size does not match authoritative IPC_56064M8MP partition table",
                ));
            }
        }
        Ok(Self { update: 1, entries })
    }

    /// Serialize to exact little-endian wire bytes (with valid un-inverted IEEE 802.3 CRC32).
    pub fn to_bytes(&self) -> Result<Vec<u8>, PakError> {
        if self.entries.is_empty() || self.entries.len() > UPGRADE_INFO_MAX_ENTRIES {
            return Err(PakError::InvalidUpgradeInfo(
                "entry count must be in 1..=19",
            ));
        }
        let total = UPGRADE_INFO_HEADER_LEN + self.entries.len() * UPGRADE_INFO_ENTRY_LEN;
        let mut out = vec![0u8; total];
        out[0x00..0x04].copy_from_slice(&UPGRADE_INFO_MAGIC.to_le_bytes());
        // +0x04 crc32 filled below
        out[0x08..0x0c].copy_from_slice(&self.update.to_le_bytes());
        out[0x0c..0x10].copy_from_slice(&(self.entries.len() as u32).to_le_bytes());
        // +0x10 ext_type = 0, +0x14 ext_len = 0

        for (i, e) in self.entries.iter().enumerate() {
            let base = UPGRADE_INFO_HEADER_LEN + i * UPGRADE_INFO_ENTRY_LEN;
            let nb = e.name.as_bytes();
            if nb.len() >= 32 {
                return Err(PakError::StringTooLong {
                    field: "upgrade_info.entry.name",
                    max: 31,
                });
            }
            out[base..base + nb.len()].copy_from_slice(nb);
            out[base + 0x20..base + 0x24].copy_from_slice(&e.size.to_le_bytes());
            out[base + 0x24..base + 0x28].copy_from_slice(&e.start.to_le_bytes());
            out[base + 0x28..base + 0x2c].copy_from_slice(&e.crc32.to_le_bytes());
            out[base + 0x2c..base + 0x30].copy_from_slice(&e.addr.to_le_bytes());
            out[base + 0x30..base + 0x34].copy_from_slice(&e.partition_size.to_le_bytes());
            // +0x34 ext_type = 0, +0x38 ext_len = 0
        }

        let crc = crc32_uninverted(&out[0x08..]);
        out[0x04..0x08].copy_from_slice(&crc.to_le_bytes());
        Ok(out)
    }

    /// Parse and verify an `upgrade_info_t` block (checks magic, count, and CRC32).
    pub fn from_bytes(buf: &[u8]) -> Result<Self, PakError> {
        if buf.len() < UPGRADE_INFO_HEADER_LEN {
            return Err(PakError::InvalidUpgradeInfo(
                "truncated upgrade_info_t header",
            ));
        }
        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        if magic != UPGRADE_INFO_MAGIC {
            return Err(PakError::InvalidUpgradeInfo("invalid upgrade_info_t magic"));
        }
        let stored_crc = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        let update = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
        let num = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]) as usize;
        let ext_len = u32::from_le_bytes([buf[20], buf[21], buf[22], buf[23]]) as usize;

        if num == 0 || num > UPGRADE_INFO_MAX_ENTRIES || ext_len != 0 {
            return Err(PakError::InvalidUpgradeInfo(
                "invalid entry count or ext_len",
            ));
        }
        let needed = UPGRADE_INFO_HEADER_LEN + num * UPGRADE_INFO_ENTRY_LEN;
        if buf.len() < needed {
            return Err(PakError::InvalidUpgradeInfo(
                "truncated upgrade_info_t entries",
            ));
        }
        let computed = crc32_uninverted(&buf[0x08..needed]);
        if computed != stored_crc {
            return Err(PakError::CrcMismatch {
                expected: stored_crc,
                actual: computed,
            });
        }

        let mut entries = Vec::with_capacity(num);
        for i in 0..num {
            let base = UPGRADE_INFO_HEADER_LEN + i * UPGRADE_INFO_ENTRY_LEN;
            let name_raw = &buf[base..base + 32];
            let end = name_raw.iter().position(|&b| b == 0).unwrap_or(32);
            let name = String::from_utf8_lossy(&name_raw[..end]).into_owned();
            entries.push(UpgradeInfoEntry {
                name,
                size: u32::from_le_bytes([
                    buf[base + 0x20],
                    buf[base + 0x21],
                    buf[base + 0x22],
                    buf[base + 0x23],
                ]),
                start: u32::from_le_bytes([
                    buf[base + 0x24],
                    buf[base + 0x25],
                    buf[base + 0x26],
                    buf[base + 0x27],
                ]),
                crc32: u32::from_le_bytes([
                    buf[base + 0x28],
                    buf[base + 0x29],
                    buf[base + 0x2a],
                    buf[base + 0x2b],
                ]),
                addr: u32::from_le_bytes([
                    buf[base + 0x2c],
                    buf[base + 0x2d],
                    buf[base + 0x2e],
                    buf[base + 0x2f],
                ]),
                partition_size: u32::from_le_bytes([
                    buf[base + 0x30],
                    buf[base + 0x31],
                    buf[base + 0x32],
                    buf[base + 0x33],
                ]),
            });
        }

        Ok(Self { update, entries })
    }
}

/// Round `size` up to the next multiple of `NAND_PEB_SIZE` (128 KiB).
#[inline]
pub const fn align_up_peb(size: u32) -> Option<u32> {
    let rem = size % NAND_PEB_SIZE;
    if rem == 0 {
        Some(size)
    } else {
        size.checked_add(NAND_PEB_SIZE - rem)
    }
}

/// Round `size` up to the next 4-byte boundary (U-Boot per-image CRC alignment).
#[inline]
pub const fn align_up_4(size: u32) -> Option<u32> {
    let rem = size % 4;
    if rem == 0 {
        Some(size)
    } else {
        size.checked_add(4 - rem)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upgrade_info_round_trip_and_crc_check() {
        let info = UpgradeInfo::new(vec![UpgradeInfoEntry {
            name: "app".to_owned(),
            size: 0x0010_0000,
            start: MTD9_PAYLOAD_FLASH_BASE,
            crc32: 0x1234_5678,
            addr: 0x0148_0000,
            partition_size: 0x00b0_0000,
        }])
        .unwrap();

        let bytes = info.to_bytes().unwrap();
        assert_eq!(
            bytes.len(),
            UPGRADE_INFO_HEADER_LEN + UPGRADE_INFO_ENTRY_LEN
        );
        assert_eq!(&bytes[0..4], b"SPUB");

        let parsed = UpgradeInfo::from_bytes(&bytes).unwrap();
        assert_eq!(parsed, info);

        // Flip a bit -> CRC mismatch
        let mut corrupt = bytes;
        corrupt[UPGRADE_INFO_HEADER_LEN + 0x20] ^= 0x01;
        assert!(matches!(
            UpgradeInfo::from_bytes(&corrupt),
            Err(PakError::CrcMismatch { .. })
        ));

        // Tampered target flash addr or partition_size rejected against authoritative spec (B3)
        assert!(matches!(
            UpgradeInfo::new(vec![UpgradeInfoEntry {
                name: "app".to_owned(),
                size: 0x0010_0000,
                start: MTD9_PAYLOAD_FLASH_BASE,
                crc32: 0x1234_5678,
                addr: 0x0008_0000, // forged uboot addr for "app"
                partition_size: 0x00b0_0000,
            }]),
            Err(PakError::InvalidUpgradeInfo(_))
        ));
        assert!(matches!(
            UpgradeInfo::new(vec![UpgradeInfoEntry {
                name: "app".to_owned(),
                size: 0x0010_0000,
                start: MTD9_PAYLOAD_FLASH_BASE,
                crc32: 0x1234_5678,
                addr: 0x0148_0000,
                partition_size: 0x00c0_0000, // forged partition_size
            }]),
            Err(PakError::InvalidUpgradeInfo(_))
        ));
    }
}
