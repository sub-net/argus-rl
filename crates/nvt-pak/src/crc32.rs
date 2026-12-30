//! Un-inverted IEEE 802.3 CRC32 (reflected polynomial `0xEDB8_8320`,
//! `init = 0x0000_0000`, `xorout = 0x0000_0000`).
//!
//! Verified in `abi-spec/01-system.md`: Reolink `.pak` / `.paks` containers use
//! the standard reflected IEEE 802.3 lookup table WITHOUT pre- or post-inversion.

/// Reflected IEEE 802.3 CRC32 polynomial.
pub const IEEE_POLY_REFLECTED: u32 = 0xedb8_8320;

const fn build_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ IEEE_POLY_REFLECTED;
            } else {
                crc >>= 1;
            }
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

const CRC32_TABLE: [u32; 256] = build_table();

/// Streaming un-inverted IEEE 802.3 CRC32 hasher (`init = 0`, `xorout = 0`).
#[derive(Debug, Clone, Copy, Default)]
pub struct UninvertedCrc32 {
    state: u32,
}

impl UninvertedCrc32 {
    /// Create a new hasher initialized to `0x0000_0000`.
    #[inline]
    pub const fn new() -> Self {
        Self { state: 0 }
    }

    /// Create a hasher starting from an explicit state (useful for testing against
    /// standard inverted IEEE 802.3 vectors).
    #[inline]
    pub const fn from_state(state: u32) -> Self {
        Self { state }
    }

    /// Feed a slice of bytes into the running CRC32 state.
    #[inline]
    pub fn update(&mut self, data: &[u8]) {
        let mut crc = self.state;
        for &b in data {
            let idx = ((crc ^ u32::from(b)) & 0xff) as usize;
            crc = (crc >> 8) ^ CRC32_TABLE[idx];
        }
        self.state = crc;
    }

    /// Return the un-inverted CRC32 value (no final XOR).
    #[inline]
    pub const fn finalize(self) -> u32 {
        self.state
    }
}

/// One-shot un-inverted IEEE 802.3 CRC32 (`init = 0`, `xorout = 0`).
#[inline]
pub fn crc32_uninverted(data: &[u8]) -> u32 {
    let mut h = UninvertedCrc32::new();
    h.update(data);
    h.finalize()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_matches_standard_ieee_802_3_check_vector() {
        // Standard IEEE 802.3 CRC32("123456789") = 0xCBF43926 uses the exact same
        // reflected table with init = 0xFFFFFFFF and xorout = 0xFFFFFFFF.
        let mut h = UninvertedCrc32::from_state(0xffff_ffff);
        h.update(b"123456789");
        assert_eq!(h.finalize() ^ 0xffff_ffff, 0xcbf4_3926);
    }

    #[test]
    fn uninverted_crc32_properties_and_streaming() {
        // Empty and all-zero inputs hash to 0 when init = 0 and xorout = 0.
        assert_eq!(crc32_uninverted(b""), 0);
        assert_eq!(crc32_uninverted(&[0u8; 32]), 0);

        // Known un-inverted vector for "123456789" (init=0, xorout=0, poly=0xEDB88320):
        // Verified algebraically: diff from standard is only init=0xFFFFFFFF * x^(8*9) + xorout.
        let full = crc32_uninverted(b"123456789");
        assert_ne!(full, 0xcbf4_3926);
        assert_eq!(full, 0x2dfd_2d88);

        // Streaming chunks produce identical result to one-shot.
        let mut s = UninvertedCrc32::new();
        s.update(b"1234");
        s.update(b"56789");
        assert_eq!(s.finalize(), full);

        // Single-bit flip changes CRC.
        assert_ne!(crc32_uninverted(b"123456788"), full);
    }
}
