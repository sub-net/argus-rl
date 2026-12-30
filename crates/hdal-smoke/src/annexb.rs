//! Zero-allocation Annex-B start-code scanner and H.265 / H.264 NAL unit validator.

use std::fmt;

/// Video codec expected on a stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codec {
    H265,
    H264,
}

impl Codec {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::H265 => "H.265",
            Self::H264 => "H.264",
        }
    }
}

impl fmt::Display for Codec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Well-known H.265 (HEVC) NAL unit types (ITU-T H.265 Table 7-1).
pub mod h265_nal {
    #[cfg(test)]
    pub const TRAIL_R: u8 = 1;
    pub const IDR_W_RADL: u8 = 19;
    pub const IDR_N_LP: u8 = 20;
    pub const VPS: u8 = 32;
    pub const SPS: u8 = 33;
    pub const PPS: u8 = 34;
}

/// Well-known H.264 (AVC) NAL unit types (ITU-T H.264 Table 7-1).
pub mod h264_nal {
    pub const IDR_SLICE: u8 = 5;
    pub const SPS: u8 = 7;
    pub const PPS: u8 = 8;
}

/// Classification of a single parsed NAL unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParsedNal {
    /// Raw NAL unit type number (`0..63` for H.265, `1..31` for H.264).
    pub nal_type: u8,
}

/// Error produced when an Annex-B pack is malformed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnnexBError {
    /// Pack is empty.
    EmptyPack,
    /// Pack does not begin with a 3-byte (`00 00 01`) or 4-byte (`00 00 00 01`) start code.
    MissingStartCode,
    /// A start code was found without a complete NAL header following it.
    TruncatedNalHeader,
    /// `forbidden_zero_bit` (MSB of first NAL header byte) is set to 1.
    ForbiddenZeroBitSet,
    /// H.265 `nuh_temporal_id_plus1` (low 3 bits of second NAL header byte) is 0.
    InvalidHevcTemporalId,
    /// H.264 `nal_unit_type` is 0 (unspecified/invalid).
    InvalidAvcNalType,
}

impl fmt::Display for AnnexBError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyPack => f.write_str("empty bitstream pack"),
            Self::MissingStartCode => f.write_str("missing Annex-B start code at pack boundary"),
            Self::TruncatedNalHeader => f.write_str("truncated NAL header after start code"),
            Self::ForbiddenZeroBitSet => f.write_str("NAL forbidden_zero_bit is non-zero"),
            Self::InvalidHevcTemporalId => f.write_str("H.265 nuh_temporal_id_plus1 is zero"),
            Self::InvalidAvcNalType => f.write_str("H.264 nal_unit_type is zero"),
        }
    }
}

/// Logical view over a contiguous or ring-buffer-wrapped byte span.
///
/// Allows scanning packs that wrap around the end of an mmap ring buffer with
/// zero heap allocation and zero copies.
#[derive(Debug, Clone, Copy)]
struct TwoSlice<'a> {
    first: &'a [u8],
    second: &'a [u8],
}

impl<'a> TwoSlice<'a> {
    #[inline]
    const fn new(first: &'a [u8], second: &'a [u8]) -> Self {
        Self { first, second }
    }

    #[inline]
    const fn len(&self) -> usize {
        self.first.len() + self.second.len()
    }

    #[inline]
    fn get(&self, idx: usize) -> Option<u8> {
        if idx < self.first.len() {
            Some(self.first[idx])
        } else {
            self.second.get(idx - self.first.len()).copied()
        }
    }

    /// Return start-code length (`3` or `4`) if a start code starts at `pos`.
    #[inline]
    fn start_code_at(&self, pos: usize) -> Option<u8> {
        let b0 = self.get(pos)?;
        if b0 != 0 {
            return None;
        }
        let b1 = self.get(pos + 1)?;
        if b1 != 0 {
            return None;
        }
        let b2 = self.get(pos + 2)?;
        if b2 == 1 {
            return Some(3);
        }
        if b2 == 0 && self.get(pos + 3) == Some(1) {
            return Some(4);
        }
        None
    }

    /// Find the next start code at or after `from`, returning `(offset, sc_len)`.
    fn find_next_start_code(&self, from: usize) -> Option<(usize, u8)> {
        // Fast path for contiguous slices (the common case).
        if self.second.is_empty() {
            return find_start_code_contiguous(self.first, from);
        }
        let total = self.len();
        if from + 3 > total {
            return None;
        }
        let mut i = from;
        while i + 3 <= total {
            if let Some(sc_len) = self.start_code_at(i) {
                return Some((i, sc_len));
            }
            i += 1;
        }
        None
    }
}

/// Fast contiguous Annex-B start code search (`00 00 01` or `00 00 00 01`).
#[inline]
fn find_start_code_contiguous(buf: &[u8], from: usize) -> Option<(usize, u8)> {
    let len = buf.len();
    if from + 3 > len {
        return None;
    }
    let mut i = from;
    while i + 3 <= len {
        if buf[i] == 0 && buf[i + 1] == 0 {
            if buf[i + 2] == 1 {
                return Some((i, 3));
            }
            if buf[i + 2] == 0 && i + 3 < len && buf[i + 3] == 1 {
                return Some((i, 4));
            }
        }
        i += 1;
    }
    None
}

/// Parse and validate a NAL unit header from its first 1–2 bytes.
#[inline]
pub fn parse_nal_header(codec: Codec, b0: u8, b1: Option<u8>) -> Result<u8, AnnexBError> {
    if (b0 & 0x80) != 0 {
        return Err(AnnexBError::ForbiddenZeroBitSet);
    }
    match codec {
        Codec::H265 => {
            let b1 = b1.ok_or(AnnexBError::TruncatedNalHeader)?;
            if (b1 & 0x07) == 0 {
                return Err(AnnexBError::InvalidHevcTemporalId);
            }
            Ok((b0 >> 1) & 0x3f)
        }
        Codec::H264 => {
            let nal_type = b0 & 0x1f;
            if nal_type == 0 {
                return Err(AnnexBError::InvalidAvcNalType);
            }
            Ok(nal_type)
        }
    }
}

/// Scan every Annex-B NAL unit in a possibly ring-buffer-wrapped pack `(first, second)`.
///
/// The pack must start with an Annex-B start code (`00 00 00 01` or `00 00 01`).
/// Calls `on_nal` once per validated NAL unit and returns the count of NAL units found.
pub fn scan_annexb_two_slice<F>(
    codec: Codec,
    first: &[u8],
    second: &[u8],
    mut on_nal: F,
) -> Result<usize, AnnexBError>
where
    F: FnMut(ParsedNal),
{
    let view = TwoSlice::new(first, second);
    let total = view.len();
    if total == 0 {
        return Err(AnnexBError::EmptyPack);
    }

    let first_sc_len = view.start_code_at(0).ok_or(AnnexBError::MissingStartCode)?;
    let mut nal_count = 0usize;
    let mut sc_pos = 0usize;
    let mut sc_len = first_sc_len;

    loop {
        let payload_start = sc_pos + usize::from(sc_len);
        let next = view.find_next_start_code(payload_start);
        let payload_end = match next {
            Some((next_pos, _)) => next_pos,
            None => total,
        };
        let payload_len = payload_end.saturating_sub(payload_start);

        let b0 = if payload_len >= 1 {
            view.get(payload_start)
                .ok_or(AnnexBError::TruncatedNalHeader)?
        } else {
            return Err(AnnexBError::TruncatedNalHeader);
        };
        let b1 = if payload_len >= 2 {
            view.get(payload_start + 1)
        } else {
            None
        };

        let nal_type = parse_nal_header(codec, b0, b1)?;
        on_nal(ParsedNal { nal_type });
        nal_count += 1;

        match next {
            Some((next_pos, next_sc_len)) => {
                sc_pos = next_pos;
                sc_len = next_sc_len;
            }
            None => break,
        }
    }

    Ok(nal_count)
}

/// Cumulative stream-level Annex-B / NAL validation state (zero allocations).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamValidator {
    pub codec: Codec,
    pub vps_count: u64,
    pub sps_count: u64,
    pub pps_count: u64,
    pub idr_count: u64,
    pub non_idr_count: u64,
    pub total_nals: u64,
    pub malformed_packs: u64,
    pub last_error: Option<AnnexBError>,
}

impl StreamValidator {
    pub const fn new(codec: Codec) -> Self {
        Self {
            codec,
            vps_count: 0,
            sps_count: 0,
            pps_count: 0,
            idr_count: 0,
            non_idr_count: 0,
            total_nals: 0,
            malformed_packs: 0,
            last_error: None,
        }
    }

    /// Feed one Annex-B pack (contiguous or ring-wrapped) into the validator.
    pub fn inspect_pack(&mut self, first: &[u8], second: &[u8]) -> Result<usize, AnnexBError> {
        let codec = self.codec;
        let res = scan_annexb_two_slice(codec, first, second, |nal| {
            self.total_nals += 1;
            match codec {
                Codec::H265 => match nal.nal_type {
                    h265_nal::VPS => self.vps_count += 1,
                    h265_nal::SPS => self.sps_count += 1,
                    h265_nal::PPS => self.pps_count += 1,
                    h265_nal::IDR_W_RADL | h265_nal::IDR_N_LP => self.idr_count += 1,
                    _ => self.non_idr_count += 1,
                },
                Codec::H264 => match nal.nal_type {
                    h264_nal::SPS => self.sps_count += 1,
                    h264_nal::PPS => self.pps_count += 1,
                    h264_nal::IDR_SLICE => self.idr_count += 1,
                    _ => self.non_idr_count += 1,
                },
            }
        });

        if let Err(err) = res {
            self.malformed_packs += 1;
            self.last_error = Some(err);
        }
        res
    }

    /// Returns true if all required parameter sets for this codec were observed.
    pub const fn headers_verified(&self) -> bool {
        match self.codec {
            Codec::H265 => self.vps_count > 0 && self.sps_count > 0 && self.pps_count > 0,
            Codec::H264 => self.sps_count > 0 && self.pps_count > 0,
        }
    }

    /// Final pass/fail verification over the whole stream run.
    pub fn verify_complete(&self, frames_pulled: u64) -> Result<(), String> {
        if frames_pulled == 0 {
            return Err(format!("{}: pulled 0 frames", self.codec));
        }
        if self.malformed_packs > 0 {
            return Err(format!(
                "{}: {} malformed Annex-B pack(s) (last: {:?})",
                self.codec, self.malformed_packs, self.last_error
            ));
        }
        match self.codec {
            Codec::H265 => {
                if self.vps_count == 0 {
                    return Err("H.265: missing VPS (NAL 32)".to_owned());
                }
                if self.sps_count == 0 {
                    return Err("H.265: missing SPS (NAL 33)".to_owned());
                }
                if self.pps_count == 0 {
                    return Err("H.265: missing PPS (NAL 34)".to_owned());
                }
                if self.idr_count == 0 {
                    return Err("H.265: missing IDR (NAL 19/20)".to_owned());
                }
            }
            Codec::H264 => {
                if self.sps_count == 0 {
                    return Err("H.264: missing SPS (NAL 7)".to_owned());
                }
                if self.pps_count == 0 {
                    return Err("H.264: missing PPS (NAL 8)".to_owned());
                }
                if self.idr_count == 0 {
                    return Err("H.264: missing IDR (NAL 5)".to_owned());
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn h265_nal_bytes(sc4: bool, nal_type: u8, payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        if sc4 {
            out.extend_from_slice(&[0, 0, 0, 1]);
        } else {
            out.extend_from_slice(&[0, 0, 1]);
        }
        // HEVC header: forbidden=0, nal_type (6 bits), layer_id=0, temporal_id_plus1=1
        out.push((nal_type & 0x3f) << 1);
        out.push(0x01);
        out.extend_from_slice(payload);
        out
    }

    fn h264_nal_bytes(sc4: bool, nal_type: u8, payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        if sc4 {
            out.extend_from_slice(&[0, 0, 0, 1]);
        } else {
            out.extend_from_slice(&[0, 0, 1]);
        }
        // AVC header: forbidden=0, nal_ref_idc=3, nal_type (5 bits)
        out.push(0x60 | (nal_type & 0x1f));
        out.extend_from_slice(payload);
        out
    }

    #[test]
    fn validates_h265_vps_sps_pps_idr_and_trail() {
        let mut v = StreamValidator::new(Codec::H265);
        let vps = h265_nal_bytes(true, h265_nal::VPS, &[0xaa, 0xbb]);
        let sps = h265_nal_bytes(true, h265_nal::SPS, &[0xcc, 0xdd]);
        let pps = h265_nal_bytes(false, h265_nal::PPS, &[0xee]);
        let idr = h265_nal_bytes(true, h265_nal::IDR_W_RADL, &[0x11, 0x22, 0x33]);
        let idr2 = h265_nal_bytes(true, h265_nal::IDR_N_LP, &[0x44]);
        let trail = h265_nal_bytes(true, h265_nal::TRAIL_R, &[0x55]);

        assert_eq!(v.inspect_pack(&vps, &[]).unwrap(), 1);
        assert_eq!(v.inspect_pack(&sps, &[]).unwrap(), 1);
        assert_eq!(v.inspect_pack(&pps, &[]).unwrap(), 1);
        assert_eq!(v.inspect_pack(&idr, &[]).unwrap(), 1);
        assert_eq!(v.inspect_pack(&idr2, &[]).unwrap(), 1);
        assert_eq!(v.inspect_pack(&trail, &[]).unwrap(), 1);

        assert_eq!(v.vps_count, 1);
        assert_eq!(v.sps_count, 1);
        assert_eq!(v.pps_count, 1);
        assert_eq!(v.idr_count, 2);
        assert_eq!(v.non_idr_count, 1);
        assert!(v.headers_verified());
        assert!(v.verify_complete(3).is_ok());
    }

    #[test]
    fn validates_h264_sps_pps_idr_combined_and_split() {
        let mut combined = Vec::new();
        combined.extend_from_slice(&h264_nal_bytes(true, h264_nal::SPS, &[0x4d, 0x00, 0x1f]));
        combined.extend_from_slice(&h264_nal_bytes(false, h264_nal::PPS, &[0xee, 0x3c]));
        combined.extend_from_slice(&h264_nal_bytes(true, h264_nal::IDR_SLICE, &[0x88, 0x84]));

        let mut v = StreamValidator::new(Codec::H264);
        assert_eq!(v.inspect_pack(&combined, &[]).unwrap(), 3);
        assert_eq!(v.sps_count, 1);
        assert_eq!(v.pps_count, 1);
        assert_eq!(v.idr_count, 1);
        assert!(v.headers_verified());
        assert!(v.verify_complete(1).is_ok());

        // Test every possible ring-buffer wrap split point across the combined pack.
        for split in 1..combined.len() {
            let mut wrapped = StreamValidator::new(Codec::H264);
            let n = wrapped
                .inspect_pack(&combined[..split], &combined[split..])
                .expect("wrapped split should parse identically");
            assert_eq!(n, 3);
            assert_eq!(wrapped.sps_count, 1);
            assert_eq!(wrapped.pps_count, 1);
            assert_eq!(wrapped.idr_count, 1);
        }
    }

    #[test]
    fn detects_malformed_packs_and_missing_headers() {
        let mut v = StreamValidator::new(Codec::H265);

        // Empty pack
        assert_eq!(v.inspect_pack(&[], &[]), Err(AnnexBError::EmptyPack));

        // Missing Annex-B start code
        assert_eq!(
            v.inspect_pack(&[0x01, 0x02, 0x03, 0x04], &[]),
            Err(AnnexBError::MissingStartCode)
        );

        // Truncated HEVC header (only 1 byte after start code)
        assert_eq!(
            v.inspect_pack(&[0, 0, 0, 1, 0x40], &[]),
            Err(AnnexBError::TruncatedNalHeader)
        );

        // forbidden_zero_bit set
        assert_eq!(
            v.inspect_pack(&[0, 0, 0, 1, 0x80, 0x01], &[]),
            Err(AnnexBError::ForbiddenZeroBitSet)
        );

        // HEVC temporal_id_plus1 == 0
        assert_eq!(
            v.inspect_pack(&[0, 0, 0, 1, 0x40, 0x00], &[]),
            Err(AnnexBError::InvalidHevcTemporalId)
        );
        assert_eq!(v.malformed_packs, 5);
        assert!(v.verify_complete(5).is_err());

        // Missing H.265 VPS
        let mut missing_vps = StreamValidator::new(Codec::H265);
        missing_vps
            .inspect_pack(&h265_nal_bytes(true, h265_nal::SPS, &[1]), &[])
            .unwrap();
        missing_vps
            .inspect_pack(&h265_nal_bytes(true, h265_nal::PPS, &[1]), &[])
            .unwrap();
        missing_vps
            .inspect_pack(&h265_nal_bytes(true, h265_nal::IDR_W_RADL, &[1]), &[])
            .unwrap();
        assert!(!missing_vps.headers_verified());
        assert!(missing_vps.verify_complete(1).unwrap_err().contains("VPS"));

        // Missing H.264 PPS + invalid H.264 type 0
        let mut avc = StreamValidator::new(Codec::H264);
        avc.inspect_pack(&h264_nal_bytes(true, h264_nal::SPS, &[1]), &[])
            .unwrap();
        avc.inspect_pack(&h264_nal_bytes(true, h264_nal::IDR_SLICE, &[1]), &[])
            .unwrap();
        assert!(!avc.headers_verified());
        assert!(avc.verify_complete(1).unwrap_err().contains("PPS"));

        let mut bad_avc = StreamValidator::new(Codec::H264);
        assert_eq!(
            bad_avc.inspect_pack(&[0, 0, 1, 0x60], &[]),
            Err(AnnexBError::InvalidAvcNalType)
        );
    }
}
