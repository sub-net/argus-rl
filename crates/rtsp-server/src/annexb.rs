//! Zero-allocation Annex-B NAL scanner supporting contiguous and ring-wrapped packs.

use std::fmt;

/// Supported RTSP video codecs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codec {
    H265,
    H264,
}

impl Codec {
    pub const fn rtp_encoding_name(self) -> &'static str {
        match self {
            Self::H265 => "H265",
            Self::H264 => "H264",
        }
    }
}

impl fmt::Display for Codec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::H265 => f.write_str("H.265"),
            Self::H264 => f.write_str("H.264"),
        }
    }
}

/// H.265 NAL unit types relevant to RTSP / RFC 7798.
pub mod h265 {
    pub const IDR_W_RADL: u8 = 19;
    pub const IDR_N_LP: u8 = 20;
    pub const CRA_NUT: u8 = 21;
    pub const VPS: u8 = 32;
    pub const SPS: u8 = 33;
    pub const PPS: u8 = 34;
    pub const FU: u8 = 49;
}

/// H.264 NAL unit types relevant to RTSP / RFC 6184.
pub mod h264 {
    pub const IDR: u8 = 5;
    pub const SPS: u8 = 7;
    pub const PPS: u8 = 8;
    pub const FU_A: u8 = 28;
}

/// Logical two-slice view over a contiguous or ring-buffer-wrapped byte span.
#[derive(Debug, Clone, Copy)]
pub struct TwoSlice<'a> {
    pub first: &'a [u8],
    pub second: &'a [u8],
}

impl<'a> TwoSlice<'a> {
    #[inline]
    pub const fn new(first: &'a [u8], second: &'a [u8]) -> Self {
        Self { first, second }
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.first.len() + self.second.len()
    }

    #[inline]
    pub fn get(&self, idx: usize) -> Option<u8> {
        if idx < self.first.len() {
            Some(self.first[idx])
        } else {
            self.second.get(idx - self.first.len()).copied()
        }
    }

    /// Return two contiguous slices covering byte range `start..end`.
    #[inline]
    pub fn subslice(&self, start: usize, end: usize) -> (&'a [u8], &'a [u8]) {
        let end = end.min(self.len());
        let start = start.min(end);
        let f_len = self.first.len();
        if end <= f_len {
            (&self.first[start..end], &[])
        } else if start >= f_len {
            (&self.second[start - f_len..end - f_len], &[])
        } else {
            (&self.first[start..], &self.second[..end - f_len])
        }
    }

    /// Compare bytes in `start..end` against `other` with zero allocation.
    pub fn eq_slice(&self, start: usize, end: usize, other: &[u8]) -> bool {
        let (a, b) = self.subslice(start, end);
        if a.len() + b.len() != other.len() {
            return false;
        }
        &other[..a.len()] == a && &other[a.len()..] == b
    }

    /// Append bytes in `start..end` to `dst`.
    pub fn append_to(&self, start: usize, end: usize, dst: &mut Vec<u8>) {
        let (a, b) = self.subslice(start, end);
        dst.extend_from_slice(a);
        if !b.is_empty() {
            dst.extend_from_slice(b);
        }
    }

    #[inline]
    fn start_code_at(&self, pos: usize) -> Option<usize> {
        if self.get(pos)? != 0 || self.get(pos + 1)? != 0 {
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

    fn find_next_start_code(&self, from: usize) -> Option<(usize, usize)> {
        if self.second.is_empty() {
            return find_start_code_contiguous(self.first, from);
        }
        let total = self.len();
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

#[inline]
fn find_start_code_contiguous(buf: &[u8], from: usize) -> Option<(usize, usize)> {
    let len = buf.len();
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

/// Extracted NAL unit span within a `TwoSlice` (start code stripped).
#[derive(Debug, Clone, Copy)]
pub struct NalSpan<'a> {
    pub view: TwoSlice<'a>,
    pub start: usize,
    pub end: usize,
    pub nal_type: u8,
}

impl<'a> NalSpan<'a> {
    #[inline]
    pub const fn len(&self) -> usize {
        self.end - self.start
    }

    #[inline]
    pub fn eq_slice(&self, other: &[u8]) -> bool {
        self.view.eq_slice(self.start, self.end, other)
    }

    #[inline]
    pub fn append_to(&self, dst: &mut Vec<u8>) {
        self.view.append_to(self.start, self.end, dst);
    }

    pub fn to_vec(self) -> Vec<u8> {
        let mut out = Vec::with_capacity(self.len());
        self.append_to(&mut out);
        out
    }
}

/// Parse NAL unit type from its first 1–2 bytes.
#[inline]
pub fn extract_nal_type(codec: Codec, b0: u8, b1: Option<u8>) -> Option<u8> {
    if (b0 & 0x80) != 0 {
        return None;
    }
    match codec {
        Codec::H265 => {
            let b1 = b1?;
            if (b1 & 0x07) == 0 {
                return None;
            }
            Some((b0 >> 1) & 0x3f)
        }
        Codec::H264 => {
            let t = b0 & 0x1f;
            (t != 0).then_some(t)
        }
    }
}

/// Returns true if `nal_type` is an IDR / random-access keyframe slice.
#[inline]
pub const fn is_keyframe_nal(codec: Codec, nal_type: u8) -> bool {
    match codec {
        Codec::H265 => matches!(nal_type, h265::IDR_W_RADL | h265::IDR_N_LP | h265::CRA_NUT),
        Codec::H264 => nal_type == h264::IDR,
    }
}

/// Iterate over all valid Annex-B NAL units in `view` (stripping start codes).
///
/// If a pack has no leading start code (e.g. already raw NAL), skips it safely.
/// Performs zero heap allocations.
pub fn for_each_nal<'a, F>(codec: Codec, view: TwoSlice<'a>, mut on_nal: F)
where
    F: FnMut(NalSpan<'a>),
{
    let total = view.len();
    if total < 4 {
        return;
    }
    let Some((mut sc_pos, mut sc_len)) = view.find_next_start_code(0) else {
        return;
    };

    loop {
        let payload_start = sc_pos + sc_len;
        let next = view.find_next_start_code(payload_start);
        let payload_end = match next {
            Some((pos, _)) => pos,
            None => total,
        };

        if payload_end > payload_start {
            let b0 = view.get(payload_start).unwrap_or(0x80);
            let b1 = if payload_end - payload_start >= 2 {
                view.get(payload_start + 1)
            } else {
                None
            };
            if let Some(nal_type) = extract_nal_type(codec, b0, b1) {
                on_nal(NalSpan {
                    view,
                    start: payload_start,
                    end: payload_end,
                    nal_type,
                });
            }
        }

        match next {
            Some((pos, len)) => {
                sc_pos = pos;
                sc_len = len;
            }
            None => break,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scans_contiguous_and_wrapped_nals() {
        let data = [
            0, 0, 0, 1, 0x40, 0x01, 0xaa, // H.265 VPS (32)
            0, 0, 1, 0x42, 0x01, 0xbb, 0xcc, // H.265 SPS (33)
            0, 0, 0, 1, 0x26, 0x01, 0xdd, // H.265 IDR (19)
        ];

        for split in 0..=data.len() {
            let view = TwoSlice::new(&data[..split], &data[split..]);
            let mut types = Vec::new();
            let mut payloads = Vec::new();
            for_each_nal(Codec::H265, view, |nal| {
                types.push(nal.nal_type);
                payloads.push(nal.to_vec());
            });
            assert_eq!(types, vec![32, 33, 19]);
            assert_eq!(payloads[0], vec![0x40, 0x01, 0xaa]);
            assert_eq!(payloads[1], vec![0x42, 0x01, 0xbb, 0xcc]);
            assert_eq!(payloads[2], vec![0x26, 0x01, 0xdd]);
        }
    }
}
