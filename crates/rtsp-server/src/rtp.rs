//! RFC 3550 + RFC 7798 (H.265) + RFC 6184 (H.264) + RFC 3640 (AAC-hbr) RTP packetizers
//! with RFC 2326 §10.12 TCP interleaved framing (`$ + ch + u16_be len`).

use crate::annexb::{Codec, h264, h265};
use crate::sdp::{RTP_AUDIO_PAYLOAD_TYPE, RTP_PAYLOAD_TYPE};

/// Default maximum RTP packet size (header + payload), excluding the 4-byte TCP `$` header.
pub const DEFAULT_MTU: usize = 1400;

/// Minimum allowed RTP MTU (12B RTP header + 4B AU/FU headers + >= 48B payload).
pub const MIN_MTU: usize = 64;

/// RTP fixed header length in bytes.
pub const RTP_HEADER_LEN: usize = 12;

/// RFC 2326 §10.12 interleaved TCP framing header length (`$` + channel + 2-byte big-endian length).
pub const INTERLEAVED_HEADER_LEN: usize = 4;

/// RFC 3640 `AAC-hbr` header overhead for 1 AU (`AU-headers-length` 2B + 16-bit `AU-header` 2B).
pub const RFC3640_SINGLE_AU_HEADER_LEN: usize = 4;

/// Maximum AAC-LC AU size representable in RFC 3640 `sizelength=13` (8191 bytes).
pub const RFC3640_MAX_AU_LEN: usize = 0x1fff;

/// Convert a microsecond timestamp to an arbitrary RTP clock rate (`clock_rate` Hz).
#[inline]
pub const fn timestamp_us_to_rtp_clock(timestamp_us: u64, clock_rate: u32) -> u32 {
    (((timestamp_us as u128) * (clock_rate as u128)) / 1_000_000) as u32
}

/// Convert a microsecond timestamp (e.g. HDAL `HD_VIDEOENC_BS.timestamp`) to 90 kHz RTP clock.
#[inline]
pub const fn timestamp_us_to_rtp_90khz(timestamp_us: u64) -> u32 {
    (((timestamp_us as u128) * 9) / 100) as u32
}

/// Strip an ISO/IEC 13818-7 / 14496-3 ADTS header (7 bytes without CRC, or 9 bytes with CRC)
/// if present, returning the raw AAC-LC Access Unit payload.
///
/// If `frame` is already a raw AAC-LC access unit (no valid ADTS syncword/length), returns
/// `frame` unchanged.
#[inline]
pub fn strip_adts_header(frame: &[u8]) -> &[u8] {
    if frame.len() < 7 {
        return frame;
    }
    // 12-bit syncword 0xFFF, 2-bit layer must be 0b00
    if frame[0] != 0xff || (frame[1] & 0xf6) != 0xf0 {
        return frame;
    }
    let protection_absent = (frame[1] & 0x01) != 0;
    let hdr_len = if protection_absent { 7 } else { 9 };
    if frame.len() <= hdr_len {
        return frame;
    }
    // 13-bit aac_frame_length across bytes 3..5 (includes ADTS header)
    let adts_len = ((usize::from(frame[3] & 0x03)) << 11)
        | (usize::from(frame[4]) << 3)
        | (usize::from(frame[5]) >> 5);
    if adts_len >= hdr_len && adts_len <= frame.len() {
        &frame[hdr_len..adts_len]
    } else {
        frame
    }
}

/// Stateful per-client video RTP packetizer writing complete TCP-interleaved packets into a
/// caller-owned scratch buffer (zero per-packet heap allocations).
#[derive(Debug, Clone)]
pub struct RtpPacketizer {
    codec: Codec,
    ssrc: u32,
    seq: u16,
    rtp_channel: u8,
    max_rtp_payload: usize,
    payload_type: u8,
    packets_sent: u32,
    octets_sent: u32,
}

impl RtpPacketizer {
    pub fn new(codec: Codec, ssrc: u32, init_seq: u16, rtp_channel: u8, mtu: usize) -> Self {
        let clamped_mtu = mtu.clamp(MIN_MTU, usize::from(u16::MAX));
        Self {
            codec,
            ssrc,
            seq: init_seq,
            rtp_channel,
            max_rtp_payload: clamped_mtu - RTP_HEADER_LEN,
            payload_type: RTP_PAYLOAD_TYPE,
            packets_sent: 0,
            octets_sent: 0,
        }
    }

    #[inline]
    pub const fn seq(&self) -> u16 {
        self.seq
    }

    #[inline]
    pub const fn ssrc(&self) -> u32 {
        self.ssrc
    }

    /// Total RTP packets emitted by this packetizer (RFC 3550 §6.4.1 sender's packet count).
    #[inline]
    pub const fn packets_sent(&self) -> u32 {
        self.packets_sent
    }

    /// Total RTP payload octets emitted (excluding RTP headers; RFC 3550 §6.4.1).
    #[inline]
    pub const fn octets_sent(&self) -> u32 {
        self.octets_sent
    }

    #[inline]
    pub const fn max_interleaved_packet_len(&self) -> usize {
        INTERLEAVED_HEADER_LEN + RTP_HEADER_LEN + self.max_rtp_payload
    }

    /// Packetize one raw NAL unit (start code stripped) into one or more TCP-interleaved
    /// RTP packets, invoking `emit(&packet_bytes)` for each packet.
    ///
    /// `is_last_nal_in_au` sets the RTP marker bit `M = 1` on the very last RTP packet
    /// emitted for this NAL unit (RFC 7798 §4.1 / RFC 6184 §5.1).
    pub fn packetize_nal<E, F>(
        &mut self,
        nal: &[u8],
        rtp_timestamp: u32,
        is_last_nal_in_au: bool,
        scratch: &mut Vec<u8>,
        mut emit: F,
    ) -> Result<usize, E>
    where
        F: FnMut(&[u8]) -> Result<(), E>,
    {
        if nal.is_empty() {
            return Ok(0);
        }

        // Single NAL unit packet (fits within MTU).
        if nal.len() <= self.max_rtp_payload {
            let rtp_len = RTP_HEADER_LEN + nal.len();
            self.write_prefix(scratch, rtp_len, is_last_nal_in_au, rtp_timestamp);
            scratch.extend_from_slice(nal);
            emit(scratch.as_slice())?;
            self.packets_sent = self.packets_sent.wrapping_add(1);
            self.octets_sent = self.octets_sent.wrapping_add(nal.len() as u32);
            return Ok(1);
        }

        match self.codec {
            Codec::H265 => {
                if nal.len() < 2 {
                    return Ok(0);
                }
                let b0 = nal[0];
                let b1 = nal[1];
                let nal_type = (b0 >> 1) & 0x3f;
                // PayloadHdr: copy F (bit 7) and LayerId MSB (bit 0) + b1, set Type = 49 (FU).
                let payload_hdr0 = (b0 & 0x81) | (h265::FU << 1);
                let payload_hdr1 = b1;
                let max_frag = self.max_rtp_payload - 3; // 2B PayloadHdr + 1B FU header
                let body = &nal[2..];
                let total_frags = body.len().div_ceil(max_frag);

                for (idx, chunk) in body.chunks(max_frag).enumerate() {
                    let is_first = idx == 0;
                    let is_last = idx + 1 == total_frags;
                    let fu_hdr = (if is_first { 0x80 } else { 0 })
                        | (if is_last { 0x40 } else { 0 })
                        | nal_type;
                    let payload_len = 3 + chunk.len();
                    let rtp_len = RTP_HEADER_LEN + payload_len;
                    self.write_prefix(
                        scratch,
                        rtp_len,
                        is_last_nal_in_au && is_last,
                        rtp_timestamp,
                    );
                    scratch.push(payload_hdr0);
                    scratch.push(payload_hdr1);
                    scratch.push(fu_hdr);
                    scratch.extend_from_slice(chunk);
                    emit(scratch.as_slice())?;
                    self.packets_sent = self.packets_sent.wrapping_add(1);
                    self.octets_sent = self.octets_sent.wrapping_add(payload_len as u32);
                }
                Ok(total_frags)
            }
            Codec::H264 => {
                let b0 = nal[0];
                let f_nri = b0 & 0xe0;
                let nal_type = b0 & 0x1f;
                let fu_indicator = f_nri | h264::FU_A;
                let max_frag = self.max_rtp_payload - 2; // 1B FU indicator + 1B FU header
                let body = &nal[1..];
                let total_frags = body.len().div_ceil(max_frag);

                for (idx, chunk) in body.chunks(max_frag).enumerate() {
                    let is_first = idx == 0;
                    let is_last = idx + 1 == total_frags;
                    let fu_hdr = (if is_first { 0x80 } else { 0 })
                        | (if is_last { 0x40 } else { 0 })
                        | nal_type;
                    let payload_len = 2 + chunk.len();
                    let rtp_len = RTP_HEADER_LEN + payload_len;
                    self.write_prefix(
                        scratch,
                        rtp_len,
                        is_last_nal_in_au && is_last,
                        rtp_timestamp,
                    );
                    scratch.push(fu_indicator);
                    scratch.push(fu_hdr);
                    scratch.extend_from_slice(chunk);
                    emit(scratch.as_slice())?;
                    self.packets_sent = self.packets_sent.wrapping_add(1);
                    self.octets_sent = self.octets_sent.wrapping_add(payload_len as u32);
                }
                Ok(total_frags)
            }
        }
    }

    #[inline]
    fn write_prefix(
        &mut self,
        buf: &mut Vec<u8>,
        rtp_len: usize,
        marker: bool,
        rtp_timestamp: u32,
    ) {
        write_interleaved_rtp_prefix(
            buf,
            self.rtp_channel,
            self.payload_type,
            &mut self.seq,
            self.ssrc,
            rtp_len,
            marker,
            rtp_timestamp,
        );
    }
}

/// Stateful per-client RFC 3640 `AAC-hbr` RTP packetizer writing complete TCP-interleaved
/// packets into a caller-owned scratch buffer (zero per-packet heap allocations).
#[derive(Debug, Clone)]
pub struct AacRtpPacketizer {
    ssrc: u32,
    seq: u16,
    rtp_channel: u8,
    max_au_payload: usize,
    payload_type: u8,
    packets_sent: u32,
    octets_sent: u32,
}

impl AacRtpPacketizer {
    pub fn new(ssrc: u32, init_seq: u16, rtp_channel: u8, mtu: usize) -> Self {
        let clamped_mtu = mtu.clamp(MIN_MTU, usize::from(u16::MAX));
        let max_rtp_payload = clamped_mtu - RTP_HEADER_LEN;
        let max_au_payload = max_rtp_payload
            .saturating_sub(RFC3640_SINGLE_AU_HEADER_LEN)
            .min(RFC3640_MAX_AU_LEN);
        Self {
            ssrc,
            seq: init_seq,
            rtp_channel,
            max_au_payload,
            payload_type: RTP_AUDIO_PAYLOAD_TYPE,
            packets_sent: 0,
            octets_sent: 0,
        }
    }

    #[inline]
    pub const fn seq(&self) -> u16 {
        self.seq
    }

    #[inline]
    pub const fn ssrc(&self) -> u32 {
        self.ssrc
    }

    /// Total AAC RTP packets emitted by this packetizer (RFC 3550 §6.4.1).
    #[inline]
    pub const fn packets_sent(&self) -> u32 {
        self.packets_sent
    }

    /// Total AAC RTP payload octets emitted (including RFC 3640 AU headers, excluding RTP header).
    #[inline]
    pub const fn octets_sent(&self) -> u32 {
        self.octets_sent
    }

    #[inline]
    pub const fn max_interleaved_packet_len(&self) -> usize {
        INTERLEAVED_HEADER_LEN + RTP_HEADER_LEN + RFC3640_SINGLE_AU_HEADER_LEN + self.max_au_payload
    }

    /// Packetize one AAC-LC access unit (raw or ADTS-wrapped; ADTS is stripped automatically)
    /// into one RFC 3640 `AAC-hbr` TCP-interleaved RTP packet (`M = 1`).
    ///
    /// Returns `Ok(0)` if the stripped AU is empty or exceeds `max_au_payload`.
    pub fn packetize_au<E, F>(
        &mut self,
        aac_frame: &[u8],
        rtp_timestamp: u32,
        scratch: &mut Vec<u8>,
        mut emit: F,
    ) -> Result<usize, E>
    where
        F: FnMut(&[u8]) -> Result<(), E>,
    {
        let raw_au = strip_adts_header(aac_frame);
        if raw_au.is_empty() || raw_au.len() > self.max_au_payload {
            return Ok(0);
        }

        let payload_len = RFC3640_SINGLE_AU_HEADER_LEN + raw_au.len();
        let rtp_len = RTP_HEADER_LEN + payload_len;
        write_interleaved_rtp_prefix(
            scratch,
            self.rtp_channel,
            self.payload_type,
            &mut self.seq,
            self.ssrc,
            rtp_len,
            true, // M=1 for complete AAC access unit
            rtp_timestamp,
        );

        // RFC 3640 §3.2.1: AU-headers-length = 16 bits (0x00, 0x10)
        scratch.push(0x00);
        scratch.push(0x10);
        // RFC 3640 §3.3.6 AAC-hbr: 13-bit AU-size << 3 | 3-bit AU-Index (0)
        let au_hdr: u16 = ((raw_au.len() as u16) << 3) & 0xfff8;
        scratch.extend_from_slice(&au_hdr.to_be_bytes());
        scratch.extend_from_slice(raw_au);

        emit(scratch.as_slice())?;
        self.packets_sent = self.packets_sent.wrapping_add(1);
        self.octets_sent = self.octets_sent.wrapping_add(payload_len as u32);
        Ok(1)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn write_interleaved_rtp_prefix(
    buf: &mut Vec<u8>,
    rtp_channel: u8,
    payload_type: u8,
    seq: &mut u16,
    ssrc: u32,
    rtp_len: usize,
    marker: bool,
    rtp_timestamp: u32,
) {
    buf.clear();
    let len_u16 = u16::try_from(rtp_len).expect("RTP packet length exceeds u16::MAX");
    let len_be = len_u16.to_be_bytes();
    // RFC 2326 §10.12 interleaved header
    buf.push(b'$');
    buf.push(rtp_channel);
    buf.push(len_be[0]);
    buf.push(len_be[1]);

    // RFC 3550 fixed 12-byte RTP header
    let seq_be = seq.to_be_bytes();
    *seq = seq.wrapping_add(1);
    let ts_be = rtp_timestamp.to_be_bytes();
    let ssrc_be = ssrc.to_be_bytes();
    buf.push(0x80); // V=2, P=0, X=0, CC=0
    buf.push((u8::from(marker) << 7) | (payload_type & 0x7f));
    buf.push(seq_be[0]);
    buf.push(seq_be[1]);
    buf.extend_from_slice(&ts_be);
    buf.extend_from_slice(&ssrc_be);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wrap_adts(payload: &[u8], with_crc: bool) -> Vec<u8> {
        let hdr_len = if with_crc { 9 } else { 7 };
        let frame_len = hdr_len + payload.len();
        let mut out = Vec::with_capacity(frame_len);
        // Syncword 0xFFF, ID=0 (MPEG-4), layer=00, protection_absent = !with_crc
        out.push(0xff);
        out.push(if with_crc { 0xf0 } else { 0xf1 });
        // profile=1 (AAC-LC - 1), sampling_freq_idx=8 (16 kHz), private=0, ch_cfg=1
        out.push(0x60);
        out.push(0x40 | (((frame_len >> 11) & 0x03) as u8));
        out.push(((frame_len >> 3) & 0xff) as u8);
        out.push((((frame_len & 0x07) << 5) as u8) | 0x1f);
        out.push(0xfc);
        if with_crc {
            out.push(0x12);
            out.push(0x34);
        }
        out.extend_from_slice(payload);
        out
    }

    #[test]
    fn rtp_90khz_and_16khz_clock_conversion() {
        assert_eq!(timestamp_us_to_rtp_90khz(0), 0);
        assert_eq!(timestamp_us_to_rtp_90khz(1_000_000), 90_000);
        assert_eq!(timestamp_us_to_rtp_90khz(40_000), 3_600); // 25 fps frame delta
        assert_eq!(timestamp_us_to_rtp_90khz(10_000_000_000), 900_000_000);
        assert_eq!(
            timestamp_us_to_rtp_90khz(100_000_000_000),
            9_000_000_000u64 as u32
        );

        // 16 kHz AAC: 1024 samples = 64,000 us -> 1024 RTP ticks
        assert_eq!(timestamp_us_to_rtp_clock(64_000, 16_000), 1_024);
        assert_eq!(timestamp_us_to_rtp_clock(1_000_000, 16_000), 16_000);
    }

    #[test]
    fn strips_adts_7b_and_9b_and_passes_raw_aac_through() {
        let raw = [0x21, 0x10, 0x04, 0x60, 0x8c, 0x1c, 0xde, 0xad];
        assert_eq!(strip_adts_header(&raw), &raw);

        let adts_no_crc = wrap_adts(&raw, false);
        assert_eq!(adts_no_crc.len(), 7 + raw.len());
        assert_eq!(strip_adts_header(&adts_no_crc), &raw);

        let adts_with_crc = wrap_adts(&raw, true);
        assert_eq!(adts_with_crc.len(), 9 + raw.len());
        assert_eq!(strip_adts_header(&adts_with_crc), &raw);

        // Short / non-ADTS buffers pass through untouched
        assert_eq!(strip_adts_header(&[0xff, 0xf1, 0x00]), &[0xff, 0xf1, 0x00]);
    }

    #[test]
    fn rfc3640_aac_hbr_packetizes_raw_and_adts() {
        let mut pkt = AacRtpPacketizer::new(0xdead_beef, 10, 2, DEFAULT_MTU);
        let mut scratch = Vec::with_capacity(pkt.max_interleaved_packet_len());

        let raw_au = vec![0x21, 0x10, 0x04, 0x60, 0x8c, 0x1c, 0xaa, 0xbb, 0xcc, 0xdd];
        let adts = wrap_adts(&raw_au, false);

        let mut packets = Vec::new();
        let n = pkt
            .packetize_au::<(), _>(&adts, 1_024, &mut scratch, |p| {
                packets.push(p.to_vec());
                Ok(())
            })
            .unwrap();
        assert_eq!(n, 1);

        let p = &packets[0];
        assert_eq!(p[0], b'$');
        assert_eq!(p[1], 2); // audio interleaved channel
        let rtp_len = u16::from_be_bytes([p[2], p[3]]) as usize;
        assert_eq!(rtp_len, RTP_HEADER_LEN + 4 + raw_au.len());
        assert_eq!(p[4], 0x80);
        assert_eq!(p[5], 0x80 | RTP_AUDIO_PAYLOAD_TYPE); // M=1, PT=97
        assert_eq!(u16::from_be_bytes([p[6], p[7]]), 10);
        assert_eq!(u32::from_be_bytes([p[8], p[9], p[10], p[11]]), 1_024);
        assert_eq!(
            u32::from_be_bytes([p[12], p[13], p[14], p[15]]),
            0xdead_beef
        );
        // RFC 3640 AU-headers-length = 16 bits
        assert_eq!(&p[16..18], &[0x00, 0x10]);
        // 16-bit AU-header = (len << 3) & 0xfff8
        let expected_au_hdr = ((raw_au.len() as u16) << 3) & 0xfff8;
        assert_eq!(u16::from_be_bytes([p[18], p[19]]), expected_au_hdr);
        assert_eq!(&p[20..], raw_au.as_slice());
    }

    #[test]
    fn hevc_single_nal_and_fu_fragmentation_reassembly() {
        let mut pkt = RtpPacketizer::new(Codec::H265, 0x1122_3344, 100, 0, 120);
        let mut scratch = Vec::with_capacity(pkt.max_interleaved_packet_len());

        let vps = [0x40, 0x01, 0xaa, 0xbb, 0xcc];
        let mut single_packets = Vec::new();
        let n = pkt
            .packetize_nal::<(), _>(&vps, 90_000, false, &mut scratch, |p| {
                single_packets.push(p.to_vec());
                Ok(())
            })
            .unwrap();
        assert_eq!(n, 1);
        assert_eq!(single_packets[0][0], b'$');
        assert_eq!(single_packets[0][1], 0);
        let rtp_len = u16::from_be_bytes([single_packets[0][2], single_packets[0][3]]) as usize;
        assert_eq!(rtp_len, RTP_HEADER_LEN + vps.len());
        assert_eq!(single_packets[0][5] & 0x80, 0);
        assert_eq!(&single_packets[0][16..], &vps);

        let mut orig_idr = vec![0x26u8, 0x01];
        orig_idr.extend((0..398).map(|i| (i & 0xff) as u8));

        let mut frags = Vec::new();
        let n_frags = pkt
            .packetize_nal::<(), _>(&orig_idr, 90_000, true, &mut scratch, |p| {
                frags.push(p.to_vec());
                Ok(())
            })
            .unwrap();
        assert!(n_frags >= 4);

        let mut reassembled = Vec::new();
        for (i, p) in frags.iter().enumerate() {
            assert_eq!(p[0], b'$');
            assert_eq!(p[1], 0);
            let declared = u16::from_be_bytes([p[2], p[3]]) as usize;
            assert_eq!(declared + 4, p.len());
            assert!(declared <= 120);

            let marker = (p[5] & 0x80) != 0;
            assert_eq!(marker, i + 1 == frags.len());

            let rtp_payload = &p[16..];
            let p_hdr0 = rtp_payload[0];
            let p_hdr1 = rtp_payload[1];
            let fu_hdr = rtp_payload[2];
            assert_eq!((p_hdr0 >> 1) & 0x3f, h265::FU);
            assert_eq!(fu_hdr & 0x3f, h265::IDR_W_RADL);
            let s_bit = (fu_hdr & 0x80) != 0;
            let e_bit = (fu_hdr & 0x40) != 0;
            assert_eq!(s_bit, i == 0);
            assert_eq!(e_bit, i + 1 == frags.len());

            if s_bit {
                let orig_b0 = (p_hdr0 & 0x81) | ((fu_hdr & 0x3f) << 1);
                reassembled.push(orig_b0);
                reassembled.push(p_hdr1);
            }
            reassembled.extend_from_slice(&rtp_payload[3..]);
        }
        assert_eq!(reassembled, orig_idr);
    }

    #[test]
    fn h264_single_nal_and_fua_fragmentation_reassembly() {
        let mut pkt = RtpPacketizer::new(Codec::H264, 0x5566_7788, 500, 2, 100);
        let mut scratch = Vec::with_capacity(pkt.max_interleaved_packet_len());

        let sps = [0x67, 0x4d, 0x00, 0x1f];
        let mut out = Vec::new();
        let n = pkt
            .packetize_nal::<(), _>(&sps, 3_600, false, &mut scratch, |p| {
                out.push(p.to_vec());
                Ok(())
            })
            .unwrap();
        assert_eq!(n, 1);
        assert_eq!(out[0][1], 2);
        assert_eq!(out[0][5] & 0x80, 0);
        assert_eq!(&out[0][16..], &sps);

        let mut orig_idr = vec![0x65u8];
        orig_idr.extend((0..299).map(|i| ((i * 7) & 0xff) as u8));

        let mut frags = Vec::new();
        let n_frags = pkt
            .packetize_nal::<(), _>(&orig_idr, 3_600, true, &mut scratch, |p| {
                frags.push(p.to_vec());
                Ok(())
            })
            .unwrap();
        assert!(n_frags >= 4);

        let mut reassembled = Vec::new();
        for (i, p) in frags.iter().enumerate() {
            let declared = u16::from_be_bytes([p[2], p[3]]) as usize;
            assert_eq!(declared + 4, p.len());
            assert!(declared <= 100);

            let marker = (p[5] & 0x80) != 0;
            assert_eq!(marker, i + 1 == frags.len());

            let rtp_payload = &p[16..];
            let fu_ind = rtp_payload[0];
            let fu_hdr = rtp_payload[1];
            assert_eq!(fu_ind & 0x1f, h264::FU_A);
            assert_eq!(fu_ind & 0xe0, 0x60);
            assert_eq!(fu_hdr & 0x1f, h264::IDR);
            let s_bit = (fu_hdr & 0x80) != 0;
            let e_bit = (fu_hdr & 0x40) != 0;
            assert_eq!(s_bit, i == 0);
            assert_eq!(e_bit, i + 1 == frags.len());

            if s_bit {
                reassembled.push((fu_ind & 0xe0) | (fu_hdr & 0x1f));
            }
            reassembled.extend_from_slice(&rtp_payload[2..]);
        }
        assert_eq!(reassembled, orig_idr);
    }
}
