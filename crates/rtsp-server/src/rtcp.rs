//! RFC 3550 RTCP Sender Report (SR + SDES CNAME compound packet) encoding with
//! RFC 2326 §10.12 TCP interleaved framing (`$ + ch + u16_be len`).
//!
//! Zero heap allocations on the hot path: every compound RTCP packet is encoded
//! into a fixed 52-byte stack buffer (`4 B $ hdr + 28 B SR + 20 B SDES`).

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::rtp::INTERLEAVED_HEADER_LEN;

/// RFC 3550 RTCP protocol version (`V = 2`).
pub const RTCP_VERSION: u8 = 2;

/// RFC 3550 §6.4.1 Sender Report packet type (`PT = 200`).
pub const RTCP_PT_SR: u8 = 200;

/// RFC 3550 §6.5 Source Description packet type (`PT = 202`).
pub const RTCP_PT_SDES: u8 = 202;

/// RFC 3550 §6.5.1 CNAME SDES item type.
pub const RTCP_SDES_CNAME: u8 = 1;

/// RFC 3550 §6.5 END-of-items SDES terminator.
pub const RTCP_SDES_END: u8 = 0;

/// Canonical CNAME embedded in compound RTCP SDES packets (8 bytes).
pub const RTCP_CNAME: &[u8] = b"argus-rl";

/// Fixed RFC 3550 §6.4.1 SR packet size with `RC = 0` (7 × 32-bit words = 28 B).
pub const RTCP_SR_BYTES: usize = 28;

/// Fixed RFC 3550 §6.5 SDES packet size for `SC = 1` + 8-byte CNAME + END + 1B pad (20 B).
pub const RTCP_SDES_BYTES: usize = 20;

/// Total compound RTCP payload size (`28 B SR + 20 B SDES = 48 B`).
pub const RTCP_COMPOUND_SR_BYTES: usize = RTCP_SR_BYTES + RTCP_SDES_BYTES;

/// Complete TCP-interleaved compound RTCP SR frame length (`4 B $ hdr + 48 B RTCP = 52 B`).
pub const INTERLEAVED_RTCP_SR_LEN: usize = INTERLEAVED_HEADER_LEN + RTCP_COMPOUND_SR_BYTES;

/// Seconds between NTP epoch (`1900-01-01 00:00:00 UTC`) and Unix epoch (`1970-01-01 00:00:00 UTC`).
pub const NTP_UNIX_EPOCH_OFFSET_SECS: u64 = 2_208_988_800;

/// Default interval between periodic RTCP Sender Reports per track (~5 s per RFC 3550 §6.2).
pub const DEFAULT_RTCP_SR_INTERVAL: Duration = Duration::from_secs(5);

/// 64-bit NTP fixed-point timestamp (RFC 3550 §4 / RFC 5905).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NtpTimestamp {
    /// Whole seconds since `1900-01-01 00:00:00 UTC` (modulo `2^32`).
    pub seconds: u32,
    /// Fractional second in units of `2^-32` s.
    pub fraction: u32,
}

impl NtpTimestamp {
    /// Convert a `SystemTime` to an RFC 3550 64-bit NTP timestamp.
    #[inline]
    pub fn from_system_time(time: SystemTime) -> Self {
        let dur = time.duration_since(UNIX_EPOCH).unwrap_or(Duration::ZERO);
        Self::from_unix_duration(dur)
    }

    /// Convert a duration since `UNIX_EPOCH` (`1970-01-01 00:00:00 UTC`) to NTP format.
    #[inline]
    pub const fn from_unix_duration(dur: Duration) -> Self {
        let secs = dur.as_secs().wrapping_add(NTP_UNIX_EPOCH_OFFSET_SECS) as u32;
        let frac = (((dur.subsec_nanos() as u128) << 32) / 1_000_000_000) as u32;
        Self {
            seconds: secs,
            fraction: frac,
        }
    }

    /// Convert microseconds since the NTP epoch (`1900-01-01 00:00:00 UTC`) to NTP format.
    #[inline]
    pub const fn from_ntp_micros(ntp_us: u128) -> Self {
        let secs = (ntp_us / 1_000_000) as u32;
        let rem_us = ntp_us % 1_000_000;
        let frac = ((rem_us << 32) / 1_000_000) as u32;
        Self {
            seconds: secs,
            fraction: frac,
        }
    }
}

/// Session-wide NTP wall-clock anchor shared by video (`trackID=0`) and audio (`trackID=1`).
///
/// Capturing the wall clock once at the first media frame and advancing strictly by the
/// shared microsecond media clock guarantees:
/// 1. Exact microsecond A/V NTP correspondence between 90 kHz video and 16 kHz audio SRs.
/// 2. Zero OS thread-scheduling jitter between RTP timestamps and NTP timestamps.
/// 3. Smooth monotonic RTCP timelines even if SNTP steps `CLOCK_REALTIME` mid-session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NtpClockAnchor {
    anchor_ntp_us: i128,
    anchor_media_us: u64,
}

impl NtpClockAnchor {
    /// Anchor the current wall clock (`SystemTime::now()`) to `anchor_media_us`.
    #[inline]
    pub fn now(anchor_media_us: u64) -> Self {
        let dur = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or(Duration::ZERO);
        Self::from_unix_duration(dur, anchor_media_us)
    }

    /// Construct a deterministic anchor from an explicit Unix duration (for unit tests).
    #[inline]
    pub const fn from_unix_duration(unix_dur: Duration, anchor_media_us: u64) -> Self {
        let anchor_ntp_us = ((unix_dur.as_secs() as i128) + (NTP_UNIX_EPOCH_OFFSET_SECS as i128))
            * 1_000_000
            + (unix_dur.subsec_micros() as i128);
        Self {
            anchor_ntp_us,
            anchor_media_us,
        }
    }

    /// Map a media timestamp (microseconds on the shared pipeline clock) to its exact
    /// correlated NTP timestamp.
    #[inline]
    pub const fn ntp_for_media_us(self, media_ts_us: u64) -> NtpTimestamp {
        let delta_us = (media_ts_us as i128) - (self.anchor_media_us as i128);
        let ntp_us = self.anchor_ntp_us + delta_us;
        let clamped = if ntp_us < 0 { 0 } else { ntp_us as u128 };
        NtpTimestamp::from_ntp_micros(clamped)
    }
}

/// Encode a complete RFC 2326 §10.12 TCP-interleaved compound RFC 3550 RTCP Sender Report
/// (`28 B SR` + `20 B SDES CNAME="argus-rl"`, total `52 B`) into a stack array with zero
/// heap allocations.
#[inline]
pub fn encode_interleaved_sr(
    rtcp_channel: u8,
    ssrc: u32,
    ntp: NtpTimestamp,
    rtp_timestamp: u32,
    packet_count: u32,
    octet_count: u32,
) -> [u8; INTERLEAVED_RTCP_SR_LEN] {
    let mut buf = [0u8; INTERLEAVED_RTCP_SR_LEN];

    // RFC 2326 §10.12 interleaved header ($ + channel + u16_be length = 48)
    let rtcp_len_be = (RTCP_COMPOUND_SR_BYTES as u16).to_be_bytes();
    buf[0] = b'$';
    buf[1] = rtcp_channel;
    buf[2] = rtcp_len_be[0];
    buf[3] = rtcp_len_be[1];

    // --- RTCP Sender Report (RFC 3550 §6.4.1, 28 bytes, offset 4..32) ---
    buf[4] = RTCP_VERSION << 6; // V=2, P=0, RC=0 (0x80)
    buf[5] = RTCP_PT_SR; // PT=200 (0xc8)
    buf[6] = 0x00;
    buf[7] = ((RTCP_SR_BYTES / 4) - 1) as u8; // length = 6 words
    buf[8..12].copy_from_slice(&ssrc.to_be_bytes());
    buf[12..16].copy_from_slice(&ntp.seconds.to_be_bytes());
    buf[16..20].copy_from_slice(&ntp.fraction.to_be_bytes());
    buf[20..24].copy_from_slice(&rtp_timestamp.to_be_bytes());
    buf[24..28].copy_from_slice(&packet_count.to_be_bytes());
    buf[28..32].copy_from_slice(&octet_count.to_be_bytes());

    // --- RTCP SDES CNAME (RFC 3550 §6.5, 20 bytes, offset 32..52) ---
    buf[32] = (RTCP_VERSION << 6) | 1; // V=2, P=0, SC=1 (0x81)
    buf[33] = RTCP_PT_SDES; // PT=202 (0xca)
    buf[34] = 0x00;
    buf[35] = ((RTCP_SDES_BYTES / 4) - 1) as u8; // length = 4 words
    buf[36..40].copy_from_slice(&ssrc.to_be_bytes());
    buf[40] = RTCP_SDES_CNAME; // item type = 1 (CNAME)
    buf[41] = RTCP_CNAME.len() as u8; // length = 8
    buf[42..50].copy_from_slice(RTCP_CNAME);
    buf[50] = RTCP_SDES_END; // END terminator
    buf[51] = 0x00; // 32-bit boundary pad

    buf
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ntp_timestamp_converts_unix_epoch_and_fractional_seconds() {
        let epoch = NtpTimestamp::from_unix_duration(Duration::ZERO);
        assert_eq!(epoch.seconds, NTP_UNIX_EPOCH_OFFSET_SECS as u32);
        assert_eq!(epoch.fraction, 0);

        // 0.5 s == 0x8000_0000 in 32-bit NTP binary fraction
        let half = NtpTimestamp::from_unix_duration(Duration::new(1_700_000_000, 500_000_000));
        assert_eq!(
            half.seconds,
            (1_700_000_000u64 + NTP_UNIX_EPOCH_OFFSET_SECS) as u32
        );
        assert_eq!(half.fraction, 0x8000_0000);

        // 0.25 s == 0x4000_0000
        let quarter = NtpTimestamp::from_unix_duration(Duration::new(10, 250_000_000));
        assert_eq!(quarter.fraction, 0x4000_0000);
    }

    #[test]
    fn ntp_clock_anchor_preserves_exact_av_delta() {
        let anchor = NtpClockAnchor::from_unix_duration(Duration::new(1_750_000_000, 0), 100_000);

        let ntp_v = anchor.ntp_for_media_us(100_000);
        let ntp_a = anchor.ntp_for_media_us(350_000); // +250 ms
        let ntp_earlier = anchor.ntp_for_media_us(0); // -100 ms

        assert_eq!(
            ntp_v.seconds,
            (1_750_000_000u64 + NTP_UNIX_EPOCH_OFFSET_SECS) as u32
        );
        assert_eq!(ntp_v.fraction, 0);

        assert_eq!(ntp_a.seconds, ntp_v.seconds);
        assert_eq!(ntp_a.fraction, 0x4000_0000); // exact +0.25 s

        assert_eq!(ntp_earlier.seconds, ntp_v.seconds - 1);
        // 0.9 s in 2^-32 units = floor(900_000 * 2^32 / 1_000_000)
        assert_eq!(
            ntp_earlier.fraction,
            (((900_000u128) << 32) / 1_000_000) as u32
        );
    }

    #[test]
    fn encodes_rfc3550_compound_sr_and_sdes_wire_layout() {
        let ntp = NtpTimestamp {
            seconds: 0xec01_0203,
            fraction: 0x8000_0000,
        };
        let pkt = encode_interleaved_sr(1, 0x4152_4701, ntp, 90_000, 42, 12_345);
        assert_eq!(pkt.len(), INTERLEAVED_RTCP_SR_LEN);

        // Interleaved TCP framing
        assert_eq!(pkt[0], b'$');
        assert_eq!(pkt[1], 1);
        assert_eq!(
            u16::from_be_bytes([pkt[2], pkt[3]]) as usize,
            RTCP_COMPOUND_SR_BYTES
        );

        // SR header + body
        let sr = &pkt[4..32];
        assert_eq!(sr[0], 0x80); // V=2, P=0, RC=0
        assert_eq!(sr[1], 200); // PT=SR
        assert_eq!(u16::from_be_bytes([sr[2], sr[3]]), 6); // (6+1)*4 = 28 B
        assert_eq!(
            u32::from_be_bytes([sr[4], sr[5], sr[6], sr[7]]),
            0x4152_4701
        );
        assert_eq!(
            u32::from_be_bytes([sr[8], sr[9], sr[10], sr[11]]),
            0xec01_0203
        );
        assert_eq!(
            u32::from_be_bytes([sr[12], sr[13], sr[14], sr[15]]),
            0x8000_0000
        );
        assert_eq!(u32::from_be_bytes([sr[16], sr[17], sr[18], sr[19]]), 90_000);
        assert_eq!(u32::from_be_bytes([sr[20], sr[21], sr[22], sr[23]]), 42);
        assert_eq!(u32::from_be_bytes([sr[24], sr[25], sr[26], sr[27]]), 12_345);

        // SDES header + CNAME chunk
        let sdes = &pkt[32..52];
        assert_eq!(sdes[0], 0x81); // V=2, P=0, SC=1
        assert_eq!(sdes[1], 202); // PT=SDES
        assert_eq!(u16::from_be_bytes([sdes[2], sdes[3]]), 4); // (4+1)*4 = 20 B
        assert_eq!(
            u32::from_be_bytes([sdes[4], sdes[5], sdes[6], sdes[7]]),
            0x4152_4701
        );
        assert_eq!(sdes[8], 1); // CNAME
        assert_eq!(sdes[9], 8);
        assert_eq!(&sdes[10..18], b"argus-rl");
        assert_eq!(sdes[18], 0); // END
        assert_eq!(sdes[19], 0); // pad
    }
}
