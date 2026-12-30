//! Per-stream pull statistics (zero heap allocation on hot path).

use std::fmt;
use std::time::Duration;

use crate::annexb::{Codec, StreamValidator};

/// Summary metrics for one encoder stream pull run.
#[derive(Debug, Clone)]
pub struct StreamStats {
    pub name: &'static str,
    pub codec: Codec,
    pub frames: u64,
    pub bytes: u64,
    pub timeouts: u64,
    pub max_pull_latency_us: u64,
    pub elapsed: Duration,
    pub validator: StreamValidator,
}

impl StreamStats {
    pub const fn new(name: &'static str, codec: Codec) -> Self {
        Self {
            name,
            codec,
            frames: 0,
            bytes: 0,
            timeouts: 0,
            max_pull_latency_us: 0,
            elapsed: Duration::ZERO,
            validator: StreamValidator::new(codec),
        }
    }

    #[inline]
    pub fn record_pull_latency(&mut self, dur: Duration) {
        let us = dur.as_micros().min(u64::MAX as u128) as u64;
        if us > self.max_pull_latency_us {
            self.max_pull_latency_us = us;
        }
    }

    /// Average bitrate in kbit/s (`bytes * 8 / elapsed_s / 1000`).
    pub fn bitrate_kbps(&self) -> f64 {
        let secs = self.elapsed.as_secs_f64();
        if secs <= 0.0 {
            return 0.0;
        }
        (self.bytes as f64 * 8.0) / secs / 1000.0
    }
}

impl fmt::Display for StreamStats {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let v = &self.validator;
        let hdr_status = if v.headers_verified() {
            "OK"
        } else {
            "MISSING"
        };
        let max_pull_ms = self.max_pull_latency_us as f64 / 1000.0;
        let elapsed_ms = self.elapsed.as_millis();
        match self.codec {
            Codec::H265 => write!(
                f,
                "[{} {}] frames={} idr={} vps/sps/pps={} ({}/{}/{}) bytes={} bitrate={:.1} kbit/s elapsed={} ms max_pull={:.2} ms timeouts={} malformed={}",
                self.name,
                self.codec,
                self.frames,
                v.idr_count,
                hdr_status,
                v.vps_count,
                v.sps_count,
                v.pps_count,
                self.bytes,
                self.bitrate_kbps(),
                elapsed_ms,
                max_pull_ms,
                self.timeouts,
                v.malformed_packs,
            ),
            Codec::H264 => write!(
                f,
                "[{} {}] frames={} idr={} sps/pps={} ({}/{}) bytes={} bitrate={:.1} kbit/s elapsed={} ms max_pull={:.2} ms timeouts={} malformed={}",
                self.name,
                self.codec,
                self.frames,
                v.idr_count,
                hdr_status,
                v.sps_count,
                v.pps_count,
                self.bytes,
                self.bitrate_kbps(),
                elapsed_ms,
                max_pull_ms,
                self.timeouts,
                v.malformed_packs,
            ),
        }
    }
}
