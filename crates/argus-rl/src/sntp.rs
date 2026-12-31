//! Minimal pure-Rust RFC 4330 SNTPv4 client (`UDP :123`, zero external dependencies).
//!
//! Disabled by default unless `--ntp-server` / `CAM_NTP_SERVER` is configured.
//! On real hardware (`!dry_run_mock`), applies the computed clock offset via
//! `libc::clock_settime(CLOCK_REALTIME, ...)`. Updates additive Prometheus metrics
//! (`argus_rl_ntp_synced`, `argus_rl_ntp_offset_seconds`).

use std::io;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::metrics::DaemonMetrics;

/// Seconds between NTP epoch (1900-01-01) and Unix epoch (1970-01-01).
const NTP_UNIX_EPOCH_DELTA: i64 = 2_208_988_800;

/// Standard RFC 4330 SNTP packet length in bytes.
const SNTP_PACKET_LEN: usize = 48;

/// Default SNTP UDP port.
const DEFAULT_NTP_PORT: u16 = 123;

/// Socket read/write timeout per SNTP exchange.
const SNTP_IO_TIMEOUT: Duration = Duration::from_secs(3);

/// Normal periodic resync interval (1 hour).
pub const DEFAULT_NTP_SYNC_INTERVAL: Duration = Duration::from_secs(3600);

/// Backoff schedule on SNTP failure before retrying (capped at 1 hour).
const BACKOFF_SECS: &[u64] = &[30, 60, 120, 300, 600, 3600];

/// Result of a single verified RFC 4330 SNTP exchange.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SntpSample {
    /// Clock offset `((T2 - T1) + (T3 - T4)) / 2` in microseconds.
    pub offset_us: i64,
    /// Target Unix wall-clock time `T4 + offset` in nanoseconds.
    pub target_unix_ns: i128,
    /// Server stratum (`1..=15`).
    pub stratum: u8,
}

/// Normalize a host or `host:port` string into a socket address target (defaulting to port `123`).
pub fn normalize_ntp_target(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err("NTP server must not be empty".to_owned());
    }
    if trimmed.parse::<SocketAddr>().is_ok() {
        return Ok(trimmed.to_owned());
    }
    if trimmed.starts_with('[') {
        if trimmed.ends_with(']') {
            return Ok(format!("{trimmed}:{DEFAULT_NTP_PORT}"));
        }
        return Ok(trimmed.to_owned());
    }
    // Bare IPv6 address (contains multiple colons without brackets).
    if trimmed.matches(':').count() > 1 {
        return Ok(format!("[{trimmed}]:{DEFAULT_NTP_PORT}"));
    }
    if trimmed.contains(':') {
        return Ok(trimmed.to_owned());
    }
    Ok(format!("{trimmed}:{DEFAULT_NTP_PORT}"))
}

/// Convert Unix nanoseconds (`>= 0`) into an NTP `(seconds, fraction)` 64-bit timestamp.
pub fn unix_ns_to_ntp(unix_ns: i128) -> (u32, u32) {
    let clamped = unix_ns.max(0);
    let unix_sec = clamped / 1_000_000_000;
    let rem_ns = clamped % 1_000_000_000;
    let ntp_sec = (unix_sec + i128::from(NTP_UNIX_EPOCH_DELTA)) as u32;
    let ntp_frac = ((rem_ns << 32) / 1_000_000_000) as u32;
    (ntp_sec, ntp_frac)
}

/// Convert an NTP `(seconds, fraction)` 64-bit timestamp into signed Unix nanoseconds.
pub fn ntp_to_unix_ns(ntp_sec: u32, ntp_frac: u32) -> i128 {
    let unix_sec = i128::from(ntp_sec) - i128::from(NTP_UNIX_EPOCH_DELTA);
    let sub_ns = (i128::from(ntp_frac) * 1_000_000_000) >> 32;
    unix_sec * 1_000_000_000 + sub_ns
}

/// Build a 48-byte RFC 4330 SNTPv4 client request carrying transmit timestamp `t1_unix_ns`.
pub fn build_request_packet(t1_unix_ns: i128) -> [u8; SNTP_PACKET_LEN] {
    let mut pkt = [0u8; SNTP_PACKET_LEN];
    // LI = 0 (no warning), VN = 4, Mode = 3 (client) -> 0x23
    pkt[0] = (4 << 3) | 3;
    let (sec, frac) = unix_ns_to_ntp(t1_unix_ns);
    pkt[40..44].copy_from_slice(&sec.to_be_bytes());
    pkt[44..48].copy_from_slice(&frac.to_be_bytes());
    pkt
}

/// Validate an RFC 4330 server response and compute the clock offset and target Unix time.
pub fn parse_response_packet(
    resp: &[u8],
    expected_originate: &[u8; 8],
    t1_unix_ns: i128,
    t4_unix_ns: i128,
) -> Result<SntpSample, String> {
    if resp.len() < SNTP_PACKET_LEN {
        return Err(format!(
            "SNTP response too short: {} bytes (expected >= {SNTP_PACKET_LEN})",
            resp.len()
        ));
    }
    let li = (resp[0] >> 6) & 0x03;
    let vn = (resp[0] >> 3) & 0x07;
    let mode = resp[0] & 0x07;
    let stratum = resp[1];

    if li == 3 {
        return Err("SNTP server clock unsynchronized (LI=3)".to_owned());
    }
    if vn != 3 && vn != 4 {
        return Err(format!("unsupported SNTP version: {vn}"));
    }
    if mode != 4 {
        return Err(format!("unexpected SNTP mode: {mode} (expected 4=server)"));
    }
    if !(1..=15).contains(&stratum) {
        return Err(format!("invalid SNTP stratum: {stratum} (expected 1..=15)"));
    }
    if &resp[24..32] != expected_originate {
        return Err("SNTP originate timestamp mismatch".to_owned());
    }

    let t2_sec = u32::from_be_bytes([resp[32], resp[33], resp[34], resp[35]]);
    let t2_frac = u32::from_be_bytes([resp[36], resp[37], resp[38], resp[39]]);
    let t3_sec = u32::from_be_bytes([resp[40], resp[41], resp[42], resp[43]]);
    let t3_frac = u32::from_be_bytes([resp[44], resp[45], resp[46], resp[47]]);
    if t2_sec == 0 || t3_sec == 0 {
        return Err("SNTP server returned zero receive/transmit timestamp".to_owned());
    }

    let t2_ns = ntp_to_unix_ns(t2_sec, t2_frac);
    let t3_ns = ntp_to_unix_ns(t3_sec, t3_frac);
    let offset_ns = ((t2_ns - t1_unix_ns) + (t3_ns - t4_unix_ns)) / 2;
    let target_unix_ns = t4_unix_ns + offset_ns;
    if target_unix_ns < 0 {
        return Err("computed SNTP target time precedes Unix epoch".to_owned());
    }

    let offset_us = (offset_ns / 1_000).clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64;
    Ok(SntpSample {
        offset_us,
        target_unix_ns,
        stratum,
    })
}

fn current_unix_ns() -> i128 {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(dur) => i128::from(dur.as_secs()) * 1_000_000_000 + i128::from(dur.subsec_nanos()),
        Err(_) => 0,
    }
}

/// Query one SNTP server over UDP and return the verified offset sample.
pub fn query_sntp_once(server: &str, timeout: Duration) -> Result<SntpSample, String> {
    let target = normalize_ntp_target(server)?;
    let addrs: Vec<SocketAddr> = target
        .to_socket_addrs()
        .map_err(|e| format!("resolve NTP server {target}: {e}"))?
        .collect();
    if addrs.is_empty() {
        return Err(format!("NTP server {target} resolved to no addresses"));
    }

    let mut last_err = String::new();
    for addr in addrs {
        let bind_addr = if addr.is_ipv6() {
            "[::]:0"
        } else {
            "0.0.0.0:0"
        };
        let sock = match UdpSocket::bind(bind_addr) {
            Ok(s) => s,
            Err(e) => {
                last_err = format!("bind {bind_addr}: {e}");
                continue;
            }
        };
        if let Err(e) = sock.set_read_timeout(Some(timeout)) {
            last_err = format!("set_read_timeout: {e}");
            continue;
        }
        if let Err(e) = sock.set_write_timeout(Some(timeout)) {
            last_err = format!("set_write_timeout: {e}");
            continue;
        }

        let t1_ns = current_unix_ns();
        let req = build_request_packet(t1_ns);
        let expected_originate: [u8; 8] = req[40..48].try_into().expect("8-byte slice");
        if let Err(e) = sock.send_to(&req, addr) {
            last_err = format!("send_to {addr}: {e}");
            continue;
        }

        let mut resp = [0u8; 64];
        match sock.recv_from(&mut resp) {
            Ok((n, src)) if src.ip() == addr.ip() => {
                let t4_ns = current_unix_ns();
                return parse_response_packet(&resp[..n], &expected_originate, t1_ns, t4_ns);
            }
            Ok((_, src)) => {
                last_err = format!("unexpected SNTP reply from {src} (expected {addr})");
            }
            Err(e) => {
                last_err = format!("recv_from {addr}: {e}");
            }
        }
    }

    Err(format!("SNTP sync failed for {target}: {last_err}"))
}

/// Set the Linux `CLOCK_REALTIME` system clock from Unix nanoseconds.
///
/// Only called on live hardware (`!dry_run_mock`).
pub fn apply_realtime_clock(target_unix_ns: i128) -> io::Result<()> {
    if target_unix_ns < 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "negative Unix timestamp",
        ));
    }
    let sec = (target_unix_ns / 1_000_000_000) as libc::time_t;
    let nsec = (target_unix_ns % 1_000_000_000) as libc::c_long;
    let ts = libc::timespec {
        tv_sec: sec,
        tv_nsec: nsec,
    };
    // SAFETY: `ts` is a valid initialized `libc::timespec` passed to `clock_settime`.
    let rc = unsafe { libc::clock_settime(libc::CLOCK_REALTIME, &ts) };
    if rc != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Perform one SNTP sync, invoke `set_clock` on success, and update `metrics`.
pub fn sync_once_with_clock<F>(
    server: &str,
    metrics: &DaemonMetrics,
    mut set_clock: F,
) -> Result<SntpSample, String>
where
    F: FnMut(i128) -> io::Result<()>,
{
    let sample = query_sntp_once(server, SNTP_IO_TIMEOUT)?;
    set_clock(sample.target_unix_ns).map_err(|e| format!("clock_settime failed: {e}"))?;
    metrics.set_ntp_sync(sample.offset_us);
    Ok(sample)
}

/// Interruptible wakeup handle for the background SNTP loop.
pub struct SntpWake {
    lock: Mutex<()>,
    cvar: Condvar,
}

impl SntpWake {
    pub fn new() -> Self {
        Self {
            lock: Mutex::new(()),
            cvar: Condvar::new(),
        }
    }

    pub fn notify(&self) {
        let _g = self.lock.lock().unwrap_or_else(|e| e.into_inner());
        self.cvar.notify_all();
    }

    fn wait_timeout(&self, dur: Duration, stop: &AtomicBool) {
        let guard = self.lock.lock().unwrap_or_else(|e| e.into_inner());
        if stop.load(Ordering::Acquire) {
            return;
        }
        let _ = self.cvar.wait_timeout(guard, dur);
    }
}

/// Periodic SNTP sync loop (1 h cadence on success, exponential backoff on failure).
///
/// Only touches `CLOCK_REALTIME` when `apply_system_clock == true` (`!dry_run_mock`).
pub fn run_sntp_loop(
    server: &str,
    apply_system_clock: bool,
    metrics: &DaemonMetrics,
    wake: &Arc<SntpWake>,
    stop: &AtomicBool,
) {
    let mut consecutive_failures = 0usize;
    while !stop.load(Ordering::Acquire) {
        let res = sync_once_with_clock(server, metrics, |target_ns| {
            if apply_system_clock {
                apply_realtime_clock(target_ns)
            } else {
                Ok(())
            }
        });
        let wait = match res {
            Ok(sample) => {
                consecutive_failures = 0;
                eprintln!(
                    "argus-rl: SNTP synced to {server} (stratum={}, offset={:.3} ms)",
                    sample.stratum,
                    sample.offset_us as f64 / 1_000.0
                );
                DEFAULT_NTP_SYNC_INTERVAL
            }
            Err(err) => {
                let idx = consecutive_failures.min(BACKOFF_SECS.len() - 1);
                let delay = Duration::from_secs(BACKOFF_SECS[idx]);
                consecutive_failures = consecutive_failures.saturating_add(1);
                eprintln!(
                    "argus-rl: SNTP sync warning: {err} (retry in {}s)",
                    delay.as_secs()
                );
                delay
            }
        };
        wake.wait_timeout(wait, stop);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    use crate::cli::IrModeArg;

    #[test]
    fn normalizes_ntp_server_targets() {
        assert_eq!(
            normalize_ntp_target("pool.ntp.org").unwrap(),
            "pool.ntp.org:123"
        );
        assert_eq!(
            normalize_ntp_target("192.0.2.1:1230").unwrap(),
            "192.0.2.1:1230"
        );
        assert_eq!(
            normalize_ntp_target("2001:db8::1").unwrap(),
            "[2001:db8::1]:123"
        );
        assert_eq!(
            normalize_ntp_target("[2001:db8::1]:1234").unwrap(),
            "[2001:db8::1]:1234"
        );
        assert!(normalize_ntp_target("   ").is_err());
    }

    #[test]
    fn ntp_unix_timestamp_round_trips_accurately() {
        // 2026-12-31T08:00:00.500000000Z
        let unix_ns: i128 = 1_798_704_000_i128 * 1_000_000_000 + 500_000_000;
        let (sec, frac) = unix_ns_to_ntp(unix_ns);
        let back = ntp_to_unix_ns(sec, frac);
        assert!((back - unix_ns).abs() < 10, "diff={} ns", back - unix_ns);
    }

    #[test]
    fn validates_sntp_response_and_rejects_bad_packets() {
        let t1 = 1_798_704_000_i128 * 1_000_000_000;
        let req = build_request_packet(t1);
        let orig: [u8; 8] = req[40..48].try_into().unwrap();

        // Simulate server 250 ms ahead of client, 10 ms round-trip.
        let t2 = t1 + 255_000_000;
        let t3 = t1 + 255_000_000;
        let t4 = t1 + 10_000_000;

        let mut resp = [0u8; SNTP_PACKET_LEN];
        resp[0] = (4 << 3) | 4; // LI=0, VN=4, Mode=4
        resp[1] = 2; // Stratum 2
        resp[24..32].copy_from_slice(&orig);
        let (s2, f2) = unix_ns_to_ntp(t2);
        let (s3, f3) = unix_ns_to_ntp(t3);
        resp[32..36].copy_from_slice(&s2.to_be_bytes());
        resp[36..40].copy_from_slice(&f2.to_be_bytes());
        resp[40..44].copy_from_slice(&s3.to_be_bytes());
        resp[44..48].copy_from_slice(&f3.to_be_bytes());

        let sample = parse_response_packet(&resp, &orig, t1, t4).unwrap();
        assert_eq!(sample.stratum, 2);
        assert!(
            (sample.offset_us - 250_000).abs() <= 1,
            "offset_us={}",
            sample.offset_us
        );

        // Reject LI=3 unsynchronized
        let mut bad_li = resp;
        bad_li[0] = (3 << 6) | (4 << 3) | 4;
        assert!(parse_response_packet(&bad_li, &orig, t1, t4).is_err());

        // Reject Stratum 0 (Kiss-o'-Death)
        let mut bad_stratum = resp;
        bad_stratum[1] = 0;
        assert!(parse_response_packet(&bad_stratum, &orig, t1, t4).is_err());

        // Reject spoofed originate timestamp
        let mut bad_orig = resp;
        bad_orig[24] ^= 0xFF;
        assert!(parse_response_packet(&bad_orig, &orig, t1, t4).is_err());

        // Reject short packet
        assert!(parse_response_packet(&resp[..32], &orig, t1, t4).is_err());
    }

    #[test]
    fn syncs_against_loopback_udp_sntp_server_and_updates_metrics() {
        let srv = UdpSocket::bind("127.0.0.1:0").unwrap();
        let addr = srv.local_addr().unwrap();
        srv.set_read_timeout(Some(Duration::from_secs(3))).unwrap();

        let server_thread = thread::spawn(move || {
            let mut req = [0u8; 64];
            let (n, peer) = srv.recv_from(&mut req).unwrap();
            assert_eq!(n, SNTP_PACKET_LEN);
            assert_eq!(req[0] & 0x07, 3);

            // Reply with server clock +120 ms ahead of current host time.
            let now_plus = current_unix_ns() + 120_000_000;
            let (s, f) = unix_ns_to_ntp(now_plus);
            let mut resp = [0u8; SNTP_PACKET_LEN];
            resp[0] = (4 << 3) | 4;
            resp[1] = 1;
            resp[24..32].copy_from_slice(&req[40..48]);
            resp[32..36].copy_from_slice(&s.to_be_bytes());
            resp[36..40].copy_from_slice(&f.to_be_bytes());
            resp[40..44].copy_from_slice(&s.to_be_bytes());
            resp[44..48].copy_from_slice(&f.to_be_bytes());
            srv.send_to(&resp, peer).unwrap();
        });

        let metrics = DaemonMetrics::new("nvt_sen_imx415".to_owned(), IrModeArg::Auto, 100);
        let mut applied_ts = None;
        let sample = sync_once_with_clock(&addr.to_string(), &metrics, |ts| {
            applied_ts = Some(ts);
            Ok(())
        })
        .unwrap();
        server_thread.join().unwrap();

        assert!(applied_ts.is_some());
        assert!(
            (sample.offset_us - 120_000).abs() < 25_000,
            "unexpected offset_us={}",
            sample.offset_us
        );
        let prom = metrics.format_prometheus(0, 0, 0);
        assert!(prom.contains("argus_rl_ntp_synced 1\n"), "{prom}");
        assert!(prom.contains("argus_rl_ntp_offset_seconds "), "{prom}");
    }
}
