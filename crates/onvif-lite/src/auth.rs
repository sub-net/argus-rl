//! ONVIF WS-Security `UsernameToken` (`PasswordDigest` + `PasswordText`) and HTTP Basic auth.
//!
//! Fail-closed: when no credentials are configured (`None`), every authenticated ONVIF
//! action is rejected with `NotAuthorized`.

use std::collections::VecDeque;
use std::sync::Mutex;

use crate::crypto::{Sha1, base64_decode, base64_encode, ct_eq};
use crate::xml::{extract_attr, find_element_inner, find_element_with_attrs, xml_unescape};

/// Default allowed WS-Security `Created` clock skew and nonce replay window (5 minutes).
pub const DEFAULT_WS_SKEW_SECS: u64 = 300;

/// Maximum cached nonces for replay detection (bounded for embedded RAM).
pub const DEFAULT_MAX_NONCE_CACHE: usize = 128;

/// Unix timestamp threshold (`2020-01-01T00:00:00Z`): if the camera's local clock has not
/// yet synchronized via SNTP (`now_unix < UNSYNCED_CLOCK_THRESHOLD`), wall-clock skew checks
/// are deferred while cryptographic SHA-1 `PasswordDigest` and nonce replay protection remain
/// strictly enforced.
const UNSYNCED_CLOCK_THRESHOLD: u64 = 1_577_836_800;

/// Configured ONVIF username/password credentials (redacted in `Debug`).
#[derive(Clone)]
pub struct OnvifCredentials {
    pub username: String,
    pub password: String,
}

impl std::fmt::Debug for OnvifCredentials {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OnvifCredentials")
            .field("username", &self.username)
            .field("password", &"<redacted>")
            .finish()
    }
}

impl OnvifCredentials {
    pub fn new(username: impl Into<String>, password: impl Into<String>) -> Self {
        Self {
            username: username.into(),
            password: password.into(),
        }
    }
}

/// Configuration for WS-Security `UsernameToken` replay and clock-skew validation.
#[derive(Debug, Clone, Copy)]
pub struct WsSecurityConfig {
    pub max_clock_skew_secs: u64,
    pub max_nonce_cache: usize,
}

impl Default for WsSecurityConfig {
    fn default() -> Self {
        Self {
            max_clock_skew_secs: DEFAULT_WS_SKEW_SECS,
            max_nonce_cache: DEFAULT_MAX_NONCE_CACHE,
        }
    }
}

/// Bounded in-memory nonce cache preventing WS-Security `PasswordDigest` replay attacks.
pub struct NonceReplayCache {
    window_secs: u64,
    max_entries: usize,
    entries: Mutex<VecDeque<(Vec<u8>, u64)>>,
}

impl NonceReplayCache {
    pub fn new(cfg: WsSecurityConfig) -> Self {
        Self {
            window_secs: cfg.max_clock_skew_secs,
            max_entries: cfg.max_nonce_cache.max(16),
            entries: Mutex::new(VecDeque::with_capacity(cfg.max_nonce_cache.min(128))),
        }
    }

    /// Check whether `nonce` has already been used within the replay window; if fresh,
    /// record it and return `true`. Returns `false` on replay.
    pub fn check_and_insert(&self, nonce: &[u8], seen_at_unix: u64) -> bool {
        let mut cache = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        let cutoff = seen_at_unix.saturating_sub(self.window_secs);
        while let Some(&(_, ts)) = cache.front() {
            if ts < cutoff {
                cache.pop_front();
            } else {
                break;
            }
        }
        if cache.iter().any(|(n, _)| n.as_slice() == nonce) {
            return false;
        }
        if cache.len() >= self.max_entries {
            cache.pop_front();
        }
        cache.push_back((nonce.to_vec(), seen_at_unix));
        true
    }
}

/// Compute an OASIS WS-Security `UsernameToken` SHA-1 `PasswordDigest`:
/// `Base64(SHA1(nonce_raw || created.as_bytes() || password.as_bytes()))`.
pub fn compute_password_digest(nonce_raw: &[u8], created: &str, password: &str) -> String {
    let mut hasher = Sha1::new();
    hasher.update(nonce_raw);
    hasher.update(created.as_bytes());
    hasher.update(password.as_bytes());
    base64_encode(&hasher.finalize())
}

/// Verify HTTP Basic authentication header (`Authorization: Basic <base64(user:pass)>`).
pub fn verify_http_basic(creds: &OnvifCredentials, auth_header: Option<&str>) -> bool {
    let Some(raw) = auth_header else {
        return false;
    };
    let trimmed = raw.trim();
    let Some((scheme, token)) = trimmed.split_once(char::is_whitespace) else {
        return false;
    };
    if !scheme.eq_ignore_ascii_case("Basic") {
        return false;
    }
    let mut combined = String::with_capacity(creds.username.len() + 1 + creds.password.len());
    combined.push_str(&creds.username);
    combined.push(':');
    combined.push_str(&creds.password);
    let expected = base64_encode(combined.as_bytes());
    ct_eq(expected.as_bytes(), token.trim().as_bytes())
}

/// Verify an ONVIF request using WS-Security `UsernameToken` (preferred when present in
/// `<Header>`) or HTTP `Authorization: Basic` fallback.
///
/// Always returns `false` (fail-closed) when `creds` is `None`.
pub fn verify_onvif_auth(
    creds: Option<&OnvifCredentials>,
    soap_header: Option<&str>,
    http_authorization: Option<&str>,
    now_unix: u64,
    ws_cfg: WsSecurityConfig,
    replay_cache: &NonceReplayCache,
) -> bool {
    let Some(creds) = creds else {
        return false;
    };
    if creds.password.is_empty() {
        return false;
    }

    if let Some(header) = soap_header
        && let Some(ut) = find_element_inner(header, "UsernameToken")
    {
        return verify_username_token(creds, ut, now_unix, ws_cfg, replay_cache);
    }

    verify_http_basic(creds, http_authorization)
}

fn verify_username_token(
    creds: &OnvifCredentials,
    ut_xml: &str,
    now_unix: u64,
    ws_cfg: WsSecurityConfig,
    replay_cache: &NonceReplayCache,
) -> bool {
    let Some(raw_user) = find_element_inner(ut_xml, "Username") else {
        return false;
    };
    let user = xml_unescape(raw_user.trim());
    let Some((pass_attrs, raw_pass)) = find_element_with_attrs(ut_xml, "Password") else {
        return false;
    };
    let pass = xml_unescape(raw_pass.trim());

    let pass_type = extract_attr(pass_attrs, "Type").unwrap_or("");
    let is_digest = pass_type.ends_with("#PasswordDigest")
        || (pass_type.is_empty()
            && find_element_inner(ut_xml, "Nonce").is_some()
            && find_element_inner(ut_xml, "Created").is_some());
    let is_text = pass_type.ends_with("#PasswordText") || (pass_type.is_empty() && !is_digest);

    if is_digest {
        let Some(nonce_b64) = find_element_inner(ut_xml, "Nonce") else {
            return false;
        };
        let Some(created_raw) = find_element_inner(ut_xml, "Created") else {
            return false;
        };
        let created = created_raw.trim();
        let Some(created_unix) = parse_iso8601_utc(created) else {
            return false;
        };
        let Some(nonce_bytes) = base64_decode(nonce_b64.trim()) else {
            return false;
        };
        if nonce_bytes.is_empty() || nonce_bytes.len() > 128 {
            return false;
        }

        if now_unix >= UNSYNCED_CLOCK_THRESHOLD
            && now_unix.abs_diff(created_unix) > ws_cfg.max_clock_skew_secs
        {
            return false;
        }

        let expected_digest = compute_password_digest(&nonce_bytes, created, &creds.password);
        let user_ok = ct_eq(creds.username.as_bytes(), user.as_bytes());
        let pass_ok = ct_eq(expected_digest.as_bytes(), pass.as_bytes());
        if !(user_ok && pass_ok) {
            return false;
        }
        // Only insert into replay cache after cryptographic verification succeeds.
        let stamp = if now_unix >= UNSYNCED_CLOCK_THRESHOLD {
            now_unix
        } else {
            created_unix
        };
        return replay_cache.check_and_insert(&nonce_bytes, stamp);
    }

    if is_text {
        let user_ok = ct_eq(creds.username.as_bytes(), user.as_bytes());
        let pass_ok = ct_eq(creds.password.as_bytes(), pass.as_bytes());
        return user_ok && pass_ok;
    }

    false
}

/// Parse an ISO 8601 timestamp (`YYYY-MM-DDTHH:MM:SS[.frac][Z|+HH:MM|-HH:MM]`) to Unix seconds.
pub fn parse_iso8601_utc(s: &str) -> Option<u64> {
    if !s.is_ascii() {
        return None;
    }
    let b = s.as_bytes();
    if b.len() < 19 || b[4] != b'-' || b[7] != b'-' || (b[10] != b'T' && b[10] != b't') {
        return None;
    }
    if b[13] != b':' || b[16] != b':' {
        return None;
    }
    let year: i64 = s[0..4].parse().ok()?;
    let month: u32 = s[5..7].parse().ok()?;
    let day: u32 = s[8..10].parse().ok()?;
    let hour: u32 = s[11..13].parse().ok()?;
    let min: u32 = s[14..16].parse().ok()?;
    let sec: u32 = s[17..19].parse().ok()?;

    if year < 1970 || !(1..=12).contains(&month) || !(1..=31).contains(&day) {
        return None;
    }
    if hour > 23 || min > 59 || sec > 60 {
        return None;
    }

    // Parse optional fractional seconds and timezone suffix (`Z`, `+HH:MM`, `-HH:MM`).
    let mut rest = &s[19..];
    if let Some(after_dot) = rest.strip_prefix('.') {
        let digits = after_dot.bytes().take_while(|c| c.is_ascii_digit()).count();
        if digits == 0 {
            return None;
        }
        rest = &after_dot[digits..];
    }

    let tz_offset_secs: i64 = if rest.is_empty() || rest.eq_ignore_ascii_case("Z") {
        0
    } else if (rest.starts_with('+') || rest.starts_with('-')) && rest.len() == 6 {
        let sign: i64 = if rest.starts_with('+') { 1 } else { -1 };
        if rest.as_bytes()[3] != b':' {
            return None;
        }
        let tz_h: i64 = rest[1..3].parse().ok()?;
        let tz_m: i64 = rest[4..6].parse().ok()?;
        if tz_h > 23 || tz_m > 59 {
            return None;
        }
        sign * (tz_h * 3600 + tz_m * 60)
    } else {
        return None;
    };

    let days = days_from_civil(year, month, day)?;
    let local_secs = days * 86_400 + i64::from(hour) * 3600 + i64::from(min) * 60 + i64::from(sec);
    let utc_secs = local_secs - tz_offset_secs;
    u64::try_from(utc_secs).ok()
}

/// Convert Gregorian `(year, month, day)` to days since `1970-01-01` (Howard Hinnant algorithm),
/// validating calendar month length including leap years.
fn days_from_civil(y: i64, m: u32, d: u32) -> Option<i64> {
    let max_d = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => {
            if (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0) {
                29
            } else {
                28
            }
        }
        _ => return None,
    };
    if d < 1 || d > max_d {
        return None;
    }
    let y_adj = y - i64::from(m <= 2);
    let era = if y_adj >= 0 { y_adj } else { y_adj - 399 } / 400;
    let yoe = (y_adj - era * 400) as u64;
    let m_adj = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * m_adj + 2) / 5 + u64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    Some(era * 146_097 + (doe as i64) - 719_468)
}

/// Convert Unix seconds since `1970-01-01T00:00:00Z` to `(year, month, day, hour, minute, second)`.
pub const fn unix_to_utc_ymdhms(unix_secs: u64) -> (i32, u8, u8, u8, u8, u8) {
    let days = (unix_secs / 86_400) as i64;
    let sod = (unix_secs % 86_400) as u32;
    let hour = (sod / 3600) as u8;
    let min = ((sod % 3600) / 60) as u8;
    let sec = (sod % 60) as u8;

    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u8;
    let m = (if mp < 10 { mp + 3 } else { mp - 9 }) as u8;
    let year = (y + if m <= 2 { 1 } else { 0 }) as i32;
    (year, m, d, hour, min, sec)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oasis_ws_username_token_digest_and_replay_protection() {
        let creds = OnvifCredentials::new("admin", "secret123");
        let cfg = WsSecurityConfig::default();
        let cache = NonceReplayCache::new(cfg);

        // RFC / ONVIF digest vector check
        let nonce_raw = b"0123456789abcdef";
        let nonce_b64 = base64_encode(nonce_raw);
        let created = "2026-12-31T08:00:00Z";
        let now_unix = parse_iso8601_utc(created).unwrap();
        let digest = compute_password_digest(nonce_raw, created, "secret123");

        let hdr = format!(
            r#"<wsse:Security xmlns:wsse="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-secext-1.0.xsd" xmlns:wsu="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-utility-1.0.xsd">
              <wsse:UsernameToken>
                <wsse:Username>admin</wsse:Username>
                <wsse:Password Type="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-username-token-profile-1.0#PasswordDigest">{digest}</wsse:Password>
                <wsse:Nonce>{nonce_b64}</wsse:Nonce>
                <wsu:Created>{created}</wsu:Created>
              </wsse:UsernameToken>
            </wsse:Security>"#
        );

        // First presentation succeeds
        assert!(verify_onvif_auth(
            Some(&creds),
            Some(&hdr),
            None,
            now_unix + 5,
            cfg,
            &cache
        ));
        // Exact replay of same nonce is rejected!
        assert!(!verify_onvif_auth(
            Some(&creds),
            Some(&hdr),
            None,
            now_unix + 6,
            cfg,
            &cache
        ));
        // Skew outside 300s window is rejected!
        let nonce2 = base64_encode(b"fresh-nonce-1234");
        let digest2 = compute_password_digest(b"fresh-nonce-1234", created, "secret123");
        let hdr2 = format!(
            r#"<Security><UsernameToken>
              <Username>admin</Username>
              <Password Type="...#PasswordDigest">{digest2}</Password>
              <Nonce>{nonce2}</Nonce>
              <Created>{created}</Created>
            </UsernameToken></Security>"#
        );
        assert!(!verify_onvif_auth(
            Some(&creds),
            Some(&hdr2),
            None,
            now_unix + 301,
            cfg,
            &cache
        ));
        // Fail-closed when creds is None
        assert!(!verify_onvif_auth(
            None,
            Some(&hdr2),
            Some("Basic YWRtaW46c2VjcmV0MTIz"),
            now_unix,
            cfg,
            &cache
        ));
    }

    #[test]
    fn iso8601_and_utc_civil_roundtrip() {
        let ts = parse_iso8601_utc("2026-12-31T08:45:12.500Z").unwrap();
        assert_eq!(unix_to_utc_ymdhms(ts), (2026, 12, 31, 8, 45, 12));

        let ts_tz = parse_iso8601_utc("2026-12-31T09:45:12+01:00").unwrap();
        assert_eq!(ts_tz, ts);

        // Leap year validation
        assert!(parse_iso8601_utc("2024-02-29T00:00:00Z").is_some());
        assert!(parse_iso8601_utc("2026-02-29T00:00:00Z").is_none());

        // Non-ASCII multi-byte UTF-8 straddling byte 19 must return None (never panic!)
        assert!(parse_iso8601_utc("2026-12-31T08:00:0\u{00e9}").is_none());
        assert!(parse_iso8601_utc("2026-12-31T08:00:00+0\u{00e9}:00").is_none());
    }
}
