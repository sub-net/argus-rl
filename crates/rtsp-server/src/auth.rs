//! HTTP/RTSP Basic authentication with constant-time comparison.

use crate::base64;

/// Basic authentication credentials (`Authorization: Basic <base64(user:pass)>`).
#[derive(Clone)]
pub struct BasicAuth {
    expected_token: String,
}

impl std::fmt::Debug for BasicAuth {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("BasicAuth(<redacted>)")
    }
}

impl BasicAuth {
    /// Construct Basic auth credentials from username and password.
    pub fn new(user: impl AsRef<str>, pass: impl AsRef<str>) -> Self {
        let mut combined = String::with_capacity(user.as_ref().len() + 1 + pass.as_ref().len());
        combined.push_str(user.as_ref());
        combined.push(':');
        combined.push_str(pass.as_ref());
        let expected_token = base64::encode(combined.as_bytes());
        Self { expected_token }
    }

    /// Verify the value of an `Authorization` header (e.g. `"Basic YWRtaW46..."`).
    pub fn verify_header(&self, header_value: Option<&str>) -> bool {
        let Some(raw) = header_value else {
            return false;
        };
        let trimmed = raw.trim();
        let Some((scheme, token)) = trimmed.split_once(char::is_whitespace) else {
            return false;
        };
        if !scheme.eq_ignore_ascii_case("Basic") {
            return false;
        }
        ct_eq(self.expected_token.as_bytes(), token.trim().as_bytes())
    }
}

/// Constant-time byte slice equality whose loop count depends strictly on `expected.len()`.
///
/// Avoids both early-exit timing leaks and attacker-controlled loop amplification.
#[inline(never)]
pub fn ct_eq(expected: &[u8], provided: &[u8]) -> bool {
    let mut diff = u8::from(expected.len() != provided.len());
    for (i, &exp) in expected.iter().enumerate() {
        let got = provided.get(i).copied().unwrap_or(0);
        diff |= std::hint::black_box(exp ^ got);
    }
    std::hint::black_box(diff) == 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verifies_valid_and_rejects_invalid_basic_auth() {
        let auth = BasicAuth::new("admin", "hunter2");
        assert!(auth.verify_header(Some("Basic YWRtaW46aHVudGVyMg==")));
        assert!(auth.verify_header(Some("basic   YWRtaW46aHVudGVyMg==  ")));
        assert!(!auth.verify_header(None));
        assert!(!auth.verify_header(Some("Bearer YWRtaW46aHVudGVyMg==")));
        assert!(!auth.verify_header(Some("Basic YWRtaW46d3Jvbmc=")));
        assert!(!auth.verify_header(Some("Basic")));
    }

    #[test]
    fn constant_time_eq_behaves_correctly() {
        assert!(ct_eq(b"abc", b"abc"));
        assert!(!ct_eq(b"abc", b"abd"));
        assert!(!ct_eq(b"abc", b"ab"));
        assert!(!ct_eq(b"abc", b"abcd"));
        assert!(!ct_eq(b"abc", b""));
        assert!(!ct_eq(b"", b"a"));
        assert!(ct_eq(b"", b""));
    }
}
