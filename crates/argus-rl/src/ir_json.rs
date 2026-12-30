//! Hand-rolled zero-dependency JSON parser and formatter for `/api/v1/ir`.

use crate::cli::IrModeArg;

/// Validated update payload parsed from `POST /api/v1/ir`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrUpdate {
    pub mode: Option<IrModeArg>,
    pub led_percent: Option<u8>,
}

/// Parse `{"mode":"auto"|"day"|"night","led_percent":0..100}` strictly.
///
/// Accepts either or both fields, rejects unknown keys, duplicate keys, empty objects,
/// invalid types, out-of-range `led_percent`, and trailing garbage.
pub fn parse_ir_update(body: &[u8]) -> Result<IrUpdate, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.skip_ws();
    p.expect_byte(b'{', "expected JSON object")?;
    p.skip_ws();
    if p.peek() == Some(b'}') {
        return Err("empty JSON object: specify mode and/or led_percent");
    }

    let mut mode: Option<IrModeArg> = None;
    let mut led_percent: Option<u8> = None;

    loop {
        p.skip_ws();
        let key = p.parse_string()?;
        p.skip_ws();
        p.expect_byte(b':', "expected ':' after key")?;
        p.skip_ws();

        match key {
            "mode" => {
                if mode.is_some() {
                    return Err("duplicate key: mode");
                }
                let val = p.parse_string()?;
                let parsed = match val {
                    "auto" => IrModeArg::Auto,
                    "day" => IrModeArg::Day,
                    "night" => IrModeArg::Night,
                    _ => return Err("invalid mode (expected \"auto\", \"day\", or \"night\")"),
                };
                mode = Some(parsed);
            }
            "led_percent" => {
                if led_percent.is_some() {
                    return Err("duplicate key: led_percent");
                }
                let val = p.parse_u8_percent()?;
                led_percent = Some(val);
            }
            _ => return Err("unknown key in IR payload"),
        }

        p.skip_ws();
        match p.peek() {
            Some(b',') => {
                p.pos += 1;
            }
            Some(b'}') => {
                p.pos += 1;
                break;
            }
            _ => return Err("expected ',' or '}'"),
        }
    }

    p.skip_ws();
    if p.pos != p.buf.len() {
        return Err("trailing characters after JSON object");
    }

    if mode.is_none() && led_percent.is_none() {
        return Err("at least one of mode or led_percent is required");
    }

    Ok(IrUpdate { mode, led_percent })
}

/// Format current IR controller state as compact JSON for `GET`/`POST /api/v1/ir`.
pub fn format_ir_status_json(mode: &str, state: &str, led_percent: u8, pwm_duty_ns: u32) -> String {
    format!(
        "{{\"mode\":\"{mode}\",\"state\":\"{state}\",\"led_percent\":{led_percent},\"pwm_duty_ns\":{pwm_duty_ns}}}"
    )
}

struct Parser<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn peek(&self) -> Option<u8> {
        self.buf.get(self.pos).copied()
    }

    fn skip_ws(&mut self) {
        while let Some(b) = self.peek() {
            if matches!(b, b' ' | b'\t' | b'\r' | b'\n') {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    fn expect_byte(&mut self, expected: u8, err: &'static str) -> Result<(), &'static str> {
        if self.peek() == Some(expected) {
            self.pos += 1;
            Ok(())
        } else {
            Err(err)
        }
    }

    /// Parses a simple ASCII JSON string without escape sequences (sufficient for known enum/key tokens).
    fn parse_string(&mut self) -> Result<&'a str, &'static str> {
        self.expect_byte(b'"', "expected JSON string")?;
        let start = self.pos;
        while let Some(b) = self.peek() {
            if b == b'"' {
                let end = self.pos;
                self.pos += 1;
                return std::str::from_utf8(&self.buf[start..end])
                    .map_err(|_| "invalid UTF-8 in string");
            }
            if b == b'\\' || b < 0x20 {
                return Err("unsupported escape or control character in JSON string");
            }
            self.pos += 1;
        }
        Err("unterminated JSON string")
    }

    /// Parses an unsigned RFC 8259 integer strictly within `0..=100`.
    fn parse_u8_percent(&mut self) -> Result<u8, &'static str> {
        let start = self.pos;
        match self.peek() {
            Some(b'0') => {
                self.pos += 1;
                if matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err("leading zeros are not valid JSON numbers");
                }
            }
            Some(b'1'..=b'9') => {
                self.pos += 1;
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.pos += 1;
                }
            }
            _ => return Err("led_percent must be an integer 0..=100"),
        }

        // Reject fractional or exponent suffixes like 50.5 or 1e2.
        if matches!(self.peek(), Some(b'.' | b'e' | b'E')) {
            return Err("led_percent must be an integer 0..=100");
        }

        let digits =
            std::str::from_utf8(&self.buf[start..self.pos]).map_err(|_| "invalid number digits")?;
        let val: u16 = digits
            .parse()
            .map_err(|_| "led_percent must be in 0..=100")?;
        if val > 100 {
            return Err("led_percent must be in 0..=100");
        }
        Ok(val as u8)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_valid_ir_updates() {
        assert_eq!(
            parse_ir_update(br#"{"mode":"night","led_percent":80}"#).unwrap(),
            IrUpdate {
                mode: Some(IrModeArg::Night),
                led_percent: Some(80),
            }
        );
        assert_eq!(
            parse_ir_update(br#" { "mode" : "day" } "#).unwrap(),
            IrUpdate {
                mode: Some(IrModeArg::Day),
                led_percent: None,
            }
        );
        assert_eq!(
            parse_ir_update(br#"{"led_percent":0}"#).unwrap(),
            IrUpdate {
                mode: None,
                led_percent: Some(0),
            }
        );
        assert_eq!(
            parse_ir_update(br#"{"led_percent":100,"mode":"auto"}"#).unwrap(),
            IrUpdate {
                mode: Some(IrModeArg::Auto),
                led_percent: Some(100),
            }
        );
    }

    #[test]
    fn rejects_invalid_ir_updates() {
        let bad_cases: &[&[u8]] = &[
            b"",
            b"{}",
            b"[]",
            br#"{"mode":"invalid"}"#,
            br#"{"mode":"Auto"}"#,
            br#"{"led_percent":101}"#,
            br#"{"led_percent":-5}"#,
            br#"{"led_percent":50.5}"#,
            br#"{"led_percent":01}"#,
            br#"{"led_percent":"50"}"#,
            br#"{"unknown":1}"#,
            br#"{"mode":"day","mode":"night"}"#,
            br#"{"mode":"day",}"#,
            br#"{"mode":"day"} trailing"#,
        ];
        for case in bad_cases {
            assert!(
                parse_ir_update(case).is_err(),
                "expected error for {:?}",
                String::from_utf8_lossy(case)
            );
        }
    }
}
