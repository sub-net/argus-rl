//! Hand-rolled zero-dependency JSON parsers and formatters for
//! `/api/v1/ptz`, `/api/v1/zoom`, and `/api/v1/light`.

use nvt_board::{PanDir, TiltDir};

/// Default speed (`1..=64`) used when `"speed"` is omitted on `POST /api/v1/ptz`.
pub const DEFAULT_PTZ_SPEED: u8 = 32;

/// Validated command parsed from `POST /api/v1/ptz`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PtzCommand {
    Stop,
    Home,
    Goto {
        pan: u16,
        tilt: u16,
        speed: u8,
    },
    Move {
        pan_dir: PanDir,
        tilt_dir: TiltDir,
        speed: u8,
    },
}

/// Validated command parsed from `POST /api/v1/zoom`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZoomCommand {
    ZoomTo { pos: u16 },
    ZoomStep { delta: i32 },
    FocusTo { pos: u16 },
    FocusStep { delta: i32 },
    Autofocus,
    Stop,
}

/// Snapshot of PTZ status returned by `GET`/`POST /api/v1/ptz`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PtzStatusView {
    pub pan: u16,
    pub tilt: u16,
    pub busy: bool,
    pub pan_max: u16,
    pub tilt_min: u16,
    pub tilt_max: u16,
}

/// Snapshot of motorized zoom/focus lens status returned by `GET`/`POST /api/v1/zoom`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ZoomStatusView {
    pub zoom: u16,
    pub focus: u16,
    pub zoom_busy: bool,
    pub focus_busy: bool,
}

/// Snapshot of white-light spotlight status returned by `GET`/`POST /api/v1/light`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LightStatusView {
    pub enabled: bool,
    pub percent: u8,
    pub duty_ns: u32,
}

/// Format `GET`/`POST /api/v1/ptz` JSON response.
pub fn format_ptz_status_json(st: PtzStatusView) -> String {
    format!(
        "{{\"supported\":true,\"pan\":{},\"tilt\":{},\"busy\":{},\"pan_max\":{},\"tilt_min\":{},\"tilt_max\":{}}}",
        st.pan, st.tilt, st.busy, st.pan_max, st.tilt_min, st.tilt_max
    )
}

/// Format `GET`/`POST /api/v1/zoom` JSON response.
pub fn format_zoom_status_json(st: ZoomStatusView) -> String {
    format!(
        "{{\"supported\":true,\"zoom\":{},\"focus\":{},\"zoom_busy\":{},\"focus_busy\":{}}}",
        st.zoom, st.focus, st.zoom_busy, st.focus_busy
    )
}

/// Format `GET`/`POST /api/v1/light` JSON response.
pub fn format_light_status_json(st: LightStatusView) -> String {
    format!(
        "{{\"supported\":true,\"enabled\":{},\"percent\":{},\"duty_ns\":{}}}",
        st.enabled, st.percent, st.duty_ns
    )
}

/// Parse `POST /api/v1/ptz` JSON payload strictly.
///
/// Supported payloads:
/// - `{"action":"stop"}`
/// - `{"action":"home"}`
/// - `{"action":"goto","pan":i32,"tilt":i32,"speed":1..=64}` (`speed` optional, default 32)
/// - `{"action":"move","pan_dir":"left"|"right"|"stop","tilt_dir":"up"|"down"|"stop","speed":1..=64}`
pub fn parse_ptz_command(body: &[u8]) -> Result<PtzCommand, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut action: Option<&str> = None;
    let mut pan: Option<i32> = None;
    let mut tilt: Option<i32> = None;
    let mut speed: Option<u8> = None;
    let mut pan_dir: Option<PanDir> = None;
    let mut tilt_dir: Option<TiltDir> = None;

    loop {
        let key = p.next_key()?;
        match key {
            "action" => {
                if action.is_some() {
                    return Err("duplicate key: action");
                }
                action = Some(p.parse_string()?);
            }
            "pan" => {
                if pan.is_some() {
                    return Err("duplicate key: pan");
                }
                pan = Some(p.parse_i32("pan must be an integer")?);
            }
            "tilt" => {
                if tilt.is_some() {
                    return Err("duplicate key: tilt");
                }
                tilt = Some(p.parse_i32("tilt must be an integer")?);
            }
            "speed" => {
                if speed.is_some() {
                    return Err("duplicate key: speed");
                }
                let raw = p.parse_u32("speed must be an integer in 1..=64")?;
                if !(1..=64).contains(&raw) {
                    return Err("speed must be in 1..=64");
                }
                speed = Some(raw as u8);
            }
            "pan_dir" => {
                if pan_dir.is_some() {
                    return Err("duplicate key: pan_dir");
                }
                pan_dir = Some(match p.parse_string()? {
                    "left" => PanDir::Left,
                    "right" => PanDir::Right,
                    "stop" => PanDir::Stop,
                    _ => return Err("invalid pan_dir (expected \"left\", \"right\", or \"stop\")"),
                });
            }
            "tilt_dir" => {
                if tilt_dir.is_some() {
                    return Err("duplicate key: tilt_dir");
                }
                tilt_dir = Some(match p.parse_string()? {
                    "up" => TiltDir::Up,
                    "down" => TiltDir::Down,
                    "stop" => TiltDir::Stop,
                    _ => return Err("invalid tilt_dir (expected \"up\", \"down\", or \"stop\")"),
                });
            }
            _ => return Err("unknown key in PTZ payload"),
        }

        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    match action {
        Some("stop") => {
            if pan.is_some()
                || tilt.is_some()
                || speed.is_some()
                || pan_dir.is_some()
                || tilt_dir.is_some()
            {
                return Err("unexpected extra field for action \"stop\"");
            }
            Ok(PtzCommand::Stop)
        }
        Some("home") => {
            if pan.is_some()
                || tilt.is_some()
                || speed.is_some()
                || pan_dir.is_some()
                || tilt_dir.is_some()
            {
                return Err("unexpected extra field for action \"home\"");
            }
            Ok(PtzCommand::Home)
        }
        Some("goto") => {
            if pan_dir.is_some() || tilt_dir.is_some() {
                return Err("pan_dir/tilt_dir are not valid for action \"goto\"");
            }
            let pan_val = pan.ok_or("action \"goto\" requires pan")?;
            let tilt_val = tilt.ok_or("action \"goto\" requires tilt")?;
            let pan_u16 = u16::try_from(pan_val).map_err(|_| "pan must be in 0..=65535")?;
            let tilt_u16 = u16::try_from(tilt_val).map_err(|_| "tilt must be in 0..=65535")?;
            Ok(PtzCommand::Goto {
                pan: pan_u16,
                tilt: tilt_u16,
                speed: speed.unwrap_or(DEFAULT_PTZ_SPEED),
            })
        }
        Some("move") => {
            if pan.is_some() || tilt.is_some() {
                return Err("pan/tilt are not valid for action \"move\"");
            }
            if pan_dir.is_none() && tilt_dir.is_none() {
                return Err("action \"move\" requires pan_dir and/or tilt_dir");
            }
            Ok(PtzCommand::Move {
                pan_dir: pan_dir.unwrap_or(PanDir::Stop),
                tilt_dir: tilt_dir.unwrap_or(TiltDir::Stop),
                speed: speed.unwrap_or(DEFAULT_PTZ_SPEED),
            })
        }
        Some(_) => Err("invalid PTZ action (expected \"stop\", \"home\", \"goto\", or \"move\")"),
        None => Err("missing required key: action"),
    }
}

/// Parse `POST /api/v1/zoom` JSON payload strictly.
///
/// Supported payloads:
/// - `{"action":"zoom_to","pos":u32}`
/// - `{"action":"zoom_step","delta":i32}`
/// - `{"action":"focus_to","pos":u32}`
/// - `{"action":"focus_step","delta":i32}`
/// - `{"action":"autofocus"}`
/// - `{"action":"stop"}`
pub fn parse_zoom_command(body: &[u8]) -> Result<ZoomCommand, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut action: Option<&str> = None;
    let mut pos: Option<u32> = None;
    let mut delta: Option<i32> = None;

    loop {
        let key = p.next_key()?;
        match key {
            "action" => {
                if action.is_some() {
                    return Err("duplicate key: action");
                }
                action = Some(p.parse_string()?);
            }
            "pos" => {
                if pos.is_some() {
                    return Err("duplicate key: pos");
                }
                pos = Some(p.parse_u32("pos must be an unsigned integer")?);
            }
            "delta" => {
                if delta.is_some() {
                    return Err("duplicate key: delta");
                }
                delta = Some(p.parse_i32("delta must be an integer")?);
            }
            _ => return Err("unknown key in zoom payload"),
        }

        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    match action {
        Some("zoom_to") => {
            if delta.is_some() {
                return Err("delta is not valid for action \"zoom_to\"");
            }
            let pos_val = pos.ok_or("action \"zoom_to\" requires pos")?;
            let pos_u16 = u16::try_from(pos_val).map_err(|_| "pos must be in 0..=65535")?;
            Ok(ZoomCommand::ZoomTo { pos: pos_u16 })
        }
        Some("zoom_step") => {
            if pos.is_some() {
                return Err("pos is not valid for action \"zoom_step\"");
            }
            let delta_val = delta.ok_or("action \"zoom_step\" requires delta")?;
            Ok(ZoomCommand::ZoomStep { delta: delta_val })
        }
        Some("focus_to") => {
            if delta.is_some() {
                return Err("delta is not valid for action \"focus_to\"");
            }
            let pos_val = pos.ok_or("action \"focus_to\" requires pos")?;
            let pos_u16 = u16::try_from(pos_val).map_err(|_| "pos must be in 0..=65535")?;
            Ok(ZoomCommand::FocusTo { pos: pos_u16 })
        }
        Some("focus_step") => {
            if pos.is_some() {
                return Err("pos is not valid for action \"focus_step\"");
            }
            let delta_val = delta.ok_or("action \"focus_step\" requires delta")?;
            Ok(ZoomCommand::FocusStep { delta: delta_val })
        }
        Some("autofocus") => {
            if pos.is_some() || delta.is_some() {
                return Err("unexpected extra field for action \"autofocus\"");
            }
            Ok(ZoomCommand::Autofocus)
        }
        Some("stop") => {
            if pos.is_some() || delta.is_some() {
                return Err("unexpected extra field for action \"stop\"");
            }
            Ok(ZoomCommand::Stop)
        }
        Some(_) => Err(
            "invalid zoom action (expected \"zoom_to\", \"zoom_step\", \"focus_to\", \"focus_step\", \"autofocus\", or \"stop\")",
        ),
        None => Err("missing required key: action"),
    }
}

/// Parse `POST /api/v1/light` JSON payload strictly: `{"percent":0..=100}`.
pub fn parse_light_percent(body: &[u8]) -> Result<u8, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut percent: Option<u8> = None;

    loop {
        let key = p.next_key()?;
        match key {
            "percent" => {
                if percent.is_some() {
                    return Err("duplicate key: percent");
                }
                let raw = p.parse_u32("percent must be an integer in 0..=100")?;
                if raw > 100 {
                    return Err("percent must be in 0..=100");
                }
                percent = Some(raw as u8);
            }
            _ => return Err("unknown key in light payload"),
        }

        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    percent.ok_or("missing required key: percent")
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

    fn begin_object(&mut self) -> Result<(), &'static str> {
        self.skip_ws();
        self.expect_byte(b'{', "expected JSON object")?;
        self.skip_ws();
        if self.peek() == Some(b'}') {
            return Err("empty JSON object");
        }
        Ok(())
    }

    fn next_key(&mut self) -> Result<&'a str, &'static str> {
        self.skip_ws();
        let key = self.parse_string()?;
        self.skip_ws();
        self.expect_byte(b':', "expected ':' after key")?;
        self.skip_ws();
        Ok(key)
    }

    /// Returns `true` if another key/value pair follows (saw `,`), or `false` on `}`.
    fn next_separator(&mut self) -> Result<bool, &'static str> {
        self.skip_ws();
        match self.peek() {
            Some(b',') => {
                self.pos += 1;
                Ok(true)
            }
            Some(b'}') => {
                self.pos += 1;
                Ok(false)
            }
            _ => Err("expected ',' or '}'"),
        }
    }

    fn finish(&mut self) -> Result<(), &'static str> {
        self.skip_ws();
        if self.pos != self.buf.len() {
            return Err("trailing characters after JSON object");
        }
        Ok(())
    }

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

    fn parse_u32(&mut self, err: &'static str) -> Result<u32, &'static str> {
        let start = self.pos;
        self.scan_unsigned_digits(err)?;
        let digits = std::str::from_utf8(&self.buf[start..self.pos]).map_err(|_| err)?;
        digits.parse::<u32>().map_err(|_| err)
    }

    fn parse_i32(&mut self, err: &'static str) -> Result<i32, &'static str> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        self.scan_unsigned_digits(err)?;
        let digits = std::str::from_utf8(&self.buf[start..self.pos]).map_err(|_| err)?;
        digits.parse::<i32>().map_err(|_| err)
    }

    fn scan_unsigned_digits(&mut self, err: &'static str) -> Result<(), &'static str> {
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
            _ => return Err(err),
        }
        if matches!(self.peek(), Some(b'.' | b'e' | b'E')) {
            return Err(err);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_valid_ptz_commands() {
        assert_eq!(
            parse_ptz_command(br#"{"action":"stop"}"#).unwrap(),
            PtzCommand::Stop
        );
        assert_eq!(
            parse_ptz_command(br#"{"action":"home"}"#).unwrap(),
            PtzCommand::Home
        );
        assert_eq!(
            parse_ptz_command(br#"{"action":"goto","pan":1800,"tilt":450,"speed":64}"#).unwrap(),
            PtzCommand::Goto {
                pan: 1800,
                tilt: 450,
                speed: 64
            }
        );
        assert_eq!(
            parse_ptz_command(br#"{"action":"goto","pan":0,"tilt":15}"#).unwrap(),
            PtzCommand::Goto {
                pan: 0,
                tilt: 15,
                speed: DEFAULT_PTZ_SPEED
            }
        );
        assert_eq!(
            parse_ptz_command(br#"{"action":"move","pan_dir":"left","tilt_dir":"up","speed":1}"#)
                .unwrap(),
            PtzCommand::Move {
                pan_dir: PanDir::Left,
                tilt_dir: TiltDir::Up,
                speed: 1
            }
        );
        assert_eq!(
            parse_ptz_command(br#"{"action":"move","pan_dir":"right"}"#).unwrap(),
            PtzCommand::Move {
                pan_dir: PanDir::Right,
                tilt_dir: TiltDir::Stop,
                speed: DEFAULT_PTZ_SPEED
            }
        );
    }

    #[test]
    fn rejects_invalid_ptz_commands() {
        let bad: &[&[u8]] = &[
            b"",
            b"{}",
            br#"{"action":"spin"}"#,
            br#"{"action":"stop","pan":10}"#,
            br#"{"action":"home","speed":10}"#,
            br#"{"action":"goto","pan":10}"#,
            br#"{"action":"goto","pan":-1,"tilt":10,"speed":10}"#,
            br#"{"action":"goto","pan":70000,"tilt":10,"speed":10}"#,
            br#"{"action":"goto","pan":10,"tilt":10,"speed":0}"#,
            br#"{"action":"goto","pan":10,"tilt":10,"speed":65}"#,
            br#"{"action":"move"}"#,
            br#"{"action":"move","pan_dir":"sideways"}"#,
            br#"{"action":"move","tilt_dir":"north"}"#,
            br#"{"action":"move","pan_dir":"left","pan":10}"#,
            br#"{"action":"stop","unknown":1}"#,
            br#"{"action":"stop","action":"home"}"#,
            br#"{"action":"stop"} trailing"#,
        ];
        for case in bad {
            assert!(
                parse_ptz_command(case).is_err(),
                "expected error for {:?}",
                String::from_utf8_lossy(case)
            );
        }
    }

    #[test]
    fn parses_valid_and_rejects_invalid_zoom_commands() {
        assert_eq!(
            parse_zoom_command(br#"{"action":"zoom_to","pos":500}"#).unwrap(),
            ZoomCommand::ZoomTo { pos: 500 }
        );
        assert_eq!(
            parse_zoom_command(br#"{"action":"zoom_step","delta":-25}"#).unwrap(),
            ZoomCommand::ZoomStep { delta: -25 }
        );
        assert_eq!(
            parse_zoom_command(br#"{"action":"focus_to","pos":1200}"#).unwrap(),
            ZoomCommand::FocusTo { pos: 1200 }
        );
        assert_eq!(
            parse_zoom_command(br#"{"action":"focus_step","delta":40}"#).unwrap(),
            ZoomCommand::FocusStep { delta: 40 }
        );
        assert_eq!(
            parse_zoom_command(br#"{"action":"autofocus"}"#).unwrap(),
            ZoomCommand::Autofocus
        );
        assert_eq!(
            parse_zoom_command(br#"{"action":"stop"}"#).unwrap(),
            ZoomCommand::Stop
        );

        let bad: &[&[u8]] = &[
            b"{}",
            br#"{"action":"zoom_to"}"#,
            br#"{"action":"zoom_to","pos":-1}"#,
            br#"{"action":"zoom_to","pos":70000}"#,
            br#"{"action":"zoom_to","pos":10,"delta":1}"#,
            br#"{"action":"zoom_step","pos":10}"#,
            br#"{"action":"focus_to","delta":10}"#,
            br#"{"action":"focus_step"}"#,
            br#"{"action":"autofocus","pos":1}"#,
            br#"{"action":"stop","delta":1}"#,
            br#"{"action":"unknown"}"#,
            br#"{"action":"autofocus","extra":true}"#,
        ];
        for case in bad {
            assert!(
                parse_zoom_command(case).is_err(),
                "expected error for {:?}",
                String::from_utf8_lossy(case)
            );
        }
    }

    #[test]
    fn parses_valid_and_rejects_invalid_light_percent() {
        assert_eq!(parse_light_percent(br#"{"percent":0}"#).unwrap(), 0);
        assert_eq!(parse_light_percent(br#"{"percent":55}"#).unwrap(), 55);
        assert_eq!(parse_light_percent(br#"{"percent":100}"#).unwrap(), 100);

        let bad: &[&[u8]] = &[
            b"{}",
            br#"{"percent":101}"#,
            br#"{"percent":-1}"#,
            br#"{"percent":50.5}"#,
            br#"{"percent":"50"}"#,
            br#"{"percent":01}"#,
            br#"{"percent":10,"extra":1}"#,
            br#"{"percent":10,"percent":20}"#,
            br#"{"brightness":50}"#,
        ];
        for case in bad {
            assert!(
                parse_light_percent(case).is_err(),
                "expected error for {:?}",
                String::from_utf8_lossy(case)
            );
        }
    }
}
