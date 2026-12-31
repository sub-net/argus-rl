//! Hand-rolled zero-dependency JSON parsers and formatters for
//! `/api/v1/auth`, `/api/v1/motion/config`, `/api/v1/image`, `/api/v1/video`, and `/api/v1/mask`.

use std::fmt::Write as _;

use nvt_board::{AntiFlicker, ImageSettings};

/// Validated password-rotation payload parsed from `POST /api/v1/auth`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AuthUpdate {
    pub user: Option<String>,
    pub pass: String,
}

/// Validated motion-detector update parsed from `POST /api/v1/motion/config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionConfigUpdate {
    pub block_threshold: Option<u32>,
    pub min_active_blocks: Option<u32>,
    pub cooldown_ms: Option<u64>,
}

/// Current motion-detector configuration returned by `GET`/`POST /api/v1/motion/config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionConfigView {
    pub block_threshold: u32,
    pub min_active_blocks: u32,
    pub cooldown_ms: u64,
}

/// Format `GET`/`POST /api/v1/motion/config` JSON response.
pub fn format_motion_config_json(view: MotionConfigView) -> String {
    format!(
        "{{\"block_threshold\":{},\"min_active_blocks\":{},\"cooldown_ms\":{}}}",
        view.block_threshold, view.min_active_blocks, view.cooldown_ms
    )
}

/// Validated ISP image settings patch parsed from `POST /api/v1/image`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImageUpdate {
    pub brightness: Option<u32>,
    pub contrast: Option<u32>,
    pub saturation: Option<u32>,
    pub sharpness: Option<u32>,
    pub nr_2d: Option<u32>,
    pub nr_3d: Option<u32>,
    pub mirror: Option<bool>,
    pub flip: Option<bool>,
    pub anti_flicker: Option<AntiFlicker>,
    pub ev: Option<u32>,
    pub wdr_enable: Option<bool>,
    /// `None` = untouched, `Some(None)` = auto (`null`), `Some(Some(v))` = manual `0..=128`.
    pub wdr_strength: Option<Option<u32>>,
}

impl ImageUpdate {
    pub fn is_empty(self) -> bool {
        self.brightness.is_none()
            && self.contrast.is_none()
            && self.saturation.is_none()
            && self.sharpness.is_none()
            && self.nr_2d.is_none()
            && self.nr_3d.is_none()
            && self.mirror.is_none()
            && self.flip.is_none()
            && self.anti_flicker.is_none()
            && self.ev.is_none()
            && self.wdr_enable.is_none()
            && self.wdr_strength.is_none()
    }
}

/// Format `GET`/`POST /api/v1/image` JSON response.
pub fn format_image_settings_json(st: &ImageSettings) -> String {
    let wdr_str = match st.wdr_strength {
        Some(v) => v.to_string(),
        None => "null".to_owned(),
    };
    format!(
        "{{\"brightness\":{},\"contrast\":{},\"saturation\":{},\"sharpness\":{},\"nr_2d\":{},\"nr_3d\":{},\"mirror\":{},\"flip\":{},\"anti_flicker\":\"{}\",\"ev\":{},\"wdr_enable\":{},\"wdr_strength\":{wdr_str}}}",
        st.brightness,
        st.contrast,
        st.saturation,
        st.sharpness,
        st.nr_2d,
        st.nr_3d,
        st.mirror,
        st.flip,
        st.anti_flicker.as_str(),
        st.ev,
        st.wdr_enable,
    )
}

/// Target stream for `POST /api/v1/video`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VideoStreamTarget {
    Main,
    Sub,
}

/// Rate-control mode for `GET`/`POST /api/v1/video`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcModeArg {
    Cbr,
    Vbr,
    FixQp,
}

impl RcModeArg {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Cbr => "cbr",
            Self::Vbr => "vbr",
            Self::FixQp => "fixqp",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "cbr" => Some(Self::Cbr),
            "vbr" => Some(Self::Vbr),
            "fixqp" => Some(Self::FixQp),
            _ => None,
        }
    }
}

/// Validated live video stream reconfiguration parsed from `POST /api/v1/video`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VideoUpdate {
    pub stream: VideoStreamTarget,
    pub bitrate_bps: Option<u32>,
    pub gop: Option<u32>,
    pub fps: Option<u32>,
    pub rc_mode: Option<RcModeArg>,
}

/// Current video encoder configuration for one stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VideoStreamView {
    pub width: u32,
    pub height: u32,
    pub codec: &'static str,
    pub bitrate_bps: u32,
    pub gop: u32,
    pub fps: u32,
    pub rc_mode: RcModeArg,
}

/// Combined `/main` + `/sub` video configuration returned by `GET`/`POST /api/v1/video`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VideoConfigView {
    pub main: VideoStreamView,
    pub sub: VideoStreamView,
}

/// Format `GET`/`POST /api/v1/video` JSON response.
pub fn format_video_config_json(view: VideoConfigView) -> String {
    format!(
        "{{\"main\":{{\"width\":{},\"height\":{},\"codec\":\"{}\",\"bitrate_bps\":{},\"gop\":{},\"fps\":{},\"rc_mode\":\"{}\"}},\"sub\":{{\"width\":{},\"height\":{},\"codec\":\"{}\",\"bitrate_bps\":{},\"gop\":{},\"fps\":{},\"rc_mode\":\"{}\"}}}}",
        view.main.width,
        view.main.height,
        view.main.codec,
        view.main.bitrate_bps,
        view.main.gop,
        view.main.fps,
        view.main.rc_mode.as_str(),
        view.sub.width,
        view.sub.height,
        view.sub.codec,
        view.sub.bitrate_bps,
        view.sub.gop,
        view.sub.fps,
        view.sub.rc_mode.as_str(),
    )
}

/// Validated hardware privacy mask rectangle parsed from `POST /api/v1/mask`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MaskSetRequest {
    pub region: u32,
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
    pub color_rgb: u32,
    pub alpha: u32,
}

/// Active privacy mask region returned by `GET`/`POST`/`DELETE /api/v1/mask`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MaskRegionView {
    pub region: u32,
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
    pub color_rgb: u32,
    pub alpha: u32,
}

/// Format `GET`/`POST`/`DELETE /api/v1/mask` JSON response.
pub fn format_masks_json(masks: &[MaskRegionView]) -> String {
    let mut out = String::with_capacity(64 + masks.len() * 88);
    out.push_str("{\"max_regions\":8,\"masks\":[");
    for (i, m) in masks.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"region\":{},\"x\":{},\"y\":{},\"width\":{},\"height\":{},\"color_rgb\":{},\"alpha\":{}}}",
            m.region, m.x, m.y, m.width, m.height, m.color_rgb, m.alpha
        );
    }
    out.push_str("]}");
    out
}

/// Parse `POST /api/v1/image` JSON strictly.
pub fn parse_image_update(body: &[u8]) -> Result<ImageUpdate, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut u = ImageUpdate::default();
    loop {
        let key = p.next_key()?;
        match key.as_str() {
            "brightness" => {
                if u.brightness.is_some() {
                    return Err("duplicate key: brightness");
                }
                u.brightness = Some(p.parse_u32_range(0, 200, "brightness must be in 0..=200")?);
            }
            "contrast" => {
                if u.contrast.is_some() {
                    return Err("duplicate key: contrast");
                }
                u.contrast = Some(p.parse_u32_range(0, 200, "contrast must be in 0..=200")?);
            }
            "saturation" => {
                if u.saturation.is_some() {
                    return Err("duplicate key: saturation");
                }
                u.saturation = Some(p.parse_u32_range(0, 200, "saturation must be in 0..=200")?);
            }
            "sharpness" => {
                if u.sharpness.is_some() {
                    return Err("duplicate key: sharpness");
                }
                u.sharpness = Some(p.parse_u32_range(0, 200, "sharpness must be in 0..=200")?);
            }
            "nr_2d" => {
                if u.nr_2d.is_some() {
                    return Err("duplicate key: nr_2d");
                }
                u.nr_2d = Some(p.parse_u32_range(0, 200, "nr_2d must be in 0..=200")?);
            }
            "nr_3d" => {
                if u.nr_3d.is_some() {
                    return Err("duplicate key: nr_3d");
                }
                u.nr_3d = Some(p.parse_u32_range(0, 200, "nr_3d must be in 0..=200")?);
            }
            "mirror" => {
                if u.mirror.is_some() {
                    return Err("duplicate key: mirror");
                }
                u.mirror = Some(p.parse_bool("mirror must be boolean")?);
            }
            "flip" => {
                if u.flip.is_some() {
                    return Err("duplicate key: flip");
                }
                u.flip = Some(p.parse_bool("flip must be boolean")?);
            }
            "anti_flicker" => {
                if u.anti_flicker.is_some() {
                    return Err("duplicate key: anti_flicker");
                }
                let s = p.parse_string()?;
                u.anti_flicker = Some(
                    AntiFlicker::parse(&s)
                        .ok_or("anti_flicker must be \"50hz\", \"60hz\", or \"off\"")?,
                );
            }
            "ev" => {
                if u.ev.is_some() {
                    return Err("duplicate key: ev");
                }
                u.ev = Some(p.parse_u32_range(0, 32, "ev must be in 0..=32")?);
            }
            "wdr_enable" => {
                if u.wdr_enable.is_some() {
                    return Err("duplicate key: wdr_enable");
                }
                u.wdr_enable = Some(p.parse_bool("wdr_enable must be boolean")?);
            }
            "wdr_strength" => {
                if u.wdr_strength.is_some() {
                    return Err("duplicate key: wdr_strength");
                }
                if p.try_consume_null() {
                    u.wdr_strength = Some(None);
                } else {
                    let v = p.parse_u32_range(0, 128, "wdr_strength must be null or 0..=128")?;
                    u.wdr_strength = Some(Some(v));
                }
            }
            _ => return Err("unknown key in image payload"),
        }
        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    if u.is_empty() {
        return Err("at least one image field is required");
    }
    Ok(u)
}

/// Parse `POST /api/v1/video` JSON strictly.
pub fn parse_video_update(body: &[u8]) -> Result<VideoUpdate, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut stream: Option<VideoStreamTarget> = None;
    let mut bitrate_bps: Option<u32> = None;
    let mut gop: Option<u32> = None;
    let mut fps: Option<u32> = None;
    let mut rc_mode: Option<RcModeArg> = None;

    loop {
        let key = p.next_key()?;
        match key.as_str() {
            "stream" => {
                if stream.is_some() {
                    return Err("duplicate key: stream");
                }
                stream = Some(match p.parse_string()?.as_str() {
                    "main" => VideoStreamTarget::Main,
                    "sub" => VideoStreamTarget::Sub,
                    _ => return Err("stream must be \"main\" or \"sub\""),
                });
            }
            "bitrate_bps" => {
                if bitrate_bps.is_some() {
                    return Err("duplicate key: bitrate_bps");
                }
                bitrate_bps = Some(p.parse_u32_range(
                    32_000,
                    16_000_000,
                    "bitrate_bps must be in 32000..=16000000",
                )?);
            }
            "gop" => {
                if gop.is_some() {
                    return Err("duplicate key: gop");
                }
                gop = Some(p.parse_u32_range(1, 4096, "gop must be in 1..=4096")?);
            }
            "fps" => {
                if fps.is_some() {
                    return Err("duplicate key: fps");
                }
                fps = Some(p.parse_u32_range(1, 25, "fps must be in 1..=25")?);
            }
            "rc_mode" => {
                if rc_mode.is_some() {
                    return Err("duplicate key: rc_mode");
                }
                let s = p.parse_string()?;
                rc_mode = Some(
                    RcModeArg::parse(&s).ok_or("rc_mode must be \"cbr\", \"vbr\", or \"fixqp\"")?,
                );
            }
            _ => return Err("unknown key in video payload"),
        }
        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    let stream = stream.ok_or("missing required key: stream (\"main\" or \"sub\")")?;
    if bitrate_bps.is_none() && gop.is_none() && fps.is_none() && rc_mode.is_none() {
        return Err("specify at least one of bitrate_bps, gop, fps, or rc_mode");
    }
    if stream == VideoStreamTarget::Sub
        && let Some(br) = bitrate_bps
        && br > 4_000_000
    {
        return Err("sub stream bitrate_bps must be <= 4000000");
    }

    Ok(VideoUpdate {
        stream,
        bitrate_bps,
        gop,
        fps,
        rc_mode,
    })
}

/// Parse `POST /api/v1/mask` JSON strictly:
/// `{"region":0..=7,"x":0..=3840,"y":0..=2160,"width":1..=3840,"height":1..=2160,"color_rgb":0..=16777215,"alpha":0..=255}`
/// (`color_rgb` defaults to `0`, `alpha` defaults to `255`).
pub fn parse_mask_set(body: &[u8]) -> Result<MaskSetRequest, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut region: Option<u32> = None;
    let mut x: Option<i32> = None;
    let mut y: Option<i32> = None;
    let mut width: Option<u32> = None;
    let mut height: Option<u32> = None;
    let mut color_rgb: Option<u32> = None;
    let mut alpha: Option<u32> = None;

    loop {
        let key = p.next_key()?;
        match key.as_str() {
            "region" => {
                if region.is_some() {
                    return Err("duplicate key: region");
                }
                region = Some(p.parse_u32_range(0, 7, "region must be in 0..=7")?);
            }
            "x" => {
                if x.is_some() {
                    return Err("duplicate key: x");
                }
                x = Some(p.parse_u32_range(0, 3840, "x must be in 0..=3840")? as i32);
            }
            "y" => {
                if y.is_some() {
                    return Err("duplicate key: y");
                }
                y = Some(p.parse_u32_range(0, 2160, "y must be in 0..=2160")? as i32);
            }
            "width" => {
                if width.is_some() {
                    return Err("duplicate key: width");
                }
                width = Some(p.parse_u32_range(1, 3840, "width must be in 1..=3840")?);
            }
            "height" => {
                if height.is_some() {
                    return Err("duplicate key: height");
                }
                height = Some(p.parse_u32_range(1, 2160, "height must be in 1..=2160")?);
            }
            "color_rgb" => {
                if color_rgb.is_some() {
                    return Err("duplicate key: color_rgb");
                }
                color_rgb =
                    Some(p.parse_u32_range(0, 0x00ff_ffff, "color_rgb must be in 0..=16777215")?);
            }
            "alpha" => {
                if alpha.is_some() {
                    return Err("duplicate key: alpha");
                }
                alpha = Some(p.parse_u32_range(0, 255, "alpha must be in 0..=255")?);
            }
            _ => return Err("unknown key in mask payload"),
        }
        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    let region = region.ok_or("missing required key: region (0..=7)")?;
    let x = x.ok_or("missing required key: x")?;
    let y = y.ok_or("missing required key: y")?;
    let width = width.ok_or("missing required key: width")?;
    let height = height.ok_or("missing required key: height")?;
    if x as u32 + width > 3840 || y as u32 + height > 2160 {
        return Err("mask rectangle exceeds 3840x2160 bounds");
    }

    Ok(MaskSetRequest {
        region,
        x,
        y,
        width,
        height,
        color_rgb: color_rgb.unwrap_or(0),
        alpha: alpha.unwrap_or(255),
    })
}

/// Parse `POST /api/v1/auth` JSON strictly: `{"user":"...","pass":"..."}` (`user` optional).
pub fn parse_auth_update(body: &[u8]) -> Result<AuthUpdate, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut user: Option<String> = None;
    let mut pass: Option<String> = None;

    loop {
        let key = p.next_key()?;
        match key.as_str() {
            "user" => {
                if user.is_some() {
                    return Err("duplicate key: user");
                }
                let u = p.parse_string()?;
                if u.is_empty() || u.len() > 64 || u.contains(':') || has_forbidden_ctrl(&u) {
                    return Err("invalid user (1..=64 printable chars, no ':' or control chars)");
                }
                user = Some(u);
            }
            "pass" => {
                if pass.is_some() {
                    return Err("duplicate key: pass");
                }
                let pw = p.parse_string()?;
                if pw.is_empty() || pw.len() > 128 || has_forbidden_ctrl(&pw) {
                    return Err("invalid pass (1..=128 printable chars, no control chars)");
                }
                pass = Some(pw);
            }
            _ => return Err("unknown key in auth payload"),
        }
        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    let pass = pass.ok_or("missing required key: pass")?;
    Ok(AuthUpdate { user, pass })
}

/// Parse `POST /api/v1/motion/config` JSON strictly.
pub fn parse_motion_config_update(body: &[u8]) -> Result<MotionConfigUpdate, &'static str> {
    let text = std::str::from_utf8(body).map_err(|_| "body is not valid UTF-8")?;
    let mut p = Parser::new(text.as_bytes());
    p.begin_object()?;

    let mut block_threshold: Option<u32> = None;
    let mut min_active_blocks: Option<u32> = None;
    let mut cooldown_ms: Option<u64> = None;

    loop {
        let key = p.next_key()?;
        match key.as_str() {
            "block_threshold" => {
                if block_threshold.is_some() {
                    return Err("duplicate key: block_threshold");
                }
                let v = p.parse_u64("block_threshold must be an integer in 1..=100")?;
                if !(1..=100).contains(&v) {
                    return Err("block_threshold must be in 1..=100");
                }
                block_threshold = Some(v as u32);
            }
            "min_active_blocks" => {
                if min_active_blocks.is_some() {
                    return Err("duplicate key: min_active_blocks");
                }
                let v = p.parse_u64("min_active_blocks must be an integer in 1..=64")?;
                if !(1..=64).contains(&v) {
                    return Err("min_active_blocks must be in 1..=64");
                }
                min_active_blocks = Some(v as u32);
            }
            "cooldown_ms" => {
                if cooldown_ms.is_some() {
                    return Err("duplicate key: cooldown_ms");
                }
                let v = p.parse_u64("cooldown_ms must be an integer in 0..=600000")?;
                if v > 600_000 {
                    return Err("cooldown_ms must be in 0..=600000");
                }
                cooldown_ms = Some(v);
            }
            _ => return Err("unknown key in motion config payload"),
        }
        if !p.next_separator()? {
            break;
        }
    }
    p.finish()?;

    if block_threshold.is_none() && min_active_blocks.is_none() && cooldown_ms.is_none() {
        return Err("at least one motion config field is required");
    }

    Ok(MotionConfigUpdate {
        block_threshold,
        min_active_blocks,
        cooldown_ms,
    })
}

fn has_forbidden_ctrl(s: &str) -> bool {
    s.bytes().any(|b| b < 0x20 || b == 0x7f)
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

    fn next_key(&mut self) -> Result<String, &'static str> {
        self.skip_ws();
        let key = self.parse_string()?;
        self.skip_ws();
        self.expect_byte(b':', "expected ':' after key")?;
        self.skip_ws();
        Ok(key)
    }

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

    /// Parses a JSON string supporting `\"`, `\\`, and `\/` escapes (safe for passwords).
    fn parse_string(&mut self) -> Result<String, &'static str> {
        self.expect_byte(b'"', "expected JSON string")?;
        let mut out = Vec::new();
        while let Some(b) = self.peek() {
            self.pos += 1;
            if b == b'"' {
                return String::from_utf8(out).map_err(|_| "invalid UTF-8 in string");
            }
            if b == b'\\' {
                let Some(esc) = self.peek() else {
                    return Err("unterminated escape sequence in JSON string");
                };
                self.pos += 1;
                match esc {
                    b'"' => out.push(b'"'),
                    b'\\' => out.push(b'\\'),
                    b'/' => out.push(b'/'),
                    _ => return Err("unsupported escape sequence in JSON string"),
                }
            } else if b < 0x20 {
                return Err("control character in JSON string");
            } else {
                out.push(b);
            }
        }
        Err("unterminated JSON string")
    }

    fn parse_u64(&mut self, err: &'static str) -> Result<u64, &'static str> {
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
            _ => return Err(err),
        }
        if matches!(self.peek(), Some(b'.' | b'e' | b'E')) {
            return Err(err);
        }
        let digits = std::str::from_utf8(&self.buf[start..self.pos]).map_err(|_| err)?;
        digits.parse::<u64>().map_err(|_| err)
    }

    fn parse_u32_range(
        &mut self,
        min: u32,
        max: u32,
        err: &'static str,
    ) -> Result<u32, &'static str> {
        let v = self.parse_u64(err)?;
        if v < u64::from(min) || v > u64::from(max) {
            return Err(err);
        }
        Ok(v as u32)
    }

    fn parse_bool(&mut self, err: &'static str) -> Result<bool, &'static str> {
        if self.buf[self.pos..].starts_with(b"true") {
            self.pos += 4;
            Ok(true)
        } else if self.buf[self.pos..].starts_with(b"false") {
            self.pos += 5;
            Ok(false)
        } else {
            Err(err)
        }
    }

    fn try_consume_null(&mut self) -> bool {
        if self.buf[self.pos..].starts_with(b"null") {
            self.pos += 4;
            true
        } else {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_valid_and_rejects_invalid_auth_updates() {
        assert_eq!(
            parse_auth_update(br#"{"pass":"new-s3cr3t"}"#).unwrap(),
            AuthUpdate {
                user: None,
                pass: "new-s3cr3t".to_owned(),
            }
        );
        assert_eq!(
            parse_auth_update(br#"{"user":"ops","pass":"p\"a\\s's"}"#).unwrap(),
            AuthUpdate {
                user: Some("ops".to_owned()),
                pass: "p\"a\\s's".to_owned(),
            }
        );

        let bad: &[&[u8]] = &[
            b"{}",
            br#"{"user":"admin"}"#,
            br#"{"pass":""}"#,
            br#"{"user":"bad:user","pass":"ok"}"#,
            br#"{"user":"","pass":"ok"}"#,
            br#"{"pass":"ok","extra":1}"#,
            br#"{"pass":"a","pass":"b"}"#,
            br#"{"pass":"bad\nline"}"#,
        ];
        for case in bad {
            assert!(
                parse_auth_update(case).is_err(),
                "expected error for {:?}",
                String::from_utf8_lossy(case)
            );
        }
    }

    #[test]
    fn parses_valid_and_rejects_invalid_motion_config_updates() {
        assert_eq!(
            parse_motion_config_update(
                br#"{"block_threshold":20,"min_active_blocks":3,"cooldown_ms":7500}"#
            )
            .unwrap(),
            MotionConfigUpdate {
                block_threshold: Some(20),
                min_active_blocks: Some(3),
                cooldown_ms: Some(7500),
            }
        );
        assert_eq!(
            parse_motion_config_update(br#"{"cooldown_ms":0}"#).unwrap(),
            MotionConfigUpdate {
                block_threshold: None,
                min_active_blocks: None,
                cooldown_ms: Some(0),
            }
        );

        let bad: &[&[u8]] = &[
            b"{}",
            br#"{"block_threshold":0}"#,
            br#"{"block_threshold":101}"#,
            br#"{"min_active_blocks":0}"#,
            br#"{"min_active_blocks":65}"#,
            br#"{"cooldown_ms":600001}"#,
            br#"{"cooldown_ms":-1}"#,
            br#"{"block_threshold":15.5}"#,
            br#"{"unknown":1}"#,
        ];
        for case in bad {
            assert!(
                parse_motion_config_update(case).is_err(),
                "expected error for {:?}",
                String::from_utf8_lossy(case)
            );
        }
    }

    #[test]
    fn parses_valid_and_rejects_invalid_image_video_and_mask_payloads() {
        let img = parse_image_update(
            br#"{"brightness":120,"mirror":true,"anti_flicker":"60hz","ev":20,"wdr_enable":true,"wdr_strength":64}"#,
        )
        .unwrap();
        assert_eq!(img.brightness, Some(120));
        assert_eq!(img.mirror, Some(true));
        assert_eq!(img.anti_flicker, Some(AntiFlicker::Hz60));
        assert_eq!(img.ev, Some(20));
        assert_eq!(img.wdr_enable, Some(true));
        assert_eq!(img.wdr_strength, Some(Some(64)));

        let img_auto = parse_image_update(br#"{"wdr_strength":null}"#).unwrap();
        assert_eq!(img_auto.wdr_strength, Some(None));

        assert!(parse_image_update(b"{}").is_err());
        assert!(parse_image_update(br#"{"brightness":201}"#).is_err());
        assert!(parse_image_update(br#"{"ev":33}"#).is_err());
        assert!(parse_image_update(br#"{"wdr_strength":129}"#).is_err());
        assert!(parse_image_update(br#"{"anti_flicker":"75hz"}"#).is_err());

        let vid = parse_video_update(
            br#"{"stream":"main","bitrate_bps":5000000,"gop":50,"fps":20,"rc_mode":"vbr"}"#,
        )
        .unwrap();
        assert_eq!(vid.stream, VideoStreamTarget::Main);
        assert_eq!(vid.bitrate_bps, Some(5_000_000));
        assert_eq!(vid.rc_mode, Some(RcModeArg::Vbr));
        assert!(parse_video_update(br#"{"stream":"main"}"#).is_err());
        assert!(parse_video_update(br#"{"stream":"sub","bitrate_bps":5000000}"#).is_err());
        assert!(parse_video_update(br#"{"stream":"main","fps":26}"#).is_err());

        let mask = parse_mask_set(
            br#"{"region":2,"x":100,"y":200,"width":400,"height":300,"color_rgb":255,"alpha":200}"#,
        )
        .unwrap();
        assert_eq!(mask.region, 2);
        assert_eq!(mask.alpha, 200);
        let mask_defaults =
            parse_mask_set(br#"{"region":0,"x":0,"y":0,"width":10,"height":10}"#).unwrap();
        assert_eq!(mask_defaults.color_rgb, 0);
        assert_eq!(mask_defaults.alpha, 255);
        assert!(parse_mask_set(br#"{"region":8,"x":0,"y":0,"width":10,"height":10}"#).is_err());
        assert!(parse_mask_set(br#"{"region":0,"x":3800,"y":0,"width":100,"height":10}"#).is_err());
    }
}
