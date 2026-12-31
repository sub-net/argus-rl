//! Public domain types and `OnvifBackend` trait for `onvif-lite`.

use std::time::SystemTime;

use crate::auth::OnvifCredentials;

/// ONVIF Device service endpoint path.
pub const ONVIF_DEVICE_PATH: &str = "/onvif/device_service";
/// ONVIF Media service endpoint path.
pub const ONVIF_MEDIA_PATH: &str = "/onvif/media_service";
/// ONVIF PTZ service endpoint path.
pub const ONVIF_PTZ_PATH: &str = "/onvif/ptz_service";

/// Incoming HTTP-over-SOAP request context passed into [`crate::OnvifService::handle_http`].
#[derive(Debug, Clone, Copy)]
pub struct OnvifRequest<'a> {
    /// Request path (e.g. `"/onvif/device_service"`).
    pub path: &'a str,
    /// HTTP `Host` header value (e.g. `"192.0.2.10:8080"` or `"[2001:db8::10]:8080"`).
    pub host: &'a str,
    /// HTTP `Content-Type` header value, if present.
    pub content_type: Option<&'a str>,
    /// HTTP `SOAPAction` header value, if present.
    pub soap_action: Option<&'a str>,
    /// HTTP `Authorization` header value, if present.
    pub authorization: Option<&'a str>,
    /// Raw UTF-8 SOAP XML request payload.
    pub body: &'a [u8],
}

/// Outgoing HTTP SOAP response produced by [`crate::OnvifService::handle_http`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OnvifResponse {
    pub status: u16,
    pub content_type: &'static str,
    pub www_authenticate: Option<&'static str>,
    pub body: String,
}

/// Static device identity returned by `GetDeviceInformation` and `GetScopes`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceInfo {
    pub manufacturer: String,
    pub model: String,
    pub firmware_version: String,
    pub serial_number: String,
    pub hardware_id: String,
}

/// Network interface description returned by `GetNetworkInterfaces`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetworkInterfaceInfo {
    pub token: String,
    pub name: String,
    pub hw_address: String,
    pub ipv4_address: Option<String>,
    pub ipv4_prefix_len: u8,
    pub dhcp: bool,
}

/// ONVIF video encoder codec type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OnvifVideoEncoding {
    H265,
    H264,
}

impl OnvifVideoEncoding {
    #[inline]
    pub const fn as_onvif_str(self) -> &'static str {
        match self {
            Self::H265 => "H265",
            Self::H264 => "H264",
        }
    }

    /// XSD-compliant `tt:VideoEncoding` enum for ONVIF Media v10 (Profile S), which
    /// permits only `JPEG | MPEG4 | H264` (`H265` belongs to Media2 / Profile T; RTSP
    /// SDP carries the actual wire codec).
    #[inline]
    pub const fn as_media_v10_str(self) -> &'static str {
        match self {
            Self::H265 | Self::H264 => "H264",
        }
    }
}

/// Video encoder parameters for an ONVIF Media profile.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VideoEncoderConfig {
    pub token: String,
    pub name: String,
    pub encoding: OnvifVideoEncoding,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub gop: u32,
    pub bitrate_kbps: u32,
    /// RTSP stream path (e.g. `"/main"` or `"/sub"`).
    pub rtsp_path: String,
    /// RTSP port (default `554`).
    pub rtsp_port: u16,
}

/// Audio encoder parameters for an ONVIF Media profile (AAC-LC).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AudioEncoderConfig {
    pub token: String,
    pub name: String,
    pub sample_rate_hz: u32,
    pub bitrate_kbps: u32,
    pub channels: u8,
}

/// Complete ONVIF Profile S media profile (video + optional audio).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MediaProfile {
    pub token: String,
    pub name: String,
    pub video_source_token: String,
    pub video_encoder: VideoEncoderConfig,
    pub audio_encoder: Option<AudioEncoderConfig>,
    /// HTTP snapshot path served on the same HTTP port (e.g. `"/snapshot.jpg"`).
    pub snapshot_path: String,
}

/// Hardware PTZ capability advertisement (drives `GetCapabilities` / `GetServices` / `/onvif/ptz_service`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PtzCapabilities {
    pub supported: bool,
    pub has_pan_tilt: bool,
    pub has_zoom: bool,
    pub pan_range: (f32, f32),
    pub tilt_range: (f32, f32),
    pub zoom_range: (f32, f32),
}

impl PtzCapabilities {
    pub const fn none() -> Self {
        Self {
            supported: false,
            has_pan_tilt: false,
            has_zoom: false,
            pan_range: (-1.0, 1.0),
            tilt_range: (-1.0, 1.0),
            zoom_range: (0.0, 1.0),
        }
    }

    pub const fn full() -> Self {
        Self {
            supported: true,
            has_pan_tilt: true,
            has_zoom: true,
            pan_range: (-1.0, 1.0),
            tilt_range: (-1.0, 1.0),
            zoom_range: (0.0, 1.0),
        }
    }
}

/// Normalized PTZ position & motion status returned by `GetStatus`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PtzPosition {
    pub pan: f32,
    pub tilt: f32,
    pub zoom: f32,
    pub pan_tilt_moving: bool,
    pub zoom_moving: bool,
}

/// Error returned by [`OnvifBackend`] implementations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OnvifError {
    NotSupported,
    InvalidArg(String),
    Internal(String),
}

/// Hardware/daemon bridge implemented by `argus-rl` (and mockable in tests).
pub trait OnvifBackend: Send + Sync {
    /// Current ONVIF credentials. Returning `None` fails closed (`401 NotAuthorized`)
    /// for all authenticated actions (everything except `GetSystemDateAndTime`).
    fn credentials(&self) -> Option<OnvifCredentials>;

    /// Static hardware/firmware identity for `GetDeviceInformation`.
    fn device_info(&self) -> DeviceInfo;

    /// Camera hostname for `GetHostname`.
    fn hostname(&self) -> String;

    /// Active network interfaces for `GetNetworkInterfaces`.
    fn network_interfaces(&self) -> Vec<NetworkInterfaceInfo>;

    /// ONVIF Profile S scopes for `GetScopes`.
    fn scopes(&self) -> Vec<String> {
        let info = self.device_info();
        let mut scopes = vec![
            "onvif://www.onvif.org/Profile/Streaming".to_owned(),
            "onvif://www.onvif.org/type/NetworkVideoTransmitter".to_owned(),
            "onvif://www.onvif.org/type/video_encoder".to_owned(),
            format!(
                "onvif://www.onvif.org/name/{}",
                info.model.replace(' ', "_")
            ),
            format!(
                "onvif://www.onvif.org/hardware/{}",
                info.hardware_id.replace(' ', "_")
            ),
        ];
        if self.ptz_capabilities().supported {
            scopes.push("onvif://www.onvif.org/type/ptz".to_owned());
        }
        scopes
    }

    /// Configured media profiles (e.g. `profile_main` 4K H.265 + `profile_sub` 640×360 H.264).
    fn media_profiles(&self) -> Vec<MediaProfile>;

    /// Request graceful system reboot (`SystemReboot`, authenticated).
    fn system_reboot(&self) -> Result<String, OnvifError>;

    /// Advertised PTZ capabilities (default: disabled / non-PTZ camera).
    fn ptz_capabilities(&self) -> PtzCapabilities {
        PtzCapabilities::none()
    }

    /// Read current PTZ position & move state (`GetStatus`).
    fn ptz_status(&self) -> Result<PtzPosition, OnvifError> {
        Err(OnvifError::NotSupported)
    }

    /// Start continuous PTZ motion (`ContinuousMove`, normalized `-1.0..=1.0` velocities).
    fn ptz_continuous_move(
        &self,
        _pan_vel: f32,
        _tilt_vel: f32,
        _zoom_vel: f32,
    ) -> Result<(), OnvifError> {
        Err(OnvifError::NotSupported)
    }

    /// Move to absolute normalized PTZ coordinates (`AbsoluteMove`).
    fn ptz_absolute_move(
        &self,
        _pan: Option<f32>,
        _tilt: Option<f32>,
        _zoom: Option<f32>,
    ) -> Result<(), OnvifError> {
        Err(OnvifError::NotSupported)
    }

    /// Stop active pan/tilt and/or zoom movement (`Stop`).
    fn ptz_stop(&self, _stop_pan_tilt: bool, _stop_zoom: bool) -> Result<(), OnvifError> {
        Err(OnvifError::NotSupported)
    }

    /// Current UTC wall clock (overridable in tests).
    fn now_utc(&self) -> SystemTime {
        SystemTime::now()
    }
}
