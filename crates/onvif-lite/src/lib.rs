//! Lightweight pure-`std` ONVIF Profile S SOAP library for `argus-rl`.
//!
//! Zero external dependencies. Supports SOAP 1.2 (`application/soap+xml`) and SOAP 1.1
//! (`text/xml`), OASIS WS-Security `UsernameToken` (`PasswordDigest` with replay/skew
//! protection + `PasswordText`) and HTTP Basic auth (fail-closed), plus:
//! - Device service (`/onvif/device_service`)
//! - Media service (`/onvif/media_service`)
//! - Capability-gated PTZ service (`/onvif/ptz_service`)

pub mod auth;
pub mod crypto;
mod soap;
pub mod types;
pub mod xml;

use std::sync::Arc;
use std::time::UNIX_EPOCH;

pub use auth::{
    DEFAULT_MAX_NONCE_CACHE, DEFAULT_WS_SKEW_SECS, NonceReplayCache, OnvifCredentials,
    WsSecurityConfig, compute_password_digest, parse_iso8601_utc, unix_to_utc_ymdhms,
    verify_http_basic, verify_onvif_auth,
};
pub use crypto::{Sha1, base64_decode, base64_encode, ct_eq, sha1};
pub use types::{
    AudioEncoderConfig, DeviceInfo, MediaProfile, NetworkInterfaceInfo, ONVIF_DEVICE_PATH,
    ONVIF_MEDIA_PATH, ONVIF_PTZ_PATH, OnvifBackend, OnvifError, OnvifRequest, OnvifResponse,
    OnvifVideoEncoding, PtzCapabilities, PtzPosition, VideoEncoderConfig,
};
pub use xml::{MAX_SOAP_BODY_BYTES, SoapVersion, xml_escape};

/// Stateless-per-request ONVIF Profile S dispatcher holding a shared backend and bounded
/// WS-Security nonce replay cache.
pub struct OnvifService<B: OnvifBackend> {
    backend: Arc<B>,
    ws_cfg: WsSecurityConfig,
    replay_cache: NonceReplayCache,
}

impl<B: OnvifBackend> OnvifService<B> {
    /// Create an `OnvifService` with default WS-Security replay/skew settings (5 min window).
    pub fn new(backend: Arc<B>) -> Self {
        Self::with_config(backend, WsSecurityConfig::default())
    }

    /// Create an `OnvifService` with custom WS-Security replay/skew settings.
    pub fn with_config(backend: Arc<B>, ws_cfg: WsSecurityConfig) -> Self {
        Self {
            backend,
            ws_cfg,
            replay_cache: NonceReplayCache::new(ws_cfg),
        }
    }

    /// Access the underlying backend.
    pub fn backend(&self) -> &B {
        &self.backend
    }

    /// Dispatch an HTTP `POST` request targeting `/onvif/{device,media,ptz}_service`.
    pub fn handle_http(&self, req: &OnvifRequest<'_>) -> OnvifResponse {
        let path = req.path.split('?').next().unwrap_or(req.path);
        let service = match path {
            ONVIF_DEVICE_PATH => ServiceKind::Device,
            ONVIF_MEDIA_PATH => ServiceKind::Media,
            ONVIF_PTZ_PATH => ServiceKind::Ptz,
            _ => {
                let ver = xml::detect_soap_version("", req.content_type);
                return soap::soap_fault(
                    ver,
                    true,
                    "ter:ActionNotSupported",
                    "Unknown ONVIF service endpoint",
                    Some(404),
                );
            }
        };

        if req.body.len() > MAX_SOAP_BODY_BYTES {
            let ver = xml::detect_soap_version("", req.content_type);
            return soap::soap_fault(
                ver,
                true,
                "ter:WellFormed",
                "SOAP body exceeds maximum allowed size",
                Some(413),
            );
        }

        let Ok(raw_xml) = std::str::from_utf8(req.body) else {
            let ver = xml::detect_soap_version("", req.content_type);
            return soap::soap_fault(ver, true, "ter:WellFormed", "Invalid UTF-8 XML body", None);
        };

        let clean = xml::strip_comments_and_pis(raw_xml);
        let ver = xml::detect_soap_version(&clean, req.content_type);

        let Some(envelope_inner) = xml::find_element_inner(&clean, "Envelope") else {
            return soap::soap_fault(ver, true, "ter:WellFormed", "Missing SOAP Envelope", None);
        };
        let Some(body_inner) = xml::find_element_inner(envelope_inner, "Body") else {
            return soap::soap_fault(ver, true, "ter:WellFormed", "Missing SOAP Body", None);
        };
        let Some((action, _, action_xml)) = xml::first_child_element(body_inner) else {
            return soap::soap_fault(ver, true, "ter:WellFormed", "Empty SOAP Body", None);
        };

        // ONVIF Core Spec §5.12.2: `GetSystemDateAndTime` MUST be accessible unauthenticated
        // so clients can synchronize clocks before building WS-Security `PasswordDigest`.
        let is_unauth_allowed = service == ServiceKind::Device && action == "GetSystemDateAndTime";

        if !is_unauth_allowed {
            let soap_header = xml::find_element_inner(envelope_inner, "Header");
            let now_unix = self
                .backend
                .now_utc()
                .duration_since(UNIX_EPOCH)
                .map_or(0, |d| d.as_secs());
            let creds = self.backend.credentials();
            let authorized = auth::verify_onvif_auth(
                creds.as_ref(),
                soap_header,
                req.authorization,
                now_unix,
                self.ws_cfg,
                &self.replay_cache,
            );
            if !authorized {
                return soap::fault_not_authorized(ver);
            }
        }

        let http_host = soap::resolve_http_host(self.backend.as_ref(), req.host);
        match service {
            ServiceKind::Device => {
                soap::dispatch_device(self.backend.as_ref(), ver, &http_host, action, action_xml)
            }
            ServiceKind::Media => {
                soap::dispatch_media(self.backend.as_ref(), ver, &http_host, action, action_xml)
            }
            ServiceKind::Ptz => soap::dispatch_ptz(self.backend.as_ref(), ver, action, action_xml),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ServiceKind {
    Device,
    Media,
    Ptz,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::{Duration, SystemTime};

    #[derive(Debug, Default)]
    struct PtzLog {
        continuous: Vec<(f32, f32, f32)>,
        absolute: Vec<(Option<f32>, Option<f32>, Option<f32>)>,
        stops: Vec<(bool, bool)>,
    }

    struct MockOnvifBackend {
        creds: Option<OnvifCredentials>,
        ptz: PtzCapabilities,
        now: SystemTime,
        reboots: AtomicUsize,
        ptz_log: Mutex<PtzLog>,
    }

    impl MockOnvifBackend {
        fn fixed_camera(creds: Option<OnvifCredentials>) -> Self {
            Self {
                creds,
                ptz: PtzCapabilities::none(),
                now: UNIX_EPOCH + Duration::from_secs(1_798_704_000), // 2026-12-31T08:00:00Z
                reboots: AtomicUsize::new(0),
                ptz_log: Mutex::new(PtzLog::default()),
            }
        }

        fn ptz_camera(creds: Option<OnvifCredentials>) -> Self {
            let mut m = Self::fixed_camera(creds);
            m.ptz = PtzCapabilities::full();
            m
        }
    }

    impl OnvifBackend for MockOnvifBackend {
        fn credentials(&self) -> Option<OnvifCredentials> {
            self.creds.clone()
        }

        fn device_info(&self) -> DeviceInfo {
            DeviceInfo {
                manufacturer: "argus-rl".to_owned(),
                model: "IPCam-8MP".to_owned(),
                firmware_version: "0.6.0".to_owned(),
                serial_number: "020000000001".to_owned(),
                hardware_id: "NA51089".to_owned(),
            }
        }

        fn hostname(&self) -> String {
            "ipcam-test".to_owned()
        }

        fn network_interfaces(&self) -> Vec<NetworkInterfaceInfo> {
            vec![NetworkInterfaceInfo {
                token: "eth0".to_owned(),
                name: "eth0".to_owned(),
                hw_address: "02:00:00:00:00:01".to_owned(),
                ipv4_address: Some("192.0.2.10".to_owned()),
                ipv4_prefix_len: 24,
                dhcp: true,
            }]
        }

        fn media_profiles(&self) -> Vec<MediaProfile> {
            vec![
                MediaProfile {
                    token: "profile_main".to_owned(),
                    name: "MainStream".to_owned(),
                    video_source_token: "video_source_0".to_owned(),
                    video_encoder: VideoEncoderConfig {
                        token: "venc_main".to_owned(),
                        name: "MainH265".to_owned(),
                        encoding: OnvifVideoEncoding::H265,
                        width: 3840,
                        height: 2160,
                        fps: 25,
                        gop: 50,
                        bitrate_kbps: 4000,
                        rtsp_path: "/main".to_owned(),
                        rtsp_port: 554,
                    },
                    audio_encoder: Some(AudioEncoderConfig {
                        token: "aenc_0".to_owned(),
                        name: "AudioAAC".to_owned(),
                        sample_rate_hz: 16_000,
                        bitrate_kbps: 64,
                        channels: 1,
                    }),
                    snapshot_path: "/snapshot.jpg".to_owned(),
                },
                MediaProfile {
                    token: "profile_sub".to_owned(),
                    name: "SubStream".to_owned(),
                    video_source_token: "video_source_0".to_owned(),
                    video_encoder: VideoEncoderConfig {
                        token: "venc_sub".to_owned(),
                        name: "SubH264".to_owned(),
                        encoding: OnvifVideoEncoding::H264,
                        width: 640,
                        height: 360,
                        fps: 7,
                        gop: 14,
                        bitrate_kbps: 384,
                        rtsp_path: "/sub".to_owned(),
                        rtsp_port: 554,
                    },
                    audio_encoder: None,
                    snapshot_path: "/snapshot.jpg".to_owned(),
                },
            ]
        }

        fn system_reboot(&self) -> Result<String, OnvifError> {
            self.reboots.fetch_add(1, Ordering::SeqCst);
            Ok("Rebooting".to_owned())
        }

        fn ptz_capabilities(&self) -> PtzCapabilities {
            self.ptz
        }

        fn ptz_status(&self) -> Result<PtzPosition, OnvifError> {
            if !self.ptz.supported {
                return Err(OnvifError::NotSupported);
            }
            Ok(PtzPosition {
                pan: 0.25,
                tilt: -0.5,
                zoom: 0.125,
                pan_tilt_moving: false,
                zoom_moving: true,
            })
        }

        fn ptz_continuous_move(
            &self,
            pan_vel: f32,
            tilt_vel: f32,
            zoom_vel: f32,
        ) -> Result<(), OnvifError> {
            self.ptz_log
                .lock()
                .unwrap()
                .continuous
                .push((pan_vel, tilt_vel, zoom_vel));
            Ok(())
        }

        fn ptz_absolute_move(
            &self,
            pan: Option<f32>,
            tilt: Option<f32>,
            zoom: Option<f32>,
        ) -> Result<(), OnvifError> {
            self.ptz_log
                .lock()
                .unwrap()
                .absolute
                .push((pan, tilt, zoom));
            Ok(())
        }

        fn ptz_stop(&self, stop_pan_tilt: bool, stop_zoom: bool) -> Result<(), OnvifError> {
            self.ptz_log
                .lock()
                .unwrap()
                .stops
                .push((stop_pan_tilt, stop_zoom));
            Ok(())
        }

        fn now_utc(&self) -> SystemTime {
            self.now
        }
    }

    fn soap12(header: &str, body: &str) -> Vec<u8> {
        format!(
            r#"<?xml version="1.0" encoding="UTF-8"?><s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope" xmlns:tds="http://www.onvif.org/ver10/device/wsdl" xmlns:trt="http://www.onvif.org/ver10/media/wsdl" xmlns:tptz="http://www.onvif.org/ver20/ptz/wsdl" xmlns:tt="http://www.onvif.org/ver10/schema"><s:Header>{header}</s:Header><s:Body>{body}</s:Body></s:Envelope>"#
        )
        .into_bytes()
    }

    fn soap11(header: &str, body: &str) -> Vec<u8> {
        format!(
            r#"<?xml version="1.0" encoding="UTF-8"?><soapenv:Envelope xmlns:soapenv="http://schemas.xmlsoap.org/soap/envelope/" xmlns:tds="http://www.onvif.org/ver10/device/wsdl"><soapenv:Header>{header}</soapenv:Header><soapenv:Body>{body}</soapenv:Body></soapenv:Envelope>"#
        )
        .into_bytes()
    }

    fn ws_digest_header(user: &str, pass: &str, nonce: &[u8], created: &str) -> String {
        let digest = compute_password_digest(nonce, created, pass);
        let nonce_b64 = base64_encode(nonce);
        format!(
            r#"<wsse:Security xmlns:wsse="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-secext-1.0.xsd" xmlns:wsu="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-utility-1.0.xsd"><wsse:UsernameToken><wsse:Username>{user}</wsse:Username><wsse:Password Type="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-username-token-profile-1.0#PasswordDigest">{digest}</wsse:Password><wsse:Nonce>{nonce_b64}</wsse:Nonce><wsu:Created>{created}</wsu:Created></wsse:UsernameToken></wsse:Security>"#
        )
    }

    #[test]
    fn get_system_date_and_time_works_unauthenticated_in_soap12_and_soap11() {
        // Even with NO credentials configured, GetSystemDateAndTime MUST succeed per ONVIF spec,
        // while every other action MUST fail closed with 401 NotAuthorized.
        let svc = OnvifService::new(Arc::new(MockOnvifBackend::fixed_camera(None)));

        let body12 = soap12("", "<tds:GetSystemDateAndTime/>");
        let r12 = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("application/soap+xml; charset=utf-8"),
            soap_action: None,
            authorization: None,
            body: &body12,
        });
        assert_eq!(r12.status, 200);
        assert_eq!(r12.content_type, "application/soap+xml; charset=utf-8");
        assert!(r12.body.contains("<tt:Year>2026</tt:Year>"));
        assert!(r12.body.contains("<tt:Month>12</tt:Month>"));
        assert!(r12.body.contains("<tt:Day>31</tt:Day>"));

        // SOAP 1.1 text/xml
        let body11 = soap11("", "<tds:GetSystemDateAndTime/>");
        let r11 = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("text/xml; charset=utf-8"),
            soap_action: None,
            authorization: None,
            body: &body11,
        });
        assert_eq!(r11.status, 200);
        assert_eq!(r11.content_type, "text/xml; charset=utf-8");
        assert!(
            r11.body
                .contains("http://schemas.xmlsoap.org/soap/envelope/")
        );

        // Authenticated action fails closed when credentials are None
        let info_body = soap12("", "<tds:GetDeviceInformation/>");
        let r_unauth = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("application/soap+xml"),
            soap_action: None,
            authorization: Some("Basic YWRtaW46c2VjcmV0"),
            body: &info_body,
        });
        assert_eq!(r_unauth.status, 401);
        assert!(r_unauth.body.contains("ter:NotAuthorized"));
        assert_eq!(r_unauth.www_authenticate, Some("Basic realm=\"argus-rl\""));
    }

    #[test]
    fn device_and_media_profile_s_conformance_without_ptz() {
        let creds = OnvifCredentials::new("admin", "secret");
        let backend = Arc::new(MockOnvifBackend::fixed_camera(Some(creds)));
        let svc = OnvifService::new(Arc::clone(&backend));
        let auth_basic = "Basic YWRtaW46c2VjcmV0";

        let call = |path: &str, host: &str, xml_body: &[u8]| {
            svc.handle_http(&OnvifRequest {
                path,
                host,
                content_type: Some("application/soap+xml; charset=utf-8"),
                soap_action: None,
                authorization: Some(auth_basic),
                body: xml_body,
            })
        };

        // WS-Security PasswordDigest works for GetDeviceInformation (no Basic header)
        let hdr = ws_digest_header("admin", "secret", b"nonce-dev-0001", "2026-12-31T08:00:00Z");
        let r_info = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("application/soap+xml"),
            soap_action: None,
            authorization: None,
            body: &soap12(&hdr, "<tds:GetDeviceInformation/>"),
        });
        assert_eq!(r_info.status, 200);
        assert!(
            r_info
                .body
                .contains("<tds:Manufacturer>argus-rl</tds:Manufacturer>")
        );
        assert!(
            r_info
                .body
                .contains("<tds:FirmwareVersion>0.6.0</tds:FirmwareVersion>")
        );

        // GetCapabilities omits PTZ when camera has no PTZ
        let r_cap = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<tds:GetCapabilities><tds:Category>All</tds:Category></tds:GetCapabilities>",
            ),
        );
        assert_eq!(r_cap.status, 200);
        assert!(
            r_cap
                .body
                .contains("http://192.0.2.10:8080/onvif/device_service")
        );
        assert!(
            r_cap
                .body
                .contains("http://192.0.2.10:8080/onvif/media_service")
        );
        assert!(!r_cap.body.contains("/onvif/ptz_service"));

        // GetServices omits PTZ on fixed camera & matches GetServiceCapabilities (DEVICE-1-1-19)
        let r_svc = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<tds:GetServices><tds:IncludeCapability>true</tds:IncludeCapability></tds:GetServices>",
            ),
        );
        assert_eq!(r_svc.status, 200);
        assert!(!r_svc.body.contains("ver20/ptz/wsdl"));

        let r_dev_caps = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:GetServiceCapabilities/>"),
        );
        assert_eq!(r_dev_caps.status, 200);
        let dev_caps_inner = r_dev_caps
            .body
            .split("<tds:GetServiceCapabilitiesResponse>")
            .nth(1)
            .unwrap()
            .split("</tds:GetServiceCapabilitiesResponse>")
            .next()
            .unwrap();
        assert!(
            r_svc.body.contains(dev_caps_inner),
            "Device GetServices embedded caps must match GetServiceCapabilities"
        );

        let r_media_caps = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12("", "<trt:GetServiceCapabilities/>"),
        );
        assert_eq!(r_media_caps.status, 200);
        let media_caps_inner = r_media_caps
            .body
            .split("<trt:GetServiceCapabilitiesResponse>")
            .nth(1)
            .unwrap()
            .split("</trt:GetServiceCapabilitiesResponse>")
            .next()
            .unwrap();
        assert!(
            r_svc.body.contains(media_caps_inner),
            "Media GetServices embedded caps must match GetServiceCapabilities"
        );

        // GetDNS & GetNTP (LOCAL-NETWORK-GET-DNS / LOCAL-NETWORK-GET-NTP)
        let r_dns = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:GetDNS/>"),
        );
        assert_eq!(r_dns.status, 200);
        assert!(r_dns.body.contains("<tt:FromDHCP>true</tt:FromDHCP>"));

        let r_ntp = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:GetNTP/>"),
        );
        assert_eq!(r_ntp.status, 200);
        assert!(r_ntp.body.contains("<tt:FromDHCP>true</tt:FromDHCP>"));

        // GetScopes, GetHostname, GetNetworkInterfaces, SystemReboot
        let r_scopes = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:GetScopes/>"),
        );
        assert_eq!(r_scopes.status, 200);
        assert!(
            r_scopes
                .body
                .contains("onvif://www.onvif.org/Profile/Streaming")
        );
        assert!(!r_scopes.body.contains("type/ptz"));

        let r_host = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:GetHostname/>"),
        );
        assert_eq!(r_host.status, 200);
        assert!(r_host.body.contains("<tt:Name>ipcam-test</tt:Name>"));

        let r_net = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:GetNetworkInterfaces/>"),
        );
        assert_eq!(r_net.status, 200);
        assert!(
            r_net
                .body
                .contains("<tt:HwAddress>02:00:00:00:00:01</tt:HwAddress>")
        );
        assert!(r_net.body.contains("<tt:Address>192.0.2.10</tt:Address>"));

        let r_reb = call(
            ONVIF_DEVICE_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tds:SystemReboot/>"),
        );
        assert_eq!(r_reb.status, 200);
        assert_eq!(backend.reboots.load(Ordering::SeqCst), 1);

        // Media: GetProfiles, GetProfile, GetStreamUri (IPv4 & IPv6!), GetSnapshotUri, sources/configs
        let r_profs = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12("", "<trt:GetProfiles/>"),
        );
        assert_eq!(r_profs.status, 200);
        assert!(r_profs.body.contains("token=\"profile_main\""));
        assert!(r_profs.body.contains("token=\"profile_sub\""));
        // Media v10 XSD `tt:VideoEncoding` permits only JPEG | MPEG4 | H264 (never H265).
        assert!(!r_profs.body.contains("<tt:Encoding>H265</tt:Encoding>"));
        assert!(r_profs.body.contains("<tt:Encoding>H264</tt:Encoding>"));
        assert!(
            r_profs
                .body
                .contains("<tt:H264Profile>Main</tt:H264Profile>")
        );
        assert!(r_profs.body.contains("<tt:Encoding>AAC</tt:Encoding>"));
        assert!(!r_profs.body.contains("PTZConfiguration"));

        // Singular GetVideoEncoderConfiguration (LOCAL-MEDIA-S-ENCODER-CONFIG-CONSISTENT)
        let r_vec = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<trt:GetVideoEncoderConfiguration><trt:ConfigurationToken>venc_main</trt:ConfigurationToken></trt:GetVideoEncoderConfiguration>",
            ),
        );
        assert_eq!(r_vec.status, 200);
        assert!(r_vec.body.contains("token=\"venc_main\""));
        assert!(r_vec.body.contains("<tt:Width>3840</tt:Width>"));
        assert!(r_vec.body.contains("<tt:Encoding>H264</tt:Encoding>"));

        let r_vec_miss = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<trt:GetVideoEncoderConfiguration><trt:ConfigurationToken>missing</trt:ConfigurationToken></trt:GetVideoEncoderConfiguration>",
            ),
        );
        assert_eq!(r_vec_miss.status, 400);
        assert!(r_vec_miss.body.contains("ter:NoConfig"));

        let r_bad_prof = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<trt:GetProfile><trt:ProfileToken>nope</trt:ProfileToken></trt:GetProfile>",
            ),
        );
        assert_eq!(r_bad_prof.status, 400);
        assert!(r_bad_prof.body.contains("ter:NoProfile"));

        let r_uri_v4 = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<trt:GetStreamUri><trt:ProfileToken>profile_main</trt:ProfileToken></trt:GetStreamUri>",
            ),
        );
        assert_eq!(r_uri_v4.status, 200);
        assert!(
            r_uri_v4
                .body
                .contains("<tt:Uri>rtsp://192.0.2.10:554/main</tt:Uri>")
        );

        let r_uri_v6 = call(
            ONVIF_MEDIA_PATH,
            "[2001:db8::10]:8080",
            &soap12(
                "",
                "<trt:GetStreamUri><trt:ProfileToken>profile_sub</trt:ProfileToken></trt:GetStreamUri>",
            ),
        );
        assert_eq!(r_uri_v6.status, 200);
        assert!(
            r_uri_v6
                .body
                .contains("<tt:Uri>rtsp://[2001:db8::10]:554/sub</tt:Uri>")
        );

        let r_snap = call(
            ONVIF_MEDIA_PATH,
            "192.0.2.10:8080",
            &soap12(
                "",
                "<trt:GetSnapshotUri><trt:ProfileToken>profile_main</trt:ProfileToken></trt:GetSnapshotUri>",
            ),
        );
        assert_eq!(r_snap.status, 200);
        assert!(
            r_snap
                .body
                .contains("<tt:Uri>http://192.0.2.10:8080/snapshot.jpg</tt:Uri>")
        );

        for action in [
            "<trt:GetVideoSources/>",
            "<trt:GetVideoSourceConfigurations/>",
            "<trt:GetVideoEncoderConfigurations/>",
            "<trt:GetVideoEncoderConfigurationOptions/>",
            "<trt:GetAudioSources/>",
            "<trt:GetAudioEncoderConfigurations/>",
        ] {
            let r = call(ONVIF_MEDIA_PATH, "192.0.2.10:8080", &soap12("", action));
            assert_eq!(r.status, 200, "Media action {action} failed: {}", r.body);
        }

        // Fixed camera rejects PTZ service calls with ActionNotSupported
        let r_ptz_nope = call(
            ONVIF_PTZ_PATH,
            "192.0.2.10:8080",
            &soap12("", "<tptz:GetNodes/>"),
        );
        assert_eq!(r_ptz_nope.status, 400);
        assert!(r_ptz_nope.body.contains("ter:ActionNotSupported"));
    }

    #[test]
    fn capability_gated_ptz_service_when_supported() {
        let creds = OnvifCredentials::new("admin", "secret");
        let backend = Arc::new(MockOnvifBackend::ptz_camera(Some(creds)));
        let svc = OnvifService::new(Arc::clone(&backend));
        let auth_basic = "Basic YWRtaW46c2VjcmV0";

        let call = |path: &str, body: &[u8]| {
            svc.handle_http(&OnvifRequest {
                path,
                host: "192.0.2.20:8080",
                content_type: Some("application/soap+xml; charset=utf-8"),
                soap_action: None,
                authorization: Some(auth_basic),
                body,
            })
        };

        // Capabilities & Services advertise PTZ
        let r_cap = call(
            ONVIF_DEVICE_PATH,
            &soap12(
                "",
                "<tds:GetCapabilities><tds:Category>All</tds:Category></tds:GetCapabilities>",
            ),
        );
        assert_eq!(r_cap.status, 200);
        assert!(
            r_cap
                .body
                .contains("http://192.0.2.20:8080/onvif/ptz_service")
        );

        let r_svc = call(ONVIF_DEVICE_PATH, &soap12("", "<tds:GetServices/>"));
        assert!(r_svc.body.contains("http://www.onvif.org/ver20/ptz/wsdl"));

        // PTZ GetServiceCapabilities, GetConfigurations, GetNodes, GetStatus
        let r_ptz_caps = call(
            ONVIF_PTZ_PATH,
            &soap12("", "<tptz:GetServiceCapabilities/>"),
        );
        assert_eq!(r_ptz_caps.status, 200);
        assert!(r_ptz_caps.body.contains("MoveStatus=\"true\""));

        let r_cfg = call(ONVIF_PTZ_PATH, &soap12("", "<tptz:GetConfigurations/>"));
        assert_eq!(r_cfg.status, 200);
        assert!(r_cfg.body.contains("token=\"ptz_cfg_0\""));

        let r_nodes = call(ONVIF_PTZ_PATH, &soap12("", "<tptz:GetNodes/>"));
        assert_eq!(r_nodes.status, 200);
        assert!(r_nodes.body.contains("token=\"ptz_node_0\""));

        let r_st = call(
            ONVIF_PTZ_PATH,
            &soap12(
                "",
                "<tptz:GetStatus><tptz:ProfileToken>profile_main</tptz:ProfileToken></tptz:GetStatus>",
            ),
        );
        assert_eq!(r_st.status, 200);
        assert!(r_st.body.contains("x=\"0.2500\" y=\"-0.5000\""));
        assert!(r_st.body.contains("<tt:Zoom>MOVING</tt:Zoom>"));

        // ContinuousMove + range check
        let r_cm = call(
            ONVIF_PTZ_PATH,
            &soap12(
                "",
                r#"<tptz:ContinuousMove><tptz:ProfileToken>profile_main</tptz:ProfileToken><tptz:Velocity><tt:PanTilt x="0.5" y="-0.25"/><tt:Zoom x="0.2"/></tptz:Velocity></tptz:ContinuousMove>"#,
            ),
        );
        assert_eq!(r_cm.status, 200);

        let r_cm_oob = call(
            ONVIF_PTZ_PATH,
            &soap12(
                "",
                r#"<tptz:ContinuousMove><tptz:ProfileToken>profile_main</tptz:ProfileToken><tptz:Velocity><tt:PanTilt x="2.5" y="0"/></tptz:Velocity></tptz:ContinuousMove>"#,
            ),
        );
        assert_eq!(r_cm_oob.status, 400);
        assert!(r_cm_oob.body.contains("ter:InvalidArgVal"));

        // AbsoluteMove + Stop (defaulting omitted PanTilt/Zoom to true)
        let r_am = call(
            ONVIF_PTZ_PATH,
            &soap12(
                "",
                r#"<tptz:AbsoluteMove><tptz:ProfileToken>profile_main</tptz:ProfileToken><tptz:Position><tt:PanTilt x="-0.5" y="0.75"/><tt:Zoom x="0.5"/></tptz:Position></tptz:AbsoluteMove>"#,
            ),
        );
        assert_eq!(r_am.status, 200);

        let r_stop = call(
            ONVIF_PTZ_PATH,
            &soap12(
                "",
                "<tptz:Stop><tptz:ProfileToken>profile_main</tptz:ProfileToken></tptz:Stop>",
            ),
        );
        assert_eq!(r_stop.status, 200);

        let log = backend.ptz_log.lock().unwrap();
        assert_eq!(log.continuous, vec![(0.5, -0.25, 0.2)]);
        assert_eq!(log.absolute, vec![(Some(-0.5), Some(0.75), Some(0.5))]);
        assert_eq!(log.stops, vec![(true, true)]);
    }

    #[test]
    fn soap11_faults_password_text_host_sanitization_and_size_bounds() {
        let creds = OnvifCredentials::new("admin", "secret");
        let svc = OnvifService::new(Arc::new(MockOnvifBackend::fixed_camera(Some(creds))));

        // SOAP 1.1 NotAuthorized -> HTTP 401 + text/xml + <faultcode>ter:NotAuthorized</faultcode>
        let r_401 = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("text/xml; charset=utf-8"),
            soap_action: None,
            authorization: None,
            body: &soap11("", "<tds:GetDeviceInformation/>"),
        });
        assert_eq!(r_401.status, 401);
        assert_eq!(r_401.content_type, "text/xml; charset=utf-8");
        assert!(
            r_401
                .body
                .contains("<faultcode>ter:NotAuthorized</faultcode>")
        );
        assert!(
            r_401
                .body
                .contains("NotAuthorized: the security token could not be authenticated"),
            "Fault reason must include OASIS WS-Security FailedAuthentication phrasing for zeep clients: {}",
            r_401.body
        );

        // Cleartext PasswordText MUST be rejected (ONVIF SECURITY-1-1-1)
        let pt_hdr = r#"<wsse:Security><wsse:UsernameToken><wsse:Username>admin</wsse:Username><wsse:Password Type="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-username-token-profile-1.0#PasswordText">secret</wsse:Password></wsse:UsernameToken></wsse:Security>"#;
        let r_pt = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("text/xml"),
            soap_action: None,
            authorization: None,
            body: &soap11(pt_hdr, "<tds:GetDeviceInformation/>"),
        });
        assert_eq!(r_pt.status, 401);
        assert!(r_pt.body.contains("ter:NotAuthorized"));

        // SOAP 1.1 Basic auth works & unknown action returns HTTP 500 ActionNotSupported
        let r_unk = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("text/xml"),
            soap_action: None,
            authorization: Some("Basic YWRtaW46c2VjcmV0"),
            body: &soap11("", "<tds:DoesNotExist/>"),
        });
        assert_eq!(r_unk.status, 500);
        assert!(
            r_unk
                .body
                .contains("<faultcode>ter:ActionNotSupported</faultcode>")
        );

        // Malicious Host header falls back to interface IPv4 (no XML/URL injection!)
        let r_host = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "evil.com\"><injected/>",
            content_type: Some("application/soap+xml"),
            soap_action: None,
            authorization: Some("Basic YWRtaW46c2VjcmV0"),
            body: &soap12("", "<tds:GetCapabilities/>"),
        });
        assert_eq!(r_host.status, 200);
        assert!(!r_host.body.contains("injected"));
        assert!(
            r_host
                .body
                .contains("http://192.0.2.10/onvif/device_service")
        );

        // Oversized body -> HTTP 413
        let big = vec![b' '; MAX_SOAP_BODY_BYTES + 1];
        let r_big = svc.handle_http(&OnvifRequest {
            path: ONVIF_DEVICE_PATH,
            host: "192.0.2.10:8080",
            content_type: Some("application/soap+xml"),
            soap_action: None,
            authorization: None,
            body: &big,
        });
        assert_eq!(r_big.status, 413);

        // Unknown path -> HTTP 404
        let r_404 = svc.handle_http(&OnvifRequest {
            path: "/onvif/unknown_service",
            host: "192.0.2.10:8080",
            content_type: Some("application/soap+xml"),
            soap_action: None,
            authorization: None,
            body: &soap12("", "<tds:GetHostname/>"),
        });
        assert_eq!(r_404.status, 404);
    }
}
