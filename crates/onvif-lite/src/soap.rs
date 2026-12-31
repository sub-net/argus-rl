//! ONVIF Profile S SOAP 1.1 / 1.2 service handlers (Device, Media, capability-gated PTZ).

use std::fmt::Write;
use std::time::UNIX_EPOCH;

use crate::auth::unix_to_utc_ymdhms;
use crate::types::{
    AudioEncoderConfig, MediaProfile, ONVIF_DEVICE_PATH, ONVIF_MEDIA_PATH, ONVIF_PTZ_PATH,
    OnvifBackend, OnvifError, OnvifResponse, PtzCapabilities, VideoEncoderConfig,
};
use crate::xml::{
    SoapVersion, extract_attr, find_element_inner, find_element_with_attrs, xml_escape,
};

const NS_TDS: &str = "http://www.onvif.org/ver10/device/wsdl";
const NS_TRT: &str = "http://www.onvif.org/ver10/media/wsdl";
const NS_TPTZ: &str = "http://www.onvif.org/ver20/ptz/wsdl";
const NS_TT: &str = "http://www.onvif.org/ver10/schema";
const NS_TER: &str = "http://www.onvif.org/ver10/error";

const PTZ_SPACE_ABS_PT: &str = "http://www.onvif.org/ver10/tptz/PanTiltSpaces/PositionGenericSpace";
const PTZ_SPACE_ABS_Z: &str = "http://www.onvif.org/ver10/tptz/ZoomSpaces/PositionGenericSpace";
const PTZ_SPACE_CONT_PT: &str =
    "http://www.onvif.org/ver10/tptz/PanTiltSpaces/VelocityGenericSpace";
const PTZ_SPACE_CONT_Z: &str = "http://www.onvif.org/ver10/tptz/ZoomSpaces/VelocityGenericSpace";

/// Build a SOAP 1.2 or SOAP 1.1 `200 OK` envelope wrapping `body_xml`.
pub fn soap_ok(ver: SoapVersion, body_xml: &str) -> OnvifResponse {
    let ptz_ns = if body_xml.contains("tptz:") {
        format!(r#" xmlns:tptz="{NS_TPTZ}""#)
    } else {
        String::new()
    };
    let body = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?><s:Envelope xmlns:s="{}" xmlns:tds="{NS_TDS}" xmlns:trt="{NS_TRT}"{ptz_ns} xmlns:tt="{NS_TT}"><s:Body>{body_xml}</s:Body></s:Envelope>"#,
        ver.envelope_ns()
    );
    OnvifResponse {
        status: 200,
        content_type: ver.content_type(),
        www_authenticate: None,
        body,
    }
}

/// Build an ONVIF-compliant SOAP Fault (`NotAuthorized`, `ActionNotSupported`, `InvalidArgVal`,
/// `NoProfile`, `WellFormed`, `Internal`).
pub fn soap_fault(
    ver: SoapVersion,
    is_sender: bool,
    subcode: &str,
    reason: &str,
    http_status_override: Option<u16>,
) -> OnvifResponse {
    let status = http_status_override.unwrap_or(match (ver, is_sender) {
        (SoapVersion::Soap12, true) => 400,
        _ => 500,
    });
    let www_authenticate = if status == 401 {
        Some("Basic realm=\"argus-rl\"")
    } else {
        None
    };
    let esc_reason = xml_escape(reason);
    let body = match ver {
        SoapVersion::Soap12 => {
            let code_val = if is_sender { "s:Sender" } else { "s:Receiver" };
            format!(
                r#"<?xml version="1.0" encoding="UTF-8"?><s:Envelope xmlns:s="{}" xmlns:ter="{NS_TER}"><s:Body><s:Fault><s:Code><s:Value>{code_val}</s:Value><s:Subcode><s:Value>{subcode}</s:Value></s:Subcode></s:Code><s:Reason><s:Text xml:lang="en">{esc_reason}</s:Text></s:Reason></s:Fault></s:Body></s:Envelope>"#,
                ver.envelope_ns()
            )
        }
        SoapVersion::Soap11 => {
            format!(
                r#"<?xml version="1.0" encoding="UTF-8"?><s:Envelope xmlns:s="{}" xmlns:ter="{NS_TER}"><s:Body><s:Fault><faultcode>{subcode}</faultcode><faultstring>{esc_reason}</faultstring></s:Fault></s:Body></s:Envelope>"#,
                ver.envelope_ns()
            )
        }
    };
    OnvifResponse {
        status,
        content_type: ver.content_type(),
        www_authenticate,
        body,
    }
}

pub fn fault_not_authorized(ver: SoapVersion) -> OnvifResponse {
    soap_fault(
        ver,
        true,
        "ter:NotAuthorized",
        "NotAuthorized: the action requested requires authorization and the sender is not authorized",
        Some(401),
    )
}

pub fn fault_action_not_supported(ver: SoapVersion, action: &str) -> OnvifResponse {
    soap_fault(
        ver,
        true,
        "ter:ActionNotSupported",
        &format!("Action '{action}' is not supported"),
        None,
    )
}

pub fn fault_invalid_arg(ver: SoapVersion, msg: &str) -> OnvifResponse {
    soap_fault(ver, true, "ter:InvalidArgVal", msg, None)
}

fn fault_from_backend(ver: SoapVersion, err: OnvifError, action: &str) -> OnvifResponse {
    match err {
        OnvifError::NotSupported => fault_action_not_supported(ver, action),
        OnvifError::InvalidArg(m) => fault_invalid_arg(ver, &m),
        OnvifError::Internal(m) => soap_fault(ver, false, "ter:InternalError", &m, Some(500)),
    }
}

/// Sanitize the HTTP `Host` header (falling back to interface IPv4 or `127.0.0.1`) so it
/// can never inject XML or URL delimiters into `XAddr` / `StreamUri` / `SnapshotUri`.
pub fn resolve_http_host<B: OnvifBackend>(backend: &B, raw_host: &str) -> String {
    let trimmed = raw_host.trim();
    if !trimmed.is_empty()
        && trimmed.len() <= 255
        && trimmed
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b':' | b'[' | b']'))
    {
        return trimmed.to_owned();
    }
    for iface in backend.network_interfaces() {
        if let Some(ip) = iface.ipv4_address {
            return ip;
        }
    }
    "127.0.0.1".to_owned()
}

/// Strip any trailing `:port` from an HTTP `Host` header while keeping IPv6 `[...]` intact.
pub fn host_without_port(http_host: &str) -> &str {
    if let Some(rest) = http_host.strip_prefix('[') {
        if let Some(end_bracket) = rest.find(']') {
            return &http_host[..=end_bracket + 1];
        }
        return http_host;
    }
    match http_host.rsplit_once(':') {
        Some((h, p))
            if !h.contains(':') && !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()) =>
        {
            h
        }
        _ => http_host,
    }
}

// ---------------------------------------------------------------------------
// Device Service (`/onvif/device_service`)
// ---------------------------------------------------------------------------

pub fn dispatch_device<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    http_host: &str,
    action: &str,
    action_xml: &str,
) -> OnvifResponse {
    match action {
        "GetSystemDateAndTime" => handle_get_system_date_and_time(backend, ver),
        "GetCapabilities" => handle_get_capabilities(backend, ver, http_host, action_xml),
        "GetServiceCapabilities" => handle_device_service_capabilities(ver),
        "GetServices" => handle_get_services(backend, ver, http_host, action_xml),
        "GetDeviceInformation" => handle_get_device_information(backend, ver),
        "GetScopes" => handle_get_scopes(backend, ver),
        "GetHostname" => handle_get_hostname(backend, ver),
        "GetDNS" => handle_get_dns(ver),
        "GetNTP" => handle_get_ntp(ver),
        "GetNetworkInterfaces" => handle_get_network_interfaces(backend, ver),
        "SystemReboot" => match backend.system_reboot() {
            Ok(msg) => soap_ok(
                ver,
                &format!(
                    "<tds:SystemRebootResponse><tds:Message>{}</tds:Message></tds:SystemRebootResponse>",
                    xml_escape(&msg)
                ),
            ),
            Err(e) => fault_from_backend(ver, e, action),
        },
        _ => fault_action_not_supported(ver, action),
    }
}

const DEVICE_SERVICE_CAPS_XML: &str = "<tds:Capabilities><tds:Network IPFilter=\"false\" ZeroConfiguration=\"false\" IPVersion6=\"true\" DynDNS=\"false\" Dot11Configuration=\"false\" HostnameFromDHCP=\"false\" NTP=\"1\" DHCPv6=\"false\"/><tds:Security TLS1.0=\"false\" TLS1.1=\"false\" TLS1.2=\"false\" OnboardKeyGeneration=\"false\" AccessPolicyConfig=\"false\" DefaultAccessPolicy=\"false\" Dot1X=\"false\" RemoteUserHandling=\"false\" X.509Token=\"false\" SAMLToken=\"false\" KerberosToken=\"false\" UsernameToken=\"true\" HttpDigest=\"false\" RELToken=\"false\"/><tds:System DiscoveryResolve=\"false\" DiscoveryBye=\"false\" RemoteDiscovery=\"false\" SystemBackup=\"false\" SystemLogging=\"false\" FirmwareUpgrade=\"false\" HttpFirmwareUpgrade=\"false\" HttpSystemBackup=\"false\" HttpSystemLogging=\"false\" HttpSupportInformation=\"false\"/></tds:Capabilities>";
const MEDIA_SERVICE_CAPS_XML: &str = "<trt:Capabilities SnapshotUri=\"true\" Rotation=\"false\" VideoSourceMode=\"false\" OSD=\"false\" TemporaryOSDText=\"false\" EXICompression=\"false\"><trt:ProfileCapabilities MaximumNumberOfProfiles=\"4\"/><trt:StreamingCapabilities RTPMulticast=\"false\" RTP_TCP=\"true\" RTP_RTSP_TCP=\"true\" NonAggregateControl=\"false\" NoRTSPStreaming=\"false\"/></trt:Capabilities>";
const PTZ_SERVICE_CAPS_XML: &str = "<tptz:Capabilities EFlip=\"false\" Reverse=\"false\" GetCompatibleConfigurations=\"false\" MoveStatus=\"true\" StatusPosition=\"true\"/>";

fn handle_device_service_capabilities(ver: SoapVersion) -> OnvifResponse {
    soap_ok(
        ver,
        &format!(
            "<tds:GetServiceCapabilitiesResponse>{DEVICE_SERVICE_CAPS_XML}</tds:GetServiceCapabilitiesResponse>"
        ),
    )
}

fn handle_get_dns(ver: SoapVersion) -> OnvifResponse {
    soap_ok(
        ver,
        "<tds:GetDNSResponse><tds:DNSInformation><tt:FromDHCP>true</tt:FromDHCP></tds:DNSInformation></tds:GetDNSResponse>",
    )
}

fn handle_get_ntp(ver: SoapVersion) -> OnvifResponse {
    soap_ok(
        ver,
        "<tds:GetNTPResponse><tds:NTPInformation><tt:FromDHCP>true</tt:FromDHCP></tds:NTPInformation></tds:GetNTPResponse>",
    )
}

fn handle_get_system_date_and_time<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
) -> OnvifResponse {
    let unix_secs = backend
        .now_utc()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let (year, month, day, hour, min, sec) = unix_to_utc_ymdhms(unix_secs);
    let dt = format!(
        "<tt:Time><tt:Hour>{hour}</tt:Hour><tt:Minute>{min}</tt:Minute><tt:Second>{sec}</tt:Second></tt:Time><tt:Date><tt:Year>{year}</tt:Year><tt:Month>{month}</tt:Month><tt:Day>{day}</tt:Day></tt:Date>"
    );
    let xml = format!(
        "<tds:GetSystemDateAndTimeResponse><tds:SystemDateAndTime><tt:DateTimeType>NTP</tt:DateTimeType><tt:DaylightSavings>false</tt:DaylightSavings><tt:TimeZone><tt:TZ>UTC0</tt:TZ></tt:TimeZone><tt:UTCDateTime>{dt}</tt:UTCDateTime><tt:LocalDateTime>{dt}</tt:LocalDateTime></tds:SystemDateAndTime></tds:GetSystemDateAndTimeResponse>"
    );
    soap_ok(ver, &xml)
}

fn handle_get_capabilities<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    http_host: &str,
    action_xml: &str,
) -> OnvifResponse {
    let cat = find_element_inner(action_xml, "Category")
        .map(str::trim)
        .unwrap_or("All");
    let ptz_supported = backend.ptz_capabilities().supported;
    let base = format!("http://{}", xml_escape(http_host));

    let (want_dev, want_media, want_ptz) = match cat {
        "All" | "" => (true, true, ptz_supported),
        "Device" => (true, false, false),
        "Media" => (false, true, false),
        "PTZ" => {
            if !ptz_supported {
                return fault_action_not_supported(ver, "GetCapabilities(PTZ)");
            }
            (false, false, true)
        }
        "Analytics" | "Events" | "Imaging" => {
            return fault_action_not_supported(ver, &format!("GetCapabilities({cat})"));
        }
        other => {
            return fault_invalid_arg(ver, &format!("Invalid Category '{other}'"));
        }
    };

    let mut out = String::with_capacity(1024);
    out.push_str("<tds:GetCapabilitiesResponse><tds:Capabilities>");
    if want_dev {
        let _ = write!(
            out,
            "<tt:Device><tt:XAddr>{base}{ONVIF_DEVICE_PATH}</tt:XAddr><tt:Network><tt:IPFilter>false</tt:IPFilter><tt:ZeroConfiguration>false</tt:ZeroConfiguration><tt:IPVersion6>true</tt:IPVersion6><tt:DynDNS>false</tt:DynDNS></tt:Network><tt:System><tt:DiscoveryResolve>false</tt:DiscoveryResolve><tt:DiscoveryBye>false</tt:DiscoveryBye><tt:RemoteDiscovery>false</tt:RemoteDiscovery><tt:SystemBackup>false</tt:SystemBackup><tt:SystemLogging>false</tt:SystemLogging><tt:FirmwareUpgrade>false</tt:FirmwareUpgrade><tt:SupportedVersions><tt:Major>2</tt:Major><tt:Minor>60</tt:Minor></tt:SupportedVersions></tt:System><tt:IO><tt:InputConnectors>0</tt:InputConnectors><tt:RelayOutputs>0</tt:RelayOutputs></tt:IO><tt:Security><tt:TLS1.1>false</tt:TLS1.1><tt:TLS1.2>false</tt:TLS1.2><tt:OnboardKeyGeneration>false</tt:OnboardKeyGeneration><tt:AccessPolicyConfig>false</tt:AccessPolicyConfig><tt:X.509Token>false</tt:X.509Token><tt:SAMLToken>false</tt:SAMLToken><tt:KerberosToken>false</tt:KerberosToken><tt:RELToken>false</tt:RELToken></tt:Security></tt:Device>"
        );
    }
    if want_media {
        let _ = write!(
            out,
            "<tt:Media><tt:XAddr>{base}{ONVIF_MEDIA_PATH}</tt:XAddr><tt:StreamingCapabilities><tt:RTPMulticast>false</tt:RTPMulticast><tt:RTP_TCP>true</tt:RTP_TCP><tt:RTP_RTSP_TCP>true</tt:RTP_RTSP_TCP></tt:StreamingCapabilities></tt:Media>"
        );
    }
    if want_ptz {
        let _ = write!(
            out,
            "<tt:PTZ><tt:XAddr>{base}{ONVIF_PTZ_PATH}</tt:XAddr></tt:PTZ>"
        );
    }
    out.push_str("</tds:Capabilities></tds:GetCapabilitiesResponse>");
    soap_ok(ver, &out)
}

fn handle_get_services<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    http_host: &str,
    action_xml: &str,
) -> OnvifResponse {
    let include_cap = find_element_inner(action_xml, "IncludeCapability")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("true") || v.trim() == "1");
    let ptz_supported = backend.ptz_capabilities().supported;
    let base = format!("http://{}", xml_escape(http_host));

    let mut out = String::with_capacity(1024);
    out.push_str("<tds:GetServicesResponse>");

    // Device service
    let _ = write!(
        out,
        "<tds:Service><tds:Namespace>{NS_TDS}</tds:Namespace><tds:XAddr>{base}{ONVIF_DEVICE_PATH}</tds:XAddr>"
    );
    if include_cap {
        let _ = write!(
            out,
            "<tds:Capabilities>{DEVICE_SERVICE_CAPS_XML}</tds:Capabilities>"
        );
    }
    out.push_str(
        "<tds:Version><tt:Major>2</tt:Major><tt:Minor>60</tt:Minor></tds:Version></tds:Service>",
    );

    // Media service
    let _ = write!(
        out,
        "<tds:Service><tds:Namespace>{NS_TRT}</tds:Namespace><tds:XAddr>{base}{ONVIF_MEDIA_PATH}</tds:XAddr>"
    );
    if include_cap {
        let _ = write!(
            out,
            "<tds:Capabilities>{MEDIA_SERVICE_CAPS_XML}</tds:Capabilities>"
        );
    }
    out.push_str(
        "<tds:Version><tt:Major>2</tt:Major><tt:Minor>60</tt:Minor></tds:Version></tds:Service>",
    );

    // Capability-gated PTZ service
    if ptz_supported {
        let _ = write!(
            out,
            "<tds:Service><tds:Namespace>{NS_TPTZ}</tds:Namespace><tds:XAddr>{base}{ONVIF_PTZ_PATH}</tds:XAddr>"
        );
        if include_cap {
            let _ = write!(
                out,
                "<tds:Capabilities>{PTZ_SERVICE_CAPS_XML}</tds:Capabilities>"
            );
        }
        out.push_str("<tds:Version><tt:Major>2</tt:Major><tt:Minor>60</tt:Minor></tds:Version></tds:Service>");
    }

    out.push_str("</tds:GetServicesResponse>");
    soap_ok(ver, &out)
}

fn handle_get_device_information<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let info = backend.device_info();
    let xml = format!(
        "<tds:GetDeviceInformationResponse><tds:Manufacturer>{}</tds:Manufacturer><tds:Model>{}</tds:Model><tds:FirmwareVersion>{}</tds:FirmwareVersion><tds:SerialNumber>{}</tds:SerialNumber><tds:HardwareId>{}</tds:HardwareId></tds:GetDeviceInformationResponse>",
        xml_escape(&info.manufacturer),
        xml_escape(&info.model),
        xml_escape(&info.firmware_version),
        xml_escape(&info.serial_number),
        xml_escape(&info.hardware_id),
    );
    soap_ok(ver, &xml)
}

fn handle_get_scopes<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let mut out = String::with_capacity(512);
    out.push_str("<tds:GetScopesResponse>");
    for scope in backend.scopes() {
        let _ = write!(
            out,
            "<tds:Scopes><tt:ScopeDef>Fixed</tt:ScopeDef><tt:ScopeItem>{}</tt:ScopeItem></tds:Scopes>",
            xml_escape(&scope)
        );
    }
    out.push_str("</tds:GetScopesResponse>");
    soap_ok(ver, &out)
}

fn handle_get_hostname<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let host = backend.hostname();
    let xml = format!(
        "<tds:GetHostnameResponse><tds:HostnameInformation><tt:FromDHCP>false</tt:FromDHCP><tt:Name>{}</tt:Name></tds:HostnameInformation></tds:GetHostnameResponse>",
        xml_escape(&host)
    );
    soap_ok(ver, &xml)
}

fn handle_get_network_interfaces<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let mut out = String::with_capacity(512);
    out.push_str("<tds:GetNetworkInterfacesResponse>");
    for iface in backend.network_interfaces() {
        let _ = write!(
            out,
            "<tds:NetworkInterfaces token=\"{}\"><tt:Enabled>true</tt:Enabled><tt:Info><tt:Name>{}</tt:Name><tt:HwAddress>{}</tt:HwAddress><tt:MTU>1500</tt:MTU></tt:Info><tt:IPv4><tt:Enabled>true</tt:Enabled><tt:Config>",
            xml_escape(&iface.token),
            xml_escape(&iface.name),
            xml_escape(&iface.hw_address),
        );
        if let Some(ref addr) = iface.ipv4_address {
            let tag = if iface.dhcp {
                "tt:FromDHCP"
            } else {
                "tt:Manual"
            };
            let _ = write!(
                out,
                "<{tag}><tt:Address>{}</tt:Address><tt:PrefixLength>{}</tt:PrefixLength></{tag}>",
                xml_escape(addr),
                iface.ipv4_prefix_len
            );
        }
        let _ = write!(
            out,
            "<tt:DHCP>{}</tt:DHCP></tt:Config></tt:IPv4></tds:NetworkInterfaces>",
            if iface.dhcp { "true" } else { "false" }
        );
    }
    out.push_str("</tds:GetNetworkInterfacesResponse>");
    soap_ok(ver, &out)
}

// ---------------------------------------------------------------------------
// Media Service (`/onvif/media_service`)
// ---------------------------------------------------------------------------

pub fn dispatch_media<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    http_host: &str,
    action: &str,
    action_xml: &str,
) -> OnvifResponse {
    match action {
        "GetServiceCapabilities" => handle_media_service_capabilities(ver),
        "GetProfiles" => handle_get_profiles(backend, ver),
        "GetProfile" => handle_get_profile(backend, ver, action_xml),
        "GetStreamUri" => handle_get_stream_uri(backend, ver, http_host, action_xml),
        "GetSnapshotUri" => handle_get_snapshot_uri(backend, ver, http_host, action_xml),
        "GetVideoSources" => handle_get_video_sources(backend, ver),
        "GetVideoSourceConfigurations" => handle_get_video_source_configurations(backend, ver),
        "GetVideoSourceConfiguration" => {
            handle_get_video_source_configuration(backend, ver, action_xml)
        }
        "GetVideoEncoderConfigurations" => handle_get_video_encoder_configurations(backend, ver),
        "GetVideoEncoderConfiguration" => {
            handle_get_video_encoder_configuration(backend, ver, action_xml)
        }
        "GetVideoEncoderConfigurationOptions" => {
            handle_get_video_encoder_configuration_options(backend, ver)
        }
        "GetAudioSources" => handle_get_audio_sources(backend, ver),
        "GetAudioEncoderConfigurations" => handle_get_audio_encoder_configurations(backend, ver),
        "GetAudioEncoderConfiguration" => {
            handle_get_audio_encoder_configuration(backend, ver, action_xml)
        }
        _ => fault_action_not_supported(ver, action),
    }
}

fn handle_media_service_capabilities(ver: SoapVersion) -> OnvifResponse {
    soap_ok(
        ver,
        &format!(
            "<trt:GetServiceCapabilitiesResponse>{MEDIA_SERVICE_CAPS_XML}</trt:GetServiceCapabilitiesResponse>"
        ),
    )
}

fn find_profile<'a>(profiles: &'a [MediaProfile], token: &str) -> Option<&'a MediaProfile> {
    profiles.iter().find(|p| p.token == token)
}

fn write_video_source_cfg(out: &mut String, p: &MediaProfile, max_w: u32, max_h: u32) {
    let _ = write!(
        out,
        "<tt:VideoSourceConfiguration token=\"vsrc_cfg_0\"><tt:Name>VideoSourceConfig0</tt:Name><tt:UseCount>2</tt:UseCount><tt:SourceToken>{}</tt:SourceToken><tt:Bounds x=\"0\" y=\"0\" width=\"{max_w}\" height=\"{max_h}\"/></tt:VideoSourceConfiguration>",
        xml_escape(&p.video_source_token)
    );
}

fn write_video_encoder_cfg(out: &mut String, tag: &str, enc: &VideoEncoderConfig) {
    // ONVIF Media v10 (`trt`) XSD `tt:VideoEncoding` permits only JPEG | MPEG4 | H264.
    let codec = enc.encoding.as_media_v10_str();
    let _ = write!(
        out,
        "<{tag} token=\"{}\"><tt:Name>{}</tt:Name><tt:UseCount>1</tt:UseCount><tt:Encoding>{codec}</tt:Encoding><tt:Resolution><tt:Width>{}</tt:Width><tt:Height>{}</tt:Height></tt:Resolution><tt:Quality>4</tt:Quality><tt:RateControl><tt:FrameRateLimit>{}</tt:FrameRateLimit><tt:EncodingInterval>1</tt:EncodingInterval><tt:BitrateLimit>{}</tt:BitrateLimit></tt:RateControl><tt:H264><tt:GovLength>{}</tt:GovLength><tt:H264Profile>Main</tt:H264Profile></tt:H264><tt:Multicast><tt:Address><tt:Type>IPv4</tt:Type><tt:IPv4Address>0.0.0.0</tt:IPv4Address></tt:Address><tt:Port>0</tt:Port><tt:TTL>0</tt:TTL><tt:AutoStart>false</tt:AutoStart></tt:Multicast><tt:SessionTimeout>PT60S</tt:SessionTimeout></{tag}>",
        xml_escape(&enc.token),
        xml_escape(&enc.name),
        enc.width,
        enc.height,
        enc.fps,
        enc.bitrate_kbps,
        enc.gop,
    );
}

fn write_audio_encoder_cfg(out: &mut String, tag: &str, aenc: &AudioEncoderConfig) {
    let khz = aenc.sample_rate_hz / 1000;
    let _ = write!(
        out,
        "<{tag} token=\"{}\"><tt:Name>{}</tt:Name><tt:UseCount>1</tt:UseCount><tt:Encoding>AAC</tt:Encoding><tt:Bitrate>{}</tt:Bitrate><tt:SampleRate>{khz}</tt:SampleRate><tt:Multicast><tt:Address><tt:Type>IPv4</tt:Type><tt:IPv4Address>0.0.0.0</tt:IPv4Address></tt:Address><tt:Port>0</tt:Port><tt:TTL>0</tt:TTL><tt:AutoStart>false</tt:AutoStart></tt:Multicast><tt:SessionTimeout>PT60S</tt:SessionTimeout></{tag}>",
        xml_escape(&aenc.token),
        xml_escape(&aenc.name),
        aenc.bitrate_kbps,
    );
}

fn write_ptz_cfg_body(out: &mut String, tag: &str, ptz: PtzCapabilities) {
    let _ = write!(
        out,
        "<{tag} token=\"ptz_cfg_0\"><tt:Name>PTZConfig0</tt:Name><tt:UseCount>1</tt:UseCount><tt:NodeToken>ptz_node_0</tt:NodeToken><tt:DefaultAbsolutePantTiltPositionSpace>{PTZ_SPACE_ABS_PT}</tt:DefaultAbsolutePantTiltPositionSpace><tt:DefaultAbsoluteZoomPositionSpace>{PTZ_SPACE_ABS_Z}</tt:DefaultAbsoluteZoomPositionSpace><tt:DefaultContinuousPanTiltVelocitySpace>{PTZ_SPACE_CONT_PT}</tt:DefaultContinuousPanTiltVelocitySpace><tt:DefaultContinuousZoomVelocitySpace>{PTZ_SPACE_CONT_Z}</tt:DefaultContinuousZoomVelocitySpace><tt:DefaultPTZSpeed><tt:PanTilt x=\"0.5\" y=\"0.5\" space=\"{PTZ_SPACE_CONT_PT}\"/><tt:Zoom x=\"0.5\" space=\"{PTZ_SPACE_CONT_Z}\"/></tt:DefaultPTZSpeed><tt:DefaultPTZTimeout>PT10S</tt:DefaultPTZTimeout><tt:PanTiltLimits><tt:Range><tt:URI>{PTZ_SPACE_ABS_PT}</tt:URI><tt:XRange><tt:Min>{}</tt:Min><tt:Max>{}</tt:Max></tt:XRange><tt:YRange><tt:Min>{}</tt:Min><tt:Max>{}</tt:Max></tt:YRange></tt:Range></tt:PanTiltLimits><tt:ZoomLimits><tt:Range><tt:URI>{PTZ_SPACE_ABS_Z}</tt:URI><tt:XRange><tt:Min>{}</tt:Min><tt:Max>{}</tt:Max></tt:XRange></tt:Range></tt:ZoomLimits></{tag}>",
        ptz.pan_range.0,
        ptz.pan_range.1,
        ptz.tilt_range.0,
        ptz.tilt_range.1,
        ptz.zoom_range.0,
        ptz.zoom_range.1,
    );
}

fn write_profile_xml(
    out: &mut String,
    tag: &str,
    p: &MediaProfile,
    max_w: u32,
    max_h: u32,
    ptz: PtzCapabilities,
) {
    let _ = write!(
        out,
        "<{tag} token=\"{}\" fixed=\"true\"><tt:Name>{}</tt:Name>",
        xml_escape(&p.token),
        xml_escape(&p.name)
    );
    write_video_source_cfg(out, p, max_w, max_h);
    if let Some(ref aenc) = p.audio_encoder {
        out.push_str("<tt:AudioSourceConfiguration token=\"asrc_cfg_0\"><tt:Name>AudioSourceConfig0</tt:Name><tt:UseCount>1</tt:UseCount><tt:SourceToken>audio_source_0</tt:SourceToken></tt:AudioSourceConfiguration>");
        write_video_encoder_cfg(out, "tt:VideoEncoderConfiguration", &p.video_encoder);
        write_audio_encoder_cfg(out, "tt:AudioEncoderConfiguration", aenc);
    } else {
        write_video_encoder_cfg(out, "tt:VideoEncoderConfiguration", &p.video_encoder);
    }
    if ptz.supported {
        write_ptz_cfg_body(out, "tt:PTZConfiguration", ptz);
    }
    let _ = write!(out, "</{tag}>");
}

fn max_sensor_dims(profiles: &[MediaProfile]) -> (u32, u32) {
    let w = profiles
        .iter()
        .map(|p| p.video_encoder.width)
        .max()
        .unwrap_or(3840);
    let h = profiles
        .iter()
        .map(|p| p.video_encoder.height)
        .max()
        .unwrap_or(2160);
    (w, h)
}

fn handle_get_profiles<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let (max_w, max_h) = max_sensor_dims(&profiles);
    let ptz = backend.ptz_capabilities();
    let mut out = String::with_capacity(2048);
    out.push_str("<trt:GetProfilesResponse>");
    for p in &profiles {
        write_profile_xml(&mut out, "trt:Profiles", p, max_w, max_h, ptz);
    }
    out.push_str("</trt:GetProfilesResponse>");
    soap_ok(ver, &out)
}

fn handle_get_profile<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action_xml: &str,
) -> OnvifResponse {
    let Some(token) = find_element_inner(action_xml, "ProfileToken").map(str::trim) else {
        return fault_invalid_arg(ver, "Missing ProfileToken");
    };
    let profiles = backend.media_profiles();
    let Some(p) = find_profile(&profiles, token) else {
        return soap_fault(
            ver,
            true,
            "ter:NoProfile",
            &format!("Profile '{token}' not found"),
            None,
        );
    };
    let (max_w, max_h) = max_sensor_dims(&profiles);
    let ptz = backend.ptz_capabilities();
    let mut out = String::with_capacity(1024);
    out.push_str("<trt:GetProfileResponse>");
    write_profile_xml(&mut out, "trt:Profile", p, max_w, max_h, ptz);
    out.push_str("</trt:GetProfileResponse>");
    soap_ok(ver, &out)
}

fn handle_get_stream_uri<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    http_host: &str,
    action_xml: &str,
) -> OnvifResponse {
    let Some(token) = find_element_inner(action_xml, "ProfileToken").map(str::trim) else {
        return fault_invalid_arg(ver, "Missing ProfileToken");
    };
    let profiles = backend.media_profiles();
    let Some(p) = find_profile(&profiles, token) else {
        return soap_fault(
            ver,
            true,
            "ter:NoProfile",
            &format!("Profile '{token}' not found"),
            None,
        );
    };
    let rtsp_host = host_without_port(http_host);
    let path = if p.video_encoder.rtsp_path.starts_with('/') {
        p.video_encoder.rtsp_path.as_str()
    } else {
        "/main"
    };
    let uri = format!("rtsp://{rtsp_host}:{}{path}", p.video_encoder.rtsp_port);
    let xml = format!(
        "<trt:GetStreamUriResponse><trt:MediaUri><tt:Uri>{}</tt:Uri><tt:InvalidAfterConnect>false</tt:InvalidAfterConnect><tt:InvalidAfterReboot>false</tt:InvalidAfterReboot><tt:Timeout>PT60S</tt:Timeout></trt:MediaUri></trt:GetStreamUriResponse>",
        xml_escape(&uri)
    );
    soap_ok(ver, &xml)
}

fn handle_get_snapshot_uri<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    http_host: &str,
    action_xml: &str,
) -> OnvifResponse {
    let Some(token) = find_element_inner(action_xml, "ProfileToken").map(str::trim) else {
        return fault_invalid_arg(ver, "Missing ProfileToken");
    };
    let profiles = backend.media_profiles();
    let Some(p) = find_profile(&profiles, token) else {
        return soap_fault(
            ver,
            true,
            "ter:NoProfile",
            &format!("Profile '{token}' not found"),
            None,
        );
    };
    let path = if p.snapshot_path.starts_with('/') {
        p.snapshot_path.as_str()
    } else {
        "/snapshot.jpg"
    };
    let uri = format!("http://{http_host}{path}");
    let xml = format!(
        "<trt:GetSnapshotUriResponse><trt:MediaUri><tt:Uri>{}</tt:Uri><tt:InvalidAfterConnect>false</tt:InvalidAfterConnect><tt:InvalidAfterReboot>false</tt:InvalidAfterReboot><tt:Timeout>PT60S</tt:Timeout></trt:MediaUri></trt:GetSnapshotUriResponse>",
        xml_escape(&uri)
    );
    soap_ok(ver, &xml)
}

fn handle_get_video_sources<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let (max_w, max_h) = max_sensor_dims(&profiles);
    let max_fps = profiles
        .iter()
        .map(|p| p.video_encoder.fps)
        .max()
        .unwrap_or(25);
    let token = profiles
        .first()
        .map_or("video_source_0", |p| p.video_source_token.as_str());
    let xml = format!(
        "<trt:GetVideoSourcesResponse><trt:VideoSources token=\"{}\"><tt:Framerate>{max_fps}</tt:Framerate><tt:Resolution><tt:Width>{max_w}</tt:Width><tt:Height>{max_h}</tt:Height></tt:Resolution></trt:VideoSources></trt:GetVideoSourcesResponse>",
        xml_escape(token)
    );
    soap_ok(ver, &xml)
}

fn handle_get_video_source_configurations<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let (max_w, max_h) = max_sensor_dims(&profiles);
    let token = profiles
        .first()
        .map_or("video_source_0", |p| p.video_source_token.as_str());
    let xml = format!(
        "<trt:GetVideoSourceConfigurationsResponse><trt:Configurations token=\"vsrc_cfg_0\"><tt:Name>VideoSourceConfig0</tt:Name><tt:UseCount>{}</tt:UseCount><tt:SourceToken>{}</tt:SourceToken><tt:Bounds x=\"0\" y=\"0\" width=\"{max_w}\" height=\"{max_h}\"/></trt:Configurations></trt:GetVideoSourceConfigurationsResponse>",
        profiles.len().max(1),
        xml_escape(token)
    );
    soap_ok(ver, &xml)
}

fn handle_get_video_source_configuration<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action_xml: &str,
) -> OnvifResponse {
    let Some(token) = find_element_inner(action_xml, "ConfigurationToken").map(str::trim) else {
        return fault_invalid_arg(ver, "Missing ConfigurationToken");
    };
    if token != "vsrc_cfg_0" {
        return soap_fault(
            ver,
            true,
            "ter:NoConfig",
            &format!("VideoSourceConfiguration '{token}' not found"),
            None,
        );
    }
    let profiles = backend.media_profiles();
    let (max_w, max_h) = max_sensor_dims(&profiles);
    let src_token = profiles
        .first()
        .map_or("video_source_0", |p| p.video_source_token.as_str());
    let xml = format!(
        "<trt:GetVideoSourceConfigurationResponse><trt:Configuration token=\"vsrc_cfg_0\"><tt:Name>VideoSourceConfig0</tt:Name><tt:UseCount>{}</tt:UseCount><tt:SourceToken>{}</tt:SourceToken><tt:Bounds x=\"0\" y=\"0\" width=\"{max_w}\" height=\"{max_h}\"/></trt:Configuration></trt:GetVideoSourceConfigurationResponse>",
        profiles.len().max(1),
        xml_escape(src_token)
    );
    soap_ok(ver, &xml)
}

fn handle_get_video_encoder_configurations<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let mut out = String::with_capacity(1024);
    out.push_str("<trt:GetVideoEncoderConfigurationsResponse>");
    for p in &profiles {
        write_video_encoder_cfg(&mut out, "trt:Configurations", &p.video_encoder);
    }
    out.push_str("</trt:GetVideoEncoderConfigurationsResponse>");
    soap_ok(ver, &out)
}

fn handle_get_video_encoder_configuration<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action_xml: &str,
) -> OnvifResponse {
    let Some(token) = find_element_inner(action_xml, "ConfigurationToken").map(str::trim) else {
        return fault_invalid_arg(ver, "Missing ConfigurationToken");
    };
    let profiles = backend.media_profiles();
    let Some(p) = profiles.iter().find(|p| p.video_encoder.token == token) else {
        return soap_fault(
            ver,
            true,
            "ter:NoConfig",
            &format!("VideoEncoderConfiguration '{token}' not found"),
            None,
        );
    };
    let mut out = String::with_capacity(768);
    out.push_str("<trt:GetVideoEncoderConfigurationResponse>");
    write_video_encoder_cfg(&mut out, "trt:Configuration", &p.video_encoder);
    out.push_str("</trt:GetVideoEncoderConfigurationResponse>");
    soap_ok(ver, &out)
}

fn handle_get_audio_encoder_configuration<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action_xml: &str,
) -> OnvifResponse {
    let Some(token) = find_element_inner(action_xml, "ConfigurationToken").map(str::trim) else {
        return fault_invalid_arg(ver, "Missing ConfigurationToken");
    };
    let profiles = backend.media_profiles();
    let Some(aenc) = profiles
        .iter()
        .filter_map(|p| p.audio_encoder.as_ref())
        .find(|a| a.token == token)
    else {
        return soap_fault(
            ver,
            true,
            "ter:NoConfig",
            &format!("AudioEncoderConfiguration '{token}' not found"),
            None,
        );
    };
    let mut out = String::with_capacity(512);
    out.push_str("<trt:GetAudioEncoderConfigurationResponse>");
    write_audio_encoder_cfg(&mut out, "trt:Configuration", aenc);
    out.push_str("</trt:GetAudioEncoderConfigurationResponse>");
    soap_ok(ver, &out)
}

fn handle_get_video_encoder_configuration_options<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let mut res_xml = String::new();
    for p in &profiles {
        let _ = write!(
            res_xml,
            "<tt:ResolutionsAvailable><tt:Width>{}</tt:Width><tt:Height>{}</tt:Height></tt:ResolutionsAvailable>",
            p.video_encoder.width, p.video_encoder.height
        );
    }
    if res_xml.is_empty() {
        res_xml.push_str("<tt:ResolutionsAvailable><tt:Width>3840</tt:Width><tt:Height>2160</tt:Height></tt:ResolutionsAvailable>");
    }
    let xml = format!(
        "<trt:GetVideoEncoderConfigurationOptionsResponse><trt:Options><tt:QualityRange><tt:Min>1</tt:Min><tt:Max>6</tt:Max></tt:QualityRange><tt:H264>{res_xml}<tt:GovLengthRange><tt:Min>1</tt:Min><tt:Max>4096</tt:Max></tt:GovLengthRange><tt:FrameRateRange><tt:Min>1</tt:Min><tt:Max>25</tt:Max></tt:FrameRateRange><tt:EncodingIntervalRange><tt:Min>1</tt:Min><tt:Max>1</tt:Max></tt:EncodingIntervalRange><tt:H264ProfilesSupported>Main</tt:H264ProfilesSupported></tt:H264></trt:Options></trt:GetVideoEncoderConfigurationOptionsResponse>"
    );
    soap_ok(ver, &xml)
}

fn handle_get_audio_sources<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let Some(aenc) = profiles.iter().find_map(|p| p.audio_encoder.as_ref()) else {
        return soap_ok(ver, "<trt:GetAudioSourcesResponse/>");
    };
    let xml = format!(
        "<trt:GetAudioSourcesResponse><trt:AudioSources token=\"audio_source_0\"><tt:Channels>{}</tt:Channels></trt:AudioSources></trt:GetAudioSourcesResponse>",
        aenc.channels
    );
    soap_ok(ver, &xml)
}

fn handle_get_audio_encoder_configurations<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
) -> OnvifResponse {
    let profiles = backend.media_profiles();
    let mut out = String::with_capacity(512);
    out.push_str("<trt:GetAudioEncoderConfigurationsResponse>");
    for p in &profiles {
        if let Some(ref aenc) = p.audio_encoder {
            write_audio_encoder_cfg(&mut out, "trt:Configurations", aenc);
        }
    }
    out.push_str("</trt:GetAudioEncoderConfigurationsResponse>");
    soap_ok(ver, &out)
}

// ---------------------------------------------------------------------------
// Capability-Gated PTZ Service (`/onvif/ptz_service`)
// ---------------------------------------------------------------------------

pub fn dispatch_ptz<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action: &str,
    action_xml: &str,
) -> OnvifResponse {
    let ptz = backend.ptz_capabilities();
    if !ptz.supported {
        return fault_action_not_supported(ver, action);
    }

    match action {
        "GetServiceCapabilities" => soap_ok(
            ver,
            &format!(
                "<tptz:GetServiceCapabilitiesResponse>{PTZ_SERVICE_CAPS_XML}</tptz:GetServiceCapabilitiesResponse>"
            ),
        ),
        "GetConfigurations" => {
            let mut out = String::with_capacity(768);
            out.push_str("<tptz:GetConfigurationsResponse>");
            write_ptz_cfg_body(&mut out, "tptz:PTZConfiguration", ptz);
            out.push_str("</tptz:GetConfigurationsResponse>");
            soap_ok(ver, &out)
        }
        "GetNodes" => handle_ptz_get_nodes(ver, ptz),
        "GetStatus" => handle_ptz_get_status(backend, ver),
        "ContinuousMove" => handle_ptz_continuous_move(backend, ver, action_xml),
        "AbsoluteMove" => handle_ptz_absolute_move(backend, ver, ptz, action_xml),
        "Stop" => handle_ptz_stop(backend, ver, action_xml),
        _ => fault_action_not_supported(ver, action),
    }
}

fn handle_ptz_get_nodes(ver: SoapVersion, ptz: PtzCapabilities) -> OnvifResponse {
    let xml = format!(
        "<tptz:GetNodesResponse><tptz:PTZNode token=\"ptz_node_0\" FixedHomePosition=\"false\"><tt:Name>PTZNode0</tt:Name><tt:SupportedPTZSpaces><tt:AbsolutePanTiltPositionSpace><tt:URI>{PTZ_SPACE_ABS_PT}</tt:URI><tt:XRange><tt:Min>{}</tt:Min><tt:Max>{}</tt:Max></tt:XRange><tt:YRange><tt:Min>{}</tt:Min><tt:Max>{}</tt:Max></tt:YRange></tt:AbsolutePanTiltPositionSpace><tt:AbsoluteZoomPositionSpace><tt:URI>{PTZ_SPACE_ABS_Z}</tt:URI><tt:XRange><tt:Min>{}</tt:Min><tt:Max>{}</tt:Max></tt:XRange></tt:AbsoluteZoomPositionSpace><tt:ContinuousPanTiltVelocitySpace><tt:URI>{PTZ_SPACE_CONT_PT}</tt:URI><tt:XRange><tt:Min>-1.0</tt:Min><tt:Max>1.0</tt:Max></tt:XRange><tt:YRange><tt:Min>-1.0</tt:Min><tt:Max>1.0</tt:Max></tt:YRange></tt:ContinuousPanTiltVelocitySpace><tt:ContinuousZoomVelocitySpace><tt:URI>{PTZ_SPACE_CONT_Z}</tt:URI><tt:XRange><tt:Min>-1.0</tt:Min><tt:Max>1.0</tt:Max></tt:XRange></tt:ContinuousZoomVelocitySpace></tt:SupportedPTZSpaces><tt:MaximumNumberOfPresets>0</tt:MaximumNumberOfPresets><tt:HomeSupported>false</tt:HomeSupported></tptz:PTZNode></tptz:GetNodesResponse>",
        ptz.pan_range.0,
        ptz.pan_range.1,
        ptz.tilt_range.0,
        ptz.tilt_range.1,
        ptz.zoom_range.0,
        ptz.zoom_range.1,
    );
    soap_ok(ver, &xml)
}

fn handle_ptz_get_status<B: OnvifBackend>(backend: &B, ver: SoapVersion) -> OnvifResponse {
    match backend.ptz_status() {
        Ok(st) => {
            let unix_secs = backend
                .now_utc()
                .duration_since(UNIX_EPOCH)
                .map_or(0, |d| d.as_secs());
            let (year, month, day, hour, min, sec) = unix_to_utc_ymdhms(unix_secs);
            let pt_state = if st.pan_tilt_moving { "MOVING" } else { "IDLE" };
            let z_state = if st.zoom_moving { "MOVING" } else { "IDLE" };
            let xml = format!(
                "<tptz:GetStatusResponse><tptz:PTZStatus><tt:Position><tt:PanTilt x=\"{:.4}\" y=\"{:.4}\" space=\"{PTZ_SPACE_ABS_PT}\"/><tt:Zoom x=\"{:.4}\" space=\"{PTZ_SPACE_ABS_Z}\"/></tt:Position><tt:MoveStatus><tt:PanTilt>{pt_state}</tt:PanTilt><tt:Zoom>{z_state}</tt:Zoom></tt:MoveStatus><tt:UtcTime>{year:04}-{month:02}-{day:02}T{hour:02}:{min:02}:{sec:02}Z</tt:UtcTime></tptz:PTZStatus></tptz:GetStatusResponse>",
                st.pan, st.tilt, st.zoom
            );
            soap_ok(ver, &xml)
        }
        Err(e) => fault_from_backend(ver, e, "GetStatus"),
    }
}

fn parse_finite_f32(raw: &str) -> Option<f32> {
    let v: f32 = raw.trim().parse().ok()?;
    if v.is_finite() { Some(v) } else { None }
}

fn handle_ptz_continuous_move<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action_xml: &str,
) -> OnvifResponse {
    let Some(vel_xml) = find_element_inner(action_xml, "Velocity") else {
        return fault_invalid_arg(ver, "Missing Velocity element");
    };
    let mut pan_vel = 0.0f32;
    let mut tilt_vel = 0.0f32;
    let mut zoom_vel = 0.0f32;

    if let Some((pt_attrs, _)) = find_element_with_attrs(vel_xml, "PanTilt") {
        let Some(x) = extract_attr(pt_attrs, "x").and_then(parse_finite_f32) else {
            return fault_invalid_arg(ver, "Invalid PanTilt x velocity");
        };
        let Some(y) = extract_attr(pt_attrs, "y").and_then(parse_finite_f32) else {
            return fault_invalid_arg(ver, "Invalid PanTilt y velocity");
        };
        if !(-1.0..=1.0).contains(&x) || !(-1.0..=1.0).contains(&y) {
            return fault_invalid_arg(ver, "PanTilt velocity must be within [-1.0, 1.0]");
        }
        pan_vel = x;
        tilt_vel = y;
    }
    if let Some((z_attrs, _)) = find_element_with_attrs(vel_xml, "Zoom") {
        let Some(z) = extract_attr(z_attrs, "x").and_then(parse_finite_f32) else {
            return fault_invalid_arg(ver, "Invalid Zoom x velocity");
        };
        if !(-1.0..=1.0).contains(&z) {
            return fault_invalid_arg(ver, "Zoom velocity must be within [-1.0, 1.0]");
        }
        zoom_vel = z;
    }

    match backend.ptz_continuous_move(pan_vel, tilt_vel, zoom_vel) {
        Ok(()) => soap_ok(ver, "<tptz:ContinuousMoveResponse/>"),
        Err(e) => fault_from_backend(ver, e, "ContinuousMove"),
    }
}

fn handle_ptz_absolute_move<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    ptz: PtzCapabilities,
    action_xml: &str,
) -> OnvifResponse {
    let Some(pos_xml) = find_element_inner(action_xml, "Position") else {
        return fault_invalid_arg(ver, "Missing Position element");
    };
    let mut pan = None;
    let mut tilt = None;
    let mut zoom = None;

    if let Some((pt_attrs, _)) = find_element_with_attrs(pos_xml, "PanTilt") {
        let Some(x) = extract_attr(pt_attrs, "x").and_then(parse_finite_f32) else {
            return fault_invalid_arg(ver, "Invalid PanTilt x position");
        };
        let Some(y) = extract_attr(pt_attrs, "y").and_then(parse_finite_f32) else {
            return fault_invalid_arg(ver, "Invalid PanTilt y position");
        };
        if x < ptz.pan_range.0
            || x > ptz.pan_range.1
            || y < ptz.tilt_range.0
            || y > ptz.tilt_range.1
        {
            return fault_invalid_arg(ver, "PanTilt position out of range");
        }
        pan = Some(x);
        tilt = Some(y);
    }
    if let Some((z_attrs, _)) = find_element_with_attrs(pos_xml, "Zoom") {
        let Some(z) = extract_attr(z_attrs, "x").and_then(parse_finite_f32) else {
            return fault_invalid_arg(ver, "Invalid Zoom x position");
        };
        if z < ptz.zoom_range.0 || z > ptz.zoom_range.1 {
            return fault_invalid_arg(ver, "Zoom position out of range");
        }
        zoom = Some(z);
    }

    if pan.is_none() && zoom.is_none() {
        return fault_invalid_arg(ver, "Position must specify PanTilt and/or Zoom");
    }

    match backend.ptz_absolute_move(pan, tilt, zoom) {
        Ok(()) => soap_ok(ver, "<tptz:AbsoluteMoveResponse/>"),
        Err(e) => fault_from_backend(ver, e, "AbsoluteMove"),
    }
}

fn parse_optional_bool(raw: Option<&str>, default: bool) -> Option<bool> {
    match raw.map(str::trim) {
        None | Some("") => Some(default),
        Some("true" | "1") => Some(true),
        Some("false" | "0") => Some(false),
        Some(_) => None,
    }
}

fn handle_ptz_stop<B: OnvifBackend>(
    backend: &B,
    ver: SoapVersion,
    action_xml: &str,
) -> OnvifResponse {
    // ONVIF PTZ Spec §5.2.3: omitted PanTilt/Zoom flags default to `true`.
    let Some(stop_pt) = parse_optional_bool(find_element_inner(action_xml, "PanTilt"), true) else {
        return fault_invalid_arg(ver, "Invalid PanTilt boolean");
    };
    let Some(stop_zoom) = parse_optional_bool(find_element_inner(action_xml, "Zoom"), true) else {
        return fault_invalid_arg(ver, "Invalid Zoom boolean");
    };
    match backend.ptz_stop(stop_pt, stop_zoom) {
        Ok(()) => soap_ok(ver, "<tptz:StopResponse/>"),
        Err(e) => fault_from_backend(ver, e, "Stop"),
    }
}
