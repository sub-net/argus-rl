//! RFC 4566 SDP builder for H.265 (RFC 7798), H.264 (RFC 6184), and
//! optional MPEG4-GENERIC AAC-LC audio (RFC 3640) tracks.

use std::fmt;

use crate::annexb::Codec;
use crate::base64;

/// Dynamic RTP payload type used for video tracks (`trackID=0`).
pub const RTP_PAYLOAD_TYPE: u8 = 96;

/// Dynamic RTP payload type used for RFC 3640 MPEG4-GENERIC AAC audio (`trackID=1`).
pub const RTP_AUDIO_PAYLOAD_TYPE: u8 = 97;

/// Supported RTSP audio codecs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AudioCodec {
    /// ISO/IEC 14496-3 AAC-LC packetized per RFC 3640 `AAC-hbr`.
    AacLc { sample_rate: u32, channels: u8 },
}

impl AudioCodec {
    /// Canonical Reolink RLC-820A onboard microphone configuration (16 kHz mono AAC-LC).
    pub const fn aac_lc_16k_mono() -> Self {
        Self::AacLc {
            sample_rate: 16_000,
            channels: 1,
        }
    }

    #[inline]
    pub const fn sample_rate(self) -> u32 {
        match self {
            Self::AacLc { sample_rate, .. } => sample_rate,
        }
    }

    #[inline]
    pub const fn channels(self) -> u8 {
        match self {
            Self::AacLc { channels, .. } => channels,
        }
    }

    /// 2-byte ISO/IEC 14496-3 `AudioSpecificConfig` encoded as 4 uppercase hex chars.
    ///
    /// For AAC-LC (`audioObjectType = 2`), 16 kHz (`samplingFrequencyIndex = 8`),
    /// mono (`channelConfiguration = 1`): `(2 << 11) | (8 << 7) | (1 << 3) = 0x1408` -> `"1408"`.
    pub fn audio_specific_config_hex(self) -> String {
        match self {
            Self::AacLc {
                sample_rate,
                channels,
            } => {
                let freq_idx: u16 = match sample_rate {
                    96_000 => 0,
                    88_200 => 1,
                    64_000 => 2,
                    48_000 => 3,
                    44_100 => 4,
                    32_000 => 5,
                    24_000 => 6,
                    22_050 => 7,
                    16_000 => 8,
                    12_000 => 9,
                    11_025 => 10,
                    8_000 => 11,
                    7_350 => 12,
                    _ => 8, // default to 16 kHz index if non-standard
                };
                let obj_type: u16 = 2; // AAC-LC
                let ch_cfg: u16 = u16::from(channels & 0x0f);
                let asc: u16 = (obj_type << 11) | (freq_idx << 7) | (ch_cfg << 3);
                format!("{asc:04X}")
            }
        }
    }
}

impl fmt::Display for AudioCodec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AacLc {
                sample_rate,
                channels,
            } => write!(f, "AAC-LC {sample_rate}Hz/{channels}ch"),
        }
    }
}

/// Snapshot of cached video codec parameter sets for SDP generation.
#[derive(Debug, Clone, Default)]
pub struct ParamSets {
    pub vps: Option<Vec<u8>>,
    pub sps: Option<Vec<u8>>,
    pub pps: Option<Vec<u8>>,
}

/// Build an RFC 4566 SDP description for a video-only stream.
pub fn build_sdp(stream_name: &str, codec: Codec, params: &ParamSets) -> String {
    build_sdp_with_audio(stream_name, codec, params, None)
}

/// Build an RFC 4566 SDP description for a video track (`trackID=0`) with an
/// optional RFC 3640 `MPEG4-GENERIC` AAC audio track (`trackID=1`).
pub fn build_sdp_with_audio(
    stream_name: &str,
    codec: Codec,
    params: &ParamSets,
    audio: Option<AudioCodec>,
) -> String {
    let mut sdp = String::with_capacity(768);
    sdp.push_str("v=0\r\n");
    sdp.push_str("o=- 0 0 IN IP4 0.0.0.0\r\n");
    sdp.push_str("s=argus-rl ");
    sdp.push_str(stream_name);
    sdp.push_str("\r\n");
    sdp.push_str("c=IN IP4 0.0.0.0\r\n");
    sdp.push_str("t=0 0\r\n");
    sdp.push_str("a=control:*\r\n");
    sdp.push_str(&format!("m=video 0 RTP/AVP {RTP_PAYLOAD_TYPE}\r\n"));
    sdp.push_str(&format!(
        "a=rtpmap:{RTP_PAYLOAD_TYPE} {}/90000\r\n",
        codec.rtp_encoding_name()
    ));

    match codec {
        Codec::H265 => {
            let mut parts: Vec<String> = Vec::with_capacity(3);
            if let Some(ref vps) = params.vps {
                parts.push(format!("sprop-vps={}", base64::encode(vps)));
            }
            if let Some(ref sps) = params.sps {
                parts.push(format!("sprop-sps={}", base64::encode(sps)));
            }
            if let Some(ref pps) = params.pps {
                parts.push(format!("sprop-pps={}", base64::encode(pps)));
            }
            if !parts.is_empty() {
                sdp.push_str(&format!(
                    "a=fmtp:{RTP_PAYLOAD_TYPE} {}\r\n",
                    parts.join(";")
                ));
            }
        }
        Codec::H264 => {
            let mut parts: Vec<String> = Vec::with_capacity(3);
            parts.push("packetization-mode=1".to_owned());
            if let Some(ref sps) = params.sps
                && sps.len() >= 4
            {
                parts.push(format!(
                    "profile-level-id={:02X}{:02X}{:02X}",
                    sps[1], sps[2], sps[3]
                ));
            }
            if let (Some(sps), Some(pps)) = (&params.sps, &params.pps) {
                parts.push(format!(
                    "sprop-parameter-sets={},{}",
                    base64::encode(sps),
                    base64::encode(pps)
                ));
            }
            sdp.push_str(&format!(
                "a=fmtp:{RTP_PAYLOAD_TYPE} {}\r\n",
                parts.join(";")
            ));
        }
    }

    sdp.push_str("a=control:trackID=0\r\n");

    if let Some(audio_codec) = audio {
        let rate = audio_codec.sample_rate();
        let ch = audio_codec.channels();
        let cfg_hex = audio_codec.audio_specific_config_hex();
        sdp.push_str(&format!("m=audio 0 RTP/AVP {RTP_AUDIO_PAYLOAD_TYPE}\r\n"));
        sdp.push_str(&format!(
            "a=rtpmap:{RTP_AUDIO_PAYLOAD_TYPE} mpeg4-generic/{rate}/{ch}\r\n"
        ));
        sdp.push_str(&format!(
            "a=fmtp:{RTP_AUDIO_PAYLOAD_TYPE} streamtype=5;profile-level-id=1;mode=AAC-hbr;sizelength=13;indexlength=3;indexdeltalength=3;config={cfg_hex}\r\n"
        ));
        sdp.push_str("a=control:trackID=1\r\n");
    }

    sdp
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_hevc_sdp_with_sprop_vps_sps_pps() {
        let params = ParamSets {
            vps: Some(vec![0x40, 0x01, 0x0c]),
            sps: Some(vec![0x42, 0x01, 0x01]),
            pps: Some(vec![0x44, 0x01, 0xc0]),
        };
        let sdp = build_sdp("main", Codec::H265, &params);
        assert!(sdp.contains("a=rtpmap:96 H265/90000\r\n"));
        assert!(sdp.contains("a=fmtp:96 sprop-vps=QAEM;sprop-sps=QgEB;sprop-pps=RAHA\r\n"));
        assert!(sdp.contains("a=control:trackID=0\r\n"));
        assert!(!sdp.contains("m=audio"));
    }

    #[test]
    fn formats_h264_sdp_with_profile_level_id_and_sprop() {
        let params = ParamSets {
            vps: None,
            sps: Some(vec![0x67, 0x4d, 0x00, 0x1f, 0x9a]),
            pps: Some(vec![0x68, 0xee, 0x3c, 0x80]),
        };
        let sdp = build_sdp("sub", Codec::H264, &params);
        assert!(sdp.contains("a=rtpmap:96 H264/90000\r\n"));
        assert!(sdp.contains("packetization-mode=1;profile-level-id=4D001F;sprop-parameter-sets="));
        assert!(sdp.contains("Z00AH5o=,aO48gA=="));
    }

    #[test]
    fn formats_multi_track_sdp_with_16khz_mono_aac_config_1408() {
        let params = ParamSets {
            vps: Some(vec![0x40, 0x01, 0x0c]),
            sps: Some(vec![0x42, 0x01, 0x01]),
            pps: Some(vec![0x44, 0x01, 0xc0]),
        };
        let sdp = build_sdp_with_audio(
            "main",
            Codec::H265,
            &params,
            Some(AudioCodec::aac_lc_16k_mono()),
        );
        assert!(sdp.contains("m=video 0 RTP/AVP 96\r\n"));
        assert!(sdp.contains("a=control:trackID=0\r\n"));
        assert!(sdp.contains("m=audio 0 RTP/AVP 97\r\n"));
        assert!(sdp.contains("a=rtpmap:97 mpeg4-generic/16000/1\r\n"));
        assert!(sdp.contains(
            "a=fmtp:97 streamtype=5;profile-level-id=1;mode=AAC-hbr;sizelength=13;indexlength=3;indexdeltalength=3;config=1408\r\n"
        ));
        assert!(sdp.contains("a=control:trackID=1\r\n"));
    }

    #[test]
    fn audio_specific_config_hex_standard_rates() {
        assert_eq!(
            AudioCodec::aac_lc_16k_mono().audio_specific_config_hex(),
            "1408"
        );
        assert_eq!(
            AudioCodec::AacLc {
                sample_rate: 44_100,
                channels: 2,
            }
            .audio_specific_config_hex(),
            "1210"
        );
        assert_eq!(
            AudioCodec::AacLc {
                sample_rate: 48_000,
                channels: 2,
            }
            .audio_specific_config_hex(),
            "1190"
        );
    }
}
