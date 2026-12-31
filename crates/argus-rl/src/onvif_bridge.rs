//! Bridge connecting `onvif_lite::OnvifService` directly to the live `argus-rl` daemon.
//!
//! Mounted on the existing `:8080` HTTP/1.1 server at `/onvif/{device,media,ptz}_service`
//! with zero extra threads or listening ports. Credentials stay synchronized live with
//! `POST /api/v1/auth` via a shared `RwLock<Option<OnvifCredentials>>` (fail-closed when
//! unset, while `GetSystemDateAndTime` stays unauthenticated per ONVIF Core Spec §5.12.2).

use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, RwLock};

use nvt_board::{PanDir, TiltDir};
use onvif_lite::{
    AudioEncoderConfig, DeviceInfo, MediaProfile, NetworkInterfaceInfo, OnvifBackend,
    OnvifCredentials, OnvifError, OnvifService, OnvifVideoEncoding, PtzCapabilities, PtzPosition,
    VideoEncoderConfig,
};

use crate::api_json::VideoConfigView;
use crate::daemon::AfPtzHandle;

/// Shared ONVIF backend wired into `DaemonHttpHooks` and `HttpServerHandle`.
pub struct DaemonOnvifBackend {
    creds: Arc<RwLock<Option<OnvifCredentials>>>,
    sensor_name: String,
    sys_root: PathBuf,
    rtsp_port: u16,
    audio_enabled: bool,
    video_state: Arc<Mutex<VideoConfigView>>,
    af_ptz: Arc<AfPtzHandle>,
    pending_reboot: Arc<AtomicBool>,
}

impl DaemonOnvifBackend {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        creds: Arc<RwLock<Option<OnvifCredentials>>>,
        sensor_name: String,
        sys_root: PathBuf,
        rtsp_port: u16,
        audio_enabled: bool,
        video_state: Arc<Mutex<VideoConfigView>>,
        af_ptz: Arc<AfPtzHandle>,
        pending_reboot: Arc<AtomicBool>,
    ) -> Arc<OnvifService<Self>> {
        Arc::new(OnvifService::new(Arc::new(Self {
            creds,
            sensor_name,
            sys_root,
            rtsp_port,
            audio_enabled,
            video_state,
            af_ptz,
            pending_reboot,
        })))
    }

    fn read_eth0_mac(&self) -> String {
        fs::read_to_string(self.sys_root.join("class/net/eth0/address"))
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "02:00:00:00:00:00".to_owned())
    }
}

impl OnvifBackend for DaemonOnvifBackend {
    fn credentials(&self) -> Option<OnvifCredentials> {
        self.creds.read().unwrap_or_else(|e| e.into_inner()).clone()
    }

    fn device_info(&self) -> DeviceInfo {
        let mac = self.read_eth0_mac();
        let serial = mac.replace(':', "").to_ascii_uppercase();
        DeviceInfo {
            manufacturer: "argus-rl".to_owned(),
            model: self.sensor_name.clone(),
            firmware_version: env!("CARGO_PKG_VERSION").to_owned(),
            serial_number: serial,
            hardware_id: "Novatek".to_owned(),
        }
    }

    fn hostname(&self) -> String {
        fs::read_to_string("/proc/sys/kernel/hostname")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "argus-rl".to_owned())
    }

    fn network_interfaces(&self) -> Vec<NetworkInterfaceInfo> {
        vec![NetworkInterfaceInfo {
            token: "eth0".to_owned(),
            name: "eth0".to_owned(),
            hw_address: self.read_eth0_mac(),
            ipv4_address: None,
            ipv4_prefix_len: 24,
            dhcp: true,
        }]
    }

    fn media_profiles(&self) -> Vec<MediaProfile> {
        let st = *self.video_state.lock().unwrap_or_else(|e| e.into_inner());
        let audio = if self.audio_enabled {
            Some(AudioEncoderConfig {
                token: "aenc_main".to_owned(),
                name: "AAC16kMono".to_owned(),
                sample_rate_hz: 16_000,
                bitrate_kbps: 64,
                channels: 1,
            })
        } else {
            None
        };

        vec![
            MediaProfile {
                token: "profile_main".to_owned(),
                name: "MainStream".to_owned(),
                video_source_token: "video_source_0".to_owned(),
                video_encoder: VideoEncoderConfig {
                    token: "venc_main".to_owned(),
                    name: "MainH265".to_owned(),
                    encoding: OnvifVideoEncoding::H265,
                    width: st.main.width,
                    height: st.main.height,
                    fps: st.main.fps,
                    gop: st.main.gop,
                    bitrate_kbps: (st.main.bitrate_bps / 1000).max(64),
                    rtsp_path: "/main".to_owned(),
                    rtsp_port: self.rtsp_port,
                },
                audio_encoder: audio,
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
                    width: st.sub.width,
                    height: st.sub.height,
                    fps: st.sub.fps,
                    gop: st.sub.gop,
                    bitrate_kbps: (st.sub.bitrate_bps / 1000).max(32),
                    rtsp_path: "/sub".to_owned(),
                    rtsp_port: self.rtsp_port,
                },
                audio_encoder: None,
                snapshot_path: "/snapshot.jpg".to_owned(),
            },
        ]
    }

    fn system_reboot(&self) -> Result<String, OnvifError> {
        self.pending_reboot.store(true, Ordering::Release);
        Ok("Rebooting".to_owned())
    }

    fn ptz_capabilities(&self) -> PtzCapabilities {
        let has_pt = self.af_ptz.has_ptz();
        let has_zoom = self.af_ptz.has_lens();
        if !has_pt && !has_zoom {
            return PtzCapabilities::none();
        }
        PtzCapabilities {
            supported: true,
            has_pan_tilt: has_pt,
            has_zoom,
            pan_range: (-1.0, 1.0),
            tilt_range: (-1.0, 1.0),
            zoom_range: (0.0, 1.0),
        }
    }

    fn ptz_status(&self) -> Result<PtzPosition, OnvifError> {
        if !self.af_ptz.has_ptz() && !self.af_ptz.has_lens() {
            return Err(OnvifError::NotSupported);
        }
        let (pan, tilt, pan_tilt_moving) = if self.af_ptz.has_ptz() {
            let caps = self
                .af_ptz
                .ptz_capabilities()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            let pos = self
                .af_ptz
                .ptz_position()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            let busy = self
                .af_ptz
                .ptz_is_busy()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            let pan_norm = normalize_axis(pos.pan, 0, caps.pan_max);
            let tilt_norm = normalize_axis(pos.tilt, caps.tilt_min, caps.tilt_max);
            (pan_norm, tilt_norm, busy.pan || busy.tilt)
        } else {
            (0.0, 0.0, false)
        };

        let (zoom, zoom_moving) = if self.af_ptz.has_lens() {
            let z = self
                .af_ptz
                .zoom_pos()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            let zb = self
                .af_ptz
                .is_zoom_busy()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            ((f32::from(z) / 1171.0).clamp(0.0, 1.0), zb)
        } else {
            (0.0, false)
        };

        Ok(PtzPosition {
            pan,
            tilt,
            zoom,
            pan_tilt_moving,
            zoom_moving,
        })
    }

    fn ptz_continuous_move(
        &self,
        pan_vel: f32,
        tilt_vel: f32,
        zoom_vel: f32,
    ) -> Result<(), OnvifError> {
        if !self.af_ptz.has_ptz() && !self.af_ptz.has_lens() {
            return Err(OnvifError::NotSupported);
        }
        if self.af_ptz.has_ptz() {
            let pan_dir = if pan_vel < -0.05 {
                PanDir::Left
            } else if pan_vel > 0.05 {
                PanDir::Right
            } else {
                PanDir::Stop
            };
            let tilt_dir = if tilt_vel > 0.05 {
                TiltDir::Up
            } else if tilt_vel < -0.05 {
                TiltDir::Down
            } else {
                TiltDir::Stop
            };
            let mag = pan_vel.abs().max(tilt_vel.abs()).clamp(0.0, 1.0);
            let speed = ((mag * 64.0).round() as u8).clamp(1, 64);
            self.af_ptz
                .ptz_move_continuous(pan_dir, tilt_dir, speed)
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
        }
        if self.af_ptz.has_lens() && zoom_vel.abs() > 0.05 {
            let step = (zoom_vel * 50.0).round() as i32;
            if step != 0 {
                let _ = self
                    .af_ptz
                    .zoom_step(step)
                    .map_err(|e| OnvifError::Internal(e.to_string()))?;
            }
        }
        Ok(())
    }

    fn ptz_absolute_move(
        &self,
        pan: Option<f32>,
        tilt: Option<f32>,
        zoom: Option<f32>,
    ) -> Result<(), OnvifError> {
        if !self.af_ptz.has_ptz() && !self.af_ptz.has_lens() {
            return Err(OnvifError::NotSupported);
        }
        if (pan.is_some() || tilt.is_some()) && self.af_ptz.has_ptz() {
            let caps = self
                .af_ptz
                .ptz_capabilities()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            let cur = self
                .af_ptz
                .ptz_position()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
            let target_pan = pan.map_or(cur.pan, |v| denormalize_axis(v, 0, caps.pan_max));
            let target_tilt = tilt.map_or(cur.tilt, |v| {
                denormalize_axis(v, caps.tilt_min, caps.tilt_max)
            });
            self.af_ptz
                .ptz_move_to(target_pan, target_tilt, 32)
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
        }
        if let Some(z) = zoom
            && self.af_ptz.has_lens()
        {
            let target_z = (z.clamp(0.0, 1.0) * 1171.0).round() as u16;
            self.af_ptz
                .zoom_to(target_z)
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
        }
        Ok(())
    }

    fn ptz_stop(&self, stop_pan_tilt: bool, stop_zoom: bool) -> Result<(), OnvifError> {
        if !self.af_ptz.has_ptz() && !self.af_ptz.has_lens() {
            return Err(OnvifError::NotSupported);
        }
        if stop_pan_tilt || stop_zoom {
            self.af_ptz
                .stop_all()
                .map_err(|e| OnvifError::Internal(e.to_string()))?;
        }
        Ok(())
    }
}

fn normalize_axis(val: u16, min: u16, max: u16) -> f32 {
    if max <= min {
        return 0.0;
    }
    let frac = f32::from(val.saturating_sub(min)) / f32::from(max - min);
    (frac * 2.0 - 1.0).clamp(-1.0, 1.0)
}

fn denormalize_axis(norm: f32, min: u16, max: u16) -> u16 {
    if max <= min {
        return min;
    }
    let frac = ((norm.clamp(-1.0, 1.0)) + 1.0) * 0.5;
    let span = f32::from(max - min);
    min.saturating_add((frac * span).round() as u16).min(max)
}
