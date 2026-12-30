//! Safe RAII HDAL audio capture (`audiocap`) and encoder (`audioenc`) wrappers.
//!
//! Matches the verified bring-up and reverse teardown sequences in
//! cleanroom `IPC_56064M8MP` audio ABI specification (`07` §4 `[V]`).
//!
//! Recommended local declaration order (Rust drops in exact reverse order):
//! 1. `AudioCap`, `AudioEnc` (`init` / Drop: `uninit`)
//! 2. `AudioCapCtrl` (`open_ctrl` -> `set_dev_config` **before** opening data path, `set_drv_config`, `set_volume`)
//! 3. `AudioCapPath`, `AudioEncPath` (`open_path` -> `set_in` / `set_path_config` / `set_out`)
//! 4. `AudioCapBind` (`bind(HD_AUDIOCAP_0_OUT_0, HD_AUDIOENC_0_IN_0)` / Drop: 1-arg `unbind`)
//! 5. `StartedAudioCap`, `StartedAudioEnc` (`start` [+ `BUFINFO`/`mmap`] / Drop: `stop` [+ `munmap`])

use core::ffi::c_void;
use std::sync::Arc;

use nvt_hdal_sys::{
    HD_AUDIO_BIT_WIDTH_16, HD_AUDIO_BS_SIGN, HD_AUDIO_CODEC_AAC, HD_AUDIO_MONO_LEFT,
    HD_AUDIO_SOUND_MODE_MONO, HD_AUDIO_SR_16000, HD_AUDIOCAP_PARAM_BUFINFO,
    HD_AUDIOCAP_PARAM_DEV_CONFIG, HD_AUDIOCAP_PARAM_DRV_CONFIG, HD_AUDIOCAP_PARAM_IN,
    HD_AUDIOCAP_PARAM_OUT, HD_AUDIOCAP_PARAM_OUT_AEC, HD_AUDIOCAP_PARAM_OUT_ANR,
    HD_AUDIOCAP_PARAM_VOLUME, HD_AUDIOENC_PARAM_BUFINFO, HD_AUDIOENC_PARAM_IN,
    HD_AUDIOENC_PARAM_OUT, HD_AUDIOENC_PARAM_PATH_CONFIG, HD_AUDIOENC_PARAM_PATH_CONFIG2,
    HdAudioBs, HdAudiocapBufInfo, HdAudiocapDevConfig, HdAudiocapDrvConfig, HdAudiocapIn,
    HdAudiocapOut, HdAudiocapOutAec, HdAudiocapOutAnr, HdAudiocapVolume, HdAudioencBufInfo,
    HdAudioencIn, HdAudioencOut, HdAudioencPathConfig, HdAudioencPathConfig2, HdPathId,
    HdVideoencBufInfo,
};

use crate::backend::HdalBackend;
use crate::error::{HdalError, Result, check};
use crate::pipeline::HdalContext;
use crate::ring::{MmapRingBuf, PackData};

/// Pre-populated verified `07` §4 audio configuration bundle for `IPC_56064M8MP` (16 kHz, 16-bit, mono AAC-LC).
#[derive(Debug, Clone, Copy)]
pub struct AudioPreset {
    pub cap_dev_cfg: HdAudiocapDevConfig,
    pub cap_drv_cfg: HdAudiocapDrvConfig,
    pub cap_in: HdAudiocapIn,
    pub cap_anr: HdAudiocapOutAnr,
    pub cap_volume: HdAudiocapVolume,
    pub enc_path_cfg: HdAudioencPathConfig,
    pub enc_in: HdAudioencIn,
    pub enc_out: HdAudioencOut,
}

impl AudioPreset {
    /// Verified `IPC_56064M8MP` onboard mic preset (`07` §4 `[V]`): 16 kHz, 16-bit, mono, 1024 samples/frame
    /// (64 ms), `frame_num_max = 10`, ANR enabled (`suppress=30, hpf=160 Hz, bias=9`), AEC off,
    /// left channel (`mono = 0`), volume `100`, AAC-LC (kernel auto-selects 64 kbps).
    ///
    /// Pass `adts = false` for raw AAC-LC frames (RFC 3640 `MPEG4-GENERIC`) or `adts = true`
    /// to prepend 7-byte ADTS headers.
    pub fn default_aac_16k_mono(adts: bool) -> Self {
        let anr = HdAudiocapOutAnr {
            enabled: 1,
            suppress_level: 30,
            hpf_cut_off_freq: 160,
            bias_sensitive: 9,
        };
        let mut dev = HdAudiocapDevConfig::zeroed();
        dev.in_max_sample_rate = HD_AUDIO_SR_16000;
        dev.in_max_sample_bit = HD_AUDIO_BIT_WIDTH_16;
        dev.in_max_mode = HD_AUDIO_SOUND_MODE_MONO;
        dev.in_max_frame_sample = 1024;
        dev.frame_num_max = 10;
        dev.out_max_sample_rate = 0;
        dev.anr_max = anr;

        let mut drv = HdAudiocapDrvConfig::zeroed();
        drv.mono = HD_AUDIO_MONO_LEFT;

        Self {
            cap_dev_cfg: dev,
            cap_drv_cfg: drv,
            cap_in: HdAudiocapIn {
                sample_rate: HD_AUDIO_SR_16000,
                sample_bit: HD_AUDIO_BIT_WIDTH_16,
                mode: HD_AUDIO_SOUND_MODE_MONO,
                frame_sample: 1024,
            },
            cap_anr: anr,
            cap_volume: HdAudiocapVolume { volume: 100 },
            enc_path_cfg: HdAudioencPathConfig {
                codec_type: HD_AUDIO_CODEC_AAC,
                sample_rate: HD_AUDIO_SR_16000,
                sample_bit: HD_AUDIO_BIT_WIDTH_16,
                mode: HD_AUDIO_SOUND_MODE_MONO,
            },
            enc_in: HdAudioencIn {
                sample_rate: HD_AUDIO_SR_16000,
                sample_bit: HD_AUDIO_BIT_WIDTH_16,
                mode: HD_AUDIO_SOUND_MODE_MONO,
            },
            enc_out: HdAudioencOut {
                codec_type: HD_AUDIO_CODEC_AAC,
                aac_adts: u32::from(adts),
            },
        }
    }
}

// ---------------------------------------------------------------------------
// AudioCap RAII wrappers
// ---------------------------------------------------------------------------

pub struct AudioCap<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> AudioCap<B> {
    pub fn init(ctx: &HdalContext<B>) -> Result<Self> {
        let backend = Arc::clone(ctx.backend());
        check("hd_audiocap_init", backend.audiocap_init())?;
        Ok(Self { backend })
    }

    pub fn open_ctrl(&self, ctrl_id: HdPathId) -> Result<AudioCapCtrl<B>> {
        let mut path_id = 0;
        check(
            "hd_audiocap_open(ctrl)",
            self.backend.audiocap_open(0, ctrl_id, &mut path_id),
        )?;
        Ok(AudioCapCtrl {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }

    pub fn open_path(&self, in_id: HdPathId, out_id: HdPathId) -> Result<AudioCapPath<B>> {
        let mut path_id = 0;
        check(
            "hd_audiocap_open",
            self.backend.audiocap_open(in_id, out_id, &mut path_id),
        )?;
        Ok(AudioCapPath {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }

    pub fn bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> Result<AudioCapBind<B>> {
        check(
            "hd_audiocap_bind",
            self.backend.audiocap_bind(out_id, dest_in_id),
        )?;
        Ok(AudioCapBind {
            backend: Arc::clone(&self.backend),
            out_id,
        })
    }
}

impl<B: HdalBackend> Drop for AudioCap<B> {
    fn drop(&mut self) {
        let _ = self.backend.audiocap_uninit();
    }
}

pub struct AudioCapCtrl<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> AudioCapCtrl<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    /// Sets `HD_AUDIOCAP_PARAM_DEV_CONFIG` (must be called before `open_path`, `07` §3.1).
    pub fn set_dev_config(&self, cfg: &HdAudiocapDevConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_DEV_CONFIG,
                (cfg as *const HdAudiocapDevConfig).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(DEV_CONFIG)", rc)
    }

    pub fn set_drv_config(&self, cfg: &HdAudiocapDrvConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_DRV_CONFIG,
                (cfg as *const HdAudiocapDrvConfig).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(DRV_CONFIG)", rc)
    }

    /// Sets capture volume (`0..=160`; control path only, `07` §3.1).
    pub fn set_volume(&self, vol: &HdAudiocapVolume) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_VOLUME,
                (vol as *const HdAudiocapVolume).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(VOLUME)", rc)
    }

    pub fn get_bufinfo(&self) -> Result<HdAudiocapBufInfo> {
        let mut info = HdAudiocapBufInfo::default();
        let rc = unsafe {
            self.backend.audiocap_get(
                self.path_id,
                HD_AUDIOCAP_PARAM_BUFINFO,
                (&mut info as *mut HdAudiocapBufInfo).cast::<c_void>(),
            )
        };
        check("hd_audiocap_get(BUFINFO)", rc)?;
        Ok(info)
    }
}

impl<B: HdalBackend> Drop for AudioCapCtrl<B> {
    fn drop(&mut self) {
        let _ = self.backend.audiocap_close(self.path_id);
    }
}

pub struct AudioCapPath<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> AudioCapPath<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_in(&self, cfg: &HdAudiocapIn) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_IN,
                (cfg as *const HdAudiocapIn).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(IN)", rc)
    }

    pub fn set_out(&self, cfg: &HdAudiocapOut) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_OUT,
                (cfg as *const HdAudiocapOut).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(OUT)", rc)
    }

    pub fn set_out_aec(&self, cfg: &HdAudiocapOutAec) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_OUT_AEC,
                (cfg as *const HdAudiocapOutAec).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(OUT_AEC)", rc)
    }

    pub fn set_out_anr(&self, cfg: &HdAudiocapOutAnr) -> Result<()> {
        let rc = unsafe {
            self.backend.audiocap_set(
                self.path_id,
                HD_AUDIOCAP_PARAM_OUT_ANR,
                (cfg as *const HdAudiocapOutAnr).cast::<c_void>(),
            )
        };
        check("hd_audiocap_set(OUT_ANR)", rc)
    }

    pub fn start(&self) -> Result<StartedAudioCap<'_, B>> {
        check(
            "hd_audiocap_start",
            self.backend.audiocap_start(self.path_id),
        )?;
        Ok(StartedAudioCap { path: self })
    }
}

impl<B: HdalBackend> Drop for AudioCapPath<B> {
    fn drop(&mut self) {
        let _ = self.backend.audiocap_close(self.path_id);
    }
}

pub struct AudioCapBind<B: HdalBackend> {
    backend: Arc<B>,
    out_id: HdPathId,
}

impl<B: HdalBackend> Drop for AudioCapBind<B> {
    fn drop(&mut self) {
        let _ = self.backend.audiocap_unbind(self.out_id);
    }
}

pub struct StartedAudioCap<'a, B: HdalBackend> {
    path: &'a AudioCapPath<B>,
}

impl<B: HdalBackend> Drop for StartedAudioCap<'_, B> {
    fn drop(&mut self) {
        let _ = self.path.backend.audiocap_stop(self.path.path_id);
    }
}

// ---------------------------------------------------------------------------
// AudioEnc RAII wrappers + AudioBitstreamGuard
// ---------------------------------------------------------------------------

pub struct AudioEnc<B: HdalBackend> {
    backend: Arc<B>,
}

impl<B: HdalBackend> AudioEnc<B> {
    pub fn init(ctx: &HdalContext<B>) -> Result<Self> {
        let backend = Arc::clone(ctx.backend());
        check("hd_audioenc_init", backend.audioenc_init())?;
        Ok(Self { backend })
    }

    pub fn open_path(&self, in_id: HdPathId, out_id: HdPathId) -> Result<AudioEncPath<B>> {
        let mut path_id = 0;
        check(
            "hd_audioenc_open",
            self.backend.audioenc_open(in_id, out_id, &mut path_id),
        )?;
        Ok(AudioEncPath {
            backend: Arc::clone(&self.backend),
            path_id,
        })
    }
}

impl<B: HdalBackend> Drop for AudioEnc<B> {
    fn drop(&mut self) {
        let _ = self.backend.audioenc_uninit();
    }
}

pub struct AudioEncPath<B: HdalBackend> {
    backend: Arc<B>,
    path_id: HdPathId,
}

impl<B: HdalBackend> AudioEncPath<B> {
    pub fn path_id(&self) -> HdPathId {
        self.path_id
    }

    pub fn set_path_config(&self, cfg: &HdAudioencPathConfig) -> Result<()> {
        let rc = unsafe {
            self.backend.audioenc_set(
                self.path_id,
                HD_AUDIOENC_PARAM_PATH_CONFIG,
                (cfg as *const HdAudioencPathConfig).cast::<c_void>(),
            )
        };
        check("hd_audioenc_set(PATH_CONFIG)", rc)
    }

    pub fn set_path_config2(&self, cfg: &HdAudioencPathConfig2) -> Result<()> {
        let rc = unsafe {
            self.backend.audioenc_set(
                self.path_id,
                HD_AUDIOENC_PARAM_PATH_CONFIG2,
                (cfg as *const HdAudioencPathConfig2).cast::<c_void>(),
            )
        };
        check("hd_audioenc_set(PATH_CONFIG2)", rc)
    }

    pub fn set_in(&self, cfg: &HdAudioencIn) -> Result<()> {
        let rc = unsafe {
            self.backend.audioenc_set(
                self.path_id,
                HD_AUDIOENC_PARAM_IN,
                (cfg as *const HdAudioencIn).cast::<c_void>(),
            )
        };
        check("hd_audioenc_set(IN)", rc)
    }

    pub fn set_out(&self, cfg: &HdAudioencOut) -> Result<()> {
        let rc = unsafe {
            self.backend.audioenc_set(
                self.path_id,
                HD_AUDIOENC_PARAM_OUT,
                (cfg as *const HdAudioencOut).cast::<c_void>(),
            )
        };
        check("hd_audioenc_set(OUT)", rc)
    }

    /// Queries `HD_AUDIOENC_BUFINFO` (only succeeds once path is in `START` state, `07` §3.2).
    pub fn get_bufinfo(&self) -> Result<HdAudioencBufInfo> {
        let mut info = HdAudioencBufInfo::default();
        let rc = unsafe {
            self.backend.audioenc_get(
                self.path_id,
                HD_AUDIOENC_PARAM_BUFINFO,
                (&mut info as *mut HdAudioencBufInfo).cast::<c_void>(),
            )
        };
        check("hd_audioenc_get(BUFINFO)", rc)?;
        Ok(info)
    }

    /// Starts the audio encoder path, queries `BUFINFO`, and maps its bitstream ring buffer.
    ///
    /// On `Drop`, stops the encoder **before** unmapping the ring buffer.
    pub fn start_and_mmap(&self) -> Result<StartedAudioEnc<'_, B>> {
        check(
            "hd_audioenc_start",
            self.backend.audioenc_start(self.path_id),
        )?;
        let info = match self.get_bufinfo() {
            Ok(info) => info,
            Err(e) => {
                let _ = self.backend.audioenc_stop(self.path_id);
                return Err(e);
            }
        };
        let ring = match MmapRingBuf::map(
            Arc::clone(&self.backend),
            HdVideoencBufInfo {
                phy_addr: info.phy_addr,
                buf_size: info.buf_size,
            },
        ) {
            Ok(ring) => ring,
            Err(e) => {
                let _ = self.backend.audioenc_stop(self.path_id);
                return Err(e);
            }
        };
        Ok(StartedAudioEnc { path: self, ring })
    }
}

impl<B: HdalBackend> Drop for AudioEncPath<B> {
    fn drop(&mut self) {
        let _ = self.backend.audioenc_close(self.path_id);
    }
}

/// Running audio encoder paired with its mapped bitstream ring buffer.
///
/// Safe to share across `std::thread::scope` via `&StartedAudioEnc<'_, B>`.
pub struct StartedAudioEnc<'a, B: HdalBackend> {
    path: &'a AudioEncPath<B>,
    ring: MmapRingBuf<B>,
}

impl<'a, B: HdalBackend> StartedAudioEnc<'a, B> {
    #[inline]
    pub fn path_id(&self) -> HdPathId {
        self.path.path_id
    }

    #[inline]
    pub fn ring_buf(&self) -> &MmapRingBuf<B> {
        &self.ring
    }

    /// Pulls the next encoded audio packet with zero heap allocations.
    ///
    /// Returns `Err(HdalError::TimedOut)` (`-15`) if `wait_ms >= 0` expires without a packet.
    /// Returned `AudioBitstreamGuard` guarantees `hd_audioenc_release_out_buf` on `Drop`.
    pub fn pull_frame(&self, wait_ms: i32) -> Result<AudioBitstreamGuard<'_, B>> {
        let mut bs = HdAudioBs::default();
        check(
            "hd_audioenc_pull_out_buf",
            self.path
                .backend
                .audioenc_pull_out_buf(self.path.path_id, &mut bs, wait_ms),
        )?;
        let guard = AudioBitstreamGuard {
            backend: self.path.backend.as_ref(),
            path_id: self.path.path_id,
            bs,
            ring: &self.ring,
            released: false,
        };
        if guard.bs.sign != HD_AUDIO_BS_SIGN {
            return Err(HdalError::InvalidBitstream("unexpected HD_AUDIO_BS sign"));
        }
        if guard.bs.size == 0 {
            return Err(HdalError::InvalidBitstream("HD_AUDIO_BS size is zero"));
        }
        Ok(guard)
    }
}

impl<B: HdalBackend> Drop for StartedAudioEnc<'_, B> {
    fn drop(&mut self) {
        // Runs BEFORE `self.ring` drops, ensuring encoder stops before ring unmaps.
        let _ = self.path.backend.audioenc_stop(self.path.path_id);
    }
}

/// RAII guard for a pulled `HdAudioBs`. Always calls `hd_audioenc_release_out_buf` on drop.
pub struct AudioBitstreamGuard<'a, B: HdalBackend> {
    backend: &'a B,
    path_id: HdPathId,
    bs: HdAudioBs,
    ring: &'a MmapRingBuf<B>,
    released: bool,
}

impl<'a, B: HdalBackend> AudioBitstreamGuard<'a, B> {
    #[inline]
    pub fn raw(&self) -> &HdAudioBs {
        &self.bs
    }

    #[inline]
    pub fn codec(&self) -> u32 {
        self.bs.acodec_format
    }

    #[inline]
    pub fn timestamp_us(&self) -> u64 {
        self.bs.timestamp
    }

    #[inline]
    pub fn size(&self) -> usize {
        self.bs.size as usize
    }

    /// Returns a zero-allocation view into the mapped audio bitstream ring buffer.
    #[inline]
    pub fn data(&self) -> Result<PackData<'_>> {
        self.ring.slice(self.bs.phy_addr, self.bs.size)
    }

    /// Explicitly releases the audio bitstream buffer and propagates any release error.
    pub fn release(mut self) -> Result<()> {
        self.released = true;
        check(
            "hd_audioenc_release_out_buf",
            self.backend
                .audioenc_release_out_buf(self.path_id, &self.bs),
        )
    }
}

impl<B: HdalBackend> Drop for AudioBitstreamGuard<'_, B> {
    fn drop(&mut self) {
        if !self.released {
            self.released = true;
            let _ = self
                .backend
                .audioenc_release_out_buf(self.path_id, &self.bs);
        }
    }
}
