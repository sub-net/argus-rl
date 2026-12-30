//! Cleanroom Novatek HDAL audio (`audiocap` / `audioenc`) C ABI types, constants,
//! path IDs, and compile-time layout assertions.
//!
//! Derived strictly from cleanroom `IPC_56064M8MP` audio ABI specification (`07` `[V]`).

use core::mem::{offset_of, size_of};

use crate::types::{HdCommonMemVbBlk, HdPathId, hd_ctrl_id, hd_in_id, hd_out_id};

// ---------------------------------------------------------------------------
// Device bases & canonical path IDs (`07` §0, §4) `[V]`
// ---------------------------------------------------------------------------

pub const HD_DAL_AUDIOCAP_BASE: u32 = 0x1000;
pub const HD_DAL_AUDIOOUT_BASE: u32 = 0x1100;
pub const HD_DAL_AUDIOENC_BASE: u32 = 0x1200;
pub const HD_DAL_AUDIODEC_BASE: u32 = 0x1300;

#[inline]
pub const fn hd_audiocap_ctrl(dev_idx: u32) -> HdPathId {
    hd_ctrl_id(HD_DAL_AUDIOCAP_BASE, dev_idx)
}
#[inline]
pub const fn hd_audiocap_in(dev_idx: u32, in_idx: u32) -> HdPathId {
    hd_in_id(HD_DAL_AUDIOCAP_BASE, dev_idx, in_idx)
}
#[inline]
pub const fn hd_audiocap_out(dev_idx: u32, out_idx: u32) -> HdPathId {
    hd_out_id(HD_DAL_AUDIOCAP_BASE, dev_idx, out_idx)
}

#[inline]
pub const fn hd_audioenc_ctrl(dev_idx: u32) -> HdPathId {
    hd_ctrl_id(HD_DAL_AUDIOENC_BASE, dev_idx)
}
#[inline]
pub const fn hd_audioenc_in(dev_idx: u32, in_idx: u32) -> HdPathId {
    hd_in_id(HD_DAL_AUDIOENC_BASE, dev_idx, in_idx)
}
#[inline]
pub const fn hd_audioenc_out(dev_idx: u32, out_idx: u32) -> HdPathId {
    hd_out_id(HD_DAL_AUDIOENC_BASE, dev_idx, out_idx)
}

pub const HD_AUDIOCAP_0_CTRL: HdPathId = hd_audiocap_ctrl(0);
pub const HD_AUDIOCAP_0_IN_0: HdPathId = hd_audiocap_in(0, 0);
pub const HD_AUDIOCAP_0_OUT_0: HdPathId = hd_audiocap_out(0, 0);

pub const HD_AUDIOENC_0_CTRL: HdPathId = hd_audioenc_ctrl(0);
pub const HD_AUDIOENC_0_IN_0: HdPathId = hd_audioenc_in(0, 0);
pub const HD_AUDIOENC_0_OUT_0: HdPathId = hd_audioenc_out(0, 0);

// ---------------------------------------------------------------------------
// Shared audio enums & FOURCCs (`07` §2, §3.3) `[V]`
// ---------------------------------------------------------------------------

pub const HD_AUDIO_SR_8000: u32 = 8000;
pub const HD_AUDIO_SR_11025: u32 = 11025;
pub const HD_AUDIO_SR_12000: u32 = 12000;
pub const HD_AUDIO_SR_16000: u32 = 16000;
pub const HD_AUDIO_SR_22050: u32 = 22050;
pub const HD_AUDIO_SR_24000: u32 = 24000;
pub const HD_AUDIO_SR_32000: u32 = 32000;
pub const HD_AUDIO_SR_44100: u32 = 44100;
pub const HD_AUDIO_SR_48000: u32 = 48000;

pub const HD_AUDIO_BIT_WIDTH_8: u32 = 8;
pub const HD_AUDIO_BIT_WIDTH_16: u32 = 16;

pub const HD_AUDIO_SOUND_MODE_MONO: u32 = 1;
pub const HD_AUDIO_SOUND_MODE_STEREO: u32 = 2;
pub const HD_AUDIO_SOUND_MODE_STEREO_PLANAR: u32 = 3;

pub const HD_AUDIO_MONO_LEFT: u32 = 0;
pub const HD_AUDIO_MONO_RIGHT: u32 = 1;

pub const HD_AUDIO_CODEC_PCM: u32 = 1;
pub const HD_AUDIO_CODEC_AAC: u32 = 2;
pub const HD_AUDIO_CODEC_ULAW: u32 = 4;
pub const HD_AUDIO_CODEC_ALAW: u32 = 5;

pub const HD_AUDIO_FRAME_SIGN: u32 = 0x4d52_4641; // "AFRM" little-endian
pub const HD_AUDIO_BS_SIGN: u32 = 0x4d54_5341; // "ASTM" little-endian

/// Stock audio/small common pool block size (`09` §1.1: 96 KiB). `[V]`
pub const POOL_BLK_AUDIO_SMALL: u32 = 0x0001_8000;

// ---------------------------------------------------------------------------
// Parameter IDs (`07` §2) `[V]`
// ---------------------------------------------------------------------------

pub const HD_AUDIOCAP_PARAM_DEVCOUNT: u32 = 0;
pub const HD_AUDIOCAP_PARAM_SYSCAPS: u32 = 1;
pub const HD_AUDIOCAP_PARAM_SYSINFO: u32 = 2;
pub const HD_AUDIOCAP_PARAM_DEV_CONFIG: u32 = 3;
pub const HD_AUDIOCAP_PARAM_DRV_CONFIG: u32 = 4;
pub const HD_AUDIOCAP_PARAM_IN: u32 = 5;
pub const HD_AUDIOCAP_PARAM_OUT: u32 = 6;
pub const HD_AUDIOCAP_PARAM_OUT_AEC: u32 = 7;
pub const HD_AUDIOCAP_PARAM_OUT_ANR: u32 = 8;
pub const HD_AUDIOCAP_PARAM_VOLUME: u32 = 9;
pub const HD_AUDIOCAP_PARAM_BUFINFO: u32 = 10;

pub const HD_AUDIOENC_PARAM_DEVCOUNT: u32 = 0;
pub const HD_AUDIOENC_PARAM_SYSCAPS: u32 = 1;
pub const HD_AUDIOENC_PARAM_BUFINFO: u32 = 2;
pub const HD_AUDIOENC_PARAM_PATH_CONFIG: u32 = 3;
pub const HD_AUDIOENC_PARAM_IN: u32 = 4;
pub const HD_AUDIOENC_PARAM_OUT: u32 = 5;
pub const HD_AUDIOENC_PARAM_PATH_CONFIG2: u32 = 6;

// ---------------------------------------------------------------------------
// `audiocap` structs (`07` §3.1) `[V]`
// ---------------------------------------------------------------------------

/// `HD_AUDIOCAP_OUT_AEC` (param id 7, data path) — 36 B (`0x24`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudiocapOutAec {
    pub enabled: u32,
    pub leak_estimate_enabled: u32,
    pub leak_estimate_value: u32,
    pub noise_cancel_level: i32,
    pub echo_cancel_level: i32,
    pub filter_length: u32,
    pub frame_size: u32,
    pub notch_radius: u32,
    pub lb_channel: u32,
}

/// `HD_AUDIOCAP_OUT_ANR` (param id 8, data path) — 16 B (`0x10`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudiocapOutAnr {
    pub enabled: u32,
    pub suppress_level: u32,
    pub hpf_cut_off_freq: u32,
    pub bias_sensitive: u32,
}

/// `HD_AUDIOCAP_DEV_CONFIG` (param id 3, ctrl handle `0x1000ffff`) — 172 B (`0xac`). `[V]`
///
/// Must be set on the control path **before** opening a data path (`07` §3.1).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdAudiocapDevConfig {
    pub in_max_sample_rate: u32,
    pub in_max_sample_bit: u32,
    pub in_max_mode: u32,
    /// Samples per frame; must be a multiple of 4 (`IPC_56064M8MP`: `1024`).
    pub in_max_frame_sample: u32,
    /// DMA ring frame count; must be `>= 2` (`IPC_56064M8MP`: `10`).
    pub frame_num_max: u32,
    pub out_max_sample_rate: u32,
    pub aec_max: HdAudiocapOutAec,
    pub anr_max: HdAudiocapOutAnr,
    pub reserved: [u32; 24],
}

impl HdAudiocapDevConfig {
    pub const fn zeroed() -> Self {
        Self {
            in_max_sample_rate: 0,
            in_max_sample_bit: 0,
            in_max_mode: 0,
            in_max_frame_sample: 0,
            frame_num_max: 0,
            out_max_sample_rate: 0,
            aec_max: HdAudiocapOutAec {
                enabled: 0,
                leak_estimate_enabled: 0,
                leak_estimate_value: 0,
                noise_cancel_level: 0,
                echo_cancel_level: 0,
                filter_length: 0,
                frame_size: 0,
                notch_radius: 0,
                lb_channel: 0,
            },
            anr_max: HdAudiocapOutAnr {
                enabled: 0,
                suppress_level: 0,
                hpf_cut_off_freq: 0,
                bias_sensitive: 0,
            },
            reserved: [0; 24],
        }
    }
}

impl Default for HdAudiocapDevConfig {
    fn default() -> Self {
        Self::zeroed()
    }
}

/// `HD_AUDIOCAP_DRV_CONFIG` (param id 4, ctrl handle) — 148 B (`0x94`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdAudiocapDrvConfig {
    /// `0` = left channel, `1` = right channel (`IPC_56064M8MP`: `0`).
    pub mono: u32,
    pub reserved: [u32; 36],
}

impl HdAudiocapDrvConfig {
    pub const fn zeroed() -> Self {
        Self {
            mono: 0,
            reserved: [0; 36],
        }
    }
}

impl Default for HdAudiocapDrvConfig {
    fn default() -> Self {
        Self::zeroed()
    }
}

/// `HD_AUDIOCAP_IN` (param id 5, data path) — 16 B (`0x10`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudiocapIn {
    pub sample_rate: u32,
    pub sample_bit: u32,
    pub mode: u32,
    pub frame_sample: u32,
}

/// `HD_AUDIOCAP_OUT` (param id 6, data path) — 4 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudiocapOut {
    pub sample_rate: u32,
}

/// `HD_AUDIOCAP_VOLUME` (param id 9, `set` on ctrl only) — 4 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudiocapVolume {
    /// Capture gain `0..=160` (`0` = mute, `100` = default).
    pub volume: u32,
}

/// `HD_AUDIOCAP_BUFINFO` (param id 10, `get` on ctrl) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudiocapBufInfo {
    pub phy_addr: u32,
    pub buf_size: u32,
}

// ---------------------------------------------------------------------------
// `audioenc` structs (`07` §3.2) `[V]`
// ---------------------------------------------------------------------------

/// `HD_AUDIOENC_BUFINFO` (param id 2, `get` on data path after `START`) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioencBufInfo {
    pub phy_addr: u32,
    pub buf_size: u32,
}

/// `HD_AUDIOENC_PATH_CONFIG` (param id 3, data path) — 16 B (`0x10`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioencPathConfig {
    pub codec_type: u32,
    pub sample_rate: u32,
    pub sample_bit: u32,
    pub mode: u32,
}

/// `HD_AUDIOENC_PATH_CONFIG2` (param id 6, data path) — 20 B (`0x14`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioencPathConfig2 {
    pub codec_type: u32,
    pub sample_rate: u32,
    pub sample_bit: u32,
    pub mode: u32,
    /// Bitstream ring buffer duration in ms (`0` = kernel default `2000` ms).
    pub buf_ms: u32,
}

/// `HD_AUDIOENC_IN` (param id 4, data path) — 12 B (`0x0c`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioencIn {
    pub sample_rate: u32,
    pub sample_bit: u32,
    pub mode: u32,
}

/// `HD_AUDIOENC_OUT` (param id 5, data path) — 8 B. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioencOut {
    pub codec_type: u32,
    /// AAC only: `0` = raw AAC-LC frame, `1` = prepend 7-byte ADTS header.
    pub aac_adts: u32,
}

// ---------------------------------------------------------------------------
// Pull / push / release buffer structs (`07` §3.3) `[V]`
// ---------------------------------------------------------------------------

/// `HD_AUDIO_FRAME` — 64 B (`0x40`, 8-byte aligned). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioFrame {
    pub sign: u32,
    pub p_next: u32,
    pub ddr_id: u32,
    pub size: u32,
    pub phy_addr: [u32; 2],
    pub bit_width: u32,
    pub sound_mode: u32,
    pub sample_rate: u32,
    pub pad: u32,
    pub count: u64,
    pub timestamp: u64,
    pub blk: HdCommonMemVbBlk,
    pub reserved: u32,
}

/// `HD_AUDIO_BS` — 40 B (`0x28`, 8-byte aligned). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdAudioBs {
    pub sign: u32,
    pub p_next: u32,
    pub acodec_format: u32,
    pub pad: u32,
    pub timestamp: u64,
    pub size: u32,
    pub ddr_id: u32,
    pub phy_addr: u32,
    pub blk: HdCommonMemVbBlk,
}

// ---------------------------------------------------------------------------
// Compile-time ABI size & field-offset assertions (`07-hdal-audio-common.md`)
// ---------------------------------------------------------------------------

const _: () = {
    assert!(HD_AUDIOCAP_0_CTRL == 0x1000_ffff);
    assert!(HD_AUDIOCAP_0_IN_0 == 0x1000_0100);
    assert!(HD_AUDIOCAP_0_OUT_0 == 0x1000_0001);
    assert!(HD_AUDIOENC_0_CTRL == 0x1200_ffff);
    assert!(HD_AUDIOENC_0_IN_0 == 0x1200_0100);
    assert!(HD_AUDIOENC_0_OUT_0 == 0x1200_0001);

    assert!(size_of::<HdAudiocapOutAec>() == 0x24);
    assert!(offset_of!(HdAudiocapOutAec, noise_cancel_level) == 0x0c);
    assert!(offset_of!(HdAudiocapOutAec, lb_channel) == 0x20);

    assert!(size_of::<HdAudiocapOutAnr>() == 0x10);
    assert!(offset_of!(HdAudiocapOutAnr, hpf_cut_off_freq) == 0x08);
    assert!(offset_of!(HdAudiocapOutAnr, bias_sensitive) == 0x0c);

    assert!(size_of::<HdAudiocapDevConfig>() == 0xac);
    assert!(offset_of!(HdAudiocapDevConfig, in_max_sample_rate) == 0x00);
    assert!(offset_of!(HdAudiocapDevConfig, in_max_sample_bit) == 0x04);
    assert!(offset_of!(HdAudiocapDevConfig, in_max_mode) == 0x08);
    assert!(offset_of!(HdAudiocapDevConfig, in_max_frame_sample) == 0x0c);
    assert!(offset_of!(HdAudiocapDevConfig, frame_num_max) == 0x10);
    assert!(offset_of!(HdAudiocapDevConfig, out_max_sample_rate) == 0x14);
    assert!(offset_of!(HdAudiocapDevConfig, aec_max) == 0x18);
    assert!(offset_of!(HdAudiocapDevConfig, anr_max) == 0x3c);
    assert!(offset_of!(HdAudiocapDevConfig, reserved) == 0x4c);

    assert!(size_of::<HdAudiocapDrvConfig>() == 0x94);
    assert!(offset_of!(HdAudiocapDrvConfig, mono) == 0x00);
    assert!(offset_of!(HdAudiocapDrvConfig, reserved) == 0x04);

    assert!(size_of::<HdAudiocapIn>() == 0x10);
    assert!(offset_of!(HdAudiocapIn, sample_rate) == 0x00);
    assert!(offset_of!(HdAudiocapIn, sample_bit) == 0x04);
    assert!(offset_of!(HdAudiocapIn, mode) == 0x08);
    assert!(offset_of!(HdAudiocapIn, frame_sample) == 0x0c);

    assert!(size_of::<HdAudiocapOut>() == 4);
    assert!(size_of::<HdAudiocapVolume>() == 4);
    assert!(size_of::<HdAudiocapBufInfo>() == 8);
    assert!(offset_of!(HdAudiocapBufInfo, phy_addr) == 0x00);
    assert!(offset_of!(HdAudiocapBufInfo, buf_size) == 0x04);

    assert!(size_of::<HdAudioencBufInfo>() == 8);
    assert!(size_of::<HdAudioencPathConfig>() == 0x10);
    assert!(offset_of!(HdAudioencPathConfig, codec_type) == 0x00);
    assert!(offset_of!(HdAudioencPathConfig, sample_rate) == 0x04);
    assert!(offset_of!(HdAudioencPathConfig, sample_bit) == 0x08);
    assert!(offset_of!(HdAudioencPathConfig, mode) == 0x0c);

    assert!(size_of::<HdAudioencPathConfig2>() == 0x14);
    assert!(offset_of!(HdAudioencPathConfig2, buf_ms) == 0x10);

    assert!(size_of::<HdAudioencIn>() == 0x0c);
    assert!(offset_of!(HdAudioencIn, sample_rate) == 0x00);
    assert!(offset_of!(HdAudioencIn, sample_bit) == 0x04);
    assert!(offset_of!(HdAudioencIn, mode) == 0x08);

    assert!(size_of::<HdAudioencOut>() == 8);
    assert!(offset_of!(HdAudioencOut, codec_type) == 0x00);
    assert!(offset_of!(HdAudioencOut, aac_adts) == 0x04);

    assert!(size_of::<HdAudioFrame>() == 0x40);
    assert!(offset_of!(HdAudioFrame, sign) == 0x00);
    assert!(offset_of!(HdAudioFrame, p_next) == 0x04);
    assert!(offset_of!(HdAudioFrame, ddr_id) == 0x08);
    assert!(offset_of!(HdAudioFrame, size) == 0x0c);
    assert!(offset_of!(HdAudioFrame, phy_addr) == 0x10);
    assert!(offset_of!(HdAudioFrame, bit_width) == 0x18);
    assert!(offset_of!(HdAudioFrame, sound_mode) == 0x1c);
    assert!(offset_of!(HdAudioFrame, sample_rate) == 0x20);
    assert!(offset_of!(HdAudioFrame, count) == 0x28);
    assert!(offset_of!(HdAudioFrame, timestamp) == 0x30);
    assert!(offset_of!(HdAudioFrame, blk) == 0x38);
    assert!(offset_of!(HdAudioFrame, reserved) == 0x3c);

    assert!(size_of::<HdAudioBs>() == 0x28);
    assert!(offset_of!(HdAudioBs, sign) == 0x00);
    assert!(offset_of!(HdAudioBs, p_next) == 0x04);
    assert!(offset_of!(HdAudioBs, acodec_format) == 0x08);
    assert!(offset_of!(HdAudioBs, timestamp) == 0x10);
    assert!(offset_of!(HdAudioBs, size) == 0x18);
    assert!(offset_of!(HdAudioBs, ddr_id) == 0x1c);
    assert!(offset_of!(HdAudioBs, phy_addr) == 0x20);
    assert!(offset_of!(HdAudioBs, blk) == 0x24);
};
