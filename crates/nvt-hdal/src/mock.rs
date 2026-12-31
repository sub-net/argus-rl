//! Thread-safe in-memory `MockBackend` for host (`x86_64`) tests and `--dry-run-mock`.

use core::ffi::c_void;
use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex};

use nvt_hdal_sys::{
    H264_NALU_IDR, H264_NALU_PPS, H264_NALU_SLICE, H264_NALU_SPS, H265_NALU_IDR_W_RADL,
    H265_NALU_PPS, H265_NALU_SPS, H265_NALU_TRAIL_R, H265_NALU_VPS, HD_AUDIO_BS_SIGN,
    HD_AUDIO_CODEC_AAC, HD_AUDIOENC_PARAM_BUFINFO, HD_CODEC_TYPE_H264, HD_CODEC_TYPE_H265,
    HD_DAL_AUDIOENC_BASE, HD_DAL_VIDEOENC_BASE, HD_ERR_EINVAL, HD_ERR_INV_PARAM, HD_ERR_NOT_START,
    HD_ERR_NULL_PTR, HD_ERR_TIMEDOUT, HD_FRAME_TYPE_IDR, HD_FRAME_TYPE_P, HD_OK, HD_RC_MODE_CBR,
    HD_VIDEOENC_BS_SIGN, HD_VIDEOENC_PARAM_BUFINFO, HD_VIDEOENC_PARAM_IN_FRC,
    HD_VIDEOENC_PARAM_OUT_ENC_PARAM, HD_VIDEOENC_PARAM_OUT_RATE_CONTROL,
    HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME, HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT,
    HD_VIDEOPROC_PARAM_IN_MASK_ATTR, HD_VIDEOPROC_PARAM_OUT_FRC, HdAudioBs, HdAudioFrame,
    HdAudioencBufInfo, HdCommonMemInitConfig, HdCommonMemVbBlk, HdDim, HdH26xEncRcCbr,
    HdH26xEncRequestIframe, HdH26xEncTrigSnapshot, HdOsgMaskAttr, HdPathId, HdResult, HdVideoFrc,
    HdVideoencBs, HdVideoencBufInfo, HdVideoencOutH26x, HdVideoencPack, hd_path_id,
    is_hd_videoproc_mask_port,
    md::{HD_VIDEO_FRAME_SIGN, HdVideoFrame},
};

/// Minimal valid raw AAC-LC mono silence frame payload (no ADTS header).
pub const MOCK_AAC_RAW_PAYLOAD: &[u8] = &[0x01, 0x18, 0x20, 0x07, 0x00, 0x00, 0x00, 0x00];

/// Builds a 7-byte ADTS header (MPEG-4, AAC-LC, 16 kHz index 8, 1 ch) + raw payload.
pub fn build_mock_adts_frame(raw_payload: &[u8]) -> Vec<u8> {
    let frame_len = 7 + raw_payload.len();
    let mut out = Vec::with_capacity(frame_len);
    // Syncword 0xFFF, ID=0 (MPEG-4), layer=00, protection_absent=1 -> 0xFF, 0xF1
    out.push(0xff);
    out.push(0xf1);
    // profile=1 (AAC-LC -> bits 7..6 = 01), sampling_freq_index=8 (16 kHz -> 1000), private=0, ch_cfg[2]=0
    out.push((1 << 6) | (8 << 2));
    // ch_cfg[1:0]=01 (mono), orig/home/copy=0, frame_len[12:11]
    out.push((1 << 6) | (((frame_len >> 11) & 0x03) as u8));
    // frame_len[10:3]
    out.push(((frame_len >> 3) & 0xff) as u8);
    // frame_len[2:0] + buffer_fullness[10:6] (0x7FF)
    out.push((((frame_len & 0x07) as u8) << 5) | 0x1f);
    // buffer_fullness[5:0] + num_raw_data_blocks=0
    out.push(0xfc);
    out.extend_from_slice(raw_payload);
    out
}

/// Valid minimal JFIF JPEG image (`FF D8 ... FF D9`) emitted by `MockBackend` on `TRIG_SNAPSHOT`.
pub const MOCK_JPEG_BYTES: &[u8] = &[
    0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, b'J', b'F', b'I', b'F', 0x00, 0x01, 0x01, 0x00, 0x00, 0x01,
    0x00, 0x01, 0x00, 0x00, 0xff, 0xdb, 0x00, 0x43, 0x00, 0x08, 0x06, 0x06, 0x07, 0x06, 0x05, 0x08,
    0x07, 0x07, 0x07, 0x09, 0x09, 0x08, 0x0a, 0x0c, 0x14, 0x0d, 0x0c, 0x0b, 0x0b, 0x0c, 0x19, 0x12,
    0x13, 0x0f, 0x14, 0x1d, 0x1a, 0x1f, 0x1e, 0x1d, 0x1a, 0x1c, 0x1c, 0x20, 0x24, 0x2e, 0x27, 0x20,
    0x22, 0x2c, 0x23, 0x1c, 0x1c, 0x28, 0x37, 0x29, 0x2c, 0x30, 0x31, 0x34, 0x34, 0x34, 0x1f, 0x27,
    0x39, 0x3d, 0x38, 0x32, 0x3c, 0x2e, 0x33, 0x34, 0x32, 0xff, 0xc0, 0x00, 0x0b, 0x08, 0x00, 0x01,
    0x00, 0x01, 0x01, 0x01, 0x11, 0x00, 0xff, 0xc4, 0x00, 0x1f, 0x00, 0x00, 0x01, 0x05, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04,
    0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0xff, 0xda, 0x00, 0x08, 0x01, 0x01, 0x00, 0x00, 0x3f,
    0x00, 0x7f, 0x00, 0xff, 0xd9,
];

const MOCK_H265_VPS: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x40, 0x01, 0x0c, 0x01, 0xff, 0xff];
const MOCK_H265_SPS: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x42, 0x01, 0x01, 0x01, 0x60, 0x00];
const MOCK_H265_PPS: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x44, 0x01, 0xc0, 0xf3, 0xc0, 0x02];
const MOCK_H265_IDR: &[u8] = &[
    0x00, 0x00, 0x00, 0x01, 0x26, 0x01, 0xaf, 0x08, 0x42, 0x10, 0xaa, 0xbb,
];
const MOCK_H265_TRAIL: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0xd0, 0x02, 0x11, 0x22];

const MOCK_H264_SPS: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x67, 0x4d, 0x00, 0x1f, 0x9a, 0x74];
const MOCK_H264_PPS: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x68, 0xee, 0x3c, 0x80];
const MOCK_H264_IDR: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x00, 0x33, 0x44];
const MOCK_H264_PSLICE: &[u8] = &[0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x24, 0x00, 0x55];

use crate::backend::HdalBackend;

/// Recorded operation for asserting exact init / pull / teardown sequencing in tests.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MockOp {
    CommonInit(u32),
    CommonUninit,
    MemInit(usize),
    MemUninit,
    MemMmap(u32, usize),
    MemMunmap(u32, usize),
    MemFlushCache(u32),
    MemGetBlock(u32, u32),
    MemReleaseBlock(HdCommonMemVbBlk),
    VideocapInit,
    VideocapUninit,
    VideocapOpen(HdPathId),
    VideocapClose(HdPathId),
    VideocapSet(HdPathId, u32),
    VideocapBind(HdPathId, HdPathId),
    VideocapUnbind(HdPathId),
    VideocapStart(HdPathId),
    VideocapStop(HdPathId),
    VideoprocInit,
    VideoprocUninit,
    VideoprocOpen(HdPathId),
    VideoprocClose(HdPathId),
    VideoprocSet(HdPathId, u32),
    VideoprocBind(HdPathId, HdPathId),
    VideoprocUnbind(HdPathId),
    VideoprocStart(HdPathId),
    VideoprocStop(HdPathId),
    VideoprocPull(HdPathId),
    VideoprocRelease(HdPathId, u32),
    VideoencInit,
    VideoencUninit,
    VideoencOpen(HdPathId),
    VideoencClose(HdPathId),
    VideoencSet(HdPathId, u32),
    VideoencGetBufInfo(HdPathId),
    VideoencBind(HdPathId, HdPathId),
    VideoencUnbind(HdPathId),
    VideoencStart(HdPathId),
    VideoencStop(HdPathId),
    VideoencRequestIframe(HdPathId),
    VideoencTrigSnapshot(HdPathId, u32),
    VideoencPull(HdPathId),
    VideoencRelease(HdPathId, u32),
    AudiocapInit,
    AudiocapUninit,
    AudiocapOpen(HdPathId),
    AudiocapClose(HdPathId),
    AudiocapSet(HdPathId, u32),
    AudiocapBind(HdPathId, HdPathId),
    AudiocapUnbind(HdPathId),
    AudiocapStart(HdPathId),
    AudiocapStop(HdPathId),
    AudioencInit,
    AudioencUninit,
    AudioencOpen(HdPathId),
    AudioencClose(HdPathId),
    AudioencSet(HdPathId, u32),
    AudioencGetBufInfo(HdPathId),
    AudioencBind(HdPathId, HdPathId),
    AudioencUnbind(HdPathId),
    AudioencStart(HdPathId),
    AudioencStop(HdPathId),
    AudioencPull(HdPathId),
    AudioencRelease(HdPathId, u32),
}

struct MockAudioRing {
    phy_base: u32,
    buf: Box<[u8]>,
    write_cursor: usize,
    frames: VecDeque<HdAudioBs>,
    started: bool,
    mapped: bool,
}

impl MockAudioRing {
    fn new(phy_base: u32, size: usize) -> Self {
        Self {
            phy_base,
            buf: vec![0u8; size].into_boxed_slice(),
            write_cursor: 0,
            frames: VecDeque::new(),
            started: false,
            mapped: false,
        }
    }

    fn write_bytes(&mut self, data: &[u8]) -> u32 {
        assert!(data.len() <= self.buf.len());
        let start = self.write_cursor;
        let tail = self.buf.len() - start;
        if data.len() <= tail {
            self.buf[start..start + data.len()].copy_from_slice(data);
        } else {
            self.buf[start..].copy_from_slice(&data[..tail]);
            self.buf[..data.len() - tail].copy_from_slice(&data[tail..]);
        }
        self.write_cursor = (start + data.len()) % self.buf.len();
        self.phy_base + start as u32
    }

    fn push_frame(&mut self, codec: u32, timestamp_us: u64, blk: u32, bytes: &[u8]) {
        let phy_addr = self.write_bytes(bytes);
        self.frames.push_back(HdAudioBs {
            sign: HD_AUDIO_BS_SIGN,
            p_next: 0,
            acodec_format: codec,
            pad: 0,
            timestamp: timestamp_us,
            size: bytes.len() as u32,
            ddr_id: 0,
            phy_addr,
            blk,
        });
    }
}

struct MockUserBlock {
    phy_addr: u32,
    buf: Box<[u8]>,
    mapped: bool,
}

struct MockRing {
    phy_base: u32,
    buf: Box<[u8]>,
    write_cursor: usize,
    frames: VecDeque<HdVideoencBs>,
    codec: u32,
    next_count: u64,
    started: bool,
    mapped: bool,
    pending_iframe_dirty: bool,
    force_next_idr: bool,
}

impl MockRing {
    fn new(phy_base: u32, size: usize) -> Self {
        Self {
            phy_base,
            buf: vec![0u8; size].into_boxed_slice(),
            write_cursor: 0,
            frames: VecDeque::new(),
            codec: HD_CODEC_TYPE_H265,
            next_count: 0,
            started: false,
            mapped: false,
            pending_iframe_dirty: false,
            force_next_idr: false,
        }
    }

    fn write_bytes(&mut self, data: &[u8]) -> u32 {
        assert!(data.len() <= self.buf.len());
        let start = self.write_cursor;
        let tail = self.buf.len() - start;
        if data.len() <= tail {
            self.buf[start..start + data.len()].copy_from_slice(data);
        } else {
            self.buf[start..].copy_from_slice(&data[..tail]);
            self.buf[..data.len() - tail].copy_from_slice(&data[tail..]);
        }
        self.write_cursor = (start + data.len()) % self.buf.len();
        self.phy_base + start as u32
    }

    fn build_frame(
        &mut self,
        codec: u32,
        frame_type: u32,
        count: u64,
        timestamp_us: u64,
        blk: u32,
        packs: &[(u32, &[u8])],
    ) -> HdVideoencBs {
        assert!(!packs.is_empty() && packs.len() <= 4);
        let mut bs = HdVideoencBs {
            sign: HD_VIDEOENC_BS_SIGN,
            ddr_id: 0,
            vcodec_format: codec,
            pack_num: packs.len() as u32,
            count,
            frame_type,
            svc_layer: 0,
            video_pack: [HdVideoencPack::default(); 4],
            timestamp: timestamp_us,
            meta_qp: 26,
            reserved0: [0; 8],
            meta_c: 0,
            meta_a: 0,
            reserved1: 0,
            blk,
            meta_b: 0,
        };
        for (i, (pack_type, bytes)) in packs.iter().enumerate() {
            let phy = self.write_bytes(bytes);
            bs.video_pack[i] = HdVideoencPack {
                pack_type: *pack_type,
                phy_addr: phy,
                size: bytes.len() as u32,
            };
        }
        bs
    }

    fn push_frame(
        &mut self,
        codec: u32,
        frame_type: u32,
        count: u64,
        timestamp_us: u64,
        blk: u32,
        packs: &[(u32, &[u8])],
    ) {
        self.codec = codec;
        self.next_count = self.next_count.max(count + 1);
        let bs = self.build_frame(codec, frame_type, count, timestamp_us, blk, packs);
        self.frames.push_back(bs);
    }

    fn synth_idr_frame(&mut self, blk: u32) -> HdVideoencBs {
        let count = self.next_count;
        self.next_count += 1;
        if self.codec == HD_CODEC_TYPE_H264 {
            let ts = count * 142_857;
            self.build_frame(
                HD_CODEC_TYPE_H264,
                HD_FRAME_TYPE_IDR,
                count,
                ts,
                blk,
                &[
                    (H264_NALU_SPS, MOCK_H264_SPS),
                    (H264_NALU_PPS, MOCK_H264_PPS),
                    (H264_NALU_IDR, MOCK_H264_IDR),
                ],
            )
        } else {
            let ts = count * 40_000;
            self.build_frame(
                HD_CODEC_TYPE_H265,
                HD_FRAME_TYPE_IDR,
                count,
                ts,
                blk,
                &[
                    (H265_NALU_VPS, MOCK_H265_VPS),
                    (H265_NALU_SPS, MOCK_H265_SPS),
                    (H265_NALU_PPS, MOCK_H265_PPS),
                    (H265_NALU_IDR_W_RADL, MOCK_H265_IDR),
                ],
            )
        }
    }
}

struct MockState {
    ops: Vec<MockOp>,
    rings: BTreeMap<HdPathId, MockRing>,
    audio_rings: BTreeMap<HdPathId, MockAudioRing>,
    vproc_frames: BTreeMap<HdPathId, VecDeque<HdVideoFrame>>,
    user_blocks: BTreeMap<HdCommonMemVbBlk, MockUserBlock>,
    in_flight_blks: BTreeMap<u32, HdPathId>,
    privacy_masks: BTreeMap<HdPathId, (HdOsgMaskAttr, bool)>,
    last_rc_cbr: BTreeMap<HdPathId, HdH26xEncRcCbr>,
    last_gop: BTreeMap<HdPathId, u32>,
    last_in_frc: BTreeMap<HdPathId, HdVideoFrc>,
    last_out_frc: BTreeMap<HdPathId, HdVideoFrc>,
    next_blk: u32,
    next_phy_base: u32,
    snapshot_jpeg: Vec<u8>,
}

impl MockState {
    fn new() -> Self {
        Self {
            ops: Vec::new(),
            rings: BTreeMap::new(),
            audio_rings: BTreeMap::new(),
            vproc_frames: BTreeMap::new(),
            user_blocks: BTreeMap::new(),
            in_flight_blks: BTreeMap::new(),
            privacy_masks: BTreeMap::new(),
            last_rc_cbr: BTreeMap::new(),
            last_gop: BTreeMap::new(),
            last_in_frc: BTreeMap::new(),
            last_out_frc: BTreeMap::new(),
            next_blk: 1,
            next_phy_base: 0x0500_0000,
            snapshot_jpeg: MOCK_JPEG_BYTES.to_vec(),
        }
    }

    fn ring_mut(&mut self, path_id: HdPathId) -> &mut MockRing {
        if !self.rings.contains_key(&path_id) {
            let phy = self.next_phy_base;
            self.next_phy_base += 0x0010_0000;
            self.rings.insert(path_id, MockRing::new(phy, 64 * 1024));
        }
        self.rings.get_mut(&path_id).expect("ring just inserted")
    }

    fn audio_ring_mut(&mut self, path_id: HdPathId) -> &mut MockAudioRing {
        if !self.audio_rings.contains_key(&path_id) {
            let phy = self.next_phy_base;
            self.next_phy_base += 0x0010_0000;
            self.audio_rings
                .insert(path_id, MockAudioRing::new(phy, 32 * 1024));
        }
        self.audio_rings
            .get_mut(&path_id)
            .expect("audio ring just inserted")
    }
}

/// In-memory mock HDAL backend for host unit tests and `--dry-run-mock`.
pub struct MockBackend {
    state: Mutex<MockState>,
}

impl MockBackend {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            state: Mutex::new(MockState::new()),
        })
    }

    /// Creates a `MockBackend` pre-populated with synthetic Annex-B H.265 frames on
    /// `VIDEOENC_0_IN_0/OUT_0` (`0x2200_0101`), Annex-B H.264 frames on
    /// `VIDEOENC_0_IN_1/OUT_1` (`0x2200_0202`), and 16 kHz mono AAC-LC frames on
    /// `AUDIOENC_0_IN_0/OUT_0` (`0x1200_0101`).
    pub fn with_synthetic_dual_stream(frames_per_stream: usize) -> Arc<Self> {
        let mock = Self::new();
        let main_path = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let sub_path = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 1, 1);
        let audio_path = hd_path_id(HD_DAL_AUDIOENC_BASE, 0, 0, 0);
        mock.enqueue_synthetic_h265(main_path, frames_per_stream, 25);
        mock.enqueue_synthetic_h264(sub_path, frames_per_stream, 14);
        mock.enqueue_synthetic_aac_16k_mono(audio_path, frames_per_stream, false);
        mock
    }

    /// Enqueues `count` synthetic 16 kHz mono AAC-LC frames (64 ms / 1024 samples per frame).
    pub fn enqueue_synthetic_aac_16k_mono(&self, path_id: HdPathId, count: usize, with_adts: bool) {
        let payload = if with_adts {
            build_mock_adts_frame(MOCK_AAC_RAW_PAYLOAD)
        } else {
            MOCK_AAC_RAW_PAYLOAD.to_vec()
        };
        let mut st = self.state.lock().unwrap();
        for i in 0..count {
            let blk = 0x1200_0000 | st.next_blk;
            st.next_blk += 1;
            let ring = st.audio_ring_mut(path_id);
            let ts = (i as u64) * 64_000; // 1024 samples @ 16 kHz
            ring.push_frame(HD_AUDIO_CODEC_AAC, ts, blk, &payload);
        }
    }

    /// Enqueues a raw `HdAudioBs` directly (useful for testing malformed audio sign / size).
    pub fn enqueue_raw_audio_bs(&self, path_id: HdPathId, bs: HdAudioBs) {
        let mut st = self.state.lock().unwrap();
        st.audio_ring_mut(path_id).frames.push_back(bs);
    }

    /// Enqueues `count` synthetic Annex-B H.265 frames (`VPS`/`SPS`/`PPS`/`IDR` every `gop` frames).
    pub fn enqueue_synthetic_h265(&self, path_id: HdPathId, count: usize, gop: usize) {
        let gop = gop.max(1);
        let mut st = self.state.lock().unwrap();
        for i in 0..count {
            let blk = st.next_blk;
            st.next_blk += 1;
            let ring = st.ring_mut(path_id);
            let ts = (i as u64) * 40_000; // 25 fps
            if i % gop == 0 {
                ring.push_frame(
                    HD_CODEC_TYPE_H265,
                    HD_FRAME_TYPE_IDR,
                    i as u64,
                    ts,
                    blk,
                    &[
                        (H265_NALU_VPS, MOCK_H265_VPS),
                        (H265_NALU_SPS, MOCK_H265_SPS),
                        (H265_NALU_PPS, MOCK_H265_PPS),
                        (H265_NALU_IDR_W_RADL, MOCK_H265_IDR),
                    ],
                );
            } else {
                ring.push_frame(
                    HD_CODEC_TYPE_H265,
                    HD_FRAME_TYPE_P,
                    i as u64,
                    ts,
                    blk,
                    &[(H265_NALU_TRAIL_R, MOCK_H265_TRAIL)],
                );
            }
        }
    }

    /// Enqueues `count` synthetic Annex-B H.264 frames (`SPS`/`PPS`/`IDR` every `gop` frames).
    pub fn enqueue_synthetic_h264(&self, path_id: HdPathId, count: usize, gop: usize) {
        let gop = gop.max(1);
        let mut st = self.state.lock().unwrap();
        for i in 0..count {
            let blk = st.next_blk;
            st.next_blk += 1;
            let ring = st.ring_mut(path_id);
            let ts = (i as u64) * 142_857; // ~7 fps
            if i % gop == 0 {
                ring.push_frame(
                    HD_CODEC_TYPE_H264,
                    HD_FRAME_TYPE_IDR,
                    i as u64,
                    ts,
                    blk,
                    &[
                        (H264_NALU_SPS, MOCK_H264_SPS),
                        (H264_NALU_PPS, MOCK_H264_PPS),
                        (H264_NALU_IDR, MOCK_H264_IDR),
                    ],
                );
            } else {
                ring.push_frame(
                    HD_CODEC_TYPE_H264,
                    HD_FRAME_TYPE_P,
                    i as u64,
                    ts,
                    blk,
                    &[(H264_NALU_SLICE, MOCK_H264_PSLICE)],
                );
            }
        }
    }

    /// Overrides the synthetic JPEG bytes returned by `TRIG_SNAPSHOT` in tests.
    pub fn set_snapshot_jpeg(&self, jpeg: Vec<u8>) {
        self.state.lock().unwrap().snapshot_jpeg = jpeg;
    }

    /// Enqueues a single custom pack positioned to wrap across the end of the simulated ring buffer.
    pub fn enqueue_wrapped_pack(
        &self,
        path_id: HdPathId,
        codec: u32,
        pack_type: u32,
        payload: &[u8],
    ) {
        let mut st = self.state.lock().unwrap();
        // Return realistic 32-bit ARMv7 Linux kernel VA block handles (bit 31 set) so tests
        // exercise `is_invalid_vb_blk` against real `nvtmpp` handles (`0xc000_0000+`).
        let blk = 0xc000_0000 | st.next_blk;
        st.next_blk += 1;
        let ring = st.ring_mut(path_id);
        let tail_bytes = (payload.len() / 2).max(1);
        ring.write_cursor = ring.buf.len() - tail_bytes;
        ring.push_frame(
            codec,
            HD_FRAME_TYPE_IDR,
            0,
            1_000,
            blk,
            &[(pack_type, payload)],
        );
    }

    /// Enqueues a raw `HdVideoencBs` directly (useful for testing malformed sign / pack_num).
    pub fn enqueue_raw_bs(&self, path_id: HdPathId, bs: HdVideoencBs) {
        let mut st = self.state.lock().unwrap();
        st.ring_mut(path_id).frames.push_back(bs);
    }

    /// Returns a snapshot of all recorded operations.
    /// Enqueues a synthetic NV12 `HdVideoFrame` on a `videoproc` output path (e.g. `OUT_EX`).
    pub fn enqueue_synthetic_nv12(
        &self,
        path_id: HdPathId,
        width: u32,
        height: u32,
        timestamp_us: u64,
        nv12_bytes: &[u8],
    ) {
        let phy_addr = {
            let mut st = self.state.lock().unwrap();
            let pa = st.next_phy_base;
            let total = (width * height * 3 / 2) as usize;
            st.next_phy_base += ((total as u32).saturating_add(0xffff) & !0xffff).max(0x10_0000);
            pa
        };
        self.enqueue_synthetic_nv12_at_pa(
            path_id,
            phy_addr,
            width,
            height,
            timestamp_us,
            nv12_bytes,
        );
    }

    /// Enqueues a synthetic NV12 `HdVideoFrame` at an explicit physical address `y_pa` (which may
    /// be sub-page aligned, e.g. `0x2000_0800`, to test page-aligned `mmap` handling).
    pub fn enqueue_synthetic_nv12_at_pa(
        &self,
        path_id: HdPathId,
        y_pa: u32,
        width: u32,
        height: u32,
        timestamp_us: u64,
        nv12_bytes: &[u8],
    ) {
        let mut st = self.state.lock().unwrap();
        let blk = 0xc000_0000 | st.next_blk;
        st.next_blk += 1;
        let y_bytes = width * height;
        let total = (y_bytes + y_bytes / 2) as usize;
        assert!(nv12_bytes.len() >= total);
        let map_base_pa = y_pa & !0xfff;
        let page_off = (y_pa - map_base_pa) as usize;
        let mut backing = vec![0u8; page_off + total];
        backing[page_off..page_off + total].copy_from_slice(&nv12_bytes[..total]);
        st.user_blocks.insert(
            blk,
            MockUserBlock {
                phy_addr: map_base_pa,
                buf: backing.into_boxed_slice(),
                mapped: false,
            },
        );
        let frame = HdVideoFrame {
            sign: HD_VIDEO_FRAME_SIGN,
            p_next: 0,
            ddr_id: 0,
            pxlfmt: nvt_hdal_sys::HD_VIDEO_PXLFMT_YUV420,
            dim: HdDim {
                w: width,
                h: height,
            },
            count: u64::from(st.next_blk),
            timestamp: timestamp_us,
            pw: [width, width, 0, 0],
            ph: [height, height / 2, 0, 0],
            loff: [width, width, 0, 0],
            phy_addr: [y_pa, y_pa + y_bytes, 0, 0],
            reserved: [0; 8],
            blk,
            pad: 0,
        };
        st.vproc_frames.entry(path_id).or_default().push_back(frame);
    }

    pub fn ops(&self) -> Vec<MockOp> {
        self.state.lock().unwrap().ops.clone()
    }

    pub fn privacy_mask(&self, path_id: HdPathId) -> Option<(HdOsgMaskAttr, bool)> {
        self.state
            .lock()
            .unwrap()
            .privacy_masks
            .get(&path_id)
            .copied()
    }

    pub fn active_privacy_mask_count(&self) -> usize {
        self.state
            .lock()
            .unwrap()
            .privacy_masks
            .values()
            .filter(|(_, active)| *active)
            .count()
    }

    pub fn last_rate_control_cbr(&self, path_id: HdPathId) -> Option<HdH26xEncRcCbr> {
        self.state
            .lock()
            .unwrap()
            .last_rc_cbr
            .get(&path_id)
            .copied()
    }

    pub fn last_gop(&self, path_id: HdPathId) -> Option<u32> {
        self.state.lock().unwrap().last_gop.get(&path_id).copied()
    }

    pub fn last_in_frc(&self, path_id: HdPathId) -> Option<HdVideoFrc> {
        self.state
            .lock()
            .unwrap()
            .last_in_frc
            .get(&path_id)
            .copied()
    }

    pub fn last_out_frc(&self, path_id: HdPathId) -> Option<HdVideoFrc> {
        self.state
            .lock()
            .unwrap()
            .last_out_frc
            .get(&path_id)
            .copied()
    }

    /// Returns the count of unreleased bitstream + user snapshot blocks.
    pub fn unreleased_blocks(&self) -> usize {
        let st = self.state.lock().unwrap();
        st.in_flight_blks.len() + st.user_blocks.len()
    }

    /// Returns the number of currently active mmap regions (video/audio rings + snapshot blocks).
    pub fn active_mmap_count(&self) -> usize {
        let st = self.state.lock().unwrap();
        st.rings.values().filter(|r| r.mapped).count()
            + st.audio_rings.values().filter(|r| r.mapped).count()
            + st.user_blocks.values().filter(|b| b.mapped).count()
    }
}

fn combine_open_id(in_id: HdPathId, out_id: HdPathId) -> HdPathId {
    if in_id == 0 {
        out_id
    } else {
        (in_id & 0xffff_ff00) | (out_id & 0x0000_00ff)
    }
}

impl HdalBackend for MockBackend {
    fn common_init(&self, sys_config_id: u32) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::CommonInit(sys_config_id));
        HD_OK
    }
    fn common_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::CommonUninit);
        HD_OK
    }
    fn common_mem_init(&self, cfg: &HdCommonMemInitConfig) -> HdResult {
        let active = cfg.pool_info.iter().filter(|p| p.blk_size > 0).count();
        self.state.lock().unwrap().ops.push(MockOp::MemInit(active));
        HD_OK
    }
    fn common_mem_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::MemUninit);
        HD_OK
    }
    fn common_mem_mmap(&self, _mem_type: i32, phy_addr: u32, size: usize) -> *mut c_void {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::MemMmap(phy_addr, size));
        // Mirror live `/dev/nvtmpp` `mmap`: physical offset must be 4 KiB page-aligned (`04` §4).
        if (phy_addr & 0xfff) != 0 || size == 0 {
            return core::ptr::null_mut();
        }
        for ring in st.rings.values_mut() {
            if ring.phy_base == phy_addr && ring.buf.len() == size {
                ring.mapped = true;
                return ring.buf.as_mut_ptr().cast::<c_void>();
            }
        }
        for ring in st.audio_rings.values_mut() {
            if ring.phy_base == phy_addr && ring.buf.len() == size {
                ring.mapped = true;
                return ring.buf.as_mut_ptr().cast::<c_void>();
            }
        }
        for ub in st.user_blocks.values_mut() {
            if ub.phy_addr == phy_addr && size <= ub.buf.len() {
                ub.mapped = true;
                return ub.buf.as_mut_ptr().cast::<c_void>();
            }
        }
        core::ptr::null_mut()
    }
    unsafe fn common_mem_munmap(&self, vir_addr: *mut c_void, size: usize) -> HdResult {
        let mut st = self.state.lock().unwrap();
        let mut found_phy = None;
        for ring in st.rings.values_mut() {
            if ring.buf.as_mut_ptr().cast::<c_void>() == vir_addr && ring.buf.len() == size {
                ring.mapped = false;
                found_phy = Some(ring.phy_base);
                break;
            }
        }
        if found_phy.is_none() {
            for ring in st.audio_rings.values_mut() {
                if ring.buf.as_mut_ptr().cast::<c_void>() == vir_addr && ring.buf.len() == size {
                    ring.mapped = false;
                    found_phy = Some(ring.phy_base);
                    break;
                }
            }
        }
        if found_phy.is_none() {
            for ub in st.user_blocks.values_mut() {
                if ub.buf.as_mut_ptr().cast::<c_void>() == vir_addr && size <= ub.buf.len() {
                    ub.mapped = false;
                    found_phy = Some(ub.phy_addr);
                    break;
                }
            }
        }
        if let Some(phy) = found_phy {
            st.ops.push(MockOp::MemMunmap(phy, size));
            HD_OK
        } else {
            HD_ERR_EINVAL
        }
    }
    unsafe fn common_mem_flush_cache(&self, _vir_addr: *mut c_void, size: u32) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::MemFlushCache(size));
        HD_OK
    }
    fn common_mem_get_block(
        &self,
        pool_type: u32,
        blk_size: u32,
        _ddr_id: u32,
    ) -> HdCommonMemVbBlk {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::MemGetBlock(pool_type, blk_size));
        if blk_size == 0 {
            return nvt_hdal_sys::HD_COMMON_MEM_VB_INVALID_BLK;
        }
        // Return realistic 32-bit ARMv7 Linux kernel VA block handles (bit 31 set) so tests
        // exercise `is_invalid_vb_blk` against real `nvtmpp` handles (`0xc000_0000+`).
        let blk = 0xc000_0000 | st.next_blk;
        st.next_blk += 1;
        let phy_addr = st.next_phy_base;
        st.next_phy_base += (blk_size.saturating_add(0xffff) & !0xffff).max(0x10_0000);
        st.user_blocks.insert(
            blk,
            MockUserBlock {
                phy_addr,
                buf: vec![0u8; blk_size as usize].into_boxed_slice(),
                mapped: false,
            },
        );
        blk
    }
    fn common_mem_blk2pa(&self, blk: HdCommonMemVbBlk) -> u32 {
        self.state
            .lock()
            .unwrap()
            .user_blocks
            .get(&blk)
            .map_or(0, |b| b.phy_addr)
    }
    fn common_mem_release_block(&self, blk: HdCommonMemVbBlk) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::MemReleaseBlock(blk));
        if st.user_blocks.remove(&blk).is_some() {
            HD_OK
        } else {
            HD_ERR_EINVAL
        }
    }

    fn videocap_init(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::VideocapInit);
        HD_OK
    }
    fn videocap_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::VideocapUninit);
        HD_OK
    }
    fn videocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        *path_id = combine_open_id(in_id, out_id);
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapOpen(*path_id));
        HD_OK
    }
    fn videocap_close(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapClose(path_id));
        HD_OK
    }
    unsafe fn videocap_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        _val: *const c_void,
    ) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapSet(path_id, param_id));
        HD_OK
    }
    unsafe fn videocap_get(
        &self,
        _path_id: HdPathId,
        _param_id: u32,
        _val: *mut c_void,
    ) -> HdResult {
        HD_OK
    }
    fn videocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapBind(out_id, dest_in_id));
        HD_OK
    }
    fn videocap_unbind(&self, out_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapUnbind(out_id));
        HD_OK
    }
    fn videocap_start(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapStart(path_id));
        HD_OK
    }
    fn videocap_stop(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideocapStop(path_id));
        HD_OK
    }

    fn videoproc_init(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::VideoprocInit);
        HD_OK
    }
    fn videoproc_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::VideoprocUninit);
        HD_OK
    }
    fn videoproc_open(
        &self,
        in_id: HdPathId,
        out_id: HdPathId,
        path_id: &mut HdPathId,
    ) -> HdResult {
        *path_id = combine_open_id(in_id, out_id);
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocOpen(*path_id));
        if is_hd_videoproc_mask_port(*path_id) {
            st.privacy_masks
                .entry(*path_id)
                .or_insert((HdOsgMaskAttr::default(), false));
        }
        HD_OK
    }
    fn videoproc_close(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocClose(path_id));
        st.privacy_masks.remove(&path_id);
        HD_OK
    }
    unsafe fn videoproc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocSet(path_id, param_id));
        if param_id == HD_VIDEOPROC_PARAM_IN_MASK_ATTR && !val.is_null() {
            let attr = unsafe { *val.cast::<HdOsgMaskAttr>() };
            let entry = st
                .privacy_masks
                .entry(path_id)
                .or_insert((HdOsgMaskAttr::default(), false));
            entry.0 = attr;
        } else if param_id == HD_VIDEOPROC_PARAM_OUT_FRC && !val.is_null() {
            let frc = unsafe { *val.cast::<HdVideoFrc>() };
            st.last_out_frc.insert(path_id, frc);
        }
        HD_OK
    }
    unsafe fn videoproc_get(
        &self,
        _path_id: HdPathId,
        _param_id: u32,
        _val: *mut c_void,
    ) -> HdResult {
        HD_OK
    }
    fn videoproc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideoprocBind(out_id, dest_in_id));
        HD_OK
    }
    fn videoproc_unbind(&self, out_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideoprocUnbind(out_id));
        HD_OK
    }
    fn videoproc_start(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocStart(path_id));
        if let Some(entry) = st.privacy_masks.get_mut(&path_id) {
            entry.1 = true;
        }
        HD_OK
    }
    fn videoproc_stop(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocStop(path_id));
        if let Some(entry) = st.privacy_masks.get_mut(&path_id) {
            entry.1 = false;
        }
        HD_OK
    }
    fn videoproc_pull_out_buf(
        &self,
        path_id: HdPathId,
        frame: &mut HdVideoFrame,
        _wait_ms: i32,
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocPull(path_id));
        if let Some(f) = st
            .vproc_frames
            .get_mut(&path_id)
            .and_then(|q| q.pop_front())
        {
            let blk = f.blk;
            *frame = f;
            st.in_flight_blks.insert(blk, path_id);
            HD_OK
        } else {
            HD_ERR_TIMEDOUT
        }
    }
    fn videoproc_release_out_buf(&self, path_id: HdPathId, frame: &HdVideoFrame) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoprocRelease(path_id, frame.blk));
        st.in_flight_blks.remove(&frame.blk);
        st.user_blocks.remove(&frame.blk);
        HD_OK
    }

    fn videoenc_init(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::VideoencInit);
        HD_OK
    }
    fn videoenc_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::VideoencUninit);
        HD_OK
    }
    fn videoenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        *path_id = combine_open_id(in_id, out_id);
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoencOpen(*path_id));
        let _ = st.ring_mut(*path_id);
        HD_OK
    }
    fn videoenc_close(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideoencClose(path_id));
        HD_OK
    }
    unsafe fn videoenc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *const c_void,
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoencSet(path_id, param_id));
        if param_id == HD_VIDEOENC_PARAM_OUT_REQUEST_IFRAME {
            if val.is_null() {
                return HD_ERR_NULL_PTR;
            }
            // SAFETY: caller passed valid `*const HdH26xEncRequestIframe`.
            let req = unsafe { *val.cast::<HdH26xEncRequestIframe>() };
            if req.enable != 0 {
                st.ring_mut(path_id).pending_iframe_dirty = true;
            }
        } else if param_id == HD_VIDEOENC_PARAM_OUT_RATE_CONTROL && !val.is_null() {
            let mode = unsafe { *val.cast::<u32>() };
            if mode == HD_RC_MODE_CBR {
                let rc = unsafe { *val.cast::<HdH26xEncRcCbr>() };
                st.last_rc_cbr.insert(path_id, rc);
            }
        } else if param_id == HD_VIDEOENC_PARAM_OUT_ENC_PARAM && !val.is_null() {
            let codec = unsafe { *val.cast::<u32>() };
            if codec == HD_CODEC_TYPE_H264 || codec == HD_CODEC_TYPE_H265 {
                let cfg = unsafe { *val.cast::<HdVideoencOutH26x>() };
                st.last_gop.insert(path_id, cfg.gop_num);
            }
        } else if param_id == HD_VIDEOENC_PARAM_IN_FRC && !val.is_null() {
            let frc = unsafe { *val.cast::<HdVideoFrc>() };
            st.last_in_frc.insert(path_id, frc);
        }
        HD_OK
    }
    unsafe fn videoenc_set_mut(
        &self,
        path_id: HdPathId,
        param_id: u32,
        val: *mut c_void,
    ) -> HdResult {
        if param_id != HD_VIDEOENC_PARAM_OUT_TRIG_SNAPSHOT {
            return unsafe { self.videoenc_set(path_id, param_id, val.cast_const()) };
        }
        if val.is_null() {
            return HD_ERR_NULL_PTR;
        }
        let mut st = self.state.lock().unwrap();
        let started = st.rings.get(&path_id).is_some_and(|r| r.started);
        if !started {
            return HD_ERR_NOT_START;
        }
        // SAFETY: caller passed valid `*mut HdH26xEncTrigSnapshot`.
        let snap = unsafe { &mut *val.cast::<HdH26xEncTrigSnapshot>() };
        if snap.phy_addr == 0 {
            snap.size = 0;
            return HD_ERR_NULL_PTR;
        }
        if snap.image_quality == 0 || snap.image_quality > 100 {
            snap.size = 0;
            return HD_ERR_INV_PARAM;
        }
        let jpeg = st.snapshot_jpeg.clone();
        if (snap.size as usize) < jpeg.len() {
            snap.size = 0;
            return HD_ERR_INV_PARAM;
        }
        let mut wrote = false;
        for ub in st.user_blocks.values_mut() {
            if ub.phy_addr == snap.phy_addr && ub.buf.len() >= jpeg.len() {
                ub.buf[..jpeg.len()].copy_from_slice(&jpeg);
                wrote = true;
                break;
            }
        }
        if !wrote {
            snap.size = 0;
            return HD_ERR_INV_PARAM;
        }
        snap.size = jpeg.len() as u32;
        st.ops
            .push(MockOp::VideoencTrigSnapshot(path_id, snap.size));
        HD_OK
    }
    unsafe fn videoenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if param_id == HD_VIDEOENC_PARAM_BUFINFO {
            st.ops.push(MockOp::VideoencGetBufInfo(path_id));
            let Some(ring) = st.rings.get(&path_id) else {
                return HD_ERR_EINVAL;
            };
            if !ring.started {
                return HD_ERR_NOT_START;
            }
            let info = HdVideoencBufInfo {
                phy_addr: ring.phy_base,
                buf_size: ring.buf.len() as u32,
            };
            // SAFETY: caller passed a valid `*mut HdVideoencBufInfo`.
            unsafe {
                val.cast::<HdVideoencBufInfo>().write(info);
            }
            HD_OK
        } else {
            HD_OK
        }
    }
    fn videoenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideoencBind(out_id, dest_in_id));
        HD_OK
    }
    fn videoenc_unbind(&self, out_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::VideoencUnbind(out_id));
        HD_OK
    }
    fn videoenc_start(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        let ring = st.ring_mut(path_id);
        let commit_iframe = ring.started && ring.pending_iframe_dirty;
        ring.started = true;
        if commit_iframe {
            ring.pending_iframe_dirty = false;
            ring.force_next_idr = true;
            st.ops.push(MockOp::VideoencRequestIframe(path_id));
        } else {
            st.ops.push(MockOp::VideoencStart(path_id));
        }
        HD_OK
    }
    fn videoenc_stop(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoencStop(path_id));
        if let Some(ring) = st.rings.get_mut(&path_id) {
            ring.started = false;
        }
        HD_OK
    }
    fn videoenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdVideoencBs,
        _wait_ms: i32,
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoencPull(path_id));
        let force_idr = match st.rings.get(&path_id) {
            None => return HD_ERR_EINVAL,
            Some(r) if !r.started => return HD_ERR_NOT_START,
            Some(r) => r.force_next_idr,
        };
        if force_idr {
            let blk = st.next_blk;
            st.next_blk += 1;
            let ring = st.rings.get_mut(&path_id).expect("ring checked above");
            ring.force_next_idr = false;
            let frame = ring.synth_idr_frame(blk);
            *bs = frame;
            st.in_flight_blks.insert(blk, path_id);
            return HD_OK;
        }
        let frame = st
            .rings
            .get_mut(&path_id)
            .expect("ring checked above")
            .frames
            .pop_front();
        if let Some(frame) = frame {
            let blk = frame.blk;
            *bs = frame;
            st.in_flight_blks.insert(blk, path_id);
            HD_OK
        } else {
            HD_ERR_TIMEDOUT
        }
    }
    fn videoenc_release_out_buf(&self, path_id: HdPathId, bs: &HdVideoencBs) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::VideoencRelease(path_id, bs.blk));
        st.in_flight_blks.remove(&bs.blk);
        HD_OK
    }

    fn audiocap_init(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::AudiocapInit);
        HD_OK
    }
    fn audiocap_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::AudiocapUninit);
        HD_OK
    }
    fn audiocap_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        *path_id = combine_open_id(in_id, out_id);
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapOpen(*path_id));
        HD_OK
    }
    fn audiocap_close(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapClose(path_id));
        HD_OK
    }
    unsafe fn audiocap_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        _val: *const c_void,
    ) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapSet(path_id, param_id));
        HD_OK
    }
    unsafe fn audiocap_get(
        &self,
        _path_id: HdPathId,
        _param_id: u32,
        _val: *mut c_void,
    ) -> HdResult {
        HD_OK
    }
    fn audiocap_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapBind(out_id, dest_in_id));
        HD_OK
    }
    fn audiocap_unbind(&self, out_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapUnbind(out_id));
        HD_OK
    }
    fn audiocap_start(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapStart(path_id));
        HD_OK
    }
    fn audiocap_stop(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudiocapStop(path_id));
        HD_OK
    }
    fn audiocap_pull_out_buf(
        &self,
        _path_id: HdPathId,
        _frame: &mut HdAudioFrame,
        _wait_ms: i32,
    ) -> HdResult {
        HD_ERR_TIMEDOUT
    }
    fn audiocap_release_out_buf(&self, _path_id: HdPathId, _frame: &HdAudioFrame) -> HdResult {
        HD_OK
    }

    fn audioenc_init(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::AudioencInit);
        HD_OK
    }
    fn audioenc_uninit(&self) -> HdResult {
        self.state.lock().unwrap().ops.push(MockOp::AudioencUninit);
        HD_OK
    }
    fn audioenc_open(&self, in_id: HdPathId, out_id: HdPathId, path_id: &mut HdPathId) -> HdResult {
        *path_id = combine_open_id(in_id, out_id);
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::AudioencOpen(*path_id));
        let _ = st.audio_ring_mut(*path_id);
        HD_OK
    }
    fn audioenc_close(&self, path_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudioencClose(path_id));
        HD_OK
    }
    unsafe fn audioenc_set(
        &self,
        path_id: HdPathId,
        param_id: u32,
        _val: *const c_void,
    ) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudioencSet(path_id, param_id));
        HD_OK
    }
    unsafe fn audioenc_get(&self, path_id: HdPathId, param_id: u32, val: *mut c_void) -> HdResult {
        let mut st = self.state.lock().unwrap();
        if param_id == HD_AUDIOENC_PARAM_BUFINFO {
            st.ops.push(MockOp::AudioencGetBufInfo(path_id));
            let Some(ring) = st.audio_rings.get(&path_id) else {
                return HD_ERR_EINVAL;
            };
            if !ring.started {
                return HD_ERR_NOT_START;
            }
            let info = HdAudioencBufInfo {
                phy_addr: ring.phy_base,
                buf_size: ring.buf.len() as u32,
            };
            // SAFETY: caller passed a valid `*mut HdAudioencBufInfo`.
            unsafe {
                val.cast::<HdAudioencBufInfo>().write(info);
            }
            HD_OK
        } else {
            HD_OK
        }
    }
    fn audioenc_bind(&self, out_id: HdPathId, dest_in_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudioencBind(out_id, dest_in_id));
        HD_OK
    }
    fn audioenc_unbind(&self, out_id: HdPathId) -> HdResult {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockOp::AudioencUnbind(out_id));
        HD_OK
    }
    fn audioenc_start(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::AudioencStart(path_id));
        st.audio_ring_mut(path_id).started = true;
        HD_OK
    }
    fn audioenc_stop(&self, path_id: HdPathId) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::AudioencStop(path_id));
        if let Some(ring) = st.audio_rings.get_mut(&path_id) {
            ring.started = false;
        }
        HD_OK
    }
    fn audioenc_pull_out_buf(
        &self,
        path_id: HdPathId,
        bs: &mut HdAudioBs,
        _wait_ms: i32,
    ) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::AudioencPull(path_id));
        let Some(ring) = st.audio_rings.get_mut(&path_id) else {
            return HD_ERR_EINVAL;
        };
        if !ring.started {
            return HD_ERR_NOT_START;
        }
        if let Some(frame) = ring.frames.pop_front() {
            let blk = frame.blk;
            *bs = frame;
            st.in_flight_blks.insert(blk, path_id);
            HD_OK
        } else {
            HD_ERR_TIMEDOUT
        }
    }
    fn audioenc_release_out_buf(&self, path_id: HdPathId, bs: &HdAudioBs) -> HdResult {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockOp::AudioencRelease(path_id, bs.blk));
        st.in_flight_blks.remove(&bs.blk);
        HD_OK
    }
}
