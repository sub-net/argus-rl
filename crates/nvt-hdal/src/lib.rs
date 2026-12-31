//! Safe RAII Rust wrappers and backend abstraction over Novatek HDAL.
//!
//! Derived strictly from cleanroom `IPC_56064M8MP` ABI specifications.

pub mod audio;
pub mod backend;
pub mod direct;
pub mod error;
pub mod mock;
pub mod npu;
pub mod pipeline;
pub mod ring;

pub use nvt_hdal_sys as sys;

pub use audio::{
    AudioBitstreamGuard, AudioCap, AudioCapBind, AudioCapCtrl, AudioCapPath, AudioEnc,
    AudioEncPath, AudioPreset, StartedAudioCap, StartedAudioEnc,
};
pub use backend::{HdalBackend, LibHdalBackend};
pub use direct::{
    DirectIoctlBackend, KernelDev, KernelIoctlRecord, KernelIoctlTransport, LinuxKernelTransport,
    MockKernelTransport, isf_data_to_audioenc_bs, isf_data_to_video_frame, isf_data_to_videoenc_bs,
    translate_mem_init_config, translate_mem_init_config_64,
};
pub use error::{HdalError, Result};
pub use mock::{MOCK_AAC_RAW_PAYLOAD, MOCK_JPEG_BYTES, MockBackend, MockOp, build_mock_adts_frame};
pub use npu::{
    DEFAULT_NPU_TIMEOUT_MS, Detection, LetterboxTransform, LinuxNpuTransport, MockNpuOp,
    MockNpuTransport, NVTM_MAX_ARENA_SIZE, NpuArena, NpuEngine, NpuError, NpuResult, NpuTransport,
    NvtmBlob, NvtmInputFormat, NvtmModel, NvtmReloc, NvtmTensor, OutputTensorData,
    YoloV8DecodeConfig, apply_nvtm_relocations, decode_yolov8_outputs, nv12_to_planar_rgb_u8,
    nv12_to_planar_yuv_i8,
};
pub use pipeline::{
    BitstreamGuard, DEFAULT_SNAPSHOT_QUALITY, HdalContext, LiveRateControl, MappedNv12Frame,
    MemPoolBuilder, MemPools, PrivacyMaskController, PrivacyMaskRect, SnapshotConfig,
    StartedVideoCap, StartedVideoEnc, StartedVideoProc, VideoCap, VideoCapBind, VideoCapCtrl,
    VideoCapPath, VideoEnc, VideoEncBind, VideoEncControl, VideoEncPath, VideoFrameGuard,
    VideoProc, VideoProcBind, VideoProcControl, VideoProcCtrl, VideoProcPath,
    default_dual_stream_pools, default_dual_stream_with_snapshot_pools,
    dual_stream_pools_for_sensor, raw_blk_cnt_for_sensor,
};
pub use ring::PackData;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ring::MmapRingBuf;
    use nvt_hdal_sys::{
        H264_NALU_IDR, H264_NALU_PPS, H264_NALU_SPS, H265_NALU_IDR_W_RADL, H265_NALU_PPS,
        H265_NALU_SPS, H265_NALU_VPS, HD_CODEC_TYPE_H264, HD_CODEC_TYPE_H265, HD_DAL_VIDEOENC_BASE,
        HD_VIDEOCAP_0_CTRL, HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0, HD_VIDEOENC_0_IN_0,
        HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_0, HD_VIDEOENC_0_OUT_1, HD_VIDEOPROC_0_CTRL,
        HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, HD_VIDEOPROC_0_OUT_4, HdVideoencBs, hd_path_id,
    };

    #[test]
    fn raii_teardown_follows_exact_reverse_order() {
        let mock = MockBackend::with_synthetic_dual_stream(2);
        {
            let ctx = HdalContext::init(mock.clone()).unwrap();
            let _mem = MemPools::init(&ctx, &default_dual_stream_pools()).unwrap();
            let cap = VideoCap::init(&ctx).unwrap();
            let proc = VideoProc::init(&ctx).unwrap();
            let enc = VideoEnc::init(&ctx).unwrap();

            let _cap_ctrl = cap.open_ctrl(HD_VIDEOCAP_0_CTRL).unwrap();
            let cap_path = cap
                .open_path(HD_VIDEOCAP_0_IN_0, HD_VIDEOCAP_0_OUT_0)
                .unwrap();
            let _proc_ctrl = proc.open_ctrl(HD_VIDEOPROC_0_CTRL).unwrap();
            let proc_main = proc
                .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_4)
                .unwrap();
            let proc_sub = proc
                .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0)
                .unwrap();
            let enc_main = enc
                .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
                .unwrap();
            let enc_sub = enc
                .open_path(HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_1)
                .unwrap();

            let _b_cap = cap.bind(HD_VIDEOCAP_0_OUT_0, HD_VIDEOPROC_0_IN_0).unwrap();
            let _b_main = proc.bind(HD_VIDEOPROC_0_OUT_4, HD_VIDEOENC_0_IN_0).unwrap();
            let _b_sub = proc.bind(HD_VIDEOPROC_0_OUT_0, HD_VIDEOENC_0_IN_1).unwrap();

            let _r_cap = cap_path.start().unwrap();
            let _r_pmain = proc_main.start().unwrap();
            let _r_psub = proc_sub.start().unwrap();
            let r_emain = enc_main.start_and_mmap().unwrap();
            let r_esub = enc_sub.start_and_mmap().unwrap();

            assert_eq!(mock.active_mmap_count(), 2);
            let f1 = r_emain.pull_frame(500).unwrap();
            assert_eq!(f1.pack_count(), 4);
            assert_eq!(f1.pack_type(0), Some(H265_NALU_VPS));
            assert_eq!(f1.pack_type(1), Some(H265_NALU_SPS));
            assert_eq!(f1.pack_type(2), Some(H265_NALU_PPS));
            assert_eq!(f1.pack_type(3), Some(H265_NALU_IDR_W_RADL));
            drop(f1);

            let f2 = r_esub.pull_frame(500).unwrap();
            assert_eq!(f2.pack_count(), 3);
            assert_eq!(f2.pack_type(0), Some(H264_NALU_SPS));
            assert_eq!(f2.pack_type(1), Some(H264_NALU_PPS));
            assert_eq!(f2.pack_type(2), Some(H264_NALU_IDR));
            drop(f2);
        }

        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);

        let ops = mock.ops();
        let pos = |target: MockOp| {
            ops.iter()
                .position(|op| *op == target)
                .unwrap_or_else(|| panic!("missing op {target:?} in {ops:?}"))
        };

        let enc_main_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let enc_sub_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 1, 1);

        // Verify stop happens strictly BEFORE munmap on both encoder paths
        let stop_sub = pos(MockOp::VideoencStop(enc_sub_id));
        let stop_main = pos(MockOp::VideoencStop(enc_main_id));
        let unbind_sub = pos(MockOp::VideoprocUnbind(HD_VIDEOPROC_0_OUT_0));
        let unbind_cap = pos(MockOp::VideocapUnbind(HD_VIDEOCAP_0_OUT_0));
        let close_enc = pos(MockOp::VideoencClose(enc_main_id));
        let uninit_enc = pos(MockOp::VideoencUninit);
        let uninit_mem = pos(MockOp::MemUninit);
        let uninit_common = pos(MockOp::CommonUninit);

        let munmap_indices: Vec<usize> = ops
            .iter()
            .enumerate()
            .filter_map(|(i, op)| matches!(op, MockOp::MemMunmap(_, _)).then_some(i))
            .collect();
        assert_eq!(munmap_indices.len(), 2);
        assert!(stop_sub < munmap_indices[0]);
        assert!(stop_main < munmap_indices[1]);
        assert!(munmap_indices[1] < unbind_sub);
        assert!(unbind_sub < unbind_cap);
        assert!(unbind_cap < close_enc);
        assert!(close_enc < uninit_enc);
        assert!(uninit_enc < uninit_mem);
        assert!(uninit_mem < uninit_common);
    }

    #[test]
    fn bitstream_guard_releases_on_panic_and_bad_bs() {
        let mock = MockBackend::with_synthetic_dual_stream(2);
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let enc = VideoEnc::init(&ctx).unwrap();
        let path = enc
            .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
            .unwrap();
        let started = path.start_and_mmap().unwrap();

        // Panic while holding BitstreamGuard -> Drop must still release the block.
        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _guard = started.pull_frame(500).unwrap();
            assert_eq!(mock.unreleased_blocks(), 1);
            panic!("simulated consumer panic");
        }));
        assert!(res.is_err());
        assert_eq!(mock.unreleased_blocks(), 0);

        // Drain second frame, then pull from empty queue -> TimedOut.
        let g2 = started.pull_frame(500).unwrap();
        g2.release().unwrap();
        let err = started.pull_frame(500).err().unwrap();
        assert!(err.is_timeout());

        // Malformed sign must still release the pulled block.
        let bad = HdVideoencBs {
            sign: 0xdead_beef,
            pack_num: 1,
            blk: 999,
            ..Default::default()
        };
        mock.enqueue_raw_bs(path.path_id(), bad);
        let err = started.pull_frame(500).err().unwrap();
        assert!(matches!(err, HdalError::InvalidBitstream(_)));
        assert_eq!(mock.unreleased_blocks(), 0);
    }

    #[test]
    fn ring_buffer_handles_contiguous_wrap_and_bounds() {
        let mock = MockBackend::new();
        let path_id = hd_path_id(HD_DAL_VIDEOENC_BASE, 0, 0, 0);
        let payload: Vec<u8> = (0u8..48).collect();
        mock.enqueue_wrapped_pack(path_id, HD_CODEC_TYPE_H265, H265_NALU_IDR_W_RADL, &payload);

        let ctx = HdalContext::init(mock.clone()).unwrap();
        let enc = VideoEnc::init(&ctx).unwrap();
        let path = enc
            .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
            .unwrap();
        let started = path.start_and_mmap().unwrap();

        let guard = started.pull_frame(500).unwrap();
        let data = guard.pack_data(0).unwrap();
        assert!(data.is_wrapped());
        assert_eq!(data.len(), payload.len());

        let (a, b) = data.as_slices();
        assert!(!a.is_empty() && !b.is_empty());
        let mut reassembled = Vec::new();
        data.write_to(&mut reassembled).unwrap();
        assert_eq!(reassembled, payload);

        let (pfx, n) = data.prefix::<6>();
        assert_eq!(n, 6);
        assert_eq!(&pfx[..], &payload[..6]);

        // Out-of-bounds checks on MmapRingBuf::slice & cache flush across wrap boundary
        let ring = started.ring_buf();
        guard.flush_pack_cache(0).unwrap();
        assert!(ring.slice(ring.phy_base() - 4, 4).is_err());
        assert!(ring.slice(ring.phy_base() + ring.size(), 4).is_err());
        assert!(ring.slice(ring.phy_base(), ring.size() + 1).is_err());

        // Reject zero buf_size in MmapRingBuf::map
        let zero_info = nvt_hdal_sys::HdVideoencBufInfo {
            phy_addr: ring.phy_base(),
            buf_size: 0,
        };
        assert!(MmapRingBuf::map(mock.clone(), zero_info).is_err());
    }

    #[test]
    fn concurrent_pull_threads_via_thread_scope() {
        let mock = MockBackend::with_synthetic_dual_stream(50);
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let _mem = MemPools::init(&ctx, &default_dual_stream_pools()).unwrap();
        let enc = VideoEnc::init(&ctx).unwrap();
        let enc_main = enc
            .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
            .unwrap();
        let enc_sub = enc
            .open_path(HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_1)
            .unwrap();
        let run_main = enc_main.start_and_mmap().unwrap();
        let run_sub = enc_sub.start_and_mmap().unwrap();

        let (main_cnt, sub_cnt) = std::thread::scope(|s| {
            let t1 = s.spawn(|| {
                let mut n = 0usize;
                while let Ok(g) = run_main.pull_frame(100) {
                    assert_eq!(g.codec_type(), HD_CODEC_TYPE_H265);
                    for i in 0..g.pack_count() {
                        assert!(!g.pack_data(i).unwrap().is_empty());
                    }
                    n += 1;
                }
                n
            });
            let t2 = s.spawn(|| {
                let mut n = 0usize;
                while let Ok(g) = run_sub.pull_frame(100) {
                    assert_eq!(g.codec_type(), HD_CODEC_TYPE_H264);
                    for i in 0..g.pack_count() {
                        assert!(!g.pack_data(i).unwrap().is_empty());
                    }
                    n += 1;
                }
                n
            });
            (t1.join().unwrap(), t2.join().unwrap())
        });

        assert_eq!(main_cnt, 50);
        assert_eq!(sub_cnt, 50);
        assert_eq!(mock.unreleased_blocks(), 0);
    }

    #[test]
    fn mem_pool_builder_enforces_budget_and_slot_limit() {
        let mut b = MemPoolBuilder::new();
        b.add_common_pool(1024 * 1024, 20).unwrap();
        assert_eq!(b.total_bytes(), 20 * 1024 * 1024);
        assert!(b.build_within_budget(53 * 1024 * 1024).is_ok());
        assert!(b.build_within_budget(10 * 1024 * 1024).is_err());

        let mut b2 = MemPoolBuilder::new();
        for _ in 0..32 {
            b2.add_common_pool(4096, 1).unwrap();
        }
        assert!(b2.add_common_pool(4096, 1).is_err());

        // Dual-stream + snapshot pool fits inside 128 MiB FDT budget with >= 30 MiB free on gc8613
        let snap_cfg = SnapshotConfig::for_dimensions(3840, 2160, DEFAULT_SNAPSHOT_QUALITY);
        assert_eq!(snap_cfg.buf_size, nvt_hdal_sys::POOL_BLK_SNAPSHOT_4K);
        assert!(snap_cfg.buf_size >= nvt_hdal_sys::hd_videoenc_min_snapshot_buf_size(3840, 2160));
        assert_eq!(snap_cfg.buf_size % 4096, 0);
        assert!(snap_cfg.with_quality(95).is_ok());
        assert!(snap_cfg.with_quality(0).is_err());
        assert!(snap_cfg.with_quality(101).is_err());
        assert!(default_dual_stream_with_snapshot_pools(snap_cfg.buf_size).is_ok());
        assert_eq!(raw_blk_cnt_for_sensor("nvt_sen_gc8613"), 3);
        assert_eq!(raw_blk_cnt_for_sensor("nvt_sen_imx415"), 3);
        assert_eq!(raw_blk_cnt_for_sensor("nvt_sen_imx678"), 4);
        assert_eq!(raw_blk_cnt_for_sensor("nvt_sen_os12d40"), 4);
        assert_eq!(raw_blk_cnt_for_sensor("nvt_sen_os08c10"), 4);
        let gc_pools =
            dual_stream_pools_for_sensor("nvt_sen_gc8613", Some(snap_cfg.buf_size)).unwrap();
        assert_eq!(
            gc_pools.pool_info[0].blk_size,
            nvt_hdal_sys::POOL_BLK_RAW12_4K
        );
        assert_eq!(gc_pools.pool_info[0].blk_cnt, 3);
        assert_eq!(
            gc_pools.pool_info[1].blk_size,
            nvt_hdal_sys::POOL_BLK_YUV420_4K
        );
        assert_eq!(gc_pools.pool_info[1].blk_cnt, 4);
        let gc_total: u64 = gc_pools
            .pool_info
            .iter()
            .map(|p| u64::from(p.blk_size) * u64::from(p.blk_cnt))
            .sum();
        assert!(
            u64::from(nvt_hdal_sys::HDAL_MEDIA_BUDGET_BYTES) - gc_total >= 30 * 1024 * 1024,
            "gc8613 pools ({gc_total} B) must leave >= 30 MiB free inside 128 MiB"
        );
        let os_pools =
            dual_stream_pools_for_sensor("nvt_sen_imx678", Some(snap_cfg.buf_size)).unwrap();
        assert_eq!(
            os_pools.pool_info[0].blk_size,
            nvt_hdal_sys::POOL_BLK_RAW12_4K
        );
        assert_eq!(os_pools.pool_info[0].blk_cnt, 4);
        assert_eq!(os_pools.pool_info[1].blk_cnt, 4);
    }

    #[test]
    fn request_iframe_forces_idr_and_respects_stop() {
        let mock = MockBackend::with_synthetic_dual_stream(3);
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let enc = VideoEnc::init(&ctx).unwrap();
        let main_path = enc
            .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
            .unwrap();
        let sub_path = enc
            .open_path(HD_VIDEOENC_0_IN_1, HD_VIDEOENC_0_OUT_1)
            .unwrap();

        let ctrl_after_drop;
        {
            let run_main = main_path.start_and_mmap().unwrap();
            let run_sub = sub_path.start_and_mmap().unwrap();

            // Consume initial IDR on both streams; next queued frames are P-frames.
            let _ = run_main.pull_frame(100).unwrap();
            let _ = run_sub.pull_frame(100).unwrap();

            // Clone `'static` control handles (matching RTSP `on_play` callback usage).
            let main_ctrl = run_main.control_handle();
            let sub_ctrl = run_sub.control_handle();
            ctrl_after_drop = main_ctrl.clone();

            main_ctrl.request_iframe().unwrap();
            sub_ctrl.request_iframe().unwrap();

            // Next pulled frame on main must be H.265 IDR with VPS/SPS/PPS/IDR.
            let g_main = run_main.pull_frame(100).unwrap();
            assert_eq!(g_main.pack_count(), 4);
            assert_eq!(g_main.pack_type(0), Some(H265_NALU_VPS));
            assert_eq!(g_main.pack_type(1), Some(H265_NALU_SPS));
            assert_eq!(g_main.pack_type(2), Some(H265_NALU_PPS));
            assert_eq!(g_main.pack_type(3), Some(H265_NALU_IDR_W_RADL));
            drop(g_main);

            // Next pulled frame on sub must be H.264 IDR with SPS/PPS/IDR.
            let g_sub = run_sub.pull_frame(100).unwrap();
            assert_eq!(g_sub.pack_count(), 3);
            assert_eq!(g_sub.pack_type(0), Some(H264_NALU_SPS));
            assert_eq!(g_sub.pack_type(1), Some(H264_NALU_PPS));
            assert_eq!(g_sub.pack_type(2), Some(H264_NALU_IDR));
            drop(g_sub);

            assert!(
                mock.ops()
                    .contains(&MockOp::VideoencRequestIframe(main_path.path_id()))
            );
            assert!(
                mock.ops()
                    .contains(&MockOp::VideoencRequestIframe(sub_path.path_id()))
            );
        }

        // After `StartedVideoEnc` drops, control handle safely refuses calls without calling FFI.
        assert!(!ctrl_after_drop.is_active());
        assert!(ctrl_after_drop.request_iframe().is_err());
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
    }

    #[test]
    fn trig_snapshot_returns_valid_jpeg_and_cleans_up_block() {
        let mock = MockBackend::with_synthetic_dual_stream(1);
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let enc = VideoEnc::init(&ctx).unwrap();
        let path = enc
            .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
            .unwrap();
        let cfg = SnapshotConfig::for_dimensions(640, 360, 80);

        let ctrl_after_drop;
        {
            let run = path.start_and_mmap().unwrap();
            let ctrl = run.control_handle();
            ctrl_after_drop = ctrl.clone();

            let jpeg1 = ctrl.capture_snapshot(cfg).unwrap();
            assert_eq!(jpeg1, MOCK_JPEG_BYTES);
            assert_eq!(&jpeg1[..2], &[0xff, 0xd8]);
            assert_eq!(&jpeg1[jpeg1.len() - 2..], &[0xff, 0xd9]);

            // Second snapshot with different quality reuses the single cached `0xc000_xxxx` DMA block.
            let cfg_q95 = cfg.with_quality(95).unwrap();
            let jpeg2 = ctrl.capture_snapshot(cfg_q95).unwrap();
            assert_eq!(jpeg2, MOCK_JPEG_BYTES);
            assert_eq!(mock.unreleased_blocks(), 1); // cached reusable snapshot block
            assert_eq!(mock.active_mmap_count(), 2); // encoder ring + cached snapshot block

            let ops = mock.ops();
            let get_blk_count = ops
                .iter()
                .filter(|o| matches!(o, MockOp::MemGetBlock(_, _)))
                .count();
            let flush_count = ops
                .iter()
                .filter(|o| matches!(o, MockOp::MemFlushCache(_)))
                .count();
            assert_eq!(get_blk_count, 1);
            assert_eq!(flush_count, 2);
            assert_eq!(
                ops.iter()
                    .filter(|o| matches!(
                        o,
                        MockOp::VideoencTrigSnapshot(p, sz)
                            if *p == path.path_id() && *sz as usize == MOCK_JPEG_BYTES.len()
                    ))
                    .count(),
                2
            );
        }

        // On `StartedVideoEnc` drop, cached snapshot block is unmapped & released BEFORE stop.
        assert!(ctrl_after_drop.capture_snapshot(cfg).is_err());
        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);
        assert!(
            mock.ops()
                .iter()
                .any(|o| matches!(o, MockOp::MemReleaseBlock(_)))
        );
    }

    #[test]
    fn audio_pipeline_pulls_aac_and_tears_down_in_reverse_order() {
        use nvt_hdal_sys::{
            HD_AUDIO_CODEC_AAC, HD_AUDIOCAP_0_CTRL, HD_AUDIOCAP_0_IN_0, HD_AUDIOCAP_0_OUT_0,
            HD_AUDIOENC_0_IN_0, HD_AUDIOENC_0_OUT_0, HD_DAL_AUDIOENC_BASE, HdAudioBs,
        };

        let mock = MockBackend::with_synthetic_dual_stream(3);
        let aenc_id = hd_path_id(HD_DAL_AUDIOENC_BASE, 0, 0, 0);
        // Also test ADTS-wrapped AAC frame in the same queue.
        mock.enqueue_synthetic_aac_16k_mono(aenc_id, 1, true);
        let preset = AudioPreset::default_aac_16k_mono(false);

        {
            let ctx = HdalContext::init(mock.clone()).unwrap();
            let _mem = MemPools::init(&ctx, &default_dual_stream_pools()).unwrap();
            let acap = AudioCap::init(&ctx).unwrap();
            let aenc = AudioEnc::init(&ctx).unwrap();

            let acap_ctrl = acap.open_ctrl(HD_AUDIOCAP_0_CTRL).unwrap();
            acap_ctrl.set_dev_config(&preset.cap_dev_cfg).unwrap();
            acap_ctrl.set_drv_config(&preset.cap_drv_cfg).unwrap();

            let acap_path = acap
                .open_path(HD_AUDIOCAP_0_IN_0, HD_AUDIOCAP_0_OUT_0)
                .unwrap();
            acap_path.set_in(&preset.cap_in).unwrap();
            acap_path.set_out_anr(&preset.cap_anr).unwrap();

            let aenc_path = aenc
                .open_path(HD_AUDIOENC_0_IN_0, HD_AUDIOENC_0_OUT_0)
                .unwrap();
            aenc_path.set_path_config(&preset.enc_path_cfg).unwrap();
            aenc_path.set_in(&preset.enc_in).unwrap();
            aenc_path.set_out(&preset.enc_out).unwrap();
            acap_ctrl.set_volume(&preset.cap_volume).unwrap();

            let _abind = acap.bind(HD_AUDIOCAP_0_OUT_0, HD_AUDIOENC_0_IN_0).unwrap();
            let _r_acap = acap_path.start().unwrap();
            let r_aenc = aenc_path.start_and_mmap().unwrap();

            assert_eq!(mock.active_mmap_count(), 1);
            for idx in 0..3u64 {
                let g = r_aenc.pull_frame(500).unwrap();
                assert_eq!(g.codec(), HD_AUDIO_CODEC_AAC);
                assert_eq!(g.timestamp_us(), idx * 64_000);
                assert_eq!(g.data().unwrap().as_slices().0, MOCK_AAC_RAW_PAYLOAD);
                g.release().unwrap();
            }

            // 4th frame is ADTS-prefixed (7-byte sync 0xFF 0xF1)
            let g_adts = r_aenc.pull_frame(500).unwrap();
            let adts_bytes = g_adts.data().unwrap().as_slices().0;
            assert_eq!(adts_bytes.len(), 7 + MOCK_AAC_RAW_PAYLOAD.len());
            assert_eq!(&adts_bytes[..2], &[0xff, 0xf1]);
            drop(g_adts);

            // Empty queue returns TimedOut (-15)
            assert!(r_aenc.pull_frame(500).err().unwrap().is_timeout());

            // Malformed audio BS still releases block on error
            mock.enqueue_raw_audio_bs(
                aenc_id,
                HdAudioBs {
                    sign: 0xbad0_bad0,
                    size: 8,
                    blk: 0x1200_9999,
                    ..Default::default()
                },
            );
            assert!(matches!(
                r_aenc.pull_frame(500).err().unwrap(),
                HdalError::InvalidBitstream(_)
            ));
            assert_eq!(mock.unreleased_blocks(), 0);
        }

        assert_eq!(mock.unreleased_blocks(), 0);
        assert_eq!(mock.active_mmap_count(), 0);

        let ops = mock.ops();
        let pos = |target: MockOp| {
            ops.iter()
                .position(|op| *op == target)
                .unwrap_or_else(|| panic!("missing op {target:?}"))
        };
        let stop_enc = pos(MockOp::AudioencStop(aenc_id));
        let munmap = ops
            .iter()
            .position(|op| matches!(op, MockOp::MemMunmap(_, _)))
            .expect("missing munmap");
        let unbind = pos(MockOp::AudiocapUnbind(HD_AUDIOCAP_0_OUT_0));
        let close_enc = pos(MockOp::AudioencClose(aenc_id));
        let uninit_enc = pos(MockOp::AudioencUninit);
        let uninit_cap = pos(MockOp::AudiocapUninit);
        let uninit_mem = pos(MockOp::MemUninit);
        let uninit_common = pos(MockOp::CommonUninit);

        assert!(stop_enc < munmap);
        assert!(munmap < unbind);
        assert!(unbind < close_enc);
        assert!(close_enc < uninit_enc);
        assert!(uninit_enc < uninit_cap);
        assert!(uninit_cap < uninit_mem);
        assert!(uninit_mem < uninit_common);
    }

    #[test]
    fn privacy_mask_controller_lifecycle_and_auto_drop_on_mock() {
        let mock = MockBackend::new();
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let proc = VideoProc::init(&ctx).unwrap();
        {
            let masks = proc.privacy_mask_controller(0);
            masks
                .set_rect(
                    0,
                    PrivacyMaskRect {
                        x: 50,
                        y: 60,
                        width: 200,
                        height: 150,
                        color_rgb: 0x0000_0000,
                        alpha: 255,
                    },
                )
                .unwrap();
            masks
                .set_rect(
                    7,
                    PrivacyMaskRect {
                        x: 1000,
                        y: 500,
                        width: 300,
                        height: 200,
                        color_rgb: 0x00ff_0000,
                        alpha: 128,
                    },
                )
                .unwrap();
            assert_eq!(mock.active_privacy_mask_count(), 2);
            assert_eq!(masks.active_regions().len(), 2);
            let mask0_path = 0x2400_01e1;
            let (attr, active) = mock.privacy_mask(mask0_path).unwrap();
            assert!(active);
            assert_eq!(attr.position[0].x, 50);
            assert_eq!(attr.position[2].x, 250);
            assert_eq!(attr.position[2].y, 210);

            masks.clear(0).unwrap();
            assert_eq!(mock.active_privacy_mask_count(), 1);
            assert!(masks.get(0).is_none());
            // Leaving slot 7 active tests automatic stop+close on Drop.
        }
        assert_eq!(mock.active_privacy_mask_count(), 0);
    }

    #[test]
    fn live_stream_reconfigure_and_proc_out_frc_on_mock() {
        use nvt_hdal_sys::{
            HD_ERR_NOT_START, HD_H265E_CABAC_CODING, HD_H265E_LEVEL_5_0, HD_H265E_MAIN_PROFILE,
            HdVideoencOutH26x, hd_video_frc_ratio,
        };

        let mock = MockBackend::with_synthetic_dual_stream(2);
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let proc = VideoProc::init(&ctx).unwrap();
        let enc = VideoEnc::init(&ctx).unwrap();

        let proc_out = proc
            .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0)
            .unwrap();
        let enc_main = enc
            .open_path(HD_VIDEOENC_0_IN_0, HD_VIDEOENC_0_OUT_0)
            .unwrap();
        enc_main
            .set_out_h26x(&HdVideoencOutH26x {
                codec_type: HD_CODEC_TYPE_H265,
                gop_num: 50,
                profile: HD_H265E_MAIN_PROFILE,
                level_idc: HD_H265E_LEVEL_5_0,
                entropy_mode: HD_H265E_CABAC_CODING,
                ..Default::default()
            })
            .unwrap();

        let proc_ctrl;
        let enc_ctrl;
        {
            let r_proc = proc_out.start().unwrap();
            let r_enc = enc_main.start_and_mmap().unwrap();
            proc_ctrl = r_proc.control_handle();
            enc_ctrl = r_enc.control_handle();

            proc_ctrl.update_out_frc(10, 25).unwrap();
            assert_eq!(
                mock.last_out_frc(proc_out.path_id()).unwrap().frc,
                hd_video_frc_ratio(10, 25)
            );

            enc_ctrl
                .reconfigure_stream(
                    Some(LiveRateControl::cbr(3_000_000, 10)),
                    Some(20),
                    Some((10, 25)),
                )
                .unwrap();
            assert_eq!(
                mock.last_rate_control_cbr(enc_main.path_id())
                    .unwrap()
                    .bitrate,
                3_000_000
            );
            assert_eq!(mock.last_gop(enc_main.path_id()), Some(20));
            assert_eq!(
                mock.last_in_frc(enc_main.path_id()).unwrap().frc,
                hd_video_frc_ratio(10, 25)
            );
        }

        // After Started guards drop, live control handles cleanly return HD_ERR_NOT_START.
        assert!(!proc_ctrl.is_active());
        assert!(!enc_ctrl.is_active());
        assert!(matches!(
            proc_ctrl.update_out_frc(5, 25),
            Err(HdalError::Api {
                code: HD_ERR_NOT_START,
                ..
            })
        ));
        assert!(matches!(
            enc_ctrl.update_rate_control(LiveRateControl::cbr(2_000_000, 15)),
            Err(HdalError::Api {
                code: HD_ERR_NOT_START,
                ..
            })
        ));
    }

    #[test]
    fn videoproc_out_ex_nv12_pull_maps_and_releases_before_drop() {
        use nvt_hdal_sys::{
            HD_VIDEO_PXLFMT_YUV420, HD_VIDEOPROC_0_OUT_6, HdDim, hd_video_frc_ratio,
            md::HdVideoprocOutEx,
        };

        let mock = MockBackend::new();
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let proc = VideoProc::init(&ctx).unwrap();
        let out_ex = proc
            .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_6)
            .unwrap();
        out_ex
            .set_out_ex(&HdVideoprocOutEx {
                src_path: HD_VIDEOPROC_0_OUT_0,
                dim: HdDim { w: 16, h: 16 },
                pxlfmt: HD_VIDEO_PXLFMT_YUV420,
                dir: 0,
                frc: hd_video_frc_ratio(5, 25),
                depth: 1,
            })
            .unwrap();

        let mut nv12 = vec![128u8; 16 * 16 + 16 * 8];
        nv12[..16 * 16].fill(200);
        mock.enqueue_synthetic_nv12(out_ex.path_id(), 16, 16, 123_456, &nv12);

        let started = out_ex.start().unwrap();
        {
            let guard = started.pull_frame(100).unwrap();
            assert_eq!(guard.width(), 16);
            assert_eq!(guard.height(), 16);
            assert_eq!(guard.timestamp_us(), 123_456);
            {
                let mapped = guard.map_nv12().unwrap();
                assert_eq!(mock.active_mmap_count(), 1);
                let mut rgb = vec![0u8; 3 * 8 * 8];
                let tf = nv12_to_planar_rgb_u8(
                    mapped.y_plane().unwrap(),
                    mapped.uv_plane().unwrap(),
                    mapped.width(),
                    mapped.height(),
                    mapped.y_stride(),
                    mapped.uv_stride(),
                    8,
                    8,
                    &mut rgb,
                )
                .unwrap();
                assert_eq!(tf.scaled_w, 8);
                assert_eq!(rgb[0], 200); // Y=200, U=V=128 -> R=G=B=200
            }
            // MappedNv12Frame dropped -> munmap already ran while VideoFrameGuard still alive.
            assert_eq!(mock.active_mmap_count(), 0);
        }
        assert_eq!(mock.unreleased_blocks(), 0);
    }

    #[test]
    fn videoproc_out_ex_nv12_pull_maps_unaligned_phy_addr_cleanly() {
        use nvt_hdal_sys::HD_VIDEOPROC_0_OUT_5;

        let mock = MockBackend::new();
        let ctx = HdalContext::init(mock.clone()).unwrap();
        let proc = VideoProc::init(&ctx).unwrap();
        let out_ex = proc
            .open_path(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_5)
            .unwrap();

        // Sub-page aligned `y_pa = 0x2000_0800` (e.g. `POOL_BLK_YUV420_640X360 = 0x54800`).
        let mut nv12 = vec![0u8; 16 * 16 + 16 * 8];
        for (i, b) in nv12[..16 * 16].iter_mut().enumerate() {
            *b = (i as u8).wrapping_add(17);
        }
        nv12[16 * 16..].fill(0x9a);
        mock.enqueue_synthetic_nv12_at_pa(out_ex.path_id(), 0x2000_0800, 16, 16, 777_000, &nv12);

        let started = out_ex.start().unwrap();
        {
            let guard = started.pull_frame(100).unwrap();
            assert_eq!(guard.raw().phy_addr[0], 0x2000_0800);
            {
                let mapped = guard.map_nv12().unwrap();
                assert_eq!(mock.active_mmap_count(), 1);
                let y = mapped.y_plane().unwrap();
                let uv = mapped.uv_plane().unwrap();
                assert_eq!(y.len(), 16 * 16);
                assert_eq!(uv.len(), 16 * 8);
                assert_eq!(y[0], 17);
                assert_eq!(y[255], 16);
                assert!(uv.iter().all(|&b| b == 0x9a));
            }
            assert_eq!(mock.active_mmap_count(), 0);
        }
        assert_eq!(mock.unreleased_blocks(), 0);

        let ops = mock.ops();
        let expected_len = 0x800 + (16 * 16 + 16 * 8);
        assert!(ops.contains(&MockOp::MemMmap(0x2000_0000, expected_len)));
        assert!(ops.contains(&MockOp::MemMunmap(0x2000_0000, expected_len)));
    }
}
