//! Bounded multi-client stream track fanout (video + optional AAC audio) with
//! parameter-set caching and non-blocking slow-client backpressure.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use crate::annexb::{Codec, TwoSlice, for_each_nal, h264, h265, is_keyframe_nal};
use crate::rtp::{strip_adts_header, timestamp_us_to_rtp_90khz, timestamp_us_to_rtp_clock};
use crate::sdp::{AudioCodec, ParamSets, build_sdp_with_audio};

/// Default maximum number of queued video frames per connected RTSP client.
pub const DEFAULT_CLIENT_QUEUE_CAPACITY: usize = 16;

/// Shared atomic metrics across the RTSP server.
#[derive(Debug, Default)]
pub struct RtspMetrics {
    pub(crate) active_clients: AtomicUsize,
    pub(crate) packets_sent: AtomicU64,
    pub(crate) bytes_sent: AtomicU64,
    pub(crate) dropped_frames: AtomicU64,
    pub(crate) rtcp_sr_sent: AtomicU64,
}

impl RtspMetrics {
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of currently playing RTSP clients across all streams.
    #[inline]
    pub fn active_clients(&self) -> usize {
        self.active_clients.load(Ordering::Relaxed)
    }

    /// Total interleaved RTP/RTCP packets written across all clients (video + audio).
    #[inline]
    pub fn packets_sent(&self) -> u64 {
        self.packets_sent.load(Ordering::Relaxed)
    }

    /// Total bytes written (including 4-byte `$` interleaved headers and RTP/RTCP headers).
    #[inline]
    pub fn bytes_sent(&self) -> u64 {
        self.bytes_sent.load(Ordering::Relaxed)
    }

    /// Total frames dropped for slow clients to avoid blocking encoder threads.
    #[inline]
    pub fn dropped_frames(&self) -> u64 {
        self.dropped_frames.load(Ordering::Relaxed)
    }

    /// Total compound RFC 3550 RTCP Sender Reports transmitted across all clients.
    #[inline]
    pub fn rtcp_sr_sent(&self) -> u64 {
        self.rtcp_sr_sent.load(Ordering::Relaxed)
    }
}

/// Shared encoded video access unit fanned out to video subscribers of a stream.
#[derive(Debug)]
pub(crate) struct QueuedFrame {
    pub timestamp_us: u64,
    pub rtp_timestamp: u32,
    pub is_keyframe: bool,
    data: Vec<u8>,
    ranges: Vec<(u32, u32)>,
}

impl QueuedFrame {
    #[inline]
    pub fn nal_count(&self) -> usize {
        self.ranges.len()
    }

    #[inline]
    pub fn nal(&self, idx: usize) -> &[u8] {
        let (start, end) = self.ranges[idx];
        &self.data[start as usize..end as usize]
    }
}

/// Shared encoded AAC-LC audio access unit (raw AU, ADTS already stripped).
#[derive(Debug)]
pub(crate) struct QueuedAudioFrame {
    pub timestamp_us: u64,
    pub rtp_timestamp: u32,
    pub data: Vec<u8>,
}

/// Next media unit ready to transmit for a playing RTSP client.
pub(crate) enum PopItem {
    Video(Arc<QueuedFrame>),
    Audio(Arc<QueuedAudioFrame>),
    Timeout,
    Closed,
}

struct InboxInner {
    video_frames: VecDeque<Arc<QueuedFrame>>,
    audio_frames: VecDeque<Arc<QueuedAudioFrame>>,
    awaiting_keyframe: bool,
    closed: bool,
}

/// Unified per-client bounded media queue holding both video and optional audio frames
/// behind one `Mutex` + `Condvar` (avoids extra threads per track on single-core Cortex-A9).
pub(crate) struct ClientInbox {
    id: u64,
    video_capacity: usize,
    audio_capacity: usize,
    inner: Mutex<InboxInner>,
    cv: Condvar,
}

impl ClientInbox {
    pub fn new(id: u64, video_capacity: usize) -> Self {
        let v_cap = video_capacity.max(1);
        let a_cap = v_cap.saturating_mul(2).max(4);
        Self {
            id,
            video_capacity: v_cap,
            audio_capacity: a_cap,
            inner: Mutex::new(InboxInner {
                video_frames: VecDeque::with_capacity(v_cap),
                audio_frames: VecDeque::with_capacity(a_cap),
                awaiting_keyframe: true,
                closed: false,
            }),
            cv: Condvar::new(),
        }
    }

    /// Non-blocking video enqueue called by the HDAL video encoder thread.
    ///
    /// Returns `false` if this subscriber is closed and should be pruned.
    pub fn try_push_video(
        &self,
        frame: &Arc<QueuedFrame>,
        metrics: &RtspMetrics,
        track_dropped: &AtomicU64,
    ) -> bool {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if inner.closed {
            return false;
        }

        if inner.awaiting_keyframe {
            if !frame.is_keyframe {
                metrics.dropped_frames.fetch_add(1, Ordering::Relaxed);
                track_dropped.fetch_add(1, Ordering::Relaxed);
                return true;
            }
            inner.awaiting_keyframe = false;
        }

        if inner.video_frames.len() >= self.video_capacity {
            if frame.is_keyframe {
                let evicted = inner.video_frames.len() as u64;
                inner.video_frames.clear();
                metrics.dropped_frames.fetch_add(evicted, Ordering::Relaxed);
                track_dropped.fetch_add(evicted, Ordering::Relaxed);
                inner.video_frames.push_back(Arc::clone(frame));
                self.cv.notify_one();
            } else {
                inner.awaiting_keyframe = true;
                metrics.dropped_frames.fetch_add(1, Ordering::Relaxed);
                track_dropped.fetch_add(1, Ordering::Relaxed);
            }
            return true;
        }

        inner.video_frames.push_back(Arc::clone(frame));
        self.cv.notify_one();
        true
    }

    /// Non-blocking audio enqueue called by the HDAL audio encoder thread.
    ///
    /// Returns `false` if this subscriber is closed and should be pruned.
    pub fn try_push_audio(
        &self,
        frame: &Arc<QueuedAudioFrame>,
        metrics: &RtspMetrics,
        audio_dropped: &AtomicU64,
    ) -> bool {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if inner.closed {
            return false;
        }

        if inner.audio_frames.len() >= self.audio_capacity {
            let _ = inner.audio_frames.pop_front();
            metrics.dropped_frames.fetch_add(1, Ordering::Relaxed);
            audio_dropped.fetch_add(1, Ordering::Relaxed);
        }

        inner.audio_frames.push_back(Arc::clone(frame));
        self.cv.notify_one();
        true
    }

    pub fn pop_wait(&self, timeout: Duration) -> PopItem {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(item) = pop_next_ready(&mut inner) {
            return item;
        }
        if inner.closed {
            return PopItem::Closed;
        }
        let (mut inner, _) = self
            .cv
            .wait_timeout(inner, timeout)
            .unwrap_or_else(|e| e.into_inner());
        if let Some(item) = pop_next_ready(&mut inner) {
            item
        } else if inner.closed {
            PopItem::Closed
        } else {
            PopItem::Timeout
        }
    }

    pub fn close(&self) {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.closed = true;
        inner.video_frames.clear();
        inner.audio_frames.clear();
        self.cv.notify_all();
    }
}

#[inline]
fn pop_next_ready(inner: &mut InboxInner) -> Option<PopItem> {
    if let Some(v) = inner.video_frames.pop_front() {
        return Some(PopItem::Video(v));
    }
    if let Some(a) = inner.audio_frames.pop_front() {
        return Some(PopItem::Audio(a));
    }
    None
}

/// Optional callback invoked when a client issues `PLAY` on a video track (e.g. `request_iframe`).
pub type OnPlayCallback = Arc<dyn Fn() + Send + Sync>;

const NO_TIMESTAMP_US: u64 = u64::MAX;

pub(crate) struct AudioTrackState {
    name: String,
    codec: AudioCodec,
    metrics: Arc<RtspMetrics>,
    subscribers: Mutex<Vec<Arc<ClientInbox>>>,
    active_subs: AtomicUsize,
    dropped_frames: AtomicU64,
    latest_rtp_ts: AtomicU32,
    latest_ts_us: AtomicU64,
}

impl AudioTrackState {
    pub fn new(name: String, codec: AudioCodec, metrics: Arc<RtspMetrics>) -> Self {
        Self {
            name,
            codec,
            metrics,
            subscribers: Mutex::new(Vec::new()),
            active_subs: AtomicUsize::new(0),
            dropped_frames: AtomicU64::new(0),
            latest_rtp_ts: AtomicU32::new(0),
            latest_ts_us: AtomicU64::new(NO_TIMESTAMP_US),
        }
    }

    #[inline]
    pub fn codec(&self) -> AudioCodec {
        self.codec
    }

    #[inline]
    pub fn latest_timestamp_us(&self) -> Option<u64> {
        let v = self.latest_ts_us.load(Ordering::Relaxed);
        if v == NO_TIMESTAMP_US { None } else { Some(v) }
    }

    fn add_subscriber(&self, inbox: &Arc<ClientInbox>) {
        let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        subs.push(Arc::clone(inbox));
        self.active_subs.fetch_add(1, Ordering::Release);
    }

    fn remove_subscriber(&self, id: u64) {
        let removed = {
            let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
            let before = subs.len();
            subs.retain(|s| s.id != id);
            subs.len() < before
        };
        if removed {
            self.active_subs.fetch_sub(1, Ordering::Release);
        }
    }

    fn close_all_subscribers(&self) {
        let subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        for s in subs.iter() {
            s.close();
        }
    }

    /// Push one AAC-LC audio frame (raw or ADTS-wrapped; contiguous or ring-wrapped).
    ///
    /// Performs **zero heap allocations** when no client has subscribed to audio.
    pub fn push_aac_slices(&self, timestamp_us: u64, first: &[u8], second: &[u8]) {
        let rtp_ts = timestamp_us_to_rtp_clock(timestamp_us, self.codec.sample_rate());
        self.latest_rtp_ts.store(rtp_ts, Ordering::Relaxed);
        self.latest_ts_us
            .store(timestamp_us.min(NO_TIMESTAMP_US - 1), Ordering::Relaxed);

        let total_len = first.len() + second.len();
        if total_len == 0 {
            return;
        }

        // Fast exit: no connected audio subscribers -> zero heap allocation.
        if self.active_subs.load(Ordering::Acquire) == 0 {
            return;
        }

        let raw_data: Vec<u8> = if second.is_empty() {
            let stripped = strip_adts_header(first);
            if stripped.is_empty() {
                return;
            }
            stripped.to_vec()
        } else {
            let mut combined = Vec::with_capacity(total_len);
            combined.extend_from_slice(first);
            combined.extend_from_slice(second);
            let stripped = strip_adts_header(&combined);
            if stripped.is_empty() {
                return;
            }
            if stripped.len() == combined.len() {
                combined
            } else {
                stripped.to_vec()
            }
        };

        let frame = Arc::new(QueuedAudioFrame {
            timestamp_us,
            rtp_timestamp: rtp_ts,
            data: raw_data,
        });

        let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        let before = subs.len();
        subs.retain(|s| s.try_push_audio(&frame, &self.metrics, &self.dropped_frames));
        let pruned = before - subs.len();
        if pruned > 0 {
            self.active_subs.fetch_sub(pruned, Ordering::Release);
        }
    }
}

pub(crate) struct TrackState {
    name: String,
    codec: Codec,
    queue_capacity: usize,
    on_play: Option<OnPlayCallback>,
    metrics: Arc<RtspMetrics>,
    params: Mutex<ParamSets>,
    subscribers: Mutex<Vec<Arc<ClientInbox>>>,
    next_sub_id: AtomicU64,
    active_subs: AtomicUsize,
    dropped_frames: AtomicU64,
    latest_rtp_ts: AtomicU32,
    latest_ts_us: AtomicU64,
    audio: Option<Arc<AudioTrackState>>,
}

impl TrackState {
    pub fn new(
        name: String,
        codec: Codec,
        queue_capacity: usize,
        on_play: Option<OnPlayCallback>,
        audio_codec: Option<AudioCodec>,
        metrics: Arc<RtspMetrics>,
    ) -> Self {
        let audio = audio_codec
            .map(|ac| Arc::new(AudioTrackState::new(name.clone(), ac, Arc::clone(&metrics))));
        Self {
            name,
            codec,
            queue_capacity: queue_capacity.max(1),
            on_play,
            metrics,
            params: Mutex::new(ParamSets::default()),
            subscribers: Mutex::new(Vec::new()),
            next_sub_id: AtomicU64::new(1),
            active_subs: AtomicUsize::new(0),
            dropped_frames: AtomicU64::new(0),
            latest_rtp_ts: AtomicU32::new(0),
            latest_ts_us: AtomicU64::new(NO_TIMESTAMP_US),
            audio,
        }
    }

    #[inline]
    pub fn name(&self) -> &str {
        &self.name
    }

    #[inline]
    pub fn codec(&self) -> Codec {
        self.codec
    }

    #[inline]
    pub fn audio_state(&self) -> Option<&Arc<AudioTrackState>> {
        self.audio.as_ref()
    }

    #[inline]
    pub fn latest_timestamp_us(&self) -> Option<u64> {
        let v = self.latest_ts_us.load(Ordering::Relaxed);
        if v == NO_TIMESTAMP_US { None } else { Some(v) }
    }

    pub fn build_sdp(&self) -> String {
        let params = self
            .params
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        let audio_codec = self.audio.as_ref().map(|a| a.codec());
        build_sdp_with_audio(&self.name, self.codec, &params, audio_codec)
    }

    pub fn has_parameter_sets(&self) -> bool {
        let p = self.params.lock().unwrap_or_else(|e| e.into_inner());
        match self.codec {
            Codec::H265 => p.vps.is_some() && p.sps.is_some() && p.pps.is_some(),
            Codec::H264 => p.sps.is_some() && p.pps.is_some(),
        }
    }

    /// Subscribe a playing client to video (`want_video`) and/or audio (`want_audio`).
    pub fn subscribe(self: &Arc<Self>, want_video: bool, want_audio: bool) -> TrackSubscription {
        let id = self.next_sub_id.fetch_add(1, Ordering::Relaxed);
        let inbox = Arc::new(ClientInbox::new(id, self.queue_capacity));
        if want_video {
            let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
            subs.push(Arc::clone(&inbox));
            self.active_subs.fetch_add(1, Ordering::Release);
        }
        let subscribed_audio = if want_audio {
            if let Some(ref audio) = self.audio {
                audio.add_subscriber(&inbox);
                true
            } else {
                false
            }
        } else {
            false
        };
        self.metrics.active_clients.fetch_add(1, Ordering::Relaxed);
        TrackSubscription {
            track: Arc::clone(self),
            inbox,
            subscribed_video: want_video,
            subscribed_audio,
        }
    }

    pub fn notify_on_play(&self) {
        if let Some(ref cb) = self.on_play {
            cb();
        }
    }

    pub fn close_all_subscribers(&self) {
        let subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        for s in subs.iter() {
            s.close();
        }
        if let Some(ref audio) = self.audio {
            audio.close_all_subscribers();
        }
    }

    fn unsubscribe_video(&self, id: u64) {
        let removed = {
            let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
            let before = subs.len();
            subs.retain(|s| s.id != id);
            subs.len() < before
        };
        if removed {
            self.active_subs.fetch_sub(1, Ordering::Release);
        }
    }

    /// Push one encoded video access unit (1..=N Annex-B packs, contiguous or ring-wrapped).
    ///
    /// Performs **zero heap allocations** when no RTSP client is subscribed (after initial
    /// parameter set caching), and never blocks on client socket I/O.
    pub fn push_annexb_frame(&self, timestamp_us: u64, packs: &[(&[u8], &[u8])]) {
        let rtp_ts = timestamp_us_to_rtp_90khz(timestamp_us);
        self.latest_rtp_ts.store(rtp_ts, Ordering::Relaxed);
        self.latest_ts_us
            .store(timestamp_us.min(NO_TIMESTAMP_US - 1), Ordering::Relaxed);

        let mut saw_vps = false;
        let mut saw_sps = false;
        let mut saw_pps = false;
        let mut is_keyframe = false;
        let mut nal_count = 0usize;
        let mut total_payload_bytes = 0usize;

        for &(first, second) in packs {
            let view = TwoSlice::new(first, second);
            for_each_nal(self.codec, view, |nal| {
                nal_count += 1;
                total_payload_bytes += nal.len();
                if is_keyframe_nal(self.codec, nal.nal_type) {
                    is_keyframe = true;
                }
                match self.codec {
                    Codec::H265 => match nal.nal_type {
                        h265::VPS => {
                            saw_vps = true;
                            self.update_param(|p| &mut p.vps, &nal);
                        }
                        h265::SPS => {
                            saw_sps = true;
                            self.update_param(|p| &mut p.sps, &nal);
                        }
                        h265::PPS => {
                            saw_pps = true;
                            self.update_param(|p| &mut p.pps, &nal);
                        }
                        _ => {}
                    },
                    Codec::H264 => match nal.nal_type {
                        h264::SPS => {
                            saw_sps = true;
                            self.update_param(|p| &mut p.sps, &nal);
                        }
                        h264::PPS => {
                            saw_pps = true;
                            self.update_param(|p| &mut p.pps, &nal);
                        }
                        _ => {}
                    },
                }
            });
        }

        if nal_count == 0 {
            return;
        }

        if self.active_subs.load(Ordering::Acquire) == 0 {
            return;
        }

        let mut data = Vec::with_capacity(total_payload_bytes + 128);
        let mut ranges: Vec<(u32, u32)> = Vec::with_capacity(nal_count + 3);

        if is_keyframe {
            let params = self.params.lock().unwrap_or_else(|e| e.into_inner());
            let mut push_cached = |opt: &Option<Vec<u8>>| {
                if let Some(bytes) = opt {
                    let start = data.len() as u32;
                    data.extend_from_slice(bytes);
                    let end = data.len() as u32;
                    ranges.push((start, end));
                }
            };
            match self.codec {
                Codec::H265 => {
                    if !saw_vps {
                        push_cached(&params.vps);
                    }
                    if !saw_sps {
                        push_cached(&params.sps);
                    }
                    if !saw_pps {
                        push_cached(&params.pps);
                    }
                }
                Codec::H264 => {
                    if !saw_sps {
                        push_cached(&params.sps);
                    }
                    if !saw_pps {
                        push_cached(&params.pps);
                    }
                }
            }
        }

        for &(first, second) in packs {
            let view = TwoSlice::new(first, second);
            for_each_nal(self.codec, view, |nal| {
                let start = data.len() as u32;
                nal.append_to(&mut data);
                let end = data.len() as u32;
                if end > start {
                    ranges.push((start, end));
                }
            });
        }

        if ranges.is_empty() {
            return;
        }

        let frame = Arc::new(QueuedFrame {
            timestamp_us,
            rtp_timestamp: rtp_ts,
            is_keyframe,
            data,
            ranges,
        });

        let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        let before = subs.len();
        subs.retain(|s| s.try_push_video(&frame, &self.metrics, &self.dropped_frames));
        let pruned = before - subs.len();
        if pruned > 0 {
            self.active_subs.fetch_sub(pruned, Ordering::Release);
        }
    }

    fn update_param(
        &self,
        slot: impl FnOnce(&mut ParamSets) -> &mut Option<Vec<u8>>,
        nal: &crate::annexb::NalSpan<'_>,
    ) {
        let mut params = self.params.lock().unwrap_or_else(|e| e.into_inner());
        let target = slot(&mut params);
        if let Some(existing) = target.as_ref()
            && nal.eq_slice(existing)
        {
            return;
        }
        *target = Some(nal.to_vec());
    }
}

/// RAII subscription handle for a playing RTSP client (video and/or audio).
pub(crate) struct TrackSubscription {
    track: Arc<TrackState>,
    inbox: Arc<ClientInbox>,
    subscribed_video: bool,
    subscribed_audio: bool,
}

impl TrackSubscription {
    pub fn inbox(&self) -> &Arc<ClientInbox> {
        &self.inbox
    }

    pub fn close(&self) {
        self.inbox.close();
    }
}

impl Drop for TrackSubscription {
    fn drop(&mut self) {
        self.inbox.close();
        if self.subscribed_video {
            self.track.unsubscribe_video(self.inbox.id);
        }
        if self.subscribed_audio
            && let Some(ref audio) = self.track.audio
        {
            audio.remove_subscriber(self.inbox.id);
        }
        self.track
            .metrics
            .active_clients
            .fetch_sub(1, Ordering::Relaxed);
    }
}

/// Producer handle used by video encoder pull threads to push frames into an RTSP track.
#[derive(Clone)]
pub struct TrackHandle {
    pub(crate) inner: Arc<TrackState>,
}

impl TrackHandle {
    /// Push one Annex-B access unit consisting of 1..=N contiguous or ring-wrapped packs.
    ///
    /// Compatible directly with `nvt-hdal`'s `guard.pack_data(i)?.as_slices()`.
    /// Never blocks on RTSP client network I/O.
    #[inline]
    pub fn push_annexb_frame(&self, timestamp_us: u64, packs: &[(&[u8], &[u8])]) {
        self.inner.push_annexb_frame(timestamp_us, packs);
    }

    /// Convenience wrapper for pushing a single contiguous Annex-B byte slice.
    #[inline]
    pub fn push_annexb_bytes(&self, timestamp_us: u64, annexb: &[u8]) {
        self.inner.push_annexb_frame(timestamp_us, &[(annexb, &[])]);
    }

    /// Track stream name (normalized without leading `/`, e.g. `"main"` or `"sub"`).
    pub fn name(&self) -> &str {
        self.inner.name()
    }

    /// Track video codec (`H265` or `H264`).
    pub fn codec(&self) -> Codec {
        self.inner.codec()
    }

    /// Returns `true` once all parameter sets (VPS/SPS/PPS or SPS/PPS) have been cached.
    pub fn has_parameter_sets(&self) -> bool {
        self.inner.has_parameter_sets()
    }

    /// Number of active playing clients subscribed to this video track.
    pub fn active_clients(&self) -> usize {
        self.inner.active_subs.load(Ordering::Relaxed)
    }

    /// Cumulative frames dropped for slow clients on this video track.
    pub fn dropped_frames(&self) -> u64 {
        self.inner.dropped_frames.load(Ordering::Relaxed)
    }
}

/// Producer handle used by audio encoder pull threads to push AAC-LC frames into a stream's
/// `trackID=1` audio track.
#[derive(Clone)]
pub struct AudioTrackHandle {
    pub(crate) inner: Arc<AudioTrackState>,
}

impl AudioTrackHandle {
    /// Push one AAC-LC frame (raw AU or 7/9-byte ADTS-wrapped; ADTS is stripped automatically).
    ///
    /// Performs zero heap allocations when no client is subscribed to audio and never blocks
    /// on client socket I/O.
    #[inline]
    pub fn push_aac_frame(&self, timestamp_us: u64, aac_frame: &[u8]) {
        self.inner.push_aac_slices(timestamp_us, aac_frame, &[]);
    }

    /// Push one possibly ring-buffer-wrapped AAC-LC frame (`first`, `second`).
    ///
    /// Compatible directly with `nvt-hdal`'s `PackData::as_slices()`.
    #[inline]
    pub fn push_aac_slices(&self, timestamp_us: u64, first: &[u8], second: &[u8]) {
        self.inner.push_aac_slices(timestamp_us, first, second);
    }

    /// Stream name this audio track belongs to (e.g. `"main"`).
    pub fn name(&self) -> &str {
        &self.inner.name
    }

    /// Audio codec configuration (e.g. 16 kHz mono AAC-LC).
    pub fn codec(&self) -> AudioCodec {
        self.inner.codec()
    }

    /// Number of active playing clients subscribed to this audio track.
    pub fn active_clients(&self) -> usize {
        self.inner.active_subs.load(Ordering::Relaxed)
    }

    /// Cumulative audio frames dropped for slow clients on this track.
    pub fn dropped_frames(&self) -> u64 {
        self.inner.dropped_frames.load(Ordering::Relaxed)
    }
}
