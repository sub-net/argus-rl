//! Lightweight pure-Rust RTSP 1.0 over TCP interleaved server and
//! RFC 7798 (H.265) / RFC 6184 (H.264) / RFC 3640 (MPEG4-GENERIC AAC) RTP packetizers.
//!
//! Zero third-party dependencies — built strictly on `std` for 75 MiB RAM
//! embedded targets (`IPC_56064M8MP`, single-core ARMv7 Cortex-A9).

mod annexb;
pub mod auth;
mod base64;
pub mod rtcp;
pub mod rtp;
pub mod sdp;
pub mod server;
pub mod track;

pub use annexb::Codec;
pub use auth::BasicAuth;
pub use rtcp::{
    DEFAULT_RTCP_SR_INTERVAL, INTERLEAVED_RTCP_SR_LEN, NtpClockAnchor, NtpTimestamp, RTCP_PT_SDES,
    RTCP_PT_SR, encode_interleaved_sr,
};
pub use rtp::{
    AacRtpPacketizer, DEFAULT_MTU, RtpPacketizer, strip_adts_header, timestamp_us_to_rtp_90khz,
    timestamp_us_to_rtp_clock,
};
pub use sdp::{
    AudioCodec, ParamSets, RTP_AUDIO_PAYLOAD_TYPE, RTP_PAYLOAD_TYPE, build_sdp,
    build_sdp_with_audio,
};
pub use server::{
    DEFAULT_MAX_CLIENTS, RtspConfig, RtspServer, RtspServerBuilder, RtspServerHandle,
    bind_tcp_with_v6_fallback,
};
pub use track::{
    AudioTrackHandle, DEFAULT_CLIENT_QUEUE_CAPACITY, OnPlayCallback, RtspMetrics, TrackHandle,
};

#[cfg(test)]
mod integration_tests {
    use super::*;
    use std::io::{BufRead, BufReader, Read, Write};
    use std::net::{SocketAddr, TcpStream};
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::time::{Duration, Instant};

    fn make_hevc_keyframe(payload_len: usize) -> Vec<u8> {
        let mut buf = Vec::new();
        buf.extend_from_slice(&[0, 0, 0, 1, 0x40, 0x01, 0x0c, 0x01, 0xff]);
        buf.extend_from_slice(&[0, 0, 0, 1, 0x42, 0x01, 0x01, 0x01, 0x60]);
        buf.extend_from_slice(&[0, 0, 0, 1, 0x44, 0x01, 0xc0, 0xf3]);
        buf.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01]);
        buf.extend((0..payload_len).map(|i| (i & 0xff) as u8));
        buf
    }

    fn make_hevc_pframe(payload_len: usize) -> Vec<u8> {
        let mut buf = vec![0, 0, 0, 1, 0x02, 0x01];
        buf.extend((0..payload_len).map(|i| ((i + 17) & 0xff) as u8));
        buf
    }

    fn make_h264_keyframe(payload_len: usize) -> Vec<u8> {
        let mut buf = Vec::new();
        buf.extend_from_slice(&[0, 0, 0, 1, 0x67, 0x4d, 0x00, 0x1f, 0x9a]);
        buf.extend_from_slice(&[0, 0, 0, 1, 0x68, 0xee, 0x3c, 0x80]);
        buf.extend_from_slice(&[0, 0, 0, 1, 0x65]);
        buf.extend((0..payload_len).map(|i| ((i * 3) & 0xff) as u8));
        buf
    }

    fn make_adts_aac_frame(raw_au: &[u8]) -> Vec<u8> {
        let frame_len = 7 + raw_au.len();
        let mut out = Vec::with_capacity(frame_len);
        out.push(0xff);
        out.push(0xf1); // MPEG-4, layer 0, no CRC
        out.push(0x60); // AAC-LC, 16 kHz, mono
        out.push(0x40 | (((frame_len >> 11) & 0x03) as u8));
        out.push(((frame_len >> 3) & 0xff) as u8);
        out.push((((frame_len & 0x07) << 5) as u8) | 0x1f);
        out.push(0xfc);
        out.extend_from_slice(raw_au);
        out
    }

    fn read_rtsp_response(reader: &mut BufReader<TcpStream>) -> (u16, String, String) {
        // Transparently skip any interleaved `$` RTP/RTCP frames ahead of an RTSP response.
        loop {
            let buf = reader.fill_buf().unwrap();
            if buf.first() == Some(&b'$') {
                let mut hdr = [0u8; 4];
                reader.read_exact(&mut hdr).unwrap();
                let len = usize::from(u16::from_be_bytes([hdr[2], hdr[3]]));
                let mut skip = vec![0u8; len];
                reader.read_exact(&mut skip).unwrap();
                continue;
            }
            break;
        }

        let mut status_line = String::new();
        reader.read_line(&mut status_line).unwrap();
        let code: u16 = status_line
            .split_whitespace()
            .nth(1)
            .expect("status code")
            .parse()
            .unwrap();

        let mut headers = String::new();
        let mut content_len = 0usize;
        let mut line = String::new();
        loop {
            line.clear();
            reader.read_line(&mut line).unwrap();
            if line.trim().is_empty() {
                break;
            }
            if let Some((k, v)) = line.split_once(':')
                && k.trim().eq_ignore_ascii_case("content-length")
            {
                content_len = v.trim().parse().unwrap();
            }
            headers.push_str(&line);
        }

        let mut body = vec![0u8; content_len];
        if content_len > 0 {
            reader.read_exact(&mut body).unwrap();
        }
        (code, headers, String::from_utf8(body).unwrap())
    }

    fn read_interleaved_rtp(reader: &mut BufReader<TcpStream>) -> (u8, Vec<u8>) {
        let mut hdr = [0u8; 4];
        reader.read_exact(&mut hdr).unwrap();
        assert_eq!(hdr[0], b'$', "expected RFC 2326 interleaved '$' framing");
        let ch = hdr[1];
        let len = usize::from(u16::from_be_bytes([hdr[2], hdr[3]]));
        let mut pkt = vec![0u8; len];
        reader.read_exact(&mut pkt).unwrap();
        (ch, pkt)
    }

    fn extract_session(headers: &str) -> String {
        for line in headers.lines() {
            if let Some((k, v)) = line.split_once(':')
                && k.trim().eq_ignore_ascii_case("session")
            {
                return v.trim().split(';').next().unwrap().to_owned();
            }
        }
        panic!("missing Session header in {headers:?}");
    }

    fn send_cmd(stream: &mut TcpStream, cmd: &str) {
        stream.write_all(cmd.as_bytes()).unwrap();
        stream.flush().unwrap();
    }

    fn connect_client(addr: SocketAddr) -> (TcpStream, BufReader<TcpStream>) {
        let s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        s.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
        let r = BufReader::new(s.try_clone().unwrap());
        (s, r)
    }

    #[test]
    fn full_rtsp_tcp_session_main_h265_and_sub_h264_with_basic_auth() {
        let shutdown = Arc::new(AtomicBool::new(false));
        let main_plays = Arc::new(AtomicUsize::new(0));
        let sub_plays = Arc::new(AtomicUsize::new(0));

        let config = RtspConfig {
            bind_addr: "127.0.0.1:0".to_owned(),
            auth: Some(BasicAuth::new("admin", "secret")),
            max_clients: 8,
            client_queue_capacity: 16,
            mtu: 500,
        };

        let mut builder = RtspServer::builder(config);
        let mp = Arc::clone(&main_plays);
        let main_track = builder.add_track(
            "/main",
            Codec::H265,
            Some(Arc::new(move || {
                mp.fetch_add(1, Ordering::SeqCst);
            })),
        );
        let sp = Arc::clone(&sub_plays);
        let sub_track = builder.add_track(
            "sub",
            Codec::H264,
            Some(Arc::new(move || {
                sp.fetch_add(1, Ordering::SeqCst);
            })),
        );

        main_track.push_annexb_bytes(0, &make_hevc_keyframe(64));
        sub_track.push_annexb_bytes(0, &make_h264_keyframe(64));
        assert!(main_track.has_parameter_sets());
        assert!(sub_track.has_parameter_sets());

        let server = builder
            .bind(Arc::clone(&shutdown))
            .unwrap()
            .spawn()
            .unwrap();
        let addr = server.local_addr();
        let auth_hdr = "Authorization: Basic YWRtaW46c2VjcmV0\r\n";

        // --- Test /main (H.265) ---
        {
            let (mut tx, mut rx) = connect_client(addr);

            send_cmd(
                &mut tx,
                &format!("OPTIONS rtsp://{addr}/main RTSP/1.0\r\nCSeq: 1\r\n\r\n"),
            );
            let (code, hdrs, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert!(hdrs.contains("DESCRIBE"));

            send_cmd(
                &mut tx,
                &format!("DESCRIBE rtsp://{addr}/main RTSP/1.0\r\nCSeq: 2\r\n\r\n"),
            );
            let (code, hdrs, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 401);
            assert!(hdrs.contains("WWW-Authenticate: Basic realm=\"argus-rl\""));

            send_cmd(
                &mut tx,
                &format!("DESCRIBE rtsp://{addr}/main RTSP/1.0\r\nCSeq: 3\r\n{auth_hdr}\r\n"),
            );
            let (code, _, sdp) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert!(sdp.contains("H265/90000"));
            assert!(sdp.contains("sprop-vps="));
            assert!(sdp.contains("sprop-sps="));
            assert!(sdp.contains("sprop-pps="));

            send_cmd(
                &mut tx,
                &format!(
                    "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 4\r\n{auth_hdr}Transport: RTP/AVP;unicast;client_port=5000-5001\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 461);

            send_cmd(
                &mut tx,
                &format!(
                    "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 5\r\n{auth_hdr}Transport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
                ),
            );
            let (code, hdrs, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert!(hdrs.contains("interleaved=0-1"));
            let session = extract_session(&hdrs);

            send_cmd(
                &mut tx,
                &format!(
                    "PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 6\r\n{auth_hdr}Session: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert_eq!(main_plays.load(Ordering::SeqCst), 1);

            let kf = make_hevc_keyframe(1200);
            main_track.push_annexb_bytes(40_000, &kf);

            let mut packets = Vec::new();
            loop {
                let (ch, pkt) = read_interleaved_rtp(&mut rx);
                assert_eq!(ch, 0);
                let marker = (pkt[1] & 0x80) != 0;
                let rtp_ts = u32::from_be_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
                assert_eq!(rtp_ts, 3_600);
                packets.push(pkt);
                if marker {
                    break;
                }
            }
            assert!(packets.len() >= 6, "got {} packets", packets.len());

            send_cmd(
                &mut tx,
                &format!(
                    "GET_PARAMETER rtsp://{addr}/main RTSP/1.0\r\nCSeq: 7\r\n{auth_hdr}Session: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);

            send_cmd(
                &mut tx,
                &format!(
                    "TEARDOWN rtsp://{addr}/main RTSP/1.0\r\nCSeq: 8\r\n{auth_hdr}Session: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
        }

        // --- Test /sub (H.264) ---
        {
            let (mut tx, mut rx) = connect_client(addr);

            send_cmd(
                &mut tx,
                &format!("DESCRIBE rtsp://{addr}/sub RTSP/1.0\r\nCSeq: 1\r\n{auth_hdr}\r\n"),
            );
            let (code, _, sdp) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert!(sdp.contains("H264/90000"));
            assert!(sdp.contains("sprop-parameter-sets="));

            send_cmd(
                &mut tx,
                &format!(
                    "SETUP rtsp://{addr}/sub/trackID=0 RTSP/1.0\r\nCSeq: 2\r\n{auth_hdr}Transport: RTP/AVP/TCP;unicast;interleaved=2-3\r\n\r\n"
                ),
            );
            let (code, hdrs, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            let session = extract_session(&hdrs);

            send_cmd(
                &mut tx,
                &format!(
                    "PLAY rtsp://{addr}/sub RTSP/1.0\r\nCSeq: 3\r\n{auth_hdr}Session: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert_eq!(sub_plays.load(Ordering::SeqCst), 1);

            let mut idr_only = vec![0, 0, 0, 1, 0x65];
            idr_only.extend((0..900).map(|i| (i & 0xff) as u8));
            sub_track.push_annexb_bytes(1_000_000, &idr_only);

            let mut packets = Vec::new();
            loop {
                let (ch, pkt) = read_interleaved_rtp(&mut rx);
                assert_eq!(ch, 2);
                let marker = (pkt[1] & 0x80) != 0;
                packets.push(pkt);
                if marker {
                    break;
                }
            }
            assert_eq!(packets[0][12] & 0x1f, 7);
            assert_eq!(packets[1][12] & 0x1f, 8);
            assert_eq!(packets[2][12] & 0x1f, 28);

            send_cmd(
                &mut tx,
                &format!(
                    "TEARDOWN rtsp://{addr}/sub RTSP/1.0\r\nCSeq: 4\r\n{auth_hdr}Session: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
        }

        assert!(server.metrics().packets_sent() >= 9);
        assert!(server.metrics().bytes_sent() > 0);
        server.shutdown_and_join();
        assert_eq!(main_track.active_clients(), 0);
        assert_eq!(sub_track.active_clients(), 0);
    }

    #[test]
    fn dual_track_video_and_aac_audio_plus_video_only_client() {
        let shutdown = Arc::new(AtomicBool::new(false));
        let config = RtspConfig {
            bind_addr: "127.0.0.1:0".to_owned(),
            auth: None,
            max_clients: 8,
            client_queue_capacity: 16,
            mtu: 1400,
        };

        let mut builder = RtspServer::builder(config);
        let (video_track, audio_track) =
            builder.add_track_with_audio("/main", Codec::H265, None, AudioCodec::aac_lc_16k_mono());
        video_track.push_annexb_bytes(0, &make_hevc_keyframe(64));

        let server = builder
            .bind(Arc::clone(&shutdown))
            .unwrap()
            .spawn()
            .unwrap();
        let addr = server.local_addr();

        // --- Client 1: full dual-track SETUP trackID=0 (0-1) + SETUP trackID=1 (2-3) ---
        {
            let (mut tx, mut rx) = connect_client(addr);

            send_cmd(
                &mut tx,
                &format!("OPTIONS rtsp://{addr}/main RTSP/1.0\r\nCSeq: 1\r\n\r\n"),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);

            send_cmd(
                &mut tx,
                &format!("DESCRIBE rtsp://{addr}/main RTSP/1.0\r\nCSeq: 2\r\n\r\n"),
            );
            let (code, _, sdp) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert!(sdp.contains("m=video 0 RTP/AVP 96\r\n"));
            assert!(sdp.contains("a=control:trackID=0\r\n"));
            assert!(sdp.contains("m=audio 0 RTP/AVP 97\r\n"));
            assert!(sdp.contains("a=rtpmap:97 mpeg4-generic/16000/1\r\n"));
            assert!(sdp.contains("config=1408\r\n"));
            assert!(sdp.contains("a=control:trackID=1\r\n"));

            // SETUP video trackID=0 -> interleaved=0-1
            send_cmd(
                &mut tx,
                &format!(
                    "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 3\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
                ),
            );
            let (code, hdrs, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            let session = extract_session(&hdrs);

            // SETUP audio trackID=1 on SAME session -> interleaved=2-3
            send_cmd(
                &mut tx,
                &format!(
                    "SETUP rtsp://{addr}/main/trackID=1 RTSP/1.0\r\nCSeq: 4\r\nSession: {session}\r\nTransport: RTP/AVP/TCP;unicast;interleaved=2-3\r\n\r\n"
                ),
            );
            let (code, hdrs2, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert_eq!(extract_session(&hdrs2), session);
            assert!(hdrs2.contains("interleaved=2-3"));

            // PLAY
            send_cmd(
                &mut tx,
                &format!(
                    "PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 5\r\nSession: {session}\r\n\r\n"
                ),
            );
            let (code, hdrs3, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert!(hdrs3.contains("trackID=0"));
            assert!(hdrs3.contains("trackID=1"));
            assert_eq!(video_track.active_clients(), 1);
            assert_eq!(audio_track.active_clients(), 1);

            // Push one H.265 keyframe AND one ADTS-wrapped 16 kHz AAC frame
            let raw_au = [0x21u8, 0x10, 0x04, 0x60, 0x8c, 0x1c, 0x55, 0x66];
            let adts = make_adts_aac_frame(&raw_au);
            video_track.push_annexb_bytes(40_000, &make_hevc_keyframe(128));
            audio_track.push_aac_frame(64_000, &adts);

            let mut saw_video = false;
            let mut saw_audio = false;
            let mut saw_video_sr = false;
            let mut saw_audio_sr = false;
            for _ in 0..16 {
                let (ch, pkt) = read_interleaved_rtp(&mut rx);
                if ch == 0 {
                    assert_eq!(pkt[1] & 0x7f, RTP_PAYLOAD_TYPE);
                    saw_video = true;
                } else if ch == 1 {
                    assert_eq!(pkt[0], 0x80);
                    assert_eq!(pkt[1], RTCP_PT_SR);
                    saw_video_sr = true;
                } else if ch == 2 {
                    assert_eq!(pkt[1], 0x80 | RTP_AUDIO_PAYLOAD_TYPE); // M=1, PT=97
                    let ts = u32::from_be_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
                    assert_eq!(ts, 1_024); // 64,000 us * 16 kHz
                    assert_eq!(&pkt[12..14], &[0x00, 0x10]); // AU-headers-length=16
                    let au_hdr = u16::from_be_bytes([pkt[14], pkt[15]]);
                    assert_eq!(au_hdr, ((raw_au.len() as u16) << 3) & 0xfff8);
                    assert_eq!(&pkt[16..], &raw_au);
                    saw_audio = true;
                } else if ch == 3 {
                    assert_eq!(pkt[0], 0x80);
                    assert_eq!(pkt[1], RTCP_PT_SR);
                    saw_audio_sr = true;
                } else {
                    panic!("unexpected interleaved channel {ch}");
                }
                if saw_video && saw_audio && saw_video_sr && saw_audio_sr {
                    break;
                }
            }
            assert!(saw_video, "missing interleaved video on $0");
            assert!(saw_audio, "missing interleaved AAC audio on $2");
            assert!(saw_video_sr, "missing video RTCP SR on $1");
            assert!(saw_audio_sr, "missing audio RTCP SR on $3");

            send_cmd(
                &mut tx,
                &format!(
                    "TEARDOWN rtsp://{addr}/main RTSP/1.0\r\nCSeq: 6\r\nSession: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
        }

        // --- Client 2: video-only client skipping trackID=1 (like go2rtc `?video`) ---
        {
            let (mut tx, mut rx) = connect_client(addr);

            send_cmd(
                &mut tx,
                &format!(
                    "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 1\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
                ),
            );
            let (code, hdrs, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            let session = extract_session(&hdrs);

            send_cmd(
                &mut tx,
                &format!(
                    "PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 2\r\nSession: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
            assert_eq!(video_track.active_clients(), 1);
            assert_eq!(audio_track.active_clients(), 0);

            // Push BOTH audio and video -> client must ONLY receive video ($0)
            audio_track.push_aac_frame(128_000, &[0x21, 0x10, 0x04, 0x60]);
            video_track.push_annexb_bytes(80_000, &make_hevc_keyframe(64));

            loop {
                let (ch, pkt) = read_interleaved_rtp(&mut rx);
                assert_eq!(ch, 0, "video-only client must not receive audio packets");
                if (pkt[1] & 0x80) != 0 {
                    break;
                }
            }

            send_cmd(
                &mut tx,
                &format!(
                    "TEARDOWN rtsp://{addr}/main RTSP/1.0\r\nCSeq: 3\r\nSession: {session}\r\n\r\n"
                ),
            );
            let (code, _, _) = read_rtsp_response(&mut rx);
            assert_eq!(code, 200);
        }

        server.shutdown_and_join();
        assert_eq!(video_track.active_clients(), 0);
        assert_eq!(audio_track.active_clients(), 0);
    }

    #[test]
    fn slow_client_drops_frames_without_blocking_producer() {
        let shutdown = Arc::new(AtomicBool::new(false));
        let config = RtspConfig {
            bind_addr: "127.0.0.1:0".to_owned(),
            auth: None,
            max_clients: 4,
            client_queue_capacity: 2,
            mtu: 1400,
        };
        let mut builder = RtspServer::builder(config);
        let track = builder.add_track("main", Codec::H265, None);
        let server = builder
            .bind(Arc::clone(&shutdown))
            .unwrap()
            .spawn()
            .unwrap();
        let addr = server.local_addr();

        let (mut tx, mut rx) = connect_client(addr);
        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 1\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
            ),
        );
        let (code, hdrs, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);
        let session = extract_session(&hdrs);

        send_cmd(
            &mut tx,
            &format!("PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 2\r\nSession: {session}\r\n\r\n"),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        let kf = make_hevc_keyframe(64 * 1024);
        let pf = make_hevc_pframe(64 * 1024);
        let t0 = Instant::now();
        track.push_annexb_bytes(0, &kf);
        for i in 1..400u64 {
            track.push_annexb_bytes(i * 40_000, &pf);
            if track.dropped_frames() >= 10 {
                break;
            }
        }
        let push_elapsed = t0.elapsed();
        assert!(
            push_elapsed < Duration::from_secs(1),
            "producer blocked on slow client: {push_elapsed:?}"
        );
        assert!(
            track.dropped_frames() > 0 && server.metrics().dropped_frames() > 0,
            "expected slow-client frame drops"
        );

        drop(tx);
        drop(rx);
        server.shutdown_and_join();
    }

    #[test]
    fn enforces_rtcp_channel_disjointness_play_uri_post_play_501_and_single_track_teardown() {
        let shutdown = Arc::new(AtomicBool::new(false));
        let config = RtspConfig {
            bind_addr: "127.0.0.1:0".to_owned(),
            auth: None,
            max_clients: 4,
            client_queue_capacity: 16,
            mtu: 1400,
        };
        let mut builder = RtspServer::builder(config);
        let (video_track, audio_track) =
            builder.add_track_with_audio("main", Codec::H265, None, AudioCodec::aac_lc_16k_mono());
        let _sub_track = builder.add_track("sub", Codec::H264, None);
        let server = builder
            .bind(Arc::clone(&shutdown))
            .unwrap()
            .spawn()
            .unwrap();
        let addr = server.local_addr();

        let (mut tx, mut rx) = connect_client(addr);

        // SETUP video on channels 0-1
        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 1\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
            ),
        );
        let (code, hdrs, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);
        let session = extract_session(&hdrs);

        // M4: SETUP audio colliding with video's RTCP channel (1-2 overlaps 1!) -> 461
        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=1 RTSP/1.0\r\nCSeq: 2\r\nSession: {session}\r\nTransport: RTP/AVP/TCP;unicast;interleaved=1-2\r\n\r\n"
            ),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 461);

        // M4: SETUP audio with identical RTP/RTCP channels (2-2) -> 461
        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=1 RTSP/1.0\r\nCSeq: 3\r\nSession: {session}\r\nTransport: RTP/AVP/TCP;unicast;interleaved=2-2\r\n\r\n"
            ),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 461);

        // SETUP audio cleanly on disjoint channels 2-3 -> 200
        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=1 RTSP/1.0\r\nCSeq: 4\r\nSession: {session}\r\nTransport: RTP/AVP/TCP;unicast;interleaved=2-3\r\n\r\n"
            ),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        // M5: PLAY targeting wrong stream URI (`/sub`) -> 404
        send_cmd(
            &mut tx,
            &format!("PLAY rtsp://{addr}/sub RTSP/1.0\r\nCSeq: 5\r\nSession: {session}\r\n\r\n"),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 404);

        // M5: PLAY with wrong Session ID -> 454
        send_cmd(
            &mut tx,
            &format!("PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 6\r\nSession: DEADBEEF\r\n\r\n"),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 454);

        // Valid PLAY on `/main` -> 200
        send_cmd(
            &mut tx,
            &format!("PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 7\r\nSession: {session}\r\n\r\n"),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        // M5: Post-PLAY unimplemented method (PAUSE) -> 501 Not Implemented (not 200!)
        send_cmd(
            &mut tx,
            &format!("PAUSE rtsp://{addr}/main RTSP/1.0\r\nCSeq: 8\r\nSession: {session}\r\n\r\n"),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 501);

        // M5: Single-track TEARDOWN on audio (`trackID=1`) -> 200 while video stays alive!
        send_cmd(
            &mut tx,
            &format!(
                "TEARDOWN rtsp://{addr}/main/trackID=1 RTSP/1.0\r\nCSeq: 9\r\nSession: {session}\r\n\r\n"
            ),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        // Push both audio and video; only video (channel 0, 4 NALs: VPS/SPS/PPS/IDR) should arrive.
        audio_track.push_aac_frame(64_000, &[0xde, 0x04, 0x00, 0x20]);
        video_track.push_annexb_bytes(40_000, &make_hevc_keyframe(120));
        for _ in 0..4 {
            let (ch, _pkt) = read_interleaved_rtp(&mut rx);
            assert_eq!(ch, 0, "expected video packet after audio-only teardown");
        }

        // Final TEARDOWN on remaining video (`trackID=0`) -> 200 and closes session cleanly.
        send_cmd(
            &mut tx,
            &format!(
                "TEARDOWN rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 10\r\nSession: {session}\r\n\r\n"
            ),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        drop(tx);
        drop(rx);
        server.shutdown_and_join();
    }

    fn extract_header<'a>(headers: &'a str, name: &str) -> Option<&'a str> {
        for line in headers.lines() {
            if let Some((k, v)) = line.split_once(':')
                && k.trim().eq_ignore_ascii_case(name)
            {
                return Some(v.trim());
            }
        }
        None
    }

    fn extract_ssrc(transport_hdr: &str) -> u32 {
        for part in transport_hdr.split(';') {
            if let Some((k, v)) = part.trim().split_once('=')
                && k.trim().eq_ignore_ascii_case("ssrc")
            {
                return u32::from_str_radix(v.trim(), 16).expect("hex ssrc");
            }
        }
        panic!("missing ssrc in Transport header: {transport_hdr}");
    }

    fn parse_compound_rtcp_sr(pkt: &[u8]) -> (u32, u32, u32, u32, u32, u32) {
        assert_eq!(pkt.len(), rtcp::RTCP_COMPOUND_SR_BYTES);
        // SR header
        assert_eq!(pkt[0], 0x80);
        assert_eq!(pkt[1], RTCP_PT_SR);
        assert_eq!(u16::from_be_bytes([pkt[2], pkt[3]]), 6);
        let ssrc = u32::from_be_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
        let ntp_sec = u32::from_be_bytes([pkt[8], pkt[9], pkt[10], pkt[11]]);
        let ntp_frac = u32::from_be_bytes([pkt[12], pkt[13], pkt[14], pkt[15]]);
        let rtp_ts = u32::from_be_bytes([pkt[16], pkt[17], pkt[18], pkt[19]]);
        let pkt_cnt = u32::from_be_bytes([pkt[20], pkt[21], pkt[22], pkt[23]]);
        let oct_cnt = u32::from_be_bytes([pkt[24], pkt[25], pkt[26], pkt[27]]);
        // SDES CNAME header
        assert_eq!(pkt[28], 0x81);
        assert_eq!(pkt[29], RTCP_PT_SDES);
        assert_eq!(u16::from_be_bytes([pkt[30], pkt[31]]), 4);
        assert_eq!(
            u32::from_be_bytes([pkt[32], pkt[33], pkt[34], pkt[35]]),
            ssrc
        );
        assert_eq!(pkt[36], rtcp::RTCP_SDES_CNAME);
        assert_eq!(pkt[37], rtcp::RTCP_CNAME.len() as u8);
        assert_eq!(&pkt[38..46], rtcp::RTCP_CNAME);
        assert_eq!(pkt[46], rtcp::RTCP_SDES_END);
        (ssrc, ntp_sec, ntp_frac, rtp_ts, pkt_cnt, oct_cnt)
    }

    #[test]
    fn rtcp_sender_reports_on_idr_and_interval_plus_synced_play_rtp_info() {
        let shutdown = Arc::new(AtomicBool::new(false));
        let config = RtspConfig {
            bind_addr: "127.0.0.1:0".to_owned(),
            auth: None,
            max_clients: 4,
            client_queue_capacity: 16,
            mtu: 1400,
        };
        let mut builder =
            RtspServer::builder(config).with_rtcp_sr_interval(Duration::from_millis(40));
        let (video_track, audio_track) =
            builder.add_track_with_audio("/main", Codec::H265, None, AudioCodec::aac_lc_16k_mono());

        // Pre-seed video @ 1.0 s and audio @ 1.5 s so PLAY RTP-Info must unify on ref_us = 1.5 s.
        video_track.push_annexb_bytes(1_000_000, &make_hevc_keyframe(64));
        audio_track.push_aac_frame(1_500_000, &[0x21, 0x10, 0x04, 0x60]);

        let server = builder
            .bind(Arc::clone(&shutdown))
            .unwrap()
            .spawn()
            .unwrap();
        let addr = server.local_addr();

        let (mut tx, mut rx) = connect_client(addr);

        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=0 RTSP/1.0\r\nCSeq: 1\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
            ),
        );
        let (code, hdrs0, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);
        let session = extract_session(&hdrs0);
        let v_ssrc = extract_ssrc(extract_header(&hdrs0, "transport").unwrap());

        send_cmd(
            &mut tx,
            &format!(
                "SETUP rtsp://{addr}/main/trackID=1 RTSP/1.0\r\nCSeq: 2\r\nSession: {session}\r\nTransport: RTP/AVP/TCP;unicast;interleaved=2-3\r\n\r\n"
            ),
        );
        let (code, hdrs1, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);
        let a_ssrc = extract_ssrc(extract_header(&hdrs1, "transport").unwrap());

        send_cmd(
            &mut tx,
            &format!("PLAY rtsp://{addr}/main RTSP/1.0\r\nCSeq: 3\r\nSession: {session}\r\n\r\n"),
        );
        let (code, play_hdrs, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        // Verify RFC 2326 PLAY RTP-Info has zero A/V skew (both at ref_us = 1_500_000 us).
        let rtp_info = extract_header(&play_hdrs, "rtp-info").expect("missing RTP-Info");
        let expected_rtp_info = format!(
            "url=rtsp://{addr}/main/trackID=0;seq=1;rtptime=135000,url=rtsp://{addr}/main/trackID=1;seq=1;rtptime=24000"
        );
        assert_eq!(rtp_info, expected_rtp_info);

        // Push IDR #1 @ 1_500_000 us -> expect video RTP ($0, first seq=1) then Video RTCP SR ($1).
        video_track.push_annexb_bytes(1_500_000, &make_hevc_keyframe(100));
        let mut v_pkts = 0u32;
        let mut v_octets = 0u32;
        let mut v_first_seq = None;
        loop {
            let (ch, pkt) = read_interleaved_rtp(&mut rx);
            assert_eq!(ch, 0);
            let seq = u16::from_be_bytes([pkt[2], pkt[3]]);
            if v_first_seq.is_none() {
                v_first_seq = Some(seq);
            }
            v_pkts += 1;
            v_octets += (pkt.len() - rtp::RTP_HEADER_LEN) as u32;
            if (pkt[1] & 0x80) != 0 {
                break;
            }
        }
        assert_eq!(v_first_seq, Some(1));

        let (ch, sr_v1) = read_interleaved_rtp(&mut rx);
        assert_eq!(
            ch, 1,
            "expected video RTCP SR on channel 1 immediately after IDR"
        );
        let (s_v1, ntp_v1_s, ntp_v1_f, rtp_v1, pc_v1, oc_v1) = parse_compound_rtcp_sr(&sr_v1);
        assert_eq!(s_v1, v_ssrc);
        assert_eq!(rtp_v1, 135_000);
        assert_eq!(pc_v1, v_pkts);
        assert_eq!(oc_v1, v_octets);

        // Push Audio #1 @ 1_750_000 us (+250 ms after IDR #1) -> expect audio RTP ($2, seq=1) then Audio SR ($3).
        let raw_au = [0x21u8, 0x10, 0x04, 0x60, 0xaa, 0xbb, 0xcc, 0xdd];
        audio_track.push_aac_frame(1_750_000, &raw_au);
        let (ch, a_rtp1) = read_interleaved_rtp(&mut rx);
        assert_eq!(ch, 2);
        assert_eq!(u16::from_be_bytes([a_rtp1[2], a_rtp1[3]]), 1);
        let a_payload_len = (a_rtp1.len() - rtp::RTP_HEADER_LEN) as u32;
        assert_eq!(
            a_payload_len,
            (rtp::RFC3640_SINGLE_AU_HEADER_LEN + raw_au.len()) as u32
        );

        let (ch, sr_a1) = read_interleaved_rtp(&mut rx);
        assert_eq!(ch, 3, "expected initial audio RTCP SR on channel 3");
        let (s_a1, ntp_a1_s, ntp_a1_f, rtp_a1, pc_a1, oc_a1) = parse_compound_rtcp_sr(&sr_a1);
        assert_eq!(s_a1, a_ssrc);
        assert_eq!(rtp_a1, 28_000); // 1.75 s * 16 kHz
        assert_eq!(pc_a1, 1);
        assert_eq!(oc_a1, a_payload_len);

        // Exact A/V NTP correspondence: (ntp_a1 - ntp_v1) == +0.250 s == 0x4000_0000 in 64-bit NTP!
        let ntp_v1_u64 = (u64::from(ntp_v1_s) << 32) | u64::from(ntp_v1_f);
        let ntp_a1_u64 = (u64::from(ntp_a1_s) << 32) | u64::from(ntp_a1_f);
        let ntp_delta = ntp_a1_u64.wrapping_sub(ntp_v1_u64);
        assert!(
            ntp_delta.abs_diff(0x4000_0000) <= 1,
            "expected exact +0.25 s NTP delta between video & audio SR, got {ntp_delta:#x}"
        );

        // Immediate P-frame within 40 ms interval must NOT emit a redundant SR;
        // sleeping past the 40 ms interval + pushing another P-frame MUST emit a periodic SR!
        video_track.push_annexb_bytes(1_540_000, &make_hevc_pframe(60));
        let (ch, p1) = read_interleaved_rtp(&mut rx);
        assert_eq!(ch, 0);
        v_pkts += 1;
        v_octets += (p1.len() - rtp::RTP_HEADER_LEN) as u32;

        std::thread::sleep(Duration::from_millis(55));

        video_track.push_annexb_bytes(2_000_000, &make_hevc_pframe(80));
        let (ch, p2) = read_interleaved_rtp(&mut rx);
        assert_eq!(ch, 0);
        v_pkts += 1;
        v_octets += (p2.len() - rtp::RTP_HEADER_LEN) as u32;

        let (ch, sr_v2) = read_interleaved_rtp(&mut rx);
        assert_eq!(
            ch, 1,
            "expected periodic video RTCP SR on channel 1 after interval"
        );
        let (s_v2, _, _, rtp_v2, pc_v2, oc_v2) = parse_compound_rtcp_sr(&sr_v2);
        assert_eq!(s_v2, v_ssrc);
        assert_eq!(rtp_v2, 180_000);
        assert_eq!(pc_v2, v_pkts);
        assert_eq!(oc_v2, v_octets);

        // Periodic audio SR after interval
        audio_track.push_aac_frame(2_064_000, &raw_au);
        let (ch, _a_rtp2) = read_interleaved_rtp(&mut rx);
        assert_eq!(ch, 2);
        let (ch, sr_a2) = read_interleaved_rtp(&mut rx);
        assert_eq!(
            ch, 3,
            "expected periodic audio RTCP SR on channel 3 after interval"
        );
        let (s_a2, _, _, rtp_a2, pc_a2, oc_a2) = parse_compound_rtcp_sr(&sr_a2);
        assert_eq!(s_a2, a_ssrc);
        assert_eq!(rtp_a2, 33_024); // 2.064 s * 16 kHz
        assert_eq!(pc_a2, 2);
        assert_eq!(oc_a2, 2 * a_payload_len);

        assert!(server.metrics().rtcp_sr_sent() >= 4);

        send_cmd(
            &mut tx,
            &format!(
                "TEARDOWN rtsp://{addr}/main RTSP/1.0\r\nCSeq: 4\r\nSession: {session}\r\n\r\n"
            ),
        );
        let (code, _, _) = read_rtsp_response(&mut rx);
        assert_eq!(code, 200);

        drop(tx);
        drop(rx);
        server.shutdown_and_join();
    }
}
