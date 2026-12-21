use std::io::ErrorKind;
use std::net::{IpAddr, SocketAddr, UdpSocket};
use std::sync::atomic::Ordering;
use std::sync::mpsc::TryRecvError;
use std::sync::{Arc, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

use str0m::change::SdpOffer;
use str0m::config::DtlsCert;
use str0m::crypto::from_feature_flags;
use str0m::format::Codec;
use str0m::media::{Direction, Frequency, MediaKind, MediaTime, Mid, Pt};
use str0m::net::{Protocol, Receive};
use str0m::{Candidate, Event, IceConnectionState, Input, Output, Rtc, RtcConfig};

use crate::hub::{CameraHub, Subscription};

const POLL_SLICE: Duration = Duration::from_millis(15);
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(20);

static SHARED_DTLS_CERT: OnceLock<Option<DtlsCert>> = OnceLock::new();

/// Lazily generate and cache one self-signed DTLS certificate per daemon process.
/// Avoids multi-second first-connection stalls and per-viewer keygen CPU spikes on ARMv7.
pub fn shared_dtls_cert() -> Option<DtlsCert> {
    SHARED_DTLS_CERT
        .get_or_init(|| from_feature_flags().dtls_provider.generate_certificate())
        .clone()
}

pub struct SessionCreated {
    pub id: u64,
    pub answer_sdp: String,
}

fn build_server_rtc(now: Instant) -> Rtc {
    let mut cfg = RtcConfig::new().clear_codecs().set_ice_lite(true);
    if let Some(cert) = shared_dtls_cert() {
        cfg = cfg.set_dtls_cert(cert);
    }
    // Prioritize H.264 Main Profile Level 3.1 (4d001f, matching the K2 Plus UVC encoder)
    // and include Constrained Baseline / Baseline fallbacks. Audio codecs are intentionally
    // omitted so Mainsail's audio transceiver is rejected and pc.ontrack fires only for video.
    {
        let cc = cfg.codec_config();
        cc.add_h264(123.into(), Some(119.into()), true, 0x4d001f);
        cc.add_h264(108.into(), Some(109.into()), true, 0x42e01f);
        cc.add_h264(127.into(), Some(121.into()), true, 0x42001f);
        cc.add_h264(114.into(), Some(115.into()), true, 0x64001f);
    }
    cfg.build(now)
}

fn pick_h264_pt(rtc: &mut Rtc, mid: Mid) -> Option<Pt> {
    let writer = rtc.writer(mid)?;
    let mut fallback = None;
    for p in writer.payload_params() {
        if p.spec().codec != Codec::H264 {
            continue;
        }
        if p.spec().format.profile_level_id == Some(0x4d001f) {
            return Some(p.pt());
        }
        if fallback.is_none() {
            fallback = Some(p.pt());
        }
    }
    fallback
}

/// Accept a WHEP SDP offer, bind a dedicated UDP socket, advertise an ICE-lite host
/// candidate for `advertise_ip`, and spawn the per-viewer WebRTC I/O thread.
pub fn spawn_whep_session(
    offer_sdp: &str,
    advertise_ip: IpAddr,
    hub: Arc<CameraHub>,
) -> Result<SessionCreated, String> {
    let offer = SdpOffer::from_sdp_string(offer_sdp)
        .map_err(|e| format!("invalid SDP offer: {e}"))?;

    let socket = UdpSocket::bind(SocketAddr::new(
        match advertise_ip {
            IpAddr::V4(_) => IpAddr::V4(std::net::Ipv4Addr::UNSPECIFIED),
            IpAddr::V6(_) => IpAddr::V6(std::net::Ipv6Addr::UNSPECIFIED),
        },
        0,
    ))
    .map_err(|e| format!("failed to bind UDP socket: {e}"))?;
    let bound_port = socket
        .local_addr()
        .map_err(|e| format!("local_addr failed: {e}"))?
        .port();
    let local_cand_addr = SocketAddr::new(advertise_ip, bound_port);

    let now = Instant::now();
    let mut rtc = build_server_rtc(now);
    let cand = Candidate::host(local_cand_addr, Protocol::Udp)
        .map_err(|e| format!("candidate error: {e}"))?;
    rtc.add_local_candidate(cand);

    let answer = rtc
        .sdp_api()
        .accept_offer(offer)
        .map_err(|e| format!("accept_offer failed: {e}"))?;
    let answer_sdp = answer.to_sdp_string();

    if !answer_has_active_h264_video(&answer_sdp) {
        return Err("offer has no compatible H.264 video media".to_string());
    }

    let sub = hub.subscribe();
    let id = sub.id;

    thread::spawn(move || {
        eprintln!("k2cam: viewer #{id} started (udp :{bound_port})");
        run_session(rtc, socket, local_cand_addr, sub);
        eprintln!("k2cam: viewer #{id} closed");
    });

    Ok(SessionCreated { id, answer_sdp })
}

fn answer_has_active_h264_video(sdp: &str) -> bool {
    let mut in_active_video = false;
    for line in sdp.lines() {
        let line = line.trim_end_matches('\r');
        if let Some(rest) = line.strip_prefix("m=") {
            in_active_video = rest.starts_with("video ") && !rest.starts_with("video 0 ");
        } else if in_active_video && line.contains("H264/90000") {
            return true;
        }
    }
    false
}

fn run_session(
    mut rtc: Rtc,
    socket: UdpSocket,
    local_addr: SocketAddr,
    sub: Subscription,
) {
    let mut buf = vec![0u8; 2048];
    let started = Instant::now();
    let mut connected = false;
    let mut sent_keyframe = false;
    let mut video_mid: Option<Mid> = None;
    let mut video_pt: Option<Pt> = None;

    while rtc.is_alive() && !sub.cancel.load(Ordering::Relaxed) {
        if !connected && started.elapsed() >= HANDSHAKE_TIMEOUT {
            eprintln!("k2cam: viewer #{} handshake timed out", sub.id);
            return;
        }
        // 1. Drain all str0m outputs (single-mutation invariant).
        let timeout = loop {
            match rtc.poll_output() {
                Ok(Output::Timeout(t)) => break t,
                Ok(Output::Transmit(tx)) => {
                    let _ = socket.send_to(&tx.contents, tx.destination);
                }
                Ok(Output::Event(ev)) => match ev {
                    Event::Connected => {
                        connected = true;
                        if let Some(mid) = video_mid {
                            video_pt = pick_h264_pt(&mut rtc, mid);
                        }
                    }
                    Event::IceConnectionStateChange(IceConnectionState::Disconnected) => {
                        return;
                    }
                    Event::MediaAdded(m)
                        if m.kind == MediaKind::Video
                            && matches!(m.direction, Direction::SendOnly | Direction::SendRecv) =>
                    {
                        if video_mid.is_none() {
                            video_mid = Some(m.mid);
                            video_pt = pick_h264_pt(&mut rtc, m.mid);
                        }
                    }
                    _ => {}
                },
                Err(e) => {
                    eprintln!("k2cam: viewer #{} rtc error: {e}", sub.id);
                    return;
                }
            }
        };

        // 2. Push one pending H.264 frame if connected; drain poll_output on next loop turn.
        if connected {
            if let Some(mid) = video_mid {
                if video_pt.is_none() {
                    video_pt = pick_h264_pt(&mut rtc, mid);
                }
                if let Some(pt) = video_pt {
                    let mut wrote = false;
                    loop {
                        match sub.rx.try_recv() {
                            Ok(frame) => {
                                if !sent_keyframe && !frame.is_keyframe {
                                    continue;
                                }
                                if let Some(writer) = rtc.writer(mid) {
                                    let mt = MediaTime::new(frame.pts_90khz, Frequency::NINETY_KHZ);
                                    if writer.write(pt, frame.captured_at, mt, frame.data).is_ok() {
                                        sent_keyframe = true;
                                        wrote = true;
                                    }
                                }
                                break;
                            }
                            Err(TryRecvError::Empty) => break,
                            Err(TryRecvError::Disconnected) => return,
                        }
                    }
                    if wrote {
                        continue;
                    }
                }
            }
        } else {
            // Drain stale frames while handshake is still in progress so queue stays fresh.
            while sub.rx.try_recv().is_ok() {}
        }

        // 3. Wait for incoming UDP packets (STUN / DTLS / RTCP) or timeout.
        let now = Instant::now();
        let wait = timeout.saturating_duration_since(now).min(POLL_SLICE);
        if wait.is_zero() {
            if rtc.handle_input(Input::Timeout(Instant::now())).is_err() {
                return;
            }
            continue;
        }

        let _ = socket.set_read_timeout(Some(wait));
        let input = match socket.recv_from(&mut buf) {
            Ok((n, source)) => match (&buf[..n]).try_into() {
                Ok(contents) => Input::Receive(
                    Instant::now(),
                    Receive {
                        proto: Protocol::Udp,
                        source,
                        destination: local_addr,
                        contents,
                    },
                ),
                Err(_) => Input::Timeout(Instant::now()),
            },
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => {
                Input::Timeout(Instant::now())
            }
            Err(_) => return,
        };

        if rtc.handle_input(input).is_err() {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use str0m::crypto::from_feature_flags;
    use std::net::Ipv4Addr;

    #[test]
    fn mainsail_mediamtx_offer_negotiates_h264_msid_and_rejects_audio() {
        from_feature_flags().install_process_default();

        // Build a real client offer matching Mainsail's WebrtcMediaMTX.vue:
        // video: sendrecv + audio: sendrecv
        let mut client = RtcConfig::new().build(Instant::now());
        let client_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let client_addr = client_sock.local_addr().unwrap();
        client.add_local_candidate(Candidate::host(client_addr, Protocol::Udp).unwrap());

        let mut changes = client.sdp_api();
        changes.add_media(MediaKind::Video, Direction::SendRecv, None, None, None);
        changes.add_media(MediaKind::Audio, Direction::SendRecv, None, None, None);
        let (offer, pending) = changes.apply().unwrap();

        let hub = CameraHub::new(Config::default());
        let created = spawn_whep_session(
            &offer.to_sdp_string(),
            IpAddr::V4(Ipv4Addr::LOCALHOST),
            Arc::clone(&hub),
        )
        .unwrap();

        let sdp = &created.answer_sdp;
        assert!(sdp.contains("a=ice-lite"), "answer missing ice-lite:\n{sdp}");
        assert!(sdp.contains("H264/90000"), "answer missing H264:\n{sdp}");
        assert!(sdp.contains("4d001f"), "answer did not select Main Profile 4d001f:\n{sdp}");
        assert!(sdp.contains("a=msid:"), "answer missing a=msid (required by Mainsail):\n{sdp}");
        assert!(sdp.contains("m=audio 0 "), "audio m-line should be rejected (port 0):\n{sdp}");

        // Verify the client accepts our SDP answer cleanly!
        let answer = str0m::change::SdpAnswer::from_sdp_string(sdp).unwrap();
        client.sdp_api().accept_answer(pending, answer).unwrap();

        hub.shutdown();
    }

    #[test]
    fn loopback_webrtc_delivers_h264_keyframe_over_dtls_srtp() {
        from_feature_flags().install_process_default();

        let mut client = RtcConfig::new().build(Instant::now());
        let client_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let client_addr = client_sock.local_addr().unwrap();
        client.add_local_candidate(Candidate::host(client_addr, Protocol::Udp).unwrap());

        let mut changes = client.sdp_api();
        changes.add_media(MediaKind::Video, Direction::RecvOnly, None, None, None);
        let (offer, pending) = changes.apply().unwrap();

        let hub = CameraHub::new(Config::default());
        let created = spawn_whep_session(
            &offer.to_sdp_string(),
            IpAddr::V4(Ipv4Addr::LOCALHOST),
            Arc::clone(&hub),
        )
        .unwrap();

        let answer = str0m::change::SdpAnswer::from_sdp_string(&created.answer_sdp).unwrap();
        client.sdp_api().accept_answer(pending, answer).unwrap();

        // Feed synthetic K2 Plus H.264 SPS+PPS+IDR keyframes from a background thread
        let hub_feed = Arc::clone(&hub);
        let feed_stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let feed_stop_bg = Arc::clone(&feed_stop);
        let feeder = thread::spawn(move || {
            let mut au = Vec::new();
            au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x67, 0x4d, 0x00, 0x1f, 0x8d, 0x8d, 0x40, 0x28]);
            au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x68, 0xee, 0x38, 0x80]);
            au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x80, 0x00, 0x30, 0xde, 0xad, 0xbe, 0xef]);
            let data: Arc<[u8]> = Arc::from(au);
            let mut pts = 0u64;
            while !feed_stop_bg.load(Ordering::Relaxed) {
                hub_feed.broadcast(crate::hub::Frame {
                    data: Arc::clone(&data),
                    captured_at: Instant::now(),
                    pts_90khz: pts,
                    is_keyframe: true,
                });
                pts += 6000; // 15 fps @ 90 kHz
                thread::sleep(Duration::from_millis(50));
            }
        });

        let mut buf = vec![0u8; 2048];
        let mut received_media = false;
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline && !received_media {
            let timeout = loop {
                match client.poll_output().unwrap() {
                    Output::Timeout(t) => break t,
                    Output::Transmit(tx) => {
                        let _ = client_sock.send_to(&tx.contents, tx.destination);
                    }
                    Output::Event(Event::MediaData(md)) => {
                        if !md.data.is_empty() {
                            received_media = true;
                        }
                    }
                    Output::Event(_) => {}
                }
            };
            if received_media {
                break;
            }
            let wait = timeout
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(20));
            if wait.is_zero() {
                client.handle_input(Input::Timeout(Instant::now())).unwrap();
                continue;
            }
            let _ = client_sock.set_read_timeout(Some(wait));
            let input = match client_sock.recv_from(&mut buf) {
                Ok((n, source)) => Input::Receive(
                    Instant::now(),
                    Receive {
                        proto: Protocol::Udp,
                        source,
                        destination: client_addr,
                        contents: (&buf[..n]).try_into().unwrap(),
                    },
                ),
                Err(_) => Input::Timeout(Instant::now()),
            };
            client.handle_input(input).unwrap();
        }

        feed_stop.store(true, Ordering::SeqCst);
        hub.shutdown();
        let _ = feeder.join();
        assert!(received_media, "client did not receive encrypted H.264 WebRTC media over loopback");
    }

    #[test]
    fn spawn_whep_session_error_paths_and_ipv6() {
        from_feature_flags().install_process_default();
        let hub = CameraHub::new(Config::default());

        assert!(spawn_whep_session("not sdp", IpAddr::V4(Ipv4Addr::LOCALHOST), Arc::clone(&hub)).is_err());
        assert!(!answer_has_active_h264_video("m=video 0 UDP/TLS/RTP/SAVPF 96\r\na=rtpmap:96 H264/90000\r\n"));
        assert!(!answer_has_active_h264_video("m=audio 9 UDP/TLS/RTP/SAVPF 111\r\n"));

        // Audio-only offer is rejected with no compatible H.264 video
        let mut client = RtcConfig::new().build(Instant::now());
        let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        client.add_local_candidate(Candidate::host(sock.local_addr().unwrap(), Protocol::Udp).unwrap());
        let mut ch = client.sdp_api();
        ch.add_media(MediaKind::Audio, Direction::SendRecv, None, None, None);
        let (audio_offer, _) = ch.apply().unwrap();
        let err = spawn_whep_session(&audio_offer.to_sdp_string(), IpAddr::V4(Ipv4Addr::LOCALHOST), Arc::clone(&hub)).err().unwrap();
        assert!(err.contains("no compatible H.264"));

        // IPv6 loopback session binds UDPv6 cleanly
        let mut v6 = RtcConfig::new().build(Instant::now());
        let mut ch6 = v6.sdp_api();
        ch6.add_media(MediaKind::Video, Direction::RecvOnly, None, None, None);
        let (v6_offer, _) = ch6.apply().unwrap();
        let _ = spawn_whep_session(&v6_offer.to_sdp_string(), IpAddr::V6(std::net::Ipv6Addr::LOCALHOST), Arc::clone(&hub));
        hub.shutdown();
    }
}
