use std::io::{Read, Write};
use std::net::{IpAddr, SocketAddr, TcpStream, UdpSocket};
use std::time::{Duration, Instant};

use str0m::change::SdpAnswer;
use str0m::crypto::from_feature_flags;
use str0m::media::{Direction, MediaKind};
use str0m::net::{Protocol, Receive};
use str0m::{Candidate, Event, Input, Output, RtcConfig};

fn http_request(
    host_port: &str,
    method: &str,
    path: &str,
    headers: &[(&str, &str)],
    body: &str,
) -> (u16, Vec<(String, String)>, String) {
    let mut stream = TcpStream::connect(host_port).expect("tcp connect failed");
    stream
        .set_read_timeout(Some(Duration::from_secs(10)))
        .unwrap();
    let mut req = format!("{method} {path} HTTP/1.1\r\nHost: {host_port}\r\nConnection: close\r\n");
    for (k, v) in headers {
        req.push_str(&format!("{k}: {v}\r\n"));
    }
    if !body.is_empty() || method == "POST" || method == "PATCH" {
        req.push_str(&format!("Content-Length: {}\r\n", body.len()));
    }
    req.push_str("\r\n");
    req.push_str(body);
    stream.write_all(req.as_bytes()).unwrap();
    stream.flush().unwrap();

    let mut raw = Vec::new();
    stream.read_to_end(&mut raw).unwrap();
    let text = String::from_utf8_lossy(&raw).into_owned();
    let (head, resp_body) = text
        .split_once("\r\n\r\n")
        .expect("malformed HTTP response");
    let mut lines = head.split("\r\n");
    let status_line = lines.next().expect("missing status line");
    let status: u16 = status_line
        .split_whitespace()
        .nth(1)
        .expect("missing status code")
        .parse()
        .expect("non-numeric status code");
    let hdrs = lines
        .filter_map(|l| {
            let (k, v) = l.split_once(':')?;
            Some((k.trim().to_ascii_lowercase(), v.trim().to_string()))
        })
        .collect();
    (status, hdrs, resp_body.to_string())
}

fn find_header<'a>(headers: &'a [(String, String)], name: &str) -> Option<&'a str> {
    headers
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(name))
        .map(|(_, v)| v.as_str())
}

fn local_ip_for(peer_ip: IpAddr) -> IpAddr {
    let sock = UdpSocket::bind("0.0.0.0:0").unwrap();
    sock.connect(SocketAddr::new(peer_ip, 9)).unwrap();
    sock.local_addr().unwrap().ip()
}

/// Live over-the-network Mainsail WHEP end-to-end verification against a K2 Plus running k2cam.
///
/// Run with:
///   K2_HOST=192.168.1.146:4409 cargo test --test live_whep -- --ignored --nocapture
#[test]
#[ignore]
fn live_k2_mainsail_whep_stream() {
    from_feature_flags().install_process_default();

    let host_port = std::env::var("K2_HOST").unwrap_or_else(|_| "192.168.1.146:4409".to_string());
    let stream_secs: u64 = std::env::var("K2_STREAM_SECS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(4);
    let dump_path = std::env::var("K2_DUMP_H264").ok();

    let target_ip: IpAddr = host_port
        .split(':')
        .next()
        .unwrap()
        .parse()
        .expect("K2_HOST must start with an IP address");
    let local_ip = local_ip_for(target_ip);

    // 1. Standalone HTML page at /webcam/
    let (st, _, page) = http_request(&host_port, "GET", "/webcam/", &[], "");
    assert_eq!(st, 200, "GET /webcam/ expected 200, got {st}");
    assert!(page.contains("k2cam"), "GET /webcam/ missing k2cam title");

    // 2. Mainsail WebrtcMediaMTX.vue step 1: OPTIONS /webcam/whep -> 204
    let (st, _, _) = http_request(&host_port, "OPTIONS", "/webcam/whep", &[], "");
    assert_eq!(st, 204, "OPTIONS /webcam/whep expected 204, got {st}");

    // 3. Build Mainsail-style SDP offer (video: sendrecv + audio: sendrecv)
    let client_sock = UdpSocket::bind(SocketAddr::new(local_ip, 0)).unwrap();
    let client_addr = client_sock.local_addr().unwrap();
    let mut client = RtcConfig::new().build(Instant::now());
    client.add_local_candidate(Candidate::host(client_addr, Protocol::Udp).unwrap());
    let mut ch = client.sdp_api();
    ch.add_media(MediaKind::Video, Direction::SendRecv, None, None, None);
    ch.add_media(MediaKind::Audio, Direction::SendRecv, None, None, None);
    let (offer, pending) = ch.apply().unwrap();
    let offer_sdp = offer.to_sdp_string();

    // 4. POST /webcam/whep -> 201 + Location + ETag + SDP answer
    let t_post = Instant::now();
    let (st, hdrs, answer_sdp) = http_request(
        &host_port,
        "POST",
        "/webcam/whep",
        &[("Content-Type", "application/sdp")],
        &offer_sdp,
    );
    assert_eq!(st, 201, "POST /webcam/whep expected 201, got {st}: {answer_sdp}");
    let location = find_header(&hdrs, "location").expect("missing Location header");
    let etag = find_header(&hdrs, "etag").expect("missing ETag header");
    let session_uuid = location
        .rsplit('/')
        .next()
        .expect("missing session id in Location");
    assert!(answer_sdp.contains("a=ice-lite"), "missing ice-lite:\n{answer_sdp}");
    assert!(answer_sdp.contains("H264/90000"), "missing H264:\n{answer_sdp}");
    assert!(answer_sdp.contains("4d001f"), "missing 4d001f:\n{answer_sdp}");
    assert!(answer_sdp.contains("a=msid:"), "missing a=msid:\n{answer_sdp}");
    assert!(answer_sdp.contains("m=audio 0 "), "audio not rejected:\n{answer_sdp}");
    println!(
        "WHEP POST 201 OK in {:?} (Location={location}, ETag={etag})",
        t_post.elapsed()
    );

    // 5. Mainsail step 3: PATCH /webcam/whep/<id> -> 204
    let patch_path = format!("/webcam/whep/{session_uuid}");
    let (st, _, _) = http_request(
        &host_port,
        "PATCH",
        &patch_path,
        &[
            ("Content-Type", "application/trickle-ice-sdpfrag"),
            ("If-Match", etag),
        ],
        "",
    );
    assert_eq!(st, 204, "PATCH {patch_path} expected 204, got {st}");

    // 6. Complete ICE-lite + DTLS + SRTP over LAN/Wi-Fi and collect real H.264 frames!
    let answer = SdpAnswer::from_sdp_string(&answer_sdp).expect("invalid answer SDP");
    client.sdp_api().accept_answer(pending, answer).unwrap();

    let mut dump_file = dump_path.as_ref().map(|p| std::fs::File::create(p).unwrap());
    let mut buf = vec![0u8; 4096];
    let mut connected_at: Option<Duration> = None;
    let mut first_frame_at: Option<Duration> = None;
    let mut frame_count: u64 = 0;
    let mut total_bytes: u64 = 0;
    let mut keyframes: u64 = 0;
    let mut stream_end: Option<Instant> = None;
    let hard_deadline = Instant::now() + Duration::from_secs(stream_secs + 12);

    while Instant::now() < hard_deadline {
        if let Some(end) = stream_end {
            if Instant::now() >= end {
                break;
            }
        }
        let timeout = loop {
            match client.poll_output().unwrap() {
                Output::Timeout(t) => break t,
                Output::Transmit(tx) => {
                    let _ = client_sock.send_to(&tx.contents, tx.destination);
                }
                Output::Event(Event::Connected) => {
                    connected_at = Some(t_post.elapsed());
                    println!("ICE+DTLS Connected in {:?}", t_post.elapsed());
                }
                Output::Event(Event::MediaData(md)) => {
                    if !md.data.is_empty() {
                        if first_frame_at.is_none() {
                            first_frame_at = Some(t_post.elapsed());
                            stream_end = Some(Instant::now() + Duration::from_secs(stream_secs));
                            println!(
                                "First H.264 frame received in {:?} ({} bytes)",
                                t_post.elapsed(),
                                md.data.len()
                            );
                        }
                        frame_count += 1;
                        total_bytes += md.data.len() as u64;
                        // Check if this access unit contains an IDR (NAL type 5) or SPS (type 7)
                        if md.data.windows(5).any(|w| {
                            w[0] == 0 && w[1] == 0 && w[2] == 0 && w[3] == 1 && matches!(w[4] & 0x1f, 5 | 7)
                        }) || md.data.windows(4).any(|w| {
                            w[0] == 0 && w[1] == 0 && w[2] == 1 && matches!(w[3] & 0x1f, 5 | 7)
                        }) {
                            keyframes += 1;
                        }
                        if let Some(f) = dump_file.as_mut() {
                            let _ = f.write_all(&md.data);
                        }
                    }
                }
                Output::Event(_) => {}
            }
        };

        let wait = timeout
            .saturating_duration_since(Instant::now())
            .min(Duration::from_millis(20));
        if wait.is_zero() {
            client.handle_input(Input::Timeout(Instant::now())).unwrap();
            continue;
        }
        let _ = client_sock.set_read_timeout(Some(wait));
        let input = match client_sock.recv_from(&mut buf) {
            Ok((n, source)) => match (&buf[..n]).try_into() {
                Ok(contents) => Input::Receive(
                    Instant::now(),
                    Receive {
                        proto: Protocol::Udp,
                        source,
                        destination: client_addr,
                        contents,
                    },
                ),
                Err(_) => Input::Timeout(Instant::now()),
            },
            Err(_) => Input::Timeout(Instant::now()),
        };
        client.handle_input(input).unwrap();
    }

    // 7. DELETE /webcam/whep/<id> -> 200
    let (st, _, _) = http_request(&host_port, "DELETE", &patch_path, &[], "");
    assert_eq!(st, 200, "DELETE {patch_path} expected 200, got {st}");

    let fps = frame_count as f64 / stream_secs as f64;
    let kbps = (total_bytes as f64 / 1024.0) / stream_secs as f64;
    println!(
        "LIVE STREAM SUMMARY: connected={connected_at:?} first_frame={first_frame_at:?} \
         frames={frame_count} keyframes={keyframes} fps={fps:.1} bitrate={kbps:.1} KiB/s"
    );

    assert!(connected_at.is_some(), "ICE+DTLS never connected");
    assert!(frame_count >= 15, "too few H.264 frames received: {frame_count}");
    assert!(keyframes >= 1, "no H.264 keyframes received");
}
