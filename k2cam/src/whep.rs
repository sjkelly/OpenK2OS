use std::io::{BufRead, BufReader, Read, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::os::unix::io::AsRawFd;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use crate::hub::CameraHub;
use crate::rtc::spawn_whep_session;

const MAX_BODY_BYTES: usize = 256 * 1024;

const TEST_PAGE: &str = r#"<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width"><title>K2 Camera (k2cam)</title>
<style>body{margin:0;background:#000;color:#aaa;font:14px sans-serif}
video{width:100%;max-height:100vh}#s{position:fixed;top:6px;left:8px}</style>
</head><body><div id="s">connecting</div>
<video id="v" autoplay muted playsinline></video><script>
const s = document.getElementById("s"), v = document.getElementById("v");
const pc = new RTCPeerConnection();
pc.addTransceiver("video", {direction: "recvonly"});
pc.ontrack = e => { v.srcObject = e.streams[0] || new MediaStream([e.track]); };
pc.oniceconnectionstatechange = () => { s.textContent = pc.iceConnectionState; };
(async () => {
  const offer = await pc.createOffer();
  await pc.setLocalDescription(offer);
  const res = await fetch("whep", {method: "POST",
    headers: {"Content-Type": "application/sdp"}, body: offer.sdp});
  if (res.status !== 201) throw new Error("HTTP " + res.status);
  await pc.setRemoteDescription({type: "answer", sdp: await res.text()});
})().catch(e => { s.textContent = "failed: " + e; });
</script></body></html>"#;

/// Determine the local IPv4 interface address that routes to `peer_ip`.
pub fn select_advertise_ip(peer_ip: Option<IpAddr>) -> IpAddr {
    if let Some(ip) = peer_ip {
        if ip.is_loopback() {
            return ip;
        }
        if let Ok(sock) = UdpSocket::bind("0.0.0.0:0") {
            if sock.connect(SocketAddr::new(ip, 9)).is_ok() {
                if let Ok(local) = sock.local_addr() {
                    if !local.ip().is_unspecified() && !local.ip().is_loopback() {
                        return local.ip();
                    }
                }
            }
        }
    }
    first_non_loopback_ipv4().unwrap_or(IpAddr::V4(Ipv4Addr::LOCALHOST))
}

fn first_non_loopback_ipv4() -> Option<IpAddr> {
    unsafe {
        let mut addrs: *mut libc::ifaddrs = std::ptr::null_mut();
        if libc::getifaddrs(&mut addrs) != 0 || addrs.is_null() {
            return None;
        }
        let mut cur = addrs;
        let mut found = None;
        while !cur.is_null() {
            let ifa = &*cur;
            if !ifa.ifa_addr.is_null() && (*ifa.ifa_addr).sa_family as i32 == libc::AF_INET {
                let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
                let ip = Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr));
                if !ip.is_loopback() && !ip.is_unspecified() {
                    found = Some(IpAddr::V4(ip));
                    break;
                }
            }
            cur = ifa.ifa_next;
        }
        libc::freeifaddrs(addrs);
        found
    }
}

struct HttpRequest {
    method: String,
    path: String,
    x_real_ip: Option<String>,
    body: Vec<u8>,
}

fn read_http_request(stream: &mut TcpStream) -> Option<HttpRequest> {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
    let mut reader = BufReader::new(stream);
    let mut req_line = String::new();
    if reader.read_line(&mut req_line).ok()? == 0 {
        return None;
    }
    let mut parts = req_line.split_whitespace();
    let method = parts.next()?.to_string();
    let raw_target = parts.next()?.to_string();
    let path = raw_target.split('?').next().unwrap_or("").to_string();

    let mut content_len: usize = 0;
    let mut x_real_ip: Option<String> = None;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).ok()? == 0 {
            break;
        }
        let trimmed = line.trim_end_matches(&['\r', '\n'][..]);
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim();
            match key.as_str() {
                "content-length" => {
                    content_len = val.parse().unwrap_or(0).min(MAX_BODY_BYTES);
                }
                "x-real-ip" => {
                    x_real_ip = Some(val.to_string());
                }
                "x-forwarded-for" if x_real_ip.is_none() => {
                    if let Some(first) = val.split(',').next() {
                        x_real_ip = Some(first.trim().to_string());
                    }
                }
                _ => {}
            }
        }
    }

    let mut body = vec![0u8; content_len];
    if content_len > 0 && reader.read_exact(&mut body).is_err() {
        return None;
    }

    Some(HttpRequest {
        method,
        path,
        x_real_ip,
        body,
    })
}

fn write_response(
    stream: &mut TcpStream,
    status: u16,
    reason: &str,
    content_type: Option<&str>,
    extra_headers: &[(&str, &str)],
    body: &[u8],
) {
    let mut head = format!(
        "HTTP/1.1 {status} {reason}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: OPTIONS, GET, POST, PATCH, DELETE\r\n\
         Access-Control-Allow-Headers: Content-Type, If-Match\r\n\
         Access-Control-Expose-Headers: Location, ETag, Link\r\n\
         Connection: close\r\n"
    );
    if let Some(ct) = content_type {
        head.push_str(&format!("Content-Type: {ct}\r\n"));
    }
    for (k, v) in extra_headers {
        head.push_str(&format!("{k}: {v}\r\n"));
    }
    if status != 204 {
        head.push_str(&format!("Content-Length: {}\r\n", body.len()));
    }
    head.push_str("\r\n");
    let _ = stream.write_all(head.as_bytes());
    if status != 204 && !body.is_empty() {
        let _ = stream.write_all(body);
    }
    let _ = stream.flush();
}

/// Match `/whep`, `/whep/<id>`, `/webcam/whep`, or `/webcam/whep/<id>`.
fn parse_whep_path(path: &str) -> Option<Option<u64>> {
    let trimmed = path.trim_end_matches('/');
    if trimmed == "/whep" || trimmed.ends_with("/whep") {
        return Some(None);
    }
    if let Some((_, tail)) = trimmed.rsplit_once("/whep/") {
        return tail.parse::<u64>().ok().map(Some);
    }
    None
}

fn handle_client(mut stream: TcpStream, hub: Arc<CameraHub>) {
    let peer_ip = stream.peer_addr().ok().map(|a| a.ip());
    let Some(req) = read_http_request(&mut stream) else {
        return;
    };

    let client_ip = req
        .x_real_ip
        .as_deref()
        .and_then(|s| s.strip_prefix("::ffff:").unwrap_or(s).parse::<IpAddr>().ok())
        .or(peer_ip);

    match req.method.as_str() {
        "OPTIONS" => {
            if parse_whep_path(&req.path).is_some() {
                write_response(&mut stream, 204, "No Content", None, &[], &[]);
            } else {
                write_response(&mut stream, 404, "Not Found", Some("text/plain"), &[], b"not found");
            }
        }
        "POST" => {
            if parse_whep_path(&req.path) != Some(None) {
                write_response(&mut stream, 404, "Not Found", Some("text/plain"), &[], b"not found");
                return;
            }
            let Ok(offer_sdp) = std::str::from_utf8(&req.body) else {
                write_response(&mut stream, 400, "Bad Request", Some("text/plain"), &[], b"invalid utf-8");
                return;
            };
            let advertise_ip = select_advertise_ip(client_ip);
            match spawn_whep_session(offer_sdp, advertise_ip, hub) {
                Ok(created) => {
                    let loc = format!("whep/{}", created.id);
                    let etag = format!("\"{}\"", created.id);
                    write_response(
                        &mut stream,
                        201,
                        "Created",
                        Some("application/sdp"),
                        &[("Location", &loc), ("ETag", &etag)],
                        created.answer_sdp.as_bytes(),
                    );
                }
                Err(msg) => {
                    eprintln!("k2cam: whep POST error: {msg}");
                    write_response(
                        &mut stream,
                        400,
                        "Bad Request",
                        Some("text/plain"),
                        &[],
                        msg.as_bytes(),
                    );
                }
            }
        }
        "PATCH" => match parse_whep_path(&req.path) {
            Some(Some(id)) if hub.has_session(id) => {
                // Server is ICE-lite: browser connects directly to our host candidate.
                write_response(&mut stream, 204, "No Content", None, &[], &[]);
            }
            _ => {
                write_response(&mut stream, 404, "Not Found", Some("text/plain"), &[], b"session not found");
            }
        },
        "DELETE" => match parse_whep_path(&req.path) {
            Some(Some(id)) => {
                let _ = hub.cancel_session(id);
                write_response(&mut stream, 200, "OK", Some("text/plain"), &[], b"");
            }
            _ => {
                write_response(&mut stream, 404, "Not Found", Some("text/plain"), &[], b"not found");
            }
        },
        "GET" => {
            let clean_path = req.path.split('?').next().unwrap_or(&req.path);
            if clean_path == "/" || clean_path == "/index.html" || clean_path == "/webcam/" || clean_path == "/webcam" {
                write_response(
                    &mut stream,
                    200,
                    "OK",
                    Some("text/html; charset=utf-8"),
                    &[],
                    TEST_PAGE.as_bytes(),
                );
            } else if clean_path == "/snapshot.h264" || clean_path == "/webcam/snapshot.h264" {
                match hub.snapshot_keyframe(Duration::from_secs(5)) {
                    Some(kf) => {
                        write_response(
                            &mut stream,
                            200,
                            "OK",
                            Some("video/H264"),
                            &[("Cache-Control", "no-store")],
                            &kf,
                        );
                    }
                    None => {
                        write_response(
                            &mut stream,
                            504,
                            "Gateway Timeout",
                            Some("text/plain"),
                            &[],
                            b"keyframe timeout",
                        );
                    }
                }
            } else {
                write_response(&mut stream, 404, "Not Found", Some("text/plain"), &[], b"not found");
            }
        }
        _ => {
            write_response(
                &mut stream,
                405,
                "Method Not Allowed",
                Some("text/plain"),
                &[],
                b"method not allowed",
            );
        }
    }
}

pub fn serve(listener: TcpListener, hub: Arc<CameraHub>, should_stop: impl Fn() -> bool) {
    let _ = listener.set_nonblocking(true);
    let fd = listener.as_raw_fd();
    while !should_stop() {
        let mut pfd = libc::pollfd {
            fd,
            events: libc::POLLIN,
            revents: 0,
        };
        let rc = unsafe { libc::poll(&mut pfd, 1, 500) };
        if rc <= 0 {
            continue;
        }
        loop {
            match listener.accept() {
                Ok((stream, _)) => {
                    let _ = stream.set_nonblocking(false);
                    let h = Arc::clone(&hub);
                    thread::spawn(move || handle_client(stream, h));
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(e) => {
                    eprintln!("k2cam: accept error: {e}");
                    thread::sleep(Duration::from_millis(100));
                    break;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use std::sync::atomic::{AtomicBool, Ordering};
    use str0m::crypto::from_feature_flags;
    use str0m::media::{Direction, MediaKind};
    use str0m::net::Protocol;
    use str0m::{Candidate, RtcConfig};
    use std::time::Instant;

    fn http_call(addr: SocketAddr, raw: &str) -> String {
        let mut s = TcpStream::connect(addr).unwrap();
        s.write_all(raw.as_bytes()).unwrap();
        s.flush().unwrap();
        let mut resp = String::new();
        s.read_to_string(&mut resp).unwrap();
        resp
    }

    #[test]
    fn whep_options_post_patch_delete_round_trip() {
        from_feature_flags().install_process_default();

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let hub = CameraHub::new(Config::default());
        let stop = Arc::new(AtomicBool::new(false));
        let stop_srv = Arc::clone(&stop);
        let hub_srv = Arc::clone(&hub);
        let srv = thread::spawn(move || {
            serve(listener, hub_srv, move || stop_srv.load(Ordering::Relaxed))
        });

        // 1. OPTIONS /whep -> 204
        let opt = http_call(addr, "OPTIONS /whep HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(opt.starts_with("HTTP/1.1 204"), "{opt}");

        // 2. POST /whep -> 201 with Location + ETag + SDP answer
        let mut client = RtcConfig::new().build(Instant::now());
        let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        client.add_local_candidate(Candidate::host(sock.local_addr().unwrap(), Protocol::Udp).unwrap());
        let mut ch = client.sdp_api();
        ch.add_media(MediaKind::Video, Direction::SendRecv, None, None, None);
        ch.add_media(MediaKind::Audio, Direction::SendRecv, None, None, None);
        let (offer, _pending) = ch.apply().unwrap();
        let offer_sdp = offer.to_sdp_string();

        let post = http_call(
            addr,
            &format!(
                "POST /whep HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/sdp\r\nContent-Length: {}\r\n\r\n{}",
                offer_sdp.len(),
                offer_sdp
            ),
        );
        assert!(post.starts_with("HTTP/1.1 201"), "{post}");
        assert!(post.contains("Location: whep/1\r\n"), "{post}");
        assert!(post.contains("ETag: \"1\"\r\n"), "{post}");
        assert!(post.contains("H264/90000"), "{post}");

        // 3. PATCH /whep/1 -> 204
        let patch = http_call(
            addr,
            "PATCH /whep/1 HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/trickle-ice-sdpfrag\r\nIf-Match: \"1\"\r\nContent-Length: 0\r\n\r\n",
        );
        assert!(patch.starts_with("HTTP/1.1 204"), "{patch}");

        // 4. DELETE /whep/1 -> 200
        let del = http_call(addr, "DELETE /whep/1 HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(del.starts_with("HTTP/1.1 200"), "{del}");

        stop.store(true, Ordering::SeqCst);
        hub.shutdown();
        let _ = srv.join();
    }

    #[test]
    fn parse_whep_path_and_select_advertise_ip_cases() {
        assert_eq!(parse_whep_path("/whep"), Some(None));
        assert_eq!(parse_whep_path("/whep/"), Some(None));
        assert_eq!(parse_whep_path("/webcam/whep"), Some(None));
        assert_eq!(parse_whep_path("/whep/42"), Some(Some(42)));
        assert_eq!(parse_whep_path("/webcam/whep/7/"), Some(Some(7)));
        assert_eq!(parse_whep_path("/whep/abc"), None);
        assert_eq!(parse_whep_path("/other"), None);

        let lo = IpAddr::V4(Ipv4Addr::LOCALHOST);
        assert_eq!(select_advertise_ip(Some(lo)), lo);
        let _ = select_advertise_ip(Some(IpAddr::V4(Ipv4Addr::new(8, 8, 8, 8))));
        let _ = select_advertise_ip(None);
    }

    #[test]
    fn whep_http_error_and_get_paths() {
        from_feature_flags().install_process_default();

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let hub = CameraHub::new(Config::default());
        let stop = Arc::new(AtomicBool::new(false));
        let stop_srv = Arc::clone(&stop);
        let hub_srv = Arc::clone(&hub);
        let srv = thread::spawn(move || {
            serve(listener, hub_srv, move || stop_srv.load(Ordering::Relaxed))
        });

        // Empty connection & truncated body
        {
            let _ = TcpStream::connect(addr).unwrap();
            let mut s = TcpStream::connect(addr).unwrap();
            s.write_all(b"POST /whep HTTP/1.1\r\nContent-Length: 50\r\n\r\nhi").unwrap();
            drop(s);
        }

        // OPTIONS /other -> 404
        let opt404 = http_call(addr, "OPTIONS /other HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(opt404.starts_with("HTTP/1.1 404"));

        // POST /other -> 404
        let post404 = http_call(addr, "POST /other HTTP/1.1\r\nContent-Length: 0\r\n\r\n");
        assert!(post404.starts_with("HTTP/1.1 404"));

        // POST /whep invalid UTF-8 -> 400
        {
            let mut s = TcpStream::connect(addr).unwrap();
            let body = [0xffu8, 0xfe];
            let head = format!(
                "POST /whep HTTP/1.1\r\nX-Real-IP: ::ffff:127.0.0.1\r\nContent-Length: {}\r\n\r\n",
                body.len()
            );
            s.write_all(head.as_bytes()).unwrap();
            s.write_all(&body).unwrap();
            let mut resp = String::new();
            s.read_to_string(&mut resp).unwrap();
            assert!(resp.starts_with("HTTP/1.1 400"));
        }

        // POST /whep bad SDP with X-Forwarded-For -> 400
        let bad_sdp = http_call(
            addr,
            "POST /whep HTTP/1.1\r\nX-Forwarded-For: 127.0.0.1, 10.0.0.1\r\nContent-Length: 3\r\n\r\nbad",
        );
        assert!(bad_sdp.starts_with("HTTP/1.1 400"));

        // PATCH /whep/999 -> 404, PATCH /whep -> 404
        assert!(http_call(addr, "PATCH /whep/999 HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 404"));
        assert!(http_call(addr, "PATCH /whep HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 404"));

        // DELETE /whep -> 404
        assert!(http_call(addr, "DELETE /whep HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 404"));

        // GET HTML pages and 404
        for p in ["/", "/index.html", "/webcam", "/webcam/"] {
            let r = http_call(addr, &format!("GET {p} HTTP/1.1\r\n\r\n"));
            assert!(r.starts_with("HTTP/1.1 200"));
            assert!(r.contains("K2 Camera"));
        }
        assert!(http_call(addr, "GET /nope?x=1 HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 404"));

        // GET /snapshot.h264 with cached keyframe -> 200
        hub.broadcast(crate::hub::Frame {
            data: Arc::from(&[0x00, 0x00, 0x00, 0x01, 0x65, 0x88][..]),
            captured_at: Instant::now(),
            pts_90khz: 0,
            is_keyframe: true,
        });
        let mut snap_stream = TcpStream::connect(addr).unwrap();
        snap_stream.write_all(b"GET /snapshot.h264 HTTP/1.1\r\n\r\n").unwrap();
        let mut snap_bytes = Vec::new();
        snap_stream.read_to_end(&mut snap_bytes).unwrap();
        let snap_ok = String::from_utf8_lossy(&snap_bytes);
        assert!(snap_ok.starts_with("HTTP/1.1 200"));
        assert!(snap_ok.contains("video/H264"));

        // GET /webcam/snapshot.h264 after shutdown -> 504
        hub.shutdown();
        let snap_to = http_call(addr, "GET /webcam/snapshot.h264 HTTP/1.1\r\n\r\n");
        assert!(snap_to.starts_with("HTTP/1.1 504"));

        // Unsupported method -> 405
        assert!(http_call(addr, "PUT /whep HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 405"));

        stop.store(true, Ordering::SeqCst);
        let _ = srv.join();
    }
}
