//! Concurrent HTTP/1.1 server, pure-Rust FIPS 180-4 SHA-256, constant-memory
//! (`64 KiB`) streaming `multipart/form-data` uploader, and RFC 7233 `Range`
//! file streamer for `k2raker`.

use std::fs::{self, File};
use std::io::{self, BufRead, BufReader, Read, Seek, SeekFrom, Write};
use std::net::{IpAddr, Ipv4Addr, TcpListener, TcpStream, ToSocketAddrs};
use std::os::fd::{AsRawFd, RawFd};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, UNIX_EPOCH};

use flate2::read::GzDecoder;
use memchr::memmem;
use serde_json::{json, Value};

use crate::ws::{WsDispatcher, WsHub};
use crate::{RpcError, RpcResult};

/// Maximum HTTP request header block size (32 KiB).
const MAX_HEADER_BYTES: usize = 32 * 1024;
/// Maximum buffered JSON / form request body size for non-streaming REST calls (4 MiB).
const MAX_JSON_BODY_BYTES: u64 = 4 * 1024 * 1024;
/// Streaming I/O chunk size for multipart uploads and fallback reads (64 KiB).
const STREAM_CHUNK_BYTES: usize = 64 * 1024;
/// Threshold (`256 KiB`) at which downloaded files drop cold page-cache pages via `POSIX_FADV_DONTNEED`.
const DONTNEED_THRESHOLD_BYTES: u64 = 256 * 1024;
/// Maximum decompressed payload size for transparent `.gz`-only UI gunzip fallback (32 MiB).
const MAX_GUNZIP_UI_BYTES: u64 = 32 * 1024 * 1024;
/// Maximum concurrent HTTP/WS TCP client threads.
const MAX_HTTP_CLIENTS: usize = 96;
/// Stack size for HTTP client worker threads (256 KiB).
const HTTP_CLIENT_STACK_BYTES: usize = 256 * 1024;
/// Keep-alive idle read timeout in milliseconds (15 seconds).
const KEEPALIVE_IDLE_TIMEOUT_MS: libc::c_int = 15_000;
/// Active body read timeout in milliseconds (60 seconds).
const BODY_READ_TIMEOUT_MS: libc::c_int = 60_000;

const K256: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

/// Pure-Rust streaming FIPS 180-4 SHA-256 implementation.
#[derive(Clone)]
pub struct Sha256 {
    state: [u32; 8],
    buf: [u8; 64],
    buf_len: usize,
    total_bytes: u64,
}

impl Default for Sha256 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha256 {
    pub const fn new() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
            ],
            buf: [0u8; 64],
            buf_len: 0,
            total_bytes: 0,
        }
    }

    pub fn update(&mut self, mut data: &[u8]) {
        self.total_bytes = self.total_bytes.wrapping_add(data.len() as u64);
        if self.buf_len > 0 {
            let need = 64 - self.buf_len;
            if data.len() < need {
                self.buf[self.buf_len..self.buf_len + data.len()].copy_from_slice(data);
                self.buf_len += data.len();
                return;
            }
            self.buf[self.buf_len..64].copy_from_slice(&data[..need]);
            let block = self.buf;
            self.compress_block(&block);
            self.buf_len = 0;
            data = &data[need..];
        }
        while data.len() >= 64 {
            let mut block = [0u8; 64];
            block.copy_from_slice(&data[..64]);
            self.compress_block(&block);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.buf[..data.len()].copy_from_slice(data);
            self.buf_len = data.len();
        }
    }

    pub fn finalize(mut self) -> [u8; 32] {
        let bit_len = self.total_bytes.wrapping_mul(8);
        self.buf[self.buf_len] = 0x80;
        self.buf_len += 1;

        if self.buf_len > 56 {
            for b in &mut self.buf[self.buf_len..64] {
                *b = 0;
            }
            let block = self.buf;
            self.compress_block(&block);
            self.buf_len = 0;
        }
        for b in &mut self.buf[self.buf_len..56] {
            *b = 0;
        }
        self.buf[56..64].copy_from_slice(&bit_len.to_be_bytes());
        let last_block = self.buf;
        self.compress_block(&last_block);

        let mut out = [0u8; 32];
        for (i, word) in self.state.iter().enumerate() {
            out[i * 4..(i + 1) * 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }

    pub fn finalize_hex(self) -> String {
        let digest = self.finalize();
        let mut s = String::with_capacity(64);
        const HEX: &[u8; 16] = b"0123456789abcdef";
        for &b in &digest {
            s.push(HEX[(b >> 4) as usize] as char);
            s.push(HEX[(b & 0x0F) as usize] as char);
        }
        s
    }

    fn compress_block(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for (i, slot) in w.iter_mut().take(16).enumerate() {
            let off = i * 4;
            *slot = u32::from_be_bytes([
                block[off],
                block[off + 1],
                block[off + 2],
                block[off + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }

        let mut a = self.state[0];
        let mut b = self.state[1];
        let mut c = self.state[2];
        let mut d = self.state[3];
        let mut e = self.state[4];
        let mut f = self.state[5];
        let mut g = self.state[6];
        let mut h = self.state[7];

        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = h
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K256[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }

        self.state[0] = self.state[0].wrapping_add(a);
        self.state[1] = self.state[1].wrapping_add(b);
        self.state[2] = self.state[2].wrapping_add(c);
        self.state[3] = self.state[3].wrapping_add(d);
        self.state[4] = self.state[4].wrapping_add(e);
        self.state[5] = self.state[5].wrapping_add(f);
        self.state[6] = self.state[6].wrapping_add(g);
        self.state[7] = self.state[7].wrapping_add(h);
    }
}

pub fn sha256_digest(data: &[u8]) -> [u8; 32] {
    let mut h = Sha256::new();
    h.update(data);
    h.finalize()
}

pub fn sha256_hex(data: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(data);
    h.finalize_hex()
}

/// Normalize IPv4-mapped IPv6 addresses (`::ffff:a.b.c.d`) into canonical `IpAddr::V4`.
pub fn normalize_ip(ip: IpAddr) -> IpAddr {
    match ip {
        IpAddr::V6(v6) => {
            if let Some(v4) = v6.to_ipv4_mapped() {
                IpAddr::V4(v4)
            } else {
                IpAddr::V6(v6)
            }
        }
        v4 => v4,
    }
}

pub fn parse_ip_str(s: &str) -> Option<IpAddr> {
    let trimmed = s.trim();
    if let Some(rest) = trimmed
        .strip_prefix("::ffff:")
        .or_else(|| trimmed.strip_prefix("::FFFF:"))
    {
        if let Ok(v4) = rest.parse::<Ipv4Addr>() {
            return Some(IpAddr::V4(v4));
        }
    }
    trimmed.parse::<IpAddr>().ok().map(normalize_ip)
}

/// Resolve the effective client IP.
///
/// SECURITY: Trusts `X-Real-IP` / `X-Forwarded-For` **ONLY** when the direct TCP peer
/// is loopback (`127.0.0.0/8` or `::1`, e.g. local `nginx` reverse proxy on `:4409`).
pub fn resolve_client_ip(tcp_peer: IpAddr, headers: &[(String, String)]) -> IpAddr {
    let peer = normalize_ip(tcp_peer);
    if !peer.is_loopback() {
        return peer;
    }
    for (k, v) in headers {
        if k == "x-real-ip" {
            if let Some(ip) = parse_ip_str(v) {
                return ip;
            }
        }
    }
    for (k, v) in headers {
        if k == "x-forwarded-for" {
            if let Some(first) = v.split(',').next() {
                if let Some(ip) = parse_ip_str(first) {
                    return ip;
                }
            }
        }
    }
    peer
}

fn hex_val(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

/// URL percent-decoder. Set `plus_as_space = true` for query strings / form bodies,
/// and `false` for URL path segments.
pub fn percent_decode(input: &str, plus_as_space: bool) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'+' && plus_as_space {
            out.push(b' ');
            i += 1;
        } else if b == b'%' && i + 2 < bytes.len() {
            if let (Some(hi), Some(lo)) = (hex_val(bytes[i + 1]), hex_val(bytes[i + 2])) {
                out.push((hi << 4) | lo);
                i += 3;
            } else {
                out.push(b);
                i += 1;
            }
        } else {
            out.push(b);
            i += 1;
        }
    }
    String::from_utf8(out).unwrap_or_else(|e| String::from_utf8_lossy(e.as_bytes()).into_owned())
}

/// Percent-encode a relative `/`-separated file path for `Location` headers.
pub fn percent_encode_path(rel_path: &str) -> String {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut out = String::with_capacity(rel_path.len() + 8);
    for (idx, seg) in rel_path.split('/').enumerate() {
        if idx > 0 {
            out.push('/');
        }
        for &b in seg.as_bytes() {
            if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
                out.push(b as char);
            } else {
                out.push('%');
                out.push(HEX[(b >> 4) as usize] as char);
                out.push(HEX[(b & 0x0F) as usize] as char);
            }
        }
    }
    out
}

/// Parse URL query string or `application/x-www-form-urlencoded` body into `(key, Option<val>)` pairs.
/// Preserves bare-flag parameters (e.g. `?print_stats&extruder=temperature,target` -> `("print_stats", None)`).
pub fn parse_query_pairs(qs: &str) -> Vec<(String, Option<String>)> {
    let mut out = Vec::new();
    for part in qs.split('&') {
        if part.is_empty() {
            continue;
        }
        match part.split_once('=') {
            Some((k, v)) => {
                out.push((percent_decode(k, true), Some(percent_decode(v, true))));
            }
            None => {
                out.push((percent_decode(part, true), None));
            }
        }
    }
    out
}

/// Parsed HTTP REST response produced by [`HttpApp`].
pub struct HttpRestResponse {
    pub status: u16,
    pub content_type: &'static str,
    pub extra_headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl HttpRestResponse {
    pub fn json_wrapped(result: Value) -> Self {
        let body = serde_json::to_vec(&json!({ "result": result })).unwrap_or_default();
        Self {
            status: 200,
            content_type: "application/json; charset=UTF-8",
            extra_headers: Vec::new(),
            body,
        }
    }

    pub fn json_raw(status: u16, payload: Value) -> Self {
        let body = serde_json::to_vec(&payload).unwrap_or_default();
        Self {
            status,
            content_type: "application/json; charset=UTF-8",
            extra_headers: Vec::new(),
            body,
        }
    }

    pub fn no_content() -> Self {
        Self {
            status: 204,
            content_type: "text/plain; charset=UTF-8",
            extra_headers: Vec::new(),
            body: Vec::new(),
        }
    }
}

/// Finalized streaming multipart file upload metadata passed to [`HttpApp::finalize_upload`].
#[derive(Debug)]
pub struct UploadRequest {
    pub is_octoprint: bool,
    pub root: String,
    pub path: Option<String>,
    pub filename: String,
    pub tmp_file_path: PathBuf,
    pub size_bytes: u64,
    pub sha256_hex: String,
    pub start_print: bool,
    pub select: bool,
}

/// Auth metadata extracted from an incoming HTTP request.
pub struct RequestAuth<'a> {
    pub client_ip: IpAddr,
    pub api_key: Option<&'a str>,
    pub oneshot_token: Option<&'a str>,
    pub bearer_token: Option<&'a str>,
}

/// Application backend trait bridging `http.rs` to `RpcRouter` + `FileManager` + `AccessManager`.
pub trait HttpApp: Send + Sync + 'static {
    /// Maximum allowed upload body size in bytes (`cfg.server.max_upload_size_mb * 1024 * 1024`).
    fn max_upload_bytes(&self) -> u64;

    /// Optional static Mainsail SPA root directory (e.g. `/opt/k2-openklipper/mainsail`).
    fn ui_root(&self) -> Option<&Path> {
        None
    }

    /// Upstream `k2cam` WHEP HTTP address (`host:port`) for `/webcam` & `/webcam/*` proxy.
    fn k2cam_upstream(&self) -> &str {
        "127.0.0.1:8080"
    }

    /// Check whether `req_auth` is authorized to access protected endpoints.
    fn is_authorized(&self, req_auth: &RequestAuth<'_>) -> bool;

    /// Validate whether `origin` is permitted for CORS (`cfg.authorization.cors_domains` or trusted LAN).
    fn allow_cors_origin(&self, origin: &str, client_ip: IpAddr) -> bool;

    /// Access the WebSocket hub and JSON-RPC dispatcher for `GET /websocket`.
    fn ws_upgrade_target(&self) -> (&Arc<WsHub>, Arc<dyn WsDispatcher>);

    /// Allocate a writable temporary file for streaming upload chunks on the target filesystem.
    fn create_upload_temp(&self) -> RpcResult<(File, PathBuf)>;

    /// Finalize an uploaded temp file (`k2gcode` metadata/object preprocessing, atomic move,
    /// `notify_filelist_changed`, and `print_start` if `req.start_print`).
    /// Must return Moonraker's raw upload result object:
    /// `{"item": {"path": ..., "root": ..., ...}, "print_started": bool, "print_queued": bool, "action": "create_file"}`.
    fn finalize_upload(&self, req: UploadRequest) -> RpcResult<Value>;

    /// Resolve a safe on-disk path for `GET` / `HEAD` `/server/files/<root>/<rel_path>`.
    fn resolve_download_file(&self, root: &str, rel_path: &str) -> RpcResult<PathBuf>;

    /// Delete `/server/files/<root>/<rel_path>` (`DELETE /server/files/<root>/<path..>`).
    fn delete_file_path(&self, root: &str, rel_path: &str) -> RpcResult<Value>;

    /// Handle all other JSON-RPC (`/server/jsonrpc`) and REST (`GET`/`POST`/`DELETE`) endpoints.
    fn handle_rest(
        &self,
        method: &str,
        path: &str,
        raw_query: &str,
        content_type: &str,
        body: &[u8],
        client_ip: IpAddr,
        is_trusted: bool,
    ) -> Result<HttpRestResponse, RpcError>;
}

struct ClientCounterGuard(Arc<AtomicUsize>);
impl Drop for ClientCounterGuard {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Bind a `TcpListener` on `(host, port)` with `SO_REUSEADDR` (set by Rust `TcpListener::bind`
/// prior to `bind()`) and `FD_CLOEXEC`.
pub fn bind_reuseaddr_listener(host: &str, port: u16) -> io::Result<TcpListener> {
    TcpListener::bind((host, port))
}

/// Serve HTTP/1.1 & WebSocket connections on an already-bound `TcpListener` until
/// `stop_flag` or `stop_fd` signals shutdown.
pub fn serve_http(
    listener: TcpListener,
    app: Arc<dyn HttpApp>,
    stop_fd: RawFd,
    stop_flag: Arc<AtomicBool>,
) -> io::Result<()> {
    serve_http_multi(vec![listener], app, stop_fd, stop_flag)
}

/// Serve HTTP/1.1 & WebSocket connections across multiple pre-bound `TcpListener`s
/// (e.g. `:7126` + `:4409` + `:4408`) sharing a single `poll()` loop and `HttpApp`.
pub fn serve_http_multi(
    listeners: Vec<TcpListener>,
    app: Arc<dyn HttpApp>,
    stop_fd: RawFd,
    stop_flag: Arc<AtomicBool>,
) -> io::Result<()> {
    if listeners.is_empty() {
        return Ok(());
    }
    for l in &listeners {
        l.set_nonblocking(true)?;
    }
    let active = Arc::new(AtomicUsize::new(0));
    let mut handles: Vec<thread::JoinHandle<()>> = Vec::new();

    while !stop_flag.load(Ordering::Acquire) {
        let mut pfds: Vec<libc::pollfd> = Vec::with_capacity(listeners.len() + 1);
        for l in &listeners {
            pfds.push(libc::pollfd {
                fd: l.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            });
        }
        let stop_idx = if stop_fd >= 0 {
            let idx = pfds.len();
            pfds.push(libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            });
            Some(idx)
        } else {
            None
        };

        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, -1) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            return Err(err);
        }
        if stop_idx
            .map(|i| (pfds[i].revents & libc::POLLIN) != 0)
            .unwrap_or(false)
            || stop_flag.load(Ordering::Acquire)
        {
            stop_flag.store(true, Ordering::SeqCst);
            break;
        }

        for (idx, listener) in listeners.iter().enumerate() {
            if (pfds[idx].revents & libc::POLLIN) == 0 {
                continue;
            }
            loop {
                match listener.accept() {
                    Ok((mut stream, peer_addr)) => {
                        handles.retain(|h| !h.is_finished());
                        let cur = active.fetch_add(1, Ordering::AcqRel) + 1;
                        if cur > MAX_HTTP_CLIENTS {
                            active.fetch_sub(1, Ordering::AcqRel);
                            let _ = stream.write_all(
                                b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 16\r\nConnection: close\r\n\r\nserver too busy\n",
                            );
                            continue;
                        }
                        let guard = ClientCounterGuard(Arc::clone(&active));
                        let app_cl = Arc::clone(&app);
                        let stop_cl = Arc::clone(&stop_flag);
                        let res = thread::Builder::new()
                            .name("k2raker-http".to_string())
                            .stack_size(HTTP_CLIENT_STACK_BYTES)
                            .spawn(move || {
                                let _g = guard;
                                handle_connection(
                                    stream,
                                    peer_addr.ip(),
                                    app_cl,
                                    stop_fd,
                                    stop_cl,
                                );
                            });
                        if let Ok(h) = res {
                            handles.push(h);
                        }
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            }
        }
    }

    stop_flag.store(true, Ordering::SeqCst);
    drop(listeners);
    for h in handles {
        let _ = h.join();
    }
    Ok(())
}

/// Non-blocking `poll()`-backed buffered socket reader supporting pipelined HTTP/1.1
/// keep-alive requests, streaming fixed-length bodies, and `Transfer-Encoding: chunked`.
struct ConnReader {
    fd: RawFd,
    stop_fd: RawFd,
    buf: Vec<u8>,
    pos: usize,
}

impl ConnReader {
    fn new(fd: RawFd, stop_fd: RawFd) -> Self {
        Self {
            fd,
            stop_fd,
            buf: Vec::with_capacity(16 * 1024),
            pos: 0,
        }
    }

    fn buffered(&self) -> &[u8] {
        &self.buf[self.pos..]
    }

    fn consume(&mut self, n: usize) {
        self.pos += n;
        if self.pos >= self.buf.len() {
            self.buf.clear();
            self.pos = 0;
        } else if self.pos >= 32 * 1024 {
            self.buf.drain(..self.pos);
            self.pos = 0;
        }
    }

    fn take_leftover(&mut self) -> Vec<u8> {
        let out = self.buffered().to_vec();
        self.buf.clear();
        self.pos = 0;
        out
    }

    fn fill_more(&mut self, timeout_ms: libc::c_int) -> io::Result<usize> {
        if self.pos > 0 && self.buf.len() > 32 * 1024 {
            self.buf.drain(..self.pos);
            self.pos = 0;
        }
        let mut tmp = [0u8; 16 * 1024];
        loop {
            let n = unsafe {
                libc::read(
                    self.fd,
                    tmp.as_mut_ptr() as *mut libc::c_void,
                    tmp.len(),
                )
            };
            if n > 0 {
                self.buf.extend_from_slice(&tmp[..n as usize]);
                return Ok(n as usize);
            }
            if n == 0 {
                return Ok(0);
            }
            let err = io::Error::last_os_error();
            let raw = err.raw_os_error().unwrap_or(0);
            if raw == libc::EINTR {
                continue;
            }
            if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
                let mut pfds = [
                    libc::pollfd {
                        fd: self.fd,
                        events: libc::POLLIN,
                        revents: 0,
                    },
                    libc::pollfd {
                        fd: self.stop_fd,
                        events: libc::POLLIN,
                        revents: 0,
                    },
                ];
                let nfds: libc::nfds_t = if self.stop_fd >= 0 { 2 } else { 1 };
                let rc = unsafe { libc::poll(pfds.as_mut_ptr(), nfds, timeout_ms) };
                if rc < 0 {
                    if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                        continue;
                    }
                    return Err(io::Error::last_os_error());
                }
                if rc == 0 {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "http read timeout"));
                }
                if self.stop_fd >= 0 && (pfds[1].revents & libc::POLLIN) != 0 {
                    return Err(io::Error::new(io::ErrorKind::Interrupted, "shutting down"));
                }
                continue;
            }
            return Err(err);
        }
    }

    fn read_line_crlf(&mut self, max_len: usize, timeout_ms: libc::c_int) -> io::Result<Vec<u8>> {
        loop {
            let avail = self.buffered();
            if let Some(nl_idx) = memchr::memchr(b'\n', avail) {
                let line = avail[..=nl_idx].to_vec();
                self.consume(nl_idx + 1);
                return Ok(line);
            }
            if avail.len() > max_len {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "line exceeds limit",
                ));
            }
            if self.fill_more(timeout_ms)? == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "unexpected EOF reading line",
                ));
            }
        }
    }
}

enum BodyReader<'a> {
    Fixed {
        conn: &'a mut ConnReader,
        remaining: u64,
    },
    Chunked {
        conn: &'a mut ConnReader,
        chunk_rem: u64,
        need_crlf: bool,
        done: bool,
    },
}

impl<'a> BodyReader<'a> {
    fn read_chunk(&mut self, dst: &mut [u8]) -> io::Result<usize> {
        match self {
            BodyReader::Fixed { conn, remaining } => {
                if *remaining == 0 || dst.is_empty() {
                    return Ok(0);
                }
                if conn.buffered().is_empty() && conn.fill_more(BODY_READ_TIMEOUT_MS)? == 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "truncated HTTP body",
                    ));
                }
                let avail = conn.buffered();
                let take = (avail.len() as u64).min(*remaining).min(dst.len() as u64) as usize;
                dst[..take].copy_from_slice(&avail[..take]);
                conn.consume(take);
                *remaining -= take as u64;
                Ok(take)
            }
            BodyReader::Chunked {
                conn,
                chunk_rem,
                need_crlf,
                done,
            } => {
                if *done || dst.is_empty() {
                    return Ok(0);
                }
                while *chunk_rem == 0 {
                    if *need_crlf {
                        let _ = conn.read_line_crlf(64, BODY_READ_TIMEOUT_MS)?;
                        *need_crlf = false;
                    }
                    let sz_line = conn.read_line_crlf(1024, BODY_READ_TIMEOUT_MS)?;
                    let sz_str = std::str::from_utf8(&sz_line)
                        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "bad chunk hex"))?
                        .trim();
                    let hex_part = sz_str.split(';').next().unwrap_or("").trim();
                    let sz = u64::from_str_radix(hex_part, 16).map_err(|_| {
                        io::Error::new(io::ErrorKind::InvalidData, "invalid chunk size")
                    })?;
                    if sz == 0 {
                        // Consume trailing headers up to blank line
                        loop {
                            let tr = conn.read_line_crlf(4096, BODY_READ_TIMEOUT_MS)?;
                            if tr == b"\r\n" || tr == b"\n" {
                                break;
                            }
                        }
                        *done = true;
                        return Ok(0);
                    }
                    *chunk_rem = sz;
                    *need_crlf = true;
                }
                if conn.buffered().is_empty() && conn.fill_more(BODY_READ_TIMEOUT_MS)? == 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "truncated chunked HTTP body",
                    ));
                }
                let avail = conn.buffered();
                let take = (avail.len() as u64).min(*chunk_rem).min(dst.len() as u64) as usize;
                dst[..take].copy_from_slice(&avail[..take]);
                conn.consume(take);
                *chunk_rem -= take as u64;
                Ok(take)
            }
        }
    }

    fn drain_remaining(&mut self) -> io::Result<()> {
        let mut sink = [0u8; 4096];
        while self.read_chunk(&mut sink)? > 0 {}
        Ok(())
    }
}

struct ParsedHeaders {
    method: String,
    path: String,
    raw_query: String,
    http_10: bool,
    headers: Vec<(String, String)>,
    content_length: Option<u64>,
    is_chunked: bool,
    keep_alive: bool,
}

impl ParsedHeaders {
    fn header(&self, lower_name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k == lower_name)
            .map(|(_, v)| v.as_str())
    }
}

enum ReadHeaderOutcome {
    Eof,
    BadRequest(&'static str),
    Headers(ParsedHeaders),
}

fn read_request_headers(conn: &mut ConnReader) -> ReadHeaderOutcome {
    let finder = memmem::Finder::new(b"\r\n\r\n");
    let lf_finder = memmem::Finder::new(b"\n\n");
    loop {
        let avail = conn.buffered();
        let found = finder
            .find(avail)
            .map(|i| (i, 4usize))
            .or_else(|| lf_finder.find(avail).map(|i| (i, 2usize)));
        if let Some((end_idx, sep_len)) = found {
            let head_bytes = avail[..end_idx].to_vec();
            conn.consume(end_idx + sep_len);
            return parse_header_block(&head_bytes);
        }
        if avail.len() > MAX_HEADER_BYTES {
            return ReadHeaderOutcome::BadRequest("HTTP headers exceed 32 KiB limit");
        }
        match conn.fill_more(KEEPALIVE_IDLE_TIMEOUT_MS) {
            Ok(0) => return ReadHeaderOutcome::Eof,
            Ok(_) => continue,
            Err(_) => return ReadHeaderOutcome::Eof,
        }
    }
}

fn parse_header_block(raw: &[u8]) -> ReadHeaderOutcome {
    let Ok(text) = std::str::from_utf8(raw) else {
        return ReadHeaderOutcome::BadRequest("invalid UTF-8 in HTTP headers");
    };
    let mut lines = text.lines();
    let Some(req_line) = lines.next() else {
        return ReadHeaderOutcome::Eof;
    };
    let mut parts = req_line.trim_end_matches('\r').split_whitespace();
    let Some(method_raw) = parts.next() else {
        return ReadHeaderOutcome::BadRequest("missing HTTP method");
    };
    let Some(target_raw) = parts.next() else {
        return ReadHeaderOutcome::BadRequest("missing HTTP target");
    };
    let version_raw = parts.next().unwrap_or("HTTP/1.1");
    let http_10 = version_raw.eq_ignore_ascii_case("HTTP/1.0");

    let (raw_path, raw_query) = match target_raw.split_once('?') {
        Some((p, q)) => (p.to_string(), q.to_string()),
        None => (target_raw.to_string(), String::new()),
    };

    let mut headers = Vec::with_capacity(12);
    let mut content_length: Option<u64> = None;
    let mut is_chunked = false;
    let mut conn_close = false;
    let mut conn_keepalive = false;

    for line in lines {
        let trimmed = line.trim_end_matches('\r');
        if trimmed.is_empty() {
            continue;
        }
        let Some((k, v)) = trimmed.split_once(':') else {
            continue;
        };
        let key = k.trim().to_ascii_lowercase();
        let val = v.trim().to_string();
        match key.as_str() {
            "content-length" => {
                let Ok(len) = val.parse::<u64>() else {
                    return ReadHeaderOutcome::BadRequest("invalid Content-Length");
                };
                content_length = Some(len);
            }
            "transfer-encoding" => {
                if val
                    .split(',')
                    .any(|t| t.trim().eq_ignore_ascii_case("chunked"))
                {
                    is_chunked = true;
                }
            }
            "connection" => {
                for tok in val.split(',') {
                    let t = tok.trim();
                    if t.eq_ignore_ascii_case("close") {
                        conn_close = true;
                    } else if t.eq_ignore_ascii_case("keep-alive") {
                        conn_keepalive = true;
                    }
                }
            }
            _ => {}
        }
        headers.push((key, val));
    }

    let keep_alive = if conn_close {
        false
    } else if http_10 {
        conn_keepalive
    } else {
        true
    };

    ReadHeaderOutcome::Headers(ParsedHeaders {
        method: method_raw.to_ascii_uppercase(),
        path: raw_path,
        raw_query,
        http_10,
        headers,
        content_length,
        is_chunked,
        keep_alive,
    })
}

fn write_all_blocking(fd: RawFd, stop_fd: RawFd, data: &[u8]) -> io::Result<()> {
    let mut off = 0usize;
    while off < data.len() {
        let n = unsafe {
            libc::write(
                fd,
                data[off..].as_ptr() as *const libc::c_void,
                data.len() - off,
            )
        };
        if n > 0 {
            off += n as usize;
            continue;
        }
        if n == 0 {
            return Err(io::Error::new(io::ErrorKind::WriteZero, "socket write 0"));
        }
        let err = io::Error::last_os_error();
        let raw = err.raw_os_error().unwrap_or(0);
        if raw == libc::EINTR {
            continue;
        }
        if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
            let mut pfds = [
                libc::pollfd {
                    fd,
                    events: libc::POLLOUT,
                    revents: 0,
                },
                libc::pollfd {
                    fd: stop_fd,
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            let nfds: libc::nfds_t = if stop_fd >= 0 { 2 } else { 1 };
            let rc = unsafe { libc::poll(pfds.as_mut_ptr(), nfds, 30_000) };
            if rc <= 0 {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "write timeout"));
            }
            if stop_fd >= 0 && (pfds[1].revents & libc::POLLIN) != 0 {
                return Err(io::Error::new(io::ErrorKind::Interrupted, "shutting down"));
            }
            if (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "peer closed"));
            }
            continue;
        }
        return Err(err);
    }
    Ok(())
}

pub fn http_status_reason(status: u16) -> &'static str {
    match status {
        101 => "Switching Protocols",
        200 => "OK",
        201 => "Created",
        204 => "No Content",
        206 => "Partial Content",
        302 => "Found",
        304 => "Not Modified",
        400 => "Bad Request",
        401 => "Unauthorized",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        409 => "Conflict",
        413 => "Payload Too Large",
        416 => "Range Not Satisfiable",
        422 => "Unprocessable Entity",
        426 => "Upgrade Required",
        500 => "Internal Server Error",
        502 => "Bad Gateway",
        503 => "Service Unavailable",
        _ => "Error",
    }
}

struct CorsHeaders {
    allow_origin: Option<String>,
    allow_credentials: bool,
    vary_origin: bool,
}

fn compute_cors(app: &dyn HttpApp, origin: Option<&str>, client_ip: IpAddr) -> CorsHeaders {
    match origin {
        Some(orig) if !orig.is_empty() => {
            if app.allow_cors_origin(orig, client_ip) {
                CorsHeaders {
                    allow_origin: Some(orig.to_string()),
                    allow_credentials: true,
                    vary_origin: true,
                }
            } else {
                CorsHeaders {
                    allow_origin: None,
                    allow_credentials: false,
                    vary_origin: true,
                }
            }
        }
        _ => CorsHeaders {
            allow_origin: Some("*".to_string()),
            allow_credentials: false,
            vary_origin: false,
        },
    }
}

fn append_cors_headers(buf: &mut String, cors: &CorsHeaders, is_options: bool) {
    if let Some(ref orig) = cors.allow_origin {
        buf.push_str(&format!("Access-Control-Allow-Origin: {orig}\r\n"));
    }
    if cors.allow_credentials {
        buf.push_str("Access-Control-Allow-Credentials: true\r\n");
    }
    if cors.vary_origin {
        buf.push_str("Vary: Origin\r\n");
    }
    buf.push_str("Access-Control-Allow-Methods: GET, POST, PUT, PATCH, DELETE, OPTIONS, HEAD\r\n");
    buf.push_str("Access-Control-Allow-Headers: Content-Type, X-Api-Key, Authorization, Range, If-None-Match, If-Modified-Since, X-Requested-With, Cache-Control\r\n");
    buf.push_str("Access-Control-Expose-Headers: Content-Length, Content-Range, Accept-Ranges, ETag, Location, Content-Disposition\r\n");
    if is_options {
        buf.push_str("Access-Control-Max-Age: 86400\r\n");
    }
}

#[allow(clippy::too_many_arguments)]
fn send_http_response(
    fd: RawFd,
    stop_fd: RawFd,
    status: u16,
    content_type: Option<&str>,
    extra_headers: &[(String, String)],
    cors: &CorsHeaders,
    keep_alive: bool,
    is_head: bool,
    body: &[u8],
) -> io::Result<()> {
    let reason = http_status_reason(status);
    let conn_val = if keep_alive { "keep-alive" } else { "close" };
    let mut head = format!("HTTP/1.1 {status} {reason}\r\nConnection: {conn_val}\r\n");
    append_cors_headers(&mut head, cors, status == 204 && content_type.is_none());
    if let Some(ct) = content_type {
        head.push_str(&format!("Content-Type: {ct}\r\n"));
    }
    for (k, v) in extra_headers {
        head.push_str(&format!("{k}: {v}\r\n"));
    }
    if status != 204 && status != 304 {
        head.push_str(&format!("Content-Length: {}\r\n", body.len()));
    }
    head.push_str("\r\n");
    write_all_blocking(fd, stop_fd, head.as_bytes())?;
    if !is_head && status != 204 && status != 304 && !body.is_empty() {
        write_all_blocking(fd, stop_fd, body)?;
    }
    Ok(())
}

fn send_json_error(
    fd: RawFd,
    stop_fd: RawFd,
    err: &RpcError,
    cors: &CorsHeaders,
    keep_alive: bool,
) -> io::Result<()> {
    let payload = json!({
        "error": {
            "code": err.code,
            "message": err.message,
        }
    });
    let body = serde_json::to_vec(&payload).unwrap_or_default();
    send_http_response(
        fd,
        stop_fd,
        err.http_status,
        Some("application/json; charset=UTF-8"),
        &[],
        cors,
        keep_alive,
        false,
        &body,
    )
}

fn is_public_endpoint(method: &str, path: &str) -> bool {
    if method == "OPTIONS" {
        return true;
    }
    matches!(
        (method, path),
        ("GET", "/")
            | ("HEAD", "/")
            | ("GET", "/access/info")
            | ("GET", "/server/redirect")
    )
}

const RESERVED_SERVER_FILES_ENDPOINTS: &[&str] = &[
    "list",
    "roots",
    "directory",
    "metadata",
    "metascan",
    "thumbnails",
    "move",
    "copy",
    "delete_file",
    "upload",
    "rollover_logs",
    "zip",
];

/// Map `/server/files/...` download or delete path to `(root, decoded_rel_path)` when it refers to
/// a concrete file rather than a reserved API sub-endpoint.
fn match_server_file_route(path: &str) -> Option<(String, String)> {
    let tail = path.strip_prefix("/server/files/")?;
    if tail.is_empty() {
        return None;
    }
    if tail == "klippy.log" || tail == "moonraker.log" {
        return Some(("logs".to_string(), tail.to_string()));
    }
    let (raw_root, raw_rel) = tail.split_once('/')?;
    if raw_root.is_empty() || raw_rel.is_empty() {
        return None;
    }
    if RESERVED_SERVER_FILES_ENDPOINTS.contains(&raw_root) {
        return None;
    }
    let root = percent_decode(raw_root, false);
    let mut decoded_segs = Vec::new();
    for seg in raw_rel.split('/') {
        if seg.is_empty() {
            continue;
        }
        decoded_segs.push(percent_decode(seg, false));
    }
    if decoded_segs.is_empty() {
        return None;
    }
    Some((root, decoded_segs.join("/")))
}

fn handle_connection(
    stream: TcpStream,
    tcp_peer_ip: IpAddr,
    app: Arc<dyn HttpApp>,
    stop_fd: RawFd,
    stop_flag: Arc<AtomicBool>,
) {
    let _ = stream.set_nodelay(true);
    if stream.set_nonblocking(true).is_err() {
        return;
    }
    let fd = stream.as_raw_fd();
    let mut conn = ConnReader::new(fd, stop_fd);

    while !stop_flag.load(Ordering::Acquire) {
        let hdrs = match read_request_headers(&mut conn) {
            ReadHeaderOutcome::Eof => break,
            ReadHeaderOutcome::BadRequest(msg) => {
                let err = RpcError::bad_request(msg);
                let cors = CorsHeaders {
                    allow_origin: Some("*".to_string()),
                    allow_credentials: false,
                    vary_origin: false,
                };
                let _ = send_json_error(fd, stop_fd, &err, &cors, false);
                break;
            }
            ReadHeaderOutcome::Headers(h) => h,
        };

        let client_ip = resolve_client_ip(tcp_peer_ip, &hdrs.headers);
        let cors = compute_cors(&*app, hdrs.header("origin"), client_ip);
        let _ = hdrs.http_10;

        // 0a. Public `/webcam` & `/webcam/*` reverse proxy to `k2cam` (`127.0.0.1:8080`)
        if is_webcam_proxy_path(&hdrs.path) {
            let body_bytes = match read_bounded_body(&mut conn, &hdrs, fd, stop_fd, &cors) {
                Some(b) => b,
                None => break,
            };
            let peer_norm = normalize_ip(tcp_peer_ip);
            if handle_webcam_proxy(
                fd,
                stop_fd,
                &hdrs,
                &body_bytes,
                client_ip,
                peer_norm,
                app.k2cam_upstream(),
                &cors,
            )
            .is_err()
                || !hdrs.keep_alive
            {
                break;
            }
            continue;
        }

        // 1. OPTIONS CORS preflight
        if hdrs.method == "OPTIONS" {
            if send_http_response(fd, stop_fd, 204, None, &[], &cors, hdrs.keep_alive, false, &[])
                .is_err()
                || !hdrs.keep_alive
            {
                break;
            }
            continue;
        }

        // 0b. Public static Mainsail SPA + pre-compressed `.gz` asset serving
        if let Some(ui_dir) = app.ui_root() {
            if (hdrs.method == "GET" || hdrs.method == "HEAD") && !is_api_or_ws_path(&hdrs.path) {
                if read_bounded_body(&mut conn, &hdrs, fd, stop_fd, &cors).is_none() {
                    break;
                }
                if handle_static_ui(fd, stop_fd, &hdrs, ui_dir, &cors).is_err()
                    || !hdrs.keep_alive
                {
                    break;
                }
                continue;
            }
        }

        // Extract query auth tokens if present
        let query_pairs = if hdrs.raw_query.is_empty() {
            Vec::new()
        } else {
            parse_query_pairs(&hdrs.raw_query)
        };
        let oneshot_q = query_pairs
            .iter()
            .find(|(k, _)| k == "oneshot")
            .and_then(|(_, v)| v.as_deref());
        let token_q = query_pairs
            .iter()
            .find(|(k, _)| k == "token" || k == "access_token")
            .and_then(|(_, v)| v.as_deref());
        let api_key_hdr = hdrs.header("x-api-key").or(token_q);
        let bearer_hdr = hdrs.header("authorization").and_then(|v| {
            v.strip_prefix("Bearer ")
                .or_else(|| v.strip_prefix("bearer "))
                .map(str::trim)
        });

        let req_auth = RequestAuth {
            client_ip,
            api_key: api_key_hdr,
            oneshot_token: oneshot_q,
            bearer_token: bearer_hdr,
        };
        let authorized = app.is_authorized(&req_auth);

        if !is_public_endpoint(&hdrs.method, &hdrs.path) && !authorized {
            // Drain small body if keep_alive, otherwise close connection cleanly
            let err = RpcError::unauthorized("Unauthorized");
            let _ = send_json_error(fd, stop_fd, &err, &cors, false);
            break;
        }

        // 2. WebSocket upgrade on GET /websocket
        if hdrs.method == "GET"
            && (hdrs.path == "/websocket" || hdrs.path == "/websocket/")
        {
            let upgrade_ok = hdrs
                .header("upgrade")
                .map(|u| u.eq_ignore_ascii_case("websocket"))
                .unwrap_or(false);
            let conn_upgrade_ok = hdrs
                .header("connection")
                .map(|c| {
                    c.split(',')
                        .any(|t| t.trim().eq_ignore_ascii_case("upgrade"))
                })
                .unwrap_or(false);
            let ws_ver_ok = hdrs
                .header("sec-websocket-version")
                .map(|v| v.trim() == "13")
                .unwrap_or(true);
            if !ws_ver_ok {
                let extra = [("Sec-WebSocket-Version".to_string(), "13".to_string())];
                let _ = send_http_response(
                    fd,
                    stop_fd,
                    426,
                    Some("text/plain; charset=UTF-8"),
                    &extra,
                    &cors,
                    false,
                    false,
                    b"Upgrade Required",
                );
                break;
            }
            let Some(ws_key) = hdrs.header("sec-websocket-key").filter(|k| !k.is_empty()) else {
                let err = RpcError::bad_request("Missing Sec-WebSocket-Key");
                let _ = send_json_error(fd, stop_fd, &err, &cors, false);
                break;
            };
            if !upgrade_ok || !conn_upgrade_ok {
                let err = RpcError::bad_request("Invalid WebSocket Upgrade headers");
                let _ = send_json_error(fd, stop_fd, &err, &cors, false);
                break;
            }
            let ws_key_owned = ws_key.to_string();
            let leftover = conn.take_leftover();
            let (ws_hub, ws_disp) = app.ws_upgrade_target();
            let _ = ws_hub.upgrade_and_serve(
                stream,
                client_ip,
                &ws_key_owned,
                &leftover,
                ws_disp,
                stop_fd,
                &stop_flag,
            );
            return;
        }

        // 3. Streaming multipart/form-data upload:
        //    POST /server/files/upload  and  POST /api/files/local
        if hdrs.method == "POST"
            && (hdrs.path == "/server/files/upload" || hdrs.path == "/api/files/local")
        {
            let is_octoprint = hdrs.path == "/api/files/local";
            let keep = handle_streaming_upload(
                fd,
                stop_fd,
                &mut conn,
                &hdrs,
                &*app,
                &cors,
                is_octoprint,
            );
            if !keep || !hdrs.keep_alive {
                break;
            }
            continue;
        }

        // 4. Streaming file download (GET / HEAD) and DELETE on `/server/files/<root>/<path..>`
        if let Some((file_root, file_rel)) = match_server_file_route(&hdrs.path) {
            if hdrs.method == "GET" || hdrs.method == "HEAD" {
                let is_head = hdrs.method == "HEAD";
                if handle_streaming_download(
                    fd,
                    stop_fd,
                    &hdrs,
                    &*app,
                    &cors,
                    &file_root,
                    &file_rel,
                    is_head,
                )
                .is_err()
                    || !hdrs.keep_alive
                {
                    break;
                }
                continue;
            } else if hdrs.method == "DELETE" {
                match app.delete_file_path(&file_root, &file_rel) {
                    Ok(val) => {
                        let resp = HttpRestResponse::json_wrapped(val);
                        if send_http_response(
                            fd,
                            stop_fd,
                            resp.status,
                            Some(resp.content_type),
                            &resp.extra_headers,
                            &cors,
                            hdrs.keep_alive,
                            false,
                            &resp.body,
                        )
                        .is_err()
                            || !hdrs.keep_alive
                        {
                            break;
                        }
                    }
                    Err(err) => {
                        if send_json_error(fd, stop_fd, &err, &cors, hdrs.keep_alive).is_err()
                            || !hdrs.keep_alive
                        {
                            break;
                        }
                    }
                }
                continue;
            }
        }

        // 5. Read bounded non-upload request body (if any)
        let mut body_bytes = Vec::new();
        if hdrs.is_chunked {
            let mut br = BodyReader::Chunked {
                conn: &mut conn,
                chunk_rem: 0,
                need_crlf: false,
                done: false,
            };
            let mut chunk = [0u8; 8192];
            let mut too_big = false;
            loop {
                match br.read_chunk(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => {
                        if (body_bytes.len() as u64) + (n as u64) > MAX_JSON_BODY_BYTES {
                            too_big = true;
                            break;
                        }
                        body_bytes.extend_from_slice(&chunk[..n]);
                    }
                    Err(_) => return,
                }
            }
            if too_big {
                let err = RpcError::payload_too_large("Request body exceeds 4 MiB limit");
                let _ = send_json_error(fd, stop_fd, &err, &cors, false);
                break;
            }
        } else if let Some(clen) = hdrs.content_length {
            if clen > MAX_JSON_BODY_BYTES {
                let err = RpcError::payload_too_large("Request body exceeds 4 MiB limit");
                let _ = send_json_error(fd, stop_fd, &err, &cors, false);
                break;
            }
            if clen > 0 {
                body_bytes.reserve(clen as usize);
                let mut br = BodyReader::Fixed {
                    conn: &mut conn,
                    remaining: clen,
                };
                let mut chunk = [0u8; 8192];
                loop {
                    match br.read_chunk(&mut chunk) {
                        Ok(0) => break,
                        Ok(n) => body_bytes.extend_from_slice(&chunk[..n]),
                        Err(_) => return,
                    }
                }
            }
        }

        // 6. Welcome page on GET / HEAD `/`
        if (hdrs.method == "GET" || hdrs.method == "HEAD") && hdrs.path == "/" {
            let status_txt = if authorized {
                "Your device is authorized to access Moonraker's API."
            } else {
                "Your device is not authorized to access Moonraker's API."
            };
            let html = format!(
                "<!doctype html><html><head><meta charset=\"utf-8\"><title>k2raker</title></head>\
                 <body><h1>Welcome to Moonraker ({})</h1><p>{status_txt}</p></body></html>",
                crate::MOONRAKER_VERSION
            );
            if send_http_response(
                fd,
                stop_fd,
                200,
                Some("text/html; charset=UTF-8"),
                &[],
                &cors,
                hdrs.keep_alive,
                hdrs.method == "HEAD",
                html.as_bytes(),
            )
            .is_err()
                || !hdrs.keep_alive
            {
                break;
            }
            continue;
        }

        // 7. Redirect handler on GET `/server/redirect`
        if hdrs.method == "GET" && hdrs.path == "/server/redirect" {
            let url_opt = query_pairs
                .iter()
                .find(|(k, _)| k == "url")
                .and_then(|(_, v)| v.clone());
            let Some(url) = url_opt else {
                let err = RpcError::bad_request("No url argument provided");
                let _ = send_json_error(fd, stop_fd, &err, &cors, hdrs.keep_alive);
                if !hdrs.keep_alive {
                    break;
                }
                continue;
            };
            if !app.allow_cors_origin(url.trim_end_matches('/'), client_ip) {
                let err = RpcError::bad_request(format!("Unauthorized URL redirect: {url}"));
                let _ = send_json_error(fd, stop_fd, &err, &cors, hdrs.keep_alive);
                if !hdrs.keep_alive {
                    break;
                }
                continue;
            }
            let extra = [("Location".to_string(), url)];
            if send_http_response(
                fd,
                stop_fd,
                302,
                None,
                &extra,
                &cors,
                hdrs.keep_alive,
                false,
                &[],
            )
            .is_err()
                || !hdrs.keep_alive
            {
                break;
            }
            continue;
        }

        // 8. Delegate all other REST & `/server/jsonrpc` routes to `app.handle_rest`
        let ct = hdrs.header("content-type").unwrap_or("");
        let is_head = hdrs.method == "HEAD";
        let effective_method = if is_head { "GET" } else { hdrs.method.as_str() };
        match app.handle_rest(
            effective_method,
            &hdrs.path,
            &hdrs.raw_query,
            ct,
            &body_bytes,
            client_ip,
            authorized,
        ) {
            Ok(resp) => {
                if send_http_response(
                    fd,
                    stop_fd,
                    resp.status,
                    Some(resp.content_type),
                    &resp.extra_headers,
                    &cors,
                    hdrs.keep_alive,
                    is_head,
                    &resp.body,
                )
                .is_err()
                    || !hdrs.keep_alive
                {
                    break;
                }
            }
            Err(err) => {
                if send_json_error(fd, stop_fd, &err, &cors, hdrs.keep_alive).is_err()
                    || !hdrs.keep_alive
                {
                    break;
                }
            }
        }
    }
}

fn extract_multipart_boundary(content_type: &str) -> Option<String> {
    let mut parts = content_type.split(';');
    let mime = parts.next()?.trim();
    if !mime.eq_ignore_ascii_case("multipart/form-data") {
        return None;
    }
    for param in parts {
        let Some((k, v)) = param.trim().split_once('=') else {
            continue;
        };
        if k.trim().eq_ignore_ascii_case("boundary") {
            let mut b = v.trim();
            if b.len() >= 2 && b.starts_with('"') && b.ends_with('"') {
                b = &b[1..b.len() - 1];
            }
            if !b.is_empty() && b.len() <= 200 {
                return Some(b.to_string());
            }
        }
    }
    None
}

fn parse_content_disposition(hdr_block: &str) -> (Option<String>, Option<String>) {
    let mut field_name = None;
    let mut filename = None;
    for line in hdr_block.lines() {
        let trimmed = line.trim_end_matches('\r');
        let Some((k, v)) = trimmed.split_once(':') else {
            continue;
        };
        if !k.trim().eq_ignore_ascii_case("content-disposition") {
            continue;
        }
        for part in v.split(';') {
            let Some((pk, pv)) = part.trim().split_once('=') else {
                continue;
            };
            let pk = pk.trim();
            let mut val = pv.trim();
            if val.len() >= 2 && val.starts_with('"') && val.ends_with('"') {
                val = &val[1..val.len() - 1];
            }
            if pk.eq_ignore_ascii_case("name") {
                field_name = Some(val.to_string());
            } else if pk.eq_ignore_ascii_case("filename") {
                // Strip any client-side Windows/Unix path prefixes (`C:\dir\foo.gcode` -> `foo.gcode`)
                let base = val.rsplit(&['/', '\\'][..]).next().unwrap_or(val);
                filename = Some(base.to_string());
            } else if pk.eq_ignore_ascii_case("filename*") {
                if let Some(enc) = val
                    .strip_prefix("UTF-8''")
                    .or_else(|| val.strip_prefix("utf-8''"))
                {
                    let dec = percent_decode(enc, false);
                    let base = dec.rsplit(&['/', '\\'][..]).next().unwrap_or(&dec);
                    filename = Some(base.to_string());
                }
            }
        }
    }
    (field_name, filename)
}

fn parse_bool_form(s: &str) -> bool {
    matches!(
        s.trim().to_ascii_lowercase().as_str(),
        "true" | "1" | "yes" | "on"
    )
}

/// Constant-memory (`64 KiB` chunked) streaming `multipart/form-data` upload handler.
/// Returns `true` if connection framing remains intact for keep-alive, `false` to close.
fn handle_streaming_upload(
    fd: RawFd,
    stop_fd: RawFd,
    conn: &mut ConnReader,
    hdrs: &ParsedHeaders,
    app: &dyn HttpApp,
    cors: &CorsHeaders,
    is_octoprint: bool,
) -> bool {
    let max_bytes = app.max_upload_bytes();
    if let Some(clen) = hdrs.content_length {
        // Allow 64 KiB overhead for multipart headers/boundaries above max_upload_bytes
        if clen > max_bytes.saturating_add(64 * 1024) {
            let err = RpcError::payload_too_large(format!(
                "Upload exceeds max_upload_size ({max_bytes} bytes)"
            ));
            let _ = send_json_error(fd, stop_fd, &err, cors, false);
            return false;
        }
    }

    let ct = hdrs.header("content-type").unwrap_or("");
    let Some(boundary) = extract_multipart_boundary(ct) else {
        let err = RpcError::bad_request("Expected Content-Type: multipart/form-data; boundary=...");
        let _ = send_json_error(fd, stop_fd, &err, cors, false);
        return false;
    };

    let mut body = if hdrs.is_chunked {
        BodyReader::Chunked {
            conn,
            chunk_rem: 0,
            need_crlf: false,
            done: false,
        }
    } else if let Some(clen) = hdrs.content_length {
        BodyReader::Fixed {
            conn,
            remaining: clen,
        }
    } else {
        let err = RpcError::bad_request("Missing Content-Length or Transfer-Encoding: chunked");
        let _ = send_json_error(fd, stop_fd, &err, cors, false);
        return false;
    };

    struct TempGuard(Option<PathBuf>);
    impl Drop for TempGuard {
        fn drop(&mut self) {
            if let Some(ref p) = self.0 {
                let _ = fs::remove_file(p);
            }
        }
    }

    let mut temp_guard = TempGuard(None);
    let mut temp_file: Option<File> = None;
    let mut file_size: u64 = 0;
    let mut sha256 = Sha256::new();
    let mut multipart_filename: Option<String> = None;

    let mut root_field: Option<String> = None;
    let mut path_field: Option<String> = None;
    let mut checksum_field: Option<String> = None;
    let mut print_field: Option<String> = None;
    let mut select_field: Option<String> = None;

    let first_delim = format!("--{boundary}");
    let next_delim = format!("\r\n--{boundary}");
    let delim_finder = memmem::Finder::new(next_delim.as_bytes());
    let hdr_end_finder = memmem::Finder::new(b"\r\n\r\n");

    let mut win: Vec<u8> = Vec::with_capacity(STREAM_CHUNK_BYTES * 2);
    let mut read_buf = vec![0u8; STREAM_CHUNK_BYTES];
    let mut eof = false;

    let fill_win = |win: &mut Vec<u8>,
                    body: &mut BodyReader<'_>,
                    eof: &mut bool,
                    read_buf: &mut [u8]|
     -> io::Result<()> {
        if *eof {
            return Ok(());
        }
        let n = body.read_chunk(read_buf)?;
        if n == 0 {
            *eof = true;
        } else {
            win.extend_from_slice(&read_buf[..n]);
        }
        Ok(())
    };

    // 1. Locate initial `--<boundary>\r\n`
    let first_finder = memmem::Finder::new(first_delim.as_bytes());
    loop {
        if let Some(idx) = first_finder.find(&win) {
            let after = idx + first_delim.len();
            if win.len() >= after + 2 {
                if &win[after..after + 2] == b"--" {
                    let err = RpcError::bad_request("Empty multipart upload");
                    let _ = send_json_error(fd, stop_fd, &err, cors, false);
                    return false;
                }
                let skip = if &win[after..after + 2] == b"\r\n" {
                    after + 2
                } else if win[after] == b'\n' {
                    after + 1
                } else {
                    let err = RpcError::bad_request("Malformed multipart preamble");
                    let _ = send_json_error(fd, stop_fd, &err, cors, false);
                    return false;
                };
                win.drain(..skip);
                break;
            }
        }
        if eof || win.len() > 16 * 1024 {
            let err = RpcError::bad_request("Initial multipart boundary not found");
            let _ = send_json_error(fd, stop_fd, &err, cors, false);
            return false;
        }
        if fill_win(&mut win, &mut body, &mut eof, &mut read_buf).is_err() {
            return false;
        }
    }

    // 2. Stream each multipart part in constant memory
    loop {
        // Read part headers up to `\r\n\r\n`
        let hdr_end = loop {
            if let Some(pos) = hdr_end_finder.find(&win) {
                break pos;
            }
            if eof || win.len() > 16 * 1024 {
                let err = RpcError::bad_request("Malformed multipart part headers");
                let _ = send_json_error(fd, stop_fd, &err, cors, false);
                return false;
            }
            if fill_win(&mut win, &mut body, &mut eof, &mut read_buf).is_err() {
                return false;
            }
        };
        let hdr_str = String::from_utf8_lossy(&win[..hdr_end]).into_owned();
        win.drain(..hdr_end + 4);

        let (field_opt, fname_opt) = parse_content_disposition(&hdr_str);
        let field_name = field_opt.unwrap_or_default();
        let is_file_part = field_name == "file" || fname_opt.is_some();

        if is_file_part && temp_file.is_none() {
            match app.create_upload_temp() {
                Ok((f, p)) => {
                    temp_guard.0 = Some(p);
                    temp_file = Some(f);
                    multipart_filename = fname_opt;
                }
                Err(err) => {
                    let _ = send_json_error(fd, stop_fd, &err, cors, false);
                    return false;
                }
            }
        }

        let mut field_buf: Vec<u8> = Vec::new();
        let tail_keep = next_delim.len() + 4;

        let is_final_part = loop {
            if let Some(pos) = delim_finder.find(&win) {
                let after = pos + next_delim.len();
                if win.len() < after + 2 && !eof {
                    if fill_win(&mut win, &mut body, &mut eof, &mut read_buf).is_err() {
                        return false;
                    }
                    continue;
                }
                // Write final slice `[..pos]` of this part
                let chunk_slice = &win[..pos];
                if is_file_part {
                    if let Some(ref mut tf) = temp_file {
                        file_size = file_size.saturating_add(chunk_slice.len() as u64);
                        if file_size > max_bytes {
                            let err = RpcError::payload_too_large(format!(
                                "Uploaded file exceeds max_upload_size ({max_bytes} bytes)"
                            ));
                            let _ = send_json_error(fd, stop_fd, &err, cors, false);
                            return false;
                        }
                        if let Err(e) = tf.write_all(chunk_slice) {
                            let err = RpcError::internal(format!("Failed writing upload: {e}"));
                            let _ = send_json_error(fd, stop_fd, &err, cors, false);
                            return false;
                        }
                        sha256.update(chunk_slice);
                    }
                } else if field_buf.len() + chunk_slice.len() <= 8192 {
                    field_buf.extend_from_slice(chunk_slice);
                }

                let rem_after = &win[after..];
                if rem_after.starts_with(b"--") {
                    win.clear();
                    break true;
                } else if rem_after.starts_with(b"\r\n") {
                    win.drain(..after + 2);
                    break false;
                } else if rem_after.starts_with(b"\n") {
                    win.drain(..after + 1);
                    break false;
                } else {
                    let err = RpcError::bad_request("Malformed multipart boundary suffix");
                    let _ = send_json_error(fd, stop_fd, &err, cors, false);
                    return false;
                }
            }

            if eof {
                let err = RpcError::bad_request("Truncated multipart upload (missing end boundary)");
                let _ = send_json_error(fd, stop_fd, &err, cors, false);
                return false;
            }

            if win.len() > tail_keep {
                let safe_len = win.len() - tail_keep;
                let chunk_slice = &win[..safe_len];
                if is_file_part {
                    if let Some(ref mut tf) = temp_file {
                        file_size = file_size.saturating_add(chunk_slice.len() as u64);
                        if file_size > max_bytes {
                            let err = RpcError::payload_too_large(format!(
                                "Uploaded file exceeds max_upload_size ({max_bytes} bytes)"
                            ));
                            let _ = send_json_error(fd, stop_fd, &err, cors, false);
                            return false;
                        }
                        if let Err(e) = tf.write_all(chunk_slice) {
                            let err = RpcError::internal(format!("Failed writing upload: {e}"));
                            let _ = send_json_error(fd, stop_fd, &err, cors, false);
                            return false;
                        }
                        sha256.update(chunk_slice);
                    }
                } else if field_buf.len() + chunk_slice.len() <= 8192 {
                    field_buf.extend_from_slice(chunk_slice);
                }
                win.drain(..safe_len);
            }

            if fill_win(&mut win, &mut body, &mut eof, &mut read_buf).is_err() {
                return false;
            }
        };

        if !is_file_part {
            let val_str = String::from_utf8_lossy(&field_buf).trim().to_string();
            match field_name.as_str() {
                "root" if !val_str.is_empty() => root_field = Some(val_str),
                "path" if !val_str.is_empty() => path_field = Some(val_str),
                "checksum" if !val_str.is_empty() => checksum_field = Some(val_str),
                "print" if !val_str.is_empty() => print_field = Some(val_str),
                "select" if !val_str.is_empty() => select_field = Some(val_str),
                _ => {}
            }
        }

        if is_final_part {
            break;
        }
    }

    // Drain any trailing epilogue bytes in the HTTP body so keep-alive stays aligned
    if body.drain_remaining().is_err() {
        return false;
    }

    let Some(tf) = temp_file.take() else {
        let err = RpcError::bad_request("Missing 'file' part in multipart upload");
        let _ = send_json_error(fd, stop_fd, &err, cors, true);
        return true;
    };
    if let Err(e) = tf.sync_all() {
        let err = RpcError::internal(format!("Failed to sync uploaded file: {e}"));
        let _ = send_json_error(fd, stop_fd, &err, cors, true);
        return true;
    }
    advise_dontneed(tf.as_raw_fd());
    drop(tf);

    let filename = multipart_filename
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "upload.gcode".to_string());
    let calc_sha256 = sha256.finalize_hex();

    if let Some(ref expected) = checksum_field {
        let exp_lower = expected.trim().to_ascii_lowercase();
        if exp_lower != calc_sha256 {
            // temp_guard Drop removes the temporary file automatically!
            let err = RpcError::new(
                422,
                422,
                format!("File checksum mismatch: expected {exp_lower}, calculated {calc_sha256}"),
            );
            let _ = send_json_error(fd, stop_fd, &err, cors, true);
            return true;
        }
    }

    // Disarm temp_guard ONLY on handoff to finalize_upload (which moves or cleans up tmp_file_path)
    let tmp_path = temp_guard.0.take().unwrap();
    let upload_req = UploadRequest {
        is_octoprint,
        root: root_field.unwrap_or_else(|| "gcodes".to_string()),
        path: path_field,
        filename,
        tmp_file_path: tmp_path.clone(),
        size_bytes: file_size,
        sha256_hex: calc_sha256,
        start_print: print_field.as_deref().map(parse_bool_form).unwrap_or(false),
        select: select_field.as_deref().map(parse_bool_form).unwrap_or(false),
    };

    match app.finalize_upload(upload_req) {
        Ok(res_val) => {
            let _ = fs::remove_file(&tmp_path);
            let host = hdrs.header("host").unwrap_or("127.0.0.1:7126");
            let scheme = hdrs.header("x-scheme").unwrap_or("http");
            let loc_prefix = if is_octoprint {
                "api/files/moonraker"
            } else {
                "server/files"
            };
            let mut extra = Vec::new();
            if let Some(item) = res_val.get("item") {
                if let (Some(r), Some(p)) = (
                    item.get("root").and_then(|v| v.as_str()),
                    item.get("path").and_then(|v| v.as_str()),
                ) {
                    let encoded = percent_encode_path(p);
                    let location = format!("{scheme}://{host}/{loc_prefix}/{r}/{encoded}");
                    extra.push(("Location".to_string(), location));
                }
            }
            let out_bytes = serde_json::to_vec(&res_val).unwrap_or_default();
            send_http_response(
                fd,
                stop_fd,
                201,
                Some("application/json; charset=UTF-8"),
                &extra,
                cors,
                hdrs.keep_alive,
                false,
                &out_bytes,
            )
            .is_ok()
        }
        Err(err) => {
            let _ = fs::remove_file(&tmp_path);
            send_json_error(fd, stop_fd, &err, cors, hdrs.keep_alive).is_ok()
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ByteRangeOutcome {
    Full,
    Partial { start: u64, end: u64 },
    NotSatisfiable,
}

/// Parse RFC 7233 single-range `Range: bytes=...` against a `u64` file size.
pub fn parse_byte_range(range_hdr: &str, total_size: u64) -> ByteRangeOutcome {
    let trimmed = range_hdr.trim();
    let Some(spec) = trimmed.strip_prefix("bytes=") else {
        return ByteRangeOutcome::Full;
    };
    // Multi-range requests fall back to full 200 OK per RFC 7233 §4.1
    if spec.contains(',') {
        return ByteRangeOutcome::Full;
    }
    let Some((lhs, rhs)) = spec.trim().split_once('-') else {
        return ByteRangeOutcome::NotSatisfiable;
    };
    let lhs = lhs.trim();
    let rhs = rhs.trim();

    if lhs.is_empty() {
        // Suffix byte-range: `bytes=-suffix`
        let Ok(suffix) = rhs.parse::<u64>() else {
            return ByteRangeOutcome::NotSatisfiable;
        };
        if suffix == 0 || total_size == 0 {
            return ByteRangeOutcome::NotSatisfiable;
        }
        let start = total_size.saturating_sub(suffix);
        ByteRangeOutcome::Partial {
            start,
            end: total_size - 1,
        }
    } else if rhs.is_empty() {
        // Open-ended range: `bytes=start-`
        let Ok(start) = lhs.parse::<u64>() else {
            return ByteRangeOutcome::NotSatisfiable;
        };
        if start >= total_size {
            return ByteRangeOutcome::NotSatisfiable;
        }
        ByteRangeOutcome::Partial {
            start,
            end: total_size - 1,
        }
    } else {
        // Explicit range: `bytes=start-end`
        let (Ok(start), Ok(end_req)) = (lhs.parse::<u64>(), rhs.parse::<u64>()) else {
            return ByteRangeOutcome::NotSatisfiable;
        };
        if start > end_req || start >= total_size {
            return ByteRangeOutcome::NotSatisfiable;
        }
        ByteRangeOutcome::Partial {
            start,
            end: end_req.min(total_size - 1),
        }
    }
}

pub fn guess_content_type(path: &Path) -> &'static str {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "gcode" | "gco" | "g" | "cfg" | "conf" | "log" | "txt" | "md" | "ini" => {
            "text/plain; charset=utf-8"
        }
        "json" => "application/json; charset=utf-8",
        "png" => "image/png",
        "jpg" | "jpeg" => "image/jpeg",
        "webp" => "image/webp",
        "svg" => "image/svg+xml",
        "gif" => "image/gif",
        "html" | "htm" => "text/html; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "js" | "mjs" => "application/javascript; charset=utf-8",
        _ => "application/octet-stream",
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_streaming_download(
    fd: RawFd,
    stop_fd: RawFd,
    hdrs: &ParsedHeaders,
    app: &dyn HttpApp,
    cors: &CorsHeaders,
    root: &str,
    rel_path: &str,
    is_head: bool,
) -> io::Result<()> {
    let disk_path = match app.resolve_download_file(root, rel_path) {
        Ok(p) => p,
        Err(err) => return send_json_error(fd, stop_fd, &err, cors, hdrs.keep_alive),
    };

    let mut file = match File::open(&disk_path) {
        Ok(f) => f,
        Err(e) => {
            let err = RpcError::from(e);
            return send_json_error(fd, stop_fd, &err, cors, hdrs.keep_alive);
        }
    };
    let meta = match file.metadata() {
        Ok(m) => m,
        Err(e) => {
            let err = RpcError::from(e);
            return send_json_error(fd, stop_fd, &err, cors, hdrs.keep_alive);
        }
    };
    if !meta.is_file() {
        let err = RpcError::not_found("Requested path is not a regular file");
        return send_json_error(fd, stop_fd, &err, cors, hdrs.keep_alive);
    }

    let total_size: u64 = meta.len();
    let mtime_ns: u128 = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let etag = format!("\"{mtime_ns:x}-{total_size:x}\"");
    let content_type = guess_content_type(&disk_path);

    if hdrs.header("range").is_none() {
        if let Some(inm) = hdrs.header("if-none-match") {
            if inm.split(',').any(|t| t.trim() == etag || t.trim() == "*") {
                let extra = [
                    ("ETag".to_string(), etag),
                    ("Accept-Ranges".to_string(), "bytes".to_string()),
                ];
                return send_http_response(
                    fd,
                    stop_fd,
                    304,
                    None,
                    &extra,
                    cors,
                    hdrs.keep_alive,
                    true,
                    &[],
                );
            }
        }
    }

    let range_outcome = match hdrs.header("range") {
        Some(r) => parse_byte_range(r, total_size),
        None => ByteRangeOutcome::Full,
    };

    let (status, start, send_len, content_range) = match range_outcome {
        ByteRangeOutcome::NotSatisfiable => {
            let extra = [(
                "Content-Range".to_string(),
                format!("bytes */{total_size}"),
            )];
            return send_http_response(
                fd,
                stop_fd,
                416,
                Some("text/plain; charset=UTF-8"),
                &extra,
                cors,
                hdrs.keep_alive,
                is_head,
                b"Requested Range Not Satisfiable",
            );
        }
        ByteRangeOutcome::Full => (200u16, 0u64, total_size, None),
        ByteRangeOutcome::Partial { start, end } => (
            206u16,
            start,
            end - start + 1,
            Some(format!("bytes {start}-{end}/{total_size}")),
        ),
    };

    let conn_val = if hdrs.keep_alive {
        "keep-alive"
    } else {
        "close"
    };
    let mut head = format!(
        "HTTP/1.1 {status} {}\r\n\
         Connection: {conn_val}\r\n\
         Content-Type: {content_type}\r\n\
         Accept-Ranges: bytes\r\n\
         ETag: {etag}\r\n\
         Content-Length: {send_len}\r\n",
        http_status_reason(status)
    );
    if let Some(cr) = content_range {
        head.push_str(&format!("Content-Range: {cr}\r\n"));
    }
    append_cors_headers(&mut head, cors, false);
    head.push_str("\r\n");

    write_all_blocking(fd, stop_fd, head.as_bytes())?;
    if is_head || send_len == 0 {
        return Ok(());
    }

    let stream_res = sendfile_range_blocking(fd, stop_fd, &mut file, start, send_len);
    if total_size >= DONTNEED_THRESHOLD_BYTES {
        advise_dontneed(file.as_raw_fd());
    }
    stream_res
}

/// Best-effort `posix_fadvise(..., POSIX_FADV_DONTNEED)` so large streaming file uploads
/// and downloads never evict resident `k2bin` / `helix-screen` pages on 512 MiB ARMv7.
#[inline]
fn advise_dontneed(fd: RawFd) {
    unsafe {
        let _ = libc::posix_fadvise(fd, 0, 0, libc::POSIX_FADV_DONTNEED);
    }
}

/// Zero-copy `sendfile(2)` byte-range streamer onto non-blocking TCP socket `out_fd`
/// with `EINTR` retry, `poll(POLLOUT)` backpressure handling, 32-bit `size_t`/`off_t` safety,
/// and seamless userspace `read`+`write` fallback if `sendfile` returns `EINVAL`/`ENOSYS`.
fn sendfile_range_blocking(
    out_fd: RawFd,
    stop_fd: RawFd,
    file: &mut File,
    start: u64,
    len: u64,
) -> io::Result<()> {
    if len == 0 {
        return Ok(());
    }
    let in_fd = file.as_raw_fd();
    let mut cur_off = start;
    let mut rem = len;

    while rem > 0 {
        let Ok(mut off_arg) = libc::off_t::try_from(cur_off) else {
            return pread_fallback_blocking(out_fd, stop_fd, file, cur_off, rem);
        };
        let chunk = rem.min(16 * 1024 * 1024) as libc::size_t;
        let n = unsafe { libc::sendfile(out_fd, in_fd, &mut off_arg, chunk) };
        if n > 0 {
            let sent = n as u64;
            cur_off = cur_off.saturating_add(sent);
            rem = rem.saturating_sub(sent);
            continue;
        }
        if n == 0 {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "file shrunk during sendfile streaming",
            ));
        }
        let err = io::Error::last_os_error();
        let raw = err.raw_os_error().unwrap_or(0);
        if raw == libc::EINTR {
            continue;
        }
        if raw == libc::EINVAL || raw == libc::ENOSYS || raw == libc::EOPNOTSUPP {
            return pread_fallback_blocking(out_fd, stop_fd, file, cur_off, rem);
        }
        if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
            let mut pfds = [
                libc::pollfd {
                    fd: out_fd,
                    events: libc::POLLOUT,
                    revents: 0,
                },
                libc::pollfd {
                    fd: stop_fd,
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            let nfds: libc::nfds_t = if stop_fd >= 0 { 2 } else { 1 };
            let rc = unsafe { libc::poll(pfds.as_mut_ptr(), nfds, 30_000) };
            if rc <= 0 {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "sendfile timeout"));
            }
            if stop_fd >= 0 && (pfds[1].revents & libc::POLLIN) != 0 {
                return Err(io::Error::new(io::ErrorKind::Interrupted, "shutting down"));
            }
            if (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "peer closed"));
            }
            continue;
        }
        return Err(err);
    }
    Ok(())
}

fn pread_fallback_blocking(
    out_fd: RawFd,
    stop_fd: RawFd,
    file: &mut File,
    start: u64,
    mut rem: u64,
) -> io::Result<()> {
    file.seek(SeekFrom::Start(start))?;
    let mut buf = vec![0u8; STREAM_CHUNK_BYTES];
    while rem > 0 {
        let want = (buf.len() as u64).min(rem) as usize;
        let n = file.read(&mut buf[..want])?;
        if n == 0 {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "file shrunk during streaming download",
            ));
        }
        write_all_blocking(out_fd, stop_fd, &buf[..n])?;
        rem -= n as u64;
    }
    Ok(())
}

fn is_webcam_proxy_path(path: &str) -> bool {
    path == "/webcam" || path.starts_with("/webcam/")
}

fn is_api_or_ws_path(path: &str) -> bool {
    path == "/websocket"
        || path.starts_with("/websocket/")
        || path == "/server"
        || path.starts_with("/server/")
        || path == "/printer"
        || path.starts_with("/printer/")
        || path == "/api"
        || path.starts_with("/api/")
        || path == "/access"
        || path.starts_with("/access/")
        || path == "/machine"
        || path.starts_with("/machine/")
}

fn read_bounded_body(
    conn: &mut ConnReader,
    hdrs: &ParsedHeaders,
    fd: RawFd,
    stop_fd: RawFd,
    cors: &CorsHeaders,
) -> Option<Vec<u8>> {
    let mut body_bytes = Vec::new();
    if hdrs.is_chunked {
        let mut br = BodyReader::Chunked {
            conn,
            chunk_rem: 0,
            need_crlf: false,
            done: false,
        };
        let mut chunk = [0u8; 8192];
        let mut too_big = false;
        loop {
            match br.read_chunk(&mut chunk) {
                Ok(0) => break,
                Ok(n) => {
                    if (body_bytes.len() as u64) + (n as u64) > MAX_JSON_BODY_BYTES {
                        too_big = true;
                        break;
                    }
                    body_bytes.extend_from_slice(&chunk[..n]);
                }
                Err(_) => return None,
            }
        }
        if too_big {
            let err = RpcError::payload_too_large("Request body exceeds 4 MiB limit");
            let _ = send_json_error(fd, stop_fd, &err, cors, false);
            return None;
        }
    } else if let Some(clen) = hdrs.content_length {
        if clen > MAX_JSON_BODY_BYTES {
            let err = RpcError::payload_too_large("Request body exceeds 4 MiB limit");
            let _ = send_json_error(fd, stop_fd, &err, cors, false);
            return None;
        }
        if clen > 0 {
            body_bytes.reserve(clen as usize);
            let mut br = BodyReader::Fixed {
                conn,
                remaining: clen,
            };
            let mut chunk = [0u8; 8192];
            loop {
                match br.read_chunk(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => body_bytes.extend_from_slice(&chunk[..n]),
                    Err(_) => return None,
                }
            }
        }
    }
    Some(body_bytes)
}

/// Full Mainsail static asset MIME table.
pub fn guess_ui_content_type(path: &Path) -> &'static str {
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("");
    if fname.eq_ignore_ascii_case(".version") {
        return "text/plain; charset=utf-8";
    }
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "html" | "htm" => "text/html; charset=utf-8",
        "js" | "mjs" => "application/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "json" => "application/json; charset=utf-8",
        "webmanifest" => "application/manifest+json; charset=utf-8",
        "svg" => "image/svg+xml",
        "wasm" => "application/wasm",
        "woff2" => "font/woff2",
        "woff" => "font/woff",
        "ttf" => "font/ttf",
        "png" => "image/png",
        "jpg" | "jpeg" => "image/jpeg",
        "webp" => "image/webp",
        "gif" => "image/gif",
        "ico" => "image/x-icon",
        "txt" => "text/plain; charset=utf-8",
        "xml" => "application/xml; charset=utf-8",
        _ => "application/octet-stream",
    }
}

/// Check whether `Accept-Encoding` permits `gzip` (`q > 0`).
pub fn accepts_gzip(accept_enc: Option<&str>) -> bool {
    let Some(raw) = accept_enc else {
        return false;
    };
    for item in raw.split(',') {
        let mut parts = item.trim().split(';');
        let Some(coding) = parts.next() else {
            continue;
        };
        if !coding.trim().eq_ignore_ascii_case("gzip") {
            continue;
        }
        let mut allowed = true;
        for param in parts {
            if let Some((k, v)) = param.trim().split_once('=') {
                if k.trim().eq_ignore_ascii_case("q") {
                    if let Ok(q) = v.trim().parse::<f32>() {
                        if q <= 0.0 {
                            allowed = false;
                        }
                    }
                }
            }
        }
        if allowed {
            return true;
        }
    }
    false
}

struct ResolvedUiAsset {
    /// Logical (uncompressed) path used for MIME type & Cache-Control rules.
    logical_path: PathBuf,
    /// Relative logical path inside `ui_dir` (e.g. `"index.html"`, `"assets/app.js"`).
    rel_path: String,
    /// Canonicalized uncompressed file path when `<logical_path>` exists on disk.
    raw_file: Option<PathBuf>,
    /// Canonicalized `.gz` file path when `<logical_path>.gz` exists on disk.
    gz_file: Option<PathBuf>,
}

enum UiResolveOutcome {
    Forbidden,
    NotFound,
    Found(ResolvedUiAsset),
}

fn probe_ui_asset(
    canon_root: &Path,
    logical_cand: &Path,
    rel_path: String,
) -> Result<Option<ResolvedUiAsset>, UiResolveOutcome> {
    let mut raw_file = None;
    if logical_cand.is_file() {
        let canon = fs::canonicalize(logical_cand).map_err(|_| UiResolveOutcome::NotFound)?;
        if !canon.starts_with(canon_root) {
            return Err(UiResolveOutcome::Forbidden);
        }
        raw_file = Some(canon);
    }

    let mut gz_file = None;
    let already_gz = logical_cand
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.eq_ignore_ascii_case("gz"))
        .unwrap_or(false);
    if !already_gz {
        let mut gz_os = logical_cand.as_os_str().to_os_string();
        gz_os.push(".gz");
        let gz_cand = PathBuf::from(gz_os);
        if gz_cand.is_file() {
            let canon_gz = fs::canonicalize(&gz_cand).map_err(|_| UiResolveOutcome::NotFound)?;
            if !canon_gz.starts_with(canon_root) {
                return Err(UiResolveOutcome::Forbidden);
            }
            gz_file = Some(canon_gz);
        }
    }

    if raw_file.is_none() && gz_file.is_none() {
        Ok(None)
    } else {
        Ok(Some(ResolvedUiAsset {
            logical_path: logical_cand.to_path_buf(),
            rel_path,
            raw_file,
            gz_file,
        }))
    }
}

fn resolve_static_ui_target(ui_dir: &Path, raw_path: &str) -> UiResolveOutcome {
    if raw_path.contains('\0') || raw_path.contains('\\') {
        return UiResolveOutcome::Forbidden;
    }
    let mut clean_segs: Vec<String> = Vec::new();
    for raw_seg in raw_path.split('/') {
        if raw_seg.is_empty() {
            continue;
        }
        if raw_seg == "." || raw_seg == ".." {
            return UiResolveOutcome::Forbidden;
        }
        let dec = percent_decode(raw_seg, false);
        if dec.is_empty()
            || dec == "."
            || dec == ".."
            || dec.contains('/')
            || dec.contains('\\')
            || dec.contains('\0')
        {
            return UiResolveOutcome::Forbidden;
        }
        clean_segs.push(dec);
    }

    let canon_root = fs::canonicalize(ui_dir).unwrap_or_else(|_| ui_dir.to_path_buf());

    if clean_segs.is_empty() {
        let idx = ui_dir.join("index.html");
        return match probe_ui_asset(&canon_root, &idx, "index.html".to_string()) {
            Ok(Some(asset)) => UiResolveOutcome::Found(asset),
            Ok(None) => UiResolveOutcome::NotFound,
            Err(out) => out,
        };
    }

    let candidate = clean_segs
        .iter()
        .fold(ui_dir.to_path_buf(), |acc, s| acc.join(s));
    let joined_rel = clean_segs.join("/");
    match probe_ui_asset(&canon_root, &candidate, joined_rel.clone()) {
        Ok(Some(asset)) => return UiResolveOutcome::Found(asset),
        Ok(None) => {}
        Err(out) => return out,
    }

    if candidate.is_dir() {
        let dir_idx = candidate.join("index.html");
        match probe_ui_asset(&canon_root, &dir_idx, format!("{joined_rel}/index.html")) {
            Ok(Some(asset)) => return UiResolveOutcome::Found(asset),
            Ok(None) => {}
            Err(out) => return out,
        }
    }

    // SPA fallback: routes whose last segment has no `.ext` (e.g. `/files`, `/history`, `/settings`)
    // fall back to `index.html` (or `index.html.gz`); missing `.ext` assets -> 404.
    let last_seg = clean_segs.last().map(String::as_str).unwrap_or("");
    if !last_seg.contains('.') {
        let idx = ui_dir.join("index.html");
        return match probe_ui_asset(&canon_root, &idx, "index.html".to_string()) {
            Ok(Some(asset)) => UiResolveOutcome::Found(asset),
            Ok(None) => UiResolveOutcome::NotFound,
            Err(out) => out,
        };
    }

    UiResolveOutcome::NotFound
}

fn handle_static_ui(
    fd: RawFd,
    stop_fd: RawFd,
    hdrs: &ParsedHeaders,
    ui_dir: &Path,
    cors: &CorsHeaders,
) -> io::Result<()> {
    let is_head = hdrs.method == "HEAD";
    let asset = match resolve_static_ui_target(ui_dir, &hdrs.path) {
        UiResolveOutcome::Forbidden => {
            return send_http_response(
                fd,
                stop_fd,
                403,
                Some("text/plain; charset=UTF-8"),
                &[],
                cors,
                hdrs.keep_alive,
                is_head,
                b"Forbidden",
            );
        }
        UiResolveOutcome::NotFound => {
            return send_http_response(
                fd,
                stop_fd,
                404,
                Some("text/plain; charset=UTF-8"),
                &[],
                cors,
                hdrs.keep_alive,
                is_head,
                b"Not Found",
            );
        }
        UiResolveOutcome::Found(a) => a,
    };

    let content_type = guess_ui_content_type(&asset.logical_path);
    let fname = asset
        .logical_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("");
    let cache_control = if matches!(
        fname,
        "index.html" | "config.json" | ".version" | "release_info.json"
    ) {
        "no-store, no-cache, must-revalidate"
    } else if asset.rel_path.starts_with("assets/") || asset.rel_path.starts_with("fonts/") {
        "public, max-age=31536000, immutable"
    } else {
        "public, max-age=3600"
    };

    let gz_exists = asset.gz_file.is_some();
    let client_wants_gzip =
        hdrs.header("range").is_none() && accepts_gzip(hdrs.header("accept-encoding"));

    // Mode 1 (zero-copy `sendfile` of `.gz`) or Mode 2 (zero-copy `sendfile` of raw file)
    let direct_target: Option<(&Path, bool)> = if client_wants_gzip {
        if let Some(ref gz_p) = asset.gz_file {
            Some((gz_p.as_path(), true))
        } else {
            asset.raw_file.as_deref().map(|p| (p, false))
        }
    } else {
        asset.raw_file.as_deref().map(|p| (p, false))
    };

    if let Some((serve_path, use_gzip)) = direct_target {
        let mut file = match File::open(serve_path) {
            Ok(f) => f,
            Err(_) => {
                return send_http_response(
                    fd,
                    stop_fd,
                    404,
                    Some("text/plain; charset=UTF-8"),
                    &[],
                    cors,
                    hdrs.keep_alive,
                    is_head,
                    b"Not Found",
                );
            }
        };
        let meta = match file.metadata() {
            Ok(m) if m.is_file() => m,
            _ => {
                return send_http_response(
                    fd,
                    stop_fd,
                    404,
                    Some("text/plain; charset=UTF-8"),
                    &[],
                    cors,
                    hdrs.keep_alive,
                    is_head,
                    b"Not Found",
                );
            }
        };

        let total_size: u64 = meta.len();
        let mtime_ns: u128 = meta
            .modified()
            .ok()
            .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let etag = if use_gzip {
            format!("\"{mtime_ns:x}-{total_size:x}-gz\"")
        } else {
            format!("\"{mtime_ns:x}-{total_size:x}\"")
        };

        if hdrs.header("range").is_none() {
            if let Some(inm) = hdrs.header("if-none-match") {
                if inm.split(',').any(|t| t.trim() == etag || t.trim() == "*") {
                    let mut extra = vec![
                        ("ETag".to_string(), etag),
                        ("Cache-Control".to_string(), cache_control.to_string()),
                    ];
                    if gz_exists {
                        extra.push(("Vary".to_string(), "Accept-Encoding".to_string()));
                    }
                    return send_http_response(
                        fd,
                        stop_fd,
                        304,
                        None,
                        &extra,
                        cors,
                        hdrs.keep_alive,
                        true,
                        &[],
                    );
                }
            }
        }

        let range_outcome = if use_gzip {
            ByteRangeOutcome::Full
        } else {
            match hdrs.header("range") {
                Some(r) => parse_byte_range(r, total_size),
                None => ByteRangeOutcome::Full,
            }
        };

        let (status, start, send_len, content_range) = match range_outcome {
            ByteRangeOutcome::NotSatisfiable => {
                let extra = [(
                    "Content-Range".to_string(),
                    format!("bytes */{total_size}"),
                )];
                return send_http_response(
                    fd,
                    stop_fd,
                    416,
                    Some("text/plain; charset=UTF-8"),
                    &extra,
                    cors,
                    hdrs.keep_alive,
                    is_head,
                    b"Requested Range Not Satisfiable",
                );
            }
            ByteRangeOutcome::Full => (200u16, 0u64, total_size, None),
            ByteRangeOutcome::Partial { start, end } => (
                206u16,
                start,
                end - start + 1,
                Some(format!("bytes {start}-{end}/{total_size}")),
            ),
        };

        let conn_val = if hdrs.keep_alive { "keep-alive" } else { "close" };
        let mut head = format!(
            "HTTP/1.1 {status} {}\r\n\
             Connection: {conn_val}\r\n\
             Content-Type: {content_type}\r\n\
             Cache-Control: {cache_control}\r\n\
             ETag: {etag}\r\n\
             Content-Length: {send_len}\r\n",
            http_status_reason(status)
        );
        if use_gzip {
            head.push_str("Content-Encoding: gzip\r\n");
        } else {
            head.push_str("Accept-Ranges: bytes\r\n");
        }
        if gz_exists {
            head.push_str("Vary: Accept-Encoding\r\n");
        }
        if let Some(cr) = content_range {
            head.push_str(&format!("Content-Range: {cr}\r\n"));
        }
        append_cors_headers(&mut head, cors, false);
        head.push_str("\r\n");

        write_all_blocking(fd, stop_fd, head.as_bytes())?;
        if is_head || send_len == 0 {
            return Ok(());
        }
        let res = sendfile_range_blocking(fd, stop_fd, &mut file, start, send_len);
        if total_size >= DONTNEED_THRESHOLD_BYTES {
            advise_dontneed(file.as_raw_fd());
        }
        return res;
    }

    // Mode 3: `.gz`-only asset requested by a client without `Accept-Encoding: gzip`
    // (or with a `Range` header) -> transparent `flate2::read::GzDecoder` gunzip fallback!
    let Some(ref gz_only_path) = asset.gz_file else {
        return send_http_response(
            fd,
            stop_fd,
            404,
            Some("text/plain; charset=UTF-8"),
            &[],
            cors,
            hdrs.keep_alive,
            is_head,
            b"Not Found",
        );
    };
    let mut gz_file = match File::open(gz_only_path) {
        Ok(f) => f,
        Err(_) => {
            return send_http_response(
                fd,
                stop_fd,
                404,
                Some("text/plain; charset=UTF-8"),
                &[],
                cors,
                hdrs.keep_alive,
                is_head,
                b"Not Found",
            );
        }
    };
    let gz_meta = match gz_file.metadata() {
        Ok(m) if m.is_file() => m,
        _ => {
            return send_http_response(
                fd,
                stop_fd,
                404,
                Some("text/plain; charset=UTF-8"),
                &[],
                cors,
                hdrs.keep_alive,
                is_head,
                b"Not Found",
            );
        }
    };
    let gz_size: u64 = gz_meta.len();
    let gz_mtime_ns: u128 = gz_meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let raw_etag = format!("\"{gz_mtime_ns:x}-{gz_size:x}-raw\"");

    if hdrs.header("range").is_none() {
        if let Some(inm) = hdrs.header("if-none-match") {
            if inm
                .split(',')
                .any(|t| t.trim() == raw_etag || t.trim() == "*")
            {
                let extra = [
                    ("ETag".to_string(), raw_etag),
                    ("Cache-Control".to_string(), cache_control.to_string()),
                    ("Vary".to_string(), "Accept-Encoding".to_string()),
                ];
                return send_http_response(
                    fd,
                    stop_fd,
                    304,
                    None,
                    &extra,
                    cors,
                    hdrs.keep_alive,
                    true,
                    &[],
                );
            }
        }
    }

    let mut decoder = GzDecoder::new(&mut gz_file);
    let mut plain_bytes: Vec<u8> = Vec::with_capacity((gz_size.min(512 * 1024) as usize) * 2);
    let mut chunk = [0u8; 16 * 1024];
    loop {
        let n = match decoder.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => n,
            Err(_) => {
                return send_http_response(
                    fd,
                    stop_fd,
                    500,
                    Some("text/plain; charset=UTF-8"),
                    &[],
                    cors,
                    false,
                    is_head,
                    b"Corrupt gzip static asset",
                );
            }
        };
        if (plain_bytes.len() as u64) + (n as u64) > MAX_GUNZIP_UI_BYTES {
            return send_http_response(
                fd,
                stop_fd,
                413,
                Some("text/plain; charset=UTF-8"),
                &[],
                cors,
                false,
                is_head,
                b"Decompressed UI asset exceeds limit",
            );
        }
        plain_bytes.extend_from_slice(&chunk[..n]);
    }
    if gz_size >= DONTNEED_THRESHOLD_BYTES {
        advise_dontneed(gz_file.as_raw_fd());
    }

    let total_plain = plain_bytes.len() as u64;
    let range_outcome = match hdrs.header("range") {
        Some(r) => parse_byte_range(r, total_plain),
        None => ByteRangeOutcome::Full,
    };
    let (status, slice_start, slice_end, content_range) = match range_outcome {
        ByteRangeOutcome::NotSatisfiable => {
            let extra = [(
                "Content-Range".to_string(),
                format!("bytes */{total_plain}"),
            )];
            return send_http_response(
                fd,
                stop_fd,
                416,
                Some("text/plain; charset=UTF-8"),
                &extra,
                cors,
                hdrs.keep_alive,
                is_head,
                b"Requested Range Not Satisfiable",
            );
        }
        ByteRangeOutcome::Full => (200u16, 0usize, plain_bytes.len(), None),
        ByteRangeOutcome::Partial { start, end } => (
            206u16,
            start as usize,
            (end + 1) as usize,
            Some(format!("bytes {start}-{end}/{total_plain}")),
        ),
    };

    let mut extra = vec![
        ("Cache-Control".to_string(), cache_control.to_string()),
        ("ETag".to_string(), raw_etag),
        ("Vary".to_string(), "Accept-Encoding".to_string()),
        ("Accept-Ranges".to_string(), "bytes".to_string()),
    ];
    if let Some(cr) = content_range {
        extra.push(("Content-Range".to_string(), cr));
    }
    send_http_response(
        fd,
        stop_fd,
        status,
        Some(content_type),
        &extra,
        cors,
        hdrs.keep_alive,
        is_head,
        &plain_bytes[slice_start..slice_end],
    )
}

/// Reverse proxy `/webcam` & `/webcam/*` -> `k2cam` (`127.0.0.1:8080`), stripping `/webcam`.
#[allow(clippy::too_many_arguments)]
fn handle_webcam_proxy(
    fd: RawFd,
    stop_fd: RawFd,
    hdrs: &ParsedHeaders,
    body_bytes: &[u8],
    client_ip: IpAddr,
    peer_ip: IpAddr,
    upstream_addr_str: &str,
    cors: &CorsHeaders,
) -> io::Result<()> {
    let is_head = hdrs.method == "HEAD";
    if !matches!(
        hdrs.method.as_str(),
        "GET" | "HEAD" | "OPTIONS" | "POST" | "PATCH" | "DELETE"
    ) {
        return send_http_response(
            fd,
            stop_fd,
            405,
            Some("text/plain; charset=UTF-8"),
            &[],
            cors,
            hdrs.keep_alive,
            is_head,
            b"Method Not Allowed",
        );
    }

    let stripped = match hdrs.path.strip_prefix("/webcam") {
        Some("") | None => "/",
        Some(rest) if rest.starts_with('/') => rest,
        Some(_) => "/",
    };
    let upstream_target = if hdrs.raw_query.is_empty() {
        stripped.to_string()
    } else {
        format!("{stripped}?{}", hdrs.raw_query)
    };

    let send_502 = || {
        send_http_response(
            fd,
            stop_fd,
            502,
            Some("text/plain; charset=UTF-8"),
            &[],
            cors,
            hdrs.keep_alive,
            is_head,
            b"Bad Gateway: k2cam upstream unavailable",
        )
    };

    let Ok(mut addrs) = upstream_addr_str.to_socket_addrs() else {
        return send_502();
    };
    let Some(sock_addr) = addrs.next() else {
        return send_502();
    };
    let Ok(mut upstream) = TcpStream::connect_timeout(&sock_addr, Duration::from_secs(3)) else {
        return send_502();
    };
    let _ = upstream.set_nodelay(true);
    let _ = upstream.set_read_timeout(Some(Duration::from_secs(15)));
    let _ = upstream.set_write_timeout(Some(Duration::from_secs(15)));

    let host_val = hdrs.header("host").unwrap_or(upstream_addr_str);
    let mut req_head = format!(
        "{} {} HTTP/1.1\r\n\
         Host: {host_val}\r\n\
         Connection: close\r\n\
         X-Real-IP: {client_ip}\r\n",
        hdrs.method, upstream_target
    );
    let xff = match hdrs.header("x-forwarded-for") {
        Some(prev) if !prev.is_empty() => format!("{prev}, {peer_ip}"),
        _ => client_ip.to_string(),
    };
    req_head.push_str(&format!("X-Forwarded-For: {xff}\r\n"));

    for &(lower_name, canon_name) in &[
        ("content-type", "Content-Type"),
        ("accept", "Accept"),
        ("if-match", "If-Match"),
        ("origin", "Origin"),
        ("authorization", "Authorization"),
    ] {
        if let Some(val) = hdrs.header(lower_name) {
            req_head.push_str(&format!("{canon_name}: {val}\r\n"));
        }
    }
    if !body_bytes.is_empty() || matches!(hdrs.method.as_str(), "POST" | "PATCH") {
        req_head.push_str(&format!("Content-Length: {}\r\n", body_bytes.len()));
    }
    req_head.push_str("\r\n");

    if upstream.write_all(req_head.as_bytes()).is_err() {
        return send_502();
    }
    if !body_bytes.is_empty() && upstream.write_all(body_bytes).is_err() {
        return send_502();
    }
    let _ = upstream.flush();

    // Parse upstream HTTP/1.x status line & headers
    let mut reader = BufReader::new(upstream);
    let mut status_line = String::new();
    if reader.read_line(&mut status_line).unwrap_or(0) == 0 {
        return send_502();
    }
    let trimmed_sl = status_line.trim_end_matches(&['\r', '\n'][..]);
    let mut sl_parts = trimmed_sl.splitn(3, ' ');
    let _http_ver = sl_parts.next().unwrap_or("HTTP/1.1");
    let Some(status_code) = sl_parts.next().and_then(|s| s.parse::<u16>().ok()) else {
        return send_502();
    };
    let status_reason = sl_parts
        .next()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| http_status_reason(status_code));

    let mut up_content_type: Option<String> = None;
    let mut up_content_len: Option<usize> = None;
    let mut up_chunked = false;
    let mut has_up_cors_origin = false;
    let mut relayed_headers: Vec<(String, String)> = Vec::new();
    let mut hdr_bytes_seen: usize = 0;

    loop {
        let mut line = String::new();
        let Ok(n) = reader.read_line(&mut line) else {
            return send_502();
        };
        if n == 0 {
            break;
        }
        hdr_bytes_seen += n;
        if hdr_bytes_seen > MAX_HEADER_BYTES {
            return send_502();
        }
        let t = line.trim_end_matches(&['\r', '\n'][..]);
        if t.is_empty() {
            break;
        }
        let Some((raw_k, raw_v)) = t.split_once(':') else {
            continue;
        };
        let orig_k = raw_k.trim();
        let lower_k = orig_k.to_ascii_lowercase();
        let v = raw_v.trim().to_string();
        match lower_k.as_str() {
            "content-type" => up_content_type = Some(v),
            "content-length" => {
                if let Ok(len) = v.parse::<u64>() {
                    if len > 16 * 1024 * 1024 {
                        return send_502();
                    }
                    up_content_len = Some(len as usize);
                }
            }
            "transfer-encoding" => {
                if v.split(',').any(|tok| tok.trim().eq_ignore_ascii_case("chunked")) {
                    up_chunked = true;
                }
            }
            "location" => relayed_headers.push(("Location".to_string(), v)),
            "etag" => relayed_headers.push(("ETag".to_string(), v)),
            "link" => relayed_headers.push(("Link".to_string(), v)),
            "cache-control" => relayed_headers.push(("Cache-Control".to_string(), v)),
            k if k.starts_with("access-control-") => {
                if k == "access-control-allow-origin" {
                    has_up_cors_origin = true;
                }
                relayed_headers.push((orig_k.to_string(), v));
            }
            _ => {}
        }
    }

    const MAX_PROXY_RESP_BYTES: usize = 16 * 1024 * 1024;
    let mut resp_body: Vec<u8> = Vec::new();
    let no_body_status =
        is_head || status_code == 204 || status_code == 304 || (100..200).contains(&status_code);
    if !no_body_status {
        if up_chunked {
            loop {
                let mut sz_line = String::new();
                if reader.read_line(&mut sz_line).is_err() {
                    return send_502();
                }
                let hex_part = sz_line
                    .trim_end_matches(&['\r', '\n'][..])
                    .split(';')
                    .next()
                    .unwrap_or("")
                    .trim();
                let Ok(chunk_sz) = usize::from_str_radix(hex_part, 16) else {
                    return send_502();
                };
                if chunk_sz == 0 {
                    break;
                }
                if resp_body.len().saturating_add(chunk_sz) > MAX_PROXY_RESP_BYTES {
                    return send_502();
                }
                let start_off = resp_body.len();
                resp_body.resize(start_off + chunk_sz, 0);
                if reader.read_exact(&mut resp_body[start_off..]).is_err() {
                    return send_502();
                }
                let mut crlf = String::new();
                let _ = reader.read_line(&mut crlf);
            }
        } else if let Some(clen) = up_content_len {
            resp_body.resize(clen, 0);
            if clen > 0 && reader.read_exact(&mut resp_body).is_err() {
                return send_502();
            }
        } else {
            let mut tmp = [0u8; 8192];
            loop {
                match reader.read(&mut tmp) {
                    Ok(0) => break,
                    Ok(n) => {
                        if resp_body.len() + n > MAX_PROXY_RESP_BYTES {
                            return send_502();
                        }
                        resp_body.extend_from_slice(&tmp[..n]);
                    }
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => return send_502(),
                }
            }
        }
    }

    let conn_val = if hdrs.keep_alive { "keep-alive" } else { "close" };
    let mut out_head = format!(
        "HTTP/1.1 {status_code} {status_reason}\r\n\
         Connection: {conn_val}\r\n"
    );
    if !has_up_cors_origin {
        append_cors_headers(&mut out_head, cors, hdrs.method == "OPTIONS" && status_code == 204);
    }
    if let Some(ct) = up_content_type {
        out_head.push_str(&format!("Content-Type: {ct}\r\n"));
    }
    for (k, v) in relayed_headers {
        out_head.push_str(&format!("{k}: {v}\r\n"));
    }
    if status_code != 204 && status_code != 304 {
        let len_hdr = if is_head {
            up_content_len.unwrap_or(0)
        } else {
            resp_body.len()
        };
        out_head.push_str(&format!("Content-Length: {len_hdr}\r\n"));
    }
    out_head.push_str("\r\n");

    write_all_blocking(fd, stop_fd, out_head.as_bytes())?;
    if !is_head && status_code != 204 && status_code != 304 && !resp_body.is_empty() {
        write_all_blocking(fd, stop_fd, &resp_body)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::StopPipe;
    use std::net::SocketAddr;
    use std::sync::Mutex;
    use std::time::Duration;

    #[test]
    fn sha256_nist_fips_180_4_vectors() {
        assert_eq!(
            sha256_hex(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
        // 1,000,000 'a's fed across uneven 73-byte chunk boundaries
        let mut h = Sha256::new();
        let src = vec![b'a'; 1_000_000];
        for chunk in src.chunks(73) {
            h.update(chunk);
        }
        assert_eq!(
            h.finalize_hex(),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
        );
    }

    #[test]
    fn loopback_only_x_real_ip_and_x_forwarded_for_trust() {
        let spoof_headers = vec![
            ("x-real-ip".to_string(), "127.0.0.1".to_string()),
            ("x-forwarded-for".to_string(), "127.0.0.1".to_string()),
        ];
        // External peer MUST NOT be able to spoof X-Real-IP!
        let external: IpAddr = "203.0.113.42".parse().unwrap();
        assert_eq!(resolve_client_ip(external, &spoof_headers), external);

        // Loopback IPv4 (nginx) forwards real LAN client IP
        let lo4: IpAddr = "127.0.0.1".parse().unwrap();
        let lan_hdrs = vec![(
            "x-forwarded-for".to_string(),
            "192.168.1.50, 127.0.0.1".to_string(),
        )];
        assert_eq!(
            resolve_client_ip(lo4, &lan_hdrs),
            "192.168.1.50".parse::<IpAddr>().unwrap()
        );

        // IPv4-mapped IPv6 loopback `::ffff:127.0.0.1` + `::ffff:192.168.1.88`
        let lo_mapped: IpAddr = "::ffff:127.0.0.1".parse().unwrap();
        let mapped_hdrs = vec![("x-real-ip".to_string(), "::ffff:192.168.1.88".to_string())];
        assert_eq!(
            resolve_client_ip(lo_mapped, &mapped_hdrs),
            "192.168.1.88".parse::<IpAddr>().unwrap()
        );
    }

    #[test]
    fn byte_range_parser_rfc7233() {
        assert_eq!(
            parse_byte_range("bytes=0-99", 1000),
            ByteRangeOutcome::Partial { start: 0, end: 99 }
        );
        assert_eq!(
            parse_byte_range("bytes=900-", 1000),
            ByteRangeOutcome::Partial {
                start: 900,
                end: 999
            }
        );
        assert_eq!(
            parse_byte_range("bytes=950-5000", 1000),
            ByteRangeOutcome::Partial {
                start: 950,
                end: 999
            }
        );
        assert_eq!(
            parse_byte_range("bytes=-128", 1000),
            ByteRangeOutcome::Partial {
                start: 872,
                end: 999
            }
        );
        assert_eq!(
            parse_byte_range("bytes=-5000", 1000),
            ByteRangeOutcome::Partial { start: 0, end: 999 }
        );
        assert_eq!(
            parse_byte_range("bytes=1000-", 1000),
            ByteRangeOutcome::NotSatisfiable
        );
        assert_eq!(
            parse_byte_range("bytes=200-100", 1000),
            ByteRangeOutcome::NotSatisfiable
        );
        assert_eq!(
            parse_byte_range("bytes=-0", 1000),
            ByteRangeOutcome::NotSatisfiable
        );
    }

    struct DummyWsDisp;
    impl WsDispatcher for DummyWsDisp {
        fn is_fast_inline(&self, _raw_json: &[u8]) -> bool {
            true
        }
        fn dispatch_ws_json(
            &self,
            conn_id: u64,
            _client_ip: IpAddr,
            _raw_json: &[u8],
        ) -> Option<Vec<u8>> {
            Some(format!("{{\"jsonrpc\":\"2.0\",\"result\":{conn_id},\"id\":1}}").into_bytes())
        }
    }

    struct MockHttpApp {
        dir: PathBuf,
        max_upload: u64,
        require_key: Option<String>,
        ws_hub: Arc<WsHub>,
        uploads: Mutex<Vec<(String, String, u64, bool)>>,
    }

    impl HttpApp for MockHttpApp {
        fn max_upload_bytes(&self) -> u64 {
            self.max_upload
        }

        fn is_authorized(&self, req_auth: &RequestAuth<'_>) -> bool {
            match self.require_key {
                Some(ref key) => {
                    req_auth.api_key == Some(key.as_str())
                        || req_auth.oneshot_token == Some("tok123")
                }
                None => true,
            }
        }

        fn allow_cors_origin(&self, origin: &str, _client_ip: IpAddr) -> bool {
            origin.ends_with(".local") || origin == "http://app.mainsail.xyz"
        }

        fn ws_upgrade_target(&self) -> (&Arc<WsHub>, Arc<dyn WsDispatcher>) {
            (&self.ws_hub, Arc::new(DummyWsDisp))
        }

        fn create_upload_temp(&self) -> RpcResult<(File, PathBuf)> {
            let p = self
                .dir
                .join(format!(".tmp-{}.part", fastrand::u64(..)));
            let f = File::create(&p)?;
            Ok((f, p))
        }

        fn finalize_upload(&self, req: UploadRequest) -> RpcResult<Value> {
            let rel = match req.path {
                Some(ref sub) if !sub.trim_matches('/').is_empty() => {
                    format!("{}/{}", sub.trim_matches('/'), req.filename)
                }
                _ => req.filename.clone(),
            };
            let dst = self.dir.join(&req.root).join(&rel);
            fs::create_dir_all(dst.parent().unwrap())?;
            fs::rename(&req.tmp_file_path, &dst)?;
            self.uploads.lock().unwrap().push((
                req.root.clone(),
                rel.clone(),
                req.size_bytes,
                req.start_print,
            ));
            Ok(json!({
                "item": {
                    "path": rel,
                    "root": req.root,
                    "size": req.size_bytes,
                    "modified": 1700000000.0,
                    "permissions": "rw"
                },
                "print_started": req.start_print,
                "print_queued": false,
                "action": "create_file"
            }))
        }

        fn resolve_download_file(&self, root: &str, rel_path: &str) -> RpcResult<PathBuf> {
            if rel_path.contains("..") {
                return Err(RpcError::forbidden("path traversal"));
            }
            let p = self.dir.join(root).join(rel_path);
            if !p.is_file() {
                return Err(RpcError::not_found("not found"));
            }
            Ok(p)
        }

        fn delete_file_path(&self, root: &str, rel_path: &str) -> RpcResult<Value> {
            let p = self.resolve_download_file(root, rel_path)?;
            fs::remove_file(&p)?;
            Ok(json!({
                "item": { "path": rel_path, "root": root },
                "action": "delete_file"
            }))
        }

        fn handle_rest(
            &self,
            method: &str,
            path: &str,
            raw_query: &str,
            _content_type: &str,
            _body: &[u8],
            _client_ip: IpAddr,
            _is_trusted: bool,
        ) -> Result<HttpRestResponse, RpcError> {
            if method == "GET" && path == "/server/info" {
                Ok(HttpRestResponse::json_wrapped(json!({
                    "klippy_state": "ready",
                    "query": raw_query
                })))
            } else if method == "GET" && path == "/api/version" {
                Ok(HttpRestResponse::json_raw(
                    200,
                    json!({"server": "1.5.0", "api": "0.1"}),
                ))
            } else {
                Err(RpcError::not_found("unknown endpoint"))
            }
        }
    }

    fn read_raw_http_response(stream: &mut TcpStream, is_head: bool) -> (u16, String, Vec<u8>) {
        let mut hdr = Vec::new();
        let mut b = [0u8; 1];
        while !hdr.ends_with(b"\r\n\r\n") {
            stream.read_exact(&mut b).unwrap();
            hdr.push(b[0]);
        }
        let hdr_str = String::from_utf8(hdr).unwrap();
        let first_line = hdr_str.lines().next().unwrap();
        let status: u16 = first_line
            .split_whitespace()
            .nth(1)
            .unwrap()
            .parse()
            .unwrap();
        let mut clen = 0usize;
        for line in hdr_str.lines().skip(1) {
            if let Some((k, v)) = line.split_once(':') {
                if k.trim().eq_ignore_ascii_case("content-length") {
                    clen = v.trim().parse().unwrap();
                }
            }
        }
        let mut body = vec![0u8; if is_head || status == 204 || status == 304 { 0 } else { clen }];
        if !body.is_empty() {
            stream.read_exact(&mut body).unwrap();
        }
        (status, hdr_str, body)
    }

    #[test]
    fn http_streaming_multipart_range_cors_auth_and_keepalive() {
        let tmp_dir = std::env::temp_dir().join(format!("k2raker-http-test-{}", fastrand::u64(..)));
        fs::create_dir_all(tmp_dir.join("gcodes")).unwrap();

        let app = Arc::new(MockHttpApp {
            dir: tmp_dir.clone(),
            max_upload: 512 * 1024,
            require_key: Some("secret-k2-key".to_string()),
            ws_hub: WsHub::new(),
            uploads: Mutex::new(Vec::new()),
        });

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        let stop_pipe = StopPipe::new().unwrap();
        let stop_flag = Arc::new(AtomicBool::new(false));

        let app_srv: Arc<dyn HttpApp> = app.clone();
        let stop_srv = Arc::clone(&stop_flag);
        let stop_rfd = stop_pipe.read_fd();
        let srv = thread::spawn(move || {
            serve_http(listener, app_srv, stop_rfd, stop_srv).unwrap();
        });

        // 1. OPTIONS preflight succeeds without API key + echoes dynamic CORS Origin
        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        c.write_all(
            b"OPTIONS /server/files/upload HTTP/1.1\r\n\
              Host: localhost\r\n\
              Origin: http://k2plus.local\r\n\r\n",
        )
        .unwrap();
        let (st, hdr, _) = read_raw_http_response(&mut c, false);
        assert_eq!(st, 204);
        assert!(hdr.contains("Access-Control-Allow-Origin: http://k2plus.local\r\n"));
        assert!(hdr.contains("Access-Control-Allow-Credentials: true\r\n"));

        // 2. Unauthorized GET /server/info and POST /access/login -> 401
        let mut unauth = TcpStream::connect(addr).unwrap();
        unauth
            .write_all(b"GET /server/info HTTP/1.1\r\nHost: localhost\r\n\r\n")
            .unwrap();
        let (st401, _, _) = read_raw_http_response(&mut unauth, false);
        assert_eq!(st401, 401);
        drop(unauth);

        let mut unauth_login = TcpStream::connect(addr).unwrap();
        unauth_login
            .write_all(
                b"POST /access/login HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n",
            )
            .unwrap();
        let (st_login_401, _, _) = read_raw_http_response(&mut unauth_login, false);
        assert_eq!(st_login_401, 401);
        drop(unauth_login);

        // 3. Keep-alive connection: GET /server/info (with X-Api-Key) + GET /api/version (unwrapped!)
        c.write_all(
            b"GET /server/info HTTP/1.1\r\nHost: localhost\r\nX-Api-Key: secret-k2-key\r\n\r\n\
              GET /api/version HTTP/1.1\r\nHost: localhost\r\nX-Api-Key: secret-k2-key\r\n\r\n",
        )
        .unwrap();
        let (st_info, _, b_info) = read_raw_http_response(&mut c, false);
        assert_eq!(st_info, 200);
        let v_info: Value = serde_json::from_slice(&b_info).unwrap();
        assert_eq!(v_info["result"]["klippy_state"], "ready");

        let (st_octo, _, b_octo) = read_raw_http_response(&mut c, false);
        assert_eq!(st_octo, 200);
        let v_octo: Value = serde_json::from_slice(&b_octo).unwrap();
        assert_eq!(v_octo["server"], "1.5.0");
        assert!(v_octo.get("result").is_none());

        // 4. Streaming >150 KiB multipart upload (larger than 2x 64 KiB buffer!) with SHA-256 checksum
        //    and trailing fields (`root`, `path`, `print`, `checksum` AFTER `file`!)
        let gcode_data: Vec<u8> = (0..180_000).map(|i| b'A' + ((i % 26) as u8)).collect();
        let cksum = sha256_hex(&gcode_data);
        let boundary = "----K2RakerBoundary987654321";
        let mut mp = Vec::new();
        mp.extend_from_slice(
            format!(
                "--{boundary}\r\n\
                 Content-Disposition: form-data; name=\"file\"; filename=\"My Plate #1.gcode\"\r\n\
                 Content-Type: application/octet-stream\r\n\r\n"
            )
            .as_bytes(),
        );
        mp.extend_from_slice(&gcode_data);
        mp.extend_from_slice(
            format!(
                "\r\n--{boundary}\r\n\
                 Content-Disposition: form-data; name=\"path\"\r\n\r\n\
                 sub folder\r\n\
                 --{boundary}\r\n\
                 Content-Disposition: form-data; name=\"print\"\r\n\r\n\
                 true\r\n\
                 --{boundary}\r\n\
                 Content-Disposition: form-data; name=\"checksum\"\r\n\r\n\
                 {cksum}\r\n\
                 --{boundary}--\r\n"
            )
            .as_bytes(),
        );

        let upload_hdr = format!(
            "POST /server/files/upload HTTP/1.1\r\n\
             Host: 127.0.0.1:7126\r\n\
             X-Api-Key: secret-k2-key\r\n\
             Content-Type: multipart/form-data; boundary=\"{boundary}\"\r\n\
             Content-Length: {}\r\n\r\n",
            mp.len()
        );
        c.write_all(upload_hdr.as_bytes()).unwrap();
        // Trickle across tiny 517-byte writes to stress boundary splits!
        for piece in mp.chunks(517) {
            c.write_all(piece).unwrap();
        }
        let (st_up, hdr_up, b_up) = read_raw_http_response(&mut c, false);
        assert_eq!(st_up, 201, "upload body: {}", String::from_utf8_lossy(&b_up));
        assert!(
            hdr_up.contains(
                "Location: http://127.0.0.1:7126/server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode\r\n"
            ),
            "headers: {hdr_up}"
        );
        let v_up: Value = serde_json::from_slice(&b_up).unwrap();
        assert_eq!(v_up["print_started"], true);
        assert_eq!(v_up["item"]["size"], 180_000);
        assert!(v_up.get("result").is_none(), "upload response must be unwrapped");

        // 5. Bad checksum -> 422 Unprocessable Entity + temp file cleaned up
        let bad_mp = format!(
            "--{boundary}\r\n\
             Content-Disposition: form-data; name=\"file\"; filename=\"bad.gcode\"\r\n\r\n\
             G28\r\n\
             --{boundary}\r\n\
             Content-Disposition: form-data; name=\"checksum\"\r\n\r\n\
             0000000000000000000000000000000000000000000000000000000000000000\r\n\
             --{boundary}--\r\n"
        );
        c.write_all(
            format!(
                "POST /api/files/local HTTP/1.1\r\n\
                 Host: localhost\r\n\
                 X-Api-Key: secret-k2-key\r\n\
                 Content-Type: multipart/form-data; boundary={boundary}\r\n\
                 Content-Length: {}\r\n\r\n{}",
                bad_mp.len(),
                bad_mp
            )
            .as_bytes(),
        )
        .unwrap();
        let (st_422, _, _) = read_raw_http_response(&mut c, false);
        assert_eq!(st_422, 422);

        // 6. Range download (`206 Partial Content`, `bytes=10-29`, `bytes=-15`, `HEAD`, `304`, `416`)
        c.write_all(
            b"GET /server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode HTTP/1.1\r\n\
              Host: localhost\r\n\
              X-Api-Key: secret-k2-key\r\n\
              Range: bytes=10-29\r\n\r\n",
        )
        .unwrap();
        let (st_206, hdr_206, b_206) = read_raw_http_response(&mut c, false);
        assert_eq!(st_206, 206);
        assert!(hdr_206.contains("Content-Range: bytes 10-29/180000\r\n"));
        assert_eq!(&b_206, &gcode_data[10..=29]);

        let etag_line = hdr_206
            .lines()
            .find(|l| l.to_ascii_lowercase().starts_with("etag:"))
            .unwrap()
            .split_once(':')
            .unwrap()
            .1
            .trim()
            .to_string();

        // Suffix range `bytes=-15`
        c.write_all(
            b"GET /server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode HTTP/1.1\r\n\
              Host: localhost\r\n\
              X-Api-Key: secret-k2-key\r\n\
              Range: bytes=-15\r\n\r\n",
        )
        .unwrap();
        let (st_suf, _, b_suf) = read_raw_http_response(&mut c, false);
        assert_eq!(st_suf, 206);
        assert_eq!(&b_suf, &gcode_data[180_000 - 15..]);

        // If-None-Match -> 304 Not Modified
        c.write_all(
            format!(
                "GET /server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode HTTP/1.1\r\n\
                 Host: localhost\r\n\
                 X-Api-Key: secret-k2-key\r\n\
                 If-None-Match: {etag_line}\r\n\r\n"
            )
            .as_bytes(),
        )
        .unwrap();
        let (st_304, _, b_304) = read_raw_http_response(&mut c, false);
        assert_eq!(st_304, 304);
        assert!(b_304.is_empty());

        // Unsatisfiable range -> 416
        c.write_all(
            b"GET /server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode HTTP/1.1\r\n\
              Host: localhost\r\n\
              X-Api-Key: secret-k2-key\r\n\
              Range: bytes=999999-\r\n\r\n",
        )
        .unwrap();
        let (st_416, hdr_416, _) = read_raw_http_response(&mut c, false);
        assert_eq!(st_416, 416);
        assert!(hdr_416.contains("Content-Range: bytes */180000\r\n"));

        // 7. DELETE /server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode
        c.write_all(
            b"DELETE /server/files/gcodes/sub%20folder/My%20Plate%20%231.gcode?oneshot=tok123 HTTP/1.1\r\n\
              Host: localhost\r\n\r\n",
        )
        .unwrap();
        let (st_del, _, b_del) = read_raw_http_response(&mut c, false);
        assert_eq!(st_del, 200);
        let v_del: Value = serde_json::from_slice(&b_del).unwrap();
        assert_eq!(v_del["result"]["action"], "delete_file");
        drop(c);

        stop_flag.store(true, Ordering::SeqCst);
        stop_pipe.trigger();
        srv.join().unwrap();
        let _ = fs::remove_dir_all(&tmp_dir);
    }
}
