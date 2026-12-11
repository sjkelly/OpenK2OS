//! RFC 6455 WebSocket server, pure-Rust RFC 3174 SHA-1 handshake, and bounded
//! non-blocking per-client outbound multiplexer for `k2raker`.

use std::collections::VecDeque;
use std::io::{self, Write};
use std::net::{IpAddr, TcpStream};
use std::os::fd::{AsRawFd, RawFd};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::thread;

use data_encoding::BASE64;
use rustc_hash::FxHashMap;
use serde_json::{json, Value};

use crate::{normalize_notify_params, unix_now_f64, ClientNotifyFn, NotifyFn};

const WS_GUID: &[u8] = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

/// Maximum inbound reassembled WebSocket message size (4 MiB).
pub const MAX_WS_MESSAGE_BYTES: usize = 4 * 1024 * 1024;
/// Maximum queued outbound frames per WebSocket client before dropping stalled tab.
pub const MAX_WS_OUTBOUND_FRAMES: usize = 256;
/// Maximum queued outbound bytes per WebSocket client (2 MiB).
pub const MAX_WS_OUTBOUND_BYTES: usize = 2 * 1024 * 1024;
/// Maximum concurrent WebSocket connections.
pub const MAX_WS_CLIENTS: usize = 64;
/// Maximum concurrent background RPC workers across WebSocket connections.
const MAX_WS_RPC_WORKERS: usize = 32;
/// Per-thread stack size for WebSocket client & RPC worker threads (256 KiB).
const WS_THREAD_STACK_BYTES: usize = 256 * 1024;
/// Server keepalive ping interval in milliseconds.
const WS_PING_INTERVAL_MS: libc::c_int = 25_000;

pub const OPCODE_CONTINUATION: u8 = 0x0;
pub const OPCODE_TEXT: u8 = 0x1;
pub const OPCODE_BINARY: u8 = 0x2;
pub const OPCODE_CLOSE: u8 = 0x8;
pub const OPCODE_PING: u8 = 0x9;
pub const OPCODE_PONG: u8 = 0xA;

/// Pure-Rust streaming RFC 3174 / FIPS 180-4 SHA-1 implementation.
#[derive(Clone)]
pub struct Sha1 {
    state: [u32; 5],
    buf: [u8; 64],
    buf_len: usize,
    total_bytes: u64,
}

impl Default for Sha1 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha1 {
    pub const fn new() -> Self {
        Self {
            state: [0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0],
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

    pub fn finalize(mut self) -> [u8; 20] {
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

        let mut out = [0u8; 20];
        for (i, word) in self.state.iter().enumerate() {
            out[i * 4..(i + 1) * 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }

    fn compress_block(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 80];
        for (i, slot) in w.iter_mut().take(16).enumerate() {
            let off = i * 4;
            *slot = u32::from_be_bytes([
                block[off],
                block[off + 1],
                block[off + 2],
                block[off + 3],
            ]);
        }
        for t in 16..80 {
            w[t] = (w[t - 3] ^ w[t - 8] ^ w[t - 14] ^ w[t - 16]).rotate_left(1);
        }

        let mut a = self.state[0];
        let mut b = self.state[1];
        let mut c = self.state[2];
        let mut d = self.state[3];
        let mut e = self.state[4];

        for (t, &wt) in w.iter().enumerate() {
            let (f, k) = if t < 20 {
                ((b & c) | ((!b) & d), 0x5A827999u32)
            } else if t < 40 {
                (b ^ c ^ d, 0x6ED9EBA1u32)
            } else if t < 60 {
                ((b & c) | (b & d) | (c & d), 0x8F1BBCDCu32)
            } else {
                (b ^ c ^ d, 0xCA62C1D6u32)
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(wt);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }

        self.state[0] = self.state[0].wrapping_add(a);
        self.state[1] = self.state[1].wrapping_add(b);
        self.state[2] = self.state[2].wrapping_add(c);
        self.state[3] = self.state[3].wrapping_add(d);
        self.state[4] = self.state[4].wrapping_add(e);
    }
}

pub fn sha1_digest(data: &[u8]) -> [u8; 20] {
    let mut h = Sha1::new();
    h.update(data);
    h.finalize()
}

/// Compute RFC 6455 `Sec-WebSocket-Accept` header value for a client's `Sec-WebSocket-Key`.
pub fn compute_ws_accept(sec_websocket_key: &str) -> String {
    let mut h = Sha1::new();
    h.update(sec_websocket_key.trim().as_bytes());
    h.update(WS_GUID);
    BASE64.encode(&h.finalize())
}

/// Encode an unmasked server-to-client RFC 6455 WebSocket frame.
pub fn encode_ws_frame(opcode: u8, payload: &[u8]) -> Vec<u8> {
    let len = payload.len();
    let head_len = if len <= 125 {
        2
    } else if len <= 65535 {
        4
    } else {
        10
    };
    let mut out = Vec::with_capacity(head_len + len);
    out.push(0x80 | (opcode & 0x0F));
    if len <= 125 {
        out.push(len as u8);
    } else if len <= 65535 {
        out.push(126);
        out.extend_from_slice(&(len as u16).to_be_bytes());
    } else {
        out.push(127);
        out.extend_from_slice(&(len as u64).to_be_bytes());
    }
    out.extend_from_slice(payload);
    out
}

/// Encode a Close frame with optional 16-bit RFC 6455 close status code.
pub fn encode_close_frame(code: Option<u16>, reason: &str) -> Vec<u8> {
    match code {
        Some(c) => {
            let reason_bytes = reason.as_bytes();
            let take = reason_bytes.len().min(123);
            let mut payload = Vec::with_capacity(2 + take);
            payload.extend_from_slice(&c.to_be_bytes());
            payload.extend_from_slice(&reason_bytes[..take]);
            encode_ws_frame(OPCODE_CLOSE, &payload)
        }
        None => encode_ws_frame(OPCODE_CLOSE, &[]),
    }
}

/// Serialize a Moonraker JSON-RPC 2.0 notification into an already-framed WS text frame.
pub fn format_notification_json(method: &str, params: Value) -> Vec<u8> {
    let obj = match normalize_notify_params(params) {
        Some(norm) => json!({
            "jsonrpc": "2.0",
            "method": method,
            "params": norm,
        }),
        None => json!({
            "jsonrpc": "2.0",
            "method": method,
        }),
    };
    serde_json::to_vec(&obj).unwrap_or_else(|_| {
        format!("{{\"jsonrpc\":\"2.0\",\"method\":{method:?}}}").into_bytes()
    })
}

/// Single `O_NONBLOCK | O_CLOEXEC` Linux `eventfd` used to wake a WebSocket client's `poll()` loop.
struct EventFd {
    fd: RawFd,
}

impl EventFd {
    fn new() -> io::Result<Self> {
        let fd = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(Self { fd })
    }

    fn fd(&self) -> RawFd {
        self.fd
    }

    fn notify(&self) {
        let val: u64 = 1;
        unsafe {
            libc::write(
                self.fd,
                &val as *const u64 as *const libc::c_void,
                std::mem::size_of::<u64>(),
            );
        }
    }

    fn drain(&self) {
        let mut val: u64 = 0;
        loop {
            let r = unsafe {
                libc::read(
                    self.fd,
                    &mut val as *mut u64 as *mut libc::c_void,
                    std::mem::size_of::<u64>(),
                )
            };
            if r <= 0 {
                break;
            }
        }
    }
}

impl Drop for EventFd {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.fd);
        }
    }
}

/// Metadata recorded per connected WebSocket client (`server.connection.identify`).
#[derive(Debug, Clone)]
pub struct WsClientMeta {
    pub connection_id: u64,
    pub ip_addr: String,
    pub connected_time: f64,
    pub client_name: String,
    pub version: String,
    pub client_type: String,
    pub url: String,
}

struct OutboundQueue {
    frames: VecDeque<Arc<[u8]>>,
    queued_bytes: usize,
    overflowed: bool,
    closed: bool,
}

/// Thread-safe non-blocking handle to one connected WebSocket client's outbound queue.
pub struct WsClientHandle {
    pub meta: RwLock<WsClientMeta>,
    queue: Mutex<OutboundQueue>,
    wake: EventFd,
}

impl WsClientHandle {
    fn new(connection_id: u64, client_ip: IpAddr) -> io::Result<Arc<Self>> {
        let wake = EventFd::new()?;
        Ok(Arc::new(Self {
            meta: RwLock::new(WsClientMeta {
                connection_id,
                ip_addr: client_ip.to_string(),
                connected_time: unix_now_f64(),
                client_name: String::new(),
                version: String::new(),
                client_type: String::new(),
                url: String::new(),
            }),
            queue: Mutex::new(OutboundQueue {
                frames: VecDeque::with_capacity(16),
                queued_bytes: 0,
                overflowed: false,
                closed: false,
            }),
            wake,
        }))
    }

    /// Enqueue a pre-encoded RFC 6455 frame without blocking.
    /// Marks the client `overflowed` if its outbound queue exceeds capacity.
    pub fn enqueue_raw_frame(&self, frame: Arc<[u8]>) -> bool {
        let mut q = self.queue.lock().unwrap();
        if q.closed || q.overflowed {
            return false;
        }
        if q.frames.len() >= MAX_WS_OUTBOUND_FRAMES
            || q.queued_bytes.saturating_add(frame.len()) > MAX_WS_OUTBOUND_BYTES
        {
            q.overflowed = true;
            q.frames.clear();
            q.queued_bytes = 0;
            drop(q);
            self.wake.notify();
            return false;
        }
        q.queued_bytes += frame.len();
        q.frames.push_back(frame);
        drop(q);
        self.wake.notify();
        true
    }

    /// Enqueue a UTF-8 JSON text payload as an unmasked WS text frame.
    pub fn enqueue_text_bytes(&self, payload: &[u8]) -> bool {
        let frame: Arc<[u8]> = encode_ws_frame(OPCODE_TEXT, payload).into();
        self.enqueue_raw_frame(frame)
    }

    fn mark_closed(&self) {
        let mut q = self.queue.lock().unwrap();
        q.closed = true;
        q.frames.clear();
        q.queued_bytes = 0;
    }
}

/// Dispatcher interface invoked when a WebSocket client sends a JSON-RPC 2.0 text/binary frame.
pub trait WsDispatcher: Send + Sync + 'static {
    /// Returns `true` if the raw JSON-RPC message can execute immediately inline without
    /// blocking on external sockets/processes (e.g. `printer.emergency_stop`, `server.info`,
    /// `server.connection.identify`, `server.websocket.id`).
    fn is_fast_inline(&self, raw_json: &[u8]) -> bool;

    /// Dispatch a single or batch JSON-RPC 2.0 message from `conn_id`.
    /// Returns `Some(response_json_bytes)` for requests with `"id"`, or `None` for notifications.
    fn dispatch_ws_json(&self, conn_id: u64, client_ip: IpAddr, raw_json: &[u8]) -> Option<Vec<u8>>;
}

pub type DisconnectHook = Arc<dyn Fn(u64) + Send + Sync>;

/// Central registry of active WebSocket connections for `k2raker`.
pub struct WsHub {
    next_id: AtomicU64,
    clients: RwLock<FxHashMap<u64, Arc<WsClientHandle>>>,
    disconnect_hook: RwLock<Option<DisconnectHook>>,
    rpc_workers: Arc<AtomicUsize>,
}

impl Default for WsHub {
    fn default() -> Self {
        Self {
            next_id: AtomicU64::new(1),
            clients: RwLock::new(FxHashMap::default()),
            disconnect_hook: RwLock::new(None),
            rpc_workers: Arc::new(AtomicUsize::new(0)),
        }
    }
}

impl WsHub {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    pub fn set_disconnect_hook(&self, hook: DisconnectHook) {
        *self.disconnect_hook.write().unwrap() = Some(hook);
    }

    pub fn count(&self) -> usize {
        self.clients.read().unwrap().len()
    }

    pub fn identify_client(
        &self,
        conn_id: u64,
        client_name: &str,
        version: &str,
        client_type: &str,
        url: &str,
    ) -> bool {
        let clients = self.clients.read().unwrap();
        let Some(handle) = clients.get(&conn_id) else {
            return false;
        };
        let mut meta = handle.meta.write().unwrap();
        meta.client_name = client_name.to_string();
        meta.version = version.to_string();
        meta.client_type = client_type.to_string();
        meta.url = url.to_string();
        true
    }

    pub fn client_meta(&self, conn_id: u64) -> Option<WsClientMeta> {
        self.clients
            .read()
            .unwrap()
            .get(&conn_id)
            .map(|h| h.meta.read().unwrap().clone())
    }

    pub fn list_clients(&self) -> Vec<WsClientMeta> {
        self.clients
            .read()
            .unwrap()
            .values()
            .map(|h| h.meta.read().unwrap().clone())
            .collect()
    }

    /// Broadcast a JSON-RPC 2.0 notification to all connected WebSocket clients.
    /// Pre-encodes the WS frame once into a shared `Arc<[u8]>`.
    pub fn broadcast_notification(&self, method: &str, params: Value) {
        let clients: Vec<Arc<WsClientHandle>> = {
            let map = self.clients.read().unwrap();
            if map.is_empty() {
                return;
            }
            map.values().cloned().collect()
        };
        let json_bytes = format_notification_json(method, params);
        let shared_frame: Arc<[u8]> = encode_ws_frame(OPCODE_TEXT, &json_bytes).into();
        for client in clients {
            client.enqueue_raw_frame(Arc::clone(&shared_frame));
        }
    }

    /// Send a JSON-RPC 2.0 notification to a single WebSocket client (`conn_id`).
    pub fn send_client_notification(&self, conn_id: u64, method: &str, params: Value) {
        let handle = { self.clients.read().unwrap().get(&conn_id).cloned() };
        if let Some(client) = handle {
            let json_bytes = format_notification_json(method, params);
            client.enqueue_text_bytes(&json_bytes);
        }
    }

    pub fn notify_fn(self: &Arc<Self>) -> NotifyFn {
        let hub = Arc::clone(self);
        Arc::new(move |method, params| {
            hub.broadcast_notification(method, params);
        })
    }

    pub fn client_notify_fn(self: &Arc<Self>) -> ClientNotifyFn {
        let hub = Arc::clone(self);
        Arc::new(move |conn_id, method, params| {
            hub.send_client_notification(conn_id, method, params);
        })
    }

    /// Complete the RFC 6455 HTTP `101 Switching Protocols` handshake on `stream` and
    /// run the WebSocket connection loop on the current client thread until disconnect/shutdown.
    pub fn upgrade_and_serve(
        self: &Arc<Self>,
        mut stream: TcpStream,
        client_ip: IpAddr,
        sec_websocket_key: &str,
        initial_leftover: &[u8],
        dispatcher: Arc<dyn WsDispatcher>,
        stop_fd: RawFd,
        stop_flag: &AtomicBool,
    ) -> io::Result<()> {
        if self.count() >= MAX_WS_CLIENTS {
            let _ = stream.write_all(
                b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 19\r\nConnection: close\r\n\r\ntoo many websockets",
            );
            return Ok(());
        }

        let accept_val = compute_ws_accept(sec_websocket_key);
        let resp = format!(
            "HTTP/1.1 101 Switching Protocols\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Accept: {accept_val}\r\n\r\n"
        );
        stream.write_all(resp.as_bytes())?;
        stream.flush()?;
        let _ = stream.set_nodelay(true);
        stream.set_nonblocking(true)?;

        let conn_id = self.next_id.fetch_add(1, Ordering::Relaxed);
        let handle = WsClientHandle::new(conn_id, client_ip)?;
        self.clients
            .write()
            .unwrap()
            .insert(conn_id, Arc::clone(&handle));

        let hub_cleanup = Arc::clone(self);
        let handle_cleanup = Arc::clone(&handle);
        struct ClientGuard {
            hub: Arc<WsHub>,
            handle: Arc<WsClientHandle>,
            conn_id: u64,
        }
        impl Drop for ClientGuard {
            fn drop(&mut self) {
                self.handle.mark_closed();
                self.hub.clients.write().unwrap().remove(&self.conn_id);
                let hook = self.hub.disconnect_hook.read().unwrap().clone();
                if let Some(cb) = hook {
                    cb(self.conn_id);
                }
            }
        }
        let _guard = ClientGuard {
            hub: hub_cleanup,
            handle: handle_cleanup,
            conn_id,
        };

        run_ws_loop(
            stream,
            conn_id,
            client_ip,
            initial_leftover,
            handle,
            dispatcher,
            Arc::clone(&self.rpc_workers),
            stop_fd,
            stop_flag,
        );
        Ok(())
    }
}

enum DecodeResult {
    NeedMore,
    Frame {
        fin: bool,
        opcode: u8,
        payload: Vec<u8>,
        consumed: usize,
    },
    ProtocolError {
        close_code: u16,
        reason: &'static str,
    },
}

fn decode_client_frame(buf: &[u8]) -> DecodeResult {
    if buf.len() < 2 {
        return DecodeResult::NeedMore;
    }
    let b0 = buf[0];
    let b1 = buf[1];
    let fin = (b0 & 0x80) != 0;
    let rsv = b0 & 0x70;
    if rsv != 0 {
        return DecodeResult::ProtocolError {
            close_code: 1002,
            reason: "non-zero RSV bits",
        };
    }
    let opcode = b0 & 0x0F;
    let is_control = (opcode & 0x08) != 0;
    match opcode {
        OPCODE_CONTINUATION
        | OPCODE_TEXT
        | OPCODE_BINARY
        | OPCODE_CLOSE
        | OPCODE_PING
        | OPCODE_PONG => {}
        _ => {
            return DecodeResult::ProtocolError {
                close_code: 1002,
                reason: "unsupported opcode",
            };
        }
    }

    let masked = (b1 & 0x80) != 0;
    if !masked {
        return DecodeResult::ProtocolError {
            close_code: 1002,
            reason: "client frames must be masked",
        };
    }
    let len7 = (b1 & 0x7F) as u64;
    if is_control && (!fin || len7 > 125) {
        return DecodeResult::ProtocolError {
            close_code: 1002,
            reason: "invalid control frame",
        };
    }

    let (payload_len_u64, mut pos) = if len7 <= 125 {
        (len7, 2usize)
    } else if len7 == 126 {
        if buf.len() < 4 {
            return DecodeResult::NeedMore;
        }
        let n = u16::from_be_bytes([buf[2], buf[3]]) as u64;
        (n, 4usize)
    } else {
        if buf.len() < 10 {
            return DecodeResult::NeedMore;
        }
        let n = u64::from_be_bytes([
            buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9],
        ]);
        if (n >> 63) != 0 {
            return DecodeResult::ProtocolError {
                close_code: 1002,
                reason: "negative 64-bit length",
            };
        }
        (n, 10usize)
    };

    if payload_len_u64 > MAX_WS_MESSAGE_BYTES as u64 {
        return DecodeResult::ProtocolError {
            close_code: 1009,
            reason: "frame exceeds maximum size",
        };
    }
    let payload_len = payload_len_u64 as usize;

    if buf.len() < pos + 4 + payload_len {
        return DecodeResult::NeedMore;
    }
    let mask = [buf[pos], buf[pos + 1], buf[pos + 2], buf[pos + 3]];
    pos += 4;
    let mut payload = buf[pos..pos + payload_len].to_vec();
    for (i, byte) in payload.iter_mut().enumerate() {
        *byte ^= mask[i & 3];
    }
    DecodeResult::Frame {
        fin,
        opcode,
        payload,
        consumed: pos + payload_len,
    }
}

#[allow(clippy::too_many_arguments)]
fn run_ws_loop(
    stream: TcpStream,
    conn_id: u64,
    client_ip: IpAddr,
    initial_leftover: &[u8],
    handle: Arc<WsClientHandle>,
    dispatcher: Arc<dyn WsDispatcher>,
    rpc_workers: Arc<AtomicUsize>,
    stop_fd: RawFd,
    stop_flag: &AtomicBool,
) {
    let sock_fd = stream.as_raw_fd();
    let wake_fd = handle.wake.fd();

    let mut rx_buf: Vec<u8> = Vec::with_capacity(4096);
    if !initial_leftover.is_empty() {
        rx_buf.extend_from_slice(initial_leftover);
    }

    let mut frag_opcode: Option<u8> = None;
    let mut frag_buf: Vec<u8> = Vec::new();

    let mut active_tx: Option<(Arc<[u8]>, usize)> = None;
    let mut close_sent = false;
    let mut closing_after_tx = false;
    let mut tmp = [0u8; 8192];

    loop {
        if stop_flag.load(Ordering::Acquire) {
            break;
        }

        // Process any complete frames already in rx_buf before polling
        if !closing_after_tx && !rx_buf.is_empty() {
            let mut fatal_close: Option<(u16, &'static str)> = None;
            loop {
                match decode_client_frame(&rx_buf) {
                    DecodeResult::NeedMore => break,
                    DecodeResult::ProtocolError { close_code, reason } => {
                        fatal_close = Some((close_code, reason));
                        break;
                    }
                    DecodeResult::Frame {
                        fin,
                        opcode,
                        payload,
                        consumed,
                    } => {
                        rx_buf.drain(..consumed);
                        match opcode {
                            OPCODE_PING => {
                                let pong: Arc<[u8]> = encode_ws_frame(OPCODE_PONG, &payload).into();
                                handle.enqueue_raw_frame(pong);
                            }
                            OPCODE_PONG => {}
                            OPCODE_CLOSE => {
                                if !close_sent {
                                    let reply = if payload.len() >= 2 {
                                        let code = u16::from_be_bytes([payload[0], payload[1]]);
                                        let valid = matches!(code, 1000..=1003 | 1007..=1011 | 3000..=4999);
                                        if valid {
                                            encode_close_frame(Some(code), "")
                                        } else {
                                            encode_close_frame(Some(1002), "")
                                        }
                                    } else if payload.is_empty() {
                                        encode_close_frame(None, "")
                                    } else {
                                        encode_close_frame(Some(1002), "")
                                    };
                                    close_sent = true;
                                    handle.enqueue_raw_frame(reply.into());
                                }
                                closing_after_tx = true;
                                break;
                            }
                            OPCODE_TEXT | OPCODE_BINARY => {
                                if frag_opcode.is_some() {
                                    fatal_close = Some((1002, "unexpected new data frame during fragmentation"));
                                    break;
                                }
                                if fin {
                                    if opcode == OPCODE_TEXT && std::str::from_utf8(&payload).is_err() {
                                        fatal_close = Some((1007, "invalid UTF-8"));
                                        break;
                                    }
                                    handle_complete_message(
                                        conn_id,
                                        client_ip,
                                        payload,
                                        &handle,
                                        &dispatcher,
                                        &rpc_workers,
                                    );
                                } else {
                                    frag_opcode = Some(opcode);
                                    frag_buf = payload;
                                }
                            }
                            OPCODE_CONTINUATION => {
                                let Some(orig_op) = frag_opcode else {
                                    fatal_close = Some((1002, "unexpected continuation frame"));
                                    break;
                                };
                                if frag_buf.len().saturating_add(payload.len()) > MAX_WS_MESSAGE_BYTES {
                                    fatal_close = Some((1009, "reassembled message exceeds limit"));
                                    break;
                                }
                                frag_buf.extend_from_slice(&payload);
                                if fin {
                                    frag_opcode = None;
                                    let msg = std::mem::take(&mut frag_buf);
                                    if orig_op == OPCODE_TEXT && std::str::from_utf8(&msg).is_err() {
                                        fatal_close = Some((1007, "invalid UTF-8"));
                                        break;
                                    }
                                    handle_complete_message(
                                        conn_id,
                                        client_ip,
                                        msg,
                                        &handle,
                                        &dispatcher,
                                        &rpc_workers,
                                    );
                                }
                            }
                            _ => {}
                        }
                    }
                }
            }
            if let Some((code, reason)) = fatal_close {
                if !close_sent {
                    close_sent = true;
                    handle.enqueue_raw_frame(encode_close_frame(Some(code), reason).into());
                }
                closing_after_tx = true;
            }
        }

        // Drain outbound queue as far as non-blocking socket buffer permits
        loop {
            if active_tx.is_none() {
                let mut q = handle.queue.lock().unwrap();
                if q.overflowed {
                    return;
                }
                if let Some(frame) = q.frames.pop_front() {
                    q.queued_bytes = q.queued_bytes.saturating_sub(frame.len());
                    active_tx = Some((frame, 0));
                } else {
                    break;
                }
            }
            let Some((ref frame, ref mut off)) = active_tx else {
                break;
            };
            let rem = &frame[*off..];
            let n = unsafe {
                libc::write(
                    sock_fd,
                    rem.as_ptr() as *const libc::c_void,
                    rem.len(),
                )
            };
            if n > 0 {
                *off += n as usize;
                if *off >= frame.len() {
                    active_tx = None;
                }
                continue;
            }
            if n == 0 {
                return;
            }
            let err = io::Error::last_os_error();
            let raw = err.raw_os_error().unwrap_or(0);
            if raw == libc::EINTR {
                continue;
            }
            if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
                break;
            }
            return;
        }

        if closing_after_tx && active_tx.is_none() {
            let empty = handle.queue.lock().unwrap().frames.is_empty();
            if empty {
                break;
            }
        }

        let mut sock_events = if closing_after_tx { 0 } else { libc::POLLIN };
        if active_tx.is_some() {
            sock_events |= libc::POLLOUT;
        }

        let mut pfds = [
            libc::pollfd {
                fd: sock_fd,
                events: sock_events,
                revents: 0,
            },
            libc::pollfd {
                fd: wake_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let nfds: libc::nfds_t = if stop_fd >= 0 { 3 } else { 2 };
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), nfds, WS_PING_INTERVAL_MS) };
        if rc < 0 {
            if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if rc == 0 {
            // Idle timeout: send keepalive Ping frame
            if !closing_after_tx {
                let ping: Arc<[u8]> = encode_ws_frame(OPCODE_PING, b"k2").into();
                handle.enqueue_raw_frame(ping);
            }
            continue;
        }
        if stop_fd >= 0 && (pfds[2].revents & libc::POLLIN) != 0 {
            break;
        }
        if (pfds[1].revents & libc::POLLIN) != 0 {
            handle.wake.drain();
        }
        if (pfds[0].revents & libc::POLLIN) != 0 && !closing_after_tx {
            loop {
                let n = unsafe {
                    libc::read(
                        sock_fd,
                        tmp.as_mut_ptr() as *mut libc::c_void,
                        tmp.len(),
                    )
                };
                if n > 0 {
                    if rx_buf.len().saturating_add(n as usize) > MAX_WS_MESSAGE_BYTES + 64 {
                        if !close_sent {
                            close_sent = true;
                            handle.enqueue_raw_frame(
                                encode_close_frame(Some(1009), "buffer limit exceeded").into(),
                            );
                        }
                        closing_after_tx = true;
                        break;
                    }
                    rx_buf.extend_from_slice(&tmp[..n as usize]);
                    if (n as usize) < tmp.len() {
                        break;
                    }
                    continue;
                }
                if n == 0 {
                    return;
                }
                let err = io::Error::last_os_error();
                let raw = err.raw_os_error().unwrap_or(0);
                if raw == libc::EINTR {
                    continue;
                }
                if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
                    break;
                }
                return;
            }
        }
        if (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0
            && (pfds[0].revents & libc::POLLIN) == 0
        {
            break;
        }
    }
}

fn handle_complete_message(
    conn_id: u64,
    client_ip: IpAddr,
    msg: Vec<u8>,
    handle: &Arc<WsClientHandle>,
    dispatcher: &Arc<dyn WsDispatcher>,
    rpc_workers: &Arc<AtomicUsize>,
) {
    if dispatcher.is_fast_inline(&msg) {
        if let Some(resp_bytes) = dispatcher.dispatch_ws_json(conn_id, client_ip, &msg) {
            handle.enqueue_text_bytes(&resp_bytes);
        }
        return;
    }

    // Spawn blocking RPCs onto a bounded worker so the WS connection continues
    // streaming status/gcode updates and servicing emergency_stop / Ping!
    let cur = rpc_workers.fetch_add(1, Ordering::AcqRel) + 1;
    if cur > MAX_WS_RPC_WORKERS {
        rpc_workers.fetch_sub(1, Ordering::AcqRel);
        // Fallback inline if worker pool is saturated rather than dropping request
        if let Some(resp_bytes) = dispatcher.dispatch_ws_json(conn_id, client_ip, &msg) {
            handle.enqueue_text_bytes(&resp_bytes);
        }
        return;
    }

    let msg_arc: Arc<[u8]> = msg.into();
    let msg_cl = Arc::clone(&msg_arc);
    let handle_cl = Arc::clone(handle);
    let disp_cl = Arc::clone(dispatcher);
    let workers_cl = Arc::clone(rpc_workers);
    let spawn_res = thread::Builder::new()
        .name("k2raker-wsrpc".to_string())
        .stack_size(WS_THREAD_STACK_BYTES)
        .spawn(move || {
            struct WorkerGuard(Arc<AtomicUsize>);
            impl Drop for WorkerGuard {
                fn drop(&mut self) {
                    self.0.fetch_sub(1, Ordering::AcqRel);
                }
            }
            let _g = WorkerGuard(workers_cl);
            if let Some(resp_bytes) = disp_cl.dispatch_ws_json(conn_id, client_ip, &msg_cl) {
                handle_cl.enqueue_text_bytes(&resp_bytes);
            }
        });
    if spawn_res.is_err() {
        rpc_workers.fetch_sub(1, Ordering::AcqRel);
        if let Some(resp_bytes) = dispatcher.dispatch_ws_json(conn_id, client_ip, &msg_arc) {
            handle.enqueue_text_bytes(&resp_bytes);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::StopPipe;
    use std::io::Read;
    use std::net::{Ipv4Addr, TcpListener};
    use std::time::Duration;

    fn hex_encode(bytes: &[u8]) -> String {
        let mut s = String::with_capacity(bytes.len() * 2);
        for b in bytes {
            s.push_str(&format!("{b:02x}"));
        }
        s
    }

    fn build_masked_client_frame(fin: bool, opcode: u8, mask: [u8; 4], payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        out.push((if fin { 0x80 } else { 0x00 }) | (opcode & 0x0F));
        let len = payload.len();
        if len <= 125 {
            out.push(0x80 | (len as u8));
        } else if len <= 65535 {
            out.push(0x80 | 126);
            out.extend_from_slice(&(len as u16).to_be_bytes());
        } else {
            out.push(0x80 | 127);
            out.extend_from_slice(&(len as u64).to_be_bytes());
        }
        out.extend_from_slice(&mask);
        for (i, &b) in payload.iter().enumerate() {
            out.push(b ^ mask[i & 3]);
        }
        out
    }

    fn read_server_frame(stream: &mut TcpStream) -> (u8, Vec<u8>) {
        let mut h = [0u8; 2];
        stream.read_exact(&mut h).unwrap();
        let opcode = h[0] & 0x0F;
        assert_eq!(h[1] & 0x80, 0, "server frames must not be masked");
        let len7 = (h[1] & 0x7F) as usize;
        let len = if len7 <= 125 {
            len7
        } else if len7 == 126 {
            let mut b = [0u8; 2];
            stream.read_exact(&mut b).unwrap();
            u16::from_be_bytes(b) as usize
        } else {
            let mut b = [0u8; 8];
            stream.read_exact(&mut b).unwrap();
            u64::from_be_bytes(b) as usize
        };
        let mut payload = vec![0u8; len];
        if len > 0 {
            stream.read_exact(&mut payload).unwrap();
        }
        (opcode, payload)
    }

    #[test]
    fn sha1_nist_and_rfc6455_vectors() {
        assert_eq!(
            hex_encode(&sha1_digest(b"")),
            "da39a3ee5e6b4b0d3255bfef95601890afd80709"
        );
        assert_eq!(
            hex_encode(&sha1_digest(b"abc")),
            "a9993e364706816aba3e25717850c26c9cd0d89d"
        );
        assert_eq!(
            hex_encode(&sha1_digest(
                b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"
            )),
            "84983e441c3bd26ebaae4aa1f95129e5e54670f1"
        );
        // Multi-chunk streaming boundary test (1,000,000 'a's)
        let mut h = Sha1::new();
        let chunk = [b'a'; 1000];
        for _ in 0..1000 {
            h.update(&chunk);
        }
        assert_eq!(
            hex_encode(&h.finalize()),
            "34aa973cd4c4daa4f61eeb2bdbad27316534016f"
        );
        // RFC 6455 Section 1.3 handshake vector
        assert_eq!(
            compute_ws_accept("dGhlIHNhbXBsZSBub25jZQ=="),
            "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
        );
    }

    struct EchoDispatcher;
    impl WsDispatcher for EchoDispatcher {
        fn is_fast_inline(&self, raw_json: &[u8]) -> bool {
            !std::str::from_utf8(raw_json)
                .unwrap_or("")
                .contains("\"slow_method\"")
        }

        fn dispatch_ws_json(
            &self,
            conn_id: u64,
            _client_ip: IpAddr,
            raw_json: &[u8],
        ) -> Option<Vec<u8>> {
            let v: Value = serde_json::from_slice(raw_json).ok()?;
            if v.get("method").and_then(|m| m.as_str()) == Some("slow_method") {
                thread::sleep(Duration::from_millis(120));
            }
            let id = v.get("id")?.clone();
            Some(
                serde_json::to_vec(&json!({
                    "jsonrpc": "2.0",
                    "result": {
                        "connection_id": conn_id,
                        "method": v.get("method"),
                        "len": raw_json.len(),
                    },
                    "id": id
                }))
                .unwrap(),
            )
        }
    }

    #[test]
    fn websocket_upgrade_fragmentation_ping_concurrent_rpc_and_cleanup() {
        let hub = WsHub::new();
        let disconnected_id = Arc::new(AtomicU64::new(0));
        let disc_cl = Arc::clone(&disconnected_id);
        hub.set_disconnect_hook(Arc::new(move |cid| {
            disc_cl.store(cid, Ordering::SeqCst);
        }));

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let stop_pipe = StopPipe::new().unwrap();
        let stop_flag = Arc::new(AtomicBool::new(false));

        let hub_srv = Arc::clone(&hub);
        let stop_flag_srv = Arc::clone(&stop_flag);
        let stop_rfd = stop_pipe.read_fd();
        let srv = thread::spawn(move || {
            let (stream, peer) = listener.accept().unwrap();
            let disp: Arc<dyn WsDispatcher> = Arc::new(EchoDispatcher);
            hub_srv
                .upgrade_and_serve(
                    stream,
                    peer.ip(),
                    "dGhlIHNhbXBsZSBub25jZQ==",
                    &[],
                    disp,
                    stop_rfd,
                    &stop_flag_srv,
                )
                .unwrap();
        });

        let mut cli = TcpStream::connect(addr).unwrap();
        cli.set_read_timeout(Some(Duration::from_secs(3))).unwrap();

        // Read HTTP 101 headers
        let mut hdr = Vec::new();
        let mut b = [0u8; 1];
        while !hdr.ends_with(b"\r\n\r\n") {
            cli.read_exact(&mut b).unwrap();
            hdr.push(b[0]);
        }
        let hdr_str = String::from_utf8(hdr).unwrap();
        assert!(hdr_str.starts_with("HTTP/1.1 101 Switching Protocols\r\n"));
        assert!(hdr_str.contains("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"));
        assert_eq!(hub.count(), 1);

        // 1. Fragmented text message with an interleaved Ping frame in the middle!
        let part1 = br#"{"jsonrpc":"2.0","method":"server.websocket"#;
        let part2 = br#".id","id":7}"#;
        let mut wire = Vec::new();
        wire.extend_from_slice(&build_masked_client_frame(
            false,
            OPCODE_TEXT,
            [0x11, 0x22, 0x33, 0x44],
            part1,
        ));
        wire.extend_from_slice(&build_masked_client_frame(
            true,
            OPCODE_PING,
            [0xAA, 0xBB, 0xCC, 0xDD],
            b"hello-ping",
        ));
        wire.extend_from_slice(&build_masked_client_frame(
            true,
            OPCODE_CONTINUATION,
            [0x55, 0x66, 0x77, 0x88],
            part2,
        ));
        cli.write_all(&wire).unwrap();

        let (op1, pay1) = read_server_frame(&mut cli);
        assert_eq!(op1, OPCODE_PONG);
        assert_eq!(pay1, b"hello-ping");

        let (op2, pay2) = read_server_frame(&mut cli);
        assert_eq!(op2, OPCODE_TEXT);
        let v2: Value = serde_json::from_slice(&pay2).unwrap();
        assert_eq!(v2["id"], 7);
        assert_eq!(v2["result"]["connection_id"], 1);

        // 2. Send a slow blocking RPC, then immediately send fast `emergency_stop` AND a broadcast
        //    notification; verify fast RPC + broadcast arrive BEFORE slow_method finishes!
        let slow = br#"{"jsonrpc":"2.0","method":"slow_method","id":100}"#;
        let fast = br#"{"jsonrpc":"2.0","method":"printer.emergency_stop","id":101}"#;
        cli.write_all(&build_masked_client_frame(
            true,
            OPCODE_TEXT,
            [1, 2, 3, 4],
            slow,
        ))
        .unwrap();
        cli.write_all(&build_masked_client_frame(
            true,
            OPCODE_TEXT,
            [5, 6, 7, 8],
            fast,
        ))
        .unwrap();
        hub.broadcast_notification("notify_gcode_response", json!(["// action:prompt_begin Cal"]));

        let mut order = Vec::new();
        for _ in 0..3 {
            let (op, pay) = read_server_frame(&mut cli);
            assert_eq!(op, OPCODE_TEXT);
            let val: Value = serde_json::from_slice(&pay).unwrap();
            if let Some(m) = val.get("method").and_then(|x| x.as_str()) {
                assert_eq!(val["params"], json!(["// action:prompt_begin Cal"]));
                order.push(m.to_string());
            } else {
                order.push(val["id"].to_string());
            }
        }
        let pos_fast = order.iter().position(|x| x == "101").unwrap();
        let pos_slow = order.iter().position(|x| x == "100").unwrap();
        assert!(
            pos_fast < pos_slow,
            "emergency_stop (101) must complete before slow_method (100): {order:?}"
        );

        // 3. Extended 16-bit payload frame (> 125 bytes)
        let pad = "x".repeat(300);
        let med_req = format!(
            r#"{{"jsonrpc":"2.0","method":"echo","params":{{"p":"{pad}"}},"id":202}}"#
        );
        cli.write_all(&build_masked_client_frame(
            true,
            OPCODE_TEXT,
            [9, 10, 11, 12],
            med_req.as_bytes(),
        ))
        .unwrap();
        let (op3, pay3) = read_server_frame(&mut cli);
        assert_eq!(op3, OPCODE_TEXT);
        let v3: Value = serde_json::from_slice(&pay3).unwrap();
        assert_eq!(v3["id"], 202);

        // 4. Clean Close handshake triggers disconnect hook
        cli.write_all(&build_masked_client_frame(
            true,
            OPCODE_CLOSE,
            [1, 1, 1, 1],
            &1000u16.to_be_bytes(),
        ))
        .unwrap();
        let (op_close, _) = read_server_frame(&mut cli);
        assert_eq!(op_close, OPCODE_CLOSE);
        drop(cli);

        srv.join().unwrap();
        assert_eq!(hub.count(), 0);
        assert_eq!(disconnected_id.load(Ordering::SeqCst), 1);

        // 5. Verify bounded queue overflow drops stalled client without blocking caller
        let handle = WsClientHandle::new(99, IpAddr::V4(Ipv4Addr::LOCALHOST)).unwrap();
        let big: Arc<[u8]> = vec![0u8; 16 * 1024].into();
        let mut accepted = 0;
        for _ in 0..300 {
            if handle.enqueue_raw_frame(Arc::clone(&big)) {
                accepted += 1;
            }
        }
        assert!(accepted > 0 && accepted <= MAX_WS_OUTBOUND_FRAMES);
        assert!(!handle.enqueue_raw_frame(big));
    }
}
