//! End-to-end integration tests exercising the real `SerialPort` (over a Linux
//! PTY), `BusController`, Unix stream socket server, concurrent clients, quiet
//! mode, lazy/resilient serial open/close/reopen, stale socket cleanup, and
//! `ctl` client functions.

use std::ffi::CStr;
use std::fs;
use std::io;
use std::os::fd::RawFd;
use std::os::unix::net::UnixListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::bus::{BusController, CheckMode};
use crate::client::{ctl_close, ctl_ping, ctl_quiet, ctl_stats, ctl_xfer, CtlXferArgs};
use crate::proto;
use crate::server::{bind_unix_socket, serve, StopPipe};

static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

fn temp_dir(label: &str) -> PathBuf {
    let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
    let p = std::env::temp_dir().join(format!("k2busd-test-{}-{}-{}", std::process::id(), label, seq));
    let _ = fs::remove_dir_all(&p);
    fs::create_dir_all(&p).unwrap();
    p
}

struct PtyPair {
    master_fd: RawFd,
    slave_path: String,
}

impl PtyPair {
    fn open() -> io::Result<Self> {
        let master = unsafe { libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC) };
        if master < 0 {
            return Err(io::Error::last_os_error());
        }
        if unsafe { libc::grantpt(master) } != 0 {
            let err = io::Error::last_os_error();
            unsafe { libc::close(master) };
            return Err(err);
        }
        if unsafe { libc::unlockpt(master) } != 0 {
            let err = io::Error::last_os_error();
            unsafe { libc::close(master) };
            return Err(err);
        }
        let mut name_buf = [0 as libc::c_char; 256];
        if unsafe { libc::ptsname_r(master, name_buf.as_mut_ptr(), name_buf.len()) } != 0 {
            let err = io::Error::last_os_error();
            unsafe { libc::close(master) };
            return Err(err);
        }
        let slave_path = unsafe { CStr::from_ptr(name_buf.as_ptr()) }
            .to_string_lossy()
            .into_owned();

        // Put master in non-blocking raw mode as well so mock motor reads cleanly
        unsafe {
            let flags = libc::fcntl(master, libc::F_GETFL);
            libc::fcntl(master, libc::F_SETFL, flags | libc::O_NONBLOCK);
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(master, &mut tio) == 0 {
                libc::cfmakeraw(&mut tio);
                libc::tcsetattr(master, libc::TCSANOW, &tio);
            }
        }

        Ok(Self {
            master_fd: master,
            slave_path,
        })
    }

    fn read_frame(&self, timeout: Duration) -> Option<Vec<u8>> {
        let deadline = Instant::now() + timeout;
        let mut buf = Vec::new();
        let mut tmp = [0u8; 256];
        while Instant::now() < deadline {
            let rem_ms = deadline
                .saturating_duration_since(Instant::now())
                .as_millis()
                .clamp(1, 50) as libc::c_int;
            let mut pfd = libc::pollfd {
                fd: self.master_fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, rem_ms) };
            if rc > 0 && (pfd.revents & libc::POLLIN) != 0 {
                let n = unsafe {
                    libc::read(
                        self.master_fd,
                        tmp.as_mut_ptr() as *mut libc::c_void,
                        tmp.len(),
                    )
                };
                if n > 0 {
                    buf.extend_from_slice(&tmp[..n as usize]);
                    let (frame, rest) = proto::find_raw_frame(&buf, 256);
                    buf = rest;
                    if let Some(f) = frame {
                        return Some(f);
                    }
                }
            }
        }
        None
    }

    fn write_all(&self, data: &[u8]) {
        let mut off = 0;
        while off < data.len() {
            let n = unsafe {
                libc::write(
                    self.master_fd,
                    data[off..].as_ptr() as *const libc::c_void,
                    data.len() - off,
                )
            };
            if n > 0 {
                off += n as usize;
            } else {
                thread::sleep(Duration::from_millis(1));
            }
        }
    }
}

impl Drop for PtyPair {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.master_fd);
        }
    }
}

struct RunningDaemon {
    stop_pipe: Arc<StopPipe>,
    stop_flag: Arc<AtomicBool>,
    join: Option<thread::JoinHandle<()>>,
}

impl RunningDaemon {
    fn start(serial_path: &str, socket: PathBuf) -> Self {
        let stop_pipe = Arc::new(StopPipe::new().unwrap());
        let stop_flag = Arc::new(AtomicBool::new(false));
        let listener = bind_unix_socket(&socket).unwrap();
        let bus = Arc::new(BusController::new(
            serial_path,
            230400,
            Some(stop_pipe.read_fd()),
        ));

        let sock_cl = socket.clone();
        let stop_fd = stop_pipe.read_fd();
        let flag_cl = Arc::clone(&stop_flag);
        let pipe_keep = Arc::clone(&stop_pipe);
        let join = thread::spawn(move || {
            let _keep = pipe_keep;
            serve(listener, sock_cl, bus, stop_fd, flag_cl, false).unwrap();
        });

        Self {
            stop_pipe,
            stop_flag,
            join: Some(join),
        }
    }

    fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        self.stop_pipe.trigger();
        if let Some(j) = self.join.take() {
            j.join().unwrap();
        }
    }
}

impl Drop for RunningDaemon {
    fn drop(&mut self) {
        self.stop();
    }
}

#[test]
fn pty_roundtrip_noise_retry_quiet_close_and_concurrent_clients() {
    let dir = temp_dir("pty-full");
    let sock = dir.join("k2busd.sock");
    let pty = Arc::new(PtyPair::open().expect("openpty"));
    let mut daemon = RunningDaemon::start(&pty.slave_path, sock.clone());

    // 1. Ping & lazy open check (serial not opened yet)
    let ping = ctl_ping(&sock).unwrap();
    assert_eq!(ping["ok"], true);
    let st0 = ctl_stats(&sock).unwrap();
    assert_eq!(st0["ok"], true);
    assert_eq!(st0["serial_open"], false);
    assert_eq!(st0["tx_frames"], 0);

    // Spawn mock motor responder on PTY master
    let motor_stop = Arc::new(AtomicBool::new(false));
    let motor_stop_cl = Arc::clone(&motor_stop);
    let pty_cl = Arc::clone(&pty);
    let drop_first_for_82 = Arc::new(AtomicBool::new(true));
    let drop_flag = Arc::clone(&drop_first_for_82);
    let motor_thread = thread::spawn(move || {
        let cfs_noise = proto::decode_hex("f7 01 07 0c 10 c4 a7 18 42 50").unwrap();
        while !motor_stop_cl.load(Ordering::Relaxed) {
            let Some(req) = pty_cl.read_frame(Duration::from_millis(50)) else {
                continue;
            };
            let addr = req[1];
            let func = req.get(4).copied().unwrap_or(0);
            if addr == 0x82 && func == 0x0c && drop_flag.swap(false, Ordering::SeqCst) {
                // Drop first read to 0x82 so retry path is exercised over real PTY
                continue;
            }
            if addr == 0x81 && func == 0x0c {
                // Prepend noise + bad CRC + late CFS reply before valid healthy reply
                let healthy =
                    proto::decode_hex("f7 81 0b 00 0c 00 00 00 00 00 00 00 00 fb").unwrap();
                let mut bad_crc = healthy.clone();
                *bad_crc.last_mut().unwrap() ^= 0xff;
                let mut burst = vec![0xaa, 0xbb];
                burst.extend_from_slice(&bad_crc);
                burst.extend_from_slice(&cfs_noise);
                burst.extend_from_slice(&healthy);
                // Split into two writes to exercise poll() reassembly
                pty_cl.write_all(&burst[..12]);
                thread::sleep(Duration::from_millis(5));
                pty_cl.write_all(&burst[12..]);
            } else if addr == 0x82 && func == 0x0c {
                let reply = proto::build_frame(0x82, &[0x00, 0x0c, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();
                pty_cl.write_all(&reply);
            } else {
                // Echo back addr and func with 1-byte marker payload
                let marker = req.get(5).copied().unwrap_or(0);
                let reply = proto::build_frame(addr, &[0x00, func, marker]).unwrap();
                pty_cl.write_all(&reply);
            }
        }
    });

    // 2. Xfer to 0x81 with noise + bad CRC + late CFS -> valid healthy reply
    let r1 = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "000c0b".into(),
            read_len: 64,
            timeout_ms: 500,
            mode: CheckMode::Strict,
            retry: None,
            force: false,
        },
    )
    .unwrap();
    assert_eq!(r1["ok"], true);
    assert_eq!(r1["resp"], "f7810b000c0000000000000000fb");
    assert_eq!(r1["retried"], false);
    assert_eq!(r1["read_failed"], false);
    let rejects = r1["rejects"].as_array().unwrap();
    assert!(rejects.iter().any(|v| v == "crc"));
    assert!(rejects.iter().any(|v| v == "addr"));

    // 3. Xfer to 0x82 -> first attempt dropped, automatic read retry succeeds
    let r2 = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x82,
            payload_hex: "000c0b".into(),
            read_len: 64,
            timeout_ms: 120,
            mode: CheckMode::Strict,
            retry: None,
            force: false,
        },
    )
    .unwrap();
    assert_eq!(r2["ok"], true);
    assert_eq!(r2["retried"], true);
    assert_eq!(r2["read_failed"], false);
    assert!(r2["resp"].as_str().unwrap().starts_with("f7820b000c"));

    // 4. Quiet mode suppresses non-force, allows force, then clears
    let q_on = ctl_quiet(&sock, true, Some(5000)).unwrap();
    assert_eq!(q_on["ok"], true);
    assert_eq!(q_on["quiet"], true);

    let r_sup = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "000811".into(),
            read_len: 64,
            timeout_ms: 200,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: false,
        },
    )
    .unwrap();
    assert_eq!(r_sup["ok"], false);
    assert_eq!(r_sup["suppressed"], true);
    assert_eq!(r_sup["quiet"], true);

    let r_force = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "001102".into(),
            read_len: 64,
            timeout_ms: 300,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: true,
        },
    )
    .unwrap();
    assert_eq!(r_force["ok"], true);
    assert_eq!(
        r_force["resp"],
        proto::encode_hex(&proto::build_frame(0x81, &[0x00, 0x11, 0x02]).unwrap())
    );

    let q_off = ctl_quiet(&sock, false, None).unwrap();
    assert_eq!(q_off["ok"], true);
    assert_eq!(q_off["quiet"], false);

    // 5. Concurrent clients: 6 threads x 4 requests each -> serialized cleanly
    let mut workers = Vec::new();
    for tid in 0u8..6 {
        let s = sock.clone();
        workers.push(thread::spawn(move || {
            for step in 0u8..4 {
                let marker = tid * 16 + step;
                let payload = format!("0011{:02x}", marker);
                let resp = ctl_xfer(
                    &s,
                    &CtlXferArgs {
                        addr: 0x83 + (tid % 2),
                        payload_hex: payload,
                        read_len: 64,
                        timeout_ms: 500,
                        mode: CheckMode::Strict,
                        retry: Some(false),
                        force: false,
                    },
                )
                .unwrap();
                assert_eq!(resp["ok"], true, "concurrent xfer failed: {resp}");
                let expected = proto::encode_hex(
                    &proto::build_frame(0x83 + (tid % 2), &[0x00, 0x11, marker]).unwrap(),
                );
                assert_eq!(resp["resp"], expected);
            }
        }));
    }
    for w in workers {
        w.join().unwrap();
    }

    // 6. Close and lazy reopen serial cleanly
    let st_open = ctl_stats(&sock).unwrap();
    assert_eq!(st_open["serial_open"], true);
    assert!(st_open["tx_frames"].as_u64().unwrap() >= 27);
    assert_eq!(st_open["bus_errors"]["retries"], 1);
    assert_eq!(st_open["quiet_suppressed"], 1);

    let closed = ctl_close(&sock).unwrap();
    assert_eq!(closed["ok"], true);
    assert_eq!(closed["serial_open"], false);
    assert_eq!(ctl_stats(&sock).unwrap()["serial_open"], false);

    let after_reopen = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "001102".into(),
            read_len: 64,
            timeout_ms: 300,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: false,
        },
    )
    .unwrap();
    assert_eq!(after_reopen["ok"], true);
    assert_eq!(ctl_stats(&sock).unwrap()["serial_open"], true);

    // 7. Clean shutdown removes socket file
    motor_stop.store(true, Ordering::SeqCst);
    daemon.stop();
    motor_thread.join().unwrap();
    assert!(!sock.exists(), "socket file should be removed on clean shutdown");
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn lazy_open_recovers_when_serial_appears_later() {
    let dir = temp_dir("lazy-appear");
    let sock = dir.join("k2busd.sock");
    let serial_link = dir.join("ttyS5-mock");
    let mut daemon = RunningDaemon::start(serial_link.to_str().unwrap(), sock.clone());

    // Daemon started cleanly even though serial device does not exist yet
    assert_eq!(ctl_ping(&sock).unwrap()["ok"], true);
    let err_resp = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "000c0b".into(),
            read_len: 64,
            timeout_ms: 100,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: false,
        },
    )
    .unwrap();
    assert_eq!(err_resp["ok"], false);
    assert!(err_resp["error"].as_str().unwrap().contains("cannot open"));

    // Now the serial device appears (symlink to a real PTY)
    let pty = Arc::new(PtyPair::open().unwrap());
    std::os::unix::fs::symlink(&pty.slave_path, &serial_link).unwrap();

    let stop_m = Arc::new(AtomicBool::new(false));
    let stop_m_cl = Arc::clone(&stop_m);
    let pty_cl = Arc::clone(&pty);
    let m = thread::spawn(move || {
        while !stop_m_cl.load(Ordering::Relaxed) {
            if let Some(req) = pty_cl.read_frame(Duration::from_millis(30)) {
                let rep = proto::build_frame(req[1], &[0x00, req[4], 0x42]).unwrap();
                pty_cl.write_all(&rep);
            }
        }
    });

    let ok_resp = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "001102".into(),
            read_len: 64,
            timeout_ms: 300,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: false,
        },
    )
    .unwrap();
    assert_eq!(ok_resp["ok"], true);
    assert_eq!(
        ok_resp["resp"],
        proto::encode_hex(&proto::build_frame(0x81, &[0x00, 0x11, 0x42]).unwrap())
    );

    stop_m.store(true, Ordering::SeqCst);
    daemon.stop();
    m.join().unwrap();
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn stale_socket_is_cleaned_and_active_socket_is_refused() {
    let dir = temp_dir("stale-sock");
    let sock = dir.join("k2busd.sock");

    // Create and immediately drop a listener, leaving a stale socket file behind
    {
        let _l = UnixListener::bind(&sock).unwrap();
    }
    assert!(sock.exists());

    // bind_unix_socket should remove stale socket and succeed
    let live = bind_unix_socket(&sock).unwrap();

    // While live is listening, a second bind must fail with AddrInUse
    let dup = bind_unix_socket(&sock);
    assert!(dup.is_err());
    assert_eq!(dup.unwrap_err().kind(), io::ErrorKind::AddrInUse);

    drop(live);

    // Non-socket regular file must never be deleted
    let reg = dir.join("not-a-socket");
    fs::write(&reg, b"keep").unwrap();
    let err = bind_unix_socket(&reg).unwrap_err();
    assert_eq!(err.kind(), io::ErrorKind::AlreadyExists);
    assert_eq!(fs::read(&reg).unwrap(), b"keep");

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn serial_port_configures_raw_termios_and_exclusive_lock() {
    use crate::serial::SerialPort;

    let pty = PtyPair::open().expect("openpty");
    let mut port = SerialPort::open(&pty.slave_path, 230400).expect("open slave");

    let mut tio: libc::termios = unsafe { std::mem::zeroed() };
    assert_eq!(unsafe { libc::tcgetattr(port.raw_fd(), &mut tio) }, 0);
    assert_eq!(tio.c_cflag & libc::CSIZE, libc::CS8);
    assert_ne!(tio.c_cflag & libc::CLOCAL, 0);
    assert_ne!(tio.c_cflag & libc::CREAD, 0);
    assert_eq!(tio.c_cflag & (libc::PARENB | libc::CSTOPB | libc::CRTSCTS), 0);
    assert_eq!(
        tio.c_lflag & (libc::ECHO | libc::ECHONL | libc::ICANON | libc::ISIG | libc::IEXTEN),
        0
    );
    assert_eq!(tio.c_oflag & libc::OPOST, 0);
    assert_eq!(tio.c_iflag & (libc::IXON | libc::IXOFF | libc::ICRNL), 0);
    assert_eq!(tio.c_cc[libc::VMIN], 0);
    assert_eq!(tio.c_cc[libc::VTIME], 0);
    assert_eq!(unsafe { libc::cfgetispeed(&tio) }, libc::B230400);
    assert_eq!(unsafe { libc::cfgetospeed(&tio) }, libc::B230400);

    // Live baud switch on the same open descriptor (used by `enter_mcu_boot_klipper` 1.25M/625k/230.4k -> 115200)
    port.set_baud(1_250_000).expect("set_baud 1250000 BOTHER");
    port.set_baud(625_000).expect("set_baud 625000 BOTHER");
    port.set_baud(115200).expect("set_baud 115200");
    assert_eq!(unsafe { libc::tcgetattr(port.raw_fd(), &mut tio) }, 0);
    assert_eq!(unsafe { libc::cfgetispeed(&tio) }, libc::B115200);
    assert_eq!(unsafe { libc::cfgetospeed(&tio) }, libc::B115200);
    assert!(port.set_baud(123_456).is_err());

    // Second open must fail due to exclusive flock
    let dup = SerialPort::open(&pty.slave_path, 230400);
    assert!(dup.is_err());
    assert_eq!(dup.err().unwrap().kind(), io::ErrorKind::WouldBlock);

    // Dropping releases the lock so reopen succeeds
    drop(port);
    let reopened = SerialPort::open(&pty.slave_path, 230400);
    assert!(reopened.is_ok());
}

#[test]
fn daemon_blocks_unsafe_writes_and_serves_ctl_param_faults_temps() {
    use crate::client::{ctl_err_detail, ctl_faults, ctl_param_read, ctl_param_write, ctl_temps};
    use crate::proto::ParamType;
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    let dir = temp_dir("guardrails-ctl");
    let sock = dir.join("k2busd.sock");
    let pty = Arc::new(PtyPair::open().expect("openpty"));
    let mut daemon = RunningDaemon::start(&pty.slave_path, sock.clone());

    let stop_m = Arc::new(AtomicBool::new(false));
    let stop_cl = Arc::clone(&stop_m);
    let pty_cl = Arc::clone(&pty);
    let ram = Arc::new(Mutex::new(HashMap::<u8, Vec<u8>>::from([(
        0x46,
        100.0_f32.to_le_bytes().to_vec(),
    )])));
    let ram_cl = Arc::clone(&ram);
    let tx_seen = Arc::new(Mutex::new(Vec::<Vec<u8>>::new()));
    let tx_cl = Arc::clone(&tx_seen);

    let m = thread::spawn(move || {
        let mut staged = HashMap::<u8, Vec<u8>>::new();
        while !stop_cl.load(Ordering::Acquire) {
            if let Some(req) = pty_cl.read_frame(Duration::from_millis(50)) {
                tx_cl.lock().unwrap().push(req.clone());
                let addr = req[1];
                let func = req[4];
                let payload = &req[5..req.len() - 1];
                let rep = match (func, payload.first().copied()) {
                    (0x0C, Some(0x0B)) => {
                        proto::build_frame(addr, &[0x00, 0x0C, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap()
                    }
                    (0x13, _) => {
                        if addr == 0x81 {
                            let mut p = vec![0x00u8, proto::FUNC_ERR_DETAIL];
                            p.extend_from_slice(&0u32.to_le_bytes());
                            p.extend_from_slice(&0.25_f32.to_le_bytes());
                            p.extend_from_slice(&0x024Bu16.to_le_bytes());
                            p.extend_from_slice(&0x9999u16.to_le_bytes());
                            p.extend_from_slice(&0x9999u16.to_le_bytes());
                            p.extend_from_slice(&2048u16.to_le_bytes());
                            p.extend_from_slice(&2048u16.to_le_bytes());
                            p.extend_from_slice(&1020u16.to_le_bytes());
                            p.extend_from_slice(&24500u16.to_le_bytes());
                            p.push(2); // passed
                            p.push(1); // boot_confirmed
                            proto::build_frame(addr, &p).unwrap()
                        } else if addr == 0x82 {
                            // Short stock reply
                            proto::build_frame(addr, &[0x00, proto::FUNC_ERR_DETAIL, 0x01, 0x02])
                                .unwrap()
                        } else {
                            continue;
                        }
                    }
                    (0x08, Some(0x11)) => {
                        let mut p = vec![0x00, 0x08];
                        p.extend_from_slice(&48.5_f32.to_le_bytes());
                        proto::build_frame(addr, &p).unwrap()
                    }
                    (0x06, Some(0x02)) if payload.len() >= 2 => {
                        let pid = payload[1];
                        let guard = ram_cl.lock().unwrap();
                        if let Some(bytes) = guard.get(&pid) {
                            let mut p = vec![0x00, 0x06];
                            p.extend_from_slice(bytes);
                            proto::build_frame(addr, &p).unwrap()
                        } else {
                            proto::build_frame(addr, &[0x00, 0x06, 0xAF]).unwrap()
                        }
                    }
                    (0x06, Some(0x01)) if payload.len() >= 2 => {
                        let pid = payload[1];
                        let val = payload[2..].to_vec();
                        staged.insert(pid, val.clone());
                        let mut p = vec![0x00, 0x06];
                        p.extend_from_slice(&val);
                        proto::build_frame(addr, &p).unwrap()
                    }
                    (0x06, Some(0x03)) => {
                        let mut guard = ram_cl.lock().unwrap();
                        for (k, v) in staged.drain() {
                            guard.insert(k, v);
                        }
                        proto::build_frame(addr, &[0x00, 0x06, 0x01]).unwrap()
                    }
                    _ => continue,
                };
                pty_cl.write_all(&rep);
            }
        }
    });

    // 1. Flash opcode 0x07 & blocked RAM writes (0x09, 0x5e) are blocked BEFORE TX
    for bad_hex in ["000703", "000705460000c842", "0006015e0100", "0006010900000000"] {
        let resp = ctl_xfer(
            &sock,
            &CtlXferArgs {
                addr: 0x81,
                payload_hex: bad_hex.into(),
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: Some(false),
                force: true,
            },
        )
        .unwrap();
        assert_eq!(resp["ok"], false, "expected {bad_hex} to be blocked");
        assert!(
            resp["error"]
                .as_str()
                .unwrap_or("")
                .contains("blocked for safety"),
            "unexpected error for {bad_hex}: {resp}"
        );
    }
    assert!(
        tx_seen.lock().unwrap().is_empty(),
        "blocked frames must never hit the serial bus"
    );

    // 2. ctl_faults, ctl_err_detail & ctl_temps
    let faults = ctl_faults(&sock, &[0x81], 300, false).unwrap();
    assert_eq!(faults["ok"], true);
    assert_eq!(faults["motors"]["x"]["has_error"], false);

    let ed = ctl_err_detail(&sock, &[0x81, 0x82, 0x83], 200, false).unwrap();
    assert_eq!(ed["ok"], true);
    assert_eq!(ed["motors"]["x"]["ok"], true);
    assert_eq!(ed["motors"]["x"]["k2foc"], true);
    assert_eq!(ed["motors"]["x"]["detail"]["flash_key_ok"], true);
    assert_eq!(ed["motors"]["x"]["detail"]["shunt_probe"], "passed");
    assert_eq!(ed["motors"]["x"]["detail"]["boot_confirmed"], true);
    assert_eq!(ed["motors"]["y"]["ok"], true);
    assert_eq!(ed["motors"]["y"]["k2foc"], false);
    assert_eq!(ed["motors"]["y"]["raw_payload_hex"], "0102");
    assert_eq!(ed["motors"]["z"]["ok"], false);

    let temps = ctl_temps(&sock, &[0x81], 300, false).unwrap();
    assert_eq!(temps["ok"], true);
    assert_eq!(temps["motors"]["x"]["temp_c"], 48.5);

    // 3. ctl_param_read & ctl_param_write (apply + readback verify)
    let r1 = ctl_param_read(&sock, 0x81, 0x46, ParamType::Float, 300, false).unwrap();
    assert_eq!(r1["value"], 100.0);

    let w1 = ctl_param_write(&sock, 0x81, 0x46, "300", ParamType::Float, 300, false).unwrap();
    assert_eq!(w1["ok"], true);
    assert_eq!(w1["verified"], true);
    assert_eq!(w1["value"], 300.0);

    // Blocked write rejected via ctl_param_write too
    assert!(ctl_param_write(&sock, 0x81, 0x5E, "1", ParamType::Uint16, 300, false).is_err());

    stop_m.store(true, Ordering::SeqCst);
    daemon.stop();
    m.join().unwrap();
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn background_monitor_polls_over_pty_yields_to_foreground_and_halts_on_quiet() {
    use crate::client::{ctl_configure_monitor, ctl_monitor};
    use serde_json::json;
    use std::sync::Mutex;

    let dir = temp_dir("monitor-pty");
    let sock = dir.join("k2busd.sock");
    let pty = Arc::new(PtyPair::open().expect("openpty"));
    let mut daemon = RunningDaemon::start(&pty.slave_path, sock.clone());

    // Default startup: monitor disabled, zero bus frames
    let m0 = ctl_monitor(&sock).unwrap();
    assert_eq!(m0["ok"], true);
    assert_eq!(m0["enabled"], false);
    assert_eq!(ctl_stats(&sock).unwrap()["tx_frames"], 0);

    let stop_m = Arc::new(AtomicBool::new(false));
    let stop_cl = Arc::clone(&stop_m);
    let pty_cl = Arc::clone(&pty);
    let wire_tx = Arc::new(Mutex::new(Vec::<Vec<u8>>::new()));
    let wire_cl = Arc::clone(&wire_tx);
    let inject_x_fault = Arc::new(AtomicBool::new(false));
    let fault_cl = Arc::clone(&inject_x_fault);

    let responder = thread::spawn(move || {
        while !stop_cl.load(Ordering::Acquire) {
            let Some(req) = pty_cl.read_frame(Duration::from_millis(25)) else {
                continue;
            };
            wire_cl.lock().unwrap().push(req.clone());
            // Simulate ~5ms RS485 wire + controller turnaround
            thread::sleep(Duration::from_millis(5));
            let addr = req[1];
            let func = req[4];
            let sub = req.get(5).copied().unwrap_or(0);
            let rep = if addr == 0x01 {
                // CFS measuring (ff 0a) or 001008
                proto::build_frame(0x01, &[0x00, func, 25, 42, 0x00, 0x02, 0x01, 0x01]).unwrap()
            } else if func == 0x0C && sub == 0x0B {
                if addr == 0x81 && fault_cl.load(Ordering::Acquire) {
                    proto::build_frame(addr, &[0x02, 0x0C, 0x00, 0x01, 0, 0, 0, 0, 0, 0]).unwrap()
                } else {
                    proto::build_frame(addr, &[0x00, 0x0C, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap()
                }
            } else if func == 0x08 && sub == 0x11 {
                let temp = 42.0_f32 + ((addr - 0x81) as f32) * 1.5;
                let mut p = vec![0x00, 0x08];
                p.extend_from_slice(&temp.to_le_bytes());
                proto::build_frame(addr, &p).unwrap()
            } else {
                proto::build_frame(addr, &[0x00, func, sub]).unwrap()
            };
            pty_cl.write_all(&rep);
        }
    });

    // Enable background polling for 4 motors + CFS
    let ack = ctl_configure_monitor(
        &sock,
        &json!({
            "enabled": true,
            "motors": [
                {"name": "x", "addr": 0x81},
                {"name": "y", "addr": 0x82},
                {"name": "z", "addr": 0x83},
                {"name": "z1", "addr": 0x84}
            ],
            "fault_interval_ms": 60,
            "temp_interval_ms": 90,
            "cfs_addr": 1,
            "cfs_interval_ms": 70,
            "cfs_cmds": ["ff0a", "001008"]
        }),
    )
    .unwrap();
    assert_eq!(ack["ok"], true);
    assert_eq!(ack["enabled"], true);

    // Wait until initial cycle populates all 4 motors + 2 CFS cmds
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut snap = ctl_monitor(&sock).unwrap();
    while Instant::now() < deadline {
        snap = ctl_monitor(&sock).unwrap();
        let all_motors = ["x", "y", "z", "z1"].iter().all(|m| {
            !snap["motors"][m]["protection"].is_null() && !snap["motors"][m]["temp"].is_null()
        });
        let all_cfs = snap["cfs"]["replies"].get("ff0a").is_some()
            && snap["cfs"]["replies"].get("001008").is_some();
        if all_motors && all_cfs {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    assert!(!snap["motors"]["x"]["protection"].is_null());
    assert_eq!(snap["motors"]["x"]["temp"]["temp_c"], 42.0);
    assert_eq!(snap["motors"]["z1"]["temp"]["temp_c"], 46.5);
    assert!(snap["cfs"]["replies"]["ff0a"].as_str().is_some());
    assert!(snap["cfs"]["replies"]["001008"].as_str().is_some());

    // Verify get_monitor RAM lookup latency (< 1 ms over real Unix socket)
    let t0 = Instant::now();
    let fast_snap = ctl_monitor(&sock).unwrap();
    let elapsed = t0.elapsed();
    assert_eq!(fast_snap["ok"], true);
    assert!(
        elapsed < Duration::from_millis(5),
        "get_monitor took {:?}",
        elapsed
    );

    // Foreground xfer preempts cleanly while background polling is active
    let fg_t0 = Instant::now();
    let fg = ctl_xfer(
        &sock,
        &CtlXferArgs {
            addr: 0x81,
            payload_hex: "001102".into(),
            read_len: 64,
            timeout_ms: 200,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: true,
        },
    )
    .unwrap();
    assert_eq!(fg["ok"], true);
    assert!(
        fg_t0.elapsed() < Duration::from_millis(40),
        "foreground xfer delayed behind background cycle: {:?}",
        fg_t0.elapsed()
    );

    // Quiet mode immediately halts all background monitor TX frames on the wire
    ctl_quiet(&sock, true, Some(5000)).unwrap();
    // Allow any single in-flight ~5ms frame to finish draining
    thread::sleep(Duration::from_millis(20));
    let count_at_quiet = wire_tx.lock().unwrap().len();
    thread::sleep(Duration::from_millis(140));
    assert_eq!(
        wire_tx.lock().unwrap().len(),
        count_at_quiet,
        "zero background TX frames allowed while set_quiet is active"
    );

    // Inject motor X tracking fault and release quiet mode -> picked up automatically
    inject_x_fault.store(true, Ordering::Release);
    ctl_quiet(&sock, false, None).unwrap();
    let dl2 = Instant::now() + Duration::from_secs(2);
    loop {
        let s = ctl_monitor(&sock).unwrap();
        if s["motors"]["x"]["protection"]["has_error"] == true {
            assert_eq!(
                s["motors"]["x"]["protection"]["errors"][0],
                "excessive position tracking error"
            );
            break;
        }
        assert!(Instant::now() < dl2, "fault not observed after quiet off");
        thread::sleep(Duration::from_millis(15));
    }

    stop_m.store(true, Ordering::Release);
    daemon.stop();
    responder.join().unwrap();
    let _ = fs::remove_dir_all(&dir);
}
