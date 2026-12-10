//! End-to-end CLI binary tests: spawn the actual `k2busd` executable, talk to
//! it via `k2busd ctl ping|stats|quiet|xfer|close`, and verify clean SIGTERM
//! shutdown removes the socket file.

use std::ffi::CStr;
use std::fs;
use std::os::fd::RawFd;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use serde_json::Value;

fn bin() -> &'static str {
    env!("CARGO_BIN_EXE_k2busd")
}

struct PtyMaster {
    fd: RawFd,
    slave_path: String,
}

impl PtyMaster {
    fn open() -> Self {
        let master = unsafe { libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC) };
        assert!(master >= 0);
        assert_eq!(unsafe { libc::grantpt(master) }, 0);
        assert_eq!(unsafe { libc::unlockpt(master) }, 0);
        let mut buf = [0 as libc::c_char; 256];
        assert_eq!(unsafe { libc::ptsname_r(master, buf.as_mut_ptr(), buf.len()) }, 0);
        let slave_path = unsafe { CStr::from_ptr(buf.as_ptr()) }
            .to_string_lossy()
            .into_owned();
        unsafe {
            let flags = libc::fcntl(master, libc::F_GETFL);
            libc::fcntl(master, libc::F_SETFL, flags | libc::O_NONBLOCK);
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(master, &mut tio) == 0 {
                libc::cfmakeraw(&mut tio);
                libc::tcsetattr(master, libc::TCSANOW, &tio);
            }
        }
        Self { fd: master, slave_path }
    }
}

impl Drop for PtyMaster {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.fd);
        }
    }
}

#[test]
fn cli_daemon_ctl_subcommands_and_sigterm_cleanup() {
    let dir: PathBuf = std::env::temp_dir().join(format!("k2busd-cli-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let sock = dir.join("k2busd.sock");
    let pty = Arc::new(PtyMaster::open());

    let mut child = Command::new(bin())
        .args([
            "--serial",
            &pty.slave_path,
            "--baud",
            "230400",
            "--socket",
            sock.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn k2busd");

    // Wait up to 2s for socket to appear
    let deadline = Instant::now() + Duration::from_secs(2);
    while !sock.exists() && Instant::now() < deadline {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(sock.exists(), "daemon did not bind socket in time");

    // Mock motor thread responding to 0x81 000c0b
    let stop_motor = Arc::new(AtomicBool::new(false));
    let stop_cl = Arc::clone(&stop_motor);
    let pty_cl = Arc::clone(&pty);
    let responder = thread::spawn(move || {
        let healthy = k2busd::proto::decode_hex("f7 81 0b 00 0c 00 00 00 00 00 00 00 00 fb").unwrap();
        let mut buf = Vec::new();
        let mut tmp = [0u8; 128];
        while !stop_cl.load(Ordering::Relaxed) {
            let mut pfd = libc::pollfd {
                fd: pty_cl.fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, 25) };
            if rc > 0 && (pfd.revents & libc::POLLIN) != 0 {
                let n = unsafe {
                    libc::read(pty_cl.fd, tmp.as_mut_ptr() as *mut libc::c_void, tmp.len())
                };
                if n > 0 {
                    buf.extend_from_slice(&tmp[..n as usize]);
                    let (frame, rest) = k2busd::proto::find_raw_frame(&buf, 256);
                    buf = rest;
                    if frame.is_some() {
                        unsafe {
                            libc::write(
                                pty_cl.fd,
                                healthy.as_ptr() as *const libc::c_void,
                                healthy.len(),
                            );
                        }
                    }
                }
            }
        }
    });

    // k2busd ctl ping
    let out = Command::new(bin())
        .args(["ctl", "--socket", sock.to_str().unwrap(), "ping"])
        .output()
        .unwrap();
    assert!(out.status.success(), "ctl ping failed: {:?}", out);
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["ok"], true);

    // k2busd ctl xfer 0x81 000c0b
    let out = Command::new(bin())
        .args([
            "ctl",
            "--socket",
            sock.to_str().unwrap(),
            "xfer",
            "0x81",
            "000c0b",
        ])
        .output()
        .unwrap();
    assert!(out.status.success(), "ctl xfer failed: {:?}", out);
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["ok"], true);
    assert_eq!(v["resp"], "f7810b000c0000000000000000fb");

    // k2busd ctl quiet on -> ctl xfer suppressed (exits non-zero) -> ctl quiet off
    let out = Command::new(bin())
        .args(["ctl", "--socket", sock.to_str().unwrap(), "quiet", "on"])
        .output()
        .unwrap();
    assert!(out.status.success());

    let out = Command::new(bin())
        .args([
            "ctl",
            "--socket",
            sock.to_str().unwrap(),
            "xfer",
            "129",
            "000c0b",
        ])
        .output()
        .unwrap();
    assert!(!out.status.success(), "expected suppressed xfer to exit non-zero");
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["suppressed"], true);

    let out = Command::new(bin())
        .args(["ctl", "--socket", sock.to_str().unwrap(), "quiet", "off"])
        .output()
        .unwrap();
    assert!(out.status.success());

    // k2busd ctl monitor (default disabled, zero surprise bus frames)
    let out = Command::new(bin())
        .args(["ctl", "--socket", sock.to_str().unwrap(), "monitor"])
        .output()
        .unwrap();
    assert!(out.status.success(), "ctl monitor failed: {:?}", out);
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["ok"], true);
    assert_eq!(v["enabled"], false);

    // k2busd ctl stats
    let out = Command::new(bin())
        .args(["ctl", "--socket", sock.to_str().unwrap(), "stats"])
        .output()
        .unwrap();
    assert!(out.status.success());
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["tx_frames"], 1);
    assert_eq!(v["rx_frames"], 1);
    assert_eq!(v["quiet_suppressed"], 1);
    assert_eq!(v["serial_open"], true);

    // Send SIGTERM and confirm clean exit + socket removal
    unsafe {
        libc::kill(child.id() as libc::pid_t, libc::SIGTERM);
    }
    let status = child.wait().unwrap();
    assert!(status.success(), "daemon did not exit 0 on SIGTERM: {status}");
    assert!(!sock.exists(), "socket file was not cleaned up on SIGTERM");

    stop_motor.store(true, Ordering::SeqCst);
    responder.join().unwrap();
    let _ = fs::remove_dir_all(&dir);
}
