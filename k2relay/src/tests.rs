use std::collections::VecDeque;
use std::ffi::CStr;
use std::io::{self, Read, Write};
use std::os::unix::io::{AsRawFd, FromRawFd, IntoRawFd, RawFd};
use std::os::unix::net::UnixStream;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::config::HANGUP_EMPTY_READS;
use crate::link::{format_report, Link, LinkStats, LogSink};
use crate::runner::{RelayRunner, StopSignal};
use crate::serial::{drain_fds, open_raw};

struct SharedBuf(Arc<Mutex<Vec<u8>>>);

impl Write for SharedBuf {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn make_log() -> (LogSink, Arc<Mutex<Vec<u8>>>) {
    let raw = Arc::new(Mutex::new(Vec::new()));
    let sink: LogSink = Arc::new(Mutex::new(Box::new(SharedBuf(Arc::clone(&raw)))));
    (sink, raw)
}

fn read_log(raw: &Arc<Mutex<Vec<u8>>>) -> String {
    String::from_utf8_lossy(&raw.lock().unwrap()).into_owned()
}

/// Create a Unix stream `socketpair`: `(peer_stream, relay_fd_nonblocking)`.
fn make_pair() -> (UnixStream, RawFd) {
    let (peer, relay) = UnixStream::pair().expect("socketpair");
    peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    peer.set_write_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    relay.set_nonblocking(true).unwrap();
    (peer, relay.into_raw_fd())
}

fn recv_exact(stream: &mut UnixStream, n: usize) -> Vec<u8> {
    let mut buf = vec![0u8; n];
    stream.read_exact(&mut buf).expect("recv_exact");
    buf
}

fn set_small_sockbufs(fd: RawFd, size: libc::c_int) {
    unsafe {
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_SNDBUF,
            &size as *const libc::c_int as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_RCVBUF,
            &size as *const libc::c_int as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
    }
}

fn pump_n<F: FnMut(&str) -> io::Result<RawFd>>(link: &mut Link<F>, n: usize) {
    for _ in 0..n {
        link.step(Some(Duration::from_millis(10)), None).unwrap();
    }
}

#[test]
fn passes_data_both_ways() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        Arc::clone(&stats),
        Duration::from_millis(200),
        Duration::from_millis(20),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        log,
    );

    host.write_all(b"to mcu").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut mcu, 6), b"to mcu");

    mcu.write_all(b"to host").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut host, 7), b"to host");

    assert_eq!(stats.gadget_count.load(Ordering::Relaxed), 6);
    assert_eq!(stats.gadget_lost.load(Ordering::Relaxed), 0);
    assert_eq!(stats.uart_count.load(Ordering::Relaxed), 7);
    assert_eq!(stats.uart_lost.load(Ordering::Relaxed), 0);
    assert!(read_log(&log_buf).contains("/dev/ttyGS0: USB up"));
}

#[test]
fn reopens_after_usb_goes_and_data_flows_again() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let next_ports: Arc<Mutex<VecDeque<RawFd>>> = Arc::new(Mutex::new(VecDeque::new()));
    let opened = Arc::new(AtomicUsize::new(0));
    let np_clone = Arc::clone(&next_ports);
    let op_clone = Arc::clone(&opened);

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        Arc::clone(&stats),
        Duration::from_millis(200),
        Duration::from_millis(15),
        move |_| {
            if let Some(fd) = np_clone.lock().unwrap().pop_front() {
                op_clone.fetch_add(1, Ordering::SeqCst);
                Ok(fd)
            } else {
                Err(io::Error::from_raw_os_error(libc::EIO))
            }
        },
        log,
    );

    // Bring link live with initial byte.
    host.write_all(b"x").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut mcu, 1), b"x");

    // Simulate USB disconnect: close host side.
    drop(host);
    pump_n(&mut link, (HANGUP_EMPTY_READS as usize) + 2);
    assert!(link.is_gadget_down());
    assert!(read_log(&log_buf).contains("USB gone, waiting for the host"));

    // UART stays open: bytes from MCU are dropped and counted in uart_lost.
    mcu.write_all(b"nobody listening").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(stats.uart_lost.load(Ordering::Relaxed), 16);

    // Host comes back: supply new gadget fd and wait past reopen interval.
    let (mut host2, gadget_fd2) = make_pair();
    next_ports.lock().unwrap().push_back(gadget_fd2);
    thread::sleep(Duration::from_millis(25));
    pump_n(&mut link, 2);
    assert_eq!(opened.load(Ordering::SeqCst), 1);
    assert!(!link.is_gadget_down());

    // Data flows both ways again.
    host2.write_all(b"hello again").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut mcu, 11), b"hello again");

    mcu.write_all(b"reply").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut host2, 5), b"reply");

    let logs = read_log(&log_buf);
    assert_eq!(logs.matches("USB up").count(), 2);
}

#[test]
fn one_empty_read_is_not_a_hangup() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, _log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        stats,
        Duration::from_millis(200),
        Duration::from_millis(20),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        log,
    );

    link.set_empty_reads_for_test(HANGUP_EMPTY_READS - 2);
    host.write_all(b"x").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut mcu, 1), b"x");
    assert_eq!(link.empty_reads(), 0);
    assert!(!link.is_gadget_down());
}

#[test]
fn three_consecutive_empty_reads_trigger_hangup() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        stats,
        Duration::from_millis(200),
        Duration::from_millis(50),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        log,
    );

    // Make link live first.
    host.write_all(b"ok").unwrap();
    pump_n(&mut link, 2);
    assert_eq!(recv_exact(&mut mcu, 2), b"ok");

    // Half-close host's write side: Linux poll() signals POLLIN without POLLHUP
    // and read() returns 0, reproducing a hung-up gadget tty without POLLHUP.
    host.shutdown(std::net::Shutdown::Write).unwrap();

    link.step(Some(Duration::from_millis(10)), None).unwrap();
    assert!(!link.is_gadget_down(), "1st empty read must not hang up");
    assert_eq!(link.empty_reads(), 1);

    link.step(Some(Duration::from_millis(10)), None).unwrap();
    assert!(!link.is_gadget_down(), "2nd empty read must not hang up");
    assert_eq!(link.empty_reads(), 2);

    link.step(Some(Duration::from_millis(10)), None).unwrap();
    assert!(link.is_gadget_down(), "3rd empty read must hang up");
    assert!(read_log(&log_buf).contains("USB gone, waiting for the host"));
}

#[test]
fn keeps_retrying_while_port_is_absent() {
    let (host, gadget_fd) = make_pair();
    let (_mcu, uart_fd) = make_pair();
    let (log, log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let attempts = Arc::new(AtomicUsize::new(0));
    let attempts_clone = Arc::clone(&attempts);

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        stats,
        Duration::from_millis(200),
        Duration::from_millis(15),
        move |_| {
            attempts_clone.fetch_add(1, Ordering::SeqCst);
            Err(io::Error::from_raw_os_error(libc::EIO))
        },
        log,
    );

    drop(host);
    pump_n(&mut link, (HANGUP_EMPTY_READS as usize) + 1);
    assert!(link.is_gadget_down());

    thread::sleep(Duration::from_millis(20));
    pump_n(&mut link, 2);
    thread::sleep(Duration::from_millis(20));
    pump_n(&mut link, 2);

    assert!(link.is_gadget_down());
    assert!(
        attempts.load(Ordering::SeqCst) >= 2,
        "expected repeated reopen attempts, got {}",
        attempts.load(Ordering::SeqCst)
    );
    // Never became live, so no spurious "USB gone" spam.
    assert!(!read_log(&log_buf).contains("USB gone"));
}

#[test]
fn graceful_close_delivers_trailing_bytes_before_hangup() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        stats,
        Duration::from_millis(200),
        Duration::from_millis(50),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        log,
    );

    host.write_all(b"final packet").unwrap();
    drop(host);

    // First step drains the readable trailing bytes even though POLLHUP is set.
    pump_n(&mut link, 3);
    assert_eq!(recv_exact(&mut mcu, 12), b"final packet");
    assert!(link.is_gadget_down());
    assert!(read_log(&log_buf).contains("USB gone"));
}

#[test]
fn write_timeout_drops_stalled_peer_bytes_and_recovers() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, _log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    set_small_sockbufs(host.as_raw_fd(), 4096);
    set_small_sockbufs(gadget_fd, 4096);
    mcu.set_nonblocking(true).unwrap();

    let mut link = Link::new(
        Some(gadget_fd),
        uart_fd,
        Arc::clone(&stats),
        Duration::from_millis(40),
        Duration::from_millis(50),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        log,
    );

    // Flood MCU -> host while host is NOT reading until gadget write hits EAGAIN
    // and times out.
    let chunk = [0x5Au8; 4096];
    let deadline = Instant::now() + Duration::from_millis(400);
    while stats.uart_lost.load(Ordering::Relaxed) == 0 && Instant::now() < deadline {
        let _ = mcu.write(&chunk);
        link.step(Some(Duration::from_millis(15)), None).unwrap();
    }
    assert!(
        stats.uart_lost.load(Ordering::Relaxed) > 0,
        "expected blocked peer to cause write-timeout drops"
    );

    // Now host starts reading again: drain old bytes and verify link still forwards.
    host.set_nonblocking(true).unwrap();
    let mut drain_buf = [0u8; 4096];
    loop {
        match host.read(&mut drain_buf) {
            Ok(0) => break,
            Ok(_) => continue,
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(e) => panic!("unexpected read err: {e}"),
        }
    }
    // Also flush any remaining buffered data on the link.
    for _ in 0..10 {
        link.step(Some(Duration::from_millis(5)), None).unwrap();
        let _ = host.read(&mut drain_buf);
    }

    host.set_nonblocking(false).unwrap();
    mcu.set_nonblocking(false).unwrap();
    mcu.write_all(b"recovered!").unwrap();
    pump_n(&mut link, 4);
    assert_eq!(recv_exact(&mut host, 10), b"recovered!");
}

#[test]
fn stalled_link_does_not_delay_sibling_link() {
    // Link 0: host0 will NOT read, stalling writes to gadget0 for write_timeout (250ms).
    let (host0, gadget0_fd) = make_pair();
    let (mut mcu0, uart0_fd) = make_pair();
    set_small_sockbufs(host0.as_raw_fd(), 4096);
    set_small_sockbufs(gadget0_fd, 4096);
    mcu0.set_nonblocking(true).unwrap();

    // Link 1: healthy sibling link that must continue forwarding with low latency.
    let (mut host1, gadget1_fd) = make_pair();
    let (mut mcu1, uart1_fd) = make_pair();

    let (log, _log_buf) = make_log();
    let stats0 = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));
    let stats1 = Arc::new(LinkStats::new("/dev/ttyGS1", "/dev/ttyS3"));

    let write_timeout = Duration::from_millis(250);
    let reopen = Duration::from_millis(50);

    fn fail_opener(_: &str) -> io::Result<RawFd> {
        Err(io::Error::from_raw_os_error(libc::EIO))
    }

    let link0 = Link::new(
        Some(gadget0_fd),
        uart0_fd,
        Arc::clone(&stats0),
        write_timeout,
        reopen,
        fail_opener,
        Arc::clone(&log),
    );
    let link1 = Link::new(
        Some(gadget1_fd),
        uart1_fd,
        Arc::clone(&stats1),
        write_timeout,
        reopen,
        fail_opener,
        Arc::clone(&log),
    );

    let stop = Arc::new(StopSignal::new(Arc::new(AtomicBool::new(false))).unwrap());
    let runner = RelayRunner::spawn(vec![link0, link1], Arc::clone(&stop), log).unwrap();

    // Saturate Link 0's gadget0 kernel send/recv buffers so Link 0 enters its
    // 250ms blocked-write wait.
    let flood = [0xAAu8; 4096];
    let mut pushed = 0usize;
    while pushed < 512 * 1024 {
        match mcu0.write(&flood) {
            Ok(n) if n > 0 => pushed += n,
            Ok(_) => break,
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(e) => panic!("mcu0 flood write failed: {e}"),
        }
    }
    // Give Link 0's thread a moment to pull from uart0 and hit EAGAIN on gadget0.
    thread::sleep(Duration::from_millis(20));

    // Perform 20 sequential ping-pong round trips on sibling Link 1 while Link 0
    // is actively stalled on its 250ms write timeout.
    let t0 = Instant::now();
    for seq in 0u8..20 {
        let req = [b'P', b'I', b'N', b'G', seq];
        host1.write_all(&req).unwrap();
        assert_eq!(recv_exact(&mut mcu1, req.len()), req);

        let rsp = [b'P', b'O', b'N', b'G', seq];
        mcu1.write_all(&rsp).unwrap();
        assert_eq!(recv_exact(&mut host1, rsp.len()), rsp);
    }
    let sibling_elapsed = t0.elapsed();

    assert!(
        sibling_elapsed < Duration::from_millis(120),
        "sibling Link 1 was delayed ({sibling_elapsed:?}) by stalled Link 0 (write_timeout={write_timeout:?})"
    );

    // Confirm Link 0 genuinely hit its write timeout and accounted for lost bytes.
    let wait_loss = Instant::now() + Duration::from_millis(500);
    while stats0.uart_lost.load(Ordering::Relaxed) == 0 && Instant::now() < wait_loss {
        let _ = mcu0.write(&flood);
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        stats0.uart_lost.load(Ordering::Relaxed) > 0,
        "expected Link 0 to drop stalled bytes after write_timeout"
    );

    // Clean shutdown must wake threads immediately via stop pipe.
    let stop_start = Instant::now();
    runner.shutdown();
    assert!(
        stop_start.elapsed() < Duration::from_millis(150),
        "shutdown took too long: {:?}",
        stop_start.elapsed()
    );
    drop(host0);
}

#[test]
fn startup_drain_discards_stale_bytes_concurrently() {
    let (mut p0, fd0) = make_pair();
    let (mut p1, fd1) = make_pair();
    let (p2, fd2) = make_pair();

    p0.write_all(&vec![0x11u8; 100]).unwrap();
    p1.write_all(&vec![0x22u8; 250]).unwrap();
    // Simulate a disconnected 3rd port returning EOF during drain (must not spin).
    drop(p2);

    let t0 = Instant::now();
    let stale = drain_fds(&[fd0, fd1, fd2], Duration::from_millis(80));
    let elapsed = t0.elapsed();

    assert_eq!(stale, vec![100, 250, 0]);
    assert!(
        elapsed < Duration::from_millis(180),
        "drain should run concurrently across fds, took {elapsed:?}"
    );

    // Verify no stale bytes remain on fd0 or fd1.
    let mut check = [0u8; 16];
    for fd in [fd0, fd1] {
        let r = unsafe { libc::read(fd, check.as_mut_ptr() as *mut libc::c_void, check.len()) };
        assert_eq!(r, -1);
        assert_eq!(
            io::Error::last_os_error().raw_os_error(),
            Some(libc::EAGAIN)
        );
    }

    unsafe {
        libc::close(fd0);
        libc::close(fd1);
        libc::close(fd2);
    }
}

#[test]
fn report_format_matches_relay_py() {
    let s0 = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));
    let s1 = Arc::new(LinkStats::new("/dev/ttyGS1", "/dev/ttyS3"));
    s0.gadget_count.store(100, Ordering::Relaxed);
    s0.uart_count.store(200, Ordering::Relaxed);
    s0.uart_lost.store(16, Ordering::Relaxed);
    s1.gadget_count.store(50, Ordering::Relaxed);
    s1.gadget_lost.store(4, Ordering::Relaxed);

    assert_eq!(
        format_report(&[s0, s1]),
        "ttyGS0=100 ttyS2=200(-16) ttyGS1=50(-4) ttyS3=0"
    );
}

#[test]
fn pty_raw_mode_and_baud_configuration() {
    let master = unsafe { libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC) };
    if master < 0 {
        let err = io::Error::last_os_error();
        if matches!(
            err.raw_os_error(),
            Some(libc::ENOENT | libc::EACCES | libc::EPERM | libc::ENXIO)
        ) {
            eprintln!("skipping PTY test in restricted sandbox: {err}");
            return;
        }
        panic!("posix_openpt failed: {err}");
    }

    let cleanup = |m: RawFd| unsafe {
        libc::close(m);
    };

    if unsafe { libc::grantpt(master) } != 0 || unsafe { libc::unlockpt(master) } != 0 {
        let err = io::Error::last_os_error();
        cleanup(master);
        if matches!(
            err.raw_os_error(),
            Some(libc::ENOENT | libc::EACCES | libc::EPERM | libc::ENXIO)
        ) {
            eprintln!("skipping PTY test in restricted sandbox: {err}");
            return;
        }
        panic!("grantpt/unlockpt failed: {err}");
    }

    let name_ptr = unsafe { libc::ptsname(master) };
    assert!(!name_ptr.is_null(), "ptsname returned null");
    let slave_path = unsafe { CStr::from_ptr(name_ptr) }
        .to_str()
        .unwrap()
        .to_string();

    let slave_fd = match open_raw(&slave_path, Some(230_400)) {
        Ok(fd) => fd,
        Err(e) => {
            cleanup(master);
            panic!("open_raw({slave_path}) failed: {e}");
        }
    };

    // Inspect termios attributes configured by open_raw.
    let mut tio: libc::termios = unsafe { std::mem::zeroed() };
    assert_eq!(unsafe { libc::tcgetattr(slave_fd, &mut tio) }, 0);
    assert_eq!(tio.c_lflag & libc::ECHO, 0, "ECHO must be disabled");
    assert_eq!(tio.c_lflag & libc::ICANON, 0, "ICANON must be disabled");
    assert_eq!(tio.c_lflag & libc::ISIG, 0, "ISIG must be disabled");
    assert_eq!(tio.c_oflag & libc::OPOST, 0, "OPOST must be disabled");
    assert_eq!(tio.c_iflag & libc::IXON, 0, "IXON must be disabled");
    assert_ne!(tio.c_cflag & libc::CLOCAL, 0, "CLOCAL must be enabled");
    assert_ne!(tio.c_cflag & libc::CREAD, 0, "CREAD must be enabled");
    assert_eq!(tio.c_cflag & libc::CRTSCTS, 0, "CRTSCTS must be disabled");
    assert_eq!(tio.c_cc[libc::VMIN], 0, "VMIN must be 0");
    assert_eq!(tio.c_cc[libc::VTIME], 0, "VTIME must be 0");
    assert_eq!(unsafe { libc::cfgetispeed(&tio) }, libc::B230400);
    assert_eq!(unsafe { libc::cfgetospeed(&tio) }, libc::B230400);

    // Verify raw binary payload (including Ctrl-C, XON/XOFF, CR, LF, NUL, 0xFF)
    // passes verbatim with zero echo back to master.
    let payload: &[u8] = &[0x00, 0x03, 0x0A, 0x0D, 0x11, 0x13, 0x7E, 0xFF];
    let mut master_file = unsafe { std::fs::File::from_raw_fd(master) };
    master_file.write_all(payload).unwrap();

    // Poll slave_fd until all payload bytes arrive.
    let mut received = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(1);
    while received.len() < payload.len() && Instant::now() < deadline {
        let mut pfd = libc::pollfd {
            fd: slave_fd,
            events: libc::POLLIN,
            revents: 0,
        };
        let pr = unsafe { libc::poll(&mut pfd, 1, 50) };
        if pr > 0 && (pfd.revents & libc::POLLIN) != 0 {
            let mut tmp = [0u8; 64];
            let r = unsafe { libc::read(slave_fd, tmp.as_mut_ptr() as *mut libc::c_void, tmp.len()) };
            if r > 0 {
                received.extend_from_slice(&tmp[..r as usize]);
            }
        }
    }
    assert_eq!(received, payload);

    // Confirm NOTHING was echoed back to master.
    let mut mpfd = libc::pollfd {
        fd: master_file.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    assert_eq!(
        unsafe { libc::poll(&mut mpfd, 1, 30) },
        0,
        "slave tty must not echo bytes back to master"
    );

    unsafe {
        libc::close(slave_fd);
    }
    drop(master_file);
}

#[test]
fn large_bidirectional_transfer_preserves_every_byte() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, _log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let link = Link::new(
        Some(gadget_fd),
        uart_fd,
        Arc::clone(&stats),
        Duration::from_millis(500),
        Duration::from_millis(50),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        Arc::clone(&log),
    );
    let stop = Arc::new(StopSignal::new(Arc::new(AtomicBool::new(false))).unwrap());
    let runner = RelayRunner::spawn(vec![link], Arc::clone(&stop), log).unwrap();

    // 64 KiB each way simultaneously (> 16x DirBuf capacity) to exercise
    // partial writes, compaction, and zero byte corruption.
    let to_mcu: Vec<u8> = (0..65536).map(|i| ((i * 31 + 7) & 0xFF) as u8).collect();
    let to_host: Vec<u8> = (0..65536).map(|i| ((i * 17 + 131) & 0xFF) as u8).collect();

    let to_mcu_send = to_mcu.clone();
    let to_host_send = to_host.clone();

    let mut host_rd = host.try_clone().unwrap();
    let mut mcu_rd = mcu.try_clone().unwrap();

    let t_host_tx = thread::spawn(move || host.write_all(&to_mcu_send).unwrap());
    let t_mcu_tx = thread::spawn(move || mcu.write_all(&to_host_send).unwrap());

    let t_mcu_rx = thread::spawn(move || recv_exact(&mut mcu_rd, 65536));
    let t_host_rx = thread::spawn(move || recv_exact(&mut host_rd, 65536));

    t_host_tx.join().unwrap();
    t_mcu_tx.join().unwrap();
    assert_eq!(t_mcu_rx.join().unwrap(), to_mcu);
    assert_eq!(t_host_rx.join().unwrap(), to_host);

    assert_eq!(stats.gadget_count.load(Ordering::Relaxed), 65536);
    assert_eq!(stats.uart_count.load(Ordering::Relaxed), 65536);
    assert_eq!(stats.gadget_lost.load(Ordering::Relaxed), 0);
    assert_eq!(stats.uart_lost.load(Ordering::Relaxed), 0);

    runner.shutdown();
}

#[test]
fn periodic_stats_report_emits_and_stops_cleanly() {
    let (mut host, gadget_fd) = make_pair();
    let (mut mcu, uart_fd) = make_pair();
    let (log, log_buf) = make_log();
    let stats = Arc::new(LinkStats::new("/dev/ttyGS0", "/dev/ttyS2"));

    let link = Link::new(
        Some(gadget_fd),
        uart_fd,
        Arc::clone(&stats),
        Duration::from_millis(200),
        Duration::from_millis(50),
        |_| Err(io::Error::from_raw_os_error(libc::EIO)),
        Arc::clone(&log),
    );
    let stop = Arc::new(StopSignal::new(Arc::new(AtomicBool::new(false))).unwrap());
    let runner = RelayRunner::spawn(vec![link], Arc::clone(&stop), log).unwrap();

    host.write_all(b"ping").unwrap();
    assert_eq!(recv_exact(&mut mcu, 4), b"ping");

    let stop_trigger = Arc::clone(&stop);
    let stopper = thread::spawn(move || {
        thread::sleep(Duration::from_millis(120));
        stop_trigger.trigger();
    });

    runner.wait_and_report(Duration::from_millis(40));
    stopper.join().unwrap();
    runner.shutdown();

    let logs = read_log(&log_buf);
    assert!(
        logs.contains("ttyGS0=4 ttyS2=0"),
        "expected periodic stats line in logs, got:\n{logs}"
    );
}

