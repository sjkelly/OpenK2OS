use std::ffi::CString;
use std::io;
use std::os::unix::io::RawFd;
use std::time::{Duration, Instant};

const DRAIN_BUF_SIZE: usize = 4096;
const DRAIN_SNOOZE: Duration = Duration::from_millis(20);
const DRAIN_MAX_ZERO_WINDOW_ITERS: usize = 256;

/// Map an integer baud rate to its Linux termios `speed_t` constant.
pub fn baud_to_speed(baud: u32) -> Option<libc::speed_t> {
    match baud {
        9_600 => Some(libc::B9600),
        19_200 => Some(libc::B19200),
        38_400 => Some(libc::B38400),
        57_600 => Some(libc::B57600),
        115_200 => Some(libc::B115200),
        230_400 => Some(libc::B230400),
        460_800 => Some(libc::B460800),
        500_000 => Some(libc::B500000),
        576_000 => Some(libc::B576000),
        921_600 => Some(libc::B921600),
        1_000_000 => Some(libc::B1000000),
        1_152_000 => Some(libc::B1152000),
        1_500_000 => Some(libc::B1500000),
        2_000_000 => Some(libc::B2000000),
        2_500_000 => Some(libc::B2500000),
        3_000_000 => Some(libc::B3000000),
        3_500_000 => Some(libc::B3500000),
        4_000_000 => Some(libc::B4000000),
        _ => None,
    }
}

/// Configure an already-open TTY fd in raw non-blocking mode (`cfmakeraw`,
/// `CLOCAL | CREAD`, no `CRTSCTS`, `VMIN = 0`, `VTIME = 0`, optional baud rate).
pub fn configure_raw_tty(fd: RawFd, baud: Option<u32>) -> io::Result<()> {
    let mut tio: libc::termios = unsafe { std::mem::zeroed() };
    if unsafe { libc::tcgetattr(fd, &mut tio) } != 0 {
        return Err(io::Error::last_os_error());
    }
    unsafe {
        libc::cfmakeraw(&mut tio);
    }
    tio.c_cflag |= libc::CLOCAL | libc::CREAD;
    tio.c_cflag &= !libc::CRTSCTS;
    if let Some(rate) = baud {
        let speed = baud_to_speed(rate).ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("unsupported baud rate {rate}"),
            )
        })?;
        if unsafe { libc::cfsetispeed(&mut tio, speed) } != 0 {
            return Err(io::Error::last_os_error());
        }
        if unsafe { libc::cfsetospeed(&mut tio, speed) } != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    tio.c_cc[libc::VMIN] = 0;
    tio.c_cc[libc::VTIME] = 0;
    if unsafe { libc::tcsetattr(fd, libc::TCSANOW, &tio) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Open a serial/gadget TTY in non-blocking raw mode.
pub fn open_raw(path: &str, baud: Option<u32>) -> io::Result<RawFd> {
    let c_path = CString::new(path)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "path contains NUL byte"))?;
    let fd = unsafe {
        libc::open(
            c_path.as_ptr(),
            libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    if let Err(e) = configure_raw_tty(fd, baud) {
        unsafe {
            libc::close(fd);
        }
        return Err(e);
    }
    Ok(fd)
}

/// Open a USB gadget TTY in raw mode and flush stale kernel buffers (`TCIOFLUSH`).
pub fn open_gadget(path: &str) -> io::Result<RawFd> {
    let fd = open_raw(path, None)?;
    if unsafe { libc::tcflush(fd, libc::TCIOFLUSH) } != 0 {
        let err = io::Error::last_os_error();
        unsafe {
            libc::close(fd);
        }
        return Err(err);
    }
    Ok(fd)
}

/// Flush (`TCIOFLUSH`) and drain stale bytes concurrently across all given fds
/// for up to `drain_duration`. Returns the number of bytes discarded from each fd.
///
/// Fds that report EOF, `EIO`, or `POLLHUP`/`POLLERR` are snoozed briefly between
/// probes so disconnected USB gadgets never busy-spin the CPU during startup.
pub fn drain_fds(fds: &[RawFd], drain_duration: Duration) -> Vec<u64> {
    let n = fds.len();
    let mut counts = vec![0u64; n];
    if n == 0 {
        return counts;
    }

    for &fd in fds {
        // Ignore errors here so drain_fds also works cleanly on non-tty fds in tests.
        unsafe {
            libc::tcflush(fd, libc::TCIOFLUSH);
        }
    }

    let mut buf = [0u8; DRAIN_BUF_SIZE];
    let mut snooze_until: Vec<Option<Instant>> = vec![None; n];
    let now = Instant::now();
    let deadline = now + drain_duration;

    // Initial non-blocking sweep (handles drain_duration == 0 and already-queued data).
    for i in 0..n {
        let fd = fds[i];
        let mut iters = 0;
        loop {
            if drain_duration.is_zero() {
                if iters >= DRAIN_MAX_ZERO_WINDOW_ITERS {
                    break;
                }
                iters += 1;
            } else if Instant::now() >= deadline {
                break;
            }
            let r = unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
            if r > 0 {
                counts[i] += r as u64;
                continue;
            }
            if r == 0 {
                snooze_until[i] = Some(Instant::now() + DRAIN_SNOOZE);
                break;
            }
            let err = io::Error::last_os_error();
            match err.raw_os_error() {
                Some(libc::EINTR) => continue,
                Some(libc::EAGAIN) => break,
                _ => {
                    snooze_until[i] = Some(Instant::now() + DRAIN_SNOOZE);
                    break;
                }
            }
        }
    }

    if drain_duration.is_zero() {
        return counts;
    }

    let mut pollfds: Vec<libc::pollfd> = Vec::with_capacity(n);
    let mut poll_indices: Vec<usize> = Vec::with_capacity(n);

    loop {
        let now = Instant::now();
        if now >= deadline {
            break;
        }

        pollfds.clear();
        poll_indices.clear();
        let mut earliest_wake = deadline;

        for i in 0..n {
            if let Some(until) = snooze_until[i] {
                if until > now {
                    if until < earliest_wake {
                        earliest_wake = until;
                    }
                    continue;
                }
                snooze_until[i] = None;
            }
            pollfds.push(libc::pollfd {
                fd: fds[i],
                events: libc::POLLIN,
                revents: 0,
            });
            poll_indices.push(i);
        }

        let wait_ms = duration_to_poll_ms(earliest_wake.saturating_duration_since(now));
        let ptr = if pollfds.is_empty() {
            std::ptr::null_mut()
        } else {
            pollfds.as_mut_ptr()
        };
        let pr = unsafe { libc::poll(ptr, pollfds.len() as libc::nfds_t, wait_ms) };
        if pr < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if pr == 0 {
            continue;
        }

        for (slot, pfd) in pollfds.iter().enumerate() {
            let i = poll_indices[slot];
            if pfd.revents == 0 {
                continue;
            }
            if (pfd.revents & libc::POLLIN) == 0 {
                if (pfd.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL)) != 0 {
                    snooze_until[i] = Some(Instant::now() + DRAIN_SNOOZE);
                }
                continue;
            }
            loop {
                if Instant::now() >= deadline {
                    break;
                }
                let r = unsafe {
                    libc::read(pfd.fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len())
                };
                if r > 0 {
                    counts[i] += r as u64;
                    continue;
                }
                if r == 0 {
                    snooze_until[i] = Some(Instant::now() + DRAIN_SNOOZE);
                    break;
                }
                let err = io::Error::last_os_error();
                match err.raw_os_error() {
                    Some(libc::EINTR) => continue,
                    Some(libc::EAGAIN) => break,
                    _ => {
                        snooze_until[i] = Some(Instant::now() + DRAIN_SNOOZE);
                        break;
                    }
                }
            }
        }
    }

    counts
}

/// Convert a non-zero `Duration` to a `poll(2)` millisecond timeout, rounding
/// sub-millisecond remainders up to 1 ms to prevent spin near deadlines.
pub fn duration_to_poll_ms(d: Duration) -> libc::c_int {
    if d.is_zero() {
        return 0;
    }
    let nanos = d.as_nanos();
    let ms = (nanos + 999_999) / 1_000_000;
    ms.min(libc::c_int::MAX as u128) as libc::c_int
}
