//! Raw Linux termios serial port with `poll()`-driven I/O (zero busy-sleeping)
//! and `flock` exclusive locking matching pyserial's `exclusive=True`.

use std::ffi::CString;
use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::os::fd::RawFd;
use std::time::{Duration, Instant};

/// Real-time `SCHED_FIFO` priority for `k2busd` RS485 bus worker threads on `CPU0`
/// (strictly below `k2chelper` MCU `serialqueue` priority `80` on `CPU1`).
pub const RS485_FIFO_PRIORITY: i32 = 40;

const TIOCGSERIAL_REQ: libc::c_ulong = 0x541E;
const TIOCSSERIAL_REQ: libc::c_ulong = 0x541F;
const ASYNC_LOW_LATENCY: libc::c_int = 0x2000;

/// Linux `<linux/serial.h>` `struct serial_struct` (60 B on 32-bit ARMv7, 72 B on 64-bit `x86_64`).
#[repr(C)]
struct LinuxSerialStruct {
    port_type: libc::c_int,
    line: libc::c_int,
    port: libc::c_uint,
    irq: libc::c_int,
    flags: libc::c_int,
    xmit_fifo_size: libc::c_int,
    custom_divisor: libc::c_int,
    baud_base: libc::c_int,
    close_delay: libc::c_ushort,
    io_type: libc::c_char,
    reserved_char: [libc::c_char; 1],
    hub6: libc::c_int,
    closing_wait: libc::c_ushort,
    closing_wait2: libc::c_ushort,
    iomem_base: *mut libc::c_uchar,
    iomem_reg_shift: libc::c_ushort,
    port_high: libc::c_uint,
    iomap_base: libc::c_ulong,
}

/// Best-effort lock current and future process pages in RAM (`MCL_CURRENT | MCL_FUTURE`).
/// Silently returns `false` when unprivileged (`EPERM` / `ENOMEM`).
pub fn try_mlockall() -> bool {
    unsafe { libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) == 0 }
}

/// Best-effort elevate the calling thread to `SCHED_FIFO` at `fifo_prio` (`1..=99`).
/// Silently returns `false` (keeping `SCHED_OTHER`) when unprivileged (`EPERM`).
pub fn try_set_current_thread_fifo(fifo_prio: i32) -> bool {
    if !(1..=99).contains(&fifo_prio) {
        return false;
    }
    let mut param: libc::sched_param = unsafe { std::mem::zeroed() };
    param.sched_priority = fifo_prio;
    unsafe { libc::pthread_setschedparam(libc::pthread_self(), libc::SCHED_FIFO, &param) == 0 }
}

/// Best-effort pin the calling thread (`TID`) to a single CPU core (`0` on K2OS for `k2busd`).
#[cfg(target_os = "linux")]
pub fn try_pin_current_thread_to_cpu(cpu: usize) -> bool {
    unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        libc::CPU_ZERO(&mut set);
        libc::CPU_SET(cpu, &mut set);
        libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set) == 0
    }
}

#[cfg(not(target_os = "linux"))]
pub fn try_pin_current_thread_to_cpu(_cpu: usize) -> bool {
    false
}

/// Best-effort enable `ASYNC_LOW_LATENCY` (`0x2000`) via `TIOCGSERIAL`/`TIOCSSERIAL` when `fd` is a TTY.
pub fn try_enable_tty_low_latency(fd: RawFd) -> bool {
    if fd < 0 {
        return false;
    }
    unsafe {
        if libc::isatty(fd) != 1 {
            return false;
        }
        let mut ser: LinuxSerialStruct = std::mem::zeroed();
        if libc::ioctl(fd, TIOCGSERIAL_REQ as _, &mut ser as *mut LinuxSerialStruct) != 0 {
            return false;
        }
        if (ser.flags & ASYNC_LOW_LATENCY) != 0 {
            return true;
        }
        ser.flags |= ASYNC_LOW_LATENCY;
        libc::ioctl(fd, TIOCSSERIAL_REQ as _, &ser as *const LinuxSerialStruct) == 0
    }
}

/// Return `true` if `path` refers to `/dev/ttyS5` (the K2 RS485 closed-loop motor & CFS UART).
pub fn is_tty_s5_path(path: &str) -> bool {
    let trimmed = path.strip_suffix(" (deleted)").unwrap_or(path);
    trimmed == "/dev/ttyS5" || trimmed.ends_with("/ttyS5")
}

fn contains_irq_label_token(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() || haystack.len() < needle.len() {
        return false;
    }
    let mut pos = 0usize;
    while pos + needle.len() <= haystack.len() {
        if &haystack[pos..pos + needle.len()] == needle {
            let left_ok = pos == 0
                || matches!(
                    haystack[pos - 1],
                    b' ' | b'\t' | b':' | b'.' | b'/' | b','
                );
            let right_idx = pos + needle.len();
            let right_ok = right_idx == haystack.len()
                || matches!(
                    haystack[right_idx],
                    b' ' | b'\t' | b'\r' | b'\n' | b','
                );
            if left_ok && right_ok {
                return true;
            }
        }
        pos += 1;
    }
    false
}

/// Parse `/proc/interrupts` text and return all IRQ numbers matching `uart5` or `ttyS5`.
pub fn find_uart5_irqs(proc_interrupts: &str) -> Vec<u32> {
    let mut out = Vec::new();
    for line in proc_interrupts.lines() {
        let s = line.trim_start_matches([' ', '\t']);
        let Some((irq_str, rest)) = s.split_once(':') else {
            continue;
        };
        if irq_str.is_empty() || !irq_str.bytes().all(|b| b.is_ascii_digit()) {
            continue;
        }
        let Ok(irq) = irq_str.parse::<u32>() else {
            continue;
        };
        let rest_bytes = rest.as_bytes();
        if contains_irq_label_token(rest_bytes, b"uart5")
            || contains_irq_label_token(rest_bytes, b"ttyS5")
        {
            if !out.contains(&irq) {
                out.push(irq);
            }
        }
    }
    out
}

/// Best-effort steer any registered `uart5` / `ttyS5` IRQ(s) in `/proc/interrupts`
/// to `CPU0` (`"1\n"` -> `/proc/irq/<irq>/smp_affinity`), returning how many IRQs were updated.
pub fn try_steer_uart5_irq_cpu0() -> usize {
    let Ok(proc_int) = fs::read_to_string("/proc/interrupts") else {
        return 0;
    };
    let mut steered = 0usize;
    for irq in find_uart5_irqs(&proc_int) {
        let affinity_path = format!("/proc/irq/{irq}/smp_affinity");
        if let Ok(mut f) = OpenOptions::new().write(true).open(&affinity_path) {
            if f.write_all(b"1\n").is_ok() {
                steered += 1;
            }
        }
    }
    steered
}

fn fd_resolves_to_tty_s5(fd: RawFd) -> bool {
    if fd < 0 {
        return false;
    }
    fs::read_link(format!("/proc/self/fd/{fd}"))
        .ok()
        .and_then(|p| p.to_str().map(is_tty_s5_path))
        .unwrap_or(false)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PollRead {
    Data(usize),
    Timeout,
    Shutdown,
}

pub trait BusTransport {
    fn ensure_open(&mut self) -> io::Result<()>;
    fn is_open(&self) -> bool;
    fn close(&mut self);
    fn reset_input_buffer(&mut self) -> io::Result<()>;
    fn write_all_and_drain(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()>;
    /// Fast write without `tcdrain()` jiffy stall (Linux `8250_dw` `tcdrain()` sleeps `2 jiffies = 8.0 ms`
    /// at `HZ=250`). Safe for half-duplex request-response frames over auto-direction RS-485 where the
    /// following `poll_read()` inherently waits for wire completion; keep `write_all_and_drain()` for
    /// broadcasts, baud switches, and port teardown.
    fn write_all_fast(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()> {
        self.write_all_and_drain(data, stop_fd)
    }
    fn poll_read(
        &mut self,
        dst: &mut [u8],
        deadline: Instant,
        stop_fd: Option<RawFd>,
    ) -> io::Result<PollRead>;
    fn set_baud(&mut self, _baud: u32) -> io::Result<()> {
        Ok(())
    }
}

pub fn baud_to_speed(baud: u32) -> io::Result<libc::speed_t> {
    match baud_to_std_speed(baud) {
        Some(speed) => Ok(speed),
        None => Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("unsupported baud rate: {baud}"),
        )),
    }
}

fn baud_to_std_speed(baud: u32) -> Option<libc::speed_t> {
    Some(match baud {
        9600 => libc::B9600,
        19200 => libc::B19200,
        38400 => libc::B38400,
        57600 => libc::B57600,
        115200 => libc::B115200,
        230400 => libc::B230400,
        460800 => libc::B460800,
        500000 => libc::B500000,
        576000 => libc::B576000,
        921600 => libc::B921600,
        1000000 => libc::B1000000,
        1152000 => libc::B1152000,
        1500000 => libc::B1500000,
        2000000 => libc::B2000000,
        2500000 => libc::B2500000,
        3000000 => libc::B3000000,
        3500000 => libc::B3500000,
        4000000 => libc::B4000000,
        _ => return None,
    })
}

pub fn validate_baud(baud: u32) -> io::Result<()> {
    if baud_to_std_speed(baud).is_some() || matches!(baud, 250_000 | 625_000 | 1_250_000) {
        return Ok(());
    }
    Err(io::Error::new(
        io::ErrorKind::InvalidInput,
        format!("unsupported baud rate: {baud}"),
    ))
}

pub struct SerialPort {
    fd: RawFd,
}

impl SerialPort {
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        validate_baud(baud)?;
        let c_path = CString::new(path).map_err(|_| {
            io::Error::new(io::ErrorKind::InvalidInput, "serial path contains NUL byte")
        })?;

        let fd = unsafe {
            libc::open(
                c_path.as_ptr(),
                libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        let port = Self { fd };

        // Exclusive lock (matching pyserial exclusive=True) so we fail cleanly
        // rather than colliding if stock serial_485 or another process owns the port.
        let lock_rc = unsafe { libc::flock(port.fd, libc::LOCK_EX | libc::LOCK_NB) };
        if lock_rc != 0 {
            let err = io::Error::last_os_error();
            let raw = err.raw_os_error().unwrap_or(0);
            if raw == libc::EWOULDBLOCK || raw == libc::EAGAIN {
                return Err(io::Error::new(
                    io::ErrorKind::WouldBlock,
                    format!("{path} is exclusively locked by another process"),
                ));
            }
            if raw != libc::ENOSYS && raw != libc::EOPNOTSUPP && raw != libc::EINVAL {
                return Err(err);
            }
        }

        port.configure_raw_baud(baud)?;
        let _ = try_enable_tty_low_latency(port.fd);
        if is_tty_s5_path(path) || fd_resolves_to_tty_s5(port.fd) {
            let _ = try_steer_uart5_irq_cpu0();
        }
        let _ = unsafe { libc::tcflush(port.fd, libc::TCIFLUSH) };
        Ok(port)
    }

    fn configure_raw_baud(&self, baud: u32) -> io::Result<()> {
        let mut tio: libc::termios = unsafe { std::mem::zeroed() };
        if unsafe { libc::tcgetattr(self.fd, &mut tio) } != 0 {
            return Err(io::Error::last_os_error());
        }

        // Raw 8N1: CLOCAL|CREAD, no CRTSCTS, no echo, no canonical/signal/flow processing.
        tio.c_iflag &= !(libc::IGNBRK
            | libc::BRKINT
            | libc::PARMRK
            | libc::ISTRIP
            | libc::INLCR
            | libc::IGNCR
            | libc::ICRNL
            | libc::IXON
            | libc::IXOFF
            | libc::IXANY);
        tio.c_oflag &= !libc::OPOST;
        tio.c_lflag &= !(libc::ECHO | libc::ECHONL | libc::ICANON | libc::ISIG | libc::IEXTEN);
        tio.c_cflag &= !(libc::CSIZE | libc::PARENB | libc::CSTOPB | libc::CRTSCTS);
        tio.c_cflag |= libc::CS8 | libc::CLOCAL | libc::CREAD;
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;

        if let Some(speed) = baud_to_std_speed(baud) {
            if unsafe { libc::cfsetispeed(&mut tio, speed) } != 0 {
                return Err(io::Error::last_os_error());
            }
            if unsafe { libc::cfsetospeed(&mut tio, speed) } != 0 {
                return Err(io::Error::last_os_error());
            }
            if unsafe { libc::tcsetattr(self.fd, libc::TCSANOW, &tio) } != 0 {
                return Err(io::Error::last_os_error());
            }
            return Ok(());
        }

        // Non-POSIX exact-divisor baud (e.g. 625,000 bps on T113-i 100 MHz UART): use Linux `TCSETS2` (`BOTHER`).
        if unsafe { libc::tcsetattr(self.fd, libc::TCSANOW, &tio) } != 0 {
            return Err(io::Error::last_os_error());
        }
        #[repr(C)]
        struct Termios2 {
            c_iflag: u32,
            c_oflag: u32,
            c_cflag: u32,
            c_lflag: u32,
            c_line: u8,
            c_cc: [u8; 19],
            c_ispeed: u32,
            c_ospeed: u32,
        }
        const CBAUD_MASK: u32 = 0o010017;
        const BOTHER_FLAG: u32 = 0o010000;
        const TCGETS2_REQ: libc::c_ulong = 0x802c_542a;
        const TCSETS2_REQ: libc::c_ulong = 0x402c_542b;
        unsafe {
            let mut tio2: Termios2 = std::mem::zeroed();
            if libc::ioctl(self.fd, TCGETS2_REQ as _, &mut tio2) != 0 {
                return Err(io::Error::last_os_error());
            }
            tio2.c_cflag &= !CBAUD_MASK;
            tio2.c_cflag |= BOTHER_FLAG;
            tio2.c_ispeed = baud;
            tio2.c_ospeed = baud;
            if libc::ioctl(self.fd, TCSETS2_REQ as _, &tio2) != 0 {
                return Err(io::Error::last_os_error());
            }
        }
        Ok(())
    }

    pub fn raw_fd(&self) -> RawFd {
        self.fd
    }

    pub fn set_baud(&mut self, baud: u32) -> io::Result<()> {
        validate_baud(baud)?;
        self.configure_raw_baud(baud)?;
        let _ = self.reset_input_buffer();
        Ok(())
    }

    pub fn reset_input_buffer(&mut self) -> io::Result<()> {
        if unsafe { libc::tcflush(self.fd, libc::TCIFLUSH) } != 0 {
            let err = io::Error::last_os_error();
            let raw = err.raw_os_error().unwrap_or(0);
            if raw != libc::EINVAL && raw != libc::ENOTTY {
                return Err(err);
            }
        }
        Ok(())
    }

    pub fn write_all_fast(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()> {
        let mut offset = 0usize;
        let deadline = Instant::now() + Duration::from_secs(2);
        while offset < data.len() {
            let n = unsafe {
                libc::write(
                    self.fd,
                    data[offset..].as_ptr() as *const libc::c_void,
                    data.len() - offset,
                )
            };
            if n > 0 {
                offset += n as usize;
                continue;
            }
            if n == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "serial write returned 0",
                ));
            }
            let err = io::Error::last_os_error();
            let raw = err.raw_os_error().unwrap_or(0);
            if raw == libc::EINTR {
                continue;
            }
            if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
                let now = Instant::now();
                if now >= deadline {
                    return Err(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    ));
                }
                let rem_ms = deadline
                    .saturating_duration_since(now)
                    .as_millis()
                    .clamp(1, i32::MAX as u128) as libc::c_int;
                let mut fds = [
                    libc::pollfd {
                        fd: self.fd,
                        events: libc::POLLOUT,
                        revents: 0,
                    },
                    libc::pollfd {
                        fd: stop_fd.unwrap_or(-1),
                        events: libc::POLLIN,
                        revents: 0,
                    },
                ];
                let nfds: libc::nfds_t = if stop_fd.is_some() { 2 } else { 1 };
                let rc = unsafe { libc::poll(fds.as_mut_ptr(), nfds, rem_ms) };
                if rc < 0 {
                    let perr = io::Error::last_os_error();
                    if perr.raw_os_error() == Some(libc::EINTR) {
                        continue;
                    }
                    return Err(perr);
                }
                if stop_fd.is_some() && (fds[1].revents & libc::POLLIN) != 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::Interrupted,
                        "daemon shutting down",
                    ));
                }
                if (fds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::BrokenPipe,
                        "serial port hangup/error during write",
                    ));
                }
                continue;
            }
            return Err(err);
        }
        Ok(())
    }

    pub fn write_all_and_drain(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()> {
        self.write_all_fast(data, stop_fd)?;

        // Wait until UART TX completes on the wire (used before baud switches, broadcasts, and close).
        loop {
            let rc = unsafe { libc::tcdrain(self.fd) };
            if rc == 0 {
                return Ok(());
            }
            let err = io::Error::last_os_error();
            let raw = err.raw_os_error().unwrap_or(0);
            if raw == libc::EINTR {
                continue;
            }
            if raw == libc::EINVAL || raw == libc::ENOTTY {
                return Ok(());
            }
            return Err(err);
        }
    }

    pub fn poll_read(
        &mut self,
        dst: &mut [u8],
        deadline: Instant,
        stop_fd: Option<RawFd>,
    ) -> io::Result<PollRead> {
        loop {
            let now = Instant::now();
            let timeout_ms: libc::c_int = if now >= deadline {
                0
            } else {
                let rem = deadline.saturating_duration_since(now);
                let ms = rem.as_millis();
                if ms == 0 {
                    1
                } else {
                    ms.min(i32::MAX as u128) as libc::c_int
                }
            };

            let mut fds = [
                libc::pollfd {
                    fd: self.fd,
                    events: libc::POLLIN,
                    revents: 0,
                },
                libc::pollfd {
                    fd: stop_fd.unwrap_or(-1),
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            let nfds: libc::nfds_t = if stop_fd.is_some() { 2 } else { 1 };
            let rc = unsafe { libc::poll(fds.as_mut_ptr(), nfds, timeout_ms) };
            if rc < 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::EINTR) {
                    continue;
                }
                return Err(err);
            }
            if rc == 0 {
                if Instant::now() >= deadline {
                    return Ok(PollRead::Timeout);
                }
                continue;
            }
            if stop_fd.is_some() && (fds[1].revents & libc::POLLIN) != 0 {
                return Ok(PollRead::Shutdown);
            }
            if (fds[0].revents & libc::POLLIN) != 0 {
                let n = unsafe {
                    libc::read(
                        self.fd,
                        dst.as_mut_ptr() as *mut libc::c_void,
                        dst.len(),
                    )
                };
                if n > 0 {
                    return Ok(PollRead::Data(n as usize));
                }
                if n == 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "serial port EOF",
                    ));
                }
                let err = io::Error::last_os_error();
                let raw = err.raw_os_error().unwrap_or(0);
                if raw == libc::EINTR || raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
                    if Instant::now() >= deadline {
                        return Ok(PollRead::Timeout);
                    }
                    continue;
                }
                return Err(err);
            }
            if (fds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                return Err(io::Error::new(
                    io::ErrorKind::BrokenPipe,
                    "serial port hangup/error",
                ));
            }
            if Instant::now() >= deadline {
                return Ok(PollRead::Timeout);
            }
        }
    }
}

impl Drop for SerialPort {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.fd);
        }
    }
}

/// Lazily opened and automatically closed/reopened serial port wrapper.
pub struct LazySerial {
    path: String,
    baud: u32,
    port: Option<SerialPort>,
}

impl LazySerial {
    pub fn new(path: impl Into<String>, baud: u32) -> Self {
        Self {
            path: path.into(),
            baud,
            port: None,
        }
    }

    pub fn path(&self) -> &str {
        &self.path
    }

    pub fn baud(&self) -> u32 {
        self.baud
    }
}

impl BusTransport for LazySerial {
    fn ensure_open(&mut self) -> io::Result<()> {
        if self.port.is_none() {
            let p = SerialPort::open(&self.path, self.baud)?;
            self.port = Some(p);
        }
        Ok(())
    }

    fn is_open(&self) -> bool {
        self.port.is_some()
    }

    fn close(&mut self) {
        self.port = None;
    }

    fn reset_input_buffer(&mut self) -> io::Result<()> {
        self.ensure_open()?;
        match self.port.as_mut().unwrap().reset_input_buffer() {
            Ok(()) => Ok(()),
            Err(_) => {
                // Reopen once on stale fd error
                self.port = None;
                self.ensure_open()?;
                self.port.as_mut().unwrap().reset_input_buffer()
            }
        }
    }

    fn write_all_and_drain(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()> {
        self.ensure_open()?;
        let res = self.port.as_mut().unwrap().write_all_and_drain(data, stop_fd);
        if res.is_err() {
            self.port = None;
        }
        res
    }

    fn write_all_fast(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()> {
        self.ensure_open()?;
        let res = self.port.as_mut().unwrap().write_all_fast(data, stop_fd);
        if res.is_err() {
            self.port = None;
        }
        res
    }

    fn poll_read(
        &mut self,
        dst: &mut [u8],
        deadline: Instant,
        stop_fd: Option<RawFd>,
    ) -> io::Result<PollRead> {
        self.ensure_open()?;
        let res = self.port.as_mut().unwrap().poll_read(dst, deadline, stop_fd);
        if res.is_err() {
            self.port = None;
        }
        res
    }

    fn set_baud(&mut self, baud: u32) -> io::Result<()> {
        validate_baud(baud)?;
        self.baud = baud;
        if let Some(p) = self.port.as_mut() {
            p.set_baud(baud)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baud_mapping_accepts_230400_and_rejects_invalid() {
        assert_eq!(baud_to_speed(230400).unwrap(), libc::B230400);
        assert_eq!(baud_to_speed(115200).unwrap(), libc::B115200);
        assert!(baud_to_speed(12345).is_err());
    }

    #[test]
    fn lazy_serial_does_not_open_on_construction() {
        let s = LazySerial::new("/dev/nonexistent-k2busd-test-tty", 230400);
        assert!(!s.is_open());
    }

    #[test]
    fn linux_serial_struct_matches_kernel_abi_size() {
        let expected = if std::mem::size_of::<usize>() == 8 {
            72
        } else {
            60
        };
        assert_eq!(std::mem::size_of::<LinuxSerialStruct>(), expected);
    }

    #[test]
    fn tty_s5_path_and_uart5_proc_interrupts_parsing() {
        assert!(is_tty_s5_path("/dev/ttyS5"));
        assert!(is_tty_s5_path("/dev/ttyS5 (deleted)"));
        assert!(!is_tty_s5_path("/dev/ttyS50"));
        assert!(!is_tty_s5_path("/dev/ttyS2"));
        assert!(!is_tty_s5_path("/dev/ttyS3"));
        assert!(!is_tty_s5_path("/dev/pts/5"));

        let sample = "\
           CPU0       CPU1
 18:      14210        312     GICv2  29 Level     arch_timer
 52:       8421          0     GICv2  50 Level     ttyS2
 53:       4192          0     GICv2  51 Level     2500c00.serial:uart3
 55:       1290          0     GICv2  53 Level     ttyS5
 56:         11          0     GICv2  54 Level     ttyS50
 57:        904          0     GICv2  55 Level     2501400.serial:uart5
ERR:          0
";
        assert_eq!(find_uart5_irqs(sample), vec![55, 57]);
    }

    #[test]
    fn unprivileged_realtime_and_low_latency_helpers_degrade_gracefully() {
        let _ = try_mlockall();
        assert!(!try_set_current_thread_fifo(0));
        assert!(!try_set_current_thread_fifo(100));
        let _ = try_set_current_thread_fifo(RS485_FIFO_PRIORITY);
        assert!(!try_enable_tty_low_latency(-1));

        let mut fds = [-1 as libc::c_int; 2];
        assert_eq!(unsafe { libc::pipe(fds.as_mut_ptr()) }, 0);
        assert!(!try_enable_tty_low_latency(fds[0]));
        assert!(!fd_resolves_to_tty_s5(fds[0]));
        unsafe {
            libc::close(fds[0]);
            libc::close(fds[1]);
        }

        let _ = try_steer_uart5_irq_cpu0();
    }
}
