//! Raw Linux termios serial port with `poll()`-driven I/O (zero busy-sleeping)
//! and `flock` exclusive locking matching pyserial's `exclusive=True`.

use std::ffi::CString;
use std::io;
use std::os::fd::RawFd;
use std::time::{Duration, Instant};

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
    fn poll_read(
        &mut self,
        dst: &mut [u8],
        deadline: Instant,
        stop_fd: Option<RawFd>,
    ) -> io::Result<PollRead>;
}

pub fn baud_to_speed(baud: u32) -> io::Result<libc::speed_t> {
    let speed = match baud {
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
        _ => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("unsupported baud rate: {baud}"),
            ));
        }
    };
    Ok(speed)
}

pub struct SerialPort {
    fd: RawFd,
}

impl SerialPort {
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        let speed = baud_to_speed(baud)?;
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

        port.configure_raw(speed)?;
        let _ = unsafe { libc::tcflush(port.fd, libc::TCIFLUSH) };
        Ok(port)
    }

    fn configure_raw(&self, speed: libc::speed_t) -> io::Result<()> {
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

        if unsafe { libc::cfsetispeed(&mut tio, speed) } != 0 {
            return Err(io::Error::last_os_error());
        }
        if unsafe { libc::cfsetospeed(&mut tio, speed) } != 0 {
            return Err(io::Error::last_os_error());
        }
        if unsafe { libc::tcsetattr(self.fd, libc::TCSANOW, &tio) } != 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub fn raw_fd(&self) -> RawFd {
        self.fd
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

    pub fn write_all_and_drain(&mut self, data: &[u8], stop_fd: Option<RawFd>) -> io::Result<()> {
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

        // Wait until UART TX completes on the wire (like pyserial flush()).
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
}
