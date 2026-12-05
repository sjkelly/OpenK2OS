use std::io::{self, Write};
use std::os::unix::io::RawFd;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::config::HANGUP_EMPTY_READS;
use crate::serial::duration_to_poll_ms;

pub const BUF_SIZE: usize = 4096;
const EIO_WRITE_RETRY: Duration = Duration::from_millis(20);
const UART_EIO_BACKOFF: Duration = Duration::from_millis(100);
const UART_HUP_BACKOFF: Duration = Duration::from_millis(10);

pub type LogSink = Arc<Mutex<Box<dyn Write + Send>>>;

pub fn stderr_log_sink() -> LogSink {
    Arc::new(Mutex::new(Box::new(io::stderr())))
}

pub fn path_basename(path: &str) -> &str {
    path.rsplit('/')
        .next()
        .filter(|s| !s.is_empty())
        .unwrap_or(path)
}

pub fn format_hhmmss() -> [u8; 8] {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let day_secs = secs % 86_400;
    let h = (day_secs / 3600) as u8;
    let m = ((day_secs % 3600) / 60) as u8;
    let s = (day_secs % 60) as u8;
    [
        b'0' + (h / 10),
        b'0' + (h % 10),
        b':',
        b'0' + (m / 10),
        b'0' + (m % 10),
        b':',
        b'0' + (s / 10),
        b'0' + (s % 10),
    ]
}

pub fn log_line(sink: &LogSink, line: &str) {
    if let Ok(mut out) = sink.lock() {
        let _ = out.write_all(line.as_bytes());
        let _ = out.flush();
    }
}

pub fn log_timestamped_event(sink: &LogSink, path: &str, msg: &str) {
    let ts = format_hhmmss();
    let ts_str = std::str::from_utf8(&ts).unwrap_or("00:00:00");
    if let Ok(mut out) = sink.lock() {
        let _ = writeln!(out, "{ts_str} {path}: {msg}");
        let _ = out.flush();
    }
}

/// Lock-free atomic byte/loss counters for one gadget<->UART link pair.
pub struct LinkStats {
    pub gadget_path: String,
    pub gadget_base: String,
    pub uart_base: String,
    pub gadget_count: AtomicU64,
    pub gadget_lost: AtomicU64,
    pub uart_count: AtomicU64,
    pub uart_lost: AtomicU64,
}

impl LinkStats {
    pub fn new(gadget_path: impl Into<String>, uart_path: impl Into<String>) -> Self {
        let gadget_path = gadget_path.into();
        let uart_path = uart_path.into();
        let gadget_base = path_basename(&gadget_path).to_string();
        let uart_base = path_basename(&uart_path).to_string();
        Self {
            gadget_path,
            gadget_base,
            uart_base,
            gadget_count: AtomicU64::new(0),
            gadget_lost: AtomicU64::new(0),
            uart_count: AtomicU64::new(0),
            uart_lost: AtomicU64::new(0),
        }
    }

    pub fn format_into(&self, dst: &mut String) {
        use std::fmt::Write as _;
        let gc = self.gadget_count.load(Ordering::Relaxed);
        let gl = self.gadget_lost.load(Ordering::Relaxed);
        let uc = self.uart_count.load(Ordering::Relaxed);
        let ul = self.uart_lost.load(Ordering::Relaxed);
        if !dst.is_empty() {
            dst.push(' ');
        }
        let _ = write!(dst, "{}={gc}", self.gadget_base);
        if gl > 0 {
            let _ = write!(dst, "(-{gl})");
        }
        let _ = write!(dst, " {}={uc}", self.uart_base);
        if ul > 0 {
            let _ = write!(dst, "(-{ul})");
        }
    }
}

pub fn format_report(stats: &[Arc<LinkStats>]) -> String {
    let mut out = String::with_capacity(stats.len() * 48);
    for st in stats {
        st.format_into(&mut out);
    }
    out
}

/// Fixed-capacity inline forwarding buffer (4096 bytes) with an independent
/// write-timeout deadline and EIO retry backoff. Zero heap allocations.
pub struct DirBuf {
    buf: [u8; BUF_SIZE],
    head: usize,
    tail: usize,
    pub deadline: Option<Instant>,
    pub retry_at: Option<Instant>,
}

enum FlushResult {
    Drained,
    Pending,
    Dropped(usize),
    PeerGone(usize),
}

impl DirBuf {
    pub fn new() -> Self {
        Self {
            buf: [0u8; BUF_SIZE],
            head: 0,
            tail: 0,
            deadline: None,
            retry_at: None,
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.tail - self.head
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.head == self.tail
    }

    #[inline]
    pub fn has_space(&self) -> bool {
        self.len() < BUF_SIZE
    }

    #[inline]
    fn pending(&self) -> &[u8] {
        &self.buf[self.head..self.tail]
    }

    #[inline]
    fn writable_slice(&mut self) -> &mut [u8] {
        if self.head == self.tail {
            self.head = 0;
            self.tail = 0;
        } else if self.tail == BUF_SIZE && self.head > 0 {
            self.buf.copy_within(self.head..self.tail, 0);
            self.tail -= self.head;
            self.head = 0;
        }
        &mut self.buf[self.tail..BUF_SIZE]
    }

    #[inline]
    fn commit_read(&mut self, n: usize) {
        self.tail += n;
    }

    #[inline]
    fn consume(&mut self, n: usize) {
        self.head += n;
        if self.head == self.tail {
            self.head = 0;
            self.tail = 0;
            self.deadline = None;
            self.retry_at = None;
        }
    }

    #[inline]
    pub fn clear(&mut self) -> usize {
        let dropped = self.len();
        self.head = 0;
        self.tail = 0;
        self.deadline = None;
        self.retry_at = None;
        dropped
    }

    fn flush_to(&mut self, fd: RawFd, now: Instant, write_timeout: Duration) -> FlushResult {
        while !self.is_empty() {
            let slice = self.pending();
            let w = unsafe {
                libc::write(fd, slice.as_ptr() as *const libc::c_void, slice.len())
            };
            if w > 0 {
                self.consume(w as usize);
                if !self.is_empty() {
                    // Forward progress made; refresh per-chunk write deadline.
                    self.deadline = Some(now + write_timeout);
                    self.retry_at = None;
                }
                continue;
            }
            if w == 0 {
                if write_timeout.is_zero() {
                    return FlushResult::Dropped(self.clear());
                }
                self.deadline.get_or_insert(now + write_timeout);
                self.retry_at = None;
                return FlushResult::Pending;
            }
            let err = io::Error::last_os_error();
            match err.raw_os_error() {
                Some(libc::EINTR) => continue,
                Some(e) if e == libc::EAGAIN || e == libc::EWOULDBLOCK => {
                    if write_timeout.is_zero() {
                        return FlushResult::Dropped(self.clear());
                    }
                    self.deadline.get_or_insert(now + write_timeout);
                    self.retry_at = None;
                    return FlushResult::Pending;
                }
                Some(libc::EIO) => {
                    if write_timeout.is_zero() {
                        return FlushResult::Dropped(self.clear());
                    }
                    let dl = *self.deadline.get_or_insert(now + write_timeout);
                    self.retry_at = Some((now + EIO_WRITE_RETRY).min(dl));
                    return FlushResult::Pending;
                }
                Some(
                    libc::EPIPE
                    | libc::ECONNRESET
                    | libc::ENODEV
                    | libc::ENXIO
                    | libc::ESHUTDOWN,
                ) => {
                    return FlushResult::PeerGone(self.clear());
                }
                _ => {
                    return FlushResult::Dropped(self.clear());
                }
            }
        }
        FlushResult::Drained
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepResult {
    Continue,
    Stop,
}

/// Independent non-blocking state machine for a single USB-gadget <-> UART link pair.
///
/// Steady-state reads and writes operate purely on the inline `DirBuf` arrays and
/// stack `pollfd` slice with zero heap allocations.
pub struct Link<F>
where
    F: FnMut(&str) -> io::Result<RawFd>,
{
    gadget_fd: Option<RawFd>,
    uart_fd: RawFd,
    g_to_u: DirBuf,
    u_to_g: DirBuf,
    empty_reads: u32,
    live: bool,
    reopen_at: Option<Instant>,
    uart_read_backoff: Option<Instant>,
    write_timeout: Duration,
    reopen_interval: Duration,
    stats: Arc<LinkStats>,
    opener: F,
    log: LogSink,
}

impl<F> Link<F>
where
    F: FnMut(&str) -> io::Result<RawFd>,
{
    pub fn new(
        gadget_fd: Option<RawFd>,
        uart_fd: RawFd,
        stats: Arc<LinkStats>,
        write_timeout: Duration,
        reopen_interval: Duration,
        opener: F,
        log: LogSink,
    ) -> Self {
        let reopen_at = if gadget_fd.is_none() {
            Some(Instant::now())
        } else {
            None
        };
        Self {
            gadget_fd,
            uart_fd,
            g_to_u: DirBuf::new(),
            u_to_g: DirBuf::new(),
            empty_reads: 0,
            live: false,
            reopen_at,
            uart_read_backoff: None,
            write_timeout,
            reopen_interval,
            stats,
            opener,
            log,
        }
    }

    pub fn stats(&self) -> &Arc<LinkStats> {
        &self.stats
    }

    #[cfg(test)]
    pub fn is_gadget_down(&self) -> bool {
        self.gadget_fd.is_none()
    }

    #[cfg(test)]
    pub fn empty_reads(&self) -> u32 {
        self.empty_reads
    }

    #[cfg(test)]
    pub fn set_empty_reads_for_test(&mut self, n: u32) {
        self.empty_reads = n;
    }

    fn try_reopen(&mut self, now: Instant) {
        if self.gadget_fd.is_some() {
            return;
        }
        if let Some(at) = self.reopen_at {
            if now < at {
                return;
            }
        }
        match (self.opener)(&self.stats.gadget_path) {
            Ok(fd) => {
                self.gadget_fd = Some(fd);
                self.reopen_at = None;
                self.empty_reads = 0;
            }
            Err(_) => {
                self.reopen_at = Some(now + self.reopen_interval);
            }
        }
    }

    fn hangup_gadget(&mut self, now: Instant) {
        if let Some(fd) = self.gadget_fd.take() {
            unsafe {
                libc::close(fd);
            }
        }
        let dropped = self.u_to_g.clear();
        if dropped > 0 {
            self.stats
                .uart_lost
                .fetch_add(dropped as u64, Ordering::Relaxed);
        }
        self.empty_reads = 0;
        self.reopen_at = Some(now + self.reopen_interval);
        if self.live {
            self.live = false;
            log_timestamped_event(
                &self.log,
                &self.stats.gadget_path,
                "USB gone, waiting for the host",
            );
        }
    }

    fn flush_g_to_u(&mut self, now: Instant) {
        match self.g_to_u.flush_to(self.uart_fd, now, self.write_timeout) {
            FlushResult::Drained | FlushResult::Pending => {}
            FlushResult::Dropped(n) | FlushResult::PeerGone(n) => {
                if n > 0 {
                    self.stats
                        .gadget_lost
                        .fetch_add(n as u64, Ordering::Relaxed);
                }
            }
        }
    }

    fn flush_u_to_g(&mut self, now: Instant) {
        let Some(gfd) = self.gadget_fd else {
            let dropped = self.u_to_g.clear();
            if dropped > 0 {
                self.stats
                    .uart_lost
                    .fetch_add(dropped as u64, Ordering::Relaxed);
            }
            return;
        };
        match self.u_to_g.flush_to(gfd, now, self.write_timeout) {
            FlushResult::Drained | FlushResult::Pending => {}
            FlushResult::Dropped(n) => {
                if n > 0 {
                    self.stats.uart_lost.fetch_add(n as u64, Ordering::Relaxed);
                }
            }
            FlushResult::PeerGone(n) => {
                if n > 0 {
                    self.stats.uart_lost.fetch_add(n as u64, Ordering::Relaxed);
                }
                self.hangup_gadget(now);
            }
        }
    }

    fn service_timers(&mut self, now: Instant) {
        if !self.g_to_u.is_empty() {
            if self.g_to_u.retry_at.map_or(false, |t| now >= t) {
                self.g_to_u.retry_at = None;
                self.flush_g_to_u(now);
            }
            if !self.g_to_u.is_empty() && self.g_to_u.deadline.map_or(false, |d| now >= d) {
                self.flush_g_to_u(now);
                if !self.g_to_u.is_empty() && self.g_to_u.deadline.map_or(false, |d| now >= d) {
                    let dropped = self.g_to_u.clear();
                    self.stats
                        .gadget_lost
                        .fetch_add(dropped as u64, Ordering::Relaxed);
                }
            }
        }

        if !self.u_to_g.is_empty() {
            if self.gadget_fd.is_none() {
                let dropped = self.u_to_g.clear();
                self.stats
                    .uart_lost
                    .fetch_add(dropped as u64, Ordering::Relaxed);
            } else {
                if self.u_to_g.retry_at.map_or(false, |t| now >= t) {
                    self.u_to_g.retry_at = None;
                    self.flush_u_to_g(now);
                }
                if !self.u_to_g.is_empty() && self.u_to_g.deadline.map_or(false, |d| now >= d) {
                    self.flush_u_to_g(now);
                    if !self.u_to_g.is_empty()
                        && self.u_to_g.deadline.map_or(false, |d| now >= d)
                    {
                        let dropped = self.u_to_g.clear();
                        self.stats
                            .uart_lost
                            .fetch_add(dropped as u64, Ordering::Relaxed);
                    }
                }
            }
        }

        if self.uart_read_backoff.map_or(false, |t| now >= t) {
            self.uart_read_backoff = None;
        }
    }

    fn next_timeout_ms(&self, now: Instant, max_timeout: Option<Duration>) -> libc::c_int {
        let mut wake: Option<Instant> = max_timeout.map(|d| now + d);
        let mut consider = |t: Option<Instant>| {
            if let Some(cand) = t {
                wake = Some(match wake {
                    Some(cur) => cur.min(cand),
                    None => cand,
                });
            }
        };

        if self.gadget_fd.is_none() {
            consider(self.reopen_at);
        }
        if !self.g_to_u.is_empty() {
            consider(self.g_to_u.deadline);
            consider(self.g_to_u.retry_at);
        }
        if !self.u_to_g.is_empty() {
            consider(self.u_to_g.deadline);
            consider(self.u_to_g.retry_at);
        }
        consider(self.uart_read_backoff);

        match wake {
            None => -1,
            Some(t) if t <= now => 0,
            Some(t) => duration_to_poll_ms(t.saturating_duration_since(now)),
        }
    }

    /// Execute one non-blocking `poll()` iteration for this link.
    pub fn step(
        &mut self,
        max_timeout: Option<Duration>,
        stop_fd: Option<RawFd>,
    ) -> io::Result<StepResult> {
        let now = Instant::now();
        self.try_reopen(now);
        self.service_timers(now);

        let mut pollfds = [libc::pollfd {
            fd: -1,
            events: 0,
            revents: 0,
        }; 3];
        let mut nfds: usize = 0;

        let stop_slot = if let Some(sfd) = stop_fd {
            let idx = nfds;
            pollfds[idx] = libc::pollfd {
                fd: sfd,
                events: libc::POLLIN,
                revents: 0,
            };
            nfds += 1;
            Some(idx)
        } else {
            None
        };

        let gadget_slot = if let Some(gfd) = self.gadget_fd {
            let mut events: libc::c_short = 0;
            if self.g_to_u.has_space() {
                events |= libc::POLLIN;
            }
            if !self.u_to_g.is_empty() && self.u_to_g.retry_at.is_none() {
                events |= libc::POLLOUT;
            }
            let idx = nfds;
            pollfds[idx] = libc::pollfd {
                fd: gfd,
                events,
                revents: 0,
            };
            nfds += 1;
            Some(idx)
        } else {
            None
        };

        let uart_slot = {
            let mut events: libc::c_short = 0;
            let uart_can_read =
                self.uart_read_backoff.is_none() && (self.gadget_fd.is_none() || self.u_to_g.has_space());
            if uart_can_read {
                events |= libc::POLLIN;
            }
            if !self.g_to_u.is_empty() && self.g_to_u.retry_at.is_none() {
                events |= libc::POLLOUT;
            }
            if events != 0 {
                let idx = nfds;
                pollfds[idx] = libc::pollfd {
                    fd: self.uart_fd,
                    events,
                    revents: 0,
                };
                nfds += 1;
                Some(idx)
            } else {
                None
            }
        };

        let timeout_ms = self.next_timeout_ms(now, max_timeout);
        let pr = unsafe { libc::poll(pollfds.as_mut_ptr(), nfds as libc::nfds_t, timeout_ms) };
        if pr < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                return Ok(StepResult::Continue);
            }
            return Err(err);
        }

        let now = Instant::now();

        if let Some(idx) = stop_slot {
            if (pollfds[idx].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
                return Ok(StepResult::Stop);
            }
        }

        let gadget_revents = gadget_slot.map_or(0, |idx| pollfds[idx].revents);
        let uart_revents = uart_slot.map_or(0, |idx| pollfds[idx].revents);

        // 1. Drain writable directions first so buffers free up before new reads.
        if (uart_revents & libc::POLLOUT) != 0 && !self.g_to_u.is_empty() {
            self.flush_g_to_u(now);
        }
        if (gadget_revents & libc::POLLOUT) != 0 && !self.u_to_g.is_empty() {
            self.flush_u_to_g(now);
        }

        // 2. Service gadget readability and hangup/error states.
        if let Some(gfd) = self.gadget_fd {
            let hup_or_err =
                (gadget_revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL)) != 0;
            if (gadget_revents & libc::POLLIN) != 0 && self.g_to_u.has_space() {
                let was_empty = self.g_to_u.is_empty();
                let dst = self.g_to_u.writable_slice();
                let r = unsafe {
                    libc::read(gfd, dst.as_mut_ptr() as *mut libc::c_void, dst.len())
                };
                if r > 0 {
                    let n = r as usize;
                    self.empty_reads = 0;
                    if !self.live {
                        self.live = true;
                        log_timestamped_event(&self.log, &self.stats.gadget_path, "USB up");
                    }
                    self.stats
                        .gadget_count
                        .fetch_add(n as u64, Ordering::Relaxed);
                    self.g_to_u.commit_read(n);
                    if was_empty {
                        self.flush_g_to_u(now);
                    }
                } else if r == 0 {
                    if hup_or_err {
                        self.hangup_gadget(now);
                    } else {
                        self.empty_reads += 1;
                        if self.empty_reads >= HANGUP_EMPTY_READS {
                            self.hangup_gadget(now);
                        }
                    }
                } else {
                    let err = io::Error::last_os_error();
                    match err.raw_os_error() {
                        Some(libc::EINTR) => {}
                        Some(e) if e == libc::EAGAIN || e == libc::EWOULDBLOCK => {
                            if hup_or_err {
                                self.hangup_gadget(now);
                            }
                        }
                        _ => {
                            self.hangup_gadget(now);
                        }
                    }
                }
            } else if hup_or_err {
                self.hangup_gadget(now);
            }
        }

        // 3. Service UART readability (UART stays open even when gadget is down).
        if (uart_revents & libc::POLLIN) != 0 {
            if self.gadget_fd.is_none() {
                let mut discard = [0u8; BUF_SIZE];
                let r = unsafe {
                    libc::read(
                        self.uart_fd,
                        discard.as_mut_ptr() as *mut libc::c_void,
                        discard.len(),
                    )
                };
                if r > 0 {
                    let n = r as u64;
                    self.stats.uart_count.fetch_add(n, Ordering::Relaxed);
                    self.stats.uart_lost.fetch_add(n, Ordering::Relaxed);
                } else if r == 0 {
                    if (uart_revents & (libc::POLLHUP | libc::POLLERR)) != 0 {
                        self.uart_read_backoff = Some(now + UART_HUP_BACKOFF);
                    }
                } else {
                    let err = io::Error::last_os_error();
                    if err.raw_os_error() == Some(libc::EIO) {
                        self.uart_read_backoff = Some(now + UART_EIO_BACKOFF);
                    }
                }
            } else if self.u_to_g.has_space() {
                let was_empty = self.u_to_g.is_empty();
                let dst = self.u_to_g.writable_slice();
                let r = unsafe {
                    libc::read(
                        self.uart_fd,
                        dst.as_mut_ptr() as *mut libc::c_void,
                        dst.len(),
                    )
                };
                if r > 0 {
                    let n = r as usize;
                    self.stats
                        .uart_count
                        .fetch_add(n as u64, Ordering::Relaxed);
                    self.u_to_g.commit_read(n);
                    if was_empty {
                        self.flush_u_to_g(now);
                    }
                } else if r == 0 {
                    if (uart_revents & (libc::POLLHUP | libc::POLLERR)) != 0 {
                        self.uart_read_backoff = Some(now + UART_HUP_BACKOFF);
                    }
                } else {
                    let err = io::Error::last_os_error();
                    if err.raw_os_error() == Some(libc::EIO) {
                        self.uart_read_backoff = Some(now + UART_EIO_BACKOFF);
                    }
                }
            }
        } else if (uart_revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL)) != 0 {
            self.uart_read_backoff = Some(now + UART_EIO_BACKOFF);
        }

        // 4. Service any timers/reopens that expired while blocked in poll().
        self.service_timers(now);
        self.try_reopen(now);

        Ok(StepResult::Continue)
    }
}

impl<F> Drop for Link<F>
where
    F: FnMut(&str) -> io::Result<RawFd>,
{
    fn drop(&mut self) {
        if let Some(fd) = self.gadget_fd.take() {
            unsafe {
                libc::close(fd);
            }
        }
        if self.uart_fd >= 0 {
            unsafe {
                libc::close(self.uart_fd);
            }
            self.uart_fd = -1;
        }
    }
}
