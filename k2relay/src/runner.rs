use std::io;
use std::os::unix::io::RawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::link::{format_hhmmss, format_report, log_line, Link, LinkStats, LogSink, StepResult};
use crate::serial::duration_to_poll_ms;

/// Self-pipe wakeup primitive so SIGTERM/SIGINT wakes all link threads and the
/// stats loop immediately without polling overhead while idle.
pub struct StopSignal {
    rd: RawFd,
    wr: RawFd,
    stopped: Arc<AtomicBool>,
    external: Option<&'static AtomicBool>,
}

impl StopSignal {
    #[cfg(test)]
    pub fn new(stopped: Arc<AtomicBool>) -> io::Result<Self> {
        Self::with_external(stopped, None)
    }

    pub fn with_external(
        stopped: Arc<AtomicBool>,
        external: Option<&'static AtomicBool>,
    ) -> io::Result<Self> {
        let mut fds = [-1 as libc::c_int; 2];
        if unsafe { libc::pipe2(fds.as_mut_ptr(), libc::O_NONBLOCK | libc::O_CLOEXEC) } != 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(Self {
            rd: fds[0],
            wr: fds[1],
            stopped,
            external,
        })
    }

    pub fn read_fd(&self) -> RawFd {
        self.rd
    }

    pub fn write_fd(&self) -> RawFd {
        self.wr
    }

    pub fn is_stopped(&self) -> bool {
        self.stopped.load(Ordering::Acquire)
            || self
                .external
                .map_or(false, |f| f.load(Ordering::Acquire))
    }

    pub fn trigger(&self) {
        self.stopped.store(true, Ordering::SeqCst);
        let byte: u8 = 1;
        unsafe {
            let _ = libc::write(self.wr, &byte as *const u8 as *const libc::c_void, 1);
        }
    }
}

impl Drop for StopSignal {
    fn drop(&mut self) {
        if self.rd >= 0 {
            unsafe {
                libc::close(self.rd);
            }
            self.rd = -1;
        }
        if self.wr >= 0 {
            unsafe {
                libc::close(self.wr);
            }
            self.wr = -1;
        }
    }
}

/// Runs each `Link` in its own dedicated OS thread so a blocked peer, write
/// timeout, UART EIO backoff, or gadget open/close on one link can never stall
/// any sibling link.
pub struct RelayRunner {
    handles: Vec<JoinHandle<()>>,
    stats: Vec<Arc<LinkStats>>,
    stop: Arc<StopSignal>,
    log: LogSink,
}

impl RelayRunner {
    pub fn spawn<F>(
        links: Vec<Link<F>>,
        stop: Arc<StopSignal>,
        log: LogSink,
    ) -> io::Result<Self>
    where
        F: FnMut(&str) -> io::Result<RawFd> + Send + 'static,
    {
        let mut stats = Vec::with_capacity(links.len());
        let mut handles = Vec::with_capacity(links.len());

        for (idx, link) in links.into_iter().enumerate() {
            stats.push(Arc::clone(link.stats()));
            let stop_clone = Arc::clone(&stop);
            // Box the Link once at thread startup so its 8 KiB inline DirBufs stay
            // off the thread stack frame while keeping zero hot-path allocations.
            let mut boxed_link = Box::new(link);
            let handle = thread::Builder::new()
                .name(format!("k2relay-{idx}"))
                .stack_size(128 * 1024)
                .spawn(move || {
                    let stop_fd = stop_clone.read_fd();
                    while !stop_clone.is_stopped() {
                        match boxed_link.step(None, Some(stop_fd)) {
                            Ok(StepResult::Continue) => {}
                            Ok(StepResult::Stop) => break,
                            Err(_) => {
                                // Unexpected poll error; pause briefly to avoid spinning.
                                thread::sleep(Duration::from_millis(10));
                            }
                        }
                    }
                })?;
            handles.push(handle);
        }

        Ok(Self {
            handles,
            stats,
            stop,
            log,
        })
    }

    pub fn report(&self) -> String {
        format_report(&self.stats)
    }

    /// Block the calling thread until `stop` is triggered, periodically emitting
    /// byte/loss reports every `stats_interval` (if `stats_interval > 0`).
    pub fn wait_and_report(&self, stats_interval: Duration) {
        let stop_fd = self.stop.read_fd();
        let mut next_report = if stats_interval.is_zero() {
            None
        } else {
            Some(Instant::now() + stats_interval)
        };

        while !self.stop.is_stopped() {
            let now = Instant::now();
            if let Some(due) = next_report {
                if now >= due {
                    let ts = format_hhmmss();
                    let ts_str = std::str::from_utf8(&ts).unwrap_or("00:00:00");
                    let rep = self.report();
                    log_line(&self.log, &format!("{ts_str} {rep}\n"));
                    next_report = Some(now + stats_interval);
                }
            }

            let timeout_ms = match next_report {
                None => -1,
                Some(due) => duration_to_poll_ms(due.saturating_duration_since(Instant::now())),
            };

            let mut pfd = libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let pr = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if pr > 0 && (pfd.revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
                break;
            }
        }
    }

    pub fn shutdown(self) {
        self.stop.trigger();
        for h in self.handles {
            let _ = h.join();
        }
    }
}
