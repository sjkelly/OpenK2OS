#![deny(warnings)]
//! Deterministic Linux `epoll` + `CLOCK_MONOTONIC` nanosecond timer-wheel reactor.
//!
//! Provides single-threaded deterministic event dispatch matching Klipper's `reactor.py`:
//! - `epoll_create1(EPOLL_CLOEXEC)` + `epoll_pwait2(2)` nanosecond-precision readiness multiplexing.
//! - `CLOCK_MONOTONIC_RAW` `u64` nanosecond min-heap (`BinaryHeap`) timer wheel with `NEVER` sentinel.
//! - Single-FD cross-thread wake `eventfd(2)` (`EFD_NONBLOCK | EFD_CLOEXEC`) + lock-guarded async queue.
//! - Optional real-time memory locking (`mlockall`) and `SCHED_FIFO` thread scheduling.

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::io;
use std::os::unix::io::RawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering as AtomicOrdering};
use std::sync::{Arc, Mutex};

use rustc_hash::FxHashMap;
use slab::Slab;

/// Sentinel timestamp representing a timer that is disarmed (`reactor.NEVER`).
pub const NEVER: f64 = 9_999_999_999_999_999.0;
/// Sentinel timestamp representing immediate execution (`reactor.NOW`).
pub const NOW: f64 = 0.0;

const NEVER_NS: u64 = u64::MAX;
const WAKE_EVENT_TOKEN: u64 = u64::MAX;

/// Linux `epoll_pwait2(2)` syscall number (`441` on ARM32 EABI, x86_64, and aarch64).
const SYS_EPOLL_PWAIT2: libc::c_long = 441;

/// Architecture-independent Linux 64-bit `struct __kernel_timespec` for `epoll_pwait2(2)`
/// (always 16 bytes even on 32-bit ARMv7 toolchains).
#[repr(C)]
struct KernelTimespec {
    tv_sec: i64,
    tv_nsec: i64,
}

/// Bitflags for reactor file-descriptor readiness registration.
pub const EVENT_READ: u32 = (libc::EPOLLIN | libc::EPOLLRDHUP) as u32;
pub const EVENT_WRITE: u32 = libc::EPOLLOUT as u32;
pub const EVENT_ERR_HUP: u32 = (libc::EPOLLERR | libc::EPOLLHUP) as u32;

/// Handle identifying a registered timer in [`Reactor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TimerId(usize);

/// Handle identifying a registered file descriptor in [`Reactor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FdHandle(usize);

pub type TimerCallback = Box<dyn FnMut(&mut Reactor, f64) -> f64>;
pub type FdCallback = Box<dyn FnMut(&mut Reactor, f64, u32)>;
pub type AsyncCallback = Box<dyn FnOnce(&mut Reactor, f64) + Send>;

/// Read `CLOCK_MONOTONIC_RAW` in nanoseconds (`u64`, 32-bit ARMv7 safe),
/// matching `k2chelper::get_monotonic()` in the exact same unslewed clock domain.
#[inline]
pub fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `ts` is a valid stack pointer for `clock_gettime`.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC_RAW, &mut ts) };
    if rc != 0 {
        return 0;
    }
    (ts.tv_sec as u64)
        .saturating_mul(1_000_000_000)
        .saturating_add(ts.tv_nsec as u64)
}

/// Read `CLOCK_MONOTONIC` in seconds (`f64`), matching Klipper `reactor.monotonic()`
/// and `k2chelper::get_monotonic()`.
#[inline]
pub fn monotonic_sec() -> f64 {
    monotonic_ns() as f64 * 1e-9
}

#[inline]
fn sec_to_ns(sec: f64) -> u64 {
    if !sec.is_finite() || sec >= NEVER * 0.5 {
        NEVER_NS
    } else if sec <= 0.0 {
        0
    } else {
        let scaled = sec * 1_000_000_000.0;
        if scaled >= (u64::MAX - 1) as f64 {
            NEVER_NS
        } else {
            scaled as u64
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct HeapEntry {
    wake_ns: u64,
    generation: u64,
    seq: u64,
    slot_idx: usize,
}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap ordering: earliest `wake_ns` first, ties broken by registration `seq`.
        other
            .wake_ns
            .cmp(&self.wake_ns)
            .then_with(|| other.seq.cmp(&self.seq))
    }
}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct TimerSlot {
    wake_ns: u64,
    generation: u64,
    explicitly_updated: bool,
    callback: Option<TimerCallback>,
}

struct FdSlot {
    fd: RawFd,
    events: u32,
    callback: Option<FdCallback>,
}

struct SharedWakeQueue {
    wake_fd: RawFd,
    closed: AtomicBool,
    stop_requested: AtomicBool,
    callbacks: Mutex<Vec<AsyncCallback>>,
}

impl SharedWakeQueue {
    fn notify_wake(&self) {
        if self.closed.load(AtomicOrdering::Acquire) {
            return;
        }
        let val: u64 = 1;
        // SAFETY: `wake_fd` is a valid non-blocking `eventfd` until `Reactor::drop`.
        unsafe {
            let _ = libc::write(
                self.wake_fd,
                (&val as *const u64).cast(),
                std::mem::size_of::<u64>(),
            );
        }
    }
}

/// Thread-safe handle able to wake a running [`Reactor`] or post cross-thread closures.
#[derive(Clone)]
pub struct ReactorWaker {
    inner: Arc<SharedWakeQueue>,
}

impl ReactorWaker {
    /// Wake `epoll_pwait2` immediately without queuing a closure.
    pub fn wake(&self) {
        self.inner.notify_wake();
    }

    /// Request the reactor loop to exit cleanly at the next iteration boundary.
    pub fn request_stop(&self) {
        self.inner
            .stop_requested
            .store(true, AtomicOrdering::Release);
        self.inner.notify_wake();
    }

    /// Enqueue a closure to execute on the reactor thread and wake `epoll_pwait2`.
    pub fn send_async<F>(&self, cb: F)
    where
        F: FnOnce(&mut Reactor, f64) + Send + 'static,
    {
        {
            let mut guard = self.inner.callbacks.lock().unwrap();
            guard.push(Box::new(cb));
        }
        self.inner.notify_wake();
    }
}

/// Activate real-time scheduling (`mlockall` + `SCHED_FIFO`) on Linux hosts.
///
/// Touches `k2chelper::get_monotonic()` first so the helper clock path is paged in
/// before `mlockall(MCL_CURRENT | MCL_FUTURE)`.
pub fn enable_realtime(fifo_priority: Option<i32>, lock_memory: bool) -> Result<(), String> {
    let _ = k2chelper::get_monotonic();

    if lock_memory {
        // SAFETY: Locks current and future pages of the calling process into RAM.
        let rc = unsafe { libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) };
        if rc != 0 {
            return Err(format!(
                "mlockall(MCL_CURRENT | MCL_FUTURE) failed: {}",
                io::Error::last_os_error()
            ));
        }
    }

    if let Some(prio) = fifo_priority {
        // SAFETY: Zero-initializes all platform-specific `sched_param` fields (including
        // musl's `sched_ss_*` sporadic-server fields on `armv7-unknown-linux-musleabihf`).
        let mut param: libc::sched_param = unsafe { std::mem::zeroed() };
        param.sched_priority = prio;
        // SAFETY: Invokes Linux `SYS_sched_setscheduler` directly (`tid = 0` = calling thread)
        // because musl libc stubs `libc::sched_setscheduler()` to `-ENOSYS` (`os error 38`).
        let rc = unsafe {
            libc::syscall(
                libc::SYS_sched_setscheduler,
                0 as libc::c_int,
                libc::SCHED_FIFO as libc::c_int,
                &param as *const libc::sched_param,
            )
        };
        if rc < 0 {
            return Err(format!(
                "sched_setscheduler(SCHED_FIFO, {}) failed: {}",
                prio,
                io::Error::last_os_error()
            ));
        }
    }

    Ok(())
}

/// Pin the calling thread (`tid = 0`) to a single CPU core (`1` for `k2klippy` motion on K2OS,
/// `0` for control-plane threads) without altering its `SCHED_FIFO`/`SCHED_OTHER` policy.
pub fn pin_current_thread_to_cpu(cpu_id: usize) {
    if cpu_id < (std::mem::size_of::<usize>() * 8) {
        let mask: usize = 1usize << cpu_id;
        // SAFETY: Sets thread-level CPU affinity (`tid = 0`) via direct Linux syscall.
        unsafe {
            let _ = libc::syscall(
                libc::SYS_sched_setaffinity,
                0 as libc::c_int,
                std::mem::size_of::<usize>(),
                &mask as *const usize,
            );
        }
    }
}

/// Set the calling thread's 15-char Linux `comm` name (`/proc/<pid>/task/<tid>/comm`).
pub fn set_current_thread_comm(comm: &str) {
    let mut buf = [0u8; 16];
    let n = comm.len().min(15);
    buf[..n].copy_from_slice(&comm.as_bytes()[..n]);
    // SAFETY: `buf` is a NUL-terminated 16-byte stack array for `PR_SET_NAME`.
    unsafe {
        let _ = libc::prctl(
            libc::PR_SET_NAME,
            buf.as_ptr() as libc::c_ulong,
            0 as libc::c_ulong,
            0 as libc::c_ulong,
            0 as libc::c_ulong,
        );
    }
}

/// Demote the calling thread to `SCHED_OTHER` and pin its CPU affinity to `cpu_id` (best-effort).
///
/// Used by the dedicated `k2klippy-uds` webhooks reactor thread (`cpu_id = 0`) so `/tmp/klippy_uds`
/// remains 100% responsive on `CPU0` even when `k2klippy` was launched under `taskset 0x2` (`CPU1`)
/// with `SCHED_FIFO` real-time threads.
pub fn pin_thread_sched_other_on_cpu(cpu_id: usize) {
    // SAFETY: Resets calling thread (`tid = 0`) to `SCHED_OTHER` priority 0 via direct syscall
    // (musl stubs `libc::sched_setscheduler` to `-ENOSYS`).
    unsafe {
        let param: libc::sched_param = std::mem::zeroed();
        let _ = libc::syscall(
            libc::SYS_sched_setscheduler,
            0 as libc::c_int,
            libc::SCHED_OTHER as libc::c_int,
            &param as *const libc::sched_param,
        );
        if cpu_id < (std::mem::size_of::<usize>() * 8) {
            let mask: usize = 1usize << cpu_id;
            let _ = libc::syscall(
                libc::SYS_sched_setaffinity,
                0 as libc::c_int,
                std::mem::size_of::<usize>(),
                &mask as *const usize,
            );
        }
    }
}

/// Single-threaded deterministic `epoll` + monotonic timer-wheel reactor.
pub struct Reactor {
    epoll_fd: RawFd,
    wake_fd: RawFd,
    wake_shared: Arc<SharedWakeQueue>,
    timers: Slab<TimerSlot>,
    heap: BinaryHeap<HeapEntry>,
    next_seq: AtomicU64,
    fds: Slab<FdSlot>,
    fd_to_slot: FxHashMap<RawFd, usize>,
}

impl Reactor {
    /// Create a new `epoll` reactor with a single-FD `EFD_NONBLOCK | EFD_CLOEXEC` wake `eventfd`.
    pub fn new() -> io::Result<Self> {
        // SAFETY: Creates a new epoll instance with `EPOLL_CLOEXEC`.
        let epoll_fd = unsafe { libc::epoll_create1(libc::EPOLL_CLOEXEC) };
        if epoll_fd < 0 {
            return Err(io::Error::last_os_error());
        }

        // SAFETY: Creates a non-blocking `CLOEXEC` eventfd for cross-thread wakeups.
        let wake_fd = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
        if wake_fd < 0 {
            let err = io::Error::last_os_error();
            unsafe {
                libc::close(epoll_fd);
            }
            return Err(err);
        }

        let mut ev = libc::epoll_event {
            events: libc::EPOLLIN as u32,
            u64: WAKE_EVENT_TOKEN,
        };
        // SAFETY: Registers `wake_fd` on `epoll_fd`.
        let ctl_rc =
            unsafe { libc::epoll_ctl(epoll_fd, libc::EPOLL_CTL_ADD, wake_fd, &mut ev) };
        if ctl_rc != 0 {
            let err = io::Error::last_os_error();
            unsafe {
                libc::close(wake_fd);
                libc::close(epoll_fd);
            }
            return Err(err);
        }

        let wake_shared = Arc::new(SharedWakeQueue {
            wake_fd,
            closed: AtomicBool::new(false),
            stop_requested: AtomicBool::new(false),
            callbacks: Mutex::new(Vec::new()),
        });

        Ok(Self {
            epoll_fd,
            wake_fd,
            wake_shared,
            timers: Slab::new(),
            heap: BinaryHeap::new(),
            next_seq: AtomicU64::new(1),
            fds: Slab::new(),
            fd_to_slot: FxHashMap::default(),
        })
    }

    /// Obtain a thread-safe [`ReactorWaker`] handle for cross-thread wakeups and async tasks.
    pub fn waker(&self) -> ReactorWaker {
        ReactorWaker {
            inner: Arc::clone(&self.wake_shared),
        }
    }

    /// Current monotonic clock in seconds (`f64`).
    #[inline]
    pub fn monotonic(&self) -> f64 {
        monotonic_sec()
    }

    /// Request the reactor loop to terminate cleanly.
    pub fn request_stop(&self) {
        self.wake_shared
            .stop_requested
            .store(true, AtomicOrdering::Release);
        self.wake_shared.notify_wake();
    }

    pub fn is_stop_requested(&self) -> bool {
        self.wake_shared.stop_requested.load(AtomicOrdering::Acquire)
    }

    /// Register a monotonic timer callback returning its next waketime (`f64` or [`NEVER`]).
    pub fn register_timer<F>(&mut self, waketime: f64, callback: F) -> TimerId
    where
        F: FnMut(&mut Reactor, f64) -> f64 + 'static,
    {
        let wake_ns = sec_to_ns(waketime);
        let generation = 1u64;
        let slot_idx = self.timers.insert(TimerSlot {
            wake_ns,
            generation,
            explicitly_updated: false,
            callback: Some(Box::new(callback)),
        });
        if wake_ns < NEVER_NS {
            let seq = self.next_seq.fetch_add(1, AtomicOrdering::Relaxed);
            self.heap.push(HeapEntry {
                wake_ns,
                generation,
                seq,
                slot_idx,
            });
        }
        TimerId(slot_idx)
    }

    /// Update an existing timer's next waketime (`NOW`, monotonic seconds, or `NEVER`).
    pub fn update_timer(&mut self, id: TimerId, waketime: f64) {
        let Some(slot) = self.timers.get_mut(id.0) else {
            return;
        };
        let wake_ns = sec_to_ns(waketime);
        slot.generation = slot.generation.wrapping_add(1);
        slot.wake_ns = wake_ns;
        slot.explicitly_updated = true;
        let gen_val = slot.generation;
        if wake_ns < NEVER_NS {
            let seq = self.next_seq.fetch_add(1, AtomicOrdering::Relaxed);
            self.heap.push(HeapEntry {
                wake_ns,
                generation: gen_val,
                seq,
                slot_idx: id.0,
            });
        }
    }

    /// Unregister and drop a timer permanently.
    pub fn unregister_timer(&mut self, id: TimerId) {
        if self.timers.contains(id.0) {
            self.timers.remove(id.0);
        }
    }

    /// Register a raw Unix file descriptor with `epoll` for `events` (`EVENT_READ`, `EVENT_WRITE`).
    pub fn register_fd<F>(&mut self, fd: RawFd, events: u32, callback: F) -> io::Result<FdHandle>
    where
        F: FnMut(&mut Reactor, f64, u32) + 'static,
    {
        if let Some(&existing_idx) = self.fd_to_slot.get(&fd) {
            self.unregister_fd(FdHandle(existing_idx));
        }

        let slot_idx = self.fds.insert(FdSlot {
            fd,
            events,
            callback: Some(Box::new(callback)),
        });
        let mut ev = libc::epoll_event {
            events,
            u64: slot_idx as u64,
        };
        // SAFETY: Registers `fd` on `self.epoll_fd`.
        let rc = unsafe { libc::epoll_ctl(self.epoll_fd, libc::EPOLL_CTL_ADD, fd, &mut ev) };
        if rc != 0 {
            let err = io::Error::last_os_error();
            self.fds.remove(slot_idx);
            return Err(err);
        }
        self.fd_to_slot.insert(fd, slot_idx);
        Ok(FdHandle(slot_idx))
    }

    /// Modify watched `epoll` events for an already-registered [`FdHandle`].
    pub fn modify_fd(&mut self, handle: FdHandle, events: u32) -> io::Result<()> {
        let Some(slot) = self.fds.get_mut(handle.0) else {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                "FdHandle is no longer registered",
            ));
        };
        let mut ev = libc::epoll_event {
            events,
            u64: handle.0 as u64,
        };
        // SAFETY: Updates `slot.fd` events on `self.epoll_fd`.
        let rc = unsafe { libc::epoll_ctl(self.epoll_fd, libc::EPOLL_CTL_MOD, slot.fd, &mut ev) };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
        slot.events = events;
        Ok(())
    }

    /// Unregister a file descriptor from `epoll` (does not close `fd`).
    pub fn unregister_fd(&mut self, handle: FdHandle) {
        if !self.fds.contains(handle.0) {
            return;
        }
        let slot = self.fds.remove(handle.0);
        self.fd_to_slot.remove(&slot.fd);
        // SAFETY: Removes `slot.fd` from `self.epoll_fd` (ignores EBADF if caller closed `fd` first).
        unsafe {
            let _ = libc::epoll_ctl(
                self.epoll_fd,
                libc::EPOLL_CTL_DEL,
                slot.fd,
                std::ptr::null_mut(),
            );
        }
    }

    /// Drain due async closures, fire due timers, and poll `epoll` once up to `max_wait_ms`.
    pub fn poll_once(&mut self, max_wait_ms: Option<i32>) -> io::Result<()> {
        // 1. Run any cross-thread async callbacks queued before sleeping.
        self.drain_async_callbacks();

        // 2. Fire all due timers in deterministic monotonic order.
        let timeout_ns = self.dispatch_due_timers(max_wait_ms);
        if self.is_stop_requested() {
            return Ok(());
        }

        // 3. Wait for FD readiness or next timer deadline via nanosecond `epoll_pwait2(2)`
        //    (falling back seamlessly to millisecond `epoll_wait` only on `ENOSYS`).
        let mut events = [libc::epoll_event { events: 0, u64: 0 }; 32];
        let ts_opt = timeout_ns.map(|ns| KernelTimespec {
            tv_sec: (ns / 1_000_000_000) as i64,
            tv_nsec: (ns % 1_000_000_000) as i64,
        });
        let ts_ptr = match ts_opt.as_ref() {
            Some(ts) => ts as *const KernelTimespec,
            None => std::ptr::null(),
        };
        // SAFETY: `events` is a valid stack array of 32 `epoll_event`s and `ts_ptr` is
        // either NULL (infinite wait) or points to a valid 64-bit `KernelTimespec`.
        let mut n = unsafe {
            libc::syscall(
                SYS_EPOLL_PWAIT2,
                self.epoll_fd,
                events.as_mut_ptr(),
                events.len() as libc::c_int,
                ts_ptr,
                std::ptr::null::<libc::c_void>(),
                std::mem::size_of::<u64>(),
            ) as libc::c_int
        };
        if n < 0 && io::Error::last_os_error().raw_os_error() == Some(libc::ENOSYS) {
            let timeout_ms = match timeout_ns {
                Some(0) => 0,
                Some(ns) => ns.div_ceil(1_000_000).min(i32::MAX as u64) as i32,
                None => -1,
            };
            n = unsafe {
                libc::epoll_wait(
                    self.epoll_fd,
                    events.as_mut_ptr(),
                    events.len() as libc::c_int,
                    timeout_ms,
                )
            };
        }
        if n < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                return Ok(());
            }
            return Err(err);
        }

        let eventtime = monotonic_sec();
        for ev in &events[..(n as usize)] {
            if ev.u64 == WAKE_EVENT_TOKEN {
                self.drain_wake_eventfd();
                self.drain_async_callbacks();
                continue;
            }
            let slot_idx = ev.u64 as usize;
            let cb_opt = self
                .fds
                .get_mut(slot_idx)
                .and_then(|slot| slot.callback.take());
            if let Some(mut cb) = cb_opt {
                cb(self, eventtime, ev.events);
                if let Some(slot) = self.fds.get_mut(slot_idx) {
                    if slot.callback.is_none() {
                        slot.callback = Some(cb);
                    }
                }
            }
        }

        // 4. Fire any timers that became due during `epoll_wait` or FD handlers.
        let _ = self.dispatch_due_timers(Some(0));
        self.drain_async_callbacks();
        Ok(())
    }

    /// Run the reactor event loop until `request_stop()` is invoked.
    pub fn run(&mut self) -> io::Result<()> {
        while !self.is_stop_requested() {
            self.poll_once(None)?;
        }
        Ok(())
    }

    fn drain_wake_eventfd(&self) {
        let mut val: u64 = 0;
        // SAFETY: Non-blocking 8-byte read resets the kernel `eventfd` counter in one syscall.
        unsafe {
            let _ = libc::read(
                self.wake_fd,
                (&mut val as *mut u64).cast(),
                std::mem::size_of::<u64>(),
            );
        }
    }

    fn drain_async_callbacks(&mut self) {
        let pending: Vec<AsyncCallback> = {
            let mut guard = self.wake_shared.callbacks.lock().unwrap();
            std::mem::take(&mut *guard)
        };
        if pending.is_empty() {
            return;
        }
        let now = monotonic_sec();
        for cb in pending {
            cb(self, now);
        }
    }

    /// Dispatch due timers (bounded per pass so a zero-interval timer cannot starve `epoll`).
    /// Returns remaining nanoseconds until the earliest active timer (`None` = infinite wait).
    fn dispatch_due_timers(&mut self, max_wait_ms: Option<i32>) -> Option<u64> {
        let mut fired = 0usize;
        while fired < 256 && !self.is_stop_requested() {
            let now_ns = monotonic_ns();
            let Some(&top) = self.heap.peek() else {
                break;
            };

            // Discard stale heap entries cleanly.
            let is_valid = self
                .timers
                .get(top.slot_idx)
                .is_some_and(|s| s.generation == top.generation && s.wake_ns == top.wake_ns);
            if !is_valid {
                self.heap.pop();
                continue;
            }

            if top.wake_ns > now_ns {
                break;
            }

            self.heap.pop();
            let cb_opt = self.timers.get_mut(top.slot_idx).and_then(|s| {
                s.explicitly_updated = false;
                s.callback.take()
            });

            if let Some(mut cb) = cb_opt {
                let now_sec = now_ns as f64 * 1e-9;
                let next_sec = cb(self, now_sec);
                fired += 1;

                if let Some(slot) = self.timers.get_mut(top.slot_idx) {
                    if slot.callback.is_none() {
                        slot.callback = Some(cb);
                    }
                    // Only apply `next_sec` if the callback didn't explicitly call `update_timer`.
                    if !slot.explicitly_updated {
                        let next_ns = sec_to_ns(next_sec);
                        slot.generation = slot.generation.wrapping_add(1);
                        slot.wake_ns = next_ns;
                        let gen_val = slot.generation;
                        if next_ns < NEVER_NS {
                            let seq = self.next_seq.fetch_add(1, AtomicOrdering::Relaxed);
                            self.heap.push(HeapEntry {
                                wake_ns: next_ns,
                                generation: gen_val,
                                seq,
                                slot_idx: top.slot_idx,
                            });
                        }
                    }
                }
            }
        }

        // Compute exact remaining nanoseconds until the earliest active timer.
        let now_ns = monotonic_ns();
        let next_timeout_ns = loop {
            let Some(&top) = self.heap.peek() else {
                break None;
            };
            let is_valid = self
                .timers
                .get(top.slot_idx)
                .is_some_and(|s| s.generation == top.generation && s.wake_ns == top.wake_ns);
            if !is_valid {
                self.heap.pop();
                continue;
            }
            if top.wake_ns <= now_ns {
                break Some(0u64);
            }
            break Some(top.wake_ns - now_ns);
        };

        let cap_ns = max_wait_ms.and_then(|m| {
            if m < 0 {
                None
            } else {
                Some((m as u64).saturating_mul(1_000_000))
            }
        });

        match (next_timeout_ns, cap_ns) {
            (Some(t), Some(m)) => Some(t.min(m)),
            (Some(t), None) => Some(t),
            (None, Some(m)) => Some(m),
            (None, None) => None,
        }
    }
}

impl Drop for Reactor {
    fn drop(&mut self) {
        self.wake_shared
            .closed
            .store(true, AtomicOrdering::Release);
        // SAFETY: Closes owned `eventfd` and `epoll` file descriptors once.
        unsafe {
            libc::close(self.wake_fd);
            libc::close(self.epoll_fd);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::thread;
    use std::time::Duration;

    #[test]
    fn fires_timers_in_deterministic_monotonic_order_and_reschedules() {
        let mut reactor = Reactor::new().expect("create reactor");
        let base = reactor.monotonic();
        let log: Rc<RefCell<Vec<&'static str>>> = Rc::new(RefCell::new(Vec::new()));

        let log_c = Rc::clone(&log);
        reactor.register_timer(base + 0.030, move |r, _| {
            log_c.borrow_mut().push("third_and_stop");
            r.request_stop();
            NEVER
        });

        let log_a = Rc::clone(&log);
        let mut count_a = 0;
        reactor.register_timer(base + 0.005, move |_, now| {
            count_a += 1;
            if count_a == 1 {
                log_a.borrow_mut().push("first");
                now + 0.015
            } else {
                log_a.borrow_mut().push("second_repeat");
                NEVER
            }
        });

        let log_b = Rc::clone(&log);
        reactor.register_timer(base + 0.012, move |_, _| {
            log_b.borrow_mut().push("between");
            NEVER
        });

        reactor.run().expect("run reactor");
        assert_eq!(
            *log.borrow(),
            vec!["first", "between", "second_repeat", "third_and_stop"]
        );
    }

    #[test]
    fn handles_cross_thread_wakeup_and_epoll_fd_readability() {
        let mut reactor = Reactor::new().expect("create reactor");
        let waker = reactor.waker();

        let mut pipe_fds = [0 as libc::c_int; 2];
        let rc = unsafe { libc::pipe2(pipe_fds.as_mut_ptr(), libc::O_NONBLOCK | libc::O_CLOEXEC) };
        assert_eq!(rc, 0);
        let read_fd = pipe_fds[0];
        let write_fd = pipe_fds[1];

        let received = Arc::new(Mutex::new(Vec::<u8>::new()));
        let received_cb = Arc::clone(&received);
        reactor
            .register_fd(read_fd, EVENT_READ, move |r, _, _| {
                let mut buf = [0u8; 16];
                let n = unsafe { libc::read(read_fd, buf.as_mut_ptr().cast(), buf.len()) };
                if n > 0 {
                    received_cb
                        .lock()
                        .unwrap()
                        .extend_from_slice(&buf[..(n as usize)]);
                    r.request_stop();
                }
            })
            .expect("register pipe read_fd");

        let async_flag = Arc::new(AtomicBool::new(false));
        let async_flag_bg = Arc::clone(&async_flag);
        let bg = thread::spawn(move || {
            thread::sleep(Duration::from_millis(10));
            waker.send_async(move |_, _| {
                async_flag_bg.store(true, AtomicOrdering::Release);
            });
            thread::sleep(Duration::from_millis(5));
            let msg = b"ping";
            unsafe {
                let _ = libc::write(write_fd, msg.as_ptr().cast(), msg.len());
            }
        });

        reactor.run().expect("reactor run");
        bg.join().unwrap();

        unsafe {
            libc::close(read_fd);
            libc::close(write_fd);
        }

        assert!(async_flag.load(AtomicOrdering::Acquire));
        assert_eq!(&*received.lock().unwrap(), b"ping");
    }
}
