//! Timer and file-descriptor `poll()` event dispatcher (`pollreactor.c` port).

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;
use core::sync::atomic::{AtomicI32, Ordering};

use crate::pyhelper::{get_monotonic, report_errno};
use crate::sys::{self, PollFd, F_GETFL, F_SETFL, O_NONBLOCK, POLLHUP, POLLIN};

pub const PR_NOW: f64 = 0.0;
pub const PR_NEVER: f64 = 9999999999999999.9;

pub type FdCallback = unsafe extern "C" fn(data: *mut u8, eventtime: f64);
pub type TimerCallback = unsafe extern "C" fn(data: *mut u8, eventtime: f64) -> f64;

#[derive(Clone, Copy)]
struct PollReactorTimer {
    waketime: f64,
    callback: Option<TimerCallback>,
}

pub struct PollReactor {
    num_fds: usize,
    num_timers: usize,
    must_exit: AtomicI32,
    callback_data: *mut u8,
    next_timer: f64,
    fds: Vec<PollFd>,
    fd_callbacks: Vec<Option<FdCallback>>,
    timers: Vec<PollReactorTimer>,
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_alloc(
    num_fds: i32,
    num_timers: i32,
    callback_data: *mut u8,
) -> *mut PollReactor {
    let nfds = num_fds.max(0) as usize;
    let ntimers = num_timers.max(0) as usize;
    let pr = PollReactor {
        num_fds: nfds,
        num_timers: ntimers,
        must_exit: AtomicI32::new(0),
        callback_data,
        next_timer: PR_NEVER,
        fds: vec![PollFd::default(); nfds],
        fd_callbacks: vec![None; nfds],
        timers: vec![
            PollReactorTimer {
                waketime: PR_NEVER,
                callback: None,
            };
            ntimers
        ],
    };
    Box::into_raw(Box::new(pr))
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_free(pr: *mut PollReactor) {
    if !pr.is_null() {
        drop(Box::from_raw(pr));
    }
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_add_fd(
    pr: *mut PollReactor,
    pos: i32,
    fd: i32,
    callback: *mut u8,
    write_only: i32,
) {
    if pr.is_null() || pos < 0 {
        return;
    }
    let idx = pos as usize;
    if idx >= (*pr).num_fds {
        return;
    }
    let cb = if callback.is_null() {
        None
    } else {
        Some(core::mem::transmute::<*mut u8, FdCallback>(callback))
    };
    let events = POLLHUP | if write_only != 0 { 0 } else { POLLIN };
    let fds_ptr = (*pr).fds.as_mut_ptr();
    (*fds_ptr.add(idx)) = PollFd {
        fd,
        events,
        revents: 0,
    };
    let cbs_ptr = (*pr).fd_callbacks.as_mut_ptr();
    *cbs_ptr.add(idx) = cb;
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_add_timer(
    pr: *mut PollReactor,
    pos: i32,
    callback: *mut u8,
) {
    if pr.is_null() || pos < 0 {
        return;
    }
    let idx = pos as usize;
    if idx >= (*pr).num_timers {
        return;
    }
    let cb = if callback.is_null() {
        None
    } else {
        Some(core::mem::transmute::<*mut u8, TimerCallback>(callback))
    };
    let timers_ptr = (*pr).timers.as_mut_ptr();
    (*timers_ptr.add(idx)).callback = cb;
    (*timers_ptr.add(idx)).waketime = PR_NEVER;
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_get_timer(pr: *mut PollReactor, pos: i32) -> f64 {
    if pr.is_null() || pos < 0 {
        return PR_NEVER;
    }
    let idx = pos as usize;
    if idx >= (*pr).num_timers {
        return PR_NEVER;
    }
    let timers_ptr = (*pr).timers.as_ptr();
    (*timers_ptr.add(idx)).waketime
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_update_timer(
    pr: *mut PollReactor,
    pos: i32,
    waketime: f64,
) {
    if pr.is_null() || pos < 0 {
        return;
    }
    let idx = pos as usize;
    if idx >= (*pr).num_timers {
        return;
    }
    let timers_ptr = (*pr).timers.as_mut_ptr();
    (*timers_ptr.add(idx)).waketime = waketime;
    if waketime < (*pr).next_timer {
        (*pr).next_timer = waketime;
    }
}

/// Check and dispatch expired timers without holding `&mut PollReactor` across
/// callbacks (callbacks re-enter `pollreactor_get_timer` / `pollreactor_update_timer`).
unsafe fn pollreactor_check_timers(pr: *mut PollReactor, eventtime: f64, mut busy: bool) -> i32 {
    if eventtime >= (*pr).next_timer {
        (*pr).next_timer = PR_NEVER;
        let num_timers = (*pr).num_timers;
        let cb_data = (*pr).callback_data;
        let timers_ptr = (*pr).timers.as_mut_ptr();
        let mut i = 0;
        while i < num_timers {
            let mut t = (*timers_ptr.add(i)).waketime;
            if eventtime >= t {
                busy = true;
                if let Some(cb) = (*timers_ptr.add(i)).callback {
                    // Note: `waketime` intentionally stays unchanged during `cb`
                    // so `pollreactor_get_timer(pr, i) == PR_NOW` works inside
                    // `serialqueue::retransmit_event`.
                    t = cb(cb_data, eventtime);
                }
                (*timers_ptr.add(i)).waketime = t;
            }
            if t < (*pr).next_timer {
                (*pr).next_timer = t;
            }
            i += 1;
        }
    }
    if busy {
        return 0;
    }
    let timeout = sys::m_ceil(((*pr).next_timer - eventtime) * 1000.0);
    if !timeout.is_finite() || timeout > 1000.0 {
        1000
    } else if timeout < 1.0 {
        1
    } else {
        timeout as i32
    }
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_run(pr: *mut PollReactor) {
    if pr.is_null() {
        return;
    }
    #[allow(unused_unsafe)]
    let mut eventtime = unsafe { get_monotonic() };
    let mut busy = true;
    while (*pr).must_exit.load(Ordering::Acquire) == 0 {
        let timeout = pollreactor_check_timers(pr, eventtime, busy);
        busy = false;
        let fds_ptr = (*pr).fds.as_mut_ptr();
        let num_fds = (*pr).num_fds;
        let ret = sys::poll(fds_ptr, num_fds, timeout);
        #[allow(unused_unsafe)]
        {
            eventtime = unsafe { get_monotonic() };
        }
        if ret > 0 {
            busy = true;
            let cb_data = (*pr).callback_data;
            let cbs_ptr = (*pr).fd_callbacks.as_ptr();
            let mut i = 0;
            while i < num_fds {
                if (*fds_ptr.add(i)).revents != 0 {
                    if let Some(cb) = *cbs_ptr.add(i) {
                        cb(cb_data, eventtime);
                    }
                }
                i += 1;
            }
        } else if ret < 0 {
            report_errno("poll", ret);
            (*pr).must_exit.store(1, Ordering::Release);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_do_exit(pr: *mut PollReactor) {
    if !pr.is_null() {
        (*pr).must_exit.store(1, Ordering::Release);
    }
}

#[no_mangle]
pub unsafe extern "C" fn pollreactor_is_exit(pr: *mut PollReactor) -> i32 {
    if pr.is_null() {
        1
    } else {
        (*pr).must_exit.load(Ordering::Acquire)
    }
}

#[no_mangle]
pub unsafe extern "C" fn fd_set_non_blocking(fd: i32) -> i32 {
    let flags = sys::fcntl(fd, F_GETFL);
    if flags < 0 {
        report_errno("fcntl getfl", flags);
        return -1;
    }
    let ret = sys::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    if ret < 0 {
        report_errno("fcntl setfl", flags);
        return -1;
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    struct TestCtx {
        timer_hits: u32,
        was_pr_now: bool,
        fd_hits: u32,
        pipe_fds: [i32; 2],
        pr: *mut PollReactor,
    }

    unsafe extern "C" fn on_timer(data: *mut u8, _eventtime: f64) -> f64 {
        let ctx = &mut *(data as *mut TestCtx);
        if pollreactor_get_timer(ctx.pr, 0) == PR_NOW {
            ctx.was_pr_now = true;
        }
        ctx.timer_hits += 1;
        if ctx.timer_hits == 1 {
            // Write to pipe to trigger fd callback next
            let byte = [b'!'];
            let _ = sys::write(ctx.pipe_fds[1], byte.as_ptr(), 1);
        }
        PR_NEVER
    }

    unsafe extern "C" fn on_fd(data: *mut u8, _eventtime: f64) {
        let ctx = &mut *(data as *mut TestCtx);
        let mut buf = [0u8; 16];
        let _ = sys::read(ctx.pipe_fds[0], buf.as_mut_ptr(), buf.len());
        ctx.fd_hits += 1;
        pollreactor_do_exit(ctx.pr);
    }

    #[test]
    fn test_pollreactor_timers_and_fds() {
        unsafe {
            let mut pipe_fds = [0i32; 2];
            assert_eq!(sys::pipe(pipe_fds.as_mut_ptr()), 0);
            assert_eq!(fd_set_non_blocking(pipe_fds[0]), 0);
            assert_eq!(fd_set_non_blocking(pipe_fds[1]), 0);

            let mut ctx = TestCtx {
                timer_hits: 0,
                was_pr_now: false,
                fd_hits: 0,
                pipe_fds,
                pr: core::ptr::null_mut(),
            };
            let pr = pollreactor_alloc(1, 2, (&mut ctx as *mut TestCtx) as *mut u8);
            ctx.pr = pr;
            pollreactor_add_fd(pr, 0, pipe_fds[0], on_fd as *mut u8, 0);
            pollreactor_add_timer(pr, 0, on_timer as *mut u8);
            assert_eq!(pollreactor_get_timer(pr, 0), PR_NEVER);

            pollreactor_update_timer(pr, 0, PR_NOW);
            assert_eq!(pollreactor_get_timer(pr, 0), PR_NOW);
            assert_eq!(pollreactor_is_exit(pr), 0);

            pollreactor_run(pr);

            assert_eq!(pollreactor_is_exit(pr), 1);
            assert_eq!(ctx.timer_hits, 1);
            assert!(ctx.was_pr_now);
            assert_eq!(ctx.fd_hits, 1);

            pollreactor_free(pr);
            sys::close(pipe_fds[0]);
            sys::close(pipe_fds[1]);
        }
    }
}
