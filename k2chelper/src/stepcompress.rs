//! Stepper pulse schedule compression (`interval`, `count`, `add` quadratic
//! bisection) and step history lookup
//! (pure-Rust `#![no_std]` port of Klipper `chelper/stepcompress.c` including
//! the upstream `queue_append_far` -> `queue_append_extend` bugfix).

use alloc::collections::VecDeque;
use alloc::vec;
use alloc::vec::Vec;

use crate::msgblock::{encode_msg_u32s, QueueMessage};
use crate::pyhelper::errorf_fmt;

pub const ERROR_RET: i32 = -989898989;
pub const CLOCK_DIFF_MAX: u64 = 3 << 28;
pub const SDS_FILTER_TIME: f64 = 0.000750;

const CHECK_LINES: bool = true;
const QUEUE_START_SIZE: usize = 1024;
const QUADRATIC_DEV: u32 = 11;

#[cfg(not(target_env = "musl"))]
#[link(name = "m")]
extern "C" {}

extern "C" {
    fn sqrt(x: f64) -> f64;
}

#[inline(always)]
fn libm_sqrt(x: f64) -> f64 {
    unsafe { sqrt(x) }
}

/// CFFI struct matching `struct pull_history_steps` in `chelper/__init__.py`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PullHistorySteps {
    pub first_clock: u64,
    pub last_clock: u64,
    pub start_position: i64,
    pub step_count: i32,
    pub interval: i32,
    pub add: i32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct StepMove {
    interval: u32,
    count: u16,
    add: i16,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct HistorySteps {
    first_clock: u64,
    last_clock: u64,
    start_position: i64,
    step_count: i32,
    interval: i32,
    add: i32,
}

#[derive(Clone, Copy, Debug)]
struct Points {
    minp: i32,
    maxp: i32,
}

#[inline(always)]
fn idiv_up(n: i32, d: i32) -> i32 {
    debug_assert!(d > 0);
    let du = (d as u32).max(1);
    if n >= 0 {
        // Overflow-free 32-bit unsigned ceil division (`(n as u32) + du - 1 <= 2^32 - 3`),
        // emitting a single hardware `udiv` on ARMv7 Cortex-A7 instead of `__aeabi_ldivmod`.
        (((n as u32).wrapping_add(du - 1)) / du) as i32
    } else {
        0u32.wrapping_sub((n.wrapping_neg() as u32) / du) as i32
    }
}

#[inline(always)]
fn idiv_down(n: i32, d: i32) -> i32 {
    debug_assert!(d > 0);
    let du = (d as u32).max(1);
    if n >= 0 {
        ((n as u32) / du) as i32
    } else {
        // Overflow-free 32-bit unsigned floor division for negative `n`
        // (`(-n as u32) + du - 1 <= 2^31 + (2^31 - 2) = 2^32 - 2`).
        0u32.wrapping_sub(((n.wrapping_neg() as u32).wrapping_add(du - 1)) / du) as i32
    }
}

/// Stepper pulse compressor with pre-allocated `qstep` clock storage and
/// zero-steady-state-allocation `HistorySteps` / `QueueMessage` ring buffers.
pub struct StepCompress {
    // Pre-allocated lower-32-bit step clock buffer (`queue[queue_pos..queue_next]`)
    queue: Vec<u32>,
    queue_pos: usize,
    queue_next: usize,

    // Timing & error parameters
    max_error: u32,
    mcu_time_offset: f64,
    mcu_freq: f64,
    last_step_print_time: f64,

    // MCU message generation
    last_step_clock: u64,
    ext_msg_queue: *mut VecDeque<QueueMessage>,
    owned_msgs: VecDeque<QueueMessage>,
    oid: u32,
    queue_step_msgtag: i32,
    set_next_step_dir_msgtag: i32,
    sdir: i32,
    invert_sdir: i32,

    // Step+dir+step filter state
    next_step_clock: u64,
    next_step_dir: i32,

    // History tracking (newest at front, oldest at back — matching C `list_add_head`)
    last_position: i64,
    history: VecDeque<HistorySteps>,
}

impl Default for StepCompress {
    fn default() -> Self {
        Self::new()
    }
}

impl StepCompress {
    /// Create a standalone `StepCompress` with internal pre-allocated buffers.
    pub fn new() -> Self {
        Self::new_with_queue(core::ptr::null_mut())
    }

    /// Create a `StepCompress` writing emitted `QueueMessage`s into `ext_msg_queue`
    /// (used by `SyncEmitter` so `stepcompress` and `syncemitter_queue_msg` share
    /// one pre-allocated `VecDeque<QueueMessage>`).
    pub(crate) fn new_with_queue(ext_msg_queue: *mut VecDeque<QueueMessage>) -> Self {
        let owned_cap = if ext_msg_queue.is_null() { 64 } else { 0 };
        Self {
            queue: vec![0u32; QUEUE_START_SIZE],
            queue_pos: 0,
            queue_next: 0,
            max_error: 0,
            mcu_time_offset: 0.0,
            mcu_freq: 0.0,
            last_step_print_time: 0.0,
            last_step_clock: 0,
            ext_msg_queue,
            owned_msgs: VecDeque::with_capacity(owned_cap),
            oid: 0,
            queue_step_msgtag: 0,
            set_next_step_dir_msgtag: 0,
            sdir: -1,
            invert_sdir: 0,
            next_step_clock: 0,
            next_step_dir: 0,
            last_position: 0,
            history: VecDeque::with_capacity(256),
        }
    }

    #[inline(always)]
    fn push_msg(&mut self, qm: QueueMessage) {
        if !self.ext_msg_queue.is_null() {
            unsafe { (*self.ext_msg_queue).push_back(qm) };
        } else {
            self.owned_msgs.push_back(qm);
        }
    }

    /// Access the active output message queue (useful for standalone tests).
    pub fn msg_queue_mut(&mut self) -> &mut VecDeque<QueueMessage> {
        if !self.ext_msg_queue.is_null() {
            unsafe { &mut *self.ext_msg_queue }
        } else {
            &mut self.owned_msgs
        }
    }

    #[inline(always)]
    pub fn get_oid(&self) -> u32 {
        self.oid
    }

    /// Return the pending step direction (`0` or `1`) for `itersolve`.
    #[inline(always)]
    pub fn get_step_dir(&self) -> i32 {
        self.next_step_dir
    }

    #[inline]
    pub fn fill(
        &mut self,
        oid: u32,
        max_error: u32,
        queue_step_msgtag: i32,
        set_next_step_dir_msgtag: i32,
    ) {
        self.oid = oid;
        self.max_error = max_error;
        self.queue_step_msgtag = queue_step_msgtag;
        self.set_next_step_dir_msgtag = set_next_step_dir_msgtag;
    }

    #[inline]
    pub fn set_invert_sdir(&mut self, invert_sdir: u32) {
        let inv = if invert_sdir != 0 { 1 } else { 0 };
        if inv != self.invert_sdir {
            self.invert_sdir = inv;
            if self.sdir >= 0 {
                self.sdir ^= 1;
            }
        }
    }

    /// Expire step history entries with `last_clock <= end_clock`.
    pub fn history_expire(&mut self, end_clock: u64) {
        while let Some(oldest) = self.history.back() {
            if oldest.last_clock > end_clock {
                break;
            }
            self.history.pop_back();
        }
    }

    #[inline(always)]
    fn calc_last_step_print_time(&mut self) {
        let lsc = self.last_step_clock as f64;
        self.last_step_print_time = self.mcu_time_offset + (lsc - 0.5) / self.mcu_freq;
    }

    /// Set the conversion rate from `print_time` to MCU clock ticks.
    #[inline]
    pub fn set_time(&mut self, time_offset: f64, mcu_freq: f64) {
        self.mcu_time_offset = time_offset;
        self.mcu_freq = mcu_freq;
        self.calc_last_step_print_time();
    }

    #[inline(always)]
    unsafe fn minmax_rel(
        q_ptr: *const u32,
        lsc: u32,
        sc_max_err: u32,
        rel_idx: usize,
        prev_raw: u32,
    ) -> (Points, u32) {
        let cur_raw = *q_ptr.add(rel_idx);
        let point = cur_raw.wrapping_sub(lsc);
        let prevpoint = if rel_idx > 0 {
            prev_raw.wrapping_sub(lsc)
        } else {
            0
        };
        let mut max_error = point.wrapping_sub(prevpoint) >> 1;
        if max_error > sc_max_err {
            max_error = sc_max_err;
        }
        (
            Points {
                minp: point.wrapping_sub(max_error) as i32,
                maxp: point as i32,
            },
            cur_raw,
        )
    }

    /// Find a `StepMove` (`interval`, `count`, `add`) covering a prefix of queued steps
    /// via quadratic `add` bisection (bit-identical to upstream `compress_bisect_add`).
    fn compress_bisect_add(&self) -> StepMove {
        let qpos = self.queue_pos;
        let qlast = self.queue_next.min(qpos + 65535);
        let avail = qlast - qpos;
        debug_assert!(avail >= 1 && qlast <= self.queue.len());
        let q_ptr = unsafe { self.queue.as_ptr().add(qpos) };
        let lsc = self.last_step_clock as u32;
        let sc_max_err = self.max_error;

        let (point, first_raw) = unsafe { Self::minmax_rel(q_ptr, lsc, sc_max_err, 0, 0) };
        let mut outer_mininterval: i32 = point.minp;
        let mut outer_maxinterval: i32 = point.maxp;
        let mut add: i32 = 0;
        let mut minadd: i32 = -0x8000;
        let mut maxadd: i32 = 0x7fff;
        let mut bestinterval: i32 = 0;
        let mut bestcount: i32 = 1;
        let mut bestadd: i32 = 1;
        let mut bestreach: i32 = i32::MIN;
        let mut zerointerval: i32 = 0;
        let mut zerocount: i32 = 0;

        loop {
            // Find longest valid sequence with the given `add`.
            let mut nextpoint;
            let mut nextmininterval: i32 = outer_mininterval;
            let mut nextmaxinterval: i32 = outer_maxinterval;
            let mut interval: i32 = nextmaxinterval;
            let mut nextcount: i32 = 1;
            let mut prev_raw: u32 = first_raw;
            if add == 0 {
                loop {
                    let rel_idx = nextcount as usize;
                    nextcount += 1;
                    if rel_idx >= avail {
                        let count = nextcount - 1;
                        return StepMove {
                            interval: interval as u32,
                            count: count as u16,
                            add: 0,
                        };
                    }
                    let (np, cur_raw) =
                        unsafe { Self::minmax_rel(q_ptr, lsc, sc_max_err, rel_idx, prev_raw) };
                    nextpoint = np;
                    prev_raw = cur_raw;
                    if nextmininterval.wrapping_mul(nextcount) < nextpoint.minp {
                        nextmininterval = idiv_up(nextpoint.minp, nextcount);
                    }
                    if nextmaxinterval.wrapping_mul(nextcount) > nextpoint.maxp {
                        nextmaxinterval = idiv_down(nextpoint.maxp, nextcount);
                    }
                    if nextmininterval > nextmaxinterval {
                        break;
                    }
                    interval = nextmaxinterval;
                }
            } else {
                let mut c: i32 = 0;
                loop {
                    let prev_count = nextcount;
                    let rel_idx = prev_count as usize;
                    nextcount += 1;
                    if rel_idx >= avail {
                        let count = prev_count;
                        return StepMove {
                            interval: interval as u32,
                            count: count as u16,
                            add: add as i16,
                        };
                    }
                    let (np, cur_raw) =
                        unsafe { Self::minmax_rel(q_ptr, lsc, sc_max_err, rel_idx, prev_raw) };
                    nextpoint = np;
                    prev_raw = cur_raw;
                    c = c.wrapping_add(add.wrapping_mul(prev_count));
                    if nextmininterval.wrapping_mul(nextcount) < nextpoint.minp.wrapping_sub(c) {
                        nextmininterval = idiv_up(nextpoint.minp.wrapping_sub(c), nextcount);
                    }
                    if nextmaxinterval.wrapping_mul(nextcount) > nextpoint.maxp.wrapping_sub(c) {
                        nextmaxinterval = idiv_down(nextpoint.maxp.wrapping_sub(c), nextcount);
                    }
                    if nextmininterval > nextmaxinterval {
                        break;
                    }
                    interval = nextmaxinterval;
                }
            }

            // Check if this is the best sequence found so far.
            let count: i32 = nextcount - 1;
            let addfactor: i32 = count.wrapping_mul(count - 1) / 2;
            let reach: i32 = add
                .wrapping_mul(addfactor)
                .wrapping_add(interval.wrapping_mul(count));
            if reach > bestreach || (reach == bestreach && interval > bestinterval) {
                bestinterval = interval;
                bestcount = count;
                bestadd = add;
                bestreach = reach;
                if add == 0 {
                    zerointerval = interval;
                    zerocount = count;
                }
                if count > 0x200 {
                    // No `add` will improve sequence; avoid integer overflow.
                    break;
                }
            }

            // Check if a greater or lesser `add` could extend the sequence.
            let nextaddfactor: i32 = nextcount.wrapping_mul(nextcount - 1) / 2;
            let nextreach: i32 = add
                .wrapping_mul(nextaddfactor)
                .wrapping_add(interval.wrapping_mul(nextcount));
            if nextreach < nextpoint.minp {
                minadd = add + 1;
                outer_maxinterval = nextmaxinterval;
            } else {
                maxadd = add - 1;
                outer_mininterval = nextmininterval;
            }

            // Limit `add` range by maximum quadratic deviation.
            if count > 1 {
                let denom = ((count * count) as u32).max(1);
                let errdelta: i32 = (self.max_error.wrapping_mul(QUADRATIC_DEV) / denom) as i32;
                if minadd < add - errdelta {
                    minadd = add - errdelta;
                }
                if maxadd > add + errdelta {
                    maxadd = add + errdelta;
                }
            }

            // See if next point further limits the `add` range.
            let c_max: i32 = outer_maxinterval.wrapping_mul(nextcount);
            if minadd.wrapping_mul(nextaddfactor) < nextpoint.minp.wrapping_sub(c_max) {
                minadd = idiv_up(nextpoint.minp.wrapping_sub(c_max), nextaddfactor);
            }
            let c_min: i32 = outer_mininterval.wrapping_mul(nextcount);
            if maxadd.wrapping_mul(nextaddfactor) > nextpoint.maxp.wrapping_sub(c_min) {
                maxadd = idiv_down(nextpoint.maxp.wrapping_sub(c_min), nextaddfactor);
            }

            // Bisect valid `add` range and try again.
            if minadd > maxadd {
                break;
            }
            add = maxadd - (maxadd - minadd) / 4;
        }

        if zerocount + zerocount / 16 >= bestcount {
            // Prefer `add = 0` when similar in length to the best sequence.
            return StepMove {
                interval: zerointerval as u32,
                count: zerocount as u16,
                add: 0,
            };
        }
        StepMove {
            interval: bestinterval as u32,
            count: bestcount as u16,
            add: bestadd as i16,
        }
    }

    /// Verify every step pulse in `mv` lands inside `[minp, maxp]` without 31-bit overflow.
    fn check_line(&self, mv: StepMove) -> i32 {
        if !CHECK_LINES {
            return 0;
        }
        if mv.count == 0
            || (mv.interval == 0 && mv.add == 0 && mv.count > 1)
            || mv.interval >= 0x8000_0000
        {
            errorf_fmt(format_args!(
                "stepcompress o={} i={} c={} a={}: Invalid sequence",
                self.oid, mv.interval, mv.count, mv.add
            ));
            return ERROR_RET;
        }
        let mut interval: u32 = mv.interval;
        let mut p: u32 = 0;
        let cnt = mv.count as usize;
        debug_assert!(self.queue_pos + cnt <= self.queue.len());
        let q_ptr = unsafe { self.queue.as_ptr().add(self.queue_pos) };
        let lsc = self.last_step_clock as u32;
        let sc_max_err = self.max_error;
        let add_u32 = mv.add as i32 as u32;
        let mut prev_raw: u32 = 0;
        for i in 0..cnt {
            let (point, cur_raw) =
                unsafe { Self::minmax_rel(q_ptr, lsc, sc_max_err, i, prev_raw) };
            prev_raw = cur_raw;
            p = p.wrapping_add(interval);
            if p < (point.minp as u32) || p > (point.maxp as u32) {
                errorf_fmt(format_args!(
                    "stepcompress o={} i={} c={} a={}: Point {}: {} not in {}:{}",
                    self.oid,
                    mv.interval,
                    mv.count,
                    mv.add,
                    i + 1,
                    p,
                    point.minp,
                    point.maxp
                ));
                return ERROR_RET;
            }
            if interval >= 0x8000_0000 {
                errorf_fmt(format_args!(
                    "stepcompress o={} i={} c={} a={}: Point {}: interval overflow {}",
                    self.oid,
                    mv.interval,
                    mv.count,
                    mv.add,
                    i + 1,
                    interval
                ));
                return ERROR_RET;
            }
            interval = interval.wrapping_add(add_u32);
        }
        0
    }

    fn add_move(&mut self, first_clock: u64, mv: StepMove) {
        let count_u64 = mv.count as u64;
        let addfactor = ((count_u64 * count_u64.saturating_sub(1)) / 2) as i32;
        let ticks: u32 = ((mv.add as i32).wrapping_mul(addfactor) as u32)
            .wrapping_add(mv.interval.wrapping_mul((mv.count as u32).wrapping_sub(1)));
        let last_clock = first_clock.wrapping_add(ticks as u64);

        let msg: [u32; 5] = [
            self.queue_step_msgtag as u32,
            self.oid,
            mv.interval,
            mv.count as u32,
            mv.add as i32 as u32,
        ];
        let mut qm = encode_msg_u32s(&msg).unwrap_or_default();
        qm.min_clock = self.last_step_clock;
        qm.req_clock = self.last_step_clock;
        if mv.count == 1 && first_clock >= self.last_step_clock.wrapping_add(CLOCK_DIFF_MAX) {
            qm.req_clock = first_clock;
        }
        self.push_msg(qm);
        self.last_step_clock = last_clock;

        let step_count: i32 = if self.sdir != 0 {
            mv.count as i32
        } else {
            -(mv.count as i32)
        };
        let hs = HistorySteps {
            first_clock,
            last_clock,
            start_position: self.last_position,
            step_count,
            interval: mv.interval as i32,
            add: mv.add as i32,
        };
        self.last_position += step_count as i64;
        self.history.push_front(hs);
    }

    fn queue_flush(&mut self, move_clock: u64) -> i32 {
        if self.queue_pos >= self.queue_next {
            return 0;
        }
        while self.last_step_clock < move_clock {
            let mv = self.compress_bisect_add();
            let ret = self.check_line(mv);
            if ret != 0 {
                return ret;
            }

            let first_clock = self.last_step_clock.wrapping_add(mv.interval as u64);
            self.add_move(first_clock, mv);

            if self.queue_pos + (mv.count as usize) >= self.queue_next {
                self.queue_pos = 0;
                self.queue_next = 0;
                break;
            }
            self.queue_pos += mv.count as usize;
        }
        self.calc_last_step_print_time();
        0
    }

    fn flush_far(&mut self, abs_step_clock: u64) -> i32 {
        let mv = StepMove {
            interval: abs_step_clock.wrapping_sub(self.last_step_clock) as u32,
            count: 1,
            add: 0,
        };
        self.add_move(abs_step_clock, mv);
        self.calc_last_step_print_time();
        0
    }

    fn set_next_step_dir(&mut self, sdir: i32) -> i32 {
        if self.sdir == sdir {
            return 0;
        }
        let ret = self.queue_flush(u64::MAX);
        if ret != 0 {
            return ret;
        }
        self.sdir = sdir;
        let msg: [u32; 3] = [
            self.set_next_step_dir_msgtag as u32,
            self.oid,
            (sdir ^ self.invert_sdir) as u32,
        ];
        let mut qm = encode_msg_u32s(&msg).unwrap_or_default();
        qm.req_clock = self.last_step_clock;
        self.push_msg(qm);
        0
    }

    fn queue_append_extend(&mut self) -> i32 {
        if self.queue_next - self.queue_pos > 65535 + 2000 {
            let flush: u32 =
                self.queue[self.queue_next - 65535].wrapping_sub(self.last_step_clock as u32);
            let ret = self.queue_flush(self.last_step_clock.wrapping_add(flush as u64));
            if ret != 0 {
                return ret;
            }
        }

        if self.queue_next >= self.queue.len() {
            let in_use = self.queue_next - self.queue_pos;
            if self.queue_pos > 0 {
                self.queue.copy_within(self.queue_pos..self.queue_next, 0);
            } else {
                let mut alloc = if self.queue.is_empty() {
                    QUEUE_START_SIZE
                } else {
                    self.queue.len()
                };
                while in_use >= alloc {
                    alloc *= 2;
                }
                self.queue.resize(alloc, 0);
            }
            self.queue_pos = 0;
            self.queue_next = in_use;
        }

        self.queue[self.queue_next] = self.next_step_clock as u32;
        self.queue_next += 1;
        self.next_step_clock = 0;
        0
    }

    /// Upstream cherry-picked `queue_append_far` fix (`0001-upstream-cherrypicks.patch`):
    /// preserves `next_step_clock` across `queue_flush` and falls back to
    /// `queue_append_extend` so `queue` capacity is always checked.
    fn queue_append_far(&mut self) -> i32 {
        let step_clock = self.next_step_clock;
        let ret = self.queue_flush(step_clock - CLOCK_DIFF_MAX + 1);
        if ret != 0 {
            return ret;
        }
        if step_clock >= self.last_step_clock.wrapping_add(CLOCK_DIFF_MAX) {
            self.next_step_clock = 0;
            return self.flush_far(step_clock);
        }
        self.queue_append_extend()
    }

    #[cold]
    #[inline(never)]
    fn queue_append_slow(&mut self) -> i32 {
        if self.next_step_dir != self.sdir {
            let ret = self.set_next_step_dir(self.next_step_dir);
            if ret != 0 {
                return ret;
            }
        }
        if self.next_step_clock >= self.last_step_clock.wrapping_add(CLOCK_DIFF_MAX) {
            return self.queue_append_far();
        }
        if self.queue_next >= self.queue.len() {
            return self.queue_append_extend();
        }
        unsafe {
            *self.queue.get_unchecked_mut(self.queue_next) = self.next_step_clock as u32;
        }
        self.queue_next += 1;
        self.next_step_clock = 0;
        0
    }

    #[inline(always)]
    fn queue_append(&mut self) -> i32 {
        if self.next_step_dir == self.sdir
            && self.next_step_clock < self.last_step_clock.wrapping_add(CLOCK_DIFF_MAX)
            && self.queue_next < self.queue.len()
        {
            unsafe {
                *self.queue.get_unchecked_mut(self.queue_next) = self.next_step_clock as u32;
            }
            self.queue_next += 1;
            self.next_step_clock = 0;
            return 0;
        }
        self.queue_append_slow()
    }

    #[cold]
    #[inline(never)]
    fn f64_to_u64_cold(rel_sc: f64) -> u64 {
        rel_sc as u64
    }

    #[cold]
    #[inline(never)]
    fn check_sds_rollback(&mut self, sdir: i32, step_clock: u64) -> bool {
        let diff = (step_clock.wrapping_sub(self.next_step_clock) as i64) as f64;
        if diff < SDS_FILTER_TIME * self.mcu_freq {
            self.next_step_clock = 0;
            self.next_step_dir = sdir;
            true
        } else {
            false
        }
    }

    /// Schedule the next stepper pulse (applying the `SDS_FILTER_TIME = 750 us`
    /// rapid step+dir+step rollback filter).
    #[inline(always)]
    pub fn append(&mut self, sdir: i32, print_time: f64, step_time: f64) -> i32 {
        let sdir = if sdir != 0 { 1 } else { 0 };
        let offset = print_time - self.last_step_print_time;
        let rel_sc = (step_time + offset) * self.mcu_freq;
        // On 32-bit ARMv7 Cortex-A7, `rel_sc as u32` compiles to a single 1-cycle
        // VFP `vcvt.u32.f64` instruction instead of a 25-cycle `__aeabi_d2ulz` call
        // (and avoids spilling all caller-saved VFP registers inside `itersolve`).
        let rel_ticks = if rel_sc >= 0.0 && rel_sc < 4_294_967_296.0 {
            (rel_sc as u32) as u64
        } else {
            Self::f64_to_u64_cold(rel_sc)
        };
        let step_clock = self.last_step_clock.wrapping_add(rel_ticks);

        if self.next_step_clock != 0 {
            if sdir != self.next_step_dir && self.check_sds_rollback(sdir, step_clock) {
                return 0;
            }
            let ret = self.queue_append();
            if ret != 0 {
                return ret;
            }
        }

        self.next_step_clock = step_clock;
        self.next_step_dir = sdir;
        0
    }

    /// Commit any pending step so a subsequent direction reversal cannot roll it back.
    #[inline]
    pub fn commit(&mut self) -> i32 {
        if self.next_step_clock != 0 {
            return self.queue_append();
        }
        0
    }

    /// Flush queued steps up to `move_clock` into compressed MCU `queue_step` messages.
    pub fn flush(&mut self, move_clock: u64) -> i32 {
        if self.next_step_clock != 0 && move_clock >= self.next_step_clock {
            let ret = self.queue_append();
            if ret != 0 {
                return ret;
            }
        }
        self.queue_flush(move_clock)
    }

    /// Flush all pending steps and reset `last_step_clock` and direction state.
    pub fn reset(&mut self, last_step_clock: u64) -> i32 {
        let ret = self.flush(u64::MAX);
        if ret != 0 {
            return ret;
        }
        self.last_step_clock = last_step_clock;
        self.sdir = -1;
        self.calc_last_step_print_time();
        0
    }

    /// Flush all pending steps, update `last_position`, and record a history position marker.
    pub fn set_last_position(&mut self, clock: u64, last_position: i64) -> i32 {
        let ret = self.flush(u64::MAX);
        if ret != 0 {
            return ret;
        }
        self.last_position = last_position;
        self.history.push_front(HistorySteps {
            first_clock: clock,
            last_clock: clock,
            start_position: last_position,
            step_count: 0,
            interval: 0,
            add: 0,
        });
        0
    }

    /// Search move history to reconstruct the stepper step position at `clock`.
    pub fn find_past_position(&self, clock: u64) -> i64 {
        let mut last_position = self.last_position;
        for hs in &self.history {
            if clock < hs.first_clock {
                last_position = hs.start_position;
                continue;
            }
            if clock >= hs.last_clock {
                return hs.start_position + (hs.step_count as i64);
            }
            let interval: i32 = hs.interval;
            let add: i32 = hs.add;
            let ticks: i32 = (clock.wrapping_sub(hs.first_clock) as i32).wrapping_add(interval);
            let offset: i32 = if add == 0 {
                ticks / interval
            } else {
                let a = 0.5 * (add as f64);
                let b = (interval as f64) - 0.5 * (add as f64);
                let c = -(ticks as f64);
                ((libm_sqrt(b * b - 4.0 * a * c) - b) / (2.0 * a)) as i32
            };
            if hs.step_count < 0 {
                return hs.start_position - (offset as i64);
            }
            return hs.start_position + (offset as i64);
        }
        last_position
    }

    /// Copy up to `out.len()` history entries overlapping `(start_clock, end_clock)`
    /// (newest first, matching upstream `stepcompress_extract_old`).
    pub fn extract_old(
        &self,
        out: &mut [PullHistorySteps],
        start_clock: u64,
        end_clock: u64,
    ) -> i32 {
        let max = out.len();
        let mut res = 0usize;
        for hs in &self.history {
            if start_clock >= hs.last_clock || res >= max {
                break;
            }
            if end_clock <= hs.first_clock {
                continue;
            }
            out[res] = PullHistorySteps {
                first_clock: hs.first_clock,
                last_clock: hs.last_clock,
                start_position: hs.start_position,
                step_count: hs.step_count,
                interval: hs.interval,
                add: hs.add,
            };
            res += 1;
        }
        res as i32
    }
}

// ============================================================================
// CFFI exports (`defs_stepcompress` in `klippy/chelper/__init__.py`)
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn stepcompress_fill(
    sc: *mut StepCompress,
    oid: u32,
    max_error: u32,
    queue_step_msgtag: i32,
    set_next_step_dir_msgtag: i32,
) {
    if !sc.is_null() {
        (*sc).fill(oid, max_error, queue_step_msgtag, set_next_step_dir_msgtag);
    }
}

#[no_mangle]
pub unsafe extern "C" fn stepcompress_set_invert_sdir(sc: *mut StepCompress, invert_sdir: u32) {
    if !sc.is_null() {
        (*sc).set_invert_sdir(invert_sdir);
    }
}

#[no_mangle]
pub unsafe extern "C" fn stepcompress_reset(sc: *mut StepCompress, last_step_clock: u64) -> i32 {
    if sc.is_null() {
        return 0;
    }
    (*sc).reset(last_step_clock)
}

#[no_mangle]
pub unsafe extern "C" fn stepcompress_set_last_position(
    sc: *mut StepCompress,
    clock: u64,
    last_position: i64,
) -> i32 {
    if sc.is_null() {
        return 0;
    }
    (*sc).set_last_position(clock, last_position)
}

#[no_mangle]
pub unsafe extern "C" fn stepcompress_find_past_position(
    sc: *mut StepCompress,
    clock: u64,
) -> i64 {
    if sc.is_null() {
        return 0;
    }
    (*sc).find_past_position(clock)
}

#[no_mangle]
pub unsafe extern "C" fn stepcompress_extract_old(
    sc: *mut StepCompress,
    p: *mut PullHistorySteps,
    max: i32,
    start_clock: u64,
    end_clock: u64,
) -> i32 {
    if sc.is_null() || p.is_null() || max <= 0 {
        return 0;
    }
    let out = core::slice::from_raw_parts_mut(p, max as usize);
    (*sc).extract_old(out, start_clock, end_clock)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgblock::parse_int;

    const FREQ: f64 = 72_000_000.0;
    const TAG_QUEUE_STEP: i32 = 10;
    const TAG_SET_DIR: i32 = 11;

    fn decode_raw_qm(qm: &QueueMessage) -> Vec<i32> {
        let slice = &qm.msg[..qm.len as usize];
        let mut pos = 0usize;
        let mut out = Vec::new();
        while pos < slice.len() {
            out.push(parse_int(slice, &mut pos).unwrap() as i32);
        }
        out
    }

    #[test]
    fn test_constant_velocity_compression_and_past_position() {
        let mut sc = StepCompress::new();
        unsafe {
            stepcompress_fill(&mut sc, 3, 1800, TAG_QUEUE_STEP, TAG_SET_DIR);
            sc.set_time(0.0, FREQ);
            assert_eq!(stepcompress_reset(&mut sc, 1_000_000), 0);
            assert_eq!(stepcompress_set_last_position(&mut sc, 1_000_000, 100), 0);
        }

        // 500 steps spaced every 100 us (7200 ticks at 72 MHz) starting at 1_007_200.
        let base_time = 1_000_000.0 / FREQ;
        for i in 1..=500 {
            let ret = sc.append(1, base_time, (i as f64) * 0.000_100);
            assert_eq!(ret, 0);
        }
        assert_eq!(sc.flush(u64::MAX), 0);

        let msgs = sc.msg_queue_mut();
        // Expect 1 `set_next_step_dir` + 1 `queue_step(count=500, interval=7200, add=0)`!
        assert_eq!(msgs.len(), 2);
        assert_eq!(decode_raw_qm(&msgs[0]), alloc::vec![TAG_SET_DIR, 3, 1]);
        assert_eq!(msgs[0].min_clock, 0);
        assert_eq!(msgs[0].req_clock, 1_000_000);

        assert_eq!(
            decode_raw_qm(&msgs[1]),
            alloc::vec![TAG_QUEUE_STEP, 3, 7200, 500, 0]
        );
        assert_eq!(msgs[1].min_clock, 1_000_000);
        assert_eq!(msgs[1].req_clock, 1_000_000);

        // Verify exact past position lookup across the move.
        assert_eq!(sc.find_past_position(999_999), 100);
        assert_eq!(sc.find_past_position(1_000_000), 100);
        assert_eq!(sc.find_past_position(1_007_199), 100);
        assert_eq!(sc.find_past_position(1_007_200), 101); // 1st step fired!
        assert_eq!(sc.find_past_position(1_000_000 + 7200 * 250), 350);
        assert_eq!(sc.find_past_position(1_000_000 + 7200 * 500), 600);
        assert_eq!(sc.find_past_position(1_000_000 + 7200 * 500 + 9999), 600);
    }

    #[test]
    fn test_quadratic_acceleration_compression_and_past_position() {
        let mut sc = StepCompress::new();
        sc.fill(1, 1800, TAG_QUEUE_STEP, TAG_SET_DIR);
        sc.set_time(0.0, FREQ);
        assert_eq!(sc.reset(10_000), 0);
        assert_eq!(sc.set_last_position(10_000, 5000), 0);

        // Exact quadratic decelerating/accelerating pulse train in reverse direction (sdir=0):
        // interval_0 = 20_000, add = -120, 60 steps.
        let mut clock = 10_000u64;
        let mut interval = 20_000i64;
        let mut exact_clocks = Vec::new();
        for _ in 0..60 {
            clock += interval as u64;
            exact_clocks.push(clock);
            let step_t = (clock as f64) / FREQ;
            assert_eq!(sc.append(0, 0.0, step_t), 0);
            interval -= 120;
        }
        assert_eq!(sc.flush(u64::MAX), 0);

        // Position should decrease from 5000 to 4940.
        assert_eq!(sc.find_past_position(10_000), 5000);
        assert_eq!(sc.find_past_position(clock), 4940);
        // Mid-sequence quadratic inverse lookup:
        let mid_pos = sc.find_past_position(exact_clocks[29]);
        assert!((mid_pos - 4970).abs() <= 1, "mid_pos={mid_pos}");

        // Extract history via CFFI `stepcompress_extract_old`.
        let mut pulled = [PullHistorySteps::default(); 8];
        let n = unsafe {
            stepcompress_extract_old(&mut sc, pulled.as_mut_ptr(), 8, 10_001, u64::MAX)
        };
        assert!(n >= 1);
        let total_steps: i32 = pulled[..n as usize].iter().map(|h| h.step_count).sum();
        assert_eq!(total_steps, -60);
    }

    #[test]
    fn test_sds_filter_rollback_vs_commit_and_invert_sdir() {
        let mut sc = StepCompress::new();
        sc.fill(2, 1800, TAG_QUEUE_STEP, TAG_SET_DIR);
        sc.set_invert_sdir(1);
        sc.set_time(0.0, FREQ);
        assert_eq!(sc.reset(100_000), 0);

        let t0 = 100_000.0 / FREQ;
        // Forward step at +1000 us, followed by reverse step 200 us later (< 750 us SDS_FILTER_TIME):
        // Both steps cancel out via rollback (the pending forward step is dropped, and the
        // reverse step is NOT queued either — `next_step_clock` resets to 0 with `next_step_dir = 0`).
        assert_eq!(sc.append(1, t0, 0.001_000), 0);
        assert_eq!(sc.get_step_dir(), 1);
        assert_eq!(sc.append(0, t0, 0.001_200), 0);
        assert_eq!(sc.get_step_dir(), 0);
        assert_eq!(sc.flush(u64::MAX), 0);
        assert_eq!(sc.msg_queue_mut().len(), 0);

        // Now repeat WITH `commit()` after the forward step: must NOT roll back!
        assert_eq!(sc.append(1, t0, 0.002_000), 0);
        assert_eq!(sc.commit(), 0);
        assert_eq!(sc.append(0, t0, 0.002_200), 0);
        assert_eq!(sc.flush(u64::MAX), 0);

        // Expect: set_dir(1^1=0), queue_step(1), set_dir(0^1=1), queue_step(1)
        let msgs: Vec<Vec<i32>> = sc.msg_queue_mut().iter().map(decode_raw_qm).collect();
        assert_eq!(msgs.len(), 4);
        assert_eq!(msgs[0], alloc::vec![TAG_SET_DIR, 2, 0]);
        assert_eq!(msgs[1][0], TAG_QUEUE_STEP);
        assert_eq!(msgs[1][3], 1);
        assert_eq!(msgs[2], alloc::vec![TAG_SET_DIR, 2, 1]);
        assert_eq!(msgs[3][0], TAG_QUEUE_STEP);
        assert_eq!(msgs[3][3], 1);
    }

    #[test]
    fn test_queue_append_far_both_flush_far_and_extend_fallback() {
        let mut sc = StepCompress::new();
        sc.fill(7, 1800, TAG_QUEUE_STEP, TAG_SET_DIR);
        sc.set_time(0.0, FREQ);
        assert_eq!(sc.reset(1_000), 0);

        // Case 1: True >15s idle gap (`> CLOCK_DIFF_MAX` = 805_306_368 ticks ~= 11.18s at 72 MHz)
        // triggers `flush_far` where `req_clock == first_clock` and `min_clock == old last_step_clock`.
        assert_eq!(sc.append(1, 0.0, 15.0), 0);
        assert_eq!(sc.flush(u64::MAX), 0);
        {
            let msgs = sc.msg_queue_mut();
            assert_eq!(msgs.len(), 2); // set_dir + far single queue_step
            let far_qm = &msgs[1];
            assert_eq!(far_qm.min_clock, 1_000);
            let expected_clock = (15.0 * FREQ + 0.5) as u64;
            assert_eq!(far_qm.req_clock, expected_clock);
            msgs.clear();
        }

        // Case 2: Upstream `0001-upstream-cherrypicks.patch` scenario!
        // Fill queue to exact capacity (`QUEUE_START_SIZE = 1024`) with buffered steps spanning
        // 0.5 * CLOCK_DIFF_MAX, then append a step at `last_step_clock + CLOCK_DIFF_MAX + 10_000`.
        // `queue_flush` advances `last_step_clock` so the new step is now WITHIN `CLOCK_DIFF_MAX`,
        // exercising the `queue_append_extend` fallback path in `queue_append_far`!
        let start_clock = sc.last_step_clock;
        let step_dt = 0.006; // 432,000 ticks per step; 1024 steps = 442,368,000 ticks (~0.55 * CLOCK_DIFF_MAX)
        let start_time = (start_clock as f64) / FREQ;
        for i in 1..=1025 {
            assert_eq!(sc.append(1, start_time, (i as f64) * step_dt), 0);
        }
        // Next step is > CLOCK_DIFF_MAX ahead of un-flushed `start_clock`, but < CLOCK_DIFF_MAX
        // ahead of step 1025 once `queue_flush` runs inside `queue_append_far`!
        let far_but_bridged = ((CLOCK_DIFF_MAX as f64) + 50_000_000.0) / FREQ;
        assert_eq!(sc.append(1, start_time, far_but_bridged), 0);
        assert_eq!(sc.flush(u64::MAX), 0);
        assert_eq!(sc.find_past_position(u64::MAX), 1 + 1025 + 1);
    }

    #[test]
    fn test_large_batch_over_64k_steps_and_history_expire() {
        let mut sc = StepCompress::new();
        sc.fill(4, 500, TAG_QUEUE_STEP, TAG_SET_DIR);
        sc.set_time(0.0, FREQ);
        assert_eq!(sc.reset(0), 0);

        // Push 70,000 steps (> 65535 + 2000 threshold in `queue_append_extend`).
        for i in 1..=70_000 {
            assert_eq!(sc.append(1, 0.0, (i as f64) * 0.000_050), 0);
        }
        assert_eq!(sc.flush(u64::MAX), 0);
        assert_eq!(sc.find_past_position(u64::MAX), 70_000);

        // Expire all history and confirm zero retained items (while keeping VecDeque capacity!).
        let cap_before = sc.history.capacity();
        sc.history_expire(u64::MAX);
        assert!(sc.history.is_empty());
        assert_eq!(sc.history.capacity(), cap_before);
    }

    #[test]
    fn test_check_line_errors_and_find_past_position_accel_decel_reverse() {
        let mut sc = StepCompress::new();
        sc.fill(9, 200, TAG_QUEUE_STEP, TAG_SET_DIR);
        sc.set_time(0.0, FREQ);
        assert_eq!(sc.reset(10_000), 0);

        // Exercise `check_line` error guards directly
        assert_eq!(
            sc.check_line(StepMove {
                interval: 1000,
                count: 0,
                add: 0
            }),
            ERROR_RET
        );
        assert_eq!(
            sc.check_line(StepMove {
                interval: 0x8000_0000,
                count: 1,
                add: 0
            }),
            ERROR_RET
        );

        // Generate an accelerating (+dir) sequence followed by a decelerating (-dir) sequence
        // and verify `find_past_position` matches exact step count at every clock along the way!
        let mut exact_clocks: alloc::vec::Vec<(u64, i64)> = alloc::vec::Vec::new();
        let mut cur_t = 10_000.0 / FREQ;
        let mut pos = 0i64;
        // 40 accelerating forward steps (interval shrinking from 500 us down to 110 us)
        for i in 0..40 {
            let dt = 0.000_500 - (i as f64) * 0.000_010;
            cur_t += dt;
            assert_eq!(sc.append(1, 0.0, cur_t), 0);
            pos += 1;
            exact_clocks.push(((cur_t * FREQ + 0.5) as u64, pos));
        }
        // 40 decelerating reverse steps (interval growing from 150 us up to 540 us)
        for i in 0..40 {
            let dt = 0.000_150 + (i as f64) * 0.000_010;
            cur_t += dt;
            assert_eq!(sc.append(0, 0.0, cur_t), 0);
            pos -= 1;
            exact_clocks.push(((cur_t * FREQ + 0.5) as u64, pos));
        }
        assert_eq!(sc.flush(u64::MAX), 0);

        // Before first step -> position 0
        assert_eq!(sc.find_past_position(10_000), 0);
        // After all steps -> final position 0 (40 - 40)
        assert_eq!(sc.find_past_position(u64::MAX), 0);
        // Every interior step clock lands within +-1 step of the uncompressed ideal time (due to max_error)
        for &(clk, expected_pos) in &exact_clocks {
            let got = sc.find_past_position(clk);
            assert!(
                (got - expected_pos).abs() <= 1,
                "find_past_position({clk}) = {got}, expected {expected_pos}"
            );
        }
    }
}
