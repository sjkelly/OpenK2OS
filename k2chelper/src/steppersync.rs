//! Stepper step transmit synchronization with `CPU1` single-core inline step
//! generation (pure-Rust `#![no_std]` replacement for Klipper `chelper/steppersync.c`).
//!
//! ### `CPU1` Single-Core Inline Optimization
//! On K2-OpenKlipper OS, `klippy.py` is pinned to isolated `CPU1` (`taskset 0x2`).
//! Upstream `steppersync.c` spawns one worker `pthread` per stepper (`stepper_x`,
//! `stepper_y`, `stepper_z`, `stepper_z1`, `extruder`), causing 10 mutex/condvar
//! futex operations and kernel context switches on the same single core every
//! 50 ms flush. Here we execute `se_generate_steps` sequentially inline on the
//! calling thread (`CPU1`) with zero worker threads and zero mutex/condvar overhead,
//! while preserving exact `trapq_check_sentinels` ordering, binary min-heap
//! `move_clocks` scheduling, and `req_clock` merge ordering across `SyncEmitter`s.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::cell::UnsafeCell;
use core::ffi::c_char;

use crate::itersolve::{itersolve_generate_steps, itersolve_get_trapq};
use crate::kinematics::StepperKinematics;
use crate::msgblock::{
    clock_fill, clock_from_time, encode_msg_u32s, ClockEstimate, QueueMessage, MAX_CLOCK,
};
use crate::pyhelper::errorf_fmt;
use crate::serialqueue::{
    serialqueue_alloc_commandqueue, serialqueue_free_commandqueue, serialqueue_send_batch,
    CommandQueue, SerialQueue,
};
use crate::stepcompress::StepCompress;
use crate::trapq::trapq_check_sentinels;

/// Per-stepper (or synchronized MCU command emitter) step generator and message queue.
pub struct SyncEmitter {
    msg_queue: UnsafeCell<VecDeque<QueueMessage>>,
    sc: *mut StepCompress,
    sk: *mut StepperKinematics,
    name: [u8; 16],
}

impl SyncEmitter {
    fn name_str(&self) -> &str {
        let end = self
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.name.len());
        core::str::from_utf8(&self.name[..end]).unwrap_or("")
    }
}

/// Per-MCU move-queue scheduler and `SyncEmitter` merger.
pub struct StepperSync {
    sq: *mut SerialQueue,
    cq: *mut CommandQueue,
    se_list: Vec<*mut SyncEmitter>,
    ce: ClockEstimate,
    move_clocks: Vec<u64>,
    batch_msgs: VecDeque<QueueMessage>,
}

impl StepperSync {
    fn new() -> Self {
        Self {
            sq: core::ptr::null_mut(),
            cq: core::ptr::null_mut(),
            se_list: Vec::with_capacity(8),
            ce: ClockEstimate::default(),
            move_clocks: Vec::new(),
            batch_msgs: VecDeque::with_capacity(128),
        }
    }

    /// Binary min-heap root replacement tracking when the next MCU move slot frees up
    /// (bit-identical to upstream `heap_replace`).
    #[inline]
    fn heap_replace(&mut self, req_clock: u64) {
        let nmc = self.move_clocks.len();
        if nmc == 0 {
            return;
        }
        let mc = self.move_clocks.as_mut_slice();
        let mut pos = 0usize;
        loop {
            let child1_pos = 2 * pos + 1;
            let child2_pos = 2 * pos + 2;
            let child2_clock = if child2_pos < nmc {
                mc[child2_pos]
            } else {
                u64::MAX
            };
            let child1_clock = if child1_pos < nmc {
                mc[child1_pos]
            } else {
                u64::MAX
            };
            if req_clock <= child1_clock && req_clock <= child2_clock {
                mc[pos] = req_clock;
                break;
            }
            if child1_clock < child2_clock {
                mc[pos] = child1_clock;
                pos = child1_pos;
            } else {
                mc[pos] = child2_clock;
                pos = child2_pos;
            }
        }
    }

    /// Merge pending `SyncEmitter` messages ordered by lowest `req_clock`
    /// (ties broken by `se_list` registration order) up to `move_clock` and
    /// transmit as a single batch.
    unsafe fn flush(&mut self, move_clock: u64) {
        self.batch_msgs.clear();
        loop {
            let mut req_clock: u64 = MAX_CLOCK;
            let mut best_se: *mut SyncEmitter = core::ptr::null_mut();
            let mut best_min_clock: u64 = 0;

            for &se_ptr in &self.se_list {
                let mq = &*(*se_ptr).msg_queue.get();
                if let Some(front) = mq.front() {
                    if front.req_clock < req_clock {
                        req_clock = front.req_clock;
                        best_min_clock = front.min_clock;
                        best_se = se_ptr;
                    }
                }
            }

            if best_se.is_null() || (best_min_clock != 0 && req_clock > move_clock) {
                break;
            }

            let mq = &mut *(*best_se).msg_queue.get();
            let mut qm = match mq.pop_front() {
                Some(m) => m,
                None => break,
            };

            let next_avail = self.move_clocks.first().copied().unwrap_or(0);
            if qm.min_clock != 0 {
                self.heap_replace(qm.min_clock);
            }
            qm.min_clock = next_avail;
            self.batch_msgs.push_back(qm);
        }

        if !self.batch_msgs.is_empty() {
            if !self.sq.is_null() && !self.cq.is_null() {
                serialqueue_send_batch(self.sq, self.cq, &mut self.batch_msgs);
            }
            self.batch_msgs.clear();
        }
    }
}

/// Top-level coordinator managing all `StepperSync` MCU queues.
pub struct StepperSyncMgr {
    ss_list: Vec<*mut StepperSync>,
}

unsafe fn syncemitter_alloc(name: *const c_char, alloc_stepcompress: i32) -> *mut SyncEmitter {
    let mut name_buf = [0u8; 16];
    if !name.is_null() {
        let mut i = 0usize;
        while i < 15 {
            let b = *(name.add(i) as *const u8);
            if b == 0 {
                break;
            }
            name_buf[i] = b;
            i += 1;
        }
    }

    // Pin `SyncEmitter` on the heap first so `msg_queue`'s address is permanently stable.
    let se_ptr = Box::into_raw(Box::new(SyncEmitter {
        msg_queue: UnsafeCell::new(VecDeque::with_capacity(64)),
        sc: core::ptr::null_mut(),
        sk: core::ptr::null_mut(),
        name: name_buf,
    }));

    if alloc_stepcompress != 0 {
        let mq_ptr = (*se_ptr).msg_queue.get();
        let sc_ptr = Box::into_raw(Box::new(StepCompress::new_with_queue(mq_ptr)));
        (*se_ptr).sc = sc_ptr;
    }

    se_ptr
}

unsafe fn syncemitter_free(se_ptr: *mut SyncEmitter) {
    if se_ptr.is_null() {
        return;
    }
    let sc_ptr = (*se_ptr).sc;
    if !sc_ptr.is_null() {
        // Drop `StepCompress` before `SyncEmitter` so `ext_msg_queue` never dangles.
        drop(Box::from_raw(sc_ptr));
    }
    drop(Box::from_raw(se_ptr));
}

#[inline]
unsafe fn se_generate_steps_inline(
    se_ptr: *mut SyncEmitter,
    gen_steps_time: f64,
    flush_clock: u64,
    clear_history_clock: u64,
) -> i32 {
    let sc_ptr = (*se_ptr).sc;
    let sk_ptr = (*se_ptr).sk;
    if sc_ptr.is_null() || sk_ptr.is_null() {
        return 0;
    }
    let sc = &mut *sc_ptr;
    let mut ret = itersolve_generate_steps(sk_ptr, sc, gen_steps_time);
    if ret == 0 {
        ret = sc.flush(flush_clock);
    }
    if ret == 0 {
        sc.history_expire(clear_history_clock);
    }
    if ret != 0 {
        errorf_fmt(format_args!(
            "Error in syncemitter '{}' step generation",
            (*se_ptr).name_str()
        ));
    }
    ret
}

// ============================================================================
// CFFI exports (`defs_steppersync` in `klippy/chelper/__init__.py`)
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn syncemitter_get_stepcompress(se: *mut SyncEmitter) -> *mut StepCompress {
    if se.is_null() {
        return core::ptr::null_mut();
    }
    (*se).sc
}

#[no_mangle]
pub unsafe extern "C" fn syncemitter_set_stepper_kinematics(
    se: *mut SyncEmitter,
    sk: *mut StepperKinematics,
) {
    if !se.is_null() {
        (*se).sk = sk;
    }
}

#[no_mangle]
pub unsafe extern "C" fn syncemitter_get_stepper_kinematics(
    se: *mut SyncEmitter,
) -> *mut StepperKinematics {
    if se.is_null() {
        return core::ptr::null_mut();
    }
    (*se).sk
}

#[no_mangle]
pub unsafe extern "C" fn syncemitter_queue_msg(
    se: *mut SyncEmitter,
    req_clock: u64,
    data: *const u32,
    len: i32,
) {
    if se.is_null() {
        return;
    }
    let slice = if len <= 0 || data.is_null() {
        &[]
    } else {
        core::slice::from_raw_parts(data, len as usize)
    };
    let mut qm = encode_msg_u32s(slice).unwrap_or_default();
    qm.min_clock = req_clock;
    qm.req_clock = req_clock;
    (*(*se).msg_queue.get()).push_back(qm);
}

#[no_mangle]
pub unsafe extern "C" fn steppersync_alloc_syncemitter(
    ss: *mut StepperSync,
    name: *const c_char,
    alloc_stepcompress: i32,
) -> *mut SyncEmitter {
    if ss.is_null() {
        return core::ptr::null_mut();
    }
    let se_ptr = syncemitter_alloc(name, alloc_stepcompress);
    if !se_ptr.is_null() {
        (*ss).se_list.push(se_ptr);
    }
    se_ptr
}

#[no_mangle]
pub unsafe extern "C" fn steppersync_setup_movequeue(
    ss: *mut StepperSync,
    sq: *mut SerialQueue,
    move_num: i32,
) {
    if ss.is_null() {
        return;
    }
    let ss_ref = &mut *ss;
    if !ss_ref.cq.is_null() {
        serialqueue_free_commandqueue(ss_ref.cq);
    }
    ss_ref.sq = sq;
    ss_ref.cq = serialqueue_alloc_commandqueue();

    let n = if move_num > 0 { move_num as usize } else { 0 };
    ss_ref.move_clocks.clear();
    ss_ref.move_clocks.resize(n, 0u64);
}

#[no_mangle]
pub unsafe extern "C" fn steppersync_get_command_queue(
    ss: *mut StepperSync,
) -> *mut CommandQueue {
    if ss.is_null() {
        core::ptr::null_mut()
    } else {
        (*ss).cq
    }
}

#[no_mangle]
pub unsafe extern "C" fn steppersync_set_time(
    ss: *mut StepperSync,
    time_offset: f64,
    mcu_freq: f64,
) {
    if ss.is_null() {
        return;
    }
    let ss_ref = &mut *ss;
    clock_fill(&mut ss_ref.ce, mcu_freq, time_offset, 0);
    for &se_ptr in &ss_ref.se_list {
        let sc_ptr = (*se_ptr).sc;
        if !sc_ptr.is_null() {
            (*sc_ptr).set_time(time_offset, mcu_freq);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn steppersyncmgr_alloc() -> *mut StepperSyncMgr {
    Box::into_raw(Box::new(StepperSyncMgr {
        ss_list: Vec::with_capacity(4),
    }))
}

#[no_mangle]
pub unsafe extern "C" fn steppersyncmgr_free(ssm: *mut StepperSyncMgr) {
    if ssm.is_null() {
        return;
    }
    let ssm_box = Box::from_raw(ssm);
    for ss_ptr in ssm_box.ss_list {
        let ss_box = Box::from_raw(ss_ptr);
        if !ss_box.cq.is_null() {
            serialqueue_free_commandqueue(ss_box.cq);
        }
        for se_ptr in ss_box.se_list {
            syncemitter_free(se_ptr);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn steppersyncmgr_alloc_steppersync(
    ssm: *mut StepperSyncMgr,
) -> *mut StepperSync {
    if ssm.is_null() {
        return core::ptr::null_mut();
    }
    let ss_ptr = Box::into_raw(Box::new(StepperSync::new()));
    (*ssm).ss_list.push(ss_ptr);
    ss_ptr
}

#[no_mangle]
pub unsafe extern "C" fn steppersyncmgr_gen_steps(
    ssm: *mut StepperSyncMgr,
    flush_time: f64,
    gen_steps_time: f64,
    clear_history_time: f64,
) -> *mut SyncEmitter {
    if ssm.is_null() {
        return core::ptr::null_mut();
    }
    let ssm_ref = &*ssm;

    // 1. Prepare all active `TrapQ` sentinels before generating steps.
    for &ss_ptr in &ssm_ref.ss_list {
        let ss_ref = &*ss_ptr;
        for &se_ptr in &ss_ref.se_list {
            if (*se_ptr).sc.is_null() || (*se_ptr).sk.is_null() {
                continue;
            }
            let tq = itersolve_get_trapq((*se_ptr).sk);
            if !tq.is_null() {
                trapq_check_sentinels(tq);
            }
        }
    }

    // 2. Execute `se_generate_steps` inline on `CPU1` and flush per-MCU queues.
    let mut failed_se: *mut SyncEmitter = core::ptr::null_mut();
    for &ss_ptr in &ssm_ref.ss_list {
        let ss_ref = &mut *ss_ptr;
        let flush_clock = clock_from_time(&ss_ref.ce, flush_time);
        let clear_clock = clock_from_time(&ss_ref.ce, clear_history_time);

        for &se_ptr in &ss_ref.se_list {
            let ret = se_generate_steps_inline(se_ptr, gen_steps_time, flush_clock, clear_clock);
            if ret != 0 {
                failed_se = se_ptr;
            }
        }

        if !failed_se.is_null() {
            continue;
        }
        ss_ref.flush(flush_clock);
    }

    failed_se
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::itersolve::{itersolve_set_position, itersolve_set_trapq};
    use crate::kinematics::cartesian_stepper_alloc;
    use crate::msgblock::{msgblock_check_slice, parse_int, MESSAGE_HEADER_SIZE, MESSAGE_TRAILER_SIZE};
    use crate::serialqueue::{
        serialqueue_alloc, serialqueue_exit, serialqueue_free, serialqueue_get_stats,
        serialqueue_set_clock_est, SQT_DEBUGFILE,
    };
    use crate::stepcompress::{stepcompress_fill, stepcompress_reset};
    use crate::sys::{close, free_ptr, pipe, read};
    use crate::trapq::{trapq_alloc, trapq_append, trapq_free};

    const FREQ: f64 = 1_000_000.0;
    const TAG_QUEUE_STEP: i32 = 20;
    const TAG_SET_DIR: i32 = 21;
    const TAG_CUSTOM: u32 = 99;

    fn decode_frames_words(raw: &[u8]) -> Vec<i32> {
        let mut need_sync = 0u8;
        let mut off = 0usize;
        let mut words = Vec::new();
        while off < raw.len() {
            let n = msgblock_check_slice(&mut need_sync, &raw[off..]);
            assert!(n > 0, "invalid wire frame at offset {off}: {n}");
            let frame = &raw[off..off + n as usize];
            let payload = &frame[MESSAGE_HEADER_SIZE..frame.len() - MESSAGE_TRAILER_SIZE];
            let mut pos = 0usize;
            while pos < payload.len() {
                words.push(parse_int(payload, &mut pos).unwrap() as i32);
            }
            off += n as usize;
        }
        words
    }

    #[test]
    fn test_e2e_inline_gen_steps_merge_order_and_min_heap_move_clocks() {
        unsafe {
            let mut fds = [0i32; 2];
            assert_eq!(pipe(fds.as_mut_ptr()), 0);

            let sq = serialqueue_alloc(
                fds[1],
                SQT_DEBUGFILE as c_char,
                0,
                b"test_dbg\0".as_ptr() as *const c_char,
            );
            assert!(!sq.is_null());
            serialqueue_set_clock_est(sq, 1e12, 0.0, 0);

            let ssm = steppersyncmgr_alloc();
            let ss = steppersyncmgr_alloc_steppersync(ssm);
            assert!(steppersync_get_command_queue(core::ptr::null_mut()).is_null());
            assert!(steppersync_get_command_queue(ss).is_null());
            steppersync_setup_movequeue(ss, sq, 3);
            assert!(!steppersync_get_command_queue(ss).is_null());

            let se_x =
                steppersync_alloc_syncemitter(ss, b"stepper_x\0".as_ptr() as *const c_char, 1);
            let se_y =
                steppersync_alloc_syncemitter(ss, b"stepper_y\0".as_ptr() as *const c_char, 1);
            let se_pwm =
                steppersync_alloc_syncemitter(ss, b"pwm_sync\0".as_ptr() as *const c_char, 0);
            assert!(syncemitter_get_stepcompress(se_pwm).is_null());

            steppersync_set_time(ss, 0.0, FREQ);

            let sc_x = syncemitter_get_stepcompress(se_x);
            let sc_y = syncemitter_get_stepcompress(se_y);
            stepcompress_fill(sc_x, 1, 25, TAG_QUEUE_STEP, TAG_SET_DIR);
            stepcompress_fill(sc_y, 2, 25, TAG_QUEUE_STEP, TAG_SET_DIR);
            assert_eq!(stepcompress_reset(sc_x, 0), 0);
            assert_eq!(stepcompress_reset(sc_y, 0), 0);

            let tq = trapq_alloc();
            let sk_x = cartesian_stepper_alloc(b'x' as c_char);
            let sk_y = cartesian_stepper_alloc(b'y' as c_char);
            itersolve_set_trapq(sk_x, tq, 0.01);
            itersolve_set_trapq(sk_y, tq, 0.01);
            itersolve_set_position(sk_x, 0.0, 0.0, 0.0);
            itersolve_set_position(sk_y, 0.0, 0.0, 0.0);
            syncemitter_set_stepper_kinematics(se_x, sk_x);
            syncemitter_set_stepper_kinematics(se_y, sk_y);
            assert_eq!(syncemitter_get_stepper_kinematics(se_x), sk_x);

            // Diagonal move starting at t = 0.010s over 0.020s at 10 mm/s (0.2 mm -> ~20 steps/axis).
            let r = core::f64::consts::FRAC_1_SQRT_2;
            trapq_append(tq, 0.010, 0.0, 0.020, 0.0, 0.0, 0.0, 0.0, r, r, 0.0, 10.0, 10.0, 0.0);

            let cmd1 = [TAG_CUSTOM, 15_000];
            let cmd2 = [TAG_CUSTOM, 90_000];
            syncemitter_queue_msg(se_pwm, 15_000, cmd1.as_ptr(), cmd1.len() as i32);
            syncemitter_queue_msg(se_pwm, 90_000, cmd2.as_ptr(), cmd2.len() as i32);

            // First flush up to 0.040s (40_000 ticks): cmd2 at 90_000 stays buffered!
            let failed = steppersyncmgr_gen_steps(ssm, 0.040, 0.040, 0.0);
            assert!(failed.is_null());

            // Second flush up to 0.100s (100_000 ticks): cmd2 flushes!
            let failed2 = steppersyncmgr_gen_steps(ssm, 0.100, 0.100, 0.010);
            assert!(failed2.is_null());

            let mut stats_buf = [0u8; 256];
            for _ in 0..100 {
                serialqueue_get_stats(sq, stats_buf.as_mut_ptr() as *mut c_char, 256);
                let s = core::ffi::CStr::from_ptr(stats_buf.as_ptr() as *const c_char)
                    .to_str()
                    .unwrap();
                if s.contains("ready_bytes=0 upcoming_bytes=0") && !s.starts_with("bytes_write=0 ")
                {
                    break;
                }
                std::thread::sleep(std::time::Duration::from_millis(2));
            }

            serialqueue_exit(sq);
            steppersyncmgr_free(ssm);
            serialqueue_free(sq);
            close(fds[1]);

            let mut raw = Vec::new();
            let mut buf = [0u8; 4096];
            loop {
                let n = read(fds[0], buf.as_mut_ptr(), buf.len());
                if n <= 0 {
                    break;
                }
                raw.extend_from_slice(&buf[..n as usize]);
            }
            close(fds[0]);
            free_ptr(sk_x as *mut u8);
            free_ptr(sk_y as *mut u8);
            trapq_free(tq);

            assert!(!raw.is_empty());
            let words = decode_frames_words(&raw);
            assert!(words.contains(&TAG_SET_DIR));
            assert!(words.contains(&TAG_QUEUE_STEP));
            assert!(words.contains(&(TAG_CUSTOM as i32)));
            assert!(words.contains(&90_000));
        }
    }
}
