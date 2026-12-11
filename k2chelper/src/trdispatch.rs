//! Multi-MCU homing/probing trigger synchronization (`trdispatch.c` port).
//!
//! CRITICAL CFFI CONTRACT: In Klipper `mcu.py`, BOTH `trdispatch_alloc()` and
//! `trdispatch_mcu_alloc(...)` are GC-finalized directly via `ffi_lib.free`
//! (`libc::free`). Both structs are therefore flat `#[repr(C)]` allocations via
//! `sys::calloc_one::<T>()` with ZERO secondary `Vec`/`Box` heap allocations.

use core::ptr;
use core::slice;

use crate::msgblock::{
    clock_from_clock32, clock_from_time, clock_to_time, encode_msg_u32s, ClockEstimate,
    MESSAGE_HEADER_SIZE, MESSAGE_MIN, MESSAGE_TRAILER_SIZE,
};
use crate::pollreactor::PR_NEVER;
use crate::pyhelper::report_errno;
use crate::serialqueue::{
    serialqueue_add_fastreader, serialqueue_get_clock_est, serialqueue_rm_fastreader,
    serialqueue_send_one, CommandQueue, FastReader, SerialQueue,
};
use crate::sys::{self, PthreadMutex};

#[repr(C)]
pub struct TrDispatch {
    tdm_head: *mut TrDispatchMcu,
    lock: PthreadMutex,
    is_active: u32,
    can_trigger: u32,
    dispatch_reason: u32,
}

#[repr(C)]
pub struct TrDispatchMcu {
    /// Embedded inline at offset 0 so `fr as *mut TrDispatchMcu` recovers `Self`
    /// without heap indirection.
    fr: FastReader,
    td: *mut TrDispatch,
    next: *mut TrDispatchMcu,
    sq: *mut SerialQueue,
    cq: *mut CommandQueue,
    trsync_oid: u32,
    set_timeout_msgtag: u32,
    trigger_msgtag: u32,

    // Fields below are protected by `(*td).lock`
    last_status_clock: u64,
    expire_clock: u64,
    expire_ticks: u64,
    min_extend_ticks: u64,
    ce: ClockEstimate,
}

#[inline]
fn decode_vlq_fields(msg: &[u8], out: &mut [u32]) -> i32 {
    if msg.len() < MESSAGE_MIN {
        return -1;
    }
    let mut pos = MESSAGE_HEADER_SIZE;
    let end = msg.len() - MESSAGE_TRAILER_SIZE;
    for slot in out.iter_mut() {
        if pos >= end {
            return -1;
        }
        let mut c = msg[pos];
        pos += 1;
        let mut v = (c & 0x7f) as u32;
        if (c & 0x60) == 0x60 {
            v |= (-0x20i32) as u32;
        }
        while (c & 0x80) != 0 {
            if pos >= end {
                return -1;
            }
            c = msg[pos];
            pos += 1;
            v = (v << 7) | ((c & 0x7f) as u32);
        }
        *slot = v;
    }
    if pos != end {
        -1
    } else {
        0
    }
}

#[inline]
unsafe fn send_trsync_trigger(tdm: *mut TrDispatchMcu) {
    let td = (*tdm).td;
    let msg = [
        (*tdm).trigger_msgtag,
        (*tdm).trsync_oid,
        (*td).dispatch_reason,
    ];
    if let Some(qm) = encode_msg_u32s(&msg) {
        serialqueue_send_one((*tdm).sq, (*tdm).cq, qm);
    }
}

#[inline]
unsafe fn send_trsync_set_timeout(tdm: *mut TrDispatchMcu) {
    let msg = [
        (*tdm).set_timeout_msgtag,
        (*tdm).trsync_oid,
        (*tdm).expire_clock as u32,
    ];
    if let Some(mut qm) = encode_msg_u32s(&msg) {
        qm.req_clock = (*tdm).expire_clock;
        serialqueue_send_one((*tdm).sq, (*tdm).cq, qm);
    }
}

unsafe extern "C" fn handle_trsync_state(
    fr: *mut FastReader,
    eventtime: f64,
    data: *const u8,
    len: i32,
) {
    if fr.is_null() || data.is_null() || len < MESSAGE_MIN as i32 {
        return;
    }
    let tdm = fr as *mut TrDispatchMcu;
    let msg_slice = slice::from_raw_parts(data, len as usize);

    // Parse: trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u
    let mut fields = [0u32; 5];
    if decode_vlq_fields(msg_slice, &mut fields) != 0 || fields[1] != (*tdm).trsync_oid {
        return;
    }
    let can_trigger = fields[2];
    let clock = fields[4];

    let td = (*tdm).td;
    if td.is_null() {
        return;
    }
    sys::pthread_mutex_lock(&mut (*td).lock);
    if (*td).can_trigger == 0 {
        sys::pthread_mutex_unlock(&mut (*td).lock);
        return;
    }

    if can_trigger == 0 {
        (*td).can_trigger = 0;
        let mut m = (*td).tdm_head;
        while !m.is_null() {
            send_trsync_trigger(m);
            m = (*m).next;
        }
        sys::pthread_mutex_unlock(&mut (*td).lock);
        return;
    }

    // Update this MCU's latest acknowledged status clock
    serialqueue_get_clock_est((*tdm).sq, &mut (*tdm).ce);
    #[allow(unused_unsafe)]
    let est_msg_clock = unsafe { clock_from_time(&mut (*tdm).ce, eventtime) };
    #[allow(unused_unsafe)]
    {
        (*tdm).last_status_clock = unsafe { clock_from_clock32(est_msg_clock, clock) };
    }

    // Find minimum and second-minimum acknowledged status times across all MCUs
    let mut min_time = PR_NEVER;
    let mut next_min_time = PR_NEVER;
    let mut min_tdm: *mut TrDispatchMcu = ptr::null_mut();
    let mut m = (*td).tdm_head;
    while !m.is_null() {
        #[allow(unused_unsafe)]
        let status_time = unsafe { clock_to_time(&mut (*m).ce, (*m).last_status_clock) };
        if status_time < next_min_time {
            next_min_time = status_time;
            if status_time < min_time {
                next_min_time = min_time;
                min_time = status_time;
                min_tdm = m;
            }
        }
        m = (*m).next;
    }
    if next_min_time == PR_NEVER {
        next_min_time = min_time;
    }

    // Extend timeout on other MCUs (includes upstream unsigned comparison fix
    // from `0001-upstream-cherrypicks.patch`).
    let mut m = (*td).tdm_head;
    while !m.is_null() {
        let status_time = if m == min_tdm { next_min_time } else { min_time };
        #[allow(unused_unsafe)]
        let base_clock = unsafe { clock_from_time(&mut (*m).ce, status_time) };
        let expire = base_clock.wrapping_add((*m).expire_ticks);
        if expire >= (*m).expire_clock.wrapping_add((*m).min_extend_ticks) {
            (*m).expire_clock = expire;
            send_trsync_set_timeout(m);
        }
        m = (*m).next;
    }

    sys::pthread_mutex_unlock(&mut (*td).lock);
}

#[no_mangle]
pub unsafe extern "C" fn trdispatch_start(td: *mut TrDispatch, dispatch_reason: u32) {
    if td.is_null() {
        return;
    }
    sys::pthread_mutex_lock(&mut (*td).lock);
    if (*td).is_active != 0 || (*td).tdm_head.is_null() {
        sys::pthread_mutex_unlock(&mut (*td).lock);
        return;
    }
    (*td).dispatch_reason = dispatch_reason;
    (*td).is_active = 1;
    (*td).can_trigger = 1;
    let head = (*td).tdm_head;
    sys::pthread_mutex_unlock(&mut (*td).lock);

    let mut tdm = head;
    while !tdm.is_null() {
        serialqueue_add_fastreader((*tdm).sq, &mut (*tdm).fr);
        tdm = (*tdm).next;
    }
}

#[no_mangle]
pub unsafe extern "C" fn trdispatch_stop(td: *mut TrDispatch) {
    if td.is_null() {
        return;
    }
    sys::pthread_mutex_lock(&mut (*td).lock);
    if (*td).is_active == 0 {
        sys::pthread_mutex_unlock(&mut (*td).lock);
        return;
    }
    (*td).is_active = 0;
    let head = (*td).tdm_head;
    sys::pthread_mutex_unlock(&mut (*td).lock);

    let mut tdm = head;
    while !tdm.is_null() {
        serialqueue_rm_fastreader((*tdm).sq, &mut (*tdm).fr);
        tdm = (*tdm).next;
    }
}

#[no_mangle]
pub unsafe extern "C" fn trdispatch_alloc() -> *mut TrDispatch {
    let td = sys::calloc_one::<TrDispatch>();
    if td.is_null() {
        return ptr::null_mut();
    }
    let ret = sys::pthread_mutex_init(&mut (*td).lock, ptr::null());
    if ret != 0 {
        report_errno("trdispatch_alloc pthread_mutex_init", ret);
        sys::free_ptr(td as *mut u8);
        return ptr::null_mut();
    }
    td
}

#[no_mangle]
pub unsafe extern "C" fn trdispatch_mcu_alloc(
    td: *mut TrDispatch,
    sq: *mut SerialQueue,
    cq: *mut CommandQueue,
    trsync_oid: u32,
    set_timeout_msgtag: u32,
    trigger_msgtag: u32,
    state_msgtag: u32,
) -> *mut TrDispatchMcu {
    if td.is_null() {
        return ptr::null_mut();
    }
    let tdm = sys::calloc_one::<TrDispatchMcu>();
    if tdm.is_null() {
        return ptr::null_mut();
    }
    (*tdm).sq = sq;
    (*tdm).cq = cq;
    (*tdm).trsync_oid = trsync_oid;
    (*tdm).set_timeout_msgtag = set_timeout_msgtag;
    (*tdm).trigger_msgtag = trigger_msgtag;

    let state_prefix = [state_msgtag, trsync_oid];
    if let Some(dummy) = encode_msg_u32s(&state_prefix) {
        let plen = (dummy.len.max(0) as usize).min(crate::msgblock::MESSAGE_MAX);
        ptr::copy_nonoverlapping(
            dummy.msg.as_ptr(),
            ptr::addr_of_mut!((*tdm).fr.prefix) as *mut u8,
            plen,
        );
        (*tdm).fr.prefix_len = plen as i32;
    }
    (*tdm).fr.func = Some(handle_trsync_state);
    (*tdm).td = td;
    (*tdm).next = ptr::null_mut();

    sys::pthread_mutex_lock(&mut (*td).lock);
    if (*td).tdm_head.is_null() {
        (*td).tdm_head = tdm;
    } else {
        let mut cur = (*td).tdm_head;
        while !(*cur).next.is_null() {
            cur = (*cur).next;
        }
        (*cur).next = tdm;
    }
    sys::pthread_mutex_unlock(&mut (*td).lock);

    tdm
}

#[no_mangle]
pub unsafe extern "C" fn trdispatch_mcu_setup(
    tdm: *mut TrDispatchMcu,
    last_status_clock: u64,
    expire_clock: u64,
    expire_ticks: u64,
    min_extend_ticks: u64,
) {
    if tdm.is_null() || (*tdm).td.is_null() {
        return;
    }
    let td = (*tdm).td;
    sys::pthread_mutex_lock(&mut (*td).lock);
    (*tdm).last_status_clock = last_status_clock;
    (*tdm).expire_clock = expire_clock;
    (*tdm).expire_ticks = expire_ticks;
    (*tdm).min_extend_ticks = min_extend_ticks;
    serialqueue_get_clock_est((*tdm).sq, &mut (*tdm).ce);
    sys::pthread_mutex_unlock(&mut (*td).lock);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgblock::{
        msgblock_check, MESSAGE_DEST, MESSAGE_HEADER_SIZE, MESSAGE_MIN, MESSAGE_POS_LEN,
        MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK, MESSAGE_SYNC, MESSAGE_TRAILER_CRC,
        MESSAGE_TRAILER_SIZE, MESSAGE_TRAILER_SYNC,
    };
    use crate::pyhelper::get_monotonic;
    use crate::serialqueue::{
        serialqueue_alloc, serialqueue_alloc_commandqueue, serialqueue_exit, serialqueue_free,
        serialqueue_free_commandqueue, serialqueue_pull, serialqueue_set_clock_est,
        PullQueueMessage, SQT_UART,
    };
    use core::ffi::c_char;

    extern "C" {
        fn socketpair(domain: i32, ty: i32, protocol: i32, sv: *mut i32) -> i32;
    }

    const AF_UNIX: i32 = 1;
    const SOCK_STREAM: i32 = 1;

    const TAG_SET_TIMEOUT: u32 = 11;
    const TAG_TRIGGER: u32 = 12;
    const TAG_STATE: u32 = 13;
    const REASON_ENDSTOP_HIT: u32 = 1;

    fn make_vlq_wire_frame(seq: u8, fields: &[u32]) -> alloc::vec::Vec<u8> {
        let qm = encode_msg_u32s(fields).unwrap();
        let plen = qm.len as usize;
        let len = MESSAGE_MIN + plen;
        let mut frame = alloc::vec![0u8; len];
        frame[MESSAGE_POS_LEN] = len as u8;
        frame[MESSAGE_POS_SEQ] = MESSAGE_DEST | (seq & MESSAGE_SEQ_MASK);
        frame[MESSAGE_HEADER_SIZE..MESSAGE_HEADER_SIZE + plen]
            .copy_from_slice(&qm.msg[..plen]);
        let crc = unsafe {
            crate::msgblock::msgblock_crc16_ccitt(frame.as_ptr(), (len - MESSAGE_TRAILER_SIZE) as u8)
        };
        frame[len - MESSAGE_TRAILER_CRC] = (crc >> 8) as u8;
        frame[len - MESSAGE_TRAILER_CRC + 1] = (crc & 0xff) as u8;
        frame[len - MESSAGE_TRAILER_SYNC] = MESSAGE_SYNC;
        frame
    }

    unsafe fn read_decoded_3u32_from_peer(fd: i32) -> [u32; 3] {
        let mut buf = [0u8; 256];
        let mut pos = 0usize;
        loop {
            let mut pfd = sys::PollFd {
                fd,
                events: sys::POLLIN,
                revents: 0,
            };
            assert!(sys::poll(&mut pfd, 1, 2000) > 0, "timed out waiting for trdispatch packet");
            let n = sys::read(fd, buf.as_mut_ptr().add(pos), buf.len() - pos);
            assert!(n > 0);
            pos += n as usize;
            let mut need_sync = 0u8;
            let flen = msgblock_check(&mut need_sync, buf.as_ptr(), pos as i32);
            if flen > 0 {
                let mut out = [0u32; 3];
                assert_eq!(decode_vlq_fields(&buf[..flen as usize], &mut out), 0);
                return out;
            }
        }
    }

    #[test]
    fn test_three_mcu_trdispatch_timeout_extension_trigger_broadcast_and_libc_free() {
        unsafe {
            let t0 = get_monotonic();
            let freq = 1_000_000.0; // 1 MHz MCU clock -> 1 tick = 1 us
            let base_clock: u64 = 10_000_000;
            let expire_ticks: u64 = 25_000; // 25 ms
            let min_extend_ticks: u64 = 6_000; // 6 ms

            let td = trdispatch_alloc();
            assert!(!td.is_null());

            struct McuPeer {
                host_fd: i32,
                peer_fd: i32,
                sq: *mut SerialQueue,
                cq: *mut CommandQueue,
                tdm: *mut TrDispatchMcu,
                oid: u32,
            }

            let names = [b"mcu\0" as &[u8], b"nozzle_mcu\0", b"leveling_mcu\0"];
            let mut mcus = alloc::vec::Vec::new();
            for (idx, name) in names.iter().enumerate() {
                let mut sv = [-1i32; 2];
                assert_eq!(socketpair(AF_UNIX, SOCK_STREAM, 0, sv.as_mut_ptr()), 0);
                let sq = serialqueue_alloc(
                    sv[0],
                    SQT_UART as c_char,
                    0,
                    name.as_ptr() as *const c_char,
                );
                assert!(!sq.is_null());
                serialqueue_set_clock_est(sq, freq, t0, base_clock);
                let cq = serialqueue_alloc_commandqueue();
                let oid = (idx as u32) + 3;
                let tdm = trdispatch_mcu_alloc(
                    td,
                    sq,
                    cq,
                    oid,
                    TAG_SET_TIMEOUT,
                    TAG_TRIGGER,
                    TAG_STATE,
                );
                assert!(!tdm.is_null());
                trdispatch_mcu_setup(
                    tdm,
                    base_clock,
                    base_clock + expire_ticks,
                    expire_ticks,
                    min_extend_ticks,
                );
                mcus.push(McuPeer {
                    host_fd: sv[0],
                    peer_fd: sv[1],
                    sq,
                    cq,
                    tdm,
                    oid,
                });
            }

            trdispatch_start(td, REASON_ENDSTOP_HIT);

            // Step 1: All 3 MCUs report `can_trigger = 1` at base_clock + 10_000 (+10 ms >= 6 ms min_extend).
            // Once the 2nd and 3rd MCUs advance, min_time / next_min_time advances to +10 ms,
            // so all 3 MCUs must receive `trsync_set_timeout(oid, base_clock + 10_000 + expire_ticks)`.
            let adv_clock = (base_clock + 10_000) as u32;
            for m in mcus.iter() {
                let pkt = make_vlq_wire_frame(1, &[TAG_STATE, m.oid, 1, 0, adv_clock]);
                assert_eq!(
                    sys::write(m.peer_fd, pkt.as_ptr(), pkt.len()),
                    pkt.len() as isize
                );
            }

            let expected_expire = (base_clock + 10_000 + expire_ticks) as u32;
            for m in mcus.iter() {
                let cmd = read_decoded_3u32_from_peer(m.peer_fd);
                assert_eq!(cmd, [TAG_SET_TIMEOUT, m.oid, expected_expire]);

                // Also confirm `serialqueue_pull` still receives the `trsync_state` message for Python!
                let mut pqm = PullQueueMessage::default();
                serialqueue_pull(m.sq, &mut pqm);
                assert!(pqm.len > 0);
            }

            // Step 2: `nozzle_mcu` (index 1) hits endstop and sends `can_trigger = 0`!
            // `trdispatch` must IMMEDIATELY broadcast `trsync_trigger(oid, REASON_ENDSTOP_HIT)`
            // to ALL 3 MCUs (`mcu`, `nozzle_mcu`, `leveling_mcu`)!
            let hit_pkt = make_vlq_wire_frame(
                1,
                &[TAG_STATE, mcus[1].oid, 0, REASON_ENDSTOP_HIT, adv_clock + 1000],
            );
            assert_eq!(
                sys::write(mcus[1].peer_fd, hit_pkt.as_ptr(), hit_pkt.len()),
                hit_pkt.len() as isize
            );

            for m in mcus.iter() {
                let trig = read_decoded_3u32_from_peer(m.peer_fd);
                assert_eq!(trig, [TAG_TRIGGER, m.oid, REASON_ENDSTOP_HIT]);
            }

            // Step 3: Stop, re-start, and stop again (proves reusable intrusive FastReader lifecycle)
            trdispatch_stop(td);
            for m in mcus.iter() {
                trdispatch_mcu_setup(
                    m.tdm,
                    base_clock + 50_000,
                    base_clock + 50_000 + expire_ticks,
                    expire_ticks,
                    min_extend_ticks,
                );
            }
            trdispatch_start(td, REASON_ENDSTOP_HIT);
            trdispatch_stop(td);

            // Step 4: Shut down serialqueues and free TrDispatchMcu + TrDispatch directly via `sys::free`
            // (exact Python CFFI `ffi_main.gc(..., ffi_lib.free)` contract!).
            for m in mcus.iter() {
                serialqueue_exit(m.sq);
                serialqueue_free_commandqueue(m.cq);
                serialqueue_free(m.sq);
                sys::free(m.tdm as *mut u8);
                sys::close(m.peer_fd);
                sys::close(m.host_fd);
            }
            sys::free(td as *mut u8);
        }
    }

    #[test]
    fn test_trdispatch_32bit_clock_wraparound_and_upstream_unsigned_expire_fix() {
        unsafe {
            // Position base_clock right below the 32-bit wraparound boundary (0xffff_d000)
            // so advancing +20_000 ticks crosses 2^32 into 0x1_0000_1e20!
            let t0 = get_monotonic();
            let freq = 1_000_000.0;
            let base_clock: u64 = 0xffff_d000;
            let expire_ticks: u64 = 25_000;
            let min_extend_ticks: u64 = 6_000;

            let td = trdispatch_alloc();
            let mut sv0 = [-1i32; 2];
            let mut sv1 = [-1i32; 2];
            assert_eq!(socketpair(AF_UNIX, SOCK_STREAM, 0, sv0.as_mut_ptr()), 0);
            assert_eq!(socketpair(AF_UNIX, SOCK_STREAM, 0, sv1.as_mut_ptr()), 0);

            let sq0 = serialqueue_alloc(
                sv0[0],
                SQT_UART as c_char,
                0,
                b"wrap0\0".as_ptr() as *const c_char,
            );
            let sq1 = serialqueue_alloc(
                sv1[0],
                SQT_UART as c_char,
                0,
                b"wrap1\0".as_ptr() as *const c_char,
            );
            serialqueue_set_clock_est(sq0, freq, t0, base_clock);
            serialqueue_set_clock_est(sq1, freq, t0, base_clock);
            let cq0 = serialqueue_alloc_commandqueue();
            let cq1 = serialqueue_alloc_commandqueue();

            let tdm0 =
                trdispatch_mcu_alloc(td, sq0, cq0, 1, TAG_SET_TIMEOUT, TAG_TRIGGER, TAG_STATE);
            let tdm1 =
                trdispatch_mcu_alloc(td, sq1, cq1, 2, TAG_SET_TIMEOUT, TAG_TRIGGER, TAG_STATE);

            // Set initial expire_clock far in the future on tdm0 so `expire < expire_clock`:
            // upstream `expire >= m.expire_clock + m.min_extend_ticks` MUST NOT fire on tdm0,
            // while tdm1 (normal expire_clock) MUST extend cleanly across 2^32!
            trdispatch_mcu_setup(
                tdm0,
                base_clock,
                base_clock + 500_000,
                expire_ticks,
                min_extend_ticks,
            );
            trdispatch_mcu_setup(
                tdm1,
                base_clock,
                base_clock + expire_ticks,
                expire_ticks,
                min_extend_ticks,
            );
            trdispatch_start(td, REASON_ENDSTOP_HIT);

            let wrapped_clock32 = (base_clock + 20_000) as u32; // 0x0000_1e20 (wrapped past 2^32!)
            let pkt0 = make_vlq_wire_frame(1, &[TAG_STATE, 1, 1, 0, wrapped_clock32]);
            let pkt1 = make_vlq_wire_frame(1, &[TAG_STATE, 2, 1, 0, wrapped_clock32]);
            assert_eq!(
                sys::write(sv0[1], pkt0.as_ptr(), pkt0.len()),
                pkt0.len() as isize
            );
            assert_eq!(
                sys::write(sv1[1], pkt1.as_ptr(), pkt1.len()),
                pkt1.len() as isize
            );

            // tdm1 MUST receive extended 32-bit wrapped expire_clock
            let expected_expire32 = (base_clock + 20_000 + expire_ticks) as u32;
            let cmd1 = read_decoded_3u32_from_peer(sv1[1]);
            assert_eq!(cmd1, [TAG_SET_TIMEOUT, 2, expected_expire32]);

            // tdm0 MUST NOT have received any set_timeout (its expire_clock was base_clock + 500_000)
            let mut pfd0 = sys::PollFd {
                fd: sv0[1],
                events: sys::POLLIN,
                revents: 0,
            };
            assert_eq!(sys::poll(&mut pfd0, 1, 15), 0);

            trdispatch_stop(td);
            serialqueue_exit(sq0);
            serialqueue_exit(sq1);
            serialqueue_free_commandqueue(cq0);
            serialqueue_free_commandqueue(cq1);
            serialqueue_free(sq0);
            serialqueue_free(sq1);
            sys::free(tdm0 as *mut u8);
            sys::free(tdm1 as *mut u8);
            sys::free(td as *mut u8);
            sys::close(sv0[0]);
            sys::close(sv0[1]);
            sys::close(sv1[0]);
            sys::close(sv1[1]);
        }
    }
}

