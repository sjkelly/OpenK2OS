//! Realtime MCU serial / CAN / debugfile message transport (`serialqueue.c` port).
//!
//! Uses `VecDeque<QueueMessage>` and pre-allocated 100-entry `DebugRing` buffers
//! so steady-state packet TX/RX performs zero per-message heap allocations.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::cell::UnsafeCell;
use core::ffi::c_char;
use core::fmt::{self, Write};
use core::ptr;
use core::slice;

use crate::msgblock::{
    clock_fill, clock_from_time, msgblock_check, ClockEstimate, QueueMessage,
    BACKGROUND_PRIORITY_CLOCK, MAX_CLOCK, MESSAGE_DEST, MESSAGE_HEADER_SIZE, MESSAGE_MAX,
    MESSAGE_MIN, MESSAGE_PAYLOAD_MAX, MESSAGE_POS_LEN, MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK,
    MESSAGE_SYNC, MESSAGE_TRAILER_CRC, MESSAGE_TRAILER_SIZE, MESSAGE_TRAILER_SYNC,
};
use crate::pollreactor::{
    fd_set_non_blocking, pollreactor_add_fd, pollreactor_add_timer, pollreactor_alloc,
    pollreactor_do_exit, pollreactor_free, pollreactor_get_timer, pollreactor_is_exit,
    pollreactor_run, pollreactor_update_timer, PollReactor, PR_NEVER, PR_NOW,
};
use crate::pyhelper::{errorf_str, get_monotonic, report_errno, set_thread_name};
use crate::sys::{self, pthread_t, CanFrame, PthreadCond, PthreadMutex, TCOFLUSH};

const SQPF_SERIAL: i32 = 0;
const SQPF_PIPE: i32 = 1;
const SQPF_NUM: i32 = 2;

const SQPT_RETRANSMIT: i32 = 0;
const SQPT_COMMAND: i32 = 1;
const SQPT_NUM: i32 = 2;

pub const SQT_UART: u8 = b'u';
pub const SQT_CAN: u8 = b'c';
pub const SQT_DEBUGFILE: u8 = b'f';

const MIN_RTO: f64 = 0.025;
const MAX_RTO: f64 = 5.000;
const MAX_PENDING_BLOCKS: u64 = 12;
const MIN_REQTIME_DELTA: f64 = 0.100;
const MIN_BACKGROUND_DELTA: f64 = 0.005;

pub const DEBUG_QUEUE_SENT: usize = 100;
pub const DEBUG_QUEUE_RECEIVE: usize = 100;

const CANBUS_PACKET_BITS: u32 = (1 + 11 + 3 + 4) + (16 + 2 + 7 + 3);
const CANBUS_IFS_BITS: u32 = 4;

pub type FastReaderCb =
    unsafe extern "C" fn(fr: *mut FastReader, eventtime: f64, data: *const u8, len: i32);

/// Low-latency inline message prefix matcher (`struct fastreader`).
/// `#[repr(C)]` with zero heap allocations so `TrDispatchMcu` can embed it inline
/// and be released directly via `libc::free`.
#[repr(C)]
pub struct FastReader {
    pub next: *mut FastReader,
    pub func: Option<FastReaderCb>,
    pub prefix_len: i32,
    pub prefix: [u8; MESSAGE_MAX],
}

/// CFFI `struct pull_queue_message` (`defs_serialqueue` in `chelper/__init__.py`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct PullQueueMessage {
    pub msg: [u8; MESSAGE_MAX],
    pub len: i32,
    pub sent_time: f64,
    pub receive_time: f64,
    pub notify_id: u64,
}

impl Default for PullQueueMessage {
    fn default() -> Self {
        Self {
            msg: [0u8; MESSAGE_MAX],
            len: 0,
            sent_time: 0.0,
            receive_time: 0.0,
            notify_id: 0,
        }
    }
}

#[inline]
const fn empty_queue_message() -> QueueMessage {
    QueueMessage {
        len: 0,
        msg: [0u8; MESSAGE_MAX],
        min_clock: 0,
        req_clock: 0,
        sent_time: 0.0,
        receive_time: 0.0,
        notify_id: 0,
    }
}

/// Pre-allocated fixed-size ring buffer for `old_sent` / `old_receive` debug history.
struct DebugRing<const N: usize> {
    buf: [QueueMessage; N],
    head: usize,
    len: usize,
}

impl<const N: usize> DebugRing<N> {
    fn new() -> Self {
        Self {
            buf: [empty_queue_message(); N],
            head: 0,
            len: 0,
        }
    }

    #[inline]
    fn push(&mut self, qm: QueueMessage) {
        if qm.len <= 0 {
            return;
        }
        if self.len < N {
            let idx = (self.head + self.len) % N;
            self.buf[idx] = qm;
            self.len += 1;
        } else {
            self.buf[self.head] = qm;
            self.head = (self.head + 1) % N;
        }
    }

    unsafe fn extract(&mut self, q: *mut PullQueueMessage, max: i32) -> i32 {
        let limit = if q.is_null() || max <= 0 {
            0
        } else {
            (max as usize).min(self.len)
        };
        let mut pos = 0usize;
        while pos < limit {
            let idx = (self.head + pos) % N;
            let src = &self.buf[idx];
            let dst = &mut *q.add(pos);
            let copy_len = (src.len as usize).min(MESSAGE_MAX);
            dst.msg[..copy_len].copy_from_slice(&src.msg[..copy_len]);
            dst.len = src.len;
            dst.sent_time = src.sent_time;
            dst.receive_time = src.receive_time;
            dst.notify_id = src.notify_id;
            pos += 1;
        }
        // Reset ring (matches C atomically swapping in a fresh zeroed list)
        self.head = 0;
        self.len = 0;
        pos as i32
    }
}

/// Per-subsystem command queue (`struct command_queue`).
///
/// `ready`/`in_ready` are protected exclusively by `SerialQueue::lock`.
/// `upcoming`/`in_upcoming` are protected exclusively by `SerialQueue::tx_lock`.
pub struct CommandQueue {
    ready: UnsafeCell<VecDeque<QueueMessage>>,
    in_ready: UnsafeCell<bool>,
    upcoming: UnsafeCell<VecDeque<QueueMessage>>,
    in_upcoming: UnsafeCell<bool>,
}

struct SqIo {
    input_buf: [u8; 4096],
    need_sync: u8,
    input_pos: usize,
    last_write_fail_time: f64,
}

struct SqReceiver {
    waiting: bool,
    queue: VecDeque<QueueMessage>,
    old_receive: Box<DebugRing<DEBUG_QUEUE_RECEIVE>>,
}

struct SqTransmit {
    upcoming_queues: Vec<*mut CommandQueue>,
    upcoming_bytes: i32,
    need_kick_clock: u64,
    min_release_clock: u64,
}

struct SqCore {
    receive_window: i32,
    bittime_adjust: f64,
    idle_time: f64,
    ce: ClockEstimate,
    last_receive_sent_time: f64,
    send_seq: u64,
    receive_seq: u64,
    ignore_nak_seq: u64,
    last_ack_seq: u64,
    retransmit_seq: u64,
    rtt_sample_seq: u64,
    sent_queue: VecDeque<QueueMessage>,
    srtt: f64,
    rttvar: f64,
    rto: f64,
    ready_queues: Vec<*mut CommandQueue>,
    ready_bytes: i32,
    need_ack_bytes: i32,
    last_ack_bytes: i32,
    notify_queue: VecDeque<QueueMessage>,
    fast_readers_head: *mut FastReader,
    old_sent: Box<DebugRing<DEBUG_QUEUE_SENT>>,
    bytes_write: u32,
    bytes_read: u32,
    bytes_retransmit: u32,
    bytes_invalid: u32,
}

pub struct SerialQueue {
    pr: UnsafeCell<*mut PollReactor>,
    serial_fd: i32,
    serial_fd_type: u8,
    client_id: i32,
    name: [u8; 16],
    pipe_fds: [i32; 2],
    tid: UnsafeCell<pthread_t>,

    io: UnsafeCell<SqIo>,

    rx_lock: UnsafeCell<PthreadMutex>,
    rx_cond: UnsafeCell<PthreadCond>,
    rx: UnsafeCell<SqReceiver>,

    tx_lock: UnsafeCell<PthreadMutex>,
    tx: UnsafeCell<SqTransmit>,

    lock: UnsafeCell<PthreadMutex>,
    core: UnsafeCell<SqCore>,

    fast_reader_dispatch_lock: UnsafeCell<PthreadMutex>,
}

#[inline]
fn crc16_ccitt(buf: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in buf {
        let mut data = b ^ (crc as u8);
        data ^= data << 4;
        crc = (((data as u16) << 8) | (crc >> 8)) ^ ((data >> 4) as u16) ^ ((data as u16) << 3);
    }
    crc
}

#[inline]
fn calculate_bittime(serial_fd_type: u8, bittime_adjust: f64, bytes: u32) -> f64 {
    if serial_fd_type == SQT_CAN {
        if bytes == 0 {
            return 0.0;
        }
        let pkts = bytes.div_ceil(8);
        let bits = bytes * 8 + pkts * CANBUS_PACKET_BITS - CANBUS_IFS_BITS;
        bittime_adjust * (bits as f64)
    } else {
        bittime_adjust * (bytes as f64)
    }
}

#[inline]
unsafe fn kick_bg_thread(sq: *mut SerialQueue) {
    let dot = [b'.'];
    let ret = sys::write((*sq).pipe_fds[1], dot.as_ptr(), 1);
    if ret < 0 {
        report_errno("pipe write", ret as i32);
    }
}

unsafe fn receive_append_wake(sq: *mut SerialQueue, msgs: &mut [QueueMessage]) {
    let mut dokick = false;
    sys::pthread_mutex_lock((*sq).rx_lock.get());
    {
        let rx = &mut *(*sq).rx.get();
        for m in msgs.iter() {
            rx.queue.push_back(*m);
        }
        if rx.waiting {
            rx.waiting = false;
            dokick = true;
        }
    }
    sys::pthread_mutex_unlock((*sq).rx_lock.get());
    if dokick {
        sys::pthread_cond_signal((*sq).rx_cond.get());
    }
}

unsafe fn update_receive_seq(
    pr: *mut PollReactor,
    serial_fd_type: u8,
    core: &mut SqCore,
    eventtime: f64,
    rseq: u64,
) {
    let mut sent_seq = core.receive_seq;
    loop {
        let Some(sent) = core.sent_queue.pop_front() else {
            // Got an ack for a message not sent; must be connection init
            core.send_seq = rseq;
            core.last_receive_sent_time = 0.0;
            break;
        };
        core.need_ack_bytes -= sent.len;
        core.old_sent.push(sent);
        sent_seq = sent_seq.wrapping_add(1);
        if rseq == sent_seq {
            core.last_receive_sent_time = sent.receive_time;
            core.last_ack_bytes = sent.len;
            break;
        }
    }
    core.receive_seq = rseq;
    pollreactor_update_timer(pr, SQPT_COMMAND, PR_NOW);

    if core.rtt_sample_seq != 0 && rseq > core.rtt_sample_seq && core.last_receive_sent_time != 0.0
    {
        let delta = eventtime - core.last_receive_sent_time;
        if core.srtt == 0.0 {
            core.rttvar = delta / 2.0;
            core.srtt = delta * 10.0;
        } else {
            core.rttvar = (3.0 * core.rttvar + sys::m_fabs(core.srtt - delta)) / 4.0;
            core.srtt = (7.0 * core.srtt + delta) / 8.0;
        }
        let mut rttvar4 = core.rttvar * 4.0;
        if rttvar4 < 0.001 {
            rttvar4 = 0.001;
        }
        core.rto = core.srtt + rttvar4;
        if core.rto < MIN_RTO {
            core.rto = MIN_RTO;
        } else if core.rto > MAX_RTO {
            core.rto = MAX_RTO;
        }
        core.rtt_sample_seq = 0;
    }

    if let Some(sent) = core.sent_queue.front() {
        let nr = eventtime
            + core.rto
            + calculate_bittime(serial_fd_type, core.bittime_adjust, sent.len as u32);
        pollreactor_update_timer(pr, SQPT_RETRANSMIT, nr);
    } else {
        pollreactor_update_timer(pr, SQPT_RETRANSMIT, PR_NEVER);
    }
}

unsafe fn handle_message(
    sq: *mut SerialQueue,
    eventtime: f64,
    input_ptr: *const u8,
    len: usize,
) {
    let pr = *(*sq).pr.get();
    let serial_fd_type = (*sq).serial_fd_type;
    let msg_slice = slice::from_raw_parts(input_ptr, len);

    sys::pthread_mutex_lock((*sq).lock.get());

    // Inline buffer for at most a handful of notify completions + 1 data message
    // (avoids any temporary heap Vec allocation in steady state).
    let mut stack_received = [empty_queue_message(); 16];
    let mut stack_received_len = 0usize;
    let mut overflow_received: Vec<QueueMessage> = Vec::new();

    let matched_fr: Option<(*mut FastReader, FastReaderCb)> = 'locked: {
        let core = &mut *(*sq).core.get();

        let rseq_delta = (msg_slice[MESSAGE_POS_SEQ] as u64).wrapping_sub(core.receive_seq)
            & (MESSAGE_SEQ_MASK as u64);
        let rseq = core.receive_seq.wrapping_add(rseq_delta);
        if rseq != core.receive_seq {
            if rseq > core.send_seq && core.receive_seq != 1 {
                core.bytes_invalid = core.bytes_invalid.wrapping_add(len as u32);
                sys::pthread_mutex_unlock((*sq).lock.get());
                return;
            }
            update_receive_seq(pr, serial_fd_type, core, eventtime, rseq);
        }
        core.bytes_read = core.bytes_read.wrapping_add(len as u32);

        let wake_seq = rseq
            .wrapping_sub(1)
            .wrapping_sub(if len > MESSAGE_MIN { 1 } else { 0 });
        while let Some(front) = core.notify_queue.front() {
            let notify_msg_sent_seq = front.req_clock;
            if notify_msg_sent_seq > wake_seq {
                break;
            }
            let mut qm = core.notify_queue.pop_front().unwrap();
            qm.len = 0;
            qm.sent_time = core.last_receive_sent_time;
            qm.receive_time = eventtime;
            if stack_received_len < stack_received.len() {
                stack_received[stack_received_len] = qm;
                stack_received_len += 1;
            } else {
                overflow_received.push(qm);
            }
        }

        if len == MESSAGE_MIN {
            if core.last_ack_seq < rseq {
                core.last_ack_seq = rseq;
            } else if rseq > core.ignore_nak_seq && !core.sent_queue.is_empty() {
                pollreactor_update_timer(pr, SQPT_RETRANSMIT, PR_NOW);
            }
        } else {
            let mut qm = empty_queue_message();
            let copy_len = len.min(MESSAGE_MAX);
            qm.msg[..copy_len].copy_from_slice(&msg_slice[..copy_len]);
            qm.len = copy_len as i32;
            qm.sent_time = if rseq > core.retransmit_seq {
                core.last_receive_sent_time
            } else {
                0.0
            };
            #[allow(unused_unsafe)]
            let mut rtime = unsafe { get_monotonic() };
            rtime -= calculate_bittime(serial_fd_type, core.bittime_adjust, len as u32);
            qm.receive_time = rtime;
            if stack_received_len < stack_received.len() {
                stack_received[stack_received_len] = qm;
                stack_received_len += 1;
            } else {
                overflow_received.push(qm);
            }
        }

        if stack_received_len > 0 {
            receive_append_wake(sq, &mut stack_received[..stack_received_len]);
        }
        if !overflow_received.is_empty() {
            receive_append_wake(sq, &mut overflow_received);
        }

        let mut fr = core.fast_readers_head;
        while !fr.is_null() {
            let plen = (*fr).prefix_len.max(0) as usize;
            if len >= plen + MESSAGE_MIN
                && plen <= MESSAGE_MAX
                && msg_slice[MESSAGE_HEADER_SIZE..MESSAGE_HEADER_SIZE + plen]
                    == *slice::from_raw_parts(ptr::addr_of!((*fr).prefix) as *const u8, plen)
            {
                if let Some(cb) = (*fr).func {
                    break 'locked Some((fr, cb));
                }
            }
            fr = (*fr).next;
        }
        None
    };

    if let Some((fr, cb)) = matched_fr {
        sys::pthread_mutex_lock((*sq).fast_reader_dispatch_lock.get());
        sys::pthread_mutex_unlock((*sq).lock.get());
        cb(fr, eventtime, input_ptr, len as i32);
        sys::pthread_mutex_unlock((*sq).fast_reader_dispatch_lock.get());
        return;
    }

    sys::pthread_mutex_unlock((*sq).lock.get());
}

unsafe extern "C" fn input_event(data: *mut u8, eventtime: f64) {
    let sq = data as *mut SerialQueue;
    let pr = *(*sq).pr.get();

    if (*sq).serial_fd_type == SQT_CAN {
        let mut cf = CanFrame::default();
        let ret = sys::read(
            (*sq).serial_fd,
            (&mut cf as *mut CanFrame) as *mut u8,
            core::mem::size_of::<CanFrame>(),
        );
        if ret <= 0 {
            report_errno("can read", ret as i32);
            pollreactor_do_exit(pr);
            return;
        }
        if cf.can_id != ((*sq).client_id as u32).wrapping_add(1) {
            return;
        }
        let io = &mut *(*sq).io.get();
        let dlc = (cf.can_dlc as usize)
            .min(8)
            .min(io.input_buf.len() - io.input_pos);
        io.input_buf[io.input_pos..io.input_pos + dlc].copy_from_slice(&cf.data[..dlc]);
        io.input_pos += dlc;
    } else {
        let (buf_ptr, space) = {
            let io = &mut *(*sq).io.get();
            (
                io.input_buf.as_mut_ptr().add(io.input_pos),
                io.input_buf.len() - io.input_pos,
            )
        };
        let ret = sys::read((*sq).serial_fd, buf_ptr, space);
        if ret <= 0 {
            if ret < 0 {
                report_errno("read", ret as i32);
            } else {
                errorf_str("Got EOF when reading from device");
            }
            pollreactor_do_exit(pr);
            return;
        }
        (*(*sq).io.get()).input_pos += ret as usize;
    }

    loop {
        let (len, input_ptr) = {
            let io = &mut *(*sq).io.get();
            let l = msgblock_check(
                &mut io.need_sync,
                &mut io.input_buf[0],
                io.input_pos as i32,
            );
            (l, io.input_buf.as_ptr())
        };
        if len == 0 {
            return;
        }
        let consumed: usize;
        if len > 0 {
            consumed = len as usize;
            handle_message(sq, eventtime, input_ptr, consumed);
        } else {
            consumed = (-len) as usize;
            sys::pthread_mutex_lock((*sq).lock.get());
            {
                let core = &mut *(*sq).core.get();
                core.bytes_invalid = core.bytes_invalid.wrapping_add(consumed as u32);
            }
            sys::pthread_mutex_unlock((*sq).lock.get());
        }
        let io = &mut *(*sq).io.get();
        io.input_pos = io.input_pos.saturating_sub(consumed);
        if io.input_pos > 0 {
            io.input_buf.copy_within(consumed..consumed + io.input_pos, 0);
        }
    }
}

unsafe extern "C" fn kick_event(data: *mut u8, _eventtime: f64) {
    let sq = data as *mut SerialQueue;
    let mut dummy = [0u8; 4096];
    let ret = sys::read((*sq).pipe_fds[0], dummy.as_mut_ptr(), dummy.len());
    if ret < 0 {
        report_errno("pipe read", ret as i32);
    }
    pollreactor_update_timer(*(*sq).pr.get(), SQPT_COMMAND, PR_NOW);
}

unsafe fn do_write(sq: *mut SerialQueue, mut buf: &[u8]) {
    if (*sq).serial_fd_type != SQT_CAN {
        let ret = sys::write((*sq).serial_fd, buf.as_ptr(), buf.len());
        if ret < 0 {
            report_errno("write", ret as i32);
        }
        return;
    }

    while !buf.is_empty() {
        let size = buf.len().min(8);
        let mut cf = CanFrame::default();
        cf.can_id = (*sq).client_id as u32;
        cf.can_dlc = size as u8;
        cf.data[..size].copy_from_slice(&buf[..size]);
        let ret = sys::write(
            (*sq).serial_fd,
            (&cf as *const CanFrame) as *const u8,
            core::mem::size_of::<CanFrame>(),
        );
        if ret < 0 {
            report_errno("can write", ret as i32);
            #[allow(unused_unsafe)]
            let curtime = unsafe { get_monotonic() };
            let io = &mut *(*sq).io.get();
            if io.last_write_fail_time == 0.0 {
                io.last_write_fail_time = curtime;
            } else if curtime > io.last_write_fail_time + 10.0 {
                errorf_str("Halting reads due to CAN write errors.");
                pollreactor_do_exit(*(*sq).pr.get());
            }
            return;
        }
        (*(*sq).io.get()).last_write_fail_time = 0.0;
        buf = &buf[size..];
    }
}

unsafe extern "C" fn retransmit_event(data: *mut u8, eventtime: f64) -> f64 {
    let sq = data as *mut SerialQueue;
    let pr = *(*sq).pr.get();
    let serial_fd_type = (*sq).serial_fd_type;

    if serial_fd_type == SQT_UART {
        let ret = sys::tcflush((*sq).serial_fd, TCOFLUSH);
        if ret < 0 {
            report_errno("tcflush", ret);
        }
    }

    sys::pthread_mutex_lock((*sq).lock.get());
    let waketime = {
        let core = &mut *(*sq).core.get();
        let mut buf = [0u8; MESSAGE_MAX * (MAX_PENDING_BLOCKS as usize) * 2 + 1];
        let mut buflen = 0usize;
        let mut first_buflen = 0usize;
        buf[buflen] = MESSAGE_SYNC;
        buflen += 1;

        for qm in core.sent_queue.iter() {
            let mlen = (qm.len.max(0) as usize).min(MESSAGE_MAX);
            if buflen + mlen > buf.len() {
                break;
            }
            buf[buflen..buflen + mlen].copy_from_slice(&qm.msg[..mlen]);
            buflen += mlen;
            if first_buflen == 0 {
                first_buflen = mlen + 1;
            }
        }
        do_write(sq, &buf[..buflen]);
        core.bytes_retransmit = core.bytes_retransmit.wrapping_add(buflen as u32);

        if pollreactor_get_timer(pr, SQPT_RETRANSMIT) == PR_NOW {
            core.ignore_nak_seq = core.receive_seq;
            if core.receive_seq < core.retransmit_seq {
                core.ignore_nak_seq = core.retransmit_seq;
            }
        } else {
            core.rto *= 2.0;
            if core.rto > MAX_RTO {
                core.rto = MAX_RTO;
            }
            core.ignore_nak_seq = core.send_seq;
        }
        core.retransmit_seq = core.send_seq;
        core.rtt_sample_seq = 0;
        core.idle_time =
            eventtime + calculate_bittime(serial_fd_type, core.bittime_adjust, buflen as u32);
        eventtime
            + core.rto
            + calculate_bittime(serial_fd_type, core.bittime_adjust, first_buflen as u32)
    };
    sys::pthread_mutex_unlock((*sq).lock.get());
    waketime
}

unsafe fn build_and_send_command(
    pr: *mut PollReactor,
    serial_fd_type: u8,
    core: &mut SqCore,
    buf: &mut [u8],
    pending: usize,
    eventtime: f64,
) -> usize {
    let mut len = MESSAGE_HEADER_SIZE;
    while core.ready_bytes > 0 {
        let mut min_clock = MAX_CLOCK;
        let mut win_idx: Option<usize> = None;
        for (idx, &cq_ptr) in core.ready_queues.iter().enumerate() {
            let ready = &*(*cq_ptr).ready.get();
            if let Some(m) = ready.front() {
                if m.req_clock < min_clock || win_idx.is_none() && m.req_clock == MAX_CLOCK {
                    min_clock = m.req_clock;
                    win_idx = Some(idx);
                }
            }
        }
        let Some(idx) = win_idx else {
            if len == MESSAGE_HEADER_SIZE {
                core.ready_bytes = 0;
                return 0;
            }
            break;
        };
        let cq_ptr = core.ready_queues[idx];
        let ready = &mut *(*cq_ptr).ready.get();
        let mlen = ready.front().unwrap().len.max(0) as usize;
        if len + mlen > MESSAGE_MAX - MESSAGE_TRAILER_SIZE {
            break;
        }
        let mut qm = ready.pop_front().unwrap();
        if ready.is_empty() {
            core.ready_queues.remove(idx);
            *(*cq_ptr).in_ready.get() = false;
        }
        buf[len..len + mlen].copy_from_slice(&qm.msg[..mlen]);
        len += mlen;
        core.ready_bytes -= qm.len;
        if qm.notify_id != 0 {
            qm.req_clock = core.send_seq;
            core.notify_queue.push_back(qm);
        }
    }

    len += MESSAGE_TRAILER_SIZE;
    buf[MESSAGE_POS_LEN] = len as u8;
    buf[MESSAGE_POS_SEQ] = MESSAGE_DEST | ((core.send_seq as u8) & MESSAGE_SEQ_MASK);
    let crc = crc16_ccitt(&buf[..len - MESSAGE_TRAILER_SIZE]);
    buf[len - MESSAGE_TRAILER_CRC] = (crc >> 8) as u8;
    buf[len - MESSAGE_TRAILER_CRC + 1] = (crc & 0xff) as u8;
    buf[len - MESSAGE_TRAILER_SYNC] = MESSAGE_SYNC;

    let mut idletime = if eventtime > core.idle_time {
        eventtime
    } else {
        core.idle_time
    };
    idletime += calculate_bittime(
        serial_fd_type,
        core.bittime_adjust,
        (pending + len) as u32,
    );

    let mut out = empty_queue_message();
    out.msg[..len].copy_from_slice(&buf[..len]);
    out.len = len as i32;
    out.sent_time = eventtime;
    out.receive_time = idletime;

    if core.sent_queue.is_empty() {
        pollreactor_update_timer(pr, SQPT_RETRANSMIT, idletime + core.rto);
    }
    if core.rtt_sample_seq == 0 {
        core.rtt_sample_seq = core.send_seq;
    }
    core.send_seq = core.send_seq.wrapping_add(1);
    core.need_ack_bytes += len as i32;
    core.sent_queue.push_back(out);
    len
}

unsafe fn check_upcoming_queues(
    sq: *mut SerialQueue,
    core: &mut SqCore,
    ack_clock: u64,
) -> u64 {
    sys::pthread_mutex_lock((*sq).tx_lock.get());
    let min_stalled_clock = 'tx: {
        let tx = &mut *(*sq).tx.get();
        tx.need_kick_clock = 0;
        let min_release_clock = tx.min_release_clock;
        if ack_clock < min_release_clock {
            break 'tx min_release_clock;
        }

        let mut min_stalled = MAX_CLOCK;
        let mut i = 0usize;
        while i < tx.upcoming_queues.len() {
            let cq_ptr = tx.upcoming_queues[i];
            let ready = &mut *(*cq_ptr).ready.get();
            let upcoming = &mut *(*cq_ptr).upcoming.get();
            let not_in_ready = ready.is_empty();

            while let Some(front) = upcoming.front() {
                if ack_clock < front.min_clock {
                    if front.min_clock < min_stalled {
                        min_stalled = front.min_clock;
                    }
                    break;
                }
                let qm = upcoming.pop_front().unwrap();
                tx.upcoming_bytes -= qm.len;
                core.ready_bytes += qm.len;
                ready.push_back(qm);
            }

            if not_in_ready && !ready.is_empty() && !*(*cq_ptr).in_ready.get() {
                *(*cq_ptr).in_ready.get() = true;
                core.ready_queues.push(cq_ptr);
            }

            if upcoming.is_empty() {
                *(*cq_ptr).in_upcoming.get() = false;
                tx.upcoming_queues.remove(i);
            } else {
                i += 1;
            }
        }
        tx.min_release_clock = min_stalled;
        min_stalled
    };
    sys::pthread_mutex_unlock((*sq).tx_lock.get());
    min_stalled_clock
}

unsafe fn update_need_kick_clock(sq: *mut SerialQueue, wantclock: u64) -> i32 {
    sys::pthread_mutex_lock((*sq).tx_lock.get());
    let rc = {
        let tx = &mut *(*sq).tx.get();
        if wantclock > tx.min_release_clock {
            -1
        } else {
            tx.need_kick_clock = wantclock;
            0
        }
    };
    sys::pthread_mutex_unlock((*sq).tx_lock.get());
    rc
}

unsafe fn check_send_command(
    sq: *mut SerialQueue,
    core: &mut SqCore,
    pending: usize,
    eventtime: f64,
) -> f64 {
    let serial_fd_type = (*sq).serial_fd_type;
    let mut idletime = if eventtime > core.idle_time {
        eventtime
    } else {
        core.idle_time
    };
    idletime += calculate_bittime(
        serial_fd_type,
        core.bittime_adjust,
        (pending + MESSAGE_MIN) as u32,
    );
    #[allow(unused_unsafe)]
    let ack_clock = unsafe { clock_from_time(&mut core.ce, idletime) };
    let min_stalled_clock = check_upcoming_queues(sq, core, ack_clock);

    if core.receive_seq != u64::MAX
        && core.send_seq.wrapping_sub(core.receive_seq) >= MAX_PENDING_BLOCKS
    {
        return eventtime + 0.250;
    }
    if core.send_seq > core.receive_seq && core.receive_window != 0 {
        let mut need_ack_bytes = core.need_ack_bytes + (MESSAGE_MAX as i32);
        if core.last_ack_seq < core.receive_seq {
            need_ack_bytes += core.last_ack_bytes;
        }
        if need_ack_bytes > core.receive_window {
            return eventtime + 0.250;
        }
    }

    if core.ready_bytes >= MESSAGE_PAYLOAD_MAX as i32 {
        return PR_NOW;
    }
    if !(core.ce.est_freq > 0.0) {
        if core.ready_bytes != 0 {
            return PR_NOW;
        }
        let mustwake = update_need_kick_clock(sq, 1);
        if mustwake != 0 {
            return eventtime;
        }
        return PR_NEVER;
    }

    let mut min_ready_clock = MAX_CLOCK;
    let bgtime = if pending != 0 {
        idletime
    } else {
        core.idle_time
    };
    let bgoffset = MIN_REQTIME_DELTA + MIN_BACKGROUND_DELTA;
    for &cq_ptr in core.ready_queues.iter() {
        let ready = &*(*cq_ptr).ready.get();
        if let Some(qm) = ready.front() {
            let mut req_clock = qm.req_clock;
            if req_clock == BACKGROUND_PRIORITY_CLOCK {
                #[allow(unused_unsafe)]
                {
                    req_clock = unsafe { clock_from_time(&mut core.ce, bgtime + bgoffset) };
                }
            }
            if req_clock < min_ready_clock {
                min_ready_clock = req_clock;
            }
        }
    }

    let reqclock_delta = (MIN_REQTIME_DELTA * core.ce.est_freq) as u64;
    if min_ready_clock <= ack_clock.saturating_add(reqclock_delta) {
        return PR_NOW;
    }

    if pending != 0 {
        return eventtime;
    }
    let mut wantclock = min_ready_clock - reqclock_delta;
    if min_stalled_clock < wantclock {
        wantclock = min_stalled_clock;
    }
    let mustwake = update_need_kick_clock(sq, wantclock);
    if mustwake != 0 {
        return eventtime;
    }
    idletime + (wantclock.saturating_sub(ack_clock) as f64) / core.ce.est_freq
}

unsafe extern "C" fn command_event(data: *mut u8, eventtime: f64) -> f64 {
    let sq = data as *mut SerialQueue;
    let pr = *(*sq).pr.get();
    let serial_fd_type = (*sq).serial_fd_type;

    sys::pthread_mutex_lock((*sq).lock.get());
    let waketime = {
        let core = &mut *(*sq).core.get();
        let mut buf = [0u8; MESSAGE_MAX * (MAX_PENDING_BLOCKS as usize)];
        let mut buflen = 0usize;
        let mut wt: f64;
        loop {
            wt = check_send_command(sq, core, buflen, eventtime);
            if wt != PR_NOW {
                break;
            }
            buflen += build_and_send_command(
                pr,
                serial_fd_type,
                core,
                &mut buf[buflen..],
                buflen,
                eventtime,
            );
            if buflen + MESSAGE_MAX > buf.len() {
                break;
            }
        }
        if buflen > 0 {
            do_write(sq, &buf[..buflen]);
            core.bytes_write = core.bytes_write.wrapping_add(buflen as u32);
            let idletime = if eventtime > core.idle_time {
                eventtime
            } else {
                core.idle_time
            };
            core.idle_time =
                idletime + calculate_bittime(serial_fd_type, core.bittime_adjust, buflen as u32);
            wt = PR_NOW;
        }
        wt
    };
    sys::pthread_mutex_unlock((*sq).lock.get());
    waketime
}

unsafe extern "C" fn background_thread(data: *mut u8) -> *mut u8 {
    let sq = data as *mut SerialQueue;
    let _ = set_thread_name((*sq).name.as_ptr() as *const _);
    let _ = sys::try_set_current_thread_fifo(80);
    pollreactor_run(*(*sq).pr.get());
    if (*sq).serial_fd_type == SQT_DEBUGFILE {
        #[allow(unused_unsafe)]
        let now = unsafe { get_monotonic() };
        let _ = command_event(sq as *mut u8, now);
    }

    // Wake any waiting receivers
    receive_append_wake(sq, &mut []);
    ptr::null_mut()
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_alloc(
    serial_fd: i32,
    serial_fd_type: c_char,
    client_id: i32,
    name: *const c_char,
) -> *mut SerialQueue {
    let fd_type = serial_fd_type as u8;
    let mut name_buf = [0u8; 16];
    if !name.is_null() {
        let mut i = 0usize;
        while i < 15 {
            let b = *(name as *const u8).add(i);
            if b == 0 {
                break;
            }
            name_buf[i] = b;
            i += 1;
        }
    }

    let mut pipe_fds = [-1i32; 2];
    let ret = sys::pipe(pipe_fds.as_mut_ptr());
    if ret != 0 {
        report_errno("init", ret);
        return ptr::null_mut();
    }

    let (receive_seq, rto) = if fd_type == SQT_DEBUGFILE {
        (u64::MAX, PR_NEVER)
    } else {
        (1, MIN_RTO)
    };

    let sq = Box::into_raw(Box::new(SerialQueue {
        pr: UnsafeCell::new(ptr::null_mut()),
        serial_fd,
        serial_fd_type: fd_type,
        client_id,
        name: name_buf,
        pipe_fds,
        tid: UnsafeCell::new(0),
        io: UnsafeCell::new(SqIo {
            input_buf: [0u8; 4096],
            need_sync: 0,
            input_pos: 0,
            last_write_fail_time: 0.0,
        }),
        rx_lock: UnsafeCell::new(PthreadMutex::ZERO),
        rx_cond: UnsafeCell::new(PthreadCond::ZERO),
        rx: UnsafeCell::new(SqReceiver {
            waiting: false,
            queue: VecDeque::with_capacity(32),
            old_receive: Box::new(DebugRing::new()),
        }),
        tx_lock: UnsafeCell::new(PthreadMutex::ZERO),
        tx: UnsafeCell::new(SqTransmit {
            upcoming_queues: Vec::with_capacity(8),
            upcoming_bytes: 0,
            need_kick_clock: MAX_CLOCK,
            min_release_clock: MAX_CLOCK,
        }),
        lock: UnsafeCell::new(PthreadMutex::ZERO),
        core: UnsafeCell::new(SqCore {
            receive_window: 0,
            bittime_adjust: 0.0,
            idle_time: 0.0,
            ce: ClockEstimate::default(),
            last_receive_sent_time: 0.0,
            send_seq: 1,
            receive_seq,
            ignore_nak_seq: 0,
            last_ack_seq: 0,
            retransmit_seq: 0,
            rtt_sample_seq: 0,
            sent_queue: VecDeque::with_capacity(16),
            srtt: 0.0,
            rttvar: 0.0,
            rto,
            ready_queues: Vec::with_capacity(8),
            ready_bytes: 0,
            need_ack_bytes: 0,
            last_ack_bytes: 0,
            notify_queue: VecDeque::with_capacity(16),
            fast_readers_head: ptr::null_mut(),
            old_sent: Box::new(DebugRing::new()),
            bytes_write: 0,
            bytes_read: 0,
            bytes_retransmit: 0,
            bytes_invalid: 0,
        }),
        fast_reader_dispatch_lock: UnsafeCell::new(PthreadMutex::ZERO),
    }));

    let pr = pollreactor_alloc(SQPF_NUM, SQPT_NUM, sq as *mut u8);
    *(*sq).pr.get() = pr;
    pollreactor_add_fd(
        pr,
        SQPF_SERIAL,
        serial_fd,
        input_event as *mut u8,
        if fd_type == SQT_DEBUGFILE { 1 } else { 0 },
    );
    pollreactor_add_fd(pr, SQPF_PIPE, pipe_fds[0], kick_event as *mut u8, 0);
    pollreactor_add_timer(pr, SQPT_RETRANSMIT, retransmit_event as *mut u8);
    pollreactor_add_timer(pr, SQPT_COMMAND, command_event as *mut u8);
    fd_set_non_blocking(serial_fd);
    fd_set_non_blocking(pipe_fds[0]);
    fd_set_non_blocking(pipe_fds[1]);
    if fd_type != SQT_DEBUGFILE {
        sys::configure_mcu_tty_realtime(serial_fd);
    }

    let r_tx = sys::pthread_mutex_init((*sq).tx_lock.get(), ptr::null());
    let r_lk = sys::pthread_mutex_init((*sq).lock.get(), ptr::null());
    let r_rx = sys::pthread_mutex_init((*sq).rx_lock.get(), ptr::null());
    let r_cd = sys::pthread_cond_init((*sq).rx_cond.get(), ptr::null());
    let r_fr = sys::pthread_mutex_init((*sq).fast_reader_dispatch_lock.get(), ptr::null());
    if r_tx != 0 || r_lk != 0 || r_rx != 0 || r_cd != 0 || r_fr != 0 {
        let err = if r_tx != 0 {
            r_tx
        } else if r_lk != 0 {
            r_lk
        } else if r_rx != 0 {
            r_rx
        } else if r_cd != 0 {
            r_cd
        } else {
            r_fr
        };
        report_errno("init", err);
        pollreactor_free(pr);
        sys::close(pipe_fds[0]);
        sys::close(pipe_fds[1]);
        drop(Box::from_raw(sq));
        return ptr::null_mut();
    }

    let r_th = sys::pthread_create(
        (*sq).tid.get(),
        ptr::null(),
        background_thread,
        sq as *mut u8,
    );
    if r_th != 0 {
        report_errno("init", r_th);
        sys::pthread_mutex_destroy((*sq).fast_reader_dispatch_lock.get());
        sys::pthread_cond_destroy((*sq).rx_cond.get());
        sys::pthread_mutex_destroy((*sq).rx_lock.get());
        sys::pthread_mutex_destroy((*sq).lock.get());
        sys::pthread_mutex_destroy((*sq).tx_lock.get());
        pollreactor_free(pr);
        sys::close(pipe_fds[0]);
        sys::close(pipe_fds[1]);
        drop(Box::from_raw(sq));
        return ptr::null_mut();
    }

    sq
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_exit(sq: *mut SerialQueue) {
    if sq.is_null() {
        return;
    }
    let pr = *(*sq).pr.get();
    if pollreactor_is_exit(pr) == 0 {
        pollreactor_do_exit(pr);
        kick_bg_thread(sq);
    }
    let tid = *(*sq).tid.get();
    if tid != 0 {
        let ret = sys::pthread_join(tid, ptr::null_mut());
        if ret != 0 {
            report_errno("pthread_join", ret);
        }
        *(*sq).tid.get() = 0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_free(sq: *mut SerialQueue) {
    if sq.is_null() {
        return;
    }
    let pr = *(*sq).pr.get();
    if pollreactor_is_exit(pr) == 0 || *(*sq).tid.get() != 0 {
        serialqueue_exit(sq);
    }

    sys::pthread_mutex_lock((*sq).lock.get());
    {
        let core = &mut *(*sq).core.get();
        core.sent_queue.clear();
        core.notify_queue.clear();
        for &cq_ptr in core.ready_queues.iter() {
            (*(*cq_ptr).ready.get()).clear();
            *(*cq_ptr).in_ready.get() = false;
        }
        core.ready_queues.clear();

        sys::pthread_mutex_lock((*sq).rx_lock.get());
        (*(*sq).rx.get()).queue.clear();
        sys::pthread_mutex_unlock((*sq).rx_lock.get());

        sys::pthread_mutex_lock((*sq).tx_lock.get());
        {
            let tx = &mut *(*sq).tx.get();
            for &cq_ptr in tx.upcoming_queues.iter() {
                (*(*cq_ptr).upcoming.get()).clear();
                *(*cq_ptr).in_upcoming.get() = false;
            }
            tx.upcoming_queues.clear();
        }
        sys::pthread_mutex_unlock((*sq).tx_lock.get());
    }
    sys::pthread_mutex_unlock((*sq).lock.get());

    pollreactor_free(pr);
    sys::close((*sq).pipe_fds[0]);
    sys::close((*sq).pipe_fds[1]);
    sys::pthread_mutex_destroy((*sq).fast_reader_dispatch_lock.get());
    sys::pthread_cond_destroy((*sq).rx_cond.get());
    sys::pthread_mutex_destroy((*sq).rx_lock.get());
    sys::pthread_mutex_destroy((*sq).lock.get());
    sys::pthread_mutex_destroy((*sq).tx_lock.get());
    drop(Box::from_raw(sq));
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_alloc_commandqueue() -> *mut CommandQueue {
    Box::into_raw(Box::new(CommandQueue {
        ready: UnsafeCell::new(VecDeque::with_capacity(64)),
        in_ready: UnsafeCell::new(false),
        upcoming: UnsafeCell::new(VecDeque::with_capacity(64)),
        in_upcoming: UnsafeCell::new(false),
    }))
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_free_commandqueue(cq: *mut CommandQueue) {
    if cq.is_null() {
        return;
    }
    if !(*(*cq).ready.get()).is_empty() || !(*(*cq).upcoming.get()).is_empty() {
        errorf_str("Memory leak! Can't free non-empty commandqueue");
        return;
    }
    drop(Box::from_raw(cq));
}

pub unsafe fn serialqueue_add_fastreader(sq: *mut SerialQueue, fr: *mut FastReader) {
    if sq.is_null() || fr.is_null() {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    {
        (*fr).next = ptr::null_mut();
        let core = &mut *(*sq).core.get();
        if core.fast_readers_head.is_null() {
            core.fast_readers_head = fr;
        } else {
            let mut cur = core.fast_readers_head;
            while !(*cur).next.is_null() {
                cur = (*cur).next;
            }
            (*cur).next = fr;
        }
    }
    sys::pthread_mutex_unlock((*sq).lock.get());
}

pub unsafe fn serialqueue_rm_fastreader(sq: *mut SerialQueue, fr: *mut FastReader) {
    if sq.is_null() || fr.is_null() {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    {
        let core = &mut *(*sq).core.get();
        let mut prev: *mut FastReader = ptr::null_mut();
        let mut cur = core.fast_readers_head;
        while !cur.is_null() {
            if cur == fr {
                if prev.is_null() {
                    core.fast_readers_head = (*cur).next;
                } else {
                    (*prev).next = (*cur).next;
                }
                (*cur).next = ptr::null_mut();
                break;
            }
            prev = cur;
            cur = (*cur).next;
        }
    }
    sys::pthread_mutex_unlock((*sq).lock.get());

    sys::pthread_mutex_lock((*sq).fast_reader_dispatch_lock.get());
    sys::pthread_mutex_unlock((*sq).fast_reader_dispatch_lock.get());
}

/// Enqueue a batch of `QueueMessage`s onto `cq`, draining `msgs` while preserving
/// `msgs`'s allocated capacity for zero-alloc reuse.
pub unsafe fn serialqueue_send_batch(
    sq: *mut SerialQueue,
    cq: *mut CommandQueue,
    msgs: &mut VecDeque<QueueMessage>,
) {
    if sq.is_null() || cq.is_null() || msgs.is_empty() {
        msgs.clear();
        return;
    }
    const CLOCK_MAX_DIFF: u64 = 3u64 << 29;
    let mut total_len: i32 = 0;
    for qm in msgs.iter_mut() {
        if qm.min_clock.saturating_add(CLOCK_MAX_DIFF) < qm.req_clock
            && qm.req_clock != BACKGROUND_PRIORITY_CLOCK
        {
            qm.min_clock = qm.req_clock - CLOCK_MAX_DIFF;
        }
        total_len += qm.len;
    }
    if total_len == 0 {
        msgs.clear();
        return;
    }
    let min_clock = msgs.front().unwrap().min_clock;

    let mut mustwake = false;
    sys::pthread_mutex_lock((*sq).tx_lock.get());
    {
        let tx = &mut *(*sq).tx.get();
        let upcoming = &mut *(*cq).upcoming.get();
        if upcoming.is_empty() {
            if !*(*cq).in_upcoming.get() {
                *(*cq).in_upcoming.get() = true;
                tx.upcoming_queues.push(cq);
            }
            if min_clock < tx.min_release_clock {
                tx.min_release_clock = min_clock;
            }
            if min_clock < tx.need_kick_clock {
                tx.need_kick_clock = 0;
                mustwake = true;
            }
        }
        while let Some(qm) = msgs.pop_front() {
            upcoming.push_back(qm);
        }
        tx.upcoming_bytes += total_len;
    }
    sys::pthread_mutex_unlock((*sq).tx_lock.get());

    if mustwake {
        kick_bg_thread(sq);
    }
}

/// Enqueue a single `QueueMessage` onto `cq` with zero heap allocations.
pub unsafe fn serialqueue_send_one(
    sq: *mut SerialQueue,
    cq: *mut CommandQueue,
    mut qm: QueueMessage,
) {
    if sq.is_null() || cq.is_null() || qm.len <= 0 {
        return;
    }
    const CLOCK_MAX_DIFF: u64 = 3u64 << 29;
    if qm.min_clock.saturating_add(CLOCK_MAX_DIFF) < qm.req_clock
        && qm.req_clock != BACKGROUND_PRIORITY_CLOCK
    {
        qm.min_clock = qm.req_clock - CLOCK_MAX_DIFF;
    }
    let min_clock = qm.min_clock;
    let len = qm.len;

    let mut mustwake = false;
    sys::pthread_mutex_lock((*sq).tx_lock.get());
    {
        let tx = &mut *(*sq).tx.get();
        let upcoming = &mut *(*cq).upcoming.get();
        if upcoming.is_empty() {
            if !*(*cq).in_upcoming.get() {
                *(*cq).in_upcoming.get() = true;
                tx.upcoming_queues.push(cq);
            }
            if min_clock < tx.min_release_clock {
                tx.min_release_clock = min_clock;
            }
            if min_clock < tx.need_kick_clock {
                tx.need_kick_clock = 0;
                mustwake = true;
            }
        }
        upcoming.push_back(qm);
        tx.upcoming_bytes += len;
    }
    sys::pthread_mutex_unlock((*sq).tx_lock.get());

    if mustwake {
        kick_bg_thread(sq);
    }
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_send(
    sq: *mut SerialQueue,
    cq: *mut CommandQueue,
    msg: *const u8,
    len: i32,
    min_clock: u64,
    req_clock: u64,
    notify_id: u64,
) {
    if sq.is_null() || cq.is_null() || msg.is_null() || len <= 0 {
        return;
    }
    let copy_len = (len as usize).min(MESSAGE_PAYLOAD_MAX);
    let mut qm = empty_queue_message();
    qm.msg[..copy_len].copy_from_slice(slice::from_raw_parts(msg, copy_len));
    qm.len = copy_len as i32;
    qm.min_clock = min_clock;
    qm.req_clock = req_clock;
    qm.notify_id = notify_id;
    serialqueue_send_one(sq, cq, qm);
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_pull(sq: *mut SerialQueue, pqm: *mut PullQueueMessage) {
    if sq.is_null() || pqm.is_null() {
        return;
    }
    let pr = *(*sq).pr.get();
    sys::pthread_mutex_lock((*sq).rx_lock.get());
    loop {
        if !(*(*sq).rx.get()).queue.is_empty() {
            break;
        }
        if pollreactor_is_exit(pr) != 0 {
            (*pqm).len = -1;
            sys::pthread_mutex_unlock((*sq).rx_lock.get());
            return;
        }
        (*(*sq).rx.get()).waiting = true;
        let ret = sys::pthread_cond_wait((*sq).rx_cond.get(), (*sq).rx_lock.get());
        if ret != 0 {
            report_errno("pthread_cond_wait", ret);
        }
    }

    {
        let rx = &mut *(*sq).rx.get();
        let qm = rx.queue.pop_front().unwrap();
        let copy_len = (qm.len.max(0) as usize).min(MESSAGE_MAX);
        ptr::copy_nonoverlapping(
            qm.msg.as_ptr(),
            ptr::addr_of_mut!((*pqm).msg) as *mut u8,
            copy_len,
        );
        (*pqm).len = qm.len;
        (*pqm).sent_time = qm.sent_time;
        (*pqm).receive_time = qm.receive_time;
        (*pqm).notify_id = qm.notify_id;
        if qm.len != 0 {
            rx.old_receive.push(qm);
        }
    }
    sys::pthread_mutex_unlock((*sq).rx_lock.get());
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_set_wire_frequency(sq: *mut SerialQueue, frequency: f64) {
    if sq.is_null() || frequency <= 0.0 {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    {
        let core = &mut *(*sq).core.get();
        if (*sq).serial_fd_type == SQT_CAN {
            core.bittime_adjust = 1.0 / frequency;
        } else {
            core.bittime_adjust = 10.0 / frequency;
        }
    }
    sys::pthread_mutex_unlock((*sq).lock.get());
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_set_receive_window(
    sq: *mut SerialQueue,
    receive_window: i32,
) {
    if sq.is_null() {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    (*(*sq).core.get()).receive_window = receive_window;
    sys::pthread_mutex_unlock((*sq).lock.get());
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_set_clock_est(
    sq: *mut SerialQueue,
    est_freq: f64,
    conv_time: f64,
    conv_clock: u64,
) {
    if sq.is_null() {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    {
        let core = &mut *(*sq).core.get();
        #[allow(unused_unsafe)]
        unsafe {
            clock_fill(&mut core.ce, est_freq, conv_time, conv_clock);
        }
    }
    sys::pthread_mutex_unlock((*sq).lock.get());
}

pub unsafe fn serialqueue_get_clock_est(sq: *mut SerialQueue, ce: *mut ClockEstimate) {
    if sq.is_null() || ce.is_null() {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    *ce = (*(*sq).core.get()).ce;
    sys::pthread_mutex_unlock((*sq).lock.get());
}

struct StackWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Write for StackWriter<'a> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        let avail = self.buf.len().saturating_sub(self.pos);
        let n = bytes.len().min(avail);
        self.buf[self.pos..self.pos + n].copy_from_slice(&bytes[..n]);
        self.pos += n;
        Ok(())
    }
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_get_stats(
    sq: *mut SerialQueue,
    buf: *mut c_char,
    len: i32,
) {
    if sq.is_null() || buf.is_null() || len <= 0 {
        return;
    }
    sys::pthread_mutex_lock((*sq).lock.get());
    sys::pthread_mutex_lock((*sq).tx_lock.get());
    let (
        bytes_write,
        bytes_read,
        bytes_retransmit,
        bytes_invalid,
        send_seq,
        receive_seq,
        retransmit_seq,
        srtt,
        rttvar,
        rto,
        ready_bytes,
        upcoming_bytes,
    ) = {
        let core = &*(*sq).core.get();
        let tx = &*(*sq).tx.get();
        (
            core.bytes_write,
            core.bytes_read,
            core.bytes_retransmit,
            core.bytes_invalid,
            core.send_seq as u32,
            core.receive_seq as u32,
            core.retransmit_seq as u32,
            core.srtt,
            core.rttvar,
            core.rto,
            core.ready_bytes as u32,
            tx.upcoming_bytes as u32,
        )
    };
    sys::pthread_mutex_unlock((*sq).tx_lock.get());
    sys::pthread_mutex_unlock((*sq).lock.get());

    let mut stack = [0u8; 512];
    let formatted_len = {
        let mut w = StackWriter {
            buf: &mut stack,
            pos: 0,
        };
        let _ = write!(
            w,
            "bytes_write={} bytes_read={} bytes_retransmit={} bytes_invalid={} send_seq={} receive_seq={} retransmit_seq={} srtt={:.3} rttvar={:.3} rto={:.3} ready_bytes={} upcoming_bytes={}",
            bytes_write,
            bytes_read,
            bytes_retransmit,
            bytes_invalid,
            send_seq,
            receive_seq,
            retransmit_seq,
            srtt,
            rttvar,
            rto,
            ready_bytes,
            upcoming_bytes
        );
        w.pos
    };

    let max_copy = ((len as usize) - 1).min(formatted_len);
    let dst = buf as *mut u8;
    ptr::copy_nonoverlapping(stack.as_ptr(), dst, max_copy);
    *dst.add(max_copy) = 0;
}

#[no_mangle]
pub unsafe extern "C" fn serialqueue_extract_old(
    sq: *mut SerialQueue,
    sentq: i32,
    q: *mut PullQueueMessage,
    max: i32,
) -> i32 {
    if sq.is_null() {
        return 0;
    }
    if sentq != 0 {
        sys::pthread_mutex_lock((*sq).lock.get());
        let count = (*(*sq).core.get()).old_sent.extract(q, max);
        sys::pthread_mutex_unlock((*sq).lock.get());
        count
    } else {
        sys::pthread_mutex_lock((*sq).rx_lock.get());
        let count = (*(*sq).rx.get()).old_receive.extract(q, max);
        sys::pthread_mutex_unlock((*sq).rx_lock.get());
        count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CStr;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::thread;
    use std::time::Duration;

    extern "C" {
        fn socketpair(domain: i32, ty: i32, protocol: i32, sv: *mut i32) -> i32;
    }

    const AF_UNIX: i32 = 1;
    const SOCK_STREAM: i32 = 1;
    const SOCK_DGRAM: i32 = 2;

    pub(crate) fn build_wire_frame(seq: u8, payload: &[u8]) -> Vec<u8> {
        let len = MESSAGE_MIN + payload.len();
        let mut frame = vec![0u8; len];
        frame[MESSAGE_POS_LEN] = len as u8;
        frame[MESSAGE_POS_SEQ] = MESSAGE_DEST | (seq & MESSAGE_SEQ_MASK);
        frame[MESSAGE_HEADER_SIZE..MESSAGE_HEADER_SIZE + payload.len()].copy_from_slice(payload);
        let crc = crc16_ccitt(&frame[..len - MESSAGE_TRAILER_SIZE]);
        frame[len - MESSAGE_TRAILER_CRC] = (crc >> 8) as u8;
        frame[len - MESSAGE_TRAILER_CRC + 1] = (crc & 0xff) as u8;
        frame[len - MESSAGE_TRAILER_SYNC] = MESSAGE_SYNC;
        frame
    }

    #[test]
    fn test_debugfile_mode_priority_and_31bit_clock_clamp() {
        unsafe {
            let tmp = std::env::temp_dir().join(format!(
                "k2chelper_sq_debug_{}_{}.bin",
                std::process::id(),
                get_monotonic().to_bits()
            ));
            let file = std::fs::OpenOptions::new()
                .create(true)
                .truncate(true)
                .read(true)
                .write(true)
                .open(&tmp)
                .unwrap();
            use std::os::fd::AsRawFd;
            let fd = file.as_raw_fd();

            let sq = serialqueue_alloc(
                fd,
                SQT_DEBUGFILE as c_char,
                0,
                b"sq_debug\0".as_ptr() as *const c_char,
            );
            assert!(!sq.is_null());
            serialqueue_set_wire_frequency(sq, 250_000.0);
            serialqueue_set_clock_est(sq, 10_000_000.0, get_monotonic(), 10_000_000);

            let cq_low = serialqueue_alloc_commandqueue();
            let cq_high = serialqueue_alloc_commandqueue();

            // Test 31-bit clock overflow clamp in serialqueue_send_batch:
            // req_clock far ahead of min_clock=0 must clamp min_clock to req_clock - (3 << 29).
            let far_req = (3u64 << 29) + 500;
            let mut batch = VecDeque::new();
            let mut qm = empty_queue_message();
            qm.len = 2;
            qm.msg[0] = 0x41;
            qm.msg[1] = 0x42;
            qm.min_clock = 0;
            qm.req_clock = far_req;
            batch.push_back(qm);

            // Advance clock estimate beyond far_req so it releases immediately
            serialqueue_set_clock_est(sq, 10_000_000.0, get_monotonic() - 1.0, far_req);

            // Queue lower priority (higher req_clock) before higher priority (lower req_clock)
            let p_low = [0x22u8, 0x33, 0x44];
            let p_high = [0x11u8, 0x99];
            serialqueue_send(sq, cq_low, p_low.as_ptr(), 3, 0, 200, 0);
            serialqueue_send(sq, cq_high, p_high.as_ptr(), 2, 0, 100, 0);
            serialqueue_send_batch(sq, cq_low, &mut batch);
            assert!(batch.is_empty());

            // Wait until written
            let mut stats_buf = [0u8; 256];
            for _ in 0..100 {
                serialqueue_get_stats(sq, stats_buf.as_mut_ptr() as *mut c_char, 256);
                let s = CStr::from_ptr(stats_buf.as_ptr() as *const c_char)
                    .to_str()
                    .unwrap();
                if s.contains("ready_bytes=0 upcoming_bytes=0") && !s.starts_with("bytes_write=0 ")
                {
                    break;
                }
                thread::sleep(Duration::from_millis(2));
            }

            serialqueue_get_stats(sq, stats_buf.as_mut_ptr() as *mut c_char, 256);
            let stats = CStr::from_ptr(stats_buf.as_ptr() as *const c_char)
                .to_str()
                .unwrap();
            assert!(
                stats.contains("receive_seq=4294967295"),
                "unexpected debugfile stats: {stats}"
            );

            serialqueue_exit(sq);
            serialqueue_free_commandqueue(cq_low);
            serialqueue_free_commandqueue(cq_high);
            serialqueue_free(sq);
            drop(file);

            let raw = std::fs::read(&tmp).unwrap();
            let _ = std::fs::remove_file(&tmp);
            assert!(raw.len() >= MESSAGE_MIN + 7);
            let mut need_sync = 0u8;
            let flen = msgblock_check(&mut need_sync, raw.as_ptr(), raw.len() as i32);
            assert!(flen > 0);
            // Inside the frame, p_high (req_clock=100) must precede p_low (req_clock=200)
            // which precedes batch msg (req_clock=far_req).
            let payload = &raw[MESSAGE_HEADER_SIZE..(flen as usize) - MESSAGE_TRAILER_SIZE];
            assert_eq!(payload, &[0x11, 0x99, 0x22, 0x33, 0x44, 0x41, 0x42]);
        }
    }

    #[test]
    fn test_uart_full_duplex_ack_nak_notify_stats_and_extract_old() {
        unsafe {
            let mut sv = [-1i32; 2];
            assert_eq!(socketpair(AF_UNIX, SOCK_STREAM, 0, sv.as_mut_ptr()), 0);
            let host_fd = sv[0];
            let mcu_fd = sv[1];

            let stop = Arc::new(AtomicBool::new(false));
            let stop_mcu = Arc::clone(&stop);

            // Mock MCU thread:
            // - For the 2nd command received, deliberately sends a duplicate ACK first
            //   to trigger host NAK fast-retransmit, verifies retransmit starts with 0x7e,
            //   then ACKs and sends a data response!
            let mcu_thread = thread::spawn(move || {
                let mut rx_buf = Vec::new();
                let mut mcu_seq: u8 = 1;
                let mut injected_nak = false;
                let mut tmp = [0u8; 512];
                while !stop_mcu.load(Ordering::Acquire) {
                    let mut pfd = sys::PollFd {
                        fd: mcu_fd,
                        events: sys::POLLIN,
                        revents: 0,
                    };
                    let prc = sys::poll(&mut pfd, 1, 20);
                    if prc <= 0 {
                        continue;
                    }
                    let n = sys::read(mcu_fd, tmp.as_mut_ptr(), tmp.len());
                    if n <= 0 {
                        break;
                    }
                    rx_buf.extend_from_slice(&tmp[..n as usize]);

                    loop {
                        let mut need_sync = 0u8;
                        let flen = if rx_buf.is_empty() {
                            0
                        } else {
                            msgblock_check(&mut need_sync, rx_buf.as_ptr(), rx_buf.len() as i32)
                        };
                        if flen == 0 {
                            break;
                        }
                        if flen < 0 {
                            let skip = (-flen) as usize;
                            rx_buf.drain(..skip);
                            continue;
                        }
                        let flen = flen as usize;
                        let frame = rx_buf[..flen].to_vec();
                        rx_buf.drain(..flen);

                        let pkt_seq = frame[MESSAGE_POS_SEQ] & MESSAGE_SEQ_MASK;
                        if pkt_seq != (mcu_seq & MESSAGE_SEQ_MASK) {
                            // Re-send current ACK on out-of-seq
                            let ack = build_wire_frame(mcu_seq, &[]);
                            let _ = sys::write(mcu_fd, ack.as_ptr(), ack.len());
                            continue;
                        }

                        if mcu_seq == 2 && !injected_nak {
                            injected_nak = true;
                            // Pretend packet 2 was corrupted: send duplicate ACK for seq 2
                            // plus leading garbage byte to test host resync + bytes_invalid!
                            let mut garbage_and_dup_ack = vec![0xff, 0x00, MESSAGE_SYNC];
                            garbage_and_dup_ack.extend_from_slice(&build_wire_frame(mcu_seq, &[]));
                            let _ = sys::write(
                                mcu_fd,
                                garbage_and_dup_ack.as_ptr(),
                                garbage_and_dup_ack.len(),
                            );
                            continue;
                        }

                        mcu_seq = mcu_seq.wrapping_add(1);
                        let payload =
                            &frame[MESSAGE_HEADER_SIZE..flen - MESSAGE_TRAILER_SIZE];
                        // ACK the block
                        let ack = build_wire_frame(mcu_seq, &[]);
                        let _ = sys::write(mcu_fd, ack.as_ptr(), ack.len());

                        // Also echo a response packet with 0xA5 prefix
                        let mut resp_payload = Vec::with_capacity(payload.len() + 1);
                        resp_payload.push(0xa5);
                        resp_payload.extend_from_slice(payload);
                        let resp = build_wire_frame(mcu_seq, &resp_payload);
                        let _ = sys::write(mcu_fd, resp.as_ptr(), resp.len());
                    }
                }
            });

            let sq = serialqueue_alloc(
                host_fd,
                SQT_UART as c_char,
                0,
                b"sq_uart\0".as_ptr() as *const c_char,
            );
            assert!(!sq.is_null());
            serialqueue_set_wire_frequency(sq, 250_000.0);
            serialqueue_set_receive_window(sq, 192);
            serialqueue_set_clock_est(sq, 1_000_000.0, get_monotonic(), 0);
            let cq = serialqueue_alloc_commandqueue();

            // Send 120 messages sequentially with notify_id to exercise:
            // - notify_queue wake_seq completion
            // - data message pulling
            // - NAK fast-retransmit on msg #2 + invalid byte recovery
            // - >100 messages wrapping old_sent and old_receive DebugRings!
            let total_msgs = 120u64;
            for i in 1..=total_msgs {
                let payload = [(i & 0x7f) as u8, ((i >> 7) & 0x7f) as u8];
                serialqueue_send(sq, cq, payload.as_ptr(), 2, 0, 0, i);

                let mut got_notify = false;
                let mut got_data = false;
                while !(got_notify && got_data) {
                    let mut pqm = PullQueueMessage::default();
                    serialqueue_pull(sq, &mut pqm);
                    assert!(pqm.len >= 0);
                    if pqm.notify_id != 0 {
                        assert_eq!(pqm.notify_id, i);
                        assert_eq!(pqm.len, 0);
                        got_notify = true;
                    } else {
                        assert!(pqm.len > MESSAGE_MIN as i32);
                        let flen = pqm.len as usize;
                        let body = &pqm.msg[MESSAGE_HEADER_SIZE..flen - MESSAGE_TRAILER_SIZE];
                        assert_eq!(body, &[0xa5, payload[0], payload[1]]);
                        got_data = true;
                    }
                }
            }

            // Verify stats string has all 12 required keys and non-zero retransmit + invalid
            let mut stats_buf = [0u8; 512];
            serialqueue_get_stats(sq, stats_buf.as_mut_ptr() as *mut c_char, 512);
            let stats = CStr::from_ptr(stats_buf.as_ptr() as *const c_char)
                .to_str()
                .unwrap();
            for key in [
                "bytes_write=",
                "bytes_read=",
                "bytes_retransmit=",
                "bytes_invalid=",
                "send_seq=",
                "receive_seq=",
                "retransmit_seq=",
                "srtt=",
                "rttvar=",
                "rto=",
                "ready_bytes=",
                "upcoming_bytes=",
            ] {
                assert!(stats.contains(key), "missing {key} in stats: {stats}");
            }
            assert!(!stats.contains("bytes_retransmit=0 "), "expected NAK retransmit: {stats}");
            assert!(!stats.contains("bytes_invalid=0 "), "expected invalid bytes count: {stats}");

            // Verify extract_old returns exact 100 most recent sent & received messages (21..=120)
            let mut old_sent = vec![PullQueueMessage::default(); 128];
            let n_sent = serialqueue_extract_old(sq, 1, old_sent.as_mut_ptr(), 128);
            assert_eq!(n_sent, 100);
            // Second extract immediately after must return 0 (drained)
            assert_eq!(serialqueue_extract_old(sq, 1, old_sent.as_mut_ptr(), 128), 0);

            let mut old_rx = vec![PullQueueMessage::default(); 128];
            let n_rx = serialqueue_extract_old(sq, 0, old_rx.as_mut_ptr(), 128);
            assert_eq!(n_rx, 100);
            for idx in 0..100usize {
                let expected_i = (21 + idx) as u64;
                let flen = old_rx[idx].len as usize;
                let body = &old_rx[idx].msg[MESSAGE_HEADER_SIZE..flen - MESSAGE_TRAILER_SIZE];
                assert_eq!(
                    body,
                    &[0xa5, (expected_i & 0x7f) as u8, ((expected_i >> 7) & 0x7f) as u8]
                );
            }

            // Verify serialqueue_exit unblocks a waiting serialqueue_pull with len == -1
            let sq_addr = sq as usize;
            let puller = thread::spawn(move || {
                let mut pqm = PullQueueMessage::default();
                serialqueue_pull(sq_addr as *mut SerialQueue, &mut pqm);
                pqm.len
            });
            thread::sleep(Duration::from_millis(10));
            serialqueue_exit(sq);
            assert_eq!(puller.join().unwrap(), -1);

            stop.store(true, Ordering::Release);
            sys::close(mcu_fd);
            mcu_thread.join().unwrap();

            serialqueue_free_commandqueue(cq);
            serialqueue_free(sq);
            sys::close(host_fd);
        }
    }

    #[test]
    fn test_socketcan_frame_fragmentation_and_filtering() {
        unsafe {
            let mut sv = [-1i32; 2];
            assert_eq!(socketpair(AF_UNIX, SOCK_DGRAM, 0, sv.as_mut_ptr()), 0);
            let host_fd = sv[0];
            let can_bus_fd = sv[1];
            let client_id = 0x104;

            let sq = serialqueue_alloc(
                host_fd,
                SQT_CAN as c_char,
                client_id,
                b"sq_can\0".as_ptr() as *const c_char,
            );
            assert!(!sq.is_null());
            serialqueue_set_wire_frequency(sq, 1_000_000.0);
            let cq = serialqueue_alloc_commandqueue();

            // Send a 12-byte payload -> 17-byte wire frame -> must fragment into 3 CanFrames (8 + 8 + 1)
            let payload = [1u8, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
            serialqueue_send(sq, cq, payload.as_ptr(), payload.len() as i32, 0, 0, 0);

            let mut reassembled = Vec::new();
            for _ in 0..3 {
                let mut pfd = sys::PollFd {
                    fd: can_bus_fd,
                    events: sys::POLLIN,
                    revents: 0,
                };
                assert!(sys::poll(&mut pfd, 1, 1000) > 0);
                let mut cf = CanFrame::default();
                let n = sys::read(
                    can_bus_fd,
                    (&mut cf as *mut CanFrame) as *mut u8,
                    core::mem::size_of::<CanFrame>(),
                );
                assert_eq!(n, 16);
                assert_eq!(cf.can_id, client_id as u32);
                reassembled.extend_from_slice(&cf.data[..cf.can_dlc as usize]);
            }
            assert_eq!(reassembled.len(), 17);
            let mut need_sync = 0u8;
            assert_eq!(
                msgblock_check(&mut need_sync, reassembled.as_ptr(), 17),
                17
            );

            // Inject an unrelated CAN ID (must be ignored) followed by client_id + 1 frames
            let mut wrong_cf = CanFrame::default();
            wrong_cf.can_id = 0x777;
            wrong_cf.can_dlc = 8;
            wrong_cf.data = [0xff; 8];
            let _ = sys::write(
                can_bus_fd,
                (&wrong_cf as *const CanFrame) as *const u8,
                16,
            );

            let rx_wire = build_wire_frame(2, &[0x42, 0x43, 0x44, 0x45, 0x46]);
            for chunk in rx_wire.chunks(8) {
                let mut cf = CanFrame::default();
                cf.can_id = (client_id + 1) as u32;
                cf.can_dlc = chunk.len() as u8;
                cf.data[..chunk.len()].copy_from_slice(chunk);
                let _ = sys::write(can_bus_fd, (&cf as *const CanFrame) as *const u8, 16);
            }

            let mut pqm = PullQueueMessage::default();
            serialqueue_pull(sq, &mut pqm);
            assert_eq!(pqm.len, rx_wire.len() as i32);
            assert_eq!(
                &pqm.msg[MESSAGE_HEADER_SIZE..(pqm.len as usize) - MESSAGE_TRAILER_SIZE],
                &[0x42, 0x43, 0x44, 0x45, 0x46]
            );

            serialqueue_exit(sq);
            serialqueue_free_commandqueue(cq);
            serialqueue_free(sq);
            sys::close(can_bus_fd);
            sys::close(host_fd);
        }
    }
}

