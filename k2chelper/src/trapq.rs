//! Zero-allocation contiguous ring-buffered trapezoidal / cubic (S-curve ready)
//! movement queue (`trapq`).
//!
//! Replaces Klipper's per-move `malloc`/`free` doubly-linked lists in `trapq.c`
//! with two power-of-two ring buffers (`moves` and `history`), eliminating heap
//! traffic in steady state while remaining 100% bit-exact with upstream C
//! (including the `0001-upstream-cherrypicks.patch` `tail_sentinel` skip fix in
//! `trapq_extract_old`).

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;
use core::ffi::c_int;

pub const NEVER_TIME: f64 = 9_999_999_999_999_999.9;
pub const MAX_NULL_MOVE: f64 = 1.0;

const INITIAL_MOVES_CAP: usize = 256;
const INITIAL_HIST_CAP: usize = 512;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coord {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Coord {
    #[inline(always)]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline(always)]
    pub fn axis(&self, idx: usize) -> f64 {
        match idx {
            0 => self.x,
            1 => self.y,
            _ => self.z,
        }
    }

    #[inline(always)]
    pub fn axis_const<const AXIS: usize>(&self) -> f64 {
        match AXIS {
            0 => self.x,
            1 => self.y,
            _ => self.z,
        }
    }

    #[inline(always)]
    pub fn set_axis(&mut self, idx: usize, val: f64) {
        match idx {
            0 => self.x = val,
            1 => self.y = val,
            _ => self.z = val,
        }
    }
}

/// Contiguous move segment supporting both Stage-1 trapezoidal velocity
/// (`c3 == 0.0`, `d(t) = (c1 + c2 * t) * t`) and Stage-2 constant-jerk S-curve
/// (`d(t) = (c1 + (c2 + c3 * t) * t) * t`, where `c1 = start_v`,
/// `c2 = 0.5 * start_accel`, `c3 = (1/6) * jerk`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MoveSeg {
    pub print_time: f64,
    pub move_t: f64,
    pub c1: f64,
    pub c2: f64,
    pub c3: f64,
    pub start_pos: Coord,
    pub axes_r: Coord,
}

const _: () = assert!(core::mem::size_of::<MoveSeg>() == 11 * 8);

impl MoveSeg {
    pub const HEAD_SENTINEL: Self = Self {
        print_time: -1.0,
        move_t: 0.0,
        c1: 0.0,
        c2: 0.0,
        c3: 0.0,
        start_pos: Coord::new(0.0, 0.0, 0.0),
        axes_r: Coord::new(0.0, 0.0, 0.0),
    };

    pub const TAIL_SENTINEL_INIT: Self = Self {
        print_time: NEVER_TIME,
        move_t: NEVER_TIME,
        c1: 0.0,
        c2: 0.0,
        c3: 0.0,
        start_pos: Coord::new(0.0, 0.0, 0.0),
        axes_r: Coord::new(0.0, 0.0, 0.0),
    };

    #[inline(always)]
    pub fn is_moving(&self) -> bool {
        self.c1 != 0.0 || self.c2 != 0.0 || self.c3 != 0.0
    }

    #[inline(always)]
    pub fn get_distance_trap(&self, move_time: f64) -> f64 {
        (self.c1 + self.c2 * move_time) * move_time
    }

    #[inline(always)]
    pub fn get_distance(&self, move_time: f64) -> f64 {
        if self.c3 == 0.0 {
            (self.c1 + self.c2 * move_time) * move_time
        } else {
            (self.c1 + (self.c2 + self.c3 * move_time) * move_time) * move_time
        }
    }

    #[inline(always)]
    pub fn get_coord_trap(&self, move_time: f64) -> Coord {
        let move_dist = self.get_distance_trap(move_time);
        Coord {
            x: self.start_pos.x + self.axes_r.x * move_dist,
            y: self.start_pos.y + self.axes_r.y * move_dist,
            z: self.start_pos.z + self.axes_r.z * move_dist,
        }
    }

    #[inline(always)]
    pub fn get_coord(&self, move_time: f64) -> Coord {
        let move_dist = self.get_distance(move_time);
        Coord {
            x: self.start_pos.x + self.axes_r.x * move_dist,
            y: self.start_pos.y + self.axes_r.y * move_dist,
            z: self.start_pos.z + self.axes_r.z * move_dist,
        }
    }

    #[inline(always)]
    pub fn get_axis_const<const AXIS: usize, const CUBIC: bool>(&self, move_time: f64) -> f64 {
        let move_dist = if CUBIC {
            self.get_distance(move_time)
        } else {
            self.get_distance_trap(move_time)
        };
        self.start_pos.axis_const::<AXIS>() + self.axes_r.axis_const::<AXIS>() * move_dist
    }

    #[inline(always)]
    pub fn get_axis(&self, axis_idx: usize, move_time: f64) -> f64 {
        let move_dist = self.get_distance(move_time);
        self.start_pos.axis(axis_idx) + self.axes_r.axis(axis_idx) * move_dist
    }
}

/// CFFI struct matching `struct pull_move` in `chelper/__init__.py`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PullMove {
    pub print_time: f64,
    pub move_t: f64,
    pub start_v: f64,
    pub accel: f64,
    pub start_x: f64,
    pub start_y: f64,
    pub start_z: f64,
    pub x_r: f64,
    pub y_r: f64,
    pub z_r: f64,
}

#[inline(always)]
fn to_pull_move(m: &MoveSeg) -> PullMove {
    PullMove {
        print_time: m.print_time,
        move_t: m.move_t,
        start_v: m.c1,
        accel: 2.0 * m.c2,
        start_x: m.start_pos.x,
        start_y: m.start_pos.y,
        start_z: m.start_pos.z,
        x_r: m.axes_r.x,
        y_r: m.axes_r.y,
        z_r: m.axes_r.z,
    }
}

/// Power-of-two circular buffer of `MoveSeg` with zero steady-state allocations.
#[derive(Clone, Debug)]
struct MoveRing {
    buf: Vec<MoveSeg>,
    head: usize,
    len: usize,
    mask: usize,
}

impl MoveRing {
    fn with_capacity(cap: usize) -> Self {
        debug_assert!(cap.is_power_of_two() && cap >= 4);
        Self {
            buf: vec![MoveSeg::default(); cap],
            head: 0,
            len: 0,
            mask: cap - 1,
        }
    }

    #[inline(always)]
    fn len(&self) -> usize {
        self.len
    }

    #[inline(always)]
    fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline(always)]
    fn get(&self, logical_idx: usize) -> &MoveSeg {
        debug_assert!(logical_idx < self.len);
        debug_assert!(self.mask + 1 == self.buf.len());
        let phys = (self.head.wrapping_add(logical_idx)) & self.mask;
        unsafe { self.buf.get_unchecked(phys) }
    }

    #[inline(always)]
    fn get_mut(&mut self, logical_idx: usize) -> &mut MoveSeg {
        debug_assert!(logical_idx < self.len);
        debug_assert!(self.mask + 1 == self.buf.len());
        let phys = (self.head.wrapping_add(logical_idx)) & self.mask;
        unsafe { self.buf.get_unchecked_mut(phys) }
    }

    #[inline(always)]
    fn reserve(&mut self, additional: usize) {
        let cap = self.mask + 1;
        if self.len + additional > cap {
            self.grow(additional);
        }
    }

    #[cold]
    fn grow(&mut self, additional: usize) {
        let old_cap = self.mask + 1;
        let new_cap = (old_cap * 2).max((self.len + additional).next_power_of_two());
        let mut new_buf = vec![MoveSeg::default(); new_cap];
        for i in 0..self.len {
            new_buf[i] = self.buf[(self.head + i) & self.mask];
        }
        self.buf = new_buf;
        self.head = 0;
        self.mask = new_cap - 1;
    }

    #[inline(always)]
    fn push_back(&mut self, seg: MoveSeg) {
        self.reserve(1);
        let phys = (self.head + self.len) & self.mask;
        self.buf[phys] = seg;
        self.len += 1;
    }

    #[inline(always)]
    fn pop_front(&mut self) -> MoveSeg {
        debug_assert!(self.len > 0);
        let seg = self.buf[self.head];
        self.head = (self.head + 1) & self.mask;
        self.len -= 1;
        seg
    }

    #[inline(always)]
    fn pop_back(&mut self) -> MoveSeg {
        debug_assert!(self.len > 0);
        self.len -= 1;
        let phys = (self.head + self.len) & self.mask;
        self.buf[phys]
    }

    #[inline(always)]
    fn maybe_shrink(&mut self, max_burst_cap: usize, steady_cap: usize) {
        let cap = self.mask + 1;
        if cap > max_burst_cap && self.len <= steady_cap / 4 {
            self.shrink_to(steady_cap);
        }
    }

    #[cold]
    fn shrink_to(&mut self, new_cap: usize) {
        debug_assert!(new_cap.is_power_of_two() && new_cap >= self.len.max(4));
        let mut new_buf = vec![MoveSeg::default(); new_cap];
        for i in 0..self.len {
            new_buf[i] = self.buf[(self.head + i) & self.mask];
        }
        self.buf = new_buf;
        self.head = 0;
        self.mask = new_cap - 1;
    }
}

/// Contiguous zero-alloc movement queue.
///
/// Layout invariants:
/// - `moves` ALWAYS has `len >= 2`:
///   - `moves.get(0)` is `head_sentinel` (`print_time = -1.0, move_t = 0.0`).
///   - `moves.get(1 .. len - 1)` are active moves in chronological order.
///   - `moves.get(len - 1)` is `tail_sentinel` (`move_t = NEVER_TIME`).
/// - `history` stores finalized moves in chronological order (`0` = oldest,
///   `history.len() - 1` = newest / `latest`).
#[derive(Clone, Debug)]
pub struct TrapQ {
    moves: MoveRing,
    history: MoveRing,
    has_cubic: bool,
}

/// Cursor referencing either an indexed move inside a `TrapQ` or a standalone
/// dummy move (used by `itersolve_calc_position_from_coord`, `input_shaper`,
/// and `dual_carriage`).
#[derive(Clone, Copy, Debug)]
pub struct MoveCursor<'a> {
    pub m: &'a MoveSeg,
    pub tq: Option<(&'a TrapQ, usize)>,
}

impl<'a> MoveCursor<'a> {
    #[inline(always)]
    pub fn from_trapq(tq: &'a TrapQ, pos: usize) -> Self {
        Self {
            m: tq.move_at(pos),
            tq: Some((tq, pos)),
        }
    }

    #[inline(always)]
    pub fn dummy(m: &'a MoveSeg) -> Self {
        Self { m, tq: None }
    }
}

/// Cold-path backward iterator across the `moves -> history` boundary when a
/// shaper pulse or pressure-advance smoothing window reaches past the oldest
/// unfinalized move in `moves`.
pub struct HistoryBackCursor<'a> {
    tq: Option<&'a TrapQ>,
    hist_rem: usize,
    next_print_time: f64,
    next_start_pos: Coord,
    pending_hist: Option<MoveSeg>,
    stopped_at_marker: bool,
}

impl<'a> HistoryBackCursor<'a> {
    #[inline]
    pub fn new(tq: Option<&'a TrapQ>, earliest_active: &MoveSeg) -> Self {
        let hist_rem = match tq {
            Some(q) => q.history_len(),
            None => 0,
        };
        Self {
            tq,
            hist_rem,
            next_print_time: earliest_active.print_time,
            next_start_pos: earliest_active.start_pos,
            pending_hist: None,
            stopped_at_marker: false,
        }
    }

    /// Yield the immediately preceding move segment (synthesizing any finalized
    /// null-move stationary gap or clamping at a stationary pre-history hold).
    #[cold]
    #[inline(never)]
    pub fn prev_seg(&mut self, remaining_neg_t: f64) -> MoveSeg {
        if let Some(seg) = self.pending_hist.take() {
            self.next_print_time = seg.print_time;
            self.next_start_pos = seg.start_pos;
            return seg;
        }

        if !self.stopped_at_marker {
            if let Some(tq) = self.tq {
                while self.hist_rem > 0 {
                    self.hist_rem -= 1;
                    let h = *tq.history_at(self.hist_rem);
                    let h_end = h.print_time + h.move_t;
                    if h_end > self.next_print_time + 1e-12 {
                        continue;
                    }
                    // A zero-duration zero-velocity entry in `history` is a
                    // `trapq_set_position` coordinate reset marker (e.g. G92);
                    // do not integrate across pre-reset coordinates.
                    if h.move_t == 0.0 && !h.is_moving() {
                        self.stopped_at_marker = true;
                        let gap = self.next_print_time - h.print_time;
                        if gap > 1e-12 {
                            self.next_print_time = h.print_time;
                            return MoveSeg {
                                print_time: h.print_time,
                                move_t: gap,
                                start_pos: self.next_start_pos,
                                ..MoveSeg::default()
                            };
                        }
                        break;
                    }
                    let gap = self.next_print_time - h_end;
                    if gap > 1e-12 {
                        let gap_seg = MoveSeg {
                            print_time: h_end,
                            move_t: gap,
                            start_pos: self.next_start_pos,
                            ..MoveSeg::default()
                        };
                        self.pending_hist = Some(h);
                        return gap_seg;
                    }
                    self.next_print_time = h.print_time;
                    self.next_start_pos = h.start_pos;
                    return h;
                }
            }
        }

        // Pre-history stationary hold: keep finite `move_t` (~1s or `-remaining_neg_t`)
        // to avoid catastrophic f64 precision loss when integrating `[start, move_t]`.
        let hold_t = if -remaining_neg_t > MAX_NULL_MOVE {
            -remaining_neg_t
        } else {
            MAX_NULL_MOVE
        };
        let pt = self.next_print_time - hold_t;
        self.next_print_time = pt;
        MoveSeg {
            print_time: pt,
            move_t: hold_t,
            start_pos: self.next_start_pos,
            ..MoveSeg::default()
        }
    }
}

impl Default for TrapQ {
    fn default() -> Self {
        Self::new()
    }
}

impl TrapQ {
    pub fn new() -> Self {
        let mut moves = MoveRing::with_capacity(INITIAL_MOVES_CAP);
        moves.push_back(MoveSeg::HEAD_SENTINEL);
        moves.push_back(MoveSeg::TAIL_SENTINEL_INIT);
        let history = MoveRing::with_capacity(INITIAL_HIST_CAP);
        Self {
            moves,
            history,
            has_cubic: false,
        }
    }

    #[inline(always)]
    pub fn has_cubic(&self) -> bool {
        self.has_cubic
    }

    /// Raw ring view `(base_ptr, head, mask, len)` for zero-bounds-check hot loops.
    #[inline(always)]
    pub fn moves_raw_ring(&self) -> (*const MoveSeg, usize, usize, usize) {
        (
            self.moves.buf.as_ptr(),
            self.moves.head,
            self.moves.mask,
            self.moves.len,
        )
    }

    #[inline(always)]
    pub fn moves_len(&self) -> usize {
        self.moves.len()
    }

    #[inline(always)]
    pub fn move_at(&self, logical_idx: usize) -> &MoveSeg {
        self.moves.get(logical_idx)
    }

    #[inline(always)]
    pub fn history_len(&self) -> usize {
        self.history.len()
    }

    /// Access history move in chronological order (`0` = oldest, `history_len() - 1` = newest).
    #[inline(always)]
    pub fn history_at(&self, logical_idx: usize) -> &MoveSeg {
        self.history.get(logical_idx)
    }

    /// Mirrors `trapq_check_sentinels` in `trapq.c`.
    #[inline]
    pub fn check_sentinels(&mut self) {
        let tail_idx = self.moves.len() - 1;
        if self.moves.get(tail_idx).print_time != 0.0 {
            return;
        }
        if tail_idx == 1 {
            // Only head_sentinel and tail_sentinel present
            self.moves.get_mut(1).print_time = NEVER_TIME;
            return;
        }
        let prev = *self.moves.get(tail_idx - 1);
        let tail_pt = prev.print_time + prev.move_t;
        let tail_pos = prev.get_coord(prev.move_t);
        let tail = self.moves.get_mut(tail_idx);
        tail.print_time = tail_pt;
        tail.start_pos = tail_pos;
    }

    /// Mirrors `trapq_add_move` in `trapq.c` (supports arbitrary `MoveSeg`,
    /// including Stage-2 cubic `c3 != 0.0` S-curve segments).
    #[inline]
    pub fn add_move(&mut self, m: MoveSeg) {
        if m.c3 != 0.0 {
            self.has_cubic = true;
        }
        self.moves.reserve(2);
        let tail_idx = self.moves.len() - 1;
        let mut tail_sentinel = *self.moves.get(tail_idx);
        let prev = *self.moves.get(tail_idx - 1);

        let mut insert_idx = tail_idx;
        if prev.print_time + prev.move_t < m.print_time {
            let null_pt = if prev.print_time <= 0.0 && m.print_time > MAX_NULL_MOVE {
                m.print_time - MAX_NULL_MOVE
            } else {
                prev.print_time + prev.move_t
            };
            let null_move = MoveSeg {
                print_time: null_pt,
                move_t: m.print_time - null_pt,
                c1: 0.0,
                c2: 0.0,
                c3: 0.0,
                start_pos: m.start_pos,
                axes_r: Coord::new(0.0, 0.0, 0.0),
            };
            *self.moves.get_mut(insert_idx) = null_move;
            self.moves.push_back(MoveSeg::default());
            insert_idx += 1;
        }

        *self.moves.get_mut(insert_idx) = m;
        tail_sentinel.print_time = 0.0;
        self.moves.push_back(tail_sentinel);
    }

    /// Bulk-append `segs` (skipping zero-duration entries) with a single ring capacity
    /// reservation and a single `tail_sentinel` update, producing bit-for-bit identical
    /// `moves` ring state to calling `add_move` on each segment individually.
    #[inline]
    pub fn append_segs(&mut self, segs: &[MoveSeg]) {
        if segs.is_empty() {
            return;
        }
        self.moves.reserve(segs.len() * 2 + 1);
        let tail_idx = self.moves.len() - 1;
        let mut tail_sentinel = *self.moves.get(tail_idx);
        let mut prev = *self.moves.get(tail_idx - 1);
        let mut did_append = false;

        for &m in segs {
            if m.move_t == 0.0 {
                continue;
            }
            if m.c3 != 0.0 {
                self.has_cubic = true;
            }
            if prev.print_time + prev.move_t < m.print_time {
                let null_pt = if prev.print_time <= 0.0 && m.print_time > MAX_NULL_MOVE {
                    m.print_time - MAX_NULL_MOVE
                } else {
                    prev.print_time + prev.move_t
                };
                let null_move = MoveSeg {
                    print_time: null_pt,
                    move_t: m.print_time - null_pt,
                    c1: 0.0,
                    c2: 0.0,
                    c3: 0.0,
                    start_pos: m.start_pos,
                    axes_r: Coord::new(0.0, 0.0, 0.0),
                };
                if did_append {
                    self.moves.push_back(null_move);
                } else {
                    *self.moves.get_mut(tail_idx) = null_move;
                    did_append = true;
                }
            }
            if did_append {
                self.moves.push_back(m);
            } else {
                *self.moves.get_mut(tail_idx) = m;
                did_append = true;
            }
            prev = m;
        }

        if did_append {
            tail_sentinel.print_time = 0.0;
            self.moves.push_back(tail_sentinel);
        }
    }

    /// Mirrors `trapq_append` in `trapq.c`.
    #[allow(clippy::too_many_arguments)]
    pub fn append(
        &mut self,
        mut print_time: f64,
        accel_t: f64,
        cruise_t: f64,
        decel_t: f64,
        start_pos_x: f64,
        start_pos_y: f64,
        start_pos_z: f64,
        axes_r_x: f64,
        axes_r_y: f64,
        axes_r_z: f64,
        start_v: f64,
        cruise_v: f64,
        accel: f64,
    ) {
        let mut start_pos = Coord::new(start_pos_x, start_pos_y, start_pos_z);
        let axes_r = Coord::new(axes_r_x, axes_r_y, axes_r_z);
        let mut segs = [MoveSeg::default(); 3];
        let mut n = 0usize;

        if accel_t != 0.0 {
            let m = MoveSeg {
                print_time,
                move_t: accel_t,
                c1: start_v,
                c2: 0.5 * accel,
                c3: 0.0,
                start_pos,
                axes_r,
            };
            segs[n] = m;
            n += 1;
            print_time += accel_t;
            start_pos = m.get_coord_trap(accel_t);
        }
        if cruise_t != 0.0 {
            let m = MoveSeg {
                print_time,
                move_t: cruise_t,
                c1: cruise_v,
                c2: 0.0,
                c3: 0.0,
                start_pos,
                axes_r,
            };
            segs[n] = m;
            n += 1;
            print_time += cruise_t;
            start_pos = m.get_coord_trap(cruise_t);
        }
        if decel_t != 0.0 {
            let m = MoveSeg {
                print_time,
                move_t: decel_t,
                c1: cruise_v,
                c2: -0.5 * accel,
                c3: 0.0,
                start_pos,
                axes_r,
            };
            segs[n] = m;
            n += 1;
        }
        if n != 0 {
            self.append_segs(&segs[..n]);
        }
    }

    /// Mirrors `trapq_finalize_moves` in `trapq.c`.
    pub fn finalize_moves(&mut self, print_time: f64, clear_history_time: f64) {
        loop {
            if self.moves.len() == 2 {
                // m == tail_sentinel
                self.moves.get_mut(1).print_time = NEVER_TIME;
                break;
            }
            let m = *self.moves.get(1);
            if m.print_time + m.move_t > print_time {
                break;
            }
            // Pop logical index 1 in O(1) by advancing head and placing HEAD_SENTINEL at new 0
            let _ = self.moves.pop_front();
            *self.moves.get_mut(0) = MoveSeg::HEAD_SENTINEL;
            if m.is_moving() {
                self.history.push_back(m);
            }
        }

        if self.history.is_empty() {
            return;
        }
        // Keep at least `latest` (the newest entry at `history.len() - 1`)
        while self.history.len() > 1 {
            let oldest = self.history.get(0);
            if oldest.print_time + oldest.move_t > clear_history_time {
                break;
            }
            let _ = self.history.pop_front();
        }
        self.moves.maybe_shrink(8_192, 4_096);
        self.history.maybe_shrink(16_384, 8_192);
    }

    /// Mirrors `trapq_set_position` in `trapq.c`.
    pub fn set_position(&mut self, print_time: f64, pos_x: f64, pos_y: f64, pos_z: f64) {
        self.finalize_moves(NEVER_TIME, 0.0);

        while !self.history.is_empty() {
            let newest_idx = self.history.len() - 1;
            let m = self.history.get_mut(newest_idx);
            if m.print_time < print_time {
                if m.print_time + m.move_t > print_time {
                    m.move_t = print_time - m.print_time;
                }
                break;
            }
            let _ = self.history.pop_back();
        }

        let marker = MoveSeg {
            print_time,
            move_t: 0.0,
            c1: 0.0,
            c2: 0.0,
            c3: 0.0,
            start_pos: Coord::new(pos_x, pos_y, pos_z),
            axes_r: Coord::new(0.0, 0.0, 0.0),
        };
        self.history.push_back(marker);
    }

    /// Mirrors `trapq_extract_old` in `trapq.c` INCLUDING the upstream cherry-pick
    /// skipping `tail_sentinel`.
    pub unsafe fn extract_old(
        &self,
        p: *mut PullMove,
        max: c_int,
        start_time: f64,
        end_time: f64,
    ) -> c_int {
        if max <= 0 || p.is_null() {
            return 0;
        }
        let max_usize = max as usize;
        let mut res: usize = 0;

        // Iterate `moves` in reverse, skipping `tail_sentinel` at `moves.len() - 1`.
        let tail_idx = self.moves.len() - 1;
        let mut idx = tail_idx;
        while idx > 0 {
            idx -= 1;
            let m = self.moves.get(idx);
            if start_time >= m.print_time + m.move_t || res >= max_usize {
                break;
            }
            if end_time <= m.print_time || !m.is_moving() {
                continue;
            }
            *p.add(res) = to_pull_move(m);
            res += 1;
        }

        // Iterate `history` from newest (`history.len() - 1`) to oldest (`0`).
        let mut h_idx = self.history.len();
        while h_idx > 0 {
            h_idx -= 1;
            let m = self.history.get(h_idx);
            if start_time >= m.print_time + m.move_t || res >= max_usize {
                break;
            }
            if end_time <= m.print_time {
                continue;
            }
            *p.add(res) = to_pull_move(m);
            res += 1;
        }

        res as c_int
    }

    /// Integrate signed `X`-axis displacement (`ext_trapq` filament travel in mm) across
    /// `[start_time, end_time]` over both `history` and active `moves`, and return
    /// `(signed_dx, queued_horizon_end_time)` with zero heap allocations.
    pub fn integrate_axis_x(&self, start_time: f64, end_time: f64) -> (f64, f64) {
        let mut horizon_end = 0.0_f64;
        let tail_idx = self.moves.len().saturating_sub(1);
        if tail_idx > 1 {
            let last_m = self.moves.get(tail_idx - 1);
            let mend = last_m.print_time + last_m.move_t;
            if mend > horizon_end && mend < NEVER_TIME * 0.5 {
                horizon_end = mend;
            }
        }
        if !self.history.is_empty() {
            let last_h = self.history.get(self.history.len() - 1);
            let hend = last_h.print_time + last_h.move_t;
            if hend > horizon_end && hend < NEVER_TIME * 0.5 {
                horizon_end = hend;
            }
        }
        if !(end_time > start_time) {
            return (0.0, horizon_end);
        }

        let mut net_dx = 0.0_f64;
        for idx in 1..tail_idx {
            let m = self.moves.get(idx);
            let m_start = m.print_time;
            if m_start >= end_time {
                break;
            }
            let m_end = m_start + m.move_t;
            if m_end <= start_time || !m.is_moving() || m.axes_r.x == 0.0 {
                continue;
            }
            let t0 = if start_time > m_start {
                start_time - m_start
            } else {
                0.0
            };
            let t1 = if end_time < m_end {
                end_time - m_start
            } else {
                m.move_t
            };
            if t1 > t0 {
                net_dx += m.axes_r.x * (m.get_distance(t1) - m.get_distance(t0));
            }
        }

        let mut h_idx = self.history.len();
        while h_idx > 0 {
            h_idx -= 1;
            let m = self.history.get(h_idx);
            let m_end = m.print_time + m.move_t;
            if m_end <= start_time {
                break;
            }
            if m.print_time >= end_time || !m.is_moving() || m.axes_r.x == 0.0 {
                continue;
            }
            let t0 = if start_time > m.print_time {
                start_time - m.print_time
            } else {
                0.0
            };
            let t1 = if end_time < m_end {
                end_time - m.print_time
            } else {
                m.move_t
            };
            if t1 > t0 {
                net_dx += m.axes_r.x * (m.get_distance(t1) - m.get_distance(t0));
            }
        }

        (net_dx, horizon_end)
    }

    /// Return `true` if any moving segment overlapping `[start_time, end_time]` (across both
    /// active `moves` and `history`) commands a negative retraction (`axes_r.x < 0`) OR a peak
    /// filament speed exceeding `max_normal_e_vel` (e.g., pure `40 mm/s` unretract bursts).
    pub fn has_retract_or_burst_x(
        &self,
        start_time: f64,
        end_time: f64,
        max_normal_e_vel: f64,
    ) -> bool {
        if !(end_time > start_time) {
            return false;
        }
        let seg_is_transient = |m: &MoveSeg| -> bool {
            if !m.is_moving() || m.axes_r.x == 0.0 {
                return false;
            }
            if m.axes_r.x < 0.0 {
                return true;
            }
            let ax = m.axes_r.x.abs();
            let v0 = (m.c1 * ax).abs();
            let v1 = ((m.c1 + (2.0 * m.c2 + 3.0 * m.c3 * m.move_t) * m.move_t) * ax).abs();
            let mut v_peak = v0.max(v1);
            if m.c3 != 0.0 {
                let t_crit = -m.c2 / (3.0 * m.c3);
                if t_crit > 0.0 && t_crit < m.move_t {
                    let vm = ((m.c1 + (2.0 * m.c2 + 3.0 * m.c3 * t_crit) * t_crit) * ax).abs();
                    v_peak = v_peak.max(vm);
                }
            }
            v_peak > max_normal_e_vel
        };

        let tail_idx = self.moves.len().saturating_sub(1);
        for idx in 1..tail_idx {
            let m = self.moves.get(idx);
            let m_start = m.print_time;
            if m_start >= end_time {
                break;
            }
            let m_end = m_start + m.move_t;
            if m_end <= start_time {
                continue;
            }
            if seg_is_transient(m) {
                return true;
            }
        }

        let mut h_idx = self.history.len();
        while h_idx > 0 {
            h_idx -= 1;
            let m = self.history.get(h_idx);
            let m_end = m.print_time + m.move_t;
            if m_end <= start_time {
                break;
            }
            if m.print_time >= end_time {
                continue;
            }
            if seg_is_transient(m) {
                return true;
            }
        }
        false
    }
}

/// Update `TrapQ` sentinels before step generation.
#[inline]
pub fn trapq_check_sentinels(tq: *mut TrapQ) {
    if !tq.is_null() {
        unsafe {
            (*tq).check_sentinels();
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn trapq_alloc() -> *mut TrapQ {
    Box::into_raw(Box::new(TrapQ::new()))
}

#[no_mangle]
pub unsafe extern "C" fn trapq_free(tq: *mut TrapQ) {
    if !tq.is_null() {
        drop(Box::from_raw(tq));
    }
}

#[no_mangle]
pub unsafe extern "C" fn trapq_append(
    tq: *mut TrapQ,
    print_time: f64,
    accel_t: f64,
    cruise_t: f64,
    decel_t: f64,
    start_pos_x: f64,
    start_pos_y: f64,
    start_pos_z: f64,
    axes_r_x: f64,
    axes_r_y: f64,
    axes_r_z: f64,
    start_v: f64,
    cruise_v: f64,
    accel: f64,
) {
    if !tq.is_null() {
        (*tq).append(
            print_time,
            accel_t,
            cruise_t,
            decel_t,
            start_pos_x,
            start_pos_y,
            start_pos_z,
            axes_r_x,
            axes_r_y,
            axes_r_z,
            start_v,
            cruise_v,
            accel,
        );
    }
}

#[no_mangle]
pub unsafe extern "C" fn trapq_append_segs(
    tq: *mut TrapQ,
    segs: *const MoveSeg,
    count: c_int,
) {
    if !tq.is_null() && !segs.is_null() && count > 0 {
        let slice = core::slice::from_raw_parts(segs, count as usize);
        (*tq).append_segs(slice);
    }
}

#[no_mangle]
pub unsafe extern "C" fn trapq_finalize_moves(
    tq: *mut TrapQ,
    print_time: f64,
    clear_history_time: f64,
) {
    if !tq.is_null() {
        (*tq).finalize_moves(print_time, clear_history_time);
    }
}

#[no_mangle]
pub unsafe extern "C" fn trapq_set_position(
    tq: *mut TrapQ,
    print_time: f64,
    pos_x: f64,
    pos_y: f64,
    pos_z: f64,
) {
    if !tq.is_null() {
        (*tq).set_position(print_time, pos_x, pos_y, pos_z);
    }
}

#[no_mangle]
pub unsafe extern "C" fn trapq_extract_old(
    tq: *mut TrapQ,
    p: *mut PullMove,
    max: c_int,
    start_time: f64,
    end_time: f64,
) -> c_int {
    if tq.is_null() {
        return 0;
    }
    (*tq).extract_old(p, max, start_time, end_time)
}

#[no_mangle]
pub unsafe extern "C" fn trapq_integrate_axis_x(
    tq: *mut TrapQ,
    start_time: f64,
    end_time: f64,
    out_horizon_end: *mut f64,
) -> f64 {
    if tq.is_null() {
        if !out_horizon_end.is_null() {
            *out_horizon_end = 0.0;
        }
        return 0.0;
    }
    let (dx, horizon) = (*tq).integrate_axis_x(start_time, end_time);
    if !out_horizon_end.is_null() {
        *out_horizon_end = horizon;
    }
    dx
}

#[no_mangle]
pub unsafe extern "C" fn trapq_has_retract_or_burst_x(
    tq: *mut TrapQ,
    start_time: f64,
    end_time: f64,
    max_normal_e_vel: f64,
) -> i32 {
    if tq.is_null() {
        return 0;
    }
    i32::from((*tq).has_retract_or_burst_x(start_time, end_time, max_normal_e_vel))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sentinels_and_null_move_clamping() {
        unsafe {
            let tq = trapq_alloc();
            assert!(!tq.is_null());
            assert_eq!((*tq).moves_len(), 2);
            assert_eq!((*tq).move_at(0).print_time, -1.0);
            assert_eq!((*tq).move_at(1).print_time, NEVER_TIME);
            assert_eq!((*tq).move_at(1).move_t, NEVER_TIME);

            // First move at print_time = 10.0 (> MAX_NULL_MOVE = 1.0):
            // null move must be clamped to [9.0, 10.0] with move_t = 1.0.
            trapq_append(
                tq, 10.0, 0.1, 0.2, 0.1, 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, 100.0, 1000.0,
            );
            // head_sentinel + null_move + accel + cruise + decel + tail_sentinel = 6
            assert_eq!((*tq).moves_len(), 6);
            // tail_sentinel is marked dirty (print_time == 0.0) before trapq_check_sentinels
            assert_eq!((*tq).move_at(5).print_time, 0.0);

            let null_m = (*tq).move_at(1);
            assert_eq!(null_m.print_time, 9.0);
            assert_eq!(null_m.move_t, 1.0);
            assert!(!null_m.is_moving());
            assert_eq!(null_m.start_pos, Coord::new(1.0, 2.0, 3.0));

            trapq_check_sentinels(tq);
            let tail = (*tq).move_at(5);
            assert!((tail.print_time - 10.4).abs() < 1e-12);
            // Total distance: 0.5*1000*0.01 + 100*0.2 + (100*0.1 - 0.5*1000*0.01) = 5 + 20 + 5 = 30
            assert!((tail.start_pos.x - 31.0).abs() < 1e-12);
            assert_eq!(tail.start_pos.y, 2.0);
            assert_eq!(tail.start_pos.z, 3.0);

            // Second move with 0.5s gap at print_time = 10.9 -> inserts null move [10.4, 10.9]
            trapq_append(
                tq, 10.9, 0.0, 0.1, 0.0, 31.0, 2.0, 3.0, 0.0, 1.0, 0.0, 50.0, 50.0, 0.0,
            );
            assert_eq!((*tq).moves_len(), 8);
            let gap_m = (*tq).move_at(5);
            assert!((gap_m.print_time - 10.4).abs() < 1e-12);
            assert!((gap_m.move_t - 0.5).abs() < 1e-12);
            assert!(!gap_m.is_moving());

            trapq_free(tq);
        }
    }

    #[test]
    fn test_first_move_small_print_time_null_move() {
        unsafe {
            let tq = trapq_alloc();
            // When first move has print_time = 0.5 <= MAX_NULL_MOVE (1.0),
            // null_move starts at head_sentinel (-1.0) with move_t = 1.5.
            trapq_append(
                tq, 0.5, 0.0, 0.2, 0.0, 5.0, 6.0, 7.0, 1.0, 0.0, 0.0, 10.0, 10.0, 0.0,
            );
            let null_m = (*tq).move_at(1);
            assert_eq!(null_m.print_time, -1.0);
            assert_eq!(null_m.move_t, 1.5);
            assert_eq!(null_m.start_pos, Coord::new(5.0, 6.0, 7.0));
            trapq_free(tq);
        }
    }

    #[test]
    fn test_finalize_set_position_and_extract_old_tail_sentinel_fix() {
        unsafe {
            let tq = trapq_alloc();
            trapq_append(
                tq, 2.0, 0.125, 0.25, 0.125, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 100.0, 800.0,
            );
            // Before check_sentinels, tail_sentinel.print_time == 0.0 and move_t == NEVER_TIME.
            // Without the 0001-upstream-cherrypicks.patch fix, trapq_extract_old would
            // inspect tail_sentinel instead of skipping it!
            let mut pulled = [PullMove::default(); 8];
            let n = trapq_extract_old(tq, pulled.as_mut_ptr(), 8, 0.0, 10.0);
            // Only the 3 active non-null segments (decel, cruise, accel in reverse order)
            assert_eq!(n, 3);
            assert_eq!(pulled[0].print_time, 2.375);
            assert_eq!(pulled[0].accel, -800.0);
            assert_eq!(pulled[1].print_time, 2.125);
            assert_eq!(pulled[1].accel, 0.0);
            assert_eq!(pulled[2].print_time, 2.0);
            assert_eq!(pulled[2].accel, 800.0);

            // Finalize accel (ends 2.125) and cruise (ends 2.375), keep decel (ends 2.5) active
            trapq_finalize_moves(tq, 2.375, 0.0);
            assert_eq!((*tq).moves_len(), 3); // head + decel + tail
            assert_eq!((*tq).history_len(), 2); // accel + cruise (null move was dropped!)

            // Extract across active + history boundary
            let n2 = trapq_extract_old(tq, pulled.as_mut_ptr(), 8, 0.0, 10.0);
            assert_eq!(n2, 3);
            assert_eq!(pulled[0].print_time, 2.375);
            assert_eq!(pulled[1].print_time, 2.125);
            assert_eq!(pulled[2].print_time, 2.0);

            // Clear history past everything: `latest` (cruise ending at 2.375) MUST still be kept
            trapq_finalize_moves(tq, 2.375, 100.0);
            assert_eq!((*tq).history_len(), 1);
            assert_eq!((*tq).history_at(0).print_time, 2.125);

            // trapq_set_position at 2.25 interrupts decel [2.375..2.5] completely and truncates
            // cruise [2.125..2.375] to move_t = 0.125, then appends a zero-duration marker at 2.25!
            trapq_set_position(tq, 2.25, 99.0, 88.0, 77.0);
            assert_eq!((*tq).moves_len(), 2);
            assert_eq!((*tq).move_at(1).print_time, NEVER_TIME);
            assert_eq!((*tq).history_len(), 2);

            let n3 = trapq_extract_old(tq, pulled.as_mut_ptr(), 8, 0.0, 10.0);
            assert_eq!(n3, 2);
            // Newest is the trapq_set_position marker (kept in history even with 0 velocity!)
            assert_eq!(pulled[0].print_time, 2.25);
            assert_eq!(pulled[0].move_t, 0.0);
            assert_eq!(pulled[0].start_x, 99.0);
            assert_eq!(pulled[0].start_y, 88.0);
            assert_eq!(pulled[0].start_z, 77.0);
            // Truncated cruise move
            assert_eq!(pulled[1].print_time, 2.125);
            assert_eq!(pulled[1].move_t, 0.125);

            trapq_free(tq);
        }
    }

    #[test]
    fn test_scurve_cubic_c3_and_steady_state_ring_wrap() {
        let mut tq = TrapQ::new();
        // Verify cubic S-curve evaluation: d(t) = (c1 + (c2 + c3*t)*t)*t
        let seg = MoveSeg {
            print_time: 1.0,
            move_t: 0.5,
            c1: 10.0,
            c2: 20.0,
            c3: -8.0,
            start_pos: Coord::new(1.0, 2.0, 3.0),
            axes_r: Coord::new(0.6, 0.8, 0.0),
        };
        let t = 0.25;
        let expected_d = (10.0 + (20.0 + (-8.0) * t) * t) * t;
        assert!((seg.get_distance(t) - expected_d).abs() < 1e-15);
        let c = seg.get_coord(t);
        assert!((c.x - (1.0 + 0.6 * expected_d)).abs() < 1e-15);
        assert!((c.y - (2.0 + 0.8 * expected_d)).abs() < 1e-15);

        // Stream 3,000 moves through TrapQ with rolling finalization to exercise
        // power-of-two ring wrap-around with zero steady-state allocations.
        let mut pt = 1.0;
        let mut x = 0.0;
        for i in 0..3000 {
            tq.append(pt, 0.005, 0.010, 0.005, x, 0.0, 0.0, 1.0, 0.0, 0.0, 50.0, 100.0, 10000.0);
            pt += 0.020;
            x += 1.75;
            if i >= 20 && i % 10 == 0 {
                tq.finalize_moves(pt - 0.25, pt - 1.0);
            }
        }
        let moves_cap_steady = tq.moves.buf.capacity();
        let hist_cap_steady = tq.history.buf.capacity();
        for _ in 0..1000 {
            tq.append(pt, 0.005, 0.010, 0.005, x, 0.0, 0.0, 1.0, 0.0, 0.0, 50.0, 100.0, 10000.0);
            pt += 0.020;
            x += 1.75;
            tq.finalize_moves(pt - 0.25, pt - 1.0);
        }
        // Assert zero steady-state reallocations!
        assert_eq!(tq.moves.buf.capacity(), moves_cap_steady);
        assert_eq!(tq.history.buf.capacity(), hist_cap_steady);
    }

    #[test]
    fn test_trapq_append_segs_exact_ring_parity_and_cubic_flag() {
        unsafe {
            let tq_single = trapq_alloc();
            let tq_batch = trapq_alloc();

            let mut batch = [MoveSeg::default(); 7];
            let mut pt = 1.5;
            let mut x = 10.0;
            for (k, slot) in batch.iter_mut().enumerate() {
                let dt = if k == 2 { 0.0 } else { 0.004 + (k as f64) * 0.001 };
                let c3 = if k % 2 == 0 { 1200.0 } else { 0.0 };
                let seg = MoveSeg {
                    print_time: if k == 4 { pt + 0.025 } else { pt },
                    move_t: dt,
                    c1: 40.0 + (k as f64) * 5.0,
                    c2: 250.0,
                    c3,
                    start_pos: Coord::new(x, 20.0, 1.0),
                    axes_r: Coord::new(1.0, 0.0, 0.0),
                };
                *slot = seg;
                if dt != 0.0 {
                    (*tq_single).add_move(seg);
                    pt = seg.print_time + dt;
                    x += seg.get_distance(dt);
                }
            }
            trapq_append_segs(tq_batch, batch.as_ptr(), batch.len() as c_int);

            assert!((*tq_batch).has_cubic());
            assert_eq!((*tq_single).moves_len(), (*tq_batch).moves_len());
            for i in 0..(*tq_single).moves_len() {
                assert_eq!((*tq_single).move_at(i), (*tq_batch).move_at(i));
            }

            trapq_free(tq_single);
            trapq_free(tq_batch);
        }
    }

    #[test]
    fn test_trapq_movering_compaction_after_burst() {
        let mut tq = TrapQ::new();
        let mut pt = 10.0;
        let mut x = 0.0;
        for _ in 0..8000 {
            tq.append(pt, 0.002, 0.004, 0.002, x, 0.0, 0.0, 1.0, 0.0, 0.0, 20.0, 100.0, 10000.0);
            pt += 0.008;
            x += 0.6;
        }
        assert!(
            tq.moves.buf.capacity() > 16384,
            "expected burst capacity > 16384, got {}",
            tq.moves.buf.capacity()
        );
        // Drain almost all moves into history, then clear history too.
        tq.finalize_moves(pt - 0.040, pt - 200.0);
        assert!(
            tq.history.buf.capacity() > 16384,
            "expected history burst capacity > 16384, got {}",
            tq.history.buf.capacity()
        );
        tq.finalize_moves(pt - 0.020, pt - 0.100);
        assert_eq!(
            tq.moves.buf.capacity(),
            4096,
            "expected moves ring to compact back to 4096 after burst"
        );
        assert_eq!(
            tq.history.buf.capacity(),
            8192,
            "expected history ring to compact back to 8192 after burst"
        );
        // Remaining tail moves & sentinels remain intact.
        assert!(tq.moves.len() >= 3);
        assert_eq!(tq.moves.get(0).print_time, -1.0);
        assert_eq!(tq.moves.get(tq.moves.len() - 1).move_t, NEVER_TIME);
    }

    #[test]
    fn test_trapq_integrate_axis_x_scurve_history_and_retract_cancel() {
        unsafe {
            let tq = trapq_alloc();
            // 1. Extrude +10.0 mm over [10.0, 11.0] (constant v = 10 mm/s)
            trapq_append(
                tq, 10.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 10.0, 10.0, 0.0,
            );
            // 2. Retract -0.8 mm over [11.0, 11.1] and unretract +0.8 mm over [11.2, 11.3]
            trapq_append(
                tq, 11.0, 0.0, 0.1, 0.0, 10.0, 0.0, 0.0, -1.0, 0.0, 0.0, 8.0, 8.0, 0.0,
            );
            trapq_append(
                tq, 11.2, 0.0, 0.1, 0.0, 9.2, 0.0, 0.0, 1.0, 0.0, 0.0, 8.0, 8.0, 0.0,
            );
            // 3. Cubic S-curve segment over [11.3, 11.8] (dt = 0.5: d = c1*t + c2*t^2 + c3*t^3)
            let seg = MoveSeg {
                print_time: 11.3,
                move_t: 0.5,
                c1: 4.0,
                c2: 6.0,
                c3: 8.0,
                start_pos: Coord::new(10.0, 0.0, 0.0),
                axes_r: Coord::new(1.0, 1.0, 0.0),
            };
            trapq_append_segs(tq, &seg, 1);

            let mut horizon = 0.0;
            // Retract + unretract over [11.0, 11.3] cancels to 0.0 net fresh filament!
            let dx_hop = trapq_integrate_axis_x(tq, 11.0, 11.3, &mut horizon);
            assert!(dx_hop.abs() < 1.0e-12, "dx_hop={dx_hop}");
            assert!((horizon - 11.8).abs() < 1.0e-12, "horizon={horizon}");

            // Move first segment partly into history (`finalize_moves` at 10.5)
            trapq_finalize_moves(tq, 11.05, 5.0);
            // Integrate across history + active moves [10.25, 11.8]:
            // 0.75 * 10.0 (= 7.5) + 0.0 (retract/unretract) + (4*0.5 + 6*0.25 + 8*0.125 = 4.5) = 12.0 mm
            let dx_total = trapq_integrate_axis_x(tq, 10.25, 11.8, &mut horizon);
            assert!((dx_total - 12.0).abs() < 1.0e-9, "dx_total={dx_total}");

            trapq_free(tq);
        }
    }

    #[test]
    fn test_history_back_cursor_with_gaps_and_g92_reset_marker_and_null_guards() {
        unsafe {
            // Null guards
            trapq_append(core::ptr::null_mut(), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0);
            trapq_append_segs(core::ptr::null_mut(), core::ptr::null(), 0);
            trapq_finalize_moves(core::ptr::null_mut(), 1.0, 0.0);
            trapq_set_position(core::ptr::null_mut(), 1.0, 0.0, 0.0, 0.0);
            assert_eq!(trapq_integrate_axis_x(core::ptr::null_mut(), 0.0, 1.0, core::ptr::null_mut()), 0.0);

            let tq = trapq_alloc();
            // Pre-G92 move [1.0, 1.5]
            trapq_append(tq, 1.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 10.0, 10.0, 0.0);
            // G92 coordinate reset at t = 2.0 to X = 100.0
            trapq_set_position(tq, 2.0, 100.0, 0.0, 0.0);
            // Move [2.5, 3.0] after a 0.5s dwell gap
            trapq_append(tq, 2.5, 0.0, 0.5, 0.0, 100.0, 0.0, 0.0, 1.0, 0.0, 0.0, 20.0, 20.0, 0.0);
            // Another move [3.5, 4.0] after a 0.5s gap
            trapq_append(tq, 3.5, 0.0, 0.5, 0.0, 110.0, 0.0, 0.0, 1.0, 0.0, 0.0, 20.0, 20.0, 0.0);
            // Finalize earlier moves & gap [3.0, 3.5] into history (keep [3.5, 4.0] active)
            trapq_finalize_moves(tq, 3.5, 0.0);

            let tq_ref = &*tq;
            let earliest = tq_ref.move_at(1);
            let mut cursor = HistoryBackCursor::new(Some(tq_ref), earliest);

            // Step 1: gap [3.0, 3.5] at stationary pos 110.0
            let s1 = cursor.prev_seg(-0.5);
            assert!((s1.print_time - 3.0).abs() < 1e-12 && (s1.move_t - 0.5).abs() < 1e-12);
            assert!((s1.start_pos.x - 110.0).abs() < 1e-12);
            // Step 2: history move [2.5, 3.0] starting at 100.0
            let s2 = cursor.prev_seg(-1.0);
            assert!((s2.print_time - 2.5).abs() < 1e-12 && (s2.start_pos.x - 100.0).abs() < 1e-12);
            // Step 3: gap back to G92 reset marker at t = 2.0 (stops at marker, never crosses into pre-G92 X=0!)
            let s3 = cursor.prev_seg(-1.5);
            assert!((s3.print_time - 2.0).abs() < 1e-12 && (s3.start_pos.x - 100.0).abs() < 1e-12);
            // Step 4: pre-history stationary hold stays clamped at X = 100.0 (not pre-G92 X=0!)
            let s4 = cursor.prev_seg(-3.0);
            assert!((s4.start_pos.x - 100.0).abs() < 1e-12);
            assert!(!s4.is_moving());

            trapq_free(tq);
        }
    }

    #[test]
    fn test_trapq_has_retract_or_burst_x() {
        unsafe {
            assert_eq!(
                trapq_has_retract_or_burst_x(core::ptr::null_mut(), 0.0, 1.0, 15.0),
                0
            );
            let tq = trapq_alloc();
            // Normal steady extrusion at 4 mm/s over [10.0, 11.0]
            trapq_append(tq, 10.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 4.0, 4.0, 0.0);
            // Negative retraction at 40 mm/s over [11.2, 11.22]
            trapq_append(tq, 11.2, 0.0, 0.02, 0.0, 4.0, 0.0, 0.0, -1.0, 0.0, 0.0, 40.0, 40.0, 0.0);
            // Pure unretract burst at 40 mm/s over [11.5, 11.52]
            trapq_append(tq, 11.5, 0.0, 0.02, 0.0, 3.2, 0.0, 0.0, 1.0, 0.0, 0.0, 40.0, 40.0, 0.0);
            // Normal extrusion again over [11.6, 12.6]
            trapq_append(tq, 11.6, 0.0, 1.0, 0.0, 4.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5.0, 5.0, 0.0);

            assert_eq!(trapq_has_retract_or_burst_x(tq, 10.1, 10.9, 15.0), 0);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 11.0, 11.3, 15.0), 1);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 11.4, 11.6, 15.0), 1);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 11.7, 12.5, 15.0), 0);

            // Finalize retraction + unretract into history and verify history scan too
            trapq_finalize_moves(tq, 11.8, 5.0);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 10.1, 10.9, 15.0), 0);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 11.1, 11.3, 15.0), 1);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 11.4, 11.55, 15.0), 1);
            assert_eq!(trapq_has_retract_or_burst_x(tq, 11.7, 12.5, 15.0), 0);
            trapq_free(tq);
        }
    }
}
