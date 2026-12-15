//! Iterative secant/bisection root-finding step solver (`itersolve`).
//!
//! Monomorphizes `itersolve_gen_steps_range` and `itersolve_generate_steps`
//! across the hot Creality K2 / Klipper kinematics (`ShapedCoreXY` `+`/`-`,
//! `ShapedCartesian` X/Y/Z, unshaped `CoreXY` `+`/`-`, unshaped `Cartesian`
//! X/Y/Z, and `ExtruderPA`) so the inner secant loop executes with ZERO
//! indirect function-pointer calls while preserving 100% IEEE-754 bit-exactness
//! with upstream `itersolve.c`.

use core::ffi::c_char;
use core::ptr;

pub use crate::kinematics::{
    extruder_calc_position_fast, extruder_calc_position_inline, shaper_calc_axis,
    shaper_calc_axis_fast, KinKind, PaMovePlan, ShaperAxisMode, ShaperCoreXYPlan,
    StepperKinematics, AF_X, AF_Y, AF_Z,
};
use crate::stepcompress::StepCompress as RealStepCompress;
use crate::trapq::{trapq_check_sentinels, Coord, MoveCursor, MoveSeg, TrapQ};

/// Step emitter interface implemented by `StepCompress` (and by unit-test
/// exact-timestamp step recorders).
pub trait StepSink {
    fn get_step_dir(&self) -> i32;
    fn append(&mut self, sdir: i32, print_time: f64, step_time: f64) -> i32;
    fn commit(&mut self) -> i32;
}

impl StepSink for RealStepCompress {
    #[inline(always)]
    fn get_step_dir(&self) -> i32 {
        RealStepCompress::get_step_dir(self)
    }

    #[inline(always)]
    fn append(&mut self, sdir: i32, print_time: f64, step_time: f64) -> i32 {
        RealStepCompress::append(self, sdir, print_time, step_time)
    }

    #[inline(always)]
    fn commit(&mut self) -> i32 {
        RealStepCompress::commit(self)
    }
}

const SEEK_TIME_RESET: f64 = 0.000_100;
const DIST_TOLERANCE: f64 = 0.000_000_001;
const TIME_TOLERANCE: f64 = 0.000_000_001;
const DIR_CHANGE_EPS: f64 = 0.000_000_010;

#[inline(always)]
fn m_fabs(x: f64) -> f64 {
    f64::from_bits(x.to_bits() & 0x7fff_ffff_ffff_ffff)
}

#[derive(Clone, Copy)]
struct TimePos {
    time: f64,
    position: f64,
}

trait PositionEval {
    type State;

    fn uninit_state(&self) -> Self::State;

    #[inline(always)]
    fn prepare_move(
        &self,
        _sk: &StepperKinematics,
        _cursor: MoveCursor<'_>,
        _start: f64,
        _end: f64,
        _state: &mut Self::State,
    ) {
    }

    fn eval(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        state: &Self::State,
    ) -> f64;
}

struct CartesianEval<const AXIS: usize, const CUBIC: bool>;
impl<const AXIS: usize, const CUBIC: bool> PositionEval for CartesianEval<AXIS, CUBIC> {
    type State = ();

    #[inline(always)]
    fn uninit_state(&self) {}

    #[inline(always)]
    fn eval(
        &self,
        _sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        _state: &(),
    ) -> f64 {
        cursor.m.get_axis_const::<AXIS, CUBIC>(move_time)
    }
}

struct CoreXYEval<const PLUS: bool, const CUBIC: bool>;
impl<const PLUS: bool, const CUBIC: bool> PositionEval for CoreXYEval<PLUS, CUBIC> {
    type State = ();

    #[inline(always)]
    fn uninit_state(&self) {}

    #[inline(always)]
    fn eval(
        &self,
        _sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        _state: &(),
    ) -> f64 {
        let c = if CUBIC {
            cursor.m.get_coord(move_time)
        } else {
            cursor.m.get_coord_trap(move_time)
        };
        if PLUS {
            c.x + c.y
        } else {
            c.x - c.y
        }
    }
}

struct ShapedCartesianEval<const AXIS: usize, const CUBIC: bool>;
impl<const AXIS: usize, const CUBIC: bool> PositionEval for ShapedCartesianEval<AXIS, CUBIC> {
    type State = ();

    #[inline(always)]
    fn uninit_state(&self) {}

    #[inline(always)]
    fn eval(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        _state: &(),
    ) -> f64 {
        if let KinKind::InputShaper(ref is) = sk.kind {
            let sp = &is.sp[AXIS];
            if sp.num_pulses == 0 {
                cursor.m.get_axis_const::<AXIS, CUBIC>(move_time)
            } else {
                shaper_calc_axis_fast::<AXIS, CUBIC>(cursor, move_time, sp)
            }
        } else {
            0.0
        }
    }
}

struct ShapedCoreXYEval<const PLUS: bool, const CUBIC: bool>;
impl<const PLUS: bool, const CUBIC: bool> PositionEval for ShapedCoreXYEval<PLUS, CUBIC> {
    type State = ShaperCoreXYPlan;

    #[inline(always)]
    fn uninit_state(&self) -> ShaperCoreXYPlan {
        ShaperCoreXYPlan::uninit()
    }

    #[inline(always)]
    fn prepare_move(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        start: f64,
        end: f64,
        state: &mut ShaperCoreXYPlan,
    ) {
        state.prepare::<PLUS, CUBIC>(sk, cursor, start, end);
    }

    #[inline(always)]
    fn eval(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        state: &ShaperCoreXYPlan,
    ) -> f64 {
        state.eval::<PLUS, CUBIC>(sk, cursor, move_time)
    }
}

struct ExtruderEval<const CUBIC: bool>;
impl<const CUBIC: bool> PositionEval for ExtruderEval<CUBIC> {
    type State = PaMovePlan;

    #[inline(always)]
    fn uninit_state(&self) -> PaMovePlan {
        PaMovePlan::uninit()
    }

    #[inline(always)]
    fn prepare_move(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        start: f64,
        end: f64,
        state: &mut PaMovePlan,
    ) {
        state.prepare::<CUBIC>(sk, cursor, start, end);
    }

    #[inline(always)]
    fn eval(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        state: &PaMovePlan,
    ) -> f64 {
        state.eval::<CUBIC>(sk, cursor, move_time)
    }
}

struct GeneralEval;
impl PositionEval for GeneralEval {
    type State = ();

    #[inline(always)]
    fn uninit_state(&self) {}

    #[inline(always)]
    fn eval(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
        _state: &(),
    ) -> f64 {
        sk.calc_position(cursor, move_time)
    }
}

/// Exact port of `itersolve_gen_steps_range` in `itersolve.c`, monomorphized
/// over `E: PositionEval` and kept out-of-line (`#[inline(never)]`) so each
/// specialized hot loop fits cleanly in Cortex-A7's 32 KiB L1 I-cache with
/// minimal VFP register pressure instead of being duplicated 3x per caller.
#[inline(never)]
fn gen_steps_range_impl<E: PositionEval, S: StepSink>(
    sk: &mut StepperKinematics,
    sc: &mut S,
    cursor: MoveCursor<'_>,
    abs_start: f64,
    abs_end: f64,
    eval: &E,
) -> i32 {
    let m = cursor.m;
    let half_step = 0.5 * sk.step_dist;
    let mut start = abs_start - m.print_time;
    let mut end = abs_end - m.print_time;
    if start < 0.0 {
        start = 0.0;
    }
    if end > m.move_t {
        end = m.move_t;
    }
    let mut move_state = eval.uninit_state();
    eval.prepare_move(&*sk, cursor, start, end, &mut move_state);
    let mut old_guess = TimePos {
        time: start,
        position: sk.commanded_pos,
    };
    let mut guess = old_guess;
    let mut sdir = sc.get_step_dir() != 0;
    let mut is_dir_change = false;
    let mut have_bracket = false;
    let mut check_oscillate = false;
    let mut target = sk.commanded_pos + if sdir { half_step } else { -half_step };
    let mut last_time = start;
    let mut low_time = start;
    let mut high_time = start + SEEK_TIME_RESET;
    if high_time > end {
        high_time = end;
    }

    loop {
        // Secant method guess from previous two evaluations
        let guess_dist = guess.position - target;
        let og_dist = old_guess.position - target;
        let mut next_time =
            (old_guess.time * guess_dist - guess.time * og_dist) / (guess_dist - og_dist);
        if !(next_time > low_time && next_time < high_time) {
            // Outside bounds or NaN (including initial iteration where guess == old_guess)
            if have_bracket {
                next_time = (low_time + high_time) * 0.5;
                check_oscillate = false;
            } else if guess.time >= end {
                break;
            } else {
                next_time = high_time;
                high_time = 2.0 * high_time - last_time;
                if high_time > end {
                    high_time = end;
                }
            }
        }

        old_guess = guess;
        guess.time = next_time;
        guess.position = eval.eval(&*sk, cursor, next_time, &move_state);
        let guess_dist = guess.position - target;
        if m_fabs(guess_dist) > DIST_TOLERANCE {
            let rel_dist = if sdir { guess_dist } else { -guess_dist };
            if rel_dist > 0.0 {
                if have_bracket && old_guess.time <= low_time {
                    if check_oscillate {
                        old_guess = guess;
                    }
                    check_oscillate = true;
                }
                high_time = guess.time;
                have_bracket = true;
            } else if rel_dist < -(half_step + half_step + DIR_CHANGE_EPS) {
                sdir = !sdir;
                target = if sdir {
                    (target + half_step) + half_step
                } else {
                    (target - half_step) - half_step
                };
                low_time = last_time;
                high_time = guess.time;
                is_dir_change = true;
                have_bracket = true;
                check_oscillate = false;
            } else {
                low_time = guess.time;
            }
            if !have_bracket || high_time - low_time > TIME_TOLERANCE {
                if !is_dir_change && rel_dist >= -half_step {
                    let _ = sc.commit();
                }
                continue;
            }
        }

        // Found next step - submit to stepcompress
        let ret = sc.append(if sdir { 1 } else { 0 }, m.print_time, guess.time);
        if ret != 0 {
            return ret;
        }
        target = if sdir {
            (target + half_step) + half_step
        } else {
            (target - half_step) - half_step
        };

        // Reset search bracket
        let mut seek_time_delta = 1.5 * (guess.time - last_time);
        if seek_time_delta < TIME_TOLERANCE {
            seek_time_delta = TIME_TOLERANCE;
        }
        if is_dir_change && seek_time_delta > SEEK_TIME_RESET {
            seek_time_delta = SEEK_TIME_RESET;
        }
        last_time = guess.time;
        low_time = guess.time;
        high_time = guess.time + seek_time_delta;
        if high_time > end {
            high_time = end;
        }
        is_dir_change = false;
        have_bracket = false;
        check_oscillate = false;
    }

    sk.commanded_pos = target - if sdir { half_step } else { -half_step };
    if sk.has_post_cb {
        sk.run_post_cb();
    }
    0
}

#[inline(always)]
fn check_active(active_flags: i32, m: &MoveSeg) -> bool {
    ((active_flags & AF_X) != 0 && m.axes_r.x != 0.0)
        || ((active_flags & AF_Y) != 0 && m.axes_r.y != 0.0)
        || ((active_flags & AF_Z) != 0 && m.axes_r.z != 0.0)
}

fn generate_steps_with<E: PositionEval, S: StepSink>(
    sk: &mut StepperKinematics,
    sc: &mut S,
    tq: &TrapQ,
    last_flush_time: f64,
    flush_time: f64,
    eval: E,
) -> i32 {
    let mut pos = 0usize;
    while last_flush_time >= tq.move_at(pos).print_time + tq.move_at(pos).move_t {
        pos += 1;
    }
    let mut force_steps_time = sk.last_move_time + sk.gen_steps_post_active;
    let mut skip_count: usize = 0;

    loop {
        let m = tq.move_at(pos);
        let move_start = m.print_time;
        let move_end = move_start + m.move_t;
        if check_active(sk.active_flags, m) {
            if skip_count != 0 && sk.gen_steps_pre_active != 0.0 {
                let mut abs_start = move_start - sk.gen_steps_pre_active;
                if abs_start < last_flush_time {
                    abs_start = last_flush_time;
                }
                if abs_start < force_steps_time {
                    abs_start = force_steps_time;
                }
                let mut pm_pos = pos - 1;
                while {
                    skip_count -= 1;
                    skip_count != 0
                } && tq.move_at(pm_pos).print_time > abs_start
                {
                    pm_pos -= 1;
                }
                loop {
                    let ret = gen_steps_range_impl(
                        sk,
                        sc,
                        MoveCursor::from_trapq(tq, pm_pos),
                        abs_start,
                        flush_time,
                        &eval,
                    );
                    if ret != 0 {
                        return ret;
                    }
                    pm_pos += 1;
                    if pm_pos == pos {
                        break;
                    }
                }
            }

            let ret = gen_steps_range_impl(
                sk,
                sc,
                MoveCursor::from_trapq(tq, pos),
                last_flush_time,
                flush_time,
                &eval,
            );
            if ret != 0 {
                return ret;
            }
            if move_end >= flush_time {
                sk.last_move_time = flush_time;
                return 0;
            }
            skip_count = 0;
            sk.last_move_time = move_end;
            force_steps_time = sk.last_move_time + sk.gen_steps_post_active;
        } else {
            if move_start < force_steps_time {
                let mut abs_end = force_steps_time;
                if abs_end > flush_time {
                    abs_end = flush_time;
                }
                let ret = gen_steps_range_impl(
                    sk,
                    sc,
                    MoveCursor::from_trapq(tq, pos),
                    last_flush_time,
                    abs_end,
                    &eval,
                );
                if ret != 0 {
                    return ret;
                }
                skip_count = 1;
            } else {
                skip_count += 1;
            }
            if flush_time + sk.gen_steps_pre_active <= move_end {
                return 0;
            }
        }
        pos += 1;
    }
}

/// Generate step times for `sk` up to `flush_time`, dispatching once per flush
/// to a monomorphized hot solver loop with zero indirect function pointers.
pub unsafe fn itersolve_generate_steps<S: StepSink>(
    sk: *mut StepperKinematics,
    sc: &mut S,
    flush_time: f64,
) -> i32 {
    if sk.is_null() {
        return 0;
    }
    let sk_ref = &mut *sk;
    let last_flush_time = sk_ref.last_flush_time;
    sk_ref.last_flush_time = flush_time;
    if sk_ref.tq.is_null() {
        return 0;
    }
    trapq_check_sentinels(sk_ref.tq);
    let tq = &*sk_ref.tq;
    let cubic = tq.has_cubic();

    match (sk_ref.kind, cubic) {
        (KinKind::CartesianX, false) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            CartesianEval::<0, false>,
        ),
        (KinKind::CartesianY, false) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            CartesianEval::<1, false>,
        ),
        (KinKind::CartesianZ, false) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            CartesianEval::<2, false>,
        ),
        (KinKind::CoreXYPlus, false) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            CoreXYEval::<true, false>,
        ),
        (KinKind::CoreXYMinus, false) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            CoreXYEval::<false, false>,
        ),
        (KinKind::Extruder(_), false) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            ExtruderEval::<false>,
        ),
        (KinKind::Extruder(_), true) => generate_steps_with(
            sk_ref,
            sc,
            tq,
            last_flush_time,
            flush_time,
            ExtruderEval::<true>,
        ),
        (KinKind::InputShaper(ref is), false) if !is.orig_sk.is_null() => {
            let orig_kind = (*is.orig_sk).kind;
            match (is.mode, orig_kind) {
                (ShaperAxisMode::XYZ, KinKind::CoreXYPlus) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCoreXYEval::<true, false>,
                ),
                (ShaperAxisMode::XYZ, KinKind::CoreXYMinus) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCoreXYEval::<false, false>,
                ),
                (ShaperAxisMode::X, KinKind::CartesianX) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCartesianEval::<0, false>,
                ),
                (ShaperAxisMode::Y, KinKind::CartesianY) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCartesianEval::<1, false>,
                ),
                (ShaperAxisMode::Z, KinKind::CartesianZ) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCartesianEval::<2, false>,
                ),
                _ => generate_steps_with(sk_ref, sc, tq, last_flush_time, flush_time, GeneralEval),
            }
        }
        (KinKind::InputShaper(ref is), true) if !is.orig_sk.is_null() => {
            let orig_kind = (*is.orig_sk).kind;
            match (is.mode, orig_kind) {
                (ShaperAxisMode::XYZ, KinKind::CoreXYPlus) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCoreXYEval::<true, true>,
                ),
                (ShaperAxisMode::XYZ, KinKind::CoreXYMinus) => generate_steps_with(
                    sk_ref,
                    sc,
                    tq,
                    last_flush_time,
                    flush_time,
                    ShapedCoreXYEval::<false, true>,
                ),
                _ => generate_steps_with(sk_ref, sc, tq, last_flush_time, flush_time, GeneralEval),
            }
        }
        _ => generate_steps_with(sk_ref, sc, tq, last_flush_time, flush_time, GeneralEval),
    }
}

// ============================================================================
// CFFI Exports (`defs_itersolve` in `chelper/__init__.py`)
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn itersolve_check_active(
    sk: *mut StepperKinematics,
    flush_time: f64,
) -> f64 {
    if sk.is_null() {
        return 0.0;
    }
    let sk_ref = &*sk;
    if sk_ref.tq.is_null() {
        return 0.0;
    }
    trapq_check_sentinels(sk_ref.tq);
    let tq = &*sk_ref.tq;

    let mut pos = 0usize;
    while sk_ref.last_flush_time >= tq.move_at(pos).print_time + tq.move_at(pos).move_t {
        pos += 1;
    }
    loop {
        let m = tq.move_at(pos);
        if check_active(sk_ref.active_flags, m) {
            return m.print_time;
        }
        if flush_time <= m.print_time + m.move_t {
            return 0.0;
        }
        pos += 1;
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_is_active_axis(
    sk: *mut StepperKinematics,
    axis: c_char,
) -> i32 {
    if sk.is_null() {
        return 0;
    }
    let axis_u = axis as u8;
    if !(b'x'..=b'z').contains(&axis_u) {
        return 0;
    }
    let shift = axis_u - b'x';
    if ((*sk).active_flags & (AF_X << shift)) != 0 {
        1
    } else {
        0
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_set_trapq(
    sk: *mut StepperKinematics,
    tq: *mut TrapQ,
    step_dist: f64,
) {
    if !sk.is_null() {
        (*sk).tq = tq;
        (*sk).step_dist = step_dist;
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_get_trapq(sk: *mut StepperKinematics) -> *mut TrapQ {
    if sk.is_null() {
        ptr::null_mut()
    } else {
        (*sk).tq
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_calc_position_from_coord(
    sk: *mut StepperKinematics,
    x: f64,
    y: f64,
    z: f64,
) -> f64 {
    if sk.is_null() {
        return 0.0;
    }
    let dummy = MoveSeg {
        move_t: 1000.0,
        start_pos: Coord::new(x, y, z),
        ..MoveSeg::default()
    };
    (*sk).calc_position(MoveCursor::dummy(&dummy), 500.0)
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_set_position(
    sk: *mut StepperKinematics,
    x: f64,
    y: f64,
    z: f64,
) {
    if !sk.is_null() {
        (*sk).commanded_pos = itersolve_calc_position_from_coord(sk, x, y, z);
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_get_commanded_pos(sk: *mut StepperKinematics) -> f64 {
    if sk.is_null() {
        0.0
    } else {
        (*sk).commanded_pos
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_get_gen_steps_pre_active(sk: *mut StepperKinematics) -> f64 {
    if sk.is_null() {
        0.0
    } else {
        (*sk).gen_steps_pre_active
    }
}

#[no_mangle]
pub unsafe extern "C" fn itersolve_get_gen_steps_post_active(sk: *mut StepperKinematics) -> f64 {
    if sk.is_null() {
        0.0
    } else {
        (*sk).gen_steps_post_active
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;
    use core::ffi::c_void;

    #[derive(Clone, Copy, Debug, PartialEq)]
    struct RecordedStep {
        sdir: i32,
        print_time: f64,
        step_time: f64,
    }

    #[derive(Debug)]
    struct StepCompress {
        next_step_dir: i32,
        steps: Vec<RecordedStep>,
        commit_count: usize,
        fail_after: Option<usize>,
    }

    impl StepCompress {
        fn new(initial_sdir: i32) -> Self {
            Self {
                next_step_dir: if initial_sdir != 0 { 1 } else { 0 },
                steps: Vec::new(),
                commit_count: 0,
                fail_after: None,
            }
        }
    }

    impl StepSink for StepCompress {
        #[inline(always)]
        fn get_step_dir(&self) -> i32 {
            self.next_step_dir
        }

        #[inline(always)]
        fn append(&mut self, sdir: i32, print_time: f64, step_time: f64) -> i32 {
            if let Some(limit) = self.fail_after {
                if self.steps.len() >= limit {
                    return -1;
                }
            }
            let dir = if sdir != 0 { 1 } else { 0 };
            self.next_step_dir = dir;
            self.steps.push(RecordedStep {
                sdir: dir,
                print_time,
                step_time,
            });
            0
        }

        #[inline(always)]
        fn commit(&mut self) -> i32 {
            self.commit_count += 1;
            0
        }
    }

    use crate::kinematics::{
        cartesian_stepper_alloc, corexy_stepper_alloc, extruder_set_pressure_advance,
        extruder_stepper_alloc, extruder_stepper_free, input_shaper_alloc,
        input_shaper_set_shaper_params, input_shaper_set_sk, polar_stepper_alloc,
    };
    use crate::trapq::{trapq_alloc, trapq_append, trapq_free};

    extern "C" {
        fn free(ptr: *mut c_void);
    }

    #[test]
    fn test_analytical_step_times_and_direction_reversal() {
        unsafe {
            let tq = trapq_alloc();
            let sk = cartesian_stepper_alloc(b'x' as c_char);
            let step_dist = 0.01;
            itersolve_set_trapq(sk, tq, step_dist);
            itersolve_set_position(sk, 0.0, 0.0, 0.0);
            assert_eq!(itersolve_get_trapq(sk), tq);

            // Constant velocity 10 mm/s for 0.1s (1.0 mm = 100 steps at 0.01 mm),
            // followed immediately by -10 mm/s reversal back to 0.0 mm!
            trapq_append(tq, 1.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 10.0, 10.0, 0.0);
            trapq_append(tq, 1.1, 0.0, 0.1, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 10.0, 10.0, 0.0);

            assert_eq!(itersolve_check_active(sk, 0.5), 0.0);
            assert!((itersolve_check_active(sk, 1.5) - 1.0).abs() < 1e-12);

            let mut sc = StepCompress::new(1);
            let ret = itersolve_generate_steps(sk, &mut sc, 1.5);
            assert_eq!(ret, 0);
            // 100 forward steps (sdir=1) at 1.0 + (k + 0.5) * 0.001, then 100 reverse steps (sdir=0)
            assert_eq!(sc.steps.len(), 200);
            for k in 0..100 {
                let st = sc.steps[k];
                assert_eq!(st.sdir, 1);
                let abs_t = st.print_time + st.step_time;
                let expected_t = 1.0 + ((k as f64) + 0.5) * 0.001;
                assert!((abs_t - expected_t).abs() <= 1e-9);
            }
            for k in 0..100 {
                let st = sc.steps[100 + k];
                assert_eq!(st.sdir, 0);
                let abs_t = st.print_time + st.step_time;
                let expected_t = 1.1 + ((k as f64) + 0.5) * 0.001;
                assert!((abs_t - expected_t).abs() <= 1e-9);
            }
            assert!((itersolve_get_commanded_pos(sk) - 0.0).abs() < 1e-12);
            assert!(sc.commit_count > 0);

            free(sk as *mut c_void);
            trapq_free(tq);
        }
    }

    #[test]
    fn test_monomorphized_fast_paths_zero_ulp_parity_with_general_eval() {
        unsafe {
            let build_xy_trace = |tq: *mut TrapQ| {
                let mut pt = 1.0;
                let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
                // Mix diagonals, pure-Z inactive moves (testing pre/post-active skip_count
                // backtracking!), sharp reversals, and short gaps.
                let segments: &[(f64, f64, f64, f64, f64, f64, f64, f64)] = &[
                    (0.015, 0.030, 0.015, 0.8, 0.6, 0.0, 80.0, 4000.0),
                    (0.010, 0.020, 0.010, -0.6, 0.8, 0.0, 60.0, 5000.0),
                    // Pure Z move (inactive for XY steppers, triggers post_active + pre_active!)
                    (0.010, 0.080, 0.010, 0.0, 0.0, 1.0, 10.0, 500.0),
                    // Another pure Z move so skip_count > 1!
                    (0.010, 0.080, 0.010, 0.0, 0.0, -1.0, 10.0, 500.0),
                    (0.020, 0.040, 0.020, -1.0, 0.0, 0.0, 100.0, 5000.0),
                    (0.010, 0.015, 0.010, 0.70710678, -0.70710678, 0.0, 50.0, 4500.0),
                ];
                for &(at, ct, dt, rx, ry, rz, cv, acc) in segments {
                    trapq_append(tq, pt, at, ct, dt, x, y, z, rx, ry, rz, 0.0, cv, acc);
                    let dist = 0.5 * acc * at * at + cv * ct + (cv * dt - 0.5 * acc * dt * dt);
                    x += rx * dist;
                    y += ry * dist;
                    z += rz * dist;
                    pt += at + ct + dt;
                }
            };

            let tq_fast = trapq_alloc();
            let tq_gen = trapq_alloc();
            build_xy_trace(tq_fast);
            build_xy_trace(tq_gen);
            trapq_check_sentinels(tq_fast);
            trapq_check_sentinels(tq_gen);

            // ShapedCoreXYMinus (`-`) with asymmetric MZV + 2HUMP_EI
            let orig_fast = corexy_stepper_alloc(b'-' as c_char);
            let orig_gen = corexy_stepper_alloc(b'-' as c_char);
            let is_fast = input_shaper_alloc();
            let is_gen = input_shaper_alloc();
            input_shaper_set_sk(is_fast, orig_fast);
            input_shaper_set_sk(is_gen, orig_gen);

            let ax = [0.24, 0.52, 0.24];
            let tx = [0.0, 0.018, 0.036];
            let ay = [0.16, 0.34, 0.34, 0.16];
            let ty = [0.0, 0.016, 0.032, 0.048];
            for &is in &[is_fast, is_gen] {
                input_shaper_set_shaper_params(is, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr());
                input_shaper_set_shaper_params(is, b'y' as c_char, 4, ay.as_ptr(), ty.as_ptr());
                itersolve_set_position(is, 0.0, 0.0, 0.0);
            }
            itersolve_set_trapq(is_fast, tq_fast, 0.0125);
            itersolve_set_trapq(is_gen, tq_gen, 0.0125);

            let mut sc_fast = StepCompress::new(1);
            let mut sc_gen = StepCompress::new(1);

            // Flush incrementally in 50ms windows just like Klipper's BGFLUSH
            let mut ft = 1.05;
            while ft <= 2.0 {
                assert_eq!(itersolve_generate_steps(is_fast, &mut sc_fast, ft), 0);
                let last_ft = (*is_gen).last_flush_time;
                (*is_gen).last_flush_time = ft;
                assert_eq!(
                    generate_steps_with(&mut *is_gen, &mut sc_gen, &*tq_gen, last_ft, ft, GeneralEval),
                    0
                );
                ft += 0.05;
            }

            assert!(sc_fast.steps.len() > 200);
            assert_eq!(sc_fast.steps.len(), sc_gen.steps.len());
            for (a, b) in sc_fast.steps.iter().zip(sc_gen.steps.iter()) {
                assert_eq!(a.sdir, b.sdir);
                assert_eq!(a.print_time.to_bits(), b.print_time.to_bits());
                assert_eq!(a.step_time.to_bits(), b.step_time.to_bits());
            }
            assert_eq!(
                (*is_fast).commanded_pos.to_bits(),
                (*is_gen).commanded_pos.to_bits()
            );

            free(is_fast as *mut c_void);
            free(is_gen as *mut c_void);
            free(orig_fast as *mut c_void);
            free(orig_gen as *mut c_void);
            trapq_free(tq_fast);
            trapq_free(tq_gen);
        }
    }

    #[test]
    fn test_extruder_pa_and_polar_wraparound_step_generation() {
        unsafe {
            // 1. Extruder with dynamic PA step generation + error propagation check
            let tq_e = trapq_alloc();
            let es = extruder_stepper_alloc();
            itersolve_set_trapq(es, tq_e, 0.005);
            itersolve_set_position(es, 0.0, 0.0, 0.0);
            extruder_set_pressure_advance(es, 1.0, 0.045, 0.040);

            trapq_append(tq_e, 1.0, 0.04, 0.08, 0.04, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 20.0, 500.0);
            let mut sc_e = StepCompress::new(1);
            assert_eq!(itersolve_generate_steps(es, &mut sc_e, 1.5), 0);
            // Total nominal extrusion = 0.5*500*0.0016 + 20*0.08 + (20*0.04 - 0.4) = 0.4 + 1.6 + 0.4 = 2.4 mm
            // After PA settles post-move, final commanded_pos must return to ~2.4 mm (480 steps * 0.005)
            assert!((itersolve_get_commanded_pos(es) - 2.4).abs() <= 0.005);
            assert!(!sc_e.steps.is_empty());

            // Test error propagation when StepCompress::append returns non-zero
            trapq_append(tq_e, 2.0, 0.0, 0.1, 0.0, 2.4, 0.0, 0.0, 1.0, 1.0, 0.0, 20.0, 20.0, 0.0);
            let mut sc_fail = StepCompress::new(1);
            sc_fail.fail_after = Some(3);
            assert_eq!(itersolve_generate_steps(es, &mut sc_fail, 2.5), -1);

            extruder_stepper_free(es);
            trapq_free(tq_e);

            // 2. Shaped Polar Angle stepper rotating across +pi / -pi seam
            let tq_p = trapq_alloc();
            let orig_pa = polar_stepper_alloc(b'a' as c_char);
            let is_pa = input_shaper_alloc();
            assert_eq!(input_shaper_set_sk(is_pa, orig_pa), 0);
            let a = [0.5, 0.5];
            let t = [0.0, 0.008];
            input_shaper_set_shaper_params(is_pa, b'x' as c_char, 2, a.as_ptr(), t.as_ptr());
            input_shaper_set_shaper_params(is_pa, b'y' as c_char, 2, a.as_ptr(), t.as_ptr());
            itersolve_set_trapq(is_pa, tq_p, 0.01);
            // Start in quadrant II (-10, +2) near +2.944 rad, move vertically across (-10, 0) into quadrant III (-10, -2)
            itersolve_set_position(is_pa, -10.0, 2.0, 0.0);
            trapq_append(tq_p, 1.0, 0.0, 0.2, 0.0, -10.0, 2.0, 0.0, 0.0, -1.0, 0.0, 20.0, 20.0, 0.0);

            let mut sc_p = StepCompress::new(1);
            assert_eq!(itersolve_generate_steps(is_pa, &mut sc_p, 1.5), 0);
            assert!(sc_p.steps.len() > 30);
            // post_cb forwarded through InputShaper must normalize commanded_pos back into [-pi, pi]!
            let final_ang = itersolve_get_commanded_pos(is_pa);
            assert!(
                (-core::f64::consts::PI..=core::f64::consts::PI).contains(&final_ang),
                "polar post_cb failed to normalize angle: {final_ang}"
            );

            free(is_pa as *mut c_void);
            free(orig_pa as *mut c_void);
            trapq_free(tq_p);
        }
    }

    #[test]
    fn test_optional_c_oracle_500_move_zero_ulp_parity() {
        let so_path = match std::env::var("K2CHELPER_REF_C_SO") {
            Ok(p) if !p.is_empty() => p,
            _ => return,
        };
        use crate::kinematics::{
            corexz_stepper_alloc, delta_stepper_alloc, deltesian_stepper_alloc,
            dual_carriage_alloc, dual_carriage_set_sk, dual_carriage_set_transform,
            generic_cartesian_stepper_alloc, generic_cartesian_stepper_set_coeffs,
            input_shaper_update_sk, rotary_delta_stepper_alloc, winch_stepper_alloc,
        };
        use crate::trapq::{
            trapq_extract_old, trapq_finalize_moves, trapq_set_position, PullMove,
        };
        use core::ffi::c_int;
        use std::ffi::CString;

        const RTLD_NOW: c_int = 2;
        extern "C" {
            fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
            fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        }

        #[repr(C)]
        #[derive(Clone, Copy)]
        struct CRecordedStep {
            sdir: i32,
            print_time: f64,
            step_time: f64,
        }

        unsafe fn sym<T>(h: *mut c_void, name: &str) -> T {
            let cs = CString::new(name).unwrap();
            let p = dlsym(h, cs.as_ptr());
            assert!(!p.is_null(), "missing C symbol {name}");
            core::mem::transmute_copy(&p)
        }

        unsafe {
            let c_so = CString::new(so_path).unwrap();
            let h = dlopen(c_so.as_ptr(), RTLD_NOW);
            assert!(!h.is_null(), "dlopen failed");

            let c_trapq_alloc: unsafe extern "C" fn() -> *mut c_void = sym(h, "trapq_alloc");
            let c_trapq_free: unsafe extern "C" fn(*mut c_void) = sym(h, "trapq_free");
            let c_trapq_check_sentinels: unsafe extern "C" fn(*mut c_void) =
                sym(h, "trapq_check_sentinels");
            let c_trapq_append: unsafe extern "C" fn(
                *mut c_void,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
                f64,
            ) = sym(h, "trapq_append");
            let c_trapq_finalize_moves: unsafe extern "C" fn(*mut c_void, f64, f64) =
                sym(h, "trapq_finalize_moves");
            let c_trapq_set_position: unsafe extern "C" fn(*mut c_void, f64, f64, f64, f64) =
                sym(h, "trapq_set_position");
            let c_trapq_extract_old: unsafe extern "C" fn(
                *mut c_void,
                *mut PullMove,
                c_int,
                f64,
                f64,
            ) -> c_int = sym(h, "trapq_extract_old");

            let c_itersolve_set_trapq: unsafe extern "C" fn(*mut c_void, *mut c_void, f64) =
                sym(h, "itersolve_set_trapq");
            let c_itersolve_set_position: unsafe extern "C" fn(*mut c_void, f64, f64, f64) =
                sym(h, "itersolve_set_position");
            let c_itersolve_get_commanded_pos: unsafe extern "C" fn(*mut c_void) -> f64 =
                sym(h, "itersolve_get_commanded_pos");
            let c_itersolve_generate_steps: unsafe extern "C" fn(
                *mut c_void,
                *mut c_void,
                f64,
            ) -> i32 = sym(h, "itersolve_generate_steps");

            let c_cartesian_alloc: unsafe extern "C" fn(c_char) -> *mut c_void =
                sym(h, "cartesian_stepper_alloc");
            let c_generic_alloc: unsafe extern "C" fn(f64, f64, f64) -> *mut c_void =
                sym(h, "generic_cartesian_stepper_alloc");
            let c_generic_set_coeffs: unsafe extern "C" fn(*mut c_void, f64, f64, f64) =
                sym(h, "generic_cartesian_stepper_set_coeffs");
            let c_corexy_alloc: unsafe extern "C" fn(c_char) -> *mut c_void =
                sym(h, "corexy_stepper_alloc");
            let c_corexz_alloc: unsafe extern "C" fn(c_char) -> *mut c_void =
                sym(h, "corexz_stepper_alloc");
            let c_delta_alloc: unsafe extern "C" fn(f64, f64, f64) -> *mut c_void =
                sym(h, "delta_stepper_alloc");
            let c_deltesian_alloc: unsafe extern "C" fn(f64, f64) -> *mut c_void =
                sym(h, "deltesian_stepper_alloc");
            let c_polar_alloc: unsafe extern "C" fn(c_char) -> *mut c_void =
                sym(h, "polar_stepper_alloc");
            let c_rotary_alloc: unsafe extern "C" fn(f64, f64, f64, f64, f64) -> *mut c_void =
                sym(h, "rotary_delta_stepper_alloc");
            let c_winch_alloc: unsafe extern "C" fn(f64, f64, f64) -> *mut c_void =
                sym(h, "winch_stepper_alloc");
            let c_dc_alloc: unsafe extern "C" fn() -> *mut c_void =
                sym(h, "dual_carriage_alloc");
            let c_dc_set_sk: unsafe extern "C" fn(*mut c_void, *mut c_void) =
                sym(h, "dual_carriage_set_sk");
            let c_dc_set_transform: unsafe extern "C" fn(*mut c_void, c_char, f64, f64) -> c_int =
                sym(h, "dual_carriage_set_transform");
            let c_is_alloc: unsafe extern "C" fn() -> *mut c_void =
                sym(h, "input_shaper_alloc");
            let c_is_set_sk: unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int =
                sym(h, "input_shaper_set_sk");
            let c_is_update_sk: unsafe extern "C" fn(*mut c_void) =
                sym(h, "input_shaper_update_sk");
            let c_is_set_params: unsafe extern "C" fn(
                *mut c_void,
                c_char,
                c_int,
                *const f64,
                *const f64,
            ) -> c_int = sym(h, "input_shaper_set_shaper_params");
            let c_ext_alloc: unsafe extern "C" fn() -> *mut c_void =
                sym(h, "extruder_stepper_alloc");
            let c_ext_free: unsafe extern "C" fn(*mut c_void) = sym(h, "extruder_stepper_free");
            let c_ext_set_pa: unsafe extern "C" fn(*mut c_void, f64, f64, f64) =
                sym(h, "extruder_set_pressure_advance");

            let mock_sc_alloc: unsafe extern "C" fn(i32) -> *mut c_void = sym(h, "mock_sc_alloc");
            let mock_sc_free: unsafe extern "C" fn(*mut c_void) = sym(h, "mock_sc_free");
            let mock_sc_len: unsafe extern "C" fn(*mut c_void) -> i32 = sym(h, "mock_sc_len");
            let mock_sc_commits: unsafe extern "C" fn(*mut c_void) -> i32 =
                sym(h, "mock_sc_commits");
            let mock_sc_steps: unsafe extern "C" fn(*mut c_void) -> *const CRecordedStep =
                sym(h, "mock_sc_steps");

            let assert_steps_eq = |label: &str, r_sc: &StepCompress, c_sc: *mut c_void| {
                let c_len = mock_sc_len(c_sc) as usize;
                assert_eq!(r_sc.steps.len(), c_len, "{label}: step count mismatch");
                assert_eq!(
                    r_sc.commit_count,
                    mock_sc_commits(c_sc) as usize,
                    "{label}: commit count mismatch"
                );
                let c_slice = core::slice::from_raw_parts(mock_sc_steps(c_sc), c_len);
                for (idx, (rs, cs)) in r_sc.steps.iter().zip(c_slice.iter()).enumerate() {
                    let cs_conv = RecordedStep {
                        sdir: cs.sdir,
                        print_time: cs.print_time,
                        step_time: cs.step_time,
                    };
                    assert_eq!(rs.sdir, cs_conv.sdir, "{label} step {idx} sdir");
                    assert_eq!(
                        rs.print_time.to_bits(),
                        cs_conv.print_time.to_bits(),
                        "{label} step {idx} print_time: {} vs {}",
                        rs.print_time,
                        cs_conv.print_time
                    );
                    assert_eq!(
                        rs.step_time.to_bits(),
                        cs_conv.step_time.to_bits(),
                        "{label} step {idx} step_time: {} vs {} (diff={:e})",
                        rs.step_time,
                        cs_conv.step_time,
                        rs.step_time - cs_conv.step_time
                    );
                }
            };

            // --- Part 1: 500-Move ShapedCoreXY (+/-) + Z + ExtruderPA Differential Trace ---
            let r_tq = trapq_alloc();
            let c_tq = c_trapq_alloc();
            let r_etq = trapq_alloc();
            let c_etq = c_trapq_alloc();

            let r_orig_x = corexy_stepper_alloc(b'+' as c_char);
            let r_orig_y = corexy_stepper_alloc(b'-' as c_char);
            let r_is_x = input_shaper_alloc();
            let r_is_y = input_shaper_alloc();
            let r_z = cartesian_stepper_alloc(b'z' as c_char);
            let r_e = extruder_stepper_alloc();
            input_shaper_set_sk(r_is_x, r_orig_x);
            input_shaper_set_sk(r_is_y, r_orig_y);

            let c_orig_x = c_corexy_alloc(b'+' as c_char);
            let c_orig_y = c_corexy_alloc(b'-' as c_char);
            let c_is_x = c_is_alloc();
            let c_is_y = c_is_alloc();
            let c_z = c_cartesian_alloc(b'z' as c_char);
            let c_e = c_ext_alloc();
            c_is_set_sk(c_is_x, c_orig_x);
            c_is_set_sk(c_is_y, c_orig_y);

            let ax = [0.24, 0.52, 0.24];
            let tx = [0.0, 0.018, 0.036];
            let ay = [0.16, 0.34, 0.34, 0.16];
            let ty = [0.0, 0.016, 0.032, 0.048];
            for &r_is in &[r_is_x, r_is_y] {
                input_shaper_set_shaper_params(r_is, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr());
                input_shaper_set_shaper_params(r_is, b'y' as c_char, 4, ay.as_ptr(), ty.as_ptr());
                itersolve_set_trapq(r_is, r_tq, 0.0125);
                itersolve_set_position(r_is, 50.0, 50.0, 5.0);
            }
            itersolve_set_trapq(r_z, r_tq, 0.0025);
            itersolve_set_position(r_z, 50.0, 50.0, 5.0);
            itersolve_set_trapq(r_e, r_etq, 0.004);
            itersolve_set_position(r_e, 0.0, 0.0, 0.0);

            for &c_is in &[c_is_x, c_is_y] {
                c_is_set_params(c_is, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr());
                c_is_set_params(c_is, b'y' as c_char, 4, ay.as_ptr(), ty.as_ptr());
                c_itersolve_set_trapq(c_is, c_tq, 0.0125);
                c_itersolve_set_position(c_is, 50.0, 50.0, 5.0);
            }
            c_itersolve_set_trapq(c_z, c_tq, 0.0025);
            c_itersolve_set_position(c_z, 50.0, 50.0, 5.0);
            c_itersolve_set_trapq(c_e, c_etq, 0.004);
            c_itersolve_set_position(c_e, 0.0, 0.0, 0.0);

            extruder_set_pressure_advance(r_e, 1.0, 0.042, 0.040);
            c_ext_set_pa(c_e, 1.0, 0.042, 0.040);

            let (mut r_sc_x, mut r_sc_y, mut r_sc_z, mut r_sc_e) = (
                StepCompress::new(1),
                StepCompress::new(1),
                StepCompress::new(1),
                StepCompress::new(1),
            );
            let (c_sc_x, c_sc_y, c_sc_z, c_sc_e) = (
                mock_sc_alloc(1),
                mock_sc_alloc(1),
                mock_sc_alloc(1),
                mock_sc_alloc(1),
            );

            let (mut pt, mut x, mut y, mut z, mut e) = (1.0f64, 50.0f64, 50.0f64, 5.0f64, 0.0f64);
            let mut last_gen = 0.0f64;

            for i in 0..500usize {
                if i == 250 {
                    // >12s idle gap + dynamic PA change!
                    pt += 12.5;
                    extruder_set_pressure_advance(r_e, pt, 0.065, 0.036);
                    c_ext_set_pa(c_e, pt, 0.065, 0.036);
                } else if i == 375 {
                    extruder_set_pressure_advance(r_e, pt, 0.025, 0.044);
                    c_ext_set_pa(c_e, pt, 0.025, 0.044);
                }

                let ang = (i as f64) * 0.37;
                let (rx, ry, rz) = if i % 25 == 24 {
                    (0.0, 0.0, if (i / 25) % 2 == 0 { 1.0 } else { -1.0 })
                } else {
                    (ang.cos(), ang.sin(), 0.0)
                };
                let tiny = i % 19 == 7;
                let (at, ct, dt, sv, cv, acc) = if tiny {
                    (0.001, 0.001, 0.001, 0.0, 5.0, 5000.0)
                } else if rz != 0.0 {
                    (0.01, 0.02, 0.01, 0.0, 10.0, 1000.0)
                } else {
                    (0.012, 0.024, 0.012, 10.0, 130.0, 10000.0)
                };

                trapq_append(r_tq, pt, at, ct, dt, x, y, z, rx, ry, rz, sv, cv, acc);
                c_trapq_append(c_tq, pt, at, ct, dt, x, y, z, rx, ry, rz, sv, cv, acc);

                let dist = (sv + 0.5 * acc * at) * at + cv * ct + (cv - 0.5 * acc * dt) * dt;
                if rz == 0.0 {
                    let er = if i % 17 == 0 { -0.1 } else { 0.05 };
                    let can_pa = if er > 0.0 { 1.0 } else { 0.0 };
                    trapq_append(
                        r_etq,
                        pt,
                        at,
                        ct,
                        dt,
                        e,
                        0.0,
                        0.0,
                        1.0,
                        can_pa,
                        0.0,
                        sv * er,
                        cv * er,
                        acc * er,
                    );
                    c_trapq_append(
                        c_etq,
                        pt,
                        at,
                        ct,
                        dt,
                        e,
                        0.0,
                        0.0,
                        1.0,
                        can_pa,
                        0.0,
                        sv * er,
                        cv * er,
                        acc * er,
                    );
                    e += dist * er;
                }

                x += rx * dist;
                y += ry * dist;
                z += rz * dist;
                pt += at + ct + dt;

                if i % 10 == 9 {
                    let gen_t = pt - 0.06;
                    if gen_t > last_gen {
                        c_trapq_check_sentinels(c_tq);
                        c_trapq_check_sentinels(c_etq);

                        assert_eq!(itersolve_generate_steps(r_is_x, &mut r_sc_x, gen_t), 0);
                        assert_eq!(itersolve_generate_steps(r_is_y, &mut r_sc_y, gen_t), 0);
                        assert_eq!(itersolve_generate_steps(r_z, &mut r_sc_z, gen_t), 0);
                        assert_eq!(itersolve_generate_steps(r_e, &mut r_sc_e, gen_t), 0);

                        assert_eq!(c_itersolve_generate_steps(c_is_x, c_sc_x, gen_t), 0);
                        assert_eq!(c_itersolve_generate_steps(c_is_y, c_sc_y, gen_t), 0);
                        assert_eq!(c_itersolve_generate_steps(c_z, c_sc_z, gen_t), 0);
                        assert_eq!(c_itersolve_generate_steps(c_e, c_sc_e, gen_t), 0);

                        let free_t = gen_t - 0.1;
                        let clear_t = (gen_t - 2.0).max(0.0);
                        if free_t > 0.0 {
                            trapq_finalize_moves(r_tq, free_t, clear_t);
                            c_trapq_finalize_moves(c_tq, free_t, clear_t);
                            trapq_finalize_moves(r_etq, free_t, clear_t);
                            c_trapq_finalize_moves(c_etq, free_t, clear_t);
                        }
                        last_gen = gen_t;
                    }
                }
            }

            let final_t = pt + 0.5;
            c_trapq_check_sentinels(c_tq);
            c_trapq_check_sentinels(c_etq);
            itersolve_generate_steps(r_is_x, &mut r_sc_x, final_t);
            itersolve_generate_steps(r_is_y, &mut r_sc_y, final_t);
            itersolve_generate_steps(r_z, &mut r_sc_z, final_t);
            itersolve_generate_steps(r_e, &mut r_sc_e, final_t);
            c_itersolve_generate_steps(c_is_x, c_sc_x, final_t);
            c_itersolve_generate_steps(c_is_y, c_sc_y, final_t);
            c_itersolve_generate_steps(c_z, c_sc_z, final_t);
            c_itersolve_generate_steps(c_e, c_sc_e, final_t);

            assert_steps_eq("ShapedCoreXY+", &r_sc_x, c_sc_x);
            assert_steps_eq("ShapedCoreXY-", &r_sc_y, c_sc_y);
            assert_steps_eq("CartesianZ", &r_sc_z, c_sc_z);
            assert_steps_eq("ExtruderPA", &r_sc_e, c_sc_e);

            assert_eq!(
                itersolve_get_commanded_pos(r_is_x).to_bits(),
                c_itersolve_get_commanded_pos(c_is_x).to_bits()
            );
            assert_eq!(
                itersolve_get_commanded_pos(r_is_y).to_bits(),
                c_itersolve_get_commanded_pos(c_is_y).to_bits()
            );
            assert_eq!(
                itersolve_get_commanded_pos(r_e).to_bits(),
                c_itersolve_get_commanded_pos(c_e).to_bits()
            );

            // Compare trapq_set_position + trapq_extract_old bit-for-bit!
            trapq_set_position(r_tq, pt + 1.0, 1.0, 2.0, 3.0);
            c_trapq_set_position(c_tq, pt + 1.0, 1.0, 2.0, 3.0);
            let mut r_pulled = [PullMove::default(); 64];
            let mut c_pulled = [PullMove::default(); 64];
            let rn = trapq_extract_old(r_tq, r_pulled.as_mut_ptr(), 64, 0.0, pt + 5.0);
            let cn = c_trapq_extract_old(c_tq, c_pulled.as_mut_ptr(), 64, 0.0, pt + 5.0);
            assert_eq!(rn, cn);
            assert!(rn > 5);
            assert_eq!(&r_pulled[..rn as usize], &c_pulled[..cn as usize]);

            // --- Part 2: Secondary Kinematics Differential Parity ---
            let r_tq2 = trapq_alloc();
            let c_tq2 = c_trapq_alloc();
            // Circular/helical 3D curve crossing quadrant II <-> III (+/-pi polar seam!)
            trapq_append(
                r_tq2, 1.0, 0.02, 0.06, 0.02, -20.0, 5.0, 10.0, 0.2, -0.95, 0.24494897, 0.0, 50.0,
                2500.0,
            );
            c_trapq_append(
                c_tq2, 1.0, 0.02, 0.06, 0.02, -20.0, 5.0, 10.0, 0.2, -0.95, 0.24494897, 0.0, 50.0,
                2500.0,
            );
            c_trapq_check_sentinels(c_tq2);

            let r_gc = generic_cartesian_stepper_alloc(1.0, 0.0, 0.0);
            let c_gc = c_generic_alloc(1.0, 0.0, 0.0);
            let r_gc_is = input_shaper_alloc();
            let c_gc_is = c_is_alloc();
            input_shaper_set_sk(r_gc_is, r_gc);
            c_is_set_sk(c_gc_is, c_gc);
            generic_cartesian_stepper_set_coeffs(r_gc, 0.75, -0.5, 0.25);
            c_generic_set_coeffs(c_gc, 0.75, -0.5, 0.25);
            input_shaper_update_sk(r_gc_is);
            c_is_update_sk(c_gc_is);

            let r_dc_base = cartesian_stepper_alloc(b'x' as c_char);
            let c_dc_base = c_cartesian_alloc(b'x' as c_char);
            let r_dc = dual_carriage_alloc();
            let c_dc = c_dc_alloc();
            dual_carriage_set_sk(r_dc, r_dc_base);
            c_dc_set_sk(c_dc, c_dc_base);
            dual_carriage_set_transform(r_dc, b'x' as c_char, -1.0, 250.0);
            c_dc_set_transform(c_dc, b'x' as c_char, -1.0, 250.0);

            let pairs: Vec<(&str, *mut StepperKinematics, *mut c_void)> = vec![
                ("CartesianX", cartesian_stepper_alloc(b'x' as c_char), c_cartesian_alloc(b'x' as c_char)),
                ("CartesianY", cartesian_stepper_alloc(b'y' as c_char), c_cartesian_alloc(b'y' as c_char)),
                ("CoreXZ+", corexz_stepper_alloc(b'+' as c_char), c_corexz_alloc(b'+' as c_char)),
                ("CoreXZ-", corexz_stepper_alloc(b'-' as c_char), c_corexz_alloc(b'-' as c_char)),
                ("GenericShaped", r_gc_is, c_gc_is),
                ("Delta", delta_stepper_alloc(300.0 * 300.0, 120.0, 80.0), c_delta_alloc(300.0 * 300.0, 120.0, 80.0)),
                ("Deltesian", deltesian_stepper_alloc(280.0 * 280.0, 90.0), c_deltesian_alloc(280.0 * 280.0, 90.0)),
                ("PolarR", polar_stepper_alloc(b'r' as c_char), c_polar_alloc(b'r' as c_char)),
                ("PolarA", polar_stepper_alloc(b'a' as c_char), c_polar_alloc(b'a' as c_char)),
                ("RotaryDelta", rotary_delta_stepper_alloc(60.0, 250.0, 0.4, 120.0, 260.0), c_rotary_alloc(60.0, 250.0, 0.4, 120.0, 260.0)),
                ("Winch", winch_stepper_alloc(200.0, -150.0, 350.0), c_winch_alloc(200.0, -150.0, 350.0)),
                ("DualCarriage", r_dc, c_dc),
            ];

            for (name, r_sk, c_sk) in pairs {
                let sdist = if name == "RotaryDelta" || name == "PolarA" {
                    0.0005
                } else {
                    0.01
                };
                itersolve_set_trapq(r_sk, r_tq2, sdist);
                itersolve_set_position(r_sk, -20.0, 5.0, 10.0);
                c_itersolve_set_trapq(c_sk, c_tq2, sdist);
                c_itersolve_set_position(c_sk, -20.0, 5.0, 10.0);

                let mut r_sc2 = StepCompress::new(1);
                let c_sc2 = mock_sc_alloc(1);
                assert_eq!(itersolve_generate_steps(r_sk, &mut r_sc2, 1.5), 0);
                assert_eq!(c_itersolve_generate_steps(c_sk, c_sc2, 1.5), 0);
                assert!(!r_sc2.steps.is_empty(), "{name} generated 0 steps");
                assert_steps_eq(name, &r_sc2, c_sc2);
                assert_eq!(
                    itersolve_get_commanded_pos(r_sk).to_bits(),
                    c_itersolve_get_commanded_pos(c_sk).to_bits(),
                    "{name} commanded_pos mismatch"
                );
                mock_sc_free(c_sc2);
                free(r_sk as *mut c_void);
                free(c_sk);
            }

            free(r_gc as *mut c_void);
            free(c_gc);
            free(r_dc_base as *mut c_void);
            free(c_dc_base);
            trapq_free(r_tq2);
            c_trapq_free(c_tq2);

            mock_sc_free(c_sc_x);
            mock_sc_free(c_sc_y);
            mock_sc_free(c_sc_z);
            mock_sc_free(c_sc_e);
            extruder_stepper_free(r_e);
            c_ext_free(c_e);
            for p in [
                r_is_x as *mut c_void,
                r_is_y as *mut c_void,
                r_orig_x as *mut c_void,
                r_orig_y as *mut c_void,
                r_z as *mut c_void,
                c_is_x,
                c_is_y,
                c_orig_x,
                c_orig_y,
                c_z,
            ] {
                free(p);
            }
            trapq_free(r_tq);
            c_trapq_free(c_tq);
            trapq_free(r_etq);
            c_trapq_free(c_etq);
        }
    }

    #[test]
    #[ignore]
    fn bench_10k_moves_shaped_corexy_z2_extruder_pa() {
        use crate::trapq::trapq_finalize_moves;
        use std::time::Instant;
        unsafe {
            let tq = trapq_alloc();
            let etq = trapq_alloc();
            let ox = corexy_stepper_alloc(b'+' as c_char);
            let oy = corexy_stepper_alloc(b'-' as c_char);
            let ix = input_shaper_alloc();
            let iy = input_shaper_alloc();
            let z0 = cartesian_stepper_alloc(b'z' as c_char);
            let z1 = cartesian_stepper_alloc(b'z' as c_char);
            let ex = extruder_stepper_alloc();
            input_shaper_set_sk(ix, ox);
            input_shaper_set_sk(iy, oy);
            let ax = [0.24, 0.52, 0.24];
            let tx = [0.0, 0.018, 0.036];
            let ay = [0.16, 0.34, 0.34, 0.16];
            let ty = [0.0, 0.016, 0.032, 0.048];
            input_shaper_set_shaper_params(ix, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr());
            input_shaper_set_shaper_params(ix, b'y' as c_char, 4, ay.as_ptr(), ty.as_ptr());
            input_shaper_set_shaper_params(iy, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr());
            input_shaper_set_shaper_params(iy, b'y' as c_char, 4, ay.as_ptr(), ty.as_ptr());
            itersolve_set_trapq(ix, tq, 0.0125);
            itersolve_set_position(ix, 0.0, 0.0, 0.0);
            itersolve_set_trapq(iy, tq, 0.0125);
            itersolve_set_position(iy, 0.0, 0.0, 0.0);
            itersolve_set_trapq(z0, tq, 0.0025);
            itersolve_set_position(z0, 0.0, 0.0, 0.0);
            itersolve_set_trapq(z1, tq, 0.0025);
            itersolve_set_position(z1, 0.0, 0.0, 0.0);
            itersolve_set_trapq(ex, etq, 0.004);
            itersolve_set_position(ex, 0.0, 0.0, 0.0);
            extruder_set_pressure_advance(ex, 1.0, 0.042, 0.040);

            let mut scx = StepCompress::new(1);
            let mut scy = StepCompress::new(1);
            let mut scz0 = StepCompress::new(1);
            let mut scz1 = StepCompress::new(1);
            let mut sce = StepCompress::new(1);
            scx.steps.reserve(1_100_000);
            scy.steps.reserve(1_100_000);
            scz0.steps.reserve(65_536);
            scz1.steps.reserve(65_536);
            sce.steps.reserve(300_000);

            let t0 = Instant::now();
            let (mut pt, mut x, mut y, mut z, mut e) = (1.0f64, 0.0, 0.0, 0.0, 0.0);
            for i in 0..10_000usize {
                let ang = (i as f64) * 0.23;
                let mut rx = ang.cos();
                let mut ry = ang.sin();
                let mut rz = if i % 100 == 99 { 0.02 } else { 0.0 };
                let norm = (rx * rx + ry * ry + rz * rz).sqrt();
                rx /= norm;
                ry /= norm;
                rz /= norm;
                let (at, ct, dt, sv, cv, acc) = (0.004, 0.008, 0.004, 40.0, 120.0, 20000.0);
                trapq_append(tq, pt, at, ct, dt, x, y, z, rx, ry, rz, sv, cv, acc);
                let dist = (sv + 0.5 * acc * at) * at + cv * ct + (cv - 0.5 * acc * dt) * dt;
                trapq_append(
                    etq,
                    pt,
                    at,
                    ct,
                    dt,
                    e,
                    0.0,
                    0.0,
                    1.0,
                    1.0,
                    0.0,
                    sv * 0.04,
                    cv * 0.04,
                    acc * 0.04,
                );
                x += rx * dist;
                y += ry * dist;
                z += rz * dist;
                e += dist * 0.04;
                pt += at + ct + dt;
                if i % 20 == 19 {
                    let gt = pt - 0.06;
                    itersolve_generate_steps(ix, &mut scx, gt);
                    itersolve_generate_steps(iy, &mut scy, gt);
                    itersolve_generate_steps(z0, &mut scz0, gt);
                    itersolve_generate_steps(z1, &mut scz1, gt);
                    itersolve_generate_steps(ex, &mut sce, gt);
                    trapq_finalize_moves(tq, gt - 0.1, gt - 1.0);
                    trapq_finalize_moves(etq, gt - 0.1, gt - 1.0);
                }
            }
            itersolve_generate_steps(ix, &mut scx, pt + 0.5);
            itersolve_generate_steps(iy, &mut scy, pt + 0.5);
            itersolve_generate_steps(z0, &mut scz0, pt + 0.5);
            itersolve_generate_steps(z1, &mut scz1, pt + 0.5);
            itersolve_generate_steps(ex, &mut sce, pt + 0.5);
            let elapsed = t0.elapsed().as_secs_f64();
            let total_steps =
                scx.steps.len() + scy.steps.len() + scz0.steps.len() + scz1.steps.len() + sce.steps.len();
            assert_eq!(total_steps, 2_475_810);
            println!(
                "Rust k2chelper  : {:.2} ms  |  {} total steps  |  {:.2} M steps/sec",
                elapsed * 1000.0,
                total_steps,
                (total_steps as f64 / elapsed) / 1e6
            );

            extruder_stepper_free(ex);
            free(ix as *mut c_void);
            free(iy as *mut c_void);
            free(ox as *mut c_void);
            free(oy as *mut c_void);
            free(z0 as *mut c_void);
            free(z1 as *mut c_void);
            trapq_free(tq);
            trapq_free(etq);
        }
    }

    #[test]
    fn test_cubic_scurve_window_0ulp_parity() {
        use crate::kinematics::{
            corexy_stepper_alloc, extruder_calc_position_inline, extruder_set_pressure_advance,
            extruder_stepper_alloc, extruder_stepper_free, input_shaper_alloc,
            input_shaper_set_shaper_params, input_shaper_set_sk, shaper_calc_axis_fast,
        };
        use crate::trapq::{trapq_alloc, trapq_free};

        unsafe {
            let tq = trapq_alloc();
            let etq = trapq_alloc();
            let tq_ref = &mut *tq;
            let etq_ref = &mut *etq;

            // Populate 30 seven-segment cubic S-curve moves (210 segments, mixing c3 != 0 and c3 == 0,
            // plus interior long segments > 0.060s and short micro-segments < 0.002s).
            let mut pt = 1.0;
            let (mut x, mut y, z, mut e) = (100.0, 100.0, 5.0, 0.0);
            for mv in 0..30 {
                let ang = (mv as f64) * 0.43;
                let rx = libm_cos_approx(ang);
                let ry = libm_sin_approx(ang);
                let norm = (rx * rx + ry * ry).sqrt();
                let (ux, uy) = (rx / norm, ry / norm);
                let jerk = 400_000.0;
                let tj = 0.0025; // a_max = 1000 * 10 = 1000 mm/s^2 ramp
                let ta = 0.0030;
                let tc = if mv % 7 == 0 { 0.065 } else { 0.006 };
                let a_peak = jerk * tj;

                // Build symmetric 7-segment S-curve starting and ending at v0 = 20 mm/s
                let seg_specs: [(f64, f64); 7] = [
                    (tj, jerk),
                    (ta, 0.0),
                    (tj, -jerk),
                    (tc, 0.0),
                    (tj, -jerk),
                    (ta, 0.0),
                    (tj, jerk),
                ];
                let mut v = 20.0;
                let mut a = 0.0;
                for (dt, j) in seg_specs {
                    let seg_xyz = MoveSeg {
                        print_time: pt,
                        move_t: dt,
                        c1: v,
                        c2: 0.5 * a,
                        c3: (1.0 / 6.0) * j,
                        start_pos: Coord::new(x, y, z),
                        axes_r: Coord::new(ux, uy, 0.0),
                    };
                    let er = 0.045;
                    let seg_e = MoveSeg {
                        print_time: pt,
                        move_t: dt,
                        c1: v * er,
                        c2: 0.5 * a * er,
                        c3: (1.0 / 6.0) * j * er,
                        start_pos: Coord::new(e, 0.0, 0.0),
                        axes_r: Coord::new(1.0, if mv % 9 == 4 { 0.0 } else { 1.0 }, 0.0),
                    };
                    let d_xyz = seg_xyz.get_distance(dt);
                    let d_e = seg_e.get_distance(dt);
                    tq_ref.add_move(seg_xyz);
                    etq_ref.add_move(seg_e);
                    x += ux * d_xyz;
                    y += uy * d_xyz;
                    e += d_e;
                    v += a * dt + 0.5 * j * dt * dt;
                    a += j * dt;
                    pt += dt;
                }
                let _ = a_peak;
            }
            tq_ref.check_sentinels();
            etq_ref.check_sentinels();
            assert!(tq_ref.has_cubic());
            assert!(etq_ref.has_cubic());

            // Configure ShapedCoreXY+ and ExtruderPA
            let ox = corexy_stepper_alloc(b'+' as c_char);
            let ix = input_shaper_alloc();
            input_shaper_set_sk(ix, ox);
            let ax = [0.25, 0.50, 0.25];
            let tx = [-0.011, 0.0, 0.011];
            let ay = [0.06, 0.24, 0.40, 0.24, 0.06];
            let ty = [-0.018, -0.009, 0.0, 0.009, 0.018];
            input_shaper_set_shaper_params(ix, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr());
            input_shaper_set_shaper_params(ix, b'y' as c_char, 5, ay.as_ptr(), ty.as_ptr());
            itersolve_set_trapq(ix, tq, 0.0125);

            let ex = extruder_stepper_alloc();
            extruder_set_pressure_advance(ex, 0.0, 0.045, 0.040);
            extruder_set_pressure_advance(ex, 1.35, 0.065, 0.040);
            itersolve_set_trapq(ex, etq, 0.002);

            // Verify 0-ULP pointwise evaluation parity across every segment in both queues
            let mut shaper_plan = ShaperCoreXYPlan::uninit();
            for pos in 1..(tq_ref.moves_len() - 1) {
                let cursor = MoveCursor::from_trapq(tq_ref, pos);
                let mt = cursor.m.move_t;
                shaper_plan.prepare::<true, true>(&*ix, cursor, 0.0, mt);
                for k in 0..=8 {
                    let t = mt * (k as f64 / 8.0);
                    let got = shaper_plan.eval::<true, true>(&*ix, cursor, t);
                    let exp = if let KinKind::InputShaper(ref is) = (*ix).kind {
                        shaper_calc_axis_fast::<0, true>(cursor, t, &is.sp[0])
                            + shaper_calc_axis_fast::<1, true>(cursor, t, &is.sp[1])
                    } else {
                        unreachable!()
                    };
                    assert_eq!(
                        got.to_bits(),
                        exp.to_bits(),
                        "ShaperCoreXYPlan cubic mismatch at seg={} t={}: got={} exp={}",
                        pos,
                        t,
                        got,
                        exp
                    );
                }
            }

            let mut pa_plan = PaMovePlan::uninit();
            for pos in 1..(etq_ref.moves_len() - 1) {
                let cursor = MoveCursor::from_trapq(etq_ref, pos);
                let mt = cursor.m.move_t;
                pa_plan.prepare::<true>(&*ex, cursor, 0.0, mt);
                for k in 0..=8 {
                    let t = mt * (k as f64 / 8.0);
                    let got = pa_plan.eval::<true>(&*ex, cursor, t);
                    let exp = if let KinKind::Extruder(ref es) = (*ex).kind {
                        extruder_calc_position_inline(es, cursor, t)
                    } else {
                        unreachable!()
                    };
                    assert_eq!(
                        got.to_bits(),
                        exp.to_bits(),
                        "PaMovePlan cubic mismatch at seg={} t={}: got={} exp={}",
                        pos,
                        t,
                        got,
                        exp
                    );
                }
            }

            // Also run full step generation via cubic fast path vs GeneralEval on identical clones
            itersolve_set_position(ix, 100.0, 100.0, 5.0);
            itersolve_set_position(ex, 0.0, 0.0, 0.0);
            let mut sc_ix = StepCompress::new(0);
            let mut sc_ex = StepCompress::new(0);
            assert_eq!(itersolve_generate_steps(ix, &mut sc_ix, pt + 0.2), 0);
            assert_eq!(itersolve_generate_steps(ex, &mut sc_ex, pt + 0.2), 0);
            assert!(sc_ix.steps.len() > 1000);
            assert!(sc_ex.steps.len() > 500);

            itersolve_set_position(ix, 100.0, 100.0, 5.0);
            (*ix).last_flush_time = 0.0;
            (*ix).last_move_time = 0.0;
            let mut sc_ix_gen = StepCompress::new(0);
            assert_eq!(
                generate_steps_with(&mut *ix, &mut sc_ix_gen, tq_ref, 0.0, pt + 0.2, GeneralEval),
                0
            );
            assert_eq!(sc_ix.steps, sc_ix_gen.steps);

            itersolve_set_position(ex, 0.0, 0.0, 0.0);
            (*ex).last_flush_time = 0.0;
            (*ex).last_move_time = 0.0;
            let mut sc_ex_gen = StepCompress::new(0);
            assert_eq!(
                generate_steps_with(&mut *ex, &mut sc_ex_gen, etq_ref, 0.0, pt + 0.2, GeneralEval),
                0
            );
            assert_eq!(sc_ex.steps, sc_ex_gen.steps);

            extruder_stepper_free(ex);
            free(ix as *mut core::ffi::c_void);
            free(ox as *mut core::ffi::c_void);
            trapq_free(tq);
            trapq_free(etq);
        }
    }

    fn libm_cos_approx(x: f64) -> f64 {
        x.cos()
    }

    fn libm_sin_approx(x: f64) -> f64 {
        x.sin()
    }

    #[test]
    fn test_all_monomorphized_kinematics_trap_cubic_and_cffi_guards() {
        unsafe {
            // CFFI null safety guards
            let mut dummy_sc = StepCompress::new(0);
            assert_eq!(itersolve_generate_steps(core::ptr::null_mut(), &mut dummy_sc, 1.0), 0);
            assert_eq!(itersolve_check_active(core::ptr::null_mut(), 1.0), 0.0);
            assert_eq!(itersolve_is_active_axis(core::ptr::null_mut(), b'x' as c_char), 0);

            // Build both a pure trapezoidal TrapQ and a cubic S-curve TrapQ with an inactive gap
            // between two active moves to exercise pre/post active windows and all monomorphized evals.
            let tq_trap = trapq_alloc();
            trapq_append(tq_trap, 1.0, 0.05, 0.10, 0.05, 0.0, 0.0, 0.0, 0.6, 0.8, 0.0, 0.0, 50.0, 1000.0);
            // Move 1 total distance = 1.25 + 5.0 + 1.25 = 7.5 mm -> end pos = (4.5, 6.0, 0.0)
            // Z-only move in the middle (inactive for X/Y): distance = 0.1 + 0.6 + 0.1 = 0.8 mm
            trapq_append(tq_trap, 1.25, 0.02, 0.06, 0.02, 4.5, 6.0, 0.0, 0.0, 0.0, 1.0, 0.0, 10.0, 500.0);
            // Second XY move after gap returning to (0.0, 0.0, 0.8)
            trapq_append(tq_trap, 1.50, 0.05, 0.10, 0.05, 4.5, 6.0, 0.8, -0.6, -0.8, 0.0, 0.0, 50.0, 1000.0);

            let tq_cubic = trapq_alloc();
            let segs = [
                MoveSeg {
                    print_time: 1.0,
                    move_t: 0.10,
                    c1: 0.0,
                    c2: 100.0,
                    c3: 500.0,
                    start_pos: Coord::new(0.0, 0.0, 0.0),
                    axes_r: Coord::new(0.6, 0.8, 0.0),
                },
                MoveSeg {
                    print_time: 1.15,
                    move_t: 0.10,
                    c1: 5.0,
                    c2: 0.0,
                    c3: 0.0,
                    start_pos: Coord::new(0.9, 1.2, 0.0),
                    axes_r: Coord::new(0.0, 0.0, 1.0),
                },
                MoveSeg {
                    print_time: 1.30,
                    move_t: 0.10,
                    c1: 20.0,
                    c2: -50.0,
                    c3: -200.0,
                    start_pos: Coord::new(0.9, 1.2, 0.5),
                    axes_r: Coord::new(-0.6, -0.8, 0.0),
                },
            ];
            crate::trapq_append_segs(tq_cubic, segs.as_ptr(), segs.len() as core::ffi::c_int);

            let assert_steps_match = |a: &[RecordedStep], b: &[RecordedStep], label: &str| {
                assert_eq!(a.len(), b.len(), "{label}: step count mismatch ({} vs {})", a.len(), b.len());
                for (i, (sa, sb)) in a.iter().zip(b.iter()).enumerate() {
                    assert_eq!(sa.sdir, sb.sdir, "{label}: sdir mismatch at step {i}");
                    let ta = sa.print_time + sa.step_time;
                    let tb = sb.print_time + sb.step_time;
                    assert!(
                        (ta - tb).abs() <= 2.0e-9,
                        "{label}: step {i} time mismatch: {ta} vs {tb} (diff={})",
                        (ta - tb).abs()
                    );
                }
            };

            // Test Cartesian X, Y, Z and CoreXY +, - against GeneralEval on both trap & cubic queues
            let axes_cart = [b'x', b'y', b'z'];
            for &ax in &axes_cart {
                for &(tq, t_end) in &[(tq_trap, 2.0), (tq_cubic, 1.6)] {
                    let sk = cartesian_stepper_alloc(ax as c_char);
                    assert_eq!(itersolve_is_active_axis(sk, ax as c_char), 1);
                    itersolve_set_trapq(sk, tq, 0.01);
                    itersolve_set_position(sk, 0.0, 0.0, 0.0);
                    assert!(itersolve_check_active(sk, 1.05) >= 0.0);
                    let mut sc_fast = StepCompress::new(0);
                    assert_eq!(itersolve_generate_steps(sk, &mut sc_fast, t_end), 0);
                    assert!(!sc_fast.steps.is_empty(), "axis {} generated 0 steps", ax as char);

                    // Compare against GeneralEval
                    itersolve_set_position(sk, 0.0, 0.0, 0.0);
                    (*sk).last_flush_time = 0.0;
                    (*sk).last_move_time = 0.0;
                    let mut sc_gen = StepCompress::new(0);
                    assert_eq!(generate_steps_with(&mut *sk, &mut sc_gen, &*tq, 0.0, t_end, GeneralEval), 0);
                    assert_steps_match(&sc_fast.steps, &sc_gen.steps, "Cartesian");

                    // Now wrap in InputShaper on that axis and compare fast ShapedCartesian vs GeneralEval
                    let is_sk = input_shaper_alloc();
                    input_shaper_set_sk(is_sk, sk);
                    let a = [0.25, 0.50, 0.25];
                    let t = [-0.010, 0.0, 0.010];
                    input_shaper_set_shaper_params(is_sk, ax as c_char, 3, a.as_ptr(), t.as_ptr());
                    itersolve_set_trapq(is_sk, tq, 0.01);
                    itersolve_set_position(is_sk, 0.0, 0.0, 0.0);
                    let mut sc_is_fast = StepCompress::new(0);
                    assert_eq!(itersolve_generate_steps(is_sk, &mut sc_is_fast, t_end), 0);

                    itersolve_set_position(is_sk, 0.0, 0.0, 0.0);
                    (*is_sk).last_flush_time = 0.0;
                    (*is_sk).last_move_time = 0.0;
                    let mut sc_is_gen = StepCompress::new(0);
                    assert_eq!(generate_steps_with(&mut *is_sk, &mut sc_is_gen, &*tq, 0.0, t_end, GeneralEval), 0);
                    assert_steps_match(&sc_is_fast.steps, &sc_is_gen.steps, "ShapedCartesian");

                    free(is_sk as *mut core::ffi::c_void);
                    free(sk as *mut core::ffi::c_void);
                }
            }

            // Test CoreXY `+` and `-` (both raw and shaped) on both trap and cubic queues
            for &ty in &[b'+', b'-'] {
                for &(tq, t_end) in &[(tq_trap, 2.0), (tq_cubic, 1.6)] {
                    let sk = corexy_stepper_alloc(ty as c_char);
                    assert_eq!(itersolve_is_active_axis(sk, b'x' as c_char), 1);
                    assert_eq!(itersolve_is_active_axis(sk, b'y' as c_char), 1);
                    assert_eq!(itersolve_is_active_axis(sk, b'z' as c_char), 0);
                    itersolve_set_trapq(sk, tq, 0.0125);
                    itersolve_set_position(sk, 0.0, 0.0, 0.0);
                    let mut sc_fast = StepCompress::new(0);
                    assert_eq!(itersolve_generate_steps(sk, &mut sc_fast, t_end), 0);

                    itersolve_set_position(sk, 0.0, 0.0, 0.0);
                    (*sk).last_flush_time = 0.0;
                    (*sk).last_move_time = 0.0;
                    let mut sc_gen = StepCompress::new(0);
                    assert_eq!(generate_steps_with(&mut *sk, &mut sc_gen, &*tq, 0.0, t_end, GeneralEval), 0);
                    assert_steps_match(&sc_fast.steps, &sc_gen.steps, "CoreXY");

                    let is_sk = input_shaper_alloc();
                    input_shaper_set_sk(is_sk, sk);
                    let a = [0.5, 0.5];
                    let t = [-0.008, 0.008];
                    input_shaper_set_shaper_params(is_sk, b'x' as c_char, 2, a.as_ptr(), t.as_ptr());
                    input_shaper_set_shaper_params(is_sk, b'y' as c_char, 2, a.as_ptr(), t.as_ptr());
                    itersolve_set_trapq(is_sk, tq, 0.0125);
                    itersolve_set_position(is_sk, 0.0, 0.0, 0.0);
                    let mut sc_is_fast = StepCompress::new(0);
                    assert_eq!(itersolve_generate_steps(is_sk, &mut sc_is_fast, t_end), 0);

                    itersolve_set_position(is_sk, 0.0, 0.0, 0.0);
                    (*is_sk).last_flush_time = 0.0;
                    (*is_sk).last_move_time = 0.0;
                    let mut sc_is_gen = StepCompress::new(0);
                    assert_eq!(generate_steps_with(&mut *is_sk, &mut sc_is_gen, &*tq, 0.0, t_end, GeneralEval), 0);
                    assert_steps_match(&sc_is_fast.steps, &sc_is_gen.steps, "ShapedCoreXY");

                    free(is_sk as *mut core::ffi::c_void);
                    free(sk as *mut core::ffi::c_void);
                }
            }

            trapq_free(tq_trap);
            trapq_free(tq_cubic);
        }
    }
}
