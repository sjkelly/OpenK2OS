//! All 12 Klipper stepper kinematics (`cartesian`, `generic_cartesian`, `corexy`,
//! `corexz`, `delta`, `deltesian`, `polar`, `rotary_delta`, `winch`,
//! `dual_carriage`, `input_shaper`, `extruder`).
//!
//! ### Critical `ffi_lib.free` (`libc::free`) Contract
//! In Klipper Python, every `*_stepper_alloc`, `input_shaper_alloc`, and
//! `dual_carriage_alloc` object EXCEPT `extruder_stepper_alloc` (which uses
//! `extruder_stepper_free`) is registered with `ffi_main.gc(..., ffi_lib.free)`.
//! Therefore:
//! 1. `StepperKinematics` is ALWAYS allocated as a single flat zeroed block via
//!    `calloc(1, size_of::<StepperKinematics>())` (`align_of <= 8`).
//! 2. Non-extruder variants store ALL state (including `InputShaper`'s 3x10
//!    shaper pulses) inline with ZERO secondary heap pointers.
//! 3. `Extruder` stores 16 `PaParams` inline (zero secondary allocations in
//!    normal operation) and spills to `malloc`/`realloc` only when >16 distinct
//!    PA updates are simultaneously queued, freeing expired entries in
//!    `extruder_set_pressure_advance` (matching the upstream `free(first_pa)`
//!    cherry-pick) and freeing everything in `extruder_stepper_free`.

use core::ffi::{c_char, c_int, c_void};
use core::f64::consts::PI;
use core::mem::MaybeUninit;
use core::ptr;

use crate::trapq::{Coord, HistoryBackCursor, MoveCursor, MoveSeg, TrapQ, NEVER_TIME};

pub const AF_X: i32 = 1 << 0;
pub const AF_Y: i32 = 1 << 1;
pub const AF_Z: i32 = 1 << 2;

const KIN_FLAGS: [i32; 3] = [AF_X, AF_Y, AF_Z];
pub const DUMMY_T: f64 = 500.0;
pub const MAX_SHAPER_PULSES: usize = 10;
pub const INLINE_PA_CAP: usize = 16;
const SYNCED_VE_CACHE_LEN: usize = 1024;
const SYNCED_VE_CACHE_MASK: usize = SYNCED_VE_CACHE_LEN - 1;

/// Per-`MoveSeg` L1/L2 cache entry for `SyncedVe` (`shaper_sync` + 2-state viscoelastic +
/// nonlinear Carreau-Yasuda PA). Indexed by `TrapQ` ring slot (`slot & 511`) and validated by
/// `(pa_gen, print_time, move_t, start_pos.x)` so `resolve_pa_seg_chord` (`2x fast_pow_pos`)
/// and full-segment `[0, move_t]` antiderivatives are computed ONCE per `MoveSeg` instead of
/// thousands of times across shaper pulses and Brent step-solver iterations.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SyncedVeSegCacheEntry {
    pt_bits: u64,
    mt_bits: u64,
    pa_gen: u32,
    _pad: u32,
    move_t: f64,
    half_mt2: f64,
    nom_tot0: f64,
    nom_x0: f64,
    nom_y0: f64,
    wx: f64,
    k_sec: f64,
    de0: f64,
    c1: f64,
    c2: f64,
    c3: f64,
    i_nom_rel: f64,
    w_nom_rel: f64,
    i_pa: f64,
    w_pa: f64,
}

#[cfg(not(target_env = "musl"))]
#[link(name = "m")]
extern "C" {}

#[cfg(not(target_env = "musl"))]
#[link(name = "c")]
extern "C" {}

extern "C" {
    fn calloc(nmemb: usize, size: usize) -> *mut c_void;
    fn realloc(ptr: *mut c_void, size: usize) -> *mut c_void;
    fn free(ptr: *mut c_void);

    fn sqrt(x: f64) -> f64;
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn atan2(y: f64, x: f64) -> f64;
}

#[inline(always)]
fn m_sqrt(x: f64) -> f64 {
    unsafe { sqrt(x) }
}

#[inline(always)]
fn m_sin(x: f64) -> f64 {
    unsafe { sin(x) }
}

#[inline(always)]
fn m_cos(x: f64) -> f64 {
    unsafe { cos(x) }
}

#[inline(always)]
fn m_atan2(y: f64, x: f64) -> f64 {
    unsafe { atan2(y, x) }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ShaperPulse {
    pub t: f64,
    pub a: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct ShaperPulses {
    pub num_pulses: usize,
    pub p_ind: usize,
    pub t_min: f64,
    pub t_max: f64,
    pub pulses: [ShaperPulse; MAX_SHAPER_PULSES],
}

impl Default for ShaperPulses {
    fn default() -> Self {
        Self {
            num_pulses: 0,
            p_ind: 0,
            t_min: 0.0,
            t_max: 0.0,
            pulses: [ShaperPulse::default(); MAX_SHAPER_PULSES],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShaperAxisMode {
    None,
    X,
    Y,
    Z,
    XYZ,
}

#[derive(Clone, Copy, Debug)]
pub struct InputShaperData {
    pub orig_sk: *mut StepperKinematics,
    pub mode: ShaperAxisMode,
    pub sp: [ShaperPulses; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct DualCarriageData {
    pub orig_sk: *mut StepperKinematics,
    pub x_scale: f64,
    pub x_offs: f64,
    pub y_scale: f64,
    pub y_offs: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct DeltaData {
    pub arm2: f64,
    pub tower_x: f64,
    pub tower_y: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct DeltesianData {
    pub arm2: f64,
    pub arm_x: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct RotaryDeltaData {
    pub cos: f64,
    pub sin: f64,
    pub shoulder_radius: f64,
    pub shoulder_height: f64,
    pub upper_arm2: f64,
    pub lower_arm2: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct PaParams {
    pub pressure_advance: f64,
    pub active_print_time: f64,
    /// Ostwald-de Waele shear-thinning exponent `n in [0.25, 1.0]` (`1.0` = Newtonian linear PA).
    pub pa_exponent: f64,
    /// Onset filament reference velocity `v_c` (mm/s of filament; `<= 0.0` = linear PA).
    pub pa_ref_vel: f64,
}

impl Default for PaParams {
    fn default() -> Self {
        Self {
            pressure_advance: 0.0,
            active_print_time: 0.0,
            pa_exponent: 1.0,
            pa_ref_vel: 0.0,
        }
    }
}

/// Pure-Rust `#![no_std]` IEEE-754 natural logarithm (`x > 0.0`) with `< 2 ULP` error and
/// zero external `libm` symbols (avoids `GLIBC_2.29` versioned math symbols on ARMv7).
#[inline(always)]
fn fast_ln_pos(x: f64) -> f64 {
    if !(x > 0.0) {
        return -1.0e300;
    }
    let bits = x.to_bits();
    let mut k = (((bits >> 52) & 0x7ff) as i32) - 1023;
    let mut m = f64::from_bits((bits & 0x000f_ffff_ffff_ffff) | 0x3ff0_0000_0000_0000);
    if m > core::f64::consts::SQRT_2 {
        m *= 0.5;
        k += 1;
    }
    let u = (m - 1.0) / (m + 1.0);
    let u2 = u * u;
    // Odd atanh series on |u| <= 3 - 2*sqrt(2) ~= 0.171573 (u^18 / 19 < 1e-18)
    let poly = 1.0
        + u2 * ((1.0 / 3.0)
            + u2 * ((1.0 / 5.0)
                + u2 * ((1.0 / 7.0)
                    + u2 * ((1.0 / 9.0)
                        + u2 * ((1.0 / 11.0)
                            + u2 * ((1.0 / 13.0) + u2 * ((1.0 / 15.0) + u2 * (1.0 / 17.0))))))));
    (k as f64) * core::f64::consts::LN_2 + 2.0 * u * poly
}

/// Pure-Rust `#![no_std]` IEEE-754 `exp(y)` on `[-600.0, 600.0]` with `< 2 ULP` error and
/// zero external `libm` symbols.
#[inline(always)]
fn fast_exp(y: f64) -> f64 {
    let yc = if y < -600.0 {
        -600.0
    } else if y > 600.0 {
        600.0
    } else {
        y
    };
    let kf = yc * core::f64::consts::LOG2_E;
    let k: i32 = if kf >= 0.0 {
        (kf + 0.5) as i32
    } else {
        (kf - 0.5) as i32
    };
    // Cody-Waite high/low split of ln(2)
    const LN2_HI: f64 = 6.93147180369123816490e-01;
    const LN2_LO: f64 = 1.90821492927058770002e-10;
    let kf_f = k as f64;
    let r = (yc - kf_f * LN2_HI) - kf_f * LN2_LO;
    // Degree-12 Taylor polynomial on |r| <= ln(2)/2 ~= 0.346574
    let exp_r = 1.0
        + r * (1.0
            + r * (0.5
                + r * ((1.0 / 6.0)
                    + r * ((1.0 / 24.0)
                        + r * ((1.0 / 120.0)
                            + r * ((1.0 / 720.0)
                                + r * ((1.0 / 5040.0)
                                    + r * ((1.0 / 40320.0)
                                        + r * ((1.0 / 362_880.0)
                                            + r * ((1.0 / 3_628_800.0)
                                                + r * ((1.0 / 39_916_800.0)
                                                    + r * (1.0 / 479_001_600.0))))))))))));
    let scale = f64::from_bits(((k + 1023) as u64) << 52);
    scale * exp_r
}

#[inline(always)]
fn fast_pow_pos(base: f64, exp: f64) -> f64 {
    if base <= 0.0 {
        return 0.0;
    }
    fast_exp(exp * fast_ln_pos(base))
}

#[inline(always)]
fn pa_is_nonlinear(p: PaParams) -> bool {
    p.pressure_advance > 0.0
        && p.pa_ref_vel > 0.0
        && p.pa_exponent > 0.0
        && (p.pa_exponent - 1.0).abs() > 1.0e-9
}

/// Carreau-regularized shear-thinning filament compression law:
///   `\Phi(v_e) = (k_0 * v_c / n) * ((1 + v_e / v_c)^n - 1)` for `v_e > 0`,
///   `\Phi(v_e) = k_0 * v_e` for `v_e <= 0` (`C^1`-continuous across `v_e = 0`:
///   `\Phi(0) = 0`, `\Phi'(0) = k_0`, exact `\Phi(v_e) = k_0 * v_e` at `n = 1`).
#[inline(always)]
pub fn pa_nonlinear_advance_mm(v_e: f64, k0: f64, n_raw: f64, v_c: f64) -> f64 {
    if k0 <= 0.0 {
        return 0.0;
    }
    if v_e <= 0.0 || v_c <= 0.0 || (n_raw - 1.0).abs() <= 1.0e-9 {
        return k0 * v_e;
    }
    let n = n_raw.clamp(0.25, 1.0);
    let ratio = 1.0 + v_e / v_c;
    (k0 * v_c / n) * (fast_pow_pos(ratio, n) - 1.0)
}

#[inline(always)]
fn pa_nonlinear_slope(v_e: f64, k0: f64, n_raw: f64, v_c: f64) -> f64 {
    if k0 <= 0.0 {
        return 0.0;
    }
    if v_e <= 0.0 || v_c <= 0.0 || (n_raw - 1.0).abs() <= 1.0e-9 {
        return k0;
    }
    let n = n_raw.clamp(0.25, 1.0);
    k0 * fast_pow_pos(1.0 + v_e / v_c, n - 1.0)
}

/// Resolve chord-secant `(eff_pa, delta_e0)` for a single `MoveSeg` so that
/// `\Delta e_{PA}(t) = delta_e0 + eff_pa * v_e(t)` matches `\Phi(v_0)` at `t = 0`
/// and `\Phi(v_1)` at `t = move_t` with exact `C^0` segment continuity and zero
/// overhead inside `eval_pa_antideriv`.
/// When linear (`pa_ref_vel <= 0` or `pa_exponent == 1.0`), returns `(p.pressure_advance, 0.0)`
/// in 0 extra FP ops.
#[inline(always)]
fn resolve_pa_seg_chord<const CUBIC: bool>(seg: &MoveSeg, p: PaParams) -> (f64, f64) {
    if seg.axes_r.y == 0.0 {
        return (0.0, 0.0);
    }
    if !pa_is_nonlinear(p) {
        return (p.pressure_advance, 0.0);
    }
    let dt = seg.move_t;
    let v0 = seg.c1;
    let v1 = if CUBIC && seg.c3 != 0.0 {
        seg.c1 + (2.0 * seg.c2 + 3.0 * seg.c3 * dt) * dt
    } else {
        seg.c1 + 2.0 * seg.c2 * dt
    };
    let phi0 = pa_nonlinear_advance_mm(v0, p.pressure_advance, p.pa_exponent, p.pa_ref_vel);
    let dv = v1 - v0;
    let k_sec = if dv.abs() > 1.0e-9 {
        let phi1 = pa_nonlinear_advance_mm(v1, p.pressure_advance, p.pa_exponent, p.pa_ref_vel);
        (phi1 - phi0) / dv
    } else {
        pa_nonlinear_slope(
            0.5 * (v0 + v1),
            p.pressure_advance,
            p.pa_exponent,
            p.pa_ref_vel,
        )
    };
    let delta_e0 = phi0 - k_sec * v0;
    (k_sec, delta_e0)
}

#[derive(Clone, Copy, Debug)]
pub struct ExtruderData {
    pub half_smooth_time: f64,
    pub inv_half_smooth_time2: f64,
    /// Explicit fast residual half-window (`<= 0.0` = auto-derive compact residual window from `half_smooth_time`).
    pub explicit_fast_hst: f64,
    pub fast_half_smooth_time: f64,
    pub inv_fast_half_smooth_time2: f64,
    /// Synchronize X/Y extrusion components directly with active `sp_x` / `sp_y` Input Shaper pulses.
    pub shaper_sync: bool,
    pub sp_x: ShaperPulses,
    pub sp_y: ShaperPulses,
    /// 2-State viscoelastic slow melt-pool relaxation half-window `h_2` (`0.0` = 1-state).
    pub slow_half_smooth_time: f64,
    pub inv_slow_half_smooth_time2: f64,
    pub slow_weight: f64,
    /// Asymmetric viscoelastic decompression/pre-charge lead `\delta t_{ve}` (s).
    pub ve_lead_s: f64,
    /// Closed-loop servo group-delay differential `\tau_{servo,E} - \tau_{servo,XY}` (s),
    /// shifting the entire extruder command (`fast_val` + `slow_pa`) by `+time_offset_s`.
    pub time_offset_s: f64,
    pub inline_pa: [PaParams; INLINE_PA_CAP],
    pub heap_pa: *mut PaParams,
    pub pa_len: usize,
    pub heap_cap: usize,
    pub seg_cache: *mut SyncedVeSegCacheEntry,
    pub pa_gen: u32,
}

impl ExtruderData {
    #[inline(always)]
    pub fn is_synced_or_viscoelastic_active(&self) -> bool {
        self.half_smooth_time > 0.0
            && ((self.shaper_sync && (self.sp_x.num_pulses > 0 || self.sp_y.num_pulses > 0))
                || (self.slow_weight > 0.0 && self.slow_half_smooth_time > 0.0)
                || self.time_offset_s.abs() > 1.0e-9)
    }

    #[inline(always)]
    pub fn effective_fast_window(&self) -> (f64, f64) {
        if self.fast_half_smooth_time > 0.0 && self.inv_fast_half_smooth_time2 > 0.0 {
            (self.fast_half_smooth_time, self.inv_fast_half_smooth_time2)
        } else {
            (self.half_smooth_time, self.inv_half_smooth_time2)
        }
    }

    #[inline(always)]
    pub fn refresh_derived_windows(&mut self) {
        if self.half_smooth_time <= 0.0 {
            self.fast_half_smooth_time = 0.0;
            self.inv_fast_half_smooth_time2 = 0.0;
            return;
        }
        let fh = if self.explicit_fast_hst > 0.0 {
            self.explicit_fast_hst.min(self.half_smooth_time).max(0.002)
        } else {
            let full_st = 2.0 * self.half_smooth_time;
            let auto_st = (0.40 * full_st).clamp(0.008, 0.022).min(full_st);
            0.5 * auto_st
        };
        self.fast_half_smooth_time = fh;
        self.inv_fast_half_smooth_time2 = 1.0 / (fh * fh);
    }

    #[inline(always)]
    pub fn max_reach_pre_post(&self) -> (f64, f64) {
        let hst = self.half_smooth_time;
        if hst <= 0.0 {
            return (0.0, 0.0);
        }
        let mut pre = hst;
        let mut post = hst;
        if self.shaper_sync {
            let (fh, _) = self.effective_fast_window();
            if self.sp_x.num_pulses > 0 {
                let x_pre = self.sp_x.t_max + fh;
                let x_post = -self.sp_x.t_min + fh;
                if x_pre > pre {
                    pre = x_pre;
                }
                if x_post > post {
                    post = x_post;
                }
            }
            if self.sp_y.num_pulses > 0 {
                let y_pre = self.sp_y.t_max + fh;
                let y_post = -self.sp_y.t_min + fh;
                if y_pre > pre {
                    pre = y_pre;
                }
                if y_post > post {
                    post = y_post;
                }
            }
        }
        if self.slow_weight > 0.0 && self.slow_half_smooth_time > 0.0 {
            let s_pre = self.slow_half_smooth_time + self.ve_lead_s;
            let s_post = self.slow_half_smooth_time - self.ve_lead_s;
            if s_pre > pre {
                pre = s_pre;
            }
            if s_post > post {
                post = s_post;
            }
        }
        (
            (pre + self.time_offset_s).max(0.0),
            (post - self.time_offset_s).max(0.0),
        )
    }

    #[inline(always)]
    pub fn pa_slice(&self) -> &[PaParams] {
        if self.heap_pa.is_null() {
            &self.inline_pa[..self.pa_len]
        } else {
            unsafe { core::slice::from_raw_parts(self.heap_pa, self.pa_len) }
        }
    }

    #[inline(always)]
    fn pa_mut_ptr(&mut self) -> *mut PaParams {
        if self.heap_pa.is_null() {
            self.inline_pa.as_mut_ptr()
        } else {
            self.heap_pa
        }
    }

    fn drop_front(&mut self, count: usize) {
        debug_assert!(count < self.pa_len);
        let new_len = self.pa_len - count;
        unsafe {
            let base = self.pa_mut_ptr();
            ptr::copy(base.add(count), base, new_len);
            self.pa_len = new_len;
            if !self.heap_pa.is_null() && new_len <= INLINE_PA_CAP {
                ptr::copy_nonoverlapping(self.heap_pa, self.inline_pa.as_mut_ptr(), new_len);
                free(self.heap_pa as *mut c_void);
                self.heap_pa = ptr::null_mut();
                self.heap_cap = 0;
            }
        }
    }

    fn push_pa(&mut self, item: PaParams) {
        unsafe {
            if self.heap_pa.is_null() {
                if self.pa_len < INLINE_PA_CAP {
                    self.inline_pa[self.pa_len] = item;
                    self.pa_len += 1;
                    return;
                }
                let new_cap = INLINE_PA_CAP * 2;
                let bytes = new_cap * core::mem::size_of::<PaParams>();
                let buf = calloc(1, bytes) as *mut PaParams;
                if buf.is_null() {
                    return;
                }
                ptr::copy_nonoverlapping(self.inline_pa.as_ptr(), buf, self.pa_len);
                *buf.add(self.pa_len) = item;
                self.heap_pa = buf;
                self.heap_cap = new_cap;
                self.pa_len += 1;
            } else {
                if self.pa_len == self.heap_cap {
                    let new_cap = self.heap_cap * 2;
                    let bytes = new_cap * core::mem::size_of::<PaParams>();
                    let buf = realloc(self.heap_pa as *mut c_void, bytes) as *mut PaParams;
                    if buf.is_null() {
                        return;
                    }
                    self.heap_pa = buf;
                    self.heap_cap = new_cap;
                }
                *self.heap_pa.add(self.pa_len) = item;
                self.pa_len += 1;
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum KinKind {
    Inactive,
    CartesianX,
    CartesianY,
    CartesianZ,
    GenericCartesian(Coord),
    CoreXYPlus,
    CoreXYMinus,
    CoreXZPlus,
    CoreXZMinus,
    Delta(DeltaData),
    Deltesian(DeltesianData),
    PolarRadius,
    PolarAngle,
    RotaryDelta(RotaryDeltaData),
    Winch(Coord),
    DualCarriage(DualCarriageData),
    InputShaper(InputShaperData),
    Extruder(ExtruderData),
}

/// Flat `libc::calloc`-allocated stepper kinematics state.
pub struct StepperKinematics {
    pub step_dist: f64,
    pub commanded_pos: f64,
    pub last_flush_time: f64,
    pub last_move_time: f64,
    pub tq: *mut TrapQ,
    pub active_flags: i32,
    pub has_post_cb: bool,
    pub gen_steps_pre_active: f64,
    pub gen_steps_post_active: f64,
    pub kind: KinKind,
}

// Guarantee `calloc(1, size_of::<StepperKinematics>())` satisfies alignment on
// both 32-bit ARMv7 (`MALLOC_ALIGNMENT == 8`) and 64-bit x86_64 (`16`).
const _: () = assert!(core::mem::align_of::<StepperKinematics>() <= 8);

unsafe fn alloc_sk(kind: KinKind, active_flags: i32, has_post_cb: bool) -> *mut StepperKinematics {
    let raw = calloc(1, core::mem::size_of::<StepperKinematics>()) as *mut StepperKinematics;
    if raw.is_null() {
        return ptr::null_mut();
    }
    ptr::write(
        raw,
        StepperKinematics {
            step_dist: 0.0,
            commanded_pos: 0.0,
            last_flush_time: 0.0,
            last_move_time: 0.0,
            tq: ptr::null_mut(),
            active_flags,
            has_post_cb,
            gen_steps_pre_active: 0.0,
            gen_steps_post_active: 0.0,
            kind,
        },
    );
    raw
}

// ============================================================================
// Input Shaper Convolution (Contiguous Ring Forward/Backward + History Bridge)
// ============================================================================

fn shift_pulses(sp: &mut ShaperPulses) {
    let n = sp.num_pulses;
    let mut ts = 0.0;
    for i in 0..n {
        ts += sp.pulses[i].a * sp.pulses[i].t;
    }
    for i in 0..n {
        sp.pulses[i].t -= ts;
    }
    let mut p_ind = n;
    for i in 0..n {
        if sp.pulses[i].t > 0.0 {
            p_ind = i;
            break;
        }
    }
    sp.p_ind = p_ind;
    if n > 0 {
        sp.t_min = sp.pulses[0].t;
        sp.t_max = sp.pulses[n - 1].t;
    } else {
        sp.t_min = 0.0;
        sp.t_max = 0.0;
    }
}

unsafe fn init_shaper(n: c_int, a: *const f64, t: *const f64, sp: &mut ShaperPulses) -> c_int {
    if n < 0 || (n as usize) > MAX_SHAPER_PULSES {
        sp.num_pulses = 0;
        sp.p_ind = 0;
        sp.t_min = 0.0;
        sp.t_max = 0.0;
        return -1;
    }
    let n_usize = n as usize;
    if n_usize == 0 {
        sp.num_pulses = 0;
        sp.p_ind = 0;
        sp.t_min = 0.0;
        sp.t_max = 0.0;
        return 0;
    }
    if a.is_null() || t.is_null() {
        sp.num_pulses = 0;
        sp.p_ind = 0;
        sp.t_min = 0.0;
        sp.t_max = 0.0;
        return -1;
    }
    let a_slice = core::slice::from_raw_parts(a, n_usize);
    let t_slice = core::slice::from_raw_parts(t, n_usize);

    for i in 1..n_usize {
        if t_slice[i - 1] >= t_slice[i] {
            return -1;
        }
    }
    let mut sum_a = 0.0;
    for i in 0..n_usize {
        sum_a += a_slice[i];
    }
    let inv_a = 1.0 / sum_a;
    for i in 0..n_usize {
        sp.pulses[n_usize - i - 1].a = a_slice[i] * inv_a;
        sp.pulses[n_usize - i - 1].t = -t_slice[i];
    }
    sp.num_pulses = n_usize;
    shift_pulses(sp);
    0
}

#[cold]
#[inline(never)]
fn shaper_calc_axis_cold(
    cursor: MoveCursor<'_>,
    axis_idx: usize,
    move_time: f64,
    sp: &ShaperPulses,
) -> f64 {
    let mut res = 0.0;
    let num_pulses = sp.num_pulses;
    let p_ind = sp.p_ind;
    let (tq_opt, pos_init) = match cursor.tq {
        Some((q, p)) => (Some(q), p),
        None => (None, 0),
    };

    let mut back_ref: &MoveSeg = cursor.m;
    let mut back_pos = pos_init;
    let mut owned_back = MoveSeg::default();
    let mut use_owned_back = false;
    let mut hist_cursor: Option<HistoryBackCursor<'_>> = None;
    let mut t = move_time;

    let mut i = p_ind;
    while i > 0 {
        i -= 1;
        let pulse = unsafe { *sp.pulses.get_unchecked(i) };
        t += pulse.t;
        while t < 0.0 {
            if !use_owned_back && back_pos > 1 {
                if let Some(tq) = tq_opt {
                    back_pos -= 1;
                    back_ref = tq.move_at(back_pos);
                    t += back_ref.move_t;
                    continue;
                }
            }
            let hc = hist_cursor.get_or_insert_with(|| {
                let earliest = if use_owned_back { &owned_back } else { back_ref };
                HistoryBackCursor::new(tq_opt, earliest)
            });
            owned_back = hc.prev_seg(t);
            use_owned_back = true;
            t += owned_back.move_t;
        }
        let seg = if use_owned_back { &owned_back } else { back_ref };
        res += pulse.a * seg.get_axis(axis_idx, t);
        t -= pulse.t;
    }

    let mut fwd_ref: &MoveSeg = cursor.m;
    let mut fwd_pos = pos_init;
    let mut fwd_clamp = MoveSeg::TAIL_SENTINEL_INIT;
    let mut use_fwd_clamp = false;
    t = move_time;

    let mut j = p_ind;
    while j < num_pulses {
        let pulse = unsafe { *sp.pulses.get_unchecked(j) };
        j += 1;
        t += pulse.t;
        loop {
            let cur_move_t = if use_fwd_clamp {
                fwd_clamp.move_t
            } else {
                fwd_ref.move_t
            };
            if !(t > cur_move_t) {
                break;
            }
            t -= cur_move_t;
            if let Some(tq) = tq_opt {
                if !use_fwd_clamp && fwd_pos + 1 < tq.moves_len() {
                    fwd_pos += 1;
                    fwd_ref = tq.move_at(fwd_pos);
                    continue;
                }
            }
            let last_seg = if use_fwd_clamp { &fwd_clamp } else { fwd_ref };
            fwd_clamp = MoveSeg {
                print_time: last_seg.print_time + last_seg.move_t,
                move_t: NEVER_TIME,
                start_pos: last_seg.get_coord(last_seg.move_t),
                ..MoveSeg::default()
            };
            use_fwd_clamp = true;
        }
        let seg = if use_fwd_clamp { &fwd_clamp } else { fwd_ref };
        res += pulse.a * seg.get_axis(axis_idx, t);
        t -= pulse.t;
    }

    res
}

/// Const-generic zero-branch shaper convolution along `AXIS` (`0`=X, `1`=Y, `2`=Z)
/// specialized for trapezoidal (`CUBIC == false`) vs cubic S-curve (`CUBIC == true`).
/// Preserves exact IEEE-754 0-ULP operation order with `kin_shaper.c:calc_position`.
#[inline(always)]
pub fn shaper_calc_axis_fast<const AXIS: usize, const CUBIC: bool>(
    cursor: MoveCursor<'_>,
    move_time: f64,
    sp: &ShaperPulses,
) -> f64 {
    let (tq, pos_init) = match cursor.tq {
        Some(pair) => pair,
        None => return shaper_calc_axis_cold(cursor, AXIS, move_time, sp),
    };

    let m = cursor.m;
    let num_pulses = sp.num_pulses;
    let p_ind = sp.p_ind;

    // Register-only interior fast path when all pulses land inside `m`
    // (0 TrapQ memory loads, 0 `while` branches, 0-ULP identical `t += pt; ...; t -= pt`!).
    if move_time + sp.t_min >= 0.0 && move_time + sp.t_max <= m.move_t {
        let start_pos = m.start_pos.axis_const::<AXIS>();
        let axis_r = m.axes_r.axis_const::<AXIS>();
        let c1 = m.c1;
        let c2 = m.c2;
        let c3 = m.c3;
        let mut res = 0.0;
        let mut t = move_time;
        let mut i = p_ind;
        while i > 0 {
            i -= 1;
            let pulse = unsafe { *sp.pulses.get_unchecked(i) };
            t += pulse.t;
            let dist = eval_shaper_dist::<CUBIC>(c1, c2, c3, t);
            res += pulse.a * (start_pos + axis_r * dist);
            t -= pulse.t;
        }
        t = move_time;
        let mut j = p_ind;
        while j < num_pulses {
            let pulse = unsafe { *sp.pulses.get_unchecked(j) };
            j += 1;
            t += pulse.t;
            let dist = eval_shaper_dist::<CUBIC>(c1, c2, c3, t);
            res += pulse.a * (start_pos + axis_r * dist);
            t -= pulse.t;
        }
        return res;
    }

    let (buf_ptr, head, mask, moves_len) = tq.moves_raw_ring();
    let max_pos = moves_len - 1;
    let mut res = 0.0;

    let mut back_ref: &MoveSeg = m;
    let mut back_pos = pos_init;
    let mut t = move_time;

    let mut i = p_ind;
    while i > 0 {
        i -= 1;
        let pulse = unsafe { *sp.pulses.get_unchecked(i) };
        t += pulse.t;
        while t < 0.0 {
            if back_pos > 1 {
                back_pos -= 1;
                back_ref = unsafe { &*buf_ptr.add((head.wrapping_add(back_pos)) & mask) };
                t += back_ref.move_t;
            } else {
                return shaper_calc_axis_cold(cursor, AXIS, move_time, sp);
            }
        }
        res += pulse.a * back_ref.get_axis_const::<AXIS, CUBIC>(t);
        t -= pulse.t;
    }

    let mut fwd_ref: &MoveSeg = m;
    let mut fwd_pos = pos_init;
    t = move_time;

    let mut j = p_ind;
    while j < num_pulses {
        let pulse = unsafe { *sp.pulses.get_unchecked(j) };
        j += 1;
        t += pulse.t;
        while t > fwd_ref.move_t {
            if fwd_pos < max_pos {
                t -= fwd_ref.move_t;
                fwd_pos += 1;
                fwd_ref = unsafe { &*buf_ptr.add((head.wrapping_add(fwd_pos)) & mask) };
            } else {
                return shaper_calc_axis_cold(cursor, AXIS, move_time, sp);
            }
        }
        res += pulse.a * fwd_ref.get_axis_const::<AXIS, CUBIC>(t);
        t -= pulse.t;
    }

    res
}

#[inline(always)]
pub fn shaper_calc_axis(
    cursor: MoveCursor<'_>,
    axis_idx: usize,
    move_time: f64,
    sp: &ShaperPulses,
) -> f64 {
    match axis_idx {
        0 => shaper_calc_axis_fast::<0, true>(cursor, move_time, sp),
        1 => shaper_calc_axis_fast::<1, true>(cursor, move_time, sp),
        _ => shaper_calc_axis_fast::<2, true>(cursor, move_time, sp),
    }
}

fn shaper_note_generation_time(sk: &mut StepperKinematics) {
    let active_flags = sk.active_flags;
    if let KinKind::InputShaper(ref is) = sk.kind {
        let mut pre_active = 0.0;
        let mut post_active = 0.0;

        let sx = &is.sp[0];
        if (active_flags & AF_X) != 0 && sx.num_pulses > 0 {
            pre_active = sx.pulses[sx.num_pulses - 1].t;
            post_active = -sx.pulses[0].t;
        }
        let sy = &is.sp[1];
        if (active_flags & AF_Y) != 0 && sy.num_pulses > 0 {
            if sy.pulses[sy.num_pulses - 1].t > pre_active {
                pre_active = sy.pulses[sy.num_pulses - 1].t;
            }
            if -sy.pulses[0].t > post_active {
                post_active = -sy.pulses[0].t;
            }
        }
        let sz = &is.sp[2];
        if (active_flags & AF_Z) != 0 && sz.num_pulses > 0 {
            if sz.pulses[sz.num_pulses - 1].t > pre_active {
                pre_active = sz.pulses[sz.num_pulses - 1].t;
            }
            if -sz.pulses[0].t > post_active {
                post_active = -sz.pulses[0].t;
            }
        }
        sk.gen_steps_pre_active = pre_active;
        sk.gen_steps_post_active = post_active;
    }
}

// ============================================================================
// Extruder Pressure Advance Closed-Form Integration (Trapezoidal + Cubic c3)
// ============================================================================

#[inline(always)]
fn extruder_integrate(
    base: f64,
    start_v: f64,
    half_accel: f64,
    c3: f64,
    start: f64,
    end: f64,
) -> f64 {
    let half_v = 0.5 * start_v;
    let sixth_a = (1.0 / 3.0) * half_accel;
    if c3 == 0.0 {
        let si = start * (base + start * (half_v + start * sixth_a));
        let ei = end * (base + end * (half_v + end * sixth_a));
        ei - si
    } else {
        let fourth_j = 0.25 * c3;
        let si = start * (base + start * (half_v + start * (sixth_a + start * fourth_j)));
        let ei = end * (base + end * (half_v + end * (sixth_a + end * fourth_j)));
        ei - si
    }
}

#[inline(always)]
fn extruder_integrate_time(
    base: f64,
    start_v: f64,
    half_accel: f64,
    c3: f64,
    start: f64,
    end: f64,
) -> f64 {
    let half_b = 0.5 * base;
    let third_v = (1.0 / 3.0) * start_v;
    let eighth_a = 0.25 * half_accel;
    if c3 == 0.0 {
        let si = start * start * (half_b + start * (third_v + start * eighth_a));
        let ei = end * end * (half_b + end * (third_v + end * eighth_a));
        ei - si
    } else {
        let fifth_j = 0.2 * c3;
        let si = start * start * (half_b + start * (third_v + start * (eighth_a + start * fifth_j)));
        let ei = end * end * (half_b + end * (third_v + end * (eighth_a + end * fifth_j)));
        ei - si
    }
}

#[inline(always)]
fn pa_move_integrate(
    m: &MoveSeg,
    pa_slice: &[PaParams],
    mut base: f64,
    mut start: f64,
    mut end: f64,
    time_offset: f64,
) -> f64 {
    if start < 0.0 {
        start = 0.0;
    }
    if end > m.move_t {
        end = m.move_t;
    }
    let (pressure_advance, delta_e0) = if m.axes_r.y != 0.0 && !pa_slice.is_empty() {
        let mut idx = pa_slice.len() - 1;
        while idx > 0 && pa_slice[idx].active_print_time > m.print_time {
            idx -= 1;
        }
        resolve_pa_seg_chord::<true>(m, pa_slice[idx])
    } else {
        (0.0, 0.0)
    };

    if delta_e0 != 0.0 {
        base += delta_e0;
    }
    base += pressure_advance * m.c1;
    let start_v = m.c1 + pressure_advance * 2.0 * m.c2;
    let ha = if m.c3 == 0.0 {
        m.c2
    } else {
        m.c2 + pressure_advance * 3.0 * m.c3
    };
    let iext = extruder_integrate(base, start_v, ha, m.c3, start, end);
    let wgt_ext = extruder_integrate_time(base, start_v, ha, m.c3, start, end);
    wgt_ext - time_offset * iext
}

#[cold]
#[inline(never)]
fn extruder_calc_position_cold(
    es: &ExtruderData,
    cursor: MoveCursor<'_>,
    move_time: f64,
) -> f64 {
    let m = cursor.m;
    let hst = es.half_smooth_time;
    let pa_slice = es.pa_slice();
    let mut start = move_time - hst;
    let mut end = move_time + hst;
    let start_base = m.start_pos.x;

    let mut res = 0.0;
    res += pa_move_integrate(m, pa_slice, 0.0, start, move_time, start);
    res -= pa_move_integrate(m, pa_slice, 0.0, move_time, end, end);

    let (tq_opt, pos_init) = match cursor.tq {
        Some((q, p)) => (Some(q), p),
        None => (None, 0),
    };

    let mut back_ref: &MoveSeg = m;
    let mut back_pos = pos_init;
    let mut owned_back = MoveSeg::default();
    let mut use_owned_back = false;
    let mut hist_cursor: Option<HistoryBackCursor<'_>> = None;

    while start < 0.0 {
        if !use_owned_back && back_pos > 1 {
            if let Some(tq) = tq_opt {
                back_pos -= 1;
                back_ref = tq.move_at(back_pos);
                start += back_ref.move_t;
                let base = back_ref.start_pos.x - start_base;
                res += pa_move_integrate(back_ref, pa_slice, base, start, back_ref.move_t, start);
                continue;
            }
        }
        let hc = hist_cursor.get_or_insert_with(|| {
            let earliest = if use_owned_back { &owned_back } else { back_ref };
            HistoryBackCursor::new(tq_opt, earliest)
        });
        owned_back = hc.prev_seg(start);
        use_owned_back = true;
        start += owned_back.move_t;
        let base = owned_back.start_pos.x - start_base;
        res += pa_move_integrate(&owned_back, pa_slice, base, start, owned_back.move_t, start);
    }

    let mut fwd_ref: &MoveSeg = m;
    let mut fwd_pos = pos_init;
    let mut fwd_clamp = MoveSeg::TAIL_SENTINEL_INIT;
    let mut use_fwd_clamp = false;

    loop {
        let cur_move_t = if use_fwd_clamp {
            fwd_clamp.move_t
        } else {
            fwd_ref.move_t
        };
        if !(end > cur_move_t) {
            break;
        }
        end -= cur_move_t;
        if let Some(tq) = tq_opt {
            if !use_fwd_clamp && fwd_pos + 1 < tq.moves_len() {
                fwd_pos += 1;
                fwd_ref = tq.move_at(fwd_pos);
                let base = fwd_ref.start_pos.x - start_base;
                res -= pa_move_integrate(fwd_ref, pa_slice, base, 0.0, end, end);
                continue;
            }
        }
        let last_seg = if use_fwd_clamp { &fwd_clamp } else { fwd_ref };
        fwd_clamp = MoveSeg {
            print_time: last_seg.print_time + last_seg.move_t,
            move_t: NEVER_TIME,
            start_pos: last_seg.get_coord(last_seg.move_t),
            ..MoveSeg::default()
        };
        use_fwd_clamp = true;
        let base = fwd_clamp.start_pos.x - start_base;
        res -= pa_move_integrate(&fwd_clamp, pa_slice, base, 0.0, end, end);
    }

    m.start_pos.x + res * es.inv_half_smooth_time2
}


#[inline(always)]
fn pa_lookup_chord<const CUBIC: bool>(
    m: &MoveSeg,
    pa_slice: &[PaParams],
    single_pa: Option<PaParams>,
) -> (f64, f64) {
    if m.axes_r.y == 0.0 {
        return (0.0, 0.0);
    }
    if let Some(p) = single_pa {
        return resolve_pa_seg_chord::<CUBIC>(m, p);
    }
    if pa_slice.is_empty() {
        return (0.0, 0.0);
    }
    let mut idx = pa_slice.len() - 1;
    while idx > 0 && unsafe { pa_slice.get_unchecked(idx) }.active_print_time > m.print_time {
        idx -= 1;
    }
    resolve_pa_seg_chord::<CUBIC>(m, *unsafe { pa_slice.get_unchecked(idx) })
}

#[inline(always)]
fn pa_move_integrate_trap_val(
    m: &MoveSeg,
    pressure_advance: f64,
    mut base: f64,
    mut start: f64,
    mut end: f64,
    time_offset: f64,
) -> f64 {
    if start < 0.0 {
        start = 0.0;
    }
    if end > m.move_t {
        end = m.move_t;
    }
    base += pressure_advance * m.c1;
    let start_v = m.c1 + pressure_advance * 2.0 * m.c2;
    let ha = m.c2;
    let half_v = 0.5 * start_v;
    let sixth_a = (1.0 / 3.0) * ha;
    let si = start * (base + start * (half_v + start * sixth_a));
    let ei = end * (base + end * (half_v + end * sixth_a));
    let iext = ei - si;

    let half_b = 0.5 * base;
    let third_v = (1.0 / 3.0) * start_v;
    let eighth_a = 0.25 * ha;
    let sw = start * start * (half_b + start * (third_v + start * eighth_a));
    let ew = end * end * (half_b + end * (third_v + end * eighth_a));
    let wgt_ext = ew - sw;
    wgt_ext - time_offset * iext
}

#[inline(always)]
pub fn extruder_calc_position_fast<const CUBIC: bool>(
    es: &ExtruderData,
    cursor: MoveCursor<'_>,
    move_time: f64,
) -> f64 {
    let m = cursor.m;
    let hst = es.half_smooth_time;
    if hst == 0.0 {
        let dist = if CUBIC {
            m.get_distance(move_time)
        } else {
            m.get_distance_trap(move_time)
        };
        return m.start_pos.x + dist;
    }
    if es.is_synced_or_viscoelastic_active() {
        return extruder_calc_position_synced_ve(es, cursor, move_time);
    }
    if CUBIC {
        return extruder_calc_position_inline(es, cursor, move_time);
    }
    let (tq, pos_init) = match cursor.tq {
        Some(pair) => pair,
        None => return extruder_calc_position_cold(es, cursor, move_time),
    };

    let pa_slice = es.pa_slice();
    let single_pa = if pa_slice.len() == 1 {
        Some(*unsafe { pa_slice.get_unchecked(0) })
    } else {
        None
    };

    let mut start = move_time - hst;
    let mut end = move_time + hst;
    let start_base = m.start_pos.x;

    // Shared 0-ULP antiderivative evaluation at `move_time` on current move `m`
    // (`0.0 <= move_time <= m.move_t` in `itersolve`).
    let mut res = if move_time >= 0.0 && move_time <= m.move_t {
        let (pa_m, de0) = pa_lookup_chord::<false>(m, pa_slice, single_pa);
        let base_init = if de0 == 0.0 { 0.0 } else { de0 };
        let base0 = base_init + pa_m * m.c1;
        let start_v = m.c1 + pa_m * 2.0 * m.c2;
        let ha = m.c2;
        let half_v = 0.5 * start_v;
        let sixth_a = (1.0 / 3.0) * ha;
        let half_b = 0.5 * base0;
        let third_v = (1.0 / 3.0) * start_v;
        let eighth_a = 0.25 * ha;

        let s1 = if start < 0.0 { 0.0 } else { start };
        let e2 = if end > m.move_t { m.move_t } else { end };

        let i_mt = move_time * (base0 + move_time * (half_v + move_time * sixth_a));
        let w_mt = move_time * move_time * (half_b + move_time * (third_v + move_time * eighth_a));

        let i_s1 = s1 * (base0 + s1 * (half_v + s1 * sixth_a));
        let w_s1 = s1 * s1 * (half_b + s1 * (third_v + s1 * eighth_a));
        let term1 = (w_mt - w_s1) - start * (i_mt - i_s1);

        let i_e2 = e2 * (base0 + e2 * (half_v + e2 * sixth_a));
        let w_e2 = e2 * e2 * (half_b + e2 * (third_v + e2 * eighth_a));
        let term2 = (w_e2 - w_mt) - end * (i_e2 - i_mt);

        (0.0 + term1) - term2
    } else {
        let (pa_m, de0) = pa_lookup_chord::<false>(m, pa_slice, single_pa);
        let base_init = if de0 == 0.0 { 0.0 } else { de0 };
        let mut r = 0.0;
        r += pa_move_integrate_trap_val(m, pa_m, base_init, start, move_time, start);
        r -= pa_move_integrate_trap_val(m, pa_m, base_init, move_time, end, end);
        r
    };

    let (buf_ptr, head, mask, moves_len) = tq.moves_raw_ring();
    let max_pos = moves_len - 1;

    let mut back_pos = pos_init;
    while start < 0.0 {
        if back_pos > 1 {
            back_pos -= 1;
            let back_ref = unsafe { &*buf_ptr.add((head.wrapping_add(back_pos)) & mask) };
            start += back_ref.move_t;
            let mut base = back_ref.start_pos.x - start_base;
            let (pa_b, de0) = pa_lookup_chord::<false>(back_ref, pa_slice, single_pa);
            if de0 != 0.0 {
                base += de0;
            }
            res += pa_move_integrate_trap_val(back_ref, pa_b, base, start, back_ref.move_t, start);
        } else {
            return extruder_calc_position_cold(es, cursor, move_time);
        }
    }

    let mut fwd_ref: &MoveSeg = m;
    let mut fwd_pos = pos_init;
    while end > fwd_ref.move_t {
        if fwd_pos < max_pos {
            end -= fwd_ref.move_t;
            fwd_pos += 1;
            fwd_ref = unsafe { &*buf_ptr.add((head.wrapping_add(fwd_pos)) & mask) };
            let mut base = fwd_ref.start_pos.x - start_base;
            let (pa_f, de0) = pa_lookup_chord::<false>(fwd_ref, pa_slice, single_pa);
            if de0 != 0.0 {
                base += de0;
            }
            res -= pa_move_integrate_trap_val(fwd_ref, pa_f, base, 0.0, end, end);
        } else {
            return extruder_calc_position_cold(es, cursor, move_time);
        }
    }

    m.start_pos.x + res * es.inv_half_smooth_time2
}


#[inline(always)]
pub fn extruder_calc_position_inline(
    es: &ExtruderData,
    cursor: MoveCursor<'_>,
    move_time: f64,
) -> f64 {
    let m = cursor.m;
    let hst = es.half_smooth_time;
    if hst == 0.0 {
        return m.start_pos.x + m.get_distance(move_time);
    }
    if es.is_synced_or_viscoelastic_active() {
        return extruder_calc_position_synced_ve(es, cursor, move_time);
    }
    let (tq, pos_init) = match cursor.tq {
        Some(pair) => pair,
        None => return extruder_calc_position_cold(es, cursor, move_time),
    };

    let pa_slice = es.pa_slice();
    let mut start = move_time - hst;
    let mut end = move_time + hst;
    let start_base = m.start_pos.x;

    let mut res = 0.0;
    res += pa_move_integrate(m, pa_slice, 0.0, start, move_time, start);
    res -= pa_move_integrate(m, pa_slice, 0.0, move_time, end, end);

    let mut back_pos = pos_init;
    while start < 0.0 {
        if back_pos > 1 {
            back_pos -= 1;
            let back_ref = tq.move_at(back_pos);
            start += back_ref.move_t;
            let base = back_ref.start_pos.x - start_base;
            res += pa_move_integrate(back_ref, pa_slice, base, start, back_ref.move_t, start);
        } else {
            return extruder_calc_position_cold(es, cursor, move_time);
        }
    }

    let mut fwd_ref: &MoveSeg = m;
    let mut fwd_pos = pos_init;
    let max_pos = tq.moves_len() - 1;
    while end > fwd_ref.move_t {
        if fwd_pos < max_pos {
            end -= fwd_ref.move_t;
            fwd_pos += 1;
            fwd_ref = tq.move_at(fwd_pos);
            let base = fwd_ref.start_pos.x - start_base;
            res -= pa_move_integrate(fwd_ref, pa_slice, base, 0.0, end, end);
        } else {
            return extruder_calc_position_cold(es, cursor, move_time);
        }
    }

    m.start_pos.x + res * es.inv_half_smooth_time2
}

// ============================================================================
// XY-Shaper-Synchronized Extrusion & 2-State Viscoelastic Melt Control
// ============================================================================

#[derive(Clone, Copy)]
enum ExtruderSmoothKind {
    Total { pa_scale: f64 },
    AxisX { pa_scale: f64 },
    AxisY { pa_scale: f64 },
    PaOnly,
}

#[inline(always)]
fn seg_nom0(seg: &MoveSeg, kind: ExtruderSmoothKind) -> f64 {
    match kind {
        ExtruderSmoothKind::Total { .. } => seg.start_pos.x,
        ExtruderSmoothKind::AxisX { .. } => seg.start_pos.z,
        ExtruderSmoothKind::AxisY { .. } => seg.start_pos.x - seg.start_pos.z,
        ExtruderSmoothKind::PaOnly => 0.0,
    }
}

#[inline(always)]
fn seg_component_poly(
    seg: &MoveSeg,
    pa_slice: &[PaParams],
    anchor_nom0: f64,
    kind: ExtruderSmoothKind,
) -> (f64, f64, f64, f64) {
    let (k_sec, de0) = if seg.axes_r.y != 0.0 && !pa_slice.is_empty() {
        let mut idx = pa_slice.len() - 1;
        while idx > 0 && pa_slice[idx].active_print_time > seg.print_time {
            idx -= 1;
        }
        resolve_pa_seg_chord::<true>(seg, pa_slice[idx])
    } else {
        (0.0, 0.0)
    };

    match kind {
        ExtruderSmoothKind::PaOnly => (
            de0 + k_sec * seg.c1,
            2.0 * k_sec * seg.c2,
            3.0 * k_sec * seg.c3,
            0.0,
        ),
        ExtruderSmoothKind::Total { pa_scale } => {
            let pa_eff = pa_scale * k_sec;
            let base = (seg.start_pos.x - anchor_nom0) + pa_scale * de0 + pa_eff * seg.c1;
            let sv = seg.c1 + pa_eff * 2.0 * seg.c2;
            let ha = if seg.c3 == 0.0 {
                seg.c2
            } else {
                seg.c2 + pa_eff * 3.0 * seg.c3
            };
            (base, sv, ha, seg.c3)
        }
        ExtruderSmoothKind::AxisX { pa_scale } => {
            let w = seg.axes_r.z;
            let pa_eff = pa_scale * k_sec;
            let base = (seg.start_pos.z - anchor_nom0) + w * (pa_scale * de0 + pa_eff * seg.c1);
            let sv = w * (seg.c1 + pa_eff * 2.0 * seg.c2);
            let ha = w * (if seg.c3 == 0.0 {
                seg.c2
            } else {
                seg.c2 + pa_eff * 3.0 * seg.c3
            });
            (base, sv, ha, w * seg.c3)
        }
        ExtruderSmoothKind::AxisY { pa_scale } => {
            let w = 1.0 - seg.axes_r.z;
            let s_nom0 = seg.start_pos.x - seg.start_pos.z;
            let pa_eff = pa_scale * k_sec;
            let base = (s_nom0 - anchor_nom0) + w * (pa_scale * de0 + pa_eff * seg.c1);
            let sv = w * (seg.c1 + pa_eff * 2.0 * seg.c2);
            let ha = w * (if seg.c3 == 0.0 {
                seg.c2
            } else {
                seg.c2 + pa_eff * 3.0 * seg.c3
            });
            (base, sv, ha, w * seg.c3)
        }
    }
}

#[inline(always)]
fn integrate_clipped_triangle_on_seg(
    seg: &MoveSeg,
    pa_slice: &[PaParams],
    anchor_nom0: f64,
    kind: ExtruderSmoothKind,
    u_center: f64,
    hst: f64,
) -> f64 {
    let mt = seg.move_t;
    if mt <= 0.0 {
        return 0.0;
    }
    let u_l = u_center - hst;
    let u_r = u_center + hst;
    if u_r <= 0.0 || u_l >= mt {
        return 0.0;
    }
    let (base, start_v, ha, c3_eff) = seg_component_poly(seg, pa_slice, anchor_nom0, kind);
    let mut acc = 0.0;
    let a1 = if u_l > 0.0 { u_l } else { 0.0 };
    let b1 = if u_center < mt { u_center } else { mt };
    if b1 > a1 {
        let i1 = extruder_integrate(base, start_v, ha, c3_eff, a1, b1);
        let w1 = extruder_integrate_time(base, start_v, ha, c3_eff, a1, b1);
        acc += w1 - u_l * i1;
    }
    let a2 = if u_center > 0.0 { u_center } else { 0.0 };
    let b2 = if u_r < mt { u_r } else { mt };
    if b2 > a2 {
        let i2 = extruder_integrate(base, start_v, ha, c3_eff, a2, b2);
        let w2 = extruder_integrate_time(base, start_v, ha, c3_eff, a2, b2);
        acc -= w2 - u_r * i2;
    }
    acc
}

#[cold]
#[inline(never)]
fn eval_component_smooth_cold(
    es: &ExtruderData,
    cursor: MoveCursor<'_>,
    eval_time: f64,
    hst: f64,
    inv_hst2: f64,
    kind: ExtruderSmoothKind,
) -> f64 {
    let m = cursor.m;
    let pa_slice = es.pa_slice();
    let anchor_nom0 = seg_nom0(m, kind);

    let mut res = integrate_clipped_triangle_on_seg(m, pa_slice, anchor_nom0, kind, eval_time, hst);

    let (tq_opt, pos_init) = match cursor.tq {
        Some((q, p)) => (Some(q), p),
        None => (None, 0),
    };

    let mut back_ref: &MoveSeg = m;
    let mut back_pos = pos_init;
    let mut owned_back = MoveSeg::default();
    let mut use_owned_back = false;
    let mut hist_cursor: Option<HistoryBackCursor<'_>> = None;
    let mut u_back = eval_time;

    while u_back - hst < 0.0 {
        if !use_owned_back && back_pos > 1 {
            if let Some(tq) = tq_opt {
                back_pos -= 1;
                back_ref = tq.move_at(back_pos);
                u_back += back_ref.move_t;
                res += integrate_clipped_triangle_on_seg(
                    back_ref,
                    pa_slice,
                    anchor_nom0,
                    kind,
                    u_back,
                    hst,
                );
                continue;
            }
        }
        let hc = hist_cursor.get_or_insert_with(|| {
            let earliest = if use_owned_back { &owned_back } else { back_ref };
            HistoryBackCursor::new(tq_opt, earliest)
        });
        owned_back = hc.prev_seg(u_back - hst);
        use_owned_back = true;
        u_back += owned_back.move_t;
        res += integrate_clipped_triangle_on_seg(
            &owned_back,
            pa_slice,
            anchor_nom0,
            kind,
            u_back,
            hst,
        );
    }

    let mut fwd_ref: &MoveSeg = m;
    let mut fwd_pos = pos_init;
    let mut fwd_clamp = MoveSeg::TAIL_SENTINEL_INIT;
    let mut use_fwd_clamp = false;
    let mut u_fwd = eval_time;

    loop {
        let cur_mt = if use_fwd_clamp {
            fwd_clamp.move_t
        } else {
            fwd_ref.move_t
        };
        if !(u_fwd + hst > cur_mt) {
            break;
        }
        u_fwd -= cur_mt;
        if let Some(tq) = tq_opt {
            if !use_fwd_clamp && fwd_pos + 1 < tq.moves_len() {
                fwd_pos += 1;
                fwd_ref = tq.move_at(fwd_pos);
                res += integrate_clipped_triangle_on_seg(
                    fwd_ref,
                    pa_slice,
                    anchor_nom0,
                    kind,
                    u_fwd,
                    hst,
                );
                continue;
            }
        }
        let last_seg = if use_fwd_clamp { &fwd_clamp } else { fwd_ref };
        fwd_clamp = MoveSeg {
            print_time: last_seg.print_time + last_seg.move_t,
            move_t: NEVER_TIME,
            start_pos: last_seg.get_coord(last_seg.move_t),
            ..MoveSeg::default()
        };
        use_fwd_clamp = true;
        res += integrate_clipped_triangle_on_seg(
            &fwd_clamp,
            pa_slice,
            anchor_nom0,
            kind,
            u_fwd,
            hst,
        );
    }

    anchor_nom0 + res * inv_hst2
}

#[inline(always)]
fn eval_poly_from_zero(
    base: f64,
    start_v: f64,
    half_accel: f64,
    c3: f64,
    t: f64,
) -> (f64, f64) {
    let half_v = 0.5 * start_v;
    let sixth_a = (1.0 / 3.0) * half_accel;
    let half_b = 0.5 * base;
    let third_v = (1.0 / 3.0) * start_v;
    let eighth_a = 0.25 * half_accel;
    if c3 == 0.0 {
        let i = t * (base + t * (half_v + t * sixth_a));
        let w = t * t * (half_b + t * (third_v + t * eighth_a));
        (i, w)
    } else {
        let i = t * (base + t * (half_v + t * (sixth_a + t * (0.25 * c3))));
        let w = t * t * (half_b + t * (third_v + t * (eighth_a + t * (0.2 * c3))));
        (i, w)
    }
}

#[inline(always)]
fn get_or_fill_seg_cache<'a>(
    es: &'a ExtruderData,
    pa_slice: &[PaParams],
    seg: &MoveSeg,
    ring_slot: usize,
) -> &'a SyncedVeSegCacheEntry {
    let entry = unsafe { &mut *es.seg_cache.add(ring_slot & SYNCED_VE_CACHE_MASK) };
    let pt_bits = seg.print_time.to_bits();
    let mt_bits = seg.move_t.to_bits();
    if entry.pa_gen == es.pa_gen
        && entry.pt_bits == pt_bits
        && entry.mt_bits == mt_bits
        && entry.nom_tot0.to_bits() == seg.start_pos.x.to_bits()
    {
        return entry;
    }
    let (k_sec, de0) = if seg.axes_r.y != 0.0 && !pa_slice.is_empty() {
        let mut idx = pa_slice.len() - 1;
        while idx > 0 && pa_slice[idx].active_print_time > seg.print_time {
            idx -= 1;
        }
        resolve_pa_seg_chord::<true>(seg, pa_slice[idx])
    } else {
        (0.0, 0.0)
    };
    let mt = seg.move_t;
    let (i_nom_rel, w_nom_rel) = eval_poly_from_zero(0.0, seg.c1, seg.c2, seg.c3, mt);
    let (i_pa, w_pa) = if k_sec == 0.0 && de0 == 0.0 {
        (0.0, 0.0)
    } else {
        eval_poly_from_zero(
            de0 + k_sec * seg.c1,
            2.0 * k_sec * seg.c2,
            3.0 * k_sec * seg.c3,
            0.0,
            mt,
        )
    };
    *entry = SyncedVeSegCacheEntry {
        pt_bits,
        mt_bits,
        pa_gen: es.pa_gen,
        _pad: 0,
        move_t: mt,
        half_mt2: 0.5 * mt * mt,
        nom_tot0: seg.start_pos.x,
        nom_x0: seg.start_pos.z,
        nom_y0: seg.start_pos.x - seg.start_pos.z,
        wx: seg.axes_r.z,
        k_sec,
        de0,
        c1: seg.c1,
        c2: seg.c2,
        c3: seg.c3,
        i_nom_rel,
        w_nom_rel,
        i_pa,
        w_pa,
    };
    entry
}

#[inline(always)]
fn seg_cache_full_iw(
    e: &SyncedVeSegCacheEntry,
    anchor_nom0: f64,
    kind: ExtruderSmoothKind,
) -> (f64, f64) {
    match kind {
        ExtruderSmoothKind::PaOnly => (e.i_pa, e.w_pa),
        ExtruderSmoothKind::Total { pa_scale } => {
            let d_nom = e.nom_tot0 - anchor_nom0;
            (
                d_nom * e.move_t + e.i_nom_rel + pa_scale * e.i_pa,
                d_nom * e.half_mt2 + e.w_nom_rel + pa_scale * e.w_pa,
            )
        }
        ExtruderSmoothKind::AxisX { pa_scale } => {
            let d_nom = e.nom_x0 - anchor_nom0;
            (
                d_nom * e.move_t + e.wx * (e.i_nom_rel + pa_scale * e.i_pa),
                d_nom * e.half_mt2 + e.wx * (e.w_nom_rel + pa_scale * e.w_pa),
            )
        }
        ExtruderSmoothKind::AxisY { pa_scale } => {
            let d_nom = e.nom_y0 - anchor_nom0;
            let wy = 1.0 - e.wx;
            (
                d_nom * e.move_t + wy * (e.i_nom_rel + pa_scale * e.i_pa),
                d_nom * e.half_mt2 + wy * (e.w_nom_rel + pa_scale * e.w_pa),
            )
        }
    }
}

#[inline(always)]
fn seg_cache_poly(
    e: &SyncedVeSegCacheEntry,
    anchor_nom0: f64,
    kind: ExtruderSmoothKind,
) -> (f64, f64, f64, f64) {
    let k_sec = e.k_sec;
    let de0 = e.de0;
    match kind {
        ExtruderSmoothKind::PaOnly => (
            de0 + k_sec * e.c1,
            2.0 * k_sec * e.c2,
            3.0 * k_sec * e.c3,
            0.0,
        ),
        ExtruderSmoothKind::Total { pa_scale } => {
            let pa_eff = pa_scale * k_sec;
            let base = (e.nom_tot0 - anchor_nom0) + pa_scale * de0 + pa_eff * e.c1;
            let sv = e.c1 + pa_eff * 2.0 * e.c2;
            let ha = if e.c3 == 0.0 {
                e.c2
            } else {
                e.c2 + pa_eff * 3.0 * e.c3
            };
            (base, sv, ha, e.c3)
        }
        ExtruderSmoothKind::AxisX { pa_scale } => {
            let w = e.wx;
            let pa_eff = pa_scale * k_sec;
            let base = (e.nom_x0 - anchor_nom0) + w * (pa_scale * de0 + pa_eff * e.c1);
            let sv = w * (e.c1 + pa_eff * 2.0 * e.c2);
            let ha = w * (if e.c3 == 0.0 {
                e.c2
            } else {
                e.c2 + pa_eff * 3.0 * e.c3
            });
            (base, sv, ha, w * e.c3)
        }
        ExtruderSmoothKind::AxisY { pa_scale } => {
            let w = 1.0 - e.wx;
            let pa_eff = pa_scale * k_sec;
            let base = (e.nom_y0 - anchor_nom0) + w * (pa_scale * de0 + pa_eff * e.c1);
            let sv = w * (e.c1 + pa_eff * 2.0 * e.c2);
            let ha = w * (if e.c3 == 0.0 {
                e.c2
            } else {
                e.c2 + pa_eff * 3.0 * e.c3
            });
            (base, sv, ha, w * e.c3)
        }
    }
}

#[inline(always)]
fn eval_component_smooth(
    es: &ExtruderData,
    cursor: MoveCursor<'_>,
    eval_time: f64,
    hst: f64,
    inv_hst2: f64,
    kind: ExtruderSmoothKind,
) -> f64 {
    let (tq, pos_init) = match cursor.tq {
        Some(pair) if !es.seg_cache.is_null() => pair,
        _ => return eval_component_smooth_cold(es, cursor, eval_time, hst, inv_hst2, kind),
    };

    let (buf_ptr, head, mask, moves_len) = tq.moves_raw_ring();
    let max_pos = moves_len - 1;
    let mut center_pos = pos_init;
    let mut center_slot = (head.wrapping_add(center_pos)) & mask;
    let mut center_seg = cursor.m;
    let mut lt = eval_time;

    while lt < 0.0 {
        if center_pos > 1 {
            center_pos -= 1;
            center_slot = (head.wrapping_add(center_pos)) & mask;
            center_seg = unsafe { &*buf_ptr.add(center_slot) };
            lt += center_seg.move_t;
        } else {
            return eval_component_smooth_cold(es, cursor, eval_time, hst, inv_hst2, kind);
        }
    }
    while lt > center_seg.move_t {
        if center_pos < max_pos {
            lt -= center_seg.move_t;
            center_pos += 1;
            center_slot = (head.wrapping_add(center_pos)) & mask;
            center_seg = unsafe { &*buf_ptr.add(center_slot) };
        } else {
            return eval_component_smooth_cold(es, cursor, eval_time, hst, inv_hst2, kind);
        }
    }

    let pa_slice = es.pa_slice();
    let e0 = get_or_fill_seg_cache(es, pa_slice, center_seg, center_slot);
    let anchor_nom0 = match kind {
        ExtruderSmoothKind::Total { .. } => e0.nom_tot0,
        ExtruderSmoothKind::AxisX { .. } => e0.nom_x0,
        ExtruderSmoothKind::AxisY { .. } => e0.nom_y0,
        ExtruderSmoothKind::PaOnly => 0.0,
    };
    let mut start = lt - hst;
    let mut end = lt + hst;

    let (base0, sv0, ha0, c3_0) = seg_cache_poly(e0, anchor_nom0, kind);
    let (i_lt, w_lt) = eval_poly_from_zero(base0, sv0, ha0, c3_0, lt);
    let mut res = if start <= 0.0 {
        w_lt - start * i_lt
    } else {
        let (i_s1, w_s1) = eval_poly_from_zero(base0, sv0, ha0, c3_0, start);
        (w_lt - w_s1) - start * (i_lt - i_s1)
    };
    if end >= e0.move_t {
        let (i0_full, w0_full) = seg_cache_full_iw(e0, anchor_nom0, kind);
        res -= (w0_full - w_lt) - end * (i0_full - i_lt);
    } else {
        let (i_e2, w_e2) = eval_poly_from_zero(base0, sv0, ha0, c3_0, end);
        res -= (w_e2 - w_lt) - end * (i_e2 - i_lt);
    }

    let mut back_pos = center_pos;
    let mut back_seg_ref = center_seg;
    let mut owned_back = MoveSeg::default();
    let mut use_owned_back = false;
    let mut hist_cursor: Option<HistoryBackCursor<'_>> = None;
    while start < 0.0 {
        let eb = if !use_owned_back && back_pos > 1 {
            back_pos -= 1;
            let slot = (head.wrapping_add(back_pos)) & mask;
            back_seg_ref = unsafe { &*buf_ptr.add(slot) };
            get_or_fill_seg_cache(es, pa_slice, back_seg_ref, slot)
        } else {
            let hc = hist_cursor.get_or_insert_with(|| {
                let earliest = if use_owned_back { &owned_back } else { back_seg_ref };
                HistoryBackCursor::new(Some(tq), earliest)
            });
            owned_back = hc.prev_seg(start);
            use_owned_back = true;
            let hslot = (owned_back
                .print_time
                .to_bits()
                .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                >> 54) as usize;
            get_or_fill_seg_cache(es, pa_slice, &owned_back, hslot)
        };
        start += eb.move_t;
        let (ib_full, wb_full) = seg_cache_full_iw(eb, anchor_nom0, kind);
        if start <= 0.0 {
            res += wb_full - start * ib_full;
        } else {
            let (bb, svb, hab, c3b) = seg_cache_poly(eb, anchor_nom0, kind);
            let (ib_s, wb_s) = eval_poly_from_zero(bb, svb, hab, c3b, start);
            res += (wb_full - wb_s) - start * (ib_full - ib_s);
            break;
        }
    }

    let mut fwd_mt = e0.move_t;
    let mut fwd_pos = center_pos;
    let mut fwd_seg_ref = center_seg;
    while end > fwd_mt {
        if fwd_pos < max_pos {
            end -= fwd_mt;
            fwd_pos += 1;
            let slot = (head.wrapping_add(fwd_pos)) & mask;
            fwd_seg_ref = unsafe { &*buf_ptr.add(slot) };
            let ef = get_or_fill_seg_cache(es, pa_slice, fwd_seg_ref, slot);
            fwd_mt = ef.move_t;
            if end >= fwd_mt {
                let (inf, wf) = seg_cache_full_iw(ef, anchor_nom0, kind);
                res -= wf - end * inf;
            } else {
                let (bf, svf, haf, c3f) = seg_cache_poly(ef, anchor_nom0, kind);
                let (inf, wf) = eval_poly_from_zero(bf, svf, haf, c3f, end);
                res -= wf - end * inf;
                break;
            }
        } else {
            // Stationary tail clamp (`c1 = c2 = c3 = 0, PA = 0`, constant end position):
            // `int_0^end (t - end) * d_end dt = -0.5 * d_end * end^2`, so `res -= (...)` adds `+0.5 * d_end * end^2`.
            end -= fwd_mt;
            if !matches!(kind, ExtruderSmoothKind::PaOnly) && end > 0.0 {
                let end_c = fwd_seg_ref.get_coord(fwd_mt);
                let end_nom = match kind {
                    ExtruderSmoothKind::Total { .. } => end_c.x,
                    ExtruderSmoothKind::AxisX { .. } => end_c.z,
                    ExtruderSmoothKind::AxisY { .. } => end_c.x - end_c.z,
                    ExtruderSmoothKind::PaOnly => 0.0,
                };
                res += 0.5 * (end_nom - anchor_nom0) * end * end;
            }
            break;
        }
    }

    anchor_nom0 + res * inv_hst2
}

#[inline(always)]
fn shaper_pulses_equal(a: &ShaperPulses, b: &ShaperPulses) -> bool {
    if a.num_pulses == 0 || a.num_pulses != b.num_pulses {
        return false;
    }
    let mut i = 0;
    while i < a.num_pulses {
        if (a.pulses[i].t - b.pulses[i].t).abs() > 1.0e-12
            || (a.pulses[i].a - b.pulses[i].a).abs() > 1.0e-12
        {
            return false;
        }
        i += 1;
    }
    true
}

#[inline(always)]
pub fn extruder_calc_position_synced_ve(
    es: &ExtruderData,
    cursor: MoveCursor<'_>,
    move_time: f64,
) -> f64 {
    let move_time = move_time + es.time_offset_s;
    let slow_w = if es.slow_half_smooth_time > 0.0 {
        es.slow_weight
    } else {
        0.0
    };
    let fast_pa_scale = 1.0 - slow_w;

    let fast_val = if es.shaper_sync && (es.sp_x.num_pulses > 0 || es.sp_y.num_pulses > 0) {
        let (fh, inv_fh2) = es.effective_fast_window();
        if shaper_pulses_equal(&es.sp_x, &es.sp_y) {
            let mut acc = 0.0;
            for k in 0..es.sp_x.num_pulses {
                let p = es.sp_x.pulses[k];
                acc += p.a
                    * eval_component_smooth(
                        es,
                        cursor,
                        move_time + p.t,
                        fh,
                        inv_fh2,
                        ExtruderSmoothKind::Total {
                            pa_scale: fast_pa_scale,
                        },
                    );
            }
            acc
        } else {
            let x_val = if es.sp_x.num_pulses > 0 {
                let mut acc = 0.0;
                for k in 0..es.sp_x.num_pulses {
                    let p = es.sp_x.pulses[k];
                    acc += p.a
                        * eval_component_smooth(
                            es,
                            cursor,
                            move_time + p.t,
                            fh,
                            inv_fh2,
                            ExtruderSmoothKind::AxisX {
                                pa_scale: fast_pa_scale,
                            },
                        );
                }
                acc
            } else {
                eval_component_smooth(
                    es,
                    cursor,
                    move_time,
                    es.half_smooth_time,
                    es.inv_half_smooth_time2,
                    ExtruderSmoothKind::AxisX {
                        pa_scale: fast_pa_scale,
                    },
                )
            };
            let y_val = if es.sp_y.num_pulses > 0 {
                let mut acc = 0.0;
                for k in 0..es.sp_y.num_pulses {
                    let p = es.sp_y.pulses[k];
                    acc += p.a
                        * eval_component_smooth(
                            es,
                            cursor,
                            move_time + p.t,
                            fh,
                            inv_fh2,
                            ExtruderSmoothKind::AxisY {
                                pa_scale: fast_pa_scale,
                            },
                        );
                }
                acc
            } else {
                eval_component_smooth(
                    es,
                    cursor,
                    move_time,
                    es.half_smooth_time,
                    es.inv_half_smooth_time2,
                    ExtruderSmoothKind::AxisY {
                        pa_scale: fast_pa_scale,
                    },
                )
            };
            x_val + y_val
        }
    } else {
        eval_component_smooth(
            es,
            cursor,
            move_time,
            es.half_smooth_time,
            es.inv_half_smooth_time2,
            ExtruderSmoothKind::Total {
                pa_scale: fast_pa_scale,
            },
        )
    };

    if slow_w > 0.0 {
        let slow_pa = eval_component_smooth(
            es,
            cursor,
            move_time + es.ve_lead_s,
            es.slow_half_smooth_time,
            es.inv_slow_half_smooth_time2,
            ExtruderSmoothKind::PaOnly,
        );
        fast_val + slow_w * slow_pa
    } else {
        fast_val
    }
}

// ============================================================================
// Per-Move Pre-Staged Contiguous Windows (0-ULP Exact Cortex-A7 L1 Accelerators)
// ============================================================================

#[inline(always)]
fn eval_shaper_dist<const CUBIC: bool>(c1: f64, c2: f64, c3: f64, t: f64) -> f64 {
    if !CUBIC || c3 == 0.0 {
        (c1 + c2 * t) * t
    } else {
        (c1 + (c2 + c3 * t) * t) * t
    }
}

const SHAPER_WIN_RADIUS: usize = 64;
const SHAPER_WIN_CAP: usize = SHAPER_WIN_RADIUS * 2 + 1;

#[derive(Clone, Copy)]
struct ShaperXYSeg {
    move_t: f64,
    c1: f64,
    c2: f64,
    c3: f64,
    sx: f64,
    rx: f64,
    sy: f64,
    ry: f64,
}

#[derive(Clone, Copy)]
enum ShaperXYMode {
    Fallback,
    Unshaped,
    Interior {
        sp_x: *const ShaperPulses,
        sp_y: *const ShaperPulses,
        c1: f64,
        c2: f64,
        c3: f64,
        sx: f64,
        rx: f64,
        sy: f64,
        ry: f64,
    },
    Window {
        sp_x: *const ShaperPulses,
        sp_y: *const ShaperPulses,
        min_idx: usize,
        max_idx: usize,
    },
}

/// Per-`MoveSeg` pre-staged stack window for `ShapedCoreXYEval::<PLUS, CUBIC>`.
/// Sized for both 3-segment trapezoidal and 7-segment cubic S-curve trajectories (`+/-24` segments).
/// Uses `MaybeUninit` so only the neighbor segments actually overlapped by
/// `[range_start + t_min, range_end + t_max]` are written (zero `memset`/`memcpy`).
pub struct ShaperCoreXYPlan {
    mode: ShaperXYMode,
    segs: [MaybeUninit<ShaperXYSeg>; SHAPER_WIN_CAP],
}

impl ShaperCoreXYPlan {
    #[inline(always)]
    pub fn uninit() -> Self {
        Self {
            mode: ShaperXYMode::Fallback,
            // SAFETY: An array of `MaybeUninit<T>` requires no initialization.
            segs: unsafe { MaybeUninit::<[MaybeUninit<ShaperXYSeg>; SHAPER_WIN_CAP]>::uninit().assume_init() },
        }
    }

    pub fn prepare<const PLUS: bool, const CUBIC: bool>(
        &mut self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        range_start: f64,
        range_end: f64,
    ) {
        self.mode = ShaperXYMode::Fallback;
        if range_start >= range_end {
            return;
        }
        let is = match sk.kind {
            KinKind::InputShaper(ref is) => is,
            _ => return,
        };
        let m = cursor.m;
        let sp_x = &is.sp[0];
        let sp_y = &is.sp[1];
        let nx = sp_x.num_pulses;
        let ny = sp_y.num_pulses;
        if nx == 0 && ny == 0 && is.sp[2].num_pulses == 0 {
            self.mode = ShaperXYMode::Unshaped;
            return;
        }
        if nx == 0 || ny == 0 {
            return;
        }

        let min_t = if sp_x.t_min < sp_y.t_min { sp_x.t_min } else { sp_y.t_min };
        let max_t = if sp_x.t_max > sp_y.t_max { sp_x.t_max } else { sp_y.t_max };

        if range_start + min_t >= 0.0 && range_end + max_t <= m.move_t {
            self.mode = ShaperXYMode::Interior {
                sp_x: sp_x as *const ShaperPulses,
                sp_y: sp_y as *const ShaperPulses,
                c1: m.c1,
                c2: m.c2,
                c3: if CUBIC { m.c3 } else { 0.0 },
                sx: m.start_pos.x,
                rx: m.axes_r.x,
                sy: m.start_pos.y,
                ry: m.axes_r.y,
            };
            return;
        }

        let (tq, pos_init) = match cursor.tq {
            Some(pair) => pair,
            None => return,
        };
        let (buf_ptr, head, mask, moves_len) = tq.moves_raw_ring();
        let max_pos = moves_len - 1;

        self.segs[SHAPER_WIN_RADIUS].write(ShaperXYSeg {
            move_t: m.move_t,
            c1: m.c1,
            c2: m.c2,
            c3: if CUBIC { m.c3 } else { 0.0 },
            sx: m.start_pos.x,
            rx: m.axes_r.x,
            sy: m.start_pos.y,
            ry: m.axes_r.y,
        });

        let mut sim_back = range_start + min_t - 1e-9;
        let mut back_pos = pos_init;
        let mut min_idx = SHAPER_WIN_RADIUS;
        while sim_back < 0.0 {
            if back_pos <= 1 || min_idx == 0 {
                return;
            }
            back_pos -= 1;
            min_idx -= 1;
            let seg = unsafe { &*buf_ptr.add((head.wrapping_add(back_pos)) & mask) };
            sim_back += seg.move_t;
            self.segs[min_idx].write(ShaperXYSeg {
                move_t: seg.move_t,
                c1: seg.c1,
                c2: seg.c2,
                c3: if CUBIC { seg.c3 } else { 0.0 },
                sx: seg.start_pos.x,
                rx: seg.axes_r.x,
                sy: seg.start_pos.y,
                ry: seg.axes_r.y,
            });
        }

        let mut sim_fwd = range_end + max_t + 1e-9;
        let mut cur_mt = m.move_t;
        let mut fwd_pos = pos_init;
        let mut max_idx = SHAPER_WIN_RADIUS;
        while sim_fwd > cur_mt {
            if fwd_pos >= max_pos || max_idx + 1 >= SHAPER_WIN_CAP {
                return;
            }
            sim_fwd -= cur_mt;
            fwd_pos += 1;
            max_idx += 1;
            let seg = unsafe { &*buf_ptr.add((head.wrapping_add(fwd_pos)) & mask) };
            cur_mt = seg.move_t;
            self.segs[max_idx].write(ShaperXYSeg {
                move_t: cur_mt,
                c1: seg.c1,
                c2: seg.c2,
                c3: if CUBIC { seg.c3 } else { 0.0 },
                sx: seg.start_pos.x,
                rx: seg.axes_r.x,
                sy: seg.start_pos.y,
                ry: seg.axes_r.y,
            });
        }

        self.mode = ShaperXYMode::Window {
            sp_x: sp_x as *const ShaperPulses,
            sp_y: sp_y as *const ShaperPulses,
            min_idx,
            max_idx,
        };
    }

    #[inline(always)]
    unsafe fn eval_window_axis<const IS_Y: bool, const CUBIC: bool>(
        base_ptr: *const ShaperXYSeg,
        min_idx: usize,
        max_idx: usize,
        sp: &ShaperPulses,
        move_time: f64,
    ) -> Option<f64> {
        let num_pulses = sp.num_pulses;
        let p_ind = sp.p_ind;
        let mut res = 0.0;

        let mut idx = SHAPER_WIN_RADIUS;
        let mut seg = &*base_ptr.add(idx);
        let mut t = move_time;
        let mut i = p_ind;
        while i > 0 {
            i -= 1;
            let pulse = *sp.pulses.get_unchecked(i);
            t += pulse.t;
            while t < 0.0 {
                if idx <= min_idx {
                    return None;
                }
                idx -= 1;
                seg = &*base_ptr.add(idx);
                t += seg.move_t;
            }
            let dist = eval_shaper_dist::<CUBIC>(seg.c1, seg.c2, seg.c3, t);
            let pos = if IS_Y {
                seg.sy + seg.ry * dist
            } else {
                seg.sx + seg.rx * dist
            };
            res += pulse.a * pos;
            t -= pulse.t;
        }

        idx = SHAPER_WIN_RADIUS;
        seg = &*base_ptr.add(idx);
        t = move_time;
        let mut j = p_ind;
        while j < num_pulses {
            let pulse = *sp.pulses.get_unchecked(j);
            j += 1;
            t += pulse.t;
            while t > seg.move_t {
                if idx >= max_idx {
                    return None;
                }
                t -= seg.move_t;
                idx += 1;
                seg = &*base_ptr.add(idx);
            }
            let dist = eval_shaper_dist::<CUBIC>(seg.c1, seg.c2, seg.c3, t);
            let pos = if IS_Y {
                seg.sy + seg.ry * dist
            } else {
                seg.sx + seg.rx * dist
            };
            res += pulse.a * pos;
            t -= pulse.t;
        }

        Some(res)
    }

    #[inline(always)]
    pub fn eval<const PLUS: bool, const CUBIC: bool>(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
    ) -> f64 {
        match self.mode {
            ShaperXYMode::Unshaped => {
                // Keep exact `(sx + rx * d) +/- (sy + ry * d)` 0-ULP rounding via cursor.m
                let c = if CUBIC {
                    cursor.m.get_coord(move_time)
                } else {
                    cursor.m.get_coord_trap(move_time)
                };
                if PLUS { c.x + c.y } else { c.x - c.y }
            }
            ShaperXYMode::Interior { sp_x, sp_y, c1, c2, c3, sx, rx, sy, ry } => unsafe {
                let spx = &*sp_x;
                let mut rx_acc = 0.0;
                let mut t = move_time;
                let mut i = spx.p_ind;
                while i > 0 {
                    i -= 1;
                    let pulse = *spx.pulses.get_unchecked(i);
                    t += pulse.t;
                    let dist = eval_shaper_dist::<CUBIC>(c1, c2, c3, t);
                    rx_acc += pulse.a * (sx + rx * dist);
                    t -= pulse.t;
                }
                t = move_time;
                let mut j = spx.p_ind;
                while j < spx.num_pulses {
                    let pulse = *spx.pulses.get_unchecked(j);
                    j += 1;
                    t += pulse.t;
                    let dist = eval_shaper_dist::<CUBIC>(c1, c2, c3, t);
                    rx_acc += pulse.a * (sx + rx * dist);
                    t -= pulse.t;
                }

                let spy = &*sp_y;
                let mut ry_acc = 0.0;
                t = move_time;
                let mut iy = spy.p_ind;
                while iy > 0 {
                    iy -= 1;
                    let pulse = *spy.pulses.get_unchecked(iy);
                    t += pulse.t;
                    let dist = eval_shaper_dist::<CUBIC>(c1, c2, c3, t);
                    ry_acc += pulse.a * (sy + ry * dist);
                    t -= pulse.t;
                }
                t = move_time;
                let mut jy = spy.p_ind;
                while jy < spy.num_pulses {
                    let pulse = *spy.pulses.get_unchecked(jy);
                    jy += 1;
                    t += pulse.t;
                    let dist = eval_shaper_dist::<CUBIC>(c1, c2, c3, t);
                    ry_acc += pulse.a * (sy + ry * dist);
                    t -= pulse.t;
                }

                if PLUS { rx_acc + ry_acc } else { rx_acc - ry_acc }
            },
            ShaperXYMode::Window { sp_x, sp_y, min_idx, max_idx } => unsafe {
                let base_ptr = self.segs.as_ptr() as *const ShaperXYSeg;
                if let Some(x) = Self::eval_window_axis::<false, CUBIC>(base_ptr, min_idx, max_idx, &*sp_x, move_time) {
                    if let Some(y) = Self::eval_window_axis::<true, CUBIC>(base_ptr, min_idx, max_idx, &*sp_y, move_time) {
                        return if PLUS { x + y } else { x - y };
                    }
                }
                Self::eval_fallback::<PLUS, CUBIC>(sk, cursor, move_time)
            },
            ShaperXYMode::Fallback => Self::eval_fallback::<PLUS, CUBIC>(sk, cursor, move_time),
        }
    }

    #[cold]
    #[inline(never)]
    fn eval_fallback<const PLUS: bool, const CUBIC: bool>(
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
    ) -> f64 {
        if let KinKind::InputShaper(ref is) = sk.kind {
            let m = cursor.m;
            let nx = is.sp[0].num_pulses;
            let ny = is.sp[1].num_pulses;
            let x = if nx > 0 {
                shaper_calc_axis_fast::<0, CUBIC>(cursor, move_time, &is.sp[0])
            } else {
                m.get_axis_const::<0, CUBIC>(move_time)
            };
            let y = if ny > 0 {
                shaper_calc_axis_fast::<1, CUBIC>(cursor, move_time, &is.sp[1])
            } else {
                m.get_axis_const::<1, CUBIC>(move_time)
            };
            if PLUS { x + y } else { x - y }
        } else {
            0.0
        }
    }
}

const MAX_PA_WIN: usize = 128;

#[derive(Clone, Copy)]
struct PaSegHot {
    move_t: f64,
    i_full: f64,
    w_full: f64,
}

#[derive(Clone, Copy)]
struct PaSegPoly {
    base: f64,
    half_v: f64,
    sixth_a: f64,
    fourth_j: f64,
    half_b: f64,
    third_v: f64,
    eighth_a: f64,
    fifth_j: f64,
    has_c3: bool,
}

#[inline(always)]
fn eval_pa_antideriv<const CUBIC: bool>(p: &PaSegPoly, t: f64) -> (f64, f64) {
    if CUBIC && p.has_c3 {
        let i = t * (p.base + t * (p.half_v + t * (p.sixth_a + t * p.fourth_j)));
        let w = t * t * (p.half_b + t * (p.third_v + t * (p.eighth_a + t * p.fifth_j)));
        (i, w)
    } else {
        let i = t * (p.base + t * (p.half_v + t * p.sixth_a));
        let w = t * t * (p.half_b + t * (p.third_v + t * p.eighth_a));
        (i, w)
    }
}

#[inline(always)]
fn build_pa_seg<const CUBIC: bool>(seg: &MoveSeg, pa: f64, base_off: f64) -> (PaSegHot, PaSegPoly) {
    let base = base_off + pa * seg.c1;
    let start_v = seg.c1 + pa * 2.0 * seg.c2;
    let has_c3 = CUBIC && seg.c3 != 0.0;
    let (ha, fourth_j, fifth_j) = if has_c3 {
        (seg.c2 + pa * 3.0 * seg.c3, 0.25 * seg.c3, 0.2 * seg.c3)
    } else {
        (seg.c2, 0.0, 0.0)
    };
    let half_v = 0.5 * start_v;
    let sixth_a = (1.0 / 3.0) * ha;
    let half_b = 0.5 * base;
    let third_v = (1.0 / 3.0) * start_v;
    let eighth_a = 0.25 * ha;
    let poly = PaSegPoly {
        base,
        half_v,
        sixth_a,
        fourth_j,
        half_b,
        third_v,
        eighth_a,
        fifth_j,
        has_c3,
    };
    let (i_full, w_full) = eval_pa_antideriv::<CUBIC>(&poly, seg.move_t);
    (
        PaSegHot {
            move_t: seg.move_t,
            i_full,
            w_full,
        },
        poly,
    )
}

#[derive(Clone, Copy)]
enum PaPlanMode {
    Fallback,
    SyncedVe,
    Unshaped {
        start_x: f64,
        c1: f64,
        c2: f64,
        c3: f64,
    },
    Window {
        hst: f64,
        inv_hst2: f64,
        start_base: f64,
        m_hot: PaSegHot,
        m_poly: PaSegPoly,
        back_len: usize,
        fwd_len: usize,
    },
}

/// Per-`MoveSeg` pre-staged PA integration window for `ExtruderEval::<CUBIC>`.
/// Sized for both 3-segment trapezoidal and 7-segment cubic S-curve trajectories (`64` segments
/// per side). Reduces every completely-covered neighbor segment in `[move_time - hst, move_time + hst]`
/// from ~28–36 FP ops + `TrapQ` ring dereference + `pa_lookup` down to **2 FP ops**
/// (`w_full - offset * i_full`) while preserving exact 0-ULP IEEE-754 parity with `kin_extruder.c`.
pub struct PaMovePlan {
    mode: PaPlanMode,
    back_hot: [MaybeUninit<PaSegHot>; MAX_PA_WIN],
    back_poly: [MaybeUninit<PaSegPoly>; MAX_PA_WIN],
    fwd_hot: [MaybeUninit<PaSegHot>; MAX_PA_WIN],
    fwd_poly: [MaybeUninit<PaSegPoly>; MAX_PA_WIN],
}

impl PaMovePlan {
    #[inline(always)]
    pub fn uninit() -> Self {
        Self {
            mode: PaPlanMode::Fallback,
            // SAFETY: Arrays of `MaybeUninit<T>` require no initialization.
            back_hot: unsafe { MaybeUninit::<[MaybeUninit<PaSegHot>; MAX_PA_WIN]>::uninit().assume_init() },
            back_poly: unsafe { MaybeUninit::<[MaybeUninit<PaSegPoly>; MAX_PA_WIN]>::uninit().assume_init() },
            fwd_hot: unsafe { MaybeUninit::<[MaybeUninit<PaSegHot>; MAX_PA_WIN]>::uninit().assume_init() },
            fwd_poly: unsafe { MaybeUninit::<[MaybeUninit<PaSegPoly>; MAX_PA_WIN]>::uninit().assume_init() },
        }
    }

    pub fn prepare<const CUBIC: bool>(
        &mut self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        range_start: f64,
        range_end: f64,
    ) {
        self.mode = PaPlanMode::Fallback;
        if range_start >= range_end {
            return;
        }
        let es = match sk.kind {
            KinKind::Extruder(ref es) => es,
            _ => return,
        };
        let m = cursor.m;
        let hst = es.half_smooth_time;
        if hst == 0.0 {
            self.mode = PaPlanMode::Unshaped {
                start_x: m.start_pos.x,
                c1: m.c1,
                c2: m.c2,
                c3: if CUBIC { m.c3 } else { 0.0 },
            };
            return;
        }
        if es.is_synced_or_viscoelastic_active() {
            self.mode = PaPlanMode::SyncedVe;
            return;
        }
        let (tq, pos_init) = match cursor.tq {
            Some(pair) => pair,
            None => return,
        };

        let pa_slice = es.pa_slice();
        let single_pa = if pa_slice.len() == 1 {
            Some(*unsafe { pa_slice.get_unchecked(0) })
        } else {
            None
        };

        let start_base = m.start_pos.x;
        let (pa_m, de0_m) = pa_lookup_chord::<CUBIC>(m, pa_slice, single_pa);
        let (m_hot, m_poly) = build_pa_seg::<CUBIC>(m, pa_m, if de0_m == 0.0 { 0.0 } else { de0_m });

        let (buf_ptr, head, mask, moves_len) = tq.moves_raw_ring();
        let max_pos = moves_len - 1;

        let mut sim_start = range_start - hst - 1e-9;
        let mut back_pos = pos_init;
        let mut back_len = 0usize;
        while sim_start < 0.0 {
            if back_pos <= 1 || back_len >= MAX_PA_WIN {
                return;
            }
            back_pos -= 1;
            let seg = unsafe { &*buf_ptr.add((head.wrapping_add(back_pos)) & mask) };
            sim_start += seg.move_t;
            let (pa_b, de0_b) = pa_lookup_chord::<CUBIC>(seg, pa_slice, single_pa);
            let mut off_b = seg.start_pos.x - start_base;
            if de0_b != 0.0 {
                off_b += de0_b;
            }
            let (hot, poly) = build_pa_seg::<CUBIC>(seg, pa_b, off_b);
            self.back_hot[back_len].write(hot);
            self.back_poly[back_len].write(poly);
            back_len += 1;
        }

        let mut sim_end = range_end + hst + 1e-9;
        let mut cur_mt = m.move_t;
        let mut fwd_pos = pos_init;
        let mut fwd_len = 0usize;
        while sim_end > cur_mt {
            if fwd_pos >= max_pos || fwd_len >= MAX_PA_WIN {
                return;
            }
            sim_end -= cur_mt;
            fwd_pos += 1;
            let seg = unsafe { &*buf_ptr.add((head.wrapping_add(fwd_pos)) & mask) };
            cur_mt = seg.move_t;
            let (pa_f, de0_f) = pa_lookup_chord::<CUBIC>(seg, pa_slice, single_pa);
            let mut off_f = seg.start_pos.x - start_base;
            if de0_f != 0.0 {
                off_f += de0_f;
            }
            let (hot, poly) = build_pa_seg::<CUBIC>(seg, pa_f, off_f);
            self.fwd_hot[fwd_len].write(hot);
            self.fwd_poly[fwd_len].write(poly);
            fwd_len += 1;
        }

        self.mode = PaPlanMode::Window {
            hst,
            inv_hst2: es.inv_half_smooth_time2,
            start_base,
            m_hot,
            m_poly,
            back_len,
            fwd_len,
        };
    }

    #[inline(always)]
    pub fn eval<const CUBIC: bool>(
        &self,
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
    ) -> f64 {
        match self.mode {
            PaPlanMode::SyncedVe => {
                if let KinKind::Extruder(ref es) = sk.kind {
                    extruder_calc_position_synced_ve(es, cursor, move_time)
                } else {
                    0.0
                }
            }
            PaPlanMode::Unshaped { start_x, c1, c2, c3 } => {
                start_x + eval_shaper_dist::<CUBIC>(c1, c2, c3, move_time)
            }
            PaPlanMode::Window {
                hst,
                inv_hst2,
                start_base,
                ref m_hot,
                ref m_poly,
                back_len,
                fwd_len,
            } => {
                if !(move_time >= 0.0 && move_time <= m_hot.move_t) {
                    return Self::eval_fallback::<CUBIC>(sk, cursor, move_time);
                }
                let mut start = move_time - hst;
                let mut end = move_time + hst;

                let (i_mt, w_mt) = eval_pa_antideriv::<CUBIC>(m_poly, move_time);

                let term1 = if start <= 0.0 {
                    w_mt - start * i_mt
                } else {
                    let (i_s1, w_s1) = eval_pa_antideriv::<CUBIC>(m_poly, start);
                    (w_mt - w_s1) - start * (i_mt - i_s1)
                };

                let term2 = if end >= m_hot.move_t {
                    (m_hot.w_full - w_mt) - end * (m_hot.i_full - i_mt)
                } else {
                    let (i_e2, w_e2) = eval_pa_antideriv::<CUBIC>(m_poly, end);
                    (w_e2 - w_mt) - end * (i_e2 - i_mt)
                };

                let mut res = (0.0 + term1) - term2;

                let back_hot_ptr = self.back_hot.as_ptr() as *const PaSegHot;
                let back_poly_ptr = self.back_poly.as_ptr() as *const PaSegPoly;
                let mut b_idx = 0usize;
                while start < 0.0 {
                    if b_idx >= back_len {
                        return Self::eval_fallback::<CUBIC>(sk, cursor, move_time);
                    }
                    let bh = unsafe { *back_hot_ptr.add(b_idx) };
                    start += bh.move_t;
                    if start <= 0.0 {
                        res += bh.w_full - start * bh.i_full;
                        b_idx += 1;
                    } else {
                        let bp = unsafe { &*back_poly_ptr.add(b_idx) };
                        let (si, sw) = eval_pa_antideriv::<CUBIC>(bp, start);
                        let iext = bh.i_full - si;
                        let wgt_ext = bh.w_full - sw;
                        res += wgt_ext - start * iext;
                        break;
                    }
                }

                let fwd_hot_ptr = self.fwd_hot.as_ptr() as *const PaSegHot;
                let fwd_poly_ptr = self.fwd_poly.as_ptr() as *const PaSegPoly;
                let mut cur_mt = m_hot.move_t;
                let mut f_idx = 0usize;
                while end > cur_mt {
                    if f_idx >= fwd_len {
                        return Self::eval_fallback::<CUBIC>(sk, cursor, move_time);
                    }
                    end -= cur_mt;
                    let fh = unsafe { *fwd_hot_ptr.add(f_idx) };
                    cur_mt = fh.move_t;
                    if end >= cur_mt {
                        res -= fh.w_full - end * fh.i_full;
                        f_idx += 1;
                    } else {
                        let fp = unsafe { &*fwd_poly_ptr.add(f_idx) };
                        let (ei, ew) = eval_pa_antideriv::<CUBIC>(fp, end);
                        res -= ew - end * ei;
                        break;
                    }
                }

                start_base + res * inv_hst2
            }
            PaPlanMode::Fallback => Self::eval_fallback::<CUBIC>(sk, cursor, move_time),
        }
    }

    #[cold]
    #[inline(never)]
    fn eval_fallback<const CUBIC: bool>(
        sk: &StepperKinematics,
        cursor: MoveCursor<'_>,
        move_time: f64,
    ) -> f64 {
        if let KinKind::Extruder(ref es) = sk.kind {
            extruder_calc_position_fast::<CUBIC>(es, cursor, move_time)
        } else {
            0.0
        }
    }
}

// ============================================================================
// Rotary Delta Helper
// ============================================================================

#[inline(always)]
fn rotary_two_arm_calc(dx: f64, dy: f64, upper_arm2: f64, lower_arm2: f64) -> f64 {
    let inv_dy = 1.0 / dy;
    let c1 = 0.5 * inv_dy * (dx * dx + dy * dy + upper_arm2 - lower_arm2);
    let c2 = dx * inv_dy;
    let scale = c2 * c2 + 1.0;
    let scaled_elbow_x = c1 * c2 + m_sqrt(scale * upper_arm2 - c1 * c1);
    let scaled_elbow_y = c1 * scale - c2 * scaled_elbow_x;
    m_atan2(scaled_elbow_y, scaled_elbow_x)
}

// ============================================================================
// StepperKinematics General Position & Post-Fixup Methods
// ============================================================================

impl StepperKinematics {
    #[inline]
    pub fn calc_position(&self, cursor: MoveCursor<'_>, move_time: f64) -> f64 {
        let m = cursor.m;
        match self.kind {
            KinKind::Inactive => 0.0,
            KinKind::CartesianX => m.get_coord(move_time).x,
            KinKind::CartesianY => m.get_coord(move_time).y,
            KinKind::CartesianZ => m.get_coord(move_time).z,
            KinKind::GenericCartesian(ref a) => {
                let c = m.get_coord(move_time);
                a.x * c.x + a.y * c.y + a.z * c.z
            }
            KinKind::CoreXYPlus => {
                let c = m.get_coord(move_time);
                c.x + c.y
            }
            KinKind::CoreXYMinus => {
                let c = m.get_coord(move_time);
                c.x - c.y
            }
            KinKind::CoreXZPlus => {
                let c = m.get_coord(move_time);
                c.x + c.z
            }
            KinKind::CoreXZMinus => {
                let c = m.get_coord(move_time);
                c.x - c.z
            }
            KinKind::Delta(ref ds) => {
                let c = m.get_coord(move_time);
                let dx = ds.tower_x - c.x;
                let dy = ds.tower_y - c.y;
                m_sqrt(ds.arm2 - dx * dx - dy * dy) + c.z
            }
            KinKind::Deltesian(ref ds) => {
                let c = m.get_coord(move_time);
                let dx = c.x - ds.arm_x;
                m_sqrt(ds.arm2 - dx * dx) + c.z
            }
            KinKind::PolarRadius => {
                let c = m.get_coord(move_time);
                m_sqrt(c.x * c.x + c.y * c.y)
            }
            KinKind::PolarAngle => {
                let c = m.get_coord(move_time);
                let mut angle = m_atan2(c.y, c.x);
                if angle - self.commanded_pos > PI {
                    angle -= 2.0 * PI;
                } else if angle - self.commanded_pos < -PI {
                    angle += 2.0 * PI;
                }
                angle
            }
            KinKind::RotaryDelta(ref rs) => {
                let c = m.get_coord(move_time);
                let sjz = c.y * rs.cos - c.x * rs.sin;
                let sjx = c.x * rs.cos + c.y * rs.sin - rs.shoulder_radius;
                let sjy = c.z - rs.shoulder_height;
                rotary_two_arm_calc(sjx, sjy, rs.upper_arm2, rs.lower_arm2 - sjz * sjz)
            }
            KinKind::Winch(ref anchor) => {
                let c = m.get_coord(move_time);
                let dx = anchor.x - c.x;
                let dy = anchor.y - c.y;
                let dz = anchor.z - c.z;
                m_sqrt(dx * dx + dy * dy + dz * dz)
            }
            KinKind::DualCarriage(ref dc) => {
                if dc.orig_sk.is_null() {
                    return 0.0;
                }
                let pos = m.get_coord(move_time);
                let dummy = MoveSeg {
                    move_t: 2.0 * DUMMY_T,
                    start_pos: Coord {
                        x: pos.x * dc.x_scale + dc.x_offs,
                        y: pos.y * dc.y_scale + dc.y_offs,
                        z: pos.z,
                    },
                    ..MoveSeg::default()
                };
                unsafe { (*dc.orig_sk).calc_position(MoveCursor::dummy(&dummy), DUMMY_T) }
            }
            KinKind::InputShaper(ref is) => {
                if is.orig_sk.is_null() {
                    return 0.0;
                }
                let orig = unsafe { &*is.orig_sk };
                match is.mode {
                    ShaperAxisMode::None => 0.0,
                    ShaperAxisMode::X => {
                        let sx = &is.sp[0];
                        if sx.num_pulses == 0 {
                            return orig.calc_position(cursor, move_time);
                        }
                        let dummy = MoveSeg {
                            move_t: 2.0 * DUMMY_T,
                            start_pos: Coord::new(
                                shaper_calc_axis(cursor, 0, move_time, sx),
                                0.0,
                                0.0,
                            ),
                            ..MoveSeg::default()
                        };
                        orig.calc_position(MoveCursor::dummy(&dummy), DUMMY_T)
                    }
                    ShaperAxisMode::Y => {
                        let sy = &is.sp[1];
                        if sy.num_pulses == 0 {
                            return orig.calc_position(cursor, move_time);
                        }
                        let dummy = MoveSeg {
                            move_t: 2.0 * DUMMY_T,
                            start_pos: Coord::new(
                                0.0,
                                shaper_calc_axis(cursor, 1, move_time, sy),
                                0.0,
                            ),
                            ..MoveSeg::default()
                        };
                        orig.calc_position(MoveCursor::dummy(&dummy), DUMMY_T)
                    }
                    ShaperAxisMode::Z => {
                        let sz = &is.sp[2];
                        if sz.num_pulses == 0 {
                            return orig.calc_position(cursor, move_time);
                        }
                        let dummy = MoveSeg {
                            move_t: 2.0 * DUMMY_T,
                            start_pos: Coord::new(
                                0.0,
                                0.0,
                                shaper_calc_axis(cursor, 2, move_time, sz),
                            ),
                            ..MoveSeg::default()
                        };
                        orig.calc_position(MoveCursor::dummy(&dummy), DUMMY_T)
                    }
                    ShaperAxisMode::XYZ => {
                        if is.sp[0].num_pulses == 0
                            && is.sp[1].num_pulses == 0
                            && is.sp[2].num_pulses == 0
                        {
                            return orig.calc_position(cursor, move_time);
                        }
                        let mut pos = m.get_coord(move_time);
                        if is.sp[0].num_pulses > 0 {
                            pos.x = shaper_calc_axis(cursor, 0, move_time, &is.sp[0]);
                        }
                        if is.sp[1].num_pulses > 0 {
                            pos.y = shaper_calc_axis(cursor, 1, move_time, &is.sp[1]);
                        }
                        if is.sp[2].num_pulses > 0 {
                            pos.z = shaper_calc_axis(cursor, 2, move_time, &is.sp[2]);
                        }
                        let dummy = MoveSeg {
                            move_t: 2.0 * DUMMY_T,
                            start_pos: pos,
                            ..MoveSeg::default()
                        };
                        orig.calc_position(MoveCursor::dummy(&dummy), DUMMY_T)
                    }
                }
            }
            KinKind::Extruder(ref es) => extruder_calc_position_inline(es, cursor, move_time),
        }
    }

    #[inline]
    pub fn run_post_cb(&mut self) {
        if !self.has_post_cb {
            return;
        }
        match self.kind {
            KinKind::PolarAngle => {
                if self.commanded_pos < -PI {
                    self.commanded_pos += 2.0 * PI;
                } else if self.commanded_pos > PI {
                    self.commanded_pos -= 2.0 * PI;
                }
            }
            KinKind::InputShaper(ref is) => {
                if !is.orig_sk.is_null() {
                    unsafe {
                        (*is.orig_sk).commanded_pos = self.commanded_pos;
                        (*is.orig_sk).run_post_cb();
                        self.commanded_pos = (*is.orig_sk).commanded_pos;
                    }
                }
            }
            _ => {}
        }
    }
}

// ============================================================================
// CFFI Exports for All 12 Kinematics
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn cartesian_stepper_alloc(axis: c_char) -> *mut StepperKinematics {
    let (kind, flags) = match axis as u8 {
        b'x' => (KinKind::CartesianX, AF_X),
        b'y' => (KinKind::CartesianY, AF_Y),
        b'z' => (KinKind::CartesianZ, AF_Z),
        _ => (KinKind::Inactive, 0),
    };
    alloc_sk(kind, flags, false)
}

#[no_mangle]
pub unsafe extern "C" fn generic_cartesian_stepper_set_coeffs(
    sk: *mut StepperKinematics,
    a_x: f64,
    a_y: f64,
    a_z: f64,
) {
    if sk.is_null() {
        return;
    }
    if let KinKind::GenericCartesian(ref mut a) = (*sk).kind {
        a.x = a_x;
        a.y = a_y;
        a.z = a_z;
        let mut flags = 0;
        if a_x != 0.0 {
            flags |= AF_X;
        }
        if a_y != 0.0 {
            flags |= AF_Y;
        }
        if a_z != 0.0 {
            flags |= AF_Z;
        }
        (*sk).active_flags = flags;
    }
}

#[no_mangle]
pub unsafe extern "C" fn generic_cartesian_stepper_alloc(
    a_x: f64,
    a_y: f64,
    a_z: f64,
) -> *mut StepperKinematics {
    let sk = alloc_sk(KinKind::GenericCartesian(Coord::default()), 0, false);
    generic_cartesian_stepper_set_coeffs(sk, a_x, a_y, a_z);
    sk
}

#[no_mangle]
pub unsafe extern "C" fn corexy_stepper_alloc(kind: c_char) -> *mut StepperKinematics {
    let k = match kind as u8 {
        b'+' => KinKind::CoreXYPlus,
        b'-' => KinKind::CoreXYMinus,
        _ => KinKind::Inactive,
    };
    alloc_sk(k, AF_X | AF_Y, false)
}

#[no_mangle]
pub unsafe extern "C" fn corexz_stepper_alloc(kind: c_char) -> *mut StepperKinematics {
    let k = match kind as u8 {
        b'+' => KinKind::CoreXZPlus,
        b'-' => KinKind::CoreXZMinus,
        _ => KinKind::Inactive,
    };
    alloc_sk(k, AF_X | AF_Z, false)
}

#[no_mangle]
pub unsafe extern "C" fn delta_stepper_alloc(
    arm2: f64,
    tower_x: f64,
    tower_y: f64,
) -> *mut StepperKinematics {
    alloc_sk(
        KinKind::Delta(DeltaData {
            arm2,
            tower_x,
            tower_y,
        }),
        AF_X | AF_Y | AF_Z,
        false,
    )
}

#[no_mangle]
pub unsafe extern "C" fn deltesian_stepper_alloc(
    arm2: f64,
    arm_x: f64,
) -> *mut StepperKinematics {
    alloc_sk(
        KinKind::Deltesian(DeltesianData { arm2, arm_x }),
        AF_X | AF_Z,
        false,
    )
}

#[no_mangle]
pub unsafe extern "C" fn polar_stepper_alloc(kind: c_char) -> *mut StepperKinematics {
    match kind as u8 {
        b'r' => alloc_sk(KinKind::PolarRadius, AF_X | AF_Y, false),
        b'a' => alloc_sk(KinKind::PolarAngle, AF_X | AF_Y, true),
        _ => alloc_sk(KinKind::Inactive, AF_X | AF_Y, false),
    }
}

#[no_mangle]
pub unsafe extern "C" fn rotary_delta_stepper_alloc(
    shoulder_radius: f64,
    shoulder_height: f64,
    angle: f64,
    upper_arm: f64,
    lower_arm: f64,
) -> *mut StepperKinematics {
    alloc_sk(
        KinKind::RotaryDelta(RotaryDeltaData {
            cos: m_cos(angle),
            sin: m_sin(angle),
            shoulder_radius,
            shoulder_height,
            upper_arm2: upper_arm * upper_arm,
            lower_arm2: lower_arm * lower_arm,
        }),
        AF_X | AF_Y | AF_Z,
        false,
    )
}

#[no_mangle]
pub unsafe extern "C" fn winch_stepper_alloc(
    anchor_x: f64,
    anchor_y: f64,
    anchor_z: f64,
) -> *mut StepperKinematics {
    alloc_sk(
        KinKind::Winch(Coord::new(anchor_x, anchor_y, anchor_z)),
        AF_X | AF_Y | AF_Z,
        false,
    )
}

#[no_mangle]
pub unsafe extern "C" fn dual_carriage_alloc() -> *mut StepperKinematics {
    alloc_sk(
        KinKind::DualCarriage(DualCarriageData {
            orig_sk: ptr::null_mut(),
            x_scale: 1.0,
            x_offs: 0.0,
            y_scale: 1.0,
            y_offs: 0.0,
        }),
        0,
        false,
    )
}

#[no_mangle]
pub unsafe extern "C" fn dual_carriage_set_sk(
    sk: *mut StepperKinematics,
    orig_sk: *mut StepperKinematics,
) {
    if sk.is_null() || orig_sk.is_null() {
        return;
    }
    if let KinKind::DualCarriage(ref mut dc) = (*sk).kind {
        dc.orig_sk = orig_sk;
        (*sk).active_flags = (*orig_sk).active_flags;
    }
}

#[no_mangle]
pub unsafe extern "C" fn dual_carriage_set_transform(
    sk: *mut StepperKinematics,
    axis: c_char,
    scale: f64,
    offs: f64,
) -> c_int {
    if sk.is_null() {
        return -1;
    }
    if let KinKind::DualCarriage(ref mut dc) = (*sk).kind {
        let orig_flags = if dc.orig_sk.is_null() {
            0
        } else {
            (*dc.orig_sk).active_flags
        };
        match axis as u8 {
            b'x' => {
                dc.x_scale = scale;
                dc.x_offs = offs;
                if scale == 0.0 {
                    (*sk).active_flags &= !AF_X;
                } else if (orig_flags & AF_X) != 0 {
                    (*sk).active_flags |= AF_X;
                }
                return 0;
            }
            b'y' => {
                dc.y_scale = scale;
                dc.y_offs = offs;
                if scale == 0.0 {
                    (*sk).active_flags &= !AF_Y;
                } else if (orig_flags & AF_Y) != 0 {
                    (*sk).active_flags |= AF_Y;
                }
                return 0;
            }
            _ => return -1,
        }
    }
    -1
}

#[no_mangle]
pub unsafe extern "C" fn input_shaper_alloc() -> *mut StepperKinematics {
    alloc_sk(
        KinKind::InputShaper(InputShaperData {
            orig_sk: ptr::null_mut(),
            mode: ShaperAxisMode::None,
            sp: [
                ShaperPulses::default(),
                ShaperPulses::default(),
                ShaperPulses::default(),
            ],
        }),
        0,
        false,
    )
}

#[no_mangle]
pub unsafe extern "C" fn input_shaper_update_sk(sk: *mut StepperKinematics) {
    if sk.is_null() {
        return;
    }
    let orig_flags = match (*sk).kind {
        KinKind::InputShaper(ref mut is) => {
            if is.orig_sk.is_null() {
                return;
            }
            let of = (*is.orig_sk).active_flags;
            let kin_flags = of & (AF_X | AF_Y | AF_Z);
            is.mode = if kin_flags == AF_X {
                ShaperAxisMode::X
            } else if kin_flags == AF_Y {
                ShaperAxisMode::Y
            } else if kin_flags == AF_Z {
                ShaperAxisMode::Z
            } else {
                ShaperAxisMode::XYZ
            };
            of
        }
        _ => return,
    };
    (*sk).active_flags = orig_flags;
    shaper_note_generation_time(&mut *sk);
}

#[no_mangle]
pub unsafe extern "C" fn input_shaper_set_sk(
    sk: *mut StepperKinematics,
    orig_sk: *mut StepperKinematics,
) -> c_int {
    if sk.is_null() || orig_sk.is_null() {
        return -1;
    }
    let orig_flags = (*orig_sk).active_flags;
    let mode = if orig_flags == AF_X {
        ShaperAxisMode::X
    } else if orig_flags == AF_Y {
        ShaperAxisMode::Y
    } else if orig_flags == AF_Z {
        ShaperAxisMode::Z
    } else if (orig_flags & (AF_X | AF_Y | AF_Z)) != 0 {
        ShaperAxisMode::XYZ
    } else {
        return -1;
    };

    if let KinKind::InputShaper(ref mut is) = (*sk).kind {
        is.orig_sk = orig_sk;
        is.mode = mode;
    } else {
        return -1;
    }
    (*sk).active_flags = orig_flags;
    (*sk).commanded_pos = (*orig_sk).commanded_pos;
    (*sk).last_flush_time = (*orig_sk).last_flush_time;
    (*sk).last_move_time = (*orig_sk).last_move_time;
    if (*orig_sk).has_post_cb {
        (*sk).has_post_cb = true;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn input_shaper_set_shaper_params(
    sk: *mut StepperKinematics,
    axis: c_char,
    n: c_int,
    a: *const f64,
    t: *const f64,
) -> c_int {
    if sk.is_null() {
        return -1;
    }
    let axis_u = axis as u8;
    if !(b'x'..=b'z').contains(&axis_u) {
        return -1;
    }
    let axis_ind = (axis_u - b'x') as usize;
    let mut status = 0;
    let mut updated = false;
    if let KinKind::InputShaper(ref mut is) = (*sk).kind {
        if !is.orig_sk.is_null() && ((*is.orig_sk).active_flags & KIN_FLAGS[axis_ind]) != 0 {
            status = init_shaper(n, a, t, &mut is.sp[axis_ind]);
            updated = true;
        }
    } else {
        return -1;
    }
    if updated {
        shaper_note_generation_time(&mut *sk);
    }
    status
}

#[no_mangle]
pub unsafe extern "C" fn extruder_stepper_alloc() -> *mut StepperKinematics {
    let mut inline_pa = [PaParams::default(); INLINE_PA_CAP];
    inline_pa[0] = PaParams::default();
    let seg_cache = calloc(
        SYNCED_VE_CACHE_LEN,
        core::mem::size_of::<SyncedVeSegCacheEntry>(),
    ) as *mut SyncedVeSegCacheEntry;
    alloc_sk(
        KinKind::Extruder(ExtruderData {
            half_smooth_time: 0.0,
            inv_half_smooth_time2: 0.0,
            explicit_fast_hst: 0.0,
            fast_half_smooth_time: 0.0,
            inv_fast_half_smooth_time2: 0.0,
            shaper_sync: false,
            sp_x: ShaperPulses::default(),
            sp_y: ShaperPulses::default(),
            slow_half_smooth_time: 0.0,
            inv_slow_half_smooth_time2: 0.0,
            slow_weight: 0.0,
            ve_lead_s: 0.0,
            time_offset_s: 0.0,
            inline_pa,
            heap_pa: ptr::null_mut(),
            pa_len: 1,
            heap_cap: 0,
            seg_cache,
            pa_gen: 1,
        }),
        AF_X,
        false,
    )
}

#[inline(always)]
fn extruder_note_generation_time(sk: &mut StepperKinematics) {
    if let KinKind::Extruder(ref es) = sk.kind {
        let (pre, post) = es.max_reach_pre_post();
        sk.gen_steps_pre_active = pre;
        sk.gen_steps_post_active = post;
    }
}

/// Synchronize the extruder kinematics with active X/Y Input Shaper impulse trains (`axis` = `'x'` or `'y'`).
#[no_mangle]
pub unsafe extern "C" fn extruder_set_shaper_params(
    sk: *mut StepperKinematics,
    axis: c_char,
    n: c_int,
    a: *const f64,
    t: *const f64,
) -> c_int {
    if sk.is_null() {
        return -1;
    }
    let axis_u = axis as u8;
    let status = if let KinKind::Extruder(ref mut es) = (*sk).kind {
        match axis_u {
            b'x' => init_shaper(n, a, t, &mut es.sp_x),
            b'y' => init_shaper(n, a, t, &mut es.sp_y),
            _ => return -1,
        }
    } else {
        return -1;
    };
    extruder_note_generation_time(&mut *sk);
    status
}

/// Configure XY-Shaper-Synchronized Extrusion (`shaper_sync != 0`) and 2-State Viscoelastic
/// Melt Control (`slow_smooth_time`, `slow_weight in [0, 0.48]`, `ve_lead_s`).
#[no_mangle]
pub unsafe extern "C" fn extruder_set_viscoelastic_params(
    sk: *mut StepperKinematics,
    shaper_sync: c_int,
    fast_smooth_time: f64,
    slow_smooth_time: f64,
    slow_weight: f64,
    ve_lead_s: f64,
) {
    if sk.is_null() {
        return;
    }
    if let KinKind::Extruder(ref mut es) = (*sk).kind {
        es.shaper_sync = shaper_sync != 0;
        es.explicit_fast_hst = if fast_smooth_time > 0.0 {
            0.5 * fast_smooth_time.clamp(0.004, 0.200)
        } else {
            0.0
        };
        es.refresh_derived_windows();

        let slow_hst = if slow_smooth_time > 0.0 {
            (0.5 * slow_smooth_time).clamp(0.005, 0.160)
        } else {
            0.0
        };
        let sw = if slow_hst > 0.0 && slow_weight > 0.0 {
            slow_weight.clamp(0.0, 0.48)
        } else {
            0.0
        };
        es.slow_half_smooth_time = if sw > 0.0 { slow_hst } else { 0.0 };
        es.inv_slow_half_smooth_time2 = if sw > 0.0 {
            1.0 / (slow_hst * slow_hst)
        } else {
            0.0
        };
        es.slow_weight = sw;
        es.ve_lead_s = if sw > 0.0 {
            ve_lead_s.clamp(-0.45 * slow_hst, 0.45 * slow_hst)
        } else {
            0.0
        };
    }
    extruder_note_generation_time(&mut *sk);
}

/// Set closed-loop servo group-delay differential (`time_offset_s in [-0.025, 0.025]` s)
/// between the extruder actuator and XY gantry servos.
#[no_mangle]
pub unsafe extern "C" fn extruder_set_time_offset(
    sk: *mut StepperKinematics,
    time_offset_s: f64,
) {
    if sk.is_null() {
        return;
    }
    if let KinKind::Extruder(ref mut es) = (*sk).kind {
        es.time_offset_s = if time_offset_s.is_finite() {
            time_offset_s.clamp(-0.025, 0.025)
        } else {
            0.0
        };
    }
    extruder_note_generation_time(&mut *sk);
}

#[no_mangle]
pub unsafe extern "C" fn extruder_stepper_free(sk: *mut StepperKinematics) {
    if sk.is_null() {
        return;
    }
    if let KinKind::Extruder(ref mut es) = (*sk).kind {
        if !es.heap_pa.is_null() {
            free(es.heap_pa as *mut c_void);
            es.heap_pa = ptr::null_mut();
            es.heap_cap = 0;
        }
        if !es.seg_cache.is_null() {
            free(es.seg_cache as *mut c_void);
            es.seg_cache = ptr::null_mut();
        }
    }
    free(sk as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn extruder_set_pressure_advance(
    sk: *mut StepperKinematics,
    print_time: f64,
    pressure_advance: f64,
    smooth_time: f64,
) {
    extruder_set_pressure_advance_nl(sk, print_time, pressure_advance, smooth_time, 1.0, 0.0);
}

#[no_mangle]
pub unsafe extern "C" fn extruder_set_pressure_advance_nl(
    sk: *mut StepperKinematics,
    print_time: f64,
    pressure_advance: f64,
    smooth_time: f64,
    pa_exponent: f64,
    pa_ref_vel: f64,
) {
    if sk.is_null() {
        return;
    }
    let last_flush_time = (*sk).last_flush_time;
    let old_post = (*sk).gen_steps_post_active;
    let hst = smooth_time * 0.5;

    let norm_exp = if pa_exponent > 0.0 {
        pa_exponent.clamp(0.25, 1.0)
    } else {
        1.0
    };
    let norm_vc = if pa_ref_vel > 0.0 && (norm_exp - 1.0).abs() > 1.0e-9 {
        pa_ref_vel
    } else {
        0.0
    };

    if let KinKind::Extruder(ref mut es) = (*sk).kind {
        let old_hst = es.half_smooth_time;
        es.half_smooth_time = hst;
        es.inv_half_smooth_time2 = if hst > 0.0 { 1.0 / (hst * hst) } else { 0.0 };
        es.refresh_derived_windows();
        let (_, new_post) = es.max_reach_pre_post();

        let max_post = old_hst.max(hst).max(old_post).max(new_post);
        let cleanup_time = last_flush_time - max_post;

        let slice = es.pa_slice();
        let mut drop_cnt = 0;
        while drop_cnt + 1 < slice.len() {
            if slice[drop_cnt + 1].active_print_time >= cleanup_time {
                break;
            }
            drop_cnt += 1;
        }
        if drop_cnt > 0 {
            es.drop_front(drop_cnt);
        }

        if hst > 0.0 {
            let cur_slice = es.pa_slice();
            let same = cur_slice.last().is_some_and(|last| {
                last.pressure_advance == pressure_advance
                    && last.pa_exponent == norm_exp
                    && last.pa_ref_vel == norm_vc
            });
            if !same {
                es.push_pa(PaParams {
                    pressure_advance,
                    active_print_time: print_time,
                    pa_exponent: norm_exp,
                    pa_ref_vel: norm_vc,
                });
                es.pa_gen = es.pa_gen.wrapping_add(1);
                if es.pa_gen == 0 {
                    es.pa_gen = 1;
                }
            }
        }
    }
    extruder_note_generation_time(&mut *sk);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::itersolve::{
        itersolve_calc_position_from_coord, itersolve_get_gen_steps_post_active,
        itersolve_get_gen_steps_pre_active, itersolve_is_active_axis, itersolve_set_position,
        itersolve_set_trapq,
    };
    use crate::trapq::{
        trapq_alloc, trapq_append, trapq_append_segs, trapq_check_sentinels, trapq_finalize_moves,
        trapq_free, trapq_set_position,
    };

    #[test]
    fn test_all_11_non_extruder_kinematics_libc_free_and_exact_math() {
        unsafe {
            // 1. Cartesian X/Y/Z
            let cx = cartesian_stepper_alloc(b'x' as c_char);
            let cy = cartesian_stepper_alloc(b'y' as c_char);
            let cz = cartesian_stepper_alloc(b'z' as c_char);
            assert_eq!(itersolve_calc_position_from_coord(cx, 12.5, -3.0, 4.2), 12.5);
            assert_eq!(itersolve_calc_position_from_coord(cy, 12.5, -3.0, 4.2), -3.0);
            assert_eq!(itersolve_calc_position_from_coord(cz, 12.5, -3.0, 4.2), 4.2);
            assert_eq!(itersolve_is_active_axis(cx, b'x' as c_char), 1);
            assert_eq!(itersolve_is_active_axis(cx, b'y' as c_char), 0);

            // 2. Generic Cartesian + set_coeffs
            let gc = generic_cartesian_stepper_alloc(1.5, -2.0, 0.0);
            assert_eq!(itersolve_is_active_axis(gc, b'x' as c_char), 1);
            assert_eq!(itersolve_is_active_axis(gc, b'y' as c_char), 1);
            assert_eq!(itersolve_is_active_axis(gc, b'z' as c_char), 0);
            assert!((itersolve_calc_position_from_coord(gc, 4.0, 3.0, 9.0) - 0.0).abs() < 1e-12);
            generic_cartesian_stepper_set_coeffs(gc, 0.0, 0.5, 2.0);
            assert_eq!(itersolve_is_active_axis(gc, b'x' as c_char), 0);
            assert_eq!(itersolve_is_active_axis(gc, b'z' as c_char), 1);
            assert!((itersolve_calc_position_from_coord(gc, 4.0, 3.0, 9.0) - 19.5).abs() < 1e-12);

            // 3. CoreXY +/-
            let cxy_p = corexy_stepper_alloc(b'+' as c_char);
            let cxy_m = corexy_stepper_alloc(b'-' as c_char);
            assert_eq!(itersolve_calc_position_from_coord(cxy_p, 10.0, 3.5, 1.0), 13.5);
            assert_eq!(itersolve_calc_position_from_coord(cxy_m, 10.0, 3.5, 1.0), 6.5);

            // 4. CoreXZ +/-
            let cxz_p = corexz_stepper_alloc(b'+' as c_char);
            let cxz_m = corexz_stepper_alloc(b'-' as c_char);
            assert_eq!(itersolve_calc_position_from_coord(cxz_p, 10.0, 3.5, 2.5), 12.5);
            assert_eq!(itersolve_calc_position_from_coord(cxz_m, 10.0, 3.5, 2.5), 7.5);

            // 5. Delta
            let delta = delta_stepper_alloc(250.0 * 250.0, 100.0, 50.0);
            let expected_delta = ((250.0f64 * 250.0 - 90.0 * 90.0 - 30.0 * 30.0).sqrt()) + 15.0;
            assert!(
                (itersolve_calc_position_from_coord(delta, 10.0, 20.0, 15.0) - expected_delta)
                    .abs()
                    < 1e-12
            );

            // 6. Deltesian
            let deltesian = deltesian_stepper_alloc(200.0 * 200.0, -80.0);
            let expected_deltesian = (200.0f64 * 200.0 - 90.0 * 90.0).sqrt() + 12.0;
            assert!(
                (itersolve_calc_position_from_coord(deltesian, 10.0, 99.0, 12.0)
                    - expected_deltesian)
                    .abs()
                    < 1e-12
            );

            // 7. Polar ('r' and 'a' with wraparound + post_cb normalization)
            let pr = polar_stepper_alloc(b'r' as c_char);
            let pa = polar_stepper_alloc(b'a' as c_char);
            assert!((itersolve_calc_position_from_coord(pr, 3.0, 4.0, 0.0) - 5.0).abs() < 1e-12);
            (*pa).commanded_pos = 3.0; // near +pi
            let wrapped_ang = itersolve_calc_position_from_coord(pa, -1.0, -0.01, 0.0);
            assert!(wrapped_ang > PI); // continuous across +pi without -2pi jump!
            (*pa).commanded_pos = PI + 0.25;
            (*pa).run_post_cb();
            assert!(((*pa).commanded_pos - (-PI + 0.25)).abs() < 1e-12);

            // 8. Rotary Delta
            let rd = rotary_delta_stepper_alloc(50.0, 200.0, 0.3, 120.0, 240.0);
            let rd_pos = itersolve_calc_position_from_coord(rd, 10.0, -5.0, 50.0);
            assert!(rd_pos.is_finite());

            // 9. Winch
            let winch = winch_stepper_alloc(100.0, 200.0, 300.0);
            let expected_winch = (90.0f64 * 90.0 + 180.0 * 180.0 + 270.0 * 270.0).sqrt();
            assert!(
                (itersolve_calc_position_from_coord(winch, 10.0, 20.0, 30.0) - expected_winch)
                    .abs()
                    < 1e-12
            );

            // 10. Dual Carriage (mirroring + axis disable)
            let dc = dual_carriage_alloc();
            dual_carriage_set_sk(dc, cxy_p);
            assert_eq!(dual_carriage_set_transform(dc, b'x' as c_char, -1.0, 300.0), 0);
            assert_eq!(dual_carriage_set_transform(dc, b'y' as c_char, 1.0, 0.0), 0);
            assert_eq!(dual_carriage_set_transform(dc, b'z' as c_char, 1.0, 0.0), -1);
            // x' = -10 + 300 = 290, y' = 20 -> x' + y' = 310
            assert!((itersolve_calc_position_from_coord(dc, 10.0, 20.0, 0.0) - 310.0).abs() < 1e-12);
            assert_eq!(dual_carriage_set_transform(dc, b'x' as c_char, 0.0, 50.0), 0);
            assert_eq!(itersolve_is_active_axis(dc, b'x' as c_char), 0);
            assert_eq!(itersolve_is_active_axis(dc, b'y' as c_char), 1);

            // 11. Input Shaper
            let is = input_shaper_alloc();
            assert_eq!(input_shaper_set_sk(is, cxy_p), 0);
            let a = [0.5, 0.5];
            let t = [0.0, 0.01];
            assert_eq!(
                input_shaper_set_shaper_params(is, b'x' as c_char, 2, a.as_ptr(), t.as_ptr()),
                0
            );
            assert!((itersolve_get_gen_steps_pre_active(is) - 0.005).abs() < 1e-12);
            assert!((itersolve_get_gen_steps_post_active(is) - 0.005).abs() < 1e-12);
            // Identity on static coord
            assert!(
                (itersolve_calc_position_from_coord(is, 40.0, 15.0, 0.0) - 55.0).abs() < 1e-12
            );
            // Disable with n=0 and null pointers
            assert_eq!(
                input_shaper_set_shaper_params(
                    is,
                    b'x' as c_char,
                    0,
                    ptr::null(),
                    ptr::null()
                ),
                0
            );
            assert_eq!(itersolve_get_gen_steps_pre_active(is), 0.0);

            // CRITICAL CONTRACT: Free EVERY single non-extruder allocation directly via libc::free!
            for ptr_sk in [
                is, dc, winch, rd, pa, pr, deltesian, delta, cxz_m, cxz_p, cxy_m, cxy_p, gc, cz,
                cy, cx,
            ] {
                free(ptr_sk as *mut c_void);
            }
        }
    }

    #[test]
    fn test_input_shaper_seamless_moves_to_history_boundary() {
        unsafe {
            let tq1 = trapq_alloc();
            let tq2 = trapq_alloc();

            // Queue identical 3-move sequences on tq1 and tq2 (with an initial idle gap)
            for &tq in &[tq1, tq2] {
                trapq_append(
                    tq, 1.0, 0.02, 0.03, 0.02, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 100.0, 5000.0,
                );
                // Short 5ms dwell gap at x = 5.0 before next move at 1.075
                trapq_append(
                    tq, 1.075, 0.02, 0.04, 0.02, 5.0, 0.0, 0.0, 0.6, 0.8, 0.0, 10.0, 110.0, 5000.0,
                );
                trapq_check_sentinels(tq);
            }

            // Finalize tq2 right up to 1.075 (moving the first move into `history` and
            // dropping the 5ms null-move gap!), while leaving tq1 completely unfinalized!
            trapq_finalize_moves(tq2, 1.075, 0.0);
            trapq_check_sentinels(tq2);

            let orig1 = corexy_stepper_alloc(b'+' as c_char);
            let orig2 = corexy_stepper_alloc(b'+' as c_char);
            let is1 = input_shaper_alloc();
            let is2 = input_shaper_alloc();
            input_shaper_set_sk(is1, orig1);
            input_shaper_set_sk(is2, orig2);

            // Asymmetric 3-pulse MZV on X (spanning ~36ms) and 4-pulse 2HUMP_EI on Y (~50ms)
            let ax = [0.24, 0.52, 0.24];
            let tx = [0.0, 0.018, 0.036];
            let ay = [0.16, 0.34, 0.34, 0.16];
            let ty = [0.0, 0.016, 0.032, 0.048];
            for &is in &[is1, is2] {
                assert_eq!(
                    input_shaper_set_shaper_params(is, b'x' as c_char, 3, ax.as_ptr(), tx.as_ptr()),
                    0
                );
                assert_eq!(
                    input_shaper_set_shaper_params(is, b'y' as c_char, 4, ay.as_ptr(), ty.as_ptr()),
                    0
                );
            }

            // Evaluate the move starting at print_time = 1.075 at early move_time values
            // where backward pulses reach across the finalized 5ms gap AND into history!
            // Find pos of move starting at 1.075 in both tq1 and tq2:
            let pos1 = (1..(*tq1).moves_len() - 1)
                .find(|&i| ((*tq1).move_at(i).print_time - 1.075).abs() < 1e-12)
                .unwrap();
            let pos2 = 1usize;
            assert!(((*tq2).move_at(pos2).print_time - 1.075).abs() < 1e-12);

            for k in 0..=20 {
                let mt = (k as f64) * 0.001;
                let p1 = (*is1).calc_position(MoveCursor::from_trapq(&*tq1, pos1), mt);
                let p2 = (*is2).calc_position(MoveCursor::from_trapq(&*tq2, pos2), mt);
                assert!(
                    (p1 - p2).abs() < 1e-13,
                    "mismatch at mt={mt}: unfinalized={p1} vs finalized={p2}"
                );
            }

            free(is1 as *mut c_void);
            free(is2 as *mut c_void);
            free(orig1 as *mut c_void);
            free(orig2 as *mut c_void);
            trapq_free(tq1);
            trapq_free(tq2);
        }
    }

    #[test]
    fn test_extruder_pa_overflow_cleanup_g92_isolation_and_cubic_quadrature() {
        unsafe {
            let tq = trapq_alloc();
            let es_sk = extruder_stepper_alloc();
            itersolve_set_trapq(es_sk, tq, 0.002);
            itersolve_set_position(es_sk, 0.0, 0.0, 0.0);

            // Queue >INLINE_PA_CAP (24) distinct PA changes to test heap overflow + cleanup shrink
            for i in 1..=24 {
                extruder_set_pressure_advance(es_sk, i as f64 * 0.1, 0.01 * i as f64, 0.04);
            }
            if let KinKind::Extruder(ref es) = (*es_sk).kind {
                assert!(!es.heap_pa.is_null());
                assert_eq!(es.pa_len, 25);
            } else {
                panic!("expected Extruder");
            }

            // Advance last_flush_time to 2.5s and update PA -> prunes expired entries back to inline!
            (*es_sk).last_flush_time = 2.5;
            extruder_set_pressure_advance(es_sk, 2.5, 0.04, 0.04);
            if let KinKind::Extruder(ref es) = (*es_sk).kind {
                assert!(es.heap_pa.is_null(), "should shrink back to inline buffer");
                assert!(es.pa_len <= INLINE_PA_CAP);
            }

            // Test G92 coordinate reset isolation across finalized history marker:
            trapq_append(tq, 3.0, 0.0, 0.1, 0.0, 20.0, 0.0, 0.0, 1.0, 1.0, 0.0, 10.0, 10.0, 0.0);
            trapq_set_position(tq, 3.2, 0.0, 0.0, 0.0); // G92 E0!
            trapq_append(tq, 3.25, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 10.0, 10.0, 0.0);
            // Finalize the [3.20..3.25] null move so move at 3.25 is at index 1
            trapq_finalize_moves(tq, 3.25, 0.0);
            trapq_check_sentinels(tq);
            let pos_at_g92_start =
                (*es_sk).calc_position(MoveCursor::from_trapq(&*tq, 1), 0.0);
            // Must stay near E=0 (~0.0..0.5), NEVER jump to pre-G92 E=21!
            assert!(
                pos_at_g92_start.abs() < 1.0,
                "crossed G92 boundary: {pos_at_g92_start}"
            );

            // Verify Stage-2 cubic (c3 != 0.0) closed-form PA integral against numerical Simpson quadrature!
            let pa_k = 0.04;
            let smooth_t = 0.04;
            let hst = smooth_t * 0.5;
            let cubic_move = MoveSeg {
                print_time: 10.0,
                move_t: 1.0,
                c1: 5.0,
                c2: 12.0,
                c3: -6.0,
                start_pos: Coord::new(3.0, 0.0, 0.0),
                axes_r: Coord::new(1.0, 1.0, 0.0),
            };
            let t0 = 0.4;
            let closed_form = (*es_sk).calc_position(MoveCursor::dummy(&cubic_move), t0);

            // Numerical integral: (1 / hst^2) * \int_{t0-hst}^{t0+hst} pa_pos(x) * (hst - |t0 - x|) dx
            let n_steps = 10_000usize;
            let a = t0 - hst;
            let b = t0 + hst;
            let h = (b - a) / (n_steps as f64);
            let eval_integrand = |x: f64| -> f64 {
                let nom_pos = 3.0 + (5.0 + (12.0 + (-6.0) * x) * x) * x;
                let nom_vel = 5.0 + 2.0 * 12.0 * x + 3.0 * (-6.0) * x * x;
                let pa_pos = nom_pos + pa_k * nom_vel;
                let w = hst - (t0 - x).abs();
                pa_pos * w
            };
            let mut sum = eval_integrand(a) + eval_integrand(b);
            for i in 1..n_steps {
                let x = a + (i as f64) * h;
                let coeff = if i % 2 == 1 { 4.0 } else { 2.0 };
                sum += coeff * eval_integrand(x);
            }
            let numerical = (sum * h / 3.0) / (hst * hst);
            assert!(
                (closed_form - numerical).abs() < 1e-12,
                "cubic PA mismatch: closed_form={closed_form} vs numerical={numerical}"
            );

            extruder_stepper_free(es_sk);
            trapq_free(tq);
        }
    }

    #[test]
    fn test_nonlinear_shear_thinning_pa_bit_parity_continuity_and_quadrature() {
        // 1. Pure-Rust fast_pow_pos matches std f64::powf within < 1e-14 across [0.01, 250.0]
        for &base in &[0.02f64, 0.5, 1.0, 1.37, 2.718281828, 12.5, 85.0, 240.0] {
            for &exp in &[0.25f64, 0.48, 0.65, 0.82, 1.0, -0.35, -0.5] {
                let got = fast_pow_pos(base, exp);
                let want = base.powf(exp);
                let rel = ((got - want) / want).abs();
                assert!(
                    rel < 1.0e-14,
                    "fast_pow_pos({base}, {exp}) = {got} vs {want} (rel={rel})"
                );
            }
        }

        unsafe {
            let tq = trapq_alloc();
            // Build a multi-segment ramp -> high-flow cruise -> decel sequence:
            // t in [1.0, 1.2]: v_e ramps 0 -> 10 mm/s (accel = 50 mm/s^2, d = 1.0 mm)
            // t in [1.2, 1.5]: v_e cruises at 10 mm/s (d = 3.0 mm)
            // t in [1.5, 1.7]: v_e decelerates 10 -> 0 mm/s (d = 1.0 mm)
            trapq_append(
                tq, 1.0, 0.2, 0.3, 0.2, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 10.0, 50.0,
            );
            trapq_check_sentinels(tq);

            let sk_lin = extruder_stepper_alloc();
            let sk_nl1 = extruder_stepper_alloc();
            let sk_nl = extruder_stepper_alloc();
            itersolve_set_trapq(sk_lin, tq, 0.002);
            itersolve_set_trapq(sk_nl1, tq, 0.002);
            itersolve_set_trapq(sk_nl, tq, 0.002);

            let k0 = 0.045;
            let st = 0.040;
            let n_exp = 0.60;
            let v_c = 2.0; // mm/s of 1.75mm filament (~4.8 mm^3/s)
            extruder_set_pressure_advance(sk_lin, 0.0, k0, st);
            extruder_set_pressure_advance_nl(sk_nl1, 0.0, k0, st, 1.0, v_c);
            extruder_set_pressure_advance_nl(sk_nl, 0.0, k0, st, n_exp, v_c);

            // 2. Exact 0-ULP bit parity when pa_exponent == 1.0 across all segments (1=null, 2=accel, 3=cruise, 4=decel)
            for seg_idx in 2..=4 {
                let seg = (*tq).move_at(seg_idx);
                let cur = MoveCursor::from_trapq(&*tq, seg_idx);
                let mut plan_lin = PaMovePlan::uninit();
                let mut plan_nl1 = PaMovePlan::uninit();
                plan_lin.prepare::<true>(&*sk_lin, cur, 0.0, seg.move_t);
                plan_nl1.prepare::<true>(&*sk_nl1, cur, 0.0, seg.move_t);

                for k in 0..=20 {
                    let mt = seg.move_t * (k as f64) / 20.0;
                    let p_lin = plan_lin.eval::<true>(&*sk_lin, cur, mt);
                    let p_nl1 = plan_nl1.eval::<true>(&*sk_nl1, cur, mt);
                    assert_eq!(
                        p_lin.to_bits(),
                        p_nl1.to_bits(),
                        "0-ULP bit parity failed at seg={seg_idx} mt={mt}"
                    );
                }
            }

            // 3. C^0 continuity across null->accel->cruise->decel boundaries + PaMovePlan parity
            let mut prev_end_pos: Option<f64> = None;
            for seg_idx in 1..=4 {
                let seg = (*tq).move_at(seg_idx);
                let cur = MoveCursor::from_trapq(&*tq, seg_idx);
                let mut plan_nl = PaMovePlan::uninit();
                plan_nl.prepare::<true>(&*sk_nl, cur, 0.0, seg.move_t);

                let start_p = plan_nl.eval::<true>(&*sk_nl, cur, 0.0);
                if let Some(pe) = prev_end_pos {
                    assert!(
                        (start_p - pe).abs() < 1.0e-12,
                        "discontinuity at boundary before seg {seg_idx}: {pe} -> {start_p}"
                    );
                }
                for k in 0..=10 {
                    let mt = seg.move_t * (k as f64) / 10.0;
                    let p_plan = plan_nl.eval::<true>(&*sk_nl, cur, mt);
                    let p_fast = match (*sk_nl).kind {
                        KinKind::Extruder(ref es) => {
                            extruder_calc_position_fast::<false>(es, cur, mt)
                        }
                        _ => unreachable!(),
                    };
                    let p_inline = (*sk_nl).calc_position(cur, mt);
                    assert!((p_plan - p_inline).abs() < 1.0e-13);
                    assert!((p_plan - p_fast).abs() < 1.0e-13);
                }
                prev_end_pos = Some(plan_nl.eval::<true>(&*sk_nl, cur, seg.move_t));
            }

            // 4. Mid-cruise at v_e = 10 mm/s (t_rel = 0.15 in seg 3):
            //    Linear PA advances by k0 * 10 = 0.450 mm, while shear-thinning PA (n=0.60, v_c=2.0)
            //    advances by exact \Phi(10) = (0.045 * 2.0 / 0.60) * ((1 + 5)^0.60 - 1) = 0.289375 mm!
            let cur_cruise = MoveCursor::from_trapq(&*tq, 3);
            let nom_mid = 1.0 + 10.0 * 0.15;
            let pos_lin_mid = (*sk_lin).calc_position(cur_cruise, 0.15);
            let pos_nl_mid = (*sk_nl).calc_position(cur_cruise, 0.15);
            let expected_phi = pa_nonlinear_advance_mm(10.0, k0, n_exp, v_c);
            assert!((pos_lin_mid - (nom_mid + k0 * 10.0)).abs() < 1.0e-12);
            assert!(
                (pos_nl_mid - (nom_mid + expected_phi)).abs() < 1.0e-12,
                "mid-cruise nonlinear PA={pos_nl_mid} vs expected {}",
                nom_mid + expected_phi
            );
            assert!(pos_nl_mid < pos_lin_mid - 0.15);

            // 5. Net extruded volume conservation: long after decel ends, both return to E = 5.0 mm
            trapq_append(
                tq, 1.7, 0.0, 0.2, 0.0, 5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            );
            trapq_check_sentinels(tq);
            let cur_rest = MoveCursor::from_trapq(&*tq, 5);
            let rest_lin = (*sk_lin).calc_position(cur_rest, 0.10);
            let rest_nl = (*sk_nl).calc_position(cur_rest, 0.10);
            assert!((rest_lin - 5.0).abs() < 1.0e-12);
            assert!((rest_nl - 5.0).abs() < 1.0e-12);

            extruder_stepper_free(sk_lin);
            extruder_stepper_free(sk_nl1);
            extruder_stepper_free(sk_nl);
            trapq_free(tq);
        }
    }

    #[test]
    fn test_extruder_shaper_sync_and_2state_viscoelastic_pa() {
        unsafe {
            let tq = trapq_alloc();
            // Sequence across a 90-deg X -> Y corner at v_e = 10 mm/s (t = 1.0 -> 1.3 -> 1.6), then rest:
            // Move 1 (t=1.0..1.3): pure +X (`w_x = 1.0`), start_e=0.0, start_ex=0.0, dE=3.0
            trapq_append(tq, 1.0, 0.0, 0.30, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 10.0, 10.0, 0.0);
            // Move 2 (t=1.3..1.6): pure +Y (`w_x = 0.0`), start_e=3.0, start_ex=3.0, dE=3.0
            trapq_append(tq, 1.3, 0.0, 0.30, 0.0, 3.0, 0.0, 3.0, 1.0, 1.0, 0.0, 10.0, 10.0, 0.0);
            // Move 3 (t=1.6..1.9): 45-deg diagonal (`w_x = 0.5`), start_e=6.0, start_ex=3.0, dE=3.0
            trapq_append(tq, 1.6, 0.0, 0.30, 0.0, 6.0, 0.0, 3.0, 1.0, 1.0, 0.5, 10.0, 10.0, 0.0);
            // Move 4 (t=1.9..2.3): stationary post-print rest (`E = 9.0`, `E_X = 4.5`)
            trapq_append(tq, 1.9, 0.0, 0.40, 0.0, 9.0, 0.0, 4.5, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            trapq_check_sentinels(tq);

            let sk_sync = extruder_stepper_alloc();
            let sk_asym = extruder_stepper_alloc();
            let sk_ve = extruder_stepper_alloc();
            for &sk in &[sk_sync, sk_asym, sk_ve] {
                itersolve_set_trapq(sk, tq, 0.002);
                extruder_set_pressure_advance_nl(sk, 0.0, 0.030, 0.040, 0.75, 2.0);
            }

            // Symmetric MZV-like 3-pulse shaper (`T = 0.020 s` -> pulses at `0, 0.010, 0.020`, `init_shaper` centers centroid)
            let a_sym = [0.25, 0.50, 0.25];
            let t_fast = [0.0, 0.006, 0.012]; // ~83 Hz X shaper
            let t_slow = [0.0, 0.014, 0.028]; // ~36 Hz Y shaper

            // 1. Linearity check: when sp_x == sp_y, AxisX + AxisY equals Total to machine precision across corners!
            assert_eq!(extruder_set_shaper_params(sk_sync, b'x' as c_char, 3, a_sym.as_ptr(), t_fast.as_ptr()), 0);
            assert_eq!(extruder_set_shaper_params(sk_sync, b'y' as c_char, 3, a_sym.as_ptr(), t_fast.as_ptr()), 0);
            extruder_set_viscoelastic_params(sk_sync, 1, 0.016, 0.0, 0.0, 0.0);

            // Perturb sp_y slightly by 0.0 -> compare against explicit AxisX + AxisY path (`sk_asym` with identical pulses except tiny 1e-11 t offset)
            let t_fast_eps = [0.0, 0.006, 0.012 + 1.0e-10];
            assert_eq!(extruder_set_shaper_params(sk_asym, b'x' as c_char, 3, a_sym.as_ptr(), t_fast.as_ptr()), 0);
            assert_eq!(extruder_set_shaper_params(sk_asym, b'y' as c_char, 3, a_sym.as_ptr(), t_fast_eps.as_ptr()), 0);
            extruder_set_viscoelastic_params(sk_asym, 1, 0.016, 0.0, 0.0, 0.0);

            for seg_idx in 1..=4 {
                let cur = MoveCursor::from_trapq(&*tq, seg_idx);
                for k in 0..=10 {
                    let mt = cur.m.move_t * (k as f64 / 10.0);
                    let p_tot = (*sk_sync).calc_position(cur, mt);
                    let p_split = (*sk_asym).calc_position(cur, mt);
                    assert!(
                        (p_tot - p_split).abs() < 1.0e-7,
                        "linearity mismatch at seg={seg_idx} mt={mt}: {p_tot} vs {p_split}"
                    );
                }
            }

            // 2. True asymmetric X (fast 83 Hz) -> Y (slow 36 Hz) corner + 2-state viscoelastic PA (`slow_weight=0.25, lead=+0.008s`):
            assert_eq!(extruder_set_shaper_params(sk_asym, b'y' as c_char, 3, a_sym.as_ptr(), t_slow.as_ptr()), 0);
            assert_eq!(extruder_set_shaper_params(sk_ve, b'x' as c_char, 3, a_sym.as_ptr(), t_fast.as_ptr()), 0);
            assert_eq!(extruder_set_shaper_params(sk_ve, b'y' as c_char, 3, a_sym.as_ptr(), t_slow.as_ptr()), 0);
            extruder_set_viscoelastic_params(sk_ve, 1, 0.016, 0.100, 0.25, 0.008);

            assert!(itersolve_get_gen_steps_pre_active(sk_ve) >= 0.058 - 1.0e-9);
            assert!(itersolve_get_gen_steps_post_active(sk_ve) >= 0.042 - 1.0e-9);

            // At the 90-deg X(83Hz) -> Y(36Hz) corner (end of Move 1 / start of Move 2, t = 1.30):
            // Note: `seg_idx = 1` is TrapQ's initial `0.0..1.0` null_move; moves 1..=4 sit at `seg_idx = 2..=5`.
            // Compare pure PA advance (`pos(PA=0.030) - pos(PA=0.0)`) across fast->slow vs slow->fast corners:
            // - Fast X(83Hz) -> Slow Y(36Hz): X sheds PA faster than Y ramps PA -> net PA dips below `steady_pa`!
            // - Slow X(36Hz) -> Fast Y(83Hz): slow X retains PA while fast Y overlaps -> net PA rises above `steady_pa`!
            let cur_corner = MoveCursor::from_trapq(&*tq, 3);
            let steady_pa = pa_nonlinear_advance_mm(10.0, 0.030, 0.75, 2.0);
            let pos_corner_asym = (*sk_asym).calc_position(cur_corner, 0.003);

            let sk_nom = extruder_stepper_alloc();
            itersolve_set_trapq(sk_nom, tq, 0.002);
            extruder_set_pressure_advance_nl(sk_nom, 0.0, 0.0, 0.040, 0.75, 2.0);
            assert_eq!(extruder_set_shaper_params(sk_nom, b'x' as c_char, 3, a_sym.as_ptr(), t_fast.as_ptr()), 0);
            assert_eq!(extruder_set_shaper_params(sk_nom, b'y' as c_char, 3, a_sym.as_ptr(), t_slow.as_ptr()), 0);
            extruder_set_viscoelastic_params(sk_nom, 1, 0.016, 0.0, 0.0, 0.0);
            let pos_corner_nom = (*sk_nom).calc_position(cur_corner, 0.003);
            let pa_fast_to_slow = pos_corner_asym - pos_corner_nom;
            assert!(
                pa_fast_to_slow < steady_pa - 0.009,
                "expected X(83Hz)->Y(36Hz) PA decompression below steady_pa: got {pa_fast_to_slow} vs {steady_pa}"
            );

            // Reverse shaper assignment (`X = 36 Hz slow -> Y = 83 Hz fast`) and verify symmetric opposite PA surge
            // plus exact kernel complementarity `pa_fast_to_slow + pa_slow_to_fast == 2 * steady_pa`:
            let sk_rev = extruder_stepper_alloc();
            let sk_rev_nom = extruder_stepper_alloc();
            for &(sk, pa) in &[(sk_rev, 0.030), (sk_rev_nom, 0.0)] {
                itersolve_set_trapq(sk, tq, 0.002);
                extruder_set_pressure_advance_nl(sk, 0.0, pa, 0.040, 0.75, 2.0);
                assert_eq!(extruder_set_shaper_params(sk, b'x' as c_char, 3, a_sym.as_ptr(), t_slow.as_ptr()), 0);
                assert_eq!(extruder_set_shaper_params(sk, b'y' as c_char, 3, a_sym.as_ptr(), t_fast.as_ptr()), 0);
                extruder_set_viscoelastic_params(sk, 1, 0.016, 0.0, 0.0, 0.0);
            }
            let pa_slow_to_fast =
                (*sk_rev).calc_position(cur_corner, 0.003) - (*sk_rev_nom).calc_position(cur_corner, 0.003);
            assert!(
                pa_slow_to_fast > steady_pa + 0.009,
                "expected X(36Hz)->Y(83Hz) PA overlap above steady_pa: got {pa_slow_to_fast} vs {steady_pa}"
            );
            assert!(
                ((pa_fast_to_slow + pa_slow_to_fast) - 2.0 * steady_pa).abs() < 1.0e-12,
                "complementarity mismatch: {} + {} != 2 * {}",
                pa_fast_to_slow,
                pa_slow_to_fast,
                steady_pa
            );
            extruder_stepper_free(sk_nom);
            extruder_stepper_free(sk_rev);
            extruder_stepper_free(sk_rev_nom);

            // During steady 10 -> 10 mm/s Y -> Diagonal transition (`seg_idx = 3`, `mt = 0.265`), 2-state VE has zero cruise drift:
            let pos_cruise_asym = (*sk_asym).calc_position(cur_corner, 0.265);
            let pos_cruise_ve = (*sk_ve).calc_position(cur_corner, 0.265);
            assert!((pos_cruise_ve - pos_cruise_asym).abs() < 1.0e-11);

            // Pre-stop decompression lead (`ve_lead_s = +0.008 s`) starts bleeding PA earlier before t=1.90 stop (`seg_idx = 4`):
            let cur_diag = MoveCursor::from_trapq(&*tq, 4);
            let pos_prestop_asym = (*sk_asym).calc_position(cur_diag, 0.265);
            let pos_prestop_ve = (*sk_ve).calc_position(cur_diag, 0.265);
            assert!(
                pos_prestop_ve < pos_prestop_asym - 1.0e-3,
                "expected 2-state viscoelastic lead to pre-bleed PA before stop: ve={pos_prestop_ve} asym={pos_prestop_asym}"
            );

            // Exact C^0 continuity across all segment boundaries & 100% filament mass conservation (`E = 9.000000 mm` at rest)!
            let mut plan_ve = PaMovePlan::uninit();
            let mut prev_end: Option<f64> = None;
            for seg_idx in 1..=5 {
                let cur = MoveCursor::from_trapq(&*tq, seg_idx);
                plan_ve.prepare::<true>(&*sk_ve, cur, 0.0, cur.m.move_t);
                let p0 = plan_ve.eval::<true>(&*sk_ve, cur, 0.0);
                if let Some(pe) = prev_end {
                    assert!((p0 - pe).abs() < 1.0e-12, "boundary jump {pe} -> {p0}");
                }
                prev_end = Some(plan_ve.eval::<true>(&*sk_ve, cur, cur.m.move_t));
            }
            let cur_final = MoveCursor::from_trapq(&*tq, 5);
            let final_asym = (*sk_asym).calc_position(cur_final, 0.30);
            let final_ve = (*sk_ve).calc_position(cur_final, 0.30);
            assert!((final_asym - 9.0).abs() < 1.0e-12, "final_asym={final_asym}");
            assert!((final_ve - 9.0).abs() < 1.0e-12, "final_ve={final_ve}");

            extruder_stepper_free(sk_sync);
            extruder_stepper_free(sk_asym);
            extruder_stepper_free(sk_ve);
            trapq_free(tq);
        }
    }

    #[test]
    fn test_extruder_time_offset_advances_and_delays_synced_pa_trajectory() {
        unsafe {
            let tq = trapq_alloc();
            // Move 1 (t=0.30..1.50): accel 0.40s @ 25 mm/s^2 -> v=10 mm/s (d=2.0),
            // cruise 0.40s @ 10 mm/s (d=4.0), decel 0.40s @ 25 mm/s^2 (d=2.0), w_x=0.5 (total E=8.0, E_X=4.0)
            trapq_append(tq, 0.30, 0.40, 0.40, 0.40, 0.0, 0.0, 0.0, 1.0, 1.0, 0.5, 0.0, 10.0, 25.0);
            // Move 2 (t=1.50..1.90): stationary post-print rest (`E = 8.0`, `E_X = 4.0`)
            trapq_append(tq, 1.50, 0.0, 0.40, 0.0, 8.0, 0.0, 4.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            trapq_check_sentinels(tq);

            let a_sym = [0.25, 0.50, 0.25];
            let t_x = [0.0, 0.006, 0.012];
            let t_y = [0.0, 0.014, 0.028];

            let make_sk = |dt_s: f64| -> *mut StepperKinematics {
                let sk = extruder_stepper_alloc();
                itersolve_set_trapq(sk, tq, 0.002);
                extruder_set_pressure_advance(sk, 0.0, 0.032, 0.020);
                assert_eq!(
                    extruder_set_shaper_params(sk, b'x' as c_char, 3, a_sym.as_ptr(), t_x.as_ptr()),
                    0
                );
                assert_eq!(
                    extruder_set_shaper_params(sk, b'y' as c_char, 3, a_sym.as_ptr(), t_y.as_ptr()),
                    0
                );
                extruder_set_viscoelastic_params(sk, 1, 0.016, 0.120, 0.25, 0.005);
                extruder_set_time_offset(sk, dt_s);
                sk
            };

            let sk_zero = make_sk(0.0);
            let dt = 0.0020; // +2.0 ms servo delay advance (tau_E > tau_XY)
            let sk_lead = make_sk(dt);
            let sk_lag = make_sk(-dt);

            // Generation windows must expand symmetrically to cover `time_offset_s.abs()`
            let pre0 = itersolve_get_gen_steps_pre_active(sk_zero);
            let post0 = itersolve_get_gen_steps_post_active(sk_zero);
            assert!(
                itersolve_get_gen_steps_pre_active(sk_lead) >= pre0 + dt - 1.0e-12,
                "pre_active did not expand for +time_offset"
            );
            assert!(
                itersolve_get_gen_steps_post_active(sk_lag) >= post0 + dt - 1.0e-12,
                "post_active did not expand for -time_offset"
            );

            // Clamping & NaN sanitization
            let sk_clamp = make_sk(0.500);
            assert!(
                (itersolve_get_gen_steps_pre_active(sk_clamp) - (pre0 + 0.025)).abs() < 1.0e-12
            );
            extruder_set_time_offset(sk_clamp, f64::NAN);
            assert!((itersolve_get_gen_steps_pre_active(sk_clamp) - pre0).abs() < 1.0e-12);
            extruder_stepper_free(sk_clamp);

            // Note: `trapq_append` at `print_time = 0.30 > 0` prepends a stationary null move `[0.00, 0.30]`
            // at `seg_idx = 1`, followed by accel (`seg_idx = 2`), cruise (`seg_idx = 3`), decel (`seg_idx = 4`),
            // and post-print rest (`seg_idx = 5`).
            // Exact time-shift identity across accel, cruise, and decel segments:
            // `pos(t; +dt) == pos_zero(t + dt)` and `pos(t; -dt) == pos_zero(t - dt)`.
            for &(seg_idx, mt) in &[(2usize, 0.15), (2, 0.32), (3, 0.20), (4, 0.18)] {
                let cur = MoveCursor::from_trapq(&*tq, seg_idx);
                let p_lead = (*sk_lead).calc_position(cur, mt);
                let p_zero_plus = (*sk_zero).calc_position(cur, mt + dt);
                let p_lag = (*sk_lag).calc_position(cur, mt);
                let p_zero_minus = (*sk_zero).calc_position(cur, mt - dt);
                let p_zero = (*sk_zero).calc_position(cur, mt);

                assert!(
                    (p_lead - p_zero_plus).abs() < 1.0e-12,
                    "seg {seg_idx} mt={mt}: lead={p_lead} vs zero(t+dt)={p_zero_plus}"
                );
                assert!(
                    (p_lag - p_zero_minus).abs() < 1.0e-12,
                    "seg {seg_idx} mt={mt}: lag={p_lag} vs zero(t-dt)={p_zero_minus}"
                );
                assert!(
                    p_lead > p_zero + 1.0e-3,
                    "positive time_offset must advance E trajectory during extrusion"
                );
            }

            // Exact C^0 boundary continuity and 100% filament mass conservation (`E = 8.000000 mm` at rest)
            let mut plan = PaMovePlan::uninit();
            let mut prev_end: Option<f64> = None;
            for seg_idx in 1..=5 {
                let cur = MoveCursor::from_trapq(&*tq, seg_idx);
                plan.prepare::<true>(&*sk_lead, cur, 0.0, cur.m.move_t);
                let p0 = plan.eval::<true>(&*sk_lead, cur, 0.0);
                if let Some(pe) = prev_end {
                    assert!((p0 - pe).abs() < 1.0e-12, "boundary jump {pe} -> {p0}");
                }
                prev_end = Some(plan.eval::<true>(&*sk_lead, cur, cur.m.move_t));
            }
            let cur_rest = MoveCursor::from_trapq(&*tq, 5);
            assert!(((*sk_lead).calc_position(cur_rest, 0.35) - 8.0).abs() < 1.0e-12);
            assert!(((*sk_lag).calc_position(cur_rest, 0.35) - 8.0).abs() < 1.0e-12);

            extruder_stepper_free(sk_zero);
            extruder_stepper_free(sk_lead);
            extruder_stepper_free(sk_lag);
            trapq_free(tq);
        }
    }

    #[test]
    fn test_synced_ve_seg_cache_exact_parity_history_tail_and_pa_gen_invalidation() {
        unsafe {
            let tq = trapq_alloc();
            // Build 40 short contiguous cubic (`c3 != 0`) segments spanning 0.36 s so
            // `eval_component_smooth` exercises in-ring interior segments, clipped endpoints,
            // `HistoryBackCursor` history segments, and stationary tail clamping.
            let mut t = 0.05;
            let mut e_pos = 0.0;
            let mut ex_pos = 0.0;
            for i in 0..40usize {
                let mt = 0.009;
                let c1 = 2.0 + ((i % 7) as f64) * 1.1;
                let c2 = if (i & 1) == 0 { 15.0 } else { -12.0 };
                let c3 = if (i % 3) == 0 { 220.0 } else { -180.0 };
                let wx = 0.25 + ((i % 4) as f64) * 0.2;
                let seg = MoveSeg {
                    print_time: t,
                    move_t: mt,
                    c1,
                    c2,
                    c3,
                    start_pos: Coord::new(e_pos, 0.0, ex_pos),
                    axes_r: Coord::new(1.0, 1.0, wx),
                };
                let d = (c1 + (c2 + c3 * mt) * mt) * mt;
                trapq_append_segs(tq, &seg, 1);
                e_pos += d;
                ex_pos += wx * d;
                t += mt;
            }
            trapq_check_sentinels(tq);
            // Finalize the earliest 0.14 s into `tq.history` so backward scans cross `back_pos <= 1`
            // into `HistoryBackCursor` while forward scans near the end hit stationary tail clamping.
            trapq_finalize_moves(tq, 0.14, 0.0);

            let a_x = [0.18, 0.32, 0.32, 0.18];
            let t_x = [0.0, 0.005, 0.010, 0.015];
            let a_y = [0.5, 0.5];
            let t_y = [0.0, 0.0124];

            let sk = extruder_stepper_alloc();
            itersolve_set_trapq(sk, tq, 0.002);
            extruder_set_pressure_advance_nl(sk, 0.0, 0.0289, 0.060, 0.688, 1.996);
            assert_eq!(
                extruder_set_shaper_params(sk, b'x' as c_char, 4, a_x.as_ptr(), t_x.as_ptr()),
                0
            );
            assert_eq!(
                extruder_set_shaper_params(sk, b'y' as c_char, 2, a_y.as_ptr(), t_y.as_ptr()),
                0
            );
            extruder_set_viscoelastic_params(sk, 1, 0.0, 0.160, 0.314, 0.004);
            extruder_set_time_offset(sk, 0.0015);

            let tq_ref = &*tq;
            let n_moves = tq_ref.moves_len();
            assert!(n_moves >= 12);

            // 1. Compare cached `eval_component_smooth` against uncached `eval_component_smooth_cold`
            //    across Total, AxisX, AxisY, and PaOnly at front (history), middle, and tail segments!
            let kinds = [
                ExtruderSmoothKind::Total { pa_scale: 0.686 },
                ExtruderSmoothKind::AxisX { pa_scale: 0.686 },
                ExtruderSmoothKind::AxisY { pa_scale: 0.686 },
                ExtruderSmoothKind::PaOnly,
            ];
            let sample_segs = [1usize, 2, n_moves / 2, n_moves - 2, n_moves - 1];
            if let KinKind::Extruder(ref es) = (*sk).kind {
                for &seg_idx in &sample_segs {
                    let cur = MoveCursor::from_trapq(tq_ref, seg_idx);
                    for frac in [0.0, 0.35, 0.85, 1.0] {
                        let mt = frac * cur.m.move_t;
                        for &kind in &kinds {
                            let fast_small = eval_component_smooth(es, cur, mt, 0.003, 1.0 / (0.003 * 0.003), kind);
                            let cold_small = eval_component_smooth_cold(es, cur, mt, 0.003, 1.0 / (0.003 * 0.003), kind);
                            assert!(
                                (fast_small - cold_small).abs() < 1.0e-11,
                                "small-hst mismatch seg={seg_idx} frac={frac}: fast={fast_small} cold={cold_small}"
                            );
                            let fast_big = eval_component_smooth(es, cur, mt, 0.080, 1.0 / (0.080 * 0.080), kind);
                            let cold_big = eval_component_smooth_cold(es, cur, mt, 0.080, 1.0 / (0.080 * 0.080), kind);
                            assert!(
                                (fast_big - cold_big).abs() < 1.0e-11,
                                "big-hst mismatch seg={seg_idx} frac={frac}: fast={fast_big} cold={cold_big}"
                            );
                        }
                    }
                }
            }

            // 2. Live PA change mid-stream must bump `pa_gen` and invalidate cached `(k_sec, de0)`!
            let mid_cur = MoveCursor::from_trapq(tq_ref, n_moves / 2);
            let before = (*sk).calc_position(mid_cur, 0.5 * mid_cur.m.move_t);
            extruder_set_pressure_advance_nl(sk, 0.0, 0.065, 0.060, 0.55, 1.5);
            let after = (*sk).calc_position(mid_cur, 0.5 * mid_cur.m.move_t);
            assert!(
                (after - before).abs() > 1.0e-3,
                "pa_gen must invalidate cached PA chord on parameter update: before={before} after={after}"
            );
            if let KinKind::Extruder(ref es) = (*sk).kind {
                let fast_after = eval_component_smooth(es, mid_cur, 0.5 * mid_cur.m.move_t, 0.080, 1.0 / (0.080 * 0.080), ExtruderSmoothKind::PaOnly);
                let cold_after = eval_component_smooth_cold(es, mid_cur, 0.5 * mid_cur.m.move_t, 0.080, 1.0 / (0.080 * 0.080), ExtruderSmoothKind::PaOnly);
                assert!((fast_after - cold_after).abs() < 1.0e-11);
            }

            extruder_stepper_free(sk);
            trapq_free(tq);
        }
    }
}
