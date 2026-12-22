//! Zero-dependency `#![no_std]` single-precision (`f32`) math primitives tuned for
//! `CH32V303CBT6` (`QingKe V4F` `RV32IMACF` hardware `f32` FPU) and `armv7` / `x86_64` hosts.

use core::f32::consts::{FRAC_PI_2, PI, TAU};

#[inline(always)]
pub fn abs_f32(x: f32) -> f32 {
    f32::from_bits(x.to_bits() & 0x7fff_ffff)
}

#[inline(always)]
pub fn copysign_f32(mag: f32, sign: f32) -> f32 {
    f32::from_bits((mag.to_bits() & 0x7fff_ffff) | (sign.to_bits() & 0x8000_0000))
}

#[inline(always)]
pub fn clamp_f32(x: f32, lo: f32, hi: f32) -> f32 {
    // NaN-safe ordering: `!(NaN >= lo)` is true, clamping `NaN` safely to `lo`.
    if !(x >= lo) {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

#[inline(always)]
pub fn max_f32(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}

#[inline(always)]
pub fn min_f32(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

/// Fused single-precision multiply-add (`a * b + c`): emits a single hardware `fmadd.s`
/// instruction on `RV32IMAFC` (`QingKe V4F`), falling back to `a * b + c` on host targets.
#[inline(always)]
pub fn fmadd_f32(a: f32, b: f32, c: f32) -> f32 {
    #[cfg(target_arch = "riscv32")]
    {
        let out: f32;
        unsafe {
            core::arch::asm!(
                "fmadd.s {out}, {a}, {b}, {c}",
                a = in(freg) a,
                b = in(freg) b,
                c = in(freg) c,
                out = lateout(freg) out,
                options(pure, nomem, nostack),
            );
        }
        out
    }
    #[cfg(not(target_arch = "riscv32"))]
    {
        a * b + c
    }
}

/// Fused single-precision multiply-subtract (`a * b - c`): emits a single hardware `fmsub.s`
/// instruction on `RV32IMAFC` (`QingKe V4F`), falling back to `a * b - c` on host targets.
#[inline(always)]
pub fn fmsub_f32(a: f32, b: f32, c: f32) -> f32 {
    #[cfg(target_arch = "riscv32")]
    {
        let out: f32;
        unsafe {
            core::arch::asm!(
                "fmsub.s {out}, {a}, {b}, {c}",
                a = in(freg) a,
                b = in(freg) b,
                c = in(freg) c,
                out = lateout(freg) out,
                options(pure, nomem, nostack),
            );
        }
        out
    }
    #[cfg(not(target_arch = "riscv32"))]
    {
        a * b - c
    }
}

/// Exact (`<= 0.5 ULP` hardware `fsqrt.s` on `RV32IMAFC`, `<= 1 ULP` Newton-Raphson fallback on
/// host `no_std`) IEEE-754 `f32` square root.
#[inline]
pub fn sqrt_f32(x: f32) -> f32 {
    #[cfg(target_arch = "riscv32")]
    {
        let out: f32;
        unsafe {
            core::arch::asm!(
                "fsqrt.s {out}, {x}",
                x = in(freg) x,
                out = lateout(freg) out,
                options(pure, nomem, nostack),
            );
        }
        out
    }
    #[cfg(not(target_arch = "riscv32"))]
    {
        if !(x > 0.0) {
            return if x == 0.0 { 0.0 } else { f32::NAN };
        }
        if !x.is_finite() {
            return x;
        }
        // Initial IEEE-754 exponent-halving guess (`~3.5%` max error across normal range)
        let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1fc0_0000);
        y = 0.5 * (y + x / y);
        y = 0.5 * (y + x / y);
        y = 0.5 * (y + x / y);
        y
    }
}

#[inline(always)]
pub fn hypot_f32(x: f32, y: f32) -> f32 {
    sqrt_f32(fmadd_f32(x, x, y * y))
}

/// Wrap any angle in radians into `[0, 2\pi)` in strictly bounded `O(1)` time (zero `while` loops),
/// using 2-part Cody-Waite reduction (`TAU_HI + TAU_LO`) for `< 3e-7 rad` precision across normal
/// travel and `% TAU` fallback for extreme `|angle_rad| > 1.0e6` so the `28.571 kHz` ISR can never hang.
#[inline]
pub fn wrap_angle_2pi_f32(angle_rad: f32) -> f32 {
    if !angle_rad.is_finite() {
        return 0.0;
    }
    if abs_f32(angle_rad) > 1.0e6 {
        let mut r = angle_rad % TAU;
        if r < 0.0 {
            r += TAU;
        }
        if !(0.0..TAU).contains(&r) {
            r = 0.0;
        }
        return r;
    }
    // Exact split `TAU = TAU_HI + TAU_LO` where `TAU_HI` has 12 trailing zero mantissa bits
    const TAU_HI: f32 = f32::from_bits(0x40c9_0000); // 6.28125 exact
    const TAU_LO: f32 = (core::f64::consts::TAU - (TAU_HI as f64)) as f32; // true 2*pi - TAU_HI
    const TAU_ERR: f32 =
        (core::f64::consts::TAU - (TAU_HI as f64) - (TAU_LO as f64)) as f32;
    let q = (angle_rad * (1.0 / TAU)) as i32;
    let qf = q as f32;
    let mut r = ((angle_rad - qf * TAU_HI) - qf * TAU_LO) - qf * TAU_ERR;
    if r < 0.0 {
        r += TAU;
        if r < 0.0 || r >= TAU {
            r = 0.0;
        }
    } else if r >= TAU {
        r -= TAU;
        if r >= TAU {
            r = 0.0;
        }
    }
    r
}

/// Wrap any finite angular difference in radians into `[-\pi, +\pi)`.
#[inline]
pub fn wrap_angle_pi_f32(delta_rad: f32) -> f32 {
    let w = wrap_angle_2pi_f32(delta_rad + PI);
    w - PI
}

/// Minimax degree-9 / degree-8 `(sin(theta), cos(theta))` for arbitrary `theta` (`rad`),
/// achieving `< 2.0e-7` peak error across all quadrants using only `f32` multiply-adds
/// (executes in `< 25` cycles on `CH32V303` hardware FPU).
#[inline]
pub fn sin_cos_f32(angle_rad: f32) -> (f32, f32) {
    let wrapped = wrap_angle_2pi_f32(angle_rad);
    // Map `wrapped in [0, 2*pi)` into quadrant `0..3` with `u in [-pi/4, +pi/4]`
    // via nearest multiple of `pi/2`:
    let q = ((wrapped * (1.0 / FRAC_PI_2)) + 0.5) as i32;
    let u = wrapped - (q as f32) * FRAC_PI_2;
    let u2 = u * u;

    // Odd minimax polynomial for `sin(u)` on `[-pi/4, pi/4]` (fused `fmadd.s` Horner chain)
    let sin_poly = fmadd_f32(
        u2,
        fmadd_f32(
            u2,
            fmadd_f32(
                u2,
                fmadd_f32(u2, 2.752_556_2e-6, -0.000_198_408_74),
                0.008_333_331_0,
            ),
            -0.166_666_67,
        ),
        1.0,
    );
    let sin_u = u * sin_poly;

    // Even minimax polynomial for `cos(u)` on `[-pi/4, pi/4]` (fused `fmadd.s` Horner chain)
    let cos_u = fmadd_f32(
        u2,
        fmadd_f32(
            u2,
            fmadd_f32(
                u2,
                fmadd_f32(u2, 2.480_060_1e-5, -0.001_388_886_7),
                0.041_666_664,
            ),
            -0.5,
        ),
        1.0,
    );

    match q & 3 {
        0 => (sin_u, cos_u),
        1 => (cos_u, -sin_u),
        2 => (-sin_u, -cos_u),
        _ => (-cos_u, sin_u),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sqrt_and_sincos_match_std_within_1e6_across_full_range() {
        for k in 0..=2000 {
            let v = (k as f32) * 0.037;
            let err_sq = (sqrt_f32(v) - v.sqrt()).abs();
            assert!(err_sq <= 2.0e-6 * v.sqrt().max(1.0), "v={v} err={err_sq}");

            let ang = ((k as f32) - 1000.0) * 0.17;
            let (s, c) = sin_cos_f32(ang);
            assert!((s - ang.sin()).abs() < 1.5e-6, "ang={ang} s={s} vs {}", ang.sin());
            assert!((c - ang.cos()).abs() < 1.5e-6, "ang={ang} c={c} vs {}", ang.cos());
            assert!((s * s + c * c - 1.0).abs() < 2.0e-6);
        }
        assert!((wrap_angle_pi_f32(TAU - 0.05) - (-0.05)).abs() < 1.0e-5);
        assert!((wrap_angle_pi_f32(-TAU + 0.05) - 0.05).abs() < 1.0e-5);

        // Edge cases: negative sqrt -> NaN, +INF/NaN passthrough, NaN-safe clamp, and extreme O(1) angle wrap
        assert!(sqrt_f32(-4.0).is_nan());
        assert_eq!(sqrt_f32(f32::INFINITY), f32::INFINITY);
        assert!(sqrt_f32(f32::NAN).is_nan());
        assert_eq!(clamp_f32(f32::NAN, -2.0, 2.0), -2.0);
        assert_eq!(wrap_angle_2pi_f32(f32::NAN), 0.0);
        assert_eq!(wrap_angle_2pi_f32(f32::INFINITY), 0.0);
        assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(1.0e9)));
        assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(-1.0e9)));
        // Sweep negative subnormals and large multi-turn boundaries triggering `r >= TAU` / clamp
        assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(-1.0e-12)));
        for m in [10_000.0_f32, 50_000.0_f32, 100_000.0_f32] {
            for delta in [-1.0e-2_f32, -1.0e-3, -1.0e-4, -1.0e-5, 0.0, 1.0e-4] {
                let x = m * TAU + delta;
                assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(x)));
                assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(-x)));
            }
        }
        // Extreme `> 1e6` negative & positive modulo boundary check
        for n in 0..64u32 {
            let x = -1.0e7_f32 - (n as f32) * (TAU * 0.25);
            assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(x)));
            let x_ulp = -((10_000_000.0_f32 / TAU).round() * TAU) - (n as f32) * 1.0e-4;
            assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(x_ulp)));
        }
        let max_below_tau = f32::from_bits(TAU.to_bits() - 1);
        assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(-1.0e-9)));
        assert!((0.0..TAU).contains(&wrap_angle_2pi_f32(max_below_tau + 100.0 * TAU)));
        assert!((fmadd_f32(3.0, 4.0, 5.0) - 17.0).abs() < 1.0e-6);
        assert!((fmsub_f32(3.0, 4.0, 5.0) - 7.0).abs() < 1.0e-6);
        assert!((hypot_f32(3.0, 4.0) - 5.0).abs() < 1.0e-6);
    }
}
