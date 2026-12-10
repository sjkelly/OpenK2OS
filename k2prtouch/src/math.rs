// SPDX-License-Identifier: GPL-3.0-or-later
//! `#![no_std]` math wrappers backed by hardware IEEE-754 bit ops and `libm`.

#[cfg_attr(not(target_env = "musl"), link(name = "m"))]
#[cfg_attr(not(target_env = "musl"), link(name = "c"))]
extern "C" {
    fn atan(x: f64) -> f64;
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn rint(x: f64) -> f64;
}

#[inline(always)]
pub fn m_fabs(x: f64) -> f64 {
    f64::from_bits(x.to_bits() & 0x7fff_ffff_ffff_ffff)
}

#[inline(always)]
pub fn m_atan(x: f64) -> f64 {
    unsafe { atan(x) }
}

#[inline(always)]
pub fn m_sin(x: f64) -> f64 {
    unsafe { sin(x) }
}

#[inline(always)]
pub fn m_cos(x: f64) -> f64 {
    unsafe { cos(x) }
}

/// Round to 6 decimal places using IEEE-754 round-half-to-even (`rint`),
/// matching Python 3's `round(val, 6)`.
#[inline(always)]
pub fn round6(x: f64) -> f64 {
    if !x.is_finite() || m_fabs(x) >= 4.5e9 {
        x
    } else {
        unsafe { rint(x * 1_000_000.0) / 1_000_000.0 }
    }
}
