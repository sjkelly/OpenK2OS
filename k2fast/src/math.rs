//! `libm` hardware floating-point bindings for `#![no_std]` builds.
//!
//! On ARMv7 Cortex-A7 (`arm-linux-gnueabihf`), these resolve directly to
//! `libm.so.6` (`GLIBC_2.4`) using hardware VFPv4 instructions.

#[cfg(not(target_env = "musl"))]
#[link(name = "m")]
extern "C" {}

extern "C" {
    fn sqrt(x: f64) -> f64;
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn atan2(y: f64, x: f64) -> f64;
    fn hypot(x: f64, y: f64) -> f64;
    fn floor(x: f64) -> f64;
    fn ceil(x: f64) -> f64;
    fn fabs(x: f64) -> f64;
}

#[inline(always)]
pub fn m_sqrt(x: f64) -> f64 {
    unsafe { sqrt(x) }
}

#[inline(always)]
pub fn m_sin(x: f64) -> f64 {
    unsafe { sin(x) }
}

#[inline(always)]
pub fn m_cos(x: f64) -> f64 {
    unsafe { cos(x) }
}

#[inline(always)]
pub fn m_atan2(y: f64, x: f64) -> f64 {
    unsafe { atan2(y, x) }
}

#[inline(always)]
pub fn m_hypot(x: f64, y: f64) -> f64 {
    unsafe { hypot(x, y) }
}

#[inline(always)]
pub fn m_floor(x: f64) -> f64 {
    unsafe { floor(x) }
}

#[inline(always)]
pub fn m_ceil(x: f64) -> f64 {
    unsafe { ceil(x) }
}

#[inline(always)]
pub fn m_fabs(x: f64) -> f64 {
    unsafe { fabs(x) }
}

#[inline(always)]
pub fn m_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

#[inline(always)]
pub fn m_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}
