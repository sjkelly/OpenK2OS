//! Zero-dependency `#![no_std]` Linux / glibc / pthread / libm bindings
//! verified across both `x86_64-linux-gnu` and 32-bit `arm-linux-gnueabihf.2.28`.

#[cfg(not(target_env = "musl"))]
#[link(name = "c")]
#[link(name = "m")]
#[link(name = "pthread")]
#[allow(unknown_lints, suspicious_runtime_symbol_definitions, clashing_extern_declarations)]
extern "C" {}

/// Opaque `pthread_mutex_t` storage (48 bytes, 8-byte aligned).
/// Covers glibc `pthread_mutex_t` on both `x86_64` (40 B) and 32-bit ARMv7 (24 B).
#[repr(C, align(8))]
pub struct PthreadMutex(pub [u64; 6]);

impl PthreadMutex {
    pub const ZERO: Self = Self([0; 6]);
}

impl Default for PthreadMutex {
    fn default() -> Self {
        Self::ZERO
    }
}

/// Opaque `pthread_cond_t` storage (64 bytes, 8-byte aligned).
/// Covers glibc `pthread_cond_t` on both `x86_64` (48 B) and 32-bit ARMv7 (48 B).
#[repr(C, align(8))]
pub struct PthreadCond(pub [u64; 8]);

impl PthreadCond {
    pub const ZERO: Self = Self([0; 8]);
}

impl Default for PthreadCond {
    fn default() -> Self {
        Self::ZERO
    }
}

/// `pthread_t` (`unsigned long`: 8 B on `x86_64`, 4 B on 32-bit ARMv7).
#[allow(non_camel_case_types)]
pub type pthread_t = usize;
pub type PthreadT = usize;

/// `struct timespec` (`2 * sizeof(long)`: 16 B on `x86_64`, 8 B on ARMv7 glibc 2.28).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Timespec {
    pub tv_sec: isize,
    pub tv_nsec: isize,
}

/// `struct pollfd` (8 B on both `x86_64` and ARMv7).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PollFd {
    pub fd: i32,
    pub events: i16,
    pub revents: i16,
}

/// Linux SocketCAN `struct can_frame` (16 B, 8-byte aligned on both `x86_64` and ARMv7).
#[repr(C, align(8))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CanFrame {
    pub can_id: u32,
    pub can_dlc: u8,
    pub __pad: u8,
    pub __res0: u8,
    pub __res1: u8,
    pub data: [u8; 8],
}

pub const POLLIN: i16 = 0x001;
pub const POLLHUP: i16 = 0x010;

pub const O_NONBLOCK: i32 = 0o4000;
pub const F_GETFL: i32 = 3;
pub const F_SETFL: i32 = 4;

pub const TCOFLUSH: i32 = 1;
pub const CLOCK_MONOTONIC_RAW: i32 = 4;
pub const PR_SET_NAME: i32 = 15;

#[allow(unknown_lints, suspicious_runtime_symbol_definitions, clashing_extern_declarations)]
extern "C" {
    pub fn malloc(size: usize) -> *mut u8;
    pub fn calloc(nmemb: usize, size: usize) -> *mut u8;
    pub fn free(ptr: *mut u8);
    pub fn posix_memalign(memptr: *mut *mut u8, alignment: usize, size: usize) -> i32;
    pub fn abort() -> !;

    pub fn __errno_location() -> *mut i32;
    pub fn strerror(errnum: i32) -> *const u8;

    pub fn clock_gettime(clk_id: i32, tp: *mut Timespec) -> i32;
    pub fn prctl(option: i32, ...) -> i32;

    pub fn poll(fds: *mut PollFd, nfds: usize, timeout: i32) -> i32;
    pub fn fcntl(fd: i32, cmd: i32, ...) -> i32;
    pub fn pipe(pipefd: *mut i32) -> i32;
    pub fn close(fd: i32) -> i32;
    pub fn read(fd: i32, buf: *mut u8, count: usize) -> isize;
    pub fn write(fd: i32, buf: *const u8, count: usize) -> isize;
    pub fn tcflush(fd: i32, queue_selector: i32) -> i32;

    pub fn ceil(x: f64) -> f64;
    pub fn fabs(x: f64) -> f64;

    pub fn pthread_mutex_init(mutex: *mut PthreadMutex, attr: *const u8) -> i32;
    pub fn pthread_mutex_destroy(mutex: *mut PthreadMutex) -> i32;
    pub fn pthread_mutex_lock(mutex: *mut PthreadMutex) -> i32;
    pub fn pthread_mutex_unlock(mutex: *mut PthreadMutex) -> i32;

    pub fn pthread_cond_init(cond: *mut PthreadCond, attr: *const u8) -> i32;
    pub fn pthread_cond_destroy(cond: *mut PthreadCond) -> i32;
    pub fn pthread_cond_wait(cond: *mut PthreadCond, mutex: *mut PthreadMutex) -> i32;
    pub fn pthread_cond_signal(cond: *mut PthreadCond) -> i32;
    pub fn pthread_cond_broadcast(cond: *mut PthreadCond) -> i32;

    pub fn pthread_create(
        thread: *mut pthread_t,
        attr: *const u8,
        start_routine: unsafe extern "C" fn(*mut u8) -> *mut u8,
        arg: *mut u8,
    ) -> i32;
    pub fn pthread_join(thread: pthread_t, retval: *mut *mut u8) -> i32;
}

/// Allocate zero-initialized memory for a single `T` directly from `libc::calloc`.
/// Objects allocated with `calloc_one` are safe for Python CFFI to release directly
/// via `ffi_lib.free` (`libc::free`), provided `T` owns no secondary Rust heap allocations.
#[inline]
pub unsafe fn calloc_one<T>() -> *mut T {
    let size = core::mem::size_of::<T>().max(1);
    calloc(1, size) as *mut T
}

/// Release a `libc::malloc` / `libc::calloc` allocation if non-null.
#[inline]
pub unsafe fn free_ptr(p: *mut u8) {
    if !p.is_null() {
        free(p);
    }
}

/// Read thread-local C `errno`.
#[inline]
pub unsafe fn errno_val() -> i32 {
    let p = __errno_location();
    if p.is_null() {
        0
    } else {
        *p
    }
}

#[inline(always)]
pub fn m_ceil(x: f64) -> f64 {
    unsafe { ceil(x) }
}

#[inline(always)]
pub fn m_fabs(x: f64) -> f64 {
    unsafe { fabs(x) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, size_of};

    #[test]
    fn test_cross_arch_abi_sizes() {
        assert_eq!(size_of::<PthreadMutex>(), 48);
        assert_eq!(align_of::<PthreadMutex>(), 8);
        assert_eq!(size_of::<PthreadCond>(), 64);
        assert_eq!(align_of::<PthreadCond>(), 8);
        assert_eq!(size_of::<pthread_t>(), size_of::<usize>());
        assert_eq!(size_of::<Timespec>(), 2 * size_of::<usize>());
        assert_eq!(size_of::<PollFd>(), 8);
        assert_eq!(size_of::<CanFrame>(), 16);
        assert_eq!(align_of::<CanFrame>(), 8);
    }

    #[test]
    fn test_calloc_free_and_pthread_primitives() {
        unsafe {
            let p = calloc_one::<u64>();
            assert!(!p.is_null());
            assert_eq!(*p, 0);
            *p = 0xdead_beef_cafe_babe;
            assert_eq!(*p, 0xdead_beef_cafe_babe);
            free_ptr(p as *mut u8);

            let mut mtx = PthreadMutex::ZERO;
            assert_eq!(pthread_mutex_init(&mut mtx, core::ptr::null()), 0);
            assert_eq!(pthread_mutex_lock(&mut mtx), 0);
            assert_eq!(pthread_mutex_unlock(&mut mtx), 0);
            assert_eq!(pthread_mutex_destroy(&mut mtx), 0);
        }
    }
}
