//! Python CFFI logging callback, monotonic clock, thread naming, and string
//! dump helpers (pure-Rust `#![no_std]` port of Klipper `chelper/pyhelper.c`).

use core::ffi::c_char;
use core::fmt::{self, Write};
use core::sync::atomic::{AtomicPtr, Ordering};

pub const CLOCK_MONOTONIC_RAW: i32 = 4;
pub const PR_SET_NAME: i32 = 15;

/// Matches glibc `struct timespec` across both 64-bit `x86_64-linux-gnu` (16B)
/// and 32-bit `arm-linux-gnueabihf.2.28` (8B).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Timespec {
    pub tv_sec: isize,
    pub tv_nsec: isize,
}

pub type PythonLoggingCallback = unsafe extern "C" fn(*const c_char);

#[cfg(not(target_env = "musl"))]
#[link(name = "c")]
#[allow(unknown_lints, suspicious_runtime_symbol_definitions, clashing_extern_declarations)]
extern "C" {}

#[allow(unknown_lints, suspicious_runtime_symbol_definitions, clashing_extern_declarations)]
extern "C" {
    fn clock_gettime(clk_id: i32, tp: *mut Timespec) -> i32;
    fn prctl(option: i32, ...) -> i32;
    fn write(fd: i32, buf: *const u8, count: usize) -> isize;
    fn strerror(errnum: i32) -> *const u8;
    fn __errno_location() -> *mut i32;
}

static PYTHON_LOGGING_CALLBACK: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

/// Convert a floating-point timestamp (seconds) into a `Timespec`.
#[inline]
pub fn fill_time(time: f64) -> Timespec {
    let t = time as isize;
    let nsec = ((time - (t as f64)) * 1_000_000_000.0) as isize;
    Timespec {
        tv_sec: t,
        tv_nsec: nsec,
    }
}

/// Return the monotonic system time (`CLOCK_MONOTONIC_RAW`) in seconds.
#[no_mangle]
pub extern "C" fn get_monotonic() -> f64 {
    let mut ts = Timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    let ret = unsafe { clock_gettime(CLOCK_MONOTONIC_RAW, &mut ts) };
    if ret != 0 {
        report_errno("clock_gettime", ret);
        return 0.0;
    }
    (ts.tv_sec as f64) + (ts.tv_nsec as f64) * 0.000_000_001
}

/// Register Python's error logging callback (or `None` to restore stderr fallback).
#[no_mangle]
pub unsafe extern "C" fn set_python_logging_callback(func: Option<PythonLoggingCallback>) {
    let ptr = match func {
        Some(f) => f as usize as *mut (),
        None => core::ptr::null_mut(),
    };
    PYTHON_LOGGING_CALLBACK.store(ptr, Ordering::Release);
}

/// Set the calling OS thread's name (up to 15 bytes + NUL) via `prctl(PR_SET_NAME)`.
#[no_mangle]
pub unsafe extern "C" fn set_thread_name(name: *const c_char) -> i32 {
    if name.is_null() {
        return -1;
    }
    prctl(PR_SET_NAME, name as usize, 0usize, 0usize, 0usize)
}

fn emit_log_bytes(bytes: &[u8]) {
    // Match `char buf[512]` in upstream `pyhelper.c` (+1 slot for stderr newline).
    let mut buf = [0u8; 513];
    let mut len = 0usize;
    let limit = bytes.len().min(511);
    while len < limit && bytes[len] != 0 {
        buf[len] = bytes[len];
        len += 1;
    }

    let raw = PYTHON_LOGGING_CALLBACK.load(Ordering::Acquire);
    if !raw.is_null() {
        buf[len] = 0;
        let cb: PythonLoggingCallback = unsafe { core::mem::transmute(raw) };
        unsafe { cb(buf.as_ptr() as *const c_char) };
    } else {
        buf[len] = b'\n';
        let _ = unsafe { write(2, buf.as_ptr(), len + 1) };
    }
}

/// Log an error string through the Python logging callback (or stderr if unset).
pub fn errorf_str(msg: &str) {
    emit_log_bytes(msg.as_bytes());
}

struct StackLogBuf {
    buf: [u8; 511],
    len: usize,
}

impl StackLogBuf {
    #[inline]
    const fn new() -> Self {
        Self {
            buf: [0u8; 511],
            len: 0,
        }
    }
}

impl Write for StackLogBuf {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let avail = self.buf.len() - self.len;
        if avail > 0 {
            let src = s.as_bytes();
            let n = src.len().min(avail);
            self.buf[self.len..self.len + n].copy_from_slice(&src[..n]);
            self.len += n;
        }
        Ok(())
    }
}

/// Format and log an error message without heap allocation.
pub fn errorf_fmt(args: fmt::Arguments<'_>) {
    let mut w = StackLogBuf::new();
    let _ = w.write_fmt(args);
    emit_log_bytes(&w.buf[..w.len]);
}

unsafe fn cstr_bytes<'a>(ptr: *const u8, max_len: usize) -> &'a [u8] {
    if ptr.is_null() {
        return b"";
    }
    let mut len = 0usize;
    while len < max_len && *ptr.add(len) != 0 {
        len += 1;
    }
    core::slice::from_raw_parts(ptr, len)
}

/// Report the current thread's `errno` alongside `where_` and return code `rc`.
pub fn report_errno(where_: &str, rc: i32) {
    let e = unsafe {
        let loc = __errno_location();
        if loc.is_null() { 0 } else { *loc }
    };
    let err_bytes = unsafe { cstr_bytes(strerror(e), 256) };
    let err_str = core::str::from_utf8(err_bytes).unwrap_or("unknown error");
    errorf_fmt(format_args!("Got error {} in {}: ({}){}", rc, where_, e, err_str));
}

#[inline]
fn hex_digit(x: u8) -> u8 {
    let nib = x & 0x0f;
    if nib < 10 {
        b'0' + nib
    } else {
        b'a' + (nib - 10)
    }
}

/// Safe slice equivalent of `dump_string`: escapes non-printable bytes and `\`
/// as `\xHH` into `outbuf` (always NUL-terminating `outbuf` if non-empty) and
/// returns the formatted ASCII `&str` (excluding the trailing NUL).
pub fn dump_string_slice<'a>(outbuf: &'a mut [u8], inbuf: &[u8]) -> &'a str {
    if outbuf.is_empty() {
        return "";
    }
    if outbuf.len() < 5 {
        outbuf[0] = 0;
        return "";
    }
    let outend = outbuf.len() - 5;
    let mut o = 0usize;
    let mut p = 0usize;
    while p < inbuf.len() && o < outend {
        let c = inbuf[p];
        p += 1;
        if c > 31 && c < 127 && c != b'\\' {
            outbuf[o] = c;
            o += 1;
            continue;
        }
        outbuf[o] = b'\\';
        outbuf[o + 1] = b'x';
        outbuf[o + 2] = hex_digit(c >> 4);
        outbuf[o + 3] = hex_digit(c & 0x0f);
        o += 4;
    }
    outbuf[o] = 0;
    // Guaranteed valid ASCII (`32..=126` or `\xHH`).
    unsafe { core::str::from_utf8_unchecked(&outbuf[..o]) }
}

/// Translate a binary buffer into an escaped NUL-terminated ASCII C string,
/// matching upstream `dump_string(outbuf, outbuf_size, inbuf, inbuf_size)`.
pub unsafe fn dump_string(
    outbuf: *mut u8,
    outbuf_size: i32,
    inbuf: *const u8,
    inbuf_size: i32,
) -> *mut u8 {
    if outbuf.is_null() || outbuf_size <= 0 {
        return outbuf;
    }
    let out_slice = core::slice::from_raw_parts_mut(outbuf, outbuf_size as usize);
    let in_slice = if inbuf.is_null() || inbuf_size <= 0 {
        &[]
    } else {
        core::slice::from_raw_parts(inbuf, inbuf_size as usize)
    };
    let _ = dump_string_slice(out_slice, in_slice);
    outbuf
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::string::String;
    use alloc::vec::Vec;
    use std::sync::Mutex;

    // Serialize callback tests since `PYTHON_LOGGING_CALLBACK` is process-global.
    static LOG_TEST_LOCK: Mutex<()> = Mutex::new(());
    static CAPTURED_LOGS: Mutex<Vec<String>> = Mutex::new(Vec::new());

    unsafe extern "C" fn test_log_cb(msg: *const c_char) {
        let bytes = cstr_bytes(msg as *const u8, 1024);
        let s = String::from_utf8_lossy(bytes).into_owned();
        CAPTURED_LOGS.lock().unwrap().push(s);
    }

    #[test]
    fn test_get_monotonic_advances() {
        let t0 = get_monotonic();
        assert!(t0 > 0.0);
        let t1 = get_monotonic();
        assert!(t1 >= t0);
    }

    #[test]
    fn test_fill_time() {
        let ts = fill_time(123.25);
        assert_eq!(ts.tv_sec, 123);
        assert_eq!(ts.tv_nsec, 250_000_000);
    }

    #[test]
    fn test_logging_callback_and_report_errno() {
        let _guard = LOG_TEST_LOCK.lock().unwrap();
        CAPTURED_LOGS.lock().unwrap().clear();
        unsafe { set_python_logging_callback(Some(test_log_cb)) };

        errorf_str("hello from k2chelper");
        unsafe { *__errno_location() = 22 }; // EINVAL
        report_errno("unit_test_op", -1);

        unsafe { set_python_logging_callback(None) };

        let logs = CAPTURED_LOGS.lock().unwrap();
        assert_eq!(logs.len(), 2);
        assert_eq!(logs[0], "hello from k2chelper");
        assert!(
            logs[1].starts_with("Got error -1 in unit_test_op: (22)"),
            "unexpected errno log: {}",
            logs[1]
        );
    }

    #[test]
    fn test_dump_string_escapes_and_truncates_like_c() {
        let mut out = [0xffu8; 32];
        let input = b"Ab\\c\x00\x1f\x7f\xfeZ";
        let s = dump_string_slice(&mut out, input);
        assert_eq!(s, "Ab\\x5cc\\x00\\x1f\\x7f\\xfeZ");
        assert_eq!(out[s.len()], 0);

        // Verify exact C boundary behavior (`outend = outbuf_size - 5`).
        let mut small = [0xffu8; 10];
        let ptr = unsafe {
            dump_string(
                small.as_mut_ptr(),
                small.len() as i32,
                b"\x01\x02\x03".as_ptr(),
                3,
            )
        };
        assert_eq!(ptr, small.as_mut_ptr());
        // `outend = 5`: `\x01` writes 4 bytes (o=4 < 5), `\x02` writes 4 bytes (o=8 >= 5), stops!
        assert_eq!(&small[..9], b"\\x01\\x02\0");
    }

    #[test]
    fn test_set_thread_name_in_spawned_thread() {
        let handle = std::thread::spawn(|| {
            let name = b"k2_step_test\0";
            let rc = unsafe { set_thread_name(name.as_ptr() as *const c_char) };
            assert_eq!(rc, 0);
            let comm = std::fs::read_to_string("/proc/thread-self/comm").unwrap();
            assert_eq!(comm.trim_end_matches('\n'), "k2_step_test");
        });
        handle.join().unwrap();
    }
}
