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

pub const O_RDONLY: i32 = 0;
pub const O_WRONLY: i32 = 1;
pub const O_CLOEXEC: i32 = 0x80000;

pub const MCL_CURRENT: i32 = 0x0001;
pub const MCL_FUTURE: i32 = 0x0002;
pub const SCHED_FIFO: i32 = 1;

pub const TIOCGSERIAL: usize = 0x541E;
pub const TIOCSSERIAL: usize = 0x541F;
pub const ASYNC_LOW_LATENCY: i32 = 0x2000;

/// Bitmask flags returned by [`k2chelper_enable_realtime`] / [`enable_realtime`].
pub const RT_MLOCKALL_OK: i32 = 1 << 0;
pub const RT_SCHED_FIFO_OK: i32 = 1 << 1;

/// Cross-libc (`glibc` 4 B + `musl` 36–48 B) `struct sched_param` with `sched_priority` at offset 0.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SchedParam {
    pub sched_priority: i32,
    pub _reserved: [i32; 15],
}

impl SchedParam {
    pub const fn with_priority(prio: i32) -> Self {
        Self {
            sched_priority: prio,
            _reserved: [0; 15],
        }
    }
}

impl Default for SchedParam {
    fn default() -> Self {
        Self::with_priority(0)
    }
}

/// Linux `<linux/serial.h>` `struct serial_struct` (60 B on 32-bit ARMv7, 72 B on 64-bit `x86_64`).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SerialStruct {
    pub port_type: i32,
    pub line: i32,
    pub port: u32,
    pub irq: i32,
    pub flags: i32,
    pub xmit_fifo_size: i32,
    pub custom_divisor: i32,
    pub baud_base: i32,
    pub close_delay: u16,
    pub io_type: u8,
    pub reserved_char: [u8; 1],
    pub hub6: i32,
    pub closing_wait: u16,
    pub closing_wait2: u16,
    pub iomem_base: *mut u8,
    pub iomem_reg_shift: u16,
    pub port_high: u32,
    pub iomap_base: usize,
}

impl Default for SerialStruct {
    fn default() -> Self {
        Self {
            port_type: 0,
            line: 0,
            port: 0,
            irq: 0,
            flags: 0,
            xmit_fifo_size: 0,
            custom_divisor: 0,
            baud_base: 0,
            close_delay: 0,
            io_type: 0,
            reserved_char: [0; 1],
            hub6: 0,
            closing_wait: 0,
            closing_wait2: 0,
            iomem_base: core::ptr::null_mut(),
            iomem_reg_shift: 0,
            port_high: 0,
            iomap_base: 0,
        }
    }
}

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
    #[cfg(target_env = "musl")]
    pub fn ioctl(fd: i32, request: i32, ...) -> i32;
    #[cfg(not(target_env = "musl"))]
    pub fn ioctl(fd: i32, request: usize, ...) -> i32;
    pub fn isatty(fd: i32) -> i32;
    pub fn open(pathname: *const u8, flags: i32, ...) -> i32;
    pub fn readlink(pathname: *const u8, buf: *mut u8, bufsiz: usize) -> isize;
    pub fn mlockall(flags: i32) -> i32;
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
    pub fn pthread_self() -> pthread_t;
    pub fn pthread_setschedparam(thread: pthread_t, policy: i32, param: *const SchedParam) -> i32;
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

/// Format an unsigned 32-bit decimal integer into `dst`, returning bytes written.
#[inline]
pub fn format_u32_decimal(mut val: u32, dst: &mut [u8]) -> usize {
    let mut rev = [0u8; 10];
    let mut len = 0usize;
    if val == 0 {
        rev[0] = b'0';
        len = 1;
    } else {
        while val > 0 {
            rev[len] = b'0' + (val % 10) as u8;
            val /= 10;
            len += 1;
        }
    }
    let copy_len = len.min(dst.len());
    for i in 0..copy_len {
        dst[i] = rev[len - 1 - i];
    }
    copy_len
}

/// Classify a resolved `/proc/self/fd/<fd>` target path for K2 MCU UARTs (`/dev/ttyS2` or `/dev/ttyS3`).
pub fn classify_mcu_uart_path(path: &[u8]) -> Option<u8> {
    let trimmed = match path.strip_suffix(b" (deleted)") {
        Some(p) => p,
        None => path,
    };
    if trimmed == b"/dev/ttyS2" || trimmed.ends_with(b"/ttyS2") {
        Some(2)
    } else if trimmed == b"/dev/ttyS3" || trimmed.ends_with(b"/ttyS3") {
        Some(3)
    } else {
        None
    }
}

#[inline]
fn contains_irq_label_token(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() || haystack.len() < needle.len() {
        return false;
    }
    let mut pos = 0usize;
    while pos + needle.len() <= haystack.len() {
        if &haystack[pos..pos + needle.len()] == needle {
            let left_ok = pos == 0
                || matches!(
                    haystack[pos - 1],
                    b' ' | b'\t' | b':' | b'.' | b'/' | b','
                );
            let right_idx = pos + needle.len();
            let right_ok = right_idx == haystack.len()
                || matches!(
                    haystack[right_idx],
                    b' ' | b'\t' | b'\r' | b'\n' | b','
                );
            if left_ok && right_ok {
                return true;
            }
        }
        pos += 1;
    }
    false
}

/// Parse `/proc/interrupts` text and return all IRQ numbers matching `uart<N>` or `ttyS<N>`.
pub fn find_uart_irqs(proc_interrupts: &[u8], uart_num: u8) -> alloc::vec::Vec<u32> {
    let mut out = alloc::vec::Vec::new();
    if !matches!(uart_num, 0..=9) {
        return out;
    }
    let digit = b'0' + uart_num;
    let uart_label = [b'u', b'a', b'r', b't', digit];
    let ttys_label = [b't', b't', b'y', b'S', digit];

    for line in proc_interrupts.split(|&b| b == b'\n') {
        let mut s = line;
        while let Some(&first) = s.first() {
            if first == b' ' || first == b'\t' {
                s = &s[1..];
            } else {
                break;
            }
        }
        let Some(colon_idx) = s.iter().position(|&b| b == b':') else {
            continue;
        };
        if colon_idx == 0 {
            continue;
        }
        let irq_slice = &s[..colon_idx];
        if !irq_slice.iter().all(|b| b.is_ascii_digit()) {
            continue;
        }
        let mut irq: u32 = 0;
        let mut overflow = false;
        for &d in irq_slice {
            match irq
                .checked_mul(10)
                .and_then(|v| v.checked_add((d - b'0') as u32))
            {
                Some(v) => irq = v,
                None => {
                    overflow = true;
                    break;
                }
            }
        }
        if overflow {
            continue;
        }
        let rest = &s[colon_idx + 1..];
        if contains_irq_label_token(rest, &uart_label)
            || contains_irq_label_token(rest, &ttys_label)
        {
            if !out.contains(&irq) {
                out.push(irq);
            }
        }
    }
    out
}

/// Best-effort elevate the calling thread to `SCHED_FIFO` at `fifo_prio` (`1..=99`).
/// Silently returns `false` (leaving `SCHED_OTHER` intact) when unprivileged (`EPERM`).
#[inline]
pub fn try_set_current_thread_fifo(fifo_prio: i32) -> bool {
    if !(1..=99).contains(&fifo_prio) {
        return false;
    }
    let param = SchedParam::with_priority(fifo_prio);
    unsafe { pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0 }
}

/// Best-effort enable `mlockall(MCL_CURRENT | MCL_FUTURE)` and `SCHED_FIFO` `fifo_prio`
/// on the calling thread. Returns bitmask: bit 0 (`RT_MLOCKALL_OK`) = `mlockall` succeeded,
/// bit 1 (`RT_SCHED_FIFO_OK`) = `SCHED_FIFO` succeeded. Never panics or crashes when unprivileged.
pub fn enable_realtime(fifo_prio: i32) -> i32 {
    let mut mask: i32 = 0;
    unsafe {
        if mlockall(MCL_CURRENT | MCL_FUTURE) == 0 {
            mask |= RT_MLOCKALL_OK;
        }
    }
    if try_set_current_thread_fifo(fifo_prio) {
        mask |= RT_SCHED_FIFO_OK;
    }
    mask
}

/// C-ABI export of [`enable_realtime`].
#[no_mangle]
pub extern "C" fn k2chelper_enable_realtime(fifo_prio: i32) -> i32 {
    enable_realtime(fifo_prio)
}

/// Best-effort enable `ASYNC_LOW_LATENCY` (`0x2000`) via `TIOCGSERIAL`/`TIOCSSERIAL` if `fd` is a TTY.
pub fn try_enable_tty_low_latency(fd: i32) -> bool {
    if fd < 0 {
        return false;
    }
    unsafe {
        if isatty(fd) != 1 {
            return false;
        }
        let mut ser = SerialStruct::default();
        if ioctl(fd, TIOCGSERIAL as _, &mut ser as *mut SerialStruct) != 0 {
            return false;
        }
        if (ser.flags & ASYNC_LOW_LATENCY) != 0 {
            return true;
        }
        ser.flags |= ASYNC_LOW_LATENCY;
        ioctl(fd, TIOCSSERIAL as _, &ser as *const SerialStruct) == 0
    }
}

/// Read `/proc/self/fd/<fd>` symlink target into `out_buf` (zero heap allocation).
pub fn read_fd_target_path<'a>(fd: i32, out_buf: &'a mut [u8]) -> Option<&'a [u8]> {
    if fd < 0 || out_buf.is_empty() {
        return None;
    }
    let mut link_path = [0u8; 40];
    let prefix = b"/proc/self/fd/";
    link_path[..prefix.len()].copy_from_slice(prefix);
    let n_digits = format_u32_decimal(fd as u32, &mut link_path[prefix.len()..39]);
    link_path[prefix.len() + n_digits] = 0;

    let n = unsafe { readlink(link_path.as_ptr(), out_buf.as_mut_ptr(), out_buf.len()) };
    if n > 0 && (n as usize) <= out_buf.len() {
        Some(&out_buf[..n as usize])
    } else {
        None
    }
}

unsafe fn read_proc_interrupts() -> Option<alloc::vec::Vec<u8>> {
    let fd = open(b"/proc/interrupts\0".as_ptr(), O_RDONLY | O_CLOEXEC);
    if fd < 0 {
        return None;
    }
    let mut buf = alloc::vec::Vec::with_capacity(4096);
    let mut chunk = [0u8; 1024];
    loop {
        let n = read(fd, chunk.as_mut_ptr(), chunk.len());
        if n > 0 {
            if buf.len() + (n as usize) > 128 * 1024 {
                break;
            }
            buf.extend_from_slice(&chunk[..n as usize]);
        } else {
            break;
        }
    }
    close(fd);
    if buf.is_empty() {
        None
    } else {
        Some(buf)
    }
}

unsafe fn write_irq_smp_affinity(irq: u32, mask_with_nl: &[u8]) -> bool {
    let mut path = [0u8; 48];
    let p1 = b"/proc/irq/";
    let p2 = b"/smp_affinity";
    path[..p1.len()].copy_from_slice(p1);
    let dlen = format_u32_decimal(irq, &mut path[p1.len()..p1.len() + 12]);
    let off = p1.len() + dlen;
    path[off..off + p2.len()].copy_from_slice(p2);
    path[off + p2.len()] = 0;

    let fd = open(path.as_ptr(), O_WRONLY | O_CLOEXEC);
    if fd < 0 {
        return false;
    }
    let written = write(fd, mask_with_nl.as_ptr(), mask_with_nl.len());
    close(fd);
    written == mask_with_nl.len() as isize
}

/// When `fd` is a TTY (`isatty(fd) == 1`), best-effort enable `ASYNC_LOW_LATENCY` (`0x2000`)
/// and, if `/proc/self/fd/<fd>` resolves to `/dev/ttyS2` or `/dev/ttyS3`, steer matching
/// `uart2`/`ttyS2` or `uart3`/`ttyS3` `/proc/irq/<irq>/smp_affinity` to `"2\n"` (`CPU1`).
pub fn configure_mcu_tty_realtime(fd: i32) {
    if fd < 0 || unsafe { isatty(fd) } != 1 {
        return;
    }
    let _ = try_enable_tty_low_latency(fd);

    let mut path_buf = [0u8; 128];
    let Some(target) = read_fd_target_path(fd, &mut path_buf) else {
        return;
    };
    let Some(uart_num) = classify_mcu_uart_path(target) else {
        return;
    };
    if let Some(proc_int) = unsafe { read_proc_interrupts() } {
        for irq in find_uart_irqs(&proc_int, uart_num) {
            unsafe {
                let _ = write_irq_smp_affinity(irq, b"2\n");
            }
        }
    }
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
        assert_eq!(size_of::<SchedParam>(), 64);
        assert_eq!(
            size_of::<SerialStruct>(),
            if size_of::<usize>() == 8 { 72 } else { 60 }
        );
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

    #[test]
    fn test_mcu_tty_path_and_proc_interrupts_irq_parsing() {
        assert_eq!(classify_mcu_uart_path(b"/dev/ttyS2"), Some(2));
        assert_eq!(classify_mcu_uart_path(b"/dev/ttyS3"), Some(3));
        assert_eq!(classify_mcu_uart_path(b"/dev/ttyS5"), None);
        assert_eq!(classify_mcu_uart_path(b"/dev/ttyS20"), None);
        assert_eq!(classify_mcu_uart_path(b"/dev/pts/0"), None);

        let sample = b"\
           CPU0       CPU1
 18:      14210        312     GICv2  29 Level     arch_timer
 52:       8421          0     GICv2  50 Level     ttyS2
 53:       4192          0     GICv2  51 Level     2500c00.serial:uart3
 54:         12          0     GICv2  52 Level     ttyS20
 55:       1290          0     GICv2  53 Level     ttyS5
ERR:          0
";
        assert_eq!(find_uart_irqs(sample, 2), alloc::vec![52]);
        assert_eq!(find_uart_irqs(sample, 3), alloc::vec![53]);
        assert_eq!(find_uart_irqs(sample, 5), alloc::vec![55]);
        assert!(find_uart_irqs(sample, 4).is_empty());
    }

    #[test]
    fn test_unprivileged_realtime_and_tty_helpers_never_fail_or_crash() {
        let mask = k2chelper_enable_realtime(80);
        assert_eq!(mask & !(RT_MLOCKALL_OK | RT_SCHED_FIFO_OK), 0);
        assert!(!try_set_current_thread_fifo(0));
        assert!(!try_set_current_thread_fifo(100));
        assert!(!try_enable_tty_low_latency(-1));

        // Non-TTY pipe fd must cleanly no-op in both `try_enable_tty_low_latency` and `configure_mcu_tty_realtime`
        let mut fds = [-1i32; 2];
        assert_eq!(unsafe { pipe(fds.as_mut_ptr()) }, 0);
        assert!(!try_enable_tty_low_latency(fds[0]));
        configure_mcu_tty_realtime(fds[0]);
        let mut pbuf = [0u8; 128];
        let link = read_fd_target_path(fds[0], &mut pbuf);
        assert!(link.is_some());
        assert_eq!(classify_mcu_uart_path(link.unwrap()), None);
        unsafe {
            close(fds[0]);
            close(fds[1]);
        }
    }
}
