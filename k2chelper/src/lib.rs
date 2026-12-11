//! `k2chelper`: Zero-dependency `#![no_std]` pure-Rust replacement for Klipper's
//! `c_helper.so` optimized for Creality K2 / K2 Plus (`CPU1`).

#![cfg_attr(all(not(test), not(feature = "std"), panic = "abort"), no_std)]

extern crate alloc;

#[cfg(all(not(test), not(feature = "std"), panic = "abort"))]
mod rt {
    use core::alloc::{GlobalAlloc, Layout};
    use core::panic::PanicInfo;

    use crate::sys::{abort, free, malloc, posix_memalign};

    pub struct LibcAlloc;

    unsafe impl GlobalAlloc for LibcAlloc {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let size = if layout.size() == 0 { 1 } else { layout.size() };
            let min_malloc_align = core::mem::size_of::<usize>() * 2;
            if layout.align() <= min_malloc_align {
                malloc(size)
            } else {
                let mut ptr: *mut u8 = core::ptr::null_mut();
                if posix_memalign(&mut ptr, layout.align(), size) == 0 {
                    ptr
                } else {
                    core::ptr::null_mut()
                }
            }
        }

        unsafe fn dealloc(&self, ptr: *mut u8, _layout: Layout) {
            if !ptr.is_null() {
                free(ptr);
            }
        }
    }

    #[global_allocator]
    static ALLOCATOR: LibcAlloc = LibcAlloc;

    #[panic_handler]
    fn panic(_info: &PanicInfo) -> ! {
        unsafe { abort() }
    }

    #[no_mangle]
    pub extern "C" fn rust_eh_personality() {}

    #[no_mangle]
    pub extern "C" fn _Unwind_Resume() -> ! {
        unsafe { abort() }
    }
}

pub mod itersolve;
pub mod kinematics;
pub mod msgblock;
pub mod pollreactor;
pub mod pyhelper;
pub mod serialqueue;
pub mod stepcompress;
pub mod steppersync;
pub mod sys;
pub mod trapq;
pub mod trdispatch;

pub use itersolve::*;
pub use kinematics::*;
pub use msgblock::*;
pub use pollreactor::*;
pub use pyhelper::*;
pub use serialqueue::*;
pub use stepcompress::*;
pub use steppersync::*;
pub use sys::{
    enable_realtime, k2chelper_enable_realtime, RT_MLOCKALL_OK, RT_SCHED_FIFO_OK,
};
pub use trapq::*;
pub use trdispatch::*;
