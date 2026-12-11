//! `k2fast`: `#![no_std]` CFFI motion, arc, bed-mesh, G-code parser, and
//! lookahead accelerator for Klipper on Creality K2 / K2 Plus (`CPU1`).

#![cfg_attr(all(not(test), not(feature = "std"), panic = "abort"), no_std)]

extern crate alloc;

#[cfg(all(not(test), not(feature = "std"), panic = "abort"))]
mod rt {
    use core::alloc::{GlobalAlloc, Layout};
    use core::panic::PanicInfo;

    #[cfg(not(target_env = "musl"))]
    #[link(name = "c")]
    extern "C" {}

    extern "C" {
        fn malloc(size: usize) -> *mut u8;
        fn free(ptr: *mut u8);
        fn posix_memalign(memptr: *mut *mut u8, alignment: usize, size: usize) -> i32;
        fn abort() -> !;
    }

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

pub mod arcs;
pub mod engine;
pub mod gcode;
pub mod lookahead;
pub mod math;
pub mod mesh;
pub mod scurve;

pub use arcs::*;
pub use engine::*;
pub use gcode::*;
pub use lookahead::*;
pub use math::*;
pub use mesh::*;
pub use scurve::*;

pub const K2FAST_ABI_VERSION: u32 = 4;

#[no_mangle]
pub extern "C" fn k2fast_abi_version() -> u32 {
    K2FAST_ABI_VERSION
}
