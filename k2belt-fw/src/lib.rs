//! Bare-metal `#![no_std]` `WCH CH32V003` (`RV32EC`) auto belt tensioner firmware library.

#![cfg_attr(target_arch = "riscv32", no_std)]
#![deny(warnings)]

pub mod hal;
pub mod pac;

#[cfg(target_arch = "riscv32")]
pub mod riscv_rt;

pub use hal::*;
pub use pac::*;
#[cfg(target_arch = "riscv32")]
pub use riscv_rt::{
    disable_global_irqs, enable_global_irqs, wait_for_interrupt, PackedBootImageHeader,
};
