//! Bare-metal `#![no_std]` `GigaDevice GD32E230` (`ARM Cortex-M23`) side-spool RFID firmware.

#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![deny(warnings)]

pub mod hal;
pub mod pac;
pub mod rt;

pub use hal::*;
pub use pac::*;
pub use rt::{
    enable_irqs, fault_safe_reset, gd32e230_boot_init, system_reset_to_bootloader,
    PackedBootImageHeader, VectorTable,
};
