//! Bare-metal `#![no_std]` GD32F303 Klipper step-generation firmware library shared by
//! `k2mcu_main_gd32f303xe` (`mcu`) and `k2mcu_noz_gd32f303xb` (`nozzle_mcu`).

#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![deny(warnings)]

pub mod hal;
pub mod pac;
pub mod rt;

pub use hal::{
    dma0_ch5_irq_handler, dma0_ch6_irq_handler, exti15_10_irq_handler, exti3_irq_handler,
    exti9_5_irq_handler, timer_isr_ack, usart2_init, usart2_irq_handler, usart3_irq_handler,
    Gd32F303Hal,
};
pub use rt::{
    enable_irqs, fault_cutoff_and_reset, fault_cutoff_and_reset_tagged, gd32f303_boot_init,
    PackedBootImageHeader, VectorTable, RESET_TAG_FAULT, RESET_TAG_PANIC,
};
