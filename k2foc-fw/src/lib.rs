//! `k2foc-fw`: Zero-external-dependency `#![no_std]` hardware firmware for Creality K2 / K2 Plus
//! `C30` closed-loop 2-phase FOC stepper-servo backpacks (`WCH CH32V303CBT6`, `QingKe V4F`
//! `144 MHz` `RV32IMAFC` hardware `float32`).
//!
//! Safety & architectural invariants:
//! - **Read-only Flash**: Zero `FLASH` unlock/erase/program operations exist anywhere in this crate,
//!   structurally protecting the `12 KiB` factory RS485 bootloader (`0x0800_0000..0x0800_2FFF`),
//!   factory production `dev_uuid` block (`0x0802_2B00`), and factory `0x024B` calibration page
//!   (`0x0802_2C00..0x0802_2FFF`).
//! - **ISR-level `PB5` (`~EN`) cutoff**: Inside the `28.571 kHz` (`35 µs`) `TIM1_UP` FOC ISR itself,
//!   `PB5 == 1` (`M84` / hardware disable) or any latched fault immediately drives `PB9 = LOW`
//!   (gate-driver disable) and neutral `50%` `TIM1_CH1..4` duties, eliminating stock firmware's
//!   cooperative main-loop `PB5` polling hazard.
//! - **Circular `256`-byte `USART3` `DMA1_Channel3` RX ring**: Hardware circular DMA (`CIRC = 1`)
//!   ensures multi-drop `>= 100 B` peer replies or arbitrary bursts can never hit `CNTR == 0` or
//!   wedge RS485 communications.
//! - **Dual Shunt-Mismatch Gates**: Cross-checks both stored `0x0802_2C00` `R_shunt` metadata and
//!   a startup low-voltage $d$-axis $u_d / i_d$ winding-resistance probe before permitting closed-loop
//!   torque, preventing accidental `50 mΩ` (`021/023`) vs `20 mΩ` (`022`) mis-scaling.

#![no_std]
#![deny(warnings)]

#[cfg(test)]
extern crate std;

pub mod app;
pub mod cal_flash;
pub mod hal;
pub mod pac;
pub mod protocol;

#[cfg(target_arch = "riscv32")]
pub mod riscv_rt;

#[cfg(not(target_arch = "riscv32"))]
pub use app::sim_rig;

pub use app::*;
pub use cal_flash::*;
pub use hal::*;
pub use pac::*;
pub use protocol::*;
