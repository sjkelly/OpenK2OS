//! `k2foc-core`: Zero-dependency `#![no_std]` 2-phase FOC servo controller, `144 MHz` step-edge
//! `\alpha-\beta-\gamma` PLL observer, Gao `LESO` disturbance observer, `24 V` negative-`i_d`
//! field-weakening (`FWC`) & CoreXY diamond voltage-ellipse solver, DMA-safe `<= 63 B` post-move
//! burst trace ring protocol, and `28.571 kHz` continuous-physics 2-phase hybrid stepper SIL
//! plant twin for Creality K2 / K2 Plus (`CH32V303CBT6` & `k2klippy` / `k2fast`).

#![no_std]
#![deny(warnings)]

#[cfg(test)]
extern crate std;

pub mod board;
pub mod foc;
pub mod math;
pub mod plant_sil;
pub mod trace_proto;

pub use board::*;
pub use foc::*;
pub use math::*;
pub use plant_sil::*;
pub use trace_proto::*;
