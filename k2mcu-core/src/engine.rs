//! Core `McuEngine<H, MOVE_CAP>`: Klipper wire parser, command dispatcher, `DWT` timer wheel,
//! background task loop, and fail-safe shutdown handler.

use crate::board::{BoardProfile, CLOCK_FREQ_HZ, RECEIVE_WINDOW};
use crate::extras::{FanCheck, TmcUart, TransparentBridge, ZAlign, ZAlignReport, FANCHECK_MAX_FANS, MAX_TMCUARTS, TMCUART_MAX_DATA};
use crate::hal::{time_is_after_or_eq, time_is_before, McuHardware};
use crate::periph::{
    AnalogIn, ButtonsGroup, DigitalOut, Endstop, Lis2dw, McuThermalGuard, PulseCounter, SpiDev,
    Trsync, MAX_ANALOG_INS, MAX_BUTTONS_GROUPS, MAX_COUNTERS, MAX_DIGITAL_OUTS, MAX_ENDSTOPS,
    MAX_LIS2DWS, MAX_SPIS, MAX_TRSYNCS,
};
use crate::proto::{
    check_frame, cmd, encode_frame, resp, vlq_decode_bytes, vlq_decode_i16, vlq_decode_i32,
    vlq_decode_u16, vlq_decode_u32, vlq_decode_u8, FrameCheck, MsgBuilder, ShutdownReason,
    MESSAGE_HEADER_SIZE, MESSAGE_MAX, MESSAGE_TRAILER_SIZE,
};
use crate::prtouch::{
    PrtouchApax, PrtouchApaxPacket, PrtouchPres, PrtouchPresPacket, PrtouchStep, PRTOUCH_BUF_LEN,
    PRTOUCH_MAX_CH,
};
use crate::stepper::{MovePool, Stepper, MAX_STEPPERS};

pub const MAX_OIDS: usize = 48;
const RX_BUF_CAP: usize = RECEIVE_WINDOW + MESSAGE_MAX;
/// Periodic `stats` interval (`5.0 s` at `120 MHz`, matching Klipper `sched_stats`).
const STATS_PERIOD_TICKS: u32 = CLOCK_FREQ_HZ * 5;
/// Idle timer heartbeat ceiling (`20 ms` = `50 Hz` at `120 MHz`, strictly below Klipper's `25 ms` `rto`
/// so `DMA0_CH5` RX is always polled before any retransmit timeout while keeping `WFI` ~99.99%).
const IDLE_HEARTBEAT_TICKS: u32 = CLOCK_FREQ_HZ / 50;

/// Zero-sized compile-time placeholder for peripherals dead-stripped on a specific MCU board.
#[derive(Clone, Copy)]
pub struct Disabled;

/// Compile-time optional singleton peripheral slot (`T` when enabled, 0-byte `Disabled` when stripped).
pub trait OptionalSlot<T> {
    fn reset_slot(&mut self);
    fn as_ref(&self) -> Option<&T>;
    fn as_mut(&mut self) -> Option<&mut T>;
}

impl<T> OptionalSlot<T> for Disabled {
    #[inline(always)]
    fn reset_slot(&mut self) {}
    #[inline(always)]
    fn as_ref(&self) -> Option<&T> {
        None
    }
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut T> {
        None
    }
}

impl OptionalSlot<ZAlign> for ZAlign {
    #[inline(always)]
    fn reset_slot(&mut self) {
        *self = ZAlign::new();
    }
    #[inline(always)]
    fn as_ref(&self) -> Option<&ZAlign> {
        Some(self)
    }
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut ZAlign> {
        Some(self)
    }
}

impl OptionalSlot<FanCheck> for FanCheck {
    #[inline(always)]
    fn reset_slot(&mut self) {
        *self = FanCheck::new();
    }
    #[inline(always)]
    fn as_ref(&self) -> Option<&FanCheck> {
        Some(self)
    }
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut FanCheck> {
        Some(self)
    }
}

impl OptionalSlot<TransparentBridge> for TransparentBridge {
    #[inline(always)]
    fn reset_slot(&mut self) {
        *self = TransparentBridge::new();
    }
    #[inline(always)]
    fn as_ref(&self) -> Option<&TransparentBridge> {
        Some(self)
    }
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut TransparentBridge> {
        Some(self)
    }
}

impl OptionalSlot<PrtouchStep> for PrtouchStep {
    #[inline(always)]
    fn reset_slot(&mut self) {
        *self = PrtouchStep::new();
    }
    #[inline(always)]
    fn as_ref(&self) -> Option<&PrtouchStep> {
        Some(self)
    }
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut PrtouchStep> {
        Some(self)
    }
}

impl OptionalSlot<PrtouchApax> for PrtouchApax {
    #[inline(always)]
    fn reset_slot(&mut self) {
        *self = PrtouchApax::new();
    }
    #[inline(always)]
    fn as_ref(&self) -> Option<&PrtouchApax> {
        Some(self)
    }
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut PrtouchApax> {
        Some(self)
    }
}

/// Compile-time abstraction over `PrtouchPres<CH>` (1-ch on `noz0`, 2-ch on tests, 0-byte `Disabled` on `mcu0`).
pub trait PrtouchPresOps {
    fn is_supported(&self) -> bool;
    fn reset_slot(&mut self);
    fn shutdown_slot<H: McuHardware>(&mut self, hw: &mut H);
    fn can_sleep<H: McuHardware>(&self, hw: &H) -> bool;
    fn tri_chxs(&self) -> u8;
    fn config<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        idx: u8,
        swp_pin: u8,
        clk_pin: u8,
        sdo_pin: u8,
    ) -> u8;
    #[allow(clippy::too_many_arguments)]
    fn start<H: McuHardware>(
        &mut self,
        hw: &mut H,
        cfg_regs: u8,
        acq_tick: u32,
        ned_tftr: u8,
        ned_hftr: u8,
        ned_lftr: u32,
        min_hold: i32,
        max_hold: i32,
        add_hold: i32,
        lmt_dead: u32,
    );
    fn stop<H: McuHardware>(&mut self, hw: &mut H, sta_swap: u8);
    fn poll<H: McuHardware>(&mut self, hw: &mut H) -> Option<PrtouchPresPacket>;
    fn read_slice(
        &self,
        is_src: bool,
        ch_idx: usize,
        idx: usize,
        len: usize,
    ) -> (u8, [u8; 64], usize, [u8; 64], usize);
    fn is_active_slot(&self) -> bool;
    fn set_power_down_slot<H: McuHardware>(&self, hw: &mut H, sleep: bool);
    fn poll_apax<H: McuHardware>(
        &mut self,
        hw: &mut H,
        apax: &mut PrtouchApax,
        estp_signed_interval: i32,
    ) -> Option<PrtouchApaxPacket>;
}

impl PrtouchPresOps for Disabled {
    #[inline(always)]
    fn is_supported(&self) -> bool {
        false
    }
    #[inline(always)]
    fn reset_slot(&mut self) {}
    #[inline(always)]
    fn shutdown_slot<H: McuHardware>(&mut self, _hw: &mut H) {}
    #[inline(always)]
    fn can_sleep<H: McuHardware>(&self, _hw: &H) -> bool {
        true
    }
    #[inline(always)]
    fn tri_chxs(&self) -> u8 {
        0
    }
    #[inline(always)]
    fn config<H: McuHardware>(&mut self, _: &mut H, _: u8, _: u8, _: u8, _: u8, _: u8) -> u8 {
        1
    }
    #[inline(always)]
    fn start<H: McuHardware>(&mut self, _: &mut H, _: u8, _: u32, _: u8, _: u8, _: u32, _: i32, _: i32, _: i32, _: u32) {}
    #[inline(always)]
    fn stop<H: McuHardware>(&mut self, _: &mut H, _: u8) {}
    #[inline(always)]
    fn poll<H: McuHardware>(&mut self, _: &mut H) -> Option<PrtouchPresPacket> {
        None
    }
    #[inline(always)]
    fn read_slice(&self, _: bool, _: usize, _: usize, _: usize) -> (u8, [u8; 64], usize, [u8; 64], usize) {
        (0, [0; 64], 0, [0; 64], 0)
    }
    #[inline(always)]
    fn is_active_slot(&self) -> bool {
        false
    }
    #[inline(always)]
    fn set_power_down_slot<H: McuHardware>(&self, _: &mut H, _: bool) {}
    #[inline(always)]
    fn poll_apax<H: McuHardware>(&mut self, _: &mut H, _: &mut PrtouchApax, _: i32) -> Option<PrtouchApaxPacket> {
        None
    }
}

impl<const CH: usize> PrtouchPresOps for PrtouchPres<CH> {
    #[inline(always)]
    fn is_supported(&self) -> bool {
        true
    }
    #[inline(always)]
    fn reset_slot(&mut self) {
        *self = PrtouchPres::new();
    }
    #[inline(always)]
    fn shutdown_slot<H: McuHardware>(&mut self, hw: &mut H) {
        if self.exti_armed && self.num_channels > 0 {
            hw.exti_disarm_prtouch(self.channels[0].sdo_pin);
            self.exti_armed = false;
        }
        self.acq_tick = 0;
        self.set_cs1237_power_down(hw, true);
    }
    #[inline(always)]
    fn can_sleep<H: McuHardware>(&self, hw: &H) -> bool {
        PrtouchPres::can_sleep(self, hw)
    }
    #[inline(always)]
    fn tri_chxs(&self) -> u8 {
        self.tri_chxs
    }
    #[inline(always)]
    fn config<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        idx: u8,
        swp_pin: u8,
        clk_pin: u8,
        sdo_pin: u8,
    ) -> u8 {
        PrtouchPres::config(self, hw, oid, idx, swp_pin, clk_pin, sdo_pin)
    }
    #[inline(always)]
    fn start<H: McuHardware>(
        &mut self,
        hw: &mut H,
        cfg_regs: u8,
        acq_tick: u32,
        ned_tftr: u8,
        ned_hftr: u8,
        ned_lftr: u32,
        min_hold: i32,
        max_hold: i32,
        add_hold: i32,
        lmt_dead: u32,
    ) {
        PrtouchPres::start(
            self, hw, cfg_regs, acq_tick, ned_tftr, ned_hftr, ned_lftr, min_hold, max_hold,
            add_hold, lmt_dead,
        );
    }
    #[inline(always)]
    fn stop<H: McuHardware>(&mut self, hw: &mut H, sta_swap: u8) {
        PrtouchPres::stop(self, hw, sta_swap);
    }
    #[inline(always)]
    fn poll<H: McuHardware>(&mut self, hw: &mut H) -> Option<PrtouchPresPacket> {
        PrtouchPres::poll(self, hw)
    }
    #[inline(always)]
    fn read_slice(
        &self,
        is_src: bool,
        ch_idx: usize,
        idx: usize,
        len: usize,
    ) -> (u8, [u8; 64], usize, [u8; 64], usize) {
        PrtouchPres::read_slice(self, is_src, ch_idx, idx, len)
    }
    #[inline(always)]
    fn is_active_slot(&self) -> bool {
        PrtouchPres::is_active(self)
    }
    #[inline(always)]
    fn set_power_down_slot<H: McuHardware>(&self, hw: &mut H, sleep: bool) {
        PrtouchPres::set_cs1237_power_down(self, hw, sleep);
    }
    #[inline(always)]
    fn poll_apax<H: McuHardware>(
        &mut self,
        hw: &mut H,
        apax: &mut PrtouchApax,
        estp_signed_interval: i32,
    ) -> Option<PrtouchApaxPacket> {
        apax.poll(hw, self, estp_signed_interval)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OidKind {
    Empty,
    Stepper,
    DigitalOut,
    AnalogIn,
    Endstop,
    Trsync,
    Spi,
    Lis2dw,
    Counter,
    Buttons,
    TmcUart,
    ZAlign,
    FanCheck,
    Transparent,
    PrtouchPres,
    PrtouchStep,
    PrtouchApax,
}

#[derive(Debug, Clone, Copy)]
pub struct OidEntry {
    kind: OidKind,
    idx: u8,
}

impl OidEntry {
    pub const fn empty() -> Self {
        Self {
            kind: OidKind::Empty,
            idx: 0,
        }
    }
}

/// Compile-time board specialization sizing peripheral arrays and dead-stripping opposite-board code/data.
pub trait BoardSpec {
    const FIXED_PROFILE: Option<BoardProfile>;
    type Oids: AsRef<[OidEntry]> + AsMut<[OidEntry]>;
    const OIDS_INIT: Self::Oids;
    type Steppers: AsRef<[Stepper]> + AsMut<[Stepper]>;
    const STEPPERS_INIT: Self::Steppers;
    type DigitalOuts: AsRef<[DigitalOut]> + AsMut<[DigitalOut]>;
    const DIGITAL_OUTS_INIT: Self::DigitalOuts;
    type AnalogIns: AsRef<[AnalogIn]> + AsMut<[AnalogIn]>;
    const ANALOG_INS_INIT: Self::AnalogIns;
    type Endstops: AsRef<[Endstop]> + AsMut<[Endstop]>;
    const ENDSTOPS_INIT: Self::Endstops;
    type Trsyncs: AsRef<[Trsync]> + AsMut<[Trsync]>;
    const TRSYNCS_INIT: Self::Trsyncs;
    type Spis: AsRef<[SpiDev]> + AsMut<[SpiDev]>;
    const SPIS_INIT: Self::Spis;
    type Lis2dws: AsRef<[Lis2dw]> + AsMut<[Lis2dw]>;
    const LIS2DWS_INIT: Self::Lis2dws;
    type Counters: AsRef<[PulseCounter]> + AsMut<[PulseCounter]>;
    const COUNTERS_INIT: Self::Counters;
    type Buttons: AsRef<[ButtonsGroup]> + AsMut<[ButtonsGroup]>;
    const BUTTONS_INIT: Self::Buttons;
    type TmcUarts: AsRef<[TmcUart]> + AsMut<[TmcUart]>;
    const TMCUARTS_INIT: Self::TmcUarts;
    type ZAlignSlot: OptionalSlot<ZAlign>;
    const Z_ALIGN_INIT: Self::ZAlignSlot;
    type FanCheckSlot: OptionalSlot<FanCheck>;
    const FANCHECK_INIT: Self::FanCheckSlot;
    type TransparentSlot: OptionalSlot<TransparentBridge>;
    const TRANSPARENT_INIT: Self::TransparentSlot;
    type PrtouchPresSlot: PrtouchPresOps;
    const PRTOUCH_PRES_INIT: Self::PrtouchPresSlot;
    type PrtouchStepSlot: OptionalSlot<PrtouchStep>;
    const PRTOUCH_STEP_INIT: Self::PrtouchStepSlot;
    type PrtouchApaxSlot: OptionalSlot<PrtouchApax>;
    const PRTOUCH_APAX_INIT: Self::PrtouchApaxSlot;
}

/// Full unstripped board spec (default for host unit tests & multi-MCU SIL harnesses).
pub struct FullBoardSpec;

impl BoardSpec for FullBoardSpec {
    const FIXED_PROFILE: Option<BoardProfile> = None;
    type Oids = [OidEntry; MAX_OIDS];
    const OIDS_INIT: Self::Oids = [OidEntry::empty(); MAX_OIDS];
    type Steppers = [Stepper; MAX_STEPPERS];
    const STEPPERS_INIT: Self::Steppers = [Stepper::empty(); MAX_STEPPERS];
    type DigitalOuts = [DigitalOut; MAX_DIGITAL_OUTS];
    const DIGITAL_OUTS_INIT: Self::DigitalOuts = [DigitalOut::empty(); MAX_DIGITAL_OUTS];
    type AnalogIns = [AnalogIn; MAX_ANALOG_INS];
    const ANALOG_INS_INIT: Self::AnalogIns = [AnalogIn::empty(); MAX_ANALOG_INS];
    type Endstops = [Endstop; MAX_ENDSTOPS];
    const ENDSTOPS_INIT: Self::Endstops = [Endstop::empty(); MAX_ENDSTOPS];
    type Trsyncs = [Trsync; MAX_TRSYNCS];
    const TRSYNCS_INIT: Self::Trsyncs = [Trsync::empty(); MAX_TRSYNCS];
    type Spis = [SpiDev; MAX_SPIS];
    const SPIS_INIT: Self::Spis = [SpiDev::empty(); MAX_SPIS];
    type Lis2dws = [Lis2dw; MAX_LIS2DWS];
    const LIS2DWS_INIT: Self::Lis2dws = [Lis2dw::empty(); MAX_LIS2DWS];
    type Counters = [PulseCounter; MAX_COUNTERS];
    const COUNTERS_INIT: Self::Counters = [PulseCounter::empty(); MAX_COUNTERS];
    type Buttons = [ButtonsGroup; MAX_BUTTONS_GROUPS];
    const BUTTONS_INIT: Self::Buttons = [ButtonsGroup::empty(); MAX_BUTTONS_GROUPS];
    type TmcUarts = [TmcUart; MAX_TMCUARTS];
    const TMCUARTS_INIT: Self::TmcUarts = [TmcUart::empty(); MAX_TMCUARTS];
    type ZAlignSlot = ZAlign;
    const Z_ALIGN_INIT: Self::ZAlignSlot = ZAlign::new();
    type FanCheckSlot = FanCheck;
    const FANCHECK_INIT: Self::FanCheckSlot = FanCheck::new();
    type TransparentSlot = TransparentBridge;
    const TRANSPARENT_INIT: Self::TransparentSlot = TransparentBridge::new();
    type PrtouchPresSlot = PrtouchPres<PRTOUCH_MAX_CH>;
    const PRTOUCH_PRES_INIT: Self::PrtouchPresSlot = PrtouchPres::new();
    type PrtouchStepSlot = PrtouchStep;
    const PRTOUCH_STEP_INIT: Self::PrtouchStepSlot = PrtouchStep::new();
    type PrtouchApaxSlot = PrtouchApax;
    const PRTOUCH_APAX_INIT: Self::PrtouchApaxSlot = PrtouchApax::new();
}

/// Specialized compile-time board spec for mainboard `mcu0` (`GD32F303RET6`):
/// dead-strips `NOZZLE_IDENTIFY_ZLIB`, `TransparentBridge`, `PrtouchPres`, `PrtouchApax`, and `Spi`/`Lis2dw`.
pub struct MainBoardSpec;

impl BoardSpec for MainBoardSpec {
    const FIXED_PROFILE: Option<BoardProfile> = Some(BoardProfile::MainGd32f303xe);
    type Oids = [OidEntry; 48];
    const OIDS_INIT: Self::Oids = [OidEntry::empty(); 48];
    type Steppers = [Stepper; 6];
    const STEPPERS_INIT: Self::Steppers = [Stepper::empty(); 6];
    type DigitalOuts = [DigitalOut; 20];
    const DIGITAL_OUTS_INIT: Self::DigitalOuts = [DigitalOut::empty(); 20];
    type AnalogIns = [AnalogIn; 6];
    const ANALOG_INS_INIT: Self::AnalogIns = [AnalogIn::empty(); 6];
    type Endstops = [Endstop; 6];
    const ENDSTOPS_INIT: Self::Endstops = [Endstop::empty(); 6];
    type Trsyncs = [Trsync; 4];
    const TRSYNCS_INIT: Self::Trsyncs = [Trsync::empty(); 4];
    type Spis = [SpiDev; 0];
    const SPIS_INIT: Self::Spis = [];
    type Lis2dws = [Lis2dw; 0];
    const LIS2DWS_INIT: Self::Lis2dws = [];
    type Counters = [PulseCounter; 4];
    const COUNTERS_INIT: Self::Counters = [PulseCounter::empty(); 4];
    type Buttons = [ButtonsGroup; 4];
    const BUTTONS_INIT: Self::Buttons = [ButtonsGroup::empty(); 4];
    type TmcUarts = [TmcUart; 2];
    const TMCUARTS_INIT: Self::TmcUarts = [TmcUart::empty(); 2];
    type ZAlignSlot = ZAlign;
    const Z_ALIGN_INIT: Self::ZAlignSlot = ZAlign::new();
    type FanCheckSlot = FanCheck;
    const FANCHECK_INIT: Self::FanCheckSlot = FanCheck::new();
    type TransparentSlot = Disabled;
    const TRANSPARENT_INIT: Self::TransparentSlot = Disabled;
    type PrtouchPresSlot = Disabled;
    const PRTOUCH_PRES_INIT: Self::PrtouchPresSlot = Disabled;
    type PrtouchStepSlot = PrtouchStep;
    const PRTOUCH_STEP_INIT: Self::PrtouchStepSlot = PrtouchStep::new();
    type PrtouchApaxSlot = Disabled;
    const PRTOUCH_APAX_INIT: Self::PrtouchApaxSlot = Disabled;
}

/// Specialized compile-time board spec for toolhead `noz0` (`GD32F303CBT6`, `32 KiB` SRAM):
/// dead-strips `MAIN_IDENTIFY_ZLIB`, `ZAlign`, `FanCheck`, `PrtouchStep`, `TmcUart`, shrinks pools
/// and uses 1-channel `PrtouchPres<1>` — reclaiming > 4.5 KiB SRAM for extra extruder move slots!
pub struct NozzleBoardSpec;

impl BoardSpec for NozzleBoardSpec {
    const FIXED_PROFILE: Option<BoardProfile> = Some(BoardProfile::NozzleGd32f303xb);
    type Oids = [OidEntry; 32];
    const OIDS_INIT: Self::Oids = [OidEntry::empty(); 32];
    type Steppers = [Stepper; 2];
    const STEPPERS_INIT: Self::Steppers = [Stepper::empty(); 2];
    type DigitalOuts = [DigitalOut; 12];
    const DIGITAL_OUTS_INIT: Self::DigitalOuts = [DigitalOut::empty(); 12];
    type AnalogIns = [AnalogIn; 4];
    const ANALOG_INS_INIT: Self::AnalogIns = [AnalogIn::empty(); 4];
    type Endstops = [Endstop; 4];
    const ENDSTOPS_INIT: Self::Endstops = [Endstop::empty(); 4];
    type Trsyncs = [Trsync; 2];
    const TRSYNCS_INIT: Self::Trsyncs = [Trsync::empty(); 2];
    type Spis = [SpiDev; 2];
    const SPIS_INIT: Self::Spis = [SpiDev::empty(); 2];
    type Lis2dws = [Lis2dw; 1];
    const LIS2DWS_INIT: Self::Lis2dws = [Lis2dw::empty(); 1];
    type Counters = [PulseCounter; 4];
    const COUNTERS_INIT: Self::Counters = [PulseCounter::empty(); 4];
    type Buttons = [ButtonsGroup; 2];
    const BUTTONS_INIT: Self::Buttons = [ButtonsGroup::empty(); 2];
    type TmcUarts = [TmcUart; 0];
    const TMCUARTS_INIT: Self::TmcUarts = [];
    type ZAlignSlot = Disabled;
    const Z_ALIGN_INIT: Self::ZAlignSlot = Disabled;
    type FanCheckSlot = Disabled;
    const FANCHECK_INIT: Self::FanCheckSlot = Disabled;
    type TransparentSlot = TransparentBridge;
    const TRANSPARENT_INIT: Self::TransparentSlot = TransparentBridge::new();
    type PrtouchPresSlot = PrtouchPres<1>;
    const PRTOUCH_PRES_INIT: Self::PrtouchPresSlot = PrtouchPres::new();
    type PrtouchStepSlot = Disabled;
    const PRTOUCH_STEP_INIT: Self::PrtouchStepSlot = Disabled;
    type PrtouchApaxSlot = PrtouchApax;
    const PRTOUCH_APAX_INIT: Self::PrtouchApaxSlot = PrtouchApax::new();
}

/// Complete `#![no_std]` Klipper MCU state machine parameterized over hardware HAL, move-pool size,
/// and compile-time [`BoardSpec`] specialization.
pub struct McuEngine<H: McuHardware, const MOVE_CAP: usize, S: BoardSpec = FullBoardSpec> {
    pub hw: H,
    pub profile: BoardProfile,

    // Serial RX & protocol state (cursor pair avoids per-frame `memmove`!)
    rx_buf: [u8; RX_BUF_CAP],
    rx_head: usize,
    rx_tail: usize,
    need_sync: bool,
    receive_seq: u8,
    baud_locked: bool,
    last_rx_frame_tick: u32,
    last_baud_cycle_tick: u32,

    // Configuration & shutdown state
    is_config: bool,
    config_crc: u32,
    is_shutdown: bool,
    shutdown_reason: u16,
    oids_allocated: usize,
    oids: S::Oids,

    // Uptime, timer-arming cache & stats tracking
    uptime_high: u32,
    last_clock: u32,
    next_stats_tick: u32,
    next_slow_waketime: u32,
    armed_waketime: u32,
    timer_armed: bool,
    last_stepper_diag: [u32; 4],
    stats_count: u32,
    stats_sum: u32,
    stats_sumsq: u32,

    // Typed peripheral pools (compact, zero-alloc, specialized per MCU target)
    pub move_pool: MovePool<MOVE_CAP>,
    pub steppers: S::Steppers,
    stepper_used: usize,
    pub digital_outs: S::DigitalOuts,
    digital_out_used: usize,
    pub analog_ins: S::AnalogIns,
    analog_in_used: usize,
    pub endstops: S::Endstops,
    endstop_used: usize,
    pub trsyncs: S::Trsyncs,
    trsync_used: usize,
    pub spis: S::Spis,
    spi_used: usize,
    pub lis2dws: S::Lis2dws,
    lis2dw_used: usize,
    pub counters: S::Counters,
    counter_used: usize,
    pub buttons: S::Buttons,
    buttons_used: usize,
    pub tmcuarts: S::TmcUarts,
    tmcuart_used: usize,

    // Creality singleton extensions (0-byte ZST on boards that don't use them!)
    pub z_align: S::ZAlignSlot,
    pub fancheck: S::FanCheckSlot,
    pub transparent: S::TransparentSlot,
    pub prtouch_pres: S::PrtouchPresSlot,
    pub prtouch_step: S::PrtouchStepSlot,
    pub prtouch_apax: S::PrtouchApaxSlot,
    pub thermal_guard: McuThermalGuard,
}

impl<H: McuHardware, const MOVE_CAP: usize, S: BoardSpec> McuEngine<H, MOVE_CAP, S> {
    pub const fn new_const(hw: H, profile: BoardProfile) -> Self {
        Self {
            hw,
            profile,
            rx_buf: [0u8; RX_BUF_CAP],
            rx_head: 0,
            rx_tail: 0,
            need_sync: false,
            receive_seq: 0,
            baud_locked: false,
            last_rx_frame_tick: 0,
            last_baud_cycle_tick: 0,
            is_config: false,
            config_crc: 0,
            is_shutdown: false,
            shutdown_reason: 0,
            oids_allocated: 0,
            oids: S::OIDS_INIT,
            uptime_high: 0,
            last_clock: 0,
            next_stats_tick: 0,
            next_slow_waketime: 0,
            armed_waketime: 0,
            timer_armed: false,
            last_stepper_diag: [0; 4],
            stats_count: 0,
            stats_sum: 0,
            stats_sumsq: 0,
            move_pool: MovePool::new(),
            steppers: S::STEPPERS_INIT,
            stepper_used: 0,
            digital_outs: S::DIGITAL_OUTS_INIT,
            digital_out_used: 0,
            analog_ins: S::ANALOG_INS_INIT,
            analog_in_used: 0,
            endstops: S::ENDSTOPS_INIT,
            endstop_used: 0,
            trsyncs: S::TRSYNCS_INIT,
            trsync_used: 0,
            spis: S::SPIS_INIT,
            spi_used: 0,
            lis2dws: S::LIS2DWS_INIT,
            lis2dw_used: 0,
            counters: S::COUNTERS_INIT,
            counter_used: 0,
            buttons: S::BUTTONS_INIT,
            buttons_used: 0,
            tmcuarts: S::TMCUARTS_INIT,
            tmcuart_used: 0,
            z_align: S::Z_ALIGN_INIT,
            fancheck: S::FANCHECK_INIT,
            transparent: S::TRANSPARENT_INIT,
            prtouch_pres: S::PRTOUCH_PRES_INIT,
            prtouch_step: S::PRTOUCH_STEP_INIT,
            prtouch_apax: S::PRTOUCH_APAX_INIT,
            thermal_guard: McuThermalGuard::new(),
        }
    }

    /// Construct a 100% zero-initialized `McuEngine` so bare-metal statics live purely in `.bss`
    /// (`0 B` of Flash `.data`). Pair with [`boot_init_board`] before enabling interrupts.
    pub const fn new_zeroed(hw: H) -> Self {
        Self::new_const(hw, BoardProfile::MainGd32f303xe)
    }

    #[inline(always)]
    pub const fn active_profile(&self) -> BoardProfile {
        match S::FIXED_PROFILE {
            Some(p) => p,
            None => self.profile,
        }
    }

    #[inline(always)]
    fn arm_hardware_timer(&mut self, waketime: u32) {
        self.armed_waketime = waketime;
        self.timer_armed = true;
        self.hw.set_next_timer(waketime);
    }

    /// Select the board profile and run [`boot_init`].
    pub fn boot_init_board(&mut self, profile: BoardProfile) {
        self.profile = profile;
        self.boot_init();
    }

    /// Apply `INITIAL_PINS`, initialize scheduler clock state, and emit Klipper's `starting` frame.
    pub fn boot_init(&mut self) {
        for p in self.active_profile().initial_pins() {
            self.hw.gpio_config_output(p.pin, p.high);
        }
        let now = self.hw.clock_ticks();
        self.last_clock = now;
        self.last_rx_frame_tick = now;
        self.last_baud_cycle_tick = now;
        self.next_stats_tick = now.wrapping_add(STATS_PERIOD_TICKS);
        let msg = MsgBuilder::new(resp::STARTING);
        self.send_msg(&msg);
        self.rearm_hardware_timer();
    }

    #[inline]
    pub fn is_shutdown(&self) -> bool {
        self.is_shutdown
    }

    #[inline]
    pub fn shutdown_reason(&self) -> u16 {
        self.shutdown_reason
    }

    /// Force fail-safe shutdown: cut heaters/enables, revert all `DigitalOut`s to `default_value`,
    /// stop all steppers & active timers, and notify the host with `shutdown(clock, reason)`.
    #[cold]
    #[inline(never)]
    pub fn trigger_shutdown(&mut self, reason: ShutdownReason) {
        let pm = self.hw.disable_irqs();
        let was_shutdown = self.is_shutdown;
        if !was_shutdown {
            self.is_shutdown = true;
            self.shutdown_reason = reason as u16;
        }
        for s in &mut self.steppers.as_mut()[..self.stepper_used] {
            s.stop_on_trigger(&mut self.hw, &mut self.move_pool);
        }
        for d in &mut self.digital_outs.as_mut()[..self.digital_out_used] {
            d.apply_shutdown(&mut self.hw);
        }
        for a in &mut self.analog_ins.as_mut()[..self.analog_in_used] {
            a.timer_active = false;
        }
        for e in &mut self.endstops.as_mut()[..self.endstop_used] {
            e.homing = false;
            e.timer_active = false;
        }
        for t in &mut self.trsyncs.as_mut()[..self.trsync_used] {
            t.can_trigger = false;
            t.report_active = false;
            t.expire_active = false;
        }
        for l in &mut self.lis2dws.as_mut()[..self.lis2dw_used] {
            l.timer_active = false;
            l.pending_poll = false;
        }
        for c in &mut self.counters.as_mut()[..self.counter_used] {
            c.timer_active = false;
        }
        for b in &mut self.buttons.as_mut()[..self.buttons_used] {
            b.timer_active = false;
        }
        if let Some(za) = self.z_align.as_mut() {
            za.force_stop(&mut self.hw);
        }
        if let Some(fc) = self.fancheck.as_mut() {
            fc.running = false;
            fc.timer_active = false;
        }
        if let Some(tr) = self.transparent.as_mut() {
            tr.timer_active = false;
            self.hw.aux_uart_stop();
        }
        self.prtouch_pres.shutdown_slot(&mut self.hw);
        if let Some(ps) = self.prtouch_step.as_mut() {
            ps.acq_tick = 0;
            ps.timer_active = false;
            ps.exti_armed = false;
        }
        if let Some(pa) = self.prtouch_apax.as_mut() {
            pa.acq_tick = 0;
        }
        self.hw.exti_reset_all();
        self.hw.hw_pwm_reset_all();
        // Unconditionally enforce board fault-safe pins (heaters OFF, enables HIGH).
        for p in self.active_profile().fault_safe_pins() {
            self.hw.gpio_config_output(p.pin, p.high);
        }
        let clock = self.hw.clock_ticks();
        // Relax hardware timer back to 100 ms heartbeat so shutdown never starves `poll_background`.
        self.arm_hardware_timer(clock.wrapping_add(IDLE_HEARTBEAT_TICKS));
        self.hw.restore_irqs(pm);

        if !was_shutdown {
            let mut msg = MsgBuilder::new(resp::SHUTDOWN);
            msg.push_u32(clock);
            msg.push_u16(reason as u16);
            self.send_msg(&msg);
        }
    }

    fn send_is_shutdown(&mut self) {
        let mut msg = MsgBuilder::new(resp::IS_SHUTDOWN);
        msg.push_u16(self.shutdown_reason);
        self.send_msg(&msg);
    }

    fn send_msg(&mut self, msg: &MsgBuilder) {
        if let Some(payload) = msg.as_payload() {
            let mut frame = [0u8; MESSAGE_MAX];
            if let Some(n) = encode_frame(self.receive_seq, payload, &mut frame) {
                let _ = self.hw.serial_tx_push(&frame[..n]);
            }
        }
    }

    fn send_ack(&mut self) {
        let mut frame = [0u8; MESSAGE_MAX];
        if let Some(n) = encode_frame(self.receive_seq, &[], &mut frame) {
            let _ = self.hw.serial_tx_push(&frame[..n]);
        }
    }

    fn reset_config(&mut self) {
        self.is_config = false;
        self.config_crc = 0;
        self.oids_allocated = 0;
        for o in self.oids.as_mut() {
            *o = OidEntry::empty();
        }
        self.move_pool.reset();
        self.stepper_used = 0;
        self.digital_out_used = 0;
        self.analog_in_used = 0;
        self.endstop_used = 0;
        self.trsync_used = 0;
        self.spi_used = 0;
        self.lis2dw_used = 0;
        self.counter_used = 0;
        self.buttons_used = 0;
        self.tmcuart_used = 0;
        self.z_align.reset_slot();
        self.fancheck.reset_slot();
        self.transparent.reset_slot();
        self.prtouch_pres.reset_slot();
        self.prtouch_step.reset_slot();
        self.prtouch_apax.reset_slot();
        self.thermal_guard.reset();
        self.hw.exti_reset_all();
        self.hw.hw_pwm_reset_all();
    }

    fn assign_oid(&mut self, oid: u8, kind: OidKind, idx: u8) -> Result<(), ShutdownReason> {
        let i = oid as usize;
        let oids = self.oids.as_mut();
        if i >= self.oids_allocated || i >= oids.len() || oids[i].kind != OidKind::Empty {
            return Err(ShutdownReason::CantAssignOid);
        }
        if self.is_config {
            return Err(ShutdownReason::AlreadyFinalized);
        }
        oids[i] = OidEntry { kind, idx };
        Ok(())
    }

    fn lookup_oid(&self, oid: u8, expected: OidKind) -> Result<usize, ShutdownReason> {
        let i = oid as usize;
        let oids = self.oids.as_ref();
        if i >= self.oids_allocated || i >= oids.len() {
            return Err(ShutdownReason::InvalidOidType);
        }
        let e = oids[i];
        if e.kind != expected {
            return Err(ShutdownReason::InvalidOidType);
        }
        Ok(e.idx as usize)
    }

    /// Ultra-lean real-time stepper fast-path ISR (`TIMER1` / `SysTick` handler).
    /// Slow peripheral scans, `rearm_hardware_timer`, and `trigger_shutdown` are outlined into
    /// `#[cold] #[inline(never)] fn on_timer_slow` so LLVM keeps minimal register pressure here.
    pub fn on_timer_isr(&mut self) {
        if self.is_shutdown {
            return;
        }
        self.timer_armed = false;

        let steppers = self.steppers.as_mut();
        let n_steppers = self.stepper_used.min(steppers.len());
        let mut shutdown_err: Option<ShutdownReason> = None;

        // 1. Steppers fast path (highest real-time priority; 2-pass bounded catch-up so
        // synchronized CoreXY X+Y edges execute in one ISR without starving `main`).
        for _ in 0..2 {
            let step_now = self.hw.clock_ticks();
            let mut fired = false;
            for i in 0..n_steppers {
                let s = &mut steppers[i];
                if s.timer_active && time_is_after_or_eq(step_now, s.waketime) {
                    fired = true;
                    if let Err(reason) = s.on_timer(&mut self.hw, &mut self.move_pool) {
                        let now_err = self.hw.clock_ticks();
                        self.last_stepper_diag = [
                            (i as u32) | ((s.count & 0xFFFF) << 16),
                            s.waketime,
                            now_err,
                            s.waketime.wrapping_sub(now_err),
                        ];
                        shutdown_err = Some(reason);
                        break;
                    }
                }
            }
            if !fired || shutdown_err.is_some() {
                break;
            }
        }

        // Fast return when NO slow (non-stepper) peripheral is due yet (~99.5% of timer IRQs
        // during high-speed moves): skips scanning slow timers AND keeps prologue tiny!
        let now = self.hw.clock_ticks();
        if shutdown_err.is_none() && !time_is_after_or_eq(now, self.next_slow_waketime) {
            let mut earliest = self.next_slow_waketime;
            for s in &steppers[..n_steppers] {
                if s.timer_active && time_is_before(s.waketime, earliest) {
                    earliest = s.waketime;
                }
            }
            self.arm_hardware_timer(earliest);
            return;
        }

        self.on_timer_slow(now, shutdown_err);
    }

    #[cold]
    #[inline(never)]
    fn on_timer_slow(&mut self, now: u32, mut shutdown_err: Option<ShutdownReason>) {
        // 2. Endstops -> trsync triggers -> stop bound steppers immediately inside ISR!
        if shutdown_err.is_none() {
            let n_end = self.endstop_used.min(self.endstops.as_ref().len());
            for i in 0..n_end {
                let trig = {
                    let e = &mut self.endstops.as_mut()[i];
                    if e.timer_active && time_is_after_or_eq(now, e.waketime) {
                        e.on_timer(&mut self.hw)
                    } else {
                        None
                    }
                };
                if let Some((tr_oid, reason)) = trig {
                    self.do_trsync_trigger(tr_oid, reason, now);
                }
            }
        }

        // 3. Trsync report & timeout timers.
        if shutdown_err.is_none() {
            let n_tr = self.trsync_used.min(self.trsyncs.as_ref().len());
            for i in 0..n_tr {
                let exp = {
                    let t = &mut self.trsyncs.as_mut()[i];
                    if t.expire_active && time_is_after_or_eq(now, t.expire_waketime) {
                        Some((t.oid, t.expire_reason))
                    } else {
                        if t.report_active && time_is_after_or_eq(now, t.report_waketime) {
                            t.report_waketime = t.report_waketime.wrapping_add(t.report_ticks);
                            t.last_report_clock = now;
                            t.pending_report = true;
                        }
                        None
                    }
                };
                if let Some((oid, reason)) = exp {
                    self.do_trsync_trigger(oid, reason, now);
                }
            }
        }

        // 4. Software PWM / DigitalOut timers.
        if shutdown_err.is_none() {
            let n_do = self.digital_out_used.min(self.digital_outs.as_ref().len());
            for d in &mut self.digital_outs.as_mut()[..n_do] {
                if d.timer_active && time_is_after_or_eq(now, d.waketime) {
                    if let Err(reason) = d.on_timer(&mut self.hw) {
                        shutdown_err = Some(reason);
                        break;
                    }
                }
            }
        }

        // 5. AnalogIn ADC sampling timers (hard shutdown on sustained out-of-range!).
        if shutdown_err.is_none() {
            let n_adc = self.analog_in_used.min(self.analog_ins.as_ref().len());
            for a in &mut self.analog_ins.as_mut()[..n_adc] {
                if a.timer_active && time_is_after_or_eq(now, a.waketime) {
                    if let Err(reason) = a.on_timer(&mut self.hw) {
                        shutdown_err = Some(reason);
                        break;
                    }
                }
            }
        }

        // 6. LIS2DW, Counter, Buttons, Z-Align, FanCheck, Transparent, PrtouchStep timers.
        if shutdown_err.is_none() {
            let n_lis = self.lis2dw_used.min(self.lis2dws.as_ref().len());
            for l in &mut self.lis2dws.as_mut()[..n_lis] {
                if l.timer_active && time_is_after_or_eq(now, l.waketime) {
                    l.on_timer();
                }
            }
            let n_cnt = self.counter_used.min(self.counters.as_ref().len());
            for c in &mut self.counters.as_mut()[..n_cnt] {
                if c.timer_active && time_is_after_or_eq(now, c.waketime) {
                    c.on_timer(&mut self.hw);
                }
            }
            let n_btn = self.buttons_used.min(self.buttons.as_ref().len());
            for b in &mut self.buttons.as_mut()[..n_btn] {
                if b.timer_active && time_is_after_or_eq(now, b.waketime) {
                    b.on_timer(&mut self.hw);
                }
            }
            if let Some(za) = self.z_align.as_mut() {
                if za.timer_active && time_is_after_or_eq(now, za.waketime) {
                    za.on_timer();
                }
            }
            if let Some(fc) = self.fancheck.as_mut() {
                if fc.timer_active && time_is_after_or_eq(now, fc.waketime) {
                    fc.on_timer();
                }
            }
            if let Some(tr) = self.transparent.as_mut() {
                if tr.timer_active && time_is_after_or_eq(now, tr.waketime) {
                    tr.on_timer(&mut self.hw);
                }
            }
            if let Some(ps) = self.prtouch_step.as_mut() {
                if ps.timer_active && time_is_after_or_eq(now, ps.waketime) {
                    ps.on_timer();
                }
            }
        }

        if let Some(reason) = shutdown_err {
            self.trigger_shutdown(reason);
        } else {
            self.rearm_hardware_timer();
        }
    }

    fn do_trsync_trigger(&mut self, trsync_oid: u8, reason: u8, now: u32) {
        if let Ok(tr_idx) = self.lookup_oid(trsync_oid, OidKind::Trsync) {
            if self.trsyncs.as_mut()[tr_idx].trigger(now, reason) {
                let n_st = self.stepper_used.min(self.steppers.as_ref().len());
                for s in &mut self.steppers.as_mut()[..n_st] {
                    if s.trsync_oid == Some(trsync_oid) {
                        s.stop_on_trigger(&mut self.hw, &mut self.move_pool);
                    }
                }
            }
        }
    }

    /// Scan all active timers, cache `next_slow_waketime` for the stepper fast path,
    /// and arm the hardware timer (`TIMER1` / `SysTick`) for the earliest upcoming `waketime`.
    #[inline(never)]
    pub fn rearm_hardware_timer(&mut self) {
        let now = self.hw.clock_ticks();
        let mut slow_earliest = now.wrapping_add(IDLE_HEARTBEAT_TICKS); // 100 ms heartbeat ceiling
        let mut consider_slow = |active: bool, wt: u32| {
            if active && time_is_before(wt, slow_earliest) {
                slow_earliest = wt;
            }
        };
        let n_do = self.digital_out_used.min(self.digital_outs.as_ref().len());
        for d in &self.digital_outs.as_ref()[..n_do] {
            consider_slow(d.timer_active, d.waketime);
        }
        let n_adc = self.analog_in_used.min(self.analog_ins.as_ref().len());
        for a in &self.analog_ins.as_ref()[..n_adc] {
            consider_slow(a.timer_active, a.waketime);
        }
        let n_end = self.endstop_used.min(self.endstops.as_ref().len());
        for e in &self.endstops.as_ref()[..n_end] {
            consider_slow(e.timer_active, e.waketime);
        }
        let n_tr = self.trsync_used.min(self.trsyncs.as_ref().len());
        for t in &self.trsyncs.as_ref()[..n_tr] {
            consider_slow(t.report_active, t.report_waketime);
            consider_slow(t.expire_active, t.expire_waketime);
        }
        let n_lis = self.lis2dw_used.min(self.lis2dws.as_ref().len());
        for l in &self.lis2dws.as_ref()[..n_lis] {
            consider_slow(l.timer_active, l.waketime);
        }
        let n_cnt = self.counter_used.min(self.counters.as_ref().len());
        for c in &self.counters.as_ref()[..n_cnt] {
            consider_slow(c.timer_active, c.waketime);
        }
        let n_btn = self.buttons_used.min(self.buttons.as_ref().len());
        for b in &self.buttons.as_ref()[..n_btn] {
            consider_slow(b.timer_active, b.waketime);
        }
        if let Some(za) = self.z_align.as_ref() {
            consider_slow(za.timer_active, za.waketime);
        }
        if let Some(fc) = self.fancheck.as_ref() {
            consider_slow(fc.timer_active, fc.waketime);
        }
        if let Some(tr) = self.transparent.as_ref() {
            consider_slow(tr.timer_active, tr.waketime);
        }
        if let Some(ps) = self.prtouch_step.as_ref() {
            consider_slow(ps.timer_active, ps.waketime);
        }

        self.next_slow_waketime = slow_earliest;

        let mut earliest = slow_earliest;
        let n_st = self.stepper_used.min(self.steppers.as_ref().len());
        for s in &self.steppers.as_ref()[..n_st] {
            if s.timer_active && time_is_before(s.waketime, earliest) {
                earliest = s.waketime;
            }
        }
        self.arm_hardware_timer(earliest);
    }

    /// Cooperative background loop (`sched_main`): feeds `IWDG`, processes host frames, and pumps
    /// deferred peripheral & Creality extension tasks.
    pub fn poll_background(&mut self) {
        self.hw.watchdog_feed();

        // Track 64-bit uptime rollover (`DWT->CYCCNT` wraps every ~35.79 s).
        let now = self.hw.clock_ticks();
        if now < self.last_clock {
            self.uptime_high = self.uptime_high.wrapping_add(1);
        }
        self.last_clock = now;

        let mut did_work = false;
        // Drain serial RX and dispatch complete Klipper frames continuously (bounded per pass so
        // periodic background tasks never starve, while keeping the DMA/IRQ RX ring near empty).
        for _ in 0..8 {
            if self.rx_tail == RX_BUF_CAP && self.rx_head > 0 {
                let rem = self.rx_tail - self.rx_head;
                self.rx_buf.copy_within(self.rx_head..self.rx_tail, 0);
                self.rx_head = 0;
                self.rx_tail = rem;
            }
            while self.rx_tail < RX_BUF_CAP {
                match self.hw.serial_rx_pop() {
                    Some(b) => {
                        self.rx_buf[self.rx_tail] = b;
                        self.rx_tail += 1;
                        did_work = true;
                    }
                    None => break,
                }
            }
            match check_frame(&mut self.need_sync, &self.rx_buf[self.rx_head..self.rx_tail]) {
                FrameCheck::NeedMore => break,
                FrameCheck::Discard(n) => {
                    self.consume_rx(n);
                    did_work = true;
                }
                FrameCheck::Valid { seq, len } => {
                    did_work = true;
                    self.baud_locked = true;
                    self.last_rx_frame_tick = now;
                    let mut payload = [0u8; MESSAGE_MAX];
                    let pay_len = len - MESSAGE_HEADER_SIZE - MESSAGE_TRAILER_SIZE;
                    let pay_start = self.rx_head + MESSAGE_HEADER_SIZE;
                    payload[..pay_len]
                        .copy_from_slice(&self.rx_buf[pay_start..pay_start + pay_len]);
                    self.consume_rx(len);

                    if seq != self.receive_seq {
                        // Out-of-sequence frame: reply with ACK carrying our expected `receive_seq`.
                        self.send_ack();
                        continue;
                    }
                    self.receive_seq = (self.receive_seq + 1) & 0x0F;
                    self.send_ack();
                    if pay_len > 0 {
                        self.dispatch_payload(&payload[..pay_len]);
                    }
                }
            }
        }

        // Auto-baud negotiation (`1,250,000` -> `625,000` -> `230,400` bps) ONLY while unconfigured (`!is_config`)
        // so high-speed `1.25M`/`625k` configs and legacy `230.4k` hosts connect seamlessly without reflashing.
        if !self.is_config && !self.is_shutdown {
            const BAUD_CYCLE_TICKS: u32 = CLOCK_FREQ_HZ / 5; // 200 ms per tier
            const BAUD_UNLOCK_IDLE_TICKS: u32 = CLOCK_FREQ_HZ * 3; // 3.0 s
            if self.baud_locked
                && now.wrapping_sub(self.last_rx_frame_tick) >= BAUD_UNLOCK_IDLE_TICKS
            {
                self.baud_locked = false;
                self.last_baud_cycle_tick = now;
            }
            if !self.baud_locked
                && now.wrapping_sub(self.last_baud_cycle_tick) >= BAUD_CYCLE_TICKS
            {
                self.last_baud_cycle_tick = now;
                self.rx_head = 0;
                self.rx_tail = 0;
                self.need_sync = false;
                self.hw.serial_cycle_baud();
            }
        }

        if self.is_shutdown {
            if !did_work {
                self.hw.cpu_idle();
            }
            return;
        }

        // Emit deferred reports from timer-driven peripherals (IRQ-safe handoffs).
        let profile = self.active_profile();
        let n_adc = self.analog_in_used.min(self.analog_ins.as_ref().len());
        for i in 0..n_adc {
            let pm = self.hw.disable_irqs();
            let (rep, pin, sample_count) = {
                let a = &mut self.analog_ins.as_mut()[i];
                (a.pending_report.take(), a.pin, a.sample_count)
            };
            self.hw.restore_irqs(pm);
            if let Some((oid, next_clock, val)) = rep {
                did_work = true;
                let mut m = MsgBuilder::new(resp::ANALOG_IN_STATE);
                m.push_u8(oid);
                m.push_u32(next_clock);
                m.push_u16(val);
                self.send_msg(&m);
                if self.is_config {
                    if let Err(reason) =
                        self.thermal_guard
                            .on_analog_report(profile, pin, val, sample_count)
                    {
                        self.trigger_shutdown(reason);
                        return;
                    }
                }
            }
        }
        if self.is_config {
            let n_do = self.digital_out_used.min(self.digital_outs.as_ref().len());
            if let Err(reason) = self.thermal_guard.poll(
                profile,
                now,
                &self.digital_outs.as_ref()[..n_do],
                &self.analog_ins.as_ref()[..n_adc],
            ) {
                self.trigger_shutdown(reason);
                return;
            }
        }
        let n_tr = self.trsync_used.min(self.trsyncs.as_ref().len());
        for i in 0..n_tr {
            let pm = self.hw.disable_irqs();
            let rep = {
                let t = &mut self.trsyncs.as_mut()[i];
                if t.pending_report {
                    t.pending_report = false;
                    Some(*t)
                } else {
                    None
                }
            };
            self.hw.restore_irqs(pm);
            if let Some(t) = rep {
                did_work = true;
                let mut m = MsgBuilder::new(resp::TRSYNC_STATE);
                m.push_u8(t.oid);
                m.push_u8(t.can_trigger as u8);
                m.push_u8(t.trigger_reason);
                m.push_u32(t.last_report_clock);
                self.send_msg(&m);
            }
        }
        let n_cnt = self.counter_used.min(self.counters.as_ref().len());
        for i in 0..n_cnt {
            let pm = self.hw.disable_irqs();
            let rep = self.counters.as_mut()[i].pending_report.take();
            self.hw.restore_irqs(pm);
            if let Some((oid, next_clock, count, count_clock)) = rep {
                did_work = true;
                let mut m = MsgBuilder::new(resp::COUNTER_STATE);
                m.push_u8(oid);
                m.push_u32(next_clock);
                m.push_u32(count);
                m.push_u32(count_clock);
                self.send_msg(&m);
            }
        }
        let n_btn = self.buttons_used.min(self.buttons.as_ref().len());
        for i in 0..n_btn {
            let mut exti_wt: Option<u32> = None;
            if self.hw.exti_take_button_dirty(i as u8) {
                let pm = self.hw.disable_irqs();
                exti_wt = self.buttons.as_mut()[i].on_exti_event(&mut self.hw);
                self.hw.restore_irqs(pm);
            }
            if exti_wt.is_some() {
                let pm = self.hw.disable_irqs();
                self.rearm_hardware_timer();
                self.hw.restore_irqs(pm);
            }
            let pm = self.hw.disable_irqs();
            let rep = {
                let b = &mut self.buttons.as_mut()[i];
                if b.pending_send {
                    b.pending_send = false;
                    let oid = b.oid;
                    let ack = b.ack_count;
                    let n = b.unacked_len;
                    let mut state_copy = [0u8; 8];
                    state_copy[..n].copy_from_slice(&b.unacked[..n]);
                    Some((oid, ack, state_copy, n))
                } else {
                    None
                }
            };
            self.hw.restore_irqs(pm);
            if let Some((oid, ack, state_copy, n)) = rep {
                did_work = true;
                let mut m = MsgBuilder::new(resp::BUTTONS_STATE);
                m.push_u8(oid);
                m.push_u8(ack);
                m.push_bytes(&state_copy[..n]);
                self.send_msg(&m);
            }
        }
        let n_lis = self.lis2dw_used.min(self.lis2dws.as_ref().len());
        for i in 0..n_lis {
            let pm = self.hw.disable_irqs();
            let need_poll = self.lis2dws.as_ref()[i].pending_poll;
            self.hw.restore_irqs(pm);
            if need_poll {
                did_work = true;
                let spi_idx = self.lis2dws.as_ref()[i].spi_idx as usize;
                let spis = self.spis.as_ref();
                if spi_idx < self.spi_used && spi_idx < spis.len() {
                    let spi = spis[spi_idx];
                    if let Some((oid, seq, pkt, n)) =
                        self.lis2dws.as_mut()[i].poll_sample(&mut self.hw, &spi)
                    {
                        let mut m = MsgBuilder::new(resp::LIS2DW_DATA);
                        m.push_u8(oid);
                        m.push_u16(seq);
                        m.push_bytes(&pkt[..n]);
                        self.send_msg(&m);
                    }
                }
            }
        }

        // Creality custom background tasks (dead-stripped on boards without each extension!).
        if self.z_align.as_ref().is_some() {
            let pm = self.hw.disable_irqs();
            let z_pending = self.z_align.as_ref().map_or(false, |z| z.pending_step_tick);
            self.hw.restore_irqs(pm);
            if z_pending {
                did_work = true;
                let report = self.z_align.as_mut().and_then(|z| z.poll(&mut self.hw));
                if let Some(report) = report {
                    match report {
                        ZAlignReport::Align {
                            oid,
                            flag,
                            delta_error1,
                        } => {
                            let mut m = MsgBuilder::new(resp::Z_ALIGN_STATUS);
                            m.push_u8(oid);
                            m.push_i32(flag);
                            m.push_i32(delta_error1);
                            self.send_msg(&m);
                        }
                        ZAlignReport::Finetuning { oid, flag, steps } => {
                            let mut m = MsgBuilder::new(resp::FINETUNING_STATUS);
                            m.push_u8(oid);
                            m.push_i32(flag);
                            m.push_u32(steps);
                            self.send_msg(&m);
                        }
                    }
                }
            }
        }
        if self.fancheck.as_ref().is_some() {
            let pm = self.hw.disable_irqs();
            let fan_pending = self.fancheck.as_ref().map_or(false, |f| f.pending_sample);
            self.hw.restore_irqs(pm);
            if fan_pending {
                did_work = true;
                let rep = self.fancheck.as_mut().and_then(|f| f.poll(&mut self.hw));
                if let Some((oid, rpms)) = rep {
                    let mut m = MsgBuilder::new(resp::FAN_STATUS);
                    m.push_u8(oid);
                    for rpm in rpms {
                        m.push_u32(rpm);
                    }
                    self.send_msg(&m);
                }
            }
        }
        if self.transparent.as_ref().is_some() {
            let pm = self.hw.disable_irqs();
            if let Some(tr) = self.transparent.as_mut() {
                let _ = tr.poll_irq_rx(&mut self.hw);
            }
            let transp_rep = self.transparent.as_mut().and_then(|tr| {
                tr.take_reply().map(|(oid, slice)| {
                    let mut copy = [0u8; 60];
                    let n = slice.len().min(60);
                    copy[..n].copy_from_slice(&slice[..n]);
                    (oid, copy, n)
                })
            });
            self.hw.restore_irqs(pm);
            if let Some((oid, copy, n)) = transp_rep {
                did_work = true;
                let mut m = MsgBuilder::new(resp::TRANSPARENT_RESPONSE);
                m.push_u8(oid);
                m.push_bytes(&copy[..n]);
                self.send_msg(&m);
            }
        }
        if let Some(pkt) = self.prtouch_pres.poll(&mut self.hw) {
            did_work = true;
            let mut m = MsgBuilder::new(resp::RESAULT_PRTOUCH_PRES);
            m.push_u8(pkt.oid);
            m.push_u8(pkt.tri_chxs);
            m.push_u8(PRTOUCH_BUF_LEN as u8);
            m.push_u8(pkt.ch);
            m.push_u8(0);
            m.push_u8(pkt.len);
            m.push_bytes(&pkt.ticks_buf[..pkt.ticks_len]);
            m.push_bytes(&pkt.datas_buf[..pkt.datas_len]);
            self.send_msg(&m);
        }
        if self.prtouch_step.as_ref().map_or(false, |ps| ps.is_active()) {
            let z_oid = self.prtouch_step.as_ref().map_or(0, |ps| ps.oid_zstp);
            let pm = self.hw.disable_irqs();
            let z_pos = self
                .lookup_oid(z_oid, OidKind::Stepper)
                .map(|idx| self.steppers.as_ref()[idx].get_position())
                .unwrap_or(0);
            self.hw.restore_irqs(pm);
            if let Some(ps) = self.prtouch_step.as_mut() {
                ps.poll(&mut self.hw, z_pos);
            }
        }
        if self.prtouch_apax.as_ref().map_or(false, |pa| pa.is_active()) {
            let e_oid = self.prtouch_apax.as_ref().map_or(0, |pa| pa.oid_estp);
            let pm = self.hw.disable_irqs();
            let estp_spd = self
                .lookup_oid(e_oid, OidKind::Stepper)
                .map(|idx| {
                    let s = &self.steppers.as_ref()[idx];
                    if s.count == 0 {
                        0
                    } else if s.cur_dir() || self.hw.gpio_read_output(s.dir_pin) {
                        s.interval as i32
                    } else {
                        -(s.interval as i32)
                    }
                })
                .unwrap_or(0);
            self.hw.restore_irqs(pm);
            let pkt = if let Some(pa) = self.prtouch_apax.as_mut() {
                self.prtouch_pres.poll_apax(&mut self.hw, pa, estp_spd)
            } else {
                None
            };
            if let Some(pkt) = pkt {
                did_work = true;
                let mut m = MsgBuilder::new(resp::RESAULT_PRTOUCH_APAX);
                m.push_u8(pkt.oid);
                m.push_u8(pkt.ch);
                m.push_u8(pkt.len);
                m.push_bytes(&pkt.ticks_buf[..pkt.ticks_len]);
                m.push_bytes(&pkt.datas_buf[..pkt.datas_len]);
                m.push_bytes(&pkt.espds_buf[..pkt.espds_len]);
                self.send_msg(&m);
            }
        }

        // Periodic 5 s `stats` report (accumulate active awake ticks only, excluding WFI sleep).
        let end_now = self.hw.clock_ticks();
        let dt = end_now.wrapping_sub(now);
        self.stats_count = self.stats_count.wrapping_add(1);
        self.stats_sum = self.stats_sum.wrapping_add(dt);
        let d_scaled = dt >> 8;
        self.stats_sumsq = self.stats_sumsq.wrapping_add(d_scaled.saturating_mul(d_scaled));
        if time_is_after_or_eq(end_now, self.next_stats_tick) {
            self.next_stats_tick = end_now.wrapping_add(STATS_PERIOD_TICKS);
            let mut m = MsgBuilder::new(resp::STATS);
            m.push_u32(self.stats_count);
            m.push_u32(self.stats_sum);
            m.push_u32(self.stats_sumsq);
            self.send_msg(&m);
            self.stats_count = 0;
            self.stats_sum = 0;
            self.stats_sumsq = 0;
        }

        let pres_sleep = self.prtouch_pres.can_sleep(&self.hw);
        let step_sleep = self.prtouch_step.as_ref().map_or(true, |ps| ps.can_sleep());
        let apax_sleep = self.prtouch_apax.as_ref().map_or(true, |pa| !pa.is_active());
        if !did_work && pres_sleep && step_sleep && apax_sleep {
            self.hw.cpu_idle();
        }
    }

    #[inline]
    fn consume_rx(&mut self, n: usize) {
        let avail = self.rx_tail - self.rx_head;
        let k = n.min(avail);
        self.rx_head += k;
        if self.rx_head == self.rx_tail {
            self.rx_head = 0;
            self.rx_tail = 0;
        }
    }

    fn dispatch_payload(&mut self, payload: &[u8]) {
        let mut pos = 0usize;
        let mut earliest_any: Option<u32> = None;
        let mut earliest_slow: Option<u32> = None;
        let mut need_full_rearm = false;

        while pos < payload.len() {
            let Some(msg_id) = vlq_decode_i32(payload, &mut pos) else {
                self.trigger_shutdown(ShutdownReason::CommandParserError);
                return;
            };
            // Commands allowed while in shutdown (`HF_IN_SHUTDOWN` in Klipper).
            let allow_in_shutdown = matches!(
                msg_id,
                cmd::IDENTIFY
                    | cmd::CLEAR_SHUTDOWN
                    | cmd::EMERGENCY_STOP
                    | cmd::GET_UPTIME
                    | cmd::GET_CLOCK
                    | cmd::GET_CONFIG
                    | cmd::DEBUG_NOP
                    | cmd::DEBUG_PING
                    | cmd::DEBUG_READ
                    | cmd::RESET
                    | cmd::QUERY_GPIO_STATUS
            );
            if self.is_shutdown && !allow_in_shutdown {
                self.send_is_shutdown();
                return;
            }
            match self.dispatch_one(msg_id, payload, &mut pos) {
                Ok(TimerHint::None) => {}
                Ok(TimerHint::Stepper(wt)) => {
                    earliest_any = Some(match earliest_any {
                        Some(cur) if time_is_before(cur, wt) => cur,
                        _ => wt,
                    });
                }
                Ok(TimerHint::Slow(wt)) => {
                    earliest_slow = Some(match earliest_slow {
                        Some(cur) if time_is_before(cur, wt) => cur,
                        _ => wt,
                    });
                    earliest_any = Some(match earliest_any {
                        Some(cur) if time_is_before(cur, wt) => cur,
                        _ => wt,
                    });
                }
                Ok(TimerHint::FullRearm) => {
                    need_full_rearm = true;
                }
                Err(reason) => {
                    self.trigger_shutdown(reason);
                    return;
                }
            }
        }
        if !self.is_shutdown {
            if need_full_rearm {
                let pm = self.hw.disable_irqs();
                self.rearm_hardware_timer();
                self.hw.restore_irqs(pm);
            } else if earliest_any.is_some() || earliest_slow.is_some() {
                // Only touch the hardware timer if a newly scheduled event is strictly EARLIER
                // than the currently armed wakeup — eliminates serial-induced step jitter!
                let pm = self.hw.disable_irqs();
                if let Some(sw) = earliest_slow {
                    if time_is_before(sw, self.next_slow_waketime) {
                        self.next_slow_waketime = sw;
                    }
                }
                if let Some(wt) = earliest_any {
                    if !self.timer_armed || time_is_before(wt, self.armed_waketime) {
                        self.arm_hardware_timer(wt);
                    }
                }
                self.hw.restore_irqs(pm);
            }
        }
    }

    fn dispatch_one(
        &mut self,
        msg_id: i32,
        buf: &[u8],
        pos: &mut usize,
    ) -> Result<TimerHint, ShutdownReason> {
        let parse_err = ShutdownReason::CommandParserError;
        let mut hint = TimerHint::None;
        match msg_id {
            cmd::IDENTIFY => {
                let offset = vlq_decode_u32(buf, pos).ok_or(parse_err)? as usize;
                let count = vlq_decode_u8(buf, pos).ok_or(parse_err)? as usize;
                let dict = self.active_profile().identify_zlib();
                let chunk = if offset >= dict.len() {
                    &[][..]
                } else {
                    let n = count.min(40).min(dict.len() - offset);
                    &dict[offset..offset + n]
                };
                let mut m = MsgBuilder::new(resp::IDENTIFY_RESPONSE);
                m.push_u32(offset as u32);
                m.push_bytes(chunk);
                self.send_msg(&m);
            }
            cmd::CLEAR_SHUTDOWN => {
                if !self.is_shutdown {
                    return Err(ShutdownReason::ShutdownClearedWhenNotShutdown);
                }
                self.is_shutdown = false;
                self.shutdown_reason = 0;
                self.reset_config();
                hint = TimerHint::FullRearm;
            }
            cmd::EMERGENCY_STOP => {
                self.trigger_shutdown(ShutdownReason::CommandRequest);
            }
            cmd::GET_UPTIME => {
                let c = self.hw.clock_ticks();
                if c < self.last_clock {
                    self.uptime_high = self.uptime_high.wrapping_add(1);
                }
                self.last_clock = c;
                let mut m = MsgBuilder::new(resp::UPTIME);
                m.push_u32(self.uptime_high);
                m.push_u32(c);
                self.send_msg(&m);
            }
            cmd::GET_CLOCK => {
                let mut m = MsgBuilder::new(resp::CLOCK);
                m.push_u32(self.hw.clock_ticks());
                self.send_msg(&m);
            }
            cmd::FINALIZE_CONFIG => {
                let crc = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if self.is_config {
                    return Err(ShutdownReason::AlreadyFinalized);
                }
                self.config_crc = crc;
                self.is_config = true;
            }
            cmd::GET_CONFIG => {
                let mut m = MsgBuilder::new(resp::CONFIG);
                m.push_u8(self.is_config as u8);
                m.push_u32(self.config_crc);
                m.push_u8(self.is_shutdown as u8);
                m.push_u16(self.move_pool.capacity());
                self.send_msg(&m);
            }
            cmd::ALLOCATE_OIDS => {
                let count = vlq_decode_u8(buf, pos).ok_or(parse_err)? as usize;
                if self.oids_allocated != 0 || self.is_config {
                    return Err(ShutdownReason::OidsAlreadyAllocated);
                }
                if count > self.oids.as_ref().len() {
                    return Err(ShutdownReason::AllocChunksFailed);
                }
                self.oids_allocated = count;
            }
            cmd::DEBUG_NOP => {}
            cmd::DEBUG_PING => {
                let data = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let mut m = MsgBuilder::new(resp::PONG);
                m.push_bytes(data);
                self.send_msg(&m);
            }
            cmd::DEBUG_READ => {
                let _order = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let addr = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let val = match addr {
                    0xE000_ED30 => self.last_stepper_diag[0],
                    0xE000_ED34 => self.last_stepper_diag[1],
                    0xE000_ED38 => self.last_stepper_diag[2],
                    0xE000_ED3C => self.last_stepper_diag[3],
                    _ => self.hw.debug_read_diag(addr),
                };
                let mut m = MsgBuilder::new(resp::DEBUG_RESULT);
                m.push_u32(val);
                self.send_msg(&m);
            }
            cmd::DEBUG_WRITE => {
                let _order = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _addr = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _val = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
            }
            cmd::RESET => {
                self.hw.system_reset();
            }
            cmd::QUERY_GPIO_STATUS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let status = if self.active_profile().is_valid_gpio(pin) {
                    self.hw.gpio_read_output(pin) as u8
                } else {
                    0
                };
                let mut m = MsgBuilder::new(resp::GPIO_STATUS);
                m.push_u8(oid);
                m.push_u8(status);
                self.send_msg(&m);
            }

            // --- Digital Out ---
            cmd::SET_DIGITAL_OUT => {
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let value = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if !self.active_profile().is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                self.hw.gpio_config_output(pin, value != 0);
            }
            cmd::CONFIG_DIGITAL_OUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let value = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let default_value = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let max_duration = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if !self.active_profile().is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                if self.digital_out_used >= self.digital_outs.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.digital_out_used;
                self.assign_oid(oid, OidKind::DigitalOut, idx as u8)?;
                self.digital_outs.as_mut()[idx].configure(
                    &mut self.hw,
                    pin,
                    value != 0,
                    default_value != 0,
                    max_duration,
                );
                self.digital_out_used += 1;
            }
            cmd::SET_DIGITAL_OUT_PWM_CYCLE => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let cycle_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::DigitalOut)?;
                self.digital_outs.as_mut()[idx].set_pwm_cycle(&mut self.hw, cycle_ticks)?;
            }
            cmd::UPDATE_DIGITAL_OUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let value = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::DigitalOut)?;
                self.digital_outs.as_mut()[idx].update_immediate(&mut self.hw, value != 0)?;
            }
            cmd::QUEUE_DIGITAL_OUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let on_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::DigitalOut)?;
                let pm = self.hw.disable_irqs();
                let res = self.digital_outs.as_mut()[idx].queue_update(&mut self.hw, clock, on_ticks);
                let wt = self.digital_outs.as_ref()[idx].waketime;
                let act = self.digital_outs.as_ref()[idx].timer_active;
                self.hw.restore_irqs(pm);
                res?;
                if act {
                    hint = TimerHint::Slow(wt);
                }
            }

            // --- Stepper ---
            cmd::CONFIG_STEPPER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let step_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let dir_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let invert_step = vlq_decode_i32(buf, pos).ok_or(parse_err)? as i8;
                let step_pulse_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if !self.active_profile().is_valid_gpio(step_pin)
                    || !self.active_profile().is_valid_gpio(dir_pin)
                {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                if self.stepper_used >= self.steppers.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.stepper_used;
                self.assign_oid(oid, OidKind::Stepper, idx as u8)?;
                self.steppers.as_mut()[idx].configure(
                    &mut self.hw,
                    step_pin,
                    dir_pin,
                    invert_step,
                    step_pulse_ticks,
                );
                self.stepper_used += 1;
            }
            cmd::SET_NEXT_STEP_DIR => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let dir = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                self.steppers.as_mut()[idx].set_next_dir(dir);
            }
            cmd::RESET_STEP_CLOCK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                let pm = self.hw.disable_irqs();
                let res = self.steppers.as_mut()[idx].reset_step_clock(clock);
                self.hw.restore_irqs(pm);
                res?;
            }
            cmd::QUEUE_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let interval = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let count = vlq_decode_u16(buf, pos).ok_or(parse_err)?;
                let add = vlq_decode_i16(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                let pm = self.hw.disable_irqs();
                let was_active = self.steppers.as_ref()[idx].timer_active;
                let res = self.steppers.as_mut()[idx].queue_step(
                    &mut self.hw,
                    &mut self.move_pool,
                    interval,
                    count,
                    add,
                );
                let now_active = self.steppers.as_ref()[idx].timer_active;
                let wt = self.steppers.as_ref()[idx].waketime;
                self.hw.restore_irqs(pm);
                res?;
                if !was_active && now_active {
                    hint = TimerHint::Stepper(wt);
                }
            }
            cmd::STEPPER_GET_POSITION => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                let pm = self.hw.disable_irqs();
                let p = self.steppers.as_ref()[idx].get_position();
                self.hw.restore_irqs(pm);
                let mut m = MsgBuilder::new(resp::STEPPER_POSITION);
                m.push_u8(oid);
                m.push_i32(p);
                self.send_msg(&m);
            }
            cmd::STEPPER_STOP_ON_TRIGGER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let trsync_oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                let _ = self.lookup_oid(trsync_oid, OidKind::Trsync)?;
                self.steppers.as_mut()[idx].trsync_oid = Some(trsync_oid);
            }

            // --- Endstop & Trsync ---
            cmd::CONFIG_TRSYNC => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.trsync_used >= self.trsyncs.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.trsync_used;
                self.assign_oid(oid, OidKind::Trsync, idx as u8)?;
                self.trsyncs.as_mut()[idx].configure(oid);
                self.trsync_used += 1;
            }
            cmd::TRSYNC_START => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let report_clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let report_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let expire_reason = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Trsync)?;
                let pm = self.hw.disable_irqs();
                self.trsyncs.as_mut()[idx].start(report_clock, report_ticks, expire_reason);
                self.hw.restore_irqs(pm);
                if report_ticks != 0 {
                    hint = TimerHint::Slow(report_clock);
                }
            }
            cmd::TRSYNC_SET_TIMEOUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Trsync)?;
                let pm = self.hw.disable_irqs();
                self.trsyncs.as_mut()[idx].set_timeout(clock);
                let act = self.trsyncs.as_ref()[idx].expire_active;
                self.hw.restore_irqs(pm);
                if act {
                    hint = TimerHint::Slow(clock);
                }
            }
            cmd::TRSYNC_TRIGGER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let reason = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::Trsync)?;
                let now = self.hw.clock_ticks();
                let pm = self.hw.disable_irqs();
                self.do_trsync_trigger(oid, reason, now);
                self.hw.restore_irqs(pm);
                // Always report current state immediately on explicit trsync_trigger.
                let idx = self.lookup_oid(oid, OidKind::Trsync)?;
                self.trsyncs.as_mut()[idx].pending_report = false;
                let t = self.trsyncs.as_ref()[idx];
                let mut m = MsgBuilder::new(resp::TRSYNC_STATE);
                m.push_u8(t.oid);
                m.push_u8(t.can_trigger as u8);
                m.push_u8(t.trigger_reason);
                m.push_u32(now);
                self.send_msg(&m);
            }
            cmd::CONFIG_ENDSTOP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pull_up = vlq_decode_i32(buf, pos).ok_or(parse_err)? as i8;
                if !self.active_profile().is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                if self.endstop_used >= self.endstops.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.endstop_used;
                self.assign_oid(oid, OidKind::Endstop, idx as u8)?;
                self.endstops.as_mut()[idx].configure(&mut self.hw, pin, pull_up);
                self.endstop_used += 1;
            }
            cmd::ENDSTOP_HOME => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let sample_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let sample_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let rest_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let pin_value = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let trsync_oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let trigger_reason = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Endstop)?;
                let pm = self.hw.disable_irqs();
                self.endstops.as_mut()[idx].home(
                    clock,
                    sample_ticks,
                    sample_count,
                    rest_ticks,
                    pin_value,
                    trsync_oid,
                    trigger_reason,
                );
                let act = self.endstops.as_ref()[idx].timer_active;
                self.hw.restore_irqs(pm);
                if act {
                    hint = TimerHint::Slow(clock);
                }
            }
            cmd::ENDSTOP_QUERY_STATE => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Endstop)?;
                let e = self.endstops.as_ref()[idx];
                let pv = self.hw.gpio_read_input(e.pin) as u8;
                let mut m = MsgBuilder::new(resp::ENDSTOP_STATE);
                m.push_u8(oid);
                m.push_u8(e.homing as u8);
                m.push_u32(e.nextwake);
                m.push_u8(pv);
                self.send_msg(&m);
            }

            // --- Analog In ---
            cmd::CONFIG_ANALOG_IN => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                if self.active_profile().adc_channel(pin).is_none() {
                    return Err(ShutdownReason::NotAValidAdcPin);
                }
                if self.analog_in_used >= self.analog_ins.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.analog_in_used;
                self.assign_oid(oid, OidKind::AnalogIn, idx as u8)?;
                self.analog_ins.as_mut()[idx].configure(&mut self.hw, oid, pin)?;
                self.analog_in_used += 1;
            }
            cmd::QUERY_ANALOG_IN => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let sample_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let sample_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let rest_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let min_value = vlq_decode_u16(buf, pos).ok_or(parse_err)?;
                let max_value = vlq_decode_u16(buf, pos).ok_or(parse_err)?;
                let range_check_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::AnalogIn)?;
                let pm = self.hw.disable_irqs();
                self.analog_ins.as_mut()[idx].query(
                    clock,
                    sample_ticks,
                    sample_count,
                    rest_ticks,
                    min_value,
                    max_value,
                    range_check_count,
                );
                let act = self.analog_ins.as_ref()[idx].timer_active;
                self.hw.restore_irqs(pm);
                if act {
                    hint = TimerHint::Slow(clock);
                }
            }

            // --- SPI & LIS2DW ---
            cmd::CONFIG_SPI => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let cs_active_high = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if !self.active_profile().is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                if self.spi_used >= self.spis.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.spi_used;
                self.assign_oid(oid, OidKind::Spi, idx as u8)?;
                self.spis.as_mut()[idx].config_with_cs(&mut self.hw, pin, cs_active_high != 0);
                self.spi_used += 1;
            }
            cmd::CONFIG_SPI_WITHOUT_CS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.spi_used >= self.spis.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.spi_used;
                self.assign_oid(oid, OidKind::Spi, idx as u8)?;
                self.spis.as_mut()[idx].config_without_cs();
                self.spi_used += 1;
            }
            cmd::SPI_SET_SOFTWARE_BUS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let miso = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let mosi = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let sclk = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let mode = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let rate = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Spi)?;
                self.spis.as_mut()[idx].set_software_bus(&mut self.hw, miso, mosi, sclk, mode, rate)?;
            }
            cmd::SPI_SET_BUS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let bus = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let mode = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let rate = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Spi)?;
                self.spis.as_mut()[idx].set_hardware_bus(&mut self.hw, bus, mode, rate)?;
            }
            cmd::CONFIG_SPI_SHUTDOWN => {
                let _oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _spi_oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _msg = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
            }
            cmd::SPI_SEND => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let data = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Spi)?;
                let mut tmp = [0u8; 48];
                let n = data.len().min(tmp.len());
                tmp[..n].copy_from_slice(&data[..n]);
                let spi = self.spis.as_ref()[idx];
                spi.transfer(&mut self.hw, &mut tmp[..n], false);
            }
            cmd::SPI_TRANSFER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let data = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Spi)?;
                let mut tmp = [0u8; 48];
                let n = data.len().min(tmp.len());
                tmp[..n].copy_from_slice(&data[..n]);
                let spi = self.spis.as_ref()[idx];
                spi.transfer(&mut self.hw, &mut tmp[..n], true);
                let mut m = MsgBuilder::new(resp::SPI_TRANSFER_RESPONSE);
                m.push_u8(oid);
                m.push_bytes(&tmp[..n]);
                self.send_msg(&m);
            }
            cmd::CONFIG_LIS2DW => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let spi_oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let spi_idx = self.lookup_oid(spi_oid, OidKind::Spi)?;
                if self.lis2dw_used >= self.lis2dws.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.lis2dw_used;
                self.assign_oid(oid, OidKind::Lis2dw, idx as u8)?;
                self.lis2dws.as_mut()[idx].configure(oid, spi_idx as u8);
                self.lis2dw_used += 1;
            }
            cmd::QUERY_LIS2DW => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let rest_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Lis2dw)?;
                if rest_ticks != 0 {
                    let pm = self.hw.disable_irqs();
                    self.lis2dws.as_mut()[idx].start_query(clock, rest_ticks);
                    self.hw.restore_irqs(pm);
                    hint = TimerHint::Slow(clock);
                } else {
                    let pm = self.hw.disable_irqs();
                    self.lis2dws.as_mut()[idx].timer_active = false;
                    self.lis2dws.as_mut()[idx].pending_poll = false;
                    self.hw.restore_irqs(pm);
                    let spi = self.spis.as_ref()[self.lis2dws.as_ref()[idx].spi_idx as usize];
                    let (t1, dt, seq, buffered, fifo, limit, flush) =
                        self.lis2dws.as_mut()[idx].query_status(&mut self.hw, &spi, true);
                    if let Some((fseq, fbuf, fnlen)) = flush {
                        let mut md = MsgBuilder::new(resp::LIS2DW_DATA);
                        md.push_u8(oid);
                        md.push_u16(fseq);
                        md.push_bytes(&fbuf[..fnlen]);
                        self.send_msg(&md);
                    }
                    let mut ms = MsgBuilder::new(resp::LIS2DW_STATUS);
                    ms.push_u8(oid);
                    ms.push_u32(t1);
                    ms.push_u32(dt);
                    ms.push_u16(seq);
                    ms.push_u8(buffered);
                    ms.push_u8(fifo);
                    ms.push_u16(limit);
                    self.send_msg(&ms);
                }
            }
            cmd::QUERY_LIS2DW_STATUS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Lis2dw)?;
                let spi = self.spis.as_ref()[self.lis2dws.as_ref()[idx].spi_idx as usize];
                let (t1, dt, seq, buffered, fifo, limit, _) =
                    self.lis2dws.as_mut()[idx].query_status(&mut self.hw, &spi, false);
                let mut ms = MsgBuilder::new(resp::LIS2DW_STATUS);
                ms.push_u8(oid);
                ms.push_u32(t1);
                ms.push_u32(dt);
                ms.push_u16(seq);
                ms.push_u8(buffered);
                ms.push_u8(fifo);
                ms.push_u16(limit);
                self.send_msg(&ms);
            }

            // --- Counter & Buttons ---
            cmd::CONFIG_COUNTER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let pull_up = vlq_decode_i32(buf, pos).ok_or(parse_err)? as i8;
                if !self.active_profile().is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                if self.counter_used >= self.counters.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.counter_used;
                self.assign_oid(oid, OidKind::Counter, idx as u8)?;
                self.counters.as_mut()[idx].configure(&mut self.hw, oid, pin, pull_up, idx as u8);
                self.counter_used += 1;
            }
            cmd::QUERY_COUNTER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let poll_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let sample_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Counter)?;
                let pm = self.hw.disable_irqs();
                self.counters.as_mut()[idx].query(clock, poll_ticks, sample_ticks);
                let act = self.counters.as_ref()[idx].timer_active;
                let wt = self.counters.as_ref()[idx].waketime;
                self.hw.restore_irqs(pm);
                if act {
                    hint = TimerHint::Slow(wt);
                }
            }
            cmd::CONFIG_BUTTONS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let button_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.buttons_used >= self.buttons.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.buttons_used;
                self.assign_oid(oid, OidKind::Buttons, idx as u8)?;
                self.buttons.as_mut()[idx].configure(oid, button_count, idx as u8)?;
                self.buttons_used += 1;
            }
            cmd::BUTTONS_ADD => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let bpos = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let pull_up = vlq_decode_i32(buf, pos).ok_or(parse_err)? as i8;
                if !self.active_profile().is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                let idx = self.lookup_oid(oid, OidKind::Buttons)?;
                self.buttons.as_mut()[idx].add(&mut self.hw, bpos, pin, pull_up)?;
            }
            cmd::BUTTONS_QUERY => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let rest_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let retransmit_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let invert = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Buttons)?;
                let pm = self.hw.disable_irqs();
                let res = self.buttons.as_mut()[idx].query(clock, rest_ticks, retransmit_count, invert);
                let act = self.buttons.as_ref()[idx].timer_active;
                self.hw.restore_irqs(pm);
                res?;
                if act {
                    hint = TimerHint::Slow(clock);
                }
            }
            cmd::BUTTONS_ACK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Buttons)?;
                let pm = self.hw.disable_irqs();
                self.buttons.as_mut()[idx].ack(count);
                self.hw.restore_irqs(pm);
            }

            // --- TMC Single-Wire UART (K2 F021 Z TMC2208 on PC1) ---
            cmd::CONFIG_TMCUART => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let rx_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let pull_up = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let tx_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let bit_time = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if !self.active_profile().is_valid_gpio(rx_pin)
                    || !self.active_profile().is_valid_gpio(tx_pin)
                {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                if self.tmcuart_used >= self.tmcuarts.as_ref().len() {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.tmcuart_used;
                self.assign_oid(oid, OidKind::TmcUart, idx as u8)?;
                self.tmcuarts.as_mut()[idx].configure(&mut self.hw, rx_pin, pull_up, tx_pin, bit_time);
                self.tmcuart_used += 1;
            }
            cmd::TMCUART_SEND => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let write = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let read = vlq_decode_u8(buf, pos).ok_or(parse_err)? as usize;
                let idx = self.lookup_oid(oid, OidKind::TmcUart)?;
                let tmc = self.tmcuarts.as_ref()[idx];
                let mut rx_out = [0u8; TMCUART_MAX_DATA];
                let rx_n = tmc.transfer(&mut self.hw, write, read, &mut rx_out)?;
                let mut m = MsgBuilder::new(resp::TMCUART_RESPONSE);
                m.push_u8(oid);
                m.push_bytes(&rx_out[..rx_n]);
                self.send_msg(&m);
            }

            // --- Creality: Z-Align & Finetuning ---
            cmd::CONFIG_Z_ALIGN => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.z_align.as_ref().is_none() {
                    return Err(ShutdownReason::InvalidCommand);
                }
                self.assign_oid(oid, OidKind::ZAlign, 0)?;
                if let Some(za) = self.z_align.as_mut() {
                    za.config(oid);
                }
            }
            cmd::CONFIG_Z_ALIGN_ADD => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let z_indx = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let zs_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let zd_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let zd_up = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let zes_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let zes_untrig = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::ZAlign)?;
                let Some(za) = self.z_align.as_mut() else {
                    return Err(ShutdownReason::InvalidCommand);
                };
                za.add_axis(&mut self.hw, z_indx, zs_pin, zd_pin, zd_up, zes_pin, zes_untrig)?;
            }
            cmd::QUERY_Z_ALIGN => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let enable = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let quick_speed = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let slow_speed = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let rising_dist = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let filter_cnt = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let safe_dist = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::ZAlign)?;
                let pm = self.hw.disable_irqs();
                let res = match self.z_align.as_mut() {
                    Some(za) => za.query_z_align(
                        &mut self.hw,
                        enable,
                        quick_speed,
                        slow_speed,
                        rising_dist,
                        filter_cnt,
                        safe_dist,
                    ),
                    None => Err(ShutdownReason::InvalidCommand),
                };
                let za_wt = self
                    .z_align
                    .as_ref()
                    .filter(|z| z.timer_active)
                    .map(|z| z.waketime);
                self.hw.restore_irqs(pm);
                if let Some(wt) = za_wt {
                    hint = TimerHint::Slow(wt);
                }
                if let Some(ZAlignReport::Align {
                    oid,
                    flag,
                    delta_error1,
                }) = res?
                {
                    let mut m = MsgBuilder::new(resp::Z_ALIGN_STATUS);
                    m.push_u8(oid);
                    m.push_i32(flag);
                    m.push_i32(delta_error1);
                    self.send_msg(&m);
                }
            }
            cmd::Z_ALIGN_FORCE_STOP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::ZAlign)?;
                let pm = self.hw.disable_irqs();
                if let Some(za) = self.z_align.as_mut() {
                    za.force_stop(&mut self.hw);
                }
                self.hw.restore_irqs(pm);
            }
            cmd::QUERY_FINETUNING => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let enable = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let speed = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let max_dist = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let filter_cnt = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::ZAlign)?;
                let pm = self.hw.disable_irqs();
                let res = match self.z_align.as_mut() {
                    Some(za) => {
                        za.query_finetuning(&mut self.hw, enable, speed, max_dist, filter_cnt)
                    }
                    None => Err(ShutdownReason::InvalidCommand),
                };
                let za_wt = self
                    .z_align
                    .as_ref()
                    .filter(|z| z.timer_active)
                    .map(|z| z.waketime);
                self.hw.restore_irqs(pm);
                if let Some(wt) = za_wt {
                    hint = TimerHint::Slow(wt);
                }
                let ZAlignReport::Finetuning { oid, flag, steps } = res? else {
                    unreachable!();
                };
                let mut m = MsgBuilder::new(resp::FINETUNING_STATUS);
                m.push_u8(oid);
                m.push_i32(flag);
                m.push_u32(steps);
                self.send_msg(&m);
            }

            // --- Creality: FanCheck ---
            cmd::CONFIG_FANCHECK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let fan_num = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let mut pairs = [(0u8, 0u8); FANCHECK_MAX_FANS];
                for pair in &mut pairs {
                    let p = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                    let pu = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                    *pair = (p, pu);
                }
                if self.fancheck.as_ref().is_none() {
                    return Err(ShutdownReason::InvalidCommand);
                }
                self.assign_oid(oid, OidKind::FanCheck, 0)?;
                if let Some(fc) = self.fancheck.as_mut() {
                    fc.config(&mut self.hw, oid, fan_num, pairs)?;
                }
            }
            cmd::QUERY_FANCHECK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let which_fan = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::FanCheck)?;
                let pm = self.hw.disable_irqs();
                let res = match self.fancheck.as_mut() {
                    Some(fc) => fc.query(&mut self.hw, which_fan),
                    None => Err(ShutdownReason::InvalidCommand),
                };
                let fc_wt = self
                    .fancheck
                    .as_ref()
                    .filter(|f| f.timer_active)
                    .map(|f| f.waketime);
                self.hw.restore_irqs(pm);
                res?;
                if let Some(wt) = fc_wt {
                    hint = TimerHint::Slow(wt);
                }
            }

            // --- Creality: Transparent RS485 Bridge ---
            cmd::CONFIG_TRANSPARENT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let prof = self.active_profile();
                if self.transparent.as_ref().is_none() {
                    return Err(ShutdownReason::InvalidCommand);
                }
                self.assign_oid(oid, OidKind::Transparent, 0)?;
                if let Some(tr) = self.transparent.as_mut() {
                    tr.config(&mut self.hw, prof, oid)?;
                }
            }
            cmd::TRANSPARENT_SEND => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let write = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let timeout_ms = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::Transparent)?;
                let pm = self.hw.disable_irqs();
                let res = match self.transparent.as_mut() {
                    Some(tr) => tr.start_send(&mut self.hw, write, timeout_ms),
                    None => Err(ShutdownReason::InvalidCommand),
                };
                let tr_wt = self
                    .transparent
                    .as_ref()
                    .filter(|t| t.timer_active)
                    .map(|t| t.waketime);
                self.hw.restore_irqs(pm);
                res?;
                if let Some(wt) = tr_wt {
                    hint = TimerHint::Slow(wt);
                }
            }

            // --- Creality: PRTouch (Pres, Step, Apax) ---
            cmd::CONFIG_PRTOUCH_PRES => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let swp_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let clk_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let sdo_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                if !self.prtouch_pres.is_supported() {
                    return Err(ShutdownReason::InvalidCommand);
                }
                if idx == 0 {
                    self.assign_oid(oid, OidKind::PrtouchPres, 0)?;
                }
                let err = self
                    .prtouch_pres
                    .config(&mut self.hw, oid, idx, swp_pin, clk_pin, sdo_pin);
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(err);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::START_PRTOUCH_PRES => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let cfg_regs = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let acq_tick = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let ned_tftr = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let ned_hftr = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let ned_lftr = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let min_hold = vlq_decode_i32(buf, pos).ok_or(parse_err)?;
                let max_hold = vlq_decode_i32(buf, pos).ok_or(parse_err)?;
                let add_hold = vlq_decode_i32(buf, pos).ok_or(parse_err)?;
                let lmt_dead = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                self.prtouch_pres.start(
                    &mut self.hw,
                    cfg_regs,
                    acq_tick,
                    ned_tftr,
                    ned_hftr,
                    ned_lftr,
                    min_hold,
                    max_hold,
                    add_hold,
                    lmt_dead,
                );
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::STOP_PRTOUCH_PRES => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let sta_swap = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                self.prtouch_pres.stop(&mut self.hw, sta_swap);
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0x47);
                self.send_msg(&m);
            }
            cmd::READ_PRTOUCH_PRES => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let is_src = vlq_decode_u8(buf, pos).ok_or(parse_err)? != 0;
                let ch = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let len = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let (sent, tbuf, tlen, dbuf, dlen) =
                    self.prtouch_pres.read_slice(is_src, ch as usize, idx as usize, len as usize);
                let mut m = MsgBuilder::new(resp::RESAULT_PRTOUCH_PRES);
                m.push_u8(oid);
                m.push_u8(self.prtouch_pres.tri_chxs());
                m.push_u8(PRTOUCH_BUF_LEN as u8);
                m.push_u8(ch);
                m.push_u8(idx);
                m.push_u8(sent);
                m.push_bytes(&tbuf[..tlen]);
                m.push_bytes(&dbuf[..dlen]);
                self.send_msg(&m);
            }
            cmd::CONFIG_PRTOUCH_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let oid_xstp = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let oid_ystp = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let oid_zstp = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let swp_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                if self.prtouch_step.as_ref().is_none() {
                    return Err(ShutdownReason::InvalidCommand);
                }
                self.assign_oid(oid, OidKind::PrtouchStep, 0)?;
                if let Some(ps) = self.prtouch_step.as_mut() {
                    ps.config(&mut self.hw, oid, oid_xstp, oid_ystp, oid_zstp, swp_pin);
                }
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::START_PRTOUCH_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let aqc_tick = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let pm = self.hw.disable_irqs();
                if let Some(ps) = self.prtouch_step.as_mut() {
                    ps.start(&mut self.hw, aqc_tick);
                }
                let ps_wt = self
                    .prtouch_step
                    .as_ref()
                    .filter(|p| p.timer_active)
                    .map(|p| p.waketime);
                self.hw.restore_irqs(pm);
                if let Some(wt) = ps_wt {
                    hint = TimerHint::Slow(wt);
                }
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::STOP_PRTOUCH_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pm = self.hw.disable_irqs();
                let swp_state = self
                    .prtouch_step
                    .as_mut()
                    .map_or(0, |ps| ps.stop(&mut self.hw));
                self.hw.restore_irqs(pm);
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(swp_state as u32);
                m.push_u32(0x47);
                self.send_msg(&m);
            }
            cmd::READ_PRTOUCH_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let len = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let (sent, tbuf, tlen, dbuf, dlen) = self
                    .prtouch_step
                    .as_ref()
                    .map_or((0, [0; 64], 0, [0; 64], 0), |ps| {
                        ps.read_slice(idx as usize, len as usize)
                    });
                let mut m = MsgBuilder::new(resp::RESAULT_PRTOUCH_STEP);
                m.push_u8(oid);
                m.push_u8(PRTOUCH_BUF_LEN as u8);
                m.push_u8(idx);
                m.push_u8(sent);
                m.push_bytes(&tbuf[..tlen]);
                m.push_bytes(&dbuf[..dlen]);
                self.send_msg(&m);
            }
            cmd::CONT_PRTOUCH_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let (ox, oy, oz) = self
                    .prtouch_step
                    .as_ref()
                    .map_or((0, 0, 0), |ps| (ps.oid_xstp, ps.oid_ystp, ps.oid_zstp));
                let cx = self
                    .lookup_oid(ox, OidKind::Stepper)
                    .map(|i| self.steppers.as_ref()[i].remaining_count())
                    .unwrap_or(0);
                let cy = self
                    .lookup_oid(oy, OidKind::Stepper)
                    .map(|i| self.steppers.as_ref()[i].remaining_count())
                    .unwrap_or(0);
                let cz = self
                    .lookup_oid(oz, OidKind::Stepper)
                    .map(|i| self.steppers.as_ref()[i].remaining_count())
                    .unwrap_or(0);
                let mut m = MsgBuilder::new(resp::RESAULT_PRTOUCH_STEP_CNT);
                m.push_u8(oid);
                m.push_i32(cx);
                m.push_i32(cy);
                m.push_i32(cz);
                self.send_msg(&m);
            }
            cmd::CONFIG_PRTOUCH_APAX => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let oid_estp = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.prtouch_apax.as_ref().is_none() {
                    return Err(ShutdownReason::InvalidCommand);
                }
                self.assign_oid(oid, OidKind::PrtouchApax, 0)?;
                if let Some(pa) = self.prtouch_apax.as_mut() {
                    pa.config(oid, oid_estp);
                }
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::START_PRTOUCH_APAX => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let cfg_regs = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let acq_tick = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if let Some(pa) = self.prtouch_apax.as_mut() {
                    self.prtouch_pres.set_power_down_slot(&mut self.hw, false);
                    pa.start(&mut self.hw, cfg_regs, acq_tick);
                }
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::STOP_PRTOUCH_APAX => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if let Some(pa) = self.prtouch_apax.as_mut() {
                    pa.stop();
                    if !self.prtouch_pres.is_active_slot() {
                        self.prtouch_pres.set_power_down_slot(&mut self.hw, true);
                    }
                }
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0x47);
                self.send_msg(&m);
            }
            cmd::CONFIG_THERMOCOUPLE => {
                let _oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _spi = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ty = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                return Err(ShutdownReason::InvalidThermocoupleType);
            }
            cmd::QUERY_THERMOCOUPLE => {
                let _oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _clk = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _rest = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _min = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _max = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _cnt = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                return Err(ShutdownReason::ThermocoupleFault);
            }
            _ => return Err(ShutdownReason::InvalidCommand),
        }
        Ok(hint)
    }
}

#[derive(Debug, Clone, Copy)]
enum TimerHint {
    None,
    Stepper(u32),
    Slow(u32),
    FullRearm,
}
