//! Core `McuEngine<H, MOVE_CAP>`: Klipper wire parser, command dispatcher, `DWT` timer wheel,
//! background task loop, and fail-safe shutdown handler.

use crate::board::{BoardProfile, CLOCK_FREQ_HZ, RECEIVE_WINDOW};
use crate::extras::{FanCheck, TmcUart, TransparentBridge, ZAlign, ZAlignReport, FANCHECK_MAX_FANS, MAX_TMCUARTS, TMCUART_MAX_DATA};
use crate::hal::{time_is_after_or_eq, time_is_before, McuHardware};
use crate::periph::{
    AnalogIn, ButtonsGroup, DigitalOut, Endstop, Lis2dw, PulseCounter, SpiDev, Trsync,
    MAX_ANALOG_INS, MAX_BUTTONS_GROUPS, MAX_COUNTERS, MAX_DIGITAL_OUTS, MAX_ENDSTOPS, MAX_LIS2DWS,
    MAX_SPIS, MAX_TRSYNCS,
};
use crate::proto::{
    check_frame, cmd, encode_frame, resp, vlq_decode_bytes, vlq_decode_i16, vlq_decode_i32,
    vlq_decode_u16, vlq_decode_u32, vlq_decode_u8, FrameCheck, MsgBuilder, ShutdownReason,
    MESSAGE_HEADER_SIZE, MESSAGE_MAX, MESSAGE_TRAILER_SIZE,
};
use crate::prtouch::{PrtouchApax, PrtouchPres, PrtouchStep, PRTOUCH_BUF_LEN};
use crate::stepper::{MovePool, Stepper, MAX_STEPPERS};

pub const MAX_OIDS: usize = 48;
const RX_BUF_CAP: usize = RECEIVE_WINDOW + MESSAGE_MAX;
/// Periodic `stats` interval (`5.0 s` at `120 MHz`, matching Klipper `sched_stats`).
const STATS_PERIOD_TICKS: u32 = CLOCK_FREQ_HZ * 5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OidKind {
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
struct OidEntry {
    kind: OidKind,
    idx: u8,
}

impl OidEntry {
    const fn empty() -> Self {
        Self {
            kind: OidKind::Empty,
            idx: 0,
        }
    }
}

/// Complete `#![no_std]` Klipper MCU state machine parameterized over hardware HAL & move-pool size.
pub struct McuEngine<H: McuHardware, const MOVE_CAP: usize> {
    pub hw: H,
    pub profile: BoardProfile,

    // Serial RX & protocol state
    rx_buf: [u8; RX_BUF_CAP],
    rx_len: usize,
    need_sync: bool,
    receive_seq: u8,

    // Configuration & shutdown state
    is_config: bool,
    config_crc: u32,
    is_shutdown: bool,
    shutdown_reason: u16,
    oids_allocated: usize,
    oids: [OidEntry; MAX_OIDS],

    // Uptime & stats tracking
    uptime_high: u32,
    last_clock: u32,
    next_stats_tick: u32,
    next_slow_waketime: u32,
    last_stepper_diag: [u32; 4],
    stats_count: u32,
    stats_sum: u32,
    stats_sumsq: u32,

    // Typed peripheral pools (compact, zero-alloc)
    pub move_pool: MovePool<MOVE_CAP>,
    pub steppers: [Stepper; MAX_STEPPERS],
    stepper_used: usize,
    pub digital_outs: [DigitalOut; MAX_DIGITAL_OUTS],
    digital_out_used: usize,
    pub analog_ins: [AnalogIn; MAX_ANALOG_INS],
    analog_in_used: usize,
    pub endstops: [Endstop; MAX_ENDSTOPS],
    endstop_used: usize,
    pub trsyncs: [Trsync; MAX_TRSYNCS],
    trsync_used: usize,
    pub spis: [SpiDev; MAX_SPIS],
    spi_used: usize,
    pub lis2dws: [Lis2dw; MAX_LIS2DWS],
    lis2dw_used: usize,
    pub counters: [PulseCounter; MAX_COUNTERS],
    counter_used: usize,
    pub buttons: [ButtonsGroup; MAX_BUTTONS_GROUPS],
    buttons_used: usize,
    pub tmcuarts: [TmcUart; MAX_TMCUARTS],
    tmcuart_used: usize,

    // Creality singleton extensions
    pub z_align: ZAlign,
    pub fancheck: FanCheck,
    pub transparent: TransparentBridge,
    pub prtouch_pres: PrtouchPres,
    pub prtouch_step: PrtouchStep,
    pub prtouch_apax: PrtouchApax,
}

impl<H: McuHardware, const MOVE_CAP: usize> McuEngine<H, MOVE_CAP> {
    pub const fn new_const(hw: H, profile: BoardProfile) -> Self {
        Self {
            hw,
            profile,
            rx_buf: [0u8; RX_BUF_CAP],
            rx_len: 0,
            need_sync: false,
            receive_seq: 0,
            is_config: false,
            config_crc: 0,
            is_shutdown: false,
            shutdown_reason: 0,
            oids_allocated: 0,
            oids: [OidEntry::empty(); MAX_OIDS],
            uptime_high: 0,
            last_clock: 0,
            next_stats_tick: 0,
            next_slow_waketime: 0,
            last_stepper_diag: [0; 4],
            stats_count: 0,
            stats_sum: 0,
            stats_sumsq: 0,
            move_pool: MovePool::new(),
            steppers: [Stepper::empty(); MAX_STEPPERS],
            stepper_used: 0,
            digital_outs: [DigitalOut::empty(); MAX_DIGITAL_OUTS],
            digital_out_used: 0,
            analog_ins: [AnalogIn::empty(); MAX_ANALOG_INS],
            analog_in_used: 0,
            endstops: [Endstop::empty(); MAX_ENDSTOPS],
            endstop_used: 0,
            trsyncs: [Trsync::empty(); MAX_TRSYNCS],
            trsync_used: 0,
            spis: [SpiDev::empty(); MAX_SPIS],
            spi_used: 0,
            lis2dws: [Lis2dw::empty(); MAX_LIS2DWS],
            lis2dw_used: 0,
            counters: [PulseCounter::empty(); MAX_COUNTERS],
            counter_used: 0,
            buttons: [ButtonsGroup::empty(); MAX_BUTTONS_GROUPS],
            buttons_used: 0,
            tmcuarts: [TmcUart::empty(); MAX_TMCUARTS],
            tmcuart_used: 0,
            z_align: ZAlign::new(),
            fancheck: FanCheck::new(),
            transparent: TransparentBridge::new(),
            prtouch_pres: PrtouchPres::new(),
            prtouch_step: PrtouchStep::new(),
            prtouch_apax: PrtouchApax::new(),
        }
    }

    /// Construct a 100% zero-initialized `McuEngine` so bare-metal statics live purely in `.bss`
    /// (`0 B` of Flash `.data`). Pair with [`boot_init_board`] before enabling interrupts.
    pub const fn new_zeroed(hw: H) -> Self {
        Self::new_const(hw, BoardProfile::MainGd32f303xe)
    }

    /// Select the board profile and run [`boot_init`].
    pub fn boot_init_board(&mut self, profile: BoardProfile) {
        self.profile = profile;
        self.boot_init();
    }

    /// Apply `INITIAL_PINS`, initialize scheduler clock state, and emit Klipper's `starting` frame.
    pub fn boot_init(&mut self) {
        for p in self.profile.initial_pins() {
            self.hw.gpio_config_output(p.pin, p.high);
        }
        let now = self.hw.clock_ticks();
        self.last_clock = now;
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
    pub fn trigger_shutdown(&mut self, reason: ShutdownReason) {
        let pm = self.hw.disable_irqs();
        let was_shutdown = self.is_shutdown;
        if !was_shutdown {
            self.is_shutdown = true;
            self.shutdown_reason = reason as u16;
        }
        for s in &mut self.steppers[..self.stepper_used] {
            s.stop_on_trigger(&mut self.hw, &mut self.move_pool);
        }
        for d in &mut self.digital_outs[..self.digital_out_used] {
            d.apply_shutdown(&mut self.hw);
        }
        for a in &mut self.analog_ins[..self.analog_in_used] {
            a.timer_active = false;
        }
        for e in &mut self.endstops[..self.endstop_used] {
            e.homing = false;
            e.timer_active = false;
        }
        for t in &mut self.trsyncs[..self.trsync_used] {
            t.can_trigger = false;
            t.report_active = false;
            t.expire_active = false;
        }
        for l in &mut self.lis2dws[..self.lis2dw_used] {
            l.timer_active = false;
            l.pending_poll = false;
        }
        for c in &mut self.counters[..self.counter_used] {
            c.timer_active = false;
        }
        for b in &mut self.buttons[..self.buttons_used] {
            b.timer_active = false;
        }
        self.z_align.force_stop(&mut self.hw);
        self.fancheck.running = false;
        self.fancheck.timer_active = false;
        self.transparent.timer_active = false;
        self.prtouch_pres.acq_tick = 0;
        self.prtouch_step.acq_tick = 0;
        self.prtouch_apax.acq_tick = 0;
        // Unconditionally enforce board fault-safe pins (heaters OFF, enables HIGH).
        for p in self.profile.fault_safe_pins() {
            self.hw.gpio_config_output(p.pin, p.high);
        }
        let clock = self.hw.clock_ticks();
        // Relax SysTick from any short stepper pulse reload (e.g. 240 ticks = 2 us) back to the
        // 10 ms heartbeat ceiling so shutdown never leaves a 500 kHz SysTick storm starving
        // `poll_background` (`DEBUG_READ`, `CLEAR_SHUTDOWN`, `RESET`, and `IWDG` feed).
        self.hw.set_next_timer(clock.wrapping_add(CLOCK_FREQ_HZ / 100));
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
        for o in &mut self.oids {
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
        self.z_align = ZAlign::new();
        self.fancheck = FanCheck::new();
        self.transparent = TransparentBridge::new();
        self.prtouch_pres = PrtouchPres::new();
        self.prtouch_step = PrtouchStep::new();
        self.prtouch_apax = PrtouchApax::new();
    }

    fn assign_oid(&mut self, oid: u8, kind: OidKind, idx: u8) -> Result<(), ShutdownReason> {
        let i = oid as usize;
        if i >= self.oids_allocated || i >= MAX_OIDS || self.oids[i].kind != OidKind::Empty {
            return Err(ShutdownReason::CantAssignOid);
        }
        if self.is_config {
            return Err(ShutdownReason::AlreadyFinalized);
        }
        self.oids[i] = OidEntry { kind, idx };
        Ok(())
    }

    fn lookup_oid(&self, oid: u8, expected: OidKind) -> Result<usize, ShutdownReason> {
        let i = oid as usize;
        if i >= self.oids_allocated || i >= MAX_OIDS {
            return Err(ShutdownReason::InvalidOidType);
        }
        let e = self.oids[i];
        if e.kind != expected {
            return Err(ShutdownReason::InvalidOidType);
        }
        Ok(e.idx as usize)
    }

    /// Execute due real-time timers (`SysTick_Handler` ISR entry point).
    pub fn on_timer_isr(&mut self) {
        if self.is_shutdown {
            return;
        }
        let mut shutdown_err: Option<ShutdownReason> = None;

        // 1. Steppers fast path (highest real-time priority; 2-pass bounded catch-up so
        // synchronized CoreXY X+Y edges execute in one ISR without starving `main`).
        let n_steppers = self.stepper_used.min(MAX_STEPPERS);
        for _ in 0..2 {
            let step_now = self.hw.clock_ticks();
            let mut fired = false;
            for i in 0..n_steppers {
                if self.steppers[i].timer_active
                    && time_is_after_or_eq(step_now, self.steppers[i].waketime)
                {
                    fired = true;
                    if let Err(reason) =
                        self.steppers[i].on_timer(&mut self.hw, &mut self.move_pool)
                    {
                        let s = &self.steppers[i];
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

        // Fast return when NO slow (non-stepper) peripheral is due yet (~99.5% of SysTick IRQs
        // during high-speed moves): skips scanning ~60 slow timer slots TWICE!
        let now = self.hw.clock_ticks();
        if shutdown_err.is_none() && !time_is_after_or_eq(now, self.next_slow_waketime) {
            let mut earliest = self.next_slow_waketime;
            for i in 0..n_steppers {
                let s = &self.steppers[i];
                if s.timer_active && time_is_before(s.waketime, earliest) {
                    earliest = s.waketime;
                }
            }
            self.hw.set_next_timer(earliest);
            return;
        }

        // 2. Endstops -> trsync triggers -> stop bound steppers immediately inside ISR!
        if shutdown_err.is_none() {
            for i in 0..self.endstop_used {
                if self.endstops[i].timer_active
                    && time_is_after_or_eq(now, self.endstops[i].waketime)
                {
                    if let Some((tr_oid, reason)) = self.endstops[i].on_timer(&mut self.hw) {
                        self.do_trsync_trigger(tr_oid, reason, now);
                    }
                }
            }
        }

        // 3. Trsync report & timeout timers.
        if shutdown_err.is_none() {
            for i in 0..self.trsync_used {
                if self.trsyncs[i].expire_active
                    && time_is_after_or_eq(now, self.trsyncs[i].expire_waketime)
                {
                    let oid = self.trsyncs[i].oid;
                    let reason = self.trsyncs[i].expire_reason;
                    self.do_trsync_trigger(oid, reason, now);
                } else if self.trsyncs[i].report_active
                    && time_is_after_or_eq(now, self.trsyncs[i].report_waketime)
                {
                    self.trsyncs[i].report_waketime =
                        self.trsyncs[i].report_waketime.wrapping_add(self.trsyncs[i].report_ticks);
                    self.trsyncs[i].last_report_clock = now;
                    self.trsyncs[i].pending_report = true;
                }
            }
        }

        // 4. Software PWM / DigitalOut timers.
        if shutdown_err.is_none() {
            for i in 0..self.digital_out_used {
                if self.digital_outs[i].timer_active
                    && time_is_after_or_eq(now, self.digital_outs[i].waketime)
                {
                    if let Err(reason) = self.digital_outs[i].on_timer(&mut self.hw) {
                        shutdown_err = Some(reason);
                        break;
                    }
                }
            }
        }

        // 5. AnalogIn ADC sampling timers (hard shutdown on sustained out-of-range!).
        if shutdown_err.is_none() {
            for i in 0..self.analog_in_used {
                if self.analog_ins[i].timer_active
                    && time_is_after_or_eq(now, self.analog_ins[i].waketime)
                {
                    if let Err(reason) = self.analog_ins[i].on_timer(&mut self.hw) {
                        shutdown_err = Some(reason);
                        break;
                    }
                }
            }
        }

        // 6. LIS2DW, Counter, Buttons, Z-Align, FanCheck, Transparent timers.
        if shutdown_err.is_none() {
            for i in 0..self.lis2dw_used {
                if self.lis2dws[i].timer_active && time_is_after_or_eq(now, self.lis2dws[i].waketime) {
                    self.lis2dws[i].on_timer();
                }
            }
            for i in 0..self.counter_used {
                if self.counters[i].timer_active
                    && time_is_after_or_eq(now, self.counters[i].waketime)
                {
                    self.counters[i].on_timer(&mut self.hw);
                }
            }
            for i in 0..self.buttons_used {
                if self.buttons[i].timer_active && time_is_after_or_eq(now, self.buttons[i].waketime)
                {
                    self.buttons[i].on_timer(&mut self.hw);
                }
            }
            if self.z_align.timer_active && time_is_after_or_eq(now, self.z_align.waketime) {
                self.z_align.on_timer();
            }
            if self.fancheck.timer_active && time_is_after_or_eq(now, self.fancheck.waketime) {
                self.fancheck.on_timer();
            }
            if self.transparent.timer_active && time_is_after_or_eq(now, self.transparent.waketime) {
                self.transparent.on_timer(&mut self.hw);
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
            if self.trsyncs[tr_idx].trigger(now, reason) {
                for i in 0..self.stepper_used {
                    if self.steppers[i].trsync_oid == Some(trsync_oid) {
                        self.steppers[i].stop_on_trigger(&mut self.hw, &mut self.move_pool);
                    }
                }
            }
        }
    }

    /// Scan all active timers, cache `next_slow_waketime` for the stepper fast path,
    /// and arm `SysTick` for the earliest upcoming `waketime`.
    pub fn rearm_hardware_timer(&mut self) {
        let now = self.hw.clock_ticks();
        let mut slow_earliest = now.wrapping_add(CLOCK_FREQ_HZ / 100); // 10 ms heartbeat ceiling
        let mut consider_slow = |active: bool, wt: u32| {
            if active && time_is_before(wt, slow_earliest) {
                slow_earliest = wt;
            }
        };
        for d in &self.digital_outs[..self.digital_out_used] {
            consider_slow(d.timer_active, d.waketime);
        }
        for a in &self.analog_ins[..self.analog_in_used] {
            consider_slow(a.timer_active, a.waketime);
        }
        for e in &self.endstops[..self.endstop_used] {
            consider_slow(e.timer_active, e.waketime);
        }
        for t in &self.trsyncs[..self.trsync_used] {
            consider_slow(t.report_active, t.report_waketime);
            consider_slow(t.expire_active, t.expire_waketime);
        }
        for l in &self.lis2dws[..self.lis2dw_used] {
            consider_slow(l.timer_active, l.waketime);
        }
        for c in &self.counters[..self.counter_used] {
            consider_slow(c.timer_active, c.waketime);
        }
        for b in &self.buttons[..self.buttons_used] {
            consider_slow(b.timer_active, b.waketime);
        }
        consider_slow(self.z_align.timer_active, self.z_align.waketime);
        consider_slow(self.fancheck.timer_active, self.fancheck.waketime);
        consider_slow(self.transparent.timer_active, self.transparent.waketime);

        self.next_slow_waketime = slow_earliest;

        let mut earliest = slow_earliest;
        for s in &self.steppers[..self.stepper_used] {
            if s.timer_active && time_is_before(s.waketime, earliest) {
                earliest = s.waketime;
            }
        }
        self.hw.set_next_timer(earliest);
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
        // periodic background tasks never starve, while keeping the USART2 RX ring near empty).
        for _ in 0..8 {
            while self.rx_len < RX_BUF_CAP {
                match self.hw.serial_rx_pop() {
                    Some(b) => {
                        self.rx_buf[self.rx_len] = b;
                        self.rx_len += 1;
                        did_work = true;
                    }
                    None => break,
                }
            }
            match check_frame(&mut self.need_sync, &self.rx_buf[..self.rx_len]) {
                FrameCheck::NeedMore => break,
                FrameCheck::Discard(n) => {
                    self.consume_rx(n);
                    did_work = true;
                }
                FrameCheck::Valid { seq, len } => {
                    did_work = true;
                    let mut payload = [0u8; MESSAGE_MAX];
                    let pay_len = len - MESSAGE_HEADER_SIZE - MESSAGE_TRAILER_SIZE;
                    payload[..pay_len].copy_from_slice(
                        &self.rx_buf[MESSAGE_HEADER_SIZE..MESSAGE_HEADER_SIZE + pay_len],
                    );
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

        if self.is_shutdown {
            if !did_work {
                self.hw.cpu_idle();
            }
            return;
        }

        // Emit deferred reports from timer-driven peripherals (IRQ-safe handoffs).
        for i in 0..self.analog_in_used {
            let pm = self.hw.disable_irqs();
            let rep = self.analog_ins[i].pending_report.take();
            self.hw.restore_irqs(pm);
            if let Some((oid, next_clock, val)) = rep {
                did_work = true;
                let mut m = MsgBuilder::new(resp::ANALOG_IN_STATE);
                m.push_u8(oid);
                m.push_u32(next_clock);
                m.push_u16(val);
                self.send_msg(&m);
            }
        }
        for i in 0..self.trsync_used {
            let pm = self.hw.disable_irqs();
            let rep = if self.trsyncs[i].pending_report {
                self.trsyncs[i].pending_report = false;
                Some(self.trsyncs[i])
            } else {
                None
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
        for i in 0..self.counter_used {
            let pm = self.hw.disable_irqs();
            let rep = self.counters[i].pending_report.take();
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
        for i in 0..self.buttons_used {
            let pm = self.hw.disable_irqs();
            let rep = if self.buttons[i].pending_send {
                self.buttons[i].pending_send = false;
                let oid = self.buttons[i].oid;
                let ack = self.buttons[i].ack_count;
                let n = self.buttons[i].unacked_len;
                let mut state_copy = [0u8; 8];
                state_copy[..n].copy_from_slice(&self.buttons[i].unacked[..n]);
                Some((oid, ack, state_copy, n))
            } else {
                None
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
        for i in 0..self.lis2dw_used {
            let pm = self.hw.disable_irqs();
            let need_poll = self.lis2dws[i].pending_poll;
            self.hw.restore_irqs(pm);
            if need_poll {
                did_work = true;
                let spi_idx = self.lis2dws[i].spi_idx as usize;
                if spi_idx < self.spi_used {
                    let spi = self.spis[spi_idx];
                    if let Some((oid, seq, pkt, n)) =
                        self.lis2dws[i].poll_sample(&mut self.hw, &spi)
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

        // Creality custom background tasks.
        let pm = self.hw.disable_irqs();
        let z_pending = self.z_align.pending_step_tick;
        self.hw.restore_irqs(pm);
        if z_pending {
            did_work = true;
            if let Some(report) = self.z_align.poll(&mut self.hw) {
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
        let pm = self.hw.disable_irqs();
        let fan_pending = self.fancheck.pending_sample;
        self.hw.restore_irqs(pm);
        if fan_pending {
            did_work = true;
            if let Some((oid, rpms)) = self.fancheck.poll(&mut self.hw) {
                let mut m = MsgBuilder::new(resp::FAN_STATUS);
                m.push_u8(oid);
                for rpm in rpms {
                    m.push_u32(rpm);
                }
                self.send_msg(&m);
            }
        }
        let pm = self.hw.disable_irqs();
        let transp_rep = self.transparent.take_reply().map(|(oid, slice)| {
            let mut copy = [0u8; 60];
            let n = slice.len().min(60);
            copy[..n].copy_from_slice(&slice[..n]);
            (oid, copy, n)
        });
        self.hw.restore_irqs(pm);
        if let Some((oid, copy, n)) = transp_rep {
            did_work = true;
            let mut m = MsgBuilder::new(resp::TRANSPARENT_RESPONSE);
            m.push_u8(oid);
            m.push_bytes(&copy[..n]);
            self.send_msg(&m);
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
        if self.prtouch_step.is_active() {
            let pm = self.hw.disable_irqs();
            let z_pos = self
                .lookup_oid(self.prtouch_step.oid_zstp, OidKind::Stepper)
                .map(|idx| self.steppers[idx].get_position())
                .unwrap_or(0);
            self.hw.restore_irqs(pm);
            self.prtouch_step.poll(&mut self.hw, z_pos);
        }
        if self.prtouch_apax.is_active() {
            let pm = self.hw.disable_irqs();
            let estp_spd = self
                .lookup_oid(self.prtouch_apax.oid_estp, OidKind::Stepper)
                .map(|idx| {
                    let s = &self.steppers[idx];
                    if s.count == 0 {
                        0
                    } else if self.hw.gpio_read_output(s.dir_pin) {
                        s.interval as i32
                    } else {
                        -(s.interval as i32)
                    }
                })
                .unwrap_or(0);
            self.hw.restore_irqs(pm);
            if let Some(pkt) = self.prtouch_apax.poll(&mut self.hw, &mut self.prtouch_pres, estp_spd)
            {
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

        if !did_work
            && !self.prtouch_pres.is_active()
            && !self.prtouch_step.is_active()
            && !self.prtouch_apax.is_active()
        {
            self.hw.cpu_idle();
        }
    }

    fn consume_rx(&mut self, n: usize) {
        let k = n.min(self.rx_len);
        self.rx_buf.copy_within(k..self.rx_len, 0);
        self.rx_len -= k;
    }

    fn dispatch_payload(&mut self, payload: &[u8]) {
        let mut pos = 0usize;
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
            if let Err(reason) = self.dispatch_one(msg_id, payload, &mut pos) {
                self.trigger_shutdown(reason);
                return;
            }
        }
        if !self.is_shutdown {
            let pm = self.hw.disable_irqs();
            self.rearm_hardware_timer();
            self.hw.restore_irqs(pm);
        }
    }

    fn dispatch_one(
        &mut self,
        msg_id: i32,
        buf: &[u8],
        pos: &mut usize,
    ) -> Result<(), ShutdownReason> {
        let parse_err = ShutdownReason::CommandParserError;
        match msg_id {
            cmd::IDENTIFY => {
                let offset = vlq_decode_u32(buf, pos).ok_or(parse_err)? as usize;
                let count = vlq_decode_u8(buf, pos).ok_or(parse_err)? as usize;
                let dict = self.profile.identify_zlib();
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
                if count > MAX_OIDS {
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
                let status = if self.profile.is_valid_gpio(pin) {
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
                if !self.profile.is_valid_gpio(pin) {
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
                if !self.profile.is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                if self.digital_out_used >= MAX_DIGITAL_OUTS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.digital_out_used;
                self.assign_oid(oid, OidKind::DigitalOut, idx as u8)?;
                self.digital_outs[idx].configure(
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
                self.digital_outs[idx].set_pwm_cycle(cycle_ticks)?;
            }
            cmd::UPDATE_DIGITAL_OUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let value = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::DigitalOut)?;
                self.digital_outs[idx].update_immediate(&mut self.hw, value != 0)?;
            }
            cmd::QUEUE_DIGITAL_OUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let on_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::DigitalOut)?;
                let pm = self.hw.disable_irqs();
                let res = self.digital_outs[idx].queue_update(&mut self.hw, clock, on_ticks);
                self.hw.restore_irqs(pm);
                res?;
            }

            // --- Stepper ---
            cmd::CONFIG_STEPPER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let step_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let dir_pin = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let invert_step = vlq_decode_i32(buf, pos).ok_or(parse_err)? as i8;
                let step_pulse_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if !self.profile.is_valid_gpio(step_pin) || !self.profile.is_valid_gpio(dir_pin) {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                if self.stepper_used >= MAX_STEPPERS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.stepper_used;
                self.assign_oid(oid, OidKind::Stepper, idx as u8)?;
                self.steppers[idx].configure(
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
                self.steppers[idx].set_next_dir(dir);
            }
            cmd::RESET_STEP_CLOCK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                let pm = self.hw.disable_irqs();
                let res = self.steppers[idx].reset_step_clock(clock);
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
                let res = self.steppers[idx].queue_step(
                    &mut self.hw,
                    &mut self.move_pool,
                    interval,
                    count,
                    add,
                );
                self.hw.restore_irqs(pm);
                res?;
            }
            cmd::STEPPER_GET_POSITION => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Stepper)?;
                let pm = self.hw.disable_irqs();
                let p = self.steppers[idx].get_position();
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
                self.steppers[idx].trsync_oid = Some(trsync_oid);
            }

            // --- Endstop & Trsync ---
            cmd::CONFIG_TRSYNC => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.trsync_used >= MAX_TRSYNCS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.trsync_used;
                self.assign_oid(oid, OidKind::Trsync, idx as u8)?;
                self.trsyncs[idx].configure(oid);
                self.trsync_used += 1;
            }
            cmd::TRSYNC_START => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let report_clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let report_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let expire_reason = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Trsync)?;
                let pm = self.hw.disable_irqs();
                self.trsyncs[idx].start(report_clock, report_ticks, expire_reason);
                self.hw.restore_irqs(pm);
            }
            cmd::TRSYNC_SET_TIMEOUT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Trsync)?;
                let pm = self.hw.disable_irqs();
                self.trsyncs[idx].set_timeout(clock);
                self.hw.restore_irqs(pm);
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
                self.trsyncs[idx].pending_report = false;
                let t = self.trsyncs[idx];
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
                if !self.profile.is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                if self.endstop_used >= MAX_ENDSTOPS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.endstop_used;
                self.assign_oid(oid, OidKind::Endstop, idx as u8)?;
                self.endstops[idx].configure(&mut self.hw, pin, pull_up);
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
                self.endstops[idx].home(
                    clock,
                    sample_ticks,
                    sample_count,
                    rest_ticks,
                    pin_value,
                    trsync_oid,
                    trigger_reason,
                );
                self.hw.restore_irqs(pm);
            }
            cmd::ENDSTOP_QUERY_STATE => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Endstop)?;
                let e = self.endstops[idx];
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
                if self.profile.adc_channel(pin).is_none() {
                    return Err(ShutdownReason::NotAValidAdcPin);
                }
                if self.analog_in_used >= MAX_ANALOG_INS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.analog_in_used;
                self.assign_oid(oid, OidKind::AnalogIn, idx as u8)?;
                self.analog_ins[idx].configure(&mut self.hw, oid, pin)?;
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
                self.analog_ins[idx].query(
                    clock,
                    sample_ticks,
                    sample_count,
                    rest_ticks,
                    min_value,
                    max_value,
                    range_check_count,
                );
                self.hw.restore_irqs(pm);
            }

            // --- SPI & LIS2DW ---
            cmd::CONFIG_SPI => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let cs_active_high = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if !self.profile.is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnOutputPin);
                }
                if self.spi_used >= MAX_SPIS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.spi_used;
                self.assign_oid(oid, OidKind::Spi, idx as u8)?;
                self.spis[idx].config_with_cs(&mut self.hw, pin, cs_active_high != 0);
                self.spi_used += 1;
            }
            cmd::CONFIG_SPI_WITHOUT_CS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.spi_used >= MAX_SPIS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.spi_used;
                self.assign_oid(oid, OidKind::Spi, idx as u8)?;
                self.spis[idx].config_without_cs();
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
                self.spis[idx].set_software_bus(&mut self.hw, miso, mosi, sclk, mode, rate)?;
            }
            cmd::SPI_SET_BUS => {
                let _oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _bus = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _mode = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _rate = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                return Err(ShutdownReason::InvalidSpiConfig);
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
                let spi = self.spis[idx];
                spi.transfer(&mut self.hw, &mut tmp[..n], false);
            }
            cmd::SPI_TRANSFER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let data = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Spi)?;
                let mut tmp = [0u8; 48];
                let n = data.len().min(tmp.len());
                tmp[..n].copy_from_slice(&data[..n]);
                let spi = self.spis[idx];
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
                if self.lis2dw_used >= MAX_LIS2DWS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.lis2dw_used;
                self.assign_oid(oid, OidKind::Lis2dw, idx as u8)?;
                self.lis2dws[idx].configure(oid, spi_idx as u8);
                self.lis2dw_used += 1;
            }
            cmd::QUERY_LIS2DW => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let rest_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Lis2dw)?;
                if rest_ticks != 0 {
                    let pm = self.hw.disable_irqs();
                    self.lis2dws[idx].start_query(clock, rest_ticks);
                    self.hw.restore_irqs(pm);
                } else {
                    let pm = self.hw.disable_irqs();
                    self.lis2dws[idx].timer_active = false;
                    self.lis2dws[idx].pending_poll = false;
                    self.hw.restore_irqs(pm);
                    let spi = self.spis[self.lis2dws[idx].spi_idx as usize];
                    let (t1, dt, seq, buffered, fifo, limit, flush) =
                        self.lis2dws[idx].query_status(&mut self.hw, &spi, true);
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
                let spi = self.spis[self.lis2dws[idx].spi_idx as usize];
                let (t1, dt, seq, buffered, fifo, limit, _) =
                    self.lis2dws[idx].query_status(&mut self.hw, &spi, false);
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
                if !self.profile.is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                if self.counter_used >= MAX_COUNTERS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.counter_used;
                self.assign_oid(oid, OidKind::Counter, idx as u8)?;
                self.counters[idx].configure(&mut self.hw, oid, pin, pull_up);
                self.counter_used += 1;
            }
            cmd::QUERY_COUNTER => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let poll_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let sample_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Counter)?;
                let pm = self.hw.disable_irqs();
                self.counters[idx].query(clock, poll_ticks, sample_ticks);
                self.hw.restore_irqs(pm);
            }
            cmd::CONFIG_BUTTONS => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let button_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                if self.buttons_used >= MAX_BUTTONS_GROUPS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.buttons_used;
                self.assign_oid(oid, OidKind::Buttons, idx as u8)?;
                self.buttons[idx].configure(oid, button_count)?;
                self.buttons_used += 1;
            }
            cmd::BUTTONS_ADD => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let bpos = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let pull_up = vlq_decode_i32(buf, pos).ok_or(parse_err)? as i8;
                if !self.profile.is_valid_gpio(pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                let idx = self.lookup_oid(oid, OidKind::Buttons)?;
                self.buttons[idx].add(&mut self.hw, bpos, pin, pull_up)?;
            }
            cmd::BUTTONS_QUERY => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let clock = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let rest_ticks = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let retransmit_count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let invert = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Buttons)?;
                let pm = self.hw.disable_irqs();
                let res = self.buttons[idx].query(clock, rest_ticks, retransmit_count, invert);
                self.hw.restore_irqs(pm);
                res?;
            }
            cmd::BUTTONS_ACK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let count = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = self.lookup_oid(oid, OidKind::Buttons)?;
                let pm = self.hw.disable_irqs();
                self.buttons[idx].ack(count);
                self.hw.restore_irqs(pm);
            }

            // --- TMC Single-Wire UART (K2 F021 Z TMC2208 on PC1) ---
            cmd::CONFIG_TMCUART => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let rx_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let pull_up = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let tx_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let bit_time = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                if !self.profile.is_valid_gpio(rx_pin) || !self.profile.is_valid_gpio(tx_pin) {
                    return Err(ShutdownReason::NotAnInputPin);
                }
                if self.tmcuart_used >= MAX_TMCUARTS {
                    return Err(ShutdownReason::AllocChunkFailed);
                }
                let idx = self.tmcuart_used;
                self.assign_oid(oid, OidKind::TmcUart, idx as u8)?;
                self.tmcuarts[idx].configure(&mut self.hw, rx_pin, pull_up, tx_pin, bit_time);
                self.tmcuart_used += 1;
            }
            cmd::TMCUART_SEND => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let write = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let read = vlq_decode_u8(buf, pos).ok_or(parse_err)? as usize;
                let idx = self.lookup_oid(oid, OidKind::TmcUart)?;
                let tmc = self.tmcuarts[idx];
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
                self.assign_oid(oid, OidKind::ZAlign, 0)?;
                self.z_align.config(oid);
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
                self.z_align.add_axis(
                    &mut self.hw,
                    z_indx,
                    zs_pin,
                    zd_pin,
                    zd_up,
                    zes_pin,
                    zes_untrig,
                )?;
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
                let res = self.z_align.query_z_align(
                    &mut self.hw,
                    enable,
                    quick_speed,
                    slow_speed,
                    rising_dist,
                    filter_cnt,
                    safe_dist,
                );
                self.hw.restore_irqs(pm);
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
                self.z_align.force_stop(&mut self.hw);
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
                let res = self.z_align.query_finetuning(
                    &mut self.hw,
                    enable,
                    speed,
                    max_dist,
                    filter_cnt,
                );
                self.hw.restore_irqs(pm);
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
                self.assign_oid(oid, OidKind::FanCheck, 0)?;
                self.fancheck.config(&mut self.hw, oid, fan_num, pairs)?;
            }
            cmd::QUERY_FANCHECK => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let which_fan = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::FanCheck)?;
                let pm = self.hw.disable_irqs();
                let res = self.fancheck.query(&mut self.hw, which_fan);
                self.hw.restore_irqs(pm);
                res?;
            }

            // --- Creality: Transparent RS485 Bridge ---
            cmd::CONFIG_TRANSPARENT => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                self.assign_oid(oid, OidKind::Transparent, 0)?;
                self.transparent.config(&mut self.hw, self.profile, oid)?;
            }
            cmd::TRANSPARENT_SEND => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let write = vlq_decode_bytes(buf, pos).ok_or(parse_err)?;
                let timeout_ms = vlq_decode_u32(buf, pos).ok_or(parse_err)?;
                let _ = self.lookup_oid(oid, OidKind::Transparent)?;
                let pm = self.hw.disable_irqs();
                let res = self.transparent.start_send(&mut self.hw, write, timeout_ms);
                self.hw.restore_irqs(pm);
                res?;
            }

            // --- Creality: PRTouch (Pres, Step, Apax) ---
            cmd::CONFIG_PRTOUCH_PRES => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let idx = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let swp_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let clk_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
                let sdo_pin = vlq_decode_u32(buf, pos).ok_or(parse_err)? as u8;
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
                m.push_u8(self.prtouch_pres.tri_chxs);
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
                self.assign_oid(oid, OidKind::PrtouchStep, 0)?;
                self.prtouch_step
                    .config(&mut self.hw, oid, oid_xstp, oid_ystp, oid_zstp, swp_pin);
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
                self.prtouch_step.start(&mut self.hw, aqc_tick);
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::STOP_PRTOUCH_STEP => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                let swp_state = self.prtouch_step.stop(&mut self.hw);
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
                let (sent, tbuf, tlen, dbuf, dlen) =
                    self.prtouch_step.read_slice(idx as usize, len as usize);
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
                let cx = self
                    .lookup_oid(self.prtouch_step.oid_xstp, OidKind::Stepper)
                    .map(|i| self.steppers[i].remaining_count())
                    .unwrap_or(0);
                let cy = self
                    .lookup_oid(self.prtouch_step.oid_ystp, OidKind::Stepper)
                    .map(|i| self.steppers[i].remaining_count())
                    .unwrap_or(0);
                let cz = self
                    .lookup_oid(self.prtouch_step.oid_zstp, OidKind::Stepper)
                    .map(|i| self.steppers[i].remaining_count())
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
                self.assign_oid(oid, OidKind::PrtouchApax, 0)?;
                self.prtouch_apax.config(oid, oid_estp);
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
                self.prtouch_apax.start(&mut self.hw, cfg_regs, acq_tick);
                let mut m = MsgBuilder::new(resp::ACK_PRTOUCH);
                m.push_u8(oid);
                m.push_u8(0);
                m.push_u32(0);
                m.push_u32(0);
                self.send_msg(&m);
            }
            cmd::STOP_PRTOUCH_APAX => {
                let oid = vlq_decode_u8(buf, pos).ok_or(parse_err)?;
                self.prtouch_apax.stop();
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
        Ok(())
    }
}
