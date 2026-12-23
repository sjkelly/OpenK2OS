//! Standard Klipper peripherals implemented zero-alloc for `k2mcu-core`:
//! `DigitalOut` (software PWM + `max_duration`), `AnalogIn` (oversampling + hard shutdown),
//! `Endstop`, `Trsync`, `SpiDev` (software SPI), `Lis2dw`, `Counter`, and `Buttons`.

use crate::board::{BoardProfile, CLOCK_FREQ_HZ};
use crate::hal::{time_is_after_or_eq, time_is_before, McuHardware};
use crate::proto::ShutdownReason;

// ============================================================================
// 1. DigitalOut (Software PWM + Hardware `max_duration` & Shutdown Default)
// ============================================================================

pub const MAX_DIGITAL_OUTS: usize = 24;
const DO_QUEUE_CAP: usize = 8;

#[derive(Debug, Clone, Copy, Default)]
struct DoUpdate {
    clock: u32,
    on_ticks: u32,
}

#[derive(Debug, Clone, Copy)]
pub struct DigitalOut {
    pub active: bool,
    pub pin: u8,
    pub default_value: bool,
    pub max_duration: u32,
    pub cycle_ticks: u32,
    pub on_ticks: u32,
    pub current_state: bool,
    pub hw_pwm: bool,
    pub timer_active: bool,
    pub waketime: u32,
    pub end_time: u32,
    pub pwm_high_phase: bool,
    queue: [DoUpdate; DO_QUEUE_CAP],
    q_head: usize,
    q_len: usize,
}

impl DigitalOut {
    pub const fn empty() -> Self {
        Self {
            active: false,
            pin: 0,
            default_value: false,
            max_duration: 0,
            cycle_ticks: 0,
            on_ticks: 0,
            current_state: false,
            hw_pwm: false,
            timer_active: false,
            waketime: 0,
            end_time: 0,
            pwm_high_phase: false,
            queue: [DoUpdate {
                clock: 0,
                on_ticks: 0,
            }; DO_QUEUE_CAP],
            q_head: 0,
            q_len: 0,
        }
    }

    pub fn configure<H: McuHardware>(
        &mut self,
        hw: &mut H,
        pin: u8,
        value: bool,
        default_value: bool,
        max_duration: u32,
    ) {
        *self = Self::empty();
        self.active = true;
        self.pin = pin;
        self.default_value = default_value;
        self.max_duration = max_duration;
        self.current_state = value;
        hw.gpio_config_output(pin, value);
    }

    pub fn set_pwm_cycle<H: McuHardware>(
        &mut self,
        hw: &mut H,
        cycle_ticks: u32,
    ) -> Result<(), ShutdownReason> {
        if self.q_len > 0 {
            return Err(ShutdownReason::SoftPwmCycleWhilePending);
        }
        self.cycle_ticks = cycle_ticks;
        if cycle_ticks >= 2 && self.max_duration == 0 {
            self.hw_pwm = hw.hw_pwm_attach(self.pin, cycle_ticks, self.current_state);
        } else if self.hw_pwm {
            hw.hw_pwm_detach(self.pin);
            hw.gpio_config_output(self.pin, self.current_state);
            self.hw_pwm = false;
        }
        Ok(())
    }

    pub fn update_immediate<H: McuHardware>(
        &mut self,
        hw: &mut H,
        value: bool,
    ) -> Result<(), ShutdownReason> {
        if self.q_len > 0 || self.timer_active {
            return Err(ShutdownReason::UpdateDigitalOutActiveQueue);
        }
        self.current_state = value;
        if self.hw_pwm {
            let on = if value { self.cycle_ticks } else { 0 };
            self.on_ticks = on;
            hw.hw_pwm_set_duty(self.pin, on, self.cycle_ticks);
        } else {
            hw.gpio_write(self.pin, value);
        }
        Ok(())
    }

    pub fn queue_update<H: McuHardware>(
        &mut self,
        hw: &mut H,
        clock: u32,
        on_ticks: u32,
    ) -> Result<(), ShutdownReason> {
        if self.q_len >= DO_QUEUE_CAP {
            return Err(ShutdownReason::MoveQueueOverflow);
        }
        let slot = (self.q_head + self.q_len) % DO_QUEUE_CAP;
        self.queue[slot] = DoUpdate { clock, on_ticks };
        self.q_len += 1;
        if !self.timer_active || time_is_before(clock, self.waketime) {
            self.waketime = clock;
            self.timer_active = true;
            let _ = hw;
        }
        Ok(())
    }

    pub fn apply_shutdown<H: McuHardware>(&mut self, hw: &mut H) {
        if self.active {
            self.timer_active = false;
            self.q_len = 0;
            self.on_ticks = 0;
            self.current_state = self.default_value;
            if self.hw_pwm {
                hw.hw_pwm_detach(self.pin);
                hw.gpio_config_output(self.pin, self.default_value);
                self.hw_pwm = false;
            } else {
                hw.gpio_write(self.pin, self.default_value);
            }
        }
    }

    pub fn on_timer<H: McuHardware>(&mut self, hw: &mut H) -> Result<(), ShutdownReason> {
        if !self.timer_active {
            return Ok(());
        }
        let now = hw.clock_ticks();

        // Check if a queued update is due now.
        if self.q_len > 0 && time_is_after_or_eq(now, self.queue[self.q_head].clock) {
            let upd = self.queue[self.q_head];
            self.q_head = (self.q_head + 1) % DO_QUEUE_CAP;
            self.q_len -= 1;

            self.on_ticks = upd.on_ticks;
            let active_state = if self.cycle_ticks == 0 {
                upd.on_ticks != 0
            } else {
                upd.on_ticks > 0
            };
            self.current_state = active_state;
            if self.hw_pwm {
                hw.hw_pwm_set_duty(self.pin, upd.on_ticks, self.cycle_ticks);
            } else {
                hw.gpio_write(self.pin, active_state);
            }

            // Track `max_duration` whenever driven away from `default_value`.
            let non_default = if self.cycle_ticks == 0 {
                active_state != self.default_value
            } else if self.default_value {
                upd.on_ticks < self.cycle_ticks
            } else {
                upd.on_ticks > 0
            };
            if self.max_duration != 0 && non_default {
                let mut end = upd.clock.wrapping_add(self.max_duration);
                if end == 0 {
                    end = 1;
                }
                self.end_time = end;
            } else {
                self.end_time = 0;
            }

            // Hardware timer owns the carrier wave: ZERO periodic software PWM wakeups!
            if self.hw_pwm {
                if let Some(next_t) = self.next_non_pwm_wakeup() {
                    self.waketime = next_t;
                } else {
                    self.timer_active = false;
                }
                return Ok(());
            }

            if self.cycle_ticks > 0 && upd.on_ticks > 0 && upd.on_ticks < self.cycle_ticks {
                self.pwm_high_phase = true;
                let next_edge = upd.clock.wrapping_add(upd.on_ticks);
                self.waketime = self.clamp_next_wakeup(next_edge);
                return Ok(());
            }

            // Pure high or pure low: schedule next queued update or max_duration expiry.
            if let Some(next_t) = self.next_non_pwm_wakeup() {
                self.waketime = next_t;
            } else {
                self.timer_active = false;
            }
            return Ok(());
        }

        // Check `max_duration` expiry.
        if self.max_duration != 0 && self.end_time != 0 && time_is_after_or_eq(now, self.end_time) {
            // Only fault if no new update arrived before end_time.
            let non_default = if self.cycle_ticks == 0 {
                self.current_state != self.default_value
            } else if self.default_value {
                self.on_ticks < self.cycle_ticks
            } else {
                self.on_ticks > 0
            };
            if non_default {
                self.apply_shutdown(hw);
                return Err(ShutdownReason::DigitalOutExceedMaxDuration);
            }
        }

        // Software PWM toggle step.
        if self.cycle_ticks > 0 && self.on_ticks > 0 && self.on_ticks < self.cycle_ticks {
            if self.pwm_high_phase {
                self.pwm_high_phase = false;
                self.current_state = false;
                hw.gpio_write(self.pin, false);
                let off_ticks = self.cycle_ticks.saturating_sub(self.on_ticks);
                self.waketime = self.clamp_next_wakeup(self.waketime.wrapping_add(off_ticks));
            } else {
                self.pwm_high_phase = true;
                self.current_state = true;
                hw.gpio_write(self.pin, true);
                self.waketime = self.clamp_next_wakeup(self.waketime.wrapping_add(self.on_ticks));
            }
            return Ok(());
        }

        if let Some(next_t) = self.next_non_pwm_wakeup() {
            self.waketime = next_t;
        } else {
            self.timer_active = false;
        }
        Ok(())
    }

    fn next_non_pwm_wakeup(&self) -> Option<u32> {
        let q_next = if self.q_len > 0 {
            Some(self.queue[self.q_head].clock)
        } else {
            None
        };
        let end_next = if self.max_duration != 0 && self.end_time != 0 {
            Some(self.end_time)
        } else {
            None
        };
        match (q_next, end_next) {
            (Some(a), Some(b)) => Some(if time_is_before(a, b) { a } else { b }),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    fn clamp_next_wakeup(&self, pwm_next: u32) -> u32 {
        if let Some(other) = self.next_non_pwm_wakeup() {
            if time_is_before(other, pwm_next) {
                return other;
            }
        }
        pwm_next
    }
}

// ============================================================================
// 2. AnalogIn (Oversampling + Hard Shutdown on Range Fault)
// ============================================================================

pub const MAX_ANALOG_INS: usize = 8;
const ADC_SAMPLE_DELAY_TICKS: u32 = 3_600; // 30 us @ 120 MHz (> 25.2 us for 239.5-cycle conv @ 10 MHz ADCCLK)

#[derive(Debug, Clone, Copy)]
pub struct AnalogIn {
    pub active: bool,
    pub oid: u8,
    pub pin: u8,
    pub timer_active: bool,
    pub waketime: u32,
    pub next_begin_time: u32,
    pub rest_ticks: u32,
    pub sample_ticks: u32,
    pub sample_count: u8,
    pub samples_taken: u8,
    pub value_acc: u16,
    pub min_value: u16,
    pub max_value: u16,
    pub range_check_count: u8,
    pub invalid_count: u8,
    pub conv_started: bool,
    pub pending_report: Option<(u8, u32, u16)>,
}

impl AnalogIn {
    pub const fn empty() -> Self {
        Self {
            active: false,
            oid: 0,
            pin: 0,
            timer_active: false,
            waketime: 0,
            next_begin_time: 0,
            rest_ticks: 0,
            sample_ticks: 0,
            sample_count: 0,
            samples_taken: 0,
            value_acc: 0,
            min_value: 0,
            max_value: 0,
            range_check_count: 0,
            invalid_count: 0,
            conv_started: false,
            pending_report: None,
        }
    }

    pub fn configure<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        pin: u8,
    ) -> Result<(), ShutdownReason> {
        if !hw.adc_setup(pin) {
            return Err(ShutdownReason::NotAValidAdcPin);
        }
        *self = Self::empty();
        self.active = true;
        self.oid = oid;
        self.pin = pin;
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    pub fn query(
        &mut self,
        clock: u32,
        sample_ticks: u32,
        sample_count: u8,
        rest_ticks: u32,
        min_value: u16,
        max_value: u16,
        range_check_count: u8,
    ) {
        self.sample_ticks = sample_ticks;
        self.sample_count = sample_count.max(1);
        self.rest_ticks = rest_ticks;
        self.min_value = min_value;
        self.max_value = max_value;
        self.range_check_count = range_check_count;
        self.samples_taken = 0;
        self.value_acc = 0;
        self.invalid_count = 0;
        self.conv_started = false;
        self.pending_report = None;
        if rest_ticks == 0 {
            self.timer_active = false;
        } else {
            self.next_begin_time = clock;
            self.waketime = clock;
            self.timer_active = true;
        }
    }

    pub fn on_timer<H: McuHardware>(&mut self, hw: &mut H) -> Result<(), ShutdownReason> {
        if !self.timer_active {
            return Ok(());
        }
        if !self.conv_started {
            if !hw.adc_start_sample(self.pin) {
                self.waketime = hw.clock_ticks().wrapping_add(ADC_SAMPLE_DELAY_TICKS);
                return Ok(());
            }
            self.conv_started = true;
            self.waketime = hw.clock_ticks().wrapping_add(ADC_SAMPLE_DELAY_TICKS);
            return Ok(());
        }

        let Some(raw) = hw.adc_poll_sample() else {
            self.waketime = hw.clock_ticks().wrapping_add(ADC_SAMPLE_DELAY_TICKS);
            return Ok(());
        };
        self.conv_started = false;
        self.value_acc = self.value_acc.saturating_add(raw);
        self.samples_taken += 1;

        if self.samples_taken < self.sample_count {
            self.waketime = hw.clock_ticks().wrapping_add(self.sample_ticks);
            return Ok(());
        }

        let sum = self.value_acc;
        self.samples_taken = 0;
        self.value_acc = 0;

        // Hard thermal safety: unlike stock Creality's non-halting `fakeshutdown`, trigger a real
        // MCU `shutdown(AdcOutOfRange)` cutting all heaters immediately after `range_check_count`.
        if sum < self.min_value || sum > self.max_value {
            self.invalid_count = self.invalid_count.saturating_add(1);
            if self.invalid_count >= self.range_check_count {
                self.timer_active = false;
                return Err(ShutdownReason::AdcOutOfRange);
            }
        } else {
            self.invalid_count = 0;
        }

        self.next_begin_time = self.next_begin_time.wrapping_add(self.rest_ticks);
        self.waketime = self.next_begin_time;
        self.pending_report = Some((self.oid, self.next_begin_time, sum));
        Ok(())
    }
}

// ============================================================================
// 3. Trsync & Endstop (`config_trsync`, `config_endstop`, `endstop_home`)
// ============================================================================

pub const MAX_TRSYNCS: usize = 4;
pub const MAX_ENDSTOPS: usize = 8;

#[derive(Debug, Clone, Copy)]
pub struct Trsync {
    pub active: bool,
    pub oid: u8,
    pub can_trigger: bool,
    pub trigger_reason: u8,
    pub expire_reason: u8,
    pub report_active: bool,
    pub report_waketime: u32,
    pub report_ticks: u32,
    pub expire_active: bool,
    pub expire_waketime: u32,
    pub pending_report: bool,
    pub last_report_clock: u32,
}

impl Trsync {
    pub const fn empty() -> Self {
        Self {
            active: false,
            oid: 0,
            can_trigger: false,
            trigger_reason: 0,
            expire_reason: 0,
            report_active: false,
            report_waketime: 0,
            report_ticks: 0,
            expire_active: false,
            expire_waketime: 0,
            pending_report: false,
            last_report_clock: 0,
        }
    }

    pub fn configure(&mut self, oid: u8) {
        *self = Self::empty();
        self.active = true;
        self.oid = oid;
    }

    pub fn start(&mut self, report_clock: u32, report_ticks: u32, expire_reason: u8) {
        self.can_trigger = true;
        self.trigger_reason = 0;
        self.expire_reason = expire_reason;
        self.report_ticks = report_ticks;
        self.report_waketime = report_clock;
        self.report_active = report_ticks != 0;
        self.expire_active = false;
        self.pending_report = false;
    }

    pub fn set_timeout(&mut self, clock: u32) {
        if self.can_trigger {
            self.expire_waketime = clock;
            self.expire_active = true;
        }
    }

    /// Trigger this trsync. Returns `true` if this was the first trigger (should stop bound steppers).
    pub fn trigger(&mut self, now: u32, reason: u8) -> bool {
        if !self.can_trigger {
            return false;
        }
        self.can_trigger = false;
        self.trigger_reason = reason;
        self.report_active = false;
        self.expire_active = false;
        self.last_report_clock = now;
        self.pending_report = true;
        true
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Endstop {
    pub active: bool,
    pub pin: u8,
    pub homing: bool,
    pub pin_value: bool,
    pub trsync_oid: u8,
    pub trigger_reason: u8,
    pub sample_ticks: u32,
    pub sample_count: u8,
    pub samples_left: u8,
    pub rest_ticks: u32,
    pub nextwake: u32,
    pub timer_active: bool,
    pub waketime: u32,
}

impl Endstop {
    pub const fn empty() -> Self {
        Self {
            active: false,
            pin: 0,
            homing: false,
            pin_value: false,
            trsync_oid: 0,
            trigger_reason: 0,
            sample_ticks: 0,
            sample_count: 0,
            samples_left: 0,
            rest_ticks: 0,
            nextwake: 0,
            timer_active: false,
            waketime: 0,
        }
    }

    pub fn configure<H: McuHardware>(&mut self, hw: &mut H, pin: u8, pull_up: i8) {
        *self = Self::empty();
        self.active = true;
        self.pin = pin;
        hw.gpio_config_input(pin, pull_up);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn home(
        &mut self,
        clock: u32,
        sample_ticks: u32,
        sample_count: u8,
        rest_ticks: u32,
        pin_value: u8,
        trsync_oid: u8,
        trigger_reason: u8,
    ) {
        if sample_count == 0 {
            self.homing = false;
            self.timer_active = false;
            return;
        }
        self.homing = true;
        self.pin_value = pin_value != 0;
        self.trsync_oid = trsync_oid;
        self.trigger_reason = trigger_reason;
        self.sample_ticks = sample_ticks;
        self.sample_count = sample_count;
        self.samples_left = sample_count;
        self.rest_ticks = rest_ticks;
        self.nextwake = clock;
        self.waketime = clock;
        self.timer_active = true;
    }

    /// Returns `Some((trsync_oid, trigger_reason))` when debounced endstop triggers.
    pub fn on_timer<H: McuHardware>(&mut self, hw: &mut H) -> Option<(u8, u8)> {
        if !self.timer_active || !self.homing {
            self.timer_active = false;
            return None;
        }
        let val = hw.gpio_read_input(self.pin);
        if val != self.pin_value {
            // Not triggered: reset debounce counter and wait `rest_ticks`.
            self.samples_left = self.sample_count;
            self.nextwake = self.nextwake.wrapping_add(self.rest_ticks);
            self.waketime = self.nextwake;
            return None;
        }
        if self.samples_left <= 1 {
            self.homing = false;
            self.timer_active = false;
            return Some((self.trsync_oid, self.trigger_reason));
        }
        self.samples_left -= 1;
        self.waketime = hw.clock_ticks().wrapping_add(self.sample_ticks);
        None
    }
}

// ============================================================================
// 4. Software SPI & LIS2DW 1600 Hz Accelerometer
// ============================================================================

pub const MAX_SPIS: usize = 4;
pub const MAX_LIS2DWS: usize = 2;

#[derive(Debug, Clone, Copy)]
pub struct SpiDev {
    pub active: bool,
    pub has_cs: bool,
    pub cs_pin: u8,
    pub cs_active_high: bool,
    pub sw_configured: bool,
    pub hw_bus: Option<u8>,
    pub miso_pin: u8,
    pub mosi_pin: u8,
    pub sclk_pin: u8,
    pub mode: u8,
    pub half_bit_ticks: u32,
}

impl SpiDev {
    pub const fn empty() -> Self {
        Self {
            active: false,
            has_cs: false,
            cs_pin: 0,
            cs_active_high: false,
            sw_configured: false,
            hw_bus: None,
            miso_pin: 0,
            mosi_pin: 0,
            sclk_pin: 0,
            mode: 0,
            half_bit_ticks: 0,
        }
    }

    pub fn config_with_cs<H: McuHardware>(&mut self, hw: &mut H, cs_pin: u8, cs_active_high: bool) {
        *self = Self::empty();
        self.active = true;
        self.has_cs = true;
        self.cs_pin = cs_pin;
        self.cs_active_high = cs_active_high;
        hw.gpio_config_output(cs_pin, !cs_active_high);
    }

    pub fn config_without_cs(&mut self) {
        *self = Self::empty();
        self.active = true;
    }

    pub fn set_hardware_bus<H: McuHardware>(
        &mut self,
        hw: &mut H,
        bus: u8,
        mode: u8,
        rate: u32,
    ) -> Result<(), ShutdownReason> {
        if mode > 3 || !hw.spi_hw_configure_bus(bus, mode, rate) {
            return Err(ShutdownReason::InvalidSpiConfig);
        }
        self.sw_configured = true;
        self.hw_bus = Some(bus);
        self.mode = mode;
        Ok(())
    }

    pub fn set_software_bus<H: McuHardware>(
        &mut self,
        hw: &mut H,
        miso_pin: u8,
        mosi_pin: u8,
        sclk_pin: u8,
        mode: u8,
        rate: u32,
    ) -> Result<(), ShutdownReason> {
        if mode > 3 {
            return Err(ShutdownReason::InvalidSpiConfig);
        }
        self.sw_configured = true;
        self.miso_pin = miso_pin;
        self.mosi_pin = mosi_pin;
        self.sclk_pin = sclk_pin;
        self.mode = mode;
        // Transparently promote matching pins (e.g. nozzle_mcu PA5/PA6/PA7 -> SPI0) to hardware SPI!
        if let Some(bus) = hw.spi_hw_configure(miso_pin, mosi_pin, sclk_pin, mode, rate) {
            self.hw_bus = Some(bus);
            self.half_bit_ticks = 0;
            return Ok(());
        }
        self.hw_bus = None;
        let cpol = (mode & 2) != 0;
        hw.gpio_config_input(miso_pin, 0);
        hw.gpio_config_output(mosi_pin, false);
        hw.gpio_config_output(sclk_pin, cpol);
        let rate_clamped = rate.max(10_000);
        self.half_bit_ticks = (120_000_000 / (2 * rate_clamped)).max(2);
        Ok(())
    }

    pub fn transfer<H: McuHardware>(&self, hw: &mut H, data: &mut [u8], receive: bool) {
        if !self.sw_configured {
            return;
        }
        if let Some(bus) = self.hw_bus {
            // Enable SPI peripheral clock BEFORE CS asserts so Mode-3 CPOL=1 SCK idles HIGH first!
            hw.spi_hw_set_active(bus, true);
            if self.has_cs {
                hw.gpio_write(self.cs_pin, self.cs_active_high);
            }
            hw.spi_hw_transfer(bus, data, receive);
            if self.has_cs {
                hw.gpio_write(self.cs_pin, !self.cs_active_high);
            }
            hw.spi_hw_set_active(bus, false);
            return;
        }
        if self.has_cs {
            hw.gpio_write(self.cs_pin, self.cs_active_high);
        }
        let cpol = (self.mode & 2) != 0;
        let cpha = (self.mode & 1) != 0;
        let dly = self.half_bit_ticks.max(2);

        for byte in data.iter_mut() {
            let out_b = *byte;
            let mut in_b = 0u8;
            for bit in (0..8).rev() {
                let mosi = ((out_b >> bit) & 1) != 0;
                if !cpha {
                    hw.gpio_write(self.mosi_pin, mosi);
                    hw.delay_ticks(dly);
                    hw.gpio_write(self.sclk_pin, !cpol);
                    if receive {
                        in_b = (in_b << 1) | (hw.gpio_read_input(self.miso_pin) as u8);
                    }
                    hw.delay_ticks(dly);
                    hw.gpio_write(self.sclk_pin, cpol);
                } else {
                    hw.gpio_write(self.sclk_pin, !cpol);
                    hw.gpio_write(self.mosi_pin, mosi);
                    hw.delay_ticks(dly);
                    hw.gpio_write(self.sclk_pin, cpol);
                    if receive {
                        in_b = (in_b << 1) | (hw.gpio_read_input(self.miso_pin) as u8);
                    }
                    hw.delay_ticks(dly);
                }
            }
            if receive {
                *byte = in_b;
            }
        }
        if self.has_cs {
            hw.gpio_write(self.cs_pin, !self.cs_active_high);
        }
    }
}

pub const LIS2DW_PKT_BYTES: usize = 48; // 8 samples * 6 bytes/sample

#[derive(Debug, Clone, Copy)]
pub struct Lis2dw {
    pub active: bool,
    pub oid: u8,
    pub spi_idx: u8,
    pub timer_active: bool,
    pub waketime: u32,
    pub rest_ticks: u32,
    pub sequence: u16,
    pub limit_count: u16,
    pub data_count: usize,
    pub data: [u8; LIS2DW_PKT_BYTES],
    pub pending_poll: bool,
}

impl Lis2dw {
    pub const fn empty() -> Self {
        Self {
            active: false,
            oid: 0,
            spi_idx: 0,
            timer_active: false,
            waketime: 0,
            rest_ticks: 0,
            sequence: 0,
            limit_count: 0,
            data_count: 0,
            data: [0; LIS2DW_PKT_BYTES],
            pending_poll: false,
        }
    }

    pub fn configure(&mut self, oid: u8, spi_idx: u8) {
        *self = Self::empty();
        self.active = true;
        self.oid = oid;
        self.spi_idx = spi_idx;
    }

    pub fn start_query(&mut self, clock: u32, rest_ticks: u32) {
        self.rest_ticks = rest_ticks;
        self.sequence = 0;
        self.limit_count = 0;
        self.data_count = 0;
        self.pending_poll = false;
        self.waketime = clock;
        self.timer_active = true;
    }

    pub fn on_timer(&mut self) {
        if !self.timer_active {
            return;
        }
        self.waketime = self.waketime.wrapping_add(self.rest_ticks);
        self.pending_poll = true;
    }

    /// Drain one FIFO sample from LIS2DW over `spi`. Returns `Some((oid, seq, data_slice))` when a
    /// full 48-byte block is ready.
    pub fn poll_sample<H: McuHardware>(
        &mut self,
        hw: &mut H,
        spi: &SpiDev,
    ) -> Option<(u8, u16, [u8; LIS2DW_PKT_BYTES], usize)> {
        if !self.pending_poll {
            return None;
        }
        self.pending_poll = false;

        // Read FIFO_SAMPLES (`0x2F | 0x80 = 0xAF`): bits [5:0] hold 0..=32 queued samples.
        let mut status_msg = [0xAFu8, 0x00];
        spi.transfer(hw, &mut status_msg, true);
        let mut fifo = (status_msg[1] & 0x3F) as usize;
        if fifo == 0 {
            return None;
        }
        if fifo >= 31 {
            self.limit_count = self.limit_count.saturating_add(1);
        }

        // Drain up to a full 8-sample (48-byte) packet per poll (matching Klipper `sensor_lis2dw.c`).
        while fifo > 0 {
            let mut msg = [0xA8u8, 0, 0, 0, 0, 0, 0];
            spi.transfer(hw, &mut msg, true);
            fifo -= 1;
            if self.data_count + 6 <= LIS2DW_PKT_BYTES {
                self.data[self.data_count..self.data_count + 6].copy_from_slice(&msg[1..7]);
                self.data_count += 6;
            }
            if self.data_count >= LIS2DW_PKT_BYTES {
                let pkt = self.data;
                let seq = self.sequence;
                self.sequence = self.sequence.wrapping_add(1);
                self.data_count = 0;
                if fifo > 0 {
                    self.pending_poll = true;
                }
                return Some((self.oid, seq, pkt, LIS2DW_PKT_BYTES));
            }
        }
        None
    }

    /// Stop streaming (`query_lis2dw` with `rest_ticks == 0`) or handle `query_lis2dw_status`.
    pub fn query_status<H: McuHardware>(
        &mut self,
        hw: &mut H,
        spi: &SpiDev,
        stop_fifo: bool,
    ) -> (u32, u32, u16, u8, u8, u16, Option<(u16, [u8; LIS2DW_PKT_BYTES], usize)>) {
        if stop_fifo {
            self.timer_active = false;
            self.pending_poll = false;
        }
        let t1 = hw.clock_ticks();
        if stop_fifo {
            // Stop FIFO: write FIFO_CTRL (`0x2E`) = `0x00` (bypass mode).
            let mut stop_cmd = [0x2Eu8, 0x00];
            spi.transfer(hw, &mut stop_cmd, false);
        }
        let t2 = hw.clock_ticks();
        let mut st_msg = [0xAFu8, 0x00];
        spi.transfer(hw, &mut st_msg, true);
        let fifo = st_msg[1] & 0x3F;

        let flush = if stop_fifo && self.data_count > 0 {
            let n = self.data_count;
            let buf = self.data;
            let seq = self.sequence;
            self.sequence = self.sequence.wrapping_add(1);
            self.data_count = 0;
            Some((seq, buf, n))
        } else {
            None
        };
        let buffered = self.data_count as u8;
        (
            t1,
            t2.wrapping_sub(t1),
            self.sequence,
            buffered,
            fifo,
            self.limit_count,
            flush,
        )
    }
}

// ============================================================================
// 5. Pulse Counter & Buttons (`config_counter`, `config_buttons`)
// ============================================================================

pub const MAX_COUNTERS: usize = 6;
pub const MAX_BUTTONS_GROUPS: usize = 4;
pub const MAX_BUTTONS_PER_GROUP: usize = 8;

#[derive(Debug, Clone, Copy)]
pub struct PulseCounter {
    pub active: bool,
    pub oid: u8,
    pub pin: u8,
    pub counter_idx: u8,
    pub hw_exti: bool,
    pub timer_active: bool,
    pub waketime: u32,
    pub poll_ticks: u32,
    pub sample_ticks: u32,
    pub next_report: u32,
    pub last_state: bool,
    pub count: u32,
    pub count_clock: u32,
    pub pending_report: Option<(u8, u32, u32, u32)>,
}

impl PulseCounter {
    pub const fn empty() -> Self {
        Self {
            active: false,
            oid: 0,
            pin: 0,
            counter_idx: 0,
            hw_exti: false,
            timer_active: false,
            waketime: 0,
            poll_ticks: 0,
            sample_ticks: 0,
            next_report: 0,
            last_state: false,
            count: 0,
            count_clock: 0,
            pending_report: None,
        }
    }

    pub fn configure<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        pin: u8,
        pull_up: i8,
        counter_idx: u8,
    ) {
        *self = Self::empty();
        self.active = true;
        self.oid = oid;
        self.pin = pin;
        self.counter_idx = counter_idx;
        hw.gpio_config_input(pin, pull_up);
        self.last_state = hw.gpio_read_input(pin);
        self.hw_exti = hw.exti_attach_counter(pin, counter_idx);
    }

    pub fn query(&mut self, clock: u32, poll_ticks: u32, sample_ticks: u32) {
        self.poll_ticks = poll_ticks;
        self.sample_ticks = sample_ticks;
        self.pending_report = None;
        if poll_ticks == 0 || sample_ticks == 0 {
            self.timer_active = false;
        } else {
            self.next_report = clock.wrapping_add(sample_ticks);
            // When hardware EXTI counts edges asynchronously, skip high-frequency `poll_ticks`
            // wakeups and only wake once per `sample_ticks` (e.g. 100 ms instead of 1.5 ms)!
            self.waketime = if self.hw_exti { self.next_report } else { clock };
            self.timer_active = true;
        }
    }

    pub fn on_timer<H: McuHardware>(&mut self, hw: &mut H) {
        if !self.timer_active {
            return;
        }
        let now = hw.clock_ticks();
        if self.hw_exti {
            let (cnt, clk) = hw.exti_read_counter(self.counter_idx);
            self.count = cnt;
            self.count_clock = clk;
            self.next_report = self.next_report.wrapping_add(self.sample_ticks);
            self.waketime = self.next_report;
            // Klipper host computes `sample_time = next_clock - poll_ticks`, so the wire
            // `next_clock` field must be `now + poll_ticks` (matching upstream `pulse_counter.c`).
            self.pending_report = Some((
                self.oid,
                now.wrapping_add(self.poll_ticks),
                self.count,
                self.count_clock,
            ));
            return;
        }
        let st = hw.gpio_read_input(self.pin);
        // Match upstream Klipper `src/pulse_counter.c`: count every level transition (both edges; host scales ppr*2).
        if st != self.last_state {
            self.last_state = st;
            self.count = self.count.wrapping_add(1);
            self.count_clock = now;
        }
        self.waketime = self.waketime.wrapping_add(self.poll_ticks);
        if time_is_after_or_eq(now, self.next_report) {
            self.next_report = self.next_report.wrapping_add(self.sample_ticks);
            self.pending_report = Some((self.oid, self.waketime, self.count, self.count_clock));
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ButtonsGroup {
    pub active: bool,
    pub oid: u8,
    pub group_idx: u8,
    pub count: usize,
    pub pins: [u8; MAX_BUTTONS_PER_GROUP],
    pub exti_mask: u8,
    pub hw_exti_all: bool,
    pub query_active: bool,
    pub timer_active: bool,
    pub waketime: u32,
    pub rest_ticks: u32,
    pub invert: u8,
    pub retransmit_count: u8,
    pub retransmit_timer: u8,
    pub last_bits: u8,
    pub ack_count: u8,
    pub unacked: [u8; 8],
    pub unacked_len: usize,
    pub pending_send: bool,
}

impl ButtonsGroup {
    pub const fn empty() -> Self {
        Self {
            active: false,
            oid: 0,
            group_idx: 0,
            count: 0,
            pins: [0; MAX_BUTTONS_PER_GROUP],
            exti_mask: 0,
            hw_exti_all: false,
            query_active: false,
            timer_active: false,
            waketime: 0,
            rest_ticks: 0,
            invert: 0,
            retransmit_count: 0,
            retransmit_timer: 0,
            last_bits: 0,
            ack_count: 0,
            unacked: [0; 8],
            unacked_len: 0,
            pending_send: false,
        }
    }

    pub fn configure(&mut self, oid: u8, button_count: u8, group_idx: u8) -> Result<(), ShutdownReason> {
        if button_count as usize > MAX_BUTTONS_PER_GROUP {
            return Err(ShutdownReason::MaxOf8Buttons);
        }
        *self = Self::empty();
        self.active = true;
        self.oid = oid;
        self.group_idx = group_idx;
        self.count = button_count as usize;
        Ok(())
    }

    pub fn add<H: McuHardware>(
        &mut self,
        hw: &mut H,
        pos: u8,
        pin: u8,
        pull_up: i8,
    ) -> Result<(), ShutdownReason> {
        let idx = pos as usize;
        if idx >= self.count {
            return Err(ShutdownReason::SetButtonPastMax);
        }
        hw.gpio_config_input(pin, pull_up);
        self.pins[idx] = pin;
        if hw.exti_attach_button(pin, self.group_idx) {
            self.exti_mask |= 1 << idx;
        }
        Ok(())
    }

    pub fn query(
        &mut self,
        clock: u32,
        rest_ticks: u32,
        retransmit_count: u8,
        invert: u8,
    ) -> Result<(), ShutdownReason> {
        if retransmit_count >= 128 {
            return Err(ShutdownReason::InvalidButtonsRetransmit);
        }
        self.rest_ticks = rest_ticks;
        self.retransmit_count = retransmit_count;
        self.retransmit_timer = 0;
        self.invert = invert;
        // Upstream Klipper `src/buttons.c`: `invert` initializes `last_pressed` to the unpressed raw
        // pin level so `buttons_state` reports raw pin bits and immediately detects active-at-boot pins.
        self.last_bits = invert;
        self.waketime = clock;
        self.query_active = rest_ticks != 0;
        let full_mask = if self.count >= 8 {
            0xFF
        } else {
            ((1u16 << self.count) - 1) as u8
        };
        self.hw_exti_all = self.query_active && self.count > 0 && self.exti_mask == full_mask;
        // Schedule one initial sample at `clock` (active-at-boot check); if `hw_exti_all` is true
        // and no unacked events remain, the timer parks itself at 0 Hz until a hardware EXTI fires!
        self.timer_active = self.query_active;
        Ok(())
    }

    pub fn ack(&mut self, count: u8) {
        let n = (count as usize).min(self.unacked_len);
        if n > 0 {
            self.unacked.copy_within(n..self.unacked_len, 0);
            self.unacked_len -= n;
            self.ack_count = self.ack_count.wrapping_add(n as u8);
            if self.unacked_len == 0 {
                self.retransmit_timer = 0;
                if self.hw_exti_all {
                    self.timer_active = false;
                }
            }
        }
    }

    /// Sample all pins in this group on either a hardware `EXTI` edge (zero polling!) or timer tick.
    /// Returns `Some(waketime)` when `hw_exti_all` needs its retransmit timer armed.
    pub fn on_exti_event<H: McuHardware>(&mut self, hw: &mut H) -> Option<u32> {
        if !self.query_active {
            return None;
        }
        let mut bits = 0u8;
        for i in 0..self.count {
            if hw.gpio_read_input(self.pins[i]) {
                bits |= 1 << i;
            }
        }
        if bits != self.last_bits {
            self.last_bits = bits;
            if self.unacked_len < self.unacked.len() {
                self.unacked[self.unacked_len] = bits;
                self.unacked_len += 1;
            }
            self.retransmit_timer = self.retransmit_count;
            self.pending_send = true;
            if self.hw_exti_all && self.retransmit_count > 0 && !self.timer_active {
                let wt = hw.clock_ticks().wrapping_add(self.rest_ticks);
                self.waketime = wt;
                self.timer_active = true;
                return Some(wt);
            }
        }
        None
    }

    pub fn on_timer<H: McuHardware>(&mut self, hw: &mut H) {
        if !self.timer_active {
            return;
        }
        self.waketime = self.waketime.wrapping_add(self.rest_ticks);
        let mut bits = 0u8;
        for i in 0..self.count {
            if hw.gpio_read_input(self.pins[i]) {
                bits |= 1 << i;
            }
        }
        if bits != self.last_bits {
            self.last_bits = bits;
            if self.unacked_len < self.unacked.len() {
                self.unacked[self.unacked_len] = bits;
                self.unacked_len += 1;
            }
            self.retransmit_timer = self.retransmit_count;
            self.pending_send = true;
        } else if self.unacked_len > 0 && self.retransmit_count > 0 {
            if self.retransmit_timer <= 1 {
                self.retransmit_timer = self.retransmit_count;
                self.pending_send = true;
            } else {
                self.retransmit_timer -= 1;
            }
        } else if self.hw_exti_all && self.unacked_len == 0 {
            // All pins are EXTI-accelerated and no retransmits are pending -> park polling timer!
            self.timer_active = false;
        }
    }
}

// ============================================================================
// 8. Independent On-MCU Thermal Runaway & Broken-Thermistor Cutoff Guard
// ============================================================================

pub const MAX_THERMAL_ZONES: usize = 2;
/// Maximum physically plausible single-report (~0.3 s) 12-bit NTC ADC step before
/// flagging a broken/shorted thermistor wire (2 consecutive samples reject EMI spikes).
const THERM_MAX_STEP_LSB: u16 = 600;
/// Maximum duration an active heater (`max_duration > 0`) may run without fresh paired
/// thermistor samples before independent MCU shutdown cuts all heaters.
const THERM_UNMONITORED_TIMEOUT_MS: u32 = 3_500;
const TICKS_PER_MS: u32 = CLOCK_FREQ_HZ / 1_000;

#[derive(Debug, Clone, Copy)]
struct ThermalGuardZone {
    has_sample: bool,
    prev_adc: u16,
    hist0: u16,
    hist1: u16,
    jump_count: u8,
    since_sample_ms: u32,
    unmonitored_ms: u32,
    high_duty_active: bool,
    window_start_adc: u16,
    high_duty_ms: u32,
    hot_guard_active: bool,
    hot_min_adc: u16,
    hot_fall_ms: u32,
}

impl ThermalGuardZone {
    const fn empty() -> Self {
        Self {
            has_sample: false,
            prev_adc: 0,
            hist0: 0,
            hist1: 0,
            jump_count: 0,
            since_sample_ms: 0,
            unmonitored_ms: 0,
            high_duty_active: false,
            window_start_adc: 0,
            high_duty_ms: 0,
            hot_guard_active: false,
            hot_min_adc: 0,
            hot_fall_ms: 0,
        }
    }
}

#[inline]
fn median3_u16(a: u16, b: u16, c: u16) -> u16 {
    let hi_ab = if a > b { a } else { b };
    let lo_ab = if a < b { a } else { b };
    if c > hi_ab {
        hi_ab
    } else if c < lo_ab {
        lo_ab
    } else {
        c
    }
}

/// Zero-`.data` (`const fn new()` all zeros) bare-metal thermal runaway supervisor.
///
/// Enforces three independent hardware interlocks on paired heater/NTC pins even if Linux
/// host `verify_heater` is misconfigured, stalled, or bypassed:
/// 1. Unmonitored heater cutoff (`> 3.5 s` driving a heater pin with `max_duration > 0`
///    while its paired thermistor `AnalogIn` is inactive or stale).
/// 2. Broken/shorted thermistor step-discontinuity cutoff (`2` consecutive reports jumping
///    `> 600 LSB` from baseline while filtering single-sample EMI glitches).
/// 3. Sustained high-duty (`>= 85.7%`) no-rise runaway cutoff (`25 s` hotend, `120 s` bed,
///    `600 s` chamber PTC without NTC ADC dropping by `min_drop_lsb`).
pub struct McuThermalGuard {
    clock_init: bool,
    last_clock_tick: u32,
    rem_ticks: u32,
    zones: [ThermalGuardZone; MAX_THERMAL_ZONES],
}

impl McuThermalGuard {
    pub const fn new() -> Self {
        Self {
            clock_init: false,
            last_clock_tick: 0,
            rem_ticks: 0,
            zones: [ThermalGuardZone::empty(); MAX_THERMAL_ZONES],
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Process a freshly completed `AnalogIn` oversampled report (`sum` over `sample_count`).
    pub fn on_analog_report(
        &mut self,
        profile: BoardProfile,
        pin: u8,
        sum: u16,
        sample_count: u8,
    ) -> Result<(), ShutdownReason> {
        let avg_adc = sum / (sample_count.max(1) as u16);
        for (idx, spec) in profile.thermal_zones().iter().enumerate() {
            if idx >= MAX_THERMAL_ZONES || spec.therm_pin != pin {
                continue;
            }
            let z = &mut self.zones[idx];
            z.since_sample_ms = 0;
            z.unmonitored_ms = 0;
            if !z.has_sample {
                z.has_sample = true;
                z.prev_adc = avg_adc;
                z.hist0 = avg_adc;
                z.hist1 = avg_adc;
                z.jump_count = 0;
            } else {
                let delta = avg_adc.abs_diff(z.prev_adc);
                if delta > THERM_MAX_STEP_LSB {
                    z.jump_count = z.jump_count.saturating_add(1);
                    if z.jump_count >= 2 {
                        return Err(ShutdownReason::AdcOutOfRange);
                    }
                    // Keep `prev_adc` anchored so a second consecutive fault sample confirms a
                    // real step/open/short, whereas a single EMI glitch clears on the next read.
                    continue;
                }
                z.jump_count = 0;
                // Confirm baseline through a 3-sample median so a boundary-amplitude single-sample
                // EMI spike (e.g. +600 LSB) cannot shift `prev_adc` and false-trip on recovery.
                let med = median3_u16(z.hist0, z.hist1, avg_adc);
                z.hist0 = z.hist1;
                z.hist1 = avg_adc;
                z.prev_adc = med;
            }
            if z.high_duty_active {
                if z.prev_adc <= spec.cold_threshold_lsb {
                    z.high_duty_active = false;
                    z.high_duty_ms = 0;
                } else if z.prev_adc <= z.window_start_adc.saturating_sub(spec.min_drop_lsb) {
                    z.window_start_adc = z.prev_adc;
                    z.high_duty_ms = 0;
                }
            }
            if z.hot_guard_active {
                if z.prev_adc < z.hot_min_adc {
                    z.hot_min_adc = z.prev_adc;
                    z.hot_fall_ms = 0;
                } else if z.prev_adc < z.hot_min_adc.saturating_add(spec.hot_fall_lsb) {
                    z.hot_fall_ms = 0;
                }
            }
        }
        Ok(())
    }

    /// Periodic background check advancing wraparound-safe millisecond timers and checking
    /// active heater outputs (`max_duration > 0`) against their paired NTC channels.
    pub fn poll(
        &mut self,
        profile: BoardProfile,
        now_tick: u32,
        digital_outs: &[DigitalOut],
        analog_ins: &[AnalogIn],
    ) -> Result<(), ShutdownReason> {
        if !self.clock_init {
            self.clock_init = true;
            self.last_clock_tick = now_tick;
            return Ok(());
        }
        let dt_ticks = now_tick.wrapping_sub(self.last_clock_tick);
        self.last_clock_tick = now_tick;
        let whole_ms = dt_ticks / TICKS_PER_MS;
        let rem = self.rem_ticks + (dt_ticks % TICKS_PER_MS);
        let (dt_ms, next_rem) = if rem >= TICKS_PER_MS {
            (whole_ms.saturating_add(1), rem - TICKS_PER_MS)
        } else {
            (whole_ms, rem)
        };
        self.rem_ticks = next_rem;
        if dt_ms == 0 {
            return Ok(());
        }

        for (idx, spec) in profile.thermal_zones().iter().enumerate() {
            if idx >= MAX_THERMAL_ZONES {
                break;
            }
            let mut heater_on = false;
            let mut high_duty = false;
            for d in digital_outs {
                if d.active && d.pin == spec.heater_pin && d.max_duration > 0 {
                    if d.cycle_ticks == 0 {
                        let on = d.current_state != d.default_value;
                        heater_on |= on;
                        high_duty |= on;
                    } else {
                        let active_ticks = if d.default_value {
                            d.cycle_ticks.saturating_sub(d.on_ticks)
                        } else {
                            d.on_ticks
                        };
                        if active_ticks > 0 {
                            heater_on = true;
                            if active_ticks >= d.cycle_ticks.saturating_sub(d.cycle_ticks / 7) {
                                high_duty = true;
                            }
                        }
                    }
                }
            }

            let therm_active = analog_ins
                .iter()
                .any(|a| a.active && a.pin == spec.therm_pin && a.timer_active);

            let z = &mut self.zones[idx];
            z.since_sample_ms = z.since_sample_ms.saturating_add(dt_ms);

            if heater_on && (!therm_active || !z.has_sample || z.since_sample_ms > THERM_UNMONITORED_TIMEOUT_MS) {
                z.unmonitored_ms = z.unmonitored_ms.saturating_add(dt_ms);
                if z.unmonitored_ms >= THERM_UNMONITORED_TIMEOUT_MS {
                    return Err(ShutdownReason::AdcOutOfRange);
                }
            } else {
                z.unmonitored_ms = 0;
            }

            // Two-regime high-duty thermal runaway protection:
            //   1. Cold regime (`adc > cold_threshold_lsb`): sustained >= 85.7% duty must drop ADC.
            //   2. Hot steady-state regime (`adc <= cold_threshold_lsb`): holding flat at 100% duty
            //      under heavy print flow/cold-room load is allowed; trip if temperature *falls*
            //      (ADC rises by `hot_fall_lsb` for `hot_fall_timeout_ms` — detached thermistor!).
            if high_duty
                && z.has_sample
                && spec.high_duty_timeout_ms > 0
                && z.prev_adc > spec.cold_threshold_lsb
            {
                z.hot_guard_active = false;
                z.hot_fall_ms = 0;
                if !z.high_duty_active {
                    z.high_duty_active = true;
                    z.window_start_adc = z.prev_adc;
                    z.high_duty_ms = 0;
                } else {
                    z.high_duty_ms = z.high_duty_ms.saturating_add(dt_ms);
                    if z.high_duty_ms >= spec.high_duty_timeout_ms {
                        return Err(ShutdownReason::AdcOutOfRange);
                    }
                }
            } else if high_duty
                && z.has_sample
                && spec.hot_fall_lsb > 0
                && spec.hot_fall_timeout_ms > 0
                && z.prev_adc <= spec.cold_threshold_lsb
            {
                z.high_duty_active = false;
                z.high_duty_ms = 0;
                if !z.hot_guard_active {
                    z.hot_guard_active = true;
                    z.hot_min_adc = z.prev_adc;
                    z.hot_fall_ms = 0;
                } else if z.prev_adc >= z.hot_min_adc.saturating_add(spec.hot_fall_lsb) {
                    z.hot_fall_ms = z.hot_fall_ms.saturating_add(dt_ms);
                    if z.hot_fall_ms >= spec.hot_fall_timeout_ms {
                        return Err(ShutdownReason::AdcOutOfRange);
                    }
                } else {
                    z.hot_fall_ms = 0;
                }
            } else {
                z.high_duty_active = false;
                z.high_duty_ms = 0;
                z.hot_guard_active = false;
                z.hot_fall_ms = 0;
            }
        }
        Ok(())
    }
}
