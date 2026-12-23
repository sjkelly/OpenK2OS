//! Top-level `#![no_std]` `CH32V303CBT6` FOC servo firmware node (`FocFirmwareNode`),
//! unifying `Ch32FocHal`, `k2foc_core::FocController`, read-only `0x0802_2C00` factory
//! calibration, and `Rs485Server` (`0x05..0x17`).

use k2foc_core::{
    BoardSpec, BoardVariant, FocController, ERR_BIT_ADC_FAULT, ERR_BIT_CAL_INVALID,
    ERR_BIT_ENCODER_READ, ERR_BIT_SHUNT_MISMATCH, NEUTRAL_DUTIES_4PWM,
};

use crate::cal_flash::{load_factory_calibration, LoadedCalibration};
use crate::hal::Ch32FocHal;
use crate::pac::{ChipIo, TIM1_BASE, TIM_INTFR_OFF};
use crate::protocol::Rs485Server;

/// Boot Comms-Deadman timeout (`45.0 s` at `28,571.429 Hz` = `1,285,714` ISR ticks):
/// if the MCU has still not completed at least 1 valid bidirectional unicast RS485 handshake
/// (`unicast_rx_ok >= 1 && tx_frames_ok >= 1`) within `45 s` of boot, it automatically stamps
/// `0x2000_1EC0 = 0x8567` and triggers an `< 0.5 ms` `IWDG` reset back into the `12 KiB` factory
/// DFU bootloader so a mute build can never brick an in-printer board without SWD.
pub const BOOT_COMMS_DEADMAN_TICKS: u32 = 1_285_714;

/// Keep main loop out of `WFE` for `42.0 ms` (`1,200` `35 µs` ticks > `3 × 13.44 ms` `6 MHz`
/// standby wakeups) after any RS-485 RX byte so multi-frame bursts (`0x08` telemetry, `0x17` trace
/// downloads, `0x0B` DFU) incur zero wake lag.
pub const RS485_STAY_AWAKE_TICKS: u32 = 1_200;

/// Short `35.84 ms` (`1,024` `35 µs` ticks > `2.6 × 13.44 ms` `6 MHz` standby `TIM1_UP` ticks and
/// `> 800` byte times @ `230,400 baud`) awake window armed when `EXTI11` (`PB11` `USART3_RX`
/// falling start-bit Event) wakes `WFE` before byte 0 finishes, preventing any `ORE` overrun even
/// if `TIM1_UP` fires immediately after byte 0!
pub const RS485_STARTBIT_WAKE_TICKS: u32 = 1_024;

/// Quiet standby dwell (`250.0 ms` = `7,143` `35 µs` ticks) before deepening standby from
/// `144 MHz PLL` down to `6 MHz HSE` (`230.4k`) or `12 MHz HSE` (`625k`, `PLLON = 0`) so active
/// `MOTOR_INIT` / autotune bursts stay at `144 MHz` while idle periods drop to `HSE`.
pub const DEEP_CLOCK_IDLE_TICKS: u32 = 7_143;

/// Promoted RS-485 baud deadman timeout (`10.0 s` at `28,571.429 Hz` = `285,714` ISR ticks):
/// if running at `625k` or `1.25M` and `10.0 s` elapse without ANY valid CRC-8 `0xF7` frame on
/// the bus, automatically revert `USART3` cleanly back to `230,400 bps`!
pub const BAUD_DEADMAN_TICKS: u32 = 285_714;

pub struct FocFirmwareNode<IO: ChipIo> {
    pub io: IO,
    pub hal: Ch32FocHal,
    pub foc: FocController,
    pub cal: LoadedCalibration,
    pub rs485: Rs485Server,
    pub isr_ticks: u32,
    pub exti_irq_count: u32,
    pub boot_confirmed: bool,
    pub rs485_stay_awake_ticks: u32,
    pub deep_clock_idle_ticks: u32,
    last_iwdg_isr_ticks: u32,
    #[cfg(target_arch = "riscv32")]
    wfi_wake_pending: bool,
    #[cfg(target_arch = "riscv32")]
    wfi_snap_isr_ticks: u32,
    #[cfg(target_arch = "riscv32")]
    wfi_snap_exti_ticks: u32,
}

impl<IO: ChipIo> FocFirmwareNode<IO> {
    pub const fn new_const(io: IO, variant: BoardVariant, version_tag: [u8; 12]) -> Self {
        let spec = BoardSpec::for_variant(variant);
        let default_inv = matches!(variant, BoardVariant::ExtruderPancake022);
        Self {
            io,
            hal: Ch32FocHal::new(),
            foc: FocController::new_const(spec, 0.0, default_inv),
            cal: LoadedCalibration {
                valid_flash_page: false,
                stored_shunt_mismatch: false,
                elec_offset_counts: 0.0,
                elec_offset_rad: 0.0,
                elec_offset_err_deg: 0.0,
                phase_order_invert: default_inv,
                motion_dir: 1.0,
                stored_r_shunt_ohm: spec.r_shunt_ohm,
                stored_amp_gain_v_v: spec.amp_gain_v_v,
                raw_flash_key: 0,
                expected_csum: 0,
                actual_csum: 0,
                flash_e0_off: 0,
                dev_uuid: [0u8; 8],
            },
            rs485: Rs485Server::new_const(0x81, version_tag, &spec),
            isr_ticks: 0,
            exti_irq_count: 0,
            boot_confirmed: false,
            rs485_stay_awake_ticks: 0,
            deep_clock_idle_ticks: DEEP_CLOCK_IDLE_TICKS,
            last_iwdg_isr_ticks: 0,
            #[cfg(target_arch = "riscv32")]
            wfi_wake_pending: false,
            #[cfg(target_arch = "riscv32")]
            wfi_snap_isr_ticks: 0,
            #[cfg(target_arch = "riscv32")]
            wfi_snap_exti_ticks: 0,
        }
    }

    /// Boot initialization sequence:
    /// 1. Decodes read-only `0x0802_2B00` `dev_uuid` and `0x0802_2C00` factory `elec_offset` /
    ///    `phase_order_invert` / `R_shunt` metadata,
    /// 2. Latches `ERR_BIT_SHUNT_MISMATCH` immediately if stored `R_shunt` disagrees with the
    ///    compiled `BoardVariant` (`50 mΩ` `023` vs `20 mΩ` `022`),
    /// 3. Initializes `144 MHz` PLL, `TIM1` neutral 4-PWM (`PB9` LOW), `ADC1`+`ADC2` `256`-sample
    ///    zero-current midpoint offsets, `SPI1` `MT6826S`, `TIM3`+`EXTI8` `STEP`/`DIR`, and
    ///    circular `256 B` `USART3_RX` `DMA1_Channel3`.
    pub fn boot_init(&mut self) {
        self.foc.error_bits = 0;
        self.foc.warning_bits = 0;
        self.cal = load_factory_calibration(&self.io, &self.foc.spec);
        if self.cal.valid_flash_page {
            self.foc.elec_offset_rad = self.cal.elec_offset_rad;
            self.foc.phase_order_invert = self.cal.phase_order_invert;
        } else {
            // Never permit `24 V` closed-loop commutation with uncalibrated `0.0` `elec_offset`!
            self.foc.error_bits |= ERR_BIT_CAL_INVALID;
        }
        if self.cal.stored_shunt_mismatch {
            self.foc.error_bits |= ERR_BIT_SHUNT_MISMATCH;
        }
        self.hal.init_hardware(&mut self.io, self.cal.motion_dir);
        let init_mech_rad = BoardSpec::encoder_15b_to_mech_rad(self.hal.last_encoder_15b);
        self.foc.pos_fdb_unwrapped_rad = init_mech_rad;
        self.foc.prev_encoder_mech_rad = init_mech_rad;
        if !self.hal.adc_offset_cal_ok {
            self.foc.error_bits |= ERR_BIT_ADC_FAULT;
        }
        // Arm first-enable low-power probation clamp (`vmax <= 4.5 V`, `|iq| <= 0.85 A`) until
        // closed-loop motion verifies positive mechanical work (`> +0.015 A*rad`).
        self.foc.probation_active = true;
        self.foc.probation_work_a_rad = 0.0;
        if self.foc.error_bits != 0 {
            self.foc.pb3_stall_asserted = true;
            self.hal.set_pb3_stall_pin(&mut self.io, true);
        }
        self.boot_confirmed = false;
        self.exti_irq_count = 0;
        self.rs485_stay_awake_ticks = 0;
        self.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
        self.last_iwdg_isr_ticks = 0;
        #[cfg(target_arch = "riscv32")]
        {
            self.wfi_wake_pending = false;
            self.wfi_snap_isr_ticks = 0;
            self.wfi_snap_exti_ticks = 0;
        }
        // Multi-drop `023` axes boot at `0xFE` (matching stock `0x0802_2C04`) so 4 unstrapped
        // motors never collide on `0x81` before `0xFE 0x0E 0x01` wake strapping; point-to-point
        // `022` extruder boots directly at `0x81` on `nozzle_mcu`.
        self.rs485.rs485_addr = match self.foc.spec.variant {
            BoardVariant::ExtruderPancake022 => 0x81,
            BoardVariant::Nema17Axis023 => 0xFE,
        };
    }

    /// `EXTI9_5_IRQHandler` (`PB8` `DIR` edge & `PB5` `~EN` falling-edge wakeup): flips
    /// `TIM3->CTLR1.DIR` in silicon (`< 0.25 µs`) and latches `TIM3` step anchor BEFORE any
    /// `6 MHz -> 144 MHz` PLL relock so early `PB4` steps are preserved with zero loss.
    #[inline]
    pub fn on_dir_exti8_irq(&mut self) {
        self.exti_irq_count = self.exti_irq_count.wrapping_add(1);
        let (pre_step_total, _) = self.hal.sample_tim3_steps_and_stk(&self.io);
        if self.hal.on_exti8_dir_irq(&mut self.io) {
            self.foc.latch_pre_enable_step_anchor(pre_step_total);
            self.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
        }
    }

    /// Returns `true` whenever boot is confirmed and the RS-485 bus is quiet — in BOTH active
    /// `28.571 kHz` FOC mode (sleeping the 144 MHz core across the ~80% idle gap of every `35 µs`
    /// PWM period) AND disabled standby (`1.12 ms` / `13.44 ms` cadence), waking immediately on
    /// `TIM1_UP`, `EXTI9_5` (`PB8`/`PB5`), or `EXTI11` (`PB11` RS-485 start-bit Event).
    #[inline]
    pub fn should_enter_wfi(&self, rs485_idle: bool) -> bool {
        self.boot_confirmed
            && !self.hal.dfu_reset_pending
            && rs485_idle
            && self.rs485_stay_awake_ticks == 0
    }

    /// Deepen confirmed disabled standby from `144 MHz PLL` down to `6 MHz HSE` (`HPRE = /2`, `PLLON = 0`)
    /// once `DEEP_CLOCK_IDLE_TICKS` (`250 ms`) of quiet standby have elapsed with quiescent RS-485.
    /// Must be called with interrupts masked on bare-metal `riscv32` so `EXTI5` cannot preempt
    /// mid-clock-switch.
    #[inline]
    pub fn maybe_enter_deep_clock_standby(&mut self, rs485_idle: bool) -> bool {
        if !self.hal.standby_sleep_active
            || !self.should_enter_wfi(rs485_idle)
            || self.hal.clock_scaled_6mhz
            || self.deep_clock_idle_ticks > 0
        {
            return false;
        }
        let pb5_en_low = self.hal.is_pb5_enable_low(&self.io) && self.rs485.sw_control_enabled;
        if pb5_en_low && self.foc.error_bits == 0 {
            return false;
        }
        self.hal.enter_clock_scaled_6mhz(&mut self.io)
    }

    /// `TIM1_UP_IRQHandler` (`28.571 kHz`, `35.0 µs` hard real-time FOC ISR):
    ///
    /// Safety invariant #1: checks hardware `PB5` (`~EN`, active-LOW), software control enable,
    /// and latched faults **inside the ISR itself** — if disabled or faulted, cuts `PB9 = LOW`
    /// and neutralizes `TIM1_CH1..4` in `<= 35 µs` regardless of main-loop state!
    pub fn on_tim1_up_foc_isr_28k57(&mut self) -> [u16; 4] {
        // Clear `TIM1->INTFR.UIF` immediately
        self.io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        if self.hal.dfu_reset_pending {
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            return NEUTRAL_DUTIES_4PWM;
        }

        let pb5_en_low = self.hal.is_pb5_enable_low(&self.io) && self.rs485.sw_control_enabled;

        // Low-power disabled standby (`M84` / latched fault once `boot_confirmed == true`):
        // gate `PB9 = LOW` + `TIM1_BDTR.MOE = 0`, power down `ADC1/ADC2` (`95.3%` off), decimate
        // `TIM1_UP` to `892.9 Hz` (`RPTCR = 63`, `1.12 ms`), and refresh `(Vbus, Temp, Encoder)`
        // at `13.95 Hz` (`2,048x` less `SPI1` traffic) so the main loop stays in `WFI` `> 99%`.
        if self.boot_confirmed && (!pb5_en_low || self.foc.error_bits != 0) {
            self.hal.reset_running_shunt_probe();
            self.foc.clear_pre_enable_step_anchor();
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            let just_entered = !self.hal.standby_sleep_active;
            if just_entered {
                self.isr_ticks = self.isr_ticks.wrapping_add(1);
                self.rs485_stay_awake_ticks = self.rs485_stay_awake_ticks.saturating_sub(1);
                self.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
                self.hal
                    .enter_standby_sleep(&mut self.io, self.foc.error_bits != 0);
            } else {
                let tick_equiv = self.hal.standby_tick_equiv();
                self.isr_ticks = self.isr_ticks.wrapping_add(tick_equiv);
                self.rs485_stay_awake_ticks =
                    self.rs485_stay_awake_ticks.saturating_sub(tick_equiv);
                if !self.hal.clock_scaled_6mhz {
                    self.deep_clock_idle_ticks =
                        self.deep_clock_idle_ticks.saturating_sub(tick_equiv);
                }
            }
            let telem_updated = !just_entered
                && self
                    .hal
                    .service_standby_slow_telemetry(&mut self.io, self.foc.error_bits != 0);
            if just_entered || telem_updated {
                let (step_total, _) = self.hal.sample_tim3_steps_and_stk(&self.io);
                let _ = self.foc.step_28k57_with_adc_sat(
                    false,
                    self.hal.last_encoder_15b,
                    0.0,
                    0.0,
                    false,
                    self.hal.cached_vbus_v,
                    self.hal.cached_mcu_temp_c,
                    step_total,
                    None,
                );
                self.hal
                    .set_pb3_stall_pin(&mut self.io, self.foc.pb3_stall_asserted);
            }
            return NEUTRAL_DUTIES_4PWM;
        }

        // Software re-enable fallback (e.g. `0x05` sw_control_enabled or `0x04` clear_faults
        // while `PB5` is already LOW without a new falling edge on `EXTI5`)
        if self.hal.standby_sleep_active {
            self.hal.exit_standby_sleep_fast(&mut self.io);
            self.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
        }

        self.isr_ticks = self.isr_ticks.wrapping_add(1);
        self.rs485_stay_awake_ticks = self.rs485_stay_awake_ticks.saturating_sub(1);

        // `70 µs` (`2`-tick) `ADC1/ADC2` `t_STAB` warmup guard after exiting standby sleep;
        // preserve any early `TIM3` step pulses via `pending_step_anchor` for zero missed steps.
        if self.hal.adc_warmup_ticks > 0 {
            let (step_total, _) = self.hal.sample_tim3_steps_and_stk(&self.io);
            self.foc.latch_pre_enable_step_anchor(step_total);
            self.hal.adc_warmup_ticks -= 1;
            if self.hal.adc_warmup_ticks == 0 {
                self.hal.finish_adc_wakeup_warmup(&mut self.io);
            }
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            return NEUTRAL_DUTIES_4PWM;
        }

        // 0. Harvest any single-rank slow `(Temp, Vbus)` scan kicked on the prior tick and restore
        //    fast `(Ia, Ib)` muxing, then trigger simultaneous single-rank `(Ia, Ib)` so conversion
        //    (`2.28 us`) completes inside the `3.56 us` `MT6826S` `SPI1` read!
        self.hal.finish_pending_slow_adc_if_any(&mut self.io);
        self.hal.trigger_dual_injected_adc(&mut self.io);

        // 1. Read `MT6826S` over `9.0 MHz` `SPI1` FIRST while ADC1+ADC2 convert in parallel.
        let enc_opt = self.hal.read_mt6826s_15b(&mut self.io);
        // 2. Poll `JEOC` (`<= 8192` cycles), clear `JEOC`, and read current-cycle `(Ia, Ib)`.
        let adc_opt = self
            .hal
            .wait_and_read_phase_currents_ab(&mut self.io, &self.foc.spec);
        let (ia_a, ib_a_raw, adc_sat) = match adc_opt {
            Some(v) => v,
            None => {
                self.foc.error_bits |= ERR_BIT_ADC_FAULT;
                (0.0, 0.0, false)
            }
        };
        let (step_total, _polled_edge) = self.hal.sample_tim3_steps_and_stk(&self.io);
        // `TIM3->CNT` is polled at `35 us` (`5,040`-cycle) `TIM1_UP` ticks rather than hardware
        // `144 MHz` input-capture; passing `None` lets `StepEdgePll`'s `alpha-beta` observer track
        // raw `TIM3->CNT` cleanly without `35 us` polling-jitter spikes at `250-800 mm/s`!
        let latest_edge: Option<u32> = None;
        self.hal
            .tick_aux_28k57(&mut self.io, self.foc.error_bits != 0, adc_opt.is_some());

        // Fast hardware kill-switch + `16..30 V` UVLO/OVLO gate inside the 28.571 kHz ISR BEFORE
        // running the one-shot startup shunt probe or asserting `PB9`!
        let vbus_in_window = self.hal.cached_vbus_v.is_finite()
            && (16.0..=30.0).contains(&self.hal.cached_vbus_v);
        if !pb5_en_low || !vbus_in_window || self.foc.error_bits != 0 {
            self.hal.reset_running_shunt_probe();
            self.foc.clear_pre_enable_step_anchor();
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            let enc = enc_opt.unwrap_or(self.hal.last_encoder_15b);
            let ccr = self.foc.step_28k57_with_adc_sat(
                false,
                enc,
                ia_a,
                ib_a_raw,
                adc_sat,
                self.hal.cached_vbus_v,
                self.hal.cached_mcu_temp_c,
                step_total,
                latest_edge,
            );
            self.hal
                .set_pb3_stall_pin(&mut self.io, self.foc.pb3_stall_asserted);
            return ccr;
        }

        // One-time startup low-voltage d-axis shunt & winding resistance verification gate
        let was_probing = !matches!(self.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);
        if matches!(self.hal.shunt_probe, crate::hal::ShuntProbeStatus::Pending) {
            self.foc.latch_pre_enable_step_anchor(step_total);
        }
        if let Some(probe_res) = self.hal.step_startup_shunt_probe(
            &mut self.io,
            &self.foc.spec,
            self.foc.elec_offset_rad,
            self.foc.phase_order_invert,
            enc_opt,
            ia_a,
            ib_a_raw,
        ) {
            return match probe_res {
                Ok(ccr) => ccr,
                Err(err_bit) => {
                    self.foc.error_bits |= err_bit;
                    self.foc.clear_pre_enable_step_anchor();
                    self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
                    let ccr = self.foc.step_28k57_with_adc_sat(
                        false,
                        self.hal.last_encoder_15b,
                        ia_a,
                        ib_a_raw,
                        adc_sat,
                        self.hal.cached_vbus_v,
                        self.hal.cached_mcu_temp_c,
                        step_total,
                        latest_edge,
                    );
                    self.hal
                        .set_pb3_stall_pin(&mut self.io, self.foc.pb3_stall_asserted);
                    ccr
                }
            };
        }
        if was_probing && matches!(self.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed) {
            self.foc
                .set_measured_loop_r_ohm(self.hal.measured_loop_r_ohm);
        }

        let Some(enc_15b) = enc_opt else {
            self.foc.error_bits |= ERR_BIT_ENCODER_READ;
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            let ccr = self.foc.step_28k57_with_adc_sat(
                false,
                self.hal.last_encoder_15b,
                ia_a,
                ib_a_raw,
                adc_sat,
                self.hal.cached_vbus_v,
                self.hal.cached_mcu_temp_c,
                step_total,
                latest_edge,
            );
            self.hal
                .set_pb3_stall_pin(&mut self.io, self.foc.pb3_stall_asserted);
            return ccr;
        };

        let ccr = self.foc.step_28k57_with_adc_sat(
            true,
            enc_15b,
            ia_a,
            ib_a_raw,
            adc_sat,
            self.hal.cached_vbus_v,
            self.hal.cached_mcu_temp_c,
            step_total,
            latest_edge,
        );
        self.hal
            .write_pwm_and_bridge_en(&mut self.io, ccr, self.foc.pb9_bridge_enabled);
        self.hal
            .set_pb3_stall_pin(&mut self.io, self.foc.pb3_stall_asserted);
        ccr
    }

    #[inline]
    pub fn supervise_watchdog_and_boot_deadman(&mut self) {
        if !self.hal.dfu_reset_pending {
            // Promoted RS-485 baud silence deadman (`10.0 s`): auto-revert to `230,400 bps`!
            if self.hal.bus_baud_code != 0
                && self
                    .isr_ticks
                    .wrapping_sub(self.rs485.last_valid_bus_frame_ticks)
                    >= BAUD_DEADMAN_TICKS
            {
                self.hal.set_bus_baud(&mut self.io, 0);
                self.rs485.reset_parser();
                self.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
            }
            if !self.boot_confirmed && self.isr_ticks >= BOOT_COMMS_DEADMAN_TICKS {
                // 45.0 s elapsed since reset without a single confirmed bidirectional RS485 reply:
                // drop safely back into the 12 KiB factory DFU bootloader!
                self.hal.enter_factory_rs485_bootloader(&mut self.io);
                return;
            }
            let ticks_since_pet = self.isr_ticks.wrapping_sub(self.last_iwdg_isr_ticks);
            if (self.last_iwdg_isr_ticks == 0 && self.isr_ticks > 0) || ticks_since_pet >= 512 {
                self.hal.pet_watchdog(&mut self.io);
                self.last_iwdg_isr_ticks = self.isr_ticks;
            }
            if !self.boot_confirmed
                && self.isr_ticks >= 256
                && self.rs485.unicast_rx_ok >= 1
                && self.hal.tx_frames_ok >= 1
            {
                self.hal.confirm_normal_app_boot(&mut self.io);
                self.boot_confirmed = true;
            }
        }
    }

    /// Cooperative background RS485 protocol poll (drains circular `256 B` `DMA1_Channel3` RX ring)
    /// and brick-proof `IWDG` + `0x2000_1EC0` + `45.0 s` Comms-Deadman supervisor.
    #[inline]
    pub fn poll_background_rs485(&mut self) {
        let prev_idx = self.hal.rx_dma_read_idx;
        let prev_rx = self.rs485.rx_frames_ok;
        self.rs485.poll_at_tick(
            &mut self.io,
            &mut self.hal,
            &mut self.foc,
            &self.cal,
            self.isr_ticks,
        );
        let saw_rx = self.hal.rx_dma_read_idx != prev_idx || self.rs485.rx_frames_ok != prev_rx;
        if saw_rx {
            self.rs485_stay_awake_ticks = RS485_STAY_AWAKE_TICKS;
            if !self.hal.clock_scaled_6mhz {
                self.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
            }
        }
        self.supervise_watchdog_and_boot_deadman();
        let _ = self.maybe_enter_deep_clock_standby(!saw_rx);
    }
}

#[cfg(target_arch = "riscv32")]
impl FocFirmwareNode<crate::pac::RealCh32v303Io> {
    /// Aliasing-free background RS485 + watchdog poll for bare-metal `riscv32imafc`:
    /// - Never holds `&mut FocFirmwareNode` while `mstatus.MIE == 1`, eliminating all LLVM
    ///   `noalias` hoisting and ISR/main-loop torn-struct races (`i64` steps, `LESO` gains, faults).
    /// - Uses a single coalesced `with_irqs_masked` critical section on the common idle path so
    ///   each `35 µs` active `TIM1_UP` wakeup re-enters `WFE` Sleep immediately (`~80%` core sleep!).
    /// - Performs `230,400`-baud `USART3` TX via `DMA1_Channel2` (`DMAT = 1`) with `MIE == 1` so
    ///   `28.571 kHz` `TIM1_UP` FOC interrupts run with zero jitter while the core sleeps in `WFE`!
    pub unsafe fn poll_background_from_raw_ptr(node_ptr: *mut Self) {
        let mut tx_wire = [0u8; 100];
        let (tx_len, enter_dfu, pending_baud, can_wfi) = crate::riscv_rt::with_irqs_masked(|| {
            let node = &mut *node_ptr;
            // If a prior `WFE` woke without either `TIM1_UP` or `EXTI9_5` firing, `EXTI11`
            // (`PB11` RS-485 start bit Event) woke the core `< 100 ns` into byte 0: keep the
            // polling loop awake so the full frame arrives via `DMA1_Channel3` with zero `ORE`!
            if node.wfi_wake_pending {
                node.wfi_wake_pending = false;
                if node.isr_ticks == node.wfi_snap_isr_ticks
                    && node.exti_irq_count == node.wfi_snap_exti_ticks
                {
                    node.rs485_stay_awake_ticks = RS485_STARTBIT_WAKE_TICKS;
                }
            }
            let ticks = node.isr_ticks;
            let prev_idx = node.hal.rx_dma_read_idx;
            let frame = node.rs485.drain_and_pop_next_frame(
                &mut node.io,
                &mut node.hal,
                &mut node.foc,
                ticks,
            );
            let saw_rx = node.hal.rx_dma_read_idx != prev_idx || frame.is_some();
            if saw_rx {
                node.rs485_stay_awake_ticks = RS485_STAY_AWAKE_TICKS;
                if !node.hal.clock_scaled_6mhz {
                    node.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
                }
            }
            if let Some((frame_buf, total_len)) = frame {
                let (len, dfu, pbaud) = node.rs485.prepare_frame_response(
                    &mut node.io,
                    &mut node.hal,
                    &mut node.foc,
                    &node.cal,
                    &frame_buf[..total_len],
                    &mut tx_wire,
                );
                if len > 0 || dfu || pbaud.is_some() {
                    return (len, dfu, pbaud, false);
                }
            }
            // Fast coalesced path (`tx_len == 0 && !enter_dfu && pending_baud.is_none()`):
            // finish IWDG + baud-deadman + deep-standby + WFE inside the same single critical section!
            node.supervise_watchdog_and_boot_deadman();
            let rs485_idle = !saw_rx;
            let _ = node.maybe_enter_deep_clock_standby(rs485_idle);
            let wfi = node.should_enter_wfi(rs485_idle);
            if wfi {
                node.wfi_wake_pending = true;
                node.wfi_snap_isr_ticks = node.isr_ticks;
                node.wfi_snap_exti_ticks = node.exti_irq_count;
            }
            (0, false, None, wfi)
        });

        if can_wfi {
            crate::riscv_rt::wait_for_interrupt();
            return;
        }

        if tx_len > 0 || enter_dfu || pending_baud.is_some() {
            let tx_ok = if tx_len > 0 {
                crate::pac::RealCh32v303Io::transmit_rs485_mmio_direct(&tx_wire[..tx_len])
            } else {
                false
            };
            crate::riscv_rt::with_irqs_masked(|| {
                let node = &mut *node_ptr;
                if tx_ok {
                    node.hal.tx_frames_ok = node.hal.tx_frames_ok.wrapping_add(1);
                }
                if let Some(code) = pending_baud {
                    node.hal.set_bus_baud(&mut node.io, code);
                    node.rs485.reset_parser();
                    node.rs485.last_valid_bus_frame_ticks = node.isr_ticks;
                    node.deep_clock_idle_ticks = DEEP_CLOCK_IDLE_TICKS;
                }
                if enter_dfu {
                    node.hal.enter_factory_rs485_bootloader(&mut node.io);
                }
                node.supervise_watchdog_and_boot_deadman();
            });
        }
    }
}

#[cfg(not(target_arch = "riscv32"))]
pub mod sim_rig {
    use super::*;
    use crate::cal_flash::*;
    use crate::pac::*;
    use k2foc_core::{
        encode_frame_no_alloc, StepperPlantTwin, ELEC_RAD_PER_ENCODER_COUNT, FACTORY_CAL_FLASH_KEY,
    };

    pub fn stamp_sim_factory_flash(
        sim: &mut SimCh32v303Io,
        elec_offset_counts: f32,
        phase_invert: bool,
        r_shunt_ohm: f32,
        uuid: [u8; 8],
    ) {
        // 1. Factory identity block at `0x0802_2B00`
        sim.flash_identity_2b00.fill(0);
        sim.flash_identity_2b00[0..2].copy_from_slice(&ID_MAGIC_5A5A.to_le_bytes());
        sim.flash_identity_2b00[0x0C..0x14].copy_from_slice(&uuid);
        let bsum: u16 = sim.flash_identity_2b00[..0x8E]
            .iter()
            .fold(0u16, |a, &b| a.wrapping_add(b as u16));
        sim.flash_identity_2b00[0x8E..0x90].copy_from_slice(&bsum.to_le_bytes());

        // 2. Factory calibration page at `0x0802_2C00`
        sim.flash_cal_2c00.fill(0);
        let put_u16 = |buf: &mut [u8], off: u32, v: u16| {
            buf[off as usize..off as usize + 2].copy_from_slice(&v.to_le_bytes());
        };
        let put_f32 = |buf: &mut [u8], off: u32, v: f32| {
            buf[off as usize..off as usize + 4].copy_from_slice(&v.to_le_bytes());
        };
        put_u16(
            &mut sim.flash_cal_2c00,
            CAL_OFF_PARAM_VERSION_U16,
            FACTORY_CAL_FLASH_KEY,
        );
        put_u16(&mut sim.flash_cal_2c00, CAL_OFF_BOOT_KEY_U16, 0x5B25);
        put_f32(
            &mut sim.flash_cal_2c00,
            CAL_OFF_ELEC_OFFSET_COUNTS_F32,
            elec_offset_counts,
        );
        put_u16(
            &mut sim.flash_cal_2c00,
            CAL_OFF_PHASE_INVERT_I16,
            if phase_invert { 1 } else { 0 },
        );
        put_f32(&mut sim.flash_cal_2c00, CAL_OFF_MOTION_DIR_F32, 1.0);
        put_f32(&mut sim.flash_cal_2c00, CAL_OFF_ELEC_ERR_DEG_F32, 0.15);
        put_f32(&mut sim.flash_cal_2c00, CAL_OFF_AMP_GAIN_F32, 20.0);
        put_f32(&mut sim.flash_cal_2c00, CAL_OFF_R_SHUNT_OHM_F32, r_shunt_ohm);

        let csum = compute_cal_page_halfword_checksum(sim);
        put_u16(
            &mut sim.flash_cal_2c00,
            CAL_OFF_FLASH_CHECKSUM_U16,
            csum,
        );
    }

    /// True MMIO-register-coupled Digital Twin (`FocFirmwareNode<SimCh32v303Io>` <-> `StepperPlantTwin`)
    /// with zero shortcuts: reads `TIM1_CH1..4CVR`, `TIM1_BDTR.MOE`, `TIM1_CTLR1.CEN`, and `PB9`
    /// from `SimCh32v303Io`, quantizes ADCs + `MT6826S`, and drives `PB8`/`PB4` (`EXTI8` + `TIM3`).
    pub struct SimFocHardwareRig {
        pub node: FocFirmwareNode<SimCh32v303Io>,
        pub plant: StepperPlantTwin,
        pub is_nozzle_64b_bridge: bool,
        pub substep_accum: f32,
        pub last_dir_pb8_high: bool,
    }

    impl SimFocHardwareRig {
        #[allow(clippy::too_many_arguments)]
        pub fn new_from_k2plus_cal(
            fw_variant: BoardVariant,
            fw_tag: [u8; 12],
            flash_offset_counts: f32,
            flash_phase_inv: bool,
            flash_r_shunt: f32,
            flash_motion_dir: f32,
            uuid: [u8; 8],
            plant_spec: BoardSpec,
            true_offset_counts: f32,
            true_phase_inv: bool,
            load_inertia: f32,
            is_nozzle_64b_bridge: bool,
        ) -> Self {
            Self::new_with_sim_io(
                SimCh32v303Io::new(),
                fw_variant,
                fw_tag,
                flash_offset_counts,
                flash_phase_inv,
                flash_r_shunt,
                flash_motion_dir,
                uuid,
                plant_spec,
                true_offset_counts,
                true_phase_inv,
                load_inertia,
                is_nozzle_64b_bridge,
            )
        }

        #[allow(clippy::too_many_arguments)]
        pub fn new_with_sim_io(
            mut sim: SimCh32v303Io,
            fw_variant: BoardVariant,
            fw_tag: [u8; 12],
            flash_offset_counts: f32,
            flash_phase_inv: bool,
            flash_r_shunt: f32,
            flash_motion_dir: f32,
            uuid: [u8; 8],
            plant_spec: BoardSpec,
            true_offset_counts: f32,
            true_phase_inv: bool,
            load_inertia: f32,
            is_nozzle_64b_bridge: bool,
        ) -> Self {
            let mut plant = StepperPlantTwin::new(
                plant_spec,
                true_offset_counts * ELEC_RAD_PER_ENCODER_COUNT,
                true_phase_inv,
                load_inertia,
            );
            plant.adc_offset_a_lsb = 2031.0;
            plant.adc_offset_b_lsb = 2064.0;
            sim.adc1_idatar1 = 2031;
            sim.adc2_idatar1 = 2064;
            sim.encoder_15b = BoardSpec::mech_rad_to_encoder_15b(plant.theta_mech_rad);

            stamp_sim_factory_flash(
                &mut sim,
                flash_offset_counts,
                flash_phase_inv,
                flash_r_shunt,
                uuid,
            );
            sim.flash_cal_2c00[CAL_OFF_MOTION_DIR_F32 as usize..CAL_OFF_MOTION_DIR_F32 as usize + 4]
                .copy_from_slice(&flash_motion_dir.to_le_bytes());
            let csum = compute_cal_page_halfword_checksum(&sim);
            sim.flash_cal_2c00
                [CAL_OFF_FLASH_CHECKSUM_U16 as usize..CAL_OFF_FLASH_CHECKSUM_U16 as usize + 2]
                .copy_from_slice(&csum.to_le_bytes());

            // Default `PB8` (`DIR`) HIGH matching `GPIO_MODE_IPU` pull-up idle state
            sim.set_step_dir_pins(false, true);
            let mut node = FocFirmwareNode::new_const(sim, fw_variant, fw_tag);
            node.boot_init();
            Self {
                node,
                plant,
                is_nozzle_64b_bridge,
                substep_accum: 0.0,
                last_dir_pb8_high: true,
            }
        }

        pub fn sync_analog_and_encoder_mmio(&mut self) {
            let (_, _, _, _, raw_a, raw_b) = self.plant.sample_sensors_with_raw(&self.node.foc.spec);
            self.node.io.encoder_15b =
                BoardSpec::mech_rad_to_encoder_15b(self.plant.theta_mech_rad);
            self.node.io.adc1_idatar1 = raw_a as u32;
            self.node.io.adc2_idatar1 = raw_b as u32;
            let raw_vbus = ((self.plant.vbus_v / 11.234) * (4096.0 / 3.3) + 0.5)
                .clamp(0.0, 4095.0) as u32;
            let vsense_mv = 1430.0 - 4.3 * (self.plant.mcu_temp_c - 25.0);
            let raw_temp = (vsense_mv * (4096.0 / 3300.0) + 0.5).clamp(0.0, 4095.0) as u32;
            self.node.io.adc2_idatar2 = raw_vbus;
            self.node.io.adc1_idatar2 = raw_temp;
            self.node.io.adc2_rdatar = raw_vbus;
            self.node.io.adc1_rdatar = raw_temp;
        }

        #[inline]
        pub fn inject_explicit_step_pulse(&mut self, dir_pb8_high: bool) {
            if dir_pb8_high != self.last_dir_pb8_high {
                self.last_dir_pb8_high = dir_pb8_high;
                self.node.io.set_step_dir_pins(false, dir_pb8_high);
                self.node.on_dir_exti8_irq();
            }
            if (self.node.io.tim3_ctlr1 & TIM_CTLR1_CEN) != 0 {
                if (self.node.io.tim3_ctlr1 & TIM_CTLR1_DIR_DOWN) != 0 {
                    self.node.io.tim3_cnt = (self.node.io.tim3_cnt.wrapping_sub(1)) & 0xFFFF;
                } else {
                    self.node.io.tim3_cnt = (self.node.io.tim3_cnt.wrapping_add(1)) & 0xFFFF;
                }
            }
        }

        pub fn step_35us_no_speed_gen(&mut self) {
            let cycles_per_tick = 5_040u64; // 144 MHz / 28,571.429 Hz
            self.node.io.stk_cycles = self.node.io.stk_cycles.wrapping_add(cycles_per_tick);

            let mmio_ccr = [
                self.node.io.tim1_ccr[0] as u16,
                self.node.io.tim1_ccr[1] as u16,
                self.node.io.tim1_ccr[2] as u16,
                self.node.io.tim1_ccr[3] as u16,
            ];
            let bridge_live = (self.node.io.tim1_bdtr & TIM_BDTR_MOE) != 0
                && (self.node.io.tim1_ctlr1 & TIM_CTLR1_CEN) != 0
                && self.node.io.pb9_bridge_gate_high();
            self.plant.advance_pwm_period(mmio_ccr, bridge_live);
            self.sync_analog_and_encoder_mmio();
            let _ = self.node.on_tim1_up_foc_isr_28k57();
        }

        pub fn step_35us_at_cmd_speed(&mut self, omega_cmd_rad_s: f32) {
            let steps_per_rad = (k2foc_core::STEP_PULSES_PER_REV as f32) / core::f32::consts::TAU;
            let d_steps_f = omega_cmd_rad_s * k2foc_core::INNER_LOOP_DT_S * steps_per_rad;
            self.substep_accum += d_steps_f;

            while self.substep_accum >= 1.0 || self.substep_accum <= -1.0 {
                let want_pb8_high = if self.substep_accum >= 1.0 {
                    self.substep_accum -= 1.0;
                    true
                } else {
                    self.substep_accum += 1.0;
                    false
                };
                self.inject_explicit_step_pulse(want_pb8_high);
            }
            self.step_35us_no_speed_gen();
        }

        pub fn transact_rs485_raw(&mut self, addr: u8, payload: &[u8]) -> ([u8; 512], usize) {
            let mut wire = [0u8; 104];
            let n = encode_frame_no_alloc(addr, payload, &mut wire).expect("encode req");
            if self.is_nozzle_64b_bridge {
                assert!(n <= 64, "nozzle_mcu TX wire {n} B exceeds 64 B cap");
            }
            self.node.io.push_rs485_rx_bytes(&wire[..n]);
            self.node.poll_background_rs485();
            let (tx, tn) = self.node.io.take_tx_bytes();
            assert!(!self.node.io.pa0_was_high_during_tx && !self.node.io.pa0_rs485_de_high());
            if self.is_nozzle_64b_bridge {
                assert!(tn <= 55, "nozzle_mcu RX reply {tn} B exceeds 55 B cap");
            }
            (tx, tn)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    pub use super::sim_rig::{stamp_sim_factory_flash, SimFocHardwareRig};
    use crate::pac::*;
    use crate::protocol::*;
    use core::f32::consts::PI;
    use k2foc_core::{
        decode_frame_no_alloc, decode_trace_chunk_frame, encode_frame_no_alloc, StepperPlantTwin,
        ELEC_RAD_PER_ENCODER_COUNT, FUNC_TRACE_RING, MCU_SYSCLK_HZ,
        NEUTRAL_DUTIES_4PWM, TIM1_PWM_ARR, TRACE_RING_CAPACITY, TRACE_SUB_ARM,
        TRACE_SUB_READ_CHUNK, TRACE_SUB_STATUS,
    };

    impl SimFocHardwareRig {
        fn transact_rs485(&mut self, addr: u8, payload: &[u8]) -> std::vec::Vec<u8> {
            let (tx, tn) = self.transact_rs485_raw(addr, payload);
            tx[..tn].to_vec()
        }
    }

    fn send_req(node: &mut FocFirmwareNode<SimCh32v303Io>, addr: u8, payload: &[u8]) -> std::vec::Vec<u8> {
        let mut wire = [0u8; 104];
        let n = encode_frame_no_alloc(addr, payload, &mut wire).expect("encode req");
        node.io.push_rs485_rx_bytes(&wire[..n]);
        node.poll_background_rs485();
        let (tx, tn) = node.io.take_tx_bytes();
        assert!(
            !node.io.pa0_was_high_during_tx && !node.io.pa0_rs485_de_high(),
            "PA0 (MT6826S MTP/aux pin) must remain strictly LOW across all RS485 TX replies"
        );
        tx[..tn].to_vec()
    }

    #[test]
    fn peripheral_bringup_factory_cal_and_dual_shunt_mismatch_gates_work() {
        // Case A: 50 mOhm 023 build booted on a 20 mOhm 022 flash page -> caught BEFORE PB9 ever asserts!
        let mut bad_sim = SimCh32v303Io::new();
        stamp_sim_factory_flash(
            &mut bad_sim,
            214.5,
            true,
            0.02, // 20 mOhm extruder stored in flash!
            [0x10, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88],
        );
        let mut bad_node = FocFirmwareNode::new_const(
            bad_sim,
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
        );
        bad_node.boot_init();
        assert_ne!(bad_node.foc.error_bits & ERR_BIT_SHUNT_MISMATCH, 0);
        assert!(bad_node.io.pb3_stall_pin_high());
        bad_node.io.set_pb5_enable_active_low(true);
        let ccr = bad_node.on_tim1_up_foc_isr_28k57();
        assert_eq!(ccr, NEUTRAL_DUTIES_4PWM);
        assert!(!bad_node.io.pb9_bridge_gate_high());

        // Case B: Valid 50 mOhm 023 board (`327.68` MT6826S counts == `pi` electrical rad!)
        let mut sim = SimCh32v303Io::new();
        let expected_uuid = [0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0x07, 0x18];
        stamp_sim_factory_flash(&mut sim, 327.68, false, 0.05, expected_uuid);
        let mut node =
            FocFirmwareNode::new_const(sim, BoardVariant::Nema17Axis023, *b"k2foc_03_023");
        node.boot_init();
        assert_eq!(node.rs485.rs485_addr, 0xFE); // Pre-wake multi-drop safe default!

        assert!(node.cal.valid_flash_page);
        assert!((node.foc.elec_offset_rad - PI).abs() < 1.0e-5);
        assert_eq!(node.cal.dev_uuid, expected_uuid);
        assert_eq!(node.io.tim1_atrlr, TIM1_PWM_ARR as u32);
        assert_ne!(node.io.dma1_ch3_cfgr & (1 << 5), 0); // CIRC = 1!
        assert!(!node.io.pb9_bridge_gate_high());
        // Boot guard: `0x2000_1EC0` stays `0x8567` (ENTER_DFU) with `2.0 s` IWDG armed until
        // `isr_ticks >= 256` AND a full bidirectional unicast RS485 reply (`unicast_rx_ok >= 1 && tx_frames_ok >= 1`)!
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(node.io.iwdg_ctlr, IWDG_KEY_ENABLE);
        assert_eq!(node.io.iwdg_rldr, IWDG_RLDR_BOOT_GUARD_2S);
        assert!(!node.boot_confirmed);
        for _ in 0..300 {
            let _ = node.on_tim1_up_foc_isr_28k57();
        }
        node.poll_background_rs485();
        // Broadcast `0xFE 0x0E 0x01` straps `X = 0x81`, and still does NOT promote `0x2000_1EC0` because TX==0!
        node.io.set_step_dir_pins(false, false);
        let _ = send_req(&mut node, 0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);
        assert_eq!(node.rs485.rs485_addr, 0x81);
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert!(!node.boot_confirmed);
        assert!(node.io.iwdg_reload_count >= 2);
        // Once a valid unicast RS485 request+reply completes, `0x2000_1EC0` promotes to `0x5B25` (`NORMAL_APP`)!
        let _ = send_req(&mut node, 0x81, &[0x00, FUNC_VERSION]);
        assert!(node.boot_confirmed);
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_NORMAL_APP);

        // Case C: Single-drop `022` extruder answers `MOTOR_E_ADDR` broadcast `0xFF` `[0x00, 0x0E, 0x02]`
        // and honors first-frame `0x0B` DFU re-entry without promoting `0x2000_1EC0`!
        let mut ext_sim = SimCh32v303Io::new();
        stamp_sim_factory_flash(&mut ext_sim, 223.69, true, 0.02, expected_uuid);
        let mut ext_node =
            FocFirmwareNode::new_const(ext_sim, BoardVariant::ExtruderPancake022, *b"k2foc_03_022");
        ext_node.boot_init();
        for _ in 0..300 {
            let _ = ext_node.on_tim1_up_foc_isr_28k57();
        }
        let e_bcast_addr = send_req(&mut ext_node, 0xFF, &[0x00, FUNC_RS485_ADDR, 0x02]);
        let (ea, _, ef, ed) = decode_frame_no_alloc(&e_bcast_addr).expect("022 bcast 0x0e 0x02");
        assert_eq!((ea, ef, ed), (0x81, FUNC_RS485_ADDR, &[0x81][..]));

        let mut dfu_sim = SimCh32v303Io::new();
        stamp_sim_factory_flash(&mut dfu_sim, 180.0, false, 0.05, expected_uuid);
        let mut dfu_node =
            FocFirmwareNode::new_const(dfu_sim, BoardVariant::Nema17Axis023, *b"k2foc_03_023");
        dfu_node.boot_init();
        for _ in 0..300 {
            let _ = dfu_node.on_tim1_up_foc_isr_28k57();
        }
        let _ = send_req(&mut dfu_node, 0xFE, &[0x00, FUNC_ENTER_BOOTLOADER, 0x00]);
        assert!(dfu_node.hal.dfu_reset_pending);
        assert!(!dfu_node.boot_confirmed);
        assert_eq!(dfu_node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(dfu_node.io.iwdg_rldr, 2);
    }

    #[test]
    fn isr_pb5_kill_switch_cuts_power_in_35us_even_under_300b_frozen_main_loop_dma_flood() {
        // Reproduces the exact live K2 Plus hazard diagnosed on stock `mot2_002_081`:
        // 1. Motor X (`0x81`) is energized (`PB5 = LOW`) under load,
        // 2. Bus receives > 300 bytes of peer traffic (3x stock 100-byte non-circular DMA limit!)
        //    WITHOUT `poll_background_rs485()` running,
        // 3. Hardware `PB5` (`~EN`, `M84`) goes HIGH:
        //    - Stock `mot2_002_081` wedged its main loop and kept 28.571 kHz PWM active (`102 C` + 1 Hz cogging).
        //    - `k2foc-fw` cuts `PB9 = LOW` and neutralizes `TIM1_CH1..4` on the VERY NEXT `35 us` ISR tick,
        //      and its `256 B` circular `DMA1_Channel3` ring wraps cleanly and still answers RS485 afterwards!
        let mut sim = SimCh32v303Io::new();
        let spec = BoardSpec::NEMA17_AXIS_023;
        stamp_sim_factory_flash(&mut sim, 163.84, false, 0.05, [1, 2, 3, 4, 5, 6, 7, 8]);
        let mut node = FocFirmwareNode::new_const(sim, BoardVariant::Nema17Axis023, *b"k2foc_03_023");
        node.boot_init();
        node.io.set_step_dir_pins(false, false);
        let _ = send_req(&mut node, 0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);

        let mut plant = StepperPlantTwin::new(spec, 163.84 * ELEC_RAD_PER_ENCODER_COUNT, false, 0.0);
        node.io.set_pb5_enable_active_low(true);

        // Run through the 384-tick (13.44 ms) startup shunt probe + closed-loop ticks
        let mut ccr = NEUTRAL_DUTIES_4PWM;
        for _ in 0..440 {
            plant.advance_pwm_period(ccr, node.io.pb9_bridge_gate_high());
            node.io.encoder_15b = BoardSpec::mech_rad_to_encoder_15b(plant.theta_mech_rad);
            node.io.adc1_idatar1 = spec.current_a_to_adc(plant.ia_true_a, 2048.0, 1.0) as u32;
            node.io.adc2_idatar1 = spec.current_a_to_adc(plant.ib_true_a, 2048.0, 1.0) as u32;
            ccr = node.on_tim1_up_foc_isr_28k57();
        }
        assert_eq!(node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);
        assert!(node.io.pb9_bridge_gate_high());

        // Flood DMA1_Channel3 with 340 bytes of peer 0x82 frames while main loop is NOT polled!
        let mut peer_frame = [0u8; 90];
        let p_len = encode_frame_no_alloc(0x82, &[0x00, 0x08, 0x01, 0x02, 0x05, 0x06], &mut peer_frame)
            .unwrap();
        for _ in 0..34 {
            node.io.push_rs485_rx_bytes(&peer_frame[..p_len]);
        }

        // Now assert M84 (`PB5` HIGH = disabled) WITHOUT calling `poll_background_rs485()`!
        node.io.set_pb5_enable_active_low(false);
        let ccr_off = node.on_tim1_up_foc_isr_28k57();
        assert_eq!(ccr_off, NEUTRAL_DUTIES_4PWM);
        assert!(
            !node.io.pb9_bridge_gate_high(),
            "PB9 gate driver MUST drop LOW inside the 35 us ISR even when main loop hasn't polled"
        );

        // Now send a valid `0x0F` version query to `0x81` after the 340-byte flood and poll RS485:
        let reply = send_req(&mut node, 0x81, &[0x00, FUNC_VERSION]);
        let (addr, st, func, data) = decode_frame_no_alloc(&reply).expect("valid version reply");
        assert_eq!(addr, 0x81);
        assert_eq!(st, 0x00);
        assert_eq!(func, FUNC_VERSION);
        assert_eq!(data, b"k2foc_03_023");
    }

    #[test]
    fn rs485_wake_straps_params_telemetry_bootloader_jump_and_512_sample_0x17_trace_work() {
        let mut sim = SimCh32v303Io::new();
        let spec = BoardSpec::NEMA17_AXIS_023;
        let uuid = [0xDE, 0xAD, 0xBE, 0xEF, 0x42, 0x24, 0x11, 0x99];
        stamp_sim_factory_flash(&mut sim, 137.25, false, 0.05, uuid);
        let mut node = FocFirmwareNode::new_const(sim, BoardVariant::Nema17Axis023, *b"k2foc_03_023");
        node.boot_init();

        // 1. Test `0xFE 0x0E 0x01` broadcast wake across all 4 `0x81 + DIR + 2*STEP` combinations
        for (step_hi, dir_hi, exp_addr) in [
            (false, false, 0x81u8),
            (false, true, 0x82u8),
            (true, false, 0x83u8),
            (true, true, 0x84u8),
        ] {
            node.io.set_step_dir_pins(step_hi, dir_hi);
            let bcast_resp = send_req(&mut node, 0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);
            assert!(bcast_resp.is_empty(), "broadcast wake must never collide on TX");
            let hs = send_req(&mut node, exp_addr, &[0x00, FUNC_RS485_ADDR, 0x02]);
            let (a, _, f, d) = decode_frame_no_alloc(&hs).expect("handshake reply");
            assert_eq!((a, f, d), (exp_addr, FUNC_RS485_ADDR, &[exp_addr][..]));
        }

        // Re-latch as Y (`0x82`)
        node.io.set_step_dir_pins(false, true);
        let _ = send_req(&mut node, 0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);

        // 2. Test `0x12` dev_uuid & `0x06` RAM parameter write + apply + blocked write rejection + M84 LESO retention
        let uuid_rep = send_req(&mut node, 0x82, &[0x00, FUNC_DEV_UUID, 0x02]);
        assert_eq!(decode_frame_no_alloc(&uuid_rep).unwrap().3, &uuid);

        // Blocked calibration (`0x09`) and FAL (`0x5E`) writes must return `0xAF`
        for bad_pid in [0x09u8, 0x5Eu8, 0xCCu8] {
            let r = send_req(&mut node, 0x82, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, bad_pid, 1, 0, 0, 0]);
            assert_eq!(decode_frame_no_alloc(&r).unwrap().3, &[SYS_PARAM_UNREADABLE]);
        }

        // Tune `pos_kp = 310.0` (`0x46`) and `leso_ws = 4600.0` (`0x78`), then `APPLY` (`0x03`)
        let mut wr_kp = [0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0x46, 0, 0, 0, 0];
        wr_kp[4..8].copy_from_slice(&310.0_f32.to_le_bytes());
        assert_eq!(decode_frame_no_alloc(&send_req(&mut node, 0x82, &wr_kp)).unwrap().3, &[0x00]);

        let mut wr_ws = [0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0x78, 0, 0, 0, 0];
        wr_ws[4..8].copy_from_slice(&4600.0_f32.to_le_bytes());
        assert_eq!(decode_frame_no_alloc(&send_req(&mut node, 0x82, &wr_ws)).unwrap().3, &[0x00]);

        assert_eq!(
            decode_frame_no_alloc(&send_req(&mut node, 0x82, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_APPLY])).unwrap().3,
            &[0x00]
        );
        assert!((node.foc.pos_kp - 310.0).abs() < 1.0e-5);
        assert!((node.foc.leso.ws_rad_s - 4600.0).abs() < 1.0e-5);

        // Read back `0x1e` (`R_shunt = 0.05`) and `0x78` (`4600.0`)
        let r_sh = send_req(&mut node, 0x82, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0x1E]);
        let sh_val = f32::from_le_bytes(decode_frame_no_alloc(&r_sh).unwrap().3.try_into().unwrap());
        assert!((sh_val - 0.05).abs() < 1.0e-6);

        // 3. Arm `0x17` (`FUNC_TRACE_RING`, `decimation = 1`, `trigger_on_motion = 1`),
        //    run closed-loop 28.571 kHz SIL step motion until 512 samples fill, then stream all 512 samples!
        let arm_rep = send_req(&mut node, 0x82, &[0x00, FUNC_TRACE_RING, TRACE_SUB_ARM, 1, 1]);
        assert_eq!(decode_frame_no_alloc(&arm_rep).unwrap().3, &[0x00, 1]);

        let mut plant = StepperPlantTwin::new(
            spec,
            137.25 * ELEC_RAD_PER_ENCODER_COUNT,
            false,
            0.0,
        );
        plant.external_load_torque_nm = 0.005;
        node.io.set_pb5_enable_active_low(true);
        let mut ccr = NEUTRAL_DUTIES_4PWM;
        for tick in 0..2600u32 {
            node.io.stk_cycles += (MCU_SYSCLK_HZ / 28_571) as u64;
            // After startup shunt probe finishes (tick >= 400), feed hardware TIM3 step pulses
            if tick >= 400 && (tick % 3 == 0) {
                node.io.tim3_cnt = node.io.tim3_cnt.wrapping_add(1) & 0xFFFF;
            }
            plant.advance_pwm_period(ccr, node.io.pb9_bridge_gate_high());
            node.io.encoder_15b = BoardSpec::mech_rad_to_encoder_15b(plant.theta_mech_rad);
            node.io.adc1_idatar1 = spec.current_a_to_adc(plant.ia_true_a, 2048.0, 1.0) as u32;
            node.io.adc2_idatar1 = spec.current_a_to_adc(plant.ib_true_a, 2048.0, 1.0) as u32;
            ccr = node.on_tim1_up_foc_isr_28k57();
        }

        // Verify `LESO` `4600 rad/s` survived `PB5` `1 -> 0` re-enable!
        assert!((node.foc.leso.ws_rad_s - 4600.0).abs() < 1.0e-5);

        let st_rep = send_req(&mut node, 0x82, &[0x00, FUNC_TRACE_RING, TRACE_SUB_STATUS]);
        let st_data = decode_frame_no_alloc(&st_rep).unwrap().3;
        assert_eq!(u16::from_le_bytes([st_data[0], st_data[1]]) as usize, TRACE_RING_CAPACITY);
        assert_ne!(st_data[2] & (1 << 2), 0); // complete flag!

        let mut cursor = 0u16;
        let mut total_samples = 0usize;
        while (cursor as usize) < TRACE_RING_CAPACITY {
            let idx_le = cursor.to_le_bytes();
            let chunk_wire = send_req(
                &mut node,
                0x82,
                &[0x00, FUNC_TRACE_RING, TRACE_SUB_READ_CHUNK, idx_le[0], idx_le[1], 6],
            );
            assert!(
                chunk_wire.len() <= 58,
                "chunk wire len {} must stay <= 58 B (64 B nozzle_mcu & 100 B stock DMA safe)",
                chunk_wire.len()
            );
            let (start_i, decim, count, _samples) =
                decode_trace_chunk_frame(&chunk_wire).expect("valid 0x17 chunk");
            assert_eq!(start_i, cursor);
            assert_eq!(decim, 1);
            assert!((1..=6).contains(&count));
            cursor += count as u16;
            total_samples += count;
        }
        assert_eq!(total_samples, TRACE_RING_CAPACITY);

        // 4. Test `0x08` all 19 telemetry channels (`0x00..=0x12`) in one 82-byte reply
        let mut get19 = [0u8; 21];
        get19[0] = 0x00;
        get19[1] = FUNC_GET;
        for ch in 0..19u8 {
            get19[2 + ch as usize] = ch;
        }
        let get_rep = send_req(&mut node, 0x82, &get19);
        assert_eq!(get_rep.len(), 6 + 19 * 4); // 82 wire bytes <= 100 B!

        // 5. Disable motor (`PB5 = HIGH`) and verify `0x0B 0x00` writes `0x8567` to `0x2000_1EC0` and arms `IWDG`
        node.io.set_pb5_enable_active_low(false);
        let _ = node.on_tim1_up_foc_isr_28k57();
        let bl_rep = send_req(&mut node, 0x82, &[0x00, FUNC_ENTER_BOOTLOADER, 0x00]);
        assert_eq!(decode_frame_no_alloc(&bl_rep).unwrap().3, &[0x00]);
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(node.io.iwdg_ctlr, IWDG_KEY_ENABLE);
        assert!(!node.io.pb9_bridge_gate_high());
        // Even if a stray `TIM1_UP` fires before silicon reset completes, `dfu_reset_pending` keeps `PB9 = LOW`!
        let _ = node.on_tim1_up_foc_isr_28k57();
        assert!(!node.io.pb9_bridge_gate_high());
    }

    #[test]
    fn rehearse_stage0_and_5motor_k2plus_factory_cal_boot_and_cfs_coexistence() {
        // Live-verified K2 Plus (`F008`) factory calibration ranges across all 5 motors:
        // X=+296.36, Y=+482.09 (>360!), Z=-74.39 (<0!), Z1=+458.28 (>360!) counts (50 mOhm, inv=0);
        // E=+223.6904 counts (20 mOhm, inv=1, cont_oc=6.0s).
        let axis_configs = [
            (false, false, 0x81u8, 296.36_f32, [0xCD, 0xAB, 0x11, 0x22, 0x33, 0x44, 0x55, 0x01]),
            (false, true, 0x82u8, 482.09_f32, [0xCD, 0xAB, 0x11, 0x22, 0x33, 0x44, 0x55, 0x02]),
            (true, false, 0x83u8, -74.39_f32, [0xCD, 0xAB, 0x11, 0x22, 0x33, 0x44, 0x55, 0x03]),
            (true, true, 0x84u8, 458.28_f32, [0xCD, 0xAB, 0x11, 0x22, 0x33, 0x44, 0x55, 0x04]),
        ];
        let mut bus_axes: std::vec::Vec<SimFocHardwareRig> = axis_configs
            .iter()
            .map(|&(_, _, _, off, uuid)| {
                SimFocHardwareRig::new_from_k2plus_cal(
                    BoardVariant::Nema17Axis023,
                    *b"k2foc_03_023",
                    off,
                    false,
                    0.05,
                    1.0,
                    uuid,
                    BoardSpec::NEMA17_AXIS_023,
                    off,
                    false,
                    1.2e-5,
                    false,
                )
            })
            .collect();
        let mut ext_e = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.6904,
            true,
            0.02,
            1.0,
            [0x5A, 0x5A, 0xE0, 0x22, 0x99, 0x88, 0x77, 0x66],
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.6904,
            true,
            0.8e-5,
            true,
        );

        // Before `0xFE 0x0E 0x01` wake, all 4 `/dev/ttyS5` axes sit at `0xFE` so probing `0x81` causes 0 collisions!
        for rig in &mut bus_axes {
            assert_eq!(rig.node.rs485.rs485_addr, 0xFE);
            assert!(rig.transact_rs485(0x81, &[0x00, FUNC_VERSION]).is_empty());
        }

        // Strap `STEP`/`DIR` pins per motor and broadcast `0xFE 0x0E 0x01` across shared `/dev/ttyS5`
        for (rig, &(step_hi, dir_hi, exp_addr, off, uuid)) in
            bus_axes.iter_mut().zip(axis_configs.iter())
        {
            rig.node.io.set_step_dir_pins(step_hi, dir_hi);
            assert!(rig.transact_rs485(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]).is_empty());
            assert_eq!(rig.node.rs485.rs485_addr, exp_addr);
            // Broadcast `0xFF 0x0E 0x02` (`MOTOR_E_ADDR`) & CFS `0xFF 0x0B 0x01` on `/dev/ttyS5` MUST elicit 0 replies & 0 DFU resets!
            assert!(rig.transact_rs485(0xFF, &[0x00, FUNC_RS485_ADDR, 0x02]).is_empty());
            assert!(rig.transact_rs485(0xFF, &[0x00, FUNC_ENTER_BOOTLOADER, 0x01]).is_empty());
            assert!(!rig.node.hal.dfu_reset_pending);

            for _ in 0..260 {
                rig.step_35us_at_cmd_speed(0.0);
            }
            let ver = rig.transact_rs485(exp_addr, &[0x00, FUNC_VERSION]);
            assert_eq!(decode_frame_no_alloc(&ver).unwrap().3, b"k2foc_03_023");
            assert!(rig.node.boot_confirmed);
            let uid = rig.transact_rs485(exp_addr, &[0x00, FUNC_DEV_UUID, 0x02]);
            assert_eq!(decode_frame_no_alloc(&uid).unwrap().3, &uuid);
            let off_rep =
                rig.transact_rs485(exp_addr, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0x09]);
            let read_off =
                f32::from_le_bytes(decode_frame_no_alloc(&off_rep).unwrap().3.try_into().unwrap());
            assert!((read_off - off).abs() < 1.0e-3);
        }

        // Meanwhile single-drop `022` `E` behind `nozzle_mcu` answers `0xFF 0x0E 0x02` with `0x81` and reports `0xB5 = 6.0 s`!
        for _ in 0..260 {
            ext_e.step_35us_at_cmd_speed(0.0);
        }
        let e_disc = ext_e.transact_rs485(0xFF, &[0x00, FUNC_RS485_ADDR, 0x02]);
        assert_eq!(decode_frame_no_alloc(&e_disc).unwrap().3, &[0x81]);
        assert!(ext_e.node.boot_confirmed);
        let b5_rep = ext_e.transact_rs485(0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0xB5]);
        let b5_s =
            f32::from_le_bytes(decode_frame_no_alloc(&b5_rep).unwrap().3.try_into().unwrap());
        assert!((b5_s - 6.0).abs() < 1.0e-5);
    }

    #[test]
    fn rehearse_stage4_extruder_022_dfu_escape_probation_graduation_64b_trace_and_6s_load() {
        let uuid_e = [0x5A, 0x5A, 0x02, 0x20, 0xAA, 0xBB, 0xCC, 0xDD];

        // Phase 1: Passive boot (`PB5 = HIGH`) + immediate `0x0B 0x00` DFU round-trip escape BEFORE first bridge enable!
        let mut passive_e = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.6904,
            true,
            0.02,
            1.0,
            uuid_e,
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.6904,
            true,
            0.8e-5,
            true,
        );
        for _ in 0..300 {
            passive_e.step_35us_at_cmd_speed(0.0);
        }
        assert!(!passive_e.node.io.pb9_bridge_gate_high());
        let ack = passive_e.transact_rs485(0x81, &[0x00, FUNC_ENTER_BOOTLOADER, 0x00]);
        assert_eq!(decode_frame_no_alloc(&ack).unwrap().3, &[0x00]);
        assert!(passive_e.node.hal.dfu_reset_pending);
        assert_eq!(passive_e.node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(passive_e.node.io.iwdg_rldr, 2);

        // Phase 2: Full closed-loop `022` bring-up (`inv=1`, `20 mOhm`, `+223.6904` counts, `probation_active` -> graduation!)
        let mut ext = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.6904,
            true,
            0.02,
            1.0,
            uuid_e,
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.6904,
            true,
            0.8e-5,
            true,
        );
        assert!(ext.node.foc.probation_active);
        let _ = ext.transact_rs485(0x81, &[0x00, FUNC_TRACE_RING, TRACE_SUB_ARM, 1, 1]);

        // Assert `PB5 = LOW` (`~EN`): runs `384`-tick differential d-axis shunt probe (`R_meas ~= 2.40 Ohm`)
        ext.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            ext.step_35us_at_cmd_speed(0.0);
        }
        assert_eq!(ext.node.foc.error_bits, 0);
        assert_eq!(ext.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);
        assert!((ext.node.hal.measured_loop_r_ohm - 2.40).abs() < 0.35);
        assert!(ext.node.io.pb9_bridge_gate_high());

        // Extrude `+` (`PB8 = HIGH` counts UP!) and retract `-` (`PB8 = LOW` counts DOWN!)
        let th0 = ext.plant.theta_mech_rad;
        for _ in 0..2_400 {
            ext.step_35us_at_cmd_speed(14.0);
        }
        assert!(
            ext.plant.theta_mech_rad > th0 + 0.8,
            "PB8=HIGH must drive positive extrusion angle"
        );
        assert!(
            !ext.node.foc.probation_active,
            "verified positive mechanical work must graduate probation_active -> false"
        );
        let th_peak = ext.plant.theta_mech_rad;
        for _ in 0..2_400 {
            ext.step_35us_at_cmd_speed(-14.0);
        }
        assert!(
            ext.plant.theta_mech_rad < th_peak - 0.8,
            "PB8=LOW must drive negative retraction angle"
        );
        assert_eq!(ext.node.foc.error_bits, 0);

        // Stream all 512 trace samples through the `<= 64 B`-enforced `nozzle_mcu` transparent bridge!
        let mut cursor = 0u16;
        while (cursor as usize) < TRACE_RING_CAPACITY {
            let idx = cursor.to_le_bytes();
            let chunk = ext.transact_rs485(
                0x81,
                &[0x00, FUNC_TRACE_RING, TRACE_SUB_READ_CHUNK, idx[0], idx[1], 6],
            );
            let (_, _, cnt, _) = decode_trace_chunk_frame(&chunk).unwrap();
            cursor += cnt as u16;
        }
        assert_eq!(cursor as usize, TRACE_RING_CAPACITY);

        // Survive a `1.8 s` (`51,500` ticks) high-viscosity extrusion load (`0.128 N*m` -> `~2.76 A > 2.625 A`)
        // thanks to `022`'s `6.0 s` `cont_oc_trip_s` window (`023`'s `1.0 s` window would have tripped!)
        ext.plant.external_load_torque_nm = 0.128;
        for _ in 0..51_500 {
            ext.step_35us_at_cmd_speed(10.0);
        }
        assert_eq!(ext.node.foc.error_bits, 0, "022 6.0s window must tolerate 1.8s 2.75A extrusion burst");
    }

    #[test]
    fn rehearse_stage5_corexy_coupled_adc_clip_antiwindup_fwc_and_homing_stall() {
        // Couple real K2 Plus `X` (`+296.36` counts) and `Y` (`+482.09` counts) `023` nodes (`50 mOhm` -> `+-1.65 A` ADC clip!)
        let mut rig_a = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            296.36,
            false,
            0.05,
            1.0,
            [1; 8],
            BoardSpec::NEMA17_AXIS_023,
            296.36,
            false,
            1.5e-5,
            false,
        );
        let mut rig_b = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            482.09,
            false,
            0.05,
            1.0,
            [2; 8],
            BoardSpec::NEMA17_AXIS_023,
            482.09,
            false,
            1.5e-5,
            false,
        );
        rig_a.node.io.set_step_dir_pins(false, false);
        let _ = rig_a.transact_rs485(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);
        rig_b.node.io.set_step_dir_pins(false, true);
        let _ = rig_b.transact_rs485(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);

        rig_a.node.io.set_pb5_enable_active_low(true);
        rig_b.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            rig_a.step_35us_at_cmd_speed(0.0);
            rig_b.step_35us_at_cmd_speed(0.0);
        }

        // High-acceleration + `165 rad/s` FWC sprint exceeding `1.65 A` (`50 mOhm` ADC clip):
        // verifies `adc_rail_saturated` anti-windup prevents `24 V` PI runaway and keeps cross-axis skew tiny!
        let a0 = rig_a.plant.theta_mech_rad;
        let b0 = rig_b.plant.theta_mech_rad;
        let mut saw_high_current_above_adc_clip = false;
        let mut peak_true_phase_a = 0.0_f32;
        let mut saw_fwc = false;
        for k in 0..3_200u32 {
            let t = (k as f32) * k2foc_core::INNER_LOOP_DT_S;
            let w = if t < 0.055 {
                (3200.0 * t).min(165.0)
            } else {
                (165.0 - 3200.0 * (t - 0.055)).max(0.0)
            };
            rig_a.step_35us_at_cmd_speed(w);
            rig_b.step_35us_at_cmd_speed(-w);
            let cur_peak = rig_a.plant.ia_true_a.abs().max(rig_a.plant.ib_true_a.abs());
            peak_true_phase_a = peak_true_phase_a.max(cur_peak);
            if cur_peak > 1.70 {
                saw_high_current_above_adc_clip = true;
            }
            if rig_a.node.foc.id_ref_a < -0.05 {
                saw_fwc = true;
            }
        }
        assert_eq!(rig_a.node.foc.error_bits, 0);
        assert_eq!(rig_b.node.foc.error_bits, 0);
        assert!(saw_high_current_above_adc_clip, "sprint must exercise >1.65A 023 ADC saturation anti-windup");
        assert!(
            peak_true_phase_a <= 4.60,
            "ADC-clipped cur_kp clamp must prevent >4.6A proportional overdrive, got {peak_true_phase_a:.2}A"
        );
        assert!(saw_fwc, "sprint above 120 rad/s must engage negative-id FWC");
        let da_mm = (rig_a.plant.theta_mech_rad - a0) * (40.0 / core::f32::consts::TAU);
        let db_mm = (rig_b.plant.theta_mech_rad - b0) * (40.0 / core::f32::consts::TAU);
        let settled_y_skew_um = (0.5 * (-da_mm - db_mm)).abs() * 1000.0;
        assert!(settled_y_skew_um < 20.0, "settled CoreXY skew {settled_y_skew_um:.2} um");

        // Sensorless `0.70 A` `HomingStall` asserts physical `PB3` pin on bumper contact!
        let _ = rig_a.transact_rs485(0x81, &[0x00, FUNC_STALL_MODE, 0x01]);
        rig_a.plant.bumper_stop_rad = Some(rig_a.plant.theta_mech_rad + 0.06);
        for _ in 0..1_400 {
            rig_a.step_35us_at_cmd_speed(12.0);
            if rig_a.node.io.pb3_stall_pin_high() {
                break;
            }
        }
        assert!(rig_a.node.io.pb3_stall_pin_high());
    }

    #[test]
    fn fault_inject_shunt_cal_adc_encoder_probation_runaway_neg_dir_and_45s_comms_deadman() {
        // 1. Blank/corrupt calibration page -> permanent `ERR_BIT_CAL_INVALID` + `PB3 = HIGH` + `PB9 = LOW`!
        let blank_sim = SimCh32v303Io::new();
        let mut blank_node =
            FocFirmwareNode::new_const(blank_sim, BoardVariant::ExtruderPancake022, *b"k2foc_03_022");
        blank_node.boot_init();
        assert_ne!(blank_node.foc.error_bits & ERR_BIT_CAL_INVALID, 0);
        assert!(blank_node.io.pb3_stall_pin_high());
        let _ = send_req(&mut blank_node, 0x81, &[0x00, FUNC_PROTECTION, 0x05]);
        assert_ne!(blank_node.foc.error_bits & ERR_BIT_CAL_INVALID, 0, "CAL_INVALID must be permanent");

        // 2. Broken ADC zero-current op-amp (`0` LSB) -> permanent `ERR_BIT_ADC_FAULT` + `PB3 = HIGH`!
        let mut bad_adc_sim = SimCh32v303Io::new();
        stamp_sim_factory_flash(&mut bad_adc_sim, 223.69, true, 0.02, [3; 8]);
        bad_adc_sim.adc1_idatar1 = 0;
        bad_adc_sim.encoder_15b = 20_687;
        let mut bad_adc_node =
            FocFirmwareNode::new_const(bad_adc_sim, BoardVariant::ExtruderPancake022, *b"k2foc_03_022");
        bad_adc_node.boot_init();
        assert_ne!(bad_adc_node.foc.error_bits & ERR_BIT_ADC_FAULT, 0);
        assert!(bad_adc_node.io.pb3_stall_pin_high());
        // Disarmed boot still publishes live encoder position (`0x10`) and ADC diagnostic `0xF0`!
        let enc_resp = send_req(&mut bad_adc_node, 0x81, &[0x00, FUNC_GET, 0x10]);
        assert_eq!(i32::from_le_bytes(enc_resp[5..9].try_into().unwrap()), 20_687);
        let diag_resp =
            send_req(&mut bad_adc_node, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0xF0]);
        let diag_bits = u16::from_le_bytes([diag_resp[5], diag_resp[6]]);
        assert_ne!(diag_bits & (1 << 2), 0, "expected avg OOB diag bit in 0xF0, got 0x{diag_bits:x}");
        let mut ok_sim = SimCh32v303Io::new();
        stamp_sim_factory_flash(&mut ok_sim, 223.69, true, 0.02, [5; 8]);
        let mut ok_node =
            FocFirmwareNode::new_const(ok_sim, BoardVariant::ExtruderPancake022, *b"k2foc_03_022");
        ok_node.boot_init();
        let ok_diag = send_req(&mut ok_node, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0xF0]);
        assert_eq!(u16::from_le_bytes([ok_diag[5], ok_diag[6]]), 0);
        // Verify read-only `0xF2..0xF5` (`min_a`, `max_a`, `min_b`, `max_b`) cal bounds readback
        for (pid, expected) in [(0xF2u8, 0u16), (0xF3, 0), (0xF4, 2048), (0xF5, 2048)] {
            let r = send_req(&mut bad_adc_node, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, pid]);
            assert_eq!(u16::from_le_bytes([r[5], r[6]]), expected, "pid=0x{pid:02x}");
        }
        for pid in 0xF2u8..=0xF5 {
            let r = send_req(&mut ok_node, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, pid]);
            assert_eq!(u16::from_le_bytes([r[5], r[6]]), 2048, "pid=0x{pid:02x}");
        }

        // 3. Dynamic physical shunt/winding mismatch during startup probe (`022` fw + `0.02` flash on physical `023` `0.78 Ohm / 50 mOhm` plant!)
        let mut cross_plant = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.69,
            true,
            0.02,
            1.0,
            [4; 8],
            BoardSpec::NEMA17_AXIS_023,
            223.69,
            true,
            0.0,
            true,
        );
        cross_plant.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            cross_plant.step_35us_at_cmd_speed(0.0);
        }
        assert_ne!(cross_plant.node.foc.error_bits & ERR_BIT_SHUNT_MISMATCH, 0);
        assert!(cross_plant.node.io.pb3_stall_pin_high());
        assert!(!cross_plant.node.io.pb9_bridge_gate_high());

        // 4. `180-deg` wrong `elec_offset` (`+327.68` counts off!) caught either by signed startup probe OR
        //    clamped at `<= 4.5 V` by `probation_active` and tripped by `ERR_BIT_PHASE_RUNAWAY` in `<= 45 ms`!
        let mut wrong_off = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.69 + 327.68, // 180 electrical degrees inverted!
            true,
            0.02,
            1.0,
            [5; 8],
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.69,
            true,
            0.8e-5,
            true,
        );
        wrong_off.node.io.set_pb5_enable_active_low(true);
        for _ in 0..2_000 {
            wrong_off.step_35us_at_cmd_speed(10.0);
            if wrong_off.node.foc.error_bits != 0 {
                break;
            }
        }
        assert_ne!(wrong_off.node.foc.error_bits, 0, "180-deg commutation error must trip fault");
        assert!(!wrong_off.node.io.pb9_bridge_gate_high());
        assert!(wrong_off.node.io.pb3_stall_pin_high());

        // 5. Closed-loop stability with `motion_dir = -1.0` on `022` (`inv = 1`) — proves Bug #1 fix!
        let mut neg_dir = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.6904,
            true,
            0.02,
            -1.0, // Inverted motion_dir!
            [6; 8],
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.6904,
            true,
            0.8e-5,
            true,
        );
        neg_dir.node.io.set_pb5_enable_active_low(true);
        let th_init = neg_dir.plant.theta_mech_rad;
        for _ in 0..1_800 {
            neg_dir.step_35us_at_cmd_speed(12.0);
        }
        assert_eq!(neg_dir.node.foc.error_bits, 0);
        assert!(neg_dir.plant.theta_mech_rad < th_init - 0.3, "motion_dir=-1 must track -theta cleanly");

        // 6. Mid-sprint `MT6826S` SPI disconnect (`ERR_BIT_ENCODER_READ`) and mid-sprint `ADC` `JEOC` timeout (`ERR_BIT_ADC_FAULT`)
        neg_dir.node.io.encoder_timeout = true;
        neg_dir.step_35us_at_cmd_speed(12.0);
        assert_ne!(neg_dir.node.foc.error_bits & ERR_BIT_ENCODER_READ, 0);
        assert!(!neg_dir.node.io.pb9_bridge_gate_high());
        assert!(neg_dir.node.io.pb3_stall_pin_high());

        let mut jeoc_rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.6904,
            true,
            0.02,
            1.0,
            [7; 8],
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.6904,
            true,
            0.8e-5,
            true,
        );
        jeoc_rig.node.io.set_pb5_enable_active_low(true);
        jeoc_rig.node.io.adc_jeoc_timeout = true;
        jeoc_rig.step_35us_at_cmd_speed(0.0);
        assert_ne!(jeoc_rig.node.foc.error_bits & ERR_BIT_ADC_FAULT, 0);
        assert!(jeoc_rig.node.io.pb3_stall_pin_high());

        // 7. Periodic `ticks_since_pet >= 512` `IWDG` reload, stalled-ISR starvation, early RS485 before 256 ticks,
        //    and `45.0 s` (`BOOT_COMMS_DEADMAN_TICKS`) auto-DFU fallback when TX fails or host never handshakes!
        let mut dm_sim = SimCh32v303Io::new();
        stamp_sim_factory_flash(&mut dm_sim, 223.69, true, 0.02, [8; 8]);
        let mut dm_node =
            FocFirmwareNode::new_const(dm_sim, BoardVariant::ExtruderPancake022, *b"k2foc_03_022");
        dm_node.boot_init();
        // Early unicast frame at tick 10 (< 256): stays `0x8567` until tick >= 256!
        for _ in 0..10 {
            let _ = dm_node.on_tim1_up_foc_isr_28k57();
        }
        dm_node.io.usart3_tc_fail = true; // Simulate broken TX line (`tx_frames_ok` stays 0!)
        let _ = send_req(&mut dm_node, 0x81, &[0x00, FUNC_VERSION]);
        assert!(!dm_node.boot_confirmed);
        assert_eq!(dm_node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);

        // Advance `600` ticks -> periodic `ticks_since_pet >= 512` reloads `IWDG`, while stalled ISR does NOT reload!
        let reloads_0 = dm_node.io.iwdg_reload_count;
        for _ in 0..600 {
            let _ = dm_node.on_tim1_up_foc_isr_28k57();
        }
        dm_node.poll_background_rs485();
        let reloads_1 = dm_node.io.iwdg_reload_count;
        assert!(reloads_1 > reloads_0);
        dm_node.poll_background_rs485(); // 0 new ISR ticks -> must NOT reload IWDG!
        assert_eq!(dm_node.io.iwdg_reload_count, reloads_1);

        // At `45.0 s` (`BOOT_COMMS_DEADMAN_TICKS`) without bidirectional handshake -> auto-DFU reset!
        dm_node.isr_ticks = BOOT_COMMS_DEADMAN_TICKS;
        dm_node.poll_background_rs485();
        assert!(dm_node.hal.dfu_reset_pending);
        assert_eq!(dm_node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(dm_node.io.iwdg_rldr, 2);

        // 8. UVLO (`12.0 V < 16.0 V`) holds `shunt_probe = Pending` and `PB9 = LOW` without burning the
        //    one-shot startup probe, then passes cleanly once `Vbus` ramps to `24.55 V` even under `333 ns`
        //    (`24`-count) H-bridge deadtime, and `0x08` ch `0x10` returns `i32` `0..32767` encoder counts!
        let mut uv_rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::ExtruderPancake022,
            *b"k2foc_03_022",
            223.6904,
            true,
            0.02,
            1.0,
            [9; 8],
            BoardSpec::EXTRUDER_PANCAKE_022,
            223.6904,
            true,
            0.8e-5,
            true,
        );
        uv_rig.plant.deadtime_counts = 38; // 528 ns live C30 H-bridge deadtime!
        uv_rig.plant.vbus_v = 12.0; // Brownout / ramping 24 V PSU
        uv_rig.node.hal.cached_vbus_v = 12.0;
        uv_rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..300 {
            uv_rig.step_35us_at_cmd_speed(0.0);
        }
        assert_eq!(uv_rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Pending);
        assert!(!uv_rig.node.io.pb9_bridge_gate_high());
        assert_eq!(uv_rig.node.foc.error_bits, 0);

        uv_rig.plant.vbus_v = 24.55;
        for _ in 0..420 {
            uv_rig.step_35us_at_cmd_speed(0.0);
        }
        assert_eq!(uv_rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);
        assert_eq!(uv_rig.node.foc.error_bits, 0);
        let rep_10 = uv_rig.transact_rs485(0x81, &[0x00, FUNC_GET, 0x10]);
        let (_, _, _, enc_pos_b) = decode_frame_no_alloc(&rep_10).expect("0x08 ch 0x10 reply");
        assert_eq!(enc_pos_b.len(), 4);
        let enc_pos_i32 = i32::from_le_bytes([enc_pos_b[0], enc_pos_b[1], enc_pos_b[2], enc_pos_b[3]]);
        assert!(
            (0..32768).contains(&enc_pos_i32),
            "0x08 ch 0x10 must encode i32 15-bit encoder counts, got {enc_pos_i32}"
        );
    }

    #[test]
    fn sil_dirty_bootloader_200m_steps_gravity_z_probation_early_steps_sweep_and_023_jam() {
        // 1. Dirty RS485 bootloader handoff: PLL locked on HSI/2, dirty PFIC, ADC EOC latency,
        //    sticky USART3 FE, RX loopback echo trap when RE=1, and IWDG PVU|RVU busy countdown!
        let mut dirty_rig = SimFocHardwareRig::new_with_sim_io(
            SimCh32v303Io::dirty_bootloader_preset(),
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            296.36,
            false,
            0.05,
            1.0,
            [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0x01],
            BoardSpec::NEMA17_AXIS_023,
            296.36,
            false,
            1.2e-5,
            false,
        );
        // Never leave `APB2` GPIO reset bits set, reach 144 MHz HSE*12, clear PFIC, avoid dual trigger
        assert_eq!(dirty_rig.node.io.rcc_cfgr0 & (RCC_CFGR0_PLLSRC_HSE | RCC_CFGR0_PLLMUL12 | RCC_CFGR0_SW_MASK),
            RCC_CFGR0_PLLSRC_HSE | RCC_CFGR0_PLLMUL12 | RCC_CFGR0_SW_PLL);
        assert_eq!(dirty_rig.node.io.rcc_apb2prstr, 0);
        assert!(!dirty_rig.node.io.adc2_dual_trigger_violation);
        assert_eq!(dirty_rig.node.io.pfic_ithresdr, 0);
        assert_eq!(
            dirty_rig.node.io.pfic_ienr2,
            (1u32 << (IRQN_EXTI9_5 - 32)) | (1u32 << (IRQN_TIM1_UP - 32))
        );
        assert!(dirty_rig.node.hal.cached_vbus_v > 20.0);
        assert_eq!(dirty_rig.node.io.usart3_statr & USART_STATR_ERR_MASK, 0);

        // Wake & confirm loopback echo suppression leaves RX DMA clean on reply
        assert!(dirty_rig.transact_rs485(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]).is_empty());
        let addr = dirty_rig.node.rs485.rs485_addr;
        for _ in 0..260 {
            dirty_rig.step_35us_at_cmd_speed(0.0);
        }
        let ver_rep = dirty_rig.transact_rs485(addr, &[0x00, FUNC_VERSION]);
        assert_eq!(decode_frame_no_alloc(&ver_rep).unwrap().3, b"k2foc_03_023");
        dirty_rig.node.poll_background_rs485();
        assert_eq!(dirty_rig.node.rs485.rx_frames_ok, 2); // No self-echo loop!

        // 2. 200,000,000-step (`1.2e9` print ticks) f32 mantissa soak: forward + reverse 6,400 steps!
        dirty_rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            dirty_rig.step_35us_at_cmd_speed(0.0);
        }
        dirty_rig.node.foc.step_28k57(false, dirty_rig.node.io.encoder_15b, 0.0, 0.0, 24.5, 35.0, 200_000_000, None);
        dirty_rig.node.hal.tim3_step_total = 200_000_000;
        for _ in 0..800 {
            dirty_rig.step_35us_at_cmd_speed(20.0);
        }
        for _ in 0..800 {
            dirty_rig.step_35us_at_cmd_speed(-20.0);
        }
        for _ in 0..1_500 {
            dirty_rig.step_35us_at_cmd_speed(0.0);
        }
        assert_eq!(dirty_rig.node.foc.error_bits, 0);
        let err_200m = k2foc_core::wrap_angle_pi_f32(
            dirty_rig.node.foc.pos_ref_rad - dirty_rig.node.foc.pos_fdb_unwrapped_rad,
        );
        assert!(err_200m.abs() < 0.015, "200M-step residual error {err_200m:.5} too high");

        // 3. Gravity-assisted Dual-Z downward move during `probation_active` graduates cleanly,
        //    whereas 180-deg inverted electrical phase STILL trips `ERR_BIT_PHASE_RUNAWAY`!
        let mut z_rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            100.0,
            false,
            0.05,
            1.0,
            [3; 8],
            BoardSpec::NEMA17_AXIS_023,
            100.0,
            false,
            1.5e-5,
            false,
        );
        z_rig.plant.spec.r_phase_ohm = 2.95; // Live Z/Z1 leadscrew loop R ~= 3.35 Ohm
        z_rig.plant.deadtime_counts = 38; // 528 ns live C30 H-bridge deadtime
        z_rig.node.foc.pos_kp = 100.0;
        z_rig.node.foc.spd_kp = 0.035;
        z_rig.node.foc.spd_ki = 2.0;
        z_rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            z_rig.step_35us_at_cmd_speed(0.0);
        }
        assert!(
            (z_rig.node.foc.r_loop_eff_ohm - 3.35).abs() < 0.25,
            "expected measured Z r_loop_eff_ohm ~3.35 Ohm, got {} (probe={:?} err={:#x} meas={} fc={} id1={} id2={})",
            z_rig.node.foc.r_loop_eff_ohm,
            z_rig.node.hal.shunt_probe,
            z_rig.node.foc.error_bits,
            z_rig.node.hal.measured_loop_r_ohm,
            z_rig.node.hal.shunt_probe_fault_code,
            z_rig.node.hal.shunt_probe_avg_id1_ma,
            z_rig.node.hal.shunt_probe_avg_id_ma
        );
        z_rig.plant.external_load_torque_nm = -0.06; // Gravity assists downward motion once moving
        for _ in 0..6_000 {
            z_rig.step_35us_at_cmd_speed(15.0);
        }
        assert_eq!(z_rig.node.foc.error_bits, 0);
        assert!(!z_rig.node.foc.probation_active);

        let mut bad_phase = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            100.0,
            false,
            0.05,
            1.0,
            [4; 8],
            BoardSpec::NEMA17_AXIS_023,
            427.68, // 180 electrical deg off!
            false,
            1.2e-5,
            false,
        );
        bad_phase.node.io.set_pb5_enable_active_low(true);
        for _ in 0..3_000 {
            bad_phase.step_35us_at_cmd_speed(18.0);
        }
        assert_ne!(
            bad_phase.node.foc.error_bits & k2foc_core::ERR_BIT_PHASE_RUNAWAY,
            0
        );

        // 4. Early steps arriving during the 9 ms shunt probe are preserved & mid-probe PB5 glitch resets cleanly
        let mut early_rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            150.0,
            false,
            0.05,
            1.0,
            [5; 8],
            BoardSpec::NEMA17_AXIS_023,
            150.0,
            false,
            1.2e-5,
            false,
        );
        let th_start = early_rig.plant.theta_mech_rad;
        early_rig.node.io.set_pb5_enable_active_low(true);
        for k in 0..384u16 {
            if k >= 20 && k < 260 && (k % 10) == 0 {
                early_rig.inject_explicit_step_pulse(true); // 24 early positive steps!
            }
            early_rig.step_35us_no_speed_gen();
        }
        assert_eq!(early_rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);
        for _ in 0..2_000 {
            early_rig.step_35us_no_speed_gen();
        }
        let expected_disp = 24.0 * (core::f32::consts::TAU / (k2foc_core::STEP_PULSES_PER_REV as f32));
        let actual_disp = early_rig.plant.theta_mech_rad - th_start;
        assert!((actual_disp - expected_disp).abs() < 0.01, "early steps lost: {actual_disp} vs {expected_disp}");

        let mut glitch_rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            150.0,
            false,
            0.05,
            1.0,
            [6; 8],
            BoardSpec::NEMA17_AXIS_023,
            150.0,
            false,
            1.2e-5,
            false,
        );
        glitch_rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..100 {
            glitch_rig.step_35us_no_speed_gen();
        }
        assert!(matches!(glitch_rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Running { .. }));
        glitch_rig.node.io.set_pb5_enable_active_low(false);
        glitch_rig.step_35us_no_speed_gen();
        assert_eq!(glitch_rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Pending);
        glitch_rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            glitch_rig.step_35us_no_speed_gen();
        }
        assert_eq!(glitch_rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);

        // 5. 35 us-quantized speed sweep (`5, 50, 200, 500, 800 mm/s` -> `0.785 .. 125.66 rad/s` on 40mm/rev)
        for &mm_s in &[5.0_f32, 50.0, 200.0, 500.0, 800.0] {
            let omega = (mm_s / 40.0) * core::f32::consts::TAU;
            for k in 0..400u16 {
                let ramp = (k as f32 + 1.0) / 400.0;
                early_rig.step_35us_at_cmd_speed(omega * ramp);
            }
            for _ in 0..800 {
                early_rig.step_35us_at_cmd_speed(omega);
            }
            for k in 0..400u16 {
                let ramp = 1.0 - (k as f32 + 1.0) / 400.0;
                early_rig.step_35us_at_cmd_speed(omega * ramp);
            }
            for _ in 0..400 {
                early_rig.step_35us_at_cmd_speed(0.0);
            }
            assert_eq!(early_rig.node.foc.error_bits, 0, "faulted at {mm_s} mm/s");
        }
        // Negative-step TIM3 DIR_DOWN edge on `sim_rig::inject_explicit_step_pulse(false)`
        early_rig.inject_explicit_step_pulse(false);
        early_rig.step_35us_no_speed_gen();

        // 6. 023 sustained > 1.65 A ADC-clipped jam trips `ERR_BIT_CONT_OVERCURRENT`!
        let mut jam_rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            150.0,
            false,
            0.05,
            1.0,
            [7; 8],
            BoardSpec::NEMA17_AXIS_023,
            150.0,
            false,
            1.2e-5,
            false,
        );
        jam_rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..420 {
            jam_rig.step_35us_at_cmd_speed(0.0);
        }
        for _ in 0..3_000 {
            jam_rig.step_35us_at_cmd_speed(15.0);
        }
        jam_rig.node.foc.spec.track_err_limit_rad = 999.0; // Isolate thermal OC path
        jam_rig.node.foc.spec.cont_oc_trip_s = 0.25;
        jam_rig.plant.bumper_stop_rad = Some(jam_rig.plant.theta_mech_rad + 0.002);
        for _ in 0..16_000 {
            jam_rig.step_35us_at_cmd_speed(20.0);
            if (jam_rig.node.foc.error_bits & k2foc_core::ERR_BIT_CONT_OVERCURRENT) != 0 {
                break;
            }
        }
        assert!(
            jam_rig.plant.theta_mech_rad > 0.0,
            "jammed rotor must stay pinned at bumper without reverse runaway (th={:.3}, wm={:.2})",
            jam_rig.plant.theta_mech_rad,
            jam_rig.plant.omega_mech_rad_s
        );
        assert_ne!(
            jam_rig.node.foc.error_bits & k2foc_core::ERR_BIT_CONT_OVERCURRENT,
            0,
            "expected sustained >1.65A ADC-clipped jam to trip CONT_OVERCURRENT (error_bits={:#x}, th={:.3}, wm={:.2})",
            jam_rig.node.foc.error_bits,
            jam_rig.plant.theta_mech_rad,
            jam_rig.plant.omega_mech_rad_s
        );
    }

    #[test]
    fn standby_sleep_wfi_exti5_wake_sw_reenable_and_zazen_pwm_park_work() {
        let mut rig = SimFocHardwareRig::new_from_k2plus_cal(
            BoardVariant::Nema17Axis023,
            *b"k2foc_03_023",
            180.0,
            false,
            0.05,
            1.0,
            [0x55; 8],
            BoardSpec::NEMA17_AXIS_023,
            180.0,
            false,
            1.2e-5,
            false,
        );
        // PB5 -> EXTI5, PB11 -> EXTI11 Event, PFIC_SCTLR == WFITOWFE (Sleep WFE), SRAMEN|FLITFEN preserved
        assert_eq!(rig.node.io.afio_exticr2 & 0x00F0, 0x0010);
        assert_eq!(rig.node.io.afio_exticr3 & 0xF00F, 0x1001);
        assert_eq!(rig.node.io.pfic_sctlr, PFIC_SCTLR_WFITOWFE);
        assert_eq!(
            rig.node.io.rcc_ahbpcenr & (RCC_AHB_DMA1EN | RCC_AHB_SRAMEN | RCC_AHB_FLITFEN),
            RCC_AHB_DMA1EN | RCC_AHB_SRAMEN | RCC_AHB_FLITFEN
        );
        assert_ne!(rig.node.io.exti_ftenr & EXTI_LINE5_PB5_EN, 0);
        assert_ne!(rig.node.io.exti_intenr & EXTI_LINE5_PB5_EN, 0);
        assert_ne!(rig.node.io.exti_ftenr & EXTI_LINE11_PB11_RX, 0);
        assert_ne!(rig.node.io.exti_evenr & EXTI_LINE11_PB11_RX, 0);
        assert_eq!(rig.node.io.exti_intenr & EXTI_LINE11_PB11_RX, 0);

        // 1. Before boot_confirmed: stays awake at RPTCR=1 so 45 s boot comms-deadman is untouched
        for _ in 0..270 {
            rig.step_35us_no_speed_gen();
        }
        assert!(!rig.node.boot_confirmed);
        assert!(!rig.node.hal.standby_sleep_active);
        assert!(!rig.node.should_enter_wfi(true));
        assert_eq!(rig.node.io.tim1_rptcr, crate::hal::TIM1_RPTCR_ACTIVE);

        // 2. Confirm boot via wake + unicast 0x0F version query, then release DIR back to idle HIGH
        rig.node.io.set_step_dir_pins(false, false);
        let _ = rig.transact_rs485(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]);
        rig.node.io.set_step_dir_pins(false, true);
        let ver = rig.transact_rs485(0x81, &[0x00, FUNC_VERSION]);
        assert_eq!(decode_frame_no_alloc(&ver).unwrap().3, b"k2foc_03_023");
        assert!(rig.node.boot_confirmed);
        assert_eq!(rig.node.rs485_stay_awake_ticks, RS485_STAY_AWAKE_TICKS);
        assert!(!rig.node.should_enter_wfi(true)); // 30 ms RS-485 burst keepalive active!

        // 3. First disabled tick after boot_confirmed enters standby immediately:
        //    MOE=0, PB9=LOW, ADON=0, RPTCR=63 (892.9 Hz / 1.12 ms), PC13 parked Hi-Z (IOPCEN=0)
        rig.step_35us_no_speed_gen();
        assert!(rig.node.hal.standby_sleep_active);
        assert!(rig.node.hal.pc13_led_parked);
        assert_eq!(rig.node.io.rcc_apb2pcenr & RCC_APB2_IOPCEN, 0);
        assert_eq!((rig.node.io.gpioc_cfghr >> 20) & 0xF, GPIO_MODE_AIN);
        assert_eq!(rig.node.io.tim1_psc, crate::hal::TIM1_PSC_ACTIVE);
        assert_eq!(rig.node.io.tim1_rptcr, crate::hal::TIM1_RPTCR_STANDBY);
        assert_eq!(rig.node.io.tim1_bdtr, 0);
        assert!(!rig.node.io.pb9_bridge_gate_high());
        assert_eq!(rig.node.io.adc1_ctlr2 & ADC_CTLR2_ADON, 0);
        assert_eq!(rig.node.io.adc2_ctlr2 & ADC_CTLR2_ADON, 0);

        // Mutate bus voltage, die temp, and rotor angle; first run 180 ticks (~201.6 ms < 250 ms dwell)
        // in Phase-1 144 MHz standby (verify PLL stays ON, RPTCR=63, BRR=313, 13.95 Hz polling)
        rig.plant.vbus_v = 25.2;
        rig.plant.mcu_temp_c = 28.0;
        rig.plant.theta_mech_rad = 1.25;
        let spi_before = rig.node.io.spi1_transfer_count;
        let adc_before = rig.node.io.adc_trigger_count;
        let iwdg_before = rig.node.io.iwdg_reload_count;
        let mut adc_off_ticks = 0u32;
        for _ in 0..180 {
            rig.sync_analog_and_encoder_mmio();
            let ccr = rig.node.on_tim1_up_foc_isr_28k57();
            assert_eq!(ccr, NEUTRAL_DUTIES_4PWM);
            if (rig.node.io.adc1_ctlr2 & ADC_CTLR2_ADON) == 0 {
                adc_off_ticks += 1;
            }
            rig.node.poll_background_rs485();
        }
        assert!(!rig.node.hal.clock_scaled_6mhz, "must stay at 144 MHz during 250 ms quiet dwell");
        assert_eq!(rig.node.io.tim1_rptcr, crate::hal::TIM1_RPTCR_STANDBY);
        assert_eq!(rig.node.io.usart3_brr, USART3_BRR_230400_AT_72MHZ);
        assert!(rig.node.should_enter_wfi(true));
        assert!(!rig.node.should_enter_wfi(false));

        // 3b. PB11 == LOW (active start bit) blocks downclock even after dwell expires!
        rig.node.io.set_pb11_rx_idle_high(false);
        for _ in 0..60 {
            rig.sync_analog_and_encoder_mmio();
            let _ = rig.node.on_tim1_up_foc_isr_28k57();
            rig.node.poll_background_rs485();
        }
        assert_eq!(rig.node.deep_clock_idle_ticks, 0);
        assert!(
            !rig.node.hal.clock_scaled_6mhz,
            "PB11 == LOW must block 144 -> 6 MHz clock switch!"
        );
        rig.node.io.set_pb11_rx_idle_high(true);
        // If PB5 asserts LOW right before critical-section downclock, refuse downclock!
        rig.node.io.set_pb5_enable_active_low(true);
        assert!(!rig.node.maybe_enter_deep_clock_standby(true));
        rig.node.io.set_pb5_enable_active_low(false);
        rig.node.io.exti_intfr = 0;

        // Next quiet poll enters Phase-2 6 MHz HSE deep standby (`PLLON=0`, `HPRE=/2`, `PPRE1=/1`,
        // `BRR=26`, `PSC=7`, `RPTCR=3`, `ADC1/2+SPI1+IOPC` clocks gated off)!
        rig.node.poll_background_rs485();
        assert!(rig.node.hal.clock_scaled_6mhz);
        assert_eq!(rig.node.hal.clock_scale_entries, 1);
        assert_eq!(rig.node.io.rcc_cfgr0 & RCC_CFGR0_SW_MASK, RCC_CFGR0_SW_HSE);
        assert_eq!(rig.node.io.rcc_cfgr0 & RCC_CFGR0_HPRE_MASK, RCC_CFGR0_HPRE_DIV2);
        assert_eq!(rig.node.io.rcc_ctlr & (RCC_CTLR_PLLON | RCC_CTLR_HSION), 0);
        assert_eq!(rig.node.io.usart3_brr, USART3_BRR_230400_AT_6MHZ);
        assert_eq!(rig.node.io.tim1_psc, crate::hal::TIM1_PSC_STANDBY_6MHZ);
        assert_eq!(rig.node.io.tim1_rptcr, crate::hal::TIM1_RPTCR_STANDBY_6MHZ);
        assert_eq!(rig.node.io.rcc_apb2pcenr & RCC_APB2_STANDBY_GATE_MASK, 0);
        assert_eq!(rig.node.io.rcc_apb2pcenr & RCC_APB2_IOPCEN, 0);

        // Run 100 ticks in 6 MHz HSE deep standby (`100 x 13.44 ms = 1.344 s` wall clock)
        for _ in 0..100 {
            rig.sync_analog_and_encoder_mmio();
            let ccr = rig.node.on_tim1_up_foc_isr_28k57();
            assert_eq!(ccr, NEUTRAL_DUTIES_4PWM);
            if (rig.node.io.adc1_ctlr2 & ADC_CTLR2_ADON) == 0 {
                adc_off_ticks += 1;
            }
            rig.node.poll_background_rs485();
        }
        assert!(!rig.node.io.apb1_overclock_violation);
        assert!(!rig.node.io.usart3_baud_mismatch_during_tx);
        assert!(!rig.node.io.gated_periph_access_violation);

        let spi_delta = rig.node.io.spi1_transfer_count - spi_before;
        let adc_delta = rig.node.io.adc_trigger_count - adc_before;
        let iwdg_delta = rig.node.io.iwdg_reload_count - iwdg_before;
        assert!(
            (8..=13).contains(&spi_delta),
            "expected ~9-10 SPI reads across 144 MHz + 6 MHz standby, got {spi_delta}"
        );
        assert!(
            (8..=13).contains(&adc_delta),
            "expected ~9-10 ADC scans across 144 MHz + 6 MHz standby, got {adc_delta}"
        );
        assert!(
            adc_off_ticks >= 250,
            "expected ADC ADON=0 on >=89% of standby ticks, got {adc_off_ticks}/280"
        );
        assert!(
            iwdg_delta >= 50,
            "expected IWDG petted every ~27 ms across 1.6 s standby, got {iwdg_delta}"
        );
        assert!((rig.node.foc.vbus_v - 25.2).abs() < 0.25);
        assert!((rig.node.foc.mcu_temp_c - 28.0).abs() < 1.5);
        assert!((rig.node.foc.pos_fdb_unwrapped_rad - 1.25).abs() < 0.01);

        // RS-485 0x08 telemetry & 0x06 0xFD live clock diag answer DIRECTLY at 6 MHz HSE
        // WITHOUT waking the 144 MHz PLL!
        let telem = rig.transact_rs485(0x81, &[0x00, FUNC_GET, 0x01, 0x02]);
        assert!(decode_frame_no_alloc(&telem).is_some());
        let diag_fd = rig.transact_rs485(0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0xFD]);
        let diag_val = u16::from_le_bytes(decode_frame_no_alloc(&diag_fd).unwrap().3.try_into().unwrap());
        assert_eq!(
            diag_val & 0x00FB,
            0x00FB,
            "0xFD diag must prove standby+6MHz+SWS_HSE+PLLOFF+BRR26+APB2_GATED+HSIOFF_HPRE2, got 0x{diag_val:04x}"
        );
        assert_eq!(diag_val >> 8, 1);
        assert!(rig.node.hal.clock_scaled_6mhz, "RS-485 polls must keep PLL powered down!");
        assert!(!rig.node.io.usart3_baud_mismatch_during_tx);
        assert_eq!(rig.node.rs485_stay_awake_ticks, RS485_STAY_AWAKE_TICKS);
        assert!(!rig.node.should_enter_wfi(true));

        // 4. Hardware PB5 falling edge wakes via EXTI5 directly out of 6 MHz HSE:
        //    restores 144 MHz PLL + BRR=313 + APB2 clocks + PC13 OUT_PP + PSC=0 + RPTCR=1 + ADON=1,
        //    runs 2-tick (70 µs) ADC warmup while preserving early TIM3 steps!
        let th_wake_start = rig.plant.theta_mech_rad;
        rig.node.io.set_pb5_enable_active_low(true);
        assert_ne!(rig.node.io.exti_intfr & EXTI_LINE5_PB5_EN, 0);
        rig.node.on_dir_exti8_irq();
        assert_eq!(rig.node.io.exti_intfr & EXTI_LINE5_PB5_EN, 0);
        assert!(!rig.node.hal.standby_sleep_active);
        assert!(!rig.node.hal.clock_scaled_6mhz);
        assert!(!rig.node.hal.pc13_led_parked);
        assert_eq!((rig.node.io.gpioc_cfghr >> 20) & 0xF, GPIO_MODE_OUT_PP_50MHZ);
        assert_ne!(rig.node.io.rcc_apb2pcenr & RCC_APB2_IOPCEN, 0);
        assert_eq!(rig.node.io.rcc_cfgr0 & RCC_CFGR0_SW_MASK, RCC_CFGR0_SW_PLL);
        assert_eq!(rig.node.io.rcc_cfgr0 & RCC_CFGR0_HPRE_MASK, 0);
        assert_ne!(rig.node.io.rcc_ctlr & RCC_CTLR_PLLON, 0);
        assert_eq!(rig.node.io.usart3_brr, USART3_BRR_230400_AT_72MHZ);
        assert_eq!(
            rig.node.io.rcc_apb2pcenr & RCC_APB2_STANDBY_GATE_MASK,
            RCC_APB2_STANDBY_GATE_MASK
        );
        assert_eq!(rig.node.io.tim1_psc, crate::hal::TIM1_PSC_ACTIVE);
        assert_eq!(rig.node.io.tim1_rptcr, crate::hal::TIM1_RPTCR_ACTIVE);
        assert_ne!(rig.node.io.adc1_ctlr2 & ADC_CTLR2_ADON, 0);
        assert_ne!(rig.node.io.adc2_ctlr2 & ADC_CTLR2_ADON, 0);
        assert_eq!(rig.node.hal.adc_warmup_ticks, crate::hal::ADC_WAKE_WARMUP_TICKS);
        assert!(!rig.node.io.apb1_overclock_violation);
        assert!(!rig.node.io.gated_periph_access_violation);

        // Active-mode WFE sleep is enabled once RS-485 keepalive expires while motor stays active (never downclocks!)
        rig.node.rs485_stay_awake_ticks = 0;
        assert!(rig.node.should_enter_wfi(true));
        assert!(!rig.node.maybe_enter_deep_clock_standby(true));

        // First 2 ticks: warmup guard (no bridge power yet, early steps preserved via anchor!)
        rig.step_35us_no_speed_gen();
        assert_eq!(rig.node.hal.adc_warmup_ticks, 1);
        assert!(!rig.node.io.pb9_bridge_gate_high());
        for _ in 0..8 {
            rig.inject_explicit_step_pulse(true);
        }
        rig.step_35us_no_speed_gen();
        assert_eq!(rig.node.hal.adc_warmup_ticks, 0);
        assert!(!rig.node.io.pb9_bridge_gate_high());

        // Shunt probe + closed-loop settle: all 8 early steps arrive cleanly with zero fault!
        for _ in 0..3_000 {
            rig.step_35us_no_speed_gen();
        }
        assert_eq!(rig.node.hal.shunt_probe, crate::hal::ShuntProbeStatus::Passed);
        assert_eq!(rig.node.foc.error_bits, 0);
        assert_ne!(rig.node.io.tim1_bdtr & TIM_BDTR_MOE, 0);
        assert!(rig.node.io.pb9_bridge_gate_high());
        let exp_disp = 8.0 * (core::f32::consts::TAU / (k2foc_core::STEP_PULSES_PER_REV as f32));
        let act_disp = rig.plant.theta_mech_rad - th_wake_start;
        assert!(
            (act_disp - exp_disp).abs() < 0.006,
            "early steps during EXTI5 wakeup warmup lost: {act_disp} vs {exp_disp}"
        );

        // Graduate probation via a smooth move, then settle at an unloaded detent standstill
        // (> 1.0 s) and verify `zazen_pwm_parked` parks sub-deadtime PWM at `[2520; 4]`!
        for _ in 0..3_000 {
            rig.step_35us_at_cmd_speed(15.0);
        }
        for k in (0..400u16).rev() {
            rig.step_35us_at_cmd_speed(15.0 * (k as f32) / 400.0);
        }
        assert!(!rig.node.foc.probation_active);
        rig.plant.spec.cogging_torque_nm = 0.0;
        rig.plant.deadtime_counts = 0; // Remove artificial deadtime dither to test exact equilibrium park
        let mut parked_ticks = 0u32;
        for _ in 0..40_000u32 {
            rig.step_35us_at_cmd_speed(0.0);
            if rig.node.foc.zazen_pwm_parked {
                parked_ticks += 1;
            }
        }
        assert!(rig.node.foc.zazen_active);
        assert!(
            rig.node.foc.zazen_pwm_parked && parked_ticks > 1_000,
            "unloaded equilibrium standstill must engage zazen_pwm_parked (parked_ticks={parked_ticks}, iq={:.4})",
            rig.node.foc.iq_ref_a
        );
        assert_eq!(
            [
                rig.node.io.tim1_ccr[0] as u16,
                rig.node.io.tim1_ccr[1] as u16,
                rig.node.io.tim1_ccr[2] as u16,
                rig.node.io.tim1_ccr[3] as u16,
            ],
            NEUTRAL_DUTIES_4PWM
        );
        // Resume motion from zazen_pwm_parked with zero fault!
        for _ in 0..1_000 {
            rig.step_35us_at_cmd_speed(-12.0);
        }
        assert!(!rig.node.foc.zazen_pwm_parked);
        assert_eq!(rig.node.foc.error_bits, 0);

        // Under external gravity load (like Z/Z1), `zazen_pwm_parked` must STAY disengaged!
        rig.plant.external_load_torque_nm = 0.06;
        for _ in 0..40_000 {
            rig.step_35us_at_cmd_speed(0.0);
        }
        assert!(rig.node.foc.zazen_active);
        assert!(!rig.node.foc.zazen_pwm_parked);
        assert_eq!(rig.node.foc.error_bits, 0);
        rig.plant.external_load_torque_nm = 0.0;

        // 5. Software 0x05 disable (`0x01`) -> 144 MHz standby -> 6 MHz HSE standby ->
        //    0x05 re-enable (`0x02`) fallback (without a new PB5 edge!) restores 144 MHz PLL!
        let _ = rig.transact_rs485(0x81, &[0x00, FUNC_CONTROL, 0x01]);
        rig.step_35us_no_speed_gen();
        assert!(rig.node.hal.standby_sleep_active);
        assert_eq!(rig.node.io.tim1_bdtr, 0);
        for _ in 0..240 {
            rig.sync_analog_and_encoder_mmio();
            let _ = rig.node.on_tim1_up_foc_isr_28k57();
            rig.node.poll_background_rs485();
        }
        assert!(rig.node.hal.clock_scaled_6mhz);
        assert_eq!(rig.node.hal.clock_scale_entries, 2);
        let _ = rig.transact_rs485(0x81, &[0x00, FUNC_CONTROL, 0x02]);
        rig.step_35us_no_speed_gen(); // hits fallback exit_standby_sleep_fast + 1st warmup tick
        assert!(!rig.node.hal.standby_sleep_active);
        assert!(!rig.node.hal.clock_scaled_6mhz);
        assert!(!rig.node.hal.pc13_led_parked);
        assert_eq!(rig.node.io.rcc_cfgr0 & RCC_CFGR0_SW_MASK, RCC_CFGR0_SW_PLL);
        assert_eq!(rig.node.io.usart3_brr, USART3_BRR_230400_AT_72MHZ);
        assert_eq!(rig.node.io.tim1_psc, crate::hal::TIM1_PSC_ACTIVE);
        assert_eq!(rig.node.io.tim1_rptcr, crate::hal::TIM1_RPTCR_ACTIVE);
        for _ in 0..500 {
            rig.step_35us_no_speed_gen();
        }
        assert!(rig.node.io.pb9_bridge_gate_high());
        assert_eq!(rig.node.foc.error_bits, 0);
        assert!(!rig.node.io.apb1_overclock_violation);
        assert!(!rig.node.io.usart3_baud_mismatch_during_tx);
        assert!(!rig.node.io.gated_periph_access_violation);
    }
}
