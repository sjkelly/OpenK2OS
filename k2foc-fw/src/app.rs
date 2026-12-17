//! Top-level `#![no_std]` `CH32V303CBT6` FOC servo firmware node (`FocFirmwareNode`),
//! unifying `Ch32FocHal`, `k2foc_core::FocController`, read-only `0x0802_2C00` factory
//! calibration, and `Rs485Server` (`0x05..0x17`).

use k2foc_core::{
    BoardSpec, BoardVariant, FocController, ERR_BIT_ENCODER_READ, ERR_BIT_SHUNT_MISMATCH,
    TIM1_PWM_ARR,
};

use crate::cal_flash::{load_factory_calibration, LoadedCalibration};
use crate::hal::Ch32FocHal;
use crate::pac::{ChipIo, TIM1_BASE, TIM_INTFR_OFF};
use crate::protocol::Rs485Server;

pub struct FocFirmwareNode<IO: ChipIo> {
    pub io: IO,
    pub hal: Ch32FocHal,
    pub foc: FocController,
    pub cal: LoadedCalibration,
    pub rs485: Rs485Server,
    pub isr_ticks: u32,
    pub boot_confirmed: bool,
    last_iwdg_isr_ticks: u32,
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
                elec_offset_deg: 0.0,
                elec_offset_rad: 0.0,
                elec_offset_err_deg: 0.0,
                phase_order_invert: default_inv,
                motion_dir: 1.0,
                stored_r_shunt_ohm: spec.r_shunt_ohm,
                stored_amp_gain_v_v: spec.amp_gain_v_v,
                dev_uuid: [0u8; 8],
            },
            rs485: Rs485Server::new_const(0x81, version_tag, &spec),
            isr_ticks: 0,
            boot_confirmed: false,
            last_iwdg_isr_ticks: 0,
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
        self.cal = load_factory_calibration(&self.io, &self.foc.spec);
        if self.cal.valid_flash_page {
            self.foc.elec_offset_rad = self.cal.elec_offset_rad;
            self.foc.phase_order_invert = self.cal.phase_order_invert;
        }
        if self.cal.stored_shunt_mismatch {
            self.foc.error_bits |= ERR_BIT_SHUNT_MISMATCH;
        }
        self.hal.init_hardware(&mut self.io, self.cal.motion_dir);
        self.boot_confirmed = false;
        self.last_iwdg_isr_ticks = 0;
        // Default wake address before broadcast `0x0E 0x01` is `0x81` (also works immediately for
        // single-drop extruder `0x81` on `nozzle_mcu`!)
        self.rs485.rs485_addr = 0x81;
    }

    /// `EXTI9_5_IRQHandler` (`PB8` `DIR` edge): flips `TIM3->CTLR1.DIR` in silicon (`< 0.25 µs`).
    #[inline]
    pub fn on_dir_exti8_irq(&mut self) {
        self.hal.on_exti8_dir_irq(&mut self.io);
    }

    /// `TIM1_UP_IRQHandler` (`28.571 kHz`, `35.0 µs` hard real-time FOC ISR):
    ///
    /// Safety invariant #1: checks hardware `PB5` (`~EN`, active-LOW), software control enable,
    /// and latched faults **inside the ISR itself** — if disabled or faulted, cuts `PB9 = LOW`
    /// and neutralizes `TIM1_CH1..4` in `<= 35 µs` regardless of main-loop state!
    pub fn on_tim1_up_foc_isr_28k57(&mut self) -> [u16; 4] {
        // Clear `TIM1->INTFR.UIF` immediately
        self.io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        self.isr_ticks = self.isr_ticks.wrapping_add(1);

        let pb5_en_low = self.hal.is_pb5_enable_low(&self.io) && self.rs485.sw_control_enabled;
        let (ia_a, ib_a_raw) = self.hal.read_phase_currents_ab(&self.io, &self.foc.spec);
        let (step_total, latest_edge) = self.hal.sample_tim3_steps_and_stk(&self.io);
        self.hal
            .tick_aux_28k57(&mut self.io, self.foc.error_bits != 0);

        // Fast hardware kill-switch inside the 28.571 kHz ISR before any PWM gate assertion!
        if !pb5_en_low || self.foc.error_bits != 0 {
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            let enc = self
                .hal
                .read_mt6826s_15b(&mut self.io)
                .unwrap_or(self.hal.last_encoder_15b);
            let ccr = self.foc.step_28k57(
                false,
                enc,
                ia_a,
                ib_a_raw,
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
        if let Some(probe_res) = self.hal.step_startup_shunt_probe(
            &mut self.io,
            &self.foc.spec,
            self.foc.elec_offset_rad,
            self.foc.phase_order_invert,
            ia_a,
            ib_a_raw,
        ) {
            return match probe_res {
                Ok(ccr) => ccr,
                Err(err_bit) => {
                    self.foc.error_bits |= err_bit;
                    self.foc.pb9_bridge_enabled = false;
                    self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
                    let mid = TIM1_PWM_ARR / 2;
                    [mid, mid, mid, mid]
                }
            };
        }

        let Some(enc_15b) = self.hal.read_mt6826s_15b(&mut self.io) else {
            self.foc.error_bits |= ERR_BIT_ENCODER_READ;
            self.foc.pb9_bridge_enabled = false;
            self.hal.force_bridge_off_and_neutral_pwm(&mut self.io);
            let mid = TIM1_PWM_ARR / 2;
            return [mid, mid, mid, mid];
        };

        let ccr = self.foc.step_28k57(
            true,
            enc_15b,
            ia_a,
            ib_a_raw,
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

    /// Cooperative background RS485 protocol poll (drains circular `256 B` `DMA1_Channel3` RX ring)
    /// and brick-proof `IWDG` + `0x2000_1EC0` boot health supervisor:
    /// - Pets `IWDG` only while `TIM1_UP` (`28.571 kHz` ISR) advances and `!dfu_reset_pending`.
    /// - Keeps `0x2000_1EC0 == 0x8567` (`ENTER_DFU`) until `isr_ticks >= 256` AND `rx_frames_ok >= 1`,
    ///   then promotes `0x2000_1EC0` to `0x5B25` (`NORMAL_APP`).
    #[inline]
    pub fn poll_background_rs485(&mut self) {
        self.rs485
            .poll(&mut self.io, &mut self.hal, &mut self.foc, &self.cal);
        if !self.hal.dfu_reset_pending {
            let ticks_since_pet = self.isr_ticks.wrapping_sub(self.last_iwdg_isr_ticks);
            if (self.last_iwdg_isr_ticks == 0 && self.isr_ticks > 0) || ticks_since_pet >= 512 {
                self.hal.pet_watchdog(&mut self.io);
                self.last_iwdg_isr_ticks = self.isr_ticks;
            }
            if !self.boot_confirmed && self.isr_ticks >= 256 && self.rs485.rx_frames_ok >= 1 {
                self.hal.confirm_normal_app_boot(&mut self.io);
                self.boot_confirmed = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cal_flash::*;
    use crate::pac::*;
    use crate::protocol::*;
    use core::f32::consts::PI;
    use k2foc_core::{
        decode_frame_no_alloc, decode_trace_chunk_frame, encode_frame_no_alloc, StepperPlantTwin,
        FACTORY_CAL_FLASH_KEY, FUNC_TRACE_RING, MCU_SYSCLK_HZ, TRACE_RING_CAPACITY, TRACE_SUB_ARM,
        TRACE_SUB_READ_CHUNK, TRACE_SUB_STATUS,
    };

    fn stamp_sim_factory_flash(
        sim: &mut SimCh32v303Io,
        elec_offset_deg: f32,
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
            CAL_OFF_ELEC_OFFSET_DEG_F32,
            elec_offset_deg,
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
        bad_node.io.set_pb5_enable_active_low(true);
        let ccr = bad_node.on_tim1_up_foc_isr_28k57();
        assert_eq!(ccr, [1260, 1260, 1260, 1260]);
        assert!(!bad_node.io.pb9_bridge_gate_high());

        // Case B: Valid 50 mOhm 023 board + electrical plant -> verifies 144 MHz PLL, TIM1, TIM3, circular DMA
        let mut sim = SimCh32v303Io::new();
        let expected_uuid = [0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0x07, 0x18];
        stamp_sim_factory_flash(&mut sim, 180.0, false, 0.05, expected_uuid);
        let mut node =
            FocFirmwareNode::new_const(sim, BoardVariant::Nema17Axis023, *b"k2foc_03_023");
        node.boot_init();

        assert!(node.cal.valid_flash_page);
        assert!((node.foc.elec_offset_rad - PI).abs() < 1.0e-5);
        assert_eq!(node.cal.dev_uuid, expected_uuid);
        assert_eq!(node.io.tim1_atrlr, TIM1_PWM_ARR as u32);
        assert_ne!(node.io.dma1_ch3_cfgr & (1 << 5), 0); // CIRC = 1!
        assert!(!node.io.pb9_bridge_gate_high());
        // Boot guard: `0x2000_1EC0` stays `0x8567` (ENTER_DFU) with `2.0 s` IWDG armed until
        // BOTH `isr_ticks >= 256` AND `rx_frames_ok >= 1` are confirmed!
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(node.io.iwdg_ctlr, IWDG_KEY_ENABLE);
        assert_eq!(node.io.iwdg_rldr, IWDG_RLDR_BOOT_GUARD_2S);
        assert!(!node.boot_confirmed);
        for _ in 0..300 {
            let _ = node.on_tim1_up_foc_isr_28k57();
        }
        node.poll_background_rs485();
        // Still `0x8567` because zero RS485 frames have been received yet!
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert!(!node.boot_confirmed);
        assert!(node.io.iwdg_reload_count >= 2);
        // Once a valid RS485 frame arrives, `0x2000_1EC0` promotes to `0x5B25` (`NORMAL_APP`)!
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
        stamp_sim_factory_flash(&mut sim, 90.0, false, 0.05, [1, 2, 3, 4, 5, 6, 7, 8]);
        let mut node = FocFirmwareNode::new_const(sim, BoardVariant::Nema17Axis023, *b"k2foc_03_023");
        node.boot_init();

        let mut plant = StepperPlantTwin::new(spec, PI * 0.5, false, 0.0);
        node.io.set_pb5_enable_active_low(true);

        // Run through the 256-tick (8.96 ms) startup shunt probe + 100 closed-loop ticks
        let mut ccr = [1260u16; 4];
        for _ in 0..360 {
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
        assert_eq!(ccr_off, [1260, 1260, 1260, 1260]);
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

        let mut plant = StepperPlantTwin::new(spec, 137.25 * (PI / 180.0), false, 0.0);
        plant.external_load_torque_nm = 0.005;
        node.io.set_pb5_enable_active_low(true);
        let mut ccr = [1260u16; 4];
        for tick in 0..2600u32 {
            node.io.stk_cycles += (MCU_SYSCLK_HZ / 28_571) as u64;
            // After startup shunt probe finishes (tick >= 260), feed hardware TIM3 step pulses
            if tick >= 270 && (tick % 3 == 0) {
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

        // 5. Disable motor (`PB5 = HIGH`) and verify `0x0B` writes `0x8567` to `0x2000_1EC0` and arms `IWDG`
        node.io.set_pb5_enable_active_low(false);
        let _ = node.on_tim1_up_foc_isr_28k57();
        let bl_rep = send_req(&mut node, 0x82, &[0x00, FUNC_ENTER_BOOTLOADER]);
        assert_eq!(decode_frame_no_alloc(&bl_rep).unwrap().3, &[0x00]);
        assert_eq!(node.io.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
        assert_eq!(node.io.iwdg_ctlr, IWDG_KEY_ENABLE);
        assert!(!node.io.pb9_bridge_gate_high());
    }
}
