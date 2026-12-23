//! `#![no_std]` `0xF7` RS485 protocol server for `k2foc-fw`, compatible with stock
//! `k2busd` / `k2klippy` (`0x05`, `0x06`, `0x08` all 19 channels `0x00..=0x12`, `0x0B`
//! bootloader re-entry, `0x0C` fault query/clear, `0x0E` `0x81 + DIR + 2*STEP` wake &
//! handshake, `0x0F` version, `0x11` `PB3` stall modes, `0x12` `dev_uuid`, `0x13`/`0x14`
//! details) plus Phase 2/3 **`0x17` (`FUNC_TRACE_RING`)** `<= 58 B` DMA-safe post-move
//! `512`-sample SRAM burst readout.

use k2foc_core::{
    abs_f32, clamp_f32, crc8_maxim07, encode_frame_no_alloc, max_f32, wrap_angle_2pi_f32,
    BoardSpec, FocController, StallPinMode, FRAME_HEAD, FUNC_TRACE_RING, PERMANENT_BOOT_ERROR_MASK,
    STEP_PULSES_PER_REV, TRACE_SUB_ARM, TRACE_SUB_READ_CHUNK, TRACE_SUB_STATUS,
    WARN_BIT_COMM_ERROR,
};

use crate::cal_flash::LoadedCalibration;
use crate::hal::{Ch32FocHal, ShuntProbeStatus};
use crate::pac::{
    ChipIo, BOOTLOADER_MAGIC_NORMAL_APP, BOOTLOADER_MAGIC_SRAM_ADDR, RCC_APB2PCENR_OFF,
    RCC_APB2_STANDBY_GATE_MASK, RCC_BASE, RCC_CFGR0_HPRE_DIV2, RCC_CFGR0_HPRE_MASK, RCC_CFGR0_OFF,
    RCC_CFGR0_SWS_HSE, RCC_CFGR0_SWS_MASK, RCC_CTLR_HSION, RCC_CTLR_OFF, RCC_CTLR_PLLRDY,
    USART3_BASE, USART3_BRR_230400_AT_6MHZ, USART3_BRR_625000_AT_12MHZ, USART_BRR_OFF,
};

pub const FUNC_CONTROL: u8 = 0x05;
pub const FUNC_SYS_PARAM: u8 = 0x06;
pub const FUNC_FLASH_PARAM: u8 = 0x07;
pub const FUNC_GET: u8 = 0x08;
pub const FUNC_ENTER_BOOTLOADER: u8 = 0x0B;
pub const FUNC_PROTECTION: u8 = 0x0C;
pub const FUNC_SET_BAUD: u8 = 0x0D;
pub const FUNC_RS485_ADDR: u8 = 0x0E;
pub const FUNC_VERSION: u8 = 0x0F;

pub const SET_BAUD_MAGIC_0: u8 = 0xA5;
pub const SET_BAUD_MAGIC_1: u8 = 0x5A;
pub const FUNC_STALL_MODE: u8 = 0x11;
pub const FUNC_DEV_UUID: u8 = 0x12;
pub const FUNC_ERR_DETAIL: u8 = 0x13;
pub const FUNC_CUT_DETAIL: u8 = 0x14;

pub const SYS_PARAM_WRITE: u8 = 0x01;
pub const SYS_PARAM_READ: u8 = 0x02;
pub const SYS_PARAM_APPLY: u8 = 0x03;
pub const SYS_PARAM_UNREADABLE: u8 = 0xAF;

pub const FRAME_STATUS_STALL: u8 = 0x01;
pub const FRAME_STATUS_ERROR: u8 = 0x02;
pub const FRAME_STATUS_WARNING: u8 = 0x04;

/// Staged RAM parameters modified via `0x06 0x01` (`SYS_PARAM_WRITE`) and committed atomically
/// on `0x06 0x03` (`SYS_PARAM_APPLY`).
#[derive(Clone, Copy)]
pub struct StagedRamParams {
    pub pos_kp: f32,
    pub spd_kp: f32,
    pub spd_ki: f32,
    pub spd_kc: f32,
    pub cur_kp: f32,
    pub cur_ki: f32,
    pub cur_kc: f32,
    pub en_ffd_idiq: bool,
    pub en_ffd_uduq: bool,
    pub leso_b0k: f32,
    pub leso_z3k: f32,
    pub leso_wp: f32,
    pub leso_ws: f32,
    pub leso_wd: f32,
    pub fwc_enabled: bool,
    pub fwc_i_max_a: f32,
    pub fwc_wm_base_rad_s: f32,
    pub stall_mode: StallPinMode,
    pub stall_cur_a: f32,
    pub stall_pos_err_rad: f32,
    pub protect_peak_cur_a: f32,
    pub protect_cont_cur_a: f32,
    pub protect_cont_time_s: f32,
    pub protect_overspeed_rad_s: f32,
    pub protect_overspeed_time_s: f32,
    pub protect_track_err_rad: f32,
    pub protect_track_time_s: f32,
    pub protect_vbus_min_v: f32,
    pub protect_mcu_temp_max_c: f32,
    pub protect_cont_clear_time_s: f32,
    pub zazen_enabled: bool,
    pub zazen_trigger_time_s: f32,
}

impl StagedRamParams {
    pub const fn from_spec_const(s: &BoardSpec) -> Self {
        Self {
            pos_kp: s.default_pos_kp,
            spd_kp: s.default_spd_kp,
            spd_ki: s.default_spd_ki,
            spd_kc: s.default_spd_kc,
            cur_kp: s.default_cur_kp,
            cur_ki: s.default_cur_ki,
            cur_kc: 0.5,
            en_ffd_idiq: true,
            en_ffd_uduq: true,
            leso_b0k: s.default_leso_b0k,
            leso_z3k: 0.0,
            leso_wp: s.default_leso_wp,
            leso_ws: s.default_leso_ws,
            leso_wd: s.default_leso_wd,
            fwc_enabled: s.fwc_enabled,
            fwc_i_max_a: s.i_peak_limit_a,
            fwc_wm_base_rad_s: s.fwc_wm_base_rad_s,
            stall_mode: StallPinMode::PrintProtection,
            stall_cur_a: 0.70,
            stall_pos_err_rad: 0.012,
            protect_peak_cur_a: s.i_peak_limit_a,
            protect_cont_cur_a: s.i_cont_limit_a,
            protect_cont_time_s: s.cont_oc_trip_s,
            protect_overspeed_rad_s: s.overspeed_limit_rad_s,
            protect_overspeed_time_s: s.overspeed_trip_s,
            protect_track_err_rad: s.track_err_limit_rad,
            protect_track_time_s: s.track_err_trip_s,
            protect_vbus_min_v: s.min_vbus_v,
            protect_mcu_temp_max_c: s.max_mcu_temp_c,
            protect_cont_clear_time_s: 0.5,
            zazen_enabled: true,
            zazen_trigger_time_s: s.zazen_trigger_s,
        }
    }

    pub fn from_controller(foc: &FocController) -> Self {
        let s = &foc.spec;
        let b0_base = s.ke_v_s_rad / max_f32(s.rotor_inertia_kg_m2, 1.0e-7);
        Self {
            pos_kp: foc.pos_kp,
            spd_kp: foc.spd_kp,
            spd_ki: foc.spd_ki,
            spd_kc: foc.spd_kc,
            cur_kp: foc.cur_kp,
            cur_ki: foc.cur_ki,
            cur_kc: foc.cur_kc,
            en_ffd_idiq: foc.en_ffd_idiq,
            en_ffd_uduq: foc.en_ffd_uduq,
            leso_b0k: foc.leso.b0_rad_s2_per_a / max_f32(b0_base, 1.0),
            leso_z3k: foc.leso.z3_comp_gain,
            leso_wp: foc.leso.wp_rad_s,
            leso_ws: foc.leso.ws_rad_s,
            leso_wd: foc.leso.wd_rad_s,
            fwc_enabled: s.fwc_enabled,
            fwc_i_max_a: foc.fwc_i_max_a,
            fwc_wm_base_rad_s: s.fwc_wm_base_rad_s,
            stall_mode: foc.stall_mode,
            stall_cur_a: foc.stall_current_a,
            stall_pos_err_rad: foc.stall_pos_err_rad,
            protect_peak_cur_a: foc.protect_peak_cur_a,
            protect_cont_cur_a: s.i_cont_limit_a,
            protect_cont_time_s: s.cont_oc_trip_s,
            protect_overspeed_rad_s: s.overspeed_limit_rad_s,
            protect_overspeed_time_s: s.overspeed_trip_s,
            protect_track_err_rad: s.track_err_limit_rad,
            protect_track_time_s: s.track_err_trip_s,
            protect_vbus_min_v: s.min_vbus_v,
            protect_mcu_temp_max_c: s.max_mcu_temp_c,
            protect_cont_clear_time_s: foc.cont_oc_clear_time_s,
            zazen_enabled: foc.zazen_enabled,
            zazen_trigger_time_s: s.zazen_trigger_s,
        }
    }

    pub fn apply_to(&mut self, foc: &mut FocController) {
        foc.pos_kp = clamp_f32(self.pos_kp, 1.0, 1200.0);
        self.pos_kp = foc.pos_kp;
        foc.spd_kp = clamp_f32(self.spd_kp, 0.001, 5.0);
        self.spd_kp = foc.spd_kp;
        foc.spd_ki = clamp_f32(self.spd_ki, 0.0, 500.0);
        self.spd_ki = foc.spd_ki;
        foc.spd_kc = clamp_f32(self.spd_kc, 0.0, 10.0);
        self.spd_kc = foc.spd_kc;
        foc.cur_kp = clamp_f32(self.cur_kp, 0.05, 30.0);
        self.cur_kp = foc.cur_kp;
        foc.cur_ki = clamp_f32(self.cur_ki, 0.0, 5000.0);
        self.cur_ki = foc.cur_ki;
        foc.cur_kc = clamp_f32(self.cur_kc, 0.0, 2.0);
        self.cur_kc = foc.cur_kc;
        foc.en_ffd_idiq = self.en_ffd_idiq;
        foc.en_ffd_uduq = self.en_ffd_uduq;
        foc.zazen_enabled = self.zazen_enabled;
        foc.stall_mode = self.stall_mode;

        // Apply `i_cont_limit_a` BEFORE `stall_current_a` so raising both in one batch takes effect!
        foc.spec.i_cont_limit_a = clamp_f32(self.protect_cont_cur_a, 0.25, 4.5);
        self.protect_cont_cur_a = foc.spec.i_cont_limit_a;
        foc.stall_current_a = clamp_f32(self.stall_cur_a, 0.10, foc.spec.i_cont_limit_a);
        self.stall_cur_a = foc.stall_current_a;
        foc.stall_pos_err_rad = clamp_f32(self.stall_pos_err_rad, 0.001, 1.5);
        self.stall_pos_err_rad = foc.stall_pos_err_rad;

        let b0_base = foc.spec.ke_v_s_rad / max_f32(foc.spec.rotor_inertia_kg_m2, 1.0e-7);
        let b0k = clamp_f32(self.leso_b0k, 0.20, 5.0);
        self.leso_b0k = b0k;
        foc.leso.b0_rad_s2_per_a = b0_base * b0k;
        // Keep inertial torque feedforward (`J_total = J_rotor / b0k`) physically consistent with
        // `LESO` `b0 = Ke / J_total` so tuning `0x74` (`leso_b0k`, e.g. `0.36` for CoreXY gantry)
        // improves both `iq_ffd` acceleration feedforward and `z3` disturbance estimation together.
        foc.ffd_total_inertia_kg_m2 = foc.spec.rotor_inertia_kg_m2 / b0k;
        foc.leso.wp_rad_s = clamp_f32(self.leso_wp, 50.0, 9000.0);
        self.leso_wp = foc.leso.wp_rad_s;
        foc.leso.ws_rad_s = clamp_f32(self.leso_ws, 200.0, 9000.0);
        self.leso_ws = foc.leso.ws_rad_s;
        foc.leso.wd_rad_s = clamp_f32(self.leso_wd, 10.0, 2500.0);
        self.leso_wd = foc.leso.wd_rad_s;
        foc.leso.z3_comp_gain = clamp_f32(self.leso_z3k, 0.0, 1.0);
        self.leso_z3k = foc.leso.z3_comp_gain;

        foc.spec.fwc_enabled = self.fwc_enabled;
        foc.fwc_i_max_a = clamp_f32(self.fwc_i_max_a, 0.35, 6.0);
        self.fwc_i_max_a = foc.fwc_i_max_a;
        foc.protect_peak_cur_a = clamp_f32(self.protect_peak_cur_a, 0.35, 6.0);
        self.protect_peak_cur_a = foc.protect_peak_cur_a;
        foc.spec.i_peak_limit_a = foc.protect_peak_cur_a;
        foc.spec.fwc_wm_base_rad_s = clamp_f32(self.fwc_wm_base_rad_s, 30.0, 350.0);
        self.fwc_wm_base_rad_s = foc.spec.fwc_wm_base_rad_s;

        foc.spec.cont_oc_trip_s = clamp_f32(self.protect_cont_time_s, 0.02, 30.0);
        self.protect_cont_time_s = foc.spec.cont_oc_trip_s;
        foc.cont_oc_clear_time_s = clamp_f32(self.protect_cont_clear_time_s, 0.05, 30.0);
        self.protect_cont_clear_time_s = foc.cont_oc_clear_time_s;
        foc.spec.overspeed_limit_rad_s = clamp_f32(self.protect_overspeed_rad_s, 20.0, 500.0);
        self.protect_overspeed_rad_s = foc.spec.overspeed_limit_rad_s;
        foc.spec.overspeed_trip_s = clamp_f32(self.protect_overspeed_time_s, 0.005, 5.0);
        self.protect_overspeed_time_s = foc.spec.overspeed_trip_s;
        foc.spec.track_err_limit_rad = clamp_f32(self.protect_track_err_rad, 0.02, 1000.0);
        self.protect_track_err_rad = foc.spec.track_err_limit_rad;
        foc.spec.track_err_trip_s = clamp_f32(self.protect_track_time_s, 0.002, 10.0);
        self.protect_track_time_s = foc.spec.track_err_trip_s;
        foc.spec.zazen_trigger_s = clamp_f32(self.zazen_trigger_time_s, 0.05, 30.0);
        self.zazen_trigger_time_s = foc.spec.zazen_trigger_s;
        foc.spec.min_vbus_v = clamp_f32(self.protect_vbus_min_v, 10.0, 30.0);
        self.protect_vbus_min_v = foc.spec.min_vbus_v;
        foc.spec.max_mcu_temp_c = clamp_f32(self.protect_mcu_temp_max_c, 60.0, 130.0);
        self.protect_mcu_temp_max_c = foc.spec.max_mcu_temp_c;
    }
}

/// Streaming zero-allocation `0xF7` RS485 frame parser (`<= 128` bytes max frame).
pub struct StreamFrameParser {
    buf: [u8; 128],
    len: usize,
    pub crc_rejections: u32,
}

impl Default for StreamFrameParser {
    fn default() -> Self {
        Self::new()
    }
}

impl StreamFrameParser {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; 128],
            len: 0,
            crc_rejections: 0,
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        self.len = 0;
    }

    #[inline]
    pub fn buffered_len(&self) -> usize {
        self.len
    }

    /// Push one byte and pop the first complete valid `0xF7` frame if available.
    pub fn push_byte(&mut self, byte: u8) -> Option<[u8; 128]> {
        self.ingest_byte(byte);
        self.pop_buffered_frame()
    }

    /// Append one wire byte without scanning; pair with `pop_buffered_frame()` to drain
    /// multiple back-to-back frames exposed after a false `0xF7` resync!
    pub fn ingest_byte(&mut self, byte: u8) {
        if self.len == 0 {
            if byte == FRAME_HEAD {
                self.buf[0] = FRAME_HEAD;
                self.len = 1;
            }
            return;
        }
        if self.len >= self.buf.len() {
            self.resync_from(1);
            if self.len >= self.buf.len() {
                self.len = 0;
            }
        }
        if self.len == 0 && byte != FRAME_HEAD {
            return;
        }
        self.buf[self.len] = byte;
        self.len += 1;
    }

    /// Extract the next complete valid CRC-8 `0xF7` frame already sitting in `self.buf`.
    pub fn pop_buffered_frame(&mut self) -> Option<[u8; 128]> {
        while self.len >= 3 {
            let lbyte = self.buf[2] as usize;
            let expected_total = lbyte + 3;
            if !(3..=100).contains(&lbyte) || expected_total > self.buf.len() {
                self.resync_from(1);
                continue;
            }
            if self.len < expected_total {
                return None;
            }
            let crc = crc8_maxim07(&self.buf[2..expected_total - 1]);
            if self.buf[expected_total - 1] == crc {
                let mut out = [0u8; 128];
                out[..expected_total].copy_from_slice(&self.buf[..expected_total]);
                self.consume_prefix(expected_total);
                return Some(out);
            } else {
                // False `0xF7` inside another device's payload or bus bit error — shift by 1 byte
                self.crc_rejections = self.crc_rejections.wrapping_add(1);
                self.resync_from(1);
            }
        }
        None
    }

    fn consume_prefix(&mut self, count: usize) {
        if count >= self.len {
            self.len = 0;
            return;
        }
        let rem = self.len - count;
        let mut i = 0;
        while i < rem {
            self.buf[i] = self.buf[count + i];
            i += 1;
        }
        self.len = rem;
        if self.buf[0] != FRAME_HEAD {
            self.resync_from(0);
        }
    }

    fn resync_from(&mut self, start: usize) {
        let mut pos = start;
        while pos < self.len {
            if self.buf[pos] == FRAME_HEAD {
                let rem = self.len - pos;
                let mut i = 0;
                while i < rem {
                    self.buf[i] = self.buf[pos + i];
                    i += 1;
                }
                self.len = rem;
                return;
            }
            pos += 1;
        }
        self.len = 0;
    }
}

pub struct Rs485Server {
    pub rs485_addr: u8,
    pub sw_control_enabled: bool,
    pub version_tag: [u8; 12],
    pub staged: StagedRamParams,
    pub rx_frames_ok: u32,
    pub unicast_rx_ok: u32,
    last_rx_activity_ticks: u32,
    pub last_valid_bus_frame_ticks: u32,
    saw_valid_bus_frame: bool,
    parser: StreamFrameParser,
}

impl Rs485Server {
    pub const fn new_const(initial_addr: u8, version_tag: [u8; 12], spec: &BoardSpec) -> Self {
        Self {
            rs485_addr: initial_addr,
            sw_control_enabled: true,
            version_tag,
            staged: StagedRamParams::from_spec_const(spec),
            rx_frames_ok: 0,
            unicast_rx_ok: 0,
            last_rx_activity_ticks: 0,
            last_valid_bus_frame_ticks: 0,
            saw_valid_bus_frame: false,
            parser: StreamFrameParser::new(),
        }
    }

    pub fn new(initial_addr: u8, version_tag: [u8; 12], foc: &FocController) -> Self {
        Self {
            rs485_addr: initial_addr,
            sw_control_enabled: true,
            version_tag,
            staged: StagedRamParams::from_controller(foc),
            rx_frames_ok: 0,
            unicast_rx_ok: 0,
            last_rx_activity_ticks: 0,
            last_valid_bus_frame_ticks: 0,
            saw_valid_bus_frame: false,
            parser: StreamFrameParser::new(),
        }
    }

    #[inline]
    pub fn reset_parser(&mut self) {
        self.parser.reset();
    }

    #[inline]
    pub fn status_byte(foc: &FocController) -> u8 {
        let mut st = 0u8;
        if foc.pb3_stall_asserted {
            st |= FRAME_STATUS_STALL;
        }
        if foc.error_bits != 0 {
            st |= FRAME_STATUS_ERROR;
        }
        if foc.warning_bits != 0 {
            st |= FRAME_STATUS_WARNING;
        }
        st
    }

    /// Drain circular DMA bytes into the `0xF7` parser and pop the next matching request frame,
    /// resetting any truncated partial frame after `> 5.0 ms` (`143` `28.571 kHz` ticks) of bus silence.
    pub fn drain_and_pop_next_frame<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        hal: &mut Ch32FocHal,
        foc: &mut FocController,
        now_isr_ticks: u32,
    ) -> Option<([u8; 128], usize)> {
        if let Some(frame) = self.pop_next_matching_from_parser() {
            if self.saw_valid_bus_frame {
                self.last_valid_bus_frame_ticks = now_isr_ticks;
                self.saw_valid_bus_frame = false;
            }
            let total_len = (frame[2] as usize) + 3;
            return Some((frame, total_len));
        }

        let prev_crc_rej = self.parser.crc_rejections;
        let (drained, uart_err_flags) = hal.drain_rs485_circular_rx(io, |b| {
            self.parser.ingest_byte(b);
        });
        // Only latch `WARN_BIT_COMM_ERROR` on true RX overrun (`ORE`), CRC rejection, or an
        // incomplete frame timeout; ignore bare half-duplex RS485 DE bus-release `FE`/`NE`/`PE`
        // glitches when all `0xF7` frames arrive with valid CRC.
        if (uart_err_flags & crate::pac::USART_STATR_ORE) != 0 {
            foc.warning_bits |= WARN_BIT_COMM_ERROR;
        }
        if drained > 0 {
            self.last_rx_activity_ticks = now_isr_ticks;
        } else if self.parser.buffered_len() > 0
            && now_isr_ticks.wrapping_sub(self.last_rx_activity_ticks) > 143
        {
            // > 5.0 ms bus silence with incomplete frame: flush stale prefix so next command never stalls!
            foc.warning_bits |= WARN_BIT_COMM_ERROR;
            self.parser.reset();
        }

        let matched = self.pop_next_matching_from_parser();
        if self.saw_valid_bus_frame {
            self.last_valid_bus_frame_ticks = now_isr_ticks;
            self.saw_valid_bus_frame = false;
        }
        if self.parser.crc_rejections != prev_crc_rej {
            foc.warning_bits |= WARN_BIT_COMM_ERROR;
        }
        matched.map(|f| {
            let total_len = (f[2] as usize) + 3;
            (f, total_len)
        })
    }

    fn pop_next_matching_from_parser(&mut self) -> Option<[u8; 128]> {
        while let Some(frame) = self.parser.pop_buffered_frame() {
            // ANY valid CRC-8 `0xF7` frame on the shared bus keeps the promoted baud deadman alive!
            self.saw_valid_bus_frame = true;
            let dst = frame[1];
            if dst == self.rs485_addr || dst == 0xFE || dst == 0xFF {
                return Some(frame);
            }
        }
        None
    }

    /// Feed circular DMA bytes into the `0xF7` parser and service all matching requests (no 4-frame cap!).
    pub fn poll<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        hal: &mut Ch32FocHal,
        foc: &mut FocController,
        cal: &LoadedCalibration,
    ) {
        self.poll_at_tick(io, hal, foc, cal, 0);
    }

    pub fn poll_at_tick<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        hal: &mut Ch32FocHal,
        foc: &mut FocController,
        cal: &LoadedCalibration,
        now_isr_ticks: u32,
    ) {
        let mut safety_cap = 0u8;
        while safety_cap < 32 {
            let Some((frame_buf, total_len)) =
                self.drain_and_pop_next_frame(io, hal, foc, now_isr_ticks)
            else {
                break;
            };
            if self.handle_valid_frame(io, hal, foc, cal, &frame_buf[..total_len]) {
                self.last_valid_bus_frame_ticks = now_isr_ticks;
            }
            safety_cap += 1;
        }
    }

    /// Pure-RAM command execution (`< 1.5 us`, zero UART waiting!): updates controller/server state
    /// and writes any reply frame into `tx_wire`, returning `(reply_len, enter_dfu, pending_baud)`.
    pub fn prepare_frame_response<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        hal: &mut Ch32FocHal,
        foc: &mut FocController,
        cal: &LoadedCalibration,
        frame: &[u8],
        tx_wire: &mut [u8; 100],
    ) -> (usize, bool, Option<u8>) {
        if frame.len() < 6 {
            return (0, false, None);
        }
        let dst = frame[1];
        let is_bcast = dst == 0xFE || dst == 0xFF;
        if !is_bcast && dst != self.rs485_addr {
            return (0, false, None);
        }
        // Motor protocol requests always carry `frame[3] == 0x00` (`status/prefix`), whereas CFS
        // filament-hub frames carry `frame[3] == 0xFF`. Rejecting `frame[3] != 0x00` prevents any
        // shared-bus CFS broadcast (`0xFF`) from ever touching motor state!
        if frame[3] != 0x00 {
            return (0, false, None);
        }
        self.rx_frames_ok = self.rx_frames_ok.wrapping_add(1);
        if !is_bcast {
            self.unicast_rx_ok = self.unicast_rx_ok.wrapping_add(1);
        }

        let func = frame[4];
        let data = &frame[5..frame.len() - 1];
        let st = Self::status_byte(foc);
        let mut tx_len = 0usize;
        let mut enter_dfu = false;
        let mut pending_baud: Option<u8> = None;

        match func {
            FUNC_RS485_ADDR => {
                let sub = data.first().copied().unwrap_or(0);
                let single_drop_022 =
                    matches!(foc.spec.variant, k2foc_core::BoardVariant::ExtruderPancake022);
                if sub == 0x01 {
                    if !single_drop_022 {
                        self.rs485_addr = hal.latch_wake_rs485_addr(io, foc.pb3_stall_asserted);
                    }
                    if !is_bcast {
                        let p = [st, FUNC_RS485_ADDR, self.rs485_addr];
                        tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                    }
                } else if sub == 0x02 && (!is_bcast || single_drop_022) {
                    if single_drop_022 {
                        self.unicast_rx_ok = self.unicast_rx_ok.wrapping_add(1);
                    }
                    let p = [st, FUNC_RS485_ADDR, self.rs485_addr];
                    tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                }
            }

            FUNC_VERSION if !is_bcast && data.is_empty() => {
                let mut p = [0u8; 14];
                p[0] = st;
                p[1] = FUNC_VERSION;
                p[2..14].copy_from_slice(&self.version_tag);
                tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
            }

            FUNC_DEV_UUID if !is_bcast && data.len() <= 1 => {
                let mut p = [0u8; 10];
                p[0] = st;
                p[1] = FUNC_DEV_UUID;
                p[2..10].copy_from_slice(&cal.dev_uuid);
                tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
            }

            FUNC_CONTROL if !is_bcast && data.len() == 1 => {
                // Matches stock `mot2_002_081` (`MOTOR-CONTROLLER.md:64`):
                // `0x01` = disable (coast), `0x02` = enable, `0x03` = toggle,
                // `0x04` = read 3-byte `[~EN_PB5, ctrl_en, bridge_PB9]` state!
                let sub = data[0];
                match sub {
                    0x01 => {
                        self.sw_control_enabled = false;
                        hal.force_bridge_off_and_neutral_pwm(io);
                    }
                    0x02 => self.sw_control_enabled = true,
                    0x03 => {
                        self.sw_control_enabled = !self.sw_control_enabled;
                        if !self.sw_control_enabled {
                            hal.force_bridge_off_and_neutral_pwm(io);
                        }
                    }
                    _ => {}
                }
                if matches!(sub, 0x01..=0x04) {
                    let pb5_inactive = (!hal.is_pb5_enable_low(io)) as u8;
                    let ctrl_en = self.sw_control_enabled as u8;
                    let pb9_on = (self.sw_control_enabled && foc.pb9_bridge_enabled) as u8;
                    let p = [st, FUNC_CONTROL, pb5_inactive, ctrl_en, pb9_on];
                    tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                }
            }

            FUNC_PROTECTION => {
                let sub = data.first().copied().unwrap_or(0x0B);
                if matches!(sub, 0x02 | 0x05) {
                    // Never clear permanent hardware/calibration boot faults without reboot!
                    let permanent = foc.error_bits & PERMANENT_BOOT_ERROR_MASK;
                    foc.clear_faults();
                    foc.error_bits |= permanent;
                    if foc.stall_mode == StallPinMode::PrintProtection && foc.error_bits != 0 {
                        foc.pb3_stall_asserted = true;
                    }
                    hal.set_pb3_stall_pin(io, foc.pb3_stall_asserted);
                }
                if !is_bcast {
                    let new_st = Self::status_byte(foc);
                    let e = foc.error_bits.to_le_bytes();
                    let w = foc.warning_bits.to_le_bytes();
                    let p = [
                        new_st,
                        FUNC_PROTECTION,
                        e[0],
                        e[1],
                        e[2],
                        e[3],
                        w[0],
                        w[1],
                        w[2],
                        w[3],
                    ];
                    tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                }
            }

            FUNC_STALL_MODE => {
                let sub = data.first().copied().unwrap_or(0x04);
                match sub {
                    0x01 => {
                        foc.stall_mode = StallPinMode::HomingStall;
                        self.staged.stall_mode = StallPinMode::HomingStall;
                        foc.pb3_stall_asserted = false;
                        hal.set_pb3_stall_pin(io, false);
                    }
                    0x02 => {
                        foc.stall_mode = StallPinMode::PrintProtection;
                        self.staged.stall_mode = StallPinMode::PrintProtection;
                        foc.pb3_stall_asserted = foc.error_bits != 0;
                        hal.set_pb3_stall_pin(io, foc.pb3_stall_asserted);
                    }
                    0x03 => {
                        foc.stall_mode = StallPinMode::CutterStall;
                        self.staged.stall_mode = StallPinMode::CutterStall;
                        foc.pb3_stall_asserted = false;
                        hal.set_pb3_stall_pin(io, false);
                    }
                    _ => {}
                }
                if !is_bcast {
                    let p = [Self::status_byte(foc), FUNC_STALL_MODE, foc.stall_mode as u8];
                    tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                }
            }

            FUNC_SYS_PARAM => {
                let sub = data.first().copied().unwrap_or(0);
                match sub {
                    SYS_PARAM_READ if !is_bcast && data.len() >= 2 => {
                        let pid = data[1];
                        let mut p = [0u8; 8];
                        p[0] = st;
                        p[1] = FUNC_SYS_PARAM;
                        let plen = self.encode_param_read(pid, io, hal, foc, cal, &mut p[2..]);
                        tx_len = encode_frame_no_alloc(self.rs485_addr, &p[..2 + plen], tx_wire)
                            .unwrap_or(0);
                    }
                    SYS_PARAM_WRITE if data.len() >= 4 => {
                        let pid = data[1];
                        let ok = self.stage_param_write(pid, &data[2..]);
                        if !is_bcast {
                            let code = if ok { 0x00 } else { SYS_PARAM_UNREADABLE };
                            let p = [st, FUNC_SYS_PARAM, code];
                            tx_len =
                                encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                        }
                    }
                    SYS_PARAM_APPLY => {
                        self.staged.apply_to(foc);
                        if !is_bcast {
                            let p = [Self::status_byte(foc), FUNC_SYS_PARAM, 0x00];
                            tx_len =
                                encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                        }
                    }
                    _ => {}
                }
            }

            FUNC_FLASH_PARAM if !is_bcast => {
                let p = [st | FRAME_STATUS_WARNING, FUNC_FLASH_PARAM, SYS_PARAM_UNREADABLE];
                tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
            }

            FUNC_GET if !is_bcast => {
                let max_ch = data.len().min(19);
                let mut p = [0u8; 80];
                p[0] = st;
                p[1] = FUNC_GET;
                let mut off = 2usize;
                for &ch in data.iter().take(max_ch) {
                    let word = self.read_telemetry_channel_le(ch, io, hal, foc);
                    p[off..off + 4].copy_from_slice(&word);
                    off += 4;
                }
                tx_len = encode_frame_no_alloc(self.rs485_addr, &p[..off], tx_wire).unwrap_or(0);
            }

            FUNC_TRACE_RING => {
                let sub = data.first().copied().unwrap_or(TRACE_SUB_STATUS);
                match sub {
                    TRACE_SUB_STATUS if !is_bcast => {
                        let cap = (foc.trace_ring.len() as u16).to_le_bytes();
                        let mut flags = 0u8;
                        if foc.trace_ring.is_armed() {
                            flags |= 1 << 0;
                        }
                        if foc.trace_ring.is_triggered() {
                            flags |= 1 << 1;
                        }
                        if foc.trace_ring.is_complete() {
                            flags |= 1 << 2;
                        }
                        let p = [st, FUNC_TRACE_RING, cap[0], cap[1], flags];
                        tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                    }
                    TRACE_SUB_ARM => {
                        let decim = data.get(1).copied().unwrap_or(1).clamp(1, 32);
                        let trig_motion = data.get(2).copied().unwrap_or(1) != 0;
                        foc.trace_ring.arm(decim, trig_motion);
                        if !is_bcast {
                            let p = [st, FUNC_TRACE_RING, 0x00, decim];
                            tx_len =
                                encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                        }
                    }
                    TRACE_SUB_READ_CHUNK if !is_bcast => {
                        let start_idx = if data.len() >= 3 {
                            u16::from_le_bytes([data[1], data[2]])
                        } else {
                            0
                        };
                        let req_cnt = data.get(3).copied().unwrap_or(5);
                        let mut chunk_wire = [0u8; 64];
                        if let Some(n) = foc.trace_ring.encode_chunk_reply(
                            self.rs485_addr,
                            st,
                            start_idx,
                            req_cnt,
                            &mut chunk_wire,
                        ) {
                            tx_wire[..n].copy_from_slice(&chunk_wire[..n]);
                            tx_len = n;
                        }
                    }
                    _ => {}
                }
            }

            FUNC_SET_BAUD => {
                if data.len() == 3
                    && data[0] <= 2
                    && data[1] == SET_BAUD_MAGIC_0
                    && data[2] == SET_BAUD_MAGIC_1
                {
                    let code = data[0];
                    if !is_bcast {
                        let p = [st, FUNC_SET_BAUD, code];
                        tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                    }
                    pending_baud = Some(code);
                }
            }

            FUNC_ENTER_BOOTLOADER => {
                // Must check `data[0] == 0x00` (`mot0_022`/`023` `0x104f6`)! On shared `/dev/ttyS5`,
                // `k2klippy` broadcasts `0xFF [0x00, 0x0B, 0x01]` for CFS startup, which must be ignored!
                if data.first().copied() == Some(0x00) {
                    if foc.pb9_bridge_enabled && abs_f32(foc.spd_fdb_rad_s) > 0.5 {
                        if !is_bcast {
                            let p = [st | FRAME_STATUS_WARNING, FUNC_ENTER_BOOTLOADER, 0x01];
                            tx_len =
                                encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                        }
                    } else {
                        if !is_bcast {
                            let p = [st, FUNC_ENTER_BOOTLOADER, 0x00];
                            tx_len =
                                encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
                        }
                        enter_dfu = true;
                    }
                }
            }

            FUNC_ERR_DETAIL if !is_bcast => {
                let e = foc.error_bits.to_le_bytes();
                let iq = foc.iq_fdb_a.to_le_bytes();
                let fkey = cal.raw_flash_key.to_le_bytes();
                let exp_c = cal.expected_csum.to_le_bytes();
                let act_c = cal.actual_csum.to_le_bytes();
                let ia_z = (clamp_f32(hal.adc_ia_zero_lsb, 0.0, 65535.0) as u16).to_le_bytes();
                let ib_z = (clamp_f32(hal.adc_ib_zero_lsb, 0.0, 65535.0) as u16).to_le_bytes();
                let r_mohm = (clamp_f32(hal.measured_loop_r_ohm * 1000.0, 0.0, 65535.0) as u16)
                    .to_le_bytes();
                let vbus_mv =
                    (clamp_f32(hal.cached_vbus_v * 1000.0, 0.0, 65535.0) as u16).to_le_bytes();
                let probe_state = match hal.shunt_probe {
                    ShuntProbeStatus::Pending => 0u8,
                    ShuntProbeStatus::Running { .. } => 1u8,
                    ShuntProbeStatus::Passed => 2u8,
                    ShuntProbeStatus::Faulted(_) => 3u8,
                };
                let boot_ok = if io.read_u16(BOOTLOADER_MAGIC_SRAM_ADDR)
                    == BOOTLOADER_MAGIC_NORMAL_APP
                {
                    1u8
                } else {
                    0u8
                };
                let p = [
                    st,
                    FUNC_ERR_DETAIL,
                    e[0],
                    e[1],
                    e[2],
                    e[3],
                    iq[0],
                    iq[1],
                    iq[2],
                    iq[3],
                    fkey[0],
                    fkey[1],
                    exp_c[0],
                    exp_c[1],
                    act_c[0],
                    act_c[1],
                    ia_z[0],
                    ia_z[1],
                    ib_z[0],
                    ib_z[1],
                    r_mohm[0],
                    r_mohm[1],
                    vbus_mv[0],
                    vbus_mv[1],
                    probe_state,
                    boot_ok,
                ];
                tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
            }

            FUNC_CUT_DETAIL if !is_bcast => {
                let e = foc.error_bits.to_le_bytes();
                let iq = foc.iq_fdb_a.to_le_bytes();
                let p = [st, FUNC_CUT_DETAIL, e[0], e[1], e[2], e[3], iq[0], iq[1], iq[2], iq[3]];
                tx_len = encode_frame_no_alloc(self.rs485_addr, &p, tx_wire).unwrap_or(0);
            }

            _ => {}
        }
        (tx_len, enter_dfu, pending_baud)
    }

    /// Returns `true` if the RS-485 bus baud rate was switched by this frame.
    pub fn handle_valid_frame<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        hal: &mut Ch32FocHal,
        foc: &mut FocController,
        cal: &LoadedCalibration,
        frame: &[u8],
    ) -> bool {
        let mut tx_wire = [0u8; 100];
        let (tx_len, enter_dfu, pending_baud) =
            self.prepare_frame_response(io, hal, foc, cal, frame, &mut tx_wire);
        if tx_len > 0 {
            let _ = hal.transmit_rs485_frame(io, &tx_wire[..tx_len]);
        }
        if let Some(code) = pending_baud {
            hal.set_bus_baud(io, code);
            self.parser.reset();
        }
        if enter_dfu {
            hal.enter_factory_rs485_bootloader(io);
        }
        pending_baud.is_some()
    }

    fn read_telemetry_channel_le<IO: ChipIo>(
        &self,
        ch: u8,
        io: &IO,
        hal: &Ch32FocHal,
        foc: &FocController,
    ) -> [u8; 4] {
        match ch {
            0x00 => 0u32.to_le_bytes(),
            0x01 => wrap_angle_2pi_f32(foc.pos_ref_rad).to_le_bytes(),
            0x02 => foc.spd_ref_rad_s.to_le_bytes(),
            0x03 => foc.id_ref_a.to_le_bytes(),
            0x04 => foc.iq_ref_a.to_le_bytes(),
            0x05 => wrap_angle_2pi_f32(foc.pos_fdb_unwrapped_rad).to_le_bytes(),
            0x06 => foc.spd_fdb_rad_s.to_le_bytes(),
            0x07 => foc.id_fdb_a.to_le_bytes(),
            0x08 => foc.iq_fdb_a.to_le_bytes(),
            0x09 => foc.ia_fdb_a.to_le_bytes(),
            0x0A => foc.ib_fdb_a.to_le_bytes(),
            0x0B => {
                let wrapped = hal.tim3_step_total.rem_euclid(STEP_PULSES_PER_REV as i64) as i32;
                wrapped.to_le_bytes()
            }
            0x0C => (foc.pb9_bridge_enabled as u32).to_le_bytes(),
            0x0D => ((!hal.is_pb5_enable_low(io)) as u32).to_le_bytes(), // 0 = enabled, 1 = PB5 high
            0x0E => (foc.zazen_active as u32).to_le_bytes(),
            0x0F => (hal.last_encoder_15b as u32).to_le_bytes(),
            0x10 => (BoardSpec::mech_rad_to_encoder_15b(foc.pos_fdb_unwrapped_rad) as i32).to_le_bytes(),
            0x11 => foc.mcu_temp_c.to_le_bytes(),
            0x12 => foc.vbus_v.to_le_bytes(),
            _ => 0u32.to_le_bytes(),
        }
    }

    fn encode_param_read<IO: ChipIo>(
        &self,
        pid: u8,
        io: &IO,
        hal: &Ch32FocHal,
        foc: &FocController,
        cal: &LoadedCalibration,
        out: &mut [u8],
    ) -> usize {
        let put_f32 = |v: f32, dst: &mut [u8]| -> usize {
            dst[..4].copy_from_slice(&v.to_le_bytes());
            4
        };
        let put_u16 = |v: u16, dst: &mut [u8]| -> usize {
            dst[..2].copy_from_slice(&v.to_le_bytes());
            2
        };
        let put_i16 = |v: i16, dst: &mut [u8]| -> usize {
            dst[..2].copy_from_slice(&v.to_le_bytes());
            2
        };

        let s = &self.staged;
        match pid {
            0x00 => put_u16(k2foc_core::FACTORY_CAL_FLASH_KEY, out),
            0x04 => put_f32(k2foc_core::INNER_LOOP_DT_S, out),
            0x05 => put_f32(k2foc_core::OUTER_LOOP_DT_S, out),
            0x07 => put_u16(1, out),
            0x09 => put_f32(cal.elec_offset_counts, out),
            0x0A => put_i16(if cal.phase_order_invert { 1 } else { 0 }, out),
            0x0C => put_u16(s.stall_mode as u16, out),
            0x0D => put_f32(s.stall_cur_a, out),
            0x0E => put_f32(s.stall_pos_err_rad, out),
            0x15 => put_f32(cal.motion_dir, out),
            0x19 => put_f32(cal.elec_offset_err_deg, out),
            0x1A => put_f32(foc.vbus_v, out),
            0x1C => put_f32(foc.spec.amp_gain_v_v, out),
            0x1E => put_f32(foc.spec.r_shunt_ohm, out),
            0x29 => put_f32(foc.spec.r_phase_ohm, out),
            0x2A => put_f32(foc.spec.l_phase_h, out),
            0x2B => put_f32(foc.spec.ke_v_s_rad, out),
            0x42 => put_u16(s.en_ffd_idiq as u16, out),
            0x43 => put_u16(s.en_ffd_uduq as u16, out),
            0x46 => put_f32(s.pos_kp, out),
            0x56 => put_f32(s.spd_kp, out),
            0x57 => put_f32(s.spd_ki, out),
            0x59 => put_f32(s.spd_kc, out),
            0x5E => put_u16(0, out), // FAL permanently 0 in k2foc-fw (no singularity lockup)
            0x66 => put_f32(s.cur_kp, out),
            0x67 => put_f32(s.cur_ki, out),
            0x69 => put_f32(s.cur_kc, out),
            0x6E => put_u16(0, out),
            0x74 => put_f32(s.leso_b0k, out),
            0x76 => put_f32(s.leso_z3k, out),
            0x77 => put_f32(s.leso_wp, out),
            0x78 => put_f32(s.leso_ws, out),
            0x79 => put_f32(s.leso_wd, out),
            0x7A => put_u16(s.fwc_enabled as u16, out),
            0x7B => put_f32(s.fwc_i_max_a, out),
            0x7F => put_f32(s.fwc_wm_base_rad_s, out),
            0x80 => put_u16(0, out),
            0xAD => put_u16(1, out),
            0xB3 => put_f32(s.protect_peak_cur_a, out),
            0xB4 => put_f32(s.protect_cont_cur_a, out),
            0xB5 => put_f32(s.protect_cont_time_s, out),
            0xB6 => put_f32(s.protect_overspeed_rad_s, out),
            0xB7 => put_f32(s.protect_overspeed_time_s, out),
            0xBB => put_f32(s.protect_track_err_rad, out),
            0xBC => put_f32(s.protect_track_time_s, out),
            0xBD => put_f32(s.protect_vbus_min_v, out),
            0xBE => put_f32(s.protect_mcu_temp_max_c, out),
            0xC8 => put_u16(16, out),
            0xCC => put_u16(0, out),
            0xD9 => put_u16(s.zazen_enabled as u16, out),
            0xDA => put_f32(s.zazen_trigger_time_s, out),
            0xE3 => put_f32(s.protect_cont_clear_time_s, out),
            // Read-only ADC calibration & ISR JEOC diagnostics (never writable)
            0xF0 => put_u16(hal.adc_fault_diag, out),
            0xF1 => put_u16(
                ((hal.adc_cal_span_a.min(255)) << 8) | hal.adc_cal_span_b.min(255),
                out,
            ),
            0xF2 => put_u16(hal.adc_cal_min_a, out),
            0xF3 => put_u16(hal.adc_cal_max_a, out),
            0xF4 => put_u16(hal.adc_cal_min_b, out),
            0xF5 => put_u16(hal.adc_cal_max_b, out),
            0xF6 => put_u16(hal.adc_cal_peak_idx, out),
            0xF7 => put_u16(hal.adc_cal_outlier_cnt, out),
            // Read-only startup shunt probe diagnostics (never writable)
            0xF8 => put_i16(hal.shunt_probe_avg_id_ma, out),
            0xF9 => put_u16(hal.shunt_probe_fault_code, out),
            0xFA => put_i16(hal.shunt_probe_avg_ia_ma, out),
            0xFB => put_i16(hal.shunt_probe_avg_ib_ma, out),
            0xFC => put_i16(hal.shunt_probe_avg_id1_ma, out),
            // Read-only power/clock standby diagnostics (`0xFD`, never writable):
            // b0=standby_sleep_active, b1=clock_scaled_hse, b2=zazen_pwm_parked,
            // b3=(SWS==HSE), b4=(PLLRDY==0), b5=(USART3_BRR==26 || 19), b6=(ADC1/2+SPI1 gated),
            // b7=(HSION==0 && HPRE==/2) [1 @ 6 MHz/230.4k, 0 @ 12 MHz/625k], b8..15=entries.min(255)
            0xFD => {
                let cfgr0 = io.read_u32(RCC_BASE + RCC_CFGR0_OFF);
                let ctlr = io.read_u32(RCC_BASE + RCC_CTLR_OFF);
                let sws_hse = (cfgr0 & RCC_CFGR0_SWS_MASK) == RCC_CFGR0_SWS_HSE;
                let pll_off = (ctlr & RCC_CTLR_PLLRDY) == 0;
                let cur_brr = io.read_u32(USART3_BASE + USART_BRR_OFF) & 0xFFFF;
                let brr_6m =
                    cur_brr == USART3_BRR_230400_AT_6MHZ || cur_brr == USART3_BRR_625000_AT_12MHZ;
                let apb2_gated = (io.read_u32(RCC_BASE + RCC_APB2PCENR_OFF)
                    & RCC_APB2_STANDBY_GATE_MASK)
                    == 0;
                let hsi_off_hpre2 = (ctlr & RCC_CTLR_HSION) == 0
                    && (cfgr0 & RCC_CFGR0_HPRE_MASK) == RCC_CFGR0_HPRE_DIV2;
                let flags = (hal.standby_sleep_active as u16)
                    | ((hal.clock_scaled_6mhz as u16) << 1)
                    | ((foc.zazen_pwm_parked as u16) << 2)
                    | ((sws_hse as u16) << 3)
                    | ((pll_off as u16) << 4)
                    | ((brr_6m as u16) << 5)
                    | ((apb2_gated as u16) << 6)
                    | ((hsi_off_hpre2 as u16) << 7)
                    | (hal.clock_scale_entries.min(255) << 8);
                put_u16(flags, out)
            }
            // Read-only probation, calibration & effective loop resistance diagnostics (never writable)
            0xEC => put_u16(cal.flash_e0_off, out),
            0xED => put_u16(
                (foc.probation_active as u16) | ((foc.probation_trip_reason as u16) << 8),
                out,
            ),
            0xEE => put_i16(
                clamp_f32(foc.probation_work_a_rad * 1000.0, -32768.0, 32767.0) as i16,
                out,
            ),
            0xEF => put_u16(
                clamp_f32(foc.r_loop_eff_ohm * 1000.0, 0.0, 65535.0) as u16,
                out,
            ),
            _ => {
                out[0] = SYS_PARAM_UNREADABLE;
                1
            }
        }
    }

    fn stage_param_write(&mut self, pid: u8, val: &[u8]) -> bool {
        // Firmware-enforced blocklist matching `k2busd::proto::BLOCKED_WRITE_PARAM_IDS`
        if matches!(pid, 0x09 | 0x0A | 0x19 | 0x5E | 0x6E | 0xCC) {
            return false;
        }
        let rd_f32 = |b: &[u8]| -> Option<f32> {
            if b.len() < 4 {
                return None;
            }
            let f = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
            if f.is_finite() {
                Some(f)
            } else {
                None
            }
        };
        let rd_u16 = |b: &[u8]| -> Option<u16> {
            if b.len() < 2 {
                None
            } else {
                Some(u16::from_le_bytes([b[0], b[1]]))
            }
        };

        let s = &mut self.staged;
        match pid {
            0x0C => {
                let Some(m) = rd_u16(val) else {
                    return false;
                };
                s.stall_mode = match m {
                    1 => StallPinMode::HomingStall,
                    3 => StallPinMode::CutterStall,
                    _ => StallPinMode::PrintProtection,
                };
                true
            }
            0x0D => rd_f32(val).map(|v| s.stall_cur_a = v).is_some(),
            0x0E => rd_f32(val).map(|v| s.stall_pos_err_rad = v).is_some(),
            0x42 => rd_u16(val).map(|v| s.en_ffd_idiq = v != 0).is_some(),
            0x43 => rd_u16(val).map(|v| s.en_ffd_uduq = v != 0).is_some(),
            0x46 => rd_f32(val).map(|v| s.pos_kp = v).is_some(),
            0x56 => rd_f32(val).map(|v| s.spd_kp = v).is_some(),
            0x57 => rd_f32(val).map(|v| s.spd_ki = v).is_some(),
            0x59 => rd_f32(val).map(|v| s.spd_kc = v).is_some(),
            0x66 => rd_f32(val).map(|v| s.cur_kp = v).is_some(),
            0x67 => rd_f32(val).map(|v| s.cur_ki = v).is_some(),
            0x69 => rd_f32(val).map(|v| s.cur_kc = v).is_some(),
            0x74 => rd_f32(val).map(|v| s.leso_b0k = v).is_some(),
            0x76 => rd_f32(val).map(|v| s.leso_z3k = v).is_some(),
            0x77 => rd_f32(val).map(|v| s.leso_wp = v).is_some(),
            0x78 => rd_f32(val).map(|v| s.leso_ws = v).is_some(),
            0x79 => rd_f32(val).map(|v| s.leso_wd = v).is_some(),
            0x7A => rd_u16(val).map(|v| s.fwc_enabled = v != 0).is_some(),
            0x7B => rd_f32(val).map(|v| s.fwc_i_max_a = v).is_some(),
            0x7F => rd_f32(val).map(|v| s.fwc_wm_base_rad_s = v).is_some(),
            0xB3 => rd_f32(val).map(|v| s.protect_peak_cur_a = v).is_some(),
            0xB4 => rd_f32(val).map(|v| s.protect_cont_cur_a = v).is_some(),
            0xB5 => rd_f32(val).map(|v| s.protect_cont_time_s = v).is_some(),
            0xB6 => rd_f32(val).map(|v| s.protect_overspeed_rad_s = v).is_some(),
            0xB7 => rd_f32(val).map(|v| s.protect_overspeed_time_s = v).is_some(),
            0xBB => rd_f32(val).map(|v| s.protect_track_err_rad = v).is_some(),
            0xBC => rd_f32(val).map(|v| s.protect_track_time_s = v).is_some(),
            0xBD => rd_f32(val).map(|v| s.protect_vbus_min_v = v).is_some(),
            0xBE => rd_f32(val).map(|v| s.protect_mcu_temp_max_c = v).is_some(),
            0xD9 => rd_u16(val).map(|v| s.zazen_enabled = v != 0).is_some(),
            0xDA => rd_f32(val).map(|v| s.zazen_trigger_time_s = v).is_some(),
            0xE3 => rd_f32(val).map(|v| s.protect_cont_clear_time_s = v).is_some(),
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cal_flash::load_factory_calibration;
    use crate::pac::SimCh32v303Io;
    use k2foc_core::{decode_frame_no_alloc, BoardVariant};

    fn send_and_parse(
        srv: &mut Rs485Server,
        io: &mut SimCh32v303Io,
        hal: &mut Ch32FocHal,
        foc: &mut FocController,
        cal: &LoadedCalibration,
        dst: u8,
        payload: &[u8],
    ) -> Option<(u8, u8, u8, [u8; 96], usize)> {
        let mut req = [0u8; 100];
        let n = encode_frame_no_alloc(dst, payload, &mut req)?;
        let _ = io.take_tx_bytes();
        srv.handle_valid_frame(io, hal, foc, cal, &req[..n]);
        let (reply_buf, rlen) = io.take_tx_bytes();
        if rlen == 0 {
            return None;
        }
        let (addr, st, fn_id, data) = decode_frame_no_alloc(&reply_buf[..rlen])?;
        let mut buf = [0u8; 96];
        buf[..data.len()].copy_from_slice(data);
        Some((addr, st, fn_id, buf, data.len()))
    }

    #[test]
    fn protocol_full_param_matrix_all_19_get_channels_parser_resync_and_safety_guards() {
        let mut io = SimCh32v303Io::new();
        let spec = BoardSpec::for_variant(BoardVariant::Nema17Axis023);
        let cal = load_factory_calibration(&io, &spec);
        let mut hal = Ch32FocHal::new();
        hal.init_hardware(&mut io, 1.0);
        let mut foc = FocController::new(spec, cal.elec_offset_rad, cal.phase_order_invert);
        let mut srv = Rs485Server::new(0x81, *b"k2foc_03_023", &foc);
        let _ = StagedRamParams::from_controller(&foc);

        // 1. StreamFrameParser resyncs across false `0xF7` noise, bad length (`0x01`, `0xFF`), and bad CRC
        let mut parser = StreamFrameParser::default();
        let mut good = [0u8; 64];
        let gn = encode_frame_no_alloc(0x81, &[0x00, FUNC_VERSION], &mut good).unwrap();
        for &b in &[0x00, 0xF7, 0x81, 0x01, 0x00, 0xF7, 0x81, 0x04, 0x00, 0x0F, 0xFF] {
            assert!(parser.push_byte(b).is_none());
        }
        let mut got = None;
        for &b in &good[..gn] {
            if let Some(f) = parser.push_byte(b) {
                got = Some(f);
            }
        }
        assert!(got.is_some());

        // 2. Read every single supported `0x06` parameter ID + unknown ID `0xFE -> 0xAF`
        let all_read_ids = [
            0x00u8, 0x04, 0x05, 0x07, 0x09, 0x0A, 0x0C, 0x0D, 0x0E, 0x15, 0x19, 0x1A, 0x1C, 0x1E,
            0x29, 0x2A, 0x2B, 0x42, 0x43, 0x46, 0x56, 0x57, 0x59, 0x5E, 0x66, 0x67, 0x69, 0x6E,
            0x74, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x7B, 0x7F, 0x80, 0xAD, 0xB3, 0xB4, 0xB5, 0xB6,
            0xB7, 0xBB, 0xBC, 0xBD, 0xBE, 0xC8, 0xCC, 0xD9, 0xDA, 0xE3, 0xEC, 0xED, 0xEE, 0xEF,
            0xF0,
            0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC,
        ];
        for &pid in &all_read_ids {
            let (_, _, f, _, dlen) = send_and_parse(
                &mut srv,
                &mut io,
                &mut hal,
                &mut foc,
                &cal,
                0x81,
                &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, pid],
            )
            .unwrap();
            assert_eq!(f, FUNC_SYS_PARAM);
            assert!(dlen == 2 || dlen == 4, "pid=0x{pid:02x} dlen={dlen}");
        }
        let (_, _, _, unrd, ulen) = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0xFE],
        )
        .unwrap();
        assert_eq!(&unrd[..ulen], &[SYS_PARAM_UNREADABLE]);

        // 3. Stage & apply every writable `0x06` float/u16 parameter, plus verify blocked/NaN/short/unknown writes fail
        let float_writes: &[(u8, f32)] = &[
            (0x0D, 0.85),
            (0x0E, 0.02),
            (0x46, 260.0),
            (0x56, 0.032),
            (0x57, 6.5),
            (0x59, 0.5),
            (0x66, 2.4),
            (0x67, 210.0),
            (0x69, 0.5),
            (0x74, 1.1),
            (0x76, 0.05),
            (0x77, 3800.0),
            (0x78, 3800.0),
            (0x79, 380.0),
            (0x7B, 5.2),
            (0x7F, 125.0),
            (0xB3, 6.0),
            (0xB4, 3.8),
            (0xB5, 1.0),
            (0xB6, 310.0),
            (0xB7, 0.1),
            (0xBB, 0.35),
            (0xBC, 0.1),
            (0xBD, 19.5),
            (0xBE, 112.0),
            (0xDA, 1.2),
            (0xE3, 0.5),
        ];
        for &(pid, val) in float_writes {
            let vb = val.to_le_bytes();
            let (_, _, _, d, l) = send_and_parse(
                &mut srv,
                &mut io,
                &mut hal,
                &mut foc,
                &cal,
                0x81,
                &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, pid, vb[0], vb[1], vb[2], vb[3]],
            )
            .unwrap();
            assert_eq!(&d[..l], &[0x00], "pid=0x{pid:02x}");
        }
        for &(pid, val) in &[(0x0Cu8, 1u16), (0x0C, 3), (0x0C, 2), (0x42, 1), (0x43, 1), (0x7A, 1), (0xD9, 1)] {
            let vb = val.to_le_bytes();
            let (_, _, _, d, l) = send_and_parse(
                &mut srv,
                &mut io,
                &mut hal,
                &mut foc,
                &cal,
                0x81,
                &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, pid, vb[0], vb[1]],
            )
            .unwrap();
            assert_eq!(&d[..l], &[0x00]);
        }
        for &blocked in &[0x09u8, 0x0A, 0x19, 0x5E, 0x6E, 0xCC, 0xFE] {
            let (_, _, _, d, l) = send_and_parse(
                &mut srv,
                &mut io,
                &mut hal,
                &mut foc,
                &cal,
                0x81,
                &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, blocked, 0, 0, 0, 0],
            )
            .unwrap();
            assert_eq!(&d[..l], &[SYS_PARAM_UNREADABLE]);
        }
        // NaN float & truncated u16 rejected
        let nan_b = f32::NAN.to_le_bytes();
        let (_, _, _, d_nan, _) = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0x46, nan_b[0], nan_b[1], nan_b[2], nan_b[3]],
        )
        .unwrap();
        assert_eq!(d_nan[0], SYS_PARAM_UNREADABLE);
        assert!(!srv.stage_param_write(0x0C, &[0x01]));
        assert!(!srv.stage_param_write(0x46, &[0x01, 0x02]));

        // Apply staged params (`0x06 0x03`) and verify `FUNC_FLASH_PARAM` (`0x07`) is rejected read-only
        let _ = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_SYS_PARAM, SYS_PARAM_APPLY],
        )
        .unwrap();
        assert!((foc.pos_kp - 260.0).abs() < 1.0e-4);
        assert!(
            (foc.ffd_total_inertia_kg_m2 - foc.spec.rotor_inertia_kg_m2 / srv.staged.leso_b0k)
                .abs()
                < 1.0e-9
        );
        let (_, st_fl, _, d_fl, _) = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_FLASH_PARAM, 0x01],
        )
        .unwrap();
        assert_ne!(st_fl & FRAME_STATUS_WARNING, 0);
        assert_eq!(d_fl[0], SYS_PARAM_UNREADABLE);

        // 4. Read all 19 `0x08` channels (`0x00..=0x12`) + out-of-range `0x13`
        let (_, _, f_get, _, get_len) = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[
                0x00, FUNC_GET, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
            ],
        )
        .unwrap();
        assert_eq!(f_get, FUNC_GET);
        assert_eq!(get_len, 19 * 4);
        let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_GET, 0x13]).unwrap();

        // 5. `FUNC_CONTROL` (`0x05`), `FUNC_STALL_MODE` (`0x11` modes 1/2/3/4), `FUNC_ERR_DETAIL` (`0x13`),
        //    `FUNC_CUT_DETAIL` (`0x14`), permanent `ERR_BIT_SHUNT_MISMATCH` retention across `0x0C 0x05`,
        //    spinning-motor `0x0B` bootloader refusal, and silent `0xFE` broadcast handling!
        let (_, _, _, d_dis, l_dis) = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_CONTROL, 0x01]).unwrap();
        assert!(!srv.sw_control_enabled);
        assert_eq!(l_dis, 3);
        assert_eq!(d_dis[1], 0);
        let (_, _, _, d_en, _) = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_CONTROL, 0x02]).unwrap();
        assert!(srv.sw_control_enabled);
        assert_eq!(d_en[1], 1);
        let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_CONTROL, 0x03]).unwrap();
        assert!(!srv.sw_control_enabled);
        let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_CONTROL, 0x03]).unwrap();
        assert!(srv.sw_control_enabled);
        let (_, _, _, _, l_rd) = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_CONTROL, 0x04]).unwrap();
        assert_eq!(l_rd, 3);
        // CFS broadcast prefix `frame[3] == 0xFF` is ignored cleanly
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0xFF, &[0xFF, FUNC_RS485_ADDR, 0x02]).is_none());

        for mode in [0x01u8, 0x03, 0x02, 0x04] {
            let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_STALL_MODE, mode]).unwrap();
        }
        let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_ERR_DETAIL]).unwrap();
        let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_CUT_DETAIL]).unwrap();

        foc.error_bits = k2foc_core::ERR_BIT_SHUNT_MISMATCH | k2foc_core::ERR_BIT_TRACKING_ERROR;
        foc.warning_bits = k2foc_core::WARN_BIT_UNDERVOLTAGE;
        let (_, st_err, _, _, _) = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_PROTECTION, 0x05],
        )
        .unwrap();
        assert_ne!(st_err & FRAME_STATUS_ERROR, 0);
        assert_eq!(foc.error_bits, k2foc_core::ERR_BIT_SHUNT_MISMATCH);
        foc.error_bits = 0;

        // CFS `0x0B 0x01` broadcast/unicast is strictly ignored (`data[0]` must be `0x00`)!
        assert!(send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_ENTER_BOOTLOADER, 0x01],
        )
        .is_none());

        // Spinning motor (`pb9_bridge_enabled = true`, `spd = 25 rad/s`) refuses `0x0B 0x00` bootloader jump!
        hal.confirm_normal_app_boot(&mut io);
        foc.pb9_bridge_enabled = true;
        foc.spd_fdb_rad_s = 25.0;
        let (_, st_bl, _, d_bl, _) = send_and_parse(
            &mut srv,
            &mut io,
            &mut hal,
            &mut foc,
            &cal,
            0x81,
            &[0x00, FUNC_ENTER_BOOTLOADER, 0x00],
        )
        .unwrap();
        assert_ne!(st_bl & FRAME_STATUS_WARNING, 0);
        assert_eq!(d_bl[0], 0x01);
        assert!(!hal.dfu_reset_pending);
        assert_eq!(io.bootloader_magic_sram, crate::pac::BOOTLOADER_MAGIC_NORMAL_APP);

        // Broadcast `0xFE` applies stall mode without transmitting a bus-colliding reply
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0xFE, &[0x00, FUNC_STALL_MODE, 0x01]).is_none());
        assert_eq!(foc.stall_mode, StallPinMode::HomingStall);

        // 6. Full protocol edge matrix: unicast `0x0E 0x01`, `023` silent on `0xFF 0x0E 0x02`,
        //    `022` keeps `0x81` on `0x0E 0x01` & `0x0A = 1`, `FRAME_STATUS_STALL`, `0x0C 0x0B` query,
        //    broadcast `0x0B 0x00` while spinning, `0x17` armed status / defaults / unknown sub,
        //    self-echo length guards, buffer-full resync, multi-frame false-`0xF7` resync, and `>5 ms` idle reset!
        io.set_step_dir_pins(true, false); // 0x83
        let (u_addr, _, _, u_d, u_l) =
            send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x81, &[0x00, FUNC_RS485_ADDR, 0x01]).unwrap();
        assert_eq!((u_addr, &u_d[..u_l]), (0x83, &[0x83][..]));
        // `023` must NEVER reply to broadcast `0xFF 0x0E 0x02` (prevents multi-drop collision!)
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0xFF, &[0x00, FUNC_RS485_ADDR, 0x02]).is_none());
        // Broadcast `0xFE 0x0B 0x00` while spinning is silently refused
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0xFE, &[0x00, FUNC_ENTER_BOOTLOADER, 0x00]).is_none());
        assert!(!hal.dfu_reset_pending);

        // `FRAME_STATUS_STALL`, `0x0C 0x0B` read-only fault query, broadcast `0x0C`, and `0x17` edge paths
        foc.pb3_stall_asserted = true;
        let (_, st_stall, _, _, _) =
            send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_PROTECTION, 0x0B]).unwrap();
        assert_ne!(st_stall & FRAME_STATUS_STALL, 0);
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0xFE, &[0x00, FUNC_PROTECTION, 0x0B]).is_none());

        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0xFE, &[0x00, FUNC_TRACE_RING, TRACE_SUB_ARM, 1, 0]).is_none());
        let (_, _, _, tr_st, _) =
            send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_TRACE_RING, TRACE_SUB_STATUS]).unwrap();
        assert_ne!(tr_st[2] & 0x03, 0); // armed & triggered!
        let _ = send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_TRACE_RING, TRACE_SUB_READ_CHUNK]).unwrap();
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_TRACE_RING, 0x99]).is_none());
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, 0x15]).is_none());

        // Self-echo payload-length rejection (`0x0F` with 12B tag, `0x12` with 8B UUID, `0x05` with 0B/2B)
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_VERSION, 1]).is_none());
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_DEV_UUID, 1, 2, 3, 4]).is_none());
        assert!(send_and_parse(&mut srv, &mut io, &mut hal, &mut foc, &cal, 0x83, &[0x00, FUNC_CONTROL, 0x99]).is_none());
        srv.handle_valid_frame(&mut io, &mut hal, &mut foc, &cal, &[0xF7, 0x83, 0x01]);
        srv.handle_valid_frame(&mut io, &mut hal, &mut foc, &cal, &[0xF7, 0x89, 0x03, 0x00, 0x0F, 0x00]);

        // `022` single-drop ignores `STEP`/`DIR` pins on `0x0E 0x01` and reports `0x0A = 1` (`phase_order_invert`)
        let spec_022 = BoardSpec::EXTRUDER_PANCAKE_022;
        let mut cal_022 = load_factory_calibration(&io, &spec_022);
        cal_022.phase_order_invert = true;
        let mut foc_022 = FocController::new(spec_022, 0.0, true);
        let mut srv_022 = Rs485Server::new(0x81, *b"k2foc_03_022", &foc_022);
        io.set_step_dir_pins(true, true);
        let (_, _, _, d022, _) =
            send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_RS485_ADDR, 0x01]).unwrap();
        assert_eq!(d022[0], 0x81);
        let (_, _, _, inv_d, _) =
            send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0x0A]).unwrap();
        assert_eq!(i16::from_le_bytes([inv_d[0], inv_d[1]]), 1);

        // Multi-frame false-`0xF7` resync, buffer-full resync, `> 6`-frame burst, and `> 5 ms` idle truncation reset
        let mut f1 = [0u8; 32];
        let n1 = encode_frame_no_alloc(0x81, &[0x00, FUNC_VERSION], &mut f1).unwrap();
        // False `0xF7` declaring length `30`, followed immediately by TWO valid 6-byte frames!
        io.push_rs485_rx_bytes(&[0xF7, 0x81, 30]);
        for _ in 0..6 {
            io.push_rs485_rx_bytes(&f1[..n1]);
        }
        let _ = io.take_tx_bytes();
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 10);
        let (_, burst_tx_len) = io.take_tx_bytes();
        assert_eq!(burst_tx_len, 6 * 18, "all 6 queued frames after false 0xF7 must be answered");

        // Truncated partial frame flushed after `> 143` ticks (`5.0 ms`) of silence
        io.push_rs485_rx_bytes(&[0xF7, 0x81, 0x10, 0x00]);
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 20);
        assert!(srv_022.parser.buffered_len() > 0);
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 200);
        assert_eq!(srv_022.parser.buffered_len(), 0);
        assert_ne!(foc_022.warning_bits & WARN_BIT_COMM_ERROR, 0);

        // 130-byte garbage stream after `0xF7` exercises buffer-full resync cleanly
        let mut p_full = StreamFrameParser::new();
        p_full.ingest_byte(0xF7);
        p_full.ingest_byte(0x81);
        p_full.ingest_byte(100);
        for _ in 0..140 {
            p_full.ingest_byte(0xAA);
        }
        assert!(p_full.pop_buffered_frame().is_none());
        p_full.ingest_byte(0x11); // non-SOF byte ignored at len == 0
        assert_eq!(p_full.buffered_len(), 0);
        srv_022.poll(&mut io, &mut hal, &mut foc_022, &cal_022);

        // 7. Clamp readback sync on `0x06`, decoupled `0x7B`/`0xB3`, `0x13` 26B diagnostics across
        //    all `ShuntProbeStatus` variants + `boot_confirmed`, broadcast `0x06`, `consume_prefix` trailing
        //    non-SOF byte, UART error + bad CRC warning bit, and `TRACE_SUB_READ_CHUNK` payload!
        assert!(send_and_parse(
            &mut srv_022,
            &mut io,
            &mut hal,
            &mut foc_022,
            &cal_022,
            0xFE,
            &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0x46, 0x00, 0x70, 0x47, 0x46],
        )
        .is_none()); // broadcast write 3500.0 -> clamped to 1200.0 on apply!
        assert!(send_and_parse(
            &mut srv_022,
            &mut io,
            &mut hal,
            &mut foc_022,
            &cal_022,
            0xFE,
            &[0x00, FUNC_SYS_PARAM, SYS_PARAM_APPLY],
        )
        .is_none());
        let (_, _, _, kp_rb, _) = send_and_parse(
            &mut srv_022,
            &mut io,
            &mut hal,
            &mut foc_022,
            &cal_022,
            0x81,
            &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0x46],
        )
        .unwrap();
        assert!((f32::from_le_bytes(kp_rb[..4].try_into().unwrap()) - 1200.0).abs() < 1e-3);

        // Decoupled `0x7B` (`fwc_i_max_a`) vs `0xB3` (`protect_peak_cur_a`), plus `0x77`/`0x69`/`0xE3`
        let f7b = 2.1_f32.to_le_bytes();
        let fb3 = 4.4_f32.to_le_bytes();
        let _ = send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0x7B, f7b[0], f7b[1], f7b[2], f7b[3]]).unwrap();
        let _ = send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0xB3, fb3[0], fb3[1], fb3[2], fb3[3]]).unwrap();
        let _ = send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_APPLY]).unwrap();
        let (_, _, _, rb7b, _) = send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0x7B]).unwrap();
        let (_, _, _, rbb3, _) = send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, 0xB3]).unwrap();
        assert!((f32::from_le_bytes(rb7b[..4].try_into().unwrap()) - 2.1).abs() < 1e-4);
        assert!((f32::from_le_bytes(rbb3[..4].try_into().unwrap()) - 4.4).abs() < 1e-4);
        assert!(send_and_parse(&mut srv_022, &mut io, &mut hal, &mut foc_022, &cal_022, 0x81, &[0x00, FUNC_SYS_PARAM, 0x99]).is_none());

        // `FUNC_ERR_DETAIL` (`0x13`) 26B payload across Pending(0)/Running(1)/Passed(2)/Faulted(3) & boot_confirmed=1
        hal.confirm_normal_app_boot(&mut io);
        for (probe, exp_state) in [
            (ShuntProbeStatus::Pending, 0u8),
            (ShuntProbeStatus::Running { tick: 12 }, 1u8),
            (ShuntProbeStatus::Passed, 2u8),
            (ShuntProbeStatus::Faulted(1), 3u8),
        ] {
            hal.shunt_probe = probe;
            let (_, _, _, err_d, err_l) = send_and_parse(
                &mut srv_022,
                &mut io,
                &mut hal,
                &mut foc_022,
                &cal_022,
                0x81,
                &[0x00, FUNC_ERR_DETAIL],
            )
            .unwrap();
            assert_eq!(err_l, 24);
            assert_eq!(err_d[22], exp_state);
            assert_eq!(err_d[23], 1); // `BOOTLOADER_MAGIC_NORMAL_APP` confirmed
        }

        // Valid frame followed by non-SOF garbage exercises `consume_prefix` trailing resync
        io.push_rs485_rx_bytes(&f1[..n1]);
        io.push_rs485_rx_bytes(&[0x12, 0x34]);
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 210);
        let _ = io.take_tx_bytes();

        // Bare half-duplex bus-release `FE`/`NE` glitch with a valid frame must NOT latch `WARN_BIT_COMM_ERROR`
        foc_022.warning_bits = 0;
        io.usart3_statr |= crate::pac::USART_STATR_FE | crate::pac::USART_STATR_NE;
        io.push_rs485_rx_bytes(&f1[..n1]);
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 215);
        let _ = io.take_tx_bytes();
        assert_eq!(foc_022.warning_bits & WARN_BIT_COMM_ERROR, 0);

        // True hardware RX overrun (`ORE`) sets `WARN_BIT_COMM_ERROR`
        io.usart3_statr |= crate::pac::USART_STATR_ORE;
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 218);
        assert_ne!(foc_022.warning_bits & WARN_BIT_COMM_ERROR, 0);

        // UART framing error + bad CRC frame sets `WARN_BIT_COMM_ERROR`
        foc_022.warning_bits = 0;
        io.usart3_statr |= crate::pac::USART_STATR_FE;
        io.push_rs485_rx_bytes(&[0xF7, 0x81, 0x03, 0x00, FUNC_VERSION, 0xEE]);
        srv_022.poll_at_tick(&mut io, &mut hal, &mut foc_022, &cal_022, 220);
        assert_ne!(foc_022.warning_bits & WARN_BIT_COMM_ERROR, 0);

        // `TRACE_SUB_STATUS` while triggered (not yet complete) & `TRACE_SUB_READ_CHUNK` valid chunk
        foc_022.trace_ring.arm(1, false);
        foc_022.trace_ring.push_outer_tick(true, k2foc_core::TraceSample8::default());
        let (_, _, _, tr_mid, _) = send_and_parse(
            &mut srv_022,
            &mut io,
            &mut hal,
            &mut foc_022,
            &cal_022,
            0x81,
            &[0x00, FUNC_TRACE_RING, TRACE_SUB_STATUS],
        )
        .unwrap();
        assert_eq!(tr_mid[2] & 0x07, 0x03); // armed + triggered, not yet complete!
        let (_, _, _, tr_chk, chk_l) = send_and_parse(
            &mut srv_022,
            &mut io,
            &mut hal,
            &mut foc_022,
            &cal_022,
            0x81,
            &[0x00, FUNC_TRACE_RING, TRACE_SUB_READ_CHUNK, 0, 0, 1],
        )
        .unwrap();
        assert!(chk_l >= 12 && tr_chk[0] == 0);
    }
}
