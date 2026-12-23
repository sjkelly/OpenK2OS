//! Zero-dependency `#![no_std]` Klipper step-generation & Creality K2/K2 Plus extension engine.
//!
//! Shared directly between bare-metal `GD32F303RET6` (`mcu`) / `GD32F303CBT6` (`nozzle_mcu`)
//! firmware (`k2mcu-fw`) and deterministic host unit/SIL simulation suites.

#![cfg_attr(not(test), no_std)]
#![deny(warnings)]

pub mod board;
pub mod engine;
pub mod extras;
pub mod hal;
pub mod periph;
pub mod proto;
pub mod prtouch;
pub mod stepper;
pub mod zip;

pub use board::{BoardProfile, CLOCK_FREQ_HZ};
pub use engine::{BoardSpec, FullBoardSpec, MainBoardSpec, McuEngine, NozzleBoardSpec};
pub use hal::McuHardware;
pub use proto::ShutdownReason;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{
        pin, PA0, PA1, PA15, PA4, PA5, PA6, PA7, PA8, PA9, PB1, PB10, PB13, PB14, PB3, PB4, PB5,
        PB6, PB7, PB8, PB9, PC1, PC12, PC4, PC5, PC6, PC7, PC8, PIN_ADC_TEMPERATURE,
    };
    use crate::extras::{FanCheck, FANCHECK_SAMPLES};
    use crate::proto::{
        check_frame, cmd, encode_frame, resp, vlq_decode_bytes, vlq_decode_i32, vlq_decode_u16,
        vlq_decode_u32, vlq_decode_u8, FrameCheck, MsgBuilder, MESSAGE_HEADER_SIZE, MESSAGE_MAX,
        MESSAGE_TRAILER_SIZE,
    };
    use crate::prtouch::{filter_closest, filter_closest_prev};
    use crate::zip::DeltaZipEncoder;
    use std::collections::VecDeque;

    /// Deterministic virtual CS1237 peripheral responding to 29-clock config R/W & 27-clock data reads.
    #[derive(Default)]
    struct VirtualCs1237 {
        clk_pin: u8,
        sdo_pin: u8,
        enabled: bool,
        reg_cfg: u8,
        samples: VecDeque<i32>,
        prev_clk: bool,
        clk_count: u32,
        last_clk_tick: u32,
        cur_sample: i32,
        cmd_bits: u8,
        rw_val: u8,
    }

    impl VirtualCs1237 {
        fn new(clk_pin: u8, sdo_pin: u8) -> Self {
            Self {
                clk_pin,
                sdo_pin,
                enabled: true,
                reg_cfg: 0x0C,
                samples: VecDeque::new(),
                prev_clk: false,
                clk_count: 0,
                last_clk_tick: 0,
                cur_sample: 0,
                cmd_bits: 0,
                rw_val: 0,
            }
        }

        fn on_clk_edge(&mut self, now: u32, clk: bool, sdo_out: bool, sdo_is_out: bool) -> Option<bool> {
            if !self.enabled {
                return None;
            }
            if !clk && self.prev_clk && now.wrapping_sub(self.last_clk_tick) >= 12_000 {
                // CS1237 exited power-down (SCLK held HIGH >= 100 us): reset bit counter cleanly.
                self.clk_count = 0;
                self.prev_clk = false;
                return Some(false);
            }
            if clk && !self.prev_clk {
                // CS1237 resets bit counter after an idle gap (> 40 us = 4,800 ticks @ 120 MHz).
                if self.clk_count != 0 && now.wrapping_sub(self.last_clk_tick) > 4_800 {
                    self.clk_count = 0;
                }
                self.last_clk_tick = now;
                if self.clk_count == 0 {
                    self.cur_sample = self.samples.pop_front().unwrap_or(0);
                    self.cmd_bits = 0;
                    self.rw_val = 0;
                }
                self.clk_count += 1;
                let c = self.clk_count;
                let sdo_val = if c <= 24 {
                    let bit = 24 - c;
                    Some((((self.cur_sample as u32) >> bit) & 1) != 0)
                } else if c <= 29 {
                    Some(true)
                } else if (30..=36).contains(&c) {
                    if sdo_is_out {
                        self.cmd_bits = (self.cmd_bits << 1) | (sdo_out as u8);
                    }
                    None
                } else if (38..=45).contains(&c) {
                    if self.cmd_bits == 0x65 {
                        if sdo_is_out {
                            self.rw_val = (self.rw_val << 1) | (sdo_out as u8);
                            if c == 45 {
                                self.reg_cfg = self.rw_val;
                            }
                        }
                        None
                    } else if self.cmd_bits == 0x56 {
                        let bit = 45 - c;
                        Some(((self.reg_cfg >> bit) & 1) != 0)
                    } else {
                        Some(false)
                    }
                } else if c == 46 {
                    self.clk_count = 0;
                    Some(false)
                } else {
                    Some(false)
                };
                self.prev_clk = clk;
                return sdo_val;
            }
            self.prev_clk = clk;
            None
        }
    }

    struct SimHw {
        clock: u32,
        next_timer: u32,
        set_timer_calls: u32,
        watchdog_feeds: u32,
        gpio_out: [bool; 64],
        gpio_in: [bool; 64],
        gpio_is_out: [bool; 64],
        gpio_write_log: Vec<(u32, u8, bool)>,
        enable_hw_accel: bool,
        hw_spi_transfers: u32,
        hw_spi_active_log: Vec<bool>,
        hw_exti_counts: [(u32, u32); 6],
        hw_exti_button_dirty: u8,
        baud_cycles: u32,
        hw_pwm_duties: [(u32, u32); 64],
        hw_pwm_attached: [bool; 64],
        adc_val: [u16; 256],
        adc_active_pin: u8,
        adc_ready: bool,
        host_rx: VecDeque<u8>,
        host_tx: Vec<u8>,
        aux_baud: u32,
        aux_active_log: Vec<bool>,
        aux_tx: Vec<u8>,
        aux_rx: VecDeque<u8>,
        cs1237: Option<VirtualCs1237>,
        /// Virtual LIS2DW SPI responder (`WHO_AM_I = 0x44`, FIFO samples).
        lis2dw_fifo: VecDeque<[u8; 6]>,
        lis2dw_cs: u8,
        lis2dw_sclk: u8,
        lis2dw_mosi: u8,
        lis2dw_miso: u8,
        lis2dw_prev_sclk: bool,
        lis2dw_bit_in: u8,
        lis2dw_byte_in: u8,
        lis2dw_tx_bytes: Vec<u8>,
        lis2dw_rx_queue: VecDeque<u8>,
        lis2dw_cur_out: u8,
        lis2dw_bit_out: u8,
        /// Optional TMC2208 half-duplex responder on `tmc_pin`.
        tmc_pin: Option<u8>,
        tmc_reply_bits: VecDeque<bool>,
        tmc_tx_log: Vec<bool>,
    }

    impl SimHw {
        fn new() -> Self {
            Self {
                clock: 1_000_000,
                next_timer: 0,
                set_timer_calls: 0,
                watchdog_feeds: 0,
                gpio_out: [false; 64],
                gpio_in: [false; 64],
                gpio_is_out: [false; 64],
                gpio_write_log: Vec::new(),
                enable_hw_accel: false,
                hw_spi_transfers: 0,
                hw_spi_active_log: Vec::new(),
                hw_exti_counts: [(0, 0); 6],
                hw_exti_button_dirty: 0,
                baud_cycles: 0,
                hw_pwm_duties: [(0, 0); 64],
                hw_pwm_attached: [false; 64],
                adc_val: [2048; 256],
                adc_active_pin: 0,
                adc_ready: false,
                host_rx: VecDeque::new(),
                host_tx: Vec::new(),
                aux_baud: 0,
                aux_active_log: Vec::new(),
                aux_tx: Vec::new(),
                aux_rx: VecDeque::new(),
                cs1237: None,
                lis2dw_fifo: VecDeque::new(),
                lis2dw_cs: 255,
                lis2dw_sclk: 255,
                lis2dw_mosi: 255,
                lis2dw_miso: 255,
                lis2dw_prev_sclk: false,
                lis2dw_bit_in: 0,
                lis2dw_byte_in: 0,
                lis2dw_tx_bytes: Vec::new(),
                lis2dw_rx_queue: VecDeque::new(),
                lis2dw_cur_out: 0,
                lis2dw_bit_out: 0,
                tmc_pin: None,
                tmc_reply_bits: VecDeque::new(),
                tmc_tx_log: Vec::new(),
            }
        }

        fn attach_lis2dw(&mut self, cs: u8, sclk: u8, mosi: u8, miso: u8) {
            self.lis2dw_cs = cs;
            self.lis2dw_sclk = sclk;
            self.lis2dw_mosi = mosi;
            self.lis2dw_miso = miso;
        }

        fn update_lis2dw_spi(&mut self, pin: u8, val: bool) {
            if pin == self.lis2dw_cs {
                if !val {
                    // CS asserted LOW
                    self.lis2dw_bit_in = 0;
                    self.lis2dw_byte_in = 0;
                    self.lis2dw_tx_bytes.clear();
                    self.lis2dw_rx_queue.clear();
                    self.lis2dw_cur_out = 0;
                    self.lis2dw_bit_out = 0;
                }
                return;
            }
            if pin == self.lis2dw_sclk {
                let cs_low = self.lis2dw_cs < 64 && !self.gpio_out[self.lis2dw_cs as usize];
                if cs_low {
                    // Mode 3 (CPOL=1, CPHA=1): drive MISO on falling edge, sample MOSI on rising edge
                    if !val && self.lis2dw_prev_sclk {
                        if self.lis2dw_bit_out == 0 {
                            self.lis2dw_cur_out = self.lis2dw_rx_queue.pop_front().unwrap_or(0);
                        }
                        let bit = ((self.lis2dw_cur_out >> (7 - self.lis2dw_bit_out)) & 1) != 0;
                        self.gpio_in[self.lis2dw_miso as usize] = bit;
                        self.lis2dw_bit_out = (self.lis2dw_bit_out + 1) & 7;
                    } else if val && !self.lis2dw_prev_sclk {
                        let mosi = self.gpio_out[self.lis2dw_mosi as usize];
                        self.lis2dw_byte_in = (self.lis2dw_byte_in << 1) | (mosi as u8);
                        self.lis2dw_bit_in += 1;
                        if self.lis2dw_bit_in == 8 {
                            let b = self.lis2dw_byte_in;
                            self.lis2dw_tx_bytes.push(b);
                            self.lis2dw_bit_in = 0;
                            self.lis2dw_byte_in = 0;
                            if self.lis2dw_tx_bytes.len() == 1 {
                                match b {
                                    0x8F => self.lis2dw_rx_queue.push_back(0x44), // WHO_AM_I
                                    0xAF => self
                                        .lis2dw_rx_queue
                                        .push_back((self.lis2dw_fifo.len().min(31)) as u8),
                                    0xA8 => {
                                        let sample = self.lis2dw_fifo.pop_front().unwrap_or([0; 6]);
                                        for sb in sample {
                                            self.lis2dw_rx_queue.push_back(sb);
                                        }
                                    }
                                    _ => {}
                                }
                            }
                        }
                    }
                }
                self.lis2dw_prev_sclk = val;
            }
        }
    }

    impl McuHardware for SimHw {
        fn clock_ticks(&self) -> u32 {
            self.clock
        }
        fn set_next_timer(&mut self, waketime: u32) {
            self.next_timer = waketime;
            self.set_timer_calls += 1;
        }
        fn disable_irqs(&mut self) -> u32 {
            0
        }
        fn restore_irqs(&mut self, _primask: u32) {}
        fn watchdog_feed(&mut self) {
            self.watchdog_feeds += 1;
        }
        fn system_reset(&mut self) -> ! {
            panic!("SimHw::system_reset invoked")
        }
        fn gpio_config_output(&mut self, pin: u8, high: bool) {
            self.gpio_is_out[pin as usize] = true;
            self.gpio_out[pin as usize] = high;
            self.gpio_in[pin as usize] = high;
            self.update_lis2dw_spi(pin, high);
        }
        fn gpio_config_input(&mut self, pin: u8, _pull_up: i8) {
            self.gpio_is_out[pin as usize] = false;
            if let Some(cs) = &mut self.cs1237 {
                if pin == cs.sdo_pin && (cs.clk_count == 0 || cs.clk_count == 27) {
                    cs.clk_count = 0;
                    // Ready whenever samples queued or config handshake active.
                    self.gpio_in[pin as usize] = cs.samples.is_empty() && cs.reg_cfg == 0x3C;
                }
            }
        }
        fn gpio_write(&mut self, pin: u8, high: bool) {
            self.gpio_out[pin as usize] = high;
            self.gpio_in[pin as usize] = high;
            self.gpio_write_log.push((self.clock, pin, high));
            if self.tmc_pin == Some(pin) {
                self.tmc_tx_log.push(high);
            }
            if let Some(cs) = &mut self.cs1237 {
                if pin == cs.clk_pin {
                    let sdo_out = self.gpio_out[cs.sdo_pin as usize];
                    let sdo_is_out = self.gpio_is_out[cs.sdo_pin as usize];
                    if let Some(v) = cs.on_clk_edge(self.clock, high, sdo_out, sdo_is_out) {
                        self.gpio_in[cs.sdo_pin as usize] = v;
                    }
                }
            }
            self.update_lis2dw_spi(pin, high);
        }
        fn gpio_toggle(&mut self, pin: u8) {
            let next = !self.gpio_out[pin as usize];
            self.gpio_write(pin, next);
        }
        fn gpio_read_input(&self, pin: u8) -> bool {
            if let Some(cs) = &self.cs1237 {
                if pin == cs.sdo_pin
                    && (cs.clk_count == 0
                        || (cs.clk_count == 27
                            && self.clock.wrapping_sub(cs.last_clk_tick) > 4_800))
                {
                    return cs.samples.is_empty() && cs.reg_cfg == 0x3C;
                }
            }
            self.gpio_in[pin as usize]
        }
        fn gpio_read_output(&self, pin: u8) -> bool {
            self.gpio_out[pin as usize]
        }
        fn adc_setup(&mut self, _pin: u8) -> bool {
            true
        }
        fn adc_start_sample(&mut self, pin: u8) -> bool {
            if self.adc_ready {
                return false;
            }
            self.adc_active_pin = pin;
            self.adc_ready = true;
            true
        }
        fn adc_poll_sample(&mut self) -> Option<u16> {
            if self.adc_ready {
                self.adc_ready = false;
                Some(self.adc_val[self.adc_active_pin as usize])
            } else {
                None
            }
        }
        fn serial_tx_push(&mut self, bytes: &[u8]) -> bool {
            self.host_tx.extend_from_slice(bytes);
            true
        }
        fn serial_rx_pop(&mut self) -> Option<u8> {
            self.host_rx.pop_front()
        }
        fn aux_uart_enable(&mut self, baud: u32) {
            self.aux_baud = baud;
        }
        fn aux_uart_set_active(&mut self, active: bool) {
            self.aux_active_log.push(active);
        }
        fn aux_uart_tx_ready(&self) -> bool {
            true
        }
        fn aux_uart_tx_complete(&self) -> bool {
            true
        }
        fn aux_uart_write_byte(&mut self, byte: u8) {
            self.aux_tx.push(byte);
        }
        fn aux_uart_read_byte(&mut self) -> Option<u8> {
            self.aux_rx.pop_front()
        }
        fn delay_ticks(&mut self, ticks: u32) {
            self.clock = self.clock.wrapping_add(ticks);
            if let Some(pin) = self.tmc_pin {
                if !self.gpio_is_out[pin as usize] {
                    if let Some(bit) = self.tmc_reply_bits.pop_front() {
                        self.gpio_in[pin as usize] = bit;
                    }
                }
            }
        }
        fn wait_until(&mut self, deadline: u32) {
            if hal::time_is_before(self.clock, deadline) {
                let dt = deadline.wrapping_sub(self.clock);
                self.delay_ticks(dt);
            }
        }
        fn spi_hw_configure(&mut self, miso: u8, mosi: u8, sclk: u8, _mode: u8, _rate: u32) -> Option<u8> {
            if self.enable_hw_accel && miso == PA6 && mosi == PA7 && sclk == PA5 {
                Some(0)
            } else {
                None
            }
        }
        fn spi_hw_configure_bus(&mut self, bus: u8, _mode: u8, _rate: u32) -> bool {
            self.enable_hw_accel && bus == 0
        }
        fn spi_hw_set_active(&mut self, bus: u8, active: bool) {
            if self.enable_hw_accel && bus == 0 {
                self.hw_spi_active_log.push(active);
            }
        }
        fn spi_hw_transfer(&mut self, _bus: u8, data: &mut [u8], receive: bool) {
            self.hw_spi_transfers += 1;
            if receive && data.len() >= 2 && data[0] == 0x8F {
                data[0] = 0xFF;
                data[1] = 0x44;
            }
        }
        fn exti_attach_counter(&mut self, pin: u8, counter_idx: u8) -> bool {
            self.enable_hw_accel && (pin & 0xF) >= 5 && (counter_idx as usize) < 6
        }
        fn exti_read_counter(&self, counter_idx: u8) -> (u32, u32) {
            self.hw_exti_counts[counter_idx as usize]
        }
        fn exti_attach_button(&mut self, pin: u8, group_idx: u8) -> bool {
            self.enable_hw_accel && (pin & 0xF) >= 5 && group_idx < 4
        }
        fn exti_take_button_dirty(&mut self, group_idx: u8) -> bool {
            let bit = 1u8 << group_idx;
            if (self.hw_exti_button_dirty & bit) != 0 {
                self.hw_exti_button_dirty &= !bit;
                true
            } else {
                false
            }
        }
        fn serial_cycle_baud(&mut self) {
            self.baud_cycles += 1;
        }
        fn hw_pwm_attach(&mut self, pin: u8, cycle_ticks: u32, initial_high: bool) -> bool {
            if !self.enable_hw_accel || (pin as usize) >= 64 {
                return false;
            }
            self.hw_pwm_attached[pin as usize] = true;
            self.hw_pwm_duties[pin as usize] = (if initial_high { cycle_ticks } else { 0 }, cycle_ticks);
            true
        }
        fn hw_pwm_set_duty(&mut self, pin: u8, on_ticks: u32, cycle_ticks: u32) {
            if (pin as usize) < 64 {
                self.hw_pwm_duties[pin as usize] = (on_ticks, cycle_ticks);
                self.gpio_out[pin as usize] = on_ticks > 0;
            }
        }
        fn hw_pwm_detach(&mut self, pin: u8) {
            if (pin as usize) < 64 {
                self.hw_pwm_attached[pin as usize] = false;
            }
        }
        fn hw_pwm_reset_all(&mut self) {
            self.hw_pwm_attached = [false; 64];
        }
    }

    fn send_host_cmd<const M: usize, B: BoardSpec>(
        eng: &mut McuEngine<SimHw, M, B>,
        seq: &mut u8,
        m: &MsgBuilder,
    ) {
        let mut frame = [0u8; MESSAGE_MAX];
        let n = encode_frame(*seq, m.as_payload().unwrap(), &mut frame).unwrap();
        *seq = (*seq + 1) & 0x0F;
        for &b in &frame[..n] {
            eng.hw.host_rx.push_back(b);
        }
        eng.poll_background();
    }

    fn drain_host_responses<const M: usize, B: BoardSpec>(
        eng: &mut McuEngine<SimHw, M, B>,
    ) -> Vec<(i32, Vec<u8>)> {
        let mut out = Vec::new();
        let mut buf = std::mem::take(&mut eng.hw.host_tx);
        let mut need_sync = false;
        while !buf.is_empty() {
            match check_frame(&mut need_sync, &buf) {
                FrameCheck::NeedMore => break,
                FrameCheck::Discard(n) => {
                    buf.drain(..n);
                }
                FrameCheck::Valid { len, .. } => {
                    let pay = buf[MESSAGE_HEADER_SIZE..len - MESSAGE_TRAILER_SIZE].to_vec();
                    buf.drain(..len);
                    let mut p = 0;
                    while p < pay.len() {
                        let mid = vlq_decode_i32(&pay, &mut p).unwrap();
                        out.push((mid, pay[p..].to_vec()));
                        break;
                    }
                }
            }
        }
        out
    }

    #[test]
    fn delta_zip_matches_k2prtouch_wire_format() {
        let samples = [100_000i32, 100_012, 99_990, 120_000, -5_000_000, -4_999_995];
        let mut enc = DeltaZipEncoder::new();
        for &s in &samples {
            assert!(enc.push(s).is_some());
        }
        let mut blob = [0u8; 64];
        let encoded = enc.finalize(&mut blob).unwrap();
        // Verify with independent clean-room decoder matching k2prtouch/src/zip.rs
        let count = encoded[0] as usize;
        assert_eq!(count, samples.len());
        let sel_count = count.div_ceil(4);
        let mut pos = 1 + sel_count;
        let mut acc: i64 = 0;
        for (i, &expected) in samples.iter().enumerate() {
            let sel = encoded[sel_count - (i / 4)];
            let w = (((sel >> ((i % 4) * 2)) & 3) as usize) + 1;
            let d: i64 = match w {
                1 => (encoded[pos] as i8) as i64,
                2 => i16::from_le_bytes([encoded[pos], encoded[pos + 1]]) as i64,
                3 => {
                    let r = (encoded[pos] as u32)
                        | ((encoded[pos + 1] as u32) << 8)
                        | ((encoded[pos + 2] as u32) << 16);
                    (((r << 8) as i32) >> 8) as i64
                }
                4 => i32::from_le_bytes(encoded[pos..pos + 4].try_into().unwrap()) as i64,
                _ => unreachable!(),
            };
            pos += w;
            acc = acc.wrapping_add(d);
            assert_eq!(acc as i32, expected);
        }
        assert_eq!(pos, encoded.len());
    }

    #[test]
    fn identify_config_and_gpio_status_main_and_nozzle() {
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        // INITIAL_PINS: !PC8=0, !PC12=0, PB0=1, PA12=1
        assert!(!eng.hw.gpio_read_output(PC8));
        assert!(eng.hw.gpio_read_output(board::PB0));
        let boot_msgs = drain_host_responses(&mut eng);
        assert!(boot_msgs.iter().any(|(id, _)| *id == resp::STARTING));

        // Fetch full zlib identify stream
        let mut seq = 0u8;
        let mut raw_zlib = Vec::new();
        let mut off = 0u32;
        loop {
            let mut m = MsgBuilder::new(cmd::IDENTIFY);
            m.push_u32(off);
            m.push_u8(40);
            send_host_cmd(&mut eng, &mut seq, &m);
            let resps = drain_host_responses(&mut eng);
            let (_, body) = resps
                .iter()
                .find(|(id, _)| *id == resp::IDENTIFY_RESPONSE)
                .expect("identify_response");
            let mut p = 0;
            assert_eq!(vlq_decode_u32(body, &mut p).unwrap(), off);
            let chunk = vlq_decode_bytes(body, &mut p).unwrap();
            if chunk.is_empty() {
                break;
            }
            raw_zlib.extend_from_slice(chunk);
            off += chunk.len() as u32;
        }
        assert_eq!(raw_zlib, BoardProfile::MainGd32f303xe.identify_zlib());
        assert_eq!(&raw_zlib[0..2], &[0x78, 0x9C]);

        // Verify get_config move_count == 3072
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::GET_CONFIG));
        let resps = drain_host_responses(&mut eng);
        let (_, body) = resps.iter().find(|(id, _)| *id == resp::CONFIG).unwrap();
        let mut p = 0;
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 0);
        let _crc = vlq_decode_u32(body, &mut p).unwrap();
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 0);
        assert_eq!(vlq_decode_u16(body, &mut p).unwrap(), 3072);

        // Verify query_gpio_status reads OCTL (+0x0C), not ISTAT
        eng.hw.gpio_out[PC8 as usize] = false;
        eng.hw.gpio_in[PC8 as usize] = true; // Force input != output latch
        let mut qg = MsgBuilder::new(cmd::QUERY_GPIO_STATUS);
        qg.push_u8(0);
        qg.push_u8(PC8);
        send_host_cmd(&mut eng, &mut seq, &qg);
        let resps = drain_host_responses(&mut eng);
        let (_, body) = resps.iter().find(|(id, _)| *id == resp::GPIO_STATUS).unwrap();
        let mut p = 0;
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 0);
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 0); // OCTL is false!

        // Verify config_transparent is REJECTED on `mcu` (protects PB10/PB11!)
        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);
        let mut ct = MsgBuilder::new(cmd::CONFIG_TRANSPARENT);
        ct.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &ct);
        assert!(eng.is_shutdown());
        assert_eq!(eng.shutdown_reason(), ShutdownReason::InvalidCommand as u16);
    }

    #[test]
    fn stepper_both_edge_and_trsync_endstop_stop() {
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(8);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Stepper oid=0 (both_edge: invert=-1, pulse=0), trsync oid=1, endstop oid=2 on PC7
        let mut cs = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs.push_u8(0);
        cs.push_u8(PB6);
        cs.push_u8(PB5);
        cs.push_i32(-1);
        cs.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &cs);

        let mut ct = MsgBuilder::new(cmd::CONFIG_TRSYNC);
        ct.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &ct);

        let mut ce = MsgBuilder::new(cmd::CONFIG_ENDSTOP);
        ce.push_u8(2);
        ce.push_u8(PC7);
        ce.push_i32(1);
        send_host_cmd(&mut eng, &mut seq, &ce);
        eng.hw.gpio_in[PC7 as usize] = true; // Idle HIGH

        let mut sot = MsgBuilder::new(cmd::STEPPER_STOP_ON_TRIGGER);
        sot.push_u8(0);
        sot.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &sot);

        // Start trsync + endstop homing (trigger on PC7 LOW)
        let mut ts = MsgBuilder::new(cmd::TRSYNC_START);
        ts.push_u8(1);
        ts.push_u32(1_500_000);
        ts.push_u32(100_000);
        ts.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &ts);

        let mut eh = MsgBuilder::new(cmd::ENDSTOP_HOME);
        eh.push_u8(2);
        eh.push_u32(1_005_000);
        eh.push_u32(1_000);
        eh.push_u8(2);
        eh.push_u32(5_000);
        eh.push_u8(0); // trigger on LOW
        eh.push_u8(1);
        eh.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &eh);

        // Queue 10 forward steps starting at t=1_010_000, interval=10_000
        let mut dir = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        dir.push_u8(0);
        dir.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &dir);

        let mut rsc = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
        rsc.push_u8(0);
        rsc.push_u32(1_000_000);
        send_host_cmd(&mut eng, &mut seq, &rsc);

        let mut qs = MsgBuilder::new(cmd::QUEUE_STEP);
        qs.push_u8(0);
        qs.push_u32(10_000);
        qs.push_u16(10);
        qs.push_i16(0);
        send_host_cmd(&mut eng, &mut seq, &qs);

        // Step clock forward; assert PC7 LOW after 4 steps (~1_042_000)
        for step in 0..100 {
            eng.hw.clock = 1_000_000 + step * 1_000;
            if eng.hw.clock >= 1_042_000 {
                eng.hw.gpio_in[PC7 as usize] = false;
            }
            eng.on_timer_isr();
            eng.poll_background();
        }
        assert!(!eng.is_shutdown());
        assert_eq!(eng.steppers[0].count, 0);
        assert!(eng.steppers[0].get_position() >= 4 && eng.steppers[0].get_position() <= 5);
        let resps = drain_host_responses(&mut eng);
        assert!(resps.iter().any(|(id, body)| {
            if *id != resp::TRSYNC_STATE {
                return false;
            }
            let mut p = 0;
            let _oid = vlq_decode_u8(body, &mut p).unwrap();
            let can_trig = vlq_decode_u8(body, &mut p).unwrap();
            let reason = vlq_decode_u8(body, &mut p).unwrap();
            can_trig == 0 && reason == 1
        }));
    }

    #[test]
    fn adc_out_of_range_triggers_hard_shutdown_and_cuts_heaters() {
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Turn bed heater PC8 ON (default_value = 0)
        let mut cd = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cd.push_u8(0);
        cd.push_u32(PC8 as u32);
        cd.push_u8(1);
        cd.push_u8(0);
        cd.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &cd);
        assert!(eng.hw.gpio_read_output(PC8));

        // Configure bed thermistor ADC on PC4 with bounds [500, 3500], range_check_count=2
        let mut ca = MsgBuilder::new(cmd::CONFIG_ANALOG_IN);
        ca.push_u8(1);
        ca.push_u32(PC4 as u32);
        send_host_cmd(&mut eng, &mut seq, &ca);

        eng.hw.adc_val[PC4 as usize] = 4095; // Open thermistor fault!
        let mut qa = MsgBuilder::new(cmd::QUERY_ANALOG_IN);
        qa.push_u8(1);
        qa.push_u32(1_001_000);
        qa.push_u32(2_000);
        qa.push_u8(1);
        qa.push_u32(10_000);
        qa.push_u16(500);
        qa.push_u16(3500);
        qa.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &qa);

        for t in (1_001_000..=1_060_000).step_by(2_400) {
            eng.hw.clock = t;
            eng.on_timer_isr();
            if eng.is_shutdown() {
                break;
            }
        }
        assert!(eng.is_shutdown());
        assert_eq!(eng.shutdown_reason(), ShutdownReason::AdcOutOfRange as u16);
        assert!(!eng.hw.gpio_read_output(PC8), "PC8 bed heater MUST be cut immediately on ADC fault!");
        assert!(eng.hw.gpio_read_output(PA9), "PA9 shared ~EN MUST be driven HIGH on shutdown!");
    }

    #[test]
    fn prtouch_pres_cs1237_lmt_dead_and_pa15_trigger() {
        let mut hw = SimHw::new();
        let mut cs = VirtualCs1237::new(PB13, PB14);
        // Queue 130 baseline samples (0) followed by a clean contact ramp (+5000, +6000, +7000, +8000, +9000)
        for _ in 0..130 {
            cs.samples.push_back(100);
        }
        for v in [100, 100, 5000, 6000, 7500, 9000, 10500] {
            cs.samples.push_back(v);
        }
        hw.cs1237 = Some(cs);

        let mut eng: McuEngine<SimHw, 3072> = McuEngine::new_const(hw, BoardProfile::NozzleGd32f303xb);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        let mut cp = MsgBuilder::new(cmd::CONFIG_PRTOUCH_PRES);
        cp.push_u8(0);
        cp.push_u8(0);
        cp.push_u32(PA15 as u32);
        cp.push_u32(PB13 as u32);
        cp.push_u32(PB14 as u32);
        send_host_cmd(&mut eng, &mut seq, &cp);
        assert!(eng.hw.gpio_read_output(PA15)); // Idle HIGH

        let mut sp = MsgBuilder::new(cmd::START_PRTOUCH_PRES);
        sp.push_u8(0);
        sp.push_u8(0x3C); // 1280 Hz, 128x PGA
        sp.push_u32(93_750);
        sp.push_u8(0); // tftr
        sp.push_u8(1); // hftr
        sp.push_u32(0); // lftr
        sp.push_i32(4000); // min_hold
        sp.push_i32(10000); // max_hold (!= min_hold => trigger mode)
        sp.push_i32(500); // add_hold
        sp.push_u32(128); // lmt_dead in samples!
        send_host_cmd(&mut eng, &mut seq, &sp);

        // Pump background polling: first 2 polls configure CS1237 (write 0x65, read 0x56 -> 0x3C)
        for _ in 0..160 {
            eng.hw.clock = eng.hw.clock.wrapping_add(93_750);
            eng.poll_background();
            if eng.prtouch_pres.tri_chxs != 0 {
                break;
            }
        }
        assert_eq!(eng.hw.cs1237.as_ref().unwrap().reg_cfg, 0x3C);
        assert_eq!(eng.prtouch_pres.tri_chxs, 1);
        assert!(!eng.hw.gpio_read_output(PA15), "PA15 MUST pull LOW on contact trigger!");
        assert_eq!(eng.prtouch_pres.acq_tick, 0, "Capture MUST freeze on trigger!");
        assert!(eng.prtouch_pres.channels[0].sample_cnt >= 128);

        // Stop with sta_swap=1 releases PA15 back HIGH
        let mut stp = MsgBuilder::new(cmd::STOP_PRTOUCH_PRES);
        stp.push_u8(0);
        stp.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &stp);
        // Simulate realistic >100 us idle gap while CS1237 is powered down before apax wakes it.
        eng.hw.clock = eng.hw.clock.wrapping_add(15_000);
        assert!(eng.hw.gpio_read_output(PA15));
    }

    #[test]
    fn prtouch_pres_slow_ramp_with_full_filter_cascade() {
        // Verify filter_closest_prev rejects single-sample impulse spikes anchored to buf[0].
        let mut spike = [100, 9999, 104, 102, -5000, 110];
        filter_closest_prev(&mut spike);
        assert_eq!(spike[1], 102);

        // Realistic K2 Plus probe ramp at 1280 Hz with non-zero DC offset and ned_tftr=5,
        // ned_hftr=1, ned_lftr=800, pres_tri_hold=(4000, 10000, 500), lmt_dead=128.
        // A ~2.5 mm/s bed touch ramps load-cell counts steadily (+200 counts/sample) over ~30 ms;
        // the 55-sample delayed baseline (`src[20]` -> `hf_hist[20]`) must preserve full delta
        // and trigger promptly at ~5000 counts (well before `max_hold = 10000`).
        let mut hw = SimHw::new();
        let mut cs = VirtualCs1237::new(PB13, PB14);
        let dc = 240_000i32;
        for _ in 0..135 {
            cs.samples.push_back(dc);
        }
        // Gradual contact ramp: +550/sample over 20 samples (~15 ms), peaking at +11000
        // (old 12-sample hf_hist would attenuate this severely; 55-sample delay sees full ramp).
        for step in 1..=25 {
            cs.samples.push_back(dc - step * 550);
        }
        hw.cs1237 = Some(cs);

        let mut eng: McuEngine<SimHw, 3072> = McuEngine::new_const(hw, BoardProfile::NozzleGd32f303xb);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        let mut cp = MsgBuilder::new(cmd::CONFIG_PRTOUCH_PRES);
        cp.push_u8(0);
        cp.push_u8(0);
        cp.push_u32(PA15 as u32);
        cp.push_u32(PB13 as u32);
        cp.push_u32(PB14 as u32);
        send_host_cmd(&mut eng, &mut seq, &cp);

        let mut sp = MsgBuilder::new(cmd::START_PRTOUCH_PRES);
        sp.push_u8(0);
        sp.push_u8(0x3C);
        sp.push_u32(93_750);
        sp.push_u8(5); // ned_tftr
        sp.push_u8(1); // ned_hftr
        sp.push_u32(800); // ned_lftr
        sp.push_i32(4000);
        sp.push_i32(10000);
        sp.push_i32(500);
        sp.push_u32(128);
        send_host_cmd(&mut eng, &mut seq, &sp);

        for _ in 0..170 {
            eng.hw.clock = eng.hw.clock.wrapping_add(93_750);
            eng.poll_background();
            if eng.prtouch_pres.tri_chxs != 0 {
                break;
            }
        }
        assert_eq!(eng.prtouch_pres.tri_chxs, 1, "Must trigger on realistic slow negative ramp!");
        assert!(!eng.hw.gpio_read_output(PA15));
        // Must trigger right around the 4000/4500/5000 ladder (~10-12 samples into ramp), NOT max_hold
        assert!(
            eng.prtouch_pres.channels[0].sample_cnt <= 148,
            "Triggered too late at sample_cnt={}",
            eng.prtouch_pres.channels[0].sample_cnt
        );
    }

    #[test]
    fn z_align_two_pass_and_fancheck_rpm_and_transparent_and_tmcuart() {
        // 1. FanCheck RPM accuracy: 6 samples high, 6 samples low -> avg_high = 6 -> 48000 / 6 = 8000 RPM
        let mut buf = [0u8; FANCHECK_SAMPLES];
        for (i, b) in buf.iter_mut().enumerate() {
            *b = if (i / 6) % 2 == 0 { 1 } else { 0 };
        }
        assert_eq!(FanCheck::compute_rpm(&buf), 8000);
        // Stuck pin -> 0 RPM
        assert_eq!(FanCheck::compute_rpm(&[1u8; FANCHECK_SAMPLES]), 0);
        assert_eq!(filter_closest(&[100, 9999, 104, 102, -5000]), 101);

        // 2. Z-Align 2-pass deltaError1 verification
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;
        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(8);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        let mut cz = MsgBuilder::new(cmd::CONFIG_Z_ALIGN);
        cz.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &cz);
        // Z0: PB6/PB5/PA15, Z1: PB15/PA1/PA8, untriggered = 1
        for (idx, zs, zd, zes) in [(0u8, PB6, PB5, PA15), (1u8, board::PB15, PA1, PA8)] {
            let mut ca = MsgBuilder::new(cmd::CONFIG_Z_ALIGN_ADD);
            ca.push_u8(0);
            ca.push_u8(idx);
            ca.push_u8(zs);
            ca.push_u8(zd);
            ca.push_u8(1);
            ca.push_u8(zes);
            ca.push_u8(1);
            send_host_cmd(&mut eng, &mut seq, &ca);
            eng.hw.gpio_in[zes as usize] = true;
        }
        let mut qz = MsgBuilder::new(cmd::QUERY_Z_ALIGN);
        qz.push_u8(0);
        qz.push_u8(1);
        qz.push_u32(10_000);
        qz.push_u32(20_000);
        qz.push_u32(5); // risingDist = 5
        qz.push_u8(2);  // filterCnt = 2
        qz.push_u32(50); // safeDist = 50
        send_host_cmd(&mut eng, &mut seq, &qz);

        // Simulate Z0 at height 10, Z1 at height 13 (skew = +3 steps)
        let mut z_pos = [10i32, 13i32];
        let mut prev_zs = [false, false];
        let mut done_report = None;
        for _ in 0..400 {
            eng.hw.clock = eng.hw.clock.wrapping_add(20_000);
            eng.on_timer_isr();
            eng.poll_background();
            // Track toggled step pins
            for (i, (zs, zd, zes)) in [(PB6, PB5, PA15), (board::PB15, PA1, PA8)].iter().enumerate() {
                let s = eng.hw.gpio_read_output(*zs);
                if s != prev_zs[i] {
                    prev_zs[i] = s;
                    if eng.hw.gpio_read_output(*zd) {
                        z_pos[i] += 1;
                    } else {
                        z_pos[i] -= 1;
                    }
                }
                eng.hw.gpio_in[*zes as usize] = z_pos[i] > 0; // untriggered when > 0
            }
            for (id, body) in drain_host_responses(&mut eng) {
                if id == resp::Z_ALIGN_STATUS {
                    let mut p = 0;
                    let _oid = vlq_decode_u8(&body, &mut p).unwrap();
                    let flag = vlq_decode_i32(&body, &mut p).unwrap();
                    let de1 = vlq_decode_i32(&body, &mut p).unwrap();
                    if flag != 0 {
                        done_report = Some((flag, de1));
                    }
                }
            }
            if done_report.is_some() {
                break;
            }
        }
        assert_eq!(done_report, Some((1, 0))); // After quick+slow1 aligned both to 0, slow2 has deltaError1 == 0!

        // 3. Transparent RS485 length-aware bridge on `nozzle_mcu` (including empty flush)
        let mut noz: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::NozzleGd32f303xb);
        noz.boot_init();
        let _ = drain_host_responses(&mut noz);
        let mut nseq = 0u8;
        let mut na = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        na.push_u8(8);
        send_host_cmd(&mut noz, &mut nseq, &na);
        let mut ct = MsgBuilder::new(cmd::CONFIG_TRANSPARENT);
        ct.push_u8(0);
        send_host_cmd(&mut noz, &mut nseq, &ct);
        assert_eq!(noz.hw.aux_baud, 230_400);

        // Pre-load RS485 reply `[0xF7, 0x81, 0x04, 0x00, 0x0F, 0xAA, 0x55]` (LEN=4 -> 7 bytes total)
        let mut ts = MsgBuilder::new(cmd::TRANSPARENT_SEND);
        ts.push_u8(0);
        ts.push_bytes(&[0xF7, 0x81, 0x03, 0x00, 0x0F, 0x12]);
        ts.push_u32(100);
        send_host_cmd(&mut noz, &mut nseq, &ts);
        let reply_frame = [0xF7u8, 0x81, 0x04, 0x00, 0x0F, 0xAA, 0x55];
        for tick in 0..30 {
            noz.hw.clock = noz.hw.clock.wrapping_add(30_000);
            if tick == 10 {
                for &b in &reply_frame {
                    noz.hw.aux_rx.push_back(b);
                }
            }
            noz.on_timer_isr();
            noz.poll_background();
        }
        assert_eq!(noz.hw.aux_tx, &[0xF7, 0x81, 0x03, 0x00, 0x0F, 0x12]);
        let resps = drain_host_responses(&mut noz);
        let (_, body) = resps
            .iter()
            .find(|(id, _)| *id == resp::TRANSPARENT_RESPONSE)
            .unwrap();
        let mut p = 0;
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 0);
        assert_eq!(vlq_decode_bytes(body, &mut p).unwrap(), &reply_frame);

        // 3b. Transparent RS485 dynamic baud tracking (`0xF7 ... 0x0D <code, A5, 5A>`) + 10 s deadman revert!
        let mut ts_625 = MsgBuilder::new(cmd::TRANSPARENT_SEND);
        ts_625.push_u8(0);
        ts_625.push_bytes(&[0xF7, 0x81, 0x06, 0x00, 0x0D, 0x01, 0xA5, 0x5A, 0x00]);
        ts_625.push_u32(50);
        send_host_cmd(&mut noz, &mut nseq, &ts_625);
        let reply_625 = [0xF7u8, 0x81, 0x04, 0x00, 0x0D, 0x01, 0x00];
        for tick in 0..30 {
            noz.hw.clock = noz.hw.clock.wrapping_add(30_000);
            if tick == 10 {
                for &b in &reply_625 {
                    noz.hw.aux_rx.push_back(b);
                }
            }
            noz.on_timer_isr();
            noz.poll_background();
        }
        assert_eq!(noz.hw.aux_baud, 625_000, "unicast 0x0D reply must switch USART3 to 625k");
        let _ = drain_host_responses(&mut noz);

        // Broadcast 1.25M (no reply -> switches on deadline!)
        let mut ts_1250 = MsgBuilder::new(cmd::TRANSPARENT_SEND);
        ts_1250.push_u8(0);
        ts_1250.push_bytes(&[0xF7, 0xFF, 0x06, 0x00, 0x0D, 0x02, 0xA5, 0x5A, 0x00]);
        ts_1250.push_u32(5);
        send_host_cmd(&mut noz, &mut nseq, &ts_1250);
        for _ in 0..40 {
            noz.hw.clock = noz.hw.clock.wrapping_add(30_000);
            noz.on_timer_isr();
            noz.poll_background();
        }
        assert_eq!(noz.hw.aux_baud, 1_250_000, "broadcast 0x0D must switch USART3 to 1.25M");
        let _ = drain_host_responses(&mut noz);

        // Advance clock by > 10.0 s (1,200,000,000 ticks) and send next frame -> auto-reverts to 230.4k!
        noz.hw.clock = noz.hw.clock.wrapping_add(1_250_000_000);
        let mut ts_after = MsgBuilder::new(cmd::TRANSPARENT_SEND);
        ts_after.push_u8(0);
        ts_after.push_bytes(&[0xF7, 0x81, 0x03, 0x00, 0x0F, 0x12]);
        ts_after.push_u32(5);
        send_host_cmd(&mut noz, &mut nseq, &ts_after);
        assert_eq!(noz.hw.aux_baud, 230_400, "10.0 s silence must auto-revert USART3 to 230.4k!");
        for _ in 0..40 {
            noz.hw.clock = noz.hw.clock.wrapping_add(30_000);
            noz.on_timer_isr();
            noz.poll_background();
        }
        let _ = drain_host_responses(&mut noz);

        // 4. LIS2DW software SPI WHO_AM_I & FIFO streaming on `nozzle_mcu`
        noz.hw.attach_lis2dw(PA4, PA5, PA7, PA6);
        for k in 0..8u8 {
            noz.hw.lis2dw_fifo.push_back([k, 1, 2, 3, 4, 5]);
        }
        let mut cspi = MsgBuilder::new(cmd::CONFIG_SPI);
        cspi.push_u8(1);
        cspi.push_u32(PA4 as u32);
        cspi.push_u8(0);
        send_host_cmd(&mut noz, &mut nseq, &cspi);
        let mut sb = MsgBuilder::new(cmd::SPI_SET_SOFTWARE_BUS);
        sb.push_u8(1);
        sb.push_u32(PA6 as u32);
        sb.push_u32(PA7 as u32);
        sb.push_u32(PA5 as u32);
        sb.push_u32(3); // Mode 3
        sb.push_u32(5_000_000);
        send_host_cmd(&mut noz, &mut nseq, &sb);
        let mut xfer = MsgBuilder::new(cmd::SPI_TRANSFER);
        xfer.push_u8(1);
        xfer.push_bytes(&[0x8F, 0x00]); // WHO_AM_I
        send_host_cmd(&mut noz, &mut nseq, &xfer);
        let resps = drain_host_responses(&mut noz);
        let (_, body) = resps
            .iter()
            .find(|(id, _)| *id == resp::SPI_TRANSFER_RESPONSE)
            .unwrap();
        let mut p = 0;
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 1);
        assert_eq!(vlq_decode_bytes(body, &mut p).unwrap()[1], 0x44);

        // 5. TMC2208 single-wire bit-banged UART on K2 F021 `PC1`
        eng.hw.tmc_pin = Some(PC1);
        let mut ctmc = MsgBuilder::new(cmd::CONFIG_TMCUART);
        ctmc.push_u8(1);
        ctmc.push_u32(PC1 as u32);
        ctmc.push_u8(1);
        ctmc.push_u32(PC1 as u32);
        ctmc.push_u32(1_000);
        send_host_cmd(&mut eng, &mut seq, &ctmc);
        // Feed 10-bit UART frame for 0xA5: start=0, LSB-first data bits, stop=1
        eng.hw.tmc_reply_bits.push_back(false); // start bit
        for bit in 0..8 {
            eng.hw.tmc_reply_bits.push_back(((0xA5u8 >> bit) & 1) != 0);
        }
        eng.hw.tmc_reply_bits.push_back(true); // stop bit
        let mut tsend = MsgBuilder::new(cmd::TMCUART_SEND);
        tsend.push_u8(1);
        tsend.push_bytes(&[0x05, 0x00, 0x00, 0x48]);
        tsend.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &tsend);
        let resps = drain_host_responses(&mut eng);
        let (_, body) = resps
            .iter()
            .find(|(id, _)| *id == resp::TMCUART_RESPONSE)
            .unwrap();
        let mut p = 0;
        assert_eq!(vlq_decode_u8(body, &mut p).unwrap(), 1);
        assert_eq!(vlq_decode_bytes(body, &mut p).unwrap(), &[0xA5]);

        // Suppress unused-import warnings for pins referenced in doc checks
        let _ = (PA0, PB7, PB8, PC6);
    }

    #[test]
    fn digital_out_pwm_max_duration_prtouch_step_counter_and_buttons() {
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(12);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // 1. Software PWM on PC8 (cycle=100_000, max_duration=250_000, default=0)
        let mut cd = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cd.push_u8(0);
        cd.push_u32(PC8 as u32);
        cd.push_u8(0);
        cd.push_u8(0);
        cd.push_u32(250_000);
        send_host_cmd(&mut eng, &mut seq, &cd);

        let mut cyc = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
        cyc.push_u8(0);
        cyc.push_u32(100_000);
        send_host_cmd(&mut eng, &mut seq, &cyc);

        let mut qd = MsgBuilder::new(cmd::QUEUE_DIGITAL_OUT);
        qd.push_u8(0);
        qd.push_u32(1_010_000);
        qd.push_u32(40_000); // 40% duty
        send_host_cmd(&mut eng, &mut seq, &qd);

        eng.hw.clock = 1_010_000;
        eng.on_timer_isr();
        assert!(eng.hw.gpio_read_output(PC8)); // Rising edge
        eng.hw.clock = 1_050_000;
        eng.on_timer_isr();
        assert!(!eng.hw.gpio_read_output(PC8)); // Falling edge after 40_000 ticks

        // 2. PulseCounter on PC6 + Buttons on PA5
        let mut cc = MsgBuilder::new(cmd::CONFIG_COUNTER);
        cc.push_u8(1);
        cc.push_u32(PC6 as u32);
        cc.push_i32(1);
        send_host_cmd(&mut eng, &mut seq, &cc);
        let mut qc = MsgBuilder::new(cmd::QUERY_COUNTER);
        qc.push_u8(1);
        qc.push_u32(1_060_000);
        qc.push_u32(5_000);
        qc.push_u32(20_000);
        send_host_cmd(&mut eng, &mut seq, &qc);

        let mut cb = MsgBuilder::new(cmd::CONFIG_BUTTONS);
        cb.push_u8(2);
        cb.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &cb);
        let mut ba = MsgBuilder::new(cmd::BUTTONS_ADD);
        ba.push_u8(2);
        ba.push_u8(0);
        ba.push_u32(board::PA5 as u32);
        ba.push_i32(1);
        send_host_cmd(&mut eng, &mut seq, &ba);
        let mut bq = MsgBuilder::new(cmd::BUTTONS_QUERY);
        bq.push_u8(2);
        bq.push_u32(1_060_000);
        bq.push_u32(10_000);
        bq.push_u8(2);
        bq.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &bq);

        // 3. prtouch_step capture & immediate freeze on PC7 LOW
        let mut cs = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs.push_u8(3);
        cs.push_u8(PB6);
        cs.push_u8(PB5);
        cs.push_i32(-1);
        cs.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &cs);
        eng.steppers[0].position = -420;

        let mut cps = MsgBuilder::new(cmd::CONFIG_PRTOUCH_STEP);
        cps.push_u8(4);
        cps.push_u32(3);
        cps.push_u32(3);
        cps.push_u32(3);
        cps.push_u32(PC7 as u32);
        send_host_cmd(&mut eng, &mut seq, &cps);
        eng.hw.gpio_in[PC7 as usize] = true;

        let mut sps = MsgBuilder::new(cmd::START_PRTOUCH_STEP);
        sps.push_u8(4);
        sps.push_u32(50_000);
        send_host_cmd(&mut eng, &mut seq, &sps);

        // Toggle PC6 counter & PA5 button, then pull PC7 LOW
        for k in 0..6u32 {
            eng.hw.clock = 1_060_000 + k * 5_000;
            eng.hw.gpio_in[PC6 as usize] = (k & 1) == 1;
            eng.hw.gpio_in[board::PA5 as usize] = k >= 2;
            if k == 4 {
                eng.hw.gpio_in[PC7 as usize] = false;
            }
            eng.on_timer_isr();
            eng.poll_background();
        }
        assert_eq!(eng.prtouch_step.acq_tick, 0, "prtouch_step MUST freeze immediately on PC7 LOW");
        assert_eq!(eng.prtouch_step.latest_z_pos(), -420);
        let resps = drain_host_responses(&mut eng);
        assert!(resps.iter().any(|(id, _)| *id == resp::COUNTER_STATE));
        assert!(resps.iter().any(|(id, _)| *id == resp::BUTTONS_STATE));

        // 4. Advance past max_duration (1_010_000 + 250_000 = 1_260_000) -> heater shutdown!
        eng.hw.clock = 1_270_000;
        eng.on_timer_isr();
        assert!(eng.is_shutdown());
        assert_eq!(
            eng.shutdown_reason(),
            ShutdownReason::DigitalOutExceedMaxDuration as u16
        );
        assert!(!eng.hw.gpio_read_output(PC8));
    }

    #[test]
    fn stepper_two_edge_overrun_clamp_pool_overflow_and_errors() {
        use crate::stepper::MovePool;

        // 1. Direct MovePool capacity / free_count / freelist reuse / overflow / reset
        let mut pool: MovePool<2> = MovePool::default();
        assert_eq!(pool.capacity(), 2);
        assert_eq!(pool.free_count(), 2);
        let h1 = pool.alloc().unwrap();
        let h2 = pool.alloc().unwrap();
        assert_eq!(pool.free_count(), 0);
        assert!(pool.alloc().is_none());
        pool.free(h1);
        assert_eq!(pool.free_count(), 1);
        let h3 = pool.alloc().unwrap();
        assert_eq!(h3, h1);
        pool.free(h2);
        pool.reset();
        assert_eq!(pool.free_count(), 2);

        // 2. 2-edge pulse mode (K2 Plus standard: step_pulse_ticks = 240, invert_step = 1),
        //    accel/decel (`add != 0`), intra-move clamp, move-transition `StepperTooFarInPast`,
        //    and `last_stepper_diag` readback via `DEBUG_READ` in shutdown!
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Stepper 0: 2-edge inverted step (`invert_step=1`, `step_pulse_ticks=240`)
        let mut cfg = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cfg.push_u8(0);
        cfg.push_u8(PB8);
        cfg.push_u8(PB7);
        cfg.push_i32(1);
        cfg.push_u32(240);
        send_host_cmd(&mut eng, &mut seq, &cfg);
        assert!(eng.hw.gpio_read_output(PB8), "invert_step=1 initializes step pin HIGH");

        // Stepper 1: both_edge (`invert_step=-1`, `step_pulse_ticks=0`) for reverse dir + overrun
        let mut cfg1 = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cfg1.push_u8(1);
        cfg1.push_u8(PB10);
        cfg1.push_u8(PB9);
        cfg1.push_i32(-1);
        cfg1.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &cfg1);

        let mut dir = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        dir.push_u8(0);
        dir.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &dir);

        eng.hw.clock = 100_000;
        let mut rst = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
        rst.push_u8(0);
        rst.push_u32(100_000);
        send_host_cmd(&mut eng, &mut seq, &rst);

        // Move 1: 3 steps with add = -100, starting at 105_000; Move 2: 1 step starting 200 ticks later
        let mut q1 = MsgBuilder::new(cmd::QUEUE_STEP);
        q1.push_u8(0);
        q1.push_u32(5_000);
        q1.push_u16(3);
        q1.push_i16(-100);
        send_host_cmd(&mut eng, &mut seq, &q1);

        // Resetting step clock while active -> CantResetTimeWhenStepperActive (test on isolated clone)
        assert_eq!(
            eng.steppers[0].reset_step_clock(200_000),
            Err(ShutdownReason::CantResetTimeWhenStepperActive)
        );
        // Zero count -> InvalidCountParameter
        assert_eq!(
            eng.steppers[0].queue_step(&mut eng.hw, &mut eng.move_pool, 1000, 0, 0),
            Err(ShutdownReason::InvalidCountParameter)
        );

        let mut dir0 = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        dir0.push_u8(0);
        dir0.push_u8(0); // reverse dir for Move 2
        send_host_cmd(&mut eng, &mut seq, &dir0);

        let mut q2 = MsgBuilder::new(cmd::QUEUE_STEP);
        q2.push_u8(0);
        q2.push_u32(1_000);
        q2.push_u16(1);
        q2.push_i16(0);
        send_host_cmd(&mut eng, &mut seq, &q2);

        // Execute 2 steps normally, then jump clock by 5 ms right before Move 1's last unstep edge
        // so Move 1 -> Move 2 transition triggers `StepperTooFarInPast` and populates `last_stepper_diag`!
        for _ in 0..5 {
            eng.hw.clock = eng.steppers[0].waketime;
            eng.on_timer_isr();
        }
        assert_eq!(eng.steppers[0].get_position(), 3);
        assert!(!eng.is_shutdown());
        // Jump clock +5 ms (> 1 ms STEPPER_TOO_FAR_IN_PAST) before final unstep edge of Move 1
        eng.hw.clock = eng.steppers[0].waketime.wrapping_add(600_000);
        eng.on_timer_isr();
        assert!(eng.is_shutdown());
        assert_eq!(eng.shutdown_reason(), ShutdownReason::StepperTooFarInPast as u16);

        // Read all 4 `last_stepper_diag` registers (`0xE000_ED30..3C`) while in shutdown!
        let _ = drain_host_responses(&mut eng);
        let mut diag_vals = [0u32; 4];
        for (i, addr) in [0xE000_ED30u32, 0xE000_ED34, 0xE000_ED38, 0xE000_ED3C]
            .iter()
            .enumerate()
        {
            let mut dr = MsgBuilder::new(cmd::DEBUG_READ);
            dr.push_u8(2);
            dr.push_u32(*addr);
            send_host_cmd(&mut eng, &mut seq, &dr);
            let resps = drain_host_responses(&mut eng);
            let (_, body) = resps.iter().find(|(id, _)| *id == resp::DEBUG_RESULT).unwrap();
            let mut p = 0;
            diag_vals[i] = vlq_decode_u32(body, &mut p).unwrap();
        }
        assert_eq!(diag_vals[0] & 0xFFFF, 0, "diag stepper_idx == 0");
        assert_eq!((diag_vals[0] >> 16) & 0xFFFF, 2, "diag remaining_count == 2 (1-step 2-edge)");
        assert!((diag_vals[3] as i32) < -120_000, "diag diff must be < -1 ms");

        // 3. Test both_edge overrun, reverse direction, pool overflow, and late-move discard after stop_on_trigger
        let mut hw2 = SimHw::new();
        hw2.clock = 50_000;
        let mut st = crate::stepper::Stepper::empty();
        let mut mp: MovePool<2> = MovePool::new();
        st.configure(&mut hw2, PB10, PB9, -1, 0);
        st.set_next_dir(0);
        st.reset_step_clock(50_000).unwrap();
        st.queue_step(&mut hw2, &mut mp, 2_000, 1, 0).unwrap(); // loaded immediately (pool free=2)
        st.queue_step(&mut hw2, &mut mp, 2_000, 1, 0).unwrap(); // queued #1 (free=1)
        st.queue_step(&mut hw2, &mut mp, 2_000, 1, 0).unwrap(); // queued #2 (free=0)
        assert_eq!(
            st.queue_step(&mut hw2, &mut mp, 2_000, 1, 0),
            Err(ShutdownReason::MoveQueueOverflow)
        );
        // Jump clock +5 ms so move 1 -> move 2 transition triggers both_edge StepperTooFarInPast
        hw2.clock = 650_000;
        assert_eq!(st.on_timer(&mut hw2, &mut mp), Err(ShutdownReason::StepperTooFarInPast));
        assert_eq!(st.get_position(), -1);
        // stop_on_trigger sets SF_NEED_RESET -> late queue_step silently discarded
        st.stop_on_trigger(&mut hw2, &mut mp);
        assert_eq!(mp.free_count(), 2);
        assert_eq!(st.queue_step(&mut hw2, &mut mp, 1_000, 5, 0), Ok(()));
        assert_eq!(st.remaining_count(), 0);
    }

    #[test]
    fn prtouch_streaming_adc_mode_apax_and_read_slices() {
        use crate::prtouch::{filter_closest, filter_closest_prev, Cs1237, PrtouchPres, CS1237_NOT_READY};

        // Helper edge cases
        assert_eq!(filter_closest(&[]), 0);
        assert_eq!(filter_closest(&[42]), 42);
        let mut short_buf = [7i32];
        filter_closest_prev(&mut short_buf);
        assert_eq!(short_buf[0], 7);

        // CS1237 DRDY high -> None / NOT_READY
        let mut hw_nr = SimHw::new();
        hw_nr.gpio_in[PB14 as usize] = true;
        assert_eq!(Cs1237::rw_config(&mut hw_nr, PB13, PB14, true, 0x3C), None);
        assert_eq!(Cs1237::read_sample(&mut hw_nr, PB13, PB14), CS1237_NOT_READY);

        // 1. PrtouchPres raw streaming mode (`min_hold == max_hold`) + read_slice + Apax on nozzle_mcu
        let mut hw = SimHw::new();
        let mut cs = VirtualCs1237::new(PB13, PB14);
        for k in 0..40 {
            cs.samples.push_back(100_000 + k * 250);
        }
        hw.cs1237 = Some(cs);
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(hw, BoardProfile::NozzleGd32f303xb);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(6);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Config extruder stepper (oid=2) for prtouch_apax
        let mut cs_e = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs_e.push_u8(2);
        cs_e.push_u8(PB5);
        cs_e.push_u8(PB4);
        cs_e.push_i32(0);
        cs_e.push_u32(240);
        send_host_cmd(&mut eng, &mut seq, &cs_e);
        eng.steppers[0].count = 10;
        eng.steppers[0].interval = 12_345;
        eng.hw.gpio_write(PB4, true);

        let mut cp = MsgBuilder::new(cmd::CONFIG_PRTOUCH_PRES);
        cp.push_u8(0);
        cp.push_u8(0);
        cp.push_u32(PA15 as u32);
        cp.push_u32(PB13 as u32);
        cp.push_u32(PB14 as u32);
        send_host_cmd(&mut eng, &mut seq, &cp);

        // Invalid channel idx (>= 2) returns err=1
        assert_eq!(eng.prtouch_pres.config(&mut eng.hw, 0, 5, PA15, PB13, PB14), 1);

        // Start raw streaming (`min_hold == max_hold == 0`)
        let mut sp = MsgBuilder::new(cmd::START_PRTOUCH_PRES);
        sp.push_u8(0);
        sp.push_u8(0x3C);
        sp.push_u32(93_750);
        sp.push_u8(0);
        sp.push_u8(0);
        sp.push_u32(0);
        sp.push_i32(0);
        sp.push_i32(0);
        sp.push_i32(0);
        sp.push_u32(64);
        send_host_cmd(&mut eng, &mut seq, &sp);

        let mut got_stream = false;
        for _ in 0..30 {
            eng.hw.clock = eng.hw.clock.wrapping_add(93_750);
            eng.poll_background();
            for (id, _) in drain_host_responses(&mut eng) {
                if id == resp::RESAULT_PRTOUCH_PRES {
                    got_stream = true;
                }
            }
        }
        assert!(got_stream, "raw streaming mode must emit RESAULT_PRTOUCH_PRES packets");

        let mut stp = MsgBuilder::new(cmd::STOP_PRTOUCH_PRES);
        stp.push_u8(0);
        stp.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &stp);
        // Simulate realistic >100 us idle gap while CS1237 is powered down before apax wakes it.
        eng.hw.clock = eng.hw.clock.wrapping_add(15_000);

        // Read slices (is_src=true and is_src=false, plus out-of-bounds ch)
        for is_src in [0u8, 1u8] {
            let mut rp = MsgBuilder::new(cmd::READ_PRTOUCH_PRES);
            rp.push_u8(0);
            rp.push_u8(is_src);
            rp.push_u8(0);
            rp.push_u8(0);
            rp.push_u8(64);
            send_host_cmd(&mut eng, &mut seq, &rp);
        }
        let (sent_oob, _, _, _, _) = eng.prtouch_pres.read_slice(false, 9, 0, 8);
        assert_eq!(sent_oob, 0);

        // Config + start + poll + stop `prtouch_apax`
        let mut ca = MsgBuilder::new(cmd::CONFIG_PRTOUCH_APAX);
        ca.push_u8(1);
        ca.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &ca);
        let mut sa = MsgBuilder::new(cmd::START_PRTOUCH_APAX);
        sa.push_u8(1);
        sa.push_u8(0x3C);
        sa.push_u32(50_000);
        send_host_cmd(&mut eng, &mut seq, &sa);
        let mut got_apax = false;
        for _ in 0..25 {
            eng.hw.clock = eng.hw.clock.wrapping_add(50_000);
            eng.poll_background();
            for (id, _) in drain_host_responses(&mut eng) {
                if id == resp::RESAULT_PRTOUCH_APAX {
                    got_apax = true;
                }
            }
        }
        assert!(got_apax, "prtouch_apax must emit RESAULT_PRTOUCH_APAX packets");
        let mut sta = MsgBuilder::new(cmd::STOP_PRTOUCH_APAX);
        sta.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &sta);
        assert!(!eng.prtouch_apax.is_active());

        // 2. On-die ADC mode (`clk_pin == sdo_pin`) trigger check
        let mut pres_adc: PrtouchPres = PrtouchPres::default();
        let mut hw_adc = SimHw::new();
        hw_adc.adc_val[PA0 as usize] = 500;
        assert_eq!(pres_adc.config(&mut hw_adc, 0, 0, PA15, PA0, PA0), 0);
        pres_adc.start(&mut hw_adc, 0, 10_000, 0, 0, 0, 3, 2500, 0, 64);
        // Pace skip when dt < acq_tick
        assert!(pres_adc.poll(&mut hw_adc).is_none());
        for k in 0..70 {
            hw_adc.clock = hw_adc.clock.wrapping_add(10_000);
            hw_adc.adc_val[PA0 as usize] = if k < 64 { 500 } else { 3000 };
            let _ = pres_adc.poll(&mut hw_adc);
            if pres_adc.tri_chxs != 0 {
                break;
            }
        }
        assert_eq!(pres_adc.tri_chxs, 1, "on-die ADC mode must trigger when last min_hold >= max_hold");
        assert!(!hw_adc.gpio_read_output(PA15));

        // 3. PrtouchStep read_slice, cont_prtouch_step, and stop_prtouch_step via engine commands
        let mut main_eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        main_eng.boot_init();
        let _ = drain_host_responses(&mut main_eng);
        let mut mseq = 0u8;
        let mut ma = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        ma.push_u8(6);
        send_host_cmd(&mut main_eng, &mut mseq, &ma);
        let mut cs_z = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs_z.push_u8(0);
        cs_z.push_u8(PB6);
        cs_z.push_u8(PB5);
        cs_z.push_i32(-1);
        cs_z.push_u32(0);
        send_host_cmd(&mut main_eng, &mut mseq, &cs_z);
        main_eng.steppers[0].count = 77;
        let mut cps = MsgBuilder::new(cmd::CONFIG_PRTOUCH_STEP);
        cps.push_u8(1);
        cps.push_u32(0);
        cps.push_u32(0);
        cps.push_u32(0);
        cps.push_u32(PC7 as u32);
        send_host_cmd(&mut main_eng, &mut mseq, &cps);
        let mut rs = MsgBuilder::new(cmd::READ_PRTOUCH_STEP);
        rs.push_u8(1);
        rs.push_u8(0);
        rs.push_u8(64);
        send_host_cmd(&mut main_eng, &mut mseq, &rs);
        let mut cont = MsgBuilder::new(cmd::CONT_PRTOUCH_STEP);
        cont.push_u8(1);
        send_host_cmd(&mut main_eng, &mut mseq, &cont);
        let mut stps = MsgBuilder::new(cmd::STOP_PRTOUCH_STEP);
        stps.push_u8(1);
        send_host_cmd(&mut main_eng, &mut mseq, &stps);
        let mresps = drain_host_responses(&mut main_eng);
        assert!(mresps.iter().any(|(id, _)| *id == resp::RESAULT_PRTOUCH_STEP));
        assert!(mresps.iter().any(|(id, _)| *id == resp::RESAULT_PRTOUCH_STEP_CNT));
        assert!(mresps.iter().any(|(id, _)| *id == resp::ACK_PRTOUCH));
    }

    #[test]
    fn spi_all_modes_lis2dw_fifo_endstop_trsync_timeout_and_digital_out_paths() {
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::NozzleGd32f303xb);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(10);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // 1. Software SPI across all 4 modes (0..3) + active-low/high CS + spi_send + spi_transfer
        for mode in 0u8..4 {
            let oid = mode;
            let mut cs = MsgBuilder::new(cmd::CONFIG_SPI);
            cs.push_u8(oid);
            cs.push_u32(PA4 as u32);
            cs.push_u8(mode & 1);
            send_host_cmd(&mut eng, &mut seq, &cs);
            let mut sb = MsgBuilder::new(cmd::SPI_SET_SOFTWARE_BUS);
            sb.push_u8(oid);
            sb.push_u32(PA6 as u32);
            sb.push_u32(PA7 as u32);
            sb.push_u32(PA5 as u32);
            sb.push_u8(mode);
            sb.push_u32(1_000_000);
            send_host_cmd(&mut eng, &mut seq, &sb);
            eng.hw.gpio_in[PA6 as usize] = true;
            let mut st = MsgBuilder::new(cmd::SPI_TRANSFER);
            st.push_u8(oid);
            st.push_bytes(&[0x8F, 0x00]);
            send_host_cmd(&mut eng, &mut seq, &st);
            let mut ss = MsgBuilder::new(cmd::SPI_SEND);
            ss.push_u8(oid);
            ss.push_bytes(&[0x20, 0x94]);
            send_host_cmd(&mut eng, &mut seq, &ss);
        }
        let spi_resps = drain_host_responses(&mut eng);
        assert_eq!(
            spi_resps.iter().filter(|(id, _)| *id == resp::SPI_TRANSFER_RESPONSE).count(),
            4
        );

        // 2. LIS2DW FIFO polling + status query (oid=4 bound to SPI oid=3)
        let mut cl = MsgBuilder::new(cmd::CONFIG_LIS2DW);
        cl.push_u8(4);
        cl.push_u8(3);
        send_host_cmd(&mut eng, &mut seq, &cl);
        let mut ql = MsgBuilder::new(cmd::QUERY_LIS2DW);
        ql.push_u8(4);
        ql.push_u32(eng.hw.clock.wrapping_add(10_000));
        ql.push_u32(20_000);
        send_host_cmd(&mut eng, &mut seq, &ql);
        eng.hw.gpio_in[PA6 as usize] = true; // FIFO_SAMPLES reads 0xFF -> masked to 0x1F (31 samples)
        for _ in 0..4 {
            eng.hw.clock = eng.hw.clock.wrapping_add(20_000);
            eng.on_timer_isr();
            eng.poll_background();
        }
        let mut qls = MsgBuilder::new(cmd::QUERY_LIS2DW_STATUS);
        qls.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &qls);
        // Stop LIS2DW (rest_ticks = 0)
        let mut ql0 = MsgBuilder::new(cmd::QUERY_LIS2DW);
        ql0.push_u8(4);
        ql0.push_u32(0);
        ql0.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &ql0);
        let lis_resps = drain_host_responses(&mut eng);
        assert!(lis_resps.iter().any(|(id, _)| *id == resp::LIS2DW_DATA));
        assert!(lis_resps.iter().any(|(id, _)| *id == resp::LIS2DW_STATUS));

        // 3. Endstop query_state + trsync timeout expiry + explicit trsync_trigger
        let mut ct = MsgBuilder::new(cmd::CONFIG_TRSYNC);
        ct.push_u8(5);
        send_host_cmd(&mut eng, &mut seq, &ct);
        let mut ce = MsgBuilder::new(cmd::CONFIG_ENDSTOP);
        ce.push_u8(6);
        ce.push_u8(board::PA11);
        ce.push_i32(1);
        send_host_cmd(&mut eng, &mut seq, &ce);
        let mut eq = MsgBuilder::new(cmd::ENDSTOP_QUERY_STATE);
        eq.push_u8(6);
        send_host_cmd(&mut eng, &mut seq, &eq);

        let mut ts = MsgBuilder::new(cmd::TRSYNC_START);
        ts.push_u8(5);
        ts.push_u32(eng.hw.clock.wrapping_add(5_000));
        ts.push_u32(10_000);
        ts.push_u8(4); // expire_reason = 4
        send_host_cmd(&mut eng, &mut seq, &ts);
        let mut tt = MsgBuilder::new(cmd::TRSYNC_SET_TIMEOUT);
        tt.push_u8(5);
        tt.push_u32(eng.hw.clock.wrapping_add(15_000));
        send_host_cmd(&mut eng, &mut seq, &tt);
        // Advance past report_waketime and expire_waketime!
        for _ in 0..3 {
            eng.hw.clock = eng.hw.clock.wrapping_add(8_000);
            eng.on_timer_isr();
            eng.poll_background();
        }
        let mut ttrig = MsgBuilder::new(cmd::TRSYNC_TRIGGER);
        ttrig.push_u8(5);
        ttrig.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &ttrig);
        let tr_resps = drain_host_responses(&mut eng);
        assert!(tr_resps.iter().any(|(id, _)| *id == resp::ENDSTOP_STATE));
        assert!(tr_resps.iter().any(|(id, _)| *id == resp::TRSYNC_STATE));

        // 4. DigitalOut update_immediate, set_digital_out, pure high/low PWM & max_duration 0-wrap guard
        let mut cd = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cd.push_u8(7);
        cd.push_u32(PB1 as u32);
        cd.push_u8(0);
        cd.push_u8(0);
        cd.push_u32(100_000);
        send_host_cmd(&mut eng, &mut seq, &cd);
        let mut ud = MsgBuilder::new(cmd::UPDATE_DIGITAL_OUT);
        ud.push_u8(7);
        ud.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &ud);
        assert!(eng.hw.gpio_read_output(PB1));
        let mut sdo = MsgBuilder::new(cmd::SET_DIGITAL_OUT);
        sdo.push_u32(PB3 as u32);
        sdo.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &sdo);
        assert!(eng.hw.gpio_read_output(PB3));

        // Queue update whose clock + max_duration wraps to exact 0 -> nudged to 1!
        let wrap_clk = 0u32.wrapping_sub(100_000);
        eng.hw.clock = wrap_clk;
        let mut qd = MsgBuilder::new(cmd::QUEUE_DIGITAL_OUT);
        qd.push_u8(7);
        qd.push_u32(wrap_clk);
        qd.push_u32(1);
        send_host_cmd(&mut eng, &mut seq, &qd);
        eng.on_timer_isr();
        assert_eq!(eng.digital_outs[0].end_time, 1, "end_time wrapping to 0 must nudge to 1");

        // Buttons ACK path
        let mut cb = MsgBuilder::new(cmd::CONFIG_BUTTONS);
        cb.push_u8(8);
        cb.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &cb);
        let mut ba = MsgBuilder::new(cmd::BUTTONS_ADD);
        ba.push_u8(8);
        ba.push_u8(0);
        ba.push_u32(board::PB9 as u32);
        ba.push_i32(1);
        send_host_cmd(&mut eng, &mut seq, &ba);
        let mut back = MsgBuilder::new(cmd::BUTTONS_ACK);
        back.push_u8(8);
        back.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &back);
    }

    #[test]
    fn z_align_aborts_finetuning_fancheck_transparent_and_tmcuart_edges() {
        use crate::extras::{FanCheck, TmcUart, TransparentBridge, ZAlign, ZAlignReport, FANCHECK_SAMPLES, TMCUART_MAX_DATA};

        // 1. ZAlign error paths: too many steppers, zero params, disable (enable=0), skew abort, stuck-endstop abort, force_stop, and finetuning!
        let mut hw = SimHw::new();
        let mut za = ZAlign::default();
        za.config(0);
        assert_eq!(
            za.add_axis(&mut hw, 4, PB6, PB5, 1, PA15, 1),
            Err(ShutdownReason::ZAlignTooManySteppers)
        );
        za.add_axis(&mut hw, 0, PB6, PB5, 1, PA15, 1).unwrap();
        za.add_axis(&mut hw, 1, board::PB15, PA1, 1, PA8, 1).unwrap();
        assert_eq!(
            za.query_z_align(&mut hw, 1, 0, 100, 5, 1, 10),
            Err(ShutdownReason::QueryZAlignInvalid)
        );
        assert!(matches!(
            za.query_z_align(&mut hw, 0, 100, 100, 5, 1, 10),
            Ok(Some(ZAlignReport::Align { flag: 0, .. }))
        ));

        // Skew abort: Z0 triggered immediately (PA15=false), Z1 stays untriggered (PA8=true) > safeDist=3
        hw.gpio_in[PA15 as usize] = false;
        hw.gpio_in[PA8 as usize] = true;
        za.query_z_align(&mut hw, 1, 1_000, 2_000, 3, 1, 3).unwrap();
        let mut skew_flag = 0;
        for _ in 0..10 {
            hw.clock = hw.clock.wrapping_add(1_000);
            za.on_timer();
            if let Some(ZAlignReport::Align { flag, .. }) = za.poll(&mut hw) {
                if flag != 0 {
                    skew_flag = flag;
                    break;
                }
            }
        }
        assert_eq!(skew_flag, 2, "excessive Z skew > safeDist must abort with flag=2");

        // Stuck-endstop abort during rise: both stay triggered (false) after risingDist=3
        hw.gpio_in[PA15 as usize] = false;
        hw.gpio_in[PA8 as usize] = false;
        za.query_z_align(&mut hw, 1, 1_000, 2_000, 3, 1, 10).unwrap();
        let mut stuck_flag = 0;
        for _ in 0..15 {
            hw.clock = hw.clock.wrapping_add(2_000);
            za.on_timer();
            if let Some(ZAlignReport::Align { flag, .. }) = za.poll(&mut hw) {
                if flag != 0 {
                    stuck_flag = flag;
                    break;
                }
            }
        }
        assert_eq!(stuck_flag, 2, "stuck endstop after risingDist must abort with flag=2");

        // Force stop mid-align
        hw.gpio_in[PA15 as usize] = true;
        hw.gpio_in[PA8 as usize] = true;
        za.query_z_align(&mut hw, 1, 1_000, 2_000, 3, 1, 10).unwrap();
        za.force_stop(&mut hw);
        assert!(!za.timer_active);

        // Finetuning: invalid args, enable=0, already-triggered (flag=1), normal trigger (flag=1), maxDist abort (flag=2)
        assert_eq!(za.query_finetuning(&mut hw, 1, 0, 10, 1), Err(ShutdownReason::QueryFinetuningInvalid));
        assert!(matches!(
            za.query_finetuning(&mut hw, 0, 1_000, 10, 1),
            Ok(ZAlignReport::Finetuning { flag: 0, steps: 0, .. })
        ));
        hw.gpio_in[PA15 as usize] = false;
        assert!(matches!(
            za.query_finetuning(&mut hw, 1, 1_000, 10, 1),
            Ok(ZAlignReport::Finetuning { flag: 1, steps: 0, .. })
        ));
        // Normal finetuning trigger after 3 steps
        hw.gpio_in[PA15 as usize] = true;
        hw.gpio_in[PA8 as usize] = true;
        assert!(matches!(
            za.query_finetuning(&mut hw, 1, 1_000, 10, 2),
            Ok(ZAlignReport::Finetuning { flag: 0, .. })
        ));
        let mut ft_ok = None;
        for step in 0..10 {
            if step == 3 {
                hw.gpio_in[PA15 as usize] = false;
            }
            hw.clock = hw.clock.wrapping_add(1_000);
            za.on_timer();
            if let Some(ZAlignReport::Finetuning { flag, steps, .. }) = za.poll(&mut hw) {
                if flag != 0 {
                    ft_ok = Some((flag, steps));
                    break;
                }
            }
        }
        assert_eq!(ft_ok, Some((1, 3)));
        // maxDist abort (flag=2)
        hw.gpio_in[PA15 as usize] = true;
        za.query_finetuning(&mut hw, 1, 1_000, 3, 2).unwrap();
        let mut ft_abort = 0;
        for _ in 0..8 {
            hw.clock = hw.clock.wrapping_add(1_000);
            za.on_timer();
            if let Some(ZAlignReport::Finetuning { flag, .. }) = za.poll(&mut hw) {
                if flag != 0 {
                    ft_abort = flag;
                    break;
                }
            }
        }
        assert_eq!(ft_abort, 2);

        // 2. FanCheck full 120-sample live poll + duty-cycle / glitch rejection + invalid args
        let mut fc = FanCheck::default();
        assert_eq!(
            fc.config(&mut hw, 0, 6, [(0, 0); 5]),
            Err(ShutdownReason::FancheckTooManyFans)
        );
        fc.config(&mut hw, 0, 1, [(PC6, 1), (0, 0), (0, 0), (0, 0), (0, 0)])
            .unwrap();
        assert_eq!(fc.query(&mut hw, 0), Err(ShutdownReason::Args1Invalid));
        assert_eq!(fc.query(&mut hw, 0x20), Err(ShutdownReason::Args1Invalid));
        fc.query(&mut hw, 0x01).unwrap();
        let mut fan_res = None;
        for i in 0..FANCHECK_SAMPLES {
            hw.gpio_in[PC6 as usize] = (i / 6) % 2 == 0;
            fc.on_timer();
            if let Some(rep) = fc.poll(&mut hw) {
                fan_res = Some(rep);
            }
        }
        assert_eq!(fan_res, Some((0, [8000, 0, 0, 0, 0])));
        // Glitch duty-cycle (< 25% high) returns 0 RPM
        let mut glitch = [0u8; FANCHECK_SAMPLES];
        for i in (10..110).step_by(20) {
            glitch[i] = 1;
        }
        assert_eq!(FanCheck::compute_rpm(&glitch), 0);

        // 3. TransparentBridge refused on MainGd32f303xe, >60B error, empty flush + timeout empty reply
        let mut tb = TransparentBridge::default();
        assert_eq!(
            tb.config(&mut hw, BoardProfile::MainGd32f303xe, 0),
            Err(ShutdownReason::InvalidCommand)
        );
        tb.config(&mut hw, BoardProfile::NozzleGd32f303xb, 0).unwrap();
        assert_eq!(tb.start_send(&mut hw, &[0u8; 61], 10), Err(ShutdownReason::DataIsTooLong));
        tb.start_send(&mut hw, &[], 5).unwrap();
        hw.clock = hw.clock.wrapping_add(1_000_000);
        tb.on_timer(&mut hw);
        assert_eq!(tb.take_reply(), Some((0, &[][..])));

        // 4. TmcUart separate TX/RX pins + oversized transfer error + RX timeout
        let mut tmc = TmcUart::empty();
        tmc.configure(&mut hw, PA1, 1, PA0, 1000);
        let mut rx = [0u8; TMCUART_MAX_DATA];
        assert_eq!(
            tmc.transfer(&mut hw, &[0u8; 17], 0, &mut rx),
            Err(ShutdownReason::TmcUartDataTooLarge)
        );
        hw.gpio_in[PA1 as usize] = true; // idle high -> start-bit timeout returns 0 bytes cleanly
        assert_eq!(tmc.transfer(&mut hw, &[0x05, 0x00], 4, &mut rx), Ok(0));
    }

    #[test]
    fn engine_lifecycle_shutdown_clear_stats_vlq_zip_board_and_hal() {
        use crate::proto::{check_frame, vlq_encode_i32, FrameCheck};
        use crate::zip::DeltaZipEncoder;

        // 1. BoardProfile ADC channels & valid GPIO bounds across both profiles
        assert_eq!(BoardProfile::MainGd32f303xe.adc_channel(PA0), Some(0));
        assert_eq!(BoardProfile::MainGd32f303xe.adc_channel(PC4), Some(14));
        assert_eq!(BoardProfile::MainGd32f303xe.adc_channel(PC5), Some(15));
        assert_eq!(BoardProfile::MainGd32f303xe.adc_channel(PIN_ADC_TEMPERATURE), Some(16));
        assert_eq!(BoardProfile::MainGd32f303xe.adc_channel(PB10), None);
        assert!(BoardProfile::MainGd32f303xe.is_valid_gpio(pin(3, 1)));
        assert!(!BoardProfile::NozzleGd32f303xb.is_valid_gpio(pin(3, 1)));

        // 2. VLQ 1..5-byte extremes + FrameCheck garbage discard & bad CRC & need_sync
        let mut vbuf = [0u8; 16];
        for &val in &[0i32, -1, 127, -4096, 1_000_000, i32::MIN, i32::MAX] {
            let mut wp = 0;
            assert!(vlq_encode_i32(&mut vbuf, &mut wp, val));
            let mut rp = 0;
            assert_eq!(vlq_decode_i32(&vbuf[..wp], &mut rp), Some(val));
            assert_eq!(rp, wp);
        }
        assert!(vlq_decode_i32(&[], &mut 0).is_none());
        let mut need_sync = true;
        assert_eq!(check_frame(&mut need_sync, &[0xAA, 0xBB, 0x7E]), FrameCheck::NeedMore);
        assert_eq!(
            check_frame(&mut need_sync, &[0xAA, 0xBB, 0x7E, 0x05, 0x10]),
            FrameCheck::Discard(3)
        );
        assert!(!need_sync);
        // Leading sync byte, bad length, bad dest, bad sync trailer, bad CRC
        assert_eq!(check_frame(&mut need_sync, &[0x7E, 0x05, 0x10, 0, 0]), FrameCheck::Discard(1));
        assert_eq!(check_frame(&mut need_sync, &[0x01, 0x10, 0, 0, 0x7E]), FrameCheck::Discard(1));
        assert!(need_sync);
        need_sync = false;
        assert_eq!(check_frame(&mut need_sync, &[0x05, 0xF0, 0, 0, 0x7E]), FrameCheck::Discard(1));
        need_sync = false;
        assert_eq!(check_frame(&mut need_sync, &[0x05, 0x10, 0, 0, 0x00]), FrameCheck::Discard(1));
        need_sync = false;
        assert_eq!(check_frame(&mut need_sync, &[0x05, 0x10, 0xFF, 0xFF, 0x7E]), FrameCheck::Discard(1));
        assert_eq!(check_frame(&mut need_sync, &[0xAA, 0xBB, 0xCC, 0xDD, 0xEE]), FrameCheck::Discard(5));

        // 3. DeltaZip 1/2/3/4-byte delta widths, empty finalize, small-buf None, & capacity overflow
        let mut zenc = DeltaZipEncoder::default();
        let mut empty_buf = [0u8; 4];
        assert_eq!(zenc.encoded_len(), 0);
        assert_eq!(zenc.finalize(&mut empty_buf), Some(&[][..]));
        let vals = [0i32, 10, -50, 5_000, -500_000, 100_000_000, -100_000_000];
        for &v in &vals {
            assert!(zenc.push(v).is_some());
        }
        assert_eq!(zenc.count(), vals.len());
        let mut tiny = [0u8; 2];
        assert!(zenc.finalize(&mut tiny).is_none());
        let mut zbuf = [0u8; 64];
        let encoded = zenc.finalize(&mut zbuf).unwrap();
        assert_eq!(encoded[0] as usize, vals.len());
        // Fill payload until push returns None (4-byte deltas hit 64B payload cap)
        while zenc.push(zenc.count() as i32 * 50_000_000).is_some() {}
        assert!(zenc.push(0).is_none());
        zenc.reset();
        assert_eq!(zenc.count(), 0);

        // 4. Engine new_zeroed + boot_init_board + CLEAR_SHUTDOWN + GET_UPTIME rollover + STATS + error paths
        let mut eng: McuEngine<SimHw, 3072> = McuEngine::new_zeroed(SimHw::new());
        eng.boot_init_board(BoardProfile::MainGd32f303xe);
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        // DEBUG_NOP, DEBUG_PING, DEBUG_WRITE, GET_CLOCK, GET_UPTIME across 32-bit rollover
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::DEBUG_NOP));
        let mut ping = MsgBuilder::new(cmd::DEBUG_PING);
        ping.push_bytes(b"k2ok");
        send_host_cmd(&mut eng, &mut seq, &ping);
        let mut dw = MsgBuilder::new(cmd::DEBUG_WRITE);
        dw.push_u8(2);
        dw.push_u32(0);
        dw.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &dw);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::GET_CLOCK));
        eng.hw.clock = 0xFFFF_F000;
        eng.poll_background();
        eng.hw.clock = 0x0000_1000; // 32-bit wrap -> uptime_high increments to 1!
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::GET_UPTIME));
        // Advance > 6 s to trigger periodic 5 s STATS frame!
        eng.hw.clock = eng.hw.clock.wrapping_add(board::CLOCK_FREQ_HZ * 6);
        eng.poll_background();
        let resps = drain_host_responses(&mut eng);
        assert!(resps.iter().any(|(id, _)| *id == resp::PONG));
        assert!(resps.iter().any(|(id, _)| *id == resp::CLOCK));
        assert!(resps.iter().any(|(id, _)| *id == resp::UPTIME));
        assert!(resps.iter().any(|(id, _)| *id == resp::STATS));

        // Out-of-sequence frame emits ACK without advancing receive_seq
        let mut wrong_seq = (seq + 3) & 0x0F;
        send_host_cmd(&mut eng, &mut wrong_seq, &MsgBuilder::new(cmd::DEBUG_NOP));
        assert!(!eng.is_shutdown());

        // EMERGENCY_STOP -> shutdown -> non-shutdown cmd replies IS_SHUTDOWN -> CLEAR_SHUTDOWN recovers!
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::EMERGENCY_STOP));
        assert!(eng.is_shutdown());
        let _ = drain_host_responses(&mut eng);
        let mut blocked = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        blocked.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &blocked);
        let sr = drain_host_responses(&mut eng);
        assert!(sr.iter().any(|(id, _)| *id == resp::IS_SHUTDOWN));

        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));
        assert!(!eng.is_shutdown());

        // Clearing when NOT shutdown -> ShutdownClearedWhenNotShutdown
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));
        assert_eq!(eng.shutdown_reason(), ShutdownReason::ShutdownClearedWhenNotShutdown as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // FINALIZE_CONFIG + AlreadyFinalized
        let mut fc1 = MsgBuilder::new(cmd::FINALIZE_CONFIG);
        fc1.push_u32(0x1234_5678);
        send_host_cmd(&mut eng, &mut seq, &fc1);
        send_host_cmd(&mut eng, &mut seq, &fc1);
        assert_eq!(eng.shutdown_reason(), ShutdownReason::AlreadyFinalized as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // Thermocouple error stub & invalid command ID
        let mut cth = MsgBuilder::new(cmd::CONFIG_THERMOCOUPLE);
        cth.push_u8(0);
        cth.push_u8(0);
        cth.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &cth);
        assert_eq!(eng.shutdown_reason(), ShutdownReason::InvalidThermocoupleType as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // QUERY_GPIO_STATUS on invalid pin returns 0 without shutting down
        let mut qg = MsgBuilder::new(cmd::QUERY_GPIO_STATUS);
        qg.push_u8(0);
        qg.push_u8(250);
        send_host_cmd(&mut eng, &mut seq, &qg);
        assert!(!eng.is_shutdown());
    }

    /// Minimal HAL that relies on default `McuHardware::{delay_ticks, wait_until, debug_read_diag}`
    /// by advancing an interior atomic clock on each `clock_ticks()` read.
    struct DefaultHalStub(std::sync::atomic::AtomicU32);
    impl McuHardware for DefaultHalStub {
        fn clock_ticks(&self) -> u32 {
            self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
        }
        fn set_next_timer(&mut self, _: u32) {}
        fn disable_irqs(&mut self) -> u32 { 0 }
        fn restore_irqs(&mut self, _: u32) {}
        fn watchdog_feed(&mut self) {}
        fn system_reset(&mut self) -> ! { panic!("reset") }
        fn gpio_config_output(&mut self, _: u8, _: bool) {}
        fn gpio_config_input(&mut self, _: u8, _: i8) {}
        fn gpio_write(&mut self, _: u8, _: bool) {}
        fn gpio_toggle(&mut self, _: u8) {}
        fn gpio_read_input(&self, _: u8) -> bool { false }
        fn gpio_read_output(&self, _: u8) -> bool { false }
        fn adc_setup(&mut self, _: u8) -> bool { true }
        fn adc_start_sample(&mut self, _: u8) -> bool { true }
        fn adc_poll_sample(&mut self) -> Option<u16> { Some(0) }
        fn serial_tx_push(&mut self, _: &[u8]) -> bool { true }
        fn serial_rx_pop(&mut self) -> Option<u8> { None }
        fn aux_uart_enable(&mut self, _: u32) {}
        fn aux_uart_tx_ready(&self) -> bool { true }
        fn aux_uart_tx_complete(&self) -> bool { true }
        fn aux_uart_write_byte(&mut self, _: u8) {}
        fn aux_uart_read_byte(&mut self) -> Option<u8> { None }
    }

    #[test]
    fn engine_wire_handlers_error_paths_pwm_cycles_and_hal_defaults() {
        use crate::periph::{DigitalOut, SpiDev};
        use crate::stepper::{MovePool, Stepper};
        use std::sync::atomic::AtomicU32;

        // 1. Default McuHardware trait implementations (hal.rs -> 100%)
        let mut stub = DefaultHalStub(AtomicU32::new(100));
        stub.delay_ticks(5);
        assert!(stub.clock_ticks() >= 105);
        let target = stub.clock_ticks().wrapping_add(20);
        stub.wait_until(target);
        assert!(stub.clock_ticks() >= target);
        assert_eq!(stub.debug_read_diag(0xE000_ED28), 0);

        // 2. Stepper 2-edge reverse direction, clean finish, mild clamp (< 0 but >= -1ms), inactive noop
        let mut shw = SimHw::new();
        shw.clock = 10_000;
        let mut st = Stepper::empty();
        let mut pool: MovePool<4> = MovePool::new();
        assert_eq!(st.on_timer(&mut shw, &mut pool), Ok(())); // inactive noop
        st.configure(&mut shw, PB8, PB7, 0, 240);
        st.set_next_dir(0); // reverse
        st.reset_step_clock(10_000).unwrap();
        st.queue_step(&mut shw, &mut pool, 5_000, 2, 0).unwrap();
        st.queue_step(&mut shw, &mut pool, 500, 1, 0).unwrap();
        // Step 1 active edge (reverse -> position -1)
        shw.clock = 15_000;
        st.on_timer(&mut shw, &mut pool).unwrap();
        assert_eq!(st.get_position(), -1);
        // Step 1 unstep edge slightly late so next step clamps to min_next (intra-move diff < 0)
        shw.clock = 21_000;
        st.on_timer(&mut shw, &mut pool).unwrap();
        // Step 2 active edge (position -2)
        shw.clock = st.waketime;
        st.on_timer(&mut shw, &mut pool).unwrap();
        assert_eq!(st.get_position(), -2);
        // Step 2 unstep edge slightly late (< 1 ms) so move-transition clamps instead of faulting!
        shw.clock = st.waketime.wrapping_add(2_000);
        st.on_timer(&mut shw, &mut pool).unwrap();
        // Move 2 active & unstep -> clean load_next == false finish
        shw.clock = st.waketime;
        st.on_timer(&mut shw, &mut pool).unwrap();
        shw.clock = st.waketime;
        st.on_timer(&mut shw, &mut pool).unwrap();
        assert!(!st.timer_active);
        assert_eq!(st.get_position(), -3);

        // 3. DigitalOut multi-cycle PWM (high->low->high), default_value=true, queued update, pure low/high
        let mut dhw = SimHw::new();
        dhw.clock = 1000;
        let mut dout = DigitalOut::empty();
        dout.configure(&mut dhw, PC8, true, true, 500_000);
        dout.set_pwm_cycle(&mut dhw, 1_000).unwrap();
        dout.queue_update(&mut dhw, 2_000, 400).unwrap();
        dout.queue_update(&mut dhw, 5_000, 1_000).unwrap(); // back to default high
        dhw.clock = 2_000;
        dout.on_timer(&mut dhw).unwrap(); // enters PWM high
        dhw.clock = 2_400;
        dout.on_timer(&mut dhw).unwrap(); // PWM low
        assert!(!dhw.gpio_read_output(PC8));
        dhw.clock = 3_000;
        dout.on_timer(&mut dhw).unwrap(); // PWM high again!
        assert!(dhw.gpio_read_output(PC8));
        dhw.clock = 5_000;
        dout.on_timer(&mut dhw).unwrap(); // back to pure default high, end_time cleared
        assert_eq!(dout.end_time, 0);
        assert!(!dout.timer_active);

        // SpiDev invalid mode & no-CS transfer
        let mut spi = SpiDev::empty();
        spi.config_without_cs();
        assert_eq!(
            spi.set_software_bus(&mut dhw, PA6, PA7, PA5, 4, 1_000_000),
            Err(ShutdownReason::InvalidSpiConfig)
        );
        spi.set_software_bus(&mut dhw, PA6, PA7, PA5, 0, 1_000_000).unwrap();
        let mut sb = [0xA5u8];
        spi.transfer(&mut dhw, &mut sb, true);

        // 4. Engine wire handlers for ZAlign finetuning/force_stop, FanCheck, SPI_WITHOUT_CS,
        //    SPI_SHUTDOWN, RESET, and error shutdowns!
        let mut eng: McuEngine<SimHw, 3072> =
            McuEngine::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(12);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Duplicate ALLOCATE_OIDS -> OidsAlreadyAllocated -> recover
        send_host_cmd(&mut eng, &mut seq, &alloc);
        assert_eq!(eng.shutdown_reason(), ShutdownReason::OidsAlreadyAllocated as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // Too many OIDs -> AllocChunksFailed -> recover
        let mut big = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        big.push_u8(200);
        send_host_cmd(&mut eng, &mut seq, &big);
        assert_eq!(eng.shutdown_reason(), ShutdownReason::AllocChunksFailed as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // Re-allocate cleanly for wire command tests
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // CONFIG_SPI_WITHOUT_CS + CONFIG_SPI_SHUTDOWN
        let mut csw = MsgBuilder::new(cmd::CONFIG_SPI_WITHOUT_CS);
        csw.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &csw);
        let mut css = MsgBuilder::new(cmd::CONFIG_SPI_SHUTDOWN);
        css.push_u8(1);
        css.push_u8(0);
        css.push_bytes(&[0x00]);
        send_host_cmd(&mut eng, &mut seq, &css);

        // Z_ALIGN wire: config + add + enable=0 (immediate reply) + force_stop + query_finetuning
        let mut cza = MsgBuilder::new(cmd::CONFIG_Z_ALIGN);
        cza.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &cza);
        let mut zadd = MsgBuilder::new(cmd::CONFIG_Z_ALIGN_ADD);
        zadd.push_u8(2);
        zadd.push_u8(0);
        zadd.push_u8(PB6);
        zadd.push_u8(PB5);
        zadd.push_u8(1);
        zadd.push_u8(PA15);
        zadd.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &zadd);
        let mut qza = MsgBuilder::new(cmd::QUERY_Z_ALIGN);
        qza.push_u8(2);
        qza.push_u8(0); // disable -> immediate Z_ALIGN_STATUS
        qza.push_u32(1_000);
        qza.push_u32(2_000);
        qza.push_u32(5);
        qza.push_u8(1);
        qza.push_u32(10);
        send_host_cmd(&mut eng, &mut seq, &qza);
        let mut zfs = MsgBuilder::new(cmd::Z_ALIGN_FORCE_STOP);
        zfs.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &zfs);
        eng.hw.gpio_in[PA15 as usize] = false; // triggered -> immediate FINETUNING_STATUS
        let mut qft = MsgBuilder::new(cmd::QUERY_FINETUNING);
        qft.push_u8(2);
        qft.push_u8(1);
        qft.push_u32(1_000);
        qft.push_u32(10);
        qft.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &qft);

        // CONFIG_FANCHECK + QUERY_FANCHECK via wire protocol
        let mut cfc = MsgBuilder::new(cmd::CONFIG_FANCHECK);
        cfc.push_u8(3);
        cfc.push_u8(1);
        cfc.push_u8(PC6);
        cfc.push_u8(1);
        for _ in 0..4 {
            cfc.push_u8(0);
            cfc.push_u8(0);
        }
        send_host_cmd(&mut eng, &mut seq, &cfc);
        let mut qfc = MsgBuilder::new(cmd::QUERY_FANCHECK);
        qfc.push_u8(3);
        qfc.push_u8(0x01);
        send_host_cmd(&mut eng, &mut seq, &qfc);
        for i in 0..FANCHECK_SAMPLES {
            eng.hw.gpio_in[PC6 as usize] = (i / 6) % 2 == 0;
            eng.hw.clock = eng.hw.clock.wrapping_add(120_000);
            eng.on_timer_isr();
            eng.poll_background();
        }
        let resps = drain_host_responses(&mut eng);
        assert!(resps.iter().any(|(id, _)| *id == resp::Z_ALIGN_STATUS));
        assert!(resps.iter().any(|(id, _)| *id == resp::FINETUNING_STATUS));
        assert!(resps.iter().any(|(id, _)| *id == resp::FAN_STATUS));

        // SPI_SET_BUS unsupported hardware SPI -> InvalidSpiConfig
        let mut ssb = MsgBuilder::new(cmd::SPI_SET_BUS);
        ssb.push_u8(0);
        ssb.push_u32(0);
        ssb.push_u32(0);
        ssb.push_u32(1_000_000);
        send_host_cmd(&mut eng, &mut seq, &ssb);
        assert_eq!(eng.shutdown_reason(), ShutdownReason::InvalidSpiConfig as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // Unknown command ID -> InvalidCommand
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(126));
        assert_eq!(eng.shutdown_reason(), ShutdownReason::InvalidCommand as u16);
        send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));

        // Invalid pin guards on CONFIG_DIGITAL_OUT, CONFIG_STEPPER, CONFIG_ENDSTOP, CONFIG_ANALOG_IN,
        // CONFIG_SPI, CONFIG_COUNTER, CONFIG_TMCUART
        let bad_cmds: &[(MsgBuilder, ShutdownReason)] = &[
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
                    m.push_u8(0); m.push_u32(250); m.push_u8(0); m.push_u8(0); m.push_u32(0);
                    m
                },
                ShutdownReason::NotAnOutputPin,
            ),
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_STEPPER);
                    m.push_u8(0); m.push_u8(250); m.push_u8(PB5); m.push_i32(0); m.push_u32(0);
                    m
                },
                ShutdownReason::NotAnOutputPin,
            ),
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_ENDSTOP);
                    m.push_u8(0); m.push_u8(250); m.push_i32(1);
                    m
                },
                ShutdownReason::NotAnInputPin,
            ),
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_ANALOG_IN);
                    m.push_u8(0); m.push_u32(PB10 as u32);
                    m
                },
                ShutdownReason::NotAValidAdcPin,
            ),
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_SPI);
                    m.push_u8(0); m.push_u32(250); m.push_u8(0);
                    m
                },
                ShutdownReason::NotAnOutputPin,
            ),
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_COUNTER);
                    m.push_u8(0); m.push_u32(250); m.push_i32(1);
                    m
                },
                ShutdownReason::NotAnInputPin,
            ),
            (
                {
                    let mut m = MsgBuilder::new(cmd::CONFIG_TMCUART);
                    m.push_u8(0); m.push_u32(250); m.push_u8(1); m.push_u32(PC1 as u32); m.push_u32(1000);
                    m
                },
                ShutdownReason::NotAnInputPin,
            ),
        ];
        for (bad_cmd, expected_reason) in bad_cmds {
            let mut a = MsgBuilder::new(cmd::ALLOCATE_OIDS);
            a.push_u8(4);
            send_host_cmd(&mut eng, &mut seq, &a);
            send_host_cmd(&mut eng, &mut seq, bad_cmd);
            assert_eq!(eng.shutdown_reason(), *expected_reason as u16);
            send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::CLEAR_SHUTDOWN));
        }

        // RESET command triggers hardware system_reset() (panics in SimHw)!
        let reset_panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            send_host_cmd(&mut eng, &mut seq, &MsgBuilder::new(cmd::RESET));
        }))
        .is_err();
        assert!(reset_panicked, "cmd::RESET must invoke hw.system_reset()");
    }

    #[test]
    fn optimized_unstep_500ns_single_isr_and_dir_ordering() {
        let mut eng: McuEngine<SimHw, 256, MainBoardSpec> = McuEngine::new_zeroed(SimHw::new());
        eng.boot_init_board(BoardProfile::MainGd32f303xe);
        let _ = drain_host_responses(&mut eng);
        let mut seq = 0u8;

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Configure stepper oid=0 with `invert_step = 0` (active-HIGH) and `step_pulse_ticks = 60` (500 ns)!
        let mut cs = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs.push_u8(0);
        cs.push_u8(PB8);
        cs.push_u8(PB7);
        cs.push_i32(0);
        cs.push_u32(60);
        send_host_cmd(&mut eng, &mut seq, &cs);

        let mut rsc = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
        rsc.push_u8(0);
        rsc.push_u32(1_010_000);
        send_host_cmd(&mut eng, &mut seq, &rsc);

        // Move 1: 3 forward steps, then Move 2: 2 reverse steps!
        let mut sd = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        sd.push_u8(0);
        sd.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &sd);
        let mut q1 = MsgBuilder::new(cmd::QUEUE_STEP);
        q1.push_u8(0);
        q1.push_u32(2_000);
        q1.push_u16(3);
        q1.push_i16(0);
        send_host_cmd(&mut eng, &mut seq, &q1);

        let mut sd2 = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        sd2.push_u8(0);
        sd2.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &sd2);
        let mut q2 = MsgBuilder::new(cmd::QUEUE_STEP);
        q2.push_u8(0);
        q2.push_u32(2_000);
        q2.push_u16(2);
        q2.push_i16(0);
        send_host_cmd(&mut eng, &mut seq, &q2);

        eng.hw.gpio_write_log.clear();
        let mut isr_calls = 0u32;
        for _ in 0..10 {
            if !eng.steppers[0].timer_active {
                break;
            }
            eng.hw.clock = eng.steppers[0].waketime;
            eng.on_timer_isr();
            isr_calls += 1;
        }
        assert_eq!(isr_calls, 5, "5 steps with 500 ns SF_OPT_UNSTEP must take EXACTLY 5 timer ISRs!");
        assert_eq!(eng.steppers[0].get_position(), 1, "3 forward - 2 reverse == +1");

        // Verify every STEP pulse width >= 60 ticks AND STEP falls BEFORE DIR changes on step 3->4!
        let mut pulse_start: Option<u32> = None;
        let mut pulses = 0u32;
        for &(clk, pin, high) in &eng.hw.gpio_write_log {
            if pin == PB8 {
                if high {
                    assert!(pulse_start.is_none());
                    pulse_start = Some(clk);
                } else {
                    let t0 = pulse_start.take().expect("STEP falling edge must follow rising edge");
                    assert!(clk.wrapping_sub(t0) >= 60, "pulse width must be >= 60 ticks");
                    pulses += 1;
                }
            } else if pin == PB7 {
                assert!(
                    pulse_start.is_none(),
                    "DIR pin PB7 must NEVER change while STEP pin PB8 is asserted!"
                );
            }
        }
        assert_eq!(pulses, 5);
    }

    #[test]
    fn board_spec_specialization_no_jitter_timer_and_hw_offload_paths() {
        // 1. MainBoardSpec rejects nozzle-only peripherals & preserves armed timer across GET_CLOCK.
        let mut main_eng: McuEngine<SimHw, 256, MainBoardSpec> = McuEngine::new_zeroed(SimHw::new());
        main_eng.boot_init_board(BoardProfile::MainGd32f303xe);
        let _ = drain_host_responses(&mut main_eng);
        let mut seq = 0u8;

        // Non-timer command (GET_CLOCK) must NOT spuriously reprogram the hardware timer!
        let calls_before = main_eng.hw.set_timer_calls;
        send_host_cmd(&mut main_eng, &mut seq, &MsgBuilder::new(cmd::GET_CLOCK));
        assert_eq!(
            main_eng.hw.set_timer_calls, calls_before,
            "GET_CLOCK must not reprogram armed hardware timer"
        );

        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut main_eng, &mut seq, &alloc);
        let mut ct = MsgBuilder::new(cmd::CONFIG_TRANSPARENT);
        ct.push_u8(0);
        send_host_cmd(&mut main_eng, &mut seq, &ct);
        assert_eq!(
            main_eng.shutdown_reason(),
            ShutdownReason::InvalidCommand as u16,
            "MainBoardSpec must reject CONFIG_TRANSPARENT at compile-time dispatch"
        );

        // 2. NozzleBoardSpec hardware SPI0 promotion & EXTI counter acceleration + rejects ZAlign.
        let mut hw = SimHw::new();
        hw.enable_hw_accel = true;
        let mut noz_eng: McuEngine<SimHw, 256, NozzleBoardSpec> = McuEngine::new_zeroed(hw);
        noz_eng.boot_init_board(BoardProfile::NozzleGd32f303xb);
        let _ = drain_host_responses(&mut noz_eng);
        let mut nseq = 0u8;

        let mut nalloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        nalloc.push_u8(4);
        send_host_cmd(&mut noz_eng, &mut nseq, &nalloc);

        // SPI on PA5/PA6/PA7 auto-promotes to hardware SPI0!
        let mut cspi = MsgBuilder::new(cmd::CONFIG_SPI);
        cspi.push_u8(0);
        cspi.push_u8(PA4);
        cspi.push_u8(0);
        send_host_cmd(&mut noz_eng, &mut nseq, &cspi);
        let mut ssw = MsgBuilder::new(cmd::SPI_SET_SOFTWARE_BUS);
        ssw.push_u8(0);
        ssw.push_u8(PA6);
        ssw.push_u8(PA7);
        ssw.push_u8(PA5);
        ssw.push_u8(3);
        ssw.push_u32(5_000_000);
        send_host_cmd(&mut noz_eng, &mut nseq, &ssw);
        let mut xfer = MsgBuilder::new(cmd::SPI_TRANSFER);
        xfer.push_u8(0);
        xfer.push_bytes(&[0x8F, 0x00]);
        send_host_cmd(&mut noz_eng, &mut nseq, &xfer);
        assert_eq!(noz_eng.hw.hw_spi_transfers, 1);
        let resps = drain_host_responses(&mut noz_eng);
        assert!(resps.iter().any(|(id, body)| {
            if *id != resp::SPI_TRANSFER_RESPONSE {
                return false;
            }
            let mut p = 0;
            let _oid = vlq_decode_u8(body, &mut p).unwrap();
            vlq_decode_bytes(body, &mut p).unwrap() == [0xFF, 0x44]
        }));

        // PulseCounter on PC13 attaches to hardware EXTI and wakes only on sample_ticks!
        let mut cpc = MsgBuilder::new(cmd::CONFIG_COUNTER);
        cpc.push_u8(1);
        cpc.push_u8(board::PC13);
        cpc.push_u8(1);
        send_host_cmd(&mut noz_eng, &mut nseq, &cpc);
        noz_eng.hw.hw_exti_counts[0] = (42, 1_050_000);
        let mut qc = MsgBuilder::new(cmd::QUERY_COUNTER);
        qc.push_u8(1);
        qc.push_u32(1_010_000);
        qc.push_u32(180_000);
        qc.push_u32(1_200_000);
        send_host_cmd(&mut noz_eng, &mut nseq, &qc);
        assert!(noz_eng.counters[0].hw_exti);
        assert_eq!(
            noz_eng.counters[0].waketime,
            1_010_000 + 1_200_000,
            "EXTI counter must arm directly at clock + sample_ticks instead of polling every poll_ticks"
        );
        noz_eng.hw.clock = 1_010_000 + 1_200_000;
        noz_eng.on_timer_isr();
        assert_eq!(noz_eng.counters[0].waketime, 1_010_000 + 2_400_000);
        noz_eng.poll_background();
        let resps = drain_host_responses(&mut noz_eng);
        assert!(resps.iter().any(|(id, body)| {
            if *id != resp::COUNTER_STATE {
                return false;
            }
            let mut p = 0;
            let _oid = vlq_decode_u8(body, &mut p).unwrap();
            let next_clk = vlq_decode_u32(body, &mut p).unwrap();
            let cnt = vlq_decode_u32(body, &mut p).unwrap();
            let count_clk = vlq_decode_u32(body, &mut p).unwrap();
            next_clk == 1_010_000 + 1_200_000 + 180_000 && cnt == 42 && count_clk == 1_050_000
        }));

        // NozzleBoardSpec rejects CONFIG_Z_ALIGN!
        let mut cz = MsgBuilder::new(cmd::CONFIG_Z_ALIGN);
        cz.push_u8(2);
        send_host_cmd(&mut noz_eng, &mut nseq, &cz);
        assert_eq!(noz_eng.shutdown_reason(), ShutdownReason::InvalidCommand as u16);
    }

    #[test]
    fn auto_baud_negotiation_and_hw_pwm_digital_out_promotion() {
        let mut hw = SimHw::new();
        hw.enable_hw_accel = true;
        let mut eng: McuEngine<SimHw, 4096, MainBoardSpec> =
            McuEngine::new_const(hw, BoardProfile::MainGd32f303xe);
        eng.boot_init();
        let _ = drain_host_responses(&mut eng);

        // Before first valid frame, advancing >= 250 ms cycles baud (`625k <-> 230.4k`).
        eng.hw.clock = eng.hw.clock.wrapping_add(30_000_000);
        eng.poll_background();
        assert_eq!(eng.hw.baud_cycles, 1);

        // Once a valid frame arrives, baud locks and stops cycling!
        let mut seq = 0u8;
        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);
        eng.hw.clock = eng.hw.clock.wrapping_add(60_000_000);
        eng.poll_background();
        assert_eq!(eng.hw.baud_cycles, 1, "valid CRC frame must lock baud");

        // Fan pin (max_duration=0) auto-promotes to hardware PWM with zero periodic timer wakeups;
        // heater pin (max_duration>0) stays software PWM.
        let mut cfan = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cfan.push_u8(0);
        cfan.push_u32(PA0 as u32);
        cfan.push_u8(0);
        cfan.push_u8(0);
        cfan.push_u32(0);
        send_host_cmd(&mut eng, &mut seq, &cfan);
        let mut cyc = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
        cyc.push_u8(0);
        cyc.push_u32(1_200_000);
        send_host_cmd(&mut eng, &mut seq, &cyc);
        assert!(eng.digital_outs[0].hw_pwm && eng.hw.hw_pwm_attached[PA0 as usize]);

        let t0 = eng.hw.clock.wrapping_add(50_000);
        let mut qf = MsgBuilder::new(cmd::QUEUE_DIGITAL_OUT);
        qf.push_u8(0);
        qf.push_u32(t0);
        qf.push_u32(600_000); // 50% duty
        send_host_cmd(&mut eng, &mut seq, &qf);
        eng.hw.clock = t0;
        eng.on_timer_isr();
        assert_eq!(eng.hw.hw_pwm_duties[PA0 as usize], (600_000, 1_200_000));
        assert!(
            !eng.digital_outs[0].timer_active,
            "hardware PWM must not arm periodic software toggle timers"
        );

        // Heater with max_duration > 0 MUST NOT attach to hardware PWM.
        let mut cheater = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cheater.push_u8(1);
        cheater.push_u32(PC8 as u32);
        cheater.push_u8(0);
        cheater.push_u8(0);
        cheater.push_u32(600_000_000);
        send_host_cmd(&mut eng, &mut seq, &cheater);
        let mut cych = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
        cych.push_u8(1);
        cych.push_u32(12_000_000);
        send_host_cmd(&mut eng, &mut seq, &cych);
        assert!(!eng.digital_outs[1].hw_pwm);

        // Shutdown detaches hardware PWM cleanly and returns PA0 to default_value.
        eng.trigger_shutdown(ShutdownReason::CommandRequest);
        assert!(!eng.digital_outs[0].hw_pwm);
        assert!(!eng.hw.hw_pwm_attached[PA0 as usize]);
    }

    #[test]
    fn cs1237_power_down_and_usart3_on_demand_clock_gating() {
        let mut eng = McuEngine::<SimHw, 64, NozzleBoardSpec>::new_const(
            SimHw::new(),
            BoardProfile::NozzleGd32f303xb,
        );
        let mut seq = 0u8;
        let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        alloc.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &alloc);

        // Configure prtouch_pres -> CS1237 SCLK (PB13) must park HIGH (< 1 uA power-down).
        let mut cp = MsgBuilder::new(cmd::CONFIG_PRTOUCH_PRES);
        cp.push_u8(0);
        cp.push_u8(0);
        cp.push_u32(PA15 as u32);
        cp.push_u32(PB13 as u32);
        cp.push_u32(PB14 as u32);
        send_host_cmd(&mut eng, &mut seq, &cp);
        assert!(
            eng.hw.gpio_read_output(PB13),
            "CS1237 SCLK (PB13) must park HIGH on config for < 1 uA power-down"
        );

        // Start prtouch_pres -> SCLK pulls LOW to wake CS1237.
        let mut sp = MsgBuilder::new(cmd::START_PRTOUCH_PRES);
        sp.push_u8(0);
        sp.push_u8(0x3C);
        sp.push_u32(150_000);
        sp.push_u8(0);
        sp.push_u8(0);
        sp.push_u32(0);
        sp.push_i32(100);
        sp.push_i32(500);
        sp.push_i32(50);
        sp.push_u32(64);
        send_host_cmd(&mut eng, &mut seq, &sp);
        assert!(
            !eng.hw.gpio_read_output(PB13),
            "CS1237 SCLK (PB13) must pull LOW on start to wake ADC"
        );

        // Stop prtouch_pres -> SCLK returns HIGH to re-enter power-down.
        let mut stop = MsgBuilder::new(cmd::STOP_PRTOUCH_PRES);
        stop.push_u8(0);
        stop.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &stop);
        assert!(
            eng.hw.gpio_read_output(PB13),
            "CS1237 SCLK (PB13) must return HIGH on stop for < 1 uA power-down"
        );

        // Configure transparent bridge -> USART3 gated OFF immediately on idle,
        // enabled on send, and gated OFF again once reply frame completes.
        let mut ct = MsgBuilder::new(cmd::CONFIG_TRANSPARENT);
        ct.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &ct);
        assert_eq!(eng.hw.aux_active_log.last(), Some(&false));

        let mut ts = MsgBuilder::new(cmd::TRANSPARENT_SEND);
        ts.push_u8(1);
        ts.push_bytes(&[0xF7, 0x81, 0x02, 0x00, 0xAA]);
        ts.push_u32(20);
        send_host_cmd(&mut eng, &mut seq, &ts);
        assert_eq!(eng.hw.aux_active_log.last(), Some(&true));

        // Pump TX + inject 5-byte 0xF7 reply (`LEN=2` -> 5 bytes total) -> USART3 gates OFF.
        eng.hw.aux_rx.extend([0xF7, 0x81, 0x02, 0x01, 0x55]);
        for _ in 0..32 {
            eng.hw.clock = eng.hw.clock.wrapping_add(3_000);
            eng.on_timer_isr();
            eng.poll_background();
        }
        assert_eq!(
            eng.hw.aux_active_log.last(),
            Some(&false),
            "USART3 must gate OFF once transparent reply finishes"
        );

        // PRTouch APAX wakes CS1237 on start and re-parks on stop when pres is inactive.
        let mut ca = MsgBuilder::new(cmd::CONFIG_PRTOUCH_APAX);
        ca.push_u8(2);
        ca.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &ca);
        let mut sa = MsgBuilder::new(cmd::START_PRTOUCH_APAX);
        sa.push_u8(2);
        sa.push_u8(0x3C);
        sa.push_u32(50_000);
        send_host_cmd(&mut eng, &mut seq, &sa);
        assert!(!eng.hw.gpio_read_output(PB13), "APAX start must wake CS1237");
        let mut sta = MsgBuilder::new(cmd::STOP_PRTOUCH_APAX);
        sta.push_u8(2);
        send_host_cmd(&mut eng, &mut seq, &sta);
        assert!(eng.hw.gpio_read_output(PB13), "APAX stop must park CS1237");

        // Hardware SPI0 activates before CS asserts and gates off after CS deasserts.
        eng.hw.enable_hw_accel = true;
        let mut cspi = MsgBuilder::new(cmd::CONFIG_SPI);
        cspi.push_u8(3);
        cspi.push_u8(PA4);
        cspi.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &cspi);
        let mut sbus = MsgBuilder::new(cmd::SPI_SET_BUS);
        sbus.push_u8(3);
        sbus.push_u32(0);
        sbus.push_u32(3);
        sbus.push_u32(5_000_000);
        send_host_cmd(&mut eng, &mut seq, &sbus);
        let mut tx = MsgBuilder::new(cmd::SPI_TRANSFER);
        tx.push_u8(3);
        tx.push_bytes(&[0x8F, 0x00]);
        send_host_cmd(&mut eng, &mut seq, &tx);
        assert_eq!(eng.hw.hw_spi_active_log, vec![true, false]);
    }

    #[test]
    fn test_mcu_thermal_guard_normal_heating_emi_spike_step_jump_and_runaway_cutoff() {
        // 1. Normal hotend heating ramp (PB8 @ 100% PWM, PA0 NTC dropping smoothly) +
        //    single-sample EMI glitch -> ZERO false shutdowns across >35 s DWT wraparound!
        let mut eng =
            McuEngine::<SimHw, 64>::new_const(SimHw::new(), BoardProfile::NozzleGd32f303xb);
        let mut seq = 0u8;
        let mut ao = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        ao.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &ao);

        // oid 0: hotend heater PB8 (`max_duration = 5.0 s`, `cycle = 0.1 s`)
        let mut cd = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cd.push_u8(0);
        cd.push_u32(PB8 as u32);
        cd.push_u8(0);
        cd.push_u8(0);
        cd.push_u32(CLOCK_FREQ_HZ * 5);
        send_host_cmd(&mut eng, &mut seq, &cd);
        let mut sp = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
        sp.push_u8(0);
        sp.push_u32(CLOCK_FREQ_HZ / 10);
        send_host_cmd(&mut eng, &mut seq, &sp);

        // oid 1: hotend thermistor PA0 (`sample_count = 8`, `rest = 0.3 s`, wide bounds so
        // only `McuThermalGuard` catches step-jumps and sustained runaway!)
        let mut ca = MsgBuilder::new(cmd::CONFIG_ANALOG_IN);
        ca.push_u8(1);
        ca.push_u32(PA0 as u32);
        send_host_cmd(&mut eng, &mut seq, &ca);
        let mut qa = MsgBuilder::new(cmd::QUERY_ANALOG_IN);
        qa.push_u8(1);
        qa.push_u32(100_000);
        qa.push_u32(120_000);
        qa.push_u8(8);
        qa.push_u32(CLOCK_FREQ_HZ * 3 / 10);
        qa.push_u16(10);
        qa.push_u16(32_700);
        qa.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &qa);

        let mut fc = MsgBuilder::new(cmd::FINALIZE_CONFIG);
        fc.push_u32(0x1234_5678);
        send_host_cmd(&mut eng, &mut seq, &fc);

        // Drive PB8 at 100% PWM, refreshing `queue_digital_out` every 1 s so `max_duration` stays happy.
        let mut cur_adc: u16 = 3800;
        eng.hw.adc_val[PA0 as usize] = cur_adc;
        let step_300ms = |eng: &mut McuEngine<SimHw, 64>, seq: &mut u8, adc: u16, duty_on: bool| {
            eng.hw.adc_val[PA0 as usize] = adc;
            let t = eng.hw.clock;
            let mut qd = MsgBuilder::new(cmd::QUEUE_DIGITAL_OUT);
            qd.push_u8(0);
            qd.push_u32(t.wrapping_add(10_000));
            qd.push_u32(if duty_on { CLOCK_FREQ_HZ / 10 } else { 0 });
            send_host_cmd(eng, seq, &qd);
            for _ in 0..30 {
                eng.hw.clock = eng.hw.clock.wrapping_add(CLOCK_FREQ_HZ / 100);
                eng.on_timer_isr();
                eng.poll_background();
            }
        };

        // Heat smoothly for 36 seconds (120 * 0.3 s, crossing 32-bit DWT wraparound!) with a single EMI spike.
        for i in 0..120 {
            cur_adc = cur_adc.saturating_sub(30).max(340);
            let sample = if i == 25 { 3900 } else { cur_adc }; // single EMI glitch > 600 LSB
            step_300ms(&mut eng, &mut seq, sample, true);
            assert!(
                !eng.is_shutdown(),
                "normal heating / single EMI glitch must NOT trigger shutdown at step {i}"
            );
        }

        // 1b. Hot steady-state regime: holding 250 C (ADC = 340 <= cold_threshold 1500) at 100%
        //     duty for 60 s under high-flow extrusion load must NEVER false-trip!
        for _ in 0..200 {
            step_300ms(&mut eng, &mut seq, 340, true);
            assert!(
                !eng.is_shutdown(),
                "steady-state 250 C hotend at 100% duty under flow load must NEVER false-trip"
            );
        }

        // 1c. Hot-regime detached thermistor: once hot (ADC = 340 ~ 250 C), temperature rapidly
        //     falling (ADC rising +160 LSB to 500) while blasting 100% duty MUST trip within ~15 s!
        let mut hot_fall_tripped = false;
        for _ in 0..60 {
            step_300ms(&mut eng, &mut seq, 500, true);
            if eng.is_shutdown() {
                hot_fall_tripped = true;
                break;
            }
        }
        assert!(
            hot_fall_tripped,
            "detached hotend thermistor cooling while blasting 100% duty MUST trip cutoff"
        );
        assert_eq!(eng.shutdown_reason(), ShutdownReason::AdcOutOfRange as u16);
        assert!(!eng.hw.gpio_read_output(PB8), "hot-fall cutoff MUST drive PB8 LOW");

        // 1d. Mainboard 110 C ABS bed (ADC = 2052 <= 3300) holding 100% duty for 180 s +
        //     55 C chamber PTC (PC12/PC5, ADC = 3520) holding 100% watermark for 180 s -> ZERO false trips!
        let mut meng =
            McuEngine::<SimHw, 64>::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        let mut mseq = 0u8;
        let mut mao = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        mao.push_u8(6);
        send_host_cmd(&mut meng, &mut mseq, &mao);
        for (oid, hpin, tpin) in [(0u8, PC8, PC4), (2u8, PC12, PC5)] {
            let mut mcd = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
            mcd.push_u8(oid);
            mcd.push_u32(hpin as u32);
            mcd.push_u8(0);
            mcd.push_u8(0);
            mcd.push_u32(CLOCK_FREQ_HZ * 5);
            send_host_cmd(&mut meng, &mut mseq, &mcd);
            let mut msp = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
            msp.push_u8(oid);
            msp.push_u32(CLOCK_FREQ_HZ / 10);
            send_host_cmd(&mut meng, &mut mseq, &msp);
            let mut mca = MsgBuilder::new(cmd::CONFIG_ANALOG_IN);
            mca.push_u8(oid + 1);
            mca.push_u32(tpin as u32);
            send_host_cmd(&mut meng, &mut mseq, &mca);
            let mut mqa = MsgBuilder::new(cmd::QUERY_ANALOG_IN);
            mqa.push_u8(oid + 1);
            mqa.push_u32(1_100_000 + (oid as u32) * 9_000_000);
            mqa.push_u32(120_000);
            mqa.push_u8(4);
            mqa.push_u32(CLOCK_FREQ_HZ * 3 / 10);
            mqa.push_u16(10);
            mqa.push_u16(32_700);
            mqa.push_u8(4);
            send_host_cmd(&mut meng, &mut mseq, &mqa);
        }
        send_host_cmd(&mut meng, &mut mseq, &fc);
        meng.hw.adc_val[PC4 as usize] = 2052; // 110 C ABS bed
        meng.hw.adc_val[PC5 as usize] = 3520; // 55 C chamber PTC
        for _ in 0..600 {
            let t = meng.hw.clock;
            for oid in [0u8, 2u8] {
                let mut mqd = MsgBuilder::new(cmd::QUEUE_DIGITAL_OUT);
                mqd.push_u8(oid);
                mqd.push_u32(t.wrapping_add(10_000));
                mqd.push_u32(CLOCK_FREQ_HZ / 10);
                send_host_cmd(&mut meng, &mut mseq, &mqd);
            }
            for _ in 0..30 {
                meng.hw.clock = meng.hw.clock.wrapping_add(CLOCK_FREQ_HZ / 100);
                meng.on_timer_isr();
                meng.poll_background();
            }
            assert!(
                !meng.is_shutdown(),
                "steady-state 110 C ABS bed & 55 C chamber PTC at 100% duty must NEVER false-trip (reason={})",
                meng.shutdown_reason()
            );
        }

        // 2. Cold-regime sustained 100% heater duty with frozen NTC thermistor (ADC = 2200 > 1500) ->
        //    must trip independent on-MCU runaway cutoff at 25 s and cut PB8 LOW!
        let mut eng_cold =
            McuEngine::<SimHw, 64>::new_const(SimHw::new(), BoardProfile::NozzleGd32f303xb);
        let mut seq_cold = 0u8;
        send_host_cmd(&mut eng_cold, &mut seq_cold, &ao);
        send_host_cmd(&mut eng_cold, &mut seq_cold, &cd);
        send_host_cmd(&mut eng_cold, &mut seq_cold, &sp);
        send_host_cmd(&mut eng_cold, &mut seq_cold, &ca);
        send_host_cmd(&mut eng_cold, &mut seq_cold, &qa);
        send_host_cmd(&mut eng_cold, &mut seq_cold, &fc);
        let frozen = 2200u16;
        let mut tripped = false;
        for _ in 0..95 {
            step_300ms(&mut eng_cold, &mut seq_cold, frozen, true);
            if eng_cold.is_shutdown() {
                tripped = true;
                break;
            }
        }
        assert!(tripped, "cold-regime sustained 100% duty with frozen thermistor MUST trip runaway cutoff");
        assert_eq!(eng_cold.shutdown_reason(), ShutdownReason::AdcOutOfRange as u16);
        assert!(!eng_cold.hw.gpio_read_output(PB8), "runaway cutoff MUST drive PB8 LOW");

        // 3. Two consecutive >600 LSB thermistor step-discontinuity samples -> instant cutoff!
        let mut eng2 =
            McuEngine::<SimHw, 64>::new_const(SimHw::new(), BoardProfile::NozzleGd32f303xb);
        let mut seq2 = 0u8;
        send_host_cmd(&mut eng2, &mut seq2, &ao);
        send_host_cmd(&mut eng2, &mut seq2, &cd);
        send_host_cmd(&mut eng2, &mut seq2, &sp);
        send_host_cmd(&mut eng2, &mut seq2, &ca);
        send_host_cmd(&mut eng2, &mut seq2, &qa);
        send_host_cmd(&mut eng2, &mut seq2, &fc);
        step_300ms(&mut eng2, &mut seq2, 2000, true);
        assert!(!eng2.is_shutdown());
        step_300ms(&mut eng2, &mut seq2, 3000, true); // 1st jump (+1000 LSB): filtered
        assert!(!eng2.is_shutdown());
        step_300ms(&mut eng2, &mut seq2, 3000, true); // 2nd consecutive jump: cutoff!
        assert!(eng2.is_shutdown());
        assert_eq!(eng2.shutdown_reason(), ShutdownReason::AdcOutOfRange as u16);
        assert!(!eng2.hw.gpio_read_output(PB8));

        // 4. Unmonitored active heater (PB8 ON with max_duration > 0, no PA0 AnalogIn) -> cutoff in ~3.5 s!
        let mut eng3 =
            McuEngine::<SimHw, 64>::new_const(SimHw::new(), BoardProfile::NozzleGd32f303xb);
        let mut seq3 = 0u8;
        send_host_cmd(&mut eng3, &mut seq3, &ao);
        send_host_cmd(&mut eng3, &mut seq3, &cd);
        send_host_cmd(&mut eng3, &mut seq3, &sp);
        send_host_cmd(&mut eng3, &mut seq3, &fc);
        for _ in 0..16 {
            step_300ms(&mut eng3, &mut seq3, 2000, true);
            if eng3.is_shutdown() {
                break;
            }
        }
        assert!(eng3.is_shutdown(), "unmonitored active heater MUST trip cutoff");
        assert_eq!(eng3.shutdown_reason(), ShutdownReason::AdcOutOfRange as u16);
        assert!(!eng3.hw.gpio_read_output(PB8));
    }

    #[test]
    fn test_buttons_group_hw_exti_zero_polling_idle_and_retransmit_rearm() {
        let mut eng = McuEngine::<SimHw, 64>::new_const(SimHw::new(), BoardProfile::MainGd32f303xe);
        eng.hw.enable_hw_accel = true;
        let mut seq = 0u8;

        let mut ao = MsgBuilder::new(cmd::ALLOCATE_OIDS);
        ao.push_u8(4);
        send_host_cmd(&mut eng, &mut seq, &ao);

        let mut cb = MsgBuilder::new(cmd::CONFIG_BUTTONS);
        cb.push_u8(0);
        cb.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &cb);

        // Attach PA5 (EXTI5) with pull_up = -1 (pull-down)
        let mut ba = MsgBuilder::new(cmd::BUTTONS_ADD);
        ba.push_u8(0);
        ba.push_u8(0);
        ba.push_u32(PA5 as u32);
        ba.push_i32(-1);
        send_host_cmd(&mut eng, &mut seq, &ba);

        let mut bq = MsgBuilder::new(cmd::BUTTONS_QUERY);
        bq.push_u8(0);
        bq.push_u32(eng.hw.clock.wrapping_add(100_000));
        bq.push_u32(240_000); // 2 ms rest_ticks
        bq.push_u8(50);
        bq.push_u8(0);
        send_host_cmd(&mut eng, &mut seq, &bq);

        let mut fc = MsgBuilder::new(cmd::FINALIZE_CONFIG);
        fc.push_u32(0xCAFE_BABE);
        send_host_cmd(&mut eng, &mut seq, &fc);
        let _ = drain_host_responses(&mut eng);

        // Initial active-at-boot check runs once, sees PA5 == LOW (matches invert=0), and
        // immediately parks the 500 Hz polling timer (`timer_active == false`)!
        eng.hw.clock = eng.hw.clock.wrapping_add(150_000);
        eng.on_timer_isr();
        eng.poll_background();
        assert!(eng.buttons.as_ref()[0].hw_exti_all);
        assert!(
            !eng.buttons.as_ref()[0].timer_active,
            "EXTI-backed ButtonsGroup must park its 500 Hz timer at 0 Hz in idle!"
        );

        // Simulate hardware EXTI5 rising edge on PA5 (side-spool RFID tap!) -> immediate report
        // + temporary retransmit timer armed until host sends BUTTONS_ACK.
        eng.hw.gpio_in[PA5 as usize] = true;
        eng.hw.hw_exti_button_dirty |= 1 << 0;
        eng.poll_background();
        let resps = drain_host_responses(&mut eng);
        assert!(
            resps.iter().any(|(id, _)| *id == resp::BUTTONS_STATE),
            "EXTI edge must emit immediate BUTTONS_STATE without polling timer!"
        );
        assert!(
            eng.buttons.as_ref()[0].timer_active,
            "retransmit timer must arm while unacked button state awaits host ACK"
        );

        // Host ACKs the state -> timer parks back to 0 Hz zero-polling idle!
        let mut ack = MsgBuilder::new(cmd::BUTTONS_ACK);
        ack.push_u8(0);
        ack.push_u8(1);
        send_host_cmd(&mut eng, &mut seq, &ack);
        assert!(
            !eng.buttons.as_ref()[0].timer_active,
            "ButtonsGroup must return to 0 Hz idle immediately after BUTTONS_ACK"
        );
    }
}
