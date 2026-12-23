//! Clean-room PRTouch subsystem:
//! - `PrtouchPres`: Chipsea `CS1237` (or on-die ADC) acquisition, outlier/HP/LP filter cascade,
//!   `lmt_dead`-in-samples gate, `PA15` active-LOW trigger, and delta-zip streaming/readback.
//! - `PrtouchStep`: 64-sample `(DWT->CYCCNT, z_pos)` capture freezing immediately on `!PC7` LOW.
//! - `PrtouchApax`: Combined `CS1237` pressure + extruder speed streaming.

use crate::hal::McuHardware;
use crate::zip::DeltaZipEncoder;

pub const PRTOUCH_BUF_LEN: usize = 64;
pub const PRTOUCH_MAX_CH: usize = 2;
/// CS1237 bit-bang half-clock pulse width (~`1.0 µs` = `120` ticks at `120 MHz`).
const CS1237_HALF_CLK_TICKS: u32 = 120;
/// Sentinel indicating CS1237 sample not ready.
pub const CS1237_NOT_READY: i32 = i32::MIN;

/// Creality's 1-step lookahead impulse/spike filter (`filter_closest_prev`):
/// given `buf` where `buf[0]` is the anchor (`ptr[-1]`) and `buf[1..]` is the lookahead
/// window (`ptr[0..len]`), replaces `buf[1]` (`ptr[0]`) with the element in `buf[1..]`
/// whose absolute distance to `buf[0]` is minimal (first minimum wins on ties).
pub fn filter_closest_prev(buf: &mut [i32]) {
    if buf.len() < 2 {
        return;
    }
    let anchor = buf[0];
    let mut best_diff: u32 = u32::MAX;
    let mut best_val = buf[1];
    for &v in &buf[1..] {
        let d = v.abs_diff(anchor);
        if d < best_diff {
            best_diff = d;
            best_val = v;
        }
    }
    buf[1] = best_val;
}

/// Pairwise outlier-rejecting cluster estimator (`filter_closest`):
/// returns `(a + b) / 2` for the pair of distinct indices in `slice` with minimum `|a - b|`.
pub fn filter_closest(slice: &[i32]) -> i32 {
    if slice.is_empty() {
        return 0;
    }
    if slice.len() == 1 {
        return slice[0];
    }
    let mut best_diff: u32 = u32::MAX;
    let mut best_a = slice[0];
    let mut best_b = slice[1];
    for i in 0..slice.len() {
        for j in (i + 1)..slice.len() {
            let d = slice[i].abs_diff(slice[j]);
            if d < best_diff {
                best_diff = d;
                best_a = slice[i];
                best_b = slice[j];
            }
        }
    }
    let sum = (best_a as i64) + (best_b as i64);
    (sum / 2) as i32
}

/// Chipsea `CS1237` 24-bit sigma-delta ADC bit-bang driver (`clk_pin = PB13`, `sdo_pin = PB14`).
pub struct Cs1237;

impl Cs1237 {
    /// Non-blocking DRDY check (`SDO == LOW` means CS1237 conversion is ready).
    /// Leaving `sdo_pin` configured as pull-up input avoids 5–120 ms main-loop stalls.
    #[inline]
    fn drdy_is_low<H: McuHardware>(hw: &H, sdo_pin: u8) -> bool {
        !hw.gpio_read_input(sdo_pin)
    }

    #[inline]
    fn pulse_clk<H: McuHardware>(hw: &mut H, clk_pin: u8) {
        hw.gpio_write(clk_pin, true);
        hw.delay_ticks(CS1237_HALF_CLK_TICKS);
        hw.gpio_write(clk_pin, false);
        hw.delay_ticks(CS1237_HALF_CLK_TICKS);
    }

    /// Execute 29-clock CS1237 config write (`0x65`) or read (`0x56`) when DRDY is LOW.
    /// Returns `Some(reg_value)` on success, `None` if DRDY is still HIGH (caller retries).
    pub fn rw_config<H: McuHardware>(
        hw: &mut H,
        clk_pin: u8,
        sdo_pin: u8,
        write_cmd: bool,
        cfg_val: u8,
    ) -> Option<u8> {
        hw.gpio_write(clk_pin, false);
        if !Self::drdy_is_low(hw, sdo_pin) {
            return None;
        }
        // Clocks 1..=29: discard 24-bit data + 2 update/mode bits + 3 turnaround clocks.
        for _ in 0..29 {
            Self::pulse_clk(hw, clk_pin);
        }
        // Clocks 30..=36: 7-bit command MSB-first (`0x65` write, `0x56` read).
        let cmd: u8 = if write_cmd { 0x65 } else { 0x56 };
        hw.gpio_config_output(sdo_pin, false);
        for bit in (0..7).rev() {
            hw.gpio_write(sdo_pin, ((cmd >> bit) & 1) != 0);
            Self::pulse_clk(hw, clk_pin);
        }
        // Clock 37: direction turnaround.
        if !write_cmd {
            hw.gpio_config_input(sdo_pin, 1);
        }
        Self::pulse_clk(hw, clk_pin);

        // Clocks 38..=45: 8-bit config register MSB-first.
        let mut out_val = 0u8;
        if write_cmd {
            for bit in (0..8).rev() {
                hw.gpio_write(sdo_pin, ((cfg_val >> bit) & 1) != 0);
                Self::pulse_clk(hw, clk_pin);
            }
            hw.gpio_config_input(sdo_pin, 1);
            out_val = cfg_val;
        } else {
            for _ in 0..8 {
                hw.gpio_write(clk_pin, true);
                hw.delay_ticks(CS1237_HALF_CLK_TICKS);
                out_val = (out_val << 1) | (hw.gpio_read_input(sdo_pin) as u8);
                hw.gpio_write(clk_pin, false);
                hw.delay_ticks(CS1237_HALF_CLK_TICKS);
            }
        }
        // Clock 46: final release clock (`sdo_pin` remains pull-up input).
        Self::pulse_clk(hw, clk_pin);
        Some(out_val)
    }

    /// Read one 24-bit signed sample via 27 SCLK pulses (`>> 3`, sign-extended) when DRDY is LOW.
    /// Returns `CS1237_NOT_READY` (`i32::MIN`) immediately if DRDY is still HIGH.
    pub fn read_sample<H: McuHardware>(hw: &mut H, clk_pin: u8, sdo_pin: u8) -> i32 {
        hw.gpio_write(clk_pin, false);
        if !Self::drdy_is_low(hw, sdo_pin) {
            return CS1237_NOT_READY;
        }
        let mut raw27: u32 = 0;
        for _ in 0..27 {
            hw.gpio_write(clk_pin, true);
            hw.delay_ticks(CS1237_HALF_CLK_TICKS);
            raw27 = (raw27 << 1) | (hw.gpio_read_input(sdo_pin) as u32);
            hw.gpio_write(clk_pin, false);
            hw.delay_ticks(CS1237_HALF_CLK_TICKS);
        }
        let raw24 = raw27 >> 3;
        // Sign-extend 24-bit two's complement to i32.
        ((raw24 << 8) as i32) >> 8
    }
}

const PRTOUCH_BUF_MASK: usize = PRTOUCH_BUF_LEN - 1;
const HF_RING_LEN: usize = 32;
const HF_RING_MASK: usize = HF_RING_LEN - 1;

#[derive(Clone)]
pub struct PrtouchChannel {
    pub configured: bool,
    pub clk_pin: u8,
    pub sdo_pin: u8,
    pub is_adc: bool,
    pub cfg_step: u32,
    pub cfg_readback: u8,
    pub sample_cnt: u32,
    /// Circular ring head: logical index `i` (`0`=oldest .. `63`=newest) lives at `(head + i) & 63`.
    pub head: u8,
    pub hf_head: u8,
    pub ticks: [u32; PRTOUCH_BUF_LEN],
    pub src: [i32; PRTOUCH_BUF_LEN],
    pub flt: [i32; PRTOUCH_BUF_LEN],
    /// Circular ring for 21-sample delayed baseline history (oldest at `hf_head`, newest at `(hf_head + 20) & 31`).
    pub hf_hist: [i32; HF_RING_LEN],
    pub stream_ticks: DeltaZipEncoder,
    pub stream_datas: DeltaZipEncoder,
}

impl PrtouchChannel {
    pub const fn new() -> Self {
        Self {
            configured: false,
            clk_pin: 0,
            sdo_pin: 0,
            is_adc: false,
            cfg_step: 0,
            cfg_readback: 0,
            sample_cnt: 0,
            head: 0,
            hf_head: 0,
            ticks: [0; PRTOUCH_BUF_LEN],
            src: [0; PRTOUCH_BUF_LEN],
            flt: [0; PRTOUCH_BUF_LEN],
            hf_hist: [0; HF_RING_LEN],
            stream_ticks: DeltaZipEncoder::new(),
            stream_datas: DeltaZipEncoder::new(),
        }
    }

    pub fn clear_buffers(&mut self) {
        self.cfg_step = 0;
        self.cfg_readback = 0;
        self.sample_cnt = 0;
        self.head = 0;
        self.hf_head = 0;
        self.ticks = [0; PRTOUCH_BUF_LEN];
        self.src = [0; PRTOUCH_BUF_LEN];
        self.flt = [0; PRTOUCH_BUF_LEN];
        self.hf_hist = [0; HF_RING_LEN];
        self.stream_ticks.reset();
        self.stream_datas.reset();
    }

    #[inline(always)]
    fn ring_idx(&self, logical: usize) -> usize {
        (self.head as usize + logical) & PRTOUCH_BUF_MASK
    }

    #[inline(always)]
    fn hf_idx(&self, logical: usize) -> usize {
        (self.hf_head as usize + logical) & HF_RING_MASK
    }
}

impl Default for PrtouchChannel {
    fn default() -> Self {
        Self::new()
    }
}

/// Emitted streaming packet from `PrtouchPres::poll`.
pub struct PrtouchPresPacket {
    pub oid: u8,
    pub tri_chxs: u8,
    pub ch: u8,
    pub len: u8,
    pub ticks_buf: [u8; 64],
    pub ticks_len: usize,
    pub datas_buf: [u8; 64],
    pub datas_len: usize,
}

pub struct PrtouchPres<const CH: usize = PRTOUCH_MAX_CH> {
    pub configured: bool,
    pub oid: u8,
    pub swp_pin: u8,
    pub num_channels: usize,
    pub channels: [PrtouchChannel; CH],
    pub cfg_regs: u8,
    pub acq_tick: u32,
    pub last_tick: u32,
    pub ned_tftr: u8,
    pub ned_hftr: u8,
    pub ned_lftr: u32,
    /// Precomputed Q15 IIR alpha (`round(ned_lftr * 32768 / 1000)`) — eliminates 64-bit division per sample!
    pub lftr_q15: u32,
    pub min_hold: i32,
    pub max_hold: i32,
    pub add_hold: i32,
    pub lmt_dead: u32,
    pub tri_chxs: u8,
    pub exti_armed: bool,
}

impl<const CH: usize> PrtouchPres<CH> {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            swp_pin: 0,
            num_channels: 0,
            channels: [const { PrtouchChannel::new() }; CH],
            cfg_regs: 0,
            acq_tick: 0,
            last_tick: 0,
            ned_tftr: 0,
            ned_hftr: 0,
            ned_lftr: 0,
            lftr_q15: 0,
            min_hold: 0,
            max_hold: 0,
            add_hold: 0,
            lmt_dead: 0,
            tri_chxs: 0,
            exti_armed: false,
        }
    }

    pub fn config<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        idx: u8,
        swp_pin: u8,
        clk_pin: u8,
        sdo_pin: u8,
    ) -> u8 {
        self.configured = true;
        self.oid = oid;
        self.swp_pin = swp_pin;
        hw.gpio_config_output(swp_pin, true); // Idle HIGH (untriggered)

        let ch_i = idx as usize;
        if ch_i >= CH {
            return 1;
        }
        let is_adc = clk_pin == sdo_pin;
        if is_adc {
            if !hw.adc_setup(clk_pin) {
                return 2;
            }
        } else {
            // Park CS1237 in < 1 uA power-down (SCLK HIGH > 100 us) until `start()` wakes it.
            hw.gpio_config_output(clk_pin, true);
            hw.gpio_config_input(sdo_pin, 1);
        }
        let ch = &mut self.channels[ch_i];
        ch.clear_buffers();
        ch.configured = true;
        ch.clk_pin = clk_pin;
        ch.sdo_pin = sdo_pin;
        ch.is_adc = is_adc;
        if ch_i + 1 > self.num_channels {
            self.num_channels = ch_i + 1;
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn start<H: McuHardware>(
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
        self.cfg_regs = cfg_regs;
        self.acq_tick = acq_tick;
        self.last_tick = hw.clock_ticks();
        self.ned_tftr = ned_tftr;
        self.ned_hftr = ned_hftr;
        self.ned_lftr = ned_lftr;
        self.lftr_q15 = ((ned_lftr.min(1000) << 15) + 500) / 1000;
        self.min_hold = min_hold;
        self.max_hold = max_hold;
        self.add_hold = add_hold;
        self.lmt_dead = lmt_dead.max(PRTOUCH_BUF_LEN as u32);
        self.tri_chxs = 0;
        for ch in &mut self.channels[..self.num_channels] {
            ch.clear_buffers();
        }
        // Wake CS1237 channels from power-down by pulling SCLK LOW.
        self.set_cs1237_power_down(hw, false);
        // Release swap pin HIGH on arming.
        hw.gpio_write(self.swp_pin, true);
        // Arm falling-edge EXTI on CS1237 DRDY (`PB14`) so the CPU can WFI-sleep between 1280 Hz samples!
        self.exti_armed = if self.num_channels == 1 && !self.channels[0].is_adc {
            hw.exti_arm_prtouch_falling(self.channels[0].sdo_pin)
        } else {
            false
        };
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.configured && self.acq_tick != 0 && self.num_channels > 0
    }

    /// True when the background loop can safely enter `WFI` without missing a CS1237 DRDY transition.
    #[inline]
    pub fn can_sleep<H: McuHardware>(&self, hw: &H) -> bool {
        if !self.is_active() {
            return true;
        }
        self.exti_armed && self.num_channels > 0 && hw.gpio_read_input(self.channels[0].sdo_pin)
    }

    /// Put all configured CS1237 channels into `< 1 uA` power-down (`SCLK` HIGH `> 100 us`)
    /// or wake them (`SCLK` LOW). No-op for on-die ADC channels.
    pub fn set_cs1237_power_down<H: McuHardware>(&self, hw: &mut H, sleep: bool) {
        for ch in &self.channels[..self.num_channels] {
            if ch.configured && !ch.is_adc {
                hw.gpio_write(ch.clk_pin, sleep);
            }
        }
    }

    pub fn stop<H: McuHardware>(&mut self, hw: &mut H, sta_swap: u8) {
        if self.exti_armed && self.num_channels > 0 {
            hw.exti_disarm_prtouch(self.channels[0].sdo_pin);
            self.exti_armed = false;
        }
        self.acq_tick = 0;
        hw.gpio_write(self.swp_pin, sta_swap != 0);
        // Return CS1237 to < 1 uA power-down between probes.
        self.set_cs1237_power_down(hw, true);
    }

    /// Background task invoked from `sched_main`. Returns an optional streaming packet to emit.
    pub fn poll<H: McuHardware>(&mut self, hw: &mut H) -> Option<PrtouchPresPacket> {
        if !self.configured || self.acq_tick == 0 || self.num_channels == 0 {
            return None;
        }
        let now = hw.clock_ticks();
        // On-die ADC channels are paced by `acq_tick`; CS1237 channels are paced by DRDY.
        let any_adc = self.channels[..self.num_channels].iter().any(|c| c.is_adc);
        if any_adc && now.wrapping_sub(self.last_tick) < self.acq_tick {
            return None;
        }
        self.last_tick = now;

        let streaming = self.min_hold == self.max_hold;
        let mut emitted: Option<PrtouchPresPacket> = None;

        for ch_idx in 0..self.num_channels {
            let ch = &mut self.channels[ch_idx];
            if !ch.configured {
                continue;
            }
            let sample_tick = hw.clock_ticks();
            let raw = if ch.is_adc {
                if !hw.adc_start_sample(ch.clk_pin) {
                    continue;
                }
                let mut val = None;
                let t0 = hw.clock_ticks();
                while hw.clock_ticks().wrapping_sub(t0) < 6_000 {
                    if let Some(v) = hw.adc_poll_sample() {
                        val = Some(v as i32);
                        break;
                    }
                    hw.delay_ticks(12);
                }
                match val {
                    Some(v) => v,
                    None => continue,
                }
            } else {
                // Consume any latched EXTI DRDY wakeup and check actual DRDY pin level.
                if self.exti_armed {
                    let _ = hw.exti_take_prtouch_event();
                }
                if hw.gpio_read_input(ch.sdo_pin) {
                    continue;
                }
                // Temporarily mask EXTI on `sdo_pin` while shifting bits so data transitions don't fire IRQ!
                if self.exti_armed {
                    hw.exti_disarm_prtouch(ch.sdo_pin);
                }
                // CS1237 config handshake: alternate write (0x65) / read (0x56) until readback == cfg_regs.
                if ch.cfg_readback != self.cfg_regs {
                    let do_write = (ch.cfg_step & 1) == 0;
                    if let Some(rb) =
                        Cs1237::rw_config(hw, ch.clk_pin, ch.sdo_pin, do_write, self.cfg_regs)
                    {
                        if !do_write {
                            ch.cfg_readback = rb;
                        }
                        ch.cfg_step = ch.cfg_step.wrapping_add(1);
                    }
                    if self.exti_armed {
                        let _ = hw.exti_arm_prtouch_falling(ch.sdo_pin);
                    }
                    continue;
                }
                let v = Cs1237::read_sample(hw, ch.clk_pin, ch.sdo_pin);
                if self.exti_armed {
                    let _ = hw.exti_arm_prtouch_falling(ch.sdo_pin);
                }
                if v == CS1237_NOT_READY {
                    continue;
                }
                v
            };

            if streaming {
                let tl = ch.stream_ticks.push(sample_tick as i32).unwrap_or(64);
                let dl = ch.stream_datas.push(raw).unwrap_or(64);
                if tl + dl > 41 || ch.stream_ticks.count() >= 16 {
                    let mut pkt = PrtouchPresPacket {
                        oid: self.oid,
                        tri_chxs: self.tri_chxs,
                        ch: ch_idx as u8,
                        len: ch.stream_ticks.count() as u8,
                        ticks_buf: [0; 64],
                        ticks_len: 0,
                        datas_buf: [0; 64],
                        datas_len: 0,
                    };
                    if let Some(tb) = ch.stream_ticks.finalize(&mut pkt.ticks_buf) {
                        pkt.ticks_len = tb.len();
                    }
                    if let Some(db) = ch.stream_datas.finalize(&mut pkt.datas_buf) {
                        pkt.datas_len = db.len();
                    }
                    ch.stream_ticks.reset();
                    ch.stream_datas.reset();
                    emitted = Some(pkt);
                }
                continue;
            }

            // Seed history on sample 0 to eliminate startup DC-step transient from non-zero load-cell offset.
            if ch.sample_cnt == 0 {
                ch.src = [raw; PRTOUCH_BUF_LEN];
                ch.hf_hist = [raw; HF_RING_LEN];
                ch.head = 0;
                ch.hf_head = 0;
            }
            // O(1) ring advance (zero `memmove`!): old oldest slot becomes new logical index 63.
            let wr = ch.head as usize;
            ch.head = (ch.head + 1) & (PRTOUCH_BUF_MASK as u8);
            ch.ticks[wr] = sample_tick;
            ch.src[wr] = raw;

            let mut filtered = raw;
            // High-pass delayed baseline removal (`ned_hftr != 0`):
            // Advance 21-sample `hf_hist` ring, feed logical `src[20]` into `hf_hist[20]`,
            // compute 16-sample mean over `hf_hist[0..16]` in `i32` (fits 24-bit x 16 with 16x margin!),
            // then spike-filter `hf_hist[16]` against `hf_hist[15]` over `hf_hist[16..21]`.
            if self.ned_hftr != 0 {
                ch.hf_head = (ch.hf_head + 1) & (HF_RING_MASK as u8);
                let src20 = ch.src[ch.ring_idx(20)];
                let hf20 = ch.hf_idx(20);
                ch.hf_hist[hf20] = src20;
                let mut sum: i32 = 0;
                for k in 0..16 {
                    sum = sum.wrapping_add(ch.hf_hist[ch.hf_idx(k)]);
                }
                let mut hwin = [
                    ch.hf_hist[ch.hf_idx(15)],
                    ch.hf_hist[ch.hf_idx(16)],
                    ch.hf_hist[ch.hf_idx(17)],
                    ch.hf_hist[ch.hf_idx(18)],
                    ch.hf_hist[ch.hf_idx(19)],
                    ch.hf_hist[ch.hf_idx(20)],
                ];
                filter_closest_prev(&mut hwin);
                let hf16 = ch.hf_idx(16);
                ch.hf_hist[hf16] = hwin[1];
                let avg16 = sum / 16;
                filtered = raw.wrapping_sub(avg16);
            }
            ch.flt[wr] = filtered;

            // 5-point lookahead spike rejection (`ned_tftr != 0`):
            // smooth logical `flt[59]` against `flt[58]` over `flt[59..64]`.
            let i58 = ch.ring_idx(58);
            let i59 = ch.ring_idx(59);
            if self.ned_tftr != 0 {
                let mut twin = [
                    ch.flt[i58],
                    ch.flt[i59],
                    ch.flt[ch.ring_idx(60)],
                    ch.flt[ch.ring_idx(61)],
                    ch.flt[ch.ring_idx(62)],
                    ch.flt[wr],
                ];
                filter_closest_prev(&mut twin);
                ch.flt[i59] = twin[1];
            }

            // 1st-order IIR low-pass (`ned_lftr != 0`, Q15 fixed-point — zero 64-bit software division!).
            if self.ned_lftr != 0 && ch.sample_cnt > 5 {
                let prev = ch.flt[i58];
                let cur = ch.flt[i59];
                let delta = (cur as i64) - (prev as i64);
                let step = (delta * (self.lftr_q15 as i64)) >> 15;
                ch.flt[i59] = prev.wrapping_add(step as i32);
            }

            ch.sample_cnt = ch.sample_cnt.wrapping_add(1);
            if ch.sample_cnt < self.lmt_dead {
                continue;
            }

            // Evaluate hardware trigger rule.
            let triggered = if ch.is_adc {
                let n = self.min_hold.clamp(1, PRTOUCH_BUF_LEN as i32) as usize;
                let mut ok = true;
                for k in (PRTOUCH_BUF_LEN - n)..PRTOUCH_BUF_LEN {
                    if ch.flt[ch.ring_idx(k)] < self.max_hold {
                        ok = false;
                        break;
                    }
                }
                ok
            } else {
                let mut w = [
                    ch.flt[i59],
                    ch.flt[ch.ring_idx(60)],
                    ch.flt[ch.ring_idx(61)],
                    ch.flt[ch.ring_idx(62)],
                    ch.flt[wr],
                ];
                filter_closest_prev(&mut w[0..4]);
                filter_closest_prev(&mut w[1..5]);
                let negated = ch.flt[ch.ring_idx(0)] > ch.flt[wr];
                if negated {
                    for v in &mut w {
                        *v = v.wrapping_neg();
                    }
                }
                let mono = w[4] >= w[3] && w[3] >= w[2];
                let ladder = w[2] >= self.min_hold
                    && w[3] >= self.min_hold.saturating_add(self.add_hold)
                    && w[4] >= self.min_hold.saturating_add(self.add_hold.saturating_mul(2));
                let over_max = w[3] >= self.max_hold && w[4] >= self.max_hold;
                if over_max {
                    true
                } else if mono && ladder {
                    // Historical dominance check across logical `flt[0..=60]`.
                    let mut dom = true;
                    for k in 0..=60 {
                        let h = ch.flt[ch.ring_idx(k)];
                        let hv = if negated { h.wrapping_neg() } else { h };
                        if hv > w[2] {
                            dom = false;
                            break;
                        }
                    }
                    dom
                } else {
                    false
                }
            };

            if triggered {
                self.tri_chxs |= 1u8 << ch_idx;
            }
        }

        if self.tri_chxs != 0 {
            // Pull `PA15` LOW and freeze capture immediately.
            if self.exti_armed && self.num_channels > 0 {
                hw.exti_disarm_prtouch(self.channels[0].sdo_pin);
                self.exti_armed = false;
            }
            hw.gpio_write(self.swp_pin, false);
            self.acq_tick = 0;
        }
        emitted
    }

    /// Encode a slice `[idx .. idx+len)` from either `src` or `flt` for `read_prtouch_pres`.
    pub fn read_slice(
        &self,
        is_src: bool,
        ch_idx: usize,
        idx: usize,
        len: usize,
    ) -> (u8, [u8; 64], usize, [u8; 64], usize) {
        let mut t_zip = DeltaZipEncoder::new();
        let mut d_zip = DeltaZipEncoder::new();
        let mut t_out = [0u8; 64];
        let mut d_out = [0u8; 64];

        if ch_idx >= CH || idx >= PRTOUCH_BUF_LEN {
            return (0, t_out, 0, d_out, 0);
        }
        let ch = &self.channels[ch_idx];
        let end = (idx + len).min(PRTOUCH_BUF_LEN);
        let mut sent = 0u8;
        for i in idx..end {
            let p = ch.ring_idx(i);
            let tl = t_zip.push(ch.ticks[p] as i32).unwrap_or(64);
            let val = if is_src { ch.src[p] } else { ch.flt[p] };
            let dl = d_zip.push(val).unwrap_or(64);
            sent += 1;
            if tl + dl > 41 {
                break;
            }
        }
        let t_len = t_zip.finalize(&mut t_out).map(|s| s.len()).unwrap_or(0);
        let d_len = d_zip.finalize(&mut d_out).map(|s| s.len()).unwrap_or(0);
        (sent, t_out, t_len, d_out, d_len)
    }
}

impl<const CH: usize> Default for PrtouchPres<CH> {
    fn default() -> Self {
        Self::new()
    }
}

/// Mainboard `prtouch_step`: records `(DWT->CYCCNT, z_pos)` in an `O(1)` ring buffer and freezes
/// immediately on `!PC7` LOW (accelerated by hardware falling-edge `EXTI7` on GD32F303).
pub struct PrtouchStep {
    pub configured: bool,
    pub oid: u8,
    pub oid_xstp: u8,
    pub oid_ystp: u8,
    pub oid_zstp: u8,
    pub swp_pin: u8,
    pub acq_tick: u32,
    pub last_tick: u32,
    pub timer_active: bool,
    pub waketime: u32,
    pub pending_sample: bool,
    pub exti_armed: bool,
    pub head: u8,
    pub ticks: [u32; PRTOUCH_BUF_LEN],
    pub z_pos: [i32; PRTOUCH_BUF_LEN],
}

impl PrtouchStep {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            oid_xstp: 0,
            oid_ystp: 0,
            oid_zstp: 0,
            swp_pin: 0,
            acq_tick: 0,
            last_tick: 0,
            timer_active: false,
            waketime: 0,
            pending_sample: false,
            exti_armed: false,
            head: 0,
            ticks: [0; PRTOUCH_BUF_LEN],
            z_pos: [0; PRTOUCH_BUF_LEN],
        }
    }

    pub fn config<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        oid_xstp: u8,
        oid_ystp: u8,
        oid_zstp: u8,
        swp_pin: u8,
    ) {
        self.configured = true;
        self.oid = oid;
        self.oid_xstp = oid_xstp;
        self.oid_ystp = oid_ystp;
        self.oid_zstp = oid_zstp;
        self.swp_pin = swp_pin;
        self.acq_tick = 0;
        self.timer_active = false;
        self.pending_sample = false;
        self.exti_armed = false;
        self.head = 0;
        hw.gpio_config_input(swp_pin, 1);
    }

    pub fn start<H: McuHardware>(&mut self, hw: &mut H, aqc_tick: u32) {
        self.acq_tick = aqc_tick;
        let now = hw.clock_ticks();
        self.last_tick = now;
        self.head = 0;
        self.ticks = [0; PRTOUCH_BUF_LEN];
        self.z_pos = [0; PRTOUCH_BUF_LEN];
        self.pending_sample = false;
        self.exti_armed = hw.exti_arm_prtouch_falling(self.swp_pin);
        if aqc_tick != 0 {
            self.waketime = now.wrapping_add(aqc_tick);
            self.timer_active = true;
        } else {
            self.timer_active = false;
        }
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.configured && self.acq_tick != 0
    }

    #[inline]
    pub fn can_sleep(&self) -> bool {
        !self.is_active() || self.exti_armed
    }

    #[inline]
    pub fn on_timer(&mut self) {
        if !self.timer_active || self.acq_tick == 0 {
            self.timer_active = false;
            return;
        }
        self.waketime = self.waketime.wrapping_add(self.acq_tick);
        self.pending_sample = true;
    }

    #[inline]
    pub fn latest_z_pos(&self) -> i32 {
        let newest = (self.head as usize).wrapping_sub(1) & PRTOUCH_BUF_MASK;
        self.z_pos[newest]
    }

    pub fn stop<H: McuHardware>(&mut self, hw: &mut H) -> u8 {
        if self.exti_armed {
            hw.exti_disarm_prtouch(self.swp_pin);
            self.exti_armed = false;
        }
        self.acq_tick = 0;
        self.timer_active = false;
        self.pending_sample = false;
        hw.gpio_read_input(self.swp_pin) as u8
    }

    /// Poll in `sched_main`: samples periodically at `acq_tick`, and immediately snapshots & freezes
    /// on `EXTI` falling edge or `swp_pin == LOW`.
    pub fn poll<H: McuHardware>(&mut self, hw: &mut H, z_position: i32) {
        if !self.configured || self.acq_tick == 0 {
            return;
        }
        let exti_ts = if self.exti_armed {
            hw.exti_take_prtouch_event()
        } else {
            None
        };
        let now = exti_ts.unwrap_or_else(|| hw.clock_ticks());
        let swp_low = exti_ts.is_some() || !hw.gpio_read_input(self.swp_pin);
        let due = self.pending_sample || now.wrapping_sub(self.last_tick) >= self.acq_tick;
        if !due && !swp_low {
            return;
        }
        self.pending_sample = false;
        if due {
            self.last_tick = now;
        }
        let wr = self.head as usize;
        self.head = (self.head + 1) & (PRTOUCH_BUF_MASK as u8);
        self.ticks[wr] = now;
        self.z_pos[wr] = z_position;
        if swp_low || !hw.gpio_read_input(self.swp_pin) {
            if self.exti_armed {
                hw.exti_disarm_prtouch(self.swp_pin);
                self.exti_armed = false;
            }
            self.acq_tick = 0;
            self.timer_active = false;
        }
    }

    pub fn read_slice(&self, idx: usize, len: usize) -> (u8, [u8; 64], usize, [u8; 64], usize) {
        let mut t_zip = DeltaZipEncoder::new();
        let mut d_zip = DeltaZipEncoder::new();
        let mut t_out = [0u8; 64];
        let mut d_out = [0u8; 64];
        if idx >= PRTOUCH_BUF_LEN {
            return (0, t_out, 0, d_out, 0);
        }
        let end = (idx + len).min(PRTOUCH_BUF_LEN);
        let mut sent = 0u8;
        for i in idx..end {
            let p = (self.head as usize + i) & PRTOUCH_BUF_MASK;
            let tl = t_zip.push(self.ticks[p] as i32).unwrap_or(64);
            let dl = d_zip.push(self.z_pos[p]).unwrap_or(64);
            sent += 1;
            if tl + dl > 41 {
                break;
            }
        }
        let t_len = t_zip.finalize(&mut t_out).map(|s| s.len()).unwrap_or(0);
        let d_len = d_zip.finalize(&mut d_out).map(|s| s.len()).unwrap_or(0);
        (sent, t_out, t_len, d_out, d_len)
    }
}

impl Default for PrtouchStep {
    fn default() -> Self {
        Self::new()
    }
}

/// Combined CS1237 pressure + extruder speed streaming (`prtouch_apax`).
pub struct PrtouchApax {
    pub configured: bool,
    pub oid: u8,
    pub oid_estp: u8,
    pub cfg_regs: u8,
    pub acq_tick: u32,
    pub last_tick: u32,
    pub stream_ticks: DeltaZipEncoder,
    pub stream_datas: DeltaZipEncoder,
    pub stream_espds: DeltaZipEncoder,
}

pub struct PrtouchApaxPacket {
    pub oid: u8,
    pub ch: u8,
    pub len: u8,
    pub ticks_buf: [u8; 64],
    pub ticks_len: usize,
    pub datas_buf: [u8; 64],
    pub datas_len: usize,
    pub espds_buf: [u8; 64],
    pub espds_len: usize,
}

impl PrtouchApax {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            oid_estp: 0,
            cfg_regs: 0,
            acq_tick: 0,
            last_tick: 0,
            stream_ticks: DeltaZipEncoder::new(),
            stream_datas: DeltaZipEncoder::new(),
            stream_espds: DeltaZipEncoder::new(),
        }
    }

    pub fn config(&mut self, oid: u8, oid_estp: u8) {
        self.configured = true;
        self.oid = oid;
        self.oid_estp = oid_estp;
        self.acq_tick = 0;
    }

    pub fn start<H: McuHardware>(&mut self, hw: &mut H, cfg_regs: u8, acq_tick: u32) {
        self.cfg_regs = cfg_regs;
        self.acq_tick = acq_tick;
        self.last_tick = hw.clock_ticks();
        self.stream_ticks.reset();
        self.stream_datas.reset();
        self.stream_espds.reset();
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.configured && self.acq_tick != 0
    }

    pub fn stop(&mut self) {
        self.acq_tick = 0;
    }

    pub fn poll<H: McuHardware, const CH: usize>(
        &mut self,
        hw: &mut H,
        pres: &mut PrtouchPres<CH>,
        estp_signed_interval: i32,
    ) -> Option<PrtouchApaxPacket> {
        if !self.configured || self.acq_tick == 0 || pres.num_channels == 0 || CH == 0 {
            return None;
        }
        let ch = &mut pres.channels[0];
        if !ch.configured || ch.is_adc {
            return None;
        }
        let now = hw.clock_ticks();
        if ch.cfg_readback != self.cfg_regs {
            let do_write = (ch.cfg_step & 1) == 0;
            if let Some(rb) =
                Cs1237::rw_config(hw, ch.clk_pin, ch.sdo_pin, do_write, self.cfg_regs)
            {
                if !do_write {
                    ch.cfg_readback = rb;
                }
                ch.cfg_step = ch.cfg_step.wrapping_add(1);
            }
            return None;
        }
        let raw = Cs1237::read_sample(hw, ch.clk_pin, ch.sdo_pin);
        if raw == CS1237_NOT_READY {
            return None;
        }
        let tl = self.stream_ticks.push(now as i32).unwrap_or(64);
        let dl = self.stream_datas.push(raw).unwrap_or(64);
        let el = self.stream_espds.push(estp_signed_interval).unwrap_or(64);
        if tl + dl + el > 41 || self.stream_ticks.count() >= 12 {
            let mut pkt = PrtouchApaxPacket {
                oid: self.oid,
                ch: 0,
                len: self.stream_ticks.count() as u8,
                ticks_buf: [0; 64],
                ticks_len: 0,
                datas_buf: [0; 64],
                datas_len: 0,
                espds_buf: [0; 64],
                espds_len: 0,
            };
            if let Some(s) = self.stream_ticks.finalize(&mut pkt.ticks_buf) {
                pkt.ticks_len = s.len();
            }
            if let Some(s) = self.stream_datas.finalize(&mut pkt.datas_buf) {
                pkt.datas_len = s.len();
            }
            if let Some(s) = self.stream_espds.finalize(&mut pkt.espds_buf) {
                pkt.espds_len = s.len();
            }
            self.stream_ticks.reset();
            self.stream_datas.reset();
            self.stream_espds.reset();
            return Some(pkt);
        }
        None
    }
}

impl Default for PrtouchApax {
    fn default() -> Self {
        Self::new()
    }
}
