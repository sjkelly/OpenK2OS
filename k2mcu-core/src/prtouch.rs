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
    let anchor = buf[0] as i64;
    let mut best_diff: u64 = u64::MAX;
    let mut best_val = buf[1];
    for &v in &buf[1..] {
        let d = (v as i64 - anchor).unsigned_abs();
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
    let mut best_diff: u64 = u64::MAX;
    let mut best_a = slice[0];
    let mut best_b = slice[1];
    for i in 0..slice.len() {
        for j in (i + 1)..slice.len() {
            let d = (slice[i] as i64 - slice[j] as i64).unsigned_abs();
            if d < best_diff {
                best_diff = d;
                best_a = slice[i];
                best_b = slice[j];
            }
        }
    }
    (((best_a as i64) + (best_b as i64)) / 2) as i32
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

#[derive(Clone)]
pub struct PrtouchChannel {
    pub configured: bool,
    pub clk_pin: u8,
    pub sdo_pin: u8,
    pub is_adc: bool,
    pub cfg_step: u32,
    pub cfg_readback: u8,
    pub sample_cnt: u32,
    pub ticks: [u32; PRTOUCH_BUF_LEN],
    pub src: [i32; PRTOUCH_BUF_LEN],
    pub flt: [i32; PRTOUCH_BUF_LEN],
    pub hf_hist: [i32; 21],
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
            ticks: [0; PRTOUCH_BUF_LEN],
            src: [0; PRTOUCH_BUF_LEN],
            flt: [0; PRTOUCH_BUF_LEN],
            hf_hist: [0; 21],
            stream_ticks: DeltaZipEncoder::new(),
            stream_datas: DeltaZipEncoder::new(),
        }
    }

    pub fn clear_buffers(&mut self) {
        self.cfg_step = 0;
        self.cfg_readback = 0;
        self.sample_cnt = 0;
        self.ticks = [0; PRTOUCH_BUF_LEN];
        self.src = [0; PRTOUCH_BUF_LEN];
        self.flt = [0; PRTOUCH_BUF_LEN];
        self.hf_hist = [0; 21];
        self.stream_ticks.reset();
        self.stream_datas.reset();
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

pub struct PrtouchPres {
    pub configured: bool,
    pub oid: u8,
    pub swp_pin: u8,
    pub num_channels: usize,
    pub channels: [PrtouchChannel; PRTOUCH_MAX_CH],
    pub cfg_regs: u8,
    pub acq_tick: u32,
    pub last_tick: u32,
    pub ned_tftr: u8,
    pub ned_hftr: u8,
    pub ned_lftr: u32,
    pub min_hold: i32,
    pub max_hold: i32,
    pub add_hold: i32,
    pub lmt_dead: u32,
    pub tri_chxs: u8,
}

impl PrtouchPres {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            swp_pin: 0,
            num_channels: 0,
            channels: [PrtouchChannel::new(), PrtouchChannel::new()],
            cfg_regs: 0,
            acq_tick: 0,
            last_tick: 0,
            ned_tftr: 0,
            ned_hftr: 0,
            ned_lftr: 0,
            min_hold: 0,
            max_hold: 0,
            add_hold: 0,
            lmt_dead: 0,
            tri_chxs: 0,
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
        if ch_i >= PRTOUCH_MAX_CH {
            return 1;
        }
        let is_adc = clk_pin == sdo_pin;
        if is_adc {
            if !hw.adc_setup(clk_pin) {
                return 2;
            }
        } else {
            hw.gpio_config_output(clk_pin, false);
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
        self.min_hold = min_hold;
        self.max_hold = max_hold;
        self.add_hold = add_hold;
        self.lmt_dead = lmt_dead.max(PRTOUCH_BUF_LEN as u32);
        self.tri_chxs = 0;
        for ch in &mut self.channels[..self.num_channels] {
            ch.clear_buffers();
        }
        // Release swap pin HIGH on arming.
        hw.gpio_write(self.swp_pin, true);
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.configured && self.acq_tick != 0 && self.num_channels > 0
    }

    pub fn stop<H: McuHardware>(&mut self, hw: &mut H, sta_swap: u8) {
        self.acq_tick = 0;
        hw.gpio_write(self.swp_pin, sta_swap != 0);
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
                    continue;
                }
                let v = Cs1237::read_sample(hw, ch.clk_pin, ch.sdo_pin);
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
                ch.hf_hist = [raw; 21];
            }
            // Trigger mode: shift 64-entry rolling buffers left by 1.
            ch.ticks.copy_within(1..PRTOUCH_BUF_LEN, 0);
            ch.src.copy_within(1..PRTOUCH_BUF_LEN, 0);
            ch.flt.copy_within(1..PRTOUCH_BUF_LEN, 0);
            ch.ticks[PRTOUCH_BUF_LEN - 1] = sample_tick;
            ch.src[PRTOUCH_BUF_LEN - 1] = raw;

            let mut filtered = raw;
            // High-pass delayed baseline removal (`ned_hftr != 0`):
            // Shift 21-sample `hf_hist` left, feed `src[20]` (43 samples behind `raw`) into
            // `hf_hist[20]`, compute 16-sample mean over already-cleaned `hf_hist[0..16]`
            // (~55-sample total baseline delay, ~43 ms at 1280 Hz), then spike-filter
            // `hf_hist[16]` against `hf_hist[15]` over `hf_hist[16..21]` before it shifts in.
            if self.ned_hftr != 0 {
                ch.hf_hist.copy_within(1..21, 0);
                ch.hf_hist[20] = ch.src[20];
                let mut sum: i64 = 0;
                for &v in &ch.hf_hist[0..16] {
                    sum += v as i64;
                }
                filter_closest_prev(&mut ch.hf_hist[15..21]);
                let avg16 = (sum / 16) as i32;
                filtered = raw.wrapping_sub(avg16);
            }
            ch.flt[PRTOUCH_BUF_LEN - 1] = filtered;

            // 5-point lookahead spike rejection (`ned_tftr != 0`):
            // smooth `flt[59]` against `flt[58]` over `flt[59..64]`.
            if self.ned_tftr != 0 {
                filter_closest_prev(&mut ch.flt[58..64]);
            }

            // 1st-order IIR low-pass (`ned_lftr != 0`, `alpha = ned_lftr / 1000`, integer fixed-point).
            if self.ned_lftr != 0 && ch.sample_cnt > 5 {
                let a = self.ned_lftr.min(1000) as i64;
                let prev = ch.flt[58] as i64;
                let cur = ch.flt[59] as i64;
                ch.flt[59] = (((1000 - a) * prev + a * cur) / 1000) as i32;
            }

            ch.sample_cnt = ch.sample_cnt.wrapping_add(1);
            if ch.sample_cnt < self.lmt_dead {
                continue;
            }

            // Evaluate hardware trigger rule.
            let triggered = if ch.is_adc {
                let n = self.min_hold.clamp(1, PRTOUCH_BUF_LEN as i32) as usize;
                ch.flt[PRTOUCH_BUF_LEN - n..PRTOUCH_BUF_LEN]
                    .iter()
                    .all(|&v| v >= self.max_hold)
            } else {
                let mut w = [
                    ch.flt[59],
                    ch.flt[60],
                    ch.flt[61],
                    ch.flt[62],
                    ch.flt[63],
                ];
                filter_closest_prev(&mut w[0..4]);
                filter_closest_prev(&mut w[1..5]);
                let negated = ch.flt[0] > ch.flt[63];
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
                    // Historical dominance check across `flt[0..=60]`.
                    let mut dom = true;
                    for &h in &ch.flt[0..=60] {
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

        if ch_idx >= PRTOUCH_MAX_CH || idx >= PRTOUCH_BUF_LEN {
            return (0, t_out, 0, d_out, 0);
        }
        let ch = &self.channels[ch_idx];
        let end = (idx + len).min(PRTOUCH_BUF_LEN);
        let mut sent = 0u8;
        for i in idx..end {
            let tl = t_zip.push(ch.ticks[i] as i32).unwrap_or(64);
            let val = if is_src { ch.src[i] } else { ch.flt[i] };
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

impl Default for PrtouchPres {
    fn default() -> Self {
        Self::new()
    }
}

/// Mainboard `prtouch_step`: records `(DWT->CYCCNT, z_pos)` and freezes immediately on `!PC7` LOW.
pub struct PrtouchStep {
    pub configured: bool,
    pub oid: u8,
    pub oid_xstp: u8,
    pub oid_ystp: u8,
    pub oid_zstp: u8,
    pub swp_pin: u8,
    pub acq_tick: u32,
    pub last_tick: u32,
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
        hw.gpio_config_input(swp_pin, 1);
    }

    pub fn start<H: McuHardware>(&mut self, hw: &mut H, aqc_tick: u32) {
        self.acq_tick = aqc_tick;
        self.last_tick = hw.clock_ticks();
        self.ticks = [0; PRTOUCH_BUF_LEN];
        self.z_pos = [0; PRTOUCH_BUF_LEN];
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.configured && self.acq_tick != 0
    }

    pub fn stop<H: McuHardware>(&mut self, hw: &mut H) -> u8 {
        self.acq_tick = 0;
        hw.gpio_read_input(self.swp_pin) as u8
    }

    /// Poll in `sched_main`: samples periodically at `acq_tick`, and immediately snapshots & freezes on `swp_pin == LOW`.
    pub fn poll<H: McuHardware>(&mut self, hw: &mut H, z_position: i32) {
        if !self.configured || self.acq_tick == 0 {
            return;
        }
        let now = hw.clock_ticks();
        let swp_low = !hw.gpio_read_input(self.swp_pin);
        let due = now.wrapping_sub(self.last_tick) >= self.acq_tick;
        if !due && !swp_low {
            return;
        }
        if due {
            self.last_tick = now;
        }
        self.ticks.copy_within(1..PRTOUCH_BUF_LEN, 0);
        self.z_pos.copy_within(1..PRTOUCH_BUF_LEN, 0);
        self.ticks[PRTOUCH_BUF_LEN - 1] = now;
        self.z_pos[PRTOUCH_BUF_LEN - 1] = z_position;
        if swp_low || !hw.gpio_read_input(self.swp_pin) {
            self.acq_tick = 0;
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
            let tl = t_zip.push(self.ticks[i] as i32).unwrap_or(64);
            let dl = d_zip.push(self.z_pos[i]).unwrap_or(64);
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

    pub fn poll<H: McuHardware>(
        &mut self,
        hw: &mut H,
        pres: &mut PrtouchPres,
        estp_signed_interval: i32,
    ) -> Option<PrtouchApaxPacket> {
        if !self.configured || self.acq_tick == 0 || pres.num_channels == 0 {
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
