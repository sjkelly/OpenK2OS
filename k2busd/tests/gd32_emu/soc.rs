//! Virtual GigaDevice `GD32F303RET6` (`mcu0`, `64 KiB` SRAM) & `GD32F303CBT6` (`noz0`, `32 KiB`
//! SRAM) memory map, NVIC/SysTick/DWT/SCB, RCU+PMU High-Drive, AFIO, GPIOA..D, USART2/USART3,
//! ADC1, IWDG, and attached board peripherals (CS1237, LIS2DW, TMC2208, fan tach, Z-align endstops).

use std::collections::VecDeque;

use k2busd::dfu::McuTarget;

use super::thumb::{ArmBus, BusFault};

pub const FLASH_BASE: u32 = 0x0800_3000;
pub const FLASH_LEN: usize = 96 * 1024;
pub const SRAM_BASE: u32 = 0x2000_0000;

/// Virtual Chipsea `CS1237` 24-bit strain-gauge ADC wired to `clk_pin` (`PB13`) & `sdo_pin` (`PB14`).
pub struct VirtualCs1237 {
    pub clk_pin: u8,
    pub sdo_pin: u8,
    pub cfg_reg: u8,
    pub sample_idx: usize,
    pub samples: Vec<i32>,
    clk_count: u8,
    prev_clk: bool,
    last_clk_tick: u32,
    cur_sample: u32,
    cmd_bits: u8,
    write_val: u8,
    pub sdo_level: bool,
}

impl VirtualCs1237 {
    pub fn new(clk_pin: u8, sdo_pin: u8, samples: Vec<i32>) -> Self {
        Self {
            clk_pin,
            sdo_pin,
            cfg_reg: 0x0C,
            sample_idx: 0,
            samples,
            clk_count: 0,
            prev_clk: false,
            last_clk_tick: 0,
            cur_sample: 0,
            cmd_bits: 0,
            write_val: 0,
            sdo_level: false, // DRDY low -> ready
        }
    }

    pub fn on_pin_change(&mut self, clk: bool, sdo_out: bool, _sdo_is_out: bool, now: u32) {
        if self.clk_count >= 27 && now.wrapping_sub(self.last_clk_tick) > 5_000 {
            self.clk_count = 0;
            self.sdo_level = false;
        }
        if clk && !self.prev_clk {
            self.last_clk_tick = now;
            if self.clk_count == 0 {
                let v = if self.samples.is_empty() {
                    0
                } else {
                    let s = self.samples[self.sample_idx.min(self.samples.len() - 1)];
                    self.sample_idx += 1;
                    s
                };
                self.cur_sample = (v as u32) & 0x00FF_FFFF;
                self.cmd_bits = 0;
                self.write_val = 0;
            }
            self.clk_count += 1;
            let n = self.clk_count;
            if n <= 24 {
                self.sdo_level = ((self.cur_sample >> (24 - n)) & 1) != 0;
            } else if n <= 27 {
                self.sdo_level = true;
            } else if (30..=36).contains(&n) {
                self.cmd_bits = (self.cmd_bits << 1) | (sdo_out as u8);
            } else if (38..=45).contains(&n) {
                let bit = 45 - n;
                if self.cmd_bits == 0x65 {
                    if sdo_out {
                        self.write_val |= 1 << bit;
                    }
                    if n == 45 {
                        self.cfg_reg = self.write_val;
                    }
                } else if self.cmd_bits == 0x56 {
                    self.sdo_level = ((self.cfg_reg >> bit) & 1) != 0;
                }
            } else if n == 46 {
                self.clk_count = 0;
                self.sdo_level = false;
            }
        }
        self.prev_clk = clk;
    }
}

/// Virtual `LIS2DW12` 3-axis accelerometer on software SPI (`PA4`=CS, `PA5`=SCLK, `PA6`=MISO, `PA7`=MOSI).
pub struct VirtualLis2dw {
    pub cs_pin: u8,
    pub sclk_pin: u8,
    pub miso_pin: u8,
    pub mosi_pin: u8,
    prev_cs: bool,
    prev_sclk: bool,
    bit_idx: u8,
    byte_idx: usize,
    tx_shift: u8,
    rx_shift: u8,
    cmd_reg: u8,
    is_read: bool,
    pub fifo_samples: Vec<[i16; 3]>,
    pub fifo_cursor: usize,
    pub miso_level: bool,
}

impl VirtualLis2dw {
    pub fn new(cs_pin: u8, sclk_pin: u8, miso_pin: u8, mosi_pin: u8) -> Self {
        Self {
            cs_pin,
            sclk_pin,
            miso_pin,
            mosi_pin,
            prev_cs: true,
            prev_sclk: true,
            bit_idx: 0,
            byte_idx: 0,
            tx_shift: 0xFF,
            rx_shift: 0,
            cmd_reg: 0,
            is_read: false,
            fifo_samples: vec![[120, -240, 4096], [124, -236, 4100], [128, -232, 4104]],
            fifo_cursor: 0,
            miso_level: false,
        }
    }

    fn next_read_byte(&mut self) -> u8 {
        match self.cmd_reg {
            0x0F => 0x44, // WHO_AM_I
            0x2F => {
                // FIFO_SAMPLES
                let rem = self.fifo_samples.len().saturating_sub(self.fifo_cursor).min(31);
                rem as u8
            }
            0x28 => {
                // OUT_X_L..OUT_Z_H (6 bytes per sample)
                let off = self.byte_idx.saturating_sub(1);
                let sample_off = off % 6;
                let s = self
                    .fifo_samples
                    .get(self.fifo_cursor)
                    .copied()
                    .unwrap_or([0, 0, 4096]);
                let bytes = [
                    s[0].to_le_bytes()[0],
                    s[0].to_le_bytes()[1],
                    s[1].to_le_bytes()[0],
                    s[1].to_le_bytes()[1],
                    s[2].to_le_bytes()[0],
                    s[2].to_le_bytes()[1],
                ];
                if sample_off == 5 && self.fifo_cursor < self.fifo_samples.len() {
                    self.fifo_cursor += 1;
                }
                bytes[sample_off]
            }
            _ => 0x00,
        }
    }

    /// SPI mode 3 (`CPOL=1`, `CPHA=1`): data shifted on falling SCLK, sampled on rising SCLK.
    pub fn on_pins(&mut self, cs: bool, sclk: bool, mosi: bool) {
        if cs {
            self.prev_cs = true;
            self.prev_sclk = sclk;
            self.bit_idx = 0;
            self.byte_idx = 0;
            return;
        }
        if self.prev_cs && !cs {
            self.prev_cs = false;
            self.bit_idx = 0;
            self.byte_idx = 0;
            self.rx_shift = 0;
            self.tx_shift = 0xFF;
            self.prev_sclk = sclk;
            return;
        }
        if self.prev_sclk && !sclk {
            // Falling edge: drive MISO with MSB of tx_shift
            self.miso_level = (self.tx_shift & 0x80) != 0;
        } else if !self.prev_sclk && sclk {
            // Rising edge: sample MOSI
            self.rx_shift = (self.rx_shift << 1) | (mosi as u8);
            self.tx_shift <<= 1;
            self.bit_idx += 1;
            if self.bit_idx == 8 {
                self.bit_idx = 0;
                if self.byte_idx == 0 {
                    self.is_read = (self.rx_shift & 0x80) != 0;
                    self.cmd_reg = self.rx_shift & 0x3F;
                }
                self.byte_idx += 1;
                if self.is_read {
                    self.tx_shift = self.next_read_byte();
                } else {
                    self.tx_shift = 0x00;
                }
                self.rx_shift = 0;
            }
        }
        self.prev_sclk = sclk;
    }
}

/// Virtual single-wire half-duplex `TMC2208` UART slave (`PC1` on K2 `F021`).
pub struct VirtualTmcUart {
    pub pin: u8,
    pub bit_time: u32,
    pub reply_bytes: Vec<u8>,
    pub tx_captured: Vec<u8>,
    // Simple state machine: watches transitions while pin is output, then replays `reply_bytes`
    // starting right after pin switches to input!
    was_output: bool,
    last_tx_level: bool,
    tx_start_tick: u32,
    tx_active: bool,
    rx_start_tick: u32,
    rx_active: bool,
    rx_bits: Vec<bool>,
}

impl VirtualTmcUart {
    pub fn new(pin: u8, bit_time: u32, reply_bytes: Vec<u8>) -> Self {
        let mut rx_bits = Vec::new();
        // 2 idle HIGH bits before start bit
        rx_bits.push(true);
        rx_bits.push(true);
        for &b in &reply_bytes {
            rx_bits.push(false); // start bit
            for bit in 0..8 {
                rx_bits.push(((b >> bit) & 1) != 0);
            }
            rx_bits.push(true); // stop bit
        }
        Self {
            pin,
            bit_time,
            reply_bytes,
            tx_captured: Vec::new(),
            was_output: false,
            last_tx_level: true,
            tx_start_tick: 0,
            tx_active: false,
            rx_start_tick: 0,
            rx_active: false,
            rx_bits,
        }
    }

    pub fn on_pin_mode(&mut self, is_output: bool, out_level: bool, now: u32) {
        if self.was_output && !is_output {
            // MCU released bus to listen for TMC2208 reply!
            self.rx_active = true;
            self.rx_start_tick = now;
            self.tx_active = false;
        } else if !self.was_output && is_output {
            self.rx_active = false;
            self.last_tx_level = out_level;
            self.tx_start_tick = now;
            self.tx_active = true;
        }
        self.was_output = is_output;
    }

    pub fn sample_input(&self, now: u32) -> bool {
        if !self.rx_active || self.bit_time == 0 {
            return true;
        }
        let elapsed = now.wrapping_sub(self.rx_start_tick);
        let idx = (elapsed / self.bit_time) as usize;
        self.rx_bits.get(idx).copied().unwrap_or(true)
    }
}

/// Virtual fan tachometer square wave driven by `DWT->CYCCNT`.
pub struct VirtualFanTach {
    pub pin: u8,
    pub half_period_ticks: u32,
}

/// Virtual Z-align optical endstop with real directional Z position:
/// starts at `z_pos > 0` (untriggered), decrements on each `step_pin` edge when `dir_pin != up_high`,
/// increments when `dir_pin == up_high`, and triggers whenever `z_pos <= 0` (releasing on rise!).
pub struct VirtualZEndstop {
    pub step_pin: u8,
    pub dir_pin: u8,
    pub up_high: bool,
    pub endstop_pin: u8,
    pub z_pos: i32,
    pub active_low: bool,
    prev_step: bool,
}

impl VirtualZEndstop {
    pub fn new(step_pin: u8, dir_pin: u8, up_high: bool, endstop_pin: u8, initial_steps: i32, active_low: bool) -> Self {
        Self {
            step_pin,
            dir_pin,
            up_high,
            endstop_pin,
            z_pos: initial_steps,
            active_low,
            prev_step: false,
        }
    }
}

#[derive(Default, Clone)]
pub struct GpioPort {
    pub ctl0: u32,
    pub ctl1: u32,
    pub octl: u32,
    pub ext_in_mask: u16,
    pub ext_in_val: u16,
    pub rising_edges: [u32; 16],
    pub falling_edges: [u32; 16],
}

impl GpioPort {
    pub fn pin_is_output(&self, bit: u8) -> bool {
        let ctl = if bit < 8 { self.ctl0 } else { self.ctl1 };
        let mode4 = (ctl >> (((bit & 7) as u32) * 4)) & 0xF;
        (mode4 & 0x3) != 0
    }

    pub fn write_octl(&mut self, new_octl: u32) {
        let prev = self.octl & 0xFFFF;
        let next = new_octl & 0xFFFF;
        let diff = prev ^ next;
        for b in 0..16usize {
            let m = 1u32 << b;
            if (diff & m) != 0 {
                if (next & m) != 0 {
                    self.rising_edges[b] += 1;
                } else {
                    self.falling_edges[b] += 1;
                }
            }
        }
        self.octl = next;
    }
}

pub struct Gd32F303Soc {
    pub target: McuTarget,
    pub flash: Vec<u8>,
    pub sram: Vec<u8>,

    // RCU / PMU / AFIO
    pub rcu_ctl: u32,
    pub rcu_cfg0: u32,
    pub rcu_apb2en: u32,
    pub rcu_apb1en: u32,
    pub rcu_rstsck: u32,
    pub pmu_ctl: u32,
    pub pmu_cs: u32,
    pub afio_pcf0: u32,

    // GPIOA..D (ports 0..4)
    pub gpio: [GpioPort; 4],

    // USART2 (host Klipper link, IRQ 38 = Exception 54)
    pub usart2_ctl0: u32,
    pub usart2_ctl1: u32,
    pub usart2_ctl2: u32,
    pub usart2_baud: u32,
    pub host_to_mcu: VecDeque<u8>,
    pub mcu_to_host: VecDeque<u8>,

    // USART3 (nozzle_mcu <-> 022 extruder bridge)
    pub usart3_ctl0: u32,
    pub usart3_ctl1: u32,
    pub usart3_ctl2: u32,
    pub usart3_baud: u32,
    pub aux_tx: VecDeque<u8>,
    pub aux_rx: VecDeque<u8>,

    // ADC1
    pub adc_stat: u32,
    pub adc_ctl0: u32,
    pub adc_ctl1: u32,
    pub adc_rsq2: u32,
    pub adc_rdata: u32,
    pub adc_channels: [u16; 18],

    // IWDG
    pub iwdg_unlocked: bool,
    pub iwdg_psc: u32,
    pub iwdg_rld: u32,
    pub iwdg_armed: bool,
    pub iwdg_feeds: u32,
    pub iwdg_countdown_cycles: u64,
    pub iwdg_reset_triggered: bool,

    // Cortex-M4 SCS: CoreDebug, DWT, SysTick, NVIC, SCB
    pub demcr: u32,
    pub dwt_ctrl: u32,
    pub dwt_cyccnt: u32,
    pub systick_ctrl: u32,
    pub systick_load: u32,
    pub systick_val: u32,
    pub systick_pending: bool,
    pub nvic_iser: [u32; 8],
    pub nvic_ispr: [u32; 8],
    pub nvic_ip: [u8; 240],
    pub scb_vtor: u32,
    pub scb_shpr: [u8; 12],
    pub scb_aircr: u32,
    pub reset_requested: bool,

    // Virtual attached peripherals
    pub cs1237: Option<VirtualCs1237>,
    pub lis2dw: Option<VirtualLis2dw>,
    pub tmcuart: Option<VirtualTmcUart>,
    pub fan_tachs: Vec<VirtualFanTach>,
    pub z_endstops: Vec<VirtualZEndstop>,
    pub fault_trap_hits: u32,
}

impl Gd32F303Soc {
    pub fn new(target: McuTarget) -> Self {
        let sram_len = match target {
            McuTarget::Mcu0 => 64 * 1024,
            McuTarget::Noz0 => 32 * 1024,
        };
        let mut adc_channels = [2048u16; 18];
        adc_channels[16] = 1750; // Internal temperature sensor
        Self {
            target,
            flash: vec![0xFFu8; FLASH_LEN],
            sram: vec![0u8; sram_len],
            // Reset state simulates bootloader handoff (IRC8M ready + stale NVIC/USART2 state!)
            rcu_ctl: 0x0000_0083, // IRC8MEN | IRC8MSTB
            rcu_cfg0: 0,
            rcu_apb2en: 0,
            rcu_apb1en: 0,
            rcu_rstsck: 0x0400_0000, // EPRSTF (external pin reset)
            pmu_ctl: 0,
            pmu_cs: 0,
            afio_pcf0: 0,
            gpio: Default::default(),
            usart2_ctl0: 0x202C, // Bootloader leaves USART2 enabled!
            usart2_ctl1: 0,
            usart2_ctl2: 0,
            usart2_baud: 0x0104,
            host_to_mcu: VecDeque::new(),
            mcu_to_host: VecDeque::new(),
            usart3_ctl0: 0,
            usart3_ctl1: 0,
            usart3_ctl2: 0,
            usart3_baud: 0,
            aux_tx: VecDeque::new(),
            aux_rx: VecDeque::new(),
            adc_stat: 0,
            adc_ctl0: 0,
            adc_ctl1: 0,
            adc_rsq2: 0,
            adc_rdata: 0,
            adc_channels,
            iwdg_unlocked: false,
            iwdg_psc: 0,
            iwdg_rld: 0x0FFF,
            iwdg_armed: false,
            iwdg_feeds: 0,
            iwdg_countdown_cycles: 60_000_000,
            iwdg_reset_triggered: false,
            demcr: 0,
            dwt_ctrl: 0,
            dwt_cyccnt: 0,
            systick_ctrl: 0x07, // Bootloader leaves SysTick running!
            systick_load: 120_000,
            systick_val: 500,
            systick_pending: true, // Stale pending SysTick from bootloader!
            nvic_iser: [0, 1 << 6, 0, 0, 0, 0, 0, 0], // Stale enabled USART2 IRQ 38!
            nvic_ispr: [0, 1 << 6, 0, 0, 0, 0, 0, 0],
            nvic_ip: [0; 240],
            scb_vtor: 0x0800_0000, // Bootloader VTOR!
            scb_shpr: [0; 12],
            scb_aircr: 0xFA05_0000,
            reset_requested: false,
            cs1237: None,
            lis2dw: None,
            tmcuart: None,
            fan_tachs: Vec::new(),
            z_endstops: Vec::new(),
            fault_trap_hits: 0,
        }
    }

    pub fn load_flash(&mut self, bin: &[u8]) {
        self.flash.fill(0xFF);
        let n = bin.len().min(self.flash.len());
        self.flash[..n].copy_from_slice(&bin[..n]);
    }

    pub fn reset_peripherals_for_app_boot(&mut self) {
        let flash = std::mem::take(&mut self.flash);
        let cs = self.cs1237.take();
        let lis = self.lis2dw.take();
        let tmc = self.tmcuart.take();
        let fans = std::mem::take(&mut self.fan_tachs);
        let zends = std::mem::take(&mut self.z_endstops);
        let adc = self.adc_channels;
        let saved_rstsck = self.rcu_rstsck;
        *self = Self::new(self.target);
        self.flash = flash;
        self.cs1237 = cs;
        self.lis2dw = lis;
        self.tmcuart = tmc;
        self.fan_tachs = fans;
        self.z_endstops = zends;
        self.adc_channels = adc;
        self.rcu_rstsck = saved_rstsck;
    }

    fn iwdg_reload_cycles(&self) -> u64 {
        // IRC40K = 40 kHz, SYSCLK = 120 MHz -> 3,000 SYSCLK cycles per IRC40K tick.
        let div = 4u64 << (self.iwdg_psc & 0x7).min(6);
        let ticks = (self.iwdg_rld as u64 & 0x0FFF) + 1;
        div.saturating_mul(ticks).saturating_mul(3_000)
    }

    pub fn pll_120mhz_locked(&self) -> bool {
        let pll_on = (self.rcu_ctl & (1 << 24)) != 0 && (self.rcu_ctl & (1 << 25)) != 0;
        let hxtal_on = (self.rcu_ctl & (1 << 16)) != 0 && (self.rcu_ctl & (1 << 17)) != 0;
        let scss_pll = (self.rcu_cfg0 & 0x0C) == 0x08;
        let pllsel_hxtal = (self.rcu_cfg0 & (1 << 16)) != 0;
        let predv0_div2 = (self.rcu_cfg0 & (1 << 17)) != 0;
        let pllmf_30 = (self.rcu_cfg0 & 0x083C_0000) == 0x0834_0000;
        pll_on && hxtal_on && scss_pll && pllsel_hxtal && predv0_div2 && pllmf_30
    }

    pub fn pmu_high_drive_active(&self) -> bool {
        (self.pmu_ctl & 0x0003_C000) == 0x0003_C000 && (self.pmu_cs & 0x0003_0000) == 0x0003_0000
    }

    pub fn swj_jtag_disabled_swd_enabled(&self) -> bool {
        (self.afio_pcf0 & 0x0700_0000) == 0x0200_0000
    }

    pub fn dwt_cyccnt_active(&self) -> bool {
        (self.demcr & (1 << 24)) != 0 && (self.dwt_ctrl & 1) != 0
    }

    pub fn gpio_octl(&self, pin: u8) -> bool {
        let p = (pin >> 4) as usize;
        let b = (pin & 0xF) as u32;
        (self.gpio[p].octl & (1 << b)) != 0
    }

    pub fn gpio_istat(&self, pin: u8) -> bool {
        let p = (pin >> 4) as usize;
        let b = pin & 0xF;
        (self.read_gpio_istat(p) & (1 << b)) != 0
    }

    pub fn gpio_rising_edges(&self, pin: u8) -> u32 {
        self.gpio[(pin >> 4) as usize].rising_edges[(pin & 0xF) as usize]
    }

    pub fn gpio_total_edges(&self, pin: u8) -> u32 {
        let g = &self.gpio[(pin >> 4) as usize];
        g.rising_edges[(pin & 0xF) as usize] + g.falling_edges[(pin & 0xF) as usize]
    }

    pub fn set_ext_input(&mut self, pin: u8, high: bool) {
        let p = (pin >> 4) as usize;
        let m = 1u16 << (pin & 0xF);
        self.gpio[p].ext_in_mask |= m;
        if high {
            self.gpio[p].ext_in_val |= m;
        } else {
            self.gpio[p].ext_in_val &= !m;
        }
    }

    pub fn clear_ext_input(&mut self, pin: u8) {
        let p = (pin >> 4) as usize;
        let m = 1u16 << (pin & 0xF);
        self.gpio[p].ext_in_mask &= !m;
    }

    fn read_gpio_istat(&self, port: usize) -> u32 {
        let g = &self.gpio[port];
        let mut v = 0u32;
        for b in 0..16u8 {
            let pin = ((port as u8) << 4) | b;
            let bit_val = if g.pin_is_output(b) {
                (g.octl & (1 << b)) != 0
            } else if let Some(cs) = &self.cs1237 {
                if pin == cs.sdo_pin {
                    cs.sdo_level
                } else {
                    self.read_external_pin(port, b, pin)
                }
            } else {
                self.read_external_pin(port, b, pin)
            };
            if bit_val {
                v |= 1 << b;
            }
        }
        v
    }

    fn read_external_pin(&self, port: usize, b: u8, pin: u8) -> bool {
        if let Some(lis) = &self.lis2dw {
            if pin == lis.miso_pin {
                return lis.miso_level;
            }
        }
        if let Some(tmc) = &self.tmcuart {
            if pin == tmc.pin {
                return tmc.sample_input(self.dwt_cyccnt);
            }
        }
        for ft in &self.fan_tachs {
            if pin == ft.pin && ft.half_period_ticks > 0 {
                return ((self.dwt_cyccnt / ft.half_period_ticks) & 1) != 0;
            }
        }
        for ze in &self.z_endstops {
            if pin == ze.endstop_pin {
                let triggered = ze.z_pos <= 0;
                return if ze.active_low { !triggered } else { triggered };
            }
        }
        let g = &self.gpio[port];
        let m = 1u16 << b;
        if (g.ext_in_mask & m) != 0 {
            (g.ext_in_val & m) != 0
        } else {
            // Pull-up/pull-down defaults to OCTL when configured as pull input
            (g.octl & (1 << b)) != 0
        }
    }

    fn sync_virtual_gpio_devices(&mut self) {
        if let Some(mut cs) = self.cs1237.take() {
            let clk = self.gpio_octl(cs.clk_pin);
            let sdo_out = self.gpio_octl(cs.sdo_pin);
            let sdo_is_out = self.gpio[(cs.sdo_pin >> 4) as usize].pin_is_output(cs.sdo_pin & 0xF);
            cs.on_pin_change(clk, sdo_out, sdo_is_out, self.dwt_cyccnt);
            self.cs1237 = Some(cs);
        }
        if let Some(mut lis) = self.lis2dw.take() {
            let cs = self.gpio_octl(lis.cs_pin);
            let sclk = self.gpio_octl(lis.sclk_pin);
            let mosi = self.gpio_octl(lis.mosi_pin);
            lis.on_pins(cs, sclk, mosi);
            self.lis2dw = Some(lis);
        }
        if let Some(mut tmc) = self.tmcuart.take() {
            let is_out = self.gpio[(tmc.pin >> 4) as usize].pin_is_output(tmc.pin & 0xF);
            let out_lvl = self.gpio_octl(tmc.pin);
            tmc.on_pin_mode(is_out, out_lvl, self.dwt_cyccnt);
            self.tmcuart = Some(tmc);
        }
        let mut zends = std::mem::take(&mut self.z_endstops);
        for ze in &mut zends {
            let cur_step = self.gpio_octl(ze.step_pin);
            if cur_step != ze.prev_step {
                ze.prev_step = cur_step;
                let going_up = self.gpio_octl(ze.dir_pin) == ze.up_high;
                if going_up {
                    ze.z_pos += 1;
                } else {
                    ze.z_pos -= 1;
                }
            }
        }
        self.z_endstops = zends;
    }

    fn usart2_stat(&self) -> u32 {
        let mut s = 0x00C0u32; // TXE | TC always ready in virtual UART
        if !self.host_to_mcu.is_empty() {
            s |= 0x0020; // RXNE
        }
        s
    }

    fn usart3_stat(&self) -> u32 {
        let mut s = 0x00C0u32; // TXE | TC
        if !self.aux_rx.is_empty() {
            s |= 0x0020; // RXNE
        }
        s
    }

    fn usart2_irq_asserted(&self) -> bool {
        let en = (self.usart2_ctl0 & (1 << 13)) != 0;
        let rx_irq = (self.usart2_ctl0 & (1 << 5)) != 0 && !self.host_to_mcu.is_empty();
        let tx_irq = (self.usart2_ctl0 & (1 << 7)) != 0;
        en && (rx_irq || tx_irq)
    }

    fn mmio_read32(&mut self, addr: u32) -> Result<u32, BusFault> {
        if (0x4002_2000..=0x4002_2FFF).contains(&addr) {
            return Err(BusFault::ForbiddenFmc(addr));
        }
        if self.target == McuTarget::Mcu0 && (0x4000_4800..=0x4000_4BFF).contains(&addr) {
            return Err(BusFault::ForbiddenUsart3(addr));
        }
        let val = match addr {
            // RCU
            0x4002_1000 => self.rcu_ctl,
            0x4002_1004 => self.rcu_cfg0,
            0x4002_1018 => self.rcu_apb2en,
            0x4002_101C => self.rcu_apb1en,
            0x4002_1024 => self.rcu_rstsck, // RCU_RSTSCK
            // PMU
            0x4000_7000 => self.pmu_ctl,
            0x4000_7004 => self.pmu_cs,
            // AFIO
            0x4001_0004 => self.afio_pcf0,
            // IWDG
            0x4000_3000 => 0,
            0x4000_3004 => self.iwdg_psc,
            0x4000_3008 => self.iwdg_rld,
            0x4000_300C => 0, // STAT: always ready
            // GPIOA..D
            0x4001_0800..=0x4001_17FF => {
                let port = ((addr - 0x4001_0800) / 0x400) as usize;
                let off = (addr - 0x4001_0800) % 0x400;
                match off {
                    0x00 => self.gpio[port].ctl0,
                    0x04 => self.gpio[port].ctl1,
                    0x08 => self.read_gpio_istat(port),
                    0x0C => self.gpio[port].octl,
                    _ => 0,
                }
            }
            // USART2
            0x4000_4400 => self.usart2_stat(),
            0x4000_4404 => self.host_to_mcu.pop_front().unwrap_or(0) as u32,
            0x4000_4408 => self.usart2_baud,
            0x4000_440C => self.usart2_ctl0,
            0x4000_4410 => self.usart2_ctl1,
            0x4000_4414 => self.usart2_ctl2,
            // USART3 (Noz0 only)
            0x4000_4800 => self.usart3_stat(),
            0x4000_4804 => self.aux_rx.pop_front().unwrap_or(0) as u32,
            0x4000_4808 => self.usart3_baud,
            0x4000_480C => self.usart3_ctl0,
            0x4000_4810 => self.usart3_ctl1,
            0x4000_4814 => self.usart3_ctl2,
            // ADC1
            0x4001_2400 => self.adc_stat,
            0x4001_2404 => self.adc_ctl0,
            0x4001_2408 => self.adc_ctl1,
            0x4001_2434 => self.adc_rsq2,
            0x4001_244C => {
                self.adc_stat &= !0x02;
                self.adc_rdata
            }
            // CoreDebug / DWT
            0xE000_EDFC => self.demcr,
            0xE000_1000 => self.dwt_ctrl,
            0xE000_1004 => self.dwt_cyccnt,
            // SysTick
            0xE000_E010 => self.systick_ctrl,
            0xE000_E014 => self.systick_load,
            0xE000_E018 => self.systick_val,
            // NVIC
            0xE000_E100..=0xE000_E11F => self.nvic_iser[((addr - 0xE000_E100) / 4) as usize],
            0xE000_E180..=0xE000_E19F => self.nvic_iser[((addr - 0xE000_E180) / 4) as usize],
            0xE000_E200..=0xE000_E21F => self.nvic_ispr[((addr - 0xE000_E200) / 4) as usize],
            0xE000_E280..=0xE000_E29F => self.nvic_ispr[((addr - 0xE000_E280) / 4) as usize],
            0xE000_E400..=0xE000_E4EF => {
                let i = (addr - 0xE000_E400) as usize;
                u32::from_le_bytes([
                    self.nvic_ip[i],
                    self.nvic_ip[i + 1],
                    self.nvic_ip[i + 2],
                    self.nvic_ip[i + 3],
                ])
            }
            // SCB
            0xE000_ED04 => if self.systick_pending { 1 << 26 } else { 0 },
            0xE000_ED08 => self.scb_vtor,
            0xE000_ED0C => self.scb_aircr,
            0xE000_ED18..=0xE000_ED23 => {
                let i = (addr - 0xE000_ED18) as usize;
                u32::from_le_bytes([
                    self.scb_shpr[i],
                    self.scb_shpr[i + 1],
                    self.scb_shpr[i + 2],
                    self.scb_shpr[i + 3],
                ])
            }
            0xE000_ED28 | 0xE000_ED2C => 0, // SCB_CFSR / SCB_HFSR
            _ => return Err(BusFault::UnmappedRead(addr)),
        };
        Ok(val)
    }

    fn mmio_write32(&mut self, addr: u32, val: u32) -> Result<(), BusFault> {
        if (0x4002_2000..=0x4002_2FFF).contains(&addr) {
            return Err(BusFault::ForbiddenFmc(addr));
        }
        if self.target == McuTarget::Mcu0 && (0x4000_4800..=0x4000_4BFF).contains(&addr) {
            return Err(BusFault::ForbiddenUsart3(addr));
        }
        match addr {
            // RCU
            0x4002_1000 => {
                let mut v = val & !((1 << 1) | (1 << 17) | (1 << 25));
                if (v & (1 << 0)) != 0 { v |= 1 << 1; }   // IRC8MSTB
                if (v & (1 << 16)) != 0 { v |= 1 << 17; } // HXTALSTB
                if (v & (1 << 24)) != 0 { v |= 1 << 25; } // PLLSTB
                self.rcu_ctl = v;
            }
            0x4002_1004 => {
                let scs = val & 0x3;
                self.rcu_cfg0 = (val & !0x0C) | (scs << 2); // SCSS mirrors SCS immediately
            }
            0x4002_1018 => self.rcu_apb2en = val,
            0x4002_101C => self.rcu_apb1en = val,
            0x4002_1024 => {
                if (val & (1 << 24)) != 0 {
                    // RSTFC clears reset flags (bits 26..31)
                    self.rcu_rstsck &= 0x03FF_FFFF;
                }
            }
            // PMU
            0x4000_7000 => {
                self.pmu_ctl = val;
                if (val & (1 << 16)) != 0 {
                    self.pmu_cs |= 1 << 16; // HDRF
                }
                if (val & (1 << 17)) != 0 {
                    self.pmu_cs |= 1 << 17; // HDSRF
                }
            }
            0x4000_7004 => self.pmu_cs = (self.pmu_cs & 0x0003_0000) | (val & !0x0003_0000),
            // AFIO
            0x4001_0004 => self.afio_pcf0 = val,
            // IWDG
            0x4000_3000 => match val & 0xFFFF {
                0x5555 => self.iwdg_unlocked = true,
                0xAAAA => {
                    self.iwdg_feeds += 1;
                    self.iwdg_countdown_cycles = self.iwdg_reload_cycles();
                }
                0xCCCC => {
                    self.iwdg_armed = true;
                    self.iwdg_countdown_cycles = self.iwdg_reload_cycles();
                }
                _ => {}
            },
            0x4000_3004 => {
                if self.iwdg_unlocked {
                    self.iwdg_psc = val & 0x7;
                }
            }
            0x4000_3008 => {
                if self.iwdg_unlocked {
                    self.iwdg_rld = val & 0x0FFF;
                }
            }
            // GPIOA..D
            0x4001_0800..=0x4001_17FF => {
                let port = ((addr - 0x4001_0800) / 0x400) as usize;
                let off = (addr - 0x4001_0800) % 0x400;
                match off {
                    0x00 => self.gpio[port].ctl0 = val,
                    0x04 => self.gpio[port].ctl1 = val,
                    0x0C => self.gpio[port].write_octl(val),
                    0x10 => {
                        let cur = self.gpio[port].octl;
                        let next = (cur & !(val >> 16)) | (val & 0xFFFF);
                        self.gpio[port].write_octl(next);
                    }
                    0x14 => {
                        let cur = self.gpio[port].octl;
                        self.gpio[port].write_octl(cur & !(val & 0xFFFF));
                    }
                    _ => {}
                }
                self.sync_virtual_gpio_devices();
            }
            // USART2
            0x4000_4400 => {}
            0x4000_4404 => self.mcu_to_host.push_back((val & 0xFF) as u8),
            0x4000_4408 => self.usart2_baud = val,
            0x4000_440C => self.usart2_ctl0 = val,
            0x4000_4410 => self.usart2_ctl1 = val,
            0x4000_4414 => self.usart2_ctl2 = val,
            // USART3 (Noz0 only)
            0x4000_4800 => {}
            0x4000_4804 => self.aux_tx.push_back((val & 0xFF) as u8),
            0x4000_4808 => self.usart3_baud = val,
            0x4000_480C => self.usart3_ctl0 = val,
            0x4000_4810 => self.usart3_ctl1 = val,
            0x4000_4814 => self.usart3_ctl2 = val,
            // ADC1
            0x4001_2400 => self.adc_stat = val,
            0x4001_2404 => self.adc_ctl0 = val,
            0x4001_2408 => {
                // RSTCLB (bit 3) & CLB (bit 2) complete immediately; SWSTART (bit 22) samples channel!
                let mut v = val & !((1 << 3) | (1 << 2) | (1 << 22));
                if (val & (1 << 22)) != 0 {
                    let ch = (self.adc_rsq2 & 0x1F) as usize;
                    self.adc_rdata = *self.adc_channels.get(ch).unwrap_or(&0) as u32;
                    self.adc_stat |= 0x02; // EOC
                }
                self.adc_ctl1 = v;
                let _ = &mut v;
            }
            0x4001_240C | 0x4001_2410 | 0x4001_242C => {}
            0x4001_2434 => self.adc_rsq2 = val,
            // CoreDebug / DWT
            0xE000_EDFC => self.demcr = val,
            0xE000_1000 => self.dwt_ctrl = val,
            0xE000_1004 => self.dwt_cyccnt = val,
            // SysTick
            0xE000_E010 => self.systick_ctrl = val & 0x7,
            0xE000_E014 => self.systick_load = val & 0x00FF_FFFF,
            0xE000_E018 => self.systick_val = 0,
            // NVIC
            0xE000_E100..=0xE000_E11F => self.nvic_iser[((addr - 0xE000_E100) / 4) as usize] |= val,
            0xE000_E180..=0xE000_E19F => self.nvic_iser[((addr - 0xE000_E180) / 4) as usize] &= !val,
            0xE000_E200..=0xE000_E21F => self.nvic_ispr[((addr - 0xE000_E200) / 4) as usize] |= val,
            0xE000_E280..=0xE000_E29F => self.nvic_ispr[((addr - 0xE000_E280) / 4) as usize] &= !val,
            0xE000_E400..=0xE000_E4EF => {
                let i = (addr - 0xE000_E400) as usize;
                let b = val.to_le_bytes();
                self.nvic_ip[i..i + 4].copy_from_slice(&b);
            }
            // SCB
            0xE000_ED04 => {
                if (val & (1 << 25)) != 0 {
                    self.systick_pending = false;
                }
            }
            0xE000_ED08 => self.scb_vtor = val,
            0xE000_ED0C => {
                if (val >> 16) == 0x05FA {
                    self.scb_aircr = val;
                    if (val & 0x04) != 0 {
                        self.rcu_rstsck |= 0x1000_0000; // SWRSTF
                        self.reset_requested = true;
                    }
                }
            }
            0xE000_ED18..=0xE000_ED23 => {
                let i = (addr - 0xE000_ED18) as usize;
                let b = val.to_le_bytes();
                self.scb_shpr[i..i + 4].copy_from_slice(&b);
            }
            _ => return Err(BusFault::UnmappedWrite(addr)),
        }
        Ok(())
    }
}

impl ArmBus for Gd32F303Soc {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault> {
        if addr >= FLASH_BASE && ((addr - FLASH_BASE) as usize) < self.flash.len() {
            return Ok(self.flash[(addr - FLASH_BASE) as usize]);
        }
        if addr >= SRAM_BASE && addr < SRAM_BASE + 0x0010_0000 {
            let off = (addr - SRAM_BASE) as usize;
            return self.sram.get(off).copied().ok_or(BusFault::SramOverflow(addr));
        }
        if (0xE000_E400..=0xE000_E4EF).contains(&addr) {
            return Ok(self.nvic_ip[(addr - 0xE000_E400) as usize]);
        }
        if (0xE000_ED18..=0xE000_ED23).contains(&addr) {
            return Ok(self.scb_shpr[(addr - 0xE000_ED18) as usize]);
        }
        let w = self.mmio_read32(addr & !3)?;
        Ok(((w >> ((addr & 3) * 8)) & 0xFF) as u8)
    }

    fn read_u16(&mut self, addr: u32) -> Result<u16, BusFault> {
        if addr >= FLASH_BASE && ((addr - FLASH_BASE) as usize) + 1 < self.flash.len() {
            let off = (addr - FLASH_BASE) as usize;
            return Ok(u16::from_le_bytes([self.flash[off], self.flash[off + 1]]));
        }
        if addr >= SRAM_BASE && addr < SRAM_BASE + 0x0010_0000 {
            let off = (addr - SRAM_BASE) as usize;
            if off + 1 >= self.sram.len() {
                return Err(BusFault::SramOverflow(addr));
            }
            return Ok(u16::from_le_bytes([self.sram[off], self.sram[off + 1]]));
        }
        let w = self.mmio_read32(addr & !3)?;
        Ok(((w >> ((addr & 2) * 8)) & 0xFFFF) as u16)
    }

    fn read_u32(&mut self, addr: u32) -> Result<u32, BusFault> {
        if addr >= FLASH_BASE && ((addr - FLASH_BASE) as usize) + 3 < self.flash.len() {
            let off = (addr - FLASH_BASE) as usize;
            return Ok(u32::from_le_bytes([
                self.flash[off],
                self.flash[off + 1],
                self.flash[off + 2],
                self.flash[off + 3],
            ]));
        }
        if addr >= SRAM_BASE && addr < SRAM_BASE + 0x0010_0000 {
            let off = (addr - SRAM_BASE) as usize;
            if off + 3 >= self.sram.len() {
                return Err(BusFault::SramOverflow(addr));
            }
            return Ok(u32::from_le_bytes([
                self.sram[off],
                self.sram[off + 1],
                self.sram[off + 2],
                self.sram[off + 3],
            ]));
        }
        self.mmio_read32(addr)
    }

    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault> {
        if addr >= SRAM_BASE && addr < SRAM_BASE + 0x0010_0000 {
            let off = (addr - SRAM_BASE) as usize;
            let slot = self.sram.get_mut(off).ok_or(BusFault::SramOverflow(addr))?;
            *slot = val;
            return Ok(());
        }
        if (0xE000_E400..=0xE000_E4EF).contains(&addr) {
            self.nvic_ip[(addr - 0xE000_E400) as usize] = val;
            return Ok(());
        }
        if (0xE000_ED18..=0xE000_ED23).contains(&addr) {
            self.scb_shpr[(addr - 0xE000_ED18) as usize] = val;
            return Ok(());
        }
        self.mmio_write32(addr & !3, val as u32)
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault> {
        if addr >= SRAM_BASE && addr < SRAM_BASE + 0x0010_0000 {
            let off = (addr - SRAM_BASE) as usize;
            if off + 1 >= self.sram.len() {
                return Err(BusFault::SramOverflow(addr));
            }
            self.sram[off..off + 2].copy_from_slice(&val.to_le_bytes());
            return Ok(());
        }
        self.mmio_write32(addr & !3, val as u32)
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault> {
        if addr >= SRAM_BASE && addr < SRAM_BASE + 0x0010_0000 {
            let off = (addr - SRAM_BASE) as usize;
            if off + 3 >= self.sram.len() {
                return Err(BusFault::SramOverflow(addr));
            }
            self.sram[off..off + 4].copy_from_slice(&val.to_le_bytes());
            return Ok(());
        }
        self.mmio_write32(addr, val)
    }

    fn vtor(&self) -> u32 {
        self.scb_vtor
    }

    fn tick_cycles(&mut self, cycles: u32) {
        if self.dwt_cyccnt_active() {
            self.dwt_cyccnt = self.dwt_cyccnt.wrapping_add(cycles);
        }
        if self.iwdg_armed && !self.reset_requested {
            if (cycles as u64) >= self.iwdg_countdown_cycles {
                self.iwdg_countdown_cycles = 0;
                self.iwdg_reset_triggered = true;
                self.rcu_rstsck |= 0x2000_0000; // FWDGTRSTF
                self.reset_requested = true;
            } else {
                self.iwdg_countdown_cycles -= cycles as u64;
            }
        }
        if (self.systick_ctrl & 1) != 0 && self.systick_load > 0 {
            if self.systick_val == 0 {
                self.systick_val = self.systick_load;
            }
            if cycles >= self.systick_val {
                let rem = cycles - self.systick_val;
                self.systick_val = self.systick_load.saturating_sub(rem % self.systick_load.max(1));
                if (self.systick_ctrl & 2) != 0 {
                    self.systick_pending = true;
                }
            } else {
                self.systick_val -= cycles;
            }
        }
    }

    fn take_pending_exception(
        &mut self,
        current_ipsr: u32,
        primask: u32,
        basepri: u32,
    ) -> Option<u32> {
        if (primask & 1) != 0 {
            return None;
        }
        let cur_prio: u16 = match current_ipsr {
            0 => 256,
            15 => self.scb_shpr[11] as u16,
            54 => self.nvic_ip[38] as u16,
            _ => 0,
        };
        let eff_prio = if (basepri & 0xFF) != 0 {
            cur_prio.min((basepri & 0xFF) as u16)
        } else {
            cur_prio
        };

        // Check USART2 (IRQ 38 = Exception 54, word 1 bit 6)
        let usart2_enabled = (self.nvic_iser[1] & (1 << 6)) != 0;
        let usart2_pend = usart2_enabled && (self.usart2_irq_asserted() || (self.nvic_ispr[1] & (1 << 6)) != 0);
        let usart2_prio = self.nvic_ip[38] as u16;

        // Check SysTick (Exception 15)
        let systick_pend = self.systick_pending;
        let systick_prio = self.scb_shpr[11] as u16;

        let mut best: Option<(u32, u16)> = None;
        if usart2_pend && usart2_prio < eff_prio {
            best = Some((54, usart2_prio));
        }
        if systick_pend && systick_prio < eff_prio {
            if best.map_or(true, |(_, p)| systick_prio < p) {
                best = Some((15, systick_prio));
            }
        }
        if let Some((exc, _)) = best {
            if exc == 15 {
                self.systick_pending = false;
            } else if exc == 54 {
                self.nvic_ispr[1] &= !(1 << 6);
            }
            return Some(exc);
        }
        None
    }

    fn has_wakeup_irq(&self) -> bool {
        let usart2_enabled = (self.nvic_iser[1] & (1 << 6)) != 0;
        let usart2_pend = usart2_enabled
            && (self.usart2_irq_asserted() || (self.nvic_ispr[1] & (1 << 6)) != 0);
        usart2_pend || self.systick_pending
    }

    fn is_reset_requested(&self) -> bool {
        self.reset_requested
    }
}
