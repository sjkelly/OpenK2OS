#![allow(dead_code)]

use std::collections::VecDeque;

use super::rv32::{BusFault, MemoryBus};

pub const FLASH_SIZE: usize = 256 * 1024;
pub const SRAM_SIZE: usize = 32 * 1024;

pub const APP_FLASH_OFFSET: usize = 0x3000;
pub const FACTORY_ID_FLASH_OFFSET: usize = 0x22B00;
pub const FACTORY_CAL_FLASH_OFFSET: usize = 0x22C00;
pub const BOOTLOADER_MAGIC_SRAM_OFFSET: usize = 0x1EC0;

const FLASH_BASE: u32 = 0x0800_0000;
const SRAM_BASE: u32 = 0x2000_0000;

const TIM3_BASE: u32 = 0x4000_0400;
const IWDG_BASE: u32 = 0x4000_3000;
const USART3_BASE: u32 = 0x4000_4800;
const AFIO_BASE: u32 = 0x4001_0000;
const EXTI_BASE: u32 = 0x4001_0400;
const GPIOA_BASE: u32 = 0x4001_0800;
const GPIOB_BASE: u32 = 0x4001_0C00;
const GPIOC_BASE: u32 = 0x4001_1000;
const GPIOD_BASE: u32 = 0x4001_1400;
const ADC1_BASE: u32 = 0x4001_2400;
const ADC2_BASE: u32 = 0x4001_2800;
const TIM1_BASE: u32 = 0x4001_2C00;
const SPI1_BASE: u32 = 0x4001_3000;
const DMA1_BASE: u32 = 0x4002_0000;
const RCC_BASE: u32 = 0x4002_1000;
const FLASH_R_BASE: u32 = 0x4002_2000;
const PFIC_BASE: u32 = 0xE000_E000;
const STK_BASE: u32 = 0xE000_F000;

const TIM1_PWM_ARR: f32 = 2520.0;

#[derive(Debug, Clone)]
pub struct PlantConfig {
    pub r_shunt_ohm: f32,
    pub amp_gain_v_v: f32,
    pub motor_r_ohm: f32,
    pub motor_l_h: f32,
    pub motor_ke: f32,
    pub elec_offset_counts: f32,
    pub phase_order_invert: bool,
    pub vbus_v: f32,
}

impl PlantConfig {
    pub fn axis_023(elec_offset_counts: f32) -> Self {
        Self {
            r_shunt_ohm: 0.05,
            amp_gain_v_v: 20.0,
            motor_r_ohm: 0.78,
            motor_l_h: 0.0014,
            motor_ke: 0.098676,
            elec_offset_counts,
            phase_order_invert: false,
            vbus_v: 24.5,
        }
    }

    pub fn extruder_022(elec_offset_counts: f32) -> Self {
        Self {
            r_shunt_ohm: 0.02,
            amp_gain_v_v: 20.0,
            motor_r_ohm: 2.00,
            motor_l_h: 0.0016,
            motor_ke: 0.045,
            elec_offset_counts,
            phase_order_invert: true,
            vbus_v: 24.5,
        }
    }
}

pub struct Ch32v303Soc {
    pub flash: Vec<u8>,
    pub sram: Vec<u8>,
    pub ts_cal_word: u32,
    pub uid_words: [u32; 3],
    pub plant: PlantConfig,

    // Plant physical state
    pub ia_a: f32,
    pub ib_a: f32,
    pub theta_mech_rad: f32,
    pub omega_mech_rad_s: f32,
    pub enc_15b: u16,

    // External GPIOB pins
    pub pb4_step_high: bool,
    pub pb5_enable_low: bool,
    pub pb8_dir_high: bool,
    pub pb11_rx_low: bool,

    // Fault/audit instrumentation
    pub flash_ctrl_write_violation: bool,
    pub iwdg_reset_fired: bool,
    pub apb1_overclock_violation: bool,
    pub usart3_baud_violation: bool,
    pub periph_clock_gate_violation: bool,
    pub usart3_ue_glitch_count: u32,
    pub pll_off_ticks: u64,
    pub clock_6mhz_ticks: u64,
    pub clock_12mhz_ticks: u64,

    // RCC / FLASH
    pub rcc_ctlr: u32,
    pub rcc_cfgr0: u32,
    pub pll_lock_polls: u32,
    pub rcc_apb2prstr: u32,
    pub rcc_apb1prstr: u32,
    pub rcc_ahbpcenr: u32,
    pub rcc_apb2pcenr: u32,
    pub rcc_apb1pcenr: u32,
    pub flash_actlr: u32,

    // AFIO / EXTI / GPIO
    pub afio_pcfr1: u32,
    pub afio_exticr2: u32,
    pub afio_exticr3: u32,
    pub exti_intenr: u32,
    pub exti_evenr: u32,
    pub exti_rtenr: u32,
    pub exti_ftenr: u32,
    pub exti_intfr: u32,
    pub gpioa: [u32; 4], // cfglr, cfghr, indr, outdr
    pub gpiob: [u32; 4],
    pub gpioc: [u32; 4],
    pub gpiod: [u32; 4],

    // TIM1
    pub tim1_ctlr1: u32,
    pub tim1_ctlr2: u32,
    pub tim1_dmaintenr: u32,
    pub tim1_intfr: u32,
    pub tim1_chctlr1: u32,
    pub tim1_chctlr2: u32,
    pub tim1_ccer: u32,
    pub tim1_cnt: u32,
    pub tim1_psc: u32,
    pub tim1_atrlr: u32,
    pub tim1_rptcr: u32,
    pub tim1_rptcr_rem: u32,
    pub tim1_sub_ticks: u32,
    pub tim1_ccr: [u32; 4],
    pub tim1_bdtr: u32,
    pub tim1_up_irq_count: u64,

    // TIM3
    pub tim3_ctlr1: u32,
    pub tim3_smcfgr: u32,
    pub tim3_chctlr1: u32,
    pub tim3_ccer: u32,
    pub tim3_cnt: u32,
    pub tim3_psc: u32,
    pub tim3_atrlr: u32,

    // ADC1 / ADC2
    pub adc1_statr: u32,
    pub adc1_ctlr1: u32,
    pub adc1_ctlr2: u32,
    pub adc1_isqr: u32,
    pub adc1_idatar1: u32,
    pub adc1_idatar2: u32,
    pub adc1_rdatar: u32,
    pub adc2_statr: u32,
    pub adc2_ctlr1: u32,
    pub adc2_ctlr2: u32,
    pub adc2_isqr: u32,
    pub adc2_idatar1: u32,
    pub adc2_idatar2: u32,
    pub adc2_rdatar: u32,

    // SPI1
    pub spi1_ctlr1: u32,
    pub spi1_rxne: bool,
    pub spi1_rx_byte: u8,
    pub spi1_pos: usize,
    pub spi1_tx_bytes: u64,
    pub adc_jswstart_count: u64,

    // USART3 + DMA1_CH2 (TX) + DMA1_CH3 (RX)
    pub usart3_statr: u32,
    pub usart3_brr: u32,
    pub usart3_ctlr1: u32,
    pub usart3_ctlr3: u32,
    pub usart3_tx_fifo: VecDeque<u8>,
    pub dma1_intfr: u32,
    pub dma1_ch2_cfgr: u32,
    pub dma1_ch2_cntr: u32,
    pub dma1_ch2_paddr: u32,
    pub dma1_ch2_maddr: u32,
    pub dma1_ch2_tx_bytes: u64,
    pub dma1_ch3_cfgr: u32,
    pub dma1_ch3_cntr: u32,
    pub dma1_ch3_paddr: u32,
    pub dma1_ch3_maddr: u32,

    // PFIC / STK
    pub pfic_ithresdr: u32,
    pub pfic_vtfidr: u32,
    pub pfic_vtfaddr: [u32; 4],
    pub pfic_sctlr: u32,
    pub pfic_ienr: [u32; 4],
    pub pfic_iprior: [u8; 128],
    pub pending_irq39: bool,
    pub pending_irq41: bool,
    pub stk_ctlr: u32,
    pub stk_sr: u32,
    pub stk_cycles: u64,

    // IWDG
    pub iwdg_unlocked: bool,
    pub iwdg_enabled: bool,
    pub iwdg_pscr: u32,
    pub iwdg_rldr: u32,
    pub iwdg_busy_reads: u32,
    pub iwdg_counter_ticks: u64,
}

impl Ch32v303Soc {
    pub fn new(plant: PlantConfig, uid_words: [u32; 3]) -> Self {
        let mut s = Self {
            flash: vec![0xFFu8; FLASH_SIZE],
            sram: vec![0x00u8; SRAM_SIZE],
            ts_cal_word: (25u32 << 16) | 1430u32,
            uid_words,
            plant,
            ia_a: 0.0,
            ib_a: 0.0,
            theta_mech_rad: 0.5,
            omega_mech_rad_s: 0.0,
            enc_15b: 0,
            pb4_step_high: false,
            pb5_enable_low: false,
            pb8_dir_high: false,
            pb11_rx_low: false,
            flash_ctrl_write_violation: false,
            iwdg_reset_fired: false,
            apb1_overclock_violation: false,
            usart3_baud_violation: false,
            periph_clock_gate_violation: false,
            usart3_ue_glitch_count: 0,
            pll_off_ticks: 0,
            clock_6mhz_ticks: 0,
            clock_12mhz_ticks: 0,
            rcc_ctlr: 0x03, // HSI ready
            rcc_cfgr0: 0,
            pll_lock_polls: 0,
            rcc_apb2prstr: 0,
            rcc_apb1prstr: 0,
            rcc_ahbpcenr: 0,
            rcc_apb2pcenr: 0,
            rcc_apb1pcenr: 0,
            flash_actlr: 0x12,
            afio_pcfr1: 0,
            afio_exticr2: 0,
            afio_exticr3: 0,
            exti_intenr: 0,
            exti_evenr: 0,
            exti_rtenr: 0,
            exti_ftenr: 0,
            exti_intfr: 0,
            gpioa: [0; 4],
            gpiob: [0; 4],
            gpioc: [0; 4],
            gpiod: [0; 4],
            tim1_ctlr1: 0,
            tim1_ctlr2: 0,
            tim1_dmaintenr: 0,
            tim1_intfr: 0,
            tim1_chctlr1: 0,
            tim1_chctlr2: 0,
            tim1_ccer: 0,
            tim1_cnt: 0,
            tim1_psc: 0,
            tim1_atrlr: 0,
            tim1_rptcr: 0,
            tim1_rptcr_rem: 0,
            tim1_sub_ticks: 0,
            tim1_ccr: [2520; 4],
            tim1_bdtr: 0,
            tim1_up_irq_count: 0,
            tim3_ctlr1: 0,
            tim3_smcfgr: 0,
            tim3_chctlr1: 0,
            tim3_ccer: 0,
            tim3_cnt: 0,
            tim3_psc: 0,
            tim3_atrlr: 0xFFFF,
            adc1_statr: 0,
            adc1_ctlr1: 0,
            adc1_ctlr2: 0,
            adc1_isqr: 0,
            adc1_idatar1: 2048,
            adc1_idatar2: 1721, // ~35 C
            adc1_rdatar: 1721,  // ~35 C
            adc2_statr: 0,
            adc2_ctlr1: 0,
            adc2_ctlr2: 0,
            adc2_isqr: 0,
            adc2_idatar1: 2048,
            adc2_idatar2: 2707, // ~24.5 V
            adc2_rdatar: 2707,  // ~24.5 V
            spi1_ctlr1: 0,
            spi1_rxne: false,
            spi1_rx_byte: 0,
            spi1_pos: 0,
            spi1_tx_bytes: 0,
            adc_jswstart_count: 0,
            usart3_statr: 0xC0, // TXE | TC
            usart3_brr: 0,
            usart3_ctlr1: 0,
            usart3_ctlr3: 0,
            usart3_tx_fifo: VecDeque::new(),
            dma1_intfr: 0,
            dma1_ch2_cfgr: 0,
            dma1_ch2_cntr: 0,
            dma1_ch2_paddr: 0,
            dma1_ch2_maddr: 0,
            dma1_ch2_tx_bytes: 0,
            dma1_ch3_cfgr: 0,
            dma1_ch3_cntr: 0,
            dma1_ch3_paddr: 0,
            dma1_ch3_maddr: 0,
            pfic_ithresdr: 0,
            pfic_vtfidr: 0,
            pfic_vtfaddr: [0; 4],
            pfic_sctlr: 0x0000_000C, // Dirty boot reset value to verify firmware clears SCTLR = 0
            pfic_ienr: [0; 4],
            pfic_iprior: [0xFF; 128],
            pending_irq39: false,
            pending_irq41: false,
            stk_ctlr: 0,
            stk_sr: 0,
            stk_cycles: 0,
            iwdg_unlocked: false,
            iwdg_enabled: false,
            iwdg_pscr: 0,
            iwdg_rldr: 0x0FFF,
            iwdg_busy_reads: 0,
            iwdg_counter_ticks: 0,
        };
        s.refresh_adc_and_encoder_from_plant();
        s
    }

    pub fn reset_peripherals_preserve_sram_and_flash(&mut self) {
        self.iwdg_reset_fired = false;
        self.apb1_overclock_violation = false;
        self.usart3_baud_violation = false;
        self.periph_clock_gate_violation = false;
        self.usart3_ue_glitch_count = 0;
        self.pll_off_ticks = 0;
        self.clock_6mhz_ticks = 0;
        self.clock_12mhz_ticks = 0;
        self.rcc_ctlr = 0x03;
        self.rcc_cfgr0 = 0;
        self.pll_lock_polls = 0;
        self.rcc_apb2prstr = 0;
        self.rcc_apb1prstr = 0;
        self.rcc_ahbpcenr = 0;
        self.rcc_apb2pcenr = 0;
        self.rcc_apb1pcenr = 0;
        self.afio_pcfr1 = 0;
        self.afio_exticr2 = 0;
        self.afio_exticr3 = 0;
        self.exti_intenr = 0;
        self.exti_evenr = 0;
        self.exti_rtenr = 0;
        self.exti_ftenr = 0;
        self.exti_intfr = 0;
        self.gpioa = [0; 4];
        self.gpiob = [0; 4];
        self.gpioc = [0; 4];
        self.gpiod = [0; 4];
        self.tim1_ctlr1 = 0;
        self.tim1_dmaintenr = 0;
        self.tim1_intfr = 0;
        self.tim1_rptcr = 0;
        self.tim1_rptcr_rem = 0;
        self.tim1_sub_ticks = 0;
        self.tim1_bdtr = 0;
        self.tim1_ccr = [2520; 4];
        self.tim1_up_irq_count = 0;
        self.spi1_tx_bytes = 0;
        self.adc_jswstart_count = 0;
        self.pfic_sctlr = 0x0000_000C;
        self.tim3_ctlr1 = 0;
        self.tim3_cnt = 0;
        self.adc1_statr = 0;
        self.adc2_statr = 0;
        self.usart3_ctlr1 = 0;
        self.usart3_ctlr3 = 0;
        self.usart3_tx_fifo.clear();
        self.dma1_intfr = 0;
        self.dma1_ch2_cfgr = 0;
        self.dma1_ch2_cntr = 0;
        self.dma1_ch2_paddr = 0;
        self.dma1_ch2_maddr = 0;
        self.dma1_ch2_tx_bytes = 0;
        self.dma1_ch3_cfgr = 0;
        self.dma1_ch3_cntr = 0;
        self.pfic_vtfidr = 0;
        self.pfic_vtfaddr = [0; 4];
        self.pfic_ienr = [0; 4];
        self.pending_irq39 = false;
        self.pending_irq41 = false;
        self.stk_ctlr = 0;
        self.iwdg_enabled = false;
        self.iwdg_unlocked = false;
        self.iwdg_pscr = 0;
        self.iwdg_rldr = 0x0FFF;
        self.iwdg_busy_reads = 0;
        self.ia_a = 0.0;
        self.ib_a = 0.0;
        self.omega_mech_rad_s = 0.0;
        self.refresh_adc_and_encoder_from_plant();
    }

    pub fn reset_cold_power_on(&mut self) {
        self.sram.fill(0);
        self.reset_peripherals_preserve_sram_and_flash();
    }

    pub fn set_strap_addr(&mut self, addr: u8) {
        let off = addr.saturating_sub(0x81) & 0x3;
        self.pb8_dir_high = (off & 1) != 0;
        self.pb4_step_high = (off & 2) != 0;
    }

    pub fn set_pb8_dir(&mut self, high: bool) {
        let changed = self.pb8_dir_high != high;
        self.pb8_dir_high = high;
        if changed && (self.exti_intenr & (1 << 8)) != 0 {
            self.exti_intfr |= 1 << 8;
            self.pending_irq39 = true;
        }
    }

    pub fn set_pb5_enable_low(&mut self, enable_low: bool) {
        let falling_edge = !self.pb5_enable_low && enable_low;
        self.pb5_enable_low = enable_low;
        if falling_edge && (self.exti_intenr & (1 << 5)) != 0 && (self.exti_ftenr & (1 << 5)) != 0 {
            self.exti_intfr |= 1 << 5;
            self.pending_irq39 = true;
        }
    }

    pub fn inject_step_pulses(&mut self, count: u16) {
        if (self.tim3_ctlr1 & 1) != 0 {
            let down = (self.tim3_ctlr1 & (1 << 4)) != 0;
            let cur = (self.tim3_cnt & 0xFFFF) as u16;
            let next = if down {
                cur.wrapping_sub(count)
            } else {
                cur.wrapping_add(count)
            };
            self.tim3_cnt = next as u32;
        }
    }

    #[inline]
    pub fn pb9_bridge_enabled(&self) -> bool {
        (self.gpiob[3] & (1 << 9)) != 0
    }

    #[inline]
    pub fn pb3_stall_asserted(&self) -> bool {
        (self.gpiob[3] & (1 << 3)) != 0
    }

    #[inline]
    pub fn bootloader_magic_u16(&self) -> u16 {
        u16::from_le_bytes([
            self.sram[BOOTLOADER_MAGIC_SRAM_OFFSET],
            self.sram[BOOTLOADER_MAGIC_SRAM_OFFSET + 1],
        ])
    }

    #[inline]
    pub fn sysclk_hz(&self) -> u32 {
        match self.rcc_cfgr0 & 0x3 {
            0 => 8_000_000,
            1 => 12_000_000,
            2 => {
                let pll_src_hse = (self.rcc_cfgr0 & (1 << 16)) != 0;
                let base = if pll_src_hse { 12_000_000 } else { 4_000_000 };
                let mul_bits = (self.rcc_cfgr0 >> 18) & 0x0F;
                let mul = if mul_bits == 0x0A { 12 } else { (mul_bits + 2).min(18) };
                base * mul
            }
            _ => 8_000_000,
        }
    }

    #[inline]
    pub fn hclk_hz(&self) -> u32 {
        let sys = self.sysclk_hz();
        let hpre = (self.rcc_cfgr0 >> 4) & 0x0F;
        match hpre {
            0..=7 => sys,
            8 => sys / 2,
            9 => sys / 4,
            10 => sys / 8,
            11 => sys / 16,
            12 => sys / 64,
            13 => sys / 128,
            14 => sys / 256,
            _ => sys / 512,
        }
    }

    #[inline]
    pub fn pclk1_hz(&self) -> u32 {
        let hclk = self.hclk_hz();
        match (self.rcc_cfgr0 >> 8) & 0x7 {
            0..=3 => hclk,
            4 => hclk / 2,
            5 => hclk / 4,
            6 => hclk / 8,
            _ => hclk / 16,
        }
    }

    #[inline]
    pub fn pclk2_hz(&self) -> u32 {
        let hclk = self.hclk_hz();
        match (self.rcc_cfgr0 >> 11) & 0x7 {
            0..=3 => hclk,
            4 => hclk / 2,
            5 => hclk / 4,
            6 => hclk / 8,
            _ => hclk / 16,
        }
    }

    /// Execute `DMA1_Channel2` (`USART3_TX`) transfer when `DMA1_CH2.EN=1`, `DIR=Mem->Periph`,
    /// `USART3_CTLR3.DMAT=1`, `PADDR==USART3_DATAR`, and `CNTR > 0`.
    fn maybe_run_dma1_ch2_tx(&mut self) {
        let en = (self.dma1_ch2_cfgr & 1) != 0;
        let dir_m2p = (self.dma1_ch2_cfgr & (1 << 4)) != 0;
        let minc = (self.dma1_ch2_cfgr & (1 << 7)) != 0;
        let dmat = (self.usart3_ctlr3 & (1 << 7)) != 0;
        let te = (self.usart3_ctlr1 & (1 << 3)) != 0;
        let ue = (self.usart3_ctlr1 & (1 << 13)) != 0;
        if !en
            || !dir_m2p
            || !dmat
            || !te
            || !ue
            || self.dma1_ch2_cntr == 0
            || self.dma1_ch2_paddr != USART3_BASE + 0x04
        {
            return;
        }
        if (self.rcc_ahbpcenr & ((1 << 0) | (1 << 2))) != ((1 << 0) | (1 << 2)) {
            self.periph_clock_gate_violation = true;
            return;
        }
        if !self.usart3_baud_ok() {
            self.usart3_baud_violation = true;
        }
        let count = self.dma1_ch2_cntr as usize;
        let maddr = self.dma1_ch2_maddr;
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32).contains(&maddr) {
            let base_off = (maddr - SRAM_BASE) as usize;
            for i in 0..count {
                let off = if minc { base_off + i } else { base_off };
                if off < self.sram.len() {
                    let b = self.sram[off];
                    if self.usart3_baud_ok() {
                        self.usart3_tx_fifo.push_back(b);
                    }
                    self.dma1_ch2_tx_bytes += 1;
                }
            }
        }
        self.dma1_ch2_cntr = 0;
        self.dma1_intfr |= (1 << 4) | (1 << 5); // GIF2 | TCIF2
        self.usart3_statr |= 0xC0; // TXE | TC
    }

    #[inline]
    pub fn usart3_baud_ok(&self) -> bool {
        if self.usart3_brr == 0 {
            return false;
        }
        let baud = self.pclk1_hz() / self.usart3_brr;
        (224_640..=236_160).contains(&baud)
            || (609_375..=640_625).contains(&baud)
            || (1_218_750..=1_281_250).contains(&baud)
    }

    pub fn push_rs485_rx_bytes(&mut self, bytes: &[u8]) {
        let dma_en = (self.dma1_ch3_cfgr & 1) != 0;
        let rx_en = (self.usart3_ctlr1 & (1 << 2)) != 0;
        let ue = (self.usart3_ctlr1 & (1 << 13)) != 0;
        let dmar = (self.usart3_ctlr3 & (1 << 6)) != 0;
        if !dma_en || !rx_en || !ue || !dmar {
            return;
        }
        if !self.usart3_baud_ok() {
            self.usart3_baud_violation = true;
            self.usart3_statr |= 1 << 1; // FE framing error on baud mismatch!
            return;
        }
        let maddr = self.dma1_ch3_maddr;
        if !(SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32).contains(&maddr) {
            return;
        }
        let base_off = (maddr - SRAM_BASE) as usize;
        if base_off + 256 > self.sram.len() {
            return;
        }
        for &b in bytes {
            let rem = self.dma1_ch3_cntr.clamp(1, 256) as usize;
            let idx = (256 - rem) & 0xFF;
            self.sram[base_off + idx] = b;
            self.dma1_ch3_cntr = if rem <= 1 { 256 } else { (rem - 1) as u32 };
        }
    }

    fn reload_iwdg_counter(&mut self) {
        // IWDG driven by ~40 kHz LSI: period = ((4 << pscr) * (rldr + 1)) / 40_000 seconds.
        // Express in 28.571 kHz TIM1_UP ticks: ticks = sec * 28_571.
        let div = 4u64 << (self.iwdg_pscr & 0x7);
        let counts = (self.iwdg_rldr & 0x0FFF) as u64 + 1;
        let ticks = (div * counts * 28_571) / 40_000;
        self.iwdg_counter_ticks = ticks.max(2);
    }

    fn advance_iwdg_ticks(&mut self, ticks: u64) {
        if !self.iwdg_enabled || self.iwdg_reset_fired {
            return;
        }
        if self.iwdg_counter_ticks <= ticks {
            self.iwdg_counter_ticks = 0;
            self.iwdg_reset_fired = true;
        } else {
            self.iwdg_counter_ticks -= ticks;
        }
    }

    fn current_indr_gpiob(&self) -> u32 {
        let mut indr = self.gpiob[3];
        if !self.pb5_enable_low {
            indr |= 1 << 5;
        } else {
            indr &= !(1 << 5);
        }
        if self.pb8_dir_high {
            indr |= 1 << 8;
        } else {
            indr &= !(1 << 8);
        }
        if self.pb4_step_high {
            indr |= 1 << 4;
        } else {
            indr &= !(1 << 4);
        }
        if self.pb11_rx_low {
            indr &= !(1 << 11);
        }
        indr
    }

    fn refresh_adc_and_encoder_from_plant(&mut self) {
        let a_per_lsb = 3.3 / (4096.0 * self.plant.r_shunt_ohm * self.plant.amp_gain_v_v);
        let ib_sensor_a = if self.plant.phase_order_invert {
            -self.ib_a
        } else {
            self.ib_a
        };
        let adc_a = (2048.0 - (self.ia_a / a_per_lsb) + 0.5).clamp(0.0, 4095.0) as u32;
        let adc_b = (2048.0 - (ib_sensor_a / a_per_lsb) + 0.5).clamp(0.0, 4095.0) as u32;
        self.adc1_idatar1 = adc_a;
        self.adc2_idatar1 = adc_b;

        let vbus_raw = ((self.plant.vbus_v / (3.3 * 11.234 / 4096.0)) + 0.5).clamp(0.0, 4095.0) as u32;
        self.adc2_idatar2 = vbus_raw;
        self.adc1_idatar2 = 1721; // ~35 C die temp
        self.adc2_rdatar = vbus_raw;
        self.adc1_rdatar = 1721; // ~35 C die temp

        let wrapped = self.theta_mech_rad.rem_euclid(std::f32::consts::TAU);
        let cnt = ((wrapped * (32768.0 / std::f32::consts::TAU)) + 0.5) as u32;
        self.enc_15b = (cnt & 0x7FFF) as u16;
    }

    /// Advance physical plant + STK + IWDG by one `35 µs` wall-clock interval, scaling `STK` and
    /// `TIM1` (`PCLK2` + `PSC` + `RPTCR`) accurately to live `HCLK` (`144 MHz` vs `6 MHz HSE`)!
    pub fn tick_35us(&mut self) {
        let hclk = self.hclk_hz();
        if (self.stk_ctlr & 1) != 0 {
            let stk_inc = ((hclk as u64) * 35) / 1_000_000;
            self.stk_cycles = self.stk_cycles.wrapping_add(stk_inc.max(1));
        }
        if (self.rcc_ctlr & (1 << 24)) == 0 {
            self.pll_off_ticks += 1;
        }
        if hclk == 6_000_000 {
            self.clock_6mhz_ticks += 1;
        } else if hclk == 12_000_000 {
            self.clock_12mhz_ticks += 1;
        }
        self.advance_iwdg_ticks(1);

        if (self.tim1_ctlr1 & 1) != 0 {
            let bridge_active = self.pb9_bridge_enabled() && (self.tim1_bdtr & (1 << 15)) != 0;
            let (va, vb) = if bridge_active {
                let va = ((self.tim1_ccr[0] as f32 - self.tim1_ccr[1] as f32) / TIM1_PWM_ARR)
                    * self.plant.vbus_v;
                let vb_raw = ((self.tim1_ccr[2] as f32 - self.tim1_ccr[3] as f32) / TIM1_PWM_ARR)
                    * self.plant.vbus_v;
                let vb = if self.plant.phase_order_invert {
                    -vb_raw
                } else {
                    vb_raw
                };
                // Model ~0.136 V average H-bridge deadtime drop matching CH32 deadtime
                let dt_drop = |v: f32| -> f32 {
                    if v > 0.14 {
                        v - 0.136
                    } else if v < -0.14 {
                        v + 0.136
                    } else {
                        0.0
                    }
                };
                (dt_drop(va), dt_drop(vb))
            } else {
                (0.0, 0.0)
            };

            let dt = 35e-6_f32;
            let r_eff = self.plant.motor_r_ohm + 0.40;
            let l_eff = self.plant.motor_l_h.max(1e-4);
            let elec_offset_rad =
                self.plant.elec_offset_counts * (50.0 * std::f32::consts::TAU / 32768.0);
            let elec_rad = 50.0 * self.theta_mech_rad - elec_offset_rad;
            let (s, c) = elec_rad.sin_cos();
            let bemf_a = -self.plant.motor_ke * self.omega_mech_rad_s * s;
            let bemf_b = self.plant.motor_ke * self.omega_mech_rad_s * c;

            self.ia_a += ((va - r_eff * self.ia_a - bemf_a) / l_eff) * dt;
            self.ib_a += ((vb - r_eff * self.ib_a - bemf_b) / l_eff) * dt;
            if !bridge_active {
                self.ia_a *= 0.85;
                self.ib_a *= 0.85;
            }

            let torque = self.plant.motor_ke * (-self.ia_a * s + self.ib_a * c);
            let j_inertia = 4.0e-5_f32;
            let damping = 0.008_f32;
            self.omega_mech_rad_s += ((torque - damping * self.omega_mech_rad_s) / j_inertia) * dt;
            self.theta_mech_rad += self.omega_mech_rad_s * dt;
            self.refresh_adc_and_encoder_from_plant();

            // Clock-accurate Center-Aligned Mode 1 `PSC` + `RPTCR` decimation:
            // - At `144 MHz`, `PSC=0`: `tim1_clk_35us = 5,040`, `cycle_clks = 5,040` -> 1 cycle / `35 us`
            // - At `6 MHz`, `PSC=7`, `RPTCR=3`: `tim1_clk_35us = 210`, `cycle_clks = 8 * 5,040 = 40,320`
            //   -> 192 ticks/cycle * 2 cycles = 384 ticks = `13.44 ms` (`74.40 Hz`)!
            let ppre2 = (self.rcc_cfgr0 >> 11) & 0x7;
            let tim1_clk = if ppre2 < 4 {
                self.pclk2_hz()
            } else {
                self.pclk2_hz().saturating_mul(2)
            };
            let tim1_clk_35us = (((tim1_clk as u64) * 35) / 1_000_000).max(1) as u32;
            let cycle_clks = (self.tim1_psc & 0xFFFF).saturating_add(1).saturating_mul(5_040);
            self.tim1_sub_ticks = self.tim1_sub_ticks.saturating_add(tim1_clk_35us);
            while self.tim1_sub_ticks >= cycle_clks {
                self.tim1_sub_ticks -= cycle_clks;
                if self.tim1_rptcr_rem > 0 {
                    self.tim1_rptcr_rem -= 1;
                } else {
                    self.tim1_rptcr_rem = self.tim1_rptcr / 2;
                    self.tim1_intfr |= 1 << 0; // UIF
                    if (self.tim1_dmaintenr & 1) != 0 {
                        self.pending_irq41 = true;
                        self.tim1_up_irq_count += 1;
                    }
                }
            }
        }
    }

    pub fn advance_idle_iwdg_ticks(&mut self, ticks: u64) {
        if (self.stk_ctlr & 1) != 0 {
            self.stk_cycles = self.stk_cycles.wrapping_add(ticks * 5040);
        }
        self.advance_iwdg_ticks(ticks);
    }

    fn read_gpio_reg(&self, bank: &[u32; 4], indr: u32, off: u32) -> u32 {
        match off {
            0x00 => bank[0],
            0x04 => bank[1],
            0x08 => indr,
            0x0C => bank[3],
            _ => 0,
        }
    }

    fn write_gpio_reg(bank: &mut [u32; 4], off: u32, val: u32) {
        match off {
            0x00 => bank[0] = val,
            0x04 => bank[1] = val,
            0x0C => bank[3] = val,
            0x10 => bank[3] |= val & 0xFFFF,
            0x14 => bank[3] &= !(val & 0xFFFF),
            _ => {}
        }
    }
}

impl MemoryBus for Ch32v303Soc {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault> {
        if addr < FLASH_SIZE as u32 {
            return Ok(self.flash[addr as usize]);
        }
        if (FLASH_BASE..FLASH_BASE + FLASH_SIZE as u32).contains(&addr) {
            return Ok(self.flash[(addr - FLASH_BASE) as usize]);
        }
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32).contains(&addr) {
            return Ok(self.sram[(addr - SRAM_BASE) as usize]);
        }
        let aligned = addr & !3;
        let shift = (addr & 3) * 8;
        Ok(((self.read_u32(aligned)? >> shift) & 0xFF) as u8)
    }

    fn read_u16(&mut self, addr: u32) -> Result<u16, BusFault> {
        if (addr & 1) != 0 {
            return Err(BusFault::Misaligned(addr));
        }
        if addr + 1 < FLASH_SIZE as u32 {
            let i = addr as usize;
            return Ok(u16::from_le_bytes([self.flash[i], self.flash[i + 1]]));
        }
        if (FLASH_BASE..FLASH_BASE + FLASH_SIZE as u32 - 1).contains(&addr) {
            let i = (addr - FLASH_BASE) as usize;
            return Ok(u16::from_le_bytes([self.flash[i], self.flash[i + 1]]));
        }
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32 - 1).contains(&addr) {
            let i = (addr - SRAM_BASE) as usize;
            return Ok(u16::from_le_bytes([self.sram[i], self.sram[i + 1]]));
        }
        let aligned = addr & !3;
        let shift = (addr & 2) * 8;
        Ok(((self.read_u32(aligned)? >> shift) & 0xFFFF) as u16)
    }

    fn read_u32(&mut self, addr: u32) -> Result<u32, BusFault> {
        if (addr & 3) != 0 {
            return Err(BusFault::Misaligned(addr));
        }
        if addr + 3 < FLASH_SIZE as u32 {
            let i = addr as usize;
            return Ok(u32::from_le_bytes([
                self.flash[i],
                self.flash[i + 1],
                self.flash[i + 2],
                self.flash[i + 3],
            ]));
        }
        if (FLASH_BASE..FLASH_BASE + FLASH_SIZE as u32 - 3).contains(&addr) {
            let i = (addr - FLASH_BASE) as usize;
            return Ok(u32::from_le_bytes([
                self.flash[i],
                self.flash[i + 1],
                self.flash[i + 2],
                self.flash[i + 3],
            ]));
        }
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32 - 3).contains(&addr) {
            let i = (addr - SRAM_BASE) as usize;
            return Ok(u32::from_le_bytes([
                self.sram[i],
                self.sram[i + 1],
                self.sram[i + 2],
                self.sram[i + 3],
            ]));
        }
        Ok(match addr {
            0x1FFF_F720 => self.ts_cal_word,
            0x1FFF_F7E8 => self.uid_words[0],
            0x1FFF_F7EC => self.uid_words[1],
            0x1FFF_F7F0 => self.uid_words[2],

            // RCC
            a if (RCC_BASE..RCC_BASE + 0x40).contains(&a) => match a - RCC_BASE {
                0x00 => {
                    let mut c = self.rcc_ctlr & !((1 << 1) | (1 << 17) | (1 << 25));
                    if (c & (1 << 0)) != 0 {
                        c |= 1 << 1;
                    }
                    if (c & (1 << 16)) != 0 {
                        c |= 1 << 17;
                    }
                    if (c & (1 << 24)) != 0 {
                        if self.pll_lock_polls > 0 {
                            self.pll_lock_polls -= 1;
                        } else {
                            c |= 1 << 25;
                        }
                    }
                    c
                }
                0x04 => {
                    let sw = self.rcc_cfgr0 & 0x3;
                    (self.rcc_cfgr0 & !0xC) | (sw << 2)
                }
                0x0C => self.rcc_apb2prstr,
                0x10 => self.rcc_apb1prstr,
                0x14 => self.rcc_ahbpcenr,
                0x18 => self.rcc_apb2pcenr,
                0x1C => self.rcc_apb1pcenr,
                _ => 0,
            },
            a if a == FLASH_R_BASE => self.flash_actlr,

            // AFIO / EXTI / GPIO
            a if a == AFIO_BASE + 0x04 => self.afio_pcfr1,
            a if a == AFIO_BASE + 0x0C => self.afio_exticr2,
            a if a == AFIO_BASE + 0x10 => self.afio_exticr3,
            a if a == EXTI_BASE => self.exti_intenr,
            a if a == EXTI_BASE + 0x04 => self.exti_evenr,
            a if a == EXTI_BASE + 0x08 => self.exti_rtenr,
            a if a == EXTI_BASE + 0x0C => self.exti_ftenr,
            a if a == EXTI_BASE + 0x14 => self.exti_intfr,
            a if (GPIOA_BASE..GPIOA_BASE + 0x20).contains(&a) => {
                self.read_gpio_reg(&self.gpioa, self.gpioa[3], a - GPIOA_BASE)
            }
            a if (GPIOB_BASE..GPIOB_BASE + 0x20).contains(&a) => {
                self.read_gpio_reg(&self.gpiob, self.current_indr_gpiob(), a - GPIOB_BASE)
            }
            a if (GPIOC_BASE..GPIOC_BASE + 0x20).contains(&a) => {
                self.read_gpio_reg(&self.gpioc, self.gpioc[3], a - GPIOC_BASE)
            }
            a if (GPIOD_BASE..GPIOD_BASE + 0x20).contains(&a) => {
                self.read_gpio_reg(&self.gpiod, self.gpiod[3], a - GPIOD_BASE)
            }

            // TIM1
            a if (TIM1_BASE..TIM1_BASE + 0x50).contains(&a) => match a - TIM1_BASE {
                0x00 => self.tim1_ctlr1,
                0x04 => self.tim1_ctlr2,
                0x0C => self.tim1_dmaintenr,
                0x10 => self.tim1_intfr,
                0x18 => self.tim1_chctlr1,
                0x1C => self.tim1_chctlr2,
                0x20 => self.tim1_ccer,
                0x24 => self.tim1_cnt,
                0x28 => self.tim1_psc,
                0x2C => self.tim1_atrlr,
                0x30 => self.tim1_rptcr,
                0x34 => self.tim1_ccr[0],
                0x38 => self.tim1_ccr[1],
                0x3C => self.tim1_ccr[2],
                0x40 => self.tim1_ccr[3],
                0x44 => self.tim1_bdtr,
                _ => 0,
            },

            // TIM3
            a if (TIM3_BASE..TIM3_BASE + 0x50).contains(&a) => match a - TIM3_BASE {
                0x00 => self.tim3_ctlr1,
                0x08 => self.tim3_smcfgr,
                0x18 => self.tim3_chctlr1,
                0x20 => self.tim3_ccer,
                0x24 => self.tim3_cnt & 0xFFFF,
                0x28 => self.tim3_psc,
                0x2C => self.tim3_atrlr,
                _ => 0,
            },

            // ADC1 / ADC2
            a if (ADC1_BASE..ADC1_BASE + 0x60).contains(&a) => match a - ADC1_BASE {
                0x00 => self.adc1_statr,
                0x04 => self.adc1_ctlr1,
                0x08 => self.adc1_ctlr2 & !((1 << 2) | (1 << 3)),
                0x38 => self.adc1_isqr,
                0x3C => {
                    if (self.adc1_isqr & (3 << 20)) == 0 && ((self.adc1_isqr >> 15) & 0x1F) == 16 {
                        self.adc1_idatar2
                    } else {
                        self.adc1_idatar1
                    }
                }
                0x40 => self.adc1_idatar2,
                0x4C => {
                    self.adc1_statr &= !(1 << 1);
                    self.adc1_rdatar
                }
                _ => 0,
            },
            a if (ADC2_BASE..ADC2_BASE + 0x60).contains(&a) => match a - ADC2_BASE {
                0x00 => self.adc2_statr,
                0x04 => self.adc2_ctlr1,
                0x08 => self.adc2_ctlr2 & !((1 << 2) | (1 << 3)),
                0x38 => self.adc2_isqr,
                0x3C => {
                    if (self.adc2_isqr & (3 << 20)) == 0 && ((self.adc2_isqr >> 15) & 0x1F) == 1 {
                        self.adc2_idatar2
                    } else {
                        self.adc2_idatar1
                    }
                }
                0x40 => self.adc2_idatar2,
                0x4C => {
                    self.adc2_statr &= !(1 << 1);
                    self.adc2_rdatar
                }
                _ => 0,
            },

            // SPI1
            a if (SPI1_BASE..SPI1_BASE + 0x20).contains(&a) => match a - SPI1_BASE {
                0x00 => self.spi1_ctlr1,
                0x08 => {
                    let mut st = 1 << 1; // TXE always ready
                    if self.spi1_rxne {
                        st |= 1 << 0;
                    }
                    st
                }
                0x0C => {
                    self.spi1_rxne = false;
                    self.spi1_rx_byte as u32
                }
                _ => 0,
            },

            // USART3 + DMA1_CH3
            a if (USART3_BASE..USART3_BASE + 0x20).contains(&a) => match a - USART3_BASE {
                0x00 => self.usart3_statr,
                0x04 => 0,
                0x08 => self.usart3_brr,
                0x0C => self.usart3_ctlr1,
                0x14 => self.usart3_ctlr3,
                _ => 0,
            },
            a if (DMA1_BASE..DMA1_BASE + 0x80).contains(&a) => {
                let ch2 = DMA1_BASE + 0x08 + 20;
                let ch3 = DMA1_BASE + 0x08 + 2 * 20;
                if a == DMA1_BASE {
                    self.dma1_intfr
                } else if (ch2..ch2 + 20).contains(&a) {
                    match a - ch2 {
                        0x00 => self.dma1_ch2_cfgr,
                        0x04 => self.dma1_ch2_cntr,
                        0x08 => self.dma1_ch2_paddr,
                        0x0C => self.dma1_ch2_maddr,
                        _ => 0,
                    }
                } else if (ch3..ch3 + 20).contains(&a) {
                    match a - ch3 {
                        0x00 => self.dma1_ch3_cfgr,
                        0x04 => self.dma1_ch3_cntr,
                        0x08 => self.dma1_ch3_paddr,
                        0x0C => self.dma1_ch3_maddr,
                        _ => 0,
                    }
                } else {
                    0
                }
            }

            // IWDG
            a if (IWDG_BASE..IWDG_BASE + 0x20).contains(&a) => match a - IWDG_BASE {
                0x04 => self.iwdg_pscr,
                0x08 => self.iwdg_rldr,
                0x0C => {
                    if self.iwdg_busy_reads > 0 {
                        self.iwdg_busy_reads -= 1;
                        0x03 // PVU | RVU
                    } else {
                        0x00
                    }
                }
                _ => 0,
            },

            // PFIC / STK
            a if a == PFIC_BASE + 0xD10 => self.pfic_sctlr,
            a if (PFIC_BASE..PFIC_BASE + 0x500).contains(&a) => {
                let off = a - PFIC_BASE;
                match off {
                    0x040 => self.pfic_ithresdr,
                    0x050 => self.pfic_vtfidr,
                    0x060..=0x06C => self.pfic_vtfaddr[((off - 0x060) / 4) as usize],
                    0x100..=0x10C => self.pfic_ienr[((off - 0x100) / 4) as usize],
                    _ => 0,
                }
            }
            a if (STK_BASE..STK_BASE + 0x20).contains(&a) => match a - STK_BASE {
                0x00 => self.stk_ctlr,
                0x04 => self.stk_sr,
                0x08 => {
                    if (self.stk_ctlr & 1) != 0 {
                        self.stk_cycles = self.stk_cycles.wrapping_add(64);
                    }
                    self.stk_cycles as u32
                }
                0x0C => (self.stk_cycles >> 32) as u32,
                _ => 0,
            },

            _ => 0,
        })
    }

    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault> {
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32).contains(&addr) {
            self.sram[(addr - SRAM_BASE) as usize] = val;
            return Ok(());
        }
        if (FLASH_R_BASE + 0x04..=FLASH_R_BASE + 0x3F).contains(&addr) {
            self.flash_ctrl_write_violation = true;
            return Err(BusFault::FlashCtrlWriteViolation(addr));
        }
        if (PFIC_BASE + 0x400..PFIC_BASE + 0x480).contains(&addr) {
            self.pfic_iprior[(addr - (PFIC_BASE + 0x400)) as usize] = val;
            return Ok(());
        }
        Err(BusFault::UnmappedWrite(addr))
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault> {
        if (addr & 1) != 0 {
            return Err(BusFault::Misaligned(addr));
        }
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32 - 1).contains(&addr) {
            let i = (addr - SRAM_BASE) as usize;
            let b = val.to_le_bytes();
            self.sram[i] = b[0];
            self.sram[i + 1] = b[1];
            return Ok(());
        }
        if (FLASH_R_BASE + 0x04..=FLASH_R_BASE + 0x3F).contains(&addr) {
            self.flash_ctrl_write_violation = true;
            return Err(BusFault::FlashCtrlWriteViolation(addr));
        }
        Err(BusFault::UnmappedWrite(addr))
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault> {
        if (addr & 3) != 0 {
            return Err(BusFault::Misaligned(addr));
        }
        if (SRAM_BASE..SRAM_BASE + SRAM_SIZE as u32 - 3).contains(&addr) {
            let i = (addr - SRAM_BASE) as usize;
            let b = val.to_le_bytes();
            self.sram[i..i + 4].copy_from_slice(&b);
            return Ok(());
        }
        if (FLASH_R_BASE + 0x04..=FLASH_R_BASE + 0x3F).contains(&addr) {
            self.flash_ctrl_write_violation = true;
            return Err(BusFault::FlashCtrlWriteViolation(addr));
        }
        match addr {
            a if a == FLASH_R_BASE => self.flash_actlr = val,

            // RCC
            a if (RCC_BASE..RCC_BASE + 0x40).contains(&a) => match a - RCC_BASE {
                0x00 => {
                    let was_pllon = (self.rcc_ctlr & (1 << 24)) != 0;
                    let now_pllon = (val & (1 << 24)) != 0;
                    if !was_pllon && now_pllon {
                        self.pll_lock_polls = 4; // Model realistic PLL lock spin!
                    }
                    self.rcc_ctlr = val;
                }
                0x04 => {
                    // Hardware ignores PLLSRC/PLLMUL writes while PLLON == 1
                    if (self.rcc_ctlr & (1 << 24)) != 0 {
                        const PLL_LOCK_MASK: u32 = 0x003F_0000;
                        self.rcc_cfgr0 = (self.rcc_cfgr0 & PLL_LOCK_MASK) | (val & !PLL_LOCK_MASK);
                    } else {
                        self.rcc_cfgr0 = val;
                    }
                    if self.pclk1_hz() > 72_000_000 {
                        self.apb1_overclock_violation = true;
                    }
                }
                0x0C => self.rcc_apb2prstr = val,
                0x10 => self.rcc_apb1prstr = val,
                0x14 => self.rcc_ahbpcenr = val,
                0x18 => self.rcc_apb2pcenr = val,
                0x1C => self.rcc_apb1pcenr = val,
                _ => {}
            },

            // AFIO / EXTI / GPIO
            a if a == AFIO_BASE + 0x04 => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 0)) == 0 {
                    self.periph_clock_gate_violation = true;
                }
                self.afio_pcfr1 = val;
            }
            a if a == AFIO_BASE + 0x0C => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 0)) == 0 {
                    self.periph_clock_gate_violation = true;
                }
                self.afio_exticr2 = val;
            }
            a if a == AFIO_BASE + 0x10 => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 0)) == 0 {
                    self.periph_clock_gate_violation = true;
                }
                self.afio_exticr3 = val;
            }
            a if a == EXTI_BASE => self.exti_intenr = val,
            a if a == EXTI_BASE + 0x04 => self.exti_evenr = val,
            a if a == EXTI_BASE + 0x08 => self.exti_rtenr = val,
            a if a == EXTI_BASE + 0x0C => self.exti_ftenr = val,
            a if a == EXTI_BASE + 0x14 => self.exti_intfr &= !val,
            a if (GPIOA_BASE..GPIOA_BASE + 0x20).contains(&a) => {
                let off = a - GPIOA_BASE;
                Self::write_gpio_reg(&mut self.gpioa, off, val);
                if (self.gpioa[3] & (1 << 4)) == 0 && (off == 0x0C || off == 0x10 || off == 0x14) {
                    self.spi1_pos = 0;
                }
            }
            a if (GPIOB_BASE..GPIOB_BASE + 0x20).contains(&a) => {
                Self::write_gpio_reg(&mut self.gpiob, a - GPIOB_BASE, val);
            }
            a if (GPIOC_BASE..GPIOC_BASE + 0x20).contains(&a) => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 4)) == 0 {
                    self.periph_clock_gate_violation = true;
                }
                Self::write_gpio_reg(&mut self.gpioc, a - GPIOC_BASE, val);
            }
            a if (GPIOD_BASE..GPIOD_BASE + 0x20).contains(&a) => {
                Self::write_gpio_reg(&mut self.gpiod, a - GPIOD_BASE, val);
            }

            // TIM1
            a if (TIM1_BASE..TIM1_BASE + 0x50).contains(&a) => match a - TIM1_BASE {
                0x00 => self.tim1_ctlr1 = val,
                0x04 => self.tim1_ctlr2 = val,
                0x0C => self.tim1_dmaintenr = val,
                0x10 => self.tim1_intfr &= val, // rc_w0
                0x14 => {
                    if (val & 1) != 0 {
                        // SWEVGR.UG: reload shadow RPTCR immediately and assert UIF (+ IRQ41 if UIE)
                        self.tim1_sub_ticks = 0;
                        self.tim1_rptcr_rem = self.tim1_rptcr / 2;
                        self.tim1_intfr |= 1;
                        if (self.tim1_dmaintenr & 1) != 0 {
                            self.pending_irq41 = true;
                        }
                    }
                }
                0x18 => self.tim1_chctlr1 = val,
                0x1C => self.tim1_chctlr2 = val,
                0x20 => self.tim1_ccer = val,
                0x24 => self.tim1_cnt = val,
                0x28 => self.tim1_psc = val,
                0x2C => self.tim1_atrlr = val,
                0x30 => self.tim1_rptcr = val,
                0x34 => self.tim1_ccr[0] = val,
                0x38 => self.tim1_ccr[1] = val,
                0x3C => self.tim1_ccr[2] = val,
                0x40 => self.tim1_ccr[3] = val,
                0x44 => self.tim1_bdtr = val,
                _ => {}
            },

            // TIM3
            a if (TIM3_BASE..TIM3_BASE + 0x50).contains(&a) => match a - TIM3_BASE {
                0x00 => self.tim3_ctlr1 = val,
                0x08 => self.tim3_smcfgr = val,
                0x18 => self.tim3_chctlr1 = val,
                0x20 => self.tim3_ccer = val,
                0x24 => self.tim3_cnt = val & 0xFFFF,
                0x28 => self.tim3_psc = val,
                0x2C => self.tim3_atrlr = val,
                _ => {}
            },

            // ADC1 / ADC2
            a if (ADC1_BASE..ADC1_BASE + 0x60).contains(&a) => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 9)) == 0 {
                    self.periph_clock_gate_violation = true;
                } else {
                    match a - ADC1_BASE {
                        0x00 => self.adc1_statr &= val, // rc_w0
                        0x04 => self.adc1_ctlr1 = val,
                        0x38 => self.adc1_isqr = val,
                        0x08 => {
                            self.adc1_ctlr2 = val & !((1 << 21) | (1 << 22));
                            if (val & (1 << 2)) != 0 {
                                // Simulate CH32V303 hardware CAL leaving ~2055 + EOC in RDATAR
                                self.adc1_rdatar = 2055;
                                self.adc1_statr |= 1 << 1;
                            }
                            if (val & (1 << 21)) != 0 && (self.adc1_ctlr2 & 1) != 0 {
                                // JSWSTART dual injected simultaneous (slave requires DUALMOD=5 + ADC2.ADON=1 + ADC2.JEXTTRIG=1)
                                self.adc_jswstart_count += 1;
                                self.adc1_statr |= 1 << 2;
                                if (self.adc1_ctlr1 & (0x05 << 16)) != 0
                                    && (self.adc2_ctlr2 & 1) != 0
                                    && (self.adc2_ctlr2 & (1 << 15)) != 0
                                {
                                    self.adc2_statr |= 1 << 2;
                                }
                            }
                            if (val & (1 << 22)) != 0 {
                                self.adc1_statr |= 1 << 1;
                            }
                        }
                        _ => {}
                    }
                }
            }
            a if (ADC2_BASE..ADC2_BASE + 0x60).contains(&a) => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 10)) == 0 {
                    self.periph_clock_gate_violation = true;
                } else {
                    match a - ADC2_BASE {
                        0x00 => self.adc2_statr &= val, // rc_w0
                        0x04 => self.adc2_ctlr1 = val,
                        0x38 => self.adc2_isqr = val,
                        0x08 => {
                            self.adc2_ctlr2 = val & !((1 << 21) | (1 << 22));
                            if (val & (1 << 2)) != 0 {
                                // Simulate CH32V303 hardware CAL leaving ~2055 + EOC in RDATAR
                                self.adc2_rdatar = 2055;
                                self.adc2_statr |= 1 << 1;
                            }
                            if (val & (1 << 21)) != 0 {
                                self.adc2_statr |= 1 << 2;
                            }
                            if (val & (1 << 22)) != 0 {
                                self.adc2_statr |= 1 << 1;
                            }
                        }
                        _ => {}
                    }
                }
            }

            // SPI1
            a if (SPI1_BASE..SPI1_BASE + 0x20).contains(&a) => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & (1 << 12)) == 0 {
                    self.periph_clock_gate_violation = true;
                } else {
                    match a - SPI1_BASE {
                        0x00 => self.spi1_ctlr1 = val,
                        0x0C => {
                            self.spi1_tx_bytes += 1;
                            let raw16 = (self.enc_15b & 0x7FFF) << 1;
                            let reply = [0u8, 0u8, (raw16 >> 8) as u8, (raw16 & 0xFF) as u8];
                            self.spi1_rx_byte = reply[self.spi1_pos & 3];
                            self.spi1_pos = (self.spi1_pos + 1) & 3;
                            self.spi1_rxne = true;
                        }
                        _ => {}
                    }
                }
            }

            // USART3 + DMA1_CH2 (TX) + DMA1_CH3 (RX)
            a if (USART3_BASE..USART3_BASE + 0x20).contains(&a) => match a - USART3_BASE {
                0x00 => {
                    // rc_w0 for TC (bit 6) and RXNE (bit 5)
                    self.usart3_statr &= val | !0x60;
                }
                0x04 => {
                    if !self.usart3_baud_ok() {
                        self.usart3_baud_violation = true;
                    } else {
                        self.usart3_tx_fifo.push_back((val & 0xFF) as u8);
                        self.usart3_statr |= 0xC0;
                    }
                }
                0x08 => {
                    // Faithful CH32V303 silicon rule: writing BRR while UE=1 corrupts baud divider!
                    if (self.usart3_ctlr1 & (1 << 13)) != 0 {
                        self.usart3_baud_violation = true;
                    } else {
                        self.usart3_brr = val;
                    }
                }
                0x0C => {
                    // Faithful RS-485 bus glitch rule: clearing UE while PB10 is still AF_PP
                    // (instead of OUT_PP latched HIGH) glitches PB10 LOW on shared /dev/ttyS5!
                    let pb10_mode = (self.gpiob[1] >> 8) & 0xF;
                    let pb10_held_high = pb10_mode == 0b0011 && (self.gpiob[3] & (1 << 10)) != 0;
                    if (self.usart3_ctlr1 & (1 << 13)) != 0
                        && (val & (1 << 13)) == 0
                        && !pb10_held_high
                    {
                        self.usart3_ue_glitch_count += 1;
                    }
                    self.usart3_ctlr1 = val;
                }
                0x14 => {
                    self.usart3_ctlr3 = val;
                    self.maybe_run_dma1_ch2_tx();
                }
                _ => {}
            },
            a if (DMA1_BASE..DMA1_BASE + 0x80).contains(&a) => {
                let ch2 = DMA1_BASE + 0x08 + 20;
                let ch3 = DMA1_BASE + 0x08 + 2 * 20;
                if a == DMA1_BASE + 0x04 {
                    // INTFCR: clear GIF/TCIF/HTIF/TEIF bits
                    if (val & (1 << 4)) != 0 {
                        self.dma1_intfr &= !(0xF << 4);
                    } else {
                        self.dma1_intfr &= !val;
                    }
                } else if (ch2..ch2 + 20).contains(&a) {
                    match a - ch2 {
                        0x00 => {
                            self.dma1_ch2_cfgr = val;
                            self.maybe_run_dma1_ch2_tx();
                        }
                        0x04 => self.dma1_ch2_cntr = val & 0xFFFF,
                        0x08 => self.dma1_ch2_paddr = val,
                        0x0C => self.dma1_ch2_maddr = val,
                        _ => {}
                    }
                } else if (ch3..ch3 + 20).contains(&a) {
                    match a - ch3 {
                        0x00 => self.dma1_ch3_cfgr = val,
                        0x04 => self.dma1_ch3_cntr = val,
                        0x08 => self.dma1_ch3_paddr = val,
                        0x0C => self.dma1_ch3_maddr = val,
                        _ => {}
                    }
                }
            }

            // IWDG
            a if (IWDG_BASE..IWDG_BASE + 0x20).contains(&a) => match a - IWDG_BASE {
                0x00 => match val & 0xFFFF {
                    0x5555 => self.iwdg_unlocked = true,
                    0xCCCC => {
                        let was_enabled = self.iwdg_enabled;
                        self.iwdg_enabled = true;
                        if !was_enabled {
                            self.reload_iwdg_counter();
                        }
                    }
                    0xAAAA => self.reload_iwdg_counter(),
                    _ => {}
                },
                0x04 if self.iwdg_unlocked => {
                    self.iwdg_pscr = val & 0x7;
                    self.iwdg_busy_reads = 2;
                    self.reload_iwdg_counter();
                }
                0x08 if self.iwdg_unlocked => {
                    self.iwdg_rldr = val & 0x0FFF;
                    self.iwdg_busy_reads = 2;
                    self.reload_iwdg_counter();
                }
                _ => {}
            },

            // PFIC / STK
            a if a == PFIC_BASE + 0xD10 => self.pfic_sctlr = val,
            a if (PFIC_BASE..PFIC_BASE + 0x500).contains(&a) => {
                let off = a - PFIC_BASE;
                match off {
                    0x040 => self.pfic_ithresdr = val,
                    0x050 => self.pfic_vtfidr = val,
                    0x060..=0x06C => self.pfic_vtfaddr[((off - 0x060) / 4) as usize] = val,
                    0x100..=0x10C => self.pfic_ienr[((off - 0x100) / 4) as usize] |= val,
                    0x180..=0x18C => self.pfic_ienr[((off - 0x180) / 4) as usize] &= !val,
                    0x280..=0x28C => {
                        let word = (off - 0x280) / 4;
                        if word == 1 {
                            if (val & (1 << (39 - 32))) != 0 {
                                self.pending_irq39 = false;
                            }
                            if (val & (1 << (41 - 32))) != 0 {
                                self.pending_irq41 = false;
                            }
                        }
                    }
                    _ => {}
                }
            }
            a if (STK_BASE..STK_BASE + 0x20).contains(&a) => match a - STK_BASE {
                0x00 => self.stk_ctlr = val,
                0x04 => self.stk_sr = val,
                0x08 => self.stk_cycles = (self.stk_cycles & 0xFFFF_FFFF_0000_0000) | (val as u64),
                0x0C => {
                    self.stk_cycles = (self.stk_cycles & 0x0000_0000_FFFF_FFFF) | ((val as u64) << 32)
                }
                _ => {}
            },

            _ => {}
        }
        Ok(())
    }

    fn take_pending_irq(&mut self) -> Option<u32> {
        let ien1 = self.pfic_ienr[1];
        let thres = self.pfic_ithresdr as u8;
        if self.pending_irq39
            && (ien1 & (1 << (39 - 32))) != 0
            && (thres == 0 || self.pfic_iprior[39] < thres)
        {
            self.pending_irq39 = false;
            return Some(39);
        }
        if self.pending_irq41
            && (ien1 & (1 << (41 - 32))) != 0
            && (thres == 0 || self.pfic_iprior[41] < thres)
        {
            self.pending_irq41 = false;
            return Some(41);
        }
        None
    }

    fn vtf_target(&self, irq: u32) -> Option<u32> {
        for ch in 0..4usize {
            let id = (self.pfic_vtfidr >> (ch * 8)) & 0xFF;
            let addr = self.pfic_vtfaddr[ch];
            if (addr & 1) != 0 && id == irq {
                return Some(addr & !1);
            }
        }
        None
    }
}
