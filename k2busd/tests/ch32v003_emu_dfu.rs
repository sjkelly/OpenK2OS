//! End-to-end instruction-level `WCH CH32V003` (`QingKe V2A`, `RV32EC`) silicon emulator,
//! virtual `CS1237` strain-gauge ADC + stepper motor plant, and factory `0xFC`/`0xF0` (`64 B`)
//! bootloader DFU test suite executing the real cross-compiled `k2belt-ch32v003.bin` binary!

mod ch32_emu;

use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};

use ch32_emu::rv32::{BusFault, MemoryBus, Rv32Cpu, StepOutcome};
use k2belt_core::{
    crc8_smbus, steps_to_edges, ADDR_BELT_X, ADDR_BELT_Y, BAUD_CODE_1250000, BAUD_CODE_230400,
    BAUD_CODE_625000, CAL_FLASH_ADDR, CS1237_CFG_40HZ, FUNC_ENTER_BOOT, FUNC_MOVE, FUNC_READ_ADC,
    FUNC_READ_FLASH, FUNC_READ_TAG, FUNC_SET_BAUD, FUNC_VERSION, FUNC_WRITE_FLASH, FW_TAG,
    SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1,
};
use k2busd::dfu::{
    crc16_buypass, flash_belt_c03, inspect_belt_image, probe_belt_c03_ex, BeltFlashOpts, DfuPort,
    BELT_FLASH_BASE, BELT_MAX_APP_BYTES, DFU_ADDR_BOOT_BELT, DFU_END_ACK, DFU_FUNC_BOOT_ASSIGN_ADDR,
    DFU_FUNC_BOOT_GET_UID, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK,
};
use k2busd::proto::{build_frame, find_reply, parse_frame, ParsedFrame};

const FLASH_TOTAL: usize = 16 * 1024;
const BOOT_SIZE: usize = 8 * 1024; // 0x0800_0000..0x0800_1FFF
const CAL_OFFSET: usize = 0x3C00; // 0x0800_3C00..0x0800_3FFF
const SRAM_SIZE: usize = 2 * 1024; // 0x2000_0000..0x2000_07FF

/// Exact factory calibration archived from live K2 Plus `0x21` (X belt):
/// `place = 842`, `idle_adc = -1249008`, `full_adc = -1450510` -> `135.07 N` at `adc = -1199348`.
const LIVE_X_CAL_12B: [u8; 12] = [
    0x00, 0x00, 0x03, 0x4A, 0xFF, 0xEC, 0xF1, 0x10, 0xFF, 0xE9, 0xDD, 0xF2,
];
const LIVE_X_ADC: i32 = -1_199_348;

/// Exact factory calibration archived from live K2 Plus `0x22` (Y belt):
const LIVE_Y_CAL_12B: [u8; 12] = [
    0x00, 0x00, 0x03, 0x42, 0xFF, 0xF0, 0x9D, 0x11, 0xFF, 0xED, 0xA2, 0x85,
];
const LIVE_Y_ADC: i32 = -936_945;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root")
        .to_path_buf()
}

fn elf32_to_stamped_belt_bin(elf_bytes: &[u8]) -> Result<Vec<u8>, String> {
    if elf_bytes.len() < 52 || &elf_bytes[0..4] != b"\x7FELF" || elf_bytes[4] != 1 {
        return Err("invalid ELF32".into());
    }
    let e_phoff = u32::from_le_bytes(elf_bytes[28..32].try_into().unwrap()) as usize;
    let e_phentsize = u16::from_le_bytes(elf_bytes[42..44].try_into().unwrap()) as usize;
    let e_phnum = u16::from_le_bytes(elf_bytes[44..46].try_into().unwrap()) as usize;
    let mut segs = Vec::new();
    let mut min_lma = usize::MAX;
    let mut max_end = 0usize;
    for i in 0..e_phnum {
        let ph = &elf_bytes[e_phoff + i * e_phentsize..e_phoff + i * e_phentsize + 32];
        let p_type = u32::from_le_bytes(ph[0..4].try_into().unwrap());
        let p_offset = u32::from_le_bytes(ph[4..8].try_into().unwrap()) as usize;
        let p_paddr = u32::from_le_bytes(ph[12..16].try_into().unwrap()) as usize;
        let p_filesz = u32::from_le_bytes(ph[16..20].try_into().unwrap()) as usize;
        if p_type == 1 && p_filesz > 0 && p_paddr >= 0x0000_2000 {
            min_lma = min_lma.min(p_paddr);
            max_end = max_end.max(p_paddr + p_filesz);
            segs.push((p_paddr, &elf_bytes[p_offset..p_offset + p_filesz]));
        }
    }
    if min_lma != 0x0000_2000 || max_end <= min_lma + 0x220 {
        return Err(format!(
            "unexpected CH32V003 LMA bounds 0x{min_lma:08x}..0x{max_end:08x}"
        ));
    }
    let mut bin = vec![0u8; max_end - min_lma];
    for (paddr, data) in segs {
        let dst = paddr - min_lma;
        bin[dst..dst + data.len()].copy_from_slice(data);
    }
    bin[0x20C..0x212].fill(0);
    let crc = crc16_buypass(&bin);
    let len = bin.len() as u32;
    bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
    bin[0x20E..0x212].copy_from_slice(&len.to_le_bytes());
    Ok(bin)
}

fn load_k2belt_bin() -> Result<Vec<u8>, String> {
    if let Ok(dir) = std::env::var("K2BELT_FW_DIR") {
        for cand in [
            Path::new(&dir).join("k2belt-ch32v003.bin"),
            Path::new(&dir).join("share/k2belt/k2belt-ch32v003.bin"),
        ] {
            if cand.is_file() {
                return fs::read(&cand).map_err(|e| format!("read {}: {e}", cand.display()));
            }
        }
    }
    let elf = workspace_root().join("target/riscv32e-unknown-none-elf/release/k2belt_ch32v003");
    if elf.is_file() {
        let raw = fs::read(&elf).map_err(|e| format!("read {}: {e}", elf.display()))?;
        return elf32_to_stamped_belt_bin(&raw);
    }
    Err("k2belt-ch32v003.bin not found: set K2BELT_FW_DIR or build k2belt-fw first".into())
}

fn make_synthetic_stock_bet0_bin() -> Vec<u8> {
    let mut bin = vec![0u8; 1024];
    // +0x000: j +0x220 (0x2200006F)
    bin[0..4].copy_from_slice(&0x2200_006Fu32.to_le_bytes());
    // Mode-3 vectors at +0x008, +0x00C, +0x080, +0x098 -> 0x0000_2220
    let target = 0x0000_2220u32.to_le_bytes();
    for &idx in &[2usize, 3, 32, 38] {
        bin[idx * 4..idx * 4 + 4].copy_from_slice(&target);
    }
    bin[0x200..0x20C].copy_from_slice(b"bet0_000_001");
    let len = bin.len() as u32;
    bin[0x20C..0x212].fill(0);
    let crc = crc16_buypass(&bin);
    bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
    bin[0x20E..0x212].copy_from_slice(&len.to_le_bytes());
    bin
}

/// Virtual Chipsea `CS1237` 24-bit strain-gauge ADC wired to `PC5` (`SCLK`) and `PC6` (`DOUT/~DRDY`).
/// Models both 27-clock ADC reads and full 46-clock `0x65` (write config) / `0x56` (read config)
/// register handshakes (booting at `0x0C` = `10 Hz` and promoting to `0x1C` = `40 Hz`!).
struct VirtualCs1237 {
    adc_value: i32,
    reg_cfg: u8,
    drdy_low: bool,
    shift_bits: u32,
    clocks_seen: u8,
    cmd_bits: u8,
    cfg_in: u8,
    cfg_writes: u32,
    cfg_reads: u32,
    prev_sclk: bool,
    sclk_high_ticks: u32,
    max_sclk_high_ticks: u32,
    reads_completed: u32,
    ticks_until_next_drdy: u32,
}

impl VirtualCs1237 {
    fn new(adc_value: i32) -> Self {
        Self {
            adc_value,
            reg_cfg: 0x0C, // Power-on default: 10 Hz, PGA 128x, Ch A
            drdy_low: true, // Ready immediately at boot
            shift_bits: ((adc_value as u32) & 0x00FF_FFFF) << 3 | 0x7,
            clocks_seen: 0,
            cmd_bits: 0,
            cfg_in: 0,
            cfg_writes: 0,
            cfg_reads: 0,
            prev_sclk: false,
            sclk_high_ticks: 0,
            max_sclk_high_ticks: 0,
            reads_completed: 0,
            ticks_until_next_drdy: 0,
        }
    }

    fn conv_period_ticks(&self) -> u32 {
        match (self.reg_cfg >> 4) & 0x03 {
            0b01 => 50,  // 40 Hz (4x faster than 10 Hz in fast sim)
            0b10 => 10,  // 640 Hz
            0b11 => 5,   // 1280 Hz
            _ => 200,    // 10 Hz default
        }
    }

    fn on_sclk_change(&mut self, sclk_high: bool, pc6_is_out: bool, pc6_out_high: bool) {
        if sclk_high && !self.prev_sclk {
            if self.clocks_seen == 0 {
                self.shift_bits = (((self.adc_value as u32) & 0x00FF_FFFF) << 3) | 0x7;
                self.cmd_bits = 0;
                self.cfg_in = 0;
            }
            self.clocks_seen = self.clocks_seen.saturating_add(1);
            match self.clocks_seen {
                27 => {
                    self.drdy_low = false;
                    self.reads_completed += 1;
                    self.ticks_until_next_drdy = self.conv_period_ticks();
                }
                30..=36 if pc6_is_out => {
                    self.cmd_bits = (self.cmd_bits << 1) | u8::from(pc6_out_high);
                }
                38..=45 if self.cmd_bits == 0x65 && pc6_is_out => {
                    self.cfg_in = (self.cfg_in << 1) | u8::from(pc6_out_high);
                    if self.clocks_seen == 45 {
                        self.reg_cfg = self.cfg_in;
                        self.cfg_writes += 1;
                    }
                }
                45 if self.cmd_bits == 0x56 => {
                    self.cfg_reads += 1;
                }
                46 => {
                    self.drdy_low = false;
                    self.clocks_seen = 0;
                    self.ticks_until_next_drdy = self.conv_period_ticks();
                }
                _ => {}
            }
        }
        if !sclk_high {
            self.sclk_high_ticks = 0;
        }
        self.prev_sclk = sclk_high;
    }

    fn on_50us_tick(&mut self) {
        if self.prev_sclk {
            self.sclk_high_ticks += 1;
            self.max_sclk_high_ticks = self.max_sclk_high_ticks.max(self.sclk_high_ticks);
        }
        if !self.drdy_low && self.ticks_until_next_drdy > 0 {
            self.ticks_until_next_drdy -= 1;
            if self.ticks_until_next_drdy == 0 {
                self.drdy_low = true;
                self.clocks_seen = 0;
            }
        }
    }

    fn dout_high(&self) -> bool {
        if self.clocks_seen == 0 {
            !self.drdy_low
        } else if self.clocks_seen <= 27 {
            let bit_idx = 27 - self.clocks_seen;
            ((self.shift_bits >> bit_idx) & 1) != 0
        } else if (38..=45).contains(&self.clocks_seen) && self.cmd_bits == 0x56 {
            let bit_idx = 45 - self.clocks_seen;
            ((self.reg_cfg >> bit_idx) & 1) != 0
        } else {
            true
        }
    }
}

/// Complete WCH `CH32V003` SoC peripheral & memory model (`16 KiB` Flash, `2 KiB` SRAM).
struct Ch32V003Soc {
    flash: [u8; FLASH_TOTAL],
    sram: [u8; SRAM_SIZE],
    pc3_strap_high: bool, // false -> 0x21 (X), true -> 0x22 (Y)

    // Clocks & AFIO
    rcc_ctlr: u32,
    rcc_cfgr0: u32,
    rcc_ahb: u32,
    rcc_apb2: u32,
    rcc_apb1: u32,
    afio_pcfr1: u32,

    // Flash controller
    flash_actlr: u32,
    flash_statr: u32,
    flash_ctlr: u32,
    flash_addr: u32,
    key_stage: u8,
    modekey_stage: u8,
    cal_erases: u32,
    cal_halfwords_written: u32,

    // GPIOC & GPIOD
    gpioc_cfglr: u32,
    gpioc_outdr: u32,
    gpiod_cfglr: u32,
    gpiod_outdr: u32,

    // Stepper telemetry (PD2 STEP, PD4 ~ENABLE, PC7 DIR)
    step_toggles_while_enabled: u32,
    last_step_dir_tighten: bool,
    step_toggles_while_disabled: u32,

    // USART1 (0x4001_3800) + DMA1_Channel5 circular RX (0x4002_0058)
    usart_brr: u32,
    usart_ctlr1: u32,
    usart_ctlr3: u32,
    usart_rx_fifo: VecDeque<u8>,
    usart_tx_out: Vec<u8>,
    usart_irq_pending: bool,
    dma_ch5_cfgr: u32,
    dma_ch5_cntr: u32,
    dma_ch5_reload: u32,
    dma_ch5_paddr: u32,
    dma_ch5_maddr: u32,
    dma_ch5_rx_bytes: u64,

    // TIM2 (0x4000_0000)
    tim2_ctlr1: u32,
    tim2_dmaintenr: u32,
    tim2_intfr: u32,
    tim2_psc: u32,
    tim2_atrlr: u32,
    tim2_irq_pending: bool,

    // STK (6 MHz free-running) & IWDG
    stk_ctlr: u32,
    stk_cntl: u32,
    iwdg_enabled: bool,
    iwdg_reloads: u32,

    // PFIC (0xE000_E000)
    pfic_ienr2: u32,
    pfic_sctlr: u32,
    sysreset_requested: bool,

    // Virtual CS1237 strain-gauge ADC
    cs1237: VirtualCs1237,
}

impl Ch32V003Soc {
    fn new(pc3_strap_high: bool, cal12: [u8; 12], adc_val: i32) -> Self {
        let mut flash = [0xFFu8; FLASH_TOTAL];
        flash[CAL_OFFSET..CAL_OFFSET + 12].copy_from_slice(&cal12);
        Self {
            flash,
            sram: [0u8; SRAM_SIZE],
            pc3_strap_high,
            rcc_ctlr: 0x0000_0003, // HSION | HSIRDY
            rcc_cfgr0: 0,
            rcc_ahb: 0,
            rcc_apb2: 0,
            rcc_apb1: 0,
            afio_pcfr1: 0,
            flash_actlr: 0,
            flash_statr: 0,
            flash_ctlr: (1 << 7) | (1 << 15), // LOCK | FLOCK
            flash_addr: 0,
            key_stage: 0,
            modekey_stage: 0,
            cal_erases: 0,
            cal_halfwords_written: 0,
            gpioc_cfglr: 0x4444_4444,
            gpioc_outdr: 0,
            gpiod_cfglr: 0x4444_4444,
            gpiod_outdr: 1 << 4, // PD4 HIGH
            step_toggles_while_enabled: 0,
            last_step_dir_tighten: false,
            step_toggles_while_disabled: 0,
            usart_brr: 0,
            usart_ctlr1: 0,
            usart_ctlr3: 0,
            usart_rx_fifo: VecDeque::new(),
            usart_tx_out: Vec::new(),
            usart_irq_pending: false,
            dma_ch5_cfgr: 0,
            dma_ch5_cntr: 0,
            dma_ch5_reload: 0,
            dma_ch5_paddr: 0,
            dma_ch5_maddr: 0,
            dma_ch5_rx_bytes: 0,
            tim2_ctlr1: 0,
            tim2_dmaintenr: 0,
            tim2_intfr: 0,
            tim2_psc: 0,
            tim2_atrlr: 0,
            tim2_irq_pending: false,
            stk_ctlr: 0,
            stk_cntl: 0,
            iwdg_enabled: false,
            iwdg_reloads: 0,
            pfic_ienr2: 0,
            pfic_sctlr: 0,
            sysreset_requested: false,
            cs1237: VirtualCs1237::new(adc_val),
        }
    }

    fn reset_peripherals(&mut self) {
        self.sram.fill(0);
        self.rcc_ctlr = 0x0000_0003;
        self.rcc_cfgr0 = 0;
        self.rcc_ahb = 0;
        self.rcc_apb2 = 0;
        self.rcc_apb1 = 0;
        self.afio_pcfr1 = 0;
        self.flash_actlr = 0;
        self.flash_statr = 0;
        self.flash_ctlr = (1 << 7) | (1 << 15);
        self.key_stage = 0;
        self.modekey_stage = 0;
        self.usart_ctlr3 = 0;
        self.usart_rx_fifo.clear();
        self.usart_tx_out.clear();
        self.usart_irq_pending = false;
        self.dma_ch5_cfgr = 0;
        self.dma_ch5_cntr = 0;
        self.dma_ch5_reload = 0;
        self.dma_ch5_paddr = 0;
        self.dma_ch5_maddr = 0;
        self.dma_ch5_rx_bytes = 0;
        self.tim2_irq_pending = false;
        self.pfic_ienr2 = 0;
        self.pfic_sctlr = 0;
        self.sysreset_requested = false;
        self.gpiod_outdr = 1 << 4;
    }

    fn flash_offset(addr: u32) -> Option<usize> {
        if addr < FLASH_TOTAL as u32 {
            Some(addr as usize)
        } else if (0x0800_0000..0x0800_0000 + FLASH_TOTAL as u32).contains(&addr) {
            Some((addr - 0x0800_0000) as usize)
        } else {
            None
        }
    }

    fn sram_offset(addr: u32) -> Option<usize> {
        if (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32).contains(&addr) {
            Some((addr - 0x2000_0000) as usize)
        } else {
            None
        }
    }

    fn update_gpiod(&mut self, new_outdr: u32) {
        let old_step = (self.gpiod_outdr & (1 << 2)) != 0;
        let new_step = (new_outdr & (1 << 2)) != 0;
        let en_active = (new_outdr & (1 << 4)) == 0; // Active-LOW PD4
        if old_step != new_step {
            if en_active {
                self.step_toggles_while_enabled += 1;
                self.last_step_dir_tighten = (self.gpioc_outdr & (1 << 7)) != 0;
            } else {
                self.step_toggles_while_disabled += 1;
            }
        }
        self.gpiod_outdr = new_outdr & 0xFF;
    }

    fn update_gpioc(&mut self, new_outdr: u32) {
        self.gpioc_outdr = new_outdr & 0xFF;
        let pc6_is_out = ((self.gpioc_cfglr >> 24) & 0x03) != 0;
        let pc6_out_high = (self.gpioc_outdr & (1 << 6)) != 0;
        self.cs1237.on_sclk_change(
            (self.gpioc_outdr & (1 << 5)) != 0,
            pc6_is_out,
            pc6_out_high,
        );
    }

    fn tick_50us(&mut self) {
        if (self.stk_ctlr & 1) != 0 {
            self.stk_cntl = self.stk_cntl.wrapping_add(300); // 6 MHz * 50 us
        }
        self.cs1237.on_50us_tick();
        if (self.tim2_ctlr1 & 1) != 0 {
            self.tim2_intfr |= 1;
            if (self.tim2_dmaintenr & 1) != 0 {
                self.tim2_irq_pending = true;
            }
        }
    }

    fn push_rx_byte(&mut self, b: u8) {
        let ue = (self.usart_ctlr1 & (1 << 13)) != 0;
        let re = (self.usart_ctlr1 & (1 << 2)) != 0;
        if !ue || !re {
            return;
        }
        // Hardware circular DMA1_Channel5 RX (`USART1_CTLR3.DMAR=1`, `DMA1EN=1`, `CH5.EN=1`)
        if (self.usart_ctlr3 & (1 << 6)) != 0
            && (self.rcc_ahb & (1 << 0)) != 0
            && (self.dma_ch5_cfgr & 1) != 0
            && self.dma_ch5_paddr == 0x4001_3804
            && self.dma_ch5_reload > 0
        {
            if let Some(base_off) = Self::sram_offset(self.dma_ch5_maddr) {
                let len = self.dma_ch5_reload as usize;
                if base_off + len <= SRAM_SIZE {
                    let rem = self.dma_ch5_cntr.clamp(1, self.dma_ch5_reload) as usize;
                    let idx = (len - rem) % len;
                    self.sram[base_off + idx] = b;
                    self.dma_ch5_cntr = if rem <= 1 {
                        self.dma_ch5_reload
                    } else {
                        (rem - 1) as u32
                    };
                    self.dma_ch5_rx_bytes += 1;
                    return;
                }
            }
        }
        self.usart_rx_fifo.push_back(b);
        if (self.usart_ctlr1 & (1 << 5)) != 0 {
            self.usart_irq_pending = true;
        }
    }
}

impl MemoryBus for Ch32V003Soc {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault> {
        if let Some(off) = Self::flash_offset(addr) {
            return Ok(self.flash[off]);
        }
        if let Some(off) = Self::sram_offset(addr) {
            return Ok(self.sram[off]);
        }
        let w = self.read_u32(addr & !3)?;
        Ok(((w >> ((addr & 3) * 8)) & 0xFF) as u8)
    }

    fn read_u16(&mut self, addr: u32) -> Result<u16, BusFault> {
        let lo = self.read_u8(addr)? as u16;
        let hi = self.read_u8(addr + 1)? as u16;
        Ok(lo | (hi << 8))
    }

    fn read_u32(&mut self, addr: u32) -> Result<u32, BusFault> {
        if let Some(off) = Self::flash_offset(addr) {
            if off + 4 <= FLASH_TOTAL {
                return Ok(u32::from_le_bytes(
                    self.flash[off..off + 4].try_into().unwrap(),
                ));
            }
            return Err(BusFault::UnmappedRead(addr));
        }
        if let Some(off) = Self::sram_offset(addr) {
            if off + 4 <= SRAM_SIZE {
                return Ok(u32::from_le_bytes(
                    self.sram[off..off + 4].try_into().unwrap(),
                ));
            }
            return Err(BusFault::UnmappedRead(addr));
        }
        match addr {
            0x4002_1000 => Ok(self.rcc_ctlr),
            0x4002_1004 => Ok(self.rcc_cfgr0),
            0x4002_1014 => Ok(self.rcc_ahb),
            0x4002_1018 => Ok(self.rcc_apb2),
            0x4002_101C => Ok(self.rcc_apb1),
            0x4002_0058 => Ok(self.dma_ch5_cfgr),
            0x4002_005C => Ok(self.dma_ch5_cntr),
            0x4002_0060 => Ok(self.dma_ch5_paddr),
            0x4002_0064 => Ok(self.dma_ch5_maddr),
            0x4001_0004 => Ok(self.afio_pcfr1),
            0x4002_2000 => Ok(self.flash_actlr),
            0x4002_200C => Ok(self.flash_statr),
            0x4002_2010 => Ok(self.flash_ctlr),
            0x4001_1000 => Ok(self.gpioc_cfglr),
            0x4001_1008 => {
                let mut indr = self.gpioc_outdr;
                if self.pc3_strap_high {
                    indr |= 1 << 3;
                } else {
                    indr &= !(1 << 3);
                }
                if self.cs1237.dout_high() {
                    indr |= 1 << 6;
                } else {
                    indr &= !(1 << 6);
                }
                Ok(indr)
            }
            0x4001_100C => Ok(self.gpioc_outdr),
            0x4001_1400 => Ok(self.gpiod_cfglr),
            0x4001_1408 | 0x4001_140C => Ok(self.gpiod_outdr),
            0x4001_3800 => {
                let mut sr = (1 << 7) | (1 << 6); // TXE | TC always ready
                if !self.usart_rx_fifo.is_empty() {
                    sr |= 1 << 5; // RXNE
                }
                Ok(sr)
            }
            0x4001_3804 => {
                let b = self.usart_rx_fifo.pop_front().unwrap_or(0);
                if self.usart_rx_fifo.is_empty() {
                    self.usart_irq_pending = false;
                }
                Ok(b as u32)
            }
            0x4001_3808 => Ok(self.usart_brr),
            0x4001_380C => Ok(self.usart_ctlr1),
            0x4001_3814 => Ok(self.usart_ctlr3),
            0x4000_0000 => Ok(self.tim2_ctlr1),
            0x4000_0010 => Ok(self.tim2_intfr),
            0x4000_300C => Ok(0), // IWDG_STATR ready
            0xE000_F008 => {
                if (self.stk_ctlr & 1) != 0 {
                    self.stk_cntl = self.stk_cntl.wrapping_add(2);
                }
                Ok(self.stk_cntl)
            }
            0xE000_ED10 => Ok(self.pfic_sctlr),
            0xE000_E000..=0xE000_FFFF => Ok(0),
            _ => Err(BusFault::UnmappedRead(addr)),
        }
    }

    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault> {
        if let Some(off) = Self::sram_offset(addr) {
            self.sram[off] = val;
            return Ok(());
        }
        if (0xE000_E400..0xE000_E500).contains(&addr) {
            return Ok(()); // PFIC IPRIOR byte write
        }
        Err(BusFault::UnmappedWrite(addr))
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault> {
        if let Some(off) = Self::sram_offset(addr) {
            if off + 2 <= SRAM_SIZE {
                self.sram[off..off + 2].copy_from_slice(&val.to_le_bytes());
                return Ok(());
            }
            return Err(BusFault::UnmappedWrite(addr));
        }
        // Flash halfword programming strictly restricted to 0x0800_3C00..0x0800_3C40!
        if (CAL_FLASH_ADDR..CAL_FLASH_ADDR + 64).contains(&addr) {
            if (self.flash_ctlr & (1 << 0)) == 0 || (self.flash_ctlr & (1 << 7)) != 0 {
                return Err(BusFault::FlashCtrlWriteViolation(addr));
            }
            let off = (addr - 0x0800_0000) as usize;
            let cur = u16::from_le_bytes([self.flash[off], self.flash[off + 1]]);
            let next = cur & val; // Real NOR flash AND behavior
            self.flash[off..off + 2].copy_from_slice(&next.to_le_bytes());
            self.cal_halfwords_written += 1;
            return Ok(());
        }
        if (0x0800_0000..0x0800_4000).contains(&addr) || addr < 0x4000 {
            return Err(BusFault::FlashCtrlWriteViolation(addr));
        }
        Err(BusFault::UnmappedWrite(addr))
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault> {
        if let Some(off) = Self::sram_offset(addr) {
            if off + 4 <= SRAM_SIZE {
                self.sram[off..off + 4].copy_from_slice(&val.to_le_bytes());
                return Ok(());
            }
            return Err(BusFault::UnmappedWrite(addr));
        }
        match addr {
            0x4002_1000 => {
                let mut v = val;
                if (v & (1 << 0)) != 0 {
                    v |= 1 << 1;
                }
                if (v & (1 << 16)) != 0 {
                    v |= 1 << 17;
                }
                if (v & (1 << 24)) != 0 {
                    v |= 1 << 25;
                } else {
                    v &= !(1 << 25);
                }
                self.rcc_ctlr = v;
                Ok(())
            }
            0x4002_1004 => {
                let sw = val & 0x03;
                self.rcc_cfgr0 = (val & !0x0C) | (sw << 2);
                Ok(())
            }
            0x4002_1014 => {
                self.rcc_ahb = val;
                Ok(())
            }
            0x4002_1018 => {
                self.rcc_apb2 = val;
                Ok(())
            }
            0x4002_0058 => {
                self.dma_ch5_cfgr = val;
                Ok(())
            }
            0x4002_005C => {
                self.dma_ch5_cntr = val & 0xFFFF;
                self.dma_ch5_reload = val & 0xFFFF;
                Ok(())
            }
            0x4002_0060 => {
                self.dma_ch5_paddr = val;
                Ok(())
            }
            0x4002_0064 => {
                self.dma_ch5_maddr = val;
                Ok(())
            }
            0x4002_101C => {
                self.rcc_apb1 = val;
                Ok(())
            }
            0x4001_0004 => {
                self.afio_pcfr1 = val;
                Ok(())
            }
            0x4002_2000 => {
                self.flash_actlr = val;
                Ok(())
            }
            0x4002_2004 => {
                if self.key_stage == 0 && val == 0x4567_0123 {
                    self.key_stage = 1;
                } else if self.key_stage == 1 && val == 0xCDEF_89AB {
                    self.flash_ctlr &= !(1 << 7); // clear LOCK
                    self.key_stage = 0;
                } else {
                    self.key_stage = 0;
                }
                Ok(())
            }
            0x4002_2024 => {
                if self.modekey_stage == 0 && val == 0x4567_0123 {
                    self.modekey_stage = 1;
                } else if self.modekey_stage == 1 && val == 0xCDEF_89AB {
                    self.flash_ctlr &= !(1 << 15); // clear FLOCK
                    self.modekey_stage = 0;
                } else {
                    self.modekey_stage = 0;
                }
                Ok(())
            }
            0x4002_200C => {
                self.flash_statr &= !val;
                Ok(())
            }
            0x4002_2010 => {
                self.flash_ctlr = val;
                if (val & (1 << 6)) != 0 && (val & (1 << 17)) != 0 {
                    // 64-byte Fast Page Erase: strictly allow ONLY 0x0800_3C00!
                    if self.flash_addr != CAL_FLASH_ADDR {
                        return Err(BusFault::FlashCtrlWriteViolation(self.flash_addr));
                    }
                    self.flash[CAL_OFFSET..CAL_OFFSET + 64].fill(0xFF);
                    self.cal_erases += 1;
                    self.flash_ctlr &= !(1 << 6);
                }
                Ok(())
            }
            0x4002_2014 => {
                if val != CAL_FLASH_ADDR {
                    return Err(BusFault::FlashCtrlWriteViolation(val));
                }
                self.flash_addr = val;
                Ok(())
            }
            0x4001_1000 => {
                self.gpioc_cfglr = val;
                Ok(())
            }
            0x4001_100C => {
                self.update_gpioc(val);
                Ok(())
            }
            0x4001_1010 => {
                let mut o = self.gpioc_outdr;
                o |= val & 0xFFFF;
                o &= !(val >> 16);
                self.update_gpioc(o);
                Ok(())
            }
            0x4001_1014 => {
                let o = self.gpioc_outdr & !(val & 0xFFFF);
                self.update_gpioc(o);
                Ok(())
            }
            0x4001_1400 => {
                self.gpiod_cfglr = val;
                Ok(())
            }
            0x4001_140C => {
                self.update_gpiod(val);
                Ok(())
            }
            0x4001_1410 => {
                let mut o = self.gpiod_outdr;
                o |= val & 0xFFFF;
                o &= !(val >> 16);
                self.update_gpiod(o);
                Ok(())
            }
            0x4001_1414 => {
                let o = self.gpiod_outdr & !(val & 0xFFFF);
                self.update_gpiod(o);
                Ok(())
            }
            0x4001_3804 => {
                self.usart_tx_out.push((val & 0xFF) as u8);
                Ok(())
            }
            0x4001_3808 => {
                self.usart_brr = val;
                Ok(())
            }
            0x4001_380C => {
                self.usart_ctlr1 = val;
                Ok(())
            }
            0x4001_3810 => Ok(()),
            0x4001_3814 => {
                self.usart_ctlr3 = val;
                Ok(())
            }
            0x4000_0000 => {
                self.tim2_ctlr1 = val;
                Ok(())
            }
            0x4000_000C => {
                self.tim2_dmaintenr = val;
                Ok(())
            }
            0x4000_0010 => {
                self.tim2_intfr = val;
                if (val & 1) == 0 {
                    self.tim2_irq_pending = false;
                }
                Ok(())
            }
            0x4000_0014 | 0x4000_0024 => Ok(()),
            0x4000_0028 => {
                self.tim2_psc = val;
                Ok(())
            }
            0x4000_002C => {
                self.tim2_atrlr = val;
                Ok(())
            }
            0x4000_3000 => {
                if val == 0xCCCC {
                    self.iwdg_enabled = true;
                } else if val == 0xAAAA {
                    self.iwdg_reloads += 1;
                }
                Ok(())
            }
            0x4000_3004 | 0x4000_3008 => Ok(()),
            0xE000_E048 => {
                if val == 0xBEEF_0080 {
                    self.sysreset_requested = true;
                }
                Ok(())
            }
            0xE000_E104 => {
                self.pfic_ienr2 |= val;
                Ok(())
            }
            0xE000_E184 => {
                self.pfic_ienr2 &= !val;
                Ok(())
            }
            0xE000_E100 | 0xE000_E180 | 0xE000_E280 | 0xE000_E284 => Ok(()),
            0xE000_ED10 => {
                self.pfic_sctlr = val;
                Ok(())
            }
            0xE000_F000 => {
                self.stk_ctlr = val;
                Ok(())
            }
            0xE000_F004 | 0xE000_F008 | 0xE000_F010 => {
                if addr == 0xE000_F008 {
                    self.stk_cntl = val;
                }
                Ok(())
            }
            _ => Err(BusFault::UnmappedWrite(addr)),
        }
    }

    fn take_pending_irq(&mut self) -> Option<u32> {
        // Real USART1 RXNE interrupt is level-triggered on `!usart_rx_fifo.is_empty()`.
        if !self.usart_rx_fifo.is_empty()
            && (self.usart_ctlr1 & (1 << 5)) != 0
            && (self.pfic_ienr2 & (1 << 0)) != 0
        {
            return Some(32); // USART1_IRQn
        }
        if self.tim2_irq_pending && (self.pfic_ienr2 & (1 << 6)) != 0 {
            self.tim2_irq_pending = false;
            return Some(38); // TIM2_IRQn
        }
        None
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootPhase {
    Idle,
    AwaitLen,
    Receiving { expected_len: usize, written: usize },
}

/// Complete virtual K2 Plus `bet0_023_C03` belt tensioner: factory `0xFC`/`0xF0` (`64 B`)
/// bootloader + real `Rv32Cpu` executing flashed app binary with strict RV32E (`x16..x31 == 0`) audit.
struct VirtualBeltTensioner {
    uid: [u8; 12],
    in_bootloader: bool,
    assigned_dfu_addr: Option<u8>,
    boot_phase: BootPhase,
    cpu: Rv32Cpu,
    soc: Ch32V003Soc,
    rx_buf: Vec<u8>,
    tx_queue: VecDeque<u8>,
    boot_tag_prefix: &'static str,
}

impl VirtualBeltTensioner {
    fn new(uid: [u8; 12], pc3_strap_high: bool, cal12: [u8; 12], adc_val: i32) -> Self {
        Self {
            uid,
            in_bootloader: true,
            assigned_dfu_addr: None,
            boot_phase: BootPhase::Idle,
            cpu: Rv32Cpu::new(0x0000_2000),
            soc: Ch32V003Soc::new(pc3_strap_high, cal12, adc_val),
            rx_buf: Vec::new(),
            tx_queue: VecDeque::new(),
            boot_tag_prefix: "bet0_023_C03",
        }
    }

    fn app_tag_in_flash(&self) -> String {
        let raw = &self.soc.flash[BOOT_SIZE + 0x200..BOOT_SIZE + 0x20C];
        if raw.iter().all(|&b| b == 0xFF) {
            return "bet0_000_001".to_string();
        }
        let end = raw.iter().rposition(|&b| b != 0 && b != 0xFF).map_or(0, |i| i + 1);
        String::from_utf8_lossy(&raw[..end]).into_owned()
    }

    fn validate_and_boot_app(&mut self) -> Result<(), String> {
        let app_len = u32::from_le_bytes(
            self.soc.flash[BOOT_SIZE + 0x20E..BOOT_SIZE + 0x212]
                .try_into()
                .unwrap(),
        ) as usize;
        if !(0x220..=BELT_MAX_APP_BYTES).contains(&app_len) {
            return Err(format!("invalid flashed belt app_len {app_len}"));
        }
        let img = &self.soc.flash[BOOT_SIZE..BOOT_SIZE + app_len];
        let mut masked = img.to_vec();
        masked[0x20C..0x212].fill(0);
        let calc = crc16_buypass(&masked);
        let stored = u16::from_le_bytes([img[0x20C], img[0x20D]]);
        if calc != stored {
            return Err(format!("bootloader CRC-16 fail: 0x{stored:04x} != 0x{calc:04x}"));
        }
        self.soc.reset_peripherals();
        // Start at Flash alias 0x0800_2000 just like factory bootloader to verify I-Code canonicalization!
        self.cpu = Rv32Cpu::new(BELT_FLASH_BASE);
        self.in_bootloader = false;
        self.assigned_dfu_addr = None;
        self.boot_phase = BootPhase::Idle;
        Ok(())
    }

    fn step_app_ticks(&mut self, ticks_50us: usize, insns_per_tick: usize) {
        if self.in_bootloader {
            return;
        }
        for _ in 0..ticks_50us {
            for _ in 0..insns_per_tick {
                let out = self.cpu.step(&mut self.soc);
                // Strictly enforce CH32V003 RV32E 16-register invariant on EVERY instruction!
                assert!(
                    self.cpu.x[16..32].iter().all(|&r| r == 0),
                    "RV32E VIOLATION: x16..x31 modified at pc=0x{:08x}: {:?}",
                    self.cpu.pc,
                    &self.cpu.x[16..32]
                );
                match out {
                    StepOutcome::Ok | StepOutcome::IrqTaken(_) => {}
                    StepOutcome::WfiSleep => break,
                    StepOutcome::TrapTaken { cause, pc, tval } => {
                        panic!("unexpected CH32V003 trap cause={cause} pc=0x{pc:08x} tval=0x{tval:08x}");
                    }
                    StepOutcome::BusFault(bf) => {
                        panic!("unexpected CH32V003 bus fault {bf:?} at pc=0x{:08x}", self.cpu.pc);
                    }
                }
                if self.soc.sysreset_requested {
                    // Clean software reboot into factory 0xFC bootloader!
                    self.soc.sysreset_requested = false;
                    self.in_bootloader = true;
                    self.assigned_dfu_addr = None;
                    self.boot_phase = BootPhase::Idle;
                    return;
                }
            }
            self.soc.tick_50us();
            if !self.soc.usart_tx_out.is_empty() {
                self.tx_queue.extend(self.soc.usart_tx_out.drain(..));
            }
        }
    }

    fn handle_bootloader_frame(&mut self, f: &ParsedFrame) {
        if f.addr == DFU_ADDR_BOOT_BELT && f.func == DFU_FUNC_BOOT_GET_UID && self.assigned_dfu_addr.is_none() {
            let mut p = Vec::with_capacity(16);
            p.extend_from_slice(&[0x00, DFU_FUNC_BOOT_GET_UID, 0x03, 0x01]);
            p.extend_from_slice(&self.uid);
            let rep = build_frame(DFU_ADDR_BOOT_BELT, &p).unwrap();
            self.tx_queue.extend(rep);
            return;
        }
        if f.addr == DFU_ADDR_BOOT_BELT && f.func == DFU_FUNC_BOOT_ASSIGN_ADDR && f.payload.len() >= 13 {
            if f.payload[1..13] == self.uid {
                let new_addr = f.payload[0];
                self.assigned_dfu_addr = Some(new_addr);
                let mut p = vec![0x00, DFU_FUNC_BOOT_ASSIGN_ADDR, new_addr];
                p.extend_from_slice(&self.uid);
                let rep = build_frame(new_addr, &p).unwrap();
                self.tx_queue.extend(rep);
            }
            return;
        }
        if Some(f.addr) == self.assigned_dfu_addr && f.func == DFU_FUNC_BOOT_IAP {
            let d = f.payload.as_slice();
            match self.boot_phase {
                BootPhase::Idle => {
                    if d == [0x00] {
                        let ver = format!("{}-{}", self.boot_tag_prefix, self.app_tag_in_flash());
                        let mut p = vec![0x00, DFU_FUNC_BOOT_IAP];
                        p.extend_from_slice(ver.as_bytes());
                        self.tx_queue.extend(build_frame(f.addr, &p).unwrap());
                    } else if d == [0x03] {
                        // Live-verified bet0_023_C03 sector size code = 0xF0 (-16 => 64 B)!
                        self.tx_queue
                            .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, 0xF0]).unwrap());
                    } else if d == [0x01] {
                        self.boot_phase = BootPhase::AwaitLen;
                        self.tx_queue
                            .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]).unwrap());
                    } else if d == [0x02] {
                        if self.validate_and_boot_app().is_ok() {
                            self.tx_queue
                                .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]).unwrap());
                        }
                    } else if d == [0x06] {
                        panic!("FORBIDDEN 0xF0 0x06 private flash erase sent to belt tensioner!");
                    }
                }
                BootPhase::AwaitLen => {
                    assert_eq!(d.len(), 4);
                    let len = u32::from_le_bytes(d[0..4].try_into().unwrap()) as usize;
                    assert!(
                        len <= BELT_MAX_APP_BYTES,
                        "bootloader received oversized image ({len} B > {BELT_MAX_APP_BYTES} B)"
                    );
                    // Erase ONLY app region [0x2000..0x2000+len) rounded up to 64 B (never touches 0x3C00!)
                    let erase_end = BOOT_SIZE + len.div_ceil(64) * 64;
                    assert!(erase_end <= CAL_OFFSET);
                    self.soc.flash[BOOT_SIZE..erase_end].fill(0xFF);
                    self.boot_phase = BootPhase::Receiving {
                        expected_len: len,
                        written: 0,
                    };
                    self.tx_queue
                        .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]).unwrap());
                }
                BootPhase::Receiving {
                    expected_len,
                    written,
                } => {
                    assert!(d.len() <= 64, "chunk {} B exceeds 64 B belt sector", d.len());
                    let take = d.len().min(expected_len - written);
                    self.soc.flash[BOOT_SIZE + written..BOOT_SIZE + written + take]
                        .copy_from_slice(&d[..take]);
                    let next_w = written + take;
                    if next_w >= expected_len {
                        self.boot_phase = BootPhase::Idle;
                        self.tx_queue
                            .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_END_ACK]).unwrap());
                    } else {
                        self.boot_phase = BootPhase::Receiving {
                            expected_len,
                            written: next_w,
                        };
                        self.tx_queue
                            .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]).unwrap());
                    }
                }
            }
        }
    }

    fn receive_wire_bytes(&mut self, data: &[u8]) {
        if self.in_bootloader {
            self.rx_buf.extend_from_slice(data);
            let mut cursor = 0usize;
            while cursor + 4 <= self.rx_buf.len() {
                if self.rx_buf[cursor] != 0xF7 {
                    cursor += 1;
                    continue;
                }
                let total = (self.rx_buf[cursor + 2] as usize) + 3;
                if cursor + total > self.rx_buf.len() {
                    break;
                }
                if let Ok(parsed) = parse_frame(&self.rx_buf[cursor..cursor + total]) {
                    self.handle_bootloader_frame(&parsed);
                }
                cursor += total;
            }
            if cursor > 0 {
                self.rx_buf.drain(..cursor);
            }
        } else {
            for &b in data {
                self.soc.push_rx_byte(b);
                // Step enough instructions per UART byte (~43 us at 48 MHz) so USART1 ISR drains cleanly!
                self.step_app_ticks(1, 350);
            }
            self.step_app_ticks(12, 350);
        }
    }
}

/// Shared RS-485 bus connecting both virtual K2 Plus belt tensioners (`X` @ `0x21` and `Y` @ `0x22`).
struct DualBeltBusPort {
    units: Vec<VirtualBeltTensioner>,
}

impl DfuPort for DualBeltBusPort {
    fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
        for u in &mut self.units {
            u.receive_wire_bytes(data);
        }
        Ok(())
    }

    fn read_some(&mut self, buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
        // Step app units briefly so any deferred replies flush.
        for u in &mut self.units {
            if !u.in_bootloader && u.tx_queue.is_empty() {
                u.step_app_ticks(10, 350);
            }
        }
        for u in &mut self.units {
            if !u.tx_queue.is_empty() {
                let mut n = 0;
                while n < buf.len() {
                    if let Some(b) = u.tx_queue.pop_front() {
                        buf[n] = b;
                        n += 1;
                    } else {
                        break;
                    }
                }
                return Ok(n);
            }
        }
        Ok(0)
    }

    fn reset_input(&mut self) -> Result<(), String> {
        for u in &mut self.units {
            u.tx_queue.clear();
        }
        Ok(())
    }

    fn sleep_ms(&mut self, ms: u64) {
        let ticks = ((ms * 20).min(120)) as usize;
        for u in &mut self.units {
            u.step_app_ticks(ticks, 300);
        }
    }
}

fn xfer_app(port: &mut DualBeltBusPort, addr: u8, func: u8, data: &[u8]) -> ParsedFrame {
    let mut payload = Vec::with_capacity(2 + data.len());
    payload.push(0x00);
    payload.push(func);
    payload.extend_from_slice(data);
    let tx = build_frame(addr, &payload).unwrap();
    port.reset_input().unwrap();
    port.write_all(&tx).unwrap();
    let mut rx = vec![0u8; 128];
    let n = port.read_some(&mut rx, 200).unwrap();
    let (frame, _, _) = find_reply(&rx[..n], addr, Some(func), Some(128));
    parse_frame(&frame.unwrap_or_else(|| {
        let u = &port.units[0];
        panic!(
            "no reply for addr=0x{addr:02x} func=0x{func:02x} (raw={:02x?}) | u0 pc=0x{:08x} mstatus=0x{:08x} mtvec=0x{:08x} irqs={} pfic_ienr2=0x{:x} rx_fifo={} iwdg={} cs_reads={}",
            &rx[..n],
            u.cpu.pc,
            u.cpu.mstatus,
            u.cpu.mtvec,
            u.cpu.irq_count,
            u.soc.pfic_ienr2,
            u.soc.usart_rx_fifo.len(),
            u.soc.iwdg_reloads,
            u.soc.cs1237.reads_completed,
        )
    }))
    .unwrap()
}

#[test]
fn ch32v003_dual_belt_dfu_cal_preservation_cs1237_stepper_burst_and_rollback() {
    let img = load_k2belt_bin().expect("load real compiled k2belt-ch32v003.bin");
    let info = inspect_belt_image(&img, false).expect("k2belt image must pass strict audit");
    assert_eq!(info.version_tag, "k2b0_023_002");
    assert!(info.size_bytes <= BELT_MAX_APP_BYTES);
    assert!(info.guard_bytes_to_cal_0x08003c00 >= 2000);

    // Boot BOTH virtual K2 Plus belt tensioners with the exact live-archived factory cal pages & UIDs!
    let uid_x = [0xCD, 0xAB, 0x34, 0xB0, 0xDE, 0xBC, 0xDF, 0x18, 0xFF, 0xFF, 0xFF, 0xFF];
    let uid_y = [0xCD, 0xAB, 0x02, 0x8D, 0xCA, 0xBC, 0x99, 0xF5, 0xFF, 0xFF, 0xFF, 0xFF];
    let mut port = DualBeltBusPort {
        units: vec![
            VirtualBeltTensioner::new(uid_x, false, LIVE_X_CAL_12B, LIVE_X_ADC),
            VirtualBeltTensioner::new(uid_y, true, LIVE_Y_CAL_12B, LIVE_Y_ADC),
        ],
    };

    // 1. Dry-run flash validation (must touch zero hardware)
    let dry = flash_belt_c03(&mut port, &img, &BeltFlashOpts::default()).expect("dry run");
    assert!(dry.dry_run && dry.units.is_empty());
    assert!(port.units[0].in_bootloader && port.units[1].in_bootloader);

    // 2. Real execute DFU flashing BOTH X and Y tensioners in one 0xFC session (64 B chunks)
    let report = flash_belt_c03(
        &mut port,
        &img,
        &BeltFlashOpts {
            dry_run: false,
            verify_wake: true,
            ..BeltFlashOpts::default()
        },
    )
    .expect("dual belt DFU execute");
    assert!(report.ok);
    assert_eq!(report.units.len(), 2);
    assert_eq!(report.units[0].sector_size_bytes, 64);
    assert_eq!(report.units[1].sector_size_bytes, 64);
    assert!(!port.units[0].in_bootloader && !port.units[1].in_bootloader);

    // 3. Verify BOTH units booted cleanly, configured 48 MHz PLL + IWDG + USART1 + DMA1_Channel6
    //    circular RX + TIM2 + WFI Sleep, AND preserved their archived factory calibration pages!
    assert_eq!(
        report.verified_addrs,
        vec![
            "0x21:ver=01024b02,tag=k2b0_023_002".to_string(),
            "0x22:ver=01024b02,tag=k2b0_023_002".to_string(),
        ],
        "DFU --verify-wake must confirm BOTH 0x21 and 0x22 on boot"
    );
    for (u, expected_cal) in [(&port.units[0], LIVE_X_CAL_12B), (&port.units[1], LIVE_Y_CAL_12B)] {
        assert_eq!(&u.soc.flash[CAL_OFFSET..CAL_OFFSET + 12], &expected_cal);
        assert_eq!(u.soc.flash_actlr & 0x03, 0x01, "1 wait state at 48 MHz");
        assert_eq!(u.soc.rcc_cfgr0 & 0x0C, 0x08, "PLL active as SYSCLK");
        assert_ne!(u.soc.rcc_ahb & (1 << 0), 0, "DMA1EN must be enabled");
        assert_eq!(u.soc.usart_brr, 0x00D0, "230,400 baud BRR");
        assert_eq!(u.soc.usart_ctlr3, 1 << 6, "USART1_CTLR3.DMAR must be enabled");
        assert_eq!(u.soc.dma_ch5_cfgr, 0x20A1, "DMA1_Channel5 circular RX high priority");
        assert!(u.soc.dma_ch5_rx_bytes > 0, "RX bytes must arrive via DMA1_Channel5");
        assert_eq!(u.soc.usart_ctlr1 & (1 << 5), 0, "RXNEIE must be 0 under circular DMA");
        assert_eq!(u.soc.tim2_psc, 47);
        assert_eq!(u.soc.tim2_atrlr, 49);
        assert!(u.soc.iwdg_enabled && u.soc.iwdg_reloads > 0, "IWDG active & fed");
        assert_eq!(u.cpu.wfi_count, 0, "CH32V003 must NOT enter WFI while DMA1 RX is active (WCH silicon erratum)");
        assert_ne!(u.soc.gpiod_outdr & (1 << 4), 0, "PD4 ~ENABLE must idle HIGH");
    }

    // 4. Verify PC3 strapping (0x21 X vs 0x22 Y), version 0102/4b02, tag k2b0_023_002,
    //    exact factory cal readback (0x02 03), CS1237 40 Hz (0x1C) promotion + readback,
    //    0x0F 0x01 extended diagnostics, and live trimmed-mean ADC (0x06)!
    let vx = xfer_app(&mut port, ADDR_BELT_X, FUNC_VERSION, &[]);
    assert_eq!(vx.payload, vec![0x01, 0x02, 0x4B, 0x02]);
    let vy = xfer_app(&mut port, ADDR_BELT_Y, FUNC_VERSION, &[]);
    assert_eq!(vy.payload, vec![0x01, 0x02, 0x4B, 0x02]);

    let tx = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_TAG, &[]);
    assert_eq!(tx.payload, FW_TAG);

    let cx = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_FLASH, &[3]);
    assert_eq!(cx.payload[0], 3);
    assert_eq!(&cx.payload[1..13], &LIVE_X_CAL_12B);
    let cy = xfer_app(&mut port, ADDR_BELT_Y, FUNC_READ_FLASH, &[3]);
    assert_eq!(cy.payload[0], 3);
    assert_eq!(&cy.payload[1..13], &LIVE_Y_CAL_12B);

    // Step enough 50 us ticks for 40 Hz (0x1C) 46-clock write + 0x56 readback + >=4 ADC reads!
    for u in &mut port.units {
        u.step_app_ticks(400, 400);
        assert_eq!(u.soc.cs1237.reg_cfg, CS1237_CFG_40HZ, "CS1237 must be promoted to 40 Hz (0x1C)!");
        assert!(u.soc.cs1237.cfg_writes >= 1 && u.soc.cs1237.cfg_reads >= 1);
    }
    let ax = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_ADC, &[]);
    assert_eq!(i32::from_be_bytes(ax.payload[..4].try_into().unwrap()), LIVE_X_ADC);
    let ay = xfer_app(&mut port, ADDR_BELT_Y, FUNC_READ_ADC, &[]);
    assert_eq!(i32::from_be_bytes(ay.payload[..4].try_into().unwrap()), LIVE_Y_ADC);

    // Verify 0x0F 0x01 extended diag reports cs1237_cfg=0x1C, baud_code=0, raw & filtered ADC!
    let diag_x = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_TAG, &[0x01]);
    assert_eq!(diag_x.payload.len(), 10);
    assert_eq!(diag_x.payload[0], CS1237_CFG_40HZ);
    assert_eq!(diag_x.payload[1], BAUD_CODE_230400);
    assert_eq!(i32::from_be_bytes(diag_x.payload[2..6].try_into().unwrap()), LIVE_X_ADC);
    assert_eq!(i32::from_be_bytes(diag_x.payload[6..10].try_into().unwrap()), LIVE_X_ADC);

    // Inject a single-sample EMI spike (+5,000,000) into X's CS1237 and prove the 4-sample
    // trimmed-mean filter rejects it completely while raw_adc exposes the spike on 0x0F 0x01!
    let reads_before = port.units[0].soc.cs1237.reads_completed;
    port.units[0].soc.cs1237.adc_value = 5_000_000;
    for _ in 0..80 {
        port.units[0].step_app_ticks(1, 400);
        if port.units[0].soc.cs1237.reads_completed > reads_before {
            break;
        }
    }
    assert_eq!(port.units[0].soc.cs1237.reads_completed, reads_before + 1);
    port.units[0].soc.cs1237.adc_value = LIVE_X_ADC;
    let spike_diag = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_TAG, &[0x01]);
    assert_eq!(i32::from_be_bytes(spike_diag.payload[2..6].try_into().unwrap()), 5_000_000);
    assert_eq!(i32::from_be_bytes(spike_diag.payload[6..10].try_into().unwrap()), LIVE_X_ADC);
    let spike_adc = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_ADC, &[]);
    assert_eq!(
        i32::from_be_bytes(spike_adc.payload[..4].try_into().unwrap()),
        LIVE_X_ADC,
        "4-sample trimmed-mean filter MUST reject single-sample CS1237 spike!"
    );
    port.units[0].step_app_ticks(60, 400);

    assert!(
        port.units[0].soc.cs1237.max_sclk_high_ticks <= 1,
        "CS1237 SCLK must never stay HIGH >= 100 us!"
    );

    // 5. Verify 0x04 calibration flash write (64 B fast erase + halfword write) + readback!
    let mut new_cal = LIVE_X_CAL_12B;
    new_cal[3] = 0x50; // place = 848
    let mut wr_data = vec![3u8];
    wr_data.extend_from_slice(&new_cal);
    let wr_rep = xfer_app(&mut port, ADDR_BELT_X, FUNC_WRITE_FLASH, &wr_data);
    assert_eq!(wr_rep.payload, wr_data);
    assert_eq!(port.units[0].soc.cal_erases, 1);
    assert_eq!(port.units[0].soc.cal_halfwords_written, 6);
    assert_eq!(&port.units[0].soc.flash[CAL_OFFSET..CAL_OFFSET + 12], &new_cal);

    // 6. Verify 0x08 stepper move (`steps = 5` -> exact `(5 << 16) / 500 = 655` TIM2 toggles)
    //    AND verify `0x21 00 0B 00` bootloader re-entry is BLOCKED while stepping!
    let expected_edges = steps_to_edges(5);
    assert_eq!(expected_edges, 655);
    let mv_rep = xfer_app(&mut port, ADDR_BELT_X, FUNC_MOVE, &[1, 0, 0, 0, 5]);
    assert_eq!(mv_rep.payload, vec![1, 0, 0, 0, 5]);
    // Step halfway through move -> PD4 must be LOW (enabled), and 0x0B 0x00 MUST BE IGNORED!
    port.units[0].step_app_ticks(100, 350);
    assert_eq!(port.units[0].soc.gpiod_outdr & (1 << 4), 0, "PD4 ~EN active during move");
    let boot_cmd = build_frame(ADDR_BELT_X, &[0x00, FUNC_ENTER_BOOT, 0x00]).unwrap();
    port.write_all(&boot_cmd).unwrap();
    assert!(!port.units[0].in_bootloader, "0x0B must be blocked while stepping!");

    // Finish remaining edges -> PD4 auto-deasserts HIGH with exact toggle count!
    port.units[0].step_app_ticks(600, 350);
    assert_ne!(port.units[0].soc.gpiod_outdr & (1 << 4), 0, "PD4 ~EN auto-HIGH after move");
    assert_eq!(port.units[0].soc.step_toggles_while_enabled, expected_edges);
    assert!(port.units[0].soc.last_step_dir_tighten);
    assert_eq!(port.units[0].soc.step_toggles_while_disabled, 0);

    // 6b. Verify `0x08` with `steps = 0` immediately halts an active stepper move!
    let _ = xfer_app(&mut port, ADDR_BELT_Y, FUNC_MOVE, &[0, 0, 0, 0, 20]);
    port.units[1].step_app_ticks(50, 350);
    assert_eq!(port.units[1].soc.gpiod_outdr & (1 << 4), 0, "Y PD4 active mid-move");
    let stop_rep = xfer_app(&mut port, ADDR_BELT_Y, FUNC_MOVE, &[0, 0, 0, 0, 0]);
    assert_eq!(stop_rep.payload, vec![0, 0, 0, 0, 0]);
    assert_ne!(port.units[1].soc.gpiod_outdr & (1 << 4), 0, "steps=0 must stop & disable PD4!");

    // 7. HOSTILE BUS BURST STRESS TEST (reproduces stock bet0 32 B overflow freeze bug!):
    //    Send 256+ bytes of back-to-back peer frames (33 B RFID + 60 B motor + 70 B CFS)
    //    with ZERO idle gap, immediately followed by a valid 0x21 0x00 query!
    let mut hostile = Vec::new();
    let rfid_33b = build_frame(0x11, &[0x00, 0x14, b'0', b'1', b'0', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    for _ in 0..8 {
        hostile.extend_from_slice(&rfid_33b);
    }
    assert!(hostile.len() >= 256);
    port.write_all(&hostile).unwrap();
    let after_burst = xfer_app(&mut port, ADDR_BELT_X, FUNC_VERSION, &[]);
    assert_eq!(after_burst.payload, vec![0x01, 0x02, 0x4B, 0x02], "must survive >256 B burst!");
    let after_adc = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_ADC, &[]);
    assert_eq!(i32::from_be_bytes(after_adc.payload[..4].try_into().unwrap()), LIVE_X_ADC);

    // 7b. Dynamic RS-485 baud (`FUNC_SET_BAUD = 0x0D`):
    //     Broadcast 625k (`BRR=0x004D`) -> Unicast 1.25M on X (`BRR=0x0026`) -> valid peer frame
    //     refreshes deadman -> 10.0 s silence auto-reverts BOTH back to 230.4k (`BRR=0x00D0`)!
    let bcast_625 = build_frame(
        0xFF,
        &[0x00, FUNC_SET_BAUD, BAUD_CODE_625000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1],
    )
    .unwrap();
    port.write_all(&bcast_625).unwrap();
    assert_eq!(port.units[0].soc.usart_brr, 0x004D, "X must switch to 625k BRR");
    assert_eq!(port.units[1].soc.usart_brr, 0x004D, "Y must switch to 625k BRR");
    let d625 = xfer_app(&mut port, ADDR_BELT_X, FUNC_READ_TAG, &[0x01]);
    assert_eq!(d625.payload[1], BAUD_CODE_625000);

    let ucast_1250 = xfer_app(
        &mut port,
        ADDR_BELT_X,
        FUNC_SET_BAUD,
        &[BAUD_CODE_1250000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1],
    );
    assert_eq!(ucast_1250.payload, vec![BAUD_CODE_1250000]);
    assert_eq!(port.units[0].soc.usart_brr, 0x0026, "X must switch to 1.25M BRR");
    assert_eq!(port.units[1].soc.usart_brr, 0x004D, "Y stays 625k on X unicast");

    // Step 6.0 s (120,000 ticks), send a valid peer frame (0x81 motor) -> deadman refreshes!
    for u in &mut port.units {
        u.step_app_ticks(120_000, 120);
    }
    assert_eq!(port.units[0].soc.usart_brr, 0x0026, "still 1.25M at 6.0 s");
    let peer_motor = build_frame(0x81, &[0x00, 0x08, 0x12]).unwrap();
    port.write_all(&peer_motor).unwrap();
    // Step another 6.0 s (120,000 ticks -> 12 s since switch, only 6 s since peer frame) -> STILL promoted!
    for u in &mut port.units {
        u.step_app_ticks(120_000, 120);
    }
    assert_eq!(port.units[0].soc.usart_brr, 0x0026, "peer frame must refresh 10 s deadman!");
    assert_eq!(port.units[1].soc.usart_brr, 0x004D, "peer frame must refresh Y deadman!");
    // Step 4.1 s more (82,000 ticks -> >10.0 s silence) -> BOTH auto-revert to 230,400!
    for u in &mut port.units {
        u.step_app_ticks(82_000, 120);
        assert_eq!(u.soc.usart_brr, 0x00D0, "10.0 s silence MUST auto-revert BRR to 230.4k!");
    }

    // 8. Ignore CFS broadcast `0xFF 00 0B 01` (must NOT reboot!)
    let cfs_boot = build_frame(0xFF, &[0x00, FUNC_ENTER_BOOT, 0x01]).unwrap();
    port.write_all(&cfs_boot).unwrap();
    assert!(!port.units[0].in_bootloader && !port.units[1].in_bootloader);

    // 9. Clean warm `0x21 00 0B 00` read-only bootloader probe -> `bet0_023_C03-k2b0_023_002` ->
    //    exit back to app (`0xF0 02`), then warm-entry stock rollback preserving `0x0800_3C00`!
    let probed = probe_belt_c03_ex(&mut port, Some(ADDR_BELT_X), 0x23, true).expect("warm 0x0B probe+exit");
    assert_eq!(probed.len(), 1);
    assert_eq!(probed[0].boot_version_ascii, "bet0_023_C03-k2b0_023_002");
    assert!(probed[0].exited_to_app);
    assert!(!port.units[0].in_bootloader && !port.units[1].in_bootloader);
    // Allow booted app to finish ch32v003_boot_init() before issuing warm 0x0B rollback.
    port.sleep_ms(200);

    let stock_bin = make_synthetic_stock_bet0_bin();
    assert!(inspect_belt_image(&stock_bin, false).is_err(), "stock must require --allow-stock-rollback");
    let rb = flash_belt_c03(
        &mut port,
        &stock_bin,
        &BeltFlashOpts {
            enter_boot_addr: Some(ADDR_BELT_X),
            allow_stock_rollback: true,
            dry_run: false,
            ..BeltFlashOpts::default()
        },
    )
    .expect("stock rollback must succeed");
    assert!(rb.ok && rb.image.is_stock_rollback);
    assert_eq!(
        &port.units[0].soc.flash[CAL_OFFSET..CAL_OFFSET + 12],
        &new_cal,
        "rollback must preserve 0x0800_3C00 calibration"
    );
    let _ = crc8_smbus(&[0x03, 0x00, 0x00]);
}
