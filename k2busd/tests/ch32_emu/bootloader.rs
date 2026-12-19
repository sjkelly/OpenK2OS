#![allow(dead_code)]

use std::collections::VecDeque;
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Mutex,
};
use std::thread::{self, JoinHandle};

use k2busd::dfu::{
    crc16_buypass, ones_comp_sum, DfuPort, DFU_ADDR_BOOT_DEFAULT, DFU_END_ACK,
    DFU_FUNC_BOOT_ASSIGN_ADDR, DFU_FUNC_BOOT_GET_UID, DFU_FUNC_BOOT_IAP,
    DFU_FUNC_RUNTIME_ENTER_BOOT, DFU_HEAD_ACK,
};
use k2busd::proto::{build_frame, parse_frame};

use super::rv32::{Rv32Cpu, StepOutcome};
use super::soc::{
    Ch32v303Soc, PlantConfig, APP_FLASH_OFFSET, FACTORY_CAL_FLASH_OFFSET,
    FACTORY_ID_FLASH_OFFSET, FLASH_SIZE,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    Axis023,
    Extruder022,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum McuMode {
    Bootloader,
    AppRunning,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootState {
    Idle,
    AwaitLen,
    AwaitData { expected_len: usize },
}

pub struct VirtualCh32Motor {
    pub variant: Variant,
    pub mode: McuMode,
    pub cpu: Rv32Cpu,
    pub soc: Ch32v303Soc,
    pub app_is_k2foc: bool,
    pub bootloader_entries: u32,
    pub app_boots: u32,
    pub bootloader_snapshot: Vec<u8>,
    pub identity_snapshot: [u8; 256],
    pub cal_snapshot: [u8; 1024],

    // 023 bootloader state
    assigned_dfu_addr: Option<u8>,
    boot_state_023: BootState,
    rx_stage_buf: Vec<u8>,

    // 022 UART / nozzle_mcu bridge state
    nozzle_in_bootloader: bool,
    nozzle_transparent: bool,
    boot_state_022: BootState,

    // Host <-> MCU byte stream buffers for DfuPort
    host_rx_queue: VecDeque<u8>,
    mcu_rx_partial: Vec<u8>,
}

impl VirtualCh32Motor {
    pub fn new(
        variant: Variant,
        plant: PlantConfig,
        uid_words: [u32; 3],
        identity_2b00: [u8; 256],
        cal_2c00: [u8; 1024],
        strap_addr: u8,
    ) -> Self {
        let mut soc = Ch32v303Soc::new(plant, uid_words);
        // Seed deterministic 12 KiB factory bootloader sentinel pattern (`0x0000..0x3000`)
        for (i, b) in soc.flash[..APP_FLASH_OFFSET].iter_mut().enumerate() {
            *b = ((i * 37 + 0xA5) & 0xFF) as u8;
        }
        soc.flash[FACTORY_ID_FLASH_OFFSET..FACTORY_ID_FLASH_OFFSET + 256]
            .copy_from_slice(&identity_2b00);
        soc.flash[FACTORY_CAL_FLASH_OFFSET..FACTORY_CAL_FLASH_OFFSET + 1024]
            .copy_from_slice(&cal_2c00);
        soc.set_strap_addr(strap_addr);

        let bootloader_snapshot = soc.flash[..APP_FLASH_OFFSET].to_vec();
        Self {
            variant,
            mode: McuMode::Bootloader,
            cpu: Rv32Cpu::new(0x0000_0000),
            soc,
            app_is_k2foc: false,
            bootloader_entries: 1,
            app_boots: 0,
            bootloader_snapshot,
            identity_snapshot: identity_2b00,
            cal_snapshot: cal_2c00,
            assigned_dfu_addr: None,
            boot_state_023: BootState::Idle,
            rx_stage_buf: Vec::new(),
            nozzle_in_bootloader: variant == Variant::Extruder022,
            nozzle_transparent: false,
            boot_state_022: BootState::Idle,
            host_rx_queue: VecDeque::new(),
            mcu_rx_partial: Vec::new(),
        }
    }

    pub fn assert_protected_flash_intact(&self) {
        assert_eq!(
            &self.soc.flash[..APP_FLASH_OFFSET],
            self.bootloader_snapshot.as_slice(),
            "12 KiB factory bootloader flash region modified!"
        );
        assert_eq!(
            &self.soc.flash[FACTORY_ID_FLASH_OFFSET..FACTORY_ID_FLASH_OFFSET + 256],
            &self.identity_snapshot,
            "0x0802_2B00 factory dev_uuid page modified!"
        );
        assert_eq!(
            &self.soc.flash[FACTORY_CAL_FLASH_OFFSET..FACTORY_CAL_FLASH_OFFSET + 1024],
            &self.cal_snapshot,
            "0x0802_2C00 factory calibration page modified!"
        );
        assert!(
            !self.soc.flash_ctrl_write_violation,
            "guest firmware attempted a Flash controller (0x4002_2004+) write!"
        );
    }

    pub fn uid_bytes(&self) -> [u8; 12] {
        let mut out = [0u8; 12];
        for (i, w) in self.soc.uid_words.iter().enumerate() {
            out[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        out
    }

    pub fn flash_app_preloaded(&mut self, image: &[u8]) {
        self.write_app_flash(image).expect("preload image valid");
    }

    pub fn cold_power_cycle(&mut self) {
        self.soc.reset_cold_power_on();
        self.mode = McuMode::Bootloader;
        self.assigned_dfu_addr = None;
        self.boot_state_023 = BootState::Idle;
        self.boot_state_022 = BootState::Idle;
        self.nozzle_in_bootloader = self.variant == Variant::Extruder022;
        self.nozzle_transparent = false;
        self.rx_stage_buf.clear();
        self.host_rx_queue.clear();
        self.mcu_rx_partial.clear();
        self.bootloader_entries += 1;
    }

    pub fn handle_iwdg_reset(&mut self) {
        let magic = self.soc.bootloader_magic_u16();
        self.soc.reset_peripherals_preserve_sram_and_flash();
        self.mcu_rx_partial.clear();
        if magic == 0x8567 || self.validate_current_app().is_err() {
            self.mode = McuMode::Bootloader;
            self.assigned_dfu_addr = None;
            self.boot_state_023 = BootState::Idle;
            self.boot_state_022 = BootState::Idle;
            self.nozzle_in_bootloader = self.variant == Variant::Extruder022;
            self.nozzle_transparent = false;
            self.rx_stage_buf.clear();
            self.bootloader_entries += 1;
        } else {
            let _ = self.start_app();
        }
    }

    fn validate_current_app(&self) -> Result<usize, String> {
        let app = &self.soc.flash[APP_FLASH_OFFSET..];
        if app.len() < 0x220 {
            return Err("flash too small".into());
        }
        let embedded_len = u32::from_le_bytes([app[0x20E], app[0x20F], app[0x210], app[0x211]]) as usize;
        let stored_crc = u16::from_le_bytes([app[0x20C], app[0x20D]]);
        if !(0x220..=(120 * 1024)).contains(&embedded_len) || APP_FLASH_OFFSET + embedded_len > FLASH_SIZE {
            return Err(format!("invalid embedded app length {embedded_len}"));
        }
        let mut copy = app[..embedded_len].to_vec();
        copy[0x20C] = 0;
        copy[0x20D] = 0;
        copy[0x20E] = 0;
        copy[0x20F] = 0;
        copy[0x210] = 0;
        copy[0x211] = 0;
        let computed = crc16_buypass(&copy);
        if computed != stored_crc {
            return Err(format!(
                "CRC-16/BUYPASS mismatch: stored=0x{stored_crc:04x}, computed=0x{computed:04x}"
            ));
        }
        Ok(embedded_len)
    }

    fn write_app_flash(&mut self, image: &[u8]) -> Result<(), String> {
        if image.len() < 0x220 || image.len() > 120 * 1024 {
            return Err(format!(
                "refusing flash write of {} B outside 0x220..=120 KiB window",
                image.len()
            ));
        }
        let embedded_len = u32::from_le_bytes([image[0x20E], image[0x20F], image[0x210], image[0x211]]) as usize;
        let stored_crc = u16::from_le_bytes([image[0x20C], image[0x20D]]);
        if embedded_len != image.len() {
            return Err(format!(
                "image length mismatch: header={embedded_len}, received={}",
                image.len()
            ));
        }
        let mut check = image.to_vec();
        check[0x20C..0x212].fill(0);
        let computed = crc16_buypass(&check);
        if computed != stored_crc {
            return Err(format!(
                "corrupt flash payload CRC-16/BUYPASS: header=0x{stored_crc:04x}, computed=0x{computed:04x}"
            ));
        }

        // Erase & program strictly within `0x0800_3000..0x0802_1000` (leaves bootloader & 0x0802_2B00+ untouched).
        self.soc.flash[APP_FLASH_OFFSET..APP_FLASH_OFFSET + 120 * 1024].fill(0xFF);
        self.soc.flash[APP_FLASH_OFFSET..APP_FLASH_OFFSET + image.len()].copy_from_slice(image);
        self.assert_protected_flash_intact();
        Ok(())
    }

    pub fn start_app(&mut self) -> Result<(), String> {
        let _len = self.validate_current_app()?;
        self.soc.reset_peripherals_preserve_sram_and_flash();
        self.mode = McuMode::AppRunning;
        self.app_boots += 1;

        let hdr_tag = &self.soc.flash[APP_FLASH_OFFSET + 0x200..APP_FLASH_OFFSET + 0x205];
        self.app_is_k2foc = hdr_tag == b"k2foc";
        if !self.app_is_k2foc {
            // Synthetic or Creality stock rollback blob verified via CRC-16/BUYPASS & vector check
            return Ok(());
        }

        // Deliberately enter via XIP flash alias 0x0800_3000 to verify startup canonicalizes to 0x0000_3xxx!
        self.cpu = Rv32Cpu::new(0x0800_3000);
        for _ in 0..2_000_000 {
            match self.cpu.step(&mut self.soc) {
                StepOutcome::Ok | StepOutcome::WfiSleep | StepOutcome::IrqTaken(_) => {}
                StepOutcome::TrapTaken { cause, pc, tval } => {
                    return Err(format!(
                        "unexpected trap during k2foc boot_init: cause={cause} pc=0x{pc:08x} tval=0x{tval:08x}"
                    ));
                }
                StepOutcome::BusFault(f) => {
                    return Err(format!("bus fault during k2foc boot_init: {f:?}"));
                }
            }
            if (self.cpu.mstatus & 0x8) != 0 {
                // Global IRQs enabled -> boot_init() completed; run a couple main-loop polls.
                self.step_app_ticks(4, 1_500);
                assert!(
                    self.cpu.pc < 0x0004_0000,
                    "startup did not canonicalize PC out of 0x0800_xxxx alias: pc=0x{:08x}",
                    self.cpu.pc
                );
                return Ok(());
            }
        }
        Err(format!(
            "k2foc-fw startup timed out before enabling MIE (pc=0x{:08x})",
            self.cpu.pc
        ))
    }

    pub fn step_app_ticks_with_idle_limit(
        &mut self,
        ticks: u32,
        max_insns_per_tick: usize,
        idle_run_limit: u32,
    ) -> bool {
        if self.mode != McuMode::AppRunning || !self.app_is_k2foc {
            return false;
        }
        for _ in 0..ticks {
            self.soc.tick_35us();
            let mut empty_tx_run = 0u32;
            let mut prev_tx_len = self.soc.usart3_tx_fifo.len();
            for _ in 0..max_insns_per_tick {
                let outcome = self.cpu.step(&mut self.soc);
                if matches!(outcome, StepOutcome::BusFault(_)) {
                    panic!(
                        "CPU BusFault during execution: {outcome:?} at pc=0x{:08x}",
                        self.cpu.pc
                    );
                }
                if outcome == StepOutcome::WfiSleep {
                    // Core halted in WFI sleep until next enabled IRQ — skip busy polling this tick!
                    break;
                }
                if self.soc.iwdg_reset_fired {
                    self.handle_iwdg_reset();
                    return true;
                }
                let cur_len = self.soc.usart3_tx_fifo.len();
                if cur_len != prev_tx_len {
                    prev_tx_len = cur_len;
                    empty_tx_run = 0;
                } else {
                    empty_tx_run += 1;
                }
                // Stop once IRQ #41 is cleared, global IRQs are enabled (not in ISR/critical section), and TX is quiescent
                if !self.soc.pending_irq41
                    && (self.cpu.mstatus & 0x8) != 0
                    && empty_tx_run >= idle_run_limit
                {
                    break;
                }
            }
            while let Some(b) = self.soc.usart3_tx_fifo.pop_front() {
                self.host_rx_queue.push_back(b);
            }
            if self.soc.iwdg_reset_fired {
                self.handle_iwdg_reset();
                return true;
            }
        }
        false
    }

    pub fn step_app_ticks(&mut self, ticks: u32, max_insns_per_tick: usize) -> bool {
        self.step_app_ticks_with_idle_limit(ticks, max_insns_per_tick, 450)
    }

    pub fn step_idle_watchdog(&mut self, ticks: u64) -> bool {
        self.soc.advance_idle_iwdg_ticks(ticks);
        if self.soc.iwdg_reset_fired {
            self.handle_iwdg_reset();
            return true;
        }
        false
    }

    pub fn process_host_bytes(&mut self, bytes: &[u8]) {
        if self.variant == Variant::Extruder022 && self.nozzle_in_bootloader {
            self.handle_boot_bytes_022(bytes);
            return;
        }
        match self.mode {
            McuMode::Bootloader => match self.variant {
                Variant::Axis023 => self.handle_boot_bytes_023(bytes),
                Variant::Extruder022 => self.handle_boot_bytes_022(bytes),
            },
            McuMode::AppRunning => {
                if !self.app_is_k2foc {
                    // Synthetic stock app also supports `0x0B 0x00` entry into bootloader
                    if let Ok(parsed) = parse_frame(bytes) {
                        if parsed.func == DFU_FUNC_RUNTIME_ENTER_BOOT
                            && parsed.payload.first() == Some(&0)
                        {
                            if let Ok(rep) = build_frame(
                                parsed.addr,
                                &[0x00, DFU_FUNC_RUNTIME_ENTER_BOOT, 0x00],
                            ) {
                                self.host_rx_queue.extend(rep);
                            }
                            self.soc.sram[0x1EC0] = 0x67;
                            self.soc.sram[0x1EC1] = 0x85;
                            self.handle_iwdg_reset();
                        }
                    }
                    return;
                }

                // Faithful CH32V303 silicon guard: during `WFI`/`WFE` Sleep mode, `DMA1` stalls on
                // QingKe V4F unless an event/IRQ wakes the core BEFORE bytes overrun `USART3`!
                // Require `PFIC_SCTLR.WFITOWFE=1`, `PB11->EXTI11`, `EXTI_EVENR[11]=1`,
                // `EXTI_FTENR[11]=1`, and `RCC_AHBPCENR.SRAMEN=1` to wake `WFE` on the start bit!
                let can_wake_on_start_bit = (self.soc.pfic_sctlr & (1 << 3)) != 0
                    && (self.soc.afio_exticr3 & 0xF000) == 0x1000
                    && (self.soc.exti_evenr & (1 << 11)) != 0
                    && (self.soc.exti_ftenr & (1 << 11)) != 0
                    && (self.soc.rcc_ahbpcenr & (1 << 2)) != 0;
                if !self.cpu.waiting_for_irq {
                    self.soc.push_rs485_rx_bytes(bytes);
                } else if can_wake_on_start_bit {
                    self.cpu.waiting_for_irq = false; // EXTI11 start-bit Event wakes WFE in <100 ns!
                    self.soc.push_rs485_rx_bytes(bytes);
                } else {
                    self.soc.usart3_statr |= 1 << 3; // ORE overrun during stalled DMA1!
                }
                let mut reset = self.step_app_ticks_with_idle_limit(36, 10_000, 2_500);
                if !reset
                    && self.soc.bootloader_magic_u16() == 0x8567
                    && self.soc.iwdg_enabled
                    && self.soc.iwdg_rldr <= 8
                {
                    // Fast-forward final `~6.4 ms` IWDG countdown triggered by `0x0B 0x00`!
                    reset = self.step_app_ticks(400, 1_000);
                }
                let _ = reset;
            }
        }
    }

    fn push_023_reply(&mut self, addr: u8, payload: &[u8]) {
        if let Ok(f) = build_frame(addr, payload) {
            self.host_rx_queue.extend(f);
        }
    }

    fn read_app_tag(&self) -> &str {
        let raw_tag = &self.soc.flash[APP_FLASH_OFFSET + 0x200..APP_FLASH_OFFSET + 0x20C];
        let trimmed_len = raw_tag.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
        if trimmed_len > 0
            && raw_tag[..trimmed_len]
                .iter()
                .all(|&b| b.is_ascii_graphic() || b == b' ')
        {
            std::str::from_utf8(&raw_tag[..trimmed_len]).unwrap_or("empty")
        } else {
            "empty"
        }
    }

    fn handle_boot_bytes_023(&mut self, bytes: &[u8]) {
        self.mcu_rx_partial.extend_from_slice(bytes);
        let parsed = match parse_frame(&self.mcu_rx_partial) {
            Ok(p) => {
                self.mcu_rx_partial.clear();
                p
            }
            Err(_) => {
                if self.mcu_rx_partial.len() > 256 {
                    self.mcu_rx_partial.clear();
                }
                return;
            }
        };

        if parsed.addr == DFU_ADDR_BOOT_DEFAULT {
            match parsed.func {
                DFU_FUNC_BOOT_GET_UID => {
                    let uid = self.uid_bytes();
                    let mut p = Vec::with_capacity(16);
                    p.extend_from_slice(&[0x00, DFU_FUNC_BOOT_GET_UID, 0x02, 0x01]);
                    p.extend_from_slice(&uid);
                    self.push_023_reply(DFU_ADDR_BOOT_DEFAULT, &p);
                }
                DFU_FUNC_BOOT_ASSIGN_ADDR => {
                    if parsed.payload.len() >= 13 {
                        let dfu_addr = parsed.payload[0];
                        let uid = self.uid_bytes();
                        if parsed.payload[1..13] == uid {
                            self.assigned_dfu_addr = Some(dfu_addr);
                            let mut p = Vec::with_capacity(16);
                            p.extend_from_slice(&[0x00, DFU_FUNC_BOOT_ASSIGN_ADDR, 0x02, 0x01]);
                            p.extend_from_slice(&uid);
                            self.push_023_reply(dfu_addr, &p);
                        }
                    }
                }
                _ => {}
            }
            return;
        }

        if Some(parsed.addr) != self.assigned_dfu_addr || parsed.func != DFU_FUNC_BOOT_IAP {
            return;
        }

        match self.boot_state_023 {
            BootState::Idle => match parsed.payload.as_slice() {
                [0x00] => {
                    let mut p = vec![0x00, DFU_FUNC_BOOT_IAP];
                    p.extend_from_slice(b"mot0_023_C30-");
                    p.extend_from_slice(self.read_app_tag().as_bytes());
                    self.push_023_reply(parsed.addr, &p);
                }
                [0x03] => {
                    self.push_023_reply(parsed.addr, &[0x00, DFU_FUNC_BOOT_IAP, 0xE0]);
                }
                [0x01] => {
                    self.boot_state_023 = BootState::AwaitLen;
                    self.rx_stage_buf.clear();
                    self.push_023_reply(parsed.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]);
                }
                [0x02] => {
                    if self.start_app().is_ok() {
                        self.push_023_reply(parsed.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]);
                    } else {
                        self.push_023_reply(parsed.addr, &[0x01, DFU_FUNC_BOOT_IAP, 0xEE]);
                    }
                }
                _ => {}
            },
            BootState::AwaitLen => {
                if parsed.payload.len() == 4 {
                    let expected = u32::from_le_bytes([
                        parsed.payload[0],
                        parsed.payload[1],
                        parsed.payload[2],
                        parsed.payload[3],
                    ]) as usize;
                    if (0x220..=(120 * 1024)).contains(&expected) {
                        self.boot_state_023 = BootState::AwaitData {
                            expected_len: expected,
                        };
                        self.rx_stage_buf.clear();
                        self.push_023_reply(parsed.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]);
                        return;
                    }
                }
                self.boot_state_023 = BootState::Idle;
                self.push_023_reply(parsed.addr, &[0x01, DFU_FUNC_BOOT_IAP, 0xEE]);
            }
            BootState::AwaitData { expected_len } => {
                self.rx_stage_buf.extend_from_slice(&parsed.payload);
                if self.rx_stage_buf.len() < expected_len {
                    self.push_023_reply(parsed.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK]);
                } else {
                    let staged = std::mem::take(&mut self.rx_stage_buf);
                    self.boot_state_023 = BootState::Idle;
                    if staged.len() == expected_len && self.write_app_flash(&staged).is_ok() {
                        self.push_023_reply(parsed.addr, &[0x00, DFU_FUNC_BOOT_IAP, DFU_END_ACK]);
                    } else {
                        // Bad CRC or length -> stay safely in bootloader without writing flash!
                        self.push_023_reply(parsed.addr, &[0x01, DFU_FUNC_BOOT_IAP, 0xEE]);
                    }
                }
            }
        }
    }

    fn push_022_ack(&mut self, head: u8) {
        self.host_rx_queue.push_back(head);
        self.host_rx_queue.push_back(!head);
    }

    fn handle_boot_bytes_022(&mut self, bytes: &[u8]) {
        self.mcu_rx_partial.extend_from_slice(bytes);
        let pkt = self.mcu_rx_partial.clone();
        self.mcu_rx_partial.clear();

        if !self.nozzle_transparent {
            if pkt == [DFU_HEAD_ACK] {
                // Live `nozzle_mcu` replies with 1 byte `[0x75]`.
                self.host_rx_queue.push_back(DFU_HEAD_ACK);
            } else if pkt == [0x04, 0xFB] {
                self.nozzle_transparent = true;
                self.push_022_ack(DFU_HEAD_ACK);
            } else if pkt == [0x02, 0xFD] {
                // Exit nozzle bootloader to nozzle app (while motor 022 is already started)
                self.nozzle_in_bootloader = false;
                self.push_022_ack(DFU_HEAD_ACK);
            } else {
                self.mcu_rx_partial = pkt;
            }
            return;
        }

        match self.boot_state_022 {
            BootState::Idle => {
                if pkt == [DFU_HEAD_ACK] {
                    // Live `022` silently ignores bare `0x75` inside `0x04FB` transparent mode.
                } else if pkt == [0x00, 0xFF] {
                    let mut ver = b"mot2_022_C30-".to_vec();
                    ver.extend_from_slice(self.read_app_tag().as_bytes());
                    let csum = ones_comp_sum(&ver);
                    self.host_rx_queue.extend(ver);
                    self.host_rx_queue.push_back(csum);
                } else if pkt == [0x03, 0xFC] {
                    self.host_rx_queue.extend([0xC0, 0x3F]);
                } else if pkt == [0x01, 0xFE] {
                    self.boot_state_022 = BootState::AwaitLen;
                    self.rx_stage_buf.clear();
                    self.push_022_ack(DFU_HEAD_ACK);
                } else if pkt == [0x05, 0xFA] {
                    self.nozzle_transparent = false;
                    let _ = self.start_app();
                    self.push_022_ack(DFU_HEAD_ACK);
                } else if pkt == [0x02, 0xFD] {
                    if self.start_app().is_ok() {
                        self.push_022_ack(DFU_HEAD_ACK);
                    } else {
                        self.push_022_ack(0xEE);
                    }
                }
            }
            BootState::AwaitLen => {
                if pkt.len() == 5 && pkt[4] == ones_comp_sum(&pkt[..4]) {
                    let expected = u32::from_le_bytes([pkt[0], pkt[1], pkt[2], pkt[3]]) as usize;
                    if (0x220..=(120 * 1024)).contains(&expected) {
                        self.boot_state_022 = BootState::AwaitData {
                            expected_len: expected,
                        };
                        self.rx_stage_buf.clear();
                        self.push_022_ack(DFU_HEAD_ACK);
                        return;
                    }
                }
                self.boot_state_022 = BootState::Idle;
                self.push_022_ack(0xEE);
            }
            BootState::AwaitData { expected_len } => {
                if pkt.len() >= 2 && pkt[pkt.len() - 1] == ones_comp_sum(&pkt[..pkt.len() - 1]) {
                    let chunk = &pkt[..pkt.len() - 1];
                    self.rx_stage_buf.extend_from_slice(chunk);
                    if self.rx_stage_buf.len() < expected_len {
                        self.push_022_ack(DFU_HEAD_ACK);
                    } else {
                        let staged = std::mem::take(&mut self.rx_stage_buf);
                        self.boot_state_022 = BootState::Idle;
                        if staged.len() == expected_len && self.write_app_flash(&staged).is_ok() {
                            self.push_022_ack(DFU_END_ACK);
                        } else {
                            self.push_022_ack(0xEE);
                        }
                    }
                } else {
                    self.boot_state_022 = BootState::Idle;
                    self.push_022_ack(0xEE);
                }
            }
        }
    }
}

impl DfuPort for VirtualCh32Motor {
    fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
        self.process_host_bytes(data);
        Ok(())
    }

    fn read_some(&mut self, buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
        if self.host_rx_queue.is_empty() && self.mode == McuMode::AppRunning && self.app_is_k2foc {
            self.step_app_ticks(12, 2_000);
        }
        let mut n = 0usize;
        while n < buf.len() {
            let Some(b) = self.host_rx_queue.pop_front() else {
                break;
            };
            buf[n] = b;
            n += 1;
        }
        Ok(n)
    }

    fn reset_input(&mut self) -> Result<(), String> {
        self.host_rx_queue.clear();
        Ok(())
    }

    fn sleep_ms(&mut self, ms: u64) {
        if self.mode == McuMode::AppRunning && self.app_is_k2foc {
            let ticks = ((ms * 28).clamp(8, 3_000)) as u32;
            self.step_app_ticks(ticks, 1_500);
        }
    }
}

pub struct PtyVirtualMotorGuard {
    pub slave_path: String,
    pub mcu: Arc<Mutex<VirtualCh32Motor>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl PtyVirtualMotorGuard {
    pub fn spawn(motor: VirtualCh32Motor) -> io::Result<Self> {
        let mut master: libc::c_int = -1;
        let mut slave: libc::c_int = -1;
        let mut name_buf = [0 as libc::c_char; 256];
        let rc = unsafe {
            libc::openpty(
                &mut master,
                &mut slave,
                name_buf.as_mut_ptr(),
                std::ptr::null(),
                std::ptr::null(),
            )
        };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
        let master_fd = unsafe { OwnedFd::from_raw_fd(master) };
        let slave_fd = unsafe { OwnedFd::from_raw_fd(slave) };

        let c_name = unsafe { std::ffi::CStr::from_ptr(name_buf.as_ptr()) };
        let slave_path = c_name.to_string_lossy().into_owned();

        // Put master in raw mode + nonblocking so DfuPort sectors pass cleanly
        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(master_fd.as_raw_fd(), &mut tio) == 0 {
                libc::cfmakeraw(&mut tio);
                libc::tcsetattr(master_fd.as_raw_fd(), libc::TCSANOW, &tio);
            }
            let flags = libc::fcntl(master_fd.as_raw_fd(), libc::F_GETFL);
            libc::fcntl(master_fd.as_raw_fd(), libc::F_SETFL, flags | libc::O_NONBLOCK);
        }

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = stop.clone();
        let mcu = Arc::new(Mutex::new(motor));
        let mcu_bg = mcu.clone();

        let thread = thread::spawn(move || {
            let _keep_master = master_fd;
            let _keep_slave = slave_fd;
            let raw_master = _keep_master.as_raw_fd();
            let mut pfd = libc::pollfd {
                fd: raw_master,
                events: libc::POLLIN,
                revents: 0,
            };
            let mut rx_chunk = Vec::<u8>::new();
            let mut buf = [0u8; 2048];
            while !stop_bg.load(Ordering::Relaxed) {
                let prc = unsafe { libc::poll(&mut pfd, 1, 5) };
                if prc > 0 && (pfd.revents & libc::POLLIN) != 0 {
                    rx_chunk.clear();
                    loop {
                        let n = unsafe {
                            libc::read(
                                raw_master,
                                buf.as_mut_ptr().cast::<libc::c_void>(),
                                buf.len(),
                            )
                        };
                        if n > 0 {
                            rx_chunk.extend_from_slice(&buf[..n as usize]);
                            // Drain short burst to capture complete sector packet
                            std::thread::sleep(std::time::Duration::from_millis(2));
                        } else {
                            break;
                        }
                    }
                    if !rx_chunk.is_empty() {
                        let reply: Vec<u8> = {
                            let mut guard = mcu_bg.lock().unwrap();
                            guard.process_host_bytes(&rx_chunk);
                            guard.host_rx_queue.drain(..).collect()
                        };
                        if !reply.is_empty() {
                            let mut off = 0usize;
                            while off < reply.len() {
                                let w = unsafe {
                                    libc::write(
                                        raw_master,
                                        reply[off..].as_ptr().cast::<libc::c_void>(),
                                        reply.len() - off,
                                    )
                                };
                                if w > 0 {
                                    off += w as usize;
                                } else {
                                    std::thread::sleep(std::time::Duration::from_millis(1));
                                }
                            }
                        }
                    }
                } else {
                    // Advance background MCU ticks gently while idle in AppRunning
                    let mut guard = mcu_bg.lock().unwrap();
                    if guard.mode == McuMode::AppRunning && guard.app_is_k2foc {
                        guard.step_app_ticks(4, 1_500);
                    }
                }
            }
        });

        Ok(Self {
            slave_path,
            mcu,
            stop,
            thread: Some(thread),
        })
    }
}

impl Drop for PtyVirtualMotorGuard {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}
