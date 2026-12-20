//! Virtual `12 KiB` Creality GD32F303 UART bootloader (`mcu_util` protocol, `2,048 B` sectors,
//! enforcing `CRC-16/XMODEM` on `mcu0` and `CRC-16/BUYPASS` on `noz0`) + unified `VirtualGd32Mcu`
//! execution harness implementing `DfuPort`.

use std::collections::VecDeque;

use k2busd::dfu::{ones_comp_sum, DfuPort, McuTarget, DFU_END_ACK, DFU_HEAD_ACK};

use super::soc::{Gd32F303Soc, FLASH_BASE};
use super::thumb::{BusFault, StepOutcome, ThumbCpu};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum McuRunMode {
    Bootloader,
    App,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootPhase {
    WaitSync,
    Idle,
    WaitLen,
    ReceiveData,
}

/// Complete virtual GD32F303 board (`mcu0` or `noz0`): runs either the `12 KiB` factory UART
/// bootloader (for `k2busd::dfu::probe_mcu_uart` / `flash_mcu_uart`) OR executes the real
/// cross-compiled ARM Thumb-2 binary at `0x0800_3000` in `ThumbCpu` + `Gd32F303Soc`.
pub struct VirtualGd32Mcu {
    pub target: McuTarget,
    pub mode: McuRunMode,
    pub cpu: ThumbCpu,
    pub soc: Gd32F303Soc,

    // Bootloader state
    boot_phase: BootPhase,
    boot_rx: VecDeque<u8>,
    pending_len: usize,
    staged_image: Vec<u8>,
    pub boot_version_banner: &'static [u8],
    pub last_crc_rejected: bool,
    pub boot_jump_count: u32,
    pub uart_baud: u32,
}

impl VirtualGd32Mcu {
    pub fn new(target: McuTarget, start_mode: McuRunMode) -> Self {
        let banner: &'static [u8] = match target {
            McuTarget::Mcu0 => b"mcu0_140_G32-mcu0_022_000",
            McuTarget::Noz0 => b"noz0_130_G30-noz0_021_000",
        };
        Self {
            target,
            mode: start_mode,
            cpu: ThumbCpu::new(),
            soc: Gd32F303Soc::new(target),
            boot_phase: BootPhase::WaitSync,
            boot_rx: VecDeque::new(),
            pending_len: 0,
            staged_image: Vec::new(),
            boot_version_banner: banner,
            last_crc_rejected: false,
            boot_jump_count: 0,
            uart_baud: 115_200,
        }
    }

    /// Load a `.bin` directly into `0x0800_3000` and boot it immediately in `App` mode.
    pub fn boot_app_bin(&mut self, bin: &[u8]) -> Result<(), BusFault> {
        self.soc.load_flash(bin);
        self.start_app_from_flash()
    }

    /// Boot whatever image is currently in Flash at `0x0800_3000` after validating its header CRC-16!
    pub fn validate_flash_crc(&self) -> Result<usize, &'static str> {
        let flash = &self.soc.flash;
        let embedded_len = u32::from_le_bytes(flash[0x20E..0x212].try_into().unwrap()) as usize;
        if embedded_len < 0x220 || embedded_len > flash.len() {
            return Err("invalid embedded_len");
        }
        let stored_crc = u16::from_le_bytes([flash[0x20C], flash[0x20D]]);
        let mut masked = flash[..embedded_len].to_vec();
        masked[0x20C..0x212].fill(0);
        let computed = self.target.compute_crc16(&masked);
        if stored_crc != computed {
            return Err("CRC-16 mismatch");
        }
        Ok(embedded_len)
    }

    pub fn start_app_from_flash(&mut self) -> Result<(), BusFault> {
        self.soc.reset_peripherals_for_app_boot();
        self.cpu.reset_from_vtor(&mut self.soc, FLASH_BASE)?;
        // Factory bootloader jumps with PRIMASK=1 while leaving stale NVIC/SysTick/VTOR state
        // that `gd32f303_boot_init()` must scrub before `enable_irqs()`.
        self.cpu.primask = 1;
        self.mode = McuRunMode::App;
        self.boot_jump_count += 1;
        Ok(())
    }

    pub fn enter_bootloader(&mut self) {
        self.mode = McuRunMode::Bootloader;
        self.boot_phase = BootPhase::WaitSync;
        self.boot_rx.clear();
        self.pending_len = 0;
        self.staged_image.clear();
    }

    /// Execute `steps` ARM Thumb-2 instructions (`cycles_per_step` DWT/SysTick cycles each).
    /// Transitions cleanly back to `Bootloader` mode on `SCB->AIRCR.SYSRESETREQ`.
    pub fn run_steps(&mut self, steps: usize, cycles_per_step: u32) -> Result<StepOutcome, BusFault> {
        let mut last = StepOutcome::Executed;
        for _ in 0..steps {
            if self.mode != McuRunMode::App {
                return Ok(StepOutcome::SystemReset);
            }
            match self.cpu.step(&mut self.soc, cycles_per_step) {
                Ok(StepOutcome::SystemReset) => {
                    self.enter_bootloader();
                    return Ok(StepOutcome::SystemReset);
                }
                Ok(StepOutcome::Trap { pc, detail }) => {
                    let hw1 = self.soc.flash.get((pc.wrapping_sub(FLASH_BASE)) as usize..).and_then(|s| s.get(..2)).map(|b| u16::from_le_bytes([b[0], b[1]])).unwrap_or(0);
                    let hw2 = self.soc.flash.get((pc.wrapping_sub(FLASH_BASE)) as usize..).and_then(|s| s.get(2..4)).map(|b| u16::from_le_bytes([b[0], b[1]])).unwrap_or(0);
                    panic!("ThumbCpu trap at PC=0x{pc:08x} ({detail}) hw1=0x{hw1:04x} hw2=0x{hw2:04x}");
                }
                Ok(out) => last = out,
                Err(fault) => {
                    // Any SRAM overflow or illegal access faults cleanly through HardFault unless forbidden MMIO!
                    if matches!(fault, BusFault::ForbiddenFmc(_) | BusFault::ForbiddenUsart3(_)) {
                        return Err(fault);
                    }
                    if self.soc.scb_vtor != FLASH_BASE {
                        panic!("Early BusFault before VTOR relocation at PC=0x{:08x}: {fault:?}", self.cpu.pc());
                    }
                    self.soc.fault_trap_hits += 1;
                    self.cpu.enter_exception(3, &mut self.soc)?;
                    last = StepOutcome::Executed;
                }
            }
        }
        Ok(last)
    }

    /// Push raw host Klipper bytes into `USART2` RX and run enough cycles to drain/process them.
    pub fn send_host_bytes(&mut self, bytes: &[u8]) {
        self.soc.host_to_mcu.extend(bytes);
    }

    /// Drain all bytes transmitted by `k2mcu-fw` on `USART2` TX.
    pub fn drain_host_rx(&mut self) -> Vec<u8> {
        self.soc.mcu_to_host.drain(..).collect()
    }

    fn handle_bootloader_tx(&mut self, data: &[u8]) -> Result<(), String> {
        match self.boot_phase {
            BootPhase::WaitSync => {
                if data == [DFU_HEAD_ACK] {
                    self.boot_phase = BootPhase::Idle;
                    self.boot_rx.push_back(DFU_HEAD_ACK);
                }
            }
            BootPhase::Idle => {
                if data == [DFU_HEAD_ACK] {
                    self.boot_rx.push_back(DFU_HEAD_ACK);
                } else if data == [0x00, 0xFF] {
                    self.boot_rx.extend(self.boot_version_banner);
                    self.boot_rx.push_back(ones_comp_sum(self.boot_version_banner));
                } else if data == [0x03, 0xFC] {
                    // Verified on live K2 Plus: BOTH mcu0 and noz0 return 0x02 0xFD = 2048 B!
                    self.boot_rx.extend([0x02u8, 0xFDu8]);
                } else if data == [0x01, 0xFE] {
                    self.boot_phase = BootPhase::WaitLen;
                    self.staged_image.clear();
                    self.pending_len = 0;
                    self.last_crc_rejected = false;
                    self.boot_rx.extend([DFU_HEAD_ACK, !DFU_HEAD_ACK]);
                } else if data == [0x02, 0xFD] {
                    if self.validate_flash_crc().is_ok() {
                        self.boot_rx.extend([DFU_HEAD_ACK, !DFU_HEAD_ACK]);
                        self.start_app_from_flash()
                            .map_err(|f| format!("boot start_app fault: {f:?}"))?;
                    } else {
                        self.last_crc_rejected = true;
                        self.boot_rx.extend([0x1Fu8, !0x1Fu8]);
                    }
                } else {
                    self.boot_rx.extend([0x1Fu8, !0x1Fu8]);
                }
            }
            BootPhase::WaitLen => {
                if data.len() == 5 && data[4] == ones_comp_sum(&data[..4]) {
                    let len = u32::from_le_bytes(data[..4].try_into().unwrap()) as usize;
                    if (0x220..=self.soc.flash.len()).contains(&len) {
                        self.pending_len = len;
                        self.staged_image.clear();
                        self.boot_phase = BootPhase::ReceiveData;
                        self.boot_rx.extend([DFU_HEAD_ACK, !DFU_HEAD_ACK]);
                        return Ok(());
                    }
                }
                self.boot_phase = BootPhase::Idle;
                self.boot_rx.extend([0x1Fu8, !0x1Fu8]);
            }
            BootPhase::ReceiveData => {
                if data.len() < 2 {
                    self.boot_rx.extend([0x1Fu8, !0x1Fu8]);
                    return Ok(());
                }
                let payload = &data[..data.len() - 1];
                let chk = data[data.len() - 1];
                if chk != ones_comp_sum(payload) {
                    self.boot_rx.extend([0x1Fu8, !0x1Fu8]);
                    return Ok(());
                }
                self.staged_image.extend_from_slice(payload);
                if self.staged_image.len() >= self.pending_len {
                    self.staged_image.truncate(self.pending_len);
                    // Validate target-specific CRC-16 (`XMODEM` on mcu0, `BUYPASS` on noz0) BEFORE committing!
                    let stored_crc =
                        u16::from_le_bytes([self.staged_image[0x20C], self.staged_image[0x20D]]);
                    let embedded_len = u32::from_le_bytes(
                        self.staged_image[0x20E..0x212].try_into().unwrap(),
                    ) as usize;
                    let mut masked = self.staged_image.clone();
                    masked[0x20C..0x212].fill(0);
                    let computed = self.target.compute_crc16(&masked);
                    self.boot_phase = BootPhase::Idle;
                    if embedded_len == self.staged_image.len() && stored_crc == computed {
                        self.soc.load_flash(&self.staged_image);
                        self.boot_rx.extend([
                            DFU_HEAD_ACK,
                            !DFU_HEAD_ACK,
                            DFU_END_ACK,
                            !DFU_END_ACK,
                        ]);
                    } else {
                        self.last_crc_rejected = true;
                        self.boot_rx.extend([0x1Fu8, !0x1Fu8]);
                    }
                } else {
                    self.boot_rx.extend([DFU_HEAD_ACK, !DFU_HEAD_ACK]);
                }
            }
        }
        Ok(())
    }
}

impl DfuPort for VirtualGd32Mcu {
    fn set_baud(&mut self, baud: u32) -> Result<(), String> {
        self.uart_baud = baud;
        Ok(())
    }

    fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
        if self.mode == McuRunMode::App {
            // In App mode (230,400 baud), feed Klipper bytes into the live ARM firmware
            // so `enter_mcu_boot_klipper` can learn `receive_seq` and invoke `cmd::RESET`!
            self.send_host_bytes(data);
            self.run_steps(45_000, 10)
                .map_err(|f| format!("ARM app fault during DfuPort write: {f:?}"))?;
            return Ok(());
        }
        self.handle_bootloader_tx(data)
    }

    fn read_some(&mut self, buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
        // Always drain any pending bootloader TX bytes first (e.g. the `0x75 0x8A` ACK emitted
        // by `0x02 0xFD` right before transitioning `self.mode` to `McuRunMode::App`).
        let src = if !self.boot_rx.is_empty() || self.mode == McuRunMode::Bootloader {
            &mut self.boot_rx
        } else {
            &mut self.soc.mcu_to_host
        };
        let mut n = 0usize;
        while n < buf.len() {
            let Some(b) = src.pop_front() else {
                break;
            };
            buf[n] = b;
            n += 1;
        }
        Ok(n)
    }

    fn reset_input(&mut self) -> Result<(), String> {
        self.boot_rx.clear();
        self.soc.mcu_to_host.clear();
        Ok(())
    }

    fn sleep_ms(&mut self, _ms: u64) {}
}
