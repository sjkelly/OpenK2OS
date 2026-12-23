//! End-to-end instruction-level `GigaDevice GD32E230` (`ARM Cortex-M23`) silicon emulator,
//! bit-banged I2C slave `FM175XX` (`0x28`) + virtual AES-128-encrypted Creality Mifare Classic 1K
//! spool tag, and factory `0xFB`/`0xF0` (`128 B`) bootloader DFU test suite executing the real
//! cross-compiled `k2rfid-gd32e230.bin` binary!

mod gd32_emu;

use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use gd32_emu::thumb::{ArmBus, BusFault, StepOutcome, ThumbCpu};
use k2busd::dfu::{
    crc16_buypass, flash_rfid_g21, inspect_rfid_image, probe_rfid_g21_ex, DfuPort, RfidFlashOpts,
    DFU_ADDR_ASSIGNED_RFID_DEFAULT, DFU_ADDR_BOOT_RFID, DFU_END_ACK, DFU_FUNC_BOOT_ASSIGN_ADDR,
    DFU_FUNC_BOOT_GET_UID, DFU_FUNC_BOOT_IAP, DFU_HEAD_ACK, RFID_FLASH_BASE, RFID_MAX_APP_BYTES,
};
use k2busd::proto::{build_frame, find_reply, parse_frame, ParsedFrame};
use k2rfid_core::{
    derive_creality_key_a, encrypt_creality_block, ADDR_SIDE_RFID, BAUD_CODE_1250000,
    BAUD_CODE_230400, BAUD_CODE_625000, CMD_MF_AUTHENT, CMD_POWER_DOWN, CMD_SOFT_RESET,
    CMD_TRANSCEIVE, FUNC_ENTER_BOOT, FUNC_READ_DIAG, FUNC_READ_META, FUNC_READ_TAG,
    FUNC_READ_VERSION, FUNC_SET_BAUD, FW_TAG, NDEF_KIND_SPOOLMAN, REG_BIT_FRAMING, REG_COMMAND,
    REG_FIFO_DATA, REG_FIFO_LEVEL, REG_STATUS2, REG_TX_CONTROL, REG_VERSION, SET_BAUD_MAGIC_0,
    SET_BAUD_MAGIC_1, STATUS_CRC_ERR, TAG_KIND_CREALITY_MIFARE, TAG_KIND_NTAG_NDEF,
};

const FLASH_TOTAL: usize = 64 * 1024;
const BOOT_SIZE: usize = 12 * 1024; // 0x0800_0000..0x0800_2FFF
const SRAM_SIZE: usize = 8 * 1024; // 0x2000_0000..0x2000_1FFF

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root")
        .to_path_buf()
}

fn elf32_to_stamped_rfid_bin(elf_bytes: &[u8]) -> Result<Vec<u8>, String> {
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
        if p_type == 1 && p_filesz > 0 && p_paddr >= RFID_FLASH_BASE as usize {
            min_lma = min_lma.min(p_paddr);
            max_end = max_end.max(p_paddr + p_filesz);
            segs.push((p_paddr, &elf_bytes[p_offset..p_offset + p_filesz]));
        }
    }
    if min_lma != RFID_FLASH_BASE as usize || max_end <= min_lma + 0x220 {
        return Err(format!(
            "unexpected GD32E230 LMA bounds 0x{min_lma:08x}..0x{max_end:08x}"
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

fn load_k2rfid_bin() -> Result<Vec<u8>, String> {
    if let Ok(dir) = std::env::var("K2RFID_FW_DIR") {
        for cand in [
            Path::new(&dir).join("k2rfid-gd32e230.bin"),
            Path::new(&dir).join("share/k2rfid/k2rfid-gd32e230.bin"),
        ] {
            if cand.is_file() {
                return fs::read(&cand).map_err(|e| format!("read {}: {e}", cand.display()));
            }
        }
    }
    let elf = workspace_root().join("target/thumbv8m.base-none-eabi/release/k2rfid_gd32e230");
    if !elf.is_file() {
        let out = Command::new("cargo")
            .current_dir(workspace_root())
            .env_remove("RUSTFLAGS")
            .env_remove("CARGO_ENCODED_RUSTFLAGS")
            .env_remove("CARGO_BUILD_RUSTFLAGS")
            .env(
                "CARGO_TARGET_THUMBV8M_BASE_NONE_EABI_RUSTFLAGS",
                "-C target-cpu=cortex-m23 -C opt-level=z",
            )
            .args([
                "build",
                "--release",
                "--offline",
                "-p",
                "k2rfid-fw",
                "--target",
                "thumbv8m.base-none-eabi",
            ])
            .output()
            .map_err(|e| format!("spawn cargo build k2rfid-fw: {e}"))?;
        if !out.status.success() {
            return Err(format!(
                "cargo build k2rfid-fw failed:\n{}",
                String::from_utf8_lossy(&out.stderr)
            ));
        }
    }
    let raw = fs::read(&elf).map_err(|e| format!("read {}: {e}", elf.display()))?;
    elf32_to_stamped_rfid_bin(&raw)
}

fn make_synthetic_stock_rfd0_bin() -> Vec<u8> {
    let mut bin = vec![0u8; 1024];
    bin[0..4].copy_from_slice(&0x2000_2000u32.to_le_bytes());
    let thumb_fn = (RFID_FLASH_BASE + 0x221).to_le_bytes();
    for idx in 1..48usize {
        bin[idx * 4..idx * 4 + 4].copy_from_slice(&thumb_fn);
    }
    bin[0x200..0x20C].copy_from_slice(b"rfd0_000_010");
    let len = bin.len() as u32;
    bin[0x20C..0x212].fill(0);
    let crc = crc16_buypass(&bin);
    bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
    bin[0x20E..0x212].copy_from_slice(&len.to_le_bytes());
    bin
}

/// Bit-level I2C slave (`0x28` = `0x50` W / `0x51` R) + `FM17522`/`FM17550` RF state machine
/// driven directly by `k2rfid-fw`'s real `GPIOA` `PA0` (`SCL`) & `PA1` (`SDA`) pin transitions!
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum I2cState {
    Idle,
    RxAddr { bit: u8, byte: u8 },
    TxAckAddr { is_read: bool },
    RxReg { bit: u8, byte: u8 },
    TxAckReg,
    RxVal { bit: u8, byte: u8 },
    TxAckVal,
    TxData { bit: u8, byte: u8 },
    RxMasterAck,
}

struct VirtualFm175xxI2c {
    prev_scl: bool,
    prev_sda: bool,
    state: I2cState,
    slave_sda_low: bool,
    cur_reg: u8,

    // FM175XX registers + FIFO + virtual Creality Mifare Classic 1K spool
    regs: [u8; 64],
    fifo: [u8; 64],
    fifo_rd: usize,
    fifo_wr: usize,
    card_present: bool,
    ntag_mode: bool,
    uid: [u8; 4],
    ntag_uid7: [u8; 7],
    ntag_mem: [u8; 64],
    key_a: [u8; 6],
    blocks: [[u8; 16]; 3],
    authed: bool,
    soft_resets: u32,
    power_down_entries: u32,
    i2c_transactions: u32,
}

impl VirtualFm175xxI2c {
    fn new(uid: [u8; 4], spool40: &[u8; 40]) -> Self {
        let mut b4 = [0u8; 16];
        let mut b5 = [0u8; 16];
        let mut b6 = [0u8; 16];
        b4.copy_from_slice(&spool40[0..16]);
        b5.copy_from_slice(&spool40[16..32]);
        b6[0..8].copy_from_slice(&spool40[32..40]);
        let mut regs = [0u8; 64];
        regs[REG_VERSION as usize] = 0x88;
        // Build a synthetic NTAG215 Type 2 NDEF Spoolman URI tag (`web+spoolman:s-42`)
        let uri_body = b"web+spoolman:s-42";
        let mut ntag_mem = [0u8; 64];
        ntag_mem[0] = 0x03;
        ntag_mem[1] = (4 + 1 + uri_body.len()) as u8;
        ntag_mem[2] = 0xD1;
        ntag_mem[3] = 1;
        ntag_mem[4] = (1 + uri_body.len()) as u8;
        ntag_mem[5] = b'U';
        ntag_mem[6] = 0x00;
        ntag_mem[7..7 + uri_body.len()].copy_from_slice(uri_body);
        ntag_mem[7 + uri_body.len()] = 0xFE;
        Self {
            prev_scl: true,
            prev_sda: true,
            state: I2cState::Idle,
            slave_sda_low: false,
            cur_reg: 0,
            regs,
            fifo: [0u8; 64],
            fifo_rd: 0,
            fifo_wr: 0,
            card_present: false,
            ntag_mode: false,
            uid,
            ntag_uid7: [0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6],
            ntag_mem,
            key_a: derive_creality_key_a(uid),
            blocks: [
                encrypt_creality_block(&b4),
                encrypt_creality_block(&b5),
                encrypt_creality_block(&b6),
            ],
            authed: false,
            soft_resets: 0,
            power_down_entries: 0,
            i2c_transactions: 0,
        }
    }

    fn push_fifo(&mut self, bytes: &[u8]) {
        self.fifo_rd = 0;
        self.fifo_wr = bytes.len();
        self.fifo[..bytes.len()].copy_from_slice(bytes);
    }

    fn execute_cmd(&mut self) {
        let cmd = self.regs[REG_COMMAND as usize];
        let tx_len = self.fifo_wr - self.fifo_rd;
        let mut tx = [0u8; 32];
        tx[..tx_len].copy_from_slice(&self.fifo[self.fifo_rd..self.fifo_wr]);
        self.fifo_rd = 0;
        self.fifo_wr = 0;

        if !self.card_present || (self.regs[REG_TX_CONTROL as usize] & 0x03) == 0 {
            return;
        }
        if cmd == CMD_TRANSCEIVE && tx_len >= 1 {
            if self.ntag_mode {
                match tx[0] {
                    0x52 => self.push_fifo(&[0x44, 0x00]), // NTAG215 ATQA
                    0x93 if tx_len == 2 && tx[1] == 0x20 => {
                        let cl1 = [0x88, self.ntag_uid7[0], self.ntag_uid7[1], self.ntag_uid7[2]];
                        let bcc = cl1[0] ^ cl1[1] ^ cl1[2] ^ cl1[3];
                        self.push_fifo(&[cl1[0], cl1[1], cl1[2], cl1[3], bcc]);
                    }
                    0x93 if tx_len == 7 && tx[1] == 0x70 => {
                        self.push_fifo(&[0x04]); // Cascade bit set
                    }
                    0x95 if tx_len == 2 && tx[1] == 0x20 => {
                        let cl2 = [self.ntag_uid7[3], self.ntag_uid7[4], self.ntag_uid7[5], self.ntag_uid7[6]];
                        let bcc = cl2[0] ^ cl2[1] ^ cl2[2] ^ cl2[3];
                        self.push_fifo(&[cl2[0], cl2[1], cl2[2], cl2[3], bcc]);
                    }
                    0x95 if tx_len == 7 && tx[1] == 0x70 => {
                        self.push_fifo(&[0x00]); // NTAG SAK
                    }
                    0x30 if tx_len == 2 && tx[1] >= 4 => {
                        let off = ((tx[1] - 4) as usize) * 4;
                        if off + 16 <= self.ntag_mem.len() {
                            let mut chunk = [0u8; 16];
                            chunk.copy_from_slice(&self.ntag_mem[off..off + 16]);
                            self.push_fifo(&chunk);
                        }
                    }
                    _ => {}
                }
            } else {
                match tx[0] {
                    0x52 => self.push_fifo(&[0x04, 0x00]),
                    0x93 if tx_len == 2 && tx[1] == 0x20 => {
                        let bcc = self.uid[0] ^ self.uid[1] ^ self.uid[2] ^ self.uid[3];
                        self.push_fifo(&[self.uid[0], self.uid[1], self.uid[2], self.uid[3], bcc]);
                    }
                    0x93 if tx_len == 7 && tx[1] == 0x70 => {
                        self.push_fifo(&[0x08]);
                    }
                    0x30 if tx_len == 2 && self.authed && (4..=6).contains(&tx[1]) => {
                        let blk = self.blocks[(tx[1] - 4) as usize];
                        self.push_fifo(&blk);
                    }
                    _ => {}
                }
            }
        } else if cmd == CMD_MF_AUTHENT && tx_len == 12 && tx[0] == 0x60 {
            if tx[2..8] == self.key_a && tx[8..12] == self.uid {
                self.authed = true;
                self.regs[REG_STATUS2 as usize] |= 0x08;
            } else {
                self.authed = false;
                self.regs[REG_STATUS2 as usize] &= !0x08;
            }
        }
    }

    fn reg_read(&mut self, reg: u8) -> u8 {
        let r = (reg & 0x3F) as usize;
        self.i2c_transactions += 1;
        if r == REG_FIFO_LEVEL as usize {
            (self.fifo_wr - self.fifo_rd) as u8
        } else if r == REG_FIFO_DATA as usize {
            if self.fifo_rd < self.fifo_wr {
                let v = self.fifo[self.fifo_rd];
                self.fifo_rd += 1;
                v
            } else {
                0
            }
        } else {
            self.regs[r]
        }
    }

    fn reg_write(&mut self, reg: u8, val: u8) {
        let r = (reg & 0x3F) as usize;
        self.i2c_transactions += 1;
        if r == REG_COMMAND as usize && val == CMD_SOFT_RESET {
            self.soft_resets += 1;
            self.regs[r] = 0x20;
            self.regs[REG_STATUS2 as usize] = 0;
            self.authed = false;
            self.fifo_rd = 0;
            self.fifo_wr = 0;
        } else if r == REG_COMMAND as usize && (val & CMD_POWER_DOWN) != 0 {
            self.power_down_entries += 1;
            self.regs[r] = val;
        } else if r == REG_FIFO_LEVEL as usize && (val & 0x80) != 0 {
            self.fifo_rd = 0;
            self.fifo_wr = 0;
        } else if r == REG_FIFO_DATA as usize {
            if self.fifo_wr < self.fifo.len() {
                self.fifo[self.fifo_wr] = val;
                self.fifo_wr += 1;
            }
        } else {
            self.regs[r] = val;
            if r == REG_BIT_FRAMING as usize && (val & 0x80) != 0 {
                self.execute_cmd();
            }
        }
    }

    fn on_pins(&mut self, scl: bool, sda_master_out: bool, sda_is_out: bool) {
        let sda_line = if sda_is_out {
            sda_master_out && !self.slave_sda_low
        } else {
            !self.slave_sda_low
        };

        // Detect I2C START / STOP while SCL is HIGH
        if self.prev_scl && scl {
            if self.prev_sda && !sda_line {
                // START condition!
                self.state = I2cState::RxAddr { bit: 0, byte: 0 };
                self.slave_sda_low = false;
                self.prev_scl = scl;
                self.prev_sda = sda_line;
                return;
            } else if !self.prev_sda && sda_line {
                // STOP condition!
                self.state = I2cState::Idle;
                self.slave_sda_low = false;
                self.prev_scl = scl;
                self.prev_sda = sda_line;
                return;
            }
        }

        let scl_rise = !self.prev_scl && scl;
        let scl_fall = self.prev_scl && !scl;

        if scl_rise {
            match self.state {
                I2cState::RxAddr { bit, byte } => {
                    let nb = (byte << 1) | if sda_line { 1 } else { 0 };
                    if bit == 7 {
                        if nb == 0x50 {
                            self.state = I2cState::TxAckAddr { is_read: false };
                        } else if nb == 0x51 {
                            self.state = I2cState::TxAckAddr { is_read: true };
                        } else {
                            self.state = I2cState::Idle;
                        }
                    } else {
                        self.state = I2cState::RxAddr { bit: bit + 1, byte: nb };
                    }
                }
                I2cState::RxReg { bit, byte } => {
                    let nb = (byte << 1) | if sda_line { 1 } else { 0 };
                    if bit == 7 {
                        self.cur_reg = nb & 0x3F;
                        self.state = I2cState::TxAckReg;
                    } else {
                        self.state = I2cState::RxReg { bit: bit + 1, byte: nb };
                    }
                }
                I2cState::RxVal { bit, byte } => {
                    let nb = (byte << 1) | if sda_line { 1 } else { 0 };
                    if bit == 7 {
                        self.reg_write(self.cur_reg, nb);
                        self.state = I2cState::TxAckVal;
                    } else {
                        self.state = I2cState::RxVal { bit: bit + 1, byte: nb };
                    }
                }
                I2cState::RxMasterAck => {
                    self.state = I2cState::Idle;
                }
                _ => {}
            }
        }

        if scl_fall {
            match self.state {
                I2cState::TxAckAddr { is_read } => {
                    if !self.slave_sda_low {
                        self.slave_sda_low = true; // Drive ACK LOW for 9th clock!
                    } else {
                        // End of ACK clock -> transition to data phase!
                        if is_read {
                            let val = self.reg_read(self.cur_reg);
                            self.slave_sda_low = (val & 0x80) == 0;
                            self.state = I2cState::TxData { bit: 0, byte: val };
                        } else {
                            self.slave_sda_low = false;
                            self.state = I2cState::RxReg { bit: 0, byte: 0 };
                        }
                    }
                }
                I2cState::TxAckReg => {
                    if !self.slave_sda_low {
                        self.slave_sda_low = true;
                    } else {
                        self.slave_sda_low = false;
                        self.state = I2cState::RxVal { bit: 0, byte: 0 };
                    }
                }
                I2cState::TxAckVal => {
                    if !self.slave_sda_low {
                        self.slave_sda_low = true;
                    } else {
                        self.slave_sda_low = false;
                        self.state = I2cState::Idle;
                    }
                }
                I2cState::TxData { bit, byte } => {
                    if bit == 7 {
                        self.slave_sda_low = false;
                        self.state = I2cState::RxMasterAck;
                    } else {
                        let nb = bit + 1;
                        self.slave_sda_low = ((byte >> (7 - nb)) & 1) == 0;
                        self.state = I2cState::TxData { bit: nb, byte };
                    }
                }
                _ => {}
            }
        }

        self.prev_scl = scl;
        self.prev_sda = if sda_is_out {
            sda_master_out && !self.slave_sda_low
        } else {
            !self.slave_sda_low
        };
    }

    fn sda_line_high(&self, sda_master_out: bool, sda_is_out: bool) -> bool {
        if sda_is_out {
            sda_master_out && !self.slave_sda_low
        } else {
            !self.slave_sda_low
        }
    }
}

/// Complete `GigaDevice GD32E230` (`ARM Cortex-M23`, `64 KiB` Flash, `8 KiB` SRAM) SoC model.
struct Gd32E230Soc {
    flash: [u8; FLASH_TOTAL],
    sram: [u8; SRAM_SIZE],

    rcu_ctl: u32,
    rcu_cfg0: u32,
    rcu_ahben: u32,
    rcu_apb2en: u32,
    rcu_apb1en: u32,
    fmc_ws: u32,

    gpioa_ctl: u32,
    gpioa_omode: u32,
    gpioa_ospd: u32,
    gpioa_pud: u32,
    gpioa_octl: u32,
    gpioa_afsel0: u32,
    gpioa_afsel1: u32,

    usart0_ctl0: u32,
    usart0_ctl1: u32,
    usart0_ctl2: u32,
    usart0_baud: u32,
    usart0_rt: u32,
    usart0_rx_fifo: VecDeque<u8>,
    usart0_tx_out: Vec<u8>,
    usart0_irq_pending: bool,
    usart0_idle_pending: bool,
    dma_ch2_ctl: u32,
    dma_ch2_cnt: u32,
    dma_ch2_reload: u32,
    dma_ch2_paddr: u32,
    dma_ch2_maddr: u32,
    dma_ch2_rx_bytes: u64,

    timer2_ch1cv: u32,
    timer5_ctl0: u32,
    timer5_dmainten: u32,
    timer5_intf: u32,
    timer5_psc: u32,
    timer5_car: u32,
    timer5_ms_accum: u32,
    timer5_10ms_irqs: u32,
    timer5_irq_pending: bool,

    fwdgt_enabled: bool,
    fwdgt_reloads: u32,

    nvic_iser: u32,
    nvic_ipr: [u32; 8],
    scb_vtor: u32,
    reset_requested: bool,

    fm175xx: VirtualFm175xxI2c,
}

impl Gd32E230Soc {
    fn new(uid: [u8; 4], spool40: &[u8; 40]) -> Self {
        Self {
            flash: [0xFFu8; FLASH_TOTAL],
            sram: [0u8; SRAM_SIZE],
            rcu_ctl: 0x0000_0003,
            rcu_cfg0: 0,
            rcu_ahben: 0,
            rcu_apb2en: 0,
            rcu_apb1en: 0,
            fmc_ws: 0,
            gpioa_ctl: 0x2800_0000,
            gpioa_omode: 0,
            gpioa_ospd: 0,
            gpioa_pud: 0,
            gpioa_octl: 0,
            gpioa_afsel0: 0,
            gpioa_afsel1: 0,
            usart0_ctl0: 0,
            usart0_ctl1: 0,
            usart0_ctl2: 0,
            usart0_baud: 0,
            usart0_rt: 0,
            usart0_rx_fifo: VecDeque::new(),
            usart0_tx_out: Vec::new(),
            usart0_irq_pending: false,
            usart0_idle_pending: false,
            dma_ch2_ctl: 0,
            dma_ch2_cnt: 0,
            dma_ch2_reload: 0,
            dma_ch2_paddr: 0,
            dma_ch2_maddr: 0,
            dma_ch2_rx_bytes: 0,
            timer2_ch1cv: 0,
            timer5_ctl0: 0,
            timer5_dmainten: 0,
            timer5_intf: 0,
            timer5_psc: 0,
            timer5_car: 0,
            timer5_ms_accum: 0,
            timer5_10ms_irqs: 0,
            timer5_irq_pending: false,
            fwdgt_enabled: false,
            fwdgt_reloads: 0,
            nvic_iser: 0,
            nvic_ipr: [0; 8],
            scb_vtor: 0x0800_3000,
            reset_requested: false,
            fm175xx: VirtualFm175xxI2c::new(uid, spool40),
        }
    }

    fn reset_peripherals(&mut self) {
        self.sram.fill(0);
        self.rcu_ctl = 0x0000_0003;
        self.rcu_cfg0 = 0;
        self.rcu_ahben = 0;
        self.rcu_apb2en = 0;
        self.rcu_apb1en = 0;
        self.fmc_ws = 0;
        self.gpioa_octl = 0;
        self.usart0_ctl2 = 0;
        self.usart0_rx_fifo.clear();
        self.usart0_tx_out.clear();
        self.usart0_irq_pending = false;
        self.usart0_idle_pending = false;
        self.dma_ch2_ctl = 0;
        self.dma_ch2_cnt = 0;
        self.dma_ch2_reload = 0;
        self.dma_ch2_paddr = 0;
        self.dma_ch2_maddr = 0;
        self.dma_ch2_rx_bytes = 0;
        self.timer5_ms_accum = 0;
        self.timer5_irq_pending = false;
        self.nvic_iser = 0;
        self.scb_vtor = 0x0800_3000;
        self.reset_requested = false;
    }

    fn sync_i2c_pins(&mut self) {
        let scl = (self.gpioa_octl & (1 << 0)) != 0;
        let sda_out = (self.gpioa_octl & (1 << 1)) != 0;
        let sda_is_out = ((self.gpioa_ctl >> 2) & 0x3) == 0b01;
        self.fm175xx.on_pins(scl, sda_out, sda_is_out);
    }

    fn pa6_is_high(&self) -> bool {
        (self.gpioa_octl & (1 << 6)) != 0
    }

    fn tick_1ms(&mut self) {
        if (self.timer5_ctl0 & 1) != 0 {
            let period_ms = ((self.timer5_car.saturating_add(1)) / 1000).max(1);
            self.timer5_ms_accum += 1;
            if self.timer5_ms_accum >= period_ms {
                self.timer5_ms_accum = 0;
                self.timer5_intf |= 1;
                if period_ms >= 10 {
                    self.timer5_10ms_irqs += 1;
                }
                if (self.timer5_dmainten & 1) != 0 {
                    self.timer5_irq_pending = true;
                }
            }
        }
    }

    fn push_rx_byte(&mut self, b: u8) {
        let uen = (self.usart0_ctl0 & (1 << 0)) != 0;
        let ren = (self.usart0_ctl0 & (1 << 2)) != 0;
        if !uen || !ren {
            return;
        }
        // Hardware circular DMA_CH2 RX (`USART0_CTL2.DENR=1`, `RCU_AHBEN.DMAEN=1`, `DMA_CH2.CHEN=1`)
        if (self.usart0_ctl2 & (1 << 6)) != 0
            && (self.rcu_ahben & (1 << 0)) != 0
            && (self.dma_ch2_ctl & 1) != 0
            && self.dma_ch2_paddr == 0x4001_3824
            && self.dma_ch2_reload > 0
            && (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32).contains(&self.dma_ch2_maddr)
        {
            let base_off = (self.dma_ch2_maddr - 0x2000_0000) as usize;
            let len = self.dma_ch2_reload as usize;
            if base_off + len <= SRAM_SIZE {
                let rem = self.dma_ch2_cnt.clamp(1, self.dma_ch2_reload) as usize;
                let idx = (len - rem) % len;
                self.sram[base_off + idx] = b;
                self.dma_ch2_cnt = if rem <= 1 {
                    self.dma_ch2_reload
                } else {
                    (rem - 1) as u32
                };
                self.dma_ch2_rx_bytes += 1;
                if (self.usart0_ctl0 & (1 << 4)) != 0 {
                    self.usart0_idle_pending = true;
                }
                return;
            }
        }
        self.usart0_rx_fifo.push_back(b);
        if (self.usart0_ctl0 & (1 << 5)) != 0 {
            self.usart0_irq_pending = true;
        }
    }
}

impl ArmBus for Gd32E230Soc {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault> {
        if (0x0800_0000..0x0800_0000 + FLASH_TOTAL as u32).contains(&addr) {
            return Ok(self.flash[(addr - 0x0800_0000) as usize]);
        }
        if (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32).contains(&addr) {
            return Ok(self.sram[(addr - 0x2000_0000) as usize]);
        }
        if (0x2000_2000..0x2001_0000).contains(&addr) {
            return Err(BusFault::SramOverflow(addr));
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
        if (0x0800_0000..0x0800_0000 + FLASH_TOTAL as u32 - 3).contains(&addr) {
            let off = (addr - 0x0800_0000) as usize;
            return Ok(u32::from_le_bytes(
                self.flash[off..off + 4].try_into().unwrap(),
            ));
        }
        if (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32 - 3).contains(&addr) {
            let off = (addr - 0x2000_0000) as usize;
            return Ok(u32::from_le_bytes(
                self.sram[off..off + 4].try_into().unwrap(),
            ));
        }
        if (0x2000_2000..0x2001_0000).contains(&addr) {
            return Err(BusFault::SramOverflow(addr));
        }
        if (0x4002_2004..=0x4002_2FFF).contains(&addr) {
            return Err(BusFault::ForbiddenFmc(addr));
        }
        match addr {
            0x4002_0030 => Ok(self.dma_ch2_ctl),
            0x4002_0034 => Ok(self.dma_ch2_cnt),
            0x4002_0038 => Ok(self.dma_ch2_paddr),
            0x4002_003C => Ok(self.dma_ch2_maddr),
            0x4002_1000 => Ok(self.rcu_ctl),
            0x4002_1004 => Ok(self.rcu_cfg0),
            0x4002_1014 => Ok(self.rcu_ahben),
            0x4002_1018 => Ok(self.rcu_apb2en),
            0x4002_101C => Ok(self.rcu_apb1en),
            0x4002_2000 => Ok(self.fmc_ws),
            0x4800_0000 => Ok(self.gpioa_ctl),
            0x4800_0004 => Ok(self.gpioa_omode),
            0x4800_0008 => Ok(self.gpioa_ospd),
            0x4800_000C => Ok(self.gpioa_pud),
            0x4800_0010 => {
                let sda_is_out = ((self.gpioa_ctl >> 2) & 0x3) == 0b01;
                let sda_out = (self.gpioa_octl & (1 << 1)) != 0;
                let mut istat = self.gpioa_octl;
                if self.fm175xx.sda_line_high(sda_out, sda_is_out) {
                    istat |= 1 << 1;
                } else {
                    istat &= !(1 << 1);
                }
                Ok(istat)
            }
            0x4800_0014 => Ok(self.gpioa_octl),
            0x4800_0020 => Ok(self.gpioa_afsel0),
            0x4800_0024 => Ok(self.gpioa_afsel1),
            0x4001_3800 => Ok(self.usart0_ctl0),
            0x4001_3808 => Ok(self.usart0_ctl2),
            0x4001_380C => Ok(self.usart0_baud),
            0x4001_381C => {
                let mut st = (1 << 7) | (1 << 6); // TBE | TC
                if self.usart0_idle_pending {
                    st |= 1 << 4; // IDLEF
                }
                if !self.usart0_rx_fifo.is_empty() {
                    st |= 1 << 5; // RBNE
                }
                Ok(st)
            }
            0x4001_3824 => {
                let b = self.usart0_rx_fifo.pop_front().unwrap_or(0);
                if self.usart0_rx_fifo.is_empty() {
                    self.usart0_irq_pending = false;
                }
                Ok(b as u32)
            }
            0x4000_1010 => Ok(self.timer5_intf),
            0x4000_300C => Ok(0), // FWDGT_STAT ready
            0xE000_E100 => Ok(self.nvic_iser),
            0xE000_E400..=0xE000_E41C => Ok(self.nvic_ipr[((addr - 0xE000_E400) / 4) as usize]),
            0xE000_ED08 => Ok(self.scb_vtor),
            0xE000_E010..=0xE000_EDFF => Ok(0),
            _ => Err(BusFault::UnmappedRead(addr)),
        }
    }

    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault> {
        if (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32).contains(&addr) {
            self.sram[(addr - 0x2000_0000) as usize] = val;
            return Ok(());
        }
        // Cortex-M23 strictly forbids byte writes to NVIC_IPR / SCB_SHPR!
        if (0xE000_E400..=0xE000_EDFF).contains(&addr) {
            return Err(BusFault::UnmappedWrite(addr));
        }
        Err(BusFault::UnmappedWrite(addr))
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault> {
        if (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32 - 1).contains(&addr) {
            let off = (addr - 0x2000_0000) as usize;
            self.sram[off..off + 2].copy_from_slice(&val.to_le_bytes());
            return Ok(());
        }
        Err(BusFault::UnmappedWrite(addr))
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault> {
        if (0x2000_0000..0x2000_0000 + SRAM_SIZE as u32 - 3).contains(&addr) {
            let off = (addr - 0x2000_0000) as usize;
            self.sram[off..off + 4].copy_from_slice(&val.to_le_bytes());
            return Ok(());
        }
        if (0x2000_2000..0x2001_0000).contains(&addr) {
            return Err(BusFault::SramOverflow(addr));
        }
        if (0x4002_2004..=0x4002_2FFF).contains(&addr) {
            return Err(BusFault::ForbiddenFmc(addr));
        }
        match addr {
            0x4002_0030 => {
                self.dma_ch2_ctl = val;
                Ok(())
            }
            0x4002_0034 => {
                self.dma_ch2_cnt = val & 0xFFFF;
                self.dma_ch2_reload = val & 0xFFFF;
                Ok(())
            }
            0x4002_0038 => {
                self.dma_ch2_paddr = val;
                Ok(())
            }
            0x4002_003C => {
                self.dma_ch2_maddr = val;
                Ok(())
            }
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
                self.rcu_ctl = v;
                Ok(())
            }
            0x4002_1004 => {
                let scs = val & 0x03;
                self.rcu_cfg0 = (val & !0x0C) | (scs << 2);
                Ok(())
            }
            0x4002_1014 => {
                self.rcu_ahben = val;
                Ok(())
            }
            0x4002_1018 => {
                self.rcu_apb2en = val;
                Ok(())
            }
            0x4002_101C => {
                self.rcu_apb1en = val;
                Ok(())
            }
            0x4002_2000 => {
                self.fmc_ws = val;
                Ok(())
            }
            0x4800_0000 => {
                self.gpioa_ctl = val;
                self.sync_i2c_pins();
                Ok(())
            }
            0x4800_0004 => {
                self.gpioa_omode = val;
                Ok(())
            }
            0x4800_0008 => {
                self.gpioa_ospd = val;
                Ok(())
            }
            0x4800_000C => {
                self.gpioa_pud = val;
                Ok(())
            }
            0x4800_0014 => {
                self.gpioa_octl = val & 0xFFFF;
                self.sync_i2c_pins();
                Ok(())
            }
            0x4800_0018 => {
                self.gpioa_octl |= val & 0xFFFF;
                self.gpioa_octl &= !(val >> 16);
                self.sync_i2c_pins();
                Ok(())
            }
            0x4800_0020 => {
                self.gpioa_afsel0 = val;
                Ok(())
            }
            0x4800_0024 => {
                self.gpioa_afsel1 = val;
                Ok(())
            }
            0x4800_0028 => {
                self.gpioa_octl &= !(val & 0xFFFF);
                self.sync_i2c_pins();
                Ok(())
            }
            0x4001_3800 => {
                self.usart0_ctl0 = val;
                Ok(())
            }
            0x4001_3804 => {
                self.usart0_ctl1 = val;
                Ok(())
            }
            0x4001_3808 => {
                self.usart0_ctl2 = val;
                Ok(())
            }
            0x4001_3818 => Ok(()),
            0x4001_3820 => {
                if (val & (1 << 4)) != 0 {
                    self.usart0_idle_pending = false;
                }
                Ok(())
            }
            0x4001_380C => {
                self.usart0_baud = val;
                Ok(())
            }
            0x4001_3814 => {
                self.usart0_rt = val;
                Ok(())
            }
            0x4001_3828 => {
                self.usart0_tx_out.push((val & 0xFF) as u8);
                Ok(())
            }
            0x4000_0438 => {
                self.timer2_ch1cv = val;
                Ok(())
            }
            0x4000_0400..=0x4000_044C => Ok(()),
            0x4000_1000 => {
                self.timer5_ctl0 = val;
                Ok(())
            }
            0x4000_100C => {
                self.timer5_dmainten = val;
                Ok(())
            }
            0x4000_1010 => {
                self.timer5_intf = val;
                if (val & 1) == 0 {
                    self.timer5_ms_accum = 0;
        self.timer5_irq_pending = false;
                }
                Ok(())
            }
            0x4000_1014 | 0x4000_1024 => Ok(()),
            0x4000_1028 => {
                self.timer5_psc = val;
                Ok(())
            }
            0x4000_102C => {
                self.timer5_car = val;
                self.timer5_ms_accum = 0;
                Ok(())
            }
            0x4000_3000 => {
                if val == 0xCCCC {
                    self.fwdgt_enabled = true;
                } else if val == 0xAAAA {
                    self.fwdgt_reloads += 1;
                }
                Ok(())
            }
            0x4000_3004 | 0x4000_3008 => Ok(()),
            0xE000_E100 => {
                self.nvic_iser |= val;
                Ok(())
            }
            0xE000_E180 => {
                self.nvic_iser &= !val;
                Ok(())
            }
            0xE000_E280 => Ok(()),
            0xE000_E400..=0xE000_E41C => {
                self.nvic_ipr[((addr - 0xE000_E400) / 4) as usize] = val;
                Ok(())
            }
            0xE000_ED08 => {
                self.scb_vtor = val;
                Ok(())
            }
            0xE000_ED0C => {
                if (val & 0xFFFF_0004) == 0x05FA_0004 {
                    self.reset_requested = true;
                }
                Ok(())
            }
            0xE000_E010..=0xE000_EDFF => Ok(()),
            _ => Err(BusFault::UnmappedWrite(addr)),
        }
    }

    fn vtor(&self) -> u32 {
        self.scb_vtor
    }

    fn tick_cycles(&mut self, _cycles: u32) {}

    fn take_pending_exception(
        &mut self,
        current_ipsr: u32,
        primask: u32,
        _basepri: u32,
    ) -> Option<u32> {
        if primask != 0 || current_ipsr != 0 {
            return None;
        }
        if ((!self.usart0_rx_fifo.is_empty() && (self.usart0_ctl0 & (1 << 5)) != 0)
            || (self.usart0_idle_pending && (self.usart0_ctl0 & (1 << 4)) != 0))
            && (self.nvic_iser & (1 << 27)) != 0
        {
            return Some(16 + 27); // Exception 43 = USART0 (RBNE or IDLEIE wake!)
        }
        if self.timer5_irq_pending && (self.nvic_iser & (1 << 17)) != 0 {
            self.timer5_ms_accum = 0;
        self.timer5_irq_pending = false;
            return Some(16 + 17); // Exception 33 = TIMER5
        }
        None
    }

    fn is_reset_requested(&self) -> bool {
        self.reset_requested
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootPhase {
    Idle,
    AwaitLen,
    Receiving { expected_len: usize, written: usize },
}

struct VirtualRfidReader {
    uid: [u8; 12],
    in_bootloader: bool,
    assigned_dfu_addr: Option<u8>,
    boot_phase: BootPhase,
    cpu: ThumbCpu,
    soc: Gd32E230Soc,
    rx_buf: Vec<u8>,
    tx_queue: VecDeque<u8>,
    wfi_count: u64,
}

impl VirtualRfidReader {
    fn new(uid: [u8; 12], tag_uid: [u8; 4], spool40: &[u8; 40]) -> Self {
        Self {
            uid,
            in_bootloader: true,
            assigned_dfu_addr: None,
            boot_phase: BootPhase::Idle,
            cpu: ThumbCpu::new(),
            soc: Gd32E230Soc::new(tag_uid, spool40),
            rx_buf: Vec::new(),
            tx_queue: VecDeque::new(),
            wfi_count: 0,
        }
    }

    fn app_tag_in_flash(&self) -> String {
        let raw = &self.soc.flash[BOOT_SIZE + 0x200..BOOT_SIZE + 0x20C];
        if raw.iter().all(|&b| b == 0xFF) {
            return "rfd0_000_010".to_string();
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
        if !(0x220..=RFID_MAX_APP_BYTES).contains(&app_len) {
            return Err(format!("invalid flashed RFID app_len {app_len}"));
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
        self.cpu
            .reset_from_vtor(&mut self.soc, RFID_FLASH_BASE)
            .map_err(|e| format!("reset_from_vtor fault {e:?}"))?;
        self.in_bootloader = false;
        self.assigned_dfu_addr = None;
        self.boot_phase = BootPhase::Idle;
        Ok(())
    }

    fn step_app_ms(&mut self, ms_ticks: usize, insns_per_ms: usize) {
        if self.in_bootloader {
            return;
        }
        for _ in 0..ms_ticks {
            for _ in 0..insns_per_ms {
                match self.cpu.step(&mut self.soc, 1) {
                    Ok(StepOutcome::Executed) => {}
                    Ok(StepOutcome::Wfi) => {
                        self.wfi_count += 1;
                        // Sleep until TIMER5 1 ms tick or USART0 IDLEF wakes CPU!
                        break;
                    }
                    Ok(StepOutcome::SystemReset) => {
                        self.soc.reset_requested = false;
                        self.in_bootloader = true;
                        self.assigned_dfu_addr = None;
                        self.boot_phase = BootPhase::Idle;
                        return;
                    }
                    Ok(StepOutcome::Trap { pc, detail }) => {
                        panic!("unexpected Cortex-M23 trap at 0x{pc:08x}: {detail}");
                    }
                    Err(bf) => {
                        panic!("unexpected GD32E230 bus fault {bf:?} at pc=0x{:08x}", self.cpu.pc());
                    }
                }
            }
            self.soc.tick_1ms();
            if !self.soc.usart0_tx_out.is_empty() {
                self.tx_queue.extend(self.soc.usart0_tx_out.drain(..));
            }
        }
    }

    fn handle_bootloader_frame(&mut self, f: &ParsedFrame) {
        if f.addr == DFU_ADDR_BOOT_RFID && f.func == DFU_FUNC_BOOT_GET_UID && self.assigned_dfu_addr.is_none() {
            let mut p = vec![0x00, DFU_FUNC_BOOT_GET_UID, 0x04, 0x01];
            p.extend_from_slice(&self.uid);
            self.tx_queue.extend(build_frame(DFU_ADDR_BOOT_RFID, &p).unwrap());
            return;
        }
        if f.addr == DFU_ADDR_BOOT_RFID && f.func == DFU_FUNC_BOOT_ASSIGN_ADDR && f.payload.len() >= 13 {
            if f.payload[1..13] == self.uid {
                let new_addr = f.payload[0];
                self.assigned_dfu_addr = Some(new_addr);
                let mut p = vec![0x00, DFU_FUNC_BOOT_ASSIGN_ADDR, new_addr];
                p.extend_from_slice(&self.uid);
                self.tx_queue.extend(build_frame(new_addr, &p).unwrap());
            }
            return;
        }
        if Some(f.addr) == self.assigned_dfu_addr && f.func == DFU_FUNC_BOOT_IAP {
            let d = f.payload.as_slice();
            match self.boot_phase {
                BootPhase::Idle => {
                    if d == [0x00] {
                        let ver = format!("rfd0_010_G21-{}", self.app_tag_in_flash());
                        let mut p = vec![0x00, DFU_FUNC_BOOT_IAP];
                        p.extend_from_slice(ver.as_bytes());
                        self.tx_queue.extend(build_frame(f.addr, &p).unwrap());
                    } else if d == [0x03] {
                        // Live-verified rfd0_010_G21 sector code = 0xE0 (-32 => 128 B)!
                        self.tx_queue
                            .extend(build_frame(f.addr, &[0x00, DFU_FUNC_BOOT_IAP, 0xE0]).unwrap());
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
                        panic!("FORBIDDEN 0xF0 0x06 private flash erase sent to RFID!");
                    }
                }
                BootPhase::AwaitLen => {
                    assert_eq!(d.len(), 4);
                    let len = u32::from_le_bytes(d[0..4].try_into().unwrap()) as usize;
                    assert!(len <= RFID_MAX_APP_BYTES);
                    let erase_end = BOOT_SIZE + len.div_ceil(1024) * 1024;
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
                    assert!(d.len() <= 128, "chunk {} B exceeds 128 B RFID sector", d.len());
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
}

impl DfuPort for VirtualRfidReader {
    fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
        if self.in_bootloader {
            self.rx_buf.extend_from_slice(data);
            let mut cursor = 0;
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
                self.step_app_ms(1, 15_000);
            }
            self.step_app_ms(6, 15_000);
        }
        Ok(())
    }

    fn read_some(&mut self, buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
        if !self.in_bootloader && self.tx_queue.is_empty() {
            self.step_app_ms(15, 25_000);
        }
        let mut n = 0;
        while n < buf.len() {
            if let Some(b) = self.tx_queue.pop_front() {
                buf[n] = b;
                n += 1;
            } else {
                break;
            }
        }
        Ok(n)
    }

    fn reset_input(&mut self) -> Result<(), String> {
        self.tx_queue.clear();
        Ok(())
    }

    fn sleep_ms(&mut self, ms: u64) {
        self.step_app_ms((ms.min(60)) as usize, 15_000);
    }
}

fn xfer_rfid(port: &mut VirtualRfidReader, func: u8, data: &[u8]) -> ParsedFrame {
    let mut payload = Vec::with_capacity(2 + data.len());
    payload.push(0x00);
    payload.push(func);
    payload.extend_from_slice(data);
    let tx = build_frame(ADDR_SIDE_RFID, &payload).unwrap();
    port.reset_input().unwrap();
    port.write_all(&tx).unwrap();
    let mut rx = vec![0u8; 128];
    let n = port.read_some(&mut rx, 200).unwrap();
    let (frame, _, _) = find_reply(&rx[..n], ADDR_SIDE_RFID, Some(func), Some(128));
    parse_frame(&frame.unwrap_or_else(|| {
        panic!("no RFID reply for func=0x{func:02x} (raw={:02x?})", &rx[..n])
    }))
    .unwrap()
}

#[test]
fn gd32e230_rfid_dfu_bitbang_i2c_aes_spool_latch_pa6_and_rollback() {
    let img = load_k2rfid_bin().expect("load real compiled k2rfid-gd32e230.bin");
    let info = inspect_rfid_image(&img, false).expect("k2rfid image must pass strict audit");
    assert_eq!(info.version_tag, "k2r0_010_004");
    assert_eq!(info.initial_msp_hex, "0x20002000");

    // Live-probed K2 Plus 0x11 GD32E230 UID + realistic encrypted Creality Hyper PLA spool tag!
    let live_uid = [0x7B, 0x55, 0x53, 0x4D, 0x39, 0x46, 0x46, 0x0F, 0x54, 0x48, 0x33, 0x42];
    let spool40 = *b"C15240276A21010010FFFFFF0330123456000000";
    let mut port = VirtualRfidReader::new(live_uid, [0xDE, 0xAD, 0xBE, 0xEF], &spool40);

    // 1. Dry-run DFU check
    let dry = flash_rfid_g21(&mut port, &img, &RfidFlashOpts::default()).expect("dry run");
    assert!(dry.dry_run && port.in_bootloader);

    // 2. Full 0xFB / 0xF0 (128 B chunk) DFU execution into virtual GD32E230 Flash
    let report = flash_rfid_g21(
        &mut port,
        &img,
        &RfidFlashOpts {
            enter_boot: false,
            dry_run: false,
            verify_wake: true,
            ..RfidFlashOpts::default()
        },
    )
    .expect("RFID DFU execute");
    assert!(report.ok && report.app_started);
    assert_eq!(report.sector_size_bytes, 128);
    assert!(!port.in_bootloader);

    // 3. Verify 72 MHz HXTAL*9 PLL, FMC_WS=2, DMA_CH2 circular RX, PA7 muted, PA6 LOW, FWDGT active,
    //    AND IMMEDIATE boot FM175XX probe (`0x0F` reports `fm175xx_ok=1` BEFORE waiting 140 ms!).
    assert_eq!(port.soc.fmc_ws & 0x07, 2);
    assert_eq!(port.soc.rcu_cfg0 & 0x0C, 0x08);
    assert_ne!(port.soc.rcu_ahben & (1 << 0), 0, "DMAEN must be enabled");
    assert_eq!(port.soc.usart0_baud, 312);
    assert_eq!(port.soc.usart0_ctl2, 1 << 6, "USART0_CTL2.DENR must be enabled");
    assert_eq!(port.soc.dma_ch2_ctl, 0x20A1, "DMA_CH2 circular RX high priority");
    assert_eq!(port.soc.usart0_ctl0 & (1 << 5), 0, "RBNEIE must be 0 under circular DMA");
    assert!(port.soc.dma_ch2_rx_bytes > 0, "RX bytes must arrive via DMA_CH2");
    assert_eq!(port.soc.timer2_ch1cv, 0, "PA7 PWM must remain muted");
    assert!(!port.soc.pa6_is_high(), "PA6 notify must boot LOW");
    assert!(port.soc.fwdgt_enabled && port.soc.fwdgt_reloads > 0);
    assert!(
        port.soc.fm175xx.soft_resets >= 1 && port.soc.fm175xx.i2c_transactions >= 4,
        "boot probe_chip() must immediately talk to FM175XX over bit-banged I2C!"
    );

    // 4. Verify IMMEDIATE boot 0x0F diag (fm175xx_ok=1, chip=0x88, i2c_err=0) BEFORE 140 ms dwell,
    //    0x14 (27 B "010\0k2r0_010_002..."), and 0x02 ("unknown")
    let diag = xfer_rfid(&mut port, FUNC_READ_DIAG, &[]);
    assert_eq!(diag.payload.len(), 18);
    assert_eq!(&diag.payload[0..12], &FW_TAG);
    assert_eq!(diag.payload[12], 1, "immediate boot 0x0F fm175xx_ok must be 1!");
    assert_eq!(diag.payload[13], 0x88, "chip VersionReg must be 0x88!");
    assert_eq!(diag.payload[14], 0, "card_valid=0 before tap");
    assert_eq!(diag.payload[15], 0, "PA6=0 before tap");
    assert_eq!(diag.payload[17], 0, "zero I2C errors!");

    let ver = xfer_rfid(&mut port, FUNC_READ_VERSION, &[]);
    assert_eq!(ver.payload.len(), 27);
    assert_eq!(&ver.payload[0..4], b"010\0");
    assert_eq!(&ver.payload[4..16], &FW_TAG);

    let unk = xfer_rfid(&mut port, FUNC_READ_TAG, &[]);
    assert_eq!(&unk.payload, b"unknown");

    // 5. Verify unicast bad-CRC returns status = 0x02 (matching stock rfd0!)
    let bad_crc = [0xF7, ADDR_SIDE_RFID, 0x03, 0x00, FUNC_READ_TAG, 0x00];
    port.reset_input().unwrap();
    port.write_all(&bad_crc).unwrap();
    let mut rx = vec![0u8; 64];
    let n = port.read_some(&mut rx, 200).unwrap();
    let (err_f, _, _) = find_reply(&rx[..n], ADDR_SIDE_RFID, Some(FUNC_READ_TAG), Some(64));
    let err_p = parse_frame(&err_f.expect("expected CRC error reply")).unwrap();
    assert_eq!(err_p.status, STATUS_CRC_ERR);

    // 6. TAP VIRTUAL ENCRYPTED CREALITY SPOOL TAG!
    //    k2rfid-fw bit-bangs WUPA -> Anticoll -> Select -> AES-128 Key A -> MFAuthent ->
    //    Read Blocks 4/5/6 -> AES-128 Decrypt -> latches 40 B record & asserts PA6 HIGH!
    port.soc.fm175xx.card_present = true;
    for _ in 0..40 {
        port.step_app_ms(20, 20_000);
        if port.soc.pa6_is_high() {
            break;
        }
    }
    assert!(
        port.soc.pa6_is_high(),
        "PA6 notify pin MUST rise HIGH after bit-banged I2C Mifare + AES-128 spool decode!"
    );

    // 7. REMOVE SPOOL FROM RF FIELD (brief tap!): record must STAY LATCHED!
    port.soc.fm175xx.card_present = false;
    port.step_app_ms(30, 15_000);
    assert!(port.soc.pa6_is_high(), "PA6 must stay HIGH until host reads 0x02");

    // 8. Host reads 0x15 metadata (non-destructive) AND 0x02 (40 B decrypted spool record + clears PA6 LOW!)
    let meta_mf = xfer_rfid(&mut port, FUNC_READ_META, &[]);
    assert_eq!(meta_mf.payload[0], TAG_KIND_CREALITY_MIFARE);
    assert_eq!(meta_mf.payload[1], 4);
    assert_eq!(&meta_mf.payload[2..6], &[0xDE, 0xAD, 0xBE, 0xEF]);
    assert!(port.soc.pa6_is_high(), "0x15 meta read must NOT clear PA6");

    let tag_rep = xfer_rfid(&mut port, FUNC_READ_TAG, &[]);
    assert_eq!(tag_rep.payload.as_slice(), &spool40);
    assert!(!port.soc.pa6_is_high(), "0x02 read must clear PA6 LOW!");

    // 8a. Wait out 2.0 s tag-removal cooldown (verifying FM175XX PowerDown + GD32E230 WFI sleep!),
    //     then tap an NTAG215 Spoolman NDEF tag (`web+spoolman:s-42`) and verify 0x15 decode!
    port.step_app_ms(2_300, 15_000);
    assert!(
        port.soc.fm175xx.power_down_entries >= 1,
        "FM175XX must enter soft PowerDown (0x10) during idle/cooldown!"
    );
    assert!(
        port.wfi_count >= 10 && port.soc.timer5_10ms_irqs >= 10,
        "GD32E230 Cortex-M23 must sleep in WFI with 10 ms low-rate TIMER5 during idle waits! (wfi_count={}, t10={})",
        port.wfi_count,
        port.soc.timer5_10ms_irqs
    );

    port.soc.fm175xx.ntag_mode = true;
    port.soc.fm175xx.card_present = true;
    for _ in 0..40 {
        port.step_app_ms(20, 20_000);
        if port.soc.pa6_is_high() {
            break;
        }
    }
    assert!(
        port.soc.pa6_is_high(),
        "PA6 notify pin MUST rise HIGH after NTAG215 NDEF tag decode!"
    );
    let meta_ntag = xfer_rfid(&mut port, FUNC_READ_META, &[]);
    assert_eq!(meta_ntag.payload[0], TAG_KIND_NTAG_NDEF);
    assert_eq!(meta_ntag.payload[1], 7);
    assert_eq!(&meta_ntag.payload[2..9], &[0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6]);
    assert_eq!(meta_ntag.payload[9], NDEF_KIND_SPOOLMAN);
    let plen = meta_ntag.payload[10] as usize;
    assert_eq!(&meta_ntag.payload[11..11 + plen], b"web+spoolman:s-42");
    let ntag_02 = xfer_rfid(&mut port, FUNC_READ_TAG, &[]);
    assert_eq!(ntag_02.payload.len(), 40);
    assert!(!port.soc.pa6_is_high(), "0x02 clears PA6 after NTAG read");
    port.soc.fm175xx.card_present = false;

    // 8b. Verify dynamic RS-485 baud (`FUNC_SET_BAUD = 0x0D`):
    //     Broadcast 625k (`BAUD=115`) -> Unicast 1.25M (`BAUD=58`) -> valid peer frame refreshes
    //     deadman -> 10.0 s silence auto-reverts back to 230.4k (`BAUD=312`)!
    let bcast_625 = build_frame(
        0xFF,
        &[0x00, FUNC_SET_BAUD, BAUD_CODE_625000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1],
    )
    .unwrap();
    port.write_all(&bcast_625).unwrap();
    assert_eq!(port.soc.usart0_baud, 115, "RFID must switch to 625k BAUD=115");
    let ucast_1250 = xfer_rfid(
        &mut port,
        FUNC_SET_BAUD,
        &[BAUD_CODE_1250000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1],
    );
    assert_eq!(ucast_1250.payload, vec![BAUD_CODE_1250000]);
    assert_eq!(port.soc.usart0_baud, 58, "RFID must switch to 1.25M BAUD=58");

    // Step 6.0 s, send a valid peer frame (0x81 motor) -> deadman refreshes; then >10 s silence -> 230.4k!
    port.step_app_ms(6_000, 120);
    port.step_app_ms(10, 15_000);
    assert_eq!(port.soc.usart0_baud, 58, "still 1.25M at 6.0 s");
    let peer_frame = build_frame(0x81, &[0x00, 0x08, 0x12]).unwrap();
    port.write_all(&peer_frame).unwrap();
    port.step_app_ms(6_000, 120);
    port.step_app_ms(10, 15_000);
    assert_eq!(port.soc.usart0_baud, 58, "peer frame must refresh 10 s deadman!");
    port.step_app_ms(4_200, 120);
    port.step_app_ms(20, 15_000);
    assert_eq!(
        port.soc.usart0_baud, 312,
        "10.0 s silence MUST auto-revert RFID USART0_BAUD to 312 (230.4k)!"
    );
    let _ = BAUD_CODE_230400;

    // 9. Ignore CFS `0xFF 00 0B 01`, then verify warm `0x11 00 0B 00` re-entry into 0xFB bootloader
    //    and reversible stock rollback!
    let cfs_boot = build_frame(0xFF, &[0x00, FUNC_ENTER_BOOT, 0x01]).unwrap();
    port.write_all(&cfs_boot).unwrap();
    assert!(!port.in_bootloader);

    let probed =
        probe_rfid_g21_ex(&mut port, true, DFU_ADDR_ASSIGNED_RFID_DEFAULT, true).expect("warm 0x0B probe+exit");
    assert_eq!(probed.boot_version_ascii, "rfd0_010_G21-k2r0_010_004");
    assert_eq!(probed.sector_size_bytes, 128);
    assert!(probed.exited_to_app && !port.in_bootloader);
    // Allow booted app to finish gd32e230_boot_init() before issuing warm 0x0B rollback.
    port.sleep_ms(100);

    let stock_bin = make_synthetic_stock_rfd0_bin();
    assert!(inspect_rfid_image(&stock_bin, false).is_err());
    let rb = flash_rfid_g21(
        &mut port,
        &stock_bin,
        &RfidFlashOpts {
            enter_boot: true,
            allow_stock_rollback: true,
            dry_run: false,
            ..RfidFlashOpts::default()
        },
    )
    .expect("stock rollback");
    assert!(rb.ok && rb.image.is_stock_rollback);
}
