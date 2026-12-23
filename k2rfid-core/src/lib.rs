//! Zero-dependency `#![no_std]` core for Creality K2 Plus (`F008`) `GD32E230`
//! side-spool RFID reader (`0x11`, `rfd0_010_G21`) with `FM17522`/`FM17550`/`WS1850S`
//! I2C ISO14443A / Mifare Classic 1K / NTAG support and RS-485 protocol engine.

#![no_std]
#![deny(warnings)]

pub mod aes128;

use aes128::{aes128_decrypt_block, aes128_encrypt_block};

pub const FRAME_HEAD: u8 = 0xF7;
pub const ADDR_SIDE_RFID: u8 = 0x11;
pub const ADDR_BROADCAST: u8 = 0xFF;

pub const FUNC_READ_TAG: u8 = 0x02;
pub const FUNC_ENTER_BOOT: u8 = 0x0B;
pub const FUNC_SET_BAUD: u8 = 0x0D;
pub const FUNC_READ_DIAG: u8 = 0x0F;
pub const FUNC_READ_VERSION: u8 = 0x14;
/// Extended open-source metadata opcode (`[tag_kind, uid_len, uid[7], ndef_kind, payload_len, payload..]`).
pub const FUNC_READ_META: u8 = 0x15;

pub const SET_BAUD_MAGIC_0: u8 = 0xA5;
pub const SET_BAUD_MAGIC_1: u8 = 0x5A;
pub const BAUD_CODE_230400: u8 = 0x00;
pub const BAUD_CODE_625000: u8 = 0x01;
pub const BAUD_CODE_1250000: u8 = 0x02;

pub const STATUS_OK: u8 = 0x00;
pub const STATUS_CRC_ERR: u8 = 0x02;

pub const FW_TAG: [u8; 12] = *b"k2r0_010_003";
pub const MAX_FRAME_BYTES: usize = 80;
pub const SPOOL_RECORD_LEN: usize = 40;
pub const VERSION_REPLY_LEN: usize = 27;
pub const META_PAYLOAD_MAX: usize = 48;

pub const TAG_KIND_NONE: u8 = 0;
pub const TAG_KIND_CREALITY_MIFARE: u8 = 1;
pub const TAG_KIND_PLAIN_MIFARE: u8 = 2;
pub const TAG_KIND_NTAG_NDEF: u8 = 3;
pub const TAG_KIND_NTAG_RAW: u8 = 4;

pub const NDEF_KIND_NONE: u8 = 0;
pub const NDEF_KIND_TEXT: u8 = 1;
pub const NDEF_KIND_URI: u8 = 2;
pub const NDEF_KIND_JSON: u8 = 3;
pub const NDEF_KIND_SPOOLMAN: u8 = 4;

/// 7-bit I2C slave address of `FM17522` / `FM17550` / `WS1850S` (`0x50` W / `0x51` R).
pub const FM175XX_I2C_ADDR_7BIT: u8 = 0x28;
pub const FM175XX_I2C_WRITE: u8 = 0x50;
pub const FM175XX_I2C_READ: u8 = 0x51;

// FM175XX / MFRC522 registers
pub const REG_COMMAND: u8 = 0x01;
pub const REG_STATUS2: u8 = 0x08;
pub const REG_FIFO_DATA: u8 = 0x09;
pub const REG_FIFO_LEVEL: u8 = 0x0A;
pub const REG_CONTROL: u8 = 0x0C;
pub const REG_BIT_FRAMING: u8 = 0x0D;
pub const REG_TX_MODE: u8 = 0x12;
pub const REG_RX_MODE: u8 = 0x13;
pub const REG_TX_CONTROL: u8 = 0x14;
pub const REG_TX_ASK: u8 = 0x15;
pub const REG_RX_THRESHOLD: u8 = 0x18;
pub const REG_MOD_WIDTH: u8 = 0x24;
pub const REG_RF_CFG: u8 = 0x26;
pub const REG_GS_N: u8 = 0x27;
pub const REG_CW_GS_P: u8 = 0x28;
pub const REG_VERSION: u8 = 0x37;

pub const CMD_IDLE: u8 = 0x00;
pub const CMD_TRANSCEIVE: u8 = 0x0C;
pub const CMD_MF_AUTHENT: u8 = 0x0E;
pub const CMD_SOFT_RESET: u8 = 0x0F;
/// `FM175XX` / `MFRC522` `CommandReg` bit 4 (`PowerDown`: turns off 27.12 MHz osc & analog front-end, `~10 uA`).
pub const CMD_POWER_DOWN: u8 = 0x10;

/// Creality spool tag sector-1 Key A derivation key (`AES-128-ECB(uid*4)[..6]`).
pub const CREALITY_TAG_AUTH_KEY: [u8; 16] = *b"q3bu^t1nqfZ(pf$1";
/// Creality spool tag block 4/5/6 payload decryption key (`AES-128-ECB`).
pub const CREALITY_TAG_DATA_KEY: [u8; 16] = *b"H@CFkRnz@KAtBJp2";

#[inline]
pub fn crc8_smbus_step(mut crc: u8, b: u8) -> u8 {
    crc ^= b;
    for _ in 0..8 {
        if (crc & 0x80) != 0 {
            crc = (crc << 1) ^ 0x07;
        } else {
            crc <<= 1;
        }
    }
    crc
}

/// Non-reflected CRC-8/SMBUS (`poly = 0x07`, `init = 0x00`).
pub fn crc8_smbus(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in data {
        crc = crc8_smbus_step(crc, b);
    }
    crc
}

/// Derive 6-byte Mifare Classic Sector-1 Key A from a 4-byte ISO14443A UID.
pub fn derive_creality_key_a(uid4: [u8; 4]) -> [u8; 6] {
    let mut input = [0u8; 16];
    let mut i = 0;
    while i < 4 {
        input[i] = uid4[i];
        input[4 + i] = uid4[i];
        input[8 + i] = uid4[i];
        input[12 + i] = uid4[i];
        i += 1;
    }
    let out = aes128_encrypt_block(&CREALITY_TAG_AUTH_KEY, &input);
    [out[0], out[1], out[2], out[3], out[4], out[5]]
}

/// Decrypt one 16-byte Creality Mifare Classic block (blocks 4, 5, or 6).
pub fn decrypt_creality_block(cipher: &[u8; 16]) -> [u8; 16] {
    aes128_decrypt_block(&CREALITY_TAG_DATA_KEY, cipher)
}

/// Encrypt one 16-byte Creality Mifare Classic block (used by host/emulator tests).
pub fn encrypt_creality_block(plain: &[u8; 16]) -> [u8; 16] {
    aes128_encrypt_block(&CREALITY_TAG_DATA_KEY, plain)
}

/// Assemble the normalized 40-byte ASCII spool string from decrypted blocks 4, 5, and 6.
pub fn assemble_spool_record(b4: &[u8; 16], b5: &[u8; 16], b6: &[u8; 16]) -> [u8; SPOOL_RECORD_LEN] {
    let mut out = [0u8; SPOOL_RECORD_LEN];
    out[0..16].copy_from_slice(b4);
    out[11] = b'1';
    out[16..32].copy_from_slice(b5);
    out[17] = b'0';
    out[32..40].copy_from_slice(&b6[0..8]);
    out
}

/// Format 20 raw NTAG/Ultralight bytes (pages 4..8) into 40 uppercase ASCII hex characters.
pub fn format_ntag_hex(raw20: &[u8; 20]) -> [u8; SPOOL_RECORD_LEN] {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut out = [0u8; SPOOL_RECORD_LEN];
    for (i, &b) in raw20.iter().enumerate() {
        out[i * 2] = HEX[(b >> 4) as usize];
        out[i * 2 + 1] = HEX[(b & 0x0F) as usize];
    }
    out
}

/// Hardware I2C register & delay abstraction for `FM17522` / `FM17550` / `WS1850S`.
pub trait Fm175xxBus {
    fn read_reg(&mut self, reg: u8) -> Result<u8, u8>;
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), u8>;
    fn delay_ms(&mut self, ms: u32);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DetectedCard {
    pub atqa: [u8; 2],
    pub uid_cl1: [u8; 4],
    pub uid_cl2: [u8; 4],
    pub sak: u8,
}

impl DetectedCard {
    #[inline]
    pub const fn is_mifare_classic_1k(&self) -> bool {
        self.atqa[0] == 0x04 && self.atqa[1] == 0x00
    }
}

fn modify_reg<B: Fm175xxBus>(bus: &mut B, reg: u8, mask: u8, set: bool) -> Result<(), u8> {
    let cur = bus.read_reg(reg)?;
    let next = if set { cur | mask } else { cur & !mask };
    bus.write_reg(reg, next)
}

/// Put `FM175XX` into soft `PowerDown` (`CommandReg` bit 4 = `0x10`, `~10 uA`, digital I2C alive).
pub fn fm175xx_power_down<B: Fm175xxBus>(bus: &mut B) -> Result<(), u8> {
    let _ = modify_reg(bus, REG_TX_CONTROL, 0x03, false);
    bus.write_reg(REG_COMMAND, CMD_POWER_DOWN)
}

/// Wake `FM175XX` from soft `PowerDown` by clearing bit 4 and polling until the 27.12 MHz
/// oscillator stabilizes (`CommandReg & 0x10 == 0`, per MFRC522/FM17522 datasheet).
pub fn fm175xx_wake<B: Fm175xxBus>(bus: &mut B) -> Result<(), u8> {
    bus.write_reg(REG_COMMAND, CMD_IDLE)?;
    for _ in 0..5 {
        let cmd = bus.read_reg(REG_COMMAND)?;
        if (cmd & CMD_POWER_DOWN) == 0 {
            return Ok(());
        }
        bus.delay_ms(1);
    }
    Ok(())
}

/// Soft-reset `FM175XX` and verify `CommandReg == 0x20` (matching stock `0x08005bd4`).
pub fn fm175xx_soft_reset<B: Fm175xxBus>(bus: &mut B) -> Result<u8, u8> {
    let _ = fm175xx_wake(bus);
    bus.write_reg(REG_COMMAND, CMD_SOFT_RESET)?;
    bus.delay_ms(1);
    let cmd = bus.read_reg(REG_COMMAND)?;
    if cmd != 0x20 {
        return Err(0x10);
    }
    let ver = bus.read_reg(REG_VERSION).unwrap_or(0);
    Ok(ver)
}

/// Configure `FM175XX` analog ISO14443A 106 kbps registers (exact match to stock `0x08005a00`).
pub fn fm175xx_init_rf<B: Fm175xxBus>(bus: &mut B) -> Result<(), u8> {
    bus.write_reg(REG_MOD_WIDTH, 0x26)?;
    modify_reg(bus, REG_TX_ASK, 0x40, true)?;
    bus.write_reg(REG_GS_N, 0xF0)?;
    bus.write_reg(REG_CW_GS_P, 0x1F)?;
    bus.write_reg(REG_CONTROL, 0x10)?;
    bus.write_reg(REG_RF_CFG, 0x40)?;
    bus.write_reg(REG_RX_THRESHOLD, 0x54)?;
    Ok(())
}

/// Control `FM175XX` TX1/TX2 antenna drivers (`0` = off, `3` = both on, +10 ms settle).
pub fn fm175xx_set_antenna<B: Fm175xxBus>(bus: &mut B, enable: bool) -> Result<(), u8> {
    modify_reg(bus, REG_TX_CONTROL, 0x03, enable)?;
    bus.delay_ms(10);
    Ok(())
}

/// Full ISO14443A WUPA + CL1 (+ CL2 for 7-byte UID) card activation.
pub fn fm175xx_detect_card<B: Fm175xxBus>(bus: &mut B) -> Result<DetectedCard, u8> {
    // 1. WUPA (0x52, 7-bit short frame, CRC off)
    bus.write_reg(REG_TX_MODE, 0x00)?;
    bus.write_reg(REG_RX_MODE, 0x00)?;
    bus.write_reg(REG_COMMAND, CMD_IDLE)?;
    bus.write_reg(REG_FIFO_LEVEL, 0x80)?;
    bus.write_reg(REG_FIFO_DATA, 0x52)?;
    bus.write_reg(REG_COMMAND, CMD_TRANSCEIVE)?;
    bus.write_reg(REG_BIT_FRAMING, 0x87)?;
    bus.delay_ms(1);
    if bus.read_reg(REG_FIFO_LEVEL)? != 2 {
        return Err(0x21);
    }
    let atqa = [bus.read_reg(REG_FIFO_DATA)?, bus.read_reg(REG_FIFO_DATA)?];

    // 2. Anticollision CL1 (0x93 0x20)
    let (uid_cl1, bcc1) = fm175xx_anticoll(bus, 0x93)?;
    // 3. Select CL1 (0x93 0x70 + uid4 + bcc)
    let mut sak = fm175xx_select(bus, 0x93, uid_cl1, bcc1)?;
    let mut uid_cl2 = [0u8; 4];

    // 4. Cascade Level 2 if not Mifare Classic 1K (ATQA != 0x04 0x00)
    if atqa != [0x04, 0x00] {
        let (u2, bcc2) = fm175xx_anticoll(bus, 0x95)?;
        sak = fm175xx_select(bus, 0x95, u2, bcc2)?;
        uid_cl2 = u2;
    }

    Ok(DetectedCard {
        atqa,
        uid_cl1,
        uid_cl2,
        sak,
    })
}

fn fm175xx_anticoll<B: Fm175xxBus>(bus: &mut B, cascade: u8) -> Result<([u8; 4], u8), u8> {
    bus.write_reg(REG_TX_MODE, 0x00)?;
    bus.write_reg(REG_RX_MODE, 0x00)?;
    bus.write_reg(REG_COMMAND, CMD_IDLE)?;
    bus.write_reg(REG_FIFO_LEVEL, 0x80)?;
    bus.write_reg(REG_FIFO_DATA, cascade)?;
    bus.write_reg(REG_FIFO_DATA, 0x20)?;
    bus.write_reg(REG_COMMAND, CMD_TRANSCEIVE)?;
    bus.write_reg(REG_BIT_FRAMING, 0x80)?;
    bus.delay_ms(2);
    if bus.read_reg(REG_FIFO_LEVEL)? != 5 {
        return Err(0x22);
    }
    let u0 = bus.read_reg(REG_FIFO_DATA)?;
    let u1 = bus.read_reg(REG_FIFO_DATA)?;
    let u2 = bus.read_reg(REG_FIFO_DATA)?;
    let u3 = bus.read_reg(REG_FIFO_DATA)?;
    let bcc = bus.read_reg(REG_FIFO_DATA)?;
    if (u0 ^ u1 ^ u2 ^ u3) != bcc {
        return Err(0x23);
    }
    Ok(([u0, u1, u2, u3], bcc))
}

fn fm175xx_select<B: Fm175xxBus>(
    bus: &mut B,
    cascade: u8,
    uid4: [u8; 4],
    bcc: u8,
) -> Result<u8, u8> {
    bus.write_reg(REG_TX_MODE, 0x80)?;
    bus.write_reg(REG_RX_MODE, 0x80)?;
    bus.write_reg(REG_COMMAND, CMD_IDLE)?;
    bus.write_reg(REG_FIFO_LEVEL, 0x80)?;
    bus.write_reg(REG_FIFO_DATA, cascade)?;
    bus.write_reg(REG_FIFO_DATA, 0x70)?;
    for &b in &uid4 {
        bus.write_reg(REG_FIFO_DATA, b)?;
    }
    bus.write_reg(REG_FIFO_DATA, bcc)?;
    bus.write_reg(REG_COMMAND, CMD_TRANSCEIVE)?;
    bus.write_reg(REG_BIT_FRAMING, 0x80)?;
    bus.delay_ms(2);
    if bus.read_reg(REG_FIFO_LEVEL)? != 1 {
        return Err(0x24);
    }
    bus.read_reg(REG_FIFO_DATA)
}

/// Authenticate a Mifare Classic sector with Key A (`0x60`).
pub fn fm175xx_mifare_auth_key_a<B: Fm175xxBus>(
    bus: &mut B,
    block: u8,
    key: &[u8; 6],
    uid4: [u8; 4],
) -> Result<(), u8> {
    bus.write_reg(REG_TX_MODE, 0x80)?;
    bus.write_reg(REG_RX_MODE, 0x80)?;
    bus.write_reg(REG_COMMAND, CMD_IDLE)?;
    bus.write_reg(REG_FIFO_LEVEL, 0x80)?;
    bus.write_reg(REG_FIFO_DATA, 0x60)?;
    bus.write_reg(REG_FIFO_DATA, block)?;
    for &k in key {
        bus.write_reg(REG_FIFO_DATA, k)?;
    }
    for &u in &uid4 {
        bus.write_reg(REG_FIFO_DATA, u)?;
    }
    bus.write_reg(REG_COMMAND, CMD_MF_AUTHENT)?;
    bus.write_reg(REG_BIT_FRAMING, 0x80)?;
    bus.delay_ms(10);
    let st2 = bus.read_reg(REG_STATUS2)?;
    if (st2 & 0x08) == 0 {
        return Err(0x25);
    }
    Ok(())
}

/// Read one 16-byte Mifare Classic block or 4-page NTAG chunk (`0x30`).
pub fn fm175xx_read_block<B: Fm175xxBus>(bus: &mut B, block: u8) -> Result<[u8; 16], u8> {
    if block >= 64 {
        return Err(0x26);
    }
    bus.write_reg(REG_TX_MODE, 0x80)?;
    bus.write_reg(REG_RX_MODE, 0x80)?;
    bus.write_reg(REG_COMMAND, CMD_IDLE)?;
    bus.write_reg(REG_FIFO_LEVEL, 0x80)?;
    bus.write_reg(REG_FIFO_DATA, 0x30)?;
    bus.write_reg(REG_FIFO_DATA, block)?;
    bus.write_reg(REG_COMMAND, CMD_TRANSCEIVE)?;
    bus.write_reg(REG_BIT_FRAMING, 0x80)?;
    bus.delay_ms(10);
    if bus.read_reg(REG_FIFO_LEVEL)? != 16 {
        return Err(0x27);
    }
    let mut out = [0u8; 16];
    for slot in out.iter_mut() {
        *slot = bus.read_reg(REG_FIFO_DATA)?;
    }
    Ok(out)
}

/// Structured tag metadata exposed over `FUNC_READ_META = 0x15` (UID + NDEF / OpenPrintTag / Spoolman).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TagMetadata {
    pub tag_kind: u8,
    pub uid_len: u8,
    pub uid: [u8; 7],
    pub ndef_kind: u8,
    pub payload_len: u8,
    pub payload: [u8; META_PAYLOAD_MAX],
}

impl TagMetadata {
    pub const fn empty() -> Self {
        Self {
            tag_kind: TAG_KIND_NONE,
            uid_len: 0,
            uid: [0u8; 7],
            ndef_kind: NDEF_KIND_NONE,
            payload_len: 0,
            payload: [0u8; META_PAYLOAD_MAX],
        }
    }

    pub fn from_card(card: &DetectedCard, tag_kind: u8) -> Self {
        let mut m = Self::empty();
        m.tag_kind = tag_kind;
        if card.is_mifare_classic_1k() {
            m.uid_len = 4;
            m.uid[0..4].copy_from_slice(&card.uid_cl1);
        } else if card.uid_cl1[0] == 0x88 {
            // ISO14443A 7-byte UID (CT=0x88 in CL1[0], bytes 0..3 in CL1[1..4], bytes 3..7 in CL2[0..4])
            m.uid_len = 7;
            m.uid[0..3].copy_from_slice(&card.uid_cl1[1..4]);
            m.uid[3..7].copy_from_slice(&card.uid_cl2);
        } else {
            m.uid_len = 4;
            m.uid[0..4].copy_from_slice(&card.uid_cl1);
        }
        m
    }
}

fn slice_contains_ascii_ci(hay: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() || needle.len() > hay.len() {
        return false;
    }
    let mut i = 0;
    while i + needle.len() <= hay.len() {
        let mut ok = true;
        let mut j = 0;
        while j < needle.len() {
            if hay[i + j].to_ascii_lowercase() != needle[j].to_ascii_lowercase() {
                ok = false;
                break;
            }
            j += 1;
        }
        if ok {
            return true;
        }
        i += 1;
    }
    false
}

fn copy_capped(dst: &mut [u8; META_PAYLOAD_MAX], prefix: &[u8], body: &[u8]) -> u8 {
    let mut pos = 0usize;
    for &b in prefix {
        if pos >= META_PAYLOAD_MAX {
            break;
        }
        dst[pos] = b;
        pos += 1;
    }
    for &b in body {
        if pos >= META_PAYLOAD_MAX {
            break;
        }
        dst[pos] = b;
        pos += 1;
    }
    pos as u8
}

/// Parse an NFC Forum Type 2 TLV stream (starting at NTAG page 4) and extract the first NDEF
/// record (`Text`, `URI`, `OpenPrintTag` / JSON MIME, or `Spoolman` tag payload).
pub fn parse_type2_ndef(mem: &[u8]) -> Option<(u8, [u8; META_PAYLOAD_MAX], u8)> {
    let mut i = 0usize;
    while i < mem.len() {
        let tag = mem[i];
        i += 1;
        if tag == 0x00 {
            continue;
        }
        if tag == 0xFE {
            break;
        }
        if i >= mem.len() {
            break;
        }
        let tlv_len = if mem[i] == 0xFF {
            if i + 2 >= mem.len() {
                break;
            }
            let l = ((mem[i + 1] as usize) << 8) | (mem[i + 2] as usize);
            i += 3;
            l
        } else {
            let l = mem[i] as usize;
            i += 1;
            l
        };
        if tag != 0x03 {
            i = i.saturating_add(tlv_len);
            continue;
        }
        let end = (i + tlv_len).min(mem.len());
        let msg = &mem[i..end];
        if msg.len() < 3 {
            return None;
        }
        let flags = msg[0];
        let tnf = flags & 0x07;
        let sr = (flags & 0x10) != 0;
        let il = (flags & 0x08) != 0;
        let type_len = msg[1] as usize;
        let mut p = 2usize;
        let pay_len = if sr {
            let l = msg[p] as usize;
            p += 1;
            l
        } else {
            if p + 4 > msg.len() {
                return None;
            }
            let l = u32::from_be_bytes([msg[p], msg[p + 1], msg[p + 2], msg[p + 3]]) as usize;
            p += 4;
            l
        };
        let id_len = if il {
            if p >= msg.len() {
                return None;
            }
            let l = msg[p] as usize;
            p += 1;
            l
        } else {
            0
        };
        if p + type_len + id_len > msg.len() {
            return None;
        }
        let rtype = &msg[p..p + type_len];
        p += type_len + id_len;
        let pay_end = (p + pay_len).min(msg.len());
        let raw_pay = &msg[p..pay_end];
        let mut out = [0u8; META_PAYLOAD_MAX];

        if tnf == 0x01 && rtype == b"T" && !raw_pay.is_empty() {
            let lang_len = (raw_pay[0] & 0x3F) as usize;
            if 1 + lang_len > raw_pay.len() {
                return None;
            }
            let txt = &raw_pay[1 + lang_len..];
            let n = copy_capped(&mut out, b"", txt);
            let kind = if slice_contains_ascii_ci(txt, b"spoolman")
                || (txt.len() >= 6 && txt[..6].eq_ignore_ascii_case(b"spool:"))
            {
                NDEF_KIND_SPOOLMAN
            } else if txt.first() == Some(&b'{') {
                NDEF_KIND_JSON
            } else {
                NDEF_KIND_TEXT
            };
            return Some((kind, out, n));
        }

        if tnf == 0x01 && rtype == b"U" && !raw_pay.is_empty() {
            let prefix: &[u8] = match raw_pay[0] {
                0x01 => b"http://www.",
                0x02 => b"https://www.",
                0x03 => b"http://",
                0x04 => b"https://",
                _ => b"",
            };
            let uri_rest = &raw_pay[1..];
            let n = copy_capped(&mut out, prefix, uri_rest);
            let kind = if slice_contains_ascii_ci(&out[..n as usize], b"spoolman") {
                NDEF_KIND_SPOOLMAN
            } else {
                NDEF_KIND_URI
            };
            return Some((kind, out, n));
        }

        if tnf == 0x02 {
            let n = copy_capped(&mut out, b"", raw_pay);
            let kind = if slice_contains_ascii_ci(rtype, b"spoolman")
                || slice_contains_ascii_ci(raw_pay, b"spoolman")
            {
                NDEF_KIND_SPOOLMAN
            } else if slice_contains_ascii_ci(rtype, b"json")
                || slice_contains_ascii_ci(rtype, b"openprinttag")
                || raw_pay.first() == Some(&b'{')
            {
                NDEF_KIND_JSON
            } else {
                NDEF_KIND_TEXT
            };
            return Some((kind, out, n));
        }
        return None;
    }
    None
}

/// Read and decode a 40-byte Creality spool record + extended [`TagMetadata`] (`0x15`).
pub fn fm175xx_read_spool_with_meta<B: Fm175xxBus>(
    bus: &mut B,
    card: &DetectedCard,
    encrypted: bool,
) -> Result<([u8; SPOOL_RECORD_LEN], TagMetadata), u8> {
    if card.is_mifare_classic_1k() {
        let key = if encrypted {
            derive_creality_key_a(card.uid_cl1)
        } else {
            [0xFF; 6]
        };
        fm175xx_mifare_auth_key_a(bus, 4, &key, card.uid_cl1)?;
        let mut b4 = fm175xx_read_block(bus, 4)?;
        let mut b5 = fm175xx_read_block(bus, 5)?;
        let mut b6 = fm175xx_read_block(bus, 6)?;
        if encrypted {
            b4 = decrypt_creality_block(&b4);
            b5 = decrypt_creality_block(&b5);
            b6 = decrypt_creality_block(&b6);
        }
        let rec = assemble_spool_record(&b4, &b5, &b6);
        let meta = TagMetadata::from_card(
            card,
            if encrypted {
                TAG_KIND_CREALITY_MIFARE
            } else {
                TAG_KIND_PLAIN_MIFARE
            },
        );
        Ok((rec, meta))
    } else {
        let p4 = fm175xx_read_block(bus, 4)?;
        let p8 = fm175xx_read_block(bus, 8)?;
        let mut mem64 = [0u8; 64];
        mem64[0..16].copy_from_slice(&p4);
        mem64[16..32].copy_from_slice(&p8);
        let mut valid_len = 32usize;
        if let Ok(p12) = fm175xx_read_block(bus, 12) {
            mem64[32..48].copy_from_slice(&p12);
            valid_len = 48;
            if let Ok(p16) = fm175xx_read_block(bus, 16) {
                mem64[48..64].copy_from_slice(&p16);
                valid_len = 64;
            }
        }
        let mut raw20 = [0u8; 20];
        raw20[0..16].copy_from_slice(&p4);
        raw20[16..20].copy_from_slice(&p8[0..4]);
        let rec = format_ntag_hex(&raw20);
        let mut meta = TagMetadata::from_card(card, TAG_KIND_NTAG_RAW);
        if let Some((ndef_kind, payload, plen)) = parse_type2_ndef(&mem64[..valid_len]) {
            meta.tag_kind = TAG_KIND_NTAG_NDEF;
            meta.ndef_kind = ndef_kind;
            meta.payload = payload;
            meta.payload_len = plen;
        }
        Ok((rec, meta))
    }
}

/// Read and decode a 40-byte Creality spool record from an activated card.
pub fn fm175xx_read_spool<B: Fm175xxBus>(
    bus: &mut B,
    card: &DetectedCard,
    encrypted: bool,
) -> Result<[u8; SPOOL_RECORD_LEN], u8> {
    fm175xx_read_spool_with_meta(bus, card, encrypted).map(|(rec, _)| rec)
}

/// Complete tap-and-latch RFID scanner state machine matching stock `rfd0` (`0x080064a8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanState {
    Idle,
    ReadTag,
    Present,
}

pub struct RfidScanner {
    pub state: ScanState,
    pub fm175xx_ok: bool,
    pub chip_version: u8,
    pub i2c_errors: u16,
    pub reads_ok: u16,
    pub last_card: Option<DetectedCard>,
    pub last_meta: TagMetadata,
}

impl RfidScanner {
    pub const fn new() -> Self {
        Self {
            state: ScanState::Idle,
            fm175xx_ok: false,
            chip_version: 0,
            i2c_errors: 0,
            reads_ok: 0,
            last_card: None,
            last_meta: TagMetadata::empty(),
        }
    }

    /// Immediate boot-time probe so `0x0F` reports `fm175xx_ok=1` and `chip_version` (`0xA2`)
    /// before the first `100 ms` `step()` sleep finishes.
    pub fn probe_chip<B: Fm175xxBus>(&mut self, bus: &mut B) -> bool {
        match fm175xx_soft_reset(bus) {
            Ok(ver) => {
                self.fm175xx_ok = true;
                self.chip_version = ver;
                true
            }
            Err(_) => {
                self.fm175xx_ok = false;
                self.i2c_errors = self.i2c_errors.wrapping_add(1);
                false
            }
        }
    }

    fn poll_once<B: Fm175xxBus>(&mut self, bus: &mut B) -> Option<DetectedCard> {
        match fm175xx_soft_reset(bus) {
            Ok(ver) => {
                self.fm175xx_ok = true;
                self.chip_version = ver;
            }
            Err(_) => {
                self.fm175xx_ok = false;
                self.i2c_errors = self.i2c_errors.wrapping_add(1);
                return None;
            }
        }
        if fm175xx_init_rf(bus).is_err() || fm175xx_set_antenna(bus, true).is_err() {
            self.i2c_errors = self.i2c_errors.wrapping_add(1);
            return None;
        }
        match fm175xx_detect_card(bus) {
            Ok(card) => Some(card),
            Err(_) => {
                let _ = fm175xx_set_antenna(bus, false);
                None
            }
        }
    }

    /// Run one scan step (call repeatedly from main loop while feeding `FWDGT`).
    /// Returns `Some(record40)` whenever a spool tag is newly read and latched.
    pub fn step<B: Fm175xxBus, F: FnMut()>(
        &mut self,
        bus: &mut B,
        mut feed_wdt: F,
    ) -> Option<[u8; SPOOL_RECORD_LEN]> {
        match self.state {
            ScanState::Idle => {
                if self.poll_once(bus).is_some() {
                    bus.delay_ms(50);
                    feed_wdt();
                    if let Some(card) = self.poll_once(bus) {
                        self.last_card = Some(card);
                        self.state = ScanState::ReadTag;
                    }
                } else {
                    // Drop FM175XX into ~10 uA soft PowerDown across the 100 ms idle poll gap.
                    let _ = fm175xx_power_down(bus);
                    bus.delay_ms(100);
                }
                None
            }
            ScanState::ReadTag => {
                let mut result: Option<([u8; SPOOL_RECORD_LEN], TagMetadata)> = None;
                for attempt in 0..2 {
                    if attempt > 0 {
                        bus.delay_ms(20);
                        feed_wdt();
                    }
                    if let Some(card) = self.poll_once(bus) {
                        if let Ok(pair) = fm175xx_read_spool_with_meta(bus, &card, true) {
                            result = Some(pair);
                            break;
                        }
                        if card.is_mifare_classic_1k() {
                            if let Some(card2) = self.poll_once(bus) {
                                if let Ok(pair) = fm175xx_read_spool_with_meta(bus, &card2, false) {
                                    result = Some(pair);
                                    break;
                                }
                            }
                        }
                    }
                }
                let _ = fm175xx_power_down(bus);
                if let Some((rec, meta)) = result {
                    self.reads_ok = self.reads_ok.wrapping_add(1);
                    self.last_meta = meta;
                    self.state = ScanState::Present;
                    Some(rec)
                } else {
                    self.state = ScanState::Idle;
                    None
                }
            }
            ScanState::Present => {
                if self.poll_once(bus).is_some() {
                    let _ = fm175xx_power_down(bus);
                    bus.delay_ms(100);
                } else {
                    let _ = fm175xx_power_down(bus);
                    bus.delay_ms(100);
                    feed_wdt();
                    if self.poll_once(bus).is_none() {
                        let _ = fm175xx_power_down(bus);
                        for _ in 0..20 {
                            bus.delay_ms(100);
                            feed_wdt();
                        }
                        self.state = ScanState::Idle;
                    } else {
                        let _ = fm175xx_power_down(bus);
                    }
                }
                None
            }
        }
    }
}

/// Bounded streaming RS-485 `0xF7` frame parser for `0x11` + `0xFF`.
#[derive(Clone)]
pub struct RfidFrameParser {
    buf: [u8; MAX_FRAME_BYTES],
    len: usize,
    expected_total: usize,
    discarding: bool,
    peer_crc: u8,
    saw_valid_bus_frame: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseResult<'a> {
    Incomplete,
    Valid(&'a [u8]),
    /// Unicast `0x11` frame with bad CRC (stock replies `status = 0x02` with echoed `func`).
    BadCrcUnicast { func: u8 },
}

impl RfidFrameParser {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_FRAME_BYTES],
            len: 0,
            expected_total: 0,
            discarding: false,
            peer_crc: 0,
            saw_valid_bus_frame: false,
        }
    }

    #[inline]
    pub fn take_saw_valid_bus_frame(&mut self) -> bool {
        let v = self.saw_valid_bus_frame;
        self.saw_valid_bus_frame = false;
        v
    }

    #[inline]
    pub fn reset(&mut self) {
        self.len = 0;
        self.expected_total = 0;
        self.discarding = false;
        self.peer_crc = 0;
    }

    pub fn push_byte(&mut self, b: u8) -> ParseResult<'_> {
        if self.discarding {
            if self.len == 2 && self.expected_total == 0 {
                let wl = b as usize;
                if wl >= 3 {
                    self.expected_total = wl + 3;
                    self.peer_crc = crc8_smbus_step(0, b);
                    self.len = 3;
                } else {
                    self.reset();
                }
            } else if self.expected_total > 0 {
                self.len += 1;
                if self.len >= self.expected_total {
                    if self.peer_crc == b {
                        self.saw_valid_bus_frame = true;
                    }
                    self.reset();
                } else {
                    self.peer_crc = crc8_smbus_step(self.peer_crc, b);
                }
            }
            return ParseResult::Incomplete;
        }

        match self.len {
            0 => {
                if b == FRAME_HEAD {
                    self.buf[0] = b;
                    self.len = 1;
                }
                ParseResult::Incomplete
            }
            1 => {
                self.buf[1] = b;
                self.len = 2;
                if b != ADDR_SIDE_RFID && b != ADDR_BROADCAST {
                    self.discarding = true;
                    self.expected_total = 0;
                    self.peer_crc = 0;
                }
                ParseResult::Incomplete
            }
            2 => {
                let wl = b as usize;
                let total = wl + 3;
                if wl < 3 || total > MAX_FRAME_BYTES {
                    self.reset();
                    return ParseResult::Incomplete;
                }
                self.buf[2] = b;
                self.len = 3;
                self.expected_total = total;
                ParseResult::Incomplete
            }
            idx => {
                if idx < MAX_FRAME_BYTES {
                    self.buf[idx] = b;
                    self.len = idx + 1;
                } else {
                    self.reset();
                    return ParseResult::Incomplete;
                }
                if self.len == self.expected_total {
                    let total = self.expected_total;
                    let crc_calc = crc8_smbus(&self.buf[2..total - 1]);
                    let crc_rx = self.buf[total - 1];
                    let addr = self.buf[1];
                    let func = self.buf[4];
                    self.len = 0;
                    self.expected_total = 0;
                    if crc_calc == crc_rx {
                        self.saw_valid_bus_frame = true;
                        return ParseResult::Valid(&self.buf[..total]);
                    } else if addr == ADDR_SIDE_RFID {
                        return ParseResult::BadCrcUnicast { func };
                    }
                }
                ParseResult::Incomplete
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RfidAction {
    None,
    Reply { len: usize, clear_notify_pin: bool },
    SetBaud { reply_len: usize, baud_code: u8 },
    EnterBootloader,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RfidDiagSnapshot {
    pub fm175xx_ok: bool,
    pub chip_version: u8,
    pub pa6_high: bool,
    pub reads_ok: u16,
    pub i2c_errors: u16,
}

pub struct RfidProtocol {
    card_valid: bool,
    record: [u8; SPOOL_RECORD_LEN],
    meta: TagMetadata,
    tx_buf: [u8; MAX_FRAME_BYTES],
}

impl RfidProtocol {
    pub const fn new() -> Self {
        Self {
            card_valid: false,
            record: [0u8; SPOOL_RECORD_LEN],
            meta: TagMetadata::empty(),
            tx_buf: [0u8; MAX_FRAME_BYTES],
        }
    }

    #[inline]
    pub fn latch_record(&mut self, record: [u8; SPOOL_RECORD_LEN]) {
        self.record = record;
        self.card_valid = true;
    }

    #[inline]
    pub fn latch_tag(&mut self, record: [u8; SPOOL_RECORD_LEN], meta: TagMetadata) {
        self.record = record;
        self.meta = meta;
        self.card_valid = true;
    }

    #[inline]
    pub fn card_valid(&self) -> bool {
        self.card_valid
    }

    #[inline]
    pub fn tx_slice(&self, len: usize) -> &[u8] {
        let n = if len <= MAX_FRAME_BYTES {
            len
        } else {
            MAX_FRAME_BYTES
        };
        &self.tx_buf[..n]
    }

    pub fn build_reply(&mut self, status: u8, func: u8, data: &[u8]) -> usize {
        let max_d = MAX_FRAME_BYTES - 6;
        let dlen = if data.len() > max_d { max_d } else { data.len() };
        self.tx_buf[0] = FRAME_HEAD;
        self.tx_buf[1] = ADDR_SIDE_RFID;
        self.tx_buf[2] = (dlen + 3) as u8;
        self.tx_buf[3] = status;
        self.tx_buf[4] = func;
        let mut i = 0;
        while i < dlen {
            self.tx_buf[5 + i] = data[i];
            i += 1;
        }
        let cidx = 5 + dlen;
        self.tx_buf[cidx] = crc8_smbus(&self.tx_buf[2..cidx]);
        cidx + 1
    }

    pub fn build_crc_error_reply(&mut self, func: u8) -> usize {
        self.build_reply(STATUS_CRC_ERR, func, &[])
    }

    pub fn handle_frame(&mut self, frame: &[u8], diag: RfidDiagSnapshot) -> RfidAction {
        if frame.len() < 6 || frame[0] != FRAME_HEAD || frame[3] != STATUS_OK {
            return RfidAction::None;
        }
        let addr = frame[1];
        let func = frame[4];
        let data = &frame[5..frame.len() - 1];

        if addr == ADDR_BROADCAST {
            if func == FUNC_ENTER_BOOT && !data.is_empty() && data[0] == 0x00 {
                return RfidAction::EnterBootloader;
            }
            if func == FUNC_SET_BAUD
                && data.len() == 3
                && data[0] <= BAUD_CODE_1250000
                && data[1] == SET_BAUD_MAGIC_0
                && data[2] == SET_BAUD_MAGIC_1
            {
                return RfidAction::SetBaud {
                    reply_len: 0,
                    baud_code: data[0],
                };
            }
            return RfidAction::None;
        }
        if addr != ADDR_SIDE_RFID {
            return RfidAction::None;
        }

        match func {
            FUNC_READ_TAG => {
                let len = if self.card_valid {
                    let rec = self.record;
                    self.build_reply(STATUS_OK, FUNC_READ_TAG, &rec)
                } else {
                    self.build_reply(STATUS_OK, FUNC_READ_TAG, b"unknown")
                };
                RfidAction::Reply {
                    len,
                    clear_notify_pin: true,
                }
            }
            FUNC_READ_VERSION => {
                // Exact 27 B reply: "010\0k2r0_010_003\0..." preserves 100% stock C-string
                // compatibility ("010") while identifying open-source firmware in trailing bytes.
                let mut ver = [0u8; VERSION_REPLY_LEN];
                ver[0] = b'0';
                ver[1] = b'1';
                ver[2] = b'0';
                ver[3] = 0x00;
                ver[4..16].copy_from_slice(&FW_TAG);
                let len = self.build_reply(STATUS_OK, FUNC_READ_VERSION, &ver);
                RfidAction::Reply {
                    len,
                    clear_notify_pin: false,
                }
            }
            FUNC_READ_META => {
                let len = if self.card_valid && self.meta.tag_kind != TAG_KIND_NONE {
                    let plen = (self.meta.payload_len as usize).min(META_PAYLOAD_MAX);
                    let mut out = [0u8; 11 + META_PAYLOAD_MAX];
                    out[0] = self.meta.tag_kind;
                    out[1] = self.meta.uid_len;
                    out[2..9].copy_from_slice(&self.meta.uid);
                    out[9] = self.meta.ndef_kind;
                    out[10] = plen as u8;
                    out[11..11 + plen].copy_from_slice(&self.meta.payload[..plen]);
                    self.build_reply(STATUS_OK, FUNC_READ_META, &out[..11 + plen])
                } else {
                    self.build_reply(STATUS_OK, FUNC_READ_META, &[TAG_KIND_NONE])
                };
                RfidAction::Reply {
                    len,
                    clear_notify_pin: false,
                }
            }
            FUNC_ENTER_BOOT => {
                if !data.is_empty() && data[0] == 0x00 {
                    RfidAction::EnterBootloader
                } else {
                    RfidAction::None
                }
            }
            FUNC_SET_BAUD => {
                if data.len() == 3
                    && data[0] <= BAUD_CODE_1250000
                    && data[1] == SET_BAUD_MAGIC_0
                    && data[2] == SET_BAUD_MAGIC_1
                {
                    let code = data[0];
                    let reply_len = self.build_reply(STATUS_OK, FUNC_SET_BAUD, &[code]);
                    RfidAction::SetBaud {
                        reply_len,
                        baud_code: code,
                    }
                } else {
                    RfidAction::None
                }
            }
            FUNC_READ_DIAG => {
                let mut payload = [0u8; 18];
                payload[0..12].copy_from_slice(&FW_TAG);
                payload[12] = if diag.fm175xx_ok { 1 } else { 0 };
                payload[13] = diag.chip_version;
                payload[14] = if self.card_valid { 1 } else { 0 };
                payload[15] = if diag.pa6_high { 1 } else { 0 };
                payload[16] = (diag.reads_ok & 0xFF) as u8;
                payload[17] = (diag.i2c_errors & 0xFF) as u8;
                let len = self.build_reply(STATUS_OK, FUNC_READ_DIAG, &payload);
                RfidAction::Reply {
                    len,
                    clear_notify_pin: false,
                }
            }
            _ => RfidAction::None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockFm175xx {
        regs: [u8; 64],
        fifo: [u8; 64],
        fifo_rd: usize,
        fifo_wr: usize,
        card_present: bool,
        uid: [u8; 4],
        key_a: [u8; 6],
        blocks: [[u8; 16]; 3],
        authed: bool,
    }

    impl MockFm175xx {
        fn with_creality_spool(uid: [u8; 4], spool40: &[u8; 40]) -> Self {
            let mut b4 = [0u8; 16];
            let mut b5 = [0u8; 16];
            let mut b6 = [0u8; 16];
            b4.copy_from_slice(&spool40[0..16]);
            b5.copy_from_slice(&spool40[16..32]);
            b6[0..8].copy_from_slice(&spool40[32..40]);
            let mut regs = [0u8; 64];
            regs[REG_VERSION as usize] = 0x88;
            Self {
                regs,
                fifo: [0u8; 64],
                fifo_rd: 0,
                fifo_wr: 0,
                card_present: true,
                uid,
                key_a: derive_creality_key_a(uid),
                blocks: [
                    encrypt_creality_block(&b4),
                    encrypt_creality_block(&b5),
                    encrypt_creality_block(&b6),
                ],
                authed: false,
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
    }

    impl Fm175xxBus for MockFm175xx {
        fn read_reg(&mut self, reg: u8) -> Result<u8, u8> {
            let r = (reg & 0x3F) as usize;
            if r == REG_FIFO_LEVEL as usize {
                Ok((self.fifo_wr - self.fifo_rd) as u8)
            } else if r == REG_FIFO_DATA as usize {
                if self.fifo_rd < self.fifo_wr {
                    let v = self.fifo[self.fifo_rd];
                    self.fifo_rd += 1;
                    Ok(v)
                } else {
                    Ok(0)
                }
            } else {
                Ok(self.regs[r])
            }
        }

        fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), u8> {
            let r = (reg & 0x3F) as usize;
            if r == REG_COMMAND as usize && val == CMD_SOFT_RESET {
                self.regs[r] = 0x20;
                self.regs[REG_STATUS2 as usize] = 0;
                self.authed = false;
                self.fifo_rd = 0;
                self.fifo_wr = 0;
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
            Ok(())
        }

        fn delay_ms(&mut self, _ms: u32) {}
    }

    #[test]
    fn full_creality_spool_tap_latch_and_rs485_read() {
        let spool = *b"C15240276A21010010FFFFFF0330123456000000";
        let mut bus = MockFm175xx::with_creality_spool([0xDE, 0xAD, 0xBE, 0xEF], &spool);
        let mut scanner = RfidScanner::new();
        let mut proto = RfidProtocol::new();

        // Step 1: Idle -> detects + debounces -> ReadTag
        assert!(scanner.step(&mut bus, || {}).is_none());
        assert_eq!(scanner.state, ScanState::ReadTag);
        assert!(scanner.fm175xx_ok);
        assert_eq!(scanner.chip_version, 0x88);

        // Step 2: ReadTag -> auth + read blocks 4..6 + AES decrypt -> returns exact 40B spool
        let rec = scanner.step(&mut bus, || {}).expect("expected decoded spool");
        assert_eq!(&rec, &spool);
        assert_eq!(scanner.state, ScanState::Present);
        proto.latch_record(rec);

        // Remove card -> scanner cools down to Idle, but latched record persists!
        bus.card_present = false;
        assert!(scanner.step(&mut bus, || {}).is_none());
        assert_eq!(scanner.state, ScanState::Idle);
        assert!(proto.card_valid());

        // Host reads 0x02 -> gets 40-byte spool and clears PA6 notify pin!
        let req02 = [0xF7, 0x11, 0x03, 0x00, 0x02, crc8_smbus(&[0x03, 0x00, 0x02])];
        let act = proto.handle_frame(&req02, RfidDiagSnapshot::default());
        assert_eq!(
            act,
            RfidAction::Reply {
                len: 46,
                clear_notify_pin: true,
            }
        );
        assert_eq!(&proto.tx_slice(46)[5..45], &spool);
    }

    #[test]
    fn crc8_matches_live_0x11_captures() {
        // Live captured 0x11 version query: f7 11 03 00 14 d1
        assert_eq!(crc8_smbus(&[0x03, 0x00, 0x14]), 0xD1);
        // Live captured 0x11 tag query: f7 11 03 00 02 b3
        assert_eq!(crc8_smbus(&[0x03, 0x00, 0x02]), 0xB3);
        // Live captured 0x11 "unknown" reply: f7 11 0a 00 02 75 6e 6b 6e 6f 77 6e 12
        assert_eq!(crc8_smbus(&[0x0A, 0x00, 0x02, b'u', b'n', b'k', b'n', b'o', b'w', b'n']), 0x12);
    }

    #[test]
    fn parser_reports_bad_crc_for_unicast_0x11_and_ignores_peer_traffic() {
        let mut p = RfidFrameParser::new();
        // Valid peer 0x81 traffic ignored, but refreshes valid-bus-frame flag for baud deadman
        let peer_crc = crc8_smbus(&[0x04, 0x00, 0x11, 0x01]);
        for &b in &[0xF7, 0x81, 0x04, 0x00, 0x11, 0x01, peer_crc] {
            assert_eq!(p.push_byte(b), ParseResult::Incomplete);
        }
        assert!(p.take_saw_valid_bus_frame());
        // Unicast 0x11 with bad CRC returns BadCrcUnicast
        let mut res = ParseResult::Incomplete;
        for &b in &[0xF7, 0x11, 0x03, 0x00, 0x02, 0x00] {
            res = p.push_byte(b);
        }
        assert_eq!(res, ParseResult::BadCrcUnicast { func: 0x02 });
        assert!(!p.take_saw_valid_bus_frame());
    }

    #[test]
    fn set_baud_and_immediate_boot_probe_work() {
        let spool = *b"C15240276A21010010FFFFFF0330123456000000";
        let mut bus = MockFm175xx::with_creality_spool([0x11, 0x22, 0x33, 0x44], &spool);
        let mut scanner = RfidScanner::new();
        assert!(scanner.probe_chip(&mut bus));
        assert!(scanner.fm175xx_ok);
        assert_eq!(scanner.chip_version, 0x88);

        let mut proto = RfidProtocol::new();
        let crc_bc = crc8_smbus(&[0x06, 0x00, FUNC_SET_BAUD, BAUD_CODE_625000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1]);
        let bc = [0xF7, ADDR_BROADCAST, 0x06, 0x00, FUNC_SET_BAUD, BAUD_CODE_625000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1, crc_bc];
        assert_eq!(
            proto.handle_frame(&bc, RfidDiagSnapshot::default()),
            RfidAction::SetBaud {
                reply_len: 0,
                baud_code: BAUD_CODE_625000
            }
        );

        let crc_uni = crc8_smbus(&[0x06, 0x00, FUNC_SET_BAUD, BAUD_CODE_1250000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1]);
        let uni = [0xF7, ADDR_SIDE_RFID, 0x06, 0x00, FUNC_SET_BAUD, BAUD_CODE_1250000, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1, crc_uni];
        assert_eq!(
            proto.handle_frame(&uni, RfidDiagSnapshot::default()),
            RfidAction::SetBaud {
                reply_len: 7,
                baud_code: BAUD_CODE_1250000
            }
        );
    }

    #[test]
    fn ndef_type2_parser_decodes_spoolman_uri_openprinttag_json_and_text_and_meta_opcode() {
        // 1. NTAG215 Type 2 TLV with Well-Known URI `web+spoolman:s-42` (prefix 0x00)
        let uri_body = b"web+spoolman:s-42";
        let mut tlv = [0u8; 64];
        tlv[0] = 0x03; // NDEF Message TLV
        tlv[1] = (4 + 1 + uri_body.len()) as u8;
        tlv[2] = 0xD1; // MB|ME|SR|TNF=1 (Well-Known)
        tlv[3] = 1;    // type_len = 1 ('U')
        tlv[4] = (1 + uri_body.len()) as u8;
        tlv[5] = b'U';
        tlv[6] = 0x00; // no URI prefix compression
        tlv[7..7 + uri_body.len()].copy_from_slice(uri_body);
        tlv[7 + uri_body.len()] = 0xFE; // Terminator TLV
        let (kind, buf, n) = parse_type2_ndef(&tlv).expect("parse Spoolman URI");
        assert_eq!(kind, NDEF_KIND_SPOOLMAN);
        assert_eq!(&buf[..n as usize], b"web+spoolman:s-42");

        // 2. OpenPrintTag / MIME JSON record (`TNF=2`, `application/vnd.openprinttag`)
        let mime = b"application/vnd.openprinttag";
        let json_pay = br#"{"mat":"PLA","c":"FF00AA"}"#;
        let mut tlv2 = [0u8; 80];
        let rec_len = 3 + mime.len() + json_pay.len();
        tlv2[0] = 0x03;
        tlv2[1] = rec_len as u8;
        tlv2[2] = 0xD2; // MB|ME|SR|TNF=2 (MIME)
        tlv2[3] = mime.len() as u8;
        tlv2[4] = json_pay.len() as u8;
        tlv2[5..5 + mime.len()].copy_from_slice(mime);
        tlv2[5 + mime.len()..5 + mime.len() + json_pay.len()].copy_from_slice(json_pay);
        tlv2[5 + mime.len() + json_pay.len()] = 0xFE;
        let (k2, b2, n2) = parse_type2_ndef(&tlv2).expect("parse OpenPrintTag JSON");
        assert_eq!(k2, NDEF_KIND_JSON);
        assert_eq!(&b2[..n2 as usize], json_pay);

        // 3. Well-Known Text record (`en` + `spool:108`)
        let txt = b"spool:108";
        let mut tlv3 = [0u8; 32];
        tlv3[0] = 0x03;
        tlv3[1] = (4 + 3 + txt.len()) as u8;
        tlv3[2] = 0xD1;
        tlv3[3] = 1;
        tlv3[4] = (3 + txt.len()) as u8;
        tlv3[5] = b'T';
        tlv3[6] = 2; // lang len = 2
        tlv3[7] = b'e';
        tlv3[8] = b'n';
        tlv3[9..9 + txt.len()].copy_from_slice(txt);
        tlv3[9 + txt.len()] = 0xFE;
        let (k3, b3, n3) = parse_type2_ndef(&tlv3).expect("parse Spoolman text");
        assert_eq!(k3, NDEF_KIND_SPOOLMAN);
        assert_eq!(&b3[..n3 as usize], b"spool:108");

        // 4. Verify FUNC_READ_META (0x15) returns [0] when absent and full metadata when latched
        let mut proto = RfidProtocol::new();
        let crc_m = crc8_smbus(&[0x03, 0x00, FUNC_READ_META]);
        let req = [0xF7, ADDR_SIDE_RFID, 0x03, 0x00, FUNC_READ_META, crc_m];
        assert_eq!(
            proto.handle_frame(&req, RfidDiagSnapshot::default()),
            RfidAction::Reply {
                len: 7,
                clear_notify_pin: false
            }
        );
        assert_eq!(proto.tx_slice(7)[5], TAG_KIND_NONE);

        let mut meta = TagMetadata::empty();
        meta.tag_kind = TAG_KIND_NTAG_NDEF;
        meta.uid_len = 7;
        meta.uid = [0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        meta.ndef_kind = kind;
        meta.payload = buf;
        meta.payload_len = n;
        proto.latch_tag([b'A'; 40], meta);
        let RfidAction::Reply {
            len,
            clear_notify_pin,
        } = proto.handle_frame(&req, RfidDiagSnapshot::default())
        else {
            panic!("expected metadata reply");
        };
        assert!(!clear_notify_pin);
        let rep = proto.tx_slice(len);
        assert_eq!(rep[5], TAG_KIND_NTAG_NDEF);
        assert_eq!(rep[6], 7);
        assert_eq!(&rep[7..14], &[0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
        assert_eq!(rep[14], NDEF_KIND_SPOOLMAN);
        assert_eq!(rep[15], n);
        assert_eq!(&rep[16..16 + n as usize], b"web+spoolman:s-42");
    }
}
