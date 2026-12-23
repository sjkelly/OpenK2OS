//! Zero-dependency `#![no_std]` core logic for Creality K2 Plus (`F008`) `CH32V003`
//! automatic strain-gauge belt tensioners (`0x21` X / `0x22` Y, `bet0_023_C03`).
//!
//! Wire-compatible with both stock Klipper (`belt_mdl.py`) and `k2klippy`'s
//! `K2BeltTensionDriver`, while eliminating stock `bet0_000_001`'s unbounded 32-byte
//! `rx_isr_buf` overflow hazard and adding safe `0x0B 0x00` bootloader re-entry.

#![no_std]
#![deny(warnings)]

pub const FRAME_HEAD: u8 = 0xF7;
pub const ADDR_BELT_X: u8 = 0x21;
pub const ADDR_BELT_Y: u8 = 0x22;
pub const ADDR_BROADCAST: u8 = 0xFF;

pub const FUNC_VERSION: u8 = 0x00;
pub const FUNC_READ_FLASH: u8 = 0x02;
pub const FUNC_WRITE_FLASH: u8 = 0x04;
pub const FUNC_READ_ADC: u8 = 0x06;
pub const FUNC_MOVE: u8 = 0x08;
pub const FUNC_ENTER_BOOT: u8 = 0x0B;
pub const FUNC_READ_TAG: u8 = 0x0F;

pub const STATUS_OK: u8 = 0x00;

/// Calibration page in the top 1 KiB of the CH32V003's 16 KiB Flash.
pub const CAL_FLASH_ADDR: u32 = 0x0800_3C00;
/// Maximum calibration write length (single CH32V003 64-byte fast-erase page).
pub const CAL_MAX_BYTES: usize = 64;
/// Maximum host move distance accepted by stock `bet0` (`1..=0xFFFD`).
pub const MAX_MOVE_STEPS: u32 = 0xFFFD;

/// Hardware version `[0x01, 0x02]` matching stock `0102`.
pub const HW_VERSION: [u8; 2] = [0x01, 0x02];
/// Open-source software version `[0x4B, 0x01]` (`4b01`, distinguishable from stock `0304`).
pub const SW_VERSION: [u8; 2] = [0x4B, 0x01];
/// Fixed 12-byte firmware tag stamped at `+0x200` and returned on `func 0x0F`.
pub const FW_TAG: [u8; 12] = *b"k2b0_023_001";

/// Maximum RS-485 frame size (`F7 addr len status func [count + 64B] crc` = `71 B`, rounded to `80 B`).
pub const MAX_FRAME_BYTES: usize = 80;

/// Non-reflected CRC-8/SMBUS (`poly = 0x07`, `init = 0x00`) over `[len, status, func, data...]`.
pub fn crc8_smbus(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    let mut i = 0;
    while i < data.len() {
        crc ^= data[i];
        let mut bit = 0;
        while bit < 8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// Convert host step units (`1..=0xFFFD`) into `TIM2` 50 µs half-cycle edge toggles:
/// `edges = floor((steps << 16) / 500)`, matching stock `bet0` (`0x2b80..0x2b8c`) bit-for-bit.
///
/// Implemented via compact 32-bit shift-subtract division so `RV32EC` builds require zero
/// `compiler_builtins` `__udivsi3` linkage overhead.
#[inline]
pub fn steps_to_edges(steps: u32) -> u32 {
    if steps == 0 || steps > MAX_MOVE_STEPS {
        return 0;
    }
    div_u32_by_500(steps << 16)
}

/// Exact unsigned `n / 500` without hardware `M` division.
#[inline]
pub fn div_u32_by_500(n: u32) -> u32 {
    let mut q: u32 = 0;
    let mut r: u32 = 0;
    let mut i: u32 = 32;
    while i > 0 {
        i -= 1;
        r = (r << 1) | ((n >> i) & 1);
        if r >= 500 {
            r -= 500;
            q |= 1u32 << i;
        }
    }
    q
}

/// Decode a raw 27-clock Chipsea `CS1237` shift register sample into a sign-extended
/// 32-bit signed integer (`raw27 >> 3` with bit 23 sign-extended).
#[inline]
pub const fn cs1237_decode_27bit(raw27: u32) -> i32 {
    let raw24 = (raw27 >> 3) & 0x00FF_FFFF;
    if (raw24 & 0x0080_0000) != 0 {
        (raw24 | 0xFF00_0000) as i32
    } else {
        raw24 as i32
    }
}

/// Flash calibration page abstraction (`0x0800_3C00`, 64-byte fast-erase page).
pub trait BeltFlashStorage {
    /// Read `dst.len()` (`<= 64`) raw bytes from `0x0800_3C00`.
    fn read_cal(&self, dst: &mut [u8]);
    /// Erase the 64-byte page at `0x0800_3C00` and program `src` (`<= 64` bytes).
    fn write_cal(&mut self, src: &[u8]) -> bool;
}

/// Bounded streaming RS-485 `0xF7` frame parser immune to arbitrary >32-byte bus traffic.
///
/// Unlike stock `bet0` (which blindly wrote every bus byte into an unchecked 32-byte SRAM
/// buffer and corrupted `fac_ms` on motor/RFID bursts), this parser ignores any frame whose
/// address is neither `my_addr` nor `0xFF`, caps frame storage at `MAX_FRAME_BYTES`, and
/// auto-resyncs cleanly on inter-frame idle gaps.
#[derive(Clone)]
pub struct BeltFrameParser {
    my_addr: u8,
    buf: [u8; MAX_FRAME_BYTES],
    len: usize,
    expected_total: usize,
    discarding: bool,
}

impl BeltFrameParser {
    pub const fn new(my_addr: u8) -> Self {
        Self {
            my_addr,
            buf: [0u8; MAX_FRAME_BYTES],
            len: 0,
            expected_total: 0,
            discarding: false,
        }
    }

    #[inline]
    pub fn set_addr(&mut self, my_addr: u8) {
        self.my_addr = my_addr;
        self.reset();
    }

    #[inline]
    pub fn addr(&self) -> u8 {
        self.my_addr
    }

    /// Reset parser state (called after >4 ms UART idle gap or frame completion).
    #[inline]
    pub fn reset(&mut self) {
        self.len = 0;
        self.expected_total = 0;
        self.discarding = false;
    }

    /// Feed one received UART byte. Returns `Some(frame_slice)` when a valid CRC-checked
    /// frame addressed to `my_addr` or `0xFF` completes.
    pub fn push_byte(&mut self, b: u8) -> Option<&[u8]> {
        if self.discarding {
            // While discarding a peer's frame, keep counting bytes until its declared end
            // (or wait for idle-gap reset if the peer's length was unknown/invalid).
            if self.expected_total > 0 {
                self.len += 1;
                if self.len >= self.expected_total {
                    self.reset();
                }
            }
            return None;
        }

        match self.len {
            0 => {
                if b == FRAME_HEAD {
                    self.buf[0] = b;
                    self.len = 1;
                }
                None
            }
            1 => {
                self.buf[1] = b;
                self.len = 2;
                if b != self.my_addr && b != ADDR_BROADCAST {
                    // Not for us: track length byte next so we cleanly skip the peer's frame
                    // even if another frame follows immediately with zero idle gap!
                    self.discarding = true;
                    self.expected_total = 0;
                }
                None
            }
            2 => {
                let wire_len = b as usize;
                let total = wire_len + 3; // [F7, addr, len, ...wire_len bytes]
                if wire_len < 3 || total > MAX_FRAME_BYTES {
                    self.reset();
                    return None;
                }
                self.buf[2] = b;
                self.len = 3;
                self.expected_total = total;
                None
            }
            idx => {
                if idx < MAX_FRAME_BYTES {
                    self.buf[idx] = b;
                    self.len = idx + 1;
                } else {
                    self.reset();
                    return None;
                }
                if self.len == self.expected_total {
                    let total = self.expected_total;
                    let crc_calc = crc8_smbus(&self.buf[2..total - 1]);
                    let crc_rx = self.buf[total - 1];
                    self.len = 0;
                    self.expected_total = 0;
                    if crc_calc == crc_rx {
                        return Some(&self.buf[..total]);
                    }
                }
                None
            }
        }
    }

    /// Feed a byte while also supporting skipping a peer frame cleanly if we know its length.
    /// Called by `push_byte_with_peer_skip` when bus traffic has zero idle gaps between frames.
    pub fn push_byte_stream(&mut self, b: u8) -> Option<&[u8]> {
        if self.discarding && self.len == 2 && self.expected_total == 0 {
            let wire_len = b as usize;
            if wire_len >= 3 {
                self.expected_total = wire_len + 3;
                self.len = 3;
            } else {
                self.reset();
            }
            return None;
        }
        self.push_byte(b)
    }
}

/// Action returned by [`BeltProtocol::handle_frame`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeltAction {
    None,
    /// Transmit `tx_buf[..len]`.
    Reply { len: usize },
    /// Transmit `tx_buf[..len]` and then start stepper motion (`edges > 0`).
    ReplyAndMove {
        len: usize,
        tighten: bool,
        edges: u32,
    },
    /// Reboot cleanly into factory `0xFC` RS-485 bootloader (no reply).
    EnterBootloader,
}

/// Core protocol & command handler for a K2 Plus belt tensioner node (`0x21` or `0x22`).
pub struct BeltProtocol {
    my_addr: u8,
    current_adc: i32,
    tx_buf: [u8; MAX_FRAME_BYTES],
}

impl BeltProtocol {
    pub const fn new(my_addr: u8) -> Self {
        Self {
            my_addr,
            current_adc: 0,
            tx_buf: [0u8; MAX_FRAME_BYTES],
        }
    }

    #[inline]
    pub fn set_addr(&mut self, my_addr: u8) {
        self.my_addr = my_addr;
    }

    #[inline]
    pub fn addr(&self) -> u8 {
        self.my_addr
    }

    #[inline]
    pub fn set_current_adc(&mut self, adc: i32) {
        self.current_adc = adc;
    }

    #[inline]
    pub fn current_adc(&self) -> i32 {
        self.current_adc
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

    fn build_reply(&mut self, func: u8, data: &[u8]) -> usize {
        let dlen = if data.len() > CAL_MAX_BYTES + 1 {
            CAL_MAX_BYTES + 1
        } else {
            data.len()
        };
        let wire_len = (dlen + 3) as u8;
        self.tx_buf[0] = FRAME_HEAD;
        self.tx_buf[1] = self.my_addr;
        self.tx_buf[2] = wire_len;
        self.tx_buf[3] = STATUS_OK;
        self.tx_buf[4] = func;
        let mut i = 0;
        while i < dlen {
            self.tx_buf[5 + i] = data[i];
            i += 1;
        }
        let crc_idx = 5 + dlen;
        self.tx_buf[crc_idx] = crc8_smbus(&self.tx_buf[2..crc_idx]);
        crc_idx + 1
    }

    /// Process a validated complete `0xF7` frame (`[F7, addr, len, status, func, data..., crc]`).
    pub fn handle_frame<F: BeltFlashStorage>(
        &mut self,
        frame: &[u8],
        flash: &mut F,
        stepper_busy: bool,
    ) -> BeltAction {
        if frame.len() < 6 || frame[0] != FRAME_HEAD {
            return BeltAction::None;
        }
        let addr = frame[1];
        let func = frame[4];
        let data = &frame[5..frame.len() - 1];

        // Broadcast `0xFF` is ONLY honored for `0x0B 0x00` bootloader entry.
        if addr == ADDR_BROADCAST {
            if func == FUNC_ENTER_BOOT && !data.is_empty() && data[0] == 0x00 && !stepper_busy {
                return BeltAction::EnterBootloader;
            }
            return BeltAction::None;
        }

        if addr != self.my_addr {
            return BeltAction::None;
        }

        match func {
            FUNC_VERSION => {
                let payload = [HW_VERSION[0], HW_VERSION[1], SW_VERSION[0], SW_VERSION[1]];
                let len = self.build_reply(FUNC_VERSION, &payload);
                BeltAction::Reply { len }
            }
            FUNC_READ_FLASH => {
                let req_words = if data.is_empty() { 3usize } else { data[0] as usize };
                let words = if req_words > 16 { 16 } else { req_words };
                let byte_len = words * 4;
                let mut reply = [0u8; CAL_MAX_BYTES + 1];
                reply[0] = words as u8;
                if byte_len > 0 {
                    flash.read_cal(&mut reply[1..1 + byte_len]);
                }
                let len = self.build_reply(FUNC_READ_FLASH, &reply[..1 + byte_len]);
                BeltAction::Reply { len }
            }
            FUNC_WRITE_FLASH => {
                if data.is_empty() {
                    return BeltAction::None;
                }
                let req_words = data[0] as usize;
                let byte_len = req_words * 4;
                if req_words == 0 || byte_len > CAL_MAX_BYTES || data.len() < 1 + byte_len {
                    return BeltAction::None;
                }
                let _ = flash.write_cal(&data[1..1 + byte_len]);
                let mut reply = [0u8; CAL_MAX_BYTES + 1];
                reply[0] = req_words as u8;
                flash.read_cal(&mut reply[1..1 + byte_len]);
                let len = self.build_reply(FUNC_WRITE_FLASH, &reply[..1 + byte_len]);
                BeltAction::Reply { len }
            }
            FUNC_READ_ADC => {
                let bytes = self.current_adc.to_be_bytes();
                let len = self.build_reply(FUNC_READ_ADC, &bytes);
                BeltAction::Reply { len }
            }
            FUNC_MOVE => {
                if data.len() < 5 {
                    return BeltAction::None;
                }
                let dir = data[0];
                let steps = u32::from_be_bytes([data[1], data[2], data[3], data[4]]);
                let echo = [dir, data[1], data[2], data[3], data[4]];
                let len = self.build_reply(FUNC_MOVE, &echo);
                let edges = steps_to_edges(steps);
                if edges > 0 {
                    BeltAction::ReplyAndMove {
                        len,
                        tighten: dir != 0,
                        edges,
                    }
                } else {
                    BeltAction::Reply { len }
                }
            }
            FUNC_ENTER_BOOT => {
                if !data.is_empty() && data[0] == 0x00 && !stepper_busy {
                    BeltAction::EnterBootloader
                } else {
                    BeltAction::None
                }
            }
            FUNC_READ_TAG => {
                let len = self.build_reply(FUNC_READ_TAG, &FW_TAG);
                BeltAction::Reply { len }
            }
            _ => BeltAction::None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MemFlash([u8; 64]);
    impl BeltFlashStorage for MemFlash {
        fn read_cal(&self, dst: &mut [u8]) {
            dst.copy_from_slice(&self.0[..dst.len()]);
        }
        fn write_cal(&mut self, src: &[u8]) -> bool {
            self.0.fill(0xFF);
            self.0[..src.len()].copy_from_slice(src);
            true
        }
    }

    fn make_frame(addr: u8, status: u8, func: u8, data: &[u8]) -> [u8; MAX_FRAME_BYTES] {
        let mut f = [0u8; MAX_FRAME_BYTES];
        f[0] = FRAME_HEAD;
        f[1] = addr;
        f[2] = (data.len() + 3) as u8;
        f[3] = status;
        f[4] = func;
        f[5..5 + data.len()].copy_from_slice(data);
        let cidx = 5 + data.len();
        f[cidx] = crc8_smbus(&f[2..cidx]);
        f
    }

    #[test]
    fn crc8_matches_live_captured_frames() {
        // Live captured X version query: f7 21 03 00 00 bd
        assert_eq!(crc8_smbus(&[0x03, 0x00, 0x00]), 0xBD);
        // Live captured X version reply: f7 21 07 00 00 01 02 03 04 f0
        assert_eq!(crc8_smbus(&[0x07, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04]), 0xF0);
        // Live captured X cal query: f7 21 04 00 02 03 7b
        assert_eq!(crc8_smbus(&[0x04, 0x00, 0x02, 0x03]), 0x7B);
        // Live captured X ADC reply: f7 21 07 00 06 ff ed b3 0c 82
        assert_eq!(crc8_smbus(&[0x07, 0x00, 0x06, 0xFF, 0xED, 0xB3, 0x0C]), 0x82);
    }

    #[test]
    fn steps_to_edges_matches_stock_formula() {
        assert_eq!(steps_to_edges(0), 0);
        assert_eq!(steps_to_edges(1), (1u32 << 16) / 500);
        assert_eq!(steps_to_edges(10), (10u32 << 16) / 500);
        assert_eq!(steps_to_edges(100), (100u32 << 16) / 500);
        assert_eq!(steps_to_edges(0xFFFD), (0xFFFDu32 << 16) / 500);
        assert_eq!(steps_to_edges(0xFFFE), 0);
        assert_eq!(steps_to_edges(0xFFFF), 0);
    }

    #[test]
    fn cs1237_sign_extension_matches_live_negative_strain_gauge() {
        // Live X ADC = 0xFFED_B30C (-1199348): 24-bit = 0xEDB30C, shifted << 3 = 0x076D9860
        assert_eq!(cs1237_decode_27bit(0x076D_9860 | 0b101), -1199348);
        assert_eq!(cs1237_decode_27bit(0x0000_0007), 0);
        assert_eq!(cs1237_decode_27bit(0x03FF_FFF8), 0x007F_FFFF);
        assert_eq!(cs1237_decode_27bit(0x0400_0000), -0x0080_0000);
    }

    #[test]
    fn parser_survives_256_byte_peer_burst_without_corruption() {
        let mut p = BeltFrameParser::new(ADDR_BELT_X);
        // Simulate a 134-byte motor DFU chunk (addr 0x85) followed immediately by an X query!
        let mut peer = [0u8; 134];
        peer[0] = FRAME_HEAD;
        peer[1] = 0x85;
        peer[2] = 131; // 128B chunk + status + func + crc
        for i in 3..134 {
            peer[i] = (i & 0xFF) as u8;
        }
        for &b in &peer {
            assert!(p.push_byte_stream(b).is_none());
        }
        // Immediately follow with 0x21 version request with ZERO idle gap!
        let req = [0xF7, 0x21, 0x03, 0x00, 0x00, 0xBD];
        let mut got = None;
        for &b in &req {
            if let Some(frame) = p.push_byte_stream(b) {
                got = Some(frame.len());
            }
        }
        assert_eq!(got, Some(6));
    }

    #[test]
    fn protocol_handles_all_commands_and_guards_bootloader_when_busy() {
        let mut proto = BeltProtocol::new(ADDR_BELT_X);
        let mut flash = MemFlash([0xFF; 64]);
        // Seed live K2 Plus X calibration bytes
        let live_cal = [0x00, 0x00, 0x03, 0x4A, 0xFF, 0xEC, 0xF1, 0x10, 0xFF, 0xE9, 0xDD, 0xF2];
        flash.0[..12].copy_from_slice(&live_cal);
        proto.set_current_adc(-1199348);

        // Read flash
        let rf = make_frame(ADDR_BELT_X, 0, FUNC_READ_FLASH, &[3]);
        let act = proto.handle_frame(&rf[..7], &mut flash, false);
        assert_eq!(act, BeltAction::Reply { len: 19 });
        assert_eq!(&proto.tx_slice(19)[6..18], &live_cal);

        // Read ADC
        let ra = make_frame(ADDR_BELT_X, 0, FUNC_READ_ADC, &[]);
        let act = proto.handle_frame(&ra[..6], &mut flash, false);
        assert_eq!(act, BeltAction::Reply { len: 10 });
        assert_eq!(&proto.tx_slice(10)[5..9], &(-1199348i32).to_be_bytes());

        // Move slider
        let mv = make_frame(ADDR_BELT_X, 0, FUNC_MOVE, &[1, 0, 0, 0, 10]);
        let act = proto.handle_frame(&mv[..11], &mut flash, false);
        assert_eq!(
            act,
            BeltAction::ReplyAndMove {
                len: 11,
                tighten: true,
                edges: steps_to_edges(10),
            }
        );

        // 0x0B 0x00 blocked while stepper busy, allowed when idle
        let boot = make_frame(ADDR_BELT_X, 0, FUNC_ENTER_BOOT, &[0]);
        assert_eq!(proto.handle_frame(&boot[..7], &mut flash, true), BeltAction::None);
        assert_eq!(
            proto.handle_frame(&boot[..7], &mut flash, false),
            BeltAction::EnterBootloader
        );

        // CFS broadcast 0xFF 00 0B 01 ignored
        let cfs_boot = make_frame(ADDR_BROADCAST, 0, FUNC_ENTER_BOOT, &[1]);
        assert_eq!(proto.handle_frame(&cfs_boot[..7], &mut flash, false), BeltAction::None);

        // Unicast 0x0F tag
        let tag = make_frame(ADDR_BELT_X, 0, FUNC_READ_TAG, &[]);
        let act = proto.handle_frame(&tag[..6], &mut flash, false);
        assert_eq!(act, BeltAction::Reply { len: 18 });
        assert_eq!(&proto.tx_slice(18)[5..17], &FW_TAG);
    }
}
