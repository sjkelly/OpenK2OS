//! Klipper serial message-block framing, CRC-16/CCITT, signed VLQ codec, and exact K2 command/response IDs.

pub const MESSAGE_MIN: usize = 5;
pub const MESSAGE_MAX: usize = 64;
pub const MESSAGE_PAYLOAD_MAX: usize = MESSAGE_MAX - MESSAGE_MIN;
pub const MESSAGE_SYNC: u8 = 0x7E;
pub const MESSAGE_DEST: u8 = 0x10;
pub const MESSAGE_SEQ_MASK: u8 = 0x0F;
pub const MESSAGE_POS_LEN: usize = 0;
pub const MESSAGE_POS_SEQ: usize = 1;
pub const MESSAGE_HEADER_SIZE: usize = 2;
pub const MESSAGE_TRAILER_SIZE: usize = 3;

/// Exact Klipper `msgblock_crc16_ccitt` (reflected CCITT, `init = 0xFFFF`).
#[inline]
pub fn crc16_ccitt(buf: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in buf {
        let mut data = b ^ ((crc & 0xFF) as u8);
        data ^= data << 4;
        crc = (((data as u16) << 8) | (crc >> 8)) ^ ((data >> 4) as u16) ^ ((data as u16) << 3);
    }
    crc
}

/// Encode a signed 32-bit integer into Klipper's 1..=5 byte signed VLQ representation.
pub fn vlq_encode_i32(out: &mut [u8], pos: &mut usize, v: i32) -> bool {
    let mut tmp = [0u8; 5];
    let mut n = 0usize;
    if v >= 0x0C00_0000 || v < -0x0400_0000 {
        tmp[n] = (((v >> 28) as u8) & 0x7F) | 0x80;
        n += 1;
    }
    if v >= 0x0018_0000 || v < -0x0008_0000 {
        tmp[n] = (((v >> 21) as u8) & 0x7F) | 0x80;
        n += 1;
    }
    if v >= 0x0000_3000 || v < -0x0000_1000 {
        tmp[n] = (((v >> 14) as u8) & 0x7F) | 0x80;
        n += 1;
    }
    if v >= 0x0000_0060 || v < -0x0000_0020 {
        tmp[n] = (((v >> 7) as u8) & 0x7F) | 0x80;
        n += 1;
    }
    tmp[n] = (v as u8) & 0x7F;
    n += 1;
    if *pos + n > out.len() {
        return false;
    }
    out[*pos..*pos + n].copy_from_slice(&tmp[..n]);
    *pos += n;
    true
}

/// Encode an unsigned 32-bit integer using Klipper's `pt_uint32` wire convention (reinterpreted as `i32`).
#[inline]
pub fn vlq_encode_u32(out: &mut [u8], pos: &mut usize, v: u32) -> bool {
    vlq_encode_i32(out, pos, v as i32)
}

/// Decode a Klipper VLQ integer into `i32` (matches `src/command.c:parse_int`).
pub fn vlq_decode_i32(buf: &[u8], pos: &mut usize) -> Option<i32> {
    if *pos >= buf.len() {
        return None;
    }
    let mut c = buf[*pos];
    *pos += 1;
    let mut v: i32 = (c & 0x7F) as i32;
    if (c & 0x60) == 0x60 {
        v |= -0x20;
    }
    let mut count = 0u8;
    while (c & 0x80) != 0 {
        if *pos >= buf.len() || count >= 4 {
            return None;
        }
        c = buf[*pos];
        *pos += 1;
        v = (v << 7) | ((c & 0x7F) as i32);
        count += 1;
    }
    Some(v)
}

#[inline]
pub fn vlq_decode_u32(buf: &[u8], pos: &mut usize) -> Option<u32> {
    vlq_decode_i32(buf, pos).map(|v| v as u32)
}

#[inline]
pub fn vlq_decode_u8(buf: &[u8], pos: &mut usize) -> Option<u8> {
    vlq_decode_u32(buf, pos).map(|v| v as u8)
}

#[inline]
pub fn vlq_decode_u16(buf: &[u8], pos: &mut usize) -> Option<u16> {
    vlq_decode_u32(buf, pos).map(|v| v as u16)
}

#[inline]
pub fn vlq_decode_i16(buf: &[u8], pos: &mut usize) -> Option<i16> {
    vlq_decode_i32(buf, pos).map(|v| v as i16)
}

/// Decode a Klipper length-prefixed byte slice (`%*s` / `%.*s`).
pub fn vlq_decode_bytes<'a>(buf: &'a [u8], pos: &mut usize) -> Option<&'a [u8]> {
    let len = vlq_decode_u32(buf, pos)? as usize;
    if *pos + len > buf.len() {
        return None;
    }
    let slice = &buf[*pos..*pos + len];
    *pos += len;
    Some(slice)
}

/// Helper for constructing a single Klipper response message payload (max 59 bytes).
pub struct MsgBuilder {
    buf: [u8; MESSAGE_PAYLOAD_MAX],
    len: usize,
    ok: bool,
}

impl MsgBuilder {
    pub fn new(msg_id: i32) -> Self {
        let mut b = Self {
            buf: [0u8; MESSAGE_PAYLOAD_MAX],
            len: 0,
            ok: true,
        };
        b.push_i32(msg_id);
        b
    }

    #[inline]
    pub fn push_u32(&mut self, v: u32) {
        if self.ok {
            self.ok = vlq_encode_u32(&mut self.buf, &mut self.len, v);
        }
    }

    #[inline]
    pub fn push_i32(&mut self, v: i32) {
        if self.ok {
            self.ok = vlq_encode_i32(&mut self.buf, &mut self.len, v);
        }
    }

    #[inline]
    pub fn push_u8(&mut self, v: u8) {
        self.push_u32(v as u32);
    }

    #[inline]
    pub fn push_u16(&mut self, v: u16) {
        self.push_u32(v as u32);
    }

    #[inline]
    pub fn push_i16(&mut self, v: i16) {
        self.push_i32(v as i32);
    }

    pub fn push_bytes(&mut self, data: &[u8]) {
        self.push_u32(data.len() as u32);
        if self.ok {
            if self.len + data.len() > self.buf.len() {
                self.ok = false;
            } else {
                self.buf[self.len..self.len + data.len()].copy_from_slice(data);
                self.len += data.len();
            }
        }
    }

    #[inline]
    pub fn as_payload(&self) -> Option<&[u8]> {
        if self.ok {
            Some(&self.buf[..self.len])
        } else {
            None
        }
    }
}

/// Wrap `payload` into a complete Klipper serial frame `[len, 0x10|seq, payload..., crc_hi, crc_lo, 0x7E]`.
pub fn encode_frame(seq: u8, payload: &[u8], out: &mut [u8; MESSAGE_MAX]) -> Option<usize> {
    if payload.len() > MESSAGE_PAYLOAD_MAX {
        return None;
    }
    let msglen = MESSAGE_MIN + payload.len();
    out[MESSAGE_POS_LEN] = msglen as u8;
    out[MESSAGE_POS_SEQ] = MESSAGE_DEST | (seq & MESSAGE_SEQ_MASK);
    out[MESSAGE_HEADER_SIZE..MESSAGE_HEADER_SIZE + payload.len()].copy_from_slice(payload);
    let crc = crc16_ccitt(&out[..MESSAGE_HEADER_SIZE + payload.len()]);
    out[msglen - 3] = (crc >> 8) as u8;
    out[msglen - 2] = (crc & 0xFF) as u8;
    out[msglen - 1] = MESSAGE_SYNC;
    Some(msglen)
}

/// Result of checking the leading bytes of a receive buffer for a Klipper msgblock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameCheck {
    NeedMore,
    Discard(usize),
    Valid { seq: u8, len: usize },
}

/// Validate a leading Klipper frame in `buf` (exact port of `src/command.c:command_find_block`).
pub fn check_frame(need_sync: &mut bool, buf: &[u8]) -> FrameCheck {
    if buf.len() < MESSAGE_MIN {
        return FrameCheck::NeedMore;
    }
    if *need_sync {
        if let Some(idx) = buf.iter().position(|&b| b == MESSAGE_SYNC) {
            *need_sync = false;
            return FrameCheck::Discard(idx + 1);
        }
        return FrameCheck::Discard(buf.len());
    }
    if buf[0] == MESSAGE_SYNC {
        return FrameCheck::Discard(1);
    }
    let msglen = buf[MESSAGE_POS_LEN] as usize;
    if msglen < MESSAGE_MIN || msglen > MESSAGE_MAX {
        *need_sync = true;
        return FrameCheck::Discard(1);
    }
    let seq_byte = buf[MESSAGE_POS_SEQ];
    if (seq_byte & !MESSAGE_SEQ_MASK) != MESSAGE_DEST {
        *need_sync = true;
        return FrameCheck::Discard(1);
    }
    if buf.len() < msglen {
        return FrameCheck::NeedMore;
    }
    if buf[msglen - 1] != MESSAGE_SYNC {
        *need_sync = true;
        return FrameCheck::Discard(1);
    }
    let crc_calc = crc16_ccitt(&buf[..msglen - MESSAGE_TRAILER_SIZE]);
    let crc_wire = ((buf[msglen - 3] as u16) << 8) | (buf[msglen - 2] as u16);
    if crc_calc != crc_wire {
        *need_sync = true;
        return FrameCheck::Discard(1);
    }
    FrameCheck::Valid {
        seq: seq_byte & MESSAGE_SEQ_MASK,
        len: msglen,
    }
}

/// Exact command IDs matching live K2 Plus `mcu0_140` / `noz0_130` dictionaries.
pub mod cmd {
    pub const IDENTIFY: i32 = 1;
    pub const CLEAR_SHUTDOWN: i32 = 2;
    pub const EMERGENCY_STOP: i32 = 3;
    pub const GET_UPTIME: i32 = 4;
    pub const GET_CLOCK: i32 = 5;
    pub const FINALIZE_CONFIG: i32 = 6;
    pub const GET_CONFIG: i32 = 7;
    pub const ALLOCATE_OIDS: i32 = 8;
    pub const DEBUG_NOP: i32 = 9;
    pub const DEBUG_PING: i32 = 10;
    pub const DEBUG_WRITE: i32 = 11;
    pub const DEBUG_READ: i32 = 12;
    pub const QUERY_FINETUNING: i32 = 13;
    pub const QUERY_Z_ALIGN: i32 = 14;
    pub const Z_ALIGN_FORCE_STOP: i32 = 15;
    pub const CONFIG_Z_ALIGN_ADD: i32 = 16;
    pub const CONFIG_Z_ALIGN: i32 = 17;
    pub const QUERY_FANCHECK: i32 = 18;
    pub const CONFIG_FANCHECK: i32 = 19;
    pub const SET_DIGITAL_OUT: i32 = 20;
    pub const UPDATE_DIGITAL_OUT: i32 = 21;
    pub const QUEUE_DIGITAL_OUT: i32 = 22;
    pub const SET_DIGITAL_OUT_PWM_CYCLE: i32 = 23;
    pub const CONFIG_DIGITAL_OUT: i32 = 24;
    pub const STEPPER_STOP_ON_TRIGGER: i32 = 25;
    pub const STEPPER_GET_POSITION: i32 = 26;
    pub const RESET_STEP_CLOCK: i32 = 27;
    pub const SET_NEXT_STEP_DIR: i32 = 28;
    pub const QUEUE_STEP: i32 = 29;
    pub const CONFIG_STEPPER: i32 = 30;
    pub const ENDSTOP_QUERY_STATE: i32 = 31;
    pub const ENDSTOP_HOME: i32 = 32;
    pub const CONFIG_ENDSTOP: i32 = 33;
    pub const TRSYNC_TRIGGER: i32 = 34;
    pub const TRSYNC_SET_TIMEOUT: i32 = 35;
    pub const TRSYNC_START: i32 = 36;
    pub const CONFIG_TRSYNC: i32 = 37;
    pub const STOP_PRTOUCH_APAX: i32 = 38;
    pub const START_PRTOUCH_APAX: i32 = 39;
    pub const CONFIG_PRTOUCH_APAX: i32 = 40;
    pub const CONT_PRTOUCH_STEP: i32 = 41;
    pub const READ_PRTOUCH_STEP: i32 = 42;
    pub const STOP_PRTOUCH_STEP: i32 = 43;
    pub const START_PRTOUCH_STEP: i32 = 44;
    pub const CONFIG_PRTOUCH_STEP: i32 = 45;
    pub const READ_PRTOUCH_PRES: i32 = 46;
    pub const STOP_PRTOUCH_PRES: i32 = 47;
    pub const START_PRTOUCH_PRES: i32 = 48;
    pub const CONFIG_PRTOUCH_PRES: i32 = 49;
    pub const QUERY_ANALOG_IN: i32 = 50;
    pub const CONFIG_ANALOG_IN: i32 = 51;
    pub const CONFIG_SPI_SHUTDOWN: i32 = 52;
    pub const SPI_SEND: i32 = 53;
    pub const SPI_TRANSFER: i32 = 54;
    pub const SPI_SET_BUS: i32 = 55;
    pub const CONFIG_SPI_WITHOUT_CS: i32 = 56;
    pub const CONFIG_SPI: i32 = 57;
    pub const QUERY_THERMOCOUPLE: i32 = 58;
    pub const CONFIG_THERMOCOUPLE: i32 = 59;
    pub const SPI_SET_SOFTWARE_BUS: i32 = 60;
    pub const QUERY_LIS2DW_STATUS: i32 = 61;
    pub const QUERY_LIS2DW: i32 = 62;
    pub const CONFIG_LIS2DW: i32 = 63;
    pub const TMCUART_SEND: i32 = 64;
    pub const CONFIG_TMCUART: i32 = 65;
    pub const QUERY_COUNTER: i32 = 66;
    pub const CONFIG_COUNTER: i32 = 67;
    pub const BUTTONS_ACK: i32 = 68;
    pub const BUTTONS_QUERY: i32 = 69;
    pub const BUTTONS_ADD: i32 = 70;
    pub const CONFIG_BUTTONS: i32 = 71;
    pub const RESET: i32 = 72;
    pub const TRANSPARENT_SEND: i32 = 73;
    pub const CONFIG_TRANSPARENT: i32 = 74;
    pub const QUERY_GPIO_STATUS: i32 = 75;
}

/// Exact response IDs matching live K2 Plus `mcu0_140` / `noz0_130` dictionaries.
pub mod resp {
    pub const IDENTIFY_RESPONSE: i32 = 0;
    pub const STARTING: i32 = 76;
    pub const FAKESHUTDOWN: i32 = 77;
    pub const IS_SHUTDOWN: i32 = 78;
    pub const SHUTDOWN: i32 = 79;
    pub const STATS: i32 = 81;
    pub const UPTIME: i32 = 82;
    pub const CLOCK: i32 = 83;
    pub const CONFIG: i32 = 84;
    pub const PONG: i32 = 86;
    pub const DEBUG_RESULT: i32 = 87;
    pub const FINETUNING_STATUS: i32 = 88;
    pub const Z_ALIGN_STATUS: i32 = 89;
    pub const FAN_STATUS: i32 = 90;
    pub const STEPPER_POSITION: i32 = 91;
    pub const ENDSTOP_STATE: i32 = 92;
    pub const TRSYNC_STATE: i32 = 93;
    pub const RESAULT_PRTOUCH_APAX: i32 = 94;
    pub const ACK_PRTOUCH: i32 = 95;
    pub const RESAULT_PRTOUCH_STEP_CNT: i32 = -32;
    pub const RESAULT_PRTOUCH_STEP: i32 = -31;
    pub const RESAULT_PRTOUCH_PRES: i32 = -30;
    pub const ANALOG_IN_STATE: i32 = -29;
    pub const SPI_TRANSFER_RESPONSE: i32 = -28;
    pub const THERMOCOUPLE_RESULT: i32 = -27;
    pub const LIS2DW_STATUS: i32 = -26;
    pub const LIS2DW_DATA: i32 = -25;
    pub const TMCUART_RESPONSE: i32 = -24;
    pub const COUNTER_STATE: i32 = -23;
    pub const BUTTONS_STATE: i32 = -22;
    pub const TRANSPARENT_RESPONSE: i32 = -21;
    pub const GPIO_STATUS: i32 = -20;
}

/// Exact `static_string_id` shutdown reason codes matching live K2 Plus dictionaries.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShutdownReason {
    ShutdownClearedWhenNotShutdown = 2,
    SentinelTimerCalled = 3,
    InvalidCommand = 4,
    MessageEncodeError = 5,
    CommandParserError = 6,
    CommandRequest = 7,
    ConfigResetOnlyInShutdown = 8,
    OidsAlreadyAllocated = 9,
    CantAssignOid = 10,
    InvalidOidType = 11,
    AlreadyFinalized = 12,
    InvalidMoveRequestSize = 13,
    MoveQueueOverflow = 14,
    AllocChunksFailed = 15,
    AllocChunkFailed = 16,
    QueryFinetuningInvalid = 17,
    QueryZAlignInvalid = 18,
    ZAlignTooManySteppers = 19,
    Args1Invalid = 20,
    FancheckTooManyFans = 21,
    UpdateDigitalOutActiveQueue = 22,
    DigitalOutExceedMaxDuration = 23,
    SoftPwmCycleWhilePending = 24,
    MissedDigitalOutEvent = 25,
    CantResetTimeWhenStepperActive = 26,
    InvalidCountParameter = 27,
    StepperTooFarInPast = 28,
    CantAddActiveSignal = 29,
    AdcOutOfRange = 30,
    InvalidSpiConfig = 31,
    ThermocoupleFault = 32,
    InvalidThermocoupleType = 33,
    TmcUartDataTooLarge = 34,
    InvalidButtonsRetransmit = 35,
    SetButtonPastMax = 36,
    MaxOf8Buttons = 37,
    DataIsTooLong = 38,
    WatchdogInitFail = 39,
    NotAnInputPin = 40,
    NotAnOutputPin = 41,
    GpioInitFail = 42,
    RescheduledTimerInPast = 43,
    NotAValidAdcPin = 44,
}
