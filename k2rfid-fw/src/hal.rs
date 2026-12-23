//! Bare-metal `GigaDevice GD32E230` peripherals for K2 Plus Side-Spool RFID Reader (`0x11`):
//! - `GPIOA` (`PA0` SCL, `PA1` SDA, `PA6` notify -> `mcu:PA5`, `PA7` muted `TIMER2_CH1`, `PA9`/`PA10` `USART0`)
//! - `USART0` `230,400` 8N1 (`BAUD = 312`, `RBNE` + `RT = 230` bit-times) into lock-free `256 B` RX ring
//! - `TIMER5` `1.000 ms` monotonic tick (`PSC = 71`, `CAR = 999`)
//! - Bit-banged I2C `Fm175xxBus` implementation (`0x28` = `0x50` W / `0x51` R) that continuously
//!   services incoming RS-485 commands during every `delay_ms()` for sub-millisecond bus latency!

use k2rfid_core::{
    Fm175xxBus, ParseResult, RfidAction, RfidDiagSnapshot, RfidFrameParser, RfidProtocol,
    BAUD_CODE_1250000, BAUD_CODE_230400, BAUD_CODE_625000, FM175XX_I2C_READ, FM175XX_I2C_WRITE,
};

use crate::pac::*;

/// Hardware circular 256-byte RX ring filled directly by `DMA_CH2` (`USART0_RX`),
/// drained lock-free by the main thread with zero per-byte interrupt overhead up to `1.25 Mbps`.
static mut RX_RING: [u8; 256] = [0u8; 256];
static mut RX_TAIL: u8 = 0;
static mut RX_LAST_MS: u32 = 0;

/// `10.0 s` (`10,000 ms`) bus-silence deadman auto-revert to `230,400 bps`.
const BAUD_DEADMAN_MS: u32 = 10_000;

/// Monotonic millisecond counter incremented by `TIMER5_IRQ` (`1 ms` active, `10 ms` idle WFI).
static mut MILLIS: u32 = 0;
/// Active `TIMER5` increment step (`0` or `1` => `1 ms` `CAR=999`; `10` => `10 ms` `CAR=9999`, 10x fewer WFI wakeups).
static mut TIMER5_STEP_MS: u8 = 0;

/// Cached PA6 (`not_pin` -> `mcu:PA5`) output state.
static mut PA6_STATE: u8 = 0;

#[inline(always)]
unsafe fn gpioa_set_pin_cfg(pin: u32, mode2: u32, omode1: u32, ospd2: u32, pud2: u32) {
    let shift2 = pin * 2;
    let ctl = (rd32(GPIOA_CTL) & !(0x3u32 << shift2)) | (mode2 << shift2);
    wr32(GPIOA_CTL, ctl);
    let om = (rd32(GPIOA_OMODE) & !(1u32 << pin)) | (omode1 << pin);
    wr32(GPIOA_OMODE, om);
    let sp = (rd32(GPIOA_OSPD) & !(0x3u32 << shift2)) | (ospd2 << shift2);
    wr32(GPIOA_OSPD, sp);
    let pd = (rd32(GPIOA_PUD) & !(0x3u32 << shift2)) | (pud2 << shift2);
    wr32(GPIOA_PUD, pd);
}

#[inline(always)]
unsafe fn gpioa_set_af(pin: u32, af4: u32) {
    if pin < 8 {
        let shift = pin * 4;
        wr32(
            GPIOA_AFSEL0,
            (rd32(GPIOA_AFSEL0) & !(0xFu32 << shift)) | (af4 << shift),
        );
    } else {
        let shift = (pin - 8) * 4;
        wr32(
            GPIOA_AFSEL1,
            (rd32(GPIOA_AFSEL1) & !(0xFu32 << shift)) | (af4 << shift),
        );
    }
}

/// Initialize `GPIOA`, `TIMER2` (muted `PA7`), `TIMER5` (`1 ms`), and `USART0` (`230,400`).
pub unsafe fn peripherals_init() {
    // PA0 (I2C SCL) = Out_PP 50 MHz, idle HIGH
    // PA1 (I2C SDA) = Out_PP 50 MHz, idle HIGH
    // PA6 (notify -> mcu:PA5) = Out_PP 50 MHz, idle LOW
    wr32(GPIOA_BOP, (1 << 0) | (1 << 1));
    wr32(GPIOA_BC, 1 << 6);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(PA6_STATE), 0);

    gpioa_set_pin_cfg(0, 0b01, 0, 0b11, 0b01);
    gpioa_set_pin_cfg(1, 0b01, 0, 0b11, 0b01);
    gpioa_set_pin_cfg(6, 0b01, 0, 0b11, 0b00);

    // PA7 = AF1 (TIMER2_CH1), muted (CH1CV = 0) matching stock rfd0
    gpioa_set_af(7, 1);
    gpioa_set_pin_cfg(7, 0b10, 0, 0b11, 0b00);
    wr32(TIMER2_CTL0, 0);
    wr32(TIMER2_PSC, 71);
    wr32(TIMER2_CAR, 249);
    wr32(TIMER2_CH1CV, 0);
    wr32(TIMER2_CHCTL0, (0b110 << 12) | (1 << 11)); // CH1 PWM0 + shadow enable
    wr32(TIMER2_CHCTL2, 1 << 4); // CH1EN
    wr32(TIMER2_SWEVG, 1);
    wr32(TIMER2_CTL0, 1);

    // PA9 (USART0_TX) & PA10 (USART0_RX) = AF1, Pull-Up, 50 MHz
    gpioa_set_af(9, 1);
    gpioa_set_af(10, 1);
    gpioa_set_pin_cfg(9, 0b10, 0, 0b11, 0b01);
    gpioa_set_pin_cfg(10, 0b10, 0, 0b11, 0b01);

    // USART0: 230,400 8N1 (BAUD = 312) with hardware circular DMA_CH2 RX (zero per-byte IRQs!)
    wr32(USART0_CTL0, 0);
    wr32(USART0_CTL1, 0);
    wr32(USART0_CTL2, 0);
    wr32(USART0_BAUD, USART0_BAUD_230400);
    wr32(USART0_INTC, USART_INTC_CLEAR_ALL);

    wr32(DMA_CH2_CTL, 0);
    wr32(DMA_CH2_PADDR, USART0_RDATA);
    wr32(DMA_CH2_MADDR, core::ptr::addr_of_mut!(RX_RING) as usize as u32);
    wr32(DMA_CH2_CNT, 256);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_TAIL), 0);
    wr32(DMA_CH2_CTL, DMA_CTL_CIRCULAR_RX_HIGH);

    wr32(USART0_CTL2, USART_CTL2_DENR);
    // Enable IDLEIE so Cortex-M23 WFI wakes immediately at the end of any RS-485 frame without
    // ever reading USART0_RDATA (owned 100% by circular DMA_CH2!).
    wr32(
        USART0_CTL0,
        USART_CTL0_UEN | USART_CTL0_REN | USART_CTL0_TEN | USART_CTL0_IDLEIE,
    );

    // TIMER5: 1.000 ms tick (PSC = 71 -> 1 MHz, CAR = 999 -> 1 kHz)
    wr32(TIMER5_CTL0, 0);
    wr32(TIMER5_PSC, 71);
    wr32(TIMER5_CAR, 999);
    wr32(TIMER5_CNT, 0);
    wr32(TIMER5_SWEVG, 1);
    wr32(TIMER5_INTF, 0);
    wr32(TIMER5_DMAINTEN, 1); // UPIE
    wr32(TIMER5_CTL0, 1); // CEN
}

#[inline(always)]
pub unsafe fn feed_fwdgt() {
    wr32(FWDGT_CTL, FWDGT_KEY_RELOAD);
}

#[inline(always)]
pub unsafe fn millis() -> u32 {
    core::ptr::read_volatile(core::ptr::addr_of!(MILLIS))
}

#[inline(always)]
pub unsafe fn set_notify_pin(high: bool) {
    if high {
        wr32(GPIOA_BOP, 1 << 6);
        core::ptr::write_volatile(core::ptr::addr_of_mut!(PA6_STATE), 1);
    } else {
        wr32(GPIOA_BC, 1 << 6);
        core::ptr::write_volatile(core::ptr::addr_of_mut!(PA6_STATE), 0);
    }
}

#[inline(always)]
pub unsafe fn notify_pin_is_high() -> bool {
    core::ptr::read_volatile(core::ptr::addr_of!(PA6_STATE)) != 0
}

#[inline(always)]
unsafe fn timer5_set_step_ms(step_ms: u8) {
    let want = if step_ms >= 10 { 10u8 } else { 1u8 };
    let cur = core::ptr::read_volatile(core::ptr::addr_of!(TIMER5_STEP_MS));
    if (cur == 0 && want == 1) || cur == want {
        return;
    }
    wr32(TIMER5_CTL0, 0);
    wr32(TIMER5_DMAINTEN, 0);
    wr32(TIMER5_CAR, if want >= 10 { 9999 } else { 999 });
    wr32(TIMER5_CNT, 0);
    wr32(TIMER5_SWEVG, 1);
    wr32(TIMER5_INTF, 0);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(TIMER5_STEP_MS), want);
    wr32(TIMER5_DMAINTEN, 1);
    wr32(TIMER5_CTL0, 1);
}

#[inline(always)]
pub unsafe fn timer5_irq_handler() {
    wr32(TIMER5_INTF, 0);
    let step = core::ptr::read_volatile(core::ptr::addr_of!(TIMER5_STEP_MS));
    let inc = if step >= 10 { 10u32 } else { 1u32 };
    let ms = core::ptr::read_volatile(core::ptr::addr_of!(MILLIS));
    core::ptr::write_volatile(core::ptr::addr_of_mut!(MILLIS), ms.wrapping_add(inc));
}

/// `USART0` ISR (`vec[43]`): wakes Cortex-M23 `WFI` on `IDLEF` frame completion and clears
/// sticky line errors without ever touching `USART0_RDATA` (owned 100% by circular `DMA_CH2`).
#[inline(always)]
pub unsafe fn usart0_irq_handler() {
    let stat = rd32(USART0_STAT);
    if (stat & (USART_STAT_IDLEF | USART_STAT_ORERR | USART_STAT_FERR | USART_STAT_NERR | USART_STAT_RTF)) != 0 {
        wr32(USART0_INTC, USART_INTC_CLEAR_ALL);
    }
}

#[inline(always)]
unsafe fn dma_rx_write_idx() -> u8 {
    let cnt = rd32(DMA_CH2_CNT);
    (256u32.wrapping_sub(cnt) & 0xFF) as u8
}

#[cfg(all(target_arch = "arm", target_os = "none"))]
#[inline(always)]
unsafe fn rx_ring_is_empty() -> bool {
    core::ptr::read_volatile(core::ptr::addr_of!(RX_TAIL)) == dma_rx_write_idx()
}

#[inline(always)]
pub unsafe fn pop_rx_byte() -> Option<u8> {
    let stat = rd32(USART0_STAT);
    if (stat & (USART_STAT_ORERR | USART_STAT_FERR | USART_STAT_NERR)) != 0 {
        wr32(USART0_INTC, USART_INTC_CLEAR_ALL);
    }
    let tail = core::ptr::read_volatile(core::ptr::addr_of!(RX_TAIL));
    let head = dma_rx_write_idx();
    if tail == head {
        return None;
    }
    let b = core::ptr::read_volatile(core::ptr::addr_of!(RX_RING).cast::<u8>().add(tail as usize));
    core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_TAIL), tail.wrapping_add(1));
    let now = core::ptr::read_volatile(core::ptr::addr_of!(MILLIS));
    core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_LAST_MS), now);
    Some(b)
}

#[inline(always)]
pub unsafe fn rx_last_ms() -> u32 {
    core::ptr::read_volatile(core::ptr::addr_of!(RX_LAST_MS))
}

/// Glitch-free `USART0` baud switch (`0 = 230.4k`, `1 = 625k`, `2 = 1.25M`) holding `PA9`
/// driven `OUT_PP HIGH` while `UEN = 0` so shared `/dev/ttyS5` sees zero spurious start bit.
pub unsafe fn usart0_set_baud(baud_code: u8) {
    let baud_reg = match baud_code {
        BAUD_CODE_625000 => USART0_BAUD_625000,
        BAUD_CODE_1250000 => USART0_BAUD_1250000,
        _ => USART0_BAUD_230400,
    };
    wr32(GPIOA_BOP, 1 << 9);
    gpioa_set_pin_cfg(9, 0b01, 0, 0b11, 0b01);
    wr32(USART0_CTL0, 0);
    wr32(USART0_BAUD, baud_reg);
    wr32(USART0_INTC, USART_INTC_CLEAR_ALL);
    wr32(
        USART0_CTL0,
        USART_CTL0_UEN | USART_CTL0_REN | USART_CTL0_TEN | USART_CTL0_IDLEIE,
    );
    gpioa_set_pin_cfg(9, 0b10, 0, 0b11, 0b01);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_TAIL), dma_rx_write_idx());
}

pub unsafe fn usart0_send_blocking(bytes: &[u8]) {
    let saved = rd32(USART0_CTL0);
    wr32(USART0_CTL0, saved & !USART_CTL0_REN);
    for &b in bytes {
        while (rd32(USART0_STAT) & USART_STAT_TBE) == 0 {}
        wr32(USART0_TDATA, b as u32);
    }
    while (rd32(USART0_STAT) & USART_STAT_TC) == 0 {}
    delay_us(20);
    wr32(USART0_INTC, USART_INTC_CLEAR_ALL);
    if (rd32(USART0_STAT) & USART_STAT_RBNE) != 0 {
        let _ = rd32(USART0_RDATA);
    }
    wr32(USART0_CTL0, saved | USART_CTL0_REN);
}

/// Short microsecond delay at 72 MHz (~4 cycles/iter => ~18 iters/us; bounded and emulator-safe).
#[inline(always)]
pub fn delay_us(us: u32) {
    let mut loops = us.wrapping_mul(18);
    while loops > 0 {
        loops -= 1;
        core::hint::spin_loop();
    }
}

// --- Bit-banged I2C on PA0 (SCL) / PA1 (SDA) for FM17522 / FM17550 / WS1850S ---

#[inline(always)]
unsafe fn scl_high() {
    wr32(GPIOA_BOP, 1 << 0);
}

#[inline(always)]
unsafe fn scl_low() {
    wr32(GPIOA_BC, 1 << 0);
}

#[inline(always)]
unsafe fn sda_out() {
    let ctl = (rd32(GPIOA_CTL) & !(0x3u32 << 2)) | (0b01u32 << 2);
    wr32(GPIOA_CTL, ctl);
}

#[inline(always)]
unsafe fn sda_in() {
    let ctl = rd32(GPIOA_CTL) & !(0x3u32 << 2);
    wr32(GPIOA_CTL, ctl);
}

#[inline(always)]
unsafe fn sda_high() {
    wr32(GPIOA_BOP, 1 << 1);
}

#[inline(always)]
unsafe fn sda_low() {
    wr32(GPIOA_BC, 1 << 1);
}

#[inline(always)]
unsafe fn sda_read() -> bool {
    (rd32(GPIOA_ISTAT) & (1 << 1)) != 0
}

unsafe fn i2c_start() {
    sda_out();
    sda_high();
    scl_high();
    delay_us(4);
    sda_low();
    delay_us(4);
    scl_low();
    delay_us(2);
}

unsafe fn i2c_stop() {
    sda_out();
    scl_low();
    sda_low();
    delay_us(2);
    scl_high();
    delay_us(4);
    sda_high();
    delay_us(4);
}

/// Transmit one byte over bit-banged I2C. Returns `true` if slave pulled SDA LOW (ACK).
unsafe fn i2c_write_byte(mut b: u8) -> bool {
    sda_out();
    for _ in 0..8 {
        if (b & 0x80) != 0 {
            sda_high();
        } else {
            sda_low();
        }
        b <<= 1;
        delay_us(2);
        scl_high();
        delay_us(4);
        scl_low();
        delay_us(2);
    }
    // Release SDA and sample slave ACK
    sda_in();
    delay_us(2);
    scl_high();
    delay_us(4);
    let ack = !sda_read();
    scl_low();
    delay_us(2);
    sda_out();
    ack
}

/// Read one byte over bit-banged I2C, sending ACK (`send_ack = true`) or NACK (`false`).
unsafe fn i2c_read_byte(send_ack: bool) -> u8 {
    sda_in();
    let mut val = 0u8;
    for _ in 0..8 {
        scl_low();
        delay_us(2);
        scl_high();
        delay_us(4);
        val = (val << 1) | if sda_read() { 1 } else { 0 };
        scl_low();
        delay_us(2);
    }
    sda_out();
    if send_ack {
        sda_low();
    } else {
        sda_high();
    }
    delay_us(2);
    scl_high();
    delay_us(4);
    scl_low();
    delay_us(2);
    val
}

/// Combined `FM175XX` I2C + RS-485 service handle passed into [`k2rfid_core::RfidScanner::step`].
/// Every `delay_ms()` services incoming RS-485 frames and feeds `FWDGT` so host `0x02`/`0x14`/`0x0F`
/// commands always receive `< 1 ms` responses even during 100 ms RF polling waits.
pub struct Gd32E230RfidIo {
    pub parser: RfidFrameParser,
    pub proto: RfidProtocol,
    pub diag: RfidDiagSnapshot,
    pub active_baud_code: u8,
    pub last_valid_bus_ms: u32,
}

impl Gd32E230RfidIo {
    pub const fn new() -> Self {
        Self {
            parser: RfidFrameParser::new(),
            proto: RfidProtocol::new(),
            diag: RfidDiagSnapshot {
                fm175xx_ok: false,
                chip_version: 0,
                pa6_high: false,
                reads_ok: 0,
                i2c_errors: 0,
            },
            active_baud_code: BAUD_CODE_230400,
            last_valid_bus_ms: 0,
        }
    }

    /// Drain circular `DMA_CH2` RX ring, enforce `100 ms` partial-frame timeout + `10.0 s`
    /// promoted-baud deadman revert, and respond to valid frames.
    pub fn service_rs485(&mut self) {
        unsafe {
            let now = millis();
            if self.active_baud_code != BAUD_CODE_230400
                && now.wrapping_sub(self.last_valid_bus_ms) >= BAUD_DEADMAN_MS
            {
                self.active_baud_code = BAUD_CODE_230400;
                usart0_set_baud(BAUD_CODE_230400);
                self.parser.reset();
            }
            if now.wrapping_sub(rx_last_ms()) >= 100 {
                self.parser.reset();
            }
            self.diag.pa6_high = notify_pin_is_high();

            while let Some(b) = pop_rx_byte() {
                let mut switched_baud = false;
                match self.parser.push_byte(b) {
                    ParseResult::Incomplete => {}
                    ParseResult::BadCrcUnicast { func } => {
                        let len = self.proto.build_crc_error_reply(func);
                        usart0_send_blocking(self.proto.tx_slice(len));
                    }
                    ParseResult::Valid(frame) => {
                        let action = self.proto.handle_frame(frame, self.diag);
                        match action {
                            RfidAction::None => {}
                            RfidAction::Reply {
                                len,
                                clear_notify_pin,
                            } => {
                                if clear_notify_pin {
                                    set_notify_pin(false);
                                    self.diag.pa6_high = false;
                                }
                                usart0_send_blocking(self.proto.tx_slice(len));
                            }
                            RfidAction::SetBaud {
                                reply_len,
                                baud_code,
                            } => {
                                if reply_len > 0 {
                                    usart0_send_blocking(self.proto.tx_slice(reply_len));
                                }
                                self.active_baud_code = baud_code;
                                self.last_valid_bus_ms = millis();
                                usart0_set_baud(baud_code);
                                switched_baud = true;
                            }
                            RfidAction::EnterBootloader => {
                                crate::rt::system_reset_to_bootloader();
                            }
                        }
                    }
                }
                if self.parser.take_saw_valid_bus_frame() {
                    self.last_valid_bus_ms = millis();
                }
                if switched_baud {
                    self.parser.reset();
                    break;
                }
            }
        }
    }
}

impl Fm175xxBus for Gd32E230RfidIo {
    fn read_reg(&mut self, reg: u8) -> Result<u8, u8> {
        unsafe {
            i2c_start();
            if !i2c_write_byte(FM175XX_I2C_WRITE) {
                i2c_stop();
                return Err(0x01);
            }
            if !i2c_write_byte(reg & 0x3F) {
                i2c_stop();
                return Err(0x02);
            }
            i2c_stop();
            i2c_start();
            if !i2c_write_byte(FM175XX_I2C_READ) {
                i2c_stop();
                return Err(0x03);
            }
            let val = i2c_read_byte(false);
            i2c_stop();
            Ok(val)
        }
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), u8> {
        unsafe {
            i2c_start();
            if !i2c_write_byte(FM175XX_I2C_WRITE) {
                i2c_stop();
                return Err(0x04);
            }
            if !i2c_write_byte(reg & 0x3F) {
                i2c_stop();
                return Err(0x05);
            }
            if !i2c_write_byte(val) {
                i2c_stop();
                return Err(0x06);
            }
            i2c_stop();
            Ok(())
        }
    }

    fn delay_ms(&mut self, ms: u32) {
        let low_rate = ms >= 20;
        if low_rate {
            // Relax TIMER5 from 1 kHz to 100 Hz (10 ms) during idle WFI sleeps: 10x fewer core
            // wakeups while USART0 IDLEIE still wakes Cortex-M23 in <10 us on any RS-485 frame!
            unsafe { timer5_set_step_ms(10) };
        }
        let start = unsafe { millis() };
        loop {
            unsafe { feed_fwdgt() };
            self.service_rs485();
            if unsafe { millis() }.wrapping_sub(start) >= ms {
                break;
            }
            // Cortex-M23 Sleep (`SLEEPDEEP=0`, `WFI`) stops only the CPU core clock while AHB,
            // SRAM, `DMA_CH2`, `USART0` (`IDLEIE`), and `TIMER5` stay continuously active!
            #[cfg(all(target_arch = "arm", target_os = "none"))]
            unsafe {
                if rx_ring_is_empty() {
                    core::arch::asm!("wfi", options(nomem, nostack));
                }
            }
        }
        if low_rate {
            unsafe { timer5_set_step_ms(1) };
        }
    }
}
