//! Bare-metal `WCH CH32V003` hardware driver for K2 Plus Auto Belt Tensioner (`bet0_023_C03`).

use core::sync::atomic::{compiler_fence, Ordering};

use k2belt_core::{
    cs1237_decode_27bit, BeltFlashStorage, ADDR_BELT_X, ADDR_BELT_Y, CAL_FLASH_ADDR, CAL_MAX_BYTES,
};

use crate::pac::*;

/// Lock-free 64-byte circular RX buffer written ONLY by `USART1_IRQ`, drained by main loop.
const RX_RING_MASK: usize = 63;
static mut RX_RING: [u8; 64] = [0u8; 64];
static mut RX_HEAD: u8 = 0;
static mut RX_TAIL: u8 = 0;

/// Set to 80 (`4.0 ms` at `50 µs` `TIM2` ticks) on every RX byte; counts down to 0 in `TIM2_IRQ`.
static mut RX_IDLE_TICKS: u16 = 0;
static mut RX_IDLE_EXPIRED: u8 = 0;

/// Stepper half-cycle toggles remaining (decremented by `TIM2_IRQ` every `50 µs`).
static mut STEP_EDGES: u32 = 0;

/// Free-running `50 µs` tick counter (`20 kHz`).
static mut TICKS_50US: u32 = 0;

#[inline(always)]
unsafe fn gpio_set_mode(base: u32, pin: u32, mode4: u32) {
    let shift = pin * 4;
    let cur = rd32(base + GPIO_CFGLR_OFF);
    wr32(base + GPIO_CFGLR_OFF, (cur & !(0xFu32 << shift)) | (mode4 << shift));
}

#[inline(always)]
pub unsafe fn stepper_disable() {
    wr32(GPIOD_BASE + GPIO_BSHR_OFF, 1 << 4); // PD4 HIGH (~ENABLE inactive)
}

#[inline(always)]
pub unsafe fn stepper_enable_and_dir(tighten: bool) {
    if tighten {
        wr32(GPIOC_BASE + GPIO_BSHR_OFF, 1 << 7); // PC7 HIGH
    } else {
        wr32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 7); // PC7 LOW
    }
    wr32(GPIOD_BASE + GPIO_BCR_OFF, 1 << 4); // PD4 LOW (~ENABLE active)
}

#[inline(always)]
pub unsafe fn stepper_start(tighten: bool, edges: u32) {
    if edges == 0 {
        return;
    }
    #[cfg(target_arch = "riscv32")]
    crate::riscv_rt::disable_global_irqs();
    stepper_enable_and_dir(tighten);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(STEP_EDGES), edges);
    compiler_fence(Ordering::SeqCst);
    #[cfg(target_arch = "riscv32")]
    crate::riscv_rt::enable_global_irqs();
}

#[inline(always)]
pub unsafe fn stepper_is_busy() -> bool {
    core::ptr::read_volatile(core::ptr::addr_of!(STEP_EDGES)) != 0
}

#[inline(always)]
pub unsafe fn ticks_50us() -> u32 {
    core::ptr::read_volatile(core::ptr::addr_of!(TICKS_50US))
}

#[inline(always)]
pub unsafe fn feed_iwdg() {
    wr32(IWDG_CTLR, IWDG_KEY_RELOAD);
}

/// Immediate software reset into the `8 KiB` factory `0xFC` bootloader.
pub unsafe fn system_reset_to_bootloader() -> ! {
    #[cfg(target_arch = "riscv32")]
    crate::riscv_rt::disable_global_irqs();
    stepper_disable();
    core::ptr::write_volatile(core::ptr::addr_of_mut!(STEP_EDGES), 0);
    // Ensure any last TX shift finishes cleanly before reset.
    let mut guard = 20_000u32;
    while (rd32(USART1_STATR) & USART_STATR_TC) == 0 && guard > 0 {
        guard -= 1;
    }
    wr32(PFIC_CFGR, PFIC_CFGR_SYSRESET);
    loop {
        core::hint::spin_loop();
    }
}

/// Configure `24 MHz HSE × 2 = 48 MHz`, `GPIOC`/`GPIOD`, `USART1`, `TIM2`, `STK`, and `IWDG`.
/// Returns this unit's RS-485 address from `PC3` hardware strap (`0x21` X / `0x22` Y).
pub unsafe fn ch32v003_boot_init() -> u8 {
    // 1. Clean bootloader PFIC state before touching peripherals.
    wr32(PFIC_IRER1, 0xFFFF_FFFF);
    wr32(PFIC_IRER2, 0xFFFF_FFFF);
    wr32(PFIC_IPRR1, 0xFFFF_FFFF);
    wr32(PFIC_IPRR2, 0xFFFF_FFFF);

    // 2. Enable AFIO + GPIOC + GPIOD + USART1 clocks and TIM2 clock.
    wr32(
        RCC_APB2PCENR,
        rd32(RCC_APB2PCENR)
            | RCC_APB2_AFIOEN
            | RCC_APB2_IOPCEN
            | RCC_APB2_IOPDEN
            | RCC_APB2_USART1EN,
    );
    wr32(RCC_APB1PCENR, rd32(RCC_APB1PCENR) | RCC_APB1_TIM2EN);

    // 3. Safe initial GPIO state before clock switch:
    //    - PD1 (SWIO) = IPU
    //    - PD2 (STEP) = Out_PP LOW
    //    - PD4 (~ENABLE) = Out_PP HIGH (disabled!)
    wr32(GPIOD_BASE + GPIO_BSHR_OFF, (1 << 1) | (1 << 4));
    wr32(GPIOD_BASE + GPIO_BCR_OFF, 1 << 2);
    gpio_set_mode(GPIOD_BASE, 1, GPIO_MODE_IN_PUPD);
    gpio_set_mode(GPIOD_BASE, 2, GPIO_MODE_OUT_PP_50MHZ);
    gpio_set_mode(GPIOD_BASE, 4, GPIO_MODE_OUT_PP_50MHZ);

    // 4. Switch cleanly to 24 MHz HSE x 2 = 48 MHz PLL (with 1 Flash wait state).
    //    Step down to HSI first in case the factory bootloader already enabled PLL.
    wr32(RCC_CTLR, rd32(RCC_CTLR) | RCC_CTLR_HSION);
    while (rd32(RCC_CTLR) & RCC_CTLR_HSIRDY) == 0 {}
    wr32(RCC_CFGR0, rd32(RCC_CFGR0) & !0x03);
    while (rd32(RCC_CFGR0) & 0x0C) != 0x00 {}
    wr32(RCC_CTLR, rd32(RCC_CTLR) & !RCC_CTLR_PLLON);
    while (rd32(RCC_CTLR) & RCC_CTLR_PLLRDY) != 0 {}

    // Map PA1/PA2 to HSE crystal and USART1 to Full Remap 11 (PC0 TX / PC1 RX).
    wr32(
        AFIO_PCFR1,
        (rd32(AFIO_PCFR1) & !((1 << 21) | (1 << 2))) | AFIO_PCFR1_PA12_RM | AFIO_PCFR1_USART1_FULL_RM,
    );

    // Start 24 MHz HSE crystal (fall back cleanly to 24 MHz HSI x 2 = 48 MHz if HSE times out).
    wr32(RCC_CTLR, rd32(RCC_CTLR) | RCC_CTLR_HSEON);
    let mut hse_wait = 0x2000u32;
    while (rd32(RCC_CTLR) & RCC_CTLR_HSERDY) == 0 && hse_wait > 0 {
        hse_wait -= 1;
    }
    let hse_ok = (rd32(RCC_CTLR) & RCC_CTLR_HSERDY) != 0;

    // 1 Flash wait state required for 48 MHz HCLK.
    wr32(FLASH_ACTLR, (rd32(FLASH_ACTLR) & !0x03) | 0x01);

    // HPRE = /1 (0), PLLSRC = HSE (bit 16) if crystal ready else HSI.
    let mut cfgr0 = rd32(RCC_CFGR0) & !((0xF << 4) | (1 << 16) | 0x03);
    if hse_ok {
        cfgr0 |= 1 << 16;
    }
    wr32(RCC_CFGR0, cfgr0);

    // Start 2x PLL -> 48.000 MHz.
    wr32(RCC_CTLR, rd32(RCC_CTLR) | RCC_CTLR_PLLON);
    while (rd32(RCC_CTLR) & RCC_CTLR_PLLRDY) == 0 {}
    wr32(RCC_CFGR0, (rd32(RCC_CFGR0) & !0x03) | 0x02);
    while (rd32(RCC_CFGR0) & 0x0C) != 0x08 {}

    // 5. Configure GPIOC pins:
    //    - PC0 (USART1_TX) = AF_PP 50 MHz
    //    - PC1 (USART1_RX) = IN_FLOATING
    //    - PC3 (addr strap) = IPU (0 = 0x21 X, 1 = 0x22 Y)
    //    - PC5 (CS1237 SCLK) = Out_PP LOW (idle LOW so CS1237 never sleeps!)
    //    - PC6 (CS1237 DOUT/~DRDY) = IPU
    //    - PC7 (stepper DIR) = Out_PP HIGH
    wr32(GPIOC_BASE + GPIO_BSHR_OFF, (1 << 3) | (1 << 6) | (1 << 7));
    wr32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 5);
    gpio_set_mode(GPIOC_BASE, 0, GPIO_MODE_AF_PP_50MHZ);
    gpio_set_mode(GPIOC_BASE, 1, GPIO_MODE_IN_FLOATING);
    gpio_set_mode(GPIOC_BASE, 3, GPIO_MODE_IN_PUPD);
    gpio_set_mode(GPIOC_BASE, 5, GPIO_MODE_OUT_PP_50MHZ);
    gpio_set_mode(GPIOC_BASE, 6, GPIO_MODE_IN_PUPD);
    gpio_set_mode(GPIOC_BASE, 7, GPIO_MODE_OUT_PP_50MHZ);

    // Short settle before sampling PC3 address strap.
    delay_us_approx(20);
    let my_addr = if (rd32(GPIOC_BASE + GPIO_INDR_OFF) & (1 << 3)) != 0 {
        ADDR_BELT_Y
    } else {
        ADDR_BELT_X
    };

    // 6. Start free-running 32-bit SysTick at HCLK / 8 = 6.000 MHz (6 ticks = 1 µs).
    wr32(STK_CTLR, 0);
    wr32(STK_SR, 0);
    wr32(STK_CNTL, 0);
    wr32(STK_CMPLR, 0xFFFF_FFFF);
    wr32(STK_CTLR, 0x01); // STE=1, STIE=0, STCLK=0 (HCLK/8 = 6 MHz), STRE=0

    // 7. Configure USART1: 230,400 8N1 (BRR = 48M / 230400 = 208 = 0x00D0), RXNEIE enabled.
    wr32(USART1_CTLR1, 0);
    wr32(USART1_CTLR2, 0);
    wr32(USART1_CTLR3, 0);
    wr32(USART1_BRR, 0x00D0);
    let _ = rd32(USART1_STATR);
    let _ = rd32(USART1_DATAR);
    wr32(
        USART1_CTLR1,
        USART_CTLR1_UE | USART_CTLR1_RE | USART_CTLR1_TE | USART_CTLR1_RXNEIE,
    );

    // 8. Configure TIM2: PSC = 47 (/48 -> 1.000 MHz), ATRLR = 49 (50 µs = 20.000 kHz).
    wr32(TIM2_CTLR1, 0);
    wr32(TIM2_PSC, 47);
    wr32(TIM2_ATRLR, 49);
    wr32(TIM2_CNT, 0);
    wr32(TIM2_SWEVGR, 1); // UG: latch PSC & ATRLR immediately
    wr32(TIM2_INTFR, 0);
    wr32(TIM2_DMAINTENR, 1); // UIE
    wr32(TIM2_CTLR1, 1); // CEN

    // 9. Enable USART1 (IRQ 32 -> IENR2 bit 0) and TIM2 (IRQ 38 -> IENR2 bit 6) in PFIC.
    //    Give USART1 highest priority (0x00) and TIM2 next priority (0x40).
    wr8(PFIC_IPRIOR + IRQ_USART1 as u32, 0x00);
    wr8(PFIC_IPRIOR + IRQ_TIM2 as u32, 0x40);
    wr32(PFIC_IENR2, (1 << (IRQ_USART1 - 32)) | (1 << (IRQ_TIM2 - 32)));

    // 10. Arm ~2.0 s hardware watchdog (`IWDG`: ~128 kHz LSI / 64 = 2 kHz, RLD = 4000).
    wr32(IWDG_CTLR, IWDG_KEY_UNLOCK);
    let mut wguard = 20_000u32;
    while (rd32(IWDG_STATR) & 0x03) != 0 && wguard > 0 {
        wguard -= 1;
    }
    wr32(IWDG_PSCR, 4); // /64
    wr32(IWDG_RLDR, 4000);
    wr32(IWDG_CTLR, IWDG_KEY_RELOAD);
    wr32(IWDG_CTLR, IWDG_KEY_ENABLE);

    my_addr
}

/// Busy-wait using the 6 MHz `STK_CNTL` counter (falls back cleanly on host/emulator).
#[inline(always)]
pub unsafe fn delay_us_approx(us: u32) {
    let start = rd32(STK_CNTL);
    let target = us.wrapping_mul(6);
    // Bounded spin cap ensures we never hang even if STK is unclocked in a minimal test rig.
    let mut fallback = us.wrapping_mul(24).wrapping_add(16);
    while rd32(STK_CNTL).wrapping_sub(start) < target && fallback > 0 {
        fallback -= 1;
    }
}

/// `USART1` RX ISR (`vec[32]`): strictly bounded circular 64-byte ring buffer, zero overflow!
#[inline(always)]
pub unsafe fn usart1_irq_handler() {
    let stat = rd32(USART1_STATR);
    if (stat & (USART_STATR_RXNE | USART_STATR_ORE)) != 0 {
        let byte = (rd32(USART1_DATAR) & 0xFF) as u8;
        let head = core::ptr::read_volatile(core::ptr::addr_of!(RX_HEAD)) as usize;
        let tail = core::ptr::read_volatile(core::ptr::addr_of!(RX_TAIL)) as usize;
        let next = (head + 1) & RX_RING_MASK;
        if next != tail {
            core::ptr::write_volatile(
                core::ptr::addr_of_mut!(RX_RING).cast::<u8>().add(head),
                byte,
            );
            core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_HEAD), next as u8);
        }
        // Reset 4.0 ms inter-frame idle timer (80 * 50 us = 4.0 ms).
        core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_IDLE_TICKS), 80);
        core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_IDLE_EXPIRED), 0);
    }
}

/// `TIM2` `50 µs` (`20.000 kHz`) ISR (`vec[38]`): toggles `PD2` (`STEP`), deasserts `PD4`
/// (`~ENABLE`) immediately when `STEP_EDGES` reaches 0, and ticks the `4.0 ms` RX idle timeout.
#[inline(always)]
pub unsafe fn tim2_irq_handler() {
    wr32(TIM2_INTFR, 0);
    let t = core::ptr::read_volatile(core::ptr::addr_of!(TICKS_50US));
    core::ptr::write_volatile(core::ptr::addr_of_mut!(TICKS_50US), t.wrapping_add(1));

    let idle = core::ptr::read_volatile(core::ptr::addr_of!(RX_IDLE_TICKS));
    if idle > 0 {
        let next = idle - 1;
        core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_IDLE_TICKS), next);
        if next == 0 {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_IDLE_EXPIRED), 1);
        }
    }

    let edges = core::ptr::read_volatile(core::ptr::addr_of!(STEP_EDGES));
    if edges > 0 {
        if (rd32(GPIOD_BASE + GPIO_OUTDR_OFF) & (1 << 2)) != 0 {
            wr32(GPIOD_BASE + GPIO_BCR_OFF, 1 << 2);
        } else {
            wr32(GPIOD_BASE + GPIO_BSHR_OFF, 1 << 2);
        }
        let rem = edges - 1;
        core::ptr::write_volatile(core::ptr::addr_of_mut!(STEP_EDGES), rem);
        if rem == 0 {
            stepper_disable();
        }
    }
}

#[inline(always)]
pub unsafe fn pop_rx_byte() -> Option<u8> {
    let tail = core::ptr::read_volatile(core::ptr::addr_of!(RX_TAIL)) as usize;
    let head = core::ptr::read_volatile(core::ptr::addr_of!(RX_HEAD)) as usize;
    if tail == head {
        return None;
    }
    let b = core::ptr::read_volatile(core::ptr::addr_of!(RX_RING).cast::<u8>().add(tail));
    core::ptr::write_volatile(
        core::ptr::addr_of_mut!(RX_TAIL),
        ((tail + 1) & RX_RING_MASK) as u8,
    );
    Some(b)
}

#[inline(always)]
pub unsafe fn take_rx_idle_expired() -> bool {
    if core::ptr::read_volatile(core::ptr::addr_of!(RX_IDLE_EXPIRED)) != 0 {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_IDLE_EXPIRED), 0);
        true
    } else {
        false
    }
}

/// Transmit a complete RS-485 frame over `USART1` (`PC0`, auto-direction transceiver).
pub unsafe fn usart1_send_blocking(bytes: &[u8]) {
    let mut i = 0;
    while i < bytes.len() {
        while (rd32(USART1_STATR) & USART_STATR_TXE) == 0 {}
        wr32(USART1_DATAR, bytes[i] as u32);
        i += 1;
    }
    while (rd32(USART1_STATR) & USART_STATR_TC) == 0 {}
}

/// Sample `PC6` (`CS1237 DOUT / ~DRDY`).
#[inline(always)]
pub unsafe fn cs1237_drdy_high() -> bool {
    (rd32(GPIOC_BASE + GPIO_INDR_OFF) & (1 << 6)) != 0
}

/// Clock 27 rising/falling `SCLK` (`PC5`) pulses and decode a signed 24-bit `CS1237` sample.
/// Keeps each `SCLK` HIGH pulse strictly `~1 µs` (far below the `100 µs` CS1237 sleep limit)
/// with IRQs briefly masked only across the `~1 µs` HIGH pulse so an ISR can never stretch it.
pub unsafe fn cs1237_read_27bit() -> i32 {
    let mut raw27: u32 = 0;
    let mut i = 0;
    while i < 27 {
        #[cfg(target_arch = "riscv32")]
        crate::riscv_rt::disable_global_irqs();
        wr32(GPIOC_BASE + GPIO_BSHR_OFF, 1 << 5); // SCLK HIGH
        delay_us_approx(1);
        raw27 <<= 1;
        if (rd32(GPIOC_BASE + GPIO_INDR_OFF) & (1 << 6)) != 0 {
            raw27 |= 1;
        }
        wr32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 5); // SCLK LOW
        #[cfg(target_arch = "riscv32")]
        crate::riscv_rt::enable_global_irqs();
        delay_us_approx(1);
        i += 1;
    }
    cs1237_decode_27bit(raw27)
}

/// Hardware Flash calibration backend strictly locked to the single 64-byte page at `0x0800_3C00`.
pub struct Ch32v003CalFlash;

impl Ch32v003CalFlash {
    pub const fn new() -> Self {
        Self
    }
}

impl BeltFlashStorage for Ch32v003CalFlash {
    fn read_cal(&self, dst: &mut [u8]) {
        let len = if dst.len() > CAL_MAX_BYTES {
            CAL_MAX_BYTES
        } else {
            dst.len()
        };
        let mut i = 0;
        while i < len {
            dst[i] = unsafe { rd8(CAL_FLASH_ADDR + i as u32) };
            i += 1;
        }
    }

    fn write_cal(&mut self, src: &[u8]) -> bool {
        if src.is_empty() || src.len() > CAL_MAX_BYTES || (src.len() & 1) != 0 {
            return false;
        }
        unsafe {
            // 1. Unlock both standard and fast programming modes.
            wr32(FLASH_KEYR, FLASH_KEY1);
            wr32(FLASH_KEYR, FLASH_KEY2);
            wr32(FLASH_MODEKEYR, FLASH_KEY1);
            wr32(FLASH_MODEKEYR, FLASH_KEY2);
            if (rd32(FLASH_CTLR) & (FLASH_CTLR_LOCK | FLASH_CTLR_FLOCK)) != 0 {
                return false;
            }
            wr32(FLASH_STATR, FLASH_STATR_CLEAR_MASK);

            // 2. 64-byte Fast Page Erase STRICTLY at CAL_FLASH_ADDR (0x0800_3C00).
            while (rd32(FLASH_STATR) & FLASH_STATR_BSY) != 0 {}
            wr32(FLASH_CTLR, rd32(FLASH_CTLR) | FLASH_CTLR_PAGE_ER);
            wr32(FLASH_ADDR, CAL_FLASH_ADDR);
            wr32(FLASH_CTLR, rd32(FLASH_CTLR) | FLASH_CTLR_STRT);
            while (rd32(FLASH_STATR) & FLASH_STATR_BSY) != 0 {}
            wr32(FLASH_CTLR, rd32(FLASH_CTLR) & !FLASH_CTLR_PAGE_ER);
            wr32(FLASH_STATR, FLASH_STATR_CLEAR_MASK);

            // 3. Program halfwords strictly within 0x0800_3C00..0x0800_3C40.
            wr32(FLASH_CTLR, rd32(FLASH_CTLR) | FLASH_CTLR_PG);
            let mut off = 0usize;
            while off < src.len() {
                let hw = u16::from_le_bytes([src[off], src[off + 1]]);
                wr16(CAL_FLASH_ADDR + off as u32, hw);
                while (rd32(FLASH_STATR) & FLASH_STATR_BSY) != 0 {}
                off += 2;
            }
            wr32(FLASH_CTLR, rd32(FLASH_CTLR) & !FLASH_CTLR_PG);
            wr32(
                FLASH_CTLR,
                rd32(FLASH_CTLR) | FLASH_CTLR_LOCK | FLASH_CTLR_FLOCK,
            );
        }
        true
    }
}
