//! Bare-metal GD32F303 `McuHardware` HAL implementation (`USART2` ISR rings, `SysTick` one-shot
//! timer against `DWT->CYCCNT`, `GPIO`, `ADC1`, `IWDG`, and compile-time-gated `USART3`).

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicUsize, Ordering};

use crate::pac::{
    gpio_base, rd32, wr32, ADC_CTL0, ADC_CTL1, ADC_RDATA, ADC_RSQ0, ADC_RSQ2, ADC_SAMPT0,
    ADC_SAMPT1, ADC_STAT, DWT_CYCCNT, GPIO_BC_OFF, GPIO_BOP_OFF, GPIO_CTL0_OFF, GPIO_CTL1_OFF,
    GPIO_ISTAT_OFF, GPIO_OCTL_OFF, IWDG_CTL, RCU_APB1EN, RCU_APB2EN, SYSTICK_CTRL, SYSTICK_LOAD,
    SYSTICK_VAL, USART2_BASE, USART3_BASE, USART_BAUD_OFF, USART_CTL0_OFF, USART_CTL1_OFF,
    USART_CTL2_OFF, USART_DATA_OFF, USART_STAT_OFF, USART_STAT_ORE, USART_STAT_RXNE,
    USART_STAT_TC, USART_STAT_TXE, USART_CTL0_RE, USART_CTL0_RXNEIE, USART_CTL0_TE,
    USART_CTL0_TXEIE, USART_CTL0_UE,
};
use crate::rt::{
    disable_irqs, fault_cutoff_and_reset_tagged, mask_timer_irqs, read_reset_diag, restore_irqs,
    restore_timer_irqs, RESET_TAG_CMD,
};
use k2mcu_core::board::{BoardProfile, PIN_ADC_TEMPERATURE};
use k2mcu_core::McuHardware;

/// Lock-free single-producer / single-consumer power-of-two byte ring shared between `USART2` ISR & main.
pub struct SpscRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
}

unsafe impl<const N: usize> Sync for SpscRing<N> {}

impl<const N: usize> SpscRing<N> {
    pub const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0u8; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    #[inline]
    pub fn push(&self, byte: u8) -> bool {
        let mask = N - 1;
        let h = self.head.load(Ordering::Relaxed);
        let next = (h + 1) & mask;
        if next == self.tail.load(Ordering::Acquire) {
            return false;
        }
        unsafe {
            (*self.buf.get())[h] = byte;
        }
        self.head.store(next, Ordering::Release);
        true
    }

    #[inline]
    pub fn pop(&self) -> Option<u8> {
        let mask = N - 1;
        let t = self.tail.load(Ordering::Relaxed);
        if t == self.head.load(Ordering::Acquire) {
            return None;
        }
        let b = unsafe { (*self.buf.get())[t] };
        self.tail.store((t + 1) & mask, Ordering::Release);
        Some(b)
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.tail.load(Ordering::Relaxed) == self.head.load(Ordering::Acquire)
    }

    #[inline]
    pub fn free_space(&self) -> usize {
        let mask = N - 1;
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        let used = h.wrapping_sub(t) & mask;
        (N - 1) - used
    }
}

/// Global `USART2` ISR byte rings (touched ONLY by `USART2_IRQHandler` at priority `0x00` and
/// lock-free single-consumer/single-producer helpers in `Gd32F303Hal`).
pub struct Usart2Rings {
    pub rx: SpscRing<512>,
    pub tx: SpscRing<256>,
}

impl Usart2Rings {
    pub const fn new() -> Self {
        Self {
            rx: SpscRing::new(),
            tx: SpscRing::new(),
        }
    }
}

static G_USART2_RINGS: Usart2Rings = Usart2Rings::new();

/// Initialize `USART2` (`PA2` TX AF_PP 50 MHz, `PA3` RX floating, `230,400` 8N1, `RXNEIE`).
pub unsafe fn usart2_init() {
    // Enable USART2 clock on APB1 (bit 17).
    wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 17));
    // PA2 = AF_PP 50 MHz (0xB), PA3 = Input Floating (0x4).
    let pa = gpio_base(0);
    let ctl0 = rd32(pa + GPIO_CTL0_OFF) & !0x0000_FF00;
    wr32(pa + GPIO_CTL0_OFF, ctl0 | 0x0000_4B00);

    wr32(USART2_BASE + USART_CTL0_OFF, 0);
    wr32(USART2_BASE + USART_CTL1_OFF, 0);
    wr32(USART2_BASE + USART_CTL2_OFF, 0);
    wr32(USART2_BASE + USART_BAUD_OFF, 0x0104); // 60 MHz / 260 = 230,769 baud (+0.16%)
    wr32(
        USART2_BASE + USART_CTL0_OFF,
        USART_CTL0_UE | USART_CTL0_TE | USART_CTL0_RE | USART_CTL0_RXNEIE,
    );
}

/// `USART2` interrupt handler (priority `0x00`, highest — never touches `McuEngine`).
#[inline(always)]
pub unsafe fn usart2_irq_handler() {
    let mut stat = rd32(USART2_BASE + USART_STAT_OFF);
    while (stat & (USART_STAT_RXNE | USART_STAT_ORE)) != 0 {
        let byte = (rd32(USART2_BASE + USART_DATA_OFF) & 0xFF) as u8;
        let _ = G_USART2_RINGS.rx.push(byte);
        stat = rd32(USART2_BASE + USART_STAT_OFF);
    }
    let ctl0 = rd32(USART2_BASE + USART_CTL0_OFF);
    if (ctl0 & USART_CTL0_TXEIE) != 0 && (stat & USART_STAT_TXE) != 0 {
        if let Some(byte) = G_USART2_RINGS.tx.pop() {
            wr32(USART2_BASE + USART_DATA_OFF, byte as u32);
        } else {
            wr32(USART2_BASE + USART_CTL0_OFF, ctl0 & !USART_CTL0_TXEIE);
        }
    }
}

/// Bare-metal GD32F303 HAL parameterized by `ALLOW_USART3` so `k2mcu_main_gd32f303xe`
/// structurally dead-code-eliminates every `0x4000_4800` (`USART3`) register reference!
/// All fields are zero-initialized so static `McuEngine` instances live 100% in `.bss`.
pub struct Gd32F303Hal<const ALLOW_USART3: bool> {
    adc_initialized: bool,
    adc_busy: bool,
}

impl<const ALLOW_USART3: bool> Gd32F303Hal<ALLOW_USART3> {
    pub const fn new() -> Self {
        Self {
            adc_initialized: false,
            adc_busy: false,
        }
    }

    #[inline(always)]
    const fn profile() -> BoardProfile {
        if ALLOW_USART3 {
            BoardProfile::NozzleGd32f303xb
        } else {
            BoardProfile::MainGd32f303xe
        }
    }

    fn ensure_adc_init(&mut self) {
        if self.adc_initialized {
            return;
        }
        unsafe {
            // Enable ADC1 clock on APB2 (bit 9).
            wr32(RCU_APB2EN, rd32(RCU_APB2EN) | (1 << 9));
            wr32(ADC_CTL0, 0);
            // TSVREN (1 << 23) | EXTTRIG (1 << 20) | EXTSEL = SWSTART (0b111 << 17) | ADCON (1 << 0).
            wr32(ADC_CTL1, (1 << 23) | (1 << 20) | (7 << 17) | 1);
            // 239.5-cycle sample time (0b111) across all channels 0..=17 (`23.95 us` @ 10 MHz ADCCLK;
            // meets GD32F303 >= 17.1 us internal temperature sensor & 100k NTC source impedance specs).
            wr32(ADC_SAMPT0, 0x00FF_FFFF);
            wr32(ADC_SAMPT1, 0x3FFF_FFFF);
            wr32(ADC_RSQ0, 0); // 1 conversion in regular sequence
            // Wait ADC stabilization (`t_STAB >= 14 ADC cycles` -> ~5 us @ 120 MHz) before calibrating.
            let t0 = rd32(DWT_CYCCNT);
            while rd32(DWT_CYCCNT).wrapping_sub(t0) < 600 {}
            // Reset & run ADC calibration.
            wr32(ADC_CTL1, rd32(ADC_CTL1) | (1 << 3)); // RSTCLB
            while (rd32(ADC_CTL1) & (1 << 3)) != 0 {}
            wr32(ADC_CTL1, rd32(ADC_CTL1) | (1 << 2)); // CLB
            while (rd32(ADC_CTL1) & (1 << 2)) != 0 {}
        }
        self.adc_busy = false;
        self.adc_initialized = true;
    }

    fn configure_gpio_mode(pin: u8, mode4: u32) {
        let port = pin >> 4;
        let bit = pin & 0x0F;
        let base = gpio_base(port);
        let ctl_reg = if bit < 8 {
            base + GPIO_CTL0_OFF
        } else {
            base + GPIO_CTL1_OFF
        };
        let shift = ((bit & 7) as u32) * 4;
        unsafe {
            let v = rd32(ctl_reg) & !(0xFu32 << shift);
            wr32(ctl_reg, v | ((mode4 & 0xF) << shift));
        }
    }
}

impl<const ALLOW_USART3: bool> McuHardware for Gd32F303Hal<ALLOW_USART3> {
    #[inline(always)]
    fn clock_ticks(&self) -> u32 {
        unsafe { rd32(DWT_CYCCNT) }
    }

    #[inline(always)]
    fn wait_until(&mut self, deadline: u32) {
        while k2mcu_core::hal::time_is_before(self.clock_ticks(), deadline) {}
    }

    #[inline(always)]
    fn cpu_idle(&mut self) {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        unsafe {
            let pm = disable_irqs();
            if G_USART2_RINGS.rx.is_empty() {
                core::arch::asm!("dsb sy", "wfi", options(nomem, nostack));
            }
            restore_irqs(pm);
        }
    }

    #[inline(always)]
    fn set_next_timer(&mut self, waketime: u32) {
        let now = self.clock_ticks();
        let diff = waketime.wrapping_sub(now) as i32;
        let ticks: u32 = if diff <= 96 {
            96
        } else if diff > 0x00FF_FFFF {
            0x00FF_FFFF
        } else {
            diff as u32
        };
        unsafe {
            wr32(SYSTICK_CTRL, 0x04); // Stop while reloading
            wr32(SYSTICK_LOAD, ticks);
            wr32(SYSTICK_VAL, 0);
            wr32(SYSTICK_CTRL, 0x07); // CLKSOURCE | TICKINT | ENABLE
        }
    }

    #[inline(always)]
    fn disable_irqs(&mut self) -> u32 {
        mask_timer_irqs()
    }

    #[inline(always)]
    fn restore_irqs(&mut self, primask: u32) {
        restore_timer_irqs(primask)
    }

    #[inline(always)]
    fn watchdog_feed(&mut self) {
        unsafe {
            wr32(IWDG_CTL, 0xAAAA);
        }
    }

    fn system_reset(&mut self) -> ! {
        unsafe { fault_cutoff_and_reset_tagged(Self::profile(), RESET_TAG_CMD) }
    }

    fn gpio_config_output(&mut self, pin: u8, high: bool) {
        let pm = mask_timer_irqs();
        self.gpio_write(pin, high);
        Self::configure_gpio_mode(pin, 0x3); // 50 MHz Push-Pull Output
        restore_timer_irqs(pm);
    }

    fn gpio_config_input(&mut self, pin: u8, pull_up: i8) {
        let pm = mask_timer_irqs();
        if pull_up == 0 {
            Self::configure_gpio_mode(pin, 0x4); // Floating input
        } else {
            self.gpio_write(pin, pull_up > 0);
            Self::configure_gpio_mode(pin, 0x8); // Input with pull-up/pull-down
        }
        restore_timer_irqs(pm);
    }

    #[inline(always)]
    fn gpio_write(&mut self, pin: u8, high: bool) {
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe {
            if high {
                wr32(base + GPIO_BOP_OFF, mask);
            } else {
                wr32(base + GPIO_BC_OFF, mask);
            }
        }
    }

    #[inline(always)]
    fn gpio_toggle(&mut self, pin: u8) {
        let pm = mask_timer_irqs();
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe {
            if (rd32(base + GPIO_OCTL_OFF) & mask) != 0 {
                wr32(base + GPIO_BC_OFF, mask);
            } else {
                wr32(base + GPIO_BOP_OFF, mask);
            }
        }
        restore_timer_irqs(pm);
    }

    #[inline(always)]
    fn gpio_read_input(&self, pin: u8) -> bool {
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe { (rd32(base + GPIO_ISTAT_OFF) & mask) != 0 }
    }

    #[inline(always)]
    fn gpio_read_output(&self, pin: u8) -> bool {
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe { (rd32(base + GPIO_OCTL_OFF) & mask) != 0 }
    }

    fn adc_setup(&mut self, pin: u8) -> bool {
        let Some(_ch) = Self::profile().adc_channel(pin) else {
            return false;
        };
        self.ensure_adc_init();
        if pin == PIN_ADC_TEMPERATURE {
            unsafe {
                wr32(ADC_CTL1, rd32(ADC_CTL1) | (1 << 23)); // TSVREN
            }
        } else {
            Self::configure_gpio_mode(pin, 0x0); // Analog input mode
        }
        true
    }

    fn adc_start_sample(&mut self, pin: u8) -> bool {
        if self.adc_busy {
            return false;
        }
        let Some(ch) = Self::profile().adc_channel(pin) else {
            return false;
        };
        self.ensure_adc_init();
        unsafe {
            wr32(ADC_RSQ2, (ch as u32) & 0x1F);
            let mut ctl1 = rd32(ADC_CTL1) | (1 << 22); // SWSTART
            if ch == 16 {
                ctl1 |= 1 << 23;
            }
            wr32(ADC_CTL1, ctl1);
        }
        self.adc_busy = true;
        true
    }

    fn adc_poll_sample(&mut self) -> Option<u16> {
        unsafe {
            if (rd32(ADC_STAT) & 0x02) != 0 {
                let val = (rd32(ADC_RDATA) & 0x0FFF) as u16;
                self.adc_busy = false;
                Some(val)
            } else {
                None
            }
        }
    }

    fn serial_tx_push(&mut self, bytes: &[u8]) -> bool {
        // Mask SysTick (`0x20`) so `on_timer_isr -> trigger_shutdown` can never race main on `tx`,
        // while keeping `USART2` (`0x00`) unmasked to keep draining TX while waiting for space!
        let bp = mask_timer_irqs();
        let t0 = self.clock_ticks();
        while G_USART2_RINGS.tx.free_space() < bytes.len() {
            if self.clock_ticks().wrapping_sub(t0) > 360_000 {
                restore_timer_irqs(bp);
                return false;
            }
        }
        let mut all_ok = true;
        for &b in bytes {
            if !G_USART2_RINGS.tx.push(b) {
                all_ok = false;
                break;
            }
        }
        if !G_USART2_RINGS.tx.is_empty() {
            let pm = disable_irqs();
            unsafe {
                let ctl0 = rd32(USART2_BASE + USART_CTL0_OFF);
                wr32(USART2_BASE + USART_CTL0_OFF, ctl0 | USART_CTL0_TXEIE);
            }
            restore_irqs(pm);
        }
        restore_timer_irqs(bp);
        all_ok
    }

    #[inline(always)]
    fn serial_rx_pop(&mut self) -> Option<u8> {
        G_USART2_RINGS.rx.pop()
    }

    fn aux_uart_enable(&mut self, baud: u32) {
        if !ALLOW_USART3 {
            return;
        }
        unsafe {
            // Enable USART3 clock on APB1 (bit 18).
            wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 18));
            // PB10 = AF_PP 50 MHz (0xB), PB11 = Input Floating (0x4).
            let pb = gpio_base(1);
            let ctl1 = rd32(pb + GPIO_CTL1_OFF) & !0x0000_FF00;
            wr32(pb + GPIO_CTL1_OFF, ctl1 | 0x0000_4B00);

            wr32(USART3_BASE + USART_CTL0_OFF, 0);
            wr32(USART3_BASE + USART_CTL1_OFF, 0);
            wr32(USART3_BASE + USART_CTL2_OFF, 0);
            let brr = (60_000_000u32 + baud / 2) / baud.max(9600);
            wr32(USART3_BASE + USART_BAUD_OFF, brr);
            wr32(
                USART3_BASE + USART_CTL0_OFF,
                USART_CTL0_UE | USART_CTL0_TE | USART_CTL0_RE,
            );
        }
    }

    #[inline(always)]
    fn aux_uart_tx_ready(&self) -> bool {
        if !ALLOW_USART3 {
            return false;
        }
        unsafe { (rd32(USART3_BASE + USART_STAT_OFF) & USART_STAT_TXE) != 0 }
    }

    #[inline(always)]
    fn aux_uart_tx_complete(&self) -> bool {
        if !ALLOW_USART3 {
            return true;
        }
        unsafe { (rd32(USART3_BASE + USART_STAT_OFF) & USART_STAT_TC) != 0 }
    }

    #[inline(always)]
    fn aux_uart_write_byte(&mut self, byte: u8) {
        if !ALLOW_USART3 {
            return;
        }
        unsafe {
            wr32(USART3_BASE + USART_DATA_OFF, byte as u32);
        }
    }

    #[inline(always)]
    fn aux_uart_read_byte(&mut self) -> Option<u8> {
        if !ALLOW_USART3 {
            return None;
        }
        unsafe {
            let stat = rd32(USART3_BASE + USART_STAT_OFF);
            if (stat & (USART_STAT_RXNE | USART_STAT_ORE)) != 0 {
                Some((rd32(USART3_BASE + USART_DATA_OFF) & 0xFF) as u8)
            } else {
                None
            }
        }
    }

    fn debug_read_diag(&self, addr: u32) -> u32 {
        read_reset_diag(addr)
    }
}
