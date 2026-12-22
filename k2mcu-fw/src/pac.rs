//! Minimal GD32F303 / ARM Cortex-M4 MMIO register definitions (`ZERO` `0x4002_2xxx` FMC access!).

// ARM Cortex-M4 Core Peripherals
pub const DWT_BASE: usize = 0xE000_1000;
pub const DWT_CTRL: usize = DWT_BASE;
pub const DWT_CYCCNT: usize = DWT_BASE + 0x04;

pub const SYSTICK_BASE: usize = 0xE000_E010;
pub const SYSTICK_CTRL: usize = SYSTICK_BASE;
pub const SYSTICK_LOAD: usize = SYSTICK_BASE + 0x04;
pub const SYSTICK_VAL: usize = SYSTICK_BASE + 0x08;

pub const NVIC_BASE: usize = 0xE000_E100;
pub const NVIC_ISER: usize = NVIC_BASE;
pub const NVIC_ICER: usize = NVIC_BASE + 0x80;
pub const NVIC_ICPR: usize = NVIC_BASE + 0x180;
pub const NVIC_IP: usize = NVIC_BASE + 0x300;

pub const EXTI3_IRQN: usize = 9; // Vector 25: PA3 (USART2_RX) WFI start-bit wakeup
pub const DMA0_CH5_IRQN: usize = 16; // Vector 32: USART1_RX (pac USART2_RX) DMA
pub const DMA0_CH6_IRQN: usize = 17; // Vector 33: USART1_TX (pac USART2_TX) DMA
pub const EXTI9_5_IRQN: usize = 23; // Vector 39: PC6 tach / PC7 PRTouch
pub const TIMER1_IRQN: usize = 28; // Vector 44: 120 MHz free-running stepper compare
pub const USART2_IRQN: usize = 38; // Vector 54: GD32 USART1 (host Klipper link)
pub const USART3_IRQN: usize = 39; // Vector 55: GD32 USART2 (noz0 022 RS485 ONLY)
pub const EXTI15_10_IRQN: usize = 40; // Vector 56: PA12/PC13 tach / PB14 CS1237 DRDY

pub const SCB_BASE: usize = 0xE000_ED00;
pub const SCB_ICSR: usize = SCB_BASE + 0x04;
pub const SCB_VTOR: usize = SCB_BASE + 0x08;
pub const SCB_AIRCR: usize = SCB_BASE + 0x0C;
pub const SCB_SHPR: usize = SCB_BASE + 0x18;
pub const SCB_CFSR: usize = SCB_BASE + 0x28;
pub const SCB_HFSR: usize = SCB_BASE + 0x2C;

pub const COREDEBUG_DEMCR: usize = 0xE000_EDFC;

// GD32F303 RCU (Reset and Clock Unit)
pub const RCU_BASE: usize = 0x4002_1000;
pub const RCU_CTL: usize = RCU_BASE;
pub const RCU_CFG0: usize = RCU_BASE + 0x04;
pub const RCU_AHBEN: usize = RCU_BASE + 0x14;
pub const RCU_APB2EN: usize = RCU_BASE + 0x18;
pub const RCU_APB1EN: usize = RCU_BASE + 0x1C;
pub const RCU_RSTSCK: usize = RCU_BASE + 0x24;

// GD32F303 DMA0 (7 channels, AHB `RCU_AHBEN` bit 0)
// UM Table 10-3: Ch5 = USART1_RX (host), Ch6 = USART1_TX (host).
pub const DMA0_BASE: usize = 0x4002_0000;
pub const DMA0_INTF: usize = DMA0_BASE + 0x00;
pub const DMA0_INTC: usize = DMA0_BASE + 0x04;

pub const DMA_CTL_CHEN: u32 = 1 << 0;
pub const DMA_CTL_FTFIE: u32 = 1 << 1;
pub const DMA_CTL_HTFIE: u32 = 1 << 2;
pub const DMA_CTL_DIR_M2P: u32 = 1 << 4;
pub const DMA_CTL_CMEN: u32 = 1 << 5;
pub const DMA_CTL_MNAGA: u32 = 1 << 7;
pub const DMA_CTL_PRIO_MED: u32 = 1 << 12;
pub const DMA_CTL_PRIO_HIGH: u32 = 2 << 12;

pub const DMA_INTC_GIFC5: u32 = 1 << 20;
pub const DMA_INTC_GIFC6: u32 = 1 << 24;

#[inline(always)]
pub const fn dma0_ch_ctl(ch: usize) -> usize {
    DMA0_BASE + 0x08 + 0x14 * ch
}
#[inline(always)]
pub const fn dma0_ch_cnt(ch: usize) -> usize {
    DMA0_BASE + 0x0C + 0x14 * ch
}
#[inline(always)]
pub const fn dma0_ch_paddr(ch: usize) -> usize {
    DMA0_BASE + 0x10 + 0x14 * ch
}
#[inline(always)]
pub const fn dma0_ch_maddr(ch: usize) -> usize {
    DMA0_BASE + 0x14 + 0x14 * ch
}

// GD32F303 PMU (Power Management Unit — High-Drive required for 120 MHz)
pub const PMU_BASE: usize = 0x4000_7000;
pub const PMU_CTL: usize = PMU_BASE;
pub const PMU_CS: usize = PMU_BASE + 0x04;

// GD32F303 AFIO (Alternate Function I/O)
pub const AFIO_BASE: usize = 0x4001_0000;
pub const AFIO_PCF0: usize = AFIO_BASE + 0x04;
pub const AFIO_EXTISS0: usize = AFIO_BASE + 0x08;

// GD32F303 EXTI (External Interrupt / Event Controller)
pub const EXTI_BASE: usize = 0x4001_0400;
pub const EXTI_INTEN: usize = EXTI_BASE + 0x00;
pub const EXTI_RTEN: usize = EXTI_BASE + 0x08;
pub const EXTI_FTEN: usize = EXTI_BASE + 0x0C;
pub const EXTI_PD: usize = EXTI_BASE + 0x14;

// GD32F303 GPIOA..GPIOD (120 MHz APB2!)
pub const GPIOA_BASE: usize = 0x4001_0800;
pub const GPIO_STRIDE: usize = 0x0400;
pub const GPIO_CTL0_OFF: usize = 0x00;
pub const GPIO_CTL1_OFF: usize = 0x04;
pub const GPIO_ISTAT_OFF: usize = 0x08;
pub const GPIO_OCTL_OFF: usize = 0x0C;
pub const GPIO_BOP_OFF: usize = 0x10;
pub const GPIO_BC_OFF: usize = 0x14;

// GD32F303 TIMER1 (16-bit general timer @ 120 MHz CK_TIMER1 = 2 * APB1, APB1EN bit 0)
pub const TIMER1_BASE: usize = 0x4000_0000;
pub const TIMER1_CTL0: usize = TIMER1_BASE + 0x00;
pub const TIMER1_DMAINTEN: usize = TIMER1_BASE + 0x0C;
pub const TIMER1_INTF: usize = TIMER1_BASE + 0x10;
pub const TIMER1_SWEVG: usize = TIMER1_BASE + 0x14;
pub const TIMER1_CNT: usize = TIMER1_BASE + 0x24;
pub const TIMER1_PSC: usize = TIMER1_BASE + 0x28;
pub const TIMER1_CAR: usize = TIMER1_BASE + 0x2C;
pub const TIMER1_CH0CV: usize = TIMER1_BASE + 0x34;

// Hardware PWM Timers (all clocked @ 120 MHz: TIMER0 on APB2, TIMER2/3/4 on 2 * APB1)
pub const TIMER0_BASE: usize = 0x4001_2C00; // APB2EN bit 11 (advanced: requires CCHP.POEN)
pub const TIMER2_BASE: usize = 0x4000_0400; // APB1EN bit 1
pub const TIMER3_BASE: usize = 0x4000_0800; // APB1EN bit 2
pub const TIMER4_BASE: usize = 0x4000_0C00; // APB1EN bit 3 (mcu0 GD32F303RET6)

pub const TIMER_CTL0_OFF: usize = 0x00;
pub const TIMER_SWEVG_OFF: usize = 0x14;
pub const TIMER_CHCTL0_OFF: usize = 0x18;
pub const TIMER_CHCTL1_OFF: usize = 0x1C;
pub const TIMER_CHCTL2_OFF: usize = 0x20;
pub const TIMER_CNT_OFF: usize = 0x24;
pub const TIMER_PSC_OFF: usize = 0x28;
pub const TIMER_CAR_OFF: usize = 0x2C;
pub const TIMER_CH0CV_OFF: usize = 0x34;
pub const TIMER_CCHP_OFF: usize = 0x44; // TIMER0 only

pub const TIMER_CTL0_CEN: u32 = 1 << 0;
pub const TIMER_CTL0_ARSE: u32 = 1 << 7;
pub const TIMER_DMAINTEN_CH0IE: u32 = 1 << 1;
pub const TIMER_SWEVG_UPG: u32 = 1 << 0;
pub const TIMER_SWEVG_CH0G: u32 = 1 << 1;
pub const TIMER_CCHP_POEN: u32 = 1 << 15;

// GD32F303 SPI0 (APB2 120 MHz, APB2EN bit 12; default pins PA5=SCK, PA6=MISO, PA7=MOSI)
pub const SPI0_BASE: usize = 0x4001_3000;
pub const SPI0_CTL0: usize = SPI0_BASE + 0x00;
pub const SPI0_CTL1: usize = SPI0_BASE + 0x04;
pub const SPI0_STAT: usize = SPI0_BASE + 0x08;
pub const SPI0_DATA: usize = SPI0_BASE + 0x0C;

pub const SPI_STAT_RBNE: u32 = 1 << 0;
pub const SPI_STAT_TBE: u32 = 1 << 1;
pub const SPI_STAT_TRANS: u32 = 1 << 7;

// GD32F303 USART2 (Host Klipper Link, PA2/PA3) & USART3 (Aux RS485, PB10/PB11, noz0 only)
pub const USART2_BASE: usize = 0x4000_4400;
pub const USART3_BASE: usize = 0x4000_4800;
pub const USART_STAT_OFF: usize = 0x00;
pub const USART_DATA_OFF: usize = 0x04;
pub const USART_BAUD_OFF: usize = 0x08;
pub const USART_CTL0_OFF: usize = 0x0C;
pub const USART_CTL1_OFF: usize = 0x10;
pub const USART_CTL2_OFF: usize = 0x14;

pub const USART_STAT_ORE: u32 = 1 << 3;
pub const USART_STAT_IDLE: u32 = 1 << 4;
pub const USART_STAT_RXNE: u32 = 1 << 5;
pub const USART_STAT_TC: u32 = 1 << 6;
pub const USART_STAT_TXE: u32 = 1 << 7;

pub const USART_CTL0_RE: u32 = 1 << 2;
pub const USART_CTL0_TE: u32 = 1 << 3;
pub const USART_CTL0_IDLEIE: u32 = 1 << 4;
pub const USART_CTL0_RXNEIE: u32 = 1 << 5;
pub const USART_CTL0_TXEIE: u32 = 1 << 7;
pub const USART_CTL0_UE: u32 = 1 << 13;

pub const USART_CTL2_DENR: u32 = 1 << 6;
pub const USART_CTL2_DENT: u32 = 1 << 7;

// GD32F303 ADC1 (Single-conversion software trigger, 10 MHz ADCCLK = APB2 / 12)
pub const ADC1_BASE: usize = 0x4001_2400;
pub const ADC_STAT: usize = ADC1_BASE;
pub const ADC_CTL0: usize = ADC1_BASE + 0x04;
pub const ADC_CTL1: usize = ADC1_BASE + 0x08;
pub const ADC_SAMPT0: usize = ADC1_BASE + 0x0C;
pub const ADC_SAMPT1: usize = ADC1_BASE + 0x10;
pub const ADC_RSQ0: usize = ADC1_BASE + 0x2C;
pub const ADC_RSQ2: usize = ADC1_BASE + 0x34;
pub const ADC_RDATA: usize = ADC1_BASE + 0x4C;

// GD32F303 IWDG (500 ms Watchdog)
pub const IWDG_BASE: usize = 0x4000_3000;
pub const IWDG_CTL: usize = IWDG_BASE;
pub const IWDG_PSC: usize = IWDG_BASE + 0x04;
pub const IWDG_RLD: usize = IWDG_BASE + 0x08;
pub const IWDG_STAT: usize = IWDG_BASE + 0x0C;

#[inline(always)]
pub unsafe fn rd32(addr: usize) -> u32 {
    core::ptr::read_volatile(addr as *const u32)
}

#[inline(always)]
pub unsafe fn wr32(addr: usize, val: u32) {
    core::ptr::write_volatile(addr as *mut u32, val);
}

#[inline(always)]
pub unsafe fn wr8(addr: usize, val: u8) {
    core::ptr::write_volatile(addr as *mut u8, val);
}

#[inline(always)]
pub const fn gpio_base(port: u8) -> usize {
    GPIOA_BASE + (port as usize) * GPIO_STRIDE
}

/// Stateless immediate GPIO push-pull write used by early boot & fault/panic traps.
#[inline(always)]
pub unsafe fn gpio_force_output(pin: u8, high: bool) {
    let port = pin >> 4;
    let bit = pin & 0x0F;
    let base = gpio_base(port);
    // Ensure port clock is enabled (`RCU_APB2EN` bits 2..=5 for PA..PD).
    let apb2 = rd32(RCU_APB2EN);
    let bit_en = 1u32 << (2 + port as u32);
    if (apb2 & bit_en) == 0 {
        wr32(RCU_APB2EN, apb2 | bit_en);
    }
    // Pre-load output level BEFORE enabling output driver (glitch-free!).
    if high {
        wr32(base + GPIO_BOP_OFF, 1u32 << bit);
    } else {
        wr32(base + GPIO_BC_OFF, 1u32 << bit);
    }
    let ctl_reg = if bit < 8 {
        base + GPIO_CTL0_OFF
    } else {
        base + GPIO_CTL1_OFF
    };
    let shift = ((bit & 7) as u32) * 4;
    let v = rd32(ctl_reg) & !(0xFu32 << shift);
    wr32(ctl_reg, v | (0x3u32 << shift)); // 50 MHz Push-Pull Output
}
