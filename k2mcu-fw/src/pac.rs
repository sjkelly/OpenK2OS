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
pub const USART2_IRQN: usize = 38;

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
pub const RCU_APB2EN: usize = RCU_BASE + 0x18;
pub const RCU_APB1EN: usize = RCU_BASE + 0x1C;
pub const RCU_RSTSCK: usize = RCU_BASE + 0x24;

// GD32F303 PMU (Power Management Unit — High-Drive required for 120 MHz)
pub const PMU_BASE: usize = 0x4000_7000;
pub const PMU_CTL: usize = PMU_BASE;
pub const PMU_CS: usize = PMU_BASE + 0x04;

// GD32F303 AFIO (Alternate Function I/O)
pub const AFIO_BASE: usize = 0x4001_0000;
pub const AFIO_PCF0: usize = AFIO_BASE + 0x04;

// GD32F303 GPIOA..GPIOD
pub const GPIOA_BASE: usize = 0x4001_0800;
pub const GPIO_STRIDE: usize = 0x0400;
pub const GPIO_CTL0_OFF: usize = 0x00;
pub const GPIO_CTL1_OFF: usize = 0x04;
pub const GPIO_ISTAT_OFF: usize = 0x08;
pub const GPIO_OCTL_OFF: usize = 0x0C;
pub const GPIO_BOP_OFF: usize = 0x10;
pub const GPIO_BC_OFF: usize = 0x14;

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
pub const USART_STAT_RXNE: u32 = 1 << 5;
pub const USART_STAT_TC: u32 = 1 << 6;
pub const USART_STAT_TXE: u32 = 1 << 7;

pub const USART_CTL0_RE: u32 = 1 << 2;
pub const USART_CTL0_TE: u32 = 1 << 3;
pub const USART_CTL0_RXNEIE: u32 = 1 << 5;
pub const USART_CTL0_TXEIE: u32 = 1 << 7;
pub const USART_CTL0_UE: u32 = 1 << 13;

// GD32F303 ADC1 (Single-conversion software trigger, 10 MHz ADCCLK)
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
