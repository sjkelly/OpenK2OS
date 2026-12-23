//! WCH `CH32V003` (`QingKe V2A`) minimal Peripheral Access Constants.

pub const TIM2_BASE: u32 = 0x4000_0000;
pub const IWDG_BASE: u32 = 0x4000_3000;
pub const AFIO_BASE: u32 = 0x4001_0000;
pub const GPIOC_BASE: u32 = 0x4001_1000;
pub const GPIOD_BASE: u32 = 0x4001_1400;
pub const USART1_BASE: u32 = 0x4001_3800;
pub const DMA1_BASE: u32 = 0x4002_0000;
pub const RCC_BASE: u32 = 0x4002_1000;
pub const FLASH_BASE: u32 = 0x4002_2000;
pub const PFIC_BASE: u32 = 0xE000_E000;
pub const STK_BASE: u32 = 0xE000_F000;

// RCC offsets
pub const RCC_CTLR: u32 = RCC_BASE + 0x00;
pub const RCC_CFGR0: u32 = RCC_BASE + 0x04;
pub const RCC_AHBPCENR: u32 = RCC_BASE + 0x14;
pub const RCC_APB2PCENR: u32 = RCC_BASE + 0x18;
pub const RCC_APB1PCENR: u32 = RCC_BASE + 0x1C;

pub const RCC_AHB_DMA1EN: u32 = 1 << 0;
pub const RCC_AHB_SRAMEN: u32 = 1 << 2;

pub const RCC_CTLR_HSION: u32 = 1 << 0;
pub const RCC_CTLR_HSIRDY: u32 = 1 << 1;
pub const RCC_CTLR_HSEON: u32 = 1 << 16;
pub const RCC_CTLR_HSERDY: u32 = 1 << 17;
pub const RCC_CTLR_PLLON: u32 = 1 << 24;
pub const RCC_CTLR_PLLRDY: u32 = 1 << 25;

pub const RCC_APB2_AFIOEN: u32 = 1 << 0;
pub const RCC_APB2_IOPCEN: u32 = 1 << 4;
pub const RCC_APB2_IOPDEN: u32 = 1 << 5;
pub const RCC_APB2_USART1EN: u32 = 1 << 14;
pub const RCC_APB1_TIM2EN: u32 = 1 << 0;

// AFIO offsets
pub const AFIO_PCFR1: u32 = AFIO_BASE + 0x04;
pub const AFIO_PCFR1_PA12_RM: u32 = 1 << 15;
pub const AFIO_PCFR1_USART1_FULL_RM: u32 = (1 << 21) | (1 << 2);

// GPIO offsets
pub const GPIO_CFGLR_OFF: u32 = 0x00;
pub const GPIO_INDR_OFF: u32 = 0x08;
pub const GPIO_OUTDR_OFF: u32 = 0x0C;
pub const GPIO_BSHR_OFF: u32 = 0x10;
pub const GPIO_BCR_OFF: u32 = 0x14;

// GPIO CFGLR 4-bit modes
pub const GPIO_MODE_IN_FLOATING: u32 = 0x4;
pub const GPIO_MODE_IN_PUPD: u32 = 0x8;
pub const GPIO_MODE_OUT_PP_50MHZ: u32 = 0x3;
pub const GPIO_MODE_AF_PP_50MHZ: u32 = 0xB;

// USART1 offsets
pub const USART1_STATR: u32 = USART1_BASE + 0x00;
pub const USART1_DATAR: u32 = USART1_BASE + 0x04;
pub const USART1_BRR: u32 = USART1_BASE + 0x08;
pub const USART1_CTLR1: u32 = USART1_BASE + 0x0C;
pub const USART1_CTLR2: u32 = USART1_BASE + 0x10;
pub const USART1_CTLR3: u32 = USART1_BASE + 0x14;

pub const USART_STATR_ERR_MASK: u32 = 0x0F; // PE | FE | NE | ORE
pub const USART_STATR_ORE: u32 = 1 << 3;
pub const USART_STATR_RXNE: u32 = 1 << 5;
pub const USART_STATR_TC: u32 = 1 << 6;
pub const USART_STATR_TXE: u32 = 1 << 7;
pub const USART_CTLR1_RE: u32 = 1 << 2;
pub const USART_CTLR1_TE: u32 = 1 << 3;
pub const USART_CTLR1_RXNEIE: u32 = 1 << 5;
pub const USART_CTLR1_UE: u32 = 1 << 13;
pub const USART_CTLR3_DMAR: u32 = 1 << 6;

/// `USART1` `BRR` divisors at `48.000 MHz` PCLK:
/// - `230,400`: `208` (`0x00D0`, `+0.16%`)
/// - `625,000`: `77` (`0x004D`, `-0.26%`)
/// - `1,250,000`: `38` (`0x0026`, `+1.05%`)
pub const USART1_BRR_230400: u32 = 0x00D0;
pub const USART1_BRR_625000: u32 = 0x004D;
pub const USART1_BRR_1250000: u32 = 0x0026;

// DMA1 Channel 5 (`USART1_RX` per CH32V003RM Table 8-2): `DMA1_BASE + 0x08 + 4 * 20 = 0x4002_0058`
pub const DMA1_CH5_BASE: u32 = DMA1_BASE + 0x08 + 4 * 20;
pub const DMA1_CH5_CFGR: u32 = DMA1_CH5_BASE + 0x00;
pub const DMA1_CH5_CNTR: u32 = DMA1_CH5_BASE + 0x04;
pub const DMA1_CH5_PADDR: u32 = DMA1_CH5_BASE + 0x08;
pub const DMA1_CH5_MADDR: u32 = DMA1_CH5_BASE + 0x0C;
/// `EN=1 | CIRC=1 (bit 5) | MINC=1 (bit 7) | PL=High (bits 13:12 = 10)`
pub const DMA_CFGR_CIRCULAR_RX_HIGH: u32 = (1 << 0) | (1 << 5) | (1 << 7) | (0b10 << 12);

// TIM2 offsets
pub const TIM2_CTLR1: u32 = TIM2_BASE + 0x00;
pub const TIM2_DMAINTENR: u32 = TIM2_BASE + 0x0C;
pub const TIM2_INTFR: u32 = TIM2_BASE + 0x10;
pub const TIM2_SWEVGR: u32 = TIM2_BASE + 0x14;
pub const TIM2_CNT: u32 = TIM2_BASE + 0x24;
pub const TIM2_PSC: u32 = TIM2_BASE + 0x28;
pub const TIM2_ATRLR: u32 = TIM2_BASE + 0x2C;

// IWDG offsets (~128 kHz LSI on CH32V003)
pub const IWDG_CTLR: u32 = IWDG_BASE + 0x00;
pub const IWDG_PSCR: u32 = IWDG_BASE + 0x04;
pub const IWDG_RLDR: u32 = IWDG_BASE + 0x08;
pub const IWDG_STATR: u32 = IWDG_BASE + 0x0C;
pub const IWDG_KEY_UNLOCK: u32 = 0x5555;
pub const IWDG_KEY_RELOAD: u32 = 0xAAAA;
pub const IWDG_KEY_ENABLE: u32 = 0xCCCC;

// FLASH offsets (ONLY 0x0800_3C00 64-byte calibration page may ever be erased/written!)
pub const FLASH_ACTLR: u32 = FLASH_BASE + 0x00;
pub const FLASH_KEYR: u32 = FLASH_BASE + 0x04;
pub const FLASH_STATR: u32 = FLASH_BASE + 0x0C;
pub const FLASH_CTLR: u32 = FLASH_BASE + 0x10;
pub const FLASH_ADDR: u32 = FLASH_BASE + 0x14;
pub const FLASH_MODEKEYR: u32 = FLASH_BASE + 0x24;

pub const FLASH_KEY1: u32 = 0x4567_0123;
pub const FLASH_KEY2: u32 = 0xCDEF_89AB;
pub const FLASH_STATR_BSY: u32 = 1 << 0;
pub const FLASH_STATR_CLEAR_MASK: u32 = 0x31;
pub const FLASH_CTLR_PG: u32 = 1 << 0;
pub const FLASH_CTLR_STRT: u32 = 1 << 6;
pub const FLASH_CTLR_LOCK: u32 = 1 << 7;
pub const FLASH_CTLR_FLOCK: u32 = 1 << 15;
pub const FLASH_CTLR_PAGE_ER: u32 = 1 << 17;

// PFIC offsets (QingKe V2A)
pub const PFIC_CFGR: u32 = PFIC_BASE + 0x048;
pub const PFIC_IENR1: u32 = PFIC_BASE + 0x100;
pub const PFIC_IENR2: u32 = PFIC_BASE + 0x104;
pub const PFIC_IRER1: u32 = PFIC_BASE + 0x180;
pub const PFIC_IRER2: u32 = PFIC_BASE + 0x184;
pub const PFIC_IPRR1: u32 = PFIC_BASE + 0x280;
pub const PFIC_IPRR2: u32 = PFIC_BASE + 0x284;
pub const PFIC_IPRIOR: u32 = PFIC_BASE + 0x400;
pub const PFIC_SCTLR: u32 = PFIC_BASE + 0xD10;

pub const PFIC_CFGR_SYSRESET: u32 = 0xBEEF_0080;
pub const IRQ_USART1: usize = 32;
pub const IRQ_TIM2: usize = 38;

// STK (32-bit SysTick on CH32V003)
pub const STK_CTLR: u32 = STK_BASE + 0x00;
pub const STK_SR: u32 = STK_BASE + 0x04;
pub const STK_CNTL: u32 = STK_BASE + 0x08;
pub const STK_CMPLR: u32 = STK_BASE + 0x10;

#[inline(always)]
pub unsafe fn rd32(addr: u32) -> u32 {
    core::ptr::read_volatile(addr as usize as *const u32)
}

#[inline(always)]
pub unsafe fn wr32(addr: u32, val: u32) {
    core::ptr::write_volatile(addr as usize as *mut u32, val);
}

#[inline(always)]
pub unsafe fn wr16(addr: u32, val: u16) {
    core::ptr::write_volatile(addr as usize as *mut u16, val);
}

#[inline(always)]
pub unsafe fn rd8(addr: u32) -> u8 {
    core::ptr::read_volatile(addr as usize as *const u8)
}

#[inline(always)]
pub unsafe fn wr8(addr: u32, val: u8) {
    core::ptr::write_volatile(addr as usize as *mut u8, val);
}
