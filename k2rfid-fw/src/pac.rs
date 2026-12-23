//! GigaDevice `GD32E230` (`ARM Cortex-M23`) minimal Peripheral Access Constants.
//!
//! Safety note: Only `FMC_WS` (`0x4002_2000`, read wait-state control for 72 MHz) is referenced;
//! zero Flash unlock/erase/program registers (`0x4002_2004..0x4002_2020`) exist in this crate.

pub const TIMER2_BASE: u32 = 0x4000_0400;
pub const TIMER5_BASE: u32 = 0x4000_1000;
pub const FWDGT_BASE: u32 = 0x4000_3000;
pub const USART0_BASE: u32 = 0x4001_3800;
pub const DMA_BASE: u32 = 0x4002_0000;
pub const RCU_BASE: u32 = 0x4002_1000;
pub const FMC_WS: u32 = 0x4002_2000;
pub const GPIOA_BASE: u32 = 0x4800_0000;

// RCU registers
pub const RCU_CTL: u32 = RCU_BASE + 0x00;
pub const RCU_CFG0: u32 = RCU_BASE + 0x04;
pub const RCU_AHBEN: u32 = RCU_BASE + 0x14;
pub const RCU_APB2EN: u32 = RCU_BASE + 0x18;
pub const RCU_APB1EN: u32 = RCU_BASE + 0x1C;

pub const RCU_CTL_IRC8MEN: u32 = 1 << 0;
pub const RCU_CTL_IRC8MSTB: u32 = 1 << 1;
pub const RCU_CTL_HXTALEN: u32 = 1 << 16;
pub const RCU_CTL_HXTALSTB: u32 = 1 << 17;
pub const RCU_CTL_PLLEN: u32 = 1 << 24;
pub const RCU_CTL_PLLSTB: u32 = 1 << 25;

pub const RCU_AHB_DMAEN: u32 = 1 << 0;
pub const RCU_AHB_PAEN: u32 = 1 << 17;
pub const RCU_APB2_USART0EN: u32 = 1 << 14;
pub const RCU_APB1_TIMER2EN: u32 = 1 << 1;
pub const RCU_APB1_TIMER5EN: u32 = 1 << 4;

// GPIOA (AHB2 0x4800_0000) registers
pub const GPIOA_CTL: u32 = GPIOA_BASE + 0x00;
pub const GPIOA_OMODE: u32 = GPIOA_BASE + 0x04;
pub const GPIOA_OSPD: u32 = GPIOA_BASE + 0x08;
pub const GPIOA_PUD: u32 = GPIOA_BASE + 0x0C;
pub const GPIOA_ISTAT: u32 = GPIOA_BASE + 0x10;
pub const GPIOA_OCTL: u32 = GPIOA_BASE + 0x14;
pub const GPIOA_BOP: u32 = GPIOA_BASE + 0x18;
pub const GPIOA_AFSEL0: u32 = GPIOA_BASE + 0x20;
pub const GPIOA_AFSEL1: u32 = GPIOA_BASE + 0x24;
pub const GPIOA_BC: u32 = GPIOA_BASE + 0x28;

// USART0 (GD32E230 new-gen USART register map)
pub const USART0_CTL0: u32 = USART0_BASE + 0x00;
pub const USART0_CTL1: u32 = USART0_BASE + 0x04;
pub const USART0_CTL2: u32 = USART0_BASE + 0x08;
pub const USART0_BAUD: u32 = USART0_BASE + 0x0C;
pub const USART0_RT: u32 = USART0_BASE + 0x14;
pub const USART0_CMD: u32 = USART0_BASE + 0x18;
pub const USART0_STAT: u32 = USART0_BASE + 0x1C;
pub const USART0_INTC: u32 = USART0_BASE + 0x20;
pub const USART0_RDATA: u32 = USART0_BASE + 0x24;
pub const USART0_TDATA: u32 = USART0_BASE + 0x28;

pub const USART_CTL0_UEN: u32 = 1 << 0;
pub const USART_CTL0_REN: u32 = 1 << 2;
pub const USART_CTL0_TEN: u32 = 1 << 3;
pub const USART_CTL0_IDLEIE: u32 = 1 << 4;
pub const USART_CTL0_RBNEIE: u32 = 1 << 5;
pub const USART_CTL0_RTIE: u32 = 1 << 26;
pub const USART_CTL1_RTEN: u32 = 1 << 23;
pub const USART_CTL2_DENR: u32 = 1 << 6;
pub const USART_STAT_FERR: u32 = 1 << 1;
pub const USART_STAT_NERR: u32 = 1 << 2;
pub const USART_STAT_ORERR: u32 = 1 << 3;
pub const USART_STAT_IDLEF: u32 = 1 << 4;
pub const USART_STAT_RBNE: u32 = 1 << 5;
pub const USART_STAT_TC: u32 = 1 << 6;
pub const USART_STAT_TBE: u32 = 1 << 7;
pub const USART_STAT_RTF: u32 = 1 << 11;
pub const USART_INTC_CLEAR_ALL: u32 =
    (1 << 1) | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 6) | (1 << 11);

/// `USART0` `BAUD` divisors at `72.000 MHz` PCLK2:
/// - `230,400`: `312` (`+0.16%`)
/// - `625,000`: `115` (`+0.17%`)
/// - `1,250,000`: `58` (`-0.69%`)
pub const USART0_BAUD_230400: u32 = 312;
pub const USART0_BAUD_625000: u32 = 115;
pub const USART0_BAUD_1250000: u32 = 58;

// DMA Channel 2 (`USART0_RX` default mapping on GD32E230): `DMA_BASE + 0x08 + 2 * 20 = 0x4002_0030`
pub const DMA_CH2_BASE: u32 = DMA_BASE + 0x08 + 2 * 20;
pub const DMA_CH2_CTL: u32 = DMA_CH2_BASE + 0x00;
pub const DMA_CH2_CNT: u32 = DMA_CH2_BASE + 0x04;
pub const DMA_CH2_PADDR: u32 = DMA_CH2_BASE + 0x08;
pub const DMA_CH2_MADDR: u32 = DMA_CH2_BASE + 0x0C;
/// `CHEN=1 | CMEN=1 (bit 5) | MNAGA=1 (bit 7) | PRIO=High (bits 13:12 = 10)`
pub const DMA_CTL_CIRCULAR_RX_HIGH: u32 = (1 << 0) | (1 << 5) | (1 << 7) | (0b10 << 12);

// TIMER2 (PA7 AF1 muted PWM)
pub const TIMER2_CTL0: u32 = TIMER2_BASE + 0x00;
pub const TIMER2_SWEVG: u32 = TIMER2_BASE + 0x14;
pub const TIMER2_CHCTL0: u32 = TIMER2_BASE + 0x18;
pub const TIMER2_CHCTL2: u32 = TIMER2_BASE + 0x20;
pub const TIMER2_PSC: u32 = TIMER2_BASE + 0x28;
pub const TIMER2_CAR: u32 = TIMER2_BASE + 0x2C;
pub const TIMER2_CH1CV: u32 = TIMER2_BASE + 0x38;

// TIMER5 (1 ms basic tick, IRQ 17, vec[33])
pub const TIMER5_CTL0: u32 = TIMER5_BASE + 0x00;
pub const TIMER5_DMAINTEN: u32 = TIMER5_BASE + 0x0C;
pub const TIMER5_INTF: u32 = TIMER5_BASE + 0x10;
pub const TIMER5_SWEVG: u32 = TIMER5_BASE + 0x14;
pub const TIMER5_CNT: u32 = TIMER5_BASE + 0x24;
pub const TIMER5_PSC: u32 = TIMER5_BASE + 0x28;
pub const TIMER5_CAR: u32 = TIMER5_BASE + 0x2C;

// FWDGT (~40 kHz IRC40K: PSC=4 /64 = 625 Hz, RLD=1000 -> 1.60 s)
pub const FWDGT_CTL: u32 = FWDGT_BASE + 0x00;
pub const FWDGT_PSC: u32 = FWDGT_BASE + 0x04;
pub const FWDGT_RLD: u32 = FWDGT_BASE + 0x08;
pub const FWDGT_STAT: u32 = FWDGT_BASE + 0x0C;
pub const FWDGT_KEY_UNLOCK: u32 = 0x5555;
pub const FWDGT_KEY_RELOAD: u32 = 0xAAAA;
pub const FWDGT_KEY_ENABLE: u32 = 0xCCCC;

// Cortex-M23 (ARMv8-M Baseline) System Control Space
pub const SYSTICK_CTRL: u32 = 0xE000_E010;
pub const SYSTICK_LOAD: u32 = 0xE000_E014;
pub const SYSTICK_VAL: u32 = 0xE000_E018;

pub const NVIC_ISER: u32 = 0xE000_E100;
pub const NVIC_ICER: u32 = 0xE000_E180;
pub const NVIC_ICPR: u32 = 0xE000_E280;
pub const NVIC_IPR: u32 = 0xE000_E400; // 32-bit word writes ONLY on Cortex-M23!

pub const SCB_ICSR: u32 = 0xE000_ED04;
pub const SCB_VTOR: u32 = 0xE000_ED08;
pub const SCB_AIRCR: u32 = 0xE000_ED0C;
pub const SCB_SHPR2: u32 = 0xE000_ED1C; // 32-bit word writes ONLY on Cortex-M23!
pub const SCB_SHPR3: u32 = 0xE000_ED20;

pub const SCB_AIRCR_SYSRESETREQ: u32 = 0x05FA_0004;

pub const TIMER5_IRQN: usize = 17;
pub const USART0_IRQN: usize = 27;

#[inline(always)]
pub unsafe fn rd32(addr: u32) -> u32 {
    core::ptr::read_volatile(addr as usize as *const u32)
}

#[inline(always)]
pub unsafe fn wr32(addr: u32, val: u32) {
    core::ptr::write_volatile(addr as usize as *mut u32, val);
}
