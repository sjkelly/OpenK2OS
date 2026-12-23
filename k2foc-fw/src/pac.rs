//! `CH32V303CBT6` (`QingKe V4F`) memory-mapped peripheral register definitions and
//! host-testable `ChipIo` hardware abstraction seam (`RealCh32v303Io` on `riscv32`,
//! deterministic `SimCh32v303Io` for host unit & SIL tests).

// ---- Peripheral base addresses (WCH CH32V30x / QingKe V4F memory map) ----
pub const TIM3_BASE: u32 = 0x4000_0400;
pub const IWDG_BASE: u32 = 0x4000_3000;
pub const USART3_BASE: u32 = 0x4000_4800;
pub const AFIO_BASE: u32 = 0x4001_0000;
pub const EXTI_BASE: u32 = 0x4001_0400;
pub const GPIOA_BASE: u32 = 0x4001_0800;
pub const GPIOB_BASE: u32 = 0x4001_0C00;
pub const GPIOC_BASE: u32 = 0x4001_1000;
pub const GPIOD_BASE: u32 = 0x4001_1400;
pub const ADC1_BASE: u32 = 0x4001_2400;
pub const ADC2_BASE: u32 = 0x4001_2800;
pub const TIM1_BASE: u32 = 0x4001_2C00;
pub const SPI1_BASE: u32 = 0x4001_3000;
pub const DMA1_BASE: u32 = 0x4002_0000;
pub const RCC_BASE: u32 = 0x4002_1000;
pub const FLASH_R_BASE: u32 = 0x4002_2000;

pub const PFIC_BASE: u32 = 0xE000_E000;
pub const STK_BASE: u32 = 0xE000_F000;

pub const TS_CAL_ADDR: u32 = 0x1FFF_F720;
pub const UID_BASE_ADDR: u32 = 0x1FFF_F7E8;

/// Read-only factory production identity block (`0x5A5A` magic, `dev_uuid` at `+0x0C..+0x14`,
/// `16-bit` byte checksum at `+0x8E`) discovered right below `0x0802_2C00`.
pub const FACTORY_IDENTITY_FLASH_ADDR: u32 = 0x0802_2B00;
/// Read-only factory calibration & parameter page (`flash_param_version = 0x024B`, `77` entries).
pub const FACTORY_PARAM_FLASH_ADDR: u32 = 0x0802_2C00;
/// Uninitialized SRAM address checked by the `12 KiB` factory RS485 bootloader on `IWDG` reset:
/// `0x8567` = stay in RS485 DFU bootloader; `0x5B25` = boot application at `0x0800_3000`.
pub const BOOTLOADER_MAGIC_SRAM_ADDR: u32 = 0x2000_1EC0;
pub const BOOTLOADER_MAGIC_ENTER_DFU: u16 = 0x8567;
pub const BOOTLOADER_MAGIC_NORMAL_APP: u16 = 0x5B25;

// ---- RCC offsets & bits ----
pub const RCC_CTLR_OFF: u32 = 0x00;
pub const RCC_CFGR0_OFF: u32 = 0x04;
pub const RCC_APB2PRSTR_OFF: u32 = 0x0C;
pub const RCC_APB1PRSTR_OFF: u32 = 0x10;
pub const RCC_AHBPCENR_OFF: u32 = 0x14;
pub const RCC_APB2PCENR_OFF: u32 = 0x18;
pub const RCC_APB1PCENR_OFF: u32 = 0x1C;

pub const RCC_CTLR_HSION: u32 = 1 << 0;
pub const RCC_CTLR_HSIRDY: u32 = 1 << 1;
pub const RCC_CTLR_HSEON: u32 = 1 << 16;
pub const RCC_CTLR_HSERDY: u32 = 1 << 17;
pub const RCC_CTLR_PLLON: u32 = 1 << 24;
pub const RCC_CTLR_PLLRDY: u32 = 1 << 25;

pub const RCC_CFGR0_SW_MASK: u32 = 0x03;
pub const RCC_CFGR0_SW_HSI: u32 = 0x00;
pub const RCC_CFGR0_SW_HSE: u32 = 0x01;
pub const RCC_CFGR0_SW_PLL: u32 = 0x02;
pub const RCC_CFGR0_SWS_MASK: u32 = 0x0C;
pub const RCC_CFGR0_SWS_HSI: u32 = 0x00;
pub const RCC_CFGR0_SWS_HSE: u32 = 0x04;
pub const RCC_CFGR0_SWS_PLL: u32 = 0x08;
pub const RCC_CFGR0_HPRE_MASK: u32 = 0x0F << 4;
pub const RCC_CFGR0_HPRE_DIV2: u32 = 0x08 << 4; // HCLK = SYSCLK/2 (6 MHz from 12 MHz HSE)
pub const RCC_CFGR0_PPRE1_MASK: u32 = 0x07 << 8;
pub const RCC_CFGR0_PPRE1_DIV2: u32 = 0x04 << 8; // APB1 = 72 MHz at 144 MHz HCLK
pub const RCC_CFGR0_ADCPRE_MASK: u32 = 0x03 << 14;
pub const RCC_CFGR0_ADCPRE_DIV8: u32 = 0x03 << 14; // ADCCLK = 18 MHz at 144 MHz PCLK2
pub const RCC_CFGR0_PLLSRC_HSE: u32 = 1 << 16;
pub const RCC_CFGR0_PLLMUL12: u32 = 0x0A << 18; // 12 MHz * 12 = 144 MHz (0x0028_0000)

/// Compute live `HCLK` (`STK`) frequency in `MHz` from `RCC_CFGR0` (`SWS` + `HPRE`).
#[inline]
pub fn hclk_mhz_from_cfgr0(cfgr0: u32) -> u32 {
    let sys_mhz = match cfgr0 & RCC_CFGR0_SWS_MASK {
        RCC_CFGR0_SWS_HSE => 12,
        RCC_CFGR0_SWS_PLL => 144,
        _ => 8,
    };
    let hpre = (cfgr0 & RCC_CFGR0_HPRE_MASK) >> 4;
    if hpre < 8 {
        sys_mhz
    } else {
        (sys_mhz >> ((hpre - 7).min(3))).max(1)
    }
}

pub const RCC_AHB_DMA1EN: u32 = 1 << 0;
pub const RCC_AHB_SRAMEN: u32 = 1 << 2;
pub const RCC_AHB_FLITFEN: u32 = 1 << 4;
pub const RCC_APB2_AFIOEN: u32 = 1 << 0;
pub const RCC_APB2_IOPAEN: u32 = 1 << 2;
pub const RCC_APB2_IOPBEN: u32 = 1 << 3;
pub const RCC_APB2_IOPCEN: u32 = 1 << 4;
pub const RCC_APB2_IOPDEN: u32 = 1 << 5;
pub const RCC_APB2_ADC1EN: u32 = 1 << 9;
pub const RCC_APB2_ADC2EN: u32 = 1 << 10;
pub const RCC_APB2_TIM1EN: u32 = 1 << 11;
pub const RCC_APB2_SPI1EN: u32 = 1 << 12;
/// Non-GPIO APB2 peripheral reset mask (never reset IOPA/IOPB/IOPC/IOPD so PB9 never glitches).
pub const RCC_APB2_NON_GPIO_RESET_MASK: u32 =
    RCC_APB2_AFIOEN | RCC_APB2_ADC1EN | RCC_APB2_ADC2EN | RCC_APB2_TIM1EN | RCC_APB2_SPI1EN;
/// APB2 peripheral clocks gated off between decimated `4.65 Hz` polls during `6 MHz HSE` standby.
pub const RCC_APB2_STANDBY_GATE_MASK: u32 = RCC_APB2_ADC1EN | RCC_APB2_ADC2EN | RCC_APB2_SPI1EN;
pub const RCC_APB1_TIM3EN: u32 = 1 << 1;
pub const RCC_APB1_USART3EN: u32 = 1 << 18;
pub const RCC_APB1_PERIPH_RESET_MASK: u32 = RCC_APB1_TIM3EN | RCC_APB1_USART3EN;

// ---- FLASH read wait-state control (no unlock/erase/write registers exposed!) ----
pub const FLASH_ACTLR_OFF: u32 = 0x00;
pub const FLASH_ACTLR_LATENCY_2_PRFTBE: u32 = 0x12;

// ---- AFIO & EXTI ----
pub const AFIO_PCFR1_OFF: u32 = 0x04;
pub const AFIO_EXTICR2_OFF: u32 = 0x0C;
pub const AFIO_EXTICR3_OFF: u32 = 0x10;
pub const AFIO_PCFR1_TIM3_PARTIAL_REMAP: u32 = 0x02 << 10; // PB4 = TIM3_CH1, PB5 = TIM3_CH2
pub const AFIO_PCFR1_TIM3_REMAP_MASK: u32 = 0x03 << 10;

pub const EXTI_INTENR_OFF: u32 = 0x00;
pub const EXTI_EVENR_OFF: u32 = 0x04;
pub const EXTI_RTENR_OFF: u32 = 0x08;
pub const EXTI_FTENR_OFF: u32 = 0x0C;
pub const EXTI_INTFR_OFF: u32 = 0x14;
pub const EXTI_LINE5_PB5_EN: u32 = 1 << 5;
pub const EXTI_LINE8_PB8_DIR: u32 = 1 << 8;
pub const EXTI_LINE11_PB11_RX: u32 = 1 << 11;

// ---- GPIO ----
pub const GPIO_CFGLR_OFF: u32 = 0x00;
pub const GPIO_CFGHR_OFF: u32 = 0x04;
pub const GPIO_INDR_OFF: u32 = 0x08;
pub const GPIO_OUTDR_OFF: u32 = 0x0C;
pub const GPIO_BSHR_OFF: u32 = 0x10;
pub const GPIO_BCR_OFF: u32 = 0x14;

pub const GPIO_MODE_AIN: u32 = 0b0000;
pub const GPIO_MODE_IN_FLOATING: u32 = 0b0100;
pub const GPIO_MODE_IPU: u32 = 0b1000; // Input with pull-up (`GPIOx_OUTDR[pin] = 1`, matching stock `0x48`)
pub const GPIO_MODE_OUT_PP_50MHZ: u32 = 0b0011;
pub const GPIO_MODE_AF_PP_50MHZ: u32 = 0b1011;

// ---- TIM1 / TIM3 ----
pub const TIM_CTLR1_OFF: u32 = 0x00;
pub const TIM_CTLR2_OFF: u32 = 0x04;
pub const TIM_SMCFGR_OFF: u32 = 0x08;
pub const TIM_DMAINTENR_OFF: u32 = 0x0C;
pub const TIM_INTFR_OFF: u32 = 0x10;
pub const TIM_SWEVGR_OFF: u32 = 0x14;
pub const TIM_CHCTLR1_OFF: u32 = 0x18;
pub const TIM_CHCTLR2_OFF: u32 = 0x1C;
pub const TIM_CCER_OFF: u32 = 0x20;
pub const TIM_CNT_OFF: u32 = 0x24;
pub const TIM_PSC_OFF: u32 = 0x28;
pub const TIM_ATRLR_OFF: u32 = 0x2C;
pub const TIM_RPTCR_OFF: u32 = 0x30;
pub const TIM_CH1CVR_OFF: u32 = 0x34;
pub const TIM_CH2CVR_OFF: u32 = 0x38;
pub const TIM_CH3CVR_OFF: u32 = 0x3C;
pub const TIM_CH4CVR_OFF: u32 = 0x40;
pub const TIM_BDTR_OFF: u32 = 0x44;

pub const TIM_CTLR1_CEN: u32 = 1 << 0;
pub const TIM_CTLR1_DIR_DOWN: u32 = 1 << 4;
pub const TIM_CTLR1_CMS_CENTER1: u32 = 0x01 << 5;
pub const TIM_CTLR1_ARPE: u32 = 1 << 7;
pub const TIM_CTLR2_MMS_UPDATE: u32 = 0x02 << 4;
pub const TIM_DMAINTENR_UIE: u32 = 1 << 0;
pub const TIM_INTFR_UIF: u32 = 1 << 0;
pub const TIM_SWEVGR_UG: u32 = 1 << 0;
pub const TIM_BDTR_MOE: u32 = 1 << 15;

// ---- ADC1 / ADC2 ----
pub const ADC_STATR_OFF: u32 = 0x00;
pub const ADC_CTLR1_OFF: u32 = 0x04;
pub const ADC_CTLR2_OFF: u32 = 0x08;
pub const ADC_SAMPTR1_OFF: u32 = 0x0C;
pub const ADC_SAMPTR2_OFF: u32 = 0x10;
pub const ADC_RSQR3_OFF: u32 = 0x34;
pub const ADC_ISQR_OFF: u32 = 0x38;
pub const ADC_IDATAR1_OFF: u32 = 0x3C;
pub const ADC_IDATAR2_OFF: u32 = 0x40;
pub const ADC_RDATAR_OFF: u32 = 0x4C;

pub const ADC_STATR_EOC: u32 = 1 << 1;
pub const ADC_STATR_JEOC: u32 = 1 << 2;
pub const ADC_CTLR1_SCAN: u32 = 1 << 8;
pub const ADC_CTLR1_DUALMOD_INJEC_SIMULT: u32 = 0x05 << 16;
pub const ADC_ISQR_JL_2: u32 = 1 << 20; // 2 injected conversions: JSQ3 -> IDATAR1, JSQ4 -> IDATAR2
pub const ADC_ISQR_JL_1_IA: u32 = 3u32 << 15; // JL=0 (1 conv, JSQ4 -> IDATAR1): ch3 PA3 (Ia)
pub const ADC_ISQR_JL_1_IB: u32 = 2u32 << 15; // JL=0 (1 conv, JSQ4 -> IDATAR1): ch2 PA2 (Ib)
pub const ADC_ISQR_JL_1_TEMP: u32 = 16u32 << 15; // JL=0 (1 conv, JSQ4 -> IDATAR1): ch16 IN16 (Temp)
pub const ADC_ISQR_JL_1_VBUS: u32 = 1u32 << 15; // JL=0 (1 conv, JSQ4 -> IDATAR1): ch1 PA1 (Vbus)
pub const ADC_CTLR2_ADON: u32 = 1 << 0;
pub const ADC_CTLR2_CAL: u32 = 1 << 2;
pub const ADC_CTLR2_RSTCAL: u32 = 1 << 3;
pub const ADC_CTLR2_JEXTTRIG: u32 = 1 << 15; // JEXTSEL=000 (TIM1_TRGO)
pub const ADC_CTLR2_JEXTSEL_SW: u32 = 0x07 << 12;
pub const ADC_CTLR2_JSWSTART: u32 = 1 << 21;
pub const ADC_CTLR2_EXTSEL_SW: u32 = 0x07 << 17;
pub const ADC_CTLR2_EXTTRIG: u32 = 1 << 20;
pub const ADC_CTLR2_SWSTART: u32 = 1 << 22;
pub const ADC_CTLR2_TSVREFE: u32 = 1 << 23;

// ---- SPI1 ----
pub const SPI_CTLR1_OFF: u32 = 0x00;
pub const SPI_STATR_OFF: u32 = 0x08;
pub const SPI_DATAR_OFF: u32 = 0x0C;
pub const SPI_STATR_RXNE: u32 = 1 << 0;
pub const SPI_STATR_TXE: u32 = 1 << 1;
pub const SPI_STATR_BSY: u32 = 1 << 7;
// Mode 3 (CPOL=1, CPHA=1), Master, PCLK2/16 = 9.0 MHz (`0b011 << 3`, matching stock `mot2_002_081`), SPE=1, SSM=1, SSI=1
pub const SPI1_CTLR1_9MHZ_MODE3: u32 =
    (1 << 0) | (1 << 1) | (1 << 2) | (0b011 << 3) | (1 << 6) | (1 << 8) | (1 << 9);

// ---- USART3 & DMA1_Channel3 (Circular RX) ----
pub const USART_STATR_OFF: u32 = 0x00;
pub const USART_DATAR_OFF: u32 = 0x04;
pub const USART_BRR_OFF: u32 = 0x08;
pub const USART_CTLR1_OFF: u32 = 0x0C;
pub const USART_CTLR3_OFF: u32 = 0x14;

pub const USART_STATR_PE: u32 = 1 << 0;
pub const USART_STATR_FE: u32 = 1 << 1;
pub const USART_STATR_NE: u32 = 1 << 2;
pub const USART_STATR_ERR_MASK: u32 = 0x0F; // PE | FE | NE | ORE
pub const USART_STATR_ORE: u32 = 1 << 3;
pub const USART_STATR_RXNE: u32 = 1 << 5;
pub const USART_STATR_TC: u32 = 1 << 6;
pub const USART_STATR_TXE: u32 = 1 << 7;
pub const USART_CTLR1_RE: u32 = 1 << 2;
pub const USART_CTLR1_TE: u32 = 1 << 3;
pub const USART_CTLR1_UE: u32 = 1 << 13;
pub const USART_CTLR3_DMAR: u32 = 1 << 6;
pub const USART_CTLR3_DMAT: u32 = 1 << 7;
/// `PCLK1 = 72 MHz` / `230,400` baud = `312.5` -> `0x0139` (`-0.16%` baud error).
pub const USART3_BRR_230400_AT_72MHZ: u32 = 313;
/// `PCLK1 = 72 MHz` / `625,000` baud = `115.2` -> `0x0073` (`+0.17%` baud error).
pub const USART3_BRR_625000_AT_72MHZ: u32 = 115;
/// `PCLK1 = 72 MHz` / `1,250,000` baud = `57.6` -> `0x003A` (`-0.69%` baud error).
pub const USART3_BRR_1250000_AT_72MHZ: u32 = 58;
/// `PCLK1 = 12 MHz` (HSE, `HPRE=/1, PPRE1=/1`) / `230,400` baud = `52.083` -> `0x0034` (`+0.16%` baud error).
pub const USART3_BRR_230400_AT_12MHZ: u32 = 52;
/// `PCLK1 = 12 MHz` (HSE, `HPRE=/1, PPRE1=/1`) / `625,000` baud = `19.2` -> `0x0013` (`+1.05%` baud error).
pub const USART3_BRR_625000_AT_12MHZ: u32 = 19;
/// `PCLK1 = 6 MHz` (HSE, `HPRE=/2, PPRE1=/1`) / `230,400` baud = `26.042` -> `0x001A` (`Mantissa=1, Fraction=10`, `+0.16%` baud error).
pub const USART3_BRR_230400_AT_6MHZ: u32 = 26;

pub const DMA1_INTFR_OFF: u32 = 0x00;
pub const DMA1_INTFCR_OFF: u32 = 0x04;
pub const DMA1_INTFCR_CGIF2: u32 = 1 << 4;
pub const DMA1_CH2_BASE: u32 = DMA1_BASE + 0x08 + 20; // USART3_TX
pub const DMA1_CH3_BASE: u32 = DMA1_BASE + 0x08 + 2 * 20; // USART3_RX
pub const DMA_CFGR_OFF: u32 = 0x00;
pub const DMA_CNTR_OFF: u32 = 0x04;
pub const DMA_PADDR_OFF: u32 = 0x08;
pub const DMA_MADDR_OFF: u32 = 0x0C;
/// `EN=1 | DIR=Mem->Periph (bit 4) | MINC=1 (bit 7) | PL=Medium (bits 13:12 = 01)`
pub const DMA_CFGR_TX_MEM2PERIPH: u32 = (1 << 0) | (1 << 4) | (1 << 7) | (0b01 << 12);
/// `EN=1 | CIRC=1 (bit 5) | MINC=1 (bit 7) | PL=High (bits 13:12 = 10)`
pub const DMA_CFGR_CIRCULAR_RX_HIGH: u32 = (1 << 0) | (1 << 5) | (1 << 7) | (0b10 << 12);

// ---- IWDG ----
pub const IWDG_CTLR_OFF: u32 = 0x00;
pub const IWDG_PSCR_OFF: u32 = 0x04;
pub const IWDG_RLDR_OFF: u32 = 0x08;
pub const IWDG_STATR_OFF: u32 = 0x0C;
pub const IWDG_STATR_PVU_RVU: u32 = 0x03; // Prescaler/Reload Value Update busy in 40 kHz LSI domain
pub const IWDG_KEY_RELOAD: u32 = 0xAAAA;
pub const IWDG_KEY_ENABLE: u32 = 0xCCCC;
pub const IWDG_KEY_UNLOCK: u32 = 0x5555;
pub const IWDG_PSCR_DIV32: u32 = 3; // ~40 kHz LSI / 32 = 1.25 kHz
pub const IWDG_RLDR_BOOT_GUARD_2S: u32 = 2500; // ~2.0 s boot/loop watchdog timeout

// ---- PFIC & QingKe V4 64-bit STK ----
pub const PFIC_ITHRESDR_OFF: u32 = 0x040;
/// QingKe V4 Vector-Table-Free (VTF) IRQ ID Register (`0xE000_E050`, packed `u8[4]`).
pub const PFIC_VTFIDR_OFF: u32 = 0x050;
/// QingKe V4 VTF Channel 0..3 Handler Address Registers (`0xE000_E060..0x06C`, bit 0 = enable).
pub const PFIC_VTFADDRR0_OFF: u32 = 0x060;
pub const PFIC_VTFADDRR1_OFF: u32 = 0x064;
pub const PFIC_VTFADDRR2_OFF: u32 = 0x068;
pub const PFIC_VTFADDRR3_OFF: u32 = 0x06C;
pub const PFIC_VTFADDRR_EN: u32 = 1 << 0;
pub const PFIC_IENR2_OFF: u32 = 0x104;
pub const PFIC_IRER1_OFF: u32 = 0x180;
pub const PFIC_IRER2_OFF: u32 = 0x184;
pub const PFIC_IRER3_OFF: u32 = 0x188;
pub const PFIC_IRER4_OFF: u32 = 0x18C;
pub const PFIC_IPRR1_OFF: u32 = 0x280;
pub const PFIC_IPRR2_OFF: u32 = 0x284;
pub const PFIC_IPRR3_OFF: u32 = 0x288;
pub const PFIC_IPRR4_OFF: u32 = 0x28C;
pub const PFIC_IPRIOR_OFF: u32 = 0x400;
/// QingKe V4 System Control Register (`0xE000_ED10`: `SLEEPDEEP = bit 2`, `WFITOWFE = bit 3`).
pub const PFIC_SCTLR_OFF: u32 = 0xD10;
pub const PFIC_SCTLR_WFITOWFE: u32 = 1 << 3;
pub const IRQN_EXTI9_5: usize = 39; // IENR2 bit 7
pub const IRQN_TIM1_UP: usize = 41; // IENR2 bit 9

pub const STK_CTLR_OFF: u32 = 0x00;
pub const STK_SR_OFF: u32 = 0x04;
pub const STK_CNTL_OFF: u32 = 0x08;
pub const STK_CNTH_OFF: u32 = 0x0C;
pub const STK_CTLR_STE_HCLK: u32 = (1 << 0) | (1 << 2); // Free-running 144 MHz counter

/// Zero-overhead register & memory bus trait so identical firmware logic executes on real
/// `CH32V303CBT6` volatile MMIO (`RealCh32v303Io`) and deterministic host tests (`SimCh32v303Io`).
pub trait ChipIo {
    fn read_u32(&self, addr: u32) -> u32;
    fn write_u32(&mut self, addr: u32, val: u32);
    fn read_u16(&self, addr: u32) -> u16;
    fn write_u16(&mut self, addr: u32, val: u16);
    fn read_u8(&self, addr: u32) -> u8;
    fn write_u8(&mut self, addr: u32, val: u8);

    /// Read a byte from the `256`-byte circular `USART3_RX` DMA buffer at `idx`.
    fn read_rx_dma_byte(&self, idx: u8) -> u8;
    /// Bind the physical RAM address of the `256`-byte circular `USART3_RX` DMA ring to `DMA1_CH3`.
    fn bind_rx_dma_ring(&mut self);
    /// Perform a 4-byte `SPI1` full-duplex burst (`[0x30, 0x03, 0x00, 0x00]` for `MT6826S`/`MT6835`),
    /// returning `None` only on hardware bus timeout.
    fn spi1_transfer4(&mut self, tx: [u8; 4]) -> Option<[u8; 4]>;
    /// Transmit one byte over `USART3` (`PA0` `MT6826S` MTP pin stays strictly `LOW`).
    fn usart3_tx_byte(&mut self, byte: u8) -> bool;
    /// Wait (bounded) for `USART3_STATR.TC == 1` before re-enabling `USART3_CTLR1.RE`.
    fn usart3_wait_tc(&self) -> bool;
    /// Busy-wait `cycles` at `144 MHz` `STK` (`SYSCLK`).
    fn delay_cycles(&mut self, cycles: u32);
    /// Clear sticky `USART3` `ORE` or (`FE`/`NE`/`PE` when `RXNE == 0`) without stealing active `DMA1_CH3` bytes.
    fn usart3_clear_error_flags(&mut self);
}

/// Real `CH32V303CBT6` volatile MMIO implementation (`0` abstraction overhead under LTO).
/// Restricted to bare-metal `riscv32` so host processes can never dereference raw `0x4000_0000` MMIO addresses.
#[cfg(target_arch = "riscv32")]
pub struct RealCh32v303Io {
    rx_dma_ring: [u8; 256],
}

#[cfg(target_arch = "riscv32")]
impl Default for RealCh32v303Io {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(target_arch = "riscv32")]
impl RealCh32v303Io {
    pub const fn new() -> Self {
        Self {
            rx_dma_ring: [0u8; 256],
        }
    }

    /// Deterministic cycle-accurate delay using the `144 MHz` `QingKe V4` `STK->CNTL` counter.
    #[inline]
    pub unsafe fn delay_stk_cycles_mmio(cycles: u32) {
        if cycles == 0 {
            return;
        }
        let ctlr = core::ptr::read_volatile((STK_BASE + STK_CTLR_OFF) as usize as *const u32);
        if (ctlr & 1) == 0 {
            for _ in 0..cycles {
                core::hint::spin_loop();
            }
            return;
        }
        let cntl_ptr = (STK_BASE + STK_CNTL_OFF) as usize as *const u32;
        let start = core::ptr::read_volatile(cntl_ptr);
        let mut guard = cycles.saturating_mul(2).max(256);
        while core::ptr::read_volatile(cntl_ptr).wrapping_sub(start) < cycles && guard > 0 {
            guard -= 1;
        }
    }

    /// Direct volatile `USART3` half-duplex frame transmission via `DMA1_Channel2` (`DMAT = 1`),
    /// executed with global interrupts enabled (`MIE = 1`) and zero live `&mut FocFirmwareNode` refs:
    /// 1. Waits `60 µs` (`STK` cycles scaled to live `HCLK`: `8,640` @ `144 MHz`, `360` @ `6 MHz`)
    ///    RX->TX turnaround for `nozzle_mcu` software `DE`,
    /// 2. Forces `PA0 = LOW`, disables `USART3_CTLR1.RE` to suppress half-duplex self-echo, and
    ///    clears sticky `USART3_STATR.TC` (`rc_w0`) per CH32V303 RM before arming `DMA1_Channel2`,
    /// 3. Transfers `wire` via `DMA1_Channel2` (`Mem -> USART3_DATAR`), sleeping the 144 MHz core
    ///    in `WFE` across active `35 µs` `TIM1_UP` ticks until `CNTR == 0 && TC == 1` (or short
    ///    spin-polling in `6 MHz` standby so bus release stays `< 30 µs`),
    /// 4. Disables `DMA1_Channel2` / `DMAT` (preserving `DMAR`), waits `25 µs` bus release guard,
    ///    flushes any turnaround glitch byte / sticky UART error flags, and re-enables `RE`.
    pub unsafe fn transmit_rs485_mmio_direct(wire: &[u8]) -> bool {
        if wire.is_empty() {
            return false;
        }
        let cfgr0_pre =
            core::ptr::read_volatile((RCC_BASE + RCC_CFGR0_OFF) as usize as *const u32);
        Self::delay_stk_cycles_mmio(60 * hclk_mhz_from_cfgr0(cfgr0_pre));
        core::ptr::write_volatile((GPIOA_BASE + GPIO_BCR_OFF) as usize as *mut u32, 1 << 0);
        let ctlr1_ptr = (USART3_BASE + USART_CTLR1_OFF) as usize as *mut u32;
        let ctlr3_ptr = (USART3_BASE + USART_CTLR3_OFF) as usize as *mut u32;
        let statr_ptr = (USART3_BASE + USART_STATR_OFF) as usize as *mut u32;
        let datar_ptr = (USART3_BASE + USART_DATAR_OFF) as usize as *const u32;

        let saved_ctlr1 = core::ptr::read_volatile(ctlr1_ptr);
        core::ptr::write_volatile(ctlr1_ptr, saved_ctlr1 & !USART_CTLR1_RE);
        let pre_statr = core::ptr::read_volatile(statr_ptr);
        core::ptr::write_volatile(statr_ptr, pre_statr & !USART_STATR_TC);

        core::hint::black_box(wire);
        core::ptr::write_volatile((DMA1_CH2_BASE + DMA_CFGR_OFF) as usize as *mut u32, 0);
        core::ptr::write_volatile(
            (DMA1_BASE + DMA1_INTFCR_OFF) as usize as *mut u32,
            DMA1_INTFCR_CGIF2,
        );
        core::ptr::write_volatile(
            (DMA1_CH2_BASE + DMA_PADDR_OFF) as usize as *mut u32,
            USART3_BASE + USART_DATAR_OFF,
        );
        core::ptr::write_volatile(
            (DMA1_CH2_BASE + DMA_MADDR_OFF) as usize as *mut u32,
            wire.as_ptr() as usize as u32,
        );
        core::ptr::write_volatile(
            (DMA1_CH2_BASE + DMA_CNTR_OFF) as usize as *mut u32,
            wire.len() as u32,
        );
        let saved_ctlr3 = core::ptr::read_volatile(ctlr3_ptr);
        core::ptr::write_volatile(ctlr3_ptr, saved_ctlr3 | USART_CTLR3_DMAT);
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        core::ptr::write_volatile(
            (DMA1_CH2_BASE + DMA_CFGR_OFF) as usize as *mut u32,
            DMA_CFGR_TX_MEM2PERIPH,
        );

        let cntr_ptr = (DMA1_CH2_BASE + DMA_CNTR_OFF) as usize as *const u32;
        let tim1_rptcr_ptr = (TIM1_BASE + TIM_RPTCR_OFF) as usize as *const u32;
        let tim1_dier_ptr = (TIM1_BASE + TIM_DMAINTENR_OFF) as usize as *const u32;
        let tim1_ctlr1_ptr = (TIM1_BASE + TIM_CTLR1_OFF) as usize as *const u32;
        let cfgr0_ptr = (RCC_BASE + RCC_CFGR0_OFF) as usize as *const u32;

        let mut ok = true;
        let mut guard = 400_000u32;
        while core::ptr::read_volatile(cntr_ptr) != 0
            || (core::ptr::read_volatile(statr_ptr) & USART_STATR_TC) == 0
        {
            let active_35us_wake = (core::ptr::read_volatile(cfgr0_ptr) & RCC_CFGR0_SWS_MASK)
                == RCC_CFGR0_SWS_PLL
                && core::ptr::read_volatile(tim1_rptcr_ptr) <= 1
                && (core::ptr::read_volatile(tim1_dier_ptr) & TIM_DMAINTENR_UIE) != 0
                && (core::ptr::read_volatile(tim1_ctlr1_ptr) & TIM_CTLR1_CEN) != 0;
            let step = if active_35us_wake { 100 } else { 1 };
            if guard <= step {
                ok = false;
                break;
            }
            guard -= step;
            if active_35us_wake {
                crate::riscv_rt::wait_for_interrupt();
            }
        }
        core::ptr::write_volatile((DMA1_CH2_BASE + DMA_CFGR_OFF) as usize as *mut u32, 0);
        core::ptr::write_volatile(ctlr3_ptr, saved_ctlr3 & !USART_CTLR3_DMAT);
        core::ptr::write_volatile(
            (DMA1_BASE + DMA1_INTFCR_OFF) as usize as *mut u32,
            DMA1_INTFCR_CGIF2,
        );
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        core::hint::black_box(wire);

        let cfgr0_post = core::ptr::read_volatile(cfgr0_ptr);
        Self::delay_stk_cycles_mmio(25 * hclk_mhz_from_cfgr0(cfgr0_post));
        let post_statr = core::ptr::read_volatile(statr_ptr);
        if (post_statr & (USART_STATR_RXNE | USART_STATR_ERR_MASK)) != 0 {
            let _ = core::ptr::read_volatile(datar_ptr);
        }
        core::ptr::write_volatile(ctlr1_ptr, saved_ctlr1 | USART_CTLR1_RE);
        ok
    }
}

#[cfg(target_arch = "riscv32")]
impl ChipIo for RealCh32v303Io {
    #[inline(always)]
    fn read_u32(&self, addr: u32) -> u32 {
        unsafe { core::ptr::read_volatile(addr as usize as *const u32) }
    }

    #[inline(always)]
    fn write_u32(&mut self, addr: u32, val: u32) {
        unsafe { core::ptr::write_volatile(addr as usize as *mut u32, val) }
    }

    #[inline(always)]
    fn read_u16(&self, addr: u32) -> u16 {
        unsafe { core::ptr::read_volatile(addr as usize as *const u16) }
    }

    #[inline(always)]
    fn write_u16(&mut self, addr: u32, val: u16) {
        unsafe { core::ptr::write_volatile(addr as usize as *mut u16, val) }
    }

    #[inline(always)]
    fn read_u8(&self, addr: u32) -> u8 {
        unsafe { core::ptr::read_volatile(addr as usize as *const u8) }
    }

    #[inline(always)]
    fn write_u8(&mut self, addr: u32, val: u8) {
        unsafe { core::ptr::write_volatile(addr as usize as *mut u8, val) }
    }

    #[inline(always)]
    fn read_rx_dma_byte(&self, idx: u8) -> u8 {
        unsafe { core::ptr::read_volatile(self.rx_dma_ring.as_ptr().add(idx as usize)) }
    }

    #[inline]
    fn bind_rx_dma_ring(&mut self) {
        let maddr = self.rx_dma_ring.as_ptr() as usize as u32;
        self.write_u32(DMA1_CH3_BASE + DMA_CFGR_OFF, 0);
        self.write_u32(DMA1_CH3_BASE + DMA_PADDR_OFF, USART3_BASE + USART_DATAR_OFF);
        self.write_u32(DMA1_CH3_BASE + DMA_MADDR_OFF, maddr);
        self.write_u32(DMA1_CH3_BASE + DMA_CNTR_OFF, 256);
        self.write_u32(DMA1_CH3_BASE + DMA_CFGR_OFF, DMA_CFGR_CIRCULAR_RX_HIGH);
    }

    #[inline]
    fn spi1_transfer4(&mut self, tx: [u8; 4]) -> Option<[u8; 4]> {
        let mut rx = [0u8; 4];
        // Drain any stale RX byte before CS-framed burst
        if (self.read_u32(SPI1_BASE + SPI_STATR_OFF) & SPI_STATR_RXNE) != 0 {
            let _ = self.read_u32(SPI1_BASE + SPI_DATAR_OFF);
        }
        for i in 0..4 {
            let mut guard = 256u32;
            while (self.read_u32(SPI1_BASE + SPI_STATR_OFF) & SPI_STATR_TXE) == 0 {
                guard -= 1;
                if guard == 0 {
                    return None;
                }
            }
            self.write_u32(SPI1_BASE + SPI_DATAR_OFF, tx[i] as u32);
            guard = 256;
            while (self.read_u32(SPI1_BASE + SPI_STATR_OFF) & SPI_STATR_RXNE) == 0 {
                guard -= 1;
                if guard == 0 {
                    return None;
                }
            }
            rx[i] = (self.read_u32(SPI1_BASE + SPI_DATAR_OFF) & 0xFF) as u8;
        }
        let mut bsy_guard = 256u32;
        while (self.read_u32(SPI1_BASE + SPI_STATR_OFF) & SPI_STATR_BSY) != 0 {
            bsy_guard -= 1;
            if bsy_guard == 0 {
                break;
            }
        }
        Some(rx)
    }

    #[inline]
    fn usart3_tx_byte(&mut self, byte: u8) -> bool {
        let mut guard = 20_000u32;
        while (self.read_u32(USART3_BASE + USART_STATR_OFF) & USART_STATR_TXE) == 0 {
            guard -= 1;
            if guard == 0 {
                return false;
            }
        }
        self.write_u32(USART3_BASE + USART_DATAR_OFF, byte as u32);
        true
    }

    #[inline]
    fn usart3_wait_tc(&self) -> bool {
        let mut guard = 40_000u32;
        while (self.read_u32(USART3_BASE + USART_STATR_OFF) & USART_STATR_TC) == 0 {
            guard -= 1;
            if guard == 0 {
                return false;
            }
        }
        true
    }

    #[inline]
    fn delay_cycles(&mut self, cycles: u32) {
        unsafe { Self::delay_stk_cycles_mmio(cycles) }
    }

    #[inline]
    fn usart3_clear_error_flags(&mut self) {
        let statr = self.read_u32(USART3_BASE + USART_STATR_OFF);
        if (statr & USART_STATR_ERR_MASK) != 0
            && ((statr & USART_STATR_ORE) != 0 || (statr & USART_STATR_RXNE) == 0)
        {
            let _ = self.read_u32(USART3_BASE + USART_DATAR_OFF);
        }
    }
}

/// Deterministic in-memory `CH32V303CBT6` peripheral + flash + circular DMA simulator
/// so host `cargo test` verifies every register write, `PB5` ISR cutoff, circular `256 B` DMA wrap,
/// `0x0E` wake strap, and `0x0802_2C00` calibration decode without physical silicon attached.
pub struct SimCh32v303Io {
    pub rcc_ctlr: u32,
    pub rcc_cfgr0: u32,
    pub rcc_apb2prstr: u32,
    pub rcc_apb1prstr: u32,
    pub rcc_ahbpcenr: u32,
    pub rcc_apb2pcenr: u32,
    pub rcc_apb1pcenr: u32,
    pub flash_actlr: u32,
    pub afio_pcfr1: u32,
    pub afio_exticr2: u32,
    pub afio_exticr3: u32,
    pub exti_intenr: u32,
    pub exti_evenr: u32,
    pub exti_rtenr: u32,
    pub exti_ftenr: u32,
    pub exti_intfr: u32,

    pub gpioa_cfglr: u32,
    pub gpioa_cfghr: u32,
    pub gpioa_indr: u32,
    pub gpioa_outdr: u32,
    pub gpiob_cfglr: u32,
    pub gpiob_cfghr: u32,
    pub gpiob_indr: u32,
    pub gpiob_outdr: u32,
    pub gpioc_cfghr: u32,
    pub gpioc_outdr: u32,

    pub tim1_ctlr1: u32,
    pub tim1_ctlr2: u32,
    pub tim1_dmaintenr: u32,
    pub tim1_intfr: u32,
    pub tim1_chctlr1: u32,
    pub tim1_chctlr2: u32,
    pub tim1_ccer: u32,
    pub tim1_psc: u32,
    pub tim1_atrlr: u32,
    pub tim1_rptcr: u32,
    pub tim1_swevgr_ug_count: u32,
    pub tim1_ccr: [u32; 4],
    pub tim1_bdtr: u32,

    pub tim3_ctlr1: u32,
    pub tim3_smcfgr: u32,
    pub tim3_chctlr1: u32,
    pub tim3_ccer: u32,
    pub tim3_cnt: u32,
    pub tim3_psc: u32,
    pub tim3_atrlr: u32,

    pub adc1_statr: u32,
    pub adc1_ctlr1: u32,
    pub adc1_ctlr2: u32,
    pub adc1_isqr: u32,
    pub adc1_idatar1: u32,
    pub adc1_idatar2: u32,
    pub adc1_rdatar: u32,
    pub adc2_statr: u32,
    pub adc2_ctlr1: u32,
    pub adc2_ctlr2: u32,
    pub adc2_isqr: u32,
    pub adc2_idatar1: u32,
    pub adc2_idatar2: u32,
    pub adc2_rdatar: u32,

    pub spi1_ctlr1: u32,
    pub spi1_transfer_count: u32,
    pub adc_trigger_count: u32,
    pub encoder_15b: u16,
    pub encoder_timeout: bool,

    pub usart3_statr: u32,
    pub usart3_brr: u32,
    pub usart3_ctlr1: u32,
    pub usart3_ctlr3: u32,
    pub dma1_ch3_cfgr: u32,
    pub dma1_ch3_cntr: u32,
    pub rx_dma_ring: [u8; 256],
    pub tx_wire_capture: [u8; 512],
    pub tx_wire_len: usize,
    pub pa0_was_high_during_tx: bool,
    pub usart3_tx_fail: bool,
    pub usart3_tc_fail: bool,
    pub adc_jeoc_timeout: bool,
    pub rcc_enforce_pll_lock: bool,
    pub apb1_overclock_violation: bool,
    pub usart3_baud_mismatch_during_tx: bool,
    pub gated_periph_access_violation: bool,
    pub adc2_dual_trigger_violation: bool,
    pub adc_eoc_latency: u8,
    adc1_eoc_cnt: core::cell::Cell<u8>,
    adc2_eoc_cnt: core::cell::Cell<u8>,
    pub usart3_loopback_echo_on_re: bool,
    pub iwdg_busy_reads: u8,
    iwdg_busy_cnt: core::cell::Cell<u8>,

    pub iwdg_ctlr: u32,
    pub iwdg_pscr: u32,
    pub iwdg_rldr: u32,
    pub iwdg_statr: u32,
    pub iwdg_reload_count: u32,
    pub pfic_ithresdr: u32,
    pub pfic_vtfidr: u32,
    pub pfic_vtfaddr: [u32; 4],
    pub pfic_ienr2: u32,
    pub pfic_irer: [u32; 4],
    pub pfic_iprr: [u32; 4],
    pub pfic_iprior: [u8; 64],
    pub pfic_sctlr: u32,
    pub stk_ctlr: u32,
    pub stk_sr: u32,
    pub stk_cycles: u64,

    pub ts_cal_word: u32,
    pub uid_words: [u32; 3],
    pub bootloader_magic_sram: u16,
    pub flash_identity_2b00: [u8; 256],
    pub flash_cal_2c00: [u8; 1024],
}

impl Default for SimCh32v303Io {
    fn default() -> Self {
        Self::new()
    }
}

impl SimCh32v303Io {
    pub const fn new() -> Self {
        Self {
            rcc_ctlr: RCC_CTLR_HSION | RCC_CTLR_HSIRDY | RCC_CTLR_HSERDY | RCC_CTLR_PLLRDY,
            rcc_cfgr0: RCC_CFGR0_SWS_PLL,
            rcc_apb2prstr: 0,
            rcc_apb1prstr: 0,
            rcc_ahbpcenr: 0,
            rcc_apb2pcenr: 0,
            rcc_apb1pcenr: 0,
            flash_actlr: 0,
            afio_pcfr1: 0,
            afio_exticr2: 0,
            afio_exticr3: 0,
            exti_intenr: 0,
            exti_evenr: 0,
            exti_rtenr: 0,
            exti_ftenr: 0,
            exti_intfr: 0,
            gpioa_cfglr: 0x4444_4444,
            gpioa_cfghr: 0x4444_4444,
            gpioa_indr: 0,
            gpioa_outdr: 0,
            gpiob_cfglr: 0x4444_4444,
            gpiob_cfghr: 0x4444_4444,
            gpiob_indr: (1 << 5) | (1 << 11), // PB5 (~EN) & PB11 (USART3_RX) default HIGH idle at boot
            gpiob_outdr: 0,
            gpioc_cfghr: 0x4444_4444,
            gpioc_outdr: 0,
            tim1_ctlr1: 0,
            tim1_ctlr2: 0,
            tim1_dmaintenr: 0,
            tim1_intfr: 0,
            tim1_chctlr1: 0,
            tim1_chctlr2: 0,
            tim1_ccer: 0,
            tim1_psc: 0,
            tim1_atrlr: 0,
            tim1_rptcr: 0,
            tim1_swevgr_ug_count: 0,
            tim1_ccr: [0; 4],
            tim1_bdtr: 0,
            tim3_ctlr1: 0,
            tim3_smcfgr: 0,
            tim3_chctlr1: 0,
            tim3_ccer: 0,
            tim3_cnt: 0,
            tim3_psc: 0,
            tim3_atrlr: 0,
            adc1_statr: ADC_STATR_EOC | ADC_STATR_JEOC,
            adc1_ctlr1: 0,
            adc1_ctlr2: 0,
            adc1_isqr: 0,
            adc1_idatar1: 2048,
            adc1_idatar2: 1750, // ~35 C nominal die temp raw ADC (IN16 injected rank 2)
            adc1_rdatar: 1750,  // ~35 C nominal die temp raw ADC
            adc2_statr: ADC_STATR_EOC | ADC_STATR_JEOC,
            adc2_ctlr1: 0,
            adc2_ctlr2: 0,
            adc2_isqr: 0,
            adc2_idatar1: 2048,
            adc2_idatar2: 2728, // ~24.69 V nominal Vbus raw ADC (PA1 injected rank 2)
            adc2_rdatar: 2728,  // ~24.69 V nominal Vbus raw ADC
            spi1_ctlr1: 0,
            spi1_transfer_count: 0,
            adc_trigger_count: 0,
            encoder_15b: 0,
            encoder_timeout: false,
            usart3_statr: USART_STATR_TXE | USART_STATR_TC,
            usart3_brr: 0,
            usart3_ctlr1: 0,
            usart3_ctlr3: 0,
            dma1_ch3_cfgr: 0,
            dma1_ch3_cntr: 256,
            rx_dma_ring: [0u8; 256],
            tx_wire_capture: [0u8; 512],
            tx_wire_len: 0,
            pa0_was_high_during_tx: false,
            usart3_tx_fail: false,
            usart3_tc_fail: false,
            adc_jeoc_timeout: false,
            rcc_enforce_pll_lock: false,
            apb1_overclock_violation: false,
            usart3_baud_mismatch_during_tx: false,
            gated_periph_access_violation: false,
            adc2_dual_trigger_violation: false,
            adc_eoc_latency: 0,
            adc1_eoc_cnt: core::cell::Cell::new(0),
            adc2_eoc_cnt: core::cell::Cell::new(0),
            usart3_loopback_echo_on_re: false,
            iwdg_busy_reads: 0,
            iwdg_busy_cnt: core::cell::Cell::new(0),
            iwdg_ctlr: 0,
            iwdg_pscr: 0,
            iwdg_rldr: 0,
            iwdg_statr: 0,
            iwdg_reload_count: 0,
            pfic_ithresdr: 0,
            pfic_vtfidr: 0,
            pfic_vtfaddr: [0; 4],
            pfic_ienr2: 0,
            pfic_irer: [0; 4],
            pfic_iprr: [0; 4],
            pfic_iprior: [0u8; 64],
            pfic_sctlr: 0,
            stk_ctlr: 0,
            stk_sr: 0,
            stk_cycles: 0,
            ts_cal_word: (25u32 << 16) | 1430u32, // 1.43 V @ 25 C
            uid_words: [0x3322_1100, 0x7766_5544, 0xBBAA_9988],
            bootloader_magic_sram: BOOTLOADER_MAGIC_NORMAL_APP,
            flash_identity_2b00: [0xFF; 256],
            flash_cal_2c00: [0xFF; 1024],
        }
    }

    /// Dirty factory RS485 bootloader handoff preset: leaves `PLLON=1` on HSI/2 with locked
    /// `CFGR0`, dirty PFIC interrupts (`0xFFFF_FFFF`), non-zero timers/STK, `4`-poll ADC EOC
    /// latency, `USART3` sticky `FE` + loopback echo if `RE` is left on, and `IWDG` `PVU|RVU`
    /// busy countdown.
    pub fn dirty_bootloader_preset() -> Self {
        let mut s = Self::new();
        s.rcc_ctlr = RCC_CTLR_HSION
            | RCC_CTLR_HSIRDY
            | RCC_CTLR_HSEON
            | RCC_CTLR_HSERDY
            | RCC_CTLR_PLLON
            | RCC_CTLR_PLLRDY;
        s.rcc_cfgr0 = (0x04 << 18) | RCC_CFGR0_SW_PLL;
        s.rcc_enforce_pll_lock = true;
        s.pfic_ithresdr = 0x40;
        s.pfic_ienr2 = 0xFFFF_FFFF;
        s.adc1_statr = 0;
        s.adc2_statr = 0;
        s.adc_eoc_latency = 4;
        s.usart3_loopback_echo_on_re = true;
        s.usart3_statr = USART_STATR_TXE | USART_STATR_TC | USART_STATR_FE;
        s.iwdg_busy_reads = 3;
        s.tim1_ctlr1 = 0x1234;
        s.tim3_cnt = 0xBEEF;
        s.stk_cycles = 0x1234_5678_9ABC_DEF0;
        s
    }

    /// Push incoming RS485 wire bytes into the circular `256`-byte `DMA1_Channel3` RX ring,
    /// wrapping `CNTR` (`256 -> 1 -> 256`) identically to `CH32V303` circular DMA silicon!
    pub fn push_rs485_rx_bytes(&mut self, bytes: &[u8]) {
        assert_ne!(
            self.dma1_ch3_cfgr & (1 << 5),
            0,
            "DMA1_Channel3 must have CIRC=1 enabled"
        );
        for &b in bytes {
            let wr = ((256u32.saturating_sub(self.dma1_ch3_cntr)) & 0xFF) as usize;
            self.rx_dma_ring[wr] = b;
            self.dma1_ch3_cntr -= 1;
            if self.dma1_ch3_cntr == 0 {
                self.dma1_ch3_cntr = 256;
            }
        }
    }

    pub fn take_tx_bytes(&mut self) -> ([u8; 512], usize) {
        let out = self.tx_wire_capture;
        let n = self.tx_wire_len;
        self.tx_wire_len = 0;
        (out, n)
    }

    #[inline]
    pub fn set_pb5_enable_active_low(&mut self, enabled: bool) {
        let was_high = (self.gpiob_indr & (1 << 5)) != 0;
        if enabled {
            self.gpiob_indr &= !(1 << 5);
            if was_high
                && (self.exti_intenr & EXTI_LINE5_PB5_EN) != 0
                && (self.exti_ftenr & EXTI_LINE5_PB5_EN) != 0
            {
                self.exti_intfr |= EXTI_LINE5_PB5_EN;
            }
        } else {
            self.gpiob_indr |= 1 << 5;
        }
    }

    #[inline]
    pub fn set_step_dir_pins(&mut self, step_pb4_high: bool, dir_pb8_high: bool) {
        let was_dir_high = (self.gpiob_indr & (1 << 8)) != 0;
        if step_pb4_high {
            self.gpiob_indr |= 1 << 4;
        } else {
            self.gpiob_indr &= !(1 << 4);
        }
        if dir_pb8_high {
            self.gpiob_indr |= 1 << 8;
        } else {
            self.gpiob_indr &= !(1 << 8);
        }
        if dir_pb8_high != was_dir_high && (self.exti_intenr & EXTI_LINE8_PB8_DIR) != 0 {
            let trig = if dir_pb8_high {
                self.exti_rtenr
            } else {
                self.exti_ftenr
            };
            if (trig & EXTI_LINE8_PB8_DIR) != 0 {
                self.exti_intfr |= EXTI_LINE8_PB8_DIR;
            }
        }
    }

    #[inline]
    pub fn set_pb11_rx_idle_high(&mut self, idle_high: bool) {
        if idle_high {
            self.gpiob_indr |= 1 << 11;
        } else {
            self.gpiob_indr &= !(1 << 11);
        }
    }

    #[inline]
    pub fn hclk_hz(&self) -> u32 {
        let sysclk = match self.rcc_cfgr0 & RCC_CFGR0_SW_MASK {
            RCC_CFGR0_SW_HSI => 8_000_000,
            RCC_CFGR0_SW_HSE => 12_000_000,
            RCC_CFGR0_SW_PLL => 144_000_000,
            _ => 8_000_000,
        };
        let hpre = (self.rcc_cfgr0 & RCC_CFGR0_HPRE_MASK) >> 4;
        if hpre < 8 {
            sysclk
        } else {
            sysclk >> ((hpre - 7).min(3))
        }
    }

    #[inline]
    pub fn pclk1_hz(&self) -> u32 {
        let hclk = self.hclk_hz();
        let ppre1 = (self.rcc_cfgr0 >> 8) & 0x07;
        match ppre1 {
            0..=3 => hclk,
            4 => hclk / 2,
            5 => hclk / 4,
            6 => hclk / 8,
            _ => hclk / 16,
        }
    }

    #[inline]
    pub fn pb9_bridge_gate_high(&self) -> bool {
        (self.gpiob_outdr & (1 << 9)) != 0
    }

    #[inline]
    pub fn pb3_stall_pin_high(&self) -> bool {
        (self.gpiob_outdr & (1 << 3)) != 0
    }

    #[inline]
    pub fn pa0_rs485_de_high(&self) -> bool {
        (self.gpioa_outdr & (1 << 0)) != 0
    }
}

impl ChipIo for SimCh32v303Io {
    fn read_u32(&self, addr: u32) -> u32 {
        assert_eq!(addr & 3, 0, "misaligned 32-bit read at 0x{addr:08x}");
        match addr {
            a if a == RCC_BASE + RCC_CTLR_OFF => {
                let mut ctlr =
                    self.rcc_ctlr & !(RCC_CTLR_HSIRDY | RCC_CTLR_HSERDY | RCC_CTLR_PLLRDY);
                if (ctlr & RCC_CTLR_HSION) != 0 {
                    ctlr |= RCC_CTLR_HSIRDY;
                }
                if (ctlr & RCC_CTLR_HSEON) != 0 {
                    ctlr |= RCC_CTLR_HSERDY;
                }
                if (ctlr & RCC_CTLR_PLLON) != 0 {
                    ctlr |= RCC_CTLR_PLLRDY;
                }
                ctlr
            }
            a if a == RCC_BASE + RCC_CFGR0_OFF => {
                let sw = self.rcc_cfgr0 & RCC_CFGR0_SW_MASK;
                (self.rcc_cfgr0 & !RCC_CFGR0_SWS_MASK) | ((sw << 2) & RCC_CFGR0_SWS_MASK)
            }
            a if a == RCC_BASE + RCC_APB2PRSTR_OFF => self.rcc_apb2prstr,
            a if a == RCC_BASE + RCC_APB1PRSTR_OFF => self.rcc_apb1prstr,
            a if a == RCC_BASE + RCC_AHBPCENR_OFF => self.rcc_ahbpcenr,
            a if a == RCC_BASE + RCC_APB2PCENR_OFF => self.rcc_apb2pcenr,
            a if a == RCC_BASE + RCC_APB1PCENR_OFF => self.rcc_apb1pcenr,
            a if a == FLASH_R_BASE + FLASH_ACTLR_OFF => self.flash_actlr,
            a if a == AFIO_BASE + AFIO_PCFR1_OFF => self.afio_pcfr1,
            a if a == AFIO_BASE + AFIO_EXTICR2_OFF => self.afio_exticr2,
            a if a == AFIO_BASE + AFIO_EXTICR3_OFF => self.afio_exticr3,
            a if a == EXTI_BASE + EXTI_INTENR_OFF => self.exti_intenr,
            a if a == EXTI_BASE + EXTI_EVENR_OFF => self.exti_evenr,
            a if a == EXTI_BASE + EXTI_RTENR_OFF => self.exti_rtenr,
            a if a == EXTI_BASE + EXTI_FTENR_OFF => self.exti_ftenr,
            a if a == EXTI_BASE + EXTI_INTFR_OFF => self.exti_intfr,
            a if a == GPIOA_BASE + GPIO_CFGLR_OFF => self.gpioa_cfglr,
            a if a == GPIOA_BASE + GPIO_CFGHR_OFF => self.gpioa_cfghr,
            a if a == GPIOA_BASE + GPIO_INDR_OFF => self.gpioa_indr,
            a if a == GPIOA_BASE + GPIO_OUTDR_OFF => self.gpioa_outdr,
            a if a == GPIOB_BASE + GPIO_CFGLR_OFF => self.gpiob_cfglr,
            a if a == GPIOB_BASE + GPIO_CFGHR_OFF => self.gpiob_cfghr,
            a if a == GPIOB_BASE + GPIO_INDR_OFF => self.gpiob_indr,
            a if a == GPIOB_BASE + GPIO_OUTDR_OFF => self.gpiob_outdr,
            a if a == GPIOC_BASE + GPIO_CFGHR_OFF => self.gpioc_cfghr,
            a if a == GPIOC_BASE + GPIO_OUTDR_OFF => self.gpioc_outdr,
            a if a == TIM1_BASE + TIM_CTLR1_OFF => self.tim1_ctlr1,
            a if a == TIM1_BASE + TIM_CTLR2_OFF => self.tim1_ctlr2,
            a if a == TIM1_BASE + TIM_DMAINTENR_OFF => self.tim1_dmaintenr,
            a if a == TIM1_BASE + TIM_INTFR_OFF => self.tim1_intfr,
            a if a == TIM1_BASE + TIM_CHCTLR1_OFF => self.tim1_chctlr1,
            a if a == TIM1_BASE + TIM_CHCTLR2_OFF => self.tim1_chctlr2,
            a if a == TIM1_BASE + TIM_CCER_OFF => self.tim1_ccer,
            a if a == TIM1_BASE + TIM_PSC_OFF => self.tim1_psc,
            a if a == TIM1_BASE + TIM_ATRLR_OFF => self.tim1_atrlr,
            a if a == TIM1_BASE + TIM_RPTCR_OFF => self.tim1_rptcr,
            a if a == TIM1_BASE + TIM_CH1CVR_OFF => self.tim1_ccr[0],
            a if a == TIM1_BASE + TIM_CH2CVR_OFF => self.tim1_ccr[1],
            a if a == TIM1_BASE + TIM_CH3CVR_OFF => self.tim1_ccr[2],
            a if a == TIM1_BASE + TIM_CH4CVR_OFF => self.tim1_ccr[3],
            a if a == TIM1_BASE + TIM_BDTR_OFF => self.tim1_bdtr,
            a if a == TIM3_BASE + TIM_CTLR1_OFF => self.tim3_ctlr1,
            a if a == TIM3_BASE + TIM_SMCFGR_OFF => self.tim3_smcfgr,
            a if a == TIM3_BASE + TIM_CHCTLR1_OFF => self.tim3_chctlr1,
            a if a == TIM3_BASE + TIM_CCER_OFF => self.tim3_ccer,
            a if a == TIM3_BASE + TIM_CNT_OFF => self.tim3_cnt & 0xFFFF,
            a if a == TIM3_BASE + TIM_PSC_OFF => self.tim3_psc,
            a if a == TIM3_BASE + TIM_ATRLR_OFF => self.tim3_atrlr,
            a if a == ADC1_BASE + ADC_STATR_OFF => {
                let jeoc_bit = if self.adc_jeoc_timeout {
                    0
                } else {
                    ADC_STATR_JEOC
                };
                let mut st = (self.adc1_statr & !ADC_STATR_JEOC) | jeoc_bit;
                let rem = self.adc1_eoc_cnt.get();
                if rem > 0 {
                    self.adc1_eoc_cnt.set(rem - 1);
                    st &= !ADC_STATR_EOC;
                } else if self.adc_eoc_latency > 0 && (self.adc1_ctlr2 & ADC_CTLR2_SWSTART) != 0 {
                    st |= ADC_STATR_EOC;
                }
                st
            }
            a if a == ADC1_BASE + ADC_CTLR1_OFF => self.adc1_ctlr1,
            a if a == ADC1_BASE + ADC_CTLR2_OFF => {
                self.adc1_ctlr2 & !(ADC_CTLR2_CAL | ADC_CTLR2_RSTCAL)
            }
            a if a == ADC1_BASE + ADC_ISQR_OFF => self.adc1_isqr,
            a if a == ADC1_BASE + ADC_IDATAR1_OFF => {
                if (self.adc1_isqr & (3 << 20)) == 0 && ((self.adc1_isqr >> 15) & 0x1F) == 16 {
                    self.adc1_idatar2 & 0x0FFF
                } else {
                    self.adc1_idatar1 & 0x0FFF
                }
            }
            a if a == ADC1_BASE + ADC_IDATAR2_OFF => self.adc1_idatar2 & 0x0FFF,
            a if a == ADC1_BASE + ADC_RDATAR_OFF => self.adc1_rdatar & 0x0FFF,
            a if a == ADC2_BASE + ADC_STATR_OFF => {
                let jeoc_bit = if self.adc_jeoc_timeout {
                    0
                } else {
                    ADC_STATR_JEOC
                };
                let mut st = (self.adc2_statr & !ADC_STATR_JEOC) | jeoc_bit;
                let rem = self.adc2_eoc_cnt.get();
                if rem > 0 {
                    self.adc2_eoc_cnt.set(rem - 1);
                    st &= !ADC_STATR_EOC;
                } else if self.adc_eoc_latency > 0 && (self.adc2_ctlr2 & ADC_CTLR2_SWSTART) != 0 {
                    st |= ADC_STATR_EOC;
                }
                st
            }
            a if a == ADC2_BASE + ADC_CTLR1_OFF => self.adc2_ctlr1,
            a if a == ADC2_BASE + ADC_CTLR2_OFF => {
                self.adc2_ctlr2 & !(ADC_CTLR2_CAL | ADC_CTLR2_RSTCAL)
            }
            a if a == ADC2_BASE + ADC_ISQR_OFF => self.adc2_isqr,
            a if a == ADC2_BASE + ADC_IDATAR1_OFF => {
                if (self.adc2_isqr & (3 << 20)) == 0 && ((self.adc2_isqr >> 15) & 0x1F) == 1 {
                    self.adc2_idatar2 & 0x0FFF
                } else {
                    self.adc2_idatar1 & 0x0FFF
                }
            }
            a if a == ADC2_BASE + ADC_IDATAR2_OFF => self.adc2_idatar2 & 0x0FFF,
            a if a == ADC2_BASE + ADC_RDATAR_OFF => self.adc2_rdatar & 0x0FFF,
            a if a == SPI1_BASE + SPI_CTLR1_OFF => self.spi1_ctlr1,
            a if a == USART3_BASE + USART_STATR_OFF => self.usart3_statr,
            a if a == USART3_BASE + USART_DATAR_OFF => 0,
            a if a == USART3_BASE + USART_BRR_OFF => self.usart3_brr,
            a if a == USART3_BASE + USART_CTLR1_OFF => self.usart3_ctlr1,
            a if a == USART3_BASE + USART_CTLR3_OFF => self.usart3_ctlr3,
            a if a == DMA1_CH3_BASE + DMA_CFGR_OFF => self.dma1_ch3_cfgr,
            a if a == DMA1_CH3_BASE + DMA_CNTR_OFF => self.dma1_ch3_cntr,
            a if a == IWDG_BASE + IWDG_CTLR_OFF => self.iwdg_ctlr,
            a if a == IWDG_BASE + IWDG_PSCR_OFF => self.iwdg_pscr,
            a if a == IWDG_BASE + IWDG_RLDR_OFF => self.iwdg_rldr,
            a if a == IWDG_BASE + IWDG_STATR_OFF => {
                let rem = self.iwdg_busy_cnt.get();
                if rem > 0 {
                    self.iwdg_busy_cnt.set(rem - 1);
                    IWDG_STATR_PVU_RVU
                } else {
                    self.iwdg_statr
                }
            }
            a if a == PFIC_BASE + PFIC_ITHRESDR_OFF => self.pfic_ithresdr,
            a if a == PFIC_BASE + PFIC_VTFIDR_OFF => self.pfic_vtfidr,
            a if a == PFIC_BASE + PFIC_VTFADDRR0_OFF => self.pfic_vtfaddr[0],
            a if a == PFIC_BASE + PFIC_VTFADDRR1_OFF => self.pfic_vtfaddr[1],
            a if a == PFIC_BASE + PFIC_VTFADDRR2_OFF => self.pfic_vtfaddr[2],
            a if a == PFIC_BASE + PFIC_VTFADDRR3_OFF => self.pfic_vtfaddr[3],
            a if a == PFIC_BASE + PFIC_IENR2_OFF => self.pfic_ienr2,
            a if a == PFIC_BASE + PFIC_IRER1_OFF => self.pfic_irer[0],
            a if a == PFIC_BASE + PFIC_IRER2_OFF => self.pfic_irer[1],
            a if a == PFIC_BASE + PFIC_IRER3_OFF => self.pfic_irer[2],
            a if a == PFIC_BASE + PFIC_IRER4_OFF => self.pfic_irer[3],
            a if a == PFIC_BASE + PFIC_IPRR1_OFF => self.pfic_iprr[0],
            a if a == PFIC_BASE + PFIC_IPRR2_OFF => self.pfic_iprr[1],
            a if a == PFIC_BASE + PFIC_IPRR3_OFF => self.pfic_iprr[2],
            a if a == PFIC_BASE + PFIC_IPRR4_OFF => self.pfic_iprr[3],
            a if a == PFIC_BASE + PFIC_SCTLR_OFF => self.pfic_sctlr,
            a if a == STK_BASE + STK_CTLR_OFF => self.stk_ctlr,
            a if a == STK_BASE + STK_SR_OFF => self.stk_sr,
            a if a == STK_BASE + STK_CNTL_OFF => self.stk_cycles as u32,
            a if a == STK_BASE + STK_CNTH_OFF => (self.stk_cycles >> 32) as u32,
            TS_CAL_ADDR => self.ts_cal_word,
            a if a == UID_BASE_ADDR => self.uid_words[0],
            a if a == UID_BASE_ADDR + 4 => self.uid_words[1],
            a if a == UID_BASE_ADDR + 8 => self.uid_words[2],
            a if (FACTORY_IDENTITY_FLASH_ADDR..FACTORY_IDENTITY_FLASH_ADDR + 253).contains(&a) => {
                let o = (a - FACTORY_IDENTITY_FLASH_ADDR) as usize;
                u32::from_le_bytes([
                    self.flash_identity_2b00[o],
                    self.flash_identity_2b00[o + 1],
                    self.flash_identity_2b00[o + 2],
                    self.flash_identity_2b00[o + 3],
                ])
            }
            a if (FACTORY_PARAM_FLASH_ADDR..FACTORY_PARAM_FLASH_ADDR + 1021).contains(&a) => {
                let o = (a - FACTORY_PARAM_FLASH_ADDR) as usize;
                u32::from_le_bytes([
                    self.flash_cal_2c00[o],
                    self.flash_cal_2c00[o + 1],
                    self.flash_cal_2c00[o + 2],
                    self.flash_cal_2c00[o + 3],
                ])
            }
            _ => 0,
        }
    }

    fn write_u32(&mut self, addr: u32, val: u32) {
        assert_eq!(addr & 3, 0, "misaligned 32-bit write at 0x{addr:08x}");
        match addr {
            a if a == RCC_BASE + RCC_CTLR_OFF => self.rcc_ctlr = val,
            a if a == RCC_BASE + RCC_CFGR0_OFF => {
                if self.rcc_enforce_pll_lock && (self.rcc_ctlr & RCC_CTLR_PLLON) != 0 {
                    const PLL_LOCK_MASK: u32 = 0x003F_0000;
                    self.rcc_cfgr0 = (self.rcc_cfgr0 & PLL_LOCK_MASK) | (val & !PLL_LOCK_MASK);
                } else {
                    self.rcc_cfgr0 = val;
                }
                if self.pclk1_hz() > 72_000_000 {
                    self.apb1_overclock_violation = true;
                }
            }
            a if a == RCC_BASE + RCC_APB2PRSTR_OFF => self.rcc_apb2prstr = val,
            a if a == RCC_BASE + RCC_APB1PRSTR_OFF => self.rcc_apb1prstr = val,
            a if a == RCC_BASE + RCC_AHBPCENR_OFF => self.rcc_ahbpcenr = val,
            a if a == RCC_BASE + RCC_APB2PCENR_OFF => self.rcc_apb2pcenr = val,
            a if a == RCC_BASE + RCC_APB1PCENR_OFF => self.rcc_apb1pcenr = val,
            a if a == FLASH_R_BASE + FLASH_ACTLR_OFF => self.flash_actlr = val,
            a if a == AFIO_BASE + AFIO_PCFR1_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_AFIOEN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                self.afio_pcfr1 = val;
            }
            a if a == AFIO_BASE + AFIO_EXTICR2_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_AFIOEN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                self.afio_exticr2 = val;
            }
            a if a == AFIO_BASE + AFIO_EXTICR3_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_AFIOEN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                self.afio_exticr3 = val;
            }
            a if a == EXTI_BASE + EXTI_INTENR_OFF => self.exti_intenr = val,
            a if a == EXTI_BASE + EXTI_EVENR_OFF => self.exti_evenr = val,
            a if a == EXTI_BASE + EXTI_RTENR_OFF => self.exti_rtenr = val,
            a if a == EXTI_BASE + EXTI_FTENR_OFF => self.exti_ftenr = val,
            a if a == EXTI_BASE + EXTI_INTFR_OFF => self.exti_intfr &= !val,
            a if a == GPIOA_BASE + GPIO_CFGLR_OFF => self.gpioa_cfglr = val,
            a if a == GPIOA_BASE + GPIO_CFGHR_OFF => self.gpioa_cfghr = val,
            a if a == GPIOA_BASE + GPIO_OUTDR_OFF => self.gpioa_outdr = val & 0xFFFF,
            a if a == GPIOA_BASE + GPIO_BSHR_OFF => {
                let set = val & 0xFFFF;
                let clr = (val >> 16) & 0xFFFF;
                self.gpioa_outdr = (self.gpioa_outdr | set) & !clr;
            }
            a if a == GPIOA_BASE + GPIO_BCR_OFF => {
                self.gpioa_outdr &= !(val & 0xFFFF);
            }
            a if a == GPIOB_BASE + GPIO_CFGLR_OFF => self.gpiob_cfglr = val,
            a if a == GPIOB_BASE + GPIO_CFGHR_OFF => self.gpiob_cfghr = val,
            a if a == GPIOB_BASE + GPIO_OUTDR_OFF => self.gpiob_outdr = val & 0xFFFF,
            a if a == GPIOB_BASE + GPIO_BSHR_OFF => {
                let set = val & 0xFFFF;
                let clr = (val >> 16) & 0xFFFF;
                self.gpiob_outdr = (self.gpiob_outdr | set) & !clr;
            }
            a if a == GPIOB_BASE + GPIO_BCR_OFF => {
                self.gpiob_outdr &= !(val & 0xFFFF);
            }
            a if a == GPIOC_BASE + GPIO_CFGHR_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_IOPCEN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                self.gpioc_cfghr = val;
            }
            a if a == GPIOC_BASE + GPIO_BSHR_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_IOPCEN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                let set = val & 0xFFFF;
                let clr = (val >> 16) & 0xFFFF;
                self.gpioc_outdr = (self.gpioc_outdr | set) & !clr;
            }
            a if a == GPIOC_BASE + GPIO_BCR_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_IOPCEN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                self.gpioc_outdr &= !(val & 0xFFFF);
            }
            a if a == TIM1_BASE + TIM_CTLR1_OFF => self.tim1_ctlr1 = val,
            a if a == TIM1_BASE + TIM_CTLR2_OFF => self.tim1_ctlr2 = val,
            a if a == TIM1_BASE + TIM_DMAINTENR_OFF => self.tim1_dmaintenr = val,
            a if a == TIM1_BASE + TIM_INTFR_OFF => self.tim1_intfr = val,
            a if a == TIM1_BASE + TIM_SWEVGR_OFF => {
                if (val & TIM_SWEVGR_UG) != 0 {
                    self.tim1_swevgr_ug_count = self.tim1_swevgr_ug_count.wrapping_add(1);
                    self.tim1_intfr |= TIM_INTFR_UIF;
                }
            }
            a if a == TIM1_BASE + TIM_CHCTLR1_OFF => self.tim1_chctlr1 = val,
            a if a == TIM1_BASE + TIM_CHCTLR2_OFF => self.tim1_chctlr2 = val,
            a if a == TIM1_BASE + TIM_CCER_OFF => self.tim1_ccer = val,
            a if a == TIM1_BASE + TIM_PSC_OFF => self.tim1_psc = val,
            a if a == TIM1_BASE + TIM_ATRLR_OFF => self.tim1_atrlr = val,
            a if a == TIM1_BASE + TIM_RPTCR_OFF => self.tim1_rptcr = val,
            a if a == TIM1_BASE + TIM_CH1CVR_OFF => self.tim1_ccr[0] = val,
            a if a == TIM1_BASE + TIM_CH2CVR_OFF => self.tim1_ccr[1] = val,
            a if a == TIM1_BASE + TIM_CH3CVR_OFF => self.tim1_ccr[2] = val,
            a if a == TIM1_BASE + TIM_CH4CVR_OFF => self.tim1_ccr[3] = val,
            a if a == TIM1_BASE + TIM_BDTR_OFF => self.tim1_bdtr = val,
            a if a == TIM3_BASE + TIM_CTLR1_OFF => self.tim3_ctlr1 = val,
            a if a == TIM3_BASE + TIM_SMCFGR_OFF => self.tim3_smcfgr = val,
            a if a == TIM3_BASE + TIM_CHCTLR1_OFF => self.tim3_chctlr1 = val,
            a if a == TIM3_BASE + TIM_CCER_OFF => self.tim3_ccer = val,
            a if a == TIM3_BASE + TIM_CNT_OFF => self.tim3_cnt = val & 0xFFFF,
            a if a == TIM3_BASE + TIM_PSC_OFF => self.tim3_psc = val,
            a if a == TIM3_BASE + TIM_ATRLR_OFF => self.tim3_atrlr = val,
            a if a == ADC1_BASE + ADC_STATR_OFF => self.adc1_statr &= val,
            a if a == ADC1_BASE + ADC_CTLR1_OFF => self.adc1_ctlr1 = val,
            a if a == ADC1_BASE + ADC_ISQR_OFF => self.adc1_isqr = val,
            a if a == ADC1_BASE + ADC_CTLR2_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_ADC1EN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                self.adc1_ctlr2 = val;
                if (val & ADC_CTLR2_CAL) != 0 {
                    // Simulate CH32V303 hardware CAL writing calibration offset (~2055) to RDATAR + EOC
                    self.adc1_rdatar = 2055;
                    self.adc1_statr |= ADC_STATR_EOC;
                }
                if (val & ADC_CTLR2_SWSTART) != 0 {
                    if self.adc_eoc_latency > 0 {
                        self.adc1_statr &= !ADC_STATR_EOC;
                        self.adc1_eoc_cnt.set(self.adc_eoc_latency);
                    } else {
                        self.adc1_statr |= ADC_STATR_EOC;
                    }
                }
                if (val & ADC_CTLR2_JSWSTART) != 0 {
                    self.adc_trigger_count = self.adc_trigger_count.wrapping_add(1);
                    self.adc1_statr |= ADC_STATR_JEOC;
                    if (self.adc1_ctlr1 & ADC_CTLR1_DUALMOD_INJEC_SIMULT) != 0
                        && (self.adc2_ctlr2 & ADC_CTLR2_JEXTTRIG) != 0
                    {
                        self.adc2_statr |= ADC_STATR_JEOC;
                    }
                }
            }
            a if a == ADC2_BASE + ADC_STATR_OFF => self.adc2_statr &= val,
            a if a == ADC2_BASE + ADC_CTLR1_OFF => self.adc2_ctlr1 = val,
            a if a == ADC2_BASE + ADC_ISQR_OFF => self.adc2_isqr = val,
            a if a == ADC2_BASE + ADC_CTLR2_OFF => {
                if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_ADC2EN) == 0 {
                    self.gated_periph_access_violation = true;
                }
                if (self.adc1_ctlr1 & ADC_CTLR1_DUALMOD_INJEC_SIMULT) != 0
                    && (val & ADC_CTLR2_JEXTTRIG) != 0
                    && (val & ADC_CTLR2_JEXTSEL_SW) == 0
                {
                    self.adc2_dual_trigger_violation = true;
                }
                self.adc2_ctlr2 = val;
                if (val & ADC_CTLR2_CAL) != 0 {
                    // Simulate CH32V303 hardware CAL writing calibration offset (~2055) to RDATAR + EOC
                    self.adc2_rdatar = 2055;
                    self.adc2_statr |= ADC_STATR_EOC;
                }
                if (val & ADC_CTLR2_SWSTART) != 0 {
                    if self.adc_eoc_latency > 0 {
                        self.adc2_statr &= !ADC_STATR_EOC;
                        self.adc2_eoc_cnt.set(self.adc_eoc_latency);
                    } else {
                        self.adc2_statr |= ADC_STATR_EOC;
                    }
                }
                if (val & ADC_CTLR2_JSWSTART) != 0 {
                    self.adc2_statr |= ADC_STATR_JEOC;
                }
            }
            a if a == SPI1_BASE + SPI_CTLR1_OFF => self.spi1_ctlr1 = val,
            a if a == USART3_BASE + USART_STATR_OFF => self.usart3_statr = val,
            a if a == USART3_BASE + USART_BRR_OFF => {
                if (self.usart3_ctlr1 & USART_CTLR1_UE) != 0 {
                    self.usart3_baud_mismatch_during_tx = true;
                } else {
                    self.usart3_brr = val;
                }
            }
            a if a == USART3_BASE + USART_CTLR1_OFF => self.usart3_ctlr1 = val,
            a if a == USART3_BASE + USART_CTLR3_OFF => self.usart3_ctlr3 = val,
            a if a == DMA1_CH3_BASE + DMA_CFGR_OFF => self.dma1_ch3_cfgr = val,
            a if a == DMA1_CH3_BASE + DMA_CNTR_OFF => self.dma1_ch3_cntr = val,
            a if a == IWDG_BASE + IWDG_CTLR_OFF => {
                self.iwdg_ctlr = val;
                if val == IWDG_KEY_RELOAD {
                    self.iwdg_reload_count = self.iwdg_reload_count.wrapping_add(1);
                }
            }
            a if a == IWDG_BASE + IWDG_PSCR_OFF => {
                self.iwdg_pscr = val;
                if self.iwdg_busy_reads > 0 {
                    self.iwdg_busy_cnt.set(self.iwdg_busy_reads);
                }
            }
            a if a == IWDG_BASE + IWDG_RLDR_OFF => {
                self.iwdg_rldr = val;
                if self.iwdg_busy_reads > 0 {
                    self.iwdg_busy_cnt.set(self.iwdg_busy_reads);
                }
            }
            a if a == IWDG_BASE + IWDG_STATR_OFF => self.iwdg_statr = val,
            a if a == PFIC_BASE + PFIC_ITHRESDR_OFF => self.pfic_ithresdr = val,
            a if a == PFIC_BASE + PFIC_VTFIDR_OFF => self.pfic_vtfidr = val,
            a if a == PFIC_BASE + PFIC_VTFADDRR0_OFF => self.pfic_vtfaddr[0] = val,
            a if a == PFIC_BASE + PFIC_VTFADDRR1_OFF => self.pfic_vtfaddr[1] = val,
            a if a == PFIC_BASE + PFIC_VTFADDRR2_OFF => self.pfic_vtfaddr[2] = val,
            a if a == PFIC_BASE + PFIC_VTFADDRR3_OFF => self.pfic_vtfaddr[3] = val,
            a if a == PFIC_BASE + PFIC_IENR2_OFF => self.pfic_ienr2 |= val,
            a if a == PFIC_BASE + PFIC_IRER1_OFF => self.pfic_irer[0] |= val,
            a if a == PFIC_BASE + PFIC_IRER2_OFF => {
                self.pfic_irer[1] |= val;
                self.pfic_ienr2 &= !val;
            }
            a if a == PFIC_BASE + PFIC_IRER3_OFF => self.pfic_irer[2] |= val,
            a if a == PFIC_BASE + PFIC_IRER4_OFF => self.pfic_irer[3] |= val,
            a if a == PFIC_BASE + PFIC_IPRR1_OFF => self.pfic_iprr[0] |= val,
            a if a == PFIC_BASE + PFIC_IPRR2_OFF => self.pfic_iprr[1] |= val,
            a if a == PFIC_BASE + PFIC_IPRR3_OFF => self.pfic_iprr[2] |= val,
            a if a == PFIC_BASE + PFIC_IPRR4_OFF => self.pfic_iprr[3] |= val,
            a if a == PFIC_BASE + PFIC_SCTLR_OFF => self.pfic_sctlr = val,
            a if a == STK_BASE + STK_CTLR_OFF => self.stk_ctlr = val,
            a if a == STK_BASE + STK_SR_OFF => self.stk_sr = val,
            a if a == STK_BASE + STK_CNTL_OFF => {
                self.stk_cycles = (self.stk_cycles & 0xFFFF_FFFF_0000_0000) | (val as u64);
            }
            a if a == STK_BASE + STK_CNTH_OFF => {
                self.stk_cycles = (self.stk_cycles & 0x0000_0000_FFFF_FFFF) | ((val as u64) << 32);
            }
            _ => {}
        }
    }

    fn read_u16(&self, addr: u32) -> u16 {
        assert_eq!(addr & 1, 0, "misaligned 16-bit read at 0x{addr:08x}");
        match addr {
            BOOTLOADER_MAGIC_SRAM_ADDR => self.bootloader_magic_sram,
            a if (FACTORY_IDENTITY_FLASH_ADDR..FACTORY_IDENTITY_FLASH_ADDR + 255).contains(&a) => {
                let o = (a - FACTORY_IDENTITY_FLASH_ADDR) as usize;
                u16::from_le_bytes([self.flash_identity_2b00[o], self.flash_identity_2b00[o + 1]])
            }
            a if (FACTORY_PARAM_FLASH_ADDR..FACTORY_PARAM_FLASH_ADDR + 1023).contains(&a) => {
                let o = (a - FACTORY_PARAM_FLASH_ADDR) as usize;
                u16::from_le_bytes([self.flash_cal_2c00[o], self.flash_cal_2c00[o + 1]])
            }
            _ => 0,
        }
    }

    fn write_u16(&mut self, addr: u32, val: u16) {
        assert_eq!(addr & 1, 0, "misaligned 16-bit write at 0x{addr:08x}");
        if addr == BOOTLOADER_MAGIC_SRAM_ADDR {
            self.bootloader_magic_sram = val;
        }
    }

    fn read_u8(&self, addr: u32) -> u8 {
        match addr {
            a if (FACTORY_IDENTITY_FLASH_ADDR..FACTORY_IDENTITY_FLASH_ADDR + 256).contains(&a) => {
                self.flash_identity_2b00[(a - FACTORY_IDENTITY_FLASH_ADDR) as usize]
            }
            a if (FACTORY_PARAM_FLASH_ADDR..FACTORY_PARAM_FLASH_ADDR + 1024).contains(&a) => {
                self.flash_cal_2c00[(a - FACTORY_PARAM_FLASH_ADDR) as usize]
            }
            a if (PFIC_BASE + PFIC_IPRIOR_OFF..PFIC_BASE + PFIC_IPRIOR_OFF + 64).contains(&a) => {
                self.pfic_iprior[(a - (PFIC_BASE + PFIC_IPRIOR_OFF)) as usize]
            }
            _ => 0,
        }
    }

    fn write_u8(&mut self, addr: u32, val: u8) {
        if (PFIC_BASE + PFIC_IPRIOR_OFF..PFIC_BASE + PFIC_IPRIOR_OFF + 64).contains(&addr) {
            self.pfic_iprior[(addr - (PFIC_BASE + PFIC_IPRIOR_OFF)) as usize] = val;
        }
    }

    fn read_rx_dma_byte(&self, idx: u8) -> u8 {
        self.rx_dma_ring[idx as usize]
    }

    fn bind_rx_dma_ring(&mut self) {
        self.dma1_ch3_cntr = 256;
        self.dma1_ch3_cfgr = DMA_CFGR_CIRCULAR_RX_HIGH;
    }

    fn spi1_transfer4(&mut self, tx: [u8; 4]) -> Option<[u8; 4]> {
        if self.rcc_apb2pcenr != 0 && (self.rcc_apb2pcenr & RCC_APB2_SPI1EN) == 0 {
            self.gated_periph_access_violation = true;
        }
        self.spi1_transfer_count = self.spi1_transfer_count.wrapping_add(1);
        if self.encoder_timeout {
            return None;
        }
        // MagnTek MT6826S / MT6835 burst read `[0x30, 0x03, 0x00, 0x00]` -> 15-bit angle << 1
        if tx[0] == 0x30 && tx[1] == 0x03 {
            let shifted = (self.encoder_15b & 0x7FFF) << 1;
            Some([0x00, 0x00, (shifted >> 8) as u8, (shifted & 0xFF) as u8])
        } else {
            Some([0u8; 4])
        }
    }

    fn usart3_tx_byte(&mut self, byte: u8) -> bool {
        if self.usart3_tx_fail {
            return false;
        }
        if self.usart3_brr != 0 {
            let baud = self.pclk1_hz() / self.usart3_brr;
            let valid_baud = (224_640..=236_160).contains(&baud)
                || (609_375..=640_625).contains(&baud)
                || (1_218_750..=1_281_250).contains(&baud);
            if !valid_baud {
                self.usart3_baud_mismatch_during_tx = true;
            }
        }
        if self.pa0_rs485_de_high() {
            self.pa0_was_high_during_tx = true;
        }
        if self.usart3_loopback_echo_on_re
            && (self.usart3_ctlr1 & USART_CTLR1_RE) != 0
            && (self.dma1_ch3_cfgr & (1 << 5)) != 0
        {
            self.push_rs485_rx_bytes(&[byte]);
        }
        if self.tx_wire_len < self.tx_wire_capture.len() {
            self.tx_wire_capture[self.tx_wire_len] = byte;
            self.tx_wire_len += 1;
        }
        true
    }

    fn usart3_wait_tc(&self) -> bool {
        !self.usart3_tc_fail
    }

    fn delay_cycles(&mut self, cycles: u32) {
        self.stk_cycles = self.stk_cycles.wrapping_add(cycles as u64);
    }

    fn usart3_clear_error_flags(&mut self) {
        if (self.usart3_statr & USART_STATR_ERR_MASK) != 0
            && ((self.usart3_statr & USART_STATR_ORE) != 0
                || (self.usart3_statr & USART_STATR_RXNE) == 0)
        {
            self.usart3_statr &= !USART_STATR_ERR_MASK;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_ch32v303_io_mmio_registers_spi_timeout_and_fallbacks_roundtrip() {
        let mut io = SimCh32v303Io::default();

        // Exercise 32-bit peripheral register reads across RCC, AFIO, EXTI, GPIO, TIM, ADC, SPI, USART, DMA, IWDG, PFIC, STK, UID
        let probe_addrs = [
            RCC_BASE + RCC_CTLR_OFF,
            RCC_BASE + RCC_CFGR0_OFF,
            RCC_BASE + RCC_APB2PRSTR_OFF,
            RCC_BASE + RCC_APB1PRSTR_OFF,
            RCC_BASE + RCC_AHBPCENR_OFF,
            RCC_BASE + RCC_APB2PCENR_OFF,
            RCC_BASE + RCC_APB1PCENR_OFF,
            FLASH_R_BASE + FLASH_ACTLR_OFF,
            AFIO_BASE + AFIO_PCFR1_OFF,
            AFIO_BASE + AFIO_EXTICR3_OFF,
            EXTI_BASE + EXTI_INTENR_OFF,
            EXTI_BASE + EXTI_RTENR_OFF,
            EXTI_BASE + EXTI_FTENR_OFF,
            EXTI_BASE + EXTI_INTFR_OFF,
            GPIOA_BASE + GPIO_CFGLR_OFF,
            GPIOA_BASE + GPIO_CFGHR_OFF,
            GPIOA_BASE + GPIO_INDR_OFF,
            GPIOA_BASE + GPIO_OUTDR_OFF,
            GPIOB_BASE + GPIO_CFGLR_OFF,
            GPIOB_BASE + GPIO_CFGHR_OFF,
            GPIOB_BASE + GPIO_INDR_OFF,
            GPIOB_BASE + GPIO_OUTDR_OFF,
            GPIOC_BASE + GPIO_CFGHR_OFF,
            GPIOC_BASE + GPIO_OUTDR_OFF,
            TIM1_BASE + TIM_CTLR1_OFF,
            TIM1_BASE + TIM_CTLR2_OFF,
            TIM1_BASE + TIM_DMAINTENR_OFF,
            TIM1_BASE + TIM_INTFR_OFF,
            TIM1_BASE + TIM_CHCTLR1_OFF,
            TIM1_BASE + TIM_CHCTLR2_OFF,
            TIM1_BASE + TIM_CCER_OFF,
            TIM1_BASE + TIM_PSC_OFF,
            TIM1_BASE + TIM_ATRLR_OFF,
            TIM1_BASE + TIM_CH1CVR_OFF,
            TIM1_BASE + TIM_CH2CVR_OFF,
            TIM1_BASE + TIM_CH3CVR_OFF,
            TIM1_BASE + TIM_CH4CVR_OFF,
            TIM1_BASE + TIM_BDTR_OFF,
            TIM3_BASE + TIM_CTLR1_OFF,
            TIM3_BASE + TIM_SMCFGR_OFF,
            TIM3_BASE + TIM_CHCTLR1_OFF,
            TIM3_BASE + TIM_CCER_OFF,
            TIM3_BASE + TIM_CNT_OFF,
            TIM3_BASE + TIM_PSC_OFF,
            TIM3_BASE + TIM_ATRLR_OFF,
            ADC1_BASE + ADC_STATR_OFF,
            ADC1_BASE + ADC_CTLR1_OFF,
            ADC1_BASE + ADC_CTLR2_OFF,
            ADC1_BASE + ADC_IDATAR1_OFF,
            ADC1_BASE + ADC_IDATAR2_OFF,
            ADC1_BASE + ADC_RDATAR_OFF,
            ADC2_BASE + ADC_STATR_OFF,
            ADC2_BASE + ADC_CTLR1_OFF,
            ADC2_BASE + ADC_CTLR2_OFF,
            ADC2_BASE + ADC_IDATAR1_OFF,
            ADC2_BASE + ADC_IDATAR2_OFF,
            ADC2_BASE + ADC_RDATAR_OFF,
            SPI1_BASE + SPI_CTLR1_OFF,
            USART3_BASE + USART_STATR_OFF,
            USART3_BASE + USART_BRR_OFF,
            USART3_BASE + USART_CTLR1_OFF,
            USART3_BASE + USART_CTLR3_OFF,
            DMA1_CH3_BASE + DMA_CFGR_OFF,
            DMA1_CH3_BASE + DMA_CNTR_OFF,
            IWDG_BASE + IWDG_CTLR_OFF,
            IWDG_BASE + IWDG_PSCR_OFF,
            IWDG_BASE + IWDG_RLDR_OFF,
            PFIC_BASE + PFIC_ITHRESDR_OFF,
            PFIC_BASE + PFIC_VTFIDR_OFF,
            PFIC_BASE + PFIC_VTFADDRR0_OFF,
            PFIC_BASE + PFIC_VTFADDRR1_OFF,
            PFIC_BASE + PFIC_VTFADDRR2_OFF,
            PFIC_BASE + PFIC_VTFADDRR3_OFF,
            PFIC_BASE + PFIC_IENR2_OFF,
            PFIC_BASE + PFIC_IRER1_OFF,
            PFIC_BASE + PFIC_IRER2_OFF,
            PFIC_BASE + PFIC_IRER3_OFF,
            PFIC_BASE + PFIC_IRER4_OFF,
            PFIC_BASE + PFIC_IPRR1_OFF,
            PFIC_BASE + PFIC_IPRR2_OFF,
            PFIC_BASE + PFIC_IPRR3_OFF,
            PFIC_BASE + PFIC_IPRR4_OFF,
            STK_BASE + STK_CTLR_OFF,
            STK_BASE + STK_SR_OFF,
            STK_BASE + STK_CNTL_OFF,
            STK_BASE + STK_CNTH_OFF,
            TS_CAL_ADDR,
            UID_BASE_ADDR,
            UID_BASE_ADDR + 4,
            UID_BASE_ADDR + 8,
            0xDEAD_BEE0,
        ];
        for &a in &probe_addrs {
            let v = io.read_u32(a);
            io.write_u32(a, v);
        }

        // Verify `dirty_bootloader_preset()`, PLL lock guard, ADC2 dual-trigger violation detector,
        // `adc_eoc_latency`, `iwdg_busy_reads`, `usart3_loopback_echo_on_re`, and `delay_cycles`!
        let mut dirty = SimCh32v303Io::dirty_bootloader_preset();
        let locked_before = dirty.read_u32(RCC_BASE + RCC_CFGR0_OFF);
        dirty.write_u32(RCC_BASE + RCC_CFGR0_OFF, RCC_CFGR0_PLLSRC_HSE | RCC_CFGR0_PLLMUL12);
        assert_eq!(dirty.read_u32(RCC_BASE + RCC_CFGR0_OFF) & 0x003F_0000, locked_before & 0x003F_0000);
        dirty.write_u32(ADC1_BASE + ADC_CTLR1_OFF, ADC_CTLR1_DUALMOD_INJEC_SIMULT);
        dirty.write_u32(ADC2_BASE + ADC_CTLR2_OFF, ADC_CTLR2_ADON | ADC_CTLR2_JEXTTRIG);
        assert!(dirty.adc2_dual_trigger_violation);
        dirty.write_u32(ADC1_BASE + ADC_CTLR2_OFF, ADC_CTLR2_ADON | ADC_CTLR2_SWSTART);
        dirty.write_u32(ADC2_BASE + ADC_CTLR2_OFF, ADC_CTLR2_ADON | ADC_CTLR2_SWSTART);
        assert_eq!(dirty.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_EOC, 0);
        assert_eq!(dirty.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_EOC, 0);
        dirty.write_u32(IWDG_BASE + IWDG_PSCR_OFF, IWDG_PSCR_DIV32);
        assert_eq!(dirty.read_u32(IWDG_BASE + IWDG_STATR_OFF) & IWDG_STATR_PVU_RVU, IWDG_STATR_PVU_RVU);
        dirty.bind_rx_dma_ring();
        dirty.write_u32(USART3_BASE + USART_CTLR1_OFF, USART_CTLR1_UE | USART_CTLR1_TE | USART_CTLR1_RE);
        assert!(dirty.usart3_tx_byte(0xF7));
        assert_eq!(dirty.read_rx_dma_byte(0), 0xF7);
        dirty.usart3_statr = USART_STATR_TXE | USART_STATR_TC | USART_STATR_FE;
        dirty.usart3_clear_error_flags();
        assert_eq!(dirty.usart3_statr & USART_STATR_ERR_MASK, 0);
        let stk0 = dirty.stk_cycles;
        dirty.delay_cycles(5040);
        assert_eq!(dirty.stk_cycles, stk0 + 5040);

        // GPIO BSHR upper-16 reset bits +GPIOC BSHR/BCR
        io.write_u32(GPIOA_BASE + GPIO_BSHR_OFF, 1 << 0);
        assert!(io.pa0_rs485_de_high());
        io.write_u32(GPIOA_BASE + GPIO_BSHR_OFF, 1 << 16);
        assert!(!io.pa0_rs485_de_high());
        io.write_u32(GPIOB_BASE + GPIO_BSHR_OFF, (1 << 9) | (1 << 3));
        assert!(io.pb9_bridge_gate_high() && io.pb3_stall_pin_high());
        io.write_u32(GPIOB_BASE + GPIO_BSHR_OFF, (1 << 25) | (1 << 19));
        assert!(!io.pb9_bridge_gate_high() && !io.pb3_stall_pin_high());
        io.write_u32(GPIOC_BASE + GPIO_BSHR_OFF, 1 << 13);
        io.write_u32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 13);

        // u16 / u8 helpers, PFIC priority readback, SPI1 non-angle command + timeout, and TX without PA0 DE
        assert_eq!(io.read_u16(0xDEAD_BEE0), 0);
        io.write_u16(0xDEAD_BEE0, 0x1234);
        assert_eq!(io.read_u8(0xDEAD_BEE0), 0);
        io.write_u8(0xDEAD_BEE0, 0x55);
        io.write_u8(PFIC_BASE + PFIC_IPRIOR_OFF + 41, 0x20);
        assert_eq!(io.read_u8(PFIC_BASE + PFIC_IPRIOR_OFF + 41), 0x20);

        assert_eq!(io.spi1_transfer4([0x00, 0x00, 0x00, 0x00]), Some([0, 0, 0, 0]));
        io.encoder_timeout = true;
        assert_eq!(io.spi1_transfer4([0x30, 0x03, 0x00, 0x00]), None);

        // Transmitting while PA0 is forced HIGH flags `pa0_was_high_during_tx = true`
        io.write_u32(GPIOA_BASE + GPIO_BSHR_OFF, 1 << 0);
        let _ = io.usart3_tx_byte(0xAA);
        assert!(io.pa0_was_high_during_tx);

        // Non-PLL `RCC_CFGR0`, `USART3_DATAR` read, `IWDG_STATR`, TX overflow guard, TX/TC failures, JEOC timeout
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, 0);
        assert_eq!(io.read_u32(RCC_BASE + RCC_CFGR0_OFF), 0);
        assert_eq!(io.read_u32(USART3_BASE + USART_DATAR_OFF), 0);
        io.write_u32(IWDG_BASE + IWDG_STATR_OFF, 0x03);
        assert_eq!(io.read_u32(IWDG_BASE + IWDG_STATR_OFF), 0x03);
        io.adc_jeoc_timeout = true;
        assert_eq!(io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC, 0);
        assert_eq!(io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC, 0);
        for _ in 0..520 {
            assert!(io.usart3_tx_byte(0x55));
        }
        assert_eq!(io.tx_wire_len, 512);
        io.usart3_tx_fail = true;
        assert!(!io.usart3_tx_byte(0x55));
        io.usart3_tc_fail = true;
        assert!(!io.usart3_wait_tc());
        assert_eq!(io.read_u32(FACTORY_IDENTITY_FLASH_ADDR), u32::MAX);
        assert_eq!(io.read_u32(FACTORY_PARAM_FLASH_ADDR), u32::MAX);
        assert_eq!(io.read_u16(BOOTLOADER_MAGIC_SRAM_ADDR), 0x5B25);
        assert_eq!(io.read_u8(FACTORY_PARAM_FLASH_ADDR), 0xFF);
        // Exercise regular SWSTART (`EOC`) on ADC1/ADC2 and direct ADC2 `JSWSTART` (`JEOC`)
        io.adc_jeoc_timeout = false;
        io.write_u32(ADC1_BASE + ADC_CTLR2_OFF, ADC_CTLR2_ADON | ADC_CTLR2_SWSTART);
        assert_ne!(io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_EOC, 0);
        io.write_u32(
            ADC2_BASE + ADC_CTLR2_OFF,
            ADC_CTLR2_ADON | ADC_CTLR2_SWSTART | ADC_CTLR2_JSWSTART,
        );
        assert_ne!(io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_EOC, 0);
        assert_ne!(io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC, 0);

        // Exercise SimCh32v303Io PCLK1 overclock, baud mismatch, and gated-peripheral violation detectors
        let mut v_io = SimCh32v303Io::new();
        v_io.set_pb11_rx_idle_high(false);
        assert_eq!(v_io.gpiob_indr & (1 << 11), 0);
        v_io.set_pb11_rx_idle_high(true);
        assert_ne!(v_io.gpiob_indr & (1 << 11), 0);
        v_io.write_u32(RCC_BASE + RCC_CFGR0_OFF, RCC_CFGR0_SW_PLL); // PPRE1=/1 at 144 MHz -> 144 MHz > 72 MHz!
        assert!(v_io.apb1_overclock_violation);
        assert_eq!(v_io.pclk1_hz(), 144_000_000);
        v_io.write_u32(RCC_BASE + RCC_CFGR0_OFF, RCC_CFGR0_SW_HSE | RCC_CFGR0_HPRE_DIV2); // 12 MHz / 2 = 6 MHz
        assert_eq!(v_io.hclk_hz(), 6_000_000);
        assert_eq!(v_io.pclk1_hz(), 6_000_000);
        assert_eq!(hclk_mhz_from_cfgr0(RCC_CFGR0_SWS_PLL), 144);
        assert_eq!(hclk_mhz_from_cfgr0(RCC_CFGR0_SWS_HSE), 12);
        assert_eq!(hclk_mhz_from_cfgr0(RCC_CFGR0_SWS_HSE | RCC_CFGR0_HPRE_DIV2), 6);
        assert_eq!(hclk_mhz_from_cfgr0(RCC_CFGR0_SWS_HSI), 8);
        v_io.write_u32(RCC_BASE + RCC_CFGR0_OFF, RCC_CFGR0_SW_HSE | (5 << 8)); // 12 MHz / 4
        assert_eq!(v_io.pclk1_hz(), 3_000_000);
        v_io.write_u32(RCC_BASE + RCC_CFGR0_OFF, RCC_CFGR0_SW_HSE | (6 << 8)); // 12 MHz / 8
        assert_eq!(v_io.pclk1_hz(), 1_500_000);
        v_io.write_u32(RCC_BASE + RCC_CFGR0_OFF, RCC_CFGR0_SW_HSE | (7 << 8)); // 12 MHz / 16
        assert_eq!(v_io.pclk1_hz(), 750_000);
        v_io.write_u32(RCC_BASE + RCC_CFGR0_OFF, 0x03); // reserved SW -> 8 MHz fallback
        assert_eq!(v_io.pclk1_hz(), 8_000_000);
        v_io.write_u32(USART3_BASE + USART_BRR_OFF, USART3_BRR_230400_AT_72MHZ);
        let _ = v_io.usart3_tx_byte(0xAA);
        assert!(v_io.usart3_baud_mismatch_during_tx);
        v_io.usart3_baud_mismatch_during_tx = false;
        v_io.write_u32(USART3_BASE + USART_CTLR1_OFF, USART_CTLR1_UE);
        v_io.write_u32(USART3_BASE + USART_BRR_OFF, USART3_BRR_230400_AT_6MHZ);
        assert!(v_io.usart3_baud_mismatch_during_tx);
        v_io.write_u32(RCC_BASE + RCC_APB2PCENR_OFF, RCC_APB2_TIM1EN);
        v_io.write_u32(ADC1_BASE + ADC_CTLR2_OFF, ADC_CTLR2_ADON);
        v_io.write_u32(ADC2_BASE + ADC_CTLR2_OFF, ADC_CTLR2_ADON);
        v_io.write_u32(AFIO_BASE + AFIO_PCFR1_OFF, 0);
        v_io.write_u32(AFIO_BASE + AFIO_EXTICR2_OFF, 0);
        v_io.write_u32(AFIO_BASE + AFIO_EXTICR3_OFF, 0);
        v_io.write_u32(GPIOC_BASE + GPIO_CFGHR_OFF, 0);
        v_io.write_u32(GPIOC_BASE + GPIO_BSHR_OFF, 1 << 13);
        v_io.write_u32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 13);
        let _ = v_io.spi1_transfer4([0x30, 0x03, 0, 0]);
        assert!(v_io.gated_periph_access_violation);
    }
}
