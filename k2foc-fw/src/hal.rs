//! `CH32V303CBT6` FOC servo hardware layer:
//! - `12.0 MHz` HSE × 12 PLL = `144.0 MHz` clock tree + `QingKe V4` `64-bit` `144 MHz` `STK`
//! - `TIM1` `28.571 kHz` (`ARR = 2520`) Center-Aligned 4-PWM (`PA8..PA11`) + `PB9` gate enable
//! - Synchronized `ADC1` (`PA3` `Ia`, `IN16` die temp) + `ADC2` (`PA2` `Ib`, `PA1` `Vbus`)
//!   with `256`-sample zero-current midpoint calibration
//! - MagnTek `MT6826S` / `MT6835` `9.0 MHz` (`PCLK2/16`) `SPI1` `15-bit` burst reader (`[0x30, 0x03, 0, 0] >> 1`)
//! - `TIM3` External Clock Mode 1 (`PB4` `STEP`, `0` interrupts/step) + `EXTI8` (`PB8` `DIR`)
//! - Circular `256`-byte `USART3_RX` `DMA1_Channel3` (`CIRC = 1`) + auto-direction RS485 TX (`PA0` kept strictly `LOW`)
//! - Brick-proof `2.0 s` hardware `IWDG` + `0x2000_1EC0 = 0x8567` auto-DFU boot guard

use k2foc_core::{
    abs_f32, clamp_f32, inv_park_2phase, modulate_4pwm_duties, park_2phase, sin_cos_f32, BoardSpec,
    BoardVariant, ShuntCheckFault, ERR_BIT_ENCODER_READ, ERR_BIT_PHASE_OPEN,
    ERR_BIT_SHUNT_MISMATCH, NEUTRAL_DUTIES_4PWM, STEPPER_POLE_PAIRS, TIM1_PWM_ARR,
};

use crate::pac::*;

/// Startup non-invasive two-point differential $d$-axis shunt/winding resistance probe:
/// 2 stages × (`128` settle + `64` average) = `384` ISR ticks (`13.44 ms`).
const SHUNT_PROBE_SETTLE_TICKS: u16 = 128;
const SHUNT_PROBE_AVG_TICKS: u16 = 64;
const SHUNT_PROBE_STAGE_TICKS: u16 = SHUNT_PROBE_SETTLE_TICKS + SHUNT_PROBE_AVG_TICKS;
const SHUNT_PROBE_TOTAL_TICKS: u16 = SHUNT_PROBE_STAGE_TICKS * 2;

/// `TIM1->PSC` prescaler for active `28.571 kHz` (`144 MHz` CK_CNT) and Phase-1 standby.
pub const TIM1_PSC_ACTIVE: u32 = 0;
/// `TIM1->PSC` prescaler for `6 MHz HSE` deep standby (`6 MHz / 8 = 750 kHz`, `6.72 ms`/up-down cycle).
pub const TIM1_PSC_STANDBY_6MHZ: u32 = 7;
/// `TIM1->PSC` prescaler for `12 MHz HSE` deep standby at `625 kbps` (`12 MHz / 16 = 750 kHz`, `6.72 ms`/up-down cycle).
pub const TIM1_PSC_STANDBY_12MHZ: u32 = 15;
/// `TIM1->RPTCR` repetition count for active `28.571 kHz` (`35 µs`) FOC control (`RPTCR + 1 = 2` UEVs).
pub const TIM1_RPTCR_ACTIVE: u32 = 1;
/// `TIM1->RPTCR` repetition count for `144 MHz` standby (`RPTCR + 1 = 64` UEVs = `32 × 35 µs` = `1.12 ms` / `892.9 Hz`).
pub const TIM1_RPTCR_STANDBY: u32 = 63;
/// `TIM1->RPTCR` repetition count for `6 MHz HSE` deep standby (`PSC = 7`, `RPTCR + 1 = 4` UEVs = `2 × 6.72 ms` = `13.44 ms` / `74.40 Hz`).
pub const TIM1_RPTCR_STANDBY_6MHZ: u32 = 3;
/// Number of `35 µs` active-rate tick equivalents elapsed per `144 MHz` standby `TIM1_UP` wakeup (`(63 + 1) / (1 + 1)`).
pub const STANDBY_TICK_EQUIV: u32 = 32;
/// Number of `35 µs` active-rate tick equivalents elapsed per `6 MHz HSE` standby `TIM1_UP` wakeup (`8 × 24 × 2 = 384`).
pub const STANDBY_6MHZ_TICK_EQUIV: u32 = 384;
/// Active `144 MHz` `RCC_CFGR0` prescaler & PLL configuration (without `SW` bits).
pub const CFGR0_144MHZ_BASE: u32 =
    RCC_CFGR0_PPRE1_DIV2 | RCC_CFGR0_ADCPRE_DIV8 | RCC_CFGR0_PLLSRC_HSE | RCC_CFGR0_PLLMUL12;
/// Deep standby `6 MHz HSE` `RCC_CFGR0`: `HPRE=/2` (`6 MHz` HCLK), `PPRE1=/1` (`6 MHz` `USART3`), `PPRE2=/1`, `ADCPRE=/2` (`3 MHz`), preserving `PLLSRC_HSE|PLLMUL12`.
pub const CFGR0_6MHZ_HSE: u32 =
    RCC_CFGR0_HPRE_DIV2 | RCC_CFGR0_PLLSRC_HSE | RCC_CFGR0_PLLMUL12 | RCC_CFGR0_SW_HSE;
/// Deep standby `12 MHz HSE` `RCC_CFGR0` (used at `625 kbps`): `HPRE=/1` (`12 MHz` HCLK), `PPRE1=/1` (`12 MHz` `USART3` `BRR=19`), `PPRE2=/1`, `ADCPRE=/2` (`6 MHz`), preserving `PLLSRC_HSE|PLLMUL12`.
pub const CFGR0_12MHZ_HSE: u32 = RCC_CFGR0_PLLSRC_HSE | RCC_CFGR0_PLLMUL12 | RCC_CFGR0_SW_HSE;
/// `35 µs` ticks to let `ADC1/ADC2` stabilize after waking from `ADON = 0 -> 1` (`70 µs` > `35x t_STAB`).
pub const ADC_WAKE_WARMUP_TICKS: u8 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShuntProbeStatus {
    Pending,
    Running { tick: u16 },
    Passed,
    Faulted(u32),
}

pub struct Ch32FocHal {
    pub adc_ia_zero_lsb: f32,
    pub adc_ib_zero_lsb: f32,
    pub adc_offset_cal_ok: bool,
    pub adc_cal_span_a: u16,
    pub adc_cal_span_b: u16,
    pub adc_cal_min_a: u16,
    pub adc_cal_max_a: u16,
    pub adc_cal_min_b: u16,
    pub adc_cal_max_b: u16,
    pub adc_cal_peak_idx: u16,
    pub adc_cal_outlier_cnt: u16,
    pub adc_fault_diag: u16,
    pub motion_dir_inverted: bool,
    pub last_encoder_15b: u16,
    pub cached_vbus_v: f32,
    pub cached_mcu_temp_c: f32,
    last_tim3_cnt_u16: u16,
    pub tim3_step_total: i64,
    pub latest_step_edge_cycles: Option<u32>,
    pub rx_dma_read_idx: u8,
    slow_adc_div: u8,
    slow_adc_pending: bool,
    /// True while disabled standby sleep is active (`MOE = 0`, `RPTCR = 63`, `ADC` power-cycled, `WFE`).
    pub standby_sleep_active: bool,
    /// True while deep clock-scaled HSE standby is active (`PLLON = 0`, `6 MHz` @ `230.4k` or `12 MHz` @ `625k`, `ADC1/2+SPI1` gated).
    pub clock_scaled_6mhz: bool,
    /// Active RS-485 bus baud tier (`0 = 230,400`, `1 = 625,000`, `2 = 1,250,000`; always boots at `0`).
    pub bus_baud_code: u8,
    /// True while `PC13` LED is parked Hi-Z (`GPIO_MODE_AIN`, polarity-agnostic zero current) with `IOPCEN = 0`.
    pub pc13_led_parked: bool,
    /// Number of times this boot has entered `6 MHz HSE` deep standby (exposed in read-only diag `0xFD`).
    pub clock_scale_entries: u16,
    standby_poll_div: u8,
    /// Remaining `35 µs` ticks to settle `ADC1/ADC2` after waking from standby `ADON = 0 -> 1`.
    pub adc_warmup_ticks: u8,
    pub shunt_probe: ShuntProbeStatus,
    shunt_probe_id_accum: f32,
    shunt_probe_ia_accum: f32,
    shunt_probe_ib_accum: f32,
    shunt_probe_stage1_id_a: f32,
    pub shunt_probe_avg_id1_ma: i16,
    pub shunt_probe_avg_id_ma: i16,
    pub shunt_probe_fault_code: u16,
    pub shunt_probe_avg_ia_ma: i16,
    pub shunt_probe_avg_ib_ma: i16,
    pub measured_loop_r_ohm: f32,
    heartbeat_div: u16,
    pub tx_frames_ok: u32,
    pub dfu_reset_pending: bool,
}

impl Default for Ch32FocHal {
    fn default() -> Self {
        Self::new()
    }
}

impl Ch32FocHal {
    pub const fn new() -> Self {
        Self {
            adc_ia_zero_lsb: 2048.0,
            adc_ib_zero_lsb: 2048.0,
            adc_offset_cal_ok: true,
            adc_cal_span_a: 0,
            adc_cal_span_b: 0,
            adc_cal_min_a: 0,
            adc_cal_max_a: 0,
            adc_cal_min_b: 0,
            adc_cal_max_b: 0,
            adc_cal_peak_idx: 0,
            adc_cal_outlier_cnt: 0,
            adc_fault_diag: 0,
            motion_dir_inverted: false,
            last_encoder_15b: 0,
            cached_vbus_v: 0.0,
            cached_mcu_temp_c: 35.0,
            last_tim3_cnt_u16: 0,
            tim3_step_total: 0,
            latest_step_edge_cycles: None,
            rx_dma_read_idx: 0,
            slow_adc_div: 0,
            slow_adc_pending: false,
            standby_sleep_active: false,
            clock_scaled_6mhz: false,
            bus_baud_code: 0,
            pc13_led_parked: false,
            clock_scale_entries: 0,
            standby_poll_div: 0,
            adc_warmup_ticks: 0,
            shunt_probe: ShuntProbeStatus::Pending,
            shunt_probe_id_accum: 0.0,
            shunt_probe_ia_accum: 0.0,
            shunt_probe_ib_accum: 0.0,
            shunt_probe_stage1_id_a: 0.0,
            shunt_probe_avg_id1_ma: 0,
            shunt_probe_avg_id_ma: 0,
            shunt_probe_fault_code: 0,
            shunt_probe_avg_ia_ma: 0,
            shunt_probe_avg_ib_ma: 0,
            measured_loop_r_ohm: 0.0,
            heartbeat_div: 0,
            tx_frames_ok: 0,
            dfu_reset_pending: false,
        }
    }

    /// Bring up clocks, boot-safe GPIOs, `STK`, `TIM1` (neutral 50%, `PB9` LOW), `ADC1`+`ADC2`
    /// zero-current midpoint calibration, `SPI1`, `TIM3` + `EXTI8`, `USART3` circular `256 B`
    /// `DMA1_Channel3` RX ring, and `PFIC` IRQ enables.
    pub fn init_hardware<IO: ChipIo>(&mut self, io: &mut IO, motion_dir_sign: f32) {
        self.motion_dir_inverted = motion_dir_sign < 0.0;

        self.init_clocks_144mhz(io);
        self.init_gpios_boot_safe(io);
        self.init_stk_144mhz(io);
        self.init_spi1_9mhz_mt6826s(io);
        self.init_tim3_step_and_exti8_dir(io);
        self.init_usart3_circular_dma_rs485(io);
        self.init_tim1_center_4pwm_neutral(io);
        // Calibrate zero-current ADC offsets AFTER neutral 4-PWM TIM1 outputs are active
        // (matching stock `0x800bb1c`) while keeping `PB9 = LOW` and `PFIC` disabled!
        self.init_dual_adc_and_calibrate_zero(io);

        // Read initial Vbus (`ADC2->IDATAR1`) & die temp (`ADC1->IDATAR1`) from the final
        // single-rank slow scan (without relying on `RDATAR` or `SWSTART`), restore single-rank
        // fast `(Ia, Ib)` muxing, and clear stale `JEOC` and `TIM1` `UIF` flags before arming `PFIC`.
        self.poll_slow_adc_vbus_and_temp(io);
        if let Some(enc) = self.read_mt6826s_15b(io) {
            self.last_encoder_15b = enc;
        }

        self.select_adc_fast_currents(io);
        self.slow_adc_pending = false;
        self.standby_sleep_active = false;
        self.clock_scaled_6mhz = false;
        self.bus_baud_code = 0;
        self.pc13_led_parked = false;
        self.clock_scale_entries = 0;
        self.standby_poll_div = 0;
        self.adc_warmup_ticks = 0;
        io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
        io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        self.init_pfic_interrupts(io);
        // Gate AFIO APB2 clock off once TIM3 partial remap and EXTI5/8/11 port muxes are latched.
        self.set_apb2_periph_clocks(io, RCC_APB2_AFIOEN, false);

        // Fail-safe boot guard: keep `0x2000_1EC0 = 0x8567` (`ENTER_DFU`) and arm hardware `IWDG`
        // (`~2.0 s`) across startup. `FocFirmwareNode::poll_background_rs485` only promotes
        // `0x2000_1EC0` to `0x5B25` (`NORMAL_APP`) once BOTH `TIM1_UP` (`28.571 kHz` ISR) and
        // valid host RS485 traffic (`rx_frames_ok >= 1`) are confirmed healthy!
        self.dfu_reset_pending = false;
        self.tx_frames_ok = 0;
        io.write_u16(BOOTLOADER_MAGIC_SRAM_ADDR, BOOTLOADER_MAGIC_ENTER_DFU);
        self.arm_boot_watchdog_2s(io);
    }

    fn init_clocks_144mhz<IO: ChipIo>(&self, io: &mut IO) {
        // Note: `CH32V303` executes from internal zero-wait code Flash (`0x0000_3000`);
        // stock `SystemInit` (`0x03598`) never writes `0x4002_2000`.
        // 1. Switch safely back to 8 MHz HSI before touching PLL multiplier/source (bootloader
        //    may have left PLLON=1, while CH32V303 ignores writes to PLLSRC/PLLMUL when PLLON=1).
        let ctlr_hsi = io.read_u32(RCC_BASE + RCC_CTLR_OFF) | RCC_CTLR_HSION;
        io.write_u32(RCC_BASE + RCC_CTLR_OFF, ctlr_hsi);
        let mut guard = 65_535u32;
        while (io.read_u32(RCC_BASE + RCC_CTLR_OFF) & RCC_CTLR_HSIRDY) == 0 && guard > 0 {
            guard -= 1;
        }
        let cfgr0_hsi = io.read_u32(RCC_BASE + RCC_CFGR0_OFF) & !RCC_CFGR0_SW_MASK;
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, cfgr0_hsi | RCC_CFGR0_SW_HSI);
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CFGR0_OFF) & RCC_CFGR0_SWS_MASK) != RCC_CFGR0_SWS_HSI
            && guard > 0
        {
            guard -= 1;
        }
        io.write_u32(
            RCC_BASE + RCC_CTLR_OFF,
            io.read_u32(RCC_BASE + RCC_CTLR_OFF) & !RCC_CTLR_PLLON,
        );
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CTLR_OFF) & RCC_CTLR_PLLRDY) != 0 && guard > 0 {
            guard -= 1;
        }

        // 2. Enable 12 MHz HSE, configure 144 MHz PLL tree, wait for PLLRDY, switch SYSCLK to PLL
        let ctlr = io.read_u32(RCC_BASE + RCC_CTLR_OFF) | RCC_CTLR_HSEON;
        io.write_u32(RCC_BASE + RCC_CTLR_OFF, ctlr);
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CTLR_OFF) & RCC_CTLR_HSERDY) == 0 && guard > 0 {
            guard -= 1;
        }

        // HCLK = SYSCLK (144 MHz), PCLK2 = HCLK (144 MHz), PCLK1 = HCLK/2 (72 MHz),
        // ADCCLK = PCLK2/8 (18 MHz), PLL = 12 MHz HSE * 12 = 144 MHz (`0x0029_C400`)
        let cfgr0 = CFGR0_144MHZ_BASE;
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, cfgr0);

        let ctlr_pll = io.read_u32(RCC_BASE + RCC_CTLR_OFF) | RCC_CTLR_PLLON;
        io.write_u32(RCC_BASE + RCC_CTLR_OFF, ctlr_pll);
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CTLR_OFF) & RCC_CTLR_PLLRDY) == 0 && guard > 0 {
            guard -= 1;
        }

        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, cfgr0 | RCC_CFGR0_SW_PLL);
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CFGR0_OFF) & RCC_CFGR0_SWS_MASK) != RCC_CFGR0_SWS_PLL
            && guard > 0
        {
            guard -= 1;
        }
        if guard > 0 {
            // Power down unused 8 MHz internal RC oscillator once 144 MHz HSE-backed PLL is live.
            let ctlr_no_hsi = io.read_u32(RCC_BASE + RCC_CTLR_OFF) & !RCC_CTLR_HSION;
            io.write_u32(RCC_BASE + RCC_CTLR_OFF, ctlr_no_hsi);
        }

        // 3. Enable peripheral clocks and pulse reset ONLY on non-GPIO peripherals (never reset IOPA/IOPB!).
        //    Preserve `SRAMEN | FLITFEN` (`0x14`) so `DMA1_Channel2/3` keep serving `USART3` while
        //    the core sleeps in `WFE`! Omit unused `IOPDEN` (HSE pins bypass GPIOD APB2 clock).
        io.write_u32(
            RCC_BASE + RCC_AHBPCENR_OFF,
            RCC_AHB_DMA1EN | RCC_AHB_SRAMEN | RCC_AHB_FLITFEN,
        );
        io.write_u32(
            RCC_BASE + RCC_APB2PCENR_OFF,
            RCC_APB2_AFIOEN
                | RCC_APB2_IOPAEN
                | RCC_APB2_IOPBEN
                | RCC_APB2_IOPCEN
                | RCC_APB2_ADC1EN
                | RCC_APB2_ADC2EN
                | RCC_APB2_TIM1EN
                | RCC_APB2_SPI1EN,
        );
        io.write_u32(
            RCC_BASE + RCC_APB1PCENR_OFF,
            RCC_APB1_TIM3EN | RCC_APB1_USART3EN,
        );
        io.write_u32(RCC_BASE + RCC_APB2PRSTR_OFF, RCC_APB2_NON_GPIO_RESET_MASK);
        io.write_u32(RCC_BASE + RCC_APB2PRSTR_OFF, 0);
        io.write_u32(RCC_BASE + RCC_APB1PRSTR_OFF, RCC_APB1_PERIPH_RESET_MASK);
        io.write_u32(RCC_BASE + RCC_APB1PRSTR_OFF, 0);
    }

    fn init_gpios_boot_safe<IO: ChipIo>(&self, io: &mut IO) {
        // Drive safe output latches & internal pull-ups BEFORE enabling drivers (`mot0_023`/`022` `0x0679a..0x06802`):
        // PA0 (MT6826S MTP/aux) = LOW, PA4 (SPI1 CS) = HIGH, PA6 (SPI1 MISO) = IPU pull-up HIGH,
        // PB3 (STALL) = LOW, PB9 (BRIDGE EN) = LOW, PB4 (STEP) / PB5 (~EN) / PB8 (DIR) / PB11 (RX) = IPU pull-up HIGH!
        io.write_u32(GPIOA_BASE + GPIO_BCR_OFF, 1 << 0);
        io.write_u32(GPIOA_BASE + GPIO_BSHR_OFF, (1 << 4) | (1 << 6));
        io.write_u32(GPIOB_BASE + GPIO_BCR_OFF, (1 << 3) | (1 << 9));
        io.write_u32(
            GPIOB_BASE + GPIO_BSHR_OFF,
            (1 << 4) | (1 << 5) | (1 << 8) | (1 << 11),
        );
        io.write_u32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 13);

        // GPIOA[7:0]: PA0=Out_PP, PA1..3=AIN, PA4=Out_PP, PA5=AF_PP, PA6=IPU (MISO), PA7=AF_PP
        let pa_cfglr = (GPIO_MODE_OUT_PP_50MHZ << 0)
            | (GPIO_MODE_AIN << 4)
            | (GPIO_MODE_AIN << 8)
            | (GPIO_MODE_AIN << 12)
            | (GPIO_MODE_OUT_PP_50MHZ << 16)
            | (GPIO_MODE_AF_PP_50MHZ << 20)
            | (GPIO_MODE_IPU << 24)
            | (GPIO_MODE_AF_PP_50MHZ << 28);
        io.write_u32(GPIOA_BASE + GPIO_CFGLR_OFF, pa_cfglr);

        // GPIOA[15:8]: PA8..11 = TIM1_CH1..4 AF_PP; preserve PA13/PA14 WCH-LinkE 2-wire SDI!
        let pa_cfghr_keep = io.read_u32(GPIOA_BASE + GPIO_CFGHR_OFF) & 0xFFFF_0000;
        let pa_cfghr = pa_cfghr_keep
            | (GPIO_MODE_AF_PP_50MHZ << 0)
            | (GPIO_MODE_AF_PP_50MHZ << 4)
            | (GPIO_MODE_AF_PP_50MHZ << 8)
            | (GPIO_MODE_AF_PP_50MHZ << 12);
        io.write_u32(GPIOA_BASE + GPIO_CFGHR_OFF, pa_cfghr);

        // GPIOB[7:0]: PB3=Out_PP (STALL), PB4=IPU (TIM3_CH1 STEP), PB5=IPU (~EN safe default HIGH!)
        let pb_cfglr_keep = io.read_u32(GPIOB_BASE + GPIO_CFGLR_OFF) & 0xFF00_0FFF;
        let pb_cfglr = pb_cfglr_keep
            | (GPIO_MODE_OUT_PP_50MHZ << 12)
            | (GPIO_MODE_IPU << 16)
            | (GPIO_MODE_IPU << 20);
        io.write_u32(GPIOB_BASE + GPIO_CFGLR_OFF, pb_cfglr);

        // GPIOB[15:8]: PB8=IPU (DIR), PB9=Out_PP (BRIDGE EN), PB10=AF_PP (TX), PB11=IPU (RX)
        let pb_cfghr_keep = io.read_u32(GPIOB_BASE + GPIO_CFGHR_OFF) & 0xFFFF_0000;
        let pb_cfghr = pb_cfghr_keep
            | (GPIO_MODE_IPU << 0)
            | (GPIO_MODE_OUT_PP_50MHZ << 4)
            | (GPIO_MODE_AF_PP_50MHZ << 8)
            | (GPIO_MODE_IPU << 12);
        io.write_u32(GPIOB_BASE + GPIO_CFGHR_OFF, pb_cfghr);

        // GPIOC[15:8]: PC13=Out_PP (status heartbeat LED)
        let pc_cfghr_keep = io.read_u32(GPIOC_BASE + GPIO_CFGHR_OFF) & !(0xF << 20);
        io.write_u32(
            GPIOC_BASE + GPIO_CFGHR_OFF,
            pc_cfghr_keep | (GPIO_MODE_OUT_PP_50MHZ << 20),
        );

        // AFIO: PartialRemap_TIM3 (`PB4 = TIM3_CH1`) without touching SWJ_CFG (`PA13/PA14` SDI active)
        let pcfr1 = (io.read_u32(AFIO_BASE + AFIO_PCFR1_OFF) & !AFIO_PCFR1_TIM3_REMAP_MASK)
            | AFIO_PCFR1_TIM3_PARTIAL_REMAP;
        io.write_u32(AFIO_BASE + AFIO_PCFR1_OFF, pcfr1);
    }

    fn init_stk_144mhz<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(STK_BASE + STK_CTLR_OFF, 0);
        io.write_u32(STK_BASE + STK_SR_OFF, 0);
        io.write_u32(STK_BASE + STK_CNTL_OFF, 0);
        io.write_u32(STK_BASE + STK_CNTH_OFF, 0);
        io.write_u32(STK_BASE + STK_CTLR_OFF, STK_CTLR_STE_HCLK);
    }

    fn init_tim1_center_4pwm_neutral<IO: ChipIo>(&self, io: &mut IO) {
        let neutral = TIM1_PWM_ARR as u32;
        io.write_u32(TIM1_BASE + TIM_CTLR1_OFF, 0);
        io.write_u32(TIM1_BASE + TIM_PSC_OFF, 0);
        io.write_u32(TIM1_BASE + TIM_ATRLR_OFF, neutral);
        // RPTCR = 1 in Center-Aligned Mode 1 fires UIF + TRGO once per full 35 us up-down carrier
        io.write_u32(TIM1_BASE + TIM_RPTCR_OFF, 1);
        io.write_u32(TIM1_BASE + TIM_CH1CVR_OFF, neutral);
        io.write_u32(TIM1_BASE + TIM_CH2CVR_OFF, neutral);
        io.write_u32(TIM1_BASE + TIM_CH3CVR_OFF, neutral);
        io.write_u32(TIM1_BASE + TIM_CH4CVR_OFF, neutral);
        // PWM Mode 1 (`0b110 << 4`) + OCxPE (`1 << 3`) = `0x68` on all 4 channels
        io.write_u32(TIM1_BASE + TIM_CHCTLR1_OFF, 0x6868);
        io.write_u32(TIM1_BASE + TIM_CHCTLR2_OFF, 0x6868);
        io.write_u32(TIM1_BASE + TIM_CCER_OFF, 0x1111);
        io.write_u32(TIM1_BASE + TIM_CTLR2_OFF, TIM_CTLR2_MMS_UPDATE);
        io.write_u32(TIM1_BASE + TIM_SWEVGR_OFF, TIM_SWEVGR_UG);
        io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        io.write_u32(TIM1_BASE + TIM_BDTR_OFF, TIM_BDTR_MOE);
        io.write_u32(TIM1_BASE + TIM_DMAINTENR_OFF, TIM_DMAINTENR_UIE);
        io.write_u32(
            TIM1_BASE + TIM_CTLR1_OFF,
            TIM_CTLR1_CMS_CENTER1 | TIM_CTLR1_ARPE | TIM_CTLR1_CEN,
        );
    }

    #[inline(always)]
    fn select_adc_fast_currents<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(ADC1_BASE + ADC_ISQR_OFF, ADC_ISQR_JL_1_IA);
        io.write_u32(ADC2_BASE + ADC_ISQR_OFF, ADC_ISQR_JL_1_IB);
    }

    #[inline(always)]
    fn select_adc_slow_vbus_temp<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(ADC1_BASE + ADC_ISQR_OFF, ADC_ISQR_JL_1_TEMP);
        io.write_u32(ADC2_BASE + ADC_ISQR_OFF, ADC_ISQR_JL_1_VBUS);
    }

    /// Harvest a single-rank `(Temp, Vbus)` scan kicked in the idle half of the previous `TIM1_UP`
    /// period and immediately restore single-rank fast `(Ia, Ib)` muxing before triggering.
    #[inline]
    pub fn finish_pending_slow_adc_if_any<IO: ChipIo>(&mut self, io: &mut IO) {
        if !self.slow_adc_pending {
            return;
        }
        if (io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) != 0
            && (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) != 0
        {
            let raw_vbus = (io.read_u32(ADC2_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
            let v = BoardSpec::adc_to_vbus_v(raw_vbus);
            if v.is_finite() && (0.0..=60.0).contains(&v) {
                self.cached_vbus_v = v;
            }
            let raw_temp = (io.read_u32(ADC1_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
            self.cached_mcu_temp_c = Self::convert_die_temp_c(raw_temp, io.read_u32(TS_CAL_ADDR));
        }
        io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
        self.select_adc_fast_currents(io);
        self.slow_adc_pending = false;
    }

    /// Software-trigger simultaneous Dual Injected Scan on `ADC1` + `ADC2` (matching stock `mot2_022`
    /// `0x446e`: `ADC1->CTLR2 |= JEXTTRIG | JSWSTART` with `JEXTSEL = 0b111`).
    #[inline(always)]
    pub fn trigger_dual_injected_adc<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
        io.write_u32(
            ADC1_BASE + ADC_CTLR2_OFF,
            ADC_CTLR2_ADON
                | ADC_CTLR2_TSVREFE
                | ADC_CTLR2_EXTSEL_SW
                | ADC_CTLR2_JEXTSEL_SW
                | ADC_CTLR2_JEXTTRIG
                | ADC_CTLR2_JSWSTART,
        );
    }

    fn init_dual_adc_and_calibrate_zero<IO: ChipIo>(&mut self, io: &mut IO) {
        self.adc_cal_span_a = 0;
        self.adc_cal_span_b = 0;
        self.adc_cal_min_a = 0;
        self.adc_cal_max_a = 0;
        self.adc_cal_min_b = 0;
        self.adc_cal_max_b = 0;
        self.adc_cal_peak_idx = 0;
        self.adc_cal_outlier_cnt = 0;
        self.adc_fault_diag = 0;
        self.slow_adc_pending = false;

        // Ensure PB9 stays forced LOW across zero-current midpoint calibration!
        io.write_u32(GPIOB_BASE + GPIO_BCR_OFF, 1 << 9);

        // Dual Injected Simultaneous single-rank mode (`JL = 0`, 1 conv -> `JSQ4` -> `IDATAR1`):
        // - Neither `RDATAR` nor regular `SWSTART` is used (avoiding stale `ADC_CAL` `RDATAR` ~2055!).
        // - Single-rank avoids 2-rank `IDATAR1`/`IDATAR2` contamination and finishes `(Ia, Ib)` in
        //   `2.28 us` inside the `3.56 us` `MT6826S` SPI burst; `(Temp, Vbus)` uses single-rank
        //   time-division in the idle half of every 64th `TIM1_UP` period.
        io.write_u32(ADC1_BASE + ADC_SAMPTR2_OFF, 0b011 << (3 * 3));
        io.write_u32(ADC1_BASE + ADC_SAMPTR1_OFF, 0b111 << (6 * 3)); // ch 16
        io.write_u32(ADC1_BASE + ADC_ISQR_OFF, ADC_ISQR_JL_1_IA);
        io.write_u32(
            ADC1_BASE + ADC_CTLR1_OFF,
            ADC_CTLR1_DUALMOD_INJEC_SIMULT | ADC_CTLR1_SCAN,
        );
        let adc1_cal_base = ADC_CTLR2_EXTSEL_SW | ADC_CTLR2_JEXTSEL_SW | ADC_CTLR2_ADON;
        io.write_u32(ADC1_BASE + ADC_CTLR2_OFF, adc1_cal_base);
        io.delay_cycles(720); // >= 5 us t_STAB @ 144 MHz before RSTCAL
        io.write_u32(ADC1_BASE + ADC_CTLR2_OFF, adc1_cal_base | ADC_CTLR2_RSTCAL);
        let mut g = 8192u32;
        while (io.read_u32(ADC1_BASE + ADC_CTLR2_OFF) & ADC_CTLR2_RSTCAL) != 0 && g > 0 {
            g -= 1;
        }
        io.write_u32(ADC1_BASE + ADC_CTLR2_OFF, adc1_cal_base | ADC_CTLR2_CAL);
        g = 8192;
        while (io.read_u32(ADC1_BASE + ADC_CTLR2_OFF) & ADC_CTLR2_CAL) != 0 && g > 0 {
            g -= 1;
        }
        let _ = io.read_u32(ADC1_BASE + ADC_RDATAR_OFF);

        // - ADC2 second: fast single-rank `ch2` (`PA2` `Ib`, 28.5 cyc) -> `IDATAR1`
        io.write_u32(
            ADC2_BASE + ADC_SAMPTR2_OFF,
            (0b111 << (1 * 3)) | (0b011 << (2 * 3)),
        );
        io.write_u32(ADC2_BASE + ADC_ISQR_OFF, ADC_ISQR_JL_1_IB);
        io.write_u32(
            ADC2_BASE + ADC_CTLR1_OFF,
            ADC_CTLR1_DUALMOD_INJEC_SIMULT | ADC_CTLR1_SCAN,
        );
        let adc2_cal_base = ADC_CTLR2_EXTSEL_SW | ADC_CTLR2_JEXTSEL_SW | ADC_CTLR2_ADON;
        io.write_u32(ADC2_BASE + ADC_CTLR2_OFF, adc2_cal_base);
        io.delay_cycles(720);
        io.write_u32(ADC2_BASE + ADC_CTLR2_OFF, adc2_cal_base | ADC_CTLR2_RSTCAL);
        g = 8192;
        while (io.read_u32(ADC2_BASE + ADC_CTLR2_OFF) & ADC_CTLR2_RSTCAL) != 0 && g > 0 {
            g -= 1;
        }
        io.write_u32(ADC2_BASE + ADC_CTLR2_OFF, adc2_cal_base | ADC_CTLR2_CAL);
        g = 8192;
        while (io.read_u32(ADC2_BASE + ADC_CTLR2_OFF) & ADC_CTLR2_CAL) != 0 && g > 0 {
            g -= 1;
        }
        let _ = io.read_u32(ADC2_BASE + ADC_RDATAR_OFF);

        // Arm slave ADC2 injected trigger (`JEXTTRIG=1 | JEXTSEL=0b111`, matching stock `mot2_022` `0x49c4`),
        // then enable ADC1 `TSVREFE` AFTER `CAL` (`0x4a18`) and wait 1.0 ms for TempSensor + op-amps.
        io.write_u32(
            ADC2_BASE + ADC_CTLR2_OFF,
            ADC_CTLR2_ADON | ADC_CTLR2_EXTSEL_SW | ADC_CTLR2_JEXTSEL_SW | ADC_CTLR2_JEXTTRIG,
        );
        io.write_u32(
            ADC1_BASE + ADC_CTLR2_OFF,
            ADC_CTLR2_ADON
                | ADC_CTLR2_TSVREFE
                | ADC_CTLR2_EXTSEL_SW
                | ADC_CTLR2_JEXTSEL_SW
                | ADC_CTLR2_JEXTTRIG,
        );
        // Wait 20.0 ms for TempSensor + current-sense op-amps to settle with neutral 4-PWM active.
        for _ in 0..20 {
            io.delay_cycles(144_000);
        }

        self.select_adc_fast_currents(io);

        // 32 warmup single-rank `(Ia, Ib)` scans at exact 28.571 kHz (35 us) cadence, with 5.0 us
        // quiet delay (> 2.28 us SAR conversion) so APB2 never polls during SAR bit-trials.
        for _ in 0..32 {
            self.trigger_dual_injected_adc(io);
            io.delay_cycles(720);
            let mut wg = 16_384u32;
            while ((io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0
                || (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0)
                && wg > 0
            {
                wg -= 1;
            }
            io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
            io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
            let _ = io.read_u32(ADC1_BASE + ADC_IDATAR1_OFF);
            let _ = io.read_u32(ADC2_BASE + ADC_IDATAR1_OFF);
            io.delay_cycles(4_320);
        }

        // Measure 256 software-triggered single-rank `(Ia, Ib)` pairs at 28.571 kHz (35 us)
        // matching `on_tim1_up_foc_isr_28k57()` timing and STATR-clear-before-IDATAR1 order.
        let mut sum_a = 0u32;
        let mut sum_b = 0u32;
        let mut min_a = 4095u32;
        let mut max_a = 0u32;
        let mut min_b = 4095u32;
        let mut max_b = 0u32;
        let mut max_a_idx = 0u32;
        let mut max_b_idx = 0u32;
        let mut outliers_a = 0u32;
        let mut outliers_b = 0u32;
        let mut cal_ok = true;
        for i in 0..256u32 {
            self.trigger_dual_injected_adc(io);
            io.delay_cycles(720);
            let mut jg = 16_384u32;
            while ((io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0
                || (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0)
                && jg > 0
            {
                jg -= 1;
            }
            if jg == 0 {
                cal_ok = false;
                if (io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0 {
                    self.adc_fault_diag |= 1 << 0;
                }
                if (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0 {
                    self.adc_fault_diag |= 1 << 1;
                }
            }
            io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
            io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
            let ra = io.read_u32(ADC1_BASE + ADC_IDATAR1_OFF) & 0x0FFF;
            let rb = io.read_u32(ADC2_BASE + ADC_IDATAR1_OFF) & 0x0FFF;
            sum_a += ra;
            sum_b += rb;
            min_a = min_a.min(ra);
            if ra >= max_a {
                max_a = ra;
                max_a_idx = i;
            }
            min_b = min_b.min(rb);
            if rb >= max_b {
                max_b = rb;
                max_b_idx = i;
            }
            if !(2000..=2112).contains(&ra) {
                outliers_a += 1;
            }
            if !(2000..=2112).contains(&rb) {
                outliers_b += 1;
            }
            io.delay_cycles(4_320);
        }
        let avg_a = (sum_a as f32) / 256.0;
        let avg_b = (sum_b as f32) / 256.0;
        let span_a = max_a.saturating_sub(min_a);
        let span_b = max_b.saturating_sub(min_b);
        self.adc_cal_min_a = min_a as u16;
        self.adc_cal_max_a = max_a as u16;
        self.adc_cal_min_b = min_b as u16;
        self.adc_cal_max_b = max_b as u16;
        self.adc_cal_peak_idx = ((max_a_idx as u16) << 8) | (max_b_idx as u16);
        self.adc_cal_outlier_cnt =
            ((outliers_a.min(255) as u16) << 8) | (outliers_b.min(255) as u16);
        self.adc_cal_span_a = span_a.min(u16::MAX as u32) as u16;
        self.adc_cal_span_b = span_b.min(u16::MAX as u32) as u16;
        // Validate `1.65 V +- 0.12 V` (`2048 +- 148` LSB) and ripple (`<= 192` LSB peak-to-peak);
        // keep true measured `(avg_a, avg_b)` for `0x13` diagnostics while faulting `ERR_BIT_ADC_FAULT`.
        let avg_ok = (1900.0..=2196.0).contains(&avg_a) && (1900.0..=2196.0).contains(&avg_b);
        if !avg_ok {
            self.adc_fault_diag |= 1 << 2;
        }
        let span_ok = span_a <= 192 && span_b <= 192;
        if !span_ok {
            self.adc_fault_diag |= 1 << 3;
        }
        self.adc_offset_cal_ok = cal_ok && avg_ok && span_ok;
        self.adc_ia_zero_lsb = clamp_f32(avg_a, 0.0, 4095.0);
        self.adc_ib_zero_lsb = clamp_f32(avg_b, 0.0, 4095.0);

        // Run one single-rank `(Temp, Vbus)` scan with 16.0 us quiet delay (> 14.0 us slow conv)
        // and leave `JEOC` set for `poll_slow_adc_vbus_and_temp()` right after calibration.
        self.select_adc_slow_vbus_temp(io);
        self.trigger_dual_injected_adc(io);
        io.delay_cycles(2_304);
        let mut sg = 16_384u32;
        while ((io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0
            || (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0)
            && sg > 0
        {
            sg -= 1;
        }
    }

    fn init_spi1_9mhz_mt6826s<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(GPIOA_BASE + GPIO_BSHR_OFF, 1 << 4); // CS idle HIGH
        io.write_u32(SPI1_BASE + SPI_CTLR1_OFF, SPI1_CTLR1_9MHZ_MODE3);
    }

    fn init_tim3_step_and_exti8_dir<IO: ChipIo>(&mut self, io: &mut IO) {
        io.write_u32(TIM3_BASE + TIM_CTLR1_OFF, 0);
        io.write_u32(TIM3_BASE + TIM_PSC_OFF, 0);
        io.write_u32(TIM3_BASE + TIM_ATRLR_OFF, 0xFFFF);
        // CH1 = TI1 input with digital glitch filter `IC1F = 4` (`0x0041`)
        io.write_u32(TIM3_BASE + TIM_CHCTLR1_OFF, 0x0041);
        io.write_u32(TIM3_BASE + TIM_CCER_OFF, 0x0000);
        // External Clock Mode 1 (`SMS = 111`) clocked by `TI1FP1` (`TS = 101`) = `0x0057`
        io.write_u32(TIM3_BASE + TIM_SMCFGR_OFF, 0x0057);
        io.write_u32(TIM3_BASE + TIM_CNT_OFF, 0);
        self.last_tim3_cnt_u16 = 0;
        self.tim3_step_total = 0;

        // Route PB8 -> EXTI8 (both edges), PB5 -> EXTI5 (falling edge `< 1 µs` enable wake),
        // and PB11 (`USART3_RX`) -> EXTI11 (falling-edge hardware Event ONLY, zero ISR, waking
        // `WFE` `< 100 ns` into the UART start bit so `DMA1_Channel3` never stalls/overruns!).
        let exticr2 = (io.read_u32(AFIO_BASE + AFIO_EXTICR2_OFF) & !0x00F0) | 0x0010;
        io.write_u32(AFIO_BASE + AFIO_EXTICR2_OFF, exticr2);
        let exticr3 = (io.read_u32(AFIO_BASE + AFIO_EXTICR3_OFF) & !0xF00F) | 0x1001;
        io.write_u32(AFIO_BASE + AFIO_EXTICR3_OFF, exticr3);
        io.write_u32(
            EXTI_BASE + EXTI_RTENR_OFF,
            io.read_u32(EXTI_BASE + EXTI_RTENR_OFF) | EXTI_LINE8_PB8_DIR,
        );
        io.write_u32(
            EXTI_BASE + EXTI_FTENR_OFF,
            io.read_u32(EXTI_BASE + EXTI_FTENR_OFF)
                | EXTI_LINE8_PB8_DIR
                | EXTI_LINE5_PB5_EN
                | EXTI_LINE11_PB11_RX,
        );
        io.write_u32(
            EXTI_BASE + EXTI_EVENR_OFF,
            io.read_u32(EXTI_BASE + EXTI_EVENR_OFF) | EXTI_LINE11_PB11_RX,
        );
        io.write_u32(
            EXTI_BASE + EXTI_INTFR_OFF,
            EXTI_LINE8_PB8_DIR | EXTI_LINE5_PB5_EN | EXTI_LINE11_PB11_RX,
        );
        io.write_u32(
            EXTI_BASE + EXTI_INTENR_OFF,
            io.read_u32(EXTI_BASE + EXTI_INTENR_OFF) | EXTI_LINE8_PB8_DIR | EXTI_LINE5_PB5_EN,
        );

        self.sync_tim3_dir_from_pb8(io, true);
    }

    fn init_usart3_circular_dma_rs485<IO: ChipIo>(&mut self, io: &mut IO) {
        io.write_u32(GPIOA_BASE + GPIO_BCR_OFF, 1 << 0); // PA0 MT6826S MTP = strictly LOW
        io.write_u32(USART3_BASE + USART_CTLR1_OFF, 0);
        io.usart3_clear_error_flags();
        io.write_u32(USART3_BASE + USART_BRR_OFF, USART3_BRR_230400_AT_72MHZ);
        io.bind_rx_dma_ring();
        self.rx_dma_read_idx = 0;
        io.write_u32(USART3_BASE + USART_CTLR3_OFF, USART_CTLR3_DMAR);
        io.write_u32(
            USART3_BASE + USART_CTLR1_OFF,
            USART_CTLR1_UE | USART_CTLR1_RE | USART_CTLR1_TE,
        );
    }

    /// Return `(EXTI9_5, TIM1_UP)` ISR entry addresses for `PFIC` VTF fast-vector channels.
    #[inline(always)]
    fn vtf_isr_addrs() -> (u32, u32) {
        #[cfg(target_arch = "riscv32")]
        {
            extern "C" {
                fn _k2foc_exti9_5_trampoline();
                fn _k2foc_tim1_up_trampoline();
            }
            (
                _k2foc_exti9_5_trampoline as *const () as usize as u32,
                _k2foc_tim1_up_trampoline as *const () as usize as u32,
            )
        }
        #[cfg(not(target_arch = "riscv32"))]
        {
            (0x0000_3300, 0x0000_3380)
        }
    }

    fn init_pfic_interrupts<IO: ChipIo>(&self, io: &mut IO) {
        // Clear any leftover bootloader interrupts and pending flags across all 128 PFIC lines first.
        io.write_u32(PFIC_BASE + PFIC_IRER1_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IRER2_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IRER3_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IRER4_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IPRR1_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IPRR2_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IPRR3_OFF, u32::MAX);
        io.write_u32(PFIC_BASE + PFIC_IPRR4_OFF, u32::MAX);

        // Clear PFIC priority threshold and configure SCTLR (`SLEEPDEEP = 0`, `SEVONPEND = 0`,
        // `WFITOWFE = 1`): `wfi` executes as standard Sleep `WFE`, waking on enabled IRQs
        // (`TIM1_UP`, `EXTI9_5`) AND on `EXTI11` (`PB11` `USART3_RX` start-bit hardware Event)!
        io.write_u32(PFIC_BASE + PFIC_ITHRESDR_OFF, 0);
        io.write_u32(PFIC_BASE + PFIC_SCTLR_OFF, PFIC_SCTLR_WFITOWFE);

        // Bind QingKe V4 Vector-Table-Free (VTF) channels 0 & 1 directly to `EXTI9_5` (IRQ 39)
        // and `TIM1_UP` (IRQ 41) so IRQ entry bypasses the Flash vector-table memory fetch.
        let (exti_addr, tim1_addr) = Self::vtf_isr_addrs();
        io.write_u32(
            PFIC_BASE + PFIC_VTFIDR_OFF,
            (IRQN_EXTI9_5 as u32) | ((IRQN_TIM1_UP as u32) << 8),
        );
        io.write_u32(
            PFIC_BASE + PFIC_VTFADDRR0_OFF,
            (exti_addr & !1) | PFIC_VTFADDRR_EN,
        );
        io.write_u32(
            PFIC_BASE + PFIC_VTFADDRR1_OFF,
            (tim1_addr & !1) | PFIC_VTFADDRR_EN,
        );
        io.write_u32(PFIC_BASE + PFIC_VTFADDRR2_OFF, 0);
        io.write_u32(PFIC_BASE + PFIC_VTFADDRR3_OFF, 0);

        // Give `EXTI9_5` (`DIR` edge) highest preemption priority `0x00` (`0` jitter direction flip)
        // and `TIM1_UP` (`28.571 kHz` FOC ISR) priority `0x20`.
        io.write_u8(PFIC_BASE + PFIC_IPRIOR_OFF + (IRQN_EXTI9_5 as u32), 0x00);
        io.write_u8(PFIC_BASE + PFIC_IPRIOR_OFF + (IRQN_TIM1_UP as u32), 0x20);
        let mask = (1u32 << (IRQN_EXTI9_5 - 32)) | (1u32 << (IRQN_TIM1_UP - 32));
        io.write_u32(PFIC_BASE + PFIC_IENR2_OFF, mask);
    }

    /// Synchronize `TIM3->CTLR1.DIR` immediately from live `PB8` (`DIR`) pin state.
    ///
    /// Verified in stock `mot0_023`/`mot0_022` (`EXTI9_5` `0x0e236..0x0e29a` & `0x04e9c..0x04eb2`):
    /// `PB8 == HIGH` (`1`) counts UP (`CTLR1.DIR = 0`) and `PB8 == LOW` (`0`) counts DOWN (`CTLR1.DIR = 1`)
    /// when `!motion_dir_inverted`, inverted only when `motion_dir_inverted`.
    /// Uses pure integer boolean logic so `EXTI9_5` emits zero FPU instructions!
    #[inline]
    pub fn sync_tim3_dir_from_pb8<IO: ChipIo>(&self, io: &mut IO, enable_cen: bool) {
        let pb8_high = (io.read_u32(GPIOB_BASE + GPIO_INDR_OFF) & (1 << 8)) != 0;
        let count_down = (!pb8_high) ^ self.motion_dir_inverted;
        let mut ctlr1 = if enable_cen { TIM_CTLR1_CEN } else { 0 };
        if count_down {
            ctlr1 |= TIM_CTLR1_DIR_DOWN;
        }
        io.write_u32(TIM3_BASE + TIM_CTLR1_OFF, ctlr1);
    }

    /// `EXTI9_5_IRQHandler` (`mtvec[39]`): services `PB8` (`DIR`) direction edges and `PB5` (`~EN`)
    /// falling-edge hardware wakeup out of disabled standby sleep (`< 1 µs` at `144 MHz`, `~150 µs`
    /// PLL relock from `12 MHz HSE` deep standby). Returns `true` if standby was exited.
    #[inline]
    pub fn on_exti8_dir_irq<IO: ChipIo>(&mut self, io: &mut IO) -> bool {
        let intfr = io.read_u32(EXTI_BASE + EXTI_INTFR_OFF);
        let en_fall = (intfr & EXTI_LINE5_PB5_EN) != 0;
        let clear_mask = EXTI_LINE8_PB8_DIR | if en_fall { EXTI_LINE5_PB5_EN } else { 0 };
        io.write_u32(EXTI_BASE + EXTI_INTFR_OFF, clear_mask);
        self.sync_tim3_dir_from_pb8(io, true);
        if en_fall && self.standby_sleep_active {
            self.exit_standby_sleep_fast(io);
            true
        } else {
            false
        }
    }

    /// Read `15-bit` (`0..32,767`) mechanical angle from MagnTek `MT6826S` / `MT6835` over `SPI1`.
    #[inline]
    pub fn read_mt6826s_15b<IO: ChipIo>(&mut self, io: &mut IO) -> Option<u16> {
        io.write_u32(GPIOA_BASE + GPIO_BCR_OFF, 1 << 4); // CS LOW
        let rx = io.spi1_transfer4([0x30, 0x03, 0x00, 0x00]);
        io.write_u32(GPIOA_BASE + GPIO_BSHR_OFF, 1 << 4); // CS HIGH
        let bytes = rx?;
        let raw16 = ((bytes[2] as u16) << 8) | (bytes[3] as u16);
        let enc15 = (raw16 >> 1) & 0x7FFF;
        self.last_encoder_15b = enc15;
        Some(enc15)
    }

    /// Read active-LOW `PB5` (`~EN`): returns `true` when asserted (`PB5 == 0`).
    #[inline(always)]
    pub fn is_pb5_enable_low<IO: ChipIo>(&self, io: &IO) -> bool {
        (io.read_u32(GPIOB_BASE + GPIO_INDR_OFF) & (1 << 5)) == 0
    }

    /// Immediately cut H-bridge power (`PB9 = LOW`) and set neutral unipolar `TIM1_CH1..4` duties (`[2520; 4]`).
    #[inline(always)]
    pub fn force_bridge_off_and_neutral_pwm<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(GPIOB_BASE + GPIO_BCR_OFF, 1 << 9);
        io.write_u32(TIM1_BASE + TIM_BDTR_OFF, 0);
        let neutral = NEUTRAL_DUTIES_4PWM[0] as u32;
        io.write_u32(TIM1_BASE + TIM_CH1CVR_OFF, neutral);
        io.write_u32(TIM1_BASE + TIM_CH2CVR_OFF, neutral);
        io.write_u32(TIM1_BASE + TIM_CH3CVR_OFF, neutral);
        io.write_u32(TIM1_BASE + TIM_CH4CVR_OFF, neutral);
    }

    #[inline(always)]
    pub fn write_pwm_and_bridge_en<IO: ChipIo>(&self, io: &mut IO, ccr: [u16; 4], bridge_en: bool) {
        io.write_u32(TIM1_BASE + TIM_CH1CVR_OFF, ccr[0] as u32);
        io.write_u32(TIM1_BASE + TIM_CH2CVR_OFF, ccr[1] as u32);
        io.write_u32(TIM1_BASE + TIM_CH3CVR_OFF, ccr[2] as u32);
        io.write_u32(TIM1_BASE + TIM_CH4CVR_OFF, ccr[3] as u32);
        if bridge_en {
            io.write_u32(TIM1_BASE + TIM_BDTR_OFF, TIM_BDTR_MOE);
            io.write_u32(GPIOB_BASE + GPIO_BSHR_OFF, 1 << 9);
        } else {
            io.write_u32(GPIOB_BASE + GPIO_BCR_OFF, 1 << 9);
            io.write_u32(TIM1_BASE + TIM_BDTR_OFF, 0);
        }
    }

    /// Power down `ADC1/ADC2` analog front-ends (`ADON = 0`, `TSVREFE = 0`) while keeping digital
    /// registers and factory `ADC_CAL` calibration retained in silicon.
    #[inline(always)]
    pub fn adc_power_down<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(ADC1_BASE + ADC_CTLR2_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_CTLR2_OFF, 0);
        io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
    }

    /// Power on `ADC1/ADC2` (`ADON = 1`, `TSVREFE = 1`) ready for injected software-triggered scans.
    #[inline(always)]
    pub fn adc_power_on<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(
            ADC2_BASE + ADC_CTLR2_OFF,
            ADC_CTLR2_ADON | ADC_CTLR2_EXTSEL_SW | ADC_CTLR2_JEXTSEL_SW | ADC_CTLR2_JEXTTRIG,
        );
        io.write_u32(
            ADC1_BASE + ADC_CTLR2_OFF,
            ADC_CTLR2_ADON
                | ADC_CTLR2_TSVREFE
                | ADC_CTLR2_EXTSEL_SW
                | ADC_CTLR2_JEXTSEL_SW
                | ADC_CTLR2_JEXTTRIG,
        );
    }

    /// Number of `35 µs` active-rate ticks elapsed per standby `TIM1_UP` wakeup (`32` @ `144 MHz`, `384` @ `6 MHz`).
    #[inline(always)]
    pub fn standby_tick_equiv(&self) -> u32 {
        if self.clock_scaled_6mhz {
            STANDBY_6MHZ_TICK_EQUIV
        } else {
            STANDBY_TICK_EQUIV
        }
    }

    #[inline(always)]
    fn set_apb2_periph_clocks<IO: ChipIo>(&self, io: &mut IO, mask: u32, enable: bool) {
        let cur = io.read_u32(RCC_BASE + RCC_APB2PCENR_OFF);
        if enable {
            io.write_u32(RCC_BASE + RCC_APB2PCENR_OFF, cur | mask);
            // Readback barrier ensures APB2 clock gate opens before the next peripheral access
            let _ = io.read_u32(RCC_BASE + RCC_APB2PCENR_OFF);
        } else {
            io.write_u32(RCC_BASE + RCC_APB2PCENR_OFF, cur & !mask);
        }
    }

    /// Park or restore the `PC13` status LED pin: parking sets `PC13` to `GPIO_MODE_AIN` (Hi-Z,
    /// polarity-agnostic zero current) and gates `IOPCEN` off during non-faulted standby; restoring
    /// ungates `IOPCEN` and returns `PC13` to `OUT_PP_50MHZ` for active heartbeat or fault blink.
    #[inline]
    fn set_pc13_led_parked<IO: ChipIo>(&mut self, io: &mut IO, park: bool) {
        if park == self.pc13_led_parked {
            return;
        }
        if park {
            let pc_cfghr = io.read_u32(GPIOC_BASE + GPIO_CFGHR_OFF) & !(0xF << 20);
            io.write_u32(GPIOC_BASE + GPIO_CFGHR_OFF, pc_cfghr | (GPIO_MODE_AIN << 20));
            self.set_apb2_periph_clocks(io, RCC_APB2_IOPCEN, false);
            self.pc13_led_parked = true;
        } else {
            self.set_apb2_periph_clocks(io, RCC_APB2_IOPCEN, true);
            let pc_cfghr = io.read_u32(GPIOC_BASE + GPIO_CFGHR_OFF) & !(0xF << 20);
            io.write_u32(
                GPIOC_BASE + GPIO_CFGHR_OFF,
                pc_cfghr | (GPIO_MODE_OUT_PP_50MHZ << 20),
            );
            self.pc13_led_parked = false;
        }
    }

    /// Reprogram `USART3->BRR` per the `CH32V303` Reference Manual rule (`UE = 0` required when
    /// modifying `BRR` so the fractional baud divider reloads cleanly!) while holding `PB10` (`TX`)
    /// driven `OUT_PP HIGH` so the shared `/dev/ttyS5` RS-485 bus sees zero glitch!
    #[inline]
    fn update_usart3_brr_glitch_free<IO: ChipIo>(&self, io: &mut IO, new_brr: u32) {
        // 1. Pre-latch PB10 = HIGH and switch PB10 (GPIOB_CFGHR[11:8]) AF_PP -> OUT_PP (zero bus glitch)
        io.write_u32(GPIOB_BASE + GPIO_BSHR_OFF, 1 << 10);
        let saved_cfghr = io.read_u32(GPIOB_BASE + GPIO_CFGHR_OFF);
        let pb10_out_pp = (saved_cfghr & !(0xF << 8)) | (GPIO_MODE_OUT_PP_50MHZ << 8);
        io.write_u32(GPIOB_BASE + GPIO_CFGHR_OFF, pb10_out_pp);

        // 2. Disable USART3 (UE=0), program BRR, re-enable UE|RE|TE so silicon latches new divider cleanly
        let saved_ctlr1 = io.read_u32(USART3_BASE + USART_CTLR1_OFF);
        io.write_u32(USART3_BASE + USART_CTLR1_OFF, saved_ctlr1 & !USART_CTLR1_UE);
        io.write_u32(USART3_BASE + USART_BRR_OFF, new_brr);
        io.write_u32(
            USART3_BASE + USART_CTLR1_OFF,
            saved_ctlr1 | USART_CTLR1_UE | USART_CTLR1_RE | USART_CTLR1_TE,
        );
        io.usart3_clear_error_flags();

        // 3. Hand PB10 cleanly back to USART3 TX AF_PP (pin remained solidly HIGH throughout)
        io.write_u32(GPIOB_BASE + GPIO_CFGHR_OFF, saved_cfghr);
    }

    /// Returns `true` only when `USART3` TX/RX and `PB11` (`USART3_RX`) are completely idle with
    /// zero unread bytes in `DMA1_Channel3`, making a `144 MHz -> 12 MHz` clock switch glitch-free.
    #[inline]
    pub fn is_rs485_bus_quiescent_for_clock_switch<IO: ChipIo>(&self, io: &IO) -> bool {
        let pb11_high = (io.read_u32(GPIOB_BASE + GPIO_INDR_OFF) & (1 << 11)) != 0;
        let statr = io.read_u32(USART3_BASE + USART_STATR_OFF);
        let tx_idle = (statr & (USART_STATR_TXE | USART_STATR_TC)) == (USART_STATR_TXE | USART_STATR_TC);
        let rx_idle = (statr & USART_STATR_RXNE) == 0;
        let cntr = io.read_u32(DMA1_CH3_BASE + DMA_CNTR_OFF);
        let write_idx = (256u32.wrapping_sub(cntr) & 0xFF) as u8;
        pb11_high && tx_idle && rx_idle && write_idx == self.rx_dma_read_idx
    }

    /// Enter low-power disabled standby (`MOE = 0`, `PB9 = LOW`, `ADC` powered down, `TIM1->RPTCR = 63`
    /// -> `892.9 Hz` / `1.12 ms` wakeup cadence so the main loop spends `> 99%` of time in `WFE`).
    /// Parks `PC13` LED Hi-Z (`GPIO_MODE_AIN`, `IOPCEN = 0`) when `!faulted`.
    pub fn enter_standby_sleep<IO: ChipIo>(&mut self, io: &mut IO, faulted: bool) {
        self.standby_sleep_active = true;
        self.standby_poll_div = 0;
        self.slow_adc_pending = false;
        self.adc_warmup_ticks = 0;
        self.adc_power_down(io);
        self.set_pc13_led_parked(io, !faulted);
        io.write_u32(TIM1_BASE + TIM_PSC_OFF, TIM1_PSC_ACTIVE);
        io.write_u32(TIM1_BASE + TIM_RPTCR_OFF, TIM1_RPTCR_STANDBY);
        io.write_u32(TIM1_BASE + TIM_SWEVGR_OFF, TIM_SWEVGR_UG);
        io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        io.write_u32(PFIC_BASE + PFIC_IPRR2_OFF, 1u32 << (IRQN_TIM1_UP - 32));
    }

    #[inline(always)]
    pub const fn brr_for_72mhz(baud_code: u8) -> u32 {
        match baud_code {
            1 => USART3_BRR_625000_AT_72MHZ,
            2 => USART3_BRR_1250000_AT_72MHZ,
            _ => USART3_BRR_230400_AT_72MHZ,
        }
    }

    /// Reprogram `USART3` to a dynamically selected RS-485 baud tier (`0 = 230.4k`, `1 = 625k`,
    /// `2 = 1.25M`). Safely restores `144 MHz PLL` first if currently in `6/12 MHz HSE` standby,
    /// switches `USART3->BRR` glitch-free (`PB10` held `OUT_PP HIGH`), and resyncs `rx_dma_read_idx`.
    pub fn set_bus_baud<IO: ChipIo>(&mut self, io: &mut IO, baud_code: u8) {
        let code = if baud_code <= 2 { baud_code } else { 0 };
        if self.clock_scaled_6mhz {
            self.restore_clocks_144mhz_from_6mhz(io);
            io.write_u32(TIM1_BASE + TIM_PSC_OFF, TIM1_PSC_ACTIVE);
            io.write_u32(
                TIM1_BASE + TIM_RPTCR_OFF,
                if self.standby_sleep_active {
                    TIM1_RPTCR_STANDBY
                } else {
                    TIM1_RPTCR_ACTIVE
                },
            );
            io.write_u32(TIM1_BASE + TIM_SWEVGR_OFF, TIM_SWEVGR_UG);
            io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        }
        self.bus_baud_code = code;
        self.update_usart3_brr_glitch_free(io, Self::brr_for_72mhz(code));
        let cntr = io.read_u32(DMA1_CH3_BASE + DMA_CNTR_OFF);
        self.rx_dma_read_idx = (256u32.wrapping_sub(cntr) & 0xFF) as u8;
    }

    /// Deepen confirmed disabled standby from `144 MHz PLL` down to `HSE` (`PLLON = 0`):
    /// - At `230.4k` (`baud_code == 0`): `6 MHz HSE` (`HPRE=/2`, `BRR=26`, `PSC=7`, `RPTCR=3` = `13.44 ms`).
    /// - At `625k` (`baud_code == 1`): `12 MHz HSE` (`HPRE=/1`, `BRR=19`, `PSC=15`, `RPTCR=3` = `13.44 ms`).
    /// - At `1.25M` (`baud_code == 2`): stays in `144 MHz` `WFE` (`returns false`) until `10 s` bus silence
    ///   auto-reverts baud to `230.4k`, then drops straight into `6 MHz HSE`!
    pub fn enter_clock_scaled_6mhz<IO: ChipIo>(&mut self, io: &mut IO) -> bool {
        if !self.standby_sleep_active
            || self.clock_scaled_6mhz
            || self.dfu_reset_pending
            || self.bus_baud_code >= 2
            || !self.is_rs485_bus_quiescent_for_clock_switch(io)
        {
            return false;
        }
        let ctlr0 = io.read_u32(RCC_BASE + RCC_CTLR_OFF);
        if (ctlr0 & (RCC_CTLR_HSEON | RCC_CTLR_HSERDY)) != (RCC_CTLR_HSEON | RCC_CTLR_HSERDY) {
            return false;
        }

        self.force_bridge_off_and_neutral_pwm(io);
        self.adc_power_down(io);
        self.standby_poll_div = 3; // Start in quiet window with ADC1/2 & SPI1 gated off

        // 1. Switch SYSCLK: PLL (144 MHz) -> HSE (12 MHz) while PPRE1=/2 (APB1 never exceeds 72 MHz)
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, CFGR0_144MHZ_BASE | RCC_CFGR0_SW_HSE);
        let mut guard = 65_535u32;
        while (io.read_u32(RCC_BASE + RCC_CFGR0_OFF) & RCC_CFGR0_SWS_MASK) != RCC_CFGR0_SWS_HSE
            && guard > 0
        {
            guard -= 1;
        }
        if guard == 0 {
            io.write_u32(RCC_BASE + RCC_CFGR0_OFF, CFGR0_144MHZ_BASE | RCC_CFGR0_SW_PLL);
            return false;
        }

        // 2. Power down 144 MHz PLL (`PLLON = 0`) and wait for `PLLRDY == 0` BEFORE rewriting CFGR0
        io.write_u32(RCC_BASE + RCC_CTLR_OFF, ctlr0 & !RCC_CTLR_PLLON);
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CTLR_OFF) & RCC_CTLR_PLLRDY) != 0 && guard > 0 {
            guard -= 1;
        }

        // 3. Configure HSE standby prescalers (`6 MHz` @ `230.4k` or `12 MHz` @ `625k`) & BRR glitch-free!
        let (standby_cfgr0, standby_brr, standby_psc) = if self.bus_baud_code == 1 {
            (
                CFGR0_12MHZ_HSE,
                USART3_BRR_625000_AT_12MHZ,
                TIM1_PSC_STANDBY_12MHZ,
            )
        } else {
            (
                CFGR0_6MHZ_HSE,
                USART3_BRR_230400_AT_6MHZ,
                TIM1_PSC_STANDBY_6MHZ,
            )
        };
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, standby_cfgr0);
        self.update_usart3_brr_glitch_free(io, standby_brr);

        // 4. Gate off unused ADC1/ADC2/SPI1 APB2 clocks & rescale TIM1 to exact 13.44 ms cadence
        self.set_apb2_periph_clocks(io, RCC_APB2_STANDBY_GATE_MASK, false);
        io.write_u32(TIM1_BASE + TIM_PSC_OFF, standby_psc);
        io.write_u32(TIM1_BASE + TIM_RPTCR_OFF, TIM1_RPTCR_STANDBY_6MHZ);
        io.write_u32(TIM1_BASE + TIM_SWEVGR_OFF, TIM_SWEVGR_UG);
        io.write_u32(TIM1_BASE + TIM_INTFR_OFF, 0);
        io.write_u32(PFIC_BASE + PFIC_IPRR2_OFF, 1u32 << (IRQN_TIM1_UP - 32));

        self.clock_scaled_6mhz = true;
        self.clock_scale_entries = self.clock_scale_entries.saturating_add(1);
        true
    }

    /// Restore `144 MHz PLL`, `HPRE = /1`, `PPRE1 = /2`, active `USART3->BRR`, and `ADC1/ADC2/SPI1`
    /// APB2 clocks on motor enable (`~100–200 µs` PLL lock while `TIM3` keeps counting every `PB4` step).
    pub fn restore_clocks_144mhz_from_6mhz<IO: ChipIo>(&mut self, io: &mut IO) {
        if !self.clock_scaled_6mhz {
            return;
        }
        // 1. Re-enable ADC1/ADC2/SPI1 APB2 peripheral clocks (+ readback barrier)
        self.set_apb2_periph_clocks(io, RCC_APB2_STANDBY_GATE_MASK, true);

        // 2. Program HPRE=/1, PPRE1=/2, ADCPRE=/8, PLLSRC=HSE, PLLMUL=12 while PLLON==0 (still on 12 MHz HSE),
        //    then relock 144 MHz PLL (~100-200 us while hardware TIM3 counts every PB4 step pulse!)
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, CFGR0_144MHZ_BASE | RCC_CFGR0_SW_HSE);
        let ctlr = io.read_u32(RCC_BASE + RCC_CTLR_OFF) | RCC_CTLR_HSEON | RCC_CTLR_PLLON;
        io.write_u32(RCC_BASE + RCC_CTLR_OFF, ctlr);
        let mut guard = 65_535u32;
        while (io.read_u32(RCC_BASE + RCC_CTLR_OFF) & RCC_CTLR_PLLRDY) == 0 && guard > 0 {
            guard -= 1;
        }

        // 3. Switch SYSCLK -> 144 MHz PLL (PCLK1 = 72 MHz) and wait for SWS == PLL
        io.write_u32(RCC_BASE + RCC_CFGR0_OFF, CFGR0_144MHZ_BASE | RCC_CFGR0_SW_PLL);
        guard = 65_535;
        while (io.read_u32(RCC_BASE + RCC_CFGR0_OFF) & RCC_CFGR0_SWS_MASK) != RCC_CFGR0_SWS_PLL
            && guard > 0
        {
            guard -= 1;
        }

        // 4. Reprogram active `72 MHz` USART3->BRR cleanly via UE=0 with PB10 held OUT_PP HIGH!
        self.update_usart3_brr_glitch_free(io, Self::brr_for_72mhz(self.bus_baud_code));
        self.clock_scaled_6mhz = false;
    }

    /// Exit disabled standby immediately (`< 1 µs` from `144 MHz`, `~150 µs` PLL relock from `6 MHz`):
    /// restores `144 MHz PLL` + `ADC1/ADC2/SPI1/IOPC` clocks, `PC13 = OUT_PP_50MHZ`, `TIM1->PSC = 0`,
    /// `TIM1->RPTCR = 1` (`28.571 kHz`), powers `ADC1/ADC2` on with a `70 µs` (`2`-tick) `t_STAB` guard,
    /// and fires `TIM1->SWEVGR = UG`.
    pub fn exit_standby_sleep_fast<IO: ChipIo>(&mut self, io: &mut IO) {
        self.restore_clocks_144mhz_from_6mhz(io);
        self.set_pc13_led_parked(io, false);
        self.standby_sleep_active = false;
        self.slow_adc_pending = false;
        self.adc_warmup_ticks = ADC_WAKE_WARMUP_TICKS;
        self.adc_power_on(io);
        self.select_adc_fast_currents(io);
        io.write_u32(TIM1_BASE + TIM_PSC_OFF, TIM1_PSC_ACTIVE);
        io.write_u32(TIM1_BASE + TIM_RPTCR_OFF, TIM1_RPTCR_ACTIVE);
        io.write_u32(TIM1_BASE + TIM_SWEVGR_OFF, TIM_SWEVGR_UG);
    }

    /// Re-select fast `(Ia, Ib)` ADC muxing and clear `STATR` at the end of the `70 µs` (`2`-tick)
    /// `ADON` wakeup guard so any slow standby scan interrupted mid-flight cannot contaminate `Ia/Ib`.
    #[inline(always)]
    pub fn finish_adc_wakeup_warmup<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
        self.select_adc_fast_currents(io);
    }

    /// Decimated standby telemetry & fault-LED service (`13.95 Hz` @ `144 MHz` / `4.65 Hz` @ `6 MHz`):
    /// keeps `PC13` parked Hi-Z (`IOPCEN = 0`) when non-faulted, blinks `PC13` at `4 Hz` when faulted,
    /// and power-cycles `ADC1/2` (plus gates `ADC1/2` + `SPI1` APB2 clocks in `6 MHz HSE` standby),
    /// returning `true` when fresh `(Vbus, Temp, Encoder)` telemetry was captured.
    pub fn service_standby_slow_telemetry<IO: ChipIo>(&mut self, io: &mut IO, faulted: bool) -> bool {
        let phase = self.standby_poll_div;
        let poll_mask = if self.clock_scaled_6mhz { 15 } else { 63 };
        self.standby_poll_div = phase.wrapping_add(1) & poll_mask;

        self.set_pc13_led_parked(io, !faulted);
        if faulted {
            let tick_equiv = self.standby_tick_equiv() as u16;
            self.heartbeat_div = self.heartbeat_div.wrapping_add(tick_equiv);
            if (self.heartbeat_div & 0x0FFF) < tick_equiv {
                if (io.read_u32(GPIOC_BASE + GPIO_OUTDR_OFF) & (1 << 13)) != 0 {
                    io.write_u32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 13);
                } else {
                    io.write_u32(GPIOC_BASE + GPIO_BSHR_OFF, 1 << 13);
                }
            }
        }

        match phase {
            0 => {
                if self.clock_scaled_6mhz {
                    self.set_apb2_periph_clocks(io, RCC_APB2_ADC1EN | RCC_APB2_ADC2EN, true);
                }
                self.adc_power_on(io);
                self.select_adc_slow_vbus_temp(io);
                false
            }
            1 => {
                self.trigger_dual_injected_adc(io);
                false
            }
            2 => {
                self.poll_slow_adc_vbus_and_temp(io);
                self.adc_power_down(io);
                if self.clock_scaled_6mhz {
                    self.set_apb2_periph_clocks(io, RCC_APB2_ADC1EN | RCC_APB2_ADC2EN, false);
                    self.set_apb2_periph_clocks(io, RCC_APB2_SPI1EN, true);
                }
                if let Some(enc) = self.read_mt6826s_15b(io) {
                    self.last_encoder_15b = enc;
                }
                if self.clock_scaled_6mhz {
                    self.set_apb2_periph_clocks(io, RCC_APB2_SPI1EN, false);
                }
                true
            }
            _ => false,
        }
    }

    #[inline(always)]
    pub fn set_pb3_stall_pin<IO: ChipIo>(&self, io: &mut IO, asserted: bool) {
        if asserted {
            io.write_u32(GPIOB_BASE + GPIO_BSHR_OFF, 1 << 3);
        } else {
            io.write_u32(GPIOB_BASE + GPIO_BCR_OFF, 1 << 3);
        }
    }

    /// Unwrap `16-bit` `TIM3->CNT` (`PB4` hardware `STEP` pulse counter) into 64-bit cumulative
    /// microsteps and capture `144 MHz` `STK->CNTL` timestamp when step pulses arrived.
    #[inline]
    pub fn sample_tim3_steps_and_stk<IO: ChipIo>(&mut self, io: &IO) -> (i64, Option<u32>) {
        let now_cnt = (io.read_u32(TIM3_BASE + TIM_CNT_OFF) & 0xFFFF) as u16;
        let now_stk = io.read_u32(STK_BASE + STK_CNTL_OFF);
        let delta = (now_cnt.wrapping_sub(self.last_tim3_cnt_u16)) as i16;
        self.last_tim3_cnt_u16 = now_cnt;
        if delta != 0 {
            self.tim3_step_total += delta as i64;
            self.latest_step_edge_cycles = Some(now_stk);
        }
        (self.tim3_step_total, self.latest_step_edge_cycles)
    }

    /// Wait (bounded) for dual-injected simultaneous scan `ADC1+ADC2` `JEOC` (`16.28 us` for 2-rank
    /// scan, overlapping `SPI1` `MT6826S` read), clear `JEOC`, and decode `(ia_a, ib_a, adc_sat)`.
    ///
    /// Note: Current feedback sign is strictly PCB-fixed (`+1.0`, never `motion_dir_sign`!).
    #[inline]
    pub fn wait_and_read_phase_currents_ab<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        spec: &BoardSpec,
    ) -> Option<(f32, f32, bool)> {
        let mut guard = 16_384u32;
        while ((io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0
            || (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0)
            && guard > 0
        {
            guard -= 1;
        }
        if guard == 0 {
            if (io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0 {
                self.adc_fault_diag |= 1 << 4;
            }
            if (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) == 0 {
                self.adc_fault_diag |= 1 << 5;
            }
            return None;
        }
        io.write_u32(ADC1_BASE + ADC_STATR_OFF, 0);
        io.write_u32(ADC2_BASE + ADC_STATR_OFF, 0);
        let raw_a = (io.read_u32(ADC1_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
        let raw_b = (io.read_u32(ADC2_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
        let adc_sat = !(25..4072).contains(&raw_a) || !(25..4072).contains(&raw_b);
        let ia = spec.adc_to_current_a(raw_a, self.adc_ia_zero_lsb, 1.0);
        let ib = spec.adc_to_current_a(raw_b, self.adc_ib_zero_lsb, 1.0);
        Some((ia, ib, adc_sat))
    }

    /// Read simultaneous `Ia` (`PA3`, `ADC1->IDATAR1`) and `Ib` (`PA2`, `ADC2->IDATAR1`) without waiting.
    #[inline(always)]
    pub fn read_phase_currents_ab<IO: ChipIo>(&self, io: &IO, spec: &BoardSpec) -> (f32, f32) {
        let raw_a = (io.read_u32(ADC1_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
        let raw_b = (io.read_u32(ADC2_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
        let ia = spec.adc_to_current_a(raw_a, self.adc_ia_zero_lsb, 1.0);
        let ib = spec.adc_to_current_a(raw_b, self.adc_ib_zero_lsb, 1.0);
        (ia, ib)
    }

    /// Non-blocking single-rank slow-ADC read of `PA1` `Vbus` (`ADC2->IDATAR1`) and `IN16` die temp
    /// (`ADC1->IDATAR1`), gated strictly on `JEOC` so boot UVLO stays `0.0 V` if ADC never ran.
    pub fn poll_slow_adc_vbus_and_temp<IO: ChipIo>(&mut self, io: &mut IO) {
        if (io.read_u32(ADC2_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) != 0 {
            let raw_vbus = (io.read_u32(ADC2_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
            let v = BoardSpec::adc_to_vbus_v(raw_vbus);
            if v.is_finite() && (0.0..=60.0).contains(&v) {
                self.cached_vbus_v = v;
            }
        }
        if (io.read_u32(ADC1_BASE + ADC_STATR_OFF) & ADC_STATR_JEOC) != 0 {
            let raw_temp = (io.read_u32(ADC1_BASE + ADC_IDATAR1_OFF) & 0x0FFF) as u16;
            self.cached_mcu_temp_c = Self::convert_die_temp_c(raw_temp, io.read_u32(TS_CAL_ADDR));
        }
    }

    #[inline]
    pub fn convert_die_temp_c(raw_12b: u16, ts_cal_word: u32) -> f32 {
        let cal_lo = (ts_cal_word & 0xFFFF) as u16;
        let cal_hi = ((ts_cal_word >> 16) & 0xFFFF) as u16;
        let (v25_mv, t0_c) = if (1100..=1800).contains(&cal_lo) && (15..=40).contains(&cal_hi) {
            (cal_lo as f32, cal_hi as f32)
        } else {
            (1430.0, 25.0)
        };
        let vsense_mv = (raw_12b as f32) * (3300.0 / 4096.0);
        clamp_f32(t0_c + (v25_mv - vsense_mv) / 4.3, -40.0, 150.0)
    }

    /// Tick periodic slow-ADC (`Temp`, `Vbus` single-rank kick in idle half of period) + LED
    /// heartbeat inside the `28.571 kHz` ISR (`0` blocking loops).
    #[inline]
    pub fn tick_aux_28k57<IO: ChipIo>(&mut self, io: &mut IO, faulted: bool, adc_valid: bool) {
        self.slow_adc_div = self.slow_adc_div.wrapping_add(1);
        if (self.slow_adc_div & 0x3F) == 0 && adc_valid {
            self.select_adc_slow_vbus_temp(io);
            self.trigger_dual_injected_adc(io);
            self.slow_adc_pending = true;
        }
        self.heartbeat_div = self.heartbeat_div.wrapping_add(1);
        let blink_mask = if faulted { 0x0FFF } else { 0x3FFF };
        if (self.heartbeat_div & blink_mask) == 0 {
            if (io.read_u32(GPIOC_BASE + GPIO_OUTDR_OFF) & (1 << 13)) != 0 {
                io.write_u32(GPIOC_BASE + GPIO_BCR_OFF, 1 << 13);
            } else {
                io.write_u32(GPIOC_BASE + GPIO_BSHR_OFF, 1 << 13);
            }
        }
    }

    /// Execute one tick of the one-time startup $u_d / i_d$ shunt & winding resistance safety gate.
    /// Returns `Some(ccr)` while probing (before closed-loop torque is handed to `FocController`),
    /// or `None` once `ShuntProbeStatus::Passed`.
    pub fn step_startup_shunt_probe<IO: ChipIo>(
        &mut self,
        io: &mut IO,
        spec: &BoardSpec,
        elec_offset_rad: f32,
        phase_order_invert: bool,
        pre_sampled_enc: Option<u16>,
        ia_a: f32,
        ib_a_raw: f32,
    ) -> Option<Result<[u16; 4], u32>> {
        match self.shunt_probe {
            ShuntProbeStatus::Passed => None,
            ShuntProbeStatus::Faulted(bits) => {
                self.force_bridge_off_and_neutral_pwm(io);
                Some(Err(bits))
            }
            ShuntProbeStatus::Pending => {
                self.shunt_probe = ShuntProbeStatus::Running { tick: 0 };
                self.shunt_probe_id_accum = 0.0;
                self.shunt_probe_ia_accum = 0.0;
                self.shunt_probe_ib_accum = 0.0;
                self.shunt_probe_stage1_id_a = 0.0;
                self.step_startup_shunt_probe(
                    io,
                    spec,
                    elec_offset_rad,
                    phase_order_invert,
                    pre_sampled_enc,
                    ia_a,
                    ib_a_raw,
                )
            }
            ShuntProbeStatus::Running { tick } => {
                let enc_opt = pre_sampled_enc.or_else(|| self.read_mt6826s_15b(io));
                let Some(enc_15b) = enc_opt else {
                    self.shunt_probe_fault_code = 5;
                    self.shunt_probe = ShuntProbeStatus::Faulted(ERR_BIT_ENCODER_READ);
                    self.force_bridge_off_and_neutral_pwm(io);
                    return Some(Err(ERR_BIT_ENCODER_READ));
                };
                // Two-point differential $d$-axis probe (`ud1 -> ud2`):
                // cancels `24 V` H-bridge deadtime drop (`~0.37 V` / `525 ns` in stock `022`/`023`)
                // while keeping `023` peak phase current `<= 1.35 A` below the `±1.63 A` ADC ceiling!
                let (ud1_v, ud2_v) = match spec.variant {
                    BoardVariant::Nema17Axis023 => (0.70, 1.25),
                    BoardVariant::ExtruderPancake022 => (0.80, 1.50),
                };
                let mech_rad = BoardSpec::encoder_15b_to_mech_rad(enc_15b);
                let elec_rad = (STEPPER_POLE_PAIRS as f32) * mech_rad - elec_offset_rad;
                let (sin_e, cos_e) = sin_cos_f32(elec_rad);
                let ib_a = if phase_order_invert {
                    -ib_a_raw
                } else {
                    ib_a_raw
                };
                let (id_meas, _iq_meas) = park_2phase(ia_a, ib_a, sin_e, cos_e);

                let next_tick = tick + 1;
                if tick < SHUNT_PROBE_STAGE_TICKS {
                    if tick >= SHUNT_PROBE_SETTLE_TICKS {
                        self.shunt_probe_id_accum += id_meas;
                    }
                    if next_tick == SHUNT_PROBE_STAGE_TICKS {
                        let avg_id1 = self.shunt_probe_id_accum / (SHUNT_PROBE_AVG_TICKS as f32);
                        self.shunt_probe_stage1_id_a = avg_id1;
                        self.shunt_probe_avg_id1_ma =
                            clamp_f32(avg_id1 * 1000.0, -32768.0, 32767.0) as i16;
                        self.shunt_probe_id_accum = 0.0;
                        self.shunt_probe_ia_accum = 0.0;
                        self.shunt_probe_ib_accum = 0.0;
                    }
                } else {
                    if tick >= SHUNT_PROBE_STAGE_TICKS + SHUNT_PROBE_SETTLE_TICKS {
                        self.shunt_probe_id_accum += id_meas;
                        self.shunt_probe_ia_accum += ia_a;
                        self.shunt_probe_ib_accum += ib_a_raw;
                    }
                    if next_tick >= SHUNT_PROBE_TOTAL_TICKS {
                        let samples = SHUNT_PROBE_AVG_TICKS as f32;
                        let avg_id2 = self.shunt_probe_id_accum / samples;
                        let avg_ia2 = self.shunt_probe_ia_accum / samples;
                        let avg_ib2 = self.shunt_probe_ib_accum / samples;
                        self.shunt_probe_avg_id_ma =
                            clamp_f32(avg_id2 * 1000.0, -32768.0, 32767.0) as i16;
                        self.shunt_probe_avg_ia_ma =
                            clamp_f32(avg_ia2 * 1000.0, -32768.0, 32767.0) as i16;
                        self.shunt_probe_avg_ib_ma =
                            clamp_f32(avg_ib2 * 1000.0, -32768.0, 32767.0) as i16;
                        let did = avg_id2 - self.shunt_probe_stage1_id_a;
                        if abs_f32(did) >= 0.005 {
                            self.measured_loop_r_ohm = (ud2_v - ud1_v) / abs_f32(did);
                        }
                        match spec.verify_shunt_and_winding_resistance_diff(
                            ud1_v,
                            self.shunt_probe_stage1_id_a,
                            ud2_v,
                            avg_id2,
                        ) {
                            Ok(r_meas) => {
                                self.shunt_probe_fault_code = 0;
                                self.measured_loop_r_ohm = r_meas;
                                self.shunt_probe = ShuntProbeStatus::Passed;
                                return None;
                            }
                            Err(ShuntCheckFault::PhaseOpenCircuit) => {
                                self.shunt_probe_fault_code = 1;
                                self.shunt_probe = ShuntProbeStatus::Faulted(ERR_BIT_PHASE_OPEN);
                                self.force_bridge_off_and_neutral_pwm(io);
                                return Some(Err(ERR_BIT_PHASE_OPEN));
                            }
                            Err(ShuntCheckFault::CurrentPolarityOrCommutationInverted) => {
                                self.shunt_probe_fault_code = 2;
                                self.shunt_probe =
                                    ShuntProbeStatus::Faulted(ERR_BIT_SHUNT_MISMATCH);
                                self.force_bridge_off_and_neutral_pwm(io);
                                return Some(Err(ERR_BIT_SHUNT_MISMATCH));
                            }
                            Err(ShuntCheckFault::ResistanceTooLowOrShuntMismatch) => {
                                self.shunt_probe_fault_code = 3;
                                self.shunt_probe =
                                    ShuntProbeStatus::Faulted(ERR_BIT_SHUNT_MISMATCH);
                                self.force_bridge_off_and_neutral_pwm(io);
                                return Some(Err(ERR_BIT_SHUNT_MISMATCH));
                            }
                            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch) => {
                                self.shunt_probe_fault_code = 4;
                                self.shunt_probe =
                                    ShuntProbeStatus::Faulted(ERR_BIT_SHUNT_MISMATCH);
                                self.force_bridge_off_and_neutral_pwm(io);
                                return Some(Err(ERR_BIT_SHUNT_MISMATCH));
                            }
                        }
                    }
                }

                self.shunt_probe = ShuntProbeStatus::Running { tick: next_tick };
                let ud_cmd_v = if next_tick < SHUNT_PROBE_STAGE_TICKS {
                    ud1_v
                } else {
                    ud2_v
                };
                let (va, vb_rot) = inv_park_2phase(ud_cmd_v, 0.0, sin_e, cos_e);
                let vb_phys = if phase_order_invert { -vb_rot } else { vb_rot };
                // Angle-locked `Vbus`-proportional deadtime pre-comp (`0.014 * Vbus ~= 0.345 V`
                // @ `24.6 V`, matching stock `0.015 * Vbus` = `525 ns` deadtime): gating active
                // legs strictly off `(cos_e, sin_e)` rather than per-stage `|v|` guarantees both
                // `ud1` and `ud2` share the exact same leg compensation mask across all `0..360 deg`!
                let v_pre = clamp_f32(0.014 * self.cached_vbus_v, 0.25, 0.40);
                let comp_leg = |v: f32, axis_proj: f32| -> f32 {
                    if abs_f32(axis_proj) > 0.15 {
                        if v >= 0.0 {
                            v + v_pre
                        } else {
                            v - v_pre
                        }
                    } else {
                        v
                    }
                };
                let ccr = modulate_4pwm_duties(
                    comp_leg(va, cos_e),
                    comp_leg(vb_phys, sin_e),
                    self.cached_vbus_v,
                    TIM1_PWM_ARR,
                );
                self.write_pwm_and_bridge_en(io, ccr, true);
                Some(Ok(ccr))
            }
        }
    }

    /// Abort an interrupted `Running` startup shunt probe back to `Pending` without discarding a
    /// `Passed` or `Faulted` latch (e.g. if `PB5` disables or `Vbus` leaves window mid-probe).
    #[inline]
    pub fn reset_running_shunt_probe(&mut self) {
        if matches!(self.shunt_probe, ShuntProbeStatus::Running { .. }) {
            self.shunt_probe = ShuntProbeStatus::Pending;
            self.shunt_probe_id_accum = 0.0;
            self.shunt_probe_ia_accum = 0.0;
            self.shunt_probe_ib_accum = 0.0;
            self.shunt_probe_stage1_id_a = 0.0;
        }
    }

    /// Drain newly received bytes from the `256`-byte hardware circular `DMA1_Channel3` (`USART3_RX`)
    /// ring without EVER disabling or reloading `DMA1_Channel3`.
    ///
    /// Returns `(bytes_drained, uart_err_flags)` where `uart_err_flags` is `STATR & USART_STATR_ERR_MASK`
    /// (`PE | FE | NE | ORE`). Clears `ORE` or sticky `FE`/`NE`/`PE` (when `RXNE == 0`) via
    /// `io.usart3_clear_error_flags()`, so the CPU never steals an active `RXNE` byte out from under
    /// `DMA1_CH3`.
    pub fn drain_rs485_circular_rx<IO: ChipIo, F: FnMut(u8)>(
        &mut self,
        io: &mut IO,
        mut on_byte: F,
    ) -> (usize, u32) {
        let statr = io.read_u32(USART3_BASE + USART_STATR_OFF);
        let err_flags = statr & USART_STATR_ERR_MASK;
        if err_flags != 0 {
            io.usart3_clear_error_flags();
        }
        let cntr = io.read_u32(DMA1_CH3_BASE + DMA_CNTR_OFF);
        let write_idx = (256u32.wrapping_sub(cntr) & 0xFF) as u8;
        let mut drained = 0usize;
        while self.rx_dma_read_idx != write_idx && drained < 256 {
            let b = io.read_rx_dma_byte(self.rx_dma_read_idx);
            self.rx_dma_read_idx = self.rx_dma_read_idx.wrapping_add(1);
            on_byte(b);
            drained += 1;
        }
        (drained, err_flags)
    }

    /// Transmit a `0xF7` reply frame over `USART3` (`PB10`):
    /// - Keeps `PA0` strictly `LOW` (`MT6826S` MTP pin on `C30` auto-direction RS485 PCBs),
    /// - Disables `USART3_CTLR1.RE` while shifting bytes out so half-duplex transceiver self-echo
    ///   can never enter `DMA1_Channel3` and cause a self-reply storm,
    /// - Waits for `TC == 1` and increments `self.tx_frames_ok` on confirmed wire completion.
    pub fn transmit_rs485_frame<IO: ChipIo>(&mut self, io: &mut IO, wire: &[u8]) -> bool {
        if wire.is_empty() {
            return false;
        }
        let hclk_mhz = hclk_mhz_from_cfgr0(io.read_u32(RCC_BASE + RCC_CFGR0_OFF));
        io.delay_cycles(60 * hclk_mhz); // 60 us RX->TX turnaround for nozzle_mcu software DE
        io.write_u32(GPIOA_BASE + GPIO_BCR_OFF, 1 << 0); // Ensure PA0 stays strictly LOW
        let saved_ctlr1 = io.read_u32(USART3_BASE + USART_CTLR1_OFF);
        io.write_u32(USART3_BASE + USART_CTLR1_OFF, saved_ctlr1 & !USART_CTLR1_RE);
        // Clear any prior TC bit before shifting bytes out
        let _ = io.read_u32(USART3_BASE + USART_STATR_OFF);
        let mut ok = true;
        for &b in wire {
            if !io.usart3_tx_byte(b) {
                ok = false;
                break;
            }
        }
        if ok && !io.usart3_wait_tc() {
            ok = false;
        }
        io.delay_cycles(25 * hclk_mhz); // 25 us bus release guard
        io.usart3_clear_error_flags();
        let post_statr = io.read_u32(USART3_BASE + USART_STATR_OFF);
        if (post_statr & (USART_STATR_RXNE | USART_STATR_ORE)) != 0 {
            let _ = io.read_u32(USART3_BASE + USART_DATAR_OFF);
        }
        io.write_u32(USART3_BASE + USART_CTLR1_OFF, saved_ctlr1 | USART_CTLR1_RE);
        if ok {
            self.tx_frames_ok = self.tx_frames_ok.wrapping_add(1);
        }
        ok
    }

    /// Latch multi-drop RS485 address `0x81 + DIR + 2 * STEP` during `0x0E 0x01` wake,
    /// temporarily switching `PB3` to `IPU` (`0x107b0..0x1080a` in stock `mot2_002_081`).
    pub fn latch_wake_rs485_addr<IO: ChipIo>(&self, io: &mut IO, pb3_was_high: bool) -> u8 {
        let saved_cfglr = io.read_u32(GPIOB_BASE + GPIO_CFGLR_OFF);
        io.write_u32(GPIOB_BASE + GPIO_BSHR_OFF, 1 << 3); // IPU pull-up latch
        let ipu_pb3 = (saved_cfglr & !(0xF << 12)) | (GPIO_MODE_IPU << 12);
        io.write_u32(GPIOB_BASE + GPIO_CFGLR_OFF, ipu_pb3);

        let indr = io.read_u32(GPIOB_BASE + GPIO_INDR_OFF);
        let dir_bit = ((indr >> 8) & 1) as u8; // PB8 = DIR
        let step_bit = ((indr >> 4) & 1) as u8; // PB4 = STEP
        let addr = 0x81u8 + dir_bit + 2 * step_bit;

        self.set_pb3_stall_pin(io, pb3_was_high);
        io.write_u32(GPIOB_BASE + GPIO_CFGLR_OFF, saved_cfglr);
        addr
    }

    /// Arm `~2.0 s` hardware `IWDG` (`40 kHz / 32 = 1.25 kHz`, `RLDR = 2500`).
    pub fn arm_boot_watchdog_2s<IO: ChipIo>(&self, io: &mut IO) {
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_ENABLE);
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_UNLOCK);
        io.write_u32(IWDG_BASE + IWDG_PSCR_OFF, IWDG_PSCR_DIV32);
        io.write_u32(IWDG_BASE + IWDG_RLDR_OFF, IWDG_RLDR_BOOT_GUARD_2S);
        let mut guard = 60_000u32;
        while (io.read_u32(IWDG_BASE + IWDG_STATR_OFF) & IWDG_STATR_PVU_RVU) != 0 && guard > 0 {
            guard -= 1;
        }
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_RELOAD);
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_ENABLE);
    }

    /// Pet hardware `IWDG` while `dfu_reset_pending` is false.
    #[inline]
    pub fn pet_watchdog<IO: ChipIo>(&self, io: &mut IO) {
        if !self.dfu_reset_pending {
            io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_RELOAD);
        }
    }

    /// Promote `0x2000_1EC0` from `0x8567` (`ENTER_DFU`) to `0x5B25` (`NORMAL_APP`) once both
    /// `28.571 kHz` ISR ticks and valid RS485 host comms have been confirmed post-boot.
    #[inline]
    pub fn confirm_normal_app_boot<IO: ChipIo>(&self, io: &mut IO) {
        if !self.dfu_reset_pending {
            io.write_u16(BOOTLOADER_MAGIC_SRAM_ADDR, BOOTLOADER_MAGIC_NORMAL_APP);
        }
    }

    /// Trigger safe re-entry into the `12 KiB` factory RS485 bootloader (`0x0800_0000`):
    /// 1. Disables `TIM1` `UIE`/`MOE`, cuts `PB9 = LOW`, and sets neutral `TIM1` PWM duties,
    /// 2. Writes `0x8567` to `0x2000_1EC0` (`boot_key` SRAM magic checked by factory bootloader),
    /// 3. Unlocks `IWDG`, sets `/4` prescaler + `RLDR = 2`, **waits for `IWDG_STATR` `PVU|RVU == 0`**
    ///    across the `40 kHz` LSI synchronizer (`~100 us`), and reloads `0xAAAA` so silicon resets
    ///    in `< 0.5 ms` (rather than reloading the old `2.0 s` boot counter!).
    pub fn enter_factory_rs485_bootloader<IO: ChipIo>(&mut self, io: &mut IO) {
        self.dfu_reset_pending = true;
        io.write_u32(TIM1_BASE + TIM_DMAINTENR_OFF, 0);
        io.write_u32(TIM1_BASE + TIM_BDTR_OFF, 0);
        self.force_bridge_off_and_neutral_pwm(io);
        #[cfg(target_arch = "riscv32")]
        for _ in 0..8_000u32 {
            core::hint::spin_loop(); // Allow RS485 transceiver auto-DE stop-bit release
        }
        io.write_u16(BOOTLOADER_MAGIC_SRAM_ADDR, BOOTLOADER_MAGIC_ENTER_DFU);
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_ENABLE);
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_UNLOCK);
        io.write_u32(IWDG_BASE + IWDG_PSCR_OFF, 0); // /4 prescaler (~10 kHz)
        io.write_u32(IWDG_BASE + IWDG_RLDR_OFF, 2); // ~0.3 ms reset
        let mut guard = 60_000u32;
        while (io.read_u32(IWDG_BASE + IWDG_STATR_OFF) & IWDG_STATR_PVU_RVU) != 0 && guard > 0 {
            guard -= 1;
        }
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_RELOAD);
        io.write_u32(IWDG_BASE + IWDG_CTLR_OFF, IWDG_KEY_ENABLE);
        #[cfg(target_arch = "riscv32")]
        loop {
            core::hint::spin_loop();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pac::SimCh32v303Io;
    use k2foc_core::BoardVariant;

    #[test]
    fn hal_dir_irq_tim3_wrap_open_phase_and_adc_temp_edges() {
        let mut io = SimCh32v303Io::new();
        let spec = BoardSpec::for_variant(BoardVariant::Nema17Axis023);
        let mut hal = Ch32FocHal::default();
        hal.init_hardware(&mut io, -1.0);

        // 1. `EXTI8` `PB8` `DIR` high vs low flips `TIM3` `DIR` bit:
        //    stock `PB8 == HIGH` counts UP (`DIR_DOWN = 0`) when `motion_dir > 0`,
        //    so with `motion_dir_sign = -1.0`, `PB8 == LOW` counts UP (`DIR_DOWN = 0`) and `PB8 == HIGH` counts DOWN!
        io.set_step_dir_pins(false, false);
        hal.on_exti8_dir_irq(&mut io);
        assert_eq!(io.tim3_ctlr1 & TIM_CTLR1_DIR_DOWN, 0);
        io.set_step_dir_pins(false, true);
        hal.on_exti8_dir_irq(&mut io);
        assert_ne!(io.tim3_ctlr1 & TIM_CTLR1_DIR_DOWN, 0);

        // 2. `TIM3` 16-bit counter wraparound forward (`65530 -> 4` = `+10`) and backward (`4 -> 65532` = `-8`)
        io.tim3_cnt = 65530;
        hal.last_tim3_cnt_u16 = 65530;
        io.tim3_cnt = 4;
        io.stk_cycles = 12_345;
        let (tot1, stk1) = hal.sample_tim3_steps_and_stk(&io);
        assert_eq!(tot1, 10);
        assert_eq!(stk1, Some(12_345));
        io.tim3_cnt = 65532;
        let (tot2, _) = hal.sample_tim3_steps_and_stk(&io);
        assert_eq!(tot2, 2);

        // 3. Startup open-phase check (`0 A` phase current when `ud_probe` applied -> `ERR_BIT_PHASE_OPEN`)
        //    plus `encoder_timeout` -> `ERR_BIT_ENCODER_READ`
        io.set_pb5_enable_active_low(true);
        let mut last_res = None;
        for _ in 0..SHUNT_PROBE_TOTAL_TICKS {
            last_res = hal.step_startup_shunt_probe(&mut io, &spec, 0.0, true, None, 0.0, 0.0);
        }
        assert_eq!(last_res, Some(Err(ERR_BIT_PHASE_OPEN)));
        // Calling again while faulted keeps returning the latched fault
        assert_eq!(
            hal.step_startup_shunt_probe(&mut io, &spec, 0.0, false, None, 0.0, 0.0),
            Some(Err(ERR_BIT_PHASE_OPEN))
        );

        let mut hal_enc_fail = Ch32FocHal::new();
        io.encoder_timeout = true;
        assert_eq!(
            hal_enc_fail.step_startup_shunt_probe(&mut io, &spec, 0.0, false, None, 0.0, 0.0),
            Some(Err(ERR_BIT_ENCODER_READ))
        );

        // 4. Empty TX frame returns false and `convert_die_temp_c` handles unprogrammed `0xFFFF` `TS_CAL`
        assert!(!hal.transmit_rs485_frame(&mut io, &[]));
        let t_fallback = Ch32FocHal::convert_die_temp_c(1750, 0xFFFF_FFFF);
        assert!((-40.0..=150.0).contains(&t_fallback));

        // 5. Heartbeat PC13 LED normal (`0x3FFF`) & faulted (`0x0FFF`) ON/OFF toggles, `022` `0.06 V`
        //    shunt mismatch probe, `ORE` clear, TX/TC failures, broken ADC zero offset, and DFU guards!
        let mut io2 = SimCh32v303Io::new();
        let mut hal2 = Ch32FocHal::new();
        hal2.init_hardware(&mut io2, 1.0);
        assert!(hal2.adc_offset_cal_ok);
        assert_eq!(io2.adc1_isqr, ADC_ISQR_JL_1_IA);
        assert_eq!(io2.adc2_isqr, ADC_ISQR_JL_1_IB);
        // Verify single-rank `(Temp, Vbus)` refresh across 64+ ISR ticks via `tick_aux_28k57` +
        // `finish_pending_slow_adc_if_any`, restoring fast `(Ia, Ib)` muxing afterwards.
        io2.adc1_idatar2 = 1600; // hotter die temp (~45 C)
        io2.adc2_idatar2 = 2650; // ~23.98 V Vbus
        let init_vbus = hal2.cached_vbus_v;
        let init_temp = hal2.cached_mcu_temp_c;
        for _ in 0..65 {
            hal2.finish_pending_slow_adc_if_any(&mut io2);
            hal2.tick_aux_28k57(&mut io2, false, true);
        }
        assert!(
            (hal2.cached_vbus_v - init_vbus).abs() > 0.3,
            "Vbus should refresh via single-rank slow scan: {init_vbus} -> {}",
            hal2.cached_vbus_v
        );
        assert!(
            (hal2.cached_mcu_temp_c - init_temp).abs() > 3.0,
            "Temp should refresh via single-rank slow scan: {init_temp} -> {}",
            hal2.cached_mcu_temp_c
        );
        assert_eq!(io2.adc1_isqr, ADC_ISQR_JL_1_IA);
        assert_eq!(io2.adc2_isqr, ADC_ISQR_JL_1_IB);
        for _ in 0..33_000 {
            hal2.tick_aux_28k57(&mut io2, false, true);
        }
        for _ in 0..9_000 {
            hal2.tick_aux_28k57(&mut io2, true, true);
        }

        // `022` `0.80 -> 1.50 V` differential probe with wrong `50 mOhm` current
        // (`R_diff = 0.70 / (2.65 - 1.05) = 0.4375 Ω < 1.30 Ω` -> `ERR_BIT_SHUNT_MISMATCH`)
        let spec_022 = BoardSpec::EXTRUDER_PANCAKE_022;
        let mut mismatch_res = None;
        for t in 0..SHUNT_PROBE_TOTAL_TICKS {
            let ia_sample = if t < SHUNT_PROBE_STAGE_TICKS {
                1.05
            } else {
                2.65
            };
            mismatch_res =
                hal2.step_startup_shunt_probe(&mut io2, &spec_022, 0.0, false, Some(0), ia_sample, 0.0);
        }
        assert_eq!(mismatch_res, Some(Err(ERR_BIT_SHUNT_MISMATCH)));
        assert_eq!(hal2.shunt_probe_fault_code, 3);
        assert!(hal2.shunt_probe_avg_id1_ma > 1000);
        assert!(hal2.shunt_probe_avg_id_ma > 2600);

        // `USART3_STATR_ORE` clear path + TX byte / TC failure branches
        io2.usart3_statr |= USART_STATR_ORE | USART_STATR_RXNE;
        io2.push_rs485_rx_bytes(&[0xF7]);
        let (drained, err_flags) = hal2.drain_rs485_circular_rx(&mut io2, |_| {});
        assert_eq!(drained, 1);
        assert_ne!(err_flags & USART_STATR_ORE, 0);
        io2.usart3_tx_fail = true;
        assert!(!hal2.transmit_rs485_frame(&mut io2, &[0xF7, 0x81]));
        io2.usart3_tx_fail = false;
        io2.usart3_tc_fail = true;
        assert!(!hal2.transmit_rs485_frame(&mut io2, &[0xF7, 0x81]));
        io2.usart3_tc_fail = false;

        // `JEOC` timeout, direct `read_phase_currents_ab`, & broken zero-current op-amp rail
        let _ = hal2.read_phase_currents_ab(&io2, &spec_022);
        io2.adc_jeoc_timeout = true;
        assert!(hal2.wait_and_read_phase_currents_ab(&mut io2, &spec_022).is_none());
        let mut bad_adc_io = SimCh32v303Io::new();
        bad_adc_io.adc1_idatar1 = 10; // Stuck near 0 V!
        let mut bad_adc_hal = Ch32FocHal::new();
        bad_adc_hal.init_hardware(&mut bad_adc_io, 1.0);
        assert!(!bad_adc_hal.adc_offset_cal_ok);

        // `dfu_reset_pending` blocks both `pet_watchdog` and `confirm_normal_app_boot`
        hal2.enter_factory_rs485_bootloader(&mut io2);
        let reloads_before = io2.iwdg_reload_count;
        hal2.pet_watchdog(&mut io2);
        hal2.confirm_normal_app_boot(&mut io2);
        assert_eq!(io2.iwdg_reload_count, reloads_before);
        assert_eq!(io2.bootloader_magic_sram, BOOTLOADER_MAGIC_ENTER_DFU);
    }

    #[test]
    fn hal_clock_adc_iwdg_timeouts_fail_safe_uvlo_and_probe_reset() {
        // Wrapper forcing `RCC` ready/switch timeouts, `ADC` calibration/EOC timeouts, and `IWDG` busy timeout
        struct TimeoutIo {
            inner: SimCh32v303Io,
            rcc_ctlr_val: u32,
            rcc_cfgr0_val: u32,
        }
        impl ChipIo for TimeoutIo {
            fn read_u32(&self, addr: u32) -> u32 {
                match addr {
                    a if a == RCC_BASE + RCC_CTLR_OFF => self.rcc_ctlr_val,
                    a if a == RCC_BASE + RCC_CFGR0_OFF => self.rcc_cfgr0_val,
                    a if a == ADC1_BASE + ADC_STATR_OFF || a == ADC2_BASE + ADC_STATR_OFF => 0,
                    a if a == ADC1_BASE + ADC_CTLR2_OFF || a == ADC2_BASE + ADC_CTLR2_OFF => {
                        ADC_CTLR2_RSTCAL | ADC_CTLR2_CAL
                    }
                    a if a == IWDG_BASE + IWDG_STATR_OFF => IWDG_STATR_PVU_RVU,
                    _ => self.inner.read_u32(addr),
                }
            }
            fn write_u32(&mut self, addr: u32, val: u32) {
                self.inner.write_u32(addr, val);
            }
            fn read_u16(&self, addr: u32) -> u16 {
                self.inner.read_u16(addr)
            }
            fn write_u16(&mut self, addr: u32, val: u16) {
                self.inner.write_u16(addr, val);
            }
            fn read_u8(&self, addr: u32) -> u8 {
                self.inner.read_u8(addr)
            }
            fn write_u8(&mut self, addr: u32, val: u8) {
                self.inner.write_u8(addr, val);
            }
            fn read_rx_dma_byte(&self, idx: u8) -> u8 {
                self.inner.read_rx_dma_byte(idx)
            }
            fn bind_rx_dma_ring(&mut self) {
                self.inner.bind_rx_dma_ring();
            }
            fn spi1_transfer4(&mut self, tx: [u8; 4]) -> Option<[u8; 4]> {
                self.inner.spi1_transfer4(tx)
            }
            fn usart3_tx_byte(&mut self, byte: u8) -> bool {
                self.inner.usart3_tx_byte(byte)
            }
            fn usart3_wait_tc(&self) -> bool {
                self.inner.usart3_wait_tc()
            }
            fn delay_cycles(&mut self, cycles: u32) {
                self.inner.delay_cycles(cycles);
            }
            fn usart3_clear_error_flags(&mut self) {
                self.inner.usart3_clear_error_flags();
            }
        }

        let mut tio = TimeoutIo {
            inner: SimCh32v303Io::new(),
            rcc_ctlr_val: RCC_CTLR_PLLRDY, // Stuck: HSIRDY=0, PLLRDY=1, HSERDY=0!
            rcc_cfgr0_val: 0x04,           // SWS=01 (never HSI and never PLL!)
        };
        tio.inner.encoder_timeout = true;
        let mut th = Ch32FocHal::new();
        th.init_hardware(&mut tio, 1.0);
        // Fail-safe UVLO: when initial regular `ADC2` `EOC` never sets, `cached_vbus_v` stays `0.0`!
        assert_eq!(th.cached_vbus_v, 0.0);
        assert!(!th.adc_offset_cal_ok);

        // `reset_running_shunt_probe` resets `Running` back to `Pending` without disturbing `Passed`
        let spec = BoardSpec::NEMA17_AXIS_023;
        let _ = th.step_startup_shunt_probe(&mut tio.inner, &spec, 0.0, false, Some(0), 0.1, 0.0);
        assert!(matches!(th.shunt_probe, ShuntProbeStatus::Running { .. }));
        th.reset_running_shunt_probe();
        assert_eq!(th.shunt_probe, ShuntProbeStatus::Pending);
        th.shunt_probe = ShuntProbeStatus::Passed;
        th.reset_running_shunt_probe();
        assert_eq!(th.shunt_probe, ShuntProbeStatus::Passed);

        let _ = tio.read_u16(BOOTLOADER_MAGIC_SRAM_ADDR);
        let _ = tio.read_u8(FACTORY_IDENTITY_FLASH_ADDR);
        let _ = tio.read_rx_dma_byte(0);
        let _ = tio.spi1_transfer4([0x30, 0x03, 0, 0]);
        let _ = tio.usart3_tx_byte(0xF7);
        let _ = tio.usart3_wait_tc();

        th.enter_factory_rs485_bootloader(&mut tio);
        assert!(th.dfu_reset_pending);

        // Cover `enter_clock_scaled_6mhz` & `restore_clocks_144mhz_from_6mhz` fail-safe guards!
        let mut guard_io = SimCh32v303Io::new();
        let mut guard_hal = Ch32FocHal::new();
        guard_hal.init_hardware(&mut guard_io, 1.0);
        // Verify HSION=0, IOPDEN=0, AFIOEN=0, and VTF channels 0 & 1 configured post-init
        assert_eq!(guard_io.rcc_ctlr & RCC_CTLR_HSION, 0);
        assert_eq!(guard_io.rcc_apb2pcenr & (RCC_APB2_IOPDEN | RCC_APB2_AFIOEN), 0);
        assert_eq!(
            guard_io.pfic_vtfidr,
            (IRQN_EXTI9_5 as u32) | ((IRQN_TIM1_UP as u32) << 8)
        );
        assert_ne!(guard_io.pfic_vtfaddr[0] & PFIC_VTFADDRR_EN, 0);
        assert_ne!(guard_io.pfic_vtfaddr[1] & PFIC_VTFADDRR_EN, 0);
        guard_hal.restore_clocks_144mhz_from_6mhz(&mut guard_io); // Early return when not scaled
        assert!(!guard_hal.enter_clock_scaled_6mhz(&mut guard_io)); // Not in standby yet
        guard_hal.enter_standby_sleep(&mut guard_io, false);
        assert!(guard_hal.pc13_led_parked);
        assert_eq!(guard_io.rcc_apb2pcenr & RCC_APB2_IOPCEN, 0);
        assert_eq!((guard_io.gpioc_cfghr >> 20) & 0xF, GPIO_MODE_AIN);
        guard_io.rcc_ctlr &= !RCC_CTLR_HSEON; // HSE crystal not ready -> refuse downclock!
        assert!(!guard_hal.enter_clock_scaled_6mhz(&mut guard_io));
        assert!(!guard_hal.clock_scaled_6mhz);

        // Exercise faulted standby LED unpark & 4 Hz blink toggles (both BSHR & BCR paths)
        let mut led_toggles = 0u32;
        let mut prev_led = (guard_io.gpioc_outdr & (1 << 13)) != 0;
        for _ in 0..300 {
            guard_hal.service_standby_slow_telemetry(&mut guard_io, true);
            let now_led = (guard_io.gpioc_outdr & (1 << 13)) != 0;
            if now_led != prev_led {
                led_toggles += 1;
                prev_led = now_led;
            }
        }
        assert!(!guard_hal.pc13_led_parked);
        assert!(led_toggles >= 2);
        assert!(!guard_io.gated_periph_access_violation);

        // SWS stuck on PLL -> fail-safe abort back to PLL
        let mut stuck_hal = Ch32FocHal::new();
        stuck_hal.init_hardware(&mut tio.inner, 1.0);
        stuck_hal.enter_standby_sleep(&mut tio.inner, false);
        tio.rcc_ctlr_val = RCC_CTLR_HSEON | RCC_CTLR_HSERDY | RCC_CTLR_PLLON | RCC_CTLR_PLLRDY;
        tio.rcc_cfgr0_val = CFGR0_144MHZ_BASE | RCC_CFGR0_SWS_PLL;
        assert!(!stuck_hal.enter_clock_scaled_6mhz(&mut tio));
        assert!(!stuck_hal.clock_scaled_6mhz);
        assert_eq!(tio.inner.rcc_cfgr0 & RCC_CFGR0_SW_MASK, RCC_CFGR0_SW_PLL);

        // SWS switches to HSE while PLLRDY stays stuck 1 -> bounded PLLRDY==0 timeout loop
        tio.rcc_cfgr0_val = CFGR0_6MHZ_HSE | RCC_CFGR0_SWS_HSE;
        assert!(stuck_hal.enter_clock_scaled_6mhz(&mut tio));
        assert!(stuck_hal.clock_scaled_6mhz);

        // Restore with PLLRDY stuck 0 & SWS stuck HSE -> bounded timeout loops
        tio.rcc_ctlr_val = RCC_CTLR_HSEON | RCC_CTLR_HSERDY;
        stuck_hal.restore_clocks_144mhz_from_6mhz(&mut tio);
        assert!(!stuck_hal.clock_scaled_6mhz);
    }

    #[test]
    fn hal_shunt_probe_multi_angle_deadtime_accuracy_and_fault_codes_2_4_plus_adc_diags() {
        use core::f32::consts::TAU;
        use k2foc_core::{
            duties_4pwm_to_phase_voltages_with_deadtime, STEPPER_POLE_PAIRS,
        };

        // 1. Multi-angle (`0..90 deg`) differential shunt probe accuracy on a real `3.40 Ohm`
        //    `023` motor with stock `525 ns` (`38`-count, `0.37 V`) H-bridge deadtime:
        //    angle-locked Vbus pre-comp must hold `r_meas` within `+-3%` across every angle!
        let spec_023 = BoardSpec::NEMA17_AXIS_023;
        let true_r_ohm = 3.40_f32;
        let vbus_v = 24.68_f32;
        let deadtime_525ns_counts = 38u16; // 38 / 2520 * 24.68 V = 0.372 V per active leg
        let mut r_min = f32::MAX;
        let mut r_max = 0.0_f32;
        for &deg in &[0.0_f32, 5.0, 13.0, 30.0, 45.0, 60.0, 85.0, 90.0] {
            let mut io = SimCh32v303Io::new();
            let mut hal = Ch32FocHal::new();
            hal.init_hardware(&mut io, 1.0);
            hal.cached_vbus_v = vbus_v;
            let elec_rad = deg * (TAU / 360.0);
            let mech_rad = elec_rad / (STEPPER_POLE_PAIRS as f32);
            let enc = BoardSpec::mech_rad_to_encoder_15b(mech_rad);
            let mut ccr = NEUTRAL_DUTIES_4PWM;
            let mut passed = false;
            for _ in 0..=SHUNT_PROBE_TOTAL_TICKS {
                let (va_term, vb_term) = duties_4pwm_to_phase_voltages_with_deadtime(
                    ccr,
                    vbus_v,
                    TIM1_PWM_ARR,
                    deadtime_525ns_counts,
                );
                let ia = va_term / true_r_ohm;
                let ib = vb_term / true_r_ohm;
                let res =
                    hal.step_startup_shunt_probe(&mut io, &spec_023, 0.0, false, Some(enc), ia, ib);
                if let Some(Ok(next_ccr)) = res {
                    ccr = next_ccr;
                } else {
                    assert!(res.is_none(), "unexpected probe fault at {deg} deg: {res:?}");
                    passed = true;
                    break;
                }
            }
            assert!(passed, "probe did not finish at {deg} deg");
            let r_err_pct = ((hal.measured_loop_r_ohm - true_r_ohm) / true_r_ohm).abs() * 100.0;
            assert!(
                r_err_pct < 3.0,
                "angle {deg} deg r_meas={:.4} Ohm vs true {true_r_ohm:.2} Ohm ({r_err_pct:.2}%)",
                hal.measured_loop_r_ohm
            );
            r_min = r_min.min(hal.measured_loop_r_ohm);
            r_max = r_max.max(hal.measured_loop_r_ohm);
        }
        assert!(
            (r_max - r_min) / true_r_ohm < 0.04,
            "angle spread too wide: {r_min:.4}..{r_max:.4} Ohm"
        );

        // 2. Cover shunt probe fault codes 2 (inverted polarity) & 4 (resistance too high)
        let mut io = SimCh32v303Io::new();
        let mut hal_inv = Ch32FocHal::new();
        hal_inv.init_hardware(&mut io, 1.0);
        let mut res_inv = None;
        for t in 0..SHUNT_PROBE_TOTAL_TICKS {
            let ia = if t < SHUNT_PROBE_STAGE_TICKS { -0.25 } else { -0.55 };
            res_inv = hal_inv.step_startup_shunt_probe(&mut io, &spec_023, 0.0, false, Some(0), ia, 0.0);
        }
        assert_eq!(res_inv, Some(Err(ERR_BIT_SHUNT_MISMATCH)));
        assert_eq!(hal_inv.shunt_probe_fault_code, 2);

        let mut hal_hi = Ch32FocHal::new();
        hal_hi.init_hardware(&mut io, 1.0);
        let mut res_hi = None;
        for t in 0..SHUNT_PROBE_TOTAL_TICKS {
            let ia = if t < SHUNT_PROBE_STAGE_TICKS { 0.05 } else { 0.12 }; // 0.55 / 0.07 = 7.86 Ohm > 4.50
            res_hi = hal_hi.step_startup_shunt_probe(&mut io, &spec_023, 0.0, false, Some(0), ia, 0.0);
        }
        assert_eq!(res_hi, Some(Err(ERR_BIT_SHUNT_MISMATCH)));
        assert_eq!(hal_hi.shunt_probe_fault_code, 4);

        // 3. Cover ADC calibration span > 192 (adc_fault_diag bit 3), outliers_b, and PLLRDY wait loop
        use core::cell::Cell;
        struct RippleAndPllIo {
            inner: SimCh32v303Io,
            pll_polls: Cell<u32>,
            adc_reads: Cell<u32>,
        }
        impl ChipIo for RippleAndPllIo {
            fn read_u32(&self, addr: u32) -> u32 {
                if addr == RCC_BASE + RCC_CTLR_OFF {
                    let n = self.pll_polls.get();
                    self.pll_polls.set(n + 1);
                    let mut v = self.inner.read_u32(addr);
                    if n == 7 {
                        v &= !RCC_CTLR_PLLRDY; // Force one loop iteration waiting for PLLRDY
                    }
                    return v;
                }
                if addr == ADC2_BASE + ADC_IDATAR1_OFF {
                    let k = self.adc_reads.get();
                    self.adc_reads.set(k + 1);
                    // Alternate 1900 / 2196 -> average 2048 (avg_ok=true), span 296 (> 192 -> bit 3!)
                    return if (k & 1) == 0 { 1900 } else { 2196 };
                }
                self.inner.read_u32(addr)
            }
            fn write_u32(&mut self, addr: u32, val: u32) { self.inner.write_u32(addr, val); }
            fn read_u16(&self, addr: u32) -> u16 { self.inner.read_u16(addr) }
            fn write_u16(&mut self, addr: u32, val: u16) { self.inner.write_u16(addr, val); }
            fn read_u8(&self, addr: u32) -> u8 { self.inner.read_u8(addr) }
            fn write_u8(&mut self, addr: u32, val: u8) { self.inner.write_u8(addr, val); }
            fn read_rx_dma_byte(&self, idx: u8) -> u8 { self.inner.read_rx_dma_byte(idx) }
            fn bind_rx_dma_ring(&mut self) { self.inner.bind_rx_dma_ring(); }
            fn spi1_transfer4(&mut self, tx: [u8; 4]) -> Option<[u8; 4]> { self.inner.spi1_transfer4(tx) }
            fn usart3_tx_byte(&mut self, byte: u8) -> bool { self.inner.usart3_tx_byte(byte) }
            fn usart3_wait_tc(&self) -> bool { self.inner.usart3_wait_tc() }
            fn delay_cycles(&mut self, cycles: u32) { self.inner.delay_cycles(cycles); }
            fn usart3_clear_error_flags(&mut self) { self.inner.usart3_clear_error_flags(); }
        }
        let mut rio = RippleAndPllIo {
            inner: SimCh32v303Io::new(),
            pll_polls: Cell::new(0),
            adc_reads: Cell::new(0),
        };
        let mut rhal = Ch32FocHal::new();
        rhal.init_hardware(&mut rio, 1.0);
        assert!(!rhal.adc_offset_cal_ok);
        assert_ne!(rhal.adc_fault_diag & (1 << 3), 0);
        assert!(rhal.adc_cal_span_b > 192);
        assert!((rhal.adc_cal_outlier_cnt & 0xFF) > 0);
        // Also cover wait_and_read_phase_currents_ab timeout bits 4 & 5 directly
        rio.inner.adc_jeoc_timeout = true;
        rio.inner.adc1_statr = 0;
        rio.inner.adc2_statr = 0;
        assert!(rhal.wait_and_read_phase_currents_ab(&mut rio, &spec_023).is_none());
        assert_ne!(rhal.adc_fault_diag & (1 << 4), 0);
        assert_ne!(rhal.adc_fault_diag & (1 << 5), 0);
        let _ = rio.read_u16(BOOTLOADER_MAGIC_SRAM_ADDR);
        let _ = rio.read_u8(FACTORY_IDENTITY_FLASH_ADDR);
        let _ = rio.read_rx_dma_byte(0);
        let _ = rio.usart3_tx_byte(0xF7);
        let _ = rio.usart3_wait_tc();
    }
}
