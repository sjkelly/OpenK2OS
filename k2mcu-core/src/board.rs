//! Board profiles, pin constants, and boot-time safety defaults for K2 / K2 Plus GD32F303 MCUs.

/// Master `DWT->CYCCNT` / `SYSCLK` frequency (`8 MHz HXTAL / 2 * 30 = 120.000 MHz`).
pub const CLOCK_FREQ_HZ: u32 = 120_000_000;
/// `12-bit` `ADC1` full-scale reading.
pub const ADC_MAX: u16 = 4095;
/// Klipper serial host receive window (`384 B`, backed by `512 B` `DMA0_CH5` RX ring & `448 B` parser buffer).
pub const RECEIVE_WINDOW: usize = 384;
/// Tier 0 host `USART2` baud rate (`BRR = 0x0030` = `60 MHz / 48` = exact `0.000%` error on GD32F303 & T113-i `DL=5`).
pub const HOST_SERIAL_BAUD: u32 = 1_250_000;
/// Tier 1 host `USART2` baud rate (`BRR = 0x0060` = `60 MHz / 96` = exact `0.000%` error on GD32F303 & T113-i `DL=10`).
pub const HOST_SERIAL_BAUD_MID: u32 = 625_000;
/// Tier 2 legacy host `USART2` fallback baud rate (`BRR = 0x0104` at `60 MHz` APB1, auto-detected pre-lock).
pub const HOST_SERIAL_BAUD_LEGACY: u32 = 230_400;
/// Klipper internal die-temperature ADC pseudo-pin (`ADC1_IN16`).
pub const PIN_ADC_TEMPERATURE: u8 = 254;
/// Klipper `stepper.c` `STEPPER_TOO_FAR_IN_PAST` (`-1.0 ms` at `120 MHz`).
pub const STEPPER_TOO_FAR_IN_PAST: i32 = -(CLOCK_FREQ_HZ as i32 / 1000);
/// Klipper `stepper.c` `POSITION_BIAS` (`0x4000_0000`).
pub const STEPPER_POSITION_BIAS: i32 = 0x4000_0000;

/// Helper to construct a GD32/Klipper pin number (`port`: `0=PA, 1=PB, 2=PC, 3=PD`, `bit`: `0..15`).
#[inline]
pub const fn pin(port: u8, bit: u8) -> u8 {
    (port << 4) | (bit & 0x0F)
}

pub const PA0: u8 = pin(0, 0);
pub const PA1: u8 = pin(0, 1);
pub const PA2: u8 = pin(0, 2);
pub const PA3: u8 = pin(0, 3);
pub const PA4: u8 = pin(0, 4);
pub const PA5: u8 = pin(0, 5);
pub const PA6: u8 = pin(0, 6);
pub const PA7: u8 = pin(0, 7);
pub const PA8: u8 = pin(0, 8);
pub const PA9: u8 = pin(0, 9);
pub const PA10: u8 = pin(0, 10);
pub const PA11: u8 = pin(0, 11);
pub const PA12: u8 = pin(0, 12);
pub const PA13: u8 = pin(0, 13);
pub const PA14: u8 = pin(0, 14);
pub const PA15: u8 = pin(0, 15);

pub const PB0: u8 = pin(1, 0);
pub const PB1: u8 = pin(1, 1);
pub const PB2: u8 = pin(1, 2);
pub const PB3: u8 = pin(1, 3);
pub const PB4: u8 = pin(1, 4);
pub const PB5: u8 = pin(1, 5);
pub const PB6: u8 = pin(1, 6);
pub const PB7: u8 = pin(1, 7);
pub const PB8: u8 = pin(1, 8);
pub const PB9: u8 = pin(1, 9);
pub const PB10: u8 = pin(1, 10);
pub const PB11: u8 = pin(1, 11);
pub const PB12: u8 = pin(1, 12);
pub const PB13: u8 = pin(1, 13);
pub const PB14: u8 = pin(1, 14);
pub const PB15: u8 = pin(1, 15);

pub const PC0: u8 = pin(2, 0);
pub const PC1: u8 = pin(2, 1);
pub const PC4: u8 = pin(2, 4);
pub const PC5: u8 = pin(2, 5);
pub const PC6: u8 = pin(2, 6);
pub const PC7: u8 = pin(2, 7);
pub const PC8: u8 = pin(2, 8);
pub const PC9: u8 = pin(2, 9);
pub const PC12: u8 = pin(2, 12);
pub const PC13: u8 = pin(2, 13);

/// Compile-time / runtime board variant distinguishing `mcu` (`GD32F303RET6`) from `nozzle_mcu` (`GD32F303CBT6`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardProfile {
    /// Mainboard step-generation MCU (`mcu0_140_G32`, `GD32F303RET6`, `512 KiB` Flash / `64 KiB` SRAM, `CRC-16/XMODEM`).
    MainGd32f303xe,
    /// Toolhead step-generation MCU (`noz0_130_G30`, `GD32F303CBT6`, `128 KiB` Flash / `32 KiB` SRAM, `CRC-16/BUYPASS`).
    NozzleGd32f303xb,
}

/// Pin state applied unconditionally at early boot (`INITIAL_PINS`) or emergency fault cutoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinState {
    pub pin: u8,
    pub high: bool,
}

/// Hardware-paired heater-to-NTC-thermistor safety zone enforced independently on-MCU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThermalZoneSpec {
    pub heater_pin: u8,
    pub therm_pin: u8,
    /// ADC count dividing the cold warm-up regime (`adc > cold_threshold_lsb`) from the hot
    /// steady-state regime (`adc <= cold_threshold_lsb`). Set `high_duty_timeout_ms = 0` to
    /// disable cold no-rise checks (e.g. self-limiting watermark PTC chamber heater).
    pub cold_threshold_lsb: u16,
    /// Maximum sustained high-duty (`>= 85.7%`) ms allowed in the cold regime without an NTC drop.
    pub high_duty_timeout_ms: u32,
    /// Minimum 12-bit averaged NTC ADC drop (`LSB`, NTC drops as temp rises) proving real heating.
    pub min_drop_lsb: u16,
    /// In the hot working regime (`adc <= cold_threshold_lsb`), holding flat at `100%` duty under
    /// heavy print load is allowed; trip if NTC ADC *rises* (cooling while blasting `>= 85.7%`
    /// duty — detached thermistor / failed cartridge) by `>= hot_fall_lsb` for `hot_fall_timeout_ms`.
    /// Set `0` to disable hot-fall checks on open-door-sensitive PTC air heaters.
    pub hot_fall_lsb: u16,
    pub hot_fall_timeout_ms: u32,
}

pub const MAIN_THERMAL_ZONES: &[ThermalZoneSpec] = &[
    ThermalZoneSpec {
        heater_pin: PC8,  // Bed heater (AC SSR)
        therm_pin: PC4,   // Bed NTC thermistor (EPCOS 100K: 65 C ~ 3315 LSB, 110 C ~ 2052 LSB)
        cold_threshold_lsb: 3300,
        high_duty_timeout_ms: 120_000,
        min_drop_lsb: 6,
        hot_fall_lsb: 250, // ~9 C cooling while blasting >= 85.7% AC bed
        hot_fall_timeout_ms: 30_000,
    },
    ThermalZoneSpec {
        heater_pin: PC12, // Chamber PTC heater (self-limiting watermark control)
        therm_pin: PC5,   // Chamber NTC thermistor (EPCOS 100K: 60 C ~ 3428 LSB)
        cold_threshold_lsb: 0,
        high_duty_timeout_ms: 0, // Unmonitored + broken-wire step jump remain strictly enforced
        min_drop_lsb: 0,
        hot_fall_lsb: 0,
        hot_fall_timeout_ms: 0,
    },
];

pub const NOZZLE_THERMAL_ZONES: &[ThermalZoneSpec] = &[ThermalZoneSpec {
    heater_pin: PB8, // Hotend ceramic heater
    therm_pin: PA0,  // Hotend NTC (k2_nozzle_thermistor: 160 C ~ 1490 LSB, 250 C ~ 341 LSB)
    cold_threshold_lsb: 1500,
    high_duty_timeout_ms: 25_000,
    min_drop_lsb: 8,
    hot_fall_lsb: 120, // ~10..20 C drop while blasting >= 85.7% ceramic hotend
    hot_fall_timeout_ms: 15_000,
}];

/// Stock `mcu0_140` `INITIAL_PINS = "!PB1,!PB2,!PB3,!PB4,!PA0,PB0,PA12,!PC8,!PC12"`.
pub const MAIN_INITIAL_PINS: &[PinState] = &[
    PinState { pin: PB1, high: false },
    PinState { pin: PB2, high: false },
    PinState { pin: PB3, high: false },
    PinState { pin: PB4, high: false },
    PinState { pin: PA0, high: false },
    PinState { pin: PB0, high: true },
    PinState { pin: PA12, high: true },
    PinState { pin: PC8, high: false },
    PinState { pin: PC12, high: false },
];

/// Hard-fault / panic / emergency-shutdown safe pin states on `mcu` (heaters OFF, motors disabled).
pub const MAIN_FAULT_SAFE_PINS: &[PinState] = &[
    PinState { pin: PC8, high: false },  // Bed heater OFF
    PinState { pin: PC12, high: false }, // Chamber PTC heater OFF
    PinState { pin: PB2, high: false },  // PTC fan power OFF
    PinState { pin: PA9, high: true },   // Shared ~ENABLE HIGH (motors coasting)
    PinState { pin: PB1, high: false },
    PinState { pin: PB3, high: false },
    PinState { pin: PB4, high: false },
    PinState { pin: PA0, high: false },
];

/// Stock `noz0_130` `INITIAL_PINS = "!PB1,!PB3,!PB8,!PB15"` plus `PB6 = LOW` (part-fan power gate OFF).
pub const NOZZLE_INITIAL_PINS: &[PinState] = &[
    PinState { pin: PB1, high: false },
    PinState { pin: PB3, high: false },
    PinState { pin: PB8, high: false },
    PinState { pin: PB15, high: false },
    PinState { pin: PB6, high: false },
];

/// Hard-fault / panic / emergency-shutdown safe pin states on `nozzle_mcu` (hotend OFF, E disabled, PA15 released).
pub const NOZZLE_FAULT_SAFE_PINS: &[PinState] = &[
    PinState { pin: PB8, high: false },  // Hotend heater OFF
    PinState { pin: PB6, high: false },  // Part-cooling fan power gate OFF
    PinState { pin: PB1, high: false },  // Extruder fan OFF
    PinState { pin: PB2, high: true },   // Extruder ~ENABLE HIGH (motor coasting)
    PinState { pin: PA15, high: true },  // PRTouch swap released HIGH
];

include!(concat!(env!("OUT_DIR"), "/identify_dicts.rs"));

impl BoardProfile {
    /// Highest valid digital GPIO pin index (`PD15 = 63` on 64-pin `mcu`, `PC15 = 47` on 48-pin `nozzle_mcu`).
    #[inline]
    pub const fn max_gpio_pin(self) -> u8 {
        match self {
            Self::MainGd32f303xe => 63,
            Self::NozzleGd32f303xb => 47,
        }
    }

    #[inline]
    pub const fn is_valid_gpio(self, p: u8) -> bool {
        p <= self.max_gpio_pin()
    }

    /// Map a Klipper pin number to its GD32F303 `ADC1` channel (`0..=16`), or `None` if not an ADC pin.
    #[inline]
    pub const fn adc_channel(self, p: u8) -> Option<u8> {
        if p == PIN_ADC_TEMPERATURE {
            return Some(16);
        }
        match p {
            0..=7 => Some(p),             // PA0..PA7 -> ADC1_IN0..IN7
            16..=17 => Some(p - 16 + 8),  // PB0..PB1 -> ADC1_IN8..IN9
            32..=37 => match self {
                // PC0..PC5 -> ADC1_IN10..IN15 (only bonded on 64-pin LQFP64 `mcu`)
                Self::MainGd32f303xe => Some(p - 32 + 10),
                Self::NozzleGd32f303xb => None,
            },
            _ => None,
        }
    }

    #[inline]
    pub const fn initial_pins(self) -> &'static [PinState] {
        match self {
            Self::MainGd32f303xe => MAIN_INITIAL_PINS,
            Self::NozzleGd32f303xb => NOZZLE_INITIAL_PINS,
        }
    }

    #[inline]
    pub const fn fault_safe_pins(self) -> &'static [PinState] {
        match self {
            Self::MainGd32f303xe => MAIN_FAULT_SAFE_PINS,
            Self::NozzleGd32f303xb => NOZZLE_FAULT_SAFE_PINS,
        }
    }

    #[inline]
    pub const fn thermal_zones(self) -> &'static [ThermalZoneSpec] {
        match self {
            Self::MainGd32f303xe => MAIN_THERMAL_ZONES,
            Self::NozzleGd32f303xb => NOZZLE_THERMAL_ZONES,
        }
    }

    /// `USART3` (`PB10`/`PB11`) is permitted ONLY on `nozzle_mcu` (`PB10`/`PB11` on `mcu` are `Y STEP` / `X ENDSTOP`).
    #[inline]
    pub const fn transparent_allowed(self) -> bool {
        matches!(self, Self::NozzleGd32f303xb)
    }

    #[inline]
    pub const fn transparent_baud(self) -> u32 {
        match self {
            Self::MainGd32f303xe => 460_800,
            Self::NozzleGd32f303xb => 230_400,
        }
    }

    #[inline]
    pub const fn transparent_poll_ticks(self) -> u32 {
        match self {
            Self::MainGd32f303xe => 1_300,
            Self::NozzleGd32f303xb => 2_600,
        }
    }

    #[inline]
    pub const fn identify_zlib(self) -> &'static [u8] {
        match self {
            Self::MainGd32f303xe => MAIN_IDENTIFY_ZLIB,
            Self::NozzleGd32f303xb => NOZZLE_IDENTIFY_ZLIB,
        }
    }
}
