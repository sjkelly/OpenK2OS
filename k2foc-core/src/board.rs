//! Hardware board profiles (`021/023` NEMA17 `50 mΩ` vs. `022` pancake extruder `20 mΩ`),
//! `CH32V303CBT6` timer/ADC scaling, startup shunt-mismatch verification, and read-only
//! factory calibration flash page (`0x0802_2C00`, `key = 0x024B`) layout.

use core::f32::consts::TAU;

use crate::math::{abs_f32, clamp_f32};

/// `CH32V303CBT6` core clock (`12.0 MHz` HSE * 12 PLL = `144.0 MHz`).
pub const MCU_SYSCLK_HZ: u32 = 144_000_000;
/// `TIM1` center-aligned PWM reload (`ARR = 2520`, `35.0 µs` full period = `28,571.429 Hz`).
pub const TIM1_PWM_ARR: u16 = 2520;
pub const INNER_LOOP_HZ: f32 = 28_571.429;
pub const INNER_LOOP_DT_S: f32 = 35.0e-6;
/// 1:4 outer position/speed/LESO decimation (`7,142.857 Hz`, `140.0 µs`).
pub const OUTER_LOOP_DECIMATION: u8 = 4;
pub const OUTER_LOOP_HZ: f32 = 7_142.857;
pub const OUTER_LOOP_DT_S: f32 = 140.0e-6;

/// 2-phase `1.8°` hybrid stepper pole-pair count (`200` full steps / 4 = `50` electrical cycles/rev).
pub const STEPPER_POLE_PAIRS: u8 = 50;
/// MagnTek `MT6826S` / `MT6835` SPI `15-bit` (`0..32,767`) mechanical counts per revolution.
pub const ENCODER_COUNTS_PER_REV: u32 = 32_768;
/// `MT6826S` encoder counts per electrical cycle (`32768 / 50 = 655.36`, stock `g_app->0x11c`).
pub const ENCODER_COUNTS_PER_ELEC_PERIOD: f32 =
    (ENCODER_COUNTS_PER_REV as f32) / (STEPPER_POLE_PAIRS as f32);
/// Electrical radians per `MT6826S` `15-bit` encoder count (`50 * 2\pi / 32768 = 0.009587380`,
/// verified in stock `g_app::Start` `0x0f4f4..0x0f54c` & `GetElecAngleRad` `0x0beea..0x0bf14`).
pub const ELEC_RAD_PER_ENCODER_COUNT: f32 =
    ((STEPPER_POLE_PAIRS as f32) * TAU) / (ENCODER_COUNTS_PER_REV as f32);
/// `TIM3` `16×` microstepping counts per mechanical revolution (`200 * 16 = 3,200`).
pub const STEP_PULSES_PER_REV: i32 = 3_200;

/// Analog front-end constants on `C30` backpack PCBs (`ADC1`/`ADC2` 12-bit @ `3.3 V`).
pub const ADC_VREF_V: f32 = 3.3;
pub const ADC_FULL_SCALE: f32 = 4096.0;
pub const CURRENT_AMP_GAIN_V_V: f32 = 20.0;
pub const VBUS_DIVIDER_GAIN: f32 = 11.234;

/// Isolated `1 KiB` factory calibration flash page address & supported version keys on `CH32V303CBT6`
/// (`0x024B` from `mot2_002_081`, `0x0249` from `mot2_002_077`).
pub const FACTORY_CAL_FLASH_ADDR: u32 = 0x0802_2C00;
pub const FACTORY_CAL_FLASH_KEY: u16 = 0x024B;
pub const FACTORY_CAL_FLASH_KEY_077: u16 = 0x0249;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardVariant {
    /// `mot*_021_C30` / `mot*_023_C30` — NEMA17 axis servos (`X`, `Y`, `Z`, `Z1`), **`50 mΩ` shunts**.
    Nema17Axis023,
    /// `mot*_022_C30` — NEMA14 pancake extruder servo (`E`), **`20 mΩ` shunts**.
    ExtruderPancake022,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoardSpec {
    pub variant: BoardVariant,
    pub r_shunt_ohm: f32,
    pub amp_gain_v_v: f32,
    pub r_phase_ohm: f32,
    pub mos_ron_ohm: f32,
    pub l_phase_h: f32,
    pub ke_v_s_rad: f32,
    pub rotor_inertia_kg_m2: f32,
    pub viscous_damping_nm_s_rad: f32,
    pub coulomb_friction_nm: f32,
    pub cogging_torque_nm: f32,
    pub pulley_mm_per_rev: f32,
    pub i_cont_limit_a: f32,
    pub i_peak_limit_a: f32,
    pub fwc_enabled: bool,
    pub fwc_wm_base_rad_s: f32,
    pub default_pos_kp: f32,
    pub default_spd_kp: f32,
    pub default_spd_ki: f32,
    pub default_spd_kc: f32,
    pub default_cur_kp: f32,
    pub default_cur_ki: f32,
    pub default_leso_wp: f32,
    pub default_leso_ws: f32,
    pub default_leso_wd: f32,
    pub default_leso_b0k: f32,
    pub overspeed_limit_rad_s: f32,
    pub overspeed_trip_s: f32,
    pub cont_oc_trip_s: f32,
    pub track_err_limit_rad: f32,
    pub track_err_trip_s: f32,
    pub zazen_trigger_s: f32,
    pub min_vbus_v: f32,
    pub max_mcu_temp_c: f32,
}

impl BoardSpec {
    /// Live-verified K2 / K2 Plus NEMA17 axis servo (`021`/`023`, `50 mΩ` shunts, `20T GT2` = `40 mm/rev`).
    pub const NEMA17_AXIS_023: Self = Self {
        variant: BoardVariant::Nema17Axis023,
        r_shunt_ohm: 0.05,
        amp_gain_v_v: CURRENT_AMP_GAIN_V_V,
        r_phase_ohm: 0.78,
        mos_ron_ohm: 0.20,
        l_phase_h: 0.0014,
        ke_v_s_rad: 0.098_676,
        rotor_inertia_kg_m2: 6.8e-6,
        viscous_damping_nm_s_rad: 1.8e-4,
        coulomb_friction_nm: 0.012,
        cogging_torque_nm: 0.008,
        pulley_mm_per_rev: 40.0,
        i_cont_limit_a: 4.0,
        i_peak_limit_a: 5.5,
        fwc_enabled: true,
        fwc_wm_base_rad_s: 120.0,
        default_pos_kp: 300.0,
        default_spd_kp: 0.028,
        default_spd_ki: 6.0,
        default_spd_kc: 0.5,
        default_cur_kp: 2.5,
        default_cur_ki: 200.0,
        default_leso_wp: 4000.0,
        default_leso_ws: 4000.0,
        default_leso_wd: 400.0,
        default_leso_b0k: 1.0,
        overspeed_limit_rad_s: 314.16,
        overspeed_trip_s: 0.10,
        cont_oc_trip_s: 1.0,
        track_err_limit_rad: 0.30,
        track_err_trip_s: 0.10,
        zazen_trigger_s: 1.0,
        min_vbus_v: 20.0,
        max_mcu_temp_c: 115.0,
    };

    /// Live-verified K2 / K2 Plus pancake extruder servo (`022`, **`20 mΩ` shunts**, `FWC` off, clog-safe tracking).
    pub const EXTRUDER_PANCAKE_022: Self = Self {
        variant: BoardVariant::ExtruderPancake022,
        r_shunt_ohm: 0.02,
        amp_gain_v_v: CURRENT_AMP_GAIN_V_V,
        r_phase_ohm: 2.00,
        mos_ron_ohm: 0.20,
        l_phase_h: 0.0012,
        ke_v_s_rad: 0.046_300,
        rotor_inertia_kg_m2: 2.4e-6,
        viscous_damping_nm_s_rad: 1.1e-4,
        coulomb_friction_nm: 0.007,
        cogging_torque_nm: 0.004,
        pulley_mm_per_rev: 6.90,
        i_cont_limit_a: 2.5,
        i_peak_limit_a: 3.2,
        fwc_enabled: false,
        fwc_wm_base_rad_s: 100.0,
        default_pos_kp: 100.0,
        // Linear equivalent of stock `022` `0.15` with `FAL zoom = 0.1` (`0.015 A/(rad/s)`), since
        // `k2foc-fw` permanently disables `FAL` (`0x5E = 0`)! Live-verified silent on bare rotor.
        default_spd_kp: 0.018,
        default_spd_ki: 2.0,
        default_spd_kc: 0.3,
        default_cur_kp: 0.6,
        default_cur_ki: 200.0,
        default_leso_wp: 1500.0,
        default_leso_ws: 1500.0,
        default_leso_wd: 400.0,
        default_leso_b0k: 1.0,
        overspeed_limit_rad_s: 104.72,
        overspeed_trip_s: 0.10,
        cont_oc_trip_s: 6.0, // Matches live K2 Plus `022` `0xB5 = 6.0 s` high-flow peak allowance
        track_err_limit_rad: 999.0, // Disabled on extruder so nozzle clogs skip safely instead of latching offline
        track_err_trip_s: 1.0,
        zazen_trigger_s: 1.0,
        min_vbus_v: 20.0,
        max_mcu_temp_c: 115.0,
    };

    #[inline(always)]
    pub const fn for_variant(variant: BoardVariant) -> Self {
        match variant {
            BoardVariant::Nema17Axis023 => Self::NEMA17_AXIS_023,
            BoardVariant::ExtruderPancake022 => Self::EXTRUDER_PANCAKE_022,
        }
    }

    /// Current sense scale (`Amperes / ADC LSB`): `0.80566 mA/LSB` on `50 mΩ` `023` vs `2.01416 mA/LSB` on `20 mΩ` `022`.
    #[inline(always)]
    pub fn current_a_per_lsb(&self) -> f32 {
        ADC_VREF_V / (ADC_FULL_SCALE * self.r_shunt_ohm * self.amp_gain_v_v)
    }

    /// Convert raw 12-bit `ADC1_IN3` / `ADC2_IN2` sample into phase current (`A`).
    ///
    /// Verified in stock `mot0_023`/`mot0_022` (`CurrentSensor::Init` `0x06786`/`0x067f6` &
    /// `ReadIa`/`ReadIb` `0x05eca..0x05f36`): `C30` shunt op-amps invert current polarity
    /// (`cs->sign = -1` unconditionally; `+I` swings `PA3`/`PA2` below the `1.65 V` midpoint).
    #[inline(always)]
    pub fn adc_to_current_a(&self, raw_12b: u16, zero_offset_lsb: f32, sign: f32) -> f32 {
        (zero_offset_lsb - (raw_12b as f32)) * self.current_a_per_lsb() * sign
    }

    /// Inverse conversion (for `28.571 kHz` SIL dual-ADC quantization simulation).
    #[inline(always)]
    pub fn current_a_to_adc(&self, current_a: f32, zero_offset_lsb: f32, sign: f32) -> u16 {
        let lsb = zero_offset_lsb - (current_a * sign) / self.current_a_per_lsb();
        clamp_f32(lsb + 0.5, 0.0, 4095.0) as u16
    }

    /// Convert raw 12-bit `ADC2_IN1` (`PA1`) reading into `24 V` supply rail voltage (`V`).
    #[inline(always)]
    pub fn adc_to_vbus_v(raw_12b: u16) -> f32 {
        (raw_12b as f32) * (ADC_VREF_V / ADC_FULL_SCALE) * VBUS_DIVIDER_GAIN
    }

    /// Convert `15-bit` (`0..32,767`) MagnTek `MT6826S`/`MT6835` SPI angle to mechanical radians `[0, 2\pi)`.
    #[inline(always)]
    pub fn encoder_15b_to_mech_rad(raw_15b: u16) -> f32 {
        ((raw_15b & 0x7fff) as f32) * (TAU / (ENCODER_COUNTS_PER_REV as f32))
    }

    /// Quantize mechanical radians `[0, 2\pi)` into `15-bit` (`0..32,767`) `MT6826S` SPI angle.
    #[inline(always)]
    pub fn mech_rad_to_encoder_15b(mech_rad: f32) -> u16 {
        let w = crate::math::wrap_angle_2pi_f32(mech_rad);
        let cnt = (w * ((ENCODER_COUNTS_PER_REV as f32) / TAU) + 0.5) as u32;
        (cnt & 0x7fff) as u16
    }

    /// Effective series phase + dual-MOSFET H-bridge resistance (`\Omega`) seen by the `24 V` rail.
    #[inline(always)]
    pub fn effective_loop_r_ohm(&self) -> f32 {
        self.r_phase_ohm + 2.0 * self.mos_ron_ohm
    }

    /// Variant-aware differential loop-resistance pass band (`\Omega`) for the startup two-point
    /// $d$-axis shunt probe:
    /// - `023` (`50 mΩ` shunts): accepts both CoreXY `X`/`Y` (`~1.0–1.5 Ω`) and higher-resistance
    ///   leadscrew `Z`/`Z1` (`~3.35 Ω` cold, `~4.20 Ω` hot), while rejecting `023`-on-`022` `20 mΩ`
    ///   swaps (`5.0–6.0 Ω`) and shorted windings (`< 0.55 Ω`).
    /// - `022` (`20 mΩ` shunts): accepts extruder `E` (`~2.0–3.5 Ω`), while rejecting `022`-on-`023`
    ///   `50 mΩ` swaps on both `X`/`Y` (`~0.47 Ω`) and `Z`/`Z1` (`~1.34 Ω`).
    #[inline(always)]
    pub const fn shunt_probe_r_bounds_ohm(&self) -> (f32, f32) {
        match self.variant {
            BoardVariant::Nema17Axis023 => (0.55, 4.50),
            BoardVariant::ExtruderPancake022 => (1.30, 5.20),
        }
    }

    /// Startup hardware safety gate: before asserting full closed-loop torque, a two-point
    /// low-voltage $d$-axis alignment probe (`ud1 -> ud2`, computing `R_diff = (ud2 - ud1) / (id2 - id1)`)
    /// cancels H-bridge shoot-through deadtime voltage drop while measuring signed incremental
    /// winding + MOSFET loop resistance. If a `50 mΩ` firmware build is accidentally booted on a
    /// `20 mΩ` extruder PCB (or vice versa), `R_diff` falls well outside `shunt_probe_r_bounds_ohm()`.
    pub fn verify_shunt_and_winding_resistance_diff(
        &self,
        ud1_v: f32,
        id1_a: f32,
        ud2_v: f32,
        id2_a: f32,
    ) -> Result<f32, ShuntCheckFault> {
        if !ud1_v.is_finite()
            || !id1_a.is_finite()
            || !ud2_v.is_finite()
            || !id2_a.is_finite()
            || ud1_v < 0.0
            || ud2_v <= ud1_v
        {
            return Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch);
        }
        if abs_f32(id1_a) < 0.015 && abs_f32(id2_a) < 0.015 {
            return Err(ShuntCheckFault::PhaseOpenCircuit);
        }
        let did = id2_a - id1_a;
        // Signed checks: `+ud2_v > ud1_v >= 0` along `theta_e` MUST produce positive `id2_a` and
        // positive incremental slope `did = id2_a - id1_a`!
        if id2_a < 0.015 || did <= -0.015 {
            return Err(ShuntCheckFault::CurrentPolarityOrCommutationInverted);
        }
        if did < 0.015 {
            return Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch);
        }
        let r_meas = (ud2_v - ud1_v) / did;
        let (r_min, r_max) = self.shunt_probe_r_bounds_ohm();
        if r_meas < r_min {
            return Err(ShuntCheckFault::ResistanceTooLowOrShuntMismatch);
        }
        if r_meas > r_max {
            return Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch);
        }
        Ok(r_meas)
    }

    /// Single-point compatibility wrapper delegating to `verify_shunt_and_winding_resistance_diff`.
    pub fn verify_shunt_and_winding_resistance(
        &self,
        ud_probe_v: f32,
        measured_id_a: f32,
    ) -> Result<f32, ShuntCheckFault> {
        self.verify_shunt_and_winding_resistance_diff(0.0, 0.0, ud_probe_v, measured_id_a)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShuntCheckFault {
    PhaseOpenCircuit,
    CurrentPolarityOrCommutationInverted,
    ResistanceTooLowOrShuntMismatch,
    ResistanceTooHighOrShuntMismatch,
}

/// Read-only factory calibration record decoded from `0x0802_2C00` (`key = 0x024B`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FactoryCalibration {
    pub flash_key: u16,
    pub elec_offset_rad: f32,
    pub phase_order_invert: bool,
    pub elec_offset_err_deg: f32,
    pub dev_uuid: [u8; 8],
}

impl FactoryCalibration {
    pub fn validate(&self) -> bool {
        self.flash_key == FACTORY_CAL_FLASH_KEY
            && self.elec_offset_rad.is_finite()
            && abs_f32(self.elec_offset_err_deg) <= 15.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shunt_scaling_and_startup_winding_safety_gate_catch_022_vs_023_swap() {
        let axis = BoardSpec::NEMA17_AXIS_023;
        let ext = BoardSpec::EXTRUDER_PANCAKE_022;
        assert!((axis.current_a_per_lsb() - 0.000_805_664).abs() < 1.0e-7);
        assert!((ext.current_a_per_lsb() - 0.002_014_16).abs() < 1.0e-7);

        // True physical current on `023` under `0.75 V`: `I_true = 0.75 / (0.78 + 0.40) = 0.6356 A`
        let i_true_023 = 0.75 / axis.effective_loop_r_ohm();
        assert!(axis.verify_shunt_and_winding_resistance(0.75, i_true_023).is_ok());

        // If `023` (`50 mΩ` scaling) runs on `022` hardware (`20 mΩ` shunts, `R_eff = 2.40 Ω`),
        // apparent resistance is `5.08x` nominal (`> 2.35x`) -> REJECTED!
        let misdecoded_on_022 = (0.75 / ext.effective_loop_r_ohm()) * (ext.r_shunt_ohm / axis.r_shunt_ohm);
        assert_eq!(
            axis.verify_shunt_and_winding_resistance(0.75, misdecoded_on_022),
            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch)
        );

        // Conversely, `022` (`20 mΩ` scaling) booted on `023` hardware (`50 mΩ` shunts, `R_eff = 1.18 Ω`):
        // mis-decoded current is `2.5x` HIGHER -> `R_meas = 0.47 Ω` (`0.20x` < `0.45x`) -> REJECTED!
        let misdecoded_on_023 = (1.00 / axis.effective_loop_r_ohm()) * (axis.r_shunt_ohm / ext.r_shunt_ohm);
        assert_eq!(
            ext.verify_shunt_and_winding_resistance(1.00, misdecoded_on_023),
            Err(ShuntCheckFault::ResistanceTooLowOrShuntMismatch)
        );

        // Signed shunt-probe check catches 180-deg inverted current feedback or non-finite probe inputs!
        assert_eq!(
            ext.verify_shunt_and_winding_resistance(1.00, -0.025),
            Err(ShuntCheckFault::CurrentPolarityOrCommutationInverted)
        );
        assert_eq!(
            ext.verify_shunt_and_winding_resistance(-1.00, 0.025),
            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch)
        );
        assert_eq!(
            ext.verify_shunt_and_winding_resistance(1.00, f32::NAN),
            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch)
        );

        // Two-point differential probe cancels `0.35 V` deadtime drop across both `023` X/Y (`1.18 Ω`)
        // and leadscrew Z/Z1 (`2.40 Ω`) while rejecting cross-variant swaps, stuck ADC, and bad slope.
        let v_dead = 0.35_f32;
        let r_xy_diff = axis
            .verify_shunt_and_winding_resistance_diff(
                0.60,
                (0.60 - v_dead) / 1.18,
                1.15,
                (1.15 - v_dead) / 1.18,
            )
            .expect("023 X/Y diff pass");
        assert!((r_xy_diff - 1.18).abs() < 1.0e-4);

        let r_z_diff = axis
            .verify_shunt_and_winding_resistance_diff(
                0.60,
                (0.60 - v_dead) / 2.40,
                1.15,
                (1.15 - v_dead) / 2.40,
            )
            .expect("023 Z/Z1 diff pass");
        assert!((r_z_diff - 2.40).abs() < 1.0e-4);

        let r_z_hot = axis
            .verify_shunt_and_winding_resistance_diff(
                0.60,
                (0.60 - v_dead) / 4.20,
                1.15,
                (1.15 - v_dead) / 4.20,
            )
            .expect("023 hot Z/Z1 4.20 Ohm diff pass");
        assert!((r_z_hot - 4.20).abs() < 1.0e-4);

        assert_eq!(
            axis.verify_shunt_and_winding_resistance_diff(
                0.60,
                ((0.60 - v_dead) / ext.effective_loop_r_ohm()) * (ext.r_shunt_ohm / axis.r_shunt_ohm),
                1.15,
                ((1.15 - v_dead) / ext.effective_loop_r_ohm()) * (ext.r_shunt_ohm / axis.r_shunt_ohm),
            ),
            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch)
        );
        assert_eq!(
            ext.verify_shunt_and_winding_resistance_diff(
                0.80,
                ((0.80 - v_dead) / 2.40) * (axis.r_shunt_ohm / ext.r_shunt_ohm),
                1.50,
                ((1.50 - v_dead) / 2.40) * (axis.r_shunt_ohm / ext.r_shunt_ohm),
            ),
            Err(ShuntCheckFault::ResistanceTooLowOrShuntMismatch)
        );
        assert_eq!(
            axis.verify_shunt_and_winding_resistance_diff(0.60, 0.50, 1.15, 0.50),
            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch)
        );
        assert_eq!(
            axis.verify_shunt_and_winding_resistance_diff(0.60, 0.30, 1.15, 0.10),
            Err(ShuntCheckFault::CurrentPolarityOrCommutationInverted)
        );

        // FactoryCalibration::validate checks key, finite offset, and +-15 deg alignment bound
        let cal_ok = FactoryCalibration {
            flash_key: FACTORY_CAL_FLASH_KEY,
            elec_offset_rad: 223.69 * ELEC_RAD_PER_ENCODER_COUNT,
            phase_order_invert: true,
            elec_offset_err_deg: -0.25,
            dev_uuid: [1, 2, 3, 4, 5, 6, 7, 8],
        };
        assert!(cal_ok.validate());
        assert!(!(FactoryCalibration { flash_key: 0, ..cal_ok }).validate());
        assert!(!(FactoryCalibration { elec_offset_rad: f32::NAN, ..cal_ok }).validate());
        assert!(!(FactoryCalibration { elec_offset_err_deg: 22.0, ..cal_ok }).validate());
    }
}
