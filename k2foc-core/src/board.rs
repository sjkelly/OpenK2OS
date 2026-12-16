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
/// `TIM3` `16×` microstepping counts per mechanical revolution (`200 * 16 = 3,200`).
pub const STEP_PULSES_PER_REV: i32 = 3_200;

/// Analog front-end constants on `C30` backpack PCBs (`ADC1`/`ADC2` 12-bit @ `3.3 V`).
pub const ADC_VREF_V: f32 = 3.3;
pub const ADC_FULL_SCALE: f32 = 4096.0;
pub const CURRENT_AMP_GAIN_V_V: f32 = 20.0;
pub const VBUS_DIVIDER_GAIN: f32 = 11.234;

/// Isolated `1 KiB` factory calibration flash page address & version key on `CH32V303CBT6`.
pub const FACTORY_CAL_FLASH_ADDR: u32 = 0x0802_2C00;
pub const FACTORY_CAL_FLASH_KEY: u16 = 0x024B;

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
    pub track_err_limit_rad: f32,
    pub track_err_trip_s: f32,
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
        track_err_limit_rad: 0.30,
        track_err_trip_s: 0.10,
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
        default_pos_kp: 150.0,
        default_spd_kp: 0.15,
        default_spd_ki: 35.0,
        default_spd_kc: 0.3,
        default_cur_kp: 0.6,
        default_cur_ki: 200.0,
        default_leso_wp: 4000.0,
        default_leso_ws: 4000.0,
        default_leso_wd: 400.0,
        default_leso_b0k: 1.0,
        overspeed_limit_rad_s: 104.72,
        track_err_limit_rad: 999.0, // Disabled on extruder so nozzle clogs skip safely instead of latching offline
        track_err_trip_s: 1.0,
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
    #[inline(always)]
    pub fn adc_to_current_a(&self, raw_12b: u16, zero_offset_lsb: f32, sign: f32) -> f32 {
        ((raw_12b as f32) - zero_offset_lsb) * self.current_a_per_lsb() * sign
    }

    /// Inverse conversion (for `28.571 kHz` SIL dual-ADC quantization simulation).
    #[inline(always)]
    pub fn current_a_to_adc(&self, current_a: f32, zero_offset_lsb: f32, sign: f32) -> u16 {
        let lsb = zero_offset_lsb + (current_a * sign) / self.current_a_per_lsb();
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

    /// Startup hardware safety gate: before asserting full closed-loop torque, a gentle low-voltage
    /// $d$-axis alignment pulse (`ud_probe` = `0.15 V` on `023` or `0.06 V` on `022`) measures
    /// steady $i_d$. If a `50 mΩ` firmware build is accidentally booted on a `20 mΩ` extruder PCB
    /// (or vice versa), apparent $R_{\text{app}} = u_d / i_d$ differs from nominal by **`6.4×`**!
    /// Rejects any mismatch outside `[0.48×, 1.95×]` of expected loop resistance.
    pub fn verify_shunt_and_winding_resistance(
        &self,
        ud_probe_v: f32,
        measured_id_a: f32,
    ) -> Result<f32, ShuntCheckFault> {
        if abs_f32(measured_id_a) < 0.015 {
            return Err(ShuntCheckFault::PhaseOpenCircuit);
        }
        let r_meas = abs_f32(ud_probe_v / measured_id_a);
        let r_exp = self.effective_loop_r_ohm();
        if r_meas < 0.48 * r_exp {
            return Err(ShuntCheckFault::ResistanceTooLowOrShuntMismatch);
        }
        if r_meas > 1.95 * r_exp {
            return Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch);
        }
        Ok(r_meas)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShuntCheckFault {
    PhaseOpenCircuit,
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

        // True physical current on `023` under `0.15 V`: `I_true = 0.15 / (0.78 + 0.40) = 0.1271 A`
        let i_true_023 = 0.15 / axis.effective_loop_r_ohm();
        assert!(axis.verify_shunt_and_winding_resistance(0.15, i_true_023).is_ok());

        // If `023` (`50 mΩ` scaling) runs on `022` hardware (`20 mΩ` shunts, `R_eff = 2.40 Ω`),
        // true current is `0.15 / 2.40 = 0.0625 A`, which develops `0.0625 * 0.02 * 20 = 25 mV`,
        // mis-decoded by `50 mΩ` scale as `0.025 A` -> `R_meas = 6.0 Ω` (`5.1x` > `1.95x`) -> REJECTED!
        let misdecoded_on_022 = (0.15 / ext.effective_loop_r_ohm()) * (ext.r_shunt_ohm / axis.r_shunt_ohm);
        assert_eq!(
            axis.verify_shunt_and_winding_resistance(0.15, misdecoded_on_022),
            Err(ShuntCheckFault::ResistanceTooHighOrShuntMismatch)
        );

        // Conversely, `022` (`20 mΩ` scaling) booted on `023` hardware (`50 mΩ` shunts, `R_eff = 1.18 Ω`):
        // mis-decoded current is `2.5x` HIGHER -> `R_meas = 0.47 Ω` (`0.20x` < `0.48x`) -> REJECTED!
        let misdecoded_on_023 = (0.06 / axis.effective_loop_r_ohm()) * (axis.r_shunt_ohm / ext.r_shunt_ohm);
        assert_eq!(
            ext.verify_shunt_and_winding_resistance(0.06, misdecoded_on_023),
            Err(ShuntCheckFault::ResistanceTooLowOrShuntMismatch)
        );
    }
}
