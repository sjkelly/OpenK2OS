//! Continuous-physics `28.571 kHz` (`4x` RK2 sub-stepped @ `114.285 kHz`) 2-Phase Hybrid Stepper
//! Electro-Mechanical Digital Twin (`StepperPlantTwin`) for deterministic Software-in-the-Loop (SIL)
//! verification of `FocController`, `StepEdgePll`, `LesoObserver`, `FWC`, `zazen`, and `PB3` stall homing.

use core::f32::consts::TAU;

use crate::board::{
    BoardSpec, INNER_LOOP_DT_S, MCU_SYSCLK_HZ, STEPPER_POLE_PAIRS, STEP_PULSES_PER_REV,
    TIM1_PWM_ARR,
};
use crate::foc::{
    duties_4pwm_to_phase_voltages_with_deadtime, FocController, NEUTRAL_DUTIES_4PWM,
};
use crate::math::{clamp_f32, sin_cos_f32};

/// Physical 2-phase `50`-pole-pair hybrid stepper + dual H-bridge + `12-bit` dual-ADC + `15-bit`
/// `MT6826S` SPI encoder plant model.
#[derive(Debug, Clone)]
pub struct StepperPlantTwin {
    pub spec: BoardSpec,
    pub true_elec_offset_rad: f32,
    pub true_phase_invert: bool,
    pub reflected_load_inertia_kg_m2: f32,
    pub external_load_torque_nm: f32,
    pub bumper_stop_rad: Option<f32>,
    pub bumper_stiffness_nm_rad: f32,
    pub bumper_damping_nm_s_rad: f32,

    // Continuous physical state
    pub theta_mech_rad: f32,
    pub omega_mech_rad_s: f32,
    pub ia_true_a: f32,
    pub ib_true_a: f32,
    pub vbus_v: f32,
    pub mcu_temp_c: f32,
    pub adc_offset_a_lsb: f32,
    pub adc_offset_b_lsb: f32,
    /// Physical `24 V` H-bridge shoot-through deadtime in `TIM1` (`144 MHz`) counts (`14` = `194 ns`
    /// cycle pulse-width blanking, swallowing sub-deadtime `< 194 ns` duty pulses just like real silicon!).
    pub deadtime_counts: u16,
}

impl StepperPlantTwin {
    pub fn new(
        spec: BoardSpec,
        true_elec_offset_rad: f32,
        true_phase_invert: bool,
        reflected_load_inertia_kg_m2: f32,
    ) -> Self {
        // Initialize rotor aligned to `elec_rad = 0` (`50 * theta_m - elec_offset = 0`) so power-on rest is equilibrium
        let init_theta = true_elec_offset_rad / (STEPPER_POLE_PAIRS as f32);
        Self {
            spec,
            true_elec_offset_rad,
            true_phase_invert,
            reflected_load_inertia_kg_m2,
            external_load_torque_nm: 0.0,
            bumper_stop_rad: None,
            bumper_stiffness_nm_rad: 18.0,
            bumper_damping_nm_s_rad: 0.045,
            theta_mech_rad: init_theta,
            omega_mech_rad_s: 0.0,
            ia_true_a: 0.0,
            ib_true_a: 0.0,
            vbus_v: 24.55,
            mcu_temp_c: 38.0,
            adc_offset_a_lsb: 2048.0,
            adc_offset_b_lsb: 2048.0,
            deadtime_counts: 14,
        }
    }

    /// Read quantized `15-bit` (`0..32,767`) `MT6826S` SPI angle, decoded currents, and raw `12-bit`
    /// `ADC1_IN3` / `ADC2_IN2` words + rail-saturation flag (`raw <= 24 || raw >= 4072`).
    pub fn sample_sensors_with_raw(
        &self,
        controller_spec: &BoardSpec,
    ) -> (u16, f32, f32, bool, u16, u16) {
        let enc_15b = BoardSpec::mech_rad_to_encoder_15b(self.theta_mech_rad);
        let b_sign = if self.true_phase_invert { -1.0 } else { 1.0 };
        // True shunt amplifier voltages quantized by the `12-bit` `3.3 V` ADCs:
        let raw_adc_a = self.spec.current_a_to_adc(self.ia_true_a, self.adc_offset_a_lsb, 1.0);
        let raw_adc_b = self.spec.current_a_to_adc(self.ib_true_a, self.adc_offset_b_lsb, b_sign);
        let adc_sat = !(25..4072).contains(&raw_adc_a) || !(25..4072).contains(&raw_adc_b);
        // Decoded by the MCU firmware using `controller_spec`:
        let ia_meas = controller_spec.adc_to_current_a(raw_adc_a, self.adc_offset_a_lsb, 1.0);
        let ib_meas_raw = controller_spec.adc_to_current_a(raw_adc_b, self.adc_offset_b_lsb, 1.0);
        (enc_15b, ia_meas, ib_meas_raw, adc_sat, raw_adc_a, raw_adc_b)
    }

    /// Read quantized `15-bit` (`0..32,767`) `MT6826S` SPI angle and `12-bit` (`0..4095`) `ADC1_IN3`/`ADC2_IN2`
    /// phase current samples (then decoded through `controller_spec`'s shunt scale so shunt-mismatch tests
    /// exercise the exact physical voltage divider path!).
    pub fn sample_sensors(&self, controller_spec: &BoardSpec) -> (u16, f32, f32) {
        let (enc_15b, ia_meas, ib_meas_raw, _, _, _) =
            self.sample_sensors_with_raw(controller_spec);
        (enc_15b, ia_meas, ib_meas_raw)
    }

    /// Advance continuous 2-phase motor physics by one `35.0 µs` (`28.571 kHz`) PWM cycle
    /// using 4 RK2 midpoint sub-steps (`dt_sub = 8.75 µs`, `114.285 kHz`).
    pub fn advance_pwm_period(&mut self, ccr_duties: [u16; 4], bridge_enabled: bool) {
        let (va_term, vb_term_pin) = if bridge_enabled {
            duties_4pwm_to_phase_voltages_with_deadtime(
                ccr_duties,
                self.vbus_v,
                TIM1_PWM_ARR,
                self.deadtime_counts,
            )
        } else {
            (0.0, 0.0)
        };
        let b_sign = if self.true_phase_invert { -1.0 } else { 1.0 };
        let vb_term = vb_term_pin * b_sign;

        let r = self.spec.effective_loop_r_ohm();
        let inv_l = 1.0 / self.spec.l_phase_h;
        let ke = self.spec.ke_v_s_rad;
        let j_tot = self.spec.rotor_inertia_kg_m2 + self.reflected_load_inertia_kg_m2;
        let inv_j = 1.0 / j_tot;
        let p = STEPPER_POLE_PAIRS as f32;

        let sub_steps = 4;
        let dt = INNER_LOOP_DT_S / (sub_steps as f32);

        for _ in 0..sub_steps {
            let derivs = |th: f32, wm: f32, ia: f32, ib: f32| -> (f32, f32, f32, f32) {
                let th_e = p * th - self.true_elec_offset_rad;
                let (sin_e, cos_e) = sin_cos_f32(th_e);
                // 2-phase orthogonal back-EMF & electromagnetic torque:
                // `e_a = -Ke * wm * sin(th_e)`, `e_b = +Ke * wm * cos(th_e)`
                // `\tau_em = Ke * (-ia * sin(th_e) + ib * cos(th_e)) = Ke * i_q`!
                let ea = -ke * wm * sin_e;
                let eb = ke * wm * cos_e;
                let dia = if bridge_enabled {
                    (va_term - r * ia - ea) * inv_l
                } else {
                    (-4.0 * r * ia) * inv_l
                };
                let dib = if bridge_enabled {
                    (vb_term - r * ib - eb) * inv_l
                } else {
                    (-4.0 * r * ib) * inv_l
                };

                let tau_em = ke * (-ia * sin_e + ib * cos_e);
                // 4th electrical harmonic (`200` full-step teeth/rev) hybrid stepper detent torque
                let (sin_4e, _) = sin_cos_f32(4.0 * th_e);
                let tau_cog = -self.spec.cogging_torque_nm * sin_4e;
                // Smooth tanh-like Coulomb + viscous friction
                let smooth_sgn = clamp_f32(wm * 12.0, -1.0, 1.0);
                let tau_fric = -self.spec.coulomb_friction_nm * smooth_sgn
                    - self.spec.viscous_damping_nm_s_rad * wm;
                // Optional mechanical bumper stop (for sensorless stall homing / cutter stall)
                let tau_bumper = match self.bumper_stop_rad {
                    Some(b_pos) if th > b_pos => {
                        let pen = th - b_pos;
                        -self.bumper_stiffness_nm_rad * pen
                            - if wm > 0.0 {
                                self.bumper_damping_nm_s_rad * wm
                            } else {
                                0.0
                            }
                    }
                    _ => 0.0,
                };
                let dwm = (tau_em + tau_cog + tau_fric + tau_bumper - self.external_load_torque_nm) * inv_j;
                (wm, dwm, dia, dib)
            };

            let (k1_th, k1_wm, k1_ia, k1_ib) = derivs(
                self.theta_mech_rad,
                self.omega_mech_rad_s,
                self.ia_true_a,
                self.ib_true_a,
            );
            let half = 0.5 * dt;
            let (k2_th, k2_wm, k2_ia, k2_ib) = derivs(
                self.theta_mech_rad + half * k1_th,
                self.omega_mech_rad_s + half * k1_wm,
                self.ia_true_a + half * k1_ia,
                self.ib_true_a + half * k1_ib,
            );
            self.theta_mech_rad += dt * k2_th;
            self.omega_mech_rad_s += dt * k2_wm;
            self.ia_true_a += dt * k2_ia;
            self.ib_true_a += dt * k2_ib;
        }
    }
}

/// Deterministic `STEP`/`DIR` hardware pulse generator (`144 MHz` edge timestamps -> `TIM3` counter)
/// driving a paired `(FocController, StepperPlantTwin)` closed-loop servo node at `28.571 kHz`,
/// including `TIM1` 1-tick `OCxPE` shadow-register preload latency matching real `CH32V303` silicon.
pub struct SilServoAxis {
    pub ctrl: FocController,
    pub plant: StepperPlantTwin,
    pub step_total: i64,
    pub latest_edge_cycles: Option<u32>,
    pub mcu_cycles_32: u32,
    pub latched_ccr_duties: [u16; 4],
    pub latched_bridge_enabled: bool,
    substep_accum: f32,
}

impl SilServoAxis {
    pub fn new(
        spec: BoardSpec,
        elec_offset_rad: f32,
        phase_invert: bool,
        reflected_load_inertia_kg_m2: f32,
    ) -> Self {
        let mut ctrl = FocController::new(spec, elec_offset_rad, phase_invert);
        ctrl.ffd_total_inertia_kg_m2 = spec.rotor_inertia_kg_m2 + reflected_load_inertia_kg_m2;
        Self {
            ctrl,
            plant: StepperPlantTwin::new(
                spec,
                elec_offset_rad,
                phase_invert,
                reflected_load_inertia_kg_m2,
            ),
            step_total: 0,
            latest_edge_cycles: None,
            mcu_cycles_32: 1_000,
            latched_ccr_duties: NEUTRAL_DUTIES_4PWM,
            latched_bridge_enabled: false,
            substep_accum: 0.0,
        }
    }

    /// Execute one `35.0 µs` (`28.571 kHz`) tick given desired instantaneous angular velocity `omega_cmd_rad_s`
    /// (synthesizing exact `16×` `STEP` edges and `144 MHz` edge timestamps within the `35 µs` window).
    pub fn tick_28k57_at_speed(&mut self, pb5_en_low: bool, omega_cmd_rad_s: f32) {
        let cycles_per_tick = (MCU_SYSCLK_HZ as f32 * INNER_LOOP_DT_S) as u32; // 5,040 cycles @ 144 MHz
        let steps_per_rad = (STEP_PULSES_PER_REV as f32) / TAU;
        let delta_steps_f = omega_cmd_rad_s * INNER_LOOP_DT_S * steps_per_rad;
        self.substep_accum += delta_steps_f;

        while self.substep_accum >= 1.0 {
            self.substep_accum -= 1.0;
            self.step_total += 1;
            let frac = 1.0 - (self.substep_accum / delta_steps_f.max(1.0e-6)).clamp(0.0, 1.0);
            let edge_cyc = self
                .mcu_cycles_32
                .wrapping_add(((cycles_per_tick as f32) * frac) as u32);
            self.latest_edge_cycles = Some(edge_cyc);
        }
        while self.substep_accum <= -1.0 {
            self.substep_accum += 1.0;
            self.step_total -= 1;
            let frac = 1.0 - (self.substep_accum / delta_steps_f.min(-1.0e-6)).clamp(0.0, 1.0);
            let edge_cyc = self
                .mcu_cycles_32
                .wrapping_add(((cycles_per_tick as f32) * frac) as u32);
            self.latest_edge_cycles = Some(edge_cyc);
        }

        self.tick_28k57_explicit_steps(pb5_en_low);
        self.mcu_cycles_32 = self.mcu_cycles_32.wrapping_add(cycles_per_tick);
    }

    /// Execute one `35.0 µs` (`28.571 kHz`) tick when `self.step_total` and `self.latest_edge_cycles`
    /// have already been driven externally (e.g. directly from `k2chelper` `stepcompress` `queue_step` pulses!).
    ///
    /// Applies the previously latched `TIM1` shadow-register CCR duties across the current `35 µs`
    /// period *before* sampling sensors and latching the next tick's duties (modeling `TIM1` `OCxPE = 1`
    /// `1.5 * INNER_LOOP_DT_S` hardware PWM latency identically to `SimFocHardwareRig` and `CH32V303`).
    pub fn tick_28k57_explicit_steps(&mut self, pb5_en_low: bool) {
        self.plant
            .advance_pwm_period(self.latched_ccr_duties, self.latched_bridge_enabled);
        let (enc_15b, ia_meas, ib_meas_raw, adc_sat, _, _) =
            self.plant.sample_sensors_with_raw(&self.ctrl.spec);
        let next_duties = self.ctrl.step_28k57_with_adc_sat(
            pb5_en_low,
            enc_15b,
            ia_meas,
            ib_meas_raw,
            adc_sat,
            self.plant.vbus_v,
            self.plant.mcu_temp_c,
            self.step_total,
            self.latest_edge_cycles,
        );
        self.latched_ccr_duties = next_duties;
        self.latched_bridge_enabled = self.ctrl.pb9_bridge_enabled;
    }

    /// True mechanical tracking error (`\theta_{ideal\_cmd} - \theta_{plant}`) in micrometres on pulley.
    pub fn tracking_error_um(&self) -> f32 {
        let step_rad = (self.step_total as f32) * (TAU / (STEP_PULSES_PER_REV as f32));
        let ideal_rad = (self.plant.true_elec_offset_rad / (STEPPER_POLE_PAIRS as f32)) + step_rad;
        let err_rad = ideal_rad - self.plant.theta_mech_rad;
        err_rad * (self.ctrl.spec.pulley_mm_per_rev / TAU) * 1000.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::foc::StallPinMode;
    use crate::math::{abs_f32, max_f32};
    use crate::trace_proto::decode_trace_chunk_frame;

    #[test]
    fn step_edge_pll_reduces_dynamic_tracking_error_vs_legacy_discrete_diff() {
        let run_profile = |use_pll: bool| -> f32 {
            let mut ax = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 0.72, false, 1.2e-5);
            ax.ctrl.use_step_edge_pll = use_pll;
            // Enable settle (5 ms)
            for _ in 0..150 {
                ax.tick_28k57_at_speed(true, 0.0);
            }
            // Trapezoidal accel to `40 rad/s` (`255 mm/s` belt) at `1,600 rad/s^2` (`10,185 mm/s^2`), cruise, decel
            let mut sq_sum = 0.0_f64;
            let mut n = 0usize;
            let total_ticks = 2400; // 84 ms
            for k in 0..total_ticks {
                let t = (k as f32) * INNER_LOOP_DT_S;
                let w_cmd = if t < 0.025 {
                    1600.0 * t
                } else if t < 0.055 {
                    40.0
                } else if t < 0.080 {
                    40.0 - 1600.0 * (t - 0.055)
                } else {
                    0.0
                };
                ax.tick_28k57_at_speed(true, w_cmd);
                let e_um = ax.tracking_error_um() as f64;
                sq_sum += e_um * e_um;
                n += 1;
            }
            assert_eq!(ax.ctrl.error_bits, 0);
            (sq_sum / (n as f64)).sqrt() as f32
        };

        let rms_pll_um = run_profile(true);
        let rms_legacy_um = run_profile(false);
        assert!(
            rms_pll_um < 45.0 && rms_pll_um * 2.2 < rms_legacy_um,
            "expected 144MHz StepEdgePll to cut tracking error >2.2x vs discrete diff: pll={rms_pll_um:.2}um legacy={rms_legacy_um:.2}um"
        );
    }

    #[test]
    fn symmetric_kp300_eliminates_corexy_parasitic_cross_axis_error_vs_stock_100_300() {
        let run_corexy_pure_x = |kp_a: f32, kp_b: f32| -> f32 {
            // CoreXY pure `+X` move: `\Delta A = +\Delta X` (`0x81`), `\Delta B = -\Delta X` (`0x82`),
            // physical toolhead `Y = 0.5 * (-\Delta A - \Delta B)` (must remain `0.000 µm`!).
            let mut motor_a = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 0.45, false, 1.5e-5);
            let mut motor_b = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 1.10, false, 1.5e-5);
            motor_a.ctrl.pos_kp = kp_a;
            motor_b.ctrl.pos_kp = kp_b;

            for _ in 0..120 {
                motor_a.tick_28k57_at_speed(true, 0.0);
                motor_b.tick_28k57_at_speed(true, 0.0);
            }
            let a0 = motor_a.plant.theta_mech_rad;
            let b0 = motor_b.plant.theta_mech_rad;
            let mm_per_rad = 40.0 / TAU;

            let mut peak_y_skew_um = 0.0_f32;
            for k in 0..1800 {
                let t = (k as f32) * INNER_LOOP_DT_S;
                let w_x = if t < 0.020 {
                    2000.0 * t
                } else if t < 0.040 {
                    40.0
                } else {
                    max_f32(0.0, 40.0 - 2000.0 * (t - 0.040))
                };
                motor_a.tick_28k57_at_speed(true, w_x);
                motor_b.tick_28k57_at_speed(true, -w_x);

                let da_mm = (motor_a.plant.theta_mech_rad - a0) * mm_per_rad;
                let db_mm = (motor_b.plant.theta_mech_rad - b0) * mm_per_rad;
                let y_parasitic_um = abs_f32(0.5 * (-da_mm - db_mm)) * 1000.0;
                if y_parasitic_um > peak_y_skew_um {
                    peak_y_skew_um = y_parasitic_um;
                }
            }
            peak_y_skew_um
        };

        let skew_stock_asym_um = run_corexy_pure_x(100.0, 300.0);
        let skew_matched_300_um = run_corexy_pure_x(300.0, 300.0);
        assert!(
            skew_matched_300_um < 1.5 && skew_stock_asym_um > skew_matched_300_um * 2.5,
            "matched Kp=300 must eliminate CoreXY cross-axis skew: matched={skew_matched_300_um:.2}um vs stock_asym={skew_stock_asym_um:.2}um"
        );
    }

    #[test]
    fn high_speed_fwc_torque_clamped_stall_homing_trace_ring_and_zazen_soak_work_end_to_end() {
        // 1. High-speed sprint above `wm_base = 120 rad/s` (`165 rad/s` ~= `525 mm/s` belt) triggers negative-`id` FWC
        let mut hi = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 0.30, false, 1.0e-5);
        hi.ctrl.trace_ring.arm(1, true);
        for _ in 0..100 {
            hi.tick_28k57_at_speed(true, 0.0);
        }
        let mut min_id_ref = 0.0_f32;
        for k in 0..2600 {
            let t = (k as f32) * INNER_LOOP_DT_S;
            let w = clamp_f32(2600.0 * t, 0.0, 165.0);
            hi.tick_28k57_at_speed(true, w);
            if hi.ctrl.id_ref_a < min_id_ref {
                min_id_ref = hi.ctrl.id_ref_a;
            }
        }
        assert_eq!(hi.ctrl.error_bits, 0);
        assert!(min_id_ref < -0.05, "expected negative-id FWC above 120 rad/s, got {min_id_ref}");
        assert!(hi.ctrl.trace_ring.is_complete());
        let mut wire = [0u8; 64];
        let wlen = hi
            .ctrl
            .trace_ring
            .encode_chunk_reply(0x81, 0x00, 0, 7, &mut wire)
            .unwrap();
        assert!(wlen <= 63);
        assert!(decode_trace_chunk_frame(&wire[..wlen]).is_some());

        // 2. Torque-clamped `HomingStall` (`0.70 A`) hits bumper stop, clamps `|iq|`, and asserts `PB3`!
        let mut home = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 0.20, false, 1.0e-5);
        home.ctrl.stall_mode = StallPinMode::HomingStall;
        home.ctrl.stall_current_a = 0.70;
        for _ in 0..100 {
            home.tick_28k57_at_speed(true, 0.0);
        }
        home.plant.bumper_stop_rad = Some(home.plant.theta_mech_rad + 0.08);
        let mut peak_iq_a = 0.0_f32;
        let mut pb3_triggered = false;
        for _ in 0..1500 {
            home.tick_28k57_at_speed(true, 12.0); // ~76 mm/s homing creep
            peak_iq_a = peak_iq_a.max(abs_f32(home.ctrl.iq_fdb_a));
            if home.ctrl.pb3_stall_asserted {
                pb3_triggered = true;
                break;
            }
        }
        assert!(pb3_triggered, "expected PB3 stall output to assert on bumper contact");
        assert!(
            peak_iq_a <= 0.88,
            "torque-clamped homing must bound contact current near 0.70A, got {peak_iq_a:.3}A"
        );
        // Continue pressing past `bumper_stop_rad` so `wm` drives positive then rebounds `wm <= 0`,
        // then retract gently off bumper + freewheel decay!
        home.plant.bumper_stop_rad = Some(home.plant.theta_mech_rad - 0.002);
        home.plant.omega_mech_rad_s = 5.0;
        for _ in 0..40 {
            home.tick_28k57_at_speed(true, 12.0);
        }
        home.plant.omega_mech_rad_s = -2.0;
        for _ in 0..20 {
            home.tick_28k57_at_speed(true, 12.0);
        }
        for _ in 0..1200 {
            home.tick_28k57_at_speed(true, -10.0);
        }
        assert!(!home.ctrl.pb3_stall_asserted);
        for _ in 0..40 {
            home.tick_28k57_at_speed(false, 0.0);
        }

        // 3. `022` (`20 mΩ`) Pancake extruder servo `zazen` idle soak (>1.05 s) & instant wake
        let mut ext = SilServoAxis::new(BoardSpec::EXTRUDER_PANCAKE_022, 0.55, true, 0.8e-5);
        for _ in 0..32_000 {
            // 1.12 seconds @ 28.571 kHz
            ext.tick_28k57_at_speed(true, 0.0);
        }
        assert!(ext.ctrl.zazen_active, "expected zazen idle gain reduction after >1.0s still");
        assert!(abs_f32(ext.tracking_error_um()) < 3.0);
        // Command extrusion motion -> `zazen_active` clears immediately!
        for _ in 0..80 {
            ext.tick_28k57_at_speed(true, 15.0);
        }
        assert!(!ext.ctrl.zazen_active);
        assert_eq!(ext.ctrl.error_bits, 0);
        let (_enc_s, _ia_s, _ib_s) = ext.plant.sample_sensors(&ext.ctrl.spec);
    }

    #[test]
    fn extruder_022_unloaded_bare_rotor_with_encoder_latency_holds_silently() {
        let mut ext = SilServoAxis::new(BoardSpec::EXTRUDER_PANCAKE_022, 0.55, true, 0.0);
        let (init_enc, _, _) = ext.plant.sample_sensors(&ext.ctrl.spec);
        // 4-tick (140 us) MT6826S encoder pipeline delay ring
        let mut enc_pipe = [init_enc; 4];
        let mut pipe_idx = 0usize;
        let cycles_per_tick = (MCU_SYSCLK_HZ as f32 * INNER_LOOP_DT_S) as u32;
        let steps_per_rad = (STEP_PULSES_PER_REV as f32) / TAU;
        let mut accum = 0.0_f32;
        let mut moved_rad = 0.0_f32;

        let step_once = |ext: &mut SilServoAxis,
                         enc_pipe: &mut [u16; 4],
                         pipe_idx: &mut usize,
                         accum: &mut f32,
                         w_cmd: f32| {
            let delta = w_cmd * INNER_LOOP_DT_S * steps_per_rad;
            *accum += delta;
            while *accum >= 1.0 {
                *accum -= 1.0;
                ext.step_total += 1;
                ext.latest_edge_cycles = Some(ext.mcu_cycles_32);
            }
            while *accum <= -1.0 {
                *accum += 1.0;
                ext.step_total -= 1;
                ext.latest_edge_cycles = Some(ext.mcu_cycles_32);
            }
            let (enc_now, ia_meas, ib_meas_raw, adc_sat, _, _) =
                ext.plant.sample_sensors_with_raw(&ext.ctrl.spec);
            let enc_delayed = enc_pipe[*pipe_idx];
            enc_pipe[*pipe_idx] = enc_now;
            *pipe_idx = (*pipe_idx + 1) % enc_pipe.len();
            let duties = ext.ctrl.step_28k57_with_adc_sat(
                true,
                enc_delayed,
                ia_meas,
                ib_meas_raw,
                adc_sat,
                ext.plant.vbus_v,
                ext.plant.mcu_temp_c,
                ext.step_total,
                ext.latest_edge_cycles,
            );
            ext.plant
                .advance_pwm_period(duties, ext.ctrl.pb9_bridge_enabled);
            ext.mcu_cycles_32 = ext.mcu_cycles_32.wrapping_add(cycles_per_tick);
        };

        // Command ~1 mm (-0.91 rad) at -4.5 rad/s (~0.202 s)
        while moved_rad < 0.91 {
            step_once(&mut ext, &mut enc_pipe, &mut pipe_idx, &mut accum, -4.5);
            moved_rad += 4.5 * INNER_LOOP_DT_S;
        }

        // Hold stationary for 1.4 s (40,000 ticks) and measure peak metrics over final 0.5 s
        let mut peak_iq = 0.0_f32;
        let mut peak_spd = 0.0_f32;
        let mut peak_err_um = 0.0_f32;
        for k in 0..40_000u32 {
            step_once(&mut ext, &mut enc_pipe, &mut pipe_idx, &mut accum, 0.0);
            if k >= 40_000 - 14_286 {
                peak_iq = max_f32(peak_iq, abs_f32(ext.ctrl.iq_fdb_a));
                peak_spd = max_f32(peak_spd, abs_f32(ext.ctrl.spd_fdb_rad_s));
                peak_err_um = max_f32(peak_err_um, abs_f32(ext.tracking_error_um()));
            }
        }
        assert_eq!(ext.ctrl.error_bits, 0);
        assert!(
            ext.ctrl.zazen_active,
            "expected zazen active after 1.2s hold (iq={peak_iq:.4}A spd={peak_spd:.3}rad/s err={peak_err_um:.2}um final_iq={:.4}A final_spd={:.3} final_err={:.2}um)",
            ext.ctrl.iq_fdb_a,
            ext.ctrl.spd_fdb_rad_s,
            ext.tracking_error_um()
        );
        assert!(peak_iq < 0.10, "bare-rotor peak |iq|={peak_iq:.4}A >= 0.10A");
        assert!(peak_spd < 1.0, "bare-rotor peak |spd|={peak_spd:.3}rad/s >= 1.0rad/s");
        assert!(peak_err_um < 5.0, "bare-rotor peak |err|={peak_err_um:.2}um >= 5.0um");
    }

    #[test]
    fn axis_023_leadscrew_z_with_encoder_latency_and_ws4000_holds_silently() {
        let mut z_spec = BoardSpec::NEMA17_AXIS_023;
        z_spec.r_phase_ohm = 2.95; // ~3.35 Ohm loop like live K2 Plus Z/Z1 leadscrew motors
        let mut z = SilServoAxis::new(z_spec, 0.40, false, 3.0e-6);
        z.ctrl.pos_kp = 100.0;
        z.ctrl.spd_kp = 0.035;
        z.ctrl.spd_ki = 2.0;
        z.ctrl.leso.wp_rad_s = 4000.0;
        z.ctrl.leso.ws_rad_s = 4000.0;
        z.ctrl.set_measured_loop_r_ohm(3.35);
        z.plant.external_load_torque_nm = -0.008; // slight gravity bias

        let (init_enc, _, _) = z.plant.sample_sensors(&z.ctrl.spec);
        let mut enc_pipe = [init_enc; 4];
        let mut pipe_idx = 0usize;
        let cycles_per_tick = (MCU_SYSCLK_HZ as f32 * INNER_LOOP_DT_S) as u32;
        let steps_per_rad = (STEP_PULSES_PER_REV as f32) / TAU;
        let mut accum = 0.0_f32;
        let mut moved_rad = 0.0_f32;

        let step_once = |ax: &mut SilServoAxis,
                         enc_pipe: &mut [u16; 4],
                         pipe_idx: &mut usize,
                         accum: &mut f32,
                         w_cmd: f32| {
            let delta = w_cmd * INNER_LOOP_DT_S * steps_per_rad;
            *accum += delta;
            while *accum >= 1.0 {
                *accum -= 1.0;
                ax.step_total += 1;
                ax.latest_edge_cycles = Some(ax.mcu_cycles_32);
            }
            while *accum <= -1.0 {
                *accum += 1.0;
                ax.step_total -= 1;
                ax.latest_edge_cycles = Some(ax.mcu_cycles_32);
            }
            let (enc_now, ia_meas, ib_meas_raw, adc_sat, _, _) =
                ax.plant.sample_sensors_with_raw(&ax.ctrl.spec);
            let enc_delayed = enc_pipe[*pipe_idx];
            enc_pipe[*pipe_idx] = enc_now;
            *pipe_idx = (*pipe_idx + 1) % enc_pipe.len();
            let duties = ax.ctrl.step_28k57_with_adc_sat(
                true,
                enc_delayed,
                ia_meas,
                ib_meas_raw,
                adc_sat,
                ax.plant.vbus_v,
                ax.plant.mcu_temp_c,
                ax.step_total,
                ax.latest_edge_cycles,
            );
            ax.plant
                .advance_pwm_period(duties, ax.ctrl.pb9_bridge_enabled);
            ax.mcu_cycles_32 = ax.mcu_cycles_32.wrapping_add(cycles_per_tick);
        };

        // Command -2 mm upward lift (-1.57 rad at -8.0 rad/s)
        while moved_rad < 1.57 {
            step_once(&mut z, &mut enc_pipe, &mut pipe_idx, &mut accum, -8.0);
            moved_rad += 8.0 * INNER_LOOP_DT_S;
        }
        // Check standstill settling before AND after zazen (1.4 s hold)
        let mut peak_spd_post = 0.0_f32;
        for k in 0..40_000u32 {
            step_once(&mut z, &mut enc_pipe, &mut pipe_idx, &mut accum, 0.0);
            if k >= 10_000 {
                peak_spd_post = max_f32(peak_spd_post, abs_f32(z.ctrl.spd_fdb_rad_s));
            }
        }
        assert_eq!(z.ctrl.error_bits, 0);
        assert!(z.ctrl.zazen_active);
        assert!(peak_spd_post < 1.0, "Z standstill oscillation spd={peak_spd_post:.3} rad/s");
    }

    #[test]
    fn axis_023_corexy_kp300_with_encoder_latency_and_high_probed_r_holds_silently() {
        // Reproduces live K2 Plus X/Y (`pos_kp=300`, `ws=3200`, `r_loop` probed `3.98 Ω` on `0.78 Ω`
        // motor + `140 us` MT6826S SPI delay): must settle silently into `zazen=on` with zero `223 Hz` limit cycle!
        let mut x = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 2.84, false, 18.0e-6);
        x.ctrl.pos_kp = 300.0;
        x.ctrl.leso.wp_rad_s = 3200.0;
        x.ctrl.leso.ws_rad_s = 3200.0;
        x.ctrl.set_measured_loop_r_ohm(3.98);

        let (init_enc, _, _) = x.plant.sample_sensors(&x.ctrl.spec);
        let mut enc_pipe = [init_enc; 4];
        let mut pipe_idx = 0usize;
        let cycles_per_tick = (MCU_SYSCLK_HZ as f32 * INNER_LOOP_DT_S) as u32;
        let steps_per_rad = (STEP_PULSES_PER_REV as f32) / TAU;
        let mut accum = 0.0_f32;
        let mut moved_rad = 0.0_f32;

        let step_once = |ax: &mut SilServoAxis,
                         enc_pipe: &mut [u16; 4],
                         pipe_idx: &mut usize,
                         accum: &mut f32,
                         w_cmd: f32| {
            let delta = w_cmd * INNER_LOOP_DT_S * steps_per_rad;
            *accum += delta;
            while *accum >= 1.0 {
                *accum -= 1.0;
                ax.step_total += 1;
                ax.latest_edge_cycles = Some(ax.mcu_cycles_32);
            }
            while *accum <= -1.0 {
                *accum += 1.0;
                ax.step_total -= 1;
                ax.latest_edge_cycles = Some(ax.mcu_cycles_32);
            }
            let (enc_now, ia_meas, ib_meas_raw, adc_sat, _, _) =
                ax.plant.sample_sensors_with_raw(&ax.ctrl.spec);
            let enc_delayed = enc_pipe[*pipe_idx];
            enc_pipe[*pipe_idx] = enc_now;
            *pipe_idx = (*pipe_idx + 1) % enc_pipe.len();
            let duties = ax.ctrl.step_28k57_with_adc_sat(
                true,
                enc_delayed,
                ia_meas,
                ib_meas_raw,
                adc_sat,
                ax.plant.vbus_v,
                ax.plant.mcu_temp_c,
                ax.step_total,
                ax.latest_edge_cycles,
            );
            ax.plant
                .advance_pwm_period(duties, ax.ctrl.pb9_bridge_enabled);
            ax.mcu_cycles_32 = ax.mcu_cycles_32.wrapping_add(cycles_per_tick);
        };

        while moved_rad < 0.5 {
            step_once(&mut x, &mut enc_pipe, &mut pipe_idx, &mut accum, 6.0);
            moved_rad += 6.0 * INNER_LOOP_DT_S;
        }
        let mut peak_spd_post = 0.0_f32;
        let mut peak_err_um = 0.0_f32;
        for k in 0..40_000u32 {
            step_once(&mut x, &mut enc_pipe, &mut pipe_idx, &mut accum, 0.0);
            if k >= 10_000 {
                peak_spd_post = max_f32(peak_spd_post, abs_f32(x.ctrl.spd_fdb_rad_s));
                peak_err_um = max_f32(peak_err_um, abs_f32(x.tracking_error_um()));
            }
        }
        assert_eq!(x.ctrl.error_bits, 0);
        assert!(x.ctrl.zazen_active, "CoreXY X failed to settle into zazen (spd={peak_spd_post:.3} err={peak_err_um:.2}um)");
        assert!(peak_spd_post < 1.0, "CoreXY X standstill oscillation spd={peak_spd_post:.3} rad/s");
        assert!(peak_err_um < 5.0, "CoreXY X standstill error={peak_err_um:.2} um");
    }

    #[test]
    fn polled_tim3_window_observer_and_b0k_inertia_tighten_250_and_800_sprints() {
        // Exercises the exact CH32V303 hardware path (`latest_edge_cycles = None`, `TIM1` 1-tick
        // `OCxPE` preload, `b0k`-matched CoreXY gantry inertia `J_total = 18.8e-6 kg*m^2`) across
        // both `250 mm/s @ 10k` printing (plus worst-case non-integer step-beat cruise ripple) and
        // `800 mm/s` (`1,131 mm/s` belt) FWC diagonal sprints!
        let run_polled_sprint = |v_rad_s: f32, a_rad_s2: f32, cruise_s: f32| -> (f32, f32, usize, u32) {
            let load_j = 12.0e-6;
            let mut ax = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 1.12, false, load_j);
            let b0k = ax.ctrl.spec.rotor_inertia_kg_m2 / (ax.ctrl.spec.rotor_inertia_kg_m2 + load_j);
            ax.ctrl.leso.b0_rad_s2_per_a *= b0k;
            ax.ctrl.ffd_total_inertia_kg_m2 = ax.ctrl.spec.rotor_inertia_kg_m2 / b0k;

            for _ in 0..150 {
                ax.latest_edge_cycles = None;
                ax.tick_28k57_explicit_steps(true);
            }
            let t_ramp = v_rad_s / a_rad_s2;
            let total_s = 2.0 * t_ramp + cruise_s + 0.040;
            let total_ticks = (total_s / INNER_LOOP_DT_S) as usize;
            let steps_per_rad = (STEP_PULSES_PER_REV as f32) / TAU;
            let mut accum = 0.0_f32;
            let mut sq_sum = 0.0_f64;
            let mut peak_um = 0.0_f32;
            let mut fwc_ticks = 0usize;
            for k in 0..total_ticks {
                let t = (k as f32) * INNER_LOOP_DT_S;
                let w_cmd = if t < t_ramp {
                    a_rad_s2 * t
                } else if t < t_ramp + cruise_s {
                    v_rad_s
                } else if t < 2.0 * t_ramp + cruise_s {
                    v_rad_s - a_rad_s2 * (t - t_ramp - cruise_s)
                } else {
                    0.0
                };
                accum += w_cmd * INNER_LOOP_DT_S * steps_per_rad;
                while accum >= 1.0 {
                    accum -= 1.0;
                    ax.step_total += 1;
                }
                while accum <= -1.0 {
                    accum += 1.0;
                    ax.step_total -= 1;
                }
                ax.latest_edge_cycles = None;
                ax.tick_28k57_explicit_steps(true);
                let e_um = ax.tracking_error_um();
                sq_sum += (e_um as f64) * (e_um as f64);
                peak_um = max_f32(peak_um, abs_f32(e_um));
                if ax.ctrl.id_ref_a < -0.02 {
                    fwc_ticks += 1;
                }
            }
            let rms_um = (sq_sum / (total_ticks as f64)).sqrt() as f32;
            (rms_um, peak_um, fwc_ticks, ax.ctrl.error_bits)
        };

        // 1. `250 mm/s @ 10,000 mm/s^2` (`39.27 rad/s @ 1,571 rad/s^2`): `< 32 µm` RMS!
        let (rms_250, peak_250, _, err_250) = run_polled_sprint(39.27, 1571.0, 0.045);
        assert_eq!(err_250, 0);
        assert!(
            rms_250 < 32.0 && peak_250 < 95.0,
            "250 mm/s polled 4-tick window + b0k inertia tracking regressed: rms={rms_250:.2}um peak={peak_250:.2}um"
        );

        // 2. `800 mm/s` `45°` diagonal (`1,131 mm/s` belt = `177.7 rad/s`, `3,500 rad/s^2`): `< 95 µm` RMS + FWC active!
        let (rms_800, peak_800, fwc_800, err_800) = run_polled_sprint(177.7, 3500.0, 0.055);
        assert_eq!(err_800, 0);
        assert!(fwc_800 > 500, "expected active negative-id FWC at 177.7 rad/s, got {fwc_800}");
        assert!(
            rms_800 < 95.0 && peak_800 < 210.0,
            "800 mm/s diagonal polled 4-tick window + FWC tracking regressed: rms={rms_800:.2}um peak={peak_800:.2}um"
        );

        // 3. Guard against `1,428.6 Hz` quantization hammer at `250 mm/s` (`2.80 steps/tick`)
        let load_j = 12.0e-6;
        let mut ax = SilServoAxis::new(BoardSpec::NEMA17_AXIS_023, 1.12, false, load_j);
        let b0k = ax.ctrl.spec.rotor_inertia_kg_m2 / (ax.ctrl.spec.rotor_inertia_kg_m2 + load_j);
        ax.ctrl.leso.b0_rad_s2_per_a *= b0k;
        ax.ctrl.ffd_total_inertia_kg_m2 = ax.ctrl.spec.rotor_inertia_kg_m2 / b0k;
        for _ in 0..150 {
            ax.latest_edge_cycles = None;
            ax.tick_28k57_explicit_steps(true);
        }
        let spr = (STEP_PULSES_PER_REV as f32) / TAU;
        let mut acc = 0.0_f32;
        let (mut vmin, mut vmax) = (1.0_f32, 0.0_f32);
        for k in 0..2500 {
            let t = (k as f32) * INNER_LOOP_DT_S;
            let wc = if t < 0.025 { 1571.0 * t } else { 39.27 };
            acc += wc * INNER_LOOP_DT_S * spr;
            while acc >= 1.0 {
                acc -= 1.0;
                ax.step_total += 1;
            }
            ax.latest_edge_cycles = None;
            ax.tick_28k57_explicit_steps(true);
            if k >= 1600 {
                vmin = vmin.min(ax.ctrl.v_utilization);
                vmax = vmax.max(ax.ctrl.v_utilization);
            }
        }
        let dv_pct = (vmax - vmin) * 100.0;
        assert!(dv_pct < 6.0, "250 mm/s cruise voltage ripple too high: {dv_pct:.2}%");
    }
}
