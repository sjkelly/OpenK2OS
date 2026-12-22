//! Native Zero-CFFI Motion, Kinematics (`CoreXY` / `ShapedCoreXY` / `Cartesian`),
//! 7-Segment Constant-Jerk S-Curve (`k2fast`), `TrapQ` & `StepperSyncMgr` (`k2chelper`),
//! `Extruder` (`pressure_advance`), `BedMesh`, `ExcludeObject`, `GcodeArcs`,
//! `FirmwareRetraction`, `ForceMove`, Multi-MCU `Homing` (`trdispatch` + `force_stop_homing`),
//! `ZTilt` (`Z_TILT_APPLY_SAVED`), and `ScrewsTiltAdjust`.

use std::collections::{BTreeMap, BTreeSet};
use std::ffi::{c_char, c_void, CString};
use std::fs::{self, File};
use std::io::Write;
use std::ops::{Deref, DerefMut};
use std::path::{Path, PathBuf};
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::{Duration, Instant};

use k2chelper::{
    cartesian_stepper_alloc, corexy_stepper_alloc, corexz_stepper_alloc, delta_stepper_alloc,
    extruder_set_pressure_advance, extruder_set_pressure_advance_nl, extruder_set_shaper_params,
    extruder_set_time_offset, extruder_set_viscoelastic_params, extruder_stepper_alloc,
    extruder_stepper_free, get_monotonic,
    input_shaper_alloc, input_shaper_set_shaper_params, input_shaper_set_sk,
    itersolve_calc_position_from_coord, itersolve_get_commanded_pos,
    itersolve_get_gen_steps_post_active, itersolve_get_gen_steps_pre_active,
    itersolve_is_active_axis, itersolve_set_position, itersolve_set_trapq, stepcompress_extract_old,
    stepcompress_fill, stepcompress_find_past_position, stepcompress_reset,
    stepcompress_set_invert_sdir, stepcompress_set_last_position, steppersync_alloc_syncemitter,
    steppersync_get_command_queue, steppersync_set_time, steppersync_setup_movequeue,
    steppersyncmgr_alloc,
    steppersyncmgr_alloc_steppersync, steppersyncmgr_free, steppersyncmgr_gen_steps,
    syncemitter_get_stepcompress, syncemitter_queue_msg, syncemitter_set_stepper_kinematics,
    trapq_alloc, trapq_append, trapq_append_segs, trapq_finalize_moves, trapq_free,
    trapq_has_retract_or_burst_x, trapq_integrate_axis_x, trapq_set_position, trdispatch_alloc,
    trdispatch_mcu_alloc,
    trdispatch_mcu_setup, trdispatch_start, trdispatch_stop, MoveSeg, PullHistorySteps,
    StepCompress, StepperKinematics, StepperSync, StepperSyncMgr, SyncEmitter, TrDispatch,
    TrDispatchMcu, TrapQ,
};
use k2fast::arcs::{k2fast_plan_arc, K2FAST_ARC_PLANE_XY, K2FAST_ARC_PLANE_XZ, K2FAST_ARC_PLANE_YZ};
use k2fast::engine::{
    k2fast_engine_configure, k2fast_engine_create, k2fast_engine_destroy,
    k2fast_engine_flow_cap_stats, k2fast_engine_flush_to_trapq,
    k2fast_engine_foc_envelope_stats, k2fast_engine_get_flow_droop,
    k2fast_engine_get_state, k2fast_engine_pending_ring_flow_mm, k2fast_engine_pending_ring_time,
    k2fast_engine_process_block, k2fast_engine_push_gcode_move, k2fast_engine_push_toolhead_move,
    k2fast_engine_reset_flow_cap_stats, k2fast_engine_reset_queue, k2fast_engine_set_flow_droop,
    k2fast_engine_set_flush_time, k2fast_engine_set_foc_envelope, k2fast_engine_set_mesh,
    k2fast_engine_set_objects, k2fast_engine_set_state, k2fast_engine_set_z_taper,
    K2FastBlockResult, K2FastEngine,
    K2FastEngineConfig, K2FastSyncState, K2TrapqSeg, TrapqAppendFn, TrapqAppendSegsFn,
    K2FAST_LOOKAHEAD_FLUSH_TIME, K2FAST_MODAL_ALL,
};
use k2fast::mesh::{
    k2fast_mesh_interpolate_bicubic, k2fast_mesh_interpolate_lagrange, mesh_calc_z_slice,
};
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};

use crate::clocksync::{McuClockSync, CLOCK_POLL_INTERVAL};
use crate::mcu::{Mcu, McuDigitalOut, McuError, PinParams};

pub const MIN_BOTH_EDGE_DURATION: f64 = 0.000_000_500;
pub const MIN_OPTIMIZED_BOTH_EDGE_DURATION: f64 = 0.000_000_150;
pub const MAX_STEPCOMPRESS_ERROR: f64 = 0.000_025;
pub const DEFAULT_STEP_PULSE_DURATION: f64 = 0.000_002;

pub const BUFFER_TIME_LOW: f64 = 1.0;
pub const BUFFER_TIME_HIGH: f64 = 2.0;
pub const BUFFER_TIME_START: f64 = 0.250;
pub const BGFLUSH_LOW_TIME: f64 = 0.200;
pub const BGFLUSH_HIGH_TIME: f64 = 0.400;
pub const BGFLUSH_SG_LOW_TIME: f64 = 0.450;
pub const BGFLUSH_SG_HIGH_TIME: f64 = 0.700;
pub const MOVE_HISTORY_EXPIRE: f64 = 30.0;
pub const SDS_CHECK_TIME: f64 = 0.001;
pub const DRIP_SEGMENT_TIME: f64 = 0.050;
pub const DRIP_TIME: f64 = 0.100;

pub const HOMING_START_DELAY: f64 = 0.001;
pub const ENDSTOP_SAMPLE_TIME: f64 = 0.000_015;
pub const ENDSTOP_SAMPLE_COUNT: u32 = 4;
pub const TRSYNC_REPORT_TIME: f64 = 0.0075;
pub const TRSYNC_TIMEOUT: f64 = 0.025;
pub const TRSYNC_SINGLE_MCU_TIMEOUT: f64 = 0.250;
pub const TRSYNC_REASON_ENDSTOP_HIT: u32 = 1;
pub const TRSYNC_REASON_COMMS_TIMEOUT: u32 = 2;
pub const TRSYNC_REASON_HOST_REQUEST: u32 = 3;
pub const TRSYNC_REASON_PAST_END_TIME: u32 = 4;

// Direct zero-CFFI Rust trampolines passed into `K2FastEngineConfig`
unsafe extern "C" fn native_trapq_append(
    tq: *mut c_void,
    print_time: f64,
    accel_t: f64,
    cruise_t: f64,
    decel_t: f64,
    start_pos_x: f64,
    start_pos_y: f64,
    start_pos_z: f64,
    axes_r_x: f64,
    axes_r_y: f64,
    axes_r_z: f64,
    start_v: f64,
    cruise_v: f64,
    accel: f64,
) {
    trapq_append(
        tq as *mut TrapQ,
        print_time,
        accel_t,
        cruise_t,
        decel_t,
        start_pos_x,
        start_pos_y,
        start_pos_z,
        axes_r_x,
        axes_r_y,
        axes_r_z,
        start_v,
        cruise_v,
        accel,
    );
}

static RECORD_TRAPQ_SEGS: AtomicBool = AtomicBool::new(false);

fn recorded_trapq_map() -> &'static Mutex<FxHashMap<usize, Vec<K2TrapqSeg>>> {
    static MAP: OnceLock<Mutex<FxHashMap<usize, Vec<K2TrapqSeg>>>> = OnceLock::new();
    MAP.get_or_init(|| Mutex::new(FxHashMap::default()))
}

unsafe extern "C" fn native_trapq_append_segs(
    tq: *mut c_void,
    segs: *const K2TrapqSeg,
    count: i32,
) {
    if RECORD_TRAPQ_SEGS.load(Ordering::Relaxed) && !tq.is_null() && !segs.is_null() && count > 0 {
        let slice = std::slice::from_raw_parts(segs, count as usize);
        if let Some(vec) = recorded_trapq_map().lock().unwrap().get_mut(&(tq as usize)) {
            vec.extend_from_slice(slice);
        }
    }
    trapq_append_segs(tq as *mut TrapQ, segs as *const MoveSeg, count);
}

// ============================================================================
// Input Shaper Pulse Synthesis (`klippy/extras/shaper_defs.py`)
// ============================================================================

pub const DEFAULT_SHAPER_DAMPING_RATIO: f64 = 0.1;
pub const SHAPER_VIBRATION_REDUCTION: f64 = 20.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShaperType {
    None,
    Zv,
    Mzv,
    Zvd,
    Ei,
    TwoHumpEi,
    ThreeHumpEi,
}

impl ShaperType {
    pub fn parse(s: &str) -> Result<Self, McuError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "" | "none" | "0" => Ok(Self::None),
            "zv" => Ok(Self::Zv),
            "mzv" => Ok(Self::Mzv),
            "zvd" => Ok(Self::Zvd),
            "ei" => Ok(Self::Ei),
            "2hump_ei" => Ok(Self::TwoHumpEi),
            "3hump_ei" => Ok(Self::ThreeHumpEi),
            other => Err(McuError::ConfigError(format!(
                "Unknown input shaper type '{other}'"
            ))),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Zv => "zv",
            Self::Mzv => "mzv",
            Self::Zvd => "zvd",
            Self::Ei => "ei",
            Self::TwoHumpEi => "2hump_ei",
            Self::ThreeHumpEi => "3hump_ei",
        }
    }

    /// Compute `(A, T)` impulse weights and delays matching `shaper_defs.py`.
    pub fn compute_pulses(self, freq: f64, damping_ratio: f64) -> (Vec<f64>, Vec<f64>) {
        if self == Self::None || freq <= 0.0 || !(0.0..1.0).contains(&damping_ratio) {
            return (Vec::new(), Vec::new());
        }
        let dr = damping_ratio;
        let df = (1.0 - dr * dr).sqrt();
        let pi = std::f64::consts::PI;

        match self {
            Self::None => (Vec::new(), Vec::new()),
            Self::Zv => {
                let k = (-dr * pi / df).exp();
                let t_d = 1.0 / (freq * df);
                (vec![1.0, k], vec![0.0, 0.5 * t_d])
            }
            Self::Zvd => {
                let k = (-dr * pi / df).exp();
                let t_d = 1.0 / (freq * df);
                (vec![1.0, 2.0 * k, k * k], vec![0.0, 0.5 * t_d, t_d])
            }
            Self::Mzv => {
                // Exact 3-impulse MZV (`t = 0.75`, `shaper_defs.py:get_mzv_shaper`)
                let k = (-0.75 * dr * pi / df).exp();
                let t_d = 1.0 / (freq * df);
                let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
                let a0 = (1.0 - inv_sqrt2) / (2.0 - std::f64::consts::SQRT_2 + std::f64::consts::SQRT_2 - 1.0);
                // Normalized base weights: a0 = (2 - sqrt(2))/2 = 1 - 1/sqrt(2), a1 = sqrt(2) - 1, a2 = a0
                let w0 = 1.0 - inv_sqrt2;
                let w1 = std::f64::consts::SQRT_2 - 1.0;
                let _ = a0;
                (
                    vec![w0, w1 * k, w0 * k * k],
                    vec![0.0, 0.375 * t_d, 0.75 * t_d],
                )
            }
            Self::Ei => {
                let v_tol = 1.0 / SHAPER_VIBRATION_REDUCTION;
                let t_d = 1.0 / (freq * df);
                let a1 = (0.24968 + 0.24961 * v_tol)
                    + ((0.80008 + 1.23328 * v_tol) + (0.49599 + 3.17316 * v_tol) * dr) * dr;
                let a3 = (0.25149 + 0.21474 * v_tol)
                    + ((-0.83249 + 1.41498 * v_tol) + (0.85181 - 4.90094 * v_tol) * dr) * dr;
                let a2 = 1.0 - a1 - a3;
                let t2 = 0.4999
                    + (((0.46159 + 8.57843 * v_tol) * v_tol)
                        + (((4.26169 - 108.644 * v_tol) * v_tol)
                            + ((1.75601 + 336.989 * v_tol) * v_tol) * dr)
                            * dr)
                        * dr;
                (vec![a1, a2, a3], vec![0.0, t2 * t_d, t_d])
            }
            Self::TwoHumpEi => {
                let t = [
                    [0.0, 0.0, 0.0, 0.0],
                    [0.49890, 0.16270, -0.54262, 6.16180],
                    [0.99748, 0.18382, -1.58270, 8.17120],
                    [1.49920, -0.09297, -0.28338, 1.85710],
                ];
                let a = [
                    [0.16054, 0.76699, 2.26560, -1.22750],
                    [0.33911, 0.45081, -2.58080, 1.73650],
                    [0.34089, -0.61533, -0.68765, 0.42261],
                    [0.15997, -0.60246, 1.00280, -0.93145],
                ];
                expand_ei_shaper(freq, dr, &t, &a)
            }
            Self::ThreeHumpEi => {
                let t = [
                    [0.0, 0.0, 0.0, 0.0],
                    [0.49974, 0.23834, 0.44559, 12.4720],
                    [0.99849, 0.29808, -2.36460, 23.3990],
                    [1.49870, 0.10306, -2.01390, 17.0320],
                    [1.99960, -0.28231, 0.61536, 5.40450],
                ];
                let a = [
                    [0.11275, 0.76632, 3.29160, -1.44380],
                    [0.23698, 0.61164, -2.57850, 4.85220],
                    [0.30008, -0.19062, -2.14560, 0.13744],
                    [0.23775, -0.73297, 0.46885, -2.08650],
                    [0.11244, -0.45439, 0.96382, -1.46000],
                ];
                expand_ei_shaper(freq, dr, &t, &a)
            }
        }
    }
}

fn expand_ei_shaper(
    freq: f64,
    dr: f64,
    t: &[[f64; 4]],
    a: &[[f64; 4]],
) -> (Vec<f64>, Vec<f64>) {
    let tau = 1.0 / freq;
    let mut out_a = Vec::with_capacity(a.len());
    let mut out_t = Vec::with_capacity(t.len());
    for i in 0..a.len() {
        let mut u = t[i][3];
        let mut v = a[i][3];
        for j in (0..3).rev() {
            u = u * dr + t[i][j];
            v = v * dr + a[i][j];
        }
        out_a.push(v);
        out_t.push(u * tau);
    }
    (out_a, out_t)
}

#[derive(Debug, Clone, Copy)]
pub struct AxisShaperParams {
    pub shaper_type: ShaperType,
    pub freq: f64,
    pub damping_ratio: f64,
}

impl Default for AxisShaperParams {
    fn default() -> Self {
        Self {
            shaper_type: ShaperType::None,
            freq: 0.0,
            damping_ratio: DEFAULT_SHAPER_DAMPING_RATIO,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct InputShaperConfig {
    pub x: AxisShaperParams,
    pub y: AxisShaperParams,
}

// ============================================================================
// Steppers (`klippy/stepper.py`) & `StepperEnable` (`extras/stepper_enable.py`)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StepperKinSpec {
    Cartesian(u8), // b'x', b'y', b'z'
    CoreXY(u8),    // b'+', b'-'
    CoreXZ(u8),    // b'+', b'-'
    Delta {
        arm2: f64,
        tower_x: f64,
        tower_y: f64,
    },
    Extruder,
}

#[derive(Debug, Clone)]
pub struct StepperConfig {
    pub name: String,
    pub step_pin: PinParams,
    pub dir_pin: PinParams,
    pub rotation_distance: f64,
    pub microsteps: u32,
    pub full_steps_per_rotation: u32,
    pub gear_ratio: Option<(f64, f64)>,
    pub step_pulse_duration: Option<f64>,
    pub position_min: f64,
    pub position_max: f64,
    pub position_endstop: f64,
    pub homing_speed: f64,
    pub second_homing_speed: f64,
    pub homing_retract_dist: f64,
    pub homing_retract_speed: f64,
    pub homing_positive_dir: bool,
    /// Request "step on both edges" (`MCU_stepper.setup_default_pulse_duration(.., True)`, set by
    /// TMC drivers in upstream Klipper). Defaults to `false`; honoured only when the MCU supports it
    /// and the step pulse duration is short enough (`klippy/stepper.py:_build_config`).
    pub req_step_both_edge: bool,
}

impl StepperConfig {
    pub fn steps_per_rotation(&self) -> f64 {
        let base = (self.microsteps.max(1) as f64) * (self.full_steps_per_rotation.max(1) as f64);
        if let Some((num, den)) = self.gear_ratio {
            if num > 0.0 && den > 0.0 {
                return base * (num / den);
            }
        }
        base
    }

    pub fn step_dist(&self) -> f64 {
        self.rotation_distance / self.steps_per_rotation()
    }
}

pub struct McuStepper {
    pub name: String,
    pub mcu: Arc<Mcu>,
    pub oid: u32,
    pub step_pin: String,
    pub dir_pin: String,
    pub invert_step: bool,
    pub invert_dir: bool,
    pub orig_invert_dir: bool,
    pub rotation_distance: f64,
    pub steps_per_rotation: f64,
    pub step_dist: f64,
    pub step_pulse_duration: Option<f64>,
    pub kin_spec: StepperKinSpec,
    pub mcu_position_offset: f64,
    syncemitter: *mut SyncEmitter,
    steppersync: *mut StepperSync,
    stepcompress: *mut StepCompress,
    base_sk: *mut StepperKinematics,
    shaper_sk: *mut StepperKinematics,
    active_sk: *mut StepperKinematics,
    attached_trapq: *mut TrapQ,
    reset_cmd_tag: Arc<Mutex<i32>>,
}

// SAFETY: `McuStepper` pointers are owned and mutated solely through `&mut Toolhead`.
unsafe impl Send for McuStepper {}

impl McuStepper {
    pub(crate) unsafe fn new_attached(
        cfg: &StepperConfig,
        mcu: Arc<Mcu>,
        ss: *mut StepperSync,
        kin_spec: StepperKinSpec,
        trapq: *mut TrapQ,
    ) -> Result<Self, McuError> {
        if cfg.step_pin.chip_name != cfg.dir_pin.chip_name {
            return Err(McuError::ConfigError(format!(
                "Stepper '{}' dir_pin must be on same MCU as step_pin",
                cfg.name
            )));
        }
        let oid = mcu.create_oid();
        let c_name = CString::new(cfg.name.as_str())
            .map_err(|_| McuError::ConfigError("invalid stepper name".into()))?;
        let se = steppersync_alloc_syncemitter(ss, c_name.as_ptr(), 1);
        if se.is_null() {
            return Err(McuError::ConfigError(format!(
                "Failed allocating SyncEmitter for '{}'",
                cfg.name
            )));
        }
        let sc = syncemitter_get_stepcompress(se);
        stepcompress_set_invert_sdir(sc, cfg.dir_pin.invert as u32);

        let base_sk = match kin_spec {
            StepperKinSpec::Cartesian(ax) => cartesian_stepper_alloc(ax as c_char),
            StepperKinSpec::CoreXY(sign) => corexy_stepper_alloc(sign as c_char),
            StepperKinSpec::CoreXZ(sign) => corexz_stepper_alloc(sign as c_char),
            StepperKinSpec::Delta {
                arm2,
                tower_x,
                tower_y,
            } => delta_stepper_alloc(arm2, tower_x, tower_y),
            StepperKinSpec::Extruder => extruder_stepper_alloc(),
        };
        if base_sk.is_null() {
            return Err(McuError::ConfigError(format!(
                "Failed allocating StepperKinematics for '{}'",
                cfg.name
            )));
        }

        // Wrap XY-capable steppers in `InputShaper` kinematics so `SET_INPUT_SHAPER`
        // toggles shaper pulses in-place without pointer swaps.
        let shaper_sk = if !matches!(kin_spec, StepperKinSpec::Extruder) {
            let is = input_shaper_alloc();
            if !is.is_null() && input_shaper_set_sk(is, base_sk) == 0 {
                is
            } else {
                if !is.is_null() {
                    libc::free(is as *mut c_void);
                }
                ptr::null_mut()
            }
        } else {
            ptr::null_mut()
        };

        let active_sk = if !shaper_sk.is_null() {
            shaper_sk
        } else {
            base_sk
        };

        let steps_per_rot = cfg.steps_per_rotation();
        let step_dist = cfg.rotation_distance / steps_per_rot;
        itersolve_set_trapq(active_sk, trapq, step_dist);
        itersolve_set_position(active_sk, 0.0, 0.0, 0.0);
        syncemitter_set_stepper_kinematics(se, active_sk);

        let reset_cmd_tag = Arc::new(Mutex::new(0i32));
        let reset_tag_cb = Arc::clone(&reset_cmd_tag);
        let sc_addr = sc as usize;
        let step_pin = cfg.step_pin.pin.clone();
        let dir_pin = cfg.dir_pin.pin.clone();
        let inv_step = cfg.step_pin.invert;
        let pulse_opt = cfg.step_pulse_duration;
        let req_both_edge = cfg.req_step_both_edge;

        mcu.register_config_callback(move |m| {
            let mut pulse = pulse_opt.unwrap_or(DEFAULT_STEP_PULSE_DURATION);
            let mut invert_step_i32 = inv_step as i32;
            let ssbe = m.get_constant_i64("STEPPER_STEP_BOTH_EDGE").unwrap_or(0) != 0;
            let sbe = m.get_constant_i64("STEPPER_BOTH_EDGE").unwrap_or(0) != 0;
            let sou = m.get_constant_i64("STEPPER_OPTIMIZED_UNSTEP").unwrap_or(0) != 0;

            // Exact `klippy/stepper.py:MCU_stepper._build_config` decision tree.
            let want_both = req_both_edge
                && pulse <= MIN_BOTH_EDGE_DURATION
                && !(sbe && pulse > MIN_OPTIMIZED_BOTH_EDGE_DURATION)
                && (sbe || ssbe)
                && !sou;
            if want_both {
                invert_step_i32 = -1;
                if sbe {
                    // Older MCUs require `step_pulse_ticks=0` to enable both-edge stepping.
                    pulse = 0.0;
                }
            }

            let pulse_ticks = m.seconds_to_clock(pulse) as u32;
            m.add_config_cmd(
                format!(
                    "config_stepper oid={oid} step_pin={step_pin} dir_pin={dir_pin} invert_step={invert_step_i32} step_pulse_ticks={pulse_ticks}"
                ),
                false,
                false,
            );
            m.add_config_cmd(
                format!("reset_step_clock oid={oid} clock=0"),
                false,
                true,
            );

            let q_tag = m.lookup_command_tag(
                "queue_step oid=%c interval=%u count=%hu add=%hi",
            )?;
            let d_tag = m.lookup_command_tag("set_next_step_dir oid=%c dir=%c")?;
            let r_tag = m.lookup_command_tag("reset_step_clock oid=%c clock=%u")?;
            *reset_tag_cb.lock().unwrap() = r_tag;

            let max_err = m.seconds_to_clock(MAX_STEPCOMPRESS_ERROR) as u32;
            let sc_ptr = sc_addr as *mut StepCompress;
            stepcompress_fill(sc_ptr, oid, max_err.max(1), q_tag, d_tag);
            stepcompress_reset(sc_ptr, 0);
            Ok(())
        });

        Ok(Self {
            name: cfg.name.clone(),
            mcu,
            oid,
            step_pin: cfg.step_pin.pin.clone(),
            dir_pin: cfg.dir_pin.pin.clone(),
            invert_step: cfg.step_pin.invert,
            invert_dir: cfg.dir_pin.invert,
            orig_invert_dir: cfg.dir_pin.invert,
            rotation_distance: cfg.rotation_distance,
            steps_per_rotation: steps_per_rot,
            step_dist,
            step_pulse_duration: cfg.step_pulse_duration,
            kin_spec,
            mcu_position_offset: 0.0,
            syncemitter: se,
            steppersync: ss,
            stepcompress: sc,
            base_sk,
            shaper_sk,
            active_sk,
            attached_trapq: trapq,
            reset_cmd_tag,
        })
    }

    #[inline]
    pub fn is_active_axis(&self, axis: u8) -> bool {
        unsafe { itersolve_is_active_axis(self.active_sk, axis as c_char) != 0 }
    }

    #[inline]
    pub fn commanded_position(&self) -> f64 {
        unsafe { itersolve_get_commanded_pos(self.active_sk) }
    }

    #[inline]
    pub fn calc_position_from_coord(&self, x: f64, y: f64, z: f64) -> f64 {
        unsafe { itersolve_calc_position_from_coord(self.active_sk, x, y, z) }
    }

    pub fn get_mcu_position(&self) -> i64 {
        let dist = self.commanded_position() + self.mcu_position_offset;
        let steps = dist / self.step_dist;
        if steps >= 0.0 {
            (steps + 0.5) as i64
        } else {
            (steps - 0.5) as i64
        }
    }

    fn set_mcu_position_internal(&mut self, mcu_pos: i64) {
        let mcu_dist = (mcu_pos as f64) * self.step_dist;
        self.mcu_position_offset = mcu_dist - self.commanded_position();
    }

    pub fn mcu_to_commanded_position(&self, mcu_pos: i64) -> f64 {
        (mcu_pos as f64) * self.step_dist - self.mcu_position_offset
    }

    pub fn set_position(&mut self, x: f64, y: f64, z: f64) {
        let mcu_pos = self.get_mcu_position();
        unsafe {
            itersolve_set_position(self.active_sk, x, y, z);
        }
        self.set_mcu_position_internal(mcu_pos);
    }

    pub fn set_trapq(&mut self, tq: *mut TrapQ) -> *mut TrapQ {
        let prev = self.attached_trapq;
        self.attached_trapq = tq;
        unsafe {
            itersolve_set_trapq(self.active_sk, tq, self.step_dist);
        }
        prev
    }

    pub fn swap_kinematics(&mut self, new_sk: *mut StepperKinematics) -> *mut StepperKinematics {
        let mcu_pos = self.get_mcu_position();
        let prev = self.active_sk;
        self.active_sk = new_sk;
        unsafe {
            syncemitter_set_stepper_kinematics(self.syncemitter, new_sk);
            itersolve_set_trapq(new_sk, self.attached_trapq, self.step_dist);
        }
        self.set_mcu_position_internal(mcu_pos);
        prev
    }

    pub fn set_shaper_axis(&mut self, axis: u8, pulses_a: &[f64], pulses_t: &[f64]) -> Result<(), McuError> {
        if self.shaper_sk.is_null() {
            return Ok(());
        }
        let rc = unsafe {
            if pulses_a.is_empty() {
                input_shaper_set_shaper_params(
                    self.shaper_sk,
                    axis as c_char,
                    0,
                    ptr::null(),
                    ptr::null(),
                )
            } else {
                input_shaper_set_shaper_params(
                    self.shaper_sk,
                    axis as c_char,
                    pulses_a.len() as i32,
                    pulses_a.as_ptr(),
                    pulses_t.as_ptr(),
                )
            }
        };
        if rc != 0 {
            return Err(McuError::ConfigError(format!(
                "Invalid input shaper parameters on '{}'",
                self.name
            )));
        }
        Ok(())
    }

    pub fn set_pressure_advance(&mut self, print_time: f64, pa: f64, smooth_time: f64) {
        if matches!(self.kin_spec, StepperKinSpec::Extruder) {
            unsafe {
                extruder_set_pressure_advance(self.base_sk, print_time, pa, smooth_time);
            }
        }
    }

    pub fn set_pressure_advance_nl(
        &mut self,
        print_time: f64,
        pa: f64,
        smooth_time: f64,
        exponent: f64,
        ref_vel: f64,
    ) {
        if matches!(self.kin_spec, StepperKinSpec::Extruder) {
            unsafe {
                extruder_set_pressure_advance_nl(
                    self.base_sk,
                    print_time,
                    pa,
                    smooth_time,
                    exponent,
                    ref_vel,
                );
            }
        }
    }

    pub fn set_extruder_shaper_axis(
        &mut self,
        axis: u8,
        pulses_a: &[f64],
        pulses_t: &[f64],
    ) -> Result<(), McuError> {
        if !matches!(self.kin_spec, StepperKinSpec::Extruder) || self.base_sk.is_null() {
            return Ok(());
        }
        let rc = unsafe {
            if pulses_a.is_empty() {
                extruder_set_shaper_params(
                    self.base_sk,
                    axis as c_char,
                    0,
                    ptr::null(),
                    ptr::null(),
                )
            } else {
                extruder_set_shaper_params(
                    self.base_sk,
                    axis as c_char,
                    pulses_a.len() as i32,
                    pulses_a.as_ptr(),
                    pulses_t.as_ptr(),
                )
            }
        };
        if rc != 0 {
            return Err(McuError::ConfigError(format!(
                "Invalid extruder shaper parameters on '{}'",
                self.name
            )));
        }
        Ok(())
    }

    pub fn set_extruder_viscoelastic(
        &mut self,
        shaper_sync: bool,
        fast_smooth_time: f64,
        slow_smooth_time: f64,
        slow_weight: f64,
        ve_lead: f64,
    ) {
        if matches!(self.kin_spec, StepperKinSpec::Extruder) && !self.base_sk.is_null() {
            unsafe {
                extruder_set_viscoelastic_params(
                    self.base_sk,
                    if shaper_sync { 1 } else { 0 },
                    fast_smooth_time,
                    slow_smooth_time,
                    slow_weight,
                    ve_lead,
                );
            }
        }
    }

    pub fn set_extruder_time_offset(&mut self, time_offset: f64) {
        if matches!(self.kin_spec, StepperKinSpec::Extruder) && !self.base_sk.is_null() {
            unsafe {
                extruder_set_time_offset(self.base_sk, time_offset);
            }
        }
    }

    pub fn gen_steps_window(&self) -> (f64, f64) {
        unsafe {
            (
                itersolve_get_gen_steps_pre_active(self.active_sk),
                itersolve_get_gen_steps_post_active(self.active_sk),
            )
        }
    }

    pub fn find_past_mcu_position(&self, print_time: f64) -> i64 {
        let clock = self.mcu.print_time_to_clock(print_time);
        unsafe { stepcompress_find_past_position(self.stepcompress, clock) }
    }

    pub fn dump_steps(&self, max_count: usize, start_clock: u64, end_clock: u64) -> Vec<PullHistorySteps> {
        let mut buf = vec![PullHistorySteps::default(); max_count];
        let n = unsafe {
            stepcompress_extract_old(
                self.stepcompress,
                buf.as_mut_ptr(),
                max_count as i32,
                start_clock,
                end_clock,
            )
        };
        buf.truncate(n.max(0) as usize);
        buf
    }

    pub fn query_and_sync_mcu_position(&mut self) -> Result<i64, McuError> {
        if self.mcu.is_fileoutput() {
            return Ok(self.get_mcu_position());
        }
        let cmd = format!("stepper_get_position oid={}", self.oid);
        let ss_cq = unsafe { steppersync_get_command_queue(self.steppersync) };
        let cq = if ss_cq.is_null() { None } else { Some(ss_cq) };
        let resp = self.mcu.serial.send_with_response_cq(
            &cmd,
            "stepper_position",
            Some(self.oid),
            cq,
            self.mcu.command_timeout,
        )?;
        let mut last_pos = resp.msg.get_i32("pos").unwrap_or(0) as i64;
        if self.invert_dir {
            last_pos = -last_pos;
        }
        let pt = self.mcu.estimated_print_time(resp.receive_time);
        let clock = self.mcu.print_time_to_clock(pt);
        let rc = unsafe { stepcompress_set_last_position(self.stepcompress, clock, last_pos) };
        if rc != 0 {
            return Err(McuError::ConfigError(
                "Internal error in stepcompress_set_last_position".into(),
            ));
        }
        self.set_mcu_position_internal(last_pos);
        Ok(last_pos)
    }

    /// Flush any uncommitted steps into `stepcompress.history`, reset `last_step_clock = 0`, and
    /// queue `reset_step_clock oid=%c clock=0` on `syncemitter` without yet inserting a
    /// `stepcompress_set_last_position` marker (`HomingEndstop::home_move` reads
    /// `find_past_mcu_position(trig_time)` from the un-overwritten `stepcompress.history` first!).
    pub fn reset_step_clock_after_homing(&mut self) -> Result<(), McuError> {
        unsafe {
            if stepcompress_reset(self.stepcompress, 0) != 0 {
                return Err(McuError::ConfigError(
                    "Internal error in stepcompress_reset".into(),
                ));
            }
            let rtag = *self.reset_cmd_tag.lock().unwrap() as u32;
            let data = [rtag, self.oid, 0];
            syncemitter_queue_msg(self.syncemitter, 0, data.as_ptr(), 3);
        }
        Ok(())
    }

    pub fn note_homing_end(&mut self) -> Result<i64, McuError> {
        self.reset_step_clock_after_homing()?;
        self.query_and_sync_mcu_position()
    }

    unsafe fn free_kinematics(&mut self) {
        if !self.syncemitter.is_null() {
            syncemitter_set_stepper_kinematics(self.syncemitter, ptr::null_mut());
        }
        if !self.shaper_sk.is_null() {
            libc::free(self.shaper_sk as *mut c_void);
            self.shaper_sk = ptr::null_mut();
        }
        if !self.base_sk.is_null() {
            if matches!(self.kin_spec, StepperKinSpec::Extruder) {
                extruder_stepper_free(self.base_sk);
            } else {
                libc::free(self.base_sk as *mut c_void);
            }
            self.base_sk = ptr::null_mut();
        }
        self.active_sk = ptr::null_mut();
    }
}

/// Shared enable pin line supporting refcounted multi-stepper pins
/// (e.g. `!PA9` shared across `stepper_x`, `stepper_y`, `stepper_z`, `stepper_z1` on K2 Plus!).
pub struct SharedEnablePin {
    pub digital_out: Arc<McuDigitalOut>,
    active_steppers: Mutex<BTreeSet<String>>,
}

impl SharedEnablePin {
    pub fn new(digital_out: Arc<McuDigitalOut>) -> Arc<Self> {
        Arc::new(Self {
            digital_out,
            active_steppers: Mutex::new(BTreeSet::new()),
        })
    }

    pub fn set_enabled(&self, stepper_name: &str, print_time: f64, enable: bool) -> Result<bool, McuError> {
        let mut set = self.active_steppers.lock().unwrap();
        let was_any = !set.is_empty();
        let changed_for_stepper = if enable {
            set.insert(stepper_name.to_string())
        } else {
            set.remove(stepper_name)
        };
        let now_any = !set.is_empty();
        drop(set);
        if was_any != now_any {
            self.digital_out.set_digital(print_time, now_any)?;
        }
        Ok(changed_for_stepper)
    }

    pub fn is_stepper_enabled(&self, stepper_name: &str) -> bool {
        self.active_steppers.lock().unwrap().contains(stepper_name)
    }
}

#[derive(Default)]
pub struct StepperEnable {
    lines: BTreeMap<String, Option<Arc<SharedEnablePin>>>,
    pin_cache: FxHashMap<(String, String), Arc<SharedEnablePin>>,
    enabled_virtual: BTreeSet<String>,
}

impl StepperEnable {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register_stepper(
        &mut self,
        stepper_name: &str,
        mcu_and_pin: Option<(Arc<Mcu>, PinParams)>,
    ) {
        let shared = mcu_and_pin.map(|(mcu, pp)| {
            let key = (pp.chip_name.clone(), pp.pin.clone());
            if let Some(existing) = self.pin_cache.get(&key) {
                Arc::clone(existing)
            } else {
                let dout = McuDigitalOut::new(mcu, &pp, false, false, false, 0.0);
                let line = SharedEnablePin::new(dout);
                self.pin_cache.insert(key, Arc::clone(&line));
                line
            }
        });
        self.lines.insert(stepper_name.to_string(), shared);
    }

    pub fn set_motors_enable(
        &mut self,
        names: &[String],
        print_time: f64,
        enable: bool,
    ) -> Result<bool, McuError> {
        let mut any_changed = false;
        for name in names {
            if let Some(line_opt) = self.lines.get(name) {
                if let Some(line) = line_opt {
                    if line.set_enabled(name, print_time, enable)? {
                        any_changed = true;
                    }
                } else {
                    let chg = if enable {
                        self.enabled_virtual.insert(name.clone())
                    } else {
                        self.enabled_virtual.remove(name)
                    };
                    any_changed |= chg;
                }
            }
        }
        Ok(any_changed)
    }

    pub fn motor_off(&mut self, print_time: f64) -> Result<(), McuError> {
        let all: Vec<String> = self.lines.keys().cloned().collect();
        self.set_motors_enable(&all, print_time, false)?;
        Ok(())
    }

    pub fn is_enabled(&self, stepper_name: &str) -> bool {
        match self.lines.get(stepper_name) {
            Some(Some(line)) => line.is_stepper_enabled(stepper_name),
            Some(None) => self.enabled_virtual.contains(stepper_name),
            None => false,
        }
    }

    pub fn status(&self) -> BTreeMap<String, bool> {
        self.lines
            .keys()
            .map(|k| (k.clone(), self.is_enabled(k)))
            .collect()
    }
}

// ============================================================================
// BedMesh, ExcludeObject, GcodeArcs, FirmwareRetraction
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshAlgorithm {
    Lagrange,
    Bicubic,
}

#[derive(Debug, Clone)]
pub struct BedMeshProfile {
    pub name: String,
    pub probed_matrix: Vec<f64>,
    pub x_count: usize,
    pub y_count: usize,
    pub mesh_x_min: f64,
    pub mesh_x_max: f64,
    pub mesh_y_min: f64,
    pub mesh_y_max: f64,
    pub x_pps: usize,
    pub y_pps: usize,
    pub algo: MeshAlgorithm,
    pub tension: f64,
}

pub struct BedMesh {
    pub fade_start: f64,
    pub fade_end: f64,
    pub fade_target: f64,
    pub split_delta_z: f64,
    pub move_check_distance: f64,
    pub active_profile: Option<String>,
    pub active_grid: Vec<f64>,
    pub grid_x_cnt: usize,
    pub grid_y_cnt: usize,
    pub mesh_x_min: f64,
    pub mesh_x_dist: f64,
    pub mesh_y_min: f64,
    pub mesh_y_dist: f64,
    pub profiles: BTreeMap<String, BedMeshProfile>,
}

impl Default for BedMesh {
    fn default() -> Self {
        Self {
            fade_start: 1.0,
            fade_end: 10.0,
            fade_target: 0.0,
            split_delta_z: 0.025,
            move_check_distance: 5.0,
            active_profile: None,
            active_grid: Vec::new(),
            grid_x_cnt: 0,
            grid_y_cnt: 0,
            mesh_x_min: 0.0,
            mesh_x_dist: 1.0,
            mesh_y_min: 0.0,
            mesh_y_dist: 1.0,
            profiles: BTreeMap::new(),
        }
    }
}

impl BedMesh {
    pub fn load_profile(&mut self, profile: BedMeshProfile) -> Result<(), McuError> {
        let x_mult = profile.x_pps + 1;
        let y_mult = profile.y_pps + 1;
        if profile.x_count < 2 || profile.y_count < 2 {
            return Err(McuError::ConfigError("bed_mesh requires at least 2x2 points".into()));
        }
        let expected_pts = profile.x_count.saturating_mul(profile.y_count);
        if profile.probed_matrix.len() != expected_pts {
            return Err(McuError::ConfigError(format!(
                "bed_mesh probed_matrix length {} does not match {}x{} ({})",
                profile.probed_matrix.len(),
                profile.x_count,
                profile.y_count,
                expected_pts
            )));
        }
        if !profile.mesh_x_min.is_finite()
            || !profile.mesh_x_max.is_finite()
            || !profile.mesh_y_min.is_finite()
            || !profile.mesh_y_max.is_finite()
            || profile.mesh_x_max <= profile.mesh_x_min
            || profile.mesh_y_max <= profile.mesh_y_min
        {
            return Err(McuError::ConfigError(
                "bed_mesh requires finite bounds with mesh_max > mesh_min".into(),
            ));
        }
        if !profile.probed_matrix.iter().all(|z| z.is_finite()) {
            return Err(McuError::ConfigError(
                "bed_mesh probed_matrix contains non-finite Z values".into(),
            ));
        }
        let gx = (profile.x_count - 1) * x_mult + 1;
        let gy = (profile.y_count - 1) * y_mult + 1;
        let x_dist = (profile.mesh_x_max - profile.mesh_x_min) / ((gx - 1) as f64);
        let y_dist = (profile.mesh_y_max - profile.mesh_y_min) / ((gy - 1) as f64);
        let mut grid = vec![0.0f64; gx * gy];

        let rc = match profile.algo {
            MeshAlgorithm::Lagrange => k2fast_mesh_interpolate_lagrange(
                profile.probed_matrix.as_ptr(),
                profile.x_count,
                profile.y_count,
                x_mult,
                y_mult,
                profile.mesh_x_min,
                x_dist,
                profile.mesh_y_min,
                y_dist,
                grid.as_mut_ptr(),
                grid.len(),
            ),
            MeshAlgorithm::Bicubic => k2fast_mesh_interpolate_bicubic(
                profile.probed_matrix.as_ptr(),
                profile.x_count,
                profile.y_count,
                x_mult,
                y_mult,
                profile.mesh_x_min,
                x_dist,
                profile.mesh_y_min,
                y_dist,
                profile.tension,
                grid.as_mut_ptr(),
                grid.len(),
            ),
        };
        if rc != 0 {
            return Err(McuError::ConfigError(format!(
                "bed_mesh interpolation failed (rc={rc})"
            )));
        }

        let name = profile.name.clone();
        self.mesh_x_min = profile.mesh_x_min;
        self.mesh_x_dist = x_dist;
        self.mesh_y_min = profile.mesh_y_min;
        self.mesh_y_dist = y_dist;
        self.grid_x_cnt = gx;
        self.grid_y_cnt = gy;
        self.active_grid = grid;
        self.active_profile = Some(name.clone());
        self.profiles.insert(name, profile);
        Ok(())
    }

    pub fn clear(&mut self) {
        self.active_grid.clear();
        self.grid_x_cnt = 0;
        self.grid_y_cnt = 0;
        self.active_profile = None;
    }

    pub fn calc_z(&self, x: f64, y: f64) -> f64 {
        if self.active_grid.is_empty() || self.grid_x_cnt < 2 || self.grid_y_cnt < 2 {
            return 0.0;
        }
        mesh_calc_z_slice(
            &self.active_grid,
            self.grid_x_cnt,
            self.grid_y_cnt,
            self.mesh_x_min,
            self.mesh_x_dist,
            self.mesh_y_min,
            self.mesh_y_dist,
            0.0,
            0.0,
            x,
            y,
        )
    }
}

#[derive(Debug, Clone, Default)]
pub struct ExcludeObjectDefinition {
    pub name: String,
    pub center: Option<[f64; 2]>,
    pub polygon: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Default)]
pub struct ExcludeObjectState {
    pub objects: Vec<ExcludeObjectDefinition>,
    pub excluded_objects: BTreeSet<String>,
    pub current_object: Option<String>,
}

impl ExcludeObjectState {
    pub fn define_object(&mut self, def: ExcludeObjectDefinition) {
        if !self.objects.iter().any(|o| o.name.eq_ignore_ascii_case(&def.name)) {
            self.objects.push(def);
        }
    }

    pub fn exclude(&mut self, name: &str) -> bool {
        if let Some(found) = self
            .objects
            .iter()
            .find(|o| o.name.eq_ignore_ascii_case(name))
        {
            self.excluded_objects.insert(found.name.clone())
        } else {
            self.excluded_objects.insert(name.to_string())
        }
    }

    pub fn clear(&mut self) {
        self.objects.clear();
        self.excluded_objects.clear();
        self.current_object = None;
    }
}

#[derive(Debug, Clone, Copy)]
pub struct GcodeArcs {
    pub mm_per_arc_segment: f64,
    pub max_deviation: f64,
    pub plane: i32,
}

impl Default for GcodeArcs {
    fn default() -> Self {
        Self {
            mm_per_arc_segment: 1.0,
            max_deviation: 0.01,
            plane: K2FAST_ARC_PLANE_XY,
        }
    }
}

impl GcodeArcs {
    pub fn set_plane_gcode(&mut self, gcode_num: u32) -> Result<(), McuError> {
        self.plane = match gcode_num {
            17 => K2FAST_ARC_PLANE_XY,
            18 => K2FAST_ARC_PLANE_XZ,
            19 => K2FAST_ARC_PLANE_YZ,
            _ => return Err(McuError::ConfigError(format!("Invalid arc plane G{gcode_num}"))),
        };
        Ok(())
    }

    pub fn plan_arc(
        &self,
        current_pos: [f64; 4],
        target_xyz: [f64; 3],
        offset_2d: [f64; 2],
        clockwise: bool,
        p_turns: i32,
        e_arg: Option<f64>,
        absolute_extrude: bool,
    ) -> Result<Vec<[f64; 4]>, McuError> {
        let mut buf = vec![0.0f64; 256 * 4];
        let mut has_e_move = 0i32;
        let mut n = k2fast_plan_arc(
            current_pos.as_ptr(),
            target_xyz.as_ptr(),
            offset_2d.as_ptr(),
            self.plane,
            clockwise as i32,
            p_turns,
            e_arg.is_some() as i32,
            e_arg.unwrap_or(0.0),
            absolute_extrude as i32,
            self.mm_per_arc_segment,
            self.max_deviation,
            buf.as_mut_ptr(),
            256,
            &mut has_e_move,
        );
        if n <= 0 {
            return Err(McuError::ConfigError("Invalid G2/G3 arc parameters".into()));
        }
        if (n as usize) > 256 {
            let cap = n as usize;
            buf.resize(cap * 4, 0.0);
            n = k2fast_plan_arc(
                current_pos.as_ptr(),
                target_xyz.as_ptr(),
                offset_2d.as_ptr(),
                self.plane,
                clockwise as i32,
                p_turns,
                e_arg.is_some() as i32,
                e_arg.unwrap_or(0.0),
                absolute_extrude as i32,
                self.mm_per_arc_segment,
                self.max_deviation,
                buf.as_mut_ptr(),
                cap,
                &mut has_e_move,
            );
            if n <= 0 {
                return Err(McuError::ConfigError("Invalid G2/G3 arc parameters".into()));
            }
        }
        let cnt = n as usize;
        let mut out = Vec::with_capacity(cnt);
        let mut cur_e = current_pos[3];
        for i in 0..cnt {
            if has_e_move != 0 {
                if absolute_extrude {
                    cur_e = buf[i * 4 + 3];
                } else {
                    cur_e += buf[i * 4 + 3];
                }
            }
            out.push([
                buf[i * 4],
                buf[i * 4 + 1],
                buf[i * 4 + 2],
                cur_e,
            ]);
        }
        Ok(out)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct FirmwareRetraction {
    pub retract_length: f64,
    pub retract_speed: f64,
    pub unretract_extra_length: f64,
    pub unretract_speed: f64,
    pub is_retracted: bool,
}

impl Default for FirmwareRetraction {
    fn default() -> Self {
        Self {
            retract_length: 0.0,
            retract_speed: 20.0,
            unretract_extra_length: 0.0,
            unretract_speed: 10.0,
            is_retracted: false,
        }
    }
}

impl FirmwareRetraction {
    pub fn set_params(
        &mut self,
        retract_length: Option<f64>,
        retract_speed: Option<f64>,
        unretract_extra: Option<f64>,
        unretract_speed: Option<f64>,
    ) {
        if let Some(v) = retract_length {
            self.retract_length = v.max(0.0);
        }
        if let Some(v) = retract_speed {
            self.retract_speed = v.max(1.0);
        }
        if let Some(v) = unretract_extra {
            self.unretract_extra_length = v.max(0.0);
        }
        if let Some(v) = unretract_speed {
            self.unretract_speed = v.max(1.0);
        }
        self.is_retracted = false;
    }

    pub fn unretract_length(&self) -> f64 {
        self.retract_length + self.unretract_extra_length
    }
}

// ============================================================================
// Toolhead & In-Process Zero-CFFI Motion Engine
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicsKind {
    CoreXY,
    Cartesian,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ZKinematicsTaperConfig {
    pub enabled: bool,
    pub start_z_mm: f64,
    pub end_z_mm: f64,
    pub min_accel_scale: f64,
    pub min_jerk_scale: f64,
    pub min_scv_scale: f64,
}

impl Default for ZKinematicsTaperConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            start_z_mm: 50.0,
            end_z_mm: 350.0,
            min_accel_scale: 0.45,
            min_jerk_scale: 0.35,
            min_scv_scale: 0.65,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FocKinematicsEnvelopeConfig {
    pub enabled: bool,
    pub vbus_v: f64,
    pub eff_mass_kg: f64,
    pub orth_boost_max: f64,
    pub headroom_ratio: f64,
}

impl Default for FocKinematicsEnvelopeConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            vbus_v: 24.5,
            eff_mass_kg: 0.65,
            orth_boost_max: 1.0,
            headroom_ratio: 0.76,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ToolheadConfig {
    pub kinematics: KinematicsKind,
    pub max_velocity: f64,
    pub max_accel: f64,
    pub max_jerk: f64,
    pub minimum_cruise_ratio: f64,
    pub square_corner_velocity: f64,
    pub max_z_velocity: f64,
    pub max_z_accel: f64,
    pub buffer_headroom: f64,
    pub limits_min: [f64; 3],
    pub limits_max: [f64; 3],
    pub z_taper: ZKinematicsTaperConfig,
    pub foc_envelope: FocKinematicsEnvelopeConfig,
}

impl Default for ToolheadConfig {
    fn default() -> Self {
        Self {
            kinematics: KinematicsKind::CoreXY,
            max_velocity: 800.0,
            max_accel: 30_000.0,
            max_jerk: 7_500_000.0,
            minimum_cruise_ratio: 0.0,
            square_corner_velocity: 10.0,
            max_z_velocity: 30.0,
            max_z_accel: 1000.0,
            buffer_headroom: 0.0,
            limits_min: [-10.0, -6.2, -10.0],
            limits_max: [352.5, 400.0, 360.0],
            z_taper: ZKinematicsTaperConfig::default(),
            foc_envelope: FocKinematicsEnvelopeConfig::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ExtruderKinConfig {
    pub nozzle_diameter: f64,
    pub filament_diameter: f64,
    pub max_extrude_cross_section: f64,
    pub max_extrude_only_distance: f64,
    pub max_e_velocity: f64,
    pub max_e_accel: f64,
    pub instant_corner_v: f64,
    pub pressure_advance: f64,
    pub pressure_advance_smooth_time: f64,
    pub pa_exponent: f64,
    pub pa_ref_velocity: f64,
    pub pa_shaper_sync: bool,
    pub pa_fast_smooth_time: f64,
    pub pa_slow_smooth_time: f64,
    pub pa_slow_weight: f64,
    pub pa_ve_lead: f64,
    pub time_offset: f64,
    pub flow_droop_beta: f64,
    pub max_flow: f64,
}

impl Default for ExtruderKinConfig {
    fn default() -> Self {
        Self {
            nozzle_diameter: 0.400,
            filament_diameter: 1.750,
            max_extrude_cross_section: 100.0,
            max_extrude_only_distance: 1000.0,
            max_e_velocity: 120.0,
            max_e_accel: 5000.0,
            instant_corner_v: 1.0,
            pressure_advance: 0.038,
            pressure_advance_smooth_time: 0.060,
            pa_exponent: 1.0,
            pa_ref_velocity: 2.0,
            pa_shaper_sync: true,
            pa_fast_smooth_time: 0.0,
            pa_slow_smooth_time: 0.095,
            pa_slow_weight: 0.0,
            pa_ve_lead: 0.0,
            time_offset: 0.0,
            flow_droop_beta: 0.0,
            max_flow: 0.0,
        }
    }
}

/// Thread-safe, cloneable handle for `webhooks` `force_stop_homing` (`0009-webhooks-force-stop-homing.patch`)
/// to abort an active homing/probing drip move without requiring `&mut Toolhead`.
#[derive(Clone)]
pub struct HomingAbortController {
    inner: Arc<Mutex<Option<Arc<DripAbortHandle>>>>,
}

impl HomingAbortController {
    pub fn force_stop_homing(&self) -> bool {
        if let Some(ref handle) = *self.inner.lock().unwrap() {
            handle.trigger();
            true
        } else {
            false
        }
    }

    pub fn is_homing_active(&self) -> bool {
        self.inner.lock().unwrap().is_some()
    }
}

struct DripAbortHandle {
    aborted: AtomicBool,
    lock: Mutex<()>,
    cv: Condvar,
}

impl DripAbortHandle {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            aborted: AtomicBool::new(false),
            lock: Mutex::new(()),
            cv: Condvar::new(),
        })
    }

    fn trigger(&self) {
        self.aborted.store(true, Ordering::Release);
        let _g = self.lock.lock().unwrap();
        self.cv.notify_all();
    }

    fn is_aborted(&self) -> bool {
        self.aborted.load(Ordering::Acquire)
    }

    fn wait_for(&self, dur: Duration) {
        if self.is_aborted() || dur.is_zero() {
            return;
        }
        let g = self.lock.lock().unwrap();
        if !self.is_aborted() {
            let _ = self.cv.wait_timeout(g, dur);
        }
    }
}

pub struct Toolhead {
    pub cfg: ToolheadConfig,
    pub extruder_cfg: Option<ExtruderKinConfig>,
    pub primary_mcu: Arc<Mcu>,
    mcu_steppersyncs: Vec<(Arc<Mcu>, *mut StepperSync)>,
    ssm: *mut StepperSyncMgr,
    xyz_trapq: *mut TrapQ,
    ext_trapq: *mut TrapQ,
    force_trapq: *mut TrapQ,
    force_sk: *mut StepperKinematics,
    engine: *mut K2FastEngine,

    pub steppers: Vec<McuStepper>,
    pub extruder_stepper: Option<McuStepper>,
    pub stepper_enable: StepperEnable,
    pub input_shaper: InputShaperConfig,
    pub bed_mesh: BedMesh,
    pub exclude_object: ExcludeObjectState,
    pub arcs: GcodeArcs,
    pub firmware_retraction: FirmwareRetraction,

    pub homed_axes: [bool; 3],
    pub kin_flush_delay: f64,
    pub last_flush_time: f64,
    pub last_step_gen_time: f64,
    pub need_flush_time: f64,
    pub need_step_gen_time: f64,
    pub stalls: u64,
    pub last_stall_print_time: f64,
    pending_stall_diag: Option<String>,
    pub last_drip_max_jerk: f64,
    last_clock_calibrate_mono: f64,
    active_drip: Arc<Mutex<Option<Arc<DripAbortHandle>>>>,
}

unsafe impl Send for Toolhead {}

impl Toolhead {
    pub fn new(primary_mcu: Arc<Mcu>, cfg: ToolheadConfig) -> Result<Self, McuError> {
        unsafe {
            let ssm = steppersyncmgr_alloc();
            let xyz_trapq = trapq_alloc();
            let ext_trapq = trapq_alloc();
            let force_trapq = trapq_alloc();
            let force_sk = cartesian_stepper_alloc(b'x' as c_char);
            let engine = k2fast_engine_create();
            if ssm.is_null()
                || xyz_trapq.is_null()
                || ext_trapq.is_null()
                || force_trapq.is_null()
                || force_sk.is_null()
                || engine.is_null()
            {
                return Err(McuError::ConfigError(
                    "Failed allocating k2chelper/k2fast motion queues".into(),
                ));
            }

            let primary_ss = steppersyncmgr_alloc_steppersync(ssm);
            let mut th = Self {
                cfg,
                extruder_cfg: None,
                primary_mcu: Arc::clone(&primary_mcu),
                mcu_steppersyncs: vec![(primary_mcu, primary_ss)],
                ssm,
                xyz_trapq,
                ext_trapq,
                force_trapq,
                force_sk,
                engine,
                steppers: Vec::new(),
                extruder_stepper: None,
                stepper_enable: StepperEnable::new(),
                input_shaper: InputShaperConfig::default(),
                bed_mesh: BedMesh::default(),
                exclude_object: ExcludeObjectState::default(),
                arcs: GcodeArcs::default(),
                firmware_retraction: FirmwareRetraction::default(),
                homed_axes: [false, false, false],
                kin_flush_delay: SDS_CHECK_TIME,
                last_flush_time: 0.0,
                last_step_gen_time: 0.0,
                need_flush_time: 0.0,
                need_step_gen_time: 0.0,
                stalls: 0,
                last_stall_print_time: 0.0,
                pending_stall_diag: None,
                last_drip_max_jerk: 0.0,
                last_clock_calibrate_mono: 0.0,
                active_drip: Arc::new(Mutex::new(None)),
            };
            th.sync_engine_config();
            Ok(th)
        }
    }

    fn ensure_mcu_steppersync(&mut self, mcu: &Arc<Mcu>) -> *mut StepperSync {
        for (m, ss) in &self.mcu_steppersyncs {
            if m.name == mcu.name {
                return *ss;
            }
        }
        let ss = unsafe { steppersyncmgr_alloc_steppersync(self.ssm) };
        self.mcu_steppersyncs.push((Arc::clone(mcu), ss));
        ss
    }

    pub fn add_kinematic_stepper(
        &mut self,
        cfg: &StepperConfig,
        mcu: Arc<Mcu>,
        enable_pin: Option<(Arc<Mcu>, PinParams)>,
        kin_spec: StepperKinSpec,
    ) -> Result<usize, McuError> {
        let ss = self.ensure_mcu_steppersync(&mcu);
        let st = unsafe { McuStepper::new_attached(cfg, mcu, ss, kin_spec, self.xyz_trapq)? };
        self.stepper_enable.register_stepper(&cfg.name, enable_pin);
        let idx = self.steppers.len();
        self.steppers.push(st);
        self.recalc_kin_flush_delay();
        Ok(idx)
    }

    pub fn setup_extruder(
        &mut self,
        stepper_cfg: &StepperConfig,
        ext_cfg: ExtruderKinConfig,
        mcu: Arc<Mcu>,
        enable_pin: Option<(Arc<Mcu>, PinParams)>,
    ) -> Result<(), McuError> {
        let ss = self.ensure_mcu_steppersync(&mcu);
        let mut st = unsafe {
            McuStepper::new_attached(
                stepper_cfg,
                mcu,
                ss,
                StepperKinSpec::Extruder,
                self.ext_trapq,
            )?
        };
        st.set_pressure_advance_nl(
            0.0,
            ext_cfg.pressure_advance,
            ext_cfg.pressure_advance_smooth_time,
            ext_cfg.pa_exponent,
            ext_cfg.pa_ref_velocity,
        );
        let (ax, tx) = self
            .input_shaper
            .x
            .shaper_type
            .compute_pulses(self.input_shaper.x.freq, self.input_shaper.x.damping_ratio);
        let (ay, ty) = self
            .input_shaper
            .y
            .shaper_type
            .compute_pulses(self.input_shaper.y.freq, self.input_shaper.y.damping_ratio);
        st.set_extruder_shaper_axis(b'x', &ax, &tx)?;
        st.set_extruder_shaper_axis(b'y', &ay, &ty)?;
        st.set_extruder_viscoelastic(
            ext_cfg.pa_shaper_sync,
            ext_cfg.pa_fast_smooth_time,
            ext_cfg.pa_slow_smooth_time,
            ext_cfg.pa_slow_weight,
            ext_cfg.pa_ve_lead,
        );
        st.set_extruder_time_offset(ext_cfg.time_offset);
        self.stepper_enable
            .register_stepper(&stepper_cfg.name, enable_pin);
        self.extruder_stepper = Some(st);
        self.extruder_cfg = Some(ext_cfg);
        self.recalc_kin_flush_delay();
        self.sync_engine_config();
        Ok(())
    }

    /// Call once after all MCUs have run `finalize_configuration` to bind `StepperSync`
    /// move queues (reserving `move_count - reserved_move_slots` entries so stepper bursts can
    /// never starve `queue_digital_out` into "Move queue overflow"), set initial MCU clock
    /// frequencies, and resynchronize every stepper's MCU position (`stepper_get_position`,
    /// `klippy/stepper.py:_query_mcu_position` on `klippy:connect`) so warm `RESTART`s that
    /// attach to an already-configured MCU continue from the true step counters.
    pub fn bind_mcu_queues(&mut self) -> Result<(), McuError> {
        let now = get_monotonic();
        let est_pt = self.primary_mcu.estimated_print_time(now);
        let init_pt = est_pt + BUFFER_TIME_START;

        for (mcu, _) in &self.mcu_steppersyncs {
            if mcu.reserved_move_slots() > mcu.move_count() {
                return Err(McuError::ConfigError(format!(
                    "Too few moves available on MCU '{}' ({} < {} reserved)",
                    mcu.name,
                    mcu.move_count(),
                    mcu.reserved_move_slots()
                )));
            }
        }

        unsafe {
            for (mcu, ss) in &self.mcu_steppersyncs {
                mcu.set_steppersync_clock_owned(true);
                let mc = mcu.stepper_move_count().max(1) as i32;
                steppersync_setup_movequeue(*ss, mcu.serial.serialqueue_ptr(), mc);
                let (off, freq) = match &mcu.clocksync {
                    McuClockSync::Primary(p) => (0.0, p.read().unwrap().mcu_freq),
                    McuClockSync::Secondary(s) => s.write().unwrap().calibrate_clock(init_pt, now),
                };
                steppersync_set_time(*ss, off, freq);
            }
            self.last_clock_calibrate_mono = now;
            for st in &mut self.steppers {
                stepcompress_reset(st.stepcompress, 0);
            }
            if let Some(ref mut est) = self.extruder_stepper {
                stepcompress_reset(est.stepcompress, 0);
            }
        }

        for st in &mut self.steppers {
            st.query_and_sync_mcu_position()?;
        }
        if let Some(ref mut est) = self.extruder_stepper {
            est.query_and_sync_mcu_position()?;
        }

        let mut sync = self.get_engine_state();
        sync.print_time = init_pt;
        sync.junction_flush = BUFFER_TIME_HIGH + self.cfg.buffer_headroom;
        sync.special_queuing_state_active = 1;
        self.set_engine_state(&sync);
        self.sync_engine_config();
        Ok(())
    }

    fn recalc_kin_flush_delay(&mut self) {
        let mut max_delay = SDS_CHECK_TIME;
        for s in &self.steppers {
            let (pre, post) = s.gen_steps_window();
            max_delay = max_delay.max(pre + SDS_CHECK_TIME).max(post + SDS_CHECK_TIME);
        }
        if let Some(ref es) = self.extruder_stepper {
            let (pre, post) = es.gen_steps_window();
            max_delay = max_delay.max(pre + SDS_CHECK_TIME).max(post + SDS_CHECK_TIME);
        }
        self.kin_flush_delay = max_delay;
    }

    pub fn sync_engine_config(&mut self) {
        let scv2 = self.cfg.square_corner_velocity * self.cfg.square_corner_velocity;
        let jd = (scv2 * (std::f64::consts::SQRT_2 - 1.0)) / self.cfg.max_accel.max(1.0);
        let mcr_pa = self.cfg.max_accel * (1.0 - self.cfg.minimum_cruise_ratio.clamp(0.0, 0.99));

        let (
            has_ext,
            max_e_vel,
            max_e_acc,
            max_e_dist,
            max_e_ratio,
            noz_d,
            fil_area,
            icv,
            max_flow,
        ) = if let Some(ref ec) = self.extruder_cfg {
            let r = 0.5 * ec.filament_diameter;
            let fa = std::f64::consts::PI * r * r;
            let max_cs = if ec.max_extrude_cross_section > 0.0 {
                ec.max_extrude_cross_section
            } else {
                4.0 * ec.nozzle_diameter * ec.nozzle_diameter
            };
            (
                1u32,
                ec.max_e_velocity,
                ec.max_e_accel,
                ec.max_extrude_only_distance,
                max_cs / fa.max(1.0e-9),
                ec.nozzle_diameter,
                fa,
                ec.instant_corner_v,
                ec.max_flow,
            )
        } else {
            (0, 120.0, 5000.0, 1000.0, 100.0, 0.4, 2.405, -1.0, 0.0)
        };

        let has_mesh = (!self.bed_mesh.active_grid.is_empty()
            && self.bed_mesh.grid_x_cnt >= 2
            && self.bed_mesh.grid_y_cnt >= 2) as u32;
        let fade_dist = (self.bed_mesh.fade_end - self.bed_mesh.fade_start).max(0.0);

        let ecfg = K2FastEngineConfig {
            trapq_append_fn: (native_trapq_append as TrapqAppendFn as usize) as u64,
            trapq_append_segs_fn: (native_trapq_append_segs as TrapqAppendSegsFn as usize) as u64,
            xyz_trapq: (self.xyz_trapq as usize) as u64,
            ext_trapq: (self.ext_trapq as usize) as u64,
            max_velocity: self.cfg.max_velocity,
            max_accel: self.cfg.max_accel,
            max_jerk: self.cfg.max_jerk,
            junction_deviation: jd,
            mcr_pseudo_accel: mcr_pa,
            max_z_velocity: self.cfg.max_z_velocity,
            max_z_accel: self.cfg.max_z_accel,
            limits_min: if self.homed_axes == [true, true, true] {
                self.cfg.limits_min
            } else {
                [
                    if self.homed_axes[0] { self.cfg.limits_min[0] } else { 1.0 },
                    if self.homed_axes[1] { self.cfg.limits_min[1] } else { 1.0 },
                    if self.homed_axes[2] { self.cfg.limits_min[2] } else { 1.0 },
                ]
            },
            limits_max: if self.homed_axes == [true, true, true] {
                self.cfg.limits_max
            } else {
                [
                    if self.homed_axes[0] { self.cfg.limits_max[0] } else { -1.0 },
                    if self.homed_axes[1] { self.cfg.limits_max[1] } else { -1.0 },
                    if self.homed_axes[2] { self.cfg.limits_max[2] } else { -1.0 },
                ]
            },
            silent_accel_cap: 0.0,
            max_e_velocity: max_e_vel,
            max_e_accel: max_e_acc,
            max_e_dist,
            max_extrude_ratio: max_e_ratio,
            nozzle_diameter: noz_d,
            filament_area: fil_area,
            instant_corner_v: icv,
            max_flow,
            mm_per_arc_segment: self.arcs.mm_per_arc_segment,
            arc_max_deviation: self.arcs.max_deviation,
            mesh_x_min: self.bed_mesh.mesh_x_min,
            mesh_x_dist: self.bed_mesh.mesh_x_dist,
            mesh_y_min: self.bed_mesh.mesh_y_min,
            mesh_y_dist: self.bed_mesh.mesh_y_dist,
            mesh_offset_x: 0.0,
            mesh_offset_y: 0.0,
            fade_start: self.bed_mesh.fade_start,
            fade_end: self.bed_mesh.fade_end,
            fade_dist,
            fade_target: self.bed_mesh.fade_target,
            tool_offset: 0.0,
            splitter_fade_offset: 0.0,
            move_check_distance: self.bed_mesh.move_check_distance,
            split_delta_z: self.bed_mesh.split_delta_z,
            has_extruder: has_ext,
            can_extrude: 1,
            enable_pa_extrude_only: 1,
            arc_enabled: 1,
            bed_mesh_active: has_mesh,
            has_z_mesh: has_mesh,
            modal_fast_mask: K2FAST_MODAL_ALL,
            eo_transform_active: (!self.exclude_object.objects.is_empty()) as u32,
        };

        k2fast_engine_configure(self.engine, &ecfg);
        let droop_beta = self
            .extruder_cfg
            .as_ref()
            .map(|ec| ec.flow_droop_beta)
            .unwrap_or(0.0);
        k2fast_engine_set_flow_droop(self.engine, droop_beta);
        let zt = self.cfg.z_taper;
        k2fast_engine_set_z_taper(
            self.engine,
            zt.enabled as i32,
            zt.start_z_mm,
            zt.end_z_mm,
            zt.min_accel_scale,
            zt.min_jerk_scale,
            zt.min_scv_scale,
        );
        let fe = self.cfg.foc_envelope;
        k2fast_engine_set_foc_envelope(
            self.engine,
            (fe.enabled && self.cfg.kinematics == KinematicsKind::CoreXY) as i32,
            fe.vbus_v,
            fe.eff_mass_kg,
            fe.orth_boost_max,
            fe.headroom_ratio,
        );
        if !self.engine.is_null() {
            let mut st = self.get_engine_state();
            st.th_max_velocity = self.cfg.max_velocity;
            st.th_max_accel = self.cfg.max_accel;
            st.th_max_jerk = self.cfg.max_jerk;
            st.th_square_corner_velocity = self.cfg.square_corner_velocity;
            st.th_min_cruise_ratio = self.cfg.minimum_cruise_ratio.clamp(0.0, 0.99);
            st.th_junction_deviation = jd;
            st.th_mcr_pseudo_accel = mcr_pa;
            self.set_engine_state(&st);
        }
        if has_mesh != 0 {
            k2fast_engine_set_mesh(
                self.engine,
                self.bed_mesh.active_grid.as_ptr(),
                self.bed_mesh.grid_x_cnt,
                self.bed_mesh.grid_y_cnt,
            );
        } else {
            k2fast_engine_set_mesh(self.engine, ptr::null(), 0, 0);
        }
        self.sync_exclude_objects_to_engine();
    }

    fn sync_exclude_objects_to_engine(&mut self) {
        let objs = &self.exclude_object.objects;
        if objs.is_empty() {
            k2fast_engine_set_objects(self.engine, ptr::null(), 0, ptr::null(), ptr::null(), ptr::null(), 0);
            return;
        }
        let mut blob = Vec::new();
        let mut offs = Vec::with_capacity(objs.len());
        let mut lens = Vec::with_capacity(objs.len());
        let mut excs = Vec::with_capacity(objs.len());
        for o in objs {
            offs.push(blob.len() as u32);
            lens.push(o.name.len() as u32);
            blob.extend_from_slice(o.name.as_bytes());
            let is_ex = self
                .exclude_object
                .excluded_objects
                .iter()
                .any(|e| e.eq_ignore_ascii_case(&o.name));
            excs.push(is_ex as u8);
        }
        k2fast_engine_set_objects(
            self.engine,
            blob.as_ptr(),
            blob.len(),
            offs.as_ptr(),
            lens.as_ptr(),
            excs.as_ptr(),
            objs.len(),
        );
    }

    pub fn get_engine_state(&self) -> K2FastSyncState {
        let mut st = K2FastSyncState::default();
        k2fast_engine_get_state(self.engine, &mut st);
        st
    }

    pub fn set_engine_state(&mut self, st: &K2FastSyncState) {
        k2fast_engine_set_state(self.engine, st);
    }

    pub fn print_time(&self) -> f64 {
        self.get_engine_state().print_time
    }

    pub fn position(&self) -> [f64; 4] {
        self.get_engine_state().th_commanded_pos
    }

    pub fn set_position(&mut self, pos: [f64; 4], homing_axes: &str) -> Result<(), McuError> {
        self.flush_step_generation()?;
        for ch in homing_axes.chars() {
            match ch.to_ascii_lowercase() {
                'x' => self.homed_axes[0] = true,
                'y' => self.homed_axes[1] = true,
                'z' => self.homed_axes[2] = true,
                _ => {}
            }
        }
        self.sync_engine_config();

        let mut st = self.get_engine_state();
        let pt = st.print_time;
        unsafe {
            trapq_set_position(self.xyz_trapq, pt, pos[0], pos[1], pos[2]);
            trapq_set_position(self.ext_trapq, pt, pos[3], 0.0, 0.5 * pos[3]);
        }
        for s in &mut self.steppers {
            s.set_position(pos[0], pos[1], pos[2]);
        }
        if let Some(ref mut es) = self.extruder_stepper {
            es.set_position(pos[3], 0.0, 0.5 * pos[3]);
        }

        st.th_commanded_pos = pos;
        st.bm_last_pos = pos;
        st.gm_last_pos = pos;
        st.ext_last_pos = pos[3];
        self.set_engine_state(&st);
        Ok(())
    }

    pub fn clear_homing_state(&mut self, axes: &str) {
        for ch in axes.chars() {
            match ch.to_ascii_lowercase() {
                'x' => self.homed_axes[0] = false,
                'y' => self.homed_axes[1] = false,
                'z' => self.homed_axes[2] = false,
                _ => {}
            }
        }
        self.sync_engine_config();
    }

    pub fn set_input_shaper(&mut self, cfg: InputShaperConfig) -> Result<(), McuError> {
        self.flush_step_generation()?;
        let (ax, tx) = cfg.x.shaper_type.compute_pulses(cfg.x.freq, cfg.x.damping_ratio);
        let (ay, ty) = cfg.y.shaper_type.compute_pulses(cfg.y.freq, cfg.y.damping_ratio);
        for s in &mut self.steppers {
            s.set_shaper_axis(b'x', &ax, &tx)?;
            s.set_shaper_axis(b'y', &ay, &ty)?;
        }
        if let Some(ref mut es) = self.extruder_stepper {
            es.set_extruder_shaper_axis(b'x', &ax, &tx)?;
            es.set_extruder_shaper_axis(b'y', &ay, &ty)?;
        }
        self.input_shaper = cfg;
        self.recalc_kin_flush_delay();
        let min_pt = self.prime_min_print_time();
        let mut st = self.get_engine_state();
        if st.special_queuing_state_active != 0 && min_pt > st.print_time {
            st.print_time = min_pt;
            self.set_engine_state(&st);
        }
        Ok(())
    }

    pub fn set_pressure_advance_viscoelastic(
        &mut self,
        shaper_sync: bool,
        fast_smooth_time: f64,
        slow_smooth_time: f64,
        slow_weight: f64,
        ve_lead: f64,
    ) -> Result<(), McuError> {
        self.flush_step_generation()?;
        let clean_fast = if fast_smooth_time.is_finite() {
            fast_smooth_time.clamp(0.0, 0.200)
        } else {
            0.0
        };
        let clean_slow = if slow_smooth_time.is_finite() {
            slow_smooth_time.clamp(0.0, 0.240)
        } else {
            0.0
        };
        let clean_w = if slow_weight.is_finite() {
            slow_weight.clamp(0.0, 0.50)
        } else {
            0.0
        };
        let clean_lead = if ve_lead.is_finite() {
            ve_lead.clamp(-0.040, 0.040)
        } else {
            0.0
        };
        if let Some(ref mut ec) = self.extruder_cfg {
            ec.pa_shaper_sync = shaper_sync;
            ec.pa_fast_smooth_time = clean_fast;
            ec.pa_slow_smooth_time = clean_slow;
            ec.pa_slow_weight = clean_w;
            ec.pa_ve_lead = clean_lead;
        }
        if let Some(ref mut es) = self.extruder_stepper {
            es.set_extruder_viscoelastic(
                shaper_sync,
                clean_fast,
                clean_slow,
                clean_w,
                clean_lead,
            );
        }
        self.recalc_kin_flush_delay();
        let min_pt = self.prime_min_print_time();
        let mut st = self.get_engine_state();
        if st.special_queuing_state_active != 0 && min_pt > st.print_time {
            st.print_time = min_pt;
            self.set_engine_state(&st);
        }
        Ok(())
    }

    pub fn set_extruder_time_offset(&mut self, time_offset: f64) -> Result<(), McuError> {
        self.flush_step_generation()?;
        let clean_to = if time_offset.is_finite() {
            time_offset.clamp(-0.025, 0.025)
        } else {
            0.0
        };
        if let Some(ref mut ec) = self.extruder_cfg {
            ec.time_offset = clean_to;
        }
        if let Some(ref mut es) = self.extruder_stepper {
            es.set_extruder_time_offset(clean_to);
        }
        self.recalc_kin_flush_delay();
        let min_pt = self.prime_min_print_time();
        let mut st = self.get_engine_state();
        if st.special_queuing_state_active != 0 && min_pt > st.print_time {
            st.print_time = min_pt;
            self.set_engine_state(&st);
        }
        Ok(())
    }

    pub fn set_pressure_advance(&mut self, pa: f64, smooth_time: f64) -> Result<(), McuError> {
        let (exp, vc) = self
            .extruder_cfg
            .as_ref()
            .map(|ec| (ec.pa_exponent, ec.pa_ref_velocity))
            .unwrap_or((1.0, 2.0));
        self.set_pressure_advance_nl(pa, smooth_time, exp, vc)
    }

    pub fn set_pressure_advance_nl(
        &mut self,
        pa: f64,
        smooth_time: f64,
        exponent: f64,
        ref_vel: f64,
    ) -> Result<(), McuError> {
        let pt = self.get_last_move_time()?;
        let clean_pa = pa.max(0.0);
        let clean_st = smooth_time.clamp(0.0, 0.200);
        let clean_exp = if exponent.is_finite() && exponent > 0.0 {
            exponent.clamp(0.25, 1.0)
        } else {
            1.0
        };
        let clean_vc = if ref_vel.is_finite() && ref_vel >= 0.0 {
            ref_vel
        } else {
            0.0
        };
        if let Some(ref mut ec) = self.extruder_cfg {
            ec.pressure_advance = clean_pa;
            ec.pressure_advance_smooth_time = clean_st;
            ec.pa_exponent = clean_exp;
            ec.pa_ref_velocity = clean_vc;
        }
        if let Some(ref mut es) = self.extruder_stepper {
            es.set_pressure_advance_nl(pt, clean_pa, clean_st, clean_exp, clean_vc);
        }
        self.recalc_kin_flush_delay();
        Ok(())
    }

    pub fn set_flow_droop(&mut self, beta: f64) -> Result<(), McuError> {
        self.flush_step_generation()?;
        let clean_beta = if beta.is_finite() {
            beta.clamp(-1.0e-3, 5.0e-3)
        } else {
            0.0
        };
        if let Some(ref mut ec) = self.extruder_cfg {
            ec.flow_droop_beta = clean_beta;
        }
        k2fast_engine_set_flow_droop(self.engine, clean_beta);
        Ok(())
    }

    pub fn flow_droop(&self) -> f64 {
        k2fast_engine_get_flow_droop(self.engine)
    }

    pub fn foc_envelope_stats(&self) -> (bool, u64, f64) {
        k2fast_engine_foc_envelope_stats(self.engine)
    }

    pub fn load_bed_mesh_profile(&mut self, profile: BedMeshProfile) -> Result<(), McuError> {
        self.flush_step_generation()?;
        self.bed_mesh.load_profile(profile)?;
        self.sync_engine_config();
        Ok(())
    }

    fn prime_min_print_time(&self) -> f64 {
        let now = get_monotonic();
        let est_pt = self.primary_mcu.estimated_print_time(now);
        let kin_restart = self.last_step_gen_time.max(est_pt) + 2.0 * self.kin_flush_delay;
        (est_pt + BUFFER_TIME_START).max(kin_restart)
    }

    fn ensure_active_motors_enabled(&mut self) -> Result<(), McuError> {
        let all_on = self
            .steppers
            .iter()
            .all(|s| self.stepper_enable.is_enabled(&s.name))
            && self
                .extruder_stepper
                .as_ref()
                .is_none_or(|e| self.stepper_enable.is_enabled(&e.name));
        if all_on {
            return Ok(());
        }
        self.flush_lookahead(false)?;
        let pt = self.print_time().max(self.prime_min_print_time());
        let names: Vec<String> = self
            .steppers
            .iter()
            .map(|s| s.name.clone())
            .chain(self.extruder_stepper.iter().map(|e| e.name.clone()))
            .collect();
        if self.stepper_enable.set_motors_enable(&names, pt, true)? {
            let mut st = self.get_engine_state();
            if pt > st.print_time {
                st.print_time = pt;
                self.set_engine_state(&st);
            }
        }
        Ok(())
    }

    /// Push a programmatic 4-axis `[x, y, z, e]` move at `speed` (mm/s) into the native
    /// `K2FastEngine` lookahead + 7-segment S-curve planner.
    pub fn move_to(&mut self, newpos: [f64; 4], speed: f64) -> Result<K2FastBlockResult, McuError> {
        self.ensure_active_motors_enabled()?;
        let prime_pt = self.prime_min_print_time();
        let mut st = K2FastSyncState::default();
        let mut res = K2FastBlockResult::default();
        let rc = k2fast_engine_push_toolhead_move(
            self.engine,
            newpos.as_ptr(),
            speed,
            prime_pt,
            &mut st,
            &mut res,
        );
        if rc < 0 {
            return Err(McuError::ConfigError(format!(
                "Move out of range or invalid: [{:.3}, {:.3}, {:.3}, {:.3}] @ {:.1}",
                newpos[0], newpos[1], newpos[2], newpos[3], speed
            )));
        }
        if res.did_emit_trapq != 0 {
            self.note_mcu_movequeue_activity(st.print_time);
            self.advance_active_streaming_steps()?;
        }
        Ok(res)
    }

    /// Push a G-code 4-axis `[x, y, z, e]` move in un-meshed G-code/toolhead coordinates through
    /// `[bed_mesh]` bicubic Z-splitting & Z-fade compensation (`stage_transform_move`) into the
    /// native `K2FastEngine` lookahead + 7-segment S-curve planner.
    pub fn move_gcode_to(
        &mut self,
        unmeshed_pos: [f64; 4],
        speed: f64,
    ) -> Result<K2FastBlockResult, McuError> {
        self.ensure_active_motors_enabled()?;
        let prime_pt = self.prime_min_print_time();
        let mut st = K2FastSyncState::default();
        let mut res = K2FastBlockResult::default();
        let rc = k2fast_engine_push_gcode_move(
            self.engine,
            unmeshed_pos.as_ptr(),
            speed,
            prime_pt,
            &mut st,
            &mut res,
        );
        if rc < 0 {
            return Err(McuError::ConfigError(format!(
                "Move out of range or invalid: [{:.3}, {:.3}, {:.3}, {:.3}] @ {:.1}",
                unmeshed_pos[0], unmeshed_pos[1], unmeshed_pos[2], unmeshed_pos[3], speed
            )));
        }
        if res.did_emit_trapq != 0 {
            self.note_mcu_movequeue_activity(st.print_time);
            self.advance_active_streaming_steps()?;
        }
        Ok(res)
    }

    /// Stream a raw G-code byte block (`G0`/`G1`/`G2`/`G3`/`G90`/`G91`/`G92`/`M82`/`M83`/
    /// `M204`/`SET_VELOCITY_LIMIT`/`EXCLUDE_OBJECT_*`) directly through `K2FastEngine` -> `TrapQ`.
    pub fn process_gcode_block(
        &mut self,
        gcode_bytes: &[u8],
        require_newline: bool,
    ) -> Result<K2FastBlockResult, McuError> {
        self.ensure_active_motors_enabled()?;
        let prime_pt = self.prime_min_print_time();
        let pause_pt = prime_pt + BUFFER_TIME_HIGH + self.cfg.buffer_headroom + 10.0;
        let mut st = K2FastSyncState::default();
        let mut res = K2FastBlockResult::default();
        let rc = k2fast_engine_process_block(
            self.engine,
            gcode_bytes.as_ptr(),
            gcode_bytes.len(),
            require_newline as i32,
            0,
            prime_pt,
            pause_pt,
            &mut st,
            &mut res,
        );
        if rc < 0 {
            return Err(McuError::ConfigError("k2fast_engine_process_block failed".into()));
        }
        if st.did_update_velocity_limits != 0 {
            if st.th_max_velocity > 0.0 {
                self.cfg.max_velocity = st.th_max_velocity;
            }
            if st.th_max_accel > 0.0 {
                self.cfg.max_accel = st.th_max_accel;
            }
            self.cfg.square_corner_velocity = st.th_square_corner_velocity;
            self.cfg.minimum_cruise_ratio = st.th_min_cruise_ratio;
            self.cfg.max_jerk = st.th_max_jerk;
            self.sync_engine_config();
        }
        if res.did_emit_trapq != 0 {
            self.note_mcu_movequeue_activity(st.print_time);
        }
        Ok(res)
    }

    /// Start capturing raw `K2TrapqSeg` segments appended to `self.xyz_trapq` (for verifying
    /// trapezoidal ramp durations `move_t` / `c2` and 7-segment S-curve cubic `c3` terms).
    pub fn start_recording_xyz_trapq_segs(&self) {
        recorded_trapq_map()
            .lock()
            .unwrap()
            .insert(self.xyz_trapq as usize, Vec::new());
        RECORD_TRAPQ_SEGS.store(true, Ordering::Release);
    }

    /// Drain and stop capturing raw `K2TrapqSeg` segments for `self.xyz_trapq`.
    pub fn take_recorded_xyz_trapq_segs(&self) -> Vec<K2TrapqSeg> {
        let mut guard = recorded_trapq_map().lock().unwrap();
        let out = guard.remove(&(self.xyz_trapq as usize)).unwrap_or_default();
        if guard.is_empty() {
            RECORD_TRAPQ_SEGS.store(false, Ordering::Release);
        }
        out
    }

    pub fn flush_lookahead(&mut self, lazy: bool) -> Result<K2FastBlockResult, McuError> {
        let prime_pt = self.prime_min_print_time();
        let mut st = K2FastSyncState::default();
        let mut res = K2FastBlockResult::default();
        let rc = k2fast_engine_flush_to_trapq(
            self.engine,
            lazy as i32,
            prime_pt,
            &mut st,
            &mut res,
        );
        if rc < 0 {
            return Err(McuError::ConfigError("k2fast_engine_flush_to_trapq failed".into()));
        }
        if res.did_emit_trapq != 0 {
            self.note_mcu_movequeue_activity(st.print_time);
        }
        if !lazy {
            let mut cur = self.get_engine_state();
            cur.special_queuing_state_active = 1;
            cur.junction_flush = BUFFER_TIME_HIGH + self.cfg.buffer_headroom;
            self.set_engine_state(&cur);
        }
        Ok(res)
    }

    pub fn note_mcu_movequeue_activity(&mut self, tp_time: f64) {
        let sg_time = tp_time + self.kin_flush_delay;
        if tp_time > self.need_flush_time {
            self.need_flush_time = tp_time;
        }
        if sg_time > self.need_step_gen_time {
            self.need_step_gen_time = sg_time;
        }
    }

    pub fn get_last_move_time(&mut self) -> Result<f64, McuError> {
        self.flush_step_generation()?;
        Ok(self.get_engine_state().print_time)
    }

    pub fn dwell(&mut self, delay: f64) -> Result<f64, McuError> {
        let pt = self.get_last_move_time()? + delay.max(0.0);
        let mut st = self.get_engine_state();
        st.print_time = pt;
        self.set_engine_state(&st);
        Ok(pt)
    }

    /// Refresh `steppersync_set_time` across all MCUs at `CLOCK_POLL_INTERVAL` (~1 Hz)
    /// using `sync_time = self.last_step_gen_time` (`motion_queuing.py:stats`) — never
    /// `flush_time` or `0.0`! Because `Toolhead` holds sole ownership of secondary MCU
    /// `calibrate_clock` once `bind_mcu_queues()` runs, pivoting `SecondarySync` at
    /// `self.last_step_gen_time` (the exact seam between already-queued 32-bit ticks in
    /// `StepCompress.queue` and steps about to be generated) guarantees strict clock
    /// monotonicity across both active streaming and idle periods.
    pub fn maybe_calibrate_clocks(&mut self) {
        let now = get_monotonic();
        let need_clock_cal = self.last_clock_calibrate_mono == 0.0
            || now >= self.last_clock_calibrate_mono + CLOCK_POLL_INTERVAL;
        if !need_clock_cal {
            return;
        }
        let sync_time = self.last_step_gen_time;
        unsafe {
            for (mcu, ss) in &self.mcu_steppersyncs {
                let (off, freq) = match &mcu.clocksync {
                    McuClockSync::Primary(prim) => {
                        prim.read().unwrap().calibrate_clock(sync_time, now)
                    }
                    McuClockSync::Secondary(sec) => {
                        sec.write().unwrap().calibrate_clock(sync_time, now)
                    }
                };
                steppersync_set_time(*ss, off, freq);
            }
        }
        self.last_clock_calibrate_mono = now;
    }

    /// Generate compressed `queue_step` / `set_next_step_dir` packets across all MCUs
    /// up to `(want_flush_time, want_step_gen_time)` (`motion_queuing.py:_advance_flush_time`).
    pub fn advance_flush_time(
        &mut self,
        want_flush_time: f64,
        want_step_gen_time: f64,
    ) -> Result<(), McuError> {
        let flush_time = want_flush_time.max(self.last_flush_time);
        let sg_time = want_step_gen_time.max(self.last_step_gen_time).max(flush_time);
        let clear_history_time = (flush_time - MOVE_HISTORY_EXPIRE).max(0.0);

        self.maybe_calibrate_clocks();
        unsafe {
            let failed =
                steppersyncmgr_gen_steps(self.ssm, flush_time, sg_time, clear_history_time);
            if !failed.is_null() {
                return Err(McuError::ConfigError(
                    "Internal error in steppersyncmgr_gen_steps".into(),
                ));
            }

            let trapq_free_time = sg_time - self.kin_flush_delay;
            if trapq_free_time > 0.0 {
                trapq_finalize_moves(self.xyz_trapq, trapq_free_time, clear_history_time);
                trapq_finalize_moves(self.ext_trapq, trapq_free_time, clear_history_time);
            }
        }

        self.last_flush_time = flush_time;
        self.last_step_gen_time = sg_time;
        Ok(())
    }

    /// Return `(ring_len, sum(min_move_t))` for un-flushed moves currently in `K2FastEngine`'s ring.
    #[inline]
    pub fn pending_ring_time(&self) -> (usize, f64) {
        k2fast_engine_pending_ring_time(self.engine)
    }

    /// Return `(trapq_ahead_sec, ring_sec, ring_len)` ahead of `est_pt` so `step_virtual_sdcard`
    /// can pace arbitrarily large G-code streams in strictly `O(1)` RAM while allowing un-flushed
    /// lookahead acceleration ramps in `ring` to reach a cruise plateau and flush into `TrapQ`.
    #[inline]
    pub fn buffered_ahead_split(&self, est_pt: f64) -> (f64, f64, usize) {
        let st = self.get_engine_state();
        let (ring_len, ring_t) = self.pending_ring_time();
        let trapq_ahead = (st.print_time.max(est_pt) - est_pt).max(0.0);
        (trapq_ahead, ring_t, ring_len)
    }

    /// Total motion duration (`TrapQ` + lookahead ring, in seconds) currently buffered ahead of `est_pt`.
    #[inline]
    pub fn buffered_ahead_time(&self, est_pt: f64) -> f64 {
        let (trapq_ahead, ring_t, _) = self.buffered_ahead_split(est_pt);
        trapq_ahead + ring_t
    }

    /// Schedule time for non-blocking lookahead-synchronized commands (`M106` / `M107` / `SET_FAN_SPEED`)
    /// so mid-layer cooling fan ramps synchronize with the queued move stream without forcing a `v = 0`
    /// `flush_lookahead(false)` stop or resetting `special_queuing_state_active = 1`.
    pub fn nonblocking_fan_print_time(&self) -> f64 {
        let st = self.get_engine_state();
        let (_, ring_t) = self.pending_ring_time();
        if st.special_queuing_state_active == 0 && st.print_time > 0.0 {
            st.print_time + ring_t
        } else {
            let min_pt = self.prime_min_print_time();
            (st.print_time.max(min_pt) + ring_t).max(min_pt)
        }
    }

    /// Advance compressed step generation strictly behind the Input Shaper / Pressure Advance
    /// lookahead horizon (`aggr_sg_time = need_step_gen_time - 2 * kin_flush_delay == print_time - kin_flush_delay`),
    /// matching `motion_queuing.py:_flush_handler` so subsequently appended `TrapQ` moves never
    /// overlap already-flushed `stepcompress` clocks.
    pub fn advance_active_streaming_steps(&mut self) -> Result<(), McuError> {
        let aggr_sg_time = self.need_step_gen_time - 2.0 * self.kin_flush_delay;
        if aggr_sg_time <= self.last_step_gen_time {
            return Ok(());
        }
        if self.primary_mcu.is_fileoutput() {
            if aggr_sg_time > self.last_step_gen_time + 0.250 {
                let want_flush = (aggr_sg_time - 0.250)
                    .max(self.last_flush_time)
                    .min(aggr_sg_time);
                self.advance_flush_time(want_flush, aggr_sg_time)?;
            }
            return Ok(());
        }
        let est_pt = self.primary_mcu.estimated_print_time(get_monotonic());
        let want_sg = (est_pt + 1.250).min(aggr_sg_time);
        if want_sg > self.last_step_gen_time {
            let want_flush = (want_sg - 0.250).max(self.last_flush_time).min(want_sg);
            self.advance_flush_time(want_flush, want_sg)?;
        }
        Ok(())
    }

    /// Drain the latest rate-limited buffer-underrun stall diagnostic message, if any.
    pub fn take_stall_diag(&mut self) -> Option<String> {
        self.pending_stall_diag.take()
    }

    /// Background lookahead & step-generation supervisor (`motion_queuing.py:_flush_handler` +
    /// `toolhead.py:_handle_step_flush` + `_priming_handler`):
    /// - Never prematurely flushes `< BUFFER_TIME_HIGH` (`2.0 s`) unprimed moves while `virtual_sdcard`
    ///   is actively streaming (`!is_idle_tick`).
    /// - Never generates steps past `print_time - kin_flush_delay` while `special_queuing_state_active == 0`.
    /// - Cleanly executes a runout flush (`flush_lookahead(false)` -> `special_queuing_state_active = 1`)
    ///   if the host move stream stalls within `BGFLUSH_LOW_TIME` (`200 ms`) of `aggr_sg_time` or on
    ///   an idle tick, guaranteeing the next move re-primes safely in the future.
    pub fn note_lookahead_step_generation(&mut self, is_idle_tick: bool) -> Result<(), McuError> {
        if self.primary_mcu.is_fileoutput() {
            if is_idle_tick {
                let (ring_n, _) = self.pending_ring_time();
                if ring_n > 0 {
                    self.flush_lookahead(false)?;
                }
                let target = self.need_step_gen_time;
                if target > self.last_step_gen_time || target > self.last_flush_time {
                    self.advance_flush_time(target, target)?;
                }
            } else {
                self.advance_active_streaming_steps()?;
            }
            return Ok(());
        }

        let st = self.get_engine_state();
        let (ring_n, _) = self.pending_ring_time();
        let est_pt = self.primary_mcu.estimated_print_time(get_monotonic());

        if st.special_queuing_state_active != 0 {
            if is_idle_tick && ring_n > 0 {
                self.flush_lookahead(false)?;
            }
            let want_flush = (est_pt + 1.000).min(self.need_step_gen_time);
            let want_sg = (est_pt + 1.250).min(self.need_step_gen_time);
            if want_flush > self.last_flush_time || want_sg > self.last_step_gen_time {
                self.advance_flush_time(want_flush, want_sg)?;
            }
            return Ok(());
        }

        // In `"main"` continuous streaming state (`special_queuing_state_active == 0`):
        let mut aggr_sg_time = self.need_step_gen_time - 2.0 * self.kin_flush_delay;
        if ring_n > 0 && est_pt + 1.250 >= aggr_sg_time {
            self.flush_lookahead(true)?;
            aggr_sg_time = self.need_step_gen_time - 2.0 * self.kin_flush_delay;
        }

        if !is_idle_tick && est_pt + BGFLUSH_LOW_TIME < aggr_sg_time {
            self.advance_active_streaming_steps()?;
        } else if is_idle_tick || est_pt + BGFLUSH_LOW_TIME >= aggr_sg_time {
            // Buffer running low or G-code input paused (`toolhead.py:_handle_step_flush`):
            // decelerate remaining lookahead ring smoothly to `v = 0` and re-enter `"NeedPrime"`
            // (`special_queuing_state_active = 1`) before generating steps into the `kin_flush_delay` tail!
            if !is_idle_tick {
                self.stalls = self.stalls.saturating_add(1);
                self.last_stall_print_time = est_pt;
                if self.stalls <= 20 || self.stalls % 10 == 0 {
                    self.pending_stall_diag = Some(format!(
                        "Toolhead buffer underrun stall #{}: est_pt={est_pt:.3}s print_time={:.3}s aggr_sg={aggr_sg_time:.3}s kin_flush={:.3}s ring_n={ring_n}",
                        self.stalls, st.print_time, self.kin_flush_delay
                    ));
                }
            }
            self.flush_lookahead(false)?;
            let want_flush = (est_pt + 1.000).min(self.need_step_gen_time);
            let want_sg = (est_pt + 1.250).min(self.need_step_gen_time);
            if want_flush > self.last_flush_time || want_sg > self.last_step_gen_time {
                self.advance_flush_time(want_flush, want_sg)?;
            }
        }
        Ok(())
    }

    /// Flush all pending lookahead moves into `TrapQ` and generate step pulses up to
    /// `need_step_gen_time` (`toolhead.py:flush_step_generation` + `motion_queuing.py:flush_all_steps`).
    pub fn flush_step_generation(&mut self) -> Result<(), McuError> {
        self.flush_lookahead(false)?;
        let target = self.need_step_gen_time;
        if target > self.last_step_gen_time || target > self.last_flush_time {
            self.advance_flush_time(target, target)?;
        }
        let min_pt = self.prime_min_print_time();
        let mut st = self.get_engine_state();
        if min_pt > st.print_time {
            st.print_time = min_pt;
        }
        st.special_queuing_state_active = 1;
        self.set_engine_state(&st);
        Ok(())
    }

    /// Wipe un-executed moves from `xyz_trapq` after a homing/probing drip move terminates early.
    pub fn wipe_xyz_trapq(&mut self) {
        unsafe {
            trapq_finalize_moves(
                self.xyz_trapq,
                k2chelper::NEVER_TIME,
                k2chelper::NEVER_TIME,
            );
        }
        self.need_flush_time = self.last_flush_time;
        self.need_step_gen_time = self.last_step_gen_time;
    }

    /// Clear any latched `SF_NEED_RESET`, reset `stepcompress` clock/dir state, and serialize
    /// `stepper_get_position` on `StepperSync`'s `CommandQueue` for every Z stepper right after
    /// `query_z_align` finishes driving Z GPIO pins directly outside `stepper.c`.
    pub fn resync_z_steppers_after_z_align(&mut self) -> Result<(), McuError> {
        let mut any_z = false;
        for st in &mut self.steppers {
            if st.is_active_axis(b'z') {
                st.reset_step_clock_after_homing()?;
                any_z = true;
            }
        }
        if !any_z {
            return Ok(());
        }
        let flush_t = self.last_flush_time;
        let sg_t = self.last_step_gen_time;
        self.advance_flush_time(flush_t, sg_t)?;
        for st in &mut self.steppers {
            if st.is_active_axis(b'z') {
                let _ = st.query_and_sync_mcu_position()?;
            }
        }
        Ok(())
    }

    /// Execute `G10` / `G11` firmware retraction directly on the active extruder.
    pub fn execute_firmware_retract(&mut self, retract: bool) -> Result<bool, McuError> {
        if retract {
            if self.firmware_retraction.is_retracted {
                return Ok(false);
            }
            let len = self.firmware_retraction.retract_length;
            let spd = self.firmware_retraction.retract_speed;
            if len > 0.0 {
                let mut pos = self.position();
                pos[3] -= len;
                self.move_to(pos, spd)?;
            }
            self.firmware_retraction.is_retracted = true;
            Ok(true)
        } else {
            if !self.firmware_retraction.is_retracted {
                return Ok(false);
            }
            let len = self.firmware_retraction.unretract_length();
            let spd = self.firmware_retraction.unretract_speed;
            if len > 0.0 {
                let mut pos = self.position();
                pos[3] += len;
                self.move_to(pos, spd)?;
            }
            self.firmware_retraction.is_retracted = false;
            Ok(true)
        }
    }

    /// Manually move a single stepper (`FORCE_MOVE` / `STEPPER_BUZZ` in `extras/force_move.py`).
    pub fn force_manual_move(
        &mut self,
        stepper_name: &str,
        dist: f64,
        speed: f64,
        accel: f64,
    ) -> Result<(), McuError> {
        if !dist.is_finite() || !speed.is_finite() || !accel.is_finite() {
            return Err(McuError::ConfigError(
                "FORCE_MOVE parameters must be finite".into(),
            ));
        }
        if speed <= 0.0 {
            return Err(McuError::ConfigError(
                "FORCE_MOVE VELOCITY must be > 0".into(),
            ));
        }
        if accel < 0.0 {
            return Err(McuError::ConfigError(
                "FORCE_MOVE ACCEL must be >= 0".into(),
            ));
        }
        if dist == 0.0 {
            return Ok(());
        }
        enum ForceTarget {
            Kin(usize),
            Extruder,
        }
        let target = if let Some(idx) = self.steppers.iter().position(|s| s.name == stepper_name) {
            ForceTarget::Kin(idx)
        } else if self
            .extruder_stepper
            .as_ref()
            .is_some_and(|es| es.name == stepper_name || stepper_name == "extruder")
        {
            ForceTarget::Extruder
        } else {
            return Err(McuError::ConfigError(format!(
                "Unknown stepper '{stepper_name}'"
            )));
        };

        self.flush_step_generation()?;
        let pt = self.get_last_move_time()?;
        self.stepper_enable
            .set_motors_enable(&[stepper_name.to_string()], pt, true)?;

        let (axis_r, accel_t, cruise_t, cruise_v) = calc_force_move_time(dist, speed, accel);
        let total_t = accel_t + cruise_t + accel_t;

        let (prev_sk, prev_tq) = match target {
            ForceTarget::Kin(s_idx) => {
                let prev_sk = self.steppers[s_idx].swap_kinematics(self.force_sk);
                let prev_tq = self.steppers[s_idx].set_trapq(self.force_trapq);
                self.steppers[s_idx].set_position(0.0, 0.0, 0.0);
                (prev_sk, prev_tq)
            }
            ForceTarget::Extruder => {
                let es = self.extruder_stepper.as_mut().unwrap();
                let prev_sk = es.swap_kinematics(self.force_sk);
                let prev_tq = es.set_trapq(self.force_trapq);
                es.set_position(0.0, 0.0, 0.0);
                (prev_sk, prev_tq)
            }
        };

        unsafe {
            trapq_append(
                self.force_trapq,
                pt,
                accel_t,
                cruise_t,
                accel_t,
                0.0,
                0.0,
                0.0,
                axis_r,
                0.0,
                0.0,
                0.0,
                cruise_v,
                accel,
            );
        }
        self.note_mcu_movequeue_activity(pt + total_t);
        let run_res = self
            .dwell(total_t)
            .and_then(|_| self.flush_step_generation());

        // Always restore original kinematics & trapq and wipe force_trapq even on error.
        match target {
            ForceTarget::Kin(s_idx) => {
                self.steppers[s_idx].set_trapq(prev_tq);
                self.steppers[s_idx].swap_kinematics(prev_sk);
            }
            ForceTarget::Extruder => {
                let es = self.extruder_stepper.as_mut().unwrap();
                es.set_trapq(prev_tq);
                es.swap_kinematics(prev_sk);
            }
        }
        unsafe {
            trapq_finalize_moves(self.force_trapq, f64::MAX, f64::MAX);
        }
        run_res
    }

    /// Non-destructive `force_stop_homing` hook (`0009-webhooks-force-stop-homing.patch`).
    pub fn force_stop_homing(&self) -> bool {
        if let Some(ref handle) = *self.active_drip.lock().unwrap() {
            handle.trigger();
            true
        } else {
            false
        }
    }

    pub fn is_homing_active(&self) -> bool {
        self.active_drip.lock().unwrap().is_some()
    }

    pub fn homing_abort_controller(&self) -> HomingAbortController {
        HomingAbortController {
            inner: Arc::clone(&self.active_drip),
        }
    }

    #[inline]
    pub fn filament_area_mm2(&self) -> f64 {
        if let Some(ref ec) = self.extruder_cfg {
            let r = 0.5 * ec.filament_diameter;
            (std::f64::consts::PI * r * r).max(0.5)
        } else {
            2.405_281_875
        }
    }

    /// Evaluate instantaneous volumetric flow `Q(t_sample)` (`mm^3/s`) directly from `ext_trapq`.
    pub fn flow_at_print_time(&self, t_sample: f64) -> f64 {
        if self.ext_trapq.is_null() {
            return 0.0;
        }
        let area = self.filament_area_mm2();
        let mut horizon = 0.0;
        let dx = unsafe {
            trapq_integrate_axis_x(self.ext_trapq, t_sample - 0.14, t_sample + 0.06, &mut horizon)
        };
        (dx / 0.20).max(0.0) * area
    }

    /// Return `true` if `ext_trapq` contains a retraction or high-speed unretract burst
    /// exceeding `max_normal_e_vel` (mm/s of filament) within `[start_time, end_time]`.
    pub fn ext_trapq_has_retract_or_burst(
        &self,
        start_time: f64,
        end_time: f64,
        max_normal_e_vel: f64,
    ) -> bool {
        if self.ext_trapq.is_null() {
            return false;
        }
        unsafe { trapq_has_retract_or_burst_x(self.ext_trapq, start_time, end_time, max_normal_e_vel) != 0 }
    }

    /// Return `(flow_q, prev_q, retract_transient)` at `t_sample`, flagging windows that overlap
    /// retractions or pure unretract bursts so `extrusion_health` never mistakes pillar hops for
    /// steady extrusion.
    pub fn steady_print_flow_at_print_time(&self, t_sample: f64) -> (f64, f64, bool) {
        let flow_q = self.flow_at_print_time(t_sample);
        let prev_q = self.flow_at_print_time(t_sample - 0.30);
        let retract_transient =
            self.ext_trapq_has_retract_or_burst(t_sample - 0.45, t_sample + 0.15, 15.0);
        (flow_q, prev_q, retract_transient)
    }

    /// Sample `(current_flow_mm3_s, predicted_flow_mm3_s)` across `ext_trapq` and `k2fast`'s
    /// pending lookahead ring so hotend thermal feedforward sees upcoming extrusion bursts
    /// `lead_s` seconds ahead of the nozzle thermistor.
    pub fn sample_volumetric_flow(
        &self,
        est_print_time: f64,
        lead_s: f64,
        window_s: f64,
    ) -> (f64, f64) {
        if self.ext_trapq.is_null() {
            return (0.0, 0.0);
        }
        let area = self.filament_area_mm2();
        let mut horizon = 0.0;
        let cur_dx = unsafe {
            trapq_integrate_axis_x(
                self.ext_trapq,
                est_print_time - 0.15,
                est_print_time + 0.05,
                &mut horizon,
            )
        };
        let cur_q = (cur_dx / 0.20).max(0.0) * area;

        let win = window_s.clamp(0.10, 3.0);
        let lead = lead_s.clamp(0.0, 5.0);
        let (ring_e, ring_dt) = k2fast_engine_pending_ring_flow_mm(self.engine);
        let total_horizon = horizon.max(est_print_time) + ring_dt.max(0.0);
        if total_horizon <= est_print_time + 0.02 {
            return (cur_q, 0.0);
        }

        let ideal_end = est_print_time + lead + 0.5 * win;
        let eval_end = ideal_end.min(total_horizon);
        let eval_start = (eval_end - win).max(est_print_time);
        let eval_dur = eval_end - eval_start;
        if eval_dur <= 0.02 {
            return (cur_q, cur_q);
        }

        // 1. Portion covered by flushed `ext_trapq` segments `[eval_start, min(eval_end, horizon)]`
        let tq_end = eval_end.min(horizon.max(eval_start));
        let mut net_e = 0.0;
        if tq_end > eval_start {
            let mut h2 = 0.0;
            net_e += unsafe {
                trapq_integrate_axis_x(self.ext_trapq, eval_start, tq_end, &mut h2)
            };
        }
        // 2. Portion extending into un-flushed `k2fast` lookahead ring
        if eval_end > horizon && ring_dt > 1.0e-4 {
            let ring_start = eval_start.max(horizon.max(est_print_time));
            let ring_overlap = (eval_end - ring_start).clamp(0.0, ring_dt);
            net_e += ring_e * (ring_overlap / ring_dt);
        }

        let pred_q = (net_e / eval_dur).max(0.0) * area;
        (cur_q, pred_q)
    }

    pub fn flow_cap_stats(&self) -> (u64, f64) {
        k2fast_engine_flow_cap_stats(self.engine)
    }

    pub fn reset_flow_cap_stats(&mut self) {
        k2fast_engine_reset_flow_cap_stats(self.engine);
    }
}

impl Drop for Toolhead {
    fn drop(&mut self) {
        if RECORD_TRAPQ_SEGS.load(Ordering::Relaxed) {
            let _ = self.take_recorded_xyz_trapq_segs();
        }
        for (mcu, _) in &self.mcu_steppersyncs {
            mcu.serial.disconnect();
        }
        unsafe {
            for s in &mut self.steppers {
                s.free_kinematics();
            }
            if let Some(ref mut es) = self.extruder_stepper {
                es.free_kinematics();
            }
            if !self.engine.is_null() {
                k2fast_engine_destroy(self.engine);
                self.engine = ptr::null_mut();
            }
            if !self.ssm.is_null() {
                steppersyncmgr_free(self.ssm);
                self.ssm = ptr::null_mut();
            }
            if !self.force_sk.is_null() {
                libc::free(self.force_sk as *mut c_void);
                self.force_sk = ptr::null_mut();
            }
            if !self.xyz_trapq.is_null() {
                trapq_free(self.xyz_trapq);
                self.xyz_trapq = ptr::null_mut();
            }
            if !self.ext_trapq.is_null() {
                trapq_free(self.ext_trapq);
                self.ext_trapq = ptr::null_mut();
            }
            if !self.force_trapq.is_null() {
                trapq_free(self.force_trapq);
                self.force_trapq = ptr::null_mut();
            }
        }
    }
}

fn calc_force_move_time(dist: f64, speed: f64, accel: f64) -> (f64, f64, f64, f64) {
    let (axis_r, d) = if dist < 0.0 {
        (-1.0, -dist)
    } else {
        (1.0, dist)
    };
    if accel <= 0.0 || d <= 0.0 {
        return (axis_r, 0.0, d / speed, speed);
    }
    let max_cv2 = d * accel;
    let cv = if max_cv2 < speed * speed {
        max_cv2.sqrt()
    } else {
        speed
    };
    let accel_t = cv / accel;
    let cruise_t = ((d - accel_t * cv) / cv).max(0.0);
    (axis_r, accel_t, cruise_t, cv)
}

// ============================================================================
// Multi-MCU Endstops & Homing (`mcu.py:MCU_trsync`, `MCU_endstop`, `extras/homing.py`)
// ============================================================================

pub type McuEndstop = HomingEndstop;

struct TrsyncSlot {
    mcu: Arc<Mcu>,
    oid: u32,
    tdm_addr: Arc<Mutex<usize>>,
    cq: *mut k2chelper::CommandQueue,
}

unsafe impl Send for TrsyncSlot {}
unsafe impl Sync for TrsyncSlot {}

pub struct HomingEndstop {
    pub name: String,
    pub mcu: Arc<Mcu>,
    pub endstop_oid: u32,
    pub pin: String,
    pub pullup: i32,
    pub invert: bool,
    td: *mut TrDispatch,
    trsyncs: Vec<TrsyncSlot>,
    trigger_state: Arc<(Mutex<Option<(u32, u64)>>, Condvar)>,
}

unsafe impl Send for HomingEndstop {}
unsafe impl Sync for HomingEndstop {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HomingResult {
    pub triggered: bool,
    pub forced_stop: bool,
    pub trigger_reason: u32,
    pub trigger_pos: [f64; 4],
    pub halt_pos: [f64; 4],
}

struct TrsyncActiveGuard {
    td: *mut TrDispatch,
    active_drip: Arc<Mutex<Option<Arc<DripAbortHandle>>>>,
    disarmed: bool,
}

impl TrsyncActiveGuard {
    fn stop_now(&mut self) {
        *self.active_drip.lock().unwrap() = None;
        if !self.disarmed {
            self.disarmed = true;
            if !self.td.is_null() {
                unsafe {
                    trdispatch_stop(self.td);
                }
            }
        }
    }
}

impl Drop for TrsyncActiveGuard {
    fn drop(&mut self) {
        self.stop_now();
    }
}

/// RAII guard matching upstream Klipper `InputShaper.disable_shaping()` / `enable_shaping()`
/// (`klippy/extras/input_shaper.py:191-198`) and K2 `0015-toolhead-scurve-profiles.patch:701-703`
/// (`submit_move.is_drip = True; submit_move.jerk = 0.0`): zeroes XY `shaper_sk` pulses, forces
/// trapezoidal drip mode (`max_jerk = 0.0` in both `ToolheadConfig` and `K2FastSyncState`), and
/// guarantees both `[input_shaper]` and `max_jerk` are restored even when `home_move` returns `Err`.
struct ScopedInputShaperDisable<'a> {
    toolhead: &'a mut Toolhead,
    saved_shaper: Option<InputShaperConfig>,
    saved_jerk: Option<f64>,
}

impl<'a> ScopedInputShaperDisable<'a> {
    fn new(toolhead: &'a mut Toolhead) -> Result<(Self, f64), McuError> {
        let pre_flush_delay = toolhead.kin_flush_delay;
        let has_shaper = toolhead.input_shaper.x.shaper_type != ShaperType::None
            || toolhead.input_shaper.y.shaper_type != ShaperType::None;
        let saved_shaper = if has_shaper {
            let prev = toolhead.input_shaper.clone();
            for s in &mut toolhead.steppers {
                let _ = s.set_shaper_axis(b'x', &[], &[]);
                let _ = s.set_shaper_axis(b'y', &[], &[]);
            }
            if let Some(ref mut es) = toolhead.extruder_stepper {
                let _ = es.set_extruder_shaper_axis(b'x', &[], &[]);
                let _ = es.set_extruder_shaper_axis(b'y', &[], &[]);
            }
            toolhead.input_shaper = InputShaperConfig::default();
            toolhead.recalc_kin_flush_delay();
            Some(prev)
        } else {
            None
        };

        let prev_cfg_jerk = toolhead.cfg.max_jerk;
        toolhead.cfg.max_jerk = 0.0;
        toolhead.sync_engine_config();

        Ok((
            Self {
                toolhead,
                saved_shaper,
                saved_jerk: Some(prev_cfg_jerk),
            },
            pre_flush_delay,
        ))
    }

    fn restore_now(&mut self) {
        if let Some(cfg) = self.saved_shaper.take() {
            let (ax, tx) = cfg
                .x
                .shaper_type
                .compute_pulses(cfg.x.freq, cfg.x.damping_ratio);
            let (ay, ty) = cfg
                .y
                .shaper_type
                .compute_pulses(cfg.y.freq, cfg.y.damping_ratio);
            for s in &mut self.toolhead.steppers {
                let _ = s.set_shaper_axis(b'x', &ax, &tx);
                let _ = s.set_shaper_axis(b'y', &ay, &ty);
            }
            if let Some(ref mut es) = self.toolhead.extruder_stepper {
                let _ = es.set_extruder_shaper_axis(b'x', &ax, &tx);
                let _ = es.set_extruder_shaper_axis(b'y', &ay, &ty);
            }
            self.toolhead.input_shaper = cfg;
            self.toolhead.recalc_kin_flush_delay();
        }
        if let Some(cfg_jerk) = self.saved_jerk.take() {
            self.toolhead.cfg.max_jerk = cfg_jerk;
            self.toolhead.sync_engine_config();
        }
    }
}

impl Deref for ScopedInputShaperDisable<'_> {
    type Target = Toolhead;

    fn deref(&self) -> &Self::Target {
        self.toolhead
    }
}

impl DerefMut for ScopedInputShaperDisable<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.toolhead
    }
}

impl Drop for ScopedInputShaperDisable<'_> {
    fn drop(&mut self) {
        self.restore_now();
    }
}

fn reconstruct_toolhead_pos(
    steppers: &[McuStepper],
    start_th_pos: [f64; 4],
    start_cmd_pos: &[f64],
    step_offsets: &[i64],
) -> [f64; 4] {
    let mut spos = Vec::with_capacity(steppers.len());
    for (idx, st) in steppers.iter().enumerate() {
        spos.push(start_cmd_pos[idx] + (step_offsets[idx] as f64) * st.step_dist);
    }

    let mut out = start_th_pos;

    // 1. Cartesian rails (including Z rail on CoreXY)
    let mut has_cart = [false; 3];
    for (idx, st) in steppers.iter().enumerate() {
        match st.kin_spec {
            StepperKinSpec::Cartesian(b'x') if !has_cart[0] => {
                out[0] = spos[idx];
                has_cart[0] = true;
            }
            StepperKinSpec::Cartesian(b'y') if !has_cart[1] => {
                out[1] = spos[idx];
                has_cart[1] = true;
            }
            StepperKinSpec::Cartesian(b'z') if !has_cart[2] => {
                out[2] = spos[idx];
                has_cart[2] = true;
            }
            _ => {}
        }
    }

    // 2. CoreXY (`a = x + y`, `b = x - y` => `x = 0.5 * (a + b)`, `y = 0.5 * (a - b)`)
    let corexy_plus = steppers
        .iter()
        .enumerate()
        .find(|(_, st)| matches!(st.kin_spec, StepperKinSpec::CoreXY(b'+')));
    let corexy_minus = steppers
        .iter()
        .enumerate()
        .find(|(_, st)| matches!(st.kin_spec, StepperKinSpec::CoreXY(b'-')));
    if corexy_plus.is_some() || corexy_minus.is_some() {
        let a = corexy_plus
            .map(|(idx, _)| spos[idx])
            .unwrap_or(start_th_pos[0] + start_th_pos[1]);
        let b = corexy_minus
            .map(|(idx, _)| spos[idx])
            .unwrap_or(start_th_pos[0] - start_th_pos[1]);
        out[0] = 0.5 * (a + b);
        out[1] = 0.5 * (a - b);
    }

    // 3. CoreXZ (`a = x + z`, `b = x - z` => `x = 0.5 * (a + b)`, `z = 0.5 * (a - b)`)
    let corexz_plus = steppers
        .iter()
        .enumerate()
        .find(|(_, st)| matches!(st.kin_spec, StepperKinSpec::CoreXZ(b'+')));
    let corexz_minus = steppers
        .iter()
        .enumerate()
        .find(|(_, st)| matches!(st.kin_spec, StepperKinSpec::CoreXZ(b'-')));
    if corexz_plus.is_some() || corexz_minus.is_some() {
        let a = corexz_plus
            .map(|(idx, _)| spos[idx])
            .unwrap_or(start_th_pos[0] + start_th_pos[2]);
        let b = corexz_minus
            .map(|(idx, _)| spos[idx])
            .unwrap_or(start_th_pos[0] - start_th_pos[2]);
        out[0] = 0.5 * (a + b);
        out[2] = 0.5 * (a - b);
    }

    out
}

impl HomingEndstop {
    pub fn new(
        name: &str,
        endstop_mcu: Arc<Mcu>,
        pin_params: &PinParams,
        stepper_mcus: &[Arc<Mcu>],
    ) -> Result<Self, McuError> {
        let td = unsafe { trdispatch_alloc() };
        if td.is_null() {
            return Err(McuError::ConfigError("trdispatch_alloc failed".into()));
        }
        let endstop_oid = endstop_mcu.create_oid();
        let pin = pin_params.pin.clone();
        let pullup = pin_params.pullup;
        endstop_mcu.register_config_callback(move |m| {
            m.add_config_cmd(
                format!("config_endstop oid={endstop_oid} pin={pin} pull_up={pullup}"),
                false,
                false,
            );
            m.add_config_cmd(
                format!(
                    "endstop_home oid={endstop_oid} clock=0 sample_ticks=0 sample_count=0 rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0"
                ),
                false,
                true,
            );
            Ok(())
        });

        let mut all_mcus = vec![Arc::clone(&endstop_mcu)];
        for sm in stepper_mcus {
            if !all_mcus.iter().any(|m| m.name == sm.name) {
                all_mcus.push(Arc::clone(sm));
            }
        }

        let trigger_state: Arc<(Mutex<Option<(u32, u64)>>, Condvar)> =
            Arc::new((Mutex::new(None), Condvar::new()));
        let mut trsyncs = Vec::with_capacity(all_mcus.len());

        for m in all_mcus {
            let tr_oid = m.create_oid();
            let cq = m.serial.alloc_command_queue();
            let tdm_addr = Arc::new(Mutex::new(0usize));
            let tdm_addr_cb = Arc::clone(&tdm_addr);
            let td_addr = td as usize;
            let cq_addr = cq as usize;
            let trig_cb = Arc::clone(&trigger_state);

            m.register_config_callback(move |mcu_ref| {
                mcu_ref.add_config_cmd(format!("config_trsync oid={tr_oid}"), false, false);
                mcu_ref.add_config_cmd(
                    format!(
                        "trsync_start oid={tr_oid} report_clock=0 report_ticks=0 expire_reason=0"
                    ),
                    false,
                    true,
                );
                let set_to_tag =
                    mcu_ref.lookup_command_tag("trsync_set_timeout oid=%c clock=%u")? as u32;
                let trig_tag =
                    mcu_ref.lookup_command_tag("trsync_trigger oid=%c reason=%c")? as u32;
                let state_tag = mcu_ref.lookup_command_tag(
                    "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u",
                )? as u32;

                let tdm = unsafe {
                    trdispatch_mcu_alloc(
                        td_addr as *mut TrDispatch,
                        mcu_ref.serial.serialqueue_ptr(),
                        cq_addr as *mut k2chelper::CommandQueue,
                        tr_oid,
                        set_to_tag,
                        trig_tag,
                        state_tag,
                    )
                };
                *tdm_addr_cb.lock().unwrap() = tdm as usize;

                let trig_inner = Arc::clone(&trig_cb);
                let cs = mcu_ref.clocksync.clone();
                mcu_ref
                    .serial
                    .register_response("trsync_state", Some(tr_oid), move |resp| {
                        if resp.msg.get_u32("can_trigger").unwrap_or(1) == 0 {
                            let reason = resp.msg.get_u32("trigger_reason").unwrap_or(0);
                            let c32 = resp.msg.get_u32("clock").unwrap_or(0);
                            let clk64 = cs.clock32_to_clock64(c32);
                            let (lock, cv) = &*trig_inner;
                            let mut g = lock.lock().unwrap();
                            if g.is_none() {
                                *g = Some((reason, clk64));
                                cv.notify_all();
                            }
                        }
                    });
                Ok(())
            });

            trsyncs.push(TrsyncSlot {
                mcu: m,
                oid: tr_oid,
                tdm_addr,
                cq,
            });
        }

        Ok(Self {
            name: name.to_string(),
            mcu: endstop_mcu,
            endstop_oid,
            pin: pin_params.pin.clone(),
            pullup: pin_params.pullup,
            invert: pin_params.invert,
            td,
            trsyncs,
            trigger_state,
        })
    }

    /// Query live endstop state (`QUERY_ENDSTOPS`). Returns `true` when triggered.
    pub fn query_state(&self) -> Result<bool, McuError> {
        if self.mcu.is_fileoutput() {
            return Ok(false);
        }
        let cmd = format!("endstop_query_state oid={}", self.endstop_oid);
        let cq = Some(self.trsyncs[0].cq);
        let resp = self.mcu.serial.send_with_response_cq(
            &cmd,
            "endstop_state",
            Some(self.endstop_oid),
            cq,
            self.mcu.command_timeout,
        )?;
        let pin_val = resp.msg.get_u32("pin_value").unwrap_or(0) != 0;
        Ok(pin_val ^ self.invert)
    }

    fn check_any_mcu_shutdown(&self, toolhead: &Toolhead) -> Option<McuError> {
        let check = |m: &Mcu| -> Option<McuError> {
            if m.is_shutdown() {
                Some(McuError::FirmwareShutdown {
                    mcu: m.name.clone(),
                    reason: m
                        .shutdown_reason()
                        .unwrap_or_else(|| "firmware reported is_shutdown=1".to_string()),
                })
            } else {
                None
            }
        };
        if let Some(err) = check(&toolhead.primary_mcu) {
            return Some(err);
        }
        if let Some(err) = check(&self.mcu) {
            return Some(err);
        }
        for ts in &self.trsyncs {
            if let Some(err) = check(&ts.mcu) {
                return Some(err);
            }
        }
        None
    }

    fn reset_unexecuted_drip_tail(toolhead: &mut Toolhead) {
        toolhead.wipe_xyz_trapq();
        k2fast_engine_reset_queue(toolhead.engine);
        k2fast_engine_set_flush_time(
            toolhead.engine,
            K2FAST_LOOKAHEAD_FLUSH_TIME.max(BUFFER_TIME_HIGH + toolhead.cfg.buffer_headroom),
        );
        let est_now = toolhead.primary_mcu.estimated_print_time(get_monotonic());
        let clamped_pt = toolhead.last_step_gen_time.max(est_now);
        let mut st = toolhead.get_engine_state();
        st.print_time = clamped_pt;
        st.special_queuing_state_active = 1;
        toolhead.set_engine_state(&st);
    }

    /// Compute per-microstep endstop polling interval (`HomingMove._calc_endstop_rate` in
    /// `upstream/klipper/klippy/extras/homing.py:55-66`): `(move_d / speed) / max_steps` across
    /// steppers attached to `self.trsyncs`, falling back to `0.001` (`1 ms`) when `max_steps <= 0.0`
    /// or `move_d <= 0.0` or `speed <= 0.0`.
    pub fn calc_endstop_rate(&self, toolhead: &Toolhead, target_pos: [f64; 4], speed: f64) -> f64 {
        if speed <= 0.0 {
            return 0.001;
        }
        let start_pos = toolhead.position();
        let dx = target_pos[0] - start_pos[0];
        let dy = target_pos[1] - start_pos[1];
        let dz = target_pos[2] - start_pos[2];
        let move_d = (dx * dx + dy * dy + dz * dz).sqrt();
        if move_d <= 0.0 {
            return 0.001;
        }
        let move_t = move_d / speed;
        let mut max_steps = 0.0f64;
        for st in &toolhead.steppers {
            if !self.trsyncs.iter().any(|t| t.mcu.name == st.mcu.name) || st.step_dist <= 0.0 {
                continue;
            }
            let p0 = st.calc_position_from_coord(start_pos[0], start_pos[1], start_pos[2]);
            let p1 = st.calc_position_from_coord(target_pos[0], target_pos[1], target_pos[2]);
            let steps = (p0 - p1).abs() / st.step_dist;
            if steps > max_steps {
                max_steps = steps;
            }
        }
        if max_steps <= 0.0 {
            0.001
        } else {
            move_t / max_steps
        }
    }

    /// Execute a synchronized multi-MCU homing/probing drip move toward `target_pos` at `speed`,
    /// supporting `force_stop_homing` (`0009-webhooks-force-stop-homing.patch`) and recovering
    /// exact inverse-kinematics `trigger_pos` and `halt_pos` (`klippy/extras/homing.py`).
    pub fn home_move(
        &self,
        toolhead: &mut Toolhead,
        target_pos: [f64; 4],
        speed: f64,
        sample_time: f64,
        sample_count: u32,
        rest_time: f64,
    ) -> Result<HomingResult, McuError> {
        toolhead.flush_step_generation()?;
        if let Some(err) = self.check_any_mcu_shutdown(toolhead) {
            return Err(err);
        }

        // Temporarily bypass `[input_shaper]` across the homing/probing drip move and guarantee
        // restoration on any exit path (`InputShaper.disable_shaping` / `enable_shaping`).
        let (mut th, pre_shaper_flush_delay) = ScopedInputShaperDisable::new(toolhead)?;
        th.ensure_active_motors_enabled()?;

        let start_th_pos = th.position();
        let mut moving_axes = [false; 3];
        for ax in 0..3 {
            moving_axes[ax] = (target_pos[ax] - start_th_pos[ax]).abs() > 1.0e-12;
        }

        let num_steppers = th.steppers.len();
        let mut start_mcu_pos = Vec::with_capacity(num_steppers);
        let mut start_cmd_pos = Vec::with_capacity(num_steppers);
        let mut participating = Vec::with_capacity(num_steppers);
        for st in &th.steppers {
            let mpos = st.get_mcu_position();
            start_mcu_pos.push(mpos);
            start_cmd_pos.push(st.mcu_to_commanded_position(mpos));
            let active_on_move = (0..3)
                .any(|ax| moving_axes[ax] && st.is_active_axis([b'x', b'y', b'z'][ax]))
                && self.trsyncs.iter().any(|t| t.mcu.name == st.mcu.name);
            participating.push(active_on_move);
        }

        // Prime `print_time` and dwell past any prior move's `kin_flush_delay` before computing
        // `start_pt` (`trsync_start` / `endstop_home`).
        let _ = th.prime_min_print_time();
        let cur_kin_delay = th.kin_flush_delay;
        th.dwell(
            HOMING_START_DELAY
                .max(pre_shaper_flush_delay)
                .max(cur_kin_delay),
        )?;
        let start_pt = th.get_last_move_time()?;
        *self.trigger_state.0.lock().unwrap() = None;

        let expire_timeout = if self.trsyncs.len() == 1 {
            TRSYNC_SINGLE_MCU_TIMEOUT
        } else {
            TRSYNC_TIMEOUT
        };

        // 1. Arm `trdispatch` and send `trsync_start` + `stepper_stop_on_trigger` + `trsync_set_timeout`
        //    + `endstop_home` strictly on each `TrsyncSlot`'s dedicated CommandQueue (`mcu.py:242-265,375-386`).
        let n_trsyncs = self.trsyncs.len().max(1);
        for (i, ts) in self.trsyncs.iter().enumerate() {
            let tdm = (*ts.tdm_addr.lock().unwrap()) as *mut TrDispatchMcu;
            let start_clock = ts.mcu.print_time_to_clock(start_pt);
            let expire_ticks = ts.mcu.seconds_to_clock(expire_timeout);
            let expire_clock = start_clock + expire_ticks;
            let report_ticks = ts.mcu.seconds_to_clock(expire_timeout * 0.3).max(1);
            let report_offset = (i as f64) / (n_trsyncs as f64);
            let report_clock = start_clock + ((report_ticks as f64) * report_offset + 0.5) as u64;
            let min_extend_ticks = ((report_ticks as f64) * 0.8 + 0.5) as u64;
            if !tdm.is_null() {
                unsafe {
                    trdispatch_mcu_setup(
                        tdm,
                        start_clock,
                        expire_clock,
                        expire_ticks,
                        min_extend_ticks,
                    );
                }
            }
            let start_cmd = format!(
                "trsync_start oid={} report_clock={} report_ticks={} expire_reason={}",
                ts.oid,
                report_clock as u32,
                report_ticks as u32,
                TRSYNC_REASON_COMMS_TIMEOUT
            );
            ts.mcu
                .serial
                .send_command_str_cq(&start_cmd, 0, start_clock, Some(ts.cq))?;

            for (idx, st) in th.steppers.iter().enumerate() {
                if participating[idx] && st.mcu.name == ts.mcu.name {
                    let stop_cmd =
                        format!("stepper_stop_on_trigger oid={} trsync_oid={}", st.oid, ts.oid);
                    st.mcu
                        .serial
                        .send_command_str_cq(&stop_cmd, 0, 0, Some(ts.cq))?;
                }
            }

            let timeout_cmd = format!(
                "trsync_set_timeout oid={} clock={}",
                ts.oid, expire_clock as u32
            );
            ts.mcu
                .serial
                .send_command_str_cq(&timeout_cmd, 0, start_clock, Some(ts.cq))?;
        }

        let drip_handle = DripAbortHandle::new();
        *th.active_drip.lock().unwrap() = Some(Arc::clone(&drip_handle));
        unsafe {
            trdispatch_start(self.td, TRSYNC_REASON_HOST_REQUEST);
        }
        let mut tr_guard = TrsyncActiveGuard {
            td: self.td,
            active_drip: Arc::clone(&th.active_drip),
            disarmed: false,
        };

        let ts0 = &self.trsyncs[0];
        let primary_tr_oid = ts0.oid;
        let home_clock = self.mcu.print_time_to_clock(start_pt);
        let sample_ticks = self.mcu.seconds_to_clock(sample_time);
        let rate = self.calc_endstop_rate(&th, target_pos, speed);
        let effective_rest_time = if rest_time <= 0.0 {
            rate
        } else {
            rest_time.min(rate)
        };
        let eff_freq = match &self.mcu.clocksync {
            McuClockSync::Primary(p) => p.read().unwrap().mcu_freq,
            McuClockSync::Secondary(s) => s.read().unwrap().clock_adj.1,
        };
        let rest_ticks = ((effective_rest_time.max(0.0) * eff_freq).round() as u64).max(1);
        let trigger_pin_val = (!self.invert) as u8;
        let home_cmd = format!(
            "endstop_home oid={} clock={} sample_ticks={} sample_count={} rest_ticks={} pin_value={} trsync_oid={} trigger_reason={}",
            self.endstop_oid,
            home_clock as u32,
            sample_ticks as u32,
            sample_count.max(1),
            rest_ticks as u32,
            trigger_pin_val,
            primary_tr_oid,
            TRSYNC_REASON_ENDSTOP_HIT
        );
        self.mcu
            .serial
            .send_command_str_cq(&home_cmd, 0, home_clock, Some(ts0.cq))?;

        // `homing.py:HOMING_START_DELAY` + `toolhead.py:drip_move`: ensure stepper pulses cannot
        // begin before `trsync_start`/`endstop_home` `start_clock`.
        let post_arm_kin_delay = th.kin_flush_delay;
        let move_start_pt = th.dwell(HOMING_START_DELAY.max(post_arm_kin_delay))?;

        // 2. Queue the move, flush `(move_start_pt - SDS_CHECK_TIME, move_start_pt)` (`motion_queuing.py:271`),
        //    and drip-flush segments until trigger, end_time, `force_stop_homing`, or MCU shutdown!
        th.last_drip_max_jerk = th.cfg.max_jerk.max(th.get_engine_state().th_max_jerk);
        th.move_to(target_pos, speed)?;
        th.flush_lookahead(false)?;
        let move_end_pt = th.print_time();
        let mut flush_pt = move_start_pt.min(move_end_pt);
        th.advance_flush_time((flush_pt - SDS_CHECK_TIME).max(0.0), flush_pt)?;

        let mut forced_stop = false;
        while flush_pt < move_end_pt {
            if let Some(err) = self.check_any_mcu_shutdown(&th) {
                tr_guard.stop_now();
                Self::reset_unexecuted_drip_tail(&mut th);
                return Err(err);
            }
            if drip_handle.is_aborted() {
                forced_stop = true;
                break;
            }
            if self.trigger_state.0.lock().unwrap().is_some() {
                break;
            }
            let now = get_monotonic();
            let est_pt = th.primary_mcu.estimated_print_time(now);
            let wait_s = flush_pt - est_pt - DRIP_TIME;
            if wait_s > 0.0 && !th.primary_mcu.is_fileoutput() {
                drip_handle.wait_for(Duration::from_secs_f64(wait_s.min(0.015)));
                continue;
            }
            flush_pt = (flush_pt + DRIP_SEGMENT_TIME).min(move_end_pt);
            th.note_mcu_movequeue_activity(flush_pt);
            th.advance_flush_time((flush_pt - SDS_CHECK_TIME).max(0.0), flush_pt)?;
        }

        if let Some(err) = self.check_any_mcu_shutdown(&th) {
            tr_guard.stop_now();
            Self::reset_unexecuted_drip_tail(&mut th);
            return Err(err);
        }

        // Flush `flush_pt + kin_flush_delay` (`motion_queuing.py:289`).
        let post_drip_pt = if forced_stop {
            flush_pt
        } else {
            flush_pt + th.kin_flush_delay
        };
        th.advance_flush_time(post_drip_pt, post_drip_pt)?;

        // Wait until either `trsync_state` triggers, `force_stop_homing` aborts, MCU shuts down,
        // or physical `print_time` reaches `move_end_pt` (`TriggerDispatch.wait_end`).
        if !forced_stop
            && !self.mcu.is_fileoutput()
            && self.trigger_state.0.lock().unwrap().is_none()
        {
            let init_est_pt = th.primary_mcu.estimated_print_time(get_monotonic());
            let hard_deadline = Instant::now()
                + Duration::from_secs_f64(((move_end_pt - init_est_pt).max(0.0)) + 5.0);
            let mut g = self.trigger_state.0.lock().unwrap();
            while g.is_none() && Instant::now() < hard_deadline && !drip_handle.is_aborted() {
                if let Some(err) = self.check_any_mcu_shutdown(&th) {
                    drop(g);
                    tr_guard.stop_now();
                    Self::reset_unexecuted_drip_tail(&mut th);
                    return Err(err);
                }
                let est_pt = th.primary_mcu.estimated_print_time(get_monotonic());
                let rem_pt = (move_end_pt + 0.015) - est_pt;
                if rem_pt <= 0.0 {
                    break;
                }
                let slice = Duration::from_secs_f64(rem_pt.min(0.015))
                    .min(hard_deadline.saturating_duration_since(Instant::now()));
                if slice.is_zero() {
                    break;
                }
                let (ng, _) = self.trigger_state.1.wait_timeout(g, slice).unwrap();
                g = ng;
            }
            if drip_handle.is_aborted() {
                forced_stop = true;
            }
        }

        if let Some(err) = self.check_any_mcu_shutdown(&th) {
            tr_guard.stop_now();
            Self::reset_unexecuted_drip_tail(&mut th);
            return Err(err);
        }

        // 3. Disarm `endstop_home` on `ts0.cq`, stop `trdispatch`, and synchronously query
        //    `trsync_trigger -> trsync_state` on each `ts.cq` BEFORE `note_homing_end()` resets
        //    stepper clocks (`mcu.py:273-277,388-395`).
        let disarm_cmd = format!(
            "endstop_home oid={} clock=0 sample_ticks=0 sample_count=0 rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0",
            self.endstop_oid
        );
        let _ = self
            .mcu
            .serial
            .send_command_str_cq(&disarm_cmd, 0, 0, Some(ts0.cq));

        tr_guard.stop_now();

        let async_trig = *self.trigger_state.0.lock().unwrap();
        let mut stop_reasons = Vec::with_capacity(self.trsyncs.len());
        for ts in &self.trsyncs {
            if ts.mcu.is_fileoutput() {
                stop_reasons.push(TRSYNC_REASON_ENDSTOP_HIT);
            } else {
                let trig_cmd = format!(
                    "trsync_trigger oid={} reason={}",
                    ts.oid, TRSYNC_REASON_HOST_REQUEST
                );
                let resp = match ts.mcu.serial.send_with_response_cq(
                    &trig_cmd,
                    "trsync_state",
                    Some(ts.oid),
                    Some(ts.cq),
                    ts.mcu.command_timeout,
                ) {
                    Ok(r) => r,
                    Err(e) => {
                        Self::reset_unexecuted_drip_tail(&mut th);
                        return Err(e);
                    }
                };
                let r = resp
                    .msg
                    .get_u32("trigger_reason")
                    .unwrap_or(TRSYNC_REASON_HOST_REQUEST);
                stop_reasons.push(r);
            }
        }

        let mut reason = if let Some(&err_r) = stop_reasons
            .iter()
            .find(|&&r| r >= TRSYNC_REASON_COMMS_TIMEOUT && r != TRSYNC_REASON_HOST_REQUEST && r != TRSYNC_REASON_PAST_END_TIME)
        {
            err_r
        } else if matches!(async_trig, Some((TRSYNC_REASON_COMMS_TIMEOUT, _))) {
            TRSYNC_REASON_COMMS_TIMEOUT
        } else if stop_reasons.first().copied() == Some(TRSYNC_REASON_ENDSTOP_HIT)
            || matches!(async_trig, Some((TRSYNC_REASON_ENDSTOP_HIT, _)))
        {
            TRSYNC_REASON_ENDSTOP_HIT
        } else {
            stop_reasons
                .first()
                .copied()
                .unwrap_or(TRSYNC_REASON_HOST_REQUEST)
        };

        if reason == TRSYNC_REASON_COMMS_TIMEOUT {
            // Still reset steppers so toolhead is not wedged after a comms timeout
            Self::reset_unexecuted_drip_tail(&mut th);
            for (idx, st) in th.steppers.iter_mut().enumerate() {
                if participating[idx] {
                    let _ = st.note_homing_end();
                }
            }
            return Err(McuError::Timeout(
                "Communication timeout during homing (trsync)".into(),
            ));
        }

        let triggered = reason == TRSYNC_REASON_ENDSTOP_HIT && !forced_stop;
        if !triggered && !forced_stop && reason == TRSYNC_REASON_HOST_REQUEST {
            reason = TRSYNC_REASON_PAST_END_TIME;
        } else if forced_stop {
            reason = TRSYNC_REASON_HOST_REQUEST;
        }

        // 4. Wipe remaining un-dripped `TrapQ` segments, reset participating steppers, and query
        //    post-trigger MCU step counts (`note_homing_end`) + `endstop_query_state` trigger clock!
        Self::reset_unexecuted_drip_tail(&mut th);

        // 4a. Flush remaining stepcompress buffers into `stepcompress.history` and queue
        //     `reset_step_clock oid=%c clock=0` onto `serialqueue` immediately after `trsync_trigger`
        //     — WITHOUT calling `query_and_sync_mcu_position` yet so `stepcompress_set_last_position`
        //     cannot shadow `trig_clk64` with a 0-step `halt_pos` marker!
        for (idx, st) in th.steppers.iter_mut().enumerate() {
            if participating[idx] {
                st.reset_step_clock_after_homing()?;
            }
        }
        let flush_t = th.last_flush_time;
        let sg_t = th.last_step_gen_time;
        th.advance_flush_time(flush_t, sg_t)?;

        // 4b. Query `endstop_query_state` -> `trig_time` and look up `find_past_mcu_position`
        //     against the un-overwritten `stepcompress.history`!
        let trig_time_opt = if triggered {
            if self.mcu.is_fileoutput() {
                Some(move_end_pt)
            } else {
                let qcmd = format!("endstop_query_state oid={}", self.endstop_oid);
                let eresp = self.mcu.serial.send_with_response_cq(
                    &qcmd,
                    "endstop_state",
                    Some(self.endstop_oid),
                    Some(ts0.cq),
                    self.mcu.command_timeout,
                )?;
                let next_clk32 = eresp.msg.get_u32("next_clock").unwrap_or(0);
                let next_clk64 = self.mcu.clock32_to_clock64(next_clk32);
                let trig_clk64 = next_clk64.saturating_sub(rest_ticks);
                Some(self.mcu.clock_to_print_time(trig_clk64))
            }
        } else {
            None
        };

        let mut pre_trig_offsets: Option<Vec<i64>> = None;
        if let Some(trig_time) = trig_time_opt {
            if !self.mcu.is_fileoutput() {
                let mut toff = vec![0i64; num_steppers];
                for (idx, st) in th.steppers.iter().enumerate() {
                    if participating[idx] {
                        let trig_mcu = st.find_past_mcu_position(trig_time);
                        toff[idx] = trig_mcu - start_mcu_pos[idx];
                    }
                }
                pre_trig_offsets = Some(toff);
            }
        }

        // 4c. Query post-trigger MCU step counts (`stepper_get_position`) and install
        //     `stepcompress_set_last_position(clock, halt_mcu)` for participating steppers.
        let mut halt_offsets = vec![0i64; num_steppers];
        for (idx, st) in th.steppers.iter_mut().enumerate() {
            if participating[idx] {
                let halt_mcu = st.query_and_sync_mcu_position()?;
                halt_offsets[idx] = halt_mcu - start_mcu_pos[idx];
            }
        }
        let trig_offsets = pre_trig_offsets.unwrap_or_else(|| halt_offsets.clone());

        let post_home_now = get_monotonic();
        let post_home_est = th.primary_mcu.estimated_print_time(post_home_now);
        if post_home_est > th.last_step_gen_time {
            th.last_step_gen_time = post_home_est;
            th.last_flush_time = post_home_est;
            th.need_step_gen_time = post_home_est;
            th.need_flush_time = post_home_est;
        }
        {
            let clamped_pt = th.last_step_gen_time.max(post_home_est);
            let mut st = th.get_engine_state();
            st.print_time = clamped_pt;
            st.special_queuing_state_active = 1;
            th.set_engine_state(&st);
        }

        let halt_pos = reconstruct_toolhead_pos(
            &th.steppers,
            start_th_pos,
            &start_cmd_pos,
            &halt_offsets,
        );
        let trigger_pos = if triggered {
            reconstruct_toolhead_pos(
                &th.steppers,
                start_th_pos,
                &start_cmd_pos,
                &trig_offsets,
            )
        } else {
            halt_pos
        };

        // Restore `[input_shaper]` + `kin_flush_delay` BEFORE `set_position` primes the
        // `trapq_set_position` sentinel for subsequent shaped motion!
        th.restore_now();
        th.set_position(halt_pos, "")?;

        Ok(HomingResult {
            triggered,
            forced_stop,
            trigger_reason: reason,
            trigger_pos,
            halt_pos,
        })
    }
}

impl Drop for HomingEndstop {
    fn drop(&mut self) {
        unsafe {
            if !self.td.is_null() && !self.trsyncs.iter().any(|t| t.mcu.serial.is_closed()) {
                trdispatch_stop(self.td);
            }
            for ts in &self.trsyncs {
                let ptr = (*ts.tdm_addr.lock().unwrap()) as *mut c_void;
                if !ptr.is_null() {
                    libc::free(ptr);
                }
            }
            if !self.td.is_null() {
                libc::free(self.td as *mut c_void);
                self.td = ptr::null_mut();
            }
        }
    }
}

// Unused placeholder cleanup: note `McuEndstop` above was superseded by `HomingEndstop`;
// re-export `pub type McuEndstopAlias = HomingEndstop` via `HomingEndstop` directly.

// ============================================================================
// `ZTilt` (`extras/z_tilt.py` + `0005-z-tilt-save-apply.patch`)
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
struct SavedZTiltJson {
    adjustments: Vec<f64>,
}

pub struct ZTilt {
    pub z_positions: Vec<[f64; 2]>,
    pub probe_points: Vec<[f64; 2]>,
    pub speed: f64,
    pub horizontal_move_z: f64,
    pub max_retries: u32,
    pub retry_tolerance: f64,
    pub saved_path: PathBuf,
    pub applied: bool,
    pub last_adjustments: Vec<f64>,
}

impl ZTilt {
    pub fn new(
        z_positions: Vec<[f64; 2]>,
        probe_points: Vec<[f64; 2]>,
        speed: f64,
        horizontal_move_z: f64,
        max_retries: u32,
        retry_tolerance: f64,
        saved_path: impl Into<PathBuf>,
    ) -> Result<Self, McuError> {
        if z_positions.len() < 2 || probe_points.len() < 2 {
            return Err(McuError::ConfigError(
                "z_tilt requires at least 2 z_positions and 2 probe points".into(),
            ));
        }
        Ok(Self {
            z_positions,
            probe_points,
            speed: speed.max(1.0),
            horizontal_move_z,
            max_retries,
            retry_tolerance,
            saved_path: saved_path.into(),
            applied: false,
            last_adjustments: Vec::new(),
        })
    }

    /// Solve least-squares plane `z = z_adjust + x_adjust * x + y_adjust * y` over `probed_xyz`
    /// (handling both 2-point collinear `Y` like K2 Plus `(5, 175), (345, 175)` and general 2D `N >= 3`!)
    /// and return per-Z-stepper adjustments `[x * x_adjust + y * y_adjust + z_adjust]`.
    pub fn solve_adjustments(&self, probed_xyz: &[[f64; 3]]) -> Result<Vec<f64>, McuError> {
        if probed_xyz.len() < 2 {
            return Err(McuError::ConfigError(
                "z_tilt requires at least 2 probed points".into(),
            ));
        }
        let n = probed_xyz.len() as f64;
        let mean_x = probed_xyz.iter().map(|p| p[0]).sum::<f64>() / n;
        let mean_y = probed_xyz.iter().map(|p| p[1]).sum::<f64>() / n;
        let mean_z = probed_xyz.iter().map(|p| p[2]).sum::<f64>() / n;

        let mut sxx = 0.0;
        let mut syy = 0.0;
        let mut sxy = 0.0;
        let mut sxz = 0.0;
        let mut syz = 0.0;
        for p in probed_xyz {
            let dx = p[0] - mean_x;
            let dy = p[1] - mean_y;
            let dz = p[2] - mean_z;
            sxx += dx * dx;
            syy += dy * dy;
            sxy += dx * dy;
            sxz += dx * dz;
            syz += dy * dz;
        }

        let det = sxx * syy - sxy * sxy;
        let (x_adj, y_adj) = if det.abs() > 1.0e-9 {
            ((sxz * syy - syz * sxy) / det, (syz * sxx - sxz * sxy) / det)
        } else if sxx > 1.0e-9 {
            // Underdetermined in Y (e.g. 2 points at identical Y = 175 on K2 Plus!)
            (sxz / sxx, 0.0)
        } else if syy > 1.0e-9 {
            (0.0, syz / syy)
        } else {
            (0.0, 0.0)
        };
        let z_adj = mean_z - x_adj * mean_x - y_adj * mean_y;

        Ok(self
            .z_positions
            .iter()
            .map(|&[zx, zy]| zx * x_adj + zy * y_adj + z_adj)
            .collect())
    }

    /// Independent Z stepper leveling move (`ZAdjustHelper.adjust_steppers`) + atomic persistence
    /// to `hark_z_tilt.json` (`0005-z-tilt-save-apply.patch`).
    pub fn adjust_steppers(
        &mut self,
        toolhead: &mut Toolhead,
        adjustments: &[f64],
        speed: f64,
        persist_save: bool,
    ) -> Result<(), McuError> {
        let z_indices: Vec<usize> = toolhead
            .steppers
            .iter()
            .enumerate()
            .filter_map(|(idx, s)| s.is_active_axis(b'z').then_some(idx))
            .collect();
        if z_indices.len() != adjustments.len() {
            return Err(McuError::ConfigError(format!(
                "z_tilt expected {} Z steppers, found {}",
                adjustments.len(),
                z_indices.len()
            )));
        }

        self.last_adjustments = adjustments.to_vec();
        let mut curpos = toolhead.position();
        toolhead.flush_step_generation()?;
        let main_tq = toolhead.xyz_trapq;
        for &zi in &z_indices {
            toolhead.steppers[zi].set_trapq(ptr::null_mut());
        }

        let mut order: Vec<(f64, usize)> = adjustments
            .iter()
            .copied()
            .zip(z_indices.iter().copied())
            .map(|(a, zi)| (-a, zi))
            .collect();
        order.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

        let first_off = order[0].0;
        let z_low = curpos[2] - first_off;
        for i in 0..(order.len() - 1) {
            let (_, cur_zi) = order[i];
            let (next_off, _) = order[i + 1];
            toolhead.flush_step_generation()?;
            toolhead.steppers[cur_zi].set_trapq(main_tq);
            curpos[2] = z_low + next_off;
            if let Err(e) = toolhead.move_to(curpos, speed) {
                toolhead.flush_step_generation()?;
                for &zi in &z_indices {
                    toolhead.steppers[zi].set_trapq(main_tq);
                }
                return Err(e);
            }
            toolhead.set_position(curpos, "")?;
        }

        let (_, last_zi) = *order.last().unwrap();
        toolhead.flush_step_generation()?;
        toolhead.steppers[last_zi].set_trapq(main_tq);
        curpos[2] += first_off;
        toolhead.set_position(curpos, "")?;
        self.applied = true;

        if persist_save {
            self.save_adjustments(adjustments)?;
        }
        Ok(())
    }

    pub fn save_adjustments(&self, adjustments: &[f64]) -> Result<(), McuError> {
        let rounded: Vec<f64> = adjustments
            .iter()
            .map(|&a| (a * 100_000.0).round() / 100_000.0)
            .collect();
        let payload = serde_json::to_vec(&SavedZTiltJson {
            adjustments: rounded,
        })
        .map_err(|e| McuError::Io(e.to_string()))?;
        atomic_write_file(&self.saved_path, &payload)
    }

    pub fn load_saved(&self) -> Option<Vec<f64>> {
        let bytes = fs::read(&self.saved_path).ok()?;
        let parsed: SavedZTiltJson = serde_json::from_slice(&bytes).ok()?;
        if parsed.adjustments.len() == self.z_positions.len()
            && parsed.adjustments.iter().all(|a| a.is_finite())
        {
            Some(parsed.adjustments)
        } else {
            None
        }
    }

    pub fn has_valid_saved(&self, max_limit: f64) -> bool {
        self.load_saved().is_some_and(|adj| {
            let worst = adj.iter().map(|a| a.abs()).fold(0.0f64, f64::max);
            worst <= max_limit
        })
    }

    /// `Z_TILT_APPLY_SAVED` (`0005-z-tilt-save-apply.patch`).
    pub fn apply_saved(
        &mut self,
        toolhead: &mut Toolhead,
        max_limit: f64,
        lift_speed: f64,
    ) -> Result<Vec<f64>, McuError> {
        self.apply_saved_with_status(toolhead, max_limit, lift_speed, false)
    }

    pub fn apply_saved_with_status(
        &mut self,
        toolhead: &mut Toolhead,
        max_limit: f64,
        lift_speed: f64,
        mark_applied: bool,
    ) -> Result<Vec<f64>, McuError> {
        let adj = self.load_saved().ok_or_else(|| {
            McuError::ConfigError("No saved Z tilt (run Z_TILT_ADJUST first)".into())
        })?;
        let worst = adj.iter().map(|a| a.abs()).fold(0.0f64, f64::max);
        if worst > max_limit {
            return Err(McuError::ConfigError(format!(
                "Saved Z tilt {adj:?} is over {max_limit:.2} mm: run Z_TILT_ADJUST instead"
            )));
        }
        self.adjust_steppers(toolhead, &adj, lift_speed, false)?;
        self.applied = mark_applied;
        Ok(adj)
    }

    pub fn note_motor_off(&mut self) {
        self.applied = false;
    }
}

fn atomic_write_file(path: &Path, data: &[u8]) -> Result<(), McuError> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| McuError::Io(format!("create_dir_all({parent:?}): {e}")))?;
    }
    let tmp = path.with_extension("json.tmp");
    let mut f =
        File::create(&tmp).map_err(|e| McuError::Io(format!("create({tmp:?}) failed: {e}")))?;
    f.write_all(data)
        .map_err(|e| McuError::Io(format!("write({tmp:?}) failed: {e}")))?;
    f.sync_all()
        .map_err(|e| McuError::Io(format!("sync_all({tmp:?}) failed: {e}")))?;
    drop(f);
    fs::rename(&tmp, path)
        .map_err(|e| McuError::Io(format!("rename({tmp:?} -> {path:?}) failed: {e}")))?;
    Ok(())
}

// ============================================================================
// `ScrewsTiltAdjust` (`klippy/extras/screws_tilt_adjust.py`)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScrewThread {
    CwM3,
    CcwM3,
    CwM4,
    CcwM4,
    CwM5,
    CcwM5,
    CwM6,
    CcwM6,
}

impl ScrewThread {
    pub fn parse(s: &str) -> Result<Self, McuError> {
        match s.trim().to_ascii_uppercase().as_str() {
            "CW-M3" => Ok(Self::CwM3),
            "CCW-M3" => Ok(Self::CcwM3),
            "CW-M4" => Ok(Self::CwM4),
            "CCW-M4" => Ok(Self::CcwM4),
            "CW-M5" => Ok(Self::CwM5),
            "CCW-M5" => Ok(Self::CcwM5),
            "CW-M6" => Ok(Self::CwM6),
            "CCW-M6" => Ok(Self::CcwM6),
            other => Err(McuError::ConfigError(format!(
                "Unknown screw_thread '{other}'"
            ))),
        }
    }

    pub fn pitch_mm(self) -> f64 {
        match self {
            Self::CwM3 | Self::CcwM3 => 0.5,
            Self::CwM4 | Self::CcwM4 => 0.7,
            Self::CwM5 | Self::CcwM5 => 0.8,
            Self::CwM6 | Self::CcwM6 => 1.0,
        }
    }

    pub fn is_clockwise(self) -> bool {
        matches!(self, Self::CwM3 | Self::CwM4 | Self::CwM5 | Self::CwM6)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ScrewAdjustment {
    pub name: String,
    pub coord: [f64; 2],
    pub z: f64,
    pub sign: &'static str,
    pub adjust: String,
    pub is_base: bool,
}

pub struct ScrewsTiltAdjust {
    pub screws: Vec<([f64; 2], String)>,
    pub thread: ScrewThread,
    pub last_results: BTreeMap<String, ScrewAdjustment>,
    pub max_diff_error: bool,
}

impl ScrewsTiltAdjust {
    pub fn new(screws: Vec<([f64; 2], String)>, thread: ScrewThread) -> Result<Self, McuError> {
        if screws.len() < 3 {
            return Err(McuError::ConfigError(
                "screws_tilt_adjust requires at least 3 screws".into(),
            ));
        }
        Ok(Self {
            screws,
            thread,
            last_results: BTreeMap::new(),
            max_diff_error: false,
        })
    }

    pub fn calculate(
        &mut self,
        probed_z: &[f64],
        direction: Option<&str>,
        max_deviation: Option<f64>,
    ) -> Result<Vec<ScrewAdjustment>, McuError> {
        if probed_z.len() != self.screws.len() {
            return Err(McuError::ConfigError(
                "screws_tilt_adjust probed Z count mismatch".into(),
            ));
        }
        self.last_results.clear();
        self.max_diff_error = false;
        let is_cw = self.thread.is_clockwise();
        let pitch = self.thread.pitch_mm();

        let (i_base, z_base) = if let Some(dir_raw) = direction {
            let dir = dir_raw.trim().to_ascii_uppercase();
            if dir != "CW" && dir != "CCW" {
                return Err(McuError::ConfigError(
                    "DIRECTION must be either CW or CCW".into(),
                ));
            }
            let use_max = (is_cw && dir == "CW") || (!is_cw && dir == "CCW");
            probed_z
                .iter()
                .copied()
                .enumerate()
                .reduce(|acc, item| {
                    if (use_max && item.1 > acc.1) || (!use_max && item.1 < acc.1) {
                        item
                    } else {
                        acc
                    }
                })
                .unwrap()
        } else {
            (0usize, probed_z[0])
        };

        let mut out = Vec::with_capacity(self.screws.len());
        let mut worst_diff = 0.0f64;
        for (i, &(coord, ref name)) in self.screws.iter().enumerate() {
            let z = probed_z[i];
            let entry = if i == i_base {
                ScrewAdjustment {
                    name: name.clone(),
                    coord,
                    z,
                    sign: if is_cw { "CW" } else { "CCW" },
                    adjust: "00:00".to_string(),
                    is_base: true,
                }
            } else {
                let diff = z_base - z;
                worst_diff = worst_diff.max(diff.abs());
                let adj = if diff.abs() < 0.001 {
                    0.0
                } else {
                    diff / pitch
                };
                let sign = if is_cw {
                    if adj >= 0.0 { "CW" } else { "CCW" }
                } else if adj >= 0.0 {
                    "CCW"
                } else {
                    "CW"
                };
                let total_minutes = (adj.abs() * 60.0).round() as u32;
                let full_turns = total_minutes / 60;
                let minutes = total_minutes % 60;
                ScrewAdjustment {
                    name: name.clone(),
                    coord,
                    z,
                    sign,
                    adjust: format!("{full_turns:02}:{minutes:02}"),
                    is_base: false,
                }
            };
            self.last_results
                .insert(format!("screw{}", i + 1), entry.clone());
            out.push(entry);
        }

        if let Some(limit) = max_deviation {
            if worst_diff > limit {
                self.max_diff_error = true;
                return Err(McuError::ConfigError(format!(
                    "bed level exceeds configured limits ({limit}mm)!"
                )));
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_shaper_mzv_z_tilt_2pt_and_screws_tilt() {
        // 1. MZV shaper pulses sum & delays at K2 Plus 50.8 Hz
        let (a, t) = ShaperType::Mzv.compute_pulses(50.8, 0.1);
        assert_eq!(a.len(), 3);
        assert_eq!(t.len(), 3);
        assert!(a.iter().all(|&x| x > 0.0));
        assert!(t[0] == 0.0 && t[1] > 0.0 && t[2] > t[1]);

        // 2. K2 Plus 2-point Z_TILT at identical Y = 175 (`(5, 175)` & `(345, 175)`)
        let tmp_path = std::env::temp_dir().join(format!(
            "k2klippy_ztilt_test_{}.json",
            std::process::id()
        ));
        let zt = ZTilt::new(
            vec![[-15.0, 175.0], [375.0, 175.0]],
            vec![[5.0, 175.0], [345.0, 175.0]],
            300.0,
            5.0,
            10,
            0.1,
            &tmp_path,
        )
        .unwrap();
        // Slope of +0.001 mm/mm along X: z(5) = 0.005, z(345) = 0.345 -> at x=-15 => -0.015, at x=375 => 0.375
        let adj = zt
            .solve_adjustments(&[[5.0, 175.0, 0.005], [345.0, 175.0, 0.345]])
            .unwrap();
        assert!((adj[0] - (-0.015)).abs() < 1.0e-9);
        assert!((adj[1] - 0.375).abs() < 1.0e-9);
        zt.save_adjustments(&adj).unwrap();
        assert_eq!(zt.load_saved(), Some(vec![-0.015, 0.375]));
        let _ = fs::remove_file(&tmp_path);

        // 3. ScrewsTiltAdjust CW-M4 (pitch 0.7 mm): +0.35 mm diff -> 0.5 turns -> 00:30
        let mut sta = ScrewsTiltAdjust::new(
            vec![
                ([30.0, 30.0], "front_left".into()),
                ([320.0, 30.0], "front_right".into()),
                ([320.0, 320.0], "rear_right".into()),
            ],
            ScrewThread::CwM4,
        )
        .unwrap();
        let res = sta.calculate(&[1.00, 0.65, 1.70], None, None).unwrap();
        assert!(res[0].is_base);
        assert_eq!(res[1].sign, "CW");
        assert_eq!(res[1].adjust, "00:30");
        assert_eq!(res[2].sign, "CCW");
        assert_eq!(res[2].adjust, "01:00");
    }

    #[test]
    fn test_bed_mesh_validation_fade_screws_rounding_and_all_shapers() {
        // 1. Bug #7 regression: BedMesh::load_profile rejects mismatched matrix length, bad bounds, NaN
        let mut bm = BedMesh::default();
        let mut bad_len = BedMeshProfile {
            name: "bad_len".into(),
            probed_matrix: vec![0.1, 0.2, 0.3], // 3 != 2*2
            x_count: 2,
            y_count: 2,
            x_pps: 2,
            y_pps: 2,
            mesh_x_min: 10.0,
            mesh_x_max: 200.0,
            mesh_y_min: 10.0,
            mesh_y_max: 200.0,
            algo: MeshAlgorithm::Lagrange,
            tension: 0.2,
        };
        assert!(bm.load_profile(bad_len.clone()).is_err());

        bad_len.probed_matrix = vec![0.1, 0.2, 0.3, 0.4];
        bad_len.mesh_x_max = 10.0; // max == min
        assert!(bm.load_profile(bad_len.clone()).is_err());

        bad_len.mesh_x_max = 200.0;
        bad_len.probed_matrix[2] = f64::NAN;
        assert!(bm.load_profile(bad_len.clone()).is_err());

        // Valid 3x3 Bicubic profile loads cleanly and evaluates fade_start..fade_end
        let good = BedMeshProfile {
            name: "good".into(),
            probed_matrix: vec![
                0.20, 0.20, 0.20,
                0.20, 0.40, 0.20,
                0.20, 0.20, 0.20,
            ],
            x_count: 3,
            y_count: 3,
            x_pps: 2,
            y_pps: 2,
            mesh_x_min: 0.0,
            mesh_x_max: 200.0,
            mesh_y_min: 0.0,
            mesh_y_max: 200.0,
            algo: MeshAlgorithm::Bicubic,
            tension: 0.2,
        };
        bm.fade_start = 1.0;
        bm.fade_end = 10.0;
        bm.load_profile(good).unwrap();
        assert!((bm.calc_z(100.0, 100.0) - 0.40).abs() < 1e-6);
        assert!((bm.calc_z(0.0, 0.0) - 0.20).abs() < 1e-6);

        // 2. Bug #10 regression: ScrewsTiltAdjust rounding 0.995 turns -> "01:00" (NOT "00:60"!)
        assert!(ScrewsTiltAdjust::new(
            vec![([10.0, 10.0], "s1".into()), ([200.0, 10.0], "s2".into())],
            ScrewThread::CwM4,
        )
        .is_err());
        let mut sta = ScrewsTiltAdjust::new(
            vec![
                ([10.0, 10.0], "base".into()),
                ([200.0, 10.0], "near_full_turn".into()),
                ([10.0, 200.0], "back_left".into()),
            ],
            ScrewThread::CwM4, // pitch 0.7 mm
        )
        .unwrap();
        // diff = 0.7 * 0.995 = 0.6965 -> 0.995 turns -> 59.7 minutes -> rounds to 60 min -> "01:00"
        let res = sta.calculate(&[1.0, 1.0 - 0.6965, 1.0], None, None).unwrap();
        assert_eq!(res[1].adjust, "01:00", "must carry 60 minutes into 01:00");

        // Explicit CW/CCW direction selection + max_deviation error + length mismatch error
        let res_cw = sta.calculate(&[0.5, 1.2, 0.8], Some("CW"), None).unwrap();
        assert!(res_cw[1].is_base);
        let res_ccw = sta.calculate(&[0.5, 1.2, 0.8], Some("CCW"), None).unwrap();
        assert!(res_ccw[0].is_base);
        assert!(sta.calculate(&[0.5, 1.2, 0.8], Some("INVALID"), None).is_err());
        assert!(sta.calculate(&[0.5, 1.2], None, None).is_err());
        assert!(sta.calculate(&[0.5, 1.2, 0.8], None, Some(0.2)).is_err());

        // 3. Exercise all 6 InputShaper types (Zv, Mzv, Zvd, Ei, TwoHumpEi, ThreeHumpEi)
        for st in [
            ShaperType::Zv,
            ShaperType::Mzv,
            ShaperType::Zvd,
            ShaperType::Ei,
            ShaperType::TwoHumpEi,
            ShaperType::ThreeHumpEi,
        ] {
            let (a, t) = st.compute_pulses(50.0, 0.1);
            assert!(a.len() >= 2 && a.len() == t.len());
            assert!(a.iter().all(|&x| x > 0.0));
            assert!(t.windows(2).all(|w| w[1] > w[0]));
        }
        assert!(ShaperType::None.compute_pulses(50.0, 0.1).0.is_empty());

        // 4. GcodeArcs XY/XZ/YZ planning
        let mut arcs = GcodeArcs::default();
        arcs.set_plane_gcode(17).unwrap();
        assert!(arcs.set_plane_gcode(20).is_err());
        let wps = arcs
            .plan_arc([10.0, 0.0, 0.2, 0.0], [0.0, 10.0, 0.2], [-10.0, 0.0], false, 1, Some(1.0), false)
            .unwrap();
        assert!(wps.len() >= 10);
        assert!((wps.last().unwrap()[0] - 0.0).abs() < 1e-9);
        assert!((wps.last().unwrap()[1] - 10.0).abs() < 1e-9);
        assert!((wps.last().unwrap()[3] - 1.0).abs() < 1e-9);
    }
}
