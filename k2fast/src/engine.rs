//! Consolidated zero-Python native motion engine (`virtual_sdcard` / G-code bytes
//! -> G0/G1/G2/G3 + modal parser -> arc chord expander -> `bed_mesh` Z-fade &
//! splitter -> CoreXY/Cartesian + Extruder/`SET_MAX_FLOW` check -> power-of-two
//! lookahead ring buffer -> direct C `trapq_append` calls into `c_helper.so`).
//!
//! Eliminates per-segment Python `Move` allocations, string splitting/encoding,
//! and CFFI ping-pong marshaling on `CPU1` while maintaining 100% IEEE-754
//! floating-point equivalence with upstream Klipper.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::ffi::c_void;
use core::mem;
use core::slice;

use crate::arcs::{k2fast_plan_arc, K2FAST_ARC_PLANE_XY, K2FAST_ARC_PLANE_XZ, K2FAST_ARC_PLANE_YZ};
use crate::gcode::{
    is_ascii_alpha, is_ascii_ws, k2fast_parse_gcode_line, parse_gcode_decimal, to_ascii_upper,
    K2FastGcodeLine, K2FAST_CMD_G2, K2FAST_MASK_E, K2FAST_MASK_F, K2FAST_MASK_I, K2FAST_MASK_J,
    K2FAST_MASK_K, K2FAST_MASK_X, K2FAST_MASK_Y, K2FAST_MASK_Z,
};
use crate::math::{m_fabs, m_max, m_min, m_sqrt};
use crate::mesh::{isclose_zero, lerp, mesh_calc_z_slice};

pub const K2FAST_LOOKAHEAD_FLUSH_TIME: f64 = 0.150;
pub const K2FAST_MAX_EMITTED_CBS: usize = 32;
const INITIAL_RING_CAP: usize = 4096;

pub const K2FAST_STOP_BLOCK_DONE: u32 = 0;
pub const K2FAST_STOP_BUFFER_FULL: u32 = 1;
pub const K2FAST_STOP_FALLBACK_LINE: u32 = 2;
pub const K2FAST_STOP_CALLBACKS_FULL: u32 = 3;

pub const K2FAST_MODAL_G90: u32 = 1 << 0;
pub const K2FAST_MODAL_G91: u32 = 1 << 1;
pub const K2FAST_MODAL_M82: u32 = 1 << 2;
pub const K2FAST_MODAL_M83: u32 = 1 << 3;
pub const K2FAST_MODAL_G92: u32 = 1 << 4;
pub const K2FAST_MODAL_G21: u32 = 1 << 5;
pub const K2FAST_MODAL_G17_19: u32 = 1 << 6;
pub const K2FAST_MODAL_ALL: u32 = 0x7f;

const MASK_XYZEF: u32 =
    K2FAST_MASK_X | K2FAST_MASK_Y | K2FAST_MASK_Z | K2FAST_MASK_E | K2FAST_MASK_F;
const MASK_ARC_ALLOWED: u32 = MASK_XYZEF | K2FAST_MASK_I | K2FAST_MASK_J | K2FAST_MASK_K;

/// Exact C ABI signature of `trapq_append` in Klipper's `chelper/trapq.c`.
pub type TrapqAppendFn = unsafe extern "C" fn(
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
);

/// Configuration and kinematic limits pushed from Python whenever limits,
/// active extruder parameters, or `bed_mesh` metadata change.
///
/// Uses `u64` for raw C pointers so struct size and field offsets are identical
/// across 32-bit ARMv7 (`arm-linux-gnueabihf`) and 64-bit `x86_64`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct K2FastEngineConfig {
    pub trapq_append_fn: u64,
    pub xyz_trapq: u64,
    pub ext_trapq: u64,

    pub max_velocity: f64,
    pub max_accel: f64,
    pub junction_deviation: f64,
    pub mcr_pseudo_accel: f64,
    pub max_z_velocity: f64,
    pub max_z_accel: f64,
    pub limits_min: [f64; 3],
    pub limits_max: [f64; 3],

    pub max_e_velocity: f64,
    pub max_e_accel: f64,
    pub max_e_dist: f64,
    pub max_extrude_ratio: f64,
    pub nozzle_diameter: f64,
    pub filament_area: f64,
    pub instant_corner_v: f64,
    pub max_flow: f64,

    pub mm_per_arc_segment: f64,
    pub arc_max_deviation: f64,

    pub mesh_x_min: f64,
    pub mesh_x_dist: f64,
    pub mesh_y_min: f64,
    pub mesh_y_dist: f64,
    pub mesh_offset_x: f64,
    pub mesh_offset_y: f64,
    pub fade_start: f64,
    pub fade_end: f64,
    pub fade_dist: f64,
    pub fade_target: f64,
    pub tool_offset: f64,
    pub splitter_fade_offset: f64,
    pub move_check_distance: f64,
    pub split_delta_z: f64,

    pub has_extruder: u32,
    pub can_extrude: u32,
    pub enable_pa_extrude_only: u32,
    pub arc_enabled: u32,
    pub bed_mesh_active: u32,
    pub has_z_mesh: u32,
    pub modal_fast_mask: u32,
    pub _pad: u32,
}

/// Live position, modal, and timing state synchronized between Python and Rust.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct K2FastSyncState {
    pub gm_last_pos: [f64; 4],
    pub gm_base_pos: [f64; 4],
    pub gm_speed: f64,
    pub gm_speed_factor: f64,
    pub gm_extrude_factor: f64,
    pub bm_last_pos: [f64; 4],
    pub th_commanded_pos: [f64; 4],
    pub ext_last_pos: f64,
    pub print_time: f64,
    pub junction_flush: f64,
    pub fade_completed_z: f64,

    pub gm_absolute_coord: u32,
    pub gm_absolute_extrude: u32,
    pub arc_plane: i32,
    pub bm_log_fade_complete: u32,
    pub fade_completed_now: u32,
    pub special_queuing_state_active: u32,
    pub did_prime_transition: u32,
    pub did_sync_print_time: u32,
}

/// Outcome of a single `k2fast_engine_process_block` or `k2fast_engine_flush_to_trapq` call.
///
/// If `overflow_cb_count > 0`, more than `K2FAST_MAX_EMITTED_CBS` callbacks matured in one
/// flush; Python drains the remainder via `k2fast_engine_drain_overflow_cbs`.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct K2FastBlockResult {
    pub consumed_bytes: u64,
    pub emitted_cb_times: [f64; K2FAST_MAX_EMITTED_CBS],
    pub emitted_cb_ids: [u32; K2FAST_MAX_EMITTED_CBS],
    pub stop_reason: u32,
    pub lines_processed: u32,
    pub g1_moves: u32,
    pub arc_segments: u32,
    pub mesh_splits: u32,
    pub lookahead_flushes: u32,
    pub trapq_moves_emitted: u32,
    pub did_emit_trapq: u32,
    pub emitted_cb_count: u32,
    pub overflow_cb_count: u32,
}

impl Default for K2FastBlockResult {
    fn default() -> Self {
        Self {
            consumed_bytes: 0,
            emitted_cb_times: [0.0; K2FAST_MAX_EMITTED_CBS],
            emitted_cb_ids: [0; K2FAST_MAX_EMITTED_CBS],
            stop_reason: K2FAST_STOP_BLOCK_DONE,
            lines_processed: 0,
            g1_moves: 0,
            arc_segments: 0,
            mesh_splits: 0,
            lookahead_flushes: 0,
            trapq_moves_emitted: 0,
            did_emit_trapq: 0,
            emitted_cb_count: 0,
            overflow_cb_count: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct EngineMove {
    start_pos: [f64; 4],
    end_pos: [f64; 4],
    axes_d: [f64; 4],
    axes_r: [f64; 4],
    move_d: f64,
    min_move_t: f64,
    accel: f64,
    junction_deviation: f64,
    max_start_v2: f64,
    max_cruise_v2: f64,
    delta_v2: f64,
    next_junction_v2: f64,
    max_mcr_start_v2: f64,
    mcr_delta_v2: f64,
    // Scratch / trapezoid output fields
    s_start_v: f64,
    s_cruise_v: f64,
    s_end_v: f64,
    s_accel_t: f64,
    s_cruise_t: f64,
    s_decel_t: f64,
    cb_slot: u32,
    is_kinematic: bool,
}

impl EngineMove {
    #[inline(always)]
    fn limit_speed(&mut self, speed: f64, accel: f64) {
        let speed2 = speed * speed;
        if speed2 < self.max_cruise_v2 {
            self.max_cruise_v2 = speed2;
            self.min_move_t = self.move_d / speed;
        }
        self.accel = m_min(self.accel, accel);
        self.delta_v2 = 2.0 * self.move_d * self.accel;
        self.mcr_delta_v2 = m_min(self.mcr_delta_v2, self.delta_v2);
    }
}

#[inline(always)]
fn calc_engine_junction(prev: &EngineMove, curr: &mut EngineMove, extruder_icv: f64) {
    if curr.is_kinematic != prev.is_kinematic {
        return;
    }
    if !curr.is_kinematic {
        let r_zero = m_fabs(curr.axes_r[3]) < 1e-9;
        let pr_zero = m_fabs(prev.axes_r[3]) < 1e-9;
        if r_zero != pr_zero {
            return;
        }
    }

    let mut max_start_v2 = m_min(
        m_min(curr.max_cruise_v2, prev.max_cruise_v2),
        m_min(prev.next_junction_v2, prev.max_start_v2 + prev.delta_v2),
    );

    if extruder_icv >= 0.0 {
        let diff_r = curr.axes_r[3] - prev.axes_r[3];
        if diff_r != 0.0 {
            let ea_v = extruder_icv / m_fabs(diff_r);
            let ea_v2 = ea_v * ea_v;
            max_start_v2 = m_min(max_start_v2, ea_v2);
        }
    }

    if curr.is_kinematic {
        let junction_cos_theta = -(curr.axes_r[0] * prev.axes_r[0]
            + curr.axes_r[1] * prev.axes_r[1]
            + curr.axes_r[2] * prev.axes_r[2]);
        let sin_theta_d2 = m_sqrt(m_max(0.5 * (1.0 - junction_cos_theta), 0.0));
        let cos_theta_d2 = m_sqrt(m_max(0.5 * (1.0 + junction_cos_theta), 0.0));
        let one_minus_sin_theta_d2 = 1.0 - sin_theta_d2;
        if one_minus_sin_theta_d2 > 0.0 && cos_theta_d2 > 0.0 {
            let r_jd = sin_theta_d2 / one_minus_sin_theta_d2;
            let move_jd_v2 = r_jd * curr.junction_deviation * curr.accel;
            let pmove_jd_v2 = r_jd * prev.junction_deviation * prev.accel;
            let quarter_tan_theta_d2 = 0.25 * sin_theta_d2 / cos_theta_d2;
            let move_centripetal_v2 = curr.delta_v2 * quarter_tan_theta_d2;
            let pmove_centripetal_v2 = prev.delta_v2 * quarter_tan_theta_d2;
            max_start_v2 = m_min(max_start_v2, move_jd_v2);
            max_start_v2 = m_min(max_start_v2, pmove_jd_v2);
            max_start_v2 = m_min(max_start_v2, move_centripetal_v2);
            max_start_v2 = m_min(max_start_v2, pmove_centripetal_v2);
        }
    }

    curr.max_start_v2 = max_start_v2;
    curr.max_mcr_start_v2 = m_min(max_start_v2, prev.max_mcr_start_v2 + prev.mcr_delta_v2);
}

#[inline(always)]
fn solve_trapezoid(m: &mut EngineMove, start_v2: f64, cruise_v2: f64, end_v2: f64) {
    let half_inv_accel = 0.5 / m.accel;
    let accel_d = (cruise_v2 - start_v2) * half_inv_accel;
    let decel_d = (cruise_v2 - end_v2) * half_inv_accel;
    let cruise_d = m.move_d - accel_d - decel_d;
    let start_v = m_sqrt(start_v2);
    let cruise_v = m_sqrt(cruise_v2);
    let end_v = m_sqrt(end_v2);
    m.s_start_v = start_v;
    m.s_cruise_v = cruise_v;
    m.s_end_v = end_v;
    m.s_accel_t = accel_d / ((start_v + cruise_v) * 0.5);
    m.s_cruise_t = cruise_d / cruise_v;
    m.s_decel_t = decel_d / ((end_v + cruise_v) * 0.5);
}

pub struct K2FastEngine {
    cfg: K2FastEngineConfig,
    state: K2FastSyncState,
    mesh_grid: Vec<f64>,
    mesh_x_cnt: usize,
    mesh_y_cnt: usize,

    // Power-of-two ring buffer of queued moves
    ring: Vec<EngineMove>,
    ring_head: usize,
    ring_len: usize,

    // Pre-allocated scratch buffers so steady-state execution allocates 0 bytes
    arc_scratch: Vec<f64>,
    seg_scratch: Vec<Option<EngineMove>>,
    overflow_cbs: Vec<(u32, f64)>,
}

impl K2FastEngine {
    fn new() -> Self {
        let mut ring = Vec::with_capacity(INITIAL_RING_CAP);
        ring.resize(INITIAL_RING_CAP, EngineMove::default());
        let mut state = K2FastSyncState::default();
        state.gm_speed = 25.0;
        state.gm_speed_factor = 1.0 / 60.0;
        state.gm_extrude_factor = 1.0;
        state.gm_absolute_coord = 1;
        state.gm_absolute_extrude = 1;
        state.junction_flush = K2FAST_LOOKAHEAD_FLUSH_TIME;
        Self {
            cfg: K2FastEngineConfig::default(),
            state,
            mesh_grid: Vec::new(),
            mesh_x_cnt: 0,
            mesh_y_cnt: 0,
            ring,
            ring_head: 0,
            ring_len: 0,
            arc_scratch: Vec::with_capacity(512 * 4),
            seg_scratch: Vec::with_capacity(256),
            overflow_cbs: Vec::new(),
        }
    }

    #[inline(always)]
    fn ring_mask(&self) -> usize {
        self.ring.len() - 1
    }

    #[inline(always)]
    fn ring_idx(&self, offset: usize) -> usize {
        (self.ring_head + offset) & self.ring_mask()
    }

    fn grow_ring(&mut self) {
        let old_cap = self.ring.len();
        let new_cap = old_cap.checked_mul(2).unwrap_or(old_cap);
        let mut new_ring = Vec::with_capacity(new_cap);
        new_ring.resize(new_cap, EngineMove::default());
        for i in 0..self.ring_len {
            let idx = self.ring_idx(i);
            new_ring[i] = self.ring[idx];
        }
        self.ring = new_ring;
        self.ring_head = 0;
    }

    #[inline(always)]
    fn build_checked_move(
        &self,
        start_pos: &[f64; 4],
        newpos: &[f64; 4],
        speed: f64,
    ) -> Result<Option<EngineMove>, ()> {
        let mut end_pos = *newpos;
        let mut accel = self.cfg.max_accel;
        let mut velocity = m_min(speed, self.cfg.max_velocity);
        let mut is_kinematic = true;
        let mut axes_d = [
            end_pos[0] - start_pos[0],
            end_pos[1] - start_pos[1],
            end_pos[2] - start_pos[2],
            end_pos[3] - start_pos[3],
        ];
        let mut move_d = m_sqrt(
            axes_d[0] * axes_d[0] + axes_d[1] * axes_d[1] + axes_d[2] * axes_d[2],
        );
        let inv_move_d: f64;
        if move_d < 1e-9 {
            end_pos[0] = start_pos[0];
            end_pos[1] = start_pos[1];
            end_pos[2] = start_pos[2];
            axes_d[0] = 0.0;
            axes_d[1] = 0.0;
            axes_d[2] = 0.0;
            move_d = m_fabs(axes_d[3]);
            if move_d == 0.0 {
                return Ok(None);
            }
            inv_move_d = 1.0 / move_d;
            accel = 99999999.9;
            velocity = speed;
            is_kinematic = false;
        } else {
            inv_move_d = 1.0 / move_d;
        }

        let axes_r = [
            axes_d[0] * inv_move_d,
            axes_d[1] * inv_move_d,
            axes_d[2] * inv_move_d,
            axes_d[3] * inv_move_d,
        ];
        let min_move_t = move_d / velocity;

        let mut mv = EngineMove {
            start_pos: *start_pos,
            end_pos,
            axes_d,
            axes_r,
            move_d,
            min_move_t,
            accel,
            junction_deviation: self.cfg.junction_deviation,
            max_start_v2: 0.0,
            max_cruise_v2: velocity * velocity,
            delta_v2: 2.0 * move_d * accel,
            next_junction_v2: 999999999.9,
            max_mcr_start_v2: 0.0,
            mcr_delta_v2: 2.0 * move_d * self.cfg.mcr_pseudo_accel,
            s_start_v: 0.0,
            s_cruise_v: 0.0,
            s_end_v: 0.0,
            s_accel_t: 0.0,
            s_cruise_t: 0.0,
            s_decel_t: 0.0,
            cb_slot: 0,
            is_kinematic,
        };

        // 1. CoreXY / Cartesian kinematic check (`kin.check_move`)
        if mv.is_kinematic {
            let xpos = mv.end_pos[0];
            let ypos = mv.end_pos[1];
            let xy_oob = xpos < self.cfg.limits_min[0]
                || xpos > self.cfg.limits_max[0]
                || ypos < self.cfg.limits_min[1]
                || ypos > self.cfg.limits_max[1];
            if xy_oob || mv.axes_d[2] != 0.0 {
                for i in 0..3 {
                    if mv.axes_d[i] != 0.0
                        && (mv.end_pos[i] < self.cfg.limits_min[i]
                            || mv.end_pos[i] > self.cfg.limits_max[i])
                    {
                        return Err(());
                    }
                }
            }
            if mv.axes_d[2] != 0.0 {
                let z_ratio = mv.move_d / m_fabs(mv.axes_d[2]);
                mv.limit_speed(
                    self.cfg.max_z_velocity * z_ratio,
                    self.cfg.max_z_accel * z_ratio,
                );
            }
        }

        // 2. Extruder kinematic + K2 SET_MAX_FLOW check (`extruder.check_move`)
        if mv.axes_d[3] != 0.0 {
            if self.cfg.has_extruder == 0 || self.cfg.can_extrude == 0 {
                return Err(());
            }
            let axis_r = mv.axes_r[3];
            let axis_d = mv.axes_d[3];
            if (mv.axes_d[0] == 0.0 && mv.axes_d[1] == 0.0) || axis_r < 0.0 {
                if m_fabs(axis_d) > self.cfg.max_e_dist {
                    return Err(());
                }
                let inv_extrude_r = 1.0 / m_fabs(axis_r);
                mv.limit_speed(
                    self.cfg.max_e_velocity * inv_extrude_r,
                    self.cfg.max_e_accel * inv_extrude_r,
                );
            } else {
                if self.cfg.max_flow > 0.0 {
                    mv.limit_speed(
                        self.cfg.max_flow / (axis_r * self.cfg.filament_area),
                        mv.accel,
                    );
                }
                if axis_r > self.cfg.max_extrude_ratio
                    && axis_d > self.cfg.nozzle_diameter * self.cfg.max_extrude_ratio
                {
                    return Err(());
                }
            }
        }

        Ok(Some(mv))
    }

    #[inline(always)]
    fn push_ring_move(&mut self, mut mv: EngineMove) -> bool {
        if self.ring_len == self.ring.len() {
            self.grow_ring();
        }
        if self.ring_len == 0 {
            let idx = self.ring_idx(0);
            self.ring[idx] = mv;
            self.ring_len = 1;
            return false;
        }
        let prev_idx = self.ring_idx(self.ring_len - 1);
        let prev = self.ring[prev_idx];
        let icv = if self.cfg.has_extruder != 0 {
            self.cfg.instant_corner_v
        } else {
            -1.0
        };
        calc_engine_junction(&prev, &mut mv, icv);
        let dst_idx = self.ring_idx(self.ring_len);
        self.ring[dst_idx] = mv;
        self.ring_len += 1;
        self.state.junction_flush -= mv.min_move_t;
        self.state.junction_flush <= 0.0
    }

    /// Solve lookahead (`lazy` or full) and emit flushed moves directly to `c_helper.so`'s
    /// `trapq_append` on `xyz_trapq` and `ext_trapq`.
    fn flush_to_trapq_inner(
        &mut self,
        lazy: bool,
        prime_min_print_time: f64,
        res: &mut K2FastBlockResult,
    ) -> usize {
        self.state.junction_flush = K2FAST_LOOKAHEAD_FLUSH_TIME;
        let n = self.ring_len;
        if n == 0 {
            return 0;
        }

        let mut update_flush_count = lazy;
        let mut flush_count = n;
        let mut next_start_v2 = 0.0f64;
        let mut next_mcr_start_v2 = 0.0f64;
        let mut peak_cruise_v2 = 0.0f64;
        let mut pending_cv2_assign = 0usize;
        let mask = self.ring_mask();
        let head = self.ring_head;

        // Backward pass directly on the ring buffer (zero allocations)
        for i in (0..n).rev() {
            let m = &mut self.ring[(head + i) & mask];
            let reachable_start_v2 = next_start_v2 + m.delta_v2;
            let start_v2 = m_min(m.max_start_v2, reachable_start_v2);
            let mut cruise_v2 = 0.0f64;
            let mut has_cruise = false;
            pending_cv2_assign += 1;

            let reach_mcr_start_v2 = next_mcr_start_v2 + m.mcr_delta_v2;
            let mcr_start_v2 = m_min(m.max_mcr_start_v2, reach_mcr_start_v2);
            if mcr_start_v2 < reach_mcr_start_v2 {
                if (mcr_start_v2 + m.mcr_delta_v2 > next_mcr_start_v2) || pending_cv2_assign > 1 {
                    if update_flush_count && peak_cruise_v2 != 0.0 {
                        flush_count = i + pending_cv2_assign;
                        update_flush_count = false;
                    }
                    peak_cruise_v2 = (mcr_start_v2 + reach_mcr_start_v2) * 0.5;
                }
                cruise_v2 = m_min(
                    m_min((start_v2 + reachable_start_v2) * 0.5, m.max_cruise_v2),
                    peak_cruise_v2,
                );
                has_cruise = true;
                pending_cv2_assign = 0;
            }

            m.s_start_v = start_v2;
            m.s_cruise_v = cruise_v2;
            m.s_end_v = next_start_v2;
            m.s_accel_t = if has_cruise { 1.0 } else { 0.0 };

            next_start_v2 = start_v2;
            next_mcr_start_v2 = mcr_start_v2;
        }

        if update_flush_count || flush_count == 0 {
            return 0;
        }

        // Handle "NeedPrime" / "Priming" -> active state transition identically to
        // `ToolHead._process_lookahead` right before emitting to trapq.
        if self.state.special_queuing_state_active != 0 {
            self.state.special_queuing_state_active = 0;
            self.state.did_prime_transition = 1;
            if prime_min_print_time > self.state.print_time {
                self.state.print_time = prime_min_print_time;
                self.state.did_sync_print_time = 1;
            }
        }

        let trapq_fn: Option<TrapqAppendFn> = if self.cfg.trapq_append_fn != 0 {
            Some(unsafe {
                mem::transmute::<usize, TrapqAppendFn>(self.cfg.trapq_append_fn as usize)
            })
        } else {
            None
        };
        let xyz_tq = (self.cfg.xyz_trapq as usize) as *mut c_void;
        let ext_tq = (self.cfg.ext_trapq as usize) as *mut c_void;
        let pa_extrude_only = self.cfg.enable_pa_extrude_only != 0;

        // Forward pass: solve trapezoids and emit directly into `c_helper.so`'s `trapq_append`!
        let mut prev_cruise_v2 = 0.0f64;
        let mut next_move_time = self.state.print_time;

        for i in 0..flush_count {
            let m = &mut self.ring[(head + i) & mask];
            let start_v2 = m.s_start_v;
            let mut cruise_v2 = m.s_cruise_v;
            let end_next_v2 = m.s_end_v;
            let has_cruise = m.s_accel_t != 0.0;
            if !has_cruise {
                cruise_v2 = m_min(prev_cruise_v2, start_v2);
            }
            solve_trapezoid(
                m,
                m_min(start_v2, cruise_v2),
                cruise_v2,
                m_min(end_next_v2, cruise_v2),
            );
            prev_cruise_v2 = cruise_v2;

            if let Some(append) = trapq_fn {
                if m.is_kinematic && !xyz_tq.is_null() {
                    unsafe {
                        append(
                            xyz_tq,
                            next_move_time,
                            m.s_accel_t,
                            m.s_cruise_t,
                            m.s_decel_t,
                            m.start_pos[0],
                            m.start_pos[1],
                            m.start_pos[2],
                            m.axes_r[0],
                            m.axes_r[1],
                            m.axes_r[2],
                            m.s_start_v,
                            m.s_cruise_v,
                            m.accel,
                        );
                    }
                }
                if m.axes_d[3] != 0.0 && self.cfg.has_extruder != 0 {
                    let axis_r = m.axes_r[3];
                    let e_accel = m.accel * axis_r;
                    let e_start_v = m.s_start_v * axis_r;
                    let e_cruise_v = m.s_cruise_v * axis_r;
                    let can_pa = if axis_r > 0.0
                        && (m.axes_d[0] != 0.0 || m.axes_d[1] != 0.0 || pa_extrude_only)
                    {
                        1.0
                    } else {
                        0.0
                    };
                    if !ext_tq.is_null() {
                        unsafe {
                            append(
                                ext_tq,
                                next_move_time,
                                m.s_accel_t,
                                m.s_cruise_t,
                                m.s_decel_t,
                                m.start_pos[3],
                                0.0,
                                0.0,
                                1.0,
                                can_pa,
                                0.0,
                                e_start_v,
                                e_cruise_v,
                                e_accel,
                            );
                        }
                    }
                    self.state.ext_last_pos = m.end_pos[3];
                }
            } else if m.axes_d[3] != 0.0 && self.cfg.has_extruder != 0 {
                self.state.ext_last_pos = m.end_pos[3];
            }

            // Left-associative addition matching Python `next_move_time + accel_t + cruise_t + decel_t`
            next_move_time = ((next_move_time + m.s_accel_t) + m.s_cruise_t) + m.s_decel_t;

            if m.cb_slot != 0 {
                let cbi = res.emitted_cb_count as usize;
                if cbi < K2FAST_MAX_EMITTED_CBS {
                    res.emitted_cb_ids[cbi] = m.cb_slot;
                    res.emitted_cb_times[cbi] = next_move_time;
                    res.emitted_cb_count += 1;
                } else {
                    self.overflow_cbs.push((m.cb_slot, next_move_time));
                    res.overflow_cb_count = self.overflow_cbs.len() as u32;
                }
                m.cb_slot = 0;
            }
        }

        self.ring_head = (head + flush_count) & mask;
        self.ring_len -= flush_count;
        if next_move_time > self.state.print_time {
            self.state.print_time = next_move_time;
        }
        res.lookahead_flushes += 1;
        res.trapq_moves_emitted += flush_count as u32;
        res.did_emit_trapq = 1;
        flush_count
    }

    #[inline(always)]
    fn get_z_factor(&self, z_pos_raw: f64) -> f64 {
        let z_pos = z_pos_raw + self.cfg.tool_offset;
        if z_pos >= self.cfg.fade_end {
            0.0
        } else if z_pos >= self.cfg.fade_start {
            if self.cfg.fade_dist > 0.0 {
                (self.cfg.fade_end - z_pos) / self.cfg.fade_dist
            } else {
                0.0
            }
        } else {
            1.0
        }
    }

    /// Stage all mesh-split (or direct) toolhead `EngineMove`s for one G-code move
    /// `(prev_bm_pos -> next_gm_pos)` at `speed` into `self.seg_scratch`, validating
    /// every segment before mutating any state. Returns `(n_split_pts, did_fade_complete)`.
    fn stage_transform_move(
        &mut self,
        prev_bm_pos: &[f64; 4],
        prev_th_pos: &mut [f64; 4],
        next_pos: &[f64; 4],
        speed: f64,
    ) -> Result<(u32, Option<f64>), ()> {
        if self.cfg.bed_mesh_active == 0 {
            let mv_opt = self.build_checked_move(prev_th_pos, next_pos, speed)?;
            if let Some(ref mv) = mv_opt {
                *prev_th_pos = mv.end_pos;
            }
            self.seg_scratch.push(mv_opt);
            return Ok((0, None));
        }

        let factor = self.get_z_factor(next_pos[2]);
        let has_grid = self.cfg.has_z_mesh != 0
            && self.mesh_x_cnt >= 2
            && self.mesh_y_cnt >= 2
            && self.mesh_grid.len() == self.mesh_x_cnt * self.mesh_y_cnt
            && self.cfg.mesh_x_dist > 0.0
            && self.cfg.mesh_y_dist > 0.0
            && self.cfg.move_check_distance > 0.0
            && self.cfg.split_delta_z > 0.0;

        if self.cfg.has_z_mesh == 0 || factor == 0.0 {
            let mut fade_logged_z = None;
            if self.state.bm_log_fade_complete != 0 {
                fade_logged_z = Some(next_pos[2]);
            }
            let shifted = [
                next_pos[0],
                next_pos[1],
                next_pos[2] + self.cfg.fade_target,
                next_pos[3],
            ];
            let mv_opt = self.build_checked_move(prev_th_pos, &shifted, speed)?;
            if let Some(ref mv) = mv_opt {
                *prev_th_pos = mv.end_pos;
            }
            self.seg_scratch.push(mv_opt);
            return Ok((0, fade_logged_z));
        }

        if !has_grid {
            return Err(());
        }

        let tbl = &self.mesh_grid[..];
        let mx_cnt = self.mesh_x_cnt;
        let my_cnt = self.mesh_y_cnt;
        let mx_min = self.cfg.mesh_x_min;
        let mx_dist = self.cfg.mesh_x_dist;
        let my_min = self.cfg.mesh_y_min;
        let my_dist = self.cfg.mesh_y_dist;
        let ox = self.cfg.mesh_offset_x;
        let oy = self.cfg.mesh_offset_y;
        let fade_ofs = self.cfg.splitter_fade_offset;
        let chk_dist = self.cfg.move_check_distance;
        let split_dz = self.cfg.split_delta_z;

        let calc_z_off = |x: f64, y: f64| -> f64 {
            let z = mesh_calc_z_slice(tbl, mx_cnt, my_cnt, mx_min, mx_dist, my_min, my_dist, ox, oy, x, y);
            factor * (z - fade_ofs) + fade_ofs
        };

        let mut current_pos = *prev_bm_pos;
        let mut axis_move = [false; 4];
        let mut d2_xyz = 0.0f64;
        for k in 0..4 {
            let d = next_pos[k] - prev_bm_pos[k];
            if k < 3 {
                d2_xyz += d * d;
            }
            axis_move[k] = !isclose_zero(d);
        }
        let total_move_length = m_sqrt(d2_xyz);
        let mut z_offset = calc_z_off(prev_bm_pos[0], prev_bm_pos[1]);
        let mut distance_checked = 0.0f64;
        let mut splits = 0u32;

        if axis_move[0] || axis_move[1] {
            while distance_checked + chk_dist < total_move_length {
                distance_checked += chk_dist;
                let t = distance_checked / total_move_length;
                if !(0.0..=1.0).contains(&t) {
                    return Err(());
                }
                for k in 0..4 {
                    if axis_move[k] {
                        current_pos[k] = lerp(t, prev_bm_pos[k], next_pos[k]);
                    }
                }
                let next_z = calc_z_off(current_pos[0], current_pos[1]);
                if m_fabs(next_z - z_offset) >= split_dz {
                    z_offset = next_z;
                    let wp = [
                        current_pos[0],
                        current_pos[1],
                        current_pos[2] + z_offset,
                        current_pos[3],
                    ];
                    let mv_opt = self.build_checked_move(prev_th_pos, &wp, speed)?;
                    if let Some(ref mv) = mv_opt {
                        *prev_th_pos = mv.end_pos;
                    }
                    self.seg_scratch.push(mv_opt);
                    splits += 1;
                }
            }
        }

        let end_z = calc_z_off(next_pos[0], next_pos[1]);
        let end_wp = [
            next_pos[0],
            next_pos[1],
            next_pos[2] + end_z,
            next_pos[3],
        ];
        let mv_opt = self.build_checked_move(prev_th_pos, &end_wp, speed)?;
        if let Some(ref mv) = mv_opt {
            *prev_th_pos = mv.end_pos;
        }
        self.seg_scratch.push(mv_opt);
        splits += 1;

        Ok((splits, None))
    }

    fn commit_staged_segments(
        &mut self,
        prime_min_print_time: f64,
        res: &mut K2FastBlockResult,
    ) {
        let count = self.seg_scratch.len();
        for idx in 0..count {
            if let Some(mv) = self.seg_scratch[idx] {
                self.state.th_commanded_pos = mv.end_pos;
                let want_flush = self.push_ring_move(mv);
                if want_flush {
                    self.flush_to_trapq_inner(true, prime_min_print_time, res);
                }
            }
        }
        self.seg_scratch.clear();
    }
}

/// Try to parse and execute lightweight modal G-codes (`G90`, `G91`, `M82`, `M83`,
/// `G21`, `G17`, `G18`, `G19`, `G92 [X..] [Y..] [Z..] [E..]`) inline without breaking
/// block streaming, gated by `modal_mask` so user `[gcode_macro ...]` overrides fall back.
fn try_exec_modal_line(
    raw_clean: &[u8],
    modal_mask: u32,
    arc_enabled: bool,
    state: &mut K2FastSyncState,
) -> bool {
    if modal_mask == 0 {
        return false;
    }
    let mut pos = 0usize;
    let len = raw_clean.len();
    if len < 2 {
        return false;
    }

    // Optional `N<digits>` prefix
    if to_ascii_upper(raw_clean[pos]) == b'N' {
        pos += 1;
        while pos < len && is_ascii_ws(raw_clean[pos]) {
            pos += 1;
        }
        if pos < len && (raw_clean[pos] == b'+' || raw_clean[pos] == b'-') {
            pos += 1;
        }
        let n_start = pos;
        while pos < len && raw_clean[pos].is_ascii_digit() {
            pos += 1;
        }
        if pos == n_start {
            return false;
        }
        while pos < len && is_ascii_ws(raw_clean[pos]) {
            pos += 1;
        }
        if pos + 1 >= len {
            return false;
        }
    }

    let c0 = to_ascii_upper(raw_clean[pos]);
    if c0 != b'G' && c0 != b'M' {
        return false;
    }
    pos += 1;
    let num_start = pos;
    let mut code: u32 = 0;
    while pos < len && raw_clean[pos].is_ascii_digit() {
        let d = (raw_clean[pos] - b'0') as u32;
        if pos == num_start && d == 0 && pos + 1 < len && raw_clean[pos + 1].is_ascii_digit() {
            // Leading zero like G090 -> let Python handle
            return false;
        }
        code = code.saturating_mul(10).saturating_add(d);
        pos += 1;
    }
    if pos == num_start {
        return false;
    }
    if pos < len && !is_ascii_ws(raw_clean[pos]) && !is_ascii_alpha(raw_clean[pos]) {
        return false;
    }
    while pos < len && is_ascii_ws(raw_clean[pos]) {
        pos += 1;
    }

    match (c0, code) {
        (b'G', 90) if pos == len && (modal_mask & K2FAST_MODAL_G90) != 0 => {
            state.gm_absolute_coord = 1;
            true
        }
        (b'G', 91) if pos == len && (modal_mask & K2FAST_MODAL_G91) != 0 => {
            state.gm_absolute_coord = 0;
            true
        }
        (b'M', 82) if pos == len && (modal_mask & K2FAST_MODAL_M82) != 0 => {
            state.gm_absolute_extrude = 1;
            true
        }
        (b'M', 83) if pos == len && (modal_mask & K2FAST_MODAL_M83) != 0 => {
            state.gm_absolute_extrude = 0;
            true
        }
        (b'G', 21) if pos == len && (modal_mask & K2FAST_MODAL_G21) != 0 => true,
        (b'G', 17) if pos == len && arc_enabled && (modal_mask & K2FAST_MODAL_G17_19) != 0 => {
            state.arc_plane = K2FAST_ARC_PLANE_XY;
            true
        }
        (b'G', 18) if pos == len && arc_enabled && (modal_mask & K2FAST_MODAL_G17_19) != 0 => {
            state.arc_plane = K2FAST_ARC_PLANE_XZ;
            true
        }
        (b'G', 19) if pos == len && arc_enabled && (modal_mask & K2FAST_MODAL_G17_19) != 0 => {
            state.arc_plane = K2FAST_ARC_PLANE_YZ;
            true
        }
        (b'G', 92) if (modal_mask & K2FAST_MODAL_G92) != 0 => {
            let mut has_any = false;
            let mut seen = [false; 4];
            let mut vals = [0.0f64; 4];
            while pos < len {
                while pos < len && is_ascii_ws(raw_clean[pos]) {
                    pos += 1;
                }
                if pos >= len {
                    break;
                }
                let idx = match to_ascii_upper(raw_clean[pos]) {
                    b'X' => 0usize,
                    b'Y' => 1usize,
                    b'Z' => 2usize,
                    b'E' => 3usize,
                    _ => return false,
                };
                pos += 1;
                while pos < len && is_ascii_ws(raw_clean[pos]) {
                    pos += 1;
                }
                let Some(v) = parse_gcode_decimal(raw_clean, &mut pos) else {
                    return false;
                };
                seen[idx] = true;
                vals[idx] = v;
                has_any = true;
            }
            if !has_any {
                state.gm_base_pos = state.gm_last_pos;
            } else {
                for i in 0..4 {
                    if seen[i] {
                        let mut ofs = vals[i];
                        if i == 3 {
                            ofs *= state.gm_extrude_factor;
                        }
                        state.gm_base_pos[i] = state.gm_last_pos[i] - ofs;
                    }
                }
            }
            true
        }
        _ => false,
    }
}

/// Strip `;` comment, ASCII whitespace, and optional `*<digits>` checksum from a single line.
/// Returns `Ok(Some(clean_slice))` for non-empty ASCII code, `Ok(None)` for blank/comment-only,
/// or `Err(())` if non-ASCII bytes or malformed checksum precede `;`.
#[inline(always)]
fn clean_gcode_line(line: &[u8]) -> Result<Option<&[u8]>, ()> {
    let mut end = line.len();
    for (idx, &b) in line.iter().enumerate() {
        if b == b';' {
            end = idx;
            break;
        }
    }
    let mut start = 0usize;
    while start < end && is_ascii_ws(line[start]) {
        start += 1;
    }
    while end > start && is_ascii_ws(line[end - 1]) {
        end -= 1;
    }
    if start >= end {
        return Ok(None);
    }
    let bytes = &line[start..end];
    for &b in bytes {
        if b >= 0x80 {
            return Err(());
        }
    }
    let mut clean_len = bytes.len();
    if let Some(star_rel) = bytes.iter().rposition(|&b| b == b'*') {
        let tail = &bytes[star_rel + 1..];
        if tail.is_empty() || !tail.iter().all(|&b| b.is_ascii_digit()) {
            return Err(());
        }
        clean_len = star_rel;
        while clean_len > 0 && is_ascii_ws(bytes[clean_len - 1]) {
            clean_len -= 1;
        }
        if clean_len == 0 {
            return Ok(None);
        }
    }
    Ok(Some(&bytes[..clean_len]))
}

// ---------------------------------------------------------------------------
// Public `extern "C"` Entrypoints for `K2FastEngine`
// ---------------------------------------------------------------------------

#[no_mangle]
pub extern "C" fn k2fast_engine_create() -> *mut K2FastEngine {
    Box::into_raw(Box::new(K2FastEngine::new()))
}

#[no_mangle]
pub extern "C" fn k2fast_engine_destroy(engine: *mut K2FastEngine) {
    if !engine.is_null() {
        unsafe {
            drop(Box::from_raw(engine));
        }
    }
}

#[no_mangle]
pub extern "C" fn k2fast_engine_configure(
    engine: *mut K2FastEngine,
    cfg: *const K2FastEngineConfig,
) -> i32 {
    if engine.is_null() || cfg.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.cfg = unsafe { *cfg };
    0
}

#[no_mangle]
pub extern "C" fn k2fast_engine_set_mesh(
    engine: *mut K2FastEngine,
    grid_ptr: *const f64,
    x_cnt: usize,
    y_cnt: usize,
) -> i32 {
    if engine.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    if grid_ptr.is_null() || x_cnt < 2 || y_cnt < 2 {
        eng.mesh_grid.clear();
        eng.mesh_x_cnt = 0;
        eng.mesh_y_cnt = 0;
        return 0;
    }
    let Some(total) = x_cnt.checked_mul(y_cnt) else {
        return -1;
    };
    let src = unsafe { slice::from_raw_parts(grid_ptr, total) };
    eng.mesh_grid.clear();
    eng.mesh_grid.extend_from_slice(src);
    eng.mesh_x_cnt = x_cnt;
    eng.mesh_y_cnt = y_cnt;
    0
}

#[no_mangle]
pub extern "C" fn k2fast_engine_set_state(
    engine: *mut K2FastEngine,
    state: *const K2FastSyncState,
) -> i32 {
    if engine.is_null() || state.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.state = unsafe { *state };
    0
}

#[no_mangle]
pub extern "C" fn k2fast_engine_get_state(
    engine: *const K2FastEngine,
    out_state: *mut K2FastSyncState,
) -> i32 {
    if engine.is_null() || out_state.is_null() {
        return -1;
    }
    let eng = unsafe { &*engine };
    unsafe {
        *out_state = eng.state;
    }
    0
}

#[no_mangle]
pub extern "C" fn k2fast_engine_queue_len(engine: *const K2FastEngine) -> usize {
    if engine.is_null() {
        return 0;
    }
    unsafe { (*engine).ring_len }
}

#[no_mangle]
pub extern "C" fn k2fast_engine_reset_queue(engine: *mut K2FastEngine) {
    if !engine.is_null() {
        let eng = unsafe { &mut *engine };
        eng.ring_head = 0;
        eng.ring_len = 0;
        eng.overflow_cbs.clear();
        eng.state.junction_flush = K2FAST_LOOKAHEAD_FLUSH_TIME;
    }
}

#[no_mangle]
pub extern "C" fn k2fast_engine_set_flush_time(engine: *mut K2FastEngine, flush_time: f64) {
    if !engine.is_null() {
        unsafe {
            (*engine).state.junction_flush = flush_time;
        }
    }
}

#[no_mangle]
pub extern "C" fn k2fast_engine_limit_last_junction_speed(
    engine: *mut K2FastEngine,
    speed: f64,
) {
    if !engine.is_null() {
        let eng = unsafe { &mut *engine };
        if eng.ring_len > 0 {
            let idx = eng.ring_idx(eng.ring_len - 1);
            let s2 = speed * speed;
            eng.ring[idx].next_junction_v2 = m_min(eng.ring[idx].next_junction_v2, s2);
        }
    }
}

/// Attach or retrieve a non-zero callback slot ID on the last queued move in the ring buffer.
/// If the last move already has a `cb_slot != 0`, returns that existing `cb_slot` so Python can
/// append multiple callbacks onto the same slot! Returns `0` if the queue is empty.
#[no_mangle]
pub extern "C" fn k2fast_engine_attach_callback(
    engine: *mut K2FastEngine,
    proposed_cb_slot: u32,
) -> u32 {
    if engine.is_null() || proposed_cb_slot == 0 {
        return 0;
    }
    let eng = unsafe { &mut *engine };
    if eng.ring_len == 0 {
        return 0;
    }
    let idx = eng.ring_idx(eng.ring_len - 1);
    if eng.ring[idx].cb_slot == 0 {
        eng.ring[idx].cb_slot = proposed_cb_slot;
    }
    eng.ring[idx].cb_slot
}

/// Drain any overflow callbacks beyond `K2FAST_MAX_EMITTED_CBS` that matured during a flush.
#[no_mangle]
pub extern "C" fn k2fast_engine_drain_overflow_cbs(
    engine: *mut K2FastEngine,
    out_ids: *mut u32,
    out_times: *mut f64,
    max_count: usize,
) -> usize {
    if engine.is_null() || out_ids.is_null() || out_times.is_null() || max_count == 0 {
        return 0;
    }
    let eng = unsafe { &mut *engine };
    let n = eng.overflow_cbs.len().min(max_count);
    if n == 0 {
        return 0;
    }
    let ids = unsafe { slice::from_raw_parts_mut(out_ids, n) };
    let times = unsafe { slice::from_raw_parts_mut(out_times, n) };
    for i in 0..n {
        let (slot, t) = eng.overflow_cbs[i];
        ids[i] = slot;
        times[i] = t;
    }
    eng.overflow_cbs.drain(0..n);
    n
}

/// Explicitly flush queued native lookahead moves (`lazy != 0` or full `lazy == 0`) directly
/// into `c_helper.so`'s `trapq_append`.
#[no_mangle]
pub extern "C" fn k2fast_engine_flush_to_trapq(
    engine: *mut K2FastEngine,
    lazy: i32,
    prime_min_print_time: f64,
    out_state: *mut K2FastSyncState,
    out_result: *mut K2FastBlockResult,
) -> i32 {
    if engine.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.state.fade_completed_now = 0;
    eng.state.did_prime_transition = 0;
    eng.state.did_sync_print_time = 0;
    eng.overflow_cbs.clear();
    let mut res = K2FastBlockResult::default();
    let flushed = eng.flush_to_trapq_inner(lazy != 0, prime_min_print_time, &mut res);
    if !out_state.is_null() {
        unsafe {
            *out_state = eng.state;
        }
    }
    if !out_result.is_null() {
        unsafe {
            *out_result = res;
        }
    }
    flushed as i32
}

/// Push a single 4-axis `ToolHead.move(newpos, speed)` directly into the unified native
/// ring buffer (used when macros, `ExcludeObject`, or plugins call `toolhead.move` from Python).
/// Returns `0` on success, `< 0` if kinematic/extruder check failed (so Python `orig_move` raises).
#[no_mangle]
pub extern "C" fn k2fast_engine_push_toolhead_move(
    engine: *mut K2FastEngine,
    newpos_ptr: *const f64,
    speed: f64,
    prime_min_print_time: f64,
    out_state: *mut K2FastSyncState,
    out_result: *mut K2FastBlockResult,
) -> i32 {
    if engine.is_null() || newpos_ptr.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.state.fade_completed_now = 0;
    eng.state.did_prime_transition = 0;
    eng.state.did_sync_print_time = 0;
    eng.overflow_cbs.clear();
    let newpos_s = unsafe { slice::from_raw_parts(newpos_ptr, 4) };
    let newpos = [newpos_s[0], newpos_s[1], newpos_s[2], newpos_s[3]];
    let start_pos = eng.state.th_commanded_pos;

    let Ok(mv_opt) = eng.build_checked_move(&start_pos, &newpos, speed) else {
        return -1;
    };
    let mut res = K2FastBlockResult::default();
    if let Some(mv) = mv_opt {
        eng.state.th_commanded_pos = mv.end_pos;
        if eng.push_ring_move(mv) {
            eng.flush_to_trapq_inner(true, prime_min_print_time, &mut res);
        }
    }
    if !out_state.is_null() {
        unsafe {
            *out_state = eng.state;
        }
    }
    if !out_result.is_null() {
        unsafe {
            *out_result = res;
        }
    }
    0
}

/// Stream a raw byte block (`block_ptr[0..block_len]`, e.g. 8-32 KiB from `virtual_sdcard`
/// or joined command lines) through G-code parsing -> modal updates -> G2/G3 arc expansion
/// -> `bed_mesh` Z-splitting -> kinematic/extruder/max_flow checks -> lookahead ring buffer
/// -> direct C `trapq_append`.
///
/// Stops cleanly on a line boundary (`consumed_bytes`) whenever:
/// - `block_len` is exhausted (`K2FAST_STOP_BLOCK_DONE`)
/// - `print_time > pause_print_time` after a lazy flush (`K2FAST_STOP_BUFFER_FULL`)
/// - a non-fast command or error-producing move is encountered (`K2FAST_STOP_FALLBACK_LINE`,
///   with `consumed_bytes` pointing to the start of that line and all prior state intact)
/// - matured callbacks fill the inline batch (`K2FAST_STOP_CALLBACKS_FULL`)
#[no_mangle]
pub extern "C" fn k2fast_engine_process_block(
    engine: *mut K2FastEngine,
    block_ptr: *const u8,
    block_len: usize,
    require_newline: i32,
    debug_comments: i32,
    prime_min_print_time: f64,
    pause_print_time: f64,
    out_state: *mut K2FastSyncState,
    out_result: *mut K2FastBlockResult,
) -> i32 {
    if engine.is_null() || (block_len > 0 && block_ptr.is_null()) {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.state.fade_completed_now = 0;
    eng.state.did_prime_transition = 0;
    eng.state.did_sync_print_time = 0;
    eng.overflow_cbs.clear();

    let mut res = K2FastBlockResult::default();
    if block_len == 0 {
        if !out_state.is_null() {
            unsafe {
                *out_state = eng.state;
            }
        }
        if !out_result.is_null() {
            unsafe {
                *out_result = res;
            }
        }
        return 0;
    }

    let buf = unsafe { slice::from_raw_parts(block_ptr, block_len) };
    let mut cursor = 0usize;
    let mut parsed = K2FastGcodeLine::default();
    let modal_mask = eng.cfg.modal_fast_mask;

    while cursor < block_len {
        let line_start = cursor;
        let rel_nl = buf[cursor..].iter().position(|&b| b == b'\n');
        let (line_end, next_cursor) = match rel_nl {
            Some(off) => (cursor + off, cursor + off + 1),
            None => {
                if require_newline != 0 {
                    break;
                }
                (block_len, block_len)
            }
        };

        let mut line = &buf[line_start..line_end];
        if line.last() == Some(&b'\r') {
            line = &line[..line.len() - 1];
        }

        // Check for blank or comment-only lines
        match clean_gcode_line(line) {
            Err(()) => {
                res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                break;
            }
            Ok(None) => {
                // If debug logging is active and line had non-whitespace comment, let Python log it
                if debug_comments != 0 && line.iter().any(|&b| !is_ascii_ws(b)) {
                    res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                    break;
                }
                cursor = next_cursor;
                res.consumed_bytes = cursor as u64;
                res.lines_processed += 1;
                continue;
            }
            Ok(Some(clean)) => {
                // 1. Try G0 / G1 / G2 / G3 via `k2fast_parse_gcode_line`
                if k2fast_parse_gcode_line(line.as_ptr(), line.len(), &mut parsed) == 1 {
                    let cmd = parsed.cmd;
                    let mask = parsed.mask;

                    if cmd <= 1 {
                        // G0 / G1 linear move
                        if (mask & !MASK_XYZEF) != 0
                            || ((mask & K2FAST_MASK_F) != 0 && !(parsed.f > 0.0))
                        {
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        }

                        let mut cand_gm_pos = eng.state.gm_last_pos;
                        let base_pos = eng.state.gm_base_pos;
                        if eng.state.gm_absolute_coord != 0 {
                            if (mask & K2FAST_MASK_X) != 0 {
                                cand_gm_pos[0] = parsed.x + base_pos[0];
                            }
                            if (mask & K2FAST_MASK_Y) != 0 {
                                cand_gm_pos[1] = parsed.y + base_pos[1];
                            }
                            if (mask & K2FAST_MASK_Z) != 0 {
                                cand_gm_pos[2] = parsed.z + base_pos[2];
                            }
                        } else {
                            if (mask & K2FAST_MASK_X) != 0 {
                                cand_gm_pos[0] += parsed.x;
                            }
                            if (mask & K2FAST_MASK_Y) != 0 {
                                cand_gm_pos[1] += parsed.y;
                            }
                            if (mask & K2FAST_MASK_Z) != 0 {
                                cand_gm_pos[2] += parsed.z;
                            }
                        }
                        if (mask & K2FAST_MASK_E) != 0 {
                            let ev = parsed.e * eng.state.gm_extrude_factor;
                            if eng.state.gm_absolute_coord != 0
                                && eng.state.gm_absolute_extrude != 0
                            {
                                cand_gm_pos[3] = ev + base_pos[3];
                            } else {
                                cand_gm_pos[3] += ev;
                            }
                        }
                        let cand_speed = if (mask & K2FAST_MASK_F) != 0 {
                            parsed.f * eng.state.gm_speed_factor
                        } else {
                            eng.state.gm_speed
                        };

                        eng.seg_scratch.clear();
                        let prev_bm = eng.state.bm_last_pos;
                        let mut sim_th = eng.state.th_commanded_pos;
                        let Ok((splits, fade_z)) =
                            eng.stage_transform_move(&prev_bm, &mut sim_th, &cand_gm_pos, cand_speed)
                        else {
                            eng.seg_scratch.clear();
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        };

                        // Commit line atomically
                        eng.state.gm_last_pos = cand_gm_pos;
                        eng.state.gm_speed = cand_speed;
                        if eng.cfg.bed_mesh_active != 0 {
                            eng.state.bm_last_pos = cand_gm_pos;
                            if let Some(fz) = fade_z {
                                eng.state.bm_log_fade_complete = 0;
                                eng.state.fade_completed_now = 1;
                                eng.state.fade_completed_z = fz;
                            }
                        }
                        eng.commit_staged_segments(prime_min_print_time, &mut res);
                        res.g1_moves += 1;
                        res.mesh_splits += splits;
                    } else {
                        // G2 / G3 arc move
                        if eng.cfg.arc_enabled == 0
                            || eng.state.gm_absolute_coord == 0
                            || (mask & !MASK_ARC_ALLOWED) != 0
                            || ((mask & K2FAST_MASK_F) != 0 && !(parsed.f > 0.0))
                        {
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        }

                        let plane = eng.state.arc_plane;
                        let (o0, o1) = match plane {
                            K2FAST_ARC_PLANE_XY => (
                                if (mask & K2FAST_MASK_I) != 0 { parsed.i } else { 0.0 },
                                if (mask & K2FAST_MASK_J) != 0 { parsed.j } else { 0.0 },
                            ),
                            K2FAST_ARC_PLANE_XZ => (
                                if (mask & K2FAST_MASK_I) != 0 { parsed.i } else { 0.0 },
                                if (mask & K2FAST_MASK_K) != 0 { parsed.k } else { 0.0 },
                            ),
                            K2FAST_ARC_PLANE_YZ => (
                                if (mask & K2FAST_MASK_J) != 0 { parsed.j } else { 0.0 },
                                if (mask & K2FAST_MASK_K) != 0 { parsed.k } else { 0.0 },
                            ),
                            _ => {
                                res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                                break;
                            }
                        };
                        if o0 == 0.0 && o1 == 0.0 {
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        }

                        let lp = eng.state.gm_last_pos;
                        let bp = eng.state.gm_base_pos;
                        let ef = eng.state.gm_extrude_factor;
                        let cur_gpos = [
                            lp[0] - bp[0],
                            lp[1] - bp[1],
                            lp[2] - bp[2],
                            (lp[3] - bp[3]) / ef,
                        ];
                        let tgt_gpos = [
                            if (mask & K2FAST_MASK_X) != 0 { parsed.x } else { cur_gpos[0] },
                            if (mask & K2FAST_MASK_Y) != 0 { parsed.y } else { cur_gpos[1] },
                            if (mask & K2FAST_MASK_Z) != 0 { parsed.z } else { cur_gpos[2] },
                        ];
                        let ofs = [o0, o1];
                        let cw = if cmd == K2FAST_CMD_G2 { 1 } else { 0 };
                        let has_e = if (mask & K2FAST_MASK_E) != 0 { 1 } else { 0 };
                        let e_val = if has_e != 0 { parsed.e } else { 0.0 };
                        let abs_e = if eng.state.gm_absolute_extrude != 0 { 1 } else { 0 };

                        if eng.arc_scratch.len() < 512 * 4 {
                            eng.arc_scratch.resize(512 * 4, 0.0);
                        }
                        let mut has_e_move: i32 = 0;
                        let mut cap_segs = eng.arc_scratch.len() / 4;
                        let mut n_segs = k2fast_plan_arc(
                            cur_gpos.as_ptr(),
                            tgt_gpos.as_ptr(),
                            ofs.as_ptr(),
                            plane,
                            cw,
                            1,
                            has_e,
                            e_val,
                            abs_e,
                            eng.cfg.mm_per_arc_segment,
                            eng.cfg.arc_max_deviation,
                            eng.arc_scratch.as_mut_ptr(),
                            cap_segs,
                            &mut has_e_move,
                        );
                        if n_segs <= 0 {
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        }
                        if (n_segs as usize) > cap_segs {
                            cap_segs = n_segs as usize;
                            eng.arc_scratch.resize(cap_segs * 4, 0.0);
                            n_segs = k2fast_plan_arc(
                                cur_gpos.as_ptr(),
                                tgt_gpos.as_ptr(),
                                ofs.as_ptr(),
                                plane,
                                cw,
                                1,
                                has_e,
                                e_val,
                                abs_e,
                                eng.cfg.mm_per_arc_segment,
                                eng.cfg.arc_max_deviation,
                                eng.arc_scratch.as_mut_ptr(),
                                cap_segs,
                                &mut has_e_move,
                            );
                            if n_segs <= 0 {
                                res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                                break;
                            }
                        }

                        let seg_cnt = n_segs as usize;
                        let cand_speed = if (mask & K2FAST_MASK_F) != 0 {
                            parsed.f * eng.state.gm_speed_factor
                        } else {
                            eng.state.gm_speed
                        };

                        eng.seg_scratch.clear();
                        let mut sim_gm = eng.state.gm_last_pos;
                        let mut sim_bm = eng.state.bm_last_pos;
                        let mut sim_th = eng.state.th_commanded_pos;
                        let mut total_splits = 0u32;
                        let mut first_fade_z: Option<f64> = None;
                        let mut arc_ok = true;

                        for s in 0..seg_cnt {
                            let b = s * 4;
                            let px = eng.arc_scratch[b];
                            let py = eng.arc_scratch[b + 1];
                            let pz = eng.arc_scratch[b + 2];
                            let pe = eng.arc_scratch[b + 3];
                            sim_gm[0] = px + bp[0];
                            sim_gm[1] = py + bp[1];
                            sim_gm[2] = pz + bp[2];
                            if has_e_move != 0 {
                                if abs_e != 0 {
                                    sim_gm[3] = pe * ef + bp[3];
                                } else {
                                    sim_gm[3] += pe * ef;
                                }
                            }
                            let prev_bm_seg = sim_bm;
                            match eng.stage_transform_move(
                                &prev_bm_seg,
                                &mut sim_th,
                                &sim_gm,
                                cand_speed,
                            ) {
                                Ok((sp, fz)) => {
                                    total_splits += sp;
                                    if first_fade_z.is_none() {
                                        first_fade_z = fz;
                                    }
                                    if eng.cfg.bed_mesh_active != 0 {
                                        sim_bm = sim_gm;
                                    }
                                }
                                Err(()) => {
                                    arc_ok = false;
                                    break;
                                }
                            }
                        }

                        if !arc_ok {
                            eng.seg_scratch.clear();
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        }

                        eng.state.gm_last_pos = sim_gm;
                        eng.state.gm_speed = cand_speed;
                        if eng.cfg.bed_mesh_active != 0 {
                            eng.state.bm_last_pos = sim_bm;
                            if let Some(fz) = first_fade_z {
                                eng.state.bm_log_fade_complete = 0;
                                eng.state.fade_completed_now = 1;
                                eng.state.fade_completed_z = fz;
                            }
                        }
                        eng.commit_staged_segments(prime_min_print_time, &mut res);
                        res.arc_segments += seg_cnt as u32;
                        res.mesh_splits += total_splits;
                    }
                } else if !try_exec_modal_line(
                    clean,
                    modal_mask,
                    eng.cfg.arc_enabled != 0,
                    &mut eng.state,
                ) {
                    res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                    break;
                }
            }
        }

        cursor = next_cursor;
        res.consumed_bytes = cursor as u64;
        res.lines_processed += 1;

        if res.overflow_cb_count > 0 || res.emitted_cb_count as usize >= K2FAST_MAX_EMITTED_CBS - 4 {
            res.stop_reason = K2FAST_STOP_CALLBACKS_FULL;
            break;
        }
        if eng.state.special_queuing_state_active == 0 && eng.state.print_time > pause_print_time {
            res.stop_reason = K2FAST_STOP_BUFFER_FULL;
            break;
        }
    }

    if !out_state.is_null() {
        unsafe {
            *out_state = eng.state;
        }
    }
    if !out_result.is_null() {
        unsafe {
            *out_result = res;
        }
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;
    use core::mem::{offset_of, size_of};
    use core::ptr;

    #[derive(Clone, Debug)]
    struct RecordedTrapqCall {
        tq: usize,
        print_time: f64,
        accel_t: f64,
        cruise_t: f64,
        decel_t: f64,
        sx: f64,
        sy: f64,
        sz: f64,
        rx: f64,
        ry: f64,
        rz: f64,
        start_v: f64,
        cruise_v: f64,
        accel: f64,
    }

    static mut RECORDED_CALLS: Option<Vec<RecordedTrapqCall>> = None;

    unsafe extern "C" fn mock_trapq_append(
        tq: *mut c_void,
        print_time: f64,
        accel_t: f64,
        cruise_t: f64,
        decel_t: f64,
        sx: f64,
        sy: f64,
        sz: f64,
        rx: f64,
        ry: f64,
        rz: f64,
        start_v: f64,
        cruise_v: f64,
        accel: f64,
    ) {
        if let Some(ref mut v) = *ptr::addr_of_mut!(RECORDED_CALLS) {
            v.push(RecordedTrapqCall {
                tq: tq as usize,
                print_time,
                accel_t,
                cruise_t,
                decel_t,
                sx,
                sy,
                sz,
                rx,
                ry,
                rz,
                start_v,
                cruise_v,
                accel,
            });
        }
    }

    fn base_test_config() -> K2FastEngineConfig {
        K2FastEngineConfig {
            trapq_append_fn: (mock_trapq_append as *const () as usize) as u64,
            xyz_trapq: 0x1111,
            ext_trapq: 0x2222,
            max_velocity: 800.0,
            max_accel: 20000.0,
            junction_deviation: 0.001,
            mcr_pseudo_accel: 10000.0,
            max_z_velocity: 30.0,
            max_z_accel: 1000.0,
            limits_min: [0.0, 0.0, -5.0],
            limits_max: [350.0, 350.0, 350.0],
            max_e_velocity: 120.0,
            max_e_accel: 5000.0,
            max_e_dist: 50.0,
            max_extrude_ratio: 10.0,
            nozzle_diameter: 0.8,
            filament_area: 2.405281875,
            instant_corner_v: 1.0,
            max_flow: 0.0,
            mm_per_arc_segment: 1.0,
            arc_max_deviation: 0.01,
            mesh_x_min: 10.0,
            mesh_x_dist: 165.0,
            mesh_y_min: 10.0,
            mesh_y_dist: 165.0,
            mesh_offset_x: 0.0,
            mesh_offset_y: 0.0,
            fade_start: 1.0,
            fade_end: 10.0,
            fade_dist: 9.0,
            fade_target: 0.0,
            tool_offset: 0.0,
            splitter_fade_offset: 0.0,
            move_check_distance: 5.0,
            split_delta_z: 0.01,
            has_extruder: 1,
            can_extrude: 1,
            enable_pa_extrude_only: 0,
            arc_enabled: 1,
            bed_mesh_active: 1,
            has_z_mesh: 1,
            modal_fast_mask: K2FAST_MODAL_ALL,
            _pad: 0,
        }
    }

    #[test]
    fn test_fixed_cross_arch_abi_sizes() {
        assert_eq!(size_of::<K2FastEngineConfig>(), 344);
        assert_eq!(offset_of!(K2FastEngineConfig, has_extruder), 312);
        assert_eq!(size_of::<K2FastSyncState>(), 216);
        assert_eq!(offset_of!(K2FastSyncState, gm_absolute_coord), 184);
        assert_eq!(size_of::<K2FastBlockResult>(), 432);
        assert_eq!(offset_of!(K2FastBlockResult, stop_reason), 392);
    }

    #[test]
    fn test_engine_streams_g1_g2_mesh_and_emits_direct_trapq_calls() {
        unsafe {
            *ptr::addr_of_mut!(RECORDED_CALLS) = Some(Vec::new());
        }
        let eng = k2fast_engine_create();
        assert!(!eng.is_null());

        let cfg = base_test_config();
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let grid = vec![
            0.00, 0.05, -0.04,
            0.02, -0.03, 0.06,
            -0.02, 0.04, 0.01,
        ];
        assert_eq!(k2fast_engine_set_mesh(eng, grid.as_ptr(), 3, 3), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [100.0, 100.0, 0.2, 0.0];
        st.bm_last_pos = [100.0, 100.0, 0.2, 0.0];
        st.th_commanded_pos = [100.0, 100.0, 0.2, 0.0];
        st.gm_speed = 100.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 1.0;
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        let block = b"; layer 1\nG90\nM83\nG92 E0\nG1 X220 Y180 E2.5 F12000\nG2 X240 Y200 I0 J20 E0.8 F9000\nM106 S255\n";
        let mut out_st = K2FastSyncState::default();
        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                block.as_ptr(),
                block.len(),
                1,
                0,
                0.250,
                1e9,
                &mut out_st,
                &mut res,
            ),
            0
        );
        // Should stop cleanly right before `M106 S255\n` and have already primed mid-arc!
        assert_eq!(res.stop_reason, K2FAST_STOP_FALLBACK_LINE);
        assert_eq!(&block[res.consumed_bytes as usize..], b"M106 S255\n");
        assert_eq!(res.g1_moves, 1);
        assert!(res.arc_segments > 10);
        assert!(res.mesh_splits > 10);
        assert_eq!(out_st.did_prime_transition, 1);
        assert_eq!(out_st.did_sync_print_time, 1);

        // Attach a callback slot to the tail move, then full-flush remaining tail to trapq
        let cb_slot = k2fast_engine_attach_callback(eng, 7);
        assert_eq!(cb_slot, 7);
        // Second callback on the same move must reuse slot 7
        assert_eq!(k2fast_engine_attach_callback(eng, 8), 7);

        let mut flush_res = K2FastBlockResult::default();
        let flushed = k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut out_st, &mut flush_res);
        assert!(flushed > 0);
        assert_eq!(k2fast_engine_queue_len(eng), 0);
        assert_eq!(flush_res.emitted_cb_count, 1);
        assert_eq!(flush_res.emitted_cb_ids[0], 7);
        assert!((flush_res.emitted_cb_times[0] - out_st.print_time).abs() < 1e-12);

        let calls = unsafe { (*ptr::addr_of!(RECORDED_CALLS)).as_ref().unwrap() };
        let first_xyz = calls.iter().find(|c| c.tq == 0x1111).unwrap();
        assert!((first_xyz.print_time - 0.250).abs() < 1e-12);
        assert!(first_xyz.accel_t >= 0.0 && first_xyz.cruise_t >= 0.0 && first_xyz.decel_t >= 0.0);
        assert!((first_xyz.sx - 100.0).abs() < 1e-9 && (first_xyz.sy - 100.0).abs() < 1e-9);
        assert!(first_xyz.sz > 0.1 && first_xyz.sz < 0.3);
        assert!((first_xyz.rx * first_xyz.rx + first_xyz.ry * first_xyz.ry + first_xyz.rz * first_xyz.rz - 1.0).abs() < 1e-9);
        assert_eq!(first_xyz.start_v, 0.0);
        assert!(first_xyz.cruise_v > 0.0 && first_xyz.accel > 0.0);
        assert!(calls.iter().any(|c| c.tq == 0x2222 && c.rx == 1.0 && c.ry == 1.0 && c.rz == 0.0));

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_transactional_error_rollback_and_overflow_callbacks() {
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_fn = 0;
        cfg.bed_mesh_active = 0;
        cfg.max_flow = 24.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [100.0, 100.0, 0.4, 0.0];
        st.th_commanded_pos = [100.0, 100.0, 0.4, 0.0];
        st.gm_speed = 200.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 100.0; // Prevent lazy flush while queuing 40 moves
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Queue 40 short valid moves, attaching a distinct callback slot to each
        for k in 1..=40u32 {
            let newpos = [100.0 + (k as f64), 100.0, 0.4, (k as f64) * 0.05];
            assert_eq!(
                k2fast_engine_push_toolhead_move(
                    eng,
                    newpos.as_ptr(),
                    200.0,
                    0.250,
                    &mut st,
                    ptr::null_mut(),
                ),
                0
            );
            assert_eq!(k2fast_engine_attach_callback(eng, k), k);
        }
        assert_eq!(k2fast_engine_queue_len(eng), 40);

        // Now stream an out-of-bounds move (`X400 > 350.0`): must stop at byte 0 and leave state intact!
        st.gm_last_pos = st.th_commanded_pos;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);
        let bad_block = b"G1 X400 Y100 E1.0 F12000\n";
        let mut after_bad = K2FastSyncState::default();
        let mut bad_res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                bad_block.as_ptr(),
                bad_block.len(),
                1,
                0,
                0.250,
                1e9,
                &mut after_bad,
                &mut bad_res,
            ),
            0
        );
        assert_eq!(bad_res.stop_reason, K2FAST_STOP_FALLBACK_LINE);
        assert_eq!(bad_res.consumed_bytes, 0);
        assert_eq!(after_bad.gm_last_pos, st.gm_last_pos);
        assert_eq!(k2fast_engine_queue_len(eng), 40);

        // Flush all 40 moves: 32 inline + 8 overflow callbacks, zero dropped!
        let mut flush_res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut after_bad, &mut flush_res),
            40
        );
        assert_eq!(flush_res.emitted_cb_count as usize, K2FAST_MAX_EMITTED_CBS);
        assert_eq!(flush_res.overflow_cb_count, 8);

        let mut ov_ids = [0u32; 16];
        let mut ov_times = [0.0f64; 16];
        let drained = k2fast_engine_drain_overflow_cbs(
            eng,
            ov_ids.as_mut_ptr(),
            ov_times.as_mut_ptr(),
            16,
        );
        assert_eq!(drained, 8);
        assert_eq!(ov_ids[0], 33);
        assert_eq!(ov_ids[7], 40);
        assert!(ov_times[7] <= after_bad.print_time + 1e-12);

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_ring_buffer_auto_grow_beyond_4096_moves() {
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_fn = 0;
        cfg.bed_mesh_active = 0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_speed = 800.0;
        st.junction_flush = 1000.0;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        for i in 1..=5000 {
            let np = [(i as f64) * 0.05, 10.0, 0.2, (i as f64) * 0.001];
            assert_eq!(
                k2fast_engine_push_toolhead_move(
                    eng,
                    np.as_ptr(),
                    800.0,
                    0.250,
                    &mut st,
                    ptr::null_mut(),
                ),
                0
            );
        }
        assert_eq!(k2fast_engine_queue_len(eng), 5000);
        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut st, &mut res),
            5000
        );
        assert_eq!(k2fast_engine_queue_len(eng), 0);
        k2fast_engine_destroy(eng);
    }
}
