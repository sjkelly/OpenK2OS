//! Consolidated zero-Python native motion engine (`virtual_sdcard` / G-code bytes
//! -> G0/G1/G2/G3 + modal + M204/SET_VELOCITY_LIMIT + ExcludeObject parser ->
//! active ExcludeObject offset transform -> arc chord expander -> `bed_mesh`
//! Z-fade & splitter -> CoreXY/Cartesian + Extruder/`SET_MAX_FLOW` check ->
//! power-of-two lookahead ring buffer -> direct C `trapq_append` calls into
//! `c_helper.so`).
//!
//! Eliminates per-segment Python `Move` allocations, string splitting/encoding,
//! block breakouts on per-feature accel/object transitions, and CFFI ping-pong
//! marshaling on `CPU1` while maintaining 100% IEEE-754 floating-point
//! equivalence with upstream Klipper.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::ffi::c_void;
use core::mem;
use core::slice;
use core::str;

use crate::arcs::{k2fast_plan_arc, K2FAST_ARC_PLANE_XY, K2FAST_ARC_PLANE_XZ, K2FAST_ARC_PLANE_YZ};
use crate::gcode::{
    is_ascii_alpha, is_ascii_ws, k2fast_parse_gcode_line, parse_gcode_decimal, to_ascii_upper,
    K2FastGcodeLine, K2FAST_CMD_G2, K2FAST_MASK_E, K2FAST_MASK_F, K2FAST_MASK_I, K2FAST_MASK_J,
    K2FAST_MASK_K, K2FAST_MASK_X, K2FAST_MASK_Y, K2FAST_MASK_Z,
};
use crate::math::{m_fabs, m_max, m_min, m_sqrt};
use crate::mesh::{isclose_zero, lerp, mesh_calc_z_slice};
use crate::scurve::{
    build_master_scurve, calc_move_jerk, scurve_lookahead_v2, slice_master_for_submove,
    MasterSliceCursor, SCURVE_ARC_COALESCE_COS_MIN, SCURVE_ARC_COALESCE_MAX_CHORD_MM,
    SCURVE_COALESCE_COS_MIN,
};

pub const K2FAST_LOOKAHEAD_FLUSH_TIME: f64 = 0.150;
/// Extended 7-segment S-curve lookahead horizon (`750 ms` / up to `2,048` sub-moves per
/// lazy batch inside the pre-allocated `4,096`-slot `mlockall`ed ring, `< 1.3 MiB` RAM)
/// eliminating planner starvation and mid-wave corner velocity dips on dense gyroid infill
/// and `0.05 mm` arc chords while keeping legacy trapezoidal (`max_jerk == 0`) parity exact.
pub const K2FAST_SCURVE_LOOKAHEAD_FLUSH_TIME: f64 = 0.750;
pub const K2FAST_SCURVE_LOOKAHEAD_MAX_MOVES: usize = 2048;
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
pub const K2FAST_MODAL_M204: u32 = 1 << 7;
pub const K2FAST_MODAL_SET_VELOCITY_LIMIT: u32 = 1 << 8;
pub const K2FAST_MODAL_EXCLUDE_OBJECT: u32 = 1 << 9;
pub const K2FAST_MODAL_ALL: u32 = 0x3ff;

pub const K2FAST_VEL_UPDATED_M204: u32 = 1 << 0;
pub const K2FAST_VEL_UPDATED_SVL: u32 = 1 << 1;
pub const K2FAST_VEL_UPDATED_JERK: u32 = 1 << 2;

const MASK_XYZEF: u32 =
    K2FAST_MASK_X | K2FAST_MASK_Y | K2FAST_MASK_Z | K2FAST_MASK_E | K2FAST_MASK_F;
const MASK_ARC_ALLOWED: u32 = MASK_XYZEF | K2FAST_MASK_I | K2FAST_MASK_J | K2FAST_MASK_K;

/// Exact C ABI layout of `MoveSeg` / `struct trapq_seg` in `k2chelper` (`11 * f64 = 88` bytes),
/// supporting both Stage-1 trapezoidal (`c3 == 0.0`) and Stage-2 7-segment cubic S-curve
/// (`d(t) = (c1 + (c2 + c3 * t) * t) * t`) segments in a single bulk `trapq_append_segs` call.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct K2TrapqSeg {
    pub print_time: f64,
    pub move_t: f64,
    pub c1: f64,
    pub c2: f64,
    pub c3: f64,
    pub start_x: f64,
    pub start_y: f64,
    pub start_z: f64,
    pub axes_r_x: f64,
    pub axes_r_y: f64,
    pub axes_r_z: f64,
}

const _: () = assert!(mem::size_of::<K2TrapqSeg>() == 11 * 8);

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

/// Bulk C ABI signature of `trapq_append_segs` in `k2chelper`.
pub type TrapqAppendSegsFn = unsafe extern "C" fn(
    tq: *mut c_void,
    segs: *const K2TrapqSeg,
    count: i32,
);

/// Configuration and kinematic limits pushed from Python whenever limits,
/// active extruder parameters, `ExcludeObject`, or `bed_mesh` metadata change.
///
/// Uses `u64` for raw C pointers so struct size and field offsets are identical
/// across 32-bit ARMv7 (`arm-linux-gnueabihf`) and 64-bit `x86_64`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct K2FastEngineConfig {
    pub trapq_append_fn: u64,
    pub trapq_append_segs_fn: u64,
    pub xyz_trapq: u64,
    pub ext_trapq: u64,

    pub max_velocity: f64,
    pub max_accel: f64,
    pub max_jerk: f64,
    pub junction_deviation: f64,
    pub mcr_pseudo_accel: f64,
    pub max_z_velocity: f64,
    pub max_z_accel: f64,
    pub limits_min: [f64; 3],
    pub limits_max: [f64; 3],
    pub silent_accel_cap: f64,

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
    pub eo_transform_active: u32,
}

/// Live position, modal, dynamic velocity-limit, `ExcludeObject`, and timing state
/// synchronized between Python and Rust.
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

    pub th_max_velocity: f64,
    pub th_max_accel: f64,
    pub th_square_corner_velocity: f64,
    pub th_min_cruise_ratio: f64,
    pub th_max_jerk: f64,
    pub th_junction_deviation: f64,
    pub th_mcr_pseudo_accel: f64,

    pub eo_offset: [f64; 4],
    pub eo_last_pos: [f64; 4],
    pub eo_last_pos_extruded: [f64; 4],
    pub eo_last_pos_excluded: [f64; 4],
    pub eo_max_pos_extruded: f64,
    pub eo_max_pos_excluded: f64,
    pub eo_extruder_adj: f64,
    pub eo_last_speed: f64,

    pub gm_absolute_coord: u32,
    pub gm_absolute_extrude: u32,
    pub arc_plane: i32,
    pub bm_log_fade_complete: u32,
    pub fade_completed_now: u32,
    pub special_queuing_state_active: u32,
    pub did_prime_transition: u32,
    pub did_sync_print_time: u32,

    pub eo_current_object_idx: i32,
    pub eo_initial_extrusion_moves: u32,
    pub eo_in_excluded_region: u32,
    pub eo_was_excluded_at_start: u32,
    pub eo_did_update_current: u32,
    pub eo_has_last_speed: u32,
    pub did_update_velocity_limits: u32,
    pub _pad: u32,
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
    pub velocity_limit_updates: u32,
    pub eo_markers: u32,
    pub excluded_moves: u32,
    pub _pad: u32,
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
            velocity_limit_updates: 0,
            eo_markers: 0,
            excluded_moves: 0,
            _pad: 0,
        }
    }
}

#[derive(Clone, Debug)]
struct ExcludeObjectEntry {
    name_upper: Vec<u8>,
    is_excluded: bool,
}

#[derive(Clone, Copy, Debug)]
struct EoSimState {
    offset: [f64; 4],
    last_pos: [f64; 4],
    last_pos_extruded: [f64; 4],
    last_pos_excluded: [f64; 4],
    max_pos_extruded: f64,
    max_pos_excluded: f64,
    extruder_adj: f64,
    last_speed: f64,
    current_object_idx: i32,
    initial_extrusion_moves: u32,
    in_excluded_region: u32,
    has_last_speed: u32,
}

impl EoSimState {
    #[inline(always)]
    fn from_sync(st: &K2FastSyncState) -> Self {
        Self {
            offset: st.eo_offset,
            last_pos: st.eo_last_pos,
            last_pos_extruded: st.eo_last_pos_extruded,
            last_pos_excluded: st.eo_last_pos_excluded,
            max_pos_extruded: st.eo_max_pos_extruded,
            max_pos_excluded: st.eo_max_pos_excluded,
            extruder_adj: st.eo_extruder_adj,
            last_speed: st.eo_last_speed,
            current_object_idx: st.eo_current_object_idx,
            initial_extrusion_moves: st.eo_initial_extrusion_moves,
            in_excluded_region: st.eo_in_excluded_region,
            has_last_speed: st.eo_has_last_speed,
        }
    }

    #[inline(always)]
    fn commit_to_sync(&self, st: &mut K2FastSyncState) {
        st.eo_offset = self.offset;
        st.eo_last_pos = self.last_pos;
        st.eo_last_pos_extruded = self.last_pos_extruded;
        st.eo_last_pos_excluded = self.last_pos_excluded;
        st.eo_max_pos_extruded = self.max_pos_extruded;
        st.eo_max_pos_excluded = self.max_pos_excluded;
        st.eo_extruder_adj = self.extruder_adj;
        st.eo_last_speed = self.last_speed;
        st.eo_initial_extrusion_moves = self.initial_extrusion_moves;
        st.eo_in_excluded_region = self.in_excluded_region;
        st.eo_has_last_speed = self.has_last_speed;
    }

    /// Exact port of `ExcludeObject.move(newpos, speed)` (`extras/exclude_object.py`).
    /// Returns `Some(tx_pos)` to forward to `next_transform.move(tx_pos, speed)`,
    /// or `None` when the move is ignored inside an excluded object.
    #[inline(always)]
    fn step_move(
        &mut self,
        objects: &[ExcludeObjectEntry],
        newpos: &[f64; 4],
        speed: f64,
    ) -> Option<[f64; 4]> {
        let move_in_excluded_region = self.current_object_idx >= 0
            && (self.current_object_idx as usize) < objects.len()
            && objects[self.current_object_idx as usize].is_excluded
            && self.initial_extrusion_moves == 0;

        self.last_speed = speed;
        self.has_last_speed = 1;

        if move_in_excluded_region {
            self.in_excluded_region = 1;
            self.offset[0] = newpos[0] - self.last_pos_extruded[0];
            self.offset[1] = newpos[1] - self.last_pos_extruded[1];
            self.offset[2] = newpos[2] - self.last_pos_extruded[2];
            self.offset[3] = (self.offset[3] + newpos[3]) - self.last_pos[3];
            self.last_pos = *newpos;
            self.last_pos_excluded = *newpos;
            self.max_pos_excluded = m_max(self.max_pos_excluded, newpos[3]);
            return None;
        }

        if self.in_excluded_region != 0 {
            self.in_excluded_region = 0;
            self.extruder_adj = (self.max_pos_excluded - self.last_pos_excluded[3])
                - (self.max_pos_extruded - self.last_pos_extruded[3]);
        }

        if self.initial_extrusion_moves > 0 && self.last_pos[3] != newpos[3] {
            self.initial_extrusion_moves -= 1;
        }

        self.last_pos = *newpos;
        self.last_pos_extruded = *newpos;
        self.max_pos_extruded = m_max(self.max_pos_extruded, newpos[3]);

        if (self.offset[0] != 0.0 || self.offset[1] != 0.0)
            && (newpos[0] != self.last_pos_excluded[0]
                || newpos[1] != self.last_pos_excluded[1])
        {
            self.offset[0] = 0.0;
            self.offset[1] = 0.0;
            self.offset[2] = 0.0;
            self.offset[3] += self.extruder_adj;
            self.extruder_adj = 0.0;
        }

        if self.offset[2] != 0.0 && newpos[2] != self.last_pos_excluded[2] {
            self.offset[2] = 0.0;
        }

        if self.extruder_adj != 0.0 && newpos[3] != self.last_pos_excluded[3] {
            self.offset[3] += self.extruder_adj;
            self.extruder_adj = 0.0;
        }

        Some([
            newpos[0] - self.offset[0],
            newpos[1] - self.offset[1],
            newpos[2] - self.offset[2],
            newpos[3] - self.offset[3],
        ])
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
    mcr_accel: f64,
    jerk: f64,
    base_max_accel: f64,
    base_max_jerk: f64,
    junction_deviation: f64,
    corner_v2: f64,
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
    req_flow_mm3_s: f64,
    cb_slot: u32,
    is_kinematic: bool,
    flow_capped: bool,
    foc_tapered: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct SuperMoveSpan {
    start_off: usize,
    end_off: usize,
    total_d: f64,
    accel: f64,
    mcr_accel: f64,
    jerk: f64,
    max_cruise_v2: f64,
    max_start_v2: f64,
    max_mcr_start_v2: f64,
    s_start_v2: f64,
    s_cruise_v2: f64,
    s_end_v2: f64,
    has_cruise: bool,
    arc_clamped: bool,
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
        self.mcr_accel = m_min(self.mcr_accel, self.accel);
        self.jerk = calc_move_jerk(false, self.accel, self.base_max_accel, self.base_max_jerk);
        self.delta_v2 = 2.0 * self.move_d * self.accel;
        self.mcr_delta_v2 = m_min(self.mcr_delta_v2, self.delta_v2);
    }
}

#[inline(always)]
fn can_coalesce_scurve_base(prev: &EngineMove, curr: &EngineMove, pa_extrude_only: bool) -> bool {
    if prev.jerk <= 0.0 || curr.jerk <= 0.0 {
        return false;
    }
    if prev.is_kinematic != curr.is_kinematic {
        return false;
    }
    if m_fabs(prev.accel - curr.accel) > 1.0e-6 * prev.accel {
        return false;
    }
    if m_fabs(prev.jerk - curr.jerk) > 1.0e-6 * prev.jerk {
        return false;
    }
    if m_fabs(prev.max_cruise_v2 - curr.max_cruise_v2) > 1.0e-6 * prev.max_cruise_v2 {
        return false;
    }
    if prev.next_junction_v2 < prev.max_cruise_v2 * (1.0 - 1.0e-9) {
        return false;
    }
    let prev_has_e = prev.axes_d[3] != 0.0;
    let curr_has_e = curr.axes_d[3] != 0.0;
    if prev_has_e != curr_has_e {
        return false;
    }
    if prev_has_e
        && ((prev.axes_r[3] > 0.0) != (curr.axes_r[3] > 0.0)
            || m_fabs(prev.axes_r[3] - curr.axes_r[3]) > 0.005)
    {
        return false;
    }
    if prev_has_e {
        let prev_pa = prev.axes_r[3] > 0.0
            && (prev.axes_d[0] != 0.0 || prev.axes_d[1] != 0.0 || pa_extrude_only);
        let curr_pa = curr.axes_r[3] > 0.0
            && (curr.axes_d[0] != 0.0 || curr.axes_d[1] != 0.0 || pa_extrude_only);
        if prev_pa != curr_pa {
            return false;
        }
    }
    true
}

#[inline(always)]
fn try_coalesce_scurve_into_span(
    span: &mut SuperMoveSpan,
    prev: &EngineMove,
    curr: &EngineMove,
    pa_extrude_only: bool,
    is_committed_head: bool,
) -> bool {
    if !can_coalesce_scurve_base(prev, curr, pa_extrude_only) {
        return false;
    }
    if !prev.is_kinematic {
        return curr.corner_v2 >= span.max_cruise_v2 * (1.0 - 1.0e-9);
    }
    let dot = prev.axes_r[0] * curr.axes_r[0]
        + prev.axes_r[1] * curr.axes_r[1]
        + prev.axes_r[2] * curr.axes_r[2];

    // 1. Collinear / unconstrained coalescing (`bed_mesh` Z-splits & gentle curves):
    if dot >= SCURVE_COALESCE_COS_MIN && curr.corner_v2 >= span.max_cruise_v2 * (1.0 - 1.0e-9) {
        return true;
    }

    // 2. Smooth constant-curvature short-chord arc coalescing (`G2`/`G3` circles, fillets, holes):
    // Coalesces chords `<= 2.5 mm` turning by `<= 15 deg` into a single smooth tangential S-curve
    // cruising at the arc's centripetal speed limit (`min(corner_v2)`), eliminating per-chord
    // 6-segment cubic S-curve sawtooth oscillations and `stepcompress` packet floods.
    if prev.move_d <= SCURVE_ARC_COALESCE_MAX_CHORD_MM
        && curr.move_d <= SCURVE_ARC_COALESCE_MAX_CHORD_MM
        && dot >= SCURVE_ARC_COALESCE_COS_MIN
        && curr.corner_v2 > 0.0
    {
        if is_committed_head && curr.corner_v2 < span.max_start_v2 * (1.0 - 1.0e-9) {
            return false;
        }
        let curvature_compatible = if !span.arc_clamped {
            span.total_d <= SCURVE_ARC_COALESCE_MAX_CHORD_MM
        } else {
            curr.corner_v2 >= 0.75 * span.max_cruise_v2
                && curr.corner_v2 <= 1.35 * span.max_cruise_v2
        };
        if curvature_compatible {
            let new_ceil = m_min(span.max_cruise_v2, curr.corner_v2);
            span.arc_clamped = true;
            span.max_cruise_v2 = new_ceil;
            span.max_start_v2 = m_min(span.max_start_v2, new_ceil);
            span.max_mcr_start_v2 = m_min(span.max_mcr_start_v2, span.max_start_v2);
            return true;
        }
    }
    false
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

    let mut corner_v2 = m_min(
        m_min(curr.max_cruise_v2, prev.max_cruise_v2),
        prev.next_junction_v2,
    );

    if extruder_icv >= 0.0 {
        let diff_r = curr.axes_r[3] - prev.axes_r[3];
        if diff_r != 0.0 {
            let ea_v = extruder_icv / m_fabs(diff_r);
            let ea_v2 = ea_v * ea_v;
            corner_v2 = m_min(corner_v2, ea_v2);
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
            corner_v2 = m_min(corner_v2, move_jd_v2);
            corner_v2 = m_min(corner_v2, pmove_jd_v2);
            corner_v2 = m_min(corner_v2, move_centripetal_v2);
            corner_v2 = m_min(corner_v2, pmove_centripetal_v2);
        }
    }

    curr.corner_v2 = corner_v2;
    let fwd_reach_v2 = if prev.jerk > 0.0 {
        scurve_lookahead_v2(prev.max_start_v2, prev.move_d, prev.accel, prev.jerk)
    } else {
        prev.max_start_v2 + prev.delta_v2
    };
    let max_start_v2 = m_min(corner_v2, fwd_reach_v2);
    curr.max_start_v2 = max_start_v2;

    let fwd_mcr_v2 = if prev.jerk > 0.0 {
        scurve_lookahead_v2(prev.max_mcr_start_v2, prev.move_d, prev.mcr_accel, prev.jerk)
    } else {
        prev.max_mcr_start_v2 + prev.mcr_delta_v2
    };
    curr.max_mcr_start_v2 = m_min(max_start_v2, fwd_mcr_v2);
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

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn build_trapezoid_segs(
    mut print_time: f64,
    accel_t: f64,
    cruise_t: f64,
    decel_t: f64,
    mut sx: f64,
    mut sy: f64,
    mut sz: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    start_v: f64,
    cruise_v: f64,
    accel: f64,
) -> ([K2TrapqSeg; 3], usize) {
    let mut segs = [K2TrapqSeg::default(); 3];
    let mut n = 0usize;
    if accel_t != 0.0 {
        let c1 = start_v;
        let c2 = 0.5 * accel;
        segs[n] = K2TrapqSeg {
            print_time,
            move_t: accel_t,
            c1,
            c2,
            c3: 0.0,
            start_x: sx,
            start_y: sy,
            start_z: sz,
            axes_r_x: rx,
            axes_r_y: ry,
            axes_r_z: rz,
        };
        n += 1;
        print_time += accel_t;
        let d = (c1 + c2 * accel_t) * accel_t;
        sx += rx * d;
        sy += ry * d;
        sz += rz * d;
    }
    if cruise_t != 0.0 {
        segs[n] = K2TrapqSeg {
            print_time,
            move_t: cruise_t,
            c1: cruise_v,
            c2: 0.0,
            c3: 0.0,
            start_x: sx,
            start_y: sy,
            start_z: sz,
            axes_r_x: rx,
            axes_r_y: ry,
            axes_r_z: rz,
        };
        n += 1;
        print_time += cruise_t;
        let d = (cruise_v + 0.0 * cruise_t) * cruise_t;
        sx += rx * d;
        sy += ry * d;
        sz += rz * d;
    }
    if decel_t != 0.0 {
        segs[n] = K2TrapqSeg {
            print_time,
            move_t: decel_t,
            c1: cruise_v,
            c2: -0.5 * accel,
            c3: 0.0,
            start_x: sx,
            start_y: sy,
            start_z: sz,
            axes_r_x: rx,
            axes_r_y: ry,
            axes_r_z: rz,
        };
        n += 1;
    }
    (segs, n)
}

#[inline(always)]
fn recalc_junction_deviation(state: &mut K2FastSyncState) {
    let scv = state.th_square_corner_velocity;
    let scv2 = scv * scv;
    let sqrt2_minus_1 = m_sqrt(2.0) - 1.0;
    state.th_junction_deviation = (scv2 * sqrt2_minus_1) / state.th_max_accel;
    state.th_mcr_pseudo_accel = state.th_max_accel * (1.0 - state.th_min_cruise_ratio);
}

#[inline(always)]
fn eq_ignore_ascii_case(a: &[u8], b_upper: &[u8]) -> bool {
    if a.len() != b_upper.len() {
        return false;
    }
    for i in 0..a.len() {
        if to_ascii_upper(a[i]) != b_upper[i] {
            return false;
        }
    }
    true
}

pub struct K2FastEngine {
    cfg: K2FastEngineConfig,
    state: K2FastSyncState,
    /// Optional high-flow hobbed-gear slip ("flow droop") quadratic coefficient `\beta`
    /// (`(s/mm^3)^2`, default `0.0` = disabled / 0-ULP bit-exact).
    flow_droop_beta: f64,
    /// Cumulative physical motor E advance (`ext_actual - th_commanded_e`) from flow-droop boost.
    droop_e_accum: f64,
    /// Accumulated X-axis directional extrusion component `E_X` stored in `ext_trapq` `start_z`
    /// (`axes_r_z = w_x`) so `k2chelper` can synchronize X and Y extrusion components directly
    /// with asymmetric X/Y Input Shaper impulse trains while conserving `E_X + E_Y == E` to 0 ULP.
    ext_e_x_accum: f64,
    /// Optional Z-height-adaptive kinematics taper (`SET_Z_KINEMATICS_TAPER`) scaling XY
    /// acceleration, S-curve jerk, and square-corner velocity smoothly over `[z_start, z_end]`.
    z_taper_enabled: bool,
    z_taper_start_mm: f64,
    z_taper_end_mm: f64,
    z_taper_min_accel_scale: f64,
    z_taper_min_jerk_scale: f64,
    z_taper_min_scv_scale: f64,
    /// Optional CoreXY Diamond + `24 V` FOC 2-phase voltage-ellipse kinematics envelope
    /// (`SET_FOC_KINEMATICS_ENVELOPE`).
    foc_envelope_enabled: bool,
    foc_vbus_v: f64,
    foc_eff_mass_kg: f64,
    foc_orth_boost_max: f64,
    foc_headroom_ratio: f64,
    foc_tapered_moves: u64,
    /// Telemetry counters for dynamic volumetric flow ceiling (`SET_MAX_FLOW`).
    flow_capped_moves: u64,
    peak_requested_flow_mm3_s: f64,
    mesh_grid: Vec<f64>,
    mesh_x_cnt: usize,
    mesh_y_cnt: usize,
    objects: Vec<ExcludeObjectEntry>,

    // Power-of-two ring buffer of queued moves
    ring: Vec<EngineMove>,
    ring_head: usize,
    ring_len: usize,

    // Pre-allocated scratch buffers so steady-state execution allocates 0 bytes
    arc_scratch: Vec<f64>,
    seg_scratch: Vec<Option<EngineMove>>,
    super_scratch: Vec<SuperMoveSpan>,
    overflow_cbs: Vec<(u32, f64)>,
}

/// Apply instantaneous segment-level high-flow slip compensation
/// `s(\bar{Q}) = 1 + clamp(\beta * \bar{Q}^2, -0.10, +0.25)` AND populate directional
/// XY-shaper-synchronized extrusion coordinates (`start_z = E_X`, `axes_r_z = w_x`) onto
/// `ext_trapq` segments while keeping G-code `gm_last_pos` / `G92` / `M82` drift-free.
#[inline(always)]
fn finalize_esegs_xy_split_and_droop(
    rx: f64,
    ry: f64,
    beta: f64,
    fil_area: f64,
    droop_e_accum: &mut f64,
    ext_e_x_accum: &mut f64,
    esegs: &mut [K2TrapqSeg],
    count: usize,
) {
    let rxy2 = rx * rx + ry * ry;
    let wx = if rxy2 > 1.0e-12 { (rx * rx) / rxy2 } else { 0.5 };
    let has_droop = beta != 0.0 || *droop_e_accum != 0.0;

    for seg in esegs.iter_mut().take(count) {
        let dt = seg.move_t;
        if has_droop {
            seg.start_x += *droop_e_accum;
            if beta != 0.0 && seg.axes_r_y > 0.0 && dt > 1.0e-12 && fil_area > 0.0 {
                let v_e_mean = seg.c1 + (seg.c2 + seg.c3 * dt) * dt;
                if v_e_mean > 0.0 {
                    let q_mean = v_e_mean * fil_area;
                    let extra_frac = m_min(m_max(beta * q_mean * q_mean, -0.10), 0.25);
                    if extra_frac != 0.0 {
                        let scale = 1.0 + extra_frac;
                        seg.c1 *= scale;
                        seg.c2 *= scale;
                        seg.c3 *= scale;
                        *droop_e_accum += extra_frac * (v_e_mean * dt);
                    }
                }
            }
        }
        let de = (seg.c1 + (seg.c2 + seg.c3 * dt) * dt) * dt;
        seg.start_z = *ext_e_x_accum;
        seg.axes_r_z = wx;
        *ext_e_x_accum += wx * de;
    }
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
        state.eo_current_object_idx = -1;
        Self {
            cfg: K2FastEngineConfig::default(),
            state,
            flow_droop_beta: 0.0,
            droop_e_accum: 0.0,
            ext_e_x_accum: 0.0,
            z_taper_enabled: false,
            z_taper_start_mm: 50.0,
            z_taper_end_mm: 350.0,
            z_taper_min_accel_scale: 1.0,
            z_taper_min_jerk_scale: 1.0,
            z_taper_min_scv_scale: 1.0,
            foc_envelope_enabled: false,
            foc_vbus_v: 24.5,
            foc_eff_mass_kg: 0.65,
            foc_orth_boost_max: 1.0,
            foc_headroom_ratio: 0.76,
            foc_tapered_moves: 0,
            flow_capped_moves: 0,
            peak_requested_flow_mm3_s: 0.0,
            mesh_grid: Vec::new(),
            mesh_x_cnt: 0,
            mesh_y_cnt: 0,
            objects: Vec::new(),
            ring,
            ring_head: 0,
            ring_len: 0,
            arc_scratch: Vec::with_capacity(1024 * 4),
            seg_scratch: Vec::with_capacity(1024),
            super_scratch: Vec::with_capacity(K2FAST_SCURVE_LOOKAHEAD_MAX_MOVES),
            overflow_cbs: Vec::new(),
        }
    }

    #[inline(always)]
    fn active_limits(&self) -> (f64, f64, f64, f64, f64) {
        if self.state.th_max_velocity > 0.0 && self.state.th_max_accel > 0.0 {
            (
                self.state.th_max_velocity,
                self.state.th_max_accel,
                self.state.th_max_jerk,
                self.state.th_junction_deviation,
                self.state.th_mcr_pseudo_accel,
            )
        } else {
            (
                self.cfg.max_velocity,
                self.cfg.max_accel,
                self.cfg.max_jerk,
                self.cfg.junction_deviation,
                self.cfg.mcr_pseudo_accel,
            )
        }
    }

    #[inline(always)]
    fn find_object_idx(&self, raw_name: &[u8]) -> Option<usize> {
        for (idx, entry) in self.objects.iter().enumerate() {
            if eq_ignore_ascii_case(raw_name, &entry.name_upper) {
                return Some(idx);
            }
        }
        None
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
        let (max_vel, mut max_acc, mut max_jerk, mut junc_dev, mut mcr_acc) = self.active_limits();
        let mut end_pos = *newpos;
        let mut accel = max_acc;
        let mut velocity = m_min(speed, max_vel);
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
            if self.z_taper_enabled && (axes_d[0] != 0.0 || axes_d[1] != 0.0) {
                let z = m_max(start_pos[2], end_pos[2]);
                if z > self.z_taper_start_mm && self.z_taper_end_mm > self.z_taper_start_mm {
                    let t = m_min(
                        1.0,
                        (z - self.z_taper_start_mm)
                            / (self.z_taper_end_mm - self.z_taper_start_mm),
                    );
                    // C^1 cubic Hermite smoothstep (`du/dz = 0` at both z_start and z_end)
                    let u = t * t * (3.0 - 2.0 * t);
                    let s_a = 1.0 - u * (1.0 - self.z_taper_min_accel_scale);
                    let s_j = 1.0 - u * (1.0 - self.z_taper_min_jerk_scale);
                    let s_scv = 1.0 - u * (1.0 - self.z_taper_min_scv_scale);
                    max_acc *= s_a;
                    mcr_acc *= s_a;
                    max_jerk *= s_j;
                    junc_dev *= (s_scv * s_scv) / m_max(s_a, 1.0e-6);
                    accel = max_acc;
                }
            }
        }

        let axes_r = [
            axes_d[0] * inv_move_d,
            axes_d[1] * inv_move_d,
            axes_d[2] * inv_move_d,
            axes_d[3] * inv_move_d,
        ];
        let mut foc_tapered = false;
        if is_kinematic && self.foc_envelope_enabled && (axes_d[0] != 0.0 || axes_d[1] != 0.0) {
            let (v_cap, a_cap) = k2foc_core::foc::corexy_voltage_ellipse_limits(
                &k2foc_core::board::BoardSpec::NEMA17_AXIS_023,
                axes_r[0] as f32,
                axes_r[1] as f32,
                velocity as f32,
                max_acc as f32,
                self.foc_vbus_v as f32,
                self.foc_eff_mass_kg as f32,
                self.foc_orth_boost_max as f32,
                self.foc_headroom_ratio as f32,
            );
            let v_cap64 = v_cap as f64;
            let a_cap64 = a_cap as f64;
            if v_cap64 + 1.0e-3 < velocity || a_cap64 + 1.0 < accel {
                foc_tapered = true;
            }
            if v_cap64 < velocity {
                velocity = m_max(v_cap64, 5.0);
            }
            let accel_scale = a_cap64 / m_max(max_acc, 1.0);
            accel = m_min(accel * m_max(accel_scale, 1.0), a_cap64);
            max_acc = m_max(max_acc, accel);
            mcr_acc *= accel_scale;
            max_jerk *= accel_scale;
        }
        let min_move_t = move_d / velocity;

        let mcr_accel = m_min(accel, mcr_acc);
        let jerk = calc_move_jerk(false, accel, max_acc, max_jerk);

        let mut mv = EngineMove {
            start_pos: *start_pos,
            end_pos,
            axes_d,
            axes_r,
            move_d,
            min_move_t,
            accel,
            mcr_accel,
            jerk,
            base_max_accel: max_acc,
            base_max_jerk: max_jerk,
            junction_deviation: junc_dev,
            corner_v2: 0.0,
            max_start_v2: 0.0,
            max_cruise_v2: velocity * velocity,
            delta_v2: 2.0 * move_d * accel,
            next_junction_v2: 999999999.9,
            max_mcr_start_v2: 0.0,
            mcr_delta_v2: 2.0 * move_d * mcr_accel,
            s_start_v: 0.0,
            s_cruise_v: 0.0,
            s_end_v: 0.0,
            s_accel_t: 0.0,
            s_cruise_t: 0.0,
            s_decel_t: 0.0,
            req_flow_mm3_s: 0.0,
            cb_slot: 0,
            is_kinematic,
            flow_capped: false,
            foc_tapered,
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
                let req_v = m_sqrt(mv.max_cruise_v2);
                mv.req_flow_mm3_s = req_v * axis_r * self.cfg.filament_area;
                if self.cfg.max_flow > 0.0 {
                    let cap_v = self.cfg.max_flow / (axis_r * self.cfg.filament_area);
                    if cap_v * cap_v + 1.0e-9 < mv.max_cruise_v2 {
                        mv.flow_capped = true;
                    }
                    mv.limit_speed(cap_v, mv.accel);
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
        if mv.req_flow_mm3_s > self.peak_requested_flow_mm3_s {
            self.peak_requested_flow_mm3_s = mv.req_flow_mm3_s;
        }
        if mv.flow_capped {
            self.flow_capped_moves += 1;
        }
        if mv.foc_tapered {
            self.foc_tapered_moves += 1;
        }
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
            || (mv.jerk > 0.0 && self.ring_len >= K2FAST_SCURVE_LOOKAHEAD_MAX_MOVES)
    }

    /// Solve lookahead (`lazy` or full) and emit flushed moves directly to `c_helper.so`'s
    /// `trapq_append_segs` / `trapq_append` on `xyz_trapq` and `ext_trapq`.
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

        let mask = self.ring_mask();
        let head = self.ring_head;
        if self.cfg.trapq_append_segs_fn != 0 {
            let mut any_scurve = false;
            for i in 0..n {
                if self.ring[(head + i) & mask].jerk > 0.0 {
                    any_scurve = true;
                    break;
                }
            }
            if any_scurve {
                return self.flush_to_trapq_scurve(lazy, prime_min_print_time, res);
            }
        }

        let mut update_flush_count = lazy;
        let mut flush_count = n;
        let mut next_start_v2 = 0.0f64;
        let mut next_mcr_start_v2 = 0.0f64;
        let mut peak_cruise_v2 = 0.0f64;
        let mut pending_cv2_assign = 0usize;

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
        // `ToolHead._process_lookahead` right before emitting to trapq. Once active
        // (`special_queuing_state_active == 0 && print_time > 0.0`), `print_time`
        // MUST remain contiguous with the last emitted `TrapQ` segment rather than
        // advancing to `prime_min_print_time` (`last_step_gen_time + 2 * kin_flush_delay`).
        if self.state.special_queuing_state_active != 0 {
            self.state.special_queuing_state_active = 0;
            self.state.did_prime_transition = 1;
            if prime_min_print_time > self.state.print_time {
                self.state.print_time = prime_min_print_time;
                self.state.did_sync_print_time = 1;
            }
        } else if self.state.print_time == 0.0 && prime_min_print_time > 0.0 {
            self.state.print_time = prime_min_print_time;
            self.state.did_sync_print_time = 1;
        }

        let trapq_segs_fn: Option<TrapqAppendSegsFn> = if self.cfg.trapq_append_segs_fn != 0 {
            Some(unsafe {
                mem::transmute::<usize, TrapqAppendSegsFn>(self.cfg.trapq_append_segs_fn as usize)
            })
        } else {
            None
        };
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

        // Forward pass: solve profiles and emit directly into `k2chelper` via bulk `trapq_append_segs`
        // (with automatic fallback to legacy `trapq_append` when testing against reference C).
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

            if let Some(append_segs) = trapq_segs_fn {
                if m.is_kinematic && !xyz_tq.is_null() {
                    let (segs, n) = build_trapezoid_segs(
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
                    if n != 0 {
                        unsafe {
                            append_segs(xyz_tq, segs.as_ptr(), n as i32);
                        }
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
                        let (mut esegs, en) = build_trapezoid_segs(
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
                        if en != 0 {
                            finalize_esegs_xy_split_and_droop(
                                m.axes_r[0],
                                m.axes_r[1],
                                self.flow_droop_beta,
                                self.cfg.filament_area,
                                &mut self.droop_e_accum,
                                &mut self.ext_e_x_accum,
                                &mut esegs,
                                en,
                            );
                            unsafe {
                                append_segs(ext_tq, esegs.as_ptr(), en as i32);
                            }
                        }
                    } else if self.flow_droop_beta != 0.0 || self.droop_e_accum != 0.0 {
                        let (mut esegs, en) = build_trapezoid_segs(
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
                        if en != 0 {
                            finalize_esegs_xy_split_and_droop(
                                m.axes_r[0],
                                m.axes_r[1],
                                self.flow_droop_beta,
                                self.cfg.filament_area,
                                &mut self.droop_e_accum,
                                &mut self.ext_e_x_accum,
                                &mut esegs,
                                en,
                            );
                        }
                    } else {
                        let rxy2 = m.axes_r[0] * m.axes_r[0] + m.axes_r[1] * m.axes_r[1];
                        let wx = if rxy2 > 1.0e-12 {
                            (m.axes_r[0] * m.axes_r[0]) / rxy2
                        } else {
                            0.5
                        };
                        self.ext_e_x_accum += wx * (m.end_pos[3] - m.start_pos[3]);
                    }
                    self.state.ext_last_pos = if self.droop_e_accum == 0.0 {
                        m.end_pos[3]
                    } else {
                        m.end_pos[3] + self.droop_e_accum
                    };
                }
            } else if let Some(append) = trapq_fn {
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

    /// 7-segment constant-jerk S-curve lookahead & super-move cubic slicer.
    /// Coalesces collinear / sub-5-degree sub-segments (`bed_mesh` Z-splits and
    /// smooth `G2`/`G3` arc chords) into continuous tangential S-curve profiles,
    /// while bringing acceleration smoothly to `0` at every real corner and junction.
    fn flush_to_trapq_scurve(
        &mut self,
        lazy: bool,
        prime_min_print_time: f64,
        res: &mut K2FastBlockResult,
    ) -> usize {
        self.state.junction_flush = K2FAST_SCURVE_LOOKAHEAD_FLUSH_TIME;
        let n = self.ring_len;
        let mask = self.ring_mask();
        let head = self.ring_head;
        let pa_extrude_only = self.cfg.enable_pa_extrude_only != 0;

        // 1. Group contiguous compatible sub-moves into smooth super-moves (zero heap allocs)
        self.super_scratch.clear();
        {
            let m0 = &self.ring[head & mask];
            self.super_scratch.push(SuperMoveSpan {
                start_off: 0,
                end_off: 0,
                total_d: m0.move_d,
                accel: m0.accel,
                mcr_accel: m0.mcr_accel,
                jerk: m0.jerk,
                max_cruise_v2: m0.max_cruise_v2,
                max_start_v2: m0.max_start_v2,
                max_mcr_start_v2: m0.max_mcr_start_v2,
                ..SuperMoveSpan::default()
            });
        }
        let active_stream = self.state.special_queuing_state_active == 0;
        for i in 1..n {
            let prev = self.ring[(head + i - 1) & mask];
            let curr = self.ring[(head + i) & mask];
            let is_committed_head = active_stream && self.super_scratch.len() == 1;
            let coalesced = {
                let last = self.super_scratch.last_mut().unwrap();
                let span_len = i - last.start_off;
                if span_len < 512
                    && try_coalesce_scurve_into_span(
                        last,
                        &prev,
                        &curr,
                        pa_extrude_only,
                        is_committed_head,
                    )
                {
                    last.end_off = i;
                    last.total_d += curr.move_d;
                    true
                } else {
                    false
                }
            };
            if !coalesced {
                let prev_sp = *self.super_scratch.last().unwrap();
                let fwd_reach = scurve_lookahead_v2(
                    prev_sp.max_start_v2,
                    prev_sp.total_d,
                    prev_sp.accel,
                    prev_sp.jerk,
                );
                let max_start_v2 = m_min(curr.corner_v2, fwd_reach);
                let fwd_mcr = scurve_lookahead_v2(
                    prev_sp.max_mcr_start_v2,
                    prev_sp.total_d,
                    prev_sp.mcr_accel,
                    prev_sp.jerk,
                );
                let max_mcr_start_v2 = m_min(max_start_v2, fwd_mcr);
                self.super_scratch.push(SuperMoveSpan {
                    start_off: i,
                    end_off: i,
                    total_d: curr.move_d,
                    accel: curr.accel,
                    mcr_accel: curr.mcr_accel,
                    jerk: curr.jerk,
                    max_cruise_v2: curr.max_cruise_v2,
                    max_start_v2,
                    max_mcr_start_v2,
                    ..SuperMoveSpan::default()
                });
            }
        }

        // 2. Backward pass across super-moves using exact S-curve reachability
        let g_len = self.super_scratch.len();
        let mut update_flush_count = lazy;
        let mut flush_super_count = g_len;
        let mut next_start_v2 = 0.0f64;
        let mut next_mcr_start_v2 = 0.0f64;
        let mut peak_cruise_v2 = 0.0f64;
        let mut pending_cv2_assign = 0usize;

        for g in (0..g_len).rev() {
            let sp = &mut self.super_scratch[g];
            let reachable_start_v2 =
                scurve_lookahead_v2(next_start_v2, sp.total_d, sp.accel, sp.jerk);
            let start_v2 = m_min(sp.max_start_v2, reachable_start_v2);
            let mut cruise_v2 = 0.0f64;
            let mut has_cruise = false;
            pending_cv2_assign += 1;

            let reach_mcr_start_v2 =
                scurve_lookahead_v2(next_mcr_start_v2, sp.total_d, sp.mcr_accel, sp.jerk);
            let mcr_start_v2 = m_min(sp.max_mcr_start_v2, reach_mcr_start_v2);
            if mcr_start_v2 < reach_mcr_start_v2 {
                let fwd_mcr_end =
                    scurve_lookahead_v2(mcr_start_v2, sp.total_d, sp.mcr_accel, sp.jerk);
                if (fwd_mcr_end > next_mcr_start_v2) || pending_cv2_assign > 1 {
                    if update_flush_count && peak_cruise_v2 != 0.0 {
                        flush_super_count = g + pending_cv2_assign;
                        update_flush_count = false;
                    }
                    peak_cruise_v2 = m_max(
                        m_max(mcr_start_v2, next_mcr_start_v2),
                        (mcr_start_v2 + reach_mcr_start_v2) * 0.5,
                    );
                }
                let tri_ceil_v2 = m_max(
                    m_max(start_v2, next_start_v2),
                    (start_v2 + reachable_start_v2) * 0.5,
                );
                cruise_v2 = m_min(m_min(tri_ceil_v2, sp.max_cruise_v2), peak_cruise_v2);
                has_cruise = true;
                pending_cv2_assign = 0;
            }

            sp.s_start_v2 = start_v2;
            sp.s_cruise_v2 = cruise_v2;
            sp.s_end_v2 = next_start_v2;
            sp.has_cruise = has_cruise;

            next_start_v2 = start_v2;
            next_mcr_start_v2 = mcr_start_v2;
        }

        if update_flush_count || flush_super_count == 0 {
            return 0;
        }

        // Handle "NeedPrime" / "Priming" -> active transition (`ToolHead._process_lookahead`).
        // Never shift `print_time` or clobber `s_start_v2` during active continuous streaming
        // (`special_queuing_state_active == 0 && print_time > 0.0`), where `prime_min_print_time`
        // (`last_step_gen_time + 2 * kin_flush_delay`) routinely exceeds `print_time` by
        // `1 * kin_flush_delay` right after `advance_active_streaming_steps()`.
        if self.state.special_queuing_state_active != 0 {
            self.state.special_queuing_state_active = 0;
            self.state.did_prime_transition = 1;
            if prime_min_print_time > self.state.print_time {
                self.state.print_time = prime_min_print_time;
                self.state.did_sync_print_time = 1;
            }
        } else if self.state.print_time == 0.0 && prime_min_print_time > 0.0 {
            self.state.print_time = prime_min_print_time;
            self.state.did_sync_print_time = 1;
        }

        let append_segs = unsafe {
            mem::transmute::<usize, TrapqAppendSegsFn>(self.cfg.trapq_append_segs_fn as usize)
        };
        let xyz_tq = (self.cfg.xyz_trapq as usize) as *mut c_void;
        let ext_tq = (self.cfg.ext_trapq as usize) as *mut c_void;
        let has_ext = self.cfg.has_extruder != 0;

        // 3. Forward pass: build master 7-segment S-curve per super-move and slice onto sub-moves.
        // Initialize `prev_cruise_v2 = INFINITY` so if `g == 0` is a pure-deceleration super-move
        // (`!sp.has_cruise`, e.g. after `limit_next_junction_speed` or a prior lazy flush), its
        // ceiling propagates from its committed `start_v2` rather than collapsing to `0.0`.
        let mut prev_cruise_v2 = f64::INFINITY;
        let mut last_emitted_end_v2 = 0.0f64;
        let mut next_move_time = self.state.print_time;
        let mut flush_move_count = 0usize;

        for g in 0..flush_super_count {
            let sp = self.super_scratch[g];
            let start_v2 = sp.s_start_v2;
            let mut cruise_v2 = sp.s_cruise_v2;
            let end_next_v2 = sp.s_end_v2;
            if !sp.has_cruise {
                cruise_v2 = m_min(prev_cruise_v2, start_v2);
            }
            let eff_start_v2 = m_min(start_v2, cruise_v2);
            let eff_end_v2 = m_min(end_next_v2, cruise_v2);
            prev_cruise_v2 = cruise_v2;
            last_emitted_end_v2 = eff_end_v2;

            let v0 = m_sqrt(m_max(0.0, eff_start_v2));
            let v_ceil = m_sqrt(m_max(0.0, cruise_v2));
            let v1 = m_sqrt(m_max(0.0, eff_end_v2));

            let (master, m_cnt) =
                build_master_scurve(sp.total_d, v0, v_ceil, v1, sp.accel, sp.jerk);
            let mut cursor = MasterSliceCursor::default();
            let mut cum_s = 0.0f64;

            for off in sp.start_off..=sp.end_off {
                let m = &mut self.ring[(head + off) & mask];
                cum_s += m.move_d;
                let s_target = if off == sp.end_off { sp.total_d } else { cum_s };
                let emit_e = has_ext && m.axes_d[3] != 0.0;
                let axis_r_e = m.axes_r[3];
                let can_pa = if emit_e
                    && axis_r_e > 0.0
                    && (m.axes_d[0] != 0.0 || m.axes_d[1] != 0.0 || pa_extrude_only)
                {
                    1.0
                } else {
                    0.0
                };

                if m_cnt > 0 {
                    let (xyz_segs, mut e_segs, seg_cnt, end_pt) = slice_master_for_submove(
                        &master,
                        m_cnt,
                        &mut cursor,
                        s_target,
                        off == sp.end_off,
                        next_move_time,
                        m.start_pos[0],
                        m.start_pos[1],
                        m.start_pos[2],
                        m.start_pos[3],
                        m.axes_r[0],
                        m.axes_r[1],
                        m.axes_r[2],
                        axis_r_e,
                        can_pa,
                        emit_e,
                    );
                    if seg_cnt > 0 {
                        if m.is_kinematic && !xyz_tq.is_null() {
                            unsafe {
                                append_segs(xyz_tq, xyz_segs.as_ptr(), seg_cnt as i32);
                            }
                        }
                        if emit_e {
                            finalize_esegs_xy_split_and_droop(
                                m.axes_r[0],
                                m.axes_r[1],
                                self.flow_droop_beta,
                                self.cfg.filament_area,
                                &mut self.droop_e_accum,
                                &mut self.ext_e_x_accum,
                                &mut e_segs,
                                seg_cnt,
                            );
                            if !ext_tq.is_null() {
                                unsafe {
                                    append_segs(ext_tq, e_segs.as_ptr(), seg_cnt as i32);
                                }
                            }
                        }
                    }
                    next_move_time = end_pt;
                }
                if emit_e {
                    self.state.ext_last_pos = if self.droop_e_accum == 0.0 {
                        m.end_pos[3]
                    } else {
                        m.end_pos[3] + self.droop_e_accum
                    };
                }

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
                flush_move_count += 1;
            }
        }

        self.ring_head = (head + flush_move_count) & mask;
        self.ring_len -= flush_move_count;
        if self.ring_len > 0 {
            let next_m = &mut self.ring[self.ring_head & mask];
            next_m.max_start_v2 = m_min(next_m.max_start_v2, last_emitted_end_v2);
            next_m.corner_v2 = next_m.max_start_v2;
            next_m.max_mcr_start_v2 = m_min(next_m.max_mcr_start_v2, next_m.max_start_v2);
        }
        if next_move_time > self.state.print_time {
            self.state.print_time = next_move_time;
        }
        res.lookahead_flushes += 1;
        res.trapq_moves_emitted += flush_move_count as u32;
        res.did_emit_trapq = 1;
        flush_move_count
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
    /// `(prev_bm_pos -> next_tx_pos)` at `speed` into `self.seg_scratch`, validating
    /// every segment before mutating any state. Returns `(n_split_pts, did_fade_complete)`.
    fn stage_transform_move(
        &mut self,
        prev_bm_pos: &[f64; 4],
        prev_th_pos: &mut [f64; 4],
        next_pos: &[f64; 4],
        speed: f64,
    ) -> Result<(u32, Option<f64>), ()> {
        let z_is_homed = self.cfg.limits_min[2] <= self.cfg.limits_max[2];
        if self.cfg.bed_mesh_active == 0 || !z_is_homed {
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
            let z = mesh_calc_z_slice(
                tbl, mx_cnt, my_cnt, mx_min, mx_dist, my_min, my_dist, ox, oy, x, y,
            );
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

    /// Try to parse and execute lightweight traditional modal G-codes (`G90`, `G91`, `M82`,
    /// `M83`, `G21`, `G17`, `G18`, `G19`, `G92`, `M204`) and extended non-quoted commands
    /// (`SET_VELOCITY_LIMIT`, `EXCLUDE_OBJECT_START`, `EXCLUDE_OBJECT_END`) inline without
    /// breaking 32 KiB block streaming.
    fn try_exec_inline_command(
        &mut self,
        raw_clean: &[u8],
        had_star: bool,
        res: &mut K2FastBlockResult,
    ) -> bool {
        let modal_mask = self.cfg.modal_fast_mask;
        if modal_mask == 0 {
            return false;
        }
        let len = raw_clean.len();
        if len < 2 {
            return false;
        }

        // 1. Check extended G-code commands (`SET_VELOCITY_LIMIT`, `EXCLUDE_OBJECT_START/END`).
        // Extended commands do not strip `*` checksums and support `#`/quotes via Python shlex,
        // so reject if any `*`, `#`, `'`, `"`, or `\` is present.
        let first_up = to_ascii_upper(raw_clean[0]);
        if !had_star && (first_up == b'S' || first_up == b'E') {
            if raw_clean
                .iter()
                .any(|&b| b == b'#' || b == b'"' || b == b'\'' || b == b'\\')
            {
                return false;
            }
            let mut ws_pos = 0usize;
            while ws_pos < len && !is_ascii_ws(raw_clean[ws_pos]) {
                ws_pos += 1;
            }
            let cmd_tok = &raw_clean[..ws_pos];
            let mut cursor = ws_pos;
            while cursor < len && is_ascii_ws(raw_clean[cursor]) {
                cursor += 1;
            }

            if (modal_mask & K2FAST_MODAL_SET_VELOCITY_LIMIT) != 0
                && eq_ignore_ascii_case(cmd_tok, b"SET_VELOCITY_LIMIT")
            {
                if cursor >= len || !(self.state.th_max_velocity > 0.0 && self.state.th_max_accel > 0.0) {
                    // Bare `SET_VELOCITY_LIMIT` prints current values via `respond_info` in Python
                    return false;
                }
                let mut new_vel: Option<f64> = None;
                let mut new_acc: Option<f64> = None;
                let mut new_scv: Option<f64> = None;
                let mut new_mcr: Option<f64> = None;
                let mut new_jerk: Option<f64> = None;
                let mut any_param = false;

                while cursor < len {
                    let tok_start = cursor;
                    while cursor < len && !is_ascii_ws(raw_clean[cursor]) {
                        cursor += 1;
                    }
                    let tok = &raw_clean[tok_start..cursor];
                    while cursor < len && is_ascii_ws(raw_clean[cursor]) {
                        cursor += 1;
                    }
                    let Some(eq_rel) = tok.iter().position(|&b| b == b'=') else {
                        return false;
                    };
                    let key = &tok[..eq_rel];
                    let val_bytes = &tok[eq_rel + 1..];
                    if val_bytes.is_empty() {
                        return false;
                    }
                    let Ok(val_str) = str::from_utf8(val_bytes) else {
                        return false;
                    };
                    let Ok(v) = val_str.parse::<f64>() else {
                        return false;
                    };
                    if !v.is_finite() {
                        return false;
                    }

                    if eq_ignore_ascii_case(key, b"VELOCITY") {
                        if !(v > 0.0) {
                            return false;
                        }
                        new_vel = Some(v);
                    } else if eq_ignore_ascii_case(key, b"ACCEL") {
                        if !(v > 0.0) {
                            return false;
                        }
                        new_acc = Some(v);
                    } else if eq_ignore_ascii_case(key, b"SQUARE_CORNER_VELOCITY") {
                        if !(v >= 0.0) {
                            return false;
                        }
                        new_scv = Some(v);
                    } else if eq_ignore_ascii_case(key, b"MINIMUM_CRUISE_RATIO") {
                        if !(v >= 0.0 && v < 1.0) {
                            return false;
                        }
                        new_mcr = Some(v);
                    } else if eq_ignore_ascii_case(key, b"JERK") {
                        if !(v >= 0.0) {
                            return false;
                        }
                        new_jerk = Some(v);
                    } else if eq_ignore_ascii_case(key, b"ACCEL_TO_DECEL") {
                        // Deprecated & ignored by mainline Klipper `cmd_SET_VELOCITY_LIMIT`.
                        // Validate positive float and continue without setting `any_param = true`
                        // so `SET_VELOCITY_LIMIT ACCEL=... ACCEL_TO_DECEL=...` streams inline.
                        if !(v > 0.0) {
                            return false;
                        }
                        continue;
                    } else {
                        return false;
                    }
                    any_param = true;
                }

                if !any_param {
                    return false;
                }
                if let Some(v) = new_vel {
                    self.state.th_max_velocity = v;
                }
                if let Some(a) = new_acc {
                    self.state.th_max_accel = a;
                }
                if let Some(s) = new_scv {
                    self.state.th_square_corner_velocity = s;
                }
                if let Some(m) = new_mcr {
                    self.state.th_min_cruise_ratio = m;
                }
                if let Some(j) = new_jerk {
                    self.state.th_max_jerk = j;
                    self.state.did_update_velocity_limits |= K2FAST_VEL_UPDATED_JERK;
                }
                recalc_junction_deviation(&mut self.state);
                self.state.did_update_velocity_limits |= K2FAST_VEL_UPDATED_SVL;
                res.velocity_limit_updates += 1;
                return true;
            }

            if (modal_mask & K2FAST_MODAL_EXCLUDE_OBJECT) != 0 {
                if eq_ignore_ascii_case(cmd_tok, b"EXCLUDE_OBJECT_START") {
                    if cursor >= len {
                        return false;
                    }
                    let tok_start = cursor;
                    while cursor < len && !is_ascii_ws(raw_clean[cursor]) {
                        cursor += 1;
                    }
                    let tok = &raw_clean[tok_start..cursor];
                    while cursor < len && is_ascii_ws(raw_clean[cursor]) {
                        cursor += 1;
                    }
                    // Must have exact single `NAME=<known_obj>` parameter
                    if cursor != len {
                        return false;
                    }
                    let Some(eq_rel) = tok.iter().position(|&b| b == b'=') else {
                        return false;
                    };
                    if !eq_ignore_ascii_case(&tok[..eq_rel], b"NAME") {
                        return false;
                    }
                    let raw_name = &tok[eq_rel + 1..];
                    if raw_name.is_empty() {
                        return false;
                    }
                    let Some(obj_idx) = self.find_object_idx(raw_name) else {
                        // Unknown object -> let Python add it to `self.objects`
                        return false;
                    };
                    self.state.eo_current_object_idx = obj_idx as i32;
                    let was_exc = self.objects[obj_idx].is_excluded
                        && self.state.eo_initial_extrusion_moves == 0;
                    self.state.eo_was_excluded_at_start = if was_exc { 1 } else { 0 };
                    self.state.eo_did_update_current |= 3;
                    res.eo_markers += 1;
                    return true;
                }

                if eq_ignore_ascii_case(cmd_tok, b"EXCLUDE_OBJECT_END") {
                    if self.state.eo_current_object_idx < 0 && self.cfg.eo_transform_active != 0 {
                        // Let Python emit `respond_info("EXCLUDE_OBJECT_END called, but no object...")`
                        return false;
                    }
                    if cursor < len {
                        let tok_start = cursor;
                        while cursor < len && !is_ascii_ws(raw_clean[cursor]) {
                            cursor += 1;
                        }
                        let tok = &raw_clean[tok_start..cursor];
                        while cursor < len && is_ascii_ws(raw_clean[cursor]) {
                            cursor += 1;
                        }
                        if cursor != len {
                            return false;
                        }
                        let Some(eq_rel) = tok.iter().position(|&b| b == b'=') else {
                            return false;
                        };
                        if !eq_ignore_ascii_case(&tok[..eq_rel], b"NAME") {
                            return false;
                        }
                        let raw_name = &tok[eq_rel + 1..];
                        if raw_name.is_empty() {
                            return false;
                        }
                        let cur_idx = self.state.eo_current_object_idx;
                        if cur_idx < 0
                            || (cur_idx as usize) >= self.objects.len()
                            || !eq_ignore_ascii_case(
                                raw_name,
                                &self.objects[cur_idx as usize].name_upper,
                            )
                        {
                            // Mismatched NAME -> let Python emit warning `respond_info`
                            return false;
                        }
                    }
                    self.state.eo_current_object_idx = -1;
                    self.state.eo_did_update_current |= 1;
                    res.eo_markers += 1;
                    return true;
                }
            }
        }

        // 2. Traditional `G` / `M` modal commands (with optional `N<digits>` prefix)
        let mut pos = 0usize;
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

        let arc_enabled = self.cfg.arc_enabled != 0;
        match (c0, code) {
            (b'G', 90) if pos == len && (modal_mask & K2FAST_MODAL_G90) != 0 => {
                self.state.gm_absolute_coord = 1;
                true
            }
            (b'G', 91) if pos == len && (modal_mask & K2FAST_MODAL_G91) != 0 => {
                self.state.gm_absolute_coord = 0;
                true
            }
            (b'M', 82) if pos == len && (modal_mask & K2FAST_MODAL_M82) != 0 => {
                self.state.gm_absolute_extrude = 1;
                true
            }
            (b'M', 83) if pos == len && (modal_mask & K2FAST_MODAL_M83) != 0 => {
                self.state.gm_absolute_extrude = 0;
                true
            }
            (b'G', 21) if pos == len && (modal_mask & K2FAST_MODAL_G21) != 0 => true,
            (b'G', 17) if pos == len && arc_enabled && (modal_mask & K2FAST_MODAL_G17_19) != 0 => {
                self.state.arc_plane = K2FAST_ARC_PLANE_XY;
                true
            }
            (b'G', 18) if pos == len && arc_enabled && (modal_mask & K2FAST_MODAL_G17_19) != 0 => {
                self.state.arc_plane = K2FAST_ARC_PLANE_XZ;
                true
            }
            (b'G', 19) if pos == len && arc_enabled && (modal_mask & K2FAST_MODAL_G17_19) != 0 => {
                self.state.arc_plane = K2FAST_ARC_PLANE_YZ;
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
                    self.state.gm_base_pos = self.state.gm_last_pos;
                } else {
                    for i in 0..4 {
                        if seen[i] {
                            let mut ofs = vals[i];
                            if i == 3 {
                                ofs *= self.state.gm_extrude_factor;
                            }
                            self.state.gm_base_pos[i] = self.state.gm_last_pos[i] - ofs;
                        }
                    }
                }
                true
            }
            (b'M', 204)
                if (modal_mask & K2FAST_MODAL_M204) != 0
                    && self.state.th_max_velocity > 0.0
                    && self.state.th_max_accel > 0.0 =>
            {
                let mut s_val: Option<f64> = None;
                let mut p_val: Option<f64> = None;
                let mut t_val: Option<f64> = None;
                while pos < len {
                    while pos < len && is_ascii_ws(raw_clean[pos]) {
                        pos += 1;
                    }
                    if pos >= len {
                        break;
                    }
                    let letter = to_ascii_upper(raw_clean[pos]);
                    if letter != b'S' && letter != b'P' && letter != b'T' {
                        return false;
                    }
                    pos += 1;
                    while pos < len && is_ascii_ws(raw_clean[pos]) {
                        pos += 1;
                    }
                    let Some(v) = parse_gcode_decimal(raw_clean, &mut pos) else {
                        return false;
                    };
                    match letter {
                        b'S' => s_val = Some(v),
                        b'P' => p_val = Some(v),
                        b'T' => t_val = Some(v),
                        _ => unreachable!(),
                    }
                }
                let mut accel = if let Some(s) = s_val {
                    if !(s > 0.0) {
                        return false;
                    }
                    s
                } else if let (Some(p), Some(t)) = (p_val, t_val) {
                    if !(p > 0.0 && t > 0.0) {
                        return false;
                    }
                    m_min(p, t)
                } else {
                    return false;
                };
                if self.cfg.silent_accel_cap > 0.0 {
                    accel = m_min(accel, self.cfg.silent_accel_cap);
                }
                self.state.th_max_accel = accel;
                recalc_junction_deviation(&mut self.state);
                self.state.did_update_velocity_limits |= K2FAST_VEL_UPDATED_M204;
                res.velocity_limit_updates += 1;
                true
            }
            _ => false,
        }
    }
}

/// Strip `;` comment, ASCII whitespace, and optional `*<digits>` checksum from a single line.
/// Returns `Ok(Some((clean_slice, had_star)))` for non-empty ASCII code, `Ok(None)` for
/// blank/comment-only, or `Err(())` if non-ASCII bytes or malformed checksum precede `;`.
#[inline(always)]
fn clean_gcode_line(line: &[u8]) -> Result<Option<(&[u8], bool)>, ()> {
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
    let mut had_star = false;
    if let Some(star_rel) = bytes.iter().rposition(|&b| b == b'*') {
        let tail = &bytes[star_rel + 1..];
        if tail.is_empty() || !tail.iter().all(|&b| b.is_ascii_digit()) {
            return Err(());
        }
        had_star = true;
        clean_len = star_rel;
        while clean_len > 0 && is_ascii_ws(bytes[clean_len - 1]) {
            clean_len -= 1;
        }
        if clean_len == 0 {
            return Ok(None);
        }
    }
    Ok(Some((&bytes[..clean_len], had_star)))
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

/// Upload the `ExcludeObject` table of known object names and excluded flags.
#[no_mangle]
pub extern "C" fn k2fast_engine_set_objects(
    engine: *mut K2FastEngine,
    names_blob: *const u8,
    names_blob_len: usize,
    name_offsets: *const u32,
    name_lens: *const u32,
    excluded_flags: *const u8,
    n_objects: usize,
) -> i32 {
    if engine.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.objects.clear();
    if n_objects == 0 {
        return 0;
    }
    if (names_blob_len > 0 && names_blob.is_null())
        || name_offsets.is_null()
        || name_lens.is_null()
        || excluded_flags.is_null()
    {
        return -1;
    }
    let blob = if names_blob_len > 0 {
        unsafe { slice::from_raw_parts(names_blob, names_blob_len) }
    } else {
        &[][..]
    };
    let offs = unsafe { slice::from_raw_parts(name_offsets, n_objects) };
    let lens = unsafe { slice::from_raw_parts(name_lens, n_objects) };
    let excs = unsafe { slice::from_raw_parts(excluded_flags, n_objects) };

    eng.objects.reserve(n_objects);
    for i in 0..n_objects {
        let off = offs[i] as usize;
        let ln = lens[i] as usize;
        let Some(end) = off.checked_add(ln) else {
            eng.objects.clear();
            return -1;
        };
        if end > blob.len() {
            eng.objects.clear();
            return -1;
        }
        let mut up = Vec::with_capacity(ln);
        for &b in &blob[off..end] {
            up.push(to_ascii_upper(b));
        }
        eng.objects.push(ExcludeObjectEntry {
            name_upper: up,
            is_excluded: excs[i] != 0,
        });
    }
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
    let mut st = unsafe { *state };
    if st.th_max_velocity <= 0.0 && eng.cfg.max_velocity > 0.0 {
        st.th_max_velocity = eng.cfg.max_velocity;
        st.th_max_accel = eng.cfg.max_accel;
        st.th_max_jerk = eng.cfg.max_jerk;
        st.th_junction_deviation = eng.cfg.junction_deviation;
        st.th_mcr_pseudo_accel = eng.cfg.mcr_pseudo_accel;
    }
    // Only reset `droop_e_accum` when the lookahead ring is empty AND the caller explicitly
    // resynchronized physical extruder position (`Toolhead::set_position`, where
    // `st.ext_last_pos == st.th_commanded_pos[3]`). Never recompute `droop_e_accum` from
    // `st.ext_last_pos - st.th_commanded_pos[3]` while `eng.ring_len > 0` (e.g. non-blocking
    // `M204` / `SET_VELOCITY_LIMIT` -> `sync_engine_config`), and never zero `droop_e_accum`
    // merely because `flow_droop_beta` was toggled back to `0.0` without `set_position`.
    if eng.ring_len == 0 && m_fabs(st.ext_last_pos - st.th_commanded_pos[3]) < 1.0e-12 {
        eng.droop_e_accum = 0.0;
    }
    if eng.ring_len == 0 && m_fabs(st.ext_last_pos - eng.state.ext_last_pos) > 1.0e-12 {
        eng.ext_e_x_accum = 0.5 * st.ext_last_pos;
    }
    eng.state = st;
    0
}

/// Configure high-flow extruder slip ("flow droop") quadratic compensation coefficient `\beta`
/// (`(s/mm^3)^2`; `0.0` disables compensation with exact 0-ULP parity).
#[no_mangle]
pub extern "C" fn k2fast_engine_set_flow_droop(engine: *mut K2FastEngine, beta: f64) -> i32 {
    if engine.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.flow_droop_beta = if beta.is_finite() {
        m_min(m_max(beta, -0.005), 0.005)
    } else {
        0.0
    };
    0
}

#[no_mangle]
pub extern "C" fn k2fast_engine_get_flow_droop(engine: *const K2FastEngine) -> f64 {
    if engine.is_null() {
        return 0.0;
    }
    unsafe { (*engine).flow_droop_beta }
}

/// Configure Z-height-adaptive kinematics tapering (`SET_Z_KINEMATICS_TAPER`) for XY moves.
/// When `enabled != 0` and `end_z > start_z`, smoothly scales XY `accel`, `jerk`, and effective
/// `square_corner_velocity` using a C^1 cubic Hermite smoothstep across `[start_z, end_z]`.
#[no_mangle]
pub extern "C" fn k2fast_engine_set_z_taper(
    engine: *mut K2FastEngine,
    enabled: i32,
    start_z: f64,
    end_z: f64,
    min_accel_scale: f64,
    min_jerk_scale: f64,
    min_scv_scale: f64,
) -> i32 {
    if engine.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    let sa = if min_accel_scale.is_finite() {
        m_min(m_max(min_accel_scale, 0.05), 1.0)
    } else {
        1.0
    };
    let sj = if min_jerk_scale.is_finite() {
        m_min(m_max(min_jerk_scale, 0.05), 1.0)
    } else {
        1.0
    };
    let sscv = if min_scv_scale.is_finite() {
        m_min(m_max(min_scv_scale, 0.10), 1.0)
    } else {
        1.0
    };
    let sz = if start_z.is_finite() { m_max(start_z, 0.0) } else { 50.0 };
    let ez = if end_z.is_finite() { m_max(end_z, sz + 1.0) } else { sz + 300.0 };
    eng.z_taper_start_mm = sz;
    eng.z_taper_end_mm = ez;
    eng.z_taper_min_accel_scale = sa;
    eng.z_taper_min_jerk_scale = sj;
    eng.z_taper_min_scv_scale = sscv;
    eng.z_taper_enabled = enabled != 0 && (sa < 0.999_999 || sj < 0.999_999 || sscv < 0.999_999);
    0
}

/// Configure CoreXY Diamond + `24 V` 2-phase FOC voltage-ellipse kinematics envelope.
#[no_mangle]
pub extern "C" fn k2fast_engine_set_foc_envelope(
    engine: *mut K2FastEngine,
    enabled: i32,
    vbus_v: f64,
    eff_mass_kg: f64,
    orth_boost_max: f64,
    headroom_ratio: f64,
) -> i32 {
    if engine.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.foc_vbus_v = if vbus_v.is_finite() {
        m_min(m_max(vbus_v, 18.0), 30.0)
    } else {
        24.5
    };
    eng.foc_eff_mass_kg = if eff_mass_kg.is_finite() {
        m_min(m_max(eff_mass_kg, 0.15), 5.0)
    } else {
        0.65
    };
    eng.foc_orth_boost_max = if orth_boost_max.is_finite() {
        m_min(m_max(orth_boost_max, 1.0), 1.414_213_5)
    } else {
        1.0
    };
    eng.foc_headroom_ratio = if headroom_ratio.is_finite() {
        m_min(m_max(headroom_ratio, 0.50), 0.78)
    } else {
        0.76
    };
    eng.foc_envelope_enabled = enabled != 0;
    0
}

/// Read `(enabled, foc_tapered_moves, foc_vbus_v)` from `K2FastEngine`.
pub fn k2fast_engine_foc_envelope_stats(engine: *const K2FastEngine) -> (bool, u64, f64) {
    if engine.is_null() {
        return (false, 0, 24.5);
    }
    let eng = unsafe { &*engine };
    (eng.foc_envelope_enabled, eng.foc_tapered_moves, eng.foc_vbus_v)
}

/// Read `(flow_capped_moves, peak_requested_flow_mm3_s)` accumulated by `SET_MAX_FLOW`.
pub fn k2fast_engine_flow_cap_stats(engine: *const K2FastEngine) -> (u64, f64) {
    if engine.is_null() {
        return (0, 0.0);
    }
    let eng = unsafe { &*engine };
    (eng.flow_capped_moves, eng.peak_requested_flow_mm3_s)
}

#[no_mangle]
pub extern "C" fn k2fast_engine_reset_flow_cap_stats(engine: *mut K2FastEngine) {
    if !engine.is_null() {
        let eng = unsafe { &mut *engine };
        eng.flow_capped_moves = 0;
        eng.peak_requested_flow_mm3_s = 0.0;
    }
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
    eng.state.did_update_velocity_limits = 0;
    eng.state.eo_did_update_current = 0;
    eng.state.eo_has_last_speed = 0;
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
/// ring buffer (used when macros or plugins call `toolhead.move` from Python).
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
    eng.state.did_update_velocity_limits = 0;
    eng.state.eo_did_update_current = 0;
    eng.state.eo_has_last_speed = 0;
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
        if eng.cfg.bed_mesh_active != 0 && !mv.is_kinematic {
            // Preserve un-meshed XYZ in `bm_last_pos` / `gm_last_pos` for E-only toolhead moves
            // (e.g. G10/G11 firmware retraction) so subsequent bed_mesh-transformed XY moves
            // do not double-apply the bed mesh Z offset.
            eng.state.bm_last_pos[3] = mv.end_pos[3];
            eng.state.gm_last_pos[3] = mv.end_pos[3];
        } else {
            eng.state.bm_last_pos = mv.end_pos;
            eng.state.gm_last_pos = mv.end_pos;
        }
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

/// Push a single 4-axis G-code move (`unmeshed_pos = [x, y, z, e]` at `speed` mm/s) through
/// `stage_transform_move` (`[bed_mesh]` bicubic Z-splitting & Z-fade compensation) into the
/// unified native lookahead ring buffer.
/// Returns `0` on success, `< 0` if kinematic/extruder/mesh check failed.
#[no_mangle]
pub extern "C" fn k2fast_engine_push_gcode_move(
    engine: *mut K2FastEngine,
    unmeshed_pos_ptr: *const f64,
    speed: f64,
    prime_min_print_time: f64,
    out_state: *mut K2FastSyncState,
    out_result: *mut K2FastBlockResult,
) -> i32 {
    if engine.is_null() || unmeshed_pos_ptr.is_null() {
        return -1;
    }
    let eng = unsafe { &mut *engine };
    eng.state.fade_completed_now = 0;
    eng.state.did_prime_transition = 0;
    eng.state.did_sync_print_time = 0;
    eng.state.did_update_velocity_limits = 0;
    eng.state.eo_did_update_current = 0;
    eng.state.eo_has_last_speed = 0;
    eng.overflow_cbs.clear();
    eng.seg_scratch.clear();
    let newpos_s = unsafe { slice::from_raw_parts(unmeshed_pos_ptr, 4) };
    let newpos = [newpos_s[0], newpos_s[1], newpos_s[2], newpos_s[3]];
    let prev_bm = eng.state.bm_last_pos;
    let mut sim_th = eng.state.th_commanded_pos;

    let Ok((splits, fade_z)) = eng.stage_transform_move(&prev_bm, &mut sim_th, &newpos, speed)
    else {
        eng.seg_scratch.clear();
        return -1;
    };

    let mut res = K2FastBlockResult::default();
    eng.state.gm_last_pos = newpos;
    eng.state.bm_last_pos = newpos;
    if let Some(fz) = fade_z {
        eng.state.bm_log_fade_complete = 0;
        eng.state.fade_completed_now = 1;
        eng.state.fade_completed_z = fz;
    }
    eng.commit_staged_segments(prime_min_print_time, &mut res);
    res.g1_moves += 1;
    res.mesh_splits += splits;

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

/// Stream a raw byte block (`block_ptr[0..block_len]`, e.g. 32 KiB from `virtual_sdcard`
/// or joined command lines) through G-code parsing -> modal + `M204`/`SET_VELOCITY_LIMIT` +
/// `EXCLUDE_OBJECT_START/END` updates -> active `ExcludeObject` filtering -> G2/G3 arc
/// expansion -> `bed_mesh` Z-splitting -> kinematic/extruder/max_flow checks -> lookahead
/// ring buffer -> direct C `trapq_append`.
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
    eng.state.did_update_velocity_limits = 0;
    eng.state.eo_did_update_current = 0;
    eng.state.eo_has_last_speed = 0;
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
    let eo_active = eng.cfg.eo_transform_active != 0;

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

        match clean_gcode_line(line) {
            Err(()) => {
                res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                break;
            }
            Ok(None) => {
                if debug_comments != 0 && line.iter().any(|&b| !is_ascii_ws(b)) {
                    res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                    break;
                }
                cursor = next_cursor;
                res.consumed_bytes = cursor as u64;
                res.lines_processed += 1;
                continue;
            }
            Ok(Some((clean, had_star))) => {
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
                        let mut sim_eo = EoSimState::from_sync(&eng.state);
                        let tx_opt = if eo_active {
                            sim_eo.step_move(&eng.objects, &cand_gm_pos, cand_speed)
                        } else {
                            Some(cand_gm_pos)
                        };

                        if let Some(tx_pos) = tx_opt {
                            let prev_bm = eng.state.bm_last_pos;
                            let mut sim_th = eng.state.th_commanded_pos;
                            let Ok((splits, fade_z)) =
                                eng.stage_transform_move(&prev_bm, &mut sim_th, &tx_pos, cand_speed)
                            else {
                                eng.seg_scratch.clear();
                                res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                                break;
                            };

                            eng.state.gm_last_pos = cand_gm_pos;
                            eng.state.gm_speed = cand_speed;
                            if eo_active {
                                sim_eo.commit_to_sync(&mut eng.state);
                            }
                            if eng.cfg.bed_mesh_active != 0 {
                                eng.state.bm_last_pos = tx_pos;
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
                            // Excluded move skipped natively in ~10 ns!
                            eng.state.gm_last_pos = cand_gm_pos;
                            eng.state.gm_speed = cand_speed;
                            sim_eo.commit_to_sync(&mut eng.state);
                            res.g1_moves += 1;
                            res.excluded_moves += 1;
                        }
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
                        let mut sim_eo = EoSimState::from_sync(&eng.state);
                        let mut sim_bm = eng.state.bm_last_pos;
                        let mut sim_th = eng.state.th_commanded_pos;
                        let mut total_splits = 0u32;
                        let mut ignored_segs = 0u32;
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
                            let tx_opt = if eo_active {
                                sim_eo.step_move(&eng.objects, &sim_gm, cand_speed)
                            } else {
                                Some(sim_gm)
                            };
                            if let Some(tx_pos) = tx_opt {
                                let prev_bm_seg = sim_bm;
                                match eng.stage_transform_move(
                                    &prev_bm_seg,
                                    &mut sim_th,
                                    &tx_pos,
                                    cand_speed,
                                ) {
                                    Ok((sp, fz)) => {
                                        total_splits += sp;
                                        if first_fade_z.is_none() {
                                            first_fade_z = fz;
                                        }
                                        if eng.cfg.bed_mesh_active != 0 {
                                            sim_bm = tx_pos;
                                        }
                                    }
                                    Err(()) => {
                                        arc_ok = false;
                                        break;
                                    }
                                }
                            } else {
                                ignored_segs += 1;
                            }
                        }

                        if !arc_ok {
                            eng.seg_scratch.clear();
                            res.stop_reason = K2FAST_STOP_FALLBACK_LINE;
                            break;
                        }

                        eng.state.gm_last_pos = sim_gm;
                        eng.state.gm_speed = cand_speed;
                        if eo_active {
                            sim_eo.commit_to_sync(&mut eng.state);
                        }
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
                        res.excluded_moves += ignored_segs;
                    }
                } else if !eng.try_exec_inline_command(clean, had_star, &mut res) {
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

/// Return `(ring_len, sum(min_move_t))` for un-flushed moves currently queued in `K2FastEngine`'s
/// lookahead ring without modifying state or forcing a velocity stop.
pub fn k2fast_engine_pending_ring_time(engine: *const K2FastEngine) -> (usize, f64) {
    if engine.is_null() {
        return (0, 0.0);
    }
    let eng = unsafe { &*engine };
    let n = eng.ring_len;
    if n == 0 {
        return (0, 0.0);
    }
    let mask = eng.ring_mask();
    let head = eng.ring_head;
    let mut sum_t = 0.0;
    for i in 0..n {
        sum_t += eng.ring[(head + i) & mask].min_move_t;
    }
    (n, sum_t)
}

/// Return `(net_filament_mm, sum_min_move_t)` across un-flushed moves in `K2FastEngine`'s
/// lookahead ring so thermal feedforward sees queued extrusion before `trapq` flush.
pub fn k2fast_engine_pending_ring_flow_mm(engine: *const K2FastEngine) -> (f64, f64) {
    if engine.is_null() {
        return (0.0, 0.0);
    }
    let eng = unsafe { &*engine };
    let n = eng.ring_len;
    if n == 0 {
        return (0.0, 0.0);
    }
    let mask = eng.ring_mask();
    let head = eng.ring_head;
    let mut net_e = 0.0;
    let mut sum_t = 0.0;
    for i in 0..n {
        let m = &eng.ring[(head + i) & mask];
        net_e += m.axes_d[3];
        sum_t += m.min_move_t;
    }
    (net_e, sum_t)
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

    use std::cell::RefCell;

    std::thread_local! {
        static RECORDED_CALLS: RefCell<Vec<RecordedTrapqCall>> = const { RefCell::new(Vec::new()) };
    }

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
        RECORDED_CALLS.with(|cell| {
            cell.borrow_mut().push(RecordedTrapqCall {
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
        });
    }

    fn base_test_config() -> K2FastEngineConfig {
        K2FastEngineConfig {
            trapq_append_fn: (mock_trapq_append as *const () as usize) as u64,
            trapq_append_segs_fn: 0,
            xyz_trapq: 0x1111,
            ext_trapq: 0x2222,
            max_velocity: 800.0,
            max_accel: 20000.0,
            max_jerk: 0.0,
            junction_deviation: 0.001,
            mcr_pseudo_accel: 10000.0,
            max_z_velocity: 30.0,
            max_z_accel: 1000.0,
            limits_min: [0.0, 0.0, -5.0],
            limits_max: [350.0, 350.0, 350.0],
            silent_accel_cap: 0.0,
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
            eo_transform_active: 0,
        }
    }

    #[test]
    fn test_fixed_cross_arch_abi_sizes() {
        assert_eq!(size_of::<K2TrapqSeg>(), 88);
        assert_eq!(size_of::<K2FastEngineConfig>(), 368);
        assert_eq!(offset_of!(K2FastEngineConfig, has_extruder), 336);
        assert_eq!(size_of::<K2FastSyncState>(), 464);
        assert_eq!(offset_of!(K2FastSyncState, gm_absolute_coord), 400);
        assert_eq!(size_of::<K2FastBlockResult>(), 448);
        assert_eq!(offset_of!(K2FastBlockResult, stop_reason), 392);
    }

    #[test]
    fn test_engine_streams_g1_g2_mesh_and_emits_direct_trapq_calls() {
        RECORDED_CALLS.with(|c| c.borrow_mut().clear());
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
        st.eo_current_object_idx = -1;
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
        assert_eq!(res.stop_reason, K2FAST_STOP_FALLBACK_LINE);
        assert_eq!(&block[res.consumed_bytes as usize..], b"M106 S255\n");
        assert_eq!(res.g1_moves, 1);
        assert!(res.arc_segments > 10);
        assert!(res.mesh_splits > 10);
        assert_eq!(out_st.did_prime_transition, 1);
        assert_eq!(out_st.did_sync_print_time, 1);

        let cb_slot = k2fast_engine_attach_callback(eng, 7);
        assert_eq!(cb_slot, 7);
        assert_eq!(k2fast_engine_attach_callback(eng, 8), 7);

        let mut flush_res = K2FastBlockResult::default();
        let flushed = k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut out_st, &mut flush_res);
        assert!(flushed > 0);
        assert_eq!(k2fast_engine_queue_len(eng), 0);
        assert_eq!(flush_res.emitted_cb_count, 1);
        assert_eq!(flush_res.emitted_cb_ids[0], 7);
        assert!((flush_res.emitted_cb_times[0] - out_st.print_time).abs() < 1e-12);

        RECORDED_CALLS.with(|cell| {
            let calls = cell.borrow();
            let first_xyz = calls.iter().find(|c| c.tq == 0x1111).unwrap();
            assert!((first_xyz.print_time - 0.250).abs() < 1e-12);
            assert!(
                first_xyz.accel_t >= 0.0 && first_xyz.cruise_t >= 0.0 && first_xyz.decel_t >= 0.0
            );
            assert!((first_xyz.sx - 100.0).abs() < 1e-9 && (first_xyz.sy - 100.0).abs() < 1e-9);
            assert!(first_xyz.sz > 0.1 && first_xyz.sz < 0.3);
            assert!(
                (first_xyz.rx * first_xyz.rx
                    + first_xyz.ry * first_xyz.ry
                    + first_xyz.rz * first_xyz.rz
                    - 1.0)
                    .abs()
                    < 1e-9
            );
            assert_eq!(first_xyz.start_v, 0.0);
            assert!(first_xyz.cruise_v > 0.0 && first_xyz.accel > 0.0);
            assert!(calls
                .iter()
                .any(|c| c.tq == 0x2222 && c.rx == 1.0 && c.ry == 1.0 && c.rz == 0.0));
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_inline_m204_set_velocity_limit_and_active_exclude_object() {
        RECORDED_CALLS.with(|c| c.borrow_mut().clear());
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.bed_mesh_active = 0;
        cfg.silent_accel_cap = 2500.0;
        cfg.eo_transform_active = 1;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let blob = b"PART_APART_B";
        let offs = [0u32, 6u32];
        let lens = [6u32, 6u32];
        let excs = [0u8, 1u8]; // PART_B is excluded!
        assert_eq!(
            k2fast_engine_set_objects(
                eng,
                blob.as_ptr(),
                blob.len(),
                offs.as_ptr(),
                lens.as_ptr(),
                excs.as_ptr(),
                2,
            ),
            0
        );

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [50.0, 50.0, 0.2, 0.0];
        st.th_commanded_pos = [50.0, 50.0, 0.2, 0.0];
        st.eo_last_pos = [50.0, 50.0, 0.2, 0.0];
        st.eo_last_pos_extruded = [50.0, 50.0, 0.2, 0.0];
        st.eo_last_pos_excluded = [50.0, 50.0, 0.2, 0.0];
        st.gm_speed = 200.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 100.0;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 20000.0;
        st.th_square_corner_velocity = 10.0;
        st.th_min_cruise_ratio = 0.0;
        recalc_junction_deviation(&mut st);
        st.eo_current_object_idx = -1;
        st.eo_initial_extrusion_moves = 0;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Stream an entire multi-object block with M204 (clamped to 2500 by silent_accel_cap!),
        // SET_VELOCITY_LIMIT, EXCLUDE_OBJECT_START/END for PART_A & excluded PART_B — zero fallbacks!
        let block = b"M204 S15000\n\
EXCLUDE_OBJECT_START NAME=part_a\n\
G1 X80 Y50 E1.2 F12000\n\
EXCLUDE_OBJECT_END NAME=part_a\n\
EXCLUDE_OBJECT_START NAME=part_b\n\
G0 X200 Y200 F24000\n\
G1 X230 Y200 E1.5 F12000\n\
G2 X240 Y210 I5 J5 E0.8 F9000\n\
EXCLUDE_OBJECT_END NAME=part_b\n\
SET_VELOCITY_LIMIT ACCEL=9000 SQUARE_CORNER_VELOCITY=6.0 MINIMUM_CRUISE_RATIO=0.25\n\
EXCLUDE_OBJECT_START NAME=part_a\n\
G0 X80 Y60 F24000\n\
G1 X110 Y60 E1.2 F12000\n\
EXCLUDE_OBJECT_END\n";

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
        // Entire block consumed in one shot without a single fallback!
        assert_eq!(res.stop_reason, K2FAST_STOP_BLOCK_DONE);
        assert_eq!(res.consumed_bytes as usize, block.len());
        assert_eq!(res.velocity_limit_updates, 2);
        assert_eq!(res.eo_markers, 6);
        assert!(res.excluded_moves > 10);
        assert_eq!(
            out_st.did_update_velocity_limits,
            K2FAST_VEL_UPDATED_M204 | K2FAST_VEL_UPDATED_SVL
        );
        assert!((out_st.th_max_accel - 9000.0).abs() < 1e-12);
        assert!((out_st.th_square_corner_velocity - 6.0).abs() < 1e-12);
        assert!((out_st.th_min_cruise_ratio - 0.25).abs() < 1e-12);
        assert_eq!(out_st.eo_current_object_idx, -1);

        // Only 3 real PART_A moves should be in the ring buffer (first move had SILENT_MODE accel=2500,
        // last two moves had SET_VELOCITY_LIMIT accel=9000, and PART_B's E=2.3 extrusion was subtracted!)
        assert_eq!(k2fast_engine_queue_len(eng), 3);
        assert!((out_st.gm_last_pos[3] - 4.7).abs() < 1e-12);
        assert!((out_st.th_commanded_pos[3] - 2.4).abs() < 1e-12);

        let mut flush_res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut out_st, &mut flush_res),
            3
        );
        RECORDED_CALLS.with(|cell| {
            let calls = cell.borrow();
            let xyz_calls: Vec<_> = calls.iter().filter(|c| c.tq == 0x1111).collect();
            assert_eq!(xyz_calls.len(), 3);
            assert!((xyz_calls[0].accel - 2500.0).abs() < 1e-12);
            assert!((xyz_calls[1].accel - 9000.0).abs() < 1e-12);
            assert!((xyz_calls[2].accel - 9000.0).abs() < 1e-12);
            // Confirm no move ever visited X>=200 (excluded PART_B)!
            assert!(xyz_calls.iter().all(|c| c.sx < 120.0));
        });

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
        st.junction_flush = 100.0;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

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

    std::thread_local! {
        static RECORDED_SEGS: core::cell::RefCell<Vec<(usize, K2TrapqSeg)>> = const { core::cell::RefCell::new(Vec::new()) };
    }

    unsafe extern "C" fn mock_trapq_append_segs(
        tq: *mut c_void,
        segs: *const K2TrapqSeg,
        count: i32,
    ) {
        let slice = slice::from_raw_parts(segs, count.max(0) as usize);
        RECORDED_SEGS.with(|r| {
            let mut v = r.borrow_mut();
            for &s in slice {
                v.push((tq as usize, s));
            }
        });
    }

    #[test]
    fn test_engine_scurve_emission_corners_and_mesh_coalescing() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_segs_fn = (mock_trapq_append_segs as *const () as usize) as u64;
        cfg.max_jerk = 5_000_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let grid = vec![
            0.00, 0.08, -0.06,
            0.05, -0.05, 0.09,
            -0.04, 0.07, 0.02,
        ];
        assert_eq!(k2fast_engine_set_mesh(eng, grid.as_ptr(), 3, 3), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [20.0, 20.0, 0.2, 0.0];
        st.bm_last_pos = [20.0, 20.0, 0.2, 0.0];
        st.th_commanded_pos = [20.0, 20.0, 0.2, 0.0];
        st.gm_speed = 300.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 10.0;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 20_000.0;
        st.th_square_corner_velocity = 10.0;
        st.th_min_cruise_ratio = 0.0;
        st.th_max_jerk = 5_000_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Long mesh-split move (20,20 -> 200,20) + 90-deg corner (200,20 -> 200,120)
        // + inline JERK=0 trapezoidal move + inline JERK=7500000 S-curve move!
        let gcode = b"\
G1 X200 Y20 Z0.2 E4.5 F24000\n\
G1 X200 Y120 Z0.2 E2.5 F24000\n\
SET_VELOCITY_LIMIT JERK=0\n\
G1 X120 Y120 Z0.2 E2.0 F18000\n\
SET_VELOCITY_LIMIT JERK=7500000\n\
G1 X120 Y40 Z0.2 E2.0 F18000\n";
        let mut out_st = K2FastSyncState::default();
        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                gcode.as_ptr(),
                gcode.len(),
                1,
                0,
                0.250,
                1e9,
                &mut out_st,
                &mut res,
            ),
            0
        );
        assert_eq!(res.stop_reason, K2FAST_STOP_BLOCK_DONE);
        assert!(res.mesh_splits > 5, "expected bed_mesh splits, got {}", res.mesh_splits);
        let mut flush_res = K2FastBlockResult::default();
        let flushed = k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut out_st, &mut flush_res);
        assert!(flushed >= 8);

        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let xyz_segs: Vec<K2TrapqSeg> = all.iter().filter(|(tq, _)| *tq == 0x1111).map(|(_, s)| *s).collect();
            let e_segs: Vec<K2TrapqSeg> = all.iter().filter(|(tq, _)| *tq == 0x2222).map(|(_, s)| *s).collect();
            assert_eq!(xyz_segs.len(), e_segs.len());
            assert!(xyz_segs.iter().any(|s| s.c3 != 0.0), "expected cubic c3 != 0 S-curve segments");

            // Verify C1 velocity continuity across every consecutive XYZ segment and zero acceleration at start & end!
            assert!(xyz_segs[0].c2.abs() < 1e-9);
            for w in xyz_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                assert!(((a.print_time + a.move_t) - b.print_time).abs() < 1e-11);
                let v_end = a.c1 + (2.0 * a.c2 + 3.0 * a.c3 * a.move_t) * a.move_t;
                assert!(
                    (v_end - b.c1).abs() < 1e-7,
                    "velocity jump between segments: {} -> {}",
                    v_end,
                    b.c1
                );
                // At the 90-deg corner (direction changes from +X to +Y), tangential acceleration MUST be 0!
                if a.axes_r_x > 0.9 && b.axes_r_y > 0.9 {
                    let a_end = 2.0 * a.c2 + 6.0 * a.c3 * a.move_t;
                    assert!(a_end.abs() < 1e-7, "expected a=0 into 90-deg corner, got {}", a_end);
                    assert!(b.c2.abs() < 1e-7, "expected a=0 out of 90-deg corner, got {}", 2.0 * b.c2);
                }
            }
            let last = xyz_segs.last().unwrap();
            let v_final = last.c1 + (2.0 * last.c2 + 3.0 * last.c3 * last.move_t) * last.move_t;
            let a_final = 2.0 * last.c2 + 6.0 * last.c3 * last.move_t;
            assert!(v_final.abs() < 1e-8);
            assert!(a_final.abs() < 1e-7);
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_scurve_lazy_flush_decel_wipe_never_drops_submove_or_teleports() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());

        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_fn = mock_trapq_append as *const () as usize as u64;
        cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
        cfg.xyz_trapq = 0x1111;
        cfg.ext_trapq = 0x2222;
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.max_velocity = 800.0;
        cfg.max_accel = 30_000.0;
        cfg.max_jerk = 7_500_000.0;
        cfg.max_z_velocity = 20.0;
        cfg.max_z_accel = 1_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [203.102, 175.105, 26.0, 10.0];
        st.bm_last_pos = st.gm_last_pos;
        st.th_commanded_pos = st.gm_last_pos;
        st.gm_speed = 43.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 10.0;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 5_000.0;
        st.th_square_corner_velocity = 7.0;
        st.th_min_cruise_ratio = 0.0;
        st.th_max_jerk = 7_500_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Exact Layer 81 Benchy wipe + Z-hop sequence where a lazy flush between the
        // 0.14903 mm wipe move and the Z-hop previously caused `v_end` to rise from `0.0`
        // into `(0, A^2/(2*J))` (`3.464 mm/s`), leaving `g = 0` with `!has_cruise`.
        let lines: &[&[u8]] = &[
            b"SET_VELOCITY_LIMIT ACCEL=12000 ACCEL_TO_DECEL=6000 SQUARE_CORNER_VELOCITY=12\n",
            b"G1 E-.35 F2400\n",
            b"G1 F3039.927\n",
            b"G1 X203.027 Y174.572 E-.08075\n",
            b"G1 X202.866 Y174.304 E-.04693\n",
            b"G1 X202.779 Y174.183 E-.02232\n",
            b"G1 Z26.4 F30000\n",
            b"G1 X185.028 Y181.577 Z26.4\n",
            b"G1 Z26\n",
            b"G1 E.5 F2400\n",
            b"SET_VELOCITY_LIMIT ACCEL=5000 ACCEL_TO_DECEL=2500 SQUARE_CORNER_VELOCITY=7\n",
            b"G1 F1548\n",
            b"G1 X185.055 Y181.293 E.03514\n",
        ];

        let mut res = K2FastBlockResult::default();
        for (idx, ln) in lines.iter().enumerate() {
            assert_eq!(
                k2fast_engine_process_block(
                    eng,
                    ln.as_ptr(),
                    ln.len(),
                    1,
                    0,
                    0.250,
                    1e9,
                    &mut st,
                    &mut res,
                ),
                0
            );
            assert_eq!(res.stop_reason, K2FAST_STOP_BLOCK_DONE);
            // Force lazy flush right after the 0.14903 mm wipe move (and every step)
            let mut fr = K2FastBlockResult::default();
            let lazy = if idx % 3 == 2 { 0 } else { 1 };
            k2fast_engine_flush_to_trapq(eng, lazy, 0.250, &mut st, &mut fr);
        }
        let mut fr = K2FastBlockResult::default();
        k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut st, &mut fr);

        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let xyz_segs: Vec<K2TrapqSeg> = all
                .iter()
                .filter(|(tq, _)| *tq == 0x1111)
                .map(|(_, s)| *s)
                .collect();
            assert!(xyz_segs.len() >= 15);
            for w in xyz_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                let da = (a.c1 + (a.c2 + a.c3 * a.move_t) * a.move_t) * a.move_t;
                let ex = a.start_x + a.axes_r_x * da;
                let ey = a.start_y + a.axes_r_y * da;
                let ez = a.start_z + a.axes_r_z * da;
                let jump = ((b.start_x - ex).powi(2)
                    + (b.start_y - ey).powi(2)
                    + (b.start_z - ez).powi(2))
                .sqrt();
                assert!(
                    jump < 1e-9,
                    "position teleport of {} mm from ({}, {}, {}) to ({}, {}, {})",
                    jump,
                    ex,
                    ey,
                    ez,
                    b.start_x,
                    b.start_y,
                    b.start_z
                );
                assert!(b.print_time >= a.print_time + a.move_t - 1e-11);
            }
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_scurve_continuous_streaming_ignores_prime_min_print_time_after_prime() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());

        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_fn = mock_trapq_append as *const () as usize as u64;
        cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
        cfg.xyz_trapq = 0x1111;
        cfg.ext_trapq = 0x2222;
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.max_velocity = 800.0;
        cfg.max_accel = 12_000.0;
        cfg.max_jerk = 3_000_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [170.0, 170.0, 0.35, 130.0];
        st.bm_last_pos = st.gm_last_pos;
        st.th_commanded_pos = st.gm_last_pos;
        st.gm_speed = 60.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 0.020;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 12_000.0;
        st.th_square_corner_velocity = 9.0;
        st.th_min_cruise_ratio = 0.5;
        st.th_max_jerk = 3_000_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Stream dense curved Layer-1 hull segments while passing `prime_min_print_time = st.print_time + 0.031`
        // (simulating `last_step_gen_time = print_time - kin_flush_delay` -> `kin_restart = print_time + kin_flush_delay`).
        let mut x = 170.0;
        let mut y = 170.0;
        let mut res = K2FastBlockResult::default();
        for i in 0..80 {
            let theta = (i as f64) * 0.08;
            x += 0.55 * theta.cos();
            y += 0.55 * theta.sin();
            let line = alloc::format!("G1 X{:.4} Y{:.4} E0.042 F3600\n", x, y);
            let prime_pt = if st.print_time > 0.0 {
                st.print_time + 0.031
            } else {
                200.0
            };
            assert_eq!(
                k2fast_engine_process_block(
                    eng,
                    line.as_ptr(),
                    line.len(),
                    1,
                    0,
                    prime_pt,
                    1e9,
                    &mut st,
                    &mut res,
                ),
                0
            );
        }
        let mut fr = K2FastBlockResult::default();
        k2fast_engine_flush_to_trapq(eng, 0, st.print_time + 0.031, &mut st, &mut fr);

        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let xyz_segs: Vec<K2TrapqSeg> = all
                .iter()
                .filter(|(tq, _)| *tq == 0x1111)
                .map(|(_, s)| *s)
                .collect();
            assert!(xyz_segs.len() > 60);
            for w in xyz_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                let dt_gap = (b.print_time - (a.print_time + a.move_t)).abs();
                assert!(
                    dt_gap < 1e-11,
                    "unexpected gap {} between active streaming segments ({} + {} vs {})",
                    dt_gap,
                    a.print_time,
                    a.move_t,
                    b.print_time
                );
                let da = (a.c1 + (a.c2 + a.c3 * a.move_t) * a.move_t) * a.move_t;
                let ex = a.start_x + a.axes_r_x * da;
                let ey = a.start_y + a.axes_r_y * da;
                let ez = a.start_z + a.axes_r_z * da;
                let jump = ((b.start_x - ex).powi(2)
                    + (b.start_y - ey).powi(2)
                    + (b.start_z - ez).powi(2))
                .sqrt();
                assert!(
                    jump < 1e-9,
                    "spatial discontinuity {} mm at pt={}: ({}, {}, {}) -> ({}, {}, {})",
                    jump,
                    b.print_time,
                    ex,
                    ey,
                    ez,
                    b.start_x,
                    b.start_y,
                    b.start_z
                );
            }
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_deep_2048_move_scurve_gyroid_arc_horizon_zero_velocity_dip() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());

        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_fn = mock_trapq_append as *const () as usize as u64;
        cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
        cfg.xyz_trapq = 0x3333;
        cfg.ext_trapq = 0x4444;
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.max_velocity = 800.0;
        cfg.max_accel = 20_000.0;
        cfg.max_jerk = 7_500_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [175.0, 145.0, 0.40, 0.0];
        st.bm_last_pos = st.gm_last_pos;
        st.th_commanded_pos = st.gm_last_pos;
        st.gm_speed = 300.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = K2FAST_SCURVE_LOOKAHEAD_FLUSH_TIME;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 20_000.0;
        st.th_square_corner_velocity = 10.0;
        st.th_min_cruise_ratio = 0.0;
        st.th_max_jerk = 7_500_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Stream 2,200 dense 0.05 mm chords along a R=30 mm smooth contour at 300 mm/s (`110 mm` total
        // path, `~0.39 s` total duration -> fits inside the 750 ms horizon and flushes once at the
        // 2,048-move deep S-curve lookahead ceiling instead of 10+ fragmented 150 ms micro-flushes!).
        let mut gcode_blob = alloc::string::String::with_capacity(2200 * 36);
        let r_mm = 30.0f64;
        let d_theta = 0.05 / r_mm;
        for i in 1..=2200 {
            let th = (i as f64) * d_theta;
            let x = 175.0 + r_mm * th.sin();
            let y = 175.0 - r_mm * th.cos();
            gcode_blob.push_str(&alloc::format!("G1 X{:.5} Y{:.5} E0.0025 F18000\n", x, y));
        }

        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                gcode_blob.as_ptr(),
                gcode_blob.len(),
                1,
                0,
                100.0,
                1e9,
                &mut st,
                &mut res,
            ),
            0
        );
        assert_eq!(
            res.lookahead_flushes, 1,
            "expected deep 2,048-move S-curve lookahead window to flush exactly once over 2,200 x 0.05 mm chords, got {}",
            res.lookahead_flushes
        );
        let (rem_moves, _) = k2fast_engine_pending_ring_time(eng);
        assert!(
            rem_moves > 0 && rem_moves < 2048,
            "expected tail moves retained smoothly in lookahead ring, got {rem_moves}"
        );

        let mut fr = K2FastBlockResult::default();
        k2fast_engine_flush_to_trapq(eng, 0, st.print_time + 0.030, &mut st, &mut fr);

        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let xyz_segs: Vec<K2TrapqSeg> = all
                .iter()
                .filter(|(tq, _)| *tq == 0x3333)
                .map(|(_, s)| *s)
                .collect();
            assert!(xyz_segs.len() >= 2200);
            let t0 = xyz_segs.first().unwrap().print_time;
            let t_end = xyz_segs.last().map(|s| s.print_time + s.move_t).unwrap();
            let mut min_interior_v = f64::INFINITY;
            for s in &xyz_segs {
                if s.print_time > t0 + 0.06 && s.print_time + s.move_t < t_end - 0.06 {
                    min_interior_v = min_interior_v.min(s.c1);
                }
            }
            assert!(
                min_interior_v > 275.0,
                "expected zero corner/starvation velocity dips across 2,200 x 0.05 mm chords (target ~300 mm/s), got min interior v = {min_interior_v:.2} mm/s"
            );
            for w in xyz_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                assert!((b.print_time - (a.print_time + a.move_t)).abs() < 1e-11);
            }
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn unhomed_z_skips_bed_mesh_compensation_during_xy_homing_moves() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());
        let eng = k2fast_engine_create();
        assert!(!eng.is_null());

        let mut cfg = base_test_config();
        cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
        // Simulate `G28 X Y` when `[bed_mesh default]` was loaded from `SAVE_CONFIG`:
        // Y is homed (`[-6.2, 400.0]`), while X and Z are still unhomed (`1.0 > -1.0`).
        cfg.limits_min = [1.0, -6.2, 1.0];
        cfg.limits_max = [-1.0, 400.0, -1.0];
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let grid = [0.15f64, -0.20, 0.05, 0.30, -0.10, 0.25, -0.35, 0.10, 0.0];
        assert_eq!(k2fast_engine_set_mesh(eng, grid.as_ptr(), 3, 3), 0);

        let mut st = K2FastSyncState::default();
        st.th_commanded_pos = [0.0, -6.2, 0.0, 0.0];
        st.gm_last_pos = [0.0, -6.2, 0.0, 0.0];
        st.bm_last_pos = [0.0, -6.2, 0.0, 0.0];
        st.gm_speed = 60.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.junction_flush = 0.250;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        let target = [0.0, 3.8, 0.0, 0.0];
        let mut res = K2FastBlockResult::default();
        let rc = k2fast_engine_push_gcode_move(
            eng,
            target.as_ptr(),
            60.0,
            0.0,
            &mut st,
            &mut res,
        );
        assert_eq!(rc, 0, "G1 Y10 with unhomed Z and loaded bed_mesh must succeed");
        assert_eq!(res.mesh_splits, 0);
        assert!((st.th_commanded_pos[2] - 0.0).abs() < 1e-12);

        // Once X and Z are homed, bed_mesh Z compensation resumes immediately.
        cfg.limits_min = [0.0, -6.2, -5.0];
        cfg.limits_max = [350.0, 400.0, 350.0];
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);
        let target2 = [175.0, 175.0, 0.2, 0.0];
        let mut res2 = K2FastBlockResult::default();
        let rc2 = k2fast_engine_push_gcode_move(
            eng,
            target2.as_ptr(),
            100.0,
            0.0,
            &mut st,
            &mut res2,
        );
        assert_eq!(rc2, 0);
        assert!(res2.mesh_splits > 0);
        assert!((st.th_commanded_pos[2] - 0.2).abs() > 1e-4);

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn high_flow_droop_compensation_boosts_cruise_preserves_continuity_and_zero_drift() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());
        let eng = k2fast_engine_create();
        assert!(!eng.is_null());

        let mut cfg = base_test_config();
        cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
        cfg.ext_trapq = 0x2002;
        cfg.max_jerk = 4_000_000.0;
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);
        // beta = 1.0e-4 (s/mm^3)^2 -> at Q = 20 mm^3/s, extra_frac = +4.0%
        assert_eq!(k2fast_engine_set_flow_droop(eng, 1.0e-4), 0);

        let mut st = K2FastSyncState::default();
        st.th_commanded_pos = [10.0, 10.0, 0.2, 0.0];
        st.gm_last_pos = [10.0, 10.0, 0.2, 0.0];
        st.bm_last_pos = [10.0, 10.0, 0.2, 0.0];
        st.gm_speed = 250.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0; // M83 relative E
        st.junction_flush = 0.250;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // 100 mm fast extrusion move (dE = 3.326 mm -> 0.03326 * 2.405 * 250 ~= 20 mm^3/s)
        // followed by a 0.8 mm retraction and a slow 20 mm move (dE = 0.665 mm @ 20 mm/s ~= 1.6 mm^3/s)
        let gcode = b"G1 X110 Y10 E3.326 F15000\nG1 E-0.800 F2400\nG1 X130 Y10 E0.665 F1200\n";
        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                gcode.as_ptr(),
                gcode.len(),
                1,
                0,
                0.0,
                100.0,
                &mut st,
                &mut res,
            ),
            0
        );
        let mut flush_res = K2FastBlockResult::default();
        let flushed = k2fast_engine_flush_to_trapq(eng, 0, 0.0, &mut st, &mut flush_res);
        assert!(flushed >= 0);
        assert_eq!(res.trapq_moves_emitted + flush_res.trapq_moves_emitted, 3);

        // Commanded G-code E position stays strictly equal to 3.326 - 0.800 + 0.665 = 3.191 mm!
        let cmd_e = 3.326 - 0.800 + 0.665;
        assert!((st.gm_last_pos[3] - cmd_e).abs() < 1.0e-12);
        assert!((st.th_commanded_pos[3] - cmd_e).abs() < 1.0e-12);
        // Physical motor E position (`ext_last_pos`) includes positive slip boost (> +0.08 mm)
        assert!(
            st.ext_last_pos > cmd_e + 0.08,
            "expected flow droop boost, got ext_last_pos={} vs cmd_e={}",
            st.ext_last_pos,
            cmd_e
        );

        // Verify exact C^0 continuity across every single emitted `ext_trapq` segment (including retract)!
        RECORDED_SEGS.with(|r| {
            let ext_segs: Vec<K2TrapqSeg> = r
                .borrow()
                .iter()
                .filter(|(tq, _)| *tq == 0x2002)
                .map(|(_, s)| *s)
                .collect();
            assert!(ext_segs.len() >= 5);
            for w in ext_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                let dt = a.move_t;
                let end_x = a.start_x + (a.c1 + (a.c2 + a.c3 * dt) * dt) * dt;
                assert!(
                    (b.start_x - end_x).abs() < 1.0e-11,
                    "ext_trapq discontinuity: {} -> {}",
                    end_x,
                    b.start_x
                );
            }
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_z_height_kinematics_taper_scales_accel_jerk_and_exact_scv() {
        let run_corner_at_z = |z: f64, enable_taper: bool| -> (f64, f64, f64) {
            RECORDED_SEGS.with(|r| r.borrow_mut().clear());
            let eng = k2fast_engine_create();
            let mut cfg = base_test_config();
            cfg.bed_mesh_active = 0;
            cfg.has_z_mesh = 0;
            cfg.trapq_append_segs_fn = (mock_trapq_append_segs as TrapqAppendSegsFn as usize) as u64;
            cfg.max_accel = 30_000.0;
            cfg.max_jerk = 7_500_000.0;
            let scv = 10.0;
            cfg.junction_deviation = (scv * scv * (core::f64::consts::SQRT_2 - 1.0)) / cfg.max_accel;
            cfg.mcr_pseudo_accel = cfg.max_accel;
            k2fast_engine_configure(eng, &cfg);
            k2fast_engine_set_z_taper(
                eng,
                enable_taper as i32,
                50.0,
                350.0,
                0.40,
                0.30,
                0.50,
            );
            let mut st = K2FastSyncState::default();
            st.gm_speed = 300.0;
            st.gm_speed_factor = 1.0 / 60.0;
            st.gm_extrude_factor = 1.0;
            st.gm_absolute_coord = 1;
            st.gm_absolute_extrude = 0;
            st.junction_flush = 10.0;
            st.th_commanded_pos = [50.0, 50.0, z, 0.0];
            st.gm_last_pos = [50.0, 50.0, z, 0.0];
            st.bm_last_pos = [50.0, 50.0, z, 0.0];
            st.th_max_velocity = cfg.max_velocity;
            st.th_max_accel = cfg.max_accel;
            st.th_max_jerk = cfg.max_jerk;
            st.th_junction_deviation = cfg.junction_deviation;
            st.th_mcr_pseudo_accel = cfg.mcr_pseudo_accel;
            k2fast_engine_set_state(eng, &st);

            // 90-degree corner at Z: (50,50) -> (150,50) -> (150,150)
            let gcode = b"G1 X150 Y50 F18000\nG1 X150 Y150 F18000\n";
            let mut res = K2FastBlockResult::default();
            assert_eq!(
                k2fast_engine_process_block(
                    eng,
                    gcode.as_ptr(),
                    gcode.len(),
                    0,
                    0,
                    0.0,
                    1000.0,
                    &mut st,
                    &mut res,
                ),
                0
            );
            let e_ref = unsafe { &*eng };
            let m0 = e_ref.ring[e_ref.ring_idx(0)];
            let m1 = e_ref.ring[e_ref.ring_idx(1)];
            let corner_v = m1.max_start_v2.sqrt();
            k2fast_engine_destroy(eng);
            (m0.accel, m0.jerk, corner_v)
        };

        // Below z_start (Z = 20 mm): identical to untapered (30000, 7.5e6, SCV = 10.0 mm/s)
        let (a_low, j_low, v_low) = run_corner_at_z(20.0, true);
        let (a_off, j_off, v_off) = run_corner_at_z(350.0, false);
        assert!((a_low - 30_000.0).abs() < 1.0e-9);
        assert!((j_low - 7_500_000.0).abs() < 1.0e-6);
        assert!((v_low - 10.0).abs() < 1.0e-6);
        assert!((a_off - a_low).abs() < 1.0e-12 && (j_off - j_low).abs() < 1.0e-12 && (v_off - v_low).abs() < 1.0e-12);

        // Midpoint (Z = 200 mm -> t = 0.5 -> smoothstep u = 0.5):
        // s_a = 0.70, s_j = 0.65, s_scv = 0.75 -> corner_v = 7.5 mm/s
        let (a_mid, j_mid, v_mid) = run_corner_at_z(200.0, true);
        assert!((a_mid - 21_000.0).abs() < 1.0e-6, "a_mid={a_mid}");
        assert!((j_mid - 4_875_000.0).abs() < 1.0e-3, "j_mid={j_mid}");
        assert!((v_mid - 7.5).abs() < 1.0e-6, "v_mid={v_mid}");

        // Top of travel (Z = 350 mm -> u = 1.0): s_a = 0.40, s_j = 0.30, s_scv = 0.50 -> corner_v = 5.0 mm/s
        let (a_top, j_top, v_top) = run_corner_at_z(350.0, true);
        assert!((a_top - 12_000.0).abs() < 1.0e-6, "a_top={a_top}");
        assert!((j_top - 2_250_000.0).abs() < 1.0e-3, "j_top={j_top}");
        assert!((v_top - 5.0).abs() < 1.0e-6, "v_top={v_top}");
    }

    #[test]
    fn test_flow_cap_stats_and_pending_ring_flow_mm() {
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.max_flow = 20.0; // 20 mm^3/s ceiling
        k2fast_engine_configure(eng, &cfg);

        let mut st = K2FastSyncState::default();
        st.gm_speed = 200.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 10.0;
        st.th_commanded_pos = [50.0, 50.0, 0.2, 0.0];
        st.gm_last_pos = [50.0, 50.0, 0.2, 0.0];
        st.bm_last_pos = [50.0, 50.0, 0.2, 0.0];
        k2fast_engine_set_state(eng, &st);

        // Move 1: 100 mm in XY with E=5.0 mm at F12000 (200 mm/s -> E=10 mm/s -> Q=24.05 mm^3/s > 20.0 -> capped!)
        // Move 2: 50 mm in XY with E=1.0 mm at F6000 (100 mm/s -> E=2 mm/s -> Q=4.81 mm^3/s < 20.0 -> uncapped)
        let gcode = b"G1 X150 Y50 E5.0 F12000\nG1 X200 Y50 E1.0 F6000\n";
        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                gcode.as_ptr(),
                gcode.len(),
                0,
                0,
                0.0,
                1000.0,
                &mut st,
                &mut res,
            ),
            0
        );

        let (capped, peak_q) = k2fast_engine_flow_cap_stats(eng);
        assert_eq!(capped, 1);
        assert!((peak_q - 5.0 / 100.0 * 200.0 * cfg.filament_area).abs() < 1.0e-6);

        let (ring_e, ring_t) = k2fast_engine_pending_ring_flow_mm(eng);
        assert!((ring_e - 6.0).abs() < 1.0e-9);
        assert!(ring_t > 0.9);

        k2fast_engine_reset_flow_cap_stats(eng);
        assert_eq!(k2fast_engine_flow_cap_stats(eng), (0, 0.0));
        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_scurve_constant_curvature_g2_g3_arc_coalescing_eliminates_sawtooth() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_segs_fn = (mock_trapq_append_segs as *const () as usize) as u64;
        cfg.xyz_trapq = 0x5555;
        cfg.ext_trapq = 0x6666;
        cfg.limits_max = [360.0, 400.0, 360.0];
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.mm_per_arc_segment = 2.0;
        cfg.arc_max_deviation = 0.01;
        cfg.max_velocity = 500.0;
        cfg.max_accel = 5_000.0;
        cfg.max_jerk = 5_000_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_last_pos = [217.0, 364.5, 10.0, 0.0];
        st.bm_last_pos = st.gm_last_pos;
        st.th_commanded_pos = st.gm_last_pos;
        st.gm_speed = 166.666_666_666_666_66;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 10.0;
        st.th_max_velocity = 500.0;
        st.th_max_accel = 5_000.0;
        st.th_square_corner_velocity = 5.0;
        st.th_min_cruise_ratio = 0.5;
        st.th_max_jerk = 5_000_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Exact `NOZZLE_WIPE` R=4 mm circle pair (`G2 I4 J0 F10000` + linear + `G3 I-4 J0 F10000`)
        let gcode = b"G2 I4 J0 F10000\nG1 X233 Y364.5 F15000\nG3 I-4 J0 F10000\n";
        let mut res = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                gcode.as_ptr(),
                gcode.len(),
                1,
                0,
                0.250,
                1e9,
                &mut st,
                &mut res,
            ),
            0
        );
        let mut fr = K2FastBlockResult::default();
        let flushed = k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut st, &mut fr);
        assert!(flushed >= 90, "expected >= 90 arc chords, got {flushed}");

        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let xyz_segs: Vec<K2TrapqSeg> = all
                .iter()
                .filter(|(tq, _)| *tq == 0x5555)
                .map(|(_, s)| *s)
                .collect();
            // Coalesced circles emit ~1 constant-velocity segment per chord (~110 total)
            // instead of 6 oscillating cubic segments per chord (540+ segments)!
            assert!(
                xyz_segs.len() <= 140,
                "expected coalesced G2/G3 circles to emit <= 140 TrapQ segments, got {}",
                xyz_segs.len()
            );
            let cruise_segs = xyz_segs
                .iter()
                .filter(|s| s.c2 == 0.0 && s.c3 == 0.0)
                .count();
            assert!(
                cruise_segs >= 70,
                "expected smooth constant-velocity (c2=0, c3=0) arc cruise segments, got {cruise_segs}"
            );
            for w in xyz_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                assert!(((a.print_time + a.move_t) - b.print_time).abs() < 1e-11);
                let v_end = a.c1 + (2.0 * a.c2 + 3.0 * a.c3 * a.move_t) * a.move_t;
                assert!(
                    (v_end - b.c1).abs() < 1e-7,
                    "velocity discontinuity: {v_end} -> {}",
                    b.c1
                );
            }
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_flow_droop_preserves_e_continuity_across_mid_ring_m204_and_beta_zero_toggle() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());
        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_segs_fn = (mock_trapq_append_segs as *const () as usize) as u64;
        cfg.xyz_trapq = 0x7777;
        cfg.ext_trapq = 0x8888;
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.max_jerk = 7_500_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);
        assert_eq!(k2fast_engine_set_flow_droop(eng, 0.000101), 0);

        let mut st = K2FastSyncState::default();
        st.th_commanded_pos = [150.0, 170.0, 0.4, 280.0];
        st.gm_last_pos = st.th_commanded_pos;
        st.bm_last_pos = st.th_commanded_pos;
        st.ext_last_pos = 280.0;
        st.gm_speed = 200.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 10.0;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 2000.0;
        st.th_square_corner_velocity = 10.0;
        st.th_max_jerk = 7_500_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        let mut res = K2FastBlockResult::default();
        // 1. Flush initial extrusion move so `droop_e_accum > 0`
        let p1 = [190.0, 170.0, 0.4, 283.0];
        assert_eq!(k2fast_engine_push_gcode_move(eng, p1.as_ptr(), 200.0, 0.250, &mut st, &mut res), 0);
        assert!(k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut st, &mut res) > 0);
        assert!(st.ext_last_pos > 283.005);

        // 2. Queue multiple un-flushed Layer-1 moves (`ring_len > 0`), then simulate `M204 S500` +
        //    `SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=9` (`get_state` -> `set_state` mid-ring!)
        st.junction_flush = 10.0;
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);
        let p2 = [190.0, 185.0, 0.4, 284.5];
        let p3 = [170.0, 185.0, 0.4, 286.2];
        assert_eq!(k2fast_engine_push_gcode_move(eng, p2.as_ptr(), 60.0, 1.0, &mut st, &mut res), 0);
        assert_eq!(k2fast_engine_push_gcode_move(eng, p3.as_ptr(), 60.0, 1.0, &mut st, &mut res), 0);
        assert_eq!(k2fast_engine_queue_len(eng), 2);

        let mut cur = K2FastSyncState::default();
        k2fast_engine_get_state(eng, &mut cur);
        cur.th_max_accel = 500.0;
        cur.th_square_corner_velocity = 9.0;
        recalc_junction_deviation(&mut cur);
        assert_eq!(k2fast_engine_set_state(eng, &cur), 0);

        let p4 = [170.0, 171.0, 0.4, 287.8];
        assert_eq!(k2fast_engine_push_gcode_move(eng, p4.as_ptr(), 40.0, 1.0, &mut st, &mut res), 0);
        assert!(k2fast_engine_flush_to_trapq(eng, 0, 1.0, &mut st, &mut res) > 0);

        // 3. Toggle `SET_FLOW_DROOP BETA=0` without `set_position` and emit one more extrusion move
        assert_eq!(k2fast_engine_set_flow_droop(eng, 0.0), 0);
        st.junction_flush = 10.0;
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);
        let p5 = [160.0, 171.0, 0.4, 288.8];
        assert_eq!(k2fast_engine_push_gcode_move(eng, p5.as_ptr(), 40.0, 2.5, &mut st, &mut res), 0);
        assert!(k2fast_engine_flush_to_trapq(eng, 0, 2.5, &mut st, &mut res) > 0);

        // Verify strict C0 position continuity across EVERY emitted `ext_trapq` segment (`0` jumps!)
        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let e_segs: Vec<K2TrapqSeg> = all
                .iter()
                .filter(|(tq, _)| *tq == 0x8888)
                .map(|(_, s)| *s)
                .collect();
            assert!(e_segs.len() >= 5);
            for w in e_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                let dt = a.move_t;
                let a_end_e = a.start_x + (a.c1 + (a.c2 + a.c3 * dt) * dt) * dt * a.axes_r_x;
                assert!(
                    (a_end_e - b.start_x).abs() < 1.0e-10,
                    "ext_trapq E position jump across segment boundary: {a_end_e} -> {}",
                    b.start_x
                );
                let a_end_ex = a.start_z + (a.c1 + (a.c2 + a.c3 * dt) * dt) * dt * a.axes_r_z;
                assert!(
                    (a_end_ex - b.start_z).abs() < 1.0e-10,
                    "ext_trapq E_X position jump across segment boundary: {a_end_ex} -> {}",
                    b.start_z
                );
            }
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_ext_trapq_directional_xy_extrusion_split_conserves_mass_and_continuity() {
        RECORDED_SEGS.with(|r| r.borrow_mut().clear());

        let eng = k2fast_engine_create();
        let mut cfg = base_test_config();
        cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
        cfg.xyz_trapq = 0x1111;
        cfg.ext_trapq = 0x9999;
        cfg.bed_mesh_active = 0;
        cfg.has_z_mesh = 0;
        cfg.max_jerk = 3_000_000.0;
        assert_eq!(k2fast_engine_configure(eng, &cfg), 0);

        let mut st = K2FastSyncState::default();
        st.gm_speed = 150.0;
        st.gm_speed_factor = 1.0 / 60.0;
        st.gm_extrude_factor = 1.0;
        st.gm_absolute_coord = 1;
        st.gm_absolute_extrude = 0;
        st.junction_flush = 10.0;
        st.th_max_velocity = 800.0;
        st.th_max_accel = 5000.0;
        st.th_square_corner_velocity = 8.0;
        st.th_max_jerk = 3_000_000.0;
        recalc_junction_deviation(&mut st);
        st.special_queuing_state_active = 1;
        assert_eq!(k2fast_engine_set_state(eng, &st), 0);

        // Pure +X (E=2.0 -> dE_X=2.0), pure +Y (E=3.0 -> dE_X=0.0), 45-deg diagonal (E=4.0 -> dE_X=2.0), pure E retract (E=-1.0 -> dE_X=-0.5)
        let gcode = b"G1 X40.0 Y0.0 E2.0 F9000\nG1 X40.0 Y40.0 E3.0 F9000\nG1 X80.0 Y80.0 E4.0 F9000\nG1 E-1.0 F2400\n";
        let mut br = K2FastBlockResult::default();
        assert_eq!(
            k2fast_engine_process_block(
                eng,
                gcode.as_ptr(),
                gcode.len(),
                0,
                0,
                0.250,
                -1.0,
                &mut st,
                &mut br
            ),
            0
        );
        let mut fr = K2FastBlockResult::default();
        assert!(k2fast_engine_flush_to_trapq(eng, 0, 0.250, &mut st, &mut fr) > 0);

        RECORDED_SEGS.with(|r| {
            let all = r.borrow();
            let e_segs: Vec<K2TrapqSeg> = all
                .iter()
                .filter(|(tq, _)| *tq == 0x9999)
                .map(|(_, s)| *s)
                .collect();
            assert!(e_segs.len() >= 4, "got {} e_segs", e_segs.len());
            for w in e_segs.windows(2) {
                let a = &w[0];
                let b = &w[1];
                let da = (a.c1 + (a.c2 + a.c3 * a.move_t) * a.move_t) * a.move_t;
                assert!((a.start_x + a.axes_r_x * da - b.start_x).abs() < 1.0e-10);
                assert!((a.start_z + a.axes_r_z * da - b.start_z).abs() < 1.0e-10);
            }
            let last = e_segs.last().unwrap();
            let d_last = (last.c1 + (last.c2 + last.c3 * last.move_t) * last.move_t) * last.move_t;
            let total_e = last.start_x + last.axes_r_x * d_last;
            let total_ex = last.start_z + last.axes_r_z * d_last;
            // Net E = 2 + 3 + 4 - 1 = 8.0 mm; Net E_X = 2.0 + 0.0 + 2.0 - 0.5 = 3.5 mm!
            assert!((total_e - 8.0).abs() < 1.0e-9, "total_e={total_e}");
            assert!((total_ex - 3.5).abs() < 1.0e-9, "total_ex={total_ex}");
        });

        k2fast_engine_destroy(eng);
    }

    #[test]
    fn test_corexy_foc_voltage_ellipse_and_diamond_orth_boost_envelope() {
        let run_stroke = |enable_foc: bool, gx: f64, gy: f64, req_f_mm_min: f64| -> (f64, u64) {
            RECORDED_SEGS.with(|r| r.borrow_mut().clear());
            let eng = k2fast_engine_create();
            let mut cfg = base_test_config();
            cfg.trapq_append_segs_fn = mock_trapq_append_segs as *const () as usize as u64;
            cfg.xyz_trapq = 0x1111;
            cfg.bed_mesh_active = 0;
            cfg.has_z_mesh = 0;
            cfg.max_velocity = 1200.0;
            cfg.max_accel = 20_000.0;
            cfg.max_jerk = 4_000_000.0;
            assert_eq!(k2fast_engine_configure(eng, &cfg), 0);
            assert_eq!(
                k2fast_engine_set_foc_envelope(
                    eng,
                    if enable_foc { 1 } else { 0 },
                    24.5,
                    0.85,
                    1.4142,
                    0.76,
                ),
                0
            );

            let mut st = K2FastSyncState::default();
            st.gm_speed = req_f_mm_min / 60.0;
            st.gm_speed_factor = 1.0 / 60.0;
            st.gm_extrude_factor = 1.0;
            st.gm_absolute_coord = 1;
            st.junction_flush = 10.0;
            st.th_max_velocity = 1200.0;
            st.th_max_accel = 20_000.0;
            st.th_square_corner_velocity = 10.0;
            st.th_max_jerk = 4_000_000.0;
            recalc_junction_deviation(&mut st);
            st.special_queuing_state_active = 1;
            assert_eq!(k2fast_engine_set_state(eng, &st), 0);

            let line = alloc::format!("G1 X{gx:.3} Y{gy:.3} F{req_f_mm_min:.0}\n");
            let mut br = K2FastBlockResult::default();
            assert_eq!(
                k2fast_engine_process_block(
                    eng,
                    line.as_ptr(),
                    line.len(),
                    0,
                    0,
                    0.100,
                    -1.0,
                    &mut st,
                    &mut br,
                ),
                0
            );
            let mut fr = K2FastBlockResult::default();
            assert!(k2fast_engine_flush_to_trapq(eng, 0, 0.100, &mut st, &mut fr) > 0);
            let (_, tapered, _) = k2fast_engine_foc_envelope_stats(eng);
            let total_t: f64 = RECORDED_SEGS.with(|r| {
                r.borrow()
                    .iter()
                    .filter(|(tq, _)| *tq == 0x1111)
                    .map(|(_, s)| s.move_t)
                    .sum()
            });
            k2fast_engine_destroy(eng);
            (total_t, tapered)
        };

        // 1. `40 mm` (`400 mm/s`) orthogonal pure-X stroke vs `40 mm` `45°` diagonal stroke:
        //    With CoreXY diamond boost (`1.4142x`), pure X shares torque across Motors A & B and finishes faster!
        let (t_orth_off, _) = run_stroke(false, 40.0, 0.0, 24_000.0);
        let (t_orth_on, tap_orth) = run_stroke(true, 40.0, 0.0, 24_000.0);
        let (t_diag_on, _) = run_stroke(true, 28.284, 28.284, 24_000.0);
        assert_eq!(tap_orth, 0);
        assert!(
            t_orth_on + 0.004 < t_orth_off && t_orth_on + 0.004 < t_diag_on,
            "expected CoreXY orthogonal diamond thrust speedup: orth_on={t_orth_on:.4}s vs off={t_orth_off:.4}s diag={t_diag_on:.4}s"
        );

        // 2. High-speed `950 mm/s` `45°` diagonal travel (`1,343 mm/s` single-belt!) triggers `24 V` voltage-ellipse taper
        let (t_hi_off, _) = run_stroke(false, 120.0, 120.0, 57_000.0);
        let (t_hi_on, tap_hi) = run_stroke(true, 120.0, 120.0, 57_000.0);
        assert!(tap_hi >= 1, "expected voltage-ellipse taper counter > 0");
        assert!(
            t_hi_on > t_hi_off + 0.005,
            "expected voltage-ellipse envelope to pace 950mm/s diagonal safely: on={t_hi_on:.4}s off={t_hi_off:.4}s"
        );
    }
}
