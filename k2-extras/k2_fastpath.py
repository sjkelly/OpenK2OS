# Consolidated zero-Python real-time print-motion, arc, bed-mesh, G-code block
# streamer, lookahead & direct C `trapq_append` engine for Klipper on Creality
# K2 / K2 Plus (`CPU1`).
#
# Copyright (C) 2026  K2-OpenKlipper contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
import os

try:
    import cffi
except ImportError:
    cffi = None

K2FAST_ABI_EXPECTED = 4

K2FAST_CMD_G0 = 0
K2FAST_CMD_G1 = 1
K2FAST_CMD_G2 = 2
K2FAST_CMD_G3 = 3

K2FAST_MASK_X = 1 << 0
K2FAST_MASK_Y = 1 << 1
K2FAST_MASK_Z = 1 << 2
K2FAST_MASK_E = 1 << 3
K2FAST_MASK_F = 1 << 4
K2FAST_MASK_I = 1 << 5
K2FAST_MASK_J = 1 << 6
K2FAST_MASK_K = 1 << 7
K2FAST_MASK_R = 1 << 8
K2FAST_MASK_P = 1 << 9

K2FAST_STOP_BLOCK_DONE = 0
K2FAST_STOP_BUFFER_FULL = 1
K2FAST_STOP_FALLBACK_LINE = 2
K2FAST_STOP_CALLBACKS_FULL = 3

K2FAST_MODAL_G90 = 1 << 0
K2FAST_MODAL_G91 = 1 << 1
K2FAST_MODAL_M82 = 1 << 2
K2FAST_MODAL_M83 = 1 << 3
K2FAST_MODAL_G92 = 1 << 4
K2FAST_MODAL_G21 = 1 << 5
K2FAST_MODAL_G17_19 = 1 << 6
K2FAST_MODAL_M204 = 1 << 7
K2FAST_MODAL_SET_VELOCITY_LIMIT = 1 << 8
K2FAST_MODAL_EXCLUDE_OBJECT = 1 << 9
K2FAST_MODAL_ALL = 0x3FF

K2FAST_VEL_UPDATED_M204 = 1 << 0
K2FAST_VEL_UPDATED_SVL = 1 << 1
K2FAST_VEL_UPDATED_JERK = 1 << 2

K2FAST_MAX_EMITTED_CBS = 32
_SD_BLOCK_BYTES = 32768

_MASK_XYZEF = (
    K2FAST_MASK_X | K2FAST_MASK_Y | K2FAST_MASK_Z | K2FAST_MASK_E | K2FAST_MASK_F
)
_MASK_ARC_ALLOWED = (
    _MASK_XYZEF | K2FAST_MASK_I | K2FAST_MASK_J | K2FAST_MASK_K
)

_PLANE_FROM_AXES = {
    (0, 1, 2): 0,  # ARC_PLANE_X_Y
    (0, 2, 1): 1,  # ARC_PLANE_X_Z
    (1, 2, 0): 2,  # ARC_PLANE_Y_Z
}

_STD_AXIS_MAP = {"X": 0, "Y": 1, "Z": 2, "E": 3}

_CDEF = """
typedef struct {
    uint32_t cmd;
    uint32_t mask;
    double x;
    double y;
    double z;
    double e;
    double f;
    double i;
    double j;
    double k;
    double r;
    double p;
} K2FastGcodeLine;

typedef struct {
    double axes_r[4];
    double move_d;
    double accel;
    double junction_deviation;
    double max_start_v2;
    double max_cruise_v2;
    double delta_v2;
    double next_junction_v2;
    double max_mcr_start_v2;
    double mcr_delta_v2;
    double start_v;
    double cruise_v;
    double end_v;
    double accel_t;
    double cruise_t;
    double decel_t;
    uint32_t is_kinematic_move;
    uint32_t need_calc_junction;
} K2FastMove;

typedef struct K2FastEngine K2FastEngine;

typedef struct {
    uint64_t trapq_append_fn;
    uint64_t trapq_append_segs_fn;
    uint64_t xyz_trapq;
    uint64_t ext_trapq;

    double max_velocity;
    double max_accel;
    double max_jerk;
    double junction_deviation;
    double mcr_pseudo_accel;
    double max_z_velocity;
    double max_z_accel;
    double limits_min[3];
    double limits_max[3];
    double silent_accel_cap;

    double max_e_velocity;
    double max_e_accel;
    double max_e_dist;
    double max_extrude_ratio;
    double nozzle_diameter;
    double filament_area;
    double instant_corner_v;
    double max_flow;

    double mm_per_arc_segment;
    double arc_max_deviation;

    double mesh_x_min;
    double mesh_x_dist;
    double mesh_y_min;
    double mesh_y_dist;
    double mesh_offset_x;
    double mesh_offset_y;
    double fade_start;
    double fade_end;
    double fade_dist;
    double fade_target;
    double tool_offset;
    double splitter_fade_offset;
    double move_check_distance;
    double split_delta_z;

    uint32_t has_extruder;
    uint32_t can_extrude;
    uint32_t enable_pa_extrude_only;
    uint32_t arc_enabled;
    uint32_t bed_mesh_active;
    uint32_t has_z_mesh;
    uint32_t modal_fast_mask;
    uint32_t eo_transform_active;
} K2FastEngineConfig;

typedef struct {
    double gm_last_pos[4];
    double gm_base_pos[4];
    double gm_speed;
    double gm_speed_factor;
    double gm_extrude_factor;
    double bm_last_pos[4];
    double th_commanded_pos[4];
    double ext_last_pos;
    double print_time;
    double junction_flush;
    double fade_completed_z;

    double th_max_velocity;
    double th_max_accel;
    double th_square_corner_velocity;
    double th_min_cruise_ratio;
    double th_max_jerk;
    double th_junction_deviation;
    double th_mcr_pseudo_accel;

    double eo_offset[4];
    double eo_last_pos[4];
    double eo_last_pos_extruded[4];
    double eo_last_pos_excluded[4];
    double eo_max_pos_extruded;
    double eo_max_pos_excluded;
    double eo_extruder_adj;
    double eo_last_speed;

    uint32_t gm_absolute_coord;
    uint32_t gm_absolute_extrude;
    int32_t arc_plane;
    uint32_t bm_log_fade_complete;
    uint32_t fade_completed_now;
    uint32_t special_queuing_state_active;
    uint32_t did_prime_transition;
    uint32_t did_sync_print_time;

    int32_t eo_current_object_idx;
    uint32_t eo_initial_extrusion_moves;
    uint32_t eo_in_excluded_region;
    uint32_t eo_was_excluded_at_start;
    uint32_t eo_did_update_current;
    uint32_t eo_has_last_speed;
    uint32_t did_update_velocity_limits;
    uint32_t _pad;
} K2FastSyncState;

typedef struct {
    uint64_t consumed_bytes;
    double emitted_cb_times[32];
    uint32_t emitted_cb_ids[32];
    uint32_t stop_reason;
    uint32_t lines_processed;
    uint32_t g1_moves;
    uint32_t arc_segments;
    uint32_t mesh_splits;
    uint32_t lookahead_flushes;
    uint32_t trapq_moves_emitted;
    uint32_t did_emit_trapq;
    uint32_t emitted_cb_count;
    uint32_t overflow_cb_count;
    uint32_t velocity_limit_updates;
    uint32_t eo_markers;
    uint32_t excluded_moves;
    uint32_t _pad;
} K2FastBlockResult;

uint32_t k2fast_abi_version(void);

int32_t k2fast_mesh_interpolate_lagrange(
    const double *probed,
    size_t px_cnt,
    size_t py_cnt,
    size_t x_mult,
    size_t y_mult,
    double mesh_x_min,
    double mesh_x_dist,
    double mesh_y_min,
    double mesh_y_dist,
    double *out_grid,
    size_t out_len
);

int32_t k2fast_mesh_interpolate_bicubic(
    const double *probed,
    size_t px_cnt,
    size_t py_cnt,
    size_t x_mult,
    size_t y_mult,
    double mesh_x_min,
    double mesh_x_dist,
    double mesh_y_min,
    double mesh_y_dist,
    double tension,
    double *out_grid,
    size_t out_len
);

double k2fast_mesh_calc_z(
    const double *mesh_grid,
    size_t mesh_x_cnt,
    size_t mesh_y_cnt,
    double mesh_x_min,
    double mesh_x_dist,
    double mesh_y_min,
    double mesh_y_dist,
    double offset_x,
    double offset_y,
    double x,
    double y
);

int32_t k2fast_mesh_split_move(
    const double *mesh_grid,
    size_t mesh_x_cnt,
    size_t mesh_y_cnt,
    double mesh_x_min,
    double mesh_x_dist,
    double mesh_y_min,
    double mesh_y_dist,
    double offset_x,
    double offset_y,
    double fade_target,
    double z_factor,
    double move_check_distance,
    double split_delta_z,
    const double *prev_pos,
    const double *next_pos,
    size_t n_axes,
    double *out_pts,
    size_t out_max_pts
);

int32_t k2fast_plan_arc(
    const double *current_pos,
    const double *target_pos,
    const double *offset,
    int32_t plane,
    int32_t clockwise,
    int32_t p_turns,
    int32_t has_e,
    double as_e,
    int32_t absolute_extrude,
    double resolution,
    double max_deviation,
    double *out_xyze,
    size_t out_max_segs,
    int32_t *out_has_e_move
);

int32_t k2fast_parse_gcode_line(
    const uint8_t *line_ptr,
    size_t line_len,
    K2FastGcodeLine *out
);

int32_t k2fast_calc_junction(
    const K2FastMove *prev,
    K2FastMove *curr,
    const double *prev_extra_r,
    const double *curr_extra_r,
    const double *extra_icv,
    size_t n_extra
);

int32_t k2fast_lookahead_flush(
    K2FastMove *moves_ptr,
    size_t n_moves,
    int32_t lazy,
    double extruder_icv
);

int32_t k2fast_lookahead_flush_f64(
    double *buf_ptr,
    size_t n_moves,
    int32_t lazy,
    double extruder_icv
);

K2FastEngine *k2fast_engine_create(void);
void k2fast_engine_destroy(K2FastEngine *engine);
int32_t k2fast_engine_configure(
    K2FastEngine *engine,
    const K2FastEngineConfig *cfg
);
int32_t k2fast_engine_set_mesh(
    K2FastEngine *engine,
    const double *grid_ptr,
    size_t x_cnt,
    size_t y_cnt
);
int32_t k2fast_engine_set_objects(
    K2FastEngine *engine,
    const uint8_t *names_blob,
    size_t names_blob_len,
    const uint32_t *name_offsets,
    const uint32_t *name_lens,
    const uint8_t *excluded_flags,
    size_t n_objects
);
int32_t k2fast_engine_set_state(
    K2FastEngine *engine,
    const K2FastSyncState *state
);
int32_t k2fast_engine_get_state(
    const K2FastEngine *engine,
    K2FastSyncState *out_state
);
size_t k2fast_engine_queue_len(const K2FastEngine *engine);
void k2fast_engine_reset_queue(K2FastEngine *engine);
void k2fast_engine_set_flush_time(K2FastEngine *engine, double flush_time);
void k2fast_engine_limit_last_junction_speed(K2FastEngine *engine, double speed);
uint32_t k2fast_engine_attach_callback(
    K2FastEngine *engine,
    uint32_t proposed_cb_slot
);
size_t k2fast_engine_drain_overflow_cbs(
    K2FastEngine *engine,
    uint32_t *out_ids,
    double *out_times,
    size_t max_count
);
int32_t k2fast_engine_flush_to_trapq(
    K2FastEngine *engine,
    int32_t lazy,
    double prime_min_print_time,
    K2FastSyncState *out_state,
    K2FastBlockResult *out_result
);
int32_t k2fast_engine_push_toolhead_move(
    K2FastEngine *engine,
    const double *newpos_ptr,
    double speed,
    double prime_min_print_time,
    K2FastSyncState *out_state,
    K2FastBlockResult *out_result
);
int32_t k2fast_engine_process_block(
    K2FastEngine *engine,
    const uint8_t *block_ptr,
    size_t block_len,
    int32_t require_newline,
    int32_t debug_comments,
    double prime_min_print_time,
    double pause_print_time,
    K2FastSyncState *out_state,
    K2FastBlockResult *out_result
);
int32_t k2fast_engine_set_flow_droop(K2FastEngine *engine, double beta);
double k2fast_engine_get_flow_droop(const K2FastEngine *engine);
int32_t k2fast_engine_set_z_taper(
    K2FastEngine *engine,
    int32_t enabled,
    double start_z,
    double end_z,
    double min_accel_scale,
    double min_jerk_scale,
    double min_scv_scale
);
"""

_FFI = None
_LIB = None
_LIB_PATH = None
_LOAD_ATTEMPTED = False
_ACTIVE_FASTPATH = None


def _candidate_lib_paths():
    env_path = os.environ.get("K2FAST_LIB")
    if env_path:
        return [env_path]

    here = os.path.dirname(os.path.abspath(__file__))
    parent1 = os.path.dirname(here)
    parent2 = os.path.dirname(parent1)
    cwd = os.getcwd()

    candidates = [
        "/opt/k2-openklipper/k2fast/libk2fast.so",
        os.path.join(parent2, "k2fast", "libk2fast.so"),
        os.path.join(parent1, "k2fast", "libk2fast.so"),
        os.path.join(here, "libk2fast.so"),
        os.path.join(parent1, "target", "release", "libk2fast.so"),
        os.path.join(parent1, "target", "debug", "libk2fast.so"),
        os.path.join(parent2, "target", "release", "libk2fast.so"),
        os.path.join(parent2, "target", "debug", "libk2fast.so"),
        os.path.join(cwd, "target", "release", "libk2fast.so"),
        os.path.join(cwd, "target", "debug", "libk2fast.so"),
    ]
    seen = set()
    unique = []
    for path in candidates:
        norm = os.path.abspath(path)
        if norm not in seen:
            seen.add(norm)
            unique.append(path)
    return unique


def load_native(force_reload=False):
    """Attempt to dlopen `libk2fast.so` via CFFI. Graceful no-op on failure."""
    global _FFI, _LIB, _LIB_PATH, _LOAD_ATTEMPTED
    if _LOAD_ATTEMPTED and not force_reload:
        return _FFI, _LIB, _LIB_PATH

    _LOAD_ATTEMPTED = True
    _FFI = None
    _LIB = None
    _LIB_PATH = None

    if os.environ.get("OKL_DISABLE_K2FAST") == "1":
        logging.info("k2_fastpath: disabled via OKL_DISABLE_K2FAST=1")
        return None, None, None

    if cffi is None:
        logging.info("k2_fastpath: python cffi not available; using fallback")
        return None, None, None

    ffi = cffi.FFI()
    ffi.cdef(_CDEF)

    for candidate in _candidate_lib_paths():
        if not os.path.isfile(candidate):
            continue
        try:
            lib = ffi.dlopen(candidate)
            ver = int(lib.k2fast_abi_version())
            if ver != K2FAST_ABI_EXPECTED:
                logging.warning(
                    "k2_fastpath: ABI mismatch in %s (got %d, expected %d)",
                    candidate,
                    ver,
                    K2FAST_ABI_EXPECTED,
                )
                continue
            _FFI = ffi
            _LIB = lib
            _LIB_PATH = os.path.abspath(candidate)
            logging.info("k2_fastpath: loaded native %s (ABI v%d)", _LIB_PATH, ver)
            return _FFI, _LIB, _LIB_PATH
        except Exception as exc:
            logging.debug("k2_fastpath: skipping %s (%s)", candidate, exc)

    logging.info("k2_fastpath: libk2fast.so not found; using pure-Python Klipper")
    return None, None, None


def is_native_loaded():
    _, lib, _ = load_native()
    return lib is not None


def get_native_lib_path():
    _, _, path = load_native()
    return path


# ---------------------------------------------------------------------------
# Public Python Wrappers for C-ABI Entrypoints
# ---------------------------------------------------------------------------

def _require_native():
    ffi, lib, _ = load_native()
    if lib is None:
        raise RuntimeError("libk2fast.so is not loaded")
    return ffi, lib


def _flatten_2d_to_cdata(ffi, matrix):
    rows = len(matrix)
    cols = len(matrix[0]) if rows else 0
    flat = [val for row in matrix for val in row]
    buf = ffi.new("double[]", flat)
    return buf, cols, rows


def mesh_interpolate_lagrange(
    probed_matrix,
    x_mult,
    y_mult,
    mesh_x_min,
    mesh_x_dist,
    mesh_y_min,
    mesh_y_dist,
    return_cdata=False,
):
    ffi, lib = _require_native()
    probed_c, px_cnt, py_cnt = _flatten_2d_to_cdata(ffi, probed_matrix)
    mx = (px_cnt - 1) * x_mult + 1
    my = (py_cnt - 1) * y_mult + 1
    total = mx * my
    out_c = ffi.new("double[]", total)
    rc = lib.k2fast_mesh_interpolate_lagrange(
        probed_c,
        px_cnt,
        py_cnt,
        x_mult,
        y_mult,
        mesh_x_min,
        mesh_x_dist,
        mesh_y_min,
        mesh_y_dist,
        out_c,
        total,
    )
    if rc != 0:
        raise ValueError("k2fast_mesh_interpolate_lagrange failed (rc=%d)" % (rc,))
    flat = ffi.unpack(out_c, total)
    rows = [flat[r * mx : (r + 1) * mx] for r in range(my)]
    if return_cdata:
        return rows, out_c
    return rows


def mesh_interpolate_bicubic(
    probed_matrix,
    x_mult,
    y_mult,
    mesh_x_min,
    mesh_x_dist,
    mesh_y_min,
    mesh_y_dist,
    tension,
    return_cdata=False,
):
    ffi, lib = _require_native()
    probed_c, px_cnt, py_cnt = _flatten_2d_to_cdata(ffi, probed_matrix)
    mx = (px_cnt - 1) * x_mult + 1
    my = (py_cnt - 1) * y_mult + 1
    total = mx * my
    out_c = ffi.new("double[]", total)
    rc = lib.k2fast_mesh_interpolate_bicubic(
        probed_c,
        px_cnt,
        py_cnt,
        x_mult,
        y_mult,
        mesh_x_min,
        mesh_x_dist,
        mesh_y_min,
        mesh_y_dist,
        tension,
        out_c,
        total,
    )
    if rc != 0:
        raise ValueError("k2fast_mesh_interpolate_bicubic failed (rc=%d)" % (rc,))
    flat = ffi.unpack(out_c, total)
    rows = [flat[r * mx : (r + 1) * mx] for r in range(my)]
    if return_cdata:
        return rows, out_c
    return rows


def _as_flat_grid_cdata(ffi, grid_or_cdata):
    if isinstance(grid_or_cdata, list):
        if grid_or_cdata and isinstance(grid_or_cdata[0], (list, tuple)):
            flat = [v for row in grid_or_cdata for v in row]
        else:
            flat = grid_or_cdata
        return ffi.new("double[]", flat)
    return grid_or_cdata


def mesh_calc_z(
    mesh_grid,
    mesh_x_cnt,
    mesh_y_cnt,
    mesh_x_min,
    mesh_x_dist,
    mesh_y_min,
    mesh_y_dist,
    offset_x,
    offset_y,
    x,
    y,
):
    ffi, lib = _require_native()
    grid_c = _as_flat_grid_cdata(ffi, mesh_grid)
    return float(
        lib.k2fast_mesh_calc_z(
            grid_c,
            mesh_x_cnt,
            mesh_y_cnt,
            mesh_x_min,
            mesh_x_dist,
            mesh_y_min,
            mesh_y_dist,
            offset_x,
            offset_y,
            x,
            y,
        )
    )


def mesh_split_move(
    mesh_grid,
    mesh_x_cnt,
    mesh_y_cnt,
    mesh_x_min,
    mesh_x_dist,
    mesh_y_min,
    mesh_y_dist,
    offset_x,
    offset_y,
    fade_target,
    z_factor,
    move_check_distance,
    split_delta_z,
    prev_pos,
    next_pos,
):
    ffi, lib = _require_native()
    grid_c = _as_flat_grid_cdata(ffi, mesh_grid)
    n_axes = len(next_pos)
    prev_c = ffi.new("double[]", list(prev_pos))
    next_c = ffi.new("double[]", list(next_pos))
    cap = 64
    out_c = ffi.new("double[]", cap * n_axes)
    n_pts = int(
        lib.k2fast_mesh_split_move(
            grid_c,
            mesh_x_cnt,
            mesh_y_cnt,
            mesh_x_min,
            mesh_x_dist,
            mesh_y_min,
            mesh_y_dist,
            offset_x,
            offset_y,
            fade_target,
            z_factor,
            move_check_distance,
            split_delta_z,
            prev_c,
            next_c,
            n_axes,
            out_c,
            cap,
        )
    )
    if n_pts < 0:
        raise ValueError("k2fast_mesh_split_move failed (rc=%d)" % (n_pts,))
    if n_pts > cap:
        cap = n_pts
        out_c = ffi.new("double[]", cap * n_axes)
        n_pts = int(
            lib.k2fast_mesh_split_move(
                grid_c,
                mesh_x_cnt,
                mesh_y_cnt,
                mesh_x_min,
                mesh_x_dist,
                mesh_y_min,
                mesh_y_dist,
                offset_x,
                offset_y,
                fade_target,
                z_factor,
                move_check_distance,
                split_delta_z,
                prev_c,
                next_c,
                n_axes,
                out_c,
                cap,
            )
        )
    flat = ffi.unpack(out_c, n_pts * n_axes)
    return [flat[i * n_axes : (i + 1) * n_axes] for i in range(n_pts)]


def plan_arc(
    current_pos,
    target_pos,
    offset,
    plane=0,
    clockwise=False,
    resolution=1.0,
    max_deviation=0.0,
    as_e=None,
    absolute_extrude=False,
    p_turns=1,
):
    ffi, lib = _require_native()
    cur_c = ffi.new("double[4]", list(current_pos[:4]))
    tgt_c = ffi.new("double[3]", list(target_pos[:3]))
    ofs_c = ffi.new("double[2]", [offset[0], offset[1]])
    has_e = 1 if as_e is not None else 0
    e_val = float(as_e) if as_e is not None else 0.0
    has_e_move_c = ffi.new("int32_t *")
    cap = 256
    out_c = ffi.new("double[]", cap * 4)
    n_segs = int(
        lib.k2fast_plan_arc(
            cur_c,
            tgt_c,
            ofs_c,
            int(plane),
            1 if clockwise else 0,
            int(p_turns),
            has_e,
            e_val,
            1 if absolute_extrude else 0,
            float(resolution),
            float(max_deviation),
            out_c,
            cap,
            has_e_move_c,
        )
    )
    if n_segs < 0:
        raise ValueError("k2fast_plan_arc failed (rc=%d)" % (n_segs,))
    if n_segs > cap:
        cap = n_segs
        out_c = ffi.new("double[]", cap * 4)
        n_segs = int(
            lib.k2fast_plan_arc(
                cur_c,
                tgt_c,
                ofs_c,
                int(plane),
                1 if clockwise else 0,
                int(p_turns),
                has_e,
                e_val,
                1 if absolute_extrude else 0,
                float(resolution),
                float(max_deviation),
                out_c,
                cap,
                has_e_move_c,
            )
        )
    flat = ffi.unpack(out_c, n_segs * 4)
    segs = [
        (flat[i * 4], flat[i * 4 + 1], flat[i * 4 + 2], flat[i * 4 + 3])
        for i in range(n_segs)
    ]
    return segs, bool(has_e_move_c[0])


def parse_gcode_line(line):
    ffi, lib = _require_native()
    if isinstance(line, str):
        raw = line.encode("utf-8", "surrogateescape")
    else:
        raw = bytes(line)
    out = ffi.new("K2FastGcodeLine *")
    rc = int(lib.k2fast_parse_gcode_line(raw, len(raw), out))
    if rc != 1:
        return None
    mask = int(out.mask)
    cmd_names = ("G0", "G1", "G2", "G3")
    res = {"cmd": cmd_names[int(out.cmd)], "cmd_id": int(out.cmd), "mask": mask}
    for bit, key, attr in (
        (K2FAST_MASK_X, "X", "x"),
        (K2FAST_MASK_Y, "Y", "y"),
        (K2FAST_MASK_Z, "Z", "z"),
        (K2FAST_MASK_E, "E", "e"),
        (K2FAST_MASK_F, "F", "f"),
        (K2FAST_MASK_I, "I", "i"),
        (K2FAST_MASK_J, "J", "j"),
        (K2FAST_MASK_K, "K", "k"),
        (K2FAST_MASK_R, "R", "r"),
        (K2FAST_MASK_P, "P", "p"),
    ):
        if mask & bit:
            res[key] = float(getattr(out, attr))
    return res


def _move_to_c(cm, move):
    ar = move.axes_r
    cm.axes_r[0] = ar[0]
    cm.axes_r[1] = ar[1]
    cm.axes_r[2] = ar[2]
    cm.axes_r[3] = ar[3] if len(ar) > 3 else 0.0
    cm.move_d = move.move_d
    cm.accel = move.accel
    cm.junction_deviation = move.junction_deviation
    cm.max_start_v2 = move.max_start_v2
    cm.max_cruise_v2 = move.max_cruise_v2
    cm.delta_v2 = move.delta_v2
    cm.next_junction_v2 = move.next_junction_v2
    cm.max_mcr_start_v2 = move.max_mcr_start_v2
    cm.mcr_delta_v2 = move.mcr_delta_v2
    cm.is_kinematic_move = 1 if move.is_kinematic_move else 0
    cm.need_calc_junction = 0


def calc_junction(prev_move, move, extra_axes=None):
    ffi, lib = _require_native()
    if extra_axes is None:
        extra_axes = move.toolhead.extra_axes
    prev_c = ffi.new("K2FastMove *")
    curr_c = ffi.new("K2FastMove *")
    _move_to_c(prev_c, prev_move)
    _move_to_c(curr_c, move)
    n_extra = len(extra_axes)
    icv_list = [float(getattr(ea, "instant_corner_v", -1.0)) for ea in extra_axes]
    icv_c = ffi.new("double[]", icv_list) if n_extra else ffi.NULL
    if n_extra <= 1:
        pr_c = ffi.NULL
        cr_c = ffi.NULL
    else:
        pr_c = ffi.new("double[]", list(prev_move.axes_r[3 : 3 + n_extra]))
        cr_c = ffi.new("double[]", list(move.axes_r[3 : 3 + n_extra]))
    rc = int(lib.k2fast_calc_junction(prev_c, curr_c, pr_c, cr_c, icv_c, n_extra))
    if rc != 0:
        raise ValueError("k2fast_calc_junction failed (rc=%d)" % (rc,))
    move.max_start_v2 = float(curr_c.max_start_v2)
    move.max_mcr_start_v2 = float(curr_c.max_mcr_start_v2)


class _LookaheadScratch:
    """Reusable CFFI contiguous buffer for zero-malloc LookAheadQueue flushes."""

    def __init__(self, ffi):
        self.ffi = ffi
        self.cap = 0
        self.moves_c = None
        self.dbls_c = None
        self.u32s_c = None
        self.ensure(512)

    def ensure(self, n):
        if n <= self.cap:
            return
        new_cap = max(n, self.cap * 2, 512)
        self.moves_c = self.ffi.new("K2FastMove[]", new_cap)
        self.dbls_c = self.ffi.cast("double *", self.moves_c)
        self.u32s_c = self.ffi.cast("uint32_t *", self.moves_c)
        self.cap = new_cap


def lookahead_flush(
    lookahead_queue,
    lazy=False,
    extruder_icv=1.0,
    _scratch=None,
    _set_flush_time=0.150,
):
    ffi, lib = _require_native()
    if _set_flush_time is not None:
        lookahead_queue.junction_flush = _set_flush_time
    queue = lookahead_queue.queue
    n = len(queue)
    if not n:
        return []
    scratch = _scratch if _scratch is not None else _LookaheadScratch(ffi)
    scratch.ensure(n)
    dbls = scratch.dbls_c

    had_need_junc = False
    flat_in = []
    ext = flat_in.extend
    for m in queue:
        ar = m.axes_r
        nj = getattr(m, "_k2fast_need_junc", False)
        if nj:
            had_need_junc = True
            flags = 3.0 if m.is_kinematic_move else 2.0
        else:
            flags = 1.0 if m.is_kinematic_move else 0.0
        ext(
            (
                ar[0],
                ar[1],
                ar[2],
                ar[3],
                m.move_d,
                m.accel,
                m.junction_deviation,
                m.max_start_v2,
                m.max_cruise_v2,
                m.delta_v2,
                m.next_junction_v2,
                m.max_mcr_start_v2,
                m.mcr_delta_v2,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                flags,
            )
        )
    dbls[0 : n * 20] = flat_in

    flush_count = int(
        lib.k2fast_lookahead_flush_f64(
            dbls,
            n,
            1 if lazy else 0,
            float(extruder_icv),
        )
    )
    if flush_count < 0:
        raise ValueError("k2fast_lookahead_flush failed (rc=%d)" % (flush_count,))

    if flush_count == 0 and not had_need_junc:
        return []

    unpack_cnt = n if had_need_junc else flush_count
    vals = ffi.unpack(dbls, unpack_cnt * 20)

    if had_need_junc:
        for i in range(1, n):
            m = queue[i]
            if getattr(m, "_k2fast_need_junc", False):
                b = i * 20
                m.max_start_v2 = vals[b + 7]
                m.max_mcr_start_v2 = vals[b + 11]
                m._k2fast_need_junc = False

    if flush_count == 0:
        return []

    for i in range(flush_count):
        m = queue[i]
        b = i * 20
        m.start_v = vals[b + 13]
        m.cruise_v = vals[b + 14]
        m.end_v = vals[b + 15]
        m.accel_t = vals[b + 16]
        m.cruise_t = vals[b + 17]
        m.decel_t = vals[b + 18]

    res = queue[:flush_count]
    del queue[:flush_count]
    return res


# ---------------------------------------------------------------------------
# ZMesh Class-Level Interpolation Hook (Scoped to Active K2FastPath)
# ---------------------------------------------------------------------------

def _install_zmesh_class_hooks(zmesh_cls):
    if getattr(zmesh_cls, "_k2fast_hooked", False):
        return

    orig_lagrange = zmesh_cls._sample_lagrange
    orig_bicubic = zmesh_cls._sample_bicubic
    orig_set_zref = zmesh_cls.set_zero_reference
    orig_direct = zmesh_cls._sample_direct

    def _bump_rev(self):
        self._k2fast_rev = getattr(self, "_k2fast_rev", 0) + 1

    def _patched_lagrange(self, z_matrix):
        fp = _ACTIVE_FASTPATH
        if fp is None or not fp.native_loaded or not fp.enabled:
            self._k2fast_flat_c = None
            _bump_rev(self)
            return orig_lagrange(self, z_matrix)
        rows, out_c = mesh_interpolate_lagrange(
            z_matrix,
            self.x_mult,
            self.y_mult,
            self.mesh_x_min,
            self.mesh_x_dist,
            self.mesh_y_min,
            self.mesh_y_dist,
            return_cdata=True,
        )
        self.mesh_matrix = rows
        self._k2fast_flat_c = out_c
        _bump_rev(self)
        fp.fast_mesh_builds += 1

    def _patched_bicubic(self, z_matrix):
        fp = _ACTIVE_FASTPATH
        if fp is None or not fp.native_loaded or not fp.enabled:
            self._k2fast_flat_c = None
            _bump_rev(self)
            return orig_bicubic(self, z_matrix)
        rows, out_c = mesh_interpolate_bicubic(
            z_matrix,
            self.x_mult,
            self.y_mult,
            self.mesh_x_min,
            self.mesh_x_dist,
            self.mesh_y_min,
            self.mesh_y_dist,
            self.mesh_params["tension"],
            return_cdata=True,
        )
        self.mesh_matrix = rows
        self._k2fast_flat_c = out_c
        _bump_rev(self)
        fp.fast_mesh_builds += 1

    def _patched_direct(self, z_matrix):
        orig_direct(self, z_matrix)
        self._k2fast_flat_c = None
        _bump_rev(self)

    def _patched_set_zero_reference(self, xpos, ypos):
        orig_set_zref(self, xpos, ypos)
        self._k2fast_flat_c = None
        _bump_rev(self)

    zmesh_cls._k2fast_orig_lagrange = orig_lagrange
    zmesh_cls._k2fast_orig_bicubic = orig_bicubic
    zmesh_cls._k2fast_orig_direct = orig_direct
    zmesh_cls._k2fast_orig_set_zref = orig_set_zref
    zmesh_cls._sample_lagrange = _patched_lagrange
    zmesh_cls._sample_bicubic = _patched_bicubic
    zmesh_cls._sample_direct = _patched_direct
    zmesh_cls.set_zero_reference = _patched_set_zero_reference
    zmesh_cls._k2fast_hooked = True


# ---------------------------------------------------------------------------
# Klipper `[k2_fastpath]` Extra — Unified Direct `K2FastEngine` Pipeline
# ---------------------------------------------------------------------------

def _is_standard_extra_axis(ea):
    return ea.__class__.__name__ in ("PrinterExtruder", "DummyExtruder")


def _is_standard_kinematics(kin):
    return (
        kin.__class__.__name__ in ("CoreXYKinematics", "CartKinematics")
        and getattr(kin, "dc_module", None) is None
    )


class K2FastPath:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.enabled = config.getboolean("enabled", True)
        self.ffi, self.lib, self.lib_path = load_native()
        self.native_loaded = self.lib is not None

        self.fast_g1_moves = 0
        self.fast_mesh_splits = 0
        self.fast_arc_segments = 0
        self.fast_lookahead_flushes = 0
        self.fast_mesh_builds = 0
        self.fast_sd_bytes = 0
        self.fast_sd_blocks = 0
        self.fast_trapq_moves = 0
        self.fast_velocity_limits = 0
        self.fast_eo_markers = 0
        self.fast_excluded_moves = 0

        self._restore_callbacks = []
        self.toolhead = None
        self._engine = None
        self._direct_trapq_active = False
        self._chelper_ffi = None
        self._trapq_append_addr = 0
        self._xyz_trapq_addr = 0
        self._cfg_c = None
        self._state_in_c = None
        self._state_out_c = None
        self._res_out_c = None
        self._pos4_c = None
        self._ov_ids_c = None
        self._ov_times_c = None
        self._uploaded_mesh_key = None
        self._uploaded_eo_key = None
        self._eo_names = ()
        self._eo_name_to_idx = {}
        self._expected_m204 = None
        self._m204_uses_silent_mode = False
        self._expected_svl = None
        self._expected_eo_start = None
        self._expected_eo_end = None
        self._cb_slots = {}
        self._next_cb_slot = 1
        self._buffer_time_start = 0.250
        self.flow_droop_beta = 0.0
        self.pa_exponent = 1.0
        self.pa_ref_velocity = 2.0
        self._nl_pa_cdef_done = False

        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command(
            "FASTPATH_STATUS",
            self.cmd_FASTPATH_STATUS,
            desc=self.cmd_FASTPATH_STATUS_help,
        )
        self.gcode.register_command(
            "SET_FLOW_DROOP",
            self.cmd_SET_FLOW_DROOP,
            desc=self.cmd_SET_FLOW_DROOP_help,
        )

        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler(
            "klippy:disconnect", self._handle_disconnect
        )

    cmd_FASTPATH_STATUS_help = "Report k2_fastpath native CFFI status and counters"
    cmd_SET_FLOW_DROOP_help = (
        "Set quadratic high-flow extruder slip compensation beta ((s/mm^3)^2; 0 disables)"
    )

    def cmd_SET_FLOW_DROOP(self, gcmd):
        params = gcmd.get_command_parameters()
        if "BETA" in params:
            beta = gcmd.get_float("BETA", minval=-0.005, maxval=0.005)
            if self.toolhead is not None:
                self.toolhead.flush_step_generation()
            self.flow_droop_beta = float(beta)
            if self._engine is not None and self.lib is not None:
                self.lib.k2fast_engine_set_flow_droop(
                    self._engine, self.flow_droop_beta
                )
        gcmd.respond_info("flow_droop_beta: %.7f" % (self.flow_droop_beta,))

    def cmd_FASTPATH_STATUS(self, gcmd):
        gcmd.respond_info(
            "k2_fastpath: native_loaded=%s enabled=%s direct_trapq=%s lib=%s "
            "g1_moves=%d mesh_splits=%d arc_segments=%d lookahead_flushes=%d "
            "trapq_moves=%d sd_blocks=%d sd_bytes=%d vel_limits=%d "
            "eo_markers=%d excluded_moves=%d"
            % (
                self.native_loaded,
                self.enabled,
                self._direct_trapq_active,
                self.lib_path or "none",
                self.fast_g1_moves,
                self.fast_mesh_splits,
                self.fast_arc_segments,
                self.fast_lookahead_flushes,
                self.fast_trapq_moves,
                self.fast_sd_blocks,
                self.fast_sd_bytes,
                self.fast_velocity_limits,
                self.fast_eo_markers,
                self.fast_excluded_moves,
            )
        )

    def get_status(self, eventtime=None):
        return {
            "native_loaded": self.native_loaded,
            "enabled": self.enabled,
            "direct_trapq": self._direct_trapq_active,
            "lib_path": self.lib_path or "",
            "fast_g1_moves": self.fast_g1_moves,
            "fast_mesh_splits": self.fast_mesh_splits,
            "fast_arc_segments": self.fast_arc_segments,
            "fast_lookahead_flushes": self.fast_lookahead_flushes,
            "fast_trapq_moves": self.fast_trapq_moves,
            "fast_sd_blocks": self.fast_sd_blocks,
            "fast_sd_bytes": self.fast_sd_bytes,
            "fast_velocity_limits": self.fast_velocity_limits,
            "fast_eo_markers": self.fast_eo_markers,
            "fast_excluded_moves": self.fast_excluded_moves,
            "flow_droop_beta": self.flow_droop_beta,
            "pa_exponent": self.pa_exponent,
            "pa_ref_velocity": self.pa_ref_velocity,
        }

    def set_enabled(self, enabled):
        global _ACTIVE_FASTPATH
        was_enabled = self.enabled
        self.enabled = bool(enabled)
        if was_enabled and not self.enabled and self._engine is not None:
            # Flush any pending native moves before disabling so zero moves are stranded
            if self.lib.k2fast_engine_queue_len(self._engine) > 0:
                self.toolhead._process_lookahead(lazy=False)
        elif not was_enabled and self.enabled and self.toolhead is not None:
            # Flush any queued Python lookahead moves before native queuing resumes
            la = getattr(self.toolhead, "lookahead", None)
            if la is not None and getattr(la, "queue", None):
                self.toolhead._process_lookahead(lazy=False)
        if self.enabled and self.native_loaded:
            _ACTIVE_FASTPATH = self
        elif _ACTIVE_FASTPATH is self and not self.enabled:
            _ACTIVE_FASTPATH = None

    def _destroy_engine(self):
        if self._engine is not None and self.lib is not None:
            self.lib.k2fast_engine_destroy(self._engine)
        self._engine = None
        self._direct_trapq_active = False
        self._uploaded_mesh_key = None
        self._uploaded_eo_key = None
        self._eo_names = ()
        self._eo_name_to_idx = {}
        self._cb_slots.clear()

    def _handle_disconnect(self):
        global _ACTIVE_FASTPATH
        if _ACTIVE_FASTPATH is self:
            _ACTIVE_FASTPATH = None
        self._destroy_engine()

    def uninstall(self):
        """Restore all patched instance methods (useful in side-by-side tests)."""
        global _ACTIVE_FASTPATH
        if _ACTIVE_FASTPATH is self:
            _ACTIVE_FASTPATH = None
        while self._restore_callbacks:
            cb = self._restore_callbacks.pop()
            cb()
        self._destroy_engine()

    def _try_init_direct_engine(self):
        th = self.toolhead
        if (
            getattr(th, "trapq", None) is None
            or getattr(th, "motion_queuing", None) is None
            or getattr(th, "kin", None) is None
            or getattr(th, "mcu", None) is None
        ):
            return False
        try:
            import chelper
            ffi_main, ffi_lib = chelper.get_ffi()
            trapq_fn_addr = int(ffi_main.cast("uintptr_t", ffi_lib.trapq_append))
            segs_sym = getattr(ffi_lib, "trapq_append_segs", None)
            trapq_segs_addr = (
                int(ffi_main.cast("uintptr_t", segs_sym)) if segs_sym is not None else 0
            )
            xyz_tq_addr = int(ffi_main.cast("uintptr_t", th.trapq))
        except Exception as exc:
            logging.warning("k2_fastpath: chelper trapq binding unavailable (%s)", exc)
            return False

        if not trapq_fn_addr or not xyz_tq_addr:
            return False

        eng = self.lib.k2fast_engine_create()
        if eng == self.ffi.NULL:
            return False

        import sys
        th_mod = sys.modules.get(th.__class__.__module__)
        self._buffer_time_start = float(getattr(th_mod, "BUFFER_TIME_START", 0.250))

        self._chelper_ffi = ffi_main
        self._trapq_append_addr = trapq_fn_addr
        self._trapq_append_segs_addr = trapq_segs_addr
        self._xyz_trapq_addr = xyz_tq_addr
        self._engine = eng
        self._cfg_c = self.ffi.new("K2FastEngineConfig *")
        self._state_in_c = self.ffi.new("K2FastSyncState *")
        self._state_out_c = self.ffi.new("K2FastSyncState *")
        self._res_out_c = self.ffi.new("K2FastBlockResult *")
        self._pos4_c = self.ffi.new("double[4]")
        self._ov_ids_c = self.ffi.new("uint32_t[64]")
        self._ov_times_c = self.ffi.new("double[64]")
        self._direct_trapq_active = True
        return True

    def _handle_connect(self):
        global _ACTIVE_FASTPATH
        if not self.native_loaded:
            logging.info("k2_fastpath: native library unavailable; hooks inactive")
            return
        if self.enabled:
            _ACTIVE_FASTPATH = self

        self.toolhead = self.printer.lookup_object("toolhead")
        self.gcode_move = self.printer.lookup_object("gcode_move")
        self.bed_mesh = self.printer.lookup_object("bed_mesh", None)
        self.gcode_arcs = self.printer.lookup_object("gcode_arcs", None)
        self.virtual_sdcard = self.printer.lookup_object("virtual_sdcard", None)
        self.exclude_object = self.printer.lookup_object("exclude_object", None)
        self.silent_mode_macro = self.printer.lookup_object(
            "gcode_macro SILENT_MODE", None
        )
        self.m204_macro = self.printer.lookup_object("gcode_macro M204", None)

        if self._try_init_direct_engine():
            if self.bed_mesh is not None:
                self._patch_bed_mesh(self.bed_mesh)
            if self.gcode_arcs is not None:
                self._patch_gcode_arcs(self.gcode_arcs)
            self._install_direct_engine_hooks()
            logging.info(
                "k2_fastpath: connected direct C trapq_append engine "
                "(virtual_sdcard=%s, bed_mesh=%s, gcode_arcs=%s, exclude_object=%s)",
                self.virtual_sdcard is not None,
                self.bed_mesh is not None,
                self.gcode_arcs is not None,
                self.exclude_object is not None,
            )
            return

        # Fallback stateless CFFI hooks for synthetic harness environments without C trapq
        if self.bed_mesh is not None:
            self._patch_bed_mesh(self.bed_mesh)
        if self.gcode_arcs is not None:
            self._patch_gcode_arcs(self.gcode_arcs)
        self._patch_lookahead(self.toolhead)
        self._patch_gcode_dispatch(self.gcode, self.gcode_move, self.gcode_arcs)
        logging.info(
            "k2_fastpath: connected stateless CFFI hooks (bed_mesh=%s, gcode_arcs=%s)",
            self.bed_mesh is not None,
            self.gcode_arcs is not None,
        )

    def _handle_ready(self):
        if not self.native_loaded or self._engine is None:
            return
        ready_handlers = self.gcode.ready_gcode_handlers

        # Capture M204 handler (either stock Klipper M204 or K2 SILENT_MODE M204->M204.1 wrapper)
        self._expected_m204 = None
        self._m204_uses_silent_mode = False
        if self.m204_macro is None:
            self._expected_m204 = ready_handlers.get("M204")
        elif (
            getattr(self.m204_macro, "rename_existing", None) == "M204.1"
            and "M204.1" in ready_handlers
            and self.silent_mode_macro is not None
            and "on" in getattr(self.silent_mode_macro, "variables", {})
        ):
            self._expected_m204 = self.m204_macro.cmd
            self._m204_uses_silent_mode = True

        # Capture SET_VELOCITY_LIMIT handler if not overridden by a user gcode_macro
        if self.printer.lookup_object("gcode_macro SET_VELOCITY_LIMIT", None) is None:
            self._expected_svl = ready_handlers.get("SET_VELOCITY_LIMIT")
        else:
            self._expected_svl = None

        # Capture EXCLUDE_OBJECT_START / EXCLUDE_OBJECT_END handlers if not overridden
        if (
            self.exclude_object is not None
            and self.printer.lookup_object("gcode_macro EXCLUDE_OBJECT_START", None)
            is None
            and self.printer.lookup_object("gcode_macro EXCLUDE_OBJECT_END", None)
            is None
        ):
            self._expected_eo_start = ready_handlers.get("EXCLUDE_OBJECT_START")
            self._expected_eo_end = ready_handlers.get("EXCLUDE_OBJECT_END")
        else:
            self._expected_eo_start = None
            self._expected_eo_end = None

        self.lib.k2fast_engine_set_flow_droop(self._engine, self.flow_droop_beta)

        orig_set_pa = ready_handlers.get("SET_PRESSURE_ADVANCE")
        if (
            orig_set_pa is not None
            and self.printer.lookup_object("gcode_macro SET_PRESSURE_ADVANCE", None)
            is None
        ):
            def wrapped_set_pa(gcmd, _orig=orig_set_pa):
                params = gcmd.get_command_parameters()
                has_nl = "EXPONENT" in params or "REF_VELOCITY" in params
                if not has_nl and abs(self.pa_exponent - 1.0) <= 1e-6:
                    return _orig(gcmd)
                exp = float(
                    gcmd.get_float(
                        "EXPONENT", self.pa_exponent, minval=0.25, maxval=1.0
                    )
                )
                vc = float(
                    gcmd.get_float(
                        "REF_VELOCITY", self.pa_ref_velocity, above=0.0
                    )
                )
                res = _orig(gcmd)
                self.pa_exponent = exp
                self.pa_ref_velocity = vc
                try:
                    import chelper
                    ffi_main, ffi_lib = chelper.get_ffi()
                    if not self._nl_pa_cdef_done:
                        try:
                            ffi_main.cdef(
                                "void extruder_set_pressure_advance_nl("
                                "struct stepper_kinematics *sk, double print_time, "
                                "double pressure_advance, double smooth_time, "
                                "double exponent, double ref_velocity);"
                            )
                        except Exception:
                            pass
                        self._nl_pa_cdef_done = True
                    fn = getattr(ffi_lib, "extruder_set_pressure_advance_nl", None)
                    ext_name = gcmd.get("EXTRUDER", "extruder")
                    ext = self.printer.lookup_object(ext_name, None)
                    est = getattr(ext, "extruder_stepper", None) if ext else None
                    if est is None and ext is not None and hasattr(ext, "sk_extruder"):
                        est = ext
                    sk = getattr(est, "sk_extruder", None) if est else None
                    if fn is not None and sk is not None and self.toolhead is not None:
                        pt = self.toolhead.get_last_move_time()
                        pa_val = float(getattr(est, "pressure_advance", 0.0))
                        st_val = float(
                            getattr(est, "pressure_advance_smooth_time", 0.04)
                        )
                        fn(
                            sk,
                            pt,
                            pa_val,
                            st_val,
                            self.pa_exponent,
                            self.pa_ref_velocity,
                        )
                except Exception as exc:
                    logging.warning(
                        "k2_fastpath: extruder_set_pressure_advance_nl hook failed (%s)",
                        exc,
                    )
                if has_nl or abs(self.pa_exponent - 1.0) > 1e-6:
                    gcmd.respond_info(
                        "pressure_advance_exponent: %.4f\n"
                        "pressure_advance_ref_velocity: %.4f"
                        % (self.pa_exponent, self.pa_ref_velocity)
                    )
                return res

            ready_handlers["SET_PRESSURE_ADVANCE"] = wrapped_set_pa
            self._restore_callbacks.append(
                lambda: ready_handlers.__setitem__(
                    "SET_PRESSURE_ADVANCE", orig_set_pa
                )
            )

    def _get_or_build_flat_mesh(self, z_mesh):
        flat_c = getattr(z_mesh, "_k2fast_flat_c", None)
        if flat_c is not None:
            return flat_c
        matrix = z_mesh.mesh_matrix
        if matrix is None:
            return None
        flat = [v for row in matrix for v in row]
        flat_c = self.ffi.new("double[]", flat)
        z_mesh._k2fast_flat_c = flat_c
        return flat_c

    # -----------------------------------------------------------------------
    # Consolidated Zero-Python `K2FastEngine` -> `c_helper.so trapq_append`
    # -----------------------------------------------------------------------

    def _can_use_engine_toolhead(self):
        if not self.enabled or self._engine is None:
            return False
        th = self.toolhead
        eas = th.extra_axes
        return (
            len(eas) == 1
            and _is_standard_extra_axis(eas[0])
            and _is_standard_kinematics(th.kin)
        )

    def _sync_eo_objects(self):
        eo = self.exclude_object
        if eo is None:
            if self._uploaded_eo_key is not None:
                self.lib.k2fast_engine_set_objects(
                    self._engine,
                    self.ffi.NULL,
                    0,
                    self.ffi.NULL,
                    self.ffi.NULL,
                    self.ffi.NULL,
                    0,
                )
                self._uploaded_eo_key = None
                self._eo_names = ()
                self._eo_name_to_idx = {}
            return True

        names = tuple(o["name"] for o in eo.objects)
        excl = tuple(eo.excluded_objects)
        key = (names, excl)
        if key != self._uploaded_eo_key:
            if not all(isinstance(n, str) and n.isascii() for n in names):
                return False
            n_objs = len(names)
            if n_objs == 0:
                rc = int(
                    self.lib.k2fast_engine_set_objects(
                        self._engine,
                        self.ffi.NULL,
                        0,
                        self.ffi.NULL,
                        self.ffi.NULL,
                        self.ffi.NULL,
                        0,
                    )
                )
            else:
                excl_set = set(excl)
                blob_parts = []
                offs = []
                lens = []
                flags = []
                cur_off = 0
                for n in names:
                    b = n.encode("ascii")
                    blob_parts.append(b)
                    offs.append(cur_off)
                    lens.append(len(b))
                    flags.append(1 if n in excl_set else 0)
                    cur_off += len(b)
                blob = b"".join(blob_parts)
                offs_c = self.ffi.new("uint32_t[]", offs)
                lens_c = self.ffi.new("uint32_t[]", lens)
                flags_c = self.ffi.new("uint8_t[]", flags)
                rc = int(
                    self.lib.k2fast_engine_set_objects(
                        self._engine,
                        self.ffi.from_buffer(blob) if blob else self.ffi.NULL,
                        len(blob),
                        offs_c,
                        lens_c,
                        flags_c,
                        n_objs,
                    )
                )
            if rc != 0:
                return False
            self._uploaded_eo_key = key
            self._eo_names = names
            self._eo_name_to_idx = {n: i for i, n in enumerate(names)}

        cur_obj = eo.current_object
        if cur_obj is not None and cur_obj not in self._eo_name_to_idx:
            return False
        return True

    def _sync_engine_config(
        self,
        bm_transform_active=False,
        eo_transform_active=False,
        arc_ok=False,
        modal_mask=0,
        silent_accel_cap=0.0,
    ):
        th = self.toolhead
        kin = th.kin
        ea0 = th.extra_axes[0]
        cfg = self._cfg_c

        cfg.trapq_append_fn = self._trapq_append_addr
        cfg.trapq_append_segs_fn = getattr(self, "_trapq_append_segs_addr", 0)
        cfg.xyz_trapq = self._xyz_trapq_addr

        if ea0.__class__.__name__ == "PrinterExtruder":
            ext_tq = getattr(ea0, "trapq", None)
            cfg.ext_trapq = (
                int(self._chelper_ffi.cast("uintptr_t", ext_tq))
                if ext_tq is not None
                else 0
            )
            cfg.has_extruder = 1
            heater = getattr(ea0, "heater", None)
            cfg.can_extrude = 1 if (heater.can_extrude if heater is not None else True) else 0
            cfg.enable_pa_extrude_only = (
                1 if getattr(ea0, "enable_pa_for_extrude_only_moves", False) else 0
            )
            cfg.max_e_velocity = ea0.max_e_velocity
            cfg.max_e_accel = ea0.max_e_accel
            cfg.max_e_dist = ea0.max_e_dist
            cfg.max_extrude_ratio = ea0.max_extrude_ratio
            cfg.nozzle_diameter = ea0.nozzle_diameter
            cfg.filament_area = ea0.filament_area
            cfg.instant_corner_v = ea0.instant_corner_v
            cfg.max_flow = getattr(ea0, "max_flow", 0.0)
        else:
            cfg.ext_trapq = 0
            cfg.has_extruder = 0
            cfg.can_extrude = 0
            cfg.enable_pa_extrude_only = 0
            cfg.instant_corner_v = -1.0
            cfg.max_flow = 0.0

        cfg.max_velocity = th.max_velocity
        cfg.max_accel = th.max_accel
        cfg.max_jerk = float(getattr(th, "max_jerk", 0.0))
        cfg.junction_deviation = th.junction_deviation
        cfg.mcr_pseudo_accel = th.mcr_pseudo_accel
        cfg.max_z_velocity = kin.max_z_velocity
        cfg.max_z_accel = kin.max_z_accel

        lims = kin.limits
        cfg.limits_min[0] = lims[0][0]
        cfg.limits_max[0] = lims[0][1]
        cfg.limits_min[1] = lims[1][0]
        cfg.limits_max[1] = lims[1][1]
        cfg.limits_min[2] = lims[2][0]
        cfg.limits_max[2] = lims[2][1]
        cfg.silent_accel_cap = silent_accel_cap

        arc_obj = self.gcode_arcs
        cfg.arc_enabled = 1 if arc_ok else 0
        if arc_obj is not None:
            cfg.mm_per_arc_segment = arc_obj.mm_per_arc_segment
            cfg.arc_max_deviation = getattr(arc_obj, "max_deviation", 0.0)

        bm = self.bed_mesh
        cfg.bed_mesh_active = 1 if bm_transform_active else 0
        if bm is not None and bm_transform_active:
            cfg.fade_start = bm.fade_start
            cfg.fade_end = bm.fade_end
            cfg.fade_dist = bm.fade_dist
            cfg.fade_target = bm.fade_target
            cfg.tool_offset = bm.tool_offset
            splitter = bm.splitter
            cfg.splitter_fade_offset = splitter.fade_offset
            cfg.move_check_distance = splitter.move_check_distance
            cfg.split_delta_z = splitter.split_delta_z

            zm = bm.z_mesh
            if zm is not None:
                cfg.has_z_mesh = 1
                cfg.mesh_x_min = zm.mesh_x_min
                cfg.mesh_x_dist = zm.mesh_x_dist
                cfg.mesh_y_min = zm.mesh_y_min
                cfg.mesh_y_dist = zm.mesh_y_dist
                offsets = zm.mesh_offsets
                cfg.mesh_offset_x = offsets[0]
                cfg.mesh_offset_y = offsets[1]

                mesh_key = (id(zm), getattr(zm, "_k2fast_rev", 0))
                if mesh_key != self._uploaded_mesh_key:
                    flat_c = self._get_or_build_flat_mesh(zm)
                    if flat_c is not None:
                        self.lib.k2fast_engine_set_mesh(
                            self._engine,
                            flat_c,
                            zm.mesh_x_count,
                            zm.mesh_y_count,
                        )
                        self._uploaded_mesh_key = mesh_key
                    else:
                        cfg.has_z_mesh = 0
            else:
                cfg.has_z_mesh = 0
                if self._uploaded_mesh_key is not None:
                    self.lib.k2fast_engine_set_mesh(self._engine, self.ffi.NULL, 0, 0)
                    self._uploaded_mesh_key = None
        else:
            cfg.has_z_mesh = 0

        cfg.modal_fast_mask = modal_mask
        cfg.eo_transform_active = 1 if eo_transform_active else 0
        self.lib.k2fast_engine_configure(self._engine, cfg)

    def _push_state_to_engine(self, eo_transform_active=False):
        gm = self.gcode_move
        th = self.toolhead
        bm = self.bed_mesh
        eo = self.exclude_object
        arc_obj = self.gcode_arcs
        st = self._state_in_c

        lp = gm.last_position
        bp = gm.base_position
        cp = th.commanded_pos
        st.gm_last_pos[0] = lp[0]
        st.gm_last_pos[1] = lp[1]
        st.gm_last_pos[2] = lp[2]
        st.gm_last_pos[3] = lp[3]
        st.gm_base_pos[0] = bp[0]
        st.gm_base_pos[1] = bp[1]
        st.gm_base_pos[2] = bp[2]
        st.gm_base_pos[3] = bp[3]
        st.gm_speed = gm.speed
        st.gm_speed_factor = gm.speed_factor
        st.gm_extrude_factor = gm.extrude_factor

        if bm is not None:
            bmlp = bm.last_position
            st.bm_last_pos[0] = bmlp[0]
            st.bm_last_pos[1] = bmlp[1]
            st.bm_last_pos[2] = bmlp[2]
            st.bm_last_pos[3] = bmlp[3]
            st.bm_log_fade_complete = 1 if bm.log_fade_complete else 0
        else:
            st.bm_log_fade_complete = 0

        st.th_commanded_pos[0] = cp[0]
        st.th_commanded_pos[1] = cp[1]
        st.th_commanded_pos[2] = cp[2]
        st.th_commanded_pos[3] = cp[3]
        st.ext_last_pos = getattr(th.extra_axes[0], "last_position", 0.0)
        st.print_time = th.print_time
        st.junction_flush = th.lookahead.junction_flush

        st.th_max_velocity = th.max_velocity
        st.th_max_accel = th.max_accel
        st.th_square_corner_velocity = th.square_corner_velocity
        st.th_min_cruise_ratio = th.min_cruise_ratio
        st.th_max_jerk = float(getattr(th, "max_jerk", 0.0))
        st.th_junction_deviation = th.junction_deviation
        st.th_mcr_pseudo_accel = th.mcr_pseudo_accel

        if eo is not None:
            cur_obj = eo.current_object
            st.eo_current_object_idx = (
                -1 if cur_obj is None else self._eo_name_to_idx.get(cur_obj, -1)
            )
            st.eo_initial_extrusion_moves = int(
                getattr(eo, "initial_extrusion_moves", 0)
            )
            st.eo_was_excluded_at_start = (
                1 if getattr(eo, "was_excluded_at_start", False) else 0
            )
            if eo_transform_active:
                ofs = eo._get_extrusion_offsets(4)
                elp = eo.last_position
                elpe = eo.last_position_extruded
                elpx = eo.last_position_excluded
                st.eo_offset[0] = ofs[0]
                st.eo_offset[1] = ofs[1]
                st.eo_offset[2] = ofs[2]
                st.eo_offset[3] = ofs[3]
                st.eo_last_pos[0] = elp[0]
                st.eo_last_pos[1] = elp[1]
                st.eo_last_pos[2] = elp[2]
                st.eo_last_pos[3] = elp[3]
                st.eo_last_pos_extruded[0] = elpe[0]
                st.eo_last_pos_extruded[1] = elpe[1]
                st.eo_last_pos_extruded[2] = elpe[2]
                st.eo_last_pos_extruded[3] = elpe[3]
                st.eo_last_pos_excluded[0] = elpx[0]
                st.eo_last_pos_excluded[1] = elpx[1]
                st.eo_last_pos_excluded[2] = elpx[2]
                st.eo_last_pos_excluded[3] = elpx[3]
                st.eo_max_pos_extruded = float(eo.max_position_extruded)
                st.eo_max_pos_excluded = float(eo.max_position_excluded)
                st.eo_extruder_adj = float(eo.extruder_adj)
                st.eo_in_excluded_region = 1 if eo.in_excluded_region else 0
            else:
                st.eo_in_excluded_region = 0
        else:
            st.eo_current_object_idx = -1
            st.eo_initial_extrusion_moves = 0
            st.eo_in_excluded_region = 0
            st.eo_was_excluded_at_start = 0

        st.gm_absolute_coord = 1 if gm.absolute_coord else 0
        st.gm_absolute_extrude = 1 if gm.absolute_extrude else 0
        st.arc_plane = arc_obj.plane if arc_obj is not None else 0
        st.special_queuing_state_active = 1 if th.special_queuing_state else 0
        st.fade_completed_now = 0
        st.did_prime_transition = 0
        st.did_sync_print_time = 0
        st.eo_did_update_current = 0
        st.eo_has_last_speed = 0
        st.did_update_velocity_limits = 0
        self.lib.k2fast_engine_set_state(self._engine, st)

    def _calc_prime_context(self):
        th = self.toolhead
        if not th.special_queuing_state:
            return 0.0, None
        curtime = th.reactor.monotonic()
        est_pt = th.mcu.estimated_print_time(curtime)
        kin_time = th.motion_queuing.calc_step_gen_restart(est_pt)
        prime_min_pt = max(est_pt + self._buffer_time_start, kin_time)
        return prime_min_pt, (curtime, est_pt, prime_min_pt)

    def _apply_engine_output(self, st_out, res_out, sync_gcode, prime_ctx):
        th = self.toolhead
        if sync_gcode:
            gm = self.gcode_move
            lp = gm.last_position
            bp = gm.base_position
            lp[0] = st_out.gm_last_pos[0]
            lp[1] = st_out.gm_last_pos[1]
            lp[2] = st_out.gm_last_pos[2]
            lp[3] = st_out.gm_last_pos[3]
            bp[0] = st_out.gm_base_pos[0]
            bp[1] = st_out.gm_base_pos[1]
            bp[2] = st_out.gm_base_pos[2]
            bp[3] = st_out.gm_base_pos[3]
            gm.speed = st_out.gm_speed
            gm.absolute_coord = bool(st_out.gm_absolute_coord)
            gm.absolute_extrude = bool(st_out.gm_absolute_extrude)
            if self.gcode_arcs is not None:
                self.gcode_arcs.plane = int(st_out.arc_plane)
            if self.bed_mesh is not None and self._cfg_c.bed_mesh_active:
                bm = self.bed_mesh
                bmlp = bm.last_position
                bmlp[0] = st_out.bm_last_pos[0]
                bmlp[1] = st_out.bm_last_pos[1]
                bmlp[2] = st_out.bm_last_pos[2]
                bmlp[3] = st_out.bm_last_pos[3]
                bm.log_fade_complete = bool(st_out.bm_log_fade_complete)
                if st_out.fade_completed_now:
                    logging.info(
                        "bed_mesh fade complete: Current Z: %.4f fade_target: %.4f "
                        % (st_out.fade_completed_z, bm.fade_target)
                    )

            eo = self.exclude_object
            if eo is not None:
                eo_upd = int(st_out.eo_did_update_current)
                if eo_upd:
                    cidx = int(st_out.eo_current_object_idx)
                    eo.current_object = (
                        self._eo_names[cidx]
                        if (0 <= cidx < len(self._eo_names))
                        else None
                    )
                    if eo_upd & 2:
                        eo.was_excluded_at_start = bool(
                            st_out.eo_was_excluded_at_start
                        )
                if self._cfg_c.eo_transform_active:
                    ofs = eo._get_extrusion_offsets(4)
                    ofs[0] = st_out.eo_offset[0]
                    ofs[1] = st_out.eo_offset[1]
                    ofs[2] = st_out.eo_offset[2]
                    ofs[3] = st_out.eo_offset[3]
                    elp = eo.last_position
                    elp[0] = st_out.eo_last_pos[0]
                    elp[1] = st_out.eo_last_pos[1]
                    elp[2] = st_out.eo_last_pos[2]
                    elp[3] = st_out.eo_last_pos[3]
                    elpe = eo.last_position_extruded
                    elpe[0] = st_out.eo_last_pos_extruded[0]
                    elpe[1] = st_out.eo_last_pos_extruded[1]
                    elpe[2] = st_out.eo_last_pos_extruded[2]
                    elpe[3] = st_out.eo_last_pos_extruded[3]
                    elpx = eo.last_position_excluded
                    elpx[0] = st_out.eo_last_pos_excluded[0]
                    elpx[1] = st_out.eo_last_pos_excluded[1]
                    elpx[2] = st_out.eo_last_pos_excluded[2]
                    elpx[3] = st_out.eo_last_pos_excluded[3]
                    eo.max_position_extruded = float(st_out.eo_max_pos_extruded)
                    eo.max_position_excluded = float(st_out.eo_max_pos_excluded)
                    eo.extruder_adj = float(st_out.eo_extruder_adj)
                    eo.initial_extrusion_moves = int(
                        st_out.eo_initial_extrusion_moves
                    )
                    eo.in_excluded_region = bool(st_out.eo_in_excluded_region)
                    if st_out.eo_has_last_speed:
                        eo.last_speed = float(st_out.eo_last_speed)

            vel_upd = int(st_out.did_update_velocity_limits)
            if vel_upd:
                new_jerk = (
                    float(st_out.th_max_jerk)
                    if (vel_upd & K2FAST_VEL_UPDATED_JERK)
                    else None
                )
                try:
                    mv, ma, scv, mcr = th.set_max_velocities(
                        float(st_out.th_max_velocity),
                        float(st_out.th_max_accel),
                        float(st_out.th_square_corner_velocity),
                        float(st_out.th_min_cruise_ratio),
                        new_jerk,
                    )
                except TypeError:
                    mv, ma, scv, mcr = th.set_max_velocities(
                        float(st_out.th_max_velocity),
                        float(st_out.th_max_accel),
                        float(st_out.th_square_corner_velocity),
                        float(st_out.th_min_cruise_ratio),
                    )
                    if new_jerk is not None and hasattr(th, "max_jerk"):
                        th.max_jerk = new_jerk
                if vel_upd & K2FAST_VEL_UPDATED_SVL:
                    msg = (
                        "max_velocity: %.6f\n"
                        "max_accel: %.6f\n"
                        "minimum_cruise_ratio: %.6f\n"
                        "square_corner_velocity: %.6f" % (mv, ma, mcr, scv)
                    )
                    cur_jerk = float(getattr(th, "max_jerk", 0.0))
                    if cur_jerk > 0.0 or (vel_upd & K2FAST_VEL_UPDATED_JERK):
                        msg += "\nmax_jerk: %.6f" % (cur_jerk,)
                    self.printer.set_rollover_info("toolhead", "toolhead: %s" % (msg,))

        cp = th.commanded_pos
        cp[0] = st_out.th_commanded_pos[0]
        cp[1] = st_out.th_commanded_pos[1]
        cp[2] = st_out.th_commanded_pos[2]
        cp[3] = st_out.th_commanded_pos[3]
        th.lookahead.junction_flush = st_out.junction_flush

        if self._cfg_c.has_extruder:
            th.extra_axes[0].last_position = st_out.ext_last_pos

        if st_out.did_prime_transition:
            th.special_queuing_state = ""
            th.need_check_pause = -1.0
            if st_out.did_sync_print_time and prime_ctx is not None:
                curtime, est_pt, prime_min_pt = prime_ctx
                th.print_time = prime_min_pt
                self.printer.send_event(
                    "toolhead:sync_print_time", curtime, est_pt, prime_min_pt
                )

        cb_cnt = int(res_out.emitted_cb_count)
        if cb_cnt > 0:
            cb_slots = self._cb_slots
            with th.reactor.assert_no_pause():
                for i in range(cb_cnt):
                    slot = int(res_out.emitted_cb_ids[i])
                    cb_time = float(res_out.emitted_cb_times[i])
                    cbs = cb_slots.pop(slot, None)
                    if cbs:
                        for cb in cbs:
                            cb(cb_time)
                if res_out.overflow_cb_count > 0:
                    ov_ids = self._ov_ids_c
                    ov_times = self._ov_times_c
                    while True:
                        drained = int(
                            self.lib.k2fast_engine_drain_overflow_cbs(
                                self._engine, ov_ids, ov_times, 64
                            )
                        )
                        if drained <= 0:
                            break
                        for i in range(drained):
                            slot = int(ov_ids[i])
                            cb_time = float(ov_times[i])
                            cbs = cb_slots.pop(slot, None)
                            if cbs:
                                for cb in cbs:
                                    cb(cb_time)

        if res_out.did_emit_trapq:
            next_pt = float(st_out.print_time)
            th._advance_move_time(next_pt)
            th.motion_queuing.note_mcu_movequeue_activity(next_pt)

        self.fast_g1_moves += int(res_out.g1_moves)
        self.fast_arc_segments += int(res_out.arc_segments)
        self.fast_mesh_splits += int(res_out.mesh_splits)
        self.fast_lookahead_flushes += int(res_out.lookahead_flushes)
        self.fast_trapq_moves += int(res_out.trapq_moves_emitted)
        self.fast_velocity_limits += int(res_out.velocity_limit_updates)
        self.fast_eo_markers += int(res_out.eo_markers)
        self.fast_excluded_moves += int(res_out.excluded_moves)

    def _install_direct_engine_hooks(self):
        th = self.toolhead
        la = th.lookahead
        gcode = self.gcode
        gm = self.gcode_move
        bm = self.bed_mesh
        arc_obj = self.gcode_arcs
        v_sd = self.virtual_sdcard
        lib = self.lib
        ffi = self.ffi
        root_logger = logging.getLogger()

        orig_th_move = th.move
        orig_th_process_la = th._process_lookahead
        orig_th_reg_cb = th.register_lookahead_callback
        orig_th_limit_junc = th.limit_next_junction_speed
        orig_la_is_empty = la.is_empty
        orig_la_reset = la.reset
        orig_la_set_flush_time = la.set_flush_time
        orig_process_commands = gcode._process_commands

        expected_cmd_g1 = gm.cmd_G1
        expected_cmd_g90 = gm.cmd_G90
        expected_cmd_g91 = gm.cmd_G91
        expected_cmd_m82 = gm.cmd_M82
        expected_cmd_m83 = gm.cmd_M83
        expected_cmd_g92 = gm.cmd_G92
        expected_cmd_g21 = gm.cmd_G21
        expected_cmd_g2 = arc_obj.cmd_G2 if arc_obj is not None else None
        expected_cmd_g3 = arc_obj.cmd_G3 if arc_obj is not None else None
        expected_cmd_g17 = arc_obj.cmd_G17 if arc_obj is not None else None
        expected_cmd_g18 = arc_obj.cmd_G18 if arc_obj is not None else None
        expected_cmd_g19 = arc_obj.cmd_G19 if arc_obj is not None else None

        def _compute_block_capabilities():
            """Return `(ok, bm_active, eo_active, arc_ok, modal_mask, silent_cap)`."""
            if (
                not self._can_use_engine_toolhead()
                or not gcode.is_printer_ready
                or not gm.is_printer_ready
                or gm.axis_map != _STD_AXIS_MAP
            ):
                return False, False, False, False, 0, 0.0

            handlers = gcode.gcode_handlers
            if (
                handlers.get("G1") != expected_cmd_g1
                or handlers.get("G0") != expected_cmd_g1
            ):
                return False, False, False, False, 0, 0.0

            eo = self.exclude_object
            eo_active = False
            if eo is not None and gm.move_transform is eo:
                if gm.move_with_transform != eo.move:
                    return False, False, False, False, 0, 0.0
                if bm is not None:
                    if eo.next_transform is not bm:
                        return False, False, False, False, 0, 0.0
                    bm_active = True
                else:
                    if eo.next_transform not in (None, th):
                        return False, False, False, False, 0, 0.0
                    bm_active = False
                if not self._sync_eo_objects():
                    return False, False, False, False, 0, 0.0
                eo_active = True
            elif bm is not None:
                if gm.move_transform is not bm or gm.move_with_transform != bm.move:
                    return False, False, False, False, 0, 0.0
                bm_active = True
            else:
                if (
                    gm.move_transform not in (None, th)
                    or gm.move_with_transform != th.move
                ):
                    return False, False, False, False, 0, 0.0
                bm_active = False

            arc_ok = (
                arc_obj is not None
                and handlers.get("G2") == expected_cmd_g2
                and handlers.get("G3") == expected_cmd_g3
            )

            modal_mask = 0
            if handlers.get("G90") == expected_cmd_g90:
                modal_mask |= K2FAST_MODAL_G90
            if handlers.get("G91") == expected_cmd_g91:
                modal_mask |= K2FAST_MODAL_G91
            if handlers.get("M82") == expected_cmd_m82:
                modal_mask |= K2FAST_MODAL_M82
            if handlers.get("M83") == expected_cmd_m83:
                modal_mask |= K2FAST_MODAL_M83
            if handlers.get("G92") == expected_cmd_g92:
                modal_mask |= K2FAST_MODAL_G92
            if handlers.get("G21") == expected_cmd_g21:
                modal_mask |= K2FAST_MODAL_G21
            if (
                arc_ok
                and handlers.get("G17") == expected_cmd_g17
                and handlers.get("G18") == expected_cmd_g18
                and handlers.get("G19") == expected_cmd_g19
            ):
                modal_mask |= K2FAST_MODAL_G17_19

            silent_cap = 0.0
            if (
                self._expected_m204 is not None
                and handlers.get("M204") == self._expected_m204
            ):
                modal_mask |= K2FAST_MODAL_M204
                if self._m204_uses_silent_mode and self.silent_mode_macro is not None:
                    if int(self.silent_mode_macro.variables.get("on", 0)):
                        silent_cap = 2500.0

            if (
                self._expected_svl is not None
                and handlers.get("SET_VELOCITY_LIMIT") == self._expected_svl
            ):
                modal_mask |= K2FAST_MODAL_SET_VELOCITY_LIMIT

            if (
                eo is not None
                and self._expected_eo_start is not None
                and self._expected_eo_end is not None
                and handlers.get("EXCLUDE_OBJECT_START") == self._expected_eo_start
                and handlers.get("EXCLUDE_OBJECT_END") == self._expected_eo_end
                and (eo_active or self._sync_eo_objects())
            ):
                modal_mask |= K2FAST_MODAL_EXCLUDE_OBJECT

            return True, bm_active, eo_active, arc_ok, modal_mask, silent_cap

        # 1. Unified LookAheadQueue & ToolHead methods
        def fast_la_is_empty():
            if self._engine is not None and lib.k2fast_engine_queue_len(self._engine) > 0:
                return False
            return orig_la_is_empty()

        def fast_la_reset():
            if self._engine is not None:
                lib.k2fast_engine_reset_queue(self._engine)
            self._cb_slots.clear()
            orig_la_reset()

        def fast_la_set_flush_time(flush_time):
            if self._engine is not None:
                lib.k2fast_engine_set_flush_time(self._engine, float(flush_time))
            orig_la_set_flush_time(flush_time)

        def fast_th_limit_next_junction_speed(speed):
            if self._engine is not None and lib.k2fast_engine_queue_len(self._engine) > 0:
                lib.k2fast_engine_limit_last_junction_speed(self._engine, float(speed))
                return
            orig_th_limit_junc(speed)

        def fast_th_register_lookahead_callback(callback):
            if self._engine is not None and lib.k2fast_engine_queue_len(self._engine) > 0:
                proposed = self._next_cb_slot
                slot = int(lib.k2fast_engine_attach_callback(self._engine, proposed))
                if slot != 0:
                    if slot == proposed:
                        self._next_cb_slot = (proposed + 1) if proposed < 0x7FFFFFFE else 1
                        self._cb_slots[slot] = [callback]
                    else:
                        self._cb_slots.setdefault(slot, []).append(callback)
                    return
            orig_th_reg_cb(callback)

        def fast_th_process_lookahead(lazy=False):
            if self._engine is not None and lib.k2fast_engine_queue_len(self._engine) > 0:
                self._sync_engine_config(bm_transform_active=False, arc_ok=False, modal_mask=0)
                self._push_state_to_engine()
                prime_min_pt, prime_ctx = self._calc_prime_context()
                st_out = self._state_out_c
                res_out = self._res_out_c
                lib.k2fast_engine_flush_to_trapq(
                    self._engine,
                    1 if lazy else 0,
                    prime_min_pt,
                    st_out,
                    res_out,
                )
                self._apply_engine_output(
                    st_out, res_out, sync_gcode=False, prime_ctx=prime_ctx
                )
            if la.queue:
                orig_th_process_la(lazy=lazy)

        def fast_th_move(newpos, speed):
            if not self._can_use_engine_toolhead() or len(newpos) != 4:
                if self._engine is not None and lib.k2fast_engine_queue_len(self._engine) > 0:
                    fast_th_process_lookahead(lazy=False)
                return orig_th_move(newpos, speed)
            if la.queue:
                orig_th_process_la(lazy=False)

            self._sync_engine_config(bm_transform_active=False, arc_ok=False, modal_mask=0)
            self._push_state_to_engine()
            pos_c = self._pos4_c
            pos_c[0] = newpos[0]
            pos_c[1] = newpos[1]
            pos_c[2] = newpos[2]
            pos_c[3] = newpos[3]
            prime_min_pt, prime_ctx = self._calc_prime_context()
            st_out = self._state_out_c
            res_out = self._res_out_c
            rc = int(
                lib.k2fast_engine_push_toolhead_move(
                    self._engine,
                    pos_c,
                    float(speed),
                    prime_min_pt,
                    st_out,
                    res_out,
                )
            )
            if rc < 0:
                # Delegate error formatting & raising to upstream ToolHead.move
                return orig_th_move(newpos, speed)
            self._apply_engine_output(
                st_out, res_out, sync_gcode=False, prime_ctx=prime_ctx
            )
            if th.print_time > th.need_check_pause:
                th._check_pause()

        la.is_empty = fast_la_is_empty
        la.reset = fast_la_reset
        la.set_flush_time = fast_la_set_flush_time
        th.limit_next_junction_speed = fast_th_limit_next_junction_speed
        th.register_lookahead_callback = fast_th_register_lookahead_callback
        th._process_lookahead = fast_th_process_lookahead
        th.move = fast_th_move
        if gm.move_transform in (None, th) and gm.move_with_transform == orig_th_move:
            gm.move_with_transform = fast_th_move

        def _restore_th():
            if gm.move_with_transform == fast_th_move:
                gm.move_with_transform = orig_th_move
            th.move = orig_th_move
            th._process_lookahead = orig_th_process_la
            th.register_lookahead_callback = orig_th_reg_cb
            th.limit_next_junction_speed = orig_th_limit_junc
            la.set_flush_time = orig_la_set_flush_time
            la.reset = orig_la_reset
            la.is_empty = orig_la_is_empty

        self._restore_callbacks.append(_restore_th)

        # 2. Direct multi-line / single-line GCodeDispatch._process_commands hook
        def fast_process_commands(commands, need_ack=True):
            if not commands:
                return
            # Avoid redundant re-check on single-line SD fallback dispatch
            if (
                len(commands) == 1
                and v_sd is not None
                and getattr(v_sd, "_k2fast_in_sd_fallback", False)
            ):
                return orig_process_commands(commands, need_ack)

            (
                ok,
                bm_active,
                eo_active,
                arc_ok,
                modal_mask,
                silent_cap,
            ) = _compute_block_capabilities()
            if not ok:
                return orig_process_commands(commands, need_ack)

            if len(commands) == 1:
                s0 = commands[0].lstrip()
                if not s0 or s0[0] not in "GgMmNnSsEe;":
                    return orig_process_commands(commands, need_ack)

            raw_block = ("\n".join(commands) + "\n").encode("utf-8", "surrogateescape")
            total_len = len(raw_block)
            raw_buf = ffi.from_buffer(raw_block)
            debug_comments = 1 if root_logger.isEnabledFor(logging.DEBUG) else 0
            has_out_cbs = bool(gcode.output_callbacks)
            st_out = self._state_out_c
            res_out = self._res_out_c

            byte_cursor = 0
            while byte_cursor < total_len:
                if byte_cursor > 0:
                    (
                        ok,
                        bm_active,
                        eo_active,
                        arc_ok,
                        modal_mask,
                        silent_cap,
                    ) = _compute_block_capabilities()
                    if not ok:
                        rem_text = raw_block[byte_cursor:-1].decode(
                            "utf-8", "surrogateescape"
                        )
                        return orig_process_commands(rem_text.split("\n"), need_ack)

                if th.can_pause:
                    curtime = th.reactor.monotonic()
                    est_pt = th.mcu.estimated_print_time(curtime)
                    pause_pt = est_pt + th.buffer_time_high
                    if th.print_time > pause_pt:
                        th._check_pause()
                        curtime = th.reactor.monotonic()
                        est_pt = th.mcu.estimated_print_time(curtime)
                        pause_pt = est_pt + th.buffer_time_high
                else:
                    pause_pt = 1e30

                self._sync_engine_config(
                    bm_transform_active=bm_active,
                    eo_transform_active=eo_active,
                    arc_ok=arc_ok,
                    modal_mask=modal_mask,
                    silent_accel_cap=silent_cap,
                )
                self._push_state_to_engine(eo_transform_active=eo_active)
                prime_min_pt, prime_ctx = self._calc_prime_context()

                lib.k2fast_engine_process_block(
                    self._engine,
                    raw_buf + byte_cursor,
                    total_len - byte_cursor,
                    1,
                    debug_comments,
                    prime_min_pt,
                    pause_pt,
                    st_out,
                    res_out,
                )
                consumed = int(res_out.consumed_bytes)
                lines_done = int(res_out.lines_processed)
                stop_reason = int(res_out.stop_reason)
                self._apply_engine_output(
                    st_out, res_out, sync_gcode=True, prime_ctx=prime_ctx
                )
                byte_cursor += consumed

                if need_ack and has_out_cbs and lines_done > 0:
                    for _ in range(lines_done):
                        gcode.respond_raw("ok")

                if stop_reason == K2FAST_STOP_BLOCK_DONE:
                    if th.print_time > th.need_check_pause:
                        th._check_pause()
                    break
                if stop_reason == K2FAST_STOP_BUFFER_FULL:
                    th._check_pause()
                    continue
                if stop_reason == K2FAST_STOP_CALLBACKS_FULL:
                    if th.print_time > th.need_check_pause:
                        th._check_pause()
                    continue

                # K2FAST_STOP_FALLBACK_LINE: execute the single line at `byte_cursor` via Python
                if th.print_time > th.need_check_pause:
                    th._check_pause()
                nl_pos = raw_block.find(b"\n", byte_cursor)
                if nl_pos < 0:
                    nl_pos = total_len
                fb_line = raw_block[byte_cursor:nl_pos].decode(
                    "utf-8", "surrogateescape"
                )
                orig_process_commands([fb_line], need_ack)
                byte_cursor = nl_pos + 1

        gcode._process_commands = fast_process_commands
        self._restore_callbacks.append(
            lambda: setattr(gcode, "_process_commands", orig_process_commands)
        )

        # 3. Zero-Python `virtual_sdcard.work_handler` 32 KiB raw byte-block streamer
        if v_sd is not None:
            orig_sd_work_handler = v_sd.work_handler

            def fast_sd_work_handler(eventtime):
                if not self.enabled or self._engine is None:
                    return orig_sd_work_handler(eventtime)
                cur_file = v_sd.current_file
                if cur_file is None:
                    return orig_sd_work_handler(eventtime)
                try:
                    fd = cur_file.fileno()
                except Exception:
                    return orig_sd_work_handler(eventtime)

                logging.info(
                    "Starting SD card print (position %d) [k2fast direct trapq]",
                    v_sd.file_position,
                )
                v_sd.reactor.unregister_timer(v_sd.work_timer)
                try:
                    cur_file.seek(v_sd.file_position)
                except Exception:
                    logging.exception("virtual_sdcard seek")
                    v_sd.work_timer = None
                    return v_sd.reactor.NEVER

                v_sd.print_stats.note_start()
                gcode_mutex = v_sd.gcode.get_mutex()
                error_message = None
                raw_chunk = b""
                chunk_base_pos = v_sd.file_position
                chunk_off = 0
                st_out = self._state_out_c
                res_out = self._res_out_c

                while not v_sd.must_pause_work:
                    if chunk_off >= len(raw_chunk):
                        try:
                            raw_chunk = os.pread(fd, _SD_BLOCK_BYTES, v_sd.file_position)
                        except Exception:
                            logging.exception("virtual_sdcard pread")
                            break
                        if not raw_chunk:
                            v_sd.current_file.close()
                            v_sd.current_file = None
                            logging.info("Finished SD card print")
                            v_sd.gcode.respond_raw("Done printing file")
                            break

                        # Handle rare single line > 32 KiB or trailing unterminated EOF fragment
                        if b"\n" not in raw_chunk:
                            scan_pos = v_sd.file_position + len(raw_chunk)
                            pieces = [raw_chunk]
                            found_nl = False
                            eof_hit = False
                            read_err = False
                            while not found_nl:
                                try:
                                    more = os.pread(fd, _SD_BLOCK_BYTES, scan_pos)
                                except Exception:
                                    logging.exception("virtual_sdcard pread")
                                    read_err = True
                                    break
                                if not more:
                                    eof_hit = True
                                    break
                                pieces.append(more)
                                scan_pos += len(more)
                                if b"\n" in more:
                                    found_nl = True
                            if read_err:
                                break
                            if eof_hit and not found_nl:
                                # Matches upstream virtual_sdcard: unterminated final partial_input at EOF
                                v_sd.current_file.close()
                                v_sd.current_file = None
                                logging.info("Finished SD card print")
                                v_sd.gcode.respond_raw("Done printing file")
                                break
                            raw_chunk = b"".join(pieces)

                        chunk_base_pos = v_sd.file_position
                        chunk_off = 0
                        v_sd.reactor.pause(v_sd.reactor.NOW)
                        if v_sd.must_pause_work:
                            break

                    if gcode_mutex.test():
                        v_sd.reactor.pause(v_sd.reactor.monotonic() + 0.050)
                        continue

                    (
                        ok,
                        bm_active,
                        eo_active,
                        arc_ok,
                        modal_mask,
                        silent_cap,
                    ) = _compute_block_capabilities()
                    if ok:
                        if th.can_pause:
                            curtime = th.reactor.monotonic()
                            est_pt = th.mcu.estimated_print_time(curtime)
                            pause_pt = est_pt + th.buffer_time_high
                            if th.print_time > pause_pt:
                                th._check_pause()
                                continue
                        else:
                            pause_pt = 1e30

                        debug_comments = (
                            1 if root_logger.isEnabledFor(logging.DEBUG) else 0
                        )
                        v_sd.cmd_from_sd = True
                        block_failed = False
                        try:
                            with gcode_mutex:
                                self._sync_engine_config(
                                    bm_transform_active=bm_active,
                                    eo_transform_active=eo_active,
                                    arc_ok=arc_ok,
                                    modal_mask=modal_mask,
                                    silent_accel_cap=silent_cap,
                                )
                                self._push_state_to_engine(eo_transform_active=eo_active)
                                prime_min_pt, prime_ctx = self._calc_prime_context()
                                buf_ptr = ffi.from_buffer(raw_chunk) + chunk_off
                                rem_len = len(raw_chunk) - chunk_off
                                lib.k2fast_engine_process_block(
                                    self._engine,
                                    buf_ptr,
                                    rem_len,
                                    1,
                                    debug_comments,
                                    prime_min_pt,
                                    pause_pt,
                                    st_out,
                                    res_out,
                                )
                                consumed = int(res_out.consumed_bytes)
                                stop_reason = int(res_out.stop_reason)
                                had_moves = bool(
                                    (res_out.g1_moves or res_out.arc_segments)
                                    and not st_out.eo_in_excluded_region
                                )
                                self._apply_engine_output(
                                    st_out, res_out, sync_gcode=True, prime_ctx=prime_ctx
                                )
                                if consumed > 0:
                                    chunk_off += consumed
                                    new_fpos = chunk_base_pos + chunk_off
                                    v_sd.file_position = new_fpos
                                    v_sd.next_file_position = new_fpos
                                    self.fast_sd_bytes += consumed
                                    self.fast_sd_blocks += 1
                                    if had_moves:
                                        plr_owner = getattr(v_sd.gcode, "_owner", None)
                                        if plr_owner is not None:
                                            plr_owner.after_line("G1")
                        except v_sd.gcode.error as exc:
                            error_message = str(exc)
                            block_failed = True
                            try:
                                v_sd.gcode.run_script(v_sd.on_error_gcode.render())
                            except Exception:
                                logging.exception("virtual_sdcard on_error")
                        except Exception:
                            logging.exception("virtual_sdcard fast block dispatch")
                            block_failed = True
                        finally:
                            v_sd.cmd_from_sd = False
                        if block_failed:
                            break

                        if stop_reason == K2FAST_STOP_BUFFER_FULL:
                            th._check_pause()
                            continue
                        if stop_reason == K2FAST_STOP_CALLBACKS_FULL:
                            if th.print_time > th.need_check_pause:
                                th._check_pause()
                            continue
                        if stop_reason == K2FAST_STOP_BLOCK_DONE:
                            if th.print_time > th.need_check_pause:
                                th._check_pause()
                            # Any remaining bytes after `consumed` are a partial line without `\n`;
                            # trigger fresh pread starting at `v_sd.file_position`.
                            chunk_off = len(raw_chunk)
                            continue
                        # K2FAST_STOP_FALLBACK_LINE falls through to single-line Python execution
                        if th.print_time > th.need_check_pause:
                            th._check_pause()

                    # Single-line Python fallback (macros, M106, M204, SET_VELOCITY_LIMIT, ExcludeObject, errors)
                    nl_idx = raw_chunk.find(b"\n", chunk_off)
                    if nl_idx < 0:
                        chunk_off = len(raw_chunk)
                        continue

                    line_bytes = raw_chunk[chunk_off:nl_idx]
                    next_file_position = v_sd.file_position + (nl_idx - chunk_off) + 1
                    if line_bytes.endswith(b"\r"):
                        # Note: io.open(..., newline='') in upstream virtual_sdcard keeps '\r'
                        pass
                    line = line_bytes.decode("utf-8", "surrogateescape")

                    v_sd.cmd_from_sd = True
                    v_sd.next_file_position = next_file_position
                    v_sd._k2fast_in_sd_fallback = True
                    try:
                        v_sd.gcode.run_script(line)
                    except v_sd.gcode.error as exc:
                        error_message = str(exc)
                        v_sd._k2fast_in_sd_fallback = False
                        try:
                            v_sd.gcode.run_script(v_sd.on_error_gcode.render())
                        except Exception:
                            logging.exception("virtual_sdcard on_error")
                        break
                    except Exception:
                        v_sd._k2fast_in_sd_fallback = False
                        logging.exception("virtual_sdcard dispatch")
                        break
                    v_sd._k2fast_in_sd_fallback = False
                    v_sd.cmd_from_sd = False
                    v_sd.file_position = v_sd.next_file_position

                    if v_sd.next_file_position != next_file_position:
                        raw_chunk = b""
                        chunk_off = 0
                    else:
                        chunk_off = nl_idx + 1

                if v_sd.current_file is not None:
                    try:
                        v_sd.current_file.seek(v_sd.file_position)
                    except Exception:
                        pass
                logging.info("Exiting SD card print (position %d)", v_sd.file_position)
                v_sd.work_timer = None
                v_sd.cmd_from_sd = False
                v_sd._k2fast_in_sd_fallback = False
                if error_message is not None:
                    v_sd.print_stats.note_error(error_message)
                elif v_sd.current_file is not None:
                    v_sd.print_stats.note_pause()
                else:
                    v_sd.print_stats.note_complete()
                return v_sd.reactor.NEVER

            v_sd.work_handler = fast_sd_work_handler
            self._restore_callbacks.append(
                lambda: setattr(v_sd, "work_handler", orig_sd_work_handler)
            )

    # -----------------------------------------------------------------------
    # Auxiliary / Fallback Component Hooks (BedMesh, Arcs, Stateless Harness)
    # -----------------------------------------------------------------------

    def _patch_bed_mesh(self, bm):
        zmesh_cls = None
        if bm.z_mesh is not None:
            zmesh_cls = bm.z_mesh.__class__
            self._get_or_build_flat_mesh(bm.z_mesh)
        else:
            import sys
            bm_mod = sys.modules.get(bm.__class__.__module__)
            if bm_mod is not None:
                zmesh_cls = getattr(bm_mod, "ZMesh", None)
        if zmesh_cls is not None:
            _install_zmesh_class_hooks(zmesh_cls)

        ffi = self.ffi
        lib = self.lib
        orig_move = bm.move
        prev_c = ffi.new("double[4]")
        next_c = ffi.new("double[4]")
        split_cap = [128]
        split_out_c = [ffi.new("double[]", 128 * 4)]

        def fast_bm_move(newpos, speed):
            if not self.enabled or len(newpos) != 4 or len(bm.last_position) != 4:
                return orig_move(newpos, speed)
            z_mesh = bm.z_mesh
            factor = bm.get_z_factor(newpos[2])
            if z_mesh is None or not factor:
                x, y, z = newpos[0], newpos[1], newpos[2]
                if bm.log_fade_complete:
                    bm.log_fade_complete = False
                    logging.info(
                        "bed_mesh fade complete: Current Z: %.4f fade_target: %.4f "
                        % (z, bm.fade_target)
                    )
                bm.toolhead.move([x, y, z + bm.fade_target, newpos[3]], speed)
                bm.last_position[:] = newpos
                return

            flat_c = self._get_or_build_flat_mesh(z_mesh)
            if flat_c is None:
                return orig_move(newpos, speed)

            lp = bm.last_position
            prev_c[0] = lp[0]
            prev_c[1] = lp[1]
            prev_c[2] = lp[2]
            prev_c[3] = lp[3]
            next_c[0] = newpos[0]
            next_c[1] = newpos[1]
            next_c[2] = newpos[2]
            next_c[3] = newpos[3]

            splitter = bm.splitter
            offsets = z_mesh.mesh_offsets
            cap = split_cap[0]
            out_c = split_out_c[0]
            n_pts = int(
                lib.k2fast_mesh_split_move(
                    flat_c,
                    z_mesh.mesh_x_count,
                    z_mesh.mesh_y_count,
                    z_mesh.mesh_x_min,
                    z_mesh.mesh_x_dist,
                    z_mesh.mesh_y_min,
                    z_mesh.mesh_y_dist,
                    offsets[0],
                    offsets[1],
                    splitter.fade_offset,
                    factor,
                    splitter.move_check_distance,
                    splitter.split_delta_z,
                    prev_c,
                    next_c,
                    4,
                    out_c,
                    cap,
                )
            )
            if n_pts < 0:
                return orig_move(newpos, speed)
            if n_pts > cap:
                cap = max(n_pts, cap * 2)
                out_c = ffi.new("double[]", cap * 4)
                split_cap[0] = cap
                split_out_c[0] = out_c
                n_pts = int(
                    lib.k2fast_mesh_split_move(
                        flat_c,
                        z_mesh.mesh_x_count,
                        z_mesh.mesh_y_count,
                        z_mesh.mesh_x_min,
                        z_mesh.mesh_x_dist,
                        z_mesh.mesh_y_min,
                        z_mesh.mesh_y_dist,
                        offsets[0],
                        offsets[1],
                        splitter.fade_offset,
                        factor,
                        splitter.move_check_distance,
                        splitter.split_delta_z,
                        prev_c,
                        next_c,
                        4,
                        out_c,
                        cap,
                    )
                )

            th_move = bm.toolhead.move
            if n_pts == 1:
                th_move([out_c[0], out_c[1], out_c[2], out_c[3]], speed)
            else:
                pts = ffi.unpack(out_c, n_pts * 4)
                for b in range(0, n_pts * 4, 4):
                    th_move(pts[b : b + 4], speed)

            bm.last_position[:] = newpos
            self.fast_mesh_splits += n_pts

        bm.move = fast_bm_move
        gm = self.gcode_move
        if gm.move_transform is bm:
            gm.move_with_transform = fast_bm_move

        def _restore_bm():
            bm.move = orig_move
            if gm.move_transform is bm:
                gm.move_with_transform = orig_move

        self._restore_callbacks.append(_restore_bm)

    def _patch_gcode_arcs(self, arc_obj):
        ffi = self.ffi
        lib = self.lib
        gm = self.gcode_move
        orig_plan_arc = arc_obj.planArc
        orig_gm_cmd_g1 = gm.cmd_G1

        cur_c = ffi.new("double[4]")
        tgt_c = ffi.new("double[3]")
        ofs_c = ffi.new("double[2]")
        has_e_move_c = ffi.new("int32_t *")
        arc_cap = [512]
        arc_out_c = [ffi.new("double[]", 512 * 4)]

        def _exec_arc_native(
            current_pos,
            target_pos,
            offset_0,
            offset_1,
            plane,
            clockwise,
            has_e,
            e_val,
            has_f,
            f_val,
            absolut_extrude,
            err_cmdline_fn,
            direct_gm,
        ):
            cur_c[0] = current_pos[0]
            cur_c[1] = current_pos[1]
            cur_c[2] = current_pos[2]
            cur_c[3] = current_pos[3]
            tgt_c[0] = target_pos[0]
            tgt_c[1] = target_pos[1]
            tgt_c[2] = target_pos[2]
            ofs_c[0] = offset_0
            ofs_c[1] = offset_1

            res = arc_obj.mm_per_arc_segment
            dev = getattr(arc_obj, "max_deviation", 0.0)
            cap = arc_cap[0]
            out_c = arc_out_c[0]
            n_segs = int(
                lib.k2fast_plan_arc(
                    cur_c,
                    tgt_c,
                    ofs_c,
                    plane,
                    1 if clockwise else 0,
                    1,
                    has_e,
                    e_val,
                    1 if absolut_extrude else 0,
                    res,
                    dev,
                    out_c,
                    cap,
                    has_e_move_c,
                )
            )
            if n_segs <= 0:
                return -1
            if n_segs > cap:
                cap = max(n_segs, cap * 2)
                out_c = ffi.new("double[]", cap * 4)
                arc_cap[0] = cap
                arc_out_c[0] = out_c
                n_segs = int(
                    lib.k2fast_plan_arc(
                        cur_c,
                        tgt_c,
                        ofs_c,
                        plane,
                        1 if clockwise else 0,
                        1,
                        has_e,
                        e_val,
                        1 if absolut_extrude else 0,
                        res,
                        dev,
                        out_c,
                        cap,
                        has_e_move_c,
                    )
                )

            pts = ffi.unpack(out_c, n_segs * 4)
            has_e_move = bool(has_e_move_c[0])

            if direct_gm:
                last_pos = gm.last_position
                base_pos = gm.base_position
                bx, by, bz, be = base_pos[0], base_pos[1], base_pos[2], base_pos[3]
                ef = gm.extrude_factor
                if has_f:
                    if f_val <= 0.0:
                        last_pos[0] = pts[0] + bx
                        last_pos[1] = pts[1] + by
                        last_pos[2] = pts[2] + bz
                        if has_e_move:
                            if absolut_extrude:
                                last_pos[3] = pts[3] * ef + be
                            else:
                                last_pos[3] += pts[3] * ef
                        raise self.gcode.error(
                            "Invalid speed in '%s'" % (err_cmdline_fn(),)
                        )
                    gm.speed = f_val * gm.speed_factor
                speed = gm.speed
                move_fn = gm.move_with_transform

                for b in range(0, n_segs * 4, 4):
                    last_pos[0] = pts[b] + bx
                    last_pos[1] = pts[b + 1] + by
                    last_pos[2] = pts[b + 2] + bz
                    if has_e_move:
                        if absolut_extrude:
                            last_pos[3] = pts[b + 3] * ef + be
                        else:
                            last_pos[3] += pts[b + 3] * ef
                    move_fn(last_pos, speed)
            else:
                create_cmd = arc_obj.gcode.create_gcode_command
                sink_g1 = arc_obj.gcode_move.cmd_G1
                for b in range(0, n_segs * 4, 4):
                    g1_params = {"X": pts[b], "Y": pts[b + 1], "Z": pts[b + 2]}
                    if has_e_move:
                        g1_params["E"] = pts[b + 3]
                    if has_f:
                        g1_params["F"] = f_val
                    sink_g1(create_cmd("G1", "G1", g1_params))

            self.fast_arc_segments += n_segs
            return n_segs

        def fast_plan_arc(
            currentPos,
            targetPos,
            offset,
            clockwise,
            gcmd,
            absolut_extrude,
            alpha_axis,
            beta_axis,
            helical_axis,
        ):
            if not self.enabled:
                return orig_plan_arc(
                    currentPos,
                    targetPos,
                    offset,
                    clockwise,
                    gcmd,
                    absolut_extrude,
                    alpha_axis,
                    beta_axis,
                    helical_axis,
                )
            plane = _PLANE_FROM_AXES.get((alpha_axis, beta_axis, helical_axis))
            if plane is None:
                return orig_plan_arc(
                    currentPos,
                    targetPos,
                    offset,
                    clockwise,
                    gcmd,
                    absolut_extrude,
                    alpha_axis,
                    beta_axis,
                    helical_axis,
                )

            as_e = gcmd.get_float("E", None)
            as_f = gcmd.get_float("F", None)
            direct_gm = (
                arc_obj.gcode_move is gm
                and gm.cmd_G1 == orig_gm_cmd_g1
                and gm.axis_map == _STD_AXIS_MAP
                and gm.absolute_coord
            )
            rc = _exec_arc_native(
                currentPos,
                targetPos,
                offset[0],
                offset[1],
                plane,
                clockwise,
                1 if as_e is not None else 0,
                float(as_e) if as_e is not None else 0.0,
                as_f is not None,
                float(as_f) if as_f is not None else 0.0,
                absolut_extrude,
                gcmd.get_commandline,
                direct_gm,
            )
            if rc < 0:
                return orig_plan_arc(
                    currentPos,
                    targetPos,
                    offset,
                    clockwise,
                    gcmd,
                    absolut_extrude,
                    alpha_axis,
                    beta_axis,
                    helical_axis,
                )

        self._exec_arc_native = _exec_arc_native
        arc_obj.planArc = fast_plan_arc
        self._restore_callbacks.append(
            lambda: setattr(arc_obj, "planArc", orig_plan_arc)
        )

    def _patch_lookahead(self, toolhead):
        la = toolhead.lookahead
        orig_add_move = la.add_move
        orig_flush = la.flush
        scratch = _LookaheadScratch(self.ffi)

        import sys
        th_mod = sys.modules.get(toolhead.__class__.__module__)
        flush_time_const = getattr(th_mod, "LOOKAHEAD_FLUSH_TIME", 0.150)

        def _can_use_native_la():
            if not self.enabled:
                return False
            eas = toolhead.extra_axes
            return len(eas) == 1 and _is_standard_extra_axis(eas[0])

        def _sync_pending_python_junctions():
            queue = la.queue
            for i in range(1, len(queue)):
                m = queue[i]
                if getattr(m, "_k2fast_need_junc", False):
                    m.calc_junction(queue[i - 1])
                    m._k2fast_need_junc = False

        def fast_add_move(move):
            if not _can_use_native_la():
                _sync_pending_python_junctions()
                return orig_add_move(move)
            queue = la.queue
            queue.append(move)
            if len(queue) == 1:
                return
            move._k2fast_need_junc = True
            la.junction_flush -= move.min_move_t
            return la.junction_flush <= 0.0

        def fast_flush(lazy=False):
            if not _can_use_native_la():
                _sync_pending_python_junctions()
                return orig_flush(lazy=lazy)
            ea0 = toolhead.extra_axes[0]
            icv = getattr(ea0, "instant_corner_v", -1.0)
            res = lookahead_flush(
                la,
                lazy=lazy,
                extruder_icv=icv,
                _scratch=scratch,
                _set_flush_time=flush_time_const,
            )
            if res:
                self.fast_lookahead_flushes += 1
            return res

        la.add_move = fast_add_move
        la.flush = fast_flush

        def _restore_la():
            _sync_pending_python_junctions()
            la.add_move = orig_add_move
            la.flush = orig_flush

        self._restore_callbacks.append(_restore_la)

    def _patch_gcode_dispatch(self, gcode, gm, arc_obj):
        lib = self.lib
        parsed_c = self.ffi.new("K2FastGcodeLine *")
        orig_process_commands = gcode._process_commands
        expected_cmd_g1 = gm.cmd_G1
        expected_cmd_g2 = arc_obj.cmd_G2 if arc_obj is not None else None
        expected_cmd_g3 = arc_obj.cmd_G3 if arc_obj is not None else None
        exec_arc = getattr(self, "_exec_arc_native", None)
        printer = self.printer
        root_logger = logging.getLogger()

        def fast_process_commands(commands, need_ack=True):
            if (
                not self.enabled
                or not gcode.is_printer_ready
                or not gm.is_printer_ready
                or gm.axis_map != _STD_AXIS_MAP
            ):
                return orig_process_commands(commands, need_ack)

            handlers = gcode.gcode_handlers
            g1_ok = (
                handlers.get("G1") == expected_cmd_g1
                and handlers.get("G0") == expected_cmd_g1
            )
            if not g1_ok:
                return orig_process_commands(commands, need_ack)

            arc_ok = (
                arc_obj is not None
                and exec_arc is not None
                and handlers.get("G2") == expected_cmd_g2
                and handlers.get("G3") == expected_cmd_g3
            )
            debug_log = root_logger.isEnabledFor(logging.DEBUG)
            parse_fn = lib.k2fast_parse_gcode_line
            state_ok = True

            for line in commands:
                sline = line.strip()
                if not sline:
                    if need_ack:
                        gcode.respond_raw("ok")
                    continue
                c0 = sline[0]
                if c0 == ";":
                    if debug_log:
                        logging.debug(sline)
                    if need_ack:
                        gcode.respond_raw("ok")
                    continue
                if not state_ok or c0 not in "GgNn":
                    orig_process_commands([line], need_ack)
                    state_ok = (
                        self.enabled
                        and gcode.is_printer_ready
                        and gm.is_printer_ready
                        and gm.axis_map == _STD_AXIS_MAP
                        and handlers.get("G1") == expected_cmd_g1
                        and handlers.get("G0") == expected_cmd_g1
                    )
                    continue

                raw = sline.encode("utf-8", "surrogateescape")
                if parse_fn(raw, len(raw), parsed_c) != 1:
                    orig_process_commands([line], need_ack)
                    state_ok = (
                        self.enabled
                        and gcode.is_printer_ready
                        and gm.is_printer_ready
                        and gm.axis_map == _STD_AXIS_MAP
                        and handlers.get("G1") == expected_cmd_g1
                        and handlers.get("G0") == expected_cmd_g1
                    )
                    continue

                cmd = int(parsed_c.cmd)
                mask = int(parsed_c.mask)

                if cmd <= 1:
                    if mask & ~_MASK_XYZEF:
                        orig_process_commands([line], need_ack)
                        continue
                    if (mask & K2FAST_MASK_F) and parsed_c.f <= 0.0:
                        orig_process_commands([line], need_ack)
                        continue
                    try:
                        last_pos = gm.last_position
                        base_pos = gm.base_position
                        if gm.absolute_coord:
                            if mask & K2FAST_MASK_X:
                                last_pos[0] = parsed_c.x + base_pos[0]
                            if mask & K2FAST_MASK_Y:
                                last_pos[1] = parsed_c.y + base_pos[1]
                            if mask & K2FAST_MASK_Z:
                                last_pos[2] = parsed_c.z + base_pos[2]
                        else:
                            if mask & K2FAST_MASK_X:
                                last_pos[0] += parsed_c.x
                            if mask & K2FAST_MASK_Y:
                                last_pos[1] += parsed_c.y
                            if mask & K2FAST_MASK_Z:
                                last_pos[2] += parsed_c.z
                        if mask & K2FAST_MASK_E:
                            ev = parsed_c.e * gm.extrude_factor
                            if gm.absolute_coord and gm.absolute_extrude:
                                last_pos[3] = ev + base_pos[3]
                            else:
                                last_pos[3] += ev
                        if mask & K2FAST_MASK_F:
                            gm.speed = parsed_c.f * gm.speed_factor
                        gm.move_with_transform(last_pos, gm.speed)
                    except gcode.error as exc:
                        gcode._respond_error(str(exc))
                        printer.send_event("gcode:command_error")
                        if not need_ack:
                            raise
                    except Exception:
                        cname = "G0" if cmd == 0 else "G1"
                        msg = 'Internal error on command:"%s"' % (cname,)
                        logging.exception(msg)
                        printer.invoke_shutdown(msg)
                        gcode._respond_error(msg)
                        if not need_ack:
                            raise
                    if need_ack:
                        gcode.respond_raw("ok")
                    self.fast_g1_moves += 1
                    continue

                if (
                    arc_ok
                    and gm.absolute_coord
                    and (mask & ~_MASK_ARC_ALLOWED) == 0
                    and not ((mask & K2FAST_MASK_F) and parsed_c.f <= 0.0)
                ):
                    plane = arc_obj.plane
                    if plane == 0:
                        o0 = parsed_c.i if (mask & K2FAST_MASK_I) else 0.0
                        o1 = parsed_c.j if (mask & K2FAST_MASK_J) else 0.0
                    elif plane == 1:
                        o0 = parsed_c.i if (mask & K2FAST_MASK_I) else 0.0
                        o1 = parsed_c.k if (mask & K2FAST_MASK_K) else 0.0
                    else:
                        o0 = parsed_c.j if (mask & K2FAST_MASK_J) else 0.0
                        o1 = parsed_c.k if (mask & K2FAST_MASK_K) else 0.0

                    if o0 != 0.0 or o1 != 0.0:
                        lp = gm.last_position
                        bp = gm.base_position
                        cur_gpos = [
                            lp[0] - bp[0],
                            lp[1] - bp[1],
                            lp[2] - bp[2],
                            (lp[3] - bp[3]) / gm.extrude_factor,
                        ]
                        tgt_gpos = [
                            parsed_c.x if (mask & K2FAST_MASK_X) else cur_gpos[0],
                            parsed_c.y if (mask & K2FAST_MASK_Y) else cur_gpos[1],
                            parsed_c.z if (mask & K2FAST_MASK_Z) else cur_gpos[2],
                        ]
                        try:
                            rc = exec_arc(
                                cur_gpos,
                                tgt_gpos,
                                o0,
                                o1,
                                plane,
                                cmd == K2FAST_CMD_G2,
                                1 if (mask & K2FAST_MASK_E) else 0,
                                parsed_c.e if (mask & K2FAST_MASK_E) else 0.0,
                                bool(mask & K2FAST_MASK_F),
                                parsed_c.f if (mask & K2FAST_MASK_F) else 0.0,
                                gm.absolute_extrude,
                                lambda s=sline: s,
                                True,
                            )
                        except gcode.error as exc:
                            gcode._respond_error(str(exc))
                            printer.send_event("gcode:command_error")
                            if not need_ack:
                                raise
                            rc = 0
                        except Exception:
                            cname = "G2" if cmd == K2FAST_CMD_G2 else "G3"
                            msg = 'Internal error on command:"%s"' % (cname,)
                            logging.exception(msg)
                            printer.invoke_shutdown(msg)
                            gcode._respond_error(msg)
                            if not need_ack:
                                raise
                            rc = 0
                        if rc >= 0:
                            if need_ack:
                                gcode.respond_raw("ok")
                            continue

                orig_process_commands([line], need_ack)

        gcode._process_commands = fast_process_commands
        self._restore_callbacks.append(
            lambda: setattr(gcode, "_process_commands", orig_process_commands)
        )


def load_config(config):
    return K2FastPath(config)
