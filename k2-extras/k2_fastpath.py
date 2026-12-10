# Real-time print-motion, arc, bed-mesh, G-code parser & lookahead CFFI
# accelerator for Klipper on Creality K2 / K2 Plus (CPU1).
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

K2FAST_ABI_EXPECTED = 1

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
            logging.info("k2_fastpath: loaded native %s", _LIB_PATH)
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


def lookahead_flush(lookahead_queue, lazy=False, extruder_icv=1.0, _scratch=None, _set_flush_time=0.150):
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
    u32s = scratch.u32s_c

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

    def _patched_lagrange(self, z_matrix):
        fp = _ACTIVE_FASTPATH
        if fp is None or not fp.native_loaded or not fp.enabled:
            self._k2fast_flat_c = None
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
        fp.fast_mesh_builds += 1

    def _patched_bicubic(self, z_matrix):
        fp = _ACTIVE_FASTPATH
        if fp is None or not fp.native_loaded or not fp.enabled:
            self._k2fast_flat_c = None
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
        fp.fast_mesh_builds += 1

    def _patched_direct(self, z_matrix):
        orig_direct(self, z_matrix)
        self._k2fast_flat_c = None

    def _patched_set_zero_reference(self, xpos, ypos):
        orig_set_zref(self, xpos, ypos)
        self._k2fast_flat_c = None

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
# Klipper `[k2_fastpath]` Extra
# ---------------------------------------------------------------------------

def _is_standard_extra_axis(ea):
    cls_name = ea.__class__.__name__
    return cls_name in ("PrinterExtruder", "DummyExtruder")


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

        self._restore_callbacks = []

        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command(
            "FASTPATH_STATUS",
            self.cmd_FASTPATH_STATUS,
            desc=self.cmd_FASTPATH_STATUS_help,
        )

        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.printer.register_event_handler(
            "klippy:disconnect", self._handle_disconnect
        )

    cmd_FASTPATH_STATUS_help = "Report k2_fastpath native CFFI status and counters"

    def cmd_FASTPATH_STATUS(self, gcmd):
        gcmd.respond_info(
            "k2_fastpath: native_loaded=%s enabled=%s lib=%s "
            "g1_moves=%d mesh_splits=%d arc_segments=%d lookahead_flushes=%d"
            % (
                self.native_loaded,
                self.enabled,
                self.lib_path or "none",
                self.fast_g1_moves,
                self.fast_mesh_splits,
                self.fast_arc_segments,
                self.fast_lookahead_flushes,
            )
        )

    def get_status(self, eventtime=None):
        return {
            "native_loaded": self.native_loaded,
            "enabled": self.enabled,
            "lib_path": self.lib_path or "",
            "fast_g1_moves": self.fast_g1_moves,
            "fast_mesh_splits": self.fast_mesh_splits,
            "fast_arc_segments": self.fast_arc_segments,
            "fast_lookahead_flushes": self.fast_lookahead_flushes,
        }

    def set_enabled(self, enabled):
        global _ACTIVE_FASTPATH
        self.enabled = bool(enabled)
        if self.enabled and self.native_loaded:
            _ACTIVE_FASTPATH = self
        elif _ACTIVE_FASTPATH is self and not self.enabled:
            _ACTIVE_FASTPATH = None

    def _handle_disconnect(self):
        global _ACTIVE_FASTPATH
        if _ACTIVE_FASTPATH is self:
            _ACTIVE_FASTPATH = None

    def uninstall(self):
        """Restore all patched instance methods (useful in side-by-side tests)."""
        global _ACTIVE_FASTPATH
        if _ACTIVE_FASTPATH is self:
            _ACTIVE_FASTPATH = None
        while self._restore_callbacks:
            cb = self._restore_callbacks.pop()
            cb()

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

        if self.bed_mesh is not None:
            self._patch_bed_mesh(self.bed_mesh)
        if self.gcode_arcs is not None:
            self._patch_gcode_arcs(self.gcode_arcs)
        self._patch_lookahead(self.toolhead)
        self._patch_gcode_dispatch(self.gcode, self.gcode_move, self.gcode_arcs)

        logging.info(
            "k2_fastpath: connected (bed_mesh=%s, gcode_arcs=%s, lookahead=True, gcode=True)",
            self.bed_mesh is not None,
            self.gcode_arcs is not None,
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

                # G2 / G3 fast direct dispatch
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
