"""Numerical parity (< 1e-9), edge-case fallback, hark_plr compatibility,
and performance benchmark suite for `k2fast` + `k2-extras/k2_fastpath.py`.

Works both directly from the repository checkout (assembling patched `klippy`
via `tools/assemble.py` into a temporary directory) and inside an already
assembled runtime tree (`nix flake check`).
"""

import collections
import importlib
import math
import os
import pathlib
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
_ASSEMBLED_TMPDIR = None


def _ensure_assembled_klippy():
    """Return path to assembled & patched `klippy/` directory."""
    global _ASSEMBLED_TMPDIR
    direct_klippy = ROOT / "klippy"
    if (direct_klippy / "klippy.py").is_file() and (
        direct_klippy / "extras" / "k2_fastpath.py"
    ).is_file():
        return direct_klippy

    if _ASSEMBLED_TMPDIR is None:
        _ASSEMBLED_TMPDIR = tempfile.TemporaryDirectory(prefix="k2fast-klippy-")
        out_dir = pathlib.Path(_ASSEMBLED_TMPDIR.name) / "tree"
        cmd = [
            sys.executable,
            str(ROOT / "tools" / "assemble.py"),
            "--source-root",
            str(ROOT),
            "--out",
            str(out_dir),
            "--skip-k2plus-regen",
        ]
        subprocess.run(cmd, check=True, capture_output=True, text=True)
    return pathlib.Path(_ASSEMBLED_TMPDIR.name) / "tree" / "klippy"


KLIPPY_DIR = _ensure_assembled_klippy()
if str(KLIPPY_DIR) not in sys.path:
    sys.path.insert(0, str(KLIPPY_DIR))

# Prefer release libk2fast.so if built and K2FAST_LIB is not already set.
if "K2FAST_LIB" not in os.environ:
    for _cand in (
        ROOT / "target" / "release" / "libk2fast.so",
        ROOT / "target" / "debug" / "libk2fast.so",
    ):
        if _cand.is_file():
            os.environ["K2FAST_LIB"] = str(_cand)
            break

gcode_mod = importlib.import_module("gcode")
toolhead_mod = importlib.import_module("toolhead")
gcode_move_mod = importlib.import_module("extras.gcode_move")
gcode_arcs_mod = importlib.import_module("extras.gcode_arcs")
bed_mesh_mod = importlib.import_module("extras.bed_mesh")
hark_plr_mod = importlib.import_module("extras.hark_plr")
k2_fastpath = importlib.import_module("extras.k2_fastpath")


# ---------------------------------------------------------------------------
# Lightweight Klipper Harness for Side-by-Side Pure-Python vs CFFI Runs
# ---------------------------------------------------------------------------

class _DummyMutex:
    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        return False

    def test(self):
        return False


class _AssertNoPause:
    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        return False


class _FakeReactor:
    NEVER = 9999999999.0
    NOW = 0.0

    def __init__(self):
        self.now = 100.0
        self.timers = []

    def monotonic(self):
        return self.now

    def mutex(self, is_locked=False):
        return _DummyMutex()

    def register_timer(self, cb, waketime=NEVER):
        t = [cb, waketime]
        self.timers.append(t)
        return t

    def update_timer(self, timer, waketime):
        timer[1] = waketime

    def unregister_timer(self, timer):
        if timer in self.timers:
            self.timers.remove(timer)

    def pause(self, waketime):
        if waketime > self.now:
            self.now = waketime
        return self.now

    def assert_no_pause(self):
        return _AssertNoPause()


class _FakeSection:
    error = Exception

    def __init__(self, printer, name, values=None, all_sections=None):
        self._printer = printer
        self._name = name
        self._values = dict(values or {})
        self._all_sections = all_sections or {name: self}

    def get_printer(self):
        return self._printer

    def get_name(self):
        return self._name

    def get(self, option, default=gcode_mod.GCodeCommand.sentinel):
        if option in self._values:
            return str(self._values[option])
        if default is gcode_mod.GCodeCommand.sentinel:
            raise KeyError(option)
        return default

    def getboolean(self, option, default=gcode_mod.GCodeCommand.sentinel):
        if option not in self._values:
            return default
        v = self._values[option]
        if isinstance(v, bool):
            return v
        return str(v).strip().lower() in ("1", "true", "yes", "on")

    def getint(self, option, default=gcode_mod.GCodeCommand.sentinel, minval=None, maxval=None):
        val = int(self._values[option]) if option in self._values else default
        return val

    def getfloat(
        self,
        option,
        default=gcode_mod.GCodeCommand.sentinel,
        minval=None,
        maxval=None,
        above=None,
        below=None,
    ):
        if option not in self._values:
            return default
        v = self._values[option]
        return None if v is None else float(v)

    def getfloatlist(self, option, default=None, count=None):
        if option not in self._values:
            return default
        v = self._values[option]
        if isinstance(v, (list, tuple)):
            return [float(x) for x in v]
        return [float(x.strip()) for x in str(v).split(",")]

    def getintlist(self, option, default=None):
        if option not in self._values:
            return default
        v = self._values[option]
        if isinstance(v, (list, tuple)):
            return [int(x) for x in v]
        return [int(x.strip()) for x in str(v).split(",")]

    def get_prefix_sections(self, prefix):
        return [s for k, s in self._all_sections.items() if k.startswith(prefix)]


class _FakeWebhooks:
    def register_endpoint(self, path, callback):
        pass


class _FakeProbe:
    def get_offsets(self, gcmd=None):
        return (0.0, 0.0, 0.0)


class _FakeExtruder:
    """Matches patched `PrinterExtruder` (`0006` + `0007`) for motion & lookahead."""

    def __init__(self, printer, instant_corner_v=1.0):
        self.__class__.__name__ = "PrinterExtruder"
        self.printer = printer
        self.name = "extruder"
        self.instant_corner_v = instant_corner_v
        self.max_e_velocity = 120.0
        self.max_e_accel = 5000.0
        self.max_e_dist = 200.0
        self.nozzle_diameter = 0.4
        self.filament_diameter = 1.75
        self.filament_area = math.pi * (0.5 * 1.75) ** 2
        self.max_extrude_ratio = (4.0 * 0.4 ** 2) / self.filament_area * 4.0
        self.max_flow = 0.0
        self.enable_pa_for_extrude_only_moves = False
        self.last_position = 0.0
        self.trapq_moves = []

    def get_name(self):
        return self.name

    def get_axis_gcode_id(self):
        return "E"

    def check_move(self, move, ea_index):
        axis_r = move.axes_r[ea_index]
        axis_d = move.axes_d[ea_index]
        if (not move.axes_d[0] and not move.axes_d[1]) or axis_r < 0.0:
            if abs(axis_d) > self.max_e_dist:
                raise self.printer.command_error("Extrude only move too long")
            inv_extrude_r = 1.0 / abs(axis_r)
            move.limit_speed(
                self.max_e_velocity * inv_extrude_r,
                self.max_e_accel * inv_extrude_r,
            )

    def calc_junction(self, prev_move, move, ea_index):
        diff_r = move.axes_r[ea_index] - prev_move.axes_r[ea_index]
        if diff_r:
            return (self.instant_corner_v / abs(diff_r)) ** 2
        return move.max_cruise_v2

    def process_move(self, print_time, move, ea_index):
        axis_r = move.axes_r[ea_index]
        accel = move.accel * axis_r
        start_v = move.start_v * axis_r
        cruise_v = move.cruise_v * axis_r
        can_pa = bool(
            axis_r > 0.0
            and (
                move.axes_d[0]
                or move.axes_d[1]
                or self.enable_pa_for_extrude_only_moves
            )
        )
        self.trapq_moves.append(
            (
                print_time,
                move.accel_t,
                move.cruise_t,
                move.decel_t,
                move.start_pos[ea_index],
                float(can_pa),
                start_v,
                cruise_v,
                accel,
            )
        )
        self.last_position = move.end_pos[ea_index]


class _HarnessToolHead:
    """Uses real Klipper `Move` + `LookAheadQueue` and records every `trapq_append`."""

    def __init__(
        self,
        printer,
        max_velocity=600.0,
        max_accel=12000.0,
        minimum_cruise_ratio=0.5,
        square_corner_velocity=8.0,
    ):
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.max_velocity = max_velocity
        self.max_accel = max_accel
        self.min_cruise_ratio = minimum_cruise_ratio
        self.square_corner_velocity = square_corner_velocity
        scv2 = square_corner_velocity ** 2
        self.junction_deviation = scv2 * (math.sqrt(2.0) - 1.0) / max_accel
        self.mcr_pseudo_accel = max_accel * (1.0 - minimum_cruise_ratio)

        self.lookahead = toolhead_mod.LookAheadQueue()
        self.commanded_pos = [0.0, 0.0, 0.0, 0.0]
        self.print_time = 10.0
        self.est_print_time = 0.0
        self.extruder = _FakeExtruder(printer, instant_corner_v=1.0)
        self.extra_axes = [self.extruder]
        self.trapq_moves = []
        self.raw_moves = []

    def get_position(self):
        return list(self.commanded_pos)

    def get_extra_axes(self):
        return [None, None, None] + self.extra_axes

    def get_extruder(self):
        return self.extruder

    def get_status(self, eventtime=None):
        return {
            "print_time": self.print_time,
            "estimated_print_time": self.est_print_time,
            "max_velocity": self.max_velocity,
            "max_accel": self.max_accel,
            "minimum_cruise_ratio": self.min_cruise_ratio,
            "square_corner_velocity": self.square_corner_velocity,
            "axis_minimum": (0.0, 0.0, -5.0, 0.0),
            "axis_maximum": (350.0, 350.0, 350.0, 0.0),
        }

    def wait_moves(self):
        self.flush()

    def limit_next_junction_speed(self, speed):
        last_move = self.lookahead.get_last()
        if last_move is not None:
            last_move.limit_next_junction_speed(speed)

    def move(self, newpos, speed):
        for axis, lim in ((0, 360.0), (1, 360.0), (2, 360.0)):
            if newpos[axis] < -10.0 or newpos[axis] > lim:
                ep = newpos
                raise self.printer.command_error(
                    "Move out of range: %.3f %.3f %.3f [%.3f]"
                    % (ep[0], ep[1], ep[2], ep[3])
                )
        self.raw_moves.append((tuple(newpos), float(speed)))
        move = toolhead_mod.Move(self, self.commanded_pos, newpos, speed)
        if not move.move_d:
            return
        for e_index, ea in enumerate(self.extra_axes):
            if move.axes_d[e_index + 3]:
                ea.check_move(move, e_index + 3)
        self.commanded_pos[:] = move.end_pos
        if self.lookahead.add_move(move):
            self._process_lookahead(lazy=True)

    def _process_lookahead(self, lazy=False):
        moves = self.lookahead.flush(lazy=lazy)
        if not moves:
            return
        next_move_time = self.print_time
        for move in moves:
            if move.is_kinematic_move:
                self.trapq_moves.append(
                    (
                        next_move_time,
                        move.accel_t,
                        move.cruise_t,
                        move.decel_t,
                        move.start_pos[0],
                        move.start_pos[1],
                        move.start_pos[2],
                        move.axes_r[0],
                        move.axes_r[1],
                        move.axes_r[2],
                        move.start_v,
                        move.cruise_v,
                        move.accel,
                    )
                )
            for e_index, ea in enumerate(self.extra_axes):
                if move.axes_d[e_index + 3]:
                    ea.process_move(next_move_time, move, e_index + 3)
            next_move_time = (
                next_move_time + move.accel_t + move.cruise_t + move.decel_t
            )
        self.print_time = max(self.print_time, next_move_time)

    def flush(self):
        self._process_lookahead(lazy=False)


class _HarnessPrinter:
    command_error = gcode_mod.CommandError
    config_error = Exception

    def __init__(self, use_fastpath=False, with_bed_mesh=True, with_arcs=True):
        self.reactor = _FakeReactor()
        self.objects = {}
        self.event_handlers = collections.defaultdict(list)
        self._is_shutdown = False
        self.start_args = {}

        self.objects["webhooks"] = _FakeWebhooks()
        self.objects["probe"] = _FakeProbe()
        self.gcode = gcode_mod.GCodeDispatch(self)
        self.objects["gcode"] = self.gcode
        self.responses = []
        self.gcode.register_output_handler(self.responses.append)

        self.toolhead = _HarnessToolHead(self)
        self.objects["toolhead"] = self.toolhead
        self.objects["extruder"] = self.toolhead.extruder

        gm_cfg = _FakeSection(self, "gcode_move")
        self.gcode_move = gcode_move_mod.load_config(gm_cfg)
        self.objects["gcode_move"] = self.gcode_move

        self.bed_mesh = None
        if with_bed_mesh:
            bm_cfg = _FakeSection(
                self,
                "bed_mesh",
                {
                    "mesh_min": "5, 5",
                    "mesh_max": "345, 345",
                    "probe_count": "6, 6",
                    "mesh_pps": "4, 4",
                    "algorithm": "bicubic",
                    "bicubic_tension": "0.2",
                    "fade_start": "1.0",
                    "fade_end": "10.0",
                    "move_check_distance": "5.0",
                    "split_delta_z": "0.025",
                },
            )
            self.bed_mesh = bed_mesh_mod.BedMesh(bm_cfg)
            self.objects["bed_mesh"] = self.bed_mesh

        self.gcode_arcs = None
        if with_arcs:
            arc_cfg = _FakeSection(
                self,
                "gcode_arcs",
                {"resolution": "1.0", "max_deviation": "0.01"},
            )
            self.gcode_arcs = gcode_arcs_mod.load_config(arc_cfg)
            self.objects["gcode_arcs"] = self.gcode_arcs

        self.fastpath = None
        if use_fastpath:
            fp_cfg = _FakeSection(self, "k2_fastpath", {"enabled": "True"})
            self.fastpath = k2_fastpath.load_config(fp_cfg)
            self.objects["k2_fastpath"] = self.fastpath

        self.send_event("klippy:connect")
        self.send_event("klippy:ready")

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return self.start_args

    def is_shutdown(self):
        return self._is_shutdown

    def invoke_shutdown(self, msg):
        self._is_shutdown = True

    def get_state_message(self):
        return ("Printer not ready", "startup")

    def register_event_handler(self, event, cb):
        self.event_handlers[event].append(cb)

    def send_event(self, event, *args):
        for cb in list(self.event_handlers.get(event, ())):
            cb(*args)

    def lookup_object(self, name, default=gcode_mod.GCodeCommand.sentinel):
        if name in self.objects:
            return self.objects[name]
        if default is gcode_mod.GCodeCommand.sentinel:
            raise KeyError(name)
        return default

    def load_object(self, config, name):
        return self.objects[name]

    def close(self):
        self.send_event("klippy:disconnect")
        if self.fastpath is not None:
            self.fastpath.uninstall()


def _make_9x9_probed_matrix():
    """Realistic 9x9 K2 Plus 350x350mm warped bed profile (saddle + dome + ripple)."""
    rows = []
    for j in range(9):
        v = (j / 8.0) * 2.0 - 1.0
        row = []
        for i in range(9):
            u = (i / 8.0) * 2.0 - 1.0
            z = (
                0.18 * (u * u - 0.6 * v * v)
                + 0.09 * u * v
                - 0.07 * math.cos(1.7 * u) * math.sin(1.3 * v)
                + 0.03 * u
                - 0.02 * v
            )
            row.append(round(z, 6))
        rows.append(row)
    return rows


def _build_zmesh_9x9_to_57x57(algo="bicubic", tension=0.2):
    params = collections.OrderedDict(
        [
            ("min_x", 5.0),
            ("max_x", 345.0),
            ("min_y", 5.0),
            ("max_y", 345.0),
            ("x_count", 9),
            ("y_count", 9),
            ("mesh_x_pps", 6),  # (9 - 1) * 6 + 9 = 57 -> 57x57 dense grid!
            ("mesh_y_pps", 6),
            ("algo", algo),
            ("tension", tension),
        ]
    )
    zm = bed_mesh_mod.ZMesh(params, "test_57x57_" + algo)
    zm.build_mesh(_make_9x9_probed_matrix())
    return zm


class K2FastFallbackAndAssemblyTest(unittest.TestCase):
    def test_assemble_tree_includes_k2_fastpath(self):
        if not (ROOT / "upstream" / "klipper" / "klippy" / "klippy.py").is_file():
            self.skipTest("Running inside pre-assembled unit-test tree")
        with tempfile.TemporaryDirectory() as td:
            out = pathlib.Path(td) / "assembled"
            subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "tools" / "assemble.py"),
                    "--source-root",
                    str(ROOT),
                    "--out",
                    str(out),
                    "--skip-k2plus-regen",
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            self.assertTrue((out / "klippy" / "extras" / "k2_fastpath.py").is_file())

    def test_graceful_noop_when_so_missing(self):
        with mock.patch.dict(
            os.environ,
            {"K2FAST_LIB": "/nonexistent/path/libk2fast.so"},
            clear=False,
        ):
            k2_fastpath.load_native(force_reload=True)
            try:
                p = _HarnessPrinter(use_fastpath=True)
                try:
                    self.assertFalse(p.fastpath.native_loaded)
                    p.gcode.run_script("G1 X15 Y25 Z0.4 E0.5 F6000\nFASTPATH_STATUS")
                    p.toolhead.flush()
                    self.assertEqual(len(p.toolhead.trapq_moves), 1)
                    st = p.fastpath.get_status()
                    self.assertFalse(st["native_loaded"])
                    self.assertEqual(st["fast_g1_moves"], 0)
                    self.assertTrue(
                        any("native_loaded=False" in r for r in p.responses)
                    )
                finally:
                    p.close()
            finally:
                k2_fastpath.load_native(force_reload=True)


class K2FastMotionParityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        k2_fastpath.load_native(force_reload=True)
        if not k2_fastpath.is_native_loaded():
            if os.environ.get("K2FAST_LIB"):
                raise AssertionError(
                    "K2FAST_LIB=%r was set, but libk2fast.so failed to load!"
                    % (os.environ.get("K2FAST_LIB"),)
                )
            raise unittest.SkipTest("host libk2fast.so not built")

    def assertFloatsClose(self, seq_a, seq_b, tol=1e-9, msg=""):
        self.assertEqual(len(seq_a), len(seq_b), msg=msg)
        worst = 0.0
        for idx, (a, b) in enumerate(zip(seq_a, seq_b)):
            err = abs(a - b)
            if err > worst:
                worst = err
            if err >= tol:
                self.fail(
                    f"{msg} index {idx}: {a!r} vs {b!r} (|diff|={err:.3e} >= {tol:.1e})"
                )
        return worst

    # 1. 9x9 -> dense 57x57 Lagrange & bicubic bed meshes
    def test_9x9_to_57x57_lagrange_and_bicubic_parity(self):
        for algo, tension in (("lagrange", 0.2), ("bicubic", 0.2), ("bicubic", 0.45)):
            # Pure-Python ZMesh (no active fastpath)
            p_py = _HarnessPrinter(use_fastpath=False)
            try:
                zm_py = _build_zmesh_9x9_to_57x57(algo=algo, tension=tension)
            finally:
                p_py.close()

            # Native CFFI ZMesh
            p_fp = _HarnessPrinter(use_fastpath=True)
            try:
                zm_fp = _build_zmesh_9x9_to_57x57(algo=algo, tension=tension)
                self.assertEqual(p_fp.fastpath.fast_mesh_builds, 1)
            finally:
                p_fp.close()

            self.assertEqual((zm_py.mesh_x_count, zm_py.mesh_y_count), (57, 57))
            self.assertEqual((zm_fp.mesh_x_count, zm_fp.mesh_y_count), (57, 57))

            flat_py = [z for row in zm_py.mesh_matrix for z in row]
            flat_fp = [z for row in zm_fp.mesh_matrix for z in row]
            worst = self.assertFloatsClose(
                flat_py, flat_fp, tol=1e-9, msg=f"57x57 {algo} (tension={tension})"
            )
            self.assertLess(worst, 1e-12)

            # Verify calc_z parity across in-bounds and out-of-bounds clamped coords
            for x in (-10.0, 5.0, 47.31, 175.0, 289.77, 345.0, 360.0):
                for y in (-5.0, 5.0, 91.14, 175.0, 312.63, 345.0, 355.0):
                    z_ref = zm_py.calc_z(x, y)
                    z_nat = k2_fastpath.mesh_calc_z(
                        zm_fp.mesh_matrix,
                        zm_fp.mesh_x_count,
                        zm_fp.mesh_y_count,
                        zm_fp.mesh_x_min,
                        zm_fp.mesh_x_dist,
                        zm_fp.mesh_y_min,
                        zm_fp.mesh_y_dist,
                        0.0,
                        0.0,
                        x,
                        y,
                    )
                    self.assertLess(abs(z_ref - z_nat), 1e-12)

    # 2. BedMesh.move across diagonal multi-cell moves with Z-fade & offsets
    def test_bed_mesh_move_diagonal_multicell_with_z_fade(self):
        moves = [
            ([10.0, 10.0, 0.20, 0.0], 300.0),
            ([340.0, 335.0, 0.20, 12.5], 350.0),  # Full 463mm diagonal across 57x57 cells
            ([20.0, 330.0, 0.80, 24.0], 400.0),
            ([330.0, 15.0, 2.50, 36.2], 450.0),   # Partial Z-fade (fade_start=1, fade_end=10)
            ([175.0, 175.0, 6.40, 41.0], 300.0),  # Mid-fade
            ([175.0, 175.0, 6.40, 40.2], 50.0),   # Retract-only (0 XY travel)
            ([50.0, 290.0, 9.95, 45.0], 350.0),   # Near fade_end
            ([300.0, 60.0, 10.00, 48.0], 350.0),  # Fade complete transition
            ([100.0, 100.0, 14.00, 50.0], 350.0), # Above fade_end
            ([250.0, 220.0, 0.30, 55.0], 350.0),  # Re-enter active mesh
        ]

        def run_sequence(use_fp):
            p = _HarnessPrinter(use_fastpath=use_fp)
            try:
                zm = _build_zmesh_9x9_to_57x57(algo="bicubic", tension=0.2)
                zm.set_zero_reference(175.0, 175.0)
                p.bed_mesh.set_mesh(zm)
                p.bed_mesh.z_mesh.set_mesh_offsets([1.25, -0.75])
                p.bed_mesh.tool_offset = 0.05
                # Adjust split_delta_z so dozens of splits trigger across the diagonal
                p.bed_mesh.splitter.split_delta_z = 0.012
                for pos, spd in moves:
                    p.bed_mesh.move(list(pos), spd)
                splits = p.fastpath.fast_mesh_splits if p.fastpath else 0
                return list(p.toolhead.raw_moves), splits
            finally:
                p.close()

        ref_moves, _ = run_sequence(False)
        nat_moves, split_cnt = run_sequence(True)
        self.assertGreater(len(ref_moves), 25)
        self.assertGreater(split_cnt, 20)
        self.assertEqual(len(ref_moves), len(nat_moves))
        for idx, ((rp, rs), (np_, ns)) in enumerate(zip(ref_moves, nat_moves)):
            self.assertAlmostEqual(rs, ns, places=12)
            self.assertFloatsClose(rp, np_, tol=1e-9, msg=f"BedMesh split #{idx}")

    # 3. G2/G3 arcs (XY/XZ/YZ, CW/CCW, full circles, max_deviation=0.01, extrusions)
    def test_g2_g3_arcs_xy_xz_yz_full_circles_and_extrusions(self):
        script = "\n".join(
            [
                "G90",
                "M83",
                "G1 X50 Y50 Z2.0 F12000",
                # XY small half-circle with max_deviation=0.01 & relative E
                "G3 X49.4 Y50.0 I-0.3 J0.0 E0.18 F9000",
                # XY large sweeping CW arc with helical Z climb
                "G2 X130.0 Y110.0 Z2.6 I40.3 J60.0 E4.25 F15000",
                # XY full circle CW (G2) and CCW (G3)
                "G2 X130.0 Y110.0 I-12.0 J0.0 E2.40",
                "G3 X130.0 Y110.0 I-8.0 J6.0 E1.95",
                # Switch to M82 absolute extrusion + M221 95% + M220 120% + G92 offset
                "M220 S120",
                "M221 S95",
                "G92 E10.0",
                "M82",
                # XZ plane (G18) helical arc
                "G18",
                "G2 X150.0 Y112.0 Z12.6 I10.0 K5.0 E13.5 F7200",
                # YZ plane (G19) CCW arc
                "G19",
                "G3 X150.5 Y132.0 Z22.6 J10.0 K10.0 E16.8",
                "G17",
            ]
        )

        def run_arc_script(use_fp):
            p = _HarnessPrinter(use_fastpath=use_fp, with_bed_mesh=False, with_arcs=True)
            try:
                p.gcode.run_script(script)
                p.toolhead.flush()
                arc_segs = p.fastpath.fast_arc_segments if p.fastpath else 0
                return list(p.toolhead.raw_moves), list(p.toolhead.trapq_moves), arc_segs
            finally:
                p.close()

        ref_raw, ref_trapq, _ = run_arc_script(False)
        nat_raw, nat_trapq, arc_segs = run_arc_script(True)

        self.assertGreater(arc_segs, 150)
        self.assertEqual(len(ref_raw), len(nat_raw))
        for idx, ((rp, rs), (np_, ns)) in enumerate(zip(ref_raw, nat_raw)):
            self.assertLess(abs(rs - ns), 1e-12)
            self.assertFloatsClose(rp, np_, tol=1e-9, msg=f"Arc raw move #{idx}")

        self.assertEqual(len(ref_trapq), len(nat_trapq))
        for idx, (rt, nt) in enumerate(zip(ref_trapq, nat_trapq)):
            self.assertFloatsClose(rt, nt, tol=1e-9, msg=f"Arc trapq #{idx}")

        # Direct wrapper test for multi-turn P>1 helical arcs
        segs1, _ = k2_fastpath.plan_arc(
            [10.0, 0.0, 0.0, 0.0],
            [10.0, 0.0, 2.0],
            [-10.0, 0.0],
            plane=0,
            clockwise=True,
            resolution=2.0,
            max_deviation=0.01,
            as_e=3.0,
            p_turns=1,
        )
        segs3, has_e = k2_fastpath.plan_arc(
            [10.0, 0.0, 0.0, 0.0],
            [10.0, 0.0, 6.0],
            [-10.0, 0.0],
            plane=0,
            clockwise=True,
            resolution=2.0,
            max_deviation=0.01,
            as_e=3.0,
            p_turns=3,
        )
        self.assertTrue(has_e)
        self.assertGreaterEqual(len(segs3), len(segs1) * 3 - 2)
        self.assertLessEqual(len(segs3), len(segs1) * 3)
        self.assertAlmostEqual(sum(s[3] for s in segs3), 3.0, places=12)

    # 4. G0/G1 relative/absolute XYZE + comments + hark_plr _LineWatch + macro/bad-float fallbacks
    def test_g0_g1_modes_comments_hark_plr_and_fallbacks(self):
        macro_calls = []

        def setup_printer(use_fp, record_macros=False):
            p = _HarnessPrinter(use_fastpath=use_fp, with_bed_mesh=False, with_arcs=True)
            if record_macros:
                p.gcode.register_command(
                    "TEST_MACRO",
                    lambda gcmd: macro_calls.append(
                        (use_fp, gcmd.get("MSG", ""), gcmd.get_float("VAL", 0.0))
                    ),
                )
            return p

        lines = [
            "  ; header comment with UTF-8 °C",
            "",
            "G90 ; absolute XYZ",
            "M83 ; relative E",
            "G0 X20.5 Y30.25 Z0.20 F18000 ; rapid travel",
            "G1 X80.125 Y30.25 E2.45 F12000",
            "N104 g1x95.5y45.75e0.85f9600*55",  # N-prefix, compact lowercase, X..E.. split, *checksum
            "G91 ; relative XYZ (also forces relative E even with M82!)",
            "M82",
            "G1 X5.0 Y-2.5 Z0.10 E0.35 F6000",
            "G90",
            "G92 E0",
            "M82 ; now absolute E with G90",
            "M220 S115",
            "M221 S92",
            "SET_GCODE_OFFSET X=0.5 Y=-0.25 Z_ADJUST=0.04",
            "G1 X120.0 Y80.0 Z0.30 E3.20 F15000",
            "TEST_MACRO MSG=hello VAL=42.5",
            "G1 Xabc Y92.0",  # Klipper args_r parses XABC='', Y=92.0; fastpath must fall back identically!
            "G1 X140.0 Y90.0 E4.10",
        ]

        p_ref = setup_printer(False, record_macros=True)
        p_nat = setup_printer(True, record_macros=True)
        try:
            for ln in lines:
                p_ref.gcode.run_script(ln)
                p_nat.gcode.run_script(ln)
            p_ref.toolhead.flush()
            p_nat.toolhead.flush()

            self.assertEqual(p_nat.fastpath.fast_g1_moves, 6)
            self.assertEqual(
                macro_calls,
                [(False, "hello", 42.5), (True, "hello", 42.5)],
            )
            self.assertFloatsClose(
                p_ref.gcode_move.last_position,
                p_nat.gcode_move.last_position,
                tol=1e-12,
            )
            self.assertFloatsClose(
                p_ref.gcode_move.base_position,
                p_nat.gcode_move.base_position,
                tol=1e-12,
            )
            self.assertEqual(
                len(p_ref.toolhead.trapq_moves),
                len(p_nat.toolhead.trapq_moves),
            )
            for rt, nt in zip(p_ref.toolhead.trapq_moves, p_nat.toolhead.trapq_moves):
                self.assertFloatsClose(rt, nt, tol=1e-12)

            # Verify bad floats, invalid speeds, out-of-range moves, and non-traditional
            # lines fall back cleanly and raise identical CommandErrors
            for bad_line in (
                "G1 X1.2.3",
                "G1 X--5.0",
                "G1 X. Y10",
                "G1 X Y10",
                "G1 X10 F0",
                "G1 X10 F-500",
                "G1 X999.0 Y10",  # Out of range -> triggers gcode:command_error reset
                "G2 X10 Y10 R5",
                "G2 X10 Y10",     # Missing IJ
            ):
                err_ref = None
                err_nat = None
                try:
                    p_ref.gcode.run_script(bad_line)
                except gcode_mod.CommandError as exc:
                    err_ref = str(exc)
                try:
                    p_nat.gcode.run_script(bad_line)
                except gcode_mod.CommandError as exc:
                    err_nat = str(exc)
                self.assertIsNotNone(err_ref, msg=f"expected error for {bad_line}")
                self.assertEqual(err_ref, err_nat, msg=f"mismatch on {bad_line}")
                self.assertFloatsClose(
                    p_ref.gcode_move.last_position,
                    p_nat.gcode_move.last_position,
                    tol=1e-12,
                )
        finally:
            p_ref.close()
            p_nat.close()

        # Verify hark_plr `_LineWatch` compatibility end-to-end
        p_plr = _HarnessPrinter(use_fastpath=True, with_bed_mesh=False, with_arcs=True)
        try:
            with tempfile.TemporaryDirectory() as sd_dir:
                gcode_file = pathlib.Path(sd_dir) / "part.gcode"
                gcode_file.write_text("G1 X10 Y10 Z0.2 E0.5\n", encoding="utf-8")

                class _MiniSD:
                    sdcard_dirname = sd_dir
                    next_file_position = 0
                    gcode = p_plr.gcode

                    def is_active(self):
                        return True

                    def file_path(self):
                        return str(gcode_file)

                class _MiniStats:
                    def get_status(self, eventtime=None):
                        return {"state": "printing"}

                p_plr.objects["virtual_sdcard"] = _MiniSD()
                p_plr.objects["print_stats"] = _MiniStats()

                plr_cfg = _FakeSection(
                    p_plr,
                    "hark_plr",
                    {
                        "state_path": str(pathlib.Path(sd_dir) / "plr.json"),
                        "async_write": "False",
                        "candidate_interval": "0.5",
                        "checkpoint_interval": "1.0",
                    },
                )
                plr = hark_plr_mod.HarkPLR(plr_cfg)
                plr._ready()
                watched_gcode = p_plr.objects["virtual_sdcard"].gcode
                self.assertIsInstance(watched_gcode, hark_plr_mod._LineWatch)

                # Start printing session
                plr._follow(p_plr.reactor.now)
                p_plr.reactor.now += 1.0
                p_plr.objects["virtual_sdcard"].next_file_position = 42
                watched_gcode.run_script("G1 X55.5 Y66.25 Z0.40 E1.25 F12000")
                self.assertEqual(len(plr.candidates), 1)
                cand = plr.candidates[0]
                self.assertEqual(cand["file_position"], 42)
                self.assertFloatsClose(
                    cand["gcode"]["last_position"],
                    [55.5, 66.25, 0.40, 1.25],
                    tol=1e-12,
                )
                self.assertEqual(p_plr.fastpath.fast_g1_moves, 1)
        finally:
            p_plr.close()

    # 5. 500-move LookAheadQueue.flush(lazy=True/False) + extrude-only PA moves (0007)
    def test_500_move_lookahead_lazy_and_eager_plus_extrude_only_pa(self):
        # Generate a 500-move high-speed gyroid + speed-transition + PA extrude-only workload
        waypoints = []
        x, y, z, e = 100.0, 100.0, 0.4, 0.0
        for i in range(500):
            if i in (120, 121, 122, 340, 341, 342):
                # Extrude-only PA pulse / prime sequence (tests patch 0007!)
                de = 0.8 if (i % 2 == 0) else 1.2
                e += de
                waypoints.append(([x, y, z, e], 45.0))
            elif i == 250:
                # Retraction followed by travel
                e -= 0.8
                waypoints.append(([x, y, z, e], 60.0))
            else:
                ang = i * 0.23 + 0.15 * math.sin(i * 0.07)
                step = 0.6 + 0.4 * ((i % 7) / 6.0)
                x += step * math.cos(ang)
                y += step * math.sin(ang)
                if i % 50 == 0:
                    z += 0.05
                e += step * 0.045
                spd = 380.0 if (i % 11) else 180.0
                waypoints.append(([x, y, z, e], spd))

        # A) Eager 500-move single batch `LookAheadQueue.flush(lazy=False)`
        def run_eager_500(use_fp):
            p = _HarnessPrinter(use_fastpath=use_fp, with_bed_mesh=False, with_arcs=False)
            try:
                p.toolhead.extruder.enable_pa_for_extrude_only_moves = True
                # Raise junction_flush so all 500 moves stay queued for one 500-move flush!
                p.toolhead.lookahead.set_flush_time(9999.0)
                for idx, (pos, spd) in enumerate(waypoints):
                    p.toolhead.move(pos, spd)
                    if idx == 200:
                        p.toolhead.limit_next_junction_speed(15.0)
                self.assertEqual(len(p.toolhead.lookahead.queue), 500)
                flushed = p.toolhead.lookahead.flush(lazy=False)
                self.assertEqual(len(flushed), 500)
                return [
                    (
                        m.max_start_v2,
                        m.max_mcr_start_v2,
                        m.start_v,
                        m.cruise_v,
                        m.end_v,
                        m.accel_t,
                        m.cruise_t,
                        m.decel_t,
                    )
                    for m in flushed
                ]
            finally:
                p.close()

        ref_eager = run_eager_500(False)
        nat_eager = run_eager_500(True)
        for i, (rm, nm) in enumerate(zip(ref_eager, nat_eager)):
            self.assertFloatsClose(rm, nm, tol=1e-9, msg=f"Eager 500 move #{i}")

        # Confirm patch 0007 extrude-only consecutive moves joined at non-zero junction speed!
        self.assertGreater(nat_eager[121][0], 0.0)  # max_start_v2 > 0 between extrude-only moves
        self.assertGreater(nat_eager[120][4], 0.0)  # move 120 end_v > 0

        # B) Streaming incremental `LookAheadQueue.flush(lazy=True)` across 500 moves
        def run_lazy_500(use_fp):
            p = _HarnessPrinter(use_fastpath=use_fp, with_bed_mesh=False, with_arcs=False)
            try:
                p.toolhead.extruder.enable_pa_for_extrude_only_moves = True
                for pos, spd in waypoints:
                    p.toolhead.move(pos, spd)
                p.toolhead.flush()
                return (
                    list(p.toolhead.trapq_moves),
                    list(p.toolhead.extruder.trapq_moves),
                    p.fastpath.fast_lookahead_flushes if p.fastpath else 0,
                )
            finally:
                p.close()

        ref_xyz, ref_e, _ = run_lazy_500(False)
        nat_xyz, nat_e, flushes = run_lazy_500(True)
        self.assertGreater(flushes, 2)
        self.assertEqual(len(ref_xyz), len(nat_xyz))
        self.assertEqual(len(ref_e), len(nat_e))
        for i, (rt, nt) in enumerate(zip(ref_xyz, nat_xyz)):
            self.assertFloatsClose(rt, nt, tol=1e-9, msg=f"Lazy XYZ trapq #{i}")
        for i, (re_, ne_) in enumerate(zip(ref_e, nat_e)):
            self.assertFloatsClose(re_, ne_, tol=1e-9, msg=f"Lazy E trapq #{i}")

    # 6. Full Combined Pipeline Parity + FASTPATH_STATUS + Speedup Benchmark
    def test_end_to_end_pipeline_parity_and_speedup_benchmark(self):
        # Build a 2,000-line gyroid + arc G-code stream over an active 57x57 bed mesh
        gcode_lines = ["G90", "M83", "G0 X60 Y60 Z0.25 F24000"]
        cx, cy, e = 60.0, 60.0, 0.0
        for i in range(1, 2000):
            if i % 40 == 0:
                # Periodic G2/G3 rounded corner arc
                nx = cx + 3.0
                ny = cy + 3.0
                gcode_lines.append(
                    f"G2 X{nx:.4f} Y{ny:.4f} I1.5000 J1.5000 E0.1950 F18000 ; arc"
                )
                cx, cy = nx, ny
            else:
                ang = i * 0.31
                cx = 175.0 + 95.0 * math.cos(ang * 0.13) + 4.0 * math.cos(ang)
                cy = 175.0 + 95.0 * math.sin(ang * 0.11) + 4.0 * math.sin(ang)
                de = 0.062
                e += de
                gcode_lines.append(
                    f"G1 X{cx:.4f} Y{cy:.4f} E{de:.5f} F21000 ; gyroid seg {i}"
                )
        script = "\n".join(gcode_lines)
        probed_9x9 = _make_9x9_probed_matrix()

        # 1) Direct interpolation microbenchmark (_sample_lagrange & _sample_bicubic, 9x9 -> 57x57)
        zm_bench_lag = _build_zmesh_9x9_to_57x57(algo="lagrange")
        zm_bench_bic = _build_zmesh_9x9_to_57x57(algo="bicubic", tension=0.2)

        p_py = _HarnessPrinter(use_fastpath=False)
        try:
            t0 = time.perf_counter()
            for _ in range(5):
                zm_bench_lag._sample_lagrange(probed_9x9)
            py_lag_ms = (time.perf_counter() - t0) * 1000.0 / 5.0

            t0 = time.perf_counter()
            for _ in range(5):
                zm_bench_bic._sample_bicubic(probed_9x9)
            py_bic_ms = (time.perf_counter() - t0) * 1000.0 / 5.0

            # G1 parse+dispatch microbenchmark (no-op move_with_transform to isolate parser+gcode_move)
            p_parse_py = _HarnessPrinter(use_fastpath=False, with_bed_mesh=False, with_arcs=False)
            p_parse_py.gcode_move.move_with_transform = lambda pos, spd: None
            g1_only_lines = [ln for ln in gcode_lines if ln.startswith("G1 ")]
            t0 = time.perf_counter()
            p_parse_py.gcode._process_commands(g1_only_lines, need_ack=False)
            py_g1_ms = (time.perf_counter() - t0) * 1000.0
            p_parse_py.close()

            zm_py = _build_zmesh_9x9_to_57x57(algo="bicubic", tension=0.2)
            p_py.bed_mesh.set_mesh(zm_py)
            t0 = time.perf_counter()
            p_py.gcode.run_script(script)
            p_py.toolhead.flush()
            py_stream_ms = (time.perf_counter() - t0) * 1000.0
            ref_xyz = list(p_py.toolhead.trapq_moves)
            ref_e = list(p_py.toolhead.extruder.trapq_moves)
        finally:
            p_py.close()

        p_fp = _HarnessPrinter(use_fastpath=True)
        try:
            t0 = time.perf_counter()
            for _ in range(5):
                zm_bench_lag._sample_lagrange(probed_9x9)
            fp_lag_ms = (time.perf_counter() - t0) * 1000.0 / 5.0

            t0 = time.perf_counter()
            for _ in range(5):
                zm_bench_bic._sample_bicubic(probed_9x9)
            fp_bic_ms = (time.perf_counter() - t0) * 1000.0 / 5.0

            p_parse_fp = _HarnessPrinter(use_fastpath=True, with_bed_mesh=False, with_arcs=False)
            p_parse_fp.gcode_move.move_with_transform = lambda pos, spd: None
            t0 = time.perf_counter()
            p_parse_fp.gcode._process_commands(g1_only_lines, need_ack=False)
            fp_g1_ms = (time.perf_counter() - t0) * 1000.0
            p_parse_fp.close()

            # Re-activate p_fp as active fastpath after p_parse_fp.close()
            p_fp.fastpath.set_enabled(True)

            zm_fp = _build_zmesh_9x9_to_57x57(algo="bicubic", tension=0.2)
            p_fp.bed_mesh.set_mesh(zm_fp)
            t0 = time.perf_counter()
            p_fp.gcode.run_script(script)
            p_fp.toolhead.flush()
            fp_stream_ms = (time.perf_counter() - t0) * 1000.0
            nat_xyz = list(p_fp.toolhead.trapq_moves)
            nat_e = list(p_fp.toolhead.extruder.trapq_moves)

            p_fp.gcode.run_script("FASTPATH_STATUS")
            status = p_fp.fastpath.get_status()
            self.assertTrue(status["native_loaded"])
            self.assertGreater(status["fast_g1_moves"], 1900)
            self.assertGreater(status["fast_mesh_splits"], 2000)
            self.assertGreater(status["fast_arc_segments"], 200)
            self.assertGreater(status["fast_lookahead_flushes"], 1)
            self.assertTrue(
                any("k2_fastpath: native_loaded=True" in r for r in p_fp.responses)
            )
        finally:
            p_fp.close()

        # Verify end-to-end trapq equivalence across all ~3,000+ generated trapezoids!
        self.assertEqual(len(ref_xyz), len(nat_xyz))
        self.assertEqual(len(ref_e), len(nat_e))
        for idx, (rt, nt) in enumerate(zip(ref_xyz, nat_xyz)):
            self.assertFloatsClose(rt, nt, tol=1e-9, msg=f"E2E XYZ trapq #{idx}")
        for idx, (re_, ne_) in enumerate(zip(ref_e, nat_e)):
            self.assertFloatsClose(re_, ne_, tol=1e-9, msg=f"E2E E trapq #{idx}")

        lag_speedup = py_lag_ms / max(fp_lag_ms, 1e-6)
        bic_speedup = py_bic_ms / max(fp_bic_ms, 1e-6)
        g1_speedup = py_g1_ms / max(fp_g1_ms, 1e-6)
        stream_speedup = py_stream_ms / max(fp_stream_ms, 1e-6)
        print(
            "\n[k2fast benchmark]\n"
            "  9x9->57x57 Lagrange: py=%.3f ms vs cffi=%.3f ms (%.1fx)\n"
            "  9x9->57x57 Bicubic:  py=%.3f ms vs cffi=%.3f ms (%.1fx)\n"
            "  G1 Parse+Dispatch:   py=%.3f ms vs cffi=%.3f ms (%.1fx, %.0f lines/s)\n"
            "  Full E2E Pipeline:   py=%.2f ms vs cffi=%.2f ms (%.2fx)"
            % (
                py_lag_ms,
                fp_lag_ms,
                lag_speedup,
                py_bic_ms,
                fp_bic_ms,
                bic_speedup,
                py_g1_ms,
                fp_g1_ms,
                g1_speedup,
                len(g1_only_lines) / max(fp_g1_ms / 1000.0, 1e-9),
                py_stream_ms,
                fp_stream_ms,
                stream_speedup,
            )
        )
        # Note: in Nix CI `rust-tests` builds unoptimized debug cdylibs and runs
        # under heavy parallel test load (~1.9x debug vs >3x release on G1).
        self.assertGreater(lag_speedup, 15.0)
        self.assertGreater(bic_speedup, 8.0)
        self.assertGreater(g1_speedup, 1.4)
        self.assertGreater(stream_speedup, 1.2)


class K2FastDirectTrapqEngineTest(unittest.TestCase):
    """Tests `K2FastEngine` writing directly into real `c_helper.so` `trapq_alloc`
    memory via C `trapq_append` function pointer with zero Python `Move` allocations."""

    def test_direct_c_trapq_append_and_zero_python_move_allocations(self):
        k2_fastpath.load_native(force_reload=True)
        if not k2_fastpath.is_native_loaded():
            raise unittest.SkipTest("host libk2fast.so not built")

        import shutil

        so = KLIPPY_DIR / "chelper" / "c_helper.so"
        if not so.is_file() and not (
            shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        ):
            raise unittest.SkipTest("c_helper.so not prebuilt and no host C compiler")

        chelper = importlib.import_module("chelper")
        try:
            c_ffi, c_lib = chelper.get_ffi()
        except Exception as exc:
            raise unittest.SkipTest(f"chelper unavailable: {exc}")

        ffi, lib = k2_fastpath._require_native()
        xyz_tq = c_ffi.gc(c_lib.trapq_alloc(), c_lib.trapq_free)
        ext_tq = c_ffi.gc(c_lib.trapq_alloc(), c_lib.trapq_free)

        eng = lib.k2fast_engine_create()
        self.assertNotEqual(eng, ffi.NULL)
        try:
            cfg = ffi.new("K2FastEngineConfig *")
            cfg.trapq_append_fn = int(c_ffi.cast("uintptr_t", c_lib.trapq_append))
            cfg.xyz_trapq = int(c_ffi.cast("uintptr_t", xyz_tq))
            cfg.ext_trapq = int(c_ffi.cast("uintptr_t", ext_tq))
            cfg.max_velocity = 800.0
            cfg.max_accel = 20000.0
            cfg.junction_deviation = (10.0 ** 2) * (math.sqrt(2.0) - 1.0) / 20000.0
            cfg.mcr_pseudo_accel = 20000.0
            cfg.max_z_velocity = 20.0
            cfg.max_z_accel = 500.0
            cfg.limits_min = [0.0, 0.0, -5.0]
            cfg.limits_max = [350.0, 350.0, 350.0]
            cfg.max_e_velocity = 120.0
            cfg.max_e_accel = 5000.0
            cfg.max_e_dist = 100.0
            cfg.max_extrude_ratio = 20.0
            cfg.nozzle_diameter = 0.8
            cfg.filament_area = math.pi * (0.5 * 1.75) ** 2
            cfg.instant_corner_v = 1.0
            cfg.max_flow = 0.0
            cfg.mm_per_arc_segment = 1.0
            cfg.arc_max_deviation = 0.01
            cfg.has_extruder = 1
            cfg.can_extrude = 1
            cfg.arc_enabled = 1
            cfg.bed_mesh_active = 1
            cfg.has_z_mesh = 1
            cfg.modal_fast_mask = k2_fastpath.K2FAST_MODAL_ALL

            zm = _build_zmesh_9x9_to_57x57(algo="bicubic", tension=0.2)
            flat_grid = [v for row in zm.mesh_matrix for v in row]
            grid_c = ffi.new("double[]", flat_grid)
            self.assertEqual(
                lib.k2fast_engine_set_mesh(eng, grid_c, zm.mesh_x_count, zm.mesh_y_count),
                0,
            )
            cfg.mesh_x_min = zm.mesh_x_min
            cfg.mesh_x_dist = zm.mesh_x_dist
            cfg.mesh_y_min = zm.mesh_y_min
            cfg.mesh_y_dist = zm.mesh_y_dist
            cfg.fade_start = 1.0
            cfg.fade_end = 10.0
            cfg.fade_dist = 9.0
            cfg.move_check_distance = 5.0
            cfg.split_delta_z = 0.015
            self.assertEqual(lib.k2fast_engine_configure(eng, cfg), 0)

            st_in = ffi.new("K2FastSyncState *")
            z0 = zm.calc_z(100.0, 100.0)
            st_in.gm_last_pos = [100.0, 100.0, 0.2, 0.0]
            st_in.bm_last_pos = [100.0, 100.0, 0.2, 0.0]
            st_in.th_commanded_pos = [100.0, 100.0, 0.2 + z0, 0.0]
            st_in.gm_speed = 800.0
            st_in.gm_speed_factor = 1.0 / 60.0
            st_in.gm_extrude_factor = 1.0
            st_in.gm_absolute_coord = 1
            st_in.gm_absolute_extrude = 0
            st_in.junction_flush = 1.0
            st_in.special_queuing_state_active = 1
            self.assertEqual(lib.k2fast_engine_set_state(eng, st_in), 0)

            # Build a 32 KiB 800 mm/s block of G1 + G2/G3 moves
            raw_lines = [b"G90\n", b"M83\n", b"G92 E0\n"]
            for i in range(1, 901):
                ang = 2.0 * math.pi * i / 180.0
                x = 175.0 + 90.0 * math.cos(ang)
                y = 175.0 + 90.0 * math.sin(ang)
                if i % 150 == 0:
                    raw_lines.append(
                        f"G2 X{x + 6.0:.4f} Y{y + 6.0:.4f} I3.0000 J3.0000 E0.2400 F48000\n".encode()
                    )
                else:
                    raw_lines.append(
                        f"G1 X{x:.4f} Y{y:.4f} E0.0420 F48000\n".encode()
                    )
            raw_block = b"".join(raw_lines)

            st_out = ffi.new("K2FastSyncState *")
            res_out = ffi.new("K2FastBlockResult *")

            # Assert `toolhead.Move.__init__` is called ZERO times during direct block streaming!
            with mock.patch.object(
                toolhead_mod.Move,
                "__init__",
                side_effect=AssertionError("Python Move allocated on direct trapq path!"),
            ):
                t0 = time.perf_counter()
                rc = lib.k2fast_engine_process_block(
                    eng,
                    ffi.from_buffer(raw_block),
                    len(raw_block),
                    1,
                    0,
                    0.250,
                    1e9,
                    st_out,
                    res_out,
                )
                flushed_tail = lib.k2fast_engine_flush_to_trapq(
                    eng, 0, 0.250, st_out, ffi.NULL
                )
                elapsed_s = time.perf_counter() - t0

            self.assertEqual(rc, 0)
            self.assertEqual(res_out.stop_reason, k2_fastpath.K2FAST_STOP_BLOCK_DONE)
            self.assertEqual(int(res_out.consumed_bytes), len(raw_block))
            total_segs = int(res_out.trapq_moves_emitted) + int(flushed_tail)
            self.assertGreater(total_segs, 1000)

            # Extract trapezoids directly from C `c_helper.so` `xyz_trapq` & `ext_trapq`!
            c_lib.trapq_finalize_moves(xyz_tq, 1e12, 0.0)
            c_lib.trapq_finalize_moves(ext_tq, 1e12, 0.0)
            pulls = c_ffi.new("struct pull_move[]", 4096)
            n_xyz_pulls = int(c_lib.trapq_extract_old(xyz_tq, pulls, 4096, 0.0, 1e12))
            n_ext_pulls = int(c_lib.trapq_extract_old(ext_tq, pulls, 4096, 0.0, 1e12))
            self.assertGreater(n_xyz_pulls, 1000)
            self.assertGreater(n_ext_pulls, 1000)
            print(
                f"\n[k2fast direct trapq] {total_segs} segments -> {n_xyz_pulls} C trapq phases "
                f"in {elapsed_s * 1000.0:.3f} ms ({total_segs / max(elapsed_s, 1e-9):,.0f} seg/s, "
                f"0 Python Move allocations)"
            )
        finally:
            lib.k2fast_engine_destroy(eng)


if __name__ == "__main__":
    unittest.main()
