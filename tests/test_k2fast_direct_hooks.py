"""Unit tests for `k2-extras/k2_fastpath.py` lifecycle, hooks, SD block streaming, and bug fixes (P1–P5)."""

import importlib
import os
import pathlib
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
_ASSEMBLED_TMPDIR = None


def _ensure_assembled_klippy():
    global _ASSEMBLED_TMPDIR
    direct_klippy = ROOT / "klippy"
    if (direct_klippy / "klippy.py").is_file() and (
        direct_klippy / "extras" / "k2_fastpath.py"
    ).is_file():
        return direct_klippy
    if _ASSEMBLED_TMPDIR is None:
        _ASSEMBLED_TMPDIR = tempfile.TemporaryDirectory(prefix="k2fast-hooks-")
        out_dir = pathlib.Path(_ASSEMBLED_TMPDIR.name) / "tree"
        subprocess.run(
            [
                sys.executable,
                str(ROOT / "tools" / "assemble.py"),
                "--source-root",
                str(ROOT),
                "--out",
                str(out_dir),
                "--skip-k2plus-regen",
            ],
            check=True,
            capture_output=True,
            text=True,
        )
    return pathlib.Path(_ASSEMBLED_TMPDIR.name) / "tree" / "klippy"


KLIPPY_DIR = _ensure_assembled_klippy()
if str(KLIPPY_DIR) not in sys.path:
    sys.path.insert(0, str(KLIPPY_DIR))

if "K2FAST_LIB" not in os.environ:
    for _cand in (
        ROOT / "target" / "release" / "libk2fast.so",
        ROOT / "target" / "debug" / "libk2fast.so",
    ):
        if _cand.is_file():
            os.environ["K2FAST_LIB"] = str(_cand)
            break

k2_fastpath = importlib.import_module("extras.k2_fastpath")
test_k2fast_motion = importlib.import_module("tests.test_k2fast_motion") if "tests" in sys.modules else None


class DummyMutex:
    def __init__(self, locked=False):
        self._locked = locked

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def test(self):
        return self._locked


class DummyGcodeError(Exception):
    pass


class DummyGcmd:
    error = DummyGcodeError

    def __init__(self, params=None):
        self.params = dict(params or {})
        self.info = []

    def get_command_parameters(self):
        return dict(self.params)

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_float(self, name, default=0.0, minval=None, maxval=None, above=None):
        val = float(self.params.get(name, default))
        if minval is not None and val < minval:
            raise DummyGcodeError(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise DummyGcodeError(f"{name} > {maxval}")
        if above is not None and val <= above:
            raise DummyGcodeError(f"{name} <= {above}")
        return val

    def respond_info(self, msg):
        self.info.append(msg)


class DummyReactor:
    NOW = 0.0
    NEVER = 9e99

    def __init__(self, now=1.0):
        self.now = now
        self.pauses = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.pauses.append(until)
        if until > self.now:
            self.now = until

    def unregister_timer(self, handle):
        pass


class DummyGcode:
    error = DummyGcodeError

    def __init__(self):
        self.commands = {}
        self.ready_gcode_handlers = {}
        self.base_gcode_handlers = {}
        self.mutex = DummyMutex()
        self.raw_out = []
        self.scripts = []
        self.fail_script_error = None

    def register_command(self, name, handler, desc=None):
        self.commands[name] = handler
        self.ready_gcode_handlers[name] = handler

    def get_mutex(self):
        return self.mutex

    def respond_raw(self, msg):
        self.raw_out.append(msg)

    def run_script(self, script):
        self.scripts.append(script)
        if self.fail_script_error is not None:
            raise self.fail_script_error


class DummyPrinter:
    def __init__(self, objects=None):
        self.objects = dict(objects or {})
        self.events = {}
        self.reactor = DummyReactor()

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def register_event_handler(self, ev, cb):
        self.events.setdefault(ev, []).append(cb)

    def get_reactor(self):
        return self.reactor


class DummyConfig:
    def __init__(self, printer, enabled=True):
        self._printer = printer
        self._enabled = enabled

    def get_printer(self):
        return self._printer

    def getboolean(self, name, default=False):
        if name == "enabled":
            return self._enabled
        return default


class K2FastPathDirectHooksTests(unittest.TestCase):
    def test_p1_set_flow_droop_before_connect_and_status_helpers(self):
        gcode = DummyGcode()
        printer = DummyPrinter({"gcode": gcode})
        fp = k2_fastpath.K2FastPath(DummyConfig(printer, enabled=True))

        # Regression P1: self.toolhead must be initialized to None in __init__
        self.assertIsNone(fp.toolhead)
        gcmd = DummyGcmd({"BETA": "0.00125"})
        fp.cmd_SET_FLOW_DROOP(gcmd)
        self.assertAlmostEqual(fp.flow_droop_beta, 0.00125, places=7)
        self.assertIn("flow_droop_beta: 0.0012500", gcmd.info[-1])

        st = fp.get_status()
        self.assertAlmostEqual(st["flow_droop_beta"], 0.00125, places=7)
        self.assertEqual(st["pa_exponent"], 1.0)
        self.assertEqual(st["pa_ref_velocity"], 2.0)

        g_st = DummyGcmd()
        fp.cmd_FASTPATH_STATUS(g_st)
        self.assertIn("k2_fastpath:", g_st.info[0])

    def test_p5_wrapped_set_pa_validates_orig_first_and_respects_extruder_param(self):
        if not k2_fastpath.load_native()[1]:
            self.skipTest("libk2fast.so not available")

        # Build a minimal harness via test_k2fast_motion to get a real engine + connect flow,
        # OR exercise _handle_ready's wrapped_set_pa directly!
        gcode = DummyGcode()
        orig_calls = []
        fail_orig = [True]

        def orig_set_pa(gcmd):
            orig_calls.append(dict(gcmd.params))
            if fail_orig[0]:
                raise DummyGcodeError("invalid ADVANCE")
            return "ok"

        gcode.ready_gcode_handlers["SET_PRESSURE_ADVANCE"] = orig_set_pa

        ext0 = types.SimpleNamespace(
            extruder_stepper=types.SimpleNamespace(
                sk_extruder="SK0",
                pressure_advance=0.04,
                pressure_advance_smooth_time=0.03,
            )
        )
        ext1 = types.SimpleNamespace(
            extruder_stepper=types.SimpleNamespace(
                sk_extruder="SK1",
                pressure_advance=0.08,
                pressure_advance_smooth_time=0.02,
            )
        )
        toolhead = types.SimpleNamespace(
            get_last_move_time=lambda: 42.5,
            flush_step_generation=lambda: None,
            lookahead=types.SimpleNamespace(queue=[]),
            _process_lookahead=lambda lazy=False: None,
        )
        printer = DummyPrinter(
            {
                "gcode": gcode,
                "toolhead": toolhead,
                "extruder": ext0,
                "extruder1": ext1,
            }
        )
        fp = k2_fastpath.K2FastPath(DummyConfig(printer, enabled=True))
        fp.toolhead = toolhead
        fp.m204_macro = None
        fp.silent_mode_macro = None
        fp.exclude_object = None
        fp._engine = fp.lib.k2fast_engine_create()
        try:
            # Install wrapped_set_pa via _handle_ready with patched hook installers no-op'd
            fp._install_direct_trapq_hooks = lambda: False
            fp._patch_bed_mesh = lambda: None
            fp._patch_gcode_arcs = lambda: None
            fp._patch_lookahead = lambda: None
            fp._patch_gcode_dispatch = lambda: None
            fp._handle_ready()

            wrapped = gcode.ready_gcode_handlers["SET_PRESSURE_ADVANCE"]

            # 1. When _orig raises, pa_exponent & pa_ref_velocity MUST NOT be mutated!
            with self.assertRaises(DummyGcodeError):
                wrapped(DummyGcmd({"EXPONENT": "0.7", "REF_VELOCITY": "3.5"}))
            self.assertEqual(fp.pa_exponent, 1.0)
            self.assertEqual(fp.pa_ref_velocity, 2.0)

            # 2. When _orig succeeds with EXTRUDER=extruder1, hook targets ext1's sk_extruder!
            fail_orig[0] = False
            nl_calls = []
            fake_chelper = types.SimpleNamespace(
                get_ffi=lambda: (
                    types.SimpleNamespace(cdef=lambda s: None),
                    types.SimpleNamespace(
                        extruder_set_pressure_advance_nl=lambda *a: nl_calls.append(a)
                    ),
                )
            )
            g_ok = DummyGcmd({"EXTRUDER": "extruder1", "EXPONENT": "0.65", "REF_VELOCITY": "4.0"})
            with mock.patch.dict(sys.modules, {"chelper": fake_chelper}):
                res = wrapped(g_ok)
            self.assertEqual(res, "ok")
            self.assertAlmostEqual(fp.pa_exponent, 0.65)
            self.assertAlmostEqual(fp.pa_ref_velocity, 4.0)
            self.assertEqual(nl_calls, [("SK1", 42.5, 0.08, 0.02, 0.65, 4.0)])
            self.assertTrue(any("pressure_advance_exponent: 0.6500" in m for m in g_ok.info))
        finally:
            fp._handle_disconnect()

    def test_p4_set_enabled_and_direct_lookahead_preserve_move_ordering(self):
        if not k2_fastpath.load_native()[1]:
            self.skipTest("libk2fast.so not available")

        # Verify set_enabled(True) flushes pending Python la.queue before native queuing resumes!
        gcode = DummyGcode()
        flush_log = []
        la = types.SimpleNamespace(queue=["py_move_1"])

        def proc_la(lazy=False):
            flush_log.append(("flush", list(la.queue), lazy))
            la.queue.clear()

        toolhead = types.SimpleNamespace(
            lookahead=la,
            _process_lookahead=proc_la,
        )
        printer = DummyPrinter({"gcode": gcode, "toolhead": toolhead})
        fp = k2_fastpath.K2FastPath(DummyConfig(printer, enabled=False))
        fp.toolhead = toolhead
        fp._engine = fp.lib.k2fast_engine_create()
        try:
            fp.set_enabled(True)
            self.assertEqual(flush_log, [("flush", ["py_move_1"], False)])
            self.assertEqual(la.queue, [])
            fp.set_enabled(False)
        finally:
            fp._handle_disconnect()

    def test_p2_and_p3_fast_sd_work_handler_pread_error_and_apply_exception_recovery(self):
        if not k2_fastpath.load_native()[1]:
            self.skipTest("libk2fast.so not available")

        chelper = importlib.import_module("chelper")
        try:
            c_ffi, c_lib = chelper.get_ffi()
        except Exception as exc:
            self.skipTest(f"chelper unavailable: {exc}")

        mod_motion = importlib.import_module("test_k2fast_motion")

        class CoreXYKinematics:
            def __init__(self):
                self.limits = [(0.0, 350.0), (0.0, 350.0), (-5.0, 350.0)]
                self.max_z_velocity = 20.0
                self.max_z_accel = 500.0
                self.dc_module = None

        env = mod_motion._HarnessPrinter(use_fastpath=False, with_bed_mesh=False, with_arcs=True)
        th = env.toolhead
        th.trapq = c_ffi.gc(c_lib.trapq_alloc(), c_lib.trapq_free)
        th.kin = CoreXYKinematics()
        th.mcu = types.SimpleNamespace(estimated_print_time=lambda et: et)
        th.motion_queuing = types.SimpleNamespace(note_mcu_movequeue_activity=lambda pt: None)
        th.special_queuing_state = ""
        th.can_pause = False
        th.buffer_time_high = 2.0
        th.need_check_pause = 1e30
        th.max_jerk = 0.0
        th._advance_move_time = lambda pt: setattr(th, "print_time", pt)
        th._check_pause = lambda: None
        th.register_lookahead_callback = lambda cb: cb(th.print_time)
        th.set_max_velocities = lambda mv, ma, scv, mcr, mj=None: (mv, ma, scv, mcr)
        env.gcode.is_printer_ready = True
        env.gcode_move.is_printer_ready = True
        env.gcode_move.axis_map = {"X": 0, "Y": 1, "Z": 2, "E": 3}

        with tempfile.TemporaryDirectory(prefix="k2fast-sd-") as td:
            sd_path = os.path.join(td, "long.gcode")
            with open(sd_path, "wb") as fh:
                fh.write(b"; " + (b"A" * 40000) + b"\nG1 X10 F1200\n")

            notes = []
            on_err_rendered = []
            v_sd = types.SimpleNamespace(
                current_file=open(sd_path, "rb"),
                file_position=0,
                next_file_position=0,
                must_pause_work=False,
                cmd_from_sd=False,
                work_timer=object(),
                reactor=DummyReactor(),
                gcode=env.gcode,
                work_handler=lambda et: DummyReactor.NEVER,
                print_stats=types.SimpleNamespace(
                    note_start=lambda: notes.append("start"),
                    note_pause=lambda: notes.append("pause"),
                    note_complete=lambda: notes.append("complete"),
                    note_error=lambda msg: notes.append(("error", msg)),
                ),
                on_error_gcode=types.SimpleNamespace(
                    render=lambda: on_err_rendered.append("rendered") or "M118 err"
                ),
            )
            env.objects["virtual_sdcard"] = v_sd
            fp_cfg = mod_motion._FakeSection(env, "k2_fastpath", {"enabled": "True"})
            fp = k2_fastpath.load_config(fp_cfg)
            env.objects["k2_fastpath"] = fp
            fp._handle_connect()
            fp._handle_ready()
            self.assertTrue(fp._direct_trapq_active)

            # Exercise direct toolhead move + fast_process_commands + callback registration
            cb_times = []
            th.register_lookahead_callback(cb_times.append)
            th.move([10.0, 10.0, 0.2, 0.0], 50.0)
            th.move([20.0, 10.0, 0.2, 0.0], 50.0)
            th._process_lookahead(lazy=False)
            self.assertGreater(fp.fast_trapq_moves, 0)
            self.assertGreaterEqual(len(cb_times), 1)
            env.gcode._process_commands(["G90", "G1 X25 Y15 F3000", "G2 X35 Y15 I5 J0 F3000"], need_ack=False)
            th._process_lookahead(lazy=False)
            self.assertGreater(fp.fast_g1_moves, 0)

            # --- Case A (P2): >32 KiB line whose second os.pread raises OSError ---
            real_pread = os.pread
            pread_calls = [0]

            def flaky_pread(fd, n, offset):
                pread_calls[0] += 1
                if pread_calls[0] == 2:
                    raise OSError("SD card read error")
                return real_pread(fd, n, offset)

            env.responses.clear()
            with mock.patch.object(os, "pread", side_effect=flaky_pread):
                v_sd.work_handler(1.0)

            self.assertIsNotNone(v_sd.current_file, "I/O error must NOT close current_file as EOF")
            self.assertFalse(any("Done printing file" in r for r in env.responses))
            self.assertIn("pause", notes)
            self.assertNotIn("complete", notes)
            self.assertFalse(v_sd.cmd_from_sd)
            self.assertIsNone(v_sd.work_timer)
            v_sd.current_file.close()

            # --- Case B (P3): gcode.error raised inside _apply_engine_output ---
            sd_path2 = os.path.join(td, "simple.gcode")
            with open(sd_path2, "wb") as fh:
                fh.write(b"G90\nG1 X20 Y20 F3000\n")

            notes.clear()
            on_err_rendered.clear()
            v_sd.current_file = open(sd_path2, "rb")
            v_sd.file_position = 0
            v_sd.next_file_position = 0
            v_sd.must_pause_work = False
            v_sd.work_timer = object()

            orig_apply = fp._apply_engine_output

            def failing_apply(*args, **kwargs):
                raise v_sd.gcode.error("callback exploded")

            with mock.patch.object(fp, "_apply_engine_output", side_effect=failing_apply):
                v_sd.work_handler(2.0)

            self.assertFalse(v_sd.cmd_from_sd)
            self.assertIsNone(v_sd.work_timer)
            self.assertEqual(on_err_rendered, ["rendered"])
            self.assertIn(("error", "callback exploded"), notes)
            v_sd.current_file.close()

            # --- Case C: Happy-path SD streaming + fallback line + EOF completion ---
            sd_path3 = os.path.join(td, "ok.gcode")
            with open(sd_path3, "wb") as fh:
                fh.write(b"G90\nG1 X25 Y25 F3000\nG1 X30 Y30 F3000\nM114\n")

            notes.clear()
            env.responses.clear()
            v_sd.current_file = open(sd_path3, "rb")
            v_sd.file_position = 0
            v_sd.next_file_position = 0
            v_sd.must_pause_work = False
            v_sd.work_timer = object()
            fp._apply_engine_output = orig_apply
            v_sd.work_handler(3.0)

            self.assertIsNone(v_sd.current_file)
            self.assertTrue(any("Done printing file" in r for r in env.responses))
            self.assertIn("complete", notes)
            self.assertGreater(fp.fast_sd_bytes, 0)
            self.assertGreater(fp.fast_sd_blocks, 0)

        fp._handle_disconnect()


if __name__ == "__main__":
    unittest.main()
