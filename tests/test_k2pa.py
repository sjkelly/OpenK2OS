"""Numerical parity and Klipper integration tests for the Rust `k2pa` CLI
and the updated `pa_pressure_log.py` / `pa_tester.py` extras.

Works both directly in the repository checkout (`k2-extras/`,
`upstream/klipper/klippy/`) and inside an assembled test tree
(`klippy/extras/`, `klippy/`). Resolves a host-runnable `k2pa` binary
from `K2PA_BIN`, falling back to `k2pa/target/{release,debug}/k2pa`;
binary-dependent tests are skipped cleanly if no host binary is built.
"""

import importlib.util
import json
import math
import os
import pathlib
import stat
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
EXTRAS = (
    (ROOT / "klippy" / "extras")
    if (ROOT / "klippy" / "extras").is_dir()
    else (ROOT / "k2-extras")
)
KLIPPY_DIR = (
    (ROOT / "klippy")
    if (ROOT / "klippy" / "mathutil.py").is_file()
    else (ROOT / "upstream" / "klipper" / "klippy")
)

if str(KLIPPY_DIR) not in sys.path:
    sys.path.insert(0, str(KLIPPY_DIR))

# Bare system python3 without cffi can still test pa_tester startup & k2pa CLI
if "chelper" not in sys.modules:
    try:
        import cffi  # noqa: F401
    except ImportError:
        sys.modules["chelper"] = types.ModuleType("chelper")

try:
    import numpy as np
except ImportError:
    np = None


def _ensure_extras_package():
    if "extras" not in sys.modules:
        pkg = types.ModuleType("extras")
        pkg.__path__ = [str(EXTRAS)]
        sys.modules["extras"] = pkg


def _load_extra(name):
    _ensure_extras_package()
    mod_name = "extras." + name
    if mod_name in sys.modules:
        return sys.modules[mod_name]
    spec = importlib.util.spec_from_file_location(mod_name, EXTRAS / (name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


# Load pa_tester BEFORE checking numpy imports in startup tests; loading the
# module itself must not import numpy either.
pa_tester = _load_extra("pa_tester")
pa_pressure_log = _load_extra("pa_pressure_log")
pa_analysis = _load_extra("pa_analysis") if np is not None else None


def _is_runnable_host_k2pa(path):
    if not path or not os.path.isfile(path) or not os.access(path, os.X_OK):
        return False
    try:
        res = subprocess.run(
            [path, "--version"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        return res.returncode == 0 and res.stdout.startswith("k2pa ")
    except OSError:
        return False


def _find_host_k2pa():
    env_bin = os.environ.get("K2PA_BIN")
    if env_bin is not None:
        return env_bin if _is_runnable_host_k2pa(env_bin) else None
    for cand in (
        ROOT / "target" / "release" / "k2pa",
        ROOT / "target" / "debug" / "k2pa",
        ROOT / "k2pa" / "target" / "release" / "k2pa",
        ROOT / "k2pa" / "target" / "debug" / "k2pa",
    ):
        if _is_runnable_host_k2pa(str(cand)):
            return str(cand)
    return None


HOST_K2PA = _find_host_k2pa()


def _run_k2pa_cli(subcmd, payload=None, extra_args=()):
    cmd = [HOST_K2PA, subcmd] + list(extra_args)
    stdin_bytes = None if payload is None else json.dumps(payload).encode("utf-8")
    return subprocess.run(
        cmd,
        input=stdin_bytes,
        capture_output=True,
        timeout=30,
        check=False,
    )


class _FakeReactor:
    def __init__(self):
        self.t = 0.0
        self.pauses = 0

    def monotonic(self):
        return self.t

    def pause(self, waketime):
        self.pauses += 1
        self.t = max(self.t, waketime)
        return self.t


class _FakeGCode:
    def __init__(self):
        self.commands = {}
        self.scripts = []
        self.responses = []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def respond_info(self, msg, log=True):
        self.responses.append(msg)


class _FakeGCodeCmd:
    def __init__(self, params=None):
        self.params = {k.upper(): v for k, v in (params or {}).items()}
        self.responses = []

    def error(self, msg):
        return RuntimeError(msg)

    def get(self, name, default=None):
        return self.params.get(name.upper(), default)

    def get_int(self, name, default=None, minval=None, maxval=None):
        val = int(self.params.get(name.upper(), default))
        if minval is not None and val < minval:
            raise self.error("below min")
        if maxval is not None and val > maxval:
            raise self.error("above max")
        return val

    def get_float(self, name, default=None, minval=None, maxval=None,
                  above=None, below=None):
        val = self.params.get(name.upper(), default)
        if val is None:
            return None
        val = float(val)
        if minval is not None and val < minval:
            raise self.error("below min")
        if maxval is not None and val > maxval:
            raise self.error("above max")
        if above is not None and val <= above:
            raise self.error("not above")
        if below is not None and val >= below:
            raise self.error("not below")
        return val

    def respond_info(self, msg):
        self.responses.append(msg)


class _FakeConfig:
    def __init__(self, printer, values=None):
        self._printer = printer
        self._values = dict(values or {})

    def get_printer(self):
        return self._printer

    def get(self, name, default=None):
        return self._values.get(name, default)

    def getboolean(self, name, default=False):
        return bool(self._values.get(name, default))

    def getint(self, name, default=None, minval=None, maxval=None):
        val = self._values.get(name, default)
        return int(val)

    def getfloat(self, name, default=None, minval=None, maxval=None,
                 above=None, below=None):
        val = self._values.get(name, default)
        return float(val)

    def getchoice(self, name, choices, default=None):
        val = self._values.get(name, default)
        if val not in choices:
            raise ValueError(f"invalid choice {val}")
        return val


class _FakePrinter:
    command_error = RuntimeError

    def __init__(self, objects=None):
        self.reactor = _FakeReactor()
        self.gcode = _FakeGCode()
        self.objects = {"gcode": self.gcode}
        if objects:
            self.objects.update(objects)
        self.events = []

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=_FakeGCode):
        if name in self.objects:
            return self.objects[name]
        if default is not _FakeGCode:
            return default
        raise KeyError(name)

    def lookup_objects(self, prefix):
        return [(k, v) for k, v in self.objects.items() if k.startswith(prefix)]

    def register_event_handler(self, event, cb):
        self.events.append((event, cb))


def _write_cal_run_csvs(directory, name, samples, moves, marks):
    base = os.path.join(directory, name)
    with open(base + "_pressure.csv", "w") as f:
        f.write("print_time,raw\n")
        for t, v in samples:
            f.write("%.6f,%d\n" % (t, int(round(v))))
    with open(base + "_extruder.csv", "w") as f:
        f.write("print_time,move_t,start_v,accel,start_e\n")
        for pt, mt, sv, ac in moves:
            f.write("%.6f,%.6f,%.6f,%.6f,0\n" % (pt, mt, sv, ac))
    with open(base + "_marks.csv", "w") as f:
        f.write("print_time,label\n")
        for t, lab in marks:
            f.write("%.6f,%s\n" % (t, lab))


def _synth_cal_run(tau=0.045, ks=(0.0, 0.02, 0.04, 0.06, 0.08, 0.10),
                   polarity=-1.0, dry_amp=0.0, gain=50000.0, noise_sd=400.0,
                   unsettled_first_scale=1.0, seed=1, add_glitches=True,
                   cycles=4):
    """Deterministic NumPy generator mirroring tools/pa/sim_pa.py."""
    dt = 0.00078125
    v_xy, seg, acc = 40.0, 14.0, 20000.0
    slow, fast = 2.0 / 2.405, 12.0 / 2.405

    def segment(t, ev):
        ta = v_xy / acc
        da = 0.5 * acc * ta * ta
        tc = (seg - 2.0 * da) / v_xy
        r = ev / v_xy
        out = [
            (t, ta, 0.0, acc * r),
            (t + ta, tc, v_xy * r, 0.0),
            (t + ta + tc, ta, v_xy * r, -acc * r),
        ]
        return out, t + 2.0 * ta + tc

    moves, marks, block_k = [], [], []
    t = 1.0
    dry_t = t
    marks.append((t, "dry"))
    for _ in range(6):
        _, t = segment(t, 0.0)
    t += 1.5
    for idx, k in enumerate(ks):
        t += 1.5
        marks.append((t, "k%g" % k))
        start = t
        for ev, n in [(slow, 4), (fast, 4)] * cycles + [(slow, 4)]:
            for _ in range(n):
                s_moves, t = segment(t, ev)
                moves.extend(s_moves)
        marks.append((t, "end%g" % k))
        block_k.append((start, t, k, unsettled_first_scale if idx == 0 else 1.0))
    t_end = t + 2.0

    ts = np.arange(0.0, t_end, dt)
    v = np.zeros_like(ts)
    for pt, mt, sv, ac in moves:
        sel = (ts >= pt) & (ts < pt + mt)
        v[sel] = sv + ac * (ts[sel] - pt)
    n_sm = max(1, int(0.038 / dt))
    vs = np.convolve(v, np.ones(n_sm) / n_sm, mode="same")
    kvec = np.zeros_like(ts)
    scale_vec = np.ones_like(ts)
    for s, e, k, sc in block_k:
        m = (ts >= s - 0.5) & (ts <= e + 1.0)
        kvec[m] = k
        scale_vec[m] = sc
    q_in = v + kvec * np.gradient(vs, dt)
    q_out = np.zeros_like(ts)
    for i in range(1, len(ts)):
        q_out[i] = q_out[i - 1] + dt / tau * (q_in[i - 1] - q_out[i - 1])
    rng = np.random.default_rng(seed)
    raw = (
        polarity * gain * scale_vec * q_out
        - 1600000.0
        + 300.0 * ts
        + rng.normal(0.0, noise_sd, len(ts))
        + 600.0 * np.sin(2.0 * np.pi * 208.0 * ts)
    )
    if dry_amp > 0.0:
        dm = (ts > dry_t) & (ts < dry_t + 2.2)
        raw[dm] += dry_amp * np.sin(2.0 * np.pi * 6.0 * ts[dm])
    keep = np.zeros(len(ts), bool)
    w = rng.uniform(0.0, 0.1)
    while w < ts[-1]:
        i0 = int(w / dt)
        keep[i0 + 1 : i0 + 64] = True
        w += 0.166 + rng.uniform(-0.01, 0.01)
    if add_glitches:
        glitch = rng.random(len(ts)) < 0.002
        raw[glitch] = 2426879.0
    samples = list(zip(ts[keep].tolist(), raw[keep].tolist()))
    return samples, moves, marks


def _synth_step_response(tau=0.05, force_sign=1, drift=2.0, noise_amp=0.5,
                         reps=4, gap_windows=()):
    """Pure-Python synthetic first-order step response trace (no numpy needed)."""
    slow, fast, med = 1.0, 5.0, 3.0
    seg, acc_t, dt = 0.5, 0.04, 0.001
    moves = [pa_tester.MoveData(0.0, 0.5, fast, 0.0)]
    t = 0.5
    cur = fast
    plan = [slow, fast] * reps + [med, slow]
    cv_starts = []
    for v in plan:
        moves.append(pa_tester.MoveData(t, acc_t, cur, (v - cur) / acc_t))
        t += acc_t
        cv_starts.append(t)
        moves.append(pa_tester.MoveData(t, seg, v, 0.0))
        t += seg
        cur = v

    n = int(t / dt)
    q = fast
    samples = []
    m_idx = 0
    for i in range(n):
        ti = i * dt
        while m_idx + 1 < len(moves) and ti >= moves[m_idx].print_time + moves[m_idx].move_t:
            m_idx += 1
        m = moves[m_idx]
        v = m.start_v + m.accel * (ti - m.print_time)
        q += (dt / tau) * (v - q)
        skip = False
        for g_idx in gap_windows:
            if g_idx < len(cv_starts):
                gs = cv_starts[g_idx]
                if gs + 0.004 < ti < gs + 0.030:
                    skip = True
                    break
        if skip:
            continue
        noise = noise_amp * math.sin(i * 1.6180339)
        samples.append((ti, force_sign * 1000.0 * q + drift * ti + noise))
    return samples, moves


def _synth_overshoot_trace(system_pa, configured_pa, force_sign=1,
                           smooth_time=0.04, slow=1.0, fast=5.0, reps=3):
    """Simulate Klipper PA + first-order nozzle over slow<->fast transitions."""
    acc_t = smooth_time
    seg = 0.4
    dt = 0.0005
    moves = [pa_tester.MoveData(0.0, seg, fast, 0.0)]
    t = seg
    cur = fast
    for _ in range(reps):
        for target in (slow, fast):
            moves.append(pa_tester.MoveData(t, acc_t, cur, (target - cur) / acc_t))
            t += acc_t
            moves.append(pa_tester.MoveData(t, seg, target, 0.0))
            t += seg
            cur = target

    n = int(t / dt)
    times = [i * dt for i in range(n)]
    vels = []
    m_idx = 0
    for ti in times:
        while m_idx + 1 < len(moves) and ti >= moves[m_idx].print_time + moves[m_idx].move_t:
            m_idx += 1
        m = moves[m_idx]
        vels.append(m.start_v + m.accel * (ti - m.print_time))

    # Commanded positions + PA advance + simple triangular smoothing
    pos = []
    acc_p = 0.0
    for v in vels:
        acc_p += v * dt
        pos.append(acc_p)
    pa_pos = [
        pos[i] + configured_pa * vels[i]
        for i in range(n)
    ]
    # Smooth pa_pos velocity with a small boxcar of width smooth_time
    hw = max(1, int(round(0.5 * smooth_time / dt)))
    pa_v = [0.0] + [(pa_pos[i] - pa_pos[i - 1]) / dt for i in range(1, n)]
    # Prefix sum for fast O(n) smoothing
    pref = [0.0] * (n + 1)
    for i, pv in enumerate(pa_v):
        pref[i + 1] = pref[i] + pv
    sm_v = [
        (pref[min(n, i + hw + 1)] - pref[max(0, i - hw)])
        / (min(n, i + hw + 1) - max(0, i - hw))
        for i in range(n)
    ]
    sm_pos = []
    cur_p = pa_pos[0]
    for sv in sm_v:
        cur_p += sv * dt
        sm_pos.append(cur_p)

    # First-order nozzle flow response
    actual = [sm_pos[0]]
    alpha = dt / system_pa
    last = sm_pos[0]
    for p in sm_pos[1:]:
        last += (p - last) * alpha
        actual.append(last)
    samples = [
        (times[i], force_sign * 5000.0 * (sm_pos[i] - actual[i]))
        for i in range(0, n, 2)
    ]
    return samples, moves


class PATesterStartupAndDispatchTests(unittest.TestCase):
    def test_pa_tester_init_does_not_import_numpy_or_scipy(self):
        """PATester.__init__ must NEVER import numpy or scipy at startup."""
        real_import = pa_tester.importlib.import_module

        def forbid_numpy(name, *args, **kwargs):
            if name in ("numpy", "scipy"):
                raise AssertionError(f"PATester.__init__ eagerly imported {name}")
            return real_import(name, *args, **kwargs)

        for use_scipy in (False, True):
            printer = _FakePrinter()
            cfg = _FakeConfig(
                printer,
                {
                    "use_scipy": use_scipy,
                    "force_sensor": "pa_pressure_log",
                    "high_flow": 10.0,
                    "purge_length": 20.0,
                    "max_fit_mse": 0.002,
                    "max_start_gap": 0.015,
                    "segment_jitter": 0.1,
                },
            )
            with mock.patch.object(pa_tester.importlib, "import_module", side_effect=forbid_numpy):
                tester = pa_tester.PATester(cfg)
            self.assertIsNone(tester.numpy)
            self.assertIsNone(tester.scipy)
            self.assertIn("TEST_PRESSURE_ADVANCE", printer.gcode.commands)
            self.assertIn("PA_CALIBRATE", printer.gcode.commands)
            self.assertEqual(tester.methods["step_response"].MAX_FIT_MSE_PHASE1, 0.002)
            self.assertEqual(tester.methods["step_response"].max_start_gap, 0.015)
            self.assertEqual(tester.get_status(0.0), {})

    def test_find_k2pa_resolution_order_and_disable(self):
        with tempfile.TemporaryDirectory() as td:
            fake_bin = os.path.join(td, "k2pa")
            with open(fake_bin, "w") as f:
                f.write("#!/bin/sh\necho ok\n")
            os.chmod(fake_bin, 0o755)
            non_exec = os.path.join(td, "not_exec")
            with open(non_exec, "w") as f:
                f.write("nope\n")
            os.chmod(non_exec, 0o644)

            for mod in (pa_pressure_log, pa_tester):
                with mock.patch.dict(os.environ, {"K2PA_BIN": fake_bin}):
                    self.assertEqual(mod.find_k2pa(), os.path.normpath(fake_bin))
                with mock.patch.dict(os.environ, {"K2PA_BIN": ""}):
                    self.assertIsNone(mod.find_k2pa())
                with mock.patch.dict(os.environ, {"K2PA_BIN": non_exec}):
                    self.assertIsNone(mod.find_k2pa())
                with mock.patch.dict(os.environ, {"K2PA_BIN": os.path.join(td, "missing")}):
                    self.assertIsNone(mod.find_k2pa())

    def test_pa_pressure_log_analysis_command_and_cmd_exec(self):
        with tempfile.TemporaryDirectory() as td:
            stub = os.path.join(td, "k2pa_stub")
            expected_json = {
                "best": 0.04,
                "skipped": [],
                "fitted": 0.0425,
                "r2": 0.995,
                "no_undershoot": 0.04,
                "snr": 42.0,
                "step": 250000,
                "fill": 0.91,
                "dry_fraction": 0.02,
                "reliable": True,
                "problems": [],
                "table": [
                    {"k": 0.04, "balance": -0.01, "err": 0.03,
                     "over": 0.01, "under": 0.02, "snr": 42.0, "fill": 0.91}
                ],
            }
            with open(stub, "w") as f:
                f.write(
                    "#!/bin/sh\n"
                    'if [ "$1" != "cal-run" ]; then exit 2; fi\n'
                    "printf '%%s\\n' '%s'\n" % json.dumps(expected_json)
                )
            os.chmod(stub, 0o755)

            with mock.patch.dict(os.environ, {"K2PA_BIN": stub}):
                self.assertEqual(
                    pa_pressure_log.analysis_command(td, "demo"),
                    [stub, "cal-run", td, "demo"],
                )
            with mock.patch.dict(os.environ, {"K2PA_BIN": ""}):
                self.assertEqual(
                    pa_pressure_log.analysis_command(td, "demo"),
                    [sys.executable, pa_pressure_log.ANALYSIS, td, "demo"],
                )

            printer = _FakePrinter()
            cfg = _FakeConfig(printer, {"output_dir": td})
            mod = pa_pressure_log.PAPressureLog(cfg)
            gcmd = _FakeGCodeCmd({"NAME": "demo", "SLOT": "A", "SAVE": "1"})
            with mock.patch.dict(os.environ, {"K2PA_BIN": stub}):
                mod.cmd_PA_CAL_ANALYZE(gcmd)
            self.assertIn("CFS_SLOT_SET SLOT=A PA=0.0425", printer.gcode.scripts)
            status = mod.get_status(0.0)
            self.assertFalse(status["analysing"])
            self.assertTrue(status["last"]["saved"])
            self.assertNotIn("table", status["last"])
            self.assertAlmostEqual(status["last"]["fitted"], 0.0425)

    def test_analyze_pa_offline_script_still_imports_pa_analysis(self):
        if np is None:
            self.skipTest("numpy not available")
        script = ROOT / "tools" / "pa" / "analyze_pa.py"
        if not script.is_file():
            self.skipTest("tools/pa/analyze_pa.py not present")
        # Importing pa_analysis directly from EXTRAS must keep working cleanly
        self.assertTrue(hasattr(pa_analysis, "load"))
        self.assertTrue(hasattr(pa_analysis, "analyse"))
        self.assertTrue(hasattr(pa_analysis, "recommend"))
        self.assertTrue(hasattr(pa_analysis, "run"))


class CalRunParityTests(unittest.TestCase):
    def setUp(self):
        if HOST_K2PA is None:
            self.skipTest("K2PA_BIN not set and no host k2pa binary built")

    def _assert_cal_run_matches_python(self, td, name):
        rs_proc = _run_k2pa_cli("cal-run", extra_args=(td, name))
        self.assertEqual(
            rs_proc.returncode,
            0,
            f"k2pa cal-run failed: {rs_proc.stderr.decode(errors='replace')}",
        )
        rs_out = rs_proc.stdout.decode("utf-8").strip()
        rs_obj = json.loads(rs_out)
        if pa_analysis is None:
            return rs_obj
        py_obj = pa_analysis.run(td, name)
        self.assertEqual(set(rs_obj.keys()), set(py_obj.keys()))
        for key in ("reliable", "problems", "skipped", "best", "no_undershoot", "step"):
            if key in py_obj:
                self.assertEqual(rs_obj[key], py_obj[key], f"mismatch on {key}")
        for key in ("fitted", "r2", "snr", "fill", "dry_fraction"):
            if key in py_obj:
                pv, rv = py_obj[key], rs_obj[key]
                if pv is None:
                    self.assertIsNone(rv, f"expected None for {key}")
                elif isinstance(pv, float) and math.isnan(pv):
                    self.assertTrue(math.isnan(rv), f"expected NaN for {key}")
                else:
                    self.assertAlmostEqual(rv, pv, delta=1e-6, msg=f"mismatch on {key}")
        if "table" in py_obj:
            self.assertEqual(len(rs_obj["table"]), len(py_obj["table"]))
            for r_row, p_row in zip(rs_obj["table"], py_obj["table"]):
                self.assertEqual(set(r_row.keys()), set(p_row.keys()))
                for k, pv in p_row.items():
                    rv = r_row[k]
                    if isinstance(pv, float) and math.isnan(pv):
                        self.assertTrue(math.isnan(rv))
                    else:
                        self.assertAlmostEqual(rv, pv, delta=1e-6, msg=f"table[{k}]")
        return rs_obj

    def test_nominal_polarities_and_glitches_parity(self):
        if np is None:
            self.skipTest("numpy not available for synthetic oracle")
        with tempfile.TemporaryDirectory() as td:
            for idx, (tau, pol) in enumerate(((0.035, -1.0), (0.045, 1.0), (0.055, -1.0))):
                samples, moves, marks = _synth_cal_run(
                    tau=tau, polarity=pol, seed=idx + 1, add_glitches=True
                )
                name = f"nom_{idx}"
                _write_cal_run_csvs(td, name, samples, moves, marks)
                res = self._assert_cal_run_matches_python(td, name)
                self.assertTrue(res["reliable"], res["problems"])
                self.assertAlmostEqual(res["fitted"], tau, delta=0.015)

    def test_dry_wiggle_and_unsettled_first_block_parity(self):
        if np is None:
            self.skipTest("numpy not available for synthetic oracle")
        with tempfile.TemporaryDirectory() as td:
            # High dry wiggle (below 30k glitch outlier threshold, ~40% of step)
            samples, moves, marks = _synth_cal_run(
                gain=10000.0, dry_amp=25000.0, seed=10
            )
            _write_cal_run_csvs(td, "dry", samples, moves, marks)
            res = self._assert_cal_run_matches_python(td, "dry")
            self.assertFalse(res["reliable"])
            self.assertTrue(any("head motion" in p for p in res["problems"]))

            # Unsettled first block -> skipped
            samples, moves, marks = _synth_cal_run(unsettled_first_scale=0.65, seed=11)
            _write_cal_run_csvs(td, "unsettled", samples, moves, marks)
            res2 = self._assert_cal_run_matches_python(td, "unsettled")
            self.assertEqual(res2["skipped"], [0.0])

    def test_too_few_blocks_low_step_short_empty_and_missing(self):
        with tempfile.TemporaryDirectory() as td:
            # Missing CSV -> non-zero exit
            missing = _run_k2pa_cli("cal-run", extra_args=(td, "does_not_exist"))
            self.assertNotEqual(missing.returncode, 0)

            # Empty pressure CSV -> matches pa_analysis.py (non-zero exit)
            _write_cal_run_csvs(td, "empty", [], [], [])
            empty = _run_k2pa_cli("cal-run", extra_args=(td, "empty"))
            self.assertNotEqual(empty.returncode, 0)

            # Short log -> no PA blocks found
            short_samples = [(i * 0.01, -1600000.0) for i in range(25)]
            _write_cal_run_csvs(
                td, "short", short_samples, [], [(1.0, "k0.04"), (4.0, "end0.04")]
            )
            res_short = self._assert_cal_run_matches_python(td, "short")
            self.assertEqual(
                res_short,
                {"reliable": False, "problems": ["no PA blocks found in log"]},
            )

            if np is not None:
                # Only 2 PA values + low step
                samples, moves, marks = _synth_cal_run(
                    ks=(0.02, 0.06), gain=1000.0, noise_sd=300.0, seed=12
                )
                _write_cal_run_csvs(td, "few_low", samples, moves, marks)
                res_few = self._assert_cal_run_matches_python(td, "few_low")
                self.assertFalse(res_few["reliable"])
                self.assertIn("too few PA values logged", res_few["problems"])
                self.assertTrue(any("no flow step" in p for p in res_few["problems"]))


class StepResponseParityTests(unittest.TestCase):
    def setUp(self):
        if HOST_K2PA is None:
            self.skipTest("K2PA_BIN not set and no host k2pa binary built")

    def _compare_step_response(self, samples, moves, force_sign,
                               filter_window=0.01, max_fit_mse=0.001,
                               max_start_gap=0.0):
        rs_test = pa_tester.StepResponseTest(None)
        rs_test.MAX_FIT_MSE_PHASE1 = max_fit_mse
        rs_test.max_start_gap = max_start_gap
        sf_rs = pa_tester.TriangularWindowFilter(None, filter_window)
        rs_vtaus, rs_overall = rs_test._run_k2pa(
            HOST_K2PA, samples, moves, sf_rs, force_sign
        )
        if np is None:
            return rs_vtaus, rs_overall
        np_test = pa_tester.StepResponseTest(None, np)
        np_test.MAX_FIT_MSE_PHASE1 = max_fit_mse
        np_test.max_start_gap = max_start_gap
        sf_np = pa_tester.TriangularWindowFilter(np, filter_window)
        np_vtaus, np_overall = np_test._run_numpy(
            samples, moves, sf_np, force_sign
        )
        self.assertEqual(sorted(rs_vtaus.keys()), sorted(np_vtaus.keys()))
        for vk in np_vtaus:
            self.assertAlmostEqual(rs_vtaus[vk], float(np_vtaus[vk]), delta=1e-6)
        self.assertAlmostEqual(rs_overall, float(np_overall), delta=1e-6)
        return rs_vtaus, rs_overall

    def test_step_response_parity_both_polarities_and_drift(self):
        for tau, sign in ((0.035, 1), (0.055, -1)):
            samples, moves = _synth_step_response(tau=tau, force_sign=sign, drift=3.0)
            # Verify auto-detected force sign agrees
            detected = pa_tester.detect_force_sign(samples, moves)
            self.assertEqual(detected, sign)
            _, overall = self._compare_step_response(samples, moves, sign)
            self.assertAlmostEqual(overall, tau, delta=0.005)

            # Verify CLI auto-detection when force_sign=0
            proc = _run_k2pa_cli(
                "step-response",
                payload={
                    "samples": samples,
                    "moves": [(m.print_time, m.move_t, m.start_v, m.accel) for m in moves],
                    "filter_window": 0.01,
                    "max_fit_mse": 0.001,
                    "max_start_gap": 0.0,
                    "force_sign": 0,
                },
            )
            self.assertEqual(proc.returncode, 0, proc.stderr.decode())
            obj = json.loads(proc.stdout.decode())
            self.assertEqual(obj["status"], "ok")
            self.assertEqual(obj["force_sign"], sign)
            self.assertAlmostEqual(obj["overall_tau"], overall, delta=1e-9)

    def test_step_response_max_start_gap_parity(self):
        samples, moves = _synth_step_response(tau=0.045, force_sign=1, gap_windows=(0, 3))
        _, overall = self._compare_step_response(
            samples, moves, force_sign=1, max_start_gap=0.015
        )
        self.assertAlmostEqual(overall, 0.045, delta=0.005)

        proc = _run_k2pa_cli(
            "step-response",
            payload={
                "samples": samples,
                "moves": [(m.print_time, m.move_t, m.start_v, m.accel) for m in moves],
                "filter_window": 0.01,
                "max_fit_mse": 0.001,
                "max_start_gap": 0.015,
                "force_sign": 1,
            },
        )
        obj = json.loads(proc.stdout.decode())
        # 8 windows total, 2 had a 26 ms gap > 15 ms -> 6 windows remain
        self.assertTrue(
            any("total: 6" in line for line in obj["phase1_report"]),
            obj["phase1_report"],
        )

    def test_step_response_scipy_mode_and_error_cases(self):
        samples, moves = _synth_step_response(tau=0.042, force_sign=-1, drift=0.0)
        mv_list = [(m.print_time, m.move_t, m.start_v, m.accel) for m in moves]

        cd_obj = json.loads(
            _run_k2pa_cli(
                "step-response",
                payload={"samples": samples, "moves": mv_list, "force_sign": -1, "use_scipy": False},
            ).stdout.decode()
        )
        br_obj = json.loads(
            _run_k2pa_cli(
                "step-response",
                payload={"samples": samples, "moves": mv_list, "force_sign": -1, "use_scipy": True},
            ).stdout.decode()
        )
        self.assertEqual(cd_obj["status"], "ok")
        self.assertEqual(br_obj["status"], "ok")
        self.assertAlmostEqual(cd_obj["overall_tau"], br_obj["overall_tau"], delta=1e-5)

        # Wrong force sign -> noisy_data (all windows rejected with wrong_b_sign)
        bad_sign = json.loads(
            _run_k2pa_cli(
                "step-response",
                payload={"samples": samples, "moves": mv_list, "force_sign": 1},
            ).stdout.decode()
        )
        self.assertEqual(bad_sign["status"], "noisy_data")
        self.assertTrue(any("wrong_b_sign" in l for l in bad_sign["phase1_report"]))

        # Empty moves / no samples / undetectable sign
        for payload, want in (
            ({"samples": [], "moves": [], "force_sign": 1}, "no_moves"),
            ({"samples": [[999.0, 1.0]], "moves": mv_list, "force_sign": 1}, "no_samples"),
            ({"samples": [], "moves": mv_list, "force_sign": 0}, "no_force_sign"),
        ):
            out = json.loads(_run_k2pa_cli("step-response", payload=payload).stdout.decode())
            self.assertEqual(out["status"], want)


class SearchOvershootParityTests(unittest.TestCase):
    def setUp(self):
        if HOST_K2PA is None:
            self.skipTest("K2PA_BIN not set and no host k2pa binary built")

    def test_overshoot_eval_parity_both_polarities(self):
        printer = _FakePrinter()
        for sign in (1, -1):
            for cfg_pa, expect_ov in ((0.015, False), (0.12, True)):
                samples, moves = _synth_overshoot_trace(
                    system_pa=0.05, configured_pa=cfg_pa, force_sign=sign
                )
                sf = pa_tester.TriangularWindowFilter(np, 0.01)
                so_rs = pa_tester.SearchOvershootTest(printer)
                ov_rs, vr_rs = so_rs._eval_k2pa(
                    HOST_K2PA, samples, moves, 0.04, sf, cfg_pa, sign
                )
                self.assertEqual(ov_rs, expect_ov)
                if np is not None:
                    so_np = pa_tester.SearchOvershootTest(printer, np)
                    ov_np, vr_np = so_np._eval_numpy(
                        samples, moves, 0.04, sf, cfg_pa, sign
                    )
                    self.assertEqual(ov_rs, ov_np)
                    self.assertEqual(len(vr_rs), len(vr_np))
                    for a, b in zip(vr_rs, vr_np):
                        self.assertEqual(a.velocity, b.velocity)
                        self.assertEqual(a.overshoot, b.overshoot)
                        self.assertEqual(a.n_overshoot, b.n_overshoot)
                        self.assertEqual(len(a.ratios), len(b.ratios))
                        for ra, rb in zip(a.ratios, b.ratios):
                            self.assertAlmostEqual(ra, float(rb), delta=1e-6)

    def test_posterior_and_corrected_pa_parity(self):
        observations = [
            (0.05, False),
            (0.10, True),
            (0.20, True),
            (0.075, True),
            (0.062, False),
            (0.068, True),
            (0.065, False),
        ]
        smooth_time = 0.04
        filter_window = 0.02
        area = math.pi * (1.75 / 2.0) ** 2
        slow_v = 2.0 / area
        fast_v = 10.0 / area
        accel = (fast_v - slow_v) / smooth_time

        for pa_min, pa_max in ((0.0, 2.0), (0.02, 0.15)):
            proc = _run_k2pa_cli(
                "search-overshoot",
                payload={
                    "pa_min": pa_min,
                    "pa_max": pa_max,
                    "observations": [
                        {"pa": p, "overshoot": o} for p, o in observations
                    ],
                    "ci_levels": [0.90, 0.95],
                    "correction": {
                        "smooth_time": smooth_time,
                        "filter_window": filter_window,
                        "slow_velocity": slow_v,
                        "fast_velocity": fast_v,
                        "accel": accel,
                    },
                },
            )
            self.assertEqual(proc.returncode, 0, proc.stderr.decode())
            rs = json.loads(proc.stdout.decode())
            if np is not None:
                post = pa_tester.PAPosterior(np, pa_min, pa_max)
                for p, o in observations:
                    post.update(p, o)
                py_med = float(post.median())
                py_ci90 = tuple(float(x) for x in post.ci(0.90))
                py_ci95 = tuple(float(x) for x in post.ci(0.95))
                printer = _FakePrinter()
                so = pa_tester.SearchOvershootTest(printer, np)
                sf = pa_tester.TriangularWindowFilter(np, filter_window)
                py_corr = float(
                    so._find_corrected_pa(
                        py_med, smooth_time, sf, slow_v, fast_v, accel
                    )
                )
                self.assertAlmostEqual(rs["median"], py_med, delta=1e-9)
                cis = {lvl: (lo, hi) for lvl, lo, hi in rs["cis"]}
                self.assertAlmostEqual(cis[0.90][0], py_ci90[0], delta=1e-9)
                self.assertAlmostEqual(cis[0.90][1], py_ci90[1], delta=1e-9)
                self.assertAlmostEqual(cis[0.95][0], py_ci95[0], delta=1e-9)
                self.assertAlmostEqual(cis[0.95][1], py_ci95[1], delta=1e-9)
                self.assertAlmostEqual(rs["corrected_pa"], py_corr, delta=1e-9)


class EndToEndPATesterNoForkNoNumpyTests(unittest.TestCase):
    def setUp(self):
        if HOST_K2PA is None:
            self.skipTest("K2PA_BIN not set and no host k2pa binary built")

    def _make_harness(self, method_default, collect_fn, extra_cfg=None):
        class _FakeExtruder:
            def __init__(self):
                self.accel_limit = 5000.0
                self.pa_extrude_only = False

            def get_name(self):
                return "extruder"

            def get_status(self, eventtime):
                return {
                    "filament_diameter": 1.75,
                    "smooth_time": 0.04,
                    "can_extrude": True,
                    "pressure_advance": 0.03,
                }

            def set_extrude_only_accel_limit(self, val):
                old = self.accel_limit
                self.accel_limit = val
                return old

            def set_enable_pa_for_extrude_only_moves(self, flag):
                old = self.pa_extrude_only
                self.pa_extrude_only = flag
                return old

        extruder = _FakeExtruder()

        class _FakeToolhead:
            def get_extruder(self):
                return extruder

            def get_position(self):
                return [0.0, 0.0, 0.0, 0.0]

            def move(self, pos, speed):
                pass

            def wait_moves(self):
                pass

            def set_position(self, pos):
                pass

            def get_last_move_time(self):
                return 0.0

        loadcell = types.SimpleNamespace(add_client=lambda cb: None)
        printer = _FakePrinter(
            {"toolhead": _FakeToolhead(), "extruder": extruder, "pa_pressure_log": loadcell}
        )
        cfg_vals = {
            "force_sensor": "pa_pressure_log",
            "method": method_default,
            "high_flow": 10.0,
            "slow_flow": 2.0,
            "purge_length": 20.0,
            "segment_time": 0.5,
            "test_repetitions": 4,
            "filter_window": 0.01,
        }
        if extra_cfg:
            cfg_vals.update(extra_cfg)
        tester = pa_tester.PATester(_FakeConfig(printer, cfg_vals))

        class _StubCollector:
            def __init__(self, p, e, lc):
                self.extruder = e

            def collect(self, run_test_cb):
                run_test_cb()
                return collect_fn(printer.gcode.scripts)

        return printer, tester, _StubCollector

    def test_step_response_and_search_overshoot_use_k2pa_without_fork_or_numpy(self):
        real_import = pa_tester.importlib.import_module

        def forbid_numpy(name, *args, **kwargs):
            if name in ("numpy", "scipy"):
                raise AssertionError(f"must not import {name} when k2pa is active")
            return real_import(name, *args, **kwargs)

        def forbid_fork(*args, **kwargs):
            raise AssertionError("must not call multiprocessing.Process when k2pa is active")

        # 1) StepResponse via PA_CALIBRATE
        sr_samples, sr_moves = _synth_step_response(tau=0.048, force_sign=-1)
        printer, tester, stub_collector = self._make_harness(
            "step_response", lambda _scripts: (sr_samples, sr_moves)
        )
        gcmd = _FakeGCodeCmd()
        with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}), \
                mock.patch.object(pa_tester, "PACalibrationDataCollector", stub_collector), \
                mock.patch.object(pa_tester.multiprocessing, "Process", side_effect=forbid_fork), \
                mock.patch.object(pa_tester.importlib, "import_module", side_effect=forbid_numpy):
            tester.cmd_PA_CALIBRATE(gcmd)

        status = tester.get_status(0.0)
        self.assertEqual(status["last_pressure_advance_test"], "step_response")
        self.assertAlmostEqual(status["last_pressure_advance"], 0.048, delta=0.005)
        self.assertEqual(len(status["last_measured_pressure_advance"]), 2)
        self.assertTrue(
            any(s.startswith("SET_PRESSURE_ADVANCE ADVANCE=") for s in printer.gcode.scripts)
        )

        # 2) SearchOvershoot via TEST_PRESSURE_ADVANCE (also compare against NumPy fallback!)
        def ov_collector(scripts):
            pa = 0.0
            for s in reversed(scripts):
                if s.startswith("SET_PRESSURE_ADVANCE ADVANCE="):
                    pa = float(s.split("=", 1)[1])
                    break
            return _synth_overshoot_trace(system_pa=0.055, configured_pa=pa, force_sign=1)

        p_rs, t_rs, col_rs = self._make_harness(
            "search_overshoot", ov_collector, extra_cfg={"extrude_force_sign": 1}
        )
        gcmd_rs = _FakeGCodeCmd({"PA_RANGE": "0.02,0.12"})
        with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}), \
                mock.patch.object(pa_tester, "PACalibrationDataCollector", col_rs), \
                mock.patch.object(pa_tester.multiprocessing, "Process", side_effect=forbid_fork), \
                mock.patch.object(pa_tester.importlib, "import_module", side_effect=forbid_numpy):
            t_rs.cmd_TEST_PRESSURE_ADVANCE(gcmd_rs)

        st_rs = t_rs.get_status(0.0)
        self.assertEqual(st_rs["last_pressure_advance_test"], "search_overshoot")
        self.assertGreater(st_rs["last_pressure_advance"], 0.03)
        self.assertLess(st_rs["last_pressure_advance"], 0.09)

        if np is not None:
            p_np, t_np, col_np = self._make_harness(
                "search_overshoot", ov_collector, extra_cfg={"extrude_force_sign": 1}
            )
            gcmd_np = _FakeGCodeCmd({"PA_RANGE": "0.02,0.12"})
            with mock.patch.dict(os.environ, {"K2PA_BIN": ""}), \
                    mock.patch.object(pa_tester, "PACalibrationDataCollector", col_np):
                t_np.cmd_TEST_PRESSURE_ADVANCE(gcmd_np)
            st_np = t_np.get_status(0.0)
            self.assertEqual(p_rs.gcode.scripts, p_np.gcode.scripts)
            self.assertAlmostEqual(
                st_rs["last_pressure_advance"], st_np["last_pressure_advance"], delta=1e-6
            )
            self.assertAlmostEqual(
                st_rs["last_measured_pressure_advance"][0],
                st_np["last_measured_pressure_advance"][0],
                delta=1e-6,
            )


if __name__ == "__main__":
    unittest.main()
