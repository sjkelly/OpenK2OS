"""Oracle parity and zero-NumPy integration tests for pure-Rust input shaper
Welch PSD, LIS2DW sample unpacking, and shaper auto-tuning (`k2pa` +
`patches/klipper/0013-shaper-calibrate-k2pa.patch`).

Works both from the repository checkout (assembling `klippy` into a temporary
directory via `tools/assemble.py` with `-F 0` zero-fuzz patch verification)
and inside an already-assembled `nix flake check` test tree (`ROOT/klippy`).
"""

import csv
import importlib
import importlib.util
import json
import math
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]

try:
    import numpy as np
except ImportError:
    np = None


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


def _run_k2pa_cli(subcmd, payload):
    return subprocess.run(
        [HOST_K2PA, subcmd],
        input=json.dumps(payload, separators=(",", ":")).encode("utf-8"),
        capture_output=True,
        timeout=30,
        check=False,
    )


def _generate_damped_sweep(
    res_freq=54.8,
    damping=0.095,
    fs=1600.0,
    duration=12.0,
    primary_axis="x",
    secondary_freq=96.4,
    seed=42,
):
    """Simulate a 1600 Hz 3-axis accelerometer capture of a linear chirp
    (5 -> 135 Hz) exciting a second-order damped mechanical resonance."""
    n = int(round(fs * duration))
    dt = 1.0 / fs
    f0, f1 = 5.0, 135.0
    chirp_k = (f1 - f0) / duration

    zeta_2 = 0.12
    state = seed & 0xFFFFFFFF
    samples = []
    for i in range(n):
        t = round(i * dt, 6)
        inst_freq = f0 + chirp_k * t
        phase = 2.0 * math.pi * (f0 * t + 0.5 * chirp_k * t * t)

        # Exact continuous-time 2nd-order accelerometer transmissibility
        r1 = inst_freq / res_freq
        g1 = (r1 * r1) / math.sqrt((1.0 - r1 * r1) ** 2 + (2.0 * damping * r1) ** 2)
        phi1 = math.atan2(2.0 * damping * r1, 1.0 - r1 * r1)
        resp_1 = 900.0 * math.sqrt(inst_freq) * g1 * math.sin(phase - phi1)

        r2 = inst_freq / secondary_freq
        g2 = (r2 * r2) / math.sqrt((1.0 - r2 * r2) ** 2 + (2.0 * zeta_2 * r2) ** 2)
        phi2 = math.atan2(2.0 * zeta_2 * r2, 1.0 - r2 * r2)
        resp_2 = 180.0 * math.sqrt(inst_freq) * g2 * math.sin(phase - phi2)

        state = (1664525 * state + 1013904223) & 0xFFFFFFFF
        n1 = ((state >> 8) / float(1 << 23) - 0.5) * 45.0
        state = (1664525 * state + 1013904223) & 0xFFFFFFFF
        n2 = ((state >> 8) / float(1 << 23) - 0.5) * 45.0
        state = (1664525 * state + 1013904223) & 0xFFFFFFFF
        n3 = ((state >> 8) / float(1 << 23) - 0.5) * 35.0

        main_sig = resp_1 + resp_2 + n1
        cross_sig = 0.08 * resp_1 + n2
        z_sig = 0.04 * resp_2 + n3

        if primary_axis == "x":
            samples.append((t, round(main_sig, 6), round(cross_sig, 6), round(z_sig, 6)))
        else:
            samples.append((t, round(cross_sig, 6), round(main_sig, 6), round(z_sig, 6)))
    return samples


class _FakeAccelClient:
    def __init__(self, samples):
        self._samples = samples

    def has_valid_samples(self):
        return bool(self._samples)

    def get_samples(self):
        return self._samples


class _FakeReactor:
    def __init__(self):
        self.t = 10.0
        self.pauses = 0

    def monotonic(self):
        return self.t

    def pause(self, waketime):
        self.pauses += 1
        time.sleep(0.002)
        self.t = max(self.t, waketime)
        return self.t


class _FakeToolhead:
    def __init__(self):
        self.wait_moves_calls = 0

    def wait_moves(self):
        self.wait_moves_calls += 1


class _FakeGCode:
    def __init__(self):
        self.infos = []

    def respond_info(self, msg, log=True):
        self.infos.append(msg)


class _FakePrinter:
    command_error = RuntimeError

    def __init__(self):
        self.reactor = _FakeReactor()
        self.toolhead = _FakeToolhead()
        self.gcode = _FakeGCode()
        self.objects = {
            "toolhead": self.toolhead,
            "gcode": self.gcode,
        }

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        if name in self.objects:
            return self.objects[name]
        return default


class _AssembledKlippyContext:
    """Loads patched `extras.shaper_calibrate` from a freshly assembled klippy
    tree (or from `ROOT/klippy` inside `nix flake check`)."""

    def __init__(self):
        self._tmpdir = None
        self.klippy_dir = None
        self.assembled_via_tool = False

    def setup(self):
        upstream_klippy = ROOT / "upstream" / "klipper" / "klippy" / "klippy.py"
        if upstream_klippy.is_file():
            self._tmpdir = tempfile.mkdtemp(prefix="k2shaper_assembled_")
            res = subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "tools" / "assemble.py"),
                    "--source-root",
                    str(ROOT),
                    "--out",
                    self._tmpdir,
                    "--skip-k2plus-regen",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            if res.returncode != 0:
                raise RuntimeError(
                    f"tools/assemble.py failed:\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
                )
            self.klippy_dir = pathlib.Path(self._tmpdir) / "klippy"
            self.assembled_via_tool = True
        elif (ROOT / "klippy" / "extras" / "shaper_calibrate.py").is_file():
            self.klippy_dir = ROOT / "klippy"
        else:
            raise RuntimeError("Neither upstream/klipper submodule nor assembled klippy/ found")

        if str(self.klippy_dir) not in sys.path:
            sys.path.insert(0, str(self.klippy_dir))

        if "extras" not in sys.modules:
            pkg = types.ModuleType("extras")
            pkg.__path__ = [str(self.klippy_dir / "extras")]
            sys.modules["extras"] = pkg
        else:
            pkg = sys.modules["extras"]
            ep = str(self.klippy_dir / "extras")
            if ep not in pkg.__path__:
                pkg.__path__.insert(0, ep)

        for mod_name in ("shaper_defs", "shaper_calibrate"):
            full = "extras." + mod_name
            spec = importlib.util.spec_from_file_location(
                full, self.klippy_dir / "extras" / (mod_name + ".py")
            )
            mod = importlib.util.module_from_spec(spec)
            sys.modules[full] = mod
            spec.loader.exec_module(mod)

        return sys.modules["extras.shaper_calibrate"], sys.modules["extras.shaper_defs"]

    def cleanup(self):
        if self._tmpdir and os.path.isdir(self._tmpdir):
            shutil.rmtree(self._tmpdir, ignore_errors=True)


class K2ShaperCalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._ctx = _AssembledKlippyContext()
        cls.shaper_calibrate, cls.shaper_defs = cls._ctx.setup()
        cls.sweep_x = _generate_damped_sweep(
            res_freq=54.8, damping=0.095, primary_axis="x", secondary_freq=96.4, seed=101
        )
        cls.sweep_y = _generate_damped_sweep(
            res_freq=43.5, damping=0.105, primary_axis="y", secondary_freq=81.2, seed=202
        )

    @classmethod
    def tearDownClass(cls):
        cls._ctx.cleanup()

    def test_01_assemble_applies_0013_patch_zero_fuzz(self):
        """Verify 0013-shaper-calibrate-k2pa.patch applies cleanly with -F 0."""
        sc_file = self._ctx.klippy_dir / "extras" / "shaper_calibrate.py"
        self.assertTrue(sc_file.is_file())
        source = sc_file.read_text(encoding="utf-8")
        self.assertIn("find_k2pa", source)
        self.assertIn("shaper-psd", source)
        self.assertIn("shaper-fit", source)
        self.assertIn("sched_setaffinity", source)
        self.assertIn("toolhead.wait_moves()", source)

        # If upstream submodule is available in this checkout, run assemble.py explicitly
        if (ROOT / "upstream" / "klipper" / "klippy" / "klippy.py").is_file():
            with tempfile.TemporaryDirectory() as td:
                res = subprocess.run(
                    [
                        sys.executable,
                        str(ROOT / "tools" / "assemble.py"),
                        "--source-root",
                        str(ROOT),
                        "--out",
                        td,
                        "--skip-k2plus-regen",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(res.returncode, 0, res.stderr)
                self.assertTrue((pathlib.Path(td) / "klippy" / "extras" / "shaper_calibrate.py").is_file())

    def test_02_psd_and_shaper_fit_parity_against_numpy_oracle(self):
        """Compare k2pa-backed ShaperCalibrate vs numpy-backed ShaperCalibrate
        on 1600 Hz X (54.8 Hz) and Y (43.5 Hz) damped resonance sweeps."""
        if HOST_K2PA is None:
            self.skipTest("No runnable host k2pa binary found")
        if np is None:
            self.skipTest("numpy required for oracle comparison")

        sc_mod = self.shaper_calibrate

        for axis_label, samples, expected_peak in (
            ("x", self.sweep_x, 54.8),
            ("y", self.sweep_y, 43.5),
        ):
            client = _FakeAccelClient(samples)
            with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}):
                sc_rs = sc_mod.ShaperCalibrate(None)
                self.assertEqual(sc_rs.k2pa, os.path.normpath(HOST_K2PA))
                t0 = time.perf_counter()
                cd_rs = sc_rs.process_accelerometer_data(f"resonances_{axis_label}", client)
                t_psd_rs = time.perf_counter() - t0

            with mock.patch.dict(os.environ, {"K2PA_BIN": ""}):
                sc_np = sc_mod.ShaperCalibrate(None)
                self.assertIsNone(sc_np.k2pa)
                cd_np = sc_np.process_accelerometer_data(f"resonances_{axis_label}", client)

            # Raw PSD & MEASURE_AXES_NOISE .mean() parity
            self.assertEqual(len(cd_rs.freq_bins), len(cd_np.freq_bins))
            for f_rs, f_np in zip(cd_rs.freq_bins, cd_np.freq_bins):
                self.assertAlmostEqual(f_rs, float(f_np), delta=1e-9)

            for attr in ("psd_x", "psd_y", "psd_z", "psd_sum"):
                arr_rs = getattr(cd_rs, attr)
                arr_np = getattr(cd_np, attr)
                self.assertAlmostEqual(arr_rs.mean(), float(arr_np.mean()), delta=1e-6)
                scale = max(1.0, float(arr_np.max()))
                max_rel_err = max(
                    abs(r - float(p)) / scale for r, p in zip(arr_rs, arr_np)
                )
                self.assertLess(max_rel_err, 1e-10, f"{axis_label} raw {attr}")
                # Absolute bin parity on normalized/scaled bins
                for r, p in zip(arr_rs, arr_np):
                    self.assertAlmostEqual(r, float(p), delta=max(1e-6, abs(float(p)) * 1e-9))

            # Frequency normalization parity
            cd_rs.normalize_to_frequencies()
            cd_np.normalize_to_frequencies()
            for attr in ("psd_x", "psd_y", "psd_z", "psd_sum"):
                arr_rs = getattr(cd_rs, attr)
                arr_np = getattr(cd_np, attr)
                for r, p in zip(arr_rs, arr_np):
                    self.assertAlmostEqual(r, float(p), delta=max(1e-6, abs(float(p)) * 1e-9))

            # Peak frequency of normalized PSD matches numpy identically and lands near mode
            peak_bin_rs = max(range(len(cd_rs.psd_sum)), key=lambda idx: cd_rs.psd_sum[idx])
            peak_bin_np = int(np.argmax(cd_np.psd_sum))
            self.assertEqual(peak_bin_rs, peak_bin_np)
            self.assertLess(abs(cd_rs.freq_bins[peak_bin_rs] - expected_peak), 3.0)

            # find_best_shaper parity across all 5 AUTOTUNE_SHAPERS
            logs_rs, logs_np = [], []
            with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}):
                t1 = time.perf_counter()
                best_rs, all_rs = sc_rs.find_best_shaper(
                    cd_rs, scv=5.0, max_freq=200.0, logger=logs_rs.append
                )
                t_fit_rs = time.perf_counter() - t1

            with mock.patch.dict(os.environ, {"K2PA_BIN": ""}):
                best_np, all_np = sc_np.find_best_shaper(
                    cd_np, scv=5.0, max_freq=200.0, logger=logs_np.append
                )

            self.assertEqual(len(all_rs), len(all_np))
            self.assertEqual(best_rs.name, best_np.name)
            self.assertLessEqual(abs(best_rs.freq - float(best_np.freq)), 0.2)
            self.assertAlmostEqual(best_rs.vibrs, float(best_np.vibrs), delta=1e-6)
            self.assertAlmostEqual(best_rs.smoothing, float(best_np.smoothing), delta=1e-6)
            self.assertAlmostEqual(best_rs.score, float(best_np.score), delta=1e-6)
            self.assertAlmostEqual(best_rs.max_accel, float(best_np.max_accel), delta=1e-5)
            self.assertEqual(logs_rs, logs_np)

            for s_rs, s_np in zip(all_rs, all_np):
                self.assertEqual(s_rs.name, s_np.name)
                self.assertLessEqual(abs(s_rs.freq - float(s_np.freq)), 0.2)
                self.assertAlmostEqual(s_rs.vibrs, float(s_np.vibrs), delta=1e-6)
                self.assertAlmostEqual(s_rs.smoothing, float(s_np.smoothing), delta=1e-6)
                self.assertAlmostEqual(s_rs.max_accel, float(s_np.max_accel), delta=1e-5)
                self.assertEqual(len(s_rs.vals), len(s_np.vals))
                for v_rs, v_np in zip(s_rs.vals, s_np.vals):
                    self.assertAlmostEqual(v_rs, float(v_np), delta=1e-6)

            # Direct single-shaper fit_shaper parity with max_smoothing
            fit_rs = sc_rs.fit_shaper("mzv", cd_rs, (25.0, 120.0, 0.5), None, 5.0, 0.15, None, None, 200.0)
            fit_np = sc_np.fit_shaper("mzv", cd_np, (25.0, 120.0, 0.5), None, 5.0, 0.15, None, None, 200.0)
            self.assertEqual(len(fit_rs), len(fit_np))
            self.assertAlmostEqual(fit_rs[0].freq, float(fit_np[0].freq), delta=1e-9)
            self.assertAlmostEqual(fit_rs[0].score, float(fit_np[0].score), delta=1e-7)

            # CSV export parity (single dataset + shapers)
            with tempfile.TemporaryDirectory() as td:
                csv_rs = os.path.join(td, f"cal_{axis_label}_rs.csv")
                csv_np = os.path.join(td, f"cal_{axis_label}_np.csv")
                sc_rs.save_calibration_data(csv_rs, cd_rs, all_rs, max_freq=200.0)
                sc_np.save_calibration_data(csv_np, cd_np, all_np, max_freq=200.0)
                self.assertEqual(
                    pathlib.Path(csv_rs).read_text(encoding="utf-8"),
                    pathlib.Path(csv_np).read_text(encoding="utf-8"),
                )

            # Sanity check total k2pa runtime stays fast
            self.assertLess(t_psd_rs + t_fit_rs, 5.0)

    def test_03_end_to_end_without_numpy_and_without_multiprocessing(self):
        """Mock importlib.import_module('numpy') to raise ImportError and
        forbid multiprocessing.Process, proving full SHAPER_CALIBRATE &
        TEST_RESONANCES flows work with zero numpy and zero fork()."""
        if HOST_K2PA is None:
            self.skipTest("No runnable host k2pa binary found")

        sc_mod = self.shaper_calibrate
        real_import_module = sc_mod.importlib.import_module

        def block_numpy(name, package=None):
            if name == "numpy" or name.startswith("numpy."):
                raise ImportError("No module named 'numpy' (omitted on K2OS)")
            return real_import_module(name, package)

        def forbid_mp_process(*args, **kwargs):
            raise AssertionError("multiprocessing.Process fork() must not be called when k2pa is active")

        printer = _FakePrinter()
        with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}), \
                mock.patch.object(sc_mod.importlib, "import_module", side_effect=block_numpy), \
                mock.patch.object(sc_mod.multiprocessing, "Process", side_effect=forbid_mp_process):
            helper = sc_mod.ShaperCalibrate(printer)
            self.assertIsNone(helper.numpy)
            self.assertEqual(printer.toolhead.wait_moves_calls, 1)

            # Process two datasets (multi-point calibration) with non-blocking reactor
            cd_1 = helper.process_accelerometer_data("pt1", _FakeAccelClient(self.sweep_x))
            cd_2 = helper.process_accelerometer_data("pt2", _FakeAccelClient(self.sweep_y))
            self.assertIsNone(cd_1.numpy)
            self.assertIsNone(cd_2.numpy)
            self.assertGreaterEqual(printer.reactor.pauses, 1)

            # Single-dataset noise & CSV export (TEST_RESONANCES / MEASURE_AXES_NOISE)
            self.assertGreater(cd_1.psd_x.mean(), 0.0)
            with tempfile.TemporaryDirectory() as td:
                single_csv = os.path.join(td, "resonances_x.csv")
                helper.save_calibration_data(single_csv, cd_1, max_freq=200.0)
                with open(single_csv, "r", encoding="utf-8") as f:
                    rows = list(csv.reader(f))
                self.assertEqual(rows[0], ["freq", "psd_x", "psd_y", "psd_z", "psd_xyz"])
                self.assertGreater(len(rows), 100)

                # Multi-dataset normalization, shaper fit, and CSV export (SHAPER_CALIBRATE)
                cd_1.add_data(cd_2)
                cd_1.normalize_to_frequencies()

                logs = []
                best, all_shapers = helper.find_best_shaper(
                    cd_1, max_smoothing=0.2, scv=5.0, max_freq=200.0, logger=logs.append
                )
                self.assertIsNotNone(best)
                self.assertEqual(len(all_shapers), 5)
                self.assertEqual(len(logs), 10)

                multi_csv = os.path.join(td, "calibration_data_multi.csv")
                helper.save_calibration_data(multi_csv, cd_1, all_shapers, max_freq=200.0)
                with open(multi_csv, "r", encoding="utf-8") as f:
                    mrows = list(csv.reader(f))
                self.assertEqual(mrows[0][:4], ["freq", "pt1", "pt2", "shapers:"])
                self.assertGreater(len(mrows), 100)

                # Pure-Python _estimate_remaining_vibrations fallback also works without numpy
                sh = self.shaper_defs.init_shaper("mzv", 54.8, 0.1)
                vib, vals = helper._estimate_remaining_vibrations(
                    sh, 0.1, cd_2.freq_bins[:120], cd_2.psd_sum[:120]
                )
                self.assertGreaterEqual(vib, 0.0)
                self.assertEqual(len(vals), 120)

        # Also verify that WITHOUT k2pa AND WITHOUT numpy, ShaperCalibrate raises command_error
        with mock.patch.dict(os.environ, {"K2PA_BIN": ""}), \
                mock.patch.object(sc_mod.importlib, "import_module", side_effect=block_numpy):
            with self.assertRaises(RuntimeError) as ctx:
                sc_mod.ShaperCalibrate(printer)
            self.assertIn("Failed to import `numpy`", str(ctx.exception))

    def test_04_lis2dw_packed_blocks_unpack_and_shaper_psd_parity(self):
        """Verify k2pa lis2dw-unpack and k2pa shaper-psd with raw packed
        LIS2DW blocks match k2-extras/lis2dw_k2.py decoding across 16-bit
        sequence wraparound."""
        if HOST_K2PA is None:
            self.skipTest("No runnable host k2pa binary found")

        scale = 9.80665 * 1.952 / 4.0
        axes_map = [(1, -scale), (0, scale), (2, -scale)]
        inv_freq = 1.0 / 1600.0
        time_base = 25.0
        start_seq = 0xFF80
        n_blocks = 260  # 260 * 8 = 2080 samples (> 1024 nfft), crosses 0xFFFF -> 0x0000
        chip_base = float(start_seq * 8) - 3.5

        blocks = []
        expected_samples = []
        last_sequence = start_seq + n_blocks
        last_seq_val = 0
        last_i_val = 0

        for b_idx in range(n_blocks):
            full_seq = start_seq + b_idx
            wire_seq = full_seq & 0xFFFF
            raw = bytearray()
            msg_cdiff = full_seq * 8 - chip_base
            for i in range(8):
                sample_idx = b_idx * 8 + i
                t_sim = sample_idx * inv_freq
                rx = int(round(1200.0 * math.sin(2.0 * math.pi * 54.8 * t_sim)))
                ry = int(round(850.0 * math.cos(2.0 * math.pi * 43.5 * t_sim)))
                rz = int(round(200.0 * math.sin(2.0 * math.pi * 75.0 * t_sim)))
                raw.extend(struct.pack("<hhh", rx, ry, rz))

                raw_xyz = (rx, ry, rz)
                x = round(raw_xyz[axes_map[0][0]] * axes_map[0][1], 6)
                y = round(raw_xyz[axes_map[1][0]] * axes_map[1][1], 6)
                z = round(raw_xyz[axes_map[2][0]] * axes_map[2][1], 6)
                ptime = round(time_base + (msg_cdiff + i) * inv_freq, 6)
                expected_samples.append([ptime, x, y, z])
                last_seq_val = full_seq
                last_i_val = i
            blocks.append({"sequence": wire_seq, "data_hex": raw.hex()})

        lis2dw_payload = {
            "axes_map": axes_map,
            "time_base": time_base,
            "chip_base": chip_base,
            "inv_freq": inv_freq,
            "last_sequence": last_sequence,
            "blocks": blocks,
        }

        unpack_proc = _run_k2pa_cli("lis2dw-unpack", lis2dw_payload)
        self.assertEqual(unpack_proc.returncode, 0, unpack_proc.stderr.decode())
        unpacked = json.loads(unpack_proc.stdout.decode())
        self.assertEqual(unpacked["last_chip_clock"], last_seq_val * 8 + last_i_val)
        self.assertEqual(len(unpacked["samples"]), len(expected_samples))
        for got, want in zip(unpacked["samples"], expected_samples):
            for gv, wv in zip(got, want):
                self.assertAlmostEqual(gv, wv, delta=1e-6)

        # Compare shaper-psd via packed lis2dw blocks vs unpacked samples
        with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}):
            sc = self.shaper_calibrate.ShaperCalibrate(None)
            cd_from_lis2dw = sc.process_accelerometer_data("lis", {"lis2dw": lis2dw_payload})
            cd_from_samples = sc.process_accelerometer_data("lis", _FakeAccelClient(expected_samples))

        self.assertEqual(len(cd_from_lis2dw.freq_bins), len(cd_from_samples.freq_bins))
        for a, b in zip(cd_from_lis2dw.psd_sum, cd_from_samples.psd_sum):
            self.assertAlmostEqual(a, b, delta=1e-9)

    def test_05_shaper_calibrate_cli_and_short_sample_edge_cases(self):
        """Verify `k2pa shaper-calibrate` one-shot CLI and `N <= M` rejection."""
        if HOST_K2PA is None:
            self.skipTest("No runnable host k2pa binary found")

        proc = _run_k2pa_cli(
            "shaper-calibrate",
            {"name": "x", "samples": self.sweep_x, "scv": 5.0, "max_freq": 200.0},
        )
        self.assertEqual(proc.returncode, 0, proc.stderr.decode())
        out = json.loads(proc.stdout.decode())
        self.assertIn("best", out)
        self.assertEqual(len(out["shapers"]), 5)
        self.assertEqual(len(out["logs"]), 10)

        # Too-short sample stream (100 samples @ 1600 Hz <= 1024 nfft) -> None / command_error
        short_samples = [(i / 1600.0, 1.0, 0.0, 0.0) for i in range(100)]
        with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}):
            sc = self.shaper_calibrate.ShaperCalibrate(_FakePrinter())
            self.assertIsNone(sc.calc_freq_response("short", _FakeAccelClient(short_samples)))
            with self.assertRaises(RuntimeError):
                sc.process_accelerometer_data("short", _FakeAccelClient(short_samples))
            with self.assertRaises(RuntimeError):
                sc.process_accelerometer_data("empty", _FakeAccelClient([]))

    def test_06_cpu0_preexec_pinning_when_multicore(self):
        """Verify subprocess.Popen receives preexec_fn=_pin_k2pa_cpu0 when cpu_count > 1."""
        if HOST_K2PA is None:
            self.skipTest("No runnable host k2pa binary found")

        sc_mod = self.shaper_calibrate
        recorded_preexec = []
        real_popen = sc_mod.subprocess.Popen

        def spy_popen(*args, **kwargs):
            recorded_preexec.append(kwargs.get("preexec_fn"))
            return real_popen(*args, **kwargs)

        with mock.patch.dict(os.environ, {"K2PA_BIN": HOST_K2PA}), \
                mock.patch.object(sc_mod.os, "cpu_count", return_value=2), \
                mock.patch.object(sc_mod.subprocess, "Popen", side_effect=spy_popen):
            sc = sc_mod.ShaperCalibrate(None)
            sc.process_accelerometer_data("x", _FakeAccelClient(self.sweep_x[:2500]))

        self.assertEqual(recorded_preexec, [sc_mod._pin_k2pa_cpu0])


if __name__ == "__main__":
    unittest.main()
