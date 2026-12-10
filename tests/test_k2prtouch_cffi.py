"""Exhaustive parity and performance test suite for the `k2prtouch` CFFI
accelerator (`prtouch_open._native`) across:
  - `prtouch_open.zip.unzip_data`
  - `prtouch_open.filter.Filter.{cal_offset_by_vals, cal_filter_by_vals}`
  - `prtouch_open.pres.PressureSampler.check_trigger` (all 9 rules)
  - `lis2dw_k2.LIS2DW_K2._extract_samples`

Works both directly in a repository/worktree checkout (`k2-extras/`) and inside
an assembled Klipper tree (`klippy/extras/`).
"""

import importlib.util
import math
import os
import pathlib
import random
import struct
import sys
import time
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

if KLIPPY_DIR.is_dir() and str(KLIPPY_DIR) not in sys.path:
    sys.path.insert(0, str(KLIPPY_DIR))


class _ClockSyncRegressionStub:
    """Exact mirror of Klipper's `bulk_sensor.ClockSyncRegression` for
    un-assembled git worktrees where `upstream/klipper` is not checked out."""

    def __init__(self, mcu, chip_clock_smooth, decay=1.0 / 20.0):
        self.mcu = mcu
        self.chip_clock_smooth = chip_clock_smooth
        self.decay = decay
        self.last_chip_clock = self.last_exp_mcu_clock = 0.0
        self.mcu_clock_avg = self.mcu_clock_variance = 0.0
        self.chip_clock_avg = self.chip_clock_covariance = 0.0

    def reset(self, mcu_clock, chip_clock):
        self.mcu_clock_avg = self.last_mcu_clock = mcu_clock
        self.chip_clock_avg = chip_clock
        self.mcu_clock_variance = self.chip_clock_covariance = 0.0
        self.last_chip_clock = self.last_exp_mcu_clock = 0.0

    def update(self, mcu_clock, chip_clock):
        decay = self.decay
        diff_mcu_clock = mcu_clock - self.mcu_clock_avg
        self.mcu_clock_avg += decay * diff_mcu_clock
        self.mcu_clock_variance = (1.0 - decay) * (
            self.mcu_clock_variance + (diff_mcu_clock ** 2) * decay
        )
        diff_chip_clock = chip_clock - self.chip_clock_avg
        self.chip_clock_avg += decay * diff_chip_clock
        self.chip_clock_covariance = (1.0 - decay) * (
            self.chip_clock_covariance + diff_mcu_clock * diff_chip_clock * decay
        )

    def set_last_chip_clock(self, chip_clock):
        base_mcu, base_chip, inv_cfreq = self.get_clock_translation()
        self.last_chip_clock = chip_clock
        self.last_exp_mcu_clock = base_mcu + (chip_clock - base_chip) * inv_cfreq

    def get_clock_translation(self):
        inv_chip_freq = self.mcu_clock_variance / self.chip_clock_covariance
        if not self.last_chip_clock:
            return self.mcu_clock_avg, self.chip_clock_avg, inv_chip_freq
        s_chip_clock = self.last_chip_clock + self.chip_clock_smooth
        scdiff = s_chip_clock - self.chip_clock_avg
        s_mcu_clock = self.mcu_clock_avg + scdiff * inv_chip_freq
        mdiff = s_mcu_clock - self.last_exp_mcu_clock
        s_inv_chip_freq = mdiff / self.chip_clock_smooth
        return self.last_exp_mcu_clock, self.last_chip_clock, s_inv_chip_freq

    def get_time_translation(self):
        base_mcu, base_chip, inv_cfreq = self.get_clock_translation()
        clock_to_print_time = self.mcu.clock_to_print_time
        base_time = clock_to_print_time(base_mcu)
        inv_freq = clock_to_print_time(base_mcu + inv_cfreq) - base_time
        return base_time, base_chip, inv_freq


def _bootstrap_modules():
    if "extras" not in sys.modules:
        pkg = types.ModuleType("extras")
        paths = [str(EXTRAS)]
        upstream_extras = KLIPPY_DIR / "extras"
        if upstream_extras.is_dir() and str(upstream_extras) not in paths:
            paths.append(str(upstream_extras))
        pkg.__path__ = paths
        sys.modules["extras"] = pkg

    # Load `extras.prtouch_open` package and submodules
    prtouch_dir = EXTRAS / "prtouch_open"
    if "extras.prtouch_open" not in sys.modules:
        spec = importlib.util.spec_from_file_location(
            "extras.prtouch_open",
            prtouch_dir / "__init__.py",
            submodule_search_locations=[str(prtouch_dir)],
        )
        mod = importlib.util.module_from_spec(spec)
        sys.modules["extras.prtouch_open"] = mod
        setattr(sys.modules["extras"], "prtouch_open", mod)
        spec.loader.exec_module(mod)

    loaded = {}
    for sub in ("_native", "zip", "filter", "mcu_protocol", "pres"):
        fq = f"extras.prtouch_open.{sub}"
        if fq not in sys.modules:
            spec = importlib.util.spec_from_file_location(
                fq, prtouch_dir / f"{sub}.py"
            )
            mod = importlib.util.module_from_spec(spec)
            sys.modules[fq] = mod
            setattr(sys.modules["extras.prtouch_open"], sub, mod)
            spec.loader.exec_module(mod)
        loaded[sub] = sys.modules[fq]

    # Provide minimal stubs for `extras.{bus,adxl345,bulk_sensor}` ONLY when
    # running in a bare worktree without upstream Klipper checked out.
    for dep in ("bus", "adxl345", "bulk_sensor"):
        fq = f"extras.{dep}"
        if fq in sys.modules:
            continue
        dep_file = EXTRAS / f"{dep}.py"
        up_file = KLIPPY_DIR / "extras" / f"{dep}.py"
        target = dep_file if dep_file.is_file() else (up_file if up_file.is_file() else None)
        if target is not None:
            spec = importlib.util.spec_from_file_location(fq, target)
            mod = importlib.util.module_from_spec(spec)
            sys.modules[fq] = mod
            setattr(sys.modules["extras"], dep, mod)
            spec.loader.exec_module(mod)
        else:
            stub = types.ModuleType(fq)
            if dep == "bulk_sensor":
                stub.ClockSyncRegression = _ClockSyncRegressionStub
            sys.modules[fq] = stub
            setattr(sys.modules["extras"], dep, stub)

    if "extras.lis2dw_k2" not in sys.modules:
        spec = importlib.util.spec_from_file_location(
            "extras.lis2dw_k2", EXTRAS / "lis2dw_k2.py"
        )
        mod = importlib.util.module_from_spec(spec)
        sys.modules["extras.lis2dw_k2"] = mod
        setattr(sys.modules["extras"], "lis2dw_k2", mod)
        spec.loader.exec_module(mod)
    loaded["lis2dw_k2"] = sys.modules["extras.lis2dw_k2"]
    return loaded


MODS = _bootstrap_modules()
_native = MODS["_native"]
zip_mod = MODS["zip"]
filter_mod = MODS["filter"]
pres_mod = MODS["pres"]
lis2dw_mod = MODS["lis2dw_k2"]


def _expected_host_so_exists():
    if os.environ.get("K2PRTOUCH_LIB"):
        return True
    for p in (
        ROOT / "target" / "release" / "libk2prtouch.so",
        ROOT / "target" / "debug" / "libk2prtouch.so",
        pathlib.Path("/opt/k2-openklipper/k2prtouch/libk2prtouch.so"),
    ):
        if p.is_file():
            return True
    return False


def encode_prtouch_zip(values, force_widths=None):
    """Reference MCU-side `prtouch_write_zip()` encoder for testing `unzip_data`.

    Encodes `values` (0..255 integers) into the exact reversed-selector +
    signed-little-endian-delta wire format.
    """
    n = len(values)
    assert 0 <= n <= 255
    if n == 0:
        return b"\x00"

    selector_count = (n + 3) // 4
    selectors = [0] * selector_count
    payload = bytearray()

    prev = 0
    for idx, val in enumerate(values):
        delta = val - prev
        prev = val

        if force_widths is not None:
            width = force_widths[idx]
        elif -128 <= delta <= 127:
            width = 1
        elif -32768 <= delta <= 32767:
            width = 2
        elif -8388608 <= delta <= 8388607:
            width = 3
        else:
            if not (-2147483648 <= delta <= 2147483647):
                raise ValueError(f"delta {delta} out of i32 range")
            width = 4

        group = idx // 4
        selector_idx = selector_count - 1 - group  # reversed selector order
        shift = (idx % 4) * 2
        selectors[selector_idx] |= ((width - 1) & 0x03) << shift
        payload.extend(int(delta).to_bytes(width, "little", signed=True))

    return bytes([n]) + bytes(selectors) + bytes(payload)


def make_sampler(pi_count=32, lft_k1_oft=0.8, hft_hz=5.0, lft_k1=0.8):
    cfg = types.SimpleNamespace(
        pi_count=pi_count,
        hft_hz=hft_hz,
        lft_k1=lft_k1,
        lft_k1_oft=lft_k1_oft,
        lft_k1_cal=0.8,
        min_hold=4000,
        max_hold=50000,
        add_hold=0,
        base_count=40,
    )
    return pres_mod.PressureSampler(mcu_obj=None, cfg=cfg)


class _FakeMcu:
    def __init__(self, freq=72_000_000.0):
        self.freq = freq

    def clock_to_print_time(self, clock):
        return clock / self.freq


def make_lis2dw_harness(axes_map=None, last_sequence=0, chip_smooth=640):
    scale = lis2dw_mod.SCALE
    if axes_map is None:
        axes_map = ((0, scale), (1, scale), (2, scale))
    mcu = _FakeMcu()

    def build_one():
        inst = lis2dw_mod.LIS2DW_K2.__new__(lis2dw_mod.LIS2DW_K2)
        inst.axes_map = axes_map
        inst.last_sequence = last_sequence
        cs = _ClockSyncRegressionStub(mcu, chip_smooth)
        cs.reset(72_000_000.0, 0.0)
        cs.update(72_000_000.0 + 4_500_000.0, 100.0)
        cs.update(72_000_000.0 + 9_000_000.0, 200.0)
        inst.clock_sync = cs
        return inst

    return build_one(), build_one()


class NativeLoaderAndEnvToggleTest(unittest.TestCase):
    def test_loader_finds_built_shared_library(self):
        if _expected_host_so_exists():
            self.assertTrue(
                _native.is_available(),
                "libk2prtouch.so exists on disk or K2PRTOUCH_LIB is set, "
                "but _native.is_available() returned False",
            )
            self.assertIsNotNone(_native.loaded_path())

    def test_env_disable_toggles_cleanly(self):
        blob = encode_prtouch_zip([-820000, -820015, -819990, -820100, -815000])
        with mock.patch.dict(os.environ, {"OKL_DISABLE_PRTOUCH_NATIVE": "1"}):
            self.assertFalse(_native.is_available())
            py_cnt, py_vals = zip_mod.unzip_data(blob, signed=True)
        self.assertEqual((py_cnt, py_vals), (5, [-820000, -820015, -819990, -820100, -815000]))
        if _expected_host_so_exists():
            self.assertTrue(_native.is_available())
            nat_cnt, nat_vals = zip_mod.unzip_data(blob, signed=True)
            self.assertEqual((nat_cnt, nat_vals), (py_cnt, py_vals))


class NativeTestCase(unittest.TestCase):
    def setUp(self):
        if not _native.is_available():
            if _expected_host_so_exists():
                self.fail("Expected libk2prtouch.so to be loaded, but _native.is_available() is False")
            self.skipTest("libk2prtouch.so not built in this environment")


class ZipParityTest(NativeTestCase):
    def test_empty_and_buffer_types(self):
        for empty in (b"", bytearray(), memoryview(b""), b"\x00", b"\x00extra"):
            self.assertEqual(zip_mod.unzip_data(empty, signed=True), (0, []))
            self.assertEqual(zip_mod.unzip_data(empty, signed=False), (0, []))

        vals = [-812345, -812300, -800000, -750000, -812345, 0, 12345678]
        raw = encode_prtouch_zip(vals)
        for buf in (raw, bytearray(raw), memoryview(raw), raw + b"\xde\xad\xbe\xef"):
            self.assertEqual(zip_mod.unzip_data(buf, signed=True), (len(vals), vals))
            self.assertEqual(
                zip_mod.unzip_data(buf, signed=False),
                zip_mod._py_unzip_data(buf, signed=False),
            )

    def test_width_boundaries_and_unclamped_64bit_signed_vs_uint32_unsigned(self):
        # Exercise every 1B / 2B / 3B / 4B signed boundary and cross +/- 2^31 edges!
        deltas = [
            -128, 127, -129, 128,
            -32768, 32767, -32769, 32768,
            -8388608, 8388607, -8388609, 8388608,
            2147483647, 2147483647, 2147483647,  # pushes accumulator > +6.4e9 (> i32::MAX!)
            -2147483648, -2147483648, -2147483648, -2147483648, -2147483648,  # < -4.2e9 (< i32::MIN!)
        ]
        acc = 0
        expected_signed = []
        for d in deltas:
            acc += d
            expected_signed.append(acc)

        blob = encode_prtouch_zip(expected_signed)
        self.assertEqual(zip_mod.unzip_data(blob, signed=True), (len(deltas), expected_signed))
        self.assertEqual(
            zip_mod.unzip_data(blob, signed=True),
            zip_mod._py_unzip_data(blob, signed=True),
        )
        self.assertEqual(
            zip_mod.unzip_data(blob, signed=False),
            zip_mod._py_unzip_data(blob, signed=False),
        )

    def test_1100_randomized_and_realistic_hx711_streams(self):
        rng = random.Random(20261210)

        # 600 realistic HX711 strain-gauge & MCU tick streams (counts 1..255)
        for trial in range(600):
            count = 1 + (trial % 255)
            base = rng.randint(-1_200_000, 1_200_000)
            vals = []
            cur = base
            for j in range(count):
                r = rng.random()
                if r < 0.70:
                    cur += rng.randint(-120, 120)  # 1-byte ADC thermal/EMI jitter
                elif r < 0.90:
                    cur += rng.randint(-15000, 15000)  # 2-byte contact ramp
                elif r < 0.98:
                    cur += rng.randint(-500_000, 500_000)  # 3-byte startup jump
                else:
                    cur += rng.randint(-1_500_000_000, 1_500_000_000)  # 4-byte excursion
                vals.append(cur)

            blob = encode_prtouch_zip(vals)
            self.assertEqual(
                zip_mod.unzip_data(blob, signed=True),
                zip_mod._py_unzip_data(blob, signed=True),
            )
            self.assertEqual(
                zip_mod.unzip_data(blob, signed=False),
                zip_mod._py_unzip_data(blob, signed=False),
            )

        # 500 arbitrary raw selector + random payload byte streams (including over-wide encodings)
        for _ in range(500):
            count = rng.randint(1, 255)
            sel_cnt = (count + 3) // 4
            selectors = bytes(rng.getrandbits(8) for _ in range(sel_cnt))
            # Max possible payload is 4 * count bytes
            payload = bytes(rng.getrandbits(8) for _ in range(4 * count))
            blob = bytes([count]) + selectors + payload
            self.assertEqual(
                zip_mod.unzip_data(blob, signed=True),
                zip_mod._py_unzip_data(blob, signed=True),
            )
            self.assertEqual(
                zip_mod.unzip_data(blob, signed=False),
                zip_mod._py_unzip_data(blob, signed=False),
            )

    def test_truncated_header_and_payload_errors_match_verbatim(self):
        # Truncated headers: direct C-ABI returns -1, zip.unzip_data raises exact ValueError
        for count in (1, 4, 5, 17, 64, 255):
            sel_cnt = (count + 3) // 4
            for cut in range(1, 1 + sel_cnt):
                bad_hdr = bytes([count]) + (b"\x00" * (cut - 1))
                rc, vals = _native.unzip_data(bad_hdr, signed=True)
                self.assertEqual(rc, -1)
                self.assertIsNone(vals)

                with self.assertRaises(ValueError) as nat_ctx:
                    zip_mod.unzip_data(bad_hdr, signed=True)
                with self.assertRaises(ValueError) as py_ctx:
                    zip_mod._py_unzip_data(bad_hdr, signed=True)
                self.assertEqual(str(nat_ctx.exception), str(py_ctx.exception))

        # Truncated payloads at first, middle, and final samples across widths 1..4
        full = encode_prtouch_zip(
            [1000, -50000, 900000, -1500000000, 1005, 60000, -700000, 123456789]
        )
        sel_cnt = (8 + 3) // 4
        for trunc_len in range(1 + sel_cnt, len(full)):
            bad_pay = full[:trunc_len]
            rc, vals = _native.unzip_data(bad_pay, signed=True)
            self.assertEqual(rc, -2)
            self.assertIsNone(vals)

            with self.assertRaises(ValueError) as nat_ctx:
                zip_mod.unzip_data(bad_pay, signed=True)
            with self.assertRaises(ValueError) as py_ctx:
                zip_mod._py_unzip_data(bad_pay, signed=True)
            self.assertEqual(str(nat_ctx.exception), str(py_ctx.exception))


class FilterParityTest(NativeTestCase):
    def _assert_filter_close(self, got, expected, tol=1e-12):
        got_out, got_tmp = got
        exp_out, exp_tmp = expected
        self.assertEqual(len(got_out), len(exp_out))
        self.assertEqual(len(got_tmp), 4)
        self.assertEqual(len(exp_tmp), 4)
        for a, b in zip(got_out, exp_out):
            self.assertAlmostEqual(a, b, delta=tol)
        for ch in range(4):
            self.assertEqual(len(got_tmp[ch]), len(exp_tmp[ch]))
            for a, b in zip(got_tmp[ch], exp_tmp[ch]):
                self.assertAlmostEqual(a, b, delta=tol)

    def test_edge_shapes_ties_and_empty_channel_zero(self):
        flt = filter_mod.Filter()

        # 0 channels
        self._assert_filter_close(
            flt.cal_offset_by_vals(0, [[], [], [], []], 0.8, 32),
            flt._py_cal_offset_by_vals(0, [[], [], [], []], 0.8, 32),
        )
        # Channel 0 empty while Channel 1 non-empty (exact filter.py:210 parity!)
        valss_empty0 = [[], [-10.0, 20.0, -5.0, 40.0], [], []]
        self._assert_filter_close(
            flt.cal_offset_by_vals(2, valss_empty0, 0.8, 2),
            flt._py_cal_offset_by_vals(2, valss_empty0, 0.8, 2),
        )
        self._assert_filter_close(
            flt.cal_filter_by_vals(2, valss_empty0, 5.0, 0.8, 2),
            flt._py_cal_filter_by_vals(2, valss_empty0, 5.0, 0.8, 2),
        )

        # Short series (len 1, 2, 3), exact TripletMin ties, and >256 heap fallback
        tie_series = [
            [-500.0, 500.0, -500.0, 300.0, -300.0, 300.0, 0.0, -0.0, 100.0, -100.0]
        ]
        self._assert_filter_close(
            flt.cal_filter_by_vals(1, tie_series, 5.0, 0.8, 32),
            flt._py_cal_filter_by_vals(1, tie_series, 5.0, 0.8, 32),
        )

        for short_len in (1, 2, 3):
            vs = [[-123.0 * (k + 1) for k in range(short_len)]]
            self._assert_filter_close(
                flt.cal_offset_by_vals(1, vs, 0.75, 32),
                flt._py_cal_offset_by_vals(1, vs, 0.75, 32),
            )
            self._assert_filter_close(
                flt.cal_filter_by_vals(1, vs, 5.0, 0.75, 32),
                flt._py_cal_filter_by_vals(1, vs, 5.0, 0.75, 32),
            )

        # hft_hz = 0.0 raises ZeroDivisionError identically via fallback
        with self.assertRaises(ZeroDivisionError):
            flt.cal_filter_by_vals(1, [[1.0, 2.0, 3.0, 4.0]], 0.0, 0.8, 32)

    def test_350_randomized_multichannel_waveforms(self):
        rng = random.Random(998877)
        flt = filter_mod.Filter()

        for trial in range(350):
            s_count = 1 + (trial % 4)
            # Include >256 lengths periodically to exercise dynamic buffer path
            max_w = 400 if (trial % 25 == 0) else 96
            valss = []
            for _ in range(s_count):
                ch_len = rng.randint(0, max_w)
                base = rng.uniform(-900_000.0, 900_000.0)
                drift = rng.uniform(-50.0, 50.0)
                series = []
                for idx in range(ch_len):
                    v = base + drift * idx + rng.gauss(0.0, 80.0)
                    if rng.random() < 0.05:
                        v += rng.choice((-1.0, 1.0)) * rng.uniform(20_000.0, 100_000.0)
                    series.append(v)
                valss.append(series)
            while len(valss) < 4:
                valss.append([])

            hft_hz = rng.choice((1.0, 5.0, 8.5, 20.0))
            lft_k1 = rng.choice((0.2, 0.5, 0.8, 1.0))
            cut_len = rng.choice((0, 1, 16, 32, 64, 300))

            self._assert_filter_close(
                flt.cal_offset_by_vals(s_count, valss, lft_k1, cut_len),
                flt._py_cal_offset_by_vals(s_count, valss, lft_k1, cut_len),
            )
            self._assert_filter_close(
                flt.cal_filter_by_vals(s_count, valss, hft_hz, lft_k1, cut_len),
                flt._py_cal_filter_by_vals(s_count, valss, hft_hz, lft_k1, cut_len),
            )


class CheckTriggerNineRulesParityTest(NativeTestCase):
    """Explicit trigger AND near-miss tests for all 9 rules in `pres.py:213-335`."""

    def _check_both(self, sampler, fit_vals, min_hold=4000, max_hold=50000):
        nat = sampler.check_trigger(0, fit_vals, fit_vals, min_hold, max_hold)
        py = sampler._py_check_trigger(0, fit_vals, fit_vals, min_hold, max_hold)
        self.assertEqual(nat, py)
        return nat

    @staticmethod
    def _clean_contact_window(pi_count=32, base=100.0, tail=(2000.0, 3500.0, 6000.0)):
        w = [base] * (pi_count - 3) + list(tail)
        return w

    def test_rule1_and_empty_inputs(self):
        s = make_sampler(pi_count=32)
        self.assertEqual(self._check_both(s, []), (False, None))
        self.assertEqual(self._check_both(s, [0.0, 0.0]), (False, None))

    def test_rule2_out_max_hold_trigger_and_near_misses(self):
        s = make_sampler(pi_count=32)
        # Trigger: len == pi_count // 2 (16), last 3 >= max_hold in magnitude (including negative!)
        w_trig = [100.0] * 13 + [50000.0, -50000.0, 50001.0]
        self.assertEqual(self._check_both(s, w_trig), (True, "out_max_hold"))

        # Near-miss 2a: len == 15 (< pi_count // 2)
        w_short = [100.0] * 12 + [60000.0, 60000.0, 60000.0]
        self.assertEqual(self._check_both(s, w_short), (False, None))

        # Near-miss 2b: one of last 3 is just below max_hold (49999.99)
        w_miss = [100.0] * 13 + [60000.0, 49999.99, 60000.0]
        self.assertEqual(self._check_both(s, w_miss), (False, None))

    def test_rule3_window_length_must_equal_pi_count(self):
        s = make_sampler(pi_count=32)
        # Valid contact shape at 32 samples triggers
        w32 = self._clean_contact_window(32)
        self.assertEqual(self._check_both(s, w32), (True, "fit_all_rules"))

        # Near-miss 3a: 31 samples
        self.assertEqual(self._check_both(s, w32[1:]), (False, None))
        # Near-miss 3b: 33 samples (below max_hold)
        self.assertEqual(self._check_both(s, [100.0] + w32), (False, None))

    def test_rule4_lone_spike_suppression_trigger_and_near_misses(self):
        s = make_sampler(pi_count=32)
        # Trigger: huge lone ADC glitch >= max_hold flanked by < max_hold/2 is clipped!
        w_lone_spike = self._clean_contact_window(32)
        w_lone_spike[10] = 120_000.0
        self.assertEqual(self._check_both(s, w_lone_spike), (True, "fit_all_rules"))

        # Near-miss 4a: two adjacent spikes >= max_hold are NOT clipped -> fails Rule 7
        w_double_spike = self._clean_contact_window(32)
        w_double_spike[10] = 55_000.0
        w_double_spike[11] = 55_000.0
        self.assertEqual(self._check_both(s, w_double_spike), (False, None))

        # Near-miss 4b: flanking neighbour == max_hold * 0.5 (25000.0) exact boundary is NOT < 25000.0!
        w_flank_eq = self._clean_contact_window(32)
        w_flank_eq[9] = 25_000.0
        w_flank_eq[10] = 55_000.0
        self.assertEqual(self._check_both(s, w_flank_eq), (False, None))

        # Negative excursion at index 10 (-80000.0): Rule 4 checks `vals[i] >= max_hold` without fabs
        w_neg_spike = self._clean_contact_window(32)
        w_neg_spike[10] = -80_000.0
        self._check_both(s, w_neg_spike)

    def test_rule5_flat_window_rotation_and_backfill_edge_cases(self):
        s = make_sampler(pi_count=32, lft_k1_oft=0.8)
        # Constant window (max_val - min_val == 0 guard)
        self.assertEqual(self._check_both(s, [5000.0] * 32), (False, None))

        # Rotated minimum landing right on index 29 (`vals[-3]`):
        # Baseline drifts gently downward until index 29, then sharp 3-sample contact rise.
        # Backfill pulls `vals[29]` toward `vals[28]`.
        head = [1200.0 - 10.0 * i for i in range(29)]  # 1200 .. 920 (head_max = 1200)
        # Case A (trigger): vals[29] high enough that after 3 backfill steps toward 920 it still > 1200!
        # lft_coef = 0.4; after 3 steps: 920 + (v29 - 920) * 0.4^3 = 920 + (v29 - 920) * 0.064
        #Wait: rotated min here is at index 28 (920), unless v29 is lower in rotated coords;
        # let's test both trigger and near-miss when out_index == 29!
        head_flat = [1000.0] * 29
        # Make index 29 a dip vs rotated trend, or test varying v29 around head_max
        w_pass = head + [2200.0, 4000.0, 7500.0]
        self.assertEqual(self._check_both(s, w_pass), (True, "fit_all_rules"))

        # Also test >256 pi_count heap-allocation path in Rule 5!
        s_big = make_sampler(pi_count=300, lft_k1_oft=0.8)
        w_big = self._clean_contact_window(300, base=100.0, tail=(2000.0, 4000.0, 8000.0))
        self.assertEqual(self._check_both(s_big, w_big), (True, "fit_all_rules"))

    def test_rule6_final_three_strictly_increasing(self):
        s = make_sampler(pi_count=32)
        # Trigger
        self.assertEqual(
            self._check_both(s, self._clean_contact_window(32, tail=(2000.0, 3500.0, 6000.0))),
            (True, "fit_all_rules"),
        )
        # Near-miss 6a: vals[-3] == vals[-2]
        self.assertEqual(
            self._check_both(s, self._clean_contact_window(32, tail=(3500.0, 3500.0, 6000.0))),
            (False, None),
        )
        # Near-miss 6b: vals[-2] == vals[-1]
        self.assertEqual(
            self._check_both(s, self._clean_contact_window(32, tail=(2000.0, 6000.0, 6000.0))),
            (False, None),
        )
        # Near-miss 6c: vals[-1] < vals[-2]
        self.assertEqual(
            self._check_both(s, self._clean_contact_window(32, tail=(2000.0, 6500.0, 6000.0))),
            (False, None),
        )

    def test_rule7_last_three_exceed_head_max(self):
        s = make_sampler(pi_count=32)
        w_ok = [200.0] * 29 + [1501.0, 3000.0, 6000.0]
        w_ok[14] = 1500.0  # head_max = 1500.0 < 1501.0
        self.assertEqual(self._check_both(s, w_ok), (True, "fit_all_rules"))

        # Near-miss 7a: vals[-3] == head_max (1500.0 == 1500.0 fails strict >)
        w_eq = list(w_ok)
        w_eq[29] = 1500.0
        self.assertEqual(self._check_both(s, w_eq), (False, None))

        # Near-miss 7b: vals[-3] < head_max
        w_lt = list(w_ok)
        w_lt[29] = 1499.0
        self.assertEqual(self._check_both(s, w_lt), (False, None))

    def test_rule8_normalized_rise_threshold_trigger_and_near_misses(self):
        s = make_sampler(pi_count=32)
        # At i = 30 (pi_count - 2), scale = 2 / 32 = 0.0625.
        # Rule 8 requires (1.0 - normed[30]) / 0.0625 >= 0.8 => normed[30] <= 1.0 - 0.05 = 0.95!
        # With min=0, max=10000:
        # Trigger: vals[30] = 9490.0 (normed[30] = 0.949 -> ratio = 0.051 / 0.0625 = 0.816 >= 0.8)
        w_pass = [0.0] * 29 + [5000.0, 9490.0, 10000.0]
        self.assertEqual(self._check_both(s, w_pass), (True, "fit_all_rules"))

        # Near-miss 8a: vals[30] = 9510.0 (normed[30] = 0.951 -> ratio = 0.049 / 0.0625 = 0.784 < 0.8)
        w_fail_tail = [0.0] * 29 + [5000.0, 9510.0, 10000.0]
        self.assertEqual(self._check_both(s, w_fail_tail), (False, None))

        # Near-miss 8b: linear ramp across entire window fails Rule 8 despite rising & high values
        w_linear = [200.0 * (i + 1) for i in range(32)]  # 200 .. 6400
        self.assertEqual(self._check_both(s, w_linear), (False, None))

    def test_rule9_absolute_min_hold_floors_trigger_and_near_misses(self):
        s = make_sampler(pi_count=32)
        min_hold = 4000
        # Exact floor boundary: fit_vals[-3] == 4000/3, fit_vals[-2] == 2000, fit_vals[-1] == 4000
        w_exact = [0.0] * 29 + [4000.0 / 3.0, 2000.0, 4000.0]
        self.assertEqual(self._check_both(s, w_exact, min_hold=min_hold), (True, "fit_all_rules"))

        # Near-miss 9a: fit_vals[-1] just below min_hold
        w_m1 = [0.0] * 29 + [1500.0, 2500.0, 3999.99]
        self.assertEqual(self._check_both(s, w_m1, min_hold=min_hold), (False, None))

        # Near-miss 9b: fit_vals[-2] just below min_hold / 2
        w_m2 = [0.0] * 29 + [1500.0, 1999.99, 6000.0]
        self.assertEqual(self._check_both(s, w_m2, min_hold=min_hold), (False, None))

        # Near-miss 9c: fit_vals[-3] == 1333.32 (< 4000 / 3 = 1333.333..., even though > 4000 // 3!)
        w_m3 = [0.0] * 29 + [1333.32, 2500.0, 6000.0]
        self.assertEqual(self._check_both(s, w_m3, min_hold=min_hold), (False, None))

    def test_600_randomized_trigger_waveforms(self):
        rng = random.Random(20260523)
        for trial in range(600):
            pi_count = rng.choice((16, 32, 48, 64))
            lft_oft = rng.choice((0.4, 0.8, 1.0))
            sampler = make_sampler(pi_count=pi_count, lft_k1_oft=lft_oft)
            min_hold = rng.choice((2500, 4000, 8000))
            max_hold = rng.choice((30000, 50000, 80000))

            mode = trial % 5
            if mode == 0:
                # Pure noise / drift
                n = rng.choice((pi_count // 2, pi_count - 1, pi_count))
                vals = [rng.gauss(300.0, 200.0) + 5.0 * i for i in range(n)]
            elif mode == 1:
                # Realistic exponential contact curve + noise + occasional glitch
                vals = [abs(rng.gauss(150.0, 60.0)) for _ in range(pi_count - 4)]
                vals.extend([
                    rng.uniform(200.0, 2500.0),
                    rng.uniform(1000.0, 4000.0),
                    rng.uniform(1800.0, 7000.0),
                    rng.uniform(3500.0, 14000.0),
                ])
                if rng.random() < 0.35:
                    vals[rng.randint(1, pi_count - 5)] = max_hold * rng.uniform(1.0, 2.5)
            elif mode == 2:
                # Near out_max_hold boundary
                n = rng.randint(pi_count // 2 - 2, pi_count)
                vals = [rng.uniform(0.0, 1000.0) for _ in range(max(n - 3, 0))]
                vals.extend([
                    rng.choice((-1.0, 1.0)) * rng.uniform(max_hold * 0.9, max_hold * 1.2)
                    for _ in range(min(3, n))
                ])
            elif mode == 3:
                # End-to-end filtered HX711 stream -> check_trigger
                raw = [[-820_000.0 + rng.gauss(0.0, 50.0) for _ in range(pi_count * 2)]]
                if rng.random() < 0.5:
                    raw[0][-3] += 2500.0
                    raw[0][-2] += 5500.0
                    raw[0][-1] += 11000.0
                _, tmp_fit = sampler.filter.cal_filter_by_vals(1, raw, 5.0, 0.8, pi_count)
                vals = tmp_fit[0]
            else:
                # Negative / signed un-abs inputs
                vals = [rng.uniform(-60000.0, 60000.0) for _ in range(pi_count)]

            self._check_both(sampler, vals, min_hold=min_hold, max_hold=max_hold)


class Lis2dwExtractParityTest(NativeTestCase):
    @staticmethod
    def _pack_xyz_samples(triples):
        buf = bytearray()
        for rx, ry, rz in triples:
            buf.extend(struct.pack("<hhh", rx, ry, rz))
        return bytes(buf)

    def _assert_lis2dw_parity(self, raw_samples, axes_map=None, last_sequence=0):
        nat_inst, py_inst = make_lis2dw_harness(
            axes_map=axes_map, last_sequence=last_sequence
        )
        got = nat_inst._extract_samples(raw_samples)
        exp = py_inst._py_extract_samples(raw_samples)

        self.assertEqual(len(got), len(exp))
        self.assertAlmostEqual(
            nat_inst.clock_sync.last_chip_clock,
            py_inst.clock_sync.last_chip_clock,
            places=12,
        )
        for (gt, gx, gy, gz), (et, ex, ey, ez) in zip(got, exp):
            self.assertAlmostEqual(gt, et, delta=1e-6)
            # Acceleration values use rint(v * 1e6) / 1e6 -> exact match across all i16!
            self.assertEqual(gx, ex)
            self.assertEqual(gy, ey)
            self.assertEqual(gz, ez)

    def test_empty_partial_and_all_16bit_extremes(self):
        self._assert_lis2dw_parity([])
        self._assert_lis2dw_parity([{"sequence": 10, "data": b""}])

        extremes = [
            (-32768, 32767, 0),
            (-1, 1, -16384),
            (16384, -32767, 32766),
            (0, 0, 0),
            (12345, -23456, 30000),
        ]
        # Partial 5-sample block + trailing 2 extra bytes (32 bytes -> 32 // 6 = 5 samples)
        data = self._pack_xyz_samples(extremes) + b"\xff\x7f"
        scale = lis2dw_mod.SCALE
        axes_perms = [
            ((0, scale), (1, scale), (2, scale)),
            ((1, -scale), (0, scale), (2, -scale)),
            ((2, scale), (1, -scale), (0, -scale)),
        ]
        for amap in axes_perms:
            self._assert_lis2dw_parity(
                [
                    {"sequence": 42, "data": data},
                    {"sequence": 43, "data": list(data)},  # list[int] payload!
                    {"sequence": 44, "data": bytearray(data)},
                ],
                axes_map=amap,
                last_sequence=44,
            )

    def test_1600hz_sequence_wraparound_batches(self):
        rng = random.Random(1600)
        # Test sequence wraparound across 0xffff -> 0x0000 with multiple last_sequence anchors:
        # 1) last_sequence already wrapped (0x10005)
        # 2) last_sequence just before wrap (0x0fffe) while batch crosses 0x0000..0x0005
        # 3) multi-epoch wraparound (0x40002) and >64 blocks (80 blocks = 640 samples)
        for last_seq, start_seq, n_blocks in (
            (0x10005, 0xfff8, 16),
            (0x0fffe, 0xfffc, 12),
            (0x40002, 0xffd0, 80),
        ):
            batch = []
            for b in range(n_blocks):
                seq16 = (start_seq + b) & 0xffff
                triples = [
                    (
                        rng.randint(-32768, 32767),
                        rng.randint(-32768, 32767),
                        rng.randint(-32768, 32767),
                    )
                    for _ in range(8)
                ]
                batch.append({"sequence": seq16, "data": self._pack_xyz_samples(triples)})
            self._assert_lis2dw_parity(batch, last_sequence=last_seq)


class MicrobenchmarkTest(NativeTestCase):
    """Measures pure-Python vs CFFI speedup across realistic K2 workloads."""

    def test_microbenchmark_prtouch_and_lis2dw(self):
        rng = random.Random(777)

        # 500 x 64-sample HX711 probe windows (matches Coordinator's live K2 Plus baseline!)
        n_windows = 500
        blobs = []
        for w in range(n_windows):
            cur = -820_000
            vals = []
            for s in range(64):
                cur += rng.randint(-90, 90)
                if w % 10 == 9 and s >= 61:
                    cur += 3500 * (s - 60)
                vals.append(cur)
            blobs.append(encode_prtouch_zip(vals))

        sampler = make_sampler(pi_count=32)
        flt = sampler.filter

        def run_pipeline():
            triggers = 0
            for blob in blobs:
                _, vals = zip_mod.unzip_data(blob, signed=True)
                window = [vals]
                _, tmp_unfit = flt.cal_offset_by_vals(1, window, flt.lft_k1_oft, 32)
                _, tmp_fit = flt.cal_filter_by_vals(1, window, flt.hft_hz, flt.lft_k1, 32)
                fired, _ = sampler.check_trigger(0, tmp_fit[0], tmp_unfit[0], 4000, 50000)
                if fired:
                    triggers += 1
            return triggers

        # Warmup
        nat_triggers = run_pipeline()
        with mock.patch.dict(os.environ, {"OKL_DISABLE_PRTOUCH_NATIVE": "1"}):
            py_triggers = run_pipeline()
        self.assertEqual(nat_triggers, py_triggers)

        t0 = time.perf_counter()
        nat_triggers = run_pipeline()
        t_nat_prtouch = time.perf_counter() - t0

        with mock.patch.dict(os.environ, {"OKL_DISABLE_PRTOUCH_NATIVE": "1"}):
            t0 = time.perf_counter()
            py_triggers = run_pipeline()
            t_py_prtouch = time.perf_counter() - t0

        self.assertEqual(nat_triggers, py_triggers)

        # 1600 Hz LIS2DW 10-second sweep: 100 batches x 20 blocks x 8 samples = 16,000 samples
        batches = []
        seq = 0xfff0
        for _ in range(100):
            batch = []
            for _ in range(20):
                seq = (seq + 1) & 0xffff
                data = struct.pack(
                    "<24h", *[rng.randint(-16384, 16383) for _ in range(24)]
                )
                batch.append({"sequence": seq, "data": data})
            batches.append(batch)

        nat_lis, py_lis = make_lis2dw_harness(last_sequence=0x107c0)

        t0 = time.perf_counter()
        for b in batches:
            nat_lis._extract_samples(b)
        t_nat_lis = time.perf_counter() - t0

        t0 = time.perf_counter()
        for b in batches:
            py_lis._py_extract_samples(b)
        t_py_lis = time.perf_counter() - t0

        prtouch_speedup = t_py_prtouch / max(t_nat_prtouch, 1e-9)
        lis_speedup = t_py_lis / max(t_nat_lis, 1e-9)
        sys.stderr.write(
            f"\n[k2prtouch benchmark] PRTouch 500x64 pipeline: "
            f"Python={t_py_prtouch*1e3:.2f}ms vs CFFI={t_nat_prtouch*1e3:.2f}ms "
            f"({prtouch_speedup:.1f}x speedup) | "
            f"LIS2DW 16k samples: Python={t_py_lis*1e3:.2f}ms vs CFFI={t_nat_lis*1e3:.2f}ms "
            f"({lis_speedup:.1f}x speedup)\n"
        )
        self.assertGreater(prtouch_speedup, 1.5)
        self.assertGreater(lis_speedup, 1.5)


if __name__ == "__main__":
    unittest.main()
