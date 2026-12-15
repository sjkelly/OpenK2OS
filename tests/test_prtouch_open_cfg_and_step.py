"""Unit tests for `prtouch_open.cfg` (`PrtouchConfig`) and `prtouch_open.step` (`StepCapture`)."""

import importlib
import pathlib
import struct
import sys
import unittest

_ROOT = pathlib.Path(__file__).resolve().parents[1]
_KLIPPY = _ROOT / "klippy"
if _KLIPPY.is_dir() and str(_KLIPPY) not in sys.path:
    sys.path.insert(0, str(_KLIPPY))
elif str(_ROOT / "k2-extras") not in sys.path:
    sys.path.insert(0, str(_ROOT / "k2-extras"))

try:
    cfg_mod = importlib.import_module("extras.prtouch_open.cfg")
    step_mod = importlib.import_module("extras.prtouch_open.step")
except ModuleNotFoundError:
    cfg_mod = importlib.import_module("prtouch_open.cfg")
    step_mod = importlib.import_module("prtouch_open.step")


class FakeConfigError(Exception):
    pass


class FakeConfig:
    error = FakeConfigError

    def __init__(self, values=None, sections=None):
        self._values = dict(values or {})
        self._sections = dict(sections or {})

    def _check_bounds(self, key, val, minval=None, maxval=None):
        if minval is not None and val < minval:
            raise FakeConfigError(f"{key}={val} < minval {minval}")
        if maxval is not None and val > maxval:
            raise FakeConfigError(f"{key}={val} > maxval {maxval}")
        return val

    def get(self, key, default=None):
        return self._values.get(key, default)

    def getint(self, key, default=0, minval=None, maxval=None):
        raw = self._values.get(key, default)
        if isinstance(raw, float) and not raw.is_integer():
            raise FakeConfigError(f"{key} expects int, got float {raw!r}")
        try:
            val = int(raw)
        except (TypeError, ValueError) as exc:
            raise FakeConfigError(f"{key} invalid int {raw!r}") from exc
        return self._check_bounds(key, val, minval, maxval)

    def getfloat(self, key, default=0.0, minval=None, maxval=None):
        raw = self._values.get(key, default)
        try:
            val = float(raw)
        except (TypeError, ValueError) as exc:
            raise FakeConfigError(f"{key} invalid float {raw!r}") from exc
        return self._check_bounds(key, val, minval, maxval)

    def getboolean(self, key, default=False):
        raw = self._values.get(key, default)
        if isinstance(raw, bool):
            return raw
        return str(raw).strip().lower() in ("1", "true", "yes", "on")

    def getfloatlist(self, key, default=(), sep=",", count=None):
        if key not in self._values:
            vals = list(default)
        else:
            raw = self._values[key]
            vals = [float(v.strip()) for v in str(raw).split(sep)]
        if count is not None and len(vals) != count:
            raise FakeConfigError(f"{key} expected {count} floats, got {len(vals)}")
        return vals

    def getsection(self, name):
        return self._sections.get(name, FakeConfig())

    def get_prefix_sections(self, prefix):
        return []


class FakeReactor:
    def __init__(self, now=12.5):
        self.now = now

    def monotonic(self):
        return self.now


class FakePrinter:
    config_error = FakeConfigError

    def __init__(self, now=12.5):
        self._reactor = FakeReactor(now)

    def get_reactor(self):
        return self._reactor


class FakeMcu:
    def __init__(self, freq=72_000_000, now=12.5):
        self.freq = freq
        self._printer = FakePrinter(now)
        self.config_cmds = []
        self.query_slots = {5: 9001}

    def get_printer(self):
        return self._printer

    def add_config_cmd(self, cmd):
        self.config_cmds.append(cmd)

    def seconds_to_clock(self, secs):
        return int(round(secs * self.freq))

    def estimated_print_time(self, eventtime):
        return eventtime + 0.5

    def print_time_to_clock(self, print_time):
        return int(round(print_time * self.freq))

    def get_query_slot(self, oid):
        return self.query_slots.get(oid, 0)

    def lookup_command(self, fmt):
        return object()

    def lookup_query_command(self, fmt, resp_fmt, oid=None):
        return object()

    def register_response(self, cb, name, oid=None):
        pass


class FakeStepProto:
    def __init__(self):
        self.started = []
        self.stopped = []
        self.continued = []
        self.read_calls = []
        self.next_raw = {}

    def start_capture(self, oid, acq_tick):
        self.started.append((oid, acq_tick))
        return {"oid": oid, "err": 0}

    def stop_capture(self, oid):
        self.stopped.append(oid)

    def continue_capture(self, oid):
        self.continued.append(oid)

    def read_buffer(self, oid, idx=0, length=32):
        self.read_calls.append((oid, idx, length))
        return self.next_raw


class FakeStepper:
    def __init__(self, step_dist):
        self._step_dist = step_dist

    def get_step_dist(self):
        return self._step_dist


class PrtouchConfigTests(unittest.TestCase):
    def test_defaults_and_float_shake_range(self):
        # Regression: shake_range default 0.5 previously crashed strict getint()
        cfg = cfg_mod.PrtouchConfig(
            FakeConfig(
                {"shake_range": "0.75"},
                sections={"stepper_z": FakeConfig({"position_max": 350.0})},
            )
        )
        self.assertEqual(cfg.base_count, 40)
        self.assertEqual(cfg.pi_count, 32)
        self.assertEqual(cfg.clk_pin, "nozzle_mcu:PB13")
        self.assertEqual(cfg.sdo_pin, "nozzle_mcu:PB14")
        self.assertEqual(cfg.min_hold, 3000)
        self.assertEqual(cfg.max_hold, 50000)
        self.assertEqual(cfg.add_hold, 0)
        self.assertEqual(cfg.pres_ned_tftr, 5)
        self.assertEqual(cfg.pres_ned_hftr, 1)
        self.assertEqual(cfg.pres_ned_lftr, 800)
        self.assertEqual(cfg.max_z, 350.0)
        self.assertAlmostEqual(cfg.shake_range, 0.75)

    def test_default_shake_range_without_override(self):
        cfg = cfg_mod.PrtouchConfig(FakeConfig())
        self.assertAlmostEqual(cfg.shake_range, 0.5)

    def test_pres_tri_hold_valid_and_invalid_inputs(self):
        cfg = cfg_mod.PrtouchConfig(FakeConfig({"pres_tri_hold": "4000, 10000, 500"}))
        self.assertEqual((cfg.min_hold, cfg.max_hold, cfg.add_hold), (4000, 10000, 500))
        self.assertEqual(cfg.g28_sta0_min_hold, 8000)

        for bad in ("not,an,int", "4000, 10000", "4000, 10000, 500, 1", "50, 10000, 0", "5000, 4000, 0", "4000, 10000, -1"):
            with self.subTest(bad=bad):
                with self.assertRaises(FakeConfigError):
                    cfg_mod.PrtouchConfig(FakeConfig({"pres_tri_hold": bad}))

    def test_pres_cs0_pin_requires_clk_and_sdo(self):
        with self.assertRaises(FakeConfigError):
            cfg_mod.PrtouchConfig(FakeConfig({"pres_cs0_pin": "nozzle_mcu:PB13"}))


class StepCaptureTests(unittest.TestCase):
    def _make_step(self):
        cfg = cfg_mod.PrtouchConfig(FakeConfig())
        mcu = FakeMcu(freq=10_000_000, now=2.0)
        return step_mod.StepCapture(mcu, cfg), mcu

    def test_guards_before_configure_and_build(self):
        sc, _ = self._make_step()
        with self.assertRaises(RuntimeError):
            sc.start_capture()
        with self.assertRaises(RuntimeError):
            sc.continue_capture()
        with self.assertRaises(RuntimeError):
            sc.read_buffer()

        # oid set without proto must still fail cleanly instead of AttributeError
        sc.configure(5, 1, 2, 3, "PC7")
        with self.assertRaises(RuntimeError):
            sc.start_capture()
        with self.assertRaises(RuntimeError):
            sc.continue_capture()
        with self.assertRaises(RuntimeError):
            sc.read_buffer()

        # build_config with missing bound oid raises config_error
        sc2, _ = self._make_step()
        sc2.configure(5, 1, None, 3, "PC7")
        with self.assertRaises(FakeConfigError):
            sc2.build_config()

    def test_build_config_capture_lifecycle_and_heartbeat(self):
        sc, mcu = self._make_step()
        sc.configure(5, 11, 12, 13, "PC7")
        sc.build_config()
        self.assertEqual(len(mcu.config_cmds), 1)
        self.assertIn("config_prtouch_step oid=5 oid_xstp=11 oid_ystp=12 oid_zstp=13 swp_pin=PC7", mcu.config_cmds[0])

        fake_proto = FakeStepProto()
        sc.proto = fake_proto
        ack = sc.start_capture()
        self.assertEqual(ack["err"], 0)
        self.assertTrue(sc._capture_active)
        self.assertEqual(sc._capture_start_tick, 9001)
        self.assertEqual(fake_proto.started, [(5, int(round(0.00078125 * 10_000_000)))])

        sc.send_heart_beat()
        self.assertEqual(fake_proto.continued, [5])

        sc.stop_capture()
        self.assertFalse(sc._capture_active)
        self.assertEqual(fake_proto.stopped, [5])
        # Idempotent second stop and inactive heartbeat no-op
        sc.stop_capture()
        sc.send_heart_beat()
        self.assertEqual(fake_proto.stopped, [5])
        self.assertEqual(fake_proto.continued, [5])

    def test_decode_step_response_respects_len_and_signed_zpos(self):
        sc, _ = self._make_step()
        sc.configure(5, 1, 2, 3, "PC7")
        fake_proto = FakeStepProto()
        sc.proto = fake_proto

        ticks_blob = struct.pack("<4I", 100, 200, 300, 9999)
        datas_blob = struct.pack("<4i", 10, -25, -50, 777)
        fake_proto.next_raw = {"len": 3, "ticks": ticks_blob, "datas": datas_blob}
        rows = sc.read_buffer(idx=0, length=4)
        self.assertEqual(
            rows,
            [
                {"tick": 100, "step": 10},
                {"tick": 200, "step": -25},
                {"tick": 300, "step": -50},
            ],
        )

        self.assertEqual(sc._decode_step_response(None), [])
        self.assertEqual(sc._decode_step_response({"ticks": b"", "datas": b""}), [])
        self.assertEqual(sc._decode_step_response({"ticks": b"\x01\x02", "datas": b"\x01\x02"}), [])
        self.assertEqual(sc._decode_step_response({"len": 0, "ticks": ticks_blob, "datas": datas_blob}), [])

    def test_get_params_returns_int_ticks_and_helpers(self):
        sc, mcu = self._make_step()
        sc._snapshots = [{"tick": 10, "step": 0}, {"tick": 20, "step": -100}]
        snaps, tick = sc.get_params()
        self.assertEqual(len(snaps), 2)
        self.assertIsInstance(tick, int)
        # estimated_print_time(2.0) = 2.5s * 10 MHz = 25_000_000 ticks
        self.assertEqual(tick, 25_000_000)

        self.assertEqual(sc.get_step_dist(), 0.0)
        sc.attach_steppers([FakeStepper(0.0025)])
        self.assertAlmostEqual(sc.get_step_dist(), 0.0025)
        self.assertEqual(sc.mcu_freq, 10_000_000)
        self.assertEqual(sc.mcu_freq, 10_000_000)  # cached path

        sc._handle_step_response({"len": 4})
        self.assertFalse(sc._motion_complete)
        sc._handle_step_response({"len": 0})
        self.assertTrue(sc._motion_complete)
        sc._handle_step_cnt_response({"cnt_x": 1, "cnt_y": -2, "cnt_z": 300})
        self.assertEqual(sc.get_step_cnt(), (1, -2, 300))
        sc.check_and_run("unused")


if __name__ == "__main__":
    unittest.main()
