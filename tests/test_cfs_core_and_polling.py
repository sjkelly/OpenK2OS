"""Unit tests for `k2_cfs.py` protocol framing, decoders, polling, clog/runout, and regression fixes."""

import importlib
import pathlib
import struct
import sys
import types
import unittest

_ROOT = pathlib.Path(__file__).resolve().parents[1]
_KLIPPY = _ROOT / "klippy"
if _KLIPPY.is_dir() and str(_KLIPPY) not in sys.path:
    sys.path.insert(0, str(_KLIPPY))
elif str(_ROOT / "k2-extras") not in sys.path:
    sys.path.insert(0, str(_ROOT / "k2-extras"))

try:
    cfs_mod = importlib.import_module("extras.k2_cfs")
except ModuleNotFoundError:
    cfs_mod = importlib.import_module("k2_cfs")


class GcmdError(Exception):
    pass


def _make_frame(payload, addr=0x01):
    # resp = f7 addr len <payload...> crc ; len = len(payload) + 1
    return bytes([0xF7, addr, len(payload) + 1]) + bytes(payload) + bytes([0x00])


class FakeReactor:
    NEVER = 9e99

    def __init__(self, now=100.0):
        self.now = now
        self.pauses = []
        self.callbacks = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.pauses.append(until - self.now)
        self.now = max(self.now, until)

    def register_callback(self, cb):
        self.callbacks.append(cb)


class FakeGcode:
    error = GcmdError

    def __init__(self, fail_on=None):
        self.scripts = []
        self.info = []
        self.raw = []
        self.fail_on = fail_on

    def run_script_from_command(self, script):
        self.scripts.append(script)
        if self.fail_on and self.fail_on in script:
            raise RuntimeError(f"injected failure on {self.fail_on}")

    def run_script(self, script):
        self.scripts.append(script)

    def respond_info(self, msg):
        self.info.append(msg)

    def respond_raw(self, msg):
        self.raw.append(msg)


class FakeGcmd:
    error = GcmdError

    def __init__(self, params=None):
        self.params = dict(params or {})
        self.info = []

    def get(self, name, default=None):
        if name not in self.params:
            if default is None and name not in ("RESET",):
                return default
            return default
        return self.params[name]

    def get_int(self, name, default=0, minval=None, maxval=None):
        val = int(self.params.get(name, default))
        if minval is not None and val < minval:
            raise GcmdError(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise GcmdError(f"{name} > {maxval}")
        return val

    def get_float(self, name, default=0.0, minval=None, maxval=None, below=None):
        val = float(self.params.get(name, default))
        if minval is not None and val < minval:
            raise GcmdError(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise GcmdError(f"{name} > {maxval}")
        if below is not None and val >= below:
            raise GcmdError(f"{name} >= {below}")
        return val

    def respond_info(self, msg):
        self.info.append(msg)


class FakeBus:
    def __init__(self, xfer_fn=None):
        self.xfer_fn = xfer_fn or (lambda addr, payload, timeout=0.2: (b"\xf7", b""))
        self.calls = []
        self._monitor_configured = False
        self.prot_calls = []
        self.cleared = []
        self.sys_params = {"x": {0x46: 100.0}}

    def xfer(self, addr, payload, timeout=0.2):
        self.calls.append((addr, list(payload), timeout))
        return self.xfer_fn(addr, payload, timeout=timeout)

    def query_protection(self, name):
        self.prot_calls.append(name)
        return {"stalled": False, "has_error": False}

    def clear_faults(self, name):
        self.cleared.append(name)

    def read_sys_param(self, motor, param_id, kind):
        return self.sys_params.get(motor, {}).get(param_id)

    def set_sys_param(self, motor, param_id, val, kind):
        self.sys_params.setdefault(motor, {})[param_id] = val
        return {"ok": True}


class FakePrinter:
    def __init__(self, reactor, objects=None):
        self._reactor = reactor
        self._objects = dict(objects or {})

    def get_reactor(self):
        return self._reactor

    def lookup_object(self, name, default=None):
        return self._objects.get(name, default)


def _make_cfs(bus=None, objects=None, fitted=True, allow_actuation=True):
    reactor = FakeReactor(now=100.0)
    gcode = FakeGcode()
    objs = dict(objects or {})
    objs.setdefault("k2_motor_bus", bus or FakeBus())
    printer = FakePrinter(reactor, objs)

    cfs = cfs_mod.K2CFS.__new__(cfs_mod.K2CFS)
    cfs.printer = printer
    cfs.gcode = gcode
    cfs.bus = objs["k2_motor_bus"]
    cfs.addr = 0x01
    cfs.fitted = fitted
    cfs.fitted_mode = "auto"
    cfs.allow_actuation = allow_actuation
    cfs.console_frames = False
    cfs.busy_retries = 2
    cfs.busy_retry_delay = 0.05
    cfs.last_actuation_time = 0.0
    cfs.last_resp = b""
    cfs.env_poll_interval = 10.0
    cfs.print_poll_interval = 2.0
    cfs.env_poll_print_interval = 2.0
    cfs.env_poll_failures = 0
    cfs.print_start_transaction = False
    cfs.clog_detection = True
    cfs.clog_extruder_length = 40.0
    cfs.clog_wheel_reset_length = 2.0
    cfs.clog_baseline = None
    cfs.filament_sensor_name = "filament_sensor"
    cfs.path_owner_from_feed_slot = True
    cfs.cutter_switch_state = True
    cfs.cutter_events = None
    cfs.cutter_x = 10.0
    cfs.cutter_y = 150.0
    cfs.cutter_cut_x = -7.2
    cfs.cutter_release_x = -1.7
    cfs.cutter_cal_start_x = -5.0
    cfs.cutter_stall_offset = 0.5
    cfs.cutter_speed = 100.0
    cfs.cutter_ram_speed = 500.0
    cfs.cutter_ram_accel = 3000.0
    cfs.cutter_release_speed = 150.0
    cfs.cutter_retract_length = 2.0
    cfs.cutter_retract_speed = 6.0
    cfs.cutter_tip_length = 7.0
    cfs.cutter_tip_push_speed = 9.0
    cfs.cutter_tip_pull_speed = 5.0
    cfs.purge_safe_y = 261.0
    cfs.purge_return_x = 205.0
    cfs.purge_position_tolerance = 1.0
    cfs.manage_runout_sensor = True
    cfs.purge_entry_x = 131.0
    cfs.purge_y = 291.5
    cfs.purge_gate_x = 127.0
    cfs.purge_x = 115.0
    cfs.purge_min_z = 10.0
    cfs.purge_speed = 100.0
    cfs.wipe_speed = 200.0
    cfs.wipe_accel = 5000.0
    cfs.wipe_start_x = 137.0
    cfs.wipe_end_x = 115.0
    cfs.wipe_y = 291.5
    cfs.wipe_passes = 3
    cfs.status = {
        "fitted": fitted,
        "detected": fitted,
        "online": True,
        "feed_slot": None,
        "feed_enabled": False,
        "running_out": None,
        "runout_next": "",
        "runout_warning": "",
        "box_runout": False,
        "slots_loaded": [True, True, False, False],
    }
    cfs.slot_stats = {
        s: dict({k: 0 for k in cfs_mod.K2CFS.STAT_KEYS}, recent=[])
        for s in "ABCD"
    }
    cfs._save_stats = lambda: None
    cfs._sync_slot_events = lambda events: None
    cfs._note_slot_events = lambda events: None
    cfs._note_measuring_box_state = lambda m: None
    return cfs


class K2CfsCoreAndPollingTests(unittest.TestCase):
    def test_payload_strict_framing_and_decoders(self):
        # Regression P19: _payload rejects empty, short, wrong header, ln<2, truncated frames
        self.assertIsNone(cfs_mod.K2CFS._payload(b""))
        self.assertIsNone(cfs_mod.K2CFS._payload(b"\xf7\x01\x00\x00\x00"))
        self.assertIsNone(cfs_mod.K2CFS._payload(b"\xf7\x01\x01\x00\x00"))
        self.assertIsNone(cfs_mod.K2CFS._payload(b"\xf7\x01\x10\x00\x0a"))  # truncated!
        self.assertIsNone(cfs_mod.K2CFS._payload(b"\xaa\x01\x03\x00\x0a\x00"))

        valid = _make_frame(bytes([0x00, 0x0A, 28, 42, 0x00, 0x02, 0x01, 0x01]))
        payload = cfs_mod.K2CFS._payload(valid)
        self.assertEqual(payload, bytes([0x00, 0x0A, 28, 42, 0x00, 0x02, 0x01, 0x01]))

        cfs = _make_cfs()
        self.assertEqual(cfs._dec_box_state(bytes([0, 0xA2, 1, 0] + [0x11] * 12))["echo"], "00a2")
        m = cfs._dec_measuring(payload)
        self.assertEqual(m["temperature"], 28)
        self.assertEqual(m["humidity"], 42)
        self.assertEqual(m["active_mask"], 0x01)

        wheel_bytes = bytes([0x00, 0x0E]) + struct.pack(">f", 123.5)
        self.assertAlmostEqual(cfs._dec_wheel(wheel_bytes)["wheel_mm"], 123.5, places=3)
        self.assertNotIn("wheel_mm", cfs._dec_wheel(bytes([0x01, 0x0E, 0, 0, 0, 0])))

        self.assertEqual(cfs._dec_box_mode(bytes([0x00, 0x0C, 2]))["box_mode"], "printing")
        self.assertEqual(cfs._dec_box_mode(bytes([0x00, 0x0C, 99]))["box_mode"], "unknown")
        self.assertEqual(cfs._dec_version_sn(b"\x00\x14142SN999")["firmware"], "1.4.2")
        self.assertEqual(cfs._dec_version_sn(b"\x00\x14142SN999")["sn"], "SN999")
        self.assertEqual(cfs._dec_filament(bytes([0x00, 0x08, 0x05]))["slots_loaded"], [True, False, True, False])
        self.assertEqual(cfs._dec_buffer(bytes([0x00, 0x05, 1]))["buffer"], "mid")
        self.assertEqual(cfs._dec_remain(bytes([0x00, 0x03, 90, 50, 10, 0]))["remain"], [90, 50, 10, 0])
        self.assertEqual(cfs._dec_raw(b"\x01\x02")["raw"], "01 02")

    def test_run_actuation_clears_last_resp_retries_busy_and_raises_on_errors(self):
        # 1. Busy retry -> OK
        replies = [
            _make_frame(bytes([cfs_mod.STATUS_BUSY, 0x10])),
            _make_frame(bytes([cfs_mod.STATUS_OK, 0x10])),
        ]
        bus = FakeBus(lambda addr, payload, timeout=0.2: (b"\xf7", replies.pop(0)))
        cfs = _make_cfs(bus=bus)
        _f, resp = cfs._run_actuation("TEST_OP", [0xFF, 0x10, 0x01, 1, 0])
        self.assertEqual(len(bus.calls), 2)
        self.assertEqual(cfs.last_resp, resp)

        # 2. Regression P18: exception in bus.xfer MUST NOT leave stale self.last_resp!
        def exploding_xfer(addr, payload, timeout=0.2):
            raise TimeoutError("bus timeout")

        cfs.bus = FakeBus(exploding_xfer)
        with self.assertRaises(TimeoutError):
            cfs._run_actuation("STAGE5", [0xFF, 0x10, 0x01, 5, 0])
        self.assertEqual(cfs.last_resp, b"")

        # 3. Non-OK status raises CFSStatusError; empty reply raises RuntimeError
        cfs.bus = FakeBus(lambda addr, payload, timeout=0.2: (b"\xf7", _make_frame(bytes([0x08, 0x10]))))
        with self.assertRaises(cfs_mod.CFSStatusError):
            cfs._run_actuation("ERR_OP", [0xFF, 0x10, 0x01, 5, 0])

        cfs.bus = FakeBus(lambda addr, payload, timeout=0.2: (b"\xf7", b""))
        with self.assertRaises(RuntimeError):
            cfs._run_actuation("EMPTY_OP", [0xFF, 0x10, 0x01, 5, 0])

    def test_check_running_out_clears_stale_warning_and_reenables_clog_check(self):
        # Regression P17: once active slot reads loaded again, running_out MUST clear so _check_clog runs!
        display = types.SimpleNamespace(message=None)
        print_stats = types.SimpleNamespace(get_status=lambda t: {"state": "printing"})
        extruder = types.SimpleNamespace(find_past_position=lambda pt: extruder.pos)
        extruder.pos = 100.0
        toolhead = types.SimpleNamespace(get_extruder=lambda: extruder)
        mcu = types.SimpleNamespace(estimated_print_time=lambda et: et)
        pause_resume = types.SimpleNamespace(paused=0, send_pause_command=lambda: setattr(pause_resume, "paused", pause_resume.paused + 1))

        sensor_masks = [0x02, 0x03]  # First: slot A empty (0x02), Second: slot A loaded (0x03)
        wheel_values = [10.0, 10.5]  # Wheel barely moves while extruder advances 50mm

        def xfer(addr, payload, timeout=0.2):
            op = payload[1]
            if op == 0x08:  # FILAMENT_SENSOR
                return b"\xf7", _make_frame(bytes([0x00, 0x08, sensor_masks.pop(0)]))
            if op == 0x0E:  # MEASURING_WHEEL
                val = wheel_values.pop(0) if wheel_values else 10.5
                return b"\xf7", _make_frame(bytes([0x00, 0x0E]) + struct.pack(">f", val))
            return b"\xf7", b""

        cfs = _make_cfs(
            bus=FakeBus(xfer),
            objects={
                "display_status": display,
                "print_stats": print_stats,
                "toolhead": toolhead,
                "mcu": mcu,
                "pause_resume": pause_resume,
            },
        )
        cfs.status["feed_slot"] = "A"
        cfs.status["feed_enabled"] = True

        # Pass 1: slot A empty -> sets running_out='A'
        cfs._check_running_out()
        self.assertEqual(cfs.status["running_out"], "A")
        self.assertEqual(display.message, cfs.status["runout_warning"])

        # Switch to slot B (loaded!) -> P17 fix must clear running_out='A' and display message!
        cfs.status["feed_slot"] = "B"
        cfs._check_running_out()
        self.assertIsNone(cfs.status["running_out"])
        self.assertIsNone(display.message)

        # Now _check_clog runs cleanly and trips on 50mm extrusion with 0.5mm wheel motion!
        cfs._check_clog(100.0)
        self.assertEqual(cfs.clog_baseline, (100.0, 10.0))
        extruder.pos = 150.0
        cfs._check_clog(102.0)
        self.assertEqual(pause_resume.paused, 1)
        self.assertEqual(cfs.slot_stats["B"]["clogs"], 1)
        self.assertEqual(len(cfs.printer.get_reactor().callbacks), 1)

    def test_env_poll_slot_events_not_counted_as_failure_and_3_failures_go_external(self):
        print_stats = types.SimpleNamespace(get_status=lambda t: {"state": "standby"})
        cfs = _make_cfs(objects={"print_stats": print_stats})
        cfs._check_running_out = lambda **kw: None
        cfs._check_clog = lambda *a, **kw: None
        went_ext = []
        cfs._go_external = lambda msg: went_ext.append(msg)

        # Regression P22: slot_events reply does NOT increment env_poll_failures
        cfs._measuring = lambda: {"slot_events": [1, 2]}
        cfs._env_poll(100.0)
        self.assertEqual(cfs.env_poll_failures, 0)
        self.assertTrue(cfs.status["online"])

        # 3 real errors while idle in auto mode triggers _go_external
        cfs._measuring = lambda: {"error": "no/short response"}
        cfs._env_poll(110.0)
        cfs._env_poll(120.0)
        self.assertEqual(cfs.env_poll_failures, 2)
        self.assertEqual(went_ext, [])
        cfs._env_poll(130.0)
        self.assertFalse(cfs.status["online"])
        self.assertEqual(len(went_ext), 1)

    def test_cutter_calibrate_stall_prior_accel_none_and_cut_unload_clears_cutter_events(self):
        # Regression P20: prior_accel=None must NOT raise TypeError in _cutter_calibrate_stall
        toolhead = types.SimpleNamespace(
            get_status=lambda t: {"max_accel": None, "homed_axes": "xyz", "position": [100, 100, 20, 0]},
            get_position=lambda: [100.0, 100.0, 20.0, 0.0],
        )
        bus = FakeBus()
        # Stall on both rams (-5.0 and -5.1)
        stall_seq = [False, False, True, True]  # initial pre-ram check (x, y) clean, then ram1 x stalls, ram2 x stalls
        bus.query_protection = lambda name: {"stalled": stall_seq.pop(0) if stall_seq else False, "has_error": False}
        cfs = _make_cfs(bus=bus, objects={"toolhead": toolhead})
        cfs._nozzle_has_filament = lambda: False

        gcmd = FakeGcmd({"CONFIRM": 1, "START": -5.0, "STOP": -5.2, "STEP": 0.1})
        cfs._cutter_calibrate_stall(gcmd)
        self.assertAlmostEqual(cfs.status["cutter_cal_x"], -4.6, places=2)
        self.assertTrue(any("RESTORE_GCODE_STATE NAME=K2_CUT_STALL" in s for s in cfs.gcode.scripts))

        # Regression P21: cmd_CFS_CUT_UNLOAD clears self.cutter_events = None in finally on failure
        toolhead2 = types.SimpleNamespace(
            get_status=lambda t: {"max_accel": 10000.0, "homed_axes": "xyz", "position": [205.0, 261.0, 20.0, 0.0]},
            get_position=lambda: [205.0, 261.0, 20.0, 0.0],
        )
        bus2 = FakeBus(lambda addr, payload, timeout=0.2: (b"\xf7", _make_frame(bytes([0, 0x08, 0x01]))))
        cfs2 = _make_cfs(bus=bus2, objects={"toolhead": toolhead2})
        cfs2.gcode = FakeGcode(fail_on="X-7.200")
        cfs2._require_cfs = lambda g: None
        cfs2._require_actuation = lambda g: None
        cfs2._measuring = lambda: {"active_mask": 0x01}
        cfs2._path_mask = lambda m: 0x01
        cfs2._nozzle_has_filament = lambda: True
        cfs2._set_runout_sensor_enabled = lambda en: True
        cfs2._require_hot_extruder = lambda g: None
        cfs2._require_homed = lambda g: None
        with self.assertRaises(GcmdError):
            cfs2.cmd_CFS_CUT_UNLOAD(FakeGcmd({"SLOT": "A", "CONFIRM": 1}))
        self.assertIsNone(cfs2.cutter_events)

    def test_slot_stats_reset_validation_and_cfs_status_query_commands(self):
        def xfer(addr, payload, timeout=0.2):
            op = payload[1]
            if op == 0xA2:
                return b"\xf7", _make_frame(bytes([0, 0xA2, 1, 0] + [0] * 12))
            if op == 0x14:
                return b"\xf7", _make_frame(b"\x00\x14142ABC123")
            if op == 0x08:
                return b"\xf7", _make_frame(bytes([0, 0x08, 0x0F]))
            if op == 0x03:
                return b"\xf7", _make_frame(bytes([0, 0x03, 80, 70, 60, 50]))
            if op == 0x05:
                return b"\xf7", _make_frame(bytes([0, 0x05, 1]))
            if op == 0x0A:
                return b"\xf7", _make_frame(bytes([0, 0x0A, 26, 35, 0, 0, 0x01, 0x01]))
            if op == 0x0C:
                return b"\xf7", _make_frame(bytes([0, 0x0C, 0]))
            if op == 0x0E:
                return b"\xf7", _make_frame(bytes([0, 0x0E]) + struct.pack(">f", 12.0))
            return b"\xf7", _make_frame(bytes([0, op, 0, 0]))

        cfs = _make_cfs(bus=FakeBus(xfer))
        g_st = FakeGcmd()
        cfs.cmd_CFS_STATUS(g_st)
        self.assertTrue(cfs.status["online"])
        self.assertEqual(cfs.status["firmware"], "1.4.2")
        self.assertEqual(cfs.status["remain"], [80, 70, 60, 50])

        g_q = FakeGcmd({"CMD": "BUFFER_STATE"})
        cfs.cmd_CFS_QUERY(g_q)
        self.assertIn("mid", g_q.info[0])
        with self.assertRaises(GcmdError):
            cfs.cmd_CFS_QUERY(FakeGcmd({"CMD": "NO_SUCH_QUERY"}))

        # Regression P22b: CFS_SLOT_STATS RESET rejects invalid slot letters
        cfs.slot_stats["A"]["loads"] = 5
        cfs.slot_stats["B"]["loads"] = 7
        with self.assertRaises(GcmdError):
            cfs.cmd_CFS_SLOT_STATS(FakeGcmd({"RESET": "INVALID"}))
        self.assertEqual(cfs.slot_stats["A"]["loads"], 5)

        cfs.cmd_CFS_SLOT_STATS(FakeGcmd({"RESET": "A"}))
        self.assertEqual(cfs.slot_stats["A"]["loads"], 0)
        self.assertEqual(cfs.slot_stats["B"]["loads"], 7)

        cfs.cmd_CFS_SLOT_STATS(FakeGcmd({"RESET": "ALL"}))
        self.assertEqual(cfs.slot_stats["B"]["loads"], 0)

        g_report = FakeGcmd()
        cfs.cmd_CFS_SLOT_STATS(g_report)
        self.assertIn("CFS slot counts", g_report.info[0])


if __name__ == "__main__":
    unittest.main()
