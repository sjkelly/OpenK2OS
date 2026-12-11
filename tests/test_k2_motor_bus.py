import importlib
import importlib.util
import pathlib
import struct
import sys
import types
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def _load_k2_motor_modules():
    had_mcu = "mcu" in sys.modules
    if not had_mcu:
        sys.modules["mcu"] = types.SimpleNamespace(
            get_printer_mcu=lambda *_a, **_kw: None
        )
    try:
        assembled = ROOT / "klippy" / "extras" / "k2_motor_bus.py"
        if assembled.is_file():
            if str(ROOT / "klippy") not in sys.path:
                sys.path.insert(0, str(ROOT / "klippy"))
            proto_mod = importlib.import_module("extras.k2_motor_proto")
            bus_mod = importlib.import_module("extras.k2_motor_bus")
            return proto_mod, bus_mod

        k2_extras = ROOT / "k2-extras"
        pkg = types.ModuleType("_k2_extras_test_pkg")
        pkg.__path__ = [str(k2_extras)]
        sys.modules["_k2_extras_test_pkg"] = pkg

        spec_proto = importlib.util.spec_from_file_location(
            "_k2_extras_test_pkg.k2_motor_proto", k2_extras / "k2_motor_proto.py"
        )
        proto_mod = importlib.util.module_from_spec(spec_proto)
        sys.modules["_k2_extras_test_pkg.k2_motor_proto"] = proto_mod
        spec_proto.loader.exec_module(proto_mod)

        spec_bus = importlib.util.spec_from_file_location(
            "_k2_extras_test_pkg.k2_motor_bus", k2_extras / "k2_motor_bus.py"
        )
        bus_mod = importlib.util.module_from_spec(spec_bus)
        sys.modules["_k2_extras_test_pkg.k2_motor_bus"] = bus_mod
        spec_bus.loader.exec_module(bus_mod)
        return proto_mod, bus_mod
    finally:
        if not had_mcu:
            sys.modules.pop("mcu", None)


proto, mb = _load_k2_motor_modules()


def f32(val):
    return struct.pack("<f", float(val))


class FakeGcmdError(Exception):
    pass


class FakeGcmd:
    def __init__(self, params=None):
        self.params = {str(k).upper(): v for k, v in (params or {}).items()}
        self.info = []
        self.raw = []

    def get(self, name, default=None):
        if name in self.params:
            return str(self.params[name])
        return default

    def get_int(self, name, default=None, minval=None, maxval=None):
        if name not in self.params:
            return default
        val = int(self.params[name])
        if minval is not None and val < minval:
            raise self.error(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise self.error(f"{name} > {maxval}")
        return val

    def respond_info(self, msg):
        self.info.append(msg)

    def respond_raw(self, msg):
        self.raw.append(msg)

    def error(self, msg):
        return FakeGcmdError(msg)


class FakeMotorDevice:
    def __init__(self, addr, initial_params):
        self.addr = addr
        self.ram = dict(initial_params)
        self.staged = {}
        self.stall_modes = []
        self.reads = []
        self.writes = []
        self.applies = 0

    def handle(self, payload):
        b = bytes(payload)
        # MOTOR_STALL_MODE: 00 11 <mode> -> echo 00 11 <mode>
        if len(b) == 3 and b[0] == 0x00 and b[1] == 0x11:
            self.stall_modes.append(b[2])
            return proto.build_frame(self.addr, b)
        # STATUS: 00 0c 0b
        if b == bytes((0x00, 0x0C, 0x0B)):
            return proto.build_frame(self.addr, (0x00, 0x0C, 0x01, 0x00, 0x00))
        # CLEAR_ERRORS: 00 0c 05
        if b == bytes((0x00, 0x0C, 0x05)):
            return proto.build_frame(self.addr, (0x00, 0x0C, 0x01))
        if len(b) >= 3 and b[0] == 0x00 and b[1] == proto.FUNC_SYS_PARAM:
            sub = b[2]
            if sub == proto.SYS_PARAM_READ and len(b) == 4:
                pid = b[3]
                self.reads.append(pid)
                raw = self.ram.get(pid)
                if raw is None:
                    return proto.build_frame(
                        self.addr, (0x00, proto.FUNC_SYS_PARAM, proto.SYS_PARAM_UNREADABLE)
                    )
                return proto.build_frame(
                    self.addr, bytes((0x00, proto.FUNC_SYS_PARAM)) + raw
                )
            if sub == proto.SYS_PARAM_WRITE and len(b) >= 5:
                pid = b[3]
                raw = b[4:]
                self.writes.append((pid, raw))
                self.staged[pid] = raw
                return proto.build_frame(
                    self.addr, bytes((0x00, proto.FUNC_SYS_PARAM)) + raw
                )
            if sub == proto.SYS_PARAM_APPLY:
                self.applies += 1
                self.ram.update(self.staged)
                return proto.build_frame(self.addr, (0x00, proto.FUNC_SYS_PARAM, 0x01))
        return b""


def make_test_bus(devices, overrides=None):
    bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
    bus.bus_motors = tuple((n, d.addr) for n, d in devices.items())
    bus.stall_motors = tuple(
        (n, d.addr) for n, d in devices.items() if n in ("x", "y")
    )
    bus.extruder_addr = 0x81
    bus.e_send = None
    bus.e_mcu = None
    bus.bus_socket = None
    bus.busd = None
    bus.busd_mon = None
    bus.ser = None
    bus.motors_ready = True
    bus.motors = {n: True for n in devices}
    bus.last_faults = {}
    bus.temps = {}
    bus.e_reported_addr = None
    bus.bus_errors = {}
    bus.console_frames = False
    bus.stall_mode_check = "warn"
    bus.homing_fault_check = "off"
    bus.stall_armed = False
    bus.stall_changed = 0.0
    bus.reactor = types.SimpleNamespace(monotonic=lambda: 42.0)
    bus.param_overrides = overrides or {}
    bus.param_override_warnings = []
    bus.param_overrides_applied = {}
    bus.calibration_warnings = []
    bus._verified_sys_params = {}
    bus._temp_x_kp = None
    by_addr = {d.addr: d for d in devices.values()}

    def xfer(addr, payload, *_a, **_kw):
        dev = by_addr.get(addr)
        resp = dev.handle(payload) if dev is not None else b""
        return proto.build_frame(addr, payload), resp

    bus.xfer = xfer
    return bus


class SelfHealingXKpRestoreTest(unittest.TestCase):
    def test_aborted_xy_homing_restores_x_kp_on_stall_mode_data2_idempotently(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(300.0), 0xBC: f32(0.1)})
        dev_y = FakeMotorDevice(0x82, {0x46: f32(300.0), 0xBC: f32(0.1)})
        overrides = {
            "x": (
                (0x46, "controller_pos_loop_pid_param_kp", "float", 100.0),
                (0xBC, "protection_param_prt_track_err_time", "float", 0.1),
            ),
        }
        bus = make_test_bus({"x": dev_x, "y": dev_y}, overrides=overrides)

        # Wake applies configured x Kp = 100.0
        bus._apply_param_overrides("x")
        self.assertEqual(proto.decode_param_value(dev_x.ram[0x46], "float"), 100.0)
        self.assertFalse(bus.get_status(0.0)["x_kp_unrestored"])

        # Start XY homing: bump x (NUM=1) ID=70 (0x46) to 300.0 and arm stall mode (DATA=1)
        bus.cmd_MOTOR_SYS_PARAM(
            FakeGcmd({"NUM": 1, "DATA": 1, "ID": 70, "PARAMS": 300, "PARAMS_TYPE": "float"})
        )
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 1}))
        self.assertEqual(proto.decode_param_value(dev_x.ram[0x46], "float"), 300.0)
        self.assertTrue(bus.get_status(0.0)["stall_armed"])
        self.assertTrue(bus.get_status(0.0)["x_kp_unrestored"])

        # Simulate aborted XY homing: G28 X/Y aborts mid-move so macro's trailing
        # `MOTOR_SYS_PARAM ... PARAMS=100` never runs. Next `MOTOR_STALL_MODE DATA=2`
        # (from recovery or START_PRINT) MUST automatically restore x 0x46 = 100.0!
        writes_before_recovery = len(dev_x.writes)
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 2}))
        self.assertEqual(proto.decode_param_value(dev_x.ram[0x46], "float"), 100.0)
        self.assertEqual(len(dev_x.writes) - writes_before_recovery, 1)
        self.assertFalse(bus.get_status(0.0)["stall_armed"])
        self.assertFalse(bus.get_status(0.0)["x_kp_unrestored"])

        # Idempotency check: another `MOTOR_STALL_MODE DATA=2` emits ZERO 0x06 traffic!
        reads_after = len(dev_x.reads)
        writes_after = len(dev_x.writes)
        applies_after = dev_x.applies
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 2}))
        self.assertEqual(len(dev_x.reads), reads_after)
        self.assertEqual(len(dev_x.writes), writes_after)
        self.assertEqual(dev_x.applies, applies_after)

    def test_normal_xy_homing_does_not_double_write_x_kp(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(100.0)})
        dev_y = FakeMotorDevice(0x82, {0x46: f32(300.0)})
        overrides = {
            "x": ((0x46, "controller_pos_loop_pid_param_kp", "float", 100.0),),
        }
        bus = make_test_bus({"x": dev_x, "y": dev_y}, overrides=overrides)
        bus._apply_param_overrides("x")
        self.assertEqual(len(dev_x.writes), 0)

        # Normal K2 Plus homing_override sequence:
        # 1. Stiffen to 300
        bus.cmd_MOTOR_SYS_PARAM(
            FakeGcmd({"NUM": 1, "DATA": 1, "ID": 70, "PARAMS": 300, "PARAMS_TYPE": "float"})
        )
        self.assertEqual(len(dev_x.writes), 1)
        # 2. Arm stall mode DATA=1
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 1}))
        # 3. Disarm stall mode DATA=2 (restores 100.0 once)
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 2}))
        self.assertEqual(len(dev_x.writes), 2)
        self.assertEqual(proto.decode_param_value(dev_x.ram[0x46], "float"), 100.0)
        # 4. Macro's trailing explicit restore line (`MOTOR_SYS_PARAM ... PARAMS=100`)
        #    MUST be a no-op on RS485 (no double-write!)
        reads_before = len(dev_x.reads)
        applies_before = dev_x.applies
        g_restore = FakeGcmd(
            {"NUM": 1, "DATA": 1, "ID": 70, "PARAMS": 100, "PARAMS_TYPE": "float"}
        )
        bus.cmd_MOTOR_SYS_PARAM(g_restore)
        self.assertEqual(len(dev_x.writes), 2, "normal homing must NOT double-write 0x46")
        self.assertEqual(len(dev_x.reads), reads_before)
        self.assertEqual(dev_x.applies, applies_before)
        self.assertIn("RAM applied & verified", g_restore.info[-1])

    def test_explicit_restore_before_stall_mode_data2_also_does_not_double_write(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(100.0)})
        dev_y = FakeMotorDevice(0x82, {0x46: f32(300.0)})
        overrides = {
            "x": ((0x46, "controller_pos_loop_pid_param_kp", "float", 100.0),),
        }
        bus = make_test_bus({"x": dev_x, "y": dev_y}, overrides=overrides)

        bus.cmd_MOTOR_SYS_PARAM(
            FakeGcmd({"NUM": 1, "DATA": 1, "ID": 70, "PARAMS": 300, "PARAMS_TYPE": "float"})
        )
        bus.cmd_MOTOR_SYS_PARAM(
            FakeGcmd({"NUM": 1, "DATA": 1, "ID": 70, "PARAMS": 100, "PARAMS_TYPE": "float"})
        )
        self.assertEqual(len(dev_x.writes), 2)

        reads_before = len(dev_x.reads)
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 2}))
        self.assertEqual(len(dev_x.writes), 2)
        self.assertEqual(len(dev_x.reads), reads_before)

    def test_base_k2_without_x_kp_override_emits_zero_param_traffic_on_stall_mode(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(300.0)})
        dev_y = FakeMotorDevice(0x82, {0x46: f32(300.0)})
        bus = make_test_bus({"x": dev_x, "y": dev_y}, overrides={})

        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 1}))
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 2}))
        self.assertEqual(dev_x.reads, [])
        self.assertEqual(dev_x.writes, [])
        self.assertEqual(dev_x.applies, 0)

    def test_start_print_macro_has_self_healing_stall_and_x_kp_guard(self):
        for cfg_name in ("mainline_stage2.cfg", "mainline_stage2_k2plus.cfg"):
            text = (ROOT / "config" / cfg_name).read_text(encoding="utf-8")
            self.assertIn("printer.k2_motor_bus.x_kp_unrestored", text, cfg_name)


if __name__ == "__main__":
    unittest.main()
