"""Integration and unit tests for k2busd CPU0 background RS485 monitor/cache
and Klipper CPU1 single-RPC integration across k2_motor_bus, hark_safety, and
k2_cfs.

Works both directly in the repository checkout (k2-extras/ +
upstream/klipper/klippy/) and inside an assembled test tree (klippy/extras/).
"""

import importlib.util
import json
import os
import pathlib
import select
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
import types
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
EXTRAS_DIR = (
    (ROOT / "klippy" / "extras")
    if (ROOT / "klippy" / "extras").is_dir()
    else (ROOT / "k2-extras")
)
KLIPPY_DIR = (
    (ROOT / "klippy")
    if (ROOT / "klippy" / "klippy.py").is_file()
    else (ROOT / "upstream" / "klipper" / "klippy")
)

if str(KLIPPY_DIR) not in sys.path:
    sys.path.insert(0, str(KLIPPY_DIR))
sys.modules.setdefault("mcu", types.ModuleType("mcu"))


def _load_extra(name):
    if "extras" not in sys.modules:
        pkg = types.ModuleType("extras")
        pkg.__path__ = [str(EXTRAS_DIR)]
        sys.modules["extras"] = pkg
    mod_name = "extras." + name
    if mod_name in sys.modules:
        return sys.modules[mod_name]
    spec = importlib.util.spec_from_file_location(
        mod_name, EXTRAS_DIR / (name + ".py")
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


proto = _load_extra("k2_motor_proto")
mb = _load_extra("k2_motor_bus")
hark_safety = _load_extra("hark_safety")
k2_cfs = _load_extra("k2_cfs")


def _find_k2busd():
    candidates = [os.environ.get("K2BUSD_BIN")]
    candidates += [
        str(ROOT / "target" / kind / "k2busd") for kind in ("release", "debug")
    ]
    candidates += [
        str(ROOT / "k2busd" / "target" / kind / "k2busd")
        for kind in ("release", "debug")
    ]
    for path in candidates:
        if not path or not os.access(path, os.X_OK):
            continue
        try:
            out = subprocess.run(
                [path, "--version"], capture_output=True, timeout=5
            )
        except OSError:
            continue
        if out.returncode == 0 and out.stdout.startswith(b"k2busd"):
            return path
    return None


K2BUSD = _find_k2busd()


# --- Reactor & Klipper test doubles -----------------------------------------
class FakeMutex:
    def __init__(self):
        self.locked = False

    def test(self):
        return self.locked

    def __enter__(self):
        self.locked = True
        return self

    def __exit__(self, *args):
        self.locked = False
        return False


class Completion:
    def __init__(self, reactor):
        self.reactor = reactor
        self.done = False
        self.result = None

    def test(self):
        return self.done

    def complete(self, result):
        self.done = True
        self.result = result

    def wait(self, waketime=9999999999999999.0, waketime_result=None):
        self.reactor.run_until(self.test, waketime)
        return self.result if self.done else waketime_result


class EventReactor:
    NOW = 0.0
    NEVER = 9999999999999999.0

    def __init__(self):
        self.fds = {}
        self.callbacks = []
        self.timers = []

    def monotonic(self):
        return time.monotonic()

    def register_fd(self, fd, callback, write_callback=None):
        handle = types.SimpleNamespace(fd=fd, callback=callback)
        self.fds[fd] = handle
        return handle

    def unregister_fd(self, handle):
        self.fds.pop(handle.fd, None)

    def register_callback(self, cb, waketime=0.0):
        self.callbacks.append(cb)

    def register_timer(self, cb, waketime=0.0):
        h = types.SimpleNamespace(cb=cb, waketime=waketime)
        self.timers.append(h)
        return h

    def unregister_timer(self, handle):
        if handle in self.timers:
            self.timers.remove(handle)

    def mutex(self):
        return FakeMutex()

    def completion(self):
        return Completion(self)

    def pause(self, waketime):
        self.run_until(lambda: False, waketime)
        return self.monotonic()

    def run_until(self, done, waketime):
        while not done():
            now = self.monotonic()
            if now >= waketime:
                return
            ready = select.select(
                list(self.fds), [], [], min(waketime - now, 0.2)
            )[0]
            for fd in ready:
                handle = self.fds.get(fd)
                if handle is not None:
                    handle.callback(self.monotonic())


class CommandError(Exception):
    pass


class FakeGcmd:
    error = CommandError

    def __init__(self, params=None):
        self.params = dict(params or {})
        self.info = []
        self.raw = []

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_int(self, name, default=None, **kw):
        val = self.params.get(name, default)
        return None if val is None else int(val)

    def get_float(self, name, default=None, **kw):
        val = self.params.get(name, default)
        return None if val is None else float(val)

    def respond_info(self, msg):
        self.info.append(msg)

    def respond_raw(self, msg):
        self.raw.append(msg)


class FakeGcode:
    def __init__(self):
        self.info = []
        self.raw = []
        self.scripts = []

    def register_command(self, *args, **kwargs):
        pass

    def respond_info(self, msg):
        self.info.append(msg)

    def respond_raw(self, msg):
        self.raw.append(msg)

    def run_script(self, script):
        self.scripts.append(script)

    def run_script_from_command(self, script):
        self.scripts.append(script)


class FakeESend:
    """Simulated nozzle_mcu transparent_send bridge for extruder motor 'e'."""

    def __init__(self, addr=0x81):
        self.addr = addr
        self.error_code = 0
        self.warning_code = 0
        self.status = 0
        self.temp_c = 53.4
        self.pending = b""
        self.queries = 0

    def send(self, args):
        _oid, data, _timeout = args
        if not data:
            out, self.pending = self.pending, b""
            return {"read": out}
        self.queries += 1
        func = data[4]
        sub = data[5] if len(data) > 6 else 0
        if func == proto.FUNC_PROTECTION and sub == 0x0B:
            payload = (
                bytes((self.status, proto.FUNC_PROTECTION))
                + struct.pack("<II", self.error_code, self.warning_code)
            )
            self.pending = b""
            return {"read": proto.build_frame(self.addr, payload)}
        if func == proto.FUNC_PROTECTION and sub == 0x05:
            self.status = 0
            self.error_code = 0
            self.warning_code = 0
            return {"read": b""}
        if func == proto.FUNC_GET and sub == proto.GET_MCU_TEMP:
            payload = bytes((0x00, proto.FUNC_GET)) + struct.pack(
                "<f", self.temp_c
            )
            return {"read": proto.build_frame(self.addr, payload)}
        return {"read": b""}


class FakePrinter:
    def __init__(self, state="printing"):
        self.reactor = EventReactor()
        self.gcode = FakeGcode()
        self.shutdown = False
        self.state = state
        self.extruder_pos = 0.0
        self.objects = {
            "gcode": self.gcode,
            "print_stats": types.SimpleNamespace(
                get_status=lambda _t: {"state": self.state}
            ),
            "mcu": types.SimpleNamespace(
                estimated_print_time=lambda t: t
            ),
            "toolhead": types.SimpleNamespace(
                get_extruder=lambda: types.SimpleNamespace(
                    find_past_position=lambda _pt: self.extruder_pos
                )
            ),
            "pause_resume": types.SimpleNamespace(
                send_pause_command=lambda: None
            ),
        }

    def get_reactor(self):
        return self.reactor

    def is_shutdown(self):
        return self.shutdown

    def command_error(self, msg):
        return CommandError(msg)

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def add_object(self, name, obj):
        self.objects[name] = obj


def make_harness(sock_path, motors=(("x", 0x81), ("y", 0x82), ("z", 0x83), ("z1", 0x84)),
                 with_e=True, with_cfs=True, state="printing"):
    printer = FakePrinter(state=state)

    bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
    bus.printer = printer
    bus.reactor = printer.reactor
    bus.gcode = printer.gcode
    bus._xfer_lock = printer.reactor.mutex()
    bus._e_lock = printer.reactor.mutex()
    bus.serialport = "/dev/nonexistent-k2busd-monitor-test"
    bus.baud = 230400
    bus.ser = None
    bus.bus_socket = sock_path
    bus.busd = None
    bus.busd_mon = None
    bus._monitor_configured = False
    bus._monitor_wanted = False
    bus._cfs_suppressed_until = 0.0
    bus.init_motors = False
    bus.motors_ready = True
    bus.motors = {name: True for name, _ in motors}
    bus.bus_motors = tuple(motors)
    bus.stall_motors = tuple((n, a) for n, a in motors if n in ("x", "y"))
    bus.extruder_addrs = (0x81,)
    bus.extruder_addr = 0x81
    bus.e_oid = 1
    bus.e_mcu = object() if with_e else None
    bus.e_send = FakeESend(0x81) if with_e else None
    if with_e:
        bus.motors["e"] = True
    bus.cfs_addr = 1
    bus.cfs_detect = bool(with_cfs)
    bus.cfs_detected = True if with_cfs else False
    bus.cfs_found_uniid = bytes.fromhex("0102030405060708090a0b0c")
    bus.reply_check = "strict"
    bus.stall_mode_check = "warn"
    bus.homing_fault_check = "off"
    bus.temp_poll_interval = 15.0
    bus.temp_warn = 100.0
    bus.console_frames = False
    bus.bus_errors = {
        "crc": 0,
        "len": 0,
        "addr": 0,
        "func": 0,
        "retries": 0,
        "read_failures": 0,
    }
    bus._reject_logged = 0.0
    bus.temps = {}
    bus._temp_hot = set()
    bus.temp_sensors = {}
    for axis in [n for n, _ in motors] + (["e"] if with_e else []):
        sensor = mb.MotorMcuTempSensor("motor_%s_mcu" % axis)
        bus.temp_sensors[axis] = sensor
        printer.add_object("temperature_sensor motor_%s_mcu" % axis, sensor)
    bus.last_faults = {}
    bus.stall_armed = False
    bus.stall_changed = 0.0
    printer.add_object("k2_motor_bus", bus)

    safety = hark_safety.HarkSafety.__new__(hark_safety.HarkSafety)
    safety.printer = printer
    safety.reactor = printer.reactor
    safety.gcode = printer.gcode
    safety.bus = bus
    safety.poll_interval = 3.0
    safety.motor_fail_count = 2
    safety.start_grace = 0.0
    safety.fan_action = "pause"
    safety.xy_action = "cancel"
    safety.e_action = "pause"
    safety.e_addr = None
    safety.print_stats = printer.objects["print_stats"]
    safety.part_fan = None
    safety.hotend_fan = None
    safety.was_printing = True
    safety.watch_from = 0.0
    safety.homing = 0
    safety.homing_changed = -100.0
    safety.need_clear = False
    safety._fresh_clear = False
    safety._last_clear_time = None
    safety.tripped = False
    safety.fan_on_since = {}
    safety.fan_zero_since = {}
    safety.motor_bad = {}
    safety.motor_warned = {}
    safety.last = {"fans": {}, "motors": {}, "event": None}
    printer.add_object("hark_safety", safety)

    cfs = None
    if with_cfs:
        cfs = k2_cfs.K2CFS.__new__(k2_cfs.K2CFS)
        cfs.printer = printer
        cfs.gcode = printer.gcode
        cfs.bus = bus
        cfs.addr = 1
        cfs.fitted_mode = "auto"
        cfs.fitted = True
        cfs.reprobe_interval = 15.0
        cfs.reprobe_timer = None
        cfs.allow_actuation = True
        cfs.busy_retries = 1
        cfs.busy_retry_delay = 0.05
        cfs.console_frames = False
        cfs.env_poll_interval = 2.0
        cfs.print_poll_interval = 5.0
        cfs.last_actuation_time = -100.0
        cfs.env_poll_failures = 0
        cfs._busd_cfs_cfg = None
        cfs._busd_slot_event_seq = 0
        cfs.print_start_transaction = False
        cfs.clog_detection = False
        cfs.clog_extruder_length = 80.0
        cfs.clog_wheel_reset_length = 18.0
        cfs.clog_baseline = None
        cfs.stats_path = "/nonexistent/hark_cfs_stats.json"
        cfs.slot_stats = cfs._load_stats()
        cfs._save_stats = lambda: None
        cfs.status = {
            "fitted": True,
            "fitted_setting": "auto",
            "detected": True,
            "online": True,
            "feed_enabled": False,
            "feed_slot": None,
            "running_out": None,
            "runout_next": "",
            "runout_warning": "",
        }
        printer.add_object("k2_cfs", cfs)

    return printer, bus, safety, cfs


class MockRS485Bus:
    """Thread-safe simulated RS485 bus on a PTY master answering motor & CFS
    frames with realistic wire turnaround delay."""

    def __init__(self, master_fd, delay_s=0.004):
        self.master_fd = master_fd
        self.delay_s = delay_s
        self.lock = threading.Lock()
        self.stop_flag = False
        self.tx_frames = []
        self.motor_status = {0x81: 0, 0x82: 0, 0x83: 0, 0x84: 0}
        self.motor_errors = {0x81: 0, 0x82: 0, 0x83: 0, 0x84: 0}
        self.motor_warnings = {0x81: 0, 0x82: 0, 0x83: 0, 0x84: 0}
        self.motor_temps = {0x81: 42.5, 0x82: 44.0, 0x83: 39.2, 0x84: 40.1}
        self.cfs_online = True
        self.cfs_temp = 26
        self.cfs_humidity = 37
        self.cfs_box_state = 2
        self.cfs_active_mask = 0x01
        self.cfs_slots_mask = 0x0F
        self.cfs_wheel_mm = 120.0
        self.cfs_slot_event_queue = []
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_flag = True
        self.thread.join(1.0)

    def frame_count(self):
        with self.lock:
            return len(self.tx_frames)

    def frames_Copy(self):
        with self.lock:
            return list(self.tx_frames)

    def _loop(self):
        buf = b""
        while not self.stop_flag:
            if not select.select([self.master_fd], [], [], 0.02)[0]:
                continue
            try:
                chunk = os.read(self.master_fd, 256)
            except (BlockingIOError, OSError):
                continue
            if not chunk:
                continue
            buf += chunk
            while True:
                start = buf.find(b"\xf7")
                if start < 0:
                    buf = b""
                    break
                buf = buf[start:]
                if len(buf) < 3 or len(buf) < buf[2] + 3:
                    break
                total = buf[2] + 3
                frame, buf = buf[:total], buf[total:]
                if not proto.check_crc(frame):
                    continue
                reply = self._handle_frame(frame)
                if reply:
                    if self.delay_s > 0:
                        time.sleep(self.delay_s)
                    try:
                        os.write(self.master_fd, reply)
                    except OSError:
                        return

    def _handle_frame(self, frame):
        addr = frame[1]
        payload = frame[3:-1]
        with self.lock:
            self.tx_frames.append(frame)
            # Closed-loop motors 0x81..0x84
            if addr in self.motor_temps and len(payload) >= 2:
                func = payload[1]
                sub = payload[2] if len(payload) >= 3 else 0
                if func == proto.FUNC_PROTECTION and sub == 0x0B:
                    st = self.motor_status[addr]
                    err = self.motor_errors[addr]
                    warn = self.motor_warnings[addr]
                    body = bytes((st, proto.FUNC_PROTECTION)) + struct.pack(
                        "<II", err, warn
                    )
                    return proto.build_frame(addr, body)
                if func == proto.FUNC_PROTECTION and sub == 0x05:
                    self.motor_status[addr] = 0
                    self.motor_errors[addr] = 0
                    self.motor_warnings[addr] = 0
                    return None
                if func == proto.FUNC_GET and sub == proto.GET_MCU_TEMP:
                    body = bytes((0x00, proto.FUNC_GET)) + struct.pack(
                        "<f", self.motor_temps[addr]
                    )
                    return proto.build_frame(addr, body)
                if func == proto.FUNC_STALL_MODE:
                    return proto.build_frame(
                        addr, (0x00, proto.FUNC_STALL_MODE, sub)
                    )
                return proto.build_frame(addr, (0x00, func, sub))

            # CFS at addr 0x01
            if addr == 0x01 and self.cfs_online and len(payload) >= 2:
                if payload[:2] == b"\xff\x0a":
                    if self.cfs_slot_event_queue:
                        slots4 = self.cfs_slot_event_queue.pop(0)
                        return proto.build_frame(
                            0x01, bytes((0x30, 0x0A)) + bytes(slots4)
                        )
                    body = bytes(
                        (
                            0x00,
                            0x0A,
                            self.cfs_temp & 0xFF,
                            self.cfs_humidity & 0xFF,
                            0x00,
                            self.cfs_box_state & 0xFF,
                            self.cfs_active_mask & 0xFF,
                            self.cfs_active_mask & 0xFF,
                        )
                    )
                    return proto.build_frame(0x01, body)
                if payload[:2] == b"\x00\xa2":
                    uniid = bytes.fromhex("0102030405060708090a0b0c")
                    return proto.build_frame(
                        0x01, b"\x00\xa2\x01\x00" + uniid
                    )
                if payload[:3] == b"\xff\x08\x00":
                    return proto.build_frame(
                        0x01, bytes((0x00, 0x08, self.cfs_slots_mask))
                    )
                if payload[:3] == b"\xff\x0e\x01":
                    return proto.build_frame(
                        0x01,
                        b"\x00\x0e" + struct.pack(">f", self.cfs_wheel_mm),
                    )
                # Generic echo (e.g. 001008 or actuation ack 00 <opcode>)
                return proto.build_frame(0x01, bytes((0x00, payload[1])))
        return None


@unittest.skipUnless(K2BUSD, "host k2busd binary required")
class RealDaemonMonitorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.sock = os.path.join(self.tmp.name, "k2busd.sock")
        self.master, self.slave = os.openpty()
        tty.setraw(self.master)
        os.set_blocking(self.master, False)
        self.proc = subprocess.Popen(
            [
                K2BUSD,
                "--serial",
                os.ttyname(self.slave),
                "--socket",
                self.sock,
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        deadline = time.monotonic() + 3.0
        while not os.path.exists(self.sock) and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(os.path.exists(self.sock))
        self.rs485 = MockRS485Bus(self.master, delay_s=0.004)
        self.buses = []

    def tearDown(self):
        for bus in self.buses:
            bus._close()
        self.rs485.stop()
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
            try:
                self.proc.wait(3.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        os.close(self.master)
        os.close(self.slave)
        self.tmp.cleanup()

    def ctl(self, *args):
        out = subprocess.run(
            [K2BUSD, "ctl", "--socket", self.sock] + list(args),
            capture_output=True,
            timeout=5,
        )
        return out.returncode, json.loads(out.stdout)

    def _wait_cache_populated(self, bus, want_cfs=()):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            snap = bus.get_busd_monitor()
            if snap:
                motors_ok = all(
                    snap["motors"].get(m, {}).get("protection") is not None
                    and snap["motors"].get(m, {}).get("temp") is not None
                    for m, _ in bus.bus_motors
                )
                cfs_ok = all(
                    cmd in snap["cfs"].get("replies", {}) for cmd in want_cfs
                )
                if motors_ok and cfs_ok:
                    return snap
            time.sleep(0.015)
        self.fail("k2busd monitor cache did not populate within deadline")

    def test_1_background_polling_submillisecond_get_monitor_and_ctl(self):
        _printer, bus, _safety, _cfs = make_harness(self.sock)
        self.buses.append(bus)

        # Startup default: disabled, zero surprise RS485 frames
        rc, init_mon = self.ctl("monitor")
        self.assertEqual(rc, 0)
        self.assertFalse(init_mon["enabled"])
        self.assertEqual(self.rs485.frame_count(), 0)

        # Configure fast intervals & verify background thread populates cache
        ok = bus.configure_busd_monitor(
            enabled=True,
            fault_interval_ms=60,
            temp_interval_ms=90,
            cfs_addr=1,
            cfs_interval_ms=70,
            cfs_cmds=["ff0a", "001008", "00a2"],
        )
        self.assertTrue(ok)
        snap = self._wait_cache_populated(
            bus, want_cfs=("ff0a", "001008", "00a2")
        )
        self.assertGreaterEqual(snap["seq"], 11)
        self.assertAlmostEqual(
            snap["motors"]["x"]["temp"]["temp_c"], 42.5, places=2
        )
        self.assertIn("001008", snap["cfs"]["replies"])
        self.assertIn("00a2", snap["cfs"]["replies"])

        # Measure 30 consecutive get_monitor calls over Unix socket while
        # background polling is actively running on a 4 ms/frame RS485 bus.
        latencies_ms = []
        for _ in range(30):
            t0 = time.perf_counter()
            s = bus.get_busd_monitor()
            dt_ms = (time.perf_counter() - t0) * 1000.0
            self.assertIsNotNone(s)
            latencies_ms.append(dt_ms)
        avg_ms = sum(latencies_ms) / len(latencies_ms)
        p50_ms = sorted(latencies_ms)[len(latencies_ms) // 2]
        self.assertLess(
            avg_ms,
            1.0,
            f"expected <1 ms average get_monitor latency, got {avg_ms:.3f} ms",
        )
        self.assertLess(p50_ms, 1.0)

        # Verify `k2busd ctl monitor` CLI subcommand works live
        rc, cli_mon = self.ctl("monitor")
        self.assertEqual(rc, 0)
        self.assertTrue(cli_mon["enabled"])
        self.assertEqual(
            set(cli_mon["motors"].keys()), {"x", "y", "z", "z1"}
        )

    def test_2_quiet_mode_immediately_halts_background_tx_and_ttl_resumes(self):
        _printer, bus, _safety, _cfs = make_harness(self.sock)
        self.buses.append(bus)
        bus.configure_busd_monitor(
            enabled=True,
            fault_interval_ms=35,
            temp_interval_ms=45,
            cfs_interval_ms=40,
            cfs_cmds=["ff0a"],
        )
        self._wait_cache_populated(bus, want_cfs=("ff0a",))

        # Arm quiet mode via MOTOR_STALL_MODE DATA=1 -> background TX stops
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 1}))
        time.sleep(0.025)  # allow any single in-flight frame to drain
        quiet_baseline = self.rs485.frame_count()
        time.sleep(0.16)
        self.assertEqual(
            self.rs485.frame_count(),
            quiet_baseline,
            "background monitor MUST NEVER transmit while quiet mode is active",
        )

        # Disarm quiet mode via MOTOR_STALL_MODE DATA=2 -> polling resumes
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({"DATA": 2}))
        deadline = time.monotonic() + 1.5
        while (
            self.rs485.frame_count() <= quiet_baseline + 3
            and time.monotonic() < deadline
        ):
            time.sleep(0.015)
        self.assertGreater(self.rs485.frame_count(), quiet_baseline + 3)

        # Arm quiet with a short 80 ms TTL -> halts, then auto-resumes on expiry
        rc, q_ack = self.ctl("quiet", "on", "--ttl-ms", "80")
        self.assertEqual(rc, 0)
        self.assertTrue(q_ack["quiet"])
        time.sleep(0.02)
        c0 = self.rs485.frame_count()
        time.sleep(0.04)
        self.assertEqual(self.rs485.frame_count(), c0)
        # Wait past TTL expiry -> background polling resumes automatically
        time.sleep(0.14)
        self.assertGreater(self.rs485.frame_count(), c0)

    def test_3_klipper_single_rpc_per_tick_fault_trip_temps_and_cfs(self):
        printer, bus, safety, cfs = make_harness(
            self.sock, state="printing"
        )
        self.buses.append(bus)
        cfs.clog_detection = True
        cfs.status["feed_enabled"] = True
        cfs.status["feed_slot"] = "A"

        # Configure monitor as _start_up() does
        bus._start_up()
        self.assertTrue(bus._monitor_configured)

        # Speed up intervals so multi-cycle transitions complete quickly
        bus.configure_busd_monitor(
            fault_interval_ms=50,
            temp_interval_ms=60,
            cfs_interval_ms=55,
            cfs_cmds=["ff0a", "ff0800", "ff0e01"],
        )
        self._wait_cache_populated(
            bus, want_cfs=("ff0a", "ff0800", "ff0e01")
        )

        # Wrap BusdClient.request to count exact Unix-socket RPCs per tick!
        rpc_ops = []
        orig_request = bus.busd.request

        def traced_request(msg, timeout):
            rpc_ops.append(msg.get("op"))
            return orig_request(msg, timeout)

        bus.busd.request = traced_request

        # 1. hark_safety._check_motors: 1 get_monitor socket call + 1 e_send!
        rpc_ops.clear()
        e_before = bus.e_send.queries
        now = printer.reactor.monotonic()
        safety._check_motors(now)
        self.assertEqual(rpc_ops, ["get_monitor"])
        self.assertEqual(bus.e_send.queries - e_before, 1)
        self.assertFalse(safety.tripped)
        for m in ("x", "y", "z", "z1", "e"):
            self.assertEqual(safety.last["motors"][m]["summary"], "ok")

        # 2. k2_motor_bus._poll_temps: 1 get_monitor socket call updates all
        #    4 RS485 MotorMcuTempSensors + extruder 'e'!
        rpc_ops.clear()
        e_before = bus.e_send.queries
        bus._poll_temps(printer.reactor.monotonic())
        self.assertEqual(rpc_ops, ["get_monitor"])
        self.assertEqual(bus.e_send.queries - e_before, 1)
        self.assertAlmostEqual(
            bus.temp_sensors["x"].get_temp(0.0)[0], 42.5, places=1
        )
        self.assertAlmostEqual(
            bus.temp_sensors["y"].get_temp(0.0)[0], 44.0, places=1
        )
        self.assertAlmostEqual(
            bus.temp_sensors["z"].get_temp(0.0)[0], 39.2, places=1
        )
        self.assertAlmostEqual(
            bus.temp_sensors["z1"].get_temp(0.0)[0], 40.1, places=1
        )
        self.assertAlmostEqual(
            bus.temp_sensors["e"].get_temp(0.0)[0], 53.4, places=1
        )

        # 3. k2_cfs._env_poll (printing + feed_enabled + clog_detection):
        #    1 single get_monitor socket call serves MEASURING, FILAMENT_SENSOR
        #    and MEASURING_WHEEL with ZERO synchronous xfer calls!
        # Sync _busd_cfs_cfg to match our test interval so _env_poll doesn't
        # re-send configure_monitor until state actually changes.
        cfs._busd_cfs_cfg = (1, 5000, ("ff0a", "ff0800", "ff0e01"))
        cfs.print_poll_interval = 5.0
        with self.rs485.lock:
            self.rs485.cfs_slot_event_queue.append([1, 0, 0, 0])  # A inserted
        time.sleep(0.15)

        rpc_ops.clear()
        cfs._env_poll(printer.reactor.monotonic())
        self.assertEqual(rpc_ops, ["get_monitor"])
        self.assertEqual(cfs.status["temperature"], 26)
        self.assertEqual(cfs.status["humidity"], 37)
        self.assertEqual(cfs.status["active_slot"], "A")
        self.assertEqual(cfs.status["slots_loaded"], [True, True, True, True])
        self.assertEqual(cfs.status["wheel_mm"], 120.0)
        self.assertEqual(cfs.status.get("last_slot_event"), "A inserted")

        # Transition printing -> standby updates CFS interval via configure_monitor
        printer.state = "standby"
        rpc_ops.clear()
        cfs._env_poll(printer.reactor.monotonic())
        self.assertIn("configure_monitor", rpc_ops)
        self.assertEqual(cfs._busd_cfs_cfg, (1, 2000, ("ff0a",)))

        # CFS actuation (_run_actuation) suppresses background polls
        rpc_ops.clear()
        cfs._run_actuation("SET_BOX_MODE IDLE", [0xFF, 0x04, 0x00, 0x01])
        self.assertIn("configure_monitor", rpc_ops)
        mon_during_grace = bus.get_busd_monitor()
        self.assertTrue(mon_during_grace["cfs_grace_active"])
        # Clear grace window so we can test motor fault tripping right away
        bus.update_busd_monitor(cfs_suppress_ms=0, cfs_grace_ms=0)

        # 4. Simulate motor Z1 position tracking fault (bit 8 = 0x0100) on wire
        printer.state = "printing"
        with self.rs485.lock:
            self.rs485.motor_status[0x84] = 0x02
            self.rs485.motor_errors[0x84] = 1 << 8
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            s = bus.get_busd_monitor()
            if s["motors"]["z1"]["protection"]["has_error"]:
                break
            time.sleep(0.015)

        rpc_ops.clear()
        safety._check_motors(printer.reactor.monotonic())
        self.assertEqual(rpc_ops, ["get_monitor"])
        self.assertFalse(safety.tripped)  # fail_count is 2 (1/2)

        rpc_ops.clear()
        safety._check_motors(printer.reactor.monotonic())
        self.assertEqual(rpc_ops, ["get_monitor"])
        self.assertTrue(safety.tripped)  # 2/2 -> cancelled!
        self.assertIn("Z1 motor reports excessive position tracking error", safety.last["event"])
        self.assertEqual(
            printer.gcode.scripts[-1], "CANCEL_PRINT SAFE=1\nTURN_OFF_HEATERS"
        )

    def test_4_fresh_clear_invalidates_stale_faults_and_cfs_unplug_zero_wait(self):
        printer, bus, safety, cfs = make_harness(
            self.sock, state="printing"
        )
        self.buses.append(bus)
        bus.temp_warn = 90.0
        bus.configure_busd_monitor(
            enabled=True,
            fault_interval_ms=45,
            temp_interval_ms=55,
            cfs_interval_ms=45,
            cfs_cmds=["ff0a"],
        )
        self._wait_cache_populated(bus, want_cfs=("ff0a",))

        # 1. Latch a motor X error + motor Y hot temp in k2busd's cache
        with self.rs485.lock:
            self.rs485.motor_status[0x81] = 0x02
            self.rs485.motor_errors[0x81] = 1 << 2  # peak overcurrent
            self.rs485.motor_temps[0x82] = 96.2
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            s = bus.get_busd_monitor()
            if (
                s["motors"]["x"]["protection"]["has_error"]
                and s["motors"]["y"]["temp"]["temp_c"] > 95.0
            ):
                break
            time.sleep(0.015)

        # Overheat warning triggers via cached _poll_temps, then clears on cool
        bus._poll_temps(printer.reactor.monotonic())
        self.assertTrue(
            any("Motor Y controller MCU at 96 C" in m for m in printer.gcode.raw)
        )

        # Print-start _clear_motor_errors sends CLEAR_ERRORS (00 0c 05) which
        # clears the simulated motor AND invalidates k2busd's cached fault so
        # an immediate _check_motors never false-trips on pre-clear cache!
        safety.motor_fail_count = 1
        safety._clear_motor_errors()
        safety._check_motors(printer.reactor.monotonic())
        self.assertFalse(safety.tripped)

        # 2. Unplug CFS while idle (cfs_fitted: auto): consecutive_failures
        #    increments in k2busd on CPU0 so CPU1 _env_poll detects disconnect
        #    in <2 ms per tick without blocking on RS485 timeouts!
        printer.state = "standby"
        cfs._busd_cfs_cfg = (1, 45, ("ff0a",))
        cfs.env_poll_interval = 0.045
        with self.rs485.lock:
            self.rs485.cfs_online = False
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            s = bus.get_busd_monitor()
            if s["cfs"]["consecutive_failures"] >= 1:
                break
            time.sleep(0.02)

        for _ in range(3):
            t0 = time.perf_counter()
            cfs._env_poll(printer.reactor.monotonic())
            dt_ms = (time.perf_counter() - t0) * 1000.0
            self.assertLess(
                dt_ms,
                15.0,
                f"_env_poll blocked for {dt_ms:.2f} ms on unplugged CFS",
            )
        self.assertFalse(cfs.status["online"])
        self.assertFalse(cfs.fitted)


class FallbackCompatibilityTest(unittest.TestCase):
    def test_falls_back_cleanly_when_k2busd_unavailable_or_cache_disabled(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        missing_sock = os.path.join(tmp.name, "missing.sock")
        printer, bus, safety, cfs = make_harness(
            missing_sock, motors=(("x", 0x81), ("y", 0x82)), with_e=False
        )

        # Inject a fake direct serial responder for x, y, and CFS
        healthy_x = proto.build_frame(0x81, [0x00, 0x0C] + [0] * 8)
        faulted_y = proto.build_frame(
            0x82, [0x02, 0x0C, 0x00, 0x01, 0, 0, 0, 0, 0, 0]
        )
        temp_x = proto.build_frame(
            0x81, b"\x00\x08" + struct.pack("<f", 49.0)
        )
        temp_y = proto.build_frame(
            0x82, b"\x00\x08" + struct.pack("<f", 51.0)
        )
        cfs_meas = proto.build_frame(
            0x01, [0x00, 0x0A, 24, 45, 0x00, 0x00, 0x02, 0x02]
        )

        class ScriptedSerial:
            def __init__(self, replies):
                self.replies = list(replies)
                self.pending = b""
                self.timeout = 0

            def reset_input_buffer(self):
                self.pending = b""

            def write(self, _data):
                self.pending = self.replies.pop(0) if self.replies else b""

            def flush(self):
                pass

            def read(self, _n):
                out, self.pending = self.pending, b""
                return out

            def close(self):
                pass

        bus.ser = ScriptedSerial(
            [healthy_x, faulted_y, healthy_x, faulted_y, temp_x, temp_y, cfs_meas]
        )

        # Safety watch falls back to query_protection and trips after 2 faults
        safety._check_motors(10.0)
        self.assertFalse(safety.tripped)
        safety._check_motors(13.0)
        self.assertTrue(safety.tripped)
        self.assertIn("Y motor", safety.last["event"])

        # _poll_temps falls back to read_temps()
        bus._poll_temps(20.0)
        self.assertAlmostEqual(bus.temp_sensors["x"].temperature, 49.0)
        self.assertAlmostEqual(bus.temp_sensors["y"].temperature, 51.0)

        # k2_cfs._env_poll falls back to _measuring()
        printer.state = "standby"
        cfs._env_poll(30.0)
        self.assertEqual(cfs.status["temperature"], 24)
        self.assertEqual(cfs.status["humidity"], 45)
        self.assertEqual(cfs.status["active_slot"], "B")


if __name__ == "__main__":
    unittest.main()
