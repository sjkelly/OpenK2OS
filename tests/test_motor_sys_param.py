# Offline unit tests for D5: RAM-only motor system parameter overrides (0x06),
# MOTOR_SYS_PARAM / MOTOR_PARAM_STATUS commands, safety blocklist, and K2 Plus
# stock 1.1.8.0 motor tuning defaults.
import configparser
import pathlib
import struct
import sys
import types
import unittest

ROOT = pathlib.Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / "klippy"))
sys.modules.setdefault("mcu", types.ModuleType("mcu"))

from extras import k2_motor_bus as mb  # noqa: E402
from extras import k2_motor_proto as proto  # noqa: E402


class FakeGcmdError(Exception):
    pass


class FakeGcmd:
    error = FakeGcmdError

    def __init__(self, params=None):
        self.params = {k.upper(): str(v) for k, v in (params or {}).items()}
        self.info = []
        self.raw = []

    def get(self, name, default=None):
        return self.params.get(name.upper(), default)

    def get_int(self, name, default=None, minval=None, maxval=None):
        raw = self.params.get(name.upper())
        if raw is None:
            return default
        val = int(raw, 0)
        if minval is not None and val < minval:
            raise FakeGcmdError("%s below %s" % (name, minval))
        if maxval is not None and val > maxval:
            raise FakeGcmdError("%s above %s" % (name, maxval))
        return val

    def respond_info(self, msg):
        self.info.append(msg)

    def respond_raw(self, msg):
        self.raw.append(msg)


class FakeConfig:
    def __init__(self, items):
        self.items = {k.lower(): v for k, v in items.items()}

    def get(self, name, default=None):
        return self.items.get(name.lower(), default)

    def getfloat(self, name, default=None):
        v = self.items.get(name.lower())
        return default if v is None else float(v)

    def getint(self, name, default=None):
        v = self.items.get(name.lower())
        return default if v is None else int(v)

    def error(self, msg):
        return ValueError(msg)


class FakeMotorDevice:
    """In-memory RAM parameter table for one simulated motor controller."""

    def __init__(self, addr, values=None, unreadable=(),
                 reject_write=(), drop_apply=False, ignore_writes=()):
        self.addr = addr
        self.ram = dict(values or {})
        self.staged = dict(self.ram)
        self.unreadable = set(unreadable)
        self.reject_write = set(reject_write)
        self.drop_apply = drop_apply
        self.ignore_writes = set(ignore_writes)
        self.reads = []
        self.writes = []
        self.applies = 0

    def handle(self, payload):
        payload = bytes(payload)
        if len(payload) < 3 or payload[1] != proto.FUNC_SYS_PARAM:
            return b''
        sub = payload[2]
        if sub == proto.SYS_PARAM_READ:
            pid = payload[3]
            self.reads.append(pid)
            if pid in self.unreadable:
                return proto.build_frame(
                    self.addr, (0x00, proto.FUNC_SYS_PARAM,
                                proto.SYS_PARAM_UNREADABLE))
            if pid not in self.ram:
                return b''
            raw = self.ram[pid]
            return proto.build_frame(
                self.addr, bytes((0x00, proto.FUNC_SYS_PARAM)) + raw)
        if sub == proto.SYS_PARAM_WRITE:
            pid = payload[3]
            raw = payload[4:]
            self.writes.append((pid, raw))
            if pid in self.reject_write:
                return proto.build_frame(
                    self.addr, (0x00, proto.FUNC_SYS_PARAM,
                                proto.SYS_PARAM_UNREADABLE))
            if pid not in self.ignore_writes:
                self.staged[pid] = raw
            return proto.build_frame(
                self.addr, bytes((0x00, proto.FUNC_SYS_PARAM)) + raw)
        if sub == proto.SYS_PARAM_APPLY:
            self.applies += 1
            self.ram.update(self.staged)
            if self.drop_apply:
                return b''
            return proto.build_frame(
                self.addr, (0x00, proto.FUNC_SYS_PARAM, 0x01))
        return b''


def make_bus(devices, overrides=None, e_device=None):
    bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
    bus.bus_motors = tuple((n, d.addr) for n, d in devices.items())
    bus.extruder_addr = e_device.addr if e_device is not None else 0x81
    bus.e_send = object() if e_device is not None else None
    bus.e_mcu = object() if e_device is not None else None
    bus.param_overrides = overrides or {}
    bus.param_override_warnings = []
    bus.param_overrides_applied = {}
    bus.calibration_warnings = []
    by_addr = {d.addr: d for d in devices.values()}

    def xfer(addr, payload, **kw):
        dev = by_addr.get(addr)
        resp = dev.handle(payload) if dev is not None else b''
        return proto.build_frame(addr, payload), resp

    def e_xfer(addr, payload, **kw):
        resp = (e_device.handle(payload)
                if e_device is not None and addr == e_device.addr else b'')
        return proto.build_frame(addr, payload), resp

    bus.xfer = xfer
    bus.e_xfer = e_xfer
    return bus


def f32(val):
    return struct.pack('<f', float(val))


def i16(val):
    return struct.pack('<h', int(val))


def u16(val):
    return struct.pack('<H', int(val))


class MotorSysParamProtoTest(unittest.TestCase):
    def test_encode_decode_types(self):
        for vtype, val in (
            ('float', 0.1),
            ('float', 300.0),
            ('int16_t', -1),
            ('int16_t', 1),
            ('uint16_t', 16),
            ('int32_t', -42),
            ('uint32_t', 123456),
        ):
            raw = proto.encode_param_value(val, vtype)
            decoded = proto.decode_param_value(raw, vtype)
            self.assertTrue(
                proto.param_values_match(decoded, val, vtype),
                "%s %r -> %r" % (vtype, val, decoded))

    def test_wire_bytes_match_stock(self):
        self.assertEqual(
            proto.build_sys_param_write(70, 300.0, 'float'),
            bytes.fromhex("00 06 01 46 00 00 96 43"))
        self.assertEqual(
            proto.build_sys_param_write(70, 100.0, 'float'),
            bytes.fromhex("00 06 01 46 00 00 c8 42"))
        self.assertEqual(
            proto.build_sys_param_read(0xbc),
            (0x00, 0x06, 0x02, 0xbc))

    def test_blocked_write_ids_rejected(self):
        for pid in (0x09, 0x0a, 0x19, 0x5e, 0x6e):
            vtype = proto.SYS_PARAMS_BY_ID[pid][1]
            with self.assertRaises(ValueError):
                proto.build_sys_param_write(pid, 1, vtype)

    def test_unreadable_and_bad_values_rejected(self):
        with self.assertRaises(ValueError):
            proto.decode_param_value(b'\xaf', 'float')
        with self.assertRaises(ValueError):
            proto.decode_param_value(b'\x00\x01', 'float')
        with self.assertRaises(ValueError):
            proto.encode_param_value(float('nan'), 'float')
        with self.assertRaises(ValueError):
            proto.encode_param_value(float('inf'), 'float')
        with self.assertRaises(ValueError):
            proto.encode_param_value(-1, 'uint16_t')
        with self.assertRaises(ValueError):
            proto.encode_param_value(70000, 'uint16_t')

    def test_lookup_case_insensitive_and_by_id(self):
        name, pid, vtype = proto.lookup_sys_param('param_stall_cur_a')
        self.assertEqual((name, pid, vtype), ('param_stall_cur_A', 0x0d, 'float'))
        name2, pid2, vtype2 = proto.lookup_sys_param(0xbc)
        self.assertEqual((name2, pid2, vtype2),
                         ('protection_param_prt_track_err_time', 0xbc, 'float'))


class MotorSysParamBusTest(unittest.TestCase):
    def test_parse_param_overrides_accepts_safe_and_blocks_unsafe(self):
        bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
        bus.bus_motors = (('x', 0x81), ('y', 0x82), ('z', 0x83), ('z1', 0x84))
        bus.e_mcu = object()
        cfg = FakeConfig({
            'x_controller_pos_loop_pid_param_kp': 100,
            'x_protection_param_prt_track_err_time': 0.1,
            'z_controller_spd_loop_pid_param_kp': 0.035,
            'z_controller_spd_loop_pid_param_ki': 2.0,
            'e_protection_param_prt_track_err_time': 1.0,
        })
        ov = bus._parse_param_overrides(cfg)
        self.assertEqual(
            ov['x'],
            ((0x46, 'controller_pos_loop_pid_param_kp', 'float', 100.0),
             (0xbc, 'protection_param_prt_track_err_time', 'float', 0.1)))
        self.assertEqual(
            ov['z'],
            ((0x56, 'controller_spd_loop_pid_param_kp', 'float', 0.035),
             (0x57, 'controller_spd_loop_pid_param_ki', 'float', 2.0)))
        self.assertIn('e', ov)

        for bad_key in (
            'x_param_elec_offset',
            'x_param_phase_order_invert',
            'x_param_elec_offset_err_deg',
            'x_controller_spd_loop_pid_fal_param_en',
            'y_controller_cur_loop_pid_fal_param_en',
        ):
            with self.assertRaises(ValueError):
                bus._parse_param_overrides(FakeConfig({bad_key: 1}))

    def test_apply_overrides_skips_matching_and_batches_apply(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(300.0), 0xbc: f32(0.01)})
        dev_y = FakeMotorDevice(0x82, {0xbc: f32(0.1)})
        overrides = {
            'x': ((0x46, 'controller_pos_loop_pid_param_kp', 'float', 100.0),
                  (0xbc, 'protection_param_prt_track_err_time', 'float', 0.1)),
            'y': ((0xbc, 'protection_param_prt_track_err_time', 'float', 0.1),),
        }
        bus = make_bus({'x': dev_x, 'y': dev_y}, overrides=overrides)

        actions_x = bus._apply_param_overrides('x')
        self.assertEqual(bus.param_override_warnings, [])
        self.assertEqual([a['op'] for a in actions_x], ['write', 'write'])
        self.assertEqual(len(dev_x.writes), 2)
        self.assertEqual(dev_x.applies, 1)
        self.assertTrue(proto.param_values_match(
            proto.decode_param_value(dev_x.ram[0x46], 'float'), 100.0))
        self.assertTrue(proto.param_values_match(
            proto.decode_param_value(dev_x.ram[0xbc], 'float'), 0.1))

        # Already matching: read-only, zero writes, zero applies
        actions_y = bus._apply_param_overrides('y')
        self.assertEqual([a['op'] for a in actions_y], ['unchanged'])
        self.assertEqual(dev_y.writes, [])
        self.assertEqual(dev_y.applies, 0)

    def test_apply_overrides_warns_on_verify_mismatch_or_failure(self):
        dev_z = FakeMotorDevice(
            0x83, {0x46: f32(300.0), 0xbc: f32(0.01)},
            ignore_writes=(0x46,), reject_write=(0xbc,))
        overrides = {
            'z': ((0x46, 'controller_pos_loop_pid_param_kp', 'float', 100.0),
                  (0xbc, 'protection_param_prt_track_err_time', 'float', 0.1)),
        }
        bus = make_bus({'z': dev_z}, overrides=overrides)
        actions = bus._apply_param_overrides('z')
        ops = {a['pid']: a['op'] for a in actions}
        self.assertEqual(ops[0x46], 'verify_mismatch')
        self.assertEqual(ops[0xbc], 'write_error')
        self.assertEqual(len(bus.param_override_warnings), 2)

    def test_apply_overrides_on_extruder_bus(self):
        dev_x = FakeMotorDevice(0x81, {})
        dev_e = FakeMotorDevice(0x81, {0xbc: f32(1.0)})
        overrides = {
            'e': ((0xbc, 'protection_param_prt_track_err_time', 'float', 0.1),),
        }
        bus = make_bus({'x': dev_x}, overrides=overrides, e_device=dev_e)
        actions = bus._apply_param_overrides('e')
        self.assertEqual([a['op'] for a in actions], ['write'])
        self.assertEqual(dev_e.applies, 1)
        self.assertEqual(bus.param_override_warnings, [])

    def test_read_params_decodes_int16_0x0a(self):
        dev_x = FakeMotorDevice(0x81, {
            0x09: f32(296.36),
            0x0a: i16(1),
            0x19: f32(0.15),
            0x46: f32(300.0),
        })
        bus = make_bus({'x': dev_x})
        with self.assertLogs(level='INFO') as cm:
            bus._read_params('x', 0x81)
        joined = "\n".join(cm.output)
        self.assertIn("0a=1 ", joined)
        self.assertIn("09=296.36", joined)
        self.assertEqual(bus.calibration_warnings, [])

    def test_gcode_motor_sys_param_stock_and_friendly(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(100.0), 0xbc: f32(0.1)})
        dev_z = FakeMotorDevice(0x83, {0x56: f32(0.028)})
        bus = make_bus({'x': dev_x, 'z': dev_z})

        # Exact stock 1.1.8.0 homing syntax
        g1 = FakeGcmd({'NUM': 1, 'DATA': 1, 'ID': 70, 'PARAMS': 300,
                       'PARAMS_TYPE': 'float'})
        bus.cmd_MOTOR_SYS_PARAM(g1)
        self.assertEqual(dev_x.applies, 1)
        self.assertEqual(proto.decode_param_value(dev_x.ram[0x46], 'float'),
                         300.0)
        self.assertIn("RAM applied & verified", g1.info[-1])

        # Read back with friendly syntax
        g2 = FakeGcmd({'MOTOR': 'x', 'PARAM': 'controller_pos_loop_pid_param_kp'})
        bus.cmd_MOTOR_SYS_PARAM(g2)
        self.assertIn("= 300", g2.info[-1])

        # Write Z speed Kp by PARAM name
        g3 = FakeGcmd({'MOTOR': 'z', 'DATA': 1,
                       'PARAM': 'controller_spd_loop_pid_param_kp',
                       'VALUE': 0.035})
        bus.cmd_MOTOR_SYS_PARAM(g3)
        self.assertTrue(proto.param_values_match(
            proto.decode_param_value(dev_z.ram[0x56], 'float'), 0.035))

        # Blocked IDs must fail without writing to the bus
        writes_before = len(dev_x.writes)
        for bad in (
            {'NUM': 1, 'DATA': 1, 'ID': 9, 'PARAMS': 0},
            {'NUM': 1, 'DATA': 1, 'ID': 0x5e, 'PARAMS': 1,
             'PARAMS_TYPE': 'uint16_t'},
            {'MOTOR': 'x', 'DATA': 1,
             'PARAM': 'controller_cur_loop_pid_fal_param_en', 'VALUE': 1},
        ):
            with self.assertRaises(FakeGcmdError):
                bus.cmd_MOTOR_SYS_PARAM(FakeGcmd(bad))
        self.assertEqual(len(dev_x.writes), writes_before)

    def test_gcode_motor_param_status(self):
        dev_x = FakeMotorDevice(0x81, {0x46: f32(100.0), 0xbc: f32(0.01)})
        overrides = {
            'x': ((0x46, 'controller_pos_loop_pid_param_kp', 'float', 100.0),
                  (0xbc, 'protection_param_prt_track_err_time', 'float', 0.1)),
        }
        bus = make_bus({'x': dev_x}, overrides=overrides)
        g = FakeGcmd()
        bus.cmd_MOTOR_PARAM_STATUS(g)
        self.assertIn("1 ok, 1 mismatch, 0 error", g.info[-1])
        self.assertIn("0x46): OK", g.info[-1])
        self.assertIn("0xbc): MISMATCH", g.info[-1])


class K2PlusStockMotorConfigTest(unittest.TestCase):
    def test_k2plus_cfg_has_full_stock_1180_motor_overrides_and_toggle(self):
        cfg_path = ROOT / "config" / "mainline_stage2_k2plus.cfg"
        text = cfg_path.read_text()
        cp = configparser.RawConfigParser(strict=False, inline_comment_prefixes=('#', ';'))
        cp.read_string(text)
        mb_sec = cp['k2_motor_bus']
        expected = {
            'x_controller_pos_loop_pid_param_kp': '100',
            'x_protection_param_prt_track_err_time': '0.1',
            'y_protection_param_prt_track_err_time': '0.1',
            'z_controller_pos_loop_pid_param_kp': '100',
            'z_controller_spd_loop_pid_param_kp': '0.035',
            'z_controller_spd_loop_pid_param_ki': '2.0',
            'z_protection_param_prt_track_err_time': '0.1',
            'z1_controller_pos_loop_pid_param_kp': '100',
            'z1_controller_spd_loop_pid_param_kp': '0.035',
            'z1_controller_spd_loop_pid_param_ki': '2.0',
            'z1_protection_param_prt_track_err_time': '0.1',
        }
        for key, val in expected.items():
            self.assertEqual(mb_sec.get(key), val, key)
        # Motor y (0x82) keeps factory pos_loop Kp=300 (never lowered)
        self.assertNotIn('y_controller_pos_loop_pid_param_kp', mb_sec)
        # Never enable FAL in config
        self.assertNotIn('x_controller_spd_loop_pid_fal_param_en', mb_sec)
        self.assertNotIn('y_controller_spd_loop_pid_fal_param_en', mb_sec)

        # homing_override bumps ID=70 to 300 before stall mode and restores after
        homing = cp['homing_override']['gcode']
        i_bump = homing.index("MOTOR_SYS_PARAM NUM=1 DATA=1 ID=70 PARAMS=300")
        i_stall_first = homing.index("MOTOR_STALL_MODE DATA=1")
        i_stall_last = homing.rindex("MOTOR_STALL_MODE DATA=2")
        i_restore = homing.index("MOTOR_SYS_PARAM NUM=1 DATA=1 ID=70 PARAMS={x_kp}")
        self.assertLess(i_bump, i_stall_first)
        self.assertLess(i_stall_last, i_restore)
        self.assertEqual(mb_sec.get('mcu_temperature_sensors'),
                         'x, y, z, z1, e')
        self.assertEqual(mb_sec.get('temp_poll_interval'), '15')


class MotorTempSensorsAndExtruderCheckTest(unittest.TestCase):
    def test_motor_mcu_temp_sensor_tracks_min_max(self):
        s = mb.MotorMcuTempSensor('motor_x_mcu')
        s.note(48.2)
        s.note(52.7)
        s.note(49.1)
        st = s.get_status(0.)
        self.assertEqual(st['temperature'], 49.1)
        self.assertEqual(st['measured_min_temp'], 48.2)
        self.assertEqual(st['measured_max_temp'], 52.7)
        self.assertEqual(s.get_temp(0.), (49.1, 0.))

    def test_parse_temp_sensors_validates_axes(self):
        bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
        bus.bus_motors = (('x', 0x81), ('y', 0x82))
        bus.e_mcu = object()
        self.assertEqual(
            bus._parse_temp_sensors(FakeConfig({'mcu_temperature_sensors': 'none'})),
            ())
        self.assertEqual(
            bus._parse_temp_sensors(FakeConfig({'mcu_temperature_sensors': 'x, y, e'})),
            ('x', 'y', 'e'))
        with self.assertRaises(ValueError):
            bus._parse_temp_sensors(FakeConfig({'mcu_temperature_sensors': 'x, z'}))

    def test_bus_quiet_defers_while_stall_armed(self):
        bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
        bus.stall_armed = True
        bus._xfer_lock = types.SimpleNamespace(test=lambda: False)
        bus._e_lock = types.SimpleNamespace(test=lambda: False)
        bus.printer = types.SimpleNamespace(lookup_object=lambda n, d=None: None)
        self.assertFalse(bus._bus_quiet(100.))
        bus.stall_armed = False
        self.assertTrue(bus._bus_quiet(100.))

    def test_poll_temps_stops_on_shutdown(self):
        bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
        bus.motors_ready = True
        bus.temp_poll_interval = 15.
        bus.reactor = types.SimpleNamespace(NEVER=9999999999999999.)
        bus.printer = types.SimpleNamespace(is_shutdown=lambda: True)
        called = []
        bus.read_temps = lambda: called.append(True)
        self.assertEqual(bus._poll_temps(100.), bus.reactor.NEVER)
        self.assertEqual(called, [])

    def test_extruder_bus_default_diagnostic(self):
        # Healthy extruder params (R=2.0, Ke=0.0463): no warning
        dev_x = FakeMotorDevice(0x81, {})
        dev_e_ok = FakeMotorDevice(0x81, {0x29: f32(2.0), 0x2b: f32(0.0463)})
        bus_ok = make_bus({'x': dev_x}, e_device=dev_e_ok)
        bus_ok._check_extruder_build_defaults()
        self.assertEqual(bus_ok.calibration_warnings, [])

        # Extruder holding bus-motor defaults (R=0.78, Ke=0.098676): warns read-only
        dev_e_bad = FakeMotorDevice(0x81, {0x29: f32(0.78), 0x2b: f32(0.098676)})
        bus_bad = make_bus({'x': dev_x}, e_device=dev_e_bad)
        bus_bad._check_extruder_build_defaults()
        self.assertEqual(len(bus_bad.calibration_warnings), 1)
        self.assertIn("bus-motor defaults", bus_bad.calibration_warnings[0])
        self.assertEqual(dev_e_bad.writes, [])


class MotorCalibrateTest(unittest.TestCase):
    def _make_cal_bus(self, state='standby', filament_detected=False,
                      offset_reply=None, encoder_chunks=None):
        bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
        bus.bus_motors = (('x', 0x81), ('y', 0x82), ('z', 0x83), ('z1', 0x84))
        bus.extruder_addr = 0x81
        bus.e_oid = 1
        bus.motor_off_called = 0
        bus.reactor = types.SimpleNamespace(
            now=0.0,
            monotonic=lambda: bus.reactor.now,
            pause=lambda t: setattr(bus.reactor, 'now', t),
        )
        class _NullLock:
            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        bus._e_lock = _NullLock()

        class FakeESend:
            def __init__(self, chunks):
                self.chunks = list(chunks)
                self.sent = []

            def send(self, args):
                self.sent.append(args)
                if args[1] == b'' and args[2] == 2:
                    return {'read': b''}
                return {'read': self.chunks.pop(0) if self.chunks else b''}

        bus.e_send = FakeESend(encoder_chunks or [])

        def motor_off():
            bus.motor_off_called += 1

        objs = {
            'print_stats': types.SimpleNamespace(
                get_status=lambda _t: {'state': state}),
            'filament_switch_sensor filament_sensor': types.SimpleNamespace(
                get_status=lambda _t: {'filament_detected': filament_detected}),
            'stepper_enable': types.SimpleNamespace(motor_off=motor_off),
        }
        bus.printer = types.SimpleNamespace(
            lookup_object=lambda name, default=None: objs.get(name, default))

        sent_main = []
        bus.sent_main = sent_main

        def xfer(addr, payload, **kw):
            payload = bytes(payload)
            sent_main.append((addr, payload))
            if payload[:3] == bytes((0x00, 0x06, 0x02)):
                val = 200.0 if payload[3] == 0x09 else 0.15
                return b'', proto.build_frame(
                    addr, bytes((0x00, 0x06)) + f32(val))
            if payload[:2] == bytes((0x00, proto.FUNC_ELEC_OFFSET_CALIBRATE)):
                rep = (offset_reply if offset_reply is not None
                       else bytes((0x01,)) + struct.pack('<ff', 0.12, 245.5))
                return b'', proto.build_frame(
                    addr, bytes((0x00, proto.FUNC_ELEC_OFFSET_CALIBRATE)) + rep)
            return b'', b''

        bus.xfer = xfer
        bus.e_xfer = lambda addr, payload, **kw: (b'', b'')
        return bus

    def test_kinematic_requires_confirm_and_calibrates_multiple_axes(self):
        bus = self._make_cal_bus()
        # Without CONFIRM=1: disables motors and refuses
        with self.assertRaises(FakeGcmdError):
            bus.cmd_MOTOR_CALIBRATE(FakeGcmd({'AXIS': 'XZ1'}))
        self.assertEqual(bus.motor_off_called, 1)
        self.assertEqual(bus.sent_main, [])

        # With CONFIRM=1: calibrates X (0x81) and Z1 (0x84)
        g = FakeGcmd({'AXIS': 'XZ1', 'CONFIRM': '1'})
        bus.cmd_MOTOR_CALIBRATE(g)
        cal_addrs = [a for a, p in bus.sent_main
                     if p[:2] == bytes((0x00, proto.FUNC_ELEC_OFFSET_CALIBRATE))]
        self.assertEqual(cal_addrs, [0x81, 0x84])
        self.assertTrue(any('completed axes=X,Z1' in m for m in g.info))

    def test_extruder_encoder_skips_in_progress_0xc0_and_checks_filament(self):
        # Loaded filament must abort stage 1
        bus_loaded = self._make_cal_bus(filament_detected=True)
        with self.assertRaises(FakeGcmdError) as ctx:
            bus_loaded.cmd_MOTOR_CALIBRATE(
                FakeGcmd({'AXIS': 'E', 'STAGE': 'encoder', 'CONFIRM': '1'}))
        self.assertIn('unload filament', str(ctx.exception))

        # Stage 1 skips 0xC0 progress frame and finishes on 0x0C
        prog = proto.build_frame(0x81, (0x00, proto.FUNC_ENCODER_CALIBRATE, 0xc0))
        done = proto.build_frame(0x81, (0x00, proto.FUNC_ENCODER_CALIBRATE, 0x0c))
        bus = self._make_cal_bus(encoder_chunks=[prog, done])
        g = FakeGcmd({'AXIS': 'E', 'STAGE': '1', 'CONFIRM': '1'})
        bus.cmd_MOTOR_CALIBRATE(g)
        self.assertTrue(any('power-cycle' in m.lower() for m in g.info))

    def test_refused_while_printing_and_calibrate_cut_pos_macro_exists(self):
        bus = self._make_cal_bus(state='printing')
        with self.assertRaises(FakeGcmdError):
            bus.cmd_MOTOR_CALIBRATE(FakeGcmd({'AXIS': 'X', 'CONFIRM': '1'}))

        cfg_text = (ROOT / "config" / "mainline_stage2_k2plus.cfg").read_text()
        self.assertIn("[gcode_macro CALIBRATE_CUT_POS]", cfg_text)
        self.assertIn("CFS_CUTTER_CALIBRATE METHOD=STALL", cfg_text)


if __name__ == "__main__":
    unittest.main()
