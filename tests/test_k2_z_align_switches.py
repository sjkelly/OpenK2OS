import importlib.util
import pathlib
import sys
import types
import unittest


class FakeMCU:
    def create_oid(self):
        return 7

    def register_config_callback(self, cb):
        pass

    def register_serial_response(self, cb, msg, oid):
        pass


sys.modules.setdefault("mcu", types.SimpleNamespace(
    get_printer_mcu=lambda printer, name: FakeMCU()))

MODULE_PATH = (
    pathlib.Path(__file__).parents[1] / "klippy" / "extras" / "k2_z_align.py"
)
SPEC = importlib.util.spec_from_file_location("k2_z_align", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class FakeSection:
    def __init__(self, values):
        self.values = values

    def get(self, name, default=None):
        return self.values.get(name, default)

    def getfloat(self, name, default=None, **kw):
        return float(self.values.get(name, default))

    def getint(self, name, default=None, **kw):
        return int(self.values.get(name, default))

    def getboolean(self, name, default=None):
        return self.values.get(name, default)

    def getlist(self, name, default=None):
        value = self.values.get(name)
        if value is None:
            return default
        return [v.strip() for v in value.split(",")]


class FakeButtons:
    def register_buttons(self, pins, callback):
        self.pins = pins
        self.callback = callback


class FakePrinter:
    def __init__(self):
        self.buttons = FakeButtons()

    def get_reactor(self):
        return None

    def lookup_object(self, name, default=None):
        return types.SimpleNamespace(register_command=lambda *a, **k: None)

    def load_object(self, config, name):
        return self.buttons

    def register_event_handler(self, event, cb):
        pass


class FakeConfig(FakeSection):
    def __init__(self, values, sections):
        super().__init__(values)
        self.sections = sections
        self.printer = FakePrinter()

    def get_printer(self):
        return self.printer

    def has_section(self, name):
        return name in self.sections

    def getsection(self, name):
        return self.sections[name]

    def error(self, msg):
        return Exception(msg)


def make(endstop_pin="PA15, PA8"):
    z = FakeSection({"step_pin": "PB6", "dir_pin": "PB5",
                     "rotation_distance": 8, "microsteps": 16,
                     "position_max": 360})
    z1 = FakeSection({"step_pin": "PB15", "dir_pin": "PA1"})
    config = FakeConfig({"endstop_pin": endstop_pin, "zd_up": 0},
                        {"stepper_z": z, "stepper_z1": z1})
    return MODULE.K2ZAlign(config), config.printer.buttons


class SwitchStateTest(unittest.TestCase):
    def test_bed_at_bottom_at_start_reads_triggered(self):
        # Both pins low since boot: buttons never calls back
        align, _ = make()
        self.assertEqual(align.switches, [True, True])
        self.assertTrue(align.switch_triggered)
        self.assertEqual(align._describe_switches(),
                         "PA15 TRIGGERED, PA8 TRIGGERED")

    def test_bed_raised_reads_open(self):
        align, buttons = make()
        buttons.callback(0.0, 0b11)
        self.assertEqual(align.switches, [False, False])
        self.assertFalse(align.switch_triggered)

    def test_one_side_triggered(self):
        align, buttons = make()
        buttons.callback(0.0, 0b01)
        self.assertEqual(align._describe_switches(),
                         "PA15 open, PA8 TRIGGERED")
        self.assertTrue(align.switch_triggered)

    def test_k2_single_switch(self):
        align, buttons = make("PA15")
        self.assertEqual(align.switches, [True])
        buttons.callback(0.0, 0b1)
        self.assertEqual(align._describe_switches(), "PA15 open")


class FakeCompletion:
    def __init__(self, on_wait):
        self._on_wait = on_wait
        self._done = False
        self._value = None

    def complete(self, value):
        if not self._done:
            self._done = True
            self._value = value

    def wait(self, waketime=None):
        if not self._done and self._on_wait is not None:
            self._on_wait(self)
        return self._value if self._done else None


class FakeReactor:
    def __init__(self):
        self.t = 100.0
        self.on_wait = None

    def monotonic(self):
        return self.t

    def completion(self):
        return FakeCompletion(self.on_wait)


class FakeGcmdError(Exception):
    pass


class FakeGcmd:
    error = FakeGcmdError

    def __init__(self, params):
        self.params = dict(params)
        self.messages = []

    def get_int(self, name, default=None, **kw):
        return int(self.params.get(name, default))

    def respond_info(self, msg):
        self.messages.append(msg)


def _make_runtime(endstop_pin="PA15, PA8", retries=5, retry_tolerance=10):
    reactor = FakeReactor()
    webhooks_endpoints = {}
    gcode_scripts = []

    class FakeStepper:
        def __init__(self, name, pos):
            self._name = name
            self._pos = pos

        def get_name(self):
            return self._name

        def get_mcu_position(self):
            return self._pos

    class FakeKin:
        def __init__(self, names):
            self.cleared = []
            steppers = [FakeStepper(n, 1000 + i) for i, n in enumerate(names)]
            self.rails = [None, None, types.SimpleNamespace(get_steppers=lambda: steppers)]

        def clear_homing_state(self, axes):
            self.cleared.append(axes)

    class FakeToolhead:
        def __init__(self, names):
            self.kin = FakeKin(names)
            self.pos = [100.0, 100.0, 50.0, 0.0]
            self.moves = []

        def wait_moves(self):
            pass

        def get_kinematics(self):
            return self.kin

        def get_position(self):
            return list(self.pos)

        def set_position(self, pos, homing_axes=""):
            self.pos = list(pos)

        def manual_move(self, pos, speed):
            self.pos = list(pos)
            self.moves.append((list(pos), speed))

    pins = [p.strip() for p in endstop_pin.split(",")]
    motor_names = ["stepper_z" if i == 0 else "stepper_z%d" % i for i in range(len(pins))]
    toolhead = FakeToolhead(motor_names)
    gcode = types.SimpleNamespace(
        register_command=lambda *a, **k: None,
        run_script_from_command=gcode_scripts.append,
    )
    webhooks = types.SimpleNamespace(
        register_endpoint=lambda path, cb: webhooks_endpoints.__setitem__(path, cb),
    )

    class RuntimePrinter(FakePrinter):
        def get_reactor(self):
            return reactor

        def lookup_object(self, name, default=None):
            return {
                "gcode": gcode,
                "webhooks": webhooks,
                "toolhead": toolhead,
                "print_stats": None,
            }.get(name, default)

    z = FakeSection({"step_pin": "PB6", "dir_pin": "PB5",
                     "rotation_distance": 8, "microsteps": 16,
                     "position_max": 360})
    z1 = FakeSection({"step_pin": "PB15", "dir_pin": "PA1"})
    config = FakeConfig(
        {
            "allow_motion": True,
            "endstop_pin": endstop_pin,
            "zd_up": 0,
            "position_endstop": 349.5,
            "retract_dist": 10.0,
            "retract_speed": 10.0,
            "quick_speed": 10.0,
            "slow_speed": 10.0,
            "rising_dist": 10.0,
            "safe_dist": 40.0,
            "filter_count": 10,
            "timeout": 60.0,
            "retries": retries,
            "retry_tolerance": retry_tolerance,
        },
        {"stepper_z": z, "stepper_z1": z1},
    )
    config.printer = RuntimePrinter()
    align = MODULE.K2ZAlign(config)
    align.mcu.get_constant_float = lambda k: 72_000_000.0
    sent_queries = []
    sent_aborts = []
    align.query_cmd = types.SimpleNamespace(send=sent_queries.append)
    align.abort_cmd = types.SimpleNamespace(send=sent_aborts.append)
    return align, reactor, webhooks_endpoints, sent_queries, sent_aborts


class ZAlignRetryAndAbortTest(unittest.TestCase):
    def test_dual_z_retries_until_within_tolerance(self):
        align, reactor, _, queries, aborts = _make_runtime("PA15, PA8", retries=5, retry_tolerance=10)
        deltas = [45, -18, 4]

        def respond(_comp):
            d = deltas.pop(0)
            align._handle_z_align_status({"flag": 1, "deltaError1": d})

        reactor.on_wait = respond
        gcmd = FakeGcmd({"CONFIRM": 1})
        align.cmd_KZ_ALIGN_BOTTOM(gcmd)
        self.assertEqual(len(queries), 3)
        self.assertEqual(aborts, [])
        self.assertEqual(align.last_passes, 3)
        self.assertEqual(align.last_delta, 4)
        self.assertIn("3 passes", gcmd.messages[-1])

    def test_dual_z_raises_when_retries_exhausted(self):
        align, reactor, _, queries, aborts = _make_runtime("PA15, PA8", retries=3, retry_tolerance=10)

        def respond(_comp):
            align._handle_z_align_status({"flag": 1, "deltaError1": 25})

        reactor.on_wait = respond
        gcmd = FakeGcmd({"CONFIRM": 1})
        with self.assertRaisesRegex(FakeGcmdError, "did not converge after 3 passes"):
            align.cmd_KZ_ALIGN_BOTTOM(gcmd)
        self.assertEqual(len(queries), 3)
        self.assertFalse(align.active)
        self.assertEqual(len(aborts), 1)

    def test_single_z_exits_after_one_pass_even_with_nonzero_delta(self):
        align, reactor, _, queries, aborts = _make_runtime("PA15", retries=5, retry_tolerance=10)

        def respond(_comp):
            align._handle_z_align_status({"flag": 1, "deltaError1": 99})

        reactor.on_wait = respond
        gcmd = FakeGcmd({"CONFIRM": 1})
        align.cmd_KZ_ALIGN_BOTTOM(gcmd)
        self.assertEqual(len(queries), 1)
        self.assertEqual(aborts, [])
        self.assertEqual(align.last_passes, 1)

    def test_zdown_force_stop_webhook_preempts_wait(self):
        align, reactor, endpoints, queries, aborts = _make_runtime("PA15, PA8")
        self.assertIn("zdown_force_stop", endpoints)
        sent_responses = []
        req = types.SimpleNamespace(send=sent_responses.append)

        def trigger_webhook(_comp):
            endpoints["zdown_force_stop"](req)

        reactor.on_wait = trigger_webhook
        gcmd = FakeGcmd({"CONFIRM": 1})
        with self.assertRaisesRegex(FakeGcmdError, "aborted"):
            align.cmd_KZ_ALIGN_BOTTOM(gcmd)
        self.assertEqual(len(queries), 1)
        self.assertEqual(len(aborts), 1)
        self.assertEqual(sent_responses, [{"result": "success", "was_active": True}])
        self.assertFalse(align.active)
        self.assertFalse(align.force_stop)


if __name__ == "__main__":
    unittest.main()
