import pathlib
import sys
import types
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "klippy"))

from extras import heaters  # noqa: E402
from extras import pid_calibrate  # noqa: E402


class FakeConfig:
    def __init__(self, values):
        self.values = values

    def getfloat(self, name, default=None, **kw):
        return self.values.get(name, default)


class FakeHeater:
    def __init__(self, name='extruder'):
        self._name = name
        self.pwm = []
        self.control = None

    def get_name(self):
        return self._name

    def get_max_power(self):
        return 1.

    def get_smooth_time(self):
        return 1.

    def set_pwm(self, read_time, value):
        self.pwm.append(value)

    def set_control(self, control):
        old = self.control
        self.control = control
        return old


def make(high=True):
    values = {'pid_Kp': 16.5, 'pid_Ki': 1.36, 'pid_Kd': 50.2}
    if high:
        values.update({'pid_Kp_high_temp': 32.827, 'pid_Ki_high_temp': 3.367,
                       'pid_Kd_high_temp': 80.016})
    heater = FakeHeater()
    return heaters.ControlPID(heater, FakeConfig(values)), heater


class HighTempPidTest(unittest.TestCase):
    def test_gains_switch_above_high_temp_value(self):
        pid, heater = make()
        pid.prev_temp_time, pid.prev_temp = 0., 248.
        # 2 C under target, no derivative: output is (Kp + Ki) * 2, well
        # under full power for both sets
        pid.temperature_update(1., 248., 250.)
        pid2, heater2 = make()
        pid2.prev_temp_time, pid2.prev_temp = 0., 288.
        pid2.temperature_update(1., 288., 290.)
        self.assertLess(heater.pwm[0], heater2.pwm[0])
        self.assertAlmostEqual(heater.pwm[0] / heater2.pwm[0],
                               (16.5 + 1.36) / (32.827 + 3.367), places=2)

    def test_high_temp_integral_clamps_to_high_ki(self):
        pid, heater = make()
        self.assertAlmostEqual(
            pid.temp_integ_max_high, 1. / (3.367 / heaters.PID_PARAM_BASE)
        )
        self.assertLess(pid.temp_integ_max_high, pid.temp_integ_max)
        # Huge accumulated integral at target > 280 C must clamp to high-Ki
        # bound so Ki_high * temp_integ == heater_max_power (not > 2x)
        pid.prev_temp_time, pid.prev_temp = 0., 290.
        pid.prev_temp_integ = 1e6
        pid.temperature_update(1., 290., 290.)
        self.assertAlmostEqual(pid.prev_temp_integ, pid.temp_integ_max_high)
        self.assertAlmostEqual(heater.pwm[-1], 1.0)

    def test_without_the_high_set_nothing_changes(self):
        pid, heater = make(high=False)
        self.assertIsNone(pid.high_gains)
        pid.prev_temp_time, pid.prev_temp = 0., 288.
        pid.temperature_update(1., 288., 290.)
        pid2, heater2 = make(high=False)
        pid2.prev_temp_time, pid2.prev_temp = 0., 248.
        pid2.temperature_update(1., 248., 250.)
        self.assertAlmostEqual(heater.pwm[0], heater2.pwm[0])

    def _run_pid_calibrate(self, heater_name, target, high_configured=True):
        pid, heater = make(high=high_configured)
        heater._name = heater_name
        heater.control = pid
        saved = {}

        class FakeConfigFile:
            def set(self, section, option, value):
                saved[(section, option)] = value

        class FakePrinter:
            config_error = ValueError
            command_error = RuntimeError

            def __init__(self):
                self._objs = {
                    'gcode': types.SimpleNamespace(
                        register_command=lambda *a, **k: None
                    ),
                    'heaters': types.SimpleNamespace(
                        lookup_heater=lambda n: heater,
                        set_temperature=lambda h, t, w: None,
                    ),
                    'toolhead': types.SimpleNamespace(
                        get_last_move_time=lambda: 0.
                    ),
                    'configfile': FakeConfigFile(),
                }

            def lookup_object(self, name):
                return self._objs[name]

            def register_event_handler(self, event, cb):
                pass

        cal = pid_calibrate.PIDCalibrate(
            types.SimpleNamespace(get_printer=lambda: FakePrinter())
        )
        orig = pid_calibrate.ControlAutoTune

        class StubAutoTune:
            def __init__(self, h, t):
                pass

            def check_busy(self, *a):
                return False

            def calc_final_pid(self):
                return (18.5, 1.45, 55.25)

        pid_calibrate.ControlAutoTune = StubAutoTune
        msgs = []
        try:
            gcmd = types.SimpleNamespace(
                get=lambda k: heater_name,
                get_float=lambda k: float(target),
                get_int=lambda k, d=0: d,
                respond_info=msgs.append,
                error=RuntimeError,
            )
            cal.cmd_PID_CALIBRATE(gcmd)
        finally:
            pid_calibrate.ControlAutoTune = orig
        return saved, msgs

    def test_pid_calibrate_saves_high_temp_params_above_threshold(self):
        saved, msgs = self._run_pid_calibrate('extruder', 295.0)
        self.assertEqual(saved[('extruder', 'control')], 'pid')
        self.assertEqual(saved[('extruder', 'pid_Kp_high_temp')], '18.500')
        self.assertEqual(saved[('extruder', 'pid_Ki_high_temp')], '1.450')
        self.assertEqual(saved[('extruder', 'pid_Kd_high_temp')], '55.250')
        self.assertNotIn(('extruder', 'pid_Kp'), saved)
        self.assertIn('pid_Kp_high_temp=18.500', msgs[0])

    def test_pid_calibrate_saves_normal_params_at_or_below_threshold(self):
        saved, msgs = self._run_pid_calibrate('extruder', 250.0)
        self.assertEqual(saved[('extruder', 'pid_Kp')], '18.500')
        self.assertEqual(saved[('extruder', 'pid_Ki')], '1.450')
        self.assertEqual(saved[('extruder', 'pid_Kd')], '55.250')
        self.assertNotIn(('extruder', 'pid_Kp_high_temp'), saved)
        self.assertIn('pid_Kp=18.500', msgs[0])


if __name__ == "__main__":
    unittest.main()
