import pathlib
import sys
import types
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "klippy"))

import webhooks  # noqa: E402


class FakeCompletion:
    def __init__(self):
        self.completed = []

    def test(self):
        return bool(self.completed)

    def complete(self, val):
        self.completed.append(val)

    def wait(self, waketime=None):
        return self.completed[-1] if self.completed else None


class FakeReactor:
    NEVER = 1e18
    NOW = 0.0

    def __init__(self):
        self.t = 10.0
        self.timers = []

    def monotonic(self):
        return self.t

    def register_timer(self, cb, waketime=0.0):
        self.timers.append((cb, waketime))
        return cb

    def update_timer(self, timer, waketime):
        pass


class FakePrinter:
    def __init__(self, objs, reactor):
        self._objs = objs
        self._reactor = reactor
        self.shutdowns = []

    def get_reactor(self):
        return self._reactor

    def get_start_args(self):
        return {}

    def get_state_message(self):
        return ("Printer is ready", "ready")

    def lookup_object(self, name, default=None):
        return self._objs.get(name, default)

    def invoke_shutdown(self, msg):
        self.shutdowns.append(msg)


class ForceStopHomingTest(unittest.TestCase):
    def _make_webhooks(self, mq=None, z_align=None):
        reactor = FakeReactor()
        raw_msgs = []
        motor_offs = []
        objs = {
            "gcode": types.SimpleNamespace(respond_raw=raw_msgs.append),
            "stepper_enable": types.SimpleNamespace(
                motor_off=lambda: motor_offs.append(True)
            ),
        }
        if mq is not None:
            objs["motion_queuing"] = mq
        if z_align is not None:
            objs["k2_z_align"] = z_align
        printer = FakePrinter(objs, reactor)
        wh = webhooks.WebHooks(printer)
        return wh, printer, reactor, raw_msgs, motor_offs

    def test_get_status_advertises_can_force_stop_homing(self):
        wh, _, _, _, _ = self._make_webhooks()
        st = wh.get_status(0.0)
        self.assertTrue(st["can_force_stop_homing"])
        self.assertEqual(st["state"], "ready")

    def test_idle_returns_stopped_false_without_shutdown(self):
        mq = types.SimpleNamespace(force_stop_drip=lambda: False)
        wh, printer, reactor, raw_msgs, motor_offs = self._make_webhooks(mq=mq)
        sent = []
        wh.get_callback("force_stop_homing")(
            types.SimpleNamespace(send=sent.append)
        )
        self.assertEqual(
            sent, [{"stopped": False, "message": "Not currently homing"}]
        )
        self.assertEqual(printer.shutdowns, [])
        self.assertEqual(reactor.timers, [])
        self.assertEqual(motor_offs, [])

    def test_active_drip_is_completed_and_motors_disabled_after_delay(self):
        from extras import motion_queuing

        mq = motion_queuing.PrinterMotionQueuing.__new__(
            motion_queuing.PrinterMotionQueuing
        )
        comp = FakeCompletion()
        mq.active_drip_completions = [comp]

        wh, printer, reactor, raw_msgs, motor_offs = self._make_webhooks(mq=mq)
        sent = []
        wh.get_callback("force_stop_homing")(
            types.SimpleNamespace(send=sent.append)
        )
        self.assertEqual(comp.completed, [1])
        self.assertEqual(
            sent, [{"stopped": True, "message": "Homing stopped"}]
        )
        self.assertEqual(printer.shutdowns, [])
        self.assertEqual(len(reactor.timers), 1)
        cb, wake = reactor.timers[0]
        self.assertAlmostEqual(wake, 10.5)
        self.assertEqual(cb(10.5), reactor.NEVER)
        self.assertEqual(motor_offs, [True])
        self.assertTrue(any("Force stop homing" in m for m in raw_msgs))

    def test_active_k2_z_align_also_aborts_cleanly(self):
        aborted = []
        z_align = types.SimpleNamespace(
            active=True,
            force_stop=False,
            _abort=lambda: aborted.append(True),
        )
        wh, printer, _, _, _ = self._make_webhooks(z_align=z_align)
        sent = []
        wh.get_callback("force_stop_homing")(
            types.SimpleNamespace(send=sent.append)
        )
        self.assertTrue(z_align.force_stop)
        self.assertEqual(aborted, [True])
        self.assertEqual(sent[0]["stopped"], True)
        self.assertEqual(printer.shutdowns, [])


if __name__ == "__main__":
    unittest.main()
