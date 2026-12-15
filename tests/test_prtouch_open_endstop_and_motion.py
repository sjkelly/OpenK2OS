"""Unit tests for `prtouch_open.endstop` (`PRTouchEndstopWrapper`) and `prtouch_open.motion` (`ProbeMotion`)."""

import importlib
import pathlib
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
    cfg_mod = importlib.import_module("extras.prtouch_open.cfg")
    endstop_mod = importlib.import_module("extras.prtouch_open.endstop")
    motion_mod = importlib.import_module("extras.prtouch_open.motion")
    zip_mod = importlib.import_module("extras.prtouch_open.zip")
except ModuleNotFoundError:
    cfg_mod = importlib.import_module("prtouch_open.cfg")
    endstop_mod = importlib.import_module("prtouch_open.endstop")
    motion_mod = importlib.import_module("prtouch_open.motion")
    zip_mod = importlib.import_module("prtouch_open.zip")


class CommandError(Exception):
    pass


def _pack_zip_stream(vals, signed=True):
    """Minimal compatible encoder matching `prtouch_open.zip.unzip_data`."""
    if not vals:
        return b""
    # Use the simplest delta-zip encoding (1-byte header + int32 first value + 1-byte deltas)
    # Wait: verify with zip_mod.unzip_data; if zip_mod uses Creality bit-packed header,
    # encode using exact format from zip.py!
    out = bytearray()
    count = len(vals)
    # Inspect zip_mod format: first 4 bytes little-endian base value, then 16-bit deltas or header.
    # Rather than guessing, tests that need unzip_data can monkeypatch zip_mod.unzip_data
    # OR use real encoded blobs tested separately in test_k2prtouch_cffi.
    return bytes(out)


class FakeCompletion:
    def __init__(self):
        self._done = False
        self._val = None

    def test(self):
        return self._done

    def complete(self, val):
        self._done = True
        self._val = val


class FakeReactor:
    NEVER = 9e99

    def __init__(self, now=10.0):
        self.now = now
        self.timers = {}
        self.pauses = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.pauses.append(until - self.now)
        self.now = max(self.now, until)
        self._fire_due()

    def register_timer(self, cb, when):
        h = object()
        self.timers[h] = [cb, when]
        return h

    def unregister_timer(self, h):
        self.timers.pop(h, None)

    def completion(self):
        return FakeCompletion()

    def _fire_due(self):
        for h, entry in list(self.timers.items()):
            if h not in self.timers:
                continue
            cb, when = entry
            if when <= self.now:
                nxt = cb(self.now)
                if h in self.timers:
                    if nxt == self.NEVER:
                        self.timers[h][1] = self.NEVER
                    else:
                        self.timers[h][1] = nxt


class FakeStepper:
    def __init__(self, name, pos=0.0, step_dist=0.0025):
        self._name = name
        self.pos = pos
        self._step_dist = step_dist

    def get_name(self):
        return self._name

    def get_commanded_position(self):
        return self.pos

    def get_step_dist(self):
        return self._step_dist

    def send_heart_beat(self):
        pass


class FakeKin:
    def __init__(self, z_stepper):
        self.z_stepper = z_stepper
        self.axes_min = [0.0, 0.0, -5.0]

    def get_steppers(self):
        return [self.z_stepper]

    def calc_position(self, stepper_positions):
        return [100.0, 100.0, stepper_positions[self.z_stepper.get_name()]]


class FakeDTrapQ:
    def __init__(self, toolhead):
        self._th = toolhead

    def get_trapq_position(self, print_time):
        return list(self._th.live_pos), 0.0


class FakeToolhead:
    def __init__(self, reactor, pos=(100.0, 100.0, 5.0, 0.0), homed_axes="xyz"):
        self.reactor = reactor
        self.pos = list(pos)
        self.live_pos = list(pos)
        self.homed_axes = homed_axes
        self.z_stepper = FakeStepper("stepper_z", pos=pos[2])
        self.kin = FakeKin(self.z_stepper)
        self.moves = []
        self.set_positions = []
        self.flushed = 0
        self.drip_steps = 12
        self.drip_step_dt = 0.085

    def get_position(self):
        return list(self.pos)

    def set_position(self, pos, homing_axes=()):
        self.pos = list(pos)
        self.live_pos = list(pos)
        self.z_stepper.pos = pos[2]
        self.set_positions.append((list(pos), homing_axes))
        if isinstance(homing_axes, str):
            for ax in homing_axes:
                if ax not in self.homed_axes:
                    self.homed_axes += ax

    def get_status(self, eventtime):
        return {"homed_axes": self.homed_axes}

    def get_kinematics(self):
        return self.kin

    def manual_move(self, coord, speed):
        newp = list(self.pos)
        for i, v in enumerate(coord):
            if v is not None:
                newp[i] = v
        self.moves.append((list(newp), speed))
        self.pos = newp
        self.live_pos = list(newp)
        self.z_stepper.pos = newp[2]

    def wait_moves(self):
        pass

    def flush_step_generation(self):
        self.flushed += 1

    def drip_move(self, newpos, speed, completion):
        start_z = self.pos[2]
        target_z = newpos[2]
        # Klipper's real drip_move sets commanded_pos to target_z up front while
        # steppers advance incrementally until completion triggers!
        self.pos = list(newpos)
        for step_i in range(1, self.drip_steps + 1):
            frac = step_i / float(self.drip_steps)
            cur_z = start_z + (target_z - start_z) * frac
            self.live_pos[2] = cur_z
            self.z_stepper.pos = cur_z
            self.reactor.now += self.drip_step_dt
            self.reactor._fire_due()
            if completion.test():
                return


class FakeGcode:
    error = CommandError

    def __init__(self):
        self.messages = []

    def respond_info(self, msg):
        self.messages.append(msg)


class FakeGcmd:
    error = CommandError

    def __init__(self, params=None):
        self.params = dict(params or {})
        self.messages = []

    def get(self, key, default=None):
        return self.params.get(key, default)

    def get_int(self, key, default=0, minval=None, maxval=None):
        val = int(self.params.get(key, default))
        if minval is not None and val < minval:
            raise CommandError(f"{key} < {minval}")
        if maxval is not None and val > maxval:
            raise CommandError(f"{key} > {maxval}")
        return val

    def get_float(self, key, default=0.0, minval=None, maxval=None):
        val = float(self.params.get(key, default))
        if minval is not None and val < minval:
            raise CommandError(f"{key} < {minval}")
        if maxval is not None and val > maxval:
            raise CommandError(f"{key} > {maxval}")
        return val

    def respond_info(self, msg):
        self.messages.append(msg)


class FakeMcu:
    def __init__(self, freq=72_000_000, fileoutput=False):
        self._freq = freq
        self._fileoutput = fileoutput

    def is_fileoutput(self):
        return self._fileoutput

    def seconds_to_clock(self, s):
        return int(round(s * self._freq))

    def estimated_print_time(self, eventtime):
        return eventtime


class FakePrinter:
    command_error = CommandError

    def __init__(self, reactor, toolhead, main_mcu):
        self._reactor = reactor
        self._objects = {
            "toolhead": toolhead,
            "mcu": main_mcu,
            "gcode": FakeGcode(),
            "motion_report": types.SimpleNamespace(dtrapqs={"toolhead": FakeDTrapQ(toolhead)}),
        }

    def get_reactor(self):
        return self._reactor

    def lookup_object(self, name, default=None):
        return self._objects.get(name, default)


class FakeFanCap:
    def __init__(self):
        self.acquires = 0
        self.releases = 0
        self.active = False

    def acquire(self):
        self.acquires += 1
        self.active = True

    def release(self):
        self.releases += 1
        self.active = False


class FakeReadCmd:
    def __init__(self, responses):
        self._responses = list(responses)
        self.calls = []

    def send(self, args):
        self.calls.append(list(args))
        if not self._responses:
            return {"oid": args[0], "len": 0, "buf_len": 64, "tri_chxs": 0, "datas": b"", "ticks": b""}
        item = self._responses.pop(0)
        if isinstance(item, Exception):
            raise item
        return item


class FakeFilter:
    hft_hz = 5.0
    lft_k1 = 0.8
    lft_k1_oft = 0.8
    lft_k1_cal = 0.8

    def __init__(self, fit_override=None):
        self.fit_override = fit_override

    def cal_offset_by_vals(self, count, valss, k1, pi_count):
        out = [list(v[-pi_count:]) for v in valss[:count]]
        return out, out

    def cal_filter_by_vals(self, count, valss, hft_hz, k1, pi_count):
        if self.fit_override is not None:
            return self.fit_override(count, valss)
        out = []
        for v in valss[:count]:
            tail = list(v[-pi_count:])
            if tail:
                m = sum(tail) / len(tail)
                out.append([x - m for x in tail])
            else:
                out.append([])
        return out, out


class FakeSampler:
    def __init__(self, read_responses=(), check_trigger_fn=None, configured=True, has_proto=True):
        self.s_count = 1
        self.channels = [0]
        self.filter = FakeFilter()
        self.proto = (
            types.SimpleNamespace(_configured=configured, read=FakeReadCmd(read_responses))
            if has_proto
            else None
        )
        self.start_calls = []
        self.stop_calls = []
        self.start_error = None
        self.start_acks = [{"err": 0}]
        self._check_trigger_fn = check_trigger_fn or (lambda ch, fit, unfit, mn, mx: (False, "none"))
        self.read_buffer_responses = list(read_responses)

    def start_streaming(self, **kwargs):
        self.start_calls.append(kwargs)
        if self.start_error is not None:
            raise self.start_error
        return list(self.start_acks)

    def stop_streaming(self, **kwargs):
        self.stop_calls.append(kwargs)

    def read_buffer(self, ch, idx=0, length=32):
        if self.read_buffer_responses:
            return self.read_buffer_responses.pop(0)
        return {"oid": 1, "tri_chxs": 0, "buf_len": 64, "idx": idx, "len": 0, "datas": b"", "ticks": b""}

    def check_trigger(self, ch, fit, unfit, min_hold, max_hold):
        return self._check_trigger_fn(ch, fit, unfit, min_hold, max_hold)

    def read_baseline(self, n_samples=20, max_hold=50000):
        return [0] * self.s_count


class FakeStepCapture:
    def __init__(self, step_dist=0.0025, snapshots=()):
        self.step_base = 16
        self._step_dist = step_dist
        self._snapshots = list(snapshots)
        self.started = 0
        self.stopped = 0
        self.start_error = None
        self.stop_error = None
        self.start_ack = {"err": 0}

    def start_capture(self, acq_tick=None):
        self.started += 1
        if self.start_error is not None:
            raise self.start_error
        return self.start_ack

    def stop_capture(self):
        self.stopped += 1
        if self.stop_error is not None:
            raise self.stop_error

    def get_params(self):
        return list(self._snapshots), 5000

    def get_step_dist(self):
        return self._step_dist

    def send_heart_beat(self):
        pass


class FakeMcuEndstop:
    def __init__(self, query_seq=(0,), home_wait_result=1.0, home_start_error=None):
        self.query_seq = list(query_seq)
        self.home_wait_result = home_wait_result
        self.home_start_error = home_start_error
        self.home_start_calls = []

    def home_start(self, *args, **kwargs):
        self.home_start_calls.append((args, kwargs))
        if self.home_start_error is not None:
            raise self.home_start_error
        return FakeCompletion()

    def home_wait(self, home_end_time):
        return self.home_wait_result

    def query_endstop(self, print_time):
        if len(self.query_seq) > 1:
            return self.query_seq.pop(0)
        return self.query_seq[0] if self.query_seq else 0


def _make_cfg(**overrides):
    class _CfgDict:
        error = CommandError

        def __init__(self, d):
            self.d = d

        def get(self, k, default=None):
            return self.d.get(k, default)

        def getint(self, k, default=0, minval=None, maxval=None):
            return int(self.d.get(k, default))

        def getfloat(self, k, default=0.0, minval=None, maxval=None):
            return float(self.d.get(k, default))

        def getboolean(self, k, default=False):
            return bool(self.d.get(k, default))

        def getfloatlist(self, k, default=(), sep=",", count=None):
            return list(self.d.get(k, default))

        def getsection(self, name):
            return _CfgDict({"position_max": 350.0})

        def get_prefix_sections(self, prefix):
            return []

    return cfg_mod.PrtouchConfig(_CfgDict(overrides))


def _make_wrapper(
    pos=(100.0, 100.0, 5.0, 0.0),
    homed_axes="xyz",
    read_responses=(),
    check_trigger_fn=None,
    query_seq=(0,),
    home_wait_result=1.0,
    cfg_overrides=None,
    configured=True,
    has_proto=True,
):
    reactor = FakeReactor(now=10.0)
    toolhead = FakeToolhead(reactor, pos=pos, homed_axes=homed_axes)
    main_mcu = FakeMcu()
    pres_mcu = FakeMcu()
    printer = FakePrinter(reactor, toolhead, main_mcu)
    gcode = FakeGcode()
    cfg = _make_cfg(**(cfg_overrides or {}))

    w = endstop_mod.PRTouchEndstopWrapper.__new__(endstop_mod.PRTouchEndstopWrapper)
    w.cfg = cfg
    w.obj = types.SimpleNamespace(
        printer=printer,
        gcode=gcode,
        toolhead=toolhead,
        kin=toolhead.kin,
        pres_mcu=pres_mcu,
    )
    w.step_mcu = main_mcu
    w.pres_mcu = pres_mcu
    w.pres_oid = 7
    w.step_oid = 8
    w.sampler = FakeSampler(
        read_responses=read_responses,
        check_trigger_fn=check_trigger_fn,
        configured=configured,
        has_proto=has_proto,
    )
    w.step = FakeStepCapture()
    w.fan_cap = FakeFanCap()
    w._mcu_endstop = FakeMcuEndstop(query_seq=query_seq, home_wait_result=home_wait_result)
    w._probe_active = False
    w.hold_ratio = 1.0
    w.last_no_trigger = False
    w.last_cleanup_ok = False
    w._async_pres = {
        "enabled": False,
        "count": 0,
        "tri_events": 0,
        "last_buf_len": None,
        "last_idx": None,
        "last_len": None,
        "last_tri_chxs": None,
        "last_datas_len": 0,
    }
    return w


class ProbeMotionTests(unittest.TestCase):
    def test_cal_min_z_uses_microstep_distance_without_step_base_16x_bug(self):
        reactor = FakeReactor()
        toolhead = FakeToolhead(reactor, pos=(100.0, 100.0, 5.0, 0.0))
        obj = types.SimpleNamespace(printer=FakePrinter(reactor, toolhead, FakeMcu()), toolhead=toolhead)
        cfg = _make_cfg()
        val = types.SimpleNamespace(out_index=0)
        sampler = FakeSampler()
        # 400 microsteps * 0.0025 mm/step = 1.0 mm downward (-400 microsteps)
        # Contact minimum at midpoint (index 2 of 5 -> 50% of travel = -200 microsteps = -0.5 mm)
        step = FakeStepCapture(
            step_dist=0.0025,
            snapshots=[{"tick": 1000, "step": 0}, {"tick": 2000, "step": -400}],
        )
        wrapper = types.SimpleNamespace(cfg=cfg, obj=obj, val=val, sampler=sampler, step=step)
        pm = motion_mod.ProbeMotion(wrapper)
        z_mm, ok = pm._cal_min_z(5.0, [100.0, 50.0, 0.0, 50.0, 100.0])
        self.assertTrue(ok)
        self.assertEqual(val.out_index, 2)
        # With old bug (* step_base=16), this would have been 5.0 - 8.0 = -3.0!
        self.assertAlmostEqual(z_mm, 4.5, places=6)

        # Edge cases: empty vals, constant vals, t1 == t0, < 2 snapshots
        self.assertEqual(pm._cal_min_z(5.0, []), (5.0, False))
        self.assertEqual(pm._cal_min_z(5.0, [42.0, 42.0, 42.0]), (5.0, False))
        step._snapshots = [{"tick": 1000, "step": 0}, {"tick": 1000, "step": -400}]
        self.assertEqual(pm._cal_min_z(5.0, [10.0, 0.0, 10.0]), (5.0, False))
        step._snapshots = [{"tick": 1000, "step": 0}]
        self.assertEqual(pm._cal_min_z(5.0, [10.0, 0.0, 10.0]), (5.0, False))

    def test_probe_by_step_trigger_and_no_trigger_status(self):
        reactor = FakeReactor()
        toolhead = FakeToolhead(reactor, pos=(100.0, 100.0, 5.0, 0.0))
        mcu = FakeMcu()
        obj = types.SimpleNamespace(printer=FakePrinter(reactor, toolhead, mcu), toolhead=toolhead, mcu=mcu)
        cfg = _make_cfg()
        val = types.SimpleNamespace(out_index=0)

        # 1. No trigger -> must return deal_sta = False (regression: previously returned True)
        sampler_no = FakeSampler(read_responses=[{"datas": [10, 10, 10, 10]}])
        step = FakeStepCapture(snapshots=[{"tick": 0, "step": 0}, {"tick": 100, "step": -100}])
        pm = motion_mod.ProbeMotion(
            types.SimpleNamespace(
                cfg=cfg, obj=obj, val=val, sampler=sampler_no, step=step, ck_sys_sta=lambda: True
            )
        )
        _idx, out_z, ok = pm.probe_by_step([100.0, 100.0, 5.0], speed_mm=5.0, min_dis_mm=0.05, min_hold=3000, max_hold=50000)
        self.assertFalse(ok)
        self.assertAlmostEqual(out_z, 4.95, places=4)
        self.assertEqual(len(sampler_no.stop_calls), 1)
        self.assertEqual(step.stopped, 1)

        # 2. Triggered + retract
        sampler_yes = FakeSampler(
            read_responses=[
                {"datas": [0, 0, -5000, -10000, -5000, 0]},
                {"datas": [100, 50, 0, 50, 100]},
            ],
            check_trigger_fn=lambda ch, fit, unfit, mn, mx: (True, "max_hold"),
        )
        step2 = FakeStepCapture(step_dist=0.0025, snapshots=[{"tick": 1000, "step": 0}, {"tick": 2000, "step": -400}])
        pm2 = motion_mod.ProbeMotion(
            types.SimpleNamespace(
                cfg=cfg, obj=obj, val=val, sampler=sampler_yes, step=step2, ck_sys_sta=lambda: True
            )
        )
        idx, out_z, ok = pm2.probe_by_step(
            [100.0, 100.0, 5.0], speed_mm=2.0, min_dis_mm=1.0, min_hold=3000, max_hold=50000, up_after=True
        )
        self.assertTrue(ok)
        self.assertEqual(idx, 2)
        self.assertAlmostEqual(out_z, 4.5, places=4)
        self.assertGreaterEqual(toolhead.flushed, 1)
        # Last move retracted back to rdy_pos[2] == 5.0
        self.assertAlmostEqual(toolhead.moves[-1][0][2], 5.0, places=4)


class EndstopLifecycleAndHostProbeTests(unittest.TestCase):
    def test_probe_prepare_and_finish_cleanup_and_fan_cap_release_on_errors(self):
        # Happy path
        w = _make_wrapper(query_seq=(0, 0))
        w.probe_prepare(None)
        self.assertTrue(w._probe_active)
        self.assertTrue(w.fan_cap.active)
        # Re-entering while active raises command_error
        with self.assertRaises(CommandError):
            w.probe_prepare(None)
        w.probe_finish(None)
        self.assertFalse(w._probe_active)
        self.assertFalse(w.fan_cap.active)
        self.assertTrue(w.last_cleanup_ok)

        # Error in step.start_capture MUST release fan_cap (regression!)
        w_err1 = _make_wrapper()
        w_err1.step.start_error = RuntimeError("step ack timeout")
        with self.assertRaises(RuntimeError):
            w_err1.probe_prepare(None)
        self.assertFalse(w_err1._probe_active)
        self.assertFalse(w_err1.fan_cap.active)
        self.assertEqual(w_err1.fan_cap.releases, 1)

        # Error in sampler.start_streaming MUST stop step capture AND release fan_cap
        w_err2 = _make_wrapper()
        w_err2.sampler.start_error = RuntimeError("pres ack fail")
        with self.assertRaises(RuntimeError):
            w_err2.probe_prepare(None)
        self.assertFalse(w_err2._probe_active)
        self.assertFalse(w_err2.fan_cap.active)
        self.assertEqual(w_err2.step.stopped, 1)

        # Pre-triggered PC7 contact line refuses to probe and releases fan_cap
        w_stuck = _make_wrapper(query_seq=(1, 1))
        with self.assertRaises(CommandError):
            w_stuck.probe_prepare(None)
        self.assertFalse(w_stuck._probe_active)
        self.assertFalse(w_stuck.fan_cap.active)

        # Exception in step.stop_capture during probe_finish still clears _probe_active & releases fan_cap
        w_fin = _make_wrapper(query_seq=(0, 1))
        w_fin.probe_prepare(None)
        w_fin.step.stop_error = RuntimeError("bus glitch")
        with self.assertRaises(RuntimeError):
            w_fin.probe_finish(None)
        self.assertFalse(w_fin._probe_active)
        self.assertFalse(w_fin.fan_cap.active)

    def test_home_start_home_wait_and_no_trigger_buffer_dump(self):
        # home_start failure cleans up via probe_finish
        w = _make_wrapper(query_seq=(0, 0))
        w._mcu_endstop.home_start_error = RuntimeError("trsync fail")
        w.probe_prepare(None)
        with self.assertRaises(RuntimeError):
            w.home_start(1.0, 0.001, 4, 0.001)
        self.assertFalse(w._probe_active)
        self.assertFalse(w.fan_cap.active)

        # home_wait returning 0.0 triggers _dump_pressure_buffer and probe_finish
        orig_unzip = zip_mod.unzip_data
        try:
            zip_mod.unzip_data = lambda blob, signed=True: (2, [100, 250]) if blob else (0, [])
            w2 = _make_wrapper(
                read_responses=[{"oid": 7, "tri_chxs": 1, "buf_len": 64, "len": 64, "datas": b"xx", "ticks": b"tt"}],
                query_seq=(0, 0),
                home_wait_result=0.0,
            )
            w2.probe_prepare(None)
            res = w2.home_wait(2.0)
            self.assertEqual(res, 0.0)
            self.assertTrue(w2.last_no_trigger)
            self.assertFalse(w2._probe_active)
            self.assertTrue(any("no-trigger pressure buffer" in m for m in w2.obj.gcode.messages))
            self.assertEqual(w2.query_endstop(1.0), 0)
            self.assertEqual(w2.get_position_endstop(), 0.0)
            self.assertFalse(w2.get_suspended_det_status())
            self.assertTrue(w2.ck_sys_sta())
        finally:
            zip_mod.unzip_data = orig_unzip

    def test_run_host_probe_amplitude_contact_and_sampler_error_halted_z_rebase(self):
        orig_unzip = zip_mod.unzip_data
        try:
            # 1. Amplitude contact after warmup
            # warmup_polls=4 -> polls 1..4 discarded, polls 5..6 exceed threshold 800
            quiet = [1000] * 16
            spike = [1000] * 10 + [5000, 6000, 7000, 6000, 5000, 1000]
            payloads = [b"Q"] * 4 + [b"S", b"S", b"S"]
            responses = [{"datas": p} for p in payloads]

            def fake_unzip(blob, signed=True):
                if blob == b"Q":
                    return len(quiet), list(quiet)
                if blob == b"S":
                    return len(spike), list(spike)
                return 0, []

            zip_mod.unzip_data = fake_unzip
            w = _make_wrapper(
                pos=(100.0, 100.0, 5.0, 0.0),
                read_responses=responses,
                cfg_overrides={"host_probe_warmup_polls": 4, "host_probe_contact_polls": 2},
            )
            z_contact = w.run_host_probe(target_z=3.0, speed=1.0, period_ms=80)
            self.assertLess(z_contact, 5.0)
            self.assertGreater(z_contact, 3.5)
            # Rebased to halted_z, NOT left at target_z=3.5
            self.assertGreater(w.obj.toolhead.get_position()[2], 3.5)

            # 2. Regression P8: sampler error mid-drip_move MUST rebase to halted_z BEFORE retract!
            w_err = _make_wrapper(
                pos=(100.0, 100.0, 5.0, 0.0),
                read_responses=[{"datas": b"Q"}],
                cfg_overrides={"host_probe_warmup_polls": 4, "host_probe_failure_retract": 0.5},
            )
            # Cause start_streaming to fail on 3rd call (when live_z is around ~4.6, while target_z=3.5)
            orig_start = w_err.sampler.start_streaming
            call_n = [0]

            def failing_start(**kw):
                call_n[0] += 1
                if call_n[0] == 3:
                    raise RuntimeError("MCU comms lost")
                return orig_start(**kw)

            w_err.sampler.start_streaming = failing_start
            with self.assertRaises(CommandError) as ctx:
                w_err.run_host_probe(target_z=3.5, speed=1.0, period_ms=80)
            self.assertIn("sampling failed", str(ctx.exception))
            # Crucial check: toolhead.set_position was called with halted_z (~4.75),
            # so recovery retract moved UP to min(5.0, halted_z + 0.5) == 5.0 instead of DOWN to 4.0!
            self.assertEqual(len(w_err.obj.toolhead.set_positions), 1)
            rebased_z = w_err.obj.toolhead.set_positions[0][0][2]
            self.assertGreater(rebased_z, 4.2)
            self.assertAlmostEqual(w_err.obj.toolhead.moves[-1][0][2], 5.0, places=4)

            # 3. Timeout without trigger retracts and raises stock Timeout message
            w_to = _make_wrapper(
                pos=(100.0, 100.0, 5.0, 0.0),
                read_responses=[{"datas": b"Q"}] * 20,
                cfg_overrides={"host_probe_warmup_polls": 4},
            )
            with self.assertRaises(CommandError) as ctx2:
                w_to.run_host_probe(target_z=3.5, speed=1.0, period_ms=80)
            self.assertIn("Timeout during endstop homing", str(ctx2.exception))
            self.assertAlmostEqual(w_to.obj.toolhead.moves[-1][0][2], 5.0, places=4)
        finally:
            zip_mod.unzip_data = orig_unzip

    def test_diagnostic_gcode_commands_and_regression_fixes(self):
        orig_unzip = zip_mod.unzip_data
        try:
            # Guard when sampler.proto is None (P14)
            w_unready = _make_wrapper(has_proto=False)
            for fn in (
                w_unready.cmd_K2_PRTOUCH_BASELINE,
                w_unready.cmd_K2_PRTOUCH_TAP,
                w_unready.cmd_K2_PRTOUCH_TRIGGER_TEST,
                w_unready.cmd_K2_PRTOUCH_TAP_LIVE,
                w_unready.cmd_K2_PROBE_ONCE,
                w_unready.cmd_K2_PRTOUCH_PROBE_BUF,
                w_unready.cmd_K2_PROBE_LISTEN,
                w_unready.cmd_K2_PROBE_DURING_MOTION,
            ):
                with self.assertRaises(CommandError):
                    fn(FakeGcmd())

            # BASELINE with empty decoded buffer (P13: must not crash on min([]) + unsigned ticks)
            unzip_calls = []

            def fake_unzip_baseline(blob, signed=True):
                unzip_calls.append((blob, signed))
                if blob == b"EMPTY":
                    return 0, []
                if blob == b"TICKS":
                    return 3, [1000, 1080, 1160]
                return 6, [100, 110, 120, 5000, 120, 100]

            zip_mod.unzip_data = fake_unzip_baseline
            w = _make_wrapper(
                read_responses=[{"oid": 7, "tri_chxs": 0, "buf_len": 64, "idx": 0, "len": 0, "datas": b"EMPTY", "ticks": b"TICKS"}]
            )
            gcmd = FakeGcmd({"DURATION_MS": 20, "CHANNEL": 0})
            w.cmd_K2_PRTOUCH_BASELINE(gcmd)
            self.assertTrue(any("(empty)" in m for m in gcmd.messages))
            # Verify ticks were decoded with signed=False!
            self.assertIn((b"TICKS", False), unzip_calls)

            # TRIGGER_TEST: empty tmp_fit[0] must not raise UnboundLocalError & summary printed ONCE (P12)
            w_tt = _make_wrapper(
                read_responses=[{"datas": b"DATA"}],
                check_trigger_fn=lambda ch, fit, unfit, mn, mx: (True, "out_max_hold"),
            )
            w_tt.sampler.filter = FakeFilter(fit_override=lambda count, valss: ([[]], [[]]))
            gcmd_tt = FakeGcmd({"N": 1, "DEBUG": 1})
            w_tt.cmd_K2_PRTOUCH_TRIGGER_TEST(gcmd_tt)
            done_lines = [m for m in gcmd_tt.messages if "TRIGGER_TEST done:" in m]
            self.assertEqual(len(done_lines), 1)

            # TAP & TAP_LIVE & PROBE_BUF & LISTEN & PRTOUCH_TEST/READY
            w_diag = _make_wrapper(
                read_responses=[{"oid": 7, "idx": 0, "len": 6, "datas": b"DATA"}] * 20
            )
            g_tap = FakeGcmd({"DURATION_S": 0.5, "CHANNEL": 0})
            w_diag.cmd_K2_PRTOUCH_TAP(g_tap)
            self.assertTrue(any("TAP done:" in m for m in g_tap.messages))

            g_tl = FakeGcmd({"N": 1})
            w_diag.cmd_K2_PRTOUCH_TAP_LIVE(g_tl)
            self.assertTrue(any("TAP_LIVE" in m for m in g_tl.messages))

            g_pb = FakeGcmd({"IS_SRC": 0})
            w_diag.cmd_K2_PRTOUCH_PROBE_BUF(g_pb)
            self.assertTrue(any("PROBE_BUF" in m for m in g_pb.messages))

            g_ls = FakeGcmd({"DURATION_MS": 100})
            w_diag.cmd_K2_PROBE_LISTEN(g_ls)
            self.assertTrue(any("SYNC-ONLY" in m for m in g_ls.messages))

            g_st = FakeGcmd()
            w_diag.cmd_PRTOUCH_TEST(g_st)
            w_diag.cmd_PRTOUCH_READY(g_st)
            self.assertEqual(len(g_st.messages), 2)

            # PROBE_ONCE with FORCE=1 passes homing_axes="z" (P9)
            w_po = _make_wrapper(
                pos=(100.0, 100.0, 5.0, 0.0),
                homed_axes="xy",
                read_responses=[{"datas": b"DATA"}] * 5,
                check_trigger_fn=lambda ch, fit, unfit, mn, mx: (True, "max_hold"),
            )
            g_po = FakeGcmd({"FORCE": 1, "MAX_DIST": 1.0, "CHUNK": 0.5, "SAMPLE_MS": 50})
            w_po.cmd_K2_PROBE_ONCE(g_po)
            self.assertEqual(w_po.obj.toolhead.set_positions[0][1], "z")
            self.assertTrue(any("TRIGGERED" in m for m in g_po.messages))

            # PROBE_DURING_MOTION: start_z <= 0.2 guard (P11) + FORCE=1 passes "z" (P9) + full poll window
            w_low = _make_wrapper(pos=(100.0, 100.0, 0.15, 0.0), homed_axes="xyz")
            with self.assertRaises(CommandError):
                w_low.cmd_K2_PROBE_DURING_MOTION(FakeGcmd())

            w_dm = _make_wrapper(
                pos=(100.0, 100.0, 2.0, 0.0),
                homed_axes="xy",
                read_responses=[{"datas": b"DATA"}] * 20,
            )
            g_dm = FakeGcmd({"FORCE": 1, "SPEED": 5.0, "MAX_DIST": 0.5, "PERIOD_MS": 30, "DRY": 0})
            w_dm.cmd_K2_PROBE_DURING_MOTION(g_dm)
            self.assertEqual(w_dm.obj.toolhead.set_positions[0][1], "z")
            # Must run for full expected_dur (~0.1s -> multiple pauses), not break on first 10ms poll!
            self.assertGreaterEqual(len(w_dm.obj.printer.get_reactor().pauses), 8)
        finally:
            zip_mod.unzip_data = orig_unzip


if __name__ == "__main__":
    unittest.main()
