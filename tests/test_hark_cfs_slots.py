import importlib
import importlib.util
import json
import os
import pathlib
import sys
import tempfile
import time
import types
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def _load_hark_cfs_slots():
    assembled = ROOT / "klippy" / "extras" / "hark_cfs_slots.py"
    if assembled.is_file():
        if str(ROOT / "klippy") not in sys.path:
            sys.path.insert(0, str(ROOT / "klippy"))
        return importlib.import_module("extras.hark_cfs_slots")
    spec = importlib.util.spec_from_file_location(
        "hark_cfs_slots_under_test", ROOT / "k2-extras" / "hark_cfs_slots.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slots_mod = _load_hark_cfs_slots()


class FakeGcmdError(Exception):
    pass


class FakeGcmd:
    def __init__(self, params=None):
        self._params = {str(k).upper(): str(v) for k, v in (params or {}).items()}
        self.info = []

    def get_command_parameters(self):
        return dict(self._params)

    def get(self, name, default=None):
        if name in self._params:
            return self._params[name]
        if default is None and name not in self._params:
            # Mirror Klipper sentinel when no default is supplied for required param
            return None
        return default

    def get_int(self, name, default=None, minval=None, maxval=None):
        if name not in self._params:
            return default
        val = int(self._params[name])
        if minval is not None and val < minval:
            raise self.error(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise self.error(f"{name} > {maxval}")
        return val

    def get_float(self, name, default=None, minval=None, maxval=None):
        if name not in self._params:
            return default
        val = float(self._params[name])
        if minval is not None and val < minval:
            raise self.error(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise self.error(f"{name} > {maxval}")
        return val

    def respond_info(self, msg):
        self.info.append(msg)

    def error(self, msg):
        return FakeGcmdError(msg)


class FakeGcode:
    def __init__(self):
        self.commands = {}
        self.raw = []
        self.info = []

    def register_command(self, cmd, fn, desc=None):
        self.commands[cmd] = fn

    def respond_raw(self, msg):
        self.raw.append(msg)

    def respond_info(self, msg):
        self.info.append(msg)


class FakeReactor:
    NEVER = 1e18

    def monotonic(self):
        return 10.0

    def register_timer(self, cb, waketime=0.0):
        return (cb, waketime)

    def register_callback(self, cb, waketime=0.0):
        return (cb, waketime)


class FakePrinter:
    def __init__(self, gcode, reactor, cfs_fitted=True):
        self.gcode = gcode
        self.reactor = reactor
        self.cfs = types.SimpleNamespace(fitted=cfs_fitted)
        self.handlers = {}

    def lookup_object(self, name, default=None):
        if name == "gcode":
            return self.gcode
        if name == "k2_cfs":
            return self.cfs
        return default

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, event, cb):
        self.handlers.setdefault(event, []).append(cb)

    def fire(self, event):
        for cb in self.handlers.get(event, ()):
            cb()


class FakeConfig:
    def __init__(self, printer, values):
        self._printer = printer
        self._values = dict(values)

    def get_printer(self):
        return self._printer

    def get(self, key, default=None):
        return self._values.get(key, default)


class HarkCfsSlotsUdsLanesTest(unittest.TestCase):
    def _build_instance(self, tmpdir, extra_cfg=None, cfs_fitted=True):
        store_path = os.path.join(tmpdir, "hark_cfs_slots.json")
        box_dir = os.path.join(tmpdir, "box")
        os.makedirs(box_dir, exist_ok=True)
        with open(os.path.join(box_dir, "material_database.json"), "w", encoding="utf-8") as f:
            json.dump(
                {
                    "result": {
                        "list": [
                            {
                                "base": {
                                    "id": "01001",
                                    "name": "Hyper PLA",
                                    "brand": "Creality",
                                    "meterialType": "PLA",
                                    "minTemp": 190,
                                    "maxTemp": 230,
                                },
                                "kvParam": {
                                    "nozzle_temperature": "220",
                                    "hot_plate_temp": "55",
                                    "pressure_advance": "0.045",
                                    "filament_flow_ratio": "0.96",
                                },
                            }
                        ]
                    }
                },
                f,
            )
        with open(os.path.join(box_dir, "material_box_info.json"), "w", encoding="utf-8") as f:
            json.dump({"Material": {"info": [{"list": []}]}}, f)

        gcode = FakeGcode()
        reactor = FakeReactor()
        printer = FakePrinter(gcode, reactor, cfs_fitted=cfs_fitted)
        vals = {"store_path": store_path, "creality_dir": box_dir}
        if extra_cfg:
            vals.update(extra_cfg)
        cfg = FakeConfig(printer, vals)
        inst = slots_mod.HarkCfsSlots(cfg)
        return inst, printer, gcode

    def test_default_config_exposes_lanes_in_get_status_and_spawns_zero_http_threads(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            calls = []
            orig_urlopen = slots_mod.urllib.request.urlopen
            slots_mod.urllib.request.urlopen = lambda *a, **kw: calls.append((a, kw))
            try:
                inst, printer, _gcode = self._build_instance(tmpdir)
                self.assertEqual(inst.moonraker_url, "")
                self.assertIsNone(inst._lanes_thread)

                # Trigger klippy:ready and a slot update — zero poster threads & zero HTTP calls!
                printer.fire("klippy:ready")
                self.assertIsNone(inst._lanes_thread)
                self.assertEqual(calls, [])

                inst.cmd_CFS_SLOT_SET(
                    FakeGcmd({"SLOT": "A", "FILAMENT": "cr-01001", "COLOR": "FB8C00"})
                )
                self.assertIsNone(inst._lanes_thread)
                self.assertEqual(calls, [])

                status = inst.get_status(0.0)
                self.assertIn("lanes", status)
                self.assertEqual(status["lanes"], inst._lane_values())
                self.assertEqual(status["lanes"]["lane1"]["name"], "Hyper PLA")
                self.assertEqual(status["lanes"]["lane1"]["filament_id"], "OFCZsqXg")
                self.assertEqual(status["lanes"]["lane1"]["color"], "#FB8C00")
                self.assertEqual(status["lanes"]["lane1"]["nozzle_temp"], 220)
                self.assertEqual(status["lanes"]["lane2"]["name"], "")

                # Dynamic CFS discovery toggle (external spool E -> lane1 when unfitted)
                inst.cmd_CFS_SLOT_SET(
                    FakeGcmd({"SLOT": "E", "FILAMENT": "cr-01001", "COLOR": "FFFFFF"})
                )
                printer.cfs.fitted = False
                status_no_cfs = inst.get_status(1.0)
                self.assertEqual(status_no_cfs["lanes"], inst._lane_values())
                self.assertEqual(status_no_cfs["lanes"]["lane1"]["color"], "#FFFFFF")
                self.assertEqual(status_no_cfs["lanes"]["lane2"]["name"], "")
            finally:
                slots_mod.urllib.request.urlopen = orig_urlopen

    def test_explicit_moonraker_url_keeps_legacy_http_poster_working(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            posted = []

            def fake_urlopen(req, timeout=0):
                body = json.loads(req.data.decode("utf-8"))
                posted.append((req.full_url, body["namespace"], body["key"], body["value"]["name"]))

                class Resp:
                    def read(self):
                        return b"{}"

                return Resp()

            orig_urlopen = slots_mod.urllib.request.urlopen
            slots_mod.urllib.request.urlopen = fake_urlopen
            try:
                inst, printer, _ = self._build_instance(
                    tmpdir, extra_cfg={"moonraker_url": "http://127.0.0.1:7126/"}
                )
                self.assertEqual(inst.moonraker_url, "http://127.0.0.1:7126")
                inst.cmd_CFS_SLOT_SET(
                    FakeGcmd({"SLOT": "B", "FILAMENT": "cr-01001", "COLOR": "1E88E5"})
                )
                printer.fire("klippy:ready")
                deadline = time.monotonic() + 2.0
                while inst._lanes_thread is not None and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertIsNone(inst._lanes_thread)
            finally:
                slots_mod.urllib.request.urlopen = orig_urlopen

            by_key = {k: (url, ns, name) for url, ns, k, name in posted}
            self.assertIn("lane2", by_key)
            self.assertEqual(
                by_key["lane2"],
                ("http://127.0.0.1:7126/server/database/item", "lane_data", "Hyper PLA"),
            )


if __name__ == "__main__":
    unittest.main()
