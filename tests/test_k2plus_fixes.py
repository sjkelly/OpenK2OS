import importlib.util
import os
import pathlib
import re
import shlex
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).parents[1]
EXTRAS = ROOT / "klippy" / "extras"


def _load_extra(name):
    if "extras" not in sys.modules:
        pkg = types.ModuleType("extras")
        pkg.__path__ = [str(EXTRAS)]
        sys.modules["extras"] = pkg
    spec = importlib.util.spec_from_file_location(
        "extras." + name, EXTRAS / (name + ".py")
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules["extras." + name] = mod
    spec.loader.exec_module(mod)
    return mod


class K2PlusConfigFixesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg_path = ROOT / "config" / "mainline_stage2_k2plus.cfg"
        cls.cfg = cls.cfg_path.read_text(encoding="utf-8")

    def test_generated_k2plus_cfg_matches_script(self):
        spec = importlib.util.spec_from_file_location(
            "make_k2plus_cfg", ROOT / "tools" / "k2plus" / "make_k2plus_cfg.py"
        )
        gen = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gen)
        base = (ROOT / "config" / "mainline_stage2.cfg").read_text(encoding="utf-8")
        self.assertEqual(gen.apply(base), self.cfg)

    def test_pa_cal_run_uses_k2plus_chute_x(self):
        self.assertIn("params.XA|default(133)|float", self.cfg)
        self.assertIn("params.XB|default(147)|float", self.cfg)
        self.assertNotIn("params.XA|default(113)", self.cfg)
        self.assertNotIn("params.XB|default(127)", self.cfg)

    def test_start_print_allows_120c_bed(self):
        self.assertIn("bed_temp > 120", self.cfg)
        self.assertIn("START_PRINT BED_TEMP must be 0-120C", self.cfg)
        self.assertNotIn("bed_temp > 110", self.cfg)

    def test_resonance_tester_uses_k2plus_center(self):
        self.assertIn("probe_points: 175, 175, 175", self.cfg)
        self.assertNotIn("probe_points: 130, 130, 130", self.cfg)

    def test_input_shaper_uses_k2plus_1180_defaults(self):
        self.assertIn("shaper_freq_x: 50.8", self.cfg)
        self.assertIn("shaper_freq_y: 23.6", self.cfg)

    def test_line_purge_uses_350mm_bed_span(self):
        self.assertEqual(self.cfg.count("345 - total"), 2)
        self.assertNotIn("250 - total", self.cfg)

    def test_extruder_high_temp_pid_values_match_k2plus(self):
        self.assertIn("high_temp_value: 280", self.cfg)
        self.assertIn("pid_Kp_high_temp: 16.443", self.cfg)
        self.assertIn("pid_Ki_high_temp: 1.370", self.cfg)
        self.assertIn("pid_Kd_high_temp: 49.329", self.cfg)

    def test_extruder_fan_defined_and_toggled_in_both_configs(self):
        for path in (
            ROOT / "config" / "mainline_stage2.cfg",
            ROOT / "config" / "mainline_stage2_k2plus.cfg",
        ):
            text = path.read_text(encoding="utf-8")
            self.assertRegex(
                text,
                r"(?ms)^\[output_pin extruder_fan\]\n"
                r"pin:\s*nozzle_mcu:PB1\n"
                r"value:\s*0\n"
                r"shutdown_value:\s*0\b",
            )
            self.assertIn("SET_PIN PIN=extruder_fan VALUE=1", text)
            self.assertIn("SET_PIN PIN=extruder_fan VALUE=0", text)
            # homing_override must turn extruder_fan off before Z homing
            homing = re.search(
                r"(?ms)^\[homing_override\]\n(.*?)(?=^\[)", text
            ).group(1)
            self.assertIn("SET_PIN PIN=extruder_fan VALUE=0", homing)
            self.assertLess(
                homing.index("SET_PIN PIN=extruder_fan VALUE=0"),
                homing.index("PRTOUCH_HOME_Z"),
            )

    def test_heater_max_temp_has_pid_overshoot_headroom(self):
        cases = [
            (ROOT / "config" / "mainline_stage2.cfg", 110, 350),
            (ROOT / "config" / "mainline_stage2_k2plus.cfg", 120, 350),
        ]
        for path, bed_cap, ext_cap in cases:
            text = path.read_text(encoding="utf-8")
            ext = re.search(r"(?ms)^\[extruder\]\n(.*?)(?=^\[)", text).group(1)
            bed = re.search(r"(?ms)^\[heater_bed\]\n(.*?)(?=^\[)", text).group(1)
            ext_max = float(re.search(r"^max_temp:\s*([0-9.]+)", ext, re.M).group(1))
            bed_max = float(re.search(r"^max_temp:\s*([0-9.]+)", bed, re.M).group(1))
            self.assertGreaterEqual(ext_max, ext_cap + 15, path.name)
            self.assertGreaterEqual(bed_max, bed_cap + 15, path.name)
            self.assertEqual(ext_max, 390.0, path.name)
            self.assertEqual(bed_max, 135.0, path.name)

    def test_k2plus_screws_tilt_adjust_configured(self):
        import jinja2

        sec = re.search(
            r"(?ms)^\[screws_tilt_adjust\]\n(.*?)(?=^\[)", self.cfg
        ).group(1)
        self.assertIn("screw1: 45, 28", sec)
        self.assertIn("screw2: 307, 28", sec)
        self.assertIn("screw3: 307, 314", sec)
        self.assertIn("screw4: 45, 314", sec)
        self.assertIn("screw_thread: CW-M4", sec)
        # Wrapper runs Z_TILT_ADJUST when not yet applied, skips with SKIP_Z_TILT=1
        macro = re.search(
            r"(?ms)^\[gcode_macro SCREWS_TILT_CALCULATE\]\n(.*?)(?=^\[)", self.cfg
        ).group(1)
        body = "\n".join(
            l.strip() for l in macro.split("gcode:\n", 1)[1].splitlines() if l.strip()
        )
        env = jinja2.Environment('{%', '%}', '{', '}')
        p = {
            "toolhead": {"homed_axes": "xyz"},
            "z_tilt": {"applied": False},
        }
        out = [
            l.strip()
            for l in env.from_string(body).render(
                printer=p, params={"MAX_DEVIATION": "0.05"}
            ).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertEqual(
            out, ["Z_TILT_ADJUST", "_SCREWS_TILT_CALCULATE_BASE MAX_DEVIATION=0.05"]
        )
        out_skip = [
            l.strip()
            for l in env.from_string(body).render(
                printer=p, params={"SKIP_Z_TILT": "1", "MAX_DEVIATION": "0.05"}
            ).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertEqual(
            out_skip, ["_SCREWS_TILT_CALCULATE_BASE MAX_DEVIATION=0.05"]
        )

    def test_chamber_fan_loop_interlocks_with_active_ptc_heating(self):
        import jinja2

        sec = re.search(
            r"(?ms)^\[delayed_gcode _CHAMBER_FAN_LOOP\]\n(.*?)(?=^\[)", self.cfg
        ).group(1)
        body = "\n".join(
            l.strip() for l in sec.split("gcode:\n", 1)[1].splitlines() if l.strip()
        )
        env = jinja2.Environment('{%', '%}', '{', '}')
        # Active PTC heating at 50C with chamber at 53C must NOT turn exhaust_fan on
        p_ptc = {
            "gcode_macro _CHAMBER_FAN": {
                "vent": 0, "manual": 0, "target": 50, "on": 0, "default_target": 35,
            },
            "print_stats": {"state": "printing"},
            "temperature_sensor chamber_temperature": {"temperature": 53.0},
            "hark_chamber": {"requested": 50.0},
        }
        out_ptc = [
            l.strip()
            for l in env.from_string(body).render(printer=p_ptc).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertNotIn("SET_FAN_SPEED FAN=exhaust_fan SPEED=1", out_ptc)

        # If exhaust was already on when PTC starts heating, it turns off
        p_ptc["gcode_macro _CHAMBER_FAN"]["on"] = 1
        out_stop = [
            l.strip()
            for l in env.from_string(body).render(printer=p_ptc).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertIn("SET_FAN_SPEED FAN=exhaust_fan SPEED=0", out_stop)

        # When PTC is off (PLA at 35C, chamber 38C), exhaust vents normally
        p_pla = {
            "gcode_macro _CHAMBER_FAN": {
                "vent": 0, "manual": 0, "target": 35, "on": 0, "default_target": 35,
            },
            "print_stats": {"state": "printing"},
            "temperature_sensor chamber_temperature": {"temperature": 38.0},
            "hark_chamber": {"requested": 0.0},
        }
        out_pla = [
            l.strip()
            for l in env.from_string(body).render(printer=p_pla).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertIn("SET_FAN_SPEED FAN=exhaust_fan SPEED=1", out_pla)

    def test_k2plus_m191_bed_assist_and_restore(self):
        import jinja2

        sec = re.search(
            r"(?ms)^\[gcode_macro M191\]\n(.*?)(?=^\[)", self.cfg
        ).group(1)
        body = "\n".join(
            l.strip() for l in sec.split("gcode:\n", 1)[1].splitlines() if l.strip()
        )
        env = jinja2.Environment('{%', '%}', '{', '}')
        p = {
            "hark_chamber": {"enabled": True, "min_heat_target": 40.0},
            "print_stats": {"state": "printing", "print_duration": 0.0},
            "heater_bed": {"target": 80.0},
        }
        out = [
            l.strip()
            for l in env.from_string(body).render(printer=p, params={"S": "55"}).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertIn("M140 S105", out)
        self.assertIn("SET_FAN_SPEED FAN=auxiliary_fan SPEED=0.6", out)
        self.assertIn("CHAMBER_HEAT TARGET=55.0 WAIT=1", out)
        self.assertIn("SET_FAN_SPEED FAN=auxiliary_fan SPEED=0", out)
        self.assertIn("M140 S80.0", out)
        self.assertLess(out.index("M140 S105"), out.index("CHAMBER_HEAT TARGET=55.0 WAIT=1"))
        self.assertLess(out.index("CHAMBER_HEAT TARGET=55.0 WAIT=1"), out.index("M140 S80.0"))

        # Mid-print M191 must NOT touch bed target or aux fan
        p["print_stats"]["print_duration"] = 120.0
        out_mid = [
            l.strip()
            for l in env.from_string(body).render(printer=p, params={"S": "55"}).splitlines()
            if l.strip() and not l.strip().startswith("#")
        ]
        self.assertNotIn("M140 S105", out_mid)
        self.assertNotIn("SET_FAN_SPEED FAN=auxiliary_fan SPEED=0.6", out_mid)
        self.assertIn("CHAMBER_HEAT TARGET=55.0 WAIT=1", out_mid)

    def test_mcu_temp_sensors_and_pa0_pin_exclusivity(self):
        base = (ROOT / "config" / "mainline_stage2.cfg").read_text(encoding="utf-8")
        for label, text in (("f021", base), ("k2plus", self.cfg)):
            self.assertIn("[temperature_sensor mcu_temp]", text, label)
            self.assertIn("[temperature_sensor nozzle_mcu_temp]", text, label)
            self.assertIn("sensor_mcu: nozzle_mcu", text, label)
        # F021 has board_dissipation_fan on PA0; K2 Plus strips it because PA0 is exhaust_fan
        self.assertIn("[output_pin board_dissipation_fan]\npin: PA0", base)
        self.assertNotIn("[output_pin board_dissipation_fan]", self.cfg)
        self.assertIn("[multi_pin exhaust_fan_pins]\npins: PA0", self.cfg)

    def test_temperature_mcu_supports_gd32f303_family(self):
        if not (ROOT / "klippy" / "extras" / "temperature_mcu.py").is_file():
            self.skipTest("requires assembled test-tree")
        sys.path.insert(0, str(ROOT / "klippy"))
        tmcu = _load_extra("temperature_mcu")
        for chip in ("gd32f303xe", "gd32f303xb"):
            sensor = tmcu.PrinterTemperatureMCU.__new__(tmcu.PrinterTemperatureMCU)
            sensor.temp1 = sensor.temp2 = sensor.adc1 = sensor.adc2 = None
            sensor.min_temp, sensor.max_temp = -30.0, 100.0
            fake_mcu = types.SimpleNamespace(
                get_name=lambda: "mcu",
                get_constants=lambda c=chip: {"MCU": c},
                lookup_query_command=lambda *a, **k: None,
            )
            sensor.mcu_adc = types.SimpleNamespace(
                get_mcu=lambda m=fake_mcu: m,
                setup_adc_sample=lambda *a, **k: None,
            )
            sensor.diag_helper = types.SimpleNamespace(
                setup_diag_minmax=lambda *a, **k: None
            )
            sensor.printer = types.SimpleNamespace(config_error=RuntimeError)
            sensor.handle_mcu_identify()
            self.assertAlmostEqual(sensor.calc_temp(1.45 / 3.3), 25.0, places=5)
            self.assertLess(sensor.slope, 0.0)

    def test_slicer_compatibility_and_calibration_macros(self):
        import jinja2

        env = jinja2.Environment('{%', '%}', '{', '}')

        def _render(name, pstate, params=None, rawparams=""):
            m = re.search(
                r"(?ms)^\[gcode_macro %s\]\n(.*?)(?=^\[)" % name, self.cfg
            )
            self.assertIsNotNone(m, name)
            body = "\n".join(
                l.strip()
                for l in m.group(1).split("gcode:\n", 1)[1].splitlines()
                if l.strip()
            )
            out = env.from_string(body).render(
                printer=pstate, params=params or {}, rawparams=rawparams
            )
            return [
                l.strip() for l in out.splitlines()
                if l.strip() and not l.strip().startswith("#")
            ]

        p = {
            "gcode_macro SILENT_MODE": {"on": 0},
            "toolhead": {"homed_axes": "xyz"},
            "hark_maintenance": {},
        }
        self.assertEqual(
            _render("M205", p, {"X": "12", "Y": "8"}),
            ["SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=8.0"],
        )
        p["gcode_macro SILENT_MODE"]["on"] = 1
        self.assertEqual(
            _render("M205", p, {"X": "12"}),
            ["SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=5.0"],
        )
        self.assertEqual(
            _render("M900", p, {"K": "0.045"}),
            ["SET_PRESSURE_ADVANCE ADVANCE=0.045"],
        )
        self.assertEqual(
            _render("G29", p, rawparams="ADAPTIVE=1"),
            ["BED_MESH_CLEAR", "BED_MESH_CALIBRATE ADAPTIVE=1"],
        )
        self.assertEqual(
            _render("NOZZLE_PID_HIGH", p),
            ["M106 S102", "PID_CALIBRATE HEATER=extruder TARGET=290.0", "M107"],
        )
        self.assertEqual(
            _render("BEDPID", p, {"TARGET": "80"}),
            ["PID_CALIBRATE HEATER=heater_bed TARGET=80.0"],
        )
        self.assertEqual(
            _render("INPUTSHAPER", p),
            ["SHAPER_CALIBRATE", "MAINTENANCE_DONE ITEM=shaper_calibrate"],
        )

    def test_k2plus_kinematic_limits_match_stock_f008(self):
        pr = re.search(r"(?ms)^\[printer\]\n(.*?)(?=^\[)", self.cfg).group(1)
        self.assertIn("max_accel: 30000", pr)
        self.assertIn("max_z_velocity: 30", pr)
        self.assertIn("max_z_accel: 1000", pr)
        self.assertIn("SET_VELOCITY_LIMIT ACCEL=30000 MINIMUM_CRUISE_RATIO=0.0", self.cfg)
        self.assertNotIn("M204 S20000", self.cfg)


class BeltTensionSafetyTest(unittest.TestCase):
    def test_parks_at_purge_safe_y_lifts_z_and_disables_only_xy(self):
        _load_extra("k2_motor_proto")
        bt = _load_extra("k2_belt_tension")

        scripts = []

        class FakeToolhead:
            def get_status(self, et):
                return {
                    "homed_axes": "xyz",
                    "position": (175.0, 175.0, 2.0, 0.0),
                    "axis_minimum": (-10.0, -6.2, -10.0, 0.0),
                    "axis_maximum": (352.5, 400.0, 360.0, 0.0),
                }

        class FakeConfig:
            def __init__(self, printer):
                self._p = printer

            def get_printer(self):
                return self._p

            def getint(self, name, default=None, **kw):
                return default

            def getfloat(self, name, default=None, **kw):
                return default

        reactor = types.SimpleNamespace(monotonic=lambda: 0.0, pause=lambda t: None)
        gcode = types.SimpleNamespace(
            register_command=lambda *a, **k: None,
            run_script_from_command=lambda s: scripts.append(s),
        )
        cfs = types.SimpleNamespace(purge_safe_y=345.0)
        toolhead = FakeToolhead()
        objs = {"gcode": gcode, "toolhead": toolhead, "k2_cfs": cfs}
        printer = types.SimpleNamespace(
            get_reactor=lambda: reactor,
            lookup_object=lambda n, d=None: objs.get(n, d),
            register_event_handler=lambda *a: None,
            command_error=Exception,
        )
        mod = bt.K2BeltTension(FakeConfig(printer))
        mod._tighten = lambda axis, target, gcmd: target
        mod.read = lambda axis: {
            "hw": "0102", "sw": "0304", "place": 100,
            "idle_adc": 500000, "full_adc": 560000, "adc": 500000,
            "tension": 140.0, "calibrated": True, "ok": True,
        }

        class FakeGcmd:
            def get_int(self, name, default=0, **kw):
                return 1 if name == "CONFIRM" else default

            def get(self, name, default=""):
                return "X" if name == "AXES" else default

            def get_float(self, name, default=0.0, **kw):
                return default

            def respond_info(self, msg):
                pass

            def error(self, msg):
                return Exception(msg)

        mod.cmd_BELT_TENSION(FakeGcmd())

        # Z lifted before parking because Z=2.0 < 10
        self.assertIn("G1 Z10 F600", scripts)
        # Park Y clamped to purge_safe_y (345.0), NOT amax[1] - 20 = 380.0
        park_moves = [s for s in scripts if s.startswith("G1 X") and "Y" in s]
        self.assertEqual(len(park_moves), 1)
        self.assertIn("Y345.0", park_moves[0])
        self.assertNotIn("Y380.0", park_moves[0])
        # Never emits global M84; disables X and Y only so Z/Z1 stay powered
        self.assertNotIn("M84", scripts)
        self.assertIn("SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0", scripts)
        self.assertIn("SET_STEPPER_ENABLE STEPPER=stepper_y ENABLE=0", scripts)


class HarkUpdateShellQuoteTest(unittest.TestCase):
    def test_cmd_okl_update_quotes_shell_metacharacters(self):
        hu = _load_extra("hark_update")

        class FakeConfig:
            def __init__(self, printer):
                self._p = printer

            def get_printer(self):
                return self._p

            def get(self, name, default=None):
                if name == "repo":
                    return "owner/repo$(touch /tmp/pwn)"
                return default

            def getfloat(self, name, default=0.0, **kw):
                return default

            def getboolean(self, name, default=False):
                return default

        reactor = types.SimpleNamespace(monotonic=lambda: 0.0)
        gcode = types.SimpleNamespace(
            register_command=lambda *a, **k: None,
            respond_raw=lambda s: None,
        )
        printer = types.SimpleNamespace(
            get_reactor=lambda: reactor,
            lookup_object=lambda n, d=None: gcode if n == "gcode" else d,
            register_event_handler=lambda *a: None,
        )
        mod = hu.HarkUpdate(FakeConfig(printer))
        evil_tag = "v1.0.0; rm -rf / # 'quoted'"
        mod.status["latest"] = evil_tag
        mod.status["update_available"] = True

        gcmd = types.SimpleNamespace(
            get_int=lambda name, default=0, **kw: 1 if name == "CONFIRM" else default,
            respond_info=lambda m: None,
            error=lambda m: Exception(m),
        )

        captured = {}

        def fake_popen(cmd, **kw):
            captured["cmd"] = cmd
            return types.SimpleNamespace()

        with tempfile.NamedTemporaryFile() as tmp_log:
            with mock.patch.object(hu, "UPDATE_LOG", tmp_log.name), \
                 mock.patch.object(hu.subprocess, "Popen", side_effect=fake_popen):
                mod.cmd_OKL_UPDATE(gcmd)

        shell_script = captured["cmd"][2]
        expected_url = (
            "https://raw.githubusercontent.com/owner/repo$(touch /tmp/pwn)/"
            + evil_tag
            + "/install.sh"
        )
        self.assertIn(shlex.quote(expected_url), shell_script)
        self.assertIn("OKL_REF=" + shlex.quote(evil_tag), shell_script)
        # Ensure URL is passed via sys.argv[1], never interpolated into Python source
        self.assertIn("u.urlopen(sys.argv[1]", shell_script)


class ScriptAndNginxFixesTest(unittest.TestCase):
    def test_switch_to_mainline_checks_chelper_init_py(self):
        text = (ROOT / "switch-to-mainline.sh").read_text(encoding="utf-8")
        self.assertIn('klippy/chelper/__init__.py', text)

    def test_nginx_4409_has_webcam_location(self):
        text = (ROOT / "system-nginx.conf").read_text(encoding="utf-8")
        idx = text.index("listen 4409;")
        block_4409 = text[idx:]
        self.assertIn("location /webcam/", block_4409)
        self.assertIn("proxy_pass http://k2cam/;", block_4409)
        self.assertIn("proxy_read_timeout 600s;", block_4409)

    def test_k2cam_init_pins_cpu0_and_nice(self):
        text = (ROOT / "system" / "k2cam.init").read_text(encoding="utf-8")
        self.assertIn("/mnt/UDISK/k2cam/k2cam", text)
        self.assertIn("/usr/bin/taskset 0x1", text)
        self.assertIn("/bin/nice -n 10", text)

    def test_k2plus_overrides_example_defaults(self):
        text = (ROOT / "config" / "k2plus-overrides.example.cfg").read_text(encoding="utf-8")
        self.assertIn("[hark_update]", text)
        self.assertIn("check_interval: 0", text)
        self.assertIn("notify: False", text)
        self.assertIn("variable_scrub_strip: False", text)
        self.assertIn("#probe_arm_below_z: 1.50", text)


class HardenOpenRoundTripTest(unittest.TestCase):
    def test_apply_audit_idempotent_and_restore_round_trip(self):
        script = ROOT / "system" / "harden-open.sh"
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td) / "root"
            backup = pathlib.Path(td) / "backup"
            # Populate fake OpenWrt 1.1.8.0 rootfs
            for rel in (
                "usr/bin/app-server",
                "usr/bin/web-server",
                "usr/bin/wifi-server",
                "usr/bin/webrtc",
                "usr/bin/master-server",
                "usr/bin/upgrade-server",
                "usr/bin/Monitor",
                "usr/bin/display-server",
                "usr/bin/audio-server",
                "usr/bin/wipe_data",
                "usr/bin/device_manager",
                "usr/bin/cam_app",
                "usr/bin/cam_sub_app",
                "usr/bin/webrtc_local",
                "usr/bin/auto_uvc.sh",
                "usr/bin/log_main",
                "usr/bin/report.sh",
                "usr/bin/yolo_attention",
                "usr/bin/ai_engine",
                "usr/bin/EMdetection",
                "usr/bin/cam_util",
                "usr/bin/burn-server",
                "usr/bin/ai_capture",
                "usr/bin/detection",
                "usr/bin/pit_server",
                "usr/bin/factory_stress_test.sh",
                "usr/bin/klipper_mcu",
                "usr/bin/keybox",
                "usr/bin/mcu_util",
                "usr/lib/libcrealitycloud.so",
                "usr/lib/libalibabacloud-oss-cpp-sdk.so",
                "usr/lib/liboss_c_sdk.so.3.0.0",
                "usr/lib/libvod_sdk.so.3.0.0",
                "usr/lib/libai_capture.so",
                "usr/lib/libncnn_yolov5.so",
                "usr/lib/libpaho-mqtt3a.so.1.3.1",
            ):
                p = root / rel
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text("fake:" + rel, encoding="utf-8")

            (root / "etc" / "rc.d").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "init.d").mkdir(parents=True, exist_ok=True)
            for link, target in (
                ("S99app", "../init.d/app"),
                ("S97webrtc", "../init.d/webrtc"),
                ("S99mdns", "../init.d/mdns"),
                ("S80adbd", "../init.d/adbd"),
                ("S96wipe_data", "../init.d/wipe_data"),
                ("S15device_manager", "../init.d/device_manager"),
                ("S16refresh_device_status", "../init.d/refresh_device_status"),
                ("S55klipper", "../init.d/klipper"),
                ("S54klipper_mcu", "../init.d/klipper_mcu"),
                ("S60dbus", "../init.d/dbus"),
                ("S50cron", "../init.d/cron"),
                ("S50tee-supplicant", "../init.d/tee-supplicant"),
            ):
                os.symlink(target, root / "etc" / "rc.d" / link)

            orig_sys = (
                "config system\n"
                "\toption hostname 'creality'\n\n"
                "config timeserver 'ntp'\n"
                "\tlist server 'ntp5.aliyun.com'\n"
                "\tlist server '0.openwrt.pool.ntp.org'\n"
                "\tlist server '0.cn.pool.ntp.org'\n"
                "\toption enable '1'\n"
                "\toption enable_server '0'\n"
            )
            (root / "etc" / "config").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "config" / "system").write_text(orig_sys, encoding="utf-8")

            orig_fstab = (
                "config 'mount'\n"
                "\toption  target\t\t'/boot'\n"
                "\toption\tdevice\t\t'/dev/by-name/boot'\n"
                "\toption\toptions\t\t'ro,sync'\n"
                "\toption\tenabled\t\t'1'\n\n"
                "config 'mount'\n"
                "\toption  target\t\t'/mnt/UDISK'\n"
                "\toption\tdevice\t\t'/dev/by-name/UDISK'\n"
                "\toption\toptions\t\t'rw,sync'\n"
                "\toption\tenabled\t\t'1'\n\n"
                "config 'mount'\n"
                "\toption  target\t\t'/overlay'\n"
                "\toption\tdevice\t\t'/dev/by-name/rootfs_data'\n"
                "\toption\toptions\t\t'rw,sync'\n"
                "\toption\tenabled\t\t'1'\n\n"
                "config 'mount'\n"
                "\toption  target\t\t'/mnt/exUDISK'\n"
                "\toption\tdevice\t\t'/dev/sda1'\n"
                "\toption\toptions\t\t'rw,async'\n"
                "\toption\tenabled\t\t'1'\n"
            )
            (root / "etc" / "config" / "fstab").write_text(orig_fstab, encoding="utf-8")

            orig_v4l = (
                '[ "$ACTION" = "bind" ] && {\n'
                '    if [ "$DEVICENAME" = "3-1:1.0" ]; then\n'
                '        ln -s /dev/$node /dev/v4l/by-id/main-$node\n'
                '        MDEV=main-$node ACTION=add /usr/bin/auto_uvc.sh &\n'
                '    fi\n'
                '}\n'
                '[ "$ACTION" = "unbind" ] && {\n'
                '    MDEV=${node_path##*/} ACTION=remove /usr/bin/auto_uvc.sh\n'
                '    rm -f $node_path\n'
                '}\n'
            )
            (root / "etc" / "hotplug.d" / "usb").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "hotplug.d" / "usb" / "60-v4l").write_text(orig_v4l, encoding="utf-8")

            orig_hosts = "127.0.0.1 localhost\n"
            (root / "etc" / "hosts").write_text(orig_hosts, encoding="utf-8")

            env = dict(os.environ, OKL_ROOT=str(root))

            # Audit fails before hardening
            pre = subprocess.run(
                ["sh", str(script), "audit"], env=env, capture_output=True, text=True
            )
            self.assertNotEqual(pre.returncode, 0)

            # Apply hardening
            res = subprocess.run(
                ["sh", str(script), "apply", str(backup)],
                env=env, capture_output=True, text=True
            )
            self.assertEqual(res.returncode, 0, msg=res.stdout + res.stderr)

            # Audit passes after hardening
            aud = subprocess.run(
                ["sh", str(script), "audit"], env=env, capture_output=True, text=True
            )
            self.assertEqual(aud.returncode, 0, msg=aud.stdout + aud.stderr)

            # Check concrete changes
            self.assertFalse((root / "usr" / "bin" / "app-server").exists())
            self.assertFalse((root / "usr" / "bin" / "wipe_data").exists())
            self.assertFalse((root / "usr" / "bin" / "device_manager").exists())
            self.assertFalse((root / "usr" / "bin" / "cam_app").exists())
            self.assertFalse((root / "usr" / "bin" / "cam_sub_app").exists())
            self.assertFalse((root / "usr" / "bin" / "webrtc_local").exists())
            self.assertFalse((root / "usr" / "bin" / "auto_uvc.sh").exists())
            self.assertFalse((root / "usr" / "bin" / "log_main").exists())
            self.assertFalse((root / "usr" / "bin" / "report.sh").exists())
            self.assertFalse((root / "usr" / "bin" / "yolo_attention").exists())
            self.assertFalse((root / "usr" / "bin" / "ai_engine").exists())
            self.assertFalse((root / "usr" / "bin" / "EMdetection").exists())
            self.assertFalse((root / "usr" / "bin" / "burn-server").exists())
            self.assertFalse((root / "usr" / "bin" / "klipper_mcu").exists())
            self.assertFalse((root / "usr" / "lib" / "libcrealitycloud.so").exists())
            self.assertFalse((root / "usr" / "lib" / "liboss_c_sdk.so.3.0.0").exists())
            self.assertFalse((root / "usr" / "lib" / "libvod_sdk.so.3.0.0").exists())
            self.assertFalse((root / "usr" / "lib" / "libai_capture.so").exists())
            self.assertFalse((root / "usr" / "lib" / "libncnn_yolov5.so").exists())
            # Boot-required hardware helpers must never be removed
            self.assertTrue((root / "usr" / "bin" / "keybox").is_file())
            self.assertTrue((root / "usr" / "bin" / "mcu_util").is_file())
            self.assertTrue((root / "etc" / "init.d" / "wifi-open").is_file())
            self.assertTrue((root / "etc" / "rc.d" / "S21wifi-open").is_symlink())
            self.assertTrue((root / "etc" / "init.d" / "tune-open").is_file())
            self.assertTrue((root / "etc" / "rc.d" / "S85tune-open").is_symlink())
            self.assertTrue((root / "etc" / "sysctl.d" / "99-k2-openklipper.conf").is_file())
            self.assertTrue((root / "mnt" / "UDISK" / ".system" / "ram-logs").is_file())
            self.assertFalse((root / "etc" / "rc.d" / "S99app").exists())
            self.assertFalse((root / "etc" / "rc.d" / "S55klipper").exists())
            self.assertFalse((root / "etc" / "rc.d" / "S54klipper_mcu").exists())
            self.assertFalse((root / "etc" / "rc.d" / "S15device_manager").exists())
            sys_after = (root / "etc" / "config" / "system").read_text(encoding="utf-8")
            self.assertNotIn("aliyun", sys_after)
            self.assertNotIn("0.cn.pool.ntp.org", sys_after)
            self.assertIn("pool.ntp.org", sys_after)
            hosts_after = (root / "etc" / "hosts").read_text(encoding="utf-8")
            self.assertIn("mqtt.crealitycloud.com", hosts_after)
            fstab_after = (root / "etc" / "config" / "fstab").read_text(encoding="utf-8")
            self.assertIn("'rw,noatime,nodiratime,commit=60,data=ordered'", fstab_after)
            self.assertIn("'rw,noatime,nodiratime,commit=60'", fstab_after)
            self.assertIn("'ro,sync'", fstab_after)
            self.assertIn("'rw,async'", fstab_after)
            v4l_after = (root / "etc" / "hotplug.d" / "usb" / "60-v4l").read_text(encoding="utf-8")
            self.assertIn("ln -s /dev/$node /dev/v4l/by-id/main-$node", v4l_after)
            self.assertIn("# K2-OPENKLIPPER-DISABLED: MDEV=main-$node", v4l_after)
            self.assertIn('DEVPATH#*4101000.', v4l_after)

            # Second apply is idempotent (no duplicate sinkhole blocks or comments)
            res2 = subprocess.run(
                ["sh", str(script), "apply", str(backup)],
                env=env, capture_output=True, text=True
            )
            self.assertEqual(res2.returncode, 0, msg=res2.stdout + res2.stderr)
            hosts_after2 = (root / "etc" / "hosts").read_text(encoding="utf-8")
            self.assertEqual(hosts_after2.count("# BEGIN K2-OPENKLIPPER SINKHOLE"), 1)
            self.assertEqual(
                (root / "etc" / "hotplug.d" / "usb" / "60-v4l").read_text(encoding="utf-8"),
                v4l_after,
            )
            self.assertEqual(
                (root / "etc" / "config" / "fstab").read_text(encoding="utf-8"),
                fstab_after,
            )

            # Restore brings stock state back cleanly
            rest = subprocess.run(
                ["sh", str(script), "restore", str(backup)],
                env=env, capture_output=True, text=True
            )
            self.assertEqual(rest.returncode, 0, msg=rest.stdout + rest.stderr)
            self.assertTrue((root / "usr" / "bin" / "app-server").is_file())
            self.assertTrue((root / "usr" / "bin" / "wipe_data").is_file())
            self.assertTrue((root / "usr" / "bin" / "device_manager").is_file())
            self.assertTrue((root / "usr" / "bin" / "cam_app").is_file())
            self.assertTrue((root / "usr" / "bin" / "cam_sub_app").is_file())
            self.assertTrue((root / "usr" / "bin" / "webrtc_local").is_file())
            self.assertTrue((root / "usr" / "bin" / "auto_uvc.sh").is_file())
            self.assertTrue((root / "usr" / "bin" / "log_main").is_file())
            self.assertTrue((root / "usr" / "bin" / "report.sh").is_file())
            self.assertTrue((root / "usr" / "bin" / "yolo_attention").is_file())
            self.assertTrue((root / "usr" / "bin" / "klipper_mcu").is_file())
            self.assertTrue((root / "usr" / "lib" / "libcrealitycloud.so").is_file())
            self.assertTrue((root / "usr" / "lib" / "liboss_c_sdk.so.3.0.0").is_file())
            self.assertTrue((root / "usr" / "lib" / "libvod_sdk.so.3.0.0").is_file())
            self.assertTrue((root / "usr" / "lib" / "libncnn_yolov5.so").is_file())
            self.assertFalse((root / "etc" / "init.d" / "wifi-open").exists())
            self.assertFalse((root / "etc" / "rc.d" / "S21wifi-open").exists())
            self.assertFalse((root / "etc" / "init.d" / "tune-open").exists())
            self.assertFalse((root / "etc" / "rc.d" / "S85tune-open").exists())
            self.assertFalse((root / "etc" / "sysctl.d" / "99-k2-openklipper.conf").exists())
            self.assertFalse((root / "mnt" / "UDISK" / ".system" / "ram-logs").exists())
            self.assertTrue((root / "etc" / "rc.d" / "S99app").is_symlink())
            self.assertTrue((root / "etc" / "rc.d" / "S55klipper").is_symlink())
            self.assertTrue((root / "etc" / "rc.d" / "S54klipper_mcu").is_symlink())
            self.assertTrue((root / "etc" / "rc.d" / "S15device_manager").is_symlink())
            self.assertEqual(
                (root / "etc" / "config" / "system").read_text(encoding="utf-8"),
                orig_sys,
            )
            self.assertEqual(
                (root / "etc" / "config" / "fstab").read_text(encoding="utf-8"),
                orig_fstab,
            )
            self.assertEqual(
                (root / "etc" / "hotplug.d" / "usb" / "60-v4l").read_text(encoding="utf-8"),
                orig_v4l,
            )
            self.assertEqual(
                (root / "etc" / "hosts").read_text(encoding="utf-8"),
                orig_hosts,
            )

    def test_dropbear_ssh_key_and_guarded_password_hardening(self):
        script = ROOT / "system" / "harden-open.sh"
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td) / "root"
            backup = pathlib.Path(td) / "backup"
            (root / "etc" / "config").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "rc.d").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "init.d").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "hosts").write_text("127.0.0.1 localhost\n", encoding="utf-8")
            (root / "etc" / "config" / "system").write_text(
                "config system\n\toption hostname 'k2'\n", encoding="utf-8"
            )
            orig_dropbear = (
                "config dropbear\n"
                "\toption PasswordAuth 'on'\n"
                "\toption RootPasswordAuth 'on'\n"
                "\toption Port '22'\n"
            )
            (root / "etc" / "config" / "dropbear").write_text(orig_dropbear, encoding="utf-8")

            # 1. Fail-closed: refusing to disable password auth when no SSH key exists
            env_nokey = dict(os.environ, OKL_ROOT=str(root), OKL_DISABLE_SSH_PASSWORD="1")
            res_fail = subprocess.run(
                ["sh", str(script), "apply", str(backup)],
                env=env_nokey, capture_output=True, text=True,
            )
            self.assertNotEqual(res_fail.returncode, 0)
            self.assertIn("refusing to disable Dropbear password auth", res_fail.stderr)
            self.assertEqual(
                (root / "etc" / "config" / "dropbear").read_text(encoding="utf-8"),
                orig_dropbear,
            )

            # 2. Succeeds when valid SSH pubkey is provided; restores cleanly
            pubkey = pathlib.Path(td) / "id_ed25519.pub"
            key_line = "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAITestKeyMaterialForUnitTestOnly user@host"
            pubkey.write_text(key_line + "\n", encoding="utf-8")
            env_key = dict(
                os.environ,
                OKL_ROOT=str(root),
                OKL_SSH_AUTHORIZED_KEYS=str(pubkey),
                OKL_DISABLE_SSH_PASSWORD="1",
            )
            res_ok = subprocess.run(
                ["sh", str(script), "apply", str(backup)],
                env=env_key, capture_output=True, text=True,
            )
            self.assertEqual(res_ok.returncode, 0, msg=res_ok.stdout + res_ok.stderr)
            ak = root / "etc" / "dropbear" / "authorized_keys"
            self.assertTrue(ak.is_file())
            self.assertEqual(ak.stat().st_mode & 0o777, 0o600)
            self.assertIn(key_line, ak.read_text(encoding="utf-8"))
            db_after = (root / "etc" / "config" / "dropbear").read_text(encoding="utf-8")
            self.assertIn("option PasswordAuth 'off'", db_after)
            self.assertIn("option RootPasswordAuth 'off'", db_after)

            # Audit passes with key present
            aud_ok = subprocess.run(
                ["sh", str(script), "audit"],
                env=env_key, capture_output=True, text=True,
            )
            self.assertEqual(aud_ok.returncode, 0, msg=aud_ok.stdout + aud_ok.stderr)

            # Audit fails if authorized_keys disappears while password auth is off
            ak.unlink()
            aud_bad = subprocess.run(
                ["sh", str(script), "audit"],
                env=env_key, capture_output=True, text=True,
            )
            self.assertNotEqual(aud_bad.returncode, 0)
            self.assertIn("no valid SSH key", aud_bad.stdout)

            # Restore recovers original dropbear config cleanly
            rest = subprocess.run(
                ["sh", str(script), "restore", str(backup)],
                env=env_key, capture_output=True, text=True,
            )
            self.assertEqual(rest.returncode, 0, msg=rest.stdout + rest.stderr)
            self.assertEqual(
                (root / "etc" / "config" / "dropbear").read_text(encoding="utf-8"),
                orig_dropbear,
            )
            self.assertFalse(ak.exists())


class RamLogsAndQueueLoggerTest(unittest.TestCase):
    def test_storage_links_routes_logs_to_ram_when_flagged(self):
        script = ROOT / "system" / "storage-links.sh"
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            pdata = base / "printer_data_mainline"
            data = base / "printer_data"
            usb = base / "exUDISK"
            ram_logs = base / "ram-logs"
            flag = base / "ram-logs-flag"
            mounts = base / "mounts"
            (pdata / "logs").mkdir(parents=True)
            (pdata / "logs" / "old.log").write_text("historical\n", encoding="utf-8")
            (pdata / "config").mkdir(parents=True)
            mounts.write_text("/dev/root / ext4 rw 0 0\n", encoding="utf-8")
            flag.write_text("", encoding="utf-8")

            env = dict(
                os.environ,
                OKL_PDATA=str(pdata),
                OKL_DATA=str(data),
                OKL_USB=str(usb),
                OKL_MOUNTS=str(mounts),
                OKL_RAM_LOGS_FLAG=str(flag),
                OKL_RAM_LOGS_DIR=str(ram_logs),
            )
            res = subprocess.run(["sh", str(script)], env=env, capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, msg=res.stderr)
            self.assertIn("logs", res.stdout)
            # Historical logs migrated safely to logs.internal on disk, not moved into RAM
            self.assertTrue((pdata / "logs.internal" / "old.log").is_file())
            self.assertEqual(os.readlink(pdata / "logs"), str(ram_logs))
            self.assertTrue(ram_logs.is_dir())

            # USB preference still wins over RAM logs when USB drive is mounted
            (pdata / "config" / "harkscreen-settings.json").write_text(
                '{"gcode_storage": "usb"}\n', encoding="utf-8"
            )
            mounts.write_text(f"/dev/sda1 {usb} vfat rw 0 0\n", encoding="utf-8")
            res2 = subprocess.run(["sh", str(script)], env=env, capture_output=True, text=True)
            self.assertEqual(res2.returncode, 0, msg=res2.stderr)
            self.assertEqual(os.readlink(pdata / "logs"), str(usb / "k2-logs"))

    def test_queuelogger_size_cap_rotates_and_bounds_disk_usage(self):
        spec = importlib.util.spec_from_file_location(
            "klippy_queuelogger", ROOT / "klippy" / "queuelogger.py"
        )
        ql_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ql_mod)
        import logging

        with tempfile.TemporaryDirectory() as td:
            log_path = pathlib.Path(td) / "klippy.log"
            with mock.patch.dict(
                os.environ,
                {"KLIPPER_LOG_MAX_BYTES": "1024", "KLIPPER_LOG_BACKUPS": "1"},
            ):
                ql = ql_mod.QueueListener(str(log_path))
                try:
                    ql.set_rollover_info("k2", "K2 Plus test header")
                    for i in range(60):
                        rec = logging.LogRecord(
                            "klippy", logging.INFO, "", 0,
                            f"Stats {i:03d}: " + ("x" * 60), (), None,
                        )
                        ql.bg_queue.put(rec)
                finally:
                    ql.stop()
                    ql.close()
            rotated = pathlib.Path(str(log_path) + ".1")
            self.assertTrue(log_path.is_file())
            self.assertTrue(rotated.is_file())
            self.assertFalse(pathlib.Path(str(log_path) + ".2").exists())
            self.assertLessEqual(log_path.stat().st_size, 2048)
            self.assertIn("K2 Plus test header", log_path.read_text(encoding="utf-8"))


class InstallHelpersTest(unittest.TestCase):
    def _extract_fn(self, name):
        text = (ROOT / "install.sh").read_text(encoding="utf-8")
        m = re.search(rf"(?ms)^{re.escape(name)}\(\)\s*\{{.*?\n\}}\n", text)
        self.assertIsNotNone(m, f"{name}() not found in install.sh")
        return m.group(0)

    def test_seed_k2cam_webcam_adds_once_and_preserves_existing(self):
        import http.server
        import json
        import threading

        state = {"webcams": [], "posts": []}

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def do_GET(self):
                if self.path == "/server/webcams/list":
                    body = json.dumps({"result": {"webcams": state["webcams"]}}).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

            def do_POST(self):
                if self.path == "/server/webcams/item":
                    n = int(self.headers.get("Content-Length", "0"))
                    item = json.loads(self.rfile.read(n).decode())
                    state["posts"].append(item)
                    state["webcams"].append(item)
                    body = json.dumps({"result": {"webcam": item}}).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

        srv = http.server.HTTPServer(("127.0.0.1", 0), Handler)
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            fn_src = self._extract_fn("seed_k2cam_webcam")
            url = f"http://127.0.0.1:{port}"
            r1 = subprocess.run(
                ["sh", "-eu", "-c", fn_src + f'\nseed_k2cam_webcam "{url}" 1\n'],
                capture_output=True, text=True,
            )
            self.assertEqual(r1.returncode, 0, msg=r1.stderr)
            self.assertIn("K2 Chamber", r1.stdout)
            self.assertEqual(len(state["posts"]), 1)
            self.assertEqual(state["posts"][0]["service"], "webrtc-mediamtx")
            self.assertEqual(state["posts"][0]["stream_url"], "/webcam/")
            self.assertTrue(state["posts"][0]["enabled"])

            # Second call is a no-op when a webcam already exists
            r2 = subprocess.run(
                ["sh", "-eu", "-c", fn_src + f'\nseed_k2cam_webcam "{url}" 1\n'],
                capture_output=True, text=True,
            )
            self.assertEqual(r2.returncode, 0, msg=r2.stderr)
            self.assertEqual(r2.stdout.strip(), "")
            self.assertEqual(len(state["posts"]), 1)
        finally:
            srv.shutdown()
            srv.server_close()

    def test_prune_backups_keeps_oldest_latest_current_and_newest_n(self):
        fn_src = self._extract_fn("prune_backups")
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            stamps = [f"2026120{i}-00000{i}" for i in range(1, 9)]
            for s in stamps:
                (root / s).mkdir()
            (root / "manual-keep").mkdir()
            (root / "LATEST").write_text(str(root / "20261203-000003") + "\n", encoding="utf-8")

            # keep=0 disables pruning
            r0 = subprocess.run(
                ["sh", "-eu", "-c", fn_src + f'\nprune_backups "{root}" 0 "{root}/20261202-000002"\n'],
                capture_output=True, text=True,
            )
            self.assertEqual(r0.returncode, 0, msg=r0.stderr)
            self.assertTrue((root / "20261204-000004").is_dir())

            # keep=3 preserves oldest (01), current (02), LATEST (03), newest 3 (06,07,08), and manual-keep
            r1 = subprocess.run(
                ["sh", "-eu", "-c", fn_src + f'\nprune_backups "{root}" 3 "{root}/20261202-000002"\n'],
                capture_output=True, text=True,
            )
            self.assertEqual(r1.returncode, 0, msg=r1.stderr)
            self.assertIn("pruned 2 old backup(s)", r1.stdout)
            remaining = sorted(p.name for p in root.iterdir() if p.is_dir())
            self.assertEqual(
                remaining,
                [
                    "20261201-000001",
                    "20261202-000002",
                    "20261203-000003",
                    "20261206-000006",
                    "20261207-000007",
                    "20261208-000008",
                    "manual-keep",
                ],
            )


class NativeHelpersLifecycleTest(unittest.TestCase):
    """k2busd must be the only owner of /dev/ttyS5, and rollback must free it."""

    def _text(self, rel):
        return (ROOT / rel).read_text(encoding="utf-8")

    def test_switch_to_mainline_starts_k2busd_before_klippy(self):
        text = self._text("switch-to-mainline.sh")
        stop_stock = text.index("/etc/init.d/klipper stop")
        start_busd = text.index("/etc/init.d/k2busd start")
        start_klippy = text.index('"$MAINLINE/klippy/klippy.py"')
        self.assertLess(stop_stock, start_busd)
        self.assertLess(start_busd, start_klippy)
        # Socket on tmpfs (the K2 has no /run); liveness via ping, not just
        # a socket file (a stale one could survive), and never leaves
        # k2busd running without a live socket.
        self.assertIn("K2BUSD_SOCK=/var/run/k2busd.sock", text)
        self.assertNotIn("/run/k2busd.sock\n", text.replace("/var/run/k2busd.sock\n", ""))
        self.assertIn('ctl --socket "$K2BUSD_SOCK" ping', text)
        self.assertIn('rm -f "$K2BUSD_SOCK"', text)
        self.assertLess(text.index('ctl --socket "$K2BUSD_SOCK" ping'), start_klippy)
        self.assertIn("/etc/init.d/k2busd stop", text)

    def test_switch_to_stock_frees_ttys5_before_stock_klipper(self):
        text = self._text("switch-to-stock.sh")
        stop_busd = text.index("/etc/init.d/k2busd stop")
        self.assertIn("killall k2busd", text)
        self.assertLess(stop_busd, text.index("/etc/init.d/klipper start"))

    def test_uninstall_stops_k2busd_before_switch_to_stock(self):
        text = self._text("uninstall.sh")
        stop_busd = text.index("/etc/init.d/k2busd stop")
        self.assertLess(stop_busd, text.index('sh "$BUILD/switch-to-stock.sh"'))
        self.assertIn("/etc/init.d/k2busd disable", text)
        self.assertIn("rm -f /etc/init.d/k2busd", text)
        self.assertIn("/mnt/UDISK/k2busd", text)

    def test_install_ships_k2busd_init_without_boot_enable(self):
        text = self._text("install.sh")
        self.assertIn('cp "$BUILD/system/k2busd.init" /etc/init.d/k2busd', text)
        self.assertIn('cp -a "$BUILD/k2busd" /mnt/UDISK/k2busd', text)
        self.assertIn("/etc/init.d/k2busd disable", text)
        self.assertNotIn("/etc/init.d/k2busd enable", text)
        # The running daemon is stopped before its directory is moved to the backup
        self.assertLess(
            text.index("/etc/init.d/k2busd stop"),
            text.index("for d in mainsail-mainline harkscreen k2cam k2busd"),
        )

    def test_tune_open_pins_k2busd_to_cpu0(self):
        text = self._text("system/tune-open.init")
        self.assertIn("pin_proc_cpu0 k2busd", text)
        self.assertIn("pin_proc_cpu0 helix-screen", text)
        self.assertIn("pin_proc_cpu0 helix-watchdog", text)
        self.assertIn("pin_irq '(uart2|uart3|ttyS2|ttyS3)([[:space:]]|$)' 2", text)
        self.assertIn("if pidof k2busd >/dev/null 2>&1; then", text)
        self.assertIn("pin_irq '(uart5|ttyS5)([[:space:]]|$)' 1", text)
        self.assertIn("pin_irq '(uart5|ttyS5)([[:space:]]|$)' 2", text)

    def test_helixscreen_plugins_dir_ensured(self):
        self.assertIn('${HELIX_PD_HELIX}/plugins', self._text("system/helixscreen.init"))
        self.assertIn('/plugins', self._text("system/helixscreen/hooks-k2-openklipper.sh"))
        inst = self._text("install.sh")
        self.assertIn('mkdir -p "$CONF/helixscreen/plugins"', inst)
        self.assertIn('cp "$BUILD/system/helixscreen.init" /etc/init.d/helixscreen', inst)
        self.assertIn(
            'cp "$BUILD/system/helixscreen/hooks-k2-openklipper.sh" /mnt/UDISK/helixscreen/platform/hooks.sh',
            inst,
        )

    def test_assemble_places_native_binaries(self):
        text = self._text("tools/assemble.py")
        for flag, dst in (
            ("--k2pa", '"k2pa" / "k2pa"'),
            ("--k2busd", '"k2busd" / "k2busd"'),
            ("--k2vision", '"k2vision" / "k2vision"'),
            ("--k2relay", '"host" / "k2" / "k2relay"'),
        ):
            self.assertIn(flag, text)
            self.assertIn(dst, text)


class MoonrakerMachineShimsTest(unittest.TestCase):
    def test_systemctl_list_show_actions_and_shutdown_shims(self):
        bin_dir = ROOT / "system" / "bin"
        with tempfile.TemporaryDirectory() as td:
            state = pathlib.Path(td)
            (state / "klipper.running").write_text("", encoding="utf-8")
            (state / "moonraker.running").write_text("", encoding="utf-8")
            env = dict(os.environ, OKL_SHIM_STATE_DIR=str(state))

            # list-units matches SystemdCliProvider parser
            lu = subprocess.run(
                [str(bin_dir / "systemctl"), "list-units", "--all",
                 "--type=service", "--plain", "--no-legend"],
                env=env, capture_output=True, text=True, check=True,
            )
            units = [l.split()[0] for l in lu.stdout.splitlines() if ".service" in l]
            self.assertEqual(
                units,
                ["klipper.service", "moonraker.service", "klipper-k2busd.service",
                 "webcamd.service", "KlipperScreen.service"],
            )

            # show -p ActiveState,SubState --value produces blank-line-separated pairs
            sh_res = subprocess.run(
                [str(bin_dir / "systemctl"), "show", "-p",
                 "ActiveState,SubState", "--value", "klipper", "webcamd"],
                env=env, capture_output=True, text=True, check=True,
            )
            blocks = sh_res.stdout.strip().split("\n\n")
            self.assertEqual(blocks, ["active\nrunning", "inactive\ndead"])

            # sudo passes through flags and executes systemctl restart
            subprocess.run(
                [str(bin_dir / "sudo"), "-S", str(bin_dir / "systemctl"),
                 "restart", "webcamd"],
                env=env, capture_output=True, text=True, check=True,
            )
            self.assertTrue((state / "webcamd.running").exists())
            subprocess.run(
                [str(bin_dir / "sudo"), str(bin_dir / "shutdown"), "-r", "now"],
                env=env, capture_output=True, text=True, check=True,
            )
            subprocess.run(
                [str(bin_dir / "sudo"), str(bin_dir / "shutdown"), "now"],
                env=env, capture_output=True, text=True, check=True,
            )
            actions = (state / "actions.log").read_text(encoding="utf-8").splitlines()
            self.assertEqual(actions, ["restart webcamd", "reboot", "poweroff"])

            # systemd-detect-virt reports bare-metal 'none'
            virt = subprocess.run(
                [str(bin_dir / "systemd-detect-virt")],
                capture_output=True, text=True, check=True,
            )
            self.assertEqual(virt.stdout.strip(), "none")

            # systemctl status <pid> + show -p <props> (without --value) for Moonraker extract_service_info
            (state / "pid.22981").write_text("klipper.service\n", encoding="utf-8")
            st_res = subprocess.run(
                [str(bin_dir / "systemctl"), "status", "22981"],
                env=env, capture_output=True, text=True, check=True,
            )
            self.assertEqual(st_res.stdout.split(maxsplit=2)[1], "klipper.service")
            prop_res = subprocess.run(
                [str(bin_dir / "systemctl"), "show", "-p",
                 "Description,User,ExecStart", "klipper.service"],
                env=env, capture_output=True, text=True, check=True,
            )
            self.assertIn("Description=K2-OpenKlipper klipper", prop_res.stdout)
            self.assertIn("User=root", prop_res.stdout)
            self.assertIn("ExecStart=", prop_res.stdout)

    def test_moonraker_conf_init_and_install_wire_systemd_cli(self):
        conf = (ROOT / "system" / "moonraker-mainline.conf").read_text(encoding="utf-8")
        self.assertIn("provider: systemd_cli", conf)
        init = (ROOT / "system" / "moonraker-mainline.init").read_text(encoding="utf-8")
        self.assertIn("/mnt/UDISK/okl-bin", init)
        inst = (ROOT / "install.sh").read_text(encoding="utf-8")
        self.assertIn("/mnt/UDISK/okl-bin", inst)
        self.assertIn("systemd_cli", inst)
        self.assertIn("$FLAGS/stage-cfg", inst)
        uninst = (ROOT / "uninstall.sh").read_text(encoding="utf-8")
        self.assertIn("/etc/profile.d/okl-bin.sh", uninst)
        self.assertIn("/mnt/UDISK/okl-bin", uninst)


class LiveCalibrationReliabilityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.k2_cfg = (ROOT / "config" / "mainline_stage2.cfg").read_text(encoding="utf-8")
        cls.k2plus_cfg = (ROOT / "config" / "mainline_stage2_k2plus.cfg").read_text(encoding="utf-8")

    def test_shaper_calibrate_patch_drains_moves_before_numpy_import(self):
        assembled = ROOT / "klippy" / "extras" / "shaper_calibrate.py"
        if not assembled.exists():
            self.skipTest("requires assembled test-tree")
        mod = _load_extra("shaper_calibrate")

        events = []

        class FakeToolhead:
            def wait_moves(self):
                events.append("wait_moves")

        class FakePrinter:
            command_error = RuntimeError

            def lookup_object(self, name, default=None):
                return FakeToolhead() if name == "toolhead" else default

        fake_np = object()
        with mock.patch.object(
            mod.importlib,
            "import_module",
            side_effect=lambda name: (events.append("import:" + name), fake_np)[1],
        ):
            sc = mod.ShaperCalibrate(FakePrinter())

        self.assertIs(sc.numpy, fake_np)
        self.assertEqual(events, ["wait_moves", "import:numpy"])

    def test_pa_and_flow_cal_macros_fallback_when_slot_nozzle_temp_is_zero(self):
        for cfg_name, cfg in (("k2", self.k2_cfg), ("k2plus", self.k2plus_cfg)):
            for macro in ("PA_CAL_RUN", "PA_CAL_STATIC", "FLOW_CAL_STATIC"):
                m = re.search(
                    r"(?ms)^\[gcode_macro %s\]\n(.*?)(?=^\[)" % macro, cfg
                )
                self.assertIsNotNone(m, "%s/%s" % (cfg_name, macro))
                self.assertIn(
                    "if slot and slot in slots and slots[slot].nozzle_temp else 220",
                    m.group(1),
                    "%s/%s" % (cfg_name, macro),
                )

    def test_k2plus_g28_z_preserves_applied_z_tilt_outside_print(self):
        import jinja2

        m = re.search(r"(?ms)^\[homing_override\]\n(.*?)(?=^\[)", self.k2plus_cfg)
        self.assertIsNotNone(m)
        body = "\n".join(
            l.strip() for l in m.group(1).split("gcode:\n", 1)[1].splitlines() if l.strip()
        )
        env = jinja2.Environment('{%', '%}', '{', '}')
        base_printer = {
            "print_stats": {"state": "standby"},
            "k2_motor_bus": {"motors_ready": True},
            "configfile": {"settings": {"k2_motor_bus": {"x_controller_pos_loop_pid_param_kp": 100.0}}},
            "filament_switch_sensor filament_sensor": {"filament_detected": False},
            "gcode_macro START_PRINT": {"skip_home_wipe": 0},
            "extruder": {"target": 0.0},
        }
        def _active_lines(p, params):
            return [
                l.strip()
                for l in env.from_string(body).render(printer=p, params=params).splitlines()
                if l.strip() and not l.strip().startswith("#")
            ]

        # Cold G28 (unhomed, z_tilt not applied): must run KZ_ALIGN_BOTTOM
        p_cold = dict(
            base_printer,
            toolhead={"homed_axes": "", "position": {"z": 0.0}},
            z_tilt={"applied": False},
        )
        out_cold = _active_lines(p_cold, {})
        self.assertIn("KZ_ALIGN_BOTTOM CONFIRM=1", out_cold)

        # G28 Z after Z_TILT_ADJUST on a homed bed: must NOT wipe tilt via KZ_ALIGN_BOTTOM
        p_tilted = dict(
            base_printer,
            toolhead={"homed_axes": "xyz", "position": {"z": 10.0}},
            z_tilt={"applied": True},
        )
        out_tilted = _active_lines(p_tilted, {"Z": ""})
        self.assertNotIn("KZ_ALIGN_BOTTOM CONFIRM=1", out_tilted)
        self.assertIn("PRTOUCH_HOME_Z PROBE_SPEED=1", out_tilted)


if __name__ == "__main__":
    unittest.main()
