import importlib.util
import os
import pathlib
import re
import shlex
import shutil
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

    def test_verify_heater_extruder_uses_tight_runaway_window(self):
        for path in (
            ROOT / "config" / "mainline_stage2.cfg",
            ROOT / "config" / "mainline_stage2_k2plus.cfg",
        ):
            text = path.read_text(encoding="utf-8")
            sec = re.search(
                r"(?ms)^\[verify_heater extruder\]\n(.*?)(?=^\[)", text
            ).group(1)
            gain_time = float(
                re.search(r"^check_gain_time:\s*([0-9.]+)", sec, re.M).group(1)
            )
            heating_gain = float(
                re.search(r"^heating_gain:\s*([0-9.]+)", sec, re.M).group(1)
            )
            self.assertEqual(gain_time, 20.0, path.name)
            self.assertEqual(heating_gain, 2.0, path.name)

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


class HarkUpdateImmutableOsTest(unittest.TestCase):
    def test_cmd_okl_update_directs_to_deploy_os(self):
        hu = _load_extra("hark_update")

        class FakeConfig:
            def __init__(self, printer):
                self._p = printer

            def get_printer(self):
                return self._p

            def get(self, name, default=None):
                return default

            def getfloat(self, name, default=0.0, **kw):
                return default

            def getboolean(self, name, default=False):
                return default

        reactor = types.SimpleNamespace(monotonic=lambda: 0.0)
        prompts = []
        gcode = types.SimpleNamespace(
            register_command=lambda *a, **k: None,
            respond_raw=lambda s: prompts.append(s),
        )
        printer = types.SimpleNamespace(
            get_reactor=lambda: reactor,
            lookup_object=lambda n, d=None: gcode if n == "gcode" else d,
            register_event_handler=lambda *a: None,
        )
        mod = hu.HarkUpdate(FakeConfig(printer))
        mod.status["latest"] = "v1.0.0"
        mod.status["update_available"] = True

        gcmd = types.SimpleNamespace(
            respond_info=lambda m: None,
            error=lambda m: RuntimeError(m),
        )
        with self.assertRaises(RuntimeError) as ctx:
            mod.cmd_OKL_UPDATE(gcmd)
        self.assertIn("deploy-os", str(ctx.exception))
        self.assertIn("// action:prompt_end", prompts)


class ScriptAndNginxFixesTest(unittest.TestCase):
    def test_nginx_4409_has_webcam_location(self):
        nginx_conf = ROOT / "os" / "etc" / "nginx.conf"
        if not nginx_conf.is_file():
            self.skipTest("os/etc/nginx.conf not present")
        text = nginx_conf.read_text(encoding="utf-8")
        idx = text.index("listen 4409")
        block_4409 = text[idx:]
        self.assertIn("root /opt/k2-openklipper/mainsail;", block_4409)
        self.assertIn("location /webcam/", block_4409)
        self.assertIn("proxy_pass http://k2cam_whep/;", block_4409)
        self.assertIn("proxy_read_timeout 600s;", block_4409)

    def test_k2cam_service_pins_cpu0_and_nice(self):
        svc = ROOT / "os" / "s6" / "services" / "k2cam" / "run"
        if not svc.is_file():
            self.skipTest("os/ not present")
        text = svc.read_text(encoding="utf-8")
        self.assertIn("/opt/k2-openklipper/k2cam/k2cam", text)
        self.assertIn("taskset 0x1", text)
        self.assertIn("nice -n 10", text)

    def test_k2plus_overrides_example_defaults(self):
        text = (ROOT / "config" / "k2plus-overrides.example.cfg").read_text(encoding="utf-8")
        self.assertIn("[hark_update]", text)
        self.assertIn("check_interval: 0", text)
        self.assertIn("notify: False", text)
        self.assertIn("variable_scrub_strip: False", text)
        self.assertIn("#probe_arm_below_z: 1.50", text)


class RamLogsAndQueueLoggerTest(unittest.TestCase):
    def test_storage_links_routes_logs_to_ram_when_flagged(self):
        script = ROOT / "os" / "bin" / "storage-links.sh"
        if not script.is_file():
            self.skipTest("os/bin/storage-links.sh not present")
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


class NativeHelpersLifecycleTest(unittest.TestCase):
    """K2OS s6 services supervise k2busd/helixscreen and assemble.py stages the 4 Rust binaries."""

    def _text(self, rel):
        p = ROOT / rel
        if not p.is_file():
            self.skipTest(f"{rel} not present")
        return p.read_text(encoding="utf-8")

    def test_klipper_service_runs_unified_single_process_k2host(self):
        text = self._text("os/s6/services/k2host/run")
        self.assertIn('exec "$BUNDLE/k2host/k2host"', text)
        self.assertIn("--bus-socket /var/run/k2busd.sock", text)
        self.assertIn("--klippy-uds /tmp/klippy_uds", text)
        self.assertNotIn("klippy.py", text)

    def test_tune_irq_pins_mcu_uarts_to_cpu1_and_io_to_cpu0(self):
        text = self._text("os/s6/services/tune-irq/run")
        self.assertIn("ttyS2", text)
        self.assertIn("ttyS3", text)
        self.assertIn("ttyS5", text)

    def test_helixscreen_plugins_dir_and_hooks_ensured(self):
        self.assertIn("$HELIX_PD_HELIX/plugins", self._text("os/s6/services/helixscreen/run"))
        self.assertIn("/etc/helixscreen/hooks-k2-openklipper.sh", self._text("os/s6/services/helixscreen/run"))
        self.assertIn("/plugins", self._text("os/etc/helixscreen/hooks-k2-openklipper.sh"))

    def test_assemble_places_native_binaries(self):
        text = self._text("tools/assemble.py")
        for bname in ("k2busd", "k2cam", "k2gcode", "k2host", "k2init", "k2klippy", "k2pa", "k2raker", "k2vision"):
            self.assertIn(f'"{bname}"', text)
        self.assertIn("--no-python-klippy", text)
        self.assertIn('"libk2fast.so"', text)
        self.assertIn('"libk2prtouch.so"', text)
        self.assertNotIn("k2relay", text)


class MoonrakerMachineShimsTest(unittest.TestCase):
    def test_native_systemctl_supervision_and_power_actions(self):
        src_c = ROOT / "os" / "src" / "systemctl.c"
        if not src_c.is_file():
            self.skipTest("os/src/systemctl.c not present")
        bin_dir = ROOT / "os" / "bin"
        for retired in ("sudo", "shutdown", "systemd-detect-virt", "seed-k2cam-webcam"):
            self.assertFalse((bin_dir / retired).exists(), f"os/bin/{retired} should be retired")

        systemctl = bin_dir / "systemctl"
        if not systemctl.is_file():
            cc = shutil.which("cc") or shutil.which("gcc")
            if not cc:
                self.skipTest("C compiler required for os/src/systemctl.c")
            tmp_sc = pathlib.Path(tempfile.mkdtemp()) / "systemctl"
            subprocess.run(
                [cc, "-O2", "-Wall", "-Wextra", "-Werror", "-o", str(tmp_sc),
                 str(src_c)],
                check=True,
            )
            systemctl = tmp_sc

        with tempfile.TemporaryDirectory() as td:
            state = pathlib.Path(td)
            (state / "klipper.running").write_text("", encoding="utf-8")
            (state / "moonraker.running").write_text("", encoding="utf-8")
            env = dict(os.environ, OKL_SHIM_STATE_DIR=str(state))

            lu = subprocess.run(
                [str(systemctl), "list-units", "--all",
                 "--type=service", "--plain", "--no-legend"],
                env=env, capture_output=True, text=True, check=True,
            )
            units = [l.split()[0] for l in lu.stdout.splitlines() if ".service" in l]
            self.assertEqual(
                units,
                ["klipper.service", "moonraker.service", "klipper-k2busd.service",
                 "webcamd.service", "KlipperScreen.service"],
            )

            sh_res = subprocess.run(
                [str(systemctl), "show", "-p",
                 "ActiveState,SubState", "--value", "klipper", "webcamd"],
                env=env, capture_output=True, text=True, check=True,
            )
            blocks = sh_res.stdout.strip().split("\n\n")
            self.assertEqual(blocks, ["active\nrunning", "inactive\ndead"])

            subprocess.run(
                [str(systemctl), "restart", "webcamd"],
                env=env, capture_output=True, text=True, check=True,
            )
            self.assertTrue((state / "webcamd.running").exists())
            subprocess.run(
                [str(systemctl), "reboot"],
                env=env, capture_output=True, text=True, check=True,
            )
            subprocess.run(
                [str(systemctl), "poweroff"],
                env=env, capture_output=True, text=True, check=True,
            )
            actions = (state / "actions.log").read_text(encoding="utf-8").splitlines()
            self.assertEqual(actions, ["restart webcamd", "reboot", "poweroff"])

    def test_moonraker_conf_wires_systemd_cli(self):
        conf_path = ROOT / "os" / "etc" / "moonraker.conf"
        if not conf_path.is_file():
            self.skipTest("os/etc/moonraker.conf not present")
        conf = conf_path.read_text(encoding="utf-8")
        self.assertIn("provider: systemd_cli", conf)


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
