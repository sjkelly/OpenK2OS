import importlib.util
import os
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).parents[1]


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

    def test_pa_cal_macros_delegate_to_filament_cal_chute_and_smart_prime(self):
        import jinja2

        env = jinja2.Environment('{%', '%}', '{', '}')
        base_printer = {
            "print_stats": {"state": "standby"},
            "k2_cfs": {"active_slot": "", "feed_slot": "", "fitted": False},
            "hark_cfs_slots": {
                "slots": {"E": {"nozzle_temp": 250, "type": "PETG", "name": "Generic PETG"}}
            },
            "filament_switch_sensor filament_sensor": {"filament_detected": True},
            "toolhead": {"homed_axes": "xyz"},
            "extruder": {"target": 250.0},
            "gcode_macro _PURGE_FAN": {"default": 0, "material": {"PLA": 50, "PETG": 30}},
        }
        for macro, params, expect in (
            ("PA_CAL_STATIC", {"SLOT": "E", "SAVE": "1"}, "FILAMENT_CAL_CHUTE SLOT=E TEMP=250.0 SAVE=1"),
            ("PA_CAL_RUN", {"SLOT": "E", "AUTO": "1"}, "FILAMENT_CAL_CHUTE SLOT=E TEMP=250.0 SAVE=1"),
            ("PA_CAL_STATIC", {"SLOT": "E"}, "FILAMENT_CAL_CHUTE SLOT=E TEMP=250.0 SAVE=0"),
            ("_PA_STATIC_TEST", {"SLOT": "E", "SAVE": "1"}, 'SMART_PRIME_CAL SLOT=E MATERIAL="PETG" TEMP=250.0 LENGTH=120 PRE=5 FAN=30 MODE=chute_only FORCE=1 SAVE=1'),
        ):
            m = re.search(r"(?ms)^\[gcode_macro %s\]\n(.*?)(?=^\[)" % macro, self.cfg)
            self.assertIsNotNone(m, macro)
            body = "\n".join(
                l.strip() for l in m.group(1).split("gcode:\n", 1)[1].splitlines() if l.strip()
            )
            rendered = env.from_string(body).render(printer=base_printer, params=params)
            self.assertIn(expect, rendered, macro)
        self.assertNotIn("TEST_PRESSURE_ADVANCE", self.cfg)
        self.assertNotIn("PA_GAUGE_SETUP", self.cfg)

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

    def test_k2plus_symmetric_xy_servo_kp(self):
        mb = re.search(r"(?ms)^\[k2_motor_bus\]\n(.*?)(?=^\[)", self.cfg).group(1)
        self.assertRegex(mb, r"(?m)^x_controller_pos_loop_pid_param_kp:\s*250\s*$")
        self.assertRegex(mb, r"(?m)^y_controller_pos_loop_pid_param_kp:\s*250\s*$")

    def test_k2plus_foc_envelope_defaults(self):
        pr = re.search(r"(?ms)^\[printer\]\n(.*?)(?=^\[)", self.cfg).group(1)
        self.assertRegex(pr, r"(?m)^foc_envelope_enable:\s*true\b")
        self.assertRegex(pr, r"(?m)^foc_envelope_vbus:\s*24\.5\s*$")
        self.assertRegex(pr, r"(?m)^foc_envelope_mass_kg:\s*0\.65\s*$")
        self.assertRegex(pr, r"(?m)^foc_envelope_orth_boost:\s*1\.0\s*$")
        self.assertRegex(pr, r"(?m)^foc_envelope_headroom:\s*0\.76\s*$")

    def test_k2plus_extruder_synced_pa_time_offset(self):
        ext = re.search(r"(?ms)^\[extruder\]\n(.*?)(?=^\[)", self.cfg).group(1)
        self.assertRegex(ext, r"(?m)^time_offset:\s*0\.00175\s*$")

    def test_prtouch_multi_tap_home_and_tight_tolerance_in_both_configs(self):
        for path in (
            ROOT / "config" / "mainline_stage2.cfg",
            ROOT / "config" / "mainline_stage2_k2plus.cfg",
        ):
            text = path.read_text(encoding="utf-8")
            sec = re.search(
                r"(?ms)^\[prtouch_mainline\]\n(.*?)(?=^\[)", text
            ).group(1)
            self.assertRegex(sec, r"(?m)^home_samples:\s*3\s*$", path.name)
            self.assertRegex(sec, r"(?m)^home_samples_tolerance:\s*0\.010\s*$", path.name)
            self.assertRegex(sec, r"(?m)^home_max_touches:\s*10\s*$", path.name)
            self.assertRegex(sec, r"(?m)^home_allowed_noisy:\s*3\s*$", path.name)
            self.assertRegex(sec, r"(?m)^probe_tap_samples:\s*1\s*$", path.name)
            self.assertRegex(sec, r"(?m)^probe_tap_tolerance:\s*0\.025\s*$", path.name)

    def test_thermal_min_temp_floor_and_chamber_runaway_guard(self):
        common_sections = (
            "extruder",
            "heater_bed",
            "temperature_sensor chamber_temperature",
            "temperature_sensor mcu_temp",
            "temperature_sensor nozzle_mcu_temp",
        )
        for path, extra in (
            (ROOT / "config" / "mainline_stage2.cfg", ()),
            (ROOT / "config" / "mainline_stage2_k2plus.cfg", ("heater_generic chamber_heater",)),
        ):
            text = path.read_text(encoding="utf-8")
            self.assertNotIn("min_temp: -30", text, path.name)
            for name in common_sections + extra:
                sec = re.search(
                    rf"(?ms)^\[{re.escape(name)}\]\n(.*?)(?=^\[|\Z)", text
                ).group(1)
                self.assertRegex(sec, r"(?m)^min_temp:\s*0\s*$", f"{path.name}: [{name}]")
        hc = re.search(
            r"(?ms)^\[hark_chamber\]\n(.*?)(?=^\[|\Z)", self.cfg
        ).group(1)
        self.assertRegex(hc, r"(?m)^heating_gain_time:\s*600\s*$")
        self.assertRegex(hc, r"(?m)^heating_gain:\s*1\.0\s*$")


class ScriptFixesTest(unittest.TestCase):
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
        self.assertNotIn("[hark_update]", text)
        self.assertIn("variable_scrub_strip: False", text)
        self.assertIn("#probe_arm_below_z: 1.50", text)


class RamLogsStorageLinksTest(unittest.TestCase):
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
            (pdata / "config" / "storage-settings.json").write_text(
                '{"gcode_storage": "usb"}\n', encoding="utf-8"
            )
            mounts.write_text(f"/dev/sda1 {usb} vfat rw 0 0\n", encoding="utf-8")
            res2 = subprocess.run(["sh", str(script)], env=env, capture_output=True, text=True)
            self.assertEqual(res2.returncode, 0, msg=res2.stderr)
            self.assertEqual(os.readlink(pdata / "logs"), str(usb / "k2-logs"))


class NativeHelpersLifecycleTest(unittest.TestCase):
    """K2OS s6 services supervise k2host/helixscreen and assemble.py stages the Rust binaries."""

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

    def test_k2screen_service_runs_pure_rust_runtime_and_splash(self):
        run_txt = self._text("os/s6/services/k2screen/run")
        self.assertIn("/usr/bin/k2screen run", run_txt)
        self.assertIn("/usr/bin/k2splash", run_txt)
        self.assertIn("/run/k2raker-ui.sock", run_txt)
        self.assertNotIn("/opt/helixscreen/bin/helix-screen", run_txt)

    def test_assemble_places_native_binaries(self):
        text = self._text("tools/assemble.py")
        for bname in ("k2busd", "k2cam", "k2gcode", "k2host", "k2init", "k2klippy", "k2pa", "k2raker", "k2vision"):
            self.assertIn(f'"{bname}"', text)
        self.assertNotIn("--no-python-klippy", text)
        self.assertNotIn("libk2fast.so", text)
        self.assertNotIn("libk2prtouch.so", text)
        self.assertNotIn("k2relay", text)


class MoonrakerConfigTest(unittest.TestCase):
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

    def test_load_and_unload_filament_are_run_safe_and_exit_chute_cleanly(self):
        for cfg_name, cfg in (("k2", self.k2_cfg), ("k2plus", self.k2plus_cfg)):
            for macro, required in (
                (
                    "LOAD_FILAMENT",
                    (
                        "SAVE_GCODE_STATE NAME=LOAD_FILAMENT",
                        "RUN_SAFE RUN=_LOAD_FILAMENT_RUN FINALLY=_LOAD_FILAMENT_DONE",
                    ),
                ),
                (
                    "_LOAD_FILAMENT_RUN",
                    ("M106 S{purge_fan}", "M109 S{temp}", "G1 E0.010 F60", "M400", "_LOAD_FILAMENT_VERIFY"),
                ),
                (
                    "_LOAD_FILAMENT_DONE",
                    ("SET_FILAMENT_SENSOR SENSOR=filament_sensor ENABLE=1", "RESTORE_GCODE_STATE NAME=LOAD_FILAMENT", "M104 S0", "_STAGE CLEAR=1"),
                ),
                (
                    "UNLOAD_FILAMENT",
                    (
                        "SAVE_GCODE_STATE NAME=UNLOAD_FILAMENT",
                        "RUN_SAFE RUN=_UNLOAD_FILAMENT_RUN FINALLY=_UNLOAD_FILAMENT_DONE",
                    ),
                ),
                (
                    "_UNLOAD_FILAMENT_RUN",
                    ("G1 E0.010 F60", "CFS_PURGE_RETURN CONFIRM=1", "_UNLOAD_FILAMENT_EXTRA_PULL"),
                ),
                (
                    "_UNLOAD_FILAMENT_DONE",
                    ("SET_VELOCITY_LIMIT ACCEL={accel}", "SET_FILAMENT_SENSOR SENSOR=filament_sensor ENABLE=1", "RESTORE_GCODE_STATE NAME=UNLOAD_FILAMENT", "M104 S0", "_STAGE CLEAR=1"),
                ),
                (
                    "FILAMENT_CAL_CHUTE",
                    (
                        "SAVE_GCODE_STATE NAME=FILAMENT_CAL_CHUTE",
                        "RUN_SAFE RUN=_FILAMENT_CAL_CHUTE_RUN FINALLY=_FILAMENT_CAL_CHUTE_DONE",
                    ),
                ),
                (
                    "_FILAMENT_CAL_CHUTE_RUN",
                    ("M109 S{temp}", "SMART_PRIME_CAL", "MODE=chute_only"),
                ),
                (
                    "_FILAMENT_CAL_CHUTE_DONE",
                    ("RESTORE_GCODE_STATE NAME=FILAMENT_CAL_CHUTE", "M104 S0", "_STAGE CLEAR=1"),
                ),
            ):
                m = re.search(r"(?ms)^\[gcode_macro %s\]\n(.*?)(?=^\[)" % macro, cfg)
                self.assertIsNotNone(m, f"{cfg_name}/{macro} missing")
                for needle in required:
                    self.assertIn(needle, m.group(1), f"{cfg_name}/{macro} missing {needle!r}")


if __name__ == "__main__":
    unittest.main()
