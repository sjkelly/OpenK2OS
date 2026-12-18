"""Tests for idle power-saving macros, timeouts, and pure-Rust k2screen defaults."""

import re
import unittest
from pathlib import Path

import jinja2


ROOT = Path(__file__).resolve().parent.parent
CFG_K2 = ROOT / "config" / "mainline_stage2.cfg"
CFG_K2PLUS = ROOT / "config" / "mainline_stage2_k2plus.cfg"
K2SCREEN_SETTINGS = ROOT / "k2screen" / "src" / "settings.rs"
K2SCREEN_BACKLIGHT = ROOT / "k2screen" / "src" / "backlight.rs"


def _section_body(cfg_path: Path, header: str) -> str:
    text = cfg_path.read_text()
    m = re.search(
        rf"^\[{re.escape(header)}\]\n(.*?)(?=^\[|\Z)", text, re.S | re.M
    )
    if not m:
        raise AssertionError(f"section [{header}] not found in {cfg_path.name}")
    return m.group(1)


def _section_gcode(cfg_path: Path, header: str) -> str:
    body = _section_body(cfg_path, header)
    _, gcode = body.split("gcode:\n", 1)
    return "\n".join(l.strip() for l in gcode.splitlines() if l.strip())


def _render_section(cfg_path: Path, header: str, printer: dict, params=None) -> list[str]:
    env = jinja2.Environment("{%", "%}", "{", "}")
    rendered = env.from_string(_section_gcode(cfg_path, header)).render(
        printer=printer, params=params or {}
    )
    return [l.strip() for l in rendered.splitlines() if l.strip()]


class IdlePowerConfigTest(unittest.TestCase):
    def test_both_configs_enable_light_auto_off_and_10min_idle_timeout(self):
        for cfg in (CFG_K2, CFG_K2PLUS):
            with self.subTest(cfg=cfg.name):
                light = _section_body(cfg, "gcode_macro _LIGHT_IDLE")
                self.assertRegex(light, r"(?m)^variable_off_after:\s*300\s*$")
                self.assertRegex(light, r"(?m)^variable_auto_on:\s*1\s*$")

                idle = _section_body(cfg, "idle_timeout")
                self.assertRegex(idle, r"(?m)^timeout:\s*600\s*$")

                cf = _section_body(cfg, "gcode_macro _COOLDOWN_FAN")
                self.assertRegex(cf, r"(?m)^variable_max_seconds:\s*300\s*$")

    def test_idle_timeout_turns_off_all_fans_led_timers_nozzle_cam_and_motors(self):
        for cfg in (CFG_K2, CFG_K2PLUS):
            with self.subTest(cfg=cfg.name):
                p = {
                    "print_stats": {"state": "standby"},
                    "idle_timeout": {"idle_timeout": 600.0},
                    "k2_nozzle_cam": {},
                }
                if cfg == CFG_K2:
                    p["output_pin board_dissipation_fan"] = {}

                out = _render_section(cfg, "idle_timeout", p)
                for expected in (
                    "TURN_OFF_HEATERS",
                    "UPDATE_DELAYED_GCODE ID=_COOLDOWN_FAN_LOOP DURATION=0",
                    "UPDATE_DELAYED_GCODE ID=_CHAMBER_VENT_END DURATION=0",
                    "UPDATE_DELAYED_GCODE ID=_CHAMBER_FAN_LOOP DURATION=0",
                    "UPDATE_DELAYED_GCODE ID=_LIGHT_AUTO_OFF DURATION=0",
                    "M107",
                    "M107 P1",
                    "M107 P2",
                    "SET_PIN PIN=extruder_fan VALUE=0",
                    "SET_PIN PIN=chamber_led VALUE=0",
                    "NOZZLE_CAM_POWER_OFF",
                    "M84",
                ):
                    self.assertIn(expected, out)
                if cfg == CFG_K2:
                    self.assertIn("SET_PIN PIN=board_dissipation_fan VALUE=0", out)
                else:
                    self.assertNotIn("SET_PIN PIN=board_dissipation_fan VALUE=0", out)

                # Paused prints only shut off hotend (keep bed, LED, motors)
                p["print_stats"]["state"] = "paused"
                out_paused = _render_section(cfg, "idle_timeout", p)
                self.assertIn("M104 S0", out_paused)
                self.assertNotIn("M84", out_paused)
                self.assertNotIn("SET_PIN PIN=chamber_led VALUE=0", out_paused)

    def test_cooldown_fan_loop_respects_max_seconds_cap(self):
        for cfg in (CFG_K2, CFG_K2PLUS):
            with self.subTest(cfg=cfg.name):
                # Still hot (55 C > 40 C), elapsed=280 -> increments to 290, keeps running
                p = {
                    "gcode_macro _COOLDOWN_FAN": {
                        "duty": 127,
                        "stop_temp": 40,
                        "max_seconds": 300,
                        "elapsed": 280,
                        "active": 1,
                    },
                    "extruder": {"temperature": 55.0, "target": 0.0},
                    "print_stats": {"state": "complete"},
                }
                out_mid = _render_section(cfg, "delayed_gcode _COOLDOWN_FAN_LOOP", p)
                self.assertIn("SET_GCODE_VARIABLE MACRO=_COOLDOWN_FAN VARIABLE=elapsed VALUE=290", out_mid)
                self.assertIn("UPDATE_DELAYED_GCODE ID=_COOLDOWN_FAN_LOOP DURATION=10", out_mid)
                self.assertNotIn("M107", out_mid)

                # Next tick hits 300 s -> stops fan even though nozzle is still 55 C
                p["gcode_macro _COOLDOWN_FAN"]["elapsed"] = 290
                out_cap = _render_section(cfg, "delayed_gcode _COOLDOWN_FAN_LOOP", p)
                self.assertIn("M107", out_cap)
                self.assertIn("SET_GCODE_VARIABLE MACRO=_COOLDOWN_FAN VARIABLE=active VALUE=0", out_cap)
                self.assertIn("SET_GCODE_VARIABLE MACRO=_COOLDOWN_FAN VARIABLE=elapsed VALUE=0", out_cap)

    def test_power_save_macro_shuts_down_idle_loads_and_refuses_when_active(self):
        for cfg in (CFG_K2, CFG_K2PLUS):
            with self.subTest(cfg=cfg.name):
                p = {
                    "print_stats": {"state": "standby"},
                    "k2_nozzle_cam": {},
                }
                out = _render_section(cfg, "gcode_macro POWER_SAVE", p)
                for expected in (
                    "TURN_OFF_HEATERS",
                    "M107",
                    "M107 P1",
                    "M107 P2",
                    "SET_PIN PIN=extruder_fan VALUE=0",
                    "SET_PIN PIN=chamber_led VALUE=0",
                    "NOZZLE_CAM_POWER_OFF",
                    "M84",
                    "SET_CPU_GOVERNOR MODE=idle",
                ):
                    self.assertIn(expected, out)

                for busy in ("printing", "paused"):
                    p["print_stats"]["state"] = busy
                    out_busy = _render_section(cfg, "gcode_macro POWER_SAVE", p)
                    self.assertNotIn("M84", out_busy)
                    self.assertNotIn("SET_CPU_GOVERNOR MODE=idle", out_busy)
                    self.assertTrue(any("POWER_SAVE refused" in l for l in out_busy))

    def test_end_print_optional_immediate_motors_off(self):
        for cfg in (CFG_K2, CFG_K2PLUS):
            with self.subTest(cfg=cfg.name):
                p = {
                    "gcode_macro END_PRINT": {
                        "retract": 0,
                        "z_hop": 5.0,
                        "end_wipe": 0,
                        "surface_audit": 0,
                        "motors_off": 1,
                    },
                    "gcode_macro PAUSE": {"retracted": 0},
                    "extruder": {"can_extrude": False, "temperature": 35.0, "target": 0.0},
                    "print_stats": {"state": "complete"},
                    "configfile": {"settings": {"extruder": {"nozzle_diameter": 0.4}}},
                    "toolhead": {
                        "homed_axes": "xyz",
                        "position": {"z": 20.0},
                        "axis_maximum": {"z": 350.0},
                    },
                }
                out = _render_section(cfg, "gcode_macro END_PRINT", p)
                self.assertIn("M84", out)
                self.assertIn("SET_GCODE_VARIABLE MACRO=START_PRINT VARIABLE=warm_ready VALUE=0", out)
                self.assertNotIn("SET_GCODE_VARIABLE MACRO=START_PRINT VARIABLE=warm_ready VALUE=1", out)

    def test_start_print_restores_chamber_led_via_auto_on(self):
        for cfg in (CFG_K2, CFG_K2PLUS):
            with self.subTest(cfg=cfg.name):
                sp = _section_gcode(cfg, "gcode_macro START_PRINT")
                self.assertIn('li.get("auto_on", 1)|int', sp)
                self.assertIn('SET_PIN PIN=chamber_led VALUE={li.get("print_value", 1.0)|float}', sp)

    def test_k2screen_sleep_defaults_are_tightened(self):
        svc_run = ROOT / "os" / "s6" / "services" / "k2screen" / "run"
        self.assertTrue(svc_run.is_file(), "missing pure-Rust k2screen s6 service")
        self.assertIn("/usr/bin/k2screen run", svc_run.read_text(encoding="utf-8"))
        if K2SCREEN_SETTINGS.is_file():
            st_src = K2SCREEN_SETTINGS.read_text(encoding="utf-8")
            self.assertIn("dim_sec: 120", st_src)
            self.assertIn("dim_brightness_pct: 20", st_src)
            self.assertIn("sleep_sec: 300", st_src)
            self.assertIn("sleep_while_printing: true", st_src)
        if K2SCREEN_BACKLIGHT.is_file():
            bl_src = K2SCREEN_BACKLIGHT.read_text(encoding="utf-8")
            self.assertIn("pub const K2_PWM5_FLOOR_PCT: u8 = 20;", bl_src)


if __name__ == "__main__":
    unittest.main()
