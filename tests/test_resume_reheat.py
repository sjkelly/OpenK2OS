import pathlib
import re
import unittest

import jinja2

CFG = pathlib.Path(__file__).parents[1] / "config" / "mainline_stage2.cfg"


def macro_gcode(name):
    text = CFG.read_text()
    m = re.search(r"^\[gcode_macro %s\]\n(.*?)(?=^\[)" % name, text,
                  re.S | re.M)
    body = m.group(1)
    lines = body.split("gcode:\n", 1)[1].splitlines()
    return "\n".join(l.strip() for l in lines if l.strip())


class MacroError(Exception):
    pass


def raise_error(msg):
    raise MacroError(msg)


def render(name, printer):
    # Klipper's template environment: single-brace expressions
    env = jinja2.Environment('{%', '%}', '{', '}')
    out = env.from_string(macro_gcode(name)).render(
        printer=printer, params={}, action_raise_error=raise_error)
    return [l.strip() for l in out.splitlines()
            if l.strip() and not l.strip().startswith('#')]


def printer(nozzle_target, nozzle_temp, bed_target, bed_temp,
            saved_nozzle=250., saved_bed=70., is_paused=True):
    return {
        'pause_resume': {'is_paused': is_paused},
        'extruder': {'target': nozzle_target, 'temperature': nozzle_temp},
        'heater_bed': {'target': bed_target, 'temperature': bed_temp},
        'gcode_macro PAUSE': {'extruder_target': saved_nozzle,
                              'bed_target': saved_bed},
        'toolhead': {'homed_axes': 'xyz', 'position': {'z': 10.},
                     'axis_maximum': {'z': 260.}},
    }


class ResumeReheatTest(unittest.TestCase):
    def test_hotend_off_after_the_idle_timeout_is_reheated_first(self):
        out = render("RESUME", printer(0., 35., 70., 70.))
        self.assertIn("M104 S250.0", out)
        self.assertIn("M109 S250.0", out)
        self.assertNotIn("M140 S70.0", out)
        self.assertNotIn("M190 S70.0", out)
        self.assertEqual(out[-1], "RESUME_BASE")
        self.assertLess(out.index("M109 S250.0"), out.index("RESUME_BASE"))

    def test_both_heaters_off_both_come_back(self):
        out = render("RESUME", printer(0., 30., 0., 30.))
        self.assertIn("M140 S70.0", out)
        self.assertIn("M104 S250.0", out)
        self.assertIn("M190 S70.0", out)
        self.assertIn("M109 S250.0", out)
        # bed is asked for before the nozzle, so both heat together
        self.assertLess(out.index("M140 S70.0"), out.index("M104 S250.0"))

    def test_still_hot_resumes_straight_away(self):
        out = render("RESUME", printer(250., 249., 70., 70.))
        self.assertEqual(
            out, ["_RESUME_LOAD", "SET_PIN PIN=extruder_fan VALUE=1", "RESUME_BASE"]
        )

    def test_your_own_lower_target_is_kept(self):
        # the user set 230 while paused: no override, just a wait
        out = render("RESUME", printer(230., 200., 70., 70.))
        self.assertNotIn("M104 S250.0", out)
        self.assertIn("M109 S230.0", out)

    def test_nothing_saved_nothing_heated(self):
        out = render("RESUME", printer(0., 30., 0., 30., 0., 0.))
        self.assertEqual(
            out, ["_RESUME_LOAD", "SET_PIN PIN=extruder_fan VALUE=1", "RESUME_BASE"]
        )

    def test_resume_with_nothing_paused_heats_nothing(self):
        out = render("RESUME", printer(0., 30., 0., 30., is_paused=False))
        self.assertEqual(out, ["_RESUME_LOAD", "RESUME_BASE"])

    def test_pausing_twice_does_not_lift_or_save_again(self):
        # the first pause's targets stay, and the head stays parked
        out = render("PAUSE", printer(0., 30., 70., 70.,
                                      is_paused=True))
        self.assertEqual(out, ["PAUSE_BASE"])

    def test_pause_saves_the_targets(self):
        p = printer(250., 250., 70., 70., is_paused=False)
        out = render("PAUSE", p)
        self.assertIn("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=extruder_target VALUE=250.0", out)
        self.assertIn("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=bed_target VALUE=70.0", out)
        self.assertIn("PAUSE_BASE", out)
        self.assertLess(
            out.index("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=extruder_target VALUE=250.0"),
            out.index("PAUSE_BASE"),
        )
        self.assertLess(
            out.index("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=bed_target VALUE=70.0"),
            out.index("PAUSE_BASE"),
        )
        self.assertIn("SET_PIN PIN=extruder_fan VALUE=0", out)

    def test_pause_retracts_saves_fans_and_optional_standby(self):
        p = printer(250., 250., 70., 70., is_paused=False)
        p['extruder']['can_extrude'] = True
        p['fan'] = {'speed': 0.5}
        p['fan_generic auxiliary_fan'] = {'speed': 0.4}
        p['gcode_macro PAUSE']['retract'] = 2.0
        p['gcode_macro PAUSE']['standby_temp'] = 140
        out = render("PAUSE", p)
        self.assertIn("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=part_fan VALUE=0.5", out)
        self.assertIn("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=aux_fan VALUE=0.4", out)
        self.assertIn("M107", out)
        self.assertIn("M107 P2", out)
        self.assertIn("G1 E-2.0 F1800", out)
        self.assertIn("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=retracted VALUE=1", out)
        self.assertIn("M104 S140.0", out)

    def test_resume_reheats_from_standby_unretracts_and_restores_fans(self):
        p = printer(140., 140., 70., 70., saved_nozzle=250., is_paused=True)
        p['extruder']['can_extrude'] = False
        p['gcode_macro PAUSE'].update({
            'standby_temp': 140,
            'retract': 2.0,
            'retracted': 1,
            'part_fan': 0.5,
            'aux_fan': 0.4,
        })
        out = render("RESUME", p)
        self.assertIn("M104 S250.0", out)
        self.assertIn("M109 S250.0", out)
        self.assertIn("G1 E2.0 F1800", out)
        self.assertIn("M106 S128", out)
        self.assertIn("SET_FAN_SPEED FAN=auxiliary_fan SPEED=0.4", out)
        self.assertLess(out.index("M109 S250.0"), out.index("G1 E2.0 F1800"))
        self.assertLess(out.index("G1 E2.0 F1800"), out.index("RESUME_BASE"))

    def test_cooldown_fan_starts_on_hot_end_print_and_stops_at_40c(self):
        self.assertIn("_COOLDOWN_FAN", macro_gcode("END_PRINT"))
        self.assertIn("_COOLDOWN_FAN", macro_gcode("CANCEL_PRINT"))
        self.assertIn("_COOLDOWN_FAN_LOOP DURATION=0", macro_gcode("START_PRINT"))
        p = {
            'gcode_macro _COOLDOWN_FAN': {'duty': 127, 'stop_temp': 40, 'active': 0},
            'extruder': {'temperature': 195.0, 'target': 0.0},
            'print_stats': {'state': 'complete'},
        }
        out_start = render("_COOLDOWN_FAN", p)
        self.assertIn("M106 S127", out_start)
        self.assertIn("UPDATE_DELAYED_GCODE ID=_COOLDOWN_FAN_LOOP DURATION=10", out_start)

        # Render delayed_gcode _COOLDOWN_FAN_LOOP once cooled <= 40C
        text = CFG.read_text()
        m = re.search(r"^\[delayed_gcode _COOLDOWN_FAN_LOOP\]\n(.*?)(?=^\[)", text, re.S | re.M)
        loop_body = "\n".join(l.strip() for l in m.group(1).split("gcode:\n", 1)[1].splitlines() if l.strip())
        env = jinja2.Environment('{%', '%}', '{', '}')
        p['gcode_macro _COOLDOWN_FAN']['active'] = 1
        p['extruder']['temperature'] = 39.0
        out_done = [l.strip() for l in env.from_string(loop_body).render(printer=p).splitlines() if l.strip()]
        self.assertIn("M107", out_done)
        self.assertIn("SET_GCODE_VARIABLE MACRO=_COOLDOWN_FAN VARIABLE=active VALUE=0", out_done)

    def test_end_print_scales_retract_by_nozzle_blasts_fan_hops_and_wipes(self):
        def make_end_state(nozzle_d=0.8, act_z=48.08, can_extrude=True,
                           pause_retracted=0, homed="xyz"):
            return {
                'gcode_macro END_PRINT': {'retract': 0, 'z_hop': 5.0, 'end_wipe': 1},
                'gcode_macro PAUSE': {'retracted': pause_retracted},
                'extruder': {'can_extrude': can_extrude, 'temperature': 220.0, 'target': 220.0},
                'configfile': {'settings': {'extruder': {'nozzle_diameter': nozzle_d}}},
                'toolhead': {
                    'homed_axes': homed,
                    'position': {'z': act_z},
                    'axis_maximum': {'z': 360.0},
                },
                'k2_cfs': {'fitted': False},
                'print_stats': {'state': 'printing'},
            }

        # 1. 0.8 mm nozzle hot finish at Z=48.08: retracts 2.60 mm, blasts fan,
        # hops 5.0 mm at F1800, wipes on rear brush before M107 & park
        out_08 = render("END_PRINT", make_end_state(nozzle_d=0.8, act_z=48.08))
        self.assertIn("G1 E-2.60 F2400", out_08)
        self.assertIn("M106 S255", out_08)
        self.assertIn("G1 Z5.0 F1800", out_08)
        self.assertIn("NOZZLE_WIPE CONFIRM=1", out_08)
        self.assertLess(out_08.index("M106 S255"), out_08.index("G1 Z5.0 F1800"))
        self.assertLess(out_08.index("G1 Z5.0 F1800"), out_08.index("NOZZLE_WIPE CONFIRM=1"))
        self.assertLess(out_08.index("NOZZLE_WIPE CONFIRM=1"), out_08.index("M107"))

        # 2. 0.4 mm nozzle 1-layer pad at Z=0.20: retracts 1.50 mm and lifts
        # 9.8 mm so Z reaches 10.0 mm (>= purge_min_z) before NOZZLE_WIPE
        out_04 = render("END_PRINT", make_end_state(nozzle_d=0.4, act_z=0.2))
        self.assertIn("G1 E-1.50 F2400", out_04)
        self.assertIn("G1 Z9.8 F1800", out_04)
        self.assertIn("NOZZLE_WIPE CONFIRM=1", out_04)

        # 3. Cancel from already-paused state (PAUSE retracted 2.0 mm): skips
        # double-retraction and clears PAUSE.retracted
        out_paused = render("END_PRINT", make_end_state(nozzle_d=0.8, pause_retracted=1))
        self.assertFalse(any(l.startswith("G1 E-") for l in out_paused))
        self.assertIn("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=retracted VALUE=0", out_paused)

        # 4. Cold extruder: no retract and no hot wipe
        out_cold = render("END_PRINT", make_end_state(can_extrude=False))
        self.assertFalse(any(l.startswith("G1 E-") for l in out_cold))
        self.assertNotIn("NOZZLE_WIPE CONFIRM=1", out_cold)


def paused(detected=False, enabled=True, state="paused", fitted=True,
           active=None, feed="B", last="B", change_pending=False,
           external=False):
    return {
        'hark_cfs_slots': {'tool_map_external': external},
        'print_stats': {'state': state},
        'filament_switch_sensor filament_sensor': {
            'enabled': enabled, 'filament_detected': detected},
        'k2_cfs': {'fitted': fitted, 'active_slot': active, 'feed_slot': feed,
                   'last_loaded_slot': last,
                   'change_pending': change_pending},
    }


class PauseLatchTest(unittest.TestCase):
    def runout(self, state):
        return {
            'print_stats': {'state': state},
            'hark_cfs_slots': {'slots': {}, 'tool_map_external': False},
            'k2_cfs': {'fitted': True, 'online': True, 'active_slot': None,
                       'feed_slot': None, 'last_loaded_slot': None},
            'gcode_macro _RUNOUT_REFILL': {'enabled': 1},
        }

    def test_runout_with_no_print_clears_the_pause(self):
        for state in ("standby", "complete", "cancelled", "error"):
            self.assertIn("CLEAR_PAUSE",
                          render("_RUNOUT_REFILL", self.runout(state)))

    def test_runout_on_a_paused_print_keeps_it(self):
        self.assertNotIn("CLEAR_PAUSE",
                         render("_RUNOUT_REFILL", self.runout("paused")))

    def test_start_print_clears_a_latched_pause_first(self):
        first = [l for l in macro_gcode("START_PRINT").splitlines()
                 if not l.startswith('#')][0]
        self.assertEqual(first, "CLEAR_PAUSE")


class LoadTemperatureTest(unittest.TestCase):
    def temp(self, state, target, saved=250., rec=220):
        lines = macro_gcode("LOAD_FILAMENT").splitlines()
        wanted = [l for l in lines if l.startswith(
            ("{% set saved_t", "{% set temp ="))]
        self.assertEqual(len(wanted), 2)
        env = jinja2.Environment('{%', '%}', '{', '}')
        return float(env.from_string(
            "{% set target = t %}{% set rec_t = r %}" + "".join(wanted)
            + "{temp}").render(
                t=target, r=rec, params={}, printer={
                    'print_stats': {'state': state},
                    'gcode_macro PAUSE': {'extruder_target': saved}}))

    def test_after_the_idle_timeout_loads_at_the_prints_temperature(self):
        self.assertEqual(self.temp("paused", 0.), 250.)

    def test_a_target_already_set_is_used(self):
        self.assertEqual(self.temp("paused", 240.), 240.)

    def test_outside_a_pause_uses_the_slot_record(self):
        self.assertEqual(self.temp("standby", 0.), 220.)


class ResumeLoadTest(unittest.TestCase):
    def test_empty_toolhead_loads_the_slot_before_resuming(self):
        out = render("_RESUME_LOAD", paused())
        self.assertIn("CFS_RUNOUT_REFILL SLOT=B CONFIRM=1 RESUME=0", out)

    def test_order_in_resume(self):
        # the nozzle has to be hot before the load, the load before the print
        p = printer(0., 35., 70., 70.)
        p.update(paused())
        out = render("RESUME", p)
        self.assertLess(out.index("M109 S250.0"), out.index("_RESUME_LOAD"))
        self.assertLess(out.index("_RESUME_LOAD"), out.index("RESUME_BASE"))

    def test_filament_present_loads_nothing(self):
        self.assertEqual(render("_RESUME_LOAD", paused(detected=True)), [])

    def test_a_disabled_sensor_is_not_believed(self):
        self.assertEqual(render("_RESUME_LOAD", paused(enabled=False)), [])

    def test_only_from_a_pause(self):
        self.assertEqual(render("_RESUME_LOAD", paused(state="printing")), [])

    def test_a_failed_colour_change_retries_instead(self):
        p = printer(250., 250., 70., 70.)
        p.update(paused(change_pending=True))
        out = render("RESUME", p)
        self.assertIn("CFS_CHANGE_RETRY", out)
        self.assertNotIn("_RESUME_LOAD", out)

    def test_no_cfs_stays_paused(self):
        with self.assertRaisesRegex(MacroError, "rear holder"):
            render("_RESUME_LOAD", paused(fitted=False))

    def test_a_rear_spool_print_stays_paused(self):
        # the CFS must not load a slot into a print mapped to the rear spool
        with self.assertRaisesRegex(MacroError, "SLOT=E"):
            render("_RESUME_LOAD", paused(external=True))

    def test_no_slot_known_stays_paused(self):
        with self.assertRaisesRegex(MacroError, "no slot"):
            render("_RESUME_LOAD", paused(feed=None, last=None))


class SilentModeLifecycleTest(unittest.TestCase):
    def _render_params(self, name, printer_state, params=None):
        env = jinja2.Environment('{%', '%}', '{', '}')
        out = env.from_string(macro_gcode(name)).render(
            printer=printer_state, params=params or {},
            action_raise_error=raise_error, rawparams="S10000")
        return [l.strip() for l in out.splitlines()
                if l.strip() and not l.strip().startswith('#')]

    def test_start_end_and_cancel_reset_silent_mode(self):
        for name in ("START_PRINT", "END_PRINT", "CANCEL_PRINT"):
            body = macro_gcode(name)
            self.assertIn("SILENT_MODE ENABLE=0", body, name)
        # END_PRINT and CANCEL_PRINT SAFE=1 reset silent mode before M220 S100
        end_body = macro_gcode("END_PRINT")
        self.assertLess(end_body.index("SILENT_MODE ENABLE=0"),
                        end_body.index("M220 S100"))
        cancel_body = macro_gcode("CANCEL_PRINT")
        self.assertLess(cancel_body.index("SILENT_MODE ENABLE=0"),
                        cancel_body.index("M220 S100"))

    def test_silent_mode_off_restores_limits_and_unclamps_m204(self):
        p = {
            'gcode_macro SILENT_MODE': {
                'on': 1,
                'saved': {'accel': 20000, 'velocity': 800, 'scv': 10,
                          'mcr': 0.0, 'speed': 1.0},
            },
            'toolhead': {'max_accel': 2500, 'max_velocity': 150,
                         'square_corner_velocity': 5,
                         'minimum_cruise_ratio': 0.0},
            'gcode_move': {'speed_factor': 0.5},
            'configfile': {'settings': {'printer': {
                'max_accel': 20000, 'max_velocity': 800,
                'square_corner_velocity': 10, 'minimum_cruise_ratio': 0.0,
            }}},
        }
        out = self._render_params("SILENT_MODE", p, {'ENABLE': '0'})
        self.assertIn(
            "SET_VELOCITY_LIMIT ACCEL=20000 VELOCITY=800 SQUARE_CORNER_VELOCITY=10 MINIMUM_CRUISE_RATIO=0.0",
            out,
        )
        self.assertIn("SET_GCODE_VARIABLE MACRO=SILENT_MODE VARIABLE=on VALUE=0", out)
        # M204 clamps while on=1, passes through when on=0
        clamped = self._render_params("M204", p, {'S': '10000'})
        self.assertEqual(clamped, ["M204.1 S2500"])
        p['gcode_macro SILENT_MODE']['on'] = 0
        unclamped = self._render_params("M204", p, {'S': '10000'})
        self.assertEqual(unclamped, ["M204.1 S10000"])


if __name__ == "__main__":
    unittest.main()
