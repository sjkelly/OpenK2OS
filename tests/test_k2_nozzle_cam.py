import os
import pathlib
import sys
import tempfile
import time
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).parents[1]
EXTRAS_DIRS = [ROOT / "klippy" / "extras", ROOT / "k2-extras"]
for _d in EXTRAS_DIRS:
    if _d.is_dir() and str(_d) not in sys.path:
        sys.path.insert(0, str(_d))

import k2_nozzle_cam as nc  # noqa: E402


class FakeConfig:
    def __init__(self, printer, vals=None):
        self._printer = printer
        self._vals = dict(vals or {})

    def get_printer(self):
        return self._printer

    def get(self, key, default=None):
        return self._vals.get(key, default)

    def getfloat(self, key, default=None, **_kw):
        return float(self._vals.get(key, default))

    def getint(self, key, default=None, **_kw):
        return int(self._vals.get(key, default))

    def getboolean(self, key, default=False):
        return bool(self._vals.get(key, default))


class FakeGcmd:
    def __init__(self, params=None):
        self._params = dict(params or {})
        self.responses = []

    def error(self, msg):
        return RuntimeError(msg)

    def get(self, key, default=None):
        return self._params.get(key, default)

    def get_float(self, key, default=None, **_kw):
        v = self._params.get(key, None)
        return default if v is None else float(v)

    def get_int(self, key, default=None, **_kw):
        v = self._params.get(key, None)
        return default if v is None else int(v)

    def respond_info(self, msg):
        self.responses.append(msg)


class FakeReactor:
    def monotonic(self):
        return time.monotonic()

    def pause(self, waketime):
        dt = waketime - time.monotonic()
        if dt > 0:
            time.sleep(min(dt, 0.02))
        return time.monotonic()


class FakeGcode:
    def __init__(self):
        self.commands = {}
        self.scripts = []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def run_script_from_command(self, script):
        self.scripts.append(script)


class FakePrinter:
    command_error = RuntimeError

    def __init__(self, state='standby', homed='xyz', filament=True):
        self.reactor = FakeReactor()
        self.gcode = FakeGcode()
        self.handlers = {}
        self.toolhead = types.SimpleNamespace(
            wait_moves=mock.Mock(),
            get_position=lambda: [175.0, 196.0, 4.0, 0.0],
            get_status=lambda _t: {'homed_axes': homed, 'max_accel': 20000.0},
        )
        self.objs = {
            'gcode': self.gcode,
            'toolhead': self.toolhead,
            'print_stats': types.SimpleNamespace(
                get_status=lambda _t: {'state': state}
            ),
            'filament_switch_sensor filament_sensor': types.SimpleNamespace(
                get_status=lambda _t: {'filament_detected': filament}
            ),
            'z_tilt': types.SimpleNamespace(
                get_status=lambda _t: {'applied': True}
            ),
            'bed_mesh': types.SimpleNamespace(
                get_status=lambda _t: {'profile_name': 'default', 'profiles': {'default': {}}}
            ),
            'hark_cfs_slots': types.SimpleNamespace(
                get_status=lambda _t: {
                    'slots': {
                        'E': {
                            'loaded': True,
                            'type': 'PLA',
                            'nozzle_temp': 220,
                            'bed_temp': 60,
                            'pressure_advance': 0.044,
                            'flow_ratio': 0.96,
                        }
                    }
                }
            ),
            'k2_cfs': types.SimpleNamespace(
                get_status=lambda _t: {'fitted': False, 'active_slot': '', 'feed_slot': ''}
            ),
            'gcode_macro START_PRINT': types.SimpleNamespace(
                get_status=lambda _t: {
                    'hot_z_comp': 0.017316,
                    'hot_z_rate': 0.0,
                    'hot_z_ref_temp': 220.0,
                    'hot_z_tap_temp': 140.0,
                    'hot_z_quad': 5.1e-6,
                    'z_offset': 0.0,
                    'hot_z_material': {},
                }
            ),
        }

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objs.get(name, default)

    def register_event_handler(self, event, cb):
        self.handlers.setdefault(event, []).append(cb)


class K2NozzleCamTest(unittest.TestCase):
    def test_k2plus_cfg_declares_k2_nozzle_cam_section(self):
        cfg = (ROOT / "config" / "mainline_stage2_k2plus.cfg").read_text(encoding="utf-8")
        self.assertIn("[k2_nozzle_cam]", cfg)
        self.assertIn("gpio_value: /sys/class/gpio/gpio162/value", cfg)
        self.assertIn("offset_x: -0.25", cfg)
        self.assertIn("offset_y: -20.80", cfg)
        self.assertIn("capture_z: 12.0", cfg)
        self.assertIn("px_per_mm: 48.5", cfg)
        self.assertIn("warmup_frames: 10", cfg)
        k2_cfg = (ROOT / "config" / "mainline_stage2.cfg").read_text(encoding="utf-8")
        self.assertNotIn("[k2_nozzle_cam]", k2_cfg)

    def test_shutdown_handler_always_powers_off_gpio(self):
        with tempfile.TemporaryDirectory() as td:
            gpio = pathlib.Path(td) / "value"
            gpio.write_text("0\n", encoding="utf-8")
            p = FakePrinter()
            cam = nc.K2NozzleCam(FakeConfig(p, {'gpio_value': str(gpio), 'output_dir': td}))
            self.assertIn('klippy:shutdown', p.handlers)
            for cb in p.handlers['klippy:shutdown']:
                cb()
            self.assertEqual(gpio.read_text(encoding="utf-8").strip(), "1")
            self.assertIn('NOZZLE_CAM_PA_CAL', p.gcode.commands)
            self.assertIn('NOZZLE_CAM_FLOW_CAL', p.gcode.commands)
            self.assertIsNotNone(cam.get_status(0.0))

    def test_refuses_to_run_while_printing(self):
        with tempfile.TemporaryDirectory() as td:
            p = FakePrinter(state='printing')
            cam = nc.K2NozzleCam(FakeConfig(p, {'output_dir': td}))
            with self.assertRaises(RuntimeError):
                cam.cmd_PA_CAL(FakeGcmd({'SLOT': 'E'}))
            with self.assertRaises(RuntimeError):
                cam.cmd_FLOW_CAL(FakeGcmd({'SLOT': 'E'}))
            with self.assertRaises(RuntimeError):
                cam.cmd_SNAPSHOT(FakeGcmd({}))

    def test_host_k2vision_binary_power_off_and_first_layer_z_comp(self):
        exe = nc.find_k2vision()
        if exe is None:
            self.skipTest("K2VISION_BIN not set")
        with tempfile.TemporaryDirectory() as td:
            gpio = pathlib.Path(td) / "value"
            gpio.write_text("0\n", encoding="utf-8")
            p = FakePrinter()
            cam = nc.K2NozzleCam(FakeConfig(p, {'gpio_value': str(gpio), 'output_dir': td}))
            res = cam._run_k2vision(['power-off', '--gpio', str(gpio)])
            self.assertTrue(res['ok'])
            self.assertFalse(res['powered'])
            self.assertEqual(gpio.read_text(encoding="utf-8").strip(), "1")
            p.toolhead.wait_moves.assert_called_once()
            # Matches K2 Plus START_PRINT hot_z_comp at 220 C (~0.050 mm)
            self.assertAlmostEqual(cam._first_layer_z_comp(220.0, 'PLA'), 0.049956, places=4)

    def test_pa_cal_saves_slot_only_when_ok_and_save_enabled(self):
        with tempfile.TemporaryDirectory() as td:
            gpio = pathlib.Path(td) / "value"
            gpio.write_text("1\n", encoding="utf-8")
            p = FakePrinter()
            cam = nc.K2NozzleCam(FakeConfig(p, {'gpio_value': str(gpio), 'output_dir': td}))
            calls = []

            def fake_run(args, timeout=None):
                calls.append(list(args))
                if args[0] == 'capture':
                    return {'ok': True, 'width': 1600, 'height': 1200, 'bytes': 1000, 'stats': {}}
                return {
                    'ok': True,
                    'best_pa': 0.048,
                    'zero_crossing_pa': 0.0475,
                    'min_score_pa': 0.049,
                    'confidence': 0.88,
                    'bulge_correlation': -0.96,
                    'candidates': [],
                }

            cam._run_k2vision = fake_run
            gcmd = FakeGcmd({'SLOT': 'E', 'COUNT': '3', 'PRINT': '0', 'SAVE': '1'})
            cam.cmd_PA_CAL(gcmd)
            self.assertEqual(sum(1 for c in calls if c[0] == 'capture'), 3)
            self.assertEqual(calls[-1][0], 'analyze-pa')
            self.assertIn('--mode', calls[-1])
            self.assertIn('nested', calls[-1])
            joined = '\n'.join(p.gcode.scripts)
            self.assertIn('SET_PRESSURE_ADVANCE ADVANCE=0.0480', joined)
            self.assertIn('CFS_SLOT_SET SLOT=E PA=0.0480', joined)
            self.assertEqual(gpio.read_text(encoding="utf-8").strip(), "1")

            # Explicit MODE=chevron still routes to chevron analyzer
            calls.clear()
            cam.cmd_PA_CAL(FakeGcmd({'SLOT': 'E', 'MODE': 'chevron', 'COUNT': '3', 'PRINT': '0'}))
            self.assertEqual(calls[-1][0], 'analyze-pa')
            self.assertIn('chevron', calls[-1])

    def test_pa_cal_print_clears_mesh_probes_local_3x3_and_restores_shaper(self):
        with tempfile.TemporaryDirectory() as td:
            gpio = pathlib.Path(td) / "value"
            gpio.write_text("1\n", encoding="utf-8")
            p = FakePrinter(homed='')
            p.objs['z_tilt'] = types.SimpleNamespace(get_status=lambda _t: {'applied': False})
            p.objs['bed_mesh'] = types.SimpleNamespace(
                get_status=lambda _t: {
                    'profile_name': '_nozzle_cam_tmp',
                    'profiles': {'default': {}, '_nozzle_cam_tmp': {}},
                }
            )
            p.objs['input_shaper'] = types.SimpleNamespace()
            p.objs['configfile'] = types.SimpleNamespace(
                get_status=lambda _t: {
                    'settings': {
                        'input_shaper': {
                            'shaper_type_x': '3hump_ei',
                            'shaper_freq_x': 83.6,
                            'damping_ratio_x': 0.1,
                            'shaper_type_y': 'mzv',
                            'shaper_freq_y': 40.8,
                            'damping_ratio_y': 0.1,
                        }
                    }
                }
            )
            cam = nc.K2NozzleCam(FakeConfig(p, {'gpio_value': str(gpio), 'output_dir': td}))
            cam._run_k2vision = lambda args, timeout=None: (
                {'ok': True, 'width': 1600, 'height': 1200, 'bytes': 1000, 'stats': {}}
                if args[0] == 'capture'
                else {'ok': True, 'best_pa': 0.068, 'confidence': 0.85,
                      'bulge_correlation': -0.95, 'candidates': []}
            )
            cam.cmd_PA_CAL(FakeGcmd({'SLOT': 'E', 'COUNT': '3', 'PRINT': '1', 'SAVE': '0'}))
            joined = '\n'.join(p.gcode.scripts)
            self.assertIn('MAXIMUM=140', joined)
            self.assertIn('BED_MESH_CLEAR\nG28 Z', joined)
            self.assertIn('BED_MESH_CALIBRATE MESH_MIN=', joined)
            self.assertIn('PROBE_COUNT=3,3 ALGORITHM=lagrange PROFILE=_nozzle_cam_tmp', joined)
            self.assertLess(joined.index('MAXIMUM=140'), joined.index('Z_TILT_ADJUST'))
            self.assertIn('SET_INPUT_SHAPER SHAPER_FREQ_X=0 SHAPER_FREQ_Y=0', joined)
            self.assertIn('SHAPER_TYPE_X=3hump_ei SHAPER_FREQ_X=83.600', joined)
            self.assertIn('BED_MESH_PROFILE LOAD=default', joined)
            self.assertIn('BED_MESH_PROFILE REMOVE=_nozzle_cam_tmp', joined)

    def test_08mm_nozzle_scaling_and_loadcell_sensor_fusion(self):
        with tempfile.TemporaryDirectory() as td:
            gpio = pathlib.Path(td) / "value"
            gpio.write_text("1\n", encoding="utf-8")
            p = FakePrinter()
            p.objs['extruder'] = types.SimpleNamespace(
                nozzle_diameter=0.8,
                get_status=lambda _t: {'pressure_advance': 0.0775, 'smooth_time': 0.02},
            )
            p.objs['hark_flow_cal'] = types.SimpleNamespace(
                get_status=lambda _t: {
                    'last': {'cap': 24.0, 'knee': 27.0, 'temperature': 220.0}
                }
            )
            p.objs['pa_tester'] = types.SimpleNamespace(
                get_status=lambda _t: {
                    'last_pressure_advance': 0.020,
                    'last_measured_pressure_advance': [0.019, 0.021],
                }
            )
            p.objs['pa_pressure_log'] = types.SimpleNamespace()
            cam = nc.K2NozzleCam(FakeConfig(p, {'gpio_value': str(gpio), 'output_dir': td}))
            calls = []

            def fake_run(args, timeout=None):
                calls.append(list(args))
                if args[0] == 'capture':
                    return {'ok': True, 'width': 1600, 'height': 1200, 'bytes': 1000, 'stats': {}}
                return {
                    'ok': True,
                    'best_pa': 0.024,
                    'zero_crossing_pa': 0.0235,
                    'min_score_pa': 0.0245,
                    'confidence': 0.90,
                    'bulge_correlation': -0.97,
                    'candidates': [
                        {'pa': 0.006, 'valid': True, 'bulge_index': 0.20, 'width_rmse': 0.21,
                         'gap_penalty': 0.0, 'steady_width_px': 46.0, 'px_per_mm': 50.0,
                         'contrast_snr': 35.0, 'score': 0.25},
                        {'pa': 0.024, 'valid': True, 'bulge_index': 0.00, 'width_rmse': 0.03,
                         'gap_penalty': 0.0, 'steady_width_px': 46.0, 'px_per_mm': 50.0,
                         'contrast_snr': 35.0, 'score': 0.03},
                        {'pa': 0.042, 'valid': True, 'bulge_index': -0.22, 'width_rmse': 0.23,
                         'gap_penalty': 0.0, 'steady_width_px': 46.0, 'px_per_mm': 50.0,
                         'contrast_snr': 35.0, 'score': 0.28},
                    ],
                }

            cam._run_k2vision = fake_run
            gcmd = FakeGcmd({'SLOT': 'E', 'COUNT': '7', 'PRINT': '1', 'SAVE': '0'})
            cam.cmd_PA_FUSED(gcmd)
            joined = '\n'.join(p.gcode.scripts)
            # Load-cell flow + static PA ran over chute BEFORE 140 C cool-wipe
            self.assertIn('FLOW_CAL_RUN APPLY=0', joined)
            self.assertIn('PA_GAUGE_SETUP SRC=0', joined)
            self.assertIn('TEST_PRESSURE_ADVANCE METHOD=step_response SLOW_FLOW=2.0 HIGH_FLOW=14.0', joined)
            self.assertLess(joined.index('TEST_PRESSURE_ADVANCE'), joined.index('MAXIMUM=140'))
            self.assertIn('G4 P6000', joined)
            # 0.8 mm nozzle geometry: pair_spacing=3.200 mm, lz=0.36 mm
            self.assertIn('G1 Z0.36 F900', joined)
            an_args = calls[-1]
            self.assertEqual(an_args[0], 'analyze-pa')
            self.assertIn('3.200', an_args)
            # Auto-bracketed around load-cell prior 0.020 * 1.00 = 0.020 (step 0.006 -> 0.002..0.038)
            sample_pas = [float(an_args[i + 1].split('=')[0])
                          for i, a in enumerate(an_args) if a == '--sample']
            self.assertEqual(len(sample_pas), 7)
            self.assertLess(sample_pas[0], 0.010)
            self.assertGreater(sample_pas[-1], 0.030)
            self.assertLess(sample_pas[-1], 0.050)
            # Fusion & optical squish telemetry populated
            self.assertEqual(cam.last_pa['nozzle_diameter'], 0.8)
            self.assertAlmostEqual(cam.last_pa['measured_width_mm'], 0.92, places=2)
            self.assertAlmostEqual(cam.last_pa['squish_ratio'], 1.00, places=2)
            fusion = cam.last_pa['fusion']
            self.assertAlmostEqual(fusion['loadcell_pa_raw'], 0.020, places=4)
            self.assertAlmostEqual(fusion['empirical_scale'], 1.20, places=2)
            self.assertEqual(fusion['sensor_agreement'], 'strong')
            self.assertAlmostEqual(fusion['flow_cap_mm3s'], 24.0, places=1)
            # Flow cal also scales to 0.8 mm (pitch=3.6, target_w=0.90, line_spacing=0.78)
            calls.clear()
            cam._run_k2vision = lambda args, timeout=None: (
                calls.append(list(args)) or (
                    {'ok': True, 'width': 1600, 'height': 1200, 'bytes': 1000, 'stats': {}}
                    if args[0] == 'capture'
                    else {'ok': True, 'best_flow_ratio': 0.98, 'confidence': 0.85,
                          'r_squared': None, 'candidates': []}
                )
            )
            cam.cmd_FLOW_CAL(FakeGcmd({'SLOT': 'E', 'MODE': 'patch', 'COUNT': '3', 'PRINT': '0'}))
            flow_args = calls[-1]
            self.assertEqual(flow_args[0], 'analyze-flow')
            self.assertIn('0.780', flow_args)
            self.assertIn('3.600', flow_args)
            self.assertIn('0.900', flow_args)

    def test_smart_prime_plan_staircase_and_2frame_calibration(self):
        cam_cfg = {
            'bed_min_x': 5.0, 'bed_max_x': 345.0,
            'bed_min_y': 5.0, 'bed_max_y': 345.0,
            'offset_x': -0.25, 'offset_y': -20.80,
        }
        plan = nc.plan_smart_prime_zone(
            [[(130.0, 130.0), (220.0, 130.0), (220.0, 220.0), (130.0, 220.0)]],
            cam_cfg=cam_cfg,
        )
        self.assertTrue(plan['optical'])
        self.assertGreaterEqual(plan['zone_y0'], 26.5)
        self.assertIn('MESH_MIN=', plan['mesh_area_arg'])

        full_plan = nc.plan_smart_prime_zone(
            [[(6.0, 6.0), (344.0, 6.0), (344.0, 336.0), (6.0, 336.0)]],
            cam_cfg=cam_cfg,
        )
        self.assertFalse(full_plan['optical'])
        self.assertEqual(full_plan['mesh_area_arg'], 'ADAPTIVE=1')

        stair = nc.plan_staircase_flush(90.0, 5.0, 0.4, 0.0)
        self.assertAlmostEqual(stair['total_extrude_mm'], 95.0, places=5)

        with tempfile.TemporaryDirectory() as td:
            gpio = pathlib.Path(td) / "value"
            gpio.write_text("1\n", encoding="utf-8")
            fake_bin = pathlib.Path(td) / "fake_k2vision"
            fake_bin.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            fake_bin.chmod(0o755)
            old_env = os.environ.get("K2VISION_BIN")
            os.environ["K2VISION_BIN"] = str(fake_bin)
            try:
                p = FakePrinter(state='printing')
                p.objs['hark_cfs_slots'] = types.SimpleNamespace(
                    get_status=lambda _t: {
                        'slots': {
                            'A': {
                                'loaded': True,
                                'type': 'PLA',
                                'nozzle_temp': 220,
                                'bed_temp': 60,
                                'pressure_advance': 0.044,
                                'flow_ratio': 0.96,
                            }
                        }
                    }
                )
                p.objs['exclude_object'] = types.SimpleNamespace(
                    get_status=lambda _t: {
                        'objects': [{
                            'name': 'benchy',
                            'polygon': [[130.0, 130.0], [210.0, 130.0],
                                        [210.0, 210.0], [130.0, 210.0]],
                        }],
                        'excluded_objects': [],
                    }
                )
                p.objs['gcode_macro _MESH_ATTEMPT'] = types.SimpleNamespace()
                p.objs['k2_fastpath'] = types.SimpleNamespace()
                cam = nc.K2NozzleCam(FakeConfig(p, {'gpio_value': str(gpio), 'output_dir': td}))
                cam._run_k2vision = lambda args, timeout=None: (
                    {'ok': True, 'width': 1600, 'height': 1200}
                    if args[0] == 'capture'
                    else (
                        {'ok': True, 'px_per_mm': 48.8, 'best_flow_ratio': 0.995,
                         'recommended_z_adjust_mm': -0.012, 'confidence': 0.82}
                        if args[0] == 'analyze-smart-flow'
                        else {'ok': True, 'best_pa_k0': 0.046, 'best_pa_exponent': 0.70,
                              'pa_ref_vel': 2.0, 'flow_droop_beta': 0.00022, 'confidence': 0.85}
                    )
                )
                cam.cmd_SMART_PRIME_PLAN(FakeGcmd({}))
                self.assertTrue(cam.smart_prime_plan['optical'])
                cam.cmd_SMART_PRIME_CAL(FakeGcmd({'SLOT': 'A', 'SAVE': '1'}))
                self.assertEqual(gpio.read_text(encoding="utf-8").strip(), "1")
                joined = '\n'.join(p.gcode.scripts)
                self.assertIn('EXPONENT=0.700', joined)
                self.assertIn('SET_FLOW_DROOP BETA=0.0002200', joined)
                self.assertIn('M221 S103.6', joined)
                self.assertIn('SET_GCODE_OFFSET Z_ADJUST=-0.0120', joined)
                self.assertIn('CFS_SLOT_SET SLOT=A', joined)
                self.assertIn('PA_EXP=0.700', joined)
            finally:
                if old_env is None:
                    os.environ.pop("K2VISION_BIN", None)
                else:
                    os.environ["K2VISION_BIN"] = old_env


if __name__ == "__main__":
    unittest.main()
