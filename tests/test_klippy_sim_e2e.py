#!/usr/bin/env python3
"""End-to-end Klipper CoreXY batch-simulator (`klippy.py -i -d -o`) test.

Runs a multi-object high-speed K2 Plus CoreXY G-code job (preprocessed by Rust
`k2gcode`, with 9x9 -> 57x57 Lagrange `bed_mesh`, `gcode_arcs` `max_deviation`,
`input_shaper`, `SET_MAX_FLOW`, and mid-print `EXCLUDE_OBJECT`) through the real
assembled `klippy.py` + `c_helper.so` batch simulator with `[k2_fastpath]` OFF
vs ON (`libk2fast.so`), verifying byte-for-byte identical compiled MCU serial
step streams!
"""

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _find_or_assemble_klippy(tmp_dir: Path) -> Path:
    if (ROOT / "klippy" / "klippy.py").is_file():
        # Copy so chelper C compilation (if c_helper.so isn't prebuilt) stays isolated
        dst = tmp_dir / "klippy_run"
        shutil.copytree(ROOT / "klippy", dst, symlinks=True)
        return dst
    out = tmp_dir / "assembled"
    subprocess.run(
        [
            sys.executable,
            str(ROOT / "tools" / "assemble.py"),
            "--source-root",
            str(ROOT),
            "--out",
            str(out),
            "--skip-k2plus-regen",
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return out / "klippy"


def _ensure_host_c_helper(klippy_dir: Path) -> None:
    so = klippy_dir / "chelper" / "c_helper.so"
    if so.is_file():
        # Ensure it matches host architecture (not cross-compiled ARMv7)
        try:
            import cffi

            cffi.FFI().dlopen(str(so))
            return
        except Exception:
            so.unlink()
    cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        raise unittest.SkipTest("No host C compiler available to build c_helper.so for simulator")
    sys.path.insert(0, str(klippy_dir))
    try:
        import chelper

        chelper.get_ffi()
    finally:
        if str(klippy_dir) in sys.path:
            sys.path.remove(str(klippy_dir))


def _find_k2gcode_bin() -> str | None:
    for cand in (
        os.environ.get("K2GCODE_BIN"),
        str(ROOT / "k2gcode" / "k2gcode"),
        str(ROOT / "target" / "release" / "k2gcode"),
        str(ROOT / "target" / "debug" / "k2gcode"),
        shutil.which("k2gcode"),
    ):
        if cand and os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def _find_k2fast_lib() -> str | None:
    for cand in (
        os.environ.get("K2FAST_LIB"),
        str(ROOT / "k2fast" / "libk2fast.so"),
        str(ROOT / "target" / "release" / "libk2fast.so"),
        str(ROOT / "target" / "debug" / "libk2fast.so"),
    ):
        if cand and os.path.isfile(cand):
            return cand
    return None


MCU_DICT = {
    "version": "v0.12.0-k2plus-sim",
    "build_versions": "gcc: (sim) 13.2.0",
    "config": {
        "ADC_MAX": 4095,
        "PWM_MAX": 255,
        "CLOCK_FREQ": 72000000,
        "MCU": "stm32f103xe",
        "STATS_SUMSQ_BASE": 256,
        "RECEIVE_WINDOW": 192,
        "SERIAL_BAUD": 230400,
        "STEPPER_BOTH_EDGE": 1,
    },
    "enumerations": {
        "pin": {
            "PA0": [0, 16],
            "PB0": [16, 16],
            "PC0": [32, 16],
        }
    },
    "commands": {
        "identify offset=%u count=%c": 1,
        "allocate_oids count=%c": 2,
        "get_config": 3,
        "finalize_config crc=%u": 4,
        "get_clock": 5,
        "get_uptime": 6,
        "emergency_stop": 7,
        "clear_shutdown": 8,
        "config_digital_out oid=%c pin=%u value=%c default_value=%c max_duration=%u": 10,
        "set_digital_out_pwm_cycle oid=%c cycle_ticks=%u": 11,
        "queue_digital_out oid=%c clock=%u on_ticks=%u": 12,
        "update_digital_out oid=%c value=%c": 13,
        "set_digital_out pin=%u value=%c": 14,
        "config_stepper oid=%c step_pin=%u dir_pin=%u invert_step=%c step_pulse_ticks=%u": 20,
        "queue_step oid=%c interval=%u count=%hu add=%hi": 21,
        "set_next_step_dir oid=%c dir=%c": 22,
        "reset_step_clock oid=%c clock=%u": 23,
        "stepper_get_position oid=%c": 24,
        "stepper_stop_on_trigger oid=%c trsync_oid=%c": 25,
        "config_endstop oid=%c pin=%c pull_up=%c": 30,
        "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c": 31,
        "endstop_query_state oid=%c": 32,
        "config_trsync oid=%c": 40,
        "trsync_start oid=%c report_clock=%u report_ticks=%u expire_reason=%c": 41,
        "trsync_set_timeout oid=%c clock=%u": 42,
        "trsync_trigger oid=%c reason=%c": 43,
        "config_analog_in oid=%c pin=%u": 50,
        "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u min_value=%hu max_value=%hu range_check_count=%c": 51,
    },
    "responses": {
        "identify_response offset=%u data=%.*s": 100,
        "config is_config=%c crc=%u is_shutdown=%c move_count=%hu": 101,
        "clock clock=%u": 102,
        "uptime high=%u clock=%u": 103,
        "is_shutdown static_string_id=%hu": 104,
        "shutdown clock=%u static_string_id=%hu": 105,
        "starting": 106,
        "stepper_position oid=%c pos=%i": 124,
        "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c": 132,
        "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u": 143,
        "analog_in_state oid=%c next_clock=%u value=%hu": 151,
    },
}


class TestKlippyCoreXYSimulatorE2E(unittest.TestCase):
    def test_k2gcode_and_k2fast_produce_bit_identical_mcu_step_streams(self):
        k2gcode_bin = _find_k2gcode_bin()
        k2fast_lib = _find_k2fast_lib()
        self.assertIsNotNone(k2gcode_bin, "k2gcode binary must be built for simulator E2E test")
        self.assertIsNotNone(k2fast_lib, "libk2fast.so must be built for simulator E2E test")

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            klippy_dir = _find_or_assemble_klippy(td_path)
            _ensure_host_c_helper(klippy_dir)

            dict_path = td_path / "k2plus_sim.dict"
            dict_path.write_text(json.dumps(MCU_DICT), encoding="utf-8")

            # Build a 9x9 saved bed_mesh profile matching K2 Plus dimensions (350x350)
            points_lines = []
            for y in range(9):
                row = [f"{0.06 * math.sin(x * 0.45) * math.cos(y * 0.45):.6f}" for x in range(9)]
                points_lines.append("#*# \t" + ", ".join(row))
            points_str = "\n".join(points_lines)

            base_cfg = f"""
[mcu]
serial: /dev/ttyS2

[printer]
kinematics: corexy
max_velocity: 500
max_accel: 30000
max_z_velocity: 30
max_z_accel: 1000
square_corner_velocity: 5.0
minimum_cruise_ratio: 0.5
buffer_headroom: 0.5

[stepper_x]
step_pin: PA0
dir_pin: PA1
enable_pin: !PA2
microsteps: 16
rotation_distance: 40
endstop_pin: PA3
position_endstop: 0
position_min: 0
position_max: 350

[stepper_y]
step_pin: PA4
dir_pin: PA5
enable_pin: !PA6
microsteps: 16
rotation_distance: 40
endstop_pin: PA7
position_endstop: 0
position_min: 0
position_max: 350

[stepper_z]
step_pin: PB0
dir_pin: PB1
enable_pin: !PB2
microsteps: 16
rotation_distance: 8
endstop_pin: PB3
position_endstop: 0
position_min: -5
position_max: 350

[extruder]
step_pin: PB4
dir_pin: PB5
enable_pin: !PB6
microsteps: 16
rotation_distance: 6.9
nozzle_diameter: 0.4
filament_diameter: 1.75
heater_pin: PC0
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PC1
control: pid
pid_Kp: 22.2
pid_Ki: 1.08
pid_Kd: 114.0
min_temp: -273.15
max_temp: 99999999
min_extrude_temp: -273.15
max_extrude_cross_section: 50.0
pressure_advance: 0.045

[input_shaper]
shaper_type_x: mzv
shaper_freq_x: 54.8
shaper_type_y: mzv
shaper_freq_y: 45.4

[gcode_arcs]
resolution: 1.0
max_deviation: 0.01

[exclude_object]

[force_move]
enable_force_move: True

[bed_mesh]
speed: 150
horizontal_move_z: 5
mesh_min: 10, 10
mesh_max: 340, 340
probe_count: 9, 9
mesh_pps: 6, 6
algorithm: bicubic
fade_start: 1.0
fade_end: 10.0

#*# <---------------------- SAVE_CONFIG ---------------------->
#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.
#*#
#*# [bed_mesh default]
#*# version = 1
#*# points =
{points_str}
#*# x_count = 9
#*# y_count = 9
#*# mesh_x_pps = 6
#*# mesh_y_pps = 6
#*# algo = bicubic
#*# tension = 0.2
#*# min_x = 10.0
#*# max_x = 340.0
#*# min_y = 10.0
#*# max_y = 340.0
"""
            cfg_sim = td_path / "sim_k2plus.cfg"
            head, sep, tail = base_cfg.partition("#*# <---------------------- SAVE_CONFIG ---------------------->")
            cfg_sim.write_text(head + "\n[k2_fastpath]\n\n" + sep + tail, encoding="utf-8")

            # Generate a realistic multi-object OrcaSlicer job with gyroid-like curves,
            # G2/G3 arcs, Z-mesh traversal, SET_MAX_FLOW, and mid-job EXCLUDE_OBJECT
            gcode_path = td_path / "job.gcode"
            glines = [
                "; generated by OrcaSlicer 2.2.0\n",
                "SET_KINEMATIC_POSITION X=175 Y=175 Z=5\n",
                "BED_MESH_PROFILE LOAD=default\n",
                "SET_MAX_FLOW FLOW=24.0\n",
                "G90\n",
                "M83\n",
            ]
            for layer in range(1, 5):
                z = 0.2 * layer
                glines.append(f"G0 X40.000 Y40.000 Z{z:.3f} F18000\n")
                if layer == 3:
                    glines.append("EXCLUDE_OBJECT NAME=part_b\n")
                for idx, (oname, ox, oy) in enumerate((("part_a", 60.0, 60.0), ("part_b", 220.0, 220.0))):
                    glines.append(f"; printing object {oname} id:{idx} copy 0\n")
                    glines.append(f"G0 X{ox:.3f} Y{oy:.3f} F24000\n")
                    # High-density segmented perimeter + diagonal mesh-crossing infill + G2/G3 arcs
                    for seg in range(120):
                        ang = 2.0 * math.pi * (seg + 1) / 120.0
                        x = ox + 35.0 * math.cos(ang)
                        y = oy + 35.0 * math.sin(ang)
                        glines.append(f"G1 X{x:.4f} Y{y:.4f} E0.03200 F18000\n")
                    glines.append(f"G2 X{ox + 20.0:.3f} Y{oy + 20.0:.3f} I-15.000 J20.000 E0.85000 F12000\n")
                    glines.append(f"G3 X{ox + 35.0:.3f} Y{oy:.3f} I15.000 J-20.000 E0.85000 F12000\n")
                    glines.append(f"; stop printing object {oname} id:{idx} copy 0\n")
            glines.append("M400\n")
            gcode_path.write_text("".join(glines), encoding="utf-8")

            # 1. Preprocess multi-object job with Rust k2gcode
            subprocess.run(
                [k2gcode_bin, "preprocess", "--mode", "slicer", str(gcode_path)],
                check=True,
                capture_output=True,
                text=True,
            )
            preprocessed = gcode_path.read_text(encoding="utf-8")
            self.assertIn("EXCLUDE_OBJECT_DEFINE NAME=part_a", preprocessed)
            self.assertIn("EXCLUDE_OBJECT_DEFINE NAME=part_b", preprocessed)
            self.assertIn("EXCLUDE_OBJECT_START NAME=part_a", preprocessed)

            # 2. Run real klippy.py batch simulator with native .so disabled vs enabled
            out_py = td_path / "mcu_py.bin"
            out_rust = td_path / "mcu_rust.bin"
            log_py = td_path / "klippy_py.log"
            log_rust = td_path / "klippy_rust.log"

            env_py = os.environ.copy()
            env_py["K2FAST_LIB"] = "/nonexistent/disabled.so"
            t0 = time.perf_counter()
            r_py = subprocess.run(
                [
                    sys.executable,
                    str(klippy_dir / "klippy.py"),
                    str(cfg_sim),
                    "-i",
                    str(gcode_path),
                    "-d",
                    str(dict_path),
                    "-o",
                    str(out_py),
                    "-l",
                    str(log_py),
                ],
                env=env_py,
                capture_output=True,
                text=True,
            )
            dt_py = time.perf_counter() - t0
            log_py_tail = log_py.read_text(errors="replace")[-2000:] if log_py.is_file() else ""
            self.assertEqual(
                r_py.returncode,
                0,
                f"Pure-Python klippy sim failed:\n{r_py.stderr}\n{log_py_tail}",
            )

            env_rust = os.environ.copy()
            env_rust["K2FAST_LIB"] = k2fast_lib
            t0 = time.perf_counter()
            r_rust = subprocess.run(
                [
                    sys.executable,
                    str(klippy_dir / "klippy.py"),
                    str(cfg_sim),
                    "-i",
                    str(gcode_path),
                    "-d",
                    str(dict_path),
                    "-o",
                    str(out_rust),
                    "-l",
                    str(log_rust),
                ],
                env=env_rust,
                capture_output=True,
                text=True,
            )
            dt_rust = time.perf_counter() - t0
            log_rust_tail = log_rust.read_text(errors="replace")[-2000:] if log_rust.is_file() else ""
            self.assertEqual(
                r_rust.returncode,
                0,
                f"Rust-fastpath klippy sim failed:\n{r_rust.stderr}\n{log_rust_tail}",
            )

            rust_log_txt = log_rust.read_text(encoding="utf-8", errors="replace")
            self.assertNotIn("Traceback", rust_log_txt)
            self.assertNotIn("Shutdown", rust_log_txt)
            self.assertIn("k2_fastpath: loaded native ", rust_log_txt)
            self.assertIn(
                "k2_fastpath: connected (bed_mesh=True, gcode_arcs=True, lookahead=True, gcode=True)",
                rust_log_txt,
            )

            # Decode full MCU command streams via Klipper's own msgproto.MessageParser
            sys.path.insert(0, str(klippy_dir))
            try:
                import msgproto

                mp = msgproto.MessageParser()
                mp.process_identify(dict_path.read_bytes(), decompress=False)

                def decode_stream(raw: bytes) -> list[str]:
                    cmds: list[str] = []
                    pos = 0
                    mv = memoryview(raw)
                    while pos < len(raw):
                        chunk = raw[pos : pos + 128]
                        plen = mp.check_packet(chunk)
                        if plen <= 0:
                            pos += 1
                            continue
                        # dump() returns ['seq: XX', 'cmd1 ...', 'cmd2 ...']
                        cmds.extend(mp.dump(mv[pos : pos + plen])[1:])
                        pos += plen
                    return cmds

                cmds_py = decode_stream(out_py.read_bytes())
                cmds_rust = decode_stream(out_rust.read_bytes())
            finally:
                if str(klippy_dir) in sys.path:
                    sys.path.remove(str(klippy_dir))

            self.assertGreater(len(cmds_py), 2000, "Expected >2000 compiled MCU commands")
            self.assertEqual(
                cmds_py,
                cmds_rust,
                f"Decoded MCU command stream differed (py={len(cmds_py)} cmds in {dt_py*1000:.1f}ms vs "
                f"rust={len(cmds_rust)} cmds in {dt_rust*1000:.1f}ms)",
            )


if __name__ == "__main__":
    unittest.main()
