#!/usr/bin/env python3
"""End-to-end Klipper CoreXY simulator (`klippy.py -d -o`) tests for `k2fast`.

Verifies 100% bit-for-bit identical decoded MCU `queue_step` and
`queue_digital_out` command streams between pure-Python Klipper and the direct
native `libk2fast.so -> c_helper.so trapq_append` engine (`buffer_headroom: 0`)
across BOTH:
  1. `klippy.py -i` batch G-code streaming (preprocessed by `k2gcode`, with
     9x9 -> 57x57 bicubic `bed_mesh` + Z-fade, `G2`/`G3` arcs, `M106` fan
     lookahead callbacks, `SET_PRESSURE_ADVANCE` callbacks, `SET_VELOCITY_LIMIT`,
     `SET_MAX_FLOW`, and mid-print `EXCLUDE_OBJECT`), AND
  2. `[virtual_sdcard]` (`M23` + `M24`) 32 KiB raw `os.pread` byte-block
     streaming spanning multiple 32 KiB chunk boundaries!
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
        try:
            import cffi

            cffi.FFI().dlopen(str(so))
            return
        except Exception:
            so.unlink()
    for cand in (
        os.environ.get("K2CHELPER_LIB"),
        str(ROOT / "k2chelper" / "libk2chelper.so"),
        str(ROOT / "target" / "release" / "libk2chelper.so"),
        str(ROOT / "target" / "debug" / "libk2chelper.so"),
    ):
        if cand and os.path.isfile(cand):
            try:
                import cffi

                cffi.FFI().dlopen(cand)
                shutil.copy2(cand, so)
                so.chmod(0o755)
                return
            except Exception:
                continue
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


def _build_sim_cfg(sd_dir: Path | None = None, max_jerk: float = 0.0) -> str:
    points_lines = []
    for y in range(9):
        row = [f"{0.06 * math.sin(x * 0.45) * math.cos(y * 0.45):.6f}" for x in range(9)]
        points_lines.append("#*# \t" + ", ".join(row))
    points_str = "\n".join(points_lines)
    sd_section = f"\n[virtual_sdcard]\npath: {sd_dir}\n" if sd_dir is not None else ""
    jerk_line = f"\nmax_jerk: {max_jerk}" if max_jerk > 0.0 else ""

    return f"""
[mcu]
serial: /dev/ttyS2

[printer]
kinematics: corexy
max_velocity: 800
max_accel: 30000
max_z_velocity: 30
max_z_accel: 1000
square_corner_velocity: 5.0
minimum_cruise_ratio: 0.5
buffer_headroom: 0{jerk_line}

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

[fan]
pin: PC2

[input_shaper]
shaper_type_x: mzv
shaper_freq_x: 54.8
shaper_type_y: mzv
shaper_freq_y: 45.4

[gcode_arcs]
resolution: 1.0
max_deviation: 0.01

[exclude_object]

[gcode_macro SILENT_MODE]
variable_on: 0
gcode:
    {{% set on = params.ENABLE|default(1)|int %}}
    SET_GCODE_VARIABLE MACRO=SILENT_MODE VARIABLE=on VALUE={{1 if on else 0}}

[gcode_macro M204]
rename_existing: M204.1
gcode:
    {{% if printer["gcode_macro SILENT_MODE"].on|int %}}
        {{% set s = params.S|default(params.P|default(params.T|default(0)))|float %}}
        M204.1 S{{[s, 2500]|min if s > 0 else 2500}}
    {{% else %}}
        M204.1 {{rawparams}}
    {{% endif %}}

[force_move]
enable_force_move: True
{sd_section}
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

[k2_fastpath]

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


def _decode_mcu_stream(klippy_dir: Path, dict_path: Path, raw: bytes) -> list[str]:
    sys.path.insert(0, str(klippy_dir))
    try:
        import msgproto

        mp = msgproto.MessageParser()
        mp.process_identify(dict_path.read_bytes(), decompress=False)
        cmds: list[str] = []
        pos = 0
        mv = memoryview(raw)
        while pos < len(raw):
            chunk = raw[pos : pos + 128]
            plen = mp.check_packet(chunk)
            if plen <= 0:
                pos += 1
                continue
            cmds.extend(mp.dump(mv[pos : pos + plen])[1:])
            pos += plen
        return cmds
    finally:
        if str(klippy_dir) in sys.path:
            sys.path.remove(str(klippy_dir))


def _partition_mcu_stream(cmds: list[str]) -> tuple[list[str], list[str], dict[str, list[str]]]:
    """Return (global_stepper_cmds, non_oid_cmds, per_oid_cmds).

    In `-o` (`SQT_DEBUGFILE`, 1e12 Hz unpaced) simulator mode on multi-core hosts,
    `serialqueue`'s background I/O thread drains independent `command_queue`s
    concurrently with Python's `flush_callbacks` loop (e.g. `[fan]` `cq` vs
    `stepper_enable` `default_cq`), whereas all steppers share `steppersync`'s
    single `cq` and every `oid`'s causal command stream is 100% deterministic.
    """
    stepper_prefixes = ("queue_step ", "set_next_step_dir ", "reset_step_clock ")
    global_stepper: list[str] = []
    non_oid: list[str] = []
    per_oid: dict[str, list[str]] = {}
    for cmd in cmds:
        if cmd.startswith(stepper_prefixes):
            global_stepper.append(cmd)
        oid_key = None
        for tok in cmd.split():
            if tok.startswith("oid="):
                oid_key = tok
                break
        if oid_key is None:
            non_oid.append(cmd)
        else:
            per_oid.setdefault(oid_key, []).append(cmd)
    return global_stepper, non_oid, per_oid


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

            cfg_sim = td_path / "sim_k2plus.cfg"
            cfg_sim.write_text(_build_sim_cfg(sd_dir=None), encoding="utf-8")

            gcode_path = td_path / "job.gcode"
            glines = [
                "; generated by OrcaSlicer 2.2.0\n",
                "SET_KINEMATIC_POSITION X=175 Y=175 Z=5\n",
                "BED_MESH_PROFILE LOAD=default\n",
                "SET_MAX_FLOW FLOW=24.0\n",
                "G90\n",
                "M83\n",
                "G92 E0\n",
            ]
            for layer in range(1, 5):
                z = 0.2 * layer if layer < 4 else 10.5  # Layer 4 crosses bed_mesh fade_end=10.0!
                glines.append(f"G0 X40.000 Y40.000 Z{z:.3f} F24000\n")
                glines.append(f"M106 S{60 * layer}\n")
                if layer == 2:
                    glines.append("SILENT_MODE ENABLE=1\n")
                    glines.append("M204 S16000\n")
                    glines.append("SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=8.0\n")
                    glines.append("SET_PRESSURE_ADVANCE ADVANCE=0.032\n")
                if layer == 3:
                    glines.append("SILENT_MODE ENABLE=0\n")
                    glines.append("M204 P18000 T22000\n")
                    glines.append("EXCLUDE_OBJECT NAME=part_b_id_1_copy_0\n")
                for idx, (oname, ox, oy) in enumerate((("part_a", 60.0, 60.0), ("part_b", 220.0, 220.0))):
                    glines.append(f"; printing object {oname} id:{idx} copy 0\n")
                    glines.append(f"M204 S{14000 + idx * 4000}\n")
                    glines.append(f"G0 X{ox:.3f} Y{oy:.3f} F36000\n")
                    for seg in range(120):
                        ang = 2.0 * math.pi * (seg + 1) / 120.0
                        x = ox + 35.0 * math.cos(ang)
                        y = oy + 35.0 * math.sin(ang)
                        glines.append(f"G1 X{x:.4f} Y{y:.4f} E0.03200 F30000\n")
                    # Retract + arc + unretract inside each object (tests ExcludeObject extruder_adj!)
                    glines.append("G1 E-0.60000 F3600\n")
                    glines.append(f"G2 X{ox + 20.0:.3f} Y{oy + 20.0:.3f} I-15.000 J20.000 E0.85000 F18000\n")
                    glines.append("G1 E0.60000 F3600\n")
                    glines.append(f"G3 X{ox + 35.0:.3f} Y{oy:.3f} I15.000 J-20.000 E0.85000 F18000\n")
                    glines.append(f"; stop printing object {oname} id:{idx} copy 0\n")
            glines.append("FASTPATH_STATUS\n")
            glines.append("M400\n")
            gcode_path.write_text("".join(glines), encoding="utf-8")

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

            def run_batch_sim(tag: str, k2fast_val: str) -> tuple[Path, Path, float]:
                out_p = td_path / f"mcu_{tag}.bin"
                log_p = td_path / f"klippy_{tag}.log"
                fifo_p = td_path / f"cmd_{tag}.fifo"
                os.mkfifo(fifo_p)
                env_sim = os.environ.copy()
                env_sim["K2FAST_LIB"] = k2fast_val
                t0 = time.perf_counter()
                proc = subprocess.Popen(
                    [
                        sys.executable,
                        str(klippy_dir / "klippy.py"),
                        str(cfg_sim),
                        "-i",
                        str(fifo_p),
                        "-d",
                        str(dict_path),
                        "-o",
                        str(out_p),
                        "-l",
                        str(log_p),
                    ],
                    env=env_sim,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
                try:
                    with open(fifo_p, "w", encoding="utf-8") as wf:
                        wf.write(preprocessed)
                        if not preprocessed.endswith("\n"):
                            wf.write("\n")
                        wf.flush()
                        deadline = time.monotonic() + 45.0
                        for target_to in ("600", "601"):
                            cmd_str = (
                                f"M400\nSET_IDLE_TIMEOUT TIMEOUT={target_to}\n"
                                if target_to == "600"
                                else f"SET_IDLE_TIMEOUT TIMEOUT={target_to}\n"
                            )
                            wf.write(cmd_str)
                            wf.flush()
                            sync_ok = False
                            while time.monotonic() < deadline:
                                if proc.poll() is not None:
                                    break
                                if log_p.is_file():
                                    txt = log_p.read_text(encoding="utf-8", errors="replace")
                                    if f"idle_timeout: Timeout set to {target_to}.00 s" in txt:
                                        sync_ok = True
                                        break
                                time.sleep(0.01)
                            self.assertTrue(
                                sync_ok,
                                f"Batch M400 drain ({target_to}s) did not complete ({tag})",
                            )
                        time.sleep(0.05)
                    _, stderr_txt = proc.communicate(timeout=15.0)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
                dt_sim = time.perf_counter() - t0
                log_tail = log_p.read_text(errors="replace")[-2000:] if log_p.is_file() else ""
                self.assertEqual(
                    proc.returncode,
                    0,
                    f"klippy batch sim ({tag}) failed:\n{stderr_txt}\n{log_tail}",
                )
                return out_p, log_p, dt_sim

            out_py, log_py, dt_py = run_batch_sim("py", "/nonexistent/disabled.so")
            out_rust, log_rust, dt_rust = run_batch_sim("rust", k2fast_lib)

            rust_log_txt = log_rust.read_text(encoding="utf-8", errors="replace")
            self.assertNotIn("Traceback", rust_log_txt)
            self.assertNotIn("Shutdown", rust_log_txt)
            self.assertIn("k2_fastpath: loaded native ", rust_log_txt)
            self.assertIn(
                "k2_fastpath: connected direct C trapq_append engine "
                "(virtual_sdcard=False, bed_mesh=True, gcode_arcs=True, exclude_object=True)",
                rust_log_txt,
            )
            self.assertIn("direct_trapq=True", rust_log_txt)
            st_batch = [
                ln for ln in rust_log_txt.splitlines() if "k2_fastpath: native_loaded=True" in ln
            ][-1]
            kv_batch = dict(
                tok.split("=", 1) for tok in st_batch.split() if "=" in tok and not tok.startswith("lib=")
            )
            self.assertGreaterEqual(int(kv_batch["vel_limits"]), 8)
            self.assertGreaterEqual(int(kv_batch["eo_markers"]), 12)
            self.assertGreaterEqual(int(kv_batch["excluded_moves"]), 200)

            cmds_py = _decode_mcu_stream(klippy_dir, dict_path, out_py.read_bytes())
            cmds_rust = _decode_mcu_stream(klippy_dir, dict_path, out_rust.read_bytes())

            self.assertGreater(len(cmds_py), 2000, "Expected >2000 compiled MCU commands")
            msg = (
                f"Decoded MCU command stream differed (py={len(cmds_py)} cmds in {dt_py*1000:.1f}ms vs "
                f"rust={len(cmds_rust)} cmds in {dt_rust*1000:.1f}ms)"
            )
            st_py, noid_py, oid_py = _partition_mcu_stream(cmds_py)
            st_rs, noid_rs, oid_rs = _partition_mcu_stream(cmds_rust)
            self.assertEqual(len(cmds_py), len(cmds_rust), msg)
            self.assertEqual(noid_py, noid_rs, msg)
            self.assertEqual(st_py, st_rs, msg)
            self.assertEqual(oid_py, oid_rs, msg)

    def test_virtual_sdcard_32k_direct_trapq_produces_bit_identical_mcu_steps(self):
        k2fast_lib = _find_k2fast_lib()
        self.assertIsNotNone(k2fast_lib, "libk2fast.so must be built for virtual_sdcard E2E test")

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            klippy_dir = _find_or_assemble_klippy(td_path)
            _ensure_host_c_helper(klippy_dir)

            dict_path = td_path / "k2plus_sim.dict"
            dict_path.write_text(json.dumps(MCU_DICT), encoding="utf-8")

            sd_dir = td_path / "gcodes"
            sd_dir.mkdir(parents=True, exist_ok=True)
            cfg_sim = td_path / "sim_vsd.cfg"
            cfg_sim.write_text(_build_sim_cfg(sd_dir=sd_dir), encoding="utf-8")

            # Build an >85 KiB 800 mm/s (F48000) G-code file spanning 3+ 32 KiB pread blocks,
            # with lines crossing exact 32768-byte boundaries, G2/G3 arcs, 9x9->57x57 bed_mesh,
            # G90/G91/M82/M83/G92 modals, M106 fan lookahead callbacks, and SET_VELOCITY_LIMIT!
            sd_job = sd_dir / "fast800.gcode"
            lines = [
                "; 800 mm/s virtual_sdcard -> libk2fast.so -> trapq_append E2E test\n",
                "SET_KINEMATIC_POSITION X=175 Y=175 Z=2.0\n",
                "BED_MESH_PROFILE LOAD=default\n",
                "EXCLUDE_OBJECT_DEFINE NAME=obj_keep CENTER=100,100\n",
                "EXCLUDE_OBJECT_DEFINE NAME=obj_skip CENTER=250,250\n",
                "G90\n",
                "M83\n",
                "G92 E0\n",
                "G0 X75.000 Y175.000 Z0.240 F48000\n",
            ]
            for i in range(1, 2081):
                if i == 641:
                    # Exclude obj_skip mid-SD-stream and test SILENT_MODE M204 clamping!
                    lines.append("EXCLUDE_OBJECT NAME=obj_skip\n")
                    lines.append("SILENT_MODE ENABLE=1\n")
                elif i == 1121:
                    lines.append("SILENT_MODE ENABLE=0\n")

                if i % 80 == 1:
                    blk_idx = i // 80
                    oname = "obj_skip" if (blk_idx % 2 == 1) else "obj_keep"
                    lines.append(f"EXCLUDE_OBJECT_START NAME={oname}\n")
                    lines.append(f"M204 S{14000 + (blk_idx % 8) * 1000}\n")

                ang = 2.0 * math.pi * i / 300.0
                r = 90.0 + 10.0 * math.sin(i * 0.05)
                x = 175.0 + r * math.cos(ang)
                y = 175.0 + r * math.sin(ang)
                lines.append(f"G1 X{x:.4f} Y{y:.4f} E0.04150 F48000 ; seg {i:04d}\n")
                if i % 80 == 0:
                    blk_idx = (i - 1) // 80
                    oname = "obj_skip" if (blk_idx % 2 == 1) else "obj_keep"
                    lines.append("G1 E-0.5000 F3600\n")
                    lines.append(
                        f"G2 X{x + 8.0:.4f} Y{y + 8.0:.4f} I4.0000 J4.0000 E0.32000 F36000\n"
                    )
                    lines.append("G1 E0.5000 F3600\n")
                    lines.append(f"EXCLUDE_OBJECT_END NAME={oname}\n")
                    lines.append(f"M106 S{40 + (blk_idx % 7) * 30}\n")
                    lines.append(
                        f"SET_VELOCITY_LIMIT ACCEL={18000 + (blk_idx % 6) * 1500} "
                        f"SQUARE_CORNER_VELOCITY={5.0 + 0.5 * (blk_idx % 6):.1f}\n"
                    )
                    lines.append(f"SET_PRESSURE_ADVANCE ADVANCE={0.030 + 0.002 * (blk_idx % 6):.4f}\n")
                    lines.append("G91\nG1 Z0.040 F1800\nG90\nG92 E0\n")
            lines.append("FASTPATH_STATUS\n")
            lines.append("G4 P2000\n")
            lines.append("M400\n")
            sd_payload = "".join(lines)
            sd_job.write_text(sd_payload, encoding="utf-8")
            self.assertGreater(sd_job.stat().st_size, 75000)

            def run_vsd_sim(tag: str, k2fast_so: str) -> tuple[bytes, str, float]:
                fifo_path = td_path / f"cmd_{tag}.fifo"
                os.mkfifo(fifo_path)
                out_bin = td_path / f"mcu_vsd_{tag}.bin"
                log_file = td_path / f"klippy_vsd_{tag}.log"
                env = os.environ.copy()
                env["K2FAST_LIB"] = k2fast_so

                t0 = time.perf_counter()
                proc = subprocess.Popen(
                    [
                        sys.executable,
                        str(klippy_dir / "klippy.py"),
                        str(cfg_sim),
                        "-i",
                        str(fifo_path),
                        "-d",
                        str(dict_path),
                        "-o",
                        str(out_bin),
                        "-l",
                        str(log_file),
                    ],
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
                try:
                    with open(fifo_path, "w", encoding="utf-8") as wf:
                        wf.write("M23 fast800.gcode\nM24\n")
                        wf.flush()
                        deadline = time.monotonic() + 45.0
                        done = False
                        while time.monotonic() < deadline:
                            if proc.poll() is not None:
                                break
                            if log_file.is_file():
                                txt = log_file.read_text(encoding="utf-8", errors="replace")
                                if "Exiting SD card print" in txt:
                                    done = True
                                    break
                            time.sleep(0.02)
                        self.assertTrue(
                            done,
                            f"virtual_sdcard run ({tag}) did not finish:\n"
                            + (log_file.read_text(errors="replace")[-2000:] if log_file.is_file() else ""),
                        )
                        # Deterministically drain both passes of `_flush_handler_debug` before closing
                        # `fifo_path` (Pass 1 flushes to `need_flush_time - 1.5` and returns `reactor.NOW`;
                        # Pass 2 flushes `need_flush_time + BGFLUSH_EXTRA_TIME`).
                        for target_to in ("600", "601"):
                            cmd_str = (
                                f"M400\nSET_IDLE_TIMEOUT TIMEOUT={target_to}\n"
                                if target_to == "600"
                                else f"SET_IDLE_TIMEOUT TIMEOUT={target_to}\n"
                            )
                            wf.write(cmd_str)
                            wf.flush()
                            sync_ok = False
                            while time.monotonic() < deadline:
                                if proc.poll() is not None:
                                    break
                                txt = log_file.read_text(encoding="utf-8", errors="replace")
                                if f"idle_timeout: Timeout set to {target_to}.00 s" in txt:
                                    sync_ok = True
                                    break
                                time.sleep(0.01)
                            self.assertTrue(
                                sync_ok,
                                f"Post-SD M400 drain ({target_to}s) did not complete ({tag})",
                            )
                        time.sleep(0.05)
                    # Closing `wf` sends clean EOF to GCodeIO -> flushes final steps and exits
                    _, stderr_txt = proc.communicate(timeout=15.0)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
                dt = time.perf_counter() - t0
                log_txt = log_file.read_text(encoding="utf-8", errors="replace")
                self.assertEqual(proc.returncode, 0, f"vsd {tag} failed:\n{stderr_txt}\n{log_txt[-2000:]}")
                return out_bin.read_bytes(), log_txt, dt

            raw_py, log_py, dt_py = run_vsd_sim("py", "/nonexistent/disabled.so")
            raw_rust, log_rust, dt_rust = run_vsd_sim("rust", k2fast_lib)

            self.assertNotIn("Traceback", log_rust)
            self.assertNotIn("Shutdown", log_rust)
            self.assertIn(
                "k2_fastpath: connected direct C trapq_append engine "
                "(virtual_sdcard=True, bed_mesh=True, gcode_arcs=True, exclude_object=True)",
                log_rust,
            )
            self.assertIn("Starting SD card print (position 0) [k2fast direct trapq]", log_rust)
            self.assertIn("Finished SD card print", log_rust)
            self.assertIn("direct_trapq=True", log_rust)

            # Verify FASTPATH_STATUS reported >2000 g1_moves, >70000 sd_bytes, >=3 sd_blocks,
            # and native execution of M204/SET_VELOCITY_LIMIT + ExcludeObject!
            status_lines = [
                ln for ln in log_rust.splitlines() if "k2_fastpath: native_loaded=True" in ln
            ]
            self.assertTrue(status_lines, f"FASTPATH_STATUS missing in log:\n{log_rust[-2000:]}")
            st_line = status_lines[-1]
            self.assertIn("direct_trapq=True", st_line)
            kv = dict(
                tok.split("=", 1) for tok in st_line.split() if "=" in tok and not tok.startswith("lib=")
            )
            self.assertGreaterEqual(int(kv["g1_moves"]), 2000)
            self.assertGreaterEqual(int(kv["trapq_moves"]), 1300)
            self.assertGreaterEqual(int(kv["sd_blocks"]), 3)
            self.assertGreaterEqual(int(kv["sd_bytes"]), 70000)
            self.assertGreaterEqual(int(kv["vel_limits"]), 10)
            self.assertGreaterEqual(int(kv["eo_markers"]), 10)
            self.assertGreaterEqual(int(kv["excluded_moves"]), 600)

            cmds_py = _decode_mcu_stream(klippy_dir, dict_path, raw_py)
            cmds_rust = _decode_mcu_stream(klippy_dir, dict_path, raw_rust)
            self.assertGreater(len(cmds_py), 3000)
            msg = (
                f"virtual_sdcard MCU stream differed (py={len(cmds_py)} in {dt_py*1000:.1f}ms vs "
                f"rust={len(cmds_rust)} in {dt_rust*1000:.1f}ms)"
            )
            st_py, noid_py, oid_py = _partition_mcu_stream(cmds_py)
            st_rs, noid_rs, oid_rs = _partition_mcu_stream(cmds_rust)
            self.assertEqual(len(cmds_py), len(cmds_rust), msg)
            self.assertEqual(noid_py, noid_rs, msg)
            self.assertEqual(st_py, st_rs, msg)
            self.assertEqual(oid_py, oid_rs, msg)

    def test_scurve_virtual_sdcard_32k_and_python_toolhead_bit_identical_mcu_steps(self):
        """Verify 7-segment constant-jerk S-curves produce 100% bit-identical MCU queue_step
        clocks between Python ToolHead and direct virtual_sdcard -> libk2fast.so -> k2chelper
        across G1, G2/G3 arcs, 9x9->57x57 bed_mesh Z-splits, ExcludeObject, and live JERK updates."""
        k2fast_lib = _find_k2fast_lib()
        if not k2fast_lib:
            self.skipTest("libk2fast.so not built yet")

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            klippy_dir = _find_or_assemble_klippy(td_path)
            _ensure_host_c_helper(klippy_dir)

            # Confirm active c_helper.so in klippy_dir exports bulk trapq_append_segs (k2chelper)
            import cffi

            probe_ffi = cffi.FFI()
            probe_ffi.cdef("void trapq_append_segs(void *, const void *, int);")
            probe_lib = probe_ffi.dlopen(str(klippy_dir / "chelper" / "c_helper.so"))
            if getattr(probe_lib, "trapq_append_segs", None) is None:
                self.skipTest("k2chelper trapq_append_segs not loaded")

            dict_path = td_path / "mcu.dict"
            dict_path.write_text(json.dumps(MCU_DICT), encoding="utf-8")

            sd_dir = td_path / "sdcard"
            sd_dir.mkdir()
            cfg_scurve = td_path / "sim_scurve.cfg"
            cfg_scurve.write_text(_build_sim_cfg(sd_dir=sd_dir, max_jerk=7_500_000.0), encoding="utf-8")
            cfg_trap = td_path / "sim_trap.cfg"
            cfg_trap.write_text(_build_sim_cfg(sd_dir=sd_dir, max_jerk=0.0), encoding="utf-8")

            sd_job = sd_dir / "scurve800.gcode"
            lines = [
                "SET_KINEMATIC_POSITION X=100 Y=100 Z=0.20\n",
                "BED_MESH_PROFILE LOAD=default\n",
                "EXCLUDE_OBJECT_DEFINE NAME=part_a CENTER=120,120 POLYGON=[[90,90],[150,90],[150,150],[90,150]]\n",
                "EXCLUDE_OBJECT_DEFINE NAME=part_b CENTER=230,230 POLYGON=[[200,200],[260,200],[260,260],[200,260]]\n",
                "EXCLUDE_OBJECT NAME=part_b\n",
                "G90\n",
                "M83\n",
                "G92 E0\n",
                "SET_MAX_FLOW FLOW=36.0\n",
                # Long multi-cell bed_mesh diagonal travel + extrusion (exercises super-move coalescing!)
                "G0 X30 Y30 Z0.20 F48000\n",
                "G1 X310 Y310 Z0.20 E9.5000 F24000\n",
                "G1 X30 Y310 Z0.20 E7.2000 F24000\n",
                "G2 X175 Y175 I72.5 J-67.5 E5.4000 F18000\n",
            ]
            for i in range(1, 901):
                if i % 90 == 1:
                    blk_idx = (i - 1) // 90
                    oname = "part_b" if (blk_idx % 2 == 1) else "part_a"
                    lines.append(f"EXCLUDE_OBJECT_START NAME={oname}\n")
                ang = i * 0.14
                r = 35.0 + (i % 60) * 1.4
                x = 175.0 + r * math.cos(ang)
                y = 175.0 + r * math.sin(ang)
                lines.append(f"G1 X{x:.4f} Y{y:.4f} E0.04500 F48000 ; sc {i:04d}\n")
                if i % 90 == 0:
                    blk_idx = (i - 1) // 90
                    oname = "part_b" if (blk_idx % 2 == 1) else "part_a"
                    lines.append("G1 E-0.4500 F3600\n")
                    lines.append(
                        f"G3 X{x - 6.0:.4f} Y{y + 6.0:.4f} I-3.0000 J3.0000 E0.25000 F30000\n"
                    )
                    lines.append("G1 E0.4500 F3600\n")
                    lines.append(f"EXCLUDE_OBJECT_END NAME={oname}\n")
                    jerk_val = 5_000_000 + (blk_idx % 4) * 1_500_000
                    lines.append(
                        f"SET_VELOCITY_LIMIT ACCEL={16000 + (blk_idx % 5) * 2000} "
                        f"JERK={jerk_val}\n"
                    )
                    lines.append("G91\nG1 Z0.050 F1800\nG90\n")
            lines.append("FASTPATH_STATUS\n")
            lines.append("G4 P2000\n")
            lines.append("M400\n")
            sd_payload = "".join(lines)
            sd_job.write_text(sd_payload, encoding="utf-8")
            self.assertGreater(sd_job.stat().st_size, 40000)

            trap_job = sd_dir / "trap800.gcode"
            trap_payload = "\n".join(
                (ln.split(" JERK=")[0] if ln.startswith("SET_VELOCITY_LIMIT ") else ln)
                for ln in sd_payload.splitlines()
            ) + "\n"
            trap_job.write_text(trap_payload, encoding="utf-8")

            def run_job(tag: str, cfg_path: Path, k2fast_so: str, gname: str = "scurve800.gcode") -> tuple[bytes, str]:
                fifo_path = td_path / f"cmd_sc_{tag}.fifo"
                os.mkfifo(fifo_path)
                out_bin = td_path / f"mcu_sc_{tag}.bin"
                log_file = td_path / f"klippy_sc_{tag}.log"
                env = os.environ.copy()
                env["K2FAST_LIB"] = k2fast_so
                proc = subprocess.Popen(
                    [
                        sys.executable,
                        str(klippy_dir / "klippy.py"),
                        str(cfg_path),
                        "-i",
                        str(fifo_path),
                        "-d",
                        str(dict_path),
                        "-o",
                        str(out_bin),
                        "-l",
                        str(log_file),
                    ],
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
                try:
                    with open(fifo_path, "w", encoding="utf-8") as wf:
                        wf.write(f"M23 {gname}\nM24\n")
                        wf.flush()
                        deadline = time.monotonic() + 45.0
                        done = False
                        while time.monotonic() < deadline:
                            if proc.poll() is not None:
                                break
                            if log_file.is_file():
                                txt = log_file.read_text(encoding="utf-8", errors="replace")
                                if "Exiting SD card print" in txt:
                                    done = True
                                    break
                            time.sleep(0.02)
                        self.assertTrue(done, f"S-curve run ({tag}) did not finish")
                        for target_to in ("600", "601"):
                            cmd_str = (
                                f"M400\nSET_IDLE_TIMEOUT TIMEOUT={target_to}\n"
                                if target_to == "600"
                                else f"SET_IDLE_TIMEOUT TIMEOUT={target_to}\n"
                            )
                            wf.write(cmd_str)
                            wf.flush()
                            sync_ok = False
                            while time.monotonic() < deadline:
                                if proc.poll() is not None:
                                    break
                                txt = log_file.read_text(encoding="utf-8", errors="replace")
                                if f"idle_timeout: Timeout set to {target_to}.00 s" in txt:
                                    sync_ok = True
                                    break
                                time.sleep(0.01)
                            self.assertTrue(
                                sync_ok,
                                f"Post-SD M400 drain ({target_to}s) failed ({tag})",
                            )
                        time.sleep(0.05)
                    _, stderr_txt = proc.communicate(timeout=15.0)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
                log_txt = log_file.read_text(encoding="utf-8", errors="replace")
                self.assertEqual(proc.returncode, 0, f"{tag} failed:\n{stderr_txt}\n{log_txt[-2000:]}")
                return out_bin.read_bytes(), log_txt

            raw_py, _log_py = run_job("py_scurve", cfg_scurve, "/nonexistent/disabled.so")
            raw_rs, log_rs = run_job("rs_scurve", cfg_scurve, k2fast_lib)
            raw_trap, _log_trap = run_job("rs_trap", cfg_trap, k2fast_lib, gname="trap800.gcode")

            self.assertIn("Starting SD card print (position 0) [k2fast direct trapq]", log_rs)
            cmds_py = _decode_mcu_stream(klippy_dir, dict_path, raw_py)
            cmds_rs = _decode_mcu_stream(klippy_dir, dict_path, raw_rs)
            cmds_trap = _decode_mcu_stream(klippy_dir, dict_path, raw_trap)

            st_py, noid_py, oid_py = _partition_mcu_stream(cmds_py)
            st_rs, noid_rs, oid_rs = _partition_mcu_stream(cmds_rs)
            st_tr, _noid_tr, _oid_tr = _partition_mcu_stream(cmds_trap)

            # 1. 100% bit-for-bit identical MCU step clocks between Python ToolHead S-curves
            #    and zero-Python libk2fast.so -> k2chelper S-curves!
            self.assertEqual(len(cmds_py), len(cmds_rs))
            self.assertEqual(noid_py, noid_rs)
            self.assertEqual(st_py, st_rs)
            self.assertEqual(oid_py, oid_rs)

            # 2. Confirm S-curves genuinely alter step timing vs JERK=0 trapezoidal while
            #    landing on the EXACT SAME final net microstep count on every single stepper!
            self.assertNotEqual(st_rs, st_tr)

            def net_steps_by_oid(stepper_cmds: list[str]) -> dict[str, int]:
                dirs: dict[str, int] = {}
                pos: dict[str, int] = {}
                for ln in stepper_cmds:
                    if ln.startswith("set_next_step_dir "):
                        kv = dict(tok.split("=", 1) for tok in ln.split()[1:])
                        dirs[kv["oid"]] = 1 if kv["dir"] == "1" else -1
                    elif ln.startswith("queue_step "):
                        kv = dict(tok.split("=", 1) for tok in ln.split()[1:])
                        oid = kv["oid"]
                        pos[oid] = pos.get(oid, 0) + dirs.get(oid, 1) * int(kv["count"])
                return pos

            # Note: final `SET_VELOCITY_LIMIT JERK=...` lines in `scurve800.gcode` keep S-curves active;
            # net displaced step counts on X, Y, Z, and E must match JERK=0 trapezoidal to 0 microsteps!
            self.assertEqual(net_steps_by_oid(st_rs), net_steps_by_oid(st_tr))


if __name__ == "__main__":
    unittest.main()
