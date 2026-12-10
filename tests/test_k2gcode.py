"""End-to-end unit, Moonraker metadata.py integration, and throughput tests
for the static pure-Rust `k2gcode` G-code object preprocessor and
`nix/patch-moonraker-k2gcode.py`.
"""

from __future__ import annotations

import base64
import glob
import importlib.util
import io
import json
import math
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

try:
    from PIL import Image
except ImportError:
    Image = None

ROOT = pathlib.Path(__file__).resolve().parents[1]
PATCHER_SCRIPT = ROOT / "nix" / "patch-moonraker-k2gcode.py"


def _is_runnable_host_k2gcode(path: str | os.PathLike[str] | None) -> bool:
    if not path:
        return False
    p = pathlib.Path(path)
    if not p.is_file() or not os.access(p, os.X_OK):
        return False
    try:
        res = subprocess.run(
            [str(p), "--version"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        return res.returncode == 0 and "k2gcode" in res.stdout
    except OSError:
        return False


def _resolve_k2gcode_bin() -> str | None:
    candidates = [
        os.environ.get("K2GCODE_BIN"),
        str(ROOT / "target" / "release" / "k2gcode"),
        str(ROOT / "target" / "debug" / "k2gcode"),
        str(ROOT / "k2gcode" / "target" / "release" / "k2gcode"),
        str(ROOT / "k2gcode" / "target" / "debug" / "k2gcode"),
        shutil.which("k2gcode"),
    ]
    for cand in candidates:
        if _is_runnable_host_k2gcode(cand):
            return str(pathlib.Path(cand).resolve())
    return None


def _locate_moonraker_metadata_py() -> pathlib.Path | None:
    env_path = os.environ.get("OKL_MOONRAKER_METADATA_PY")
    if env_path and pathlib.Path(env_path).is_file():
        return pathlib.Path(env_path)

    assembled = (
        ROOT
        / "moonraker"
        / "moonraker"
        / "components"
        / "file_manager"
        / "metadata.py"
    )
    if assembled.is_file():
        return assembled

    nix_bin = shutil.which("nix")
    if nix_bin:
        try:
            res = subprocess.run(
                [
                    nix_bin,
                    "build",
                    f"path:{ROOT}#moonraker",
                    "--no-link",
                    "--print-out-paths",
                ],
                capture_output=True,
                text=True,
                timeout=30,
                check=False,
            )
            if res.returncode == 0:
                out_dir = res.stdout.strip().splitlines()[-1]
                cand = (
                    pathlib.Path(out_dir)
                    / "moonraker"
                    / "components"
                    / "file_manager"
                    / "metadata.py"
                )
                if cand.is_file():
                    return cand
        except Exception:
            pass

    for match in sorted(
        glob.glob(
            "/nix/store/*-moonraker-upstream-*/moonraker/components/file_manager/metadata.py"
        )
    ):
        p = pathlib.Path(match)
        if p.is_file():
            return p

    return None


def _make_thumbnail_comment_block(width: int = 64, height: int = 64, nl: str = "\n") -> str:
    """Create a valid PrusaSlicer/OrcaSlicer `; thumbnail begin WxH LEN` PNG comment block."""
    if Image is not None:
        buf = io.BytesIO()
        img = Image.new("RGBA", (width, height), (32, 160, 240, 255))
        img.save(buf, format="PNG")
        png_bytes = buf.getvalue()
    else:
        # Minimal valid 1x1 PNG fallback if Pillow is absent
        png_bytes = base64.b64decode(
            "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg=="
        )
    b64 = base64.b64encode(png_bytes).decode("ascii")
    lines = [f"; thumbnail begin {width}x{height} {len(b64)}"]
    for i in range(0, len(b64), 76):
        lines.append(f"; {b64[i:i + 76]}")
    lines.append("; thumbnail end")
    return nl.join(lines) + nl


def _parse_defines_from_gcode(text: str) -> list[dict]:
    out = []
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line.startswith("EXCLUDE_OBJECT_DEFINE "):
            continue
        parts = line.split()
        entry: dict = {}
        for tok in parts[1:]:
            if "=" not in tok:
                continue
            k, v = tok.split("=", 1)
            if k == "NAME":
                entry["name"] = v
            elif k == "CENTER":
                cx, cy = v.split(",", 1)
                entry["center"] = [float(cx), float(cy)]
            elif k == "POLYGON":
                entry["polygon"] = json.loads(v)
        out.append(entry)
    return out


def _load_module_from_path(mod_name: str, path: pathlib.Path):
    spec = importlib.util.spec_from_file_location(mod_name, str(path))
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


K2GCODE_BIN = _resolve_k2gcode_bin()
MOONRAKER_METADATA_PY = _locate_moonraker_metadata_py()


@unittest.skipIf(K2GCODE_BIN is None, "host k2gcode binary not built")
class TestK2GcodeCli(unittest.TestCase):
    def test_orcaslicer_multi_object_thumbnails_wipe_tower_relative_and_arcs(self):
        with tempfile.TemporaryDirectory() as td:
            gcode_path = pathlib.Path(td) / "orca_multi.gcode"
            thumb_block = _make_thumbnail_comment_block(64, 64, nl="\r\n")
            lines = [
                "; HEADER_BLOCK_START",
                "; generated by OrcaSlicer 2.2.0 on 2026-02-01 at 10:00:00",
                "; total layer number: 2",
                "; HEADER_BLOCK_END",
            ]
            content = "\r\n".join(lines) + "\r\n" + thumb_block + "\r\n".join(
                [
                    "G90",
                    "M83",
                    "M104 S220",
                    "M140 S60",
                    "G28",
                    "G1 Z0.2 F600",
                    "G1 X2 Y10 E3.0 F1200 ; nozzle prime line outside objects",
                    "; printing object Benchy (Hull) #1 id:0 copy 0",
                    "G1 E-0.8 F2400 ; retract at prime end (2,10)",
                    "G0 X40 Y50 F12000",
                    "G1 E0.8 F2400 ; stationary unretract at (40,50)",
                    "G1 X90 E1.2 ; modal Y=50",
                    "G1 Y110 E1.4 ; modal X=90",
                    "G91",
                    "G1 X-50 Y0 E1.2 ; relative XY back to (40,110)",
                    "G90",
                    "G1 X40 Y50 E1.4",
                    "G1 X55 Y75 E-0.6 ; travel+retract should NOT expand hull if outside",
                    "; stop printing object Benchy (Hull) #1 id:0 copy 0",
                    "; WIPE_TOWER_START",
                    "G0 X300 Y300 F12000",
                    "G1 X320 Y320 E4.5 F2400",
                    "; WIPE_TOWER_END",
                    "; printing object Gear [Left] v2.1.stl id:1 copy 0",
                    "G0 X180 Y200 F12000",
                    # Full 360-degree CCW circle centered at (200, 200) with radius 20 (I=+20, J=0)
                    "G3 X180 Y200 I20 J0 E5.0 F1800",
                    "; stop printing object Gear [Left] v2.1.stl id:1 copy 0",
                    "; printing object Collinear Strip! id:2 copy 0",
                    "G0 X10 Y250 F12000",
                    "G1 X60 Y250 E1.5 F1800",
                    "; stop printing object Collinear Strip! id:2 copy 0",
                    "M104 S0",
                    "M140 S0",
                    "; first_layer_height = 0.2",
                    "; layer_height = 0.2",
                    "; total layers count = 2",
                    "; filament used [mm] = 1234.5",
                    "; total filament used [g] = 3.71",
                    "; estimated printing time (normal mode) = 12m 34s",
                    "",
                ]
            )
            gcode_path.write_bytes(content.encode("utf-8"))

            proc = subprocess.run(
                [K2GCODE_BIN, "preprocess", "--json", str(gcode_path)],
                capture_output=True,
                text=True,
                check=True,
            )
            summary = json.loads(proc.stdout)
            self.assertEqual(summary["objects_defined"], 3)
            self.assertFalse(summary["already_processed"])
            self.assertGreater(summary["bytes_out"], summary["bytes_in"])

            raw_out = gcode_path.read_bytes().decode("utf-8")
            # Verify CRLF line endings preserved across all lines
            for raw_line in raw_out.splitlines(keepends=True):
                self.assertTrue(
                    raw_line.endswith("\r\n"),
                    f"Line lost CRLF ending: {raw_line!r}",
                )
            # Verify base64 thumbnail comment block preserved byte-for-byte
            self.assertIn(thumb_block, raw_out)

            defines = {d["name"]: d for d in _parse_defines_from_gcode(raw_out)}
            self.assertEqual(
                set(defines.keys()),
                {
                    "Benchy_Hull_1_id_0_copy_0",
                    "Gear_Left_v2_1_stl_id_1_copy_0",
                    "Collinear_Strip_id_2_copy_0",
                },
            )

            # Object 0: rectangle [40, 90] x [50, 110], unpolluted by prime (2,10) or wipe tower (320,320)
            b_obj = defines["Benchy_Hull_1_id_0_copy_0"]
            self.assertAlmostEqual(b_obj["center"][0], 65.0, places=3)
            self.assertAlmostEqual(b_obj["center"][1], 80.0, places=3)
            xs = [p[0] for p in b_obj["polygon"]]
            ys = [p[1] for p in b_obj["polygon"]]
            self.assertAlmostEqual(min(xs), 40.0, places=3)
            self.assertAlmostEqual(max(xs), 90.0, places=3)
            self.assertAlmostEqual(min(ys), 50.0, places=3)
            self.assertAlmostEqual(max(ys), 110.0, places=3)

            # Object 1: G3 circle centered at (200, 200) R=20 -> bounds [180, 220] x [180, 220]
            g_obj = defines["Gear_Left_v2_1_stl_id_1_copy_0"]
            self.assertAlmostEqual(g_obj["center"][0], 200.0, places=3)
            self.assertAlmostEqual(g_obj["center"][1], 200.0, places=3)
            gxs = [p[0] for p in g_obj["polygon"]]
            gys = [p[1] for p in g_obj["polygon"]]
            self.assertAlmostEqual(min(gxs), 180.0, places=3)
            self.assertAlmostEqual(max(gxs), 220.0, places=3)
            self.assertAlmostEqual(min(gys), 180.0, places=3)
            self.assertAlmostEqual(max(gys), 220.0, places=3)
            self.assertGreaterEqual(len(g_obj["polygon"]), 8)

            # Object 2: collinear horizontal line -> 4-corner bbox fallback
            c_obj = defines["Collinear_Strip_id_2_copy_0"]
            self.assertEqual(len(c_obj["polygon"]), 4)
            self.assertAlmostEqual(c_obj["center"][0], 35.0, places=3)
            self.assertAlmostEqual(c_obj["center"][1], 250.0, places=3)

    def test_cura_ideamaker_and_m486_dialects_and_dropin_cli(self):
        with tempfile.TemporaryDirectory() as td:
            tdir = pathlib.Path(td)

            # 1. Cura multi-object with M82 absolute extrusion, NONMESH, LAYER, TIME_ELAPSED
            cura_file = tdir / "cura_job.gcode"
            cura_file.write_text(
                "\n".join(
                    [
                        ";FLAVOR:Marlin",
                        ";TIME:900",
                        ";Filament used: 2.50m",
                        ";Layer height: 0.2",
                        ";MINZ:0.2",
                        ";MAXZ:12.0",
                        ";LAYER_COUNT:60",
                        ";Generated with Cura_SteamEngine 5.7.2",
                        "G90",
                        "M82",
                        "G28",
                        "G92 E0",
                        ";LAYER:0",
                        ";TYPE:SKIRT",
                        "G0 X5 Y5",
                        "G1 X10 Y5 E0.5",
                        ";MESH:Tower Left.stl",
                        "G0 X30 Y40",
                        "G1 X60 Y40 E1.2",
                        "G1 X60 Y80 E2.0",
                        "G1 X30 Y80 E2.8",
                        ";MESH:NONMESH",
                        "G0 X290 Y290",
                        "G1 X295 Y295 E3.2 ; prime tower outside mesh",
                        ";MESH:Tower Right.stl",
                        "G0 X150 Y160",
                        "G1 X190 Y160 E4.0",
                        "G1 X190 Y210 E5.0",
                        ";TIME_ELAPSED:18.4",
                        "G1 X0 Y340 E4.2 ; park retract after TIME_ELAPSED",
                        "",
                    ]
                ),
                encoding="utf-8",
            )

            # 2. IdeaMaker with ;PRINTING: <name> / ;PRINTING: NON-OBJECT
            im_file = tdir / "ideamaker_job.gcode"
            im_file.write_text(
                "\n".join(
                    [
                        ";Sliced by ideaMaker 4.4.0, 2026-01-15",
                        ";Dimension: 350.000 350.000 350.000 0.400",
                        "G90",
                        "M83",
                        "G28",
                        ";LAYER:0",
                        ";HEIGHT:0.200",
                        ";PRINTING: NON-OBJECT",
                        "G0 X2 Y2",
                        "G1 X8 Y2 E0.4",
                        ";PRINTING: Clip_A (Front).stl",
                        "G0 X25 Y35",
                        "G1 X55 Y35 E0.8",
                        "G1 X55 Y65 E0.8",
                        ";PRINTING: NON-OBJECT",
                        "G0 X300 Y300",
                        ";PRINTING: Clip_B (Rear).stl",
                        "G0 X120 Y140",
                        "G1 X160 Y140 E0.9",
                        "G1 X160 Y180 E0.9",
                        ";PRINTING: NON-OBJECT",
                        "M84",
                        "",
                    ]
                ),
                encoding="utf-8",
            )

            # 3. M486 with T, A<name>, S<index>, S-1
            m486_file = tdir / "m486_job.gcode"
            m486_file.write_text(
                "\n".join(
                    [
                        "; Custom M486 multi-object G-code",
                        "M486 T3",
                        "M486 S0 AFirst Widget",
                        'M486 S1 A"Second Widget #2"',
                        "M486 S-1",
                        "G90",
                        "M83",
                        "M486 S0",
                        "G0 X10 Y10",
                        "G1 X30 Y10 E0.6",
                        "G1 X30 Y30 E0.6",
                        "M486 S-1",
                        "G0 X250 Y250",
                        "M486 S1",
                        "G0 X70 Y80",
                        "G1 X110 Y80 E0.9",
                        "G1 X110 Y120 E0.9",
                        "M486 S2",
                        "G0 X150 Y150",
                        "G1 X170 Y170 E0.7",
                        "M486 S-1",
                        "",
                    ]
                ),
                encoding="utf-8",
            )

            # Run via preprocess-cancellation drop-in positional args mode on all 3 files at once!
            subprocess.run(
                [K2GCODE_BIN, str(cura_file), str(im_file), str(m486_file)],
                capture_output=True,
                text=True,
                check=True,
            )

            cura_text = cura_file.read_text(encoding="utf-8")
            cura_defs = {d["name"]: d for d in _parse_defines_from_gcode(cura_text)}
            self.assertEqual(set(cura_defs.keys()), {"Tower_Left_stl", "Tower_Right_stl"})
            self.assertAlmostEqual(cura_defs["Tower_Left_stl"]["center"][0], 45.0, places=3)
            self.assertAlmostEqual(cura_defs["Tower_Left_stl"]["center"][1], 60.0, places=3)
            self.assertAlmostEqual(cura_defs["Tower_Right_stl"]["center"][0], 170.0, places=3)
            self.assertAlmostEqual(cura_defs["Tower_Right_stl"]["center"][1], 185.0, places=3)
            self.assertIn("EXCLUDE_OBJECT_START NAME=Tower_Left_stl\n", cura_text)
            self.assertIn("EXCLUDE_OBJECT_END NAME=Tower_Right_stl\n", cura_text)

            im_text = im_file.read_text(encoding="utf-8")
            im_defs = {d["name"]: d for d in _parse_defines_from_gcode(im_text)}
            self.assertEqual(
                set(im_defs.keys()),
                {"Clip_A_Front_stl", "Clip_B_Rear_stl"},
            )
            self.assertAlmostEqual(im_defs["Clip_A_Front_stl"]["center"][0], 40.0, places=3)
            self.assertAlmostEqual(im_defs["Clip_A_Front_stl"]["center"][1], 50.0, places=3)
            self.assertAlmostEqual(im_defs["Clip_B_Rear_stl"]["center"][0], 140.0, places=3)
            self.assertAlmostEqual(im_defs["Clip_B_Rear_stl"]["center"][1], 160.0, places=3)

            m486_text = m486_file.read_text(encoding="utf-8")
            m486_defs = {d["name"]: d for d in _parse_defines_from_gcode(m486_text)}
            self.assertEqual(
                set(m486_defs.keys()),
                {"First_Widget", "Second_Widget_2", "2"},
            )
            self.assertAlmostEqual(m486_defs["First_Widget"]["center"][0], 20.0, places=3)
            self.assertAlmostEqual(m486_defs["Second_Widget_2"]["center"][0], 90.0, places=3)
            self.assertAlmostEqual(m486_defs["2"]["center"][0], 160.0, places=3)
            # Active M486 command lines translated to comments + EXCLUDE_OBJECT_START/END
            for raw_line in m486_text.splitlines():
                stripped = raw_line.strip()
                self.assertFalse(
                    stripped.startswith("M486"),
                    f"Uncommented M486 line remained: {raw_line!r}",
                )

    def test_idempotency_and_symlink_target_preservation(self):
        with tempfile.TemporaryDirectory() as td:
            tdir = pathlib.Path(td)
            real_dir = tdir / "udisk_gcodes"
            link_dir = tdir / "virtual_sdcard"
            real_dir.mkdir()
            link_dir.mkdir()

            real_file = real_dir / "plate.gcode"
            link_file = link_dir / "plate_link.gcode"
            real_file.write_text(
                "\n".join(
                    [
                        "; generated by PrusaSlicer 2.8.1 on 2026-01-01",
                        "G90",
                        "M83",
                        "; printing object Part1.stl",
                        "G0 X20 Y30",
                        "G1 X50 Y30 E0.8",
                        "G1 X50 Y70 E0.9",
                        "; stop printing object Part1.stl",
                        "",
                    ]
                ),
                encoding="utf-8",
            )
            os.symlink(real_file, link_file)

            # First run via symlink path
            res1 = subprocess.run(
                [K2GCODE_BIN, "preprocess", "--json", str(link_file)],
                capture_output=True,
                text=True,
                check=True,
            )
            s1 = json.loads(res1.stdout)
            self.assertEqual(s1["objects_defined"], 1)
            self.assertFalse(s1["already_processed"])

            # Symlink itself must remain a symlink pointing to real_file, and zero .tmp leftovers
            self.assertTrue(link_file.is_symlink())
            self.assertEqual(link_file.resolve(), real_file.resolve())
            self.assertEqual(list(real_dir.glob(".*k2gcode*.tmp")), [])
            self.assertEqual(list(link_dir.glob(".*k2gcode*.tmp")), [])

            first_pass_text = real_file.read_text(encoding="utf-8")
            define_count = sum(
                1
                for ln in first_pass_text.splitlines()
                if ln.startswith("EXCLUDE_OBJECT_DEFINE ")
            )
            start_count = sum(
                1
                for ln in first_pass_text.splitlines()
                if ln.startswith("EXCLUDE_OBJECT_START ")
            )
            end_count = sum(
                1
                for ln in first_pass_text.splitlines()
                if ln.startswith("EXCLUDE_OBJECT_END ")
            )
            self.assertEqual(define_count, 1)
            self.assertEqual(start_count, 1)
            self.assertEqual(end_count, 1)

            stat_before = real_file.stat()

            # Second run must short-circuit in Pass 1 with zero disk writes
            res2 = subprocess.run(
                [K2GCODE_BIN, "preprocess", "--json", str(link_file)],
                capture_output=True,
                text=True,
                check=True,
            )
            s2 = json.loads(res2.stdout)
            self.assertTrue(s2["already_processed"])
            self.assertEqual(s2["bytes_in"], s2["bytes_out"])
            stat_after = real_file.stat()
            self.assertEqual(stat_before.st_ino, stat_after.st_ino)
            self.assertEqual(first_pass_text, real_file.read_text(encoding="utf-8"))

    def test_throughput_benchmark_100k_lines(self):
        with tempfile.TemporaryDirectory() as td:
            bench_file = pathlib.Path(td) / "bench_100k.gcode"
            buf = [
                "; generated by OrcaSlicer 2.2.0 on 2026-03-01 at 12:00:00",
                "G90",
                "M83",
                "G28",
            ]
            # 4 objects across 50 layers * ~2,000 lines/layer = ~100,000 lines
            obj_origins = [
                ("Obj_NW id:0 copy 0", 30.0, 30.0),
                ("Obj_NE id:1 copy 0", 200.0, 30.0),
                ("Obj_SW id:2 copy 0", 30.0, 200.0),
                ("Obj_SE id:3 copy 0", 200.0, 200.0),
            ]
            while len(buf) < 100_000:
                for name, ox, oy in obj_origins:
                    buf.append(f"; printing object {name}")
                    buf.append(f"G0 X{ox:.3f} Y{oy:.3f} F15000")
                    for step in range(60):
                        ang = (step / 60.0) * (2.0 * math.pi)
                        px = ox + 25.0 + 20.0 * math.cos(ang)
                        py = oy + 25.0 + 20.0 * math.sin(ang)
                        buf.append(f"G1 X{px:.3f} Y{py:.3f} E0.045 F6000")
                    buf.append(f"; stop printing object {name}")
                    if len(buf) >= 100_000:
                        break
            total_lines = len(buf)
            bench_file.write_text("\n".join(buf) + "\n", encoding="utf-8")
            size_mib = bench_file.stat().st_size / (1024.0 * 1024.0)

            t0 = time.perf_counter()
            proc = subprocess.run(
                [
                    K2GCODE_BIN,
                    "preprocess",
                    "--mode",
                    "slicer",
                    "--json",
                    str(bench_file),
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            elapsed_s = time.perf_counter() - t0
            summary = json.loads(proc.stdout)
            self.assertEqual(summary["objects_defined"], 4)
            self.assertFalse(summary["already_processed"])

            lines_per_sec = total_lines / max(elapsed_s, 1e-6)
            mib_per_sec = size_mib / max(elapsed_s, 1e-6)
            print(
                f"\n[k2gcode benchmark] {total_lines:,} lines ({size_mib:.2f} MiB) "
                f"in {elapsed_s * 1000.0:.2f} ms "
                f"({lines_per_sec:,.0f} lines/s, {mib_per_sec:.1f} MiB/s)",
                file=sys.stderr,
            )
            # Even under debug builds or heavy CI load, 100k lines should complete in < 2.5s
            self.assertLess(elapsed_s, 2.5)


class TestMoonrakerPatcherAndIntegration(unittest.TestCase):
    def test_patcher_fails_loudly_on_unexpected_upstream_file(self):
        with tempfile.TemporaryDirectory() as td:
            bogus = pathlib.Path(td) / "metadata.py"
            bogus.write_text("def process_objects():\n    return False\n", encoding="utf-8")
            res = subprocess.run(
                [sys.executable, str(PATCHER_SCRIPT), str(bogus)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(res.returncode, 0)

    @unittest.skipIf(
        K2GCODE_BIN is None or MOONRAKER_METADATA_PY is None,
        "requires host k2gcode binary and Moonraker metadata.py",
    )
    def test_patched_moonraker_extract_metadata_end_to_end_without_preprocess_cancellation(self):
        with tempfile.TemporaryDirectory() as td:
            tdir = pathlib.Path(td)
            patched_meta_py = tdir / "metadata.py"
            shutil.copyfile(MOONRAKER_METADATA_PY, patched_meta_py)

            # Run patcher twice to prove idempotency
            r1 = subprocess.run(
                [sys.executable, str(PATCHER_SCRIPT), str(patched_meta_py)],
                capture_output=True,
                text=True,
                check=True,
            )
            text_after_1 = patched_meta_py.read_text(encoding="utf-8")
            r2 = subprocess.run(
                [sys.executable, str(PATCHER_SCRIPT), str(patched_meta_py)],
                capture_output=True,
                text=True,
                check=True,
            )
            text_after_2 = patched_meta_py.read_text(encoding="utf-8")
            self.assertEqual(text_after_1, text_after_2)
            self.assertIn("already patched", r2.stdout)
            _ = r1

            mr_mod = _load_module_from_path("k2_patched_moonraker_metadata", patched_meta_py)

            # Create a realistic OrcaSlicer file with base64 PNG thumbnail + large header
            gcode_dir = tdir / "gcodes"
            gcode_dir.mkdir()
            orca_path = gcode_dir / "orca_plate.gcode"
            thumb_block = _make_thumbnail_comment_block(64, 64, nl="\n")
            big_post_thumb_padding = "; " + ("X" * 100) + "\n"
            padding_block = big_post_thumb_padding * 2_500  # ~257 KiB large slicer header/thumbnails

            orca_gcode = (
                "; HEADER_BLOCK_START\n"
                "; generated by OrcaSlicer 2.2.0 on 2026-03-10 at 09:30:00\n"
                "; HEADER_BLOCK_END\n"
                + thumb_block
                + padding_block
                + "\n".join(
                    [
                        "M104 S220",
                        "M140 S60",
                        "G90",
                        "M83",
                        "G28",
                        "; printing object Calibration Cube (20mm) id:0 copy 0",
                        "G0 X90 Y90 F12000",
                        "G1 X110 Y90 E0.8 F2400",
                        "G1 X110 Y110 E0.8",
                        "G1 X90 Y110 E0.8",
                        "G1 X90 Y90 E0.8",
                        "; stop printing object Calibration Cube (20mm) id:0 copy 0",
                        "; printing object Cylinder Boss.stl id:1 copy 0",
                        "G0 X185 Y200 F12000",
                        "G3 X185 Y200 I15 J0 E3.2 F1800",
                        "; stop printing object Cylinder Boss.stl id:1 copy 0",
                        "M84",
                        "; layer_height = 0.2",
                        "; first_layer_height = 0.2",
                        "; total layers count = 100",
                        "; first_layer_temperature = 220",
                        "; first_layer_bed_temperature = 60",
                        "; nozzle_diameter = 0.4",
                        "; filament_type = PLA",
                        '; filament_settings_id = "Generic PLA"',
                        "; filament used [mm] = 2450.5",
                        "; total filament used [g] = 7.31",
                        "; estimated printing time (normal mode) = 25m 10s",
                        "",
                    ]
                )
            )
            orca_path.write_text(orca_gcode, encoding="utf-8")

            # Also test Cura, IdeaMaker, and M486 through Moonraker's extract_metadata
            cura_path = gcode_dir / "cura_plate.gcode"
            cura_path.write_text(
                "\n".join(
                    [
                        ";FLAVOR:Marlin",
                        ";TIME:600",
                        ";Filament used: 1.5m",
                        ";Layer height: 0.2",
                        ";MINZ:0.2",
                        ";MAXZ:10.0",
                        ";LAYER_COUNT:50",
                        ";Generated with Cura_SteamEngine 5.7.0",
                        "M190 S60",
                        "M109 S210",
                        "G90",
                        "M82",
                        "G92 E0",
                        ";LAYER:0",
                        ";MESH:CuraPartA.stl",
                        "G0 X20 Y20",
                        "G1 X40 Y20 E1.0",
                        "G1 X40 Y50 E2.0",
                        ";MESH:NONMESH",
                        ";MESH:CuraPartB.stl",
                        "G0 X80 Y80",
                        "G1 X120 Y80 E3.0",
                        "G1 X120 Y120 E4.0",
                        ";TIME_ELAPSED:600.0",
                        "",
                    ]
                ),
                encoding="utf-8",
            )

            m486_path = gcode_dir / "m486_plate.gcode"
            m486_path.write_text(
                "\n".join(
                    [
                        "; generated by PrusaSlicer 2.8.0 on 2026-03-10 at 09:00:00",
                        "M486 T2",
                        "M486 S0 AAlpha_Obj",
                        "M486 S1 ABeta_Obj",
                        "M486 S-1",
                        "G90",
                        "M83",
                        "M486 S0",
                        "G0 X10 Y10",
                        "G1 X30 Y30 E1.0",
                        "M486 S1",
                        "G0 X60 Y60",
                        "G1 X90 Y90 E1.0",
                        "M486 S-1",
                        "; layer_height = 0.2",
                        "",
                    ]
                ),
                encoding="utf-8",
            )

            with mock.patch.dict(
                os.environ, {"K2GCODE_BIN": K2GCODE_BIN}, clear=False
            ), mock.patch.dict(
                sys.modules, {"preprocess_cancellation": None}, clear=False
            ):
                # Confirm importing preprocess_cancellation is genuinely blocked
                with self.assertRaises(ModuleNotFoundError):
                    __import__("preprocess_cancellation")

                meta_orca = mr_mod.extract_metadata(str(orca_path), check_objects=True)
                self.assertEqual(meta_orca.get("slicer"), "OrcaSlicer")
                self.assertAlmostEqual(meta_orca.get("layer_height"), 0.2)
                self.assertEqual(meta_orca.get("layer_count"), 100)
                self.assertEqual(meta_orca.get("estimated_time"), 25 * 60 + 10)
                self.assertAlmostEqual(meta_orca.get("filament_total"), 2450.5)
                if Image is not None:
                    self.assertTrue(meta_orca.get("thumbnails"))

                self.assertIn("objects", meta_orca)
                objs_by_name = {o["name"]: o for o in meta_orca["objects"]}
                self.assertEqual(
                    set(objs_by_name.keys()),
                    {
                        "Calibration_Cube_20mm_id_0_copy_0",
                        "Cylinder_Boss_stl_id_1_copy_0",
                    },
                )
                cube = objs_by_name["Calibration_Cube_20mm_id_0_copy_0"]
                self.assertEqual(cube["center"], [100.0, 100.0])
                self.assertGreaterEqual(len(cube["polygon"]), 4)

                cyl = objs_by_name["Cylinder_Boss_stl_id_1_copy_0"]
                self.assertEqual(cyl["center"], [200.0, 200.0])
                self.assertGreaterEqual(len(cyl["polygon"]), 8)

                # Re-running extract_metadata(check_objects=True) on already-processed file
                text_once = orca_path.read_text(encoding="utf-8")
                meta_orca_again = mr_mod.extract_metadata(str(orca_path), check_objects=True)
                self.assertEqual(orca_path.read_text(encoding="utf-8"), text_once)
                self.assertEqual(meta_orca_again["objects"], meta_orca["objects"])

                # Cura end-to-end
                meta_cura = mr_mod.extract_metadata(str(cura_path), check_objects=True)
                self.assertEqual(meta_cura.get("slicer"), "Cura")
                cura_objs = {o["name"]: o for o in meta_cura["objects"]}
                self.assertEqual(set(cura_objs.keys()), {"CuraPartA_stl", "CuraPartB_stl"})
                self.assertEqual(cura_objs["CuraPartA_stl"]["center"], [30.0, 35.0])
                self.assertEqual(cura_objs["CuraPartB_stl"]["center"], [100.0, 100.0])

                # M486 end-to-end
                meta_m486 = mr_mod.extract_metadata(str(m486_path), check_objects=True)
                m486_objs = {o["name"]: o for o in meta_m486["objects"]}
                self.assertEqual(set(m486_objs.keys()), {"Alpha_Obj", "Beta_Obj"})
                self.assertEqual(m486_objs["Alpha_Obj"]["center"], [20.0, 20.0])
                self.assertEqual(m486_objs["Beta_Obj"]["center"], [75.0, 75.0])

                # IdeaMaker end-to-end (including via symlink!)
                im_real = gcode_dir / "im_real.gcode"
                im_link = gcode_dir / "im_link.gcode"
                im_real.write_text(
                    "\n".join(
                        [
                            ";Sliced by ideaMaker 4.4.1, 2026-03-10",
                            ";Dimension: 350.000 350.000 350.000 0.400",
                            "M109 T0 S215",
                            "M190 S60",
                            "G90",
                            "M83",
                            ";LAYER:0",
                            ";HEIGHT:0.200",
                            ";PRINTING: Mount_Left.stl",
                            "G0 X30 Y40",
                            "G1 X70 Y40 E0.9",
                            "G1 X70 Y80 E0.9",
                            ";PRINTING: NON-OBJECT",
                            ";PRINTING: Mount_Right.stl",
                            "G0 X140 Y150",
                            "G1 X180 Y150 E0.9",
                            "G1 X180 Y190 E0.9",
                            ";PRINTING: NON-OBJECT",
                            ";Print Time: 1800",
                            "",
                        ]
                    ),
                    encoding="utf-8",
                )
                os.symlink(im_real, im_link)
                meta_im = mr_mod.extract_metadata(str(im_link), check_objects=True)
                self.assertTrue(im_link.is_symlink())
                self.assertEqual(meta_im.get("slicer"), "IdeaMaker")
                self.assertEqual(meta_im.get("estimated_time"), 1800.0)
                im_objs = {o["name"]: o for o in meta_im["objects"]}
                self.assertEqual(set(im_objs.keys()), {"Mount_Left_stl", "Mount_Right_stl"})
                self.assertEqual(im_objs["Mount_Left_stl"]["center"], [50.0, 60.0])
                self.assertEqual(im_objs["Mount_Right_stl"]["center"], [160.0, 170.0])

            # Also verify graceful fallback behavior when k2gcode binary is NOT installed
            missing_test = gcode_dir / "fallback_test.gcode"
            missing_test.write_text(
                "\n".join(
                    [
                        "; generated by OrcaSlicer 2.2.0 on 2026-03-10 at 09:30:00",
                        "G90",
                        "M83",
                        "; printing object LoneObj.stl",
                        "G0 X10 Y10",
                        "G1 X20 Y20 E0.5",
                        "; stop printing object LoneObj.stl",
                        "",
                    ]
                ),
                encoding="utf-8",
            )
            fake_pp = type(sys)("preprocess_cancellation")
            called_fallback = []

            def _fake_preprocess_slicer(in_file):
                called_fallback.append(True)
                yield "; fallback invoked\n"
                yield "EXCLUDE_OBJECT_DEFINE NAME=LoneObj_stl CENTER=15.000,15.000 POLYGON=[[10.0,10.0],[10.0,20.0],[20.0,20.0],[20.0,10.0]]\n"
                yield from in_file

            fake_pp.preprocess_slicer = _fake_preprocess_slicer
            fake_pp.preprocess_cura = _fake_preprocess_slicer
            fake_pp.preprocess_ideamaker = _fake_preprocess_slicer
            fake_pp.preprocess_m486 = _fake_preprocess_slicer

            with mock.patch.dict(
                os.environ, {"K2GCODE_BIN": "/nonexistent/k2gcode"}, clear=False
            ), mock.patch.dict(
                sys.modules, {"preprocess_cancellation": fake_pp}, clear=False
            ):
                meta_fb = mr_mod.extract_metadata(str(missing_test), check_objects=True)
                self.assertEqual(called_fallback, [True])
                self.assertEqual(meta_fb["objects"][0]["name"], "LoneObj_stl")


if __name__ == "__main__":
    unittest.main()
