#!/usr/bin/env python3
"""Patch Moonraker's file_manager/metadata.py to use the static Rust k2gcode preprocessor.

Usage:
    python3 nix/patch-moonraker-k2gcode.py /path/to/moonraker/components/file_manager/metadata.py

Idempotent when invoked multiple times; fails loudly with non-zero exit if the
expected upstream target blocks in metadata.py have changed.
"""

from __future__ import annotations

from pathlib import Path
import sys

SENTINEL = "# K2_OPENKLIPPER_K2GCODE_PATCH"

OLD_BASE_NOZZLE = """\
    def parse_nozzle_diameter(self) -> Optional[float]:
        return None

class UnknownSlicer(BaseSlicer):"""

NEW_BASE_NOZZLE = """\
    def parse_nozzle_diameter(self) -> Optional[float]:
        return None

    def parse_objects(self) -> Optional[List[Dict[str, Any]]]:
        import shlex
        objects: List[Dict[str, Any]] = []
        seen: set[str] = set()
        for raw_line in self.header_data.splitlines():
            line = raw_line.strip()
            if not line.startswith("EXCLUDE_OBJECT_DEFINE"):
                continue
            rest = line[len("EXCLUDE_OBJECT_DEFINE"):].strip()
            if not rest:
                continue
            lex = shlex.shlex(rest, posix=True)
            lex.whitespace_split = True
            lex.commenters = "#;"
            params: Dict[str, str] = {}
            try:
                for tok in lex:
                    if "=" in tok:
                        key, val = tok.split("=", 1)
                        params[key.upper()] = val
            except ValueError:
                continue
            if "RESET" in params:
                objects.clear()
                seen.clear()
                continue
            obj_name = params.get("NAME")
            if not obj_name or obj_name in seen:
                continue
            seen.add(obj_name)
            entry: Dict[str, Any] = {"name": obj_name}
            center_raw = params.get("CENTER")
            if center_raw is not None:
                try:
                    center_val = json.loads(f"[{center_raw}]")
                    if isinstance(center_val, list) and len(center_val) >= 2:
                        entry["center"] = [float(center_val[0]), float(center_val[1])]
                except Exception:
                    pass
            poly_raw = params.get("POLYGON")
            if poly_raw is not None:
                try:
                    poly_val = json.loads(poly_raw)
                    if isinstance(poly_val, list):
                        entry["polygon"] = [
                            [float(pt[0]), float(pt[1])]
                            for pt in poly_val
                            if isinstance(pt, (list, tuple)) and len(pt) >= 2
                        ]
                except Exception:
                    pass
            objects.append(entry)
        return objects if objects else None

class UnknownSlicer(BaseSlicer):"""

OLD_SUPPORTED_DATA = """\
    'filament_total',
    'filament_weight_total',
    'thumbnails']"""

NEW_SUPPORTED_DATA = """\
    'filament_total',
    'filament_weight_total',
    'thumbnails',
    'objects']"""

OLD_PROCESS_OBJECTS = """\
def process_objects(file_path: str, slicer: BaseSlicer, name: str) -> bool:
    try:
        from preprocess_cancellation import (
            preprocess_slicer,
            preprocess_cura,
            preprocess_ideamaker,
            preprocess_m486
        )
    except ImportError:
        logger.info("Module 'preprocess-cancellation' failed to load")
        return False
    fname = os.path.basename(file_path)
    logger.info(
        f"Performing Object Processing on file: {fname}, "
        f"sliced by {name}"
    )
    with tempfile.TemporaryDirectory() as tmp_dir_name:
        tmp_file = os.path.join(tmp_dir_name, fname)
        with open(file_path, 'r') as in_file:
            with open(tmp_file, 'w') as out_file:
                try:
                    if slicer.has_m486_objects:
                        processor = preprocess_m486
                    elif isinstance(slicer, PrusaSlicer):
                        processor = preprocess_slicer
                    elif isinstance(slicer, Cura):
                        processor = preprocess_cura
                    elif isinstance(slicer, IdeaMaker):
                        processor = preprocess_ideamaker
                    else:
                        logger.info(
                            f"Object Processing Failed, slicer {name}"
                            "not supported"
                        )
                        return False
                    for line in processor(in_file):
                        out_file.write(line)
                except Exception as e:
                    logger.info(f"Object processing failed: {e}")
                    return False
        if os.path.islink(file_path):
            file_path = os.path.realpath(file_path)
        shutil.move(tmp_file, file_path)
    return True"""

NEW_PROCESS_OBJECTS = f"""\
{SENTINEL}
def _find_k2gcode_bin() -> Optional[str]:
    if "K2GCODE_BIN" in os.environ:
        env_bin = os.environ["K2GCODE_BIN"].strip()
        if env_bin:
            return (
                env_bin
                if os.path.isfile(env_bin) and os.access(env_bin, os.X_OK)
                else None
            )
    opt_bin = "/opt/k2-openklipper/k2gcode/k2gcode"
    if os.path.isfile(opt_bin) and os.access(opt_bin, os.X_OK):
        return opt_bin
    return shutil.which("k2gcode")


def process_objects(file_path: str, slicer: BaseSlicer, name: str) -> bool:
    if slicer.has_m486_objects:
        mode = "m486"
    elif isinstance(slicer, PrusaSlicer):
        mode = "slicer"
    elif isinstance(slicer, Cura):
        mode = "cura"
    elif isinstance(slicer, IdeaMaker):
        mode = "ideamaker"
    else:
        logger.info(
            f"Object Processing Failed, slicer {{name}}"
            "not supported"
        )
        return False

    fname = os.path.basename(file_path)
    k2gcode_bin = _find_k2gcode_bin()
    if k2gcode_bin is not None:
        import subprocess
        logger.info(
            f"Performing Object Processing on file: {{fname}}, "
            f"sliced by {{name}} (via k2gcode mode={{mode}})"
        )
        real_file_path = (
            os.path.realpath(file_path)
            if os.path.islink(file_path)
            else file_path
        )
        try:
            proc = subprocess.run(
                [k2gcode_bin, "preprocess", "--mode", mode, real_file_path],
                capture_output=True,
                text=True,
                check=False,
            )
        except Exception as e:
            logger.info(f"Object processing failed: {{e}}")
            return False
        if proc.returncode != 0:
            detail = (proc.stderr or proc.stdout or "").strip()
            logger.info(
                f"Object processing via k2gcode failed "
                f"(rc={{proc.returncode}}): {{detail}}"
            )
            return False
        return True

    try:
        from preprocess_cancellation import (
            preprocess_slicer,
            preprocess_cura,
            preprocess_ideamaker,
            preprocess_m486
        )
    except ImportError:
        logger.info("Module 'preprocess-cancellation' failed to load")
        return False
    logger.info(
        f"Performing Object Processing on file: {{fname}}, "
        f"sliced by {{name}}"
    )
    with tempfile.TemporaryDirectory() as tmp_dir_name:
        tmp_file = os.path.join(tmp_dir_name, fname)
        with open(file_path, 'r') as in_file:
            with open(tmp_file, 'w') as out_file:
                try:
                    if mode == "m486":
                        processor = preprocess_m486
                    elif mode == "slicer":
                        processor = preprocess_slicer
                    elif mode == "cura":
                        processor = preprocess_cura
                    else:
                        processor = preprocess_ideamaker
                    for line in processor(in_file):
                        out_file.write(line)
                except Exception as e:
                    logger.info(f"Object processing failed: {{e}}")
                    return False
        if os.path.islink(file_path):
            file_path = os.path.realpath(file_path)
        shutil.move(tmp_file, file_path)
    return True"""


def patch_metadata_file(path: Path) -> bool:
    if not path.is_file():
        raise FileNotFoundError(f"metadata.py not found: {path}")

    source = path.read_text(encoding="utf-8")

    if SENTINEL in source:
        if "def _find_k2gcode_bin(" not in source or "def parse_objects(" not in source:
            raise RuntimeError(
                f"{path}: found partial {SENTINEL} marker without complete patch"
            )
        compile(source, str(path), "exec")
        return False

    if OLD_PROCESS_OBJECTS not in source:
        raise RuntimeError(
            f"{path}: expected upstream process_objects() block not found"
        )

    patched = source
    if "def parse_objects(self)" not in patched:
        if OLD_BASE_NOZZLE not in patched:
            raise RuntimeError(
                f"{path}: expected BaseSlicer.parse_nozzle_diameter() anchor not found"
            )
        patched = patched.replace(OLD_BASE_NOZZLE, NEW_BASE_NOZZLE, 1)

    if "'objects']" not in patched and '"objects"]' not in patched:
        if OLD_SUPPORTED_DATA not in patched:
            raise RuntimeError(
                f"{path}: expected SUPPORTED_DATA anchor not found"
            )
        patched = patched.replace(OLD_SUPPORTED_DATA, NEW_SUPPORTED_DATA, 1)

    patched = patched.replace(OLD_PROCESS_OBJECTS, NEW_PROCESS_OBJECTS, 1)

    # Verify patched Python file compiles cleanly before writing
    compile(patched, str(path), "exec")
    path.write_text(patched, encoding="utf-8")
    return True


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(
            "usage: patch-moonraker-k2gcode.py /path/to/metadata.py",
            file=sys.stderr,
        )
        return 2
    target = Path(argv[1])
    changed = patch_metadata_file(target)
    status = "patched" if changed else "already patched"
    print(f"patch-moonraker-k2gcode: {target} ({status})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
