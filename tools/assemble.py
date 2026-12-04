#!/usr/bin/env python3
"""Assemble a complete K2-OpenKlipper deployment/test tree from submodules + patches + k2-extras.

Works both locally (with git or GNU patch) and inside a Nix sandbox (read-only
source store paths, no .git metadata, GNU patch in PATH).
"""

import argparse
import os
import re
import shutil
import stat
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT_FILES = (
    "VERSION",
    "K2-BUILD-MANIFEST",
    "COPYING",
    "install.sh",
    "uninstall.sh",
    "switch-to-mainline.sh",
    "switch-to-stock.sh",
    "creality-update.sh",
    "system-nginx.conf",
)

ROOT_DIRS = (
    "config",
    "harkscreen",
    "harkcam",
    "host",
    "orca",
    "tools",
    "docs",
)


def make_writable(path: Path) -> None:
    """Ensure copied files/dirs from read-only Nix store paths are writable."""
    for dirpath, dirnames, filenames in os.walk(path):
        dp = Path(dirpath)
        try:
            dp.chmod(dp.stat().st_mode | stat.S_IWUSR | stat.S_IRUSR | stat.S_IXUSR)
        except OSError:
            pass
        for name in filenames:
            fp = dp / name
            if not fp.is_symlink():
                try:
                    fp.chmod(fp.stat().st_mode | stat.S_IWUSR | stat.S_IRUSR)
                except OSError:
                    pass


def ignore_junk(_directory, entries):
    return [
        e for e in entries
        if e in ("__pycache__", ".git", ".DS_Store") or e.endswith((".pyc", ".pyo"))
    ]


def apply_patch(target_dir: Path, patch_file: Path, strip: int = 1) -> None:
    """Apply a unified diff strictly (zero fuzz) using GNU patch or git apply."""
    patch_bin = shutil.which("patch")
    if patch_bin:
        cmd = [
            patch_bin,
            f"-p{strip}",
            "--batch",
            "--forward",
            "--no-backup-if-mismatch",
            "-F", "0",
            "-i", str(patch_file.resolve()),
        ]
        res = subprocess.run(cmd, cwd=str(target_dir), capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(
                f"patch failed for {patch_file} in {target_dir}:\n{res.stdout}\n{res.stderr}"
            )
        return

    git_bin = shutil.which("git")
    if git_bin:
        cmd = [
            git_bin,
            "apply",
            "--unsafe-paths",
            "--whitespace=nowarn",
            f"-p{strip}",
            str(patch_file.resolve()),
        ]
        res = subprocess.run(cmd, cwd=str(target_dir), capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(
                f"git apply failed for {patch_file} in {target_dir}:\n{res.stdout}\n{res.stderr}"
            )
        return

    raise RuntimeError("Neither 'patch' nor 'git' found in PATH to apply patches")


def detect_klipper_version(src_root: Path) -> str:
    klipper_dir = src_root / "upstream" / "klipper"
    git_bin = shutil.which("git")
    if git_bin and (klipper_dir / ".git").exists():
        res = subprocess.run(
            [git_bin, "-C", str(klipper_dir), "rev-parse", "--short=7", "HEAD"],
            capture_output=True,
            text=True,
        )
        if res.returncode == 0 and res.stdout.strip():
            return res.stdout.strip()
    manifest = src_root / "K2-BUILD-MANIFEST"
    if manifest.is_file():
        m = re.search(r"^klipper_commit=([0-9a-fA-F]+)", manifest.read_text(), re.M)
        if m:
            return m.group(1)[:7]
    return "d7cea5b"


def copy_tree_clean(src: Path, dst: Path, ignore=ignore_junk) -> None:
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst, symlinks=True, ignore=ignore)
    make_writable(dst)


def overlay_tree(src: Path, dst: Path) -> None:
    """Copy all files/dirs from src into dst, overwriting existing files."""
    for dirpath, dirnames, filenames in os.walk(src):
        dirnames[:] = [d for d in dirnames if d not in ("__pycache__", ".git")]
        rel = Path(dirpath).relative_to(src)
        target_dir = dst / rel
        target_dir.mkdir(parents=True, exist_ok=True)
        for name in filenames:
            if name.endswith((".pyc", ".pyo")) or name == ".DS_Store":
                continue
            sp = Path(dirpath) / name
            dp = target_dir / name
            shutil.copy2(sp, dp)
            if not dp.is_symlink():
                dp.chmod(dp.stat().st_mode | stat.S_IWUSR | stat.S_IRUSR)


def install_c_helper(c_helper_path: Path, klippy_dir: Path) -> None:
    chelper = klippy_dir / "chelper"
    dst = chelper / "c_helper.so"
    shutil.copy2(c_helper_path, dst)
    dst.chmod(0o755)
    # Stamp c_helper.so newer than all chelper C/H/__init__.py sources so
    # Klipper and switch-to-mainline.sh never try to invoke gcc on the K2.
    newest = 0.0
    for p in chelper.iterdir():
        if p.name.endswith((".c", ".h")) or p.name == "__init__.py":
            newest = max(newest, p.stat().st_mtime)
    stamp = max(newest + 10.0, dst.stat().st_mtime)
    os.utime(dst, (stamp, stamp))


def assemble_klippy(
    src_root: Path,
    out_dir: Path,
    k2_extras_dir: Path | None,
    c_helper: Path | None,
    klipper_version: str,
) -> None:
    upstream_klippy = src_root / "upstream" / "klipper" / "klippy"
    if not (upstream_klippy / "klippy.py").is_file():
        raise RuntimeError(
            f"Missing upstream Klipper submodule at {upstream_klippy}. "
            "Run: git submodule update --init --recursive"
        )
    out_klippy = out_dir / "klippy"
    copy_tree_clean(upstream_klippy, out_klippy)

    patch_dir = src_root / "patches" / "klipper"
    if patch_dir.is_dir():
        for pf in sorted(patch_dir.glob("*.patch")):
            apply_patch(out_klippy, pf, strip=1)

    if k2_extras_dir and k2_extras_dir.is_dir():
        overlay_tree(k2_extras_dir, out_klippy / "extras")

    (out_klippy / ".version").write_text(f"{klipper_version}\n", encoding="utf-8")

    if c_helper is not None:
        install_c_helper(c_helper, out_klippy)


def assemble_timelapse(src_root: Path, out_dir: Path) -> None:
    upstream_tl = src_root / "upstream" / "moonraker-timelapse" / "component" / "timelapse.py"
    if not upstream_tl.is_file():
        raise RuntimeError(
            f"Missing upstream moonraker-timelapse submodule at {upstream_tl}. "
            "Run: git submodule update --init --recursive"
        )
    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        comp = tmp_path / "component"
        comp.mkdir(parents=True, exist_ok=True)
        shutil.copy2(upstream_tl, comp / "timelapse.py")
        make_writable(comp)
        patch_dir = src_root / "patches" / "moonraker-timelapse"
        if patch_dir.is_dir():
            for pf in sorted(patch_dir.glob("*.patch")):
                apply_patch(tmp_path, pf, strip=1)
        dst = out_dir / "system" / "moonraker-compat" / "timelapse.py"
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(comp / "timelapse.py", dst)
        dst.chmod(0o644)


def assemble_system(src_root: Path, out_dir: Path, mainsail_dir: Path | None) -> None:
    src_system = src_root / "system"
    dst_system = out_dir / "system"

    def ignore_system(directory, entries):
        ignored = list(ignore_junk(directory, entries))
        if Path(directory).resolve() == src_system.resolve():
            for special in ("mainsail", "mainsail-meta"):
                if special in entries:
                    ignored.append(special)
        return ignored

    copy_tree_clean(src_system, dst_system, ignore=ignore_system)
    assemble_timelapse(src_root, out_dir)

    dst_mainsail = dst_system / "mainsail"
    if mainsail_dir is not None:
        copy_tree_clean(mainsail_dir, dst_mainsail)
    elif (src_system / "mainsail").is_dir():
        copy_tree_clean(src_system / "mainsail", dst_mainsail)

    meta_dir = src_system / "mainsail-meta"
    if dst_mainsail.is_dir() and meta_dir.is_dir():
        for name in (".version", "release_info.json"):
            sp = meta_dir / name
            dp = dst_mainsail / name
            if sp.is_file() and not dp.exists():
                shutil.copy2(sp, dp)
                dp.chmod(0o644)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, help="Output directory for assembled bundle")
    ap.add_argument(
        "--source-root",
        default=str(Path(__file__).resolve().parents[1]),
        help="Repository root directory",
    )
    ap.add_argument(
        "--k2-extras",
        default=None,
        help="Override path to k2-extras directory (default: <source-root>/k2-extras)",
    )
    ap.add_argument(
        "--c-helper",
        default=None,
        help="Prebuilt ARMv7 c_helper.so to install into klippy/chelper/",
    )
    ap.add_argument(
        "--mainsail",
        default=None,
        help="Prebuilt Mainsail dist/ directory to install into system/mainsail/",
    )
    ap.add_argument(
        "--klipper-version",
        default=None,
        help="Override klippy/.version string (default: detected from submodule/manifest)",
    )
    ap.add_argument(
        "--no-tests",
        action="store_true",
        help="Exclude tests/ directory from assembled output",
    )
    ap.add_argument(
        "--skip-k2plus-regen",
        action="store_true",
        help="Do not rerun tools/k2plus/make_k2plus_cfg.py in the output tree",
    )
    args = ap.parse_args()

    src_root = Path(args.source_root).resolve()
    out_dir = Path(args.out).resolve()
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    # Copy top-level scripts & files
    for fname in ROOT_FILES:
        sp = src_root / fname
        if sp.is_file():
            dp = out_dir / fname
            shutil.copy2(sp, dp)
            dp.chmod(dp.stat().st_mode | stat.S_IWUSR | stat.S_IRUSR)

    # Copy top-level directories
    dirs_to_copy = list(ROOT_DIRS)
    if not args.no_tests:
        dirs_to_copy.append("tests")
    for dname in dirs_to_copy:
        sp = src_root / dname
        if sp.is_dir():
            copy_tree_clean(sp, out_dir / dname)

    # Assemble system/ (including patched timelapse.py + Mainsail)
    mainsail_path = Path(args.mainsail).resolve() if args.mainsail else None
    assemble_system(src_root, out_dir, mainsail_path)

    # Assemble klippy/ (upstream + patches + k2-extras + c_helper.so)
    k2_extras = Path(args.k2_extras).resolve() if args.k2_extras else (src_root / "k2-extras")
    c_helper = Path(args.c_helper).resolve() if args.c_helper else None
    klipper_ver = args.klipper_version or detect_klipper_version(src_root)
    assemble_klippy(src_root, out_dir, k2_extras, c_helper, klipper_ver)

    # Regenerate K2 Plus config in assembled tree so it is guaranteed in sync
    if not args.skip_k2plus_regen:
        k2plus_gen = out_dir / "tools" / "k2plus" / "make_k2plus_cfg.py"
        if k2plus_gen.is_file():
            subprocess.run([sys.executable, str(k2plus_gen)], check=True)

    # Ensure executable bits on top-level/system scripts
    for rel in (
        "install.sh",
        "uninstall.sh",
        "switch-to-mainline.sh",
        "switch-to-stock.sh",
        "creality-update.sh",
        "system/moonraker-mainline.init",
        "system/timelapse-ffmpeg.sh",
        "system/storage-links.sh",
        "system/harden-open.sh",
        "system/wifi-open.init",
        "system/tune-open.init",
        "harkscreen/start.sh",
        "harkcam/start.sh",
    ):
        p = out_dir / rel
        if p.is_file():
            p.chmod(0o755)

    print(f"Assembled K2-OpenKlipper ({klipper_ver}) into {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
