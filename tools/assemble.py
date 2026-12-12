#!/usr/bin/env python3
"""Assemble the K2-OpenKlipper runtime application tree (/opt/k2-openklipper).

Combines Hark Mainsail, Klipper configs, the 8 static ARMv7 Rust applets
dispatched through k2bin (k2busd, k2cam, k2gcode, k2init, k2klippy, k2pa,
k2raker, k2vision), and — unless --no-python-klippy is passed — upstream
Klipper + patches/klipper + k2-extras + c_helper.so + CFFI shared libraries
(libk2fast.so, libk2prtouch.so) for host Python parity tests. Works both
locally and inside a read-only Nix sandbox.
"""

import argparse
import os
import re
import shutil
import stat
import subprocess
import sys
from pathlib import Path

ROOT_FILES = (
    "VERSION",
    "K2-BUILD-MANIFEST",
    "COPYING",
)

NATIVE_BINS = (
    "k2busd",
    "k2cam",
    "k2gcode",
    "k2host",
    "k2init",
    "k2klippy",
    "k2pa",
    "k2raker",
    "k2vision",
)
NATIVE_LIBS = (
    ("k2fast", "libk2fast.so"),
    ("k2prtouch", "libk2prtouch.so"),
)


def make_writable(path: Path) -> None:
    """Ensure copied files/dirs from read-only Nix store paths are writable."""
    for dirpath, _dirnames, filenames in os.walk(path):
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


def install_c_helper(
    c_helper_path: Path, klippy_dir: Path, keep_c_sources: bool = False
) -> None:
    chelper = klippy_dir / "chelper"
    dst = chelper / "c_helper.so"
    shutil.copy2(c_helper_path, dst)
    dst.chmod(0o755)
    if not keep_c_sources:
        for p in list(chelper.iterdir()):
            if p.name.endswith((".c", ".h")):
                p.unlink()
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
    keep_chelper_c_sources: bool = False,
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
        install_c_helper(c_helper, out_klippy, keep_c_sources=keep_chelper_c_sources)


def install_binary(bin_path: Path | None, dst: Path) -> None:
    if bin_path is None:
        return
    if not bin_path.is_file():
        raise RuntimeError(f"Prebuilt binary not found: {bin_path}")
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists() or dst.is_symlink():
        dst.unlink()
    shutil.copy2(bin_path, dst)
    dst.chmod(0o755)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, help="Output directory for assembled runtime tree")
    ap.add_argument(
        "--source-root",
        default=str(Path(__file__).resolve().parents[1]),
        help="Repository root directory",
    )
    ap.add_argument("--k2-extras", default=None, help="Override path to k2-extras directory")
    ap.add_argument("--c-helper", default=None, help="Prebuilt ARMv7 c_helper.so")
    ap.add_argument(
        "--bins-dir",
        default=None,
        help="Directory containing prebuilt binaries (k2busd, k2cam, k2gcode, k2pa, k2raker, k2vision)",
    )
    ap.add_argument(
        "--libs-dir",
        default=None,
        help="Directory containing prebuilt CFFI shared libraries (libk2fast.so, libk2prtouch.so)",
    )
    for bname in NATIVE_BINS:
        ap.add_argument(f"--{bname}", default=None, help=f"Prebuilt {bname} binary")
    for ldir, lname in NATIVE_LIBS:
        ap.add_argument(f"--{ldir}-lib", default=None, help=f"Prebuilt {lname} shared library")
    ap.add_argument("--mainsail", default=None, help="Prebuilt Mainsail dist/ directory")
    ap.add_argument("--klipper-version", default=None, help="Override klippy/.version string")
    ap.add_argument(
        "--skip-k2plus-regen",
        action="store_true",
        help="Do not rerun tools/k2plus/make_k2plus_cfg.py on output config/",
    )
    ap.add_argument(
        "--keep-chelper-c-sources",
        action="store_true",
        help="Retain chelper/*.c and *.h alongside prebuilt c_helper.so (for C-vs-Rust parity tests)",
    )
    ap.add_argument(
        "--no-python-klippy",
        action="store_true",
        help="Omit Python klippy/ and CFFI shared libraries (pure-Rust k2klippy runtime bundle)",
    )
    args = ap.parse_args()

    src_root = Path(args.source_root).resolve()
    out_dir = Path(args.out).resolve()
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    for fname in ROOT_FILES:
        sp = src_root / fname
        if sp.is_file():
            dp = out_dir / fname
            shutil.copy2(sp, dp)
            dp.chmod(dp.stat().st_mode | stat.S_IWUSR | stat.S_IRUSR)

    if (src_root / "config").is_dir():
        copy_tree_clean(src_root / "config", out_dir / "config")

    if args.mainsail:
        copy_tree_clean(Path(args.mainsail).resolve(), out_dir / "mainsail")

    cfg_ex = src_root / "k2cam" / "k2cam.cfg.example"
    if cfg_ex.is_file():
        (out_dir / "k2cam").mkdir(parents=True, exist_ok=True)
        shutil.copy2(cfg_ex, out_dir / "k2cam" / "k2cam.cfg.example")
        (out_dir / "k2cam" / "k2cam.cfg.example").chmod(0o644)

    bins_dir = Path(args.bins_dir).resolve() if args.bins_dir else None
    k2bin_src = (
        (bins_dir / "k2bin").resolve()
        if bins_dir and (bins_dir / "k2bin").is_file()
        else None
    )
    use_k2bin = k2bin_src is not None and any(
        not getattr(args, bname) for bname in NATIVE_BINS
    )
    if use_k2bin:
        install_binary(k2bin_src, out_dir / "k2bin" / "k2bin")

    for bname in NATIVE_BINS:
        explicit = getattr(args, bname)
        dst = out_dir / bname / bname
        if explicit:
            install_binary(Path(explicit).resolve(), dst)
        elif use_k2bin:
            dst.parent.mkdir(parents=True, exist_ok=True)
            if dst.exists() or dst.is_symlink():
                dst.unlink()
            os.symlink("../k2bin/k2bin", dst)
        elif bins_dir and (bins_dir / bname).is_file():
            install_binary((bins_dir / bname).resolve(), dst)

    klipper_ver = args.klipper_version or detect_klipper_version(src_root)
    if not args.no_python_klippy:
        libs_dir = Path(args.libs_dir).resolve() if args.libs_dir else None
        for ldir, lname in NATIVE_LIBS:
            explicit = getattr(args, f"{ldir}_lib")
            resolved = (
                Path(explicit).resolve()
                if explicit
                else ((libs_dir / lname).resolve() if libs_dir and (libs_dir / lname).is_file() else None)
            )
            install_binary(resolved, out_dir / ldir / lname)

        k2_extras = Path(args.k2_extras).resolve() if args.k2_extras else (src_root / "k2-extras")
        c_helper = Path(args.c_helper).resolve() if args.c_helper else None
        assemble_klippy(
            src_root,
            out_dir,
            k2_extras,
            c_helper,
            klipper_ver,
            keep_chelper_c_sources=args.keep_chelper_c_sources,
        )

    if not args.skip_k2plus_regen:
        k2plus_gen = src_root / "tools" / "k2plus" / "make_k2plus_cfg.py"
        if k2plus_gen.is_file():
            subprocess.run([sys.executable, str(k2plus_gen), str(out_dir)], check=True)

    print(f"Assembled K2-OpenKlipper ({klipper_ver}) into {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
