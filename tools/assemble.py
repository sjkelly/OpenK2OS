#!/usr/bin/env python3
"""Assemble the K2-OpenKlipper runtime application tree (/opt/k2-openklipper).

Combines Hark Mainsail, Klipper configs, k2cam config template, and the static
ARMv7 Rust applets dispatched through k2bin (k2busd, k2cam, k2gcode, k2host,
k2init, k2klippy, k2pa, k2raker, k2vision). Works both locally and inside a
read-only Nix sandbox.
"""

import argparse
import json
import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path

ROOT_FILES = (
    "VERSION",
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
    "k2screen",
    "k2vision",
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
    ap.add_argument(
        "--bins-dir",
        default=None,
        help="Directory containing prebuilt binaries (k2bin and/or individual applets)",
    )
    for bname in NATIVE_BINS:
        ap.add_argument(f"--{bname}", default=None, help=f"Prebuilt {bname} binary")
    ap.add_argument("--mainsail", default=None, help="Prebuilt Mainsail dist/ directory")
    ap.add_argument(
        "--k2mcu-fw",
        default=None,
        help="Directory containing stamped k2mcu-fw .bin and .manifest.json assets",
    )
    ap.add_argument(
        "--k2foc-fw",
        default=None,
        help="Directory containing stamped k2foc-fw .bin and .manifest.json assets",
    )
    ap.add_argument(
        "--k2belt-fw",
        default=None,
        help="Directory containing stamped k2belt-fw .bin and .manifest.json assets",
    )
    ap.add_argument(
        "--k2rfid-fw",
        default=None,
        help="Directory containing stamped k2rfid-fw .bin and .manifest.json assets",
    )
    ap.add_argument(
        "--git-rev",
        default="unknown",
        help="Git revision recorded in the generated K2-BUILD-MANIFEST",
    )
    ap.add_argument(
        "--kernel-version",
        default="6.18.64-k2plus",
        help="Target kernel version recorded in K2-BUILD-MANIFEST",
    )
    ap.add_argument(
        "--skip-k2plus-regen",
        action="store_true",
        help="Do not rerun tools/k2plus/make_k2plus_cfg.py on output config/",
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

    for fw_arg, fw_subdir in (
        (args.k2mcu_fw, "k2mcu"),
        (args.k2foc_fw, "k2foc"),
        (args.k2belt_fw, "k2belt"),
        (args.k2rfid_fw, "k2rfid"),
    ):
        if fw_arg:
            fw_src = Path(fw_arg).resolve()
            if not fw_src.is_dir():
                raise RuntimeError(f"Firmware directory not found: {fw_src}")
            fw_dst = out_dir / "firmware" / fw_subdir
            fw_dst.mkdir(parents=True, exist_ok=True)
            copied = 0
            for item in sorted(fw_src.iterdir()):
                if item.is_file() and (
                    item.name.endswith(".bin") or item.name.endswith(".manifest.json")
                ):
                    dst_item = fw_dst / item.name
                    shutil.copy2(item, dst_item)
                    dst_item.chmod(0o644)
                    copied += 1
            if copied == 0:
                raise RuntimeError(f"No .bin/.manifest.json firmware assets found in {fw_src}")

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

    if not args.skip_k2plus_regen:
        k2plus_gen = src_root / "tools" / "k2plus" / "make_k2plus_cfg.py"
        if k2plus_gen.is_file():
            subprocess.run([sys.executable, str(k2plus_gen), str(out_dir)], check=True)

    ver_file = src_root / "VERSION"
    ver = ver_file.read_text(encoding="utf-8").strip() if ver_file.is_file() else "unknown"

    manifest_lines = [
        f"version={ver}",
        "os_type=k2os-zero-python-rust",
        f"kernel_version={args.kernel_version}",
        f"git_rev={args.git_rev}",
    ]
    fw_root = out_dir / "firmware"
    if fw_root.is_dir():
        for mf in sorted(fw_root.rglob("*.manifest.json")):
            try:
                data = json.loads(mf.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            key = mf.name.removesuffix(".manifest.json").replace("-", "_")
            hdr = data.get("header") if isinstance(data.get("header"), dict) else {}
            tag = (
                hdr.get("version_tag_ascii")
                or data.get("tag")
                or data.get("app_tag")
                or "unknown"
            )
            crc = (
                hdr.get("stored_crc16")
                or data.get("crc16_hex")
                or (
                    f"0x{data['crc16']:04x}"
                    if isinstance(data.get("crc16"), int)
                    else "unknown"
                )
            )
            size = (
                data.get("size_bytes")
                or hdr.get("embedded_len_bytes")
                or data.get("app_len")
                or data.get("file_size")
                or 0
            )
            manifest_lines.append(f"fw_{key}={tag} crc16={crc} size={size}")
    (out_dir / "K2-BUILD-MANIFEST").write_text("\n".join(manifest_lines) + "\n", encoding="utf-8")

    print(f"Assembled K2-OpenKlipper ({ver}) into {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
