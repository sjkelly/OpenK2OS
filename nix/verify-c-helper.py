#!/usr/bin/env python3
"""Verify ARMv7 hard-float + glibc <= 2.29 ABI compatibility of Klipper c_helper.so."""

import re
import subprocess
import sys
from pathlib import Path

ALLOWED_NEEDED = {
    "libpthread.so.0",
    "libm.so.6",
    "libc.so.6",
    "ld-linux-armhf.so.3",
}

REQUIRED_SYMBOLS = (
    "stepcompress_fill",
    "stepcompress_extract_old",
    "steppersyncmgr_alloc",
    "itersolve_set_position",
    "trapq_alloc",
    "trapq_append_segs",
    "trapq_extract_old",
    "serialqueue_alloc",
    "trdispatch_alloc",
    "extruder_stepper_alloc",
    "input_shaper_alloc",
    "corexy_stepper_alloc",
    "pollreactor_alloc",
    "msgblock_check",
)

MAX_GLIBC = (2, 29)


def run(cmd):
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"ERROR: {' '.join(cmd)} failed:\n{res.stderr}")
    return res.stdout


def main() -> int:
    if len(sys.argv) != 2:
        sys.exit("usage: verify-c-helper.py <path/to/c_helper.so>")
    so = Path(sys.argv[1]).resolve()
    if not so.is_file():
        sys.exit(f"ERROR: file not found: {so}")

    hdr = run(["readelf", "-h", str(so)])
    for label, pattern in (
        ("ELF32", r"Class:\s+ELF32"),
        ("little-endian", r"Data:\s+2's complement, little endian"),
        ("DYN shared object", r"Type:\s+DYN"),
        ("ARM machine", r"Machine:\s+ARM"),
        ("Version5 EABI", r"Version5 EABI"),
        ("hard-float ABI", r"hard-float ABI"),
    ):
        if not re.search(pattern, hdr):
            sys.exit(f"ABI CHECK FAILED ({label}):\n{hdr}")

    dyn = run(["readelf", "-d", str(so)])
    needed = re.findall(r"\(NEEDED\)\s+Shared library:\s+\[([^\]]+)\]", dyn)
    bad_needed = [lib for lib in needed if lib not in ALLOWED_NEEDED]
    if bad_needed:
        sys.exit(f"ABI CHECK FAILED: disallowed NEEDED libraries: {bad_needed} (allowed: {sorted(ALLOWED_NEEDED)})")

    ver = run(["readelf", "--version-info", str(so)])
    glibc_vers = sorted(set(re.findall(r"GLIBC_(\d+)\.(\d+)(?:\.(\d+))?", ver)))
    parsed = []
    too_new = []
    for maj, min_, patch in glibc_vers:
        tup = (int(maj), int(min_))
        ver_str = f"GLIBC_{maj}.{min_}" + (f".{patch}" if patch else "")
        parsed.append(ver_str)
        if tup > MAX_GLIBC:
            too_new.append(ver_str)
    if too_new:
        sys.exit(
            f"ABI CHECK FAILED: c_helper.so requires glibc > {MAX_GLIBC[0]}.{MAX_GLIBC[1]}: {too_new}\n"
            f"Target K2 Plus ships glibc 2.29."
        )

    syms = run(["readelf", "-Ws", "--dyn-syms", str(so)])
    exported = set()
    for line in syms.splitlines():
        parts = line.split()
        if len(parts) >= 8 and parts[4] == "GLOBAL" and parts[6] != "UND":
            exported.add(parts[7].split("@")[0])
    missing = [s for s in REQUIRED_SYMBOLS if s not in exported]
    if missing:
        sys.exit(f"ABI CHECK FAILED: missing required Klipper CFFI symbols: {missing}")

    print(f"ABI CHECK PASS: {so.name}")
    print(f"  ELF32 ARM Version5 EABI hard-float")
    print(f"  NEEDED:     {', '.join(needed)}")
    print(f"  GLIBC refs: {', '.join(parsed) or 'none'} (max allowed: GLIBC_{MAX_GLIBC[0]}.{MAX_GLIBC[1]})")
    print(f"  Verified {len(REQUIRED_SYMBOLS)} Klipper CFFI symbols")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
