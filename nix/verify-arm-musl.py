#!/usr/bin/env python3
"""Verify cross-compiled static ARMv7 hard-float musl binary ABI compatibility for Creality K2."""

import os
import re
import subprocess
import sys
from pathlib import Path


def run(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"FAIL: command {' '.join(cmd)} exited {res.returncode}:\n{res.stderr}")
    return res.stdout


def verify_binary(binary: str) -> int:
    path = Path(binary)
    if not path.is_file():
        print(f"FAIL: binary not found: {binary}", file=sys.stderr)
        return 1

    hdr = run(["readelf", "-h", binary])
    dyn = run(["readelf", "-d", binary])
    arm_attrs = run(["readelf", "-A", binary])
    phdrs = run(["readelf", "-l", binary])

    errors: list[str] = []
    if not re.search(r"Class:\s+ELF32\b", hdr):
        errors.append("Expected ELF32 binary")
    if not re.search(r"Data:\s+2's complement, little endian", hdr):
        errors.append("Expected little-endian binary")
    if not re.search(r"Machine:\s+ARM\b", hdr):
        errors.append("Expected ARM machine architecture")
    if "Version5 EABI" not in hdr:
        errors.append("Expected ARM EABI5")
    if "hard-float ABI" not in hdr:
        errors.append("Expected hard-float ABI (EF_ARM_ABI_FLOAT_HARD)")
    if "Tag_ABI_VFP_args: VFP registers" not in arm_attrs:
        errors.append("Missing ARM hard-float VFP calling convention attribute")
    if re.search(r"^\s+INTERP\s+", phdrs, re.M):
        errors.append("Expected fully static binary (found PT_INTERP dynamic linker segment)")

    needed = re.findall(r"\(NEEDED\)\s+Shared library:\s+\[([^\]]+)\]", dyn)
    if needed:
        errors.append(f"Expected fully static binary (zero NEEDED libs), got: {needed}")

    if errors:
        print(f"ABI CHECK FAIL: {binary}", file=sys.stderr)
        for e in errors:
            print(f"  FAIL: {e}", file=sys.stderr)
        return 1

    size_kb = os.path.getsize(binary) / 1024.0
    print(f"ABI CHECK PASS: {binary}")
    print("  ELF32 ARM Version5 EABI hard-float (static musl, 0 NEEDED libs)")
    print(f"  Size: {size_kb:.1f} KiB")
    return 0


def main() -> int:
    if len(sys.argv) < 2:
        sys.exit("usage: verify-arm-musl.py <path/to/binary> [more binaries...]")
    rc = 0
    for binary in sys.argv[1:]:
        if verify_binary(binary) != 0:
            rc = 1
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
