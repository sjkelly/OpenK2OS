#!/usr/bin/env python3
"""Verify cross-compiled k2cam ARMv7 binary ABI compatibility for Creality K2."""

import re
import subprocess
import sys


def run(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"FAIL: command {' '.join(cmd)} exited {res.returncode}:\n{res.stderr}")
    return res.stdout


def main() -> int:
    if len(sys.argv) != 2:
        sys.exit("usage: verify-k2cam.py <path/to/k2cam>")
    binary = sys.argv[1]

    hdr = run(["readelf", "-h", binary])
    dyn = run(["readelf", "-d", binary])
    arm_attrs = run(["readelf", "-A", binary])

    errors: list[str] = []
    if "ELF32" not in hdr:
        errors.append("Expected ELF32 binary")
    if "Machine:                           ARM" not in hdr:
        errors.append("Expected ARM machine architecture")
    if "Version5 EABI" not in hdr:
        errors.append("Expected ARM EABI5")
    if "hard-float ABI" not in hdr:
        errors.append("Expected hard-float ABI (EF_ARM_ABI_FLOAT_HARD)")
    if "Tag_ABI_VFP_args: VFP registers" not in arm_attrs:
        errors.append("Missing ARM hard-float VFP calling convention attribute")

    needed = re.findall(r"\(NEEDED\)\s+Shared library:\s+\[([^\]]+)\]", dyn)
    if needed:
        errors.append(f"Expected fully static binary (zero NEEDED libs), got: {needed}")

    if errors:
        for e in errors:
            print(f"FAIL: {e}", file=sys.stderr)
        return 1

    import os
    size_kb = os.path.getsize(binary) / 1024.0
    print(f"ABI CHECK PASS: {binary}")
    print("  ELF32 ARM Version5 EABI hard-float (static musl, 0 NEEDED libs)")
    print(f"  Size: {size_kb:.1f} KiB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
