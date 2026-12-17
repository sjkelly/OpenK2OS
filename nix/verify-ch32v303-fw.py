#!/usr/bin/env python3
"""Verify cross-compiled QingKe V4F (WCH CH32V303CBT6) ELF + stamped C30 .bin invariants."""

from __future__ import annotations

import re
import struct
import subprocess
import sys
from pathlib import Path

APP_ICODE_BASE = 0x0000_3000
APP_FLASH_BASE = 0x0800_3000
MAX_APP_BYTES = 120 * 1024  # 0x0001_E000 -> ends <= 0x0802_1000 (< 0x0802_2B00 / 0x0802_2C00)
MIN_RAM_ADDR = 0x2000_2000  # Keeps 0x2000_1EC0 bootloader SRAM boot_key isolated
MAX_RAM_END = 0x2000_5000  # Matches stock mot0_023/mot0_022 20 KiB SRAM ceiling (sp = 0x2000_5000)
MAX_STATIC_RAM_BYTES = 8 * 1024  # Leaves >= 4 KiB stack headroom below 0x2000_5000


def run(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"FAIL: command {' '.join(cmd)} exited {res.returncode}:\n{res.stderr}")
    return res.stdout


def crc16_buypass(data: bytes) -> int:
    """MSB-first CRC-16/BUYPASS (`poly=0x8005`, `init=0x0000`, non-reflected, `xorout=0x0000`)."""
    crc = 0x0000
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x8005) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def parse_sections(sec_text: str) -> dict[str, tuple[int, int]]:
    out: dict[str, tuple[int, int]] = {}
    for line in sec_text.splitlines():
        m = re.match(
            r"^\s*\[\s*\d+\]\s+(\.\S+)\s+\S+\s+([0-9a-fA-F]+)\s+[0-9a-fA-F]+\s+([0-9a-fA-F]+)",
            line,
        )
        if m:
            out[m.group(1)] = (int(m.group(2), 16), int(m.group(3), 16))
    return out


def verify_pair(elf_path: Path, bin_path: Path, expected_tag: str) -> int:
    errors: list[str] = []
    if not elf_path.is_file():
        print(f"FAIL: missing ELF {elf_path}", file=sys.stderr)
        return 1
    if not bin_path.is_file():
        print(f"FAIL: missing BIN {bin_path}", file=sys.stderr)
        return 1

    hdr = run(["readelf", "-h", str(elf_path)])
    secs_raw = run(["readelf", "-SW", str(elf_path)])

    if not re.search(r"Class:\s+ELF32\b", hdr):
        errors.append("Expected ELF32 binary")
    if not re.search(r"Data:\s+2's complement, little endian", hdr):
        errors.append("Expected little-endian RISC-V binary")
    if not re.search(r"Type:\s+EXEC\b", hdr):
        errors.append("Expected static ET_EXEC firmware ELF")
    if not re.search(r"Machine:\s+RISC-V\b", hdr):
        errors.append("Expected Machine: RISC-V")
    if "RVC" not in hdr or "single-float ABI" not in hdr:
        errors.append("Expected RV32IMAFC flags (RVC, single-float ABI / ilp32f)")
    if not re.search(r"Entry point address:\s+0x3000\b", hdr):
        errors.append("Expected Entry point address: 0x3000 (QingKe V4F I-Code app base)")

    secs = parse_sections(secs_raw)
    if secs.get(".init") != (APP_ICODE_BASE, 0x220):
        errors.append(
            f"Expected .init at (0x{APP_ICODE_BASE:08x}, 0x220), got {secs.get('.init')}"
        )

    static_ram = 0
    for rsec in (".data", ".bss"):
        if rsec in secs:
            addr, size = secs[rsec]
            if size > 0 and not (MIN_RAM_ADDR <= addr and addr + size <= MAX_RAM_END):
                errors.append(
                    f"{rsec} [0x{addr:08x}..0x{addr + size:08x}) violates isolated SRAM window "
                    f"[0x{MIN_RAM_ADDR:08x}..0x{MAX_RAM_END:08x})"
                )
            static_ram += size
    if static_ram > MAX_STATIC_RAM_BYTES:
        errors.append(
            f"Static SRAM (.data + .bss = {static_ram} B) exceeds {MAX_STATIC_RAM_BYTES} B budget"
        )

    img = bin_path.read_bytes()
    if not (0x220 <= len(img) <= MAX_APP_BYTES):
        errors.append(f"Binary size {len(img)} B outside [0x220, {MAX_APP_BYTES}]")
    else:
        w0 = struct.unpack_from("<I", img, 0x000)[0]
        nops = struct.unpack_from("<12I", img, 0x004)
        ebrk = struct.unpack_from("<I", img, 0x034)[0]
        if (w0 & 0x7F) != 0x6F:
            errors.append(f"+0x000 is not RISC-V JAL (got 0x{w0:08x})")
        if not all(w == 0x0000_0013 for w in nops):
            errors.append("+0x004..+0x034 does not contain 12 canonical RISC-V NOPs (0x00000013)")
        if ebrk != 0x0010_0073:
            errors.append(f"+0x034 is not canonical EBREAK (0x00100073), got 0x{ebrk:08x}")

        vectors = struct.unpack_from("<114I", img, 0x038)
        for idx, name in (
            (3, "HardFault"),
            (14, "SW_IRQ"),
            (39, "EXTI9_5"),
            (41, "TIM1_UP"),
            (45, "TIM3"),
        ):
            v = vectors[idx]
            if not (APP_ICODE_BASE < v < APP_ICODE_BASE + len(img)):
                errors.append(f"Vector {idx} ({name}) = 0x{v:08x} outside app code range")

        raw_tag = img[0x200:0x20C].rstrip(b"\x00").decode("ascii", errors="replace")
        stored_crc16, embedded_len = struct.unpack_from("<HI", img, 0x20C)
        expected_crc16 = crc16_buypass(img[:0x20C] + (b"\x00" * 6) + img[0x212:])
        if raw_tag != expected_tag:
            errors.append(f"+0x200 version_tag {raw_tag!r} != expected {expected_tag!r}")
        if embedded_len != len(img):
            errors.append(f"+0x20E embedded length {embedded_len} != actual {len(img)}")
        if stored_crc16 != expected_crc16:
            errors.append(
                f"+0x20C CRC-16/BUYPASS 0x{stored_crc16:04x} != computed 0x{expected_crc16:04x}"
            )
        if img[0x212:0x220] != (b"\x00" * 14):
            errors.append("+0x212..+0x220 reserved header tail is non-zero")

    if errors:
        print(f"CH32V303 FW CHECK FAIL: {bin_path}", file=sys.stderr)
        for err in errors:
            print(f"  FAIL: {err}", file=sys.stderr)
        return 1

    flash_end = APP_FLASH_BASE + len(img)
    guard_cal = 0x0802_2C00 - flash_end
    print(
        f"CH32V303 FW CHECK PASS: {bin_path.name} "
        f"(tag={expected_tag}, flash={len(img) / 1024.0:.2f} KiB, "
        f"sram={static_ram / 1024.0:.2f} KiB, guard_to_0x08022c00={guard_cal / 1024.0:.2f} KiB)"
    )
    return 0


def main() -> int:
    if len(sys.argv) != 4 or (len(sys.argv) - 1) % 3 != 0:
        if len(sys.argv) < 4 or (len(sys.argv) - 1) % 3 != 0:
            sys.exit(
                "usage: verify-ch32v303-fw.py <elf> <stamped.bin> <expected_tag> [<elf2> <bin2> <tag2> ...]"
            )
    rc = 0
    args = sys.argv[1:]
    for i in range(0, len(args), 3):
        if verify_pair(Path(args[i]), Path(args[i + 1]), args[i + 2]) != 0:
            rc = 1
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
