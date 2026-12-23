#!/usr/bin/env python3
"""Verify cross-compiled ARM Cortex-M23 (GigaDevice GD32E230) ELF + stamped .bin invariants."""

from __future__ import annotations

import re
import struct
import subprocess
import sys
from pathlib import Path

APP_FLASH_BASE = 0x0800_3000
MAX_APP_BYTES = 48 * 1024
SRAM_BASE = 0x2000_0000
EXPECTED_MSP = 0x2000_2000
MAX_RAM_END = 0x2000_1400  # >= 3 KiB stack headroom below 0x2000_2000
MAX_DATA_BYTES = 256

_FPU_INSN_RE = re.compile(
    r"^\s*[0-9a-fA-F]+:\s*(?:vldr|vstr|vadd|vsub|vmul|vdiv|vsqrt|vcvt|vmov|vpush|vpop|vmrs|vmsr|vcmp)\b",
    re.IGNORECASE,
)


def run(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"FAIL: command {' '.join(cmd)} exited {res.returncode}:\n{res.stderr}")
    return res.stdout


def crc16_buypass(data: bytes) -> int:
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


def verify_one(elf_path: Path, bin_path: Path, expected_tag: str) -> int:
    errors: list[str] = []
    if not elf_path.is_file():
        print(f"FAIL: missing ELF {elf_path}", file=sys.stderr)
        return 1
    if not bin_path.is_file():
        print(f"FAIL: missing BIN {bin_path}", file=sys.stderr)
        return 1

    hdr = run(["readelf", "-h", str(elf_path)])
    secs_raw = run(["readelf", "-SW", str(elf_path)])
    disasm_raw = run(
        [
            "llvm-objdump",
            "-d",
            "--no-show-raw-insn",
            "--triple=thumbv8m.base-none-eabi",
            "--mcpu=cortex-m23",
            str(elf_path),
        ]
    )

    if not re.search(r"Class:\s+ELF32\b", hdr):
        errors.append("Expected ELF32 binary")
    if not re.search(r"Machine:\s+ARM\b", hdr):
        errors.append("Expected Machine: ARM")

    secs = parse_sections(secs_raw)
    if secs.get(".init") != (APP_FLASH_BASE, 0x220):
        errors.append(f"Expected .init at (0x08003000, 0x220), got {secs.get('.init')}")

    data_size = secs.get(".data", (0, 0))[1]
    if data_size > MAX_DATA_BYTES:
        errors.append(f".data section {data_size} B > {MAX_DATA_BYTES} B cap")

    static_ram = 0
    ram_high = SRAM_BASE
    for rsec in (".data", ".bss"):
        if rsec in secs:
            addr, size = secs[rsec]
            if size > 0:
                if addr < SRAM_BASE or addr + size > MAX_RAM_END:
                    errors.append(
                        f"{rsec} [0x{addr:08x}..0x{addr + size:08x}) exceeds 0x{MAX_RAM_END:08x}"
                    )
                ram_high = max(ram_high, addr + size)
            static_ram += size

    for line in disasm_raw.splitlines():
        if _FPU_INSN_RE.search(line):
            errors.append(f"Forbidden FPU instruction on Cortex-M23: {line.strip()}")

    img = bin_path.read_bytes()
    if not (0x220 <= len(img) <= MAX_APP_BYTES):
        errors.append(f"Binary size {len(img)} B outside [0x220, {MAX_APP_BYTES}]")
    else:
        vecs = struct.unpack_from("<48I", img, 0x000)
        if vecs[0] != EXPECTED_MSP:
            errors.append(f"Initial MSP 0x{vecs[0]:08x} != 0x{EXPECTED_MSP:08x}")
        flash_end = APP_FLASH_BASE + len(img)
        for idx, vec in enumerate(vecs[1:], start=1):
            if (vec & 1) != 1 or not (APP_FLASH_BASE + 0x220 <= (vec & ~1) < flash_end):
                errors.append(f"Vector[{idx}] = 0x{vec:08x} invalid Thumb target")
        fault_vec = vecs[3]
        active = {1: "Reset", 15: "SysTick", 33: "TIMER5", 43: "USART0"}
        for idx in range(1, 48):
            if idx in active:
                if vecs[idx] == fault_vec:
                    errors.append(f"Vector[{idx}] ({active[idx]}) points to HardFault")
            elif vecs[idx] != fault_vec:
                errors.append(f"Vector[{idx}] = 0x{vecs[idx]:08x} != HardFault 0x{fault_vec:08x}")

        # Scan 4-byte literals after +0x220: allow ONLY FMC_WS (0x4002_2000), forbid 0x4002_2004..0x4002_2FFF!
        saw_aircr = False
        for off in range(0x220, len(img) - 3, 4):
            word = struct.unpack_from("<I", img, off)[0]
            if 0x4002_2004 <= word <= 0x4002_2FFF:
                errors.append(
                    f"Forbidden FMC erase/program literal 0x{word:08x} at +0x{off:x}"
                )
            if word in (0xE000_ED0C, 0x05FA_0004):
                saw_aircr = True
        if not saw_aircr:
            errors.append("Missing SCB->AIRCR / SYSRESETREQ literal for safe reset")

        raw_tag = img[0x200:0x20C].rstrip(b"\x00").decode("ascii", errors="replace")
        stored_crc16, embedded_len = struct.unpack_from("<HI", img, 0x20C)
        expected_crc16 = crc16_buypass(img[:0x20C] + (b"\x00" * 6) + img[0x212:])
        if raw_tag != expected_tag:
            errors.append(f"+0x200 tag {raw_tag!r} != {expected_tag!r}")
        if embedded_len != len(img):
            errors.append(f"+0x20E len {embedded_len} != {len(img)}")
        if stored_crc16 != expected_crc16:
            errors.append(f"+0x20C CRC16 0x{stored_crc16:04x} != 0x{expected_crc16:04x}")
        if img[0x212:0x220] != (b"\x00" * 14):
            errors.append("+0x212..+0x220 reserved tail non-zero")

    if errors:
        print(f"GD32E230 FW CHECK FAIL: {bin_path}", file=sys.stderr)
        for e in errors[:25]:
            print(f"  FAIL: {e}", file=sys.stderr)
        return 1

    headroom = EXPECTED_MSP - ram_high
    print(
        f"GD32E230 FW CHECK PASS: {bin_path.name} "
        f"(tag={expected_tag}, flash={len(img)} B / {len(img) / 1024.0:.2f} KiB, "
        f".data={data_size} B, sram={static_ram} B, stack_headroom={headroom} B)"
    )
    return 0


def main() -> int:
    if len(sys.argv) != 4:
        sys.exit("usage: verify-gd32e230-fw.py <elf> <stamped.bin> <expected_tag>")
    return verify_one(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])


if __name__ == "__main__":
    raise SystemExit(main())
