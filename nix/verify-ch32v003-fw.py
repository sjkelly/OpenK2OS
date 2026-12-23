#!/usr/bin/env python3
"""Verify cross-compiled QingKe V2A (WCH CH32V003, RV32EC) ELF + stamped .bin safety invariants.

Enforces strictly:
- ELF32 RISC-V with RVE + RVC flags, entry point `0x2000`.
- ZERO registers `x16..x31` (`a6`, `a7`, `s2..s11`, `t3..t6`, `x16..x31`) anywhere in disassembly!
- ZERO `M`-extension (`mul`/`div`/`rem`), `A`-extension (`lr`/`sc`/`amo*`), or `F`/`D` FP instructions!
- Stamped `.bin` strictly `<= 7,168 B` (`0x1C00`) protecting `0x0800_3C00` factory cal page!
- `.data + .bss <= 1,024 B` leaving `>= 1 KiB` stack inside the 2 KiB SRAM!
- Valid `+0x000` JAL, Mode-3 vector table (`USART1` vec[32], `TIM2` vec[38]), and `+0x200` CRC-16/BUYPASS!
"""

from __future__ import annotations

import re
import struct
import subprocess
import sys
from pathlib import Path

APP_ICODE_BASE = 0x0000_2000
APP_FLASH_BASE = 0x0800_2000
CAL_FLASH_ADDR = 0x0800_3C00
MAX_APP_BYTES = CAL_FLASH_ADDR - APP_FLASH_BASE  # 7,168 B
SRAM_BASE = 0x2000_0000
SRAM_END = 0x2000_0800
MAX_STATIC_RAM = 1024

_FORBIDDEN_REG_RE = re.compile(
    r"\b(?:a6|a7|s2|s3|s4|s5|s6|s7|s8|s9|s10|s11|t3|t4|t5|t6|x1[6-9]|x2[0-9]|x3[01])\b"
)
_FORBIDDEN_ISA_RE = re.compile(
    r"^(?:mul(?:h|hu|hsu)?|divu?|remu?|lr\.w|sc\.w|amo\S+|f(?:lw|sw|ld|sd|add|sub|mul|div|sqrt|cvt|mv)\S*)\b"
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
    disasm_raw = run(
        [
            "llvm-objdump",
            "-d",
            "--mattr=+e,+c,+zicsr",
            "--no-show-raw-insn",
            str(elf_path),
        ]
    )

    if not re.search(r"Class:\s+ELF32\b", hdr):
        errors.append("Expected ELF32 binary")
    if not re.search(r"Machine:\s+RISC-V\b", hdr):
        errors.append("Expected Machine: RISC-V")
    if "RVC" not in hdr:
        errors.append("Expected RVC flag for compact RV32EC code")
    if "RVE" not in hdr:
        errors.append("Expected RVE flag (strict 16-register CH32V003 ABI!)")
    if not re.search(r"Entry point address:\s+0x2000\b", hdr):
        errors.append("Expected Entry point address: 0x2000")

    secs = parse_sections(secs_raw)
    if secs.get(".init") != (APP_ICODE_BASE, 0x220):
        errors.append(f"Expected .init at (0x2000, 0x220), got {secs.get('.init')}")

    static_ram = 0
    for rsec in (".data", ".bss"):
        if rsec in secs:
            addr, size = secs[rsec]
            if size > 0 and not (SRAM_BASE <= addr and addr + size <= SRAM_END):
                errors.append(f"{rsec} [0x{addr:08x}..0x{addr + size:08x}) outside 2 KiB SRAM")
            static_ram += size
    if static_ram > MAX_STATIC_RAM:
        errors.append(f"Static SRAM ({static_ram} B) exceeds {MAX_STATIC_RAM} B budget")

    # Audit every instruction in .text (skip vector/header data inside .init)
    in_text = False
    cur_func = "<unknown>"
    saw_sysreset_hi = False
    for line in disasm_raw.splitlines():
        if line.startswith("Disassembly of section "):
            in_text = ".text" in line
            continue
        if not in_text:
            continue
        sym_m = re.match(r"^[0-9a-fA-F]+\s+<([^>]+)>:\s*$", line)
        if sym_m:
            cur_func = sym_m.group(1)
            continue
        addr_m = re.match(r"^\s*([0-9a-fA-F]+):\s*(.+)$", line)
        if not addr_m:
            continue
        body = addr_m.group(2).strip()
        # Strip comments after '#' or '<...>' symbols before checking register names
        body_no_sym = re.sub(r"<[^>]*>", "", body).split("#")[0].strip()
        if _FORBIDDEN_REG_RE.search(body_no_sym):
            errors.append(f"Forbidden RV32I x16..x31 register in {cur_func}: {line.strip()}")
        if _FORBIDDEN_ISA_RE.match(body_no_sym):
            errors.append(f"Forbidden non-RV32EC instruction in {cur_func}: {line.strip()}")
        if "0xbeef0" in body_no_sym.lower():
            saw_sysreset_hi = True

    if not saw_sysreset_hi:
        errors.append("Missing PFIC->CFGR 0xBEEF_0080 SYSRESET sequence in CH32V003 binary")

    img = bin_path.read_bytes()
    if not (0x220 <= len(img) <= MAX_APP_BYTES):
        errors.append(
            f"Binary size {len(img)} B violates [0x220, {MAX_APP_BYTES}] wall protecting 0x08003C00"
        )
    else:
        w0 = struct.unpack_from("<I", img, 0x000)[0]
        if (w0 & 0x7F) != 0x6F:
            errors.append(f"+0x000 is not RISC-V JAL (0x{w0:08x})")
        vecs = struct.unpack_from("<39I", img, 0x000)
        fault = vecs[3]
        for idx, name in ((2, "NMI"), (3, "HardFault"), (32, "USART1"), (38, "TIM2")):
            v = vecs[idx]
            if not (APP_ICODE_BASE < v < APP_ICODE_BASE + len(img)):
                errors.append(f"Vector[{idx}] ({name}) = 0x{v:08x} outside app range")
        if vecs[32] == fault or vecs[38] == fault:
            errors.append("USART1 or TIM2 vector unexpectedly points to HardFault")

        raw_tag = img[0x200:0x20C].rstrip(b"\x00").decode("ascii", errors="replace")
        stored_crc16, embedded_len = struct.unpack_from("<HI", img, 0x20C)
        expected_crc16 = crc16_buypass(img[:0x20C] + (b"\x00" * 6) + img[0x212:])
        if raw_tag != expected_tag:
            errors.append(f"+0x200 tag {raw_tag!r} != expected {expected_tag!r}")
        if embedded_len != len(img):
            errors.append(f"+0x20E len {embedded_len} != actual {len(img)}")
        if stored_crc16 != expected_crc16:
            errors.append(f"+0x20C CRC16 0x{stored_crc16:04x} != 0x{expected_crc16:04x}")
        if img[0x212:0x220] != (b"\x00" * 14):
            errors.append("+0x212..+0x220 reserved tail non-zero")

    if errors:
        print(f"CH32V003 FW CHECK FAIL: {bin_path}", file=sys.stderr)
        for e in errors[:25]:
            print(f"  FAIL: {e}", file=sys.stderr)
        if len(errors) > 25:
            print(f"  ... ({len(errors) - 25} more)", file=sys.stderr)
        return 1

    guard = CAL_FLASH_ADDR - (APP_FLASH_BASE + len(img))
    print(
        f"CH32V003 FW CHECK PASS: {bin_path.name} "
        f"(tag={expected_tag}, flash={len(img)} B / {len(img) / 1024.0:.2f} KiB, "
        f"guard_to_0x08003c00={guard} B, sram={static_ram} B / 2048 B)"
    )
    return 0


def main() -> int:
    if len(sys.argv) != 4:
        sys.exit("usage: verify-ch32v003-fw.py <elf> <stamped.bin> <expected_tag>")
    return verify_pair(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])


if __name__ == "__main__":
    raise SystemExit(main())
