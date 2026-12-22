#!/usr/bin/env python3
"""Verify cross-compiled ARM Cortex-M4 (GD32F303RET6 / GD32F303CBT6) ELF + stamped .bin invariants."""

from __future__ import annotations

import re
import struct
import subprocess
import sys
from pathlib import Path

APP_FLASH_BASE = 0x0800_3000
MAX_APP_BYTES = 96 * 1024  # GD32F303 zero-wait Bank 0 ceiling
SRAM_BASE = 0x2000_0000
MAX_DATA_BYTES = 256  # Enforces static McuEngine lives purely in .bss (0 B Flash bloat)

TARGETS = {
    "mcu0": {
        "chip": "GD32F303RET6",
        "msp": 0x2001_0000,
        "max_ram_end": 0x2000_E000,  # >= 8 KiB stack headroom below 0x2001_0000
        "crc_poly": 0x1021,  # CRC-16/XMODEM
        "crc_name": "CRC-16/XMODEM",
        "forbid_usart3": True,
    },
    "noz0": {
        "chip": "GD32F303CBT6",
        "msp": 0x2000_8000,
        "max_ram_end": 0x2000_6800,  # >= 6 KiB stack headroom below 0x2000_8000
        "crc_poly": 0x8005,  # CRC-16/BUYPASS
        "crc_name": "CRC-16/BUYPASS",
        "forbid_usart3": False,
    },
}

_FPU_INSN_RE = re.compile(
    r"^\s*[0-9a-fA-F]+:\s*(?:vldr|vstr|vadd|vsub|vmul|vdiv|vsqrt|vcvt|vmov|vpush|vpop|vmrs|vmsr|vcmp|vmla|vmls|vnmla|vnmls|vfma|vfms)\b",
    re.IGNORECASE,
)
_FMC_RE = re.compile(r"\b0x40022[0-9a-fA-F]{3}\b", re.IGNORECASE)
_USART3_RE = re.compile(r"\b0x400048[0-9a-fA-F]{2}\b", re.IGNORECASE)
_SUB_SP_RE = re.compile(r"\bsub(?:\.w)?\s+sp\s*,\s*(?:sp\s*,\s*)?#?(0x[0-9a-fA-F]+|\d+)\b")


def run(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"FAIL: command {' '.join(cmd)} exited {res.returncode}:\n{res.stderr}")
    return res.stdout


def crc16_msb(data: bytes, poly: int) -> int:
    crc = 0x0000
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ poly) & 0xFFFF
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


_MOVW_RE = re.compile(
    r"\bmov(?:w|s|\.w)?\s+(r\d+|lr|ip|sp)\s*,\s*#(0x[0-9a-fA-F]+|\d+)\b", re.IGNORECASE
)
_MOVT_RE = re.compile(r"\bmovt\s+(r\d+|lr|ip|sp)\s*,\s*#(0x[0-9a-fA-F]+|\d+)\b", re.IGNORECASE)


def audit_disassembly_and_literals(
    disasm: str,
    img: bytes,
    vectors: tuple[int, ...],
    forbid_usart3: bool,
) -> list[str]:
    errors: list[str] = []
    cur_func = "<unknown>"
    func_stack_bytes: dict[str, int] = {}
    insn_by_addr: dict[int, str] = {}
    movw_regs: dict[str, int] = {}
    saw_aircr = False

    for line in disasm.splitlines():
        sym_m = re.match(r"^[0-9a-fA-F]+\s+<([^>]+)>:\s*$", line)
        if sym_m:
            cur_func = sym_m.group(1)
            func_stack_bytes.setdefault(cur_func, 0)
            movw_regs.clear()
            continue

        addr_m = re.match(r"^\s*([0-9a-fA-F]+):\s*(.+)$", line)
        if addr_m:
            addr = int(addr_m.group(1), 16)
            insn_by_addr[addr] = addr_m.group(2).strip()

        if _FPU_INSN_RE.search(line):
            errors.append(f"Forbidden FPU instruction in {cur_func}: {line.strip()}")
        if _FMC_RE.search(line):
            errors.append(f"Forbidden GD32F303 FMC (0x4002_2xxx) ref in {cur_func}: {line.strip()}")
        if forbid_usart3 and _USART3_RE.search(line):
            errors.append(
                f"Forbidden USART3 (0x4000_48xx) ref on mcu0 in {cur_func}: {line.strip()}"
            )

        mw = _MOVW_RE.search(line)
        if mw:
            movw_regs[mw.group(1).lower()] = int(mw.group(2), 0) & 0xFFFF
        mt = _MOVT_RE.search(line)
        if mt:
            reg = mt.group(1).lower()
            hi = int(mt.group(2), 0) & 0xFFFF
            val = (hi << 16) | movw_regs.get(reg, 0)
            if 0x4002_2000 <= val <= 0x4002_2FFF:
                errors.append(
                    f"Forbidden FMC movw/movt 0x{val:08x} in {cur_func}: {line.strip()}"
                )
            if forbid_usart3 and 0x4000_4800 <= val <= 0x4000_4BFF:
                errors.append(
                    f"Forbidden USART3 movw/movt 0x{val:08x} on mcu0 in {cur_func}: {line.strip()}"
                )
            if val in (0xE000_ED0C, 0x05FA_0004) or hi == 0x05FA:
                saw_aircr = True

        sp_m = _SUB_SP_RE.search(line)
        if sp_m:
            imm = int(sp_m.group(1), 0)
            func_stack_bytes[cur_func] = max(func_stack_bytes.get(cur_func, 0), imm)

    for fn_name, frame_b in func_stack_bytes.items():
        budget = 512 if ("isr" in fn_name.lower() or "irq" in fn_name.lower()) else 1024
        if frame_b > budget:
            errors.append(f"Stack frame in {fn_name} ({frame_b} B) exceeds {budget} B budget")

    # Scan every 4-byte aligned literal word in `.bin` after `+0x220` for forbidden MMIO bases!
    # (Catches ARM literal-pool constants even in stripped ELFs.)
    for off in range(0x220, len(img) - 3, 4):
        word = struct.unpack_from("<I", img, off)[0]
        if 0x4002_2000 <= word <= 0x4002_2FFF:
            errors.append(
                f"Forbidden FMC literal 0x{word:08x} found in binary at offset +0x{off:x}"
            )
        if forbid_usart3 and 0x4000_4800 <= word <= 0x4000_4BFF:
            errors.append(
                f"Forbidden USART3 literal 0x{word:08x} found in mcu0 binary at offset +0x{off:x}"
            )
        if word == 0xE000_ED0C or word == 0x05FA_0004:
            saw_aircr = True

    if not saw_aircr:
        errors.append("Missing SCB->AIRCR / VECTKEYSYSRESETREQ literal for safe reset/fault trap")

    # Verify fault trap vector (NMI/HardFault) never executes a bare `bx lr` as its first instruction.
    fault_addr = vectors[3] & ~1
    first_fault_insn = insn_by_addr.get(fault_addr, "")
    if not first_fault_insn or re.match(r"^bx\s+lr\b", first_fault_insn):
        errors.append(
            f"HardFault vector 0x{vectors[3]:08x} must execute heater cutoff + reset, got {first_fault_insn!r}"
        )

    return errors


def verify_one(elf_path: Path, bin_path: Path, target: str, expected_tag: str) -> int:
    if target not in TARGETS:
        print(f"FAIL: unknown target {target!r} (expected mcu0 or noz0)", file=sys.stderr)
        return 1
    spec = TARGETS[target]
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
            "--triple=thumbv7em-none-eabi",
            "--mcpu=cortex-m4",
            str(elf_path),
        ]
    )

    if not re.search(r"Class:\s+ELF32\b", hdr):
        errors.append("Expected ELF32 binary")
    if not re.search(r"Data:\s+2's complement, little endian", hdr):
        errors.append("Expected little-endian ARM ELF")
    if not re.search(r"Type:\s+EXEC\b", hdr):
        errors.append("Expected static ET_EXEC firmware ELF")
    if not re.search(r"Machine:\s+ARM\b", hdr):
        errors.append("Expected Machine: ARM")

    entry_m = re.search(r"Entry point address:\s+0x([0-9a-fA-F]+)", hdr)
    if not entry_m:
        errors.append("Missing ELF entry point address")
    else:
        entry = int(entry_m.group(1), 16)
        if (entry & 1) != 1 or not (APP_FLASH_BASE + 0x220 <= (entry & ~1) < APP_FLASH_BASE + MAX_APP_BYTES):
            errors.append(
                f"Unexpected entry point 0x{entry:08x} (expected Thumb address >= 0x08003221)"
            )

    secs = parse_sections(secs_raw)
    if secs.get(".init") != (APP_FLASH_BASE, 0x220):
        errors.append(
            f"Expected .init at (0x{APP_FLASH_BASE:08x}, 0x220), got {secs.get('.init')}"
        )

    data_size = secs.get(".data", (0, 0))[1]
    if data_size > MAX_DATA_BYTES:
        errors.append(
            f".data section is {data_size} B (> {MAX_DATA_BYTES} B cap) — keep large state in .bss!"
        )

    static_ram = 0
    ram_high = SRAM_BASE
    for rsec in (".data", ".bss"):
        if rsec in secs:
            addr, size = secs[rsec]
            if size > 0:
                if addr < SRAM_BASE or addr + size > spec["max_ram_end"]:
                    errors.append(
                        f"{rsec} [0x{addr:08x}..0x{addr + size:08x}) exceeds {target} SRAM ceiling "
                        f"0x{spec['max_ram_end']:08x} (MSP=0x{spec['msp']:08x})"
                    )
                ram_high = max(ram_high, addr + size)
            static_ram += size

    img = bin_path.read_bytes()
    if not (0x220 <= len(img) <= MAX_APP_BYTES):
        errors.append(f"Binary size {len(img)} B outside [0x220, {MAX_APP_BYTES}]")
    else:
        vectors = struct.unpack_from("<64I", img, 0x000)
        if vectors[0] != spec["msp"]:
            errors.append(
                f"Initial MSP 0x{vectors[0]:08x} != expected 0x{spec['msp']:08x} for {target}"
            )
        flash_end = APP_FLASH_BASE + len(img)
        for idx, vec in enumerate(vectors[1:], start=1):
            if (vec & 1) != 1 or not (APP_FLASH_BASE + 0x220 <= (vec & ~1) < flash_end):
                errors.append(
                    f"Vector[{idx}] = 0x{vec:08x} invalid Thumb target outside "
                    f"[0x{APP_FLASH_BASE + 0x220:08x}, 0x{flash_end:08x})"
                )

        # Verify every unused/fault vector points to the same HardFault trap, and every active
        # peripheral/runtime vector (Reset, SysTick, DMA0_CH5/6, EXTI9_5/15_10, TIMER1, USART2,
        # plus USART3 on noz0 only) is wired to a distinct handler.
        fault_vec = vectors[3]
        active_vecs: dict[int, str] = {
            1: "Reset",
            15: "SysTick",
            25: "EXTI3",
            32: "DMA0_CH5",
            33: "DMA0_CH6",
            39: "EXTI9_5",
            44: "TIMER1",
            54: "USART2",
            56: "EXTI15_10",
        }
        if not spec["forbid_usart3"]:
            active_vecs[55] = "USART3"
        for idx in range(1, 64):
            if idx in active_vecs:
                if vectors[idx] == fault_vec:
                    errors.append(
                        f"Vector[{idx}] ({active_vecs[idx]}) unexpectedly points to fault trap"
                    )
            elif vectors[idx] != fault_vec:
                errors.append(
                    f"Vector[{idx}] = 0x{vectors[idx]:08x} != HardFault trap 0x{fault_vec:08x}"
                )

        raw_tag = img[0x200:0x20C].rstrip(b"\x00").decode("ascii", errors="replace")
        stored_crc16, embedded_len = struct.unpack_from("<HI", img, 0x20C)
        expected_crc16 = crc16_msb(
            img[:0x20C] + (b"\x00" * 6) + img[0x212:], spec["crc_poly"]
        )
        if raw_tag != expected_tag:
            errors.append(f"+0x200 version_tag {raw_tag!r} != expected {expected_tag!r}")
        if embedded_len != len(img):
            errors.append(f"+0x20E embedded length {embedded_len} != actual {len(img)}")
        if stored_crc16 != expected_crc16:
            errors.append(
                f"+0x20C {spec['crc_name']} 0x{stored_crc16:04x} != computed 0x{expected_crc16:04x}"
            )
        if img[0x212:0x220] != (b"\x00" * 14):
            errors.append("+0x212..+0x220 reserved header tail is non-zero")

        errors.extend(
            audit_disassembly_and_literals(
                disasm_raw, img, vectors, forbid_usart3=spec["forbid_usart3"]
            )
        )

    if errors:
        print(f"GD32F303 FW CHECK FAIL ({target}): {bin_path}", file=sys.stderr)
        for err in errors:
            print(f"  FAIL: {err}", file=sys.stderr)
        return 1

    stack_headroom = spec["msp"] - ram_high
    print(
        f"GD32F303 FW CHECK PASS: {bin_path.name} "
        f"(target={target}/{spec['chip']}, tag={expected_tag}, "
        f"flash={len(img) / 1024.0:.2f} KiB, .data={data_size} B, "
        f"sram={static_ram / 1024.0:.2f} KiB, stack_headroom={stack_headroom / 1024.0:.2f} KiB)"
    )
    return 0


def main() -> int:
    args = sys.argv[1:]
    if len(args) < 4 or len(args) % 4 != 0:
        sys.exit(
            "usage: verify-gd32f303-fw.py <elf> <stamped.bin> <mcu0|noz0> <expected_tag> [...]"
        )
    rc = 0
    for i in range(0, len(args), 4):
        if verify_one(Path(args[i]), Path(args[i + 1]), args[i + 2], args[i + 3]) != 0:
            rc = 1
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
