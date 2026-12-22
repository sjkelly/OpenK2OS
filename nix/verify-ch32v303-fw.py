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


_F64_INSN_RE = re.compile(
    r"^\s*[0-9a-fA-F]+:\s*(?:fld|fsd|fadd\.d|fsub\.d|fmul\.d|fdiv\.d|fsqrt\.d|"
    r"fmadd\.d|fmsub\.d|fnmadd\.d|fnmsub\.d|fcvt\.(?:d\.|[a-z0-9_]+\.d)|"
    r"feq\.d|flt\.d|fle\.d|fsgnj[nx]?\.d|fmv\.d(?:\.x)?|fclass\.d)\b"
)
_RV32F_BODY_RE = re.compile(
    r"^(?:(?:c\.)?f(?:lw|sw|ld|sd)(?:sp)?\b|"
    r"f(?:add|sub|mul|div|sqrt|madd|msub|nmadd|nmsub|min|max|sgnj[nx]?|eq|lt|le|class|cvt|mv|neg|abs)\.[a-z0-9_.]+\b|"
    r"f(?:rcsr|scsr|rrm|srm|rflags|sflags)\b|"
    r"csr[rwcs]i?\s+[^#]*\b(?:fcsr|frm|fflags)\b)"
)
_FLASH_CTRL_RE = re.compile(r"\b0x40022(?:[0-9a-fA-F]*)?\b", re.IGNORECASE)
_STACK_ALLOC_RE = re.compile(
    r"\b(?:c\.addi16sp|addi)\s+(?:sp\s*,\s*)+(-?(?:0x[0-9a-fA-F]+|\d+))\b"
)
_BRANCH_CALL_TARGET_RE = re.compile(
    r"^(?:(?:c\.)?(?:j|jal|beqz|bnez)|call|tail|b(?:eq|ne|lt|ge|ltu|geu|lez|gez|ltz|gtz))\b.*\b(0x[0-9a-fA-F]+)\b"
)
_UNCOND_TERM_RE = re.compile(r"^(?:(?:c\.)?(?:j|jr)|ret|mret|tail|ebreak)\b")
_AUIPC_RE = re.compile(r"^auipc\s+([a-z0-9]+)\s*,\s*(0x[0-9a-fA-F]+|-?\d+)\b")
_JALR_OFF_RE = re.compile(
    r"^(?:c\.)?(?:jalr|jr)\s+(?:([a-z0-9]+)\s*,\s*)?(-?(?:0x[0-9a-fA-F]+|\d+))\(([a-z0-9]+)\)"
)
_INDIRECT_CALL_RE = re.compile(r"^(?:c\.jalr\b|jalr\s+(?!zero\b))")


def _parse_int_imm(raw: str) -> int:
    return int(raw, 0)


def _walk_reachable_from(
    start_addr: int,
    insn_lines: list[tuple[int, str]],
    addr_to_idx: dict[int, int],
) -> tuple[list[tuple[int, str]], list[tuple[int, str]]]:
    """Walk all statically reachable instructions from `start_addr` via branches & calls."""
    visited: set[int] = set()
    queue: list[int] = [start_addr]
    reached: list[tuple[int, str]] = []
    indirect_calls: list[tuple[int, str]] = []

    while queue:
        cur = queue.pop()
        if cur in visited or cur not in addr_to_idx:
            continue
        idx = addr_to_idx[cur]
        auipc_regs: dict[str, int] = {}
        while idx < len(insn_lines):
            addr, body = insn_lines[idx]
            if addr in visited:
                break
            visited.add(addr)
            reached.append((addr, body))

            auipc_m = _AUIPC_RE.match(body)
            if auipc_m:
                auipc_regs[auipc_m.group(1)] = (
                    addr + (_parse_int_imm(auipc_m.group(2)) << 12)
                ) & 0xFFFF_FFFF
                idx += 1
                continue

            jalr_m = _JALR_OFF_RE.match(body)
            if jalr_m:
                rd, off_s, rs1 = jalr_m.group(1), jalr_m.group(2), jalr_m.group(3)
                if rs1 in auipc_regs:
                    tgt = (auipc_regs[rs1] + _parse_int_imm(off_s)) & 0xFFFF_FFFF
                    if tgt not in visited and tgt in addr_to_idx:
                        queue.append(tgt)
                    auipc_regs.clear()
                    if body.startswith(("jr ", "c.jr ")) or rd == "zero":
                        break
                    idx += 1
                    continue

            if _INDIRECT_CALL_RE.match(body):
                indirect_calls.append((addr, body))
            tgt_m = _BRANCH_CALL_TARGET_RE.match(body)
            if tgt_m:
                tgt = int(tgt_m.group(1), 16)
                if tgt not in visited and tgt in addr_to_idx:
                    queue.append(tgt)
            if _UNCOND_TERM_RE.match(body):
                break
            auipc_regs.clear()
            idx += 1

    return reached, indirect_calls


def audit_disassembly(
    disasm: str, vectors: tuple[int, ...] | None = None
) -> list[str]:
    """Verify QingKe V4F ELF disassembly invariants (no f64, no flash ctrl, ICode jump, stack, IRQ trap)."""
    errors: list[str] = []
    cur_func = "<unknown>"
    funcs: dict[str, list[str]] = {}
    func_first_addr: dict[str, int] = {}
    func_stack_bytes: dict[str, int] = {}
    insn_lines: list[tuple[int, str]] = []
    insn_by_addr: dict[int, str] = {}
    addr_to_idx: dict[int, int] = {}
    prev_was_auipc_sp = False
    mret_addrs: list[int] = []
    has_f32_arith = False
    fsqrt_count = 0
    fma_count = 0

    for line in disasm.splitlines():
        sym_m = re.match(r"^[0-9a-fA-F]+\s+<([^>]+)>:\s*$", line)
        if sym_m:
            cur_func = sym_m.group(1)
            funcs.setdefault(cur_func, [])
            func_stack_bytes.setdefault(cur_func, 0)
            prev_was_auipc_sp = False
            continue

        funcs.setdefault(cur_func, []).append(line)

        addr_m = re.match(r"^\s*([0-9a-fA-F]+):\s*(.+)$", line)
        if addr_m:
            addr = int(addr_m.group(1), 16)
            asm_body = addr_m.group(2).strip()
            if cur_func not in func_first_addr:
                func_first_addr[cur_func] = addr
            addr_to_idx[addr] = len(insn_lines)
            insn_lines.append((addr, asm_body))
            insn_by_addr[addr] = asm_body
            if re.match(r"^mret\b", asm_body):
                mret_addrs.append(addr)
            if re.match(r"^(?:fadd|fmul)\.s\b", asm_body):
                has_f32_arith = True
            elif re.match(r"^fsqrt\.s\b", asm_body):
                fsqrt_count += 1
            elif re.match(r"^f(?:n)?m(?:add|sub)\.s\b", asm_body):
                fma_count += 1

        if _F64_INSN_RE.search(line):
            errors.append(
                f"Forbidden f64 double-precision instruction in {cur_func}: {line.strip()}"
            )
        if _FLASH_CTRL_RE.search(line):
            errors.append(
                f"Forbidden Flash-controller 0x4002_2xxx reference in {cur_func}: {line.strip()}"
            )

        sp_m = _STACK_ALLOC_RE.search(line)
        if sp_m and not prev_was_auipc_sp:
            imm = _parse_int_imm(sp_m.group(1))
            if imm < 0:
                func_stack_bytes[cur_func] = max(func_stack_bytes.get(cur_func, 0), -imm)

        prev_was_auipc_sp = bool(
            addr_m and re.match(r"^auipc\s+sp\s*,", addr_m.group(2).strip())
        )

    # Check single-function and combined ISR stack frame bounds
    for fn_name, frame_b in func_stack_bytes.items():
        if frame_b > 1024:
            errors.append(f"Stack frame in {fn_name} ({frame_b} B) exceeds 1024 B budget")
    if "_k2foc_tim1_up_trampoline" in func_stack_bytes or "_k2foc_exti9_5_trampoline" in func_stack_bytes:
        tim1_stack = func_stack_bytes.get("_k2foc_tim1_up_trampoline", 0) + func_stack_bytes.get(
            "_k2foc_rust_tim1_up_isr", 0
        )
        exti_stack = func_stack_bytes.get("_k2foc_exti9_5_trampoline", 0) + func_stack_bytes.get(
            "_k2foc_rust_exti9_5_isr", 0
        )
        if max(tim1_stack, exti_stack) > 2048:
            errors.append(
                f"Combined ISR stack depth exceeds 2048 B (TIM1_UP={tim1_stack} B, EXTI9_5={exti_stack} B)"
            )
    elif max(func_stack_bytes.values(), default=0) > 1024:
        errors.append("Stripped ELF function stack frame exceeds 1024 B")

    # Verify `_k2foc_default_irq` never returns via bare `mret`
    if "_k2foc_default_irq" in funcs:
        for line in funcs["_k2foc_default_irq"]:
            if re.search(r"^\s*[0-9a-fA-F]+:\s*mret\b", line):
                errors.append("_k2foc_default_irq must jump to _k2foc_fault_trap instead of mret")
                break
    elif vectors is not None:
        nmi_vec = vectors[2]
        nmi_insn = insn_by_addr.get(nmi_vec, "")
        if not nmi_insn or re.match(r"^mret\b", nmi_insn):
            errors.append(
                f"Default IRQ handler at NMI vector 0x{nmi_vec:08x} must trap instead of mret (got {nmi_insn!r})"
            )
        if len(mret_addrs) > 3:
            errors.append(
                f"Expected at most 3 mret instructions (reset + EXTI9_5 + TIM1_UP), found {len(mret_addrs)}"
            )

    # Verify reset routine canonicalizes PC to 0x0000_3xxx before any `auipc` instruction
    reset_lines: list[str] = []
    if "_k2foc_reset" in funcs:
        reset_lines = funcs["_k2foc_reset"]
    else:
        entry_insn = insn_by_addr.get(APP_ICODE_BASE, "")
        j_m = re.search(r"\bj(?:al)?\s+(?:zero\s*,\s*)?(0x[0-9a-fA-F]+)", entry_insn)
        if j_m:
            reset_addr = int(j_m.group(1), 16)
            idx = next((k for k, (a, _) in enumerate(insn_lines) if a == reset_addr), None)
            if idx is not None:
                reset_lines = [f"    {a:x}: {txt}" for a, txt in insn_lines[idx : idx + 24]]

    if not reset_lines:
        errors.append("Missing reset sequence (<_k2foc_reset> / .init entry target) in disassembly")
    else:
        regs: dict[str, int] = {}
        canonical_jump_seen = False
        saw_auipc_before_jump = False
        for line in reset_lines:
            if not canonical_jump_seen and re.search(r"^\s*[0-9a-fA-F]+:\s*auipc\b", line):
                saw_auipc_before_jump = True
                break
            lui_m = re.search(r"\b(?:c\.)?lui\s+([a-z0-9]+)\s*,\s*(0x[0-9a-fA-F]+|-?\d+)", line)
            if lui_m:
                regs[lui_m.group(1)] = (_parse_int_imm(lui_m.group(2)) << 12) & 0xFFFF_FFFF
                continue
            addi_m = re.search(
                r"\b(?:c\.)?addi\s+([a-z0-9]+)\s*,\s*([a-z0-9]+)\s*,\s*(-?(?:0x[0-9a-fA-F]+|\d+))",
                line,
            )
            if addi_m:
                rd, rs1, imm_s = addi_m.group(1), addi_m.group(2), addi_m.group(3)
                if rs1 in regs:
                    regs[rd] = (regs[rs1] + _parse_int_imm(imm_s)) & 0xFFFF_FFFF
                continue
            jr_m = re.search(r"\b(?:c\.)?j(?:al)?r\s+(?:zero\s*,\s*)?([a-z0-9]+)", line)
            if jr_m:
                target = regs.get(jr_m.group(1), 0)
                if APP_ICODE_BASE <= target < APP_ICODE_BASE + MAX_APP_BYTES:
                    canonical_jump_seen = True
                    break

        if saw_auipc_before_jump or not canonical_jump_seen:
            errors.append(
                "_k2foc_reset must canonicalize PC via lui+addi+jr to 0x0000_3xxx BEFORE any auipc"
            )

    # Statically enforce zero RV32F floating-point instructions across the lean integer-only
    # EXTI9_5 ISR trampoline + its entire reachable call graph (both unstripped and stripped ELFs).
    exti_entries: list[int] = []
    for sym in ("_k2foc_exti9_5_trampoline", "_k2foc_rust_exti9_5_isr"):
        if sym in func_first_addr:
            exti_entries.append(func_first_addr[sym])
    if not exti_entries and vectors is not None and len(vectors) > 39:
        vec39 = vectors[39]
        if vec39 in addr_to_idx:
            exti_entries.append(vec39)
    for entry in exti_entries:
        reached, indirect_calls = _walk_reachable_from(entry, insn_lines, addr_to_idx)
        for addr, body in indirect_calls:
            errors.append(
                f"Forbidden indirect call inside lean integer EXTI9_5 ISR at 0x{addr:x}: {body}"
            )
        for addr, body in reached:
            if _RV32F_BODY_RE.match(body):
                errors.append(
                    f"Forbidden RV32F instruction inside lean integer EXTI9_5 ISR at 0x{addr:x}: {body}"
                )

    # For full FOC binaries containing single-precision FP math, verify hardware fsqrt.s & fmadd/fmsub.s
    # are actively emitted (catching accidental software-sqrt or FMA regressions).
    if has_f32_arith:
        if fsqrt_count == 0:
            errors.append("Expected hardware fsqrt.s instruction in RV32IMAFC FOC binary (found 0)")
        if fma_count == 0:
            errors.append("Expected hardware fmadd.s/fmsub.s instruction in RV32IMAFC FOC binary (found 0)")

    return errors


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
        ["llvm-objdump", "-d", "--mattr=+m,+a,+f,+c", "--no-show-raw-insn", str(elf_path)]
    )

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
    vectors_opt: tuple[int, ...] | None = None
    if len(img) >= 0x220:
        vectors_opt = struct.unpack_from("<114I", img, 0x038)
    errors.extend(audit_disassembly(disasm_raw, vectors=vectors_opt))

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
