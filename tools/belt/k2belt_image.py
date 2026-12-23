#!/usr/bin/env python3
"""k2belt_image.py — WCH CH32V003 (`bet0_023_C03`) `+0x200` Bootloader Header Stamper,
Inspector & Dry-Run `0xFC`/`0xF0` RS-485 DFU Planner.

Strictly enforces the `7,168 B` (`0x1C00`) application wall so no firmware image can ever
overlap or erase the factory strain-gauge calibration page at `0x0800_3C00`.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Any

APP_ICODE_BASE = 0x0000_2000
APP_FLASH_BASE = 0x0800_2000
CAL_FLASH_ADDR = 0x0800_3C00
MAX_APP_BYTES = CAL_FLASH_ADDR - APP_FLASH_BASE  # 7,168 B (0x1C00) HARD WALL

HEADER_OFFSET = 0x200
HEADER_CODE_RESUME = 0x220
VECTOR_COUNT = 39  # vec[0] = JAL entry at +0x000, vec[1..38] at +0x004..+0x09C
BOOT_SECTOR_BYTES = 64  # Live-verified 0xF0 0x03 -> 0xF0 (-16 => 64 B)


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


def compute_header_crc16(image: bytes) -> int:
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(f"image too small ({len(image)} B < {HEADER_CODE_RESUME} B)")
    masked = image[: HEADER_OFFSET + 0x0C] + (b"\x00" * 6) + image[HEADER_OFFSET + 0x12 :]
    return crc16_buypass(masked)


def decode_jal_target(inst: int, pc: int) -> int:
    imm20 = (inst >> 31) & 0x1
    imm10_1 = (inst >> 21) & 0x3FF
    imm11 = (inst >> 20) & 0x1
    imm19_12 = (inst >> 12) & 0xFF
    imm = (imm20 << 20) | (imm19_12 << 12) | (imm11 << 11) | (imm10_1 << 1)
    if imm & (1 << 20):
        imm -= 1 << 21
    return (pc + imm) & 0xFFFF_FFFF


def validate_entry_and_vectors(image: bytes) -> dict[str, Any]:
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(f"firmware binary is {len(image)} B (< {HEADER_CODE_RESUME} B)")
    if len(image) > MAX_APP_BYTES:
        raise ValueError(
            f"firmware binary is {len(image)} B (> {MAX_APP_BYTES} B HARD WALL protecting 0x08003C00)"
        )

    w0 = struct.unpack_from("<I", image, 0x000)[0]
    if (w0 & 0x7F) != 0x6F:
        raise ValueError(f"+0x000 must be 32-bit RISC-V JAL opcode (0x6f), got 0x{w0:08x}")

    vectors = list(struct.unpack_from(f"<{VECTOR_COUNT}I", image, 0x000))
    non_zero = [v for v in vectors[1:] if v != 0]
    if not non_zero:
        raise ValueError("Mode-3 vector table at +0x004 contains zero active handlers")

    uses_icode = all(APP_ICODE_BASE <= v < APP_ICODE_BASE + len(image) for v in non_zero)
    uses_flash = all(APP_FLASH_BASE <= v < APP_FLASH_BASE + len(image) for v in non_zero)
    if not (uses_icode or uses_flash):
        bad = [hex(v) for v in non_zero if not (APP_ICODE_BASE <= v < APP_ICODE_BASE + len(image))]
        raise ValueError(f"out-of-range CH32V003 Mode-3 vectors: {bad[:6]}")

    code_base = APP_FLASH_BASE if uses_flash else APP_ICODE_BASE
    entry_target = decode_jal_target(w0, code_base)
    if not (code_base <= entry_target < code_base + len(image)):
        raise ValueError(f"+0x000 JAL target 0x{entry_target:08x} outside image")

    return {
        "code_base": f"0x{code_base:08x}",
        "entry_jal_target": f"0x{entry_target:08x}",
        "vectors": {
            "nmi_vec2": f"0x{vectors[2]:08x}",
            "hardfault_vec3": f"0x{vectors[3]:08x}",
            "usart1_vec32": f"0x{vectors[32]:08x}",
            "tim2_vec38": f"0x{vectors[38]:08x}",
        },
    }


def inspect_image(image: bytes) -> dict[str, Any]:
    vec_info = validate_entry_and_vectors(image)
    raw_tag = image[HEADER_OFFSET : HEADER_OFFSET + 12]
    stored_crc16, embedded_len = struct.unpack_from("<HI", image, HEADER_OFFSET + 0x0C)
    reserved_tail = image[HEADER_OFFSET + 0x12 : HEADER_CODE_RESUME]
    computed_crc16 = compute_header_crc16(image)

    tag_ascii = raw_tag.rstrip(b"\x00").decode("ascii", errors="replace")
    is_clean_ascii = (
        len(raw_tag.rstrip(b"\x00")) >= 4
        and all(0x20 <= b <= 0x7E for b in raw_tag.rstrip(b"\x00"))
    )
    flash_end = APP_FLASH_BASE + len(image)
    return {
        "target": "bet0",
        "chip": "CH32V003",
        "size_bytes": len(image),
        "size_kib": round(len(image) / 1024.0, 2),
        "max_allowed_bytes": MAX_APP_BYTES,
        "flash_start_addr": f"0x{APP_FLASH_BASE:08x}",
        "flash_end_addr": f"0x{flash_end:08x}",
        "guard_bytes_before_cal_0x08003c00": CAL_FLASH_ADDR - flash_end,
        "boot_sector_bytes": BOOT_SECTOR_BYTES,
        "header": {
            "version_tag_ascii": tag_ascii,
            "version_tag_hex": raw_tag.hex(),
            "version_tag_valid_ascii": is_clean_ascii,
            "stored_crc16": f"0x{stored_crc16:04x}",
            "computed_crc16_buypass": f"0x{computed_crc16:04x}",
            "crc16_matches_buypass": stored_crc16 == computed_crc16,
            "embedded_len_bytes": embedded_len,
            "len_matches_file": embedded_len == len(image),
            "reserved_tail_all_zero": reserved_tail == (b"\x00" * 14),
        },
        **vec_info,
    }


def stamp_image(raw_image: bytes, tag: str | None = None) -> bytes:
    validate_entry_and_vectors(raw_image)
    buf = bytearray(raw_image)
    if tag is not None:
        encoded = tag.encode("ascii")
        if not (4 <= len(encoded) <= 12) or not all(0x20 <= b <= 0x7E for b in encoded):
            raise ValueError(f"--tag must be 4..12 printable ASCII chars, got {tag!r}")
        buf[HEADER_OFFSET : HEADER_OFFSET + 12] = encoded.ljust(12, b"\x00")
    else:
        existing = bytes(buf[HEADER_OFFSET : HEADER_OFFSET + 12]).rstrip(b"\x00")
        if len(existing) < 4 or not all(0x20 <= b <= 0x7E for b in existing):
            raise ValueError("image has no valid ASCII tag at +0x200 and --tag was not supplied")

    buf[HEADER_OFFSET + 0x12 : HEADER_CODE_RESUME] = b"\x00" * 14
    struct.pack_into("<I", buf, HEADER_OFFSET + 0x0E, len(buf))
    crc16 = compute_header_crc16(bytes(buf))
    struct.pack_into("<H", buf, HEADER_OFFSET + 0x0C, crc16)
    return bytes(buf)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="k2belt-fw CH32V003 (bet0_023_C03) +0x200 image stamper & inspector"
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_stamp = sub.add_parser("stamp", help="Validate & stamp +0x200 CH32V003 bootloader header")
    p_stamp.add_argument("input_bin", type=Path)
    p_stamp.add_argument("output_bin", type=Path)
    p_stamp.add_argument("--tag", type=str, default=None)

    p_insp = sub.add_parser("inspect", help="Inspect CH32V003 belt tensioner .bin image")
    p_insp.add_argument("image_bin", type=Path)
    p_insp.add_argument("--json", action="store_true")
    p_insp.add_argument("--require-stamped", action="store_true")

    args = parser.parse_args(argv)
    if args.cmd == "stamp":
        stamped = stamp_image(args.input_bin.read_bytes(), tag=args.tag)
        args.output_bin.parent.mkdir(parents=True, exist_ok=True)
        args.output_bin.write_bytes(stamped)
        info = inspect_image(stamped)
        hdr = info["header"]
        print(
            f"Stamped {args.output_bin} ({info['size_bytes']} B / {info['size_kib']:.2f} KiB, "
            f"tag={hdr['version_tag_ascii']!r}, crc16={hdr['stored_crc16']}, "
            f"guard_to_0x08003c00={info['guard_bytes_before_cal_0x08003c00']} B)"
        )
        return 0

    if args.cmd == "inspect":
        info = inspect_image(args.image_bin.read_bytes())
        if args.json:
            print(json.dumps(info, indent=2))
        else:
            hdr = info["header"]
            print(f"Image:       {args.image_bin} ({info['size_bytes']} B / {info['size_kib']:.2f} KiB)")
            print(f"Flash span:  {info['flash_start_addr']} .. {info['flash_end_addr']}")
            print(f"Guard band:  {info['guard_bytes_before_cal_0x08003c00']} B below 0x08003C00")
            print(f"Version tag: {hdr['version_tag_ascii']!r} ({hdr['version_tag_hex']})")
            print(f"Header len:  {hdr['embedded_len_bytes']} B (matches={hdr['len_matches_file']})")
            print(
                f"Header CRC:  stored={hdr['stored_crc16']} buypass={hdr['computed_crc16_buypass']} "
                f"(matches={hdr['crc16_matches_buypass']})"
            )
            print(
                f"Vectors:     JAL={info['entry_jal_target']} "
                f"USART1={info['vectors']['usart1_vec32']} TIM2={info['vectors']['tim2_vec38']}"
            )
        if args.require_stamped and not (
            info["header"]["len_matches_file"]
            and info["header"]["crc16_matches_buypass"]
            and info["header"]["version_tag_valid_ascii"]
            and info["header"]["reserved_tail_all_zero"]
        ):
            return 1
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
