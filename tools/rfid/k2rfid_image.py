#!/usr/bin/env python3
"""k2rfid_image.py — GigaDevice GD32E230 (`rfd0_010_G21`) `+0x200` Bootloader Header Stamper
& Inspector for Creality K2 Plus side-spool RFID reader (`0x11`).
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Any

APP_FLASH_BASE = 0x0800_3000
MAX_APP_BYTES = 48 * 1024  # Conservative ceiling inside 64 KiB GD32E230 Flash (12 KiB boot + 52 KiB app)
SRAM_BASE = 0x2000_0000
MAX_MSP = SRAM_BASE + 8 * 1024  # 8 KiB SRAM (0x2000_2000)
HEADER_OFFSET = 0x200
HEADER_CODE_RESUME = 0x220
BOOT_SECTOR_BYTES = 128  # Live-verified 0xF0 0x03 -> 0xE0 (-32 => 128 B)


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


def compute_header_crc16(image: bytes) -> int:
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(f"image too small ({len(image)} B < {HEADER_CODE_RESUME} B)")
    masked = image[: HEADER_OFFSET + 0x0C] + (b"\x00" * 6) + image[HEADER_OFFSET + 0x12 :]
    return crc16_buypass(masked)


def validate_vectors(image: bytes) -> dict[str, Any]:
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(f"firmware binary is {len(image)} B (< {HEADER_CODE_RESUME} B)")
    if len(image) > MAX_APP_BYTES:
        raise ValueError(f"firmware binary is {len(image)} B (> {MAX_APP_BYTES} B ceiling)")

    words = struct.unpack_from("<48I", image, 0x000)
    msp = words[0]
    if not (SRAM_BASE < msp <= MAX_MSP) or (msp & 0x7) != 0:
        raise ValueError(
            f"invalid initial MSP 0x{msp:08x} (expected 8-byte aligned in (0x{SRAM_BASE:08x}, 0x{MAX_MSP:08x}])"
        )

    flash_end = APP_FLASH_BASE + len(image)
    for name, vec in (
        ("Reset", words[1]),
        ("HardFault", words[3]),
        ("SysTick", words[15]),
        ("TIMER5", words[33]),
        ("USART0", words[43]),
    ):
        if (vec & 1) != 1 or not (APP_FLASH_BASE < (vec & ~1) < flash_end):
            raise ValueError(f"vector {name} = 0x{vec:08x} invalid Thumb target")

    for idx, vec in enumerate(words[1:], start=1):
        if vec != 0 and ((vec & 1) != 1 or not (APP_FLASH_BASE < (vec & ~1) < flash_end)):
            raise ValueError(f"vector[{idx}] = 0x{vec:08x} outside app Flash or missing Thumb bit")

    return {
        "initial_msp": f"0x{msp:08x}",
        "vectors": {
            "reset_exc1": f"0x{words[1]:08x}",
            "hardfault_exc3": f"0x{words[3]:08x}",
            "systick_exc15": f"0x{words[15]:08x}",
            "timer5_irq17_exc33": f"0x{words[33]:08x}",
            "usart0_irq27_exc43": f"0x{words[43]:08x}",
        },
    }


def inspect_image(image: bytes) -> dict[str, Any]:
    vec_info = validate_vectors(image)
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
        "target": "rfd0",
        "chip": "GD32E230",
        "size_bytes": len(image),
        "size_kib": round(len(image) / 1024.0, 2),
        "max_allowed_bytes": MAX_APP_BYTES,
        "flash_start_addr": f"0x{APP_FLASH_BASE:08x}",
        "flash_end_addr": f"0x{flash_end:08x}",
        "bootloader_preserved_bytes": 12 * 1024,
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
    validate_vectors(raw_image)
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
        description="k2rfid-fw GD32E230 (rfd0_010_G21) +0x200 image stamper & inspector"
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_stamp = sub.add_parser("stamp", help="Validate & stamp +0x200 GD32E230 bootloader header")
    p_stamp.add_argument("input_bin", type=Path)
    p_stamp.add_argument("output_bin", type=Path)
    p_stamp.add_argument("--tag", type=str, default=None)

    p_insp = sub.add_parser("inspect", help="Inspect GD32E230 RFID reader .bin image")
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
            f"tag={hdr['version_tag_ascii']!r}, crc16={hdr['stored_crc16']})"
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
            print(f"Initial MSP: {info['initial_msp']}")
            print(
                f"Vectors:     Reset={info['vectors']['reset_exc1']} "
                f"TIMER5={info['vectors']['timer5_irq17_exc33']} "
                f"USART0={info['vectors']['usart0_irq27_exc43']}"
            )
            print(f"Version tag: {hdr['version_tag_ascii']!r} ({hdr['version_tag_hex']})")
            print(f"Header len:  {hdr['embedded_len_bytes']} B (matches={hdr['len_matches_file']})")
            print(
                f"Header CRC:  stored={hdr['stored_crc16']} buypass={hdr['computed_crc16_buypass']} "
                f"(matches={hdr['crc16_matches_buypass']})"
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
