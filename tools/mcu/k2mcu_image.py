#!/usr/bin/env python3
"""k2mcu_image.py — GD32F303 (`mcu` / `nozzle_mcu`) `+0x200` Bootloader Header Stamper,
Inspector & Dry-Run `mcu_util` UART DFU Planner.

Verified against stock Creality F008 OTA images (`mcu0_140_G32-mcu0_022_000.bin` and
`noz0_130_G30-noz0_021_000.bin`) and live `12 KiB` factory bootloaders on K2 Plus:
- Both targets boot from `0x0800_3000` (preserving `12 KiB` factory UART bootloader at
  `0x0800_0000..0x0800_2FFF`) and place a `#pragma pack(1)` 18-byte header at `+0x200`:
    `[0..12]`  ASCII version tag (NUL-padded)
    `[12..14]` LE `u16` `app_crc16` (computed with `[+0x20C..+0x212)` zeroed)
    `[14..18]` LE `u32` `app_len` (exact binary byte length)
    `[18..32]` 14 reserved zero bytes (`+0x212..+0x220`)
- Bootloader CRC-16 algorithms differ by MCU target:
    * `mcu0` (`GD32F303RET6`, `64 KiB` SRAM): `CRC-16/XMODEM` (`poly=0x1021`, `init=0x0000`)
    * `noz0` (`GD32F303CBT6`, `32 KiB` SRAM): `CRC-16/BUYPASS` (`poly=0x8005`, `init=0x0000`)
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Any

APP_FLASH_BASE = 0x0800_3000
MAX_APP_BYTES = 96 * 1024  # Fits GD32F303 zero-wait Bank 0 (`<= 96 KiB`) and CBT6 116 KiB app area
HEADER_OFFSET = 0x200
HEADER_CODE_RESUME = 0x220
SRAM_BASE = 0x2000_0000
TARGET_SPECS: dict[str, dict[str, Any]] = {
    "mcu0": {
        "chip": "GD32F303RET6",
        "crc_algo": "xmodem",
        "crc_poly": 0x1021,
        "sram_bytes": 64 * 1024,
        "max_msp": SRAM_BASE + 64 * 1024,
        "default_baud": 115_200,
        "sector_bytes": 2048,
        "serial_dev": "/dev/ttyS2",
    },
    "noz0": {
        "chip": "GD32F303CBT6",
        "crc_algo": "buypass",
        "crc_poly": 0x8005,
        "sram_bytes": 32 * 1024,
        "max_msp": SRAM_BASE + 32 * 1024,
        "default_baud": 115_200,
        "sector_bytes": 2048,
        "serial_dev": "/dev/ttyS3",
    },
}


def crc16_msb(data: bytes, poly: int) -> int:
    """MSB-first non-reflected CRC-16 (`init=0x0000`, `xorout=0x0000`)."""
    crc = 0x0000
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ poly) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def crc16_xmodem(data: bytes) -> int:
    """CRC-16/XMODEM (`poly=0x1021`) used by `mcu0_*_G32` bootloader."""
    return crc16_msb(data, 0x1021)


def crc16_buypass(data: bytes) -> int:
    """CRC-16/BUYPASS (`poly=0x8005`) used by `noz0_*_G30` bootloader."""
    return crc16_msb(data, 0x8005)


def compute_header_crc16(image: bytes, target: str) -> int:
    """Compute target-specific CRC-16 over image with `[+0x20C..+0x212)` zeroed."""
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(f"image too small ({len(image)} B < {HEADER_CODE_RESUME} B)")
    if target not in TARGET_SPECS:
        raise ValueError(f"unknown target {target!r} (expected 'mcu0' or 'noz0')")
    masked = image[: HEADER_OFFSET + 0x0C] + (b"\x00" * 6) + image[HEADER_OFFSET + 0x12 :]
    return crc16_msb(masked, TARGET_SPECS[target]["crc_poly"])


def infer_target_from_tag(tag: str) -> str | None:
    low = tag.lower()
    if low.startswith(("mcu0", "k2mc")):
        return "mcu0"
    if low.startswith(("noz0", "k2nz")):
        return "noz0"
    return None


def validate_vectors(image: bytes, target: str | None = None) -> dict[str, Any]:
    """Validate Cortex-M4 vector table at `+0x000` (`0x0800_3000`)."""
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(
            f"firmware binary is {len(image)} B (< minimum {HEADER_CODE_RESUME} B header)"
        )
    if len(image) > MAX_APP_BYTES:
        raise ValueError(
            f"firmware binary is {len(image)} B (> {MAX_APP_BYTES} B Bank-0 safety ceiling)"
        )

    words = struct.unpack_from("<64I", image, 0x000)
    msp = words[0]
    max_msp = TARGET_SPECS[target]["max_msp"] if target in TARGET_SPECS else SRAM_BASE + 64 * 1024
    if not (SRAM_BASE < msp <= max_msp) or (msp & 0x7) != 0:
        raise ValueError(
            f"invalid initial MSP 0x{msp:08x} (expected 8-byte aligned within "
            f"(0x{SRAM_BASE:08x}, 0x{max_msp:08x}])"
        )

    flash_end = APP_FLASH_BASE + len(image)
    reset_vec = words[1]
    systick_vec = words[15]
    usart2_vec = words[54]  # Exception 54 = IRQ 38 (USART2)
    for name, vec in (("Reset", reset_vec), ("SysTick", systick_vec), ("USART2", usart2_vec)):
        if (vec & 1) != 1 or not (APP_FLASH_BASE < (vec & ~1) < flash_end):
            raise ValueError(
                f"vector {name} = 0x{vec:08x} is not a valid Thumb address in "
                f"[0x{APP_FLASH_BASE:08x}, 0x{flash_end:08x})"
            )

    for idx, vec in enumerate(words[1:], start=1):
        if vec != 0 and ((vec & 1) != 1 or not (APP_FLASH_BASE < (vec & ~1) < flash_end)):
            raise ValueError(
                f"vector[{idx}] = 0x{vec:08x} outside app Flash or missing Thumb bit"
            )

    return {
        "initial_msp": f"0x{msp:08x}",
        "vectors": {
            "reset_exc1": f"0x{reset_vec:08x}",
            "nmi_exc2": f"0x{words[2]:08x}",
            "hardfault_exc3": f"0x{words[3]:08x}",
            "systick_exc15": f"0x{systick_vec:08x}",
            "usart2_irq38_exc54": f"0x{usart2_vec:08x}",
        },
    }


def inspect_image(image: bytes, target: str | None = None) -> dict[str, Any]:
    """Parse and inspect a GD32F303 `mcu0` or `noz0` `.bin` image."""
    raw_tag = image[HEADER_OFFSET : HEADER_OFFSET + 12]
    tag_ascii = raw_tag.rstrip(b"\x00").decode("ascii", errors="replace")
    stored_crc16, embedded_len = struct.unpack_from("<HI", image, HEADER_OFFSET + 0x0C)
    reserved_tail = image[HEADER_OFFSET + 0x12 : HEADER_CODE_RESUME]

    crc_xmodem = compute_header_crc16(image, "mcu0")
    crc_buypass = compute_header_crc16(image, "noz0")

    inferred = target or infer_target_from_tag(tag_ascii)
    if inferred is None:
        if stored_crc16 == crc_xmodem and stored_crc16 != crc_buypass:
            inferred = "mcu0"
        elif stored_crc16 == crc_buypass and stored_crc16 != crc_xmodem:
            inferred = "noz0"

    vec_info = validate_vectors(image, target=inferred)
    is_clean_ascii = (
        len(raw_tag.rstrip(b"\x00")) >= 4
        and all(0x20 <= b <= 0x7E for b in raw_tag.rstrip(b"\x00"))
    )

    if inferred == "mcu0":
        expected_crc = crc_xmodem
        crc_algo = "CRC-16/XMODEM (0x1021)"
    elif inferred == "noz0":
        expected_crc = crc_buypass
        crc_algo = "CRC-16/BUYPASS (0x8005)"
    else:
        expected_crc = -1
        crc_algo = "unknown"

    flash_end = APP_FLASH_BASE + len(image)
    return {
        "target": inferred or "unknown",
        "chip": TARGET_SPECS[inferred]["chip"] if inferred in TARGET_SPECS else "GD32F303",
        "size_bytes": len(image),
        "size_kib": round(len(image) / 1024.0, 2),
        "max_allowed_bytes": MAX_APP_BYTES,
        "flash_start_addr": f"0x{APP_FLASH_BASE:08x}",
        "flash_end_addr": f"0x{flash_end:08x}",
        "bootloader_preserved_bytes": 12 * 1024,
        "header": {
            "version_tag_ascii": tag_ascii,
            "version_tag_hex": raw_tag.hex(),
            "version_tag_valid_ascii": is_clean_ascii,
            "crc_algorithm": crc_algo,
            "stored_crc16": f"0x{stored_crc16:04x}",
            "computed_crc16_xmodem": f"0x{crc_xmodem:04x}",
            "computed_crc16_buypass": f"0x{crc_buypass:04x}",
            "crc16_matches_target": stored_crc16 == expected_crc,
            "embedded_len_bytes": embedded_len,
            "len_matches_file": embedded_len == len(image),
            "reserved_tail_all_zero": reserved_tail == (b"\x00" * 14),
        },
        **vec_info,
    }


def stamp_image(raw_image: bytes, target: str, tag: str | None = None) -> bytes:
    """Stamp `+0x200` `version_tag`, `+0x20E` `u32` byte length, and target-specific `u16` CRC-16."""
    if target not in TARGET_SPECS:
        raise ValueError(f"unknown target {target!r} (expected 'mcu0' or 'noz0')")
    validate_vectors(raw_image, target=target)
    buf = bytearray(raw_image)

    embedded = (
        bytes(buf[HEADER_OFFSET : HEADER_OFFSET + 12])
        .rstrip(b"\x00")
        .decode("ascii", errors="ignore")
    )
    embedded_target = infer_target_from_tag(embedded)
    if embedded_target is not None and embedded_target != target:
        raise ValueError(
            f"refusing cross-target stamp: binary embeds {embedded!r} ({embedded_target}), "
            f"incompatible with --target={target!r}"
        )

    if tag is not None:
        encoded = tag.encode("ascii")
        if not (4 <= len(encoded) <= 12) or not all(0x20 <= b <= 0x7E for b in encoded):
            raise ValueError(f"--tag must be 4..12 printable ASCII chars, got {tag!r}")
        tag_target = infer_target_from_tag(tag)
        if tag_target is not None and tag_target != target:
            raise ValueError(
                f"refusing cross-target stamp: --tag={tag!r} implies {tag_target}, "
                f"incompatible with --target={target!r}"
            )
        buf[HEADER_OFFSET : HEADER_OFFSET + 12] = encoded.ljust(12, b"\x00")
    else:
        existing = bytes(buf[HEADER_OFFSET : HEADER_OFFSET + 12]).rstrip(b"\x00")
        if len(existing) < 4 or not all(0x20 <= b <= 0x7E for b in existing):
            raise ValueError("image has no valid ASCII tag at +0x200 and --tag was not supplied")

    # Zero reserved tail (`+0x212..+0x220`) and write exact LE `u32` length at `+0x20E`.
    buf[HEADER_OFFSET + 0x12 : HEADER_CODE_RESUME] = b"\x00" * 14
    struct.pack_into("<I", buf, HEADER_OFFSET + 0x0E, len(buf))
    crc16 = compute_header_crc16(bytes(buf), target)
    struct.pack_into("<H", buf, HEADER_OFFSET + 0x0C, crc16)
    return bytes(buf)


def generate_bench_dfu_plan(image: bytes, target: str) -> dict[str, Any]:
    """Generate a dry-run `mcu_util` UART bootloader DFU plan (opens zero serial ports)."""
    info = inspect_image(image, target=target)
    hdr = info["header"]
    if not (hdr["len_matches_file"] and hdr["crc16_matches_target"]):
        raise ValueError(
            f"refusing DFU plan on unstamped/invalid {target} image "
            f"(len_ok={hdr['len_matches_file']}, crc_ok={hdr['crc16_matches_target']})"
        )
    spec = TARGET_SPECS[target]
    sector = spec["sector_bytes"]
    chunks = (len(image) + sector - 1) // sector
    len_le = struct.pack("<I", len(image))
    len_chk = (~sum(len_le)) & 0xFF
    return {
        "mode": "dry_run_plan_only",
        "target": target,
        "chip": spec["chip"],
        "serial_dev": spec["serial_dev"],
        "boot_baud": spec["default_baud"],
        "app_baud": 230_400,
        "sector_bytes": sector,
        "total_chunks": chunks,
        "version_tag": hdr["version_tag_ascii"],
        "image_bytes": len(image),
        "crc_algorithm": hdr["crc_algorithm"],
        "stored_crc16": hdr["stored_crc16"],
        "protocol_sequence": {
            "1_enter_bootloader": "Send Klipper reset command at 230400 baud (or power-cycle), switch port to 115200 8N1",
            "2_sync": "Send 0x75 (retry <= 60x at 50 ms) -> expect 0x75",
            "3_get_version": "Send 0x00 0xFF -> expect 25-byte ASCII version + ~sum",
            "4_get_sector_size": "Send 0x03 0xFC -> expect 0x02 0xFD (2048 B)",
            "5_update_request": "Send 0x01 0xFE -> expect 0x75",
            "6_send_length": f"Send {(len_le + bytes([len_chk])).hex()} -> expect 0x75 (erases >= {len(image)} B from 0x08003000)",
            "7_stream_chunks": f"Send {chunks} chunks (<= {sector} B each + 1-byte ~sum) -> expect 0x75 per chunk",
            "8_start_app": "Send 0x02 0xFD -> expect 0x75; bootloader validates header CRC-16 and jumps to 0x08003000",
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="k2mcu-fw GD32F303 (mcu0 / noz0) +0x200 image stamper, inspector & dry-run DFU planner"
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_stamp = sub.add_parser("stamp", help="Validate & stamp +0x200 GD32F303 bootloader header")
    p_stamp.add_argument("input_bin", type=Path)
    p_stamp.add_argument("output_bin", type=Path)
    p_stamp.add_argument("--target", choices=("mcu0", "noz0"), required=True)
    p_stamp.add_argument("--tag", type=str, default=None)

    p_insp = sub.add_parser("inspect", help="Inspect GD32F303 .bin header & Cortex-M4 vectors")
    p_insp.add_argument("image_bin", type=Path)
    p_insp.add_argument("--expected-target", choices=("mcu0", "noz0"), default=None)
    p_insp.add_argument("--require-stamped", action="store_true")
    p_insp.add_argument("--json", action="store_true")

    p_dfu = sub.add_parser("bench-dfu-plan", help="Generate dry-run mcu_util UART DFU plan")
    p_dfu.add_argument("image_bin", type=Path)
    p_dfu.add_argument("--target", choices=("mcu0", "noz0"), required=True)
    p_dfu.add_argument("--json", action="store_true")

    args = parser.parse_args(argv)

    if args.cmd == "stamp":
        raw = args.input_bin.read_bytes()
        stamped = stamp_image(raw, target=args.target, tag=args.tag)
        args.output_bin.parent.mkdir(parents=True, exist_ok=True)
        args.output_bin.write_bytes(stamped)
        info = inspect_image(stamped, target=args.target)
        hdr = info["header"]
        print(
            f"Stamped {args.output_bin} ({info['target']} / {info['chip']}, "
            f"{info['size_bytes']} B / {info['size_kib']:.2f} KiB, "
            f"tag={hdr['version_tag_ascii']!r}, {hdr['crc_algorithm']}={hdr['stored_crc16']})"
        )
        return 0

    if args.cmd == "inspect":
        data = args.image_bin.read_bytes()
        info = inspect_image(data, target=args.expected_target)
        if args.json:
            print(json.dumps(info, indent=2))
        else:
            hdr = info["header"]
            print(
                f"Image:       {args.image_bin} ({info['size_bytes']} B / {info['size_kib']:.2f} KiB)"
            )
            print(f"Target/Chip: {info['target']} / {info['chip']}")
            print(f"Flash span:  {info['flash_start_addr']} .. {info['flash_end_addr']}")
            print(f"Initial MSP: {info['initial_msp']}")
            print(
                f"Vectors:     Reset={info['vectors']['reset_exc1']} "
                f"SysTick={info['vectors']['systick_exc15']} "
                f"USART2={info['vectors']['usart2_irq38_exc54']}"
            )
            print(f"Version tag: {hdr['version_tag_ascii']!r} ({hdr['version_tag_hex']})")
            print(
                f"Header len:  {hdr['embedded_len_bytes']} B (matches_file={hdr['len_matches_file']})"
            )
            print(
                f"Header CRC:  stored={hdr['stored_crc16']} [{hdr['crc_algorithm']}] "
                f"(xmodem={hdr['computed_crc16_xmodem']}, buypass={hdr['computed_crc16_buypass']}, "
                f"matches={hdr['crc16_matches_target']})"
            )
        if args.expected_target is not None and info["target"] != args.expected_target:
            return 1
        if args.require_stamped and not (
            info["header"]["len_matches_file"]
            and info["header"]["crc16_matches_target"]
            and info["header"]["version_tag_valid_ascii"]
            and info["header"]["reserved_tail_all_zero"]
        ):
            return 1
        return 0

    if args.cmd == "bench-dfu-plan":
        data = args.image_bin.read_bytes()
        plan = generate_bench_dfu_plan(data, target=args.target)
        if args.json:
            print(json.dumps(plan, indent=2))
        else:
            print(
                f"MCU DFU Dry-Run Plan ({plan['target']} / {plan['chip']}): "
                f"{plan['serial_dev']} @ {plan['boot_baud']} baud, tag={plan['version_tag']!r}, "
                f"{plan['image_bytes']} B ({plan['total_chunks']}x{plan['sector_bytes']} B), "
                f"{plan['crc_algorithm']}={plan['stored_crc16']}"
            )
            for k, v in plan["protocol_sequence"].items():
                print(f"  {k}: {v}")
        return 0

    return 1


if __name__ == "__main__":
    sys.exit(main())
