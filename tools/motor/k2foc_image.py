#!/usr/bin/env python3
"""k2foc_image.py — CH32V303CBT6 C30 `+0x200` Bootloader Header Stamper, Inspector & Dry-Run DFU Planner.

Bootloader `+0x200` header checksum verified across all 26 stock Creality OTA `.bin` images and
disassembled `/usr/bin/mcu_util` + `/usr/bin/mcu_util_485`:
- `app_crc16` (`+0x20C..+0x20E`, LE `u16`) is MSB-first `CRC-16/BUYPASS` (`poly=0x8005`,
  `init=0x0000`, non-reflected, `xorout=0x0000`) over the full `.bin` image with all 6 bytes
  `[0x20C..0x212)` (`app_crc16` + `app_len`) zeroed.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Any

APP_ICODE_BASE = 0x0000_3000
APP_FLASH_BASE = 0x0800_3000
MAX_APP_BYTES = 120 * 1024  # 0x0001_E000 -> ends <= 0x0802_1000
FACTORY_IDENTITY_ADDR = 0x0802_2B00
FACTORY_CAL_PARAM_ADDR = 0x0802_2C00

HEADER_OFFSET = 0x200
HEADER_CODE_RESUME = 0x220
VECTOR_TABLE_OFFSET = 0x038
VECTOR_TABLE_ENTRIES = 114

FRAME_HEAD = 0xF7
ADDR_BOOT_MOTOR_DEFAULT = 0xFD
FUNC_ENTER_BOOTLOADER = 0x0B
FUNC_BOOT_ASSIGN_ADDR = 0xA0
FUNC_BOOT_GET_UID = 0xA1
FUNC_BOOT_IAP = 0xF0

# Bootloader IAP (`0xF0` on RS485 `mcu_util_485`, or complemented `cmd, ~cmd` on `mcu_util` UART):
IAP_SUB_GET_VERSION = 0x00
IAP_SUB_UPDATE_REQUEST = 0x01
IAP_SUB_START_APP = 0x02
IAP_SUB_GET_SECTOR_SIZE = 0x03
# Note: `0x06` (`erase_private_flash`) is CFS-only (`dev_type in {1, 10}`) and NEVER sent to motors!


def crc8_maxim07(data: bytes) -> int:
    """Non-reflected CRC-8 (`poly=0x07`, `init=0x00`) over `[LEN .. payload_end]`."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_rs485_frame(addr: int, payload: bytes) -> bytes:
    """Encode `[0xF7, addr, len, payload..., crc8]` (`len = len(payload) + 1`)."""
    if not (0 <= addr <= 0xFF):
        raise ValueError(f"invalid RS485 address: {addr:#x}")
    if not (2 <= len(payload) <= 99):
        raise ValueError(f"invalid RS485 payload length {len(payload)}")
    length_byte = len(payload) + 1
    body = bytes([length_byte]) + payload
    crc = crc8_maxim07(body)
    return bytes([FRAME_HEAD, addr]) + body + bytes([crc])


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
    """Compute CRC-16/BUYPASS over image with `[+0x20C..+0x212)` (`crc16` + `app_len`) zeroed."""
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(f"image too small ({len(image)} B < {HEADER_CODE_RESUME} B)")
    masked = image[: HEADER_OFFSET + 0x0C] + (b"\x00" * 6) + image[HEADER_OFFSET + 0x12 :]
    return crc16_buypass(masked)


def decode_jal_target(inst: int, pc: int) -> int:
    """Decode RISC-V `J`-type (`JAL`) target address from 32-bit instruction word."""
    imm20 = (inst >> 31) & 0x1
    imm10_1 = (inst >> 21) & 0x3FF
    imm11 = (inst >> 20) & 0x1
    imm19_12 = (inst >> 12) & 0xFF
    imm = (imm20 << 20) | (imm19_12 << 12) | (imm11 << 11) | (imm10_1 << 1)
    if imm & (1 << 20):
        imm -= 1 << 21
    return (pc + imm) & 0xFFFF_FFFF


def validate_entry_and_vectors(image: bytes) -> dict[str, Any]:
    """Validate `+0x000..+0x200` QingKe V4F startup block and Mode-3 vector table."""
    if len(image) < HEADER_CODE_RESUME:
        raise ValueError(
            f"firmware binary is {len(image)} B (< minimum {HEADER_CODE_RESUME} B startup + header)"
        )
    if len(image) > MAX_APP_BYTES:
        raise ValueError(
            f"firmware binary is {len(image)} B (> {MAX_APP_BYTES} B safety cap protecting 0x08022B00/0x08022C00)"
        )

    w0 = struct.unpack_from("<I", image, 0x000)[0]
    if (w0 & 0x7F) != 0x6F:
        raise ValueError(f"+0x000 must be 32-bit RISC-V JAL opcode (0x6f), got {w0:#010x}")

    nop_words = struct.unpack_from("<12I", image, 0x004)
    ebreak_word = struct.unpack_from("<I", image, 0x034)[0]
    strict_entry_nops = all(w == 0x0000_0013 for w in nop_words) and ebreak_word == 0x0010_0073

    vectors = list(struct.unpack_from(f"<{VECTOR_TABLE_ENTRIES}I", image, VECTOR_TABLE_OFFSET))
    # Determine whether vectors are linked on zero-wait I-Code (`0x0000_3000`) or Flash (`0x0800_3000`).
    non_zero = [v for v in vectors[1:] if v != 0]
    if not non_zero:
        raise ValueError("Mode-3 vector table at +0x038 contains zero active handlers")

    uses_flash_alias = all(
        APP_FLASH_BASE <= v < APP_FLASH_BASE + len(image) for v in non_zero
    )
    uses_icode_alias = all(
        APP_ICODE_BASE <= v < APP_ICODE_BASE + len(image) for v in non_zero
    )
    if not (uses_flash_alias or uses_icode_alias):
        bad = [hex(v) for v in non_zero if not (APP_ICODE_BASE <= v < APP_ICODE_BASE + len(image))]
        raise ValueError(f"out-of-range Mode-3 vector addresses: {bad[:6]}")

    code_base = APP_FLASH_BASE if uses_flash_alias else APP_ICODE_BASE
    entry_target = decode_jal_target(w0, code_base)
    if not (code_base <= entry_target < code_base + len(image)):
        raise ValueError(
            f"+0x000 JAL target {entry_target:#010x} outside [{code_base:#010x}, {code_base + len(image):#010x})"
        )

    return {
        "code_base": f"0x{code_base:08x}",
        "entry_jal_target": f"0x{entry_target:08x}",
        "strict_12nop_ebreak_entry": strict_entry_nops,
        "vectors": {
            "nmi_vec2": f"0x{vectors[2]:08x}",
            "hardfault_vec3": f"0x{vectors[3]:08x}",
            "ecall_m_vec5": f"0x{vectors[5]:08x}",
            "systick_vec12": f"0x{vectors[12]:08x}",
            "sw_irq_vec14": f"0x{vectors[14]:08x}",
            "exti9_5_vec39": f"0x{vectors[39]:08x}",
            "tim1_up_vec41": f"0x{vectors[41]:08x}",
            "tim3_vec45": f"0x{vectors[45]:08x}",
        },
    }


def inspect_image(image: bytes) -> dict[str, Any]:
    """Parse and verify a CH32V303 C30 `.bin` firmware image."""
    vec_info = validate_entry_and_vectors(image)
    raw_tag = image[HEADER_OFFSET : HEADER_OFFSET + 12]
    stored_crc16, embedded_len = struct.unpack_from("<HI", image, HEADER_OFFSET + 0x0C)
    reserved_tail = image[HEADER_OFFSET + 0x12 : HEADER_CODE_RESUME]
    computed_crc16 = compute_header_crc16(image)

    tag_ascii = raw_tag.rstrip(b"\x00").decode("ascii", errors="replace")
    is_clean_ascii = all(0x20 <= b <= 0x7E for b in raw_tag.rstrip(b"\x00")) and len(
        raw_tag.rstrip(b"\x00")
    ) >= 4

    flash_end = APP_FLASH_BASE + len(image)
    return {
        "size_bytes": len(image),
        "size_kib": round(len(image) / 1024.0, 2),
        "max_allowed_bytes": MAX_APP_BYTES,
        "flash_start_addr": f"0x{APP_FLASH_BASE:08x}",
        "flash_end_addr": f"0x{flash_end:08x}",
        "guard_bytes_before_identity_0x08022b00": FACTORY_IDENTITY_ADDR - flash_end,
        "guard_bytes_before_cal_0x08022c00": FACTORY_CAL_PARAM_ADDR - flash_end,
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
    """Stamp `+0x200` `version_tag`, `+0x20E` `u32` byte length, and `+0x20C` `u16` CRC-16/BUYPASS."""
    validate_entry_and_vectors(raw_image)
    buf = bytearray(raw_image)

    if tag is not None:
        encoded = tag.encode("ascii")
        if not (1 <= len(encoded) <= 12) or not all(0x20 <= b <= 0x7E for b in encoded):
            raise ValueError(f"--tag must be 1..12 printable ASCII chars, got {tag!r}")
        # Prevent accidental 022 (`20 mOhm`) <-> 023 (`50 mOhm`) cross-stamping!
        embedded = bytes(buf[HEADER_OFFSET : HEADER_OFFSET + 12]).rstrip(b"\x00").decode(
            "ascii", errors="ignore"
        )
        if ("022" in embedded and "023" in tag) or ("023" in embedded and "022" in tag):
            raise ValueError(
                f"refusing cross-variant stamp: binary embeds {embedded!r} at +0x200, incompatible with --tag={tag!r}"
            )
        if (b"k2foc_03_022" in raw_image and "023" in tag) or (
            b"k2foc_03_023" in raw_image and "022" in tag
        ):
            raise ValueError(
                f"refusing cross-variant stamp: .rodata variant marker mismatches --tag={tag!r}"
            )
        buf[HEADER_OFFSET : HEADER_OFFSET + 12] = encoded.ljust(12, b"\x00")
    else:
        existing = bytes(buf[HEADER_OFFSET : HEADER_OFFSET + 12]).rstrip(b"\x00")
        if not existing or not all(0x20 <= b <= 0x7E for b in existing):
            raise ValueError("image has no valid ASCII tag at +0x200 and --tag was not supplied")

    # Zero reserved tail (`+0x212..+0x220`) and stamp exact `u32` LE byte length at `+0x20E`
    buf[HEADER_OFFSET + 0x12 : HEADER_CODE_RESUME] = b"\x00" * 14
    struct.pack_into("<I", buf, HEADER_OFFSET + 0x0E, len(buf))
    crc16 = compute_header_crc16(bytes(buf))
    struct.pack_into("<H", buf, HEADER_OFFSET + 0x0C, crc16)
    return bytes(buf)


def generate_bench_dfu_plan(
    image: bytes,
    addr: int,
    chunk_size: int = 64,
    dfu_addr: int = 0x85,
) -> dict[str, Any]:
    """Build a dry-run RS485 `0xF7` (`mcu_util_485`) bootloader IAP frame plan (zero live ports opened)."""
    if not (0x81 <= addr <= 0x8F):
        raise ValueError(f"motor RS485 address must be in 0x81..=0x8F, got {addr:#x}")
    if not (0x81 <= dfu_addr <= 0x8F):
        raise ValueError(f"DFU temporary RS485 address must be in 0x81..=0x8F, got {dfu_addr:#x}")
    if not (16 <= chunk_size <= 64):
        raise ValueError(f"chunk_size must be in 16..=64 bytes for DMA safety, got {chunk_size}")

    info = inspect_image(image)
    if not (info["header"]["len_matches_file"] and info["header"]["crc16_matches_buypass"]):
        raise ValueError(
            f"refusing DFU plan on unstamped/invalid image "
            f"(embedded_len={info['header']['embedded_len_bytes']}, actual={len(image)}, "
            f"crc_ok={info['header']['crc16_matches_buypass']})"
        )

    # Verified `mcu_util_485` RS485 bootloader sequence:
    # 1. Runtime `0x0B` (`[0x00, 0x0B, 0x00]`) -> `0x2000_1EC0 = 0x8567` + `IWDG` reset
    # 2. Bootloader listens at `0xFD`: `0xA1` `[0xFD, 0xFD]` -> `12 B` chip UID; `0xA0` `[dfu_addr, uid[0..12]]`
    # 3. `0xF0` at `dfu_addr`: `[0x00]` version, `[0x03]` sector size, `[0x01]` update req -> `'u'`,
    #    raw `u32 LE len` (no sub-byte!) -> `'u'`, raw `<chunk_bytes>` (no sub-byte!) -> `0x75`/`0x20`,
    #    `[0x02]` start_app -> `'u'`. (`0x06` private flash erase is NEVER issued for motor `dev_type == 2`.)
    enter_boot_frame = build_rs485_frame(addr, bytes([0x00, FUNC_ENTER_BOOTLOADER, 0x00]))
    get_uid_frame = build_rs485_frame(
        ADDR_BOOT_MOTOR_DEFAULT,
        bytes([0x00, FUNC_BOOT_GET_UID, ADDR_BOOT_MOTOR_DEFAULT, ADDR_BOOT_MOTOR_DEFAULT]),
    )
    assign_addr_example = build_rs485_frame(
        ADDR_BOOT_MOTOR_DEFAULT,
        bytes([0x00, FUNC_BOOT_ASSIGN_ADDR, dfu_addr]) + (b"\x00" * 12),
    )
    get_version_frame = build_rs485_frame(dfu_addr, bytes([0x00, FUNC_BOOT_IAP, IAP_SUB_GET_VERSION]))
    get_sector_frame = build_rs485_frame(
        dfu_addr, bytes([0x00, FUNC_BOOT_IAP, IAP_SUB_GET_SECTOR_SIZE])
    )
    update_req_frame = build_rs485_frame(
        dfu_addr, bytes([0x00, FUNC_BOOT_IAP, IAP_SUB_UPDATE_REQUEST])
    )
    app_len_frame = build_rs485_frame(
        dfu_addr, bytes([0x00, FUNC_BOOT_IAP]) + struct.pack("<I", len(image))
    )

    data_chunks = []
    for seq, off in enumerate(range(0, len(image), chunk_size)):
        piece = image[off : off + chunk_size]
        frame = build_rs485_frame(dfu_addr, bytes([0x00, FUNC_BOOT_IAP]) + piece)
        data_chunks.append((seq, off, len(piece), frame.hex()))

    start_app_frame = build_rs485_frame(dfu_addr, bytes([0x00, FUNC_BOOT_IAP, IAP_SUB_START_APP]))
    tag_str = info["header"]["version_tag_ascii"]
    is_022 = "022" in tag_str
    transport_mode = (
        "mcu_util_115200_via_nozzle_mcu_0x04fb_transparent"
        if is_022
        else "mcu_util_485_230400_rs485_0xfd"
    )

    return {
        "mode": "dry_run_bench_only",
        "transport": transport_mode,
        "target_rs485_addr": f"0x{addr:02x}",
        "bootloader_default_addr": f"0x{ADDR_BOOT_MOTOR_DEFAULT:02x}",
        "assigned_dfu_addr": f"0x{dfu_addr:02x}",
        "version_tag": tag_str,
        "image_bytes": len(image),
        "image_crc16_buypass": info["header"]["stored_crc16"],
        "chunk_payload_bytes": chunk_size,
        "total_data_frames": len(data_chunks),
        "preserves_factory_0x08022b00_and_0x08022c00": True,
        "extruder_022_note": (
            "Extruder 022 uses mcu_util 115200 8N1 point-to-point UART bridged via nozzle_mcu "
            "bootloader transparent mode (0x04FB .. 1024B sectors + ~sum .. 0x02FD .. 0x05FA)."
        ),
        "safety_checklist": [
            "1. Detach motor + C30 backpack from printer gantry/extruder mechanics (or verify unloaded safe gate).",
            "2. Power bench RS485 harness from a 24.0 V bench PSU current-limited to <= 0.50 A.",
            "3. Back up factory 0x0802_2B00..0x0802_3000 via SWD (wlink) or complete 0x06/0x12 RS485 param dump first.",
            "4. Verify PB5 ~EN hardware cutoff, 0x0F version tag, and 0x08 telemetry before raising current limit.",
        ],
        "frames": {
            "1_enter_bootloader_0x0b": enter_boot_frame.hex(),
            "2_boot_get_uid_0xfd_0xa1": get_uid_frame.hex(),
            "3_boot_assign_addr_0xfd_0xa0_template": assign_addr_example.hex(),
            "4_iap_get_version_0xf0_0x00": get_version_frame.hex(),
            "5_iap_get_sector_size_0xf0_0x03": get_sector_frame.hex(),
            "6_iap_update_request_0xf0_0x01": update_req_frame.hex(),
            "7_iap_send_raw_app_len_0xf0": app_len_frame.hex(),
            "8_iap_first_data_chunk_0xf0": data_chunks[0][3] if data_chunks else "",
            "8_iap_last_data_chunk_0xf0": data_chunks[-1][3] if data_chunks else "",
            "9_iap_start_app_0xf0_0x02": start_app_frame.hex(),
        },
    }


def _parse_int(raw: str) -> int:
    return int(raw, 0)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="k2foc-fw CH32V303CBT6 C30 image stamper, inspector & dry-run bench DFU planner"
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_stamp = sub.add_parser("stamp", help="Validate & stamp +0x200 packed image header")
    p_stamp.add_argument("input_bin", type=Path)
    p_stamp.add_argument("output_bin", type=Path)
    p_stamp.add_argument(
        "--tag",
        type=str,
        default=None,
        help="Optional 1..12 char ASCII version tag override (e.g. k2foc_03_023)",
    )

    p_insp = sub.add_parser("inspect", help="Inspect CH32V303 C30 .bin header & Mode-3 vectors")
    p_insp.add_argument("image_bin", type=Path)
    p_insp.add_argument("--json", action="store_true", help="Emit machine-readable JSON")
    p_insp.add_argument(
        "--require-stamped",
        action="store_true",
        help="Exit non-zero if embedded length or CRC-16/BUYPASS does not match",
    )
    p_insp.add_argument(
        "--expected-variant",
        choices=("022", "023"),
        default=None,
        help="Require header version tag to match 022 (20 mOhm extruder) or 023 (50 mOhm axis)",
    )

    p_dfu = sub.add_parser(
        "bench-dfu-plan",
        help="Generate dry-run RS485 0xF7 bootloader DFU packet plan for detached bench bring-up",
    )
    p_dfu.add_argument("image_bin", type=Path)
    p_dfu.add_argument("--addr", type=_parse_int, default=0x81, help="Motor RS485 address (default 0x81)")
    p_dfu.add_argument("--chunk-size", type=int, default=48, help="Bytes per 0xF0 data frame (16..64)")
    p_dfu.add_argument("--json", action="store_true", help="Emit JSON plan")
    p_dfu.add_argument(
        "--expected-variant",
        choices=("022", "023"),
        default=None,
        help="Require header version tag to match 022 (20 mOhm extruder) or 023 (50 mOhm axis)",
    )

    args = parser.parse_args(argv)

    if args.cmd == "stamp":
        raw = args.input_bin.read_bytes()
        stamped = stamp_image(raw, tag=args.tag)
        args.output_bin.parent.mkdir(parents=True, exist_ok=True)
        args.output_bin.write_bytes(stamped)
        info = inspect_image(stamped)
        hdr = info["header"]
        print(
            f"Stamped {args.output_bin} ({info['size_bytes']} B / {info['size_kib']:.2f} KiB, "
            f"tag={hdr['version_tag_ascii']!r}, crc16={hdr['stored_crc16']}, "
            f"guard_to_cal={info['guard_bytes_before_cal_0x08022c00']} B)"
        )
        return 0

    if args.cmd == "inspect":
        data = args.image_bin.read_bytes()
        info = inspect_image(data)
        if args.json:
            print(json.dumps(info, indent=2))
        else:
            hdr = info["header"]
            print(f"Image:       {args.image_bin} ({info['size_bytes']} B / {info['size_kib']:.2f} KiB)")
            print(f"Flash span:  {info['flash_start_addr']} .. {info['flash_end_addr']}")
            print(
                f"Guard band:  {info['guard_bytes_before_identity_0x08022b00']} B below 0x08022B00, "
                f"{info['guard_bytes_before_cal_0x08022c00']} B below 0x08022C00"
            )
            print(f"Version tag: {hdr['version_tag_ascii']!r} ({hdr['version_tag_hex']})")
            print(
                f"Header len:  {hdr['embedded_len_bytes']} B (matches_file={hdr['len_matches_file']})"
            )
            print(
                f"Header CRC:  stored={hdr['stored_crc16']} buypass={hdr['computed_crc16_buypass']} "
                f"(matches={hdr['crc16_matches_buypass']})"
            )
            print(f"Entry JAL:   {info['entry_jal_target']} (12xNOP+EBREAK={info['strict_12nop_ebreak_entry']})")
            print(f"TIM1_UP ISR: {info['vectors']['tim1_up_vec41']} | EXTI9_5 ISR: {info['vectors']['exti9_5_vec39']}")
        if args.expected_variant is not None and args.expected_variant not in info["header"]["version_tag_ascii"]:
            return 1
        if args.require_stamped and not (
            info["header"]["len_matches_file"]
            and info["header"]["crc16_matches_buypass"]
            and info["header"]["version_tag_valid_ascii"]
        ):
            return 1
        return 0

    if args.cmd == "bench-dfu-plan":
        data = args.image_bin.read_bytes()
        plan = generate_bench_dfu_plan(data, addr=args.addr, chunk_size=args.chunk_size)
        if args.expected_variant is not None and args.expected_variant not in plan["version_tag"]:
            return 1
        if args.json:
            print(json.dumps(plan, indent=2))
        else:
            print(
                f"Bench DFU Dry-Run Plan: addr={plan['target_rs485_addr']}->dfu={plan['assigned_dfu_addr']} "
                f"tag={plan['version_tag']!r} bytes={plan['image_bytes']} "
                f"chunks={plan['total_data_frames']}x{plan['chunk_payload_bytes']}B "
                f"crc16={plan['image_crc16_buypass']}"
            )
            for item in plan["safety_checklist"]:
                print(f"  {item}")
            for k, v in plan["frames"].items():
                print(f"  {k}: {v}")
        return 0

    return 1


if __name__ == "__main__":
    sys.exit(main())
