#!/usr/bin/env python3
"""Pack an ARM zImage (with appended DTB) into a stock-compatible Android bootimg v2.

Matches the exact Creality K2 Plus (Allwinner T113-i / U-Boot 2018.07) bootA/bootB
Android boot image v2 header geometry verified from stock 1.1.8.0:
  - magic = b"ANDROID!"
  - header_version = 2, header_size = 1660, page_size = 2048
  - kernel_addr  = 0x40008000
  - ramdisk_addr = 0x41000000 (size 0)
  - second_addr  = 0x40f00000 (size 0)
  - tags_addr    = 0x40000100
  - dtb_addr     = 0x41187a00
  - name         = "sun8i_arm"
  - enforces <= 16 MiB (bootA / bootB partition capacity)
"""

import argparse
import hashlib
import struct
import sys
from pathlib import Path

BOOT_MAGIC = b"ANDROID!"
PAGE_SIZE = 2048
HEADER_VERSION = 2
HEADER_SIZE_V2 = 1660

DEFAULT_KERNEL_ADDR = 0x40008000
DEFAULT_RAMDISK_ADDR = 0x41000000
DEFAULT_SECOND_ADDR = 0x40F00000
DEFAULT_TAGS_ADDR = 0x40000100
DEFAULT_DTB_ADDR = 0x41187A00
DEFAULT_BOARD_NAME = "sun8i_arm"

MAX_BOOT_PARTITION_BYTES = 16 * 1024 * 1024  # 16 MiB (bootA / bootB)


def align_up(n: int, page: int = PAGE_SIZE) -> int:
    return ((n + page - 1) // page) * page


def pad_page(data: bytes, page: int = PAGE_SIZE) -> bytes:
    rem = len(data) % page
    return data if rem == 0 else data + (b"\x00" * (page - rem))


def build_android_bootimg_v2(
    kernel_bytes: bytes,
    dtb_bytes: bytes = b"",
    ramdisk_bytes: bytes = b"",
    cmdline: str = "",
    board_name: str = DEFAULT_BOARD_NAME,
    kernel_addr: int = DEFAULT_KERNEL_ADDR,
    ramdisk_addr: int = DEFAULT_RAMDISK_ADDR,
    second_addr: int = DEFAULT_SECOND_ADDR,
    tags_addr: int = DEFAULT_TAGS_ADDR,
    dtb_addr: int = DEFAULT_DTB_ADDR,
) -> bytes:
    """Build a valid Android boot image v2 byte buffer."""
    name_b = board_name.encode("ascii")
    if len(name_b) >= 16:
        raise ValueError(f"board_name too long (>=16 bytes): {board_name!r}")

    cmd_b = cmdline.encode("ascii")
    if len(cmd_b) > 512 + 1024:
        raise ValueError(f"cmdline too long ({len(cmd_b)} > 1536 bytes)")
    cmd_head = cmd_b[:512]
    cmd_extra = cmd_b[512:]

    # Standard Android bootimg v2 SHA-1 id digest
    sha = hashlib.sha1()
    sha.update(kernel_bytes)
    sha.update(struct.pack("<I", len(kernel_bytes)))
    sha.update(ramdisk_bytes)
    sha.update(struct.pack("<I", len(ramdisk_bytes)))
    sha.update(b"")
    sha.update(struct.pack("<I", 0))  # second_size
    sha.update(b"")
    sha.update(struct.pack("<I", 0))  # recovery_dtbo_size
    sha.update(dtb_bytes)
    sha.update(struct.pack("<I", len(dtb_bytes)))
    id_digest = sha.digest() + b"\x00" * 12  # 32 bytes

    hdr = bytearray(PAGE_SIZE)
    struct.pack_into(
        "<8s10I16s512s32s1024sIQIIQ",
        hdr,
        0,
        BOOT_MAGIC,
        len(kernel_bytes),
        kernel_addr,
        len(ramdisk_bytes),
        ramdisk_addr,
        0,                  # second_size
        second_addr,
        tags_addr,
        PAGE_SIZE,
        HEADER_VERSION,
        0,                  # os_version
        name_b.ljust(16, b"\x00"),
        cmd_head.ljust(512, b"\x00"),
        id_digest,
        cmd_extra.ljust(1024, b"\x00"),
        0,                  # recovery_dtbo_size
        0,                  # recovery_dtbo_offset
        HEADER_SIZE_V2,
        len(dtb_bytes),
        dtb_addr if dtb_bytes else 0,
    )

    out = bytes(hdr) + pad_page(kernel_bytes)
    if ramdisk_bytes:
        out += pad_page(ramdisk_bytes)
    if dtb_bytes:
        out += pad_page(dtb_bytes)

    if len(out) > MAX_BOOT_PARTITION_BYTES:
        raise ValueError(
            f"bootimg size ({len(out)} bytes) exceeds 16 MiB bootA/bootB partition limit"
        )
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--kernel", required=True, help="Path to ARM zImage")
    ap.add_argument("--dtb", default="", help="Optional DTB path")
    ap.add_argument(
        "--append-dtb",
        action="store_true",
        help="Append --dtb directly to zImage (for CONFIG_ARM_APPENDED_DTB=y)",
    )
    ap.add_argument("--cmdline", default="", help="Optional bootimg cmdline")
    ap.add_argument("--output", required=True, help="Output Android bootimg v2 path")
    args = ap.parse_args()

    k_bytes = Path(args.kernel).read_bytes()
    d_bytes = Path(args.dtb).read_bytes() if args.dtb else b""
    if args.append_dtb:
        if not d_bytes:
            sys.exit("ERROR: --append-dtb requires --dtb")
        k_bytes = k_bytes + d_bytes

    img = build_android_bootimg_v2(
        kernel_bytes=k_bytes,
        dtb_bytes=d_bytes,
        cmdline=args.cmdline,
    )
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(img)
    print(
        f"Built Android bootimg v2: {out} "
        f"({len(img) / (1024*1024):.2f} MiB / 16.00 MiB, "
        f"kernel={len(k_bytes):,} B, dtb={len(d_bytes):,} B, append_dtb={args.append_dtb})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
