#!/usr/bin/env python3
"""Build and verify a Creality K2 Plus USB-stick swupdate OTA .img for K2-OpenKlipper OS.

Produces an SVR4 CRC CPIO archive (`CR0CN240110C10_R_<date>_ota_img_V<ver>.img`)
accepted directly by stock Creality OS's USB upgrade dialog (`upgrade-server` ->
`local_ota_update.sh` -> `swupdate -e stable,now_A_next_B` or `now_B_next_A`):

- Never includes `uboot` or `boot0` (bootloader flash is never touched).
- Flashes strictly into the INACTIVE A/B slot (`bootB`+`rootfsB` when running A,
  or `bootA`+`rootfsA` when running B), keeping the stock Creality OS slot intact
  as U-Boot `boot_safe`.
- Runs `postinst.sh` during swupdate while stock OP-TEE `keybox` and `/lib/firmware`
  are live to harvest Broadcom Wi-Fi firmware, factory `board-identity`, and
  non-destructively seed `/overlay/k2os/upper/{shadow,TZ,dropbear,wifi}`.
"""

from __future__ import annotations

import argparse
import hashlib
import re
import subprocess
import sys
import tempfile
from pathlib import Path

MAX_BOOT_BYTES = 16 * 1024 * 1024      # bootA / bootB = 16 MiB
MAX_ROOTFS_BYTES = 300 * 1024 * 1024   # rootfsA / rootfsB = 300 MiB

CPIO_ORDER = (
    "sw-description",
    "postinst.sh",
    "kernel_slotA",
    "kernel_slotB",
    "rootfs",
    "cpio_item_md5",
)

POSTINST_SCRIPT = """#!/bin/sh
# Executed by stock Creality swupdate (`shellscript` handler passes preinst/postinst).
if [ "${1:-postinst}" = "preinst" ]; then
    exit 0
fi

# 1. Harvest factory Broadcom AP6256 / BCM43456 Wi-Fi firmware to /mnt/UDISK/firmware/brcm
if [ -d /mnt/UDISK ]; then
    mkdir -p /mnt/UDISK/firmware/brcm /mnt/UDISK/.system
    if [ ! -f /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin ]; then
        if [ -r /lib/firmware/fw_bcm43456c5_ag.bin ]; then
            cp -L /lib/firmware/fw_bcm43456c5_ag.bin /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin
            [ -r /lib/firmware/nvram_ap6256.txt ] && \\
                cp -L /lib/firmware/nvram_ap6256.txt /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.txt
        elif [ -r /lib/firmware/brcm/brcmfmac43456-sdio.bin ]; then
            cp -L /lib/firmware/brcm/brcmfmac43456-sdio.bin /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin
            [ -r /lib/firmware/brcm/brcmfmac43456-sdio.txt ] && \\
                cp -L /lib/firmware/brcm/brcmfmac43456-sdio.txt /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.txt
        fi
        chmod 644 /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.* 2>/dev/null || true
    fi

    # 2. Capture factory MAC/SN/model/board while stock OP-TEE keybox is running
    if [ ! -f /mnt/UDISK/.system/board-identity ] && [ -x /usr/bin/get_sn_mac.sh ]; then
        {
            printf 'mac=%s\\n' "$(/usr/bin/get_sn_mac.sh mac 2>/dev/null | tr -d '\\r\\n')"
            printf 'sn=%s\\n' "$(/usr/bin/get_sn_mac.sh sn 2>/dev/null | tr -d '\\r\\n')"
            printf 'model=%s\\n' "$(/usr/bin/get_sn_mac.sh model 2>/dev/null | tr -d '\\r\\n')"
            printf 'board=%s\\n' "$(/usr/bin/get_sn_mac.sh board 2>/dev/null | tr -d '\\r\\n')"
            printf 'structure_version=%s\\n' "$(/usr/bin/get_sn_mac.sh structure_version 2>/dev/null | tr -d '\\r\\n')"
        } > /mnt/UDISK/.system/board-identity
        chmod 600 /mnt/UDISK/.system/board-identity 2>/dev/null || true
    fi
fi

# 3. Seed isolated /overlay/k2os/upper without modifying stock /overlay/upper
if [ -d /overlay ]; then
    mkdir -p /overlay/k2os/upper /overlay/k2os/work
    if [ ! -f /overlay/k2os/upper/shadow ] && [ -r /etc/shadow ]; then
        cp /etc/shadow /overlay/k2os/upper/shadow
        chown 0:0 /overlay/k2os/upper/shadow 2>/dev/null || true
        chmod 600 /overlay/k2os/upper/shadow 2>/dev/null || true
    fi
    if [ ! -f /overlay/k2os/upper/TZ ] && [ -r /etc/TZ ]; then
        cp /etc/TZ /overlay/k2os/upper/TZ
        chmod 644 /overlay/k2os/upper/TZ 2>/dev/null || true
    fi
    if [ -d /etc/dropbear ] && [ ! -d /overlay/k2os/upper/dropbear ]; then
        mkdir -p /overlay/k2os/upper/dropbear
        for f in authorized_keys dropbear_ed25519_host_key dropbear_rsa_host_key dropbear_ecdsa_host_key; do
            [ -r "/etc/dropbear/$f" ] && cp "/etc/dropbear/$f" "/overlay/k2os/upper/dropbear/$f"
        done
        chown -R 0:0 /overlay/k2os/upper/dropbear 2>/dev/null || true
        chmod 700 /overlay/k2os/upper/dropbear 2>/dev/null || true
        chmod 600 /overlay/k2os/upper/dropbear/* 2>/dev/null || true
    fi
    if [ -r /etc/wifi/wpa_supplicant/wpa_supplicant.conf ] \\
            && [ ! -f /overlay/k2os/upper/wifi/wpa_supplicant/wpa_supplicant.conf ]; then
        mkdir -p /overlay/k2os/upper/wifi/wpa_supplicant
        cp /etc/wifi/wpa_supplicant/wpa_supplicant.conf \\
            /overlay/k2os/upper/wifi/wpa_supplicant/wpa_supplicant.conf
        chmod 600 /overlay/k2os/upper/wifi/wpa_supplicant/wpa_supplicant.conf 2>/dev/null || true
    fi
fi
sync
exit 0
"""


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def render_sw_description(ota_version: str) -> str:
    if not re.match(r"^\d+\.\d+\.\d+\.\d+$", ota_version):
        raise ValueError(f"ota_version must be 4-part numeric (e.g. 1.2.0.0), got {ota_version!r}")
    return f"""software =
{{
    version = "{ota_version}";
    description = "K2-OpenKlipper OS Firmware Update for T113 Project";

    stable = {{
        /* Running Slot A -> flash K2OS into Slot B, keep untouched Slot A as boot_safe */
        now_A_next_B = {{
            images: (
                {{
                    filename = "kernel_slotB";
                    device = "/dev/by-name/bootB";
                    installed-directly = true;
                }},
                {{
                    filename = "rootfs";
                    device = "/dev/by-name/rootfsB";
                    installed-directly = true;
                }}
            );
            scripts: (
                {{
                    filename = "postinst.sh";
                    type = "shellscript";
                }}
            );
            bootenv: (
                {{
                    name = "swu_mode";
                    value = "";
                }},
                {{
                    name = "bootdelay";
                    value = "2";
                }},
                {{
                    name = "boot_partition";
                    value = "bootB";
                }},
                {{
                    name = "root_partition";
                    value = "rootfsB";
                }},
                {{
                    name = "mmc_root";
                    value = "/dev/mmcblk0p7";
                }},
                {{
                    name = "boot_safe";
                    value = "sunxi_flash read 43000000 bootA;bootm 43000000";
                }},
                {{
                    name = "boot_normal";
                    value = "sunxi_flash read 43000000 bootB;bootm 43000000";
                }},
                {{
                    name = "swu_next";
                    value = "reboot";
                }},
                {{
                    name = "version";
                    value = "{ota_version}";
                }}
            );
        }};

        /* Running Slot B -> flash K2OS into Slot A, keep untouched Slot B as boot_safe */
        now_B_next_A = {{
            images: (
                {{
                    filename = "kernel_slotA";
                    device = "/dev/by-name/bootA";
                    installed-directly = true;
                }},
                {{
                    filename = "rootfs";
                    device = "/dev/by-name/rootfsA";
                    installed-directly = true;
                }}
            );
            scripts: (
                {{
                    filename = "postinst.sh";
                    type = "shellscript";
                }}
            );
            bootenv: (
                {{
                    name = "swu_mode";
                    value = "";
                }},
                {{
                    name = "bootdelay";
                    value = "2";
                }},
                {{
                    name = "boot_partition";
                    value = "bootA";
                }},
                {{
                    name = "root_partition";
                    value = "rootfsA";
                }},
                {{
                    name = "mmc_root";
                    value = "/dev/mmcblk0p6";
                }},
                {{
                    name = "boot_safe";
                    value = "sunxi_flash read 43000000 bootB;bootm 43000000";
                }},
                {{
                    name = "boot_normal";
                    value = "sunxi_flash read 43000000 bootA;bootm 43000000";
                }},
                {{
                    name = "swu_next";
                    value = "reboot";
                }},
                {{
                    name = "version";
                    value = "{ota_version}";
                }}
            );
        }};
    }};

    bootenv: (
        {{
            name = "swu_param";
            value = "";
        }},
        {{
            name = "swu_software";
            value = "";
        }},
        {{
            name = "swu_mode";
            value = "";
        }},
        {{
            name = "swu_version";
            value = "";
        }}
    );
}}
"""


def validate_inputs(boot_a: Path, boot_b: Path, rootfs: Path) -> None:
    for label, bp, dev in (
        ("Slot A", boot_a, b"root=/dev/mmcblk0p6"),
        ("Slot B", boot_b, b"root=/dev/mmcblk0p7"),
    ):
        if not bp.is_file():
            raise FileNotFoundError(f"{label} kernel bootimg missing: {bp}")
        sz = bp.stat().st_size
        if sz > MAX_BOOT_BYTES:
            raise ValueError(f"{label} bootimg ({sz} B) exceeds 16 MiB bootA/bootB budget")
        raw = bp.read_bytes()
        if not raw.startswith(b"ANDROID!"):
            raise ValueError(f"{label} bootimg missing ANDROID! magic")
        if dev not in raw:
            raise ValueError(f"{label} bootimg missing expected {dev.decode()} cmdline")
        if b"ethernet-phy-id001c.c816" not in raw:
            raise ValueError(f"{label} bootimg missing RTL8201F PHY ID ethernet-phy-id001c.c816")

    if not rootfs.is_file():
        raise FileNotFoundError(f"SquashFS rootfs missing: {rootfs}")
    rsz = rootfs.stat().st_size
    if rsz > MAX_ROOTFS_BYTES:
        raise ValueError(f"SquashFS rootfs ({rsz} B) exceeds 300 MiB rootfsA/rootfsB budget")
    with rootfs.open("rb") as fh:
        magic = fh.read(4)
    if magic != b"hsqs":
        raise ValueError(f"SquashFS rootfs missing little-endian 'hsqs' magic (got {magic!r})")


def verify_usb_ota_img(img_path: Path) -> list[str]:
    """Verify SVR4 CRC CPIO magic, entry order, MD5 manifest, and sw-description safety."""
    with img_path.open("rb") as fh:
        hdr = fh.read(6)
    if hdr != b"070702":
        raise ValueError(f"{img_path} is not an SVR4 CRC CPIO archive (magic={hdr!r}, expected b'070702')")

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        with img_path.open("rb") as fin:
            res = subprocess.run(
                ["cpio", "-it", "--quiet"],
                stdin=fin,
                capture_output=True,
                text=True,
                check=True,
            )
        entries = [ln.strip() for ln in res.stdout.splitlines() if ln.strip()]
        if tuple(entries) != CPIO_ORDER:
            raise ValueError(f"Unexpected CPIO entry order: {entries!r} != {list(CPIO_ORDER)!r}")

        with img_path.open("rb") as fin:
            subprocess.run(
                ["cpio", "-id", "--quiet"],
                stdin=fin,
                cwd=td_path,
                check=True,
            )

        sw_text = (td_path / "sw-description").read_text(encoding="utf-8")
        if "awuboot" in sw_text or "awboot0" in sw_text:
            raise ValueError("Safety violation: sw-description must never flash uboot or boot0!")
        for forbidden_quote in ('\\"', "'"):
            if forbidden_quote in sw_text:
                raise ValueError(f"Safety violation: forbidden quote {forbidden_quote!r} in sw-description!")

        md5_lines = (td_path / "cpio_item_md5").read_text(encoding="utf-8").strip().splitlines()
        expected_names = [n for n in CPIO_ORDER if n != "cpio_item_md5"]
        if len(md5_lines) != len(expected_names):
            raise ValueError(f"cpio_item_md5 line count mismatch ({len(md5_lines)} != {len(expected_names)})")
        for line, exp_name in zip(md5_lines, expected_names):
            digest, name = line.split("  ", 1)
            if name != exp_name:
                raise ValueError(f"cpio_item_md5 entry order mismatch: {name!r} != {exp_name!r}")
            actual = md5_file(td_path / name)
            if digest != actual:
                raise ValueError(f"cpio_item_md5 MD5 mismatch for {name}: {digest} != {actual}")

    return entries


def build_usb_ota_img(
    boot_a: Path,
    boot_b: Path,
    rootfs: Path,
    out_img: Path,
    ota_version: str = "1.2.0.0",
) -> None:
    validate_inputs(boot_a, boot_b, rootfs)

    with tempfile.TemporaryDirectory() as td:
        cpio_dir = Path(td)
        (cpio_dir / "sw-description").write_text(render_sw_description(ota_version), encoding="utf-8", newline="\n")
        (cpio_dir / "sw-description").chmod(0o644)

        postinst = cpio_dir / "postinst.sh"
        postinst.write_text(POSTINST_SCRIPT, encoding="utf-8", newline="\n")
        postinst.chmod(0o755)

        # Copy (do not hardlink: GNU cpio defers nlink > 1 inodes, which would alter CPIO_ORDER)
        for dst_name, src_path in (
            ("kernel_slotA", boot_a),
            ("kernel_slotB", boot_b),
            ("rootfs", rootfs),
        ):
            dst = cpio_dir / dst_name
            dst.write_bytes(src_path.read_bytes())

        md5_lines = [
            f"{md5_file(cpio_dir / name)}  {name}"
            for name in CPIO_ORDER
            if name != "cpio_item_md5"
        ]
        (cpio_dir / "cpio_item_md5").write_text("\n".join(md5_lines) + "\n", encoding="utf-8", newline="\n")

        out_img.parent.mkdir(parents=True, exist_ok=True)
        with out_img.open("wb") as fout:
            subprocess.run(
                ["cpio", "-H", "crc", "-o", "--quiet"],
                input=("\n".join(CPIO_ORDER) + "\n").encode("utf-8"),
                stdout=fout,
                cwd=str(cpio_dir),
                check=True,
            )

    verify_usb_ota_img(out_img)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--boot-slot-a", required=True, help="Path to Slot A boot.img (root=/dev/mmcblk0p6)")
    ap.add_argument("--boot-slot-b", required=True, help="Path to Slot B boot.img (root=/dev/mmcblk0p7)")
    ap.add_argument("--rootfs", required=True, help="Path to rootfs-k2plus.sqfs")
    ap.add_argument("--out", required=True, help="Output Creality USB OTA .img path")
    ap.add_argument("--ota-version", default="1.2.0.0", help="4-part OTA version (> stock 1.1.8.0, default: 1.2.0.0)")
    args = ap.parse_args()

    out_path = Path(args.out).resolve()
    build_usb_ota_img(
        boot_a=Path(args.boot_slot_a).resolve(),
        boot_b=Path(args.boot_slot_b).resolve(),
        rootfs=Path(args.rootfs).resolve(),
        out_img=out_path,
        ota_version=args.ota_version,
    )
    print(f"Built verified Creality USB OTA image: {out_path} ({out_path.stat().st_size / (1024 * 1024):.2f} MiB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
