#!/usr/bin/env python3
"""Build a physically de-Creality'd SquashFS A/B OTA .img from a stock K2 Plus .img.

Removes Creality cloud/UI binaries and telemetry libraries directly from the
read-only SquashFS rootfs, installs /etc/init.d/wifi-open, switches NTP to the
OpenWrt pool, adds the /etc/hosts sinkhole, keeps dropbear SSH enabled (with an
optional authorized_keys public key), repacks SquashFS with stock parameters
(-comp gzip -b 262144 -no-xattrs -all-root + dev/console & tmp pseudofile),
updates cpio_item_md5, and emits a valid SVR4 CRC CPIO image.
"""

import argparse
import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

CREALITY_REMOVE = (
    "usr/bin/app-server",
    "usr/bin/web-server",
    "usr/bin/wifi-server",
    "usr/bin/webrtc",
    "usr/bin/master-server",
    "usr/bin/upgrade-server",
    "usr/bin/Monitor",
    "usr/bin/display-server",
    "usr/bin/audio-server",
    "usr/bin/wipe_data",
    "usr/bin/device_manager",
    "usr/bin/cam_app",
    "usr/bin/cam_sub_app",
    "usr/bin/webrtc_local",
    "usr/bin/auto_uvc.sh",
    "usr/bin/log_main",
    "usr/bin/report.sh",
    "usr/bin/yolo_attention",
    "usr/bin/ai_engine",
    "usr/bin/EMdetection",
    "usr/bin/cam_util",
    "usr/bin/burn-server",
    "usr/bin/ai_capture",
    "usr/bin/detection",
    "usr/bin/pit_server",
    "usr/bin/factory_stress_test.sh",
    "usr/bin/klipper_mcu",
    "usr/lib/libcrealitycloud.so",
    "usr/lib/libalibabacloud-oss-cpp-sdk.so",
    "usr/lib/liboss_c_sdk.so",
    "usr/lib/liboss_c_sdk.so.3.0.0",
    "usr/lib/libvod_sdk.so",
    "usr/lib/libvod_sdk.so.3.0.0",
    "usr/lib/libai_capture.so",
    "usr/lib/libncnn_yolov5.so",
    "usr/lib/libpaho-mqtt3a.so",
    "usr/lib/libpaho-mqtt3a.so.1",
    "usr/lib/libpaho-mqtt3a.so.1.3.1",
    "usr/lib/libpaho-mqtt3as.so",
    "usr/lib/libpaho-mqtt3as.so.1",
    "usr/lib/libpaho-mqtt3as.so.1.3.1",
    "usr/lib/libpaho-mqtt3c.so",
    "usr/lib/libpaho-mqtt3c.so.1",
    "usr/lib/libpaho-mqtt3c.so.1.3.1",
    "usr/lib/libpaho-mqtt3cs.so",
    "usr/lib/libpaho-mqtt3cs.so.1",
    "usr/lib/libpaho-mqtt3cs.so.1.3.1",
)

# OpenCV is linked exclusively by the deleted Creality AI binaries above.
CREALITY_REMOVE_GLOBS = ("usr/lib/libopencv_*.so*",)

DISABLE_SERVICES = (
    "app",
    "webrtc",
    "mdns",
    "adbd",
    "wipe_data",
    "device_manager",
    "refresh_device_status",
    "klipper",
    "klipper_mcu",
    "dbus",
    "cron",
    "tee-supplicant",
)


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("input_img", help="Path to stock Creality .img file")
    ap.add_argument("output_img", help="Path to write stripped .img file")
    ap.add_argument(
        "--wifi-init",
        default=os.environ.get("OKL_WIFI_OPEN_INIT", str(Path(__file__).resolve().parents[1] / "system" / "wifi-open.init")),
        help="Path to wifi-open.init script",
    )
    ap.add_argument(
        "--ssh-pubkey",
        default="",
        help="Optional SSH public key file to pre-install in /etc/dropbear/authorized_keys",
    )
    ap.add_argument(
        "--disable-ssh-password",
        action="store_true",
        help="Disable Dropbear SSH password auth in the stripped image (requires --ssh-pubkey)",
    )
    args = ap.parse_args()

    in_img = Path(args.input_img).resolve()
    out_img = Path(args.output_img).resolve()
    wifi_init = Path(args.wifi_init).resolve()

    if not in_img.is_file():
        sys.exit(f"ERROR: input image not found: {in_img}")
    if not wifi_init.is_file():
        sys.exit(f"ERROR: wifi-open.init not found: {wifi_init}")
    if args.disable_ssh_password and not args.ssh_pubkey:
        sys.exit("ERROR: --disable-ssh-password requires --ssh-pubkey so SSH access cannot be locked out")
    ssh_key_re = re.compile(
        r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
        r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
    )
    pubkey_text = ""
    if args.ssh_pubkey:
        pk = Path(args.ssh_pubkey).resolve()
        if not pk.is_file():
            sys.exit(f"ERROR: SSH pubkey not found: {pk}")
        valid_lines = [
            line.strip()
            for line in pk.read_text(encoding="utf-8", errors="replace").splitlines()
            if line.strip() and not line.strip().startswith("#") and ssh_key_re.match(line.strip())
        ]
        if not valid_lines:
            sys.exit(f"ERROR: SSH pubkey file contains no valid SSH public key: {pk}")
        pubkey_text = "\n".join(valid_lines) + "\n"

    with tempfile.TemporaryDirectory(prefix="okl-strip-img-") as td:
        work = Path(td)
        cpio_dir = work / "cpio"
        cpio_dir.mkdir()

        # 1. Record original member order & unpack CPIO
        order = subprocess.run(
            ["cpio", "-it"],
            input=in_img.read_bytes(),
            capture_output=True,
            check=True,
        ).stdout.decode("utf-8", errors="replace").splitlines()
        order = [line.strip() for line in order if line.strip()]
        if not order or order[0] != "sw-description":
            sys.exit(f"ERROR: unexpected CPIO member order (first must be sw-description): {order}")

        with in_img.open("rb") as fin:
            subprocess.run(
                ["cpio", "-idmu", "--no-absolute-filenames"],
                stdin=fin,
                cwd=str(cpio_dir),
                check=True,
                capture_output=True,
            )

        # Verify input MD5s
        md5_path = cpio_dir / "cpio_item_md5"
        if md5_path.is_file():
            for line in md5_path.read_text(encoding="utf-8").splitlines():
                parts = line.strip().split(None, 1)
                if len(parts) == 2:
                    exp, name = parts[0], parts[1].lstrip("*")
                    actual = md5_file(cpio_dir / name)
                    if actual != exp:
                        sys.exit(f"ERROR: input image MD5 mismatch on {name}: {actual} != {exp}")

        orig_rootfs = cpio_dir / "rootfs"
        orig_rootfs_size = orig_rootfs.stat().st_size

        # 2. Unpack SquashFS (skip device node dev/console cleanly as non-root;
        # mksquashfs pseudofile recreates it with exact major/minor 5,1)
        sq_dir = work / "squashfs-root"
        res = subprocess.run(
            ["unsquashfs", "-q", "-no-xattrs", "-excludes", "-d", str(sq_dir), str(orig_rootfs), "dev/console"],
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            sys.exit(f"ERROR: unsquashfs failed:\n{res.stdout}\n{res.stderr}")

        # 3. Physically delete Creality cloud/UI/camera/AI binaries & telemetry libs
        removed_count = 0
        removed_bytes = 0
        remove_paths = [sq_dir / rel for rel in CREALITY_REMOVE]
        for pattern in CREALITY_REMOVE_GLOBS:
            remove_paths.extend(sorted(sq_dir.glob(pattern)))
        for p in remove_paths:
            if p.is_symlink() or p.exists():
                if not p.is_symlink() and p.is_file():
                    removed_bytes += p.stat().st_size
                p.unlink()
                removed_count += 1

        # Disable auto_uvc.sh launch in USB hotplug while preserving /dev/v4l/by-id symlinks
        v4l_hotplug = sq_dir / "etc" / "hotplug.d" / "usb" / "60-v4l"
        if v4l_hotplug.is_file():
            out_lines = []
            for line in v4l_hotplug.read_text(encoding="utf-8", errors="replace").splitlines(True):
                stripped = line.lstrip(" \t")
                if "/usr/bin/auto_uvc.sh" in line and not stripped.startswith("#"):
                    indent = line[:len(line) - len(stripped)]
                    out_lines.append(f"{indent}# K2-OPENKLIPPER-DISABLED: {stripped}")
                else:
                    out_lines.append(line)
            v4l_hotplug.write_text("".join(out_lines), encoding="utf-8", newline="\n")

        # 4. Disable Creality init scripts in etc/rc.d
        rc_dir = sq_dir / "etc" / "rc.d"
        if rc_dir.is_dir():
            for p in list(rc_dir.iterdir()):
                for svc in DISABLE_SERVICES:
                    if re.match(rf"^[SK]\d\d{re.escape(svc)}$", p.name):
                        p.unlink()

        # 5. Install & enable /etc/init.d/wifi-open
        dst_wifi = sq_dir / "etc" / "init.d" / "wifi-open"
        dst_wifi.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(wifi_init, dst_wifi)
        dst_wifi.chmod(0o755)
        rc_dir.mkdir(parents=True, exist_ok=True)
        wifi_link = rc_dir / "S21wifi-open"
        if wifi_link.is_symlink() or wifi_link.exists():
            wifi_link.unlink()
        os.symlink("../init.d/wifi-open", wifi_link)

        # 6. Replace Aliyun / China NTP servers with OpenWrt pool
        sys_cfg = sq_dir / "etc" / "config" / "system"
        if sys_cfg.is_file():
            text = sys_cfg.read_text(encoding="utf-8")
            new_ntp = (
                "config timeserver 'ntp'\n"
                "\tlist server '0.openwrt.pool.ntp.org'\n"
                "\tlist server '1.openwrt.pool.ntp.org'\n"
                "\tlist server '2.openwrt.pool.ntp.org'\n"
                "\tlist server 'pool.ntp.org'\n"
                "\toption enable '1'\n"
                "\toption enable_server '0'\n"
            )
            pat = re.compile(r"(?ms)^config timeserver\s+['\"]?ntp['\"]?\s*\n(?:[ \t]+[^\n]*\n?)*\n?")
            stripped = pat.sub("", text).rstrip("\n")
            updated = (stripped + "\n\n" + new_ntp) if stripped else new_ntp
            sys_cfg.write_text(updated, encoding="utf-8", newline="\n")

        # 7. Add Creality Cloud / Aliyun sinkhole to /etc/hosts
        hosts = sq_dir / "etc" / "hosts"
        base_hosts = hosts.read_text(encoding="utf-8").rstrip("\n") if hosts.is_file() else "127.0.0.1 localhost"
        sinkhole = "\n".join([
            "# BEGIN K2-OPENKLIPPER SINKHOLE",
            "0.0.0.0 mqtt.crealitycloud.com api.crealitycloud.com admin-pre.crealitycloud.com",
            "0.0.0.0 mommes-api.creality.com pic-cdn.creality.com crealitycloud.com",
            "0.0.0.0 oss-cn-hangzhou.aliyuncs.com oss-us-east-1.aliyuncs.com ntp5.aliyun.com",
            "# END K2-OPENKLIPPER SINKHOLE",
        ])
        hosts.write_text(base_hosts + "\n\n" + sinkhole + "\n", encoding="utf-8", newline="\n")

        # 8. Ensure dropbear SSH enabled (+ optional pubkey)
        db_link = rc_dir / "S19dropbear"
        if not db_link.exists() and not db_link.is_symlink():
            os.symlink("../init.d/dropbear", db_link)
        if pubkey_text:
            ak = sq_dir / "etc" / "dropbear" / "authorized_keys"
            ak.parent.mkdir(parents=True, exist_ok=True)
            ak.parent.chmod(0o700)
            ak.write_text(pubkey_text, encoding="utf-8", newline="\n")
            ak.chmod(0o600)
        if args.disable_ssh_password:
            db_cfg = sq_dir / "etc" / "config" / "dropbear"
            db_cfg.parent.mkdir(parents=True, exist_ok=True)
            db_text = db_cfg.read_text(encoding="utf-8") if db_cfg.is_file() else ""
            stanza_re = re.compile(
                r"(?ms)^config\s+['\"]?dropbear['\"]?[^\n]*\n(?:[ \t]+[^\n]*\n?)*"
            )

            def _disable_pw(m):
                block = m.group(0)
                for opt in ("PasswordAuth", "RootPasswordAuth"):
                    opt_re = re.compile(
                        r"(?m)^([ \t]+option[ \t]+" + opt + r"[ \t]+)['\"]?[^'\"\n]+['\"]?"
                    )
                    if opt_re.search(block):
                        block = opt_re.sub(r"\g<1>'off'", block, count=1)
                    else:
                        block = block.rstrip("\n") + f"\n\toption {opt} 'off'\n"
                return block

            if stanza_re.search(db_text):
                db_updated = stanza_re.sub(_disable_pw, db_text)
            else:
                db_updated = (
                    db_text.rstrip("\n")
                    + "\n\nconfig dropbear\n\toption PasswordAuth 'off'\n"
                    "\toption RootPasswordAuth 'off'\n\toption Port '22'\n"
                ).lstrip("\n")
            db_cfg.write_text(db_updated, encoding="utf-8", newline="\n")

        # 9. Repack SquashFS with exact stock geometry & special entries
        tmp_dir = sq_dir / "tmp"
        tmp_dir.mkdir(exist_ok=True)
        os.chmod(tmp_dir, 0o1777)
        (sq_dir / "dev").mkdir(exist_ok=True)
        pseudo = work / "pseudo.txt"
        pseudo.write_text("dev/console c 600 0 0 5 1\n", encoding="utf-8")
        new_rootfs = cpio_dir / "rootfs.new"
        subprocess.run(
            [
                "mksquashfs",
                str(sq_dir),
                str(new_rootfs),
                "-comp", "gzip",
                "-b", "262144",
                "-no-xattrs",
                "-all-root",
                "-noappend",
                "-pf", str(pseudo),
                "-quiet",
            ],
            check=True,
        )
        new_rootfs.replace(orig_rootfs)
        new_rootfs_size = orig_rootfs.stat().st_size

        # 10. Regenerate cpio_item_md5 in exact stock format
        md5_lines = []
        for name in order:
            if name == "cpio_item_md5":
                continue
            md5_lines.append(f"{md5_file(cpio_dir / name)}  {name}")
        md5_path.write_text("\n".join(md5_lines) + "\n", encoding="utf-8", newline="\n")

        # 11. Rebuild SVR4 CRC CPIO with sw-description FIRST
        out_img.parent.mkdir(parents=True, exist_ok=True)
        with out_img.open("wb") as fout:
            subprocess.run(
                ["cpio", "-H", "crc", "-o", "--quiet"],
                input=("\n".join(order) + "\n").encode("utf-8"),
                stdout=fout,
                cwd=str(cpio_dir),
                check=True,
            )

    print(f"Built stripped image: {out_img}")
    print(f"  Removed {removed_count} Creality binaries/libs ({removed_bytes / (1024*1024):.2f} MiB uncompressed)")
    print(f"  SquashFS rootfs: {orig_rootfs_size / (1024*1024):.2f} MiB -> {new_rootfs_size / (1024*1024):.2f} MiB")
    print(f"  Output .img:     {out_img.stat().st_size / (1024*1024):.2f} MiB")
    print("\nTo validate on the printer BEFORE flashing (strictly read-only dry-run):")
    print(f"  swupdate -c -i /mnt/UDISK/{out_img.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
