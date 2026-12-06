#!/usr/bin/env python3
"""Read-only inspector for Creality K2 / K2 Plus OTA .img files.

Unpacks the SVR4 CRC CPIO archive in a temporary directory, validates
cpio_item_md5, parses sw-description, checks partition size budgets, inspects
SquashFS firmware images, glibc ABI, install.sh/Moonraker patch anchors, and
audits Creality cloud/telemetry daemons, bloat directories, eMMC tuning, and
NTP configuration.
"""

import argparse
import hashlib
import re
import subprocess
import sys
import tempfile
from pathlib import Path

MAX_BOOT_BYTES = 16 * 1024 * 1024
MAX_ROOTFS_BYTES = 300 * 1024 * 1024

CREALITY_BINS = (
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
)

CREALITY_LIBS = (
    "usr/lib/libcrealitycloud.so",
    "usr/lib/libalibabacloud-oss-cpp-sdk.so",
    "usr/lib/liboss_c_sdk.so.3.0.0",
    "usr/lib/libvod_sdk.so.3.0.0",
    "usr/lib/libai_capture.so",
    "usr/lib/libncnn_yolov5.so",
    "usr/lib/libpaho-mqtt3a.so.1.3.1",
    "usr/lib/libpaho-mqtt3as.so.1.3.1",
    "usr/lib/libpaho-mqtt3c.so.1.3.1",
    "usr/lib/libpaho-mqtt3cs.so.1.3.1",
)


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def run(cmd, cwd=None, check=True):
    return subprocess.run(cmd, cwd=cwd, check=check, capture_output=True, text=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("img", help="Path to Creality OTA .img file")
    args = ap.parse_args()

    img_path = Path(args.img).resolve()
    if not img_path.is_file():
        sys.exit(f"ERROR: image not found: {img_path}")

    magic = img_path.read_bytes()[:6]
    size_mb = img_path.stat().st_size / (1024 * 1024)
    print(f"=== Image: {img_path.name} ({size_mb:.2f} MiB, cpio magic={magic!r}) ===")

    with tempfile.TemporaryDirectory(prefix="okl-inspect-") as td:
        work = Path(td)
        with img_path.open("rb") as fin:
            res = subprocess.run(
                ["cpio", "-idmu", "--no-absolute-filenames"],
                stdin=fin,
                cwd=str(work),
                capture_output=True,
                text=True,
            )
            if res.returncode != 0:
                sys.exit(f"ERROR: cpio unpack failed:\n{res.stderr}")

        members = sorted(p.name for p in work.iterdir())
        print(f"CPIO members: {', '.join(members)}")

        # Validate cpio_item_md5
        md5_manifest = work / "cpio_item_md5"
        if md5_manifest.is_file():
            print("\n=== MD5 Verification (cpio_item_md5) ===")
            ok_all = True
            for line in md5_manifest.read_text(encoding="utf-8", errors="replace").splitlines():
                line = line.strip()
                if not line:
                    continue
                parts = line.split(None, 1)
                if len(parts) != 2:
                    continue
                expected, name = parts[0], parts[1].lstrip("*")
                target = work / name
                if not target.is_file():
                    print(f"  [MISSING] {name}")
                    ok_all = False
                    continue
                actual = md5_file(target)
                status = "OK" if actual == expected else "MISMATCH"
                if status != "OK":
                    ok_all = False
                print(f"  [{status}] {name:16s} {actual} ({target.stat().st_size:,} bytes)")
            if not ok_all:
                print("WARNING: one or more MD5 checks failed!")

        # Parse sw-description
        sw_desc = work / "sw-description"
        if sw_desc.is_file():
            sd = sw_desc.read_text(encoding="utf-8", errors="replace")
            ver = re.search(r'version\s*=\s*"([^"]+)"', sd)
            desc = re.search(r'description\s*=\s*"([^"]+)"', sd)
            has_uboot = bool(re.search(r'filename\s*=\s*"uboot"', sd))
            print("\n=== sw-description ===")
            print(f"  version:     {ver.group(1) if ver else 'unknown'}")
            print(f"  description: {desc.group(1) if desc else 'unknown'}")
            slots = sorted(set(re.findall(r'/dev/by-name/[A-Za-z0-9_]+', sd)))
            print(f"  partitions:  {', '.join(slots)}")
            print(f"  uboot flash: {'INCLUDED (awuboot)' if has_uboot else 'OMITTED (bootloader untouched)'}")
            has_sig = "sha256" in sd or "sig" in sd
            print(f"  signed/hash: {'yes' if has_sig else 'no (unverified sw-description)'}")

        kernel = work / "kernel"
        rootfs = work / "rootfs"
        if not rootfs.is_file():
            sys.exit("ERROR: rootfs member not found in .img")

        print("\n=== Partition Budget Check ===")
        if kernel.is_file():
            ksz = kernel.stat().st_size
            print(f"  kernel:      {ksz / (1024*1024):.2f} / 16.00 MiB ({'OK' if ksz <= MAX_BOOT_BYTES else 'OVER LIMIT'})")
        rsz = rootfs.stat().st_size
        print(f"  rootfs:      {rsz / (1024*1024):.2f} / 300.00 MiB ({'OK' if rsz <= MAX_ROOTFS_BYTES else 'OVER LIMIT'})")

        # List squashfs contents
        ll = run(["unsquashfs", "-ll", str(rootfs)]).stdout
        entries = set()
        for line in ll.splitlines():
            m = re.search(r"squashfs-root/(\S+)", line)
            if m:
                entries.add(m.group(1))

        # Extract targeted files for inspection
        extract_dir = work / "sq"
        targets = [
            "etc/init.d/app",
            "etc/init.d/wifi-open",
            "etc/init.d/tune-open",
            "etc/sysctl.d/99-k2-openklipper.conf",
            "etc/config/fstab",
            "etc/config/system",
            "etc/hosts",
            "etc/hotplug.d/usb/60-v4l",
            "etc/k2-openklipper-image-release",
            "etc/rc.d",
            "usr/share/klipper/fw/F008",
            "usr/share/moonraker/components/file_manager/metadata.py",
            "usr/share/moonraker/components/webcam.py",
        ]
        existing_targets = [t for t in targets if t in entries or any(e.startswith(t + "/") for e in entries)]
        if existing_targets:
            run(["unsquashfs", "-q", "-f", "-d", str(extract_dir), str(rootfs)] + existing_targets, check=False)

        # glibc version & image release marker
        glibc_files = sorted(e for e in entries if re.match(r"lib/libc-[0-9.]+\.so$", e))
        print("\n=== Runtime & MCU Firmware ===")
        rel_marker = extract_dir / "etc/k2-openklipper-image-release"
        if rel_marker.is_file():
            info = " ".join(l.strip() for l in rel_marker.read_text(encoding="utf-8", errors="replace").splitlines() if l.strip())
            print(f"  image tag:   {info}")
        else:
            print("  image tag:   stock (no k2-openklipper-image-release marker)")
        print(f"  glibc:       {', '.join(glibc_files) if glibc_files else 'unknown'}")
        fw_dir = extract_dir / "usr/share/klipper/fw/F008"
        if fw_dir.is_dir():
            fw_files = sorted(p.name for p in fw_dir.iterdir() if p.is_file())
            print(f"  F008 fw ({len(fw_files)}):")
            for fn in fw_files:
                print(f"    - {fn}")

        # OpenKlipper compatibility anchors
        print("\n=== K2-OpenKlipper Patch Anchors ===")
        app_init = extract_dir / "etc/init.d/app"
        if app_init.is_file():
            t = app_init.read_text(encoding="utf-8", errors="replace")
            has_al = bool(re.search(r'^APP_LIST=".*\$BIN_PATH/\$APP_SERVER', t, re.S | re.M))
            print(f"  /etc/init.d/app APP_LIST anchor: {'MATCH' if has_al else 'MISMATCH'}")
        md_py = extract_dir / "usr/share/moonraker/components/file_manager/metadata.py"
        if md_py.is_file():
            t = md_py.read_text(encoding="utf-8", errors="replace")
            ok_md = "'SuperSlicer': r\"SuperSlicer\\s(.*)\\son\",\n" in t
            print(f"  Moonraker metadata.py anchor:    {'MATCH' if ok_md else 'MISMATCH'}")
        wc_py = extract_dir / "usr/share/moonraker/components/webcam.py"
        if wc_py.is_file():
            t = wc_py.read_text(encoding="utf-8", errors="replace")
            ok_wc = 'return {k: v for k, v in self.__dict__.items() if k[0] != "_"}' in t
            print(f"  Moonraker webcam.py anchor:      {'MATCH' if ok_wc else 'MISMATCH'}")

        # Creality telemetry / phone-home & bloat audit
        print("\n=== Creality Cloud / Telemetry & Bloat Audit ===")
        present_bins = [b for b in CREALITY_BINS if b in entries]
        present_libs = [l for l in CREALITY_LIBS if l in entries]
        print(f"  Creality binaries present ({len(present_bins)}/{len(CREALITY_BINS)}): {', '.join(Path(b).name for b in present_bins) or 'NONE'}")
        print(f"  Creality cloud libs ({len(present_libs)}/{len(CREALITY_LIBS)}): {', '.join(Path(l).name for l in present_libs) or 'NONE'}")

        bloat_checks = {
            "sample gcodes": any(e.startswith("usr/share/klipper/gcodes/") for e in entries),
            "yolov5 weights": any(e.startswith("usr/lib/yolov5/") for e in entries),
            "stock fluidd": any(e.startswith("usr/share/fluidd/") for e in entries),
            "opencv libs": any(e.startswith("usr/lib/libopencv_") for e in entries),
            "ffmpeg/libav": "usr/bin/ffmpeg" in entries or any(e.startswith("usr/lib/libavcodec") for e in entries),
            "cjk font (10 MiB)": "etc/sysConfig/defData/SourceHanSansCN-Normal.otf" in entries,
            "boot-play anim": any(e.startswith("usr/res/boot-play/") for e in entries),
        }
        present_bloat = [k for k, v in bloat_checks.items() if v]
        print(f"  Stock bloat present: {', '.join(present_bloat) or 'NONE'}")

        rc_dir = extract_dir / "etc/rc.d"
        if rc_dir.is_dir():
            rc_names = sorted(p.name for p in rc_dir.iterdir())
            watch = [
                n for n in rc_names
                if any(n.endswith(s) for s in ("app", "webrtc", "mdns", "adbd", "wifi-open", "tune-open", "dropbear", "moonraker", "klipper", "play"))
            ]
            print(f"  Key rc.d links: {', '.join(watch)}")

        sys_cfg = extract_dir / "etc/config/system"
        if sys_cfg.is_file():
            ntp = re.findall(r"list\s+server\s+(\S+)", sys_cfg.read_text(encoding="utf-8", errors="replace"))
            print(f"  NTP servers:    {', '.join(ntp)}")

        fstab = extract_dir / "etc/config/fstab"
        if fstab.is_file():
            ft = fstab.read_text(encoding="utf-8", errors="replace")
            has_async_udisk = "commit=60" in ft and "rw,sync" not in ft
            print(f"  fstab eMMC opt: {'async/noatime/commit=60' if has_async_udisk else 'stock (sync)'}")

        sysctl_ok = (extract_dir / "etc/sysctl.d/99-k2-openklipper.conf").is_file()
        print(f"  sysctl tuning:  {'PRESENT' if sysctl_ok else 'not present (stock)'}")

        hosts = extract_dir / "etc/hosts"
        if hosts.is_file():
            has_sink = "BEGIN K2-OPENKLIPPER SINKHOLE" in hosts.read_text(encoding="utf-8", errors="replace")
            print(f"  /etc/hosts sinkhole: {'PRESENT' if has_sink else 'not present (stock)'}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
