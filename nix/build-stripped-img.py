#!/usr/bin/env python3
"""Build a physically de-Creality'd SquashFS A/B OTA .img from a stock K2 Plus .img.

Removes Creality cloud/UI/AI binaries, telemetry libraries, OpenCV, YOLOv5 weights,
factory sample G-codes, Fluidd, stock Klipper docs, stock UI assets, and unused
FFmpeg/codec libraries directly from the read-only SquashFS rootfs; installs
/etc/init.d/wifi-open, /etc/init.d/tune-open, /etc/sysctl.d/99-k2-openklipper.conf,
async eMMC fstab options, OpenWrt NTP pool, /etc/hosts sinkhole, and Dropbear SSH
(with optional authorized_keys and password lockout); omits uboot from sw-description
by default so bootloader flash is untouched; repacks SquashFS with stock 5.4.61
geometry (-comp gzip -b 262144 -no-xattrs -all-root + dev/console pseudofile);
validates partition budgets; updates cpio_item_md5; and emits a valid SVR4 CRC CPIO
image.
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

# Live K2 Plus eMMC partition capacities (see docs/HARDWARE-AND-OS.md).
MAX_BOOT_BYTES = 16 * 1024 * 1024      # bootA / bootB = 16 MiB
MAX_ROOTFS_BYTES = 300 * 1024 * 1024   # rootfsA / rootfsB = 300 MiB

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

# Large dead-weight directories in stock SquashFS (~156 MiB uncompressed).
# NOTE: usr/share/klipper/fw is preserved (required by /etc/init.d/mcu_update)
# and etc/sysConfig/defData/SourceHanSansCN-Normal.otf is preserved unless
# --strip-cjk-font is passed (HarkScreen defaults to that font).
BLOAT_REMOVE_DIRS = (
    "usr/share/klipper/gcodes",
    "usr/share/klipper/docs",
    "usr/lib/yolov5",
    "usr/share/fluidd",
    "etc/sysConfig/UIResource",
    "etc/sysConfig/audio",
    "etc/sysConfig/defData/material",
)

BLOAT_REMOVE_GLOBS = (
    "etc/sysConfig/defData/*.gcode",
)

# FFmpeg & codecs have zero remaining ELF users once Creality video/AI binaries
# are deleted; preserved if --keep-ffmpeg is passed (e.g. for timelapse).
FFMPEG_REMOVE = (
    "usr/bin/ffmpeg",
    "usr/bin/ffprobe",
)

FFMPEG_REMOVE_GLOBS = (
    "usr/lib/libavcodec*.so*",
    "usr/lib/libavformat*.so*",
    "usr/lib/libavfilter*.so*",
    "usr/lib/libavdevice*.so*",
    "usr/lib/libavutil*.so*",
    "usr/lib/libswscale*.so*",
    "usr/lib/libswresample*.so*",
    "usr/lib/libpostproc*.so*",
    "usr/lib/libx264*.so*",
    "usr/lib/libfdk-aac*.so*",
)

CJK_FONT_REL = "etc/sysConfig/defData/SourceHanSansCN-Normal.otf"
BOOT_ANIM_DIR_REL = "usr/res/boot-play"
STOCK_KLIPPER_REMOVE_DIRS = (
    "usr/share/klipper/klippy",
    "usr/share/klipper/config",
    "usr/share/moonraker",
)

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
    "moonraker",
    "dbus",
    "cron",
    "tee-supplicant",
)

SYSCTL_CONTENT = (
    "# K2-OpenKlipper eMMC wear reduction (managed by harden-open.sh / build-stripped-img.py)\n"
    "vm.dirty_writeback_centisecs=3000\n"
    "vm.dirty_expire_centisecs=6000\n"
)

SSH_KEY_RE = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def path_bytes(path: Path) -> int:
    if path.is_symlink() or not path.exists():
        return 0
    if path.is_file():
        return path.stat().st_size
    total = 0
    for root, _, files in os.walk(path):
        for fn in files:
            fp = Path(root) / fn
            if not fp.is_symlink():
                try:
                    total += fp.stat().st_size
                except OSError:
                    pass
    return total


def remove_file_path(path: Path) -> tuple[int, int]:
    if path.is_symlink() or path.exists():
        b = 0 if path.is_symlink() or not path.is_file() else path.stat().st_size
        path.unlink()
        return (1, b)
    return (0, 0)


def remove_dir_tree(path: Path, recreate_empty: bool = False) -> tuple[int, int]:
    if not path.exists() and not path.is_symlink():
        return (0, 0)
    if path.is_symlink() or path.is_file():
        return remove_file_path(path)
    file_count = 0
    total_bytes = 0
    for root, _, files in os.walk(path):
        for fn in files:
            fp = Path(root) / fn
            file_count += 1
            if not fp.is_symlink():
                try:
                    total_bytes += fp.stat().st_size
                except OSError:
                    pass
    shutil.rmtree(path)
    if recreate_empty:
        path.mkdir(parents=True, exist_ok=True)
    return (file_count, total_bytes)


def strip_uboot_from_sw_description(text: str) -> str:
    """Remove `{ filename = "uboot"; ... }` image blocks from sw-description cleanly."""
    # Match an entire uboot image entry (including preceding comma when it is not
    # the first element, or trailing comma if it is followed by another entry).
    uboot_entry = re.compile(
        r",\s*\{\s*[^{}]*?\bfilename\s*=\s*\"uboot\"[^{}]*?\}\s*,?",
        re.S,
    )
    updated, count = uboot_entry.subn("", text)
    if count == 0:
        # Fallback: handle case where uboot might be the first entry in images: (...)
        uboot_first = re.compile(
            r"\{\s*[^{}]*?\bfilename\s*=\s*\"uboot\"[^{}]*?\}\s*,?\s*",
            re.S,
        )
        updated, count = uboot_first.subn("", text)
    if count == 0:
        raise ValueError("No uboot entry found in sw-description to omit")
    return updated


def rewrite_fstab_text(text: str) -> str:
    """Switch /mnt/UDISK and /overlay off synchronous eMMC mounts (matches harden-open.sh)."""
    targets = {
        "/mnt/UDISK": "rw,noatime,nodiratime,commit=60,data=ordered",
        "/overlay": "rw,noatime,nodiratime,commit=60",
    }
    stanza_re = re.compile(
        r"(?ms)^config\s+['\"]?mount['\"]?[^\n]*\n(?:[ \t]+[^\n]*\n?)*"
    )
    target_re = re.compile(r"(?m)^[ \t]+option[ \t]+target[ \t]+['\"]?([^'\"\s]+)['\"]?")
    opts_re = re.compile(r"(?m)^([ \t]+option[ \t]+options[ \t]+)['\"]?[^'\"\n]+['\"]?")

    def _repl(m: re.Match) -> str:
        block = m.group(0)
        tm = target_re.search(block)
        if not tm:
            return block
        new_opts = targets.get(tm.group(1))
        if not new_opts:
            return block
        if opts_re.search(block):
            return opts_re.sub(rf"\g<1>'{new_opts}'", block, count=1)
        return block.rstrip("\n") + f"\n\toption\toptions\t\t'{new_opts}'\n"

    return stanza_re.sub(_repl, text)


def rewrite_ntp_text(text: str) -> str:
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
    return (stripped + "\n\n" + new_ntp) if stripped else new_ntp


def apply_hosts_sinkhole_text(text: str) -> str:
    begin = "# BEGIN K2-OPENKLIPPER SINKHOLE"
    end = "# END K2-OPENKLIPPER SINKHOLE"
    block_re = re.compile(r"(?ms)\n?" + re.escape(begin) + r".*?" + re.escape(end) + r"\n?")
    clean = block_re.sub("\n", text).rstrip("\n")
    sinkhole = "\n".join([
        begin,
        "0.0.0.0 mqtt.crealitycloud.com api.crealitycloud.com admin-pre.crealitycloud.com",
        "0.0.0.0 mommes-api.creality.com pic-cdn.creality.com crealitycloud.com",
        "0.0.0.0 oss-cn-hangzhou.aliyuncs.com oss-us-east-1.aliyuncs.com ntp5.aliyun.com",
        end,
    ])
    return (clean + "\n\n" + sinkhole + "\n") if clean else (sinkhole + "\n")


def patch_v4l_hotplug_text(text: str) -> str:
    out_lines = []
    for line in text.splitlines(True):
        stripped = line.lstrip(" \t")
        if "/usr/bin/auto_uvc.sh" in line and not stripped.startswith("#"):
            indent = line[:len(line) - len(stripped)]
            out_lines.append(f"{indent}# K2-OPENKLIPPER-DISABLED: {stripped}")
        elif stripped.startswith('if [ "$DEVICENAME" = "3-1:1.0" ]; then'):
            indent = line[:len(line) - len(stripped)]
            eol = "\n" if line.endswith("\n") else ""
            out_lines.append(
                f'{indent}if [ "${{DEVPATH#*4101000.}}" != "$DEVPATH" ] || {{ [ "$DEVICENAME" = "3-1:1.0" ] && [ "${{DEVPATH#*4200000.}}" = "$DEVPATH" ]; }}; then{eol}'
            )
        else:
            out_lines.append(line)
    return "".join(out_lines)


def rewrite_dropbear_password_off_text(db_text: str) -> str:
    stanza_re = re.compile(
        r"(?ms)^config\s+['\"]?dropbear['\"]?[^\n]*\n(?:[ \t]+[^\n]*\n?)*"
    )

    def _disable_pw(m: re.Match) -> str:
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
        return stanza_re.sub(_disable_pw, db_text)
    return (
        db_text.rstrip("\n")
        + "\n\nconfig dropbear\n\toption PasswordAuth 'off'\n"
        "\toption RootPasswordAuth 'off'\n\toption Port '22'\n"
    ).lstrip("\n")


def main() -> int:
    repo_root = Path(__file__).resolve().parents[1]
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("input_img", help="Path to stock Creality .img file")
    ap.add_argument("output_img", help="Path to write stripped .img file")
    ap.add_argument(
        "--wifi-init",
        default=os.environ.get("OKL_WIFI_OPEN_INIT", str(repo_root / "system" / "wifi-open.init")),
        help="Path to wifi-open.init script",
    )
    ap.add_argument(
        "--tune-init",
        default=os.environ.get("OKL_TUNE_OPEN_INIT", str(repo_root / "system" / "tune-open.init")),
        help="Path to tune-open.init script",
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
    ap.add_argument(
        "--keep-ffmpeg",
        action="store_true",
        help="Keep ffmpeg and libav*/libx264/libfdk-aac (e.g., for Moonraker timelapse)",
    )
    ap.add_argument(
        "--strip-cjk-font",
        action="store_true",
        help="Remove 10 MiB SourceHanSansCN-Normal.otf (safe when using HelixScreen; HarkScreen uses it by default)",
    )
    ap.add_argument(
        "--strip-boot-anim",
        action="store_true",
        help="Remove Creality /usr/res/boot-play animation (~3 MiB) and disable S01play",
    )
    ap.add_argument(
        "--strip-stock-klipper",
        action="store_true",
        help="Remove stock /usr/share/klipper/{klippy,config} and /usr/share/moonraker (~13.5 MiB); keeps fw/ and python envs",
    )
    ap.add_argument(
        "--include-uboot",
        action="store_true",
        help="Keep uboot in sw-description and CPIO (default omits uboot so bootloader flash is never touched)",
    )
    ap.add_argument(
        "--kernel",
        default="",
        help="Optional custom Android bootimg v2 file to replace the stock kernel member in the OTA .img",
    )
    args = ap.parse_args()

    in_img = Path(args.input_img).resolve()
    out_img = Path(args.output_img).resolve()
    wifi_init = Path(args.wifi_init).resolve()
    tune_init = Path(args.tune_init).resolve()

    if not in_img.is_file():
        sys.exit(f"ERROR: input image not found: {in_img}")
    if not wifi_init.is_file():
        sys.exit(f"ERROR: wifi-open.init not found: {wifi_init}")
    if not tune_init.is_file():
        sys.exit(f"ERROR: tune-open.init not found: {tune_init}")
    if args.disable_ssh_password and not args.ssh_pubkey:
        sys.exit("ERROR: --disable-ssh-password requires --ssh-pubkey so SSH access cannot be locked out")

    pubkey_text = ""
    if args.ssh_pubkey:
        pk = Path(args.ssh_pubkey).resolve()
        if not pk.is_file():
            sys.exit(f"ERROR: SSH pubkey not found: {pk}")
        valid_lines = [
            line.strip()
            for line in pk.read_text(encoding="utf-8", errors="replace").splitlines()
            if line.strip() and not line.strip().startswith("#") and SSH_KEY_RE.match(line.strip())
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

        sw_desc_path = cpio_dir / "sw-description"
        sw_desc_text = sw_desc_path.read_text(encoding="utf-8", errors="replace")
        ver_match = re.search(r'version\s*=\s*"([^"]+)"', sw_desc_text)
        base_version = ver_match.group(1) if ver_match else "unknown"

        # Omit uboot by default so OTA flashing never risks touching the bootloader
        omitted_uboot = False
        if not args.include_uboot and "uboot" in order:
            sw_desc_text = strip_uboot_from_sw_description(sw_desc_text)
            sw_desc_path.write_text(sw_desc_text, encoding="utf-8", newline="\n")
            order = [m for m in order if m != "uboot"]
            uboot_path = cpio_dir / "uboot"
            if uboot_path.exists():
                uboot_path.unlink()
            omitted_uboot = True

        kernel_path = cpio_dir / "kernel"
        custom_kernel = False
        if args.kernel:
            custom_k = Path(args.kernel).resolve()
            if not custom_k.is_file():
                sys.exit(f"ERROR: --kernel file not found: {custom_k}")
            if custom_k.read_bytes()[:8] != b"ANDROID!":
                sys.exit(f"ERROR: --kernel must be an Android bootimg (ANDROID! magic): {custom_k}")
            shutil.copy2(custom_k, kernel_path)
            custom_kernel = True
        if kernel_path.is_file():
            ksz = kernel_path.stat().st_size
            if ksz > MAX_BOOT_BYTES:
                sys.exit(f"ERROR: kernel ({ksz} bytes) exceeds 16 MiB bootA/bootB partition limit")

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

        # 3. Physically delete Creality binaries, telemetry libs, OpenCV, and factory bloat
        removed_count = 0
        removed_bytes = 0

        file_targets: list[Path] = [sq_dir / rel for rel in CREALITY_REMOVE]
        for pattern in CREALITY_REMOVE_GLOBS:
            file_targets.extend(sorted(sq_dir.glob(pattern)))
        for pattern in BLOAT_REMOVE_GLOBS:
            file_targets.extend(sorted(sq_dir.glob(pattern)))
        if not args.keep_ffmpeg:
            file_targets.extend(sq_dir / rel for rel in FFMPEG_REMOVE)
            for pattern in FFMPEG_REMOVE_GLOBS:
                file_targets.extend(sorted(sq_dir.glob(pattern)))
        if args.strip_cjk_font:
            file_targets.append(sq_dir / CJK_FONT_REL)

        seen: set[Path] = set()
        for p in file_targets:
            if p in seen:
                continue
            seen.add(p)
            c, b = remove_file_path(p)
            removed_count += c
            removed_bytes += b

        for rel in BLOAT_REMOVE_DIRS:
            recreate = (rel == "usr/share/klipper/gcodes")
            c, b = remove_dir_tree(sq_dir / rel, recreate_empty=recreate)
            removed_count += c
            removed_bytes += b

        if args.strip_boot_anim:
            c, b = remove_dir_tree(sq_dir / BOOT_ANIM_DIR_REL)
            removed_count += c
            removed_bytes += b

        if args.strip_stock_klipper:
            for rel in STOCK_KLIPPER_REMOVE_DIRS:
                c, b = remove_dir_tree(sq_dir / rel)
                removed_count += c
                removed_bytes += b

        # Disable auto_uvc.sh launch in USB hotplug while preserving /dev/v4l/by-id symlinks
        v4l_hotplug = sq_dir / "etc" / "hotplug.d" / "usb" / "60-v4l"
        if v4l_hotplug.is_file():
            v4l_hotplug.write_text(
                patch_v4l_hotplug_text(v4l_hotplug.read_text(encoding="utf-8", errors="replace")),
                encoding="utf-8",
                newline="\n",
            )

        # 4. Disable Creality & unused init scripts in etc/rc.d
        rc_dir = sq_dir / "etc" / "rc.d"
        disable_svcs = list(DISABLE_SERVICES)
        if args.strip_boot_anim:
            disable_svcs.append("play")
        if rc_dir.is_dir():
            for p in list(rc_dir.iterdir()):
                for svc in disable_svcs:
                    if re.match(rf"^[SK]\d\d{re.escape(svc)}$", p.name):
                        p.unlink()
                        break

        # 5. Install & enable /etc/init.d/wifi-open and /etc/init.d/tune-open
        init_dir = sq_dir / "etc" / "init.d"
        init_dir.mkdir(parents=True, exist_ok=True)
        rc_dir.mkdir(parents=True, exist_ok=True)

        def _install_init(src: Path, name: str, start_pri: str, stop_pri: str) -> None:
            dst = init_dir / name
            shutil.copy2(src, dst)
            dst.chmod(0o755)
            for prefix in (f"S{start_pri}", f"K{stop_pri}"):
                link = rc_dir / f"{prefix}{name}"
                if link.is_symlink() or link.exists():
                    link.unlink()
                os.symlink(f"../init.d/{name}", link)

        _install_init(wifi_init, "wifi-open", "21", "98")
        _install_init(tune_init, "tune-open", "85", "10")

        # 6. Install eMMC wear-reduction sysctl config and optimize /etc/config/fstab
        sysctl_conf = sq_dir / "etc" / "sysctl.d" / "99-k2-openklipper.conf"
        sysctl_conf.parent.mkdir(parents=True, exist_ok=True)
        sysctl_conf.write_text(SYSCTL_CONTENT, encoding="utf-8", newline="\n")
        sysctl_conf.chmod(0o644)

        fstab_cfg = sq_dir / "etc" / "config" / "fstab"
        if fstab_cfg.is_file():
            fstab_cfg.write_text(
                rewrite_fstab_text(fstab_cfg.read_text(encoding="utf-8", errors="replace")),
                encoding="utf-8",
                newline="\n",
            )

        # 7. Replace Aliyun / China NTP servers with OpenWrt pool
        sys_cfg = sq_dir / "etc" / "config" / "system"
        if sys_cfg.is_file():
            sys_cfg.write_text(
                rewrite_ntp_text(sys_cfg.read_text(encoding="utf-8", errors="replace")),
                encoding="utf-8",
                newline="\n",
            )

        # 8. Add Creality Cloud / Aliyun sinkhole to /etc/hosts
        hosts = sq_dir / "etc" / "hosts"
        base_hosts = hosts.read_text(encoding="utf-8", errors="replace") if hosts.is_file() else "127.0.0.1 localhost"
        hosts.write_text(apply_hosts_sinkhole_text(base_hosts), encoding="utf-8", newline="\n")

        # 9. Ensure Dropbear SSH enabled (+ optional pubkey & password lockout)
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
            db_text = db_cfg.read_text(encoding="utf-8", errors="replace") if db_cfg.is_file() else ""
            db_cfg.write_text(rewrite_dropbear_password_off_text(db_text), encoding="utf-8", newline="\n")

        # 9b. Add mainline brcmfmac firmware symlinks if stock Broadcom blobs exist
        fw_dir = sq_dir / "lib" / "firmware"
        if (fw_dir / "fw_bcm43456c5_ag.bin").is_file():
            brcm_dir = fw_dir / "brcm"
            brcm_dir.mkdir(parents=True, exist_ok=True)
            for dst_name, src_target in (
                ("brcmfmac43456-sdio.bin", "../fw_bcm43456c5_ag.bin"),
                ("brcmfmac43456-sdio.txt", "../nvram_ap6256.txt"),
            ):
                if (fw_dir / src_target.lstrip("./")).is_file():
                    lp = brcm_dir / dst_name
                    if lp.is_symlink() or lp.exists():
                        lp.unlink()
                    os.symlink(src_target, lp)

        # 10. Write image release metadata marker
        flags = []
        if not args.keep_ffmpeg:
            flags.append("no-ffmpeg")
        if args.strip_cjk_font:
            flags.append("no-cjk-font")
        if args.strip_boot_anim:
            flags.append("no-boot-anim")
        if args.strip_stock_klipper:
            flags.append("no-stock-klipper")
        if omitted_uboot:
            flags.append("omit-uboot")
        if custom_kernel:
            flags.append("custom-kernel")
        release_marker = sq_dir / "etc" / "k2-openklipper-image-release"
        release_marker.write_text(
            "\n".join([
                "IMAGE_TYPE=k2-openklipper-stripped",
                f"BASE_VERSION={base_version}",
                f"STRIP_FLAGS={','.join(flags) or 'base'}",
                "",
            ]),
            encoding="utf-8",
            newline="\n",
        )
        release_marker.chmod(0o644)

        # 11. Repack SquashFS with exact stock 5.4.61 geometry & special entries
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
        if new_rootfs_size > MAX_ROOTFS_BYTES:
            sys.exit(
                f"ERROR: repacked rootfs ({new_rootfs_size / (1024*1024):.2f} MiB) "
                f"exceeds 300 MiB rootfsA/rootfsB partition capacity"
            )

        # 12. Regenerate cpio_item_md5 in exact stock format
        md5_lines = []
        for name in order:
            if name == "cpio_item_md5":
                continue
            md5_lines.append(f"{md5_file(cpio_dir / name)}  {name}")
        md5_path.write_text("\n".join(md5_lines) + "\n", encoding="utf-8", newline="\n")

        # 13. Rebuild SVR4 CRC CPIO with sw-description FIRST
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
    print(f"  Profile flags:   {', '.join(flags) or 'base'}")
    print(f"  Removed:         {removed_count} files ({removed_bytes / (1024*1024):.2f} MiB uncompressed)")
    print(f"  SquashFS rootfs: {orig_rootfs_size / (1024*1024):.2f} MiB -> {new_rootfs_size / (1024*1024):.2f} MiB (limit 300 MiB)")
    print(f"  Bootloader:      {'OMITTED from OTA (safe)' if omitted_uboot else 'INCLUDED (awuboot)'}")
    print(f"  Output .img:     {out_img.stat().st_size / (1024*1024):.2f} MiB")
    print("\nTo validate on the printer BEFORE flashing (strictly read-only dry-run):")
    print(f"  swupdate -c -i /mnt/UDISK/{out_img.name}")
    print(f"  swupdate -n -v -i /mnt/UDISK/{out_img.name} -e stable,now_A_next_B   # (or now_B_next_A)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
