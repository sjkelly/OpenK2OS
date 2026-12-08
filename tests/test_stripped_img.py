"""Unit & end-to-end tests for nix/build-stripped-img.py and nix/inspect-img.py."""

import hashlib
import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILDER_SCRIPT = ROOT / "nix" / "build-stripped-img.py"
INSPECT_SCRIPT = ROOT / "nix" / "inspect-img.py"
HAVE_NIX_SCRIPTS = BUILDER_SCRIPT.is_file() and INSPECT_SCRIPT.is_file()
HAVE_IMG_TOOLS = bool(shutil.which("cpio") and shutil.which("mksquashfs") and shutil.which("unsquashfs"))


def _load_builder():
    spec = importlib.util.spec_from_file_location("build_stripped_img", BUILDER_SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


SAMPLE_SW_DESC = """\
software =
{
    version = "1.1.8.0";
    description = "Firmware update for T113 Project";

    stable = {
        now_A_next_B = {
            images: (
                {
                    filename = "kernel";
                    device = "/dev/by-name/bootB";
                    installed-directly = true;
                },
                {
                    filename = "rootfs";
                    device = "/dev/by-name/rootfsB";
                    installed-directly = true;
                },
                {
                    filename = "uboot";
                    type = "awuboot";
                },/*
                {
                    filename = "boot0";
                    type = "awboot0";
                }*/
            );
            bootenv: (
                { name = "boot_partition"; value = "bootB"; },
                { name = "root_partition"; value = "rootfsB"; },
                { name = "version"; value = "1.1.8.0"; }
            );
        };

        now_B_next_A = {
            images: (
                {
                    filename = "kernel";
                    device = "/dev/by-name/bootA";
                    installed-directly = true;
                },
                {
                    filename = "rootfs";
                    device = "/dev/by-name/rootfsA";
                    installed-directly = true;
                },
                {
                    filename = "uboot";
                    type = "awuboot";
                },/*
                {
                    filename = "boot0";
                    type = "awboot0";
                }*/
            );
            bootenv: (
                { name = "boot_partition"; value = "bootA"; },
                { name = "root_partition"; value = "rootfsA"; },
                { name = "version"; value = "1.1.8.0"; }
            );
        };
    };
}
"""

SAMPLE_FSTAB = """\
config 'global'
\toption\tanon_mount\t'0'

config 'mount'
\toption\ttarget\t\t'/boot'
\toption\tdevice\t\t'/dev/by-name/boot'
\toption\toptions\t\t'ro,sync'
\toption\tenabled\t\t'1'

config 'mount'
\toption\ttarget\t\t'/mnt/UDISK'
\toption\tdevice\t\t'/dev/by-name/UDISK'
\toption\toptions\t\t'rw,sync'
\toption\tenabled\t\t'1'

config 'mount'
\toption\ttarget\t\t'/overlay'
\toption\tdevice\t\t'/dev/by-name/rootfs_data'
\toption\toptions\t\t'rw,sync'
\toption\tenabled\t\t'1'

config 'mount'
\toption\ttarget\t\t'/mnt/exUDISK'
\toption\tdevice\t\t'/dev/sda1'
\toption\toptions\t\t'rw,async'
\toption\tenabled\t\t'1'
"""


def _md5(path: Path) -> str:
    return hashlib.md5(path.read_bytes()).hexdigest()


def _create_mock_stock_img(out_path: Path) -> None:
    """Create a realistic minimal Creality CPIO + SquashFS OTA .img."""
    with tempfile.TemporaryDirectory(prefix="okl-mock-img-") as td:
        work = Path(td)
        sq = work / "sq"
        files = {
            "lib/libc-2.29.so": b"fake-glibc",
            "etc/hosts": b"127.0.0.1 localhost\n",
            "etc/config/fstab": SAMPLE_FSTAB.encode(),
            "etc/config/system": (
                b"config system\n\toption hostname 'K2Plus'\n\n"
                b"config timeserver 'ntp'\n"
                b"\tlist server 'ntp5.aliyun.com'\n"
                b"\tlist server '0.cn.pool.ntp.org'\n"
                b"\toption enable '1'\n"
            ),
            "etc/config/dropbear": (
                b"config dropbear\n\toption PasswordAuth 'on'\n"
                b"\toption RootPasswordAuth 'on'\n\toption Port '22'\n"
            ),
            "etc/init.d/app": b'#!/bin/sh\nAPP_LIST="\n$BIN_PATH/$APP_SERVER\n"\n',
            "etc/init.d/dropbear": b"#!/bin/sh\n",
            "etc/init.d/play": b"#!/bin/sh\n",
            "etc/hotplug.d/usb/60-v4l": (
                b'if [ "$DEVICENAME" = "3-1:1.0" ]; then\n'
                b'    ln -s /dev/$node /dev/v4l/by-id/main-$node\n'
                b'    MDEV=main-$node ACTION=add /usr/bin/auto_uvc.sh &\n'
                b'fi\n'
            ),
            "usr/bin/app-server": b"x" * 2048,
            "usr/bin/display-server": b"x" * 4096,
            "usr/bin/ffmpeg": b"x" * 2048,
            "usr/lib/libcrealitycloud.so": b"x" * 1024,
            "usr/lib/libopencv_core.so.4.1.2": b"x" * 1024,
            "usr/lib/libavcodec.so.58.91.100": b"x" * 2048,
            "usr/lib/libx264.so.161": b"x" * 1024,
            "usr/lib/yolov5/model.bin": b"y" * 4096,
            "usr/share/fluidd/index.html": b"<html>fluidd</html>",
            "usr/share/klipper/gcodes/F008/3DBenchy.gcode": b"G28\n" * 500,
            "usr/share/klipper/docs/README.md": b"docs",
            "usr/share/klipper/fw/F008/mcu0_140_G32-mcu0_022_000.bin": b"fwbin",
            "usr/share/klipper/klippy/klippy.py": b"# stock klippy",
            "usr/share/klipper/config/printer.cfg": b"# stock cfg",
            "usr/share/moonraker/components/file_manager/metadata.py": (
                b"'SuperSlicer': r\"SuperSlicer\\s(.*)\\son\",\n"
            ),
            "usr/share/moonraker/components/webcam.py": (
                b'return {k: v for k, v in self.__dict__.items() if k[0] != "_"}\n'
            ),
            "etc/sysConfig/UIResource/logo.png": b"pngdata",
            "etc/sysConfig/audio/beep.wav": b"wavdata",
            "etc/sysConfig/defData/material/F008_material_database.json": b"{}",
            "etc/sysConfig/defData/Auto_pressure_advance_multi.gcode": b"G1 X0\n",
            "etc/sysConfig/defData/SourceHanSansCN-Normal.otf": b"font" * 1024,
            "usr/res/boot-play/boot.mp3": b"mp3data",
        }
        for rel, content in files.items():
            p = sq / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(content)

        rc = sq / "etc" / "rc.d"
        rc.mkdir(parents=True, exist_ok=True)
        for link, target in (
            ("S99app", "../init.d/app"),
            ("K01app", "../init.d/app"),
            ("S56moonraker", "../init.d/moonraker"),
            ("S55klipper", "../init.d/klipper"),
            ("S01play", "../init.d/play"),
            ("K98play", "../init.d/play"),
            ("S19dropbear", "../init.d/dropbear"),
            ("S13mcu_update", "../init.d/mcu_update"),
        ):
            os.symlink(target, rc / link)

        (sq / "dev").mkdir(exist_ok=True)
        (sq / "tmp").mkdir(exist_ok=True)
        os.chmod(sq / "tmp", 0o1777)

        pseudo = work / "pseudo.txt"
        pseudo.write_text("dev/console c 600 0 0 5 1\n", encoding="utf-8")

        cpio_dir = work / "cpio"
        cpio_dir.mkdir()
        (cpio_dir / "sw-description").write_text(SAMPLE_SW_DESC, encoding="utf-8")
        (cpio_dir / "uboot").write_bytes(b"MOCK-UBOOT-TOC1" * 64)
        (cpio_dir / "kernel").write_bytes(b"ANDROID!" + b"\x00" * 4096)

        subprocess.run(
            [
                "mksquashfs",
                str(sq),
                str(cpio_dir / "rootfs"),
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

        order = ["sw-description", "uboot", "kernel", "rootfs", "cpio_item_md5"]
        md5_lines = [f"{_md5(cpio_dir / m)}  {m}" for m in order if m != "cpio_item_md5"]
        (cpio_dir / "cpio_item_md5").write_text("\n".join(md5_lines) + "\n", encoding="utf-8")

        with out_path.open("wb") as fout:
            subprocess.run(
                ["cpio", "-H", "crc", "-o", "--quiet"],
                input=("\n".join(order) + "\n").encode("utf-8"),
                stdout=fout,
                cwd=str(cpio_dir),
                check=True,
            )


@unittest.skipUnless(HAVE_NIX_SCRIPTS, "nix/ scripts not present in assembled test-tree")
class TestStrippedImgHelpers(unittest.TestCase):
    def test_strip_uboot_from_sw_description(self):
        mod = _load_builder()
        out = mod.strip_uboot_from_sw_description(SAMPLE_SW_DESC)
        self.assertNotIn('"uboot"', out)
        self.assertNotIn("awuboot", out)
        self.assertIn('filename = "kernel"', out)
        self.assertIn('filename = "rootfs"', out)
        self.assertIn('"/dev/by-name/rootfsB"', out)
        self.assertIn('"/dev/by-name/rootfsA"', out)
        # Ensure no stray double commas or broken syntax before comment
        self.assertNotIn(",,", out)

    def test_rewrite_fstab_only_updates_udisk_and_overlay(self):
        mod = _load_builder()
        out = mod.rewrite_fstab_text(SAMPLE_FSTAB)
        self.assertIn("'rw,noatime,nodiratime,commit=60,data=ordered'", out)
        self.assertIn("'rw,noatime,nodiratime,commit=60'", out)
        self.assertIn("'ro,sync'", out)
        self.assertIn("'rw,async'", out)
        # Idempotent on second application
        self.assertEqual(mod.rewrite_fstab_text(out), out)


@unittest.skipUnless(
    HAVE_NIX_SCRIPTS and HAVE_IMG_TOOLS,
    "requires nix/ scripts + cpio + mksquashfs + unsquashfs",
)
class TestStrippedImgEndToEnd(unittest.TestCase):
    def _unpack_img(self, img: Path, dest: Path) -> tuple[list[str], Path]:
        order = subprocess.run(
            ["cpio", "-it"],
            input=img.read_bytes(),
            capture_output=True,
            check=True,
        ).stdout.decode().splitlines()
        order = [l.strip() for l in order if l.strip()]
        cpio_dir = dest / "cpio"
        cpio_dir.mkdir(parents=True)
        with img.open("rb") as fin:
            subprocess.run(
                ["cpio", "-idmu", "--no-absolute-filenames"],
                stdin=fin,
                cwd=str(cpio_dir),
                check=True,
                capture_output=True,
            )
        sq_dir = dest / "sq"
        subprocess.run(
            ["unsquashfs", "-q", "-no-xattrs", "-excludes", "-d", str(sq_dir), str(cpio_dir / "rootfs"), "dev/console"],
            check=True,
        )
        return order, sq_dir

    def test_default_stripped_image_and_inspect(self):
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            stock = work / "stock.img"
            stripped = work / "stripped.img"
            _create_mock_stock_img(stock)

            res = subprocess.run(
                [sys.executable, str(BUILDER_SCRIPT), str(stock), str(stripped)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, res.stderr + res.stdout)

            order, sq = self._unpack_img(stripped, work / "out")
            self.assertEqual(order[0], "sw-description")
            self.assertNotIn("uboot", order)
            self.assertIn("kernel", order)
            self.assertIn("rootfs", order)

            # Removed Creality & bloat artifacts
            for gone in (
                "usr/bin/app-server",
                "usr/bin/display-server",
                "usr/bin/ffmpeg",
                "usr/lib/libcrealitycloud.so",
                "usr/lib/libopencv_core.so.4.1.2",
                "usr/lib/libavcodec.so.58.91.100",
                "usr/lib/libx264.so.161",
                "usr/lib/yolov5",
                "usr/share/fluidd",
                "usr/share/klipper/docs",
                "etc/sysConfig/UIResource",
                "etc/sysConfig/audio",
                "etc/sysConfig/defData/material",
                "etc/sysConfig/defData/Auto_pressure_advance_multi.gcode",
            ):
                self.assertFalse((sq / gone).exists(), f"Expected removed: {gone}")

            # Preserved essential & optional-keep artifacts
            self.assertTrue((sq / "usr/share/klipper/gcodes").is_dir())
            self.assertEqual(list((sq / "usr/share/klipper/gcodes").iterdir()), [])
            self.assertTrue((sq / "usr/share/klipper/fw/F008/mcu0_140_G32-mcu0_022_000.bin").is_file())
            self.assertTrue((sq / "etc/sysConfig/defData/SourceHanSansCN-Normal.otf").is_file())
            self.assertTrue((sq / "usr/res/boot-play/boot.mp3").is_file())
            self.assertTrue((sq / "etc/init.d/app").is_file())

            # Services & hardening parity
            self.assertTrue((sq / "etc/init.d/wifi-open").is_file())
            self.assertTrue((sq / "etc/rc.d/S21wifi-open").is_symlink())
            self.assertTrue((sq / "etc/init.d/tune-open").is_file())
            self.assertTrue((sq / "etc/rc.d/S85tune-open").is_symlink())
            self.assertTrue((sq / "etc/rc.d/S19dropbear").is_symlink())
            self.assertTrue((sq / "etc/rc.d/S13mcu_update").is_symlink())
            self.assertFalse((sq / "etc/rc.d/S99app").exists())
            self.assertFalse((sq / "etc/rc.d/S56moonraker").exists())
            self.assertFalse((sq / "etc/rc.d/S55klipper").exists())
            self.assertTrue((sq / "etc/rc.d/S01play").is_symlink())
            self.assertTrue((sq / "etc/sysctl.d/99-k2-openklipper.conf").is_file())
            self.assertIn("commit=60,data=ordered", (sq / "etc/config/fstab").read_text())
            self.assertNotIn("aliyun", (sq / "etc/config/system").read_text())
            self.assertIn("BEGIN K2-OPENKLIPPER SINKHOLE", (sq / "etc/hosts").read_text())
            v4l_text = (sq / "etc/hotplug.d/usb/60-v4l").read_text()
            self.assertIn("K2-OPENKLIPPER-DISABLED", v4l_text)
            self.assertIn("DEVPATH#*4101000.", v4l_text)
            self.assertIn("IMAGE_TYPE=k2-openklipper-stripped", (sq / "etc/k2-openklipper-image-release").read_text())

            # inspect-img.py succeeds and validates MD5s
            insp = subprocess.run(
                [sys.executable, str(INSPECT_SCRIPT), str(stripped)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(insp.returncode, 0, insp.stderr + insp.stdout)
            self.assertNotIn("MISMATCH", insp.stdout)
            self.assertIn("OMITTED (bootloader untouched)", insp.stdout)
            self.assertIn("Creality binaries present (0/27)", insp.stdout)
            self.assertIn("async/noatime/commit=60", insp.stdout)

    def test_full_debloat_and_ssh_lockdown(self):
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            stock = work / "stock.img"
            stripped = work / "full-stripped.img"
            pubkey = work / "id_ed25519.pub"
            pubkey.write_text("ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAITestKeyDataForUnitTestsOnly test@k2\n")
            _create_mock_stock_img(stock)

            # Refusal guard: --disable-ssh-password without --ssh-pubkey
            bad = subprocess.run(
                [sys.executable, str(BUILDER_SCRIPT), str(stock), str(stripped), "--disable-ssh-password"],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(bad.returncode, 0)

            # Full debloat + key-only SSH
            res = subprocess.run(
                [
                    sys.executable,
                    str(BUILDER_SCRIPT),
                    str(stock),
                    str(stripped),
                    "--strip-cjk-font",
                    "--strip-boot-anim",
                    "--strip-stock-klipper",
                    "--ssh-pubkey",
                    str(pubkey),
                    "--disable-ssh-password",
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, res.stderr + res.stdout)

            _, sq = self._unpack_img(stripped, work / "out")
            self.assertFalse((sq / "etc/sysConfig/defData/SourceHanSansCN-Normal.otf").exists())
            self.assertFalse((sq / "usr/res/boot-play").exists())
            self.assertFalse((sq / "etc/rc.d/S01play").exists())
            self.assertFalse((sq / "usr/share/klipper/klippy").exists())
            self.assertFalse((sq / "usr/share/moonraker").exists())
            # MCU fw & installer anchor still preserved!
            self.assertTrue((sq / "usr/share/klipper/fw/F008/mcu0_140_G32-mcu0_022_000.bin").is_file())
            self.assertTrue((sq / "etc/init.d/app").is_file())
            self.assertIn("AAAAC3NzaC1lZDI1NTE5", (sq / "etc/dropbear/authorized_keys").read_text())
            db_cfg = (sq / "etc/config/dropbear").read_text()
            self.assertIn("option PasswordAuth 'off'", db_cfg)
            self.assertIn("option RootPasswordAuth 'off'", db_cfg)

            insp = subprocess.run(
                [sys.executable, str(INSPECT_SCRIPT), str(stripped)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(insp.returncode, 0, insp.stderr + insp.stdout)
            self.assertIn("Stock bloat present: NONE", insp.stdout)

    def test_keep_ffmpeg_and_include_uboot(self):
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            stock = work / "stock.img"
            stripped = work / "keep.img"
            _create_mock_stock_img(stock)

            res = subprocess.run(
                [
                    sys.executable,
                    str(BUILDER_SCRIPT),
                    str(stock),
                    str(stripped),
                    "--keep-ffmpeg",
                    "--include-uboot",
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, res.stderr + res.stdout)

            order, sq = self._unpack_img(stripped, work / "out")
            self.assertIn("uboot", order)
            self.assertTrue((sq / "usr/bin/ffmpeg").is_file())
            self.assertTrue((sq / "usr/lib/libavcodec.so.58.91.100").is_file())


if __name__ == "__main__":
    unittest.main()
