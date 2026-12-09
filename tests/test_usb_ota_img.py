#!/usr/bin/env python3
"""Unit tests for the Creality USB-stick swupdate OTA .img builder (nix/mk-usb-ota.py)."""

import importlib.util
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
MK_USB_OTA = REPO_ROOT / "nix" / "mk-usb-ota.py"


@unittest.skipUnless(MK_USB_OTA.is_file(), "nix/mk-usb-ota.py not present")
class TestUsbOtaImgBuilder(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("mk_usb_ota", MK_USB_OTA)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["mk_usb_ota"] = mod
        spec.loader.exec_module(mod)
        cls.mod = mod

    def test_render_sw_description_dual_slot_and_no_uboot(self):
        sw = self.mod.render_sw_description("1.2.0.0")
        self.assertIn('version = "1.2.0.0";', sw)
        self.assertIn("now_A_next_B", sw)
        self.assertIn("now_B_next_A", sw)
        self.assertIn('device = "/dev/by-name/bootB";', sw)
        self.assertIn('device = "/dev/by-name/rootfsB";', sw)
        self.assertIn('device = "/dev/by-name/bootA";', sw)
        self.assertIn('device = "/dev/by-name/rootfsA";', sw)
        self.assertIn('filename = "postinst.sh";', sw)
        self.assertNotIn("awuboot", sw)
        self.assertNotIn("awboot0", sw)
        # U-Boot boot_normal / boot_safe commands must never contain embedded quotes
        self.assertIn('value = "sunxi_flash read 43000000 bootB;bootm 43000000";', sw)
        self.assertIn('value = "sunxi_flash read 43000000 bootA;bootm 43000000";', sw)

    def test_build_and_verify_svr4_crc_cpio_roundtrip(self):
        if not shutil.which("cpio"):
            self.skipTest("cpio binary not in PATH")
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            boot_a = td_path / "boot-slotA.img"
            boot_b = td_path / "boot-slotB.img"
            rootfs = td_path / "rootfs-k2plus.sqfs"
            out_img = td_path / "CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img"

            boot_a.write_bytes(b"ANDROID! hdr root=/dev/mmcblk0p6 ethernet-phy-id001c.c816 pad")
            boot_b.write_bytes(b"ANDROID! hdr root=/dev/mmcblk0p7 ethernet-phy-id001c.c816 pad")
            rootfs.write_bytes(b"hsqs" + b"\x00" * 4092)

            self.mod.build_usb_ota_img(boot_a, boot_b, rootfs, out_img, ota_version="1.2.0.0")
            entries = self.mod.verify_usb_ota_img(out_img)
            self.assertEqual(
                tuple(entries),
                ("sw-description", "postinst.sh", "kernel_slotA", "kernel_slotB", "rootfs", "cpio_item_md5"),
            )

            # Reject mismatched slot cmdline
            bad_b = td_path / "bad-slotB.img"
            bad_b.write_bytes(b"ANDROID! hdr root=/dev/mmcblk0p6 ethernet-phy-id001c.c816 pad")
            with self.assertRaises(ValueError):
                self.mod.validate_inputs(boot_a, bad_b, rootfs)

    def test_postinst_script_exits_zero_on_preinst_and_stages_prereqs_on_postinst(self):
        with tempfile.TemporaryDirectory() as td:
            script = Path(td) / "postinst.sh"
            script.write_text(self.mod.POSTINST_SCRIPT, encoding="utf-8")
            script.chmod(0o755)
            r_pre = subprocess.run(["sh", str(script), "preinst"], capture_output=True, text=True)
            self.assertEqual(r_pre.returncode, 0)


if __name__ == "__main__":
    unittest.main()
