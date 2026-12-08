"""Unit tests for kernel/mkbootimg.py Android bootimg v2 packer."""

import importlib.util
import struct
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MKBOOTIMG_SCRIPT = ROOT / "kernel" / "mkbootimg.py"
HAVE_MKBOOTIMG = MKBOOTIMG_SCRIPT.is_file()


def _load_mkbootimg():
    spec = importlib.util.spec_from_file_location("mkbootimg", MKBOOTIMG_SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@unittest.skipUnless(HAVE_MKBOOTIMG, "kernel/mkbootimg.py not present in assembled test-tree")
class TestAndroidBootImgV2(unittest.TestCase):
    def test_header_matches_stock_k2plus_geometry(self):
        mod = _load_mkbootimg()
        fake_zimage = b"\x00" * 0x24 + struct.pack("<I", 0x016F2818) + b"\xaa" * 5000
        fake_dtb = b"\xd0\x0d\xfe\xed" + struct.pack(">I", 64) + b"\x00" * 56
        combined = fake_zimage + fake_dtb

        img = mod.build_android_bootimg_v2(kernel_bytes=combined, dtb_bytes=fake_dtb)
        self.assertEqual(img[:8], b"ANDROID!")
        (
            k_sz, k_addr, r_sz, r_addr, s_sz, s_addr, tags_addr,
            page_sz, hdr_ver, os_ver,
        ) = struct.unpack("<10I", img[8:48])
        self.assertEqual(k_sz, len(combined))
        self.assertEqual(k_addr, 0x40008000)
        self.assertEqual(r_sz, 0)
        self.assertEqual(r_addr, 0x41000000)
        self.assertEqual(s_sz, 0)
        self.assertEqual(s_addr, 0x40F00000)
        self.assertEqual(tags_addr, 0x40000100)
        self.assertEqual(page_sz, 2048)
        self.assertEqual(hdr_ver, 2)
        self.assertEqual(img[48:64].rstrip(b"\x00"), b"sun8i_arm")

        rec_sz, rec_off, hdr_sz, dtb_sz, dtb_addr = struct.unpack("<IQIIQ", img[1632:1660])
        self.assertEqual(rec_sz, 0)
        self.assertEqual(rec_off, 0)
        self.assertEqual(hdr_sz, 1660)
        self.assertEqual(dtb_sz, len(fake_dtb))
        self.assertEqual(dtb_addr, 0x41187A00)

        # Kernel payload starts at page 1 (offset 2048)
        self.assertEqual(img[2048 : 2048 + len(combined)], combined)
        # DTB section starts on page boundary after kernel payload
        dtb_off = 2048 + mod.align_up(len(combined), 2048)
        self.assertEqual(img[dtb_off : dtb_off + len(fake_dtb)], fake_dtb)

    def test_rejects_oversized_kernel(self):
        mod = _load_mkbootimg()
        with self.assertRaises(ValueError):
            mod.build_android_bootimg_v2(kernel_bytes=b"\x00" * (16 * 1024 * 1024))

    def test_cli_append_dtb(self):
        mod = _load_mkbootimg()
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            z = work / "zImage"
            d = work / "board.dtb"
            out = work / "boot.img"
            z.write_bytes(b"ZIMG" * 1024)
            d.write_bytes(b"\xd0\x0d\xfe\xed" + b"\x00" * 124)
            import subprocess, sys
            res = subprocess.run(
                [sys.executable, str(MKBOOTIMG_SCRIPT), "--kernel", str(z), "--dtb", str(d), "--append-dtb", "--output", str(out)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, res.stderr + res.stdout)
            blob = out.read_bytes()
            self.assertEqual(blob[:8], b"ANDROID!")
            k_sz = struct.unpack("<I", blob[8:12])[0]
            self.assertEqual(k_sz, z.stat().st_size + d.stat().st_size)


if __name__ == "__main__":
    unittest.main()
