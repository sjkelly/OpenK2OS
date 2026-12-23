"""Unit tests for k2belt-fw (CH32V003) and k2rfid-fw (GD32E230) image stampers,
manifests, and safety verifiers."""

from __future__ import annotations

import json
import struct
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "belt"))
sys.path.insert(0, str(ROOT / "tools" / "rfid"))

import k2belt_image  # noqa: E402
import k2rfid_image  # noqa: E402


class TestK2BeltAndRfidImages(unittest.TestCase):
    def test_belt_stamp_inspect_and_7168b_cal_wall(self) -> None:
        raw = bytearray(1024)
        struct.pack_into("<I", raw, 0x000, 0x2200_006F)  # j +0x220
        for idx in (2, 3, 32, 38):
            struct.pack_into("<I", raw, idx * 4, 0x0000_2220)
        stamped = k2belt_image.stamp_image(bytes(raw), tag="k2b0_023_001")
        info = k2belt_image.inspect_image(stamped)
        self.assertEqual(info["header"]["version_tag_ascii"], "k2b0_023_001")
        self.assertTrue(info["header"]["crc16_matches_buypass"])
        self.assertTrue(info["header"]["len_matches_file"])
        self.assertEqual(info["guard_bytes_before_cal_0x08003c00"], 7168 - 1024)

        # Reject any image crossing the 7,168 B (0x1C00) wall protecting 0x0800_3C00!
        oversized = bytearray(7172)
        struct.pack_into("<I", oversized, 0x000, 0x2200_006F)
        for idx in (2, 3, 32, 38):
            struct.pack_into("<I", oversized, idx * 4, 0x0000_2220)
        with self.assertRaises(ValueError):
            k2belt_image.stamp_image(bytes(oversized), tag="k2b0_023_001")

    def test_rfid_stamp_inspect_and_vector_guards(self) -> None:
        raw = bytearray(1024)
        struct.pack_into("<I", raw, 0x000, 0x2000_2000)
        for idx in range(1, 48):
            struct.pack_into("<I", raw, idx * 4, 0x0800_3221)
        stamped = k2rfid_image.stamp_image(bytes(raw), tag="k2r0_010_001")
        info = k2rfid_image.inspect_image(stamped)
        self.assertEqual(info["header"]["version_tag_ascii"], "k2r0_010_001")
        self.assertTrue(info["header"]["crc16_matches_buypass"])
        self.assertTrue(info["header"]["len_matches_file"])
        self.assertEqual(info["initial_msp"], "0x20002000")

        # Reject out-of-range MSP (> 8 KiB GD32E230 SRAM)
        bad_msp = bytearray(raw)
        struct.pack_into("<I", bad_msp, 0x000, 0x2000_8000)
        with self.assertRaises(ValueError):
            k2rfid_image.stamp_image(bytes(bad_msp), tag="k2r0_010_001")

    def test_assembled_firmware_assets_if_present(self) -> None:
        belt_bin = ROOT / "firmware" / "k2belt" / "k2belt-ch32v003.bin"
        belt_man = ROOT / "firmware" / "k2belt" / "k2belt-ch32v003.manifest.json"
        if belt_bin.is_file():
            info = k2belt_image.inspect_image(belt_bin.read_bytes())
            self.assertEqual(info["header"]["version_tag_ascii"], "k2b0_023_001")
            self.assertTrue(info["header"]["crc16_matches_buypass"])
            self.assertLessEqual(info["size_bytes"], 7168)
            self.assertTrue(belt_man.is_file())
            man = json.loads(belt_man.read_text(encoding="utf-8"))
            self.assertEqual(man["size_bytes"], info["size_bytes"])

        rfid_bin = ROOT / "firmware" / "k2rfid" / "k2rfid-gd32e230.bin"
        rfid_man = ROOT / "firmware" / "k2rfid" / "k2rfid-gd32e230.manifest.json"
        if rfid_bin.is_file():
            info = k2rfid_image.inspect_image(rfid_bin.read_bytes())
            self.assertEqual(info["header"]["version_tag_ascii"], "k2r0_010_001")
            self.assertTrue(info["header"]["crc16_matches_buypass"])
            self.assertLessEqual(info["size_bytes"], 48 * 1024)
            self.assertTrue(rfid_man.is_file())
            man = json.loads(rfid_man.read_text(encoding="utf-8"))
            self.assertEqual(man["size_bytes"], info["size_bytes"])


if __name__ == "__main__":
    unittest.main()
