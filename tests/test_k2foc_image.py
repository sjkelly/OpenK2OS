import importlib.util
import struct
import unittest
from pathlib import Path


def _load_k2foc_image():
    repo_root = Path(__file__).resolve().parent.parent
    mod_path = repo_root / "tools" / "motor" / "k2foc_image.py"
    spec = importlib.util.spec_from_file_location("k2foc_image", mod_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestK2FocImage(unittest.TestCase):
    def _make_synthetic_raw_bin(self, total_size: int = 0x400) -> bytes:
        buf = bytearray(total_size)
        # +0x000: `j +0x220` (`jal x0, 0x220` -> `0x2200006f`)
        struct.pack_into("<I", buf, 0x000, 0x2200_006F)
        for i in range(12):
            struct.pack_into("<I", buf, 0x004 + i * 4, 0x0000_0013)
        struct.pack_into("<I", buf, 0x034, 0x0010_0073)
        # Populate Mode-3 vectors on `0x0000_3000` I-Code alias
        for idx in (2, 3, 5, 12, 14, 39, 41, 45):
            struct.pack_into("<I", buf, 0x038 + idx * 4, 0x0000_3240)
        buf[0x200:0x20C] = b"k2foc_03_023"
        return bytes(buf)

    def test_stamp_inspect_and_dry_run_dfu_plan(self):
        k2foc_image = _load_k2foc_image()
        raw = self._make_synthetic_raw_bin(1024)
        stamped = k2foc_image.stamp_image(raw)
        info = k2foc_image.inspect_image(stamped)
        self.assertEqual(info["size_bytes"], 1024)
        self.assertTrue(info["strict_12nop_ebreak_entry"])
        self.assertEqual(info["header"]["version_tag_ascii"], "k2foc_03_023")
        self.assertTrue(info["header"]["len_matches_file"])
        self.assertTrue(info["header"]["crc16_matches_modbus"])
        self.assertTrue(info["header"]["reserved_tail_all_zero"])
        self.assertGreater(info["guard_bytes_before_identity_0x08022b00"], 90_000)

        plan = k2foc_image.generate_bench_dfu_plan(stamped, addr=0x81, chunk_size=48)
        self.assertEqual(plan["mode"], "dry_run_bench_only")
        self.assertEqual(plan["total_data_frames"], 22)
        self.assertTrue(plan["frames"]["1_enter_bootloader_0x0b"].startswith("f781"))

    def test_rejects_oversized_or_bad_vector_image(self):
        k2foc_image = _load_k2foc_image()
        oversized = self._make_synthetic_raw_bin(k2foc_image.MAX_APP_BYTES + 4)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(oversized)

        bad_vec = bytearray(self._make_synthetic_raw_bin(1024))
        struct.pack_into("<I", bad_vec, 0x038 + 41 * 4, 0x2000_2100)  # SRAM address invalid
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(bad_vec))


if __name__ == "__main__":
    unittest.main()
