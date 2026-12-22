import contextlib
import importlib.util
import io
import json
import struct
import tempfile
import unittest
from pathlib import Path
from unittest import mock


def _load_module(name: str, rel_path: str):
    repo_root = Path(__file__).resolve().parent.parent
    mod_path = repo_root / rel_path
    spec = importlib.util.spec_from_file_location(name, mod_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestK2FocImageAndVerifier(unittest.TestCase):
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

    def test_stamp_inspect_cli_and_dry_run_dfu_plan(self):
        k2foc_image = _load_module("k2foc_image", "tools/motor/k2foc_image.py")
        raw = self._make_synthetic_raw_bin(1024)

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            raw_p = td_p / "raw.bin"
            out_p = td_p / "stamped.bin"
            raw_p.write_bytes(raw)

            # Unstamped image fails `--require-stamped` and refuses DFU plan
            buf_out = io.StringIO()
            with contextlib.redirect_stdout(buf_out):
                rc_unstamped = k2foc_image.main(["inspect", str(raw_p), "--require-stamped"])
            self.assertEqual(rc_unstamped, 1)
            with self.assertRaises(ValueError):
                k2foc_image.generate_bench_dfu_plan(raw, addr=0x81)

            # CLI `stamp` -> `inspect` (human & `--json`) -> `bench-dfu-plan` (human & `--json`)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(
                    k2foc_image.main(["stamp", str(raw_p), str(out_p), "--tag", "k2foc_03_023"]),
                    0,
                )
                self.assertEqual(
                    k2foc_image.main(["inspect", str(out_p), "--require-stamped"]),
                    0,
                )
                self.assertEqual(
                    k2foc_image.main(["bench-dfu-plan", str(out_p), "--addr", "0x81"]),
                    0,
                )

            insp_json = io.StringIO()
            with contextlib.redirect_stdout(insp_json):
                self.assertEqual(k2foc_image.main(["inspect", str(out_p), "--json"]), 0)
            info = json.loads(insp_json.getvalue())
            self.assertEqual(info["size_bytes"], 1024)
            self.assertTrue(info["strict_12nop_ebreak_entry"])
            self.assertEqual(info["header"]["version_tag_ascii"], "k2foc_03_023")
            self.assertTrue(info["header"]["len_matches_file"])
            self.assertTrue(info["header"]["crc16_matches_buypass"])
            # Standard CRC-16/BUYPASS check vector: ASCII "123456789" -> 0xFEE8
            self.assertEqual(k2foc_image.crc16_buypass(b"123456789"), 0xFEE8)
            # Changing embedded_len at +0x20E..+0x212 must NOT alter masked header CRC input `[0x20C..0x212)`
            stamped_bytes = out_p.read_bytes()
            self.assertEqual(
                info["header"]["stored_crc16"],
                f"0x{k2foc_image.crc16_buypass(stamped_bytes[:0x20C] + (b'\x00' * 6) + stamped_bytes[0x212:]):04x}",
            )

            plan_json = io.StringIO()
            with contextlib.redirect_stdout(plan_json):
                self.assertEqual(
                    k2foc_image.main(
                        ["bench-dfu-plan", str(out_p), "--addr", "0x82", "--chunk-size", "48", "--json"]
                    ),
                    0,
                )
            plan = json.loads(plan_json.getvalue())
            self.assertEqual(plan["mode"], "dry_run_bench_only")
            self.assertEqual(plan["target_rs485_addr"], "0x82")
            self.assertEqual(plan["bootloader_default_addr"], "0xfd")
            self.assertEqual(plan["assigned_dfu_addr"], "0x85")
            self.assertEqual(plan["total_data_frames"], 22)
            # Verify raw 4-byte length frame uses `0xF0` with NO extra sub-byte (`len = 1 + 2 + 4 = 7 -> 0x07`)
            self.assertTrue(plan["frames"]["7_iap_send_raw_app_len_0xf0"].startswith("f7850700f000040000"))

    def test_rejects_oversized_bad_tag_bad_addr_or_bad_vector_image(self):
        k2foc_image = _load_module("k2foc_image", "tools/motor/k2foc_image.py")
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(b"\x00" * 16)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(self._make_synthetic_raw_bin(k2foc_image.MAX_APP_BYTES + 4))
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(self._make_synthetic_raw_bin(1024), tag="this_tag_is_way_too_long")

        bad_jal = bytearray(self._make_synthetic_raw_bin(1024))
        struct.pack_into("<I", bad_jal, 0x000, 0x0000_0013)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(bad_jal))

        bad_vec = bytearray(self._make_synthetic_raw_bin(1024))
        struct.pack_into("<I", bad_vec, 0x038 + 41 * 4, 0x2000_2100)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(bad_vec))

        stamped = k2foc_image.stamp_image(self._make_synthetic_raw_bin(1024))
        with self.assertRaises(ValueError):
            k2foc_image.generate_bench_dfu_plan(stamped, addr=0x01)
        with self.assertRaises(ValueError):
            k2foc_image.generate_bench_dfu_plan(stamped, addr=0x81, dfu_addr=0x02)
        with self.assertRaises(ValueError):
            k2foc_image.generate_bench_dfu_plan(stamped, addr=0x81, chunk_size=128)
        with self.assertRaises(ValueError):
            k2foc_image.build_rs485_frame(0x1FF, b"\x00\x0f")
        with self.assertRaises(ValueError):
            k2foc_image.build_rs485_frame(0x81, b"\x00")

    def test_verify_ch32v303_fw_pass_and_failure_detection(self):
        k2foc_image = _load_module("k2foc_image", "tools/motor/k2foc_image.py")
        verifier = _load_module("verify_ch32v303_fw", "nix/verify-ch32v303-fw.py")
        stamped = k2foc_image.stamp_image(self._make_synthetic_raw_bin(1024), tag="k2foc_03_023")

        fake_hdr = """ELF Header:
  Class:                             ELF32
  Data:                              2's complement, little endian
  Type:                              EXEC (Executable file)
  Machine:                           RISC-V
  Entry point address:               0x3000
  Flags:                             0x3, RVC, single-float ABI
"""
        fake_secs = """Section Headers:
  [Nr] Name              Type            Addr     Off    Size   ES Flg Lk Inf Al
  [ 1] .init             PROGBITS        00003000 001000 000220 00  AX  0   0  4
  [ 2] .text             PROGBITS        00003220 001220 0001e0 00  AX  0   0  4
  [ 3] .data             PROGBITS        20002000 002000 0013f8 00  WA  0   0  8
  [ 4] .bss              NOBITS          200033f8 0033f8 000000 00  WA  0   0  4
"""
        fake_disasm = """00003220 <_k2foc_reset>:
    3220: csrci mstatus, 8
    3224: lui t0, 0x40011
    3228: addi t0, t0, -1024
    322c: li t1, 512
    3230: sw t1, 20(t0)
    3234: lui t0, 0x3
    3238: addi t0, t0, 580
    323c: jr t0
    3240: auipc sp, 0x1ffff
00003280 <_k2foc_default_irq>:
    3280: j 0x3290 <_k2foc_fault_trap>
"""
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            elf_p = td_p / "fw.elf"
            bin_p = td_p / "fw.bin"
            elf_p.write_bytes(b"\x7fELF")
            bin_p.write_bytes(stamped)

            def fake_run(cmd):
                if "llvm-objdump" in cmd[0]:
                    return fake_disasm
                if "-h" in cmd:
                    return fake_hdr
                return fake_secs

            with mock.patch.object(verifier, "run", side_effect=fake_run):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(verifier.verify_pair(elf_p, bin_p, "k2foc_03_023"), 0)
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(verifier.verify_pair(elf_p, bin_p, "wrong_tag"), 1)

            # Corrupt SRAM address into `0x20001EC0` bootloader magic zone -> must fail!
            bad_secs = fake_secs.replace("20002000", "20001e00")
            with mock.patch.object(
                verifier,
                "run",
                side_effect=lambda cmd: fake_disasm
                if "llvm-objdump" in cmd[0]
                else (fake_hdr if "-h" in cmd else bad_secs),
            ):
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(verifier.verify_pair(elf_p, bin_p, "k2foc_03_023"), 1)

            # Missing files -> fail cleanly
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(verifier.verify_pair(td_p / "missing.elf", bin_p, "k2foc_03_023"), 1)
                self.assertEqual(verifier.verify_pair(elf_p, td_p / "missing.bin", "k2foc_03_023"), 1)

            # Corrupt ELF header, `.init`, oversized `.bss`, and corrupt `.bin` fields + CLI `main()`
            bad_hdr = "ELF Header:\n  Class: ELF64\n  Data: big endian\n  Type: DYN\n  Machine: ARM\n  Entry point address: 0x0\n  Flags: 0x0\n"
            bad_all_secs = """Section Headers:
  [Nr] Name              Type            Addr     Off    Size   ES Flg Lk Inf Al
  [ 1] .init             PROGBITS        00003000 001000 000100 00  AX  0   0  4
  [ 2] .bss              NOBITS          20002000 003000 005000 00  WA  0   0  4
"""
            corrupt_bin = bytearray(stamped)
            corrupt_bin[0] = 0x00
            corrupt_bin[4] = 0xFF
            corrupt_bin[0x34] = 0xFF
            struct.pack_into("<I", corrupt_bin, 0x038 + 41 * 4, 0)
            struct.pack_into("<HI", corrupt_bin, 0x20C, 0xDEAD, 999)
            corrupt_bin[0x215] = 0xAA
            bad_bin_p = td_p / "bad.bin"
            bad_bin_p.write_bytes(bytes(corrupt_bin))
            with mock.patch.object(
                verifier,
                "run",
                side_effect=lambda cmd: fake_disasm
                if "llvm-objdump" in cmd[0]
                else (bad_hdr if "-h" in cmd else bad_all_secs),
            ):
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(verifier.verify_pair(elf_p, bad_bin_p, "k2foc_03_023"), 1)

            with mock.patch.object(verifier, "run", side_effect=fake_run), mock.patch(
                "sys.argv", ["verify-ch32v303-fw.py", str(elf_p), str(bin_p), "k2foc_03_023"]
            ):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(verifier.main(), 0)

            # SRAM above 0x2000_5000 ceiling, bad CLI arg count, and subprocess error exit
            over_20k_secs = fake_secs.replace("20002000 002000 0013f8", "20004800 002000 001000")
            with mock.patch.object(
                verifier,
                "run",
                side_effect=lambda cmd: fake_disasm
                if "llvm-objdump" in cmd[0]
                else (fake_hdr if "-h" in cmd else over_20k_secs),
            ):
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(verifier.verify_pair(elf_p, bin_p, "k2foc_03_023"), 1)

            with mock.patch("sys.argv", ["verify-ch32v303-fw.py"]):
                with self.assertRaises(SystemExit):
                    verifier.main()

            with mock.patch("subprocess.run") as m_sub:
                m_sub.return_value.returncode = 2
                m_sub.return_value.stderr = "readelf boom"
                with self.assertRaises(SystemExit):
                    verifier.run(["readelf", "-h", "nope"])

    def test_cross_variant_stamp_guard_022_transport_and_flash_alias_vectors(self):
        k2foc_image = _load_module("k2foc_image", "tools/motor/k2foc_image.py")

        # 1. Cross-variant 023 <-> 022 stamping is strictly rejected
        raw_023 = self._make_synthetic_raw_bin(1024)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(raw_023, tag="k2foc_03_022")

        raw_rodata_022 = bytearray(self._make_synthetic_raw_bin(1024))
        raw_rodata_022[0x200:0x20C] = b"custom_fw\x00\x00\x00"
        raw_rodata_022[0x260:0x26C] = b"k2foc_03_022"
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(raw_rodata_022), tag="k2foc_03_023")

        # 2. Valid 022 image selects `mcu_util_115200_via_nozzle_mcu_0x04fb_transparent` transport
        raw_022 = bytearray(self._make_synthetic_raw_bin(1024))
        raw_022[0x200:0x20C] = b"k2foc_03_022"
        stamped_022 = k2foc_image.stamp_image(bytes(raw_022))
        plan_022 = k2foc_image.generate_bench_dfu_plan(stamped_022, addr=0x81)
        self.assertEqual(
            plan_022["transport"], "mcu_util_115200_via_nozzle_mcu_0x04fb_transparent"
        )

        # 3. Flash-alias (`0x0800_3000`) vectors, negative JAL decode, empty tag, zero vectors, out-of-range JAL
        flash_vec = bytearray(self._make_synthetic_raw_bin(1024))
        for idx in (2, 3, 5, 12, 14, 39, 41, 45):
            struct.pack_into("<I", flash_vec, 0x038 + idx * 4, 0x0800_3240)
        stamped_flash = k2foc_image.stamp_image(bytes(flash_vec))
        self.assertEqual(k2foc_image.inspect_image(stamped_flash)["code_base"], "0x08003000")

        # Negative JAL offset (`jal x0, -4` = `0xffdff06f`) from 0x3000 -> 0x2ffc (out of range!)
        self.assertEqual(k2foc_image.decode_jal_target(0xFFDF_F06F, 0x3000), 0x2FFC)
        neg_jal = bytearray(self._make_synthetic_raw_bin(1024))
        struct.pack_into("<I", neg_jal, 0x000, 0xFFDF_F06F)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(neg_jal))

        blank_tag = bytearray(self._make_synthetic_raw_bin(1024))
        blank_tag[0x200:0x20C] = b"\x00" * 12
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(blank_tag), tag=None)

        zero_vecs = bytearray(self._make_synthetic_raw_bin(1024))
        zero_vecs[0x038:0x200] = b"\x00" * (0x200 - 0x038)
        with self.assertRaises(ValueError):
            k2foc_image.stamp_image(bytes(zero_vecs))

        with self.assertRaises(ValueError):
            k2foc_image.compute_header_crc16(b"\x00" * 16)

        with tempfile.TemporaryDirectory() as td2:
            p22 = Path(td2) / "fw022.bin"
            p22.write_bytes(stamped_022)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(
                    k2foc_image.main(["inspect", str(p22), "--expected-variant", "022", "--require-stamped"]),
                    0,
                )
                self.assertEqual(
                    k2foc_image.main(["inspect", str(p22), "--expected-variant", "023", "--require-stamped"]),
                    1,
                )
                self.assertEqual(
                    k2foc_image.main(["bench-dfu-plan", str(p22), "--expected-variant", "023"]),
                    1,
                )

    def test_verify_ch32v303_fw_disassembly_audits(self):
        verifier = _load_module("verify_ch32v303_fw", "nix/verify-ch32v303-fw.py")
        clean = """00003220 <_k2foc_reset>:
    3220: lui t0, 0x3
    3224: addi t0, t0, 560
    3228: jr t0
    322c: auipc sp, 0x1ffff
00003280 <_k2foc_default_irq>:
    3280: j 0x3290 <_k2foc_fault_trap>
000032a0 <_k2foc_exti9_5_trampoline>:
    32a0: addi sp, sp, -64
    32a4: auipc ra, 0
    32a8: jalr 0x1c(ra)
    32ac: addi sp, sp, 64
    32b0: mret
000032c0 <_k2foc_rust_exti9_5_isr>:
    32c0: lw a0, 0(a1)
    32c4: ret
00003300 <_k2foc_tim1_up_trampoline>:
    3300: addi sp, sp, -160
00003400 <_k2foc_rust_tim1_up_isr>:
    3400: addi sp, sp, -256
    3404: fadd.s fa0, fa1, fa2
    3408: fmadd.s fa0, fa1, fa2, fa3
    340c: fsqrt.s fa0, fa0
"""
        self.assertEqual(verifier.audit_disassembly(clean), [])
        self.assertTrue(verifier.audit_disassembly(clean + "    3410: fadd.d fa0, fa1, fa2\n"))
        self.assertTrue(verifier.audit_disassembly(clean + "    3410: lui a0, 0x40022\n"))
        self.assertTrue(verifier.audit_disassembly(clean.replace("jr t0", "auipc t1, 0\n    jr t0")))
        self.assertTrue(verifier.audit_disassembly(clean.replace("-256", "-1200")))
        self.assertTrue(verifier.audit_disassembly(clean.replace("-160", "-1000").replace("-256", "-1100")))
        self.assertTrue(verifier.audit_disassembly(clean.replace("j 0x3290 <_k2foc_fault_trap>", "mret")))
        # Lean integer EXTI9_5 guard: any RV32F instruction or indirect call inside EXTI9_5 must FAIL!
        self.assertTrue(verifier.audit_disassembly(clean.replace("lw a0, 0(a1)", "fsw ft0, 0(sp)")))
        self.assertTrue(verifier.audit_disassembly(clean.replace("lw a0, 0(a1)", "fadd.s fa0, fa1, fa2")))
        self.assertTrue(verifier.audit_disassembly(clean.replace("lw a0, 0(a1)", "jalr ra, a0")))
        # Hardware FPU guard: FOC binary with fadd.s missing fsqrt.s or fmadd.s must FAIL!
        self.assertTrue(verifier.audit_disassembly(clean.replace("340c: fsqrt.s fa0, fa0\n", "")))
        self.assertTrue(verifier.audit_disassembly(clean.replace("3408: fmadd.s fa0, fa1, fa2, fa3\n", "")))


if __name__ == "__main__":
    unittest.main()
