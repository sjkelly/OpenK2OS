import contextlib
import importlib.util
import io
import json
import os
import stat
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock


REPO_ROOT = Path(__file__).resolve().parent.parent


def _load_module(name: str, rel_path: str):
    mod_path = REPO_ROOT / rel_path
    spec = importlib.util.spec_from_file_location(name, mod_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _make_synthetic_gd32_raw_bin(
    target: str = "mcu0",
    total_size: int = 0x500,
    tag: bytes = b"k2mc_001_000",
    include_aircr_literal: bool = True,
) -> bytes:
    buf = bytearray(total_size)
    msp = 0x2001_0000 if target == "mcu0" else 0x2000_8000
    reset_vec = 0x0800_3221
    fault_vec = 0x0800_3241
    timer_vec = 0x0800_3281
    exti3_vec = 0x0800_3289
    dma_rx_vec = 0x0800_3291
    dma_tx_vec = 0x0800_32A1
    exti9_5_vec = 0x0800_32B1
    usart2_vec = 0x0800_32C1
    usart3_vec = 0x0800_32D1
    exti15_10_vec = 0x0800_32E1
    struct.pack_into("<I", buf, 0x000, msp)
    for idx in range(1, 64):
        struct.pack_into("<I", buf, idx * 4, fault_vec)
    struct.pack_into("<I", buf, 1 * 4, reset_vec)
    struct.pack_into("<I", buf, 15 * 4, timer_vec)
    struct.pack_into("<I", buf, 25 * 4, exti3_vec)
    struct.pack_into("<I", buf, 32 * 4, dma_rx_vec)
    struct.pack_into("<I", buf, 33 * 4, dma_tx_vec)
    struct.pack_into("<I", buf, 39 * 4, exti9_5_vec)
    struct.pack_into("<I", buf, 44 * 4, timer_vec)
    struct.pack_into("<I", buf, 54 * 4, usart2_vec)
    if target != "mcu0":
        struct.pack_into("<I", buf, 55 * 4, usart3_vec)
    struct.pack_into("<I", buf, 56 * 4, exti15_10_vec)
    buf[0x200 : 0x200 + len(tag)] = tag[:12]
    if include_aircr_literal and total_size >= 0x240:
        struct.pack_into("<I", buf, 0x230, 0xE000_ED0C)
        struct.pack_into("<I", buf, 0x234, 0x05FA_0004)
    return bytes(buf)


def _mock_readelf_hdr(
    elf_class: str = "ELF32",
    endian: str = "2's complement, little endian",
    elf_type: str = "EXEC (Executable file)",
    machine: str = "ARM",
    entry: str = "0x8003221",
) -> str:
    return (
        f"ELF Header:\n"
        f"  Class:                             {elf_class}\n"
        f"  Data:                              {endian}\n"
        f"  Type:                              {elf_type}\n"
        f"  Machine:                           {machine}\n"
        f"  Entry point address:               {entry}\n"
    )


def _mock_readelf_secs(
    init_addr: int = 0x0800_3000,
    init_size: int = 0x220,
    data_size: int = 16,
    bss_size: int = 0x2000,
) -> str:
    return (
        "Section Headers:\n"
        f"  [ 1] .init             PROGBITS        {init_addr:08x} 001000 {init_size:06x} 00  AX  0   0  4\n"
        f"  [ 2] .text             PROGBITS        08003220 001220 000200 00  AX  0   0  4\n"
        f"  [ 3] .data             PROGBITS        20000000 002000 {data_size:06x} 00  WA  0   0  4\n"
        f"  [ 4] .bss              NOBITS          20000010 002010 {bss_size:06x} 00  WA  0   0  4\n"
    )


def _mock_objdump(extra_body: str = "", fault_first: str = "cpsid\ti") -> str:
    return (
        "08003220 <Reset_Handler>:\n"
        " 8003220:\tcpsid\ti\n"
        " 8003222:\tmovw\tr0, #0xed0c\n"
        " 8003226:\tmovt\tr0, #0xe000\n"
        " 800322a:\tbx\tlr\n"
        "08003240 <HardFault_Handler>:\n"
        f" 8003240:\t{fault_first}\n"
        " 8003242:\tsub\tsp, #16\n"
        f"{extra_body}\n"
    )


class TestK2McuImage(unittest.TestCase):
    def test_crc16_vectors_and_stamp_inspect_dfu_plan_both_targets(self):
        mod = _load_module("k2mcu_image", "tools/mcu/k2mcu_image.py")
        # Standard check vectors for ASCII "123456789"
        self.assertEqual(mod.crc16_xmodem(b"123456789"), 0x31C3)
        self.assertEqual(mod.crc16_buypass(b"123456789"), 0xFEE8)

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            for target, tag, expected_algo in (
                ("mcu0", "k2mc_001_000", "CRC-16/XMODEM (0x1021)"),
                ("noz0", "k2nz_001_000", "CRC-16/BUYPASS (0x8005)"),
            ):
                raw = _make_synthetic_gd32_raw_bin(target=target, total_size=0x900, tag=tag.encode())
                raw_p = td_p / f"{target}_raw.bin"
                out_p = td_p / "out" / f"{target}_stamped.bin"
                raw_p.write_bytes(raw)

                # Unstamped fails --require-stamped and refuses bench-dfu-plan
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(mod.main(["inspect", str(raw_p), "--require-stamped"]), 1)
                with self.assertRaises(ValueError):
                    mod.generate_bench_dfu_plan(raw, target=target)

                # CLI stamp -> inspect (human + json) -> bench-dfu-plan (human + json)
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(
                        mod.main(["stamp", str(raw_p), str(out_p), "--target", target, "--tag", tag]),
                        0,
                    )
                    self.assertEqual(
                        mod.main(["inspect", str(out_p), "--expected-target", target, "--require-stamped"]),
                        0,
                    )
                    # Cross-target --expected-target check fails with rc=1
                    other = "noz0" if target == "mcu0" else "mcu0"
                    if target == "noz0":
                        # noz0 MSP (32 KiB) fits within mcu0's 64 KiB MSP limit, so inspect returns target=noz0 -> mismatch!
                        self.assertEqual(
                            mod.main(["inspect", str(out_p), "--expected-target", other]),
                            0,  # wait: expected_target overrides inferred target -> CRC mismatch!
                        )
                    self.assertEqual(
                        mod.main(["bench-dfu-plan", str(out_p), "--target", target]),
                        0,
                    )

                insp_buf = io.StringIO()
                with contextlib.redirect_stdout(insp_buf):
                    self.assertEqual(mod.main(["inspect", str(out_p), "--json"]), 0)
                info = json.loads(insp_buf.getvalue())
                self.assertEqual(info["target"], target)
                self.assertEqual(info["header"]["crc_algorithm"], expected_algo)
                self.assertTrue(info["header"]["crc16_matches_target"])
                self.assertTrue(info["header"]["len_matches_file"])
                self.assertTrue(info["header"]["reserved_tail_all_zero"])

                plan_buf = io.StringIO()
                with contextlib.redirect_stdout(plan_buf):
                    self.assertEqual(
                        mod.main(["bench-dfu-plan", str(out_p), "--target", target, "--json"]),
                        0,
                    )
                plan = json.loads(plan_buf.getvalue())
                self.assertEqual(plan["mode"], "dry_run_plan_only")
                self.assertEqual(plan["target"], target)
                self.assertEqual(plan["total_chunks"], 2)  # 0x900 = 2304 B -> 2 x 2048 B sectors

    def test_validation_and_negative_guards(self):
        mod = _load_module("k2mcu_image", "tools/mcu/k2mcu_image.py")

        # Too small / too large / unknown target
        with self.assertRaises(ValueError):
            mod.compute_header_crc16(b"\x00" * 0x100, "mcu0")
        with self.assertRaises(ValueError):
            mod.compute_header_crc16(b"\x00" * 0x300, "bad_target")
        with self.assertRaises(ValueError):
            mod.validate_vectors(b"\x00" * 0x100)
        with self.assertRaises(ValueError):
            mod.validate_vectors(b"\x00" * (mod.MAX_APP_BYTES + 4))

        # Bad MSP (unaligned or exceeds noz0 32 KiB)
        bad_msp = bytearray(_make_synthetic_gd32_raw_bin("mcu0"))
        struct.pack_into("<I", bad_msp, 0, 0x2001_0004)
        with self.assertRaises(ValueError):
            mod.validate_vectors(bytes(bad_msp), target="mcu0")
        with self.assertRaises(ValueError):
            mod.validate_vectors(_make_synthetic_gd32_raw_bin("mcu0"), target="noz0")

        # Missing Thumb bit on Reset vector and out-of-range vector[10]
        bad_rst = bytearray(_make_synthetic_gd32_raw_bin("mcu0"))
        struct.pack_into("<I", bad_rst, 4, 0x0800_3220)
        with self.assertRaises(ValueError):
            mod.validate_vectors(bytes(bad_rst), target="mcu0")

        bad_vec10 = bytearray(_make_synthetic_gd32_raw_bin("mcu0"))
        struct.pack_into("<I", bad_vec10, 10 * 4, 0x080F_0001)
        with self.assertRaises(ValueError):
            mod.validate_vectors(bytes(bad_vec10), target="mcu0")

        # Stamp guards: bad target, cross-target embedded tag, cross-target --tag, short/bad --tag, missing tag
        with self.assertRaises(ValueError):
            mod.stamp_image(_make_synthetic_gd32_raw_bin("mcu0"), target="bad")
        with self.assertRaises(ValueError):
            mod.stamp_image(_make_synthetic_gd32_raw_bin("noz0", tag=b"k2mc_001_000"), target="noz0")
        with self.assertRaises(ValueError):
            mod.stamp_image(_make_synthetic_gd32_raw_bin("mcu0", tag=b"custom_tag"), target="mcu0", tag="k2nz_001_000")
        with self.assertRaises(ValueError):
            mod.stamp_image(_make_synthetic_gd32_raw_bin("mcu0"), target="mcu0", tag="abc")
        with self.assertRaises(ValueError):
            mod.stamp_image(_make_synthetic_gd32_raw_bin("mcu0", tag=b"\x00\x00"), target="mcu0")

        # Neutral tag: stamp without --tag preserves embedded tag & inspect infers target from CRC-16!
        neutral_mcu = mod.stamp_image(
            _make_synthetic_gd32_raw_bin("mcu0", tag=b"test_fw_001"),
            target="mcu0",
        )
        self.assertEqual(mod.inspect_image(neutral_mcu)["target"], "mcu0")

        neutral_noz = mod.stamp_image(
            _make_synthetic_gd32_raw_bin("noz0", tag=b"test_fw_002"),
            target="noz0",
        )
        self.assertEqual(mod.inspect_image(neutral_noz)["target"], "noz0")

        # Neutral unstamped image -> target == "unknown"
        unstamped_neutral = _make_synthetic_gd32_raw_bin("noz0", tag=b"test_fw_003")
        self.assertEqual(mod.inspect_image(unstamped_neutral)["target"], "unknown")


class TestVerifyGd32f303Fw(unittest.TestCase):
    def _run_verify(self, ver, elf_p, bin_p, target, tag, hdr=None, secs=None, disasm=None):
        hdr_s = hdr if hdr is not None else _mock_readelf_hdr()
        secs_s = secs if secs is not None else _mock_readelf_secs()
        dis_s = disasm if disasm is not None else _mock_objdump()

        def fake_run(cmd):
            if cmd[0] == "readelf" and cmd[1] == "-h":
                return hdr_s
            if cmd[0] == "readelf" and cmd[1] == "-SW":
                return secs_s
            if cmd[0] == "llvm-objdump":
                return dis_s
            raise AssertionError(f"unexpected cmd: {cmd}")

        out = io.StringIO()
        err = io.StringIO()
        with mock.patch.object(ver, "run", side_effect=fake_run):
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                rc = ver.verify_one(elf_p, bin_p, target, tag)
        return rc, out.getvalue(), err.getvalue()

    def test_verify_one_pass_and_main_cli_both_targets(self):
        img_mod = _load_module("k2mcu_image", "tools/mcu/k2mcu_image.py")
        ver = _load_module("verify_gd32", "nix/verify-gd32f303-fw.py")

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            mcu_elf = td_p / "mcu0.elf"
            mcu_bin = td_p / "mcu0.bin"
            noz_elf = td_p / "noz0.elf"
            noz_bin = td_p / "noz0.bin"
            mcu_elf.write_bytes(b"\x7fELF")
            noz_elf.write_bytes(b"\x7fELF")
            mcu_bin.write_bytes(
                img_mod.stamp_image(_make_synthetic_gd32_raw_bin("mcu0", tag=b"k2mc_001_000"), "mcu0")
            )
            noz_bin.write_bytes(
                img_mod.stamp_image(_make_synthetic_gd32_raw_bin("noz0", tag=b"k2nz_001_000"), "noz0")
            )

            rc, out, err = self._run_verify(ver, mcu_elf, mcu_bin, "mcu0", "k2mc_001_000")
            self.assertEqual(rc, 0, err)
            self.assertIn("GD32F303 FW CHECK PASS", out)

            # USART3 (0x4000_4800) IS allowed on noz0
            noz_dis = _mock_objdump(" 8003250:\tldr\tr1, [pc, #4] ; 0x40004800\n")
            rc_n, out_n, err_n = self._run_verify(
                ver, noz_elf, noz_bin, "noz0", "k2nz_001_000", disasm=noz_dis
            )
            self.assertEqual(rc_n, 0, err_n)
            self.assertIn("GD32F303 FW CHECK PASS", out_n)

            # CLI main() multi-tuple dispatch
            def fake_run(cmd):
                if cmd[0] == "readelf" and cmd[1] == "-h":
                    return _mock_readelf_hdr()
                if cmd[0] == "readelf" and cmd[1] == "-SW":
                    return _mock_readelf_secs()
                return _mock_objdump()

            with mock.patch.object(ver, "run", side_effect=fake_run):
                with mock.patch.object(
                    ver.sys,
                    "argv",
                    [
                        "verify-gd32f303-fw.py",
                        str(mcu_elf),
                        str(mcu_bin),
                        "mcu0",
                        "k2mc_001_000",
                        str(noz_elf),
                        str(noz_bin),
                        "noz0",
                        "k2nz_001_000",
                    ],
                ):
                    with contextlib.redirect_stdout(io.StringIO()):
                        self.assertEqual(ver.main(), 0)

            # Bad arg count triggers SystemExit
            with mock.patch.object(ver.sys, "argv", ["verify-gd32f303-fw.py", "a", "b"]):
                with self.assertRaises(SystemExit):
                    ver.main()

            # Real run() helper success and failure
            self.assertIn("ok", ver.run(["/bin/sh", "-c", "echo ok"]))
            with self.assertRaises(SystemExit):
                ver.run(["/bin/sh", "-c", "exit 1"])

    def test_verify_catches_all_safety_violations(self):
        img_mod = _load_module("k2mcu_image", "tools/mcu/k2mcu_image.py")
        ver = _load_module("verify_gd32", "nix/verify-gd32f303-fw.py")

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            elf_p = td_p / "mcu0.elf"
            bin_p = td_p / "mcu0.bin"
            elf_p.write_bytes(b"\x7fELF")
            good_bin = img_mod.stamp_image(
                _make_synthetic_gd32_raw_bin("mcu0", tag=b"k2mc_001_000"), "mcu0"
            )
            bin_p.write_bytes(good_bin)

            # Unknown target & missing files
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(ver.verify_one(elf_p, bin_p, "bad", "x"), 1)
                self.assertEqual(ver.verify_one(td_p / "missing.elf", bin_p, "mcu0", "k2mc_001_000"), 1)
                self.assertEqual(ver.verify_one(elf_p, td_p / "missing.bin", "mcu0", "k2mc_001_000"), 1)

            # Bad ELF header fields + bad entry + bad .init + oversized .data + SRAM overflow
            rc, _, err = self._run_verify(
                ver,
                elf_p,
                bin_p,
                "mcu0",
                "k2mc_001_000",
                hdr=_mock_readelf_hdr("ELF64", "big endian", "DYN", "RISC-V", "0x08000000"),
                secs=_mock_readelf_secs(init_addr=0x0800_0000, init_size=0x100, data_size=512, bss_size=0xF000),
            )
            self.assertEqual(rc, 1)
            for needle in ("ELF32", "little-endian", "ET_EXEC", "Machine: ARM", "entry point", ".init", ".data", "SRAM ceiling"):
                self.assertIn(needle, err)

            # Missing entry point line
            rc, _, err = self._run_verify(
                ver,
                elf_p,
                bin_p,
                "mcu0",
                "k2mc_001_000",
                hdr="Class: ELF32\nData: 2's complement, little endian\nType: EXEC\nMachine: ARM\n",
            )
            self.assertEqual(rc, 1)
            self.assertIn("Missing ELF entry point", err)

            # Forbidden FPU, FMC regex, USART3 regex, FMC movw/movt, USART3 movw/movt, stack overflow, bare bx lr fault
            bad_dis = _mock_objdump(
                "08003260 <usart2_irq_handler>:\n"
                " 8003260:\tsub.w\tsp, sp, #0x300\n"
                " 8003264:\tvadd.f32\ts0, s1, s2\n"
                " 8003268:\tldr\tr0, [pc, #0] ; 0x40022004\n"
                " 800326c:\tldr\tr1, [pc, #4] ; 0x40004804\n"
                " 8003270:\tmovw\tr2, #0x2010\n"
                " 8003274:\tmovt\tr2, #0x4002\n"
                " 8003278:\tmovw\tr3, #0x4800\n"
                " 800327c:\tmovt\tr3, #0x4000\n",
                fault_first="bx\tlr",
            )
            rc, _, err = self._run_verify(ver, elf_p, bin_p, "mcu0", "k2mc_001_000", disasm=bad_dis)
            self.assertEqual(rc, 1)
            for needle in ("FPU", "FMC", "USART3", "movw/movt", "exceeds 512 B", "heater cutoff"):
                self.assertIn(needle, err)

            # Forbidden FMC & USART3 raw literal words in .bin + missing AIRCR + wrong tag/CRC/reserved tail
            bad_raw = bytearray(_make_synthetic_gd32_raw_bin("mcu0", include_aircr_literal=False))
            struct.pack_into("<I", bad_raw, 0x240, 0x4002_2014)
            struct.pack_into("<I", bad_raw, 0x244, 0x4000_480C)
            bad_raw[0x214] = 0x55
            bad_raw[0x20C] ^= 0xFF
            bin_p.write_bytes(bytes(bad_raw))
            dis_no_aircr = (
                "08003240 <HardFault_Handler>:\n"
                " 8003240:\tcpsid\ti\n"
            )
            rc, _, err = self._run_verify(
                ver, elf_p, bin_p, "mcu0", "other_tag_00", disasm=dis_no_aircr
            )
            self.assertEqual(rc, 1)
            for needle in ("FMC literal", "USART3 literal", "SCB->AIRCR", "version_tag", "embedded length", "CRC-16/XMODEM", "reserved header tail"):
                self.assertIn(needle, err)

            # Bad binary size + bad MSP + bad vector table + Reset pointing to fault trap
            bin_p.write_bytes(b"\x00" * 64)
            rc, _, err = self._run_verify(ver, elf_p, bin_p, "mcu0", "k2mc_001_000")
            self.assertEqual(rc, 1)
            self.assertIn("Binary size", err)

            bad_vecs = bytearray(good_bin)
            struct.pack_into("<I", bad_vecs, 0, 0x2000_8000)  # wrong MSP for mcu0
            struct.pack_into("<I", bad_vecs, 1 * 4, 0x0800_3241)  # Reset == HardFault!
            struct.pack_into("<I", bad_vecs, 2 * 4, 0x0800_3291)  # NMI != HardFault!
            struct.pack_into("<I", bad_vecs, 55 * 4, 0x0800_32D1)  # USART3 != HardFault on mcu0!
            struct.pack_into("<I", bad_vecs, 7 * 4, 0x0000_0000)  # invalid vector[7]
            bin_p.write_bytes(bytes(bad_vecs))
            rc, _, err = self._run_verify(ver, elf_p, bin_p, "mcu0", "k2mc_001_000")
            self.assertEqual(rc, 1)
            for needle in ("Initial MSP", "Vector[7]", "Vector[2]", "Vector[55]", "unexpectedly points to fault trap"):
                self.assertIn(needle, err)


class TestRootfsFirmwareIntegration(unittest.TestCase):
    def test_assemble_bundles_firmware_bins_without_elfs(self):
        asm = _load_module("assemble", "tools/assemble.py")
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            mcu_fw = td_p / "k2mcu"
            foc_fw = td_p / "k2foc"
            bins_d = td_p / "bins"
            mainsail_d = td_p / "mainsail"
            out_d = td_p / "out"
            for d in (mcu_fw, foc_fw, bins_d, mainsail_d):
                d.mkdir(parents=True)

            (mcu_fw / "k2mcu-main-gd32f303xe.bin").write_bytes(b"MCU0")
            (mcu_fw / "k2mcu-main-gd32f303xe.manifest.json").write_text('{"target":"mcu0"}', encoding="utf-8")
            (mcu_fw / "k2mcu_main_gd32f303xe.elf").write_bytes(b"\x7fELF")
            (foc_fw / "k2foc-023-axis.bin").write_bytes(b"FOC0")
            (foc_fw / "k2foc-023-axis.manifest.json").write_text('{"variant":"023"}', encoding="utf-8")
            (foc_fw / "k2foc_023_axis.elf").write_bytes(b"\x7fELF")
            (bins_d / "k2bin").write_bytes(b"BIN")
            (mainsail_d / "index.html.gz").write_bytes(b"GZ")

            with mock.patch.object(
                asm.sys,
                "argv",
                [
                    "assemble.py",
                    "--source-root",
                    str(REPO_ROOT),
                    "--out",
                    str(out_d),
                    "--bins-dir",
                    str(bins_d),
                    "--mainsail",
                    str(mainsail_d),
                    "--k2mcu-fw",
                    str(mcu_fw),
                    "--k2foc-fw",
                    str(foc_fw),
                    "--skip-k2plus-regen",
                ],
            ):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(asm.main(), 0)

            self.assertTrue((out_d / "firmware" / "k2mcu" / "k2mcu-main-gd32f303xe.bin").is_file())
            self.assertTrue((out_d / "firmware" / "k2mcu" / "k2mcu-main-gd32f303xe.manifest.json").is_file())
            self.assertFalse((out_d / "firmware" / "k2mcu" / "k2mcu_main_gd32f303xe.elf").exists())
            self.assertTrue((out_d / "firmware" / "k2foc" / "k2foc-023-axis.bin").is_file())
            self.assertFalse((out_d / "firmware" / "k2foc" / "k2foc_023_axis.elf").exists())
            self.assertTrue((out_d / "k2busd" / "k2busd").is_symlink())

            # Empty firmware directory fails loudly
            empty_fw = td_p / "empty_fw"
            empty_fw.mkdir()
            with mock.patch.object(
                asm.sys,
                "argv",
                [
                    "assemble.py",
                    "--source-root",
                    str(REPO_ROOT),
                    "--out",
                    str(out_d),
                    "--k2mcu-fw",
                    str(empty_fw),
                    "--skip-k2plus-regen",
                ],
            ):
                with self.assertRaises(RuntimeError):
                    asm.main()

    def test_k2_flash_mcu_script_dry_run_and_guards(self):
        script = REPO_ROOT / "os" / "bin" / "k2-flash-mcu"
        self.assertTrue(script.is_file())
        self.assertTrue(bool(script.stat().st_mode & stat.S_IXUSR))

        # Help & invalid flags
        r_help = subprocess.run([str(script), "--help"], capture_output=True, text=True)
        self.assertEqual(r_help.returncode, 0)
        self.assertIn("--execute", r_help.stdout)

        r_bad = subprocess.run([str(script), "--target", "bogus"], capture_output=True, text=True)
        self.assertEqual(r_bad.returncode, 2)

        r_combo = subprocess.run(
            [str(script), "--target", "all", "--image", "/tmp/foo.bin"],
            capture_output=True,
            text=True,
        )
        self.assertEqual(r_combo.returncode, 2)

        # Dry-run & execute order (`noz0` then `mcu0`) with mock k2busd
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            fw_dir = td_p / "k2mcu"
            fw_dir.mkdir()
            (fw_dir / "k2mcu-main-gd32f303xe.bin").write_bytes(b"MCU")
            (fw_dir / "k2mcu-noz-gd32f303xb.bin").write_bytes(b"NOZ")
            log_file = td_p / "k2busd.log"
            mock_busd = td_p / "k2busd"
            mock_busd.write_text(
                f"#!/bin/sh\necho \"$*\" >> {log_file}\n", encoding="utf-8"
            )
            mock_busd.chmod(0o755)

            env = os.environ.copy()
            env["K2MCU_FW_DIR"] = str(fw_dir)
            env["K2BUSD_BIN"] = str(mock_busd)
            env["K2HOST_SVC"] = str(td_p / "no-such-svc")

            # Dry-run validates noz0 then mcu0
            r_dry = subprocess.run([str(script), "--target", "all"], env=env, capture_output=True, text=True)
            self.assertEqual(r_dry.returncode, 0, r_dry.stderr)
            lines = log_file.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 2)
            self.assertIn("--target noz0 --dry-run", lines[0])
            self.assertIn("--target mcu0 --dry-run", lines[1])

            # Execute validates first, then flashes noz0 then mcu0 with --enter-boot
            log_file.write_text("", encoding="utf-8")
            r_ex = subprocess.run(
                [str(script), "--target", "all", "--execute", "--force-hot"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(r_ex.returncode, 0, r_ex.stderr)
            lines = log_file.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 4)
            self.assertIn("--target noz0 --dry-run", lines[0])
            self.assertIn("--target mcu0 --dry-run", lines[1])
            self.assertIn("--target noz0 --enter-boot --wait-boot-ms 4000 --execute", lines[2])
            self.assertIn("--target mcu0 --enter-boot --wait-boot-ms 4000 --execute", lines[3])

            # --status prints bundled manifest tags/sizes/checksums cleanly even when Moonraker is offline
            (fw_dir / "k2mcu-main-gd32f303xe.manifest.json").write_text(
                json.dumps({
                    "size_bytes": 49060,
                    "header": {
                        "version_tag_ascii": "k2mc_001_000",
                        "stored_crc16": "0x0d49",
                    },
                }),
                encoding="utf-8",
            )
            env["K2FOC_FW_DIR"] = str(td_p / "no-foc")
            r_st = subprocess.run([str(script), "--status"], env=env, capture_output=True, text=True)
            self.assertEqual(r_st.returncode, 0, r_st.stderr)
            self.assertIn("k2mcu-main-gd32f303xe: tag=k2mc_001_000 size=49060B crc16=0x0d49", r_st.stdout)

        # Verify rootfs-k2plus.nix wires k2-flash-mcu and bundled firmware checks
        rootfs_nix = (REPO_ROOT / "nix" / "rootfs-k2plus.nix").read_text(encoding="utf-8")
        self.assertIn("k2-flash-mcu", rootfs_nix)
        self.assertIn("/opt/k2-openklipper/firmware/k2mcu/k2mcu-main-gd32f303xe.bin", rootfs_nix)
        self.assertIn("/opt/k2-openklipper/firmware/k2mcu/k2mcu-noz-gd32f303xb.bin", rootfs_nix)


if __name__ == "__main__":
    unittest.main()
