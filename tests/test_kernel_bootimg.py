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


# Exact Python mirror of drivers/pwm/pwm-sun20i.c + drivers/regulator/pwm-regulator.c
# verified against live Creality K2 Plus (T113-i) hardware register dumps.
HOSC_HZ = 24_000_000
NSEC_PER_SEC = 1_000_000_000
SUN20I_MAX_DIV_M = 8
SUN20I_MAX_PRESCAL_K = 255
SUN20I_MAX_ENTIRE = 65535


def _div_round_closest(num: int, den: int) -> int:
    return (num + den // 2) // den


def sim_sun20i_calc_params(
    clk_rate: int,
    period_ns: int,
    duty_ns: int,
    cur_div_m: int = 0,
    partner_enabled: bool = False,
):
    total_ticks = (clk_rate * period_ns) // NSEC_PER_SEC
    if clk_rate <= 0 or period_ns <= 0 or total_ticks == 0:
        raise ValueError("invalid period")
    min_m = cur_div_m if partner_enabled else 0
    max_m = cur_div_m if partner_enabled else SUN20I_MAX_DIV_M
    for m in range(min_m, max_m + 1):
        after_m = total_ticks >> m
        if after_m == 0:
            continue
        k_min = (after_m + SUN20I_MAX_ENTIRE - 1) // SUN20I_MAX_ENTIRE
        if k_min == 0:
            k_min = 1
        if k_min - 1 > SUN20I_MAX_PRESCAL_K:
            continue
        k = k_min - 1
        denom = (1 << m) * (k + 1)
        div = denom * NSEC_PER_SEC
        entire = max(1, _div_round_closest(clk_rate * period_ns, div))
        if entire > SUN20I_MAX_ENTIRE:
            continue
        act = min(entire, _div_round_closest(clk_rate * duty_ns, div))
        return m, k, entire, act
    raise ValueError("period out of range")


def sim_sun20i_ppr(entire: int, act: int) -> int:
    return (((entire - 1) & 0xFFFF) << 16) | (act & 0xFFFF)


def sim_sun20i_get_state(clk_rate: int, div_m: int, prescal_k: int, ppr: int):
    entire = ((ppr >> 16) & 0xFFFF) + 1
    act = ppr & 0xFFFF
    denom = (1 << div_m) * (prescal_k + 1)
    period_ns = _div_round_closest(entire * denom * NSEC_PER_SEC, clk_rate)
    duty_ns = min(period_ns, _div_round_closest(act * denom * NSEC_PER_SEC, clk_rate))
    return period_ns, duty_ns


def sim_pwm_regulator_set_uv(
    req_uv: int, min_uv: int = 800_000, max_uv: int = 1_150_000, period_ns: int = 5000
):
    """Mirror drivers/regulator/pwm-regulator.c continuous voltage math."""
    duty_pct = _div_round_closest((req_uv - min_uv) * 100, max_uv - min_uv)
    duty_ns = _div_round_closest(period_ns * duty_pct, 100)
    return duty_pct, duty_ns


@unittest.skipUnless(HAVE_MKBOOTIMG, "kernel/ tree not present in assembled test-tree")
class TestSun20iPwmAndDvfsSimulation(unittest.TestCase):
    def test_vdd_cpu_pwm7_matches_live_stock_54_silicon_registers(self):
        # Live K2 Plus stock 5.4.61 sunxi_dump measurements at 200 kHz (5000 ns):
        #   1200 MHz (1.00 V a1): PWM7_PPR = 0x00770044 (entire=120, act=68)
        #   1104 MHz (0.95 V a1): PWM7_PPR = 0x00770033 (entire=120, act=51)
        #   1008 MHz (0.90 V a1): PWM7_PPR = 0x00770022 (entire=120, act=34)
        # Stock 5.4 truncates act cycles whereas mainline DIV64_U64_ROUND_CLOSEST
        # rounds to nearest tick (within 1 tick = 42 ns = 2.9 mV of stock).
        expected_stock_act = [
            (900_000, 0x22),
            (950_000, 0x33),
            (1_000_000, 0x44),
            (1_050_000, 0x55),
            (1_100_000, 0x67),
            (1_150_000, 0x78),
        ]
        prev_act = -1
        for uv, stock_act in expected_stock_act:
            _, duty_ns = sim_pwm_regulator_set_uv(uv)
            m, k, entire, act = sim_sun20i_calc_params(HOSC_HZ, 5000, duty_ns)
            self.assertEqual((m, k, entire), (0, 0, 120))
            ppr = sim_sun20i_ppr(entire, act)
            self.assertEqual(ppr >> 16, 0x0077)
            self.assertLessEqual(
                abs(act - stock_act), 1,
                f"mismatch at {uv} uV: got act=0x{act:02x} vs stock 0x{stock_act:02x}",
            )
            # Voltage must strictly increase with active-low duty cycle
            self.assertGreater(act, prev_act)
            prev_act = act
            # Resulting rail voltage must stay within 5 mV of target OPP voltage
            actual_uv = 800_000 + _div_round_closest(act * (1_150_000 - 800_000), entire)
            self.assertLessEqual(abs(actual_uv - uv), 5_000)
            # Round-trip get_state accuracy within 1 clock tick (42 ns)
            rt_period, rt_duty = sim_sun20i_get_state(HOSC_HZ, m, k, ppr)
            self.assertEqual(rt_period, 5000)
            self.assertLessEqual(abs(rt_duty - duty_ns), 42)

    def test_pwm_regulator_boot_on_inversed_starts_at_safe_max_voltage(self):
        # pwm_regulator_init_boot_on() sets duty_cycle = period when polarity is
        # PWM_POLARITY_INVERSED and PWM7 is initially disabled by U-Boot.
        m, k, entire, act = sim_sun20i_calc_params(HOSC_HZ, 5000, 5000)
        self.assertEqual((m, k, entire, act), (0, 0, 120, 120))
        self.assertEqual(sim_sun20i_ppr(entire, act), 0x00770078)
        # 100% active-low duty maps to 1.15 V (never undervolted to 0.80 V).
        boot_uv = 800_000 + _div_round_closest(act * (1_150_000 - 800_000), entire)
        self.assertEqual(boot_uv, 1_150_000)

    def test_backlight_pwm5_matches_live_stock_registers_and_dimming_range(self):
        # U-Boot full brightness: 0x095f0957 (~99.6%), stock HelixScreen: 0x095f07b0 (82.0%)
        m, k, entire, act = sim_sun20i_calc_params(HOSC_HZ, 100_000, _div_round_closest(100_000 * 210, 255))
        self.assertEqual((m, k, entire), (0, 0, 2400))
        self.assertEqual(sim_sun20i_ppr(entire, act) >> 16, 0x095F)
        self.assertAlmostEqual(act / entire, 210 / 255, delta=0.002)

        # Full range 0..255 must stay monotonic and round-trip cleanly
        last_act = -1
        for level in (0, 1, 32, 64, 128, 210, 255):
            duty_ns = _div_round_closest(100_000 * level, 255)
            _, _, e, a = sim_sun20i_calc_params(HOSC_HZ, 100_000, duty_ns)
            self.assertEqual(e, 2400)
            self.assertGreater(a, last_act)
            last_act = a

    def test_prescaler_handles_wide_period_range_and_partner_lock(self):
        for period_ns in (500, 5_000, 100_000, 1_000_000, 20_000_000, 500_000_000):
            m, k, entire, act = sim_sun20i_calc_params(HOSC_HZ, period_ns, period_ns // 2)
            self.assertLessEqual(m, SUN20I_MAX_DIV_M)
            self.assertLessEqual(k, SUN20I_MAX_PRESCAL_K)
            self.assertLessEqual(entire, SUN20I_MAX_ENTIRE)
            rt_period, rt_duty = sim_sun20i_get_state(HOSC_HZ, m, k, sim_sun20i_ppr(entire, act))
            self.assertLess(abs(rt_period - period_ns) / period_ns, 0.01)
            self.assertLess(abs(rt_duty - period_ns // 2) / period_ns, 0.01)

        # When partner channel locks div_m=0, 100 kHz still fits via prescal_k=0
        m, k, entire, _ = sim_sun20i_calc_params(HOSC_HZ, 100_000, 50_000, cur_div_m=0, partner_enabled=True)
        self.assertEqual((m, k, entire), (0, 0, 2400))

    def test_dts_and_kconfig_v7_invariants(self):
        dts = (ROOT / "kernel" / "sun8i-t113i-creality-k2plus.dts").read_text()
        cfg = (ROOT / "kernel" / "k2plus.config").read_text()

        # Critical DTS safety & hardware invariants
        self.assertIn("brcmfmac.roamoff=1", dts)
        self.assertIn('compatible = "allwinner,sun20i-d1-pwm";', dts)
        self.assertIn('compatible = "pwm-regulator";', dts)
        self.assertIn("pwms = <&pwm 7 5000 PWM_POLARITY_INVERTED>;", dts)
        self.assertIn("regulator-min-microvolt = <800000>;", dts)
        self.assertIn("regulator-max-microvolt = <1150000>;", dts)
        self.assertIn('compatible = "pwm-backlight";', dts)
        self.assertIn("pwms = <&pwm 5 100000 PWM_POLARITY_INVERTED>;", dts)
        self.assertIn("opp-hz = /bits/ 64 <1200000000>;", dts)
        self.assertIn("opp-microvolt = <1100000>;", dts)
        self.assertIn("cooling-maps {", dts)
        self.assertIn("bt-rst-hog {", dts)
        self.assertIn('brcm,ccode-map = "US-US-1", "DE-DE-3", "GB-GB-1", "ID-ID-1";', dts)
        self.assertIn("AVDD28-supply = <&reg_3v3>;", dts)
        self.assertIn("VDDIO-supply = <&reg_3v3>;", dts)
        # Explicit RTL8201F PHY ID + 150 ms deassert ensures PE11 hardware reset
        # runs BEFORE sun8i_dwmac_reset() across 6.18 -> 6.18 warm reboots.
        self.assertIn('"ethernet-phy-id001c.c816"', dts)
        self.assertIn("reset-deassert-us = <150000>;", dts)
        # Never reintroduce RGMII delay skew on RMII Ethernet or fbcon console flash
        self.assertNotIn("allwinner,tx-delay-ps", dts)
        self.assertNotIn("allwinner,rx-delay-ps", dts)
        self.assertNotIn("console=tty0", dts)
        self.assertIn("console=ttyS0,115200 quiet", dts)
        self.assertIn("cma=4M", dts)

        # Critical Kconfig performance, RT, & stripping invariants
        for opt in (
            "CONFIG_KERNEL_LZ4=y",
            "CONFIG_THUMB2_KERNEL=y",
            "CONFIG_LD_DEAD_CODE_DATA_ELIMINATION=y",
            "CONFIG_NR_CPUS=2",
            "# CONFIG_SMP_ON_UP is not set",
            "# CONFIG_HIGHMEM is not set",
            "# CONFIG_CACHE_L2X0 is not set",
            "# CONFIG_ARM_ERRATA_643719 is not set",
            "# CONFIG_SCHED_SMT is not set",
            "# CONFIG_HARDEN_BRANCH_PREDICTOR is not set",
            "# CONFIG_HARDEN_BRANCH_HISTORY is not set",
            "# CONFIG_DEBUG_ALIGN_RODATA is not set",
            "# CONFIG_ARM_PAN is not set",
            "CONFIG_INIT_STACK_NONE=y",
            "# CONFIG_SUSPEND is not set",
            "# CONFIG_HOTPLUG_CPU is not set",
            "# CONFIG_BLK_DEV_INITRD is not set",
            "CONFIG_SYSVIPC=y",
            "CONFIG_POSIX_MQUEUE=y",
            "CONFIG_IPC_NS=y",
            "CONFIG_CGROUPS=y",
            "CONFIG_CGROUP_PIDS=y",
            "# CONFIG_MEMCG is not set",
            "# CONFIG_CGROUP_SCHED is not set",
            "# CONFIG_CGROUP_CPUACCT is not set",
            "CONFIG_RCU_BOOST=y",
            "CONFIG_HZ_250=y",
            "CONFIG_PWM_SUN20I=y",
            "CONFIG_REGULATOR_PWM=y",
            "CONFIG_CPUFREQ_DT=y",
            "CONFIG_CPU_FREQ_DEFAULT_GOV_PERFORMANCE=y",
            "CONFIG_CMA_SIZE_MBYTES=4",
            "CONFIG_FB_SIMPLE=y",
            "# CONFIG_FRAMEBUFFER_CONSOLE is not set",
            "CONFIG_BACKLIGHT_PWM=y",
            "CONFIG_SQUASHFS_FILE_DIRECT=y",
            "CONFIG_SQUASHFS_COMPILE_DECOMP_MULTI_PERCPU=y",
            "CONFIG_ZRAM_BACKEND_LZ4=y",
            "CONFIG_ZRAM_DEF_COMP_LZ4=y",
            "# CONFIG_ZRAM_BACKEND_ZSTD is not set",
            "CONFIG_CRYPTO_DEV_SUN8I_CE=y",
            "CONFIG_IP_MULTICAST=y",
            "CONFIG_IP_ADVANCED_ROUTER=y",
            "CONFIG_IP_MULTIPLE_TABLES=y",
            "CONFIG_CFG80211_DEBUGFS=y",
            "CONFIG_CFG80211_CERTIFICATION_ONUS=y",
            "# CONFIG_CFG80211_REQUIRE_SIGNED_REGDB is not set",
            "# CONFIG_CFG80211_WEXT is not set",
            "CONFIG_BRCMDBG=y",
            "CONFIG_TUN=y",
            "CONFIG_WIREGUARD=y",
            "CONFIG_BLK_DEV_LOOP=y",
            "CONFIG_BLK_DEV_LOOP_MIN_COUNT=1",
            "CONFIG_USB_ACM=y",
            "CONFIG_USB_SERIAL=y",
            "CONFIG_USB_USBNET=y",
            "CONFIG_USB_RTL8152=y",
            "CONFIG_TCP_CONG_BBR=y",
            "CONFIG_NET_SCH_DEFAULT=y",
            "CONFIG_DEFAULT_FQ=y",
            "CONFIG_RFKILL=y",
            "# CONFIG_IO_URING is not set",
            "# CONFIG_SLUB_DEBUG is not set",
            "# CONFIG_XZ_DEC is not set",
            "# CONFIG_VT is not set",
            "# CONFIG_LEGACY_PTYS is not set",
            "# CONFIG_PTP_1588_CLOCK is not set",
            "# CONFIG_USB_GADGET is not set",
            "# CONFIG_USB_MUSB_HDRC is not set",
            "# CONFIG_IP_PNP is not set",
            "# CONFIG_IOSCHED_BFQ is not set",
            "# CONFIG_MFD_AXP20X is not set",
            "# CONFIG_PINCTRL_SUN8I_H3 is not set",
            "# CONFIG_SPI is not set",
        ):
            self.assertIn(opt, cfg)


if __name__ == "__main__":
    unittest.main()
