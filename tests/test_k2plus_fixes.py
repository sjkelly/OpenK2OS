import importlib.util
import os
import pathlib
import shlex
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).parents[1]
EXTRAS = ROOT / "klippy" / "extras"


def _load_extra(name):
    if "extras" not in sys.modules:
        pkg = types.ModuleType("extras")
        pkg.__path__ = [str(EXTRAS)]
        sys.modules["extras"] = pkg
    spec = importlib.util.spec_from_file_location(
        "extras." + name, EXTRAS / (name + ".py")
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules["extras." + name] = mod
    spec.loader.exec_module(mod)
    return mod


class K2PlusConfigFixesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg_path = ROOT / "config" / "mainline_stage2_k2plus.cfg"
        cls.cfg = cls.cfg_path.read_text(encoding="utf-8")

    def test_generated_k2plus_cfg_matches_script(self):
        spec = importlib.util.spec_from_file_location(
            "make_k2plus_cfg", ROOT / "tools" / "k2plus" / "make_k2plus_cfg.py"
        )
        gen = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gen)
        base = (ROOT / "config" / "mainline_stage2.cfg").read_text(encoding="utf-8")
        self.assertEqual(gen.apply(base), self.cfg)

    def test_pa_cal_run_uses_k2plus_chute_x(self):
        self.assertIn("params.XA|default(133)|float", self.cfg)
        self.assertIn("params.XB|default(147)|float", self.cfg)
        self.assertNotIn("params.XA|default(113)", self.cfg)
        self.assertNotIn("params.XB|default(127)", self.cfg)

    def test_start_print_allows_120c_bed(self):
        self.assertIn("bed_temp > 120", self.cfg)
        self.assertIn("START_PRINT BED_TEMP must be 0-120C", self.cfg)
        self.assertNotIn("bed_temp > 110", self.cfg)

    def test_resonance_tester_uses_k2plus_center(self):
        self.assertIn("probe_points: 175, 175, 175", self.cfg)
        self.assertNotIn("probe_points: 130, 130, 130", self.cfg)

    def test_input_shaper_uses_k2plus_1180_defaults(self):
        self.assertIn("shaper_freq_x: 50.8", self.cfg)
        self.assertIn("shaper_freq_y: 23.6", self.cfg)

    def test_line_purge_uses_350mm_bed_span(self):
        self.assertEqual(self.cfg.count("345 - total"), 2)
        self.assertNotIn("250 - total", self.cfg)

    def test_extruder_high_temp_pid_comments_match_k2plus(self):
        self.assertIn("#pid_Kp_high_temp: 16.443", self.cfg)
        self.assertIn("#pid_Ki_high_temp: 1.370", self.cfg)
        self.assertIn("#pid_Kd_high_temp: 49.329", self.cfg)


class BeltTensionSafetyTest(unittest.TestCase):
    def test_parks_at_purge_safe_y_lifts_z_and_disables_only_xy(self):
        _load_extra("k2_motor_proto")
        bt = _load_extra("k2_belt_tension")

        scripts = []

        class FakeToolhead:
            def get_status(self, et):
                return {
                    "homed_axes": "xyz",
                    "position": (175.0, 175.0, 2.0, 0.0),
                    "axis_minimum": (-10.0, -6.2, -10.0, 0.0),
                    "axis_maximum": (352.5, 400.0, 360.0, 0.0),
                }

        class FakeConfig:
            def __init__(self, printer):
                self._p = printer

            def get_printer(self):
                return self._p

            def getint(self, name, default=None, **kw):
                return default

            def getfloat(self, name, default=None, **kw):
                return default

        reactor = types.SimpleNamespace(monotonic=lambda: 0.0, pause=lambda t: None)
        gcode = types.SimpleNamespace(
            register_command=lambda *a, **k: None,
            run_script_from_command=lambda s: scripts.append(s),
        )
        cfs = types.SimpleNamespace(purge_safe_y=345.0)
        toolhead = FakeToolhead()
        objs = {"gcode": gcode, "toolhead": toolhead, "k2_cfs": cfs}
        printer = types.SimpleNamespace(
            get_reactor=lambda: reactor,
            lookup_object=lambda n, d=None: objs.get(n, d),
            register_event_handler=lambda *a: None,
            command_error=Exception,
        )
        mod = bt.K2BeltTension(FakeConfig(printer))
        mod._tighten = lambda axis, target, gcmd: target
        mod.read = lambda axis: {
            "hw": "0102", "sw": "0304", "place": 100,
            "idle_adc": 500000, "full_adc": 560000, "adc": 500000,
            "tension": 140.0, "calibrated": True, "ok": True,
        }

        class FakeGcmd:
            def get_int(self, name, default=0, **kw):
                return 1 if name == "CONFIRM" else default

            def get(self, name, default=""):
                return "X" if name == "AXES" else default

            def get_float(self, name, default=0.0, **kw):
                return default

            def respond_info(self, msg):
                pass

            def error(self, msg):
                return Exception(msg)

        mod.cmd_BELT_TENSION(FakeGcmd())

        # Z lifted before parking because Z=2.0 < 10
        self.assertIn("G1 Z10 F600", scripts)
        # Park Y clamped to purge_safe_y (345.0), NOT amax[1] - 20 = 380.0
        park_moves = [s for s in scripts if s.startswith("G1 X") and "Y" in s]
        self.assertEqual(len(park_moves), 1)
        self.assertIn("Y345.0", park_moves[0])
        self.assertNotIn("Y380.0", park_moves[0])
        # Never emits global M84; disables X and Y only so Z/Z1 stay powered
        self.assertNotIn("M84", scripts)
        self.assertIn("SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0", scripts)
        self.assertIn("SET_STEPPER_ENABLE STEPPER=stepper_y ENABLE=0", scripts)


class HarkUpdateShellQuoteTest(unittest.TestCase):
    def test_cmd_okl_update_quotes_shell_metacharacters(self):
        hu = _load_extra("hark_update")

        class FakeConfig:
            def __init__(self, printer):
                self._p = printer

            def get_printer(self):
                return self._p

            def get(self, name, default=None):
                if name == "repo":
                    return "owner/repo$(touch /tmp/pwn)"
                return default

            def getfloat(self, name, default=0.0, **kw):
                return default

            def getboolean(self, name, default=False):
                return default

        reactor = types.SimpleNamespace(monotonic=lambda: 0.0)
        gcode = types.SimpleNamespace(
            register_command=lambda *a, **k: None,
            respond_raw=lambda s: None,
        )
        printer = types.SimpleNamespace(
            get_reactor=lambda: reactor,
            lookup_object=lambda n, d=None: gcode if n == "gcode" else d,
            register_event_handler=lambda *a: None,
        )
        mod = hu.HarkUpdate(FakeConfig(printer))
        evil_tag = "v1.0.0; rm -rf / # 'quoted'"
        mod.status["latest"] = evil_tag
        mod.status["update_available"] = True

        gcmd = types.SimpleNamespace(
            get_int=lambda name, default=0, **kw: 1 if name == "CONFIRM" else default,
            respond_info=lambda m: None,
            error=lambda m: Exception(m),
        )

        captured = {}

        def fake_popen(cmd, **kw):
            captured["cmd"] = cmd
            return types.SimpleNamespace()

        with tempfile.NamedTemporaryFile() as tmp_log:
            with mock.patch.object(hu, "UPDATE_LOG", tmp_log.name), \
                 mock.patch.object(hu.subprocess, "Popen", side_effect=fake_popen):
                mod.cmd_OKL_UPDATE(gcmd)

        shell_script = captured["cmd"][2]
        expected_url = (
            "https://raw.githubusercontent.com/owner/repo$(touch /tmp/pwn)/"
            + evil_tag
            + "/install.sh"
        )
        self.assertIn(shlex.quote(expected_url), shell_script)
        self.assertIn("OKL_REF=" + shlex.quote(evil_tag), shell_script)
        # Ensure URL is passed via sys.argv[1], never interpolated into Python source
        self.assertIn("u.urlopen(sys.argv[1]", shell_script)


class ScriptAndNginxFixesTest(unittest.TestCase):
    def test_switch_to_mainline_checks_chelper_init_py(self):
        text = (ROOT / "switch-to-mainline.sh").read_text(encoding="utf-8")
        self.assertIn('klippy/chelper/__init__.py', text)

    def test_nginx_4409_has_webcam_location(self):
        text = (ROOT / "system-nginx.conf").read_text(encoding="utf-8")
        idx = text.index("listen 4409;")
        block_4409 = text[idx:]
        self.assertIn("location /webcam/", block_4409)
        self.assertIn("proxy_pass http://mjpgstreamer1/;", block_4409)

    def test_harkcam_resolves_by_id_in_mjpeg_mode(self):
        text = (ROOT / "harkcam" / "start.sh").read_text(encoding="utf-8")
        self.assertIn('CAM_DEV="/dev/v4l/by-id/$MAIN"', text)
        self.assertIn('harkcam.py 8080 "$CAM_DEV"', text)

    def test_k2plus_overrides_example_defaults(self):
        text = (ROOT / "config" / "k2plus-overrides.example.cfg").read_text(encoding="utf-8")
        self.assertIn("[hark_update]", text)
        self.assertIn("check_interval: 0", text)
        self.assertIn("notify: False", text)
        self.assertIn("variable_scrub_strip: False", text)
        self.assertIn("#probe_arm_below_z: 1.50", text)


class HardenOpenRoundTripTest(unittest.TestCase):
    def test_apply_audit_idempotent_and_restore_round_trip(self):
        script = ROOT / "system" / "harden-open.sh"
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td) / "root"
            backup = pathlib.Path(td) / "backup"
            # Populate fake OpenWrt 1.1.8.0 rootfs
            for rel in (
                "usr/bin/app-server",
                "usr/bin/web-server",
                "usr/bin/wifi-server",
                "usr/bin/webrtc",
                "usr/bin/master-server",
                "usr/bin/upgrade-server",
                "usr/bin/Monitor",
                "usr/bin/display-server",
                "usr/bin/audio-server",
                "usr/lib/libcrealitycloud.so",
                "usr/lib/libalibabacloud-oss-cpp-sdk.so",
                "usr/lib/libpaho-mqtt3a.so.1.3.1",
            ):
                p = root / rel
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text("fake:" + rel, encoding="utf-8")

            (root / "etc" / "rc.d").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "init.d").mkdir(parents=True, exist_ok=True)
            for link, target in (
                ("S99app", "../init.d/app"),
                ("S97webrtc", "../init.d/webrtc"),
                ("S99mdns", "../init.d/mdns"),
                ("S80adbd", "../init.d/adbd"),
            ):
                os.symlink(target, root / "etc" / "rc.d" / link)

            orig_sys = (
                "config system\n"
                "\toption hostname 'creality'\n\n"
                "config timeserver 'ntp'\n"
                "\tlist server 'ntp5.aliyun.com'\n"
                "\tlist server '0.openwrt.pool.ntp.org'\n"
                "\tlist server '0.cn.pool.ntp.org'\n"
                "\toption enable '1'\n"
                "\toption enable_server '0'\n"
            )
            (root / "etc" / "config").mkdir(parents=True, exist_ok=True)
            (root / "etc" / "config" / "system").write_text(orig_sys, encoding="utf-8")

            orig_hosts = "127.0.0.1 localhost\n"
            (root / "etc" / "hosts").write_text(orig_hosts, encoding="utf-8")

            env = dict(os.environ, OKL_ROOT=str(root))

            # Audit fails before hardening
            pre = subprocess.run(
                ["sh", str(script), "audit"], env=env, capture_output=True, text=True
            )
            self.assertNotEqual(pre.returncode, 0)

            # Apply hardening
            res = subprocess.run(
                ["sh", str(script), "apply", str(backup)],
                env=env, capture_output=True, text=True
            )
            self.assertEqual(res.returncode, 0, msg=res.stdout + res.stderr)

            # Audit passes after hardening
            aud = subprocess.run(
                ["sh", str(script), "audit"], env=env, capture_output=True, text=True
            )
            self.assertEqual(aud.returncode, 0, msg=aud.stdout + aud.stderr)

            # Check concrete changes
            self.assertFalse((root / "usr" / "bin" / "app-server").exists())
            self.assertFalse((root / "usr" / "lib" / "libcrealitycloud.so").exists())
            self.assertTrue((root / "etc" / "init.d" / "wifi-open").is_file())
            self.assertTrue((root / "etc" / "rc.d" / "S21wifi-open").is_symlink())
            self.assertFalse((root / "etc" / "rc.d" / "S99app").exists())
            sys_after = (root / "etc" / "config" / "system").read_text(encoding="utf-8")
            self.assertNotIn("aliyun", sys_after)
            self.assertNotIn("0.cn.pool.ntp.org", sys_after)
            self.assertIn("pool.ntp.org", sys_after)
            hosts_after = (root / "etc" / "hosts").read_text(encoding="utf-8")
            self.assertIn("mqtt.crealitycloud.com", hosts_after)

            # Second apply is idempotent (no duplicate sinkhole blocks)
            res2 = subprocess.run(
                ["sh", str(script), "apply", str(backup)],
                env=env, capture_output=True, text=True
            )
            self.assertEqual(res2.returncode, 0, msg=res2.stdout + res2.stderr)
            hosts_after2 = (root / "etc" / "hosts").read_text(encoding="utf-8")
            self.assertEqual(hosts_after2.count("# BEGIN K2-OPENKLIPPER SINKHOLE"), 1)

            # Restore brings stock state back cleanly
            rest = subprocess.run(
                ["sh", str(script), "restore", str(backup)],
                env=env, capture_output=True, text=True
            )
            self.assertEqual(rest.returncode, 0, msg=rest.stdout + rest.stderr)
            self.assertTrue((root / "usr" / "bin" / "app-server").is_file())
            self.assertTrue((root / "usr" / "lib" / "libcrealitycloud.so").is_file())
            self.assertFalse((root / "etc" / "init.d" / "wifi-open").exists())
            self.assertFalse((root / "etc" / "rc.d" / "S21wifi-open").exists())
            self.assertTrue((root / "etc" / "rc.d" / "S99app").is_symlink())
            self.assertEqual(
                (root / "etc" / "config" / "system").read_text(encoding="utf-8"),
                orig_sys,
            )
            self.assertEqual(
                (root / "etc" / "hosts").read_text(encoding="utf-8"),
                orig_hosts,
            )


if __name__ == "__main__":
    unittest.main()
