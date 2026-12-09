# Offline verification for declarative upstream Moonraker v0.9.3 packaging,
# K2OS s6 service & config wiring, and zero deprecated keys.
import pathlib
import unittest

ROOT = pathlib.Path(__file__).parents[1]


class MoonrakerBundleTest(unittest.TestCase):
    def test_s6_service_runs_bundled_upstream_moonraker(self):
        svc = ROOT / "os" / "s6" / "services" / "moonraker" / "run"
        if not svc.is_file():
            self.skipTest("os/ not present")
        text = svc.read_text()
        self.assertIn('"$BUNDLE/moonraker/moonraker/moonraker.py"', text)
        self.assertIn("cp /etc/moonraker.conf", text)

    def test_conf_uses_systemd_cli_and_drops_deprecated_options(self):
        conf_path = ROOT / "os" / "etc" / "moonraker.conf"
        if not conf_path.is_file():
            self.skipTest("os/etc/moonraker.conf not present")
        conf = conf_path.read_text()
        self.assertNotIn("enable_inotify_warnings", conf)
        self.assertNotIn("/mnt/UDISK/mainsail-mainline", conf)
        self.assertIn("provider: systemd_cli", conf)
        self.assertIn("enable_auto_refresh: False", conf)

    def test_bundled_upstream_moonraker_present(self):
        mr_root = ROOT / "moonraker" / "moonraker"
        if not mr_root.is_dir():
            self.skipTest("moonraker/ only present in assembled Nix tree")
        self.assertTrue((mr_root / "moonraker.py").is_file())
        ver = (mr_root / ".version").read_text().strip()
        self.assertTrue(ver.startswith("v0.9.3"), ver)
        server_py = (mr_root / "server.py").read_text()
        self.assertIn("API_VERSION = (1, 4, 0)", server_py)


if __name__ == "__main__":
    unittest.main()
