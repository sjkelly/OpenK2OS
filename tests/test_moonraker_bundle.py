# Offline verification for G1: declarative upstream Moonraker v0.9.3 packaging,
# Pillow 8 compatibility patch, init/config wiring, and zero deprecated keys.
import pathlib
import unittest

ROOT = pathlib.Path(__file__).parents[1]


class MoonrakerBundleTest(unittest.TestCase):
    def test_init_prefers_bundled_upstream_moonraker(self):
        init = (ROOT / "system" / "moonraker-mainline.init").read_text()
        self.assertIn("APP=/mnt/UDISK/moonraker-mainline/moonraker/moonraker.py", init)
        self.assertIn("APP=/usr/share/moonraker/moonraker.py", init)

    def test_conf_drops_deprecated_inotify_option(self):
        conf = (ROOT / "system" / "moonraker-mainline.conf").read_text()
        self.assertNotIn("enable_inotify_warnings", conf)
        self.assertIn("provider: systemd_cli", conf)

    def test_bundled_upstream_moonraker_present_and_patched(self):
        mr_root = ROOT / "moonraker" / "moonraker"
        if not mr_root.is_dir():
            self.skipTest("moonraker/ only present in assembled Nix tree")
        self.assertTrue((mr_root / "moonraker.py").is_file())
        ver = (mr_root / ".version").read_text().strip()
        self.assertTrue(ver.startswith("v0.9.3"), ver)
        server_py = (mr_root / "server.py").read_text()
        self.assertIn("API_VERSION = (1, 4, 0)", server_py)
        metadata_py = (mr_root / "components" / "file_manager" / "metadata.py").read_text()
        self.assertNotIn("Image.Resampling.LANCZOS", metadata_py)
        self.assertIn('getattr(Image, "Resampling", Image).LANCZOS', metadata_py)


if __name__ == "__main__":
    unittest.main()
