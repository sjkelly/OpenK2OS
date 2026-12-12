# Offline verification for declarative Rust k2raker packaging,
# K2OS s6 service & config wiring, and zero deprecated keys.
import os
import pathlib
import shutil
import subprocess
import unittest

ROOT = pathlib.Path(__file__).parents[1]


def _resolve_k2raker_bin() -> pathlib.Path | None:
    candidates = [
        os.environ.get("K2RAKER_BIN"),
        str(ROOT / "k2raker" / "k2raker"),
        str(ROOT / "target" / "release" / "k2raker"),
        str(ROOT / "target" / "debug" / "k2raker"),
        shutil.which("k2raker"),
    ]
    for cand in candidates:
        if not cand:
            continue
        p = pathlib.Path(cand)
        if p.is_file() and os.access(p, os.X_OK):
            # Preserve symlink path (argv[0] == ".../k2raker") for multi-call k2bin dispatch!
            return p.absolute()
    return None


class MoonrakerBundleTest(unittest.TestCase):
    def test_s6_service_runs_bundled_k2raker(self):
        svc = ROOT / "os" / "s6" / "services" / "moonraker" / "run"
        if not svc.is_file():
            self.skipTest("os/ not present")
        text = svc.read_text(encoding="utf-8")
        self.assertIn('"$BUNDLE/k2host/k2host"', text)
        self.assertNotIn("moonraker.py", text)
        self.assertNotIn("seed-k2cam-webcam", text)
        self.assertIn("--ui-ports 80,4409,4408", text)
        self.assertIn('cp /etc/moonraker.conf "$MOONRAKER_CONF"', text)

    def test_conf_uses_systemd_cli_and_drops_deprecated_options(self):
        conf_path = ROOT / "os" / "etc" / "moonraker.conf"
        if not conf_path.is_file():
            self.skipTest("os/etc/moonraker.conf not present")
        conf = conf_path.read_text(encoding="utf-8")
        self.assertNotIn("enable_inotify_warnings", conf)
        self.assertNotIn("/mnt/UDISK/mainsail-mainline", conf)
        self.assertIn("provider: systemd_cli", conf)
        self.assertIn("enable_auto_refresh: False", conf)

    def test_bundled_k2raker_reports_moonraker_api_1_4_0(self):
        k2raker_bin = _resolve_k2raker_bin()
        if k2raker_bin is None:
            self.skipTest("k2raker binary only present in assembled Nix or Cargo build tree")
        res = subprocess.run(
            [str(k2raker_bin), "--version"],
            capture_output=True,
            text=True,
            timeout=5,
            check=True,
        )
        ver = res.stdout.strip()
        self.assertIn("k2raker 0.1.0", ver)
        self.assertIn("Moonraker v0.9.3-k2-rust", ver)
        self.assertIn("API 1.4.0", ver)


if __name__ == "__main__":
    unittest.main()
