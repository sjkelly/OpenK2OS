#!/usr/bin/env python3
"""Offline unit tests for K2-OpenKlipper Phase 3 OS scripts & configuration.

Validates os/init, os/bin/systemctl, os/bin/get_sn_mac.sh, os/bin/udhcpc-script,
os/bin/k2-v4l-hotplug, os/etc/nginx.conf, and s6 service definitions without
requiring QEMU or live hardware.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
OS_DIR = REPO_ROOT / "os"


@unittest.skipUnless(OS_DIR.is_dir(), "os/ directory not present in assembled test-tree")
class TestPhase3OsScripts(unittest.TestCase):
    def test_required_os_files_exist_and_executable(self):
        exec_files = [
            "init",
            "bin/systemctl",
            "bin/k2-power",
            "bin/udhcpc-script",
            "bin/k2-v4l-hotplug",
            "bin/k2-usb-mount",
            "bin/get_sn_mac.sh",
            "s6/services/getty/run",
            "s6/services/net-eth0/run",
            "s6/services/net-wlan0/run",
            "s6/services/dropbear/run",
            "s6/services/ntpd/run",
            "s6/services/nginx/run",
            "s6/services/k2busd/run",
            "s6/services/klipper/run",
            "s6/services/moonraker/run",
            "s6/services/k2cam/run",
            "s6/services/helixscreen/run",
            "s6/services/tune-irq/run",
        ]
        for rel in exec_files:
            p = OS_DIR / rel
            self.assertTrue(p.is_file(), f"missing os/{rel}")
            self.assertTrue(os.access(p, os.X_OK), f"os/{rel} must be executable")
            text = p.read_text(encoding="utf-8")
            self.assertNotIn("/nix/store/", text, f"os/{rel} must not hardcode /nix/store")

    def test_init_preserves_phase1_overlay_isolation(self):
        text = (OS_DIR / "init").read_text(encoding="utf-8")
        # Phase 3 must isolate its writable overlay in /overlay/k2os/{upper,work}
        # so Phase 1 OpenWrt /overlay/upper stays untouched for lossless A/B rollback.
        self.assertIn("/overlay/k2os/upper", text)
        self.assertIn("/overlay/k2os/work", text)
        self.assertIn("exec /bin/s6-svscan /run/service", text)
        self.assertIn("/overlay/upper/etc/shadow", text)
        self.assertIn("/overlay/upper/etc/TZ", text)
        self.assertIn("k2-usb-mount coldplug", text)
        # Never mount /mnt/UDISK synchronously
        self.assertIn("noatime,nodiratime,commit=60", text)
        self.assertNotIn(",sync", text)

    def test_ntp_has_zero_aliyun_servers(self):
        lines = [
            ln for ln in (OS_DIR / "s6" / "services" / "ntpd" / "run").read_text(encoding="utf-8").splitlines()
            if not ln.lstrip().startswith("#")
        ]
        active = "\n".join(lines)
        self.assertNotIn("aliyun", active.lower())
        self.assertNotIn(".cn.pool.ntp.org", active.lower())
        self.assertIn("0.openwrt.pool.ntp.org", active)

    def test_nginx_conf_serves_mainsail_and_proxies_moonraker_and_k2cam(self):
        text = (OS_DIR / "etc" / "nginx.conf").read_text(encoding="utf-8")
        self.assertIn("listen 4409", text)
        self.assertIn("listen 4408", text)
        self.assertIn("server 127.0.0.1:7126;", text)
        self.assertIn("server 127.0.0.1:8080;", text)
        self.assertIn("location /webcam/", text)
        self.assertIn("location /websocket", text)
        self.assertIn("/tmp/okl-logs/nginx-error.log", text)

    def test_klipper_service_pinned_to_cpu1_and_others_to_cpu0(self):
        klip = (OS_DIR / "s6" / "services" / "klipper" / "run").read_text(encoding="utf-8")
        self.assertIn("taskset 0x2", klip)
        for svc in ("moonraker", "nginx", "k2cam", "k2busd", "dropbear", "net-eth0", "net-wlan0", "helixscreen"):
            txt = (OS_DIR / "s6" / "services" / svc / "run").read_text(encoding="utf-8")
            self.assertIn("taskset 0x1", txt, f"{svc} must be pinned to CPU0 (taskset 0x1)")
        helix = (OS_DIR / "s6" / "services" / "helixscreen" / "run").read_text(encoding="utf-8")
        self.assertIn("HELIX_PD_HELIX_DIR", helix)
        self.assertIn("helix-launcher.sh", helix)
        self.assertIn("270", helix)

    def test_systemctl_shim_state_dir_contract(self):
        with tempfile.TemporaryDirectory() as td:
            env = os.environ.copy()
            env["OKL_SHIM_STATE_DIR"] = td
            sc = str(OS_DIR / "bin" / "systemctl")

            # Initially inactive
            r = subprocess.run([sc, "is-active", "klipper.service"], env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 3)
            self.assertEqual(r.stdout.strip(), "inactive")

            # Start klipper and moonraker
            subprocess.run([sc, "start", "klipper"], env=env, check=True)
            subprocess.run([sc, "start", "moonraker.service"], env=env, check=True)

            r = subprocess.run([sc, "is-active", "klipper"], env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0)
            self.assertEqual(r.stdout.strip(), "active")

            r = subprocess.run(
                [sc, "show", "-p", "ActiveState,SubState", "klipper.service", "webcamd.service"],
                env=env,
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertIn("ActiveState=active\nSubState=running", r.stdout)
            self.assertIn("ActiveState=inactive\nSubState=dead", r.stdout)

            # list-units lists expected Moonraker ALLOWED_SERVICES units
            r = subprocess.run([sc, "list-units"], env=env, capture_output=True, text=True, check=True)
            self.assertIn("klipper.service loaded active running", r.stdout)
            self.assertIn("moonraker.service loaded active running", r.stdout)
            self.assertIn("webcamd.service loaded inactive dead", r.stdout)

            # Stop klipper
            subprocess.run([sc, "stop", "klipper"], env=env, check=True)
            r = subprocess.run([sc, "is-active", "klipper"], env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 3)

    def test_get_sn_mac_reads_board_identity(self):
        with tempfile.TemporaryDirectory() as td:
            id_file = Path(td) / "board-identity"
            id_file.write_text(
                "mac=112233445566\nsn=TESTSN001\nmodel=F008\nboard=CR0CN240319C13\nstructure_version=0\n",
                encoding="utf-8",
            )
            env = os.environ.copy()
            env["OKL_BOARD_IDENTITY"] = str(id_file)
            helper = str(OS_DIR / "bin" / "get_sn_mac.sh")
            for k, exp in (
                ("mac", "112233445566"),
                ("sn", "TESTSN001"),
                ("model", "F008"),
                ("board", "CR0CN240319C13"),
                ("structure_version", "0"),
            ):
                r = subprocess.run([helper, k], env=env, capture_output=True, text=True, check=True)
                self.assertEqual(r.stdout.strip(), exp)


if __name__ == "__main__":
    unittest.main()
