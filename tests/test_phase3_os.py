#!/usr/bin/env python3
"""Offline unit tests for K2-OpenKlipper Phase 3 OS scripts & configuration.

Validates os/init, pure-Rust k2init (s6-svscan/s6-svc/s6-svstat/systemctl),
os/bin/get_sn_mac.sh, os/bin/udhcpc-script, os/bin/k2-v4l-hotplug, multi-call
k2bin assembly, and service definitions without requiring QEMU or live hardware.
"""

import importlib.util
import os
import shutil
import subprocess
import sys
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
            "bin/k2-power",
            "bin/udhcpc-script",
            "bin/wpa-udhcpc-action",
            "bin/k2-v4l-hotplug",
            "bin/k2-usb-mount",
            "bin/storage-links.sh",
            "bin/get_sn_mac.sh",
            "etc/helixscreen/hooks-k2-openklipper.sh",
            "s6/services/getty/run",
            "s6/services/net-eth0/run",
            "s6/services/net-wlan0/run",
            "s6/services/dropbear/run",
            "s6/services/ntpd/run",
            "s6/services/k2host/run",
            "s6/services/k2cam/run",
            "s6/services/helixscreen/run",
        ]
        for rel in exec_files:
            p = OS_DIR / rel
            self.assertTrue(p.is_file(), f"missing os/{rel}")
            self.assertTrue(os.access(p, os.X_OK), f"os/{rel} must be executable")
            text = p.read_text(encoding="utf-8")
            self.assertNotIn("/nix/store/", text, f"os/{rel} must not hardcode /nix/store")
            active_lines = "\n".join(
                ln for ln in text.splitlines() if not ln.lstrip().startswith("#")
            )
            self.assertNotIn("python", active_lines.lower(), f"os/{rel} must not invoke python")
        for alias in ("klipper", "moonraker"):
            ap = OS_DIR / "s6" / "services" / alias
            self.assertTrue(ap.is_symlink(), f"os/s6/services/{alias} must symlink to k2host")
            self.assertEqual(os.readlink(ap), "k2host")
        for retired in (
            "etc/nginx.conf",
            "s6/services/nginx",
            "s6/services/nginx/run",
            "s6/services/k2busd",
            "s6/services/k2busd/run",
            "s6/services/tune-irq",
            "s6/services/tune-irq/run",
            "src",
            "src/systemctl.c",
            "bin/seed-k2cam-webcam",
            "bin/sudo",
            "bin/shutdown",
            "bin/systemd-detect-virt",
        ):
            self.assertFalse((OS_DIR / retired).exists(), f"retired os/{retired} must not exist")
        k2init_rs = REPO_ROOT / "k2init" / "src" / "lib.rs"
        if k2init_rs.is_file():
            self.assertNotIn("/nix/store/", k2init_rs.read_text(encoding="utf-8"))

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
        # wpa_cli & HelixScreen UNIX client socket directory + debugfs + fast boot
        self.assertIn("/run/wpa_supplicant/client", text)
        self.assertIn("mount -t debugfs", text)
        self.assertIn("mount_ext4_fast", text)
        self.assertIn("/opt/helixscreen/bin/helix-splash", text)
        self.assertIn("4021000.mmc", text)
        self.assertIn("F021) _want_host=k2 ;;", text)
        self.assertIn("F012) _want_host=k2pro ;;", text)
        self.assertIn("/proc/irq/default_smp_affinity", text)
        self.assertIn("/sys/devices/virtual/workqueue/*/cpumask", text)

        kcfg_path = REPO_ROOT / "kernel" / "k2plus.config"
        if kcfg_path.is_file():
            kcfg = kcfg_path.read_text(encoding="utf-8")
            self.assertIn("CONFIG_RCU_EXPERT=y", kcfg)
            self.assertIn("CONFIG_RCU_NOCB_CPU=y", kcfg)
        dts_path = REPO_ROOT / "kernel" / "sun8i-t113i-creality-k2plus.dts"
        if dts_path.is_file():
            dts = dts_path.read_text(encoding="utf-8")
            self.assertIn("irqaffinity=0 rcu_nocbs=1", dts)

    def test_wifi_supervisor_and_dhcp_dual_nic_isolation(self):
        wlan_run = (OS_DIR / "s6" / "services" / "net-wlan0" / "run").read_text(encoding="utf-8")
        self.assertIn("/run/wpa_supplicant/client", wlan_run)
        self.assertIn("p2p_disabled=1", wlan_run)
        self.assertIn("wpa-udhcpc-action", wlan_run)
        # Must supervise children via wait + trap rather than exec'ing over the trap
        self.assertNotIn("exec taskset 0x1 /usr/sbin/wpa_supplicant", wlan_run)
        self.assertIn('wait "$WPA_PID"', wlan_run)

        udhcpc = (OS_DIR / "bin" / "udhcpc-script").read_text(encoding="utf-8")
        self.assertIn("calc_cidr()", udhcpc)
        self.assertIn('table "$metric"', udhcpc)
        self.assertIn('ip rule add from "$IP/32" lookup "$metric" pref "$metric"', udhcpc)

        # Verify calc_cidr math and wpa-udhcpc-action USR1 signaling in POSIX sh
        r = subprocess.run(
            [
                "sh",
                "-c",
                f'eval "$(sed -n "/^calc_cidr()/,/^}}/p" {OS_DIR / "bin" / "udhcpc-script"})"; '
                'calc_cidr 192.168.1.146 255.255.255.0; calc_cidr 10.20.30.45 255.255.240.0',
            ],
            capture_output=True,
            text=True,
            check=True,
        )
        self.assertEqual(r.stdout.strip().splitlines(), ["192.168.1.0/24 24", "10.20.16.0/20 20"])

        rootfs_nix = (REPO_ROOT / "nix" / "rootfs-k2plus.nix").read_text(encoding="utf-8")
        if rootfs_nix:
            self.assertIn("net.ipv4.conf.all.arp_ignore=1", rootfs_nix)
            self.assertIn("net.ipv4.conf.all.arp_announce=2", rootfs_nix)
            self.assertIn("net.ipv4.conf.all.ignore_routes_with_linkdown=1", rootfs_nix)

    def test_ntp_has_zero_aliyun_servers(self):
        lines = [
            ln for ln in (OS_DIR / "s6" / "services" / "ntpd" / "run").read_text(encoding="utf-8").splitlines()
            if not ln.lstrip().startswith("#")
        ]
        active = "\n".join(lines)
        self.assertNotIn("aliyun", active.lower())
        self.assertNotIn(".cn.pool.ntp.org", active.lower())
        self.assertIn("0.openwrt.pool.ntp.org", active)

    def test_nginx_and_legacy_shims_retired_and_k2bin_wired(self):
        init_txt = (OS_DIR / "init").read_text(encoding="utf-8")
        self.assertNotIn("nginx", init_txt)
        power_txt = (OS_DIR / "bin" / "k2-power").read_text(encoding="utf-8")
        self.assertNotIn("nginx", power_txt)
        k2init_rs = REPO_ROOT / "k2init" / "src" / "lib.rs"
        if k2init_rs.is_file():
            sc_txt = k2init_rs.read_text(encoding="utf-8")
            self.assertIn('c"/sbin/reboot"', sc_txt)
            self.assertIn('c"/sbin/poweroff"', sc_txt)

        flake_path = REPO_ROOT / "flake.nix"
        if flake_path.is_file():
            flake_txt = flake_path.read_text(encoding="utf-8")
            self.assertIn("-p k2bin --bin k2bin", flake_txt)
            self.assertIn("gzip -9 -f -n", flake_txt)
            self.assertIn('"k2init"', flake_txt)
            self.assertIn('"k2klippy"', flake_txt)

        assemble_py = REPO_ROOT / "tools" / "assemble.py"
        self.assertTrue(assemble_py.is_file(), "missing tools/assemble.py")
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            fake_src = td_path / "src"
            (fake_src / "upstream" / "klipper" / "klippy").mkdir(parents=True)
            (fake_src / "upstream" / "klipper" / "klippy" / "klippy.py").write_text("# stub\n", encoding="utf-8")
            (fake_src / "VERSION").write_text("0.4.25-test\n", encoding="utf-8")
            bins_dir = td_path / "bins"
            bins_dir.mkdir()
            (bins_dir / "k2bin").write_bytes(b"#!/bin/sh\nexit 0\n")
            (bins_dir / "k2bin").chmod(0o755)
            out1 = td_path / "out_multicall"
            subprocess.run(
                [
                    sys.executable,
                    str(assemble_py),
                    "--source-root",
                    str(fake_src),
                    "--out",
                    str(out1),
                    "--bins-dir",
                    str(bins_dir),
                    "--skip-k2plus-regen",
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertTrue((out1 / "k2bin" / "k2bin").is_file())
            self.assertFalse((out1 / "k2bin" / "k2bin").is_symlink())
            for bname in ("k2busd", "k2cam", "k2gcode", "k2host", "k2init", "k2klippy", "k2pa", "k2raker", "k2vision"):
                bp = out1 / bname / bname
                self.assertTrue(bp.is_symlink(), f"{bname}/{bname} must symlink to ../k2bin/k2bin")
                self.assertEqual(os.readlink(bp), "../k2bin/k2bin")
            self.assertTrue((out1 / "klippy" / "klippy.py").is_file())

            # --no-python-klippy omits klippy/ and CFFI .so directories completely
            out_nopy = td_path / "out_nopy"
            subprocess.run(
                [
                    sys.executable,
                    str(assemble_py),
                    "--source-root",
                    str(fake_src),
                    "--out",
                    str(out_nopy),
                    "--no-python-klippy",
                    "--bins-dir",
                    str(bins_dir),
                    "--skip-k2plus-regen",
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertFalse((out_nopy / "klippy").exists())
            self.assertFalse((out_nopy / "k2fast").exists())
            self.assertFalse((out_nopy / "k2prtouch").exists())
            for bname in ("k2busd", "k2cam", "k2gcode", "k2host", "k2init", "k2klippy", "k2pa", "k2raker", "k2vision"):
                self.assertTrue((out_nopy / bname / bname).is_symlink())

            # Standalone --<bname> override fallback still copies directly
            standalone = td_path / "custom_k2raker"
            standalone.write_bytes(b"#!/bin/sh\necho standalone\n")
            standalone.chmod(0o755)
            out2 = td_path / "out_override"
            subprocess.run(
                [
                    sys.executable,
                    str(assemble_py),
                    "--source-root",
                    str(fake_src),
                    "--out",
                    str(out2),
                    "--bins-dir",
                    str(bins_dir),
                    "--k2raker",
                    str(standalone),
                    "--skip-k2plus-regen",
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertFalse((out2 / "k2raker" / "k2raker").is_symlink())
            self.assertTrue((out2 / "k2cam" / "k2cam").is_symlink())

    def test_klipper_service_pinned_to_cpu1_and_others_to_cpu0(self):
        khost = (OS_DIR / "s6" / "services" / "k2host" / "run").read_text(encoding="utf-8")
        self.assertIn('exec "$BUNDLE/k2host/k2host"', khost)
        # k2host must NOT wrap the entire process in a single-core taskset mask so its
        # internal threads can pin k2klippy+serialqueue to CPU1 and k2raker+k2busd to CPU0.
        self.assertNotIn('exec taskset 0x1 "$BUNDLE/k2host/k2host"', khost)
        self.assertNotIn('exec taskset 0x2 "$BUNDLE/k2host/k2host"', khost)
        self.assertNotIn("klippy.py", khost)
        self.assertNotIn("python", khost)
        for svc in ("k2cam", "dropbear", "net-eth0", "net-wlan0", "helixscreen"):
            txt = (OS_DIR / "s6" / "services" / svc / "run").read_text(encoding="utf-8")
            self.assertIn("taskset 0x1", txt, f"{svc} must be pinned to CPU0 (taskset 0x1)")
        helix = (OS_DIR / "s6" / "services" / "helixscreen" / "run").read_text(encoding="utf-8")
        self.assertIn("HELIX_DIR=/opt/helixscreen", helix)
        self.assertIn("HELIX_RUN_CFG=/run/helixscreen/config", helix)
        self.assertIn("HELIX_PD_HELIX_DIR", helix)
        self.assertNotIn("helix-launcher.sh", helix)
        self.assertIn('exec taskset 0x1 nice -n "${HELIX_NICE:-10}" "$HELIX_BIN"', helix)
        self.assertIn("nc -z 127.0.0.1 7126", helix)
        self.assertIn("Creality K2 (OpenKlipper)", helix)
        self.assertIn("Creality K2 Pro (OpenKlipper)", helix)
        self.assertIn("270", helix)

        rootfs_nix = (REPO_ROOT / "nix" / "rootfs-k2plus.nix").read_text(encoding="utf-8")
        self.assertNotIn("pythonEnv", rootfs_nix)
        self.assertNotIn("prebake_jinja_cache", rootfs_nix)
        self.assertIn("127.0.0.1 localhost k2plus k2pro k2", rootfs_nix)
        self.assertIn("-b 131072", rootfs_nix)

        self.assertIn("F021|F012)", khost)
        self.assertIn("k2plus-overrides.example.cfg", khost)
        self.assertIn('cp "$OVERRIDES_TMPL" "$CONF/printer-overrides.cfg"', khost)
        self.assertNotIn("seed-k2cam-webcam", khost)

    _cached_cargo_td: "tempfile.TemporaryDirectory | None" = None
    _cached_target_bin: "Path | None" = None

    def _ensure_systemctl_bin(self, tmpdir: Path) -> str:
        cls = type(self)
        prebuilt = OS_DIR / "bin" / "systemctl"
        if prebuilt.exists() and os.access(prebuilt, os.X_OK):
            return str(prebuilt)
        if cls._cached_target_bin is not None and cls._cached_target_bin.is_file():
            out = tmpdir / "systemctl"
            if out.exists() or out.is_symlink():
                out.unlink()
            os.symlink(cls._cached_target_bin, out)
            return str(out)

        k2init_src = REPO_ROOT / "k2init" / "src" / "lib.rs"
        src_mtime = k2init_src.stat().st_mtime if k2init_src.is_file() else 0.0
        env_cands = [os.environ.get("K2INIT_BIN"), os.environ.get("K2BIN_BIN")]
        file_cands = [
            str(REPO_ROOT / "k2bin" / "k2bin"),
            str(REPO_ROOT / "target" / "release" / "k2bin"),
            str(REPO_ROOT / "target" / "debug" / "k2bin"),
            str(REPO_ROOT / "target" / "release" / "k2init"),
            str(REPO_ROOT / "target" / "debug" / "k2init"),
        ]
        target_bin = None
        for idx, cand in enumerate(env_cands + file_cands):
            if not cand:
                continue
            cand_path = Path(cand)
            if not (cand_path.is_file() and os.access(cand_path, os.X_OK)):
                continue
            # Skip stale target/ binaries older than k2init/src/lib.rs unless explicitly set via env
            if idx >= len(env_cands) and cand_path.stat().st_mtime < src_mtime:
                continue
            resolved = cand_path.resolve()
            probe = tmpdir / "systemctl_probe"
            if probe.exists() or probe.is_symlink():
                probe.unlink()
            os.symlink(resolved, probe)
            try:
                pr = subprocess.run([str(probe), "--version"], capture_output=True, text=True)
                if pr.returncode == 0 and "K2-OpenKlipper s6" in pr.stdout:
                    target_bin = resolved
                    break
            finally:
                if probe.exists() or probe.is_symlink():
                    probe.unlink()

        if target_bin is None:
            cargo = shutil.which("cargo")
            if cargo is None:
                import glob as _glob

                matches = sorted(_glob.glob("/nix/store/*-rust-default-*/bin/cargo"))
                if matches:
                    cargo = matches[-1]
            self.assertIsNotNone(cargo, "prebuilt os/bin/systemctl or cargo required for k2init")
            if cls._cached_cargo_td is None:
                import atexit

                cls._cached_cargo_td = tempfile.TemporaryDirectory(prefix="k2init_test_")
                atexit.register(cls._cached_cargo_td.cleanup)
            cargo_td = Path(cls._cached_cargo_td.name)
            env = os.environ.copy()
            env["PATH"] = f"{Path(cargo).parent}:{env.get('PATH', '')}"
            subprocess.run(
                [cargo, "build", "--offline", "--target-dir", str(cargo_td), "-p", "k2init"],
                cwd=str(REPO_ROOT),
                env=env,
                check=True,
                capture_output=True,
                text=True,
            )
            target_bin = cargo_td / "debug" / "k2init"

        cls._cached_target_bin = target_bin
        out = tmpdir / "systemctl"
        if out.exists() or out.is_symlink():
            out.unlink()
        os.symlink(target_bin, out)
        return str(out)

    def test_systemctl_shim_state_dir_contract(self):
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            env = os.environ.copy()
            env["OKL_SHIM_STATE_DIR"] = td
            sc = self._ensure_systemctl_bin(td_path)

            # --version succeeds for Moonraker check_sudo_access
            r = subprocess.run([sc, "--version"], env=env, capture_output=True, text=True, check=True)
            self.assertIn("K2-OpenKlipper s6", r.stdout)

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

            # --value format matches Moonraker SystemdCliProvider parser
            r = subprocess.run(
                [sc, "show", "-p", "ActiveState,SubState", "--value", "klipper", "webcamd"],
                env=env,
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(r.stdout, "active\nrunning\n\ninactive\ndead\n")

            # list-units lists expected Moonraker ALLOWED_SERVICES units
            r = subprocess.run([sc, "list-units"], env=env, capture_output=True, text=True, check=True)
            self.assertIn("klipper.service loaded active running", r.stdout)
            self.assertIn("moonraker.service loaded active running", r.stdout)
            self.assertIn("webcamd.service loaded inactive dead", r.stdout)

            # Stop klipper + verify reboot/poweroff shim action logging
            subprocess.run([sc, "stop", "klipper"], env=env, check=True)
            r = subprocess.run([sc, "is-active", "klipper"], env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 3)
            subprocess.run([sc, "reboot"], env=env, check=True)
            subprocess.run([sc, "poweroff"], env=env, check=True)
            actions = (td_path / "actions.log").read_text(encoding="utf-8").splitlines()
            self.assertEqual(actions[-2:], ["reboot", "poweroff"])

    def test_systemctl_reads_s6_binary_status(self):
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            sc = self._ensure_systemctl_bin(td_path)
            svc_root = td_path / "service"
            env = os.environ.copy()
            env.pop("OKL_SHIM_STATE_DIR", None)
            env["OKL_S6_SERVICE_DIR"] = str(svc_root)

            def make_s6_svc(name: str, pid: int, flags: int) -> int:
                sup = svc_root / name / "supervise"
                sup.mkdir(parents=True)
                ctl = sup / "control"
                os.mkfifo(ctl, 0o600)
                # Hold the read end open like s6-supervise does
                rfd = os.open(ctl, os.O_RDONLY | os.O_NONBLOCK)
                pack = bytearray(35)
                pack[24:32] = pid.to_bytes(8, "big")
                pack[34] = flags
                (sup / "status").write_bytes(bytes(pack))
                return rfd

            fds = []
            try:
                fds.append(make_s6_svc("klipper", pid=4242, flags=0x04))   # UP
                fds.append(make_s6_svc("moonraker", pid=0, flags=0x00))    # DOWN (pid=0)
                fds.append(make_s6_svc("k2busd", pid=99, flags=0x02))      # DOWN (flagfinishing)
                # k2cam: pid!=0 but supervisor FIFO has no reader -> DOWN (ENXIO)
                sup_dead = svc_root / "k2cam" / "supervise"
                sup_dead.mkdir(parents=True)
                os.mkfifo(sup_dead / "control", 0o600)
                pack_dead = bytearray(35)
                pack_dead[24:32] = (777).to_bytes(8, "big")
                (sup_dead / "status").write_bytes(bytes(pack_dead))

                r = subprocess.run(
                    [sc, "show", "-p", "ActiveState,SubState", "--value",
                     "klipper", "moonraker", "klipper-k2busd", "webcamd"],
                    env=env,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                self.assertEqual(
                    r.stdout,
                    "active\nrunning\n\ninactive\ndead\n\ninactive\ndead\n\ninactive\ndead\n",
                )
            finally:
                for fd in fds:
                    os.close(fd)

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

    def test_deploy_os_ab_slot_safety(self):
        deploy_os_path = REPO_ROOT / "nix" / "deploy-os.py"
        if not deploy_os_path.is_file():
            self.skipTest("nix/deploy-os.py not present")
        spec = importlib.util.spec_from_file_location("deploy_os", deploy_os_path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["deploy_os"] = mod
        spec.loader.exec_module(mod)

        # Active Slot A -> must target Slot B (mmcblk0p5 + mmcblk0p7)
        self.assertEqual(mod.detect_active_slot("console=ttyS0 root=/dev/mmcblk0p6 rootwait"), "A")
        t_b = mod.select_target_slot("A")
        self.assertEqual((t_b.name, t_b.boot_part, t_b.boot_dev, t_b.rootfs_part, t_b.rootfs_dev),
                         ("B", "bootB", "/dev/mmcblk0p5", "rootfsB", "/dev/mmcblk0p7"))

        # Active Slot B -> must target Slot A (mmcblk0p4 + mmcblk0p6)
        self.assertEqual(mod.detect_active_slot("console=ttyS0 root=/dev/mmcblk0p7 rootwait"), "B")
        t_a = mod.select_target_slot("B")
        self.assertEqual((t_a.name, t_a.boot_part, t_a.boot_dev, t_a.rootfs_part, t_a.rootfs_dev),
                         ("A", "bootA", "/dev/mmcblk0p4", "rootfsA", "/dev/mmcblk0p6"))

        # One-shot trial U-Boot command must NEVER contain quotes
        trial_b = mod.format_oneshot_trial(t_b)
        self.assertEqual(trial_b, "setenv boot_normal run boot_safe;saveenv;sunxi_flash read 43000000 bootB;bootm 43000000")
        self.assertNotIn('"', trial_b)
        self.assertNotIn("'", trial_b)

        # Boot image verification catches mismatched slot or missing RTL8201F PHY ID
        with tempfile.TemporaryDirectory() as td:
            good_b = Path(td) / "good_b.img"
            good_b.write_bytes(b"hdr root=/dev/mmcblk0p7 ethernet-phy-id001c.c816 tail")
            mod.verify_bootimg_targets_slot(good_b, t_b)

            wrong_slot = Path(td) / "wrong.img"
            wrong_slot.write_bytes(b"hdr root=/dev/mmcblk0p6 ethernet-phy-id001c.c816 tail")
            with self.assertRaises(ValueError):
                mod.verify_bootimg_targets_slot(wrong_slot, t_b)

            no_phy = Path(td) / "nophy.img"
            no_phy.write_bytes(b"hdr root=/dev/mmcblk0p7 tail")
            with self.assertRaises(ValueError):
                mod.verify_bootimg_targets_slot(no_phy, t_b)

        # Without K2_PASSWORD, ssh_base_cmd must allow OpenSSH ControlMaster sockets and set BatchMode=yes
        old_pw = os.environ.pop("K2_PASSWORD", None)
        try:
            cmd_key = mod.ssh_base_cmd("192.168.1.146", "root", 22)
            self.assertIn("BatchMode=yes", cmd_key)
            self.assertNotIn("ControlMaster=no", cmd_key)
            self.assertNotIn("ControlPath=none", cmd_key)
        finally:
            if old_pw is not None:
                os.environ["K2_PASSWORD"] = old_pw

    def test_klipper_gcode_macro_jinja_bytecode_cache(self):
        gm_path = REPO_ROOT / "klippy" / "extras" / "gcode_macro.py"
        if not gm_path.is_file():
            self.skipTest("assembled klippy/extras/gcode_macro.py not present")
        spec = importlib.util.spec_from_file_location("okl_gcode_macro_test", gm_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        import jinja2

        env = jinja2.Environment("{%", "%}", "{", "}")
        script = "{% if val > 10 %}M118 HIGH={val}{% else %}M118 LOW={val}{% endif %}"

        with tempfile.TemporaryDirectory() as td:
            pre_dir = Path(td) / "prebaked"
            rt_dir = Path(td) / "runtime"
            old_pre = mod._PREBAKED_JINJA_CACHE_DIR
            old_rt_env = os.environ.get("OKL_RUNTIME_JINJA_CACHE_DIR")
            try:
                # 1. Pre-bake cache hit renders identically without touching runtime cache
                n = mod.prebake_jinja_cache(str(pre_dir), [script, ""])
                self.assertEqual(n, 2)
                mod._PREBAKED_JINJA_CACHE_DIR = str(pre_dir)
                os.environ["OKL_RUNTIME_JINJA_CACHE_DIR"] = str(rt_dir)
                tmpl = mod._load_or_compile_template(env, script)
                self.assertEqual(tmpl.render({"val": 42}), "M118 HIGH=42")
                self.assertEqual(tmpl.render({"val": 3}), "M118 LOW=3")
                self.assertFalse(rt_dir.exists())

                # 2. Runtime cache miss writes .bc atomically to runtime dir and hits on reload
                custom_script = "G1 X{x} Y{y} F6000"
                tmpl2 = mod._load_or_compile_template(env, custom_script)
                self.assertEqual(tmpl2.render({"x": 150, "y": 175}), "G1 X150 Y175 F6000")
                bc_files = list(rt_dir.glob("*.bc"))
                self.assertEqual(len(bc_files), 1)
                tmpl2_hit = mod._load_or_compile_template(env, custom_script)
                self.assertEqual(tmpl2_hit.render({"x": 10, "y": 20}), "G1 X10 Y20 F6000")

                # 3. TemplateSyntaxError still surfaces through TemplateWrapper as gcode.error
                class DummyGCode:
                    class error(Exception):
                        pass

                class DummyMacroObj:
                    @staticmethod
                    def create_template_context():
                        return {}

                class DummyPrinter:
                    class config_error(Exception):
                        pass

                    @staticmethod
                    def lookup_object(name):
                        return DummyGCode if name == "gcode" else DummyMacroObj

                with self.assertRaises(DummyGCode.error) as ctx:
                    mod.TemplateWrapper(DummyPrinter(), env, "gcode_macro BAD:gcode", "{% if unclosed %}")
                self.assertIn("Error loading template 'gcode_macro BAD:gcode'", str(ctx.exception))
            finally:
                mod._PREBAKED_JINJA_CACHE_DIR = old_pre
                if old_rt_env is None:
                    os.environ.pop("OKL_RUNTIME_JINJA_CACHE_DIR", None)
                else:
                    os.environ["OKL_RUNTIME_JINJA_CACHE_DIR"] = old_rt_env

    def test_k2raker_cutover_lean_python_env_and_systemctl_pid_status(self):
        mr = (OS_DIR / "s6" / "services" / "moonraker" / "run").read_text(encoding="utf-8")
        self.assertIn('"$BUNDLE/k2host/k2host"', mr)
        self.assertNotIn("moonraker.py", mr)

        rootfs_nix = (REPO_ROOT / "nix" / "rootfs-k2plus.nix").read_text(encoding="utf-8")
        self.assertIn("opt/k2-openklipper/k2host/k2host", rootfs_nix)
        self.assertIn("opt/k2-openklipper/k2raker/k2raker", rootfs_nix)
        self.assertIn("opt/k2-openklipper/k2klippy/k2klippy", rootfs_nix)
        self.assertIn("opt/k2-openklipper/k2init/k2init", rootfs_nix)
        for dropped_pkg in (
            "pythonEnv",
            "hostJinjaPython",
            "pkgs.cacert",
            "usr/bin/python",
            "c_helper.so",
            "libk2fast.so",
            "libk2prtouch.so",
            "ps.cffi",
            "ps.greenlet",
            "ps.jinja2",
            "ps.markupsafe",
            "ps.pyserial",
            "ps.tornado",
            "ps.lmdb",
            "ps.streaming-form-data",
            "ps.distro",
            "ps.inotify-simple",
            "ps.zeroconf",
            "ps.preprocess-cancellation",
            "ps.pyyaml",
            "ps.importlib-metadata",
            "dbusNextLean",
            "ps.libnacl",
            "pillowLean",
            "ps.pyserial-asyncio",
        ):
            self.assertNotIn(dropped_pkg, rootfs_nix)
        self.assertNotIn("iproute2Lean", rootfs_nix)
        self.assertNotIn("nginxLean", rootfs_nix)
        self.assertNotIn("usr/sbin/nginx", rootfs_nix)
        self.assertNotIn("systemctlBin", rootfs_nix)
        self.assertNotIn("s6Pkg", rootfs_nix)
        self.assertIn("opt/k2-openklipper/k2bin/k2bin", rootfs_nix)
        self.assertIn("CONFIG_TLS=internal", rootfs_nix)
        self.assertIn("vm.swappiness=10", rootfs_nix)
        self.assertIn("vm.stat_interval=10", rootfs_nix)
        self.assertIn("/opt/helixscreen/assets/zoneinfo", rootfs_nix)
        self.assertIn("banned_store_prefixes", rootfs_nix)
        self.assertIn('fn.endswith((".py", ".pyc", ".pyo"))', rootfs_nix)
        self.assertIn("Store GC kept", rootfs_nix)
        self.assertIn("missing DT_NEEDED", rootfs_nix)

        check_py_path = REPO_ROOT / "nix" / "check-printer.py"
        check_py = check_py_path.read_text(encoding="utf-8")
        self.assertNotIn("ip -br", check_py)
        self.assertIn("ip -4 -o addr show", check_py)
        spec_cp = importlib.util.spec_from_file_location("check_printer_mod", check_py_path)
        cp_mod = importlib.util.module_from_spec(spec_cp)
        spec_cp.loader.exec_module(cp_mod)
        self.assertNotIn("python", cp_mod.REMOTE_AUDIT.lower())

        deploy_py_path = REPO_ROOT / "nix" / "deploy-os.py"
        spec_dp = importlib.util.spec_from_file_location("deploy_os_mod2", deploy_py_path)
        dp_mod = importlib.util.module_from_spec(spec_dp)
        sys.modules["deploy_os_mod2"] = dp_mod
        spec_dp.loader.exec_module(dp_mod)
        self.assertNotIn("python", dp_mod.PROBE_SCRIPT.lower())

        # Verify `systemctl status <pid>` maps running `k2raker` and `k2klippy` processes cleanly
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            sc = self._ensure_systemctl_bin(td_path)
            env = os.environ.copy()
            env["OKL_SHIM_STATE_DIR"] = td
            subprocess.run([sc, "start", "moonraker.service"], env=env, check=True)
            subprocess.run([sc, "start", "klipper.service"], env=env, check=True)
            for exe_arg, expected_unit in (
                ("/opt/k2-openklipper/k2raker/k2raker", "moonraker.service"),
                ("/opt/k2-openklipper/k2klippy/k2klippy", "klipper.service"),
            ):
                dummy = subprocess.Popen(
                    [
                        sys.executable,
                        "-c",
                        "import sys, time; sys.stdout.write('READY\\n'); sys.stdout.flush(); time.sleep(30)",
                        exe_arg,
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                )
                try:
                    self.assertEqual(dummy.stdout.readline().strip(), "READY")
                    r = subprocess.run(
                        [sc, "status", str(dummy.pid)],
                        env=env,
                        capture_output=True,
                        text=True,
                        check=True,
                    )
                    self.assertIn(expected_unit, r.stdout)
                    self.assertIn("Active: active (running)", r.stdout)
                finally:
                    if dummy.stdout:
                        dummy.stdout.close()
                    dummy.terminate()
                    dummy.wait(timeout=5)


if __name__ == "__main__":
    unittest.main()
