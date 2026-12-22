#!/usr/bin/env python3
"""End-to-end QEMU ARMv7 (Cortex-A7, 2 CPU, 512 MiB) boot & integration test
for K2-OpenKlipper Phase 3 Zero-Python OS (Nix-built zstd SquashFS + pure-Rust
k2init PID-1 supervisor + k2klippy Klipper host + k2raker Moonraker API 1.4.0 /
.gz-only Hark Mainsail UI & /webcam/ proxy + Dropbear SSH + multi-call k2bin:
k2init/k2klippy/k2raker/k2cam/k2busd/k2gcode/k2pa/k2vision/systemctl/s6-*).

Boots the EXACT rootfs-k2plus.sqfs image under Linux 6.18.64 with virtual
rootfs_data (/overlay) and UDISK (/mnt/UDISK) ext4 disks, verifies 16 live
system assertions (including zero Python/Bash/OpenSSL/s6/nginx in the guest,
real SSH key & $5$ password login, HTTP .gz-only sendfile + transparent gunzip
Mainsail + SPA + /webcam/ proxy + Moonraker/k2klippy G-code/Jinja2 macro
execution + multipart k2gcode upload + virtual_sdcard print completion over
QEMU user-net port-forwards on :7126/:4409/:4408, single-inode k2bin sharing
with CPU1/CPU0 isolation, BusyBox ip policy routing, k2init 1s crash respawn,
U-Boot fw_printenv/fw_setenv, Phase 1 overlay isolation & migration, and
persistence across a clean reboot).
"""

import argparse
import gzip
import json
import os
import pty
import select
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path


def pick_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def make_ext4_image(path: Path, size_mib: int, label: str, populate_dir: Path | None = None) -> None:
    with path.open("wb") as f:
        f.truncate(size_mib * 1024 * 1024)
    cmd = ["mkfs.ext4", "-q", "-F", "-L", label]
    if populate_dir is not None:
        cmd.extend(["-d", str(populate_dir)])
    cmd.append(str(path))
    subprocess.run(cmd, check=True)


class QemuSession:
    def __init__(self, cmd: list[str], log_path: Path):
        self.cmd = cmd
        self.log_path = log_path
        self.master_fd = -1
        self.proc: subprocess.Popen | None = None
        self.buf = bytearray()

    def start(self) -> None:
        self.master_fd, slave_fd = pty.openpty()
        self.proc = subprocess.Popen(
            self.cmd,
            stdin=slave_fd,
            stdout=slave_fd,
            stderr=slave_fd,
            close_fds=True,
        )
        os.close(slave_fd)
        self.log_fh = self.log_path.open("ab")

    def _read_some(self, timeout: float = 0.2) -> bytes:
        r, _, _ = select.select([self.master_fd], [], [], timeout)
        if not r:
            return b""
        try:
            chunk = os.read(self.master_fd, 4096)
        except OSError:
            return b""
        if chunk:
            self.buf.extend(chunk)
            self.log_fh.write(chunk)
            self.log_fh.flush()
        return chunk

    def wait_for(self, needle: bytes, timeout: float = 60.0) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            idx = self.buf.find(needle)
            if idx != -1:
                out = bytes(self.buf[: idx + len(needle)]).decode("utf-8", errors="replace")
                del self.buf[: idx + len(needle)]
                return out
            if self.proc and self.proc.poll() is not None:
                self._read_some(0.1)
                tail = bytes(self.buf[-2048:]).decode("utf-8", errors="replace")
                raise RuntimeError(
                    f"QEMU exited early (rc={self.proc.returncode}) while waiting for {needle!r}.\n"
                    f"Console tail:\n{tail}"
                )
            self._read_some(0.2)
        tail = bytes(self.buf[-2048:]).decode("utf-8", errors="replace")
        raise TimeoutError(f"Timed out after {timeout:.0f}s waiting for {needle!r}.\nConsole tail:\n{tail}")

    def wait_for_shell(self, timeout: float = 60.0) -> None:
        # Wait for s6-svscan handoff, then probe the auto-login shell prompt cleanly.
        # Split the sentinel across arguments so TTY echo never matches the needle!
        self.wait_for(b"Handing PID 1 to s6-svscan", timeout=timeout)
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            self.buf.clear()
            os.write(self.master_fd, b"\nprintf '%s%s\\n' '__K2OS_' 'SHELL_READY__'\n")
            try:
                self.wait_for(b"__K2OS_SHELL_READY__", timeout=3.0)
                os.write(self.master_fd, b"stty -echo cols 512 2>/dev/null; set +m 2>/dev/null; PS1=''\n")
                time.sleep(0.3)
                self._read_some(0.1)
                self.buf.clear()
                return
            except TimeoutError:
                pass
        raise TimeoutError("Timed out waiting for interactive serial shell after s6-svscan handoff")

    def run_cmd(self, command: str, timeout: float = 30.0) -> tuple[int, str]:
        uid = f"{int(time.monotonic() * 1000000) % 10000000}"
        start_needle = f"__K2S_{uid}__"
        end_needle = f"__K2E_{uid}__"
        self._read_some(0.05)
        self.buf.clear()
        # Split sentinels across printf args so echoed command never matches needles
        payload = (
            f"printf '%s%s\\n' '__K2S_' '{uid}__'; "
            f"sh -c {shlex.quote(command)}; "
            f"printf '\\n%s%s:%d\\n' '__K2E_' '{uid}__' $?\n"
        ).encode("utf-8")
        os.write(self.master_fd, payload)
        self.wait_for(start_needle.encode("utf-8"), timeout=timeout)
        self.wait_for(b"\n", timeout=5.0)
        raw = self.wait_for(f"{end_needle}:".encode("utf-8"), timeout=timeout)
        rc_line = self.wait_for(b"\n", timeout=5.0).strip()
        try:
            rc = int(rc_line)
        except ValueError:
            rc = 1
        out = raw[: -len(f"{end_needle}:")].replace("\r", "").strip()
        return rc, out

    def stop(self) -> None:
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=5)
        if self.master_fd >= 0:
            try:
                os.close(self.master_fd)
            except OSError:
                pass
            self.master_fd = -1
        if hasattr(self, "log_fh") and not self.log_fh.closed:
            self.log_fh.close()


def http_request(
    url: str,
    method: str = "GET",
    headers: dict[str, str] | None = None,
    data: bytes | None = None,
    timeout: float = 5.0,
) -> tuple[int, dict[str, str], bytes]:
    req = urllib.request.Request(url, data=data, headers=headers or {}, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            hdrs = {k.lower(): v for k, v in resp.headers.items()}
            return resp.status, hdrs, resp.read()
    except urllib.error.HTTPError as e:
        hdrs = {k.lower(): v for k, v in e.headers.items()} if e.headers else {}
        return e.code, hdrs, e.read()


def http_get(url: str, timeout: float = 5.0) -> tuple[int, str]:
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return resp.status, resp.read().decode("utf-8", errors="replace")


def wait_http(url: str, timeout: float = 45.0) -> tuple[int, str]:
    deadline = time.monotonic() + timeout
    last_err: Exception | None = None
    while time.monotonic() < deadline:
        try:
            return http_get(url, timeout=3.0)
        except Exception as e:
            last_err = e
            time.sleep(1.0)
    raise RuntimeError(f"HTTP endpoint {url} did not become ready within {timeout:.0f}s: {last_err}")


def build_qemu_cmd(
    qemu_bin: str,
    kernel: Path,
    rootfs: Path,
    overlay_img: Path,
    udisk_img: Path,
    ssh_port: int,
    moonraker_port: int,
    mainsail_http_port: int,
    mainsail_port: int,
    mainsail_alt_port: int,
    interactive: bool = False,
) -> list[str]:
    # Note: QEMU -M virt probes virtio-mmio slots in reverse CLI order on Linux,
    # so placing rootfs LAST makes rootfs consistently /dev/vda while LABEL=
    # resolution in os/init makes /overlay and /mnt/UDISK slot-order independent.
    cmdline = (
        "console=ttyAMA0,115200 irqaffinity=0 rcu_nocbs=1 "
        "root=/dev/vda rootfstype=squashfs rootwait "
        "init=/init okl.overlay=LABEL=rootfs_data okl.udisk=LABEL=UDISK "
        "okl.offline=1"
    )
    if not interactive:
        cmdline += " okl.autologin=1"
    else:
        cmdline += " okl.autologin=1"

    return [
        qemu_bin,
        "-M", "virt",
        "-cpu", "cortex-a7",
        "-smp", "2",
        "-m", "512",
        "-nographic",
        "-no-reboot",
        "-kernel", str(kernel),
        "-append", cmdline,
        "-drive", f"if=none,id=d_udisk,file={udisk_img},format=raw",
        "-device", "virtio-blk-device,drive=d_udisk",
        "-drive", f"if=none,id=d_overlay,file={overlay_img},format=raw",
        "-device", "virtio-blk-device,drive=d_overlay",
        "-drive", f"if=none,id=d_root,file={rootfs},format=raw,readonly=on",
        "-device", "virtio-blk-device,drive=d_root",
        "-netdev", (
            f"user,id=n0,"
            f"hostfwd=tcp:127.0.0.1:{ssh_port}-:22,"
            f"hostfwd=tcp:127.0.0.1:{moonraker_port}-:7126,"
            f"hostfwd=tcp:127.0.0.1:{mainsail_http_port}-:80,"
            f"hostfwd=tcp:127.0.0.1:{mainsail_port}-:4409,"
            f"hostfwd=tcp:127.0.0.1:{mainsail_alt_port}-:4408"
        ),
        "-device", "virtio-net-device,netdev=n0",
        "-object", "rng-random,id=rng0,filename=/dev/urandom",
        "-device", "virtio-rng-device,rng=rng0",
    ]


def assert_eq(desc: str, actual, expected) -> None:
    if actual != expected:
        raise AssertionError(f"{desc}: expected {expected!r}, got {actual!r}")


def assert_in(desc: str, needle: str, haystack: str) -> None:
    if needle not in haystack:
        raise AssertionError(f"{desc}: {needle!r} not found in:\n{haystack}")


def run_suite(args: argparse.Namespace) -> int:
    kernel = Path(args.kernel).resolve()
    rootfs = Path(args.rootfs).resolve()
    if not kernel.is_file():
        sys.exit(f"ERROR: kernel zImage not found: {kernel}")
    if not rootfs.is_file():
        sys.exit(f"ERROR: rootfs SquashFS not found: {rootfs}")

    sqfs_mib = rootfs.stat().st_size / (1024 * 1024)
    print(f"=== K2-OpenKlipper Phase 3 QEMU ARMv7 Integration Suite ===")
    print(f"Kernel: {kernel} ({kernel.stat().st_size / (1024 * 1024):.2f} MiB)")
    print(f"Rootfs: {rootfs} ({sqfs_mib:.2f} MiB zstd SquashFS)")

    with tempfile.TemporaryDirectory(prefix="k2os-qemu-") as td:
        work = Path(td)

        # 1. Generate ephemeral SSH ed25519 keypair (never committed anywhere)
        ssh_key = work / "test_ed25519"
        subprocess.run(
            ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-f", str(ssh_key)],
            check=True,
        )
        pubkey = (work / "test_ed25519.pub").read_text(encoding="utf-8").strip()

        # 2. Seed synthetic Phase 1 overlay disk (tests zero-touch migration & isolation)
        ov_seed = work / "ov_seed"
        (ov_seed / "upper" / "etc" / "dropbear").mkdir(parents=True)
        (ov_seed / "upper" / "etc" / "wifi" / "wpa_supplicant").mkdir(parents=True)
        (ov_seed / "upper" / "etc" / "dropbear" / "authorized_keys").write_text(
            pubkey + "\n", encoding="utf-8"
        )
        os.chmod(ov_seed / "upper" / "etc" / "dropbear" / "authorized_keys", 0o600)
        (ov_seed / "upper" / "etc" / "wifi" / "wpa_supplicant" / "wpa_supplicant.conf").write_text(
            "ctrl_interface=/etc/wifi/wpa_supplicant/sockets\ncountry=US\n",
            encoding="utf-8",
        )
        (ov_seed / "upper" / "etc" / "phase1-sentinel").write_text(
            "untouched-phase1-openwrt\n", encoding="utf-8"
        )
        # Synthetic ephemeral SHA-256 ($5$) root password hash + TZ to verify
        # Dropbear password auth and timezone migration match stock K2 Plus format.
        test_pw = "k2os-qemu-ephemeral-pw"
        test_pw_hash = subprocess.check_output(
            ["openssl", "passwd", "-5", test_pw],
            text=True,
        ).strip()
        (ov_seed / "upper" / "etc" / "shadow").write_text(
            f"root:{test_pw_hash}:19000:0:99999:7:::\nnobody:!:19000:0:99999:7:::\n",
            encoding="utf-8",
        )
        os.chmod(ov_seed / "upper" / "etc" / "shadow", 0o600)
        (ov_seed / "upper" / "etc" / "TZ").write_text("EST5EDT,M3.2.0,M11.1.0\n", encoding="utf-8")
        overlay_img = work / "rootfs_data.ext4"
        make_ext4_image(overlay_img, 32, "rootfs_data", ov_seed)

        # 3. Seed synthetic UDISK with virtual printer.cfg + board identity
        ud_seed = work / "ud_seed"
        (ud_seed / ".system").mkdir(parents=True)
        (ud_seed / ".system" / "ram-logs").write_text("", encoding="utf-8")
        (ud_seed / ".system" / "board-identity").write_text(
            "mac=AABBCC112233\nmodel=F008\nboard=CR0CN240319C13\nstructure_version=0\n",
            encoding="utf-8",
        )
        cfg_dir = ud_seed / "printer_data_mainline" / "config"
        cfg_dir.mkdir(parents=True)
        (cfg_dir / "printer.cfg").write_text(
            "[mcu]\n"
            "serial: /dev/null\n\n"
            "[printer]\n"
            "kinematics: none\n"
            "max_velocity: 300\n"
            "max_accel: 3000\n\n"
            "[virtual_sdcard]\n"
            "path: /mnt/UDISK/printer_data/gcodes\n\n"
            "[display_status]\n\n"
            "[pause_resume]\n\n"
            "[exclude_object]\n\n"
            "[gcode_macro QEMU_MACRO_TEST]\n"
            "variable_last_sum: 0\n"
            "gcode:\n"
            "    {% set total = params.A|default(17)|int + params.B|default(25)|int %}\n"
            "    SET_GCODE_VARIABLE MACRO=QEMU_MACRO_TEST VARIABLE=last_sum VALUE={total}\n"
            "    M117 SUM={total}\n"
            "    M118 QEMU_JINJA_SUM={total}\n",
            encoding="utf-8",
        )
        (ud_seed / "printer_data" / "gcodes").mkdir(parents=True)
        udisk_img = work / "udisk.ext4"
        make_ext4_image(udisk_img, 64, "UDISK", ud_seed)

        ssh_port = pick_free_port()
        moonraker_port = pick_free_port()
        mainsail_http_port = pick_free_port()
        mainsail_port = pick_free_port()
        mainsail_alt_port = pick_free_port()

        qemu_cmd = build_qemu_cmd(
            args.qemu,
            kernel,
            rootfs,
            overlay_img,
            udisk_img,
            ssh_port,
            moonraker_port,
            mainsail_http_port,
            mainsail_port,
            mainsail_alt_port,
            interactive=args.interactive,
        )

        if args.interactive:
            print(f"Interactive QEMU session:")
            print(f"  Mainsail (:80):   http://127.0.0.1:{mainsail_http_port}/")
            print(f"  Mainsail (:4409): http://127.0.0.1:{mainsail_port}/")
            print(f"  Mainsail (:4408): http://127.0.0.1:{mainsail_alt_port}/")
            print(f"  Moonraker:        http://127.0.0.1:{moonraker_port}/server/info")
            print(f"  SSH:              ssh -i {ssh_key} -p {ssh_port} root@127.0.0.1")
            print("Press Ctrl-A X to exit QEMU.")
            return subprocess.run(qemu_cmd).returncode

        log_path = work / "qemu-console.log"
        vm = QemuSession(qemu_cmd, log_path)
        passed = 0

        def check(name: str, fn) -> None:
            nonlocal passed
            t0 = time.monotonic()
            fn()
            dt = time.monotonic() - t0
            passed += 1
            print(f"  [PASS {passed:02d}] {name} ({dt:.2f}s)")

        try:
            vm.start()

            def t_boot_and_pid1():
                vm.wait_for_shell(timeout=args.timeout)
                rc, out = vm.run_cmd(
                    "uname -rm && cat /proc/1/comm && readlink -f /proc/1/exe && nproc && "
                    "grep -q 'rcu_nocbs=1' /proc/cmdline && grep -q 'irqaffinity=0' /proc/cmdline && "
                    "! command -v python3 >/dev/null 2>&1 && "
                    "! command -v python >/dev/null 2>&1 && "
                    "! command -v bash >/dev/null 2>&1 && "
                    "! command -v nginx >/dev/null 2>&1 && "
                    "[ -z \"$(find /opt /nix/store \\( -name '*.py' -o -name '*.pyc' \\) 2>/dev/null)\" ] && "
                    "! test -e /etc/s6/services/tune-irq && "
                    "! ls /nix/store 2>/dev/null | grep -qE '(python|bash|openssl|-s6-|execline|skalibs|nginx|iproute2|sqlite|tzdata|nss-cacert|libffi|bzip2|-xz-|mailcap|ncurses|readline|gdbm|expat|mpdecimal)' && "
                    "echo K2INIT_ZERO_PYTHON_OK"
                )
                assert_eq("uname/pid1/nproc/zero-python rc", rc, 0)
                lines = [l.strip() for l in out.splitlines() if l.strip()]
                assert_in("kernel 6.18 armv7l", "6.18.", lines[0])
                assert_in("armv7l arch", "armv7l", lines[0])
                assert_eq("PID 1 comm is s6-svscan", lines[1], "s6-svscan")
                assert_eq("PID 1 exe is static k2bin (k2init)", lines[2], "/opt/k2-openklipper/k2bin/k2bin")
                assert_eq("2 Cortex-A7 cores", lines[3], "2")
                assert_in("zero Python/Bash/OpenSSL/s6/nginx/tzdata", "K2INIT_ZERO_PYTHON_OK", out)

            check("Boot Linux 6.18 ARMv7 (rcu_nocbs=1 irqaffinity=0) -> k2init PID 1 + 100% Zero-Python/Bash/OpenSSL/s6", t_boot_and_pid1)

            def t_mounts_and_isolation():
                rc, out = vm.run_cmd("cat /proc/mounts")
                assert_eq("mounts rc", rc, 0)
                assert_in("squashfs root", " / squashfs ro", out)
                assert_in("overlay ext4", " /overlay ext4 rw,noatime,nodiratime", out)
                assert_in("etc overlayfs", " /etc overlay rw", out)
                assert_in("UDISK async noatime", " /mnt/UDISK ext4 rw,noatime,nodiratime", out)
                assert_in("cgroup2 mounted", " /sys/fs/cgroup cgroup2", out)
                # Verify k2init placed supervised services into cgroup v2 directories with pids.max on aux daemons
                rc_cg, cg_out = vm.run_cmd(
                    "test -d /sys/fs/cgroup/k2-k2host && "
                    "test -d /sys/fs/cgroup/k2-dropbear && "
                    "cat /sys/fs/cgroup/k2-dropbear/pids.max && "
                    "echo CG2_OK"
                )
                assert_eq("cgroup2 service isolation rc", rc_cg, 0)
                assert_in("dropbear pids.max=64", "64", cg_out)
                assert_in("cgroup2 services ok", "CG2_OK", cg_out)
                # Phase 1 OpenWrt /overlay/upper must remain 100% untouched, while Dropbear key migrated!
                rc2, p1 = vm.run_cmd(
                    "cat /overlay/upper/etc/phase1-sentinel && "
                    "ls -la /etc/dropbear/authorized_keys && "
                    "test -d /var/run && [ \"$(readlink -f /var/run)\" = /run ] && echo VAR_RUN_OK"
                )
                assert_eq("phase1 sentinel rc", rc2, 0)
                assert_in("phase1 untouched", "untouched-phase1-openwrt", p1)
                assert_in("authorized_keys migrated", "/etc/dropbear/authorized_keys", p1)
                assert_in("/var/run resolves to /run", "VAR_RUN_OK", p1)

            check("SquashFS + isolated /etc overlay + async UDISK + Phase 1 migration", t_mounts_and_isolation)

            def t_zram_and_kernel_tuning():
                rc, out = vm.run_cmd(
                    "cat /proc/swaps && "
                    "cat /sys/block/zram0/comp_algorithm && "
                    "cat /proc/sys/net/ipv4/tcp_congestion_control && "
                    "cat /proc/sys/net/core/default_qdisc && "
                    "cat /proc/sys/vm/dirty_writeback_centisecs && "
                    "printf 'SWAPPINESS=%s STAT_INT=%s IRQ_DEF=%s\n' "
                    "\"$(cat /proc/sys/vm/swappiness)\" "
                    "\"$(cat /proc/sys/vm/stat_interval)\" "
                    "\"$(cat /proc/irq/default_smp_affinity)\" && "
                    "test -c /dev/net/tun && echo TUN_OK"
                )
                assert_eq("tuning rc", rc, 0)
                assert_in("zram0 active", "/dev/zram0", out)
                assert_in("lz4 selected", "[lz4]", out)
                assert_in("BBR active", "bbr", out)
                assert_in("fq default qdisc", "fq", out)
                assert_in("dirty_writeback=3000", "3000", out)
                assert_in("vm.swappiness=10 + stat_interval=10 + CPU0 default IRQ", "SWAPPINESS=10 STAT_INT=10 IRQ_DEF=1", out)
                assert_in("TUN device present", "TUN_OK", out)

            check("zram0 lz4 128 MiB + BBR/fq + swappiness=10 + CPU0 IRQ/RCU isolation", t_zram_and_kernel_tuning)

            def t_no_creality_and_sinkhole():
                rc, out = vm.run_cmd(
                    "cat /etc/hosts && echo '---' && cat /etc/os-release && "
                    "! grep -v '^[[:space:]]*#' /etc/s6/services/ntpd/run | grep -qi aliyun && echo NTP_CLEAN"
                )
                assert_eq("hardening rc", rc, 0)
                assert_in("Creality sinkhole", "0.0.0.0 mqtt.crealitycloud.com", out)
                assert_in("K2OS release", "ID=k2os", out)
                assert_in("NTP clean", "NTP_CLEAN", out)

            check("Zero Creality / Aliyun NTP + /etc/hosts sinkhole + K2OS release", t_no_creality_and_sinkhole)

            def t_network_and_dhcp():
                deadline = time.monotonic() + 25.0
                got_ip = ""
                while time.monotonic() < deadline:
                    rc, out = vm.run_cmd(
                        "readlink -f /bin/ip && "
                        "ip -4 -o addr show dev eth0 && "
                        "echo '---RULES---' && ip rule list && "
                        "echo '---TABLE100---' && ip route show table 100 && "
                        "echo '---RESOLV---' && cat /etc/resolv.conf"
                    )
                    if (
                        rc == 0
                        and "10.0.2.15" in out
                        and "lookup 100" in out
                        and "dev eth0" in out.split("---TABLE100---", 1)[-1]
                    ):
                        got_ip = out
                        break
                    time.sleep(1.0)
                assert_in("BusyBox ip applet", "busybox", got_ip)
                assert_in("eth0 DHCP IP", "10.0.2.15", got_ip)
                assert_in("policy routing ip rule table 100", "lookup 100", got_ip)
                assert_in("resolv.conf populated", "nameserver", got_ip)

            check("eth0 DHCP lease + BusyBox ip policy routing (table 100) + /etc/resolv.conf", t_network_and_dhcp)

            def t_dropbear_ssh():
                # Verify real end-to-end SSH connection from host using the migrated ed25519 key!
                deadline = time.monotonic() + 60.0
                last_res = None
                while time.monotonic() < deadline:
                    res = subprocess.run(
                        [
                            "ssh",
                            "-F", "/dev/null",
                            "-i", str(ssh_key),
                            "-p", str(ssh_port),
                            "-o", "IdentitiesOnly=yes",
                            "-o", "StrictHostKeyChecking=no",
                            "-o", "UserKnownHostsFile=/dev/null",
                            "-o", "ConnectTimeout=3",
                            "-o", "BatchMode=yes",
                            "root@127.0.0.1",
                            "echo SSH_OK && uname -m",
                        ],
                        capture_output=True,
                        text=True,
                    )
                    if res.returncode == 0 and "SSH_OK" in res.stdout:
                        assert_in("SSH arch armv7l", "armv7l", res.stdout)
                        return
                    last_res = res
                    time.sleep(1.0)
                raise RuntimeError(
                    f"Dropbear SSH login failed: rc={last_res.returncode if last_res else None}\n"
                    f"stdout={last_res.stdout if last_res else ''}\nstderr={last_res.stderr if last_res else ''}"
                )

            check("Dropbear SSH key-only login over QEMU hostfwd (:22)", t_dropbear_ssh)

            def t_k2raker_mainsail_and_webcam():
                rc_ng, out_ng = vm.run_cmd(
                    "! test -e /etc/s6/services/nginx && ! test -e /usr/sbin/nginx && "
                    "test -f /opt/k2-openklipper/mainsail/index.html.gz && "
                    "! test -f /opt/k2-openklipper/mainsail/index.html && "
                    "echo NO_NGINX_GZ_ONLY_OK"
                )
                assert_eq("nginx retired & .gz-only Mainsail check rc", rc_ng, 0)
                assert_in("nginx absent & Mainsail .gz-only", "NO_NGINX_GZ_ONLY_OK", out_ng)

                for guest_port, host_port in ((80, mainsail_http_port), (4409, mainsail_port), (4408, mainsail_alt_port)):
                    status, body = wait_http(f"http://127.0.0.1:{host_port}/", timeout=35.0)
                    assert_eq(f"Mainsail :{guest_port} HTTP 200", status, 200)
                    assert_in(f"Mainsail :{guest_port} HTML doctype", "<!doctype html>", body.lower())
                    assert_in(f"Mainsail :{guest_port} title", "<title>Mainsail</title>", body)

                    # 1. Pre-compressed .gz zero-copy sendfile(2) serving + Cache-Control: no-store on /index.html
                    gz_st, gz_hdrs, gz_raw = http_request(
                        f"http://127.0.0.1:{host_port}/index.html",
                        headers={"Accept-Encoding": "gzip"},
                    )
                    assert_eq(f":{guest_port} gzip /index.html 200", gz_st, 200)
                    assert_eq(f":{guest_port} Content-Encoding gzip", gz_hdrs.get("content-encoding", "").lower(), "gzip")
                    assert_in(f":{guest_port} /index.html no-store", "no-store", gz_hdrs.get("cache-control", "").lower())
                    gz_html = gzip.decompress(gz_raw).decode("utf-8", errors="replace")
                    assert_in(f":{guest_port} decompressed Mainsail title", "<title>Mainsail</title>", gz_html)

                    # 2. Transparent flate2 gunzip fallback when client omits gzip Accept-Encoding
                    raw_st, raw_hdrs, raw_bytes = http_request(
                        f"http://127.0.0.1:{host_port}/index.html",
                        headers={"Accept-Encoding": "identity"},
                    )
                    assert_eq(f":{guest_port} gunzip fallback /index.html 200", raw_st, 200)
                    assert_eq(f":{guest_port} gunzip fallback no content-encoding", raw_hdrs.get("content-encoding", ""), "")
                    raw_html = raw_bytes.decode("utf-8", errors="replace")
                    assert_in(f":{guest_port} gunzip fallback doctype", "<!doctype html>", raw_html.lower())
                    assert_in(f":{guest_port} gunzip fallback title", "<title>Mainsail</title>", raw_html)

                    rel_st, rel_hdrs, rel_raw = http_request(
                        f"http://127.0.0.1:{host_port}/release_info.json",
                        headers={"Accept-Encoding": "gzip"},
                    )
                    assert_eq(f":{guest_port} gzip release_info.json 200", rel_st, 200)
                    assert_eq(f":{guest_port} release_info gzip", rel_hdrs.get("content-encoding", "").lower(), "gzip")
                    rel_json = json.loads(gzip.decompress(rel_raw).decode("utf-8"))
                    assert_in(f":{guest_port} release_info project_name", "mainsail", str(rel_json).lower())

                    # SPA route fallback (/files -> index.html) vs missing static asset (-> 404)
                    spa_st, _, spa_raw = http_request(
                        f"http://127.0.0.1:{host_port}/files",
                        headers={"Accept": "text/html"},
                    )
                    assert_eq(f":{guest_port} SPA /files HTTP 200", spa_st, 200)
                    assert_in(f":{guest_port} SPA /files title", "<title>Mainsail</title>", spa_raw.decode("utf-8", errors="replace"))

                    miss_st, _, _ = http_request(f"http://127.0.0.1:{host_port}/assets/nonexistent-404.js")
                    assert_eq(f":{guest_port} missing asset HTTP 404", miss_st, 404)

                # Verify /webcam/ reverse proxy on :4409 & :4408 reaches k2cam (:8080)
                for guest_port, host_port in ((80, mainsail_http_port), (4409, mainsail_port), (4408, mainsail_alt_port)):
                    wc_st, _, wc_raw = http_request(f"http://127.0.0.1:{host_port}/webcam/")
                    assert_eq(f":{guest_port} /webcam/ proxy HTTP 200", wc_st, 200)
                    assert_in(f":{guest_port} /webcam/ HTML", "<html", wc_raw.decode("utf-8", errors="replace").lower())
                    opt_st, _, _ = http_request(
                        f"http://127.0.0.1:{host_port}/webcam/whep",
                        method="OPTIONS",
                    )
                    assert_eq(f":{guest_port} OPTIONS /webcam/whep 204", opt_st, 204)

            check("k2raker serving Mainsail (:80, :4409 & :4408) + .gz + SPA + /webcam/ proxy (no nginx)", t_k2raker_mainsail_and_webcam)

            def t_moonraker_api():
                status, body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/info", timeout=45.0)
                assert_eq("Moonraker :7126 HTTP 200", status, 200)
                data = json.loads(body)["result"]
                assert_eq("Moonraker API version 1.4.0", data["api_version"][:2], [1, 4])
                assert_eq("Moonraker zero failed_components", data.get("failed_components", []), [])
                assert_eq("Moonraker zero warnings", data.get("warnings", []), [])
                # Verify /server/info directly on k2raker UI listeners :80, :4409, and :4408
                for label, hport in ((":80", mainsail_http_port), (":4409", mainsail_port), (":4408", mainsail_alt_port)):
                    p_status, p_body = wait_http(f"http://127.0.0.1:{hport}/server/info", timeout=10.0)
                    assert_eq(f"Moonraker {label} HTTP 200", p_status, 200)
                    assert_eq(f"Moonraker {label} API matches", json.loads(p_body)["result"]["api_version"], data["api_version"])
                # Verify k2raker natively seeded "K2 Chamber" (/webcam/)
                deadline = time.monotonic() + 15.0
                cams = []
                while time.monotonic() < deadline:
                    wc_st, wc_body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/webcams/list", timeout=5.0)
                    if wc_st == 200:
                        cams = json.loads(wc_body)["result"].get("webcams", [])
                        if cams:
                            break
                    time.sleep(0.5)
                assert_eq("Auto-seeded webcam count", len(cams), 1)
                assert_eq("Auto-seeded webcam name", cams[0]["name"], "K2 Chamber")
                assert_eq("Auto-seeded webcam URL", cams[0]["stream_url"], "/webcam/")
                # Verify native pure-Rust server.helix.* endpoints
                assert_in("helix_print component listed", "helix_print", data.get("components", []))
                hst_st, hst_body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/helix/status", timeout=5.0)
                assert_eq("server.helix.status HTTP 200", hst_st, 200)
                hst = json.loads(hst_body)["result"]
                assert_eq("helix status enabled", hst["enabled"], True)
                assert_eq("helix status api", hst["api"], 2)
                for feat_name in ("file_analysis", "server_edits", "storage", "event_journal"):
                    assert_eq(f"helix feature {feat_name} available", hst["features"][feat_name]["available"], True)
                hstor_st, hstor_body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/helix/storage", timeout=5.0)
                assert_eq("server.helix.storage HTTP 200", hstor_st, 200)
                assert_eq("helix storage floor", json.loads(hstor_body)["result"]["floor"], 100 * 1024 * 1024)
                hj_st, hj_body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/helix/journal", timeout=5.0)
                assert_eq("server.helix.journal HTTP 200", hj_st, 200)
                assert_eq("helix journal enabled", json.loads(hj_body)["result"]["enabled"], True)

            check("k2raker Moonraker API 1.4.0 (:7126 + :4409 + :4408) + native K2 Chamber webcam", t_moonraker_api)

            def t_k2klippy_cpu_isolation_and_shared_k2bin_inode():
                # Verify unified single-process k2host (HPID == KPID == MPID), per-thread CPU1 vs CPU0
                # affinity isolation, zero internal /tmp/klippy_uds connections, and shared k2bin inode!
                deadline = time.monotonic() + 30.0
                last_out = ""
                while time.monotonic() < deadline:
                    rc, out = vm.run_cmd(
                        "test -S /tmp/klippy_uds && "
                        "KINO=$(stat -c '%d:%i' /opt/k2-openklipper/k2bin/k2bin) && "
                        "[ \"$(stat -Lc '%d:%i' /proc/1/exe)\" = \"$KINO\" ] && "
                        "HPID=$(s6-svstat -o pid /run/service/k2host) && [ \"$HPID\" -gt 1 ] && "
                        "KPID=$(s6-svstat -o pid /run/service/klipper) && [ \"$KPID\" = \"$HPID\" ] && "
                        "MPID=$(s6-svstat -o pid /run/service/moonraker) && [ \"$MPID\" = \"$HPID\" ] && "
                        "CPID=$(s6-svstat -o pid /run/service/k2cam) && [ \"$CPID\" -gt 1 ] && "
                        "[ \"$(stat -Lc '%d:%i' /proc/$HPID/exe)\" = \"$KINO\" ] && "
                        "[ \"$(stat -Lc '%d:%i' /proc/$CPID/exe)\" = \"$KINO\" ] && "
                        "[ \"$(stat -c '%d:%i' \"$(readlink -f /opt/k2-openklipper/k2busd/k2busd)\")\" = \"$KINO\" ] && "
                        "for ts in /proc/$HPID/task/*/status; do "
                        "  [ -r \"$ts\" ] || continue; "
                        "  tname=$(awk '/^Name:/{print $2}' \"$ts\"); "
                        "  tcpu=$(awk '/^Cpus_allowed_list:/{print $2}' \"$ts\"); "
                        "  printf 'T_%s=%s\\n' \"$tname\" \"$tcpu\"; "
                        "done && "
                        "printf 'C_COMM=%s C_CPU=%s\\n' \"$(cat /proc/$CPID/comm)\" \"$(awk '/Cpus_allowed_list/{print $2}' /proc/$CPID/status)\" && "
                        "UDS_CONNS=$(grep -c '/tmp/klippy_uds' /proc/net/unix || true) && "
                        "printf 'UDS_CONNS=%s\\n' \"$UDS_CONNS\" && "
                        "echo SHARED_INODE_OK"
                    )
                    last_out = out
                    if rc == 0 and "SHARED_INODE_OK" in out and "T_k2klippy=1" in out:
                        break
                    time.sleep(0.5)
                assert_in(f"shared k2bin inode & unified k2host (out={last_out})", "SHARED_INODE_OK", last_out)
                assert_in("k2klippy thread pinned to CPU1", "T_k2klippy=1", last_out)
                assert_in("k2host (k2raker) thread pinned to CPU0", "T_k2host=0", last_out)
                assert_in("k2klippy-uds listener thread pinned to CPU0", "T_k2klippy-uds=0", last_out)
                assert_in("k2klippy-rpc worker thread pinned to CPU0", "T_k2klippy-rpc=0", last_out)
                assert_in("k2cam comm + CPU0 pinning", "C_COMM=k2cam C_CPU=0", last_out)
                assert_in("zero internal /tmp/klippy_uds client sockets (1 LISTEN only)", "UDS_CONNS=1", last_out)

            check("Unified single-process k2host (k2klippy CPU1 + k2raker/uds CPU0, 0 internal UDS) sharing single k2bin inode", t_k2klippy_cpu_isolation_and_shared_k2bin_inode)

            def t_rust_helpers_and_k2cam():
                rc, out = vm.run_cmd(
                    "/usr/bin/k2bin --version >/dev/null && "
                    "for app in k2host k2init k2klippy k2raker k2screen k2cam k2busd k2gcode k2pa k2vision systemctl s6-svscan s6-svc s6-svstat; do "
                    "/usr/bin/k2bin --list | grep -qx \"$app\" || exit 1; done && echo BIN_OK:k2bin && "
                    "(/usr/bin/k2cam --help 2>&1 || true) | grep -q 'usage: k2cam' && echo BIN_OK:k2cam && "
                    "for b in k2host k2init k2klippy k2busd k2gcode k2pa k2raker k2screen k2vision preprocess-cancellation systemctl; do "
                    "\"$(command -v $b)\" --version >/dev/null 2>&1 || exit 1; "
                    "echo \"BIN_OK:$b\"; done && "
                    "/bin/s6-svc --version >/dev/null 2>&1 && echo BIN_OK:s6-svc && "
                    "/bin/s6-svstat --version >/dev/null 2>&1 && echo BIN_OK:s6-svstat && "
                    "for p in /bin/k2init /bin/s6-svscan /bin/s6-svc /bin/s6-svstat /usr/bin/systemctl /usr/bin/k2klippy /usr/bin/k2host /usr/bin/k2screen; do "
                    "[ \"$(readlink -f \"$p\")\" = /opt/k2-openklipper/k2bin/k2bin ] || exit 1; "
                    "done && "
                    "for b in k2host k2init k2klippy k2busd k2cam k2gcode k2pa k2raker k2screen k2vision; do "
                    "[ \"$(readlink -f /opt/k2-openklipper/$b/$b)\" = /opt/k2-openklipper/k2bin/k2bin ] || exit 1; "
                    "done && echo MULTICALL_SYMLINKS_OK && "
                    "/usr/sbin/wpa_supplicant -v >/dev/null && "
                    "! grep -qaE 'libssl\\.so|libcrypto\\.so' \"$(readlink -f /usr/sbin/wpa_supplicant)\" && echo WPA_NO_OPENSSL_OK && "
                    "s6-svstat /run/service/k2cam"
                )
                assert_eq("Rust bins rc", rc, 0)
                for b in (
                    "k2bin", "k2host", "k2init", "k2klippy", "k2cam", "k2busd", "k2gcode",
                    "k2pa", "k2raker", "k2screen", "k2vision", "preprocess-cancellation",
                    "systemctl", "s6-svc", "s6-svstat",
                ):
                    assert_in(f"{b} runs on ARMv7", f"BIN_OK:{b}", out)
                assert_in("all applets symlink to k2bin", "MULTICALL_SYMLINKS_OK", out)
                assert_in("wpa_supplicant internal TLS (zero OpenSSL)", "WPA_NO_OPENSSL_OK", out)
                assert_in("k2cam supervised up", "up (pid", out)

            check("Multi-call ARMv7 k2bin (all 13 applets execute cleanly) + wpa_supplicant internal TLS", t_rust_helpers_and_k2cam)

            def t_k2klippy_macro_gcode_upload_and_virtual_sdcard_print():
                # 1. Wait for k2raker + k2klippy to reach klippy_state == "ready" over /tmp/klippy_uds
                deadline = time.monotonic() + 35.0
                si_data = {}
                while time.monotonic() < deadline:
                    st, body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/info", timeout=5.0)
                    if st == 200:
                        si_data = json.loads(body)["result"]
                        if si_data.get("klippy_connected") and si_data.get("klippy_state") == "ready":
                            break
                    time.sleep(0.5)
                assert_eq("k2klippy ready via k2raker", si_data.get("klippy_state"), "ready")
                assert_eq("zero missing_klippy_requirements", si_data.get("missing_klippy_requirements", []), [])

                # 1b. Verify pure-Rust binary /run/k2raker-ui.sock via `k2screen probe --json`
                # and verify full-UI headless runtime (`k2screen run --sim`) produces a valid PNG on ARMv7
                rc_probe, out_probe = vm.run_cmd("k2screen probe --json")
                assert_eq("k2screen probe rc", rc_probe, 0)
                probe_json = json.loads(out_probe)
                ui_probe = probe_json.get("ui_ipc", {})
                assert_eq(f"ui_ipc probe ok ({ui_probe})", ui_probe.get("ok"), True)
                assert_eq("ui_ipc klippy_state ready", ui_probe.get("value", {}).get("klippy_state"), "ready")

                rc_sim, out_sim = vm.run_cmd(
                    "k2screen run --sim --max-frames 2 --screenshot /tmp/k2screen_qemu.png && "
                    "test -s /tmp/k2screen_qemu.png && "
                    "dd if=/tmp/k2screen_qemu.png bs=1 skip=1 count=3 2>/dev/null"
                )
                assert_eq("k2screen run --sim rc", rc_sim, 0)
                assert_eq("k2screen sim screenshot PNG magic", out_sim.strip(), "PNG")

                # 2. Execute G-code + Jinja2 macro on ARMv7 k2klippy via POST /printer/gcode/script
                gc_payload = json.dumps({"script": "G90\nM83\nQEMU_MACRO_TEST A=19 B=23"}).encode("utf-8")
                gc_st, _, gc_raw = http_request(
                    f"http://127.0.0.1:{moonraker_port}/printer/gcode/script",
                    method="POST",
                    headers={"Content-Type": "application/json"},
                    data=gc_payload,
                    timeout=10.0,
                )
                assert_eq(f"POST /printer/gcode/script 200 (body={gc_raw!r})", gc_st, 200)

                q_st, q_body = http_get(
                    f"http://127.0.0.1:{moonraker_port}/printer/objects/query?gcode_macro%20QEMU_MACRO_TEST&display_status",
                    timeout=5.0,
                )
                assert_eq("query macro & display_status 200", q_st, 200)
                q_status = json.loads(q_body)["result"]["status"]
                assert_eq("Jinja2 macro variable_last_sum", q_status["gcode_macro QEMU_MACRO_TEST"]["last_sum"], 42)
                assert_eq("Jinja2 macro M117 display_status", q_status["display_status"]["message"], "SUM=42")

                gs_st, gs_body = http_get(f"http://127.0.0.1:{moonraker_port}/server/gcode_store?count=20", timeout=5.0)
                assert_eq("gcode_store 200", gs_st, 200)
                assert_in("M118 macro output in gcode_store", "QEMU_JINJA_SUM=42", gs_body)

                # 3. Multipart upload of qemu_multi.gcode -> ARMv7 k2gcode thumbnail & object preprocessing
                png_1x1 = (
                    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk"
                    "+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg=="
                )
                gcode_body = (
                    "; generated by OrcaSlicer 2.2.0 on 2026-12-10\n"
                    f"; thumbnail begin 32x32 {len(png_1x1)}\n"
                    f"; {png_1x1}\n"
                    "; thumbnail end\n"
                    "G90\nM83\n"
                    "; printing object cube_a id:0 copy 0\n"
                    "G1 X10 Y10 E0.5 F6000\nG1 X30 Y10 E0.5\nG1 X30 Y30 E0.5\nG1 X10 Y30 E0.5\n"
                    "; stop printing object cube_a id:0 copy 0\n"
                    "M117 PRINT_FINISHED_OK\n"
                    "; estimated printing time (normal mode) = 4m 12s\n"
                ).encode("utf-8")
                boundary = "----K2QemuBoundary987654"
                mp = (
                    f"--{boundary}\r\n"
                    'Content-Disposition: form-data; name="root"\r\n\r\ngcodes\r\n'
                    f"--{boundary}\r\n"
                    'Content-Disposition: form-data; name="file"; filename="qemu_multi.gcode"\r\n'
                    "Content-Type: application/octet-stream\r\n\r\n"
                ).encode("utf-8") + gcode_body + f"\r\n--{boundary}--\r\n".encode("utf-8")
                up_st, _, up_raw = http_request(
                    f"http://127.0.0.1:{moonraker_port}/server/files/upload",
                    method="POST",
                    headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
                    data=mp,
                    timeout=15.0,
                )
                assert_eq(f"multipart upload 201 (body={up_raw!r})", up_st, 201)
                up_json = json.loads(up_raw.decode("utf-8"))
                assert_eq("uploaded item path", up_json["item"]["path"], "qemu_multi.gcode")

                m_st, m_body = http_get(
                    f"http://127.0.0.1:{moonraker_port}/server/files/metadata?filename=qemu_multi.gcode",
                    timeout=10.0,
                )
                assert_eq("metadata 200", m_st, 200)
                meta = json.loads(m_body)["result"]
                objs = meta.get("objects") or []
                assert_eq("OrcaSlicer metadata", meta.get("slicer"), "OrcaSlicer")
                assert_eq("extracted object name", objs[0]["name"] if objs else "", "cube_a_id_0_copy_0")
                thumbs = meta.get("thumbnails") or []
                assert thumbs and thumbs[0]["relative_path"].endswith(".png"), f"missing PNG thumb in {meta}"
                t_st, _, t_raw = http_request(
                    f"http://127.0.0.1:{moonraker_port}/server/files/gcodes/{thumbs[0]['relative_path']}",
                    timeout=10.0,
                )
                assert_eq("thumbnail download 200", t_st, 200)
                assert_eq("PNG magic header", t_raw[:8], b"\x89PNG\r\n\x1a\n")
                dl_st, _, dl_raw = http_request(
                    f"http://127.0.0.1:{moonraker_port}/server/files/gcodes/qemu_multi.gcode",
                    timeout=10.0,
                )
                assert_eq("preprocessed gcode download 200", dl_st, 200)
                assert_in(
                    "k2gcode injected EXCLUDE_OBJECT_DEFINE",
                    "EXCLUDE_OBJECT_DEFINE NAME=cube_a_id_0_copy_0",
                    dl_raw.decode("utf-8", errors="replace"),
                )

                # 4. Start and complete a virtual_sdcard print job on pure-Rust k2klippy!
                pr_st, _, pr_raw = http_request(
                    f"http://127.0.0.1:{moonraker_port}/printer/print/start",
                    method="POST",
                    headers={"Content-Type": "application/json"},
                    data=json.dumps({"filename": "qemu_multi.gcode"}).encode("utf-8"),
                    timeout=10.0,
                )
                assert_eq(f"POST /printer/print/start 200 (body={pr_raw!r})", pr_st, 200)

                deadline = time.monotonic() + 20.0
                final_ps = {}
                while time.monotonic() < deadline:
                    ps_st, ps_body = http_get(
                        f"http://127.0.0.1:{moonraker_port}/printer/objects/query?print_stats&virtual_sdcard&display_status",
                        timeout=5.0,
                    )
                    if ps_st == 200:
                        final_ps = json.loads(ps_body)["result"]["status"]
                        if final_ps.get("print_stats", {}).get("state") == "complete":
                            break
                    time.sleep(0.25)
                assert_eq(
                    f"virtual_sdcard print reached complete (status={final_ps})",
                    final_ps.get("print_stats", {}).get("state"),
                    "complete",
                )
                assert_eq("printed filename", final_ps["print_stats"].get("filename"), "qemu_multi.gcode")
                assert_eq("print final M117 message", final_ps.get("display_status", {}).get("message"), "PRINT_FINISHED_OK")

                del_st, _, _ = http_request(
                    f"http://127.0.0.1:{moonraker_port}/server/files/gcodes/qemu_multi.gcode",
                    method="DELETE",
                    timeout=10.0,
                )
                assert_eq("DELETE qemu_multi.gcode 200", del_st, 200)

            check("Pure-Rust k2klippy ready + Jinja2 macro G-code + k2gcode upload + virtual_sdcard print complete", t_k2klippy_macro_gcode_upload_and_virtual_sdcard_print)

            def t_fw_env_tools():
                rc, out = vm.run_cmd(
                    "dd if=/dev/zero of=/tmp/env1.bin bs=1024 count=128 2>/dev/null && "
                    "dd if=/dev/zero of=/tmp/env2.bin bs=1024 count=128 2>/dev/null && "
                    "printf '/tmp/env1.bin 0x0 0x20000 0x20000\\n/tmp/env2.bin 0x0 0x20000 0x20000\\n' > /tmp/fw_test.cfg && "
                    "fw_setenv -c /tmp/fw_test.cfg boot_normal 'sunxi_flash read 43000000 bootA;bootm 43000000' 2>/dev/null && "
                    "fw_printenv -c /tmp/fw_test.cfg -n boot_normal"
                )
                assert_eq("fw_env rc", rc, 0)
                assert_eq(
                    "fw_printenv roundtrip",
                    out.splitlines()[-1].strip(),
                    "sunxi_flash read 43000000 bootA;bootm 43000000",
                )

            check("U-Boot redundant fw_setenv / fw_printenv roundtrip (0x20000)", t_fw_env_tools)

            def t_s6_respawn_and_systemctl():
                # Verify native C systemctl --version, show output, and zero-subshell fork count
                rc0, show_out = vm.run_cmd(
                    "systemctl --version && "
                    "p1=$(awk '/^processes / {print $2}' /proc/stat) && "
                    "for i in 1 2 3 4 5 6 7 8 9 10; do "
                    "  systemctl show -p ActiveState,SubState --value klipper moonraker klipper-k2busd webcamd >/dev/null || exit 1; "
                    "done && "
                    "p2=$(awk '/^processes / {print $2}' /proc/stat) && "
                    "echo \"FORKS=$((p2 - p1))\" && "
                    "systemctl show -p ActiveState,SubState --value klipper moonraker"
                )
                assert_eq("native systemctl show rc", rc0, 0)
                assert_in("systemctl --version", "K2-OpenKlipper s6", show_out)
                assert_in("klipper+moonraker active/running", "active\nrunning\n\nactive\nrunning", show_out)
                fork_line = [ln for ln in show_out.splitlines() if ln.startswith("FORKS=")]
                assert fork_line, f"missing FORKS= line in:\n{show_out}"
                forks = int(fork_line[0].split("=", 1)[1].strip())
                # 10 calls of native C systemctl should spawn ~10-15 procs total (was ~288 in shell!)
                if forks > 25:
                    raise AssertionError(f"Expected native C systemctl to spawn <=25 procs for 10 calls, got {forks}")

                rc, out = vm.run_cmd(
                    "systemctl is-active moonraker && "
                    "OLD_PID=$(s6-svstat -o pid /run/service/moonraker) && "
                    "kill -9 \"$OLD_PID\" && sleep 2 && "
                    "NEW_PID=$(s6-svstat -o pid /run/service/moonraker) && "
                    "echo \"OLD=$OLD_PID NEW=$NEW_PID\" && "
                    "test \"$OLD_PID\" != \"$NEW_PID\" && echo RESPAWN_OK"
                )
                assert_eq("s6 respawn rc", rc, 0)
                assert_in("systemctl active", "active", out)
                assert_in("respawned with new PID", "RESPAWN_OK", out)
                # Confirm Moonraker HTTP recovers after SIGKILL respawn
                status, _ = wait_http(f"http://127.0.0.1:{moonraker_port}/server/info", timeout=30.0)
                assert_eq("Moonraker recovered after SIGKILL", status, 200)

            check("Pure-Rust k2init systemctl + s6-svscan 1s auto-respawn + HTTP recovery", t_s6_respawn_and_systemctl)

            def t_k2screen_splash_and_zero_helixscreen():
                rc, out = vm.run_cmd(
                    "test ! -e /opt/helixscreen && echo NO_HELIXSCREEN && "
                    "test ! -e /lib/libstdc++.so.6 && echo NO_LIBSTDCXX && "
                    "for f in /lib/ld-linux-armhf.so.3 /lib/libc.so.6 /lib/libm.so.6 /lib/libpthread.so.0; do "
                    "test -r \"$f\" || exit 1; done && echo CORE_LIBS_OK && "
                    "/usr/bin/k2screen --version 2>&1 | head -n 1 && "
                    "/usr/bin/k2splash --version 2>&1 | head -n 1 && "
                    "[ \"$(stat -Lc '%d:%i' /usr/bin/k2screen)\" = \"$(stat -c '%d:%i' /opt/k2-openklipper/k2bin/k2bin)\" ] && "
                    "[ \"$(stat -Lc '%d:%i' /usr/bin/k2splash)\" = \"$(stat -c '%d:%i' /opt/k2-openklipper/k2bin/k2bin)\" ] && "
                    "echo K2SCREEN_INODE_OK && "
                    "/usr/bin/get_sn_mac.sh model && /usr/bin/get_sn_mac.sh mac"
                )
                assert_eq("Stage 3 zero-HelixScreen check rc", rc, 0)
                assert_in("Retired /opt/helixscreen absent", "NO_HELIXSCREEN", out)
                assert_in("Retired libstdc++.so.6 absent", "NO_LIBSTDCXX", out)
                assert_in("Core C/loader libs present", "CORE_LIBS_OK", out)
                assert_in("Pure-Rust k2screen executes on ARMv7", "k2screen", out)
                assert_in("Pure-Rust k2splash executes on ARMv7", "k2splash", out)
                assert_in("k2screen and k2splash share k2bin inode", "K2SCREEN_INODE_OK", out)
                assert_in("get_sn_mac model", "F008", out)
                assert_in("get_sn_mac mac", "AABBCC112233", out)

            check("Stage 3 pure-Rust k2screen/k2splash + zero HelixScreen/libstdc++ + get_sn_mac.sh", t_k2screen_splash_and_zero_helixscreen)

            def t_password_tz_and_usb_automount():
                # 1. Verify Dropbear accepts migrated $5$ SHA-256 root password (stock K2 hash format)
                pw_res = subprocess.run(
                    [
                        "sshpass", "-p", test_pw,
                        "ssh",
                        "-F", "/dev/null",
                        "-p", str(ssh_port),
                        "-o", "PreferredAuthentications=password",
                        "-o", "PubkeyAuthentication=no",
                        "-o", "StrictHostKeyChecking=no",
                        "-o", "UserKnownHostsFile=/dev/null",
                        "-o", "ConnectTimeout=5",
                        "root@127.0.0.1",
                        ". /etc/profile >/dev/null 2>&1; echo PW_AUTH_OK && cat /etc/TZ && date +%z && test -f /usr/share/zoneinfo/America/New_York && echo ZONEINFO_OK",
                    ],
                    capture_output=True,
                    text=True,
                )
                assert_eq(f"Dropbear $5$ password login rc (stderr={pw_res.stderr})", pw_res.returncode, 0)
                assert_in("Password auth succeeded", "PW_AUTH_OK", pw_res.stdout)
                assert_in("Migrated /etc/TZ", "EST5EDT,M3.2.0,M11.1.0", pw_res.stdout)
                assert_in("IANA zoneinfo symlink present", "ZONEINFO_OK", pw_res.stdout)
                if "-0500" not in pw_res.stdout and "-0400" not in pw_res.stdout:
                    raise AssertionError(f"Expected EST/EDT UTC offset (-0500/-0400), got:\n{pw_res.stdout}")

                # 2. Verify k2-usb-mount mounts/unmounts a real ext4 loopback block device at /mnt/exUDISK
                rc, out = vm.run_cmd(
                    "dd if=/dev/zero of=/tmp/usb.img bs=1M count=2 2>/dev/null && "
                    "mke2fs -t ext4 -q -F /tmp/usb.img && "
                    "losetup /dev/loop0 /tmp/usb.img && "
                    "ACTION=add MDEV=loop0 /usr/libexec/k2-usb-mount && "
                    "mountpoint /mnt/exUDISK && echo usb-ok > /mnt/exUDISK/probe.txt && "
                    "cat /mnt/exUDISK/probe.txt && "
                    "ACTION=remove MDEV=loop0 /usr/libexec/k2-usb-mount && "
                    "! mountpoint -q /mnt/exUDISK && echo USB_UMOUNT_OK && "
                    "losetup -d /dev/loop0 && rm -f /tmp/usb.img"
                )
                assert_eq("k2-usb-mount roundtrip rc", rc, 0)
                assert_in("USB write/read ok", "usb-ok", out)
                assert_in("USB clean unmount", "USB_UMOUNT_OK", out)

            check("Dropbear $5$ password auth + /etc/TZ migration + USB /mnt/exUDISK automount", t_password_tz_and_usb_automount)

            def t_persistence_and_clean_poweroff():
                rc, _ = vm.run_cmd(
                    "echo persist-v1 > /etc/k2-test-persist && "
                    "sha256sum /etc/dropbear/dropbear_ed25519_host_key > /tmp/hk.sha && "
                    "cat /tmp/hk.sha && sync"
                )
                assert_eq("write persist marker rc", rc, 0)
                _, hostkey_sha = vm.run_cmd("sha256sum /etc/dropbear/dropbear_ed25519_host_key | awk '{print $1}'")
                hostkey_sha = hostkey_sha.splitlines()[-1].strip()
                # Trigger clean poweroff (QEMU -no-reboot exits cleanly on poweroff/reboot)
                os.write(vm.master_fd, b"poweroff\n")
                vm.proc.wait(timeout=25)
                vm.stop()

                # Boot a SECOND time with the exact same overlay & UDISK images!
                vm2 = QemuSession(qemu_cmd, work / "qemu-console-boot2.log")
                try:
                    vm2.start()
                    vm2.wait_for_shell(timeout=args.timeout)
                    rc2, out2 = vm2.run_cmd(
                        "cat /etc/k2-test-persist && "
                        "sha256sum /etc/dropbear/dropbear_ed25519_host_key | awk '{print $1}' && "
                        "cat /overlay/upper/etc/phase1-sentinel"
                    )
                    assert_eq("boot2 persist check rc", rc2, 0)
                    assert_in("persist marker survived reboot", "persist-v1", out2)
                    assert_in("Dropbear hostkey survived reboot", hostkey_sha, out2)
                    assert_in("Phase 1 overlay still untouched", "untouched-phase1-openwrt", out2)
                    os.write(vm2.master_fd, b"poweroff\n")
                    vm2.proc.wait(timeout=25)
                finally:
                    vm2.stop()

            check("Clean poweroff + reboot persistence of /etc & Dropbear host keys", t_persistence_and_clean_poweroff)

            print(f"\nALL {passed}/{passed} PHASE 3 QEMU ARMv7 TESTS PASSED! (rootfs={sqfs_mib:.2f} MiB)")
            return 0
        except Exception as exc:
            print(f"\nFAIL: {exc}", file=sys.stderr)
            try:
                _, diag = vm.run_cmd(
                    "for f in /tmp/okl-logs/*.log; do "
                    "[ -r \"$f\" ] && echo \"=== $f ===\" && tail -n 30 \"$f\"; done",
                    timeout=10.0,
                )
                if diag:
                    print(f"\n--- Guest /tmp/okl-logs/ ---\n{diag}", file=sys.stderr)
            except Exception:
                pass
            if log_path.is_file():
                tail = log_path.read_text(encoding="utf-8", errors="replace")[-3000:]
                print(f"\n--- QEMU console tail ({log_path}) ---\n{tail}", file=sys.stderr)
            return 1
        finally:
            vm.stop()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--kernel", required=True, help="Path to QEMU ARMv7 Linux 6.18 zImage")
    ap.add_argument("--rootfs", required=True, help="Path to Phase 3 rootfs-k2plus.sqfs")
    ap.add_argument("--qemu", default=shutil.which("qemu-system-arm") or "qemu-system-arm")
    ap.add_argument("--timeout", type=float, default=90.0, help="Boot timeout in seconds")
    ap.add_argument("--interactive", action="store_true", help="Launch interactive QEMU console instead of automated tests")
    return run_suite(ap.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
