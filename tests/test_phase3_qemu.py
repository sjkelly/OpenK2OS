#!/usr/bin/env python3
"""End-to-end QEMU ARMv7 (Cortex-A7, 2 CPU, 512 MiB) boot & integration test
for K2-OpenKlipper Phase 3 OS (Nix-built zstd SquashFS + s6-svscan + Klipper +
k2raker Moonraker API 1.4.0 / Hark Mainsail UI & /webcam/ proxy + Dropbear SSH +
multi-call k2bin: k2cam/k2busd/k2gcode/k2pa/k2raker/k2vision).

Boots the EXACT rootfs-k2plus.sqfs image under Linux 6.18.64 with virtual
rootfs_data (/overlay) and UDISK (/mnt/UDISK) ext4 disks, verifies 15+ live
system assertions (including real SSH key login, HTTP Mainsail + gzip + SPA +
/webcam/ proxy + Moonraker requests over QEMU user-net port-forwards on
:7126/:4409/:4408, trimmed Klipper Python 3.12 + c_helper.so load, BusyBox ip
policy routing, s6 crash respawn, U-Boot fw_printenv/fw_setenv, Phase 1 overlay
isolation & migration, and persistence across a clean reboot).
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
    timeout: float = 5.0,
) -> tuple[int, dict[str, str], bytes]:
    req = urllib.request.Request(url, headers=headers or {}, method=method)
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
    mainsail_port: int,
    mainsail_alt_port: int,
    interactive: bool = False,
) -> list[str]:
    # Note: QEMU -M virt probes virtio-mmio slots in reverse CLI order on Linux,
    # so placing rootfs LAST makes rootfs consistently /dev/vda while LABEL=
    # resolution in os/init makes /overlay and /mnt/UDISK slot-order independent.
    cmdline = (
        "console=ttyAMA0,115200 root=/dev/vda rootfstype=squashfs rootwait "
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
            "[mcu]\nserial: /dev/null\n\n[printer]\nkinematics: none\nmax_velocity: 300\nmax_accel: 3000\n",
            encoding="utf-8",
        )
        (ud_seed / "printer_data" / "gcodes").mkdir(parents=True)
        udisk_img = work / "udisk.ext4"
        make_ext4_image(udisk_img, 64, "UDISK", ud_seed)

        ssh_port = pick_free_port()
        moonraker_port = pick_free_port()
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
            mainsail_port,
            mainsail_alt_port,
            interactive=args.interactive,
        )

        if args.interactive:
            print(f"Interactive QEMU session:")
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
                rc, out = vm.run_cmd("uname -rm && cat /proc/1/comm && nproc")
                assert_eq("uname/pid1/nproc rc", rc, 0)
                lines = [l.strip() for l in out.splitlines() if l.strip()]
                assert_in("kernel 6.18 armv7l", "6.18.", lines[0])
                assert_in("armv7l arch", "armv7l", lines[0])
                assert_eq("PID 1 is s6-svscan", lines[1], "s6-svscan")
                assert_eq("2 Cortex-A7 cores", lines[2], "2")

            check("Boot Linux 6.18 ARMv7 2-core Cortex-A7 -> s6-svscan PID 1", t_boot_and_pid1)

            def t_mounts_and_isolation():
                rc, out = vm.run_cmd("cat /proc/mounts")
                assert_eq("mounts rc", rc, 0)
                assert_in("squashfs root", " / squashfs ro", out)
                assert_in("overlay ext4", " /overlay ext4 rw,noatime,nodiratime", out)
                assert_in("etc overlayfs", " /etc overlay rw", out)
                assert_in("UDISK async noatime", " /mnt/UDISK ext4 rw,noatime,nodiratime", out)
                assert_in("cgroup2 mounted", " /sys/fs/cgroup cgroup2", out)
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
                    "test -c /dev/net/tun && echo TUN_OK"
                )
                assert_eq("tuning rc", rc, 0)
                assert_in("zram0 active", "/dev/zram0", out)
                assert_in("zstd selected", "[zstd]", out)
                assert_in("BBR active", "bbr", out)
                assert_in("fq default qdisc", "fq", out)
                assert_in("dirty_writeback=3000", "3000", out)
                assert_in("TUN device present", "TUN_OK", out)

            check("zram0 zstd 128 MiB swap + BBR + fq + eMMC sysctl + /dev/net/tun", t_zram_and_kernel_tuning)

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
                    "! test -e /etc/s6/services/nginx && ! test -e /usr/sbin/nginx && echo NO_NGINX_OK"
                )
                assert_eq("nginx retired check rc", rc_ng, 0)
                assert_in("nginx absent from rootfs", "NO_NGINX_OK", out_ng)

                for guest_port, host_port in ((4409, mainsail_port), (4408, mainsail_alt_port)):
                    status, body = wait_http(f"http://127.0.0.1:{host_port}/", timeout=35.0)
                    assert_eq(f"Mainsail :{guest_port} HTTP 200", status, 200)
                    assert_in(f"Mainsail :{guest_port} HTML doctype", "<!doctype html>", body.lower())
                    assert_in(f"Mainsail :{guest_port} title", "<title>Mainsail</title>", body)

                    # Pre-compressed .gz static serving + Cache-Control: no-store on /index.html
                    gz_st, gz_hdrs, gz_raw = http_request(
                        f"http://127.0.0.1:{host_port}/index.html",
                        headers={"Accept-Encoding": "gzip"},
                    )
                    assert_eq(f":{guest_port} gzip /index.html 200", gz_st, 200)
                    assert_eq(f":{guest_port} Content-Encoding gzip", gz_hdrs.get("content-encoding", "").lower(), "gzip")
                    assert_in(f":{guest_port} /index.html no-store", "no-store", gz_hdrs.get("cache-control", "").lower())
                    gz_html = gzip.decompress(gz_raw).decode("utf-8", errors="replace")
                    assert_in(f":{guest_port} decompressed Mainsail title", "<title>Mainsail</title>", gz_html)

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
                for guest_port, host_port in ((4409, mainsail_port), (4408, mainsail_alt_port)):
                    wc_st, _, wc_raw = http_request(f"http://127.0.0.1:{host_port}/webcam/")
                    assert_eq(f":{guest_port} /webcam/ proxy HTTP 200", wc_st, 200)
                    assert_in(f":{guest_port} /webcam/ HTML", "<html", wc_raw.decode("utf-8", errors="replace").lower())
                    opt_st, _, _ = http_request(
                        f"http://127.0.0.1:{host_port}/webcam/whep",
                        method="OPTIONS",
                    )
                    assert_eq(f":{guest_port} OPTIONS /webcam/whep 204", opt_st, 204)

            check("k2raker serving Mainsail (:4409 & :4408) + .gz + SPA + /webcam/ proxy (no nginx)", t_k2raker_mainsail_and_webcam)

            def t_moonraker_api():
                status, body = wait_http(f"http://127.0.0.1:{moonraker_port}/server/info", timeout=45.0)
                assert_eq("Moonraker :7126 HTTP 200", status, 200)
                data = json.loads(body)["result"]
                assert_eq("Moonraker API version 1.4.0", data["api_version"][:2], [1, 4])
                assert_eq("Moonraker zero failed_components", data.get("failed_components", []), [])
                assert_eq("Moonraker zero warnings", data.get("warnings", []), [])
                # Verify /server/info directly on k2raker UI listeners :4409 and :4408
                for label, hport in ((":4409", mainsail_port), (":4408", mainsail_alt_port)):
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

            check("k2raker Moonraker API 1.4.0 (:7126 + :4409 + :4408) + native K2 Chamber webcam", t_moonraker_api)

            def t_klipper_python_and_chelper():
                rc, out = vm.run_cmd(
                    "python3 - <<'PY' && test -S /tmp/klippy_uds && echo UDS_OK\n"
                    "import sys, cffi, greenlet, jinja2, markupsafe, serial\n"
                    "for mod in ('tornado', 'lmdb', 'zeroconf', 'yaml', 'dbus_next', 'libnacl', 'PIL', 'sqlite3', 'curses', 'tkinter', 'turtle', 'unittest'):\n"
                    "    ok = False\n"
                    "    try:\n"
                    "        __import__(mod)\n"
                    "    except ImportError:\n"
                    "        ok = True\n"
                    "    assert ok, f'unexpected pruned Python module still importable: {mod}'\n"
                    "sys.path.insert(0, '/opt/k2-openklipper/klippy')\n"
                    "import chelper, configfile, gcode, pins, reactor, webhooks\n"
                    "from extras import (\n"
                    "    hark_calib, hark_cfs_slots, hark_plr, hark_update,\n"
                    "    k2_fastpath, k2_motor_bus, k2_nozzle_cam,\n"
                    "    pa_pressure_log, pa_tester, shaper_calibrate,\n"
                    ")\n"
                    "ffi, lib = chelper.get_ffi()\n"
                    "tq = lib.trapq_alloc()\n"
                    "assert tq != ffi.NULL\n"
                    "lib.trapq_free(tq)\n"
                    "print('CHELPER_OK', hasattr(lib, 'trapq_alloc'), hasattr(lib, 'serialqueue_alloc'))\n"
                    "PY"
                )
                assert_eq(f"Klipper python/chelper rc (out={out})", rc, 0)
                assert_in("c_helper.so loaded on ARMv7 glibc", "CHELPER_OK True True", out)
                assert_in("klippy_uds active", "UDS_OK", out)
                # Confirm Klipper runs on CPU1 (taskset 0x2) and k2raker runs on CPU0 (taskset 0x1)
                rc2, aff = vm.run_cmd(
                    "pid=$(pgrep -f 'klippy\\.py' | head -n 1); "
                    "awk '/Cpus_allowed_list/{print $2}' /proc/$pid/status"
                )
                assert_eq("Klipper CPU1 affinity rc", rc2, 0)
                assert_eq("Klipper pinned to CPU1", aff.strip(), "1")
                rc3, mr_aff = vm.run_cmd(
                    "pid=$(pgrep -f 'k2raker' | head -n 1); "
                    "awk '/Cpus_allowed_list/{print $2}' /proc/$pid/status"
                )
                assert_eq("k2raker CPU0 affinity rc", rc3, 0)
                assert_eq("k2raker pinned to CPU0", mr_aff.strip(), "0")

            check("Trimmed Klipper Python 3.12 + k2-extras imports + c_helper.so FFI + CPU1/CPU0 pins", t_klipper_python_and_chelper)

            def t_rust_helpers_and_k2cam():
                rc, out = vm.run_cmd(
                    "/usr/bin/k2bin --version >/dev/null && /usr/bin/k2bin --list | grep -qx 'k2raker' && echo BIN_OK:k2bin && "
                    "(/usr/bin/k2cam --help 2>&1 || true) | grep -q 'usage: k2cam' && echo BIN_OK:k2cam && "
                    "for b in k2busd k2gcode k2pa k2raker k2vision preprocess-cancellation; do "
                    "/usr/bin/$b --version >/dev/null 2>&1 || exit 1; "
                    "echo \"BIN_OK:$b\"; done && "
                    "for b in k2busd k2cam k2gcode k2pa k2raker k2vision; do "
                    "[ \"$(readlink -f /opt/k2-openklipper/$b/$b)\" = /opt/k2-openklipper/k2bin/k2bin ] || exit 1; "
                    "done && echo MULTICALL_SYMLINKS_OK && "
                    "s6-svstat /run/service/k2cam"
                )
                assert_eq("Rust bins rc", rc, 0)
                for b in ("k2bin", "k2cam", "k2busd", "k2gcode", "k2pa", "k2raker", "k2vision", "preprocess-cancellation"):
                    assert_in(f"{b} runs on ARMv7", f"BIN_OK:{b}", out)
                assert_in("all 6 applets symlink to k2bin", "MULTICALL_SYMLINKS_OK", out)
                assert_in("k2cam supervised up", "up (pid", out)

            check("Multi-call ARMv7 k2bin (all 7 entrypoints + preprocess-cancellation) + k2cam supervised", t_rust_helpers_and_k2cam)

            def t_tier1_tier2_rust_accelerators():
                rc, out = vm.run_cmd(
                    "python3 - <<'PY'\n"
                    "import base64, json, math, os, subprocess, sys, tempfile, urllib.request\n"
                    "sys.path.insert(0, '/opt/k2-openklipper/klippy')\n"
                    "# 1. Verify numpy is NOT installed on Phase 3 K2OS, yet ShaperCalibrate works via k2pa\n"
                    "try:\n"
                    "    import numpy\n"
                    "    raise SystemExit('UNEXPECTED: numpy installed in lean rootfs')\n"
                    "except ImportError:\n"
                    "    pass\n"
                    "from extras import shaper_calibrate\n"
                    "class RawData:\n"
                    "    def __init__(self, s): self._s = s\n"
                    "    def get_samples(self): return self._s\n"
                    "samples = []\n"
                    "for i in range(4800):\n"
                    "    t = i / 1600.0\n"
                    "    x = 12.0 * math.sin(2.0 * math.pi * 54.0 * t) + 0.5 * math.sin(2.0 * math.pi * 110.0 * t)\n"
                    "    samples.append((t, x, 0.1, 0.1))\n"
                    "sc = shaper_calibrate.ShaperCalibrate(printer=None)\n"
                    "cd = sc.process_accelerometer_data('x', RawData(samples))\n"
                    "cd.normalize_to_frequencies()\n"
                    "best, all_res = sc.find_best_shaper(cd, shapers=['zv', 'mzv', 'ei'], scv=5.0)\n"
                    "assert best.name in ('zv', 'mzv', 'ei') and 45.0 <= best.freq <= 65.0, best\n"
                    "print(f'SHAPER_OK:{best.name}@{best.freq:.1f}')\n"
                    "\n"
                    "# 2. Verify ARMv7 CFFI libk2fast.so ABI v4 + bulk trapq_append_segs + inline M204/SVL(JERK)/EO + stripped chelper C sources\n"
                    "import glob, chelper\n"
                    "assert not glob.glob('/opt/k2-openklipper/klippy/chelper/*.[ch]'), 'dead C sources left in chelper'\n"
                    "from extras import k2_fastpath\n"
                    "_ffi, lib_fast, _path = k2_fastpath.load_native()\n"
                    "assert lib_fast is not None, 'libk2fast.so failed to dlopen on ARMv7'\n"
                    "assert int(lib_fast.k2fast_abi_version()) == 4\n"
                    "parsed = k2_fastpath.parse_gcode_line('G1 X123.45 Y67.89 E0.125 F12000 ; move')\n"
                    "assert parsed is not None and abs(parsed['X'] - 123.45) < 1e-9, parsed\n"
                    "c_ffi, c_lib = chelper.get_ffi()\n"
                    "xyz_tq = c_ffi.gc(c_lib.trapq_alloc(), c_lib.trapq_free)\n"
                    "ext_tq = c_ffi.gc(c_lib.trapq_alloc(), c_lib.trapq_free)\n"
                    "eng = lib_fast.k2fast_engine_create()\n"
                    "cfg = _ffi.new('K2FastEngineConfig *')\n"
                    "cfg.trapq_append_fn = int(c_ffi.cast('uintptr_t', c_lib.trapq_append))\n"
                    "cfg.trapq_append_segs_fn = int(c_ffi.cast('uintptr_t', c_lib.trapq_append_segs))\n"
                    "cfg.xyz_trapq = int(c_ffi.cast('uintptr_t', xyz_tq))\n"
                    "cfg.ext_trapq = int(c_ffi.cast('uintptr_t', ext_tq))\n"
                    "cfg.max_velocity = 800.0; cfg.max_accel = 20000.0; cfg.max_jerk = 7500000.0; cfg.junction_deviation = 0.002; cfg.mcr_pseudo_accel = 20000.0\n"
                    "cfg.max_z_velocity = 20.0; cfg.max_z_accel = 500.0; cfg.limits_max = [350.0, 350.0, 350.0]\n"
                    "cfg.max_e_velocity = 120.0; cfg.max_e_accel = 5000.0; cfg.max_e_dist = 100.0; cfg.max_extrude_ratio = 20.0\n"
                    "cfg.nozzle_diameter = 0.8; cfg.filament_area = 2.405; cfg.instant_corner_v = 1.0\n"
                    "cfg.mm_per_arc_segment = 1.0; cfg.arc_max_deviation = 0.01\n"
                    "cfg.has_extruder = 1; cfg.can_extrude = 1; cfg.arc_enabled = 1; cfg.modal_fast_mask = 0x3FF; cfg.eo_transform_active = 1\n"
                    "assert lib_fast.k2fast_engine_configure(eng, cfg) == 0\n"
                    "assert lib_fast.k2fast_engine_set_objects(eng, b'KEEPDROP', 8, _ffi.new('uint32_t[]', [0, 4]), _ffi.new('uint32_t[]', [4, 4]), _ffi.new('uint8_t[]', [0, 1]), 2) == 0\n"
                    "st = _ffi.new('K2FastSyncState *')\n"
                    "st.gm_speed = 200.0; st.gm_speed_factor = 1.0 / 60.0; st.gm_extrude_factor = 1.0; st.eo_current_object_idx = -1\n"
                    "st.th_max_velocity = 800.0; st.th_max_accel = 20000.0; st.th_square_corner_velocity = 10.0\n"
                    "st.gm_absolute_coord = 1; st.gm_absolute_extrude = 0; st.junction_flush = 1.0; st.special_queuing_state_active = 1\n"
                    "lib_fast.k2fast_engine_set_state(eng, st)\n"
                    "blk = b'G90\\nM83\\nM204 S12000\\nEXCLUDE_OBJECT_START NAME=drop\\nG1 X200 Y200 E1.0 F24000\\nEXCLUDE_OBJECT_END NAME=drop\\nSET_VELOCITY_LIMIT ACCEL=15000 JERK=500000\\nEXCLUDE_OBJECT_START NAME=keep\\nG1 X50 Y50 Z0.2 E1.2 F48000\\nG2 X70 Y70 I10 J10 E0.8 F36000\\nEXCLUDE_OBJECT_END\\n'\n"
                    "res = _ffi.new('K2FastBlockResult *')\n"
                    "assert lib_fast.k2fast_engine_process_block(eng, blk, len(blk), 1, 0, 0.25, 1e9, st, res) == 0\n"
                    "assert res.stop_reason == 0 and res.velocity_limit_updates == 2 and res.eo_markers == 4 and res.excluded_moves == 1 and abs(st.th_max_jerk - 500000.0) < 1e-6\n"
                    "lib_fast.k2fast_engine_flush_to_trapq(eng, 0, 0.25, st, _ffi.NULL)\n"
                    "lib_fast.k2fast_engine_destroy(eng)\n"
                    "# Drive pure-Rust c_helper.so (k2chelper) ShapedCoreXY + ExtruderPA step generation!\n"
                    "devnull_fd = os.open('/dev/null', os.O_WRONLY)\n"
                    "sq = c_lib.serialqueue_alloc(devnull_fd, b'f', 0, b'qemu_dbg')\n"
                    "c_lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 0)\n"
                    "ssm = c_ffi.gc(c_lib.steppersyncmgr_alloc(), c_lib.steppersyncmgr_free)\n"
                    "ss = c_lib.steppersyncmgr_alloc_steppersync(ssm)\n"
                    "c_lib.steppersync_setup_movequeue(ss, sq, 64)\n"
                    "se_xy = c_lib.steppersync_alloc_syncemitter(ss, b'stepper_x', 1)\n"
                    "sc_xy = c_lib.syncemitter_get_stepcompress(se_xy)\n"
                    "c_lib.stepcompress_fill(sc_xy, 1, 1800, 21, 22)\n"
                    "sk_raw = c_ffi.gc(c_lib.corexy_stepper_alloc(b'+'), c_lib.free)\n"
                    "sk_is = c_ffi.gc(c_lib.input_shaper_alloc(), c_lib.free)\n"
                    "assert c_lib.input_shaper_set_sk(sk_is, sk_raw) == 0\n"
                    "assert c_lib.input_shaper_set_shaper_params(sk_is, b'x', 3, c_ffi.new('double[]', [0.38, 0.48, 0.14]), c_ffi.new('double[]', [0.0, 0.009, 0.018])) == 0\n"
                    "c_lib.itersolve_set_trapq(sk_is, xyz_tq, 0.0125)\n"
                    "c_lib.itersolve_set_position(sk_is, 0.0, 0.0, 0.0)\n"
                    "c_lib.syncemitter_set_stepper_kinematics(se_xy, sk_is)\n"
                    "se_e = c_lib.steppersync_alloc_syncemitter(ss, b'extruder', 1)\n"
                    "sc_e = c_lib.syncemitter_get_stepcompress(se_e)\n"
                    "c_lib.stepcompress_fill(sc_e, 2, 1800, 21, 22)\n"
                    "sk_e = c_ffi.gc(c_lib.extruder_stepper_alloc(), c_lib.extruder_stepper_free)\n"
                    "c_lib.extruder_set_pressure_advance(sk_e, 0.0, 0.032, 0.040)\n"
                    "c_lib.itersolve_set_trapq(sk_e, ext_tq, 0.004)\n"
                    "c_lib.itersolve_set_position(sk_e, 0.0, 0.0, 0.0)\n"
                    "c_lib.syncemitter_set_stepper_kinematics(se_e, sk_e)\n"
                    "c_lib.steppersync_set_time(ss, 0.0, 72000000.0)\n"
                    "assert c_lib.stepcompress_reset(sc_xy, 0) == 0\n"
                    "assert c_lib.stepcompress_reset(sc_e, 0) == 0\n"
                    "assert c_lib.steppersyncmgr_gen_steps(ssm, float(st.print_time) + 0.5, float(st.print_time) + 0.5, 0.0) == c_ffi.NULL\n"
                    "hist = c_ffi.new('struct pull_history_steps[]', 64)\n"
                    "assert int(c_lib.stepcompress_extract_old(sc_xy, hist, 64, 0, 1 << 60)) > 0\n"
                    "assert int(c_lib.stepcompress_extract_old(sc_e, hist, 64, 0, 1 << 60)) > 0\n"
                    "c_lib.serialqueue_exit(sq); c_lib.serialqueue_free(sq); os.close(devnull_fd)\n"
                    "c_lib.trapq_finalize_moves(xyz_tq, 1e9, 0.0)\n"
                    "pulls = c_ffi.new('struct pull_move[]', 128)\n"
                    "assert int(c_lib.trapq_extract_old(xyz_tq, pulls, 128, 0.0, 1e9)) > 5\n"
                    "print('K2FAST_OK')\n"
                    "\n"
                    "# 3. Verify ARMv7 CFFI libk2prtouch.so loads and decodes HX711 stream + filter\n"
                    "from extras.prtouch_open import _native as pr_native, zip as pzip, filter as pfilter\n"
                    "assert pr_native.reload_native() is not None, 'libk2prtouch.so failed to dlopen on ARMv7'\n"
                    "blob = bytes([8, 0x00, 0x00]) + bytes([10, 20, 30, 40, 250, 5, 15, 25])\n"
                    "cnt, vals = pzip.unzip_data(blob, signed=True)\n"
                    "assert cnt == 8 and len(vals) == 8, (cnt, vals)\n"
                    "flt = pfilter.Filter(hft_hz=5.0, lft_k1=0.8, lft_k1_oft=0.8, lft_k1_cal=0.8)\n"
                    "fv, _ = flt.cal_filter_by_vals(1, [vals], 5.0, 0.8, 8)\n"
                    "assert len(fv) == 8\n"
                    "print('K2PRTOUCH_OK')\n"
                    "\n"
                    "# 4. Verify k2raker HTTP multipart upload + k2gcode object & thumbnail extraction on ARMv7\n"
                    "png_1x1 = 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg=='\n"
                    "gcode_body = (\n"
                    "    '; generated by OrcaSlicer 2.2.0 on 2026-12-10\\n'\n"
                    "    f'; thumbnail begin 32x32 {len(png_1x1)}\\n'\n"
                    "    f'; {png_1x1}\\n'\n"
                    "    '; thumbnail end\\n'\n"
                    "    'G90\\nM83\\n'\n"
                    "    '; printing object cube_a id:0 copy 0\\n'\n"
                    "    'G1 X10 Y10 E0.5 F6000\\nG1 X30 Y10 E0.5\\nG1 X30 Y30 E0.5\\nG1 X10 Y30 E0.5\\n'\n"
                    "    '; stop printing object cube_a id:0 copy 0\\n'\n"
                    "    '; estimated printing time (normal mode) = 4m 12s\\n'\n"
                    ").encode('utf-8')\n"
                    "boundary = '----K2QemuBoundary987654'\n"
                    "mp = (\n"
                    "    f'--{boundary}\\r\\n'\n"
                    "    'Content-Disposition: form-data; name=\"root\"\\r\\n\\r\\ngcodes\\r\\n'\n"
                    "    f'--{boundary}\\r\\n'\n"
                    "    'Content-Disposition: form-data; name=\"file\"; filename=\"qemu_multi.gcode\"\\r\\n'\n"
                    "    'Content-Type: application/octet-stream\\r\\n\\r\\n'\n"
                    ").encode('utf-8') + gcode_body + f'\\r\\n--{boundary}--\\r\\n'.encode('utf-8')\n"
                    "req = urllib.request.Request(\n"
                    "    'http://127.0.0.1:7126/server/files/upload',\n"
                    "    data=mp,\n"
                    "    headers={'Content-Type': f'multipart/form-data; boundary={boundary}'},\n"
                    "    method='POST',\n"
                    ")\n"
                    "with urllib.request.urlopen(req, timeout=15) as up_resp:\n"
                    "    assert up_resp.status == 201, up_resp.status\n"
                    "    up_json = json.load(up_resp)\n"
                    "    assert up_json['item']['path'] == 'qemu_multi.gcode', up_json\n"
                    "with urllib.request.urlopen('http://127.0.0.1:7126/server/files/metadata?filename=qemu_multi.gcode', timeout=10) as m_resp:\n"
                    "    meta = json.load(m_resp)['result']\n"
                    "objs = meta.get('objects') or []\n"
                    "assert meta.get('slicer') == 'OrcaSlicer' and len(objs) == 1 and objs[0]['name'] == 'cube_a_id_0_copy_0', meta\n"
                    "thumbs = meta.get('thumbnails') or []\n"
                    "assert len(thumbs) >= 1 and thumbs[0]['relative_path'].endswith('.png'), meta\n"
                    "with urllib.request.urlopen('http://127.0.0.1:7126/server/files/gcodes/' + thumbs[0]['relative_path'], timeout=10) as t_resp:\n"
                    "    assert t_resp.read(8) == b'\\x89PNG\\r\\n\\x1a\\n'\n"
                    "with urllib.request.urlopen('http://127.0.0.1:7126/server/files/gcodes/qemu_multi.gcode', timeout=10) as g_resp:\n"
                    "    assert b'EXCLUDE_OBJECT_DEFINE NAME=cube_a_id_0_copy_0' in g_resp.read()\n"
                    "del_req = urllib.request.Request('http://127.0.0.1:7126/server/files/gcodes/qemu_multi.gcode', method='DELETE')\n"
                    "urllib.request.urlopen(del_req, timeout=10).read()\n"
                    "print('K2GCODE_OK')\n"
                    "PY",
                    timeout=45.0,
                )
                assert_eq(f"ARMv7 Tier 1+2 accelerators rc (out={out})", rc, 0)
                for marker in ("SHAPER_OK:", "K2FAST_OK", "K2PRTOUCH_OK", "K2GCODE_OK"):
                    assert_in(marker, marker, out)

            check("Tier 1+2 ARMv7 Rust CFFI (.so) + k2pa shaper (no NumPy) + k2raker/k2gcode upload", t_tier1_tier2_rust_accelerators)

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

            check("Native C systemctl (zero-subshell) + s6 auto-respawn + HTTP recovery", t_s6_respawn_and_systemctl)

            def t_helixscreen_abi_libs():
                rc, out = vm.run_cmd(
                    "for f in /lib/ld-linux-armhf.so.3 /lib/libc.so.6 /lib/libm.so.6 "
                    "/lib/libpthread.so.0 /lib/libstdc++.so.6 /lib/libgcc_s.so.1; do "
                    "test -r \"$f\" || exit 1; done && echo HELIX_ABI_OK && "
                    "/opt/helixscreen/bin/helix-screen --version 2>&1 | head -n 1 && "
                    "/usr/bin/get_sn_mac.sh model && /usr/bin/get_sn_mac.sh mac"
                )
                assert_eq("Helix ABI check rc", rc, 0)
                assert_in("Helix libs present", "HELIX_ABI_OK", out)
                assert_in("Bundled /opt/helixscreen executes on ARMv7", "helix-screen 1.1.2", out)
                assert_in("get_sn_mac model", "F008", out)
                assert_in("get_sn_mac mac", "AABBCC112233", out)

            check("Bundled HelixScreen v1.1.2 (/opt/helixscreen) + /lib ABI + open get_sn_mac.sh", t_helixscreen_abi_libs)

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
