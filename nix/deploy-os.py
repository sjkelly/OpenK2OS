#!/usr/bin/env python3
"""Declarative A/B Phase 3 OS deployer for K2-OpenKlipper (Creality K2 Plus).

Flashes the Nix-built ARMv7 zstd SquashFS rootfs + matching 6.18.64-k2plus kernel
exclusively into the INACTIVE A/B eMMC slot (never overwrites the running slot),
verifies page-cache-dropped eMMC readback MD5 checksums, preserves the active
proven slot as `boot_safe`, and arms a strictly unquoted one-shot trial
`boot_normal` that automatically reverts to `boot_safe` on any boot failure.

Usage:
  nix run '.?submodules=1#deploy-os' -- --host k2plus.localdomain --dry-run
  nix run '.?submodules=1#deploy-os' -- --host k2plus.localdomain
  nix run '.?submodules=1#deploy-os' -- --host k2plus.localdomain --persist-only

Set K2_PASSWORD in the environment to authenticate via sshpass -e, or configure
SSH key auth.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class SlotSpec:
    name: str          # "A" or "B"
    boot_part: str     # "bootA" or "bootB"
    boot_dev: str      # "/dev/mmcblk0p4" or "/dev/mmcblk0p5"
    rootfs_part: str   # "rootfsA" or "rootfsB"
    rootfs_dev: str    # "/dev/mmcblk0p6" or "/dev/mmcblk0p7"


SLOTS: dict[str, SlotSpec] = {
    "A": SlotSpec("A", "bootA", "/dev/mmcblk0p4", "rootfsA", "/dev/mmcblk0p6"),
    "B": SlotSpec("B", "bootB", "/dev/mmcblk0p5", "rootfsB", "/dev/mmcblk0p7"),
}


def detect_active_slot(cmdline: str) -> str:
    """Return 'A' or 'B' from kernel /proc/cmdline root=/dev/mmcblk0p{6,7}."""
    m = re.search(r"\broot=(/dev/mmcblk0p[67])\b", cmdline)
    if not m:
        raise ValueError(f"Cannot determine active A/B root slot from /proc/cmdline: {cmdline!r}")
    return "A" if m.group(1) == "/dev/mmcblk0p6" else "B"


def select_target_slot(active_slot: str) -> SlotSpec:
    """Always target the inactive A/B slot; never overwrite the running rootfs."""
    if active_slot == "A":
        return SLOTS["B"]
    if active_slot == "B":
        return SLOTS["A"]
    raise ValueError(f"Invalid active slot: {active_slot!r}")


def format_boot_cmd(slot: SlotSpec) -> str:
    return f"sunxi_flash read 43000000 {slot.boot_part};bootm 43000000"


def format_oneshot_trial(target: SlotSpec) -> str:
    """Build strictly UNQUOTED U-Boot one-shot trial boot_normal command.

    U-Boot hush splits on `;` before stripping quotes, so double quotes around
    `run boot_safe` would corrupt the saved variable. Unquoted `setenv` joins
    remaining tokens up to `;` cleanly.
    """
    cmd = f"setenv boot_normal run boot_safe;saveenv;{format_boot_cmd(target)}"
    assert '"' not in cmd and "'" not in cmd, "U-Boot boot_normal must never contain quotes"
    return cmd


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_bootimg_targets_slot(boot_img: Path, target: SlotSpec) -> None:
    """Confirm the compiled DTB inside boot.img encodes the exact target root= device."""
    needle = f"root={target.rootfs_dev}".encode("ascii")
    data = boot_img.read_bytes()
    if needle not in data:
        raise ValueError(
            f"Safety abort: {boot_img} does not contain expected kernel cmdline "
            f"{needle.decode()} for target Slot {target.name}!"
        )
    if b"ethernet-phy-id001c.c816" not in data:
        raise ValueError(
            f"Safety abort: {boot_img} is missing RTL8201F warm-reboot PHY ID (ethernet-phy-id001c.c816)!"
        )


def ssh_base_cmd(host: str, user: str, port: int) -> list[str]:
    cmd: list[str] = []
    has_pw = bool(os.environ.get("K2_PASSWORD"))
    if has_pw:
        if not shutil.which("sshpass"):
            sys.exit("ERROR: K2_PASSWORD is set but sshpass is not installed")
        cmd.extend(["sshpass", "-e"])
    cmd.extend([
        "ssh",
        "-p", str(port),
    ])
    if has_pw:
        cmd.extend([
            "-o", "ControlMaster=no",
            "-o", "ControlPath=none",
        ])
    else:
        cmd.extend([
            "-o", "BatchMode=yes",
        ])
    cmd.extend([
        "-o", "ConnectTimeout=8",
        "-o", "StrictHostKeyChecking=accept-new",
        f"{user}@{host}",
    ])
    return cmd


def ssh_env() -> dict[str, str]:
    env = dict(os.environ)
    if env.get("K2_PASSWORD"):
        env["SSHPASS"] = env["K2_PASSWORD"]
    return env


def run_ssh(host: str, user: str, port: int, script: str, stdin_path: Path | None = None) -> subprocess.CompletedProcess:
    cmd = ssh_base_cmd(host, user, port) + [script]
    if stdin_path is not None:
        with stdin_path.open("rb") as fh:
            return subprocess.run(cmd, env=ssh_env(), stdin=fh, capture_output=True, text=True)
    return subprocess.run(cmd, env=ssh_env(), capture_output=True, text=True)


PROBE_SCRIPT = r"""
PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export PATH
sec() { printf '\n<<<OKL_PROBE:%s>>>\n' "$1"; }

sec OS_RELEASE
cat /etc/os-release 2>/dev/null || true
sec UNAME_R
uname -r 2>/dev/null || true
sec PID1
cat /proc/1/comm 2>/dev/null || true
sec CMDLINE
cat /proc/cmdline 2>/dev/null || true
sec CPU_ONLINE
cat /sys/devices/system/cpu/online 2>/dev/null || true
sec CPU_PRESENT
cat /sys/devices/system/cpu/present 2>/dev/null || true
sec MOUNTS
cat /proc/mounts 2>/dev/null || true
sec BOOT_NORMAL
fw_printenv -n boot_normal 2>/dev/null || true
sec BOOT_SAFE
fw_printenv -n boot_safe 2>/dev/null || true
sec BY_NAME
for n in bootA bootB rootfsA rootfsB; do
  if [ -e "/dev/by-name/$n" ]; then
    printf '%s=%s\n' "$n" "$(readlink -f "/dev/by-name/$n" 2>/dev/null || true)"
  else
    printf '%s=\n' "$n"
  fi
done
sec FLAGS
for kv in \
  "has_brcm_fw:/mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin" \
  "has_board_id:/mnt/UDISK/.system/board-identity" \
  "has_k2os_shadow:/overlay/k2os/upper/shadow" \
  "has_k2os_tz:/overlay/k2os/upper/TZ"; do
  k=${kv%%:*}
  p=${kv#*:}
  if [ -f "$p" ]; then
    printf '%s=1\n' "$k"
  else
    printf '%s=0\n' "$k"
  fi
done
sec S6_SVCS
if [ -d /run/service ]; then
  for name in k2host klipper moonraker k2cam k2busd k2screen dropbear net-eth0 net-wlan0 ntpd; do
    if [ -d "/run/service/$name" ]; then
      st=$(s6-svstat "/run/service/$name" 2>/dev/null || echo "unknown")
      printf '%s:%s\n' "$name" "$st"
    fi
  done
fi
sec MR_7126_PS
wget -T 2 -qO- "http://127.0.0.1:7126/printer/objects/query?print_stats" 2>/dev/null || true
sec MR_7126_INFO
wget -T 2 -qO- "http://127.0.0.1:7126/server/info" 2>/dev/null || true
sec MR_7125_PS
wget -T 2 -qO- "http://127.0.0.1:7125/printer/objects/query?print_stats" 2>/dev/null || true
sec MR_7125_INFO
wget -T 2 -qO- "http://127.0.0.1:7125/server/info" 2>/dev/null || true
sec UI_4409
if wget -T 2 -qO /dev/null "http://127.0.0.1:4409/" 2>/dev/null; then
  echo 1
else
  echo 0
fi
sec END
"""


def parse_probe_output(raw: str) -> dict:
    sections: dict[str, str] = {}
    parts = re.split(r"(?:^|\n)<<<OKL_PROBE:([A-Z0-9_]+)>>>\n", raw)
    for idx in range(1, len(parts) - 1, 2):
        sections[parts[idx]] = parts[idx + 1]

    os_id = ""
    for ln in sections.get("OS_RELEASE", "").splitlines():
        if ln.startswith("ID="):
            os_id = ln.split("=", 1)[1].strip().strip('"')

    print_state = "unknown"
    klippy_state = "unknown"
    mr_warnings = None
    mr_failed = None
    for port in ("7126", "7125"):
        ps_raw = sections.get(f"MR_{port}_PS", "").strip()
        si_raw = sections.get(f"MR_{port}_INFO", "").strip()
        if not ps_raw or not si_raw:
            continue
        try:
            ps = json.loads(ps_raw)
            si = json.loads(si_raw)["result"]
            print_state = ps["result"]["status"]["print_stats"]["state"]
            klippy_state = si.get("klippy_state", "unknown")
            mr_warnings = si.get("warnings", [])
            mr_failed = si.get("failed_components", [])
            break
        except Exception:
            continue

    ui_4409_ok = True
    if os_id == "k2os":
        ui_4409_ok = sections.get("UI_4409", "").strip() == "1"

    s6_svcs: dict[str, str] = {}
    for ln in sections.get("S6_SVCS", "").splitlines():
        ln = ln.strip()
        if not ln or ":" not in ln:
            continue
        name, st = ln.split(":", 1)
        s6_svcs[name] = st

    # net-eth0 intentionally powers down (s6-svc -d) when no Ethernet link is present
    # and wlan0 is active (gates RTL8201F PHY + dwmac-sun8i clocks for idle power savings).
    wlan_up = s6_svcs.get("net-wlan0", "").startswith("up ")
    s6_down = []
    for name, st in s6_svcs.items():
        if name == "net-eth0" and wlan_up:
            continue
        if not st.startswith("up "):
            s6_down.append(f"{name}:{st}")

    by_name: dict[str, str] = {"bootA": "", "bootB": "", "rootfsA": "", "rootfsB": ""}
    for ln in sections.get("BY_NAME", "").splitlines():
        if "=" in ln:
            k, v = ln.split("=", 1)
            by_name[k.strip()] = v.strip()

    flags: dict[str, bool] = {}
    for ln in sections.get("FLAGS", "").splitlines():
        if "=" in ln:
            k, v = ln.split("=", 1)
            flags[k.strip()] = v.strip() == "1"

    return {
        "os_id": os_id,
        "uname_r": sections.get("UNAME_R", "").strip(),
        "pid1": sections.get("PID1", "").strip(),
        "cmdline": sections.get("CMDLINE", "").strip(),
        "cpu_online": sections.get("CPU_ONLINE", "").strip(),
        "cpu_present": sections.get("CPU_PRESENT", "").strip(),
        "mounts": sections.get("MOUNTS", ""),
        "print_state": print_state,
        "klippy_state": klippy_state,
        "mr_warnings": mr_warnings,
        "mr_failed": mr_failed,
        "ui_4409_ok": ui_4409_ok,
        "s6_down": s6_down,
        "boot_normal": sections.get("BOOT_NORMAL", "").strip(),
        "boot_safe": sections.get("BOOT_SAFE", "").strip(),
        "by_name": by_name,
        "has_brcm_fw": flags.get("has_brcm_fw", False),
        "has_board_id": flags.get("has_board_id", False),
        "has_k2os_shadow": flags.get("has_k2os_shadow", False),
        "has_k2os_tz": flags.get("has_k2os_tz", False),
    }


def probe_printer(host: str, user: str, port: int) -> dict:
    res = run_ssh(host, user, port, PROBE_SCRIPT)
    if res.returncode != 0:
        raise RuntimeError(f"SSH probe failed (rc={res.returncode}): {res.stderr.strip()}")
    return parse_probe_output(res.stdout)


SSH_KEY_RE = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)


def validate_ssh_pubkey_file(path: Path) -> str:
    if not path.is_file():
        sys.exit(f"ERROR: --ssh-pubkey file not found: {path}")
    text = path.read_text(encoding="utf-8", errors="replace")
    for line in text.splitlines():
        s = line.strip()
        if s and not s.startswith("#") and SSH_KEY_RE.match(s):
            return text
    sys.exit(f"ERROR: --ssh-pubkey file contains no valid SSH public key: {path}")


def stage_missing_prereqs(
    host: str,
    user: str,
    port: int,
    info: dict,
    ssh_pubkey_path: Path | None = None,
    overrides_path: Path | None = None,
) -> None:
    need_base = not (
        info["has_brcm_fw"] and info["has_board_id"] and info["has_k2os_shadow"] and info["has_k2os_tz"]
    )
    if not need_base and ssh_pubkey_path is None and overrides_path is None:
        print("==> Live prerequisites already staged (/mnt/UDISK/firmware/brcm, board-identity, /overlay/k2os/upper).")
        return

    if need_base:
        print("==> Staging missing K2OS prerequisites (non-destructive; /overlay/upper untouched)...")
        script = r"""
set -e
if [ ! -f /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin ]; then
  if [ -r /lib/firmware/fw_bcm43456c5_ag.bin ]; then
    mkdir -p /mnt/UDISK/firmware/brcm
    cp -L /lib/firmware/fw_bcm43456c5_ag.bin /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin
    [ -r /lib/firmware/nvram_ap6256.txt ] && cp -L /lib/firmware/nvram_ap6256.txt /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.txt
    chmod 644 /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.*
  elif [ -r /lib/firmware/brcm/brcmfmac43456-sdio.bin ]; then
    mkdir -p /mnt/UDISK/firmware/brcm
    cp -L /lib/firmware/brcm/brcmfmac43456-sdio.bin /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.bin
    [ -r /lib/firmware/brcm/brcmfmac43456-sdio.txt ] && cp -L /lib/firmware/brcm/brcmfmac43456-sdio.txt /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.txt
    chmod 644 /mnt/UDISK/firmware/brcm/brcmfmac43456-sdio.*
  fi
fi
if [ ! -f /mnt/UDISK/.system/board-identity ] && [ -x /usr/bin/get_sn_mac.sh ]; then
  mkdir -p /mnt/UDISK/.system
  {
    printf 'mac=%s\n' "$(/usr/bin/get_sn_mac.sh mac | tr -d '\r\n')"
    printf 'sn=%s\n' "$(/usr/bin/get_sn_mac.sh sn | tr -d '\r\n')"
    printf 'model=%s\n' "$(/usr/bin/get_sn_mac.sh model | tr -d '\r\n')"
    printf 'board=%s\n' "$(/usr/bin/get_sn_mac.sh board | tr -d '\r\n')"
    printf 'structure_version=%s\n' "$(/usr/bin/get_sn_mac.sh structure_version | tr -d '\r\n')"
  } > /mnt/UDISK/.system/board-identity
  chmod 600 /mnt/UDISK/.system/board-identity
fi
mkdir -p /overlay/k2os/upper /overlay/k2os/work
if [ ! -f /overlay/k2os/upper/shadow ] && [ -r /etc/shadow ]; then
  cp /etc/shadow /overlay/k2os/upper/shadow
  chown 0:0 /overlay/k2os/upper/shadow
  chmod 600 /overlay/k2os/upper/shadow
fi
if [ ! -f /overlay/k2os/upper/TZ ]; then
  if [ -r /etc/TZ ]; then
    cp /etc/TZ /overlay/k2os/upper/TZ
  elif [ -r /overlay/upper/etc/TZ ]; then
    cp /overlay/upper/etc/TZ /overlay/k2os/upper/TZ
  else
    printf 'UTC0\n' > /overlay/k2os/upper/TZ
  fi
  chmod 644 /overlay/k2os/upper/TZ
fi
sync
"""
        res = run_ssh(host, user, port, script)
        if res.returncode != 0:
            sys.exit(f"ERROR: staging prerequisites failed:\n{res.stderr}")

    if ssh_pubkey_path is not None:
        print(f"==> Installing SSH public key ({ssh_pubkey_path}) into /overlay/k2os/upper/dropbear/authorized_keys...")
        r_pk = run_ssh(
            host,
            user,
            port,
            "set -e; mkdir -p /overlay/k2os/upper/dropbear; chmod 700 /overlay/k2os/upper/dropbear; "
            "cat > /overlay/k2os/upper/dropbear/authorized_keys; chmod 600 /overlay/k2os/upper/dropbear/authorized_keys; "
            "chown -R 0:0 /overlay/k2os/upper/dropbear; sync",
            stdin_path=ssh_pubkey_path,
        )
        if r_pk.returncode != 0:
            sys.exit(f"ERROR: installing --ssh-pubkey failed:\n{r_pk.stderr}")

    if overrides_path is not None:
        print(f"==> Installing custom printer-overrides.cfg ({overrides_path})...")
        r_ov = run_ssh(
            host,
            user,
            port,
            "set -e; mkdir -p /mnt/UDISK/printer_data_mainline/config; "
            "cat > /mnt/UDISK/printer_data_mainline/config/printer-overrides.cfg; "
            "chmod 644 /mnt/UDISK/printer_data_mainline/config/printer-overrides.cfg; sync",
            stdin_path=overrides_path,
        )
        if r_ov.returncode != 0:
            sys.exit(f"ERROR: installing --overrides failed:\n{r_ov.stderr}")


def persist_active_slot(host: str, user: str, port: int, info: dict) -> int:
    if info["os_id"] != "k2os" or info["pid1"] != "s6-svscan":
        sys.exit(
            f"ABORT: --persist-only refuses to persist non-Phase-3 OS "
            f"(os_id={info['os_id']!r}, pid1={info['pid1']!r})"
        )
    if info["klippy_state"] != "ready":
        sys.exit(f"ABORT: Klipper is not ready (klippy_state={info['klippy_state']!r}); refusing to persist")
    if info["s6_down"]:
        sys.exit(f"ABORT: s6 services not up ({info['s6_down']}); refusing to persist")
    if info.get("cpu_present") and info.get("cpu_online") != info["cpu_present"]:
        sys.exit(
            f"ABORT: SMP degraded (cpu_online={info.get('cpu_online')!r} != "
            f"cpu_present={info['cpu_present']!r}); refusing to persist"
        )

    active = SLOTS[detect_active_slot(info["cmdline"])]
    other = select_target_slot(active.name)
    persist_cmd = format_boot_cmd(active)
    expected_safe = format_boot_cmd(other)

    print(f"=== Persisting Phase 3 Slot {active.name} ({active.boot_part} + {active.rootfs_part}) ===")
    print(f"  boot_normal -> {persist_cmd}")
    print(f"  boot_safe   == {info['boot_safe']} (expected fallback: {expected_safe})")
    if info["boot_safe"] != expected_safe:
        print(f"  NOTE: boot_safe currently points to {info['boot_safe']!r} (leaving untouched)")

    script = (
        f"set -e\n"
        f"fw_setenv bootdelay 2\n"
        f"fw_setenv boot_partition {shlex.quote(active.boot_part)}\n"
        f"fw_setenv root_partition {shlex.quote(active.rootfs_part)}\n"
        f"fw_setenv mmc_root {shlex.quote(active.rootfs_dev)}\n"
        f"fw_setenv boot_normal {shlex.quote(persist_cmd)}\n"
        f"ACTUAL=$(fw_printenv -n boot_normal)\n"
        f"[ \"$ACTUAL\" = {shlex.quote(persist_cmd)} ] || {{ echo \"MISMATCH: $ACTUAL\"; exit 1; }}\n"
        f"sync\n"
        f"echo \"PERSISTED boot_normal=$ACTUAL\"\n"
    )
    res = run_ssh(host, user, port, script)
    if res.returncode != 0:
        sys.exit(f"ERROR: failed to persist boot_normal:\n{res.stdout}\n{res.stderr}")
    print(res.stdout.strip())
    return 0


def wait_for_post_reboot(host: str, user: str, port: int, target: SlotSpec, timeout_s: int = 90) -> dict:
    print(f"==> Waiting up to {timeout_s}s for Slot {target.name} ({target.rootfs_dev}) to come online...")
    time.sleep(12)  # let reboot drop network cleanly first
    deadline = time.monotonic() + timeout_s
    last_err = ""
    while time.monotonic() < deadline:
        try:
            info = probe_printer(host, user, port)
            active = detect_active_slot(info["cmdline"])
            smp_ok = (not info.get("cpu_present")) or (info.get("cpu_online") == info["cpu_present"])
            if (
                info["os_id"] == "k2os"
                and info["pid1"] == "s6-svscan"
                and active == target.name
                and smp_ok
                and info["klippy_state"] == "ready"
                and not info["s6_down"]
                and not info["mr_failed"]
                and not info["mr_warnings"]
                and info.get("ui_4409_ok", True)
            ):
                return info
            last_err = (
                f"os={info['os_id']} slot={active} pid1={info['pid1']} "
                f"cpus={info.get('cpu_online')}/{info.get('cpu_present')} "
                f"klippy={info['klippy_state']} s6_down={info['s6_down']} "
                f"mr_warnings={info['mr_warnings']} mr_failed={info['mr_failed']} "
                f"ui_4409={info.get('ui_4409_ok')}"
            )
        except Exception as exc:
            last_err = str(exc)
        time.sleep(4)
    raise RuntimeError(f"Timed out waiting for healthy Slot {target.name} boot (last state: {last_err})")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="k2plus.localdomain", help="Printer IP or hostname (default: k2plus.localdomain)")
    ap.add_argument("--user", default="root", help="SSH user (default: root)")
    ap.add_argument("--port", type=int, default=22, help="SSH port (default: 22)")
    ap.add_argument("--rootfs", default=os.environ.get("OKL_ROOTFS_SQFS", ""), help="Path to rootfs-k2plus.sqfs")
    ap.add_argument("--boot-slot-a", default=os.environ.get("OKL_BOOT_SLOTA", ""), help="Path to Slot A boot.img (mmcblk0p6)")
    ap.add_argument("--boot-slot-b", default=os.environ.get("OKL_BOOT_SLOTB", ""), help="Path to Slot B boot.img (mmcblk0p7)")
    ap.add_argument("--ssh-pubkey", default="", help="Optional SSH public key file to install into /etc/dropbear/authorized_keys")
    ap.add_argument("--overrides", default="", help="Optional printer-overrides.cfg file to stage onto /mnt/UDISK")
    ap.add_argument("--dry-run", action="store_true", help="Audit printer and print exact A/B flash plan without writing")
    ap.add_argument("--no-reboot", action="store_true", help="Flash, verify MD5, and arm one-shot trial without rebooting")
    ap.add_argument("--persist", action="store_true", help="After verified trial boot, persist boot_normal to the new slot")
    ap.add_argument("--persist-only", action="store_true", help="Persist boot_normal to the currently running verified Phase 3 slot")
    ap.add_argument("--wait-timeout", type=int, default=90, help="Post-reboot verification timeout in seconds (default: 90)")
    args = ap.parse_args()

    ssh_pubkey_path = None
    if args.ssh_pubkey:
        ssh_pubkey_path = Path(args.ssh_pubkey).resolve()
        validate_ssh_pubkey_file(ssh_pubkey_path)

    overrides_path = None
    if args.overrides:
        overrides_path = Path(args.overrides).resolve()
        if not overrides_path.is_file():
            sys.exit(f"ERROR: --overrides file not found: {overrides_path}")

    print(f"==> Probing {args.user}@{args.host}:{args.port} (read-only)...")
    info = probe_printer(args.host, args.user, args.port)

    if args.persist_only:
        return persist_active_slot(args.host, args.user, args.port, info)

    if info["print_state"] in ("printing", "paused"):
        sys.exit(f"ABORT: printer is currently {info['print_state']}! Never flash during a print.")

    active_name = detect_active_slot(info["cmdline"])
    active = SLOTS[active_name]
    target = select_target_slot(active_name)

    # Verify target slot is NOT mounted and /dev/by-name matches expected mmcblk0 partitions
    if target.rootfs_dev in info["mounts"]:
        sys.exit(f"ABORT: target rootfs {target.rootfs_dev} appears in /proc/mounts!")
    if info["by_name"].get(target.rootfs_part) != target.rootfs_dev:
        sys.exit(f"ABORT: /dev/by-name/{target.rootfs_part} -> {info['by_name'].get(target.rootfs_part)!r} != {target.rootfs_dev}")
    if info["by_name"].get(target.boot_part) != target.boot_dev:
        sys.exit(f"ABORT: /dev/by-name/{target.boot_part} -> {info['by_name'].get(target.boot_part)!r} != {target.boot_dev}")

    rootfs_path = Path(args.rootfs)
    boot_path = Path(args.boot_slot_a if target.name == "A" else args.boot_slot_b)
    if not rootfs_path.is_file():
        sys.exit(f"ERROR: rootfs image not found: {rootfs_path}")
    if not boot_path.is_file():
        sys.exit(f"ERROR: Slot {target.name} boot.img not found: {boot_path}")

    verify_bootimg_targets_slot(boot_path, target)

    rootfs_bytes = rootfs_path.stat().st_size
    boot_bytes = boot_path.stat().st_size
    rootfs_md5 = md5_file(rootfs_path)
    boot_md5 = md5_file(boot_path)

    # When already running Phase 3 on active slot, update boot_safe to active proven slot!
    # When migrating from Phase 1 (5.4.61 on Slot B), keep existing boot_safe intact.
    new_boot_safe = format_boot_cmd(active) if info["os_id"] == "k2os" else info["boot_safe"]
    trial_cmd = format_oneshot_trial(target)

    print(f"=== K2-OpenKlipper Phase 3 A/B OS Deployment Plan ===")
    print(f"  Active slot:   Slot {active.name} ({active.boot_part}/{active.rootfs_part}, os={info['os_id'] or 'openwrt'}, kernel={info['uname_r']})")
    print(f"  Target slot:   Slot {target.name} ({target.boot_part} -> {target.boot_dev}, {target.rootfs_part} -> {target.rootfs_dev})")
    print(f"  Print state:   {info['print_state']} (idle)")
    print(f"  RootFS image:  {rootfs_path} ({rootfs_bytes / (1024*1024):.2f} MiB, MD5={rootfs_md5})")
    print(f"  Kernel image:  {boot_path} ({boot_bytes / (1024*1024):.2f} MiB, MD5={boot_md5})")
    print(f"  boot_safe:     {new_boot_safe}")
    print(f"  boot_normal:   {trial_cmd}  [one-shot trial]")
    if args.persist:
        print(f"  Post-verify:   will persist boot_normal -> {format_boot_cmd(target)} after healthy boot")

    if args.dry_run:
        print("\n[DRY-RUN] No writes performed.")
        return 0

    stage_missing_prereqs(
        args.host,
        args.user,
        args.port,
        info,
        ssh_pubkey_path=ssh_pubkey_path,
        overrides_path=overrides_path,
    )

    print(f"==> Streaming RootFS ({rootfs_bytes / (1024*1024):.2f} MiB) to /dev/by-name/{target.rootfs_part}...")
    r1 = run_ssh(args.host, args.user, args.port, f"dd of=/dev/by-name/{target.rootfs_part} bs=1M conv=fsync", stdin_path=rootfs_path)
    if r1.returncode != 0:
        sys.exit(f"ERROR: rootfs flash failed:\n{r1.stderr}")

    print(f"==> Streaming Kernel ({boot_bytes / (1024*1024):.2f} MiB) to /dev/by-name/{target.boot_part}...")
    r2 = run_ssh(args.host, args.user, args.port, f"dd of=/dev/by-name/{target.boot_part} bs=1M conv=fsync", stdin_path=boot_path)
    if r2.returncode != 0:
        sys.exit(f"ERROR: kernel flash failed:\n{r2.stderr}")

    print("==> Verifying page-cache-dropped eMMC readback MD5 checksums...")
    verify_script = f"""
set -e
sync
echo 3 > /proc/sys/vm/drop_caches
RB_SQFS=$(head -c {rootfs_bytes} /dev/by-name/{target.rootfs_part} | md5sum | awk '{{print $1}}')
RB_BOOT=$(head -c {boot_bytes} /dev/by-name/{target.boot_part} | md5sum | awk '{{print $1}}')
echo "Readback {target.rootfs_part} MD5: $RB_SQFS (expected {rootfs_md5})"
echo "Readback {target.boot_part}   MD5: $RB_BOOT (expected {boot_md5})"
[ "$RB_SQFS" = "{rootfs_md5}" ] || {{ echo "ABORT: {target.rootfs_part} MD5 mismatch!"; exit 1; }}
[ "$RB_BOOT" = "{boot_md5}" ] || {{ echo "ABORT: {target.boot_part} MD5 mismatch!"; exit 1; }}
"""
    r3 = run_ssh(args.host, args.user, args.port, verify_script)
    if r3.returncode != 0:
        sys.exit(f"ERROR: eMMC readback MD5 verification failed!\n{r3.stdout}\n{r3.stderr}")
    print(r3.stdout.strip())

    print(f"==> Arming boot_safe (Slot {active.name}) and one-shot trial boot_normal (Slot {target.name})...")
    arm_script = f"""
set -e
fw_setenv bootdelay 2
fw_setenv boot_safe {shlex.quote(new_boot_safe)}
fw_setenv boot_normal {shlex.quote(trial_cmd)}
ACT_SAFE=$(fw_printenv -n boot_safe)
ACT_NORM=$(fw_printenv -n boot_normal)
echo "boot_safe=$ACT_SAFE"
echo "boot_normal=$ACT_NORM"
[ "$ACT_SAFE" = {shlex.quote(new_boot_safe)} ] || {{ echo "ABORT: boot_safe mismatch!"; exit 1; }}
[ "$ACT_NORM" = {shlex.quote(trial_cmd)} ] || {{ echo "ABORT: boot_normal mismatch!"; exit 1; }}
sync
"""
    r4 = run_ssh(args.host, args.user, args.port, arm_script)
    if r4.returncode != 0:
        sys.exit(f"ERROR: arming U-Boot env failed:\n{r4.stdout}\n{r4.stderr}")
    print(r4.stdout.strip())

    if args.no_reboot:
        print("\nFlashed, verified, and armed (--no-reboot specified). Reboot printer when ready.")
        return 0

    print(f"==> Rebooting {args.host} into one-shot trial Slot {target.name}...")
    r5 = run_ssh(args.host, args.user, args.port, "sync; (sleep 1 && reboot) </dev/null >/dev/null 2>&1 &")
    if r5.returncode != 0:
        sys.exit(f"ERROR: failed to trigger reboot:\n{r5.stderr}")

    post = wait_for_post_reboot(args.host, args.user, args.port, target, timeout_s=args.wait_timeout)
    print(f"\n=== Slot {target.name} Trial Boot VERIFIED HEALTHY! ===")
    print(f"  OS / Kernel:  {post['os_id']} / {post['uname_r']} (PID 1: {post['pid1']}, CPUs: {post.get('cpu_online') or '?'}/{post.get('cpu_present') or '?'})")
    print(f"  Klipper:      {post['klippy_state']} | Moonraker warnings={post['mr_warnings']} failed={post['mr_failed']}")
    print(f"  U-Boot env:   boot_normal={post['boot_normal']} | boot_safe={post['boot_safe']}")

    if args.persist:
        return persist_active_slot(args.host, args.user, args.port, post)

    print(f"\nRun with --persist-only once satisfied to make Slot {target.name} the default boot slot.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
