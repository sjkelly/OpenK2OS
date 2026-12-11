#!/usr/bin/env python3
"""Read-only health & pre-flight audit of a live Creality K2 / K2 Plus over SSH.

Supports both Phase 3 K2-OpenKlipper OS (ID=k2os, mainline 6.18+, s6-svscan)
and Phase 1 OpenWrt installations. Does NOT modify anything on the printer.

Authentication uses your SSH keys by default; set K2_PASSWORD in the
environment to authenticate via sshpass -e.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys

REMOTE_AUDIT = r"""
python3 - <<'PY'
import glob, json, os, re, subprocess, time, urllib.request

def sh(cmd):
    try:
        return subprocess.check_output(cmd, shell=True, stderr=subprocess.DEVNULL, text=True).strip()
    except Exception:
        return ""

def read_text(path):
    try:
        with open(path) as f:
            return f.read()
    except Exception:
        return ""

out = {}

# Detect Phase 3 (ID=k2os) vs Phase 1 (OpenWrt)
os_rel = read_text("/etc/os-release")
m_id = re.search(r'^ID="?([^"\n]+)"?', os_rel, re.M)
m_pretty = re.search(r'^PRETTY_NAME="?([^"\n]+)"?', os_rel, re.M)
out["os_id"] = m_id.group(1) if m_id else "openwrt"
out["os_pretty"] = m_pretty.group(1) if m_pretty else "OpenWrt"
out["is_phase3"] = (out["os_id"] == "k2os")
out["pid1"] = read_text("/proc/1/comm").strip()

cmdline = read_text("/proc/cmdline").strip()
m_root = re.search(r"\broot=(/dev/mmcblk0p([67]))\b", cmdline)
out["active_root_dev"] = m_root.group(1) if m_root else "unknown"
out["active_slot"] = "A" if (m_root and m_root.group(2) == "6") else ("B" if (m_root and m_root.group(2) == "7") else "unknown")

out["model"] = sh("get_sn_mac.sh model") or "unknown"
out["board"] = sh("get_sn_mac.sh board") or "unknown"
out["structure_version"] = sh("get_sn_mac.sh structure_version") or "unknown"
out["firmware"] = sh("fw_printenv -n version") or "unknown"
out["boot_normal"] = sh("fw_printenv -n boot_normal")
out["boot_safe"] = sh("fw_printenv -n boot_safe")
out["boot_partition"] = sh("fw_printenv -n boot_partition") or "unknown"
out["root_partition"] = sh("fw_printenv -n root_partition") or "unknown"
out["kernel"] = sh("uname -a")
out["uptime"] = sh("uptime")

rel_path = "/etc/k2-openklipper-image-release"
if os.path.isfile(rel_path):
    out["image_release"] = " ".join(l.strip() for l in read_text(rel_path).splitlines() if l.strip())
else:
    out["image_release"] = ""

# Memory / swap / thermal / CPU / eMMC / fork-rate (2s sample)
meminfo = {}
for ln in read_text("/proc/meminfo").splitlines():
    parts = ln.split()
    if len(parts) >= 2:
        meminfo[parts[0].rstrip(":")] = int(parts[1])
out["mem_total_mb"] = meminfo.get("MemTotal", 0) // 1024
out["mem_avail_mb"] = meminfo.get("MemAvailable", 0) // 1024
out["swap_total_mb"] = meminfo.get("SwapTotal", 0) // 1024
out["swap_used_mb"] = (meminfo.get("SwapTotal", 0) - meminfo.get("SwapFree", 0)) // 1024
out["zram_algo"] = read_text("/sys/block/zram0/comp_algorithm").strip()

soc_raw = read_text("/sys/class/thermal/thermal_zone0/temp").strip()
out["soc_temp_c"] = round(int(soc_raw) / 1000.0, 1) if soc_raw.isdigit() else None
freq_raw = read_text("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq").strip()
out["cpu_mhz"] = int(freq_raw) // 1000 if freq_raw.isdigit() else None
mmcstat = read_text("/sys/block/mmcblk0/stat").split()
out["emmc_writes"] = int(mmcstat[4]) if len(mmcstat) > 6 else None

def read_procs():
    for ln in read_text("/proc/stat").splitlines():
        if ln.startswith("processes "):
            return int(ln.split()[1])
    return None

p1 = read_procs()
if p1 is not None:
    time.sleep(2.0)
    p2 = read_procs()
    out["forks_per_sec"] = round((p2 - p1) / 2.0, 1) if p2 is not None else None
else:
    out["forks_per_sec"] = None

# Free disk space
st_udisk = os.statvfs("/mnt/UDISK") if os.path.exists("/mnt/UDISK") else None
out["udisk_free_mb"] = int((st_udisk.f_bavail * st_udisk.f_frsize) / (1024 * 1024)) if st_udisk else -1
st_ovl = os.statvfs("/overlay") if os.path.exists("/overlay") else None
out["overlay_free_mb"] = int((st_ovl.f_bavail * st_ovl.f_frsize) / (1024 * 1024)) if st_ovl else -1

# Print state & Moonraker health
print_state = "unknown"
mr_info = {}
for port in (7126, 7125):
    try:
        u = f"http://127.0.0.1:{port}/printer/objects/query?print_stats"
        data = json.load(urllib.request.urlopen(u, timeout=2))
        print_state = data["result"]["status"]["print_stats"]["state"]
        si = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/server/info", timeout=2))["result"]
        mr_info = {
            "version": si.get("moonraker_version"),
            "klippy_state": si.get("klippy_state"),
            "ws_count": si.get("websocket_count"),
            "warnings": si.get("warnings", []),
            "failed_components": si.get("failed_components", []),
        }
        break
    except Exception:
        pass
out["print_state"] = print_state
out["moonraker"] = mr_info
ui_4409_ok = False
if out["is_phase3"]:
    try:
        with urllib.request.urlopen("http://127.0.0.1:4409/", timeout=2) as r_ui:
            ui_4409_ok = (r_ui.status == 200)
    except Exception:
        pass
out["ui_4409_ok"] = ui_4409_ok

# Installed K2-OpenKlipper version
for vp in ("/opt/k2-openklipper/VERSION", "/mnt/UDISK/k2-mainline-20260729-v62/VERSION"):
    if os.path.isfile(vp):
        out["okl_installed"] = read_text(vp).strip()
        break
else:
    out["okl_installed"] = "none"

# Bed mesh deviation from active SAVE_CONFIG
mesh_range = None
for p in ("/mnt/UDISK/printer_data_mainline/config/printer.cfg", "/mnt/UDISK/printer_data/config/printer.cfg"):
    if not os.path.isfile(p):
        continue
    txt = read_text(p)
    m = re.search(r"#\*# \[bed_mesh default\].*?#\*# points =\n((?:#\*#[ \t]+[-\d., \t]+\n)+)", txt, re.S)
    if m:
        vals = [float(x) for x in re.findall(r"[-+]?\d+\.\d+", m.group(1))]
        if vals:
            mesh_range = {"source": p, "min": round(min(vals), 3), "max": round(max(vals), 3), "span": round(max(vals) - min(vals), 3)}
            break
out["bed_mesh_range"] = mesh_range

# Network & cameras (BusyBox ip + iproute2 compatible)
out["net_brief"] = sh("ip -4 -o addr show | awk '$2 ~ /^(eth0|wlan0)$/ { print $2, $4 }'")
out["wlan_ssid"] = ""
m_ssid = re.search(r"SSID:\s*(.+)", sh("iw dev wlan0 link"))
if m_ssid:
    out["wlan_ssid"] = m_ssid.group(1).strip()
out["cameras"] = sorted(os.listdir("/dev/v4l/by-id")) if os.path.isdir("/dev/v4l/by-id") else []

# Phase 3 s6 services, k2busd, and IRQ affinity
s6_services = {}
if os.path.isdir("/run/service"):
    for name in sorted(os.listdir("/run/service")):
        if name.startswith("."):
            continue
        p = os.path.join("/run/service", name)
        if os.path.isdir(p):
            st = sh(f"s6-svstat {p}")
            s6_services[name] = "up" if st.startswith("up ") else ("down" if st.startswith("down ") else st)
out["s6_services"] = s6_services
out["k2busd_ping"] = sh("/usr/bin/k2busd ctl --socket /var/run/k2busd.sock ping") if os.path.exists("/var/run/k2busd.sock") else ""

irq_aff = {}
for ln in read_text("/proc/interrupts").splitlines():
    m = re.match(r"^\s*(\d+):.*\s(ttyS2|ttyS3|ttyS5|eth0|sunxi-mmc)\s*$", ln)
    if m:
        irq, name = m.group(1), m.group(2)
        aff = read_text(f"/proc/irq/{irq}/smp_affinity").strip()
        irq_aff[f"{name}(irq{irq})"] = aff
out["irq_affinity"] = irq_aff

# Creality daemons check
ps_out = sh("ps w")
daemons = []
for name in ("app-server", "web-server", "wifi-server", "master-server", "upgrade-server", "Monitor", "display-server", "audio-server", "webrtc"):
    for line in ps_out.splitlines():
        if "webrtc_local" in line or "grep" in line:
            continue
        if re.search(r"(^|/)%s(\s|$)" % re.escape(name), line):
            daemons.append(name)
            break
out["creality_daemons_running"] = daemons
out["hosts_sinkhole"] = "BEGIN K2-OPENKLIPPER SINKHOLE" in read_text("/etc/hosts")

# Dropbear SSH key state
key_pat = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)
ak_count = 0
for line in read_text("/etc/dropbear/authorized_keys").splitlines():
    s = line.strip()
    if s and not s.startswith("#") and key_pat.match(s):
        ak_count += 1
out["ssh_authorized_keys"] = ak_count

print(json.dumps(out, indent=2))
PY
"""


def ssh_base_cmd(host: str, user: str, port: int) -> list[str]:
    cmd = []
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


def query_printer(host: str, user: str, port: int) -> dict:
    env = dict(os.environ)
    if env.get("K2_PASSWORD"):
        env["SSHPASS"] = env["K2_PASSWORD"]
    cmd = ssh_base_cmd(host, user, port) + [REMOTE_AUDIT]
    res = subprocess.run(cmd, env=env, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(
            f"ERROR: SSH audit failed for {user}@{host}:{port} (exit {res.returncode}).\n"
            f"Hint: configure SSH key auth or export K2_PASSWORD=<root-password>.\n"
            f"{res.stderr.strip()}"
        )
    try:
        return json.loads(res.stdout)
    except json.JSONDecodeError as e:
        sys.exit(f"ERROR: failed to parse audit JSON: {e}\nRaw output:\n{res.stdout}")


def print_report(info: dict, host: str) -> None:
    mode = "Phase 3 K2OS" if info.get("is_phase3") else "Phase 1 OpenWrt"
    print(f"=== K2-OpenKlipper Audit ({host}) [{mode}, READ-ONLY] ===")
    print(f"  OS / PID 1:         {info['os_pretty']} (PID 1: {info['pid1']})")
    print(f"  Kernel:             {info['kernel']}")
    print(f"  Model / Board:      {info['model']} / {info['board']} (structure_version={info['structure_version']})")
    print(f"  Active A/B Slot:    Slot {info['active_slot']} ({info['active_root_dev']})")
    if info.get("image_release"):
        print(f"  Image Release:      {info['image_release']}")
    print(f"  U-Boot boot_normal: {info.get('boot_normal') or '(unset)'}")
    print(f"  U-Boot boot_safe:   {info.get('boot_safe') or '(unset)'}")
    print(f"  K2-OpenKlipper:     {info['okl_installed']} | Print State: {info['print_state']}")

    mr = info.get("moonraker") or {}
    if mr:
        print(f"  Moonraker / Klippy: {mr.get('version')} | klippy={mr.get('klippy_state')} | ws={mr.get('ws_count')} | "
              f"warnings={len(mr.get('warnings', []))} failed={len(mr.get('failed_components', []))}")

    print(f"  Memory / Swap:      {info['mem_avail_mb']}/{info['mem_total_mb']} MiB free | "
          f"swap {info['swap_used_mb']}/{info['swap_total_mb']} MiB ({info.get('zram_algo') or 'none'})")
    print(f"  CPU / Thermal:      {info.get('cpu_mhz')} MHz | SoC {info.get('soc_temp_c')} C | "
          f"forks/s={info.get('forks_per_sec')} | eMMC writes={info.get('emmc_writes')}")
    print(f"  Free Space:         /mnt/UDISK={info['udisk_free_mb']} MiB, /overlay={info['overlay_free_mb']} MiB")

    if info.get("net_brief"):
        for ln in info["net_brief"].splitlines():
            print(f"  Net:                {ln}")
    if info.get("wlan_ssid"):
        print(f"  Wi-Fi SSID:         {info['wlan_ssid']}")
    if info.get("cameras"):
        print(f"  Cameras (by-id):    {', '.join(info['cameras'])}")

    if info.get("is_phase3"):
        s6 = info.get("s6_services") or {}
        up_svcs = [k for k, v in s6.items() if v == "up"]
        down_svcs = [k for k, v in s6.items() if v != "up" and k != "tune-irq"]
        print(f"  s6 Services:        {len(up_svcs)} up ({', '.join(up_svcs)})"
              + (f" | DOWN: {', '.join(down_svcs)}" if down_svcs else ""))
        print(f"  k2busd Socket:      {info.get('k2busd_ping') or 'NOT REACHABLE'}")
        if info.get("irq_affinity"):
            aff_str = ", ".join(f"{k}={v}" for k, v in info["irq_affinity"].items())
            print(f"  IRQ Affinity:       {aff_str}")

    mesh = info.get("bed_mesh_range")
    if mesh:
        print(f"  Bed Mesh Span:      {mesh['min']:+.3f} .. {mesh['max']:+.3f} mm (span {mesh['span']:.3f} mm)")

    print(f"  Creality Daemons:   {', '.join(info['creality_daemons_running']) or 'NONE (clean)'} | "
          f"sinkhole={'active' if info['hosts_sinkhole'] else 'off'} | ssh_keys={info.get('ssh_authorized_keys', 0)}")

    warnings = []
    if info["print_state"] in ("printing", "paused"):
        warnings.append(f"ACTIVE PRINT: printer is currently {info['print_state']} (do not flash/reboot!)")
    if info["udisk_free_mb"] < 200:
        warnings.append(f"LOW SPACE: /mnt/UDISK has only {info['udisk_free_mb']} MiB free")
    if info.get("is_phase3"):
        if mr.get("klippy_state") != "ready":
            warnings.append(f"KLIPPER NOT READY: {mr.get('klippy_state')}")
        if mr.get("warnings") or mr.get("failed_components"):
            warnings.append(f"MOONRAKER ISSUES: warnings={mr.get('warnings')} failed={mr.get('failed_components')}")
        if "ui_4409_ok" in info and not info.get("ui_4409_ok"):
            warnings.append("MAINSAIL UI: http://127.0.0.1:4409/ not responding")
        if not info.get("k2busd_ping"):
            warnings.append("K2BUSD: /var/run/k2busd.sock not responding")
        for k, v in (info.get("irq_affinity") or {}).items():
            if k.startswith(("ttyS2", "ttyS3")) and v != "2":
                warnings.append(f"IRQ PINNING: {k} affinity={v} (expected 2 / CPU1)")
            if k.startswith(("ttyS5", "eth0", "sunxi-mmc")) and v != "1":
                warnings.append(f"IRQ PINNING: {k} affinity={v} (expected 1 / CPU0)")
        if "run boot_safe" in (info.get("boot_normal") or ""):
            warnings.append("TRIAL MODE: boot_normal is set to one-shot trial (run deploy-os --persist-only to persist)")

    if warnings:
        print("\n=== Warnings / Notices ===")
        for w in warnings:
            print(f"  - {w}")
    else:
        print("\nStatus: HEALTHY")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="192.168.1.194", help="Printer IP/hostname (default: 192.168.1.194)")
    ap.add_argument("--user", default="root", help="SSH user (default: root)")
    ap.add_argument("--port", type=int, default=22, help="SSH port (default: 22)")
    ap.add_argument("--json", action="store_true", help="Output raw JSON")
    args = ap.parse_args()

    info = query_printer(args.host, args.user, args.port)
    if args.json:
        print(json.dumps(info, indent=2))
    else:
        print_report(info, args.host)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
