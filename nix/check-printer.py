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
import re
import shutil
import subprocess
import sys

# Pure POSIX /bin/sh + BusyBox remote audit (zero remote Python required on K2OS).
REMOTE_AUDIT = r"""
PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export PATH
sec() { printf '\n<<<OKL_AUDIT:%s>>>\n' "$1"; }

sec OS_RELEASE
cat /etc/os-release 2>/dev/null || true
sec PID1
cat /proc/1/comm 2>/dev/null || true
sec CMDLINE
cat /proc/cmdline 2>/dev/null || true
sec IDENTITY
printf 'model=%s\n' "$(get_sn_mac.sh model 2>/dev/null || true)"
printf 'board=%s\n' "$(get_sn_mac.sh board 2>/dev/null || true)"
printf 'structure_version=%s\n' "$(get_sn_mac.sh structure_version 2>/dev/null || true)"
sec UBOOT
printf 'firmware=%s\n' "$(fw_printenv -n version 2>/dev/null || true)"
printf 'boot_normal=%s\n' "$(fw_printenv -n boot_normal 2>/dev/null || true)"
printf 'boot_safe=%s\n' "$(fw_printenv -n boot_safe 2>/dev/null || true)"
printf 'boot_partition=%s\n' "$(fw_printenv -n boot_partition 2>/dev/null || true)"
printf 'root_partition=%s\n' "$(fw_printenv -n root_partition 2>/dev/null || true)"
sec KERNEL
uname -a 2>/dev/null || true
sec UPTIME
uptime 2>/dev/null || true
sec IMAGE_RELEASE
cat /etc/k2-openklipper-image-release 2>/dev/null || true
sec MEMINFO
cat /proc/meminfo 2>/dev/null || true
sec ZRAM_ALGO
cat /sys/block/zram0/comp_algorithm 2>/dev/null || true
sec SOC_TEMP
cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || true
sec CPU_FREQ
cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || true
sec CPU_ONLINE
printf 'online=%s\n' "$(cat /sys/devices/system/cpu/online 2>/dev/null || true)"
printf 'present=%s\n' "$(cat /sys/devices/system/cpu/present 2>/dev/null || true)"
sec MMC_STAT
cat /sys/block/mmcblk0/stat 2>/dev/null || true
sec FORKS
p1=$(awk '/^processes / {print $2}' /proc/stat 2>/dev/null || true)
if [ -n "$p1" ]; then
  sleep 2
  p2=$(awk '/^processes / {print $2}' /proc/stat 2>/dev/null || true)
  printf '%s %s\n' "$p1" "$p2"
fi
sec DF_SPACE
if [ -d /mnt/UDISK ]; then
  df -Pk /mnt/UDISK 2>/dev/null | awk 'NR==2 {print "udisk_kb=" $4}'
fi
if [ -d /overlay ]; then
  df -Pk /overlay 2>/dev/null | awk 'NR==2 {print "overlay_kb=" $4}'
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
sec OKL_VERSION
for vp in /opt/k2-openklipper/VERSION /mnt/UDISK/k2-mainline-20260729-v62/VERSION; do
  if [ -f "$vp" ]; then
    cat "$vp"
    break
  fi
done
sec BED_MESH
for p in /mnt/UDISK/printer_data_mainline/config/printer.cfg /mnt/UDISK/printer_data/config/printer.cfg; do
  if [ -f "$p" ]; then
    printf 'SOURCE:%s\n' "$p"
    grep '^#\*#' "$p" 2>/dev/null || true
    break
  fi
done
sec NET_BRIEF
ip -4 -o addr show 2>/dev/null | awk '$2 ~ /^(eth0|wlan0)$/ { print $2, $4 }'
sec WLAN_LINK
iw dev wlan0 link 2>/dev/null || true
sec CAMERAS
if [ -d /dev/v4l/by-id ]; then
  ls -1 /dev/v4l/by-id 2>/dev/null || true
fi
sec S6_SERVICES
if [ -d /run/service ]; then
  for p in /run/service/*; do
    [ -d "$p" ] || continue
    name=$(basename "$p")
    case "$name" in .*) continue ;; esac
    st=$(s6-svstat "$p" 2>/dev/null || echo "")
    printf '%s:%s\n' "$name" "$st"
  done
fi
sec K2BUSD_PING
if [ -S /var/run/k2busd.sock ]; then
  /usr/bin/k2busd ctl --socket /var/run/k2busd.sock ping 2>/dev/null || true
fi
sec IRQ_AFFINITY
while IFS= read -r ln; do
  case "$ln" in
    *" ttyS2"|*" ttyS3"|*" ttyS5"|*" eth0"|*" sunxi-mmc")
      irq=$(printf '%s\n' "$ln" | awk -F: '{gsub(/^[ \t]+/, "", $1); print $1}')
      dev=$(printf '%s\n' "$ln" | awk '{print $NF}')
      aff=$(cat "/proc/irq/$irq/smp_affinity" 2>/dev/null || true)
      printf '%s(irq%s)=%s\n' "$dev" "$irq" "$aff"
      ;;
  esac
done < /proc/interrupts 2>/dev/null || true
sec PS_W
ps w 2>/dev/null || true
sec HOSTS_SINKHOLE
if grep -q 'BEGIN K2-OPENKLIPPER SINKHOLE' /etc/hosts 2>/dev/null; then
  echo 1
else
  echo 0
fi
sec SSH_KEYS
if [ -r /etc/dropbear/authorized_keys ]; then
  awk '/^[ \t]*(ssh-(ed25519|rsa|dss)|ecdsa-sha2-nistp(256|384|521)|sk-(ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)[ \t]+[A-Za-z0-9+\/=]+/ {c++} END {print c+0}' /etc/dropbear/authorized_keys
else
  echo 0
fi
sec END
"""


def parse_remote_audit(raw: str) -> dict:
    sections: dict[str, str] = {}
    parts = re.split(r"(?:^|\n)<<<OKL_AUDIT:([A-Z0-9_]+)>>>\n", raw)
    for idx in range(1, len(parts) - 1, 2):
        sections[parts[idx]] = parts[idx + 1]

    out: dict = {}
    os_rel = sections.get("OS_RELEASE", "")
    m_id = re.search(r'^ID="?([^"\n]+)"?', os_rel, re.M)
    m_pretty = re.search(r'^PRETTY_NAME="?([^"\n]+)"?', os_rel, re.M)
    out["os_id"] = m_id.group(1) if m_id else "openwrt"
    out["os_pretty"] = m_pretty.group(1) if m_pretty else "OpenWrt"
    out["is_phase3"] = out["os_id"] == "k2os"
    out["pid1"] = sections.get("PID1", "").strip()

    cmdline = sections.get("CMDLINE", "").strip()
    m_root = re.search(r"\broot=(/dev/mmcblk0p([67]))\b", cmdline)
    out["active_root_dev"] = m_root.group(1) if m_root else "unknown"
    out["active_slot"] = (
        "A" if (m_root and m_root.group(2) == "6")
        else ("B" if (m_root and m_root.group(2) == "7") else "unknown")
    )

    ident = {}
    for ln in sections.get("IDENTITY", "").splitlines():
        if "=" in ln:
            k, v = ln.split("=", 1)
            ident[k.strip()] = v.strip()
    out["model"] = ident.get("model") or "unknown"
    out["board"] = ident.get("board") or "unknown"
    out["structure_version"] = ident.get("structure_version") or "unknown"

    uboot = {}
    for ln in sections.get("UBOOT", "").splitlines():
        if "=" in ln:
            k, v = ln.split("=", 1)
            uboot[k.strip()] = v.strip()
    out["firmware"] = uboot.get("firmware") or "unknown"
    out["boot_normal"] = uboot.get("boot_normal", "")
    out["boot_safe"] = uboot.get("boot_safe", "")
    out["boot_partition"] = uboot.get("boot_partition") or "unknown"
    out["root_partition"] = uboot.get("root_partition") or "unknown"
    out["kernel"] = sections.get("KERNEL", "").strip()
    out["uptime"] = sections.get("UPTIME", "").strip()
    out["image_release"] = " ".join(
        ln.strip() for ln in sections.get("IMAGE_RELEASE", "").splitlines() if ln.strip()
    )

    meminfo: dict[str, int] = {}
    for ln in sections.get("MEMINFO", "").splitlines():
        toks = ln.split()
        if len(toks) >= 2 and toks[1].isdigit():
            meminfo[toks[0].rstrip(":")] = int(toks[1])
    out["mem_total_mb"] = meminfo.get("MemTotal", 0) // 1024
    out["mem_avail_mb"] = meminfo.get("MemAvailable", 0) // 1024
    out["swap_total_mb"] = meminfo.get("SwapTotal", 0) // 1024
    out["swap_used_mb"] = (meminfo.get("SwapTotal", 0) - meminfo.get("SwapFree", 0)) // 1024
    out["zram_algo"] = sections.get("ZRAM_ALGO", "").strip()

    soc_raw = sections.get("SOC_TEMP", "").strip()
    out["soc_temp_c"] = round(int(soc_raw) / 1000.0, 1) if soc_raw.isdigit() else None
    freq_raw = sections.get("CPU_FREQ", "").strip()
    out["cpu_mhz"] = int(freq_raw) // 1000 if freq_raw.isdigit() else None
    cpu_online = ""
    cpu_present = ""
    for ln in sections.get("CPU_ONLINE", "").splitlines():
        if ln.startswith("online="):
            cpu_online = ln.split("=", 1)[1].strip()
        elif ln.startswith("present="):
            cpu_present = ln.split("=", 1)[1].strip()
    out["cpu_online"] = cpu_online
    out["cpu_present"] = cpu_present
    mmcstat = sections.get("MMC_STAT", "").split()
    out["emmc_writes"] = int(mmcstat[4]) if (len(mmcstat) > 6 and mmcstat[4].isdigit()) else None

    forks_toks = sections.get("FORKS", "").split()
    if len(forks_toks) == 2 and forks_toks[0].isdigit() and forks_toks[1].isdigit():
        out["forks_per_sec"] = round((int(forks_toks[1]) - int(forks_toks[0])) / 2.0, 1)
    else:
        out["forks_per_sec"] = None

    udisk_free_mb = -1
    overlay_free_mb = -1
    for ln in sections.get("DF_SPACE", "").splitlines():
        if ln.startswith("udisk_kb=") and ln.split("=", 1)[1].strip().isdigit():
            udisk_free_mb = int(ln.split("=", 1)[1].strip()) // 1024
        elif ln.startswith("overlay_kb=") and ln.split("=", 1)[1].strip().isdigit():
            overlay_free_mb = int(ln.split("=", 1)[1].strip()) // 1024
    out["udisk_free_mb"] = udisk_free_mb
    out["overlay_free_mb"] = overlay_free_mb

    print_state = "unknown"
    mr_info: dict = {}
    for port in ("7126", "7125"):
        ps_raw = sections.get(f"MR_{port}_PS", "").strip()
        si_raw = sections.get(f"MR_{port}_INFO", "").strip()
        if not ps_raw or not si_raw:
            continue
        try:
            data = json.loads(ps_raw)
            print_state = data["result"]["status"]["print_stats"]["state"]
            si = json.loads(si_raw)["result"]
            mr_info = {
                "version": si.get("moonraker_version"),
                "klippy_state": si.get("klippy_state"),
                "ws_count": si.get("websocket_count"),
                "warnings": si.get("warnings", []),
                "failed_components": si.get("failed_components", []),
            }
            break
        except Exception:
            continue
    out["print_state"] = print_state
    out["moonraker"] = mr_info
    out["ui_4409_ok"] = (sections.get("UI_4409", "").strip() == "1") if out["is_phase3"] else False
    out["okl_installed"] = sections.get("OKL_VERSION", "").strip() or "none"

    mesh_range = None
    bm_lines = sections.get("BED_MESH", "").splitlines()
    if bm_lines and bm_lines[0].startswith("SOURCE:"):
        src_p = bm_lines[0].split(":", 1)[1].strip()
        bm_txt = "\n".join(bm_lines[1:]) + "\n"
        m = re.search(r"#\*# \[bed_mesh default\].*?#\*# points =\n((?:#\*#[ \t]+[-\d., \t]+\n)+)", bm_txt, re.S)
        if m:
            vals = [float(x) for x in re.findall(r"[-+]?\d+\.\d+", m.group(1))]
            if vals:
                mesh_range = {
                    "source": src_p,
                    "min": round(min(vals), 3),
                    "max": round(max(vals), 3),
                    "span": round(max(vals) - min(vals), 3),
                }
    out["bed_mesh_range"] = mesh_range

    out["net_brief"] = sections.get("NET_BRIEF", "").strip()
    m_ssid = re.search(r"SSID:\s*(.+)", sections.get("WLAN_LINK", ""))
    out["wlan_ssid"] = m_ssid.group(1).strip() if m_ssid else ""
    out["cameras"] = sorted(ln.strip() for ln in sections.get("CAMERAS", "").splitlines() if ln.strip())

    s6_services: dict[str, str] = {}
    for ln in sections.get("S6_SERVICES", "").splitlines():
        if ":" in ln:
            name, st = ln.split(":", 1)
            st = st.strip()
            s6_services[name.strip()] = "up" if st.startswith("up ") else ("down" if st.startswith("down ") else st)
    out["s6_services"] = s6_services
    out["k2busd_ping"] = sections.get("K2BUSD_PING", "").strip()

    irq_aff: dict[str, str] = {}
    for ln in sections.get("IRQ_AFFINITY", "").splitlines():
        if "=" in ln:
            k, v = ln.split("=", 1)
            irq_aff[k.strip()] = v.strip()
    out["irq_affinity"] = irq_aff

    ps_out = sections.get("PS_W", "")
    daemons = []
    for name in (
        "app-server", "web-server", "wifi-server", "master-server",
        "upgrade-server", "Monitor", "display-server", "audio-server", "webrtc",
    ):
        for line in ps_out.splitlines():
            if "webrtc_local" in line or "grep" in line:
                continue
            if re.search(r"(^|/)%s(\s|$)" % re.escape(name), line):
                daemons.append(name)
                break
    out["creality_daemons_running"] = daemons
    out["klipper_process"] = (
        "k2host" if "k2host" in ps_out
        else ("k2klippy" if "k2klippy" in ps_out
              else ("klippy.py" if "klippy.py" in ps_out else "none"))
    )
    out["hosts_sinkhole"] = sections.get("HOSTS_SINKHOLE", "").strip() == "1"
    ak_raw = sections.get("SSH_KEYS", "").strip()
    out["ssh_authorized_keys"] = int(ak_raw) if ak_raw.isdigit() else 0
    return out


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
    return parse_remote_audit(res.stdout)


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
    cpu_smp = ""
    if info.get("cpu_online") or info.get("cpu_present"):
        cpu_smp = f" | CPUs online={info.get('cpu_online') or '?'} (present={info.get('cpu_present') or '?'})"
    print(f"  CPU / Thermal:      {info.get('cpu_mhz')} MHz | SoC {info.get('soc_temp_c')} C{cpu_smp} | "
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
        wlan_up = s6.get("net-wlan0") == "up"
        up_svcs = [k for k, v in s6.items() if v == "up"]
        parked_svcs = [k for k, v in s6.items() if v != "up" and k == "net-eth0" and wlan_up]
        down_svcs = [
            k for k, v in s6.items()
            if v != "up" and k != "tune-irq" and k not in parked_svcs
        ]
        print(f"  s6 Services:        {len(up_svcs)} up ({', '.join(up_svcs)})"
              + (f" | parked: {', '.join(parked_svcs)}" if parked_svcs else "")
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
        if info.get("cpu_present") and info.get("cpu_online") and info["cpu_online"] != info["cpu_present"]:
            warnings.append(
                f"SMP DEGRADED: online CPUs '{info['cpu_online']}' != present '{info['cpu_present']}' "
                f"(secondary CPU failed to come online!)"
            )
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
    ap.add_argument("--host", default="k2plus.localdomain", help="Printer IP/hostname (default: k2plus.localdomain)")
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
