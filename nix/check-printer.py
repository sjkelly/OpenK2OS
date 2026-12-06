#!/usr/bin/env python3
"""Read-only pre-flight audit of a live Creality K2 / K2 Plus over SSH.

Does NOT modify anything on the printer. Authentication uses your SSH keys by
default; set K2_PASSWORD in the environment to authenticate via sshpass -e.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys

REMOTE_AUDIT = r"""
python3 - <<'PY'
import glob, json, os, re, shutil, subprocess, urllib.request

def sh(cmd):
    try:
        return subprocess.check_output(cmd, shell=True, stderr=subprocess.DEVNULL, text=True).strip()
    except Exception:
        return ""

out = {}
try:
    with open("/mnt/UDISK/printer_data/config/printer.cfg") as f:
        cfg_text = f.read()
except Exception:
    cfg_text = ""

out["model"] = re.sub(r"[^A-Z0-9]", "", cfg_text.splitlines()[0]) if cfg_text else "unknown"
out["board"] = sh("get_sn_mac.sh board")
out["structure_version"] = sh("get_sn_mac.sh structure_version")
out["firmware"] = sh("fw_printenv -n version") or "unknown"
out["boot_partition"] = sh("fw_printenv -n boot_partition") or "unknown"
out["root_partition"] = sh("fw_printenv -n root_partition") or "unknown"
rel_path = "/etc/k2-openklipper-image-release"
if os.path.isfile(rel_path):
    out["stripped_image"] = " ".join(l.strip() for l in open(rel_path).read().splitlines() if l.strip())
else:
    out["stripped_image"] = ""
out["kernel"] = sh("uname -a")
out["glibc"] = sorted(os.path.basename(p) for p in glob.glob("/lib/libc-*.so"))

# Free disk space
st_udisk = os.statvfs("/mnt/UDISK") if os.path.exists("/mnt/UDISK") else None
out["udisk_free_mb"] = int((st_udisk.f_bavail * st_udisk.f_frsize) / (1024 * 1024)) if st_udisk else -1
st_ovl = os.statvfs("/overlay") if os.path.exists("/overlay") else None
out["overlay_free_mb"] = int((st_ovl.f_bavail * st_ovl.f_frsize) / (1024 * 1024)) if st_ovl else -1

# Print state via Moonraker
print_state = "unknown"
for port in (7126, 7125):
    try:
        u = f"http://127.0.0.1:{port}/printer/objects/query?print_stats"
        data = json.load(urllib.request.urlopen(u, timeout=2))
        print_state = data["result"]["status"]["print_stats"]["state"]
        break
    except Exception:
        pass
out["print_state"] = print_state

# Installed K2-OpenKlipper
ver_path = "/mnt/UDISK/k2-mainline-20260729-v62/VERSION"
out["okl_installed"] = open(ver_path).read().strip() if os.path.isfile(ver_path) else "none"

# Overlay shadow check (detect k2-improvements / Entware / custom init scripts)
shadow = []
for base in ("/overlay/upper/etc/init.d", "/overlay/upper/etc/nginx", "/overlay/upper/opt"):
    if os.path.exists(base):
        for root, dirs, files in os.walk(base):
            for name in sorted(files):
                shadow.append(os.path.join(root, name).replace("/overlay/upper", ""))
out["overlay_shadow"] = shadow[:40]
out["has_entware_or_k2imp"] = any(
    s in ("/etc/init.d/unslung", "/etc/init.d/klipper", "/etc/init.d/moonraker") or s.startswith("/opt/")
    for s in shadow
)

# Stock cutter calibration & CFS
m_cut = re.findall(r"^#\*#\s*cut_pos_x\s*=\s*([-\d.]+)", cfg_text, re.M)
out["stock_cut_pos_x"] = m_cut[-1] if m_cut else None
m_cfs = re.search(r"mb_addr_table_uniids\s*=\s*\n((?:#\*#[ \t]+0x[^\n]*\n)+)", cfg_text)
cfs_count = 0
if m_cfs:
    for line in m_cfs.group(1).splitlines():
        b = re.findall(r"0x([0-9A-Fa-f]{2})", line)
        if len(b) == 12 and any(x != "00" for x in b):
            cfs_count += 1
out["cfs_uniids_count"] = cfs_count

# Bed mesh deviation from active SAVE_CONFIG (mainline first, then stock)
mesh_range = None
for p in ("/mnt/UDISK/printer_data_mainline/config/printer.cfg", "/mnt/UDISK/printer_data/config/printer.cfg"):
    if not os.path.isfile(p):
        continue
    txt = open(p).read()
    m = re.search(r"#\*# \[bed_mesh default\].*?#\*# points =\n((?:#\*#[ \t]+[-\d., \t]+\n)+)", txt, re.S)
    if m:
        vals = [float(x) for x in re.findall(r"[-+]?\d+\.\d+", m.group(1))]
        if vals:
            mesh_range = {"source": p, "min": round(min(vals), 3), "max": round(max(vals), 3), "span": round(max(vals) - min(vals), 3)}
            break
out["bed_mesh_range"] = mesh_range

# Creality daemons currently running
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

# Hardening indicators
out["wifi_open_enabled"] = bool(glob.glob("/etc/rc.d/S*wifi-open"))
try:
    sys_cfg = open("/etc/config/system").read()
    out["ntp_servers"] = re.findall(r"list\s+server\s+(\S+)", sys_cfg)
except Exception:
    out["ntp_servers"] = []
try:
    out["hosts_sinkhole"] = "BEGIN K2-OPENKLIPPER SINKHOLE" in open("/etc/hosts").read()
except Exception:
    out["hosts_sinkhole"] = False

# Dropbear SSH key & password-auth state
key_pat = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)
ak_count = 0
try:
    with open("/etc/dropbear/authorized_keys") as f:
        for line in f:
            s = line.strip()
            if s and not s.startswith("#") and key_pat.match(s):
                ak_count += 1
except Exception:
    pass
out["ssh_authorized_keys"] = ak_count
db_pass = "on"
db_root_pass = "on"
try:
    db_cfg = open("/etc/config/dropbear").read()
    m_pa = re.findall(r"(?m)^\s+option\s+PasswordAuth\s+['\"]?([^'\"\s]+)['\"]?", db_cfg)
    if m_pa:
        db_pass = m_pa[-1]
    m_rpa = re.findall(r"(?m)^\s+option\s+RootPasswordAuth\s+['\"]?([^'\"\s]+)['\"]?", db_cfg)
    if m_rpa:
        db_root_pass = m_rpa[-1]
except Exception:
    pass
out["ssh_password_auth"] = db_pass
out["ssh_root_password_auth"] = db_root_pass

print(json.dumps(out, indent=2))
PY
"""


def ssh_base_cmd(host: str, user: str, port: int) -> list[str]:
    cmd = []
    if os.environ.get("K2_PASSWORD"):
        if not shutil.which("sshpass"):
            sys.exit("ERROR: K2_PASSWORD is set but sshpass is not installed")
        cmd.extend(["sshpass", "-e"])
    cmd.extend([
        "ssh",
        "-p", str(port),
        "-o", "ControlMaster=no",
        "-o", "ControlPath=none",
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
    print(f"=== K2 Pre-Flight Audit ({host}) [READ-ONLY] ===")
    print(f"  Model / Board:      {info['model']} / {info['board']} (structure_version={info['structure_version']})")
    print(f"  Creality Firmware:  {info['firmware']} (slot: {info['boot_partition']} / {info['root_partition']})")
    if info.get("stripped_image"):
        print(f"  Stripped RootFS:    {info['stripped_image']}")
    print(f"  glibc:              {', '.join(info['glibc']) or 'unknown'}")
    print(f"  K2-OpenKlipper:     {info['okl_installed']}")
    print(f"  Print State:        {info['print_state']}")
    print(f"  Free Space:         /mnt/UDISK={info['udisk_free_mb']} MiB, /overlay={info['overlay_free_mb']} MiB")
    print(f"  Cutter / CFS:       cut_pos_x={info['stock_cut_pos_x']}, CFS boxes={info['cfs_uniids_count']}")

    mesh = info.get("bed_mesh_range")
    if mesh:
        warn = " [WARNING: exceeds 0.35 mm guard -> mechanically tram bed!]" if mesh["span"] > 0.35 else " [OK]"
        print(f"  Bed Mesh Span:      {mesh['min']:+.3f} .. {mesh['max']:+.3f} mm (span {mesh['span']:.3f} mm){warn}")

    print(f"  Creality Daemons:   {', '.join(info['creality_daemons_running']) or 'NONE (clean)'}")
    print(f"  De-Creality State:  wifi-open={'enabled' if info['wifi_open_enabled'] else 'off'}, "
          f"sinkhole={'active' if info['hosts_sinkhole'] else 'off'}, "
          f"NTP={', '.join(info['ntp_servers']) or 'unknown'}")
    print(f"  Dropbear SSH:       authorized_keys={info.get('ssh_authorized_keys', 0)}, "
          f"PasswordAuth={info.get('ssh_password_auth', 'unknown')}, "
          f"RootPasswordAuth={info.get('ssh_root_password_auth', 'unknown')}")

    warnings = []
    if info["print_state"] in ("printing", "paused"):
        warnings.append(f"BLOCKER: printer is currently {info['print_state']}!")
    if info["udisk_free_mb"] < 200:
        warnings.append(f"BLOCKER: /mnt/UDISK has only {info['udisk_free_mb']} MiB free (need >= 200 MiB)")
    if info["firmware"] not in ("1.1.7.0", "1.1.8.0"):
        warnings.append(f"UPGRADE RECOMMENDED: stock firmware is {info['firmware']} (recommended: flash 1.1.8.0 via USB first)")
    if info["has_entware_or_k2imp"]:
        warnings.append("STALE OVERLAY DETECTED: Entware / k2-improvements files found in /overlay/upper "
                        "(Factory Reset or clear stale overlay after flashing 1.1.8.0)")
    if info["overlay_shadow"]:
        print(f"  Overlay Shadow ({len(info['overlay_shadow'])} files): {', '.join(info['overlay_shadow'][:8])}"
              + (" ..." if len(info["overlay_shadow"]) > 8 else ""))

    if warnings:
        print("\n=== Warnings / Blockers ===")
        for w in warnings:
            print(f"  - {w}")
    else:
        print("\nStatus: READY FOR DEPLOY")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="192.168.1.146", help="Printer IP/hostname")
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
