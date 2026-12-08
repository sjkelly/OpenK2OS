#!/bin/sh
# Reversible de-Creality hardening & eMMC/kernel tuning for K2 / K2 Plus OpenWrt overlay.
#
# Usage:
#   sh system/harden-open.sh apply [BACKUP_DIR]
#   sh system/harden-open.sh restore [BACKUP_DIR]
#   sh system/harden-open.sh audit
#
# Environment (for offline unit tests & SSH hardening):
#   OKL_ROOT=/tmp/sandbox          root filesystem prefix (default: /)
#   OKL_OVERLAY_UPPER=/path        overlayfs upper dir (default: /overlay/upper)
#   OKL_SSH_AUTHORIZED_KEYS=/path  optional SSH public key file to install into
#                                  /etc/dropbear/authorized_keys
#   OKL_DISABLE_SSH_PASSWORD=1     disable Dropbear password auth (ONLY allowed
#                                  when /etc/dropbear/authorized_keys has a valid key)
set -eu

SCRIPT_DIR=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
ROOT=${OKL_ROOT:-/}
if [ "$ROOT" = "/" ]; then
    LIVE=1
    ROOT_PREFIX=""
    OVERLAY_UPPER=${OKL_OVERLAY_UPPER:-/overlay/upper}
else
    LIVE=0
    ROOT_PREFIX=${ROOT%/}
    OVERLAY_UPPER=${OKL_OVERLAY_UPPER:-$ROOT_PREFIX/overlay/upper}
fi

SINK_BEGIN="# BEGIN K2-OPENKLIPPER SINKHOLE"
SINK_END="# END K2-OPENKLIPPER SINKHOLE"
SYSCTL_REL="etc/sysctl.d/99-k2-openklipper.conf"
RAM_LOGS_FLAG_REL="mnt/UDISK/.system/ram-logs"
RAM_LOGS_DIR="/tmp/okl-logs"

CREALITY_SERVICES="app webrtc mdns adbd wipe_data device_manager refresh_device_status klipper klipper_mcu dbus cron tee-supplicant"

CREALITY_BINS="
usr/bin/app-server
usr/bin/web-server
usr/bin/wifi-server
usr/bin/webrtc
usr/bin/master-server
usr/bin/upgrade-server
usr/bin/Monitor
usr/bin/display-server
usr/bin/audio-server
usr/bin/wipe_data
usr/bin/device_manager
usr/bin/cam_app
usr/bin/cam_sub_app
usr/bin/webrtc_local
usr/bin/auto_uvc.sh
usr/bin/log_main
usr/bin/report.sh
usr/bin/yolo_attention
usr/bin/ai_engine
usr/bin/EMdetection
usr/bin/cam_util
usr/bin/burn-server
usr/bin/ai_capture
usr/bin/detection
usr/bin/pit_server
usr/bin/factory_stress_test.sh
usr/bin/klipper_mcu
"

CREALITY_LIBS="
usr/lib/libcrealitycloud.so
usr/lib/libalibabacloud-oss-cpp-sdk.so
usr/lib/liboss_c_sdk.so
usr/lib/liboss_c_sdk.so.3.0.0
usr/lib/libvod_sdk.so
usr/lib/libvod_sdk.so.3.0.0
usr/lib/libai_capture.so
usr/lib/libncnn_yolov5.so
usr/lib/libpaho-mqtt3a.so
usr/lib/libpaho-mqtt3a.so.1
usr/lib/libpaho-mqtt3a.so.1.3.1
usr/lib/libpaho-mqtt3as.so
usr/lib/libpaho-mqtt3as.so.1
usr/lib/libpaho-mqtt3as.so.1.3.1
usr/lib/libpaho-mqtt3c.so
usr/lib/libpaho-mqtt3c.so.1
usr/lib/libpaho-mqtt3c.so.1.3.1
usr/lib/libpaho-mqtt3cs.so
usr/lib/libpaho-mqtt3cs.so.1
usr/lib/libpaho-mqtt3cs.so.1.3.1
"

say() { echo "==> harden: $*"; }
die() { echo "STOPPED: harden: $*" >&2; exit 1; }

resolve_backup_dir() {
    if [ -n "${1:-}" ]; then
        echo "$1"
    elif [ "$LIVE" = 1 ] && [ -f /mnt/UDISK/openklipper-backups/LATEST ]; then
        cat /mnt/UDISK/openklipper-backups/LATEST
    else
        die "backup directory required"
    fi
}

service_enabled() {
    svc=$1
    for link in "$ROOT_PREFIX"/etc/rc.d/S*"$svc"; do
        [ -L "$link" ] || [ -e "$link" ] || continue
        case "$(basename "$link")" in
            S[0-9][0-9]"$svc") return 0 ;;
        esac
    done
    return 1
}

disable_service() {
    svc=$1
    if [ "$LIVE" = 1 ] && [ -x "/etc/init.d/$svc" ]; then
        "/etc/init.d/$svc" disable >/dev/null 2>&1 || true
    else
        for link in "$ROOT_PREFIX"/etc/rc.d/[SK][0-9][0-9]"$svc"; do
            [ -L "$link" ] || [ -e "$link" ] || continue
            rm -f "$link"
        done
    fi
}

enable_service() {
    svc=$1
    start_order=$2
    if [ "$LIVE" = 1 ] && [ -x "/etc/init.d/$svc" ]; then
        "/etc/init.d/$svc" enable >/dev/null 2>&1 || true
    else
        mkdir -p "$ROOT_PREFIX/etc/rc.d"
        ln -sf "../init.d/$svc" "$ROOT_PREFIX/etc/rc.d/S${start_order}${svc}"
    fi
}

append_unique_line() {
    line=$1
    file=$2
    [ -f "$file" ] || : > "$file"
    grep -Fxq "$line" "$file" 2>/dev/null || echo "$line" >> "$file"
}

rewrite_ntp_config() {
    sys_cfg="$ROOT_PREFIX/etc/config/system"
    [ -f "$sys_cfg" ] || return 0
    python3 - "$sys_cfg" <<'PY'
import re, sys

path = sys.argv[1]
text = open(path, encoding="utf-8").read()

new_ntp = (
    "config timeserver 'ntp'\n"
    "\tlist server '0.openwrt.pool.ntp.org'\n"
    "\tlist server '1.openwrt.pool.ntp.org'\n"
    "\tlist server '2.openwrt.pool.ntp.org'\n"
    "\tlist server 'pool.ntp.org'\n"
    "\toption enable '1'\n"
    "\toption enable_server '0'\n"
)

pattern = re.compile(
    r"(?ms)^config timeserver\s+['\"]?ntp['\"]?\s*\n(?:[ \t]+[^\n]*\n?)*\n?"
)
stripped = pattern.sub("", text).rstrip("\n")
updated = (stripped + "\n\n" + new_ntp) if stripped else new_ntp

open(path, "w", encoding="utf-8", newline="\n").write(updated)
PY
}

rewrite_fstab_config() {
    fstab="$ROOT_PREFIX/etc/config/fstab"
    [ -f "$fstab" ] || return 0
    python3 - "$fstab" <<'PY'
import re, sys

path = sys.argv[1]
text = open(path, encoding="utf-8").read()

TARGETS = {
    "/mnt/UDISK": "rw,noatime,nodiratime,commit=60,data=ordered",
    "/overlay": "rw,noatime,nodiratime,commit=60",
}

stanza_re = re.compile(
    r"(?ms)^config\s+['\"]?mount['\"]?[^\n]*\n(?:[ \t]+[^\n]*\n?)*"
)
target_re = re.compile(r"(?m)^[ \t]+option[ \t]+target[ \t]+['\"]?([^'\"\s]+)['\"]?")
opts_re = re.compile(r"(?m)^([ \t]+option[ \t]+options[ \t]+)['\"]?[^'\"\n]+['\"]?")

def repl(m):
    block = m.group(0)
    tm = target_re.search(block)
    if not tm:
        return block
    new_opts = TARGETS.get(tm.group(1))
    if not new_opts:
        return block
    if opts_re.search(block):
        return opts_re.sub(r"\g<1>'%s'" % new_opts, block, count=1)
    return block.rstrip("\n") + "\n\toption\toptions\t\t'%s'\n" % new_opts

updated = stanza_re.sub(repl, text)
open(path, "w", encoding="utf-8", newline="\n").write(updated)
PY
}

fstab_has_sync_udisk() {
    fstab="$ROOT_PREFIX/etc/config/fstab"
    [ -f "$fstab" ] || return 1
    python3 - "$fstab" <<'PY'
import re, sys

text = open(sys.argv[1], encoding="utf-8").read()
stanza_re = re.compile(
    r"(?ms)^config\s+['\"]?mount['\"]?[^\n]*\n(?:[ \t]+[^\n]*\n?)*"
)
target_re = re.compile(r"(?m)^[ \t]+option[ \t]+target[ \t]+['\"]?([^'\"\s]+)['\"]?")
opts_re = re.compile(r"(?m)^[ \t]+option[ \t]+options[ \t]+['\"]?([^'\"\n]+)['\"]?")

for m in stanza_re.finditer(text):
    block = m.group(0)
    tm = target_re.search(block)
    if tm and tm.group(1) == "/mnt/UDISK":
        om = opts_re.search(block)
        if om:
            opts = [o.strip() for o in om.group(1).split(",")]
            if "sync" in opts:
                raise SystemExit(0)
raise SystemExit(1)
PY
}

patch_v4l_hotplug() {
    v4l="$ROOT_PREFIX/etc/hotplug.d/usb/60-v4l"
    [ -f "$v4l" ] || return 0
    python3 - "$v4l" <<'PY'
import sys

path = sys.argv[1]
lines = open(path, encoding="utf-8").read().splitlines(True)
out = []
for line in lines:
    stripped = line.lstrip(" \t")
    if "/usr/bin/auto_uvc.sh" in line and not stripped.startswith("#"):
        indent = line[:len(line) - len(stripped)]
        out.append("%s# K2-OPENKLIPPER-DISABLED: %s" % (indent, stripped))
    elif stripped.startswith('if [ "$DEVICENAME" = "3-1:1.0" ]; then'):
        indent = line[:len(line) - len(stripped)]
        eol = "\n" if line.endswith("\n") else ""
        out.append(
            '%sif [ "${DEVPATH#*4101000.}" != "$DEVPATH" ] || { [ "$DEVICENAME" = "3-1:1.0" ] && [ "${DEVPATH#*4200000.}" = "$DEVPATH" ]; }; then%s'
            % (indent, eol)
        )
    else:
        out.append(line)
open(path, "w", encoding="utf-8", newline="\n").writelines(out)
PY
}

write_sysctl_conf() {
    conf="$ROOT_PREFIX/$SYSCTL_REL"
    mkdir -p "$(dirname "$conf")"
    cat <<'EOF' > "$conf"
# K2-OpenKlipper eMMC wear reduction (managed by harden-open.sh)
vm.dirty_writeback_centisecs=3000
vm.dirty_expire_centisecs=6000
EOF
}

apply_hosts_sinkhole() {
    hosts_file="$ROOT_PREFIX/etc/hosts"
    mkdir -p "$(dirname "$hosts_file")"
    [ -f "$hosts_file" ] || : > "$hosts_file"
    python3 - "$hosts_file" "$SINK_BEGIN" "$SINK_END" <<'PY'
import re, sys

path, begin, end = sys.argv[1:4]
text = open(path, encoding="utf-8").read()

# Strip any existing sinkhole block so apply is idempotent.
block_re = re.compile(
    r"(?ms)\n?" + re.escape(begin) + r".*?" + re.escape(end) + r"\n?"
)
clean = block_re.sub("\n", text).rstrip("\n")

sinkhole = "\n".join([
    begin,
    "0.0.0.0 mqtt.crealitycloud.com api.crealitycloud.com admin-pre.crealitycloud.com",
    "0.0.0.0 mommes-api.creality.com pic-cdn.creality.com crealitycloud.com",
    "0.0.0.0 oss-cn-hangzhou.aliyuncs.com oss-us-east-1.aliyuncs.com ntp5.aliyun.com",
    end,
])

out = (clean + "\n\n" + sinkhole + "\n") if clean else (sinkhole + "\n")
open(path, "w", encoding="utf-8", newline="\n").write(out)
PY
}

remove_hosts_sinkhole() {
    hosts_file="$ROOT_PREFIX/etc/hosts"
    [ -f "$hosts_file" ] || return 0
    python3 - "$hosts_file" "$SINK_BEGIN" "$SINK_END" <<'PY'
import re, sys

path, begin, end = sys.argv[1:4]
text = open(path, encoding="utf-8").read()
block_re = re.compile(
    r"(?ms)\n?" + re.escape(begin) + r".*?" + re.escape(end) + r"\n?"
)
clean = block_re.sub("\n", text).rstrip("\n") + "\n"
open(path, "w", encoding="utf-8", newline="\n").write(clean)
PY
}

valid_ssh_key_file() {
    keyfile=$1
    [ -r "$keyfile" ] || return 1
    python3 - "$keyfile" <<'PY'
import re, sys

pat = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)
with open(sys.argv[1], encoding="utf-8", errors="replace") as f:
    for line in f:
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        if pat.match(s):
            raise SystemExit(0)
raise SystemExit(1)
PY
}

install_ssh_authorized_keys() {
    src_keys=$1
    valid_ssh_key_file "$src_keys" || die "no valid SSH public key found in $src_keys"
    db_dir="$ROOT_PREFIX/etc/dropbear"
    ak="$db_dir/authorized_keys"
    mkdir -p "$db_dir"
    chmod 700 "$db_dir"
    python3 - "$src_keys" "$ak" <<'PY'
import os, re, sys

src, dst = sys.argv[1:3]
pat = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)
existing = []
if os.path.isfile(dst):
    with open(dst, encoding="utf-8", errors="replace") as f:
        existing = [l.rstrip("\r\n") for l in f if l.strip()]
seen = set(existing)
added = 0
with open(src, encoding="utf-8", errors="replace") as f:
    for line in f:
        s = line.strip()
        if not s or s.startswith("#") or not pat.match(s):
            continue
        if s not in seen:
            existing.append(s)
            seen.add(s)
            added += 1
with open(dst, "w", encoding="utf-8", newline="\n") as f:
    for line in existing:
        f.write(line + "\n")
os.chmod(dst, 0o600)
PY
}

rewrite_dropbear_password_off() {
    db_cfg="$ROOT_PREFIX/etc/config/dropbear"
    [ -f "$db_cfg" ] || die "Dropbear config not found at $db_cfg"
    python3 - "$db_cfg" <<'PY'
import re, sys

path = sys.argv[1]
text = open(path, encoding="utf-8").read()
stanza_re = re.compile(
    r"(?ms)^config\s+['\"]?dropbear['\"]?[^\n]*\n(?:[ \t]+[^\n]*\n?)*"
)

def update_stanza(m):
    block = m.group(0)
    for opt in ("PasswordAuth", "RootPasswordAuth"):
        opt_re = re.compile(
            r"(?m)^([ \t]+option[ \t]+" + opt + r"[ \t]+)['\"]?[^'\"\n]+['\"]?"
        )
        if opt_re.search(block):
            block = opt_re.sub(r"\g<1>'off'", block, count=1)
        else:
            block = block.rstrip("\n") + f"\n\toption {opt} 'off'\n"
    return block

if stanza_re.search(text):
    updated = stanza_re.sub(update_stanza, text)
else:
    updated = (
        text.rstrip("\n")
        + "\n\nconfig dropbear\n\toption PasswordAuth 'off'\n"
        "\toption RootPasswordAuth 'off'\n\toption Port '22'\n"
    ).lstrip("\n")

open(path, "w", encoding="utf-8", newline="\n").write(updated)
PY
}

dropbear_password_disabled() {
    db_cfg="$ROOT_PREFIX/etc/config/dropbear"
    [ -f "$db_cfg" ] || return 1
    python3 - "$db_cfg" <<'PY'
import re, sys

text = open(sys.argv[1], encoding="utf-8").read()
off_vals = {"0", "off", "false", "no"}
found = {}
for opt in ("PasswordAuth", "RootPasswordAuth"):
    m = re.findall(
        r"(?m)^[ \t]+option[ \t]+" + opt + r"[ \t]+['\"]?([^'\"\s]+)['\"]?",
        text,
    )
    if m:
        found[opt] = m[-1].lower()
if found.get("PasswordAuth") in off_vals or found.get("RootPasswordAuth") in off_vals:
    raise SystemExit(0)
raise SystemExit(1)
PY
}

do_apply() {
    backup=$(resolve_backup_dir "${1:-}")
    hbackup="$backup/harden"
    mkdir -p "$hbackup"

    say "Backing up network/NTP/fstab/hotplug/service state to $hbackup"
    if [ ! -f "$hbackup/etc-config-system" ] && [ -f "$ROOT_PREFIX/etc/config/system" ]; then
        cp -a "$ROOT_PREFIX/etc/config/system" "$hbackup/etc-config-system"
    fi
    if [ ! -f "$hbackup/etc-hosts" ] && [ -f "$ROOT_PREFIX/etc/hosts" ]; then
        cp -a "$ROOT_PREFIX/etc/hosts" "$hbackup/etc-hosts"
    fi
    if [ ! -f "$hbackup/etc-config-fstab" ] && [ -f "$ROOT_PREFIX/etc/config/fstab" ]; then
        cp -a "$ROOT_PREFIX/etc/config/fstab" "$hbackup/etc-config-fstab"
    fi
    if [ ! -f "$hbackup/etc-hotplug-60-v4l" ] && [ -f "$ROOT_PREFIX/etc/hotplug.d/usb/60-v4l" ]; then
        cp -a "$ROOT_PREFIX/etc/hotplug.d/usb/60-v4l" "$hbackup/etc-hotplug-60-v4l"
    fi
    if [ ! -f "$hbackup/etc-config-dropbear" ] && [ -f "$ROOT_PREFIX/etc/config/dropbear" ]; then
        cp -a "$ROOT_PREFIX/etc/config/dropbear" "$hbackup/etc-config-dropbear"
    fi
    if [ ! -f "$hbackup/etc-dropbear-authorized_keys" ] && [ ! -f "$hbackup/etc-dropbear-authorized_keys.absent" ]; then
        if [ -f "$ROOT_PREFIX/etc/dropbear/authorized_keys" ]; then
            cp -a "$ROOT_PREFIX/etc/dropbear/authorized_keys" "$hbackup/etc-dropbear-authorized_keys"
        else
            : > "$hbackup/etc-dropbear-authorized_keys.absent"
        fi
    fi
    [ -f "$hbackup/enabled-services.list" ] || : > "$hbackup/enabled-services.list"
    for svc in $CREALITY_SERVICES; do
        if service_enabled "$svc"; then
            append_unique_line "$svc" "$hbackup/enabled-services.list"
        fi
    done

    # 1. Install and enable open Wi-Fi supervisor (keeps active wlan0 intact)
    say "Installing /etc/init.d/wifi-open"
    mkdir -p "$ROOT_PREFIX/etc/init.d"
    cp "$SCRIPT_DIR/wifi-open.init" "$ROOT_PREFIX/etc/init.d/wifi-open"
    chmod 755 "$ROOT_PREFIX/etc/init.d/wifi-open"
    enable_service wifi-open 21

    # 2. Stop and disable Creality & unused services safely
    # IMPORTANT: kill wifi-server with SIGKILL (-9) so it cannot tear down wlan0
    # during an active Wi-Fi SSH session.
    say "Disabling Creality and unused services ($CREALITY_SERVICES)"
    if [ "$LIVE" = 1 ]; then
        killall -9 wifi-server 2>/dev/null || true
        killall -9 app-server web-server master-server upgrade-server Monitor display-server audio-server webrtc wipe_data device_manager cam_app cam_sub_app webrtc_local log_main ai_engine yolo_attention burn-server pit_server 2>/dev/null || true
        for svc in webrtc mdns adbd wipe_data device_manager refresh_device_status klipper klipper_mcu dbus cron tee-supplicant; do
            [ -x "/etc/init.d/$svc" ] && "/etc/init.d/$svc" stop >/dev/null 2>&1 || true
        done
        killall -9 klipper_mcu 2>/dev/null || true
    fi
    for svc in $CREALITY_SERVICES; do
        disable_service "$svc"
    done

    # 3. Whiteout Creality cloud/UI binaries and telemetry libraries
    say "Whiteouting Creality binaries and cloud libraries"
    [ -f "$hbackup/whiteouts.list" ] || : > "$hbackup/whiteouts.list"
    for rel in $CREALITY_BINS $CREALITY_LIBS; do
        append_unique_line "$rel" "$hbackup/whiteouts.list"
        target="$ROOT_PREFIX/$rel"
        if [ -e "$target" ] || [ -L "$target" ]; then
            if [ "$LIVE" = 0 ] && [ ! -e "$hbackup/sandbox-removed/$rel" ] && [ ! -L "$hbackup/sandbox-removed/$rel" ]; then
                mkdir -p "$hbackup/sandbox-removed/$(dirname "$rel")"
                cp -a "$target" "$hbackup/sandbox-removed/$rel"
            fi
            rm -f "$target"
        fi
    done

    # 4. Replace Aliyun / China NTP servers with OpenWrt pool
    say "Updating NTP servers in /etc/config/system"
    rewrite_ntp_config
    if [ "$LIVE" = 1 ] && [ -x /etc/init.d/sysntpd ]; then
        /etc/init.d/sysntpd restart >/dev/null 2>&1 || true
    fi

    # 5. Sinkhole Creality Cloud & Aliyun OSS domains in /etc/hosts
    say "Adding Creality Cloud sinkhole block to /etc/hosts"
    apply_hosts_sinkhole

    # 6. Prevent USB hotplug from spawning Creality auto_uvc.sh while preserving /dev/v4l/by-id symlinks
    if [ -f "$ROOT_PREFIX/etc/hotplug.d/usb/60-v4l" ]; then
        say "Disabling auto_uvc.sh launch in /etc/hotplug.d/usb/60-v4l"
        patch_v4l_hotplug
    fi

    # 7. Switch /mnt/UDISK and /overlay off synchronous eMMC writes in /etc/config/fstab
    if [ -f "$ROOT_PREFIX/etc/config/fstab" ]; then
        say "Optimizing /etc/config/fstab mount options (async, noatime, commit=60)"
        rewrite_fstab_config
    fi

    # 8. Persist relaxed kernel dirty writeback sysctls and enable RAM logs flag
    say "Writing /$SYSCTL_REL and enabling RAM-backed logs"
    write_sysctl_conf
    mkdir -p "$(dirname "$ROOT_PREFIX/$RAM_LOGS_FLAG_REL")"
    : > "$ROOT_PREFIX/$RAM_LOGS_FLAG_REL"
    if [ "$LIVE" = 1 ]; then
        mkdir -p "$RAM_LOGS_DIR"
    fi

    # 9. Install, enable, and run kernel/eMMC/IRQ runtime tuner
    if [ -f "$SCRIPT_DIR/tune-open.init" ]; then
        say "Installing /etc/init.d/tune-open"
        cp "$SCRIPT_DIR/tune-open.init" "$ROOT_PREFIX/etc/init.d/tune-open"
        chmod 755 "$ROOT_PREFIX/etc/init.d/tune-open"
        enable_service tune-open 85
        if [ "$LIVE" = 1 ]; then
            /etc/init.d/tune-open start >/dev/null 2>&1 || true
        fi
    fi

    # 10. Optional declarative SSH authorized_keys and guarded Dropbear password lockout
    if [ -n "${OKL_SSH_AUTHORIZED_KEYS:-}" ]; then
        say "Installing SSH public key(s) into /etc/dropbear/authorized_keys"
        install_ssh_authorized_keys "$OKL_SSH_AUTHORIZED_KEYS"
    fi
    if [ "${OKL_DISABLE_SSH_PASSWORD:-0}" = 1 ]; then
        if ! valid_ssh_key_file "$ROOT_PREFIX/etc/dropbear/authorized_keys"; then
            die "refusing to disable Dropbear password auth: no valid SSH public key in $ROOT_PREFIX/etc/dropbear/authorized_keys"
        fi
        say "Disabling Dropbear password authentication (key-only SSH)"
        rewrite_dropbear_password_off
        if [ "$LIVE" = 1 ] && [ -x /etc/init.d/dropbear ]; then
            /etc/init.d/dropbear reload >/dev/null 2>&1 || /etc/init.d/dropbear restart >/dev/null 2>&1 || true
        fi
    fi

    say "De-Creality hardening and eMMC/kernel tuning applied"
}

do_restore() {
    backup=$(resolve_backup_dir "${1:-}")
    hbackup="$backup/harden"
    [ -d "$hbackup" ] || die "no hardening backup found at $hbackup"

    say "Restoring Creality binaries and libraries from overlay whiteouts"
    if [ -f "$hbackup/whiteouts.list" ]; then
        while IFS= read -r rel; do
            [ -n "$rel" ] || continue
            if [ -c "$OVERLAY_UPPER/$rel" ]; then
                rm -f "$OVERLAY_UPPER/$rel"
            elif [ "$LIVE" = 0 ] && { [ -e "$hbackup/sandbox-removed/$rel" ] || [ -L "$hbackup/sandbox-removed/$rel" ]; }; then
                mkdir -p "$ROOT_PREFIX/$(dirname "$rel")"
                cp -a "$hbackup/sandbox-removed/$rel" "$ROOT_PREFIX/$rel"
            fi
        done < "$hbackup/whiteouts.list"
    fi
    if [ "$LIVE" = 1 ]; then
        mount -o remount / 2>/dev/null || true
    fi

    say "Removing /etc/init.d/wifi-open, /etc/init.d/tune-open, sysctl tuning, and RAM logs flag"
    disable_service wifi-open
    if [ "$LIVE" = 1 ] && [ -x /etc/init.d/wifi-open ]; then
        /etc/init.d/wifi-open stop >/dev/null 2>&1 || true
    fi
    rm -f "$ROOT_PREFIX/etc/init.d/wifi-open"

    disable_service tune-open
    rm -f "$ROOT_PREFIX/etc/init.d/tune-open"
    rm -f "$ROOT_PREFIX/$SYSCTL_REL"
    rm -f "$ROOT_PREFIX/$RAM_LOGS_FLAG_REL"
    logs_link="$ROOT_PREFIX/mnt/UDISK/printer_data_mainline/logs"
    if [ -L "$logs_link" ] && [ "$(readlink "$logs_link" 2>/dev/null || true)" = "$RAM_LOGS_DIR" ]; then
        mkdir -p "$ROOT_PREFIX/mnt/UDISK/printer_data_mainline/logs.internal"
        ln -sfn /mnt/UDISK/printer_data_mainline/logs.internal "$logs_link"
    fi

    say "Restoring original init service enablement"
    if [ -f "$hbackup/enabled-services.list" ]; then
        while IFS= read -r svc; do
            [ -n "$svc" ] || continue
            case "$svc" in
                app) enable_service app 99 ;;
                webrtc) enable_service webrtc 97 ;;
                mdns) enable_service mdns 99 ;;
                adbd) enable_service adbd 80 ;;
                wipe_data) enable_service wipe_data 96 ;;
                device_manager) enable_service device_manager 15 ;;
                refresh_device_status) enable_service refresh_device_status 16 ;;
                klipper) enable_service klipper 55 ;;
                klipper_mcu) enable_service klipper_mcu 54 ;;
                dbus) enable_service dbus 60 ;;
                cron) enable_service cron 50 ;;
                tee-supplicant) enable_service tee-supplicant 50 ;;
            esac
        done < "$hbackup/enabled-services.list"
    fi

    say "Restoring /etc/config/system, /etc/config/fstab, /etc/hotplug.d/usb/60-v4l, and /etc/hosts"
    if [ -f "$hbackup/etc-config-system" ]; then
        cp -a "$hbackup/etc-config-system" "$ROOT_PREFIX/etc/config/system"
        if [ "$LIVE" = 1 ] && [ -x /etc/init.d/sysntpd ]; then
            /etc/init.d/sysntpd restart >/dev/null 2>&1 || true
        fi
    fi
    if [ -f "$hbackup/etc-config-fstab" ]; then
        cp -a "$hbackup/etc-config-fstab" "$ROOT_PREFIX/etc/config/fstab"
    fi
    if [ -f "$hbackup/etc-hotplug-60-v4l" ]; then
        mkdir -p "$ROOT_PREFIX/etc/hotplug.d/usb"
        cp -a "$hbackup/etc-hotplug-60-v4l" "$ROOT_PREFIX/etc/hotplug.d/usb/60-v4l"
    fi
    if [ -f "$hbackup/etc-hosts" ]; then
        cp -a "$hbackup/etc-hosts" "$ROOT_PREFIX/etc/hosts"
    else
        remove_hosts_sinkhole
    fi
    if [ -f "$hbackup/etc-config-dropbear" ]; then
        cp -a "$hbackup/etc-config-dropbear" "$ROOT_PREFIX/etc/config/dropbear"
        if [ "$LIVE" = 1 ] && [ -x /etc/init.d/dropbear ]; then
            /etc/init.d/dropbear reload >/dev/null 2>&1 || /etc/init.d/dropbear restart >/dev/null 2>&1 || true
        fi
    fi
    if [ -f "$hbackup/etc-dropbear-authorized_keys" ]; then
        mkdir -p "$ROOT_PREFIX/etc/dropbear"
        chmod 700 "$ROOT_PREFIX/etc/dropbear"
        cp -a "$hbackup/etc-dropbear-authorized_keys" "$ROOT_PREFIX/etc/dropbear/authorized_keys"
        chmod 600 "$ROOT_PREFIX/etc/dropbear/authorized_keys"
    elif [ -f "$hbackup/etc-dropbear-authorized_keys.absent" ] && [ -f "$hbackup/etc-config-dropbear" ]; then
        rm -f "$ROOT_PREFIX/etc/dropbear/authorized_keys"
    fi

    say "Stock state restored from $hbackup"
}

do_audit() {
    fail=0
    for rel in $CREALITY_BINS $CREALITY_LIBS; do
        target="$ROOT_PREFIX/$rel"
        if [ -e "$target" ] || [ -L "$target" ]; then
            echo "FAIL: Creality artifact still present: $target"
            fail=1
        fi
    done

    for svc in $CREALITY_SERVICES; do
        if service_enabled "$svc"; then
            echo "FAIL: Creality/unused service still enabled: $svc"
            fail=1
        fi
    done

    if [ ! -x "$ROOT_PREFIX/etc/init.d/wifi-open" ] || ! service_enabled wifi-open; then
        echo "FAIL: wifi-open is not installed and enabled"
        fail=1
    fi

    if [ ! -x "$ROOT_PREFIX/etc/init.d/tune-open" ] || ! service_enabled tune-open; then
        echo "FAIL: tune-open is not installed and enabled"
        fail=1
    fi

    sys_cfg="$ROOT_PREFIX/etc/config/system"
    if [ -f "$sys_cfg" ] && grep -Eq 'aliyun|\.cn\.pool\.ntp\.org' "$sys_cfg"; then
        echo "FAIL: Aliyun or China NTP server still present in $sys_cfg"
        fail=1
    fi

    hosts_file="$ROOT_PREFIX/etc/hosts"
    if [ ! -f "$hosts_file" ] || ! grep -q "$SINK_BEGIN" "$hosts_file"; then
        echo "FAIL: Creality sinkhole block missing in $hosts_file"
        fail=1
    fi

    if fstab_has_sync_udisk; then
        echo "FAIL: /mnt/UDISK still configured with sync in $ROOT_PREFIX/etc/config/fstab"
        fail=1
    fi

    v4l="$ROOT_PREFIX/etc/hotplug.d/usb/60-v4l"
    if [ -f "$v4l" ] && grep -Eq '^[[:space:]]*[^[:space:]#].*/usr/bin/auto_uvc\.sh' "$v4l"; then
        echo "FAIL: /usr/bin/auto_uvc.sh still active in $v4l"
        fail=1
    fi

    if [ ! -f "$ROOT_PREFIX/$SYSCTL_REL" ]; then
        echo "FAIL: sysctl tuning missing at $ROOT_PREFIX/$SYSCTL_REL"
        fail=1
    fi

    if [ ! -f "$ROOT_PREFIX/$RAM_LOGS_FLAG_REL" ]; then
        echo "FAIL: RAM logs flag missing at $ROOT_PREFIX/$RAM_LOGS_FLAG_REL"
        fail=1
    fi

    if dropbear_password_disabled; then
        if ! valid_ssh_key_file "$ROOT_PREFIX/etc/dropbear/authorized_keys"; then
            echo "FAIL: Dropbear password auth is disabled but $ROOT_PREFIX/etc/dropbear/authorized_keys has no valid SSH key"
            fail=1
        fi
    elif [ "${OKL_DISABLE_SSH_PASSWORD:-0}" = 1 ]; then
        echo "FAIL: OKL_DISABLE_SSH_PASSWORD=1 requested but Dropbear password auth is still enabled"
        fail=1
    fi

    if [ "$LIVE" = 1 ]; then
        running=$(ps w 2>/dev/null | grep -E '(^|/)(app-server|web-server|wifi-server|master-server|upgrade-server|display-server|audio-server|Monitor|webrtc|webrtc_local|cam_app|cam_sub_app|wipe_data|device_manager|klipper_mcu|log_main|ai_engine|yolo_attention|burn-server|pit_server)([[:space:]]|$)' | grep -v grep || true)
        if [ -n "$running" ]; then
            echo "FAIL: Creality/unused daemons still running:"
            echo "$running"
            fail=1
        fi
        if grep -Eq ' /mnt/UDISK ext4 [^ ]*(^|,)sync(,|$)' /proc/mounts 2>/dev/null; then
            echo "FAIL: /mnt/UDISK is still mounted synchronously in /proc/mounts"
            fail=1
        fi
    fi

    if [ "$fail" = 0 ]; then
        say "AUDIT PASS: zero Creality/unused daemons, zero Aliyun NTP, sinkhole active, wifi-open & tune-open enabled, async eMMC & RAM logs active"
        return 0
    fi
    return 1
}

CMD=${1:-}
case "$CMD" in
    apply)   shift; do_apply "${1:-}" ;;
    restore) shift; do_restore "${1:-}" ;;
    audit)   do_audit ;;
    *)
        echo "usage: sh harden-open.sh <apply [BACKUP_DIR]|restore [BACKUP_DIR]|audit>" >&2
        exit 2
        ;;
esac
