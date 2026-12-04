#!/bin/sh
# Reversible de-Creality hardening for K2 / K2 Plus OpenWrt overlay.
#
# Usage:
#   sh system/harden-open.sh apply [BACKUP_DIR]
#   sh system/harden-open.sh restore [BACKUP_DIR]
#   sh system/harden-open.sh audit
#
# Environment (for offline unit tests):
#   OKL_ROOT=/tmp/sandbox          root filesystem prefix (default: /)
#   OKL_OVERLAY_UPPER=/path        overlayfs upper dir (default: /overlay/upper)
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

CREALITY_SERVICES="app webrtc mdns adbd"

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
"

CREALITY_LIBS="
usr/lib/libcrealitycloud.so
usr/lib/libalibabacloud-oss-cpp-sdk.so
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

do_apply() {
    backup=$(resolve_backup_dir "${1:-}")
    hbackup="$backup/harden"
    mkdir -p "$hbackup"

    say "Backing up network/NTP/service state to $hbackup"
    if [ ! -f "$hbackup/etc-config-system" ] && [ -f "$ROOT_PREFIX/etc/config/system" ]; then
        cp -a "$ROOT_PREFIX/etc/config/system" "$hbackup/etc-config-system"
    fi
    if [ ! -f "$hbackup/etc-hosts" ] && [ -f "$ROOT_PREFIX/etc/hosts" ]; then
        cp -a "$ROOT_PREFIX/etc/hosts" "$hbackup/etc-hosts"
    fi
    if [ ! -f "$hbackup/enabled-services.list" ]; then
        : > "$hbackup/enabled-services.list"
        for svc in $CREALITY_SERVICES; do
            if service_enabled "$svc"; then
                echo "$svc" >> "$hbackup/enabled-services.list"
            fi
        done
    fi

    # 1. Install and enable open Wi-Fi supervisor (keeps active wlan0 intact)
    say "Installing /etc/init.d/wifi-open"
    mkdir -p "$ROOT_PREFIX/etc/init.d"
    cp "$SCRIPT_DIR/wifi-open.init" "$ROOT_PREFIX/etc/init.d/wifi-open"
    chmod 755 "$ROOT_PREFIX/etc/init.d/wifi-open"
    enable_service wifi-open 21

    # 2. Stop and disable Creality services safely
    # IMPORTANT: kill wifi-server with SIGKILL (-9) so it cannot tear down wlan0
    # during an active Wi-Fi SSH session.
    say "Disabling Creality services ($CREALITY_SERVICES)"
    if [ "$LIVE" = 1 ]; then
        killall -9 wifi-server 2>/dev/null || true
        killall -9 app-server web-server master-server upgrade-server Monitor display-server audio-server webrtc 2>/dev/null || true
        for svc in webrtc mdns adbd; do
            [ -x "/etc/init.d/$svc" ] && "/etc/init.d/$svc" stop >/dev/null 2>&1 || true
        done
    fi
    for svc in $CREALITY_SERVICES; do
        disable_service "$svc"
    done

    # 3. Whiteout Creality cloud/UI binaries and telemetry libraries
    say "Whiteouting Creality binaries and cloud libraries"
    : > "$hbackup/whiteouts.list"
    for rel in $CREALITY_BINS $CREALITY_LIBS; do
        echo "$rel" >> "$hbackup/whiteouts.list"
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

    say "De-Creality hardening applied"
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

    say "Removing /etc/init.d/wifi-open"
    disable_service wifi-open
    if [ "$LIVE" = 1 ] && [ -x /etc/init.d/wifi-open ]; then
        /etc/init.d/wifi-open stop >/dev/null 2>&1 || true
    fi
    rm -f "$ROOT_PREFIX/etc/init.d/wifi-open"

    say "Restoring original Creality init service enablement"
    if [ -f "$hbackup/enabled-services.list" ]; then
        while IFS= read -r svc; do
            [ -n "$svc" ] || continue
            case "$svc" in
                app) enable_service app 99 ;;
                webrtc) enable_service webrtc 97 ;;
                mdns) enable_service mdns 99 ;;
                adbd) enable_service adbd 80 ;;
            esac
        done < "$hbackup/enabled-services.list"
    fi

    say "Restoring /etc/config/system and /etc/hosts"
    if [ -f "$hbackup/etc-config-system" ]; then
        cp -a "$hbackup/etc-config-system" "$ROOT_PREFIX/etc/config/system"
        if [ "$LIVE" = 1 ] && [ -x /etc/init.d/sysntpd ]; then
            /etc/init.d/sysntpd restart >/dev/null 2>&1 || true
        fi
    fi
    if [ -f "$hbackup/etc-hosts" ]; then
        cp -a "$hbackup/etc-hosts" "$ROOT_PREFIX/etc/hosts"
    else
        remove_hosts_sinkhole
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
            echo "FAIL: Creality service still enabled: $svc"
            fail=1
        fi
    done

    if [ ! -x "$ROOT_PREFIX/etc/init.d/wifi-open" ] || ! service_enabled wifi-open; then
        echo "FAIL: wifi-open is not installed and enabled"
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

    if [ "$LIVE" = 1 ]; then
        running=$(ps w 2>/dev/null | grep -E '(^|/)(app-server|web-server|wifi-server|master-server|upgrade-server|display-server|audio-server|Monitor|webrtc)([[:space:]]|$)' | grep -v -E 'grep|webrtc_local' || true)
        if [ -n "$running" ]; then
            echo "FAIL: Creality daemons still running:"
            echo "$running"
            fail=1
        fi
    fi

    if [ "$fail" = 0 ]; then
        say "AUDIT PASS: zero Creality cloud/UI daemons, zero Aliyun NTP, sinkhole active, wifi-open enabled"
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
