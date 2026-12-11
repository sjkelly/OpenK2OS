#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Platform hooks for HelixScreen on K2-OpenKlipper (Allwinner T113 / OpenWrt).
#
# Key differences from stock Creality K2 hooks:
#   - Mainline Moonraker listens on 127.0.0.1:7126 (not stock 7125).
#   - Wi-Fi is supervised by /etc/init.d/wifi-open (wpa_supplicant control socket
#     at /etc/wifi/wpa_supplicant/sockets/wlan0); never kill or restart it here.
#   - Creality daemons (app, web-server, display-server, boot-play) are already
#     disabled/whited out by harden-open.sh.
#   - Logs go to RAM (/tmp/helixscreen.log) to keep idle eMMC writes at 0.

platform_stop_competing_uis() {
    # Release Allwinner z5 video layer if stock boot-play somehow ran
    killall boot-play 2>/dev/null || true
    # Stop legacy harkscreen if still running during migration
    if [ -f /tmp/harkscreen.pid ]; then
        kill "$(cat /tmp/harkscreen.pid)" 2>/dev/null || true
        rm -f /tmp/harkscreen.pid
    fi
}

platform_enable_backlight() {
    :
}

platform_wait_for_services() {
    _timeout_sec="${HELIX_MOONRAKER_WAIT_TIMEOUT:-120}"
    _ready_url="${HELIX_MOONRAKER_READY_URL:-http://127.0.0.1:7126/server/info}"
    _status_file="${HELIX_SPLASH_STATUS_FILE:-/tmp/helix-splash-status}"
    _elapsed=0
    while :; do
        if [ "$_elapsed" -ge "$_timeout_sec" ]; then
            printf 'Starting without printer...\n' > "$_status_file" 2>/dev/null || true
            printf '[hooks-k2-openklipper] Warning: Moonraker not ready after %ss\n' "$_timeout_sec"
            return 1
        fi
        if wget -T 2 -qO /dev/null "$_ready_url" 2>/dev/null; then
            printf '[hooks-k2-openklipper] Moonraker ready after %ss\n' "$_elapsed"
            printf 'Starting HelixScreen...\n' > "$_status_file" 2>/dev/null || true
            return 0
        fi
        if [ $((_elapsed % 10)) -eq 0 ]; then
            printf '[hooks-k2-openklipper] Waiting for Moonraker on %s (%ss)\n' "$_ready_url" "$_elapsed"
        fi
        printf 'Starting Klipper...\n' > "$_status_file" 2>/dev/null || true
        sleep 1
        _elapsed=$((_elapsed + 1))
    done
}

platform_pre_start() {
    # Thumbnail/gcode cache on 27 GiB UDISK; logs in RAM (/tmp) for zero eMMC wear
    export HELIX_CACHE_DIR="${HELIX_CACHE_DIR:-/mnt/UDISK/helixscreen-state/cache}"
    export HELIX_LOG_DEST="${HELIX_LOG_DEST:-file}"
    export HELIX_LOG_FILE="${HELIX_LOG_FILE:-/tmp/helixscreen.log}"
    export HELIX_LOG_ROTATE_BYTES="${HELIX_LOG_ROTATE_BYTES:-524288}"
    export HELIX_LOG_ROTATE_FILES="${HELIX_LOG_ROTATE_FILES:-2}"
    export HELIX_DISABLE_SSL="${HELIX_DISABLE_SSL:-1}"
    export HELIX_DISABLE_AUTO_UPDATES="${HELIX_DISABLE_AUTO_UPDATES:-1}"
    mkdir -p "$HELIX_CACHE_DIR" "${HELIX_PD_HELIX_DIR:-/mnt/UDISK/printer_data_mainline/config/helixscreen}/plugins" 2>/dev/null || true
}

platform_post_stop() {
    :
}
