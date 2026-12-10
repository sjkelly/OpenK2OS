#!/bin/sh
# Open replacement for Creality's get_sn_mac.sh (no proprietary keybox blob).
# Reads key=value pairs from /mnt/UDISK/.system/board-identity if populated,
# falling back to U-Boot env (fw_printenv) or K2 Plus defaults.
set -u

KEY=${1:-}
ID_FILE=${OKL_BOARD_IDENTITY:-/mnt/UDISK/.system/board-identity}

read_id_key() {
    k=$1
    [ -r "$ID_FILE" ] || return 1
    val=$(awk -F= -v key="$k" '$1 == key { sub(/^[^=]*=/, ""); print; exit }' "$ID_FILE" 2>/dev/null)
    [ -n "$val" ] || return 1
    printf '%s\n' "$val"
    return 0
}

case "$KEY" in
    mac)
        if read_id_key mac; then exit 0; fi
        if command -v fw_printenv >/dev/null 2>&1; then
            val=$(fw_printenv -n wifi_mac 2>/dev/null || fw_printenv -n mac 2>/dev/null || true)
            if [ -n "$val" ]; then
                printf '%s\n' "$val" | tr -d ':-' | tr 'a-f' 'A-F'
                exit 0
            fi
        fi
        ;;
    sn)
        if read_id_key sn; then exit 0; fi
        if command -v fw_printenv >/dev/null 2>&1; then
            fw_printenv -n snum 2>/dev/null && exit 0
        fi
        ;;
    model)
        read_id_key model && exit 0
        if command -v fw_printenv >/dev/null 2>&1; then
            val=$(fw_printenv -n model 2>/dev/null || true)
            if [ -n "$val" ]; then
                printf '%s\n' "$val"
                exit 0
            fi
        fi
        echo "F008"
        ;;
    board)
        read_id_key board && exit 0
        if command -v fw_printenv >/dev/null 2>&1; then
            val=$(fw_printenv -n board 2>/dev/null || true)
            if [ -n "$val" ]; then
                printf '%s\n' "$val"
                exit 0
            fi
        fi
        echo "CR0CN240319C13"
        ;;
    structure_version)
        read_id_key structure_version && exit 0
        echo "0"
        ;;
    *)
        if [ -n "$KEY" ] && read_id_key "$KEY"; then
            exit 0
        fi
        exit 1
        ;;
esac
exit 0
