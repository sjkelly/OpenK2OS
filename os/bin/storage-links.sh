#!/bin/sh
# Point the G-code and log folders at either a USB flash drive (/mnt/exUDISK)
# when `gcode_storage: "usb"` is set, or internal storage + RAM tmpfs logs
# (/tmp/okl-logs) to keep frequent writes off the eMMC. Invoked by
# os/s6/services/k2host/run and os/bin/k2-usb-mount.
# (OKL_* overrides are for tests)
PDATA=${OKL_PDATA:-/mnt/UDISK/printer_data_mainline}
DATA=${OKL_DATA:-/mnt/UDISK/printer_data}
MOUNTS=${OKL_MOUNTS:-/proc/mounts}
PREFS=${OKL_STORAGE_PREFS:-$PDATA/config/storage-settings.json}
USB=${OKL_USB:-/mnt/exUDISK}
RAM_LOGS_FLAG=${OKL_RAM_LOGS_FLAG:-/mnt/UDISK/.system/ram-logs}
RAM_LOGS_DIR=${OKL_RAM_LOGS_DIR:-/tmp/okl-logs}

where=internal
# A drive ejected on the touchscreen stays unused until it is unplugged and
# plugged in again (the screen clears "usb_ejected" when it is removed)
if grep -q '"gcode_storage": *"usb"' "$PREFS" 2>/dev/null \
        && ! grep -q '"usb_ejected": *true' "$PREFS" 2>/dev/null \
        && grep -q " $USB " "$MOUNTS"; then
    where=usb
fi

# point NAME USB_TARGET INTERNAL_TARGET [MIGRATE_DIR]
point() {
    link=$PDATA/$1
    if [ "$where" = usb ]; then target=$2; else target=$3; fi
    migrate=${4:-$3}
    # First time: a real folder becomes the internal copy (staying on eMMC)
    if [ -d "$link" ] && [ ! -L "$link" ]; then
        [ -e "$migrate" ] && return 0
        mv "$link" "$migrate" || return 0
    fi
    mkdir -p "$target" || return 0
    [ "$(readlink "$link" 2>/dev/null)" = "$target" ] && return 0
    ln -sfn "$target" "$link" && echo "$1"
}

LOGS_INTERNAL=$PDATA/logs.internal
if [ -f "$RAM_LOGS_FLAG" ]; then
    LOGS_INTERNAL=$RAM_LOGS_DIR
fi

point gcodes "$USB/gcodes" "$DATA/gcodes"
point logs "$USB/k2-logs" "$LOGS_INTERNAL" "$PDATA/logs.internal"
exit 0
