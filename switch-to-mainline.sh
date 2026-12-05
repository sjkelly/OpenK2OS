#!/bin/sh
# Switch K2 from stock Creality Klipper to the mainline instance.
# Safe by design: refuses while printing; stock stack untouched on disk.
# Usage: switch-to-mainline.sh [config-file]
#   default config: mainline_printer.cfg (stage 1, sensors only)
#   stage 2 (full corexy): switch-to-mainline.sh mainline_stage2.cfg
MAINLINE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PDATA=/mnt/UDISK/printer_data_mainline
CFG_SOURCE="$MAINLINE/config/${1:-mainline_printer.cfg}"
[ -f "$CFG_SOURCE" ] || { echo "config not found: $CFG_SOURCE"; exit 1; }

STATE=$(python3 -c "import urllib.request,json;print(json.load(urllib.request.urlopen('http://127.0.0.1:7126/printer/objects/query?print_stats',timeout=5))['result']['status']['print_stats']['state'])" 2>/dev/null)
PRINTER_STATE=$(python3 -c "import urllib.request,json;print(json.load(urllib.request.urlopen('http://127.0.0.1:7126/printer/info',timeout=5))['result']['state'])" 2>/dev/null)
if [ "$STATE" = "printing" ] || { [ "$STATE" = "paused" ] && [ "$PRINTER_STATE" != "shutdown" ]; }; then
    echo "REFUSING to switch: print state = $STATE, printer state = $PRINTER_STATE"
    exit 1
fi

echo "stopping stock klipper..."
if pidof klipper >/dev/null 2>&1 || /etc/init.d/klipper running >/dev/null 2>&1; then
    /etc/init.d/klipper stop >/dev/null 2>&1 || true
    sleep 2
else
    /etc/init.d/klipper stop >/dev/null 2>&1 || true
fi
[ -f /var/run/klippy_mainline.pid ] \
    && kill "$(cat /var/run/klippy_mainline.pid)" 2>/dev/null
sleep 1
rm -f /tmp/klippy_uds

mkdir -p "$PDATA/config"
# G-code, time-lapse and log folders on the storage chosen on the
# touchscreen (USB drive or the printer's own); before Klipper starts so
# its log opens there. Moonraker started earlier at boot: restart it when
# a folder moved.
MOVED=$(sh "$MAINLINE/system/storage-links.sh" 2>/dev/null)
if [ -L "$PDATA/logs" ]; then
    LOG_TARGET=$(readlink "$PDATA/logs" 2>/dev/null || true)
    [ -n "$LOG_TARGET" ] && mkdir -p "$LOG_TARGET"
fi
mkdir -p "$PDATA/logs" 2>/dev/null || true
if [ -n "$MOVED" ]; then
    echo "storage: moved $MOVED"
    /etc/init.d/moonraker-mainline restart >/dev/null 2>&1 &
fi

# Keep the running configuration inside Moonraker's visible config root.  Seed
# each build once so later edits made in Mainsail are preserved across restarts.
BUILD_NAME=$(basename "$MAINLINE")
CONF="$PDATA/config"
if [ -f "$CONF/printer-overrides.cfg" ]; then
    # Managed layout (v0.3+): the open-stack config is refreshed from this
    # build on every start, so updates reach it; the printer's own settings
    # live in printer-overrides.cfg, which is loaded last and wins.
    {
        echo "# MANAGED BY K2 OpenKlipper: replaced from the installed build on every"
        echo "# start and update. Do not edit; put changes in printer-overrides.cfg."
        echo
        cat "$CFG_SOURCE"
    } > "$CONF/k2-openklipper.cfg"
    NOTE="# k2-openklipper.cfg is managed (replaced on update); edit printer-overrides.cfg."
    POINTER="[include k2-openklipper.cfg]
[include printer-overrides.cfg]"
else
    # Legacy layout (v0.2 installs): one seeded copy, edited directly.
    BUILD_CFG="$CONF/${BUILD_NAME}.cfg"
    if [ ! -f "$BUILD_CFG" ]; then
        cp "$CFG_SOURCE" "$BUILD_CFG"
    fi
    NOTE="# Edit ${BUILD_NAME}.cfg in Mainsail."
    POINTER="[include ${BUILD_NAME}.cfg]"
fi
# Keep any SAVE_CONFIG block Klipper appended to printer.cfg.
SAVED=$(sed -n '/^#\*# <-* SAVE_CONFIG -*>/,$p' "$CONF/printer.cfg" 2>/dev/null)
{
    echo "# Active open-stack configuration."
    echo "$NOTE"
    echo "$POINTER"
    if [ -n "$SAVED" ]; then
        echo
        echo "$SAVED"
    fi
} > "$CONF/printer.cfg"
CFG="$CONF/printer.cfg"

# Share the existing uploaded G-code library without duplicating it.
if [ ! -e "$PDATA/gcodes" ]; then
    ln -s /mnt/UDISK/printer_data/gcodes "$PDATA/gcodes"
fi
# This ARMv7 build ships a cross-compiled helper because the K2 has no local
# compiler. Package transfers can make C sources newer than the helper and
# trigger an impossible on-printer rebuild, so mark the validated helper fresh.
# The K2 has no RTC: at boot the clock reads 2020 until NTP syncs, so stamp
# the helper with its newest source's time rather than "now".
NEWEST_SRC=$(ls -t "$MAINLINE"/klippy/chelper/*.c "$MAINLINE"/klippy/chelper/*.h "$MAINLINE"/klippy/chelper/__init__.py 2>/dev/null | head -1)
[ -f "$MAINLINE/klippy/chelper/c_helper.so" ] && [ -n "$NEWEST_SRC" ] \
    && touch -r "$NEWEST_SRC" "$MAINLINE/klippy/chelper/c_helper.so"
# k2busd: native RS485 motor-bus daemon (CPU0) owning /dev/ttyS5. Start it
# only now that stock Klipper is stopped, and wait until it answers a ping so
# k2_motor_bus connects to it instead of falling back to direct serial.
# The socket lives on tmpfs (/var -> /tmp on the K2; there is no /run).
K2BUSD=/mnt/UDISK/k2busd/k2busd
K2BUSD_SOCK=/var/run/k2busd.sock
if [ -x /etc/init.d/k2busd ] && [ -x "$K2BUSD" ]; then
    /etc/init.d/k2busd stop >/dev/null 2>&1
    rm -f "$K2BUSD_SOCK"
    /etc/init.d/k2busd start >/dev/null 2>&1
    n=0
    until "$K2BUSD" ctl --socket "$K2BUSD_SOCK" ping >/dev/null 2>&1; do
        n=$((n + 1))
        [ "$n" -ge 10 ] && break
        sleep 1
    done
    if [ "$n" -lt 10 ]; then
        echo "k2busd up ($K2BUSD_SOCK)"
    else
        # Never leave two owners of /dev/ttyS5: stop it and let Klipper
        # use the UART directly (pyserial fallback).
        echo "k2busd: no answer on $K2BUSD_SOCK after ${n}s, stopping it; Klipper will use the UART directly"
        /etc/init.d/k2busd stop >/dev/null 2>&1
        rm -f "$K2BUSD_SOCK"
    fi
fi
echo "starting mainline klippy..."
echo "config: $CFG"
# Bound Klipper's log in RAM when logs live on /tmp (max 2 x 8 MiB = 16 MiB).
LOG_REAL=$(readlink -f "$PDATA/logs" 2>/dev/null || readlink "$PDATA/logs" 2>/dev/null || echo "$PDATA/logs")
case "$LOG_REAL" in
    /tmp/*)
        KLIPPER_LOG_MAX_BYTES=8388608
        KLIPPER_LOG_BACKUPS=1
        export KLIPPER_LOG_MAX_BYTES KLIPPER_LOG_BACKUPS
        ;;
esac
taskset 0x2 /usr/share/klippy-env/bin/python \
    "$MAINLINE/klippy/klippy.py" \
    "$CFG" \
    -l "$PDATA/logs/klippy.log" \
    -a /tmp/klippy_uds \
    >/dev/null 2>&1 &
echo $! > /var/run/klippy_mainline.pid
echo "mainline klippy started, pid $(cat /var/run/klippy_mainline.pid)"
echo "log: $PDATA/logs/klippy.log"
echo "switch back with: sh $MAINLINE/switch-to-stock.sh"
# Touchscreen UI: keep HelixScreen when installed/enabled, else start Hark Screen.
HELIX_ON=0
for _h in /etc/rc.d/S*helixscreen; do
    [ -e "$_h" ] && HELIX_ON=1 && break
done
if [ "$HELIX_ON" = 1 ] && [ -x /etc/init.d/helixscreen ]; then
    [ -f /tmp/harkscreen.pid ] && kill "$(cat /tmp/harkscreen.pid)" 2>/dev/null || true
    /etc/init.d/helixscreen start >/dev/null 2>&1 || true
elif [ -x /mnt/UDISK/harkscreen/start.sh ]; then
    sh /mnt/UDISK/harkscreen/start.sh
fi
# k2cam: pure-Rust V4L2 H.264 -> WebRTC (WHEP) daemon on :8080 (Mainsail /webcam/)
[ -x /etc/init.d/k2cam ] && /etc/init.d/k2cam start >/dev/null 2>&1 || true
# Re-apply IRQ & CPU pinning now and again after Klipper opens MCU serial ports
# (the kernel resets UART IRQ smp_affinity to default on request_irq()).
if [ -x /etc/init.d/tune-open ]; then
    /etc/init.d/tune-open start >/dev/null 2>&1 || true
    (sleep 15; /etc/init.d/tune-open start >/dev/null 2>&1; sleep 25; /etc/init.d/tune-open start >/dev/null 2>&1) >/dev/null 2>&1 &
fi
