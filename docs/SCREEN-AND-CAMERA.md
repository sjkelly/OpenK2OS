# Touchscreen (HelixScreen) and Cameras (`k2cam` & `k2vision`)

K2-OpenKlipper OS bundles **HelixScreen `v1.1.2`** directly inside SquashFS (`/opt/helixscreen`), paired with the native Rust **`k2cam`** WebRTC chamber-camera daemon and **`k2vision`** nozzle-camera optical calibration CLI.

## Touchscreen (`HelixScreen`)

- **Bundled out of the box:** Packaged declaratively via [nix/helixscreen.nix](../nix/helixscreen.nix) into `/opt/helixscreen` (`helix-screen`, `helix-splash`, `helix-watchdog`, LVGL assets, and K2-OpenKlipper platform hooks). Both USB `.img` installs and `deploy-os` upgrades ship the complete touchscreen UI with zero external downloads.
- **Display & backlight integration:** Renders directly to `/dev/fb0` (`480×800` rotated `270°` landscape) with hardware `PWM5` backlight dimming and sleep via `/sys/class/backlight/backlight` (`0..255`, defaulting to **`120 s` dim to `20%` and `300 s` backlight off** for low idle power) and Goodix `GT911` capacitive touch (`/dev/input/event0`).
- **Zero idle eMMC wear:** `/opt/helixscreen/config` points to RAM-backed `/run/helixscreen/config` (`event_journal.json`, `.helix-screen.lock`, `.crash_restart_count`, and `/tmp/helixscreen.log` stay in tmpfs), while persistent user preferences (`settings.json`, `helixscreen.env`, `themes/`, `custom_images/`, `printer_database.d/`) symlink to `/mnt/UDISK/printer_data_mainline/config/helixscreen/`.
- **CPU isolation:** Supervised by `s6` ([os/s6/services/helixscreen/run](../os/s6/services/helixscreen/run)) and pinned to `CPU0` (`taskset 0x1`, `nice 10`) so `CPU1` stays dedicated to real-time Klipper MCU scheduling.
- **Wi-Fi management:** Connects directly to `wpa_supplicant` via `/etc/wifi/wpa_supplicant/sockets/wlan0` and `/run/wpa_supplicant/client`.

## Chamber Camera (`k2cam`)

The K2 / K2 Plus chamber camera (`/dev/v4l/by-id/main-video0`, `1d6c:0103`) is a UVC camera that outputs hardware-encoded H.264 natively (`1280×720 @ 15 fps`, ~140 KB/s over Wi-Fi — ~6× lighter than MJPEG).

`k2cam` is a static ARMv7 Rust daemon (`k2cam/`, built with `str0m` + pure-Rust `dimpl` DTLS/SRTP and direct Linux V4L2 `mmap` ioctls) supervised by `s6` on `CPU0` (`nice 10`):

- **Zero `ffmpeg`, zero Python, zero Creality blobs.**
- **On-demand V4L2 capture & zero-eviction snapshots:** `/dev/v4l/by-id/main-video0` opens only when a viewer connects (or when `/webcam/snapshot.h264` requests a single self-contained `SPS + PPS + IDR` keyframe without disturbing active WebRTC viewers) and closes automatically after `idle_timeout` seconds (`10s` default) with zero viewers (**0 USB IRQs/s** and **0% CPU** at idle).
- **Automatic Mainsail registration:** On first boot, [k2raker/src/webcams.rs](../k2raker/src/webcams.rs) automatically seeds **`K2 Chamber`** (`webrtc-mediamtx` → `/webcam/`) in Moonraker's webcam registry when no webcams are configured yet.
- **Settings:** Stored in `/mnt/UDISK/printer_data_mainline/config/k2cam.cfg` (seeded from `k2cam.cfg.example`; restart via Mainsail's service menu or `s6-svc -r /run/service/k2cam` after edits).

## Nozzle Camera (`k2vision`, K2 Plus)

On the K2 Plus, the toolhead nozzle microscope camera (`32e6:9221`, `1600×1200` @ `48.5 px/mm` / `20.6 µm/px`, power-gated via GPIO `PF2` so the coaxial LED/sensor stay powered off during printing and forced off on `[idle_timeout]` / `POWER_SAVE`) is driven natively in-process by `k2klippy` + `k2vision` (`SMART_PRIME_CAL`, `POST_PRINT_SURFACE_AUDIT`, `NOZZLE_CAM_SNAPSHOT`, `NOZZLE_CAM_CALIBRATE_OFFSET`, `NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_PA_FUSED`, `NOZZLE_CAM_FLOW_CAL`). See [NOZZLE-CAM-VISION.md](NOZZLE-CAM-VISION.md).
