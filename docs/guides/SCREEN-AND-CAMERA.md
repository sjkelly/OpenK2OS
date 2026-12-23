# Touchscreen (`k2screen`) and Cameras (`k2cam` & `k2vision`)

K2-OpenKlipper OS runs a pure-Rust touchscreen UI (**`k2screen`** + **`k2splash`**, linked into `/opt/k2-openklipper/k2bin/k2bin`) over the zero-JSON binary UDS IPC socket `/run/k2raker-ui.sock`, paired with the native Rust **`k2cam`** WebRTC chamber-camera daemon and **`k2vision`** nozzle-camera optical calibration engine.

## Touchscreen (`k2screen` & `k2splash`)

- **Pure-Rust single-inode UI:** Built directly into `k2bin` ([`k2screen/`](../../k2screen)) using a 4-bit anti-aliased **Inter 4.1** proportional font atlas with Q12.4 sub-pixel advances, HarfBuzz pairwise kerning, optical cap-height centering, and opt-in OpenType `tnum` tabular numerals, direct ARGB8888 framebuffer dirty-rect blitting, and hardware-accelerated rotated touch hit-testing — zero C++/LVGL, zero `libstdc++`, zero Chromium/GTK, and `< 6 MiB` RSS.
- **Zero-JSON binary IPC:** Communicates directly with `k2raker` (`k2host` `CPU0`) over `/run/k2raker-ui.sock` (`ws=0` WebSocket connections, `0` JSON telemetry serialization on `CPU1`), with full simulator (`k2screen sim`), hardware probe (`k2screen probe`), and framebuffer capture (`k2screen fb-snap`) CLIs.
- **Display, backlight & TCON0 power-gating:** Renders directly to `/dev/fb0` (`480×800` rotated `270°` landscape) with Goodix capacitive touch (`/dev/input/event0`) and hardware `PWM5` backlight dimming/sleep via `/sys/class/backlight/backlight` (`0..255`, defaulting to **`120 s` dim to `20%` and `300 s` sleep** with wake-touch absorption). On sleep, `k2screen` also blanks `/sys/class/graphics/fb0/blank`, invoking mainline `simplefb`'s Allwinner `TCON0` quiesce & display-clock gating (`pll-video0-4x`, `tcon-lcd0`, `DE2`, `DPSS`) to cut display scanout power while preserving instant wake.
- **Appliance-grade state-driven workflows:** 4 focused tabs (`Home`, `Files`, `Filament`, `Settings`) with explicit machine states (`Ready`, `Preparing`, `Printing`, `Paused`, `Loading/Unloading`, `Completed`, `Cancelled`, `Cooling`, `Power Save`, `Power-Loss Recovery`, `Fault`, `Offline`). Supports both CFS slot loading (`CFS_LOAD_SLOT` / `CFS_UNLOAD_ACTIVE`) and rear-spool material selection (`PLA`, `PETG`, `ABS`, `ASA`, `TPU`, `PA`, `PC`), offline `.thumbs/` print summaries with automatic material and nozzle-size mismatch detection, a confirmation-gated 3×3 **Nozzle & Heater Block Swap** maintenance grid (`Nozzle PID`, `High-Temp PID`, `Fan Check`, `Motor Check`, `Filament Cal`, `Deep Clean`, `Z-Tilt & Mesh`, `Input Shaper`, `Reset Nozzle`), nozzle diameter configuration (`0.2–0.8 mm` persisted to `printer-overrides.cfg`), hostname (`.local` + DHCP Option 12) editing, and power-saving controls.
- **CPU isolation:** Supervised by `k2init` ([`os/s6/services/k2screen/run`](../../os/s6/services/k2screen/run)) and pinned to `CPU0` (`taskset 0x1`, `nice 10`) so `CPU1` stays dedicated to real-time Klipper MCU scheduling.
- **Wi-Fi management:** Connects directly to internal-TLS `wpa_supplicant` via `/etc/wifi/wpa_supplicant/sockets/wlan0` and `/run/wpa_supplicant/client`.

## Chamber Camera (`k2cam`)

The K2 / K2 Plus chamber camera (`/dev/v4l/by-id/main-video0`, `1d6c:0103`) is a UVC camera that outputs hardware-encoded H.264 natively (`1280×720 @ 15 fps`, `~140 KB/s` over Wi-Fi — `~6×` lighter than MJPEG).

`k2cam` is a static ARMv7 Rust daemon ([`k2cam/`](../../k2cam), built with `str0m` + self-contained pure-Rust `dimpl` / `RustCrypto` DTLS/SRTP and direct Linux V4L2 `mmap` ioctls) supervised by `k2init` on `CPU0` (`nice 10`):

- **Zero `ffmpeg`, zero Python, zero OpenSSL/BoringSSL, zero Creality blobs.**
- **On-demand V4L2 capture, USB0 power gating & zero-eviction snapshots:** `/dev/v4l/by-id/main-video0` opens only when a viewer connects (or when `/webcam/snapshot.h264` requests a single self-contained `SPS + PPS + IDR` keyframe without disturbing active WebRTC viewers). After `idle_timeout` seconds (`10 s` default) with zero viewers, `k2cam` releases V4L2 **and unbinds `ehci-platform` (`4101000.usb`) + `ohci-platform` (`4101400.usb`)**, powering down `usb0-vbus` (`PF3`) and gating USB0 clocks (**`0` USB IRQs/s** and **`0%` CPU** at idle) and cleanly rebinding on demand (with an `8 s` cold-enumeration snapshot budget).
- **Automatic Mainsail registration:** On first boot, [`k2raker/src/webcams.rs`](../../k2raker/src/webcams.rs) automatically seeds **`K2 Chamber`** (`webrtc-mediamtx` → `/webcam/`) in Moonraker's webcam registry when no webcams are configured yet.
- **Settings:** Stored in `/mnt/UDISK/printer_data_mainline/config/k2cam.cfg` (seeded from [`k2cam/k2cam.cfg.example`](../../k2cam/k2cam.cfg.example); restart via Mainsail's service menu or `s6-svc -r /run/service/k2cam` after edits).

## Nozzle Camera (`k2vision`, K2 Plus)

On the K2 Plus, the toolhead nozzle microscope camera (`32e6:9221`, `1600×1200` @ `48.5 px/mm` / `20.6 µm/px`, power-gated via GPIO `PF2` so the coaxial LED/sensor stay powered off during printing and forced off on `[idle_timeout]` / `POWER_SAVE`) is driven natively in-process by `k2klippy` + `k2vision` (`SMART_PRIME_CAL`, `POST_PRINT_SURFACE_AUDIT`, `NOZZLE_CAM_SNAPSHOT`, `NOZZLE_CAM_CALIBRATE_OFFSET`, `NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_PA_FUSED`, `NOZZLE_CAM_FLOW_CAL`). See [NOZZLE-CAM-VISION.md](NOZZLE-CAM-VISION.md).
