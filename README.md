# K2-OpenKlipper

**A mainline Linux `6.18` LTS + declarative SquashFS operating system and 100% open-source Klipper stack for the Creality K2 series — installable in two minutes from a USB stick, with zero Creality cloud daemons and instant A/B rollback to stock.**

The Creality K2 and K2 Plus pair serious mechanical hardware—closed-loop FOC servos, dual-motor Z tilt, a nozzle strain-gauge load cell, a hardware H.264 chamber camera, a toolhead microscope nozzle camera, an active PTC chamber heater, and a 4-slot CFS filament system—with a locked-down 2019 Linux `5.4` OpenWrt appliance. On stock firmware, probing (`prtouch_v3`), CFS (`box_wrapper`), closed-loop motor control, camera streaming, and the UI are proprietary binaries orchestrated by Creality's `master-server`, leaving ~30% of RAM free and blocking upstream Klipper, Moonraker, and Mainsail.

**K2-OpenKlipper** replaces that entire closed stack with **upstream Klipper**, **pure-Rust `k2raker` (Moonraker `API 1.4.0` + static web server)**, **Hark Mainsail**, **HelixScreen `v1.1.2`**, **a 10-crate ARMv7 Rust workspace** (multi-call static `k2bin` + real-time CFFI motion/probe accelerators), and a **custom mainline Linux `6.18.64` LTS kernel** packaged into an immutable A/B SquashFS OS (`k2os`).

- **Zero-SSH USB Stick Install:** Copy one `.img` file onto a USB flash drive, plug it into a stock Creality printer, and tap **Upgrade** on the touchscreen.
- **Brick-Proof Dual-Slot A/B Design:** Flashes strictly into the inactive eMMC slot (`bootA`/`rootfsA` or `bootB`/`rootfsB`), never touches U-Boot flash, migrates your Wi-Fi/SSH/password/timezone into an isolated overlay, and preserves your original Creality OS untouched in `boot_safe` for a one-command rollback.
- **Full Hardware Control, Zero Cloud:** Every sensor, closed-loop servo, strain gauge, belt tensioner, chamber heater, camera, and CFS slot is driven by open, auditable Python and Rust code—with zero telemetry and `/etc/hosts` cloud sinkholing baked in.

![Mainsail Hark K2 edition: control centre and CFS panel](docs/img/mainsail-dashboard.png)

---

## Measured Head-to-Head Metrics

All metrics below are measured on live **Creality K2 Plus (`F008` / `CR0CN240319C13`)** hardware (`Allwinner T113-i`, 2× ARM Cortex-A7 @ `1.2 GHz`, `512 MiB` DDR3L, `32 GiB` eMMC):

| Metric | Stock Creality OS (`1.1.8.0`) | K2-OpenKlipper OS (`k2os`) | Why It Matters |
| :--- | :--- | :--- | :--- |
| **Linux Kernel** | Allwinner BSP `5.4.61` (2019) | **Mainline `6.18.64-k2plus` LTS** (`985` Kconfig symbols, LZ4 `6.32 MiB`) | Adds cgroups v2, namespaces, `zram` (`zstd`), ZSTD SquashFS, BBR + `fq`, WireGuard, and pure lowmem (`HIGHMEM=n`) |
| **OS RootFS Size** | `132.5 MiB` gzip (`380.1 MiB` raw) | **`47.9 MiB` full OS incl. HelixScreen** (`50,200,576` B `zstd -19`, `128 KiB` blocks, `145 MiB` uncompressed) | Uses `<16%` of the `300 MiB` A/B partition; removes `230+ MiB` of factory sample G-codes, OpenCV/NCNN, YOLOv5, `nginx`, Python Moonraker, and cloud SDKs |
| **USB OTA `.img` Size** | `138.9 MiB` (includes `uboot`) | **`60.6 MiB`** (`63,525,888` B, `uboot` omitted) | Accepted natively by stock Creality USB `swupdate`; bootloader flash is never touched |
| **Available RAM (Idle)** | `~140–180 MiB` free | **`~410+ MiB` free / `483 MiB`** (`~85%` free) + `128 MiB` `zstd` zram | Pure-Rust `k2raker` (`~4.3 MiB` RSS replacing `~42 MiB` Python Moonraker + `nginx`) and shared multi-call `k2bin` `.text` pages free `> 230 MiB` RAM (`0 MiB` swap used) |
| **Chamber Camera (`720p15`)** | MJPEG / proprietary `webrtc` (`~850+ KB/s`) | **Static Rust `k2cam` H.264 WebRTC** (`~140 KB/s`, `2.3 MiB` RSS) | `~6×` lower Wi-Fi bandwidth; auto-closes V4L2 device `10s` after last viewer leaves (**`0%` CPU, `0` USB IRQs/s at idle**) |
| **Service Poll Overhead** | Heavy shell/daemon polling | **In-process `/run/service/*/supervise/status` s6 reader in `k2raker` + native C `systemctl` shim** (**`0.00 forks/s`** idle service polling) | Eliminates Moonraker's 2s subprocess polling completely (`0.00 forks/s` at idle; CLI `systemctl` runs in **`1 exec / ~6 ms`**) |
| **Idle eMMC Write Rate** | Continuous (`rw,sync` mounts + logs) | **`0` writes/s at idle** | Immutable SquashFS `/` + RAM `tmpfs` `/run`, `/tmp`, `/var`, and logs (`2 × 8 MiB` cap) + `async,noatime,commit=60` `UDISK` |
| **Network Performance** | Stock `5.4` RMII & `brcmfmac` (fails on 80 MHz Wi-Fi 6/7 APs) | **`93 Mbps` (`11.1 MiB/s`) wired TCP**; **`150 Mbps` 5 GHz 802.11ac VHT40** (`0%` loss) | Fixes `BCM43456` 80 MHz channel-context Auth TX bug, `RTL8201F` warm-reboot PHY reset, and dual-NIC policy routing |
| **Cold Boot Time** | Heavy `procd` + multi-daemon init | **`1.15s` splash · `3.2s` Wi-Fi · `11.5s` Moonraker/UI · `17.3s` Klipper Ready** | Pre-compiled PEP 552 `.pyc` + pre-baked Jinja2 macro bytecode cache (`109` templates), `128 KiB` SquashFS blocks, async SDIO Wi-Fi rebind, and direct `s6` HelixScreen launch |
| **Pre-Print Start Time** | Multi-cycle heat/cool probing | **Single heat cycle before probing** (`~5 min` faster) | Purges hot, cool-wipes once, zeroes Z on clean nozzle, scrubs rear strip, and runs adaptive mesh |
| **Cloud / Telemetry** | Aliyun OSS, Creality MQTT, `ntp5.aliyun.com` | **`0` proprietary daemons** + `/etc/hosts` sinkhole + OpenWrt NTP | 100% local LAN operation (Mainsail `:4409`/`:4408`, Moonraker `:7126`, mDNS/Zeroconf, OrcaSlicer direct) |

---

## Architecture & Engineering Decisions

```mermaid
flowchart LR
  subgraph CPU0["Cortex-A7 Core 0 (Control Plane & I/O — Multi-Call Rust k2bin)"]
    S6["s6-svscan (PID 1)"]
    KR["k2raker (:7126 / :4409 / :4408) Moonraker API 1.4.0 + Hark Mainsail (.gz)"]
    HX["HelixScreen v1.1.2 (/dev/fb0 + PWM5)"]
    CAM["k2cam (Rust V4L2 H.264 -> WebRTC WHEP)"]
    BUSD["k2busd (Rust RS485 Daemon, nice -5)"]
    CLI["k2gcode, k2pa & k2vision (Rust G-code & Calibration CLIs)"]
  end

  subgraph CPU1["Cortex-A7 Core 1 (Isolated Real-Time Motion)"]
    KL["Klipper (Python 3.12 + Rust c_helper.so / libk2fast / libk2prtouch)"]
  end

  subgraph HW["Creality K2 / K2 Plus Hardware"]
    MCU["Main & Nozzle & Bed MCUs (ttyS2 / ttyS3, IRQ -> CPU1)"]
    RS485["Closed-Loop FOC Motors, Belt Tensioners & CFS (ttyS5 -> CPU0)"]
    UVC["Chamber H.264 Cam (ehci0) & PF2 Nozzle Microscope Cam (ehci1)"]
  end

  HX <--> KR
  KR -->|"WHEP /webcam/"| CAM
  KR <-->|"/tmp/klippy_uds"| KL
  KR --> CLI
  KL <-->|"/var/run/k2busd.sock"| BUSD
  KL --> CLI
  KL <-->|"230400 / 250000 baud"| MCU
  BUSD <-->|"RS485 CRC-8"| RS485
  CAM <--> UVC
  CLI <--> UVC
```

### 1. Asymmetric Dual-Core Isolation (`CPU1` Real-Time Motion vs. `CPU0` Services)
The Allwinner T113-i only has two ARMv7 cores. On a busy print, G-code uploads, thumbnail decoding, WebRTC streaming, or touchscreen animations would otherwise contend directly with Klipper's MCU timers.
- **`CPU1` is reserved exclusively for `klippy`** (`taskset 0x2`) and the kernel IRQ handlers for the mainboard and toolhead MCU UARTs (`ttyS2`, `ttyS3`).
- **`CPU0` runs everything else** (`taskset 0x1`): `s6`, `k2raker` (Moonraker API + Hark Mainsail + `/webcam/` proxy), `helixscreen`, `k2cam`, `k2busd`, `wpa_supplicant`, Ethernet (`eth0`), and eMMC/SDIO (`sunxi-mmc`) interrupts—delivering **`0` MCU packet retransmits and `0` motion stalls** under concurrent UI and camera load.

### 2. 10-Crate ARMv7 Rust Workspace (`k2bin` Multi-Call Static Binary + CFFI Accelerators)
Instead of shipping heavy runtime dependencies (`nginx`, Python Moonraker/`tornado`/`lmdb`/`Pillow`, `ffmpeg`, `OpenCV`, `NCNN`, `go2rtc`, or `NumPy` inside `klippy`), a unified 10-crate Rust workspace ([Cargo.toml](Cargo.toml), cross-compiled via `zig cc -mcpu=cortex_a7`) handles every control-plane, math, and real-time motion hot path:
- **[`k2bin/`](k2bin)** — Single `6.38 MiB` fat-LTO static ARMv7 musl multi-call binary dispatching `k2raker`, `k2gcode`, `k2busd`, `k2cam`, `k2pa`, and `k2vision` (plus `preprocess-cancellation`) via `argv[0]` symlinks so all six daemons/CLIs share one SquashFS and page-cache `.text` image.
- **[`k2raker/`](k2raker)** — Pure-Rust Moonraker `v0.9.3` (`API 1.4.0`) server (`~4.3 MiB` RSS vs. `~41.7 MiB` Python Moonraker + `nginx`). Serves JSON-RPC 2.0 / REST + WebSocket subscriptions on `:7126`, Hark Mainsail SPA with pre-compressed `.gz` assets on `:4409`/`:4408`, `/webcam/*` WHEP reverse proxy to `k2cam`, one-shot read-only `moonraker-sql.db` B-tree migration, direct `/tmp/klippy_uds` `hark_cfs_slots` → `lane_data` sync, and in-process `s6` supervision (`0.00 forks/s`).
- **[`k2gcode/`](k2gcode)** — Constant-memory streaming G-code object preprocessor (`EXCLUDE_OBJECT_DEFINE`), slicer header/footer metadata parser, and PNG/JPEG `.thumbs/` extractor integrated directly into `k2raker`.
- **[`k2busd/`](k2busd)** — Single-owner RS485 daemon on `/dev/ttyS5` (`nice -5`), multiplexing CRC-8 framed packets between Klipper (`k2_motor_bus`, belt tensioners, CFS) and the physical bus over `/var/run/k2busd.sock` with TX safety guardrails and live `k2busd ctl` diagnostics.
- **[`k2cam/`](k2cam)** — Zero-copy V4L2 `mmap` hardware H.264 → WebRTC (WHEP) server (`str0m` + `dimpl`). Streams `1280×720 @ 15 fps` directly from the chamber camera's hardware encoder to Mainsail (`/webcam/`) in `2.3 MiB` RSS and releases the V4L2 device completely when idle.
- **[`k2pa/`](k2pa)** — Standalone pressure-advance and input-shaper solver invoked as a short-lived subprocess so `klippy` never imports `NumPy` (`~45 MiB` persistent RSS saved) or `fork()`s a heavy Python process mid-print.
- **[`k2vision/`](k2vision)** — Optical calibration engine for the K2 Plus toolhead microscope camera (`PF2` GPIO power-gated so the LED/sensor stay off during printing), supporting automated XY offset, focus sweep, flow calibration, and load-cell + vision sensor-fused pressure advance ([docs/NOZZLE-CAM-VISION.md](docs/NOZZLE-CAM-VISION.md)).
- **[`k2chelper/`](k2chelper), [`k2fast/`](k2fast), & [`k2prtouch/`](k2prtouch)** — Three ARMv7 CFFI `.so` libraries loaded in-process by `klippy` on `CPU1`: pure-Rust `c_helper.so` (kinematics, `trapq`, `stepcompress`, `serialqueue`), `libk2fast.so` (ABI v4 bulk G-code/arc/exclude-object motion fastpath), and `libk2prtouch.so` (HX711 load-cell stream decoder and filter).

### 3. Mainline Linux `6.18` LTS Tailored to T113-i Silicon
Stock `5.4.61` lacks cgroups, namespaces, `zram`, and ZSTD SquashFS, so modern Linux tooling cannot run on it. Our custom monolithic kernel ([kernel/](kernel), [patches/kernel/](patches/kernel), [nix/kernel-k2plus.nix](nix/kernel-k2plus.nix)) solves every T113-i hardware quirk cleanly:
- **Full `480–1200 MHz` DVFS & Hardware LCD Dimming:** Adds the `cpux` PLL-bypass clock notifier and 8-channel `sun20i-pwm` driver (`PWM7` regulates `vdd-cpu` `0.80–1.15 V` across 6 OPPs with `80 °C` thermal throttling; `PWM5` drives `/sys/class/backlight/backlight` `0..255` for HelixScreen sleep/dimming).
- **OP-TEE Physical DRAM Guard & Pure Lowmem:** Enforces `reloc_top < 0x41900000` at build time (`2,918 KiB` safety margin below stock OP-TEE) and disables `CONFIG_HIGHMEM` so all `512 MiB` DDR3L is direct-mapped with zero `kmap` indirection.
- **Exact MCU Baud Timing:** Locks `APB1` to `100 MHz` in the device tree so `8250_dw` hits exact `230400` / `250000` baud for Klipper MCU links.
- **5 GHz Wi-Fi 6/7 AP Compatibility & Dual-NIC Isolation:** Caps `BCM43456` (`AP6256`) 5 GHz `bw_cap` to `VHT40` (`150 Mbps`, bypassing Broadcom firmware `7.45.96.192`'s broken `80 MHz` channel-context Auth TX path), maps internal CLM regulatory codes in DT, and isolates `eth0` (policy table `100`) from `wlan0` (policy table `200`) with ARP-flux suppression so wired and wireless work simultaneously on the same subnet.

### 4. Immutable A/B SquashFS + Lossless Stock Coexistence
- **Dual-Slot Safety:** The K2 eMMC has two independent firmware slots (`bootA`+`rootfsA` and `bootB`+`rootfsB`). Both the USB `.img` ([nix/mk-usb-ota.py](nix/mk-usb-ota.py)) and SSH deployer ([nix/deploy-os.py](nix/deploy-os.py)) write **exclusively to the inactive slot**, verify page-cache-dropped MD5 readbacks on eMMC, and keep the other slot armed as `boot_safe`.
- **Isolated `/etc` Overlay:** K2OS mounts its writable `/etc` overlay from `/overlay/k2os/{upper,work}`, copying your existing Wi-Fi config, Dropbear SSH keys, root password hash (`$5$`/`$1$` compatible), and timezone on first boot **without modifying stock `/overlay/upper`**. Rolling back boots your exact pre-install Creality environment.
- **Declarative Nix + Full-System QEMU Verification:** Every build artifact is pinned in [flake.nix](flake.nix), verified by **`198` Cargo tests + `592` Python/OS/kernel/OTA unit tests** (including stock `swupdate -c` validation and 100% Kconfig fragment verification) and a **`16`-check ARMv7 QEMU boot, SSH, `k2raker` (`:7126`/`:4409`/`:4408` + `.gz` Mainsail + `/webcam/` proxy), Klipper `c_helper.so`/`libk2fast.so`/`libk2prtouch.so`, `s6` crash-recovery, and reboot-persistence integration suite** ([tests/test_phase3_qemu.py](tests/test_phase3_qemu.py)).

---

## What Works

| Subsystem | K2-OpenKlipper Implementation |
| :--- | :--- |
| **Klipper & Moonraker** | Pinned upstream Klipper (`d7cea5b`) + 14 zero-fuzz patches on trimmed ARMv7 Python `3.12` (`CPU1`, Rust `c_helper.so` + `libk2fast.so`) + static pure-Rust `k2raker` (`API 1.4.0` on `:7126`) |
| **Web UI** | **Hark Mainsail** (`v2.18.2-hark.3` served directly by `k2raker` on `:4409` and `:4408` with pre-compressed `.gz` assets): CFS slot panel, external-spool card, PA/flow test launchers, control-centre dashboard |
| **Touchscreen UI** | **HelixScreen `v1.1.2`** cross-compiled at `-O2` + NEON-VFPv4 from C++/LVGL source in `/opt/helixscreen` (`270°` landscape `/dev/fb0`, `<1.2s` early splash, `PWM5` dimming/sleep, model-aware `K2`/`K2 Pro`/`K2 Plus` config & hostname, `wpa_supplicant` Wi-Fi UI) |
| **Nozzle Load-Cell Probe** | Open `prtouch_mainline` + `prtouch_open`: `PA15`/`PA8` optical bottom reference, strain-gauge Z home, dual-Z tilt, adaptive mesh, contamination guard ([docs/PRTOUCH.md](docs/PRTOUCH.md)) |
| **Closed-Loop FOC Servos** | `k2busd` + `k2_motor_bus`: motor wake-up, sensorless stall homing, live fault monitoring, RAM-only parameter tuning ([docs/MOTOR-CONTROLLER.md](docs/MOTOR-CONTROLLER.md)) |
| **4-Slot CFS & Runout** | Load, purge, cut, unload, toolchanges, pre-loading take-up tension, automatic same-material runout failover, OrcaSlicer filament sync ([docs/CFS-PROTOCOL.md](docs/CFS-PROTOCOL.md)) |
| **Pressure Advance & Shaper** | Real nozzle-pressure step-response calibration (`PA_CAL_RUN` / `PA_CAL_STATIC` via `k2pa`), `lis2dw_k2` toolhead accelerometer `SHAPER_CALIBRATE` ([docs/PA-CALIBRATION.md](docs/PA-CALIBRATION.md)) |
| **Cameras & Vision** | `k2cam` 720p15 H.264 WebRTC chamber stream (auto-seeded in Mainsail) + `k2vision` K2 Plus nozzle-microscope optical PA/flow/offset calibration ([docs/SCREEN-AND-CAMERA.md](docs/SCREEN-AND-CAMERA.md)) |
| **Thermal & Print Safety** | K2 Plus PTC chamber heater (`hark_chamber` with fan-tach watchdog), hotend/part-fan tach fault pause, X/Y/E closed-loop servo fault detection, automatic belt tensioners (`BELT_TENSION`) |

### Supported Hardware

| Model | Board / ID | Status |
| :--- | :--- | :--- |
| **K2 Plus** | `F008` (`CR0CN240110C10` / `CR0CN240319C13`, `structure_version=0`) | **Live-verified on hardware** (A/B OS, dual-Z tilt, chamber heater, dual cameras, 5 GHz Wi-Fi, full prints; CFS on Plus still needs community test) |
| **K2 / K2 Combo** | `F021` (with or without CFS) | **Live-verified** (open stack, CFS multi-colour prints, runout failover, strain-gauge PA, rear spool auto-detection) |
| **K2 Pro** | `F012` | Shares `F021` motor/board layout; community verification welcome ([docs/K2-PLUS-BETA.md](docs/K2-PLUS-BETA.md)) |

---

## Quickstart: Install in Two Minutes

Full step-by-step instructions (including OrcaSlicer profiles and rollback) are in **[docs/INSTALL.md](docs/INSTALL.md)**.

### Option 1 — USB Stick from Stock Creality OS *(No SSH Needed)*

1. Build (or download) the Creality USB OTA image:
   ```bash
   nix build '.?submodules=1#usb-ota-img'
   # Produces: result/CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img (60.6 MiB)
   ```
2. Copy `CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img` to the root of a **FAT32** or **exFAT** USB stick and plug it into an idle printer running Creality OS (`1.1.7.0` / `1.1.8.0`).
3. Tap **Upgrade** on the touchscreen. In ~2 minutes the printer reboots into **K2-OpenKlipper OS** with **HelixScreen** on the display and **Hark Mainsail** at `http://<PRINTER-IP>:4409/`.

### Option 2 — Over SSH (`deploy-os`, With One-Shot Trial Boot)

```bash
export K2_PASSWORD='<root-password>'   # omit if using SSH keys

# Read-only pre-flight & live telemetry audit
nix run '.?submodules=1#check-printer' -- --host 192.168.1.194

# Flash inactive A/B slot, verify eMMC readback MD5, arm one-shot U-Boot trial, reboot & verify
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194

# Persist the verified active slot as boot_normal (other slot stays boot_safe fallback)
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --persist-only
```

### Developer Build & CI Commands

```bash
nix flake check '.?submodules=1'   # 198 Cargo tests + 592 Python/OS/kernel/OTA unit tests + shellcheck
nix run '.?submodules=1#qemu-test' # Boot real ARMv7 SquashFS + Linux 6.18 in QEMU (16 integration checks)
```

---

## OrcaSlicer Setup

Import the ready-made profile from [`orca/`](orca) (**File > Import > Import Configs**):
- [`Creality K2 OpenKlipper.json`](orca/Creality%20K2%20OpenKlipper.json)
- [`Creality K2 Plus OpenKlipper.json`](orca/Creality%20K2%20Plus%20OpenKlipper.json) (plus [`0.8 nozzle`](orca/Creality%20K2%20Plus%200.8%20nozzle%20OpenKlipper.json) variants)

Point the printer connection at **`http://<PRINTER-IP>:7126`** (**Printer Agent: Moonraker**) so OrcaSlicer syncs loaded CFS slot materials and colours directly from Moonraker. Details and manual G-code snippets are in [docs/INSTALL.md](docs/INSTALL.md#set-up-orcaslicer) and [config/ORCA-K2-PROFILE.cfg](config/ORCA-K2-PROFILE.cfg).

---

## Hard-Won Hardware Safety Notes

- **Never enable motor speed-loop `FAL` (param `0x5e`):** Works during motion, but left idle it locks X/Y motor controllers off RS485 until a full AC power cycle ([docs/MOTOR-CONTROLLER.md](docs/MOTOR-CONTROLLER.md)).
- **Never write motor flash parameters (opcode `0x07`):** K2-OpenKlipper writes motor RAM only, so a power cycle always restores factory motor tuning.
- **Keep Creality's MCU firmware on the sub-boards:** The STM32/GD32 main, nozzle, and bed MCUs implement the K2-specific strain-gauge and transparent RS485 commands this stack speaks—do not flash generic Klipper MCU firmware onto them.
- **Never embed quotes inside U-Boot `boot_normal`:** Creality's U-Boot `2018.07` uses `cli_simple_parse_line` (no Hush quote stripping); `deploy-os` and `mk-usb-ota.py` enforce unquoted commands automatically ([docs/NIX-DEPLOY.md](docs/NIX-DEPLOY.md)).

---

## Repository Layout

- [`flake.nix`](flake.nix) & [`nix/`](nix) — Declarative cross-compilation (`kernel-k2plus`, `rootfs-k2plus`, `helixscreen`, `k2-bins`, `c-helper`, `k2fast`, `k2prtouch`, `mainsail`, `usb-ota-img`), `deploy-os`, and `check-printer`
- [`os/`](os) — Stage-1 `/init`, native C `systemctl`→`s6` shim (`os/src/systemctl.c`), `s6` service definitions, BusyBox `ip` dual-NIC DHCP/Wi-Fi helpers, and default configs
- [`kernel/`](kernel) & [`patches/kernel/`](patches/kernel) — Mainline Linux `6.18.64-k2plus` device tree (`sun8i-t113i-creality-k2plus.dts`), Kconfig fragment, patches, and Android `bootimg` v2 packer
- [`k2-extras/`](k2-extras) & [`patches/klipper/`](patches/klipper) — Open PRTouch, closed-loop motor bus, CFS, Z-alignment, chamber heater, belt tension, nozzle-cam, and safety modules overlaid onto [`upstream/klipper`](upstream/klipper)
- [`k2bin/`](k2bin), [`k2raker/`](k2raker), [`k2gcode/`](k2gcode), [`k2busd/`](k2busd), [`k2cam/`](k2cam), [`k2pa/`](k2pa), [`k2vision/`](k2vision), [`k2chelper/`](k2chelper), [`k2fast/`](k2fast), [`k2prtouch/`](k2prtouch) — 10-crate Rust workspace compiled into the multi-call `k2bin` static ARMv7 musl binary and ARMv7 CFFI `.so` real-time accelerators
- [`config/`](config) & [`orca/`](orca) — K2 and generated K2 Plus Klipper configurations, override templates, and OrcaSlicer profiles
- [`tools/`](tools) & [`tests/`](tests) — Runtime tree assembler, K2 Plus config generator, PA/flow/motor analysis tools, `ai-detect/` host print-failure watcher, `198` Cargo tests, `592` Python/OS/kernel/OTA unit tests, and the `16`-check QEMU ARMv7 integration suite
- [`docs/`](docs) — Deep-dive documentation:
  [Install Guide](docs/INSTALL.md) · [Nix & A/B Deploy](docs/NIX-DEPLOY.md) · [Hardware & OS](docs/HARDWARE-AND-OS.md) · [Screen & Cameras](docs/SCREEN-AND-CAMERA.md) · [Nozzle-Cam Vision](docs/NOZZLE-CAM-VISION.md) · [PRTouch Probe](docs/PRTOUCH.md) · [CFS Protocol](docs/CFS-PROTOCOL.md) · [Motor Controller](docs/MOTOR-CONTROLLER.md) · [PA Calibration](docs/PA-CALIBRATION.md) · [Start Sequence](docs/START-SEQUENCE.md) · [K2 Plus First Run](docs/K2-PLUS-BETA.md) · [Project Status](docs/PROJECT-STATUS.md)

---

## Legal, Provenance & Credits

**Zero proprietary Creality binaries or firmware images are included or redistributed in this repository** (even the Broadcom Wi-Fi firmware is harvested locally on-device from your printer's own factory partition during install). Protocol knowledge was developed through clean-room traffic observation, published GPL sources, and hardware interoperability testing. Klipper-derived code is licensed under **GNU GPLv3** ([COPYING](COPYING)); third-party component provenance is documented in [THIRD_PARTY.md](THIRD_PARTY.md). Not affiliated with or endorsed by Creality; modifying printer software is at your own risk.

Originally created by **[Hark Tech](https://harktech.co.uk)** (Grant Harkness) on top of [Klipper](https://www.klipper3d.org/), [Moonraker](https://github.com/Arksine/moonraker), [Mainsail](https://github.com/mainsail-crew/mainsail), and [HelixScreen](https://github.com/prestonbrown/helixscreen), with thanks to [Jacob10383](https://github.com/Jacob10383/k2-plus-custom-firmware) (GPLv3 K2 Plus custom firmware research), Dmitry Butyugin (`pa_tester`), and Stefan Hermann (CNC Kitchen PATuner).
