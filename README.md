# K2-OpenKlipper

**A mainline Linux `6.18` LTS + declarative SquashFS operating system and 100% open-source Klipper stack for the Creality K2 series — installable in two minutes from a USB stick, with zero Creality cloud daemons and instant A/B rollback to stock.**

The Creality K2 and K2 Plus pair serious mechanical hardware—closed-loop FOC servos, dual-motor Z tilt, a nozzle strain-gauge load cell, a hardware H.264 chamber camera, a toolhead microscope nozzle camera, an active PTC chamber heater, and a 4-slot CFS filament system—with a locked-down 2019 Linux `5.4` OpenWrt appliance. On stock firmware, probing (`prtouch_v3`), CFS (`box_wrapper`), closed-loop motor control, camera streaming, and the UI are proprietary binaries orchestrated by Creality's `master-server`, leaving ~30% of RAM free and blocking upstream Klipper, Moonraker, and Mainsail.

**K2-OpenKlipper** replaces that entire closed stack with a **100% Zero-Python Pure-Rust firmware architecture (`k2bin`, a single fat-LTO static ARMv7 musl binary spanning pure-Rust `k2klippy`, `k2raker` Moonraker `API 1.4.0`, `k2init` `PID 1` supervisor, `k2screen` / `k2splash` touchscreen UI, `k2cam`, `k2busd`, `k2chelper`, and `k2fast` 7-segment S-curve planner)**, **Hark Mainsail**, and a **custom mainline Linux `6.18.64` LTS kernel** packaged into a **`~13.2 MiB`** immutable A/B SquashFS OS (`k2os` — **`0` Python, `0` Bash, `0` OpenSSL, `0` `libstdc++`, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`, `0` `sqlite`**).

- **Zero-SSH USB Stick Install:** Copy one **`42.5 MiB`** `.img` file onto a USB flash drive, plug it into a stock Creality printer, and tap **Upgrade** on the touchscreen.
- **Brick-Proof Dual-Slot A/B Design:** Flashes strictly into the inactive eMMC slot (`bootA`/`rootfsA` or `bootB`/`rootfsB`), never touches U-Boot flash, migrates your Wi-Fi/SSH/password/timezone into an isolated overlay, and preserves your original Creality OS untouched in `boot_safe` for a one-command rollback.
- **Full Hardware Control, Zero Cloud:** Every sensor, closed-loop servo, strain gauge, belt tensioner, chamber heater, camera, and CFS slot is driven by open, auditable static Rust firmware—with zero telemetry and `/etc/hosts` cloud sinkholing baked in.

![Mainsail Hark K2 edition: control centre and CFS panel](docs/img/mainsail-dashboard.png)

---

## Measured Head-to-Head Metrics

All metrics below are measured on live **Creality K2 Plus (`F008` / `CR0CN240319C13`)** hardware (`Allwinner T113-i`, 2× ARM Cortex-A7 @ `1.2 GHz`, `512 MiB` DDR3L, `32 GiB` eMMC):

| Metric | Stock Creality OS (`1.1.8.0`) | K2-OpenKlipper OS (`k2os`) | Why It Matters |
| :--- | :--- | :--- | :--- |
| **Linux Kernel** | Allwinner BSP `5.4.61` (2019) | **Mainline `6.18.64-k2plus` LTS** (`CONFIG_RCU_NOCB_CPU=y`, `irqaffinity=0 rcu_nocbs=1`, LZ4 `6.31 MiB`) | Offloads RCU callbacks & non-MCU IRQs off `CPU1`, plus cgroups v2, `zram` (`zstd`), ZSTD SquashFS, BBR + `fq`, WireGuard, and pure lowmem (`HIGHMEM=n`) |
| **OS RootFS Size** | `132.5 MiB` gzip (`380.1 MiB` raw) | **`~13.2 MiB` full OS incl. UI** (`zstd -19`, `128 KiB` blocks, `0` C++/LVGL/`libstdc++`) | Uses `<5%` of the `300 MiB` A/B partition; **`0` Python, `0` Bash, `0` OpenSSL, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`, `0` `sqlite`** |
| **USB OTA `.img` Size** | `138.9 MiB` (includes `uboot`) | **`42.5 MiB`** (`~44.6 MB`, `uboot` omitted) | `<1/3` of stock `.img`; accepted natively by stock Creality USB `swupdate`; bootloader flash is never touched |
| **Available & Locked RAM** | `~140–180 MiB` free (unpinned) | **`~399 MiB` free / `483 MiB`** (`82.5%` free) with **`~51.8 MiB` `mlockall`-pinned** + `128 MiB` `zstd` zram (`0` swap used) | Shared single-inode `k2bin`, `mlockall(MCL_CURRENT \| MCL_FUTURE)` zero-page-fault motion/RS485 daemons, `vm.swappiness=10`, and `POSIX_FADV_DONTNEED` streaming hygiene |
| **Real-Time Scheduling** | Best-effort `SCHED_OTHER` Python + C | **`SCHED_FIFO 80`** (`serialqueue`) · **`SCHED_FIFO 50`** (`k2klippy` `CPU1`) · **`SCHED_FIFO 40`** (`k2busd` `CPU0`) + `ASYNC_LOW_LATENCY` | Deterministic hard-real-time MCU & RS485 scheduling with zero Python GC pauses, zero CFFI overhead, and zero subprocess forks |
| **Chamber Camera (`720p15`)** | MJPEG / proprietary `webrtc` (`~850+ KB/s`) | **Static Rust `k2cam` H.264 WebRTC** (`~140 KB/s`, `236 KiB` `RssAnon`) | `~6×` lower Wi-Fi bandwidth; auto-closes V4L2 device `10s` after last viewer leaves (**`0%` CPU, `0` USB IRQs/s at idle**) |
| **Init & Service Supervision** | Heavy `procd` + shell polling | **Pure-Rust `k2init` (`PID 1` `s6-svscan` + `s6-svc` + `s6-svstat` + `systemctl`, `72 KiB` `RssAnon`) + in-process `k2raker` status reader** | **`0.00 forks/s`** idle service polling; zero `skalibs`/`execline` runtime dependency |
| **Idle eMMC Write Rate** | Continuous (`rw,sync` mounts + logs) | **`0` writes/s at idle** | Immutable SquashFS `/` + RAM `tmpfs` `/run`, `/tmp`, `/var`, and logs (`2 × 8 MiB` cap) + `async,noatime,commit=60` `UDISK` |
| **Network Performance** | Stock `5.4` RMII & `brcmfmac` (fails on 80 MHz Wi-Fi 6/7 APs) | **`93 Mbps` (`11.1 MiB/s`) wired TCP**; **`150 Mbps` 5 GHz 802.11ac VHT40** (`0%` loss, internal-TLS `wpa_supplicant`) | Fixes `BCM43456` 80 MHz channel-context Auth TX bug, `RTL8201F` warm-reboot PHY reset, and BusyBox `ip` dual-NIC policy routing |
| **Cold Boot Time** | Heavy `procd` + multi-daemon init | **`1.15s` splash · `3.2s` Wi-Fi · `<25ms` `k2raker` bind · `<10s` `k2klippy` Ready** | Instant static `k2bin` exec (`0` Python interpreter startup, `0` `.pyc`/Jinja2 bytecode load) + `.gz`-only zero-copy `sendfile(2)` Mainsail |
| **Pre-Print Start Time** | Multi-cycle heat/cool probing | **Single heat cycle + `SMART_HOME_Z` warm tap (`~9.8–15.0s` vs `~103s` cold)** | Purges hot, cool-wipes once, reconciles cumulative `Z_TILT_APPLY_SAVED` + single load-cell tap (`<1 µm` repeatability), and runs adaptive mesh (`21m 37.5s` full heated 3DBenchy vs `26m 09s+` Python) |
| **Cloud / Telemetry** | Aliyun OSS, Creality MQTT, `ntp5.aliyun.com` | **`0` proprietary daemons** + `/etc/hosts` sinkhole + OpenWrt NTP | 100% local LAN operation (Mainsail `:80`/`:4409`/`:4408`, Moonraker `:7126`, mDNS/Zeroconf, OrcaSlicer direct) |

---

## Architecture & Engineering Decisions

```mermaid
flowchart LR
  subgraph CPU0["Cortex-A7 Core 0 (Control Plane & I/O — Shared k2bin Inode, irqaffinity=0)"]
    INIT["k2init: s6-svscan (PID 1) + s6-svc / s6-svstat / systemctl"]
    KR["k2raker (:80 / :7126 / :4409 / :4408) Moonraker API 1.4.0 + .gz sendfile Mainsail"]
    K2S["k2screen + k2splash (/dev/fb0 + PWM5 + /run/k2raker-ui.sock)"]
    CAM["k2cam (V4L2 H.264 -> WebRTC WHEP)"]
    BUSD["k2busd (RS485 Daemon, SCHED_FIFO 40 + mlockall)"]
    CLI["k2gcode, k2pa & k2vision (Applets & Linked Crates)"]
  end

  subgraph CPU1["Cortex-A7 Core 1 (Isolated Real-Time Motion — rcu_nocbs=1 + mlockall)"]
    KL["k2klippy (Pure-Rust Host + Jinja2 AST + In-Process k2chelper / k2fast S-Curve / k2prtouch, SCHED_FIFO 50/80)"]
  end

  subgraph HW["Creality K2 / K2 Plus Hardware"]
    MCU["Main & Nozzle & Bed MCUs (ttyS2 / ttyS3, ASYNC_LOW_LATENCY, IRQ -> CPU1)"]
    RS485["Closed-Loop FOC Motors, Belt Tensioners & CFS (ttyS5, ASYNC_LOW_LATENCY -> CPU0)"]
    UVC["Chamber H.264 Cam (ehci0) & PF2 Nozzle Microscope Cam (ehci1)"]
  end

  INIT --> KR
  INIT --> KL
  INIT --> BUSD
  INIT --> CAM
  INIT --> K2S
  K2S <-->|"/run/k2raker-ui.sock"| KR
  KR -->|"WHEP /webcam/"| CAM
  KR <-->|"/tmp/klippy_uds"| KL
  KR --> CLI
  KL <-->|"/var/run/k2busd.sock"| BUSD
  KL <-->|"230400 / 250000 baud"| MCU
  BUSD <-->|"RS485 CRC-8"| RS485
  CAM <--> UVC
  KL <--> UVC
```

### 1. Hard Real-Time Asymmetric Dual-Core Isolation (`CPU1` Motion vs. `CPU0` Services)
The Allwinner T113-i only has two ARMv7 cores. On a busy print, G-code uploads, thumbnail decoding, WebRTC streaming, or touchscreen animations would otherwise contend directly with MCU step timers.
- **`CPU1` is hardware- and kernel-isolated exclusively for `k2klippy`** (`taskset 0x2`, kernel `CONFIG_RCU_NOCB_CPU=y` with `irqaffinity=0 rcu_nocbs=1`) and the `ASYNC_LOW_LATENCY` UART IRQ handlers for the mainboard and toolhead MCUs (`ttyS2`, `ttyS3`). All `k2klippy` pages (`~40.6 MiB`) are pinned in RAM via `mlockall(MCL_CURRENT | MCL_FUTURE)` with **`SCHED_FIFO 80`** on `mcu`/`nozzle_mcu` `serialqueue` threads and **`SCHED_FIFO 50`** on the motion/host reactor—guaranteeing **`0` Wi-Fi/MMC/USB/RCU interruptions and `0` page faults on `CPU1`**.
- **`CPU0` runs the control plane and hardware buses** (`taskset 0x1`): `k2init` (`PID 1`), `k2raker` (Moonraker API + `.gz` `sendfile(2)` Mainsail + `/webcam/` proxy), `k2screen`, `k2cam`, `k2busd` (`SCHED_FIFO 40` + `mlockall` + `ASYNC_LOW_LATENCY` on `ttyS5`), internal-TLS `wpa_supplicant`, Ethernet (`eth0`), and eMMC/SDIO (`sunxi-mmc`) interrupts—with `vm.swappiness=10` and `POSIX_FADV_DONTNEED` keeping **`~399 MiB` (`82.5%`) RAM free** and **`0` MCU packet retransmits**.

### 2. 17-Crate Zero-Python Pure-Rust Workspace (`k2bin` Single `~9.0 MiB` Static Binary + Bare-Metal MCUs/FOC)
Instead of shipping Python, Bash, OpenSSL, `s6`/`execline`, `nginx`, `iproute2`, `sqlite`, `ffmpeg`, `OpenCV`, `NCNN`, or `NumPy`, a unified **17-crate pure-Rust workspace** ([Cargo.toml](Cargo.toml), 13 host crates cross-compiled with fat LTO for `armv7-unknown-linux-musleabihf` + 4 `#![no_std]` bare-metal firmware/core crates for `CH32V303` and `GD32F303`) compiles the entire OS supervisor, printer host, web stack, touchscreen UI, camera server, RS485 bus, and calibration suite into **one shared SquashFS inode**:
- **[`k2bin/`](k2bin)** — Single `~9.0 MiB` fat-LTO Cortex-A7 NEON/VFPv4 static ARMv7 musl multi-call binary dispatching 19 `argv[0]` names (12 primary applets: `k2host`, `k2init`, `k2klippy`, `k2raker`, `k2screen`, `k2splash`, `k2cam`, `k2busd`, `k2gcode`, `k2pa`, `k2vision`, `preprocess-cancellation`, plus `s6-svscan`, `s6-svc`, `s6-svstat`, `systemctl`, `klippy`, `moonraker`, and `preprocess_cancellation` aliases) via `argv[0]` symlinks so every daemon shares one SquashFS and page-cache `.text` image.
- **[`k2init/`](k2init)** — Pure-Rust `PID 1` service supervisor (`s6-svscan`, `~72 KiB` `RssAnon`) and binary-compatible `s6-svc`, `s6-svstat`, and `systemctl` control applets managing `/run/service/*/supervise/{status,control}` with zero external C supervision libraries.
- **[`k2klippy/`](k2klippy)** — Pure-Rust Klipper host (`CPU1`, `SCHED_FIFO 50/80`, `mlockall`, `~36.6 MiB` flat `O(1)` RSS during active prints, `27.6%` median `CPU1` load): full Klipper config/include parser, 7-tag / 17-filter Jinja2 macro AST compiler & runtime, signed-VLQ MCU `msgproto` dictionary engine, `webhooks` `/tmp/klippy_uds` server, bounded `O(1)` 64 KiB `virtual_sdcard` streaming (`POSIX_FADV_DONTNEED` + `2.75s` lookahead pacing), `SMART_HOME_Z` warm fast-homing (`~9.8–15.0s` vs `~100.4s` cold + cumulative `hark_z_tilt.json`), heaters/PID (incl. high-temp PID), dual-Z alignment, bed mesh, PRTouch v3, closed-loop FOC motors, 4-slot CFS, and `hark_*` safety/calibration modules—linking `k2chelper`, `k2fast`, `k2prtouch`, `k2pa`, `k2vision`, and `k2busd` **natively in-process with zero CFFI and zero subprocess forks**.
- **[`k2chelper/`](k2chelper), [`k2fast/`](k2fast), & [`k2prtouch/`](k2prtouch)** — Real-time motion & sensor crates linked directly into `k2klippy`: `#![no_std]` kinematics, `trapq` (`MoveRing` auto-compaction), `stepcompress`, and `SCHED_FIFO 80` `ASYNC_LOW_LATENCY` `serialqueue` (`k2chelper`); `2,048`-move (`750 ms` horizon) 7-segment S-curve jerk-limited motion planner & G-code/arc/exclude-object fastpath (`k2fast`); and NEON-accelerated HX711 load-cell delta-zip decoder, IIR/triplet filter, 9-rule contact detector, & 1600 Hz `lis2dw` unpacker (`k2prtouch`).
- **[`k2raker/`](k2raker)** — Pure-Rust Moonraker `v0.9.3` (`API 1.4.0`) + web server (`~6.1 MiB` total RSS replacing `~58+ MiB` Python Moonraker + `nginx`). Serves JSON-RPC 2.0 / REST + WebSocket subscriptions and `.gz`-only Hark Mainsail SPA directly on **`:80`, `:4409`, `:4408`, and `:7126`** via zero-copy `sendfile(2)` with transparent `flate2` gunzip fallback (`~19 ms` median latency), `/webcam/*` WHEP proxy to `k2cam`, `POSIX_FADV_DONTNEED` upload/download page-cache hygiene, read-only `moonraker-sql.db` B-tree migration, direct `/tmp/klippy_uds` `hark_cfs_slots` → `lane_data` sync, and zero-fork `s6` supervision (`0.00 forks/s`).
- **[`k2gcode/`](k2gcode)** — Constant-memory streaming G-code object preprocessor (`EXCLUDE_OBJECT_DEFINE`), slicer header/footer metadata parser, and PNG/JPEG `.thumbs/` extractor linked directly into `k2raker`.
- **[`k2busd/`](k2busd)** — Single-owner RS485 daemon on `/dev/ttyS5` (`SCHED_FIFO 40` + `mlockall` + `ASYNC_LOW_LATENCY`), multiplexing CRC-8 framed packets between `k2klippy` (FOC motors, belt tensioners, CFS) and the physical bus over `/var/run/k2busd.sock` with hardware TX safety guardrails and `k2busd ctl` diagnostics.
- **[`k2cam/`](k2cam)** — Zero-copy V4L2 `mmap` hardware H.264 → WebRTC (WHEP) server (`str0m` + `dimpl`). Streams `1280×720 @ 15 fps` directly from the chamber camera's hardware encoder to Mainsail (`/webcam/`) in `236 KiB` `RssAnon` and releases the V4L2 device completely when idle.
- **[`k2pa/`](k2pa) & [`k2vision/`](k2vision)** — Load-cell pressure-advance + radix-2 FFT Welch PSD input-shaper solver (`k2pa`) and Cortex-A7 NEON `vld3.8` `PF2`-gated toolhead microscope optical calibration & sensor-fusion engine (`k2vision`, [docs/NOZZLE-CAM-VISION.md](docs/NOZZLE-CAM-VISION.md)), linked directly into `k2klippy` and exposed as `k2bin` CLI applets.
- **[`k2screen/`](k2screen)** — Pure-Rust touchscreen UI (`k2screen` + `k2splash`, `270°` landscape ARGB8888 `/dev/fb0`, 4-bit AA Inter 4.1 font atlas, `PWM5` dimming/sleep, Goodix touch, and zero-JSON `/run/k2raker-ui.sock` UI IPC).
- **[`k2foc-core/`](k2foc-core) & [`k2foc-fw/`](k2foc-fw)** — Bare-metal `#![no_std]` `RV32IMACF` closed-loop FOC servo firmware (`CH32V303CBT6` @ `144 MHz`, `28.571 kHz` current loop, `LESO`/ADRC, `FWC`, `<= 35 µs` `PB5 ~EN` cutoff, `12 MHz HSE` standby, and `28.571 kHz` SIL plant twin).
- **[`k2mcu-core/`](k2mcu-core) & [`k2mcu-fw/`](k2mcu-fw)** — Bare-metal `#![no_std]` ARM Cortex-M4F step-generation MCU firmware (`GD32F303RET6` `k2mc_001_000` & `GD32F303CBT6` `k2nz_001_000`, `CS1237` `prtouch`, `z_align`, `transparent_send`, hard-shutdown ADC, and `500 ms` `IWDG`; live print-verified on K2 Plus `F008`).

### 3. Mainline Linux `6.18` LTS Tailored to T113-i Silicon
Stock `5.4.61` lacks cgroups, namespaces, `zram`, and ZSTD SquashFS, so modern Linux tooling cannot run on it. Our custom monolithic kernel ([kernel/](kernel), [patches/kernel/](patches/kernel), [nix/kernel-k2plus.nix](nix/kernel-k2plus.nix)) solves every T113-i hardware quirk cleanly:
- **Real-Time Core Offload (`CONFIG_RCU_NOCB_CPU=y`):** Boots with `irqaffinity=0 rcu_nocbs=1` so RCU grace-period callbacks and all non-MCU interrupts execute strictly on `CPU0`, keeping `CPU1` interference-free for `k2klippy`.
- **Full `480–1200 MHz` DVFS & Hardware LCD Dimming:** Adds the `cpux` PLL-bypass clock notifier and 8-channel `sun20i-pwm` driver (`PWM7` regulates `vdd-cpu` `0.80–1.15 V` across 6 OPPs with `80 °C` thermal throttling; `PWM5` drives `/sys/class/backlight/backlight` `0..255` for `k2screen` sleep/dimming).
- **OP-TEE Physical DRAM Guard & Pure Lowmem:** Enforces `reloc_top < 0x41900000` at build time (`2,918 KiB` safety margin below stock OP-TEE) and disables `CONFIG_HIGHMEM` so all `512 MiB` DDR3L is direct-mapped with zero `kmap` indirection.
- **Exact MCU Baud Timing:** Locks `APB1` to `100 MHz` in the device tree so `8250_dw` hits exact `230400` / `250000` baud for Klipper MCU links.
- **5 GHz Wi-Fi 6/7 AP Compatibility & Dual-NIC Isolation:** Caps `BCM43456` (`AP6256`) 5 GHz `bw_cap` to `VHT40` (`150 Mbps`, bypassing Broadcom firmware `7.45.96.192`'s broken `80 MHz` channel-context Auth TX path), maps internal CLM regulatory codes in DT, and isolates `eth0` (policy table `100`) from `wlan0` (policy table `200`) with BusyBox `ip` + ARP-flux suppression so wired and wireless work simultaneously on the same subnet.

### 4. Immutable A/B SquashFS + Lossless Stock Coexistence
- **Dual-Slot Safety:** The K2 eMMC has two independent firmware slots (`bootA`+`rootfsA` and `bootB`+`rootfsB`). Both the USB `.img` ([nix/mk-usb-ota.py](nix/mk-usb-ota.py)) and SSH deployer ([nix/deploy-os.py](nix/deploy-os.py)) write **exclusively to the inactive slot**, verify page-cache-dropped MD5 readbacks on eMMC, and keep the other slot armed as `boot_safe`.
- **Isolated `/etc` Overlay:** K2OS mounts its writable `/etc` overlay from `/overlay/k2os/{upper,work}`, copying your existing Wi-Fi config, Dropbear SSH keys, root password hash (`$5$`/`$1$` compatible), and timezone on first boot **without modifying stock `/overlay/upper`**. Rolling back boots your exact pre-install Creality environment.
- **Declarative Nix + Full-System QEMU Verification:** Every build artifact is pinned in [flake.nix](flake.nix), verified by **`466+` Rust workspace tests + `593` Python/OS/kernel/OTA reference unit tests** (including stock `swupdate -c` validation and 100% Kconfig fragment verification) and a **`16`-check ARMv7 Linux `6.18.64` QEMU Zero-Python system integration suite** verifying single-inode `k2bin` (`19` `argv[0]` names / `12` primary applets), `k2init` `PID 1` supervision & crash recovery, `k2klippy` (`CPU1` Jinja2 AST + bounded `O(1)` `virtual_sdcard` print lifecycle), `k2raker` (`:80`/`:7126`/`:4409`/`:4408` `.gz`-only `sendfile(2)` Mainsail + `/webcam/` proxy), internal-TLS `wpa_supplicant`, and reboot persistence ([tests/test_phase3_qemu.py](tests/test_phase3_qemu.py)).

---

## What Works

| Subsystem | K2-OpenKlipper Implementation |
| :--- | :--- |
| **Klipper & Moonraker** | Pure-Rust `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`, 7-tag/17-filter Jinja2 macro AST compiler, bounded `O(1)` 64 KiB `virtual_sdcard` streaming, `SMART_HOME_Z` warm fast-homing, in-process `k2chelper` + `k2fast` `2,048`-move 7-segment S-curve planner + `k2prtouch`) + pure-Rust `k2raker` (`API 1.4.0` on `:7126` / `:80`) |
| **Web UI** | **Hark Mainsail** (`v2.18.2-hark.3` served directly by `k2raker` on **`:80`, `:4409`, and `:4408`** from `.gz`-only SquashFS assets via zero-copy `sendfile(2)` + transparent `flate2` gunzip fallback): CFS slot panel, external-spool card, PA/flow test launchers, control-centre dashboard |
| **Touchscreen UI** | **Pure-Rust `k2screen` + `k2splash`** linked into `k2bin` (`270°` landscape `/dev/fb0`, 4-bit AA **Inter 4.1** font atlas, `/run/k2raker-ui.sock` binary UI IPC, `PWM5` dimming/sleep with wake-touch absorption, rear-spool material/temp presets, internal-TLS `wpa_supplicant` Wi-Fi UI) |
| **Nozzle Load-Cell Probe** | Native in-process PRTouch v3 (`k2klippy` + `k2prtouch`): `PA15`/`PA8` optical bottom reference, strain-gauge Z home, dual-Z tilt, adaptive mesh, contamination guard ([docs/PRTOUCH.md](docs/PRTOUCH.md)) |
| **Closed-Loop FOC Servos** | `k2busd` (`SCHED_FIFO 40` + `mlockall`) + `k2klippy`: motor wake-up, sensorless stall homing with self-healing `x` `Kp` restore, live fault & MCU temperature monitoring, RAM-only parameter tuning ([docs/MOTOR-CONTROLLER.md](docs/MOTOR-CONTROLLER.md)) |
| **4-Slot CFS & Runout** | Load, purge, cut, unload, toolchanges, pre-loading take-up tension, automatic same-material runout failover, OrcaSlicer filament sync ([docs/CFS-PROTOCOL.md](docs/CFS-PROTOCOL.md)) |
| **Pressure Advance & Shaper** | In-process nozzle-pressure step-response calibration (`PA_CAL_RUN` / `PA_CAL_STATIC` via linked `k2pa`), 1600 Hz `lis2dw` toolhead accelerometer Welch PSD/FFT `SHAPER_CALIBRATE` ([docs/PA-CALIBRATION.md](docs/PA-CALIBRATION.md)) |
| **Cameras & Vision** | `k2cam` 720p15 H.264 WebRTC chamber stream (auto-seeded in Mainsail) + in-process `k2vision` K2 Plus nozzle-microscope optical PA/flow/offset calibration ([docs/SCREEN-AND-CAMERA.md](docs/SCREEN-AND-CAMERA.md)) |
| **Thermal & Print Safety** | K2 Plus PTC chamber heater (`hark_chamber` with fan-tach watchdog), high-temp extruder PID (`>280 °C`), hotend/part-fan tach fault pause, X/Y/E closed-loop servo fault detection, automatic belt tensioners (`BELT_TENSION`) |

### Supported Hardware

| Model | Board / ID | Status |
| :--- | :--- | :--- |
| **K2 Plus** | `F008` (`CR0CN240110C10` / `CR0CN240319C13`, `structure_version=0`) | **Live-verified on hardware** (Zero-Python `~13.2 MiB` A/B OS, pure-Rust `k2mcu-fw` + 5 `k2foc-fw` RS485 servos + `lis2dw`, dual-Z tilt, chamber heater, dual cameras, 5 GHz Wi-Fi, full prints; CFS on Plus still needs community test) |
| **K2 / K2 Combo** | `F021` (with or without CFS) | **Live-verified** (open stack, CFS multi-colour prints, runout failover, strain-gauge PA, rear spool auto-detection) |
| **K2 Pro** | `F012` | Shares `F021` motor/board layout; community verification welcome ([docs/K2-PLUS-BETA.md](docs/K2-PLUS-BETA.md)) |

---

## Quickstart: Install in Two Minutes

Full step-by-step instructions (including OrcaSlicer profiles and rollback) are in **[docs/INSTALL.md](docs/INSTALL.md)**.

### Option 1 — USB Stick from Stock Creality OS *(No SSH Needed)*

1. Build (or download) the Creality USB OTA image:
   ```bash
   nix build '.?submodules=1#usb-ota-img'
   # Produces: result/CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img (42.5 MiB)
   ```
2. Copy `CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img` to the root of a **FAT32** or **exFAT** USB stick and plug it into an idle printer running Creality OS (`1.1.7.0` / `1.1.8.0`).
3. Tap **Upgrade** on the touchscreen. In ~2 minutes the printer reboots into **K2-OpenKlipper OS** with **`k2screen`** on the display and **Hark Mainsail** at `http://<PRINTER-IP>/` (also `:4409`).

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
nix flake check '.?submodules=1'   # 466+ Rust workspace tests + 593 Python/OS/kernel/OTA reference tests + shellcheck
nix run '.?submodules=1#qemu-test' # Boot real ARMv7 Zero-Python SquashFS + Linux 6.18.64 in QEMU (16 checks)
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
- **Do not flash generic upstream Klipper MCU firmware onto the sub-boards:** Upstream Klipper lacks the K2's `CS1237` `prtouch` and `transparent_send` RS485 extensions (and the K2 series has no separate `bed_mcu`). Pure-Rust `k2mcu-fw` (`k2mc_001_000` / `k2nz_001_000`) is live print-verified on K2 Plus (`F008`) with two-way rollback to stock via `k2-flash-mcu` / `k2busd dfu flash-mcu`; hardware validation on `F021` / `F012` remains pending ([docs/MCU-STEPGEN-HARDWARE.md](docs/MCU-STEPGEN-HARDWARE.md)).
- **Never embed quotes inside U-Boot `boot_normal`:** Creality's U-Boot `2018.07` uses `cli_simple_parse_line` (no Hush quote stripping); `deploy-os` and `mk-usb-ota.py` enforce unquoted commands automatically ([docs/NIX-DEPLOY.md](docs/NIX-DEPLOY.md)).

---

## Repository Layout

- [`flake.nix`](flake.nix) & [`nix/`](nix) — Declarative Zero-Python cross-compilation (`kernel-k2plus`, `rootfs-k2plus`, `k2-bins`, `mainsail` `.gz`-only bundle, `usb-ota-img`), `deploy-os`, and `check-printer`
- [`os/`](os) — Stage-1 POSIX `sh` `/init`, `k2init`-managed service definitions, BusyBox `ip` dual-NIC DHCP/Wi-Fi helpers, and default configs
- [`kernel/`](kernel) & [`patches/kernel/`](patches/kernel) — Mainline Linux `6.18.64-k2plus` (`CONFIG_RCU_NOCB_CPU=y`) device tree (`sun8i-t113i-creality-k2plus.dts`), Kconfig fragment, patches, and Android `bootimg` v2 packer
- [`k2bin/`](k2bin), [`k2busd/`](k2busd), [`k2cam/`](k2cam), [`k2chelper/`](k2chelper), [`k2fast/`](k2fast), [`k2foc-core/`](k2foc-core), [`k2foc-fw/`](k2foc-fw), [`k2gcode/`](k2gcode), [`k2init/`](k2init), [`k2klippy/`](k2klippy), [`k2mcu-core/`](k2mcu-core), [`k2mcu-fw/`](k2mcu-fw), [`k2pa/`](k2pa), [`k2prtouch/`](k2prtouch), [`k2raker/`](k2raker), [`k2screen/`](k2screen), [`k2vision/`](k2vision) — 17-crate pure-Rust workspace (13 host crates compiled into the single `~9.0 MiB` fat-LTO static ARMv7 musl `k2bin` binary, plus 4 `#![no_std]` bare-metal crates for `CH32V303` RISC-V FOC servos and `GD32F303` Cortex-M4F step-gen MCUs; `k2klippy/src/orca_filament_ids.json` embeds the OrcaSlicer filament preset catalog)
- [`config/`](config) & [`orca/`](orca) — K2 and generated K2 Plus Klipper configurations, override templates, and OrcaSlicer profiles
- [`tools/`](tools) & [`tests/`](tests) — Runtime tree assembler, K2 Plus config generator, PA/flow/motor analysis tools, Rust workspace tests, OS/kernel/OTA Python unit tests, and the `16`-check QEMU ARMv7 Zero-Python integration suite
- [`docs/`](docs) — Deep-dive documentation:
  [Install Guide](docs/INSTALL.md) · [Nix & A/B Deploy](docs/NIX-DEPLOY.md) · [Hardware & OS](docs/HARDWARE-AND-OS.md) · [Screen & Cameras](docs/SCREEN-AND-CAMERA.md) · [Nozzle-Cam Vision](docs/NOZZLE-CAM-VISION.md) · [PRTouch Probe](docs/PRTOUCH.md) · [CFS Protocol](docs/CFS-PROTOCOL.md) · [Motor Controller](docs/MOTOR-CONTROLLER.md) · [FOC Hardware & Porting](docs/MOTOR-FOC-HARDWARE.md) · [FOC & Kinematics Co-Design](docs/MOTOR-FOC-KINEMATICS-INTEGRATION.md) · [PA Calibration](docs/PA-CALIBRATION.md) · [Start Sequence](docs/START-SEQUENCE.md) · [K2 Plus First Run](docs/K2-PLUS-BETA.md) · [Project Status](docs/PROJECT-STATUS.md) · [Next Projects](docs/NEXT-PROJECTS.md)

---

## Legal, Provenance & Credits

**Zero proprietary Creality binaries or firmware images are included or redistributed in this repository** (even the Broadcom Wi-Fi firmware is harvested locally on-device from your printer's own factory partition during install). Protocol knowledge was developed through clean-room traffic observation, published GPL sources, and hardware interoperability testing. Klipper-derived code is licensed under **GNU GPLv3** ([COPYING](COPYING)); third-party component provenance is documented in [THIRD_PARTY.md](THIRD_PARTY.md). Not affiliated with or endorsed by Creality; modifying printer software is at your own risk.

Originally created by **[Hark Tech](https://harktech.co.uk)** (Grant Harkness) on top of [Klipper](https://www.klipper3d.org/), [Moonraker](https://github.com/Arksine/moonraker), [Mainsail](https://github.com/mainsail-crew/mainsail), and [HelixScreen](https://github.com/prestonbrown/helixscreen), with thanks to [Jacob10383](https://github.com/Jacob10383/k2-plus-custom-firmware) (GPLv3 K2 Plus custom firmware research), Dmitry Butyugin (`pa_tester`), and Stefan Hermann (CNC Kitchen PATuner).
