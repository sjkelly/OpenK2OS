# K2-OpenKlipper

**A mainline Linux `6.18` LTS + `13.25 MiB` immutable SquashFS operating system and 100% open-source pure-Rust firmware stack spanning the host SoC and all 10 printer MCUs on the Creality K2 series — installable in two minutes from a USB stick, with zero cloud daemons and instant A/B rollback to stock.**

The Creality K2, K2 Pro, and K2 Plus pair serious mechanical hardware—closed-loop FOC servos, dual-motor Z tilt, a 24-bit nozzle strain-gauge load cell, motorized belt tensioners, a hardware H.264 chamber camera, a `20.6 µm/px` toolhead nozzle microscope, an active PTC chamber heater, side-spool RFID, and a 4-slot CFS—with a locked-down 2019 Linux `5.4` OpenWrt appliance. Stock firmware hides probing (`prtouch_v3`), CFS (`box_wrapper`), motor control, camera streaming, and the UI inside proprietary daemons orchestrated by Creality's `master-server`, burns RAM and eMMC flash, locks every serial bus to `230.4 kbps`, and ships closed MCU binaries with known lockup and thermal-safety quirks.

**K2-OpenKlipper** replaces that entire stack from kernel to bare-metal silicon with a **21-crate Zero-Python Pure-Rust workspace (`~254 kLOC` across 5 CPU architectures)**:
- **Host OS (`k2os`):** Custom Thumb-2 **mainline Linux `6.18.64` LTS** (`4.64 MiB` `zImage`) + **`13.25 MiB`** immutable `zstd -19` SquashFS (**10× smaller than stock**; **`0` Python, `0` Bash, `0` OpenSSL, `0` `libstdc++`, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`, `0` `sqlite`, `0` `ffmpeg`, `0` OpenCV** — just `13` `/nix/store` paths).
- **Unified Real-Time Host (`k2bin` / `k2host`):** One `10.8 MiB` static ARMv7 Cortex-A7 NEON musl binary (`rust-lld`, zero C/Zig cross-compiler dependencies) unifying pure-Rust `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`, `2–8%` CPU1 load during active printing) with `k2raker` (Moonraker `API 1.4.0` + `.gz` `sendfile(2)` **Hark Mainsail**) and `k2busd` (`SCHED_FIFO 40`) on `CPU0` via wait-free `ArcSwap` zero-IPC telemetry — alongside pure-Rust `k2init` (`PID 1`), `k2screen`/`k2splash`, `k2cam`, `k2gcode`, `k2pa`, and `k2vision`.
- **All 10 Printer MCUs Open-Sourced in `#![no_std]` Rust:** Bundled directly inside the SquashFS OS and updated in ~26 seconds with one self-healing command (`k2-flash-fleet --execute --only stale`, with full two-way rollback to stock): both `GD32F303` step-generation MCUs (`k2mcu-fw`), all 5 `CH32V303` RISC-V FOC servos (`k2foc-fw`), both `CH32V003` belt tensioners (`k2belt-fw`), and the `GD32E230` side-spool RFID reader (`k2rfid-fw`).

![Mainsail Hark K2 edition: control centre and CFS panel](docs/img/mainsail-dashboard.png)

---

## Why K2-OpenKlipper Over Stock Firmware?

- **100% Open-Source Silicon-to-UI (Host + All 10 MCUs, Zero Cloud):** Every sensor, closed-loop FOC servo, strain gauge, belt tensioner, RFID reader, PTC heater, camera, and touchscreen pixel is driven by auditable Rust firmware. Zero Creality telemetry, zero cloud daemons, `/etc/hosts` cloud sinkholing baked in, and 100% local LAN control (Hark Mainsail `:80`/`:4409`/`:4408`, Moonraker `:7126`, mDNS, direct OrcaSlicer).
- **5.4×–7.4× Faster Zero-Error Serial & RS-485 Buses:** Exact-divisor **`1,250,000 bps`** (`0.000%` clock error) on both host MCU UARTs (`/dev/ttyS2`, `/dev/ttyS3`, `< 0.5 ms` `srtt`) and dynamically promoted **`1,250,000 bps`** RS-485 (`/dev/ttyS5`, **`712.1 fps`**, `0/3,562` errors, `8.8×` faster `0x17` servo trace downloads) with automatic `230.4 kbps` fallback for stock CFS (`0x01`) and a brick-proof `10 s` deadman auto-revert.
- **Physics-First Motion, Rheology & Optical Print Quality:** 7-segment constant-jerk S-curve lookahead (`4,096+` moves) with `24 V` CoreXY FOC voltage-ellipse limiting; Carreau non-linear shear-thinning PA, flow-droop compensation, **XY-shaper-synchronized extrusion (`Synced PA`)** with servo delay alignment (`time_offset`), and **2-state Maxwell viscoelastic PA**; zero-extra-waste pre-print **`SMART_PRIME_CAL`** fusing the `800 Hz` nozzle load cell with the `20.6 µm/px` (`1600×1200`) coaxial-LED nozzle microscope (`k2vision`) plus automatic `END_PRINT` **`POST_PRINT_SURFACE_AUDIT`** (`0.991` top-surface fusion verified).
- **Real Hardware Safety (Fixing Stock Firmware Bugs):** Independent on-MCU **`McuThermalGuard`** (cuts heaters on thermal runaway or EMI-filtered broken thermistors even if Linux hangs — replacing Creality's `fakeshutdown`); **`<= 35 µs` ISR `PB5 ~EN` cutoff** & `256 B` circular RX DMA in `k2foc-fw` (fixing stock's wedged-main-loop `100 °C` idle coil overheating and `100 B` multi-drop DMA overflow); `DMA1_Channel5` circular RX + `IWDG` in `k2belt-fw` (fixing stock's permanent-freeze `32 B` RX overflow bug); plus closed-loop `ExtrusionHealthMonitor` (2×2 load-cell × FOC `iq` fusion distinguishing downstream partial clogs from upstream spool tangles and stripped filament).
- **Whisper-Quiet Acoustics & Deep Idle Power Engineering:** Ultrasonic **`25 kHz` hardware `TIMER0` fan PWM** (zero audible whine) with closed-loop **`SET_FAN_RPM` PI control** and flicker-free **`2 kHz` chamber LEDs**. At idle, the entire machine steps down cleanly: T113-i at **`288 MHz @ 0.90 V`**, `simplefb` **TCON0 + display clock blanking** on screen sleep, boot-gated unused SoC PLLs, unplugged `eth0` PHY power-down/unbind, on-demand USB0 camera unbind (`0%` CPU, `0` USB IRQs/s), `wlan0` 802.11 power save, **`6 MHz HSE` FOC standby (`-12.7 °C` / `40–58%` cooler servo die rise)**, `< 1 µA` `CS1237` / `~10 µA` `FM175XX` sleep, and **`0` eMMC writes/s**.
- **Open-Standard Spool RFID + Multi-Material Ready:** `k2rfid-fw` supports both stock Creality AES-128 tags (`0x02`) and open **NFC Forum Type 2 NDEF / OpenPrintTag / Spoolman** tags (`0x15`) with zero-polling `PA6 → mcu:PA5` tap notifications, alongside full 4-slot CFS and automatic rear-spool (`SLOT=E`) support.
- **2-Minute Brick-Proof USB Install & Instant Rollback:** Copy one **`22.65 MiB`** `.img` (`< 1/6` of stock) to a USB stick and tap **Upgrade** on stock Creality OS — flashes strictly to the inactive A/B eMMC slot, never touches U-Boot flash, migrates Wi-Fi/SSH/password/timezone into an isolated overlay, and preserves stock Creality OS untouched in `boot_safe`.

---

## Measured Head-to-Head Metrics vs. Stock

All metrics below are measured on live **Creality K2 Plus (`F008` / `CR0CN240319C13`)** hardware (`Allwinner T113-i`, 2× ARM Cortex-A7 @ `1.2 GHz`, `512 MiB` DDR3L, `32 GiB` eMMC):

| Metric | Stock Creality OS (`1.1.8.0`) | K2-OpenKlipper (`k2os` + 10-MCU Rust FW) | Why It Matters |
| :--- | :--- | :--- | :--- |
| **Linux Kernel** | Allwinner BSP `5.4.61` (2019) | **Mainline `6.18.64-k2plus` LTS** (Thumb-2 + DCE, **`4.64 MiB`** `zImage`, `9.48 MiB` `vmlinux_mem`, `10.1 MiB` OP-TEE margin) | `irqaffinity=0 rcu_nocbs=1` isolates `CPU1`; cgroups v2, `LZ4` zram, `cma=4M`, `288–1200 MHz` DVFS, BBR + `fq`, WireGuard, pure lowmem (`HIGHMEM=n`) |
| **OS RootFS Size** | `132.5 MiB` gzip (`380.1 MiB` raw) | **`13.25 MiB`** `zstd -19` SquashFS (`34 MiB` raw, `13` Nix store paths, incl. UI + all 6 MCU FW images) | **`10×` smaller** (`< 4.5%` of `300 MiB` slot); `0` Python, `0` Bash, `0` OpenSSL, `0` `libstdc++`, `0` `nginx`, `0` `sqlite`, `0` `s6`, `0` `ffmpeg`, `0` OpenCV |
| **USB OTA `.img` Size** | `138.9 MiB` (includes `uboot`) | **`22.65 MiB`** (`~23.7 MB`, `uboot` omitted) | **`> 6×` smaller** than stock; accepted natively by stock Creality USB `swupdate`; bootloader flash is never touched |
| **Available & Locked RAM** | `~140–180 MiB` free (unpinned) | **`~399 MiB` free / `483 MiB`** (`82.5%` free), `~49 MiB` `mlockall`-pinned + `128 MiB` `LZ4` zram (`0` swap used) | Single-inode `k2bin` / unified `k2host`, zero-page-fault real-time pages, `vm.swappiness=10`, `POSIX_FADV_DONTNEED` streaming hygiene |
| **Host Real-Time Scheduling** | `SCHED_OTHER` Python + C | **`CPU1` isolated** (`2–8%` active load): `SCHED_FIFO 80` (`serialqueue`) · `SCHED_FIFO 50` (`k2klippy`) · `SCHED_FIFO 40` (`k2busd` `CPU0`) | Wait-free `ArcSwap` telemetry (`0` JSON/UDS syscalls on `CPU1`), `eventfd`/`epoll_pwait2`, zero Python GC pauses, `0` MCU retransmits |
| **MCU & RS-485 Buses** | `230.4 kbps` UART & RS-485 (`97.2 fps`, `8 ms` `tcdrain` floor) | **`1,250,000 bps` exact** host UARTs (`< 0.5 ms` `srtt`) & auto-scaled **`1,250,000 bps` RS-485 (`712.1 fps`, `1.40 ms` avg, `0/3,562` errs)** | `5.43×` UART & `7.35×` RS-485 throughput; `8.84×` faster `0x17` servo traces; auto-demotes to `230.4k` in standby with `10 s` deadman revert |
| **Sub-Board Firmware** | 10 closed MCUs (`fakeshutdown`, `100 B` FOC / `32 B` belt RX bugs) | **All 10 MCUs open-source `#![no_std]` Rust** (`k2mcu-fw`, `k2foc-fw`, `k2belt-fw`, `k2rfid-fw`) via `k2-flash-fleet` | Independent on-MCU `McuThermalGuard`, `<= 35 µs` `PB5` FOC cutoff, circular RX DMA on all nodes, `40 Hz` `CS1237` (`0.05 N` RMS), `0x15` NDEF RFID |
| **CoreXY Tracking & Hotend** | Asymmetric `X Kp=100 / Y Kp=300` (`7.76 µm` X RMS); reactive PID | **Matched FOC `Kp` (`2.36 / 2.70 µm` RMS, `3.3×` better X)**; adaptive `(K_flow, K_fan)` FF (**`0.297 °C` RMS / `-0.000 °C` mean** @ 100% fan) | Verified through **`800 mm/s @ 30,000 mm/s²`** (`0` retransmits), `0.0020 mm` PRTouch std-dev, and `0.991` optical top-surface fusion |
| **Fan Acoustics & Control** | `100 Hz` PWM whine; open-loop only | **Ultrasonic `25 kHz` hardware `TIMER0` PWM** + closed-loop **`SET_FAN_RPM` PI** (`±1.0%` steady error) + `2 kHz` LEDs | Zero audible PWM whine, linear `1,515–12,301 RPM` response, zero rolling-shutter camera banding, stall detection |
| **Idle Power & eMMC Wear** | Hot SoC/FOCs, continuous eMMC writes, always-on LCD/USB0/NIC | **`0` eMMC writes/s**, `288 MHz @ 0.90 V`, TCON0 blanking, `6 MHz HSE` FOC (**`-12.7 °C` / `40–58%` cooler**), USB0/`eth0` unbind, `wlan0` PS | Cooler electronics, drastically lower idle draw, and zero idle eMMC wear (`tmpfs` `/run`, `/tmp`, `/var`, bounded RAM logs) |
| **Chamber Camera (`720p15`)** | MJPEG / proprietary `webrtc` (`~850+ KB/s`) | **Pure-Rust `k2cam` H.264 WebRTC** (`~140 KB/s`, `236 KiB` `RssAnon`, pure-Rust DTLS/SRTP) | `~6×` lower Wi-Fi bandwidth; unbinds USB0 `10 s` after last viewer leaves (`0%` CPU, `0` USB IRQs/s at idle) |
| **Pre-Print Start & Prints** | Multi-cycle heat/cool probing | **Single heat cycle + `SMART_HOME_Z` (`9.8–15.0 s` warm vs `100 s` cold, `< 1 µm` repeat) + zero-waste `SMART_PRIME_CAL`** | Faster print starts with automatic rheological + optical calibration (`21m 37s` heated 3DBenchy vs `26m 09s+` Python) |
| **Cold Boot & Network** | Heavy `procd`; `5.4` `brcmfmac` fails on 80 MHz Wi-Fi 6/7 APs | **`1.15 s` splash · `3.2 s` Wi-Fi · `< 25 ms` `k2raker` · `< 10 s` Ready**; **`93 Mbps` wired / `150 Mbps` 5 GHz VHT40** | Fixes `BCM43456` 80 MHz Auth TX bug, `RTL8201F` warm-reboot reset, and dual-NIC policy routing; `0.00 forks/s` `k2init` supervision |

---

## System Architecture

```mermaid
flowchart TB
  subgraph HOST["Allwinner T113-i Host SoC (Mainline Linux 6.18.64 LTS, 13.25 MiB SquashFS, Single-Inode k2bin)"]
    subgraph CPU0["Cortex-A7 Core 0 — Control Plane & I/O (irqaffinity=0)"]
      INIT["k2init (PID 1: signalfd, cgroups v2, /dev/watchdog, s6-svscan/systemctl)"]
      KR["k2raker (:80/:4409/:4408 .gz sendfile Mainsail + :7126 Moonraker API 1.4.0)"]
      BUSD["k2busd (RS-485 Arbiter, SCHED_FIFO 40 + mlockall, zero-tcdrain)"]
      K2S["k2screen + k2splash (/dev/fb0 Inter 4.1 + PWM5/TCON0 blank + /run/k2raker-ui.sock)"]
      CAM["k2cam (On-Demand V4L2 H.264 -> Pure-Rust WebRTC WHEP)"]
    end
    subgraph CPU1["Cortex-A7 Core 1 — Isolated Hard Real-Time Motion (rcu_nocbs=1, mlockall)"]
      KL["k2klippy (FIFO 50/80, eventfd/epoll_pwait2, 2-8% load)\nIn-Process: k2chelper (SyncedVe PA) | k2fast (S-Curve + 24V Ellipse) | k2prtouch | k2pa | k2vision"]
    end
    KL <-->|"Wait-Free ArcSwap (Unified k2host: 0 CPU1 JSON/IPC)"| KR
    KL <-->|"In-Process Transport (Unified k2host)"| BUSD
    K2S <-->|"/run/k2raker-ui.sock"| KR
    KR -->|"WHEP /webcam/"| CAM
  end

  subgraph MCUS["100% Open-Source Pure-Rust Bare-Metal Silicon (All 10 Printer MCUs — k2-flash-fleet)"]
    MAIN["mcu: GD32F303RET6 (k2mcu-fw)\n500 ns TIMER1 Stepgen, 25 kHz PWM, McuThermalGuard, z_align, PC7"]
    NOZ["nozzle_mcu: GD32F303CBT6 (k2mcu-fw)\n1280 Hz CS1237, 1600 Hz LIS2DW, 25 kHz Fan, McuThermalGuard, USART3"]
    FOC["5x CH32V303CBT6 FOC Servos (k2foc-fw)\nX/Y/Z/Z1 (023, 50mΩ) + E (022, 20mΩ)\n28.571 kHz FOC, <=35 us PB5 Cutoff, 6 MHz HSE Standby"]
    AUX["2x CH32V003 Belt Tensioners (k2belt-fw, 40 Hz CS1237)\n1x GD32E230 Side RFID (k2rfid-fw, AES-128 + NDEF 0x15)\nOptional 4-Slot CFS (0x01)"]
  end

  KL <-->|"/dev/ttyS2 1.25 Mbps (IRQ->CPU1)"| MAIN
  KL <-->|"/dev/ttyS3 1.25 Mbps (IRQ->CPU1)"| NOZ
  NOZ -->|"PA15 -> !PC7 HW Probe Stop"| MAIN
  MAIN -->|"HW STEP/DIR + ~EN + PB3"| FOC
  NOZ -->|"HW STEP/DIR + USART3 1.25M"| FOC
  BUSD <-->|"/dev/ttyS5 Auto 1.25M <-> 230.4k RS-485"| FOC
  BUSD <-->|"/dev/ttyS5 Auto 1.25M <-> 230.4k RS-485"| AUX
```

### 21-Crate Pure-Rust Workspace (`Cargo.toml`)
- **Host multi-call runtime (13 crates → single `10.8 MiB` ARMv7 musl `k2bin` via `rust-lld`):**
  - [`k2bin/`](k2bin) (`19` `argv[0]` symlinks + unified single-process `k2host`), [`k2init/`](k2init) (`PID 1` supervisor + `s6-*`/`systemctl`), [`k2klippy/`](k2klippy) (pure-Rust Klipper host + Jinja2 AST + `O(1)` SD streaming + `SMART_HOME_Z` + `SMART_PRIME_CAL` + thermal FF + `ExtrusionHealthMonitor`), [`k2chelper/`](k2chelper) (`#![no_std]` kinematics, `SyncedVe` PA, `stepcompress`, `SCHED_FIFO 80` `serialqueue`), [`k2fast/`](k2fast) (`4,096+` 7-segment S-curve planner, arc coalescing, `24 V` CoreXY diamond envelope), [`k2prtouch/`](k2prtouch) (NEON `CS1237` + `LIS2DW` DSP), [`k2raker/`](k2raker) (Moonraker `API 1.4.0` + `.gz` `sendfile(2)` Hark Mainsail + binary UI IPC), [`k2gcode/`](k2gcode) (streaming `EXCLUDE_OBJECT` & thumbnails), [`k2busd/`](k2busd) (RS-485 arbiter + 4-family MCU DFU), [`k2cam/`](k2cam) (V4L2 H.264 → pure-Rust WebRTC WHEP), [`k2screen/`](k2screen) (Inter 4.1 `/dev/fb0` touchscreen UI + `k2splash`), [`k2pa/`](k2pa) (rheology + FFT shaper solver), [`k2vision/`](k2vision) (`20.6 µm/px` NEON optical CV engine).
- **Bare-metal `#![no_std]` MCU firmware (8 crates → 6 stamped `.bin` images across 4 ISA targets):**
  - [`k2mcu-core/`](k2mcu-core) & [`k2mcu-fw/`](k2mcu-fw) (`thumbv7em-none-eabi` Cortex-M4F `GD32F303RET6` `mcu` + `GD32F303CBT6` `nozzle_mcu`)
  - [`k2foc-core/`](k2foc-core) & [`k2foc-fw/`](k2foc-fw) (`riscv32imafc-unknown-none-elf` `CH32V303CBT6` `023` axis + `022` extruder servos)
  - [`k2belt-core/`](k2belt-core) & [`k2belt-fw/`](k2belt-fw) (`riscv32e-unknown-none-elf` `RV32EC` `CH32V003` X/Y belt tensioners)
  - [`k2rfid-core/`](k2rfid-core) & [`k2rfid-fw/`](k2rfid-fw) (`thumbv8m.base-none-eabi` Cortex-M23 `GD32E230` side-spool RFID reader)

---

## Supported Hardware

| Model | Board / ID | Status |
| :--- | :--- | :--- |
| **K2 Plus** | `F008` (`CR0CN240110C10` / `CR0CN240319C13`, `structure_version=0`) | **Live-verified end-to-end** (`13.25 MiB` A/B OS, mainline `6.18.64`, all 10 MCUs on open-source Rust firmware, `1.25 Mbps` UARTs & RS-485, `25 kHz` PWM + `SET_FAN_RPM`, dual-Z tilt, PTC chamber heater, dual cameras, 5 GHz Wi-Fi, full prints; multi-box CFS on Plus still needs community test) |
| **K2 / K2 Combo** | `F021` (with or without CFS) | **Live-verified** on host stack (CFS multi-colour prints, runout failover, rear spool auto-detection); bare-metal `k2mcu-fw` on `F021` (`PC1` TMC2208 Z) is unit/emulator-verified and awaits live hardware sign-off |
| **K2 Pro** | `F012` | Shares `F021` motor/board layout; community verification welcome ([docs/guides/K2-PLUS-FIRST-RUN.md](docs/guides/K2-PLUS-FIRST-RUN.md)) |

---

## Quickstart: Install in Two Minutes

Full step-by-step instructions (including OrcaSlicer profiles, 10-MCU flashing, and instant rollback) are in **[docs/guides/INSTALL.md](docs/guides/INSTALL.md)**.

### Option 1 — USB Stick from Stock Creality OS *(No SSH Needed)*

1. Build (or download) the Creality USB OTA image:
   ```bash
   nix build '.?submodules=1#usb-ota-img'
   # Produces: result/CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img (22.65 MiB)
   ```
2. Copy `CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img` to the root of a **FAT32** or **exFAT** USB stick and plug it into an idle printer running stock Creality OS (`1.1.7.0` / `1.1.8.0`).
3. Tap **Upgrade** on the touchscreen. In ~2 minutes the printer reboots into **K2-OpenKlipper OS** with **`k2screen`** on the display and **Hark Mainsail** at `http://<PRINTER-IP>/` (also `:4409`).

### Option 2 — Over SSH (`deploy-os`, With One-Shot Trial Boot)

```bash
export K2_PASSWORD='<root-password>'   # omit if using SSH keys

# Read-only pre-flight & live telemetry audit
nix run '.?submodules=1#check-printer' -- --host <PRINTER-IP>

# Flash inactive A/B slot, verify eMMC readback MD5, arm one-shot U-Boot trial, reboot & verify
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP>

# Persist the verified active slot as boot_normal (other slot stays boot_safe fallback)
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP> --persist-only
```

### Optional — Self-Heal / Upgrade All 10 MCUs to Open-Source Rust (`k2-flash-fleet`)

K2OS works with either stock MCU firmware (auto-falling back to `230.4 kbps`) or the bundled 10-MCU open-source Rust suite (unlocking `1.25 Mbps` buses, `25 kHz` fan PWM, `McuThermalGuard`, `6 MHz HSE` FOC standby, `40 Hz` belt tensioners, and `0x15` NDEF RFID). On an idle, cold K2 Plus (`F008`) over SSH:

```bash
k2-flash-fleet --status                    # audit all 10 live MCUs against bundled manifests
k2-flash-fleet --dry-run                   # validate every bundled image without touching k2host
k2-flash-fleet --execute --only stale      # safely update outdated MCUs (~26 s) and restart k2host
```

### Developer Build & Verification Commands

```bash
nix flake check '.?submodules=1'   # 590 Rust tests + 94 Python/OS/kernel/OTA/SysML tests + 4 bare-metal FW verifiers + shellcheck
nix run '.?submodules=1#qemu-test' # Boot real ARMv7 13.25 MiB SquashFS + Linux 6.18.64 in QEMU (16 checks)
nix run '.?submodules=1#coverage' -- --check # Coverage ratchet check (79.90% Rust 21-crate / 50.74% Python baseline)
```

---

## OrcaSlicer Setup

Import the ready-made profile from [`orca/`](orca) (**File > Import > Import Configs**):
- [`Creality K2 OpenKlipper.json`](orca/Creality%20K2%20OpenKlipper.json)
- [`Creality K2 Plus OpenKlipper.json`](orca/Creality%20K2%20Plus%20OpenKlipper.json) (plus [`0.8 nozzle`](orca/Creality%20K2%20Plus%200.8%20nozzle%20OpenKlipper.json) variants)

Point the printer connection at **`http://<PRINTER-IP>:7126`** (**Printer Agent: Moonraker**) so OrcaSlicer syncs loaded CFS slot materials and colours directly from Moonraker. Details and manual G-code snippets are in [docs/guides/INSTALL.md](docs/guides/INSTALL.md#set-up-orcaslicer) and [config/ORCA-K2-PROFILE.cfg](config/ORCA-K2-PROFILE.cfg).

---

## Hard-Won Hardware Safety Notes

- **Never enable motor speed-loop `FAL` (param `0x5e`):** On stock `mot2_002_081`, it works during motion but locks X/Y motor controllers off RS-485 when idle until a full AC power cycle ([docs/firmware/MOTOR-CONTROLLER.md](docs/firmware/MOTOR-CONTROLLER.md)).
- **Never write motor flash parameters (opcode `0x07`):** Both `k2busd` and `k2foc-fw` block `0x07` and calibration IDs (`0x09`/`0x0a`/`0x19`), keeping factory motor tuning strictly read-only.
- **Do not flash generic upstream Klipper MCU firmware onto the sub-boards:** Upstream Klipper lacks the K2's `CS1237` `prtouch`, `z_align`, and `transparent_send` extensions (and the K2 series has no separate `bed_mcu`). Use bundled `k2mcu-fw` via `k2-flash-fleet` / `k2-flash-mcu` (live print-verified on K2 Plus `F008` with two-way stock rollback; `F021`/`F012` hardware validation pending — [docs/firmware/MCU-STEPGEN-HARDWARE.md](docs/firmware/MCU-STEPGEN-HARDWARE.md)).
- **Never embed quotes inside U-Boot `boot_normal`:** Creality's U-Boot `2018.07` uses `cli_simple_parse_line` (no Hush quote stripping); `deploy-os` and `mk-usb-ota.py` enforce unquoted commands automatically ([docs/platform/NIX-DEPLOY.md](docs/platform/NIX-DEPLOY.md)).

---

## Documentation

Browse the full documentation index in **[docs/README.md](docs/README.md)**:

- **User Guides ([`docs/guides/`](docs/guides)):** [Install Guide](docs/guides/INSTALL.md) · [K2 Plus First-Run Checklist](docs/guides/K2-PLUS-FIRST-RUN.md) · [Start Sequence](docs/guides/START-SEQUENCE.md) · [PA & Viscoelastic Calibration](docs/guides/PA-CALIBRATION.md) · [Nozzle-Cam Vision](docs/guides/NOZZLE-CAM-VISION.md) · [PRTouch Probe](docs/guides/PRTOUCH.md) · [Screen & Cameras](docs/guides/SCREEN-AND-CAMERA.md)
- **OS, Kernel & Build ([`docs/platform/`](docs/platform)):** [Hardware, Kernel & OS](docs/platform/HARDWARE-AND-OS.md) · [Nix Build & A/B Deploy](docs/platform/NIX-DEPLOY.md) · [Test Coverage](docs/platform/COVERAGE.md)
- **Bare-Metal Firmware & Protocols ([`docs/firmware/`](docs/firmware)):** [Step-Gen MCUs (`k2mcu-fw`)](docs/firmware/MCU-STEPGEN-HARDWARE.md) · [FOC Servo Protocol](docs/firmware/MOTOR-CONTROLLER.md) · [FOC Hardware (`k2foc-fw`)](docs/firmware/MOTOR-FOC-HARDWARE.md) · [FOC & Kinematics Co-Design](docs/firmware/MOTOR-FOC-KINEMATICS-INTEGRATION.md) · [FOC Commissioning](docs/firmware/MOTOR-FOC-COMMISSIONING.md) · [Belt Tensioners (`k2belt-fw`)](docs/firmware/BELT-TENSIONER-HARDWARE.md) · [Side RFID (`k2rfid-fw`)](docs/firmware/RFID-READER-HARDWARE.md) · [CFS Protocol](docs/firmware/CFS-PROTOCOL.md)
- **Architecture & Roadmap ([`docs/project/`](docs/project)):** [SysML v2 Architecture](docs/ARCHITECTURE-SYSML.md) · [Project Status](docs/project/PROJECT-STATUS.md) · [Roadmap (`NEXT-PROJECTS`)](docs/project/NEXT-PROJECTS.md)

---

## Legal, Provenance & Credits

**Zero proprietary Creality binaries or firmware images are included or redistributed in this repository** (even the Broadcom Wi-Fi firmware is harvested locally on-device from your printer's own factory partition during install). Protocol knowledge was developed through clean-room traffic observation, published GPL sources, and hardware interoperability testing. Klipper-derived code is licensed under **GNU GPLv3** ([COPYING](COPYING)); third-party component provenance is documented in [THIRD_PARTY.md](THIRD_PARTY.md). Not affiliated with or endorsed by Creality; modifying printer software is at your own risk.

Originally created by **[Hark Tech](https://harktech.co.uk)** (Grant Harkness) on top of [Klipper](https://www.klipper3d.org/), [Moonraker](https://github.com/Arksine/moonraker), and [Mainsail](https://github.com/mainsail-crew/mainsail), with thanks to [Jacob10383](https://github.com/Jacob10383/k2-plus-custom-firmware) (GPLv3 K2 Plus custom firmware research), Dmitry Butyugin (`pa_tester`), and Stefan Hermann (CNC Kitchen PATuner).
