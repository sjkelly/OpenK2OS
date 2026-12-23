# Project status

Status at `v0.4.25-alpha.1+` (originally developed on K2 `F021`, live-verified on
K2 Plus `F008` / `CR0CN240319C13` running the **100% Zero-Python Pure-Rust
K2-OpenKlipper OS**: mainline Linux `6.18.64-k2plus` (`CONFIG_RCU_NOCB_CPU=y`,
`irqaffinity=0 rcu_nocbs=1`, `vm.swappiness=10`) + **`~13.2 MiB`** `zstd -19` SquashFS
(`0` Python, `0` Bash, `0` OpenSSL, `0` `libstdc++`, `0` `s6`/`execline`,
`0` `nginx`, `0` `iproute2`, `0` `sqlite`), powered by pure-Rust **`k2screen` / `k2splash`**,
internal-TLS `wpa_supplicant`, and the single fat-LTO static ARMv7
musl multi-call binary **`k2bin`** (`-mcpu=cortex_a7 -mfpu=neon-vfpv4`).

At runtime, **`k2host`** unifies `k2klippy` + `k2chelper` + `k2fast` + `k2prtouch`
on isolated `CPU1` (`SCHED_FIFO 50/80` + `mlockall`, **`2–8%` `CPU1` load** during
active printing, **`0` `serde_json` allocations and `0` UDS syscalls on `CPU1`**)
with `k2raker` (Moonraker `API 1.4.0` + `.gz`-only zero-copy `sendfile(2)` Hark
Mainsail on `:80`, `:4409`, `:4408`, and `:7126` + `/run/k2raker-ui.sock` binary UI IPC)
and `k2busd` (`SCHED_FIFO 40`) in-process on `CPU0` via wait-free hazard-pointer
`ArcSwap` telemetry snapshots, while preserving `/tmp/klippy_uds` and
`/var/run/k2busd.sock` on `CPU0` for CLI tools.

- Historical stock-parity completion is tracked in [PARITY-MASTER-PLAN.md](PARITY-MASTER-PLAN.md).
- Next-generation motion, viscoelastic rheology, spatial shaping, $G^2$ spline blending, FOC ADRC, and optical metrology projects are tracked in [NEXT-PROJECTS.md](NEXT-PROJECTS.md).

## What works on K2 (`F021`) and K2 Plus (`F008`)

| Area | Current result |
| --- | --- |
| Unified real-time host (`k2host`) | Single-process affinity-isolated `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`, 7-tag/17-filter Jinja2 AST, `O(1)` 64 KiB `VirtualSdcard` streaming, `4,096`+ auto-growing 7-segment S-curve planner with constant-curvature arc coalescing & Z-height kinematics taper) + `k2raker` & `k2busd` (`CPU0`, wait-free `ArcSwap` zero-IPC telemetry, in-process epoch `RESTART`/`FIRMWARE_RESTART`) |
| Extrusion & viscoelastic PA | Carreau non-linear shear-thinning PA (`EXPONENT`, `REF_VELOCITY`), high-flow droop compensation (`SET_FLOW_DROOP`), **XY-shaper-synchronized extrusion (`Synced PA`)**, and **2-state Maxwell viscoelastic PA** (`SLOW_SMOOTH_TIME`, `SLOW_WEIGHT`, `VE_LEAD`) |
| Zero-waste pre-print `SMART_PRIME_CAL` | Stage-1 `800 Hz` HX711 chute staircase solving shear-thinning $n$, cold-core/slip `SET_MAX_FLOW`, moisture pops, and 2-state viscoelastic relaxation + Stage-2 pre-warmed `1600×1200` optical Flow+Z (Zone A) & Non-Linear PA+Droop (Zone B) calibration with anti-ooze post-camera re-prime |
| Predictive thermal & safety control | Lookahead volumetric-flow + part-fan hotend feedforward with online `(K_flow, K_fan)` adaptation (**`0.297 °C` RMS / `-0.000 °C` mean hotend error** across 150-layer Benchy under `100%` part fan), high-temp PID (`>280 °C`), `20 s / 2.0 °C` `verify_heater`, and `VerifyHeater::check_sample_jump` thermistor step-discontinuity emergency stop |
| In-print health & post-print audit | Closed-loop `ExtrusionHealthMonitor` (HX711 squeeze-adapted force + FOC `iq` partial-clog auto-derate, upstream tangle, slip detection, and online thermal tare-drift tracking), `PRINT_MODEL_REPORT` (`print_model_telemetry.jsonl`), and `END_PRINT` `1600×1200` (`48.5 px/mm`) specular-immune down-facing microscope `POST_PRINT_SURFACE_AUDIT` |
| Cold boot & open-source MCUs + FOC servos + aux RS485 nodes | **All 10 printer MCUs running 100% open-source Rust:** both `GD32F303` Klipper step-generation MCUs (`k2mcu-fw` `k2mc_001_000` on `mcu` `GD32F303RET6` + `k2nz_001_000` on `nozzle_mcu` `GD32F303CBT6` with dynamic `USART3` `625k`/`1.25M` bridge tracking, bundled in `/opt/k2-openklipper/firmware/k2mcu/` with `/usr/bin/k2-flash-mcu`, live print-verified through `500 mm/s @ 15,000 mm/s²`, `0.0023 mm` std-dev PRTouch probing, AC bed/chamber PTC `M112` cutoffs, calibration cube `0.991` top-surface fusion, and full 150-layer PLA Benchy with `0` invalid bytes, `0.297 °C` hotend RMS, `A/B = 1.02`, and `R² = 0.950` CS1237 force fit), all 5 RS485 closed-loop servos (`X/Y/Z/Z1` `023`, `E` `022`) running `k2foc-fw` (`28.571 kHz` FOC + LESO/ADRC + FWC up to `800 mm/s` + `0x17` synchronized trace buffer + `FOC_SERVO_AUTOTUNE` with `Synced PA` `time_offset` + dynamic `0x0D` `625k`/`1.25M` baud with `12 MHz`/`6 MHz` HSE standby), both `CH32V003` (`RV32EC`) motorized strain-gauge belt tensioners (`0x21` X / `0x22` Y) running `k2belt-fw` (`k2b0_023_002`, `5,128 B` with `2,040 B` guard below `0x0800_3C00` factory cal, `DMA1_Channel5` circular RX, `40 Hz` `CS1237` `0x1C` + 4-sample trimmed-mean filter at `0.053–0.090 N` RMS, `IWDG`, warm `0x0B` DFU, live `BELT_TENSION_STATUS` verified at `133 N` X / `132 N` Y), and the `GD32E230` (`Cortex-M23`) side-spool RFID reader (`0x11`) running `k2rfid-fw` (`k2r0_010_002`, `9,328 B`, `.data = 0 B`, `DMA_CH2` circular RX, immediate boot `FM175XX` probe verified `fm175xx_ok=1` / `VersionReg=0xA2` / `0` I2C errors, AES-128-ECB Mifare Classic + NTAG, `SIDE_RFID_STATUS` / `SIDE_RFID_READ`), **live-qualified on `/dev/ttyS5` at `1.25 Mbps` (`712.1 fps` / `1.40 ms`/frame, `93.2 ms` 512-sample FOC trace, `0 / 3,562` errors, `10.0 s` `SIGKILL` deadman auto-revert to `230.4k`)**, woken by `k2busd` (`SCHED_FIFO 40`) with `0` bus errors |
| Z reference & warm fast-home | `PA15` / `PA8` optical bottom switches (`KZ_ALIGN_BOTTOM`) + cumulative `Z_TILT_ADJUST` (`hark_z_tilt.json`) on cold start (`~100.4 s`), then `SMART_HOME_Z` single load-cell tap (`~9.8–15.0 s`, `<1 µm` repeatability) across warm prints |
| Adaptive mesh | Bicubic/Lagrange mesh with unhomed-Z travel guard, prime-tower coverage, and `K2MeshGuard` contamination check |
| CFS & external spool | 4-slot load, purge, cut, unload, mid-print toolchange, ERR8 retry, runout failover, and automatic rear-spool (`SLOT=E`) detection |
| Touchscreen & cameras | Pure-Rust `k2screen` / `k2splash` (`120 s` dim / `300 s` sleep via `PWM5`, binary `/run/k2raker-ui.sock` UI IPC), `k2cam` 720p15 V4L2 H.264 WebRTC (`/webcam/` + zero-eviction `/webcam/snapshot.h264`), and `PF2`-gated `k2vision` toolhead microscope |
| Idle power saving | Dynamic `schedutil` + `scaling_max_freq` `480 MHz @ 0.90 V` idle cap / `performance` `1200 MHz` active T113-i CPU scaling (`SET_CPU_GOVERNOR`), `k2foc-fw` `WFE`/`EXTI11` + `12 MHz HSE` (`PLLON=0`, `ADC1/2+SPI1` clock-gated) motor-MCU standby (`-12.5` to `-12.7 °C` total die-rise drop / `40–58%` cooler on `X/Y/Z/Z1`) + sub-deadtime `zazen_pwm_parked` hold, `300 s` chamber LED auto-off, `600 s` `idle_timeout` shutting down all fans/LED/nozzle-cam/background timers/motors, `300 s` cooldown fan cap, and `POWER_SAVE` standby macro |

## Known limitations

- One K2 (`F021`, with CFS) and one K2 Plus (`F008` / `CR0CN240319C13`, `1.1.8.0`,
  external spool) have been live-verified; K2 Pro (`F012`), multi-box CFS on K2 Plus,
  and `structure_version=1` boards still need community verification.
- Sub-board step-generation MCUs (`mcu` `GD32F303RET6` and `nozzle_mcu` `GD32F303CBT6`;
  the K2 series has no separate `bed_mcu`) are live print-verified on K2 Plus (`F008`)
  running pure-Rust `#![no_std]` `k2mcu-fw` (`k2mc_001_000` / `k2nz_001_000`) with full
  two-way stock rollback via `k2busd dfu flash-mcu` ([MCU-STEPGEN-HARDWARE.md](MCU-STEPGEN-HARDWARE.md));
  live hardware validation of `k2mcu-fw` on K2 (`F021`, including `PC1` `tmcuart` Z TMC2208)
  and K2 Pro (`F012`) remains open (unit- and emulator-verified only so far).
- On stock Creality `mot2_002_081` motor firmware, speed-loop notch filters
  (`0x92–0x9d`) and torque-ripple tables (`0x9e–0xa7`) are locked in ROM while
  RAM-tunable `Kp`, feedforward, and `LESO` registers (`0x42–0x79`) remain open;
  flashing open-source Rust `k2foc-fw` (live-verified across all 5 axes on K2
  Plus `F008`; see [MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md))
  unlocks full servo, `0x17` trace, and standby power control.
- Updates are built declaratively via Nix and flashed atomically to the inactive
  A/B slot rather than mutating SquashFS in place ([NIX-DEPLOY.md](NIX-DEPLOY.md)).
- Power-loss recovery (`PLR_STATUS` / `PLR_RESUME`) has full Rust unit coverage but
  still needs structured physical AC-pull testing across multi-hour prints.

## Release gates

### Beta

- validate on K2 Pro (`F012`) and CFS-equipped K2 Plus units
- structured physical power-loss resume (`PLR_RESUME`) and multi-hour chamber-heated (`60 °C`) endurance runs
- complete high-priority control/metrology roadmap items in [NEXT-PROJECTS.md](NEXT-PROJECTS.md)

### Stable

- multiple multi-hour prints across PLA, PETG, ABS/ASA, and TPU without timing or thermal faults
- validated failure handling for thermistor faults, runout failover, partial-clog auto-derate, CFS jams, and MCU restarts
- reproducible signed release USB `.img` and A/B upgrade artifacts from `flake.nix`

## Evidence standard

When reporting a hardware test result, include:

1. printer model and board revision (`F021`, `F012`, `F008`)
2. stock MCU / CFS firmware versions
3. repository commit hash and `printer-overrides.cfg` delta
4. exact G-code command or sliced print profile
5. relevant, sanitised `klippy` / Moonraker log excerpts and telemetry metrics
6. whether motion, heaters, CFS, and recovery were physically supervised

Never publish tokens, passwords, Wi-Fi details, device serial numbers, or
private network information.
