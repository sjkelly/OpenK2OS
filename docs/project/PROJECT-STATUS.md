# Project Status

Status at `v0.4.25-alpha.1+` (originally developed on K2 `F021`, live-verified end-to-end on K2 Plus `F008` / `CR0CN240319C13` running the **100% Open-Source Pure-Rust K2-OpenKlipper Stack** across both the host SoC and all 10 printer MCUs):
- **Host OS (`k2os`):** Custom Thumb-2 mainline Linux `6.18.64-k2plus` (`4.64 MiB` `zImage`, `irqaffinity=0 rcu_nocbs=1`, `LZ4` zram, `cma=4M`, `288–1200 MHz` DVFS, `simplefb` `TCON0` blanking) + **`13.25 MiB`** `zstd -19` SquashFS (`34 MiB` raw, `13` `/nix/store` paths; `0` Python, `0` Bash, `0` OpenSSL, `0` `libstdc++`, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`, `0` `sqlite`), packaged into a **`22.65 MiB`** brick-proof USB OTA `.img`.
- **Unified Real-Time Host (`k2bin` / `k2host`):** Single `10.8 MiB` static ARMv7 NEON musl binary (`rust-lld`, 21-crate workspace) unifying `k2klippy` + `k2chelper` + `k2fast` + `k2prtouch` + `k2pa` + `k2vision` on isolated `CPU1` (`SCHED_FIFO 50/80` + `mlockall`, `eventfd`/`epoll_pwait2`, **`2–8%` `CPU1` load**, `0` JSON/UDS syscalls on `CPU1`) with `k2raker` (Moonraker `API 1.4.0` + `.gz` `sendfile(2)` Hark Mainsail on `:80`/`:4409`/`:4408`/`:7126` + `/run/k2raker-ui.sock` binary UI IPC) and `k2busd` (`SCHED_FIFO 40`) on `CPU0` via wait-free `ArcSwap` telemetry, supervised by `k2init` (`PID 1`, `signalfd`, cgroups v2, `/dev/watchdog`).

- Full systems architecture & requirements traceability: [../ARCHITECTURE-SYSML.md](../ARCHITECTURE-SYSML.md)
- Active forward roadmap: [NEXT-PROJECTS.md](NEXT-PROJECTS.md)

## What Works on K2 (`F021`) and K2 Plus (`F008`)

| Area | Current Live-Verified Capability |
| :--- | :--- |
| **Unified real-time host (`k2host`)** | Single-process affinity-isolated `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`, 7-tag/17-filter Jinja2 AST, `O(1)` 64 KiB `VirtualSdcard` streaming, `4,096+` 7-segment S-curve planner with constant-curvature arc coalescing, `24 V` CoreXY FOC voltage-ellipse limiter & Z-height taper) + `k2raker` & `k2busd` (`CPU0`, wait-free `ArcSwap` zero-IPC telemetry) |
| **All 10 printer MCUs in open-source Rust** | Bundled under `/opt/k2-openklipper/firmware/` and automatically self-healed on OS boot via `/usr/libexec/k2-fleet-autoheal` (`k2-flash-fleet --auto`, 10/10 live audit incl. `foc-e(022)`, once-per-bundle manifest hash stamp, preserves intentional `STOCK` rollbacks): **2× `GD32F303` step-gen MCUs** (`k2mcu-fw` `k2mc_001_002` / `k2nz_001_002`, exact `1.25 Mbps` host UARTs, `500 ns` `TIMER1` stepping verified at `800 mm/s @ 30,000 mm/s²`, ultrasonic `25 kHz` blower PWM + slicer-transparent `SET_FAN_RPM_MODE` / `SET_FAN_RPM` PI, unified `2 kHz` `TIMER2`/`TIMER4` aux/exhaust/LED PWM, `EXTI` zero-poll `ButtonsGroup`, two-regime on-MCU `McuThermalGuard`), **5× `CH32V303` FOC servos** (`k2foc-fw`, `28.571 kHz` FOC + LESO + FWC, `<= 35 µs` `PB5` cutoff, `0x17` `512`-sample trace, `FOC_SERVO_AUTOTUNE`, `6 MHz HSE` standby), **2× `CH32V003` belt tensioners** (`k2belt-fw` `k2b0_023_002`, `DMA1_Channel5` circular RX, `40 Hz` `CS1237` + 4-sample trimmed-mean at `0.053–0.090 N` RMS), and **1× `GD32E230` side RFID** (`k2rfid-fw` `k2r0_010_004`, `DMA_CH2` + `10 ms` `TIMER5` `WFI` + `FM175XX` `PowerDown`, Creality AES-128 `0x02` + Type 2 NDEF/OpenPrintTag/Spoolman `0x15` + event-driven `~PA5` notify) |
| **High-speed `1.25 Mbps` UART & RS-485** | Exact `0.000%`-error **`1,250,000 bps`** on `/dev/ttyS2` & `/dev/ttyS3` (`< 0.5 ms` `srtt`), auto-promoted **`1,250,000 bps`** RS-485 on `/dev/ttyS5` (`712.1 fps`, `1.40 ms` avg, `0/3,562` errors) **and `nozzle_mcu ↔ 022` `USART3`** (`e_bus_baud = 1250000`, `10 s` mirrored deadman revert, instant broadcast `0x0D` `FIRMWARE_RESTART` recovery), demoting cleanly to `230.4 kbps` (`6 MHz HSE` standby) when idle (`MOTOR_BUS_BAUD`) |
| **Extrusion & viscoelastic PA** | Carreau non-linear shear-thinning PA (`EXPONENT`, `REF_VELOCITY`), high-flow droop compensation (`SET_FLOW_DROOP`), **XY-shaper-synchronized extrusion (`Synced PA` + `TIME_OFFSET`)**, and **2-state Maxwell viscoelastic PA** (`SLOW_SMOOTH_TIME`, `SLOW_WEIGHT`, `VE_LEAD`) |
| **Zero-waste `SMART_PRIME_CAL`** | Stage-1 `800 Hz` `CS1237` chute staircase solving shear-thinning $n$, cold-core/slip `SET_MAX_FLOW`, moisture pops, and 2-state viscoelastic relaxation (`FILAMENT_CAL_CHUTE` on demand) + Stage-2 pre-warmed `1600×1200` optical Flow+Z (Zone A) & Non-Linear PA+Droop (Zone B) with glare/U-turn hardening and swap invalidation |
| **Predictive thermal & safety control** | Adaptive `(K_flow, K_fan)` lookahead hotend feedforward (**`0.297 °C` RMS / `-0.000 °C` mean** error across 150-layer Benchy under `100%` part fan), high-temp PID (`> 280 °C`), two-regime on-MCU `McuThermalGuard` (cold no-rise + hot detached-thermistor supervision), cold-boot multi-sensor thermal sanity cross-check (`webhooks.thermal_sanity_warning`), and host `VerifyHeater::check_sample_jump` step-discontinuity cutoff |
| **In-print health & post-print audit** | Closed-loop `ExtrusionHealthMonitor` (2×2 `CS1237` nozzle force × `022` FOC `iq` partial-clog auto-derate, upstream tangle, stripped filament detection), `PRINT_MODEL_REPORT`, and `END_PRINT` `1600×1200` (`20.6 µm/px`) `POST_PRINT_SURFACE_AUDIT` (`0.991` top-surface fusion verified) |
| **Z reference & warm fast-home** | `PA15` / `PA8` optical bottom switches (`KZ_ALIGN_BOTTOM`) + cumulative `Z_TILT_ADJUST` (`hark_z_tilt.json`) on cold start (`~100.4 s`), then `SMART_HOME_Z` single load-cell tap (`~9.8–15.0 s`, `< 1 µm` repeatability; `0.0020 mm` PRTouch std-dev) across warm prints |
| **Adaptive mesh, CFS & rear spool** | Prime-tower-aware adaptive mesh + `BED_MESH_CHECK`; 4-slot CFS load/purge/cut/unload/toolchange/ERR8 retry/runout failover (`F021`), automatic rear-spool (`SLOT=E`) mode, and OrcaSlicer filament sync |
| **Touchscreen & cameras** | Pure-Rust `k2screen` / `k2splash` (`Inter 4.1`, `/run/k2raker-ui.sock` binary UI IPC, 3×3 nozzle-swap maintenance grid, `PWM5` + `simplefb` `TCON0` sleep), pure-Rust `k2cam` 720p15 H.264 WebRTC (on-demand USB0 unbind/rebind), and `PF2`-gated `k2vision` nozzle microscope |
| **System-wide idle power saving** | `288 MHz @ 0.90 V` T113-i idle OPP, `simplefb` `TCON0` + display clock blanking, unused boot PLLs gated (`clk_ignore_unused` removed), unplugged `eth0` PHY power-down/unbind, `k2cam` USB0 unbind, `wlan0` 802.11 power save, `6 MHz HSE` FOC standby (`-12.7 °C` / `40–58%` cooler die rise), `< 1 µA` `CS1237` / `~10 µA` `FM175XX` + `WFI` sleep, `0` idle eMMC writes/s, and `POWER_SAVE` macro |

## Known Limitations

- One K2 (`F021`, with CFS) and one K2 Plus (`F008` / `CR0CN240319C13`, external spool) have been live-verified; K2 Pro (`F012`), multi-box CFS on K2 Plus, and `structure_version=1` boards still need community verification.
- Bare-metal `k2mcu-fw` (`k2mc_001_002` / `k2nz_001_002`) is live print-verified on K2 Plus (`F008`) with two-way stock rollback ([../firmware/MCU-STEPGEN-HARDWARE.md](../firmware/MCU-STEPGEN-HARDWARE.md)); live hardware validation on K2 (`F021`, including `PC1` `tmcuart` Z TMC2208) and K2 Pro (`F012`) remains open (unit- and emulator-verified so far).
- Physical spool end-to-end RF antenna/tag-tap qualification of `k2rfid-fw` (`k2r0_010_004`) against both a physical Creality AES-128 Mifare Classic 1K tag and a physical NTAG215 NDEF tag remains to be tested on hardware (I2C/RF register init `VersionReg=0xA2`, `0x15` framing, `10 ms` `TIMER5` `WFI`/`PowerDown`, and `1.25 Mbps` bus are live-verified; full tag decode is emulator-verified).
- Updates are built declaratively via Nix and flashed atomically to the inactive A/B slot rather than mutating SquashFS in place ([../platform/NIX-DEPLOY.md](../platform/NIX-DEPLOY.md)).
- Power-loss recovery (`PLR_STATUS` / `PLR_RESUME`) has full Rust unit coverage but still needs structured physical AC-pull testing across multi-hour prints.

## Release Gates

### Beta
- Validate on K2 Pro (`F012`) and CFS-equipped K2 Plus units
- Validate `k2mcu-fw` on K2 (`F021`) and physical Creality + NTAG215 spool tap on `k2rfid-fw`
- Structured physical power-loss resume (`PLR_RESUME`) and multi-hour chamber-heated (`60 °C`) endurance runs
- Complete high-priority metrology/control initiatives in [NEXT-PROJECTS.md](NEXT-PROJECTS.md)

### Stable
- Multiple multi-hour prints across PLA, PETG, ABS/ASA, and TPU without timing or thermal faults
- Validated failure handling for thermistor faults, runout failover, partial-clog auto-derate, CFS jams, and MCU restarts
- Reproducible signed release USB `.img` and A/B upgrade artifacts from `flake.nix`

## Evidence Standard

When reporting a hardware test result, include:
1. Printer model and board revision (`F021`, `F012`, `F008`)
2. Active OS/MCU firmware tags (`k2-flash-fleet --status`)
3. Repository commit hash and `printer-overrides.cfg` delta
4. Exact G-code command or sliced print profile
5. Relevant, sanitised `klippy` / Moonraker log excerpts and telemetry metrics
6. Whether motion, heaters, CFS, and recovery were physically supervised

Never publish tokens, passwords, Wi-Fi details, device serial numbers, or private network information.
