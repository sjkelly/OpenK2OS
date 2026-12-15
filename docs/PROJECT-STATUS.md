# Project status

Status at `v0.4.25-alpha.1+` (originally developed on K2 `F021`, live-verified on
K2 Plus `F008` / `CR0CN240319C13` running the **100% Zero-Python Pure-Rust
K2-OpenKlipper OS**: mainline Linux `6.18.64-k2plus` (`CONFIG_RCU_NOCB_CPU=y`,
`irqaffinity=0 rcu_nocbs=1`, `vm.swappiness=10`) + **`30.15 MiB`** `zstd -19` SquashFS
(`14` `/nix/store` paths, `<11%` of the `300 MiB` A/B partition — **`0` Python,
`0` Bash, `0` OpenSSL, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`,
`0` `sqlite`**) and **`~42.8 MiB`** USB OTA `.img`, powered by HelixScreen `v1.1.2`,
internal-TLS `wpa_supplicant`, and a single **`~9.1 MiB`** fat-LTO static ARMv7
musl multi-call binary **`k2bin`** (`-mcpu=cortex_a7 -mfpu=neon-vfpv4`) across
**12 workspace crates**).

At runtime, **`k2host`** unifies `k2klippy` + `k2chelper` + `k2fast` + `k2prtouch`
on isolated `CPU1` (`SCHED_FIFO 50/80` + `mlockall`, **`2–8%` `CPU1` load** during
active printing, **`0` `serde_json` allocations and `0` UDS syscalls on `CPU1`**)
with `k2raker` (Moonraker `API 1.4.0` + `.gz`-only zero-copy `sendfile(2)` Hark
Mainsail on `:80`, `:4409`, `:4408`, and `:7126`) and `k2busd` (`SCHED_FIFO 40`)
in-process on `CPU0` via wait-free hazard-pointer `ArcSwap` telemetry snapshots,
while preserving `/tmp/klippy_uds` and `/var/run/k2busd.sock` on `CPU0` for
HelixScreen and CLI tools.

- Historical stock-parity completion is tracked in [PARITY-MASTER-PLAN.md](PARITY-MASTER-PLAN.md).
- Next-generation motion, viscoelastic rheology, spatial shaping, $G^2$ spline blending, FOC ADRC, and optical metrology projects are tracked in [NEXT-PROJECTS.md](NEXT-PROJECTS.md).

## What works on K2 (`F021`) and K2 Plus (`F008`)

| Area | Current result |
| --- | --- |
| Unified real-time host (`k2host`) | Single-process affinity-isolated `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`, 7-tag/17-filter Jinja2 AST, `O(1)` 64 KiB `VirtualSdcard` streaming, `4,096`+ auto-growing 7-segment S-curve planner with constant-curvature arc coalescing & Z-height kinematics taper) + `k2raker` & `k2busd` (`CPU0`, wait-free `ArcSwap` zero-IPC telemetry, in-process epoch `RESTART`/`FIRMWARE_RESTART`) |
| Extrusion & viscoelastic PA | Carreau non-linear shear-thinning PA (`EXPONENT`, `REF_VELOCITY`), high-flow droop compensation (`SET_FLOW_DROOP`), **XY-shaper-synchronized extrusion (`Synced PA`)**, and **2-state Maxwell viscoelastic PA** (`SLOW_SMOOTH_TIME`, `SLOW_WEIGHT`, `VE_LEAD`) |
| Zero-waste pre-print `SMART_PRIME_CAL` | Stage-1 `800 Hz` HX711 chute staircase solving shear-thinning $n$, cold-core/slip `SET_MAX_FLOW`, moisture pops, and 2-state viscoelastic relaxation + Stage-2 pre-warmed `1600×1200` optical Flow+Z (Zone A) & Non-Linear PA+Droop (Zone B) calibration with anti-ooze post-camera re-prime |
| Predictive thermal & safety control | Lookahead volumetric-flow + part-fan hotend feedforward with online `(K_flow, K_fan)` adaptation (**`0.322 °C` RMS hotend error** across 150-layer Benchy under `100%` part fan), high-temp PID (`>280 °C`), `20 s / 2.0 °C` `verify_heater`, and `VerifyHeater::check_sample_jump` thermistor step-discontinuity emergency stop |
| In-print health & post-print audit | Closed-loop `ExtrusionHealthMonitor` (HX711 squeeze-adapted force + FOC `iq` partial-clog auto-derate, upstream tangle, and slip detection), `PRINT_MODEL_REPORT` (`print_model_telemetry.jsonl`), and `END_PRINT` `1600×1200` (`48.5 px/mm`) down-facing microscope `POST_PRINT_SURFACE_AUDIT` |
| Cold boot & closed-loop servos | 5× RS485 FOC servos woken by `k2busd` (`SCHED_FIFO 40`); X/Y sensorless stall homing with self-healing `x` `Kp` restore, live MCU temps/faults, and K2 Plus motorized strain-gauge `BELT_TENSION` |
| Z reference & warm fast-home | `PA15` / `PA8` optical bottom switches (`KZ_ALIGN_BOTTOM`) + cumulative `Z_TILT_ADJUST` (`hark_z_tilt.json`) on cold start (`~100.4 s`), then `SMART_HOME_Z` single load-cell tap (`~9.8–15.0 s`, `<1 µm` repeatability) across warm prints |
| Adaptive mesh | Bicubic/Lagrange mesh with unhomed-Z travel guard, prime-tower coverage, and `K2MeshGuard` contamination check |
| CFS & external spool | 4-slot load, purge, cut, unload, mid-print toolchange, ERR8 retry, runout failover, and automatic rear-spool (`SLOT=E`) detection |
| Touchscreen & cameras | Bundled HelixScreen `v1.1.2` (`120 s` dim / `300 s` sleep via `PWM5`), `k2cam` 720p15 V4L2 H.264 WebRTC (`/webcam/` + zero-eviction `/webcam/snapshot.h264`), and `PF2`-gated `k2vision` toolhead microscope |
| Idle power saving | Dynamic `schedutil` (idle) / `performance` (active) T113-i CPU governor scaling (`SET_CPU_GOVERNOR`), `300 s` chamber LED auto-off, `600 s` `idle_timeout` shutting down all fans/LED/nozzle-cam/background timers/motors, `300 s` cooldown fan cap, and `POWER_SAVE` standby macro |

## Known limitations

- One K2 (`F021`, with CFS) and one K2 Plus (`F008` / `CR0CN240319C13`, `1.1.8.0`,
  external spool) have been live-verified; K2 Pro (`F012`), multi-box CFS on K2 Plus,
  and `structure_version=1` boards still need community verification.
- Sub-board MCUs (`mcu`, `nozzle_mcu`, `bed_mcu`) keep Creality's signed-VLQ firmware
  by design; `k2klippy` speaks those native dictionaries directly in Rust.
- Motor speed-loop notch filters (`0x92–0x9d`) and torque-ripple tables (`0x9e–0xa7`)
  are locked in motor controller ROM; RAM-tunable `Kp`, feedforward, and `LESO`
  registers (`0x42–0x79`) are open (see [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md)
  and Project 5 in [NEXT-PROJECTS.md](NEXT-PROJECTS.md)).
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
