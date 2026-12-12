# Project status

Status at `v0.4.25-alpha.1` (originally developed on K2 `F021`, now running and
live-verified on K2 Plus `F008` / `CR0CN240319C13` on the **100% Zero-Python Pure-Rust
K2-OpenKlipper OS**: mainline Linux `6.18.64-k2plus` (`CONFIG_RCU_NOCB_CPU=y`,
`irqaffinity=0 rcu_nocbs=1`, `vm.swappiness=10`) + **`29.8 MiB`** `zstd -19` SquashFS
(`~31.2 MB`, `76 MiB` uncompressed, **`14` `/nix/store` paths**, `<10%` of the `300 MiB`
A/B partition — **`0` Python, `0` Bash, `0` OpenSSL, `0` `s6`/`execline`, `0` `nginx`,
`0` `iproute2`, `0` `sqlite`**) and **`42.5 MiB`** USB OTA `.img`, powered by HelixScreen
`v1.1.2`, internal-TLS `wpa_supplicant`, and a single **`~9.0 MiB`** fat-LTO static ARMv7
musl multi-call binary **`k2bin`** (`-mcpu=cortex_a7 -mfpu=neon-vfpv4`) across **12 workspace crates**: `k2init` (`PID 1`
`s6-svscan` + `s6-svc` + `s6-svstat` + `systemctl`), `k2klippy` on isolated `CPU1`
(`SCHED_FIFO 50/80` + `mlockall`, 7-tag/17-filter Jinja2 macro AST compiler, bounded
`O(1)` 64 KiB `VirtualSdcard` streaming at `~36.6 MiB` flat RSS, `SMART_HOME_Z`
`~9.8–15.0s` warm fast-homing, linking `k2chelper`, `k2fast` `2,048`-move 7-segment
S-curve planner, `k2prtouch`, `k2pa`, `k2vision`, and `k2busd` natively in-process
with zero CFFI and zero subprocess forks), `k2raker` (Moonraker `API 1.4.0` +
`.gz`-only zero-copy `sendfile(2)` Hark Mainsail on **`:80`, `:4409`, `:4408`, and
`:7126`** at `~6.1 MiB` RSS + `/webcam/` WHEP proxy + `POSIX_FADV_DONTNEED` streaming
hygiene), `k2cam` WebRTC, `k2busd` (`SCHED_FIFO 40` + `mlockall`), `k2gcode`, `k2pa`,
and `k2vision`; verified across **`301` Cargo tests + `593` Python/OS/kernel/OTA
reference unit tests + `16` ARMv7 Linux `6.18.64` QEMU Zero-Python system integration
checks + live K2 Plus heated 150-layer 3DBenchy benchmark (`21m 37.55s` vs `26m 09s+`
Python, `27.6%` median `CPU1` load, `~387–396 MiB` / `>80%` RAM free, `0` stalls,
`0` bus errors)**).
Active feature parity, newly identified gaps, and verification logs are tracked
in [PARITY-MASTER-PLAN.md](PARITY-MASTER-PLAN.md).

## What works on K2 (`F021`) and K2 Plus (`F008`)

| Area | Current result |
| --- | --- |
| Printer host (`CPU1`) | Pure-Rust `k2klippy` (`SCHED_FIFO 50/80` + `mlockall`, Jinja2 macro AST compiler, bounded `O(1)` 64 KiB G-code streaming, in-process `k2chelper` + `k2fast` `2,048`-move 7-segment S-curve planner + `k2prtouch`) |
| Control plane (`CPU0`) | Pure-Rust `k2init` (`PID 1` supervisor) + `k2raker` (Moonraker `API 1.4.0` + `.gz`-only `sendfile(2)` Hark Mainsail on `:80`, `:4409`, `:4408`, and `:7126` + `/webcam/` WHEP proxy) |
| Cold boot | Motors woken by `k2klippy` + `k2busd` (`SCHED_FIFO 40`); no stock motor init needed |
| X/Y homing | Closed-loop stall homing with self-healing `x` `Kp` restore |
| Z reference & warm fast-home | `PA15` / `PA8` optical bottom switches (`KZ_ALIGN_BOTTOM`) + cumulative `Z_TILT_ADJUST` (`hark_z_tilt.json`) on cold start (`~100.4s`), then `SMART_HOME_Z` single load-cell tap (`~9.8–15.0s`, `<1 µm` repeatability) across warm prints |
| Adaptive mesh | Validated, with in-process `K2MeshGuard` contamination guard |
| CFS | Load, purge, unload, idle slot change, mid-print tool change, ERR8 retry, pre-loading take-up |
| Full prints | Multiple completed jobs, including PETG functional parts, test towers, and K2 Plus runs |
| Pressure advance | In-process `k2pa` load-cell step-response + `k2vision` sensor-fused calibration |
| Input shaping | 1600 Hz `lis2dw` toolhead accelerometer via in-process `k2prtouch` + `k2pa` Welch PSD/FFT solver |
| Touchscreen | Bundled HelixScreen `v1.1.2` (`/opt/helixscreen`) on `/dev/fb0` + `PWM5` dimming |
| Camera | Native Rust V4L2 H.264 WebRTC (`k2cam`) in Mainsail + in-process nozzle-cam optical calibration (`k2vision`) |

## Known limitations

- One K2 (`F021`) and one K2 Plus (`F008`, `1.1.8.0`, no CFS attached) have been
  verified so far; K2 Pro (`F012`) and K2 Plus `structure_version=1` remain
  untested.
- The board MCUs run Creality firmware; `k2klippy` natively implements Creality's
  signed-VLQ MCU dictionaries (`STEPPER_BOTH_EDGE`, `spi_set_sw_bus`, PRTouch,
  dual-Z `query_z_align`, and `lis2dw` commands) directly in Rust.
- The motor notch filters and ripple compensator are locked in the motor
  firmware.
- In-place self-update is disabled by design on the immutable SquashFS OS:
  updates are built declaratively via Nix and flashed atomically to the inactive
  A/B slot (see [NIX-DEPLOY.md](NIX-DEPLOY.md)).
- Runout refill was tested with real runouts on 2026-10-27 (slot A to slot C,
  1 min 38 s pause). Power-loss resume and multi-box CFS still need
  structured testing.
- The bottom-switch reference takes about 50 s per print; its speeds are
  conservative.

## Release gates

### Next alpha

- complete a full Benchy and a longer functional print
- capture restart, cancel, filament-runout, and CFS error recovery
- clean up active versus fallback PRTouch configuration
- add replayable protocol fixtures from sanitised logs
- remove synchronous serial reads from any recurring CFS path

## Feature parity tracking

The November 2026 gap list previously maintained here is superseded by the
active comparison against `CrealityOfficial/K2_Series_Klipper` and
`Jacob10383/k2-improvements` in [PARITY-MASTER-PLAN.md](PARITY-MASTER-PLAN.md).
Most items from that pass — 110 V / 220 V bed power calibration
(`hark_bed_power.py`), saved Z-tilt (`Z_TILT_APPLY_SAVED`), maintenance
counters (`hark_maintenance.py`), `FIRST_LAYER_PAUSE`, `SILENT_MODE`, high-temp
PID switching, and chamber fan control — are now implemented; remaining parity
items and roadmap entries are tracked there.

Not worth porting: `io_remap` (older K2 Plus board layout we do not
support), `ms3200x`/`tmc2262` (newer models), the EEPROM commands (stock's
first-use flags and Z adjustment store), `bl24c16f`, `dirzctl`/`hx711s`
(stock PRTouch internals, replaced by the open probe), `CXSAVE_CONFIG`,
`SET_IOREMAP`, the factory `A_TriPress`/`A_G28_test` macros, `photograph`
(the stock camera capture, replaced by k2cam), and master-server's
own flows (`PRINT_CALIBRATION`, `CHECK_BED_MESH`, `SET_G29_FLAG`).

### Beta

- validate on K2 Pro units and more firmware revisions (K2 Plus: done, one tester's printer, no CFS, from 31 Oct 2026)
- publish CFS electrical interface findings
- split CFS transport, device state, and K2 motion adapters
- document a recovery-tested install and rollback flow
- add automated configuration and protocol checks

### Stable

- multiple completed long prints without timing faults
- validated failure handling for heaters, runout, CFS jams, and MCU restarts
- repeatable PRTouch results across nozzle and bed conditions
- release artifacts reproducible from source

## Evidence standard

When reporting a result, include:

1. printer model and hardware revision if known
2. Creality and CFS firmware versions
3. repository commit and configuration changes
4. exact command or sliced file phase
5. relevant, sanitised Klipper and Moonraker log excerpts
6. whether motion, heaters, CFS, and recovery were physically supervised

Never publish tokens, passwords, Wi-Fi details, device serial numbers, or
private network information.
