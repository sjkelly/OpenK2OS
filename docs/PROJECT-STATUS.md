# Project status

Status at `v0.4.25-alpha.1` (originally developed on K2 `F021`, now also running
and live-verified on K2 Plus `F008` / `CR0CN240319C13` on **Phase 3 K2-OpenKlipper OS**:
mainline Linux `6.18.64-k2plus` + **`47.9 MiB`** Nix/BusyBox/`s6-svscan` `zstd` SquashFS
(`60.6 MiB` USB OTA `.img`) with HelixScreen `v1.1.2`, multi-call static ARMv7 Rust `k2bin`
(`k2raker` Moonraker `API 1.4.0` serving Hark Mainsail directly on `:4409`/`:4408` without `nginx`,
`k2cam` WebRTC, `k2busd`, `k2gcode`, `k2pa`, `k2vision`), and Klipper Python `3.12` on isolated
`CPU1` accelerated by pure-Rust `c_helper.so` (`k2chelper`), `libk2fast.so`, and `libk2prtouch.so`;
live-verified through full printing with 0 stalls / 0 MCU retransmits and consecutive warm reboots).
Active feature parity, newly identified gaps, and verification logs are tracked
in [PARITY-MASTER-PLAN.md](PARITY-MASTER-PLAN.md).

## What works on the development K2 (F021)

| Area | Current result |
| --- | --- |
| Upstream Klipper host | Pinned commit in the build manifest |
| Cold boot | Motors woken by `k2_motor_bus` (X usually on the second pass); no stock motor init needed |
| X/Y homing | Closed-loop stall homing |
| Z reference | PA15 bottom switch at every print start, then a strain-gauge tap (within 0.06 mm of the reference) |
| Adaptive mesh | Validated, with a contamination guard |
| CFS | Load, purge, unload, idle slot change, mid-print tool change, ERR8 retry, pre-loading take-up |
| Full prints | Multiple completed jobs, including PETG functional parts and test towers |
| Pressure advance | Strain-gauge measurement validated by printed comparison (PETG 0.085) |
| Input shaping | Head accelerometer via `lis2dw_k2` (X mzv 54.8 Hz, Y mzv 45.4 Hz on F021) |
| Touchscreen | Bundled HelixScreen `v1.1.2` (`/opt/helixscreen`) on `/dev/fb0` |
| Camera | Native Rust V4L2 H.264 WebRTC (`k2cam`) in Mainsail + nozzle-cam optical calibration (`k2vision`) |

## Known limitations

- One K2 (`F021`) and one K2 Plus (`F008`, `1.1.8.0`, no CFS attached) have been
  verified so far; K2 Pro (`F012`) and K2 Plus `structure_version=1` remain
  untested.
- The board MCUs run Creality firmware. Klipper warns about deprecated
  features (`STEPPER_STEP_BOTH_EDGE`, `spi_set_sw_bus`); the fallbacks work
  today but could be removed upstream.
- The motor notch filters and ripple compensator are locked in the motor
  firmware.
- Klipper and Moonraker self-update are disabled: updates are built and
  deployed deliberately (see [NIX-DEPLOY.md](NIX-DEPLOY.md)).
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
