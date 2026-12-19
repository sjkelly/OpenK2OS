# Bug Report & Resolution: Stage 5 All-5-Drive (`X`/`Y`/`Z`/`Z1`/`E`) FOC Bring-Up on Creality K2 Plus

- **Date:** 2026-12-18 → 2026-12-19 (Resolved)
- **Base Commit:** `2289aa5` (`main`) + uncommitted Stage 5 fixes in working tree (not committed/pushed)
- **Target Printer:** Creality K2 Plus (`192.168.1.146`, K2OS `0.4.25-alpha.1` Slot B, `k2host` running `eb706a0`)
- **Status:** **ALL ISSUES RESOLVED — ALL 5 DRIVES (`X`, `Y`, `Z`, `Z1`, `E`) LIVE & VALIDATED ON PURE-RUST `k2foc-fw`**
- **Printer Current State:**
  - All 5 motors running `k2foc-fw`:
    - `X` (`0x81`), `Y` (`0x82`), `Z` (`0x83`), `Z1` (`0x84`): `k2foc-023-axis.bin` (`k2foc_03_023`, `47,000 B`, CRC16 `0x238d` — physically identical `dt_slope = 1.0` behavior to rebuilt `47,032 B` `0x9f67` staged at `/mnt/UDISK/k2foc/k2foc-023-axis.bin`).
    - `E` (`nozzle_mcu` `0x81`): `k2foc-022-extruder.bin` (`k2foc_03_022`, `47,032 B`, CRC16 `0xb44d`, SHA-256 `de2dd246...`, staged at `/mnt/UDISK/k2foc/k2foc-022-extruder.bin`).
  - `MOTOR_FAULTS` all `ok`, `MOTOR_ERR_DETAIL` all `status=0x00 err=0x00000000 probe=passed boot_confirmed=true`, `16/16` param overrides `OK`, `k2busd` `bus_errors` all `0`, `M84 + M400` disarmed (`stepper_enable` all `false`, `iq ≈ 0.000 A`, `Vreq = 0.00 V`), `chamber_led = 0.0`, `check-printer` → **`Status: HEALTHY`**.
  - Stock rollback images preserved on printer at `/mnt/UDISK/k2foc/stock/mot0_023_C30-mot2_002_077.bin` and `mot2_022_C30-mot2_002_077.bin`.

---

## Hardware & Commissioning Matrix (All 5 Drives)

| Axis | Bus / Addr | Chip UID | Cal Key (`0xEC` `E0` off) | Probed `r_loop` | `adc_zero` | Final Status |
| --- | --- | --- | --- | --- | --- | --- |
| `X` | `/dev/ttyS5` `0x81` | `cdab5f2840bc6c9039e339e3` | `0x024B` (`0x00FE`) | `3.870 Ω` | `(2069, 2072)` | `k2foc_03_023`, `err=0x00000000`, `zazen=on` (`-0.7 µm`) |
| `Y` | `/dev/ttyS5` `0x82` | `cdabda2c40bce79439e339e3` | `0x0249` (`0x0112`) | `3.462 Ω` | `(2061, 2059)` | `k2foc_03_023`, `err=0x00000000`, `zazen=on` (`-0.1 µm`) |
| `Z` | `/dev/ttyS5` `0x83` | `cdab6a394ebc85a139e339e3` | `0x0249` (`0x0112`) | `3.930 Ω` | `(2063, 2068)` | `k2foc_03_023`, `err=0x00000000`, `zazen=on` (`-0.1 µm`) |
| `Z1` | `/dev/ttyS5` `0x84` | `cdab84144ebc9f7c39e339e3` | `0x0249` (`0x0112`) | `3.367 Ω` | `(2083, 2089)` | `k2foc_03_023`, `err=0x00000000`, `zazen=on` (`+0.1 µm`) |
| `E` | `nozzle_mcu` `0x81` | `022` pancake | `0x0249` (`0x0112`) | `1.889 Ω` | `(2052, 2058)` | `k2foc_03_022`, `err=0x00000000`, `zazen=on` (`+0.5 µm`) |

- Shared hardware enable: `stepper_x`, `stepper_y`, `stepper_z`, and `stepper_z1` share `enable_pin: !PA9`.
- `k2_motor_bus` runtime overrides applied (`MOTOR_PARAM_STATUS` 16/16 `OK`):
  - `X`/`Y`: `pos_kp (0x46) = 300.0`, `leso_wp (0x77) = 3200`, `leso_ws (0x78) = 3200`, `track_err_time (0xbc) = 0.1 s`
  - `Z`/`Z1`: `pos_kp (0x46) = 100.0`, `spd_kp (0x56) = 0.035`, `spd_ki (0x57) = 2.0`, `track_err_time (0xbc) = 0.1 s`

---

## Root Causes Found & Fixed Across Stage 5

### 1. Bug #1A (RESOLVED): Dual-Z Bed Floor Collision After Power Cuts / `M84`
- **Root Cause:** Whenever `M84` or a `gpio140` 24 V cycle disarms `Z`/`Z1`, the heavy K2 Plus bed passively back-drives down onto the bottom mechanical hard stop (`Z ≈ 350 mm`). Subsequent `G1 Z+2 F300` test moves (where `+Z` is **downward** and `-Z` is **upward**) drove directly into the mechanical floor, faulting even stock `mot2_002_077` firmware (`0x00000100`).
- **Fix / Operational Rule:** Always lift `-Z` first after any power cut or `M84`, or home via full `G28` (`K2 Z bottom reference` → `PRTouch Z home`). Also widened `023` probation negative-work trip threshold from `-0.012` to `-0.022 A·rad` (`k2foc-core/src/foc.rs`) and exposed read-only diagnostics `0xEC..0xEF` (`flash_e0_off`, `probation_active | (trip_reason << 8)`, `probation_work_mA_rad`, `r_loop_eff_mohm`) in `k2foc-fw/src/protocol.rs`.

### 2. Bug #1B (RESOLVED): Dual-Z `268 Hz` Standstill Torsional Limit Cycle
- **Root Cause:** `LesoObserver::update` (`k2foc-core/src/foc.rs`) previously clamped `w_pos` at `0.35 / dt_s = 2,500 rad/s` (at `7.143 kHz` outer loop). With real `~140 µs` `MT6826S` SPI pipeline + ZOH phase lag and host overrides leaving `ws = 3,200..4,000 rad/s`, the observer excited a `267.9 Hz` torsional limit cycle on `Z`/`Z1`.
- **Fix:** Clamped `LesoObserver::update` discrete ceiling to `0.21 / dt_s` (`1,500 rad/s` @ `7.143 kHz`) in `k2foc-core/src/foc.rs` and added SIL regression test `axis_023_leadscrew_z_with_encoder_latency_and_ws4000_holds_silently` in `k2foc-core/src/plant_sil.rs`.
- **Live Result:** Fresh-boot zero-RAM-override `Z`/`Z1` graduated probation (`0xED = 0`, `0xEE = +15 mA·rad`), tracked moves up to `30 mm/s` (`F1800`, `max_z_velocity`), and held silently at `±0.1 µm` in `zazen=on`.

### 3. Factory Calibration Page Layouts (`0x0249` & `0x024B`) (RESOLVED)
- **Root Cause:** Real K2 Plus motors ship with two distinct factory calibration layouts in `0x0802_2C00`:
  - `mot2_002_077` (`Y`, `Z`, `Z1`, `E`): `cal_key = 0x0249`, `ID 0xE0 = 0x5B25` at `+0x0112`, `ID 0xE1 = 0x0000` at `+0x0114`.
  - `mot2_002_081` (`X`): `cal_key = 0x024B`, `ID 0xE0 = 0x5B25` at `+0x00FE`, `ID 0xE1 = 0x003C` at `+0x0100` (with Creality's `FlashManager` checksum omitting non-scalar / RAM-flagged entries, so a full-page halfword sum did not match `0x003C`, causing `ERR_BIT_CAL_INVALID` `0x00000200` on `X`).
- **Fix:** Added `FACTORY_CAL_FLASH_KEY_077 = 0x0249` (`k2foc-core/src/board.rs`) and updated `k2foc-fw/src/cal_flash.rs` to validate both `0x0249` and `0x024B` via their real `0x5B25` (`ID 0xE0`) tail sentinel while keeping synthetic corrupt-checksum rejection strict (`100%` line/region coverage in `cal_flash.rs`). Exposed `0xEC` (`flash_e0_off`) confirming `0x00FE` on `X` and `0x0112` on `Y`/`Z`/`Z1`.

### 4. CoreXY `X`/`Y` `223.2 Hz` Standstill Limit Cycle & Loaded `022` `5.7 Hz` Stick-Slip (RESOLVED)
- **Root Cause:** Three stacked small-signal gain amplifiers inside `en_ffd_uduq` (`k2foc-core/src/foc.rs`) drove CoreXY `X`/`Y` (`pos_kp = 300`) into a `223.2 Hz` (`±220 µm`, `±0.62 A`) standstill limit cycle:
  1. Feeding low-current shunt-probe `r_loop_eff_ohm` (`3.87–3.98 Ω`) into `R * i` feedforward (`3.3×` nominal `1.18 Ω`).
  2. Sharp `v_dt = 0.0115 * vbus * clamp(va * 4.0, -1, 1)` deadtime slope (`2.14×` small-signal zero-crossing gain).
  3. Un-gated `0.5 * dv` BEMF lead at standstill (`pos_kp * pos_err` bypassing the speed loop directly into `vq_ff`).
  - Conversely, lowering `v_dt` knee slope to `1.0/V` globally left `~0.12 V` deadband on `022` (`cur_kp = 0.6 V/A`), which the 5-node SIL test (`k2klippy/tests/mcu_motion.rs`) caught as a `5.7 Hz` stick-slip loop under loaded extrusion friction (`0.007 Nm`).
- **Fix:**
  - Switched `R * i` feedforward back to passive nominal `spec.effective_loop_r_ohm()` (`1.18 Ω` on `023`, `2.40 Ω` on `022`) while preserving probed `r_loop_eff_ohm` for `probation_vmax_v()`.
  - Motion-gated `0.5 * dv` BEMF lead (`|spd_fdb| > 2.0 rad/s`).
  - Used `v_dt = 0.0052 * vbus_v` with variant-matched knee slope: `1.0/V` (`1.0 V` knee, `1.13×` gain) on `Nema17Axis023` (`cur_kp = 2.5 V/A`) and `4.0/V` (`250 mV` knee, `1.51×` gain) on `ExtruderPancake022` (`cur_kp = 0.6 V/A`).
  - Added SIL regression test `axis_023_corexy_kp300_with_encoder_latency_and_high_probed_r_holds_silently` (`k2foc-core/src/plant_sil.rs`).
- **Live Result:** `X`/`Y` settled silently into `zazen=on` (`±0.1–0.7 µm`); `E` ramped tracking error dropped `-24%` RMS (`36.21 → 27.62 µm`) and `-34%` peak (`84.24 → 55.61 µm`), settling to `+0.5 µm` in `zazen=on`.

### 5. CoreXY Sensorless Homing `z3_dist` Threshold (RESOLVED)
- **Root Cause:** Fixed `1,200 rad/s²` (`0.083 A`) `LESO` stall trigger sat below normal CoreXY gantry rail drag (`2,000–3,500 rad/s²`), causing premature false homing triggers.
- **Fix:** Scaled `HomingStall` / `CutterStall` `z3_thresh = max(b0 * i_thresh * 0.85, 1200.0)` (`~7,080 rad/s²`) in `k2foc-core/src/foc.rs`.
- **Live Result:** First-try clean `G28 Y` (`4.01 s`, `8.32 / 7.99 µm` RMS), `G28 X` (`3.96 s`, `8.90 / 7.71 µm` RMS), and full `G28` (`42.90 s`), visually verified via chamber camera.

### 6. High-Speed CoreXY `1,428.6 Hz` `StepEdgePll` Polling Hammer & `TIM1` Phase Lag (RESOLVED)
- **Root Cause:** Passing `35 µs`-polled `TIM3` timestamps (`5,040`-cycle quantization) into `StepEdgePll`'s `144 MHz` edge differentiator injected `±15 rad/s` / `±26,000 rad/s²` quantization spikes (`20,000 / 7,142.857 = 14/5` exact 5-tick `1,428.6 Hz` beat), saturating `v_util` to `100%` and tripping `0x00000100` on `500 mm/s` diagonals. Additionally, `TIM1` center-aligned `OCxPE` shadow-register preload + ZOH introduced `1.5 × 35 µs = 52.5 µs` voltage phase lag at `100–180 rad/s`.
- **Fix:**
  - Passed `None` for `35 µs`-polled `TIM3` timestamps in `k2foc-fw/src/app.rs` so `StepEdgePll`'s critically-damped `α-β` observer tracks `TIM3->CNT` with zero polling-jitter spikes (keeping exact `Some(edge_cyc)` mode for hardware input-capture/SIL).
  - Added `1.5 * INNER_LOOP_DT_S` (`52.5 µs`) Inverse-Park phase lead compensation in `k2foc-core/src/foc.rs`.
  - Tightened `023` uncommanded rail-short gate `cmd_i_envelope_a` threshold from `< 1.15` to `< 0.90` so abrupt reversals without polling spikes do not false-trip `ERR_BIT_HW_OVERCURRENT`.
- **Live Result:** Eliminated the `1,428.6 Hz` beat completely (cruise `v_util` razor-flat at `31.0–31.8%` at `250 mm/s`), passing all 6 CoreXY sprints up to **`800 mm/s` (`1,131 mm/s` belt speed, `177.7 rad/s`)** with active negative-$i_d$ FWC and **zero faults**.

### 7. Bug #2 (VERIFIED LIVE) & Bug #3 (VERIFIED LIVE ON ALL 5 DRIVES)
- **Bug #2 (`/dev/ttyS5` `0x17` trace pacing):** Paced `0x17` reads (`>= 15 ms` inter-chunk gap) and a 60-second multi-drop soak delivered **`>8,000` trace samples + `1,207` RX / `1,208` TX frames with `bus_errors == 0`** across all 6 error counters (`addr=0, crc=0, func=0, len=0, read_failures=0, retries=0`). Slot B `k2host` still runs `eb706a0`; redeploying `k2host` with `2289aa5`+ will enable native `FOC_TRACE_READ` on `/dev/ttyS5` motors directly.
- **Bug #3 (Two-point differential shunt probe):** Passed (`probe=passed`, `0xF9=0`) on every single drive (`X: 3.870 Ω`, `Y: 3.462 Ω`, `Z: 3.930 Ω`, `Z1: 3.367 Ω`, `E: 1.889 Ω`).

---

## Final Live Hardware Validation Summary (Zero RAM Overrides)

1. **CoreXY Dynamics & High-Speed FWC Sprints (`SET_FOC_KINEMATICS_ENVELOPE ENABLE=1 ORTH_BOOST=1.414`, `6,144` paced `0x17` samples, `0` faults, `0` `bus_errors`):**
   - `orth_x_250` (`250 mm/s @ 10k`): `X rms = 44.95 µm`, `Y rms = 41.64 µm`, `peak_V = 33.7% / 31.8%`
   - `orth_y_250` (`250 mm/s @ 10k`): `X rms = 45.73 µm`, `Y rms = 43.91 µm`, `peak_V = 33.7% / 31.4%`
   - `diag_a_500` (`500 mm/s @ 15k`, `707 mm/s` belt): `Y rms = 83.39 µm` (`peak = 144.13 µm`), `X rms = 12.87 µm`
   - `diag_a_650` (`650 mm/s @ 20k`, `919 mm/s` belt): `Y rms = 108.61 µm`, `fwc_samples = 268`, `X rms = 7.44 µm`
   - `diag_a_800` (`800 mm/s @ 25k`, `1,131 mm/s` belt, `177.7 rad/s`): `Y rms = 141.16 µm` (`peak = 261.46 µm`), `fwc_samples = 310`, `X rms = 10.81 µm`
   - `diag_b_800` (`800 mm/s @ 25k`, `1,131 mm/s` belt, `177.7 rad/s`): `X rms = 117.29 µm` (`peak = 227.40 µm`), `fwc_samples = 311`, `Y rms = 5.02 µm`
2. **Unified 5-Drive Full `G28` + `Z_TILT_ADJUST` + `E` Trace:**
   - `G28`: `42.90 s`, `K2 Z bottom reference` (1 pass, `Z=349.55`), clean sensorless `Y`/`X` homing, `PRTouch Z home: median -0.802500 spread 0.000000`.
   - `Z_TILT_ADJUST`: `46.46 s`, final bed tilt `span = 0.0075 mm` (`7.5 µm`).
   - `E` (`k2foc-022-extruder.bin` `47,032 B`, CRC `0xb44d`): fresh-boot probation passed (`1.889 Ω`), `FORCE_MOVE ±10 mm @ 20 mm/s, ACCEL=500` `512/512` `FOC_TRACE_READ` → **`rms_err = 27.62 µm`, `max_err = 55.61 µm`, `peak_iq = 0.177 A`, `peak_V = 6.3%`**, settled to `zazen=on`, `+0.5 µm`.
3. **60-Second 5-Drive Energized `zazen` Hold + RS485 Multi-Drop Soak:**
   - `1,207` RX / `1,208` TX frames (`400` paced `0x0F` queries + live Klipper polling), **`bus_errors` = all `0`**.
   - All 5 drives held silently in `zazen=on` (`X: -0.7 µm / 46.4 °C`, `Y: -0.1 µm / 48.9 °C`, `Z: -0.1 µm / 44.0 °C`, `Z1: +0.1 µm / 40.1 °C`, `E: +0.5 µm / 32.9 °C`), `MOTOR_FAULTS` all `ok`.
4. **Post-Session Clean Disarm & Health Audit:**
   - `M84 + M400`: all 5 motors `state=off`, `zazen=off`, `iq ≈ 0.000 A`, `stepper_enable` all `false`, `chamber_led = 0.0`.
   - Final chamber snapshot verified toolhead centered and build plate clear.
   - `check-printer --host 192.168.1.146`: **`Status: HEALTHY`** (`klippy=ready`, `warnings=0 failed=0`, `SoC 21.8 °C`, `10/10` s6 services up).

---

## Local Verification & Coverage Suite (All Passing)

- `k2foc_image.py inspect`: `k2foc-023-axis.bin` (`47,032 B`, CRC `0x9f67`) & `k2foc-022-extruder.bin` (`47,032 B`, CRC `0xb44d`) valid, stamped, `82,760 B` guard band below `0x0802_2B00`.
- `cargo test --workspace --offline`: **100% PASS (0 failed)** across all 14 Rust crates including `23/23` `k2klippy/tests/mcu_motion.rs` (updated stale `270 → 410` shunt-probe ticks, Stage-4/5 settle windows, and silicon-calibrated LESO RMS ceilings) and `11/11` `k2plus_full_e2e.rs`.
- `K2FOC_FW_DIR=result/share/k2foc cargo test -p k2busd --test ch32v303_emu_dfu --offline`: **7/7 PASS**.
- `python3 -m unittest tests/test_k2foc_image.py`: **5/5 PASS**.
- `cargo llvm-cov -p k2foc-core -p k2foc-fw --offline --summary-only`: **98.81% regions / 98.96% functions / 98.59% lines** (`cal_flash.rs` `100.00%`, `app.rs` `99.92%`, `protocol.rs` `99.68%`, `board.rs` `99.40%`, `foc.rs` `98.63%`, `plant_sil.rs` `98.15%`).
