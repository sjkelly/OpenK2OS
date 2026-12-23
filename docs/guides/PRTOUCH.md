# PRTouch Load-Cell Probing (`k2prtouch` + `k2mcu-fw`)

## Hardware Contact Path

Z homing, dual-Z tilt, and bed meshing use the K2's deterministic hardware strain-gauge trigger path:

```text
Nozzle load cell (CS1237 1280 Hz) -> nozzle_mcu (GD32F303CBT6) -> PA15 -> main mcu PC7 -> Klipper trsync
```

In K2OS, `k2klippy` (`k2_drivers.rs` + [`k2prtouch`](../../k2prtouch)) creates the `PC7` MCU endstop and drives native multi-MCU `trdispatch` probing. It arms the `CS1237` pressure and step capture session on `nozzle_mcu`, then delegates motion stop timing directly to the hardware `PC7` endstop edge — **the toolhead MCU, not a host polling loop, asserts the edge that halts Z**.

On K2 Plus (`F008`) running open-source pure-Rust `k2mcu-fw`, `nozzle_mcu` implements the full clean-room `CS1237` `prtouch_pres` filter cascade (`filter_closest_prev` cluster estimator + 21-sample `hf_hist` + `ned_tftr` + lookahead), live-verified at **`0.0020 mm` std-dev** (`0.0050 mm` range across 10 taps). Full silicon and wire-protocol specifications live in [../firmware/MCU-STEPGEN-HARDWARE.md](../firmware/MCU-STEPGEN-HARDWARE.md#53-prtouch_pres--chipsea-cs1237-load-cell-acquisition-filtering--hardware-trigger).

---

## Probe Safety & Multi-Tap Selection

Originally informed by [Jacob10383's K2 Plus custom firmware](https://github.com/Jacob10383/k2-plus-custom-firmware) (GPLv3), K2-OpenKlipper enforces the following host-side guards by default:

- **Fail-closed arming (`pres_arm_checks: True`):** Both step and pressure start commands wait for `ack_prtouch`; any non-zero `err` aborts before Z moves. After the dead-time warmup, `PC7` must read "no contact" (rejecting a stuck or preloaded line before probing). After each tap, `PC7` must release within `pres_release_timeout` (`0.25 s`), or the next probe refuses to start. Disabling motors or shutting down disarms the session.
- **No-trigger diagnostics (`probe_fail_dump: True`):** If a probe reaches `probe_minimum_z` (`-0.6 mm`) without a contact edge, `k2klippy` drains and logs `nozzle_mcu`'s 64-sample pressure buffer while still streaming.
- **Bed-mesh contact plane (`probe_plane_check: True`, `probe_arm_below_z: 0.45`, `probe_plane_retries: 1`):** `PRTOUCH_HOME_Z` establishes `Z = 0`. While that frame remains valid (invalidated by `KZ_ALIGN_BOTTOM`, `SET_KINEMATIC_POSITION`, or `M84`), any `BED_MESH_CALIBRATE` tap triggering above `Z = 0.45 mm` is flagged as debris/ooze, re-probed once, and aborted if it persists.
- **Multi-tap median selection (enabled by default in shipped configs):**
  Taps until the tightest `N` taps among the last `N + noisy` agree within tolerance (up to `max_touches`), returning their median. Follow-up taps cannot search more than `home_followup_guard` (`0.5 mm`) below earlier taps, and descent always clamps at `probe_minimum_z` (`-0.6 mm`).
  - Shipped Z-home defaults: `home_samples: 3`, `home_samples_tolerance: 0.010`, `home_max_touches: 10`, `home_allowed_noisy: 3` (overridable per command via `PRTOUCH_HOME_Z SAMPLES=... SAMPLES_TOLERANCE=... MAX_TOUCHES=... ALLOWED_NOISY=...`).
  - Shipped probe/mesh defaults: `probe_tap_samples: 1`, `probe_tap_tolerance: 0.025` (overridable via `TAP_SAMPLES= TAP_TOLERANCE= TAP_MAX_TOUCHES= TAP_NOISY=` on `PROBE`, `PROBE_ACCURACY`, or `BED_MESH_CALIBRATE`).
- **No-trigger retry (`probe_no_trigger_retries: 0`, opt-in):** Retries once from the original start Z after a clean miss only for short moves (`<= probe_no_trigger_retry_max_distance`, default `2 mm` — mesh taps, never the `5 mm` Z-home tap). Kept off by default to avoid double-pressing on a genuine miss.

---

## Strip-Detecting Nozzle Scrub (`PRTOUCH_SCRUB`, Opt-In)

Activated only when `NOZZLE_CLEAR METHOD=detect` or `[gcode_macro START_PRINT] variable_scrub_method: 'detect'` is selected. Requires X, Y, and Z homed and nozzle `>= scrub_min_temp` (`130 °C`):

1. Picks a random Y inside `scrub_y_min..scrub_y_max` and lifts to `scrub_start_z` (`5 mm`).
2. At strip centre, taps 3× at normal thresholds (`pres_tri_hold: 4000, 10000, 500`) and 3× with `min_hold` and `max_hold` scaled by `scrub_detect_hold_ratio` (`2.5×`, clamped to config bounds and always restored even on error).
3. Computes median `|normal - firm|` deflection: above `scrub_detect_deflection` (`0.035 mm`) treats the strip as a flexible tab (`scrub_tab_depth: 0.15 mm`), else rigid (`scrub_no_tab_depth: 0.05 mm`).
4. Taps both ends of the scrub line (`X160..170` on `F021`, `X173..223` / `Y353..356` on `F008` K2 Plus); aborts cleanly if ends or centre diverge by `> 0.5 mm`.
5. Scrubs `start → centre → end → centre → start` at `scrub_speed` (`10 mm/s`) following the measured slope, re-taps both ends, and repeats up to `scrub_max_passes` (`3`) until average contact drops by `< scrub_shorten_done` (`0.01 mm`, indicating a clean nozzle tip).
6. Lifts to `scrub_start_z` and publishes status in `printer.probe.last_scrub`.

---

## Key Engineering Details

- **Dead time (`pres_ded_tkms` → `lmt_dead`):** Both stock `noz0_130` and pure-Rust `k2mcu-fw` clamp `lmt_dead >= 64` and gate trigger detection on `sample_cnt >= lmt_dead` in **`CS1237` samples** (`128` samples @ `1280 Hz` = `100.0 ms`). Host warmup waits `(lmt_dead + 8)` samples (`106 ms`) before starting Z descent so the dead window always finishes before motion begins.
- **Hot-nozzle thermal growth compensation:** Z probing always runs at `140 °C`. Because the hotend expands downward at print temperature, K2 Plus applies Creality's quadratic curve (`0.017316 + 5.1e-6 × (T_print - 140)²`, `~0.050 mm` at `220 °C`) as a G-code offset after the prime line rather than mutating homed Z (which an un-zeroed bed mesh would cancel).
- **Raw `CS1237` streaming (`read_prtouch_pres`):** Used in-process by `k2pa` / `SMART_PRIME_CAL` and `ExtrusionHealthMonitor`. After `start_prtouch_pres`, `nozzle_mcu` fills a 64-sample ring at `1280 Hz` (`0.78125 ms`/sample) and exposes reads in 7–16 sample chunks by index while streaming (stopping first empties the buffer). Every sample carries an MCU clock tick mapped onto Klipper's print-time axis. On idle/stop/shutdown, `k2mcu-fw` parks the `CS1237` in `< 1 µA` power-down (`PB13 HIGH`) and wakes it cleanly on the next probe or stream.
- **Operating rule:** Softened filament on the nozzle tip preloads contact and biases Z high; `START_PRINT` therefore always purges, cool-wipes to `140 °C`, and scrubs before precision Z homing and meshing (see [START-SEQUENCE.md](START-SEQUENCE.md)).
