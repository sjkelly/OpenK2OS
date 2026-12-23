# Print Start Sequence (`START_PRINT`)

```gcode
START_PRINT EXTRUDER_TEMP=<t> BED_TEMP=<t> TOOL=<0-3> [TOWER_X=<x> TOWER_Y=<y> TOWER_W=<w>]
```

The goal is one heat cycle before probing, a clean nozzle for Z measurement, and zero ooze on the measured bed.

1. **Bed heat starts** immediately; the nozzle holds at `140 °C`.
2. **`KZ_ALIGN_BOTTOM`.** On cold boot (or whenever Z steppers lost holding torque, `M84` / idle timeout fired, or `k2_z_align.warm_ready` is false), the bed drives down to the `PA15` / `PA8` optical bottom switches (`Z = 263.13` on `F021`, `Z = 345.0` on `F008` K2 Plus) and backs off `10 mm`. This establishes an absolute Z reference on cold start in `~50–56 s`.
   **Warm start (`k2_z_align.warm_ready`):** If the previous print finished or was cancelled normally and Z steppers remained continuously energized since the last alignment, steps 2 and 3 are skipped automatically (`variable_warm_start: False` in `[gcode_macro START_PRINT]` always forces a full cold home).
3. **`G28 X Y`** only (on cold start). No Z contact yet, so a crusted nozzle cannot fake a probe trigger.
4. **CFS load and purge at print temperature over the chute** (with `TOOL`), or external-spool prime (`_SPOOL_PRINT_START`, passing `UNHOMED_Z=1` to `NOZZLE_WIPE` so warm starts never trip CFS Z-home guards): two `90 mm` flush blocks with Creality's cleaning sequence (see below). The bed heats and soaks meanwhile, so no separate soak is needed.
5. **`_COOL_WIPE`.** The fan comes on, the nozzle wipes on the silicone while cooling to `180 °C`, wipes again at `140 °C`, and parks.
6. **Smart Warm-Z Home & Level (`SMART_HOME_Z PROBE_SPEED=1`).** Instead of running a `~103 s` full-stroke `KZ_ALIGN_BOTTOM` + multi-pass `Z_TILT_ADJUST` before every print, `SMART_HOME_Z` checks whether Z steppers have remained continuously held and a valid cumulative `hark_z_tilt.json` differential is saved:
   - **Warm fast path (`~9.8 s` from `Z = 40 mm`, `~15.0 s` from `Z = 180 mm`):** Reconciles `Z_TILT_APPLY_SAVED` (cumulative left/right bottom-switch offset), approaches at `max_z_velocity` (`30 mm/s`), and performs a `PRTOUCH_HOME_Z` load-cell tap at bed centre (`< 1 µm` measured repeatability). If the tap drifts by more than `MAX_DRIFT` (`0.35 mm` warm / `0.50 mm` saved-tilt), it automatically falls back to a full cold `KZ_ALIGN_BOTTOM` + `Z_TILT_ADJUST`.
   - **Cold fallback (`~100.4 s` on K2 Plus):** Runs `KZ_ALIGN_BOTTOM`, taps bed centre, executes `Z_TILT_ADJUST` (`_Z_TILT_START` `variable_mode: "auto"`), accumulates all retry passes into `hark_z_tilt.json`, and re-taps Z cleanly.
7. **`NOZZLE_CLEAR`.** Taps for height left of the rear strip, scrapes the nozzle on the strip from `180 °C` with the fans on, and lets it cool to `140 °C` pressed on the strip before lifting. Then goes straight into the **adaptive mesh** (covering the prime tower too; see below) and `BED_MESH_CHECK`.
8. **Reheat over the chute and run `SMART_PRIME_CAL` + front-lip prime line:**
   Replaces the passive post-mesh `90 mm` `_CREALITY_FLUSH` with a zero-extra-waste 9-segment `800 Hz` `CS1237` load-cell staircase (Stage 1: solving shear-thinning exponent $n$, cold-core/slip `SET_MAX_FLOW`, moisture pops, and 2-state viscoelastic PA relaxation) plus optional pre-warmed nozzle-camera optical Flow+Z & PA+Droop strips on K2 Plus (Stage 2, with `REUSE_HOURS` slot caching and automatic invalidation on filament swaps), followed by anti-ooze recovery prime directly into `_CREALITY_PRIME_LINE` along the front edge (`Y-1`, `X105-160`).
9. **First-layer Z offset**, applied after the prime line: the model's built-in thermal nozzle-growth correction (K2: `hot_z_comp` `0.04 mm` lower; K2 Plus: Creality's `0.017316 + 5.1e-6 × (print_temp - 140)²`, `0.050 mm` at `220 °C`), any damped optical `Z_ADJUST` from `SMART_PRIME_CAL`, plus your `variable_z_offset` (negative = closer to bed).
10. **End-of-print audit & deep idle power saving (`END_PRINT` / `POWER_SAVE`):**
    On normal print completion (`variable_surface_audit: 1`, skipped on `CANCEL_PRINT`), K2 Plus captures an automatic `1600×1200` (`48.5 px/mm`) down-facing microscope `POST_PRINT_SURFACE_AUDIT` over the top feature and flushes `PRINT_MODEL_REPORT` (`print_model_telemetry.jsonl`). Chamber LED auto-turns off after `300 s`, cooldown fans cap at `300 s`, `k2screen` dims at `120 s` and blanks backlight + Allwinner `TCON0`/display clocks at `300 s`, and after `600 s` idle (`[idle_timeout]` or immediate `POWER_SAVE`) all heaters, fans, LEDs, nozzle-cam power, background loops, and motors shut down while the T113-i scales to `288 MHz @ 0.90 V`, `wlan0` enters 802.11 power save, RS-485 demotes to `230.4 kbps`, and all 5 FOC servos drop into `6 MHz HSE` standby (`-12.7 °C` cooler).

---

### Opt-In Variables (Default Off — Test Before Enabling)

Set these in `printer-overrides.cfg` under `[gcode_macro START_PRINT]`:

- `variable_scrub_until_clean: 1` runs step 7 as `NOZZLE_CLEAR UNTIL_CLEAN=1`: scrub, probe the strip again, and repeat (up to 3 passes) until the strip contact drops by `< 0.01 mm` (meaning debris under the tip is cleared), then re-taps Z before the mesh.
- `variable_scrub_method: 'detect'` (default `'fixed'`) moves the scrub **before** the Z tap using full `PRTOUCH_SCRUB` (firm-press tab detection, slope-following scrub repeated until strip contact stops dropping; see [PRTOUCH.md](PRTOUCH.md)). Step 6 then taps Z with the scrubbed nozzle and goes straight to the mesh. `scrub_until_clean` is ignored in this mode.
- `variable_hot_z_rate` (`mm/°C`, `0` = off) with `variable_hot_z_ref_temp` (default `220`): computes `hot_z_comp - hot_z_rate * (EXTRUDER_TEMP - hot_z_ref_temp)` (K2 Plus stock uses `0.00083 mm/°C` for linear nozzle growth). Total offset above `0.3 mm` aborts the print.
- `variable_hot_z_quad` (`mm/°C²`, with `variable_hot_z_tap_temp: 140`): adds `hot_z_quad * (EXTRUDER_TEMP - hot_z_tap_temp)²`. Default `0` on K2; K2 Plus uses `5.1e-6` with `hot_z_comp: 0.017316`.

Without `TOOL` (Creality Print / stock Orca files), the CFS load is deferred to the first `T` command and an adaptive bed heat soak runs instead:

| Bed Temperature Gap at Job Start | Soak |
| :--- | :--- |
| `<= 3 °C` | Skipped (bed already settled) |
| `3–15 °C` | `30–120 s`, scaled |
| `> 15 °C` | `120 s` |

*(A cool bed matters: live probing measured `0.042 mm` Z drift across a 2-minute bed soak.)*

---

## Design Lessons Behind `START_PRINT`

- **Single heat cycle:** Early sequences cycled `140 → 230 → 140 → 250 → 140 → 170 → 140 → 250` (four heat-ups, each oozing). The current `140 → print_temp → 140 → print_temp` flow saves ~5 minutes and keeps the tip clean.
- **Classic `G28` parameter parsing:** `G28 Z NOWIPE=1` does not work because Klipper parses classic `G28` arguments letter-by-letter (`N` = `OWIPE=1`). Flags for `homing_override` pass via macro variables (`START_PRINT.skip_home_wipe`).
- **Bottom reference eliminates stale-Z misses:** Probing from an unreferenced Z after idle can miss contact; `KZ_ALIGN_BOTTOM` on cold start + drift-guarded `SMART_HOME_Z` on warm starts eliminates that failure mode.

## Nozzle Cleaning Routine

Purges follow Creality's proven segmented purge-and-snap routine (for both print starts and colour changes):
- Purge in blocks of at most `90 mm` (five fast pushes separated by `1 mm/s` pauses so strands break cleanly).
- Part fan at `~12%` during purge, then **full fan for `5 s`** so the strand solidifies and snaps cleanly, followed by a `2 mm` retract.
- Full wipe after every block: swing over the chute, circular wipes across both halves of the silicone brush, and three passes back over the chute.

## Prime-Tower-Aware Adaptive Mesh

`BED_MESH_CALIBRATE ADAPTIVE=1` alone only probes under printed objects, leaving a prime tower outside the mesh on an extrapolated edge. When the slicer passes `TOWER_X`/`TOWER_Y`/`TOWER_W` (see [config/ORCA-K2-PROFILE.cfg](../../config/ORCA-K2-PROFILE.cfg)), `START_PRINT` probes the combined bounding box covering both objects and prime tower (plus `adaptive_margin`) at full point density. `BED_MESH_CHECK` then aborts before Layer 1 if mesh deviation or point-to-point slope exceeds safety bounds.
