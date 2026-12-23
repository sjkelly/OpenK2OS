# Pressure Advance, Viscoelastic Extrusion & `SMART_PRIME_CAL`

Pure-Rust `k2klippy` + `k2fast` + `k2chelper` + `k2pa` replace classic linear Klipper Pressure Advance with a **physics-based polymer-melt extrusion model**, calibrated automatically with **zero extra filament waste** using the K2's onboard `CS1237` nozzle strain-gauge load cell (and, on K2 Plus, fused with the `20.6 µm/px` nozzle microscope).

---

## 1. Four Physical Extrusion Extensions (`k2chelper` + `k2fast`)

1. **Carreau Non-Linear Shear-Thinning PA (`EXPONENT`, `REF_VELOCITY`):**
   Molten polymers shear-thin at high flow rates ($F(Q) \propto Q^n$ with $n \in [0.45, 1.0]$), causing linear PA ($n = 1$) tuned at low speed to starve high-speed corners. `k2chelper` evaluates smooth Carreau advance analytically:
   $$\Phi(v_e) = k_0 \, v_e \left(1 + \left(\frac{v_e}{v_c}\right)^2\right)^{\frac{n - 1}{2}}$$
2. **High-Flow Extruder Droop Compensation (`SET_FLOW_DROOP BETA=<s/mm>`):**
   Compensates continuous hobbed-gear micro-slip at high volumetric flow inside `k2fast` (`finalize_esegs_xy_split_and_droop`) while preserving exact $C^0$ continuity across mid-print `M204` acceleration changes.
3. **XY-Shaper-Synchronized Extrusion (`SHAPER_SYNC=1`, default `true`) + Servo Delay (`TIME_OFFSET`):**
   `k2fast` splits filament displacement into continuous directional $(E_X(t), E_Y(t))$ (`w_x = r_x^2 / (r_x^2 + r_y^2)` stored in `ext_trapq`'s `Coord.z` with **`0 ULP` filament mass drift**). `k2chelper` convolves $E_X$ with the active X input shaper and $E_Y$ with the active Y input shaper, shifted by the closed-loop extruder-vs-XY FOC servo group-delay differential (`TIME_OFFSET`, e.g. `+1.75 ms` default on K2 Plus; see [../firmware/MOTOR-FOC-KINEMATICS-INTEGRATION.md](../firmware/MOTOR-FOC-KINEMATICS-INTEGRATION.md)), so plastic exits the nozzle in exact phase with asymmetric CoreXY corners.
4. **2-State Maxwell Viscoelastic Relaxation (`SLOW_SMOOTH_TIME`, `SLOW_WEIGHT`, `VE_LEAD`):**
   Splits the PA advance term into a fast elastic mode $(1 - \alpha_{\text{ve}})\,\Delta e_{\text{PA}}$ on the shaper-synced fast kernel (`FAST_SMOOTH_TIME`, auto `0.016 s`) and a slow entanglement/meniscus relaxation mode $\alpha_{\text{ve}}\,\Delta e_{\text{PA}}(t + \delta t_{\text{ve}})$ smoothed over `SLOW_SMOOTH_TIME` (`0.065–0.160 s`) with non-negative decompression lead `VE_LEAD` (`0..+18 ms`) — keeping nominal extrusion starts/stops crisp while pre-bleeding corner and line-end melt pressure.

```gcode
SET_PRESSURE_ADVANCE ADVANCE=0.0403 SMOOTH_TIME=0.060 EXPONENT=0.918 REF_VELOCITY=1.996 SHAPER_SYNC=1 FAST_SMOOTH_TIME=0.016 SLOW_SMOOTH_TIME=0.160 SLOW_WEIGHT=0.277 VE_LEAD=0.0078 TIME_OFFSET=0.00175
SET_FLOW_DROOP BETA=0.0001601
```

---

## 2. Automatic Pre-Print Calibration (`SMART_PRIME_CAL`) & On-Demand `FILAMENT_CAL_CHUTE`

### Automatic Before Every Print (`START_PRINT`)
`SMART_PRIME_CAL` repurposes `START_PRINT`'s existing post-mesh `90 mm` (`+ 5 mm` retract recovery) rear-chute purge into a 2-stage sensor-fused calibration:

- **Stage 1 (`k2pa::smart_flush` over the rear chute — `0 mm` extra filament):**
  Streams `800 Hz` `CS1237` nozzle load-cell telemetry (`~14,000–22,000+` samples) across a 9-segment step-up / step-down flow staircase to identify:
  - Laminar Carreau shear-thinning exponent $n$ and reference velocity $v_c$,
  - Cold-core / gear-slip volumetric ceiling (`SET_MAX_FLOW`),
  - Wet-filament steam-pop count,
  - Full-nozzle hydraulic time constant `chute_k0` (with single-sample bit-glitch sanitization and post-`M109` ooze-headspace `pulse_1` outlier rejection),
  - 2-state Maxwell step-down viscoelastic parameters `(ve_slow_smooth_s, ve_slow_weight, ve_lead_s)`.
- **Stage 2 (`k2vision::smart_prime` on K2 Plus — optional, cached via `REUSE_HOURS`):**
  Pre-powers the `PF2` down-facing nozzle microscope during Stage 1's `5.0 s` `M106 S255` snap-off fan blast (`0.0 s` added USB enumeration wait), prints compact Zone A (Flow + First-Layer Z) and Zone B (Non-Linear PA + Flow-Droop) micro-strips outside the print bounding box, captures two `1600×1200` frames, caches learned priors in `hark_cfs_slots.json` (automatically invalidated on filament unload/load or spool swaps), and runs an anti-ooze recovery prime straight into `_CREALITY_PRIME_LINE`.

### On-Demand Chute Calibration (`FILAMENT_CAL_CHUTE`)
To calibrate a freshly loaded reel at any time while idle (without printing on the bed), run from Mainsail or tap **Filament Cal** in `k2screen`'s Maintenance grid:

```gcode
FILAMENT_CAL_CHUTE SLOT=E       ; rear spool (or SLOT=A..D for CFS)
```

`FILAMENT_CAL_CHUTE` wraps `SMART_PRIME_CAL MODE=chute_only FORCE=1 SAVE=1` inside `RUN_SAFE` (ensuring safe heater/fan/chute cleanup on any error) and persists the fitted `(PA k0, Carreau n, max_clean_Q, 2-state VE)` directly to `hark_cfs_slots.json`, which `CFS_SLOT_APPLY` loads automatically whenever that slot is selected (`T0`–`T3` or `E`).

*(Live K2 Plus `0.4 mm` Generic PETG benchmark at `250 °C`: `22,120` samples, `R² = 0.995`, solving `PA k0 = 0.0403 s`, `n = 0.918`, `max_clean_Q = 24.0 mm³/s`, `ve_w = 0.277`, `ve_st = 0.160 s`, `ve_lead = +0.0078 s`. On `0.8 mm` PLA, free-air chute `chute_k0 × pa_scale` predicted `PA = 0.0194 s` — within `0.8 ms` of the optical microscope `0.0202 s` calibration!)*

---

## 3. Load-Cell Signal Physics & Practical Notes

- **Signal-to-noise:** The `CS1237` nozzle strain gauge rests around `-1.6M` counts with `~200` counts of noise; a `2 → 12 mm³/s` flow step produces `~210,000` counts (`SNR ≈ 200–400`).
- **Non-linear melt curve:** Polymer backpressure is sub-linear in flow (e.g. PETG at low flow sits well above a straight line through zero), which is why `k2pa` fits the Carreau power-law curve directly instead of extrapolating linearly through zero.
- **CFS feed arming:** When calibrating a CFS slot (`A`–`D`), `CFS_FEED_START` must arm the box feed motor so the extruder does not pull against passive CFS take-up tension and slip (`FILAMENT_CAL_CHUTE` and `SMART_PRIME_CAL` handle this automatically).
- **Optical cross-check (K2 Plus):** For dedicated bed-printed optical verification or calibrating a new nozzle diameter's `chute → bed` empirical factor (`empirical_scale`), run `NOZZLE_CAM_PA_FUSED` or `NOZZLE_CAM_PA_CAL` — see [NOZZLE-CAM-VISION.md](NOZZLE-CAM-VISION.md).
- **Backwards-compatible PA macros:** Legacy `PA_CAL_STATIC` (including Hark Mainsail's CFS Panel **Calibrate PA** button) and `PA_CAL_RUN` delegate cleanly to **`FILAMENT_CAL_CHUTE`** (`SMART_PRIME_CAL MODE=chute_only` inside `RUN_SAFE`), and `_PA_AUTO` uses `SMART_PRIME_CAL` directly — so every UI button and macro executes the live `800 Hz` `CS1237` solver.
