# Pressure advance from the nozzle strain gauge

The K2's nozzle sits on a strain gauge (used as the Z probe). While
extruding, the same gauge reads melt pressure in the hotend. `PA_CAL_RUN`
uses it to measure pressure advance directly, in the style of CNC Kitchen's
PATuner. No test print or camera is needed: it extrudes over the purge chute.

## Use

```
PA_CAL_RUN SLOT=D            ; measure and report, save nothing
PA_CAL_RUN SLOT=D AUTO=1     ; also save the result to slot D if it passes
```

The touchscreen slot sheet has a **Calibrate PA** button on every loaded slot.
It runs the AUTO version, loading that slot first when it isn't the one in
the nozzle (including after a restart, when no active slot is known). When it
finishes, the screen shows the result (saved PA, or why it was not saved) in a
box that stays up until OK is pressed. Saved values live in the slot record
(`hark_cfs_slots.json`) and are applied by `CFS_SLOT_APPLY` whenever the slot
is selected (T0-T3), so they persist across prints and restarts. The value is stored with the CFS slot record (`hark_cfs_slots`) and
applied whenever that slot is selected. Re-run it for each new reel.

Optional parameters: `TEMP`, `KS` (PA values, default `0.02` to `0.14`),
`SLOW`/`FAST` (mm³/s, default 2 / 12), `CYCLES` (default 8), `NAME`.

## Automatic, every time a slot loads

`PA_CAL_STATIC SLOT=x SAVE=1` measures pressure advance with the nozzle
standing still over the chute (about 90 s) and saves a plausible result to
the slot's filament record: between 0.01 and 0.15, with the speeding-up and
slowing-down steps within 0.05 of each other (`[gcode_macro _PA_STATIC_SAVE]`
`variable_min_pa`, `variable_max_pa`, `variable_max_spread`). Anything else
is reported and the slot keeps its value.

To do that on every load, put this in `printer-overrides.cfg`:

```
[gcode_macro _PA_AUTO]
variable_on_load: 1          # CFS_LOAD_SLOT and LOAD_FILAMENT
variable_on_print_start: 1   # a print start that loads a different slot
```

A failed measurement is reported and the load or print start carries on. It
does not run during a print (tool changes, runout refills). On 10-28 a load
of slot C took 3 min 41 s with the measurement (0.0514 saved).

## What it does

1. References Z on the bottom switch if needed, homes X/Y only (no Z probing,
   so a part left on the bed is fine) and moves to the purge chute.
2. Heats to the slot temperature, **arms the CFS feed** and primes. Two
   unlogged warm-up cycles follow.
3. Logs the gauge while the head wiggles 14 mm over the chute, stepping flow
   slow → fast → slow 8 times per PA value.
4. Writes `config/pa_logs/<name>_{pressure,extruder,marks}.csv`, analyses on
   the printer and prints a table plus the recommended PA.
5. Cools and wipes the nozzle.

About 5 minutes and roughly 0.5 m of filament.

## Method

- **Signal.** The gauge rests at about -1.6 million counts with roughly 200
  counts of noise. A 2 → 12 mm³/s PETG flow step is about 210,000 counts,
  giving a signal-to-noise ratio of 200-400.
- **Sampling.** The nozzle MCU fills a 64-sample buffer (0.78125 ms per
  sample, 50 ms) and only hands it over once full. Each read returns 7-16
  samples, so the buffer is read in chunks by index, before stopping the
  stream (stopping first empties it). Every sample carries its MCU clock tick,
  so it lands exactly on Klipper's print-time axis. A read cycle takes about
  170 ms, so about 29% of the time is covered.
- **Gaps.** Each PA value repeats its flow steps 8 times, and the samples
  around every step are overlaid by time since the step (equivalent-time
  sampling).
- **Criterion.** For a lagging nozzle, the net volume error after an up step
  minus that after a down step is linear in PA and crosses zero at the right
  value. A straight line through all tested PA values gives the result
  (R² typically above 0.97). The CNC Kitchen no-undershoot rule is reported
  alongside.
- **Non-linear melt.** PETG pressure is far from proportional to flow (the
  slow level reads about 70% of a line through zero), so the measured slow
  and fast pressure levels are used directly. A line through zero biased PA
  high (0.12 instead of 0.09).
- **Quality gates.** Signal-to-noise at least 8, a flow step of at least
  20,000 counts, little head motion on the gauge, enough sample coverage, a
  linear fit and a result inside the tested range. Only then does AUTO save.

`tools/pa/sim_pa.py` simulates gappy gauge logs with a known answer;
`analyze_pa.py` runs the same analysis on a Mac and plots the step responses.

## Validation

Creality Hyper PETG at 250 °C measured **0.092**. Printed check, three boxes
at 200 mm/s outer walls:

- PA 0.05 bulged at corners.
- PA 0.085 gave the cleanest corners and seams.
- PA 0.10 starved at line ends.

A second test showed smoothing 0.06 beats 0.038 at the same PA. Inner walls
above about 18 mm³/s starve on this hotend whatever the PA, so keep PETG flow
caps at 16-18.

## Gotchas

- Without `CFS_FEED_START` the extruder pulls the filament off the spool
  against the CFS take-up tension and slips within a second at 5 mm/s.
- In stock Klipper `pressure_advance_smooth_time` was a single symmetric
  triangle filter independent of XY Input Shaper; on K2OS `k2chelper` enables
  **XY-shaper-synchronized extrusion (`SHAPER_SYNC=1`)** and **2-state
  viscoelastic PA** automatically (see below).

---

## Non-Linear Shear-Thinning PA, High-Flow Droop, `Synced PA` & 2-State Viscoelastic PA

In pure-Rust `k2klippy` + `k2fast` + `k2chelper`, the classic linear Klipper
extruder model has been extended with four physical polymer-melt capabilities:

1. **Carreau Non-Linear Shear-Thinning PA (`EXPONENT`, `REF_VELOCITY`):**
   Molten polymers thin at high shear rates ($F(Q) \propto Q^n$ with
   $n \in [0.45, 1.0]$), causing linear PA ($n = 1$) calibrated at low speed to
   starve high-speed corners. `k2chelper` evaluates exact smooth Carreau advance:
   $$\Phi(v_e) = k_0 \, v_e \left(1 + \left(\frac{v_e}{v_c}\right)^2\right)^{\frac{n - 1}{2}}$$
2. **High-Flow Extruder Droop Compensation (`SET_FLOW_DROOP BETA=<s/mm>`):**
   Compensates continuous hobbed-gear micro-slip at high volumetric flow in
   `k2fast` (`finalize_esegs_xy_split_and_droop`) while preserving exact $C^0$
   segment continuity across mid-print `M204` changes.
3. **XY-Shaper-Synchronized Extrusion (`SHAPER_SYNC=1`, default `true`):**
   `k2fast` decomposes filament displacement into continuous directional
   $(E_X(t), E_Y(t))$ (`w_x = r_x^2 / (r_x^2 + r_y^2)` stored in `ext_trapq`
   `Coord.z` with `0 ULP` mass drift), and `k2chelper` convolves $E_X$ with the
   active X input shaper (e.g., `3hump_ei @ 84.8 Hz`) and $E_Y$ with the active
   Y input shaper (e.g., `mzv @ 40.2 Hz`) so plastic exits the nozzle in exact
   phase with asymmetric XY corner trajectories.
4. **2-State Maxwell Viscoelastic Relaxation (`SLOW_SMOOTH_TIME`, `SLOW_WEIGHT`, `VE_LEAD`):**
   Splits the PA advance term into a fast elastic mode $(1 - \alpha_{\text{ve}})\,\Delta e_{\text{PA}}$
   on the shaper-synced fast kernel (`FAST_SMOOTH_TIME`, auto `0.016 s`) and a
   slow entanglement/meniscus relaxation mode $\alpha_{\text{ve}}\,\Delta e_{\text{PA}}(t + \delta t_{\text{ve}})$
   smoothed over `SLOW_SMOOTH_TIME` (`0.065–0.160 s`) with non-negative
   decompression lead `VE_LEAD` (`0..+18 ms`)—keeping nominal extrusion
   starts/stops crisp while pre-bleeding corner and line-end melt pressure.

```gcode
SET_PRESSURE_ADVANCE ADVANCE=0.0202 SMOOTH_TIME=0.060 EXPONENT=0.894 REF_VELOCITY=1.996 SHAPER_SYNC=1 FAST_SMOOTH_TIME=0.016 SLOW_SMOOTH_TIME=0.160 SLOW_WEIGHT=0.321 VE_LEAD=0.0072
SET_FLOW_DROOP BETA=0.0001601
```

## Zero-Extra-Waste Pre-Print `SMART_PRIME_CAL`

`SMART_PRIME_CAL` converts `START_PRINT`'s existing post-mesh `90 mm` (`+ 5 mm`
retract recovery) rear-chute purge into an automatic 2-stage sensor-fused
calibration before every print:

- **Stage 1 (`k2pa::smart_flush` over the rear chute, `0 mm` extra filament):**
  Streams `800 Hz` HX711 nozzle load-cell telemetry across a 9-segment
  step-up/step-down flow staircase (`~14,000+` samples) to identify laminar
  shear-thinning exponent $n$, cold-core / gear-slip `SET_MAX_FLOW` ceiling,
  wet-filament steam-pop count, full-nozzle `chute_k0` (with post-`M109`
  ooze-headspace `pulse_1` outlier rejection), and 2-state Maxwell step-down
  viscoelastic parameters `(ve_slow_smooth_s, ve_slow_weight, ve_lead_s)`.
- **Stage 2 (`k2vision::smart_prime` on K2 Plus, optional / cached via `REUSE_HOURS`):**
  Pre-powers the `PF2` down-facing nozzle microscope during Stage 1's `5.0 s`
  `M106 S255` snap-off fan blast (`0.0 s` added enumeration wait), prints
  compact Zone A (Flow + First-Layer Z) & Zone B (Non-Linear PA + Flow-Droop)
  micro-strips outside the object bbox, captures two `1600×1200` frames, saves
  EMA-learned priors into `hark_cfs_slots.json`, and runs anti-ooze post-camera
  re-prime directly into `_CREALITY_PRIME_LINE`.
