# Next-Generation Motion, Rheology, Servo & Optical Metrology Roadmap

Because K2-OpenKlipper runs a unified single-process Zero-Python Pure-Rust control stack (`k2host`: `k2klippy` + `k2chelper` + `k2fast` + `k2prtouch` pinned to isolated `CPU1` at `SCHED_FIFO 50/80` with `0` `CPU1` JSON/UDS overhead and **`2–8%` real-time core utilization**, paired with `k2raker` + `k2busd` on `CPU0` and `~400 MiB` free RAM), we have massive deterministic compute headroom paired with three onboard physical sensors that stock Klipper never combines:

1. **800 Hz nozzle strain-gauge load cell** (`nozzle_mcu` HX711/CS1237, `k2prtouch` + `k2pa`),
2. **1600 Hz toolhead 3-axis accelerometer** (`[lis2dw_k2]` via `k2prtouch` + `k2pa`),
3. **20.6 µm/px (`48.5 px/mm`, `1600×1200`) coaxial-LED down-facing nozzle microscope** (`PF2`-gated `32e6:9221` via `k2vision`),
4. **5× closed-loop FOC servo controllers** on RS485 (`k2busd`, exposing live `id/iq` torque current, encoder position/speed, MCU temperature, and a 49-register RAM control table including ADRC/LESO observers).

This document tracks the **6 flagship control, efficiency, and metrology projects** built on that foundation—starting with **Project 1 (completed & live-verified)** and detailing the remaining projects in recommended execution order.

---

## Roadmap Overview & Priority Order

| Priority | Project | Primary Crates | Status |
| :--- | :--- | :--- | :--- |
| **1** | [XY-Shaper-Synchronized Extrusion (`Synced PA`) & 2-State Viscoelastic Melt Control](#project-1--xy-shaper-synchronized-extrusion-synced-pa--2-state-viscoelastic-melt-control-completed) | `k2fast`, `k2chelper`, `k2pa`, `k2klippy` | **Completed & Live-Verified (`5c80bd7`)** |
| **2 (Next — Project 5)** | [`20.6 µm/px` In-Situ Optical CMM Metrology & Closed-Loop Print-to-Print Slot Learning](#project-2-next--206-µmpx-in-situ-optical-cmm-metrology--closed-loop-slot-learning) | `k2vision`, `k2fast`, `k2klippy` | **Planned** |
| **3 (Project 2)** | [2D Position-Dependent Spatial Input Shaping & Cross-Axis Modal Decoupling](#project-3--2d-position-dependent-spatial-input-shaping--cross-axis-modal-decoupling) | `k2chelper`, `k2pa`, `k2klippy` | **Planned** |
| **4 (Project 3)** | [Error-Bounded $G^2$ Spline Corner Blending, Curve Reconstruction & CoreXY Diamond Kinematics](#project-4--error-bounded-g2-spline-corner-blending--corexy-diamond-kinematics) | `k2fast`, `k2klippy` | **Planned** |
| **5 (Project 4)** | [Closed-Loop FOC Servo ADRC/Feedforward Autotuning & Predictive Voxel Cooling](#project-5--closed-loop-foc-servo-adrc-autotuning--predictive-2d-voxel-cooling) | `k2busd`, `k2chelper`, `k2klippy`, `k2fast` | **Phase 1 Landed (`FOC_SERVO_AUTOTUNE` + `0x17` traces + `Synced PA` `time_offset`); Phase 2 Voxel Cooling Planned** |
| **6** | [Deep FOC Drive Idle Power Scaling (`144 MHz PLL → 12 MHz HSE` Standby)](#project-6--deep-foc-drive-idle-power-scaling-144-mhz-pll--12-mhz-hse-standby) | `k2foc-fw`, `k2busd`, `k2klippy`, `k2screen`, `k2os` | **Phase 1 & 2 Completed & Live-Verified (`458d291`, `df505df`); Future Host/Peripheral Ideas Catalogued** |
| **7** | [High-Bandwidth Host UART (`625k / 1.25M` bps) & `120 MHz` Hardware Timer PWM Applications](#project-7--high-bandwidth-host-uart-625k--125m-bps--120-mhz-hardware-timer-pwm-applications) | `k2mcu-fw`, `k2mcu-core`, `k2klippy`, `k2busd`, `k2pa` | **MCU/Host Plumbing Landed (`44c9a22`, `b2bb242`); Live `625k/1.25M` Derisking & Higher-Level Features Planned** |

---

## Project 1 — XY-Shaper-Synchronized Extrusion (`Synced PA`) & 2-State Viscoelastic Melt Control *(Completed)*

**Landed in:** `5c80bd7` (`k2fast/src/engine.rs`, `k2chelper/src/kinematics.rs`, `k2pa/src/smart_flush.rs`, `k2klippy/src/{motion,k2_drivers,gcode}.rs`)

### Problem Solved
On large CoreXY gantries, X and Y input shapers can differ by more than `2×` in frequency and pulse count (e.g., `3hump_ei @ 84.8 Hz` on X vs. `mzv @ 40.2 Hz` on Y on our commissioned K2 Plus). Standard Klipper shapes X and Y independently while driving the extruder from *unshaped* sharp-corner `TrapQ` velocity with a single symmetric triangle window—causing directional corner bulges on `slow → fast` turns, corner starvation on `fast → slow` turns, and residual stringing/ooze from slow polymer melt-meniscus relaxation ($\tau_{\text{slow}} \approx 90\text{–}160\text{ ms}$).

### Architecture & Live Results
- **Glitch-Free Directional `(E_X, E_Y)` Extrusion Split (`k2fast`):** Partitions every extrusion segment into continuous X-weighted filament coordinate $E_X(t)$ (`w_x = r_x^2 / (r_x^2 + r_y^2)`, `0.5` on pure-E moves) stored in `ext_trapq`'s unused `Coord.z` (`start_z`, `axes_r_z`), preserving `88 B` `MoveSeg` layout and `0 ULP` filament mass conservation ($E_X(t) + E_Y(t) \equiv E(t)$) across flow-droop scaling, retractions, and non-zero `G92 E<val>` resets.
- **Closed-Form `SyncedVe` Polynomial Antiderivative Kernel (`k2chelper`):** Convolves $E_X$ with `sp_x * W_{h_fast}` and $E_Y$ with `sp_y * W_{h_fast}` analytically, while routing only $\alpha_{\text{ve}}\,\Delta e_{\text{PA}}(t + \delta t_{\text{ve}})$ through a wider slow viscoelastic window $h_{\text{slow}}$ so nominal extrusion starts/stops remain crisp.
- **Zero-Extra-Waste `800 Hz` HX711 Stage-1 Identification (`k2pa`):** Fits a closed-form-$\alpha$ bi-exponential Maxwell step-down relaxation model across `SMART_PRIME_CAL` `return_1..4` and post-flush decay with HX711 single-sample bit-glitch sanitization and post-`M109` ooze-headspace `pulse_1` outlier rejection. Live on `0.8 mm` PLA (`14,715` samples), free-air chute `chute_k0 * pa_scale` predicted `PA = 0.0194 s` (within `0.8 ms` of the optical microscope `0.0202 s` calibration) and identified `tau_decay = 0.0534 s` (`0.1 ms` repeatability), `pa_slow_weight = 0.321`, `pa_slow_smooth_time = 0.160 s`, and `pa_ve_lead = +0.0072 s`.

---

## Project 2 (Next) — `20.6 µm/px` In-Situ Optical CMM Metrology & Closed-Loop Slot Learning

**Target Files:** `k2vision/src/lib.rs`, `k2fast/src/engine.rs`, `k2klippy/src/{k2_drivers,gcode,k2_cfs_hark}.rs`

### Motivation
Even on a mechanically tight CoreXY printer, functional engineering parts typically suffer `0.10–0.25 mm` dimensional errors from three coupled effects:
1. **CoreXY frame/belt orthogonality skew** ($\theta_{xy} \neq 90^\circ$),
2. **Material-specific thermal contraction / shrinkage** (`~0.2%` PLA to `~0.7–1.0%` ABS/ASA/PA),
3. **Inner-bore capillary & polygon pull-in** (making `M3`/`M5`/bearing holes print `0.08–0.20 mm` undersized).

Normally, calibrating skew, shrinkage, and hole compensation requires digital calipers and manual test prints for every spool. Meanwhile, `POST_PRINT_SURFACE_AUDIT` proved our `PF2`-gated toolhead microscope resolves **`20.6 µm/pixel` (`48.5 px/mm`)** directly over printed geometry on the build plate.

### Technical Plan
1. **`NOZZLE_CAM_METROLOGY_CAL` (`< 90 s`, 2-Layer Optical Fiducial Cross + Bore Gauge):**
   - Print a compact `36 × 36 mm`, 2-layer metrology coupon containing 4 corner fiducial crosses (outside the frame of a single image, linked via encoder-backed CoreXY stage coordinates + nozzle-to-camera offset) and 3 concentric circular bores (`3.0 mm`, `6.0 mm`, `10.0 mm`).
   - Fly the down-facing microscope to the 4 corner fiducials and 3 bores at `Z = Z_top + 12.0 mm`, extract sub-pixel centroids and radial inner-wall ellipses via `k2vision`'s sparkle-immune octagonal morphological segmentation, and solve:
     - **Frame XY orthogonality skew** `xy_skew_rad` (machine-wide, persisted to `hark_metrology.json`),
     - **Isotropic / anisotropic filament shrinkage scale** `(scale_x, scale_y)` (persisted per filament slot in `hark_cfs_slots.json`),
     - **Radial inner-contour / small-arc compensation** `hole_offset_mm` (applied to closed inner loops or reported for OrcaSlicer profile sync).
   - Apply affine `(scale_x, scale_y, xy_skew_rad)` transparently inside `k2fast`'s coordinate transform (`stage_transform_move`) prior to `bed_mesh` splitting so every sliced G-code file benefits without re-slicing.
2. **Closed-Loop Print-to-Print Slot Learning from `POST_PRINT_SURFACE_AUDIT`:**
   - Feed `POST_PRINT_SURFACE_AUDIT`'s post-print top-surface track-fusion / inter-line gap / ridge-roughness metrics back into the active `hark_cfs_slots.json` slot record with conservative confidence-gated EMA bounds (`±1.5%` per print), so every filament reel self-refines across real parts.
3. **Opt-In `< 2 s` Layer-1 Critical-Island Verification:**
   - For multi-hour jobs (`START_PRINT CHECK_FIRST_LAYER=1`), use our zero-ooze retract + `PF2` pre-warm + re-prime sequence at the end of Layer 1 to inspect the primary object island for bed-adhesion / severe under-extrusion faults before committing hours of filament.

### Safety & Invariants
- Never apply affine scale beyond `[0.985, 1.020]` or skew beyond `±0.015 rad` (`±0.86°`); reject low-SNR or unseated coupon fits cleanly without mutating saved profiles.
- Bypass XY skew/scale during raw homing, `KZ_ALIGN`, `NOZZLE_WIPE`, and rear-chute `CFS_*` coordinates so machine park/chute/cutter positions remain invariant in machine coordinates.

---

## Project 3 — 2D Position-Dependent Spatial Input Shaping & Cross-Axis Modal Decoupling

**Target Files:** `k2chelper/src/kinematics.rs`, `k2pa/src/shaper.rs`, `k2klippy/src/{motion,k2_drivers,gcode}.rs`

### Motivation
Across the K2 Plus's `350 × 350 mm` CoreXY gantry, free belt span lengths change dramatically between bed center `(175, 175)` and the four corners—shifting natural frequencies by `~6–14 Hz` and introducing **off-center X↔Y cross-axis modal coupling** (where an X impulse twists the Y gantry bar when the toolhead sits near `X = 30` or `X = 320 mm`). Static single-point calibration at `(175, 175)` forces wide, detail-blurring 5-pulse shapers (`3hump_ei`) to tolerate corner frequency drift.

### Technical Plan
1. **`SPATIAL_SHAPER_CALIBRATE` (`< 25 s` 5-Point Chirp Grid):**
   - Excite fast `1.5–2.0 s` band-limited `[lis2dw_k2]` sweeps (`25–130 Hz`) at 5 bed coordinates: center `(175, 175)` and 4 quadrant anchors `(55, 55)`, `(295, 55)`, `(55, 295)`, `(295, 295)`.
   - Fit bilinear / quadratic 2D modal surfaces for:
     - $f_x(x, y)$, $\zeta_x(x, y)$,
     - $f_y(x, y)$, $\zeta_y(x, y)$,
     - Cross-axis coupling gain & phase $\alpha_{xy}(x, y)$ (`X accel → Y ringing`) and $\alpha_{yx}(x, y)$ (`Y accel → X ringing`).
   - Cache the spatial map in `hark_spatial_shaper.json` (invalidated automatically if `BELT_TENSION` changes belt tension by `> 10 N`).
2. **Constant-Group-Delay Spatial & Cross-Coupled Shaper Kernel (`k2chelper`):**
   - **Critical Monotonicity Law:** Naively varying shaper pulse delays $t_k(x, y)$ from move to move changes total filter group delay $\bar{t} = \sum A_k t_k$, which can compress/stretch local time and cause non-monotonic step reversals.
   - Instead, evaluate per-move (or sub-move) `mzv` / `zv` pulse weights $(A_k, t_k)$ at the segment midpoint **re-centered to a single fixed global centroid delay $T_{\text{ref}}$** across the entire bed, and propagate the same local $(A_k, t_k)$ into `Synced PA` (`Project 1`) so XY motion and extrusion stay phase-locked everywhere on the plate!
   - Add zero-DC-gain ($\sum C_k = 0$) cross-axis cancellation pulses (`X → Y` and `Y → X`) into `ShapedCoreXY` kinematics to cancel off-center gantry yaw modes without shifting steady toolhead coordinates (`0 ULP` steady position error).

### Expected Payoff
- Replaces wide `3hump_ei` on X with crisp 3-pulse `mzv` across the full `350 × 350 mm` bed—cutting corner rounding nearly in half while eliminating corner/edge ghosting on full-plate prints.

---

## Project 4 — Error-Bounded $G^2$ Spline Corner Blending & CoreXY Diamond Kinematics

**Target Files:** `k2fast/src/{engine,lookahead,scurve}.rs`, `k2klippy/src/{motion,gcode}.rs`

### Motivation
1. **$G^0$ Polyline Kinks & Chord Facet Chatter:** Even with 7-segment cubic S-curves along individual segments, slicer G-code polylines still meet at discontinuous $G^0$ angle kinks governed by Klipper's `square_corner_velocity` velocity-jump heuristic, and CAD splines tessellated into `0.2–0.8 mm` chords cause high-frequency curvature chatter on curved hulls.
2. **Unused CoreXY Orthogonal Thrust (`+41%`):** Standard Cartesian circular acceleration limits ($\sqrt{a_x^2 + a_y^2} \le A_{\max}$) are sized for `45°` diagonal moves where **one** CoreXY motor carries `100%` of the acceleration force while the other motor idles. Along pure `0°` (X) or `90°` (Y) moves, Motors A and B share the load equally—leaving **`+41.4%` ($\sqrt{2}\times$) of motor torque headroom** completely unused (live Benchy #2 telemetry measured peak XY motor `|iq|` at just `~0.14 A` vs `4.0 A` continuous rating!).

### Technical Plan
1. **Tolerance-Bounded $G^2$ Quintic Bezier / Clothoid Corner Blending & Curve Fitting (`k2fast`):**
   - Inside `k2fast`'s `4,096`-move lookahead ring, insert analytical $G^2$-continuous (position, tangent, and curvature continuous, $\kappa = 0$ at blend entry/exit) corner splines bounded strictly within a configurable chordal deviation tolerance $\delta_{\max}$ (e.g., `0.015 mm` on outer walls, `0.050 mm` on inner walls/infill, `0.15 mm` on pure travel).
   - Detect multi-chord tessellated curves (consecutive short collinear-ish chords with consistent turning sign) and reconstruct smooth $C^2$ arc/spline chains, bounding cruise velocity directly from true physical centripetal acceleration $v \le \sqrt{a_{\text{cent}} / \kappa(s)}$ and centripetal jerk.
2. **CoreXY Motor-Space Diamond Envelope (`|a_x + a_y| \le \sqrt{2} A_{\text{motor}}`, `|a_x - a_y| \le \sqrt{2} A_{\text{motor}}`):**
   - Add opt-in `kinematics_envelope: corexy_diamond` in `k2fast` limiting directional acceleration and jerk directly in `(Motor A, Motor B)` belt-force coordinates (capped by a separate frame-resonance XY ceiling on outer perimeters while unlocking full $\sqrt{2}\times$ thrust on travels, infill, and sparse inner walls).
   - Support **asymmetric braking vs. acceleration jerk** (`decel_ratio` / gentler corner-entry jerk) to further suppress corner entry ringing before sharp direction changes.

### Safety & Invariants
- Strictly preserve exact total filament mass (`dE` redistributed proportionally to arc length along any $G^2$ blend) and never blend across `G92`, retraction/deretraction boundaries, Z-hop corners, or object-exclusion boundaries.

---

## Project 5 — Closed-Loop FOC Servo ADRC Autotuning & Predictive 2D Voxel Cooling

**Target Files:** `k2busd/src/{proto,bus}.rs`, `k2klippy/src/{k2_cfs_hark,k2_drivers,mcu,gcode}.rs`, `k2fast/src/engine.rs`

### Motivation
1. **Unmatched Stock FOC Servo & ADRC/LESO Loop Gains:** All 5 closed-loop servo controllers (`X`, `Y`, `Z`, `Z1`, `E`) expose RAM-configurable position-loop `Kp` (`0x46`), speed-loop `Kp/Ki/Kc` (`0x56/0x57/0x59`), `id/iq` & `ud/uq` feedforward (`0x42/0x43`), and an onboard **Linear Extended State Observer / Active Disturbance Rejection Controller (`LESO`: `b0k`, `z3k`, `wp`, `ws`, `wd` at `0x74..0x79`)** (see [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md)). Stock `1.1.8.0` runs asymmetric `Kp` on X (`100`) vs Y (`300`), introducing phase lag mismatch on `45°` CoreXY diagonals and circles.
2. **Reactive `M106` Blower Lag (`~1.0 s`) & Blunt Whole-Layer Slowdowns:** Slicers emit `M106` right at the start of an overhang/bridge—ignoring the `~0.9–1.2 s` spin-up time of the part-cooling fan to `15,700 RPM`—and slow down entire layers based on total layer duration rather than whether the underlying plastic at `(x, y)` has actually cooled below $T_g$.

### Technical Plan & Phase 1 Status
1. **`FOC_SERVO_AUTOTUNE`, `MOTOR_TELEMETRY` & `Synced PA` Servo Delay Sync *(Phase 1 Completed)*:**
   - **Landed in:** `k2busd/src/{proto,bus}.rs`, `k2chelper/src/kinematics.rs`, `k2klippy/src/{motion,k2_cfs_hark,k2_drivers,gcode}.rs`.
   - **19-Channel `0x08` Telemetry & Multi-Drop DMA Hardening:** Decodes all 19 float/integer `opcode 0x08` channels (`vbus`, `pos_ref`/`pos_fdb`, `spd_ref`/`spd_fdb`, `id`/`iq`, `ia`/`ib`, `step_pulse_cnt`, `ctrl_state`, `en_pin_PB5`, `zazen_active`, `encoder_raw_15b`, `encoder_pos`, `mcu_temp`), `24 V` 2-phase $d$-$q$ voltage-ellipse utilization, and `0x15`/`0x16` snapshots while guarding against stock `mot2_002_081`'s `100`-byte non-circular `DMA1_Channel3` RX overflow (`<= 96 B` TX payload cap, `6 ms` post-burst bus-idle settle, and strictly `10`-byte 3-point timestamped `0x08` tracking brackets during `FOC_SERVO_AUTOTUNE`).
   - **Live K2 Plus Gain & Phase Matching + `Synced PA` `time_offset`:** Live `250 mm/s`, `10,000 mm/s²` testing on K2 Plus (`F008`) proved that matching Motor X (`0x81`, stock `Kp=100`) to Motor Y (`0x82`, stock `Kp=300`) cuts dynamic tracking error on `0x81` by **`3.3×`** (`7.76 µm -> 2.36 µm` RMS, matching `0x82`'s `2.70 µm` RMS within `0.34 µm`). `FOC_SERVO_AUTOTUNE` pairs `10`-byte tracking brackets with `1600 Hz` `[lis2dw_k2]` sweeps (cross-axis leakage + `>120 Hz` hum guard), enforces RAII RAM rollback on any fault and a mandatory `zazen` idle stability soak, and feeds $\Delta\tau_{\text{servo}} = \tau_{\text{servo},E} - \tau_{\text{servo},XY}$ directly into `k2chelper`'s `SyncedVe` `ExtruderData::time_offset_s` (`SET_PRESSURE_ADVANCE TIME_OFFSET=...`).
2. **Predictive Lookahead Part-Fan Lead (`fan_lead_time`) & 2D Voxel Thermal Observer:**
   - Because `k2fast` + `TrapQ` already buffer `~2.5–3.5 s` of upcoming motion lookahead, pre-advance `M106` fan speed increases by the measured tach spin-up time (`~0.95 s`, accompanied by our existing synchronized `fan_feedforward_gain` heater pre-boost so nozzle temperature stays locked within `±0.3 °C`!).
   - Maintain a lightweight `128 × 128` (`~2.7 mm` cell, `64 KiB` RAM) 2D thermal-decay grid of the previous layer's local deposition timestamp and heat load so small hot spires/chimneys receive targeted local fan boost and feedrate pacing without slowing down cool full-plate regions.

---

## Project 6 — Deep FOC Drive Idle Power Scaling (`144 MHz PLL → 12 MHz HSE` Standby)

**Target Files:** `k2foc-fw/src/{pac,hal,app}.rs`, `k2busd/tests/ch32_emu/{soc,bootloader}.rs`, `k2busd/tests/ch32v303_emu_dfu.rs`

### Motivation & Phase 1 Baseline (`458d291`)
Phase 1 (`458d291`) added zero-ISR `WFE` Sleep (`PFIC_SCTLR = WFITOWFE`, `RCC_AHB_SRAMEN | FLITFEN`, `EXTI11` `PB11` start-bit event wake in `< 100 ns`, `EXTI5` `PB5` enable wake in `< 1 µs`, `TIM1->RPTCR = 63` / `892.9 Hz`, `TIM1->BDTR.MOE = 0`, `ADC` `ADON = 0` `95.3%` of the time, and `13.95 Hz` `SPI1` polling). Live on all 5 K2 Plus drives at `18 °C` chamber ambient, Phase 1 cut steady-state `state=off` die temperatures by **`-3.0 °C` to `-5.4 °C`** (`X: 46.6 → 42.1 °C`, `Y: 49.3 → 44.8 °C`, `Z: 43.3 → 38.6 °C`, `Z1: 39.7 → 34.3 °C`, `E: 34.2 → 31.2 °C`, `~2.0–2.5 W` total continuous standby savings) with **`0` RS-485 errors / `0` retries** over `3,066` frames.

Because the 5 motor boards sit inside sealed plastic endcaps fed from the `24 V` rail (linear-regulated down to `3.3 V`, so every `10 mA` at `3.3 V` dissipates `~0.24 W` on the tiny board), the remaining `~14–27 °C` idle rise above ambient comes from two sources:
1. **`144 MHz` PLL + `72/144 MHz` AHB/APB peripheral clock trees** staying energized continuously during `WFE` Sleep (`~15–20 mA` @ `3.3 V` ≈ `~0.35–0.50 W` per drive),
2. **External C30 PCB quiescent current** (`MT6826S` magnetic encoder, dual current-sense op-amps + `1.65 V` ref, RS-485 RX, gate-driver IC, and regulator quiescent draw).

### Phase 2 Live Results (`144 MHz PLL → 12 MHz HSE` Standby — Completed in `df505df`)
Implemented crystal-accurate `144 MHz PLL → 12 MHz HSE` standby scaling (`PLLON = 0`, `PPRE1 = /1`, `ADCPRE = /2`, `USART3->BRR = 52` / `230,769 baud` `+0.16%`, `TIM1->RPTCR = 15` / `3.36 ms`, `ADC1/ADC2/SPI1` APB2 clock gating between `9.30 Hz` polls, glitch-free `PB10 = OUT_PP HIGH` → `UE = 0` → `BRR` → `UE = 1` → `PB10 = AF_PP` baud switching, and read-only live hardware register diagnostic `0xFD`):
- **Live 6-minute quiet soak across all 5 K2 Plus drives (`21.9 °C` chamber ambient, `0` RS-485 errors / `0` retries across `893` TX / `892` RX frames, `0xFD == 0x**7B` on all bus axes):**
  - `X`: **`37.8 °C`** (`+15.9 °C` above chamber vs `+24.5 °C` Phase-1 / `+28.6 °C` original — **`-8.6 °C` below Phase 1, `-12.7 °C` total / `-44%` heat rise!**)
  - `Y`: **`40.7 °C`** (`+18.8 °C` above chamber vs `+27.2 °C` Phase-1 / `+31.3 °C` original — **`-8.4 °C` below Phase 1, `-12.5 °C` total / `-40%` heat rise!**)
  - `Z`: **`34.5 °C`** (`+12.6 °C` above chamber vs `+21.0 °C` Phase-1 / `+25.3 °C` original — **`-8.4 °C` below Phase 1, `-12.7 °C` total / `-50%` heat rise!**)
  - `Z1`: **`31.1 °C`** (`+9.2 °C` above chamber vs `+16.7 °C` Phase-1 / `+21.7 °C` original — **`-7.5 °C` below Phase 1, `-12.5 °C` total / `-58%` heat rise!**)
  - `E`: **`34.2 °C`** (`+12.3 °C` above chamber vs `+16.2 °C` original, `0` faults, `boot_confirmed=true`)
- **Verified wake/sleep & DFU:** 3 consecutive `12 MHz HSE ↔ 144 MHz PLL` `EXTI5` wake/sleep cycles (`0` retries, `0` faults, `0.0 µm` `zazen` hold) plus live `0x0B 0x00` DFU re-entry directly from `12 MHz HSE` standby.
- **Full RV32IMFC silicon emulation (`ch32v303_emu_dfu`):** enforces `PCLK1 <= 72 MHz`, `UE == 0` during `USART3->BRR` writes with `PB10` held `OUT_PP HIGH`, live `USART3` baud matching against `PCLK1`, `RCC_APB2PCENR` clock gating, and `TIM1` `144 MHz ↔ 12 MHz` rate scaling across both `023` and `022` binaries.

### Remaining Future Power-Saving Ideas (Live Idle Audit — `192.168.1.146`)

A live idle audit on `192.168.1.146` confirmed that USB autosuspend (`usb1..4`, `1-1`, `2-1` / `CREALITY CAM` all `runtime_status=suspended`), nozzle-cam `5 V` gating (`PF2` / `gpio162`), Bluetooth reset (`PG14` / `gpio206`), `k2screen` PWM5 backlight sleep (`bl_power=4`, `brightness=0`, `0.0%` CPU), chamber LED auto-off (`_LIGHT_IDLE` `300 s`), `[idle_timeout]` (`600 s`), and all 5 FOC drives (`12 MHz HSE`, `31–41 °C`) are already effective. The remaining future power-saving opportunities are ranked below by ROI:

1. **Fix Host CPU Idle Frequency Bug (`schedutil` + `SCHED_FIFO` → `scaling_max_freq` Cap) — *Completed* (`k2klippy`):**
   - **Live finding:** `scaling_available_governors` only exposes `performance schedutil` (`powersave` is not compiled into the K2OS kernel). Previously `set_cpu_governor_idle(true)` switched to `schedutil`, but because `k2host` runs `SCHED_FIFO` RT threads waking `~100–330×/s`, Linux `schedutil` spiked to `1200 MHz @ 1.10 V` on every RT wakeup—pinning the T113-i at `1200 MHz` for **`65%` of idle uptime** while `[sugov:0]` burned **`3.5%` CPU** (`~49` IPIs/s) thrashing `480 ↔ 1200 MHz`.
   - **Implemented:** `set_cpu_governor_idle(true)` in `k2klippy/src/gcode.rs` now caps `scaling_max_freq` to `cpuinfo_min_freq` (`480000` kHz, preferring `powersave` if present else `schedutil`) while idle and restores `cpuinfo_max_freq` (`1200000` kHz) before switching back to `performance`, locking `480 MHz @ 0.90 V` cleanly with zero `[sugov:0]` thrashing.
2. **Wi-Fi (`wlan0` BCM43456 on 5 GHz) 802.11 Power Save — *High ROI (`~0.4–0.8 W`)* (`k2klippy` / `k2os`):**
   - **Live finding:** `iw dev wlan0 get power_save` reports **`Power save: off`** on `5260 MHz` (`sunxi-mmc` firing `~48` IRQs/s), keeping the 5 GHz receiver awake continuously between beacons.
   - **Plan:** Enable `iw dev wlan0 set power_save on` during `[idle_timeout]` / standby and disable it on print start / active G-code (or leave `on` by default if `~10–40 ms` idle first-packet wake jitter is acceptable; zero effect on local SD printing).
3. **Unused Boot Clocks, Unplugged Ethernet PHY (`eth0`), & Display Scanout (`simple-framebuffer` → `sun4i-drm`) — *Medium ROI (`~0.45–0.9 W`), Kernel/OS Scope* (`k2os`, `k2screen`):**
   - **Unused U-Boot clocks:** `/sys/kernel/debug/clk/clk_summary` shows `pll-video1-4x` (`1.188 GHz`), `pll-video1` (`297 MHz`), `pll-video1-2x` (`594 MHz`), `hdmi-24M` (`24 MHz`), and `riscv` (`24 MHz`) left hardware-enabled (`enable_cnt == 0`, `HW = Y`) despite no TV/HDMI/RISC-V usage. Gate these at boot once clock ownership is clean.
   - **Unplugged `eth0` (`RTL8201F` PHY):** When `carrier = 0` (`operstate = down`), `eth0` remains `IFF_UP` (`flags = 0x1003`), keeping `emac-25M` (`25 MHz`), `bus-emac` (`200 MHz`), the `RTL8201F` PHY, and `udhcpc -i eth0` running (`~0.15–0.3 W`). Bringing `eth0` down when unused (`BMCR_PDOWN`) saves that draw (tradeoff: loses passive Ethernet hot-plug unless paired with periodic link checks or a UI toggle).
   - **LCD Display Engine & Panel Scanout:** Because `/dev/fb0` uses `simple-framebuffer` (`fb0/blank = 0`), `k2screen` backlight sleep cuts LED power, but `pll-video0-4x` (`444 MHz`), `tcon-lcd0` (`444 MHz`), and `bus-tcon-lcd0` (`200 MHz`) continue scanning 60 Hz RGB frames from DRAM (`~0.3–0.6 W`). Migrating to mainline `sun4i-drm` (or adding an explicit TCON/DE blank hook) lets `k2screen` sleep gate display scanout and panel logic too.
4. **Incremental Firmware & Host Polish — *Small Savings (`~0.3–0.6 W` Total)* (`k2foc-fw`, `k2klippy`, `k2busd`):**
   - **`k2foc-fw` `6 MHz` (`HPRE = /2`) + `HSION = 0`:** Halving `12 MHz → 6 MHz` (`USART3->BRR = 26`, still `+0.16%` quartz accuracy) and turning off the `8 MHz` internal RC (`HSION = 0`) is safe and clean, but only saves **`~0.2–0.4 W` total (`~0.5–1.5 °C`)** across all 5 drives because at `12 MHz` the CH32V303 cores themselves already draw `~0.07 W` each. The remaining `+9 to +19 °C` (`~2.5 W` total) is external C30 board quiescent draw (`MT6826S`, current-sense op-amps, gate driver, RS-485 transceiver, `24 V → 3.3 V` LDO) that no MCU clock or `STOP` mode can eliminate.
   - **`k2host` idle timer coalescing:** `k2host` currently consumes `~7%` CPU (`~332` `arch_timer` IRQs/s, `~119` IPIs/s) while completely idle; relaxing non-essential reactor/telemetry poll intervals in standby reduces host wakeups further.
   - **Minor 5 V GPIO rails (optional):** `gpio161` (`PF1`, chamber cam 5 V, if wired) and `gpio210` (`PG18`, USB UDISK 5 V when no USB drive is inserted).
5. **Explicit Opt-In `DEEP_SLEEP` (`gpio140` / `PE12` 24 V MCU Rail Cut) & Smart-Plug PSU Cutoff — *Largest Software Savings (`~3+ W`), Explicit UX Tradeoff* (`k2klippy`, `k2screen`):**
   - Cutting `gpio140` (`PE12`, the `mcu_reset.sh` `24 V` MCU/motor power rail) drops all 5 FOC drives to `+0 °C` ambient and powers down `mcu`, `nozzle_mcu`, and `bed_mcu`.
   - **Tradeoff:** Unsuitable for transparent `[idle_timeout]` because Klipper loses all MCU connections and live bed/hotend thermistor readouts while asleep, and waking requires `FIRMWARE_RESTART` + `MOTOR_INIT` + re-homing. Best implemented as an explicit **"Sleep Printer"** macro / touchscreen button.
   - **Wall-power floor note:** Even with all low-voltage rails off, the `24 V` SMPS idles at `~5–10 W` no-load; cutting that requires an external smart plug controlled via Moonraker `[power]`.

---

## Project 7 — High-Bandwidth Host UART (`625k / 1.25M` bps) & `120 MHz` Hardware Timer PWM Applications

**Foundation Landed in:** `44c9a22`, `b2bb242` (`k2mcu-core`, `k2mcu-fw`, `k2busd`, `k2klippy`; full hardware details in [MCU-STEPGEN-HARDWARE.md](MCU-STEPGEN-HARDWARE.md#8-capabilities--next-projects-unlocked-by-high-bandwidth-uart--hardware-timer-pwm))

### Foundation Unlocked
With `k2mcu-fw` now running `APB2 = 120 MHz`, `DMA0_CH5/6` (`512 B` RX/TX rings, `384 B` `RECEIVE_WINDOW`, zero-race `EXTI3` `PA3` start-bit `WFI` wakeup), 3-tier exact-divisor auto-baud (`1,250,000` / `625,000` / `230,400` bps — **`0.000%` clock error** on both Allwinner `T113-i` `100 MHz` UART and `GD32F303` `60 MHz` `PCLK1` at `1.25M` and `625k`), native `120 MHz` `TIMER0`/`2`/`3`/`4` hardware fan/LED PWM, hardware `SPI0` (`3.75 MHz`), and exact-scaled hardware `EXTI` tachometers (`freq * 30 / ppr`), both serial links and MCU timers have substantial new headroom:

- **Link capacity:** `625,000` bps (`62.5 KB/s`, `2.71×` stock) and `1,250,000` bps (`125 KB/s`, `5.43×` stock) with `2×` deeper `384 B` pipelining.
- **Zero-ISR fan/LED PWM:** Glitch-free `0%`/`100%` hardware compare output (`CAR <= 65,534`) down to `40 µs` (`25 kHz`, `12.2-bit` resolution) while keeping heaters (`max_duration > 0`) on deterministic software GPIO and killing `TIMER0_CCHP` immediately on shutdown/HardFault.

### Planned Capabilities & Follow-On Features

1. **Live Hardware Qualification (`625,000` vs `1,250,000` bps & PWM Linearity Gate — *First Step*):**
   - Qualify `625,000` bps and `1,250,000` bps independently on `/dev/ttyS2` (`mcu` short mainboard PCB trace) and `/dev/ttyS3` (`nozzle_mcu` `~1 m` drag-chain umbilical cable next to `24 V` heater/fan wiring) under simultaneous AC bed + hotend heating EMI, `800 mm/s @ 30,000 mm/s²` CoreXY sweeps, and `TEST_RESONANCES` X/Y.
   - Lock each port to its highest empirically proven zero-invalid, zero-retransmit tier (`1,250,000` on `/dev/ttyS2` and either `1,250,000` or `625,000` on `/dev/ttyS3` depending on umbilical signal integrity).
   - Verify hardware PWM linearity (`0% / 30% / 50% / 75% / 100%`) and exact `EXTI13` (`~12,390 RPM`) / `EXTI12` / `EXTI6` tach readouts.

2. **Hardware Timer PWM Features (`TIMER0`/`2`/`3`/`4` @ `120 MHz`):**
   - **Ultrasonic `25 kHz` 4-Wire Fan Drive (`!nozzle_mcu:PB15` part blower & `!PB14` PTC fan):** Lower `cycle_time` from `0.010` (`100 Hz`) to `0.00004` (`25 kHz`, `PSC = 0`, `CAR = 4,799`) after validating low-duty linearity (`10–30%`) against the `EXTI` tach curve and board gate-driver RC response — eliminating audible `100 Hz` PWM whine and improving low-speed torque.
   - **Flicker-Free Camera Illumination (`chamber_led` `PB0`):** Raise hardware PWM frequency (`>= 2–25 kHz`) on `PB0` to eliminate rolling-shutter exposure banding when dimming chamber LEDs during `k2cam` / `SMART_PRIME_CAL` / `POST_PRINT_SURFACE_AUDIT` capture *(noting `PA12` has no timer channel and stays software PWM unless full on/off)*.
   - **Closed-Loop RPM Fan Control & Tighter Stall/Degradation Guards (`k2klippy`):** Pair glitch-free hardware PWM with un-aliased, exact-RPM `EXTI` telemetry (`PC13`, `PA12`, `PC6`) for closed-loop target-RPM control (compensating duct backpressure, filter loading, and fan wear) and tighter real-time stall/under-speed detection — directly strengthening Project 5 Phase 2's lookahead `fan_lead_time` & 2D voxel cooling.

3. **High-Bandwidth UART Features (`625,000` / `1,250,000` bps + `384 B` Window):**
   - **Continuous In-Print `1,600 Hz` `LIS2DW` Spectral Anomaly Monitoring:** At `625k` / `1.25M` bps, full `1,600 Hz` 3-axis accelerometer streaming uses only **`~16%` / `~8%`** of `/dev/ttyS3` bandwidth (down from `~45%` at `230.4k`). Stream background accelerometer blocks during prints on `CPU0` to detect belt slip, progressive belt loosening, loose hardware rattle, or bearing degradation in real time without perturbing motion timing.
   - **In-Print `1,280 Hz` `CS1237` Force + `022` FOC `iq` Sensor Fusion:** Full-rate `CS1237` nozzle load-cell streaming over `/dev/ttyS3` simultaneously with extruder `queue_step` and `USART3` `022` FOC telemetry unlocks live nozzle-crash / part-detachment abort, partial-clog backpressure detection (fusing `CS1237` axial force with `022` motor `iq` torque current), and live Layer-1 squish monitoring.
   - **Higher-Density Motion Streaming (`Project 3` Spatial Shaper & `Project 4` $G^2$ Splines):** `62.5–125 KB/s` host→MCU throughput with `384 B` pipelining, `4,096` `mcu` move slots, and `500 ns` single-ISR `TIMER1` stepping supports tighter `G2`/`G3` arc chord tolerances, dense $G^2$ spline corner blends, and higher CoreXY speed/accel ceilings with lower `serialqueue` backlog and `0.001 s` `srtt`.
   - **`nozzle_mcu` ↔ `022` `USART3` Baud Boundary Note:** Keep `USART3` at `230,400` bps — `k2foc-fw`'s `6 MHz` deep-standby mode caps `CH32V303` `USART3` at `375 kHz` (`BRR >= 16`), `022` stepping uses dedicated `PB5`/`PB4` `STEP`/`DIR`, and `230,400` preserves stock `022` bootloader/rollback compatibility.
