# Forward Engineering Roadmap (`NEXT-PROJECTS`)

With K2-OpenKlipper running a unified Zero-Python Pure-Rust control stack (`k2host` at `2–8%` isolated `CPU1` utilization, `~399 MiB` free RAM), **100% open-source `#![no_std]` Rust firmware across all 10 printer MCUs**, exact **`1.25 Mbps`** host UARTs and RS-485 (`712 fps`), and four onboard physical sensor modalities (`1,280 Hz` `CS1237` nozzle load cell, `1,600 Hz` `LIS2DW` toolhead accelerometer, `20.6 µm/px` coaxial-LED nozzle microscope, and 5× `28.571 kHz` closed-loop FOC servos), this roadmap tracks active and planned initiatives ordered by quantitative accuracy, precision, and performance payoff (see also the SysML v2 error budgets in [../ARCHITECTURE-SYSML.md](../ARCHITECTURE-SYSML.md)).

---

## Completed Foundation Milestones

| Milestone | Scope & Live-Verified Result (`F008` K2 Plus) | Commits |
| :--- | :--- | :--- |
| **Synced PA & 2-State Viscoelastic Melt Control** | Glitch-free directional `(E_X, E_Y)` split (`0 ULP` mass drift), analytical `SyncedVe` + Carreau + 2-state Maxwell relaxation (`k2fast`/`k2chelper`), and zero-waste `800 Hz` `CS1237` Stage-1 identification (`R² = 0.995`, within `0.8 ms` of optical PA). | `5c80bd7` |
| **FOC Servo Autotune, `0x17` Traces & `24 V` Envelope** | 19-channel `0x08` telemetry, `512`-sample `0x17` SRAM burst traces (`58 B` chunks), `FOC_SERVO_AUTOTUNE` cutting CoreXY X RMS tracking error **`3.3×`** (`7.76 → 2.36 µm`), `Synced PA` servo delay `TIME_OFFSET`, and `800 mm/s` `24 V` voltage-ellipse limiting. | `1ef75a7`, `458d291`, `0fd05a5` |
| **10-MCU Full-Open-Source Firmware & `1.25 Mbps` Buses** | `k2mcu-fw` (`k2mc_001_002`/`k2nz_001_002`, `1.25 Mbps` UART, `500 ns` `TIMER1` stepping, `EXTI` `ButtonsGroup`, 2-regime `McuThermalGuard`), `k2foc-fw` (5× `CH32V303`), `k2belt-fw` (2× `CH32V003`, `40 Hz` `CS1237`, `DMA1_Channel5`), `k2rfid-fw` (`k2r0_010_004`, `10 ms` `TIMER5` `WFI`, `0x15` NDEF/OpenPrintTag, `~PA5` notify), dynamic **`1.25 Mbps` RS-485 (`712.1 fps`, `0/3,562` errs) & `nozzle_mcu ↔ 022` `USART3`** (`10 s` deadman revert + `FIRMWARE_RESTART` recovery), and automatic boot self-healing `/usr/libexec/k2-fleet-autoheal` (`k2-flash-fleet --auto`, 10/10 live audit). | `7df0add`, `35b79a8`, `7dbf80b`, `5b9bbe7`, `098d44d`+ |
| **Ultrasonic `25 kHz` PWM, `SET_FAN_RPM_MODE` & Deep Idle Power** | `25 kHz` `TIMER0` blowers (`1,515–12,301 RPM`, zero whine) + `1 Hz` PI `SET_FAN_RPM` / slicer-transparent `SET_FAN_RPM_MODE` (`M106`/`M107`) + unified `2 kHz` `TIMER2`/`TIMER4` aux/exhaust/LED PWM + cold-boot thermal cross-check; **`6 MHz HSE` FOC standby (`-12.7 °C` / `40–58%` cooler)**, `288 MHz @ 0.90 V` OPP, `simplefb` `TCON0` blanking + boot PLL gating, unplugged `eth0` park, `k2cam` USB0 unbind, `wlan0` PS, `CS1237`/`LIS2DW`/`FM175XX` sleep. | `df505df`, `856d454`, `76c3ff9`, `098d44d`+ |

---

## Active & Planned Roadmap Overview

| Priority | Project | Primary Crates | Est. Payoff |
| :---: | :--- | :--- | :--- |
| **1 (Next)** | [1. `20.6 µm/px` In-Situ Optical CMM Metrology & Closed-Loop Slot Learning](#1-206-µmpx-in-situ-optical-cmm-metrology--closed-loop-slot-learning) | `k2vision`, `k2fast`, `k2klippy` | **`~150 µm` XY trueness** (skew, shrinkage, bore pull-in) |
| **2** | [2. 2D Position-Dependent Spatial Input Shaping & Cross-Axis Decoupling](#2-2d-position-dependent-spatial-input-shaping--cross-axis-modal-decoupling) | `k2chelper`, `k2pa`, `k2klippy` | **`~30 µm` corner clarity**, bed-wide `MZV` |
| **3** | [3. Error-Bounded $G^2$ Spline Corner Blending & CoreXY Diamond Kinematics](#3-error-bounded-g2-spline-corner-blending--corexy-diamond-kinematics) | `k2fast`, `k2klippy` | **`+18%` throughput**, zero chord facet chatter |
| **4** | [4. FOC Servo VFA/Cogging Cancellation, `64×`/`128×` Dual-Edge & Fast Telemetry](#4-foc-servo-vfacogging-cancellation-dual-edge-microstepping--fast-telemetry) | `k2foc-core`, `k2foc-fw`, `k2mcu-fw`, `k2busd` | Eliminates slow-wall VFAs & unlocks `> 500 Hz` 4-axis sync |
| **5** | [5. Toolhead Local Reflexes & Continuous In-Print Sensor Fusion](#5-toolhead-local-reflexes--continuous-in-print-sensor-fusion) | `k2mcu-core`, `k2mcu-fw`, `k2klippy`, `k2pa` | `< 1 ms` crash/clog cutoff, live `LIS2DW` + `CS1237` + `iq` fusion |
| **6** | [6. Predictive Lookahead Part-Fan Lead & 2D Voxel Thermal Observer](#6-predictive-lookahead-part-fan-lead--2d-voxel-thermal-observer) | `k2fast`, `k2klippy` | Eliminates overhang curl without whole-layer slowdowns |
| **7** | [7. Autonomous Parallel Belt Tensioning, Thermal Creep & Plucked-Belt Check](#7-autonomous-parallel-belt-tensioning-thermal-creep--plucked-belt-check) | `k2belt-core`, `k2belt-fw`, `k2foc-fw`, `k2klippy` | `2–3 s` parallel tensioning & live thermal drift tracking |
| **8** | [8. Opt-In `DEEP_SLEEP`, Physical RFID Qualification & Coverage Ratchet](#8-opt-in-deep_sleep-physical-rfid-qualification--coverage-ratchet) | `k2klippy`, `k2screen`, `k2rfid-fw`, `tools/` | `~3+ W` explicit sleep mode, physical tag sign-off, 21-crate ratchet |

---

## 1. `20.6 µm/px` In-Situ Optical CMM Metrology & Closed-Loop Slot Learning

**Target Crates:** `k2vision`, `k2fast`, `k2klippy` · **SysML:** `INIT-01`, `REQ-ACC-001`, `REQ-ACC-002`, `REQ-RHEO-002`

### Motivation
Even with `2.4 µm` CoreXY servo tracking and `< 1 µm` Z homing, real engineering parts suffer `0.10–0.25 mm` dimensional errors from CoreXY frame orthogonality skew ($\theta_{xy} \neq 90^\circ$), material thermal shrinkage (`0.2%` PLA to `0.7–1.0%` ABS/ASA/PA), and inner-bore pull-in (`0.08–0.20 mm` undersized holes). `POST_PRINT_SURFACE_AUDIT` already proves our `PF2`-gated toolhead microscope resolves `20.6 µm/px` directly over printed features.

### Technical Plan
1. **`NOZZLE_CAM_METROLOGY_CAL` (`< 90 s`, 2-Layer Fiducial Cross + Bore Coupon):**
   - Print a `36 × 36 mm` 2-layer coupon with 4 corner fiducial crosses (linked via encoder-backed CoreXY coordinates) and 3 concentric bores (`3.0 / 6.0 / 10.0 mm`).
   - Extract sub-pixel centroids and inner-wall ellipses via `k2vision`'s sparkle-immune morphological segmentation to solve machine-wide `xy_skew_rad` (`hark_metrology.json`), per-slot `(scale_x, scale_y)` (`hark_cfs_slots.json`), and radial `hole_offset_mm`.
   - Apply affine `(scale_x, scale_y, xy_skew_rad)` transparently inside `k2fast` before `bed_mesh` splitting — strictly clamped to `[0.985, 1.020]` scale and `±0.015 rad` skew, and bypassed during raw homing, `KZ_ALIGN`, `NOZZLE_WIPE`, and rear-chute `CFS_*` coordinates.
2. **Closed-Loop Print-to-Print Slot Learning:** Feed `POST_PRINT_SURFACE_AUDIT` metrics into `hark_cfs_slots.json` with confidence-gated EMA bounds (`±1.5%` max per print).
3. **Opt-In `< 2 s` Layer-1 Critical-Island Check (`START_PRINT CHECK_FIRST_LAYER=1`):** Inspect primary island adhesion after Layer 1 using the zero-ooze retract + `PF2` pre-warm + re-prime sequence.

---

## 2. 2D Position-Dependent Spatial Input Shaping & Cross-Axis Modal Decoupling

**Target Crates:** `k2chelper`, `k2pa`, `k2klippy` · **SysML:** `INIT-02`, `REQ-DYN-001`

### Motivation
Across the K2 Plus's `350 × 350 mm` gantry, free belt spans shift natural frequencies by `~6–14 Hz` between center and corners and introduce off-center X↔Y cross-axis yaw coupling, forcing wide 5-pulse shapers (`3hump_ei`) that blur fine corners.

### Technical Plan
1. **`SPATIAL_SHAPER_CALIBRATE` (`< 25 s` 5-Point Grid):** Run fast `1.5–2.0 s` `[lis2dw_k2]` chirps (`25–130 Hz`) at center `(175, 175)` and 4 quadrant anchors `(55, 55)`, `(295, 55)`, `(55, 295)`, `(295, 295)`, fitting bilinear/quadratic surfaces for $f_x(x,y), \zeta_x(x,y), f_y(x,y), \zeta_y(x,y)$ and cross-axis coupling $\alpha_{xy}, \alpha_{yx}$ (`hark_spatial_shaper.json`, auto-invalidated if `BELT_TENSION` shifts `> 10 N`).
2. **Constant-Group-Delay Spatial Kernel (`k2chelper`):** Evaluate local `MZV`/`ZV` pulse weights $(A_k, t_k)$ **re-centered to a single global centroid delay $T_{\text{ref}}$** across the bed (preserving strict step-clock monotonicity and locking `Synced PA` phase everywhere), plus zero-DC-gain ($\sum C_k = 0$) cross-axis cancellation pulses (`0 ULP` steady coordinate error).

---

## 3. Error-Bounded $G^2$ Spline Corner Blending & CoreXY Diamond Kinematics

**Target Crates:** `k2fast`, `k2klippy` · **SysML:** `INIT-03`, `REQ-DYN-002`

### Technical Plan
1. **Tolerance-Bounded $G^2$ Quintic Bezier / Clothoid Corner Blending:** Insert curvature-continuous ($\kappa = 0$ at entry/exit) corner splines inside `k2fast`'s `4,096`-move lookahead ring bounded strictly within chordal deviation $\delta_{\max}$ (`0.015 mm` outer walls, `0.050 mm` infill, `0.15 mm` travel), reconstructing smooth $C^2$ chains from tessellated CAD chords with exact `0 ULP` filament mass conservation (never blending across `G92`, retractions, Z-hops, or exclude-object boundaries).
2. **Full CoreXY Motor-Space Diamond Envelope & Asymmetric Braking Jerk:** Unlock full $\sqrt{2}\times$ (`+41.4%`) orthogonal `(Motor A, Motor B)` thrust on travels/infill (capped by frame-resonance limits on outer walls and the live `24 V` voltage-ellipse envelope) plus gentler corner-entry braking jerk (`decel_ratio`).

---

## 4. FOC Servo VFA/Cogging Cancellation, Dual-Edge Microstepping & Fast Telemetry

**Target Crates:** `k2foc-core`, `k2foc-fw`, `k2mcu-fw`, `k2busd` · **SysML:** `INIT-06`, `REQ-PREC-003`

1. **Dual-Edge `TIM3` (`TI1F_ED`) `64×`/`128×` Microstepping (`12.5 µm → 1.56 µm`):** Co-design `k2mcu-fw`'s `120 MHz` `TIMER1` stepgen with `k2foc-fw`'s `TIM3` step counter to count both rising and falling edges — exploiting the `MT6826S`'s `32,768` counts/rev (`1.22 µm`) resolution and eliminating low-speed staircase quantization on outer walls and arcs.
2. **On-Chip Harmonic Cogging (`iq_cog(θ)`) & Speed-Loop Biquad Notch (VFA Elimination):** Run a ~5 s slow-spin calibration measuring `iq` ripple vs. mechanical angle (`50`-pole / `200`-step / GT2 pulley harmonics) and inject angle-indexed feedforward `iq_cog(θ)` inside `k2foc-fw`'s `28.571 kHz` ISR, paired with an onboard speed-loop biquad notch tuned to the `~268 Hz` gantry torsional resonance.
3. **Compact `16 B` Fast-Telemetry & `0xFF` Phase-Locked Snapshots (`> 500 Hz` 4-Axis Sync):** Replace `82 B` `0x08` frames for live polling with a `16 B` packed telemetry opcode plus a `0xFF` broadcast "latch snapshot" so `X/Y/Z/Z1` freeze `(pos_ref, pos_fdb, iq, spd)` on the exact same microsecond.
4. **Per-Feature Dynamic FOC Stiffness & Torque Profiles:** At `< 1.4 ms`/write (`1.25 Mbps`), switch FOC `Kp`, `i_peak_limit`, and `stall_pos_err_rad` per G-code feature (high stiffness on outer walls, ultra-soft torque limits on homing, nozzle wipes, and filament cutting).

---

## 5. Toolhead Local Reflexes & Continuous In-Print Sensor Fusion

**Target Crates:** `k2mcu-core`, `k2mcu-fw`, `k2klippy`, `k2pa` · **SysML:** `INIT-07`, `REQ-RHEO-003`

1. **Sub-Millisecond On-Toolhead Crash / Clog Reflex (`nozzle_mcu ↔ 022`):** Both the `1,280 Hz` `CS1237` nozzle load cell (`nozzle_mcu`) and `28.571 kHz` extruder FOC (`022`) sit directly linked on `USART3`. Detect sudden nozzle impact or runaway extrusion backpressure directly on `nozzle_mcu` and assert hardware cutoff / `PB3` stall in `< 1 ms` without waiting for Linux scheduling.
2. **Continuous In-Print `1,600 Hz` `LIS2DW` + `1,280 Hz` `CS1237` + `022 iq` Fusion:** At `1.25 Mbps`, full-rate accelerometer + load-cell streaming uses `< 15%` of `/dev/ttyS3` bandwidth (see [../firmware/MCU-STEPGEN-HARDWARE.md](../firmware/MCU-STEPGEN-HARDWARE.md#83-high-bandwidth-host-uart-opportunities-625125-kbs-384-b-window)), unlocking real-time belt-slip/rattle spectral monitoring, Layer-1 squish force tracking, and bounded `±5%` online viscosity micro-trimming.

---

## 6. Predictive Lookahead Part-Fan Lead & 2D Voxel Thermal Observer

**Target Crates:** `k2fast`, `k2klippy` · **SysML:** `INIT-05`, `REQ-THERM-002`, `INIT-04`, `REQ-ACC-004`

1. **Lookahead `M106` Fan Lead (`~0.95 s`):** Pre-advance `M106` / `SET_FAN_RPM` increases using `k2fast`'s `~2.5–3.5 s` motion lookahead to cancel the part blower's spin-up lag (paired with `K_fan` hotend feedforward so nozzle temp stays locked within `±0.3 °C`).
2. **`128 × 128` (`64 KiB` RAM) 2D Voxel Thermal Observer:** Track previous-layer local deposition heat load at `~2.7 mm` cell resolution so small hot spires/chimneys receive targeted local fan boost and pacing without slowing down cool regions.
3. **Chamber Thermo-Mechanical Drift Model (`INIT-04`):** Characterize `ΔZ(T_bed, T_ch)` and `ΔXY(T_ch)` across `20–65 °C` active chambers and replace static bed-soak timers with measured thermal-rate equilibrium gates.

---

## 7. Autonomous Parallel Belt Tensioning, Thermal Creep & Plucked-Belt Check

**Target Crates:** `k2belt-core`, `k2belt-fw`, `k2foc-fw`, `k2klippy`

1. **Parallel Autonomous `SEEK_TENSION(target_adc, max_steps)`:** Execute closed-loop stepping directly on both `0x21` and `0x22` in parallel using `k2belt-fw`'s onboard `40 Hz` trimmed-mean `CS1237` readout (`~2–3 s` total instead of sequential host ping-pong).
2. **In-Print Thermal Belt-Relaxation Monitoring:** Poll `0x21`/`0x22` at `1 Hz` during `60 °C` chamber soaks (`< 0.3%` of `1.25 Mbps` bus load) to track thermal frame expansion vs. belt tension and auto-invalidate spatial shaper caches on `> 10 N` drift.
3. **`640 Hz` `CS1237` (`0x2C`) Plucked-Belt Resonance Cross-Check:** Excite a small X/Y impulse with `k2foc-fw` while sampling `k2belt-fw` at `640 Hz` over `1.25 Mbps` RS-485 to measure physical belt pluck frequency directly on the tensioner load cell.

---

## 8. Opt-In `DEEP_SLEEP`, Physical RFID Qualification & Coverage Ratchet

1. **Explicit Opt-In `DEEP_SLEEP` (`PE12` `24 V` MCU Rail Cutoff) & Smart-Plug PSU Control:** Add an explicit **"Sleep Printer"** button / macro that cuts `gpio140` (`PE12`, dropping all 5 FOC drives and sub-boards to `0 W` / `+0 °C`, waking cleanly via `FIRMWARE_RESTART` + `MOTOR_INIT`) plus optional Moonraker `[power]` smart-plug cutoff to eliminate the `~5–10 W` `24 V` SMPS no-load floor.
2. **Physical Side-Spool RFID Tag Qualification:** Tap real Creality encrypted Mifare Classic 1K and NTAG215/OpenPrintTag spools on live `k2rfid-fw` (`k2r0_010_003`) to verify physical RF antenna tuning (`REG_RF_CFG` / `REG_RX_THRESHOLD`), AES-128 decryption, `PA6 → mcu:PA5` event trigger, and `0x15` NDEF metadata sync into Mainsail / `k2screen`.
3. **21-Crate Coverage Ratchet & Modular Refactor (`INIT-08`):** Promote `k2belt-core` and `k2rfid-core` into `tests/coverage-baseline.json` (`python3 tools/coverage.py --save-baseline`) and keep new pure-algorithmic capabilities out of `k2klippy`'s orchestrator files.
