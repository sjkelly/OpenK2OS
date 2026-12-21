# K2-OpenKlipper Systems Architecture & SysML Steering Guide

> **Authoritative Textual Model (SSOT):** [`docs/sysml/k2_openklipper.sysml`](sysml/k2_openklipper.sysml) *(OMG SysML v2 Textual Notation)*
>
> **Scope:** Full-stack cyber-physical systems architecture for the Creality K2 series (**K2 Plus `F008`**, **K2 `F021`**, **K2 Pro `F012`**) — spanning mainline Linux `6.18.64`, `k2os`, the 17-crate pure-Rust workspace (`~205 kLOC`), dual `GD32F303` step-generation MCUs (`k2mcu-fw`), five `CH32V303` closed-loop FOC servos (`k2foc-fw`), and four onboard physical sensing modalities.

---

## 1. Can SysML Guide K2-OpenKlipper to Peak Accuracy, Precision, and Performance?

**Yes — specifically Git-native SysML v2 (textual model + Mermaid architectural views + parametric error budgets).**

K2-OpenKlipper has already crossed the threshold where individual-component hacks yield big wins. The remaining frontier between a "very fast open-source Klipper printer" and **the most accurate, precise, and optimally performing CoreXY 3D printer possible on this hardware** is dominated by **cross-domain physical couplings**:

- **Mechanical geometry ↔ Optical metrology ↔ Kinematics:** Frame skew, thermal expansion, and filament shrinkage (`100–250 µm`) dwarf servo tracking error (`2.4 µm`) and load-cell repeatability (`< 1 µm`).
- **Structural dynamics ↔ Extrusion rheology ↔ Servo lag:** Varying 2D spatial input-shaper frequencies across a `350 × 350 mm` bed changes filter group delay; unless constrained to a constant global centroid delay $T_{\text{ref}}$ and phase-locked to `Synced PA` and $\Delta\tau_{\text{servo}} = \tau_E - \tau_{XY}$, improving XY ringing actively degrades corners.
- **Electromagnetics ↔ Trajectory planning:** Unlocking `+41.4%` ($\sqrt{2}\times$) CoreXY orthogonal thrust without saturating the `24 V` 2-phase $d$-$q$ voltage ellipse requires sharing exact motor constants $(R, L, K_e, p)$ and live $V_{\text{bus}}$ across `k2foc-core`, `k2busd`, and `k2fast`.
- **Real-time compute ↔ Shared bus safety:** Adding new closed-loop features must never violate `CPU1` isolation (`<= 15%` load, `0` JSON allocations), `/dev/ttyS5` `<= 96 B` DMA limits, `nozzle_mcu` `<= 60 B` `transparent_send` frames, or `<= 35 µs` `PB5 ~EN` hardware cutoffs.

### Why SysML v2 Works Here (and How to Avoid MBSE Bloat)

| What SysML v2 Gives This Project | How We Keep It Lightweight & Practical |
| :--- | :--- |
| **Quantitative Error Budgets (`constraint def`):** Decomposes top-level accuracy (`<= 35 µm` XY, `<= 15 µm` Z) into measurable sub-budgets so every new feature justifies *which error term* it shrinks. | Plain UTF-8 text in [`docs/sysml/k2_openklipper.sysml`](sysml/k2_openklipper.sysml) — diffs cleanly in Git PRs, zero proprietary XML/GUI silos. |
| **Explicit Cross-Domain Invariants:** Locks physics laws (`0 ULP` filament mass conservation, $V_d^2 + V_q^2 \le V_{\max}^2$, constant shaper group delay, read-only `0x0802_2C00`) in one place. | Paired directly with visual Mermaid views in this document for fast human onboarding and review. |
| **Hard Interface & Allocation Control:** Prevents `k2klippy` bloat and enforces strict `CPU1` vs. `CPU0` and MCU boundaries. | Every requirement `REQ-*` maps directly to `cargo test`, SIL twins, silicon emulators, QEMU, and live hardware gates. |
| **Single Source of Truth:** Eliminates drift between `README.md`, `PROJECT-STATUS.md`, `NEXT-PROJECTS.md`, and code. | Updated in the same PR whenever a requirement, bus contract, crate boundary, or verified KPI changes. |

---

## 2. Project Architecture Review (Baseline Audit & Identified Gaps)

### 2.1 Audited Baseline Strengths (`~205 kLOC`, 17 Rust Crates, 8 Active Compute Nodes)

K2-OpenKlipper already possesses an extraordinarily rare vertically integrated foundation:

- **100% Open-Source Across All 7 Core Printer MCUs + Linux `6.18.64`:** Mainline Linux `6.18.64-k2plus` (`irqaffinity=0 rcu_nocbs=1`) + `~13.2 MiB` Zero-Python SquashFS `k2os` + unified single-inode `k2bin`/`k2host` (`CPU1` `SCHED_FIFO 50/80` + `mlockall` at **`2–8%` utilization**, **`~399 MiB` / `82.5%` free RAM**, `0` idle eMMC writes/s) + pure-Rust `#![no_std]` `k2mcu-fw` on both `GD32F303` step-gen MCUs (`mcu` & `nozzle_mcu`) + pure-Rust `#![no_std]` `k2foc-fw` on all 5 `CH32V303` RISC-V FOC servos (`X`, `Y`, `Z`, `Z1`, `E`).
- **Four Physical Sensor Modalities Unified In-Process (Zero Subprocess/CFFI Overhead):**
  1. **5× `15-bit` `MT6826S` Magnetic Shaft Encoders** (`1.2207 µm` XY resolution) + simultaneous dual-ADC shunt currents (`0.806 mA/LSB` on `023`, `2.014 mA/LSB` on `022`) + `LESO` $z_3$ disturbance observers.
  2. **`1280 Hz` / `800 Hz` Chipsea `CS1237` 24-Bit Nozzle Load Cell** (`PA15 → PC7` hardware stop, `SMART_PRIME_CAL` rheology, `ExtrusionHealthMonitor` `R² = 0.950` force fit).
  3. **`1600 Hz` 3-Axis `LIS2DW` Toolhead Accelerometer** (Welch PSD shaper calibration + `FOC_SERVO_AUTOTUNE` cross-axis & `>120 Hz` hum scoring).
  4. **`20.6 µm/px` (`48.5 px/mm`, `1600×1200`) Coaxial-LED Down-Facing Nozzle Microscope** (`k2vision`, sparkle-immune octagonal morphological segmentation, `SMART_PRIME_CAL` Stage 2, `POST_PRINT_SURFACE_AUDIT`).
- **Measured Best-in-Class Precision & Thermal Stability:** `< 1 µm` warm `SMART_HOME_Z` repeatability (`2.3 µm` PRTouch probing std-dev on `k2mcu-fw`), `2.36 / 2.70 µm` matched CoreXY servo RMS tracking (`0.34 µm` A/B parity), **`0.297 °C` RMS / `-0.000 °C` mean** hotend temperature across a 150-layer Benchy under `100%` part fan, `0.991` top-surface fusion score, and `40–58%` FOC standby heat-rise reduction (`12 MHz HSE` + `WFE`).
- **Four-Tier Virtual Verification Pyramid:** `466+` Rust tests (`78.69%` workspace line coverage; **`96.59%` `k2foc-core`**, **`99.11%` `k2foc-fw`**, **`89.34%` `k2chelper`**, **`89.01%` `k2fast`**), continuous-physics `28.571 kHz` 2-phase PMSM SIL twin, full RV32IMFC (`ch32_emu`) & Cortex-M4F (`gd32_emu`) silicon emulators, and a `16`-check ARMv7 Linux `6.18.64` QEMU full-OS suite.

### 2.2 Six Concrete Architectural Gaps & Coupling Risks Found in Review

| # | Architectural Gap / Risk | Concrete Evidence from Codebase Audit | How SysML Steers the Fix |
| :---: | :--- | :--- | :--- |
| **1** | **Macroscopic Trueness vs. Microscopic Precision Gap** | Servo tracking (`2.4 µm`) and Z homing (`< 1 µm`) are ultra-precise, yet uncompensated frame XY skew, material shrinkage (`0.2–1.0%`), and bore pull-in still leave **`100–250 µm`** real-part dimensional error. | Formalizes `REQ-ACC-001` (`<= 35 µm` XY RSS) & `REQ-ACC-002` (`NOZZLE_CAM_METROLOGY_CAL`) as **Priority #1** in the error budget (`INIT-01`). |
| **2** | **Unmodeled Chamber Thermo-Mechanical Frame & Bed-Soak Drift** | `START-SEQUENCE.md` measured **`42 µm` Z drift** across a 2-minute bed soak; active `60 °C` ABS/ASA chambers expand aluminum gantry beams and Z leadscrews without an explicit thermal-kinematic compensation model. | Adds **`REQ-ACC-004`** & **`INIT-04`** (`ΔZ(T_bed, T_ch)`, `ΔXY(T_ch)`, and closed-loop thermal equilibrium soak gate) to the Z/XY error budgets. |
| **3** | **Delicate Multi-Stage Motion/Rheology Coupling** | Upcoming 2D spatial shaping (`Project 3`) and $G^2$ spline corner blending (`Project 4`) interact directly with `SyncedVe` PA (`Project 1`) and `24 V` CoreXY diamond limits. Naive variable shaper delays break step-clock monotonicity; naive spline blending breaks filament mass conservation. | Enforces `SpatialShaperMonotonicityConstraint` (constant $T_{\text{ref}}$, zero-DC cross-axis gain) and `FilamentMassConservationConstraint` (`0 ULP` drift) before code lands. |
| **4** | **Unexploited FOC Harmonic & Online Extrusion Headroom** | All 5 axes now run open-source `k2foc-fw`, yet speed-loop notch filters (`0x92–0x9d`) and cogging/GT2 belt-tooth ripple cancellation (`0x9e–0xa7`) remain unused — leaving slow-wall VFA ripples unaddressed. Likewise, `ExtrusionHealthMonitor` detects faults/derates rather than performing bounded online flow/viscosity micro-trimming. | Adds **`REQ-PREC-003`** (`INIT-06`: in-servo VFA/cogging harmonic feedforward) and extends **`REQ-RHEO-003`** (`INIT-07`: bounded `±5%` online viscosity adaptation). |
| **5** | **Monolithic Growth Concentration in `k2klippy`** | Workspace LOC audit shows `k2klippy` is **`72,473 LOC` (`35%` of all Rust code)** across just 14 files (`73.35%` cov), heavily concentrated in `k2_drivers.rs` and `k2_cfs_hark.rs`, whereas isolated algorithmic crates (`k2fast`, `k2chelper`, `k2foc-core`) achieve **`89–99%` coverage**. | Establishes **`REQ-PORT-001`** (`INIT-08`): pure-algorithmic additions (CMM metrology, spatial shaping, 2D voxel cooling, thermo-drift) must live in pure host-testable modules/crates, keeping `k2klippy` as a thin orchestrator. |
| **6** | **Multi-Model Hardware Parity & Documentation Drift** | `README.md` still states "12-crate" / "14-crate" and "Keep Creality's MCU firmware" even though `Cargo.toml` has **17 crates** and `k2mcu-fw` is live print-verified on K2 Plus (`F008`). Live `k2mcu-fw` on `F021` (`PC1` TMC2208 Z) & `F012`, multi-box CFS on K2 Plus, and physical AC-pull `PLR_RESUME` remain open release gates. | Makes [`k2_openklipper.sysml`](sysml/k2_openklipper.sysml) the single canonical inventory & release-gate baseline (`VER-TIER4-HW`). |

---

## 3. SysML View 1 — Requirements Architecture (`req`)

### 3.1 Top-Level Requirements Decomposition

```mermaid
flowchart TD
    NS["North Star: Most Accurate, Precise & Optimal CoreXY 3D Printer"]

    ACC["Accuracy / Trueness to CAD"]
    PREC["Precision / Repeatability & Surface Finish"]
    DYN["Motion Dynamics & Trajectory Fidelity"]
    RHEO["Extrusion Rheology & Closed-Loop Learning"]
    THERM["Thermal Stability & Predictive Cooling"]
    RT["Hard Real-Time Determinism & Bus Integrity"]
    SAFE["Fail-Closed Safety & Unbrickable Recovery"]
    OPS["Efficiency, Portability & Modularity"]

    NS --> ACC
    NS --> PREC
    NS --> DYN
    NS --> RHEO
    NS --> THERM
    NS --> RT
    NS --> SAFE
    NS --> OPS

    ACC --> R_ACC1["REQ-ACC-001: XY Trueness <= 35 um RSS"]
    ACC --> R_ACC2["REQ-ACC-002: Optical CMM Cal < 90 s"]
    ACC --> R_ACC3["REQ-ACC-003: First-Layer Z <= 15 um RSS"]
    ACC --> R_ACC4["REQ-ACC-004: Chamber Thermo-Drift Comp"]

    PREC --> R_PREC1["REQ-PREC-001: Z Home <= 2.5 um Std-Dev"]
    PREC --> R_PREC2["REQ-PREC-002: CoreXY Servo <= 3.0 um RMS & <= 0.5 um A/B Skew"]
    PREC --> R_PREC3["REQ-PREC-003: FOC Cogging & GT2 VFA Suppression"]

    DYN --> R_DYN1["REQ-DYN-001: 2D Spatial Shaper Constant Group Delay"]
    DYN --> R_DYN2["REQ-DYN-002: G2 Splines <= 15 um & 24 V CoreXY Diamond 800 mm/s"]

    RHEO --> R_RHEO1["REQ-RHEO-001: SyncedVe Carreau + 2-State Maxwell PA (0 ULP)"]
    RHEO --> R_RHEO2["REQ-RHEO-002: Zero-Waste SMART_PRIME_CAL & +/-1.5% Slot EMA"]
    RHEO --> R_RHEO3["REQ-RHEO-003: 2x2 iq x CS1237 Fusion & Online Viscosity Trim"]

    THERM --> R_TH1["REQ-THERM-001: Hotend <= 0.5 degC RMS w/ Adaptive FF"]
    THERM --> R_TH2["REQ-THERM-002: ~0.95 s Fan Lead & 128x128 Voxel Observer"]

    RT --> R_RT1["REQ-RT-001: CPU1 <= 15%, 0 JSON, 0 MCU Retransmits"]
    RT --> R_RT2["REQ-RT-002: Warm Start Z <= 15 s & Cold Boot <= 10 s"]
    RT --> R_RT3["REQ-RT-003: RS485 <= 96 B & Transparent/Trace <= 60 B"]

    SAFE --> R_SF1["REQ-SAFE-001: Hard MCU ADC Shutdown, INITIAL_PINS, 500 ms IWDG"]
    SAFE --> R_SF2["REQ-SAFE-002: <= 35 us PB5 Cutoff, RO Cal, 45 s Auto-DFU, PE12 Kill"]
    SAFE --> R_SF3["REQ-SAFE-003: Atomic Inactive A/B Slot & Unquoted U-Boot"]

    OPS --> R_PW1["REQ-PWR-001: 480 MHz Host + 12 MHz HSE FOC Standby"]
    OPS --> R_PT1["REQ-PORT-001: F008/F021/F012 Parity, Modular Crates, >= 78.5% Cov"]
```

### 3.2 Master Requirements Traceability Matrix

| Req ID | Requirement Summary | Quantitative Target | Live Baseline (`F008`) | Status | Primary Allocation | Verification Tier |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`REQ-ACC-001`** | XY dimensional trueness (`100 mm` span) | `<= 35 µm` RSS | `~120–250 µm` (uncomp.) | **Planned (`INIT-01`)** | `k2vision`, `k2fast` | Tier 1, Tier 4 |
| **`REQ-ACC-002`** | In-situ `20.6 µm/px` optical CMM calibration | `< 90 s`, scale `[0.985, 1.020]`, skew `±0.015 rad` | `20.6 µm/px` audit verified | **Planned (`INIT-01`)** | `k2vision`, `k2fast`, `k2klippy` | Tier 1, Tier 4 |
| **`REQ-ACC-003`** | First-layer Z height accuracy | `<= 15 µm` RSS | `~20 µm` warm / `~45 µm` cold | **Partial (`INIT-04`)** | `k2prtouch`, `k2klippy`, `k2vision` | Tier 1, Tier 4 |
| **`REQ-ACC-004`** | Chamber thermo-mechanical drift (`20–65 °C`) | `<= 10 µm` Z, `<= 12 µm` XY | `42 µm` bed-soak shift obs. | **New Gap (`INIT-04`)** | `k2fast`, `k2klippy`, `k2prtouch` | Tier 1, Tier 4 |
| **`REQ-PREC-001`** | Warm Z home repeatability | `<= 2.5 µm` std-dev (`0.35 mm` guard) | **`< 1.0 µm` warm / `2.3 µm` mesh** | **Verified** | `k2prtouch`, `k2mcu-fw`, `k2klippy` | Tier 2, Tier 4 |
| **`REQ-PREC-002`** | CoreXY FOC tracking & A/B symmetry | `<= 3.0 µm` RMS, `<= 0.5 µm` A/B delta | **`2.36 / 2.70 µm` (`0.34 µm` delta)** | **Verified** | `k2foc-fw`, `k2foc-core`, `k2busd` | Tier 2, Tier 4 |
| **`REQ-PREC-003`** | Surface finish & VFA/cogging suppression | Fusion `>= 0.98`, notch/cogging FF | `0.991` top fusion; VFA uncomp. | **New Gap (`INIT-06`)** | `k2foc-core`, `k2foc-fw`, `k2pa`, `k2vision` | Tier 2, Tier 4 |
| **`REQ-DYN-001`** | 2D spatial input shaping & cross-axis cancel | `< 25 s` 5-pt map, constant $T_{\text{ref}}$, `0` DC cross | Single-point `3hump_ei` / `mzv` | **Planned (`INIT-02`)** | `k2chelper`, `k2pa`, `k2klippy` | Tier 1, Tier 4 |
| **`REQ-DYN-002`** | $G^2$ spline corner blend & CoreXY diamond | `<= 15 µm` outer wall, `800 mm/s` `24 V` FWC | `800 mm/s` `24 V` diamond **Verified**; $G^2$ planned | **Phase 1 Done (`INIT-03`)** | `k2fast`, `k2foc-core` | Tier 1, Tier 2, Tier 4 |
| **`REQ-RHEO-001`** | `Synced PA` + Carreau + 2-state Maxwell VE | `0 ULP` mass conservation, `Δτ_servo` aligned | **Live-verified (`+1.75 ms`, `0.8 ms` chute match)** | **Verified** | `k2fast`, `k2chelper`, `k2pa` | Tier 1, Tier 4 |
| **`REQ-RHEO-002`** | Zero-waste `SMART_PRIME_CAL` + slot learning | `0 mm` extra chute waste, `±1.5%` EMA slot update | Stage 1+2 **Verified**; auto-EMA planned | **Phase 1 Done (`INIT-01`)** | `k2pa`, `k2vision`, `k2klippy` | Tier 1, Tier 4 |
| **`REQ-RHEO-003`** | 2×2 `iq_E × CS1237` fault fusion & viscosity trim | `R² >= 0.90`, 4-quadrant fault + `±5%` online trim | Fault fusion **Verified (`R² = 0.950`)**; trim planned | **Phase 1 Done (`INIT-07`)** | `k2klippy`, `k2busd`, `k2pa` | Tier 1, Tier 4 |
| **`REQ-THERM-001`** | Predictive hotend thermal control | `<= 0.5 °C` RMS under `0–100%` fan steps | **`0.297 °C` RMS / `-0.000 °C` mean** | **Verified** | `k2klippy`, `k2mcu-fw` | Tier 1, Tier 4 |
| **`REQ-THERM-002`** | Predictive `M106` fan lead & 2D voxel cooling | `~0.95 s` spin-up lead, `<= 64 KiB` `128×128` grid | Reactive `M106` | **Planned (`INIT-05`)** | `k2fast`, `k2klippy` | Tier 1, Tier 4 |
| **`REQ-RT-001`** | Hard real-time `CPU1` isolation & RAM budget | `CPU1 <= 15%`, `0` JSON/retransmits, `>= 75%` RAM free | **`2–8%` CPU1, `0` errors, `82.5%` RAM free** | **Verified** | `kernel`, `k2bin`/`k2host`, `k2klippy` | Tier 3, Tier 4 |
| **`REQ-RT-002`** | Fast warm start & cold OS boot | Warm Z `<= 15.0 s`, cold Ready `<= 10.0 s`, `0` idle writes | **`9.8–15.0 s` warm Z, `< 10 s` boot, `0` writes/s** | **Verified** | `k2init`, `k2klippy`, `k2os` | Tier 3, Tier 4 |
| **`REQ-RT-003`** | Shared RS485 & `transparent_send` wire limits | `/dev/ttyS5 <= 96 B` (+`6 ms` settle), `noz0 <= 60 B` | **`58 B` `0x17` chunks, `0` bus errors** | **Verified** | `k2busd`, `k2foc-fw`, `k2mcu-fw` | Tier 1, Tier 2, Tier 4 |
| **`REQ-SAFE-001`** | Hardware thermal & MCU safety | Real ADC shutdown, `INITIAL_PINS`, `500 ms` `IWDG`, step-jump `M112` | **Live-verified on `k2mcu-fw` (`F008`)** | **Verified** | `k2mcu-fw`, `k2klippy` | Tier 2, Tier 4 |
| **`REQ-SAFE-002`** | FOC safety, RO factory cal & recovery | `<= 35 µs` `PB5`, `0` flash writes, `0x5E` blocked, `45 s` DFU, `PE12` kill | **Live-verified on all 5 axes (`99.1%` cov)** | **Verified** | `k2foc-fw`, `k2busd` | Tier 2, Tier 4 |
| **`REQ-SAFE-003`** | Brick-proof A/B OS & U-Boot safety | Inactive slot only, MD5 readback, unquoted `boot_normal` | **Live-verified USB OTA & `deploy-os`** | **Verified** | `nix/`, `os/init` | Tier 1, Tier 3, Tier 4 |
| **`REQ-PWR-001`** | Deep idle power & thermal scaling | `480 MHz @ 0.90 V`, `12 MHz HSE` FOC, `0%` cam CPU, `wlan0` PS, coalesced timers | **`-12.5 °C` FOC rise, `wlan0` PS + timer coalescing landed** (`clk_ignore_unused` kept for `simple-framebuffer`) | **Phase 2 Done** | `k2foc-fw`, `k2klippy`, `k2cam`, `k2screen` | Tier 2, Tier 4 |
| **`REQ-PORT-001`** | Multi-model parity & modular crate hygiene | `F008`/`F021`/`F012` full stack, multi-CFS, `PLR`, `>= 78.5%` cov | **`80.63%` Rust / `45.52%` Py cov**; `tools/check_sysml.py` active; `F021`/`F012` `k2mcu-fw`, `PLR` & monolith split open | **In Progress (`INIT-08`)** | Workspace (`17` crates) | Tier 1–4 |

---

## 4. SysML View 2 — Parametric Multi-Physics Error Budgets (`par`)

To build the most accurate and precise 3D printer, we must stop guessing what to optimize next and instead manage **orthogonal Root-Sum-Square (RSS) error budgets** directly encoded in `K2OpenKlipper::ParametricErrorBudgets`.

### 4.1 Master XY Dimensional Trueness Budget (`100 mm` Span Across `350 × 350 mm` Bed)

$$\varepsilon_{\text{XY,RSS}} = \sqrt{e_{\text{skew}}^2 + e_{\text{shrink}}^2 + e_{\text{servo}}^2 + e_{\text{ringing}}^2 + e_{\text{blend}}^2 + e_{\text{extrusion}}^2 + e_{\text{thermal}}^2}$$

| Error Contributor | Physical Mechanism | Current Uncompensated Baseline | Target Allocation (`REQ-ACC-001`) | Primary Driver / Mitigation |
| :--- | :--- | ---: | ---: | :--- |
| **Frame XY Orthogonality Skew ($e_{\text{skew}}$)** | CoreXY belt/gantry non-squareness ($\theta_{xy} \neq 90^\circ$) | `40–100 µm` | **`<= 10.0 µm`** | `INIT-01`: `NOZZLE_CAM_METROLOGY_CAL` (`k2vision` + `k2fast` affine) |
| **Material Thermal Shrinkage ($e_{\text{shrink}}$)** | Spool-specific PLA (`0.2%`) to ABS/ASA (`0.8%`) contraction | `80–200 µm` | **`<= 15.0 µm`** | `INIT-01`: Per-slot `(scale_x, scale_y)` + `hole_offset_mm` |
| **CoreXY Servo Dynamic Tracking ($e_{\text{servo}}$)** | Closed-loop shaft following error & A/B lag mismatch | **`2.7 µm`** *(Solved)* | **`<= 3.0 µm`** | **Completed:** `k2foc-fw` + `FOC_SERVO_AUTOTUNE` (`2.36 / 2.70 µm`) |
| **Spatial Gantry Ringing & Yaw ($e_{\text{ringing}}$)** | Corner frequency shift (`6–14 Hz`) + off-center X↔Y twist | `25–50 µm` | **`<= 10.0 µm`** | `INIT-02`: 2D constant-group-delay spatial `MZV` + cross-axis cancel |
| **Polyline Chord / Corner Deviation ($e_{\text{blend}}$)** | $G^0$ SCV kinks & tessellated arc chatter | `20–40 µm` | **`<= 15.0 µm`** | `INIT-03`: Tolerance-bounded $G^2$ quintic/clothoid blending |
| **Extrusion Bead Width & Corner PA ($e_{\text{extrusion}}$)** | Melt lag, viscoelastic ooze, flow droop, spool diameter drift | `20–30 µm` | **`<= 15.0 µm`** | **Done (`SyncedVe` + `SMART_PRIME_CAL`)** + `INIT-01` EMA + `INIT-07` trim |
| **Chamber Thermo-Mechanical Drift ($e_{\text{thermal}}$)** | Gantry beam & pulley center expansion (`20 → 60 °C`) | `25–60 µm` | **`<= 12.0 µm`** | `INIT-04`: Chamber-temperature XY kinematic expansion model |
| **Total XY RSS Error ($\varepsilon_{\text{XY,RSS}}$)** | **Combined printed part accuracy** | **`~105–240 µm`** | **`<= 33.4 µm` (Budget `<= 35 µm`)** | **~5–7× macroscopic accuracy gain** |

> **Engineering Takeaway from the Parametric Budget:** Spending effort to push FOC servo RMS tracking from `2.4 µm` down to `1.0 µm` improves total XY RSS by `< 0.1 µm`, whereas delivering **`INIT-01` (Optical CMM Skew/Shrinkage/Bore)** collapses total XY error by **`> 120 µm`** immediately! Conversely, once `INIT-01..04` land, **`INIT-06` (FOC Cogging/GT2 VFA)** becomes the next dominant visible surface-finish factor.

### 4.2 Master Z-Axis & First-Layer Height Accuracy Budget

$$\varepsilon_{\text{Z,RSS}} = \sqrt{e_{\text{probe}}^2 + e_{\text{tilt}}^2 + e_{\text{mesh}}^2 + e_{\text{nozzleT}}^2 + e_{\text{bedSoak}}^2}$$

| Error Contributor | Current Baseline | Target Allocation (`REQ-ACC-003`) | Primary Driver / Mitigation |
| :--- | ---: | ---: | :--- |
| **CS1237 Load-Cell Repeatability ($e_{\text{probe}}$)** | **`1.0–2.3 µm`** *(Solved)* | **`<= 2.5 µm`** | **Completed:** `k2mcu-fw` `PA15 → PC7` HW edge + `PRTOUCH_SCRUB` |
| **Dual-Z Leadscrew Tilt Residual ($e_{\text{tilt}}$)** | `5–10 µm` | **`<= 5.0 µm`** | **Completed:** `KZ_ALIGN_BOTTOM` + cumulative `hark_z_tilt.json` |
| **Bed Mesh Interpolation Error ($e_{\text{mesh}}$)** | `8–15 µm` | **`<= 8.0 µm`** | **Completed:** Adaptive bicubic/Lagrange mesh + `K2MeshGuard` |
| **Hot-Nozzle Thermal Elongation ($e_{\text{nozzleT}}$)** | `8–15 µm` | **`<= 6.0 µm`** | **Done** (`hot_z_quad`) + `INIT-01` Zone-A optical `Z_ADJUST` + `INIT-04` |
| **Bed Heat-Soak Warp & Chamber Z Growth ($e_{\text{bedSoak}}$)** | **`~42 µm` cold** | **`<= 8.0 µm`** | `INIT-04`: Closed-loop thermal-equilibrium soak gate + `ΔZ(T_ch)` |
| **Total Z First-Layer RSS ($\varepsilon_{\text{Z,RSS}}$)** | **`~45 µm` cold / `~18 µm` warm** | **`<= 14.0 µm` (Budget `<= 15 µm`)** | Consistent first-layer squish across PLA through `60 °C` ABS/ASA |

### 4.3 Multi-Rate Nested Control Loops & Cross-Domain Physics Invariants

```mermaid
flowchart LR
    subgraph L4["Outer Learning & Metrology Loop (Per-Print / Pre-Print)"]
        CMM["k2vision 20.6 um/px CMM & POST_PRINT_SURFACE_AUDIT"]
        SLOTS["hark_cfs_slots.json & hark_metrology.json"]
        SPC["SMART_PRIME_CAL (800 Hz CS1237 + Optical Zone A/B)"]
        CMM -->|"EMA +/-1.5% & Skew/Scale"| SLOTS
        SLOTS --> SPC
    end

    subgraph L3["Supervisory Health & Thermal Loop (1-10 Hz, CPU1)"]
        EHM["ExtrusionHealthMonitor (iq_E x CS1237 2x2 Fusion)"]
        TFF["Adaptive Hotend FF (K_flow, K_fan) -> 0.297 degC RMS"]
        VOX["[P5 Ph2] 128x128 Voxel Cooling & ~0.95 s Fan Lead"]
    end

    subgraph L2["Hard Real-Time Motion & Shaper Plane (CPU1, SCHED_FIFO 50/80)"]
        FAST["k2fast: Affine + G2 Spline + 7-Seg S-Curve + 24 V Diamond"]
        CHELP["k2chelper: Spatial ShapedCoreXY (Const T_ref) + SyncedVe PA"]
        SQ["serialqueue (SCHED_FIFO 80) -> clocksync + stepcompress"]
        SPC --> FAST
        SLOTS --> CHELP
        FAST -->|"dE_X + dE_Y == dE (0 ULP)"| CHELP
        CHELP -->|"tau_E - tau_XY Sync"| SQ
        FAST -->|"Predicted Q(t)"| TFF
        FAST -->|"Upcoming M106"| VOX
    end

    subgraph L1["Bare-Metal Step-Gen MCUs (GD32F303 @ 120 MHz)"]
        MCU["mcu (k2mc_001_000): DWT StepGen, PC7 Stop, Hard ADC Shutdown"]
        NOZ["nozzle_mcu (k2nz_001_000): E StepGen, 1280 Hz CS1237, 1600 Hz LIS2DW"]
        SQ -->|"230.4k UART (0 errs)"| MCU
        SQ -->|"230.4k UART (0 errs)"| NOZ
        NOZ -->|"HW PA15 -> PC7"| MCU
    end

    subgraph L0["Bare-Metal Closed-Loop FOC Servos (5x CH32V303 @ 144 MHz)"]
        PLL["7.143 kHz Step-PLL + Pos/Spd + LESO (z3) + FWC"]
        CUR["28.571 kHz 2-Phase Park + d-q Current PI + 4-PWM SVPWM"]
        MCU -->|"Sub-us HW STEP/DIR (PB4/PB8)"| PLL
        NOZ -->|"Sub-us HW STEP/DIR (E)"| PLL
        PLL --> CUR
    end

    CUR -.->|"0x08 / 0x17 <=58 B Traces (k2busd CPU0)"| EHM
    NOZ -.->|"CS1237 Force & LIS2DW Accel"| EHM
```

Every future feature touching motion, servos, or extrusion **must satisfy these non-negotiable SysML constraints** (defined formally in `ParametricErrorBudgets`):

1. **CoreXY Symmetry (`CoreXyServoSymmetryConstraint`):** $\delta Y_{\text{parasitic}}(s) = \frac{H_A(s) - H_B(s)}{2} X_{\text{cmd}}(s)$ requires `|rms_A - rms_B| <= 0.5 µm` and `rms <= 3.0 µm`.
2. **24 V Two-Phase Voltage Ellipse (`TwoPhaseVoltageEllipseConstraint`):** $V_d^2 + V_q^2 \le (\eta V_{\text{bus}})^2$ and $i_d^2 + i_q^2 \le I_{\max}^2$ enforced identically in `k2foc-core` (`28.571 kHz`) and `k2fast` lookahead.
3. **Filament Mass Conservation (`FilamentMassConservationConstraint`):** $E_X(t) + E_Y(t) \equiv E(t)$ within `<= 1e-9 mm` (`0 ULP`) across flow droop, `G92`, retractions, and $G^2$ spline corner blends.
4. **Spatial Shaper Monotonicity (`SpatialShaperMonotonicityConstraint`):** Per-move spatial pulses $(A_k, t_k)$ at $(x, y)$ must maintain a fixed global centroid delay $\sum A_k t_k \equiv T_{\text{ref}}$ across the entire bed, and cross-axis cancellation pulses must satisfy $\sum C_k \equiv 0$.
5. **Optical Metrology Clamping & Bypass (`MetrologyTransformSafetyConstraint`):** `scale_x, scale_y ∈ [0.985, 1.020]`, `|xy_skew_rad| <= 0.015 rad`, strictly bypassed during homing, `KZ_ALIGN`, `NOZZLE_WIPE`, and `CFS` chute/cutter coordinates.
6. **Hard-RT & Wire Ceilings (`RealTimeComputeAndBusConstraint`):** `CPU1 <= 15%`, `0` `CPU1` JSON allocations, FOC ISR `<= 30%` of `35 µs` (`< 10.5 µs`; measured `< 6 µs`), `/dev/ttyS5` TX `<= 96 B`, `transparent_send` / `0x17` chunks `<= 60 B`.

---

## 5. SysML View 3 — Physical & Software Block Architecture (`bdd` & `ibd`)

### 5.1 Physical Compute Topology & Sensor/Actuator Boundaries (`bdd`)

```mermaid
flowchart TB
    subgraph HOST["Allwinner T113-i Host SoC (Dual Cortex-A7 480-1200 MHz, 512 MiB DDR3L, 32 GiB A/B eMMC)"]
        CPU0["CPU0 Control Plane (irqaffinity=0)\nk2init | k2raker | k2busd (FIFO 40) | k2screen | k2cam | k2gcode"]
        CPU1["CPU1 Isolated RT Motion (rcu_nocbs=1, mlockall)\nk2klippy (FIFO 50) + k2fast + k2chelper (FIFO 80) + k2prtouch + k2pa + k2vision"]
        CPU1 -->|"Wait-Free ArcSwap (0 CPU1 JSON/IPC)"| CPU0
    end

    subgraph STEPGEN["120 MHz ARM Cortex-M4F Step-Gen MCUs (Pure-Rust k2mcu-fw)"]
        MAIN["mcu: GD32F303RET6 (512K/64K)\nCRC-16/XMODEM | >=3000 moves\nBed AC SSR, Chamber PTC, z_align, PC7"]
        NOZ["nozzle_mcu: GD32F303CBT6 (128K/32K)\nCRC-16/BUYPASS | >=1024 moves\nHotend, 1280 Hz CS1237, 1600 Hz LIS2DW, USART3"]
        NOZ -->|"PA15 -> !PC7 HW Stop"| MAIN
    end

    subgraph SERVOS["144 MHz WCH CH32V303CBT6 RV32IMACF FOC Servos (Pure-Rust k2foc-fw)"]
        FOC_XY["X (0x81) & Y (0x82): 023 NEMA17\n50 mOhm | 4.0 A / 5.5 A FWC | 15-bit MT6826S"]
        FOC_Z["Z (0x83) & Z1 (0x84): 023 NEMA17\n50 mOhm | Dual-Z Leadscrews | 12 MHz HSE Standby"]
        FOC_E["E (0x81 isolated): 022 Pancake\n20 mOhm | 2.5 A | FWC Off"]
    end

    subgraph PERIPH["RS485 Peripherals, Cameras & Operator UI"]
        RS_AUX["Belt Tensioners (0x21/0x22 CH32V003)\n4-Slot CFS (0x01) | Side RFID"]
        CAMS["Chamber H.264 Cam (1d6c:0103, ehci0)\nNozzle Microscope (32e6:9221, ehci1, PF2 Gate)"]
        UI["Goodix 480x800 LCD (PWM5) + Hark Mainsail (:80/:7126)"]
    end

    CPU1 <-->|"/dev/ttyS2 230.4k (IRQ->CPU1)"| MAIN
    CPU1 <-->|"/dev/ttyS3 230.4k (IRQ->CPU1)"| NOZ
    CPU0 <-->|"/dev/ttyS5 230.4k RS485 (<=96 B)"| FOC_XY
    CPU0 <-->|"/dev/ttyS5 230.4k RS485"| FOC_Z
    CPU0 <-->|"/dev/ttyS5 230.4k RS485"| RS_AUX
    MAIN -->|"HW STEP/DIR + ~EN (PA9) + PB3 Stall"| FOC_XY
    MAIN -->|"HW STEP/DIR + ~EN (PA9) + PB3 Stall"| FOC_Z
    NOZ -->|"HW STEP/DIR + USART3 <=60 B Bridge"| FOC_E
    CPU0 <-->|"V4L2 / PF2 / /run/k2raker-ui.sock"| CAMS
    CPU0 <--> UI
```

### 5.2 Complete 17-Crate Software Allocation & Interface Ownership Matrix

All 17 workspace crates in [`Cargo.toml`](../Cargo.toml) (`~205 kLOC`) map strictly to physical nodes and interface contracts:

| Crate | Target / Binary | Allocated Node | LOC | Line Cov | Architectural Responsibility & Boundary Rule |
| :--- | :--- | :--- | ---: | ---: | :--- |
| **`k2bin`** | ARMv7 musl static | T113-i (`CPU0`/`CPU1`) | 1,584 | 74.3% | Single-inode multi-call dispatcher + `k2host` unified runner (`ArcSwap` wiring) |
| **`k2init`** | ARMv7 (`k2bin`) | T113-i `CPU0` (`PID 1`) | 2,044 | **86.9%** | Pure-Rust `s6-svscan`/`s6-svc`/`s6-svstat`/`systemctl` (`0.00 forks/s`) |
| **`k2klippy`** | ARMv7 (`k2host`) | T113-i `CPU1` (`FIFO 50`) | **72,473** | 74.4% | **Orchestrator:** config, Jinja2 AST, `virtual_sdcard` `O(1)`, heaters/FF, drivers, health monitors *(keep thin for new algorithms!)* |
| **`k2fast`** | Linked in `k2klippy` | T113-i `CPU1` | 8,419 | **89.0%** | **Pure Trajectory Math:** `4,096+` S-curve lookahead, arcs, `24 V` CoreXY diamond, Z taper, future affine CMM & $G^2$ splines |
| **`k2chelper`** | Linked (`#![no_std]`) | T113-i `CPU1` (`FIFO 80`) | 13,314 | **89.9%** | **Pure Kinematics & Wire RT:** `TrapQ`, `SyncedVe` PA, `stepcompress`, `clocksync`, `serialqueue` (`FIFO 80`), future spatial shaper |
| **`k2prtouch`** | Linked in `k2klippy` | T113-i `CPU1` | 1,138 | **99.5%** | NEON `CS1237` delta-zip decoder, IIR/triplet filter, 9-rule contact detector, `1600 Hz` `LIS2DW` unpacker |
| **`k2pa`** | Linked + CLI | T113-i `CPU1` / `CPU0` | 6,388 | **83.6%** | `800 Hz` `SMART_PRIME_CAL` Carreau/Maxwell rheology solver + radix-2 FFT Welch PSD input-shaper solver |
| **`k2vision`** | Linked + CLI | T113-i `CPU1` / `CPU0` | 7,538 | **81.1%** | `20.6 µm/px` pure-Rust CV (`PF2` RAII guard, octagonal opening, Flow/PA/Audit, future CMM metrology) |
| **`k2busd`** | ARMv7 (`k2host`) | T113-i `CPU0` (`FIFO 40`) | 11,040 | **86.4%** | Single-owner `/dev/ttyS5` RS485 arbiter (`<= 96 B` guard, `6 ms` settle), `0x17` traces, `ch32`/`gd32` DFU |
| **`k2raker`** | ARMv7 (`k2host`) | T113-i `CPU0` | 31,207 | 74.5% | Moonraker `API 1.4.0` + `.gz` `sendfile(2)` Hark Mainsail (`:80/:4409/:4408/:7126`) + `/run/k2raker-ui.sock` |
| **`k2gcode`** | Linked in `k2raker` | T113-i `CPU0` | 5,201 | 74.2% | Constant-memory streaming `EXCLUDE_OBJECT` preprocessor, slicer metadata & thumbnail extractor |
| **`k2screen`** | ARMv7 (`k2bin`) | T113-i `CPU0` (`nice 10`) | 21,041 | **90.3%** | Direct ARGB8888 `/dev/fb0` touchscreen appliance UI + `k2splash` + `PWM5` dimming + Goodix touch |
| **`k2cam`** | ARMv7 (`k2bin`) | T113-i `CPU0` (`nice 10`) | 2,021 | **84.5%** | Zero-copy V4L2 `mmap` H.264 → WebRTC WHEP (`236 KiB` `RssAnon`, auto-closes `10 s` idle) |
| **`k2foc-core`** | `#![no_std]` lib | Host + SIL + `CH32V303` | 3,843 | **98.6%** | Shared 2-phase FOC math, `144 MHz` step-PLL, `LESO`, `FWC`, `24 V` ellipse, `28.571 kHz` PMSM plant twin |
| **`k2foc-fw`** | `rv32imafc` ELF | 5× `CH32V303CBT6` | 8,428 | **99.3%** | Bare-metal FOC firmware (`<= 35 µs` `PB5` cutoff, `256 B` DMA, RO cal, `0x17` trace, `12 MHz HSE` standby, `45 s` deadman) |
| **`k2mcu-core`** | `#![no_std]` lib | Host + SIL + `GD32F303` | 8,151 | **95.0%** | Shared Klipper MCU protocol, `DWT` timer wheel, stepper, hard-shutdown ADC, `CS1237` `prtouch`, `z_align`, `transparent_send` |
| **`k2mcu-fw`** | `thumbv7em` ELF | `mcu` & `nozzle_mcu` | 1,172 | *(emu)* | Bare-metal `GD32F303` firmware (`k2mc_001_000` XMODEM & `k2nz_001_000` BUYPASS, `<= 96 KiB` zero-wait Bank 0; verified via `gd32f303_emu_dfu`) |

---

## 6. SysML View 4 — Behavioral Architecture (`stm` & `seq`)

### 6.1 Unified Operating Mode, Power Scaling & Fail-Closed Safety State Machine (`stm`)

```mermaid
stateDiagram-v2
    [*] --> ColdBoot
    ColdBoot --> Ready : BootReady (<10 s, INITIAL_PINS + FOC Wake 0x0E)
    Ready --> Preparing : StartPrint (Single Heat Cycle)
    Preparing --> Printing : PrepComplete (SMART_HOME_Z + Mesh + SMART_PRIME_CAL)
    Printing --> Paused : Pause / Runout / Clog / Tangle
    Paused --> Printing : Resume (CFS Refill / Operator Clear)
    Printing --> PostPrintAudit : PrintCompleted
    PostPrintAudit --> Ready : AuditSaved (20.6 um/px + EMA Slot Update)
    Ready --> IdleStandby : IdleTimeout600s / POWER_SAVE
    IdleStandby --> Ready : GcodeOrTouchWake (480->1200 MHz, 12->144 MHz FOC)
    IdleStandby --> DeepSleep : OptInDeepSleep (PE12 Cuts 24 V Rail)
    DeepSleep --> ColdBoot : FirmwareRestart + MotorInit
    Preparing --> FaultShutdown : HardFault / M112 / ADC OutOfRange
    Printing --> FaultShutdown : HardFault / ThermistorJump / FocError
    FaultShutdown --> ColdBoot : FirmwareRestart (After Safe Inspection)
```

### 6.2 Closed-Loop Sensor-Fused Print & Print-to-Print Learning Pipeline (`seq`)

```mermaid
sequenceDiagram
    participant Host as k2klippy / k2fast / k2chelper (CPU1)
    participant MCU as k2mcu-fw (mcu + nozzle_mcu)
    participant FOC as k2foc-fw (5x CH32V303)
    participant Vis as k2vision (20.6 um/px Microscope)
    participant Store as hark_cfs_slots & metrology.json

    Host->>Store: Load slot priors (PA, Carreau n, VE, scale_x/y, xy_skew)
    Host->>MCU: Heat Bed + Nozzle 140 degC; SMART_HOME_Z (PA15->PC7 tap)
    MCU-->>Host: Contact Z (<1 um warm repeat) + Adaptive Mesh (incl. Tower)
    Host->>MCU: Stage 1 SMART_PRIME_CAL (9-seg chute staircase, 0 mm extra waste)
    MCU-->>Host: 800 Hz CS1237 raw stream (14k+ samples)
    Host->>Host: k2pa solves Carreau n, max_flow, moisture pops, 2-state VE
    Host->>Vis: Pre-warm PF2 during 5 s snap-off fan (0 s added wait)
    Host->>Vis: Stage 2 capture Zone A (Flow+Z) & Zone B (PA+Droop)
    Vis-->>Host: Optical flow_ratio, Z_ADJUST, PA k0, droop beta
    Host->>Host: Anti-ooze re-prime -> Execute print (S-curve + SyncedVe + Thermal FF)
    loop Active Print (1-10 Hz Supervision over 28.571 kHz FOC)
        FOC-->>Host: 0x08 iq_E, z3_E, Vbus, temps (via k2busd CPU0)
        MCU-->>Host: 800 Hz CS1237 melt force + 10 Hz thermistor
        Host->>Host: ExtrusionHealthMonitor 2x2 fault fusion & adaptive FF
    end
    Host->>Vis: END_PRINT POST_PRINT_SURFACE_AUDIT (Z_top + 12.0 mm)
    Vis-->>Host: Top-skin track fusion, inter-line gap, ridge roughness
    Host->>Store: Confidence-gated EMA (+/-1.5%) slot refinement
```

### 6.3 2×2 Dual-Sensor Extrusion Health & Safety Matrix

| Extruder FOC Torque (`iq_E` / `z3_E`) | `800 Hz` `CS1237` Nozzle Force (`F_nozzle`) | Physical Diagnosis | Automated System Response |
| :--- | :--- | :--- | :--- |
| **Nominal** ($\propto Q^n$) | **Nominal** ($\propto Q^n$) | Healthy shear-thinning melt | Log `PRINT_MODEL_REPORT`; future `INIT-07` micro-trim |
| **High (`> 1.45×`)** | **Low / Dropping (`< 0.65×`)** | Upstream spool snag / CFS PTFE drag | Pause & alert upstream feed path (avoids false clog blame) |
| **High (`> 1.45×`)** | **High (`> 1.45×`)** | Downstream partial clog / cold melt / Z-too-low | Auto-derate volumetric flow or pause before gear grind |
| **Sudden Drop + `|θ_err|` skip** | **Sudden Drop** | Hobbed-gear filament strip / grind | Immediate `PAUSE` before printing air layers |

---

## 7. SysML View 5 — Four-Tier Verification & Validation Pyramid (`ver`)

Every requirement in [`k2_openklipper.sysml`](sysml/k2_openklipper.sysml) binds to one or more concrete verification tiers so regressions are caught in milliseconds before touching real motors or heaters:

| Tier | Verification Gate | Tool / Command | Requirements Verified | Current Measured Bar |
| :---: | :--- | :--- | :--- | :--- |
| **Tier 1** | **Rust Workspace Unit Tests & Coverage Ratchet** | `cargo test`, `python3 tools/coverage.py --check`, `python3 tools/check_sysml.py` | `REQ-RHEO-001..003`, `REQ-RT-003`, `REQ-PORT-001`, pure math & SysML parity | **`534` passed, `0` failed, `1` ignored** (`58` suites), **`80.63%`** Rust cov, **`45.52%`** Py cov (`122` tests) |
| **Tier 2** | **Continuous-Physics SIL & Bare-Metal Silicon Emulators** | `k2foc-core` `plant_sil.rs`, `ch32v303_emu_dfu`, `gd32f303_emu_dfu` | `REQ-SAFE-001`, `REQ-SAFE-002`, `REQ-PWR-001`, `REQ-DYN-002` | `28.571 kHz` 2-phase PMSM plant twin; full RV32IMFC & Cortex-M4F boot/DFU/BRR/CRC verification |
| **Tier 3** | **Full-System ARMv7 Linux `6.18.64` QEMU OS Suite** | `nix run '.?submodules=1#qemu-test'` | `REQ-RT-001`, `REQ-RT-002`, `REQ-SAFE-003` | `16/16` live checks on real `~13.2 MiB` SquashFS + kernel (`k2init` crash recovery, `CPU1` pinning, Mainsail, `k2screen`, `fw_setenv`) |
| **Tier 4** | **Live Hardware Metrology, Commissioning & Endurance** | `MOTOR-FOC-COMMISSIONING.md`, 150-layer Benchy, `100 mm` CMM coupon + micrometer | `REQ-ACC-001..004`, `REQ-PREC-001..003`, `REQ-THERM-001..002`, `REQ-PORT-001` | `F008` K2 Plus live-verified (`0.297 °C`, `2.36 µm`, `800 mm/s`, `0` bus errors); `F021`/`F012` `k2mcu-fw`, `60 °C` soak & `PLR` AC-pull open |

---

## 8. Steering Future Functionality: Prioritized Trade Study & Engineering Governance

### 8.1 Error-Budget-Driven Roadmap Priority (`TRADE-ROADMAP`)

Ordered strictly by **quantitative accuracy/precision gain per unit risk**, integrating [`NEXT-PROJECTS.md`](NEXT-PROJECTS.md) with the newly identified SysML architectural gaps:

| Rank | Initiative ID | Capability | Target Reqs | Est. Error Reduction | Throughput Gain | Risk & Verification Gate |
| :---: | :--- | :--- | :--- | ---: | ---: | :--- |
| **1** | **`INIT-01`** *(Roadmap P2)* | **`20.6 µm/px` In-Situ Optical CMM Metrology & Closed-Loop Slot Learning** (`NOZZLE_CAM_METROLOGY_CAL`, affine skew/shrink/bore transform in `k2fast`, `±1.5%` EMA from `POST_PRINT_SURFACE_AUDIT`) | `REQ-ACC-001`, `REQ-ACC-002`, `REQ-RHEO-002` | **`~150 µm` XY** | `0%` *(90 s cal)* | **Low:** Tier 1 synthetic CV + affine bypass tests; Tier 4 caliper/micrometer proof |
| **2** | **`INIT-02`** *(Roadmap P3)* | **2D Constant-Group-Delay Spatial Input Shaping & Cross-Axis Modal Decoupling** (`SPATIAL_SHAPER_CALIBRATE` `< 25 s`, bed-wide `MZV` locked to constant $T_{\text{ref}}$ & `SyncedVe` PA) | `REQ-DYN-001`, `REQ-ACC-001` | **`~30 µm` corner blur/ringing** | **`+10%`** | **Low:** Tier 1 monotonicity & `0`-DC cross-axis proofs in `k2chelper` |
| **3** | **`INIT-03`** *(Roadmap P4)* | **Error-Bounded $G^2$ Quintic/Clothoid Corner Blending & Curve Reconstruction** (`<= 15 µm` outer wall chord tolerance, arc/spline chaining, full CoreXY diamond envelope) | `REQ-DYN-002`, `REQ-ACC-001` | **`~20 µm` facet/kink** | **`+18%`** | **Low:** Tier 1 `0 ULP` filament conservation & retraction/Z-hop boundary guards |
| **4** | **`INIT-04`** *(New SysML Gap)* | **Chamber Thermo-Mechanical Drift Model & Bed Equilibrium Gate** (`ΔZ(T_bed, T_ch)`, `ΔXY(T_ch)` across `20–65 °C`, replacing static soak timers with measured thermal-rate equilibrium) | `REQ-ACC-003`, `REQ-ACC-004` | **`~40 µm` Z/XY** *(heated chamber)* | **`+5%`** *(skip redundant soak)* | **Low:** Tier 1 parametric model + Tier 4 `60 °C` ASA chamber endurance |
| **5** | **`INIT-05`** *(Roadmap P5 Ph2)* | **Predictive Lookahead Part-Fan Lead (`~0.95 s`) & `128×128` 2D Voxel Thermal Observer** (`64 KiB` RAM local cooling grid synchronized with hotend `K_fan` FF) | `REQ-THERM-002`, `REQ-ACC-001` | **`~25 µm` overhang curl/droop** | **`+12%`** *(no full-layer slowdown)* | **Low:** Tier 1 `64 KiB` bound & FF synchronization; Tier 4 overhang/spire print |
| **6** | **`INIT-06`** *(New SysML Gap)* | **In-Servo FOC Cogging Harmonic Feedforward & GT2 Belt-Ripple VFA Suppression** (activate/calibrate `k2foc-core` harmonic compensation & speed-loop biquad notch using `0x17` traces + `LIS2DW` + `k2vision`) | `REQ-PREC-003`, `REQ-PREC-002` | **`~12 µm` wall VFA** | `0%` | **Medium:** Bare-metal `k2foc-fw` — gated strictly by Tier 2 `28.571 kHz` SIL + `ch32_emu` + `<= 10 µs` ISR budget |
| **7** | **`INIT-07`** *(New SysML Gap)* | **Closed-Loop Online Extrusion Flow / Viscosity Micro-Adaptation** (bounded `±5%` continuous trim driven by `CS1237 × iq_E` residual vs. Carreau baseline to cancel spool diameter & moisture drift) | `REQ-RHEO-003`, `REQ-ACC-001` | **`~15 µm` bead width** | `0%` | **Low:** Strict saturation clamp + fault-floor separation so clogs still trigger derate/pause |
| **8** | **`INIT-08`** *(Hygiene & Release Gate)* | **Modular Architecture Hygiene & Multi-Model Release Gates** (extract new algorithmic features out of `k2klippy` monolith; live-verify `k2mcu-fw` on `F021`/`F012`, multi-box CFS, AC-pull `PLR_RESUME`, and `wlan0` PS / unused boot clock gating) | `REQ-PORT-001`, `REQ-PWR-001`, `REQ-SAFE-003` | *(Enabler)* | *(Reliability & power)* | **Low:** Keeps `CPU1 <= 15%`, raises coverage ratchet, retires beta release gates |

### 8.2 Architecture Governance: Using SysML on Every Feature & PR

To keep this architecture alive rather than shelfware, apply this **5-step SysML Engineering Gate** before implementing any new capability:

1. **Requirement Trace (`REQ-*`):** State which requirement(s) in [`docs/sysml/k2_openklipper.sysml`](sysml/k2_openklipper.sysml) the PR satisfies or extends, and quantify which error-budget row (`XY`, `Z`, `Thermal`, `Surface`, `RT`, `Power`) moves.
2. **Parametric Invariant Check:** Verify the design cannot violate `ParametricErrorBudgets` (`0 ULP` filament mass, constant spatial shaper $T_{\text{ref}}$, `24 V` voltage ellipse, affine clamping/bypass, `<= 96 B` / `<= 60 B` bus limits, `<= 35 µs` `PB5` cutoff).
3. **Crate Boundary & Core Allocation Rule:**
   - Pure mathematical, vision, rheological, or control algorithms belong in **pure, host-testable crates/modules** (`k2fast`, `k2chelper`, `k2pa`, `k2vision`, `k2foc-core`, `k2mcu-core`, or dedicated new pure crates such as `k2voxel` / `k2thermo`), **never** embedded deeply inside `k2klippy/src/k2_drivers.rs` or `k2_cfs_hark.rs`.
   - Zero `serde_json` allocations, blocking disk I/O, or blocking RS485 waits may enter `CPU1` hot paths (`REQ-RT-001`).
4. **Tiered Verification Attachment:** Attach explicit Tier 1 (unit/property + coverage ratchet), Tier 2 (SIL/emulator if touching `k2foc-*` or `k2mcu-*`), Tier 3 (QEMU if touching `k2os`/`k2init`/`k2raker`), and Tier 4 (hardware evidence standard from [`PROJECT-STATUS.md`](PROJECT-STATUS.md)) proofs.
5. **Atomic Model Sync:** Update [`docs/sysml/k2_openklipper.sysml`](sysml/k2_openklipper.sysml) and this document in the same PR whenever a requirement transitions (`Planned → Verified`), a measured KPI changes, or a new crate/interface/hardware variant is added. *(Optional next step: wire a lightweight CI check in `tools/` to validate `REQ-*` IDs and crate inventory parity between `Cargo.toml` and `k2_openklipper.sysml`.)*

---

## 9. Baseline Requirement Audit Findings (Pre-Remediation Snapshot)

Auditing the live codebase and shipped configs against all 22 requirements in [`docs/sysml/k2_openklipper.sysml`](sysml/k2_openklipper.sysml) identified **7 active violations** (distinct from planned roadmap features `INIT-01..08`) and **3 safety layers passing cleanly**.

### 9.1 Active Violations Found

| # | Violated Req | Baseline Finding (Pre-Remediation) | Remediation Status |
| :---: | :--- | :--- | :--- |
| **1** | **`REQ-RT-001`** | `HarkPlr` (`enabled: true` by default) called `host.bed_mesh_state()` every `0.5 s` and ran `serde_json` + blocking eMMC `fsync` directly on `CPU1` during active prints; when `cfs_fitted == true`, `periodic_suite_tick()` also rebuilt cached suite status JSON on `CPU1` every `0.5–1.0 s`. | **Fixed:** Offloaded PLR JSON/fsync to `CPU0` `PlrAsyncWriter` (`k2-plr-io`), cached session file metadata & bed mesh once per print, and gated `refresh_cached_suite_statuses()` on `cfs_status_revision`. |
| **2** | **`REQ-PREC-002`** | `config/mainline_stage2_k2plus.cfg` and `tools/k2plus/make_k2plus_cfg.py` shipped stock asymmetric `x_controller_pos_loop_pid_param_kp: 100` vs. `Y Kp = 300`. | **Fixed:** Defaulted K2 Plus config to matched symmetric `x_controller_pos_loop_pid_param_kp: 250` and `y_controller_pos_loop_pid_param_kp: 250` (regenerated via `make_k2plus_cfg.py`). |
| **3** | **`REQ-SAFE-001`** | `[verify_heater chamber_heater]` set `check_gain_time: 345600` (4 days) while `HarkChamber::supervise()` lacked a stuck-cold/detached thermistor runaway watchdog; all thermistors defaulted to `min_temp: -30`. | **Fixed:** Added `heating_gain_time: 600` / `heating_gain: 1.0` watchdog in `HarkChamber::supervise()` + config defaults, and tightened `min_temp: 0` across all heaters/sensors in both configs. |
| **4** | **`REQ-DYN-002` / `REQ-RHEO-001`** | `foc_envelope_enable` defaulted to `false` and `[extruder] time_offset` defaulted to `0.0` (absent from shipped K2 Plus configs). | **Fixed:** Enabled `foc_envelope_enable: true` (`vbus: 24.5`, `mass_kg: 0.65`, `orth_boost: 1.0`, `headroom: 0.76`) and `time_offset: 0.00175` in K2 Plus defaults. |
| **5** | **`REQ-PREC-001`** | Shipped `[prtouch_mainline]` defaults used single-tap `home_samples: 1`, `home_samples_tolerance: 0.10`, and `probe_tap_tolerance: 0.10`. | **Fixed:** Upgraded both configs to `home_samples: 3`, `home_samples_tolerance: 0.010`, `home_max_touches: 10`, `home_allowed_noisy: 3`, and `probe_tap_tolerance: 0.025`. |
| **6** | **`REQ-PWR-001`** | `wlan0` (`BCM43456`) stayed at `Power save: off` during standby; `k2host` woke `~332` `arch_timer` IRQs/s idle; `clk_ignore_unused` remained in `sun8i-t113i-creality-k2plus.dts` bootargs. | **Partially Fixed:** Added `set_wifi_power_save()` (`CPU0` `iw dev wlan0 set power_save on\|off` on idle/wake) and deep-idle reactor timer coalescing (`0.5 s` / `5.0 s`). **`clk_ignore_unused` intentionally retained** until `sun4i-drm` migration because `simple-framebuffer` depends on U-Boot's live display clocks. |
| **7** | **`REQ-PORT-001`** | `k2mcu-core` / `k2mcu-fw` absent from `tests/coverage-baseline.json`; low `k2cam` (`59.14%`), `k2init` (`59.48%`), and `k2prtouch` (`63.37%`) coverage; `wait_e_calibration_reply()` bypassed `validate_motor_tx_safety()`; stale `README.md`/`docs/README.md`; `k2klippy` monolith (`72.5 kLOC`). | **Fixed (monolith deferred):** Added `k2mcu-core` (`94.98%`) to baseline (`k2mcu-fw` emulator-verified), raised `k2prtouch` → `99.53%`, `k2init` → `86.88%`, `k2cam` → `84.48%` (`80.63%` Rust / `45.52%` Py total), guarded `wait_e_calibration_reply()`, synced docs, and added `tools/check_sysml.py` + `tests/test_sysml_model.py`. **`k2klippy` monolith split deferred to a separate PR.** |

### 9.2 Safety Layers Verified Clean

- **`k2mcu-fw` (`REQ-SAFE-001`):** Enforces real `ShutdownReason::AdcOutOfRange` (never Creality `fakeshutdown`), deterministic `INITIAL_PINS` (including `PB6 = LOW` part-fan gate) before `IWDG`/`USART2`, and structurally rejects `config_transparent` on `mcu` to protect `PB10`/`PB11`.
- **`k2foc-fw` (`REQ-SAFE-002`):** Enforces `<= 35 µs` `PB5 ~EN` ISR cutoff, blocks `0x07`, `0x5E`, `0x6E`, `0xCC`, and calibration IDs (`0x09`/`0x0A`/`0x19`), gates enable on startup shunt/resistance probe (`50 mΩ` vs. `20 mΩ`), and arms the `45 s` comms-deadman auto-DFU fallback.
- **`k2busd` (`REQ-RT-003`):** Enforces `<= 96 B` motor TX frames, blocks `0x07`/`0x5E`/`0x6E`/`0xCC`/`0x09`/`0x0A`/`0x19`, enforces the `6 ms` settle after `>= 100 B` replies, and enforces the `8 ms` turnaround gap for `0x21`/`0x22` belt tensioners.
