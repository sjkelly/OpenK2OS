# Pure-Rust FOC Servo Firmware & `k2klippy` Kinematics Co-Design Architecture

Architectural blueprint for re-implementing the Creality K2 / K2 Plus closed-loop stepper-servo firmware (`CH32V303CBT6`) in `#![no_std]` Rust (`k2foc-core` / `k2foc-fw`) and tightly coupling motor-level Field-Oriented Control (FOC) physics, disturbance observers, and `24 V` voltage-ellipse limits directly into `K2-OpenKlipper`'s real-time host kinematics (`k2fast`, `k2chelper`, `k2klippy`, `k2pa`, and `k2busd`).

- **Companion Hardware Datasheet:** [MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md) (`CH32V303CBT6` pinout, `50 mΩ` vs. `20 mΩ` shunt split, `MT6826S`/`MT6835` SPI protocol, flash & bootloader layout)
- **Companion Wire Protocol & Autotuner Reference:** [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md) (`0xF7` CRC-8 framing, 19 opcodes, 19 `0x08` telemetry channels, multi-drop `DMA1_Channel3` guardrails, `MOTOR_TELEMETRY`, and `FOC_SERVO_AUTOTUNE`)
- **Companion Hardware Commissioning Runbook:** [MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md) (6-stage progressive commissioning & no-bench in-printer de-risking plan: read-only calibration archive, 5-minute `zazen` soak, `>= 98%`-coverage MMIO+physics SIL & `RV32IMAFC` ELF gate, two-phase passive `PB5 = HIGH` `0x0B 0x00` DFU rollback proof → `<= 4.5 V` probation-clamped unloaded extruder trial, atomic CoreXY rollout, and `PE12` `GPIO 140` / `0x0B` rollback)

---

## 1. Why `#![no_std]` Rust on the Motor MCU Is De-Risked

Reverse-engineering the `C30` backpack hardware ([MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md)) eliminates the four classic failure modes of custom motor-drive firmware:

1. **First-Class Rust Target & Single-Cycle `f32` FPU (`QingKe V4F` @ `144 MHz`):**
   - The `CH32V303CBT6` (`128 KiB` zero-wait Flash / `20 KiB` zero-wait SRAM configuration at `sp = 0x2000_5000`) compiles natively on upstream Rust's `riscv32imafc-unknown-none-elf` target.
   - Non-nested deterministic ISR execution (`intsyscr = 0x00`) with full `RV32F` caller-saved FPU context preservation and single-precision hardware floating point (`fmul.s`, `fmadd.s`) allows the entire `28.571 kHz` (`35 µs`) inner current loop (SPI1 + dual-ADC scaling, 2-phase Park transform, decoupled PI + feedforward + deadtime compensation, inverse Park, and unipolar slow-decay 4-PWM duty update) to execute in **`< 6 µs` in native `f32`**, avoiding fragile fixed-point Q-format overflow paths.
2. **Zero Shoot-Through MOSFET Explosion Surface:**
   - `TIM1` (`ARR = 2520`, Center-Aligned Mode 1) drives **4 single-ended logic PWM inputs** (`PA8..PA11`, `TIM1_CH1..CH4`) into integrated dual H-bridge pre-drivers with internal deadtime/shoot-through protection and a master hardware gate-driver enable pin (`PB9`), rather than 8 raw complementary high/low MOSFET gates (`CHx`/`CHxN`). A timer bug cannot short a high-side and low-side FET across the `24 V` rail, and pulling `PB9` low immediately coasts the power stage.
3. **Zero Re-Calibration Required Across Firmware Flashes:**
   - **Sensor-side harmonic linearization:** Factory command `0x03` (`encoder_calibrate_official`) burns the 128-point magnetic eccentricity/non-linearity lookup table permanently into the **MagnTek `MT6826S`/`MT6835` encoder IC's own non-volatile EEPROM** (`0xC0`). Raw `SPI1` burst reads (`[0x30, 0x03, 0x00, 0x00] >> 1`) already return hardware-linearized `15-bit` (`0..32,767` counts/rev = **`1.2207 µm`** linear resolution on a `40 mm/rev` 20T GT2 pulley) mechanical angles.
   - **Isolated factory calibration flash page:** Per-motor `elec_offset` (`0x09`), `phase_order_invert` (`0x0a`), `elec_offset_err_deg` (`0x19`), and `8-byte` `dev_uuid` reside in an isolated `1 KiB` page at `0x0802_2C00` (`key = 0x024B`) outside the `127 KiB` application region (`0x0800_3000 .. 0x0802_2BFF`). Open-source Rust firmware reads `0x0802_2C00` **read-only** at boot and immediately runs with factory phase alignment.
4. **Instant RS485 Rollback & Unlocked 2-Wire SDI Debug:**
   - The `12 KiB` factory bootloader at `0x0800_0000` checks only the `+0x200` ASCII build tag and `+0x20C` `CRC-16/BUYPASS` checksum (`poly=0x8005`, `init=0x0000`, `[+0x20C..+0x212)` zeroed; no cryptographic signature lock), and `PA13`/`PA14` (`SWDIO`/`SWCLK` 2-wire WCH-LinkE SDI) remain active in stock firmware—guaranteeing reversible A/B rollback to stock `mot2_002_081` at any time.

> [!IMPORTANT]
> **Typed Board Profile Invariant (`50 mΩ` vs. `20 mΩ`):** `k2foc-core` parameterizes board variants explicitly (`BoardVariant::Nema17Axis023` with `R_shunt = 0.05 Ω` = `1.00 V/A`, `R = 0.78 Ω`, `L = 1.40 mH`, `K_e = 0.098676 V·s/rad`, `I_cont = 4.0 A`, `FWC` up to `5.5 A` vs. `BoardVariant::ExtruderPancake022` with `R_shunt = 0.02 Ω` = `0.40 V/A`, `R = 2.00 Ω`, `L = 1.20 mH`, `K_e = 0.0463 V·s/rad`, `I_cont = 2.5 A`, `FWC` disabled) and cross-checks startup $u_d / i_d$ phase resistance before enabling closed-loop torque so a `2.5×` shunt mismatch can never occur.

---

## 2. Physical Bus Topology: Cooperating Dual-Path Architecture

Examining the full K2 Plus hardware topology ([HARDWARE-AND-OS.md](../platform/HARDWARE-AND-OS.md)) reveals why replacing `STEP`/`DIR` with pure RS485 PVT trajectory streaming would **degrade** multi-axis synchronization, and why a **cooperating dual-path design** is strictly superior:

- **Shared RS485 Bandwidth & Turnaround Constraints:**
  - `/dev/ttyS5` (`k2busd`) is a shared half-duplex bus carrying 4 axis servos (`0x81..0x84`), 2 `CH32V003` strain-gauge belt tensioners (`0x21`/`0x22`), the side RFID reader (`0x11`), and optionally the 4-slot `CFS` (`0x01`/`0xFE`). On open-source nodes without a stock CFS, K2-OpenKlipper dynamically promotes `/dev/ttyS5` from `230,400` to exact **`1,250,000 bps` (`712 fps`)** and drops legacy sleeps, while preserving `230,400 bps` compatibility whenever a stock CFS is attached.
  - Extruder servo `E` (`0x81`/`0x85`) does not sit on `/dev/ttyS5` at all—it sits behind `nozzle_mcu` (`GD32F303CBT6` over `/dev/ttyS3`) via Klipper's `64`-byte `transparent_send` command/response RPC.
- **Zero-Jitter Hardware `STEP`/`DIR` Fast Path Already Exists:**
  - Dedicated point-to-point `STEP`/`DIR` traces from the `120 MHz` `GD32F303` MCUs clock `CH32V303` `TIM3_CH1` (`PB4`, External Clock Mode 1) and `EXTI8` (`PB8`) directly in silicon—delivering sub-microsecond multi-MCU phase synchronization across `mcu` and `nozzle_mcu` (`k2chelper` `clocksync` + `stepcompress`) at **zero per-step CPU interrupt cost** on the motor MCU.

```mermaid
flowchart TB
  subgraph Host["Allwinner T113-i Dual Cortex-A7 (Unified k2host)"]
    K2FAST["k2fast (CPU1): Lookahead + CoreXY Diamond 24V Voltage-Ellipse Limiter"]
    K2CHELP["k2chelper (CPU1): ShapedCoreXY + SyncedVe PA (time_offset_s = tau_E - tau_XY)"]
    K2KLIP["k2klippy + k2pa (CPU1): FOC_SERVO_AUTOTUNE + Load-Cell / Torque Rheology Fusion"]
    K2BUSD["k2busd (CPU0): /dev/ttyS5 RS485 Arbiter (<=100B DMA Guard + 6ms Burst Settle)"]
    K2FAST --> K2CHELP --> K2KLIP
    K2KLIP <--> K2BUSD
  end

  subgraph MCUs["120 MHz GD32F303 Real-Time Step & Sensor MCUs"]
    MAIN["Mainboard MCU (/dev/ttyS2): X, Y, Z, Z1 queue_step + PB3 Stall/Fault Inputs"]
    NOZ["Nozzle MCU (/dev/ttyS3): E queue_step + 1280Hz CS1237 + 1600Hz LIS2DW + transparent_send"]
  end

  subgraph FOC["144 MHz CH32V303CBT6 Backpack Servos (k2foc-core / k2foc-fw)"]
    PLL["TIM3 + 144MHz Step-Edge alpha-beta-gamma PLL -> theta_ref, omega_ref, alpha_ref"]
    OUTER["7.143 kHz Position P + Speed PI + LESO (wp, ws, wd, z3 Disturbance Torque) + FWC"]
    INNER["28.571 kHz 2-Phase Park + Decoupled d-q Current PI + R/L/Ke Feedforward + 4-PWM SVPWM"]
    RING["SRAM Burst Ring Buffer + <=96B Chunked RS485 Telemetry & Torque-Clamped Homing"]
    PLL --> OUTER --> INNER
    OUTER --> RING
  end

  K2CHELP -->|"stepcompress"| MAIN & NOZ
  MAIN -->|"Sub-us HW STEP/DIR (PB4/PB8)"| PLL
  NOZ -->|"Sub-us HW STEP/DIR (PB4/PB8)"| PLL
  K2BUSD <-->|"Auto 1.25M / 230.4k RS485 (X,Y,Z,Z1)"| RING
  NOZ <-->|"transparent_send (E)"| RING
  RING -->|"PB3 Stall / Fault"| MAIN & NOZ
```

In this cooperating architecture:
1. **`STEP`/`DIR` (`k2chelper` → `GD32F303` → `CH32V303` `TIM3`)** remains the hard-real-time sub-microsecond position reference.
2. **`k2foc-core` on `CH32V303`** upgrades `STEP`/`DIR` reception with a `144 MHz` step-edge PLL observer to synthesize noise-free velocity and acceleration feedforward, executes `28.571 kHz` 2-phase FOC + `LESO` disturbance estimation, and captures internal high-rate telemetry in SRAM.
3. **`k2busd` + `k2klippy` + `k2fast`** close the outer supervisory loop over RS485: matching CoreXY closed-loop servo phase, feeding $\Delta\tau_{\text{servo}}$ into `Synced PA`, enforcing the `24 V` 2-phase voltage ellipse inside `k2fast` lookahead, and fusing motor `iq`/`z3` torque with the `800 Hz` HX711 load cell and `1600 Hz` LIS2DW accelerometer.

---

## 3. Six Concrete Kinematics & Control Integrations Across `K2-OpenKlipper`

### 3.1 `144 MHz` (`6.94 ns`) Step-Edge $\alpha$-$\beta$-$\gamma$ PLL Observer → Zero-Lag Feedforward (`k2foc-core` ↔ `k2chelper`)

- **Stock `mot2_002_081` limitation:** Stock firmware samples integer `TIM3->CNT` (`16×` microstepping = `3,200` counts/rev = `12.5 µm`/step) at `7.143 kHz` (`140 µs`) and differentiates it through a discrete `fhan` tracking differentiator. At low-to-moderate speeds, `12.5 µm` step quantization injects `7.143 kHz` velocity ripple unless smoothed by `fhan`—which in turn adds phase lag to `en_ffd_idiq` and `en_ffd_uduq`.
- **Rust `k2foc-core` upgrade:** Timestamping `TIM3` step edges against the `144 MHz` system clock (`6.94 ns` resolution—matching the exact `interval`/`add` schedule emitted by `k2chelper`'s `stepcompress`) inside a continuous-gain $\alpha$-$\beta$-$\gamma$ phase-locked observer reconstructs smooth $(\hat{\theta}_{\text{ref}}, \hat{\omega}_{\text{ref}}, \hat{\alpha}_{\text{ref}})$ between step edges without `fhan` smoothing delay:
  $$i_{q,\text{ff}} = \frac{J_{\text{eff}}\,\hat{\alpha}_{\text{ref}} + B_{\text{visc}}\,\hat{\omega}_{\text{ref}} + \tau_{\text{coulomb}}\,\text{sgn}(\hat{\omega}_{\text{ref}})}{K_t}, \qquad \begin{cases} u_{d,\text{ff}} = R\,i_{d,\text{ref}} - p\,\hat{\omega}_{\text{ref}}\,L\,i_{q,\text{ref}} \\ u_{q,\text{ff}} = R\,i_{q,\text{ref}} + p\,\hat{\omega}_{\text{ref}}\,L\,i_{d,\text{ref}} + K_e\,\hat{\omega}_{\text{ref}} + L\,\dfrac{di_{q,\text{ff}}}{dt} \end{cases}$$
  where $p = 50$ pole pairs and $K_t = K_e$ in SI units (`N·m/A` = `V·s/rad` for 2-phase orthogonal windings). The feedback PID/LESO loop then only rejects residual unmodeled belt/extrusion disturbances rather than fighting trajectory lag.

### 3.2 Matched CoreXY Servo Bandwidth & Closed-Loop Delay Alignment in `Synced PA` (`k2klippy` + `k2chelper`)

- **CoreXY A/B dynamic stiffness & phase symmetry:**
  - In CoreXY kinematics ($\Delta A = \Delta X - \Delta Y$ on `0x81`, $\Delta B = -(\Delta X + \Delta Y)$ on `0x82`), any mismatch between Motor A and Motor B closed-loop transfer functions $H_A(s) \neq H_B(s)$ projects directly into **orthogonal Cartesian cross-axis error** during pure X or Y acceleration:
    $$\delta Y_{\text{parasitic}}(s) = \frac{H_A(s) - H_B(s)}{2}\,X_{\text{cmd}}(s)$$
  - Stock K2 Plus `1.1.8.0` overrides `0x81` to `Kp = 100` while leaving `0x82` at `Kp = 300`, creating a `3×` dynamic tracking error mismatch (`7.76 µm` vs. `2.70 µm` RMS at `250 mm/s`, `10,000 mm/s²`). `FOC_SERVO_AUTOTUNE` (landed in Phase 1, `1ef75a7`) sweeps symmetric `(Kp, LESO wp/ws)` candidates using `10`-byte `0x08` 3-point tracking brackets + `1600 Hz` `[lis2dw_k2]` cross-axis leakage and `>120 Hz` hum scoring, locking `0x81` and `0x82` to matched closed-loop transfer functions (`2.36 µm` vs. `2.70 µm` RMS).
- **Closed-loop servo group-delay differential in `Synced PA` (`ExtruderData::time_offset_s`):**
  - `k2chelper`'s `SyncedVe` kernel ([PA-CALIBRATION.md](../guides/PA-CALIBRATION.md)) convolves directional extrusion $(E_X, E_Y)$ with the active X and Y input shapers so filament pressure arrives at the nozzle in phase with shaped XY motion. However, the heavier `022` pancake extruder servo (`Kp = 150`, geared extruder train) has a longer closed-loop transient group delay $\tau_{\text{servo},E}$ than the `Kp = 300` `023` CoreXY servos ($\tau_{\text{servo},XY}$).
  - Phase 1 added `ExtruderData::time_offset_s` (`SET_PRESSURE_ADVANCE TIME_OFFSET=...` / `[extruder] time_offset`) to `k2chelper`, shifting the `SyncedVe` evaluation clock by:
    $$\Delta\tau_{\text{servo}} = \tau_{\text{servo},E} - \tau_{\text{servo},XY} \approx +1.7\text{ ms}$$
    and expanding `gen_steps_pre_active` / `gen_steps_post_active` automatically while preserving exact $C^0$ segment continuity and `0 ULP` filament mass conservation. This same $\tau_{\text{servo}}$ model feeds upcoming 2D spatial cross-axis shaper cancellation (`Project 3` in [NEXT-PROJECTS.md](../project/NEXT-PROJECTS.md)).

### 3.3 Physics-Exact `24 V` 2-Phase Voltage-Ellipse & Field-Weakening Envelope in `k2fast` (`Project 4`)

Standard Cartesian circular acceleration limits ($\sqrt{a_x^2 + a_y^2} \le A_{\max}$) leave **`+41.4%` ($\sqrt{2}\times$)** of CoreXY motor torque unused along orthogonal `0°`/`90°` moves (where Motors A and B share acceleration equally, vs. `45°` diagonals where one motor carries `100%` of the load while the other idles), yet also ignore high-speed stepper voltage saturation above `450–800 mm/s`.

With exact `023` winding constants ($R = 0.78\ \Omega$, $R_{\text{mos}} = 0.20\ \Omega$, $L = 1.40\text{ mH}$, $K_e = 0.098676\text{ V}\cdot\text{s/rad}$, $p = 50$, pulley radius $r = \frac{40\text{ mm}}{2\pi} = 6.3662\text{ mm}$) and live `Vbus` (`0x08` ch `0x12`, `~24.5 V`), `k2foc-core` and `k2fast` share the exact 2-phase $d$-$q$ voltage-ellipse & negative-$i_d$ field-weakening torque-speed envelope:

$$V_d(\omega_m, i_d, i_q)^2 + V_q(\omega_m, i_d, i_q)^2 \le V_{\max}(V_{\text{bus}})^2, \qquad i_d^2 + i_q^2 \le I_{\max}^2$$

where $R_{\text{tot}} = R + 2 R_{\text{mos}}$ (or $R$ at the terminal sense reference), $\omega_e = p\,\omega_m = 50\,\omega_m$, and:

$$V_d = R_{\text{tot}}\,i_d - \omega_e L\,i_q, \qquad V_q = R_{\text{tot}}\,i_q + \omega_e L\,i_d + K_e\,\omega_m$$

- Above $\omega_{\text{base}} = 120\text{ rad/s}$ (`~382 mm/s` belt speed), optimal negative $i_d \le 0$ (`FWC`, up to $I_{\max} = 5.5\text{ A}$) counteracts $\omega_e L i_d$ against back-EMF $K_e \omega_m$, extending usable high-speed $i_{q,\max}(\omega_m, V_{\text{bus}})$.
- Mapping $(v_x, v_y, a_x, a_y)$ into individual CoreXY belt velocities $\omega_{A,B} = \frac{v_x \mp v_y}{r}$ and belt accelerations $\alpha_{A,B} = \frac{a_x \mp a_y}{r}$ inside `k2fast` bounds lookahead cruise speed and acceleration against $i_{q,\max}(|\omega_A|, V_{\text{bus}})$ and $i_{q,\max}(|\omega_B|, V_{\text{bus}})$:
  1. Unlocks full $\sqrt{2}\times$ orthogonal CoreXY diamond thrust at low-to-moderate print speeds, and
  2. Smoothly tapers acceleration during `500–800 mm/s` high-speed travels/infill **before** either servo hits the `24 V` voltage boundary and loses closed-loop path tracking.

### 3.4 Shared `#![no_std]` `k2foc-core` Crate Across Host, `28.571 kHz` SIL Plant Twin & `CH32V303` Flash

Because `K2-OpenKlipper` is already a unified Rust workspace, a single zero-dependency `#![no_std]` `k2foc-core` crate compiles identically across three targets:

| Target | Consumer | Role |
| :--- | :--- | :--- |
| `armv7-unknown-linux-musleabihf` | `k2host` (`k2busd`, `k2klippy`, `k2fast`) | Shared `0xF7` protocol/telemetry codecs, board constants, `24 V` FWC torque-speed solver, and autotune model math |
| `x86_64-unknown-linux-gnu` / `aarch64` | `cargo test` **SIL Digital Twin** | Feeds real `k2fast` + `k2chelper` `stepcompress` pulses into `k2foc-core`'s `28.571 kHz` controller coupled to a continuous-physics 2-phase `023`/`022` hybrid stepper plant (`d i_d/dt`, `d i_q/dt`, `50`-pole cogging, belt compliance, `15-bit` quantized `MT6826S` SPI + `12-bit` dual-ADC quantization) |
| `riscv32imafc-unknown-none-elf` | `k2foc-fw` (`CH32V303CBT6`, Phase 3) | Zero-external-dependency `#![no_std]` bare-metal PAC/HAL + QingKe V4F Mode-3 startup (`TIM1_UP_IRQn` @ `28.571 kHz`, ISR-level `PB5 ~EN` cutoff, `TIM3`, `EXTI8`, `SPI1`, `ADC1+2` `InjecSimult`, `256 B` circular `USART3` DMA, read-only `0x0802_2B00` + `0x0802_2C00` cal reader, `opcode 0x17` `512`-sample trace ring) calling `k2foc-core::FocController::step_28k57()` directly |

Every control-law change (`step-PLL`, `LESO`, `FWC`, anti-windup, overcurrent/tracking protection, `zazen` idle gain reduction, and `PB3` stall trip) is deterministically regression-tested against real CoreXY + extruder `queue_step` trajectories in `cargo test` before ever touching a motor.

### 3.5 DMA-Safe Post-Move Burst Ring-Buffer Telemetry & In-Situ Frequency-Response ID (`k2busd` + `k2klippy`)

- **Stock `081` bottleneck:** Opcode `0x15`/`0x16` holds only `10` samples (`1.26 ms` @ `7.143 kHz`) and emits a `167`-byte wire frame that overflows stock `DMA1_Channel3`'s `100`-byte RX buffer on peer `/dev/ttyS5` motors and cannot traverse `nozzle_mcu`'s `64`-byte `transparent_send` bridge.
- **`k2foc-core` / `k2foc-fw` design:**
  - Uses a **circular `256`-byte `USART3` RX DMA ring** on `CH32V303` (eliminating the `100`-byte peer-frame overflow bug permanently) while keeping all host-to-motor requests and chunked replies **`<= 60` wire bytes** so identical telemetry opcodes work across both `/dev/ttyS5` and `nozzle_mcu` `transparent_send`.
  - Allocates a configurable-decimation (`1×`..`32×` of `7.143 kHz`, i.e., `71.7 ms` to `2.29 s` capture window in `4 KiB` of the `CH32V303`'s `32 KiB` SRAM) internal trace ring buffer recording `(pos_err_0p01_mrad_i16, iq_mA_i16, leso_z3_0p1_i16, v_util_u8, flags_u8)` (`8 B/sample`, `512` samples) armed via `FOC_TRACE_ARM` (`opcode 0x17` sub `0x02`) and read out post-`M400` via `FOC_TRACE_READ` (`opcode 0x17` sub `0x03`, `6`-sample = **`58`-byte** wire chunks, compatible with both `/dev/ttyS5` and `nozzle_mcu` `64 B` `transparent_send`)—giving full-stroke step/chirp Bode system identification with **zero** RS485 traffic during motion.

### 3.6 Torque-Clamped Impedance Homing, Cutter Stall & Extruder `LESO` + `800 Hz` HX711 Rheology Fusion (`k2klippy` + `k2pa`)

1. **True Torque-Clamped Homing & Filament-Cutter Actuation:**
   - Instead of inferring mechanical contact primarily from growing position error against full `Kp = 300` stiffness, `k2foc-core`'s stall mode (`opcode 0x11` modes `01` / `03`) clamps `|iq_ref| <= I_stall` directly in the current loop while monitoring filtered `LESO` external disturbance acceleration $z_3$ alongside `|\theta_{\text{err}}|$, asserting `PB3` within `< 0.5 ms` of gentle bumper or cutter-lever contact with repeatable contact force.
2. **2×2 Extruder Motor Torque (`iq` / `z_3`) × `800 Hz` HX711 Nozzle Load-Cell Diagnostic Fusion:**
   - Combining extruder servo electromagnetic torque $\tau_E = K_{t,E}\,i_{q,E}$ (and `LESO` load disturbance $z_{3,E}$) with the `800 Hz` `nozzle_mcu` strain-gauge compressive melt force $F_{\text{nozzle}}$ separates upstream vs. downstream filament faults that single-sensor printers cannot distinguish:

| Extruder Servo Torque (`iq_E` / `z3_E`) | `800 Hz` HX711 Nozzle Force (`F_nozzle`) | Physical Diagnosis & `k2klippy` Action |
| :--- | :--- | :--- |
| **Nominal** ($\propto Q^n$ Carreau law) | **Nominal** ($\propto Q^n$ Carreau law) | Healthy shear-thinning extrusion; refine in-print `pa_exponent` & thermal model (`PRINT_MODEL_REPORT`) |
| **High (`> 1.45×` model)** | **Low / Dropping (`< 0.65×` model)** | **Upstream filament drag / spool tangle / CFS PTFE snag** (torque absorbed *above* the drive gears before reaching the melt zone) → pause & alert slot feed path |
| **High (`> 1.45×` model)** | **High (`> 1.45×` model)** | **Downstream melt-zone partial clog / cold nozzle / Z-too-low first-layer blockage** → adaptive flow/temp guard or clog pause |
| **Sudden Drop + High `|\theta_{\text{err}}|` skip** | **Sudden Drop** | **Hobbed-gear filament strip / grind** → immediate `PAUSE` before printing air layers |

---

## 4. Three-Phase Execution Roadmap & Hardware Validation Gates

| Phase | Scope & Crates | Hardware Risk | Status |
| :--- | :--- | :--- | :--- |
| **Phase 1: Host Tightening on Stock `mot2_002_081`** | 19-channel `0x08` telemetry, `0x15`/`0x16` decoders, `24 V` voltage-ellipse margin, multi-drop `DMA1_Channel3` RX overflow guardrails, `MOTOR_TELEMETRY`, RAM-only `FOC_SERVO_AUTOTUNE`, and `Synced PA` `ExtruderData::time_offset_s` (`k2busd`, `k2chelper`, `k2klippy`) | **Zero** (RAM-only writes; stock motor flash untouched) | **Completed & Hardware-Validated on K2 Plus** — live `MOTOR_TELEMETRY`, TX guardrails, symmetric `FOC_SERVO_AUTOTUNE` (`Kp=250`, `LESO 3800/380`, `zazen=on`), and `Synced PA TIME_OFFSET=0.001750 s` verified on Slot A |
| **Phase 2: `#![no_std]` `k2foc-core` + `28.571 kHz` SIL Twin + `k2fast` Voltage-Ellipse Envelope** | Shared `#![no_std]` `k2foc-core` crate (`BoardVariant` `023`/`022`, 2-phase Park/SVPWM, `144 MHz` step-edge $\alpha$-$\beta$-$\gamma$ PLL + `70 µs` ZOH phase lead, `LESO`, negative-$i_d$ `FWC`, protection & `<= 58 B` chunked `TraceRing512`), continuous-physics `28.571 kHz` 2-phase PMSM SIL plant twin, and CoreXY diamond `24 V` voltage-ellipse acceleration envelope (`SET_FOC_KINEMATICS_ENVELOPE`) in `k2fast` (`k2foc-core`, `k2fast`, `k2klippy`) | **Zero** (pure host & SIL execution; compatible with stock motor flash) | **Completed & Hardware-Validated on K2 Plus** — live `800 mm/s` @ `30,000 mm/s²` `45°` CoreXY diagonal sprint measured `id = -0.464 A` field weakening matching `k2foc-core`'s `-0.481 A` prediction within `3.5%` (`0` faults, `0` bus errors) |
| **Phase 3: `k2foc-fw` (`CH32V303CBT6`) RISC-V Firmware, `0x17` Trace Capture & No-Bench De-Risking** | Zero-external-dependency `#![no_std]` `k2foc-fw` crate (`packages.<sys>.k2foc-fw` → `k2foc-023-axis.bin` & `k2foc-022-extruder.bin`, `36.98 KiB` Flash / `5.04 KiB` SRAM within `0x2000_2000..0x2000_5000`, `90.02 KiB` guard band below `0x0802_2C00`), ISR-level `≤ 35 µs` `PB5 ~EN` cutoff, `256 B` circular `USART3` DMA RX, `0x09` `15-bit` count & inverted shunt silicon parity, deadtime-safe signed `0.75 V`/`1.00 V` shunt probe, `<= 4.5 V` positive-work probation clamp, `45.0 s` bilateral unicast comms-deadman auto-DFU, `0x2000_1EC0 = 0x8567` `0x0B 0x00` bootloader re-entry, host `FOC_TRACE_ARM`/`FOC_TRACE_READ` (`opcode 0x17`), `98.22%`-coverage `SimFocHardwareRig` SIL suite, and `tools/motor/k2foc_image.py` | **Low & Reversible** (`12 KiB` bootloader, `0x0802_2B00` UUID & `0x0802_2C00` calibration preserved untouched; zero Flash write paths; `PE12` `GPIO 140` `< 1 ms` `24 V` kill + `45 s` auto-DFU fallback) | **Completed, Subagent-Audited & Nix-Verified (`98.22%` SIL coverage, `0` P0/P1 issues)** — cleared for two-phase passive (`PB5 = HIGH` `0x0B 0x00` rollback proof) → probation-clamped Stage 4 unloaded extruder trial |
