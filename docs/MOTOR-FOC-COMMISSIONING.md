# Staged FOC Servo & Kinematics Commissioning Guide (`k2klippy` + `k2foc-fw`)

End-to-end hardware commissioning, acceptance-gate, and rollback specification for deploying **K2-OpenKlipper's closed-loop FOC kinematics & supervisory stack** (Phases 1–2) and **pure-Rust `CH32V303CBT6` `C30` backpack servo firmware (`k2foc-fw`)** (Phase 3) on Creality K2 (`F021`), K2 Pro (`F012`), and K2 Plus (`F008`) hardware.

- **Companion Hardware Datasheet:** [MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md) (`CH32V303CBT6` pinout, `50 mΩ` vs. `20 mΩ` shunt split, `0x0802_2B00` `dev_uuid` & `0x0802_2C00` `0x024B` calibration layout)
- **Companion Kinematics Co-Design Spec:** [MOTOR-FOC-KINEMATICS-INTEGRATION.md](MOTOR-FOC-KINEMATICS-INTEGRATION.md) (`STEP`/`DIR` + RS485 dual-path architecture, `144 MHz` step-edge PLL, `24 V` CoreXY diamond voltage ellipse, `2×2` torque × `HX711` rheology)
- **Companion Wire Protocol Reference:** [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md) (`0xF7` CRC-8 framing, `0x08` 19-channel telemetry, `0x17` `512`-sample SRAM trace ring, `FOC_SERVO_AUTOTUNE`)

---

## 1. Commissioning Philosophy & Progressive Risk Ladder

Commissioning is structured into **six gated stages (`Stage 0` → `Stage 5`)** ordered strictly by increasing physical actuation scope. Stages `0–2` commission all host-side closed-loop telemetry, CoreXY gain/phase symmetry, `24 V` voltage-ellipse trajectory shaping, `Synced PA` servo delay alignment, and `2×2` melt-zone rheology **while leaving stock `mot2_002_081` motor MCU flash completely untouched** (`Stage 0` and `Stage 1` are already completed and live-verified on K2 Plus hardware; `Stage 2` heated extrusion rheology can run either before `Stage 4` or immediately after `Stage 4` unloaded extruder bring-up).

Stages `3–5` bring up pure-Rust `k2foc-fw` on the `CH32V303CBT6` motor backpacks via either:
- **Path A (`Stage 3A` Detached Bench Harness):** Spare detached `C30` motor on a `0.50 A` current-limited `24 V` bench PSU + `WCH-LinkE` SWD probe, **or**
- **Path B (`Stage 3B` No-Bench / No-SWD In-Printer Gate):** Full MMIO + `194–333 ns` deadtime-coupled `28.571 kHz` SIL digital-twin sign-off (`>= 99%` combined `k2foc-core` + `k2foc-fw` coverage + `RV32IMAFC` stripped/symbolic disassembly audit + `k2klippy` 5-motor `SimFocHardwareRig` E2E + guarded `k2busd dfu` suite) paired with **five hardware/firmware protection layers** (`PE12` `GPIO 140` `< 1 ms` `24 V` rail kill & cold-boot DFU, `45.0 s` bilateral unicast comms-deadman auto-DFU, Phase 1 passive `PB5 = HIGH` `0x0B 0x00` DFU rollback proof *before* energizing coils, Phase 2 `9.0 ms` signed $u_d / i_d$ shunt probe + `<= 4.5 V` low-power probation clamp, and `35–105 µs` runtime `24 V` short/UVLO/runaway cutoffs), advancing from the crash-free unloaded extruder (`Stage 4`) to Dual-Z and atomic CoreXY (`Stage 5`).

```mermaid
flowchart TD
  S0["Stage 0: Read-Only Pre-Flight & Factory Calibration Archive (COMPLETED on K2 Plus)"]
  S1["Stage 1: Host FOC Autotune, 5-Min zazen Soak & 24V CoreXY Envelope (COMPLETED on K2 Plus)"]
  S2["Stage 2: Heated Melt-Zone 2x2 Rheology (iq_E x 800Hz HX711) & Synced PA Verification (Optional Pre/Post Stage 4)"]
  S3A["Stage 3A (Bench): Detached C30 Motor + 0.5A 24V PSU + WCH-LinkE Bring-Up"]
  S3B["Stage 3B (No-Bench Gate): >=99% MMIO+Physics SIL + 5-Motor E2E + RV32IMAFC Disasm Audit + PE12 Armed"]
  S4P1["Stage 4 Phase 1: Unloaded Extruder E (022, 20 mOhm) Passive Flash (PB5=HIGH) & 0x0B 0x00 DFU Rollback Proof"]
  S4P2["Stage 4 Phase 2: Extruder E Probation Enable (<=4.5V / <=0.85A), 1mm Micro-Move & 50B 0x17 Trace"]
  S5Z["Stage 5.1: Dual-Z (023, 50 mOhm) Passive Proof -> <=4.5V/1.35A Probation -> PRTOUCH_HOME_Z"]
  S5XY["Stage 5.2-5.3: Atomic CoreXY Pair X+Y (023) Passive Proof -> Probation -> 0.70A Stall Homing, 800mm/s FWC & Print Sign-Off"]

  S0 -->|"All 5 motors ok, cal JSON archived"| S1
  S1 -->|"300s zazen soak & 800mm/s FWC PASS"| S2
  S1 -->|"Filament unloaded, Stage 2 deferred"| S3B
  S2 --> S3A & S3B
  S3A & S3B -->|"0 P0/P1 hazards, stamped .bin verified"| S4P1
  S4P1 -->|"0 coil current, 0x0F/0x12/0x0C ok & 0x0B round-trip PASS"| S4P2
  S4P2 -->|"Signed 1.00V probe, probation grad & 103x50B 0x17 trace PASS"| S5Z
  S5Z -->|"Mid-Z +/-5mm jog & Z_TILT_ADJUST <2.5um PASS"| S5XY
```

### Four Non-Negotiable Safety Invariants

> [!CAUTION]
> 1. **Never cross-flash `023` (`50 mΩ`) and `022` (`20 mΩ`) binaries:** `k2foc-023-axis.bin` (`X`, `Y`, `Z`, `Z1` NEMA17, `1.00 V/A`) and `k2foc-022-extruder.bin` (`E` pancake extruder, `0.40 V/A`) differ by **`2.5×`** in current-sense scaling. `k2foc_image.py` blocks cross-variant tag stamping (`--expected-variant 022|023`), and `k2foc-fw` enforces two independent hardware gates (`0x0802_2C00` `+0x042` `R_shunt` check *before* enabling `PB9`, plus a `256`-tick deadtime-compensated signed $u_d / i_d$ winding-resistance probe) that latch permanent `ERR_BIT_SHUNT_MISMATCH` (`bit 12`) on mismatch—never bypass these gates.
> 2. **Structurally preserve bootloader & factory flash pages:** Never erase or overwrite `0x0800_0000..0x0800_2FFF` (`12 KiB` factory bootloader), `0x0802_2B00..0x0802_2BFF` (`0x5A5A` factory `dev_uuid`), or `0x0802_2C00..0x0802_2FFF` (`0x024B` factory calibration). `k2foc-fw` is `42.17 KiB` (`43,184 B`, `0x0800_3000..0x0800_D8B0`, leaving an **`84.58 KiB` (`86,608 B`) guard band** below `0x0802_2B00` and `86,864 B` below `0x0802_2C00`) and contains zero Flash unlock/erase/write (`0x4002_2xxx`) instructions.
> 3. **Archive factory calibration & stock `.bin` — and prove passive stock `probe --exit-to-app` + `0x0B 0x00` DFU escape before energizing coils:** Before Stage 3/4/5 flashing, archive each motor's live RS485 calibration readback (`0x09` `15-bit` `MT6826S` counts `0..655.36`, `0x0a`, `0x15`, `0x19`, `0x1c`, `0x1e`, `0x29..0x2b`, and `0x12` `dev_uuid`) alongside stock `mot0_023_C30-mot2_002_081.bin` / `mot0_022_C30-mot2_002_081.bin` (validated via `k2busd dfu inspect <stock.bin> --expected-variant 022|023 --allow-stock-rollback`). First run a read-only bootloader handshake (`k2busd dfu probe-022|probe-023 ... --exit-to-app`, never issuing `0x01` erase) against the stock motor, and on every in-printer flash, verify `0x0B 0x00` re-enters the `12 KiB` factory bootloader and `start-app-*` returns cleanly while `PB5 = HIGH` (zero coil current) *before* ever pulling `PB5 = LOW`.
> 4. **Mandatory `M84` + `M400` disabled-state verification:** At the end of every commissioning session, execute `M84` followed by `M400` and `MOTOR_TELEMETRY`, confirming `driver_enabled = false` (`en_pin(0d) = 1`) across all five motors (`x, y, z, z1, e`) so no motor remains energized in standby.

---

## 2. Stage 0 — Pre-Flight Audit & Factory Calibration Archive (Zero Motion)

Run Stage 0 immediately after deploying K2-OpenKlipper OS (`nix run '.?submodules=1#deploy-os' -- --host <PRINTER_IP>`) and before moving any axis.

### Procedure
1. **Verify OS, A/B fallback slot, and `k2busd` health:**
   ```bash
   nix run '.?submodules=1#check-printer' -- --host <PRINTER_IP>
   ```
   Confirm `Status: HEALTHY`, `klippy=ready`, `boot_safe` points to the previous proven A/B slot, and `k2busd Socket: {"ok":true,"version":"0.1.0"}`.
2. **Wake all 5 motors and inspect baseline protection, extended detail, overrides, and telemetry:**
   ```gcode
   MOTOR_INIT
   MOTOR_FAULTS
   MOTOR_ERR_DETAIL
   MOTOR_PARAM_STATUS
   MOTOR_TELEMETRY
   ```
   *(You can also inspect extended `0x13` diagnostics directly via `k2busd ctl err-detail x y z z1` when `k2host`/`k2busd` is running.)*
3. **Archive per-motor factory calibration & hardware constants over RS485 (read-only):**
   Record `elec_offset` (`0x09`, `15-bit` `MT6826S` encoder counts `0..655.36`), `phase_order_invert` (`0x0a`), `motion_dir` (`0x15`), `elec_offset_err_deg` (`0x19`), `amp_gain` (`0x1c`), `R_shunt` (`0x1e`), and `motor_R`/`L`/`Ke` (`0x29`/`0x2a`/`0x2b`) for `x, y, z, z1, e`:
   ```gcode
   MOTOR_SYS_PARAM MOTOR=x DATA=2 ID=0x09
   MOTOR_SYS_PARAM MOTOR=x DATA=2 ID=0x0a
   MOTOR_SYS_PARAM MOTOR=x DATA=2 ID=0x15
   MOTOR_SYS_PARAM MOTOR=x DATA=2 ID=0x19
   MOTOR_SYS_PARAM MOTOR=x DATA=2 ID=0x1c
   MOTOR_SYS_PARAM MOTOR=x DATA=2 ID=0x1e
   ; Repeat for MOTOR=y, z, z1, e and store output in calibration log
   ```

### Stage 0 Acceptance Gates
| Check | Required Pass Criterion |
| :--- | :--- |
| `motors_ready` | `true` for all 5 axes (`x, y, z, z1, e`) |
| `MOTOR_FAULTS` | `ok` (`error_code = 0`, `warning_code = 0`) on all 5 axes |
| `k2_motor_bus.bus_errors` | `crc = 0`, `addr = 0`, `func = 0`, `len = 0` |
| `Vbus` (`0x08` ch `0x12`) | `23.5 V .. 25.5 V` across all 5 backpacks (`~24.5–24.8 V` typical) |
| Idle MCU temperatures (`ch 0x11`) | `< 60 °C` at idle (`30–50 °C` typical) |
| Shunt & winding signatures | `X/Y/Z/Z1`: `0x1e = 0.05 Ω`, `0x29 ≈ 0.78 Ω`; `E`: `0x1e = 0.02 Ω`, `0x29 ≈ 2.00 Ω` |

---

## 3. Stage 1 — Host Closed-Loop Autotune, `zazen` Soak & `24 V` CoreXY Envelope (Stock Motor Flash)

Stage 1 eliminates stock K2 Plus's `3×` CoreXY A/B servo stiffness mismatch (`X Kp=100` vs. `Y Kp=300`), aligns `Synced PA` to the measured extruder-vs-XY closed-loop servo delay $\Delta\tau_{\text{servo}}$, and enables physics-exact `24 V` CoreXY diamond + field-weakening lookahead shaping.

### Step 1.1 — Mechanical Baseline Gate
Always verify belt tension and linear-rail drag symmetry **before** tuning electronic servo gains:
```gcode
G28
MECHANICAL_HEALTH_CHECK
MECHANICAL_HEALTH_STATUS
```
- **Gate:** Belt tensions within `130–150 N` with `|X - Y| <= 5.0 N`; CoreXY A/B steady-cruise `iq` asymmetry `< 1.25×` (run `BELT_TENSION` first if out of range).

### Step 1.2 — Supervised Short-Soak `FOC_SERVO_AUTOTUNE` Trial (`SAVE=0`)
```gcode
FOC_SERVO_AUTOTUNE AXIS=XYE KP_CANDIDATES=150,200,250,300 SPEED=200 ACCEL=8000 SOAK_S=15 APPLY=1 SAVE=0
FOC_SERVO_STATUS
```
- Confirm `ok=true`, symmetric `X`/`Y` `Kp` selection (`250` or `300`), zero `[lis2dw_k2]` `>120 Hz` servo hum rejection alarms, `soak=PASS` (`max_err < 3.0 µm`, `max_iq < 0.15 A`), and plausible `SyncedPA time_offset` (`+1.2 ms .. +2.2 ms`).

### Step 1.3 — Full 5-Minute (`SOAK_S=300`) Idle `zazen` Thermal Soak & Persistence
Once Step 1.2 passes, run the mandatory 5-minute idle `zazen` soak required to persist overrides:
```gcode
FOC_SERVO_AUTOTUNE AXIS=XYE KP_CANDIDATES=150,200,250,300 SPEED=200 ACCEL=8000 SOAK_S=300 APPLY=1 WRITE_OVERRIDES=1 SAVE=1
```
- **Gate:** Throughout the 300-second stationary `zazen` (`0x0e = 1`) window, all motors must remain silent (zero `1 Hz` ticking or audible hum), `bus_errors` must remain `0`, and `X`/`Y` MCU temperatures must plateau `< 65 °C`.

### Step 1.4 — CoreXY Diamond (`ORTH_BOOST=1.414`) & `24 V` Voltage-Ellipse Sprint Verification
```gcode
SET_FOC_KINEMATICS_ENVELOPE ENABLE=1 ORTH_BOOST=1.414
SET_VELOCITY_LIMIT VELOCITY=800 ACCEL=35000
; Orthogonal X & Y sprints (shared 2-motor CoreXY diamond thrust):
G1 X65 Y175 Z15 F18000
G1 X285 Y175 F36000
G1 X65 Y175 F36000
G1 X175 Y65 F18000
G1 X175 Y285 F36000
G1 X175 Y65 F36000
; 45-degree diagonal sprints (single-belt 178 rad/s = 1,137 mm/s into negative-id FWC):
SET_VELOCITY_LIMIT VELOCITY=800 ACCEL=30000
G1 X65 Y65 F18000
G1 X285 Y285 F48000
G1 X65 Y65 F48000
G1 X175 Y175 F24000
M400
SET_FOC_KINEMATICS_ENVELOPE
MOTOR_FAULTS
MOTOR_TELEMETRY
```
- **Gate:** `MOTOR_FAULTS` reports `ok` across all axes, settled `err` in `MOTOR_TELEMETRY` is `< ±4.0 µm`, and `SET_FOC_KINEMATICS_ENVELOPE` reports active high-speed voltage-ellipse tapering (`tapered_moves > 0`) with zero lost steps.

---

## 4. Stage 2 — Melt-Zone `2×2` Rheology & `Synced PA` Extrusion Commissioning

With filament loaded and the hotend at printing temperature:

1. **Calibrate Pressure Advance with Servo Delay Offset Active:**
   - Run `PA_CAL_RUN` (or a test print starting with `SMART_PRIME_CAL`) while `Synced PA` `TIME_OFFSET` from Stage 1.3 (`~+0.0014 .. +0.0018 s`) is active.
   - Compare `90°` corner sharpness at `200–300 mm/s` against `TIME_OFFSET=0.0` to confirm elimination of asymmetric pre-corner thinning / post-corner bulge.
2. **Baseline `2×2` (`iq_E` × `800 Hz` `HX711`) Carreau $Q^n$ Flow Curve:**
   - After a calibration cube or flow sweep, run:
     ```gcode
     EXTRUSION_HEALTH_STATUS
     PRINT_MODEL_REPORT
     ```
   - **Gate:** Both `iq_fit` (extruder motor electromagnetic torque vs. volumetric flow $Q^n$) and `F_fit` (`800 Hz` `HX711` nozzle compressive melt force vs. $Q^n$) converge with `derated = false` and zero false upstream-snag or downstream-clog pauses during steady extrusion.

---

## 5. Stage 3 — Pre-Flash Validation Gate (`Stage 3A` Detached Bench OR `Stage 3B` No-Bench SIL + ELF Gate)

> [!IMPORTANT]
> **Choosing `Stage 3A` vs. `Stage 3B`:** When a spare detached `C30` motor, `0.50 A` current-limited `24 V` bench PSU, and `WCH-LinkE` probe are available, run **`Stage 3A`** below first. When deploying directly onto an assembled printer without a bench harness (`24 V / 14.6 A` internal PSU, no `WCH-LinkE` attached), **every** verification check in **`Stage 3B`** must pass `100%` before starting `Stage 4 Phase 1`.

### Stage 3B — Mandatory No-Bench / No-SWD Pre-Deployment Verification Gate
Run the full closed-loop MMIO + `194–333 ns` H-bridge deadtime SIL digital-twin suite, `cargo llvm-cov` coverage gate, and `RV32IMAFC` ELF/binary verifier locally before copying any motor `.bin` to the printer:

```bash
# 1. Build cross-compiled RV32IMAFC ELFs + CRC-16/BUYPASS-stamped .bin images and run verify-ch32v303-fw.py:
nix build '.?submodules=1#k2foc-fw'
python3 tools/motor/k2foc_image.py inspect result/share/k2foc/k2foc-022-extruder.bin --expected-variant 022 --require-stamped
python3 tools/motor/k2foc_image.py inspect result/share/k2foc/k2foc-023-axis.bin --expected-variant 023 --require-stamped

# 2. Run MMIO-coupled SimFocHardwareRig Stage 0/4/5 rehearsals, 5-motor k2klippy E2E, virtual RV32IMFC CH32V303 flash/rollback suite, k2busd DFU suite & coverage gates:
nix develop -c bash -c '
  cargo test --workspace --offline --no-fail-fast &&
  K2FOC_FW_DIR=result/share/k2foc cargo test -p k2busd --test ch32v303_emu_dfu --offline &&
  python3 -m unittest tests/test_k2foc_image.py &&
  cargo llvm-cov -p k2foc-core -p k2foc-fw --summary-only &&
  cargo llvm-cov -p k2busd --summary-only
'
```

| Stage 3B Gate | Required Pass Criterion |
| :--- | :--- |
| **`verify-ch32v303-fw.py` & `k2foc_image.py`** | Both `k2foc-022-extruder.bin` (`42.17 KiB`, `CRC 0x660d`, `k2foc_03_022`) and `k2foc-023-axis.bin` (`42.17 KiB`, `CRC 0x5772`, `k2foc_03_023`) pass `CRC-16/BUYPASS`, `12×NOP + EBREAK` entry, canonical `0x0000_3xxx` reset jump before `sp` init, zero `f64` instructions, stack frames `<= 1024 B`, Mode-3 vectors (including `#2`, `#3` & `#14` → `_k2foc_fault_trap` with no `mret`), `.data/.bss` strictly within `0x2000_2000..0x2000_5000` (`0x2000_1EC0` isolated), `84.58 KiB` (`86,608 B`) guard band below `0x0802_2B00`, and `0` `0x4002_2xxx` Flash write instructions |
| **Virtual `RV32IMFC` `CH32V303` Flash & Rollback Emulator (`ch32v303_emu_dfu`)** | All `7` compiled-binary tests pass against real `k2foc-022-extruder.bin` (`LinuxDfuPort` PTY) & `k2foc-023-axis.bin`: `0x0800_3000` XIP-to-I-Code boot, strict aligned `0x0802_2C00` calibration loads, `0x2000_1EC0` promotion (`0x8567 → 0x5B25`), `9.0 ms` signed $u_d/i_d$ shunt probe & probation graduation, `PB5=HIGH` cutoff, Mode-3 `#3` HardFault `PB9` cutoff + `IWDG` auto-DFU recovery, `45.0 s` comms-deadman auto-DFU recovery, `022/023` shunt-mismatch `PB9` interlock, corrupted mid-flash CRC rejection & retry, and `0x0B 0x00` stock rollback with bit-for-bit preservation of bootloader/`0x0802_2B00`/`0x0802_2C00` |
| **MMIO + Physics SIL Rehearsals (`SimFocHardwareRig`)** | All `23` `k2foc-core` (`10`) + `k2foc-fw` (`13`) tests and `k2klippy` 3-axis + 5-motor `k2foc-fw` E2E tests (`test_e2e_k2klippy_motor_bus_and_stepcompress_into_5x_k2foc_fw_nodes`) pass with `194–333 ns` H-bridge deadtime, dirty bootloader handoffs, `200M`-step `f32` precision, gravity-assisted Z probation, `15-bit` `MT6826S` counts, inverted `(offset - raw)` shunt polarity, `motion_dir = ±1`, CFS `0xFF` bus coexistence, `023` `±1.65 A` ADC-clip anti-windup & stall-tapered feedforward, and `45.0 s` comms-deadman auto-DFU |
| **Simulation Coverage Floor** | Combined `k2foc-core` + `k2foc-fw` **`>= 99.0%`** across Lines, Regions, and Functions (`99.36%` / `99.34%` / `99.26%`), `k2busd/src/dfu.rs` **`>= 92.0%`** lines (`94.63%+`), and full workspace `0` test failures |
| **Guarded `k2busd dfu` & Stock `.bin` Rollback Check** | `k2busd dfu inspect` validates both target `.bin`s (`--expected-variant 022|023`) and archived stock `mot0_022_C30-mot2_002_081.bin` / `mot0_023_C30-mot2_002_081.bin` (`--allow-stock-rollback`), `PE12` (`GPIO 140`) toggle is tested with `M84`, and Stage 0 calibration JSON is archived for all 5 motors |

### Stage 3A — Detached Bench Harness Requirements (When Available)
- Spare `023` NEMA17 (`50 mΩ` shunts) and/or `022` pancake extruder (`20 mΩ` shunts) motor + `C30` backpack PCB.
- `24.0 V` adjustable bench PSU set to **`0.50 A` CC limit** (`12 W` ceiling prevents thermal damage even under worst-case fault).
- **WCH-LinkE** connected to 2-wire SDI (`3V3` logic ref, `GND`, `PA13/SWDIO`, `PA14/SWCLK`) + isolated **USB-RS485** transceiver (`230,400` 8N1) on `A`/`B` (`PB10`/`PB11`).
- Toggle jumper/switch on `PB5` (`~EN`, active-LOW) and clean `3.3 V` pulse source (or spare Klipper MCU) on `PB4` (`STEP`) and `PB8` (`DIR`).

### Step 3.1 — Build, Stamp & Verify Firmware Binaries
```bash
nix build '.?submodules=1#k2foc-fw'
python3 tools/motor/k2foc_image.py inspect result/share/k2foc/k2foc-023-axis.bin --require-stamped
python3 tools/motor/k2foc_image.py inspect result/share/k2foc/k2foc-022-extruder.bin --require-stamped
python3 tools/motor/k2foc_image.py bench-dfu-plan result/share/k2foc/k2foc-023-axis.bin --addr 0x81
```
Confirm `matches_file=True`, `crc16_matches_buypass=True`, `12xNOP+EBREAK=True`, and `~90 KiB` guard band below `0x0802_2B00` / `0x0802_2C00`.

### Step 3.2 — Full `256 KiB` Bench Flash Backup
1. With `24 V` off (or `PB5 = HIGH` disabled), dump full physical Flash via `wlink`:
   ```bash
   wlink dump --chip CH32V30X 0x08000000 0x40000 bench_c30_full_backup.bin
   ```
2. Verify the dump contains:
   - `0x0800_0000..0x0800_2FFF`: non-blank `12 KiB` factory RS485 bootloader,
   - `0x0802_2B00`: `0x5A5A` magic + `8-byte` `dev_uuid`,
   - `0x0802_2C00`: `0x024B` `flash_param_version` + valid `R_shunt` at `+0x042` (`0.05` or `0.02`).
   *(If Readout Protection `RDP` is enabled on a board batch, do **not** unlock via SWD until reading out `0x09`/`0x0a`/`0x15`/`0x19` over RS485; use the factory RS485 bootloader `0x0B` → `0xF0` path instead so `0x0800_0000` and `0x0802_2C00` are never mass-erased.)*

### Step 3.3 — Flash `k2foc-fw` & Verify Boot, Shunt Gate, and `<= 35 µs` `PB5` Kill-Switch
1. Flash `k2foc-023-axis.bin` at `0x0800_3000` (via RS485 `0x0B` → `0xF0` IAP or `wlink flash --address 0x08003000` preserving bootloader & `0x0802_2800+`).
2. Power `24.0 V` (`0.50 A` limit) with `PB5 = HIGH` (disabled):
   - PSU standby current must be `< 35 mA` (`PB9 = LOW`).
   - Query RS485 `0x0E 0x01` wake → `0x0F` version (`k2foc_03_023`), `0x12` `dev_uuid` (matches Step 3.2), `0x0C 0x0B` protection (`status = 0x00`, `error_code = 0`), and `0x08` all 19 channels (`Vbus ≈ 24.0 V`, `mcu_temp ≈ 25–35 °C`, `enc_raw` tracks manual shaft rotation `0..32,767` smoothly).
3. Pull `PB5 = LOW` (enable):
   - Verify the `256`-tick (`9.0 ms`) low-voltage $u_d / i_d$ startup resistance probe passes (`error_code = 0`, `ERR_BIT_SHUNT_MISMATCH = 0`, `ERR_BIT_PHASE_OPEN = 0`) and the shaft locks smoothly at zero tracking error.
4. **Hard-Real-Time `PB5` Kill-Switch Proof:**
   - Flood RS485 continuously with back-to-back `0x08` / peer frames while toggling `PB5 LOW → HIGH`. Confirm on an oscilloscope (or PSU current drop) that `PB9` drops `LOW` within **`<= 35 µs`** (one `TIM1_UP` PWM period) with zero dependence on main-loop RS485 load.

### Step 3.4 — Closed-Loop `STEP`/`DIR`, `opcode 0x17` `512`-Sample Trace & Reversible `0x0B` Rollback Proof
1. Raise bench PSU current limit to `2.0 A`, arm `opcode 0x17` (`00 17 02 01 01`), drive a `100 -> 600 rad/s²` `STEP`/`DIR` profile up to `180 rad/s` (verifying negative-$i_d$ `FWC` transition above `120 rad/s`), and read back all `512` samples via `00 17 03` `50`-byte (`5`-sample, `<= 55 B` `nozzle_mcu` payload cap) chunks.
2. Verify `opcode 0x0B` (`00 0b 00`) refuses bootloader entry while spinning (`|spd| > 0.5 rad/s` → warning `0x01`), then accepts `0x0B` (`00 0b 00`) at standstill (`0x2000_1EC0 = 0x8567` + `IWDG` reset), re-enters the `12 KiB` factory bootloader, restores stock `mot0_023_C30-mot2_002_081.bin` cleanly over `0xF0`, and flashes back to `k2foc-023-axis.bin`.

---

## 6. Stage 4 — Unloaded In-Printer Extruder (`E`, `022`) Reversible RS485 Trial

Once Stage 3 passes on the bench, the **extruder motor `E` (`022`, `20 mΩ`)** is always commissioned **first** inside the printer:
- With filament unloaded, `E` cannot collide with any frame endstop or bed surface.
- `E` exercises the most constrained communication path in the printer: `k2klippy` → `/dev/ttyS3` → `nozzle_mcu` (`GD32F303`) `64`-byte `transparent_send` → `CH32V303` `USART3`.

### No-Bench / No-SWD In-Printer De-Risked Bring-Up Architecture (Direct `24 V / 14.6 A` PSU)
When commissioning `k2foc-fw` directly inside an assembled K2 Plus without a current-limited bench PSU or `WCH-LinkE` SWD probe attached, five layered hardware/firmware safeguards bound worst-case fault energy and guarantee SWD-free recovery:
1. **Allwinner `T113-S4` `PE12` (`GPIO 140`, active-LOW) Emergency `24 V` Power Kill & Warm `022` DFU Entry:** Writing `1` to `/sys/class/gpio/gpio140/value` cuts `24 V` MCU rail power (`mcu0`, `noz0`, and extruder `022`) in `< 1 ms` from Linux SSH for emergency/recovery resets (cycling `1 → sleep 4 → 0 → sleep 3`). Note that a cold `gpio140` cycle boots a **valid-app** `022` straight into its application (and wipes SRAM `0x2000_1EC0`); for normal valid-app `022` bootloader entry, use warm `k2klippy enter-022-boot` (`0x81 [0x00, 0x0B, 0x00]` over `transparent_send` + immediate Klipper `reset` to `nozzle_mcu`, zero `gpio140` cut) immediately followed by `k2busd dfu probe-022` / `flash-022` (`0x04FB`, `0x75` priming after `~1.1–1.5 s`, `256`-B sectors from `[0xC0, 0x3F]`, stock `mcu_update` `0x05FA → 0x02FD` exit).
2. **`45.0 s` Bilateral Unicast Comms-Deadman Auto-DFU (`BOOT_COMMS_DEADMAN_TICKS`):** On boot, `k2foc-fw` holds `PB9 = LOW` and keeps `0x2000_1EC0 = 0x8567` armed until it both receives a valid unicast RS485 request (`unicast_rx_ok >= 1`) and transmits a reply (`tx_frames_ok >= 1`). If comms fail for `45.0 s`, it automatically resets into the `12 KiB` factory DFU bootloader (so always start `k2klippy` or send a unicast `0x0F` / `0x0E 0x02` probe within `45 s` of `start_app`; if the `45 s` deadman expires while idle, simply power-cycle `PE12` `GPIO 140` or re-send `start_app`).
3. **Phase 1 Passive Round-Trip DFU Escape Proof (`PB5 = HIGH`, Zero Coil Current):** Before `PB5` (`~EN`) is ever pulled `LOW`, verify `0x0F` version, `0x12` `dev_uuid`, `0x0C` (`ERR_BIT_CAL_INVALID == 0`, `ERR_BIT_ADC_FAULT == 0`, `ERR_BIT_SHUNT_MISMATCH == 0`), `0x08` passive telemetry (`Vbus`, `temp`, `enc_raw`), and execute a live **`0x0B 0x00` → factory bootloader → re-flash / stock rollback round-trip** while the H-bridge has never once been energized.
4. **Phase 2 Signed $u_d / i_d$ Shunt Probe + First-Enable Low-Power Probation (`<= 4.5 V`, `<= 0.85 A` on `022` / `<= 1.35 A` on `023`):** On the first `PB5` `HIGH → LOW` enable edge (gated on `Vbus` within `16..30 V`), `k2foc-fw` runs a `9.0 ms` deadtime-safe (`1.00 V` on `022` / `0.75 V` on `023`) signed $u_d / i_d$ probe (`measured_id_a >= +0.015 A` and `R_measured` within `[0.45×, 2.35×]`), then clamps bridge output to **`<= 4.5 V` and `<= 0.85 A` (`022`) / `<= 1.35 A` (`023`)** until closed-loop motion proves **`>= +0.015 A·rad` of positive mechanical work** (`~1°` forward rotation). Negative mechanical work (`<= -0.012 A·rad` from inverted commutation or swapped phases) or `45 ms` stall saturation trips `ERR_BIT_PHASE_RUNAWAY` (`bit 13`) in `< 15–45 ms` and drops `PB9 = LOW`.
5. **`105 µs` Cycle-by-Cycle Short-Circuit Cutoff, `16..30 V` UVLO/OVLO & `35 ms` Locked-Rotor Coil Guard:** Any `3`-tick (`105 µs`) uncommanded ADC-rail short trips `ERR_BIT_HW_OVERCURRENT`; `023` (`50 mΩ`, `±1.65 A` ADC clip) freezes outward PI integration during high-current sprints while tracking the `~2.9 ms` `RL` inductive decay envelope; and sustaining `> 10.5 V` at `< 3 rad/s` for `35 ms` disarms `PB9` even on `022` (`track_err_limit = 999 rad`).

### Procedure & Gates (Two-Phase Passive → Probation-Clamped Protocol)
1. Unload filament completely (`UNLOAD_FILAMENT` / `CFS_UNLOAD`), cool hotend `< 45 °C`, confirm `M84` (`driver_enabled = false`), and export/prepare `GPIO 140` (`PE12`) on the host SSH session as an instant `< 1 ms` emergency `24 V` kill command.
2. **Phase 1 — Read-Only Stock Bootloader Check → Passive Flash → Zero-Energy Round-Trip DFU Proof (`PB5 = HIGH` Throughout):**
   - Stop `k2host` so no host daemon holds `/dev/ttyS3` or `/dev/ttyS5`.
   - **Read-only stock bootloader check (zero flash writes):** validate `k2foc-022-extruder.bin` and stock `mot0_022_C30-mot2_002_081.bin` locally:
     ```bash
     k2busd dfu inspect /mnt/UDISK/k2foc/k2foc-022-extruder.bin --expected-variant 022
     k2busd dfu inspect /mnt/UDISK/k2foc/mot0_022_C30-mot2_002_081.bin --expected-variant 022 --allow-stock-rollback
     ```
     Then enter `022`'s bootloader warmly without cutting `gpio140` (`k2klippy enter-022-boot --serial /dev/ttyS3 --baud 230400 --addr 0x81`) and run `k2busd dfu probe-022 --serial /dev/ttyS3 --wait-boot-ms 3000 --exit-to-app` immediately afterward to prove live `noz0` (`0x04FB`) + `0x75`-primed `022` handshake (`[0xC0, 0x3F]` → `256 B`) + clean `0x05FA → 0x02FD` exit back to stock app *before* erasing a single byte.
   - **Flash `k2foc-022-extruder.bin`** (`tag = k2foc_03_022`) exclusively to extruder motor `E` over `/dev/ttyS3`:
     ```bash
     # Dry-run plan check first, then warm enter-022-boot + flash immediately within the boot window:
     k2busd dfu flash-022 /mnt/UDISK/k2foc/k2foc-022-extruder.bin --wait-boot-ms 3000 --dry-run
     k2klippy enter-022-boot --serial /dev/ttyS3 --baud 230400 --addr 0x81
     k2busd dfu flash-022 /mnt/UDISK/k2foc/k2foc-022-extruder.bin --wait-boot-ms 3000 --execute
     ```
   - Restart `k2host` within **`45 s`** (`BOOT_COMMS_DEADMAN_TICKS`) and, with `E` still disabled (`PB5 = HIGH`, `PB9 = LOW`), verify `MOTOR_INIT`, `0x0F` (`k2foc_03_022`), `0x12` (`dev_uuid` matches Stage 0 archive), `MOTOR_ERR_DETAIL MOTOR=e` (`err=0x00000000`, `cal_key=0x024b`, `csum` match, `probe=pending`, `boot_confirmed=true`), `0x06` (`0x1e == 0.02 Ω`), and `0x08` (`Vbus ≈ 24.5 V`, `mcu_temp < 55 °C`).
   - Stop `k2host`, confirm `PB5 = HIGH`, issue passive `0x0B 0x00` over `nozzle_mcu` (or cycle `PE12`) + `k2busd dfu probe-022 --wait-boot-ms 3000 --exit-to-app`, and restart `k2host` — proving 100% SWD-free bootloader entry & clean exit *before* energizing a single motor winding.
3. **Phase 2 — Probation-Clamped First Enable & `512`-Sample `opcode 0x17` Trace Test (via `nozzle_mcu`):**
   - Run `MOTOR_INIT`, `MOTOR_FAULTS`, `MOTOR_ERR_DETAIL MOTOR=e`, and `MOTOR_TELEMETRY MOTOR=e` to confirm clean idle state, then enable and command a tiny `1 mm` unloaded micro-move (`G91` → `G1 E1 F300` → `M400`) and re-run `MOTOR_ERR_DETAIL MOTOR=e` to verify the `9.0 ms` signed `1.00 V` shunt probe (`probe=passed`, `r_loop ≈ 2.40 Ω`) and `<= 4.5 V / <= 0.85 A` probation graduation (`error_code == 0`), followed by the `512`-sample `0x17` trace test:
   *(Temporarily enable cold-extrude testing only while filament is verified unloaded, or heat hotend to `200 °C` with filament still unloaded)*:
   ```gcode
   FOC_TRACE_ARM MOTOR=e DECIM=2 TRIGGER=1
   G91
   G1 E15 F1800
   G1 E-15 F1800
   G90
   M400
   FOC_TRACE_READ MOTOR=e SAMPLES=512 OUT=foc_trace_e.json
   ```
   - **Gate:** All `103` `5`-sample (`50`-byte, `<= 55 B` `nozzle_mcu` payload cap) `0x17` trace chunks traverse `nozzle_mcu` with `0` retries/CRC errors; `rms_err_um < 15 µm`; `zazen_samples` engages cleanly after `1.0 s` idle.
5. Load filament, heat to printing temperature, extrude `50 mm` at `5–15 mm³/s` while checking `MOTOR_TELEMETRY MOTOR=e` + `EXTRUSION_HEALTH_STATUS`, and verify `M84` + `M400` immediately drops `E` `driver_enabled = false`.

---

## 7. Stage 5 — In-Printer Axis Commissioning (`Z`/`Z1` → Atomic CoreXY `X`+`Y`) & Sign-Off

### Step 5.1 — Dual-Z (`Z` `0x83`, `Z1` `0x84` — `k2foc-023-axis.bin`)
1. Position bed at mid-height (`Z = 150 mm`) with `150 mm` clearance both above and below, `M84`, verify `k2busd dfu inspect /mnt/UDISK/k2foc/k2foc-023-axis.bin --expected-variant 023` (and stock `mot0_023_C30-mot2_002_081.bin --expected-variant 023 --allow-stock-rollback`), and keep the SSH `PE12` (`GPIO 140`) `< 1 ms` `24 V` kill command ready.
2. **Phase 1 Passive Proof (`PB5 = HIGH`):** Stop `k2host`, wake motors first if needed, run a read-only stock probe (`k2busd dfu probe-023 --addr 0x83 --enter-boot --exit-to-app`) to verify `0xFD`/`0xF0` handshake without touching flash, then flash `0x83` (`Z`) and `0x84` (`Z1`) one at a time **strictly** ensuring every `PB8`/`PB4` strapped axis is isolated or already assigned:
   > [!WARNING]
   > - Never pass `--verify-wake` on live multi-drop `/dev/ttyS5` while `k2host` is stopped: `--verify-wake` broadcasts `0xFE [0x00, 0x0E, 0x01]` when `mcu0` is not holding `wake_pins`, which can re-latch all 4 axis motors from idle `STEP`/`DIR` pins and clobber `0x83`/`0x84` addresses. Flash **one `023` motor per `k2host` restart window** (`~23 s << 45 s` `BOOT_COMMS_DEADMAN_TICKS`) while `PB5 = HIGH` so `k2host` drives `wake_pins` and confirms `boot_confirmed=true` cleanly before flashing the next motor.
   > - **`128 B` sector rule & stock peer DMA wedge:** The `12 KiB` factory `023` bootloader requires exact `128 B` chunks (default `--chunk-size 0`; `64 B` chunks fail `start_app` CRC with `0x1F`). Because `128 B` DFU chunks (`134` wire B) exceed stock `mot2_002_081`'s `100 B` non-circular `DMA1_Channel3` RX buffer, cycle `PE12` (`gpio140`: `1 → sleep 4 → 0 → sleep 1`) right **after** `flash-023` whenever any peer on `/dev/ttyS5` still runs stock firmware (not needed once all peers run `k2foc-fw`).
   > - **Cold-boot `0xFD` collision rule:** Never invoke `flash-023` without `--enter-boot` within `< 5 s` of a `gpio140` cold boot — all 4 `023` bootloaders listen briefly on `0xFD` at power-on. Always wait for healthy peers to boot into app or pass `--enter-boot`, and verify the returned chip `UID` matches the target motor.

   ```bash
   k2busd dfu flash-023 /mnt/UDISK/k2foc/k2foc-023-axis.bin --addr 0x83 --dfu-addr 0x85 --enter-boot --dry-run
   k2busd dfu flash-023 /mnt/UDISK/k2foc/k2foc-023-axis.bin --addr 0x83 --dfu-addr 0x85 --enter-boot --execute
   # Cycle gpio140 (1 -> 4s -> 0 -> 1s) if any /dev/ttyS5 peer is still on stock firmware, then restart k2host within 45 s.
   # Verify Z passive gates + boot_confirmed=true, then stop k2host and flash Z1:
   k2busd dfu flash-023 /mnt/UDISK/k2foc/k2foc-023-axis.bin --addr 0x84 --dfu-addr 0x86 --enter-boot --execute
   # Cycle gpio140 (1 -> 4s -> 0 -> 1s) again while X/Y are still on stock firmware.
   ```
   Restart `k2host` within `45 s`, execute `MOTOR_INIT` / `MOTOR_ERR_DETAIL MOTOR=zz1` with `PB5 = HIGH` (verifying `0x0F`, `0x12`, `0x0C`, `0x13` `boot_confirmed=true`, `0x1e == 0.05 Ω`), and prove passive `0x0B 0x00` -> `k2busd dfu probe-023 --addr 0x83 --dfu-addr 0x85 --enter-boot --exit-to-app` before energizing.
3. **Phase 2 Probation-Clamped Enable (`<= probation_vmax_v() / <= 1.35 A`):** Run `MOTOR_INIT`, verify `MOTOR_FAULTS` = `ok`, `MOTOR_ERR_DETAIL MOTOR=zz1`, and `MOTOR_TELEMETRY MOTOR=zz1`.
   > [!WARNING]
   > **Post-`M84` / Post-`gpio140` `-Z`-First Rule:** Cutting `PB5` (`M84`) or cycling `gpio140` lets the heavy K2 Plus bed passively back-drive down onto the bottom mechanical hard stop (`Z ≈ 350 mm`). Because `+Z` moves **downward** and `-Z` moves **upward**, **always jog `-Z` (up) first** (e.g., `G91` → `G1 Z-2 F300` → `G1 Z-20 F900`) or run `G28` after any power cut — never `+Z` first!
   Jog `-2 mm` / `+2 mm` slowly (`F300`) while keeping emergency stop (`M112` / `PE12`) ready, confirm `probe=passed` in `MOTOR_ERR_DETAIL MOTOR=zz1`, `0xED == 0` (probation graduated), `0xEE >= 15` (`mA·rad`), and silent `zazen=on` settling (`< 1 µm`).
4. Execute `G28` (`PRTOUCH_HOME_Z`) and `Z_TILT_ADJUST`, verifying probe tap repeatability `< 2.5 µm` std-dev, tilt span `< 0.015 mm`, and `0` tracking faults.

### Step 5.2 — Atomic CoreXY Pair (`X` `0x81` + `Y` `0x82` — `k2foc-023-axis.bin`)
> [!WARNING]
> **CoreXY Atomic Pair Rule:** Because CoreXY belt kinematics couple `0x81` ($\Delta X - \Delta Y$) and `0x82` ($-(\Delta X + \Delta Y)$), **always flash and roll back `X` (`0x81`) and `Y` (`0x82`) together as a matched firmware pair** so both motors run identical `144 MHz` step-edge PLL + `70 µs` ZOH phase-lead transfer functions.

1. Center the toolhead manually at `(X ≈ 175, Y ≈ 175)` with `M84` off so at least `150 mm` of unobstructed travel exists in every direction.
2. **Phase 1 Passive Proof (`PB5 = HIGH`):** Stop `k2host` and flash `k2foc-023-axis.bin` to `0x81` (`k2busd dfu flash-023 /mnt/UDISK/k2foc/k2foc-023-axis.bin --addr 0x81 --enter-boot --execute`, omitting `--verify-wake`, verifying returned chip `UID`), cycle `gpio140` (`1 → sleep 4 → 0 → sleep 1`) to clear stock `Y`'s `100 B` `DMA1_Channel3` wedge, restart `k2host` within `45 s` while keeping `PB5 = HIGH` to confirm `boot_confirmed=true` with no motion, then stop `k2host` and flash `0x82` (`--addr 0x82 --enter-boot --execute`, omitting `--verify-wake`, verifying `UID`) so the pair is never energized with mixed firmware (once `X` runs `k2foc-fw`, no post-`Y` `gpio140` unwedge is needed). Restart `k2host` within `45 s`, and verify `MOTOR_INIT`, `MOTOR_ERR_DETAIL MOTOR=xy`, `0x0F` (`k2foc_03_023`), `0x12` (`dev_uuid`), `0x0C` (`error_code == 0`), `0x06` (`0x1e == 0.05 Ω`), and `0x08` (`enc_raw` `0x0F` increments smoothly when moving the centered toolhead gently by hand with `PB5 = HIGH`).
3. **Phase 2 Probation-Clamped Micro-Jog (`<= 4.5 V / <= 1.35 A`):** Run `MOTOR_INIT`, verify `MOTOR_FAULTS` = `ok` and `MOTOR_PARAM_STATUS` = `OK`, then execute a supervised `±3 mm` slow micro-jog (`F600`) at `(175, 175)` and verify `MOTOR_ERR_DETAIL MOTOR=xy` reports `probe=passed` and `error_code == 0` on both `0x81` and `0x82` before any homing or high-speed motion.
4. **Supervised Torque-Clamped Sensorless Stall Homing Check (`PB3`):**
   - Test `G28 X` and `G28 Y` under direct visual supervision (`M112` ready). Verify gentle torque-clamped (`|iq| <= 0.70 A`) bumper contact asserts `PB3` within `< 0.5 ms` without belt skip, then switches cleanly back to `MOTOR_STALL_MODE DATA=2` (`PrintProtection`).
5. **Synchronized Dual-Motor `opcode 0x17` Bode / Step Trace & `800 mm/s` FWC Validation:**
   ```gcode
   FOC_TRACE_ARM MOTOR=xy DECIM=1 TRIGGER=1
   G1 X120 Y175 F12000
   G1 X230 Y175 F36000
   M400
   FOC_TRACE_READ MOTOR=xy SAMPLES=512 OUT=foc_trace_xy_orth.json

   FOC_TRACE_ARM MOTOR=xy DECIM=2 TRIGGER=1
   G1 X75 Y75 F18000
   G1 X275 Y275 F48000
   M400
   FOC_TRACE_READ MOTOR=xy SAMPLES=512 OUT=foc_trace_xy_diag800.json
   ```
   - **CoreXY `b0k` Inertia Feedforward Tuning (`0x74`):** Writing `controller_leso_param_b0k` (`0x74`) updates both `LESO` `b0 = (Ke / J_rotor) * b0k` and inertial acceleration feedforward `ffd_total_inertia_kg_m2 = J_rotor / b0k` in lockstep (e.g., `b0k ≈ 0.36` for `J_total ≈ 18.8e-6 kg·m²` reflected CoreXY gantry inertia).
   - **Read-Only Bring-Up Diagnostics (`0xEC..0xFC`):** Use `k2busd ctl param read <motor> <id> --type uint16_t|int16_t` on `0xEC` (`flash_e0_off`: `0x00FE` for `0x024B`, `0x0112` for `0x0249`), `0xED` (`probation_active | (trip_reason << 8)`), `0xEE` (`probation_work_mA_rad`), `0xEF` (`r_loop_eff_mohm`), `0xF0..0xF7` (ADC cal), and `0xF8..0xFC` (shunt probe).
   - **Gates:**
     - `200–300 mm/s` printing moves: `rms_err_um < 10 µm` on both `X` and `Y`, A/B difference `< 1.5 µm`.
     - `800 mm/s` `45°` diagonal FWC travel: `fwc_samples > 0`, `peak_v_util_pct < 98%`, `rms_err_um < 85 µm`, `0` latched protection bits.
     - Multi-drop `256 B` circular DMA soak: `1,000` back-to-back `MOTOR_TELEMETRY` + `FOC_TRACE_READ` transactions complete with **`0` peer timeouts and `0` `bus_errors`**.
     - Standby cutoff: `M84` + `M400` drops `driver_enabled = false` across all 5 motors within one PWM cycle (`<= 35 µs` at the `PB5` edge), followed by a 15-minute idle thermal audit confirming steady cooling toward ambient.

### Step 5.3 — Full Print Sign-Off
Run a complete 60+ minute multi-feature print (combining `SMART_HOME_Z`, `SMART_PRIME_CAL`, `250–350 mm/s` perimeters/infill, `800 mm/s` FWC travels, and `END_PRINT` `POST_PRINT_SURFACE_AUDIT` + `PRINT_MODEL_REPORT`), verifying `0` `bus_errors`, `0` motor warnings/faults, MCU temperatures `< 75 °C` throughout the print, and clean post-print `M84` power-down.

---

## 8. Rollback Quick-Reference Matrix

| Layer | Rollback Trigger | Exact Non-Destructive Rollback Procedure | Time |
| :--- | :--- | :--- | :--- |
| **RAM Servo Gains / Envelope** | Undesired acoustic hum or Experimental `Kp`/`LESO` trial | `SET_FOC_KINEMATICS_ENVELOPE ENABLE=0` + `MOTOR_INIT` (or `24 V` power-cycle; RAM writes never touch `0x0802_2C00` Flash) | `< 3 s` |
| **Host K2OS Image (`Slot A` ↔ `Slot B`)** | Any host daemon regression after `deploy-os` | One-shot trial reverts automatically on reboot; after `--persist-only`, point `fw_setenv boot_normal "$(fw_printenv -n boot_safe)" && reboot` | `~25 s` |
| **Instant Emergency `24 V` Power Kill (`PE12` / `GPIO 140`)** | Any unexpected motor noise, stall, or comms hang during Stage 4–5 | Write `1` to `/sys/class/gpio/gpio140/value` (`PE12`, active-LOW) over SSH (or flip mains switch) to cut `24 V` MCU rail power in `< 1 ms`; cycling `1 → sleep 4 → 0 → sleep 3` recovers hung MCUs (for normal valid-app `022` DFU, use warm `k2klippy enter-022-boot` + `k2busd dfu ...`) | `< 1 ms` |
| **Motor MCU Firmware (`k2foc-fw` → Stock `mot2_002_081`)** | Any motor-MCU anomaly during Stage 3–5 | Stop motion (`M84` + `M400`), stop `k2host`, inspect stock `.bin` (`k2busd dfu inspect <stock.bin> --expected-variant 023|022 --allow-stock-rollback`), then flash `mot0_023_C30-mot2_002_081.bin` (`X/Y/Z/Z1` via `k2busd dfu flash-023 ... --addr 0x81..0x84 --enter-boot --allow-stock-rollback --execute`, omitting `--verify-wake` on multi-drop `/dev/ttyS5`, verifying returned `UID`, one motor per `k2host` restart window, exact `128`-B auto chunks from `0xE0`; never omit `--enter-boot` within `< 5 s` of a `gpio140` cold boot, and cycle `gpio140` `1 → 4 s → 0 → 1 s` after flashing if any stock peer shares `/dev/ttyS5`) or `mot0_022_C30-mot2_002_081.bin` (`E` via warm `k2klippy enter-022-boot` + `k2busd dfu flash-022 ... --wait-boot-ms 3000 --allow-stock-rollback --execute`, `256`-B sectors from `0xC0 0x3F`, `0x05FA → 0x02FD` exit), restart `k2host`, and run `MOTOR_INIT` (`0x0802_2B00` & `0x0802_2C00` factory calibration remain untouched) | `~15 s / motor` |
