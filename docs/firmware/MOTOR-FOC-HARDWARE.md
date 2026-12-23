# K2 / K2 Plus FOC Servo Hardware, Pinout & Open-Source Porting Specification

Clean-room hardware interoperability datasheet for the closed-loop Field-Oriented Control (FOC) stepper-servo backpack boards used on the **Creality K2 (`F021`)**, **K2 Pro (`F012`)**, and **K2 Plus (`F008`)** (`X`, `Y`, `Z`, `Z1`, and `E`).

> **Provenance:** Derived strictly from factual hardware register initialization (`RCC`, `GPIO`, `AFIO`, `TIM`, `ADC`, `DMA`, `SPI`, `USART`, `EXTI`, `FLASH`), vector-table layout, and supervised live RS485 telemetry verification on owned K2 Plus (`F008` / `CR0CN240319C13`) hardware. Zero proprietary source code or binary images are included. See [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md) for the host-side RS485 wire protocol, [MOTOR-FOC-KINEMATICS-INTEGRATION.md](MOTOR-FOC-KINEMATICS-INTEGRATION.md) for the `#![no_std]` Rust FOC & `k2klippy` kinematics co-design architecture, and [MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md) for the staged `Stage 0..5` bench & in-printer hardware commissioning runbook.

---

## 1. Silicon Architecture (`C30` = WCH `CH32V303` RISC-V, Not ARM/STM32)

Despite sharing an STM32-style `0x4000_0000` peripheral bus layout, the K2 series closed-loop motor backpacks (and `C03` motorized belt tensioners) are **not** STM32/GD32 ARM Cortex-M boards and share **zero hardware or firmware lineage** with hobbyist closed-loop drivers such as the BigTreeTech S42B/S42C:

| Sub-Board | Creality Tag | MCU Silicon | Core / ISA | Clock | Flash / SRAM | Role |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **NEMA17 Axis Servos (`X`, `Y`, `Z`, `Z1`)** | `mot*_021_C30` / `mot*_023_C30` | **WCH `CH32V303CBT6`** (48-pin) | **QingKe V4F** 32-bit RISC-V (`RV32IMACFXW`, hardware `float32` FPU) | `12.0 MHz` HSE × `12` PLL = **`144.0 MHz`** | `128 KiB` zero-wait Flash (`256 KiB` physical) / **`20 KiB` zero-wait SRAM (`0x2000_0000..0x2000_5000`, `sp = 0x20005000`)** | 2-phase 50-pole-pair FOC (`50 mΩ` shunts, `4.0 A` cont / `5.5 A` FWC) |
| **Extruder Pancake Servo (`E`)** | `mot*_022_C30` | **WCH `CH32V303CBT6`** (48-pin) | **QingKe V4F** 32-bit RISC-V (`RV32IMACFXW`, hardware `float32` FPU) | `12.0 MHz` HSE × `12` PLL = **`144.0 MHz`** | `128 KiB` zero-wait Flash (`256 KiB` physical) / **`20 KiB` zero-wait SRAM (`0x2000_0000..0x2000_5000`, `sp = 0x20005000`)** | 2-phase 50-pole-pair FOC (**`20 mΩ` shunts**, `2.5 A` cont, `FWC` off) |
| **Auto Belt Tensioners (`0x21`, `0x22`)** | `bet0_023_C03` | **WCH `CH32V003`** | **QingKe V2A** 32-bit RISC-V (`RV32EC`) | `24 MHz` HSE × `2` PLL = **`48 MHz`** | `16 KiB` Flash / `2 KiB` SRAM | Strain-gauge belt tensioner (`140 N`, see [BELT-TENSIONER-HARDWARE.md](BELT-TENSIONER-HARDWARE.md)) |
| **Mainboard & Toolhead MCUs** | `mcu0_*_G32` / `noz0_*_G30` | **GigaDevice `GD32F303`** | ARM **Cortex-M4F** | `120 MHz` | `256–512 KiB` Flash / `48–64 KiB` SRAM | Klipper step generation, heaters, HX711, `transparent_send` |

### Key QingKe V4F Silicon & Startup Details
- **Vendor CSRs configured at reset:**
  - `corecfgr` (`CSR 0xBC0`) = `0x1F` (pipeline & branch-prediction tuning).
  - `intsyscr` (`CSR 0x804`): stock `mot2_002_081` sets `0x0B` (`HWSTKEN | INESTEN | PMTCFG=2`); pure-Rust `k2foc-fw` sets **`0x00`** (standard software RISC-V ABI prologue/epilogue + non-nested atomic `TIM1_UP` / `EXTI9_5` ISR execution, eliminating QingKe V4F hardware-FPU stack-nesting hazards).
  - `mstatus` (`CSR 0x300`) |= `0x6088` (`FS = 0b11` enabling hardware single-precision FPU + `MPIE` + `MIE`).
  - `mtvec` (`CSR 0x305`) = `0x0000303B` (`base = 0x00003038`, Mode `3` = absolute 32-bit handler pointer table).
- **Interrupt Controller & SysTick:** WCH **PFIC** at `0xE000E000` and **QingKe V4 64-bit `STK` (SysTick)** at `0xE000F000` (distinct from ARM Cortex-M's `0xE000E010`), plus factory die-temperature calibration `TS_CAL` at `0x1FFFF720` and 96-bit unique ID `U_ID` at `0x1FFFF7E8..0x1FFFF7F3`.
- **Custom Compressed Instructions (`XW`):** Firmware uses WCH's 16-bit compressed byte/halfword extension (`-march=rv32imacfxw`: `c.lbu`, `c.lhu`, `c.lh`, `c.sb`, `c.sh`). Standard upstream Rust (`riscv32imafc-unknown-none-elf`) and mainline GCC (`-march=rv32imafc -mabi=ilp32f`) run natively on the same core without requiring `XW`.

---

## 2. Critical Hardware Variant Split: `021/023` (NEMA17) vs. `022` (Extruder)

> [!CAUTION]
> **Current-Sense Shunt Scaling Hazard (`2.5×` difference):** The extruder backpack PCB (`022`) populates **`20 mΩ` (`0.02 Ω`)** current-sense shunts, whereas the X, Y, Z, and Z1 NEMA17 backpack PCBs (`021` / `023`) populate **`50 mΩ` (`0.05 Ω`)** shunts (both feeding `20.0 V/V` current-sense amplifiers into `3.3 V` 12-bit ADCs). Flashing a `50 mΩ` current scale onto the `20 mΩ` extruder board (or vice versa) mis-scales phase currents by **`2.5×`**. Always distinguish the board type (e.g., via startup phase-resistance $R$ measurement or stored `0x0802_2C00` metadata) before enabling PWM outputs.

| Parameter | ID | **`021 / 023` (X, Y, Z, Z1 — NEMA17)** | **`022` (Extruder E — NEMA14 Pancake)** | Live-Verified on K2 Plus (`F008`) |
| :--- | :--- | :--- | :--- | :--- |
| **Shunt Resistance (`R_shunt`)** | `0x1e` *(readable)* | **`0.05 Ω` (`50 mΩ`)** → `1.00 V/A` (`0.806 mA/LSB`) | **`0.02 Ω` (`20 mΩ`)** → `0.40 V/A` (`2.014 mA/LSB`) | Live `X/Y/Z = 0.05 Ω`, `E = 0.02 Ω` |
| **Current Amp Gain (`amp_gain`)** | `0x1c` *(readable)* | `20.0 V/V` (`±1.65 A` around `1.65 V` mid) | `20.0 V/V` (`±4.125 A` around `1.65 V` mid) | Live `X/Y/Z/E = 20.0 V/V` |
| **Nominal Phase Resistance (`motor_R`)** | `0x29` | **`0.78 Ω`** | **`2.00 Ω`** | Live `X/Y/Z/Z1 = 0.78 Ω`, `E = 2.00 Ω` |
| **Nominal Phase Inductance (`motor_L`)** | `0x2a` | **`1.40 mH`** (`0.0014 H`) | **`1.20 mH`** (`0.0012 H`) | Live `X/Y/Z/Z1 = 1.4 mH`, `E = 1.2 mH` |
| **Back-EMF Constant (`motor_Ke`)** | `0x2b` | **`0.098676 V/(rad/s)`** | **`0.046300 V/(rad/s)`** | Live `X/Y/Z/Z1 = 0.09868`, `E = 0.0463` |
| **Default `phase_order_invert`** | `0x0a` | `0` (`+1`) | `1` (`-1`) | Live `X/Y/Z/Z1 = 0`, `E = 1` *(per-motor factory cal)* |
| **Calibration Alignment Voltage (`ud_cal`)** | `0x14` / `0x17` | `0.15 V` | `0.06 V` | Scales open-loop alignment current ($u_d / R$) |
| **Position Loop `Kp`** | `0x46` | `300.0` *(K2 Plus overrides X/Z/Z1 to `100.0`)* | `150.0` | Live verified (`MOTOR_PARAM_STATUS`) |
| **Speed Loop `Kp` / `Ki` / `Kc`** | `0x56..0x59` | `0.028` / `6.0` / `0.5` *(Z/Z1: `0.035` / `2.0`)* | `0.15` / `35.0` / `0.3` | — |
| **Speed Loop `FAL` Enable** | `0x5e` | **`0` (OFF — never enable on X/Y!)** | `1` (`a = 0.8`, `zoom = 0.1`) | Stock extruder default has `FAL` on; X/Y lock up idle if set |
| **Current Loop `Kp` / `Ki` / `Kc`** | `0x66..0x69` | `2.5` / `200.0` / `0.5` | `0.6` / `200.0` / `0.3` | Matched to $L/R$ electrical pole |
| **Field Weakening (`fwc.en` / `I_max` / `wm_base`)** | `0x7a..0x7f` | **`1` (ON) / `5.5 A` / `120.0 rad/s`** | **`0` (OFF) / `2.5 A` / `100.0 rad/s`** | Live `-0.213 A` $i_d$ verified @ `138 rad/s` on `0x82` |
| **Continuous Overcurrent Limit** | `0xb4` / `0xb5` | **`4.0 A` for `1.0 s`** | **`2.5 A` for `6.0 s`** | Clear time `0xe3 = 0.5 s` |
| **Overspeed Limit** | `0xb6` / `0xb7` | **`314.16 rad/s` (`3000 RPM`) for `0.1 s`** | **`104.72 rad/s` (`1000 RPM`) for `0.1 s`** | — |
| **Position Tracking Error Trip** | `0xbb` / `0xbc` | **`0.30 rad` (`17.2°`) for `0.01 s`** *(K2 Plus: `0.1 s`)* | **`999.0 rad` (disabled) for `1.0 s`** | Extruder disables tracking trip so nozzle clogs skip safely |

---

## 3. Complete `CH32V303CBT6` Pinout & Peripheral Map

All 22 active pins fit within the 48-pin **`CH32V303CBT6`** (`LQFP48` / `CBU6` `QFN48`) package footprint:

| Pin | GPIO Mode | Peripheral / IRQ | Direction | Signal & Hardware Function |
| :--- | :--- | :--- | :--- | :--- |
| **`PA0`** | `Out_PP` (`50 MHz`, strictly `LOW`) | Software GPIO | Out | **`MT6826S` MTP Programming / Aux Control** — kept strictly `LOW` in normal runtime operation (`C30` uses an auto-direction RS485 transceiver with zero GPIO `DE/~RE` toggling) |
| **`PA1`** | `AIN` (Analog) | **`ADC2_IN1`** (Rank 2, `239.5` cyc) | In (Analog) | **24 V Motor Supply Bus Sense (`Vbus`)** — voltage divider gain **`11.234×`** (`Vbus = raw * (3.3 / 4096) * 11.234`; ~`24.68 V` nominal) |
| **`PA2`** | `AIN` (Analog) | **`ADC2_IN2`** (Rank 1, `28.5` cyc) | In (Analog) | **Phase B Current Shunt (`Ib`)** — sampled simultaneously with `PA3` (`ADC_Mode_RegSimult`) |
| **`PA3`** | `AIN` (Analog) | **`ADC1_IN3`** (Rank 1, `28.5` cyc) | In (Analog) | **Phase A Current Shunt (`Ia`)** — sampled simultaneously with `PA2` (`ADC1` Ranks 2 & 3 sample internal `TempSensor` ch `16` and `Vrefint` ch `17`) |
| **`PA4`** | `Out_PP` (`50 MHz`, idle `HIGH`) | Software CS (`GPIOA->BCR/BSHR`) | Out | **`SPI1_NSS` (Encoder Chip Select, Active-LOW)** |
| **`PA5`** | `AF_PP` (`50 MHz`) | **`SPI1_SCK`** (`PCLK2 / 16 = 9.0 MHz`) | Out | **Magnetic Encoder SPI Clock** |
| **`PA6`** | `IPU` (Pull-Up) | **`SPI1_MISO`** | In | **Magnetic Encoder SPI Data Out (`MISO`)** |
| **`PA7`** | `AF_PP` (`50 MHz`) | **`SPI1_MOSI`** | Out | **Magnetic Encoder SPI Data In (`MOSI`)** |
| **`PA8`** | `AF_PP` (`50 MHz`) | **`TIM1_CH1`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 1 (Phase A+)** — 4-PWM full-bridge input (`ARR = 2520`, `PSC = 0`) |
| **`PA9`** | `AF_PP` (`50 MHz`) | **`TIM1_CH2`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 2 (Phase A-)** |
| **`PA10`** | `AF_PP` (`50 MHz`) | **`TIM1_CH3`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 3 (Phase B+)** |
| **`PA11`** | `AF_PP` (`50 MHz`) | **`TIM1_CH4`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 4 (Phase B-)** |
| **`PA13`** | Default Debug (`SDI`) | **WCH 2-Wire `SWDIO`** *(not remapped)* | Bi-dir | **WCH-LinkE 2-Wire SDI Debug / Programming Data** (left active in firmware!) |
| **`PA14`** | Default Debug (`SDI`) | **WCH 2-Wire `SWCLK`** *(not remapped)* | In | **WCH-LinkE 2-Wire SDI Debug / Programming Clock** |
| **`PB3`** | `Out_PP` (boot `LOW`; temp `IN` on `0x0e`) | Software GPIO | Bi-dir | **`STALL / FAULT` Endstop Output** to mainboard (`PB11`/`PB12`/`PB13`/`PA10`/`nozzle:PB12`); briefly switched to input during `0x0e 0x01` wake |
| **`PB4`** | `IPU` (Pull-Up) | **`TIM3_CH1`** (`GPIO_PartialRemap_TIM3`) | In | **`STEP` Pulse Input** — clocks `TIM3->CNT` directly in hardware (`0` CPU interrupts per step!) + `2 × STEP` wake address strap |
| **`PB5`** | `IPU` (Pull-Up, fail-safe OFF) | Polled in `TIM1_UP` ISR (`k2foc-fw`) / `main()` (`stock`) | In | **Hardware `~ENABLE` (`~EN`) Input (Active-LOW)** — `0` = energized (latches current encoder angle as zero tracking error on `1 → 0` edge), `1` = bridges disabled/coasting (`IPU` ensures open/unplugged harness defaults safely to `HIGH` = OFF; `k2foc-fw` forces `PB9 = LOW` inside the `28.571 kHz` `TIM1_UP` ISR within `≤ 35 µs`) |
| **`PB8`** | `IPU` (Pull-Up) | **`EXTI8` (`EXTI9_5_IRQn`, `mtvec[39]`)** | In | **`DIR` Direction Input** — edge ISR sets `TIM3->CTLR1.DIR` (`PB8 == HIGH` counts **UP** `DIR = 0` when `motion_dir > 0`, `PB8 == LOW` counts **DOWN** `DIR = 1`) + `1 × DIR` wake address strap |
| **`PB9`** | `Out_PP` (`50 MHz`) | Software GPIO | Out | **H-Bridge Gate-Driver `ENABLE / ~SLEEP` Output** (`1` = power stage active, `0` = power stage disabled) |
| **`PB10`** | `AF_PP` (`50 MHz`) | **`USART3_TX`** (`DMA1_Channel2`) | Out | **RS485 `230,400` (boot) / dynamic `625,000` / `1,250,000` 8N1 Transmit** (`0x0D` dynamic baud + `10.0 s` deadman auto-revert; `PB10` held `OUT_PP HIGH` during glitch-free `BRR` switches) |
| **`PB11`** | `IPU` (Pull-Up) | **`USART3_RX`** (`DMA1_Channel3` + `IDLE`) | In | **RS485 `230,400` / `625,000` / `1,250,000` 8N1 Receive** (stock: `100 B` non-circular DMA; `k2foc-fw`: **`256 B` circular DMA ring**) |
| **`PC13`** | `Out_PP` | Software GPIO | Out | **Onboard Status Heartbeat LED** |
| **`PD0` / `PD1`** | Crystal Oscillator | **`OSC_IN` / `OSC_OUT`** | Analog | **`12.000 MHz` External `HSE` Crystal** (`PLL = HSE × 12 = 144 MHz`, `PCLK2 = 144 MHz`, `PCLK1 = 72 MHz`, `ADCCLK = PCLK2 / 8 = 18 MHz`) |

### Hardware `STEP`/`DIR` Zero-Interrupt Counting Trick
Instead of firing a CPU interrupt on every `STEP` edge (which would consume heavy CPU bandwidth during `500–800 mm/s` CoreXY sprints), the board routes **`STEP` (`PB4`) into `TIM3_CH1` External Clock Mode 1** (`PartialRemap_TIM3`, digital input filter `IC1F = 4`) and **`DIR` (`PB8`) into `EXTI8`**. `TIM3->CNT` accumulates pulses purely in silicon, and the CPU only services an `EXTI9_5` interrupt when `DIR` changes direction to toggle `TIM3` between up-counting and down-counting.

With `step_subdivision = 16` (`200 × 16 = 3,200` microsteps/rev) and `singleturn_control_mode = 1` (`ID 7`), both `step_pulse_cnt` (`0..3199`) and mechanical angles (`[0, 2\pi)`) wrap cleanly modulo **one motor revolution** (`40.000 mm` on the live-verified **20-tooth GT2** XY pulleys, i.e., `12.500 µm / microstep`).

---

## 4. Power Stage, Analog Scaling & `MT6826S` / `MT6835` SPI Encoder

### 4-PWM Power Stage & Current/Voltage Conversion
- **PWM Timer (`TIM1`):** Center-Aligned Mode 1 (`TIM_CounterMode_CenterAligned1`), `pwm_period_s = 35 µs` (**`28.571 kHz`** PWM carrier, `ARR = 0.5 × 35 µs × 144 MHz = 2,520`, `PSC = 0`).
- **4-PWM Modulation (`PA8..PA11`):** Drives four half-bridge logic inputs (`TIM1_CH1..CH4`) using **unipolar slow-decay clamping (`[ARR, ARR - |d|]` / `[ARR - |d|, ARR]`, neutral `[2520, 2520, 2520, 2520]`)** into dual H-bridge pre-drivers/ICs so `TIM1` valley (`CNT = 0`) holds `(1, 1)` across the full low-side shunt ADC sampling window with zero `(0, 0)` High-Z crossover distortion.
- **Synchronized Dual-ADC Sampling (`TIM1_TRGO = Update` → `TIM1_UP_IRQn`):**
  - At startup (with `PB9 = LOW` and neutral PWM / zero phase current), the firmware averages raw 12-bit ADC samples on `PA3` (`ADC1_IN3`) and `PA2` (`ADC2_IN2`), validating that both zero-current midpoints sit strictly within `1900..=2196` LSB (`1.53..1.77 V`) with `<= 96` LSB peak-to-peak ripple before arming.
  - **Inverted PCB Shunt Sense Polarity (`(offset - raw)`, independent of `motion_dir`):** On the `C30` PCB, positive motor winding current drives the `20.0 V/V` current-sense op-amp *below* its `1.65 V` midpoint (`cs->sign = -1` unconditionally, while `phase_order_invert` `0x0A` flips Phase B in Inverse Park):
    $$I_A = \frac{(\text{offset}_A - \text{ADC1\_IN3}) \cdot 3.3\text{ V}}{4096 \cdot R_{\text{shunt}} \cdot 20.0}, \qquad I_B = \frac{(\text{offset}_B - \text{ADC2\_IN2}) \cdot 3.3\text{ V}}{4096 \cdot R_{\text{shunt}} \cdot 20.0}$$
    giving **`0.8057 mA / LSB`** (`±1.65 A` around a `1.65 V` midpoint for low-noise CoreXY/Z microstepping, where typical motion/stall currents are `0.05–0.70 A`) on `50 mΩ` `021/023` boards, and **`2.014 mA / LSB`** (`±4.125 A` around a `1.65 V` midpoint for `2.5 A` high-torque extrusion peaks) on `20 mΩ` `022` extruder boards. Both `amp_gain` (`0x1c`) and `R_shunt` (`0x1e`) can be queried live over RS485 via opcode `0x06`.
  - DC supply bus voltage on `PA1` (`ADC2_IN1`):
    $$V_{\text{bus}} = \text{ADC2\_IN1} \cdot \frac{3.3\text{ V}}{4096} \cdot 11.234 \quad (\approx 9.050\text{ mV / LSB}, \text{ max } 37.07\text{ V})$$
  - Die temperature (`ADC1_IN16`) uses WCH's factory `TS_CAL` calibration word at `0x1FFFF720`.

### MagnTek `MT6826S` / `MT6835` 15-Bit Magnetic Shaft Encoder (`SPI1`)
The shaft sensor on `SPI1` (`PA4` manual CS, `PA5` SCK @ `9.0 MHz` = `PCLK2 / 16`, `PA6` MISO, `PA7` MOSI, `8-bit` frames) speaks the **MagnTek `MT6826S` / `MT6835`** 4-bit-command + 12-bit-address register protocol:
- **Fast Burst Angle Read (`[0x30, 0x03, 0x00, 0x00]`):** Opcode `0x3` (`Read`) starting at register `0x003` (`Angle[15:8]`, `Angle[7:0]`), shifted right by 1 bit (`>> 1`) to yield a **15-bit (`0..32,767` counts/rev = `1.2207 µm` linear resolution on a 20T GT2 pulley)** mechanical shaft angle.
- **Register Write (`0x60 | addr[11:8], addr[7:0], data`)** & **Self-Calibration Status Poll (`[0x31, 0x13, 0x00]` → reg `0x113`)**.
- **On-Die Encoder EEPROM Burn (`[0xC0, 0x00, 0x00]` + `6,000 ms` wait):**
  > [!TIP]
  > **Major Simplification for Open-Source Firmware:** Factory command `0x03` (`encoder_calibrate_official`) spins the motor at constant open-loop voltage while the **MagnTek encoder IC itself** computes its harmonic eccentricity/non-linearity lookup table and burns it permanently into the **encoder IC's own non-volatile EEPROM** (`0xC0`). Even if you completely replace the `CH32V303` MCU firmware, raw `SPI1` reads from `0x003..0x004` remain **hardware-linearized in the sensor**—custom firmware only needs the scalar electrical zero offset (`elec_offset`) and `phase_order_invert`!

---

## 5. Control Loop Architecture (`28.57 kHz` Inner / `7.14 kHz` Outer)

```mermaid
flowchart LR
  STEP["PB4 STEP (TIM3 HW Counter) + PB8 DIR (EXTI8)"] --> POS["Position P + TD (fhan) (7.143 kHz / 140 us)"]
  POS --> SPD["Speed PI + Kc + LESO (ADRC Observer: wp=4000, ws=4000, wd=400, b0k=1)"]
  SPD --> iqref["iq_ref [A]"]
  FWC["Field Weakening (|wm| > 120 rad/s, I_max = 5.5 A)"] --> idref["id_ref <= 0 [A]"]
  ENC["MT6826S/35 15-bit SPI1 (50 Pole Pairs)"] --> PARK["2-Phase Park (ia=iA, ib=iB -> id, iq)"]
  ADC["ADC1 (PA3 Ia) + ADC2 (PA2 Ib) @ 28.571 kHz"] --> PARK
  idref --> CUR["d-q Current PI + omega*L Decoupling + R*i Feedforward (28.571 kHz / 35 us)"]
  iqref --> CUR
  PARK --> CUR
  CUR --> IPARK["Inverse Park + 2-Phase SVPWM (PA8..PA11 TIM1_CH1..4)"]
```

- **2-Phase Orthogonal Simplification:** Because a 2-phase hybrid stepper (`50` pole pairs, `1.8°` full step) already has physically orthogonal $90^\circ$ windings, no 3-phase Clarke transform is required: $i_\alpha = I_A$ and $i_\beta = I_B$, rotating directly via $\theta_e = 50 \cdot \theta_m - \theta_{\text{offset}}$ into $(i_d, i_q)$.
- **High Electrical Frequency (`2.4+ kHz`):** At `300 rad/s` mechanical (`~955 mm/s` belt speed), electrical angular velocity is $\omega_e = 50 \times 300 = 15,000\text{ rad/s}$ (`2,387 Hz`). Running the inner current loop and `TIM1` SVPWM at **`28.571 kHz` (`35 µs`)** provides ~12 PWM updates per electrical cycle, while `en_ffd_uduq = 1` cancels cross-coupling ($-\omega_e L i_q$ on $u_d$, $+\omega_e (L i_d + \psi_m)$ on $u_q$).
- **Field-Weakening Control (`FWC`):** On a `24 V` supply, back-EMF $50 \cdot \psi_m \omega_m = K_e \omega_m$ plus $\omega_e L i_q$ inductive drop saturates voltage above `120 rad/s` (`~382 mm/s` single-belt speed, reached during `~270+ mm/s` `45°` diagonal moves). Above `wm_base = 120 rad/s`, `FWC` injects speed-scheduled negative $i_d$ (`-0.012 A/(rad/s)`, live-measured at `id = -0.213 A` during `620 mm/s` diagonal travel at `138.1 rad/s`) within `I_max = 5.5 A` vector magnitude; `k2foc-fw` also engages pure voltage-ellipse protection (`id_volt`) smoothly above `0.75 * wm_base` (`90 rad/s` on `023`) to prevent `100%` modulation clipping during `800 mm/s` acceleration, paired with `1.5 * INNER_LOOP_DT_S` (`52.5 µs`) Inverse-Park `TIM1` shadow-register phase-lead compensation.
- **Outer Position/Speed + ADRC (`7.143 kHz` / `140 µs`, 1:4 decimation):** Combines proportional position feedback (`Kp = 300` or `100`) with velocity + decoupled inertial acceleration feedforward (`en_ffd_idiq = 1`, `4`-tick `560 µs` exact-crystal `TIM3` velocity window on polled hardware, and `0x74` `leso_b0k` scaling both `b0 = (Ke / J_rotor) * b0k` and `ffd_total_inertia_kg_m2 = J_rotor / b0k`) and a Gao-parameterized **Linear Extended State Observer (`LESO`: discrete `w_pos <= 0.21 / dt_s = 1,500 rad/s` `MT6826S`-latency-safe ceiling so host overrides `ws = 3,200..4,000 rad/s` never excite the `~268 Hz` torsional limit cycle)**. Note that the biquad speed notch filters (`0x92..0x9d`) and 3-harmonic cogging ripple compensator (`0x9e..0xa7`) are compiled in but disabled (`en = 0`) across all stock K2/K2 Plus profiles.

---

## 6. Flash Memory Map, `+0x200` Image Header & Factory Calibration Layout

The `CH32V303` physical flash (`0x0800_0000`, zero-wait I-Code aliased at `0x0000_0000`) is partitioned into four regions:

| Flash Address (I-Code Alias) | Size | Contents & Porting Rules |
| :--- | :--- | :--- |
| `0x0800_0000 .. 0x0800_2FFF` (`0x0000..0x2FFF`) | **`12 KiB`** | **Factory Bootloader** — on `021/023` axis boards (`mcu_util_485`, `230,400` 8N1), `0x0B 0x00` triggers an immediate IWDG reset (`0 B` reply; `550..650 ms` boot), then `0xFD 0xA1` returns 14 B `[0x02, 0x01, uid12]`, `0xFD 0xA0` replies from `dfu_addr` (e.g. `0x85`), and `opcode 0xF0` IAP serves `[0x00]` version (`mot0_023_C30-...`), `[0x03]` signed sector code (`0xE0` = `-32` → `128 B` chunks), `[0x01]` update req, raw `u32` len, raw chunks → `0x75`/`0x20`, `[0x02]` start app (`0x06` private flash erase is CFS-only and never sent to motors). On `022` extruder boards (`mcu_util`, `115,200` 8N1 via `nozzle_mcu` `0x04FB` bootloader transparent bridge), warm entry uses `k2klippy enter-022-boot` (`0x81 [0x00, 0x0B, 0x00]` + immediate Klipper `reset` to `nozzle_mcu`, no `gpio140` cut); `nozzle_mcu` replies 1-byte `0x75` (`[0x03, 0xFC]` → `[0x02, 0xFD]` = `+2` → `2,048 B`), then inside `0x04FB`, `022` needs `0x75` priming after its `~1.1–1.5 s` boot before replying to `[0x00, 0xFF]` (25 B ASCII + `~sum`) and `[0x03, 0xFC]` (`[0xC0, 0x3F]` = `-64` → `256 B` sectors + `~sum`), exiting via stock `mcu_update` `-n`/`-e`/`-s` (`0x05FA` → `0x02FD`, never sending `0x02FD` inside `0x04FB`). **Signed sector-size rule** (`mcu_util @ 0x110e4`, `mcu_util_485 @ 0x1520c/0x15500`): `s = code as i8; s > 0 => s * 1024 B`, `s < 0 => (-s) * 4 B`. **Preserve untouched** so stock `mot*_C30-*.bin` can always be restored. |
| `0x0800_3000 .. 0x0802_27FF` (`0x3000..0x227FF`) | **`126 KiB` ceiling** (`k2foc-fw` caps at `120 KiB` = `0x0802_0FFF`) | **Application Firmware** (stock `mot2_002_081` is `113.7 KiB`; pure-Rust `k2foc-fw` is **`~51 KiB`** (`52,136 B` stamped), ending near `0x0800_FBA8` with a **`>77 KiB` guard band** below `0x0802_2B00` and `0x0802_2C00`). Entry `+0x000` is `.option norvc` `jal x0, _reset` + `12 × nop` + `ebreak`; `+0x038` (`0x3038`) is the `114`-entry Mode-3 `mtvec` table; `+0x200` (`0x3200`) holds the `18`-byte `#pragma pack(1)` image header (**no cryptographic signature**). |
| `0x0802_2B00 .. 0x0802_2BFF` (`0x22B00..0x22BFF`) | **`256 B`** *(top quarter of `1 KiB` erase page `0x0802_2800`)* | **Factory Production Identity Block** — `+0x00` `u16` magic `0x5A5A`, `+0x0C..+0x14` `8-byte` `dev_uuid` (returned by `opcode 0x12`), `+0x8E` `u16` byte-sum over `[0x00..0x8E)`. **Never extend application images past `0x0802_2800`**; on fresh bench chips without `0x5A5A`, `k2foc-fw` deterministically folds the `96-bit` silicon `U_ID` at `0x1FFF_F7E8..0x1FFF_F7F3`. |
| `0x0802_2C00 .. 0x0802_2FFF` (`0x22C00..0x22FFF`) | **`1 KiB`** (`~262–280 B` packed params) | **Factory Calibration & Persisted Parameters Page** (`flash_param_version = 0x0249` on `mot2_002_077` or `0x024B` on `mot2_002_081`). Read-only in `k2foc-fw` (`opcode 0x07` rejected; zero Flash unlock/erase/write instructions compiled in). |

### Exact `+0x200` (`0x0800_3200`) `#pragma pack(1)` Bootloader Image Header & `opcode 0x0B` Re-Entry
- **`+0x200 .. +0x20C` (`12 B`):** ASCII firmware version tag (`k2foc_03_023` / `k2foc_03_022`, returned verbatim by `opcode 0x0F`).
- **`+0x20C .. +0x20E` (`u16` LE):** MSB-first **`CRC-16/BUYPASS`** (`poly = 0x8005`, `init = 0x0000`, non-reflected, `xorout = 0x0000`) computed over the full `.bin` image with all 6 bytes **`[+0x20C .. +0x212)` (`app_crc16` + `app_len`) zeroed** — verified 100% across all 26 stock Creality OTA `.bin` images and stamped post-`objcopy` by [`tools/motor/k2foc_image.py`](../../tools/motor/k2foc_image.py).
- **`+0x20E .. +0x212` (`u32` LE, unaligned `#pragma pack(1)`):** Exact `.bin` byte length (`mcu_util_485` / `mcu_util` streams `.bin` files verbatim).
- **`+0x212 .. +0x220` (`14 B`):** Zero padding before executable `.text` resumes at `+0x220` (`0x0000_3220`).
- **Flash-Free `opcode 0x0B` (`00 0b 00`) Bootloader Re-Entry, `45 s` Comms-Deadman & `PE12` Hardware Power Kill:** When stationary (`PB9` off or `|spd| <= 0.5 rad/s`), unicast `opcode 0x0B` with sub-byte `0x00` (`00 0b 00`; CFS broadcast `0xFF [0x00, 0x0B, 0x01]` is ignored) disables `PB9` and `TIM1.MOE`, writes `0x8567` (`u16`) to SRAM **`0x2000_1EC0`** (without touching Flash), waits for `IWDG_STATR` (`PVU|RVU == 0`), and forces a fast `~6.4 ms` `IWDG` reset (`PR=0, RLR=1`) into the `12 KiB` factory bootloader. In addition:
  1. `k2foc-fw` keeps `0x2000_1EC0 = 0x8567` armed across boot until `>= 256` `TIM1_UP` ticks, `>= 1` valid **unicast** RS485 request, and `>= 1` transmitted RS485 reply are confirmed — and if bilateral unicast comms do not succeed within **`45.0 s`** of boot (`BOOT_COMMS_DEADMAN_TICKS = 1,285,714`), `k2foc-fw` automatically falls back into the factory DFU bootloader so a bus/protocol regression can never strand an in-printer MCU without SWD.
  2. Both `_k2foc_fault_trap` (including unused Mode-3 vector slot `#14`) and `#[panic_handler]` immediately cut `PB9`/`TIM1`, stamp `0x8567`, and trigger `IWDG` reset into DFU. `k2foc-fw/memory.x` restricts `.data`/`.bss`/stack to `0x2000_2000..0x2000_5000` (`12 KiB` slice inside the `20 KiB` zero-wait SRAM configuration) so `0x2000_1EC0` is strictly isolated.
  3. On the K2 Plus host SoC (Allwinner `T113-S4`), **`PE12` (`Linux sysfs GPIO 140`, active-LOW: `0` = `24 V` ON, `1` = `24 V` OFF)** switches downstream MCU `24 V` power (`mcu0`, `noz0`, and `022`), providing a `< 1 ms` software emergency power kill and recovery path over SSH (for normal valid-app `022` bootloader entry, use warm `k2klippy enter-022-boot` without cutting `gpio140`, because a cold `gpio140` cycle boots valid-app `022` straight into its app and clears `0x2000_1EC0`).

### Exact `0x0802_2C00` (`0x0249` & `0x024B`) Factory Calibration Byte Offsets & Read-Only Diagnostics
Live K2 Plus units ship with two factory calibration page versions sharing identical `0x00..0x2B` header/motor-calibration offsets:
- **`+0x000` (`ID 0x00`, `u16`):** `flash_param_version` — **`0x0249`** (`585`, `mot2_002_077`, live-observed on `Y`, `Z`, `Z1`, `E`) or **`0x024B`** (`587`, `mot2_002_081`, live-observed on `X`).
- **`+0x002` (`ID 0x01`, `u16`):** Board code (`0x4286` on live Creality `022`/`023` silicon; synthetic bench images may stamp `0x5B25`).
- **`+0x018` (`ID 0x09`, `f32`):** **`elec_offset` stored in `15-bit` `MT6826S` encoder counts per electrical cycle (`0 .. 655.36`, where `32768 / 50 = 655.36` counts = $2\pi$ electrical radians — NOT degrees!)** — multiply by $50 \cdot 2\pi / 32768 \approx 0.009587380\text{ rad/count}$! (Values above `360.0` such as `+482.09` and `+458.28` occur routinely on live K2 Plus axes because the range is `[0, 655.36)` counts.)
- **`+0x01C` (`ID 0x0A`, `i16`):** `phase_order_invert` (`0` = normal, `1` = inverted)
- **`+0x02E` (`ID 0x15`, `f32`):** `motion_dir` (`+1.0` or `-1.0`)
- **`+0x036` (`ID 0x19`, `f32`):** `elec_offset_err_deg`
- **`+0x03E` (`ID 0x1C`, `f32`):** `driver_board_amp_gain` (`20.0 V/V`)
- **`+0x042` (`ID 0x1E`, `f32`):** **`driver_board_R_of_current_sample_ohm`** (`0.05 Ω` on `021/023` NEMA17 vs. `0.02 Ω` on `022` extruder — checked by `k2foc-fw` *before* energizing coils, followed on first `PB5 = LOW` enable by a `384`-tick (`13.44 ms`) two-point differential $u_d / i_d$ phase-resistance gate (`0.70 → 1.25 V` on `023`, `0.80 → 1.50 V` on `022`) with angle-locked `0.014 * Vbus` deadtime pre-comp and `probation_vmax_v()` positive-work probation clamp!)
- **Tail Sentinel (`ID 0xE0 = 0x5B25`) & Checksum (`ID 0xE1`):**
  - `0x0249` (`mot2_002_077`): `ID 0xE0 = 0x5B25` at **`+0x0112`**, `ID 0xE1 = 0x0000` at **`+0x0114`**.
  - `0x024B` (`mot2_002_081`): `ID 0xE0 = 0x5B25` at **`+0x00FE`**, `ID 0xE1` at **`+0x0100`** (live Creality `0x024B` stores e.g. `0x003C` omitting non-scalar/RAM-flagged entries; `k2foc-fw` validates real `0x0249`/`0x024B` pages via the `0x5B25` tail sentinel while rejecting corrupt synthetic checksums).
- **Read-Only `opcode 0x06` Diagnostics (`k2foc-fw` extensions, never writable):**
  - **`0xEC` (`u16`):** `flash_e0_off` — byte offset where tail sentinel `0x5B25` was verified (`0x00FE` on `0x024B`, `0x0112` on `0x0249`).
  - **`0xED` (`u16`):** `probation_active | (probation_trip_reason << 8)` (`0` = graduated/ok; trip sub-reasons: `1` = neg-work, `2` = probation-stall, `3` = locked-rotor-vmax, `4` = non-finite-v).
  - **`0xEE` (`i16`):** `probation_work_mA_rad` (`mA·rad`, graduates at `>= +15`).
  - **`0xEF` (`u16`):** `r_loop_eff_mohm` (probed effective loop resistance in `mΩ`, used by `probation_vmax_v()`).
  - **`0xF0..0xF7` (`u16`):** ADC zero-cal & ISR `JEOC` diagnostics (`adc_fault_diag`, packed `span_a/b`, `min/max_a/b`, `peak_idx`, `outlier_cnt`).
  - **`0xF8..0xFC` (`i16`/`u16`):** Two-point startup shunt probe diagnostics (`avg_id2_ma`, `fault_code`, `avg_ia2_ma`, `avg_ib2_ma`, `avg_id1_ma`).
  - **`0xFD` (`u16`):** Live standby clock & dynamic-baud diagnostic (`0x01FB` = `6 MHz HSE` standby @ `230.4k`, `0x027B` = `12 MHz HSE` standby @ `625k`, `0x0201` = `144 MHz WFE` @ `1.25M`; `opcode 0x0D [code, 0xA5, 0x5A]` switches baud cleanly and auto-reverts to `230.4k` + `6 MHz HSE` after `10.0 s` bus silence, cutting `512`-sample `0x17` trace downloads from `823.7 ms` → `93.2 ms` live on K2 Plus).

### Stock `mot2_002_081` Cooperative Main-Loop `PB5 ~EN` Hazard (Fixed in `k2foc-fw`)
Stock `mot2_002_081` polls hardware `PB5` (`~EN`), `zazen` idle current foldback, and its non-circular `100 B` `USART3_RX` `DMA1_Channel3` buffer cooperatively inside `main()`'s `while(1)` loop rather than inside `TIM1_UP_IRQn`. If an oversized RS485 burst wedges or stalls `while(1)`, the `28.571 kHz` FOC interrupt continues driving full holding current even after Klipper `M84` pulls `PB5 HIGH`, causing `~100 °C` idle coil heating and `~1 Hz` watchdog/cogging ticks until a `24 V` power cycle. `k2foc-fw` fixes both root causes structurally:
1. **`PB5` (`~EN`) is sampled directly inside the `28.571 kHz` (`35 µs`) `TIM1_UP` FOC ISR**, forcing `PB9 = LOW` and `50%` neutral PWM duty within `≤ 35 µs` even if the background main loop is completely frozen.
2. **`USART3_RX` `DMA1_Channel3` runs in hardware `CIRC` (`256 B` circular ring) mode** (`CNTR` never hits `0`), eliminating multi-drop peer-frame DMA lockups.

---

## 7. Pure-Rust `k2foc-fw` Build, Image Inspection & Detached Bench Bring-Up

`K2-OpenKlipper` includes a complete zero-external-dependency `#![no_std]` `RV32IMAFC` (`ilp32f` hardware single-float) firmware implementation in [`k2foc-fw/`](../../k2foc-fw/) sharing [`k2foc-core/`](../../k2foc-core/) directly with `k2klippy`, `k2fast`, and `k2busd`:

```bash
# Cross-compile, stamp +0x200 headers, and verify ELF/binary invariants for both 023 (50 mOhm) & 022 (20 mOhm):
nix build '.?submodules=1#k2foc-fw'
ls -lh result/share/k2foc/
# -> k2foc-023-axis.bin (42.11 KiB / 43,120 B, CRC-16=0x9610, tag=k2foc_03_023) + k2foc_023_axis.elf
# -> k2foc-022-extruder.bin (42.11 KiB / 43,120 B, CRC-16=0x561c, tag=k2foc_03_022) + k2foc_022_extruder.elf

# Inspect header CRC-16, Mode-3 vector handlers, variant tag, and guard band below 0x0802_2B00 / 0x0802_2C00:
python3 tools/motor/k2foc_image.py inspect result/share/k2foc/k2foc-023-axis.bin --expected-variant 023 --require-stamped
python3 tools/motor/k2foc_image.py inspect result/share/k2foc/k2foc-022-extruder.bin --expected-variant 022 --require-stamped
k2busd dfu inspect result/share/k2foc/k2foc-023-axis.bin --expected-variant 023
k2busd dfu inspect mot0_023_C30-mot2_002_081.bin --expected-variant 023 --allow-stock-rollback

# Guarded host DFU CLI (dry-run by default; requires --execute for writes; stop k2host first):
k2busd dfu probe-023 --addr 0x81 --enter-boot --exit-to-app
# Note: omit --verify-wake on live multi-drop /dev/ttyS5 (--verify-wake is for single-motor bench use with static address straps only)
k2busd dfu flash-023 result/share/k2foc/k2foc-023-axis.bin --addr 0x81 --enter-boot --dry-run
k2busd dfu probe-022 --wait-boot-ms 3000 --exit-to-app
k2busd dfu flash-022 result/share/k2foc/k2foc-022-extruder.bin --wait-boot-ms 3000 --dry-run
k2busd ctl err-detail x y z z1
```

### Bench & No-Bench In-Printer Bring-Up Safety Checklist
1. **Choose `Stage 3A` (Detached Bench) or `Stage 3B` (No-Bench In-Printer Gate) in [MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md):** When a spare detached motor + `0.50 A` `24 V` bench PSU + `WCH-LinkE` (`3V3`, `GND`, `PA13/SWDIO`, `PA14/SWCLK`) are available, validate on the bench first (`Stage 3A`). When deploying directly inside an assembled K2 Plus (`Stage 3B`), pass the `>= 99%`-coverage `SimFocHardwareRig` SIL suite and `verify-ch32v303-fw.py` disassembly audit, prepare host `PE12` (`GPIO 140`) `< 1 ms` `24 V` power kill, and follow the two-phase **passive `PB5 = HIGH` `0x0B 0x00` DFU rollback proof → `<= 4.5 V` probation-clamped enable** sequence starting on the unloaded extruder `E` (`Stage 4`).
2. **Archive factory calibration (`0x09` `MT6826S` counts `0..655.36`, `0x0a`, `0x15`, `0x19`, `0x1c`, `0x1e`, `0x12` `dev_uuid`) and stock `.bin` images before any DFU:** If using SWD on a detached bench board (`wlink dump`), note that unlocking Readout Protection (`RDP`) mass-erases `0x0800_0000` and `0x0802_2C00` (whereas the `MT6826S`/`MT6835` encoder's internal EEPROM LUT survives untouched)—always record RS485 parameters first and prefer the non-destructive `0x0B 0x00` factory bootloader DFU path.
3. **Verify `R_shunt` (`50 mΩ` `k2foc-023-axis.bin` on NEMA17 vs. `20 mΩ` `k2foc-022-extruder.bin` on pancake extruder)**, confirm `ERR_BIT_CAL_INVALID`, `ERR_BIT_ADC_FAULT`, and `ERR_BIT_SHUNT_MISMATCH` stay `0` (`MOTOR_ERR_DETAIL` / `k2busd ctl err-detail`), confirm `PB9` drops within `<= 35 µs` whenever `PB5` (`~EN`) goes high (`M84`), and capture a `512`-sample `opcode 0x17` trace (`FOC_TRACE_ARM` / `FOC_TRACE_READ`) on each commissioned axis.
