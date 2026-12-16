# K2 / K2 Plus FOC Servo Hardware, Pinout & Open-Source Porting Specification

Clean-room hardware interoperability datasheet for the closed-loop Field-Oriented Control (FOC) stepper-servo backpack boards used on the **Creality K2 (`F021`)**, **K2 Pro (`F012`)**, and **K2 Plus (`F008`)** (`X`, `Y`, `Z`, `Z1`, and `E`).

> **Provenance:** Derived strictly from factual hardware register initialization (`RCC`, `GPIO`, `AFIO`, `TIM`, `ADC`, `DMA`, `SPI`, `USART`, `EXTI`, `FLASH`), vector-table layout, and supervised live RS485 telemetry verification on owned K2 Plus (`F008` / `CR0CN240319C13`) hardware. Zero proprietary source code or binary images are included. See [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md) for the host-side RS485 wire protocol and [MOTOR-FOC-KINEMATICS-INTEGRATION.md](MOTOR-FOC-KINEMATICS-INTEGRATION.md) for the `#![no_std]` Rust FOC & `k2klippy` kinematics co-design architecture.

---

## 1. Silicon Architecture (`C30` = WCH `CH32V303` RISC-V, Not ARM/STM32)

Despite sharing an STM32-style `0x4000_0000` peripheral bus layout, the K2 series closed-loop motor backpacks (and `C03` motorized belt tensioners) are **not** STM32/GD32 ARM Cortex-M boards and share **zero hardware or firmware lineage** with hobbyist closed-loop drivers such as the BigTreeTech S42B/S42C:

| Sub-Board | Creality Tag | MCU Silicon | Core / ISA | Clock | Flash / SRAM | Role |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **NEMA17 Axis Servos (`X`, `Y`, `Z`, `Z1`)** | `mot*_021_C30` / `mot*_023_C30` | **WCH `CH32V303CBT6`** (48-pin) | **QingKe V4F** 32-bit RISC-V (`RV32IMACFXW`, hardware `float32` FPU) | `12.0 MHz` HSE × `12` PLL = **`144.0 MHz`** | `256 KiB` physical `D8` Flash / `32 KiB` SRAM (`sp = 0x20005000`) | 2-phase 50-pole-pair FOC (`50 mΩ` shunts, `4.0 A` cont / `5.5 A` FWC) |
| **Extruder Pancake Servo (`E`)** | `mot*_022_C30` | **WCH `CH32V303CBT6`** (48-pin) | **QingKe V4F** 32-bit RISC-V (`RV32IMACFXW`, hardware `float32` FPU) | `12.0 MHz` HSE × `12` PLL = **`144.0 MHz`** | `256 KiB` physical `D8` Flash / `32 KiB` SRAM (`sp = 0x20005000`) | 2-phase 50-pole-pair FOC (**`20 mΩ` shunts**, `2.5 A` cont, `FWC` off) |
| **Auto Belt Tensioners (`0x21`, `0x22`)** | `bet0_023_C03` | **WCH `CH32V003`** | **QingKe V2A** 32-bit RISC-V (`RV32EC`) | `48 MHz` HSI | `16 KiB` Flash / `2 KiB` SRAM | Strain-gauge belt tensioner (`140 N`) |
| **Mainboard & Toolhead MCUs** | `mcu0_*_G32` / `noz0_*_G30` | **GigaDevice `GD32F303`** | ARM **Cortex-M4F** | `120 MHz` | `256–512 KiB` Flash / `48–64 KiB` SRAM | Klipper step generation, heaters, HX711, `transparent_send` |

### Key QingKe V4F Silicon & Startup Details
- **Vendor CSRs configured at reset:**
  - `corecfgr` (`CSR 0xBC0`) = `0x1F` (pipeline & branch-prediction tuning).
  - `intsyscr` (`CSR 0x804`) = `0x0B` (`HWSTKEN | INESTEN | PMTCFG=2`: single-cycle hardware prologue/epilogue integer register stacking + 4-level preemption nesting; ISRs using `float32` manually save/restore `ft0..ft11` and `fa0..fa7`).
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
| **`PA0`** | `Out_PP` (`50 MHz`, boot `LOW`) | Software GPIO | Out | **RS485 Transceiver `DE / ~RE`** (`0` = Receive, `1` = Transmit) |
| **`PA1`** | `AIN` (Analog) | **`ADC2_IN1`** (Rank 2, `239.5` cyc) | In (Analog) | **24 V Motor Supply Bus Sense (`Vbus`)** — voltage divider gain **`11.234×`** (`Vbus = raw * (3.3 / 4096) * 11.234`; ~`24.68 V` nominal) |
| **`PA2`** | `AIN` (Analog) | **`ADC2_IN2`** (Rank 1, `28.5` cyc) | In (Analog) | **Phase B Current Shunt (`Ib`)** — sampled simultaneously with `PA3` (`ADC_Mode_RegSimult`) |
| **`PA3`** | `AIN` (Analog) | **`ADC1_IN3`** (Rank 1, `28.5` cyc) | In (Analog) | **Phase A Current Shunt (`Ia`)** — sampled simultaneously with `PA2` (`ADC1` Ranks 2 & 3 sample internal `TempSensor` ch `16` and `Vrefint` ch `17`) |
| **`PA4`** | `Out_PP` (`50 MHz`, idle `HIGH`) | Software CS (`GPIOA->BCR/BSHR`) | Out | **`SPI1_NSS` (Encoder Chip Select, Active-LOW)** |
| **`PA5`** | `AF_PP` (`50 MHz`) | **`SPI1_SCK`** (`PCLK2 / 8 = 18 MHz`) | Out | **Magnetic Encoder SPI Clock** |
| **`PA6`** | `IN_FLOATING` | **`SPI1_MISO`** | In | **Magnetic Encoder SPI Data Out (`MISO`)** |
| **`PA7`** | `AF_PP` (`50 MHz`) | **`SPI1_MOSI`** | Out | **Magnetic Encoder SPI Data In (`MOSI`)** |
| **`PA8`** | `AF_PP` (`50 MHz`) | **`TIM1_CH1`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 1 (Phase A+)** — 4-PWM full-bridge input (`ARR = 2520`, `PSC = 0`) |
| **`PA9`** | `AF_PP` (`50 MHz`) | **`TIM1_CH2`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 2 (Phase A-)** |
| **`PA10`** | `AF_PP` (`50 MHz`) | **`TIM1_CH3`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 3 (Phase B+)** |
| **`PA11`** | `AF_PP` (`50 MHz`) | **`TIM1_CH4`** (`28.571 kHz` Center-Aligned) | Out | **H-Bridge PWM 4 (Phase B-)** |
| **`PA13`** | Default Debug (`SDI`) | **WCH 2-Wire `SWDIO`** *(not remapped)* | Bi-dir | **WCH-LinkE 2-Wire SDI Debug / Programming Data** (left active in firmware!) |
| **`PA14`** | Default Debug (`SDI`) | **WCH 2-Wire `SWCLK`** *(not remapped)* | In | **WCH-LinkE 2-Wire SDI Debug / Programming Clock** |
| **`PB3`** | `Out_PP` (boot `LOW`; temp `IN` on `0x0e`) | Software GPIO | Bi-dir | **`STALL / FAULT` Endstop Output** to mainboard (`PB11`/`PB12`/`PB13`/`PA10`/`nozzle:PB12`); briefly switched to input during `0x0e 0x01` wake |
| **`PB4`** | `IPD` / `IN_FLOATING` | **`TIM3_CH1`** (`GPIO_PartialRemap_TIM3`) | In | **`STEP` Pulse Input** — clocks `TIM3->CNT` directly in hardware (`0` CPU interrupts per step!) + `2 × STEP` wake address strap |
| **`PB5`** | `IN_FLOATING` | Polled in control loop | In | **Hardware `~ENABLE` (`~EN`) Input (Active-LOW)** — `0` = energized (latches current encoder angle as zero tracking error on `1 → 0` edge), `1` = bridges disabled/coasting |
| **`PB8`** | `IN_FLOATING` | **`EXTI8` (`EXTI9_5_IRQn`, `mtvec[39]`)** | In | **`DIR` Direction Input** — edge ISR flips `TIM3->CTLR1.DIR` (`Up` vs. `Down` hardware pulse counting) + `1 × DIR` wake address strap |
| **`PB9`** | `Out_PP` (`50 MHz`) | Software GPIO | Out | **H-Bridge Gate-Driver `ENABLE / ~SLEEP` Output** (`1` = power stage active, `0` = power stage disabled) |
| **`PB10`** | `AF_PP` (`50 MHz`) | **`USART3_TX`** (`DMA1_Channel2`) | Out | **RS485 `230,400` 8N1 Transmit** (256-byte ping-pong DMA TX buffer) |
| **`PB11`** | `IN_FLOATING` | **`USART3_RX`** (`DMA1_Channel3` + `IDLE`) | In | **RS485 `230,400` 8N1 Receive** (100-byte DMA RX buffer framed by `USART_FLAG_IDLE`) |
| **`PC13`** | `Out_PP` | Software GPIO | Out | **Onboard Status Heartbeat LED** |
| **`PD0` / `PD1`** | Crystal Oscillator | **`OSC_IN` / `OSC_OUT`** | Analog | **`12.000 MHz` External `HSE` Crystal** (`PLL = HSE × 12 = 144 MHz`, `PCLK2 = 144 MHz`, `PCLK1 = 72 MHz`, `ADCCLK = PCLK2 / 8 = 18 MHz`) |

### Hardware `STEP`/`DIR` Zero-Interrupt Counting Trick
Instead of firing a CPU interrupt on every `STEP` edge (which would consume heavy CPU bandwidth during `500–800 mm/s` CoreXY sprints), the board routes **`STEP` (`PB4`) into `TIM3_CH1` External Clock Mode 1** (`PartialRemap_TIM3`, digital input filter `IC1F = 4`) and **`DIR` (`PB8`) into `EXTI8`**. `TIM3->CNT` accumulates pulses purely in silicon, and the CPU only services an `EXTI9_5` interrupt when `DIR` changes direction to toggle `TIM3` between up-counting and down-counting.

With `step_subdivision = 16` (`200 × 16 = 3,200` microsteps/rev) and `singleturn_control_mode = 1` (`ID 7`), both `step_pulse_cnt` (`0..3199`) and mechanical angles (`[0, 2\pi)`) wrap cleanly modulo **one motor revolution** (`40.000 mm` on the live-verified **20-tooth GT2** XY pulleys, i.e., `12.500 µm / microstep`).

---

## 4. Power Stage, Analog Scaling & `MT6826S` / `MT6835` SPI Encoder

### 4-PWM Power Stage & Current/Voltage Conversion
- **PWM Timer (`TIM1`):** Center-Aligned Mode 1 (`TIM_CounterMode_CenterAligned1`), `pwm_period_s = 35 µs` (**`28.571 kHz`** PWM carrier, `ARR = 0.5 × 35 µs × 144 MHz = 2,520`, `PSC = 0`).
- **4-PWM Modulation (`PA8..PA11`):** Drives four half-bridge logic inputs (`TIM1_CH1..CH4`) into dual H-bridge pre-drivers/ICs with internal shoot-through protection (modeled in feedforward compensation with `mos_Ron = 0.20 Ω`, `mos_deadtime = 250 ns`, `mos_rise_fall_time = 150 ns`, `mos_max_peak_current = 6.0 A`, `mos_max_continuous_current = 4.0 A`).
- **Synchronized Dual-ADC Sampling (`TIM1_TRGO = Update` → `TIM1_UP_IRQn`):**
  - At startup (with PWM outputs at 50% / zero phase current), the firmware averages raw 12-bit ADC samples on `PA3` (`ADC1_IN3`) and `PA2` (`ADC2_IN2`) to record zero-current midpoint offsets `(offset_a, offset_b)` (~`2048` counts).
  - Phase currents in Amperes:
    $$I_A = \text{dir} \cdot \frac{(\text{ADC1\_IN3} - \text{offset}_A) \cdot 3.3\text{ V}}{4096 \cdot R_{\text{shunt}} \cdot 20.0}, \qquad I_B = \text{dir} \cdot \text{phase\_inv} \cdot \frac{(\text{ADC2\_IN2} - \text{offset}_B) \cdot 3.3\text{ V}}{4096 \cdot R_{\text{shunt}} \cdot 20.0}$$
    giving **`0.8057 mA / LSB`** (`±1.65 A` around a `1.65 V` midpoint for low-noise CoreXY/Z microstepping, where typical motion/stall currents are `0.05–0.70 A`) on `50 mΩ` `021/023` boards, and **`2.014 mA / LSB`** (`±4.125 A` around a `1.65 V` midpoint for `2.5 A` high-torque extrusion peaks) on `20 mΩ` `022` extruder boards. Both `amp_gain` (`0x1c`) and `R_shunt` (`0x1e`) can be queried live over RS485 via opcode `0x06`.
  - DC supply bus voltage on `PA1` (`ADC2_IN1`):
    $$V_{\text{bus}} = \text{ADC2\_IN1} \cdot \frac{3.3\text{ V}}{4096} \cdot 11.234 \quad (\approx 9.050\text{ mV / LSB}, \text{ max } 37.07\text{ V})$$
  - Die temperature (`ADC1_IN16`) uses WCH's factory `TS_CAL` calibration word at `0x1FFFF720`.

### MagnTek `MT6826S` / `MT6835` 15-Bit Magnetic Shaft Encoder (`SPI1`)
The shaft sensor on `SPI1` (`PA4` manual CS, `PA5` SCK @ `18 MHz`, `PA6` MISO, `PA7` MOSI, `8-bit` frames) speaks the **MagnTek `MT6826S` / `MT6835`** 4-bit-command + 12-bit-address register protocol:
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
- **Field-Weakening Control (`FWC`):** On a `24 V` supply, back-EMF $50 \cdot \psi_m \omega_m = K_e \omega_m$ plus $\omega_e L i_q$ inductive drop saturates voltage above `120 rad/s` (`~382 mm/s` single-belt speed, reached during `~270+ mm/s` `45°` diagonal moves). Above `wm_base = 120 rad/s`, `FWC` injects negative $i_d$ (live-measured at `id = -0.213 A` during `620 mm/s` diagonal travel at `138.1 rad/s`) within `I_max = 5.5 A` vector magnitude.
- **Outer Position/Speed + ADRC (`7.143 kHz` / `140 µs`, 1:4 decimation):** Combines proportional position feedback (`Kp = 300` or `100`) with velocity feedforward (`en_ffd_idiq = 1`) and a Gao-parameterized **Linear Extended State Observer (`LESO`: `wp = 4000`, `ws = 4000`, `wd = 400`, `b0k = 1.0`, `z3k = 0`)**. Note that the biquad speed notch filters (`0x92..0x9d`) and 3-harmonic cogging ripple compensator (`0x9e..0xa7`) are compiled in but disabled (`en = 0`) across all stock K2/K2 Plus profiles.

---

## 6. Flash Memory Map & Unencrypted RS485 Bootloader

The `CH32V303` physical flash (`0x0800_0000`, aliased to `0x0000_0000`) is partitioned into three regions:

| Flash Address (Alias) | Size | Contents & Porting Rules |
| :--- | :--- | :--- |
| `0x0800_0000 .. 0x0800_2FFF` (`0x0000..0x2FFF`) | **`12 KiB`** | **Factory RS485 Bootloader** — speaks CRC-8 `0xF7` frames at `230,400` baud (`set_slave_addr` → `get_version` → `erase_flash` → `app_len` → `app_data` → `start_app`). **Preserve untouched** so stock `mot*_C30-*.bin` can always be restored over RS485. |
| `0x0800_3000 .. 0x0802_2BFF` (`0x3000..0x22BFF`) | **`127 KiB` max** | **Application Firmware** (`mot*_C30-mot2_002_081.bin` is `113.7 KiB`, ending at `0x0801_F6BC`). Entry `+0x000` is `j _start`; `+0x038` (`0x3038`) is the `mtvec` table (`SW_Handler` at `mtvec[14]` executes `jr x0` to re-enter the bootloader, triggered by RS485 opcode `0x0b` with RAM magic `0xFFFF8567`); `+0x200` (`0x3200`) holds the 12-byte ASCII build tag (`mot2_002_081`) followed at `+0x20C` by a 4-byte image checksum (**no cryptographic RSA/ECDSA/AES signature**). |
| `0x0802_2C00 .. 0x0802_2FFF` (`0x22C00..0x22FFF`) | **`1 KiB`** | **Factory Calibration & Persisted Parameters Page** (`flash_param_version / key = 0x024B = 587`, `1024`-byte erase page). Holds per-motor factory `elec_offset` (`0x09`), `phase_order_invert` (`0x0a`), `elec_offset_err_deg` (`0x19`), and `8-byte` `dev_uuid`. **Never erase this page**—custom open-source firmware can read factory calibration directly from `0x0802_2C00`! |

---

## 7. Open-Source Firmware Porting Guide

### Recommended Open-Source Stacks
1. **Pure-Rust `#![no_std]` (`ch32-hal` + `fluxkit` / `foc`):**
   - Target `riscv32imafc-unknown-none-elf` using [`ch32-rs/ch32-hal`](https://github.com/ch32-rs/ch32-hal) (`ch32v303cb` feature), linking at `FLASH = 0x08003000, LENGTH = 127K` (or `0x08000000` on a spare bench board via WCH-LinkE SDI after backing up flash).
   - Share `K2-OpenKlipper`'s existing CRC-8 `0xF7` framing from [`k2busd/src/proto.rs`](../k2busd/src/proto.rs) directly as a `#![no_std]` crate.
2. **C / C++ (`openwch/ch32v307` EVT + `StepperServoCAN` + `VESC` FWC):**
   - WCH's Apache/BSD-licensed `CH32V30x` EVT SDK matches the exact SPL register calls (`TIM1` center-aligned 4-PWM, `ADC_Mode_RegSimult` on `PA3`/`PA2`, `TIM3` external clock on `PB4`, `USART3` DMA on `PB10`/`PB11`), onto which 2-phase Park/SVPWM (`StepperServoCAN` / `SimpleFOC` `StepperDriver4PWM`) and negative-$i_d$ field weakening (`VESC`) port cleanly.

### Bench Bring-Up Safety Checklist
1. **Start on a spare detached motor with a current-limited `24 V` bench PSU (`0.5–1.0 A` limit)** connected via a **WCH-LinkE** (`3V3`, `GND`, `PA13/SWDIO`, `PA14/SWCLK`) and an isolated USB-RS485 adapter.
2. **Back up full flash (`0x0800_0000 .. 0x0803_FFFF`, especially bootloader `0x0000..0x2FFF` and calibration `0x22C00..0x22FFF`)** via `wlink dump` before flashing anything; if Readout Protection (`RDP`) is active on a given batch, record `elec_offset` (`0x09`) and `phase_order_invert` (`0x0a`) over RS485 (`MOTOR_SYS_PARAM DATA=2`) **before** unlocking flash, as unlocking `RDP` mass-erases `0x0800_0000` and `0x0802_2C00` (the encoder's internal `MT6826S`/`MT6835` EEPROM LUT survives MCU mass-erase untouched!).
3. **Verify `R_shunt` (`50 mΩ` on NEMA17 vs. `20 mΩ` on pancake extruder)** and confirm `PB9` disables the H-bridges cleanly whenever `PB5` (`~EN`) is high or a fault trips.
