# K2 Plus Auto Belt Tensioner (`bet0_023_C03`) Hardware, Protocol & Open-Source Porting Specification

Clean-room hardware interoperability datasheet, wire-protocol reference, and pure-Rust `#![no_std]` (`k2belt-core` / `k2belt-fw`) architecture + virtual `CH32V003` emulation blueprint for the two motorized strain-gauge automatic belt tensioners (`X` @ `0x21` and `Y` @ `0x22`) on the **Creality K2 Plus (`F008`)**.

> **Provenance:** Derived strictly from factual hardware register initialization (`RCC`, `AFIO`, `GPIO`, `TIM2`, `USART1`, `FLASH`, `PFIC`, `STK`), vector-table and `+0x200` header framing, wire-level RS-485 protocol behavior, datasheet timing for the WCH `CH32V003` and Chipsea `CS1237`, and supervised live hardware verification on owned K2 Plus (`F008`) hardware. Zero proprietary source code or stock binary images are included. See [MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md) for the sibling `CH32V303` FOC servos sharing `/dev/ttyS5`, [RFID-READER-HARDWARE.md](RFID-READER-HARDWARE.md) for the side-spool RFID reader on the same bus, and [MCU-STEPGEN-HARDWARE.md](MCU-STEPGEN-HARDWARE.md) for the `GD32F303` step-generation MCUs.

---

## 1. Silicon Architecture (`C03` = WCH `CH32V003` QingKe V2A RISC-V)

Each K2 Plus motorized belt tensioner module (`mdlx` at RS-485 address `0x21` and `mdly` at `0x22`) runs on a **WCH `CH32V003`** 32-bit RISC-V microcontroller paired with a **Chipsea `CS1237`** 24-bit Sigma-Delta bridge ADC (reading the tensioner cantilever strain gauge), a discrete `STEP`/`DIR`/`~ENABLE` stepper driver driving the tensioner leadscrew, and an auto-direction half-duplex RS-485 transceiver wired onto the shared `/dev/ttyS5` bus (`230,400` 8N1).

| Property | Specification |
| :--- | :--- |
| **Creality Board / Bootloader Tag** | `bet0_023_C03` (stock app tag `bet0_000_001`, `6,560 B`) |
| **MCU Silicon** | **WCH `CH32V003`** (`QingKe V2A` core) |
| **Instruction Set Architecture** | **`RV32ECXW`** (16-register `E` ABI, 16-bit compressed `C` + WCH `XW` byte/halfword extensions; **no hardware `M` multiply/divide**, no FPU). Standard upstream Rust (`riscv32e-unknown-none-elf` with `+c` / software mul/div) runs natively without requiring `XW`. |
| **Flash Memory** | **`16 KiB`** physical (`0x0800_0000 .. 0x0800_3FFF`, aliased at `0x0000_0000 .. 0x0000_3FFF`; `1` wait state at `48 MHz`, `64 B` fast-erase pages / `1 KiB` standard pages) |
| **SRAM** | **`2 KiB`** (`0x2000_0000 .. 0x2000_07FF`, initial `sp = 0x2000_0800`) |
| **Clock Tree** | **`24.000 MHz` External `HSE` Crystal** (`PA1`/`PA2`, `AFIO->PCFR1.PA12_RM = 1`) × fixed `2×` PLL = **`48.000 MHz`** `SYSCLK` / `HCLK` / `PCLK` |
| **Interrupt Controller / SysTick** | WCH **PFIC** (`0xE000_E000`, `mtvec` Mode 3 absolute 32-bit vector table) + 32-bit **`STK`** (`0xE000_F000`, `HCLK / 8 = 6.000 MHz` or `HCLK = 48.000 MHz`) |
| **Watchdog (`IWDG`)** | `0x4000_3000`, clocked by internal `~128 kHz` `LSI` *(unused in stock `bet0`; **enabled in `k2belt-fw`**)* |
| **96-Bit Unique ID (`ESIG_UNIID`)** | `0x1FFF_F7E8 .. 0x1FFF_F7F3` (reported by `0xFC` bootloader on `0xA1` discovery) |
| **RS-485 Bus & Addressing** | `/dev/ttyS5` @ `230,400` 8N1; hardware strap on **`PC3`** selects **`0x21`** (`X`, `LOW`) vs. **`0x22`** (`Y`, `HIGH`); DFU broadcast **`0xFC`** |

### Clock Tree (`24.000 MHz` `HSE` × `2` → `48.000 MHz` `SYSCLK`)

```mermaid
flowchart LR
  HSE["24.000 MHz External Crystal (PA1/PA2, PA12_RM=1)"] -->|"PLLSRC = 1 (HSE)"| PLL["Fixed 2x PLL = 48.000 MHz"]
  PLL -->|"FLASH_ACTLR.LATENCY = 1"| SYSCLK["48.000 MHz SYSCLK / HCLK / PCLK"]
  SYSCLK -->|"USART1 BRR = 48M / 230400 = 208 (0x00D0)"| USART1["USART1 RS-485 (230,400 bps, +0.16% err)"]
  SYSCLK -->|"TIM2 PSC = 47 (/48 -> 1 MHz), ARR = 49 (/50)"| TIM2["TIM2 20.000 kHz (50 us) Stepper Tick"]
  SYSCLK -->|"STK HCLK / 8 = 6.000 MHz"| STK["32-bit SysTick Delay"]
  LSI["~128 kHz LSI"] -->|"IWDG PR=/64 (2 kHz), RLR=4000"| IWDG["~2.0 s Watchdog (k2belt-fw)"]
```

Startup clock initialization sequence (`RCC` @ `0x4002_1000`, `AFIO` @ `0x4001_0000`, `FLASH` @ `0x4002_2000`):
1. Enable `AFIO` and `GPIOD` clocks (`RCC->APB2PCENR |= AFIOEN | IOPDEN`); pull `PD1` (`SWIO`) `IPU` so the 1-wire debug pin never floats.
2. Enable external oscillator pins on `PA1`/`PA2`: `AFIO->PCFR1 |= (1 << 15)` (`PA12_RM = 1`).
3. Set `RCC->CTLR |= HSEON (1 << 16)` and wait for `HSERDY (1 << 17)`.
4. Set `FLASH->ACTLR = 0x01` (`LATENCY = 1`, required for `HCLK > 24 MHz`).
5. Configure `RCC->CFGR0`: `HPRE = /1` (`0`), `PLLSRC = 1` (`HSE`, bit 16).
6. Enable PLL (`RCC->CTLR |= PLLON (1 << 24)`), wait for `PLLRDY (1 << 25)`.
7. Switch system clock to PLL (`RCC->CFGR0.SW = 0b10`) and wait until `RCC->CFGR0.SWS == 0b10` (`(CFGR0 & 0x0C) == 0x08`).

---

## 2. Flash Memory Map, Calibration Page Protection & Bootloader ABI

> [!CAUTION]
> **Hard `7,168 B` (`7 KiB`) Application Ceiling — Factory Calibration Page at `0x0800_3C00`:**
> The `CH32V003` has only **`16 KiB`** of Flash (`0x0800_0000 .. 0x0800_3FFF`). The factory `bet0_023_C03` bootloader occupies the lower **`8 KiB`** (`0x0800_0000 .. 0x0800_1FFF`), and the **last `1 KiB` page (`0x0800_3C00 .. 0x0800_3FFF`)** holds the factory strain-gauge calibration triple (`place`, `idle_adc`, `full_adc`)!
> Every application binary (`k2belt-fw` or stock) **MUST remain strictly `< 7,168 B` (`0x1C00`)** so the bootloader's flash-erase loop never crosses into `0x0800_3C00`. `tools/belt/k2belt_image.py`, `nix/verify-ch32v003-fw.py`, and `k2busd dfu flash-belt` enforce `len <= 7168` (`0x1C00`) unconditionally.

### Flash Partitioning (`16 KiB` Total)

| Flash Address | Alias (`ICode`) | Size | Contents & Contract |
| :--- | :--- | ---: | :--- |
| `0x0800_0000 .. 0x0800_1FFF` | `0x0000_0000 .. 0x0000_1FFF` | **`8 KiB`** | **Factory `bet0_023_C03` RS-485 Bootloader (`0xFC` / `0xF0`)**. Runs on reset; listens for `0xFC 00 A1 FC FC` before validating `+0x200` CRC-16/BUYPASS and jumping to `0x0000_2000`. **Never erased or overwritten.** |
| `0x0800_2000 .. 0x0800_21FF` | `0x0000_2000 .. 0x0000_21FF` | `512 B` | **Application Entry + QingKe V2A Mode-3 Vector Table** (`+0x000`: `j _start`; `+0x004..+0x09F`: 39-entry 32-bit absolute handler table; `vec[32]` = `USART1_IRQn`, `vec[38]` = `TIM2_IRQn`). |
| `0x0800_2200 .. 0x0800_221F` | `0x0000_2200 .. 0x0000_221F` | `32 B` | **`#pragma pack(1)` Bootloader Image Header** (`12 B` ASCII tag + `u16 LE` CRC-16/BUYPASS + `u32 LE` length + `14 B` zero padding). |
| `0x0800_2220 .. 0x0800_3BFF` | `0x0000_2220 .. 0x0000_3BFF` | `<= 6,624 B` | **Application `.text` + `.rodata` + `.data` LMA**. Total `.bin` size strictly **`<= 7,168 B` (`0x1C00`)** (stock is `6,560 B` ending at `0x39A0`). |
| `0x0800_3C00 .. 0x0800_3FFF` | `0x0000_3C00 .. 0x0000_3FFF` | **`1 KiB`** | **Factory Strain-Gauge Calibration Storage (`0x0800_3C00`)**: stores `3 × 32-bit` big-endian wire words (`12 B`, up to `64 B` fast-erase page). Always archived before any DFU and preserved untouched across firmware updates. |

### Exact `+0x200` (`0x0000_2200`) Bootloader Image Header

Identical `#pragma pack(1)` layout to `mot*_023_C30`, `noz0_130_G30`, and `rfd0_010_G21`:

| Offset from `0x2000` | Size | Type | Field |
| :--- | :--- | :--- | :--- |
| `+0x200 .. +0x20B` | `12 B` | ASCII | Firmware version tag (stock: `bet0_000_001`; open-source `k2belt-fw`: `k2b0_023_002`) |
| `+0x20C .. +0x20D` | `2 B` | `u16` LE | **`CRC-16/BUYPASS`** (`poly = 0x8005`, `init = 0x0000`, MSB-first, non-reflected, `xorout = 0x0000`) computed across the entire `.bin` with `[+0x20C .. +0x212)` zeroed. Verified on stock `bet0`: `0x82ED`. |
| `+0x20E .. +0x211` | `4 B` | `u32` LE *(unaligned)* | Exact `.bin` byte length (stock: `6560` = `0x000019A0`) |
| `+0x212 .. +0x21F` | `14 B` | `u8[14]` | Zero padding (`0x00`) before `.text` resumes at `+0x220` |

### Calibration Page (`0x0800_3C00`) Format & CH32V003 Fast-Erase Write Sequence

The calibration words in Flash (`0x0800_3C00 .. 0x0800_3C0B`) are stored in **raw big-endian RS-485 wire byte order**:
- `0x0800_3C00 .. +3`: `place` (`u32 BE` — slider position counter; `0xFFFF_FFFF` if uncalibrated)
- `0x0800_3C04 .. +7`: `idle_adc` (`u32 BE` — strain-gauge CS1237 reading at `cal_tension_1 = 140 N` reference)
- `0x0800_3C08 .. +B`: `full_adc` (`u32 BE` — strain-gauge CS1237 reading at `cal_tension_2 = 160 N` reference)

When `func 0x04` (Write Flash) executes (`count * 4 <= 64` bytes):
1. Unlock both standard and fast programming modes (`FLASH` @ `0x4002_2000`):
   - `FLASH->KEYR (+0x04) = 0x4567_0123; 0xCDEF_89AB`
   - `FLASH->MODEKEYR (+0x24) = 0x4567_0123; 0xCDEF_89AB`
2. Verify `FLASH->CTLR.FLOCK` (`bit 15`) cleared; clear status flags `FLASH->STATR (+0x0C) = 0x31` (`EOP | WRPRTERR | BSY`).
3. Perform **64-byte Fast Page Erase** on `0x0800_3C00`:
   - `FLASH->CTLR |= PAGE_ER (1 << 17)` (`0x0002_0000`)
   - `FLASH->ADDR (+0x14) = 0x0800_3C00`
   - `FLASH->CTLR |= STRT (1 << 6)` (`0x40`)
   - Poll `FLASH->STATR.BSY (bit 0)` until `0`, then clear `PAGE_ER`.
4. Program data in 16-bit half-words (`FLASH->CTLR |= PG (1 << 0)`):
   - Write each 16-bit half-word directly to `0x0800_3C00 + 2*i`, waiting for `BSY == 0` after each half-word.
   - Clear `PG` and re-lock (`FLASH->CTLR |= LOCK (1 << 7) | FLOCK (1 << 15)`).
5. Read back `0x0800_3C00` and echo `[count, bytes...]` to confirm flash persistence.

---

## 3. Complete `CH32V003` Pinout & Peripheral Map

| Pin | GPIO Mode | Peripheral / IRQ | Direction | Signal & Hardware Function |
| :--- | :--- | :--- | :--- | :--- |
| **`PA1`** | Crystal (`PA12_RM = 1`) | **`HSE OSC_IN`** | Analog | **`24.000 MHz` External Crystal** (`AFIO->PCFR1 |= 1 << 15`) |
| **`PA2`** | Crystal (`PA12_RM = 1`) | **`HSE OSC_OUT`** | Analog | **`24.000 MHz` External Crystal** |
| **`PC0`** | `AF_PP` (`50 MHz`) | **`USART1_TX`** (`AFIO_PCFR1 = 0x0020_0004`, Full Remap `11`) | Out | **RS-485 `230,400` (boot) / dynamic `625,000` / `1,250,000` 8N1 Transmit** (auto-direction RS-485 transceiver; no software `DE/~RE` pin) |
| **`PC1`** | `IN_FLOATING` (`0x04`) | **`USART1_RX`** (`DMA1_Channel5` circular ring in `k2belt-fw`; `USART1_IRQn` in stock) | In | **RS-485 `230,400` / `625,000` / `1,250,000` 8N1 Receive** (`CH32V003RM` Table 8-2 maps `USART1_RX` to `DMA1_Channel5` @ `0x4002_0058`; do **not** enter `WFI` sleep on `CH32V003` because `WFI` suspends `DMA1`) |
| **`PC3`** | `IPU` (Pull-Up, `0x08` + `ODR=1`) | Software GPIO (boot) | In | **Hardware Address Strap:** `0` (strapped LOW) → **`0x21` (`mdlx`, X belt)**; `1` (pulled HIGH) → **`0x22` (`mdly`, Y belt)** |
| **`PC5`** | `Out_PP` (`50 MHz`, idle `LOW`) | Software GPIO | Out | **Chipsea `CS1237` `SCLK`** (2-wire serial clock, max `1.1 MHz`; idle LOW — note: holding SCLK HIGH `> 100 µs` puts CS1237 into power-down!) |
| **`PC6`** | Dynamic `IPU` / `Out_PP` (`50 MHz`) | Software GPIO | Bi-dir | **Chipsea `CS1237` `DOUT / ~DRDY`** (idle `IPU`; falling edge `HIGH → LOW` signals fresh 24-bit conversion ready) |
| **`PC7`** | `Out_PP` (`50 MHz`, init `HIGH`) | Software GPIO | Out | **Stepper Driver `DIR`** (`0` = loosen, `1` = tighten) |
| **`PD1`** | `IPU` (Pull-Up) | **WCH 1-Wire `SWIO`** | Bi-dir | Debug/programming pin (kept `IPU` in `SystemInit`, never repurposed) |
| **`PD2`** | `Out_PP` (`50 MHz`) | Toggled in **`TIM2` ISR (`vec[38]`)** | Out | **Stepper Driver `STEP`** (toggled every `50 µs` while active → **`10.000 kHz` step rate**, `50%` duty cycle) |
| **`PD4`** | `Out_PP` (`50 MHz`, init `HIGH`) | Software GPIO + `TIM2` ISR | Out | **Stepper Driver `~ENABLE` (Active-LOW):** `LOW` = energized during move; `HIGH` = disabled/coasting at boot and automatically on move completion |

---

## 4. Peripheral Drivers & Exact Timing Contracts

### 4.1 Chipsea `CS1237` 24-Bit Strain-Gauge ADC (`PC5` / `PC6`)
The `CS1237` boots into its hardware default configuration (`0x0C`: `REFO_OFF = 0` internal Vref ON, `SPEED = 00` **`10 Hz`** output rate, `PGA = 11` **`128×`** gain, `CH = 00` Channel A differential bridge).
- **24-bit Signed Data Read (27 `SCLK` pulses, `PC6 = IPU`):**
  1. Wait for `~DRDY` (`PC6`) `HIGH → LOW` transition (fresh conversion ready at `10 Hz`).
  2. Clock `27` rising/falling `SCLK` pulses on `PC5` (`~1 µs` half-period, strictly `< 100 µs` HIGH so the CS1237 never enters sleep). Sample `PC6` while `SCLK` is HIGH on every pulse, shifting left into a 32-bit accumulator.
  3. Pulses 25..27 are update/reserved/bus-release clocks (pulse 27 forces `DOUT` HIGH). Discard the bottom 3 bits (`raw24 = acc >> 3`) and sign-extend bit 23 (`if raw24 & 0x0080_0000 != 0 { raw24 |= 0xFF00_0000 }`) to yield a signed 32-bit `i32`.
- **Config Register Write (`0x65`) & Read (`0x56`, 46 `SCLK` pulses):**
  - Wait for `~DRDY` LOW, send `29` clocks (`PC6 = IPU`), switch `PC6` to `Out_PP`, clock out 7-bit command `0x65` (write) or `0x56` (read, MSB first) on pulses 30..36, send 1 turnaround clock (pulse 37), write (for `0x65`, keeping `PC6 = Out_PP`) or read (for `0x56`, switching `PC6` back to `IPU`) 8 config bits on pulses 38..45, and send final pulse 46 (leaving `PC6 = IPU`).
  - At boot, `k2belt-fw` (`k2b0_023_002`) programs `CS1237` from `0x0C` (`10 Hz`) to **`0x1C` (`40 Hz`, PGA `128×`, `25 ms`/sample)**, reads back via `0x56` to verify (falling back cleanly to `0x0C` if readback mismatches), and filters samples through a 4-sample trimmed-mean (drop min & max, average middle 2) for `4×` faster refresh (`25 ms`), `2×` faster settling (`50 ms`), and single-sample EMI spike rejection.
  - **Safety guard:** Never run an unbounded blocking `delay_ms` wait inside the RS-485 poll loop; only read `CS1237` non-blockingly when `~DRDY` has actually transitioned `HIGH → LOW`, and keep `IWDG` fed even if the `CS1237` is disconnected or noisy.

### 4.2 `TIM2` Stepper Pulse Generator (`50 µs` ISR, `20.000 kHz`)
- **`TIM2` (`0x4000_0000`, `IRQ 38`):** `PSC = 47` (`48 MHz / 48 = 1.000 MHz`), `ATRLR = 49` (`50 µs` period = `20.000 kHz` ISR).
- **Host Step-Unit Scaling:** Given host `steps: u32` with `1 <= steps <= 0xFFFD` (`65,533`), the firmware computes:
  $$\text{edges} = \left\lfloor \frac{\text{steps} \times 65536}{500} \right\rfloor = (\text{steps} \ll 16) / 500$$
  Each `TIM2` ISR tick toggles `PD2` (`STEP`) once and decrements `edges`. Two edges equal one `100 µs` (`10 kHz`) full step pulse, so `1` host step unit = `131` edges = `65.5` step pulses = **`6.55 ms`** (`~13.2 ms` per unit including host settle margin `STEP_TIME_SEC = 0.0132` in `k2klippy`). When `edges` reaches `0`, the `TIM2` ISR immediately drives `PD4 = HIGH` (`~ENABLE` deasserted) to prevent stepper coil heating.
- **`steps == 0` or `steps > 0xFFFD`:** Still sends the 5-byte acknowledgement frame, does not energize the stepper.

---

## 5. RS-485 Wire Protocol & Bootloader DFU Protocol

All frames on `/dev/ttyS5` (`230,400` 8N1) use the standard Creality RS-485 envelope:

```text
0xF7 | addr | len | status | func | data[0..N] | crc8
```
- `len = 1 (status) + 1 (func) + N (data) + 1 (crc8) = N + 3`.
- `crc8`: CRC-8/SMBUS (`poly = 0x07`, `init = 0x00`, MSB-first, no reflection, no final XOR) computed over `len` bytes starting at `len` through `data[N-1]` (excluding `0xF7` and `addr`).

### 5.1 Application Commands (`addr = 0x21` X or `0x22` Y)

| `func` | Name | Request `data` | Reply `data` (`status = 0x00`) | Behavior |
| :---: | :--- | :--- | :--- | :--- |
| **`0x00`** | `READ_VERSION` | `[]` (`0 B`) | `4 B`: `[hw_hi, hw_lo, sw_hi, sw_lo]` | Stock returns `[0x01, 0x02, 0x03, 0x04]` (`hw=0102`, `sw=0304`). `k2belt-fw` returns `[0x01, 0x02, 0x4B, 0x02]` (`hw=0102`, `sw=4b02`, compatible with `K2BeltTensionDriver`). |
| **`0x02`** | `READ_FLASH` | `[count: u8]` (`1 B`, host sends `3`) | `[count, raw_words[0..count*4]]` (`13 B` for `count=3`) | Reads `count * 4` bytes (`<= 64 B`) from `0x0800_3C00` (`place_be32`, `idle_adc_be32`, `full_adc_be32`). |
| **`0x04`** | `WRITE_FLASH` | `[count: u8, bytes[0..count*4]]` | `[count, readback[0..count*4]]` | Erases 64-byte page at `0x0800_3C00`, programs `count * 4` bytes (`<= 64 B`), reads back and echoes. |
| **`0x06`** | `READ_ADC` | `[]` (`0 B`) | `4 B`: `current_adc` (`i32 BE`) | Returns latest 4-sample trimmed-mean filtered 24-bit (sign-extended to 32-bit) `CS1237` strain-gauge reading (`40 Hz`). |
| **`0x08`** | `MOVE_SLIDER` | `[dir: u8, steps: u32 BE]` (`5 B`) | `[dir: u8, steps: u32 BE]` (`5 B`) | Replies immediately; if `steps == 0`, cancels any in-flight move and immediately sets `PD4 = HIGH` (`~ENABLE` off); if `1 <= steps <= 0xFFFD`, drives `PD4 = LOW`, `PC7 = (dir != 0)`, and schedules `(steps << 16) / 500` `TIM2` edges. |
| **`0x0B`** | `ENTER_BOOT` *(open-source addition)* | `[0x00]` (`1 B`) | *(none — immediate reset)* | Accepted on unicast `0x21`/`0x22` and broadcast `0xFF`. If stepper is idle (`edges == 0`), disables `PD4 = HIGH` and executes `PFIC->CFGR = 0xBEEF_0080` (`SYSRESET`) to enter the factory `0xFC` bootloader on demand. Ignores `data[0] != 0x00` (e.g., CFS `0xFF 00 0B 01`). |
| **`0x0D`** | `SET_BAUD` *(open-source addition)* | `[baud_code, 0xA5, 0x5A]` (`3 B`) | Unicast: `[baud_code, 0xA5, 0x5A]` (sent at old baud); Broadcast `0xFF`: none | Switches `USART1` baud rate (`0 = 230,400` `BRR=208`, `1 = 625,000` `BRR=77`, `2 = 1,250,000` `BRR=38`). Always boots at `230,400` and auto-reverts to `230,400` after `10.0 s` without a valid CRC-8 `0xF7` frame. |
| **`0x0F`** | `READ_TAG` / `DIAG` *(open-source addition)* | `[]` (`0 B`) or `[0x01]` (`1 B`) | `12 B` ASCII (`k2b0_023_002`), or `16 B` (`tag[12] + [cs1237_cfg, baud_code, flags, 0]`) when `data == [0x01]` | Returns the `+0x200` firmware tag string (and live `CS1237` config byte `0x1C`, active baud code, and DMA/filter status on `0x0F 0x01`). |

### 5.2 Factory `0xFC` / `0xF0` RS-485 Bootloader DFU Protocol

The `bet0_023_C03` bootloader uses the exact same `0xF0` IAP command set as the `023` FOC servos (`k2busd dfu`), differentiated only by its device-type broadcast address (**`0xFC`**) and assigned DFU base address (**`0x23`** / `35`):

| Step | TX `addr` | TX Payload `[status, func, ...]` | Expected Reply | Notes |
| :--- | :---: | :--- | :--- | :--- |
| **0. Enter Boot** | `0x21`/`0x22` or `0xFF` | `00 0B 00` | *(none)* | Supported natively by `k2belt-fw`; **not implemented in stock `bet0`** (stock requires cold POR / `PE12` power-cycle to enter `0xFC`!). |
| **1. Discover UID** | `0xFC` | `00 A1 FC FC` | `addr = 0xFC`, `00 A1 [03, 01,] uid[0..12]` | Up to 2 tensioners (`0x21`, `0x22`) respond with staggered timing. |
| **2. Assign DFU Addr** | `0xFC` | `00 A0 <dfu_addr> uid[0..12]` | `addr = <dfu_addr>`, `00 A0 ...` | Stock `mcu_util_485` assigns `0x23`, `0x24`, ... |
| **3. Get Boot Version** | `<dfu_addr>` | `00 F0 00` | ASCII `bet0_023_C03-bet0_000_001` (`25 B`) | Live-verified on both K2 Plus belt tensioners; verifies target is a `C03` belt tensioner before writing. |
| **4. Get Sector Size** | `<dfu_addr>` | `00 F0 03` | `[0xF0]` (`-16` → **`64 B`**) | Signed `s = code as i8`: `s > 0 => s * 1024 B`, `s < 0 => (-s) * 4 B`. Live-verified `0xF0` (**`64 B`** — matching `CH32V003` fast flash page size!). |
| **5. Update Request** | `<dfu_addr>` | `00 F0 01` | `00 F0 75` | **NEVER send `00 F0 06`** (CFS-only private erase). |
| **6. App Length** | `<dfu_addr>` | `00 F0 <len_u32_le>` | `00 F0 75` | Strictly guarded `len <= 7,168 B` (`0x1C00`) to protect `0x0800_3C00`! |
| **7. Firmware Chunks** | `<dfu_addr>` | `00 F0 <chunk[0..N]>` | `00 F0 75` (mid) / `00 F0 20` (final CRC OK) | Chunk size `<= min(sector_size, 240)` bytes. |
| **8. Start App** | `<dfu_addr>` | `00 F0 02` | `00 F0 75` | Bootloader jumps to `0x0000_2000`. |

---

## 6. Critical Stock `bet0` Firmware Hazard Fixed by `k2belt-fw`

> [!WARNING]
> **Stock `bet0` Permanent-Freeze Bug (`rx_isr_buf[32]` Unbounded Overflow):**
> Disassembly of stock `bet0_000_001` reveals a deterministic SRAM corruption defect on shared RS-485 buses:
> - `USART1_IRQHandler` writes every received byte on `/dev/ttyS5` into a 32-byte global buffer `rx_isr_buf[32]` (`0x2000_01F8 .. 0x2000_0217`) with **zero bounds checking**.
> - Immediately adjacent in SRAM sit `rx_isr_len` (`0x2000_0218`), `tx_timeout` (`0x2000_021A`), ring indices (`0x2000_021C..1D`), and **`fac_ms` (`0x2000_0224`, the SysTick millisecond delay multiplier)**.
> - Any bus traffic burst `> 32 B` without a `3.05 ms` idle gap (such as `0x11` RFID's `33 B` version reply or back-to-back FOC motor telemetry frames from `k2busd`) overflows `rx_isr_buf`, corrupts `rx_isr_len`, and causes the subsequent idle-timeout `memset(rx_isr_buf, 0, rx_isr_len)` to **zero `fac_ms`**.
> - Once `fac_ms == 0`, the periodic `cs1237_read_config()` call executes `delay_ms(1)` with `STK->CMP = 0`, stalling the CPU for `2^32 / 6 MHz ≈ 715 seconds` per 1 ms delay — and because stock `bet0` **never enables `IWDG`** and has **no `0x0B` reset command**, the tensioners stay permanently unresponsive until a full 24 V power cycle!

### `k2belt-fw` Clean-Room Architecture & Safety Guarantees

`k2belt-core` (portable `#![no_std]` logic) + `k2belt-fw` (`CH32V003` target binary) eliminate every stock hazard while preserving 100% wire and DFU compatibility:
1. **Bounded Streaming `0xF7` Parser (Zero Buffer Overflow):** Parses `0xF7` frames byte-by-byte with a strict `80 B` cap (`MAX_FRAME_LEN`) and immediately discards any frame whose address is neither `my_addr` (`0x21`/`0x22`) nor `0xFF`, making it completely immune to continuous motor/CFS/RFID bursts of arbitrary length.
2. **Hardware `IWDG` Watchdog (`~2.0 s`):** Enabled after clock and GPIO init, fed only from the healthy main loop.
3. **Safe `0x0B 0x00` Bootloader Re-Entry:** Allows future firmware updates or instant stock rollback over `/dev/ttyS5` without power-cycling the printer.
4. **Strict `<= 7,168 B` Flash Guard & Calibration Preservation:** Linker script `LENGTH = 7K` (`0x0000_2000 .. 0x0000_3BFF`) physically prevents any build from overlapping `0x0800_3C00`.
5. **Instruction-Level `CH32V003` SIL & DFU Verification:** Validated in `k2busd/tests/ch32v003_emu_dfu.rs` against a full `RV32EC` silicon emulator modeling `RCC`, `AFIO`, `GPIOC`/`GPIOD`, `USART1`, `TIM2`, `IWDG`, `FLASH` (`0x0800_3C00`), a virtual `CS1237` strain-gauge ADC, a virtual stepper motor, and the factory `0xFC` bootloader — including 256-byte hostile bus-burst fuzzing, DFU round-trip + rollback, and calibration preservation tests.

---

## 7. Live K2 Plus (`F008`) Commissioning Results

Validated end-to-end on owned K2 Plus (`F008`, mainline Linux `6.18.64-k2plus`, `k2host`):
- **Artifact footprint (`k2b0_023_002`):** `k2belt-ch32v003.bin` = **`5,128 B` (`5.01 KiB`)** vs. stock `6,560 B` (`-21.8%`), leaving **`2,040 B` of guard band** below the `0x0800_3C00` calibration page; SRAM includes the `64 B` hardware circular `DMA1_Channel5` RX ring and 4-sample trimmed-mean `CS1237` buffer. Statically audited by `nix/verify-ch32v003-fw.py` for zero `x16..x31` registers, zero `M`/`A`/`F`/`D` instructions, and valid `RVE + RVC` ABI.
- **Live dual-unit DFU (`k2busd dfu flash-belt --verify-wake`):** Both units (`0x21` X and `0x22` Y) flashed atomically over `/dev/ttyS5` in `81 × 64 B` chunks via `0xFC`/`0xF0`, immediately verified via the `2.0 s` `--verify-wake` poll loop (`0x21:ver=01024b02,tag=k2b0_023_002` and `0x22:ver=01024b02,tag=k2b0_023_002`).
- **Factory calibration preservation & live `40 Hz` `CS1237` noise floor:** Both units retained bit-for-bit identical `0x0800_3C00` calibration triples across DFU (`X` `place=842`, `Y` `place=834`). Extended diagnostic `0x0F 0x01` confirmed **`cs1237_cfg = 0x1C` (`40 Hz`)** on both units; Moonraker `BELT_TENSION_STATUS` reported healthy tensions (`X = 133 N`, `Y = 132 N`, `hw = 0102`, `sw = 4b02`, `ok = true`). Empirical 4-sample trimmed-mean noise floor: `X` **`0.053 N` RMS** (`0.186 N` p2p vs `0.047 N` @ `10 Hz`) and `Y` **`0.090 N` RMS** (`0.296 N` p2p vs `0.032 N` @ `10 Hz`, still `55×` finer than ±5 N belt tolerance) at `4×` faster `25 ms` refresh.
- **High-speed `1.25 Mbps` RS-485 & bus-burst qualification:** With `DMA1_Channel5` circular RX and dynamic `0x0D` baud promotion, both tensioners sustained **`625,000 bps` (`0/803` errors, `505 fps`)** and **`1,250,000 bps` (`0/3,562` errors, `712 fps`)** interleaved across all 7 `/dev/ttyS5` nodes (including `82 B` FOC telemetry and `103`-chunk `0x17` traces) and cleanly auto-reverted to `230,400 bps` after `11.2 s` of bus silence (`SIGKILL` deadman proof).
