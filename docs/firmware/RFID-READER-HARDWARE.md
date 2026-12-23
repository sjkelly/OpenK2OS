# K2 Plus Side-Spool RFID Reader (`rfd0_010_G21`) Hardware, Protocol & Open-Source Porting Specification

Clean-room hardware interoperability datasheet, wire-protocol reference, and pure-Rust `#![no_std]` (`k2rfid-core` / `k2rfid-fw`) architecture + virtual `GD32E230` emulation blueprint for the side-mounted external spool RFID reader (`0x11`) on the **Creality K2 Plus (`F008`)**.

> **Provenance:** Derived strictly from factual hardware register initialization (`RCU`, `GPIO`, `USART0`, `TIMER2`, `TIMER5`, `FWDGT`, `SCB`/`SysTick`), vector-table and `+0x200` header framing, wire-level RS-485 and I2C protocol behavior, datasheet references for the GigaDevice `GD32E230` and Fudan Micro `FM17522`/`FM17550`/`WS1850S`, and supervised live hardware probing on owned K2 Plus (`F008`) hardware. Zero proprietary source code or stock binary images are included. See [CFS-PROTOCOL.md](CFS-PROTOCOL.md) for the shared RS-485 framing and spool-tag fields, [BELT-TENSIONER-HARDWARE.md](BELT-TENSIONER-HARDWARE.md) for the belt tensioners on the same `/dev/ttyS5` bus, and [MCU-STEPGEN-HARDWARE.md](MCU-STEPGEN-HARDWARE.md) for `mcu:PA5` (`not_pin`).

---

## 1. Silicon Architecture (`G21` = GigaDevice `GD32E230` ARM Cortex-M23)

The K2 Plus side-spool RFID reader module (`rfd0`, fixed RS-485 address **`0x11`**) runs on a **GigaDevice `GD32E230`** (ARMv8-M Baseline / Cortex-M23) microcontroller connected via bit-banged I2C to a **13.56 MHz ISO/IEC 14443A contactless reader IC** (**Fudan Micro `FM17522` / `FM17550` / `WS1850S`**, MFRC522-compatible register map at 7-bit I2C address **`0x28`**), an auto-direction RS-485 transceiver on `/dev/ttyS5` (`230,400` 8N1), and a dedicated hardware notify line (`PA6` → mainboard `mcu:PA5`) signaling fresh spool taps to the host.

| Property | Specification |
| :--- | :--- |
| **Creality Board / Bootloader Tag** | `rfd0_010_G21` (stock app tag `rfd0_000_010`, `21,040 B`) |
| **MCU Silicon** | **GigaDevice `GD32E230`** (ARM **Cortex-M23**, `ARMv8-M Baseline`) |
| **Rust Compilation Target** | **`thumbv8m.base-none-eabi`** (Thumb-1 + Cortex-M23 `SDIV`/`UDIV`/`MOVW`/`MOVT`/`CBZ`) |
| **Flash Memory** | Up to **`64 KiB`** (`0x0800_0000 .. 0x0800_FFFF`, `2` wait states at `72 MHz`, `1 KiB` pages) |
| **SRAM** | **`8 KiB`** (`0x2000_0000 .. 0x2000_1FFF`) |
| **Clock Tree** | **`8.000 MHz` External `HXTAL` Crystal** × **`9` PLL** = **`72.000 MHz`** `SYSCLK` / `AHB` / `APB1` / `APB2` |
| **96-Bit Unique ID (`U_ID`)** | `0x1FFF_F7AC .. 0x1FFF_F7B7` (GD32E230 factory UID; reported by `0xFB` bootloader on `0xA1`) |
| **Watchdog (`FWDGT`)** | `0x4000_3000`, `IRC40K` (`~40 kHz`) / `64` (`PSC = 4`) = `625 Hz`, `RLD = 1000` (`0x3E8`) → **`1.60 s`** timeout |
| **RF Front-End IC** | **`FM17522` / `FM17550` / `WS1850S`** (13.56 MHz ISO14443A / Mifare Classic 1K / NTAG, I2C addr **`0x28`** = `0x50` W / `0x51` R) |
| **RS-485 Bus & Addressing** | `/dev/ttyS5` @ `230,400` 8N1; runtime addr **`0x11`** (+ broadcast **`0xFF`** for `0x0B`); DFU broadcast **`0xFB`** |

### Clock Tree (`8.000 MHz` `HXTAL` × `9` → `72.000 MHz` `SYSCLK`)

```mermaid
flowchart LR
  HXTAL["8.000 MHz External Crystal (HXTAL)"] -->|"PLLSEL=1, PREDV=0 (/1), PLLMF=x9 (0b0111)"| PLL["72.000 MHz PLLCLK"]
  PLL -->|"FMC_WS = 2, AHB=/1, APB1=/1, APB2=/1"| SYSCLK["72.000 MHz SYSCLK / HCLK / PCLK1 / PCLK2"]
  SYSCLK -->|"USART0 BAUD = 72M / 230400 = 312 (0x0138)"| USART0["USART0 RS-485 (230,400 bps, +0.16% err)"]
  SYSCLK -->|"TIMER5 PSC=71 (/72 -> 1 MHz), CAR=999 (/1000)"| TIMER5["TIMER5 1.000 kHz (1 ms) Protocol Tick"]
  SYSCLK -->|"TIMER2 PSC=71 (/72 -> 1 MHz), CAR=249 (/250)"| TIMER2["TIMER2_CH1 4.000 kHz PWM (PA7, muted)"]
  SYSCLK -->|"SysTick / 72,000"| SYSTICK["1 ms Tick & us/ms Delay"]
  IRC40K["~40 kHz IRC40K"] -->|"FWDGT PSC=4 (/64 -> 625 Hz), RLD=1000"| FWDGT["1.60 s Hardware Watchdog"]
```

---

## 2. Flash Memory Map, `+0x200` Header & Bootloader ABI

### Flash Partitioning

| Flash Range | Size | Contents & Porting Contract |
| :--- | ---: | :--- |
| `0x0800_0000 .. 0x0800_2FFF` | **`12 KiB`** | **Factory `rfd0_010_G21` RS-485 Bootloader (`0xFB` / `0xF0`)**. Runs on every reset (`POR`, `FWDGT`, or `0x0B 0x00` `NVIC_SystemReset()`); listens for `0xFB 00 A1 FB FB`, validates `+0x200` CRC-16/BUYPASS, and jumps to `0x0800_3000`. **Never erased or overwritten.** |
| `0x0800_3000 .. 0x0800_31FF` | `512 B` | **ARM Cortex-M23 Vector Table** (`SCB->VTOR = 0x0800_3000`). Entry `[0]` = initial `MSP`, `[1]` = `Reset_Handler | 1`, `[15]` = `SysTick_Handler | 1`, `[33]` = `TIMER5_IRQHandler | 1` (`IRQ 17`), `[43]` = `USART0_IRQHandler | 1` (`IRQ 27`). |
| `0x0800_3200 .. 0x0800_321F` | `32 B` | **`#pragma pack(1)` Bootloader Image Header** (`12 B` ASCII tag + `u16 LE` CRC-16/BUYPASS + `u32 LE` length + `14 B` zero padding). |
| `0x0800_3220 .. end` | `<= 51.5 KiB` | **Application `.text` + `.rodata` + `.data` LMA** (stock image = `21,040 B` ending at `0x0800_8230`; `k2rfid-fw` enforces a conservative `<= 48 KiB` ceiling). |

### Exact `+0x200` (`0x0800_3200`) Image Header

| Offset from `0x0800_3000` | Size | Type | Field |
| :--- | :--- | :--- | :--- |
| `+0x200 .. +0x20B` | `12 B` | ASCII | Firmware version tag (stock: `rfd0_000_010`; open-source `k2rfid-fw`: `k2r0_010_004`) |
| `+0x20C .. +0x20D` | `2 B` | `u16` LE | **`CRC-16/BUYPASS`** (`poly = 0x8005`, `init = 0x0000`, MSB-first, non-reflected, `xorout = 0x0000`) computed across the entire `.bin` with `[+0x20C .. +0x212)` zeroed. Verified on stock `rfd0`: `0x3BC2`. |
| `+0x20E .. +0x211` | `4 B` | `u32` LE *(unaligned)* | Exact `.bin` byte length (stock: `21040` = `0x00005230`) |
| `+0x212 .. +0x21F` | `14 B` | `u8[14]` | Zero padding (`0x00`) before `.text` resumes at `+0x220` |

---

## 3. Complete `GD32E230` Pinout & Peripheral Map

Note: On `GD32E230`, `GPIOA` sits on the AHB2 bus at **`0x4800_0000`** (`CTL` `+0x00`, `OMODE` `+0x04`, `OSPD` `+0x08`, `PUD` `+0x0C`, `ISTAT` `+0x10`, `OCTL` `+0x14`, `BOP` `+0x18`, `AFSEL0` `+0x20`, `AFSEL1` `+0x24`, `BC` `+0x28`), clocked by `RCU->AHBEN |= (1 << 17)` (`PAEN`).

| Pin | Mode / AF | Peripheral / IRQ | Direction | Signal & Hardware Function |
| :--- | :--- | :--- | :--- | :--- |
| **`PA0`** | `Out_PP` (`50 MHz`, idle `HIGH`) | Software Bit-Banged I2C | Out | **`FM175XX` I2C `SCL`** (7-bit slave address **`0x28`** = `0x50` write / `0x51` read) |
| **`PA1`** | Dynamic `Out_PP` / `IN_FLOATING` | Software Bit-Banged I2C | Bi-dir | **`FM175XX` I2C `SDA`** (idle `HIGH`; switched to input during ACK and byte read) |
| **`PA6`** | `Out_PP` (`50 MHz`, init `LOW`) | Software GPIO | Out | **Host Spool-Tap Notification (`not_pin` → `mcu:PA5`)** — driven **`HIGH`** when a valid RFID tag is decoded and latched; cleared **`LOW`** when the host reads the tag via `func 0x02` |
| **`PA7`** | `AF1` (`Out_PP`, `50 MHz`) | **`TIMER2_CH1`** (`0x4000_0400`) | Out | Auxiliary `4.000 kHz` PWM (`PSC = 71`, `CAR = 250`; initialized and immediately muted to `CH1CV = 0` at boot in stock firmware) |
| **`PA9`** | `AF1` (`PU`, `50 MHz`) | **`USART0_TX`** (`0x4001_3800`) | Out | **RS-485 `230,400` (boot) / dynamic `625,000` / `1,250,000` 8N1 Transmit** (auto-direction RS-485 transceiver) |
| **`PA10`** | `AF1` (`PU`, `50 MHz`) | **`USART0_RX`** (`DMA_CH2` `256 B` circular ring in `k2rfid-fw`; `USART0_IRQn` in stock) | In | **RS-485 `230,400` / `625,000` / `1,250,000` 8N1 Receive** (`k2rfid-fw` uses hardware circular `DMA_CH2` via `USART0_CTL2.DENR = 1` for zero-drop reception during bit-banged I2C) |
| **`PA13`/`PA14`** | Default `AF0` | **ARM 2-Wire `SWDIO` / `SWCLK`** | Bi-dir | SWD debug/programming pins (untouched) |

### Interrupts & Hardware Peripherals
- **`USART0` (`0x4001_3800`, `IRQ 27`, `vec[43]`):** `230,400` 8N1 (`BAUD = 72,000,000 / 230,400 = 312` = `0x0138`). Uses `RBNE` (byte RX) plus `RT` (`USART_RT = 230` bit-times = `1.0 ms` inter-frame gap) and clears `ORERR`/`FERR` flags cleanly. Filters frames inline by preamble `0xF7` and address `0x11` or `0xFF` before enqueuing into the `1,024 B` RX ring.
- **`TIMER5` (`0x4000_1000`, `IRQ 17`, `vec[33]`):** Basic 16-bit timer configured for `1.000 ms` (`PSC = 71`, `CAR = 999`). Drains the `USART0` RX ring, assembles complete `0xF7` frames with a `100 ms` partial-frame timeout, verifies CRC-8/SMBUS (replying with `status = 0x02` on CRC error for unicast `0x11`), and dispatches `func 0x02`, `0x14`, and `0x0B`.
- **`FWDGT` (`0x4000_3000`):** Free watchdog (`PSC = 4` → `/64` = `625 Hz`, `RLD = 1000` → **`1.60 s`**), reloaded in the main loop (`FWDGT_CTL = 0xAAAA`).

---

## 4. `FM17522` / `FM17550` / `WS1850S` I2C Register & RFID Tag Protocol

### 4.1 Bit-Banged I2C Framing (`PA0` = `SCL`, `PA1` = `SDA`)
- **Write Register (`reg & 0x3F`, `val`):** `[START] → [0x50] → (ACK) → [reg & 0x3F] → (ACK) → [val] → (ACK) → [STOP]`
- **Read Register (`reg & 0x3F`):** `[START] → [0x50] → (ACK) → [reg & 0x3F] → (ACK) → [STOP] → [START] → [0x51] → (ACK) → <val> → (NACK) → [STOP]`
- Bit timing uses `~1–2 µs` `SCL` high and `~2–10 µs` `SCL` low (~`80–200 kHz` standard-mode I2C, well within the `400 kHz` Fast-Mode rating of `FM175XX`/`WS1850S`).

### 4.2 Reader Initialization & ISO/IEC 14443A Activation Sequence
1. **Soft Reset:** Write `CommandReg (0x01) = 0x0F`, delay `1 ms`, read `CommandReg (0x01)` and verify `val == 0x20` (Idle / PowerDown cleared).
2. **RF Analog Configuration:**

| Reg | Name | Value | Purpose |
| :---: | :--- | :---: | :--- |
| `0x24` | `ModWidthReg` | `0x26` | ISO14443A 106 kbps Miller modulation width |
| `0x15` | `TxASKReg` | `|= 0x40` | `Force100ASK = 1` (100% ASK modulation for Type A) |
| `0x27` | `GsNReg` | `0xF0` | Antenna driver N-conductance |
| `0x28` | `CWGsPReg` | `0x1F` | Antenna driver P-conductance |
| `0x0C` | `ControlReg` | `0x10` | `Initiator = 1` (Reader/PCD mode) |
| `0x26` | `RFCfgReg` | `0x40` | Receiver gain (`RxGain = 33 dB`) |
| `0x18` | `RxThresholdReg` | `0x54` | Bit decoder `MinLevel = 5`, `CollLevel = 4` |
| `0x14` | `TxControlReg` | `|= 0x03` | Enable TX1 + TX2 13.56 MHz RF carrier (+ `10 ms` settle) |

3. **ISO14443A WUPA & Anticollision/Select:**
   - **WUPA:** Clear TX/RX CRC (`TxModeReg 0x12 = 0x00`, `RxModeReg 0x13 = 0x00`), flush FIFO (`FIFOLevelReg 0x0A = 0x80`), write `0x52` (`WUPA`) to `FIFODataReg (0x09)`, `CommandReg = 0x0C` (`Transceive`), `BitFramingReg (0x0D) = 0x87` (`StartSend` + 7-bit short frame), wait `1 ms`, read `2 B` `ATQA` from FIFO.
   - **Anticollision CL1:** Flush FIFO, write `[0x93, 0x20]`, `Transceive`, `BitFramingReg = 0x80`, wait `2 ms`, read `5 B` (`UID[0..3]` + `BCC`), verify `UID[0] ^ UID[1] ^ UID[2] ^ UID[3] == BCC`.
   - **Select CL1:** Enable TX/RX CRC (`TxModeReg = 0x80`, `RxModeReg = 0x80`), write `[0x93, 0x70, UID[0..3], BCC]`, `Transceive`, wait `2 ms`, read `1 B` `SAK`.
   - **Cascade Level 2 (7-byte UID / NTAG):** If `ATQA != [0x04, 0x00]`, repeat anticollision (`[0x95, 0x20]`) and select (`[0x95, 0x70, UID2[0..3], BCC2]`).

### 4.3 Spool Tag Read, Decryption & 40-Byte ASCII Record Layout

1. **Mifare Classic 1K (`ATQA == [0x04, 0x00]`):**
   - **Sector 1 Key A Derivation:** Repeat the 4-byte `UID` four times (`uid || uid || uid || uid`, `16 B`), encrypt with **AES-128-ECB** using the Creality tag auth key, and take the first `6 B` as Mifare `Key A` (falls back to default key `FF FF FF FF FF FF` for unencrypted plain tags if encrypted read fails).
   - **Sector 1 Authenticate (`MFAuthent = 0x0E`):** Load `[0x60, block_addr=4, key[0..6], uid[0..4]]` into FIFO, issue `CommandReg = 0x0E`, `BitFramingReg = 0x80`, wait `10 ms`, verify `Status2Reg (0x08) & 0x08` (`MFCrypto1On == 1`).
   - **Block Read (`0x30`):** Read blocks **`4`**, **`5`**, and **`6`** (`16 B` each, CRC enabled).
   - **Payload Decryption:** Decrypt each 16-byte block with **AES-128-ECB** using the Creality tag payload key.
   - **40-Byte Record Assembly:**
     - `record[0..16]  = block4[0..16]`, with `record[11]` normalized to ASCII `'1'` (`0x31`)
     - `record[16..32] = block5[0..16]`, with `record[17]` normalized to ASCII `'0'` (`0x30`)
     - `record[32..40] = block6[0..8]`
2. **NTAG / Ultralight Fallback (`ATQA != [0x04, 0x00]`):**
   - Reads pages `4..7` (`cmd 0x30 0x04`, `16 B`) and `8..11` (`cmd 0x30 0x08`, `16 B`) without Mifare auth and formats the first `20 B` as `40` uppercase ASCII hex characters.

#### 40-Byte Creality Spool Record Field Map (Matches CFS `0x02` Format)

| Byte Offset | Length | Field | Example / Meaning |
| :---: | :---: | :--- | :--- |
| `0` | `1` | `month` | Production month code (ASCII hex/alphanumeric) |
| `1..2` | `2` | `day` | Production day (`01`..`31`) |
| `3..4` | `2` | `year` | Production year (`24`, `25`, ...) |
| `5..8` | `4` | `supplier` | Supplier code (e.g. `0276`) |
| `9..10` | `2` | `batch` | Batch code (e.g. `A2`) |
| `11..16` | `6` | `mat_id` | Material ID (leading `'1'` + 5 digits, e.g. `101001` = Hyper PLA) |
| `17..23` | `7` | `color` | Leading `'0'` + 6-digit RGB hex (e.g. `0FFFFFF` = white) |
| `24..27` | `4` | `len` | Spool length in meters (`0330` = 330 m ≈ 1 kg) |
| `28..33` | `6` | `number` | Serial number |
| `34..39` | `6` | `reserve` | Reserved (`000000`) |

### 4.4 Tap-and-Latch State Machine (Why `card_valid` Persists After Spool Tap)
On the K2 Plus side-spool holder, the user taps the filament spool briefly against the side RFID reader before hanging it on the rack (moving the tag out of RF range). Accordingly, the firmware state machine:
- **State `0` (Idle):** Polls `FM175XX` every `100 ms`; when a tag is detected, debounces `50 ms` and re-verifies presence before advancing to State `2`.
- **State `2` (Read & Decode):** Attempts up to `2` encrypted reads (plus plain-key fallback in `k2rfid-fw`). On success, stores the 40-byte ASCII record, latches **`card_valid = 1`**, drives **`PA6 = HIGH`** (`not_pin` → `mcu:PA5`), and transitions to State `3`.
- **State `3` (Present / Cooldown):** Waits for the tag to leave the RF field (`100 ms` poll + `100 ms` double-check), then holds a **`2.0 s`** cooldown (20 × `100 ms` while feeding `FWDGT`) before returning to State `0` ready for the next spool tap — **preserving the latched 40-byte record (`card_valid = 1`)** so host `func 0x02` reads succeed even after the user removes the spool from the reader antenna!

---

## 5. RS-485 Application & `0xFB` Bootloader DFU Protocol

### 5.1 Application Commands (`addr = 0x11`, plus `0xFF` for `0x0B`)

| `func` | Name | Request `data` | Reply `data` (`status = 0x00`) | Behavior |
| :---: | :--- | :--- | :--- | :--- |
| **`0x02`** | `READ_TAG` | `[]` (`0 B`) | `40 B` ASCII spool record if `card_valid == 1`, else `7 B` `"unknown"` | Clears **`PA6 = LOW`** (`not_pin`), then replies with the latched 40-byte spool string or `"unknown"`. |
| **`0x14`** | `READ_VERSION` | `[]` (`0 B`) | `27 B`: `"010"` + `24` zero/metadata bytes | Stock returns `"010"` + 24 NULs (`len = 0x1E`, live-verified). `k2rfid-fw` keeps the exact `27 B` length with `"010"` prefix and `k2r0_010_004` tag in the trailing metadata bytes (`"010\0k2r0_010_004\0..."`), preserving 100% stock host compatibility while identifying open-source firmware. |
| **`0x0B`** | `ENTER_BOOT` | `[0x00]` (`1 B`) | *(none — immediate reset)* | Accepted on `0x11` and `0xFF`. When `data[0] == 0x00`, disables interrupts (`cpsid i`) and issues `SCB->AIRCR = 0x05FA_0004` (`SYSRESETREQ`) to reboot into the factory `0xFB` bootloader. Ignores `data[0] != 0x00` (e.g., CFS `0xFF 00 0B 01`). |
| **`0x0D`** | `SET_BAUD` *(open-source addition)* | `[baud_code, 0xA5, 0x5A]` (`3 B`) | Unicast: `[baud_code, 0xA5, 0x5A]` (sent at old baud); Broadcast `0xFF`: none | Switches `USART0` baud rate (`0 = 230,400` `BAUD=312`, `1 = 625,000` `BAUD=115`, `2 = 1,250,000` `BAUD=58`). Always boots at `230,400` and auto-reverts to `230,400` after `10.0 s` without a valid CRC-8 `0xF7` frame. |
| **`0x0F`** | `READ_TAG_DIAG` *(open-source addition)* | `[]` (`0 B`) | `12 B` ASCII (`k2r0_010_004`) + `6 B` RF/I2C health flags (`fm175xx_ok`, `chip_ver`, `card_valid`, `pa6_state`, `read_count`, `i2c_err`) | Non-intrusive health telemetry for `k2busd` & `k2klippy`; populated immediately at boot via startup `probe_chip()` before the main loop starts. |
| **`0x15`** | `READ_META` *(open-source addition)* | `[]` (`0 B`) | `[0x00]` if no card, else `[tag_kind, uid_len, uid[..], ndef_kind, ndef_len, ndef_utf8[..]]` (`<= 64 B`) | Returns full 4/7-byte UID, tag type (Creality Mifare, plain Mifare, NTAG213/215/216), and parsed NFC Forum Type 2 TLV/NDEF payload (Well-Known Text/URI, MIME JSON / OpenPrintTag / Spoolman) while keeping `0x02` 100% Creality-compatible. |

CRC errors on unicast `0x11` frames return `status = 0x02` with echoed `func` and `0 B` data (matching stock `0x08004284`).

### 5.2 Factory `0xFB` / `0xF0` RS-485 Bootloader DFU Protocol

| Step | TX `addr` | TX Payload `[status, func, ...]` | Expected Reply | Notes |
| :--- | :---: | :--- | :--- | :--- |
| **0. Enter Boot** | `0x11` | `00 0B 00` | *(none)* | Triggers immediate `NVIC_SystemReset()`; bootloader starts within `~50–150 ms`. |
| **1. Discover UID** | `0xFB` | `00 A1 FB FB` | `addr = 0xFB`, `00 A1 [04, 01,] uid[0..12]` | Device type `0x04` = `DEV_TYPE_RFID`, mode `0x01` = bootloader. |
| **2. Assign DFU Addr** | `0xFB` | `00 A0 11 uid[0..12]` | `addr = 0x11`, `00 A0 ...` | Stock `mcu_util_485` assigns `0x11` (`17`). |
| **3. Get Boot Version** | `0x11` | `00 F0 00` | ASCII `rfd0_010_G21-rfd0_000_010` (`25 B`) | Live-verified on K2 Plus `0x11`; verifies target is a `G21` RFID reader before writing. |
| **4. Get Sector Size** | `0x11` | `00 F0 03` | `[0xE0]` (`-32` → **`128 B`**) | Signed `s = code as i8`: `s > 0 => s * 1024 B`, `s < 0 => (-s) * 4 B`. Live-verified `0xE0` (**`128 B`**). |
| **5. Update Request** | `0x11` | `00 F0 01` | `00 F0 75` | **NEVER send `00 F0 06`** (CFS-only private erase). |
| **6. App Length** | `0x11` | `00 F0 <len_u32_le>` | `00 F0 75` | Guarded `len <= 49,152 B` (`48 KiB`). |
| **7. Firmware Chunks** | `0x11` | `00 F0 <chunk[0..N]>` | `00 F0 75` (mid) / `00 F0 20` (final CRC OK) | Chunk size `<= min(sector_size, 240)` bytes. |
| **8. Start App** | `0x11` | `00 F0 02` | `00 F0 75` | Bootloader jumps to `0x0800_3000`. |

---

## 6. Pure-Rust `k2rfid-fw` Architecture & Verification Plan

`k2rfid-core` (portable `#![no_std]` crate) + `k2rfid-fw` (`GD32E230` `thumbv8m.base-none-eabi` binary) implement:
1. **Clean Bootloader Handoff:** `Reset_Handler` disables interrupts, loads `MSP`, sets `SCB->VTOR = 0x0800_3000`, clears all NVIC `ICER`/`ICPR` flags left by the `12 KiB` bootloader, initializes `.data`/`.bss`, configures the `72 MHz` `HXTAL × 9` PLL, and arms `FWDGT` (`1.60 s`).
2. **Full `FM175XX` / ISO14443A / Mifare Classic 1K / NTAG Stack + AES-128-ECB:** Zero external crypto crates — compact constant-table `#![no_std]` AES-128-ECB encrypt/decrypt (`~1.2 KiB` Flash) tested against FIPS 197 NIST vectors and synthetic Creality spool tags.
3. **Resilient I2C & RF Diagnostics (`func 0x0F`):** Tracks `FM175XX` soft-reset status, `VersionReg (0x37)`, I2C error count, and tag decode count so `k2busd` and `k2klippy` (`SIDE_RFID_STATUS` / `SIDE_RFID_READ`) can verify end-to-end RF front-end health on a live printer even without a physical tag tapped.
4. **Instruction-Level `GD32E230` Cortex-M23 SIL & DFU Emulator:** Validated in `k2busd/tests/gd32e230_emu_dfu.rs` with a full Thumbv8-M Baseline emulator modeling `RCU`, `GPIOA`, `USART0`, `TIMER2`, `TIMER5`, `SysTick`, `FWDGT`, bit-banged I2C slave `FM175XX` + virtual encrypted Mifare Classic 1K Creality spool tag, and factory `0xFB` bootloader — exercising full DFU + rollback, card absent → card tap → `PA6` notify → `0x02` read → `PA6` clear → cooldown cycles.

---

## 7. Live K2 Plus (`F008`) Commissioning Results

Validated end-to-end on owned K2 Plus (`F008`, mainline Linux `6.18.64-k2plus`, `k2host`):
- **Artifact footprint (`k2r0_010_004`):** `k2rfid-gd32e230.bin` = **`12,232 B` (`11.95 KiB`)** vs. stock `21,040 B` (`-41.9%`), `.data = 0 B`, static SRAM = `272 B` (`7,920 B` stack headroom out of `8,192 B` SRAM, including the `256 B` hardware circular `DMA_CH2` RX ring). Statically audited by `nix/verify-gd32e230-fw.py` for Cortex-M23 (`thumbv8m.base-none-eabi`), zero FPU, and zero FMC erase/program register references (`0x4002_2004..0x4002_2FFF`).
- **Low-power standby, `10×` idle wakeup reduction & NDEF (`k2r0_010_004`):** Drops `FM175XX` into `~10 µA` soft `PowerDown` (`CommandReg = 0x10`) across each `100 ms` idle poll gap (polling bit 4 self-clear on wake) and halts the `GD32E230` Cortex-M23 core in `WFI` sleep (`SLEEPDEEP = 0`) while slowing `TIMER5` from `1 kHz` (`1 ms`) to **`100 Hz` (`10 ms`, `CAR = 9,999`)** during `>= 20 ms` idle sleeps (cutting idle CPU wakeups **`10×`** while `USART0` `IDLEIE` still wakes in `< 10 µs` without touching `USART0_RDATA`). Decodes NFC Forum Type 2 TLV/NDEF (OpenPrintTag / Spoolman / URI / Text) via `func 0x15` and drives event-driven `[k2_side_rfid] notify_pin: ~PA5` (internal pull-down, `EXTI5` `0 Hz` idle polling on `mcu`).
- **Live automatic DFU & `1.25 Mbps` wakeup verification (`k2-fleet-autoheal` / `k2-flash-fleet --auto`):** Automatically detected and flashed `k2r0_010_003 → k2r0_010_004` on OS boot over `/dev/ttyS5` in `96 × 128 B` chunks via `0xFB`/`0xF0`; `--verify-wake` immediately confirmed `"tag=k2r0_010_004 fm175xx_ok=1 chip_ver=0xa2 card_valid=0 pa6=0 reads=0 i2c_err=0"`, `20/20` consecutive `0x15` bursts at `1.25 Mbps` completed in `0.180 s` (`0` retries), `func 0x14` returns stock-compatible `27 B` `"010\0k2r0_010_004..."`, and `func 0x02` returns `"unknown"` when no spool is tapped.
- **High-speed `1.25 Mbps` RS-485 qualification:** With `DMA_CH2` circular RX, `USART0` `IDLEIE` + `WFI` sleep, and automatic `1.25 Mbps ↔ 230.4 kbps` dynamic baud scaling, `0x11` sustained **`625,000 bps` (`0/803` errors)** and **`1,250,000 bps` (`0/3,562` errors, `712 fps`)** across all 7 `/dev/ttyS5` nodes and cleanly auto-reverted to `230,400 bps` after `11.2 s` of bus silence (`SIGKILL` deadman proof).
