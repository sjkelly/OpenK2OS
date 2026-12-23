# K2 / K2 Plus Step-Generation & Toolhead MCU Hardware, Protocol & Open-Source Porting Specification

Clean-room hardware interoperability datasheet, wire-protocol reference, and pure-Rust `#![no_std]` (`k2mcu-fw`) architecture + virtual emulation blueprint for the **mainboard step-generation MCU (`mcu`, `GD32F303RET6`)** and **toolhead MCU (`nozzle_mcu`, `GD32F303CBT6`)** on the **Creality K2 (`F021`)**, **K2 Pro (`F012`)**, and **K2 Plus (`F008`)**.

> **Provenance:** Derived strictly from factual hardware register initialization (`RCU`, `PMU`, `AFIO`, `GPIO`, `USART`, `ADC`, `IWDG`, `SCB`/`DWT`/`SysTick`), vector-table and `+0x200` header framing, wire-level protocol behavior, and supervised read-only live hardware probing on owned K2 Plus (`F008` / `CR0CN240319C13`) silicon. Zero proprietary source code or binary images are included. See [HARDWARE-AND-OS.md](../platform/HARDWARE-AND-OS.md) for the host Allwinner `T113-i` wiring, [MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md) for the `CH32V303` closed-loop FOC servos, and [PRTOUCH.md](../guides/PRTOUCH.md) for host-side `k2prtouch` probing.

---

## 1. Complete Programmable Silicon Audit (100% Open-Source Across All 10 Printer MCUs)

The host OS (`k2os` + mainline Linux `6.18.64` + unified Rust `k2host`) and **all 10 printer MCUs** on K2 Plus (`F008`) now run 100% open-source `#![no_std]` Rust firmware (bundled in SquashFS and self-healed via `/usr/bin/k2-flash-fleet`):

| Subsystem | Creality Tag | Silicon & Core | Bus / Link | Current Status | Priority for Full Open-Source Stack |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Host Controller** | Allwinner `T113-i` (`F008`) | Dual ARM Cortex-A7 (`1.2 GHz`) | eMMC / Ethernet / Wi-Fi | **Open-Source** (`k2os` + `6.18.64` + `k2host`) | Complete *(stock `TOC1` U-Boot/OP-TEE & Wi-Fi `fw_bcm43456c5_ag.bin` remain standard SoC blobs)* |
| **Axis & Extruder FOC Servos (`X/Y/Z/Z1/E`)** | `mot0_023_C30` / `mot0_022_C30` | WCH `CH32V303CBT6` (`RV32IMACFXW` @ `144 MHz`) | `/dev/ttyS5` RS485 (`X..Z1`) & `nozzle_mcu` `USART3` (`E`) | **Open-Source** (`k2foc-fw`) | Complete (live-verified on all 5 axes) |
| **Mainboard Step-Gen MCU (`mcu`)** | `mcu0_140_G32` *(older: `mcu0_130_G32`)* | **GigaDevice `GD32F303RET6`** (ARM Cortex-M4F, `64-pin`, `512 KiB` Flash / `64 KiB` SRAM) | `/dev/ttyS2` (`1,250,000` / `625,000` / `230,400` auto-baud; `115,200` DFU) | **Open-Source** (`k2mcu-fw` / `k2mc_001_002`) | **Complete** — live print-verified on K2 Plus (`X/Y/Z/Z1` `STEP`/`DIR`, AC bed & chamber PTC heaters/ADCs + 2-regime on-MCU `McuThermalGuard`, `25 kHz` `TIMER0` PTC fan, `2 kHz` aux/exhaust/LEDs, `EXTI` `ButtonsGroup`, `z_align`, `prtouch_step`, `fancheck`) |
| **Toolhead Step-Gen MCU (`nozzle_mcu`)** | `noz0_130_G30` | **GigaDevice `GD32F303CBT6`** (ARM Cortex-M4F, `48-pin`, `128 KiB` Flash / `32 KiB` SRAM) | `/dev/ttyS3` (`1,250,000` / `625,000` / `230,400` auto-baud; `115,200` DFU) | **Open-Source** (`k2mcu-fw` / `k2nz_001_002`) | **Complete** — live print-verified on K2 Plus (`E` `STEP`/`DIR`, hotend heater/ADC + 2-regime on-MCU `McuThermalGuard`, `25 kHz` `TIMER0` part fan + `EXTI13` tach, `LIS2DW`, `CS1237` `prtouch_pres`, `1.25M` `USART3` `transparent_send` bridge to `022` FOC) |
| **Auto Belt Tensioners (`0x21`, `0x22`)** | `bet0_023_C03` | WCH `CH32V003` (`RV32EC` @ `48 MHz`, `16 KiB` / `2 KiB`) | `/dev/ttyS5` RS485 (`1,250,000` active / `230,400` standby) | **Open-Source** (`k2belt-fw` / `k2b0_023_002`) | Complete (live-verified `40 Hz` `CS1237` + `DMA1_Channel5`) |
| **Side-Spool RFID Reader (`0x11`)** | `rfd0_010_G21` | GigaDevice `GD32E230` (`Cortex-M23`, `64 KiB` / `8 KiB`) | `/dev/ttyS5` RS485 (`1,250,000` active / `230,400` standby) | **Open-Source** (`k2rfid-fw` / `k2r0_010_004`) | Complete (live-verified `FM175XX` `PowerDown` + `10 ms` `TIMER5` `WFI` + `0x15` NDEF + `~PA5` notify) |
| **External CFS Accessory** | `cfs0_*` / `cfs6_*` | External multi-spool box MCU(s) | `/dev/ttyS5` RS485 (`0x01`/`0xFE`) | Stock | Optional external accessory |

> [!NOTE]
> **No `bed_mcu` / `leveling_mcu` exists on the K2 series (`F021` / `F012` / `F008`):** Although legacy K1 comments and init scripts mention `bed0_*` / `GD32E230F8P6` on `/dev/ttyS4`, Creality's K2 updater explicitly sets `skip_bed0=true` and all bed-contact load-cell sensing runs directly through the toolhead `nozzle_mcu` (`CS1237` on `PB13`/`PB14` → `PA15` → `mcu:PC7`).

### Stock Firmware Lineage & Exact Delta Between `mcu` and `nozzle_mcu`

Both live MCUs on K2 Plus (`1.1.8.0` OTA) were built from the **exact same Klipper commit** (`1.1.0.48-293-g493f9a0f-dirty`, GCC 9.2.1 `arm-none-eabi`, Dec 20 2024) and expose identical **75 commands and 32 responses**:

| Property | `mcu` (`mcu0_140_G32-mcu0_022_000`) | `nozzle_mcu` (`noz0_130_G30-noz0_021_000`) | Older `mcu0_130_G32-mcu0_020_000` |
| :--- | :--- | :--- | :--- |
| **Live-Verified on K2 Plus (`F008`)** | **Yes** (`live == OTA` bit-for-bit) | **Yes** (`live == OTA` bit-for-bit) | Reference baseline (Jun 2024, `72` cmds / `29` resps; lacks `safeDist`, `transparent_send`, `finetuning`) |
| **MCU Identifier (`MCU`)** | `gd32f303xe` (`GD32F303RET6`) | `gd32f303xb` (`GD32F303CBT6`) | `gd32f303xe` |
| **Application Image Size** | `30,948 B` (`0x0800_3000..0x0800_A8E4`) | `30,872 B` (`0x0800_3000..0x0800_A898`) | `28,812 B` |
| **Initial SP / Heap Ceiling** | `0x2001_0000` (`64 KiB` SRAM; heap `< 0x2000_FE00`) | `0x2000_8000` (`32 KiB` SRAM; heap `< 0x2000_7E00`) | `0x2001_0000` |
| **Static RAM Usage (`.data` + `.bss`)** | `~9.3 KiB` (`0x2000_0000..0x2000_2468`) | `~9.3 KiB` (`0x2000_0000..0x2000_2468`) | `~9.1 KiB` |
| **Live Bootloader Version (`0x00FF`)** | `mcu0_140_G32-mcu0_022_000` (`chk = 0x07`) | `noz0_130_G30-noz0_021_000` (`chk = 0xE7`) | `mcu0_130_G32-...` |
| **Live Bootloader Sector Code (`0x03FC`)** | `0x02 0xFD` → **`2,048 B`** | `0x02 0xFD` → **`2,048 B`** *(erases 2 × 1 KiB pages)* | `2,048 B` |
| **`+0x200` Header CRC-16 Algorithm** | **`CRC-16/XMODEM`** (`poly = 0x1021`, `0x0EAE`) | **`CRC-16/BUYPASS`** (`poly = 0x8005`, `0x9B3B`) | **`CRC-16/XMODEM`** (`poly = 0x1021`, `0x8079`) |
| **`USART3` (`transparent_send`) Baud / Poll** | `460,800` (`BRR = 0x0082`) / `1,300` cyc (`10.83 µs`) | **`230,400`** (`BRR = 0x0104`) / `2,600` cyc (`21.67 µs`) | Not compiled |
| **`INITIAL_PINS` (Applied Before `IWDG`/`USART2`)** | `!PB1,!PB2,!PB3,!PB4,!PA0,PB0,PA12,!PC8,!PC12` | `!PB1,!PB3,!PB8,!PB15` | Same as `mcu0_140` |
| **Live `move_count` (Klipper Pool)** | `3,348` move slots | `1,361` move slots | — |

Binary diffing `mcu0_140` and `noz0_130` confirms **only four functional differences** across the entire `30 KiB` image: (1) SRAM top (`64 KiB` vs. `32 KiB`), (2) `+0x200` tag & CRC-16 polynomial, (3) `USART3` `transparent_send` baud/poll rate, and (4) `INITIAL_PINS` + `MCU` dictionary metadata. A single shared `#![no_std]` Rust firmware crate (`k2mcu-core` + `k2mcu-fw`) with two board profiles cleanly covers **both** boards.

---

## 2. Flash Memory Map, `+0x200` Header Split & Bootloader ABI

### Flash Partitioning

| Flash Range | Size | Contents & Porting Contract |
| :--- | :--- | :--- |
| `0x0800_0000 .. 0x0800_2FFF` | **`12 KiB`** | **Factory UART Bootloader** (`115,200` 8N1 raw). Runs on every reset (`POR`, `PE12`, `IWDG`, or `NVIC_SystemReset()`) for a `~2.5–3.5 s` window listening for `0x75`. On `nozzle_mcu`, also implements the `0x04FB` / `0x05FA` transparent UART bridge used to flash the `022` extruder FOC servo. **Preserve strictly untouched** (zero `0x4002_2xxx` FMC instructions in application firmware). |
| `0x0800_3000 .. 0x0800_31FF` | `512 B` | **ARM Cortex-M4 Vector Table** (`SCB->VTOR = 0x0800_3000`). Entry `[0]` = initial `MSP` (`0x2001_0000` on `mcu`, `0x2000_8000` on `nozzle_mcu`), `[1]` = `Reset_Handler | 1`, `[15]` = `SysTick_Handler | 1`, `[54]` = `USART2_IRQHandler | 1` (IRQ 38). |
| `0x0800_3200 .. 0x0800_321F` | `32 B` | **`#pragma pack(1)` Bootloader Image Header** (`18 B` fields + `14 B` zero padding; no cryptographic signature). |
| `0x0800_3220 .. end` | `<= 500 KiB` (`mcu`) / `<= 116 KiB` (`noz0`) | **Application `.text` + `.rodata` + `.data` LMA**. Stock images are `~30.9 KiB`; `k2mcu-fw` enforces a conservative `96 KiB` ceiling (`<= 0x0801_B000`) on both boards. |

### Exact `+0x200` (`0x0800_3200`) Image Header & Critical CRC-16 Polynomial Split

> [!CAUTION]
> **CRC-16 Polynomial Split (`mcu0` vs. `noz0`):** Even though both boards share the identical `mcu_util` UART bootloader wire protocol and identical `+0x200` struct layout, their factory bootloaders verify **different CRC-16 polynomials** over the full `.bin` image with the 6-byte region **`[+0x20C .. +0x212)` (`app_crc16` + `app_len`) zeroed**:
> - **`mcu0_*_G32` (`mcu`, `GD32F303RET6`):** **`CRC-16/XMODEM`** (`poly = 0x1021`, `init = 0x0000`, non-reflected, `xorout = 0x0000`) — verified on both `mcu0_130` (`0x8079`) and `mcu0_140` (`0x0EAE`).
> - **`noz0_*_G30` (`nozzle_mcu`, `GD32F303CBT6`)** *(and `mot*_C30`, `bet0_023_C03`, `rfd0_010_G21`)*: **`CRC-16/BUYPASS`** (`poly = 0x8005`, `init = 0x0000`, non-reflected, `xorout = 0x0000`) — verified on `noz0_130` (`0x9B3B`).
>
> Using the wrong polynomial causes the bootloader to reject the final chunk with `0x1F 0xE0` (CRC mismatch) and refuse to boot the image. `tools/mcu/k2mcu_image.py` and `k2busd dfu` must select and validate the polynomial strictly per target board.

| Offset from `0x0800_3000` | Size | Type | Field |
| :--- | :--- | :--- | :--- |
| `+0x200 .. +0x20B` | `12 B` | ASCII | Firmware version tag (`mcu0_022_000` / `noz0_021_000` or open-source `k2mc_001_000` / `k2nz_001_000` — must match `XXXX_XXX_XXX` so stock `mcu_update` parsers remain happy) |
| `+0x20C .. +0x20D` | `2 B` | `u16` LE | `app_crc16` (`CRC-16/XMODEM` for `mcu0`, `CRC-16/BUYPASS` for `noz0`) with `[+0x20C..+0x212)` zeroed |
| `+0x20E .. +0x211` | `4 B` | `u32` LE *(unaligned)* | Exact `.bin` byte length |
| `+0x212 .. +0x21F` | `14 B` | `u8[14]` | Zero padding before executable `.text` resumes at `+0x220` (`0x0800_3220`) |

### `mcu_util` Bootloader Wire Protocol (`115,200` 8N1 Raw)

Every framed packet appends a 1-byte ones'-complement byte sum: `chk = (~sum(payload)) & 0xFF` (except the bare 1-byte `0x75` handshake):

| Step | Host TX | Bootloader RX | Semantics & Live-Verified Notes |
| :--- | :--- | :--- | :--- |
| **1. Handshake** | `[0x75]` *(1 B)* | `[0x75]` *(1 B)* | Send repeatedly during boot window (`~25–80 ms` spacing). Live-verified ACK in **`62 ms`** after Klipper `reset`. Once `0x75` is ACKed, the bootloader **cancels its auto-boot timeout and waits indefinitely** until `0x02 0xFD` or reset. |
| **2. Get Version** | `[0x00, 0xFF]` | `25 B` ASCII + `1 B` `~sum` (`26 B`) | Live `mcu`: `mcu0_140_G32-mcu0_022_000` (`0x07`); live `nozzle_mcu`: `noz0_130_G30-noz0_021_000` (`0xE7`). |
| **3. Get Sector Size** | `[0x03, 0xFC]` | `[code, ~code]` (`2 B`) | Signed `s = code as i8`: `s > 0 => s * 1024 B`, `s < 0 => (-s) * 4 B`. Live-verified `[0x02, 0xFD]` (**`2,048 B`**) on **both** `mcu` and `nozzle_mcu`. |
| **4. Update Request** | `[0x01, 0xFE]` | `[0x75, 0x8A]` | Arms flash-update state machine. *(Never sent during read-only probes.)* |
| **5. App Length** | `[u32_le(len), ~sum]` (`5 B`) | `[0x75, 0x8A]` | Total unpadded `.bin` length in bytes. |
| **6. Data Chunks** | `[chunk[0..N], ~sum]` | `[status, ~status]` (`2 B`) | Streamed in `<= sector_size` chunks (final chunk unpadded). `0x75 0x8A` = ready for next chunk; `0x20 0xDF` = flash complete & `+0x20C` CRC-16 OK; `0x1F 0xE0` = checksum/CRC fail (host retries from `0x01 0xFE` up to 3×); `0x21 0xDE` = flash erase/program error (abort). |
| **7. Start App** | `[0x02, 0xFD]` | `[0x75, 0x8A]` | Releases bootloader and jumps cleanly to `0x0800_3000`. |
| **Bridge (`nozzle_mcu` only)** | `[0x04, 0xFB]` / `[0x05, 0xFA]` | `[0x75, 0x8A]` | Enters/exits `115,200` baud transparent bridge between `/dev/ttyS3` (`USART2`) and `022` extruder FOC (`USART3`) for `k2busd dfu flash-022`. |

### Zero-Magic Unbrickable Recovery Contract

Unlike the `CH32V303` FOC backpacks (which require an `0x8567` SRAM handoff key at `0x2000_1EC0` to stay in bootloader on reset), the `GD32F303` `mcu0` and `noz0` bootloaders **always** enter their `~2.5–3.5 s` `115,200` baud `0x75` listening window on **every** reset:
1. **Warm Software Re-Entry (`cmd_reset`):** Stock `cmd_reset` executes a direct **`NVIC_SystemReset()`** (`SCB->AIRCR = 0x05FA_0004 | (AIRCR & 0x0700)`), with zero SRAM magic and zero flash writes. Live-tested on both `/dev/ttyS2` and `/dev/ttyS3`.
2. **Watchdog Recovery (`IWDG`):** The `500 ms` `IWDG` (`PR = 1`, `RLR = 2500`) guarantees that any hung application automatically resets into the `115,200` baud `0x75` window within `0.5 s`.
3. **Host Hardware Power-Kill Recovery (`PE12` / `GPIO 140`):** As documented in [HARDWARE-AND-OS.md](../platform/HARDWARE-AND-OS.md), T113-i `PE12` (`/sys/class/gpio/gpio140`, active-LOW: `0` = ON, `1` = `24 V` OFF) power-cycles `mcu`, `nozzle_mcu`, and `022` simultaneously, guaranteeing recovery into the `0x75` bootloader even if an application firmware bug breaks `USART2` or disables interrupts before starting `IWDG`.

---

## 3. GD32F303 Clock Tree, Interrupt Model & Peripheral Registers

Both `mcu` (`GD32F303RET6`) and `nozzle_mcu` (`GD32F303CBT6`) execute the **exact same silicon initialization sequence**:

### Clock Tree (`8.000 MHz` `HXTAL` → `120.000 MHz` `SYSCLK`)

```mermaid
flowchart LR
  HXTAL["8.000 MHz External Crystal (HXTAL)"] -->|"PREDV0 = /2"| PLLMUX["4.000 MHz PLL Input"]
  PLLMUX -->|"PLLMF = x30 (bit 27 | 0x0034_0000)"| PLL["120.000 MHz PLLCLK"]
  PLL -->|"PMU LDOVS=11 + HDEN/HDRF + HDS/HDSRF"| SYSCLK["120.000 MHz SYSCLK / HCLK / DWT->CYCCNT"]
  SYSCLK -->|"APB1 = /2"| APB1["60.000 MHz PCLK1 (USART2, USART3)"]
  SYSCLK -->|"APB2 = /2"| APB2["60.000 MHz PCLK2 (GPIO, AFIO, ADC1)"]
  APB2 -->|"ADCPSC = /6 (0b010)"| ADCCLK["10.000 MHz ADCCLK"]
  IRC40K["~40 kHz IRC40K"] -->|"IWDG PR=1 (/8 = 5 kHz), RLR=2500"| IWDG["500 ms Watchdog"]
```

1. **Bootloader Handoff Cleanup (`Reset_Handler` → `armcm_main`):** Because the `12 KiB` factory bootloader leaves `USART2` (`115,200` baud) and interrupts active when jumping to `0x0800_3000`, `Reset_Handler` immediately executes `cpsid i` and reloads `MSP`, and `armcm_main` clears all bootloader interrupt state *before* `cpsie i` or peripheral init:
   - Set `SCB->VTOR = 0x0800_3000`.
   - Disable all NVIC IRQs (`NVIC->ICER[0..8] = 0xFFFF_FFFF`), clear all pending IRQs (`NVIC->ICPR[0..8] = 0xFFFF_FFFF`), and zero all 240 IRQ priorities (`NVIC->IP[0..240] = 0`).
   - Stop `SysTick` (`SysTick->CTRL = 0x04`, `ENABLE = 0`, `TICKINT = 0`), clear pending `SysTick`/`PendSV` (`SCB->ICSR = 0x0A00_0000`), zero `SCB->SHPR[0..12]`, execute `dsb; isb`, and copy `.data` / zero `.bss`.
2. **Safe Clock Step-Down & Zero-Wait Flash:** Enable `IRC8M` (`RCU_CTL |= 0x01`), wait `IRC8MSTB` (`bit 1`), and step `AHBPSC` down cleanly (`/2` → 80-iter delay → `/4` → 80-iter delay) before switching `SCS = IRC8M`. Note that `GD32F303` executes Bank 0 (`<= 256 KiB` on `RET6`, `<= 128 KiB` on `CBT6`) at **zero wait states up to `120 MHz`** via GigaDevice's SRAM-cached gFlash architecture — stock firmware never writes `FMC_WS` (`0x4002_2000`), and capping `k2mcu-fw` at `<= 96 KiB` keeps execution strictly in zero-wait Bank 0.
3. **External Crystal & PLL Configuration (`RCU` @ `0x4002_1000`):**
   - Enable `HXTAL` (`RCU_CTL |= 1 << 16`), wait `HXTALSTB` (`bit 17`).
   - Enable `PMU` clock (`RCU_APB1EN |= 1 << 28`) and set `PMU_CTL |= 0xC000` (`LDOVS = 0b11` for `120 MHz` operation).
   - Configure `RCU_CFG0` (`+0x04`): `PLLSEL = HXTAL` (`bit 16`), `PREDV0 = /2` (`bit 17`), `PLLMF[4:0] = 0b11101` (`×30`, encoded across `bit 27` + `bits[21:18] = 0b1101`, i.e., `0x0834_0000`), `AHBPSC = /1`, `APB1PSC = /2` (`0x0000_0400`), `APB2PSC = /2` (`0x0000_2000`), `ADCPSC = /6` (`0x0000_8000`).
   - Enable `PLL` (`RCU_CTL |= 1 << 24`), wait `PLLSTB` (`bit 25`).
4. **GD32F303 High-Drive Mode (`PMU` @ `0x4000_7000` — Required Above `108 MHz`):**
   - Set `PMU_CTL |= 1 << 16` (`HDEN`), spin until `PMU_CS & (1 << 16)` (`HDRF`).
   - Set `PMU_CTL |= 1 << 17` (`HDS`), spin until `PMU_CS & (1 << 17)` (`HDSRF`).
   - Switch `RCU_CFG0.SCS = 0b10` (`PLL`), spin until `RCU_CFG0.SCSS == 0b10` (`0x0C == 0x08`).
5. **Debug & Pin Remapping (`AFIO` @ `0x4001_0000`):**
   - Enable `AFIOEN` (`RCU_APB2EN |= 1`).
   - Set `AFIO_PCF0` (`MAPR`, `+0x04`) `SWJ_CFG = 0b010` (`0x0200_0000`): disables JTAG so **`PA15`**, **`PB3`**, and **`PB4`** operate as normal GPIOs while keeping **2-wire SWD (`PA13` SWDIO / `PA14` SWCLK) unlocked**.

### Minimal 2-IRQ Stock Architecture vs. `k2mcu-fw` Hardware-Offload Architecture

The stock Creality Klipper firmware uses **only two hardware interrupts** (`USART2` per-byte RXNE/TXE + `SysTick`) and **zero hardware `DMA`, `TIMx`, `SPIx`, or `EXTI` peripherals** (keeping `APB2 = 60 MHz`). `k2mcu-fw` retains full wire-protocol and DFU compatibility while activating the unused GD32F303 hardware peripherals (`opt-level = 3`, `-C target-cpu=cortex-m4`):

| Peripheral / Core Unit | Base Address | Stock Creality Firmware | `k2mcu-fw` Hardware-Offload Implementation |
| :--- | :--- | :--- | :--- |
| **`RCU` Clock Tree** | `0x4002_1000` | `APB1 = 60 MHz`, `APB2 = 60 MHz`, `ADCPSC = /6` (`10 MHz`), `IRC8M`/`PMU` left on | **`APB2 = 120 MHz`** (Datasheet Table 4-3 max — 2× faster GPIO/SPI0/EXTI), **`ADCPSC = /12`** (`10.0 MHz` exact), `IRC8M` + `PMU` APB1 clock + unused `GPIOD` (`noz0`) gated off post-PLL |
| **`DWT->CYCCNT`** | `0xE000_1004` | Free-running `32-bit` `120.000 MHz` (`8.333 ns/tick`) master Klipper clock (`CoreDebug->DEMCR.TRCENA` required first) | Same (`120.000 MHz` master clock) |
| **`TIMER1` + `SysTick`** | `0x4000_0000` / `0xE000_E010` | `SysTick`-only (`prio 0x20`), stopped & reloaded on every timer event | **Dual-tier scheduler (`prio 0x20`):** free-running `120 MHz` **`TIMER1_CH0CV`** (IRQ 28, Vec 44) for `<= 250 µs` motion intervals (`8.33 ns` resolution, zero counter-stop drift) + `24-bit SysTick` for `> 250 µs` (`20 ms` idle `WFI` heartbeat, strictly `< 25 ms` Klipper `rto`), with `SF_OPT_UNSTEP` single-ISR stepping at `step_pulse_duration: 0.0000005` (`500 ns`) |
| **`USART2` + `DMA0_CH5/6` + `EXTI3`** | `0x4000_4400` / `0x4002_0000` | IRQ 38 (`vec[54]`, `prio 0x00`), `230,400` bps, `192 B` window, per-byte `RXNEIE`/`TXEIE` (`~46k` IRQs/s) | **3-tier zero-error auto-baud (`1,250,000` bps `BRR=0x0030` `5.43×` → `625,000` bps `BRR=0x0060` `2.71×` → `230,400` bps `BRR=0x0104` legacy; `0.000%` exact divisor on both `T113-i` `100 MHz` & `GD32F303` `60 MHz` at `1.25M`/`625k`)** + **`512 B` `DMA0_CH5` circular RX (`RECEIVE_WINDOW = 384 B`) + zero-race `EXTI3` (`PA3` start-bit `WFI` wakeup, Vec 25, latched `EXTI_PD[3]` guard)** + **`512 B` `DMA0_CH6` linear burst TX** (`prio 0x00`, `IDLEIE`/`RXNEIE` off so CPU **never** reads `USART2_DATA`) |
| **`TIMER0`/`2`/`3`/`4` Fan PWM** | `0x4001_2C00`, `0x4000_0400..0C00` | 100% software-scheduled `digital_out` timer toggling (`~200` IRQs/s per PWM fan/LED) | **Auto-promoted `120 MHz` hardware timer PWM** for `max_duration == 0` fan & LED pins (`mcu`: `PA0` `TIMER4_CH0`, `PB0` `TIMER2_CH2`, `PB1` `TIMER2_CH3`, `PB4` `TIMER2_CH0` partial remap, `PB14` `TIMER0_CH1_ON`; `nozzle_mcu`: `PB1` `TIMER2_CH3`, `PB7` `TIMER3_CH1`, `PB15` `TIMER0_CH2_ON`), glitch-free `0%`/`100%`, zero periodic PWM IRQs, heaters (`max_duration > 0`) stay deterministic GPIO, `TIMER0_CCHP = 0` kill on shutdown/HardFault |
| **`SPI0` (`nozzle_mcu`)** | `0x4001_3000` | 100% GPIO bit-banged (`PA5/PA6/PA7`) | **Auto-promoted hardware `SPI0`** on `PA5/PA6/PA7` (`120 MHz / 32 = 3.75 MHz` hardware shift register for `LIS2DW` 1600 Hz FIFO reads) |
| **`EXTI9_5` / `EXTI15_10`** | `0x4001_0400` | Software `1.5 ms` timer polling (`333 Hz` Nyquist — aliases above `10,000 RPM`!) & busy `poll_background` | **Hardware `EXTI` (`prio 0x10`, Vec 39 & Vec 56)** with `100 µs` level-checked glitch filter for fan tachometers (`PC6`, `PA12`, `PC13`, zero high-RPM aliasing) and `PRTouch` falling-edge wakeups (`PC7` on `mcu`, `PB14` CS1237 DRDY on `nozzle_mcu`) |
| **`USART3` (`transparent_send`)** | `0x4000_4800` | Polled at `46.15 kHz` (`21.67 µs` timer) on `noz0`; compiled into `mcu0` | **Interrupt-driven `USART3` (IRQ 39, Vec 55, `prio 0x30` below step timer)** + single deadline timer on `noz0`; **100% dead-stripped & Vector[55] trapped to `_k2mcu_fault_trap` on `mcu0`** (protects `PB10`/`PB11`) |
| **`ADC1`** | `0x4001_2400` | Single-conversion `SWSTART`, `10 MHz` `ADCCLK`, `TSVREFE` on `0xFE` | Single-conversion `SWSTART`, `10 MHz` `ADCCLK`, `239.5`-cycle sample (`23.95 µs >= 17.1 µs`), `ADCON=1` preserves calibration, `TSVREN` enabled on-demand only for `PIN_ADC_TEMPERATURE` |
| **`IWDG`** | `0x4000_3000` | `KEY = 0x5555`, `PSC = 1` (`/8` → `5 kHz`), `RLD = 2,500` (`500 ms`) | Same (`500 ms` hardware watchdog fed in `poll_background`) |

### Boot-Time `INITIAL_PINS` Safety Ordering & `nozzle_mcu:PB15` Polarity Quirk

`INITIAL_PINS` runs at the very start of `main()` **before** `IWDG` or `USART2` starts so heaters and fans enter a deterministic safe state within microseconds of reset:
- **`mcu`:** `!PB1,!PB2,!PB3,!PB4,!PA0,PB0,PA12,!PC8,!PC12` — forces bed heater (`PC8`), chamber heater (`PC12`), PTC fan enable (`PB2`), aux/exhaust/board fans (`PA0`, `PB1`, `PB3`, `PB4`) **OFF**, and turns chamber LEDs (`PB0`, `PA12`) **ON** as a visual boot indicator.
- **`nozzle_mcu`:** `!PB1,!PB3,!PB8,!PB15` — forces hotend heater (`PB8`), extruder motor fan (`PB1`), and `PB3` **OFF**.
  > [!IMPORTANT]
  > **Active-Low Part-Cooling Fan (`!nozzle_mcu:PB15`) Quirk:** On the K2 Plus toolhead PCB, the part-cooling fan PWM pin `PB15` is **active-LOW** (confirmed live via `query_gpio_status`: idle OFF = `OCTL 1`), while its power switch `PB6` (`fan0_en`) defaults to reset Hi-Z/LOW. Stock `INITIAL_PINS` drives `!PB15` LOW (`0`), which keeps the fan unpowered until `PB6` is enabled and `k2klippy` configures `[fan] pin: !nozzle_mcu:PB15` (`value = 0` → `OCTL = 1`). In `k2mcu-fw`, keep `PB6` LOW on boot/shutdown so the part fan stays off regardless of `PB15`.

---

## 4. Complete Pinout Maps (`mcu` & `nozzle_mcu`)

### 4.1 Mainboard MCU (`mcu` — `GD32F303RET6`, `LQFP64`)

| Pin | Pin Index | Boot (`INITIAL_PINS`) / Live Idle `OCTL` | K2 Plus (`F008`) Function | K2 (`F021`) Delta (where different) |
| :--- | :---: | :--- | :--- | :--- |
| **`PA0`** | `0` | `!PA0` (LOW) | Exhaust fan PWM (`[multi_pin exhaust_fan_pins]` / `fan1`) | Mainboard dissipation fan (`board_dissipation_fan`) |
| **`PA1`** | `1` | Reset Hi-Z | `stepper_z1` **`DIR`** (+ `0x84` FOC wake strap) | Unused (single-Z TMC2208) |
| **`PA2`** | `2` | `USART2_TX` | Host UART TX (`/dev/ttyS2`, `230,400` 8N1) | Same |
| **`PA3`** | `3` | `USART2_RX` | Host UART RX (`/dev/ttyS2`, `230,400` 8N1) | Same |
| **`PA5`** | `5` | Reset Hi-Z | Side-spool filament rack switch (`!PA5`, `[filament_rack]`) | Unused |
| **`PA8`** | `8` | Reset Hi-Z | `z_align` Z1 bottom optical endstop (`[k2_z_align]`) | `stepper_y` **`~ENABLE`** (`!PA8`) |
| **`PA9`** | `9` | Reset Hi-Z (`OCTL = 1` idle) | Shared `X`/`Y`/`Z`/`Z1` **`~ENABLE`** (`!PA9`, active-LOW) | `stepper_x` **`~ENABLE`** (`!PA9`) |
| **`PA10`** | `10` | Reset Hi-Z | `motor_z1_stall` input (FOC `0x84` `PB3`) | `stepper_z` **`~ENABLE`** (`!PA10`) |
| **`PA12`** | `12` | `PA12` (HIGH) | Chamber LED bank 1 (`[multi_pin chamber_led_pins]`) | Same |
| **`PA13`/`PA14`** | `13`/`14` | SWD Active | **2-wire `SWDIO` / `SWCLK`** (kept enabled by `SWJ_CFG = 0b010`) | Same |
| **`PA15`** | `15` | JTAG freed | `z_align` Z0 bottom optical endstop (`[k2_z_align]`) | Unused |
| **`PB0`** | `16` | `PB0` (HIGH) | Chamber LED bank 2 (`[multi_pin chamber_led_pins]`) | Same |
| **`PB1`** | `17` | `!PB1` (LOW) | Controller / hotend-linked fan (`[multi_pin hotend_fan_pins]`) | Exhaust fan bank 1 (`PB1, PB3`) |
| **`PB2`** | `18` | `!PB2` (LOW) | Chamber PTC heater fan power enable (`[heater_fan ptc_fan] enable_pin`) | Unused |
| **`PB3`** | `19` | `!PB3` (LOW, JTAG freed) | Auxiliary side-blower fan 1 (`[multi_pin auxiliary_fan_pins]`) | Exhaust fan bank 2 (`PB1, PB3`) |
| **`PB4`** | `20` | `!PB4` (LOW, JTAG freed) | Auxiliary side-blower fan 2 (`[multi_pin auxiliary_fan_pins]`) | Auxiliary fan (`PB4`) |
| **`PB5`** | `21` | Reset Hi-Z | `stepper_z` **`DIR`** (+ `0x83` FOC wake strap) | `stepper_z` **`!DIR`** |
| **`PB6`** | `22` | Reset Hi-Z | `stepper_z` **`STEP`** (+ `0x83` FOC wake strap) | `stepper_z` **`STEP`** |
| **`PB7`** | `23` | Reset Hi-Z | `stepper_x` **`!DIR`** (+ `0x81` FOC wake strap) | Same |
| **`PB8`** | `24` | Reset Hi-Z | `stepper_x` **`STEP`** (+ `0x81` FOC wake strap) | Same |
| **`PB9`** | `25` | Reset Hi-Z | `stepper_y` **`DIR`** (+ `0x82` FOC wake strap) | Same |
| **`PB10`** | `26` | Reset Hi-Z | `stepper_y` **`STEP`** (+ `0x82` FOC wake strap) — **conflicts with `USART3_TX`** | Same |
| **`PB11`** | `27` | Reset Hi-Z | `stepper_x` **endstop / `motor_x_stall`** (FOC `0x81` `PB3`) — **conflicts with `USART3_RX`** | Same |
| **`PB12`** | `28` | Reset Hi-Z | `stepper_y` **endstop / `motor_y_stall`** (FOC `0x82` `PB3`) | Same |
| **`PB13`** | `29` | Reset Hi-Z | `motor_z_stall` input (FOC `0x83` `PB3`) | Unused |
| **`PB14`** | `30` | Reset Hi-Z | Chamber PTC fan PWM (`!PB14`, active-LOW) | Unused |
| **`PB15`** | `31` | Reset Hi-Z | `stepper_z1` **`STEP`** (+ `0x84` FOC wake strap) | Unused |
| **`PC1`** | `33` | Reset Hi-Z | Unused | `[tmc2208 stepper_z] uart_pin: PC1` (`tmcuart` half-duplex) |
| **`PC4`** | `36` | Analog (`ADC1_IN14`) | Heated bed thermistor (`[heater_bed] sensor_pin`) | Same |
| **`PC5`** | `37` | Analog (`ADC1_IN15`) | Chamber temperature thermistor (`[heater_generic chamber_heater]`) | Chamber temp sensor |
| **`PC6`** | `38` | Reset Hi-Z | Chamber PTC fan tachometer (`[heater_fan ptc_fan]`, `fancheck`) | Unused |
| **`PC7`** | `39` | Input Pull-Up | **PRTouch hardware contact stop (`!PC7`, active-LOW from `nozzle_mcu:PA15`)** | Same |
| **`PC8`** | `40` | `!PC8` (`OCTL = 0` idle) | **Heated bed SSR/MOSFET (`[heater_bed] heater_pin`)** | Same |
| **`PC9`** | `41` | Reset Hi-Z (`OCTL = 0` idle) | **Main power relay / AC kill (`[output_pin power]`, active-HIGH)** | Same |
| **`PC12`** | `44` | `!PC12` (`OCTL = 0` idle) | **Chamber PTC heater SSR/MOSFET (`[heater_generic chamber_heater]`)** | Unused |
| **`PD0`/`PD1`** | — | `OSC_IN`/`OSC_OUT` | **`8.000 MHz` HXTAL crystal** | Same |

> [!WARNING]
> **`PB10`/`PB11` Hardware Pin Conflict on `mcu`:** On the mainboard (`mcu`), `PB10` is `stepper_y.step_pin` and `PB11` is `stepper_x.endstop_pin`. Therefore `config_transparent` (`USART3` on `PB10`/`PB11`) must **never** be called on `mcu`; in `k2mcu-fw`, `transparent_send` is compiled/enabled only on the `nozzle_mcu` board profile (or rejected with a shutdown on `mcu`).

### 4.2 Toolhead MCU (`nozzle_mcu` — `GD32F303CBT6`, `LQFP48`)

| Pin | Pin Index | Boot (`INITIAL_PINS`) / Live Idle `OCTL` | Signal & Hardware Function |
| :--- | :---: | :--- | :--- |
| **`PA0`** | `0` | Analog (`ADC1_IN0`) | **Hotend thermistor (`[extruder] sensor_pin`)** |
| **`PA2`** | `2` | `USART2_TX` | Host UART TX (`/dev/ttyS3`, `230,400` 8N1) |
| **`PA3`** | `3` | `USART2_RX` | Host UART RX (`/dev/ttyS3`, `230,400` 8N1) |
| **`PA4`** | `4` | Software CS | **`LIS2DW` accelerometer SPI CS (`[lis2dw]`)** |
| **`PA5`** | `5` | Software SPI | **`LIS2DW` bit-banged `SCLK`** (`spi_set_software_bus`, `5 MHz` target) |
| **`PA6`** | `6` | Software SPI | **`LIS2DW` bit-banged `MISO`** |
| **`PA7`** | `7` | Software SPI | **`LIS2DW` bit-banged `MOSI`** |
| **`PA11`** | `11` | Input Pull-Up | **Toolhead filament runout switch (`^!nozzle_mcu:PA11`)** |
| **`PA12`** | `12` | Input | **Hotend heatsink fan tachometer (`[heater_fan hotend_fan]`)** |
| **`PA13`/`PA14`** | `13`/`14` | SWD Active | **2-wire `SWDIO` / `SWCLK`** (`SWJ_CFG = 0b010`) |
| **`PA15`** | `15` | JTAG freed (`OCTL = 1` idle) | **PRTouch contact trigger output (`pres_swap_pin`, idle HIGH → pulled LOW on touch, wired to `mcu:PC7`)** |
| **`PB1`** | `17` | `!PB1` (`OCTL = 0` idle) | **Extruder motor cooling fan (`[output_pin extruder_fan]`)** |
| **`PB2`** | `18` | Reset Hi-Z (`OCTL = 1` idle) | **`extruder` `~ENABLE` (`!nozzle_mcu:PB2`, active-LOW to `022` FOC `PB5`)** |
| **`PB3`** | `19` | `!PB3` (`OCTL = 0` idle, JTAG freed) | Spare / legacy model-fan header pin (held LOW at boot) |
| **`PB4`** | `20` | JTAG freed | **`extruder` `!DIR`** (+ `022` FOC wake strap) |
| **`PB5`** | `21` | Reset Hi-Z | **`extruder` `STEP`** (+ `022` FOC wake strap) |
| **`PB6`** | `22` | Reset Hi-Z | **Part-cooling fan power enable (`[fan] enable_pin`)** |
| **`PB7`** | `23` | Reset Hi-Z | **Hotend heatsink fan PWM (`[multi_pin hotend_fan_pins]`)** |
| **`PB8`** | `24` | `!PB8` (`OCTL = 0` idle) | **Hotend heater MOSFET (`[extruder] heater_pin`)** |
| **`PB9`** | `25` | Input Pull-Up | **Filament cutter switch (`!nozzle_mcu:PB9`, `[k2_cfs]`)** |
| **`PB10`** | `26` | `USART3_TX` (on `config_transparent`) | **`022` Extruder FOC RS485 TX (`230,400` 8N1, auto-direction)** |
| **`PB11`** | `27` | `USART3_RX` (on `config_transparent`) | **`022` Extruder FOC RS485 RX (`230,400` 8N1)** |
| **`PB12`** | `28` | Reset Hi-Z | **`motor_e_stall` input (`022` FOC `PB3`)** |
| **`PB13`** | `29` | Output (`prtouch_pres`) | **Chipsea `CS1237` load-cell ADC `SCLK` (`pres_cs0_pin[0]`)** |
| **`PB14`** | `30` | Bi-dir (`prtouch_pres`) | **Chipsea `CS1237` load-cell ADC `DOUT/~DRDY` (`pres_cs0_pin[1]`)** |
| **`PB15`** | `31` | `!PB15` (`OCTL = 1` idle) | **Part-cooling fan PWM (`!nozzle_mcu:PB15`, active-LOW)** |
| **`PC13`** | `45` | Input | **Part-cooling fan tachometer (`[fan] tachometer_pin`)** |
| **`PD0`/`PD1`** | — | `OSC_IN`/`OSC_OUT` | **`8.000 MHz` HXTAL crystal** |

---

## 5. Klipper Wire Contract & Clean-Room Specification of Creality Extensions

### 5.1 Core Klipper Framing, VLQ & Stepper Engine

`k2klippy` speaks standard Klipper serial framing (`RECEIVE_WINDOW = 192`, `MESSAGE_MIN = 5`, `MESSAGE_MAX = 64`):
- **Frame Layout:** `[len, 0x10 | (seq & 0x0F), payload..., crc16_hi, crc16_lo, 0x7E]` using Klipper's reflected CCITT CRC-16 (`init = 0xFFFF`, `k2chelper::msgblock_crc16_ccitt_slice`).
- **Signed-VLQ Message IDs:** Standard upstream Klipper VLQ encoding (`0x60..0x7F` decode as `-32..-1`), which is why response IDs `96..108` appear in the dictionary as `-32..-20` (1-byte wire IDs).
- **Exact Wire Names (Including Typos):** Preserve exact spelling in the `identify` dictionary for full compatibility with both `k2klippy` and stock Klipper hosts: `resault_prtouch_pres`, `resault_prtouch_step`, `resault_prtouch_step_cnt`, `resault_prtouch_apax`, and `start_prtouch_step oid=%c aqc_tick=%u`.
- **Stepper Engine (`config_stepper`, `queue_step`, `set_next_step_dir`, `reset_step_clock`, `stepper_get_position`, `stepper_stop_on_trigger`):** Identical to upstream Klipper `src/stepper.c` (`STEPPER_BOTH_EDGE = 1`, `POSITION_BIAS = 0x4000_0000`, `STEPPER_TOO_FAR_IN_PAST = -120,000` ticks = `-1.0 ms`).
- **Complete Required Command Surface (`64` Active Commands Used by `k2klippy`):** Beyond the Creality extensions below, `k2klippy` exercises upstream-identical `config_digital_out` / `set_digital_out_pwm_cycle` / `queue_digital_out` / `update_digital_out` / `set_digital_out` (all PWM is software-scheduled; no hardware `config_pwm_out` exists), `config_analog_in` / `query_analog_in`, `config_endstop` / `endstop_home` / `endstop_query_state`, `config_trsync` / `trsync_start` / `trsync_set_timeout` / `trsync_trigger`, `config_spi` / `spi_set_software_bus` / `spi_send` / `spi_transfer` (100% bit-banged; zero hardware `SPIx` or `I2Cx` MMIO exists), `config_lis2dw` / `query_lis2dw` / `query_lis2dw_status` (verbatim upstream `sensor_lis2dw.c`: `0x2E` `FIFO_CTRL`, `0xAF` `FIFO_SAMPLES` read & `0x1F` mask), `config_counter` / `query_counter`, and `config_buttons` / `buttons_add` / `buttons_query` / `buttons_ack` (plus optional `config_tmcuart` / `tmcuart_send` for K2 `F021` `PC1` Z TMC2208).
- **Exact `identify` Pin Enumerations & `move_count` SRAM Budget:**
  - `mcu` (`gd32f303xe`) enumerates `pin`: `PA0..PD15` (`0..63`, `[0,16]..[48,16]`) + `ADC_TEMPERATURE = 254` (no `PE`).
  - `nozzle_mcu` (`gd32f303xb`) enumerates `pin`: `PA0..PC15` (`0..47`, `[0,16]..[32,16]`) + `ADC_TEMPERATURE = 254` (no `PD`/`PE`).
  - `k2klippy` reads `move_count` from `get_config` and rejects startup if `move_count < reserved_move_slots`. Keep static `.data + .bss` lean (`<= 10–12 KiB`) so `k2mcu-fw` provisions **`>= 3,000` `16 B` move nodes (`48 KiB`) on `mcu`** (stock: `3,348`) and **`>= 1,024` `16 B` move nodes (`16 KiB`) on `nozzle_mcu`** (stock: `1,361`).

### 5.2 `transparent_send` — Length-Aware RS485 Bridge (`nozzle_mcu` → `022` FOC)

Commands: `config_transparent oid=%c`, `transparent_send oid=%c write=%*s timeout_ms=%u` → Response: `transparent_response oid=%c read=%*s`.

1. `config_transparent` enables `USART3` (`PB10` `AF_PP 50 MHz`, `PB11` `IN_FLOATING`, `230,400` 8N1 on `noz0`) with **no IRQ** and registers a polling timer.
2. `transparent_send` rejects `write.len() > 60` (`shutdown("data is too long")`), copies `write` into a 60-byte TX buffer, computes deadline `timeout_ticks = (timeout_ms / 1000) * 120_000_000 + (timeout_ms % 1000) * 120_000`, and schedules the polling timer at `now + 24,000` (`200 µs`).
3. The timer re-arms every **`2,600` ticks (`21.67 µs`)** on `noz0` (`1,300` ticks on `mcu0`), stepping through three states:
   - **TX Phase:** Polls `USART3->SR.TXE` and pushes bytes until all `tx_len` bytes are transmitted and `TC` completes; then clears `rx_pos`, drains stale `DR`, and enters RX Phase. If `write` is empty (`len == 0`), skips TX and enters RX Phase immediately (relied on by `k2klippy enter-022-boot`, which issues `transparent_send(write=[], timeout_ms=2)` to flush stale RX before sending `0x0B 0x00` + `timeout_ms=20` + Klipper `reset`).
   - **RX Phase (RS485 Length-Aware Early Exit):** Polls `USART3->SR.RXNE` into `rx_buf[0..60]`. As soon as `rx_pos >= 3`, inspects **`rx_buf[2]`** (the `LEN` byte of Creality's `[0xF7, addr, LEN, payload..., crc8]` RS485 frame) and sets **`expected_len = min(rx_buf[2] + 3, 60)`**.
   - **Completion:** Immediately emits `transparent_response(oid, &rx_buf[..rx_pos])` and stops the timer once `rx_pos >= expected_len`; if `timeout_ms` expires first, emits `transparent_response(oid, &[])` (empty read) so host callers never hang.

### 5.3 `prtouch_pres` — Chipsea `CS1237` Load-Cell Acquisition, Filtering & Hardware Trigger

Commands: `config_prtouch_pres oid=%c idx=%c swp_pin=%u clk_pin=%u sdo_pin=%u`, `start_prtouch_pres oid=%c cfg_regs=%c acq_tick=%u ned_tftr=%c ned_hftr=%c ned_lftr=%u min_hold=%i max_hold=%i add_hold=%i lmt_dead=%u`, `stop_prtouch_pres oid=%c sta_swap=%c`, `read_prtouch_pres oid=%c is_src=%c ch=%c idx=%c len=%c` → Responses: `ack_prtouch oid=%c err=%c expar0=%u expar1=%u`, `resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c ch=%c idx=%c len=%c ticks=%.*s datas=%.*s`.

1. **Sensor IC = Chipsea `CS1237` (NOT HX711):**
   - If `clk_pin == sdo_pin`, falls back to on-die `ADC1`. Otherwise drives a **Chipsea `CS1237`** 24-bit sigma-delta ADC on `PB13` (`SCLK`) and `PB14` (`DOUT/~DRDY`).
   - **Register Handshake (runs until readback equals `cfg_regs`):** Alternates writing (`0x65`) and reading (`0x56`) the 8-bit `CS1237` config register (wait `DOUT` LOW with `120 ms` timeout → 29 SCLK pulses → switch `DOUT` to output, clock 7-bit command `0x65`/`0x56` MSB-first → turnaround clock → write or read 8-bit config register → final clock). Default `cfg_regs = 60` (`0x3C` = `0b0011_1100`: `REF_OUT` ON, **`1280 Hz` ODR**, **`128×` PGA**, Channel A).
   - **24-Bit Sample Read:** When `DOUT` reads LOW (`5.0 ms` timeout; returns `0x8000_0000` sentinel if not ready), clocks **27** SCLK pulses, reads 27 bits, shifts right by 3 (`>> 3`), and sign-extends the 24-bit two's-complement result to `i32`.
2. **Mode Split (`min_hold` vs. `max_hold`):**
   - **Raw Streaming Mode (`min_hold == max_hold`):** Bypasses the 64-sample ring buffer and filters; delta-zip encodes `(DWT->CYCCNT, raw)` directly and emits `resault_prtouch_pres` whenever `ticks_bytes + datas_bytes > 41` (`0x29`). Used for `PA_CAL_RUN` / `SMART_PRIME_CAL` / live force telemetry.
   - **Hardware Probe Trigger Mode (`min_hold != max_hold`):** Maintains per-channel 64-entry rolling arrays (`ticks[64]`, `src_raw[64]`, `flt[64]`), shifting left by 1 on every valid sample and incrementing `sample_cnt`.
3. **Filter Pipeline (Trigger Mode):**
   - Optional **`ned_hftr != 0`** (high-pass baseline removal): runs 5-point `filter_closest(&hist[16], 5)` on a 20-sample delayed history buffer and subtracts its 16-sample moving average from `flt[63]`. *(Note: `filter_closest(buf, n)` finds the pair of elements in `buf[0..n]` with minimum `|a - b|` and returns their average `(a + b) / 2` — a fast outlier-rejecting cluster estimator.)*
   - Optional **`ned_tftr != 0`** (spike rejection): replaces `flt[61]` with `filter_closest(&flt[59], 5)`.
   - Optional **`ned_lftr != 0`** (1st-order IIR low-pass, active when `sample_cnt > 5`): `alpha = ned_lftr * 0.001` (`f64`/`f32`), `flt[59] = (1.0 - alpha) * flt[58] + alpha * flt[59]`.
4. **Dead-Time Unit (`lmt_dead`) — Settled Conclusively:**
   - `start_prtouch_pres` clamps `lmt_dead = max(lmt_dead, 64)` and the trigger gate compares **`sample_cnt >= lmt_dead`** directly. **`lmt_dead` is strictly in CS1237 samples** (`128` samples @ `1280 Hz` = **`100.0 ms`**).
5. **Contact Detection & `PA15` Assertion:**
   - **CS1237 Mode (`clk_pin != sdo_pin`):** Copies `flt[59..64]` into `w[0..5]`, smooths `w[2] = filter_closest(&w[1], 3)` and `w[3] = filter_closest(&w[2], 3)`. If `flt[0] > flt[63]`, negates all 5 entries of `w[0..5]` (polarity-agnostic). Triggers iff:
     1. Monotonic rise: `w[4] >= w[3]` and `w[3] >= w[2]`,
     2. Threshold ladder: `w[2] >= min_hold`, `w[3] >= min_hold + add_hold`, `w[4] >= min_hold + 2 * add_hold`,
     3. Historical dominance: `w[2] >= flt[i]` for all `i in 0..=60`.
   - **On-Die ADC Mode (`clk_pin == sdo_pin`):** Triggers iff the last `min_hold` (`> 0`) samples of `flt[64 - min_hold .. 64]` are all `>= max_hold`.
   - **On Trigger:** Sets `tri_chxs |= 1 << ch`, drives **`swp_pin` (`PA15`) LOW (`0`)**, and sets **`acq_tick = 0`** (freezing the 64-sample ring buffer at the exact contact instant for host `read_prtouch_pres` inspection).
   - **Stop & Release (`stop_prtouch_pres(oid, sta_swap)`):** Clears `acq_tick = 0`, replies `ack_prtouch(oid, err=0, expar0=0, expar1=0x47 ('G'))`, and drives `swp_pin` (`PA15`) to `sta_swap` (`1` releases `PA15` HIGH; `0` holds it LOW).
6. **Delta-Zip Binary Codec (Shared by `prtouch_pres`, `prtouch_step`, `prtouch_apax`):**
   - Packs `N` `i32`/`u32` values as `[N, tag_bytes..., delta_payload...]`:
   - Each sample computes signed `d = val - prev` (`prev = 0` initially), chooses minimal LE width (`1 B` for `[-128..127]`, `2 B` for `i16`, `3 B` for `[-8388608..8388607]`, `4 B` otherwise → 2-bit tag `0..3`), packs 4 tags per byte in reverse-group order ahead of the LE delta bytes. Exact wire match to `k2prtouch`'s decoder.

### 5.4 `prtouch_step` & `prtouch_apax`

- **`prtouch_step` (`mcu`):**
  - `config_prtouch_step(oid, oid_xstp, oid_ystp, oid_zstp, swp_pin)`: configures `swp_pin` (`!PC7`) as input pull-up and replies `ack_prtouch(oid, 0, 0, 0)`.
  - `start_prtouch_step(oid, aqc_tick)`: zeroes 64-entry `(ticks[64], z_pos[64])` arrays, arms periodic capture every `aqc_tick` cycles (`DWT->CYCCNT` + exact Klipper `stepper_get_position(oid_zstp)`), **AND** checks `swp_pin` on every `sched_main` iteration: the instant `swp_pin == 0`, it takes one final immediate `(tick, z_pos)` snapshot and sets `aqc_tick = 0` (freezing Z height at contact!).
  - `read_prtouch_step(oid, idx, len)`: delta-zip encodes `ticks` and `z_pos` (stopping if `ticks_len + datas_len > 41`, clamping `idx + len <= 64`) into `resault_prtouch_step(oid, buf_len=64, idx, sent_len, ticks, datas)`.
  - `cont_prtouch_step(oid)`: returns remaining step `count` fields of `(oid_xstp, oid_ystp, oid_zstp)` via `resault_prtouch_step_cnt`.
  - `stop_prtouch_step(oid)`: clears `aqc_tick = 0`, reads `swp_pin`, replies `ack_prtouch(oid, err=0, expar0=swp_pin_state, expar1=0x47 ('G'))`.
- **`prtouch_apax` (`nozzle_mcu`):**
  - `config_prtouch_apax(oid, oid_estp)` + `start_prtouch_apax(oid, cfg_regs, acq_tick)` streams delta-zipped `(ticks, cs1237_raw, signed_extruder_step_interval)` via `resault_prtouch_apax` whenever `ticks + datas + espds > 41`.

### 5.5 `z_align` & `finetuning` — Autonomous Dual-Z Optical Bottom Alignment (`mcu`)

Commands: `config_z_align oid=%c`, `config_z_align_add oid=%c z_indx=%c zs_pin=%c zd_pin=%c zd_up=%c zes_pin=%c zes_untrig=%c`, `query_z_align oid=%c enable=%c quickSpeed=%u slowSpeed=%u risingDist=%u filterCnt=%c safeDist=%u`, `z_align_force_stop oid=%c`, `query_finetuning oid=%c enable=%c speed=%u maxDist=%u filterCnt=%c` → Responses: `z_align_status oid=%c flag=%i deltaError1=%i`, `finetuning_status oid=%c flag=%i steps=%u`.

```mermaid
stateDiagram-v2
  [*] --> Idle
  Idle --> QuickDown: query_z_align(enable=1)\nperiod=quickSpeed, dir=!zd_up
  QuickDown --> Abort: max(steps)-min(steps) > safeDist\n(flag=2, restore dirs)
  QuickDown --> Rise1: all N endstops triggered >= filterCnt
  Rise1 --> Abort: any endstop still triggered after risingDist\n(flag=2, restore dirs)
  Rise1 --> SlowDown1: all endstops clear\nperiod=slowSpeed, dir=!zd_up
  SlowDown1 --> Abort: skew > safeDist
  SlowDown1 --> Rise2: all N triggered -> record deltaError1, pass=1
  Rise2 --> Abort: any endstop still triggered after risingDist
  Rise2 --> SlowDown2: all endstops clear
  SlowDown2 --> Done: all N triggered -> record deltaError1, pass=2\n(flag=1, restore dirs)
  QuickDown --> Idle: z_align_force_stop
  SlowDown1 --> Idle: z_align_force_stop
  SlowDown2 --> Idle: z_align_force_stop
```

- Steps steppers directly by toggling `zs_pin` (`gpio_out_toggle`) every `quickSpeed` / `slowSpeed` ticks while checking each `zes_pin` against `zes_untrig`.
- On entry, saves each stepper's current `zd_pin` `OCTL` state and restores it on normal completion (`flag = 1`), skew/stuck-endstop abort (`flag = 2`), or `z_align_force_stop`.
- Computes `deltaError1 = step_cnt[1] - step_cnt[0]` after slow approach; performs **two** slow passes (`pass_cnt == 2`) before completing.
- Emits `z_align_status(oid, flag, deltaError1)` every `60,000,000` ticks (`500 ms`) while active and immediately on completion/abort (`flag != 0`).
- `query_finetuning(oid, enable, speed, maxDist, filterCnt)` rejects zero `speed`/`maxDist`/`filterCnt` (`shutdown(0x11)`). When `enable == 0`, stops the timer and immediately replies `finetuning_status(oid, flag=0, steps=0)`. When `enable == 1`, first checks all registered `zes_pin` inputs: if any endstop is *already* triggered (`!= zes_untrig`), it skips motion and immediately replies `finetuning_status(oid, flag=1, steps=0)`; otherwise it replies `finetuning_status(oid, flag=0, steps=0)` and runs a single-direction step loop stopping when any stepper hits `filterCnt` triggers (`flag = 1`, `steps = step_cnt`) or exceeds `maxDist` (`flag = 2`), reporting on the same `500 ms` cadence.

### 5.6 `fancheck` & `query_gpio_status`

- **`fancheck` (`config_fancheck`, `query_fancheck` → `fan_status`):**
  - Registers up to `5` tach pins (`fan_num <= 5`); `query_fancheck(oid, which_fan)` takes a 5-bit mask (`1..0x1F`, else shutdown).
  - Samples all selected pins `120` times (`0..119`) at `37,500` ticks (`312.5 µs` = `3,200 Hz`, total window `37.5 ms`), starting `60,000` ticks (`500 µs`) after query.
  - For each selected fan: finds first transition `i_start` and last transition `i_end`, backs `i_end` up by one half-cycle if `buf[i_start] == buf[i_end]` so `i_start..=i_end` spans an integer number of full cycles, requires `i_end > i_start + 3`, rejects stuck/glitchy duty cycles outside `[25%, 75%]` (`high_cnt < span/4` or `high_cnt > 3*span/4`), computes `cycles = (edges + 1) >> 1` and `avg_high = high_cnt / cycles`, and reports:
    $$\text{RPM} = \left\lfloor \frac{120{,}000{,}000}{4 \cdot 37{,}500 \cdot \text{avg\_high}} \times 60 \right\rfloor = \left\lfloor \frac{48{,}000}{\text{avg\_high}} \right\rfloor$$
    (2-pulse/rev tachometer). Emits `fan_status(oid, fan0..fan4)` and clears buffers.
- **`query_gpio_status` (`oid`, `gpio_pin` → `gpio_status`):**
  - **Clean-room gotcha:** Reads **`GPIOx->OCTL` (`+0x0C`, output latch)** without altering pin direction — **not** `GPIOx->ISTAT` (`+0x08`).

### 5.7 Thermal Safety Improvement: Real `shutdown` vs. Stock `fakeshutdown`

Stock Creality firmware replaces upstream Klipper's `shutdown("ADC out of range")` in `adcin_event` with a non-halting `fakeshutdown clock=%u static_string_id=0x1e` notification and leaves the MCU running. `k2klippy` does **not** depend on `fakeshutdown`; therefore **`k2mcu-fw` will intentionally trigger a real hardware MCU `shutdown` (immediately forcing all heater MOSFETs `PC8`, `PC12`, `PB8` LOW and disabling outputs)** on sustained out-of-range ADC readings, strictly improving thermal runaway protection.

---

## 6. Option A Architecture: Pure-Rust `#![no_std]` `k2mcu-fw` & Virtual-First Verification

Following the proven architecture of `k2foc-core` / `k2foc-fw`, `nix/verify-ch32v303-fw.py`, and `k2busd/tests/ch32_emu/`, the open-source step-generation MCU firmware is structured as a zero-external-dependency `#![no_std]` Rust workspace addition with **four layers of virtual verification before any flash write touches physical hardware**.

### 6.1 Crate & Tooling Topology

```text
K2-OpenKlipper/
├── k2mcu-core/                       # Pure #![no_std] host-testable MCU protocol & driver logic (zero MMIO)
│   └── src/
│       ├── proto.rs                  # Klipper msgblock framing, CRC-16/CCITT, signed-VLQ codec, identify zlib blob
│       ├── sched.rs                  # 32-bit DWT->CYCCNT timer wheel & cooperative task flags
│       ├── stepper.rs                # queue_step, both_edge, POSITION_BIAS, trsync stop-on-trigger
│       ├── pwm_adc.rs                # Software PWM/digital-out (max_duration/shutdown_value) + hard-shutdown ADC monitor
│       ├── spi_lis2dw.rs             # Software SPI + LIS2DW 1600 Hz FIFO batcher
│       ├── prtouch.rs                # CS1237 state machine, filter_closest/IIR/HF, PA15 trigger, delta-zip, prtouch_step, apax
│       ├── z_align.rs                # 2-pass dual-Z alignment + safeDist skew guard + finetuning
│       ├── fancheck.rs               # 120-sample 3.2 kHz tach window & RPM estimator
│       ├── transparent.rs            # Length-aware RS485 USART3 bridge (rx_buf[2] + 3 early exit)
│       └── aux.rs                    # endstop, trsync, counter, buttons, tmcuart (K2 F021 Z), query_gpio_status
├── k2mcu-fw/                         # Bare-metal GD32F303 binary crate (thumbv7em-none-eabi soft-float: zero FPU lazy-stack overhead in ISRs, integer/fixed-point math)
│   ├── memory_xe.x                   # GD32F303RET6: FLASH 0x0800_3000 (96 KiB cap), RAM 0x2000_0000 (64 KiB)
│   ├── memory_xb.x                   # GD32F303CBT6: FLASH 0x0800_3000 (96 KiB cap), RAM 0x2000_0000 (32 KiB)
│   └── src/
│       ├── pac.rs / hal.rs           # GD32F303 RCU/PMU High-Drive/AFIO/GPIO/USART2/USART3/ADC1/IWDG/DWT/SysTick (ZERO 0x4002_2xxx!)
│       ├── rt.rs                     # Vector table @ 0x0800_3000, +0x200 header, fault/panic heater-cutoff traps
│       └── bin/
│           ├── k2mcu_main_gd32f303xe.rs  # mcu0 profile (64 KiB RAM, mcu INITIAL_PINS, XMODEM CRC, transparent disabled)
│           └── k2mcu_noz_gd32f303xb.rs   # noz0 profile (32 KiB RAM, noz INITIAL_PINS, BUYPASS CRC, USART3 230.4k)
├── tools/mcu/k2mcu_image.py          # +0x200 header stamper & inspector enforcing XMODEM (mcu0) vs BUYPASS (noz0)
├── nix/verify-gd32f303-fw.py         # Build-time ELF + .bin static audit (wired into flake.nix)
└── k2busd/
    ├── src/dfu.rs                    # Add guarded `dfu probe-mcu` / `dfu flash-mcu --target mcu0|noz0` / `dfu start-app-mcu`
    └── tests/gd32_emu/               # Virtual Cortex-M4 + GD32F303 SoC + CS1237 + LIS2DW + bootloader emulator
```

### 6.2 Compile-Time & Build-Time Safety Invariants (`nix/verify-gd32f303-fw.py`)

Every `nix build '.?submodules=1#k2mcu-fw'` artifact must pass automated ELF + `.bin` auditing before it can ever be flashed:
1. **Zero Flash Controller Access:** Disassembly contains zero references to `0x4002_2xxx` (`FMC`) — the `12 KiB` bootloader at `0x0800_0000..0x0800_2FFF` is structurally unwritable.
2. **Board-Specific CRC-16, Specialization & Memory Bounds:** `k2mcu-main-gd32f303xe.bin` (`MainBoardSpec`, `4,096` move slots, `61.20 KiB` Flash, `.data = 0 B`, `53.39 KiB` SRAM, `10.61 KiB` stack headroom) is validated with `CRC-16/XMODEM`, `MSP = 0x2001_0000`, `<= 96 KiB`; `k2mcu-noz-gd32f303xb.bin` (`NozzleBoardSpec`, `1,792` move slots, `67.99 KiB` Flash, `.data = 0 B`, `25.93 KiB` SRAM, `6.07 KiB` stack headroom) is validated with `CRC-16/BUYPASS`, `MSP = 0x2000_8000`, `<= 96 KiB`.
3. **Fault/Panic Heater-Cutoff Proof:** `NMI`, `HardFault`, `MemManage`, `BusFault`, `UsageFault`, every unused vector, and `#[panic_handler]` all branch directly to a single trap that clears `PC8`, `PC12`, `PB8`, `PB6`, and sets `PA9`/`PB2` HIGH (disabling heaters & motors) before triggering `NVIC_SystemReset()` into DFU.
4. **No Accidental `USART3` on `mcu`:** `k2mcu_main_gd32f303xe` contains zero `0x4000_4800` (`USART3`) register accesses and traps Vector[55] (`USART3`) to `_k2mcu_fault_trap`, structurally eliminating the `PB10`/`PB11` Y-step/X-endstop conflict.
5. **ISR Stack & Latency Budget:** All active ISRs (`USART2`, `DMA0_CH5`, `DMA0_CH6`, `EXTI9_5`, `EXTI15_10`, `TIMER1`/`SysTick`, and `USART3` on `noz0`) stay under strict stack bounds (`<= 512 B` each) with zero heap allocation, zero `dmb` barriers, zero `u64_div_rem`, and zero blocking loops inside ISRs.

### 6.3 Virtual-First 4-Layer Simulation & Testing Strategy

```mermaid
flowchart TB
  L1["Layer 1: k2mcu-core Unit & Property Tests\n(>=99% line coverage: VLQ, stepgen, CS1237, delta-zip, z_align, fancheck, transparent)"]
  L2["Layer 2: Thumb-2 Cortex-M4 + GD32F303 Binary Emulator (k2busd/tests/gd32_emu/)\nExecutes real compiled .bin images: boot -> PMU HD -> INITIAL_PINS -> identify -> reset -> 0x75 DFU -> 0x02FD"]
  L3["Layer 3: Full Multi-MCU Virtual Printer SIL\nk2klippy <-> [Emulated mcu.bin + Emulated noz.bin + Emulated ch32_emu 023/022 k2foc-fw]\nEnd-to-end: PRTOUCH_HOME_Z, BED_MESH, KZ_ALIGN_BOTTOM, transparent 022, LIS2DW, ADC fault shutdown"]
  L4["Layer 4: Staged Cold-Heater Hardware Commissioning on K2 Plus\nStage 0 Archive -> Stage 1 noz0 (cold) -> Stage 2 mcu0 (cold) -> Stage 3 thermal PID & print sign-off"]
  L1 --> L2 --> L3 --> L4
```

- **Layer 1 (`k2mcu-core` Host Test Suite):** Exhaustive unit and fuzz/property tests verifying exact wire parity against the live-captured `live_mcu_dict.json` / `live_nozzle_mcu_dict.json` command schemas, `k2prtouch` delta-zip round-trips, `prtouch_pres` filter + `lmt_dead`-in-samples trigger accuracy across noisy synthetic load-cell taps, `z_align` 2-pass skew/stuck-endstop abort paths, `fancheck` RPM accuracy from `300..15,000 RPM` + stuck-pin rejection, `transparent_send` `rx_buf[2] + 3` early completion and timeout, and `adc` hard-shutdown heater cutoff.
- **Layer 2 (Bare-Metal ARM Cortex-M4 / GD32F303 Binary Emulator — `k2busd/tests/gd32_emu/`):** Mirrors `k2busd/tests/ch32_emu/`, executing the **actual cross-compiled `k2mcu-main-gd32f303xe.bin` and `k2mcu-noz-gd32f303xb.bin` binaries** instruction-by-instruction on a virtual `GD32F303` SoC (`RCU`, `PMU` High-Drive handshake, `AFIO`, `GPIOA..E`, `USART2`, `USART3`, `ADC1`, `IWDG`, `DWT->CYCCNT`, `SysTick`, `NVIC`, `SCB->AIRCR`), virtual `CS1237` (29-clock config + 27-clock data), virtual `LIS2DW`, and virtual `12 KiB` factory bootloader enforcing **`CRC-16/XMODEM` on `mcu0` and `CRC-16/BUYPASS` on `noz0`**! Proves live DFU round-trip (`identify` → `reset` → `0x75` → `0x00FF` → `0x03FC` → `0x01FE` → `2,048 B` chunks → `0x20DF` → `0x02FD`), `IWDG` timeout recovery, and `HardFault` heater cutoff on the exact bytes to be flashed.
- **Layer 3 (Full Multi-MCU Virtual Printer SIL):** Wires live `k2klippy` directly to **both** emulated `GD32F303` binaries **and** the existing `ch32_emu` `k2foc-fw` emulators (`nozzle_mcu:USART3` connected to emulated `022` `CH32V303`, `mcu` `STEP`/`DIR` pins driving emulated `023` `TIM3`/`EXTI8`, `nozzle_mcu:PA15` wired to `mcu:PC7`). Verifies full multi-MCU `clocksync`, `stepcompress` CoreXY motion timing (`0` `Stepper too far in past`), `PRTOUCH_HOME_Z` hardware `PA15→PC7` stop latency, `KZ_ALIGN_BOTTOM`, `transparent_send` `022` motor telemetry, `LIS2DW` FFT sweep, and `verify_heater` ADC discontinuity shutdown before touching real silicon.
- **Layer 4 (Staged Cold-Heater Hardware Commissioning Ladder):**
  1. **Stage 0 (Pre-Flight & Archive):** Archive stock `mcu0_140_G32-mcu0_022_000.bin` and `noz0_130_G30-noz0_021_000.bin` (already live-verified bit-for-bit identical to the `1.1.8.0` OTA) and confirm `k2busd dfu probe-mcu --exit-to-app` on both `/dev/ttyS2` and `/dev/ttyS3`.
  2. **Stage 1 (`nozzle_mcu` First — Cold Hotend, `M84`):** Flash `k2mcu-noz-gd32f303xb.bin` via `k2busd dfu flash-mcu --target noz0 --execute`; verify `identify`, `OCTL` heater-off safety (`PB8 = 0`, `PB2 = 1`), `PA0` ambient thermistor, `LIS2DW` ID & noise floor, `CS1237` `1280 Hz` live stream, `transparent_send` `022` FOC query, `reset` → `0x75` rollback round-trip, and `0x04FB` `022` DFU bridge integrity.
  3. **Stage 2 (`mcu` Next — Cold Bed/Chamber, `M84`):** Flash `k2mcu-main-gd32f303xe.bin` via `k2busd dfu flash-mcu --target mcu0 --execute`; verify `identify`, `INITIAL_PINS` (`PC8 = 0`, `PC12 = 0`, `PC9 = 0`, `PA9 = 1`), `PC4`/`PC5` ambient thermistors, `PC7` PRTouch endstop edge triggered by `nozzle_mcu:PA15`, `fancheck` RPM on `PC6`, `reset` → `0x75` rollback round-trip, then supervised low-speed `STEP`/`DIR` micro-jogs + `KZ_ALIGN_BOTTOM` + `PRTOUCH_HOME_Z` with all 5 `k2foc-fw` servos live.
  4. **Stage 3 (Supervised Thermal & Print Sign-Off):** Low-temperature stepped heater validation (`40 °C` → `60 °C` bed, `140 °C` → `220 °C` hotend) verifying PWM duty, `verify_heater`, and ADC-fault cutoff, followed by full `SMART_PRIME_CAL` + `BED_MESH_CALIBRATE` + supervised test print.

---

## 7. Live Hardware Commissioning Results (K2 Plus `F008` — 8-Stage Sign-Off)

Completed end-to-end on a K2 Plus (`F008`, `CR0CN240319C13`, `0.8 mm` nozzle, external spool PLA) with all 7 MCUs running open-source Rust (`k2mcu-fw` `k2mc_001_000` on `mcu`, `k2nz_001_000` on `nozzle_mcu`, and `k2foc-fw` on `X`/`Y`/`Z`/`Z1`/`E`):

| Stage | Scope | Hardware-Verified Result |
| :--- | :--- | :--- |
| **Stage 0–1** | Pre-flight archive, `noz0` cold flash & two-way stock rollback drill | Flashed `k2mcu-noz-gd32f303xb.bin` (`CRC-16/BUYPASS`, `2,048 B` chunks) via `k2busd dfu flash-mcu`, proved full rollback to stock `noz0_130` and forward re-flash; verified `PB8=0`/`PB2=1`/`PA15=1`, ambient `PA0` thermistor, `LIS2DW`, `CS1237` `1280 Hz` stream, and `USART3` `transparent_send` to `022` FOC. |
| **Stage 2** | Hotend thermal qualification (`220 °C`) & `022` extruder motion | Stepped `50 °C -> 140 °C -> 220 °C` PID stability, live `M112` cutoff under full heater load (`PB8` drops immediately), hotend fan (`~16,000 RPM`), part fan (`!PB15` + `PB6`), and `E` extrusion via `022` FOC (`0` faults). |
| **Stage 3** | Mainboard `mcu0` cold flash & peripheral bring-up | Flashed `k2mcu-main-gd32f303xe.bin` (`CRC-16/XMODEM`) via `k2busd dfu flash-mcu`; verified `INITIAL_PINS` (`PC8=0`, `PC12=0`, `PC9=0`, `PA9=1`), bed/chamber ADCs, `PC7` PRTouch contact link, `fancheck`, and LEDs (`0` invalid bytes). |
| **Stage 4** | Cold kinematics, `KZ_ALIGN_BOTTOM`, `PRTOUCH`, bed mesh, resonance & `500 mm/s` endurance | `G28` + `Z_TILT_ADJUST` converged to `0.0125 mm` span; `PROBE_ACCURACY SAMPLES=10` achieved **`0.0075 mm` range / `0.002305 mm` std dev** (`0` retransmits); `5×5` `BED_MESH_CALIBRATE` (`25/25`, `0` retx); `TEST_RESONANCES` `X`/`Y` (`20–120 Hz`); speed escalation to **`500 mm/s @ 15,000 mm/s²`** + 10-cycle `300 mm/s @ 10,000 mm/s²` sweep (`71.5 s`, `0` invalid, `0` resets, all 5 FOC motors `ok`). |
| **Stage 5** | AC mains bed (`PC8`/`PC4`), chamber PTC (`PC12`/`PC5`/`ptc_fan`), live `M112` cutoffs & EMI soak | Live `M112` under `100%` AC bed load cut `PC8` immediately; `CHAMBER_HEAT TARGET=45` spun `ptc_fan` (`7,395–7,627 RPM`), dual-sensor `PC5` parity `±0.06 °C`, live `M112` cut `PC12` + `ptc_fan` immediately; 2-min combined `215 °C` + `60 °C` EMI soak ran with `0` invalid and `0` retransmits on both MCUs. |
| **Stage 6** | 16-layer heated dry-run air print (`215 °C` / `60 °C`, `Z = 35–43 mm`, `220 mm/s` infill + `G2`/`G3` arcs + fan ramps) | Completed `100.0%` (`293.8 s`), `0` invalid bytes, `0` new retransmits on both MCUs, hotend FF RMS error `0.220 °C`, `mcu_temp = 38.4 °C`, `nozzle_mcu_temp = 47.2 °C`, all 5 FOC motors `ok`. |
| **Stage 7.1** | Live `50×50 mm` PLA first-layer patch (`0.8 mm` nozzle, `220 °C` / `60 °C`, full `START_PRINT` + `SMART_PRIME_CAL` + adaptive mesh + `END_PRINT`) | Completed `100.0%` (`472.0 mm` filament), optical SmartPrime converged (`PA k0=0.0437 s`, `M221=95.3%`, `Z_adj=-0.035 mm`), `0` invalid bytes, `0` new retransmits during extrusion, clean flat adhesion verified on chamber camera. |
| **Stage 7.2** | Live `20×20×20 mm` PLA calibration cube (49 layers, `220 °C` / `60 °C`, warm `START_PRINT` + adaptive mesh + `END_PRINT` + `POST_PRINT_SURFACE_AUDIT`) | Completed `100.0%` (`1,781.7 mm` filament), `0` invalid bytes, **`0` new retransmits across all 49 layers on both MCUs**, hotend FF RMS error `0.326 °C` (`mean_err = +0.030 °C`), CoreXY FOC `A/B = 1.009`, all 5 FOC motors `ok`, nozzle-cam surface audit: **`verdict=well_fused`, `fusion=0.991`, `gap=0.28%`, `ridge=0.00%`**. |
| **Stage 8** | Hardware-offload & `800 mm/s` optimization sign-off (`APB2 120 MHz`, `DMA0_CH5/6` + `EXTI3`, `TIMER1` + `500 ns` `SF_OPT_UNSTEP`, `SPI0`, `EXTI13`, IRQ `USART3`) | `Z_TILT_ADJUST` **`0.0050 mm` span**; `PROBE_ACCURACY SAMPLES=10` **`0.0050 mm` range / `0.001953 mm` std dev**; 3× **`800 mm/s @ 30,000 mm/s²`** (`64 kHz`/axis) CoreXY sprints + 6× `G2`/`G3` arcs (`+48.9 KiB` `queue_step`, **`0` new retransmits, `0` invalid bytes, `srtt = 0.001 s`, `rttvar = 0.000 s`**, 5/5 FOC servos `ok`, final encoder err `<= 0.9 µm`); hardware `SPI0` `TEST_RESONANCES` `X`/`Y` (`320,096` samples, `2.70 MB` from `nozzle_mcu`, `0` invalid, `0` retransmits); `EXTI13` un-aliased blower tach (`0.007%` jitter, `0.0 RPM` stopped); IRQ `USART3` `022` FOC bridge (`0` bus errors). |

### Commissioning Engineering Notes & Real-Time Lessons Learned
- **Cortex-M4 `BASEPRI` UART Preemption, `DMA0_CH5/6` + `EXTI3` & `120 MHz TIMER1` + `500 ns` `SF_OPT_UNSTEP`:** Earlier firmware drove CoreXY steppers in 2-edge `SysTick` mode (`2.0 µs` pulse, `~68 kHz` ISR rate at `300 mm/s`). Upgrading to `APB2 = 120 MHz`, `TIMER1` (`120 MHz` free-running compare), `step_pulse_duration: 0.0000005` (`500 ns` single-ISR `SF_OPT_UNSTEP`), `DMA0_CH5/6`, and `EXTI3` (`PA3` start-bit wakeup in `WFI`, keeping `USART2_CTL0.IDLEIE = 0` so the CPU never touches `USART2_DATA` and cannot steal an `RBNE` byte from `DMA0_CH5`) scaled sustained live motion to **`800 mm/s @ 30,000 mm/s²`** (`64 kHz` step rate per axis) with `0` retransmits and `0.001 s` `srtt`.
- **PRTouch Filter Cascade Fidelity:** Exact `filter_closest_prev` cluster estimator + 21-sample `hf_hist` fed from delayed `src[20]` (`~55`-sample / `43 ms` baseline window) + `ned_tftr` writing `flt[59]` + `w[1]`/`w[2]` lookahead improved live `PROBE_ACCURACY` from `0.015 mm` to `0.002305 mm` std dev (`0.0075 mm` range over 10 samples).
- **Shutdown `SysTick` Storm Guard (`trigger_shutdown`):** Calling `set_next_timer(now + 10 ms)` unconditionally inside `McuEngine::trigger_shutdown()` relaxes `SysTick->LOAD` from any active `240`-tick (`2.0 µs`) stepper pulse reload back to the `10 ms` heartbeat ceiling so shutdown never leaves a `500 kHz` timer interrupt storm starving `poll_background` (`DEBUG_READ`, `CLEAR_SHUTDOWN`, `RESET`, and `IWDG` feeds).
- **Host-Side `k2klippy` Findings Fixed & Regression-Tested (`k2klippy/tests/k2mcu_sil.rs`):**
  1. `exec_set_heater_temp` (`M109`/`M190`) and `exec_temperature_wait` in `k2klippy/src/gcode.rs` now call `wait_moves()` before blocking so buffered lookahead moves transition to `NeedPrime` instead of leaving `print_time` frozen across multi-tens-of-seconds heating waits.
  2. `run_resonance_vibration_sweep` (`k2klippy/src/gcode.rs`) now streams in `32`-segment batches (`note_lookahead_step_generation(false)`) and paces against live MCU time via `wait_until_print_time_reached(queued_pt - 1.0)` whenever `queued_pt > est_pt + 1.8 s`, preventing full-sweep (`5–133 Hz`) `serialqueue` backlog stalls on `CPU1`.

### 7.1 Safe Read-Only `DEBUG_READ` Diagnostic Hooks (Allowed in Shutdown)

`k2mcu-core` / `k2mcu-fw` allow Klipper `debug_read order=%c addr=%u` (`cmd::DEBUG_READ`) even while in `SHUTDOWN` (`HF_IN_SHUTDOWN`) against an explicit read-only allowlist (all other addresses return `0` without faulting):

| Address | Source | Semantics |
| :--- | :--- | :--- |
| **`0x4002_1024`** | `k2mcu-fw` (`G_RESET_DIAG[0]`) | Cached `RCU_RSTSCK` captured at early boot before clearing `RSTFC` (`bit 29` = `FWDGTRSTF` `500 ms` `IWDG` reset, `bit 28` = `SWRSTF` software/Klipper `reset`, `bit 26` = `EPRSTF` external pin reset). |
| **`0xE000_ED24`** | `k2mcu-fw` (`G_RESET_DIAG[1]`) | Boot-preserved trap breadcrumb tag (`0xFACE_0001` fault, `0xFACE_0002` panic, `0xFACE_0003` reset command). |
| **`0xE000_ED28`** | `k2mcu-fw` (`G_RESET_DIAG[2]`) | Captured ARM Cortex-M4 `SCB_CFSR` (Configurable Fault Status Register) from the previous fault trap. |
| **`0xE000_ED2C`** | `k2mcu-fw` (`G_RESET_DIAG[3]`) | Captured ARM Cortex-M4 `IPSR` exception number from the previous fault trap. |
| **`0xE000_ED30`** | `k2mcu-core` (`last_stepper_diag[0]`) | Packed `(remaining_count << 16) | stepper_idx` captured on `StepperTooFarInPast`. |
| **`0xE000_ED34`** | `k2mcu-core` (`last_stepper_diag[1]`) | Target step `waketime` tick (`DWT->CYCCNT`) of the faulting transition. |
| **`0xE000_ED38`** | `k2mcu-core` (`last_stepper_diag[2]`) | Actual `now` (`DWT->CYCCNT`) at the faulting transition. |
| **`0xE000_ED3C`** | `k2mcu-core` (`last_stepper_diag[3]`) | Signed delta `waketime - min_next` as `u32` (always `< -120,000` ticks = `-1.0 ms` on `StepperTooFarInPast`). |

### 7.2 Rootfs Integration & On-Device Safe Flashing (`/usr/bin/k2-flash-mcu`)

Both `k2mcu-fw` (`mcu0` + `noz0`) and `k2foc-fw` (`023` + `022`) stamped binaries and JSON manifests are bundled cleanly into the K2-OpenKlipper Nix bundle and ARMv7 SquashFS rootfs (excluding raw `.elf` files so the rootfs ELF audit enforces ARMv7-only userspace executables):

- **Bundled Firmware Paths (SquashFS):**
  - `/opt/k2-openklipper/firmware/k2mcu/k2mcu-main-gd32f303xe.bin` (+ `.manifest.json`)
  - `/opt/k2-openklipper/firmware/k2mcu/k2mcu-noz-gd32f303xb.bin` (+ `.manifest.json`)
  - `/opt/k2-openklipper/firmware/k2foc/k2foc-023-axis.bin` (+ `.manifest.json`)
  - `/opt/k2-openklipper/firmware/k2foc/k2foc-022-extruder.bin` (+ `.manifest.json`)
- **Single-Descriptor Klipper→DFU Entry (`k2busd dfu flash-mcu --enter-boot`):** Opens the serial device at `230,400` 8N1, learns the live MCU's Klipper `receive_seq` from an empty-frame ACK, transmits Klipper `reset` (cmd `72`), switches the same open file descriptor to `115,200` 8N1 via `SerialPort::set_baud`, and runs `0x75` DFU sync (falling back cleanly if the MCU is already sitting in its `115,200` factory bootloader).
- **Safe On-Device Wrapper (`/usr/bin/k2-flash-mcu`):**
  - Defaults to `--dry-run` (`k2-flash-mcu --target all`); requires explicit `--execute` to flash.
  - Queries local Moonraker (`127.0.0.1:4408`) before touching `k2host` and refuses to flash if any heater (`extruder`, `heater_bed`, `chamber_heater`) has `target > 0` or `temperature > 48 °C`.
  - Pre-validates every image (`k2busd dfu flash-mcu --dry-run`) before stopping `k2host`, uses a POSIX `trap` to guarantee `s6-svc -u /run/service/k2host` on any exit path, flashes `noz0` before `mcu0`, and supports `--bin <path> --allow-stock-rollback` for two-way stock rollback.

---

## 8. Capabilities Unlocked by `1.25 Mbps` Host UART & Hardware Timer PWM

With `k2mcu-fw` (`k2mc_001_002` / `k2nz_001_002`) providing **`1,250,000` / `625,000` bps zero-error host UART (`0.000%` divisor error on both `T113-i` `100 MHz` & `GD32F303` `60 MHz` `PCLK1`)**, `512 B` `DMA0_CH5/6` rings (`384 B` `RECEIVE_WINDOW`), zero-race `EXTI3` wakeup, `EXTI` zero-poll `ButtonsGroup`, native `120 MHz` `TIMER0`/`2`/`3`/`4` hardware fan/LED PWM, exact-scaled `EXTI` tachometers (`freq * 30 / ppr`), dynamic `1.25 Mbps` `nozzle_mcu ↔ 022` `USART3`, and two-regime on-MCU `McuThermalGuard`, the following capabilities are live or planned (see also [NEXT-PROJECTS.md](../project/NEXT-PROJECTS.md)):

### 8.1 Live Link & Hardware PWM Qualification (Completed on K2 Plus `F008`)
1. **Per-Port `1,250,000 bps` Qualification (`/dev/ttyS2` & `/dev/ttyS3`) — *Live-Qualified (`35b79a8`)*:** Both `mcu` (`/dev/ttyS2`) and `nozzle_mcu` (`/dev/ttyS3`, `~1 m` drag-chain umbilical) are promoted to exact **`1,250,000 bps`** (`TCGETS2 ispeed=1250000 ospeed=1250000`, `5.43×` stock) with `> 200 KB` sustained `1,600 Hz` `LIS2DW` + `11,719 RPM` blower + bed/hotend heater EMI traffic at `0` framing errors, `0` invalid bytes, and `< 0.5 ms` `srtt` (preserving automatic `625k → 230.4k` fallback on legacy firmware).
2. **Hardware PWM Linearity & Safe Cutoff — *Live-Qualified (`098d44d`)*:** Verified linear `25 kHz` `TIMER0` duty response (`1,515..12,301 RPM` on `nozzle_mcu:PB15` / `PC13`), `2 kHz` flicker-free `chamber_led`, and immediate `TIMER0_CCHP` hardware cutoff on `M112` / `McuThermalGuard` shutdown.

### 8.2 Hardware Timer PWM, Two-Regime Thermal Guard, `EXTI` Buttons & Fleet Auto-Heal (Live-Qualified on K2 Plus `F008`)
- **Two-Regime On-MCU Thermal Runaway Guard (`McuThermalGuard`, `k2mc_001_002` / `k2nz_001_002`):** Zero-`.data`, zero-protocol-change bare-metal safety supervisor pairing `nozzle_mcu` (`PB8 ↔ PA0`) and `mcu` (`PC8 ↔ PC4`; `PC12 ↔ PC5`). Independently cuts heaters via `trigger_shutdown()` on (1) unmonitored active heater (`> 3.5 s`), (2) 2-sample `> 600 LSB` broken/shorted thermistor step discontinuity against a 3-sample `median3_u16` confirmed baseline (immune to single-sample EMI spikes), (3) **cold-regime no-rise runaway** when NTC ADC is above the steady-state threshold (`PB8 > 1,500 LSB` / `< ~160 °C` for `25 s` without `>= 8 LSB` drop; `PC8 > 3,300 LSB` / `< ~65 °C` for `120 s` without `>= 6 LSB` drop), and (4) **hot-regime detached-thermistor runaway** when already hot (`<= threshold`) at sustained `>= 85.7%` duty and temperature *falls* (`+120 LSB / 15 s` hotend, `+250 LSB / 30 s` bed), eliminating steady-state `100%` duty false trips during high-flow `250 °C+` printing or `110 °C` ABS/ASA bed soak (self-limiting PTC chamber `PC12` enforces unmonitored-heater + step-jump supervision without open-door false trips). Complemented by `k2klippy`'s startup multi-sensor cold-boot sanity cross-check (`> 15 °C` spread across idle `< 42 °C` sensors sets `webhooks.thermal_sanity_warning`).
- **Hardware `EXTI` Zero-Poll `ButtonsGroup` (`k2mc_001_002` / `k2nz_001_002`):** `ButtonsGroup` attaches hardware `EXTI` (`lines 5..=15`) for configured button pins (`~PA5` side RFID notify with internal pull-down `pull_up = -1`) and parks its `500 Hz` polling timer whenever `unacked_len == 0`, eliminating idle button polling (`0 Hz` idle wakeups, instantaneous edge wake, retransmit timer active only until `buttons_ack`).
- **Ultrasonic `25 kHz` 4-Wire Blower & Unified `2 kHz` `TIMER2`/`TIMER4` PWM — *Live-Verified*:** `TIMER0` drives `!nozzle_mcu:PB15` / `!PB14` at `25 kHz` (`cycle_time: 0.00004`, `PSC = 0`, `CAR = 4,799`, `12.2-bit` resolution, `1,515..12,301 RPM`, `0` CPU IRQs). On `mcu`, `auxiliary_fan` (`PB4`, `TIMER2_CH0`), `exhaust_fan` (`PA0`, `TIMER4_CH0`), and `chamber_led` (`PB0`, `TIMER2_CH2`) all share unified `2 kHz` (`cycle_time: 0.0005`), eliminating the `TIMER2` period conflict and verified simultaneously active at `0` invalid MCU bytes.
- **Closed-Loop Target-RPM Fan Control & Slicer-Transparent `SET_FAN_RPM_MODE` (`k2klippy`) — *Live-Verified*:** `1 Hz` tachometer-synchronized PI controller (`kp = 1.2e-5`, `ki = 8e-6`, `1.5 s` feedforward spin-up hold, `±35 RPM` deadband, `6%/s` slew clamp + anti-windup, `3.5 s` stall alarm) supports both explicit `SET_FAN_RPM` and slicer-transparent `SET_FAN_RPM_MODE [FAN=fan] ENABLE=0|1 [MAX_RPM=...]` (mapping standard `M106 S0..255` / `SET_FAN_SPEED` onto closed-loop target RPM while `M107` stops the fan and preserves `rpm_mode`). Verified live on `M106 S128` (`6,174 RPM` target), `M106 S204` (`9,840 RPM` target), and `M107`.
- **Automatic Safe 10-MCU Boot Self-Healing (`/usr/bin/k2-flash-fleet --auto` & `/usr/libexec/k2-fleet-autoheal`) — *Live-Verified*:** Audits all **10/10** live MCUs (including `foc-e(022)` via `k2_motor_bus.e_fw_version`), automatically upgrades only drifted `STALE_OSS` (`k2*`) firmware once per OS bundle manifest MD5 stamp (`/mnt/UDISK/.system/fleet-healed-<hash>`) when idle, cold (`< 48 °C`), no PLR job is pending, and not opted out (`/mnt/UDISK/.system/no-auto-flash-fleet`), while preserving intentional `STOCK` rollbacks. Verified unattended on Slot A boot upgrading `0x11` (`k2r0_010_004`), `noz0` (`k2nz_001_002`), and `mcu0` (`k2mc_001_002`) to 10/10 `UP_TO_DATE`.

### 8.3 High-Bandwidth Host UART & Dynamic `1.25 Mbps` `nozzle_mcu ↔ 022` `USART3`
- **Dynamic `1.25 Mbps` `nozzle_mcu ↔ 022` `USART3` Bridge — *Live-Verified*:** Auto-promotes `nozzle_mcu ↔ 022` `USART3` to **`1,250,000 bps`** via unicast `0x0D <code, 0xA5, 0x5A>` whenever open-source `k2foc_03_022` is detected (refusing stock `mot*` drives and promoting `022` even when a stock CFS locks `/dev/ttyS5` to `230.4 kbps`), mirrors `k2foc-fw`'s `10.0 s` bus-silence deadman so `022` still enters `6 MHz HSE` deep standby at `230.4 kbps` when idle, scales in lockstep with `MOTOR_BUS_BAUD`, and recovers `022` across instant `FIRMWARE_RESTART` via broadcast `0x0D` demote (`10× MOTOR_TELEMETRY MOTOR=e`: `0.720 s` at `1.25M` vs `0.800 s` at `230.4k`, `0` bus errors).
- **Continuous In-Print `1,600 Hz` `LIS2DW` Spectral Monitoring:** Reduces `1,600 Hz` 3-axis accelerometer wire utilization on `/dev/ttyS3` from `~45%` (`230.4k`) to **`~16%` (`625k`) / `~8%` (`1.25M`)**, enabling live background belt-slip, loose-hardware, and resonance-drift monitoring during active prints.
- **In-Print `1,280 Hz` `CS1237` Force + `022` FOC `iq` Fusion:** Streams full-rate nozzle load-cell telemetry concurrently with extruder `queue_step` and `1.25 Mbps` `022` `USART3` telemetry for real-time nozzle-crash, part-detachment, and partial-clog detection.
- **Higher-Density Motion Trajectories:** `2.71×`–`5.43×` host→MCU throughput paired with `384 B` pipelining, `4,096` move slots, and `500 ns` single-ISR `TIMER1` stepping supports tighter `G2`/`G3` arc chord tolerances, $G^2$ spline corner blending, and higher CoreXY speed/accel ceilings with minimal `serialqueue` queue depth.
