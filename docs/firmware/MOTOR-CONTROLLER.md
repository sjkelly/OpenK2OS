# K2 closed-loop motor controllers

The K2's X and Y motors (plus Z/Z1 on K2 Plus and the extruder) are closed-loop
FOC servo drives with their own `CH32V303` controller board. Klipper still sends
them hardware `STEP`/`DIR`, while setup, stall homing, protection, telemetry, and
tuning run over RS-485 (`/dev/ttyS5`, booting at `230,400` baud and automatically
promoting to exact **`1,250,000 bps` / `712 fps`** when all responsive nodes run
open-source Rust firmware and no stock CFS `0x01` is attached, then demoting back
to `230,400` baud in deep standby). The extruder controller is reached through
the nozzle MCU's `transparent_send` command. For the bare-metal WCH `CH32V303`
RISC-V MCU architecture, GPIO pinout, `MT6826S`/`MT6835` SPI encoder interface,
`20 mΩ` vs. `50 mΩ` board shunt split, and open-source FOC porting guide, see
**[MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md)**; for the `#![no_std]` Rust
FOC & `k2klippy` kinematics co-design, see
**[MOTOR-FOC-KINEMATICS-INTEGRATION.md](MOTOR-FOC-KINEMATICS-INTEGRATION.md)**;
and for the staged `Stage 0..5` hardware commissioning & rollback runbook, see
**[MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md)**.

On K2OS, `k2busd` (hosted on `CPU0` at `SCHED_FIFO 40` inside unified `k2host`)
owns `/dev/ttyS5` with hardware TX safety guardrails, and `k2klippy`
(`k2_cfs_hark.rs`) handles the wake-up handshake at boot and exposes
`MOTOR_BUS_SEND ADDR=<n> PAYLOAD=<hex> [READ_LEN=<bytes>] [TIMEOUT=<s>] [CHECK=1]`
and `MOTOR_BUS_BAUD [BAUD=230400|625000|1250000]` for bus control. Frame parsing
and fault decoding (`k2busd::proto`, including reply checks, fault bit names,
stall mode echo, fault recovery, temperature, and address reads) were originally
informed by [Jacob10383's K2 Plus custom firmware](https://github.com/Jacob10383/k2-plus-custom-firmware)
(GPLv3).

## Addresses

| Motor | Address | K2 Plus (`F008`) Bus & Kinematics |
| --- | --- | --- |
| X (CoreXY motor on `[stepper_y]` `PB9`/`PB10`) | 0x81 (129) | `/dev/ttyS5`; shaft $\Delta\theta \propto +\Delta X - \Delta Y$ (stationary on $+\Delta X = +\Delta Y$ diagonal) |
| Y (CoreXY motor on `[stepper_x]` `PB7`/`PB8`) | 0x82 (130) | `/dev/ttyS5`; shaft $\Delta\theta \propto -(\Delta X + \Delta Y)$ (carries $+\Delta X = +\Delta Y$ diagonal) |
| Z (left leadscrew, K2 Plus only) | 0x83 (131) | `/dev/ttyS5` (`STEP=1, DIR=0` at wake) |
| Z1 (right leadscrew, K2 Plus only) | 0x84 (132) | `/dev/ttyS5` (`STEP=1, DIR=1` at wake) |
| E (extruder pancake servo) | 0x81 (or 0x85) | Isolated RS485 bus via `nozzle_mcu` `transparent_send` |

Each controller picks its address at the wake broadcast (`0x0e 0x01`) by
briefly switching its `PB3` (`STALL`) pin to input and reading `PB4` (`STEP`)
and `PB8` (`DIR`): **addr = 0x81 + DIR + 2 x STEP** (Jacob10383's notes). That
is why the K2 wake holds mainboard `PB7` (`[stepper_x]` `DIR`) high and `[stepper_y]`
`PB9`/`PB10` low: the `[stepper_y]` controller lands on `0x81` and the
`[stepper_x]` controller lands on `0x82` (on K2 Plus, Z holds `STEP=1, DIR=0` →
`0x83` and Z1 holds `STEP=1, DIR=1` → `0x84`). The extruder controller reads
nozzle MCU `PB4` (`DIR`) and `PB5` (`STEP`), so with `PB4` left high by a print
it takes `0x82` and ignores `0x81` requests; the wake holds `PB4` low.
`MOTOR_E_ADDR` asks it which address it took (`0x80` = none).

**Live-confirmed X/Y mapping (`F008`):** A pure `+10.0 mm` `+X` move rotates
`0x81` by `+\pi/2 rad` (`+800` microsteps, `+8,192` encoder counts) and `0x82`
by `-\pi/2 rad` (`-800` microsteps, `-8,192` encoder counts), while a pure
`+10.0 mm` `+Y` move rotates both `0x81` and `0x82` by `-\pi/2 rad`. Jacob10383's
firmware calls `0x82` "Motor X" (matching Klipper's `[stepper_x]` pins) and
`0x81` "Motor Y"; our code and messages keep `0x81` = `X` and `0x82` = `Y` for
config compatibility.

## Opcodes (second payload byte)

All 19 commands registered in the `mot*_C30` command table (`bcast=1` accepts
`0xFE`/`0xFF` broadcast frames; all others require unicast):

| Opcode | CLI Name | Bcast | Use & Subcommands |
| --- | --- | --- | --- |
| `00` | `help` | 0 | Command help / index query |
| `01` | `reboot` | 1 | Software reset (`00 01`) |
| `02` | `encoder_calibrate` | 0 | MCU-side bidirectional encoder sweep calibration |
| `03` | `encoder_calibrate_official` | 0 | Triggers MagnTek `MT6826S`/`MT6835` hardware self-calibration & burns sensor EEPROM (`0xC0`, ~6 s) |
| `04` | `elec_offset_calibrate` | 0 | Factory electrical zero (`0x09`) & phase-order (`0x0a`) alignment |
| `05` | `control` | 0 | Closed-loop stage control: `01` disable (coast), `02` enable, `03` toggle, `04` read 3-byte state `[~EN_PB5, ctrl_en, bridge_PB9]` |
| `06` | `sys_param` | 0 | RAM parameters: `01 <id> <val>` write, `02 <id>` read, `03` apply (below) |
| `07` | `flash_param` | 0 | **Flash parameters (`0x0802_2C00` page): do not use** |
| `08` | `get` | 0 | Read 4-byte live telemetry channel `0x00..0x12` (full table below) |
| `0b` | `boot` | 1 | Enter `12 KiB` RS485 bootloader at `0x0000_0000` (sets RAM magic `0xFFFF8567` and resets) |
| `0c` | `protection` | 0 | `0b` read error+warning `u32` pair, `05` clear errors/warnings (no reply), `06`/`07`/`09` read individual latched words |
| `0e` | `rs485_addr` | 1 | `01` wake & latch `0x81 + DIR + 2*STEP` (no reply), `02` read latched address |
| `0f` | `version` | 0 | Read 12-byte version record: `fw[4]` (`1.9.7.81`), `cmd_sys[2]` (`1.3`), `prot[2]` (`1.3`), `flash_param[2]` (`2.75`), `logger[2]` (`1.0`) |
| `11` | `emergency_pin_mode` | 0 | `PB3` stall/fault pin mode: `01` stall homing endstop, `02` print protection, `03` filament-cutter stall (`0xe2`), `04` read `[mode, PB3_level]` |
| `12` | `dev_uuid` | 0 | `02` read 8-byte controller UUID (`01` factory write) |
| `13` | `err_detail_data` | 0 | Read latched fault snapshot (74-byte payload / 80-byte frame: fault mask, 8-byte UUID, encoder, `pos`/`spd`/`id`/`iq`, `Vbus`, die temp, `steps`) |
| `14` | `cut_detail_data` | 0 | Read latched filament-cutter / homing stall snapshot (74-byte payload / 80-byte frame) |
| `15` / `16` | `pos_data` / `spd_data` | 0 | `10`-sample control-loop ring buffer snapshot (`10 × 4 × float32` = 160-byte payload / 166-byte frame) |

### Complete `opcode 0x08` (`get`) Telemetry Channels (`00 08 <sub_id>`)

Every `00 08 <sub_id>` request returns a 10-byte frame (`f7 <addr> 07 <status> 08 <4-byte LE value> <crc>`):

| `sub_id` | Type | Unit | Signal | Notes (Live-Verified on `F008`) |
| --- | --- | --- | --- | --- |
| `0x00` | `uint32` | — | Reserved (`0`) | Always `0` |
| `0x01` | `float32` | `rad` | `pos_ref` | Position-loop target angle (wraps `[0, 2\pi)` in `singleturn_control_mode`) |
| `0x02` | `float32` | `rad/s` | `spd_ref` | Speed-loop target angular velocity |
| `0x03` | `float32` | `A` | `id_ref` | $d$-axis current target (`0 A` below `120 rad/s`; negative during field weakening, e.g. `-0.183 A` @ `138 rad/s`) |
| `0x04` | `float32` | `A` | `iq_ref` | $q$-axis torque-current target |
| `0x05` | `float32` | `rad` | `pos_fdb` | Mechanical shaft angle feedback (`[0, 2\pi)` per revolution) |
| `0x06` | `float32` | `rad/s` | `spd_fdb` | Mechanical shaft angular velocity feedback |
| `0x07` | `float32` | `A` | `id_fdb` | $d$-axis current feedback |
| `0x08` | `float32` | `A` | `iq_fdb` | $q$-axis torque-current feedback |
| `0x09` | `float32` | `A` | `ia_fdb` | Raw Phase A winding current (`ADC1_IN3` on `PA3`) |
| `0x0a` | `float32` | `A` | `ib_fdb` | Raw Phase B winding current (`ADC2_IN2` on `PA2`, sign-adjusted by `phase_order_invert`) |
| `0x0b` | `int32` | `steps` | `step_pulse_cnt` | Hardware `TIM3` `STEP` accumulator (`0..3199` at `16×` microstepping, wrapping every `3,200` steps / `1` rev) |
| `0x0c` | `uint32` | — | `ctrl_state` | Internal calibration / control state machine index (`0` in normal closed-loop operation) |
| `0x0d` | `uint32` | `0` / `1` | `en_pin_PB5` | Live `PB5` hardware `~ENABLE` input level (**active-LOW**: `0` = motor enabled, `1` = `M84` disabled) |
| `0x0e` | `uint32` | `0` / `1` | `zazen_active` | Idle gain-reduction state flag |
| `0x0f` | `int32` | `counts` | `encoder_raw_15b` | Raw single-turn 15-bit `MT6826S`/`MT6835` SPI angle (`0..32,767`) |
| `0x10` | `int32` | `counts` | `encoder_pos` | Offset-adjusted encoder count (`0..32,767` in single-turn mode; `8,192` counts per `10.000 mm` XY travel) |
| `0x11` | `float32` | `°C` | `mcu_temp` | `CH32V303` on-die temperature (`ADC1_IN16` calibrated against `0x1FFFF720`) |
| `0x12` | `float32` | `V` | `vbus` | Live `24 V` DC motor supply voltage at the backpack PCB (`ADC2_IN1` on `PA1`, `11.234×` divider; `~24.68 V` idle) |

### Gated `#n>` ASCII Debug Shell (`param 0xCC`)

When RS485 RX frames do **not** begin with `0xF7`, the firmware checks parameter
`0xCC` (`204`, `cmd_int_param_char_cmd_support`, default **`0`**). If set to `1`
in RAM, the controller parses space-delimited ASCII commands (`help`, `version`,
`get adc`, `get pos_fdb`, `get spd_fdb`, `get encoder_fdb`, `sys_param ...`,
`protection ...`) and replies with human-readable text (`#n>`). **Leave `0xCC = 0`
on the printer's multi-drop RS485 bus**: plain ASCII commands carry no target
address, so enabling `0xCC` on multiple motors causes bus collisions (and CFS or
tensioner traffic not starting with `0xF7` could be misinterpreted). Use `0xCC = 1`
only on a single isolated motor on a bench RS485 adapter.

## Replies and protection status

Every reply is `f7 <addr> <len> <status> <func> <payload...> <crc>`, where
`func` echoes the request. The **status byte** latches what happened:
`0x01` stall, `0x02` error, `0x04` warning. A faulted motor answers
`02 0c ...`, so a parser that expects `00 0c` misses every fault.

The protection reply (`00 0c 0b`) carries an error code and a warning code,
each a little-endian `uint32`, one bit per protection:

| Error bit | Meaning |
| --- | --- |
| 0 / 1 | encoder mutation / encoder read error |
| 2 / 3 / 4 | software peak / software continuous / hardware overcurrent |
| 5 | speed feedback continuously over limit |
| 6 / 7 | position feedback over limit / position command mutation |
| 8 | excessive position tracking error |
| 9-13 | start-up motor check: value abnormal, unstable, phase not connected, phase resistance mismatch, other |

| Warning bit | Meaning |
| --- | --- |
| 0 | communication error |
| 1 | motor power supply too low |
| 2 | MCU overheating |

`[hark_safety]` pauses or cancels only on an error code; warnings are
reported and the print carries on. A missing or invalid reply never trips.
A capture of the stock wake showed status 02 with error bit 8 set at power-on,
cleared by the wake. `MOTOR_FAULTS` decodes all three motors; `MOTOR_CLEAR_FAULTS
[BLOCK=1]` reads, clears and reads again (BLOCK=1 raises an error if an
error is still latched).

Protection limits stored in the controllers (stock values from
Jacob10383's map; all are in the configurable class, so they can be read with
opcode 06):

| Limit | ID | Stock |
| --- | --- | --- |
| continuous overcurrent | 0xb4 / 0xb5 | 4 A for 1 s (clear time 0xe3 = 0.5 s) |
| peak overcurrent | 0xb3 | 999 A (off) |
| overspeed | 0xb6 / 0xb7 | 314 rad/s for 0.1 s |
| tracking error | 0xbb / 0xbc | 0.3 rad for 0.01 s (K2 F021: 0.1 s) |
| minimum supply voltage | 0xbd | 20 V |
| controller MCU temperature | 0xbe | 115 C |

`MOTOR_TEMPS` reads the controller MCU temperatures; `temp_poll_interval`
polls them (off by default) and warns above `temp_warn` (100 C).

## Reply checks

With `reply_check: strict` (the default) `k2_motor_bus` only accepts a reply
whose CRC is right, which comes from the address it asked (any for a
broadcast) and, for a motor, which echoes the request's function byte.
Anything else is skipped and counted in `bus_errors` (get_status), so a late
CFS reply cannot be taken for a motor reply. Motor reads (protection status,
parameter read, get value, stall mode read) are sent once more if the first
gets no valid reply. CFS replies get the CRC and address checks only. `log`
counts problems but takes replies as before; `off` turns the checks off.
`MOTOR_BUS_SEND` stays raw unless given `CHECK=1`.

## Reading and writing parameters

```
read   00 06 02 <id>              -> 00 06 <value>
write  00 06 01 <id> <value>      -> 00 06 <value>  (echo)
end    00 06 03                   -> 00 06 01
```

Float parameters are 4-byte little-endian `float32`; integer parameters are
2-byte little-endian. A reply of `00 06 af` means the ID is not readable.

The wake reads 0x09 (electrical offset) and 0x19 (its error) from X and Y
and warns if either is at or below 0.15: the motor may never have been
calibrated (check from Jacob10383's firmware). These and 0x0a (phase order)
are factory calibration values: never write them.
Writes go to RAM only: a power cycle restores the factory values. `[k2_motor_bus]`
accepts optional `<axis>_<param>` RAM overrides (using the Creality / Jacob10383
parameter names, e.g. `x_protection_param_prt_track_err_time: 0.1`), which are
applied during wake via read-before-write, a batched `00 06 03` apply, and
read-back verification. Calibration IDs (`0x09`, `0x0a`, `0x19`) and FAL enables
(`0x5e`, `0x6e`) are blocked from writes; opcode `0x07` (flash) is never used.

`MOTOR_SYS_PARAM` provides stock-compatible RAM access (`NUM=1 DATA=1 ID=70
PARAMS=300 PARAMS_TYPE=float`, or `MOTOR=x PARAM=controller_pos_loop_pid_param_kp
DATA=2`) with automatic apply and read-back verification on writes.
`MOTOR_PARAM_STATUS` compares all configured overrides against live controller
RAM. On K2 Plus (`config/mainline_stage2_k2plus.cfg`), K2-OpenKlipper defaults to
matched symmetric CoreXY gains (`X Kp=250`, `Y Kp=250`, bumped to `300` during
stall homing), `0xbc=0.1` tracking-error time on `x/y/z/z1`, and `z`/`z1`
leadscrew gains `0x46=100`, `0x56=0.035`, `0x57=2.0`.

Raw read example, X position-loop gain (0x46 = 300.0):

```
MOTOR_BUS_SEND ADDR=129 PAYLOAD=00060246
MOTOR_BUS_SEND ADDR=129 PAYLOAD=000603
```

## Parameter map

Creality's own firmware logs every parameter name with its ID, and whether
its updater treats it as configurable. Only the configurable ones can be read
or written through opcode 06. The full map is in
`tools/motor/motor_param_map.json`; 0x09, 0x0a, 0x19 and 0xe3 come from
Jacob10383's `motor_map.json` (marked `source`). The useful ones, with stock K2 values:

| ID | Parameter | Stock |
| --- | --- | --- |
| 0x46 | position loop kp | 300 (K2 Plus `1.1.8.0`: X/Z/Z1 100; X bumped to 300 during homing) |
| 0x56 / 0x57 / 0x59 | speed loop kp / ki / kc | 0.028 / 6 / 0.5 (K2 Plus Z/Z1: 0.035 / 2.0) |
| 0x5e / 0x5f / 0x61 | speed loop FAL enable / a / zoom | 0 / 1 / 0.1 (**do not enable**) |
| 0x66 / 0x67 / 0x69 | current loop kp / ki / kc | 2.5 / 200 / 0.5 |
| 0x6e | current loop FAL enable | 0 |
| 0x74, 0x76-0x79 | LESO observer b0k, z3k, wp, ws, wd | 1, 0, 4000, 4000, 400 |
| 0x42 / 0x43 | feedforward id/iq, ud/uq | 1 / 1 (on) |
| 0x7a / 0x7b / 0x7f | field weakening enable / I max / base speed | 1 / 5.5 / 120 |
| 0x80 / 0x82 | current filter enable / cutoff | 0 / 6000 |
| 0x0c-0x0e | stall mode / current / position error | 2 / 0.7 / 0.012 |
| 0xbb / 0xbc | tracking-error trip / time | 0.3 rad / 0.1 s |
| 0xd9-0xdf | "zazen" idle mode (reduced gains after 1 s still) | on |

**Locked (not readable or writable through opcode 06):** the three speed-loop
notch filters (0x92-0x9d), the torque-ripple compensator (0x9e-0xa7), the
second-order output filters (0x83-0x8c) and the position loop ki/kd. No K2
model enables them in Creality's configs either.

## Telemetry, Multi-Drop DMA Safety & Closed-Loop Autotuning

### `0x15` / `0x16` Control-Loop Ring Snapshots & Stock `100`-Byte RX DMA Hazard

`PAYLOAD=0015 READ_LEN=400` and `PAYLOAD=0016 READ_LEN=400` return 10 consecutive
control-loop records (`7,142.857 Hz` = `140.0 µs`/sample, `1.26 ms` window) of
4 little-endian `float32` values (`167`-byte total wire frame: `f7 <addr> a4 <status> <15|16> 0a <160B> <crc>`):

- **`0x15` (`pos_data`, radians, wrapping `[0, 2\pi)` in `singleturn_control_mode`):**
  `[raw_step_rad, td_pos_ref_rad, pos_fdb_rad, internal_err_rad]` (`col0` = raw
  `TIM3` step angle, `col1` = `fhan` tracking-differentiator smoothed reference,
  `col2` = `MT6826S` shaft feedback, `col3` = internal loop residual; wrap
  differences into `[-\pi, +\pi)` before computing tracking error).
- **`0x16` (`spd_data`):** `[spd_ref_rad_s, spd_fdb_rad_s, td_spd_rad_s, iq_cmd_a]`.

**Multi-drop RS485 `DMA1_Channel3` RX overflow warning (`mot*_C30-mot2_002_081`):**
Disassembly of `mot2_002_081` (`0x4b42`, `0xbe64`, `0xd5c2`) shows `USART3_RX` uses
a **non-circular `100`-byte DMA buffer** (`CNTR = 100`) and polls `USART_FLAG_IDLE`
in the background `main()` loop rather than an ISR. Whenever one motor transmits a
`167`-byte `0x15`/`0x16` reply on shared `/dev/ttyS5`, every listening peer motor
overflows its `100`-byte RX DMA buffer (`CNTR -> 0`, `USART_FLAG_ORE = 1`). Sending
another TX frame before peer main loops observe bus-idle and reset `DMA1_Channel3`
causes dropped commands and can wedge peer `USART3` receivers until a `24 V` power
cycle. `k2busd` therefore enforces two hardware guardrails:

1. Rejects any motor/broadcast TX frame exceeding `100` wire bytes (`payload > 96 B`)
   as well as `0xCC` (`char_cmd_support`) writes on the shared bus.
2. Holds the bus idle for `6 ms` after any `>= 100`-byte motor reply before
   transmitting the next request.

Note also that stock `mot2_002_081` polls hardware `PB5` (`~EN`) and `zazen` in the
same cooperative `main()` loop as `DMA1_Channel3`, so a wedged `main()` loop on stock
firmware leaves the `28.571 kHz` FOC ISR energizing the windings even after `M84`
de-asserts `PB5`. Pure-Rust `k2foc-fw` eliminates both hazards by running
`DMA1_Channel3` in `256`-byte hardware circular mode and enforcing `PB5` (`~EN`)
power-stage cutoff directly inside the `28.571 kHz` (`35 µs`) `TIM1_UP` ISR.

`tools/motor/run_motor_tests.py` and `analyze_motor_tests.py` remain available for
bench diagnostic `0x15`/`0x16` captures, while production runtime telemetry and
autotuning use strictly `10`-byte `opcode 0x08` (`get`) frames (`0%` DMA overflow
risk on `/dev/ttyS5` and compatible with `nozzle_mcu`'s `64`-byte `transparent_send`
extruder bridge).

### `opcode 0x17` (`FOC_TRACE_ARM` / `FOC_TRACE_READ`) DMA-Safe `512`-Sample SRAM Burst Capture (`k2foc-fw`)

On motors running `k2foc-fw`, `opcode 0x17` (`FUNC_TRACE_RING`) captures `512`
`8`-byte `TraceSample8` records (`(pos_err_0p01_mrad_i16, iq_mA_i16,
leso_z3_0p1_rad_s2_i16, v_util_u8, flags_u8)`) in SRAM during motion with zero RS485
traffic, then streams them out post-`M400` in **`6`-sample (`58`-byte wire)** chunks
that stay strictly below both the `100`-byte `/dev/ttyS5` peer DMA buffer and
`nozzle_mcu`'s `64`-byte `transparent_send` bridge:

- **`FOC_TRACE_ARM [MOTOR=xy|x|y|z|z1|e|all] [DECIM=1..32] [TRIGGER=1|0]`:** Arms
  the `512`-sample capture (`00 17 02 <decim> <trigger>`; `140 µs .. 4.48 ms` per
  sample = `71.7 ms .. 2.29 s` window).
- **`FOC_TRACE_READ [MOTOR=x] [SAMPLES=1..512] [OUT=foc_trace_x.json]`:** Queries
  `00 17 01` status and streams `00 17 03 <idx_lo> <idx_hi> 06` chunks, reporting
  `rms_err_um`, `max_abs_err_um`, `peak_iq_a`, `peak_leso_z3_rad_s2`,
  `peak_v_util_pct`, `fwc_samples`, and `zazen_samples` (updating
  `k2_motor_bus.trace_summary` and optionally writing full JSON under `/tmp/`).

### `MOTOR_TELEMETRY`, `FOC_SERVO_AUTOTUNE` & `Synced PA` Delay Alignment

- **`MOTOR_TELEMETRY [MOTOR=all|x|y|z|z1|e]`:** Reads typed `opcode 0x08` channels
  (`vbus`, `pos_ref`/`pos_fdb`, `spd_ref`/`spd_fdb`, `id`/`iq`, `step_cnt`,
  `enc_raw`, `zazen`, `en_pin`, `mcu_temp`) together with winding `R`/`L`/`Ke`
  (`0x29..0x2b`), computes live `24 V` 2-phase $d$-$q$ voltage-ellipse demand and
  utilization (`k2busd::proto::compute_voltage_ellipse_margin`), and exposes them
  under `k2_motor_bus.telemetry`.
- **`FOC_SERVO_AUTOTUNE` & `FOC_SERVO_STATUS`:** Performs RAM-only closed-loop
  CoreXY (`0x81` / `0x82`) gain & phase matching using symmetric 3-point timestamped
  `10`-byte `0x08` tracking brackets (`pos_ref(t1) -> pos_fdb(t2) -> pos_ref(t3)`)
  paired with `1600 Hz` `[lis2dw_k2]` nozzle accelerometer sweeps (scoring cross-axis
  CoreXY leakage and rejecting `>120 Hz` servo hum spikes, `Vbus < 20.5 V` sag,
  `LESO` observer bandwidths above the gantry resonance ceiling, or any latched
  protection fault with automatic RAII RAM rollback). After selecting symmetric
  CoreXY gains, it runs a mandatory idle `zazen` (`0x0e = 1`) stability soak
  (`SOAK_S=300` default) and aligns `[extruder]` `Synced PA` `time_offset`
  (`SET_PRESSURE_ADVANCE TIME_OFFSET=...`) to the closed-loop servo group-delay
  differential $\Delta\tau_{\text{servo}} = \tau_{\text{servo},E} - \tau_{\text{servo},XY}$
  (`~+1.7 ms` for `E Kp=150` vs. `XY Kp=300`) before optional `SAVE=1` /
  `WRITE_OVERRIDES=1` persistence.

## Measured baseline (stock vs. symmetric CoreXY `Kp`, K2 & K2 Plus)

| Test | Configuration | Tracking error RMS / max | Notes |
| --- | --- | --- | --- |
| 200 mm/s, 5000 mm/s² (`F021`) | Stock `Kp=300` | 6–7 / 8 µm | `550–750 mm/s²` `>35 Hz` |
| 300 mm/s, 20000 mm/s² (`F021`) | Stock `Kp=300` | 8–10 / 11 µm | `1150–1400 mm/s²` `>35 Hz` |
| 250 mm/s, 10000 mm/s² (`F008` K2 Plus) | Stock asymmetric (`X Kp=100`, `Y Kp=300`) | **X: 7.76 / 19.49 µm** vs. **Y: 2.70 / 6.17 µm** | `2.9×` CoreXY A/B dynamic stiffness mismatch |
| 250 mm/s, 10000 mm/s² (`F008` K2 Plus) | Matched symmetric (`X Kp=300`, `Y Kp=300`) | **X: 2.36 µm RMS** vs. **Y: 2.70 µm RMS** | **`3.3×` X error reduction** (`0.34 µm` A/B parity) |

The micrometre figures use the live-verified **20-tooth GT2 (`40.000 mm/rev`)**
XY pulley pitch (`800` `16×` microsteps and `8,192` `15-bit` encoder counts per
`10.000 mm` move; `singleturn_control_mode = 1` wraps angles, steps, and encoder
counts modulo `1` full revolution = `40.000 mm`).

The controllers track to about a hundredth of a millimetre, because the
feedforward cancels the usual lag. Wall quality on the K2 is limited by frame
resonance (35-46 Hz) and acceleration, not by motor tuning: tune input shaping
and wall acceleration first.

## The FAL incident (read before experimenting)

Setting speed-loop FAL (0x5e) to 1 on X and Y worked in motion: tracking
improved slightly and vibration was unchanged. Some minutes later, with the
motors idle, both controllers stopped answering on the bus. Homing then failed
and the head moved erratically. A Klipper restart could not wake them; a full
power cycle did, with factory values restored. The likely cause is FAL
combined with the idle "zazen" gain reduction.

Rules for any motor experiment:

- read back every write
- idle-test for at least 5 minutes with periodic reads before walking away
- restore the stock value before leaving the printer idle or starting a print
- never use opcode 07 (flash)
- never write the calibration values (0x09, 0x0a, 0x19)

## Firmware updates (`k2foc-fw` & `k2-flash-fleet`)

K2OS bundles pure-Rust `#![no_std]` `k2foc-fw` images (`/opt/k2-openklipper/firmware/k2foc/k2foc-023-axis.bin` and `k2foc-022-extruder.bin`) live-verified across all 5 K2 Plus axes (`X`, `Y`, `Z`, `Z1`, `E`). Use `/usr/bin/k2-flash-fleet --status` / `--execute --only foc` (or `k2busd dfu flash-023` / `flash-022`) to audit, update, or roll back to archived stock `mot*_C30-*.bin` images safely at any time (see [MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md)).
