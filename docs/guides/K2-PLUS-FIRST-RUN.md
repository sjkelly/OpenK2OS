# K2 Plus (`F008`): First-Run Verification Checklist

K2-OpenKlipper is live-verified end-to-end on the **Creality K2 Plus (`F008`, board `CR0CN240319C13`, `structure_version=0`)**: mainline Linux `6.18.64`, `13.25 MiB` Zero-Python SquashFS OS, homing, dual-Z tilt, load-cell probing, chamber PTC heating, belt tensioning, dual cameras, 10-MCU open-source Rust firmware, and multi-hour prints.

Use this checklist on a newly converted K2 Plus to verify every subsystem individually before running an unattended print so any mechanical tolerance or unit-to-unit variation shows up early. Go step by step, stay next to the printer, and keep the power switch within reach.

Rolling back to your untouched stock Creality OS slot is available at any time (see [INSTALL.md](INSTALL.md#rolling-back-to-stock-creality-os)).

---

## K2 (`F021`) vs. K2 Plus (`F008`) Hardware Differences

| Subsystem | K2 (`F021`) | K2 Plus (`F008`) |
| :--- | :--- | :--- |
| Travel | X `262`, Y `296.5`, Z `270` | X `352.5`, Y `-6.2..400`, Z `360` |
| Z motors | Single motor, geared `64:20`, TMC2208 | Two closed-loop FOC servos (`Z` left, `Z1` right) on RS-485, direct `8 mm` leadscrews |
| RS-485 motor bus | X `0x81`, Y `0x82`, E `0x81` | Adds Z `0x83`, Z1 `0x84`, belt tensioners `0x21`/`0x22`, side RFID `0x11`; E via `nozzle_mcu` |
| Bed levelling | Single bottom optical switch (`PA15`) | Two bottom optical switches (`PA15`, `PA8`) + `Z_TILT_ADJUST` |
| Bed heater | Custom thermistor, half power | EPCOS 100K, full AC SSR power, max `135 °C` (`START_PRINT` clamp `120 °C`) |
| Fans | Hotend `PB7`, aux `PB4`, exhaust `PB1+PB3` | Hotend `PB7+PB1`, aux `PB4+PB3`, exhaust `PA0`, chamber PTC `PB14` (`25 kHz` PWM) |
| Mesh | `7×7` over `255 mm` | `9×9` over `345 mm` |
| Chute, brush, cutter | K2 positions | Stock K2 Plus `box.cfg` positions |

The K2 Plus configuration ([`config/mainline_stage2_k2plus.cfg`](../../config/mainline_stage2_k2plus.cfg)) is generated deterministically from [`config/mainline_stage2.cfg`](../../config/mainline_stage2.cfg) by [`tools/k2plus/make_k2plus_cfg.py`](../../tools/k2plus/make_k2plus_cfg.py).

## Unit-Specific Calibration Notes

- **Bottom switch height** defaults to `position_endstop: 349.5` (conservative so a unit with tighter clearance stops short rather than over-travelling; commissioned `CR0CN240319C13` units typically measure `~350.1–351.2`). Step 6 measures and saves your printer's exact value.
- **Rear cleaning strip scrub** (`NOZZLE_CLEAR`) uses stock K2 Plus coordinates (`X185–205`, `Y355.5`). Step 7 visually confirms alignment on your printer before your first print.
- **Supported boards:** `CR0CN240110C10`, `CR0CN240319C13`, and `CR0CN240319C14` with `structure_version=0` (`F008_CR0CN240319C13`). Physical 4-slot CFS operation is verified on K2 (`F021`); community testing of multi-box CFS on K2 Plus is welcome.

---

## Before You Start

1. Confirm stock Creality firmware `1.1.7.0` or `1.1.8.0` (**Settings > About**). Update first if older.
2. Empty bed, clear purge chute area, and filament unloaded.

## Step 1: Install K2-OpenKlipper OS

Install via a FAT32/exFAT USB stick (`22.65 MiB` `.img` built with `nix build '.?submodules=1#usb-ota-img'`) **or** over SSH (`deploy-os`); see [INSTALL.md](INSTALL.md).

After reboot (~10–15 s), open Hark Mainsail at `http://<PRINTER-IP>/` (also `:4409`).

## Step 2: Check Buses, Motors & Endstops (No Motion)

In the Mainsail console, run:

```gcode
MOTOR_FAULTS
MOTOR_E_ADDR
KZ_ALIGN_STATUS
```

- `MOTOR_FAULTS` should list `X`, `Y`, `Z`, `Z1`, and `E` with no errors.
- `KZ_ALIGN_STATUS` should show `PA15` and `PA8` as `TRIGGERED` when the bed is all the way down, and `open` once raised.

## Step 3: Heaters and Fans (No Motion)

```gcode
M140 S50
M104 S150
```

Verify both temperatures rise steadily in Mainsail, then cool down with `M104 S0` and `M140 S0`. Check fans with `M106 S128` (part fan) and `M107` (or `FAN_CHECK FAN=all SPIN=1`). Hotend fans start automatically above `50 °C`.

## Step 4: Home X and Y

Keep a hand near the power switch and home one axis at a time:

```gcode
G28 Y
G28 X
```

`Y` should move to the front and `X` to the right, each stopping cleanly on closed-loop stall detection without banging.

## Step 5: Chute, Brush & Cutter Position Check (Slow X/Y Only)

```gcode
CHUTE_POSITION_CHECK
```

The toolhead visits each chute, brush, and cutter stop at `20 mm/s` and pauses `3 s` at each (no extrusion, wipe, or cut). Confirm the nozzle sits cleanly over the chute and centered on the silicone brush.

## Step 6: Z Axis, Dual-Z Tilt & Bottom Switches

Ensure the bed is empty, then run:

```gcode
G28
Z_TILT_ADJUST
G28 Z
```

`G28` lowers the bed `5 mm`, homes X and Y, then taps the nozzle at bed center. `Z_TILT_ADJUST` probes left and right and levels the two Z leadscrews.

Next, measure your unit's exact bottom optical switch height:

```gcode
KZ_ALIGN_MEASURE CONFIRM=1
```

If the suggested `position_endstop` differs from `349.5`, save it in **`printer-overrides.cfg`** (Mainsail > **Machine**) and restart:

```ini
[k2_z_align]
position_endstop: 351.20
```

*(Even a `0.6 mm` underestimate can cause `No trigger on probe after full movement` during precision probing.)*

Verify the full cold-start homing sequence:

```gcode
KZ_ALIGN_BOTTOM CONFIRM=1
G28
Z_TILT_ADJUST
```

## Step 7: Rear Cleaning Strip Alignment

After `G28`, visually inspect both ends of the rear strip from close to bed height:

```gcode
G90
G1 Z2 F600
G1 X185 Y355.5 F3000
G1 X205 Y355.5 F3000
G1 Z10 F600
```

If the nozzle does not sit cleanly over the strip across `X185..X205`, disable strip scrubbing in `printer-overrides.cfg` until adjusted:

```ini
[gcode_macro START_PRINT]
variable_scrub_strip: False
```

## Step 8: Bed Mesh, Input Shaper & First Print

```gcode
BED_MESH_CALIBRATE
INPUTSHAPER
SAVE_CONFIG
```

Inspect the height map in Mainsail (and if needed, tram the bed with `SCREWS_TILT_CALCULATE`). Import [`orca/Creality K2 Plus OpenKlipper.json`](../../orca/Creality%20K2%20Plus%20OpenKlipper.json) in OrcaSlicer (see [INSTALL.md](INSTALL.md#set-up-orcaslicer)) and run a small PLA test print from the rear spool.

Watch the first layer closely. K2 Plus applies Creality's quadratic thermal nozzle-growth compensation (`~0.050 mm` closer at `220 °C`); if further fine-tuning is needed, add to `printer-overrides.cfg`:

```ini
[gcode_macro START_PRINT]
variable_z_offset: -0.02
```
*(negative = closer to the bed; positive = further away).*

## Step 9: PTC Chamber Heater

The PTC chamber heater enforces stock safety limits: it only heats for targets above `40 °C` (`M141`/`M191`, Mainsail, `CHAMBER_HEAT TARGET=`, or `k2screen`; PLA's `35 °C` never heats), caps at `60 °C`, never runs while the bed is actively ramping up, starts at half power for the first minute, and shuts off immediately (`!! Chamber heater off`) if its fan tach drops to `0` for `15 s`, chamber temp runs `10 °C` over target, or a stuck-cold thermistor fails the `heating_gain` watchdog.

To test with the door shut and printer idle:

```gcode
CHAMBER_HEAT TARGET=45
CHAMBER_STATUS
```

Confirm `ptc_fan` spins (`fan tach > 0`) and chamber temperature climbs steadily, then run `CHAMBER_HEAT TARGET=0`. To disable the chamber heater completely, add `[hark_chamber] enable: False` to `printer-overrides.cfg`.

## Step 10: Motorized Belt Tensioners

Check current belt tension over RS-485:

```gcode
BELT_TENSION_STATUS
```

Each belt (`0x21` X / `0x22` Y) reports tension in newtons (`ok` within `±15%` of `140 N`), slider position, and firmware version. If a belt is out of range, supervise:

```gcode
BELT_TENSION CONFIRM=1
```

This homes X/Y, parks safely, releases only X/Y motors (keeping Z energized so the bed cannot drop), tightens each belt toward `140 N`, exercises the gantry `200 mm` to settle the belts, tightens again, and reports. Use `AXES=X` or `AXES=Y` for a single axis, or `TARGET=<N>` to override `140 N`.

## Step 11 (Optional): Upgrade All 10 MCUs to Open-Source Rust (`k2-flash-fleet`)

Once you've verified baseline motion and heaters, you can flash the bundled 10-MCU open-source Rust firmware suite (`k2mcu-fw`, `k2foc-fw`, `k2belt-fw`, `k2rfid-fw`) over SSH while idle and cold (`< 48 °C`):

```sh
k2-flash-fleet --status
k2-flash-fleet --execute --only stale
```

This unlocks `1.25 Mbps` host UARTs and RS-485 (`712 fps`), ultrasonic `25 kHz` fan PWM + `SET_FAN_RPM`, on-MCU `McuThermalGuard`, `6 MHz HSE` (`-12.7 °C`) FOC standby, `40 Hz` belt sensing, and `0x15` NDEF/OpenPrintTag RFID. See [../firmware/MCU-STEPGEN-HARDWARE.md](../firmware/MCU-STEPGEN-HARDWARE.md) and [../firmware/MOTOR-FOC-COMMISSIONING.md](../firmware/MOTOR-FOC-COMMISSIONING.md) for deep technical details and rollback procedures.

---

## Between Prints & Power Saving

- **Warm start (`SMART_HOME_Z`):** After a normal print completion or cancel where Z motors stayed energized, the next print skips `KZ_ALIGN_BOTTOM` and uses `SMART_HOME_Z` (`Z_TILT_APPLY_SAVED` + single load-cell tap in `~9.8–15.0 s`). A restart, `M84`, `POWER_SAVE`, or idle timeout triggers a full cold home.
- **Idle power saving:** By default, the chamber LED turns off after `300 s`, `k2screen` dims at `120 s` and blanks backlight + Allwinner `TCON0`/display clocks at `300 s`, `k2cam` unbinds USB0 `10 s` after the last viewer leaves, and after `600 s` idle (`[idle_timeout]` or immediate `POWER_SAVE`) all heaters/fans/nozzle-cam/motors shut down, the T113-i drops to `288 MHz @ 0.90 V`, `wlan0` enables 802.11 power save, RS-485 demotes to `230.4 kbps`, and all 5 FOC servos drop into `6 MHz HSE` standby (`-12.7 °C` cooler). Customize in `printer-overrides.cfg`:
  ```ini
  [gcode_macro _LIGHT_IDLE]
  variable_off_after: 300

  [idle_timeout]
  timeout: 600
  ```
- **Updates:** Future OS updates flash atomically to the inactive A/B slot via `nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP>` (or USB `.img`). Your `printer-overrides.cfg` on `/mnt/UDISK` is always preserved.
