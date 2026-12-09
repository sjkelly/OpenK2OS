# K2 OpenKlipper

**Open-source mainline Klipper for the Creality K2: strain-gauge probe, CFS
multi-filament box, closed-loop motors and touchscreen, without Creality's
closed control stack.**

The Creality K2 normally runs a closed fork of Klipper: the nozzle probe
(`prtouch_v3`), the CFS box driver, the closed-loop X/Y/E motor control and the
screen are compiled binaries, and Creality's `master-server` drives the
printer. This project replaces all of that with **upstream Klipper plus open
Python modules**, so the K2 can be driven, tuned and extended like any other
Klipper printer: Mainsail, Moonraker, your own macros, OrcaSlicer, Klipper
input shaping and pressure advance.

It runs natively on the printer's own board as a declarative Nix-built ARMv7
SquashFS OS (`k2os`) with a mainline Linux 6.18 LTS kernel flashed into the
inactive A/B eMMC slot, preserving the other A/B slot untouched for automatic
`boot_safe` fallback.

**Build & deploy: [Nix A/B OS Deployment Guide](docs/NIX-DEPLOY.md)**.

<p>
<img src="docs/img/photos/k2-screen-klipper-theme.jpg" alt="K2 printing on K2 OpenKlipper, touchscreen in the default Klipper theme" width="49%">
<img src="docs/img/screen/klipper-cfs.png" alt="Touchscreen CFS page: four slots with material, temperature and pressure advance" width="49%">
</p>

> **Status: alpha (v0.4.2-alpha.1).** It is in daily use on one K2 (F021,
> K2 / K2 Combo) and has completed full prints, CFS loads and multi-slot jobs.
> It is still experimental printer firmware: supervise prints, keep the
> rollback path, and read [Project status](docs/PROJECT-STATUS.md) first.

![Mainsail Hark K2 edition: control centre and CFS panel](docs/img/mainsail-dashboard.png)

## What works

| Area | Open implementation |
| --- | --- |
| Klipper host | Upstream Klipper (pinned commit in `K2-BUILD-MANIFEST`) |
| Z probe | Open re-implementation of the K2 nozzle strain gauge (PRTouch): precise Z home, adaptive mesh, contamination guard |
| Z reference | PA15 optical bottom switch, used at every print start ([start sequence](docs/START-SEQUENCE.md)) |
| X/Y/E motors | Closed-loop motor bus: wake-up, stall homing, parameter read/write, telemetry ([motor controller](docs/MOTOR-CONTROLLER.md)) |
| CFS | Load, purge, unload, tool changes, steady feed, take-up tension, per-slot filament records, error retry ([CFS protocol](docs/CFS-PROTOCOL.md)) |
| Pressure advance | **Measured with the nozzle strain gauge**: `PA_CAL_RUN SLOT=x` picks PA per CFS slot ([PA calibration](docs/PA-CALIBRATION.md)) |
| Input shaping | Head accelerometer (LIS2DW on the nozzle board) via `[lis2dw_k2]`, standard `SHAPER_CALIBRATE` |
| Touchscreen | HelixScreen on `/dev/fb0` (`270°` landscape, PWM5 backlight dimming & sleep, Wi-Fi management) ([screen and camera](docs/SCREEN-AND-CAMERA.md)) |
| Camera | Chamber camera via native Rust V4L2 H.264-to-WebRTC (WHEP) daemon (`k2cam`) + nozzle camera optical calibration (`k2vision`) |
| Klipper extras | Ideas from Kalico as add-on modules: `RELOAD_GCODE_MACROS`, `PID_PROFILE` per CFS slot material, `BED_MESH_CHECK` |
| Print safety | `[hark_safety]`: pauses on a dead hotend or part fan, cancels on an X/Y motor fault, pauses on an extruder fault (clog or jam) |
| Runout refill | When a reel runs out, another CFS slot with the same material and colour takes over and the print carries on, like stock. With no match it pauses, and `RESUME` loads and purges the new spool before carrying on. A warning names the next slot as soon as the reel's end passes the CFS |
| Chamber fan | The exhaust fan vents the chamber above 35C while printing, like stock; the slicer's chamber target (M141/M191) raises it |
| Updates | Tested releases from GitHub: an Update button in Mainsail and on the touchscreen; your settings live in `printer-overrides.cfg` and are kept |
| AI failure detection | Optional, on the host PC: Obico model every 10 s plus a local vision model (Qwen3-VL) as a second opinion ([ai-detect](tools/ai-detect/)) |
| Web UI | [Mainsail Hark K2 edition](https://github.com/grant0013/mainsail) (CFS panel, control centre, appearance presets) on port 4409, Moonraker on 7126 |

## What is different from stock

- **One heat cycle before probing.** Load and purge at print temperature over
  the chute, cool-wipe once, measure Z with a clean nozzle, scrape on the bed
  strip, then mesh. That is about 5 minutes faster than stock and causes less
  ooze.
- **Pressure advance from real nozzle pressure.** The strain gauge measures
  the pressure response to flow steps; the result is stored per CFS slot.
  Creality only offers camera-based flow calibration, and only on the K2 Plus.
- **Everything is visible and editable** in Mainsail: macros, CFS slot data,
  motor parameters.

## Supported hardware

| Model | Status |
| --- | --- |
| K2 / K2 Combo (F021) | Developed and tested here |
| K2 without a CFS (rear spool) | Supported: found automatically at each start ([details](docs/INSTALL.md#printers-without-a-cfs)); tested on our K2 with the CFS unplugged |
| K2 Pro (F012) | Same motor tuning and boards as the K2 in Creality's config; untested |
| K2 Plus (F008) | Supported: tested on a real K2 Plus without a CFS from 31 Oct 2026 (homing, Z tilt, probing, chamber heater, full prints, touchscreen). [docs/K2-PLUS-BETA.md](docs/K2-PLUS-BETA.md) is the step-by-step first run; a K2 Plus with a CFS is still untested |

Earlier snapshots described the test machine as a K2 Plus; it is an F021 K2.

## Build, USB install, SSH deploy, and A/B rollback

**Installation guide: [docs/INSTALL.md](docs/INSTALL.md)** — install straight from a USB stick on stock Creality OS (no SSH required, includes HelixScreen out of the box), or flash/upgrade over SSH via [docs/NIX-DEPLOY.md](docs/NIX-DEPLOY.md):

```sh
nix build '.?submodules=1#usb-ota-img'                               # Creality USB-stick swupdate .img (default package)
nix flake check '.?submodules=1'                                     # host Rust + Python + shellcheck tests
nix run '.?submodules=1#qemu-test'                                   # 15-check QEMU ARMv7 OS integration suite
K2_PASSWORD='<pw>' nix run '.?submodules=1#deploy-os' -- --host <ip> # flash inactive A/B slot & verify trial boot
K2_PASSWORD='<pw>' nix run '.?submodules=1#deploy-os' -- --host <ip> --persist-only
```

`deploy-os` never overwrites the currently running slot and keeps the proven slot as U-Boot `boot_safe`. Never flash or reboot while a job is printing or paused.
See [docs/HARDWARE-AND-OS.md](docs/HARDWARE-AND-OS.md) for the hardware and OS architecture and [CONTRIBUTING.md](CONTRIBUTING.md) before testing on your own printer.

## Warnings learned the hard way

- **Do not enable the motor speed-loop "FAL" parameter (ID 0x5e).** It worked
  in motion, but left idle it locked both X/Y motor controllers off the bus
  until a full power cycle. See [motor controller](docs/MOTOR-CONTROLLER.md).
- **The CFS feed must be armed for any sustained extrusion.** Without it the
  extruder drags filament off the spool against the take-up tension and slips.
- **Never write motor flash parameters** (opcode 07). Everything here writes
  RAM only, so a power cycle always restores factory values.
- **The board MCUs still run Creality's firmware** (Klipper warns about
  deprecated features). It carries the K2-specific commands this stack depends
  on, so do not flash stock Klipper MCU firmware.

## OrcaSlicer

Use:

```gcode
START_PRINT EXTRUDER_TEMP=[nozzle_temperature_initial_layer] BED_TEMP=[bed_temperature_initial_layer_single] TOOL=[initial_no_support_extruder]
```

Replace Creality's legacy **Change filament G-code** with:

```gcode
G90
G1 Z{max(z_after_toolchange, 0.6)} F600
```

The full explanation is in `config/ORCA-K2-PROFILE.cfg`.

## Repository layout

- `k2-extras/` & `patches/klipper/` - K2/K2 Plus modules overlaid onto pinned upstream `upstream/klipper`:
  `prtouch_mainline.py` + `prtouch_open/` (strain-gauge probe), `k2_cfs.py` +
  `hark_cfs_slots.py` (CFS and slot records), `k2_motor_bus.py` (closed-loop
  motors), `k2_z_align.py` (bottom reference), `lis2dw_k2.py` (head
  accelerometer), `pa_pressure_log.py` + `pa_analysis.py` (PA calibration),
  `k2_nozzle_cam.py` (nozzle-camera optical calibration)
- `k2busd/`, `k2cam/`, `k2pa/`, `k2vision/` - unified Rust workspace compiled into static ARMv7 musl binaries
- `kernel/` & `patches/kernel/` - mainline Linux `6.18.64-k2plus` device tree, Kconfig fragment, patches, and `bootimg` builder
- `os/` & `nix/` - declarative Nix/BusyBox/`s6-svscan` ARMv7 SquashFS OS, A/B `deploy-os` flasher, and `check-printer` auditor
- `config/` - working K2 and generated K2 Plus Klipper configurations and macros
- `tools/` - bundle assembler (`assemble.py`), K2 Plus config generator, PA/flow/motor analysis tools, Orca profile generators, and `ai-detect/` print-failure watcher
- `docs/` - protocol and design notes:
  [Nix build & deploy](docs/NIX-DEPLOY.md),
  [hardware & OS](docs/HARDWARE-AND-OS.md),
  [CFS](docs/CFS-PROTOCOL.md), [PRTouch](docs/PRTOUCH.md),
  [motor controller](docs/MOTOR-CONTROLLER.md),
  [PA calibration](docs/PA-CALIBRATION.md),
  [nozzle-cam vision](docs/NOZZLE-CAM-VISION.md),
  [start sequence](docs/START-SEQUENCE.md),
  [screen and camera](docs/SCREEN-AND-CAMERA.md),
  [project status](docs/PROJECT-STATUS.md)

## Help wanted

- Testing on K2 Pro (F012) and K2 Plus (F008), and on other firmware revisions
- Motor controller parameters: the notch filters and ripple compensator are
  locked in the motor firmware; any safe way to reach them
- CFS electrical interface and multi-box setups
- Long-print, power-loss and runout recovery testing

Use the issue templates and include exact versions, logs and the phase being
tested. Do not publish credentials, serial numbers, Wi-Fi details or other
private data.

## Legal and what is not in this repository

No Creality code is included or redistributed: no `.so` wrappers, no
firmware images, no decompiled code and no Creality scripts (the installer
edits the printer's own files in place, after backing them up). Protocol
knowledge comes from observing the printer and its traffic, studying how
Creality's software on the printer behaves, Creality's published
configuration and GPL sources, and interoperability testing, as UK law
(CDPA 1988 s.50B and s.50BA) allows for interoperability. The Klipper-derived code is GNU GPLv3 (see
`COPYING`); bundled third-party components keep their own licences (see
`THIRD_PARTY.md`).

Not affiliated with or endorsed by Creality. Modifying printer software may
void Creality's warranty and can damage hardware. You use this at your own
risk.

## Credits

Built by [Hark Tech](https://harktech.co.uk) (Grant Harkness), a UK 3D
printing and electronics repair workshop, on top of Klipper (Kevin O'Connor
and contributors), Moonraker and Mainsail.

With thanks to:

- [Jacob10383](https://github.com/Jacob10383/k2-plus-custom-firmware) (K2
  Plus custom firmware, GPLv3): motor reply decoding and fault handling,
  PRTouch tap selection and probe safety, and CFS status codes, runout purge
  and path tracking are adapted from his code. Each file that uses it says so.
- Dmitry Butyugin (Klipper): `pa_tester`, the load-cell pressure advance
  calibration behind `PA_CAL_STATIC`.
- CNC Kitchen (Stefan Hermann): the PATuner method behind `PA_CAL_RUN`.

*Keywords: Creality K2, K2 Combo, K2 Pro, K2 Plus, mainline Klipper, open
source firmware, root, PRTouch, strain gauge probe, CFS, Creality Filament
System, multi-material, closed-loop servo, pressure advance calibration, input
shaper, Mainsail, Moonraker, OrcaSlicer.*
