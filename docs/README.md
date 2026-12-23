# K2-OpenKlipper Documentation

K2-OpenKlipper replaces Creality's closed appliance stack on the **K2 (`F021`)**, **K2 Pro (`F012`)**, and **K2 Plus (`F008`)** with a declarative **Zero-Python Pure-Rust SquashFS OS (`k2os`, `~13.2 MiB`)** and **mainline Linux `6.18.64-k2plus` LTS kernel**, driven by a single fat-LTO static ARMv7 NEON musl multi-call binary (`k2bin` / unified `k2host`).

## Installation, OS & Deployment
- [INSTALL.md](INSTALL.md) — End-user installation (2-minute USB stick `.img` or SSH `deploy-os`), OrcaSlicer setup, `CFS_TOOL_MAP`, and instant A/B rollback to stock Creality OS
- [NIX-DEPLOY.md](NIX-DEPLOY.md) — Declarative Nix build, 17-crate pure-Rust workspace (`k2bin` / `k2host` incl. `k2screen`, plus `k2foc-core`/`k2foc-fw` and `k2mcu-core`/`k2mcu-fw`), 16-check ARMv7 QEMU integration suite, and atomic A/B flashing
- [HARDWARE-AND-OS.md](HARDWARE-AND-OS.md) — K2 Plus T113-i SoC & eMMC partition inventory, GPIO map, mainline Linux `6.18` kernel bring-up, and Zero-Python SquashFS OS layout
- [K2-PLUS-BETA.md](K2-PLUS-BETA.md) — Step-by-step first-run hardware verification checklist for K2 Plus (`F008`)

## Motion, Extrusion, Probing & Vision Calibration
- [PA-CALIBRATION.md](PA-CALIBRATION.md) — Strain-gauge load-cell PA (`PA_CAL_RUN`), Carreau non-linear shear-thinning PA & high-flow droop, XY-shaper-synced & 2-state viscoelastic PA (`Synced PA`), and zero-extra-waste pre-print `SMART_PRIME_CAL`
- [NOZZLE-CAM-VISION.md](NOZZLE-CAM-VISION.md) — Pure-Rust `1600×1200` (`20.6 µm/px`) coaxial-LED toolhead microscope engine (`k2vision`), 2-stage load-cell + optical fusion (`SMART_PRIME_CAL`), and `END_PRINT` `POST_PRINT_SURFACE_AUDIT`
- [PRTOUCH.md](PRTOUCH.md) — Strain-gauge load-cell Z probing (`k2prtouch`), fail-closed `PC7` arming, bed-mesh contact-plane checks, and `PRTOUCH_SCRUB`
- [START-SEQUENCE.md](START-SEQUENCE.md) — Single-heat-cycle `START_PRINT`, `SMART_HOME_Z` (`~9.8–15.0 s` warm fast-home), `SMART_PRIME_CAL`, adaptive mesh, and idle power saving (`POWER_SAVE`)
- [SCREEN-AND-CAMERA.md](SCREEN-AND-CAMERA.md) — Pure-Rust `k2screen` / `k2splash` touchscreen UI (`PWM5` dimming/sleep, binary `/run/k2raker-ui.sock` UI IPC) and `k2cam` 720p15 V4L2 H.264 WebRTC chamber camera

## Hardware Bus Protocols
- [MCU-STEPGEN-HARDWARE.md](MCU-STEPGEN-HARDWARE.md) — Bare-metal GigaDevice `GD32F303RET6` (`mcu`) & `GD32F303CBT6` (`nozzle_mcu`) step-generation MCU datasheet, `CRC-16/XMODEM` vs. `CRC-16/BUYPASS` `+0x200` header split, `120 MHz` clock/PMU & pinout maps, clean-room specs for all Creality extensions (`CS1237` `prtouch_pres`, `prtouch_step`, `z_align`, `fancheck`, `transparent_send`), and pure-Rust `#![no_std]` `k2mcu-fw` + virtual Cortex-M4 emulation blueprint
- [MOTOR-CONTROLLER.md](MOTOR-CONTROLLER.md) — RS485 closed-loop FOC servo protocol (`k2busd`), 19 opcodes & 19 `0x08` telemetry channels (`Vbus`, `ia`/`ib`, `id`/`iq`, encoder), wake addressing, RAM-only parameter table (`0x46` `Kp`, LESO/ADRC), `FOC_SERVO_AUTOTUNE`, and `FAL` safety rules
- [MOTOR-FOC-HARDWARE.md](MOTOR-FOC-HARDWARE.md) — Bare-metal WCH `CH32V303CBT6` (`RV32IMACF` @ `144 MHz`) FOC backpack pinout, `20 mΩ` vs. `50 mΩ` board shunt split, `MT6826S`/`MT6835` 15-bit SPI encoder, flash/bootloader map, and open-source FOC porting spec
- [MOTOR-FOC-KINEMATICS-INTEGRATION.md](MOTOR-FOC-KINEMATICS-INTEGRATION.md) — `#![no_std]` Rust FOC servo (`k2foc-core` / `k2foc-fw`) & `k2klippy` kinematics co-design: cooperating `STEP`/`DIR` + RS485 dual-path topology, `144 MHz` step-edge PLL feedforward, `Synced PA` servo delay sync, `24 V` 2-phase voltage-ellipse envelope, `28.571 kHz` SIL plant twin, and torque × HX711 rheology fusion
- [MOTOR-FOC-COMMISSIONING.md](MOTOR-FOC-COMMISSIONING.md) — Staged 6-gate (`Stage 0`..`Stage 5`) FOC servo & kinematics hardware commissioning guide: read-only calibration archive, 5-minute `zazen` thermal soak, `24 V` CoreXY diamond sprints, `2×2` rheology verification, detached `0.50 A` bench `k2foc-fw` bring-up, unloaded extruder `E` trial, atomic CoreXY pair rollout, and `0x0B`/`0xF0` rollback matrix
- [BELT-TENSIONER-HARDWARE.md](BELT-TENSIONER-HARDWARE.md) — Bare-metal WCH `CH32V003` (`RV32EC` @ `48 MHz` via `24 MHz` HSE × `2`) auto belt tensioner (`0x21`/`0x22`, `bet0_023_C03`) datasheet, `CS1237` strain-gauge ADC & `TIM2` stepper timing, `0x0800_3C00` calibration flash protection, stock 32 B RX-overflow root cause, `0xFC`/`0xF0` DFU, and pure-Rust `k2belt-fw` architecture
- [RFID-READER-HARDWARE.md](RFID-READER-HARDWARE.md) — Bare-metal GigaDevice `GD32E230` (`Cortex-M23` @ `72 MHz` via `8 MHz` HXTAL × `9`) side-spool RFID reader (`0x11`, `rfd0_010_G21`) datasheet, `PA0`/`PA1` bit-banged I2C `FM175XX`/`WS1850S` (`0x28`), `PA6`→`mcu:PA5` notify pin, ISO14443A + Mifare Classic 1K / AES-128 spool tag decode, `0xFB`/`0xF0` DFU, and pure-Rust `k2rfid-fw` architecture
- [CFS-PROTOCOL.md](CFS-PROTOCOL.md) — 4-slot Creality Filament System (CFS) RS485 framing, RFID decoding, feed/unload state machine, and runout failover

## Status, Parity & Roadmap
- [ARCHITECTURE-SYSML.md](ARCHITECTURE-SYSML.md) — Full-stack SysML v2 systems architecture, XY/Z parametric error budgets, 17-crate hardware/software allocations, verification pyramid, and roadmap governance (backed by the formal textual model in [sysml/k2_openklipper.sysml](sysml/k2_openklipper.sysml))
- [PROJECT-STATUS.md](PROJECT-STATUS.md) — Current live-verified capabilities, benchmarks, known limitations, and release gates
- [NEXT-PROJECTS.md](NEXT-PROJECTS.md) — Next-generation motion, viscoelastic rheology, spatial input shaping, $G^2$ corner blending, FOC ADRC autotuning, and `20.6 µm/px` optical CMM roadmap
- [PARITY-MASTER-PLAN.md](PARITY-MASTER-PLAN.md) — Historical feature-parity audit against `CrealityOfficial/K2_Series_Klipper` and `Jacob10383/k2-improvements`

Writable runtime configuration lives in `/mnt/UDISK/printer_data_mainline/config` (`k2-openklipper.cfg` + preserved `printer-overrides.cfg`) and is editable directly in Hark Mainsail (`:80` / `:4409` / `:4408`).
