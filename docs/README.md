# K2-OpenKlipper Documentation

K2-OpenKlipper replaces Creality's closed appliance stack on the **K2 (`F021`)**, **K2 Pro (`F012`)**, and **K2 Plus (`F008`)** with a declarative **Zero-Python Pure-Rust SquashFS OS (`k2os`, `13.25 MiB`)**, a custom **mainline Linux `6.18.64-k2plus` LTS kernel (`4.64 MiB` Thumb-2)**, a single-inode static ARMv7 multi-call binary (`k2bin` / unified `k2host`), and **100% open-source `#![no_std]` Rust firmware across all 10 printer MCUs** (`k2mcu-fw`, `k2foc-fw`, `k2belt-fw`, `k2rfid-fw`).

## User Guides (`docs/guides/`)
- [guides/INSTALL.md](guides/INSTALL.md) — End-user installation (2-minute `22.65 MiB` USB stick `.img` or SSH `deploy-os`), optional 10-MCU `k2-flash-fleet`, OrcaSlicer setup, `CFS_TOOL_MAP`, and instant A/B rollback to stock Creality OS
- [guides/K2-PLUS-FIRST-RUN.md](guides/K2-PLUS-FIRST-RUN.md) — Step-by-step supervised hardware verification checklist for a newly converted K2 Plus (`F008`)
- [guides/START-SEQUENCE.md](guides/START-SEQUENCE.md) — Single-heat-cycle `START_PRINT`, `SMART_HOME_Z` (`~9.8–15.0 s` warm fast-home), `SMART_PRIME_CAL`, adaptive mesh, and idle power saving (`POWER_SAVE`)
- [guides/PA-CALIBRATION.md](guides/PA-CALIBRATION.md) — `FILAMENT_CAL_CHUTE` / `SMART_PRIME_CAL` (`800 Hz` load-cell staircase + optical fusion), Carreau non-linear shear-thinning PA, flow droop, XY-shaper-synchronized (`Synced PA`) & 2-state viscoelastic melt control
- [guides/NOZZLE-CAM-VISION.md](guides/NOZZLE-CAM-VISION.md) — Pure-Rust `1600×1200` (`20.6 µm/px`) coaxial-LED toolhead microscope engine (`k2vision`), load-cell + optical fusion, and `END_PRINT` `POST_PRINT_SURFACE_AUDIT`
- [guides/PRTOUCH.md](guides/PRTOUCH.md) — Strain-gauge load-cell Z probing (`k2prtouch` + `k2mcu-fw`), fail-closed `PC7` arming, multi-tap selection, bed-mesh contact-plane checks, and `PRTOUCH_SCRUB`
- [guides/SCREEN-AND-CAMERA.md](guides/SCREEN-AND-CAMERA.md) — Pure-Rust `k2screen` / `k2splash` touchscreen UI (`PWM5` + `simplefb` TCON0 sleep, `/run/k2raker-ui.sock` binary UI IPC), on-demand `k2cam` WebRTC chamber camera, and `k2vision` nozzle microscope

## OS, Kernel & Build Platform (`docs/platform/`)
- [platform/HARDWARE-AND-OS.md](platform/HARDWARE-AND-OS.md) — K2 Plus Allwinner `T113-i` SoC & eMMC A/B partition inventory, GPIO map, mainline Linux `6.18.64` kernel configuration, idle power gating, and `13.25 MiB` SquashFS OS layout
- [platform/NIX-DEPLOY.md](platform/NIX-DEPLOY.md) — Declarative Nix build, 21-crate pure-Rust workspace (`k2bin` via `rust-lld` + 4 bare-metal MCU firmware packages), `16`-check ARMv7 QEMU integration suite, atomic A/B flashing (`deploy-os`), and `k2-flash-fleet`
- [platform/COVERAGE.md](platform/COVERAGE.md) — Automated Rust (`cargo-llvm-cov`) and Python (`coverage.py`) unit-test coverage tracking and CI ratchet baseline

## Bare-Metal Firmware & Hardware Protocols (`docs/firmware/`)
- [firmware/MCU-STEPGEN-HARDWARE.md](firmware/MCU-STEPGEN-HARDWARE.md) — Bare-metal GigaDevice `GD32F303RET6` (`mcu`) & `GD32F303CBT6` (`nozzle_mcu`) step-generation MCU datasheet, `CRC-16/XMODEM` vs. `CRC-16/BUYPASS` `+0x200` headers, `1.25 Mbps` UART, `25 kHz` hardware `TIMER0` fan PWM, on-MCU `McuThermalGuard`, and pure-Rust `k2mcu-fw`
- [firmware/MOTOR-CONTROLLER.md](firmware/MOTOR-CONTROLLER.md) — RS-485 closed-loop FOC servo protocol (`k2busd`, auto `1.25 Mbps` ↔ `230.4 kbps`), 19 opcodes & 19 `0x08` telemetry channels, `0x17` `512`-sample traces, RAM-only parameter table, `FOC_SERVO_AUTOTUNE`, and `FAL` safety rules
- [firmware/MOTOR-FOC-HARDWARE.md](firmware/MOTOR-FOC-HARDWARE.md) — Bare-metal WCH `CH32V303CBT6` (`RV32IMAFC` @ `144 MHz`) FOC backpack pinout, `20 mΩ` vs. `50 mΩ` shunt split, `MT6826S`/`MT6835` 15-bit SPI encoder, `6 MHz HSE` standby, and `k2foc-fw` spec
- [firmware/MOTOR-FOC-KINEMATICS-INTEGRATION.md](firmware/MOTOR-FOC-KINEMATICS-INTEGRATION.md) — `#![no_std]` Rust FOC servo (`k2foc-core` / `k2foc-fw`) & `k2klippy` kinematics co-design: cooperating `STEP`/`DIR` + RS-485 dual-path topology, `144 MHz` step-edge PLL feedforward, `Synced PA` servo delay sync, `24 V` voltage-ellipse envelope, and `28.571 kHz` SIL plant twin
- [firmware/MOTOR-FOC-COMMISSIONING.md](firmware/MOTOR-FOC-COMMISSIONING.md) — Staged 6-gate (`Stage 0`..`Stage 5`) FOC servo & kinematics hardware commissioning guide and `0x0B`/`0xF0` rollback matrix
- [firmware/BELT-TENSIONER-HARDWARE.md](firmware/BELT-TENSIONER-HARDWARE.md) — Bare-metal WCH `CH32V003` (`RV32EC` @ `48 MHz`) auto belt tensioner (`0x21`/`0x22`, `bet0_023_C03`) datasheet, `40 Hz` `CS1237` + `DMA1_Channel5` circular RX, `0x0800_3C00` calibration protection, stock 32 B RX-overflow fix, and `k2belt-fw`
- [firmware/RFID-READER-HARDWARE.md](firmware/RFID-READER-HARDWARE.md) — Bare-metal GigaDevice `GD32E230` (`Cortex-M23` @ `72 MHz`) side-spool RFID reader (`0x11`, `rfd0_010_G21`) datasheet, `FM175XX` soft `PowerDown` + `WFI`, Creality AES-128 (`0x02`) + NFC Type 2 NDEF/OpenPrintTag/Spoolman (`0x15`), `PA6`→`mcu:PA5` notify, and `k2rfid-fw`
- [firmware/CFS-PROTOCOL.md](firmware/CFS-PROTOCOL.md) — 4-slot Creality Filament System (CFS) RS-485 framing, RFID decoding, feed/unload state machine, and runout failover

## Architecture, Status & Roadmap (`docs/` & `docs/project/`)
- [ARCHITECTURE-SYSML.md](ARCHITECTURE-SYSML.md) — Full-stack SysML v2 systems architecture, XY/Z parametric error budgets, 21-crate hardware/software allocations, verification pyramid, and roadmap governance (backed by the formal textual model in [sysml/k2_openklipper.sysml](sysml/k2_openklipper.sysml))
- [project/PROJECT-STATUS.md](project/PROJECT-STATUS.md) — Current live-verified capabilities, benchmarks, known limitations, and release gates
- [project/NEXT-PROJECTS.md](project/NEXT-PROJECTS.md) — Active forward roadmap (optical CMM metrology, 2D spatial input shaping, $G^2$ spline corner blending, FOC VFA/cogging & toolhead reflexes, autonomous tensioning) and completed milestone ledger

Writable runtime configuration lives in `/mnt/UDISK/printer_data_mainline/config` (`k2-openklipper.cfg` + preserved `printer-overrides.cfg`) and is editable directly in Hark Mainsail (`:80` / `:4409` / `:4408`).
