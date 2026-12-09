# K2-OpenKlipper Documentation

This stack runs upstream Klipper commit `d7cea5bb1aca70849f28d0bb98ab1b96b9f6db65` with K2/K2 Plus open PRTouch, Z-alignment, RS485 motor-bus (`k2busd`), WebRTC chamber camera (`k2cam`), nozzle-camera optical calibration (`k2vision`), fan-feedback, and CFS integrations on a declarative Nix-built ARMv7 SquashFS OS (`k2os`) and mainline Linux `6.18.64-k2plus` LTS kernel.

- [NIX-DEPLOY.md](NIX-DEPLOY.md) — Declarative Nix build, QEMU integration testing, and atomic A/B OS deployment (`deploy-os`)
- [HARDWARE-AND-OS.md](HARDWARE-AND-OS.md) — K2 Plus hardware architecture, mainline 6.18 kernel bring-up, and Nix/BusyBox/s6 OS layout

The printer's writable configuration lives in `/mnt/UDISK/printer_data_mainline/config` and is editable directly in Mainsail (`:4409` / `:4408`).
