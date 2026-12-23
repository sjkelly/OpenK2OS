# Installing K2-OpenKlipper OS (Step by Step)

K2-OpenKlipper OS (`k2os`) replaces Creality's closed control stack with a declarative **`13.25 MiB` Zero-Python Pure-Rust** ARMv7 Linux `6.18.64` LTS + SquashFS operating system running unified single-process `k2host` (`k2klippy` + `k2raker` Moonraker `API 1.4.0` + `k2busd`), **Hark Mainsail** (`:80` / `:4409` / `:4408`), pure-Rust **`k2screen` / `k2splash`** on the touchscreen, native Rust WebRTC camera (`k2cam`), open strain-gauge PRTouch + CFS drivers, and bundled `#![no_std]` Rust firmware for all 10 printer MCUs.

It flashes **strictly into the inactive A/B eMMC slot** (`bootB`/`rootfsB` or `bootA`/`rootfsA`):
- Your existing Creality OS slot is **never overwritten** and remains intact as U-Boot `boot_safe` for a one-command rollback.
- Your existing Wi-Fi credentials, root password, SSH keys, timezone, and G-code files carry over automatically on first boot.
- Bootloader (`uboot` / `boot0`) flash is **never touched**.

> **Status: alpha.** Live-verified on Creality K2 Plus (`F008`, `CR0CN240319C13`) and K2 (`F021`). Modifying printer software is at your own risk and may affect Creality's warranty. Never flash or reboot while a print is running.

---

## Option A: Install via USB Stick from Stock Creality OS (No SSH Required)

1. **Build (or download) the USB OTA `.img`:**
   ```sh
   nix build '.?submodules=1#usb-ota-img'
   ```
   This produces `result/CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img` (`22.65 MiB`).
2. **Copy to a USB flash drive:**
   Format a USB stick as **FAT32** or **exFAT** and copy `CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img` to the root directory of the USB stick.
3. **Upgrade on the printer:**
   Plug the USB stick into the printer while idle on stock Creality OS (`1.1.7.0` or `1.1.8.0`). Tap **Upgrade** when the firmware dialog appears on the touchscreen.
   - Stock `swupdate` writes the mainline `6.18.64-k2plus` kernel (`4.64 MiB` Thumb-2 `zImage`) and `13.25 MiB` K2OS SquashFS into the inactive A/B slot, harvests the printer's factory Broadcom Wi-Fi firmware and board identity, migrates your Wi-Fi/SSH/password/timezone into `/overlay/k2os/upper` (leaving stock `/overlay/upper` untouched), sets `boot_safe` to your untouched stock slot, and reboots.
4. **Open Mainsail:**
   After reboot (~10–15 seconds), **`k2screen`** appears on the touchscreen and **Hark Mainsail** is live directly at:
   ```text
   http://<PRINTER-IP>/
   ```
   (Ports `:4409` and `:4408` also serve Hark Mainsail, and `:7126` serves Moonraker `API 1.4.0`.)

---

## Option B: Install or Upgrade Over SSH (`deploy-os`)

If SSH root access is enabled on the printer (**Settings > Root account information** on stock Creality OS, or Dropbear SSH on K2OS):

```sh
export K2_PASSWORD='<root-password>'   # omit if using SSH key auth

# 1. Read-only health & A/B slot audit
nix run '.?submodules=1#check-printer' -- --host <PRINTER-IP>

# 2. Flash inactive A/B slot, verify page-cache-dropped eMMC MD5, arm one-shot trial, and reboot
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP>

# 3. Once verified healthy, persist the new slot as boot_normal (previous slot stays boot_safe)
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP> --persist-only
```

Optional `deploy-os` flags:
- `--dry-run` — inspect active/target slots and print the exact flash plan without writing
- `--ssh-pubkey ~/.ssh/id_ed25519.pub` — install an SSH public key into `/etc/dropbear/authorized_keys`
- `--overrides ./config/k2plus-overrides.cfg` — stage a custom `printer-overrides.cfg`

---

## Optional: Upgrade All 10 Sub-Board MCUs to Open-Source Rust (`k2-flash-fleet`)

K2OS works seamlessly out of the box with stock Creality MCU firmware (automatically falling back to `230.4 kbps`), **or** you can flash the bundled `#![no_std]` Rust firmware suite onto all 10 K2 Plus MCUs (`mcu`, `nozzle_mcu`, 5× FOC servos, 2× belt tensioners, side RFID) to unlock:
- Exact **`1,250,000 bps`** host UARTs and auto-scaled **`1,250,000 bps`** RS-485 (`712 fps`)
- Ultrasonic **`25 kHz` hardware fan PWM** + closed-loop **`SET_FAN_RPM`** PI control + `2 kHz` LEDs
- Independent on-MCU **`McuThermalGuard`** thermal runaway & broken-thermistor cutoff
- `<= 35 µs` ISR `PB5` FOC cutoff, circular RX DMA on all nodes, **`6 MHz HSE` (`-12.7 °C`)** FOC standby, **`40 Hz`** belt tensioners, and **NFC Type 2 NDEF / OpenPrintTag / Spoolman** (`0x15`) RFID

With the printer **idle and cold** (`< 48 °C` on all heaters) on K2 Plus (`F008`), SSH in and run:

```sh
# 1. Audit live MCU firmware tags against bundled SquashFS manifests
k2-flash-fleet --status

# 2. Dry-run validate every bundled image without stopping k2host
k2-flash-fleet --dry-run

# 3. Flash only outdated MCUs safely (~26 s) and automatically restart k2host
k2-flash-fleet --execute --only stale
```

> **Model note:** Full 10-MCU open-source flashing is live-verified on **K2 Plus (`F008`)** with two-way stock rollback via `k2-flash-mcu` / `k2busd dfu`. Live hardware sign-off of `k2mcu-fw` on **K2 (`F021`)** and **K2 Pro (`F012`)** is still pending; keep stock MCU firmware on `F021`/`F012` unless testing with a rollback plan.

---

## Set Up OrcaSlicer

K2-OpenKlipper includes ready-made OrcaSlicer printer profiles built on Creality's profiles with the open-stack start G-code, filament-change G-code, and Moonraker `:7126` connection:

1. In OrcaSlicer, add Creality's base printer if not present yet (**Creality K2** or **Creality K2 Plus**, 0.4 or 0.8 nozzle).
2. Import the matching profile via **File > Import > Import Configs**:
   - [Creality K2 OpenKlipper.json](../../orca/Creality%20K2%20OpenKlipper.json)
   - [Creality K2 Plus OpenKlipper.json](../../orca/Creality%20K2%20Plus%20OpenKlipper.json)
   - [Creality K2 Plus 0.8 nozzle OpenKlipper.json](../../orca/Creality%20K2%20Plus%200.8%20nozzle%20OpenKlipper.json) + [0.32mm Optimal @Creality K2 Plus 0.8 nozzle OpenKlipper.json](../../orca/0.32mm%20Optimal%20%40Creality%20K2%20Plus%200.8%20nozzle%20OpenKlipper.json)
3. Turn **Accel to decel** off (`accel_to_decel_enable = 0`) in your process profile.
4. Click the Wi-Fi icon next to the printer name, set `http://<PRINTER-IP>:7126` (**Printer Agent: Moonraker**), click **Test**, then **OK**.

To configure a profile manually instead of importing:

1. **Machine G-code > Machine start G-code**:

   ```gcode
   START_PRINT EXTRUDER_TEMP=[nozzle_temperature_initial_layer] BED_TEMP=[bed_temperature_initial_layer_single] TOOL=[initial_no_support_extruder] TOWER_X={wipe_tower_x[0]} TOWER_Y={wipe_tower_y[0]} TOWER_W={if enable_prime_tower}[prime_tower_width]{else}0{endif}
   M400
   T[initial_no_support_extruder]
   M204 S2000
   M83
   ```

2. **Multimaterial > Change filament G-code** (leave **Purge in prime tower** off):

   ```gcode
   SET_GCODE_VARIABLE MACRO=_CFS_TC VARIABLE=next_purge VALUE={flush_length}
   G90
   G1 Z{max(z_after_toolchange, 0.6)} F600
   ```

3. **Connection**: host type **Octo/Klipper**, address `http://<PRINTER-IP>:7126` (port **7126**). See [config/ORCA-K2-PROFILE.cfg](../../config/ORCA-K2-PROFILE.cfg) for full details.

---

## First Print & Settings (`printer-overrides.cfg`)

On first boot, K2OS automatically detects your printer model (`F008` K2 Plus vs `F021`/`F012` K2) and creates two files in Mainsail's **Machine** tab (`/mnt/UDISK/printer_data_mainline/config`):

- **`k2-openklipper.cfg`** — managed open-stack configuration refreshed automatically from `/opt/k2-openklipper` at startup (do not edit directly).
- **`printer-overrides.cfg`** — your printer's own overrides, loaded last and preserved across every OS upgrade.

On a newly converted K2 Plus (`F008`), walk through **[K2-PLUS-FIRST-RUN.md](K2-PLUS-FIRST-RUN.md)** before your first unattended print.

To fine-tune first-layer Z offset after watching your first PLA test print, add to `printer-overrides.cfg`:

```ini
[gcode_macro START_PRINT]
variable_z_offset: -0.02
```
*(negative = nozzle closer to bed; positive = further away).*

Optional per-filament calibrations:
- Load-cell chute rheology & PA (`SMART_PRIME_CAL` runs automatically before prints; run on-demand with `FILAMENT_CAL_CHUTE SLOT=E` — see [PA-CALIBRATION.md](PA-CALIBRATION.md))
- Nozzle-camera optical calibration (K2 Plus): see [NOZZLE-CAM-VISION.md](NOZZLE-CAM-VISION.md)
- Two-axis input shaping: `INPUTSHAPER` (or `SHAPER_CALIBRATE`, sweeps both X and Y by default)

---

## Choosing CFS Slots & Rear Spool (`CFS_TOOL_MAP`)

By default, sliced tools `T0`–`T3` map to CFS slots `A`–`D`. You can remap tools before starting a print without re-slicing:

```gcode
CFS_TOOL_MAP T0=C T1=A          ; filament 1 from slot C, filament 2 from A
CFS_TOOL_MAP T0=E               ; print from the rear spool holder
CFS_TOOL_MAP                    ; show active map
CFS_TOOL_MAP RESET=1            ; reset to A-D
```

### Printers Without a CFS

Nothing needs configuring (`cfs_fitted: auto` in `[k2_cfs]`): when no CFS responds on RS-485 at startup, K2-OpenKlipper automatically switches to external rear-spool mode (`SLOT=E`). Use `LOAD_FILAMENT` and `UNLOAD_FILAMENT` from Mainsail or `k2screen` (`Filament` tab) to load/unload filament.

---

## Rolling Back to Stock Creality OS

Because K2OS flashes into the inactive A/B slot and isolates its `/etc` overlay inside `/overlay/k2os/upper`, your stock Creality OS slot and `/overlay/upper` remain untouched. To switch back to the fallback slot (`boot_safe`) over SSH:

```sh
# Check which slot is in boot_safe (e.g. bootA / rootfsA):
fw_printenv boot_safe

# Point boot_normal + boot_partition/root_partition back to the stock slot (example for Slot A):
fw_setenv boot_partition bootA
fw_setenv root_partition rootfsA
fw_setenv mmc_root /dev/mmcblk0p6
fw_setenv boot_normal 'sunxi_flash read 43000000 bootA;bootm 43000000'
reboot
```
