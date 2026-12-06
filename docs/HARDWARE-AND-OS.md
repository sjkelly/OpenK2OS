# K2 Plus Hardware Probe & Custom OS / Kernel Feasibility

Reference hardware inventory gathered directly from a live Creality K2 Plus (`F008`, board `CR0CN240319C13`, OTA `1.1.8.0`) and from unpacking the stock `CR0CN240110C10_R_202611020923_ota_img_V1.1.8.01.img` archive, together with the feasibility assessment for Phase 1 (stripped stock OTA image), Phase 2 (custom mainline Linux kernel), and Phase 3 (NixOS / Nix-built embedded OS).

> All private identifiers (serial numbers, MAC addresses, Wi-Fi credentials) are omitted.

---

## 1. Live Hardware Inventory (K2 Plus `F008` / `CR0CN240319C13`)

### SoC, CPU, Thermal & RAM

| Property | Measured Value |
| :--- | :--- |
| SoC | Allwinner **T113-i** (`sun8iw20p1`), dual-core ARMv7-A Cortex-A7 (`0x41` / `0xc07` r0p5, NEON, VFPv4, IDIV, LPAE) |
| CPU frequencies | `480 / 720 / 912 / 1008 / 1104 / 1200 MHz` (runs at `1200 MHz`, `performance` governor) |
| CPU voltage regulator | `vdd-cpu` via PWM7 (`sunxi-pwm-regulator`) |
| Thermal sensor | `thermal_zone0` (`cpu_thermal_zone`, ~30.5 °C idle) |
| RAM | **512 MiB DDR3L** (`memory@40000000`, `0x20000000`; `MemTotal: 499,952 kB`, `cma=16M`) |
| RAM headroom (live) | Under full K2-OpenKlipper + Moonraker + Mainsail/nginx + HelixScreen + `k2cam` + `k2busd`: `Active(anon) ~71 MiB`, `MemAvailable ~385 MiB` |
| Coprocessors | HiFi4 DSP (`dsp0`) + C906 RISC-V (`rvA`/`rvB`) present on die, unused by K2-OpenKlipper |

### eMMC Storage & A/B Partition Table

Onboard flash is a 32 GB SanDisk/WD eMMC (`DV4032`, `manfid=0x45`, `mmcblk0`, `30,535,680` KiB / **29.12 GiB**), GPT-partitioned with full A/B slots:

| Device | `/dev/by-name/` | Size (KiB) | Size (MiB / GiB) | Format / Role |
| :--- | :--- | ---: | ---: | :--- |
| `mmcblk0p1` | `boot-resource` | 8,192 | 8 MiB | Allwinner boot splash/assets |
| `mmcblk0p2` | `env` | 1,024 | 1 MiB | U-Boot env (`0x20000` bytes) |
| `mmcblk0p3` | `env-redund` | 1,024 | 1 MiB | Redundant U-Boot env (`0x20000` bytes) |
| `mmcblk0p4` | `bootA` | 16,384 | **16 MiB** | Slot A kernel (Android `bootimg` v2, ~5.17 MiB) |
| `mmcblk0p5` | `bootB` | 16,384 | **16 MiB** | Slot B kernel (Android `bootimg` v2, ~5.17 MiB) |
| `mmcblk0p6` | `rootfsA` | 307,200 | **300 MiB** | Slot A read-only SquashFS (`1.1.8.0` = `132.44 MiB`) |
| `mmcblk0p7` | `rootfsB` | 307,200 | **300 MiB** | Slot B read-only SquashFS (`1.1.2.10` = `116.15 MiB`) |
| `mmcblk0p8` | `dsp0` | 1,024 | 1 MiB | ELF32 DSP image |
| `mmcblk0p9` | `private` | 16,384 | 16 MiB | Factory/board private data |
| `mmcblk0p10` | `rootfs_data` | 262,144 | **256 MiB** | ext4 writable `/overlay` (`239.9 MiB` usable) |
| `mmcblk0p11` | `rvA` | 32,768 | 32 MiB | ELF64 RISC-V slot A |
| `mmcblk0p12` | `rvB` | 32,768 | 32 MiB | ELF64 RISC-V slot B |
| `mmcblk0p13` | `rv_data` | 65,536 | 64 MiB | RISC-V data |
| `mmcblk0p14` | `UDISK` | 29,430,767 | **28.07 GiB** | ext4 `/mnt/UDISK` (`27.5 GiB` usable) |

> [!IMPORTANT]
> Both `bootA`/`bootB` (**16 MiB** each) and `rootfsA`/`rootfsB` (**300 MiB** each) are far larger than the stock payloads (`5.2 MiB` kernel, `132.5 MiB` rootfs). Even a full custom NixOS SquashFS can fit directly inside a 300 MiB slot!

### Boot Chain & Recovery

- **Bootloader:** Allwinner TOC1 (`sunxi-package`, `1,294,336` bytes) bundling `U-Boot 2018.07` (`0xe0000`), `OP-TEE` (`0x494e0`), and a `59,915`-byte DTB (byte-identical to the DTB inside `bootA`'s Android `bootimg` v2).
- **OTA Updater:** `Swupdate v2019.11.0`, SVR4 CRC CPIO (`070702`), verified only by `cpio_item_md5` — **no cryptographic signature check** on `sw-description`, `kernel`, or `rootfs`.
- **Boot command:** `sunxi_flash read 43000000 ${boot_partition}; bootm 43000000` with `boot_partition=bootA|bootB` and `root_partition=rootfsA|rootfsB` in `/dev/by-name/env` (`/etc/fw_env.config` uses redundant env pairs `env` + `env-redund`).
- **Recovery / Unbrick:** `bootdelay=0` by default and there is **no automatic U-Boot panic rollback**. Two recovery paths exist before testing any custom kernel:
  1. **UART0 (`ttyS0`, 115200) + `fw_setenv bootdelay 2`**: lets you interrupt U-Boot and flip `boot_partition`/`root_partition` back to the known-good A/B slot.
  2. **Hardware FEL mode**: physical **FEL** + **RST** buttons on the T113-i board + Micro/Mini-USB (`VID 1f3a:PID efe8`, `sunxi-fel` / PhoenixSuit).

### Peripherals & Drivers

| Subsystem | Live Hardware | Stock Driver (`5.4.61`) | Mainline Linux (`6.12` / `6.18`) Status |
| :--- | :--- | :--- | :--- |
| **Display** | **GalaxyCore `gc9503cv_ue_480_800`** (480×800 24-bit parallel RGB, 9-bit SPI init; U-Boot `[LCD_COMP]` runtime-detected over the static DTB default `st7701_9bit_spi_tjc_480_800`) | `disp2_sunxi` (built-in; compiles 4 panels: `st7701_9bit_spi_tjc_480_800`, `tjc_lc6`, `dc`, `gc9503cv_ue_480x800`) | `sun4i-drm` (DE2 + `sun20i-d1-tcon-lcd`) + `spi-gpio` are mainlined; **`gc9503cv` has no upstream DRM panel driver** — needs a small custom panel init driver (~80–120 LoC) OR `simple-framebuffer` handoff (`disp_reserve=1536000,0x5c91f000`, 480×800×32bpp, already initialized by U-Boot!) |
| **Touchscreen** | **Goodix GT9xx** on I2C3 (`2502c00.twi`, addr `0x14`, `PE14` wakeup/reset, `PE15` IRQ) | `gt9xxnew_ts.ko` (stock also loads `tlsc6x.ko` @ `0x2e` for alternate screen batches) | **Mainlined** (`CONFIG_TOUCHSCREEN_GOODIX=y`); zero out-of-tree driver needed on Goodix units (`tlsc6x` batches would need an out-of-tree I2C driver) |
| **Wi-Fi** | **Broadcom BCM43456 / AP6256** SDIO (`02d0:a9bf` on `mmc1` / `4021000.sdmmc`, `PG15` `wlan_regon`, `PG10` `wlan_hostwake`, `PG16` `power_en`, `32k-fanout1`) | `bcmdhd.ko` + `/lib/firmware/fw_bcm43456c5_ag.bin` + `nvram_ap6256.txt` | **Mainlined** (`brcmfmac` + `mmc-pwrseq-simple`) using the exact stock firmware/NVRAM blobs (as `brcm/brcmfmac43456-sdio.{bin,txt}`) |
| **Ethernet** | **Realtek RTL8201F** (`phy_id=0x001cc816`, RMII @ `4500000.eth`, `use_ephy25m=1`, `PE11` `phy-rst`) | `sunxi-gmac` | **Mainlined** (`dwmac-sun8i` + `realtek` PHY) |
| **eMMC** | `4022000.sdmmc` (`sdc2`, 4-bit HS200/DDR 1.8V; enabled dynamically by U-Boot) | `sunxi-mmc` | **Mainlined** (`sunxi-mmc` / `allwinner,sun20i-d1-mmc`) |
| **UARTs** | `ttyS0` (console), `ttyS2` (main MCU), `ttyS3` (nozzle MCU), `ttyS4`, `ttyS5` (RS485 motor/CFS bus) | `sunxi-uart` | **Mainlined** (`8250_dw`) |
| **USB & Cameras** | Bus 3 (`ehci0`): Chamber cam `1d6c:0103` (`CREALITY CAM`, `/dev/video0` → `/dev/v4l/by-id/main-video0`, H.264 UVC). Bus 1 (`ehci1`): Genesys Logic Hub `05e3:0610` (`PF5` reset) → Nozzle cam `32e6:9221` (`XWF-1080p6`, power-gated via `PF2`). OTG (`usbc0`, `PG7` ID, `PF3` VBUS) for `k2relay` gadget. | `sunxi-ehci/ohci/udc`, `uvcvideo` | **Mainlined** (`ehci-platform`, `ohci-platform`, `sun8i-musb`, `uvcvideo`) |
| **PWM** | `PWM5` (LCD backlight, 10 kHz, active-high), `PWM7` (`vdd-cpu` regulator) | `sunxi-pwm` | **Mainlined** (`pwm-sun20i` / `allwinner,sun20i-d1-pwm`) |
| **Keybox** | `/usr/bin/keybox` → `/dev/sst_storage` (OP-TEE TA) | `sunxi-secstorage` + OP-TEE | Not needed under mainline (only read by `get_sn_mac.sh` for static board/SN/MAC) |

### Display Timings (`lcd0@5461000`, live DT)

- Resolution: `480 × 800` (`56 mm × 93 mm`, `32 bpp`, stride `1920`, virtual `480 × 1600` double-buffered)
- Interface: parallel RGB (`lcd_if=0`, `lcd_hv_if=0`, `lcd_frm=1`, `lcd_hv_clk_phase=2`, `lcd_hv_sync_polarity=0`)
- Timings: `dclk = 25 MHz`, `ht = 510` (`hbp = 20`, `hspw = 10`, `hfp = 0`), `vt = 844` (`vbp = 24`, `vspw = 4`, `vfp = 16`), ~58 Hz (`de_rate = 300 MHz`)
- Backlight: `PWM5` @ `10 kHz` (`lcd_pwm_pol = 1`) + enable GPIO `PF0`
- 9-bit SPI & reset GPIOs: `lcd_gpio_0 = PE13` (reset), `lcd_gpio_1 = PB11`, `lcd_gpio_2 = PB10`, `lcd_gpio_3 = PB12`, `lcd_gpio_4 = PB9`

### Complete Active GPIO Map (`sunxi` bank×32 + pin)

| Linux GPIO | Pin | Direction / State | Function |
| ---: | :--- | :--- | :--- |
| 139 | `PE11` | `out hi` | Ethernet PHY reset (`phy-rst`) |
| 140 | `PE12` | `out lo` (active-low on) | MCU power enable (`mcu_reset.sh`) |
| 142 | `PE14` | `out hi` | Goodix touchscreen wakeup/reset |
| 143 | `PE15` | `in hi IRQ` | Goodix touchscreen interrupt |
| 160 | `PF0` | `out` | LCD backlight enable (`lcd_bl_en`) |
| 161 | `PF1` | `out` (active-low on) | Chamber cam 5V power (reserved) |
| 162 | `PF2` | `out hi` (0=on, 1=off) | Nozzle cam 5V power (`usb_host_5v.sh`) |
| 163 | `PF3` | `out lo` (active-low) | `usb0-vbus` regulator |
| 165 | `PF5` | `out lo` (0=run, 1=reset) | USB 2.0 Hub reset (`usb_host_5v.sh`) |
| 198 | `PG6` | `out lo` | Status LED (`sys-led`) |
| 199 | `PG7` | `in hi IRQ` | USB0 OTG ID (`otg_id`) |
| 202 | `PG10` | `in lo IRQ` | Wi-Fi host wake (`wlan_hostwake`) |
| 206 | `PG14` | `out lo` | Bluetooth reset (`bt_rst`) |
| 207 | `PG15` | `out hi` | Wi-Fi `REG_ON` (`wlan_regon`) |
| 208 | `PG16` | `out hi` | RFKILL / Wi-Fi power (`power_en`) |
| 210 | `PG18` | `out lo` (0=on, 1=off) | USB UDISK port 5V enable (`usb_host_5v.sh`) |

---

## 2. Stock Kernel (`5.4.61`) Constraints (`IKCONFIG`)

Extracted directly from the stock `bootA` kernel image:

- **No cgroups / namespaces / systemd prerequisites:**
  `CONFIG_CGROUPS`, `CONFIG_NAMESPACES`, `CONFIG_AUTOFS_FS`, `CONFIG_FANOTIFY`, and `CONFIG_SECCOMP` are **all unset**.
  → **Standard NixOS (`systemd`) cannot run on the stock `5.4.61` kernel.** Building a custom kernel is a hard prerequisite for NixOS.
- **SquashFS compression:** Only `CONFIG_SQUASHFS_ZLIB=y` is enabled (`LZ4`, `LZO`, `XZ`, `ZSTD`, and `XATTR` are all disabled).
  → Any Phase 1 stripped image booted by stock `5.4.61` **must** use `mksquashfs -comp gzip -b 262144 -no-xattrs`.

---

## 3. Stock `1.1.8.0` Rootfs Bloat Breakdown

Stock `rootfs` is **380.12 MiB** uncompressed (**132.50 MiB** gzip SquashFS). Over **220 MiB** (~60%) is unused Creality bloat:

| Category | Uncompressed Size | Notes |
| :--- | ---: | :--- |
| `/usr/share/klipper/gcodes` | **122.28 MiB** | Factory sample `.gcode` files for 12 printer models (K1, K1C, K1 Max, F008, F012, F021, F038, Z2, PF027, GS_01/03/04) |
| Creality daemons + cloud libs + `libopencv_*` | **50.40 MiB** | `display-server` (18.8 MiB), `log_main`, `yolo_attention`, `master-server`, `app-server`, `libncnn_yolov5`, Aliyun/Paho/Creality Cloud libs, OpenCV |
| `ffmpeg` + `libav*` + `libpostproc` + `libx264` + `libfdk-aac` | **14.19 MiB** | Verified zero remaining ELF users once Creality AI/video binaries are removed (optional `--keep-ffmpeg` if timelapse is wanted) |
| `/usr/lib/yolov5/` | **13.36 MiB** | Neural-network weights for deleted Creality AI binaries |
| `/usr/share/fluidd/` | **11.90 MiB** | Stock Fluidd (replaced by Hark Mainsail) |
| `/etc/sysConfig/` (minus `SourceHanSansCN-Normal.otf`) | **5.08 MiB** | Stock Creality UI PNGs & material databases (note: `harkscreen` defaults to the 9.97 MiB CJK font, while HelixScreen bundles its own fonts) |
| `/usr/share/klipper/docs` | **3.80 MiB** | Stock Klipper markdown docs |
| Optional pure-OpenKlipper drops | **24.76 MiB** | `SourceHanSansCN-Normal.otf` (9.97 MiB, safe if using HelixScreen), stock `/usr/share/klipper/klippy` (9.94 MiB), `/usr/res` boot animation (3.14 MiB), stock `/usr/share/moonraker` (1.71 MiB) |

---

## 4. Phased Roadmap

### Phase 1 — Deeply Stripped Stock A/B OTA Image (Low Risk, Ready Now)
- Keep the stock `5.4.61` kernel, U-Boot (omitted from `sw-description` by default so bootloader flash is never touched!), and stock `/usr/share/{klippy-env,moonraker-env}` Python 3.9 runtimes.
- Physically strip Creality binaries, cloud libs, OpenCV, YOLOv5 weights, 122 MiB of sample gcodes, Fluidd, stock docs, stock UI assets, and (by default) FFmpeg/x264 from SquashFS — shrinking the OTA `.img` from **138.9 MiB** down to **~50–65 MiB**.
- Bake hardening & runtime tuning directly into the SquashFS (`wifi-open`, `tune-open`, async `/etc/config/fstab`, `99-k2-openklipper.conf` sysctl, `/etc/hosts` sinkhole, OpenWrt NTP, `60-v4l` fix, Dropbear SSH keys).
- Flash strictly into the inactive A/B slot (`rootfsB`) after validating with `swupdate -c`, keeping Slot A (`1.1.8.0`) untouched as an instant fallback.

### Phase 2 — Custom Mainline Linux Kernel (`6.12` LTS / `6.18`) on Slot B
- Cross-compile a minimal `armv7l` T113-i `zImage` in `flake.nix` (`pkgsCross.armv7l-hf-multiplatform.linux_6_12`) with `CONFIG_CGROUPS=y`, `CONFIG_NAMESPACES=y`, `CONFIG_ZRAM=y`, `CONFIG_SQUASHFS_ZSTD=y`, `CONFIG_TOUCHSCREEN_GOODIX=y`, `brcmfmac`, `dwmac-sun8i`, `pwm-sun20i`, `8250_dw`, `sunxi-mmc`, `uvcvideo`, and `CONFIG_ARM_APPENDED_DTB=y` (if stock U-Boot overrides bootimg v2 DTB with TOC1's).
- Author `sun8i-t113i-creality-k2plus.dts` using the exact GPIO, I2C, SDIO, RMII, PWM, and USB bindings documented above.
- Display bring-up: start with `simple-framebuffer` on U-Boot's pre-initialized `0x5c91f000` (`480×800×32`) for instant HelixScreen/HarkScreen output, then add a proper `gc9503cv` DRM panel driver (`sun4i-drm` + `spi-gpio`) for backlight/sleep/rotation control.
- Prerequisite before flashing `bootB`: wire UART0 (`ttyS0`) and set `fw_setenv bootdelay 2` (or keep FEL recovery ready).

### Phase 3 — Nix-Built OS / NixOS
Because live hardware probing confirmed **300 MiB `rootfsA`/`rootfsB` slots** and **~385 MiB available RAM**, both Nix OS paths are viable once Phase 2 boots:
- **Option A — Lean Nix-built SquashFS (`BusyBox` + `s6`/`runit` or `liminix`-style):** Smallest image (~40–70 MiB zstd SquashFS), minimal RAM/CPU overhead on 2 Cortex-A7 cores, 100% built from `flake.nix`.
- **Option B — Full NixOS (`nixosSystem` + `systemd`):** Evaluates cleanly on this repo's pinned `nixpkgs` (`systemd 262`), fits directly in the 300 MiB `rootfsB` slot with zstd SquashFS (or stores `/nix/store` on the 28 GiB `UDISK` partition for atomic `nixos-rebuild switch` rollbacks), at the cost of cross-compiling all `armv7l` packages locally (no Hydra cache for `armv7l-linux`) and ~40–60 MiB extra `systemd` RAM overhead (well within the 385 MiB headroom).
