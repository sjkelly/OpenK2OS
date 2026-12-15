# K2 Plus Hardware Probe & Custom OS / Kernel Feasibility

Reference hardware inventory gathered directly from a live Creality K2 Plus (`F008`, board `CR0CN240319C13`, OTA `1.1.8.0`) and from unpacking the stock `CR0CN240110C10_R_202611020923_ota_img_V1.1.8.01.img` archive, together with the feasibility assessment for Phase 1 (stripped stock OTA image), Phase 2 (custom mainline Linux kernel), and Phase 3 (NixOS / Nix-built embedded OS).

> All private identifiers (serial numbers, MAC addresses, Wi-Fi credentials) are omitted.

---

## 1. Live Hardware Inventory (K2 Plus `F008` / `CR0CN240319C13`)

### SoC, CPU, Thermal & RAM

| Property | Measured Value |
| :--- | :--- |
| SoC | Allwinner **T113-i** (`sun8iw20p1`), dual-core ARMv7-A Cortex-A7 (`0x41` / `0xc07` r0p5, NEON, VFPv4-D32, IDIV, LPAE — compiled with `-mcpu=cortex-a7` / `+neon,+vfp4`) |
| CPU frequencies | `480 / 720 / 912 / 1008 / 1104 / 1200 MHz` (`performance` governor while active/printing; automatically scales down to `schedutil` on `[idle_timeout]` / `POWER_SAVE`) |
| CPU voltage regulator | `vdd-cpu` via PWM7 (`sunxi-pwm-regulator`) |
| Thermal sensor | `thermal_zone0` (`cpu_thermal_zone`, ~30.5 °C idle) |
| RAM | **512 MiB DDR3L** (`memory@40000000`, `0x20000000`; `MemTotal: 494,856 kB` under `6.18.64-k2plus`, `cma=16M`) |
| RAM headroom (live) | Under full Zero-Python Pure-Rust K2OS (`k2init` + unified single-process `k2host` (`k2klippy` + `k2raker` + `k2busd`, `~49.2 MiB` `mlockall` RSS, `2–8%` `CPU1` load) + HelixScreen `v1.1.2` + `k2cam`): **`MemAvailable ~387–399 MiB` (`>80%` free)** during active printing |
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

> [!CAUTION]
> **Creality U-Boot `cli_simple` Quoting Rule:** Creality's U-Boot 2018.07 does **not** include the Hush shell parser — `cli_simple_parse_line` splits strictly on spaces/tabs and **does not strip `"`**. **Never** embed double quotes inside `boot_normal` (e.g. `setenv boot_normal "run boot_safe"` will corrupt the saved command and halt auto-boot). Always use the strictly unquoted forms and verify byte-for-byte via `fw_printenv -n boot_normal` before rebooting:
> - **Safe fallback (`boot_safe`):** `sunxi_flash read 43000000 bootB;bootm 43000000`
> - **One-shot trial of `bootA` (auto-reverts to `boot_safe` in U-Boot before `bootm`):** `setenv boot_normal run boot_safe;saveenv;sunxi_flash read 43000000 bootA;bootm 43000000`
> - **Persistent `bootA` (after live verification):** `sunxi_flash read 43000000 bootA;bootm 43000000`

### Peripherals & Drivers

| Subsystem | Live Hardware | Stock Driver (`5.4.61`) | Mainline Linux (`6.18.64-k2plus`) Status |
| :--- | :--- | :--- | :--- |
| **Display** | **GalaxyCore `gc9503cv_ue_480_800`** (480×800 24-bit parallel RGB, 9-bit SPI init; U-Boot `[LCD_COMP]` runtime-detected over the static DTB default `st7701_9bit_spi_tjc_480_800`) | `disp2_sunxi` (built-in; compiles 4 panels: `st7701_9bit_spi_tjc_480_800`, `tjc_lc6`, `dc`, `gc9503cv_ue_480x800`) | **Live-verified** via `simple-framebuffer` handoff (`0x5c91f000`, `480×800×32`, `CONFIG_DRM` disabled so U-Boot's live scanout stays undisturbed) + **`PWM5` (`PF6`) `/sys/class/backlight/backlight` (`0..255`, `PF0` enable)** for HelixScreen automatic dimming & sleep |
| **Touchscreen** | **Goodix GT9xx** on I2C3 (`2502c00.twi`, addr `0x14`, `PE14` wakeup/reset, `PE15` IRQ) | `gt9xxnew_ts.ko` (stock also loads `tlsc6x.ko` @ `0x2e` for alternate screen batches) | **Live-verified** (`CONFIG_TOUCHSCREEN_GOODIX=y`, `Goodix-TS 1-0014`, ID `911`); zero out-of-tree driver needed on Goodix units (`tlsc6x` batches would need an out-of-tree I2C driver) |
| **Wi-Fi** | **Broadcom BCM43456 / AP6256** SDIO (`02d0:a9bf` on `mmc1` / `4021000.sdmmc`, `PG15` `wlan_regon`, `PG10` `wlan_hostwake`, `PG16` `power_en`, `32k-fanout1`) | `bcmdhd.ko` + `/lib/firmware/fw_bcm43456c5_ag.bin` + `nvram_ap6256.txt` | **Live-verified** (`brcmfmac` + `mmc-pwrseq-simple`, SDR25 `50 MHz`, `brcm,ccode-map` matching CLM `9.14.7`, 5 GHz `bw_cap=40 MHz` VHT40 fix in `0003` patch, `brcmfmac.roamoff=1`, built-in `wireless-regdb`, `CONFIG_RFKILL=y`, `CONFIG_CFG80211_DEFAULT_PS=n`, `PG14` `bt-rst` hog, dual-NIC policy routing + ARP isolation) |
| **Ethernet** | **Realtek RTL8201F** (`phy_id=0x001cc816`, RMII @ `4500000.eth`, `use_ephy25m=1`, `PE11` `phy-rst`) | `sunxi-gmac` | **Live-verified** (`dwmac-sun8i` + `realtek` PHY): passing `CLK_EMAC_25M` as `pclk` and omitting RGMII delay properties (`EMAC_EPHY_CLK_REG0 = 0x2001`, `drive-strength = <20>`) achieves **11.1 MiB/s** raw TCP (93 Mbps, 0 errors) and **6.1–6.5 MiB/s** Moonraker HTTP transfer |
| **eMMC** | `4022000.sdmmc` (`sdc2`, 4-bit HS200/DDR 1.8V; enabled dynamically by U-Boot) | `sunxi-mmc` | **Live-verified** (`sunxi-mmc` / `allwinner,sun20i-d1-mmc`, 4-bit 1.8V DDR52, **30.5 MiB/s** `fsync` write) |
| **UARTs** | `ttyS0` (console), `ttyS2` (main MCU), `ttyS3` (nozzle MCU), `ttyS4`, `ttyS5` (RS485 motor/CFS bus) | `sunxi-uart` | **Live-verified** (`8250_dw` with APB1 locked to `100 MHz` via `assigned-clocks` for exact `230400`/`250000` baud; full 45-min print passed with `0` invalid MCU packets & `0` stalls) |
| **USB & Cameras** | Bus 3 (`ehci0`): Chamber cam `1d6c:0103` (`CREALITY CAM`, `/dev/video0` → `/dev/v4l/by-id/main-video0`, H.264 UVC). Bus 1 (`ehci1`): Genesys Logic Hub `05e3:0610` (`PF5` reset) → Nozzle cam `32e6:9221` (`XWF-1080p6`, power-gated via `PF2`). OTG (`usbc0`, `PG7` ID, `PF3` VBUS) for `k2relay` gadget. | `sunxi-ehci/ohci/udc`, `uvcvideo` | **Live-verified** (`ehci-platform`, `ohci-platform`, `uvcvideo`, `cdc_acm`, `usbserial`, `usbnet`/`r8152`/`ax88179`): disabling `&usb_otg` and passing `CLK_BUS_OTG`/`RST_BUS_OTG` + `dr_mode = "host"` to `&ehci0`/`&ohci0` prevents USB0 PHY `SIDDQ` power-down for the chamber cam; `PF2` nozzle cam (`32e6:9221`) hotplugs cleanly to `/dev/v4l/by-id/sub-video2` (MJPEG 1600×1200) and cleanly unlinks on power-off; `tune-open.init` replays coldplug UVC `bind` uevents for `/dev/v4l/by-id/main-video0` + `k2cam` 720p H.264 WebRTC |
| **Thermal** | On-die T113-i thermal sensor (`2009400.thermal-sensor` + SID `ths_calibration@14`) | `sunxi_ths` | **Live-verified** (`CONFIG_SUN8I_THERMAL=y`, `allwinner,sun20i-d1-ths` → `/sys/class/thermal/thermal_zone0/temp`, ~30 °C idle / ~37 °C post-print) |
| **PWM & DVFS** | `PWM5` (`PF6` LCD backlight, 10 kHz, active-low, `PF0` enable), `PWM7` (`PD22` `vdd-cpu` regulator, 200 kHz, active-low, `0.80–1.15 V`) | `sunxi-pwm` + `sunxi-pwm-regulator` | **Live-verified** via `patches/kernel/0002-pwm-sun20i-add-d1-t113-pwm-driver.patch` + `0001-clk-sunxi-ng-d1-reparent-cpux-during-pll-change.patch`: full `480–1200 MHz` `cpufreq-dt` (`performance` governor + `80 °C` passive thermal cooling) & `/sys/class/backlight/backlight` |
| **Crypto / TRNG** | On-die T113-i Crypto Engine (`3040000.crypto`, 300 MHz mod / 396 MHz MBUS) | `sunxi-ce` | **Live-verified** (`CONFIG_CRYPTO_DEV_SUN8I_CE=y` + `_HASH` + `_TRNG` + `CONFIG_KERNEL_MODE_NEON=y` + `CRYPTO_AES_ARM_BS=y`: HW AES/SHA1/SHA256/SHA512 + `sun8i Crypto Engine TRNG`) |
| **Keybox** | `/usr/bin/keybox` → `/dev/sst_storage` (OP-TEE TA) | `sunxi-secstorage` + OP-TEE | Not needed under mainline (`get_sn_mac.sh` falls back to `/sys/class/sunxi_info` / board data; `CONFIG_OPTEE` kept off so mainline never sends incompatible SMCs to stock OP-TEE) |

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

### Phase 1 — Deeply Stripped Stock A/B OTA Image *(Completed & Live-Verified on Slot B)*
- Keep the stock `5.4.61` kernel, U-Boot (omitted from `sw-description` by default so bootloader flash is never touched!), and stock `/usr/share/{klippy-env,moonraker-env}` Python 3.9 runtimes.
- Physically strip Creality binaries, cloud libs, OpenCV, YOLOv5 weights, 122 MiB of sample gcodes, Fluidd, stock docs, stock UI assets, and (by default) FFmpeg/x264 from SquashFS — shrinking the OTA `.img` from **138.9 MiB** down to **48.3 MiB** SquashFS.
- Bake hardening & runtime tuning directly into the SquashFS (`wifi-open`, `tune-open`, async `/etc/config/fstab`, `99-k2-openklipper.conf` sysctl, `/etc/hosts` sinkhole, OpenWrt NTP, `60-v4l` fix, Dropbear SSH keys).
- Flash strictly into the inactive A/B slot (`rootfsB`) after validating with `swupdate -c`, keeping Slot A (`1.1.8.0`) untouched as an instant fallback.

### Phase 2 — Custom Mainline Linux `6.18.64-k2plus` LTS Kernel *(Completed & Live-Verified on `bootA`)*
- Cross-compiled monolithic `armv7l` T113-i LZ4 `zImage` + Android `bootimg` v2 (`6.37 MiB / 16 MiB`, `vmlinux_mem = 14.81 MiB`, `2,889 KiB` OP-TEE margin, `MemTotal = 494,856 kB`, `985` enabled Kconfig options) via [nix/kernel-k2plus.nix](../nix/kernel-k2plus.nix), [kernel/k2plus.config](../kernel/k2plus.config), [kernel/sun8i-t113i-creality-k2plus.dts](../kernel/sun8i-t113i-creality-k2plus.dts), [kernel/mkbootimg.py](../kernel/mkbootimg.py), and three minimal zero-fuzz patches in `patches/kernel/` (`CONFIG_MODULES` disabled for zero `/lib/modules` drift).
- Enables modern Linux features absent from stock `5.4.61`: `CONFIG_CGROUPS=y` (v2), `CONFIG_SYSVIPC=y`, `CONFIG_POSIX_MQUEUE=y`, `CONFIG_NAMESPACES=y` (+ `IPC_NS`), `CONFIG_ZRAM=y` (zstd), `CONFIG_SQUASHFS_ZSTD=y` + direct per-CPU parallel decompression (`CONFIG_SQUASHFS_FILE_DIRECT`, `CONFIG_SQUASHFS_DECOMP_MULTI_PERCPU`), `CONFIG_SECCOMP=y`, `CONFIG_PREEMPT=y`, `CONFIG_HZ_250=y`, `CONFIG_NR_CPUS=2`, `CONFIG_HIGHMEM=n` (all 512 MiB DDR3L direct-mapped in lowmem with zero `kmap` overhead), `CONFIG_KERNEL_LZ4=y`, `CONFIG_IP_MULTICAST=y` (mDNS/Zeroconf), `CONFIG_IP_MULTIPLE_TABLES=y` (dual-NIC policy routing), `CONFIG_TCP_CONG_BBR=y` + `CONFIG_DEFAULT_FQ=y` (+ `fq_codel`), `CONFIG_TUN=y` + `CONFIG_WIREGUARD=y`, `CONFIG_BLK_DEV_LOOP=y`, USB Klipper MCU/serial (`CONFIG_USB_ACM`, `CH341`, `CP210X`, `FTDI_SIO`) & USB-Ethernet (`CDCETHER`, `CDC_NCM`, `RNDIS_HOST`, `AX88179_178A`, `RTL8152`), `CONFIG_CRYPTO_DEV_SUN8I_CE=y` (+ TRNG + NEON AES), `CONFIG_SUN8I_THERMAL=y`, and strips 14 unused Allwinner SoC pinctrls, 12+ legacy CCUs, AXP20X/AC100 PMICs, `BLK_DEV_INITRD`, `IP_PNP`, `USB_MUSB`/`USB_GADGET`/`CONFIGFS`, `BFQ`/`MQ_IOSCHED_*`, `IIO`/`HWMON`/`PM_DEVFREQ`, IR, SPI, CSI sensors, `BPF_SYSCALL`, `PERF_EVENTS`, and `SERIO`. `nix/kernel-k2plus.nix` verifies 100% of `kernel/k2plus.config` directives against the resolved `.config`, enforces `>= 1 MiB` OP-TEE memory-map margin, and compiles `zImage` once alongside both `boot-slotA.img` (`root=/dev/mmcblk0p6`) and `boot-slotB.img` (`root=/dev/mmcblk0p7`).
- **Key hardware bring-up fixes codified in DTS/patches/build:**
  - **OP-TEE memory-map guard:** `mkbootimg.py` + `kernel-k2plus.nix` enforce `reloc_top < 0x41900000` (where stock OP-TEE resides in DRAM) and use `CONFIG_ARM_APPENDED_DTB=y` so Creality's U-Boot hands off our custom DTB cleanly.
  - **Full `1200 MHz` DVFS + LCD Backlight (`sun20i-pwm` + `cpux` bypass notifier):** `patches/kernel/0001-clk-sunxi-ng-d1-reparent-cpux-during-pll-change.patch` registers the missing ARM `cpux_clk` PLL-bypass notifier in `ccu-sun20i-d1.c`, and `0002-pwm-sun20i-add-d1-t113-pwm-driver.patch` adds the 8-channel T113-i PWM controller (`PWM7` `vdd-cpu` `0.80–1.15 V` driving all 6 OPPs `480–1200 MHz` with `80 °C` passive thermal throttling; `PWM5` + `PF0` exposing `/sys/class/backlight/backlight` `0..255` for HelixScreen dimming & sleep).
  - **UART clock accuracy:** APB1 explicitly locked to `100 MHz` (`assigned-clocks`/`assigned-clock-rates` on `&ccu`) so `8250_dw` hits exact `230400`/`250000` baud for MCU/RS485 links.
  - **Ethernet RMII wire speed, stable MAC & warm-reboot PHY reset:** `CLK_EMAC_25M` passed as `pclk`, `drive-strength = <20>`, and RGMII `allwinner,{tx,rx}-delay-ps` omitted (`EMAC_EPHY_CLK_REG0 = 0x2001`), achieving **11.1 MiB/s** raw TCP (93 Mbps, 0 errors) and **6.1–6.5 MiB/s** Moonraker HTTP transfer; `ext_rmii_phy` sets `compatible = "ethernet-phy-id001c.c816", "ethernet-phy-ieee802.3-c22"` with `reset-assert-us = <15000>` / `reset-deassert-us = <150000>` so `PE11` hardware-resets the `RTL8201F` out of `BMCR_PDOWN` and lets its 50 MHz RMII PLL lock before `sun8i_dwmac_reset()` across `6.18 → 6.18` warm reboots; `wifi-open.init` derives a deterministic locally-administered `02:...` MAC when mainline assigns a random `eth0` MAC.
  - **Wi-Fi (`brcmfmac`), 5 GHz VHT40 fix & dual-NIC isolation:** `mmc1` capped to SDR25 (`50 MHz`), `brcm,ccode-map = "US-US-1", "DE-DE-3", "GB-GB-1", "ID-ID-1"` on `ap6256: wifi@1` matching `clm_4335_ss` (`9.14.7`) embedded in `fw_bcm43456c5_ag.bin`, and `patches/kernel/0003-wifi-brcmfmac-bcm43456-cap-5g-bw40-and-sysfs-params.patch` caps `BCM43456` (`0x4345` rev 9) 5 GHz `bw_cap` to `WLC_BW_CAP_40MHZ` (VHT40, `150 Mbps` RX / `121.5 Mbps` TX, avoiding the broken 80 MHz `0xe0xx` channel-context Auth TX `no ack` / `status_code=16` failure against 80 MHz Wi-Fi 6/7 APs) while raising `assoc_retry_max=15` and `bcn_timeout=16` and exposing `brcmfmac` debugfs/sysfs diagnostics (`CONFIG_BRCMDBG=y`, `CONFIG_CFG80211_DEBUGFS=y`). `os/init` + `net-wlan0` create `/run/wpa_supplicant/client` (for `wpa_cli` & HelixScreen), sanitize migrated `wpa_supplicant.conf` (`p2p_disabled=1`, stripping vendor `dik`/`wowlan_triggers`), trigger immediate DHCP renewal on L2 association via `wpa-udhcpc-action`, and isolate `eth0` (`metric 100`, policy table `100`) from `wlan0` (`metric 200`, policy table `200`) with `arp_ignore=1`, `arp_announce=2`, and `ignore_routes_with_linkdown=1`.
  - **USB0 chamber camera (`SIDDQ` fix):** `&usb_otg` disabled and `CLK_BUS_OTG`/`RST_BUS_OTG` + `dr_mode = "host"` supplied to `&ehci0`/`&ohci0` so the internal `CREALITY CAM` enumerates at `t = 1.2s`; `tune-open.init` replays UVC `bind` uevents so `/dev/v4l/by-id/main-video0` and `k2cam` work automatically at boot.
  - **Live print & reboot validation:** Completed a full 45-minute, 95-layer print with `0` invalid MCU packets, `0` print stalls, CPU1 IRQ isolation (`ttyS2`/`ttyS3`), live `thermal_zone0`, clean software `reboot`, and persistent `bootA` activation with stock `5.4.61` preserved untouched on `bootB` (`boot_safe`).

### Phase 3 — 100% Zero-Python Pure-Rust Nix SquashFS OS *(Live-Verified on K2 Plus)*
Because live hardware probing confirmed **300 MiB `rootfsA`/`rootfsB` slots** and **~390+ MiB available RAM**, Phase 3 implements a 100% declarative Zero-Python ARMv7 OS (`packages.<sys>.rootfs-k2plus`, **`29.8 MiB`** `zstd -19` SquashFS / `76 MiB` uncompressed / `14` `/nix/store` paths) paired with `packages.<sys>.kernel-k2plus` (`boot-slotA.img` / `boot-slotB.img`):
- **Core OS stack ([nix/rootfs-k2plus.nix](../nix/rootfs-k2plus.nix) & `os/`):** BusyBox 1.37 + Dropbear SSH (`/root/.ssh -> /etc/dropbear`) + internal-TLS `wpa_supplicant`/`iw` + `e2fsprogs` + U-Boot `fw_printenv`/`fw_setenv` + cross-compiled C++/LVGL HelixScreen `v1.1.2` + the single **`~9.1 MiB` fat-LTO Cortex-A7 NEON/VFPv4 static musl `k2bin`** multi-call binary spanning all 12 workspace crates: `k2init` (`PID 1` `s6-svscan` + `s6-svc` + `s6-svstat` + `systemctl` on `CPU0`), unified single-process **`k2host`** (`k2klippy` on isolated `CPU1` at `SCHED_FIFO 50/80` + `mlockall` with `O(1)` 64 KiB `VirtualSdcard` streaming, `SMART_HOME_Z`, `SMART_PRIME_CAL`, and in-process `k2chelper` `Synced PA` / 2-state viscoelastic PA + `k2fast` 7-segment S-curve planner + `k2prtouch` + `k2pa` + `k2vision`, paired via wait-free `ArcSwap` zero-IPC telemetry with `k2raker` Moonraker `API 1.4.0` on `:80`/`:4409`/`:4408`/`:7126` and `k2busd` `SCHED_FIFO 40` on `CPU0`), `k2cam`, and `k2gcode` (**`0` Python, `0` Bash, `0` OpenSSL, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`, `0` `sqlite`**).
- **Lossless A/B coexistence with Phase 1 / Stock:** [os/init](../os/init) isolates writable `/etc` in `/overlay/k2os/{upper,work}` (leaving stock OpenWrt `/overlay/upper` untouched), seeds Dropbear keys & `wpa_supplicant.conf` non-destructively on first boot, mounts `/mnt/UDISK` `noatime,nodiratime,commit=60`, enables `128 MiB` `zstd` `zram0`, and keeps `/tmp`, `/run`, `/var`, and `/tmp/okl-logs` in RAM `tmpfs`.
- **Automated QEMU ARMv7 verification (`nix run '.?submodules=1#qemu-test'`):** [nix/kernel-qemu-arm.nix](../nix/kernel-qemu-arm.nix) + [tests/test_phase3_qemu.py](../tests/test_phase3_qemu.py) boot the actual `29.8 MiB` `rootfs-k2plus.sqfs` on dual-core Cortex-A7 Linux `6.18.64` (`qemu-system-arm -M virt -cpu cortex-a7 -smp 2 -m 512`) and verify **16 end-to-end checks** (Zero-Python single-inode `k2bin` across 12 applets, `k2init` PID 1 supervision & SIGKILL crash respawn, isolated overlay & Phase 1 migration, `zram0`/BBR/`fq`, BusyBox `ip` dual-NIC DHCP, Dropbear SSH key login, `k2raker` `:80`/`:4409`/`:4408` `.gz` `sendfile(2)` Mainsail + `:7126` Moonraker API 1.4.0 + `/webcam/` proxy, `k2klippy` CPU1 pinning + Jinja2 macro AST + `virtual_sdcard` print lifecycle, `fw_setenv`/`fw_printenv` `0x20000` roundtrip, HelixScreen ABI, and reboot persistence).
