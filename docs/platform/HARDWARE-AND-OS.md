# K2 Plus Hardware, Mainline Linux `6.18` Kernel & K2OS Architecture

Hardware inventory gathered directly from a live **Creality K2 Plus (`F008`, board `CR0CN240319C13`)**, paired with the architecture of our custom **mainline Linux `6.18.64-k2plus` LTS kernel** and **`13.25 MiB` Zero-Python Pure-Rust SquashFS OS (`k2os`)**.

> All private identifiers (serial numbers, MAC addresses, Wi-Fi credentials) are omitted. For the 10 sub-board MCUs (`GD32F303`, `CH32V303`, `CH32V003`, `GD32E230`), see [`../firmware/`](../firmware).

---

## 1. Live Host Hardware Inventory (K2 Plus `F008` / `CR0CN240319C13`)

### SoC, CPU, Thermal & RAM

| Property | Measured Value |
| :--- | :--- |
| **SoC** | Allwinner **T113-i** (`sun8iw20p1`), dual-core ARMv7-A Cortex-A7 (`0x41` / `0xc07` r0p5, NEON, VFPv4-D32, IDIV, LPAE — compiled with `-C target-cpu=cortex-a7`) |
| **CPU frequencies (DVFS)** | **`288 / 480 / 720 / 912 / 1008 / 1104 / 1200 MHz`** (`performance` @ `1200 MHz` while active; automatically caps `scaling_max_freq` to **`288 MHz @ 0.90 V`** hardware minimum on `[idle_timeout]` / `POWER_SAVE` with zero `schedutil` RT-wakeup thrashing) |
| **CPU voltage regulator** | `vdd-cpu` via `PWM7` (`PD22`, `sun20i-pwm` + `pwm-regulator`, `0.80–1.15 V`) |
| **Thermal sensor** | `thermal_zone0` (`allwinner,sun20i-d1-ths`, `~30.5 °C` idle / `~37 °C` post-print, `80 °C` passive throttling) |
| **RAM** | **512 MiB DDR3L** (`memory@40000000`, `0x20000000`; `CONFIG_HIGHMEM=n` pure lowmem, `cma=4M`, `128 MiB` `LZ4` `zram0` swap) |
| **Live RAM headroom** | Full Zero-Python K2OS (`k2init` + unified `k2host` `~49 MiB` `mlockall` RSS + `k2screen` + `k2cam`): **`~387–399 MiB` (`> 80%`) free** during active printing (`0` swap used) |
| **Coprocessors** | HiFi4 DSP (`dsp0`) + C906 RISC-V (`rvA`/`rvB`) present on die, unused and clock-gated by K2OS |

### eMMC Storage & A/B Partition Table

Onboard flash is a 32 GB SanDisk/WD eMMC (`DV4032`, `manfid=0x45`, `mmcblk0`, `29.12 GiB`), GPT-partitioned with full dual A/B slots:

| Device | `/dev/by-name/` | Size (KiB) | Size (MiB / GiB) | Format / Role |
| :--- | :--- | ---: | ---: | :--- |
| `mmcblk0p1` | `boot-resource` | 8,192 | 8 MiB | Allwinner boot splash/assets |
| `mmcblk0p2` | `env` | 1,024 | 1 MiB | U-Boot env (`0x20000` bytes) |
| `mmcblk0p3` | `env-redund` | 1,024 | 1 MiB | Redundant U-Boot env (`0x20000` bytes) |
| `mmcblk0p4` | `bootA` | 16,384 | **16 MiB** | Slot A kernel (Android `bootimg` v2; K2OS `4.70 MiB`) |
| `mmcblk0p5` | `bootB` | 16,384 | **16 MiB** | Slot B kernel (Android `bootimg` v2; K2OS `4.70 MiB`) |
| `mmcblk0p6` | `rootfsA` | 307,200 | **300 MiB** | Slot A read-only SquashFS (K2OS `13.25 MiB` vs stock `132.5 MiB`) |
| `mmcblk0p7` | `rootfsB` | 307,200 | **300 MiB** | Slot B read-only SquashFS |
| `mmcblk0p8` | `dsp0` | 1,024 | 1 MiB | ELF32 DSP image |
| `mmcblk0p9` | `private` | 16,384 | 16 MiB | Factory/board private data |
| `mmcblk0p10` | `rootfs_data` | 262,144 | **256 MiB** | ext4 writable `/overlay` (K2OS uses isolated `/overlay/k2os/{upper,work}`) |
| `mmcblk0p11` | `rvA` | 32,768 | 32 MiB | ELF64 RISC-V slot A |
| `mmcblk0p12` | `rvB` | 32,768 | 32 MiB | ELF64 RISC-V slot B |
| `mmcblk0p13` | `rv_data` | 65,536 | 64 MiB | RISC-V data |
| `mmcblk0p14` | `UDISK` | 29,430,767 | **28.07 GiB** | ext4 `/mnt/UDISK` (`27.5 GiB` usable; `noatime,nodiratime,commit=60`) |

### Boot Chain & Recovery

- **Bootloader:** Allwinner TOC1 (`sunxi-package`, `1,294,336 B`) bundling `U-Boot 2018.07`, `OP-TEE` (resident at `0x41900000`), and factory DTB. Neither USB `.img` nor `deploy-os` ever modifies bootloader flash.
- **OTA Updater:** Stock `Swupdate v2019.11.0`, SVR4 CRC CPIO (`070702`), verified by `cpio_item_md5` — accepts K2-OpenKlipper's `22.65 MiB` USB `.img` natively from stock Creality OS.
- **Boot command:** `sunxi_flash read 43000000 ${boot_partition}; bootm 43000000` with `boot_partition=bootA|bootB` and `root_partition=rootfsA|rootfsB` in redundant U-Boot env (`/etc/fw_env.config`: `env` + `env-redund`).
- **Hardware recovery paths:**
  1. **UART0 (`ttyS0`, `115200`) + `bootdelay=2`** (enabled automatically by `deploy-os` and `mk-usb-ota.py`): interrupt U-Boot and flip back to `boot_safe`.
  2. **Hardware FEL mode:** physical **FEL** + **RST** buttons on the T113-i board + USB (`VID 1f3a:PID efe8`, `sunxi-fel`).

> [!CAUTION]
> **Creality U-Boot `cli_simple` Quoting Rule:** Creality's U-Boot `2018.07` has no Hush parser — `cli_simple_parse_line` splits on whitespace and **does not strip `"`**. **Never** embed double quotes inside `boot_normal`. Always verify byte-for-byte via `fw_printenv -n boot_normal` before rebooting:
> - **Safe fallback (`boot_safe`):** `sunxi_flash read 43000000 bootB;bootm 43000000`
> - **One-shot trial of `bootA`:** `setenv boot_normal run boot_safe;saveenv;sunxi_flash read 43000000 bootA;bootm 43000000`
> - **Persistent `bootA`:** `sunxi_flash read 43000000 bootA;bootm 43000000`

### Peripherals & Mainline Linux `6.18.64-k2plus` Driver Matrix

| Subsystem | Live Hardware | Stock (`5.4.61`) | Mainline Linux `6.18.64-k2plus` Status |
| :--- | :--- | :--- | :--- |
| **Display** | GalaxyCore `gc9503cv_ue_480_800` (`480×800` 24-bit RGB, 9-bit SPI init by U-Boot) | `disp2_sunxi` | **Live-verified:** `simple-framebuffer` handoff (`0x5c91f000`, `480×800×32`) + **`PWM5` (`PF6`) backlight (`0..255`, `PF0` enable)** + **`simplefb` `.fb_blank` (`0004` patch)** quiescing Allwinner `TCON0` and gating display clocks (`pll-video0-4x`, `tcon-lcd0`, `DE2`, `DPSS`) on `k2screen` sleep |
| **Touchscreen** | Goodix GT9xx on I2C3 (`2502c00.twi`, `0x14`, `PE14` reset, `PE15` IRQ) | `gt9xxnew_ts.ko` | **Live-verified:** mainline `CONFIG_TOUCHSCREEN_GOODIX=y` (`Goodix-TS 1-0014`, ID `911`; zero out-of-tree modules) |
| **Wi-Fi** | Broadcom `BCM43456` / `AP6256` SDIO (`02d0:a9bf` on `mmc1`, `PG15` `REG_ON`, `PG10` wake, `PG16` power) | `bcmdhd.ko` + factory `fw_bcm43456c5_ag.bin` | **Live-verified:** `brcmfmac` + `mmc-pwrseq-simple` (SDR25 `50 MHz`, CLM `brcm,ccode-map`, **`0003` patch capping 5 GHz `bw_cap=VHT40` (`150 Mbps`)** fixing `80 MHz` Wi-Fi 6/7 Auth TX failure, `roamoff=1`, built-in `wireless-regdb`, `PG14` `bt-rst` hog, idle 802.11 power save, dual-NIC policy routing) |
| **Ethernet** | Realtek `RTL8201F` (`0x001cc816`, RMII @ `4500000.eth`, `PE11` `phy-rst`) | `sunxi-gmac` | **Live-verified:** `dwmac-sun8i` + `realtek` PHY (`CLK_EMAC_25M` `pclk`, `93 Mbps` / `11.1 MiB/s` wired TCP, `PE11` warm-reboot reset timing); `net-eth0` automatically powers down (`BMCR_PDOWN`) and unbinds `4500000.ethernet` when unplugged with `wlan0` active (override: `/etc/k2-eth0-always-up`) |
| **eMMC** | `4022000.sdmmc` (`sdc2`, 4-bit 1.8 V DDR52) | `sunxi-mmc` | **Live-verified:** `allwinner,sun20i-d1-mmc` (`30.5 MiB/s` `fsync` write) |
| **UARTs** | `ttyS0` (console), `ttyS2` (`mcu`), `ttyS3` (`nozzle_mcu`), `ttyS5` (RS-485 servos/tensioners/RFID/CFS) | `sunxi-uart` (`230.4k`) | **Live-verified:** `8250_dw` with `APB1` locked to **`100.000 MHz`** → exact **`0.000%` error** at **`1,250,000` / `625,000` bps** (`ttyS2`/`ttyS3` IRQ pinned to `CPU1`, `ASYNC_LOW_LATENCY`; `ttyS5` on `CPU0`) |
| **USB & Cameras** | `ehci0`: Chamber cam `1d6c:0103` (H.264 UVC → `/dev/v4l/by-id/main-video0`). `ehci1`: Hub `05e3:0610` (`PF5`) → Nozzle cam `32e6:9221` (`PF2` power-gated → `/dev/v4l/by-id/sub-video*`). | `sunxi-ehci/ohci`, `uvcvideo` | **Live-verified:** `ehci-platform`/`ohci-platform`, `uvcvideo`, `cdc_acm`/`usbserial`, USB-Ethernet. `k2cam` unbinds `4101000.usb`/`4101400.usb` when idle (cutting `PF3` `usb0-vbus` and USB0 clocks) and rebinds on demand; BusyBox `mdev` (`/usr/libexec/k2-v4l-hotplug`) creates persistent V4L symlinks |
| **PWM & DVFS** | `PWM5` (`PF6` backlight, `10 kHz`), `PWM7` (`PD22` `vdd-cpu`, `200 kHz`) | `sunxi-pwm` | **Live-verified** via `0001` (`cpux` PLL bypass notifier) + `0002` (`pwm-sun20i`) patches: `288–1200 MHz` `cpufreq-dt` + `/sys/class/backlight/backlight` |
| **Crypto / TRNG** | T113-i Crypto Engine (`3040000.crypto`) | `sunxi-ce` | **Live-verified:** `CONFIG_CRYPTO_DEV_SUN8I_CE=y` (`_HASH` + `_TRNG`) + NEON AES |
| **Thermal** | On-die T113-i sensor (`2009400.thermal-sensor` + SID cal) | `sunxi_ths` | **Live-verified:** `CONFIG_SUN8I_THERMAL=y` (`allwinner,sun20i-d1-ths`) |

### Display Timings (`lcd0@5461000`)

- Resolution: `480 × 800` (`56 mm × 93 mm`, `32 bpp`, stride `1920`, virtual `480 × 1600` double-buffered)
- Interface: parallel RGB (`dclk = 25 MHz`, `ht = 510`, `vt = 844`, `~58 Hz`, `de_rate = 300 MHz`)
- Backlight: `PWM5` @ `10 kHz` (active-low) + enable GPIO `PF0`; 9-bit SPI/reset GPIOs: `PE13`, `PB9..PB12`

### Complete Active GPIO Map (`sunxi` bank × 32 + pin)

| Linux GPIO | Pin | Direction / State | Function |
| ---: | :--- | :--- | :--- |
| 139 | `PE11` | `out hi` | Ethernet PHY reset (`phy-rst`) |
| 140 | `PE12` | `out lo` (active-low on) | MCU / 24 V sub-board power rail enable |
| 142 | `PE14` | `out hi` | Goodix touchscreen wakeup/reset |
| 143 | `PE15` | `in hi IRQ` | Goodix touchscreen interrupt |
| 160 | `PF0` | `out` | LCD backlight enable (`lcd_bl_en`) |
| 161 | `PF1` | `out` (active-low on) | Chamber cam 5 V power (reserved) |
| 162 | `PF2` | `out hi` (`0`=on, `1`=off) | Nozzle cam 5 V power (RAII-gated by `k2vision` / `k2klippy`) |
| 163 | `PF3` | `out lo` (active-low) | `usb0-vbus` regulator (cut when `k2cam` unbinds USB0) |
| 165 | `PF5` | `out lo` (`0`=run, `1`=reset) | USB 2.0 Hub reset |
| 198 | `PG6` | `out lo` | Status LED (`sys-led`, heartbeat disabled in idle standby) |
| 199 | `PG7` | `in hi IRQ` | USB0 OTG ID (`otg_id`) |
| 202 | `PG10` | `in lo IRQ` | Wi-Fi host wake (`wlan_hostwake`) |
| 206 | `PG14` | `out lo` | Bluetooth reset (`bt_rst` hog, held in reset) |
| 207 | `PG15` | `out hi` | Wi-Fi `REG_ON` (`wlan_regon`) |
| 208 | `PG16` | `out hi` | RFKILL / Wi-Fi power (`power_en`) |
| 210 | `PG18` | `out lo` (`0`=on, `1`=off) | USB UDISK port 5 V enable |

---

## 2. Stock `1.1.8.0` RootFS Bloat vs. `k2os` (`13.25 MiB`)

Stock Creality `1.1.8.0` ships a **`380.12 MiB` raw (`132.50 MiB` gzip)** OpenWrt rootfs on an ancient `5.4.61` kernel (missing cgroups, namespaces, zram, ZSTD SquashFS, and seccomp), where **> 220 MiB (~60%)** is unused Creality bloat:

| Stock Category | Uncompressed Size | Replaced in `k2os` By |
| :--- | ---: | :--- |
| `/usr/share/klipper/gcodes` (12 printer models' sample gcodes) | `122.28 MiB` | Removed |
| Creality daemons + cloud libs + `libopencv_*` (`display-server`, `master-server`, `yolo_attention`, Aliyun/MQTT) | `50.40 MiB` | Pure-Rust `k2bin` (`k2host`, `k2screen`, `k2vision`) |
| `ffmpeg` + `libav*` + `libx264` + `libfdk-aac` | `14.19 MiB` | Pure-Rust V4L2 H.264 `k2cam` (`236 KiB` `RssAnon`) |
| `/usr/lib/yolov5/` neural weights | `13.36 MiB` | Classical pure-Rust CV (`k2vision`) |
| `/usr/share/fluidd/` | `11.90 MiB` | `.gz`-only Hark Mainsail (`sendfile(2)`) |
| Stock Python 3.9 Klipper + Moonraker + CJK UI assets/fonts | `~35+ MiB` | Zero Python, zero `libstdc++`, 4-bit AA Inter 4.1 atlas |
| **Total OS RootFS** | **`380.12 MiB` raw (`132.50 MiB` gzip)** | **`34 MiB` raw (`13.25 MiB` `zstd -19`, `10×` smaller)** |

---

## 3. Custom Mainline Linux `6.18.64-k2plus` LTS Kernel

Built declaratively via [`nix/kernel-k2plus.nix`](../../nix/kernel-k2plus.nix), [`kernel/k2plus.config`](../../kernel/k2plus.config), [`kernel/sun8i-t113i-creality-k2plus.dts`](../../kernel/sun8i-t113i-creality-k2plus.dts), [`kernel/mkbootimg.py`](../../kernel/mkbootimg.py), and five minimal zero-fuzz patches in [`patches/kernel/`](../../patches/kernel):

- **Compact, Fast Cortex-A7 Monolithic Image (`CONFIG_MODULES=n`):** Compiled with `CONFIG_THUMB2_KERNEL=y`, `CONFIG_LD_DEAD_CODE_DATA_ELIMINATION=y`, `KCFLAGS="-mtune=cortex-a7"`, `CONFIG_KERNEL_LZ4=y`, and `CONFIG_CACHE_L2X0=n` (eliminating out-of-line `OUTER_CACHE_SYNC` barriers on every `mb()`/`writel()`). Result: **`4.64 MiB` `zImage`** (`4.70 MiB` `boot-slotA/B.img`), **`9.48 MiB` runtime `vmlinux_mem`**, and **`10,056 KiB` safety margin below stock OP-TEE (`0x41900000`)** — enforced automatically at build time alongside 100% Kconfig directive verification.
- **Hard Real-Time Core Isolation:** `CONFIG_PREEMPT=y`, `CONFIG_HZ_250=y`, `CONFIG_NO_HZ_IDLE=y`, `CONFIG_NR_CPUS=2`, `CONFIG_RCU_NOCB_CPU=y`, `CONFIG_RCU_BOOST=y`, `CONFIG_HIGHMEM=n`, and bootargs `irqaffinity=0 rcu_nocbs=1 cma=4M` keep `CPU1` free of RCU callbacks and non-MCU interrupts.
- **Modern Subsystems:** cgroups v2 (`CGROUPS` + `CGROUP_PIDS` for `k2init` per-service `pids.max` and atomic `cgroup.kill`), namespaces, `SECCOMP`, **`128 MiB` `LZ4` `zram0`**, ZSTD SquashFS (`DECOMP_MULTI_PERCPU`), OverlayFS, `TCP_CONG_BBR` + `fq`, WireGuard, `mDNS` multicast, dual-NIC policy routing (`IP_MULTIPLE_TABLES`), USB-serial/USB-Ethernet, `sun8i-ce` HW crypto/TRNG, and `sun8i-thermal`.
- **Five Kernel Patches ([`patches/kernel/`](../../patches/kernel)):**
  1. `0001-clk-sunxi-ng-d1-reparent-cpux-during-pll-change.patch` — safe `cpux` PLL-bypass clock notifier enabling glitch-free `288–1200 MHz` DVFS.
  2. `0002-pwm-sun20i-add-d1-t113-pwm-driver.patch` — 8-channel T113-i PWM controller (`PWM7` `vdd-cpu` regulator + `PWM5` LCD backlight).
  3. `0003-wifi-brcmfmac-bcm43456-cap-5g-bw40-and-sysfs-params.patch` — caps `BCM43456` 5 GHz `bw_cap` to `VHT40` (`150 Mbps`), eliminating `80 MHz` channel-context Auth TX failures on Wi-Fi 6/7 APs.
  4. `0004-fbdev-simplefb-blank-clocks-and-sunxi-tcon.patch` — adds `.fb_blank` to `simplefb` to quiesce Allwinner `TCON0` and gate DT display clocks on `k2screen` sleep, allowing `clk_ignore_unused` to be removed from bootargs so unused boot PLLs power down cleanly.
  5. `0005-arm-psci-use-secondary_startup_arm-for-thumb2.patch` — routes `psci_boot_secondary()` through the ARM-mode `secondary_startup_arm` trampoline so stock Allwinner T113-i OP-TEE (which enters CPU1 in 32-bit ARM state ignoring bit 0) brings CPU1 online cleanly under `CONFIG_THUMB2_KERNEL=y`.

---

## 4. Immutable Zero-Python SquashFS OS (`k2os`)

Built by [`nix/rootfs-k2plus.nix`](../../nix/rootfs-k2plus.nix) and [`os/`](../../os):

- **Minimal Runtime Closure (`13.25 MiB` `zstd -19` SquashFS / `34 MiB` raw / `13` `/nix/store` paths):** BusyBox 1.37 + Dropbear SSH (`/root/.ssh -> /etc/dropbear`, `$5$`/`$1$` shadow compatible) + internal-TLS `wpa_supplicant`/`iw` + slim `e2fsprogs` + U-Boot `fw_printenv`/`fw_setenv` + slim IANA `zoneinfo` + `.gz`-only Hark Mainsail + **`10.8 MiB` static ARMv7 musl `k2bin`** + **all 6 stamped bare-metal MCU firmware binaries** (`/opt/k2-openklipper/firmware/` + `/usr/bin/k2-flash-fleet` & `/usr/bin/k2-flash-mcu`). Build-time Python audits reject any banned bloat (`python`, `bash`, `openssl`, `libstdc++`, `nginx`, `sqlite`, `s6`, `iproute2`), dangling symlink, or missing ELF `DT_NEEDED`.
- **Unified Process Supervision & Runtime:** [`os/init`](../../os/init) mounts `/overlay/k2os/{upper,work}` (leaving stock `/overlay/upper` untouched), seeds Wi-Fi/SSH/password/timezone on first boot, enables `128 MiB` `LZ4` `zram0`, keeps `/run`, `/tmp`, `/var`, and `/tmp/okl-logs` in RAM `tmpfs` (`0` idle eMMC writes/s), and `exec`s pure-Rust `k2init` as `PID 1` (`signalfd(2)`, per-service cgroups v2, `/dev/watchdog` keepalive). `k2host` runs `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`, `eventfd`/`epoll_pwait2`) paired via wait-free `ArcSwap` with `k2raker` and `k2busd` (`CPU0`, `SCHED_FIFO 40`), alongside `k2screen`, `k2cam`, `dropbear`, `net-wlan0`, `net-eth0`, and `ntpd`.
- **Full-System ARMv7 QEMU Verification:** `nix run '.?submodules=1#qemu-test'` boots the real `13.25 MiB` SquashFS on dual-core Cortex-A7 Linux `6.18.64` (`qemu-system-arm -M virt -cpu cortex-a7 -smp 2 -m 512`) and validates **16 end-to-end checks** ([`tests/test_phase3_qemu.py`](../../tests/test_phase3_qemu.py)).
