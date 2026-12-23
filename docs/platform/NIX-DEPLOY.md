# Nix Build, Workspace & A/B OS Deployment Guide

This repository builds, cross-compiles, verifies, and deploys K2-OpenKlipper OS (`k2os`) and all 10 bare-metal MCU firmwares declaratively via [`flake.nix`](../../flake.nix).

> **Note on submodules:** Evaluate Nix flake commands with `'.?submodules=1'` so the pinned `upstream/mainsail` submodule is included in the flake source.

---

## Repository & Build Architecture

- `upstream/mainsail` — pinned Hark K2 edition of Mainsail (`v2.18.2-hark.3`), built from source via `buildNpmPackage` and pre-compressed into `.gz`-only SquashFS assets (`os/etc/mainsail-meta/`).
- `Cargo.toml` / `Cargo.lock` — unified **21-crate pure-Rust workspace (`~254 kLOC`)** spanning **5 target architectures** via `oxalica/rust-overlay`:
  - **Host multi-call binary (`k2-bins`, 13 crates → single `10.8 MiB` static ARMv7 Cortex-A7 NEON musl `k2bin`):** Linked directly by **`rust-lld` + Rust's self-contained musl `libc.a`** (`-C target-cpu=cortex-a7 -C target-feature=+crt-static -C link-self-contained=yes` — zero C, CMake, or Zig cross-compiler dependencies) and ABI-audited by [`nix/verify-arm-musl.py`](../../nix/verify-arm-musl.py):
    - `k2bin/` — `argv[0]` multi-call dispatcher (`19` names / `12` primary applets sharing one SquashFS inode) + unified single-process `k2host` (`k2bin/src/unified.rs`) combining `k2klippy` (`CPU1`, `SCHED_FIFO 50/80`) with `k2raker` (`CPU0`) and `k2busd` (`CPU0`, `SCHED_FIFO 40`) via wait-free `ArcSwap` zero-IPC telemetry.
    - `k2init/` — pure-Rust `PID 1` supervisor (`s6-svscan`, `signalfd(2)`, per-service cgroups v2, `/dev/watchdog` keepalive) and binary-compatible `s6-svc`, `s6-svstat`, and `systemctl` applets (`~72 KiB` `RssAnon`, `0.00 forks/s`).
    - `k2klippy/` — pure-Rust Klipper host on isolated `CPU1` (`SCHED_FIFO 50/80` + `mlockall`, `eventfd`/`epoll_pwait2`, 7-tag/17-filter Jinja2 AST, `O(1)` 64 KiB `VirtualSdcard`, `SMART_HOME_Z`, `SMART_PRIME_CAL`, predictive thermal FF, closed-loop `SET_FAN_RPM`, `ExtrusionHealthMonitor`), linking `k2chelper`, `k2fast`, `k2prtouch`, `k2pa`, `k2vision`, and `k2busd` in-process.
    - `k2chelper/`, `k2fast/`, & `k2prtouch/` — `#![no_std]` kinematics (`SyncedVe` PA, Carreau + 2-state viscoelastic PA) / `trapq` / `stepcompress` / `serialqueue`, `4,096+` 7-segment S-curve planner & `24 V` CoreXY voltage-ellipse limiter, and NEON `CS1237` + `LIS2DW` DSP.
    - `k2raker/` & `k2gcode/` — pure-Rust Moonraker `API 1.4.0` + `.gz` `sendfile(2)` Hark Mainsail (`:80`/`:4409`/`:4408`/`:7126`), `/webcam/*` WHEP proxy, `/run/k2raker-ui.sock` binary UI IPC, and constant-memory streaming `EXCLUDE_OBJECT` + thumbnail extractor.
    - `k2screen/` — pure-Rust `/dev/fb0` touchscreen UI (`k2screen` + `k2splash`, 4-bit AA Inter 4.1 font atlas, `PWM5` + `simplefb` `TCON0` blanking, Goodix touch).
    - `k2cam/` — zero-copy V4L2 `mmap` H.264 → WebRTC (WHEP) server (`str0m` + self-contained pure-Rust `dimpl`/`RustCrypto` DTLS/SRTP, on-demand USB0 unbind/rebind).
    - `k2busd/` — single-owner `/dev/ttyS5` RS-485 arbiter (`SCHED_FIFO 40` + `mlockall`, zero-`tcdrain` fast I/O, auto `1.25 Mbps ↔ 230.4 kbps` scaling, TX safety guardrails, and 4-family bare-metal DFU CLI).
    - `k2pa/` & `k2vision/` — load-cell rheology + radix-2 FFT Welch PSD input-shaper solver and `20.6 µm/px` NEON coaxial-LED nozzle-camera CV engine.
  - **Bare-metal `#![no_std]` MCU firmware (8 crates → 6 stamped `.bin` images bundled in `/opt/k2-openklipper/firmware/`):**
    - `k2mcu-core/` + `k2mcu-fw/` (`thumbv7em-none-eabi`, verified by [`nix/verify-gd32f303-fw.py`](../../nix/verify-gd32f303-fw.py)) → `k2mcu-main-gd32f303xe.bin` (`k2mc_001_001`) & `k2mcu-noz-gd32f303xb.bin` (`k2nz_001_001`).
    - `k2foc-core/` + `k2foc-fw/` (`riscv32imafc-unknown-none-elf`, verified by [`nix/verify-ch32v303-fw.py`](../../nix/verify-ch32v303-fw.py)) → `k2foc-023-axis.bin` & `k2foc-022-extruder.bin`.
    - `k2belt-core/` + `k2belt-fw/` (`riscv32e-unknown-none-elf` via offline `rv32ec-sysroot`, verified by [`nix/verify-ch32v003-fw.py`](../../nix/verify-ch32v003-fw.py)) → `k2belt-ch32v003.bin` (`k2b0_023_002`).
    - `k2rfid-core/` + `k2rfid-fw/` (`thumbv8m.base-none-eabi`, verified by [`nix/verify-gd32e230-fw.py`](../../nix/verify-gd32e230-fw.py)) → `k2rfid-gd32e230.bin` (`k2r0_010_003`).
- `kernel/`, `patches/kernel/`, & `nix/kernel-k2plus.nix` — cross-compiled monolithic Thumb-2 mainline Linux `6.18.64-k2plus` (`4.64 MiB` `zImage`, `4.70 MiB` `boot-slotA.img` / `boot-slotB.img`, `10,056 KiB` OP-TEE margin).
- `os/` & `nix/rootfs-k2plus.nix` — **`13.25 MiB`** `zstd -19` SquashFS OS (`34 MiB` raw, `13` `/nix/store` paths, bundled 6 MCU firmwares + `/usr/bin/k2-flash-fleet`).
- `nix/usb-ota-img.nix` & `nix/mk-usb-ota.py` — **`22.65 MiB`** Creality USB-stick `swupdate` `.img` (`CR0CN240110C10_R_202612090000_ota_img_V1.2.0.0.img`, default flake package).
- `nix/deploy-os.py`, `nix/check-printer.py`, & `tests/test_phase3_qemu.py` — atomic inactive-slot A/B OS deployer, read-only printer auditor, and `16`-check ARMv7 QEMU integration suite.

---

## Common Commands

```bash
# Run full CI verification (590 Rust tests, 94 Python/OS/kernel/OTA/SysML tests,
# 4 bare-metal firmware ELF/CRC verifiers, and shellcheck)
nix flake check '.?submodules=1'

# Boot the real 13.25 MiB SquashFS + Linux 6.18.64 in QEMU (16 end-to-end checks)
nix run '.?submodules=1#qemu-test'

# Check Rust + Python test coverage against tests/coverage-baseline.json
nix run '.?submodules=1#coverage' -- --check

# Build individual artifacts
nix build '.?submodules=1#usb-ota-img'     # 22.65 MiB Creality USB-stick swupdate .img (default)
nix build '.?submodules=1#rootfs-k2plus'   # 13.25 MiB Zero-Python Pure-Rust zstd SquashFS OS
nix build '.?submodules=1#kernel-k2plus'   # Mainline 6.18.64-k2plus (boot-slotA/B.img + zImage + DTBs)
nix build '.?submodules=1#k2-bins'         # 10.8 MiB static ARMv7 Cortex-A7 NEON musl k2bin
nix build '.?submodules=1#k2mcu-fw'        # GD32F303 mcu & nozzle_mcu stamped firmware images
nix build '.?submodules=1#k2foc-fw'        # CH32V303 023 axis & 022 extruder FOC firmware images
nix build '.?submodules=1#k2belt-fw'       # CH32V003 RV32EC auto belt tensioner firmware image
nix build '.?submodules=1#k2rfid-fw'       # GD32E230 Cortex-M23 side-spool RFID firmware image
nix build '.?submodules=1#mainsail'        # Hark Mainsail (.gz-only bundle)
nix build '.?submodules=1#bundle'          # Assembled /opt/k2-openklipper runtime tree
```

### Live Printer Audit, A/B OS Deploy & 10-MCU Fleet Flash

```bash
export K2_PASSWORD='<root-password>'       # omit if using SSH key auth

# Read-only health & A/B slot audit
nix run '.?submodules=1#check-printer' -- --host <PRINTER-IP>

# Dry-run preview (always targets the INACTIVE A/B slot)
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP> --dry-run

# Flash inactive slot, verify page-cache-dropped eMMC MD5, arm unquoted one-shot trial, reboot & verify
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP>

# Persist boot_normal to the verified active slot (previous slot stays boot_safe fallback)
nix run '.?submodules=1#deploy-os' -- --host <PRINTER-IP> --persist-only

# On the printer (idle & cold < 48 C): audit and update any stale bare-metal MCUs (~26 s)
ssh root@<PRINTER-IP> 'k2-flash-fleet --status'
ssh root@<PRINTER-IP> 'k2-flash-fleet --execute --only stale'
```

---

## Native Rust Multi-Call Binary (`k2bin`)

Every host daemon and CLI applet shares one static ARMv7 musl ELF inode (`/opt/k2-openklipper/k2bin/k2bin`), dispatching `19` `argv[0]` names (`12` primary applets + compatibility aliases):

| Applet (`argv[0]` symlink → `k2bin`) | Role on K2OS |
| :--- | :--- |
| `/bin/k2init`, `/bin/s6-svscan`, `/bin/s6-svc`, `/bin/s6-svstat`, `/usr/bin/systemctl` | `k2init` `PID 1` supervisor (`signalfd`, cgroups v2, `/dev/watchdog`, `CPU0`, `~72 KiB` `RssAnon`) |
| `/usr/bin/k2host` *(aliased by `klipper` & `moonraker` services)* | Unified single-process runtime: `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`) + `k2raker` (`CPU0`, `:80`/`:4409`/`:4408`/`:7126`) + `k2busd` (`CPU0`, `SCHED_FIFO 40`) via wait-free `ArcSwap` |
| `/usr/bin/k2screen`, `/usr/bin/k2splash` | Pure-Rust `/dev/fb0` touchscreen appliance UI (`Inter 4.1`, `PWM5` + `TCON0` blanking) & early boot splash (`CPU0`) |
| `/usr/bin/k2cam` | On-demand V4L2 H.264 → pure-Rust WebRTC (WHEP) + `/webcam/snapshot.h264` (`CPU0`, `127.0.0.1:8080`, USB0 unbind/rebind) |
| `/usr/bin/k2busd`, `/usr/bin/k2klippy`, `/usr/bin/k2raker` | Standalone / CLI entrypoints (`k2busd ctl ...` / `k2busd dfu ...`) |
| `/usr/bin/k2gcode`, `/usr/bin/preprocess-cancellation`, `/usr/bin/k2pa`, `/usr/bin/k2vision` | Streaming G-code preprocessor, rheology/shaper solver, and nozzle-camera CV CLI applets (also linked in-process) |

> [!IMPORTANT]
> `/dev/ttyS5` must only ever have one owner. On K2OS, `k2host` owns `/dev/ttyS5` via its `CPU0` `SCHED_FIFO 40` `k2busd` thread (`K2BusdInProcessTransport` for `k2klippy` + `/var/run/k2busd.sock` for `k2busd ctl`). Stop `k2host` before running raw DFU commands (automated by `k2-flash-fleet` and `k2-flash-mcu`).

```bash
nix develop                         # devShell with Rust (all 5 targets), cargo-llvm-cov, shellcheck, qemu, etc.
cargo test --workspace              # fast host iteration across all 21 crates (590 tests)
nix build '.?submodules=1#k2-bins'  # cross-compile + ABI-verify static ARMv7 musl k2bin
```

---

## Manual Kernel A/B Flashing & U-Boot Quoting Rule

`deploy-os` automates inactive-slot flashing, eMMC readback MD5 verification, and one-shot U-Boot trial arming. If flashing a kernel manually, never overwrite the fallback slot and always verify readback MD5:

```sh
dd if=/tmp/boot-slotA.img of=/dev/by-name/bootA bs=65536 conv=fsync
head -c "$(stat -c%s /tmp/boot-slotA.img)" /dev/by-name/bootA | md5sum

fw_setenv bootdelay 2
fw_setenv boot_safe 'sunxi_flash read 43000000 bootB;bootm 43000000'

# Arm ONE-SHOT trial (auto-reverts to boot_safe in U-Boot before bootm):
EXPECTED='setenv boot_normal run boot_safe;saveenv;sunxi_flash read 43000000 bootA;bootm 43000000'
fw_setenv boot_normal "$EXPECTED"
test "$(fw_printenv -n boot_normal)" = "$EXPECTED"

# Once verified live, persist bootA (bootB remains intact fallback):
PERSIST='sunxi_flash read 43000000 bootA;bootm 43000000'
fw_setenv boot_normal "$PERSIST"
test "$(fw_printenv -n boot_normal)" = "$PERSIST"
```

> [!CAUTION]
> **Never put double quotes (`"`) inside `boot_normal`!** Creality's U-Boot `2018.07` uses `cli_simple_parse_line` (no Hush quote stripping); embedded quotes break auto-boot. Always compare `fw_printenv -n boot_normal` byte-for-byte before rebooting.

See [HARDWARE-AND-OS.md](HARDWARE-AND-OS.md) for the live hardware inventory, eMMC partition map, kernel patches, and SquashFS layout.

---

## Updating `upstream/mainsail` & Regenerating K2 Plus Config

- **Mainsail submodule:**
  1. Advance `upstream/mainsail` (`git -C upstream/mainsail checkout <commit>`).
  2. Recompute `npmDepsHash` with `prefetch-npm-deps upstream/mainsail/package-lock.json` and update [`flake.nix`](../../flake.nix) + `os/etc/mainsail-meta/`.
  3. Verify with `nix flake check '.?submodules=1'` and `nix run '.?submodules=1#qemu-test'`.
- **Generated K2 Plus config:** Never hand-edit [`config/mainline_stage2_k2plus.cfg`](../../config/mainline_stage2_k2plus.cfg). Edit [`config/mainline_stage2.cfg`](../../config/mainline_stage2.cfg) and/or [`tools/k2plus/make_k2plus_cfg.py`](../../tools/k2plus/make_k2plus_cfg.py) and run `python3 tools/k2plus/make_k2plus_cfg.py`.
