# Nix Build, Submodules & A/B OS Deployment Guide

This repository builds, cross-compiles, tests, and deploys K2-OpenKlipper OS (`k2os`) declaratively via [flake.nix](../flake.nix).

> **Note on submodules:** Evaluate Nix flake commands with `'.?submodules=1'` so pinned upstream submodules (`upstream/klipper`, `upstream/mainsail`) are included in the flake source.

## Repository Architecture

- `upstream/klipper` — pinned upstream Klipper submodule (`d7cea5bb`, used as reference oracle by the `593` parity unit tests)
- `upstream/mainsail` — pinned Hark K2 Mainsail submodule (`v2.18.2-hark.3`), built from source via `buildNpmPackage` and pre-compressed into `.gz`-only SquashFS assets
- `patches/klipper/` & `k2-extras/` — reference Python parity specifications verified against `upstream/klipper` during `checks.<sys>.unit-tests`
- `Cargo.toml` / `Cargo.lock` — unified **12-crate pure-Rust workspace** cross-compiled in `k2-bins` (`-C target-cpu=cortex-a7`, `-mcpu=cortex_a7 -mfpu=neon-vfpv4`, fat LTO) into the single **`~9.0 MiB` static ARMv7 musl multi-call binary `k2bin`** via `oxalica/rust-overlay` + `zig cc`:
  - `k2bin/` — `argv[0]` multi-call dispatcher for all runtime applets (`k2host`, `s6-svscan`, `s6-svc`, `s6-svstat`, `systemctl`, `k2init`, `k2klippy`, `k2raker`, `k2cam`, `k2busd`, `k2gcode`, `k2pa`, `k2vision`, plus `preprocess-cancellation`) sharing one SquashFS inode; `k2bin/src/unified.rs` implements the unified single-process **`k2host`** runtime combining `k2klippy` (`CPU1`, `SCHED_FIFO 50/80`) with `k2raker` (`CPU0`) and `k2busd` (`CPU0`, `SCHED_FIFO 40`) via wait-free `ArcSwap` zero-IPC telemetry
  - `k2init/` — pure-Rust `PID 1` service supervisor (`s6-svscan`) and binary-compatible `s6-svc`, `s6-svstat`, and `systemctl` applets (`0` `skalibs`/`execline` dependency)
  - `k2klippy/` — pure-Rust Klipper host on isolated `CPU1` (`SCHED_FIFO 50/80` + `mlockall`), 7-tag/17-filter Jinja2 macro AST compiler, bounded `O(1)` 64 KiB `VirtualSdcard` streaming, `SMART_HOME_Z` warm fast-homing (`~9.8–15.0 s`), `SMART_PRIME_CAL`, predictive thermal feedforward, and `ExtrusionHealthMonitor`, linking `k2chelper`, `k2fast`, `k2prtouch`, `k2pa`, `k2vision`, and `k2busd` natively in-process
  - `k2chelper/`, `k2fast/`, & `k2prtouch/` — `#![no_std]` kinematics (`Synced PA` + 2-state viscoelastic PA) / `trapq` (`MoveRing` auto-compaction) / `stepcompress` / `serialqueue`, `4,096`+ auto-growing 7-segment S-curve planner & arc-coalescing/exclude-object fastpath, and NEON-accelerated HX711 load-cell + 1600 Hz `lis2dw` DSP
  - `k2raker/` — pure-Rust Moonraker `v0.9.3` (`API 1.4.0`) + web server on `CPU0` (`~6.1 MiB` RSS): HTTP/WebSocket JSON-RPC on `:7126`, `.gz`-only zero-copy `sendfile(2)` Hark Mainsail on **`:80`, `:4409`, and `:4408`**, `/webcam/*` WHEP proxy to `k2cam`, and `POSIX_FADV_DONTNEED` streaming hygiene (`0` Python, `0` `nginx`, `0` `sqlite`)
  - `k2gcode/` — constant-memory streaming G-code object preprocessor (`EXCLUDE_OBJECT_DEFINE`), slicer metadata parser, and `.thumbs/` extractor linked into `k2raker`
  - `k2cam/` — V4L2 `mmap` H.264 → WebRTC (WHEP) camera daemon (`str0m` + `dimpl`)
  - `k2busd/` — RS485 motor/CFS bus daemon owning `/dev/ttyS5` (`SCHED_FIFO 40` + `mlockall`, CRC-8 framing, TX safety guardrails) over `/var/run/k2busd.sock`
  - `k2pa/` & `k2vision/` — load-cell pressure-advance + radix-2 FFT Welch PSD input-shaper solver and Cortex-A7 NEON `vld3.8` nozzle-camera optical calibration engine
- `kernel/` (`sun8i-t113i-creality-k2plus.dts`, `k2plus.config`, `mkbootimg.py`), `patches/kernel/` (`cpux` PLL bypass, `pwm-sun20i`, and `brcmfmac` BCM43456 VHT40 cap), & `nix/kernel-k2plus.nix` — cross-compiled monolithic mainline Linux `6.18.64-k2plus` LTS kernel (`CONFIG_RCU_NOCB_CPU=y`, `irqaffinity=0 rcu_nocbs=1`, LZ4, `1200 MHz` DVFS, PWM5 backlight, `RTL8201F` warm-reboot reset timing, `sun8i-ce` crypto, dual-NIC policy routing, BBR + `fq`, WireGuard) compiled once and packaged into both `boot-slotA.img` (`root=/dev/mmcblk0p6`) and `boot-slotB.img` (`root=/dev/mmcblk0p7`)
- `os/` (`init`, `bin/`, `etc/`, `s6/services/`), `nix/helixscreen.nix`, & `nix/rootfs-k2plus.nix` — **`29.8 MiB`** declarative Zero-Python ARMv7 `zstd -19` SquashFS OS (`14` `/nix/store` paths: BusyBox + `k2bin` (`k2init`/`k2klippy`/`k2raker`/`k2cam`/`k2busd`/CLI applets) + Dropbear + `.gz`-only Hark Mainsail + HelixScreen `v1.1.2` + internal-TLS `wpa_supplicant` + isolated `/overlay/k2os/upper`)
- `nix/usb-ota-img.nix` & `nix/mk-usb-ota.py` — Creality USB-stick `swupdate` `.img` builder (`CR0CN240110C10_R_*_ota_img_V1.2.0.0.img`, **`42.5 MiB`**, default flake package) for zero-SSH installation directly from the stock Creality touchscreen
- `nix/deploy-os.py`, `nix/check-printer.py`, & `tests/test_phase3_qemu.py` — atomic inactive-slot A/B OS deployer (`deploy-os`), read-only printer auditor (`check-printer`), and automated **16-check** ARMv7 QEMU Zero-Python integration suite (`qemu-test`)
- `config/k2plus-overrides.cfg` — commissioned K2 Plus (`F008`, `CR0CN240319C13`) overrides (stock extruder, no CFS, calibrated Z endstop, belt tensioned shaper, PID tunes)

## Common Commands

```bash
# Run full host test suite (301 Cargo workspace tests, 593 Python/OS/kernel/OTA reference tests, shellcheck)
nix flake check '.?submodules=1'

# Run full 16-check QEMU ARMv7 Zero-Python OS integration suite (boots Linux 6.18.64 + 29.8 MiB SquashFS + k2bin)
nix run '.?submodules=1#qemu-test'

# Build artifacts locally
nix build '.?submodules=1#usb-ota-img'     # Creality USB-stick swupdate .img (42.5 MiB, default package)
nix build '.?submodules=1#rootfs-k2plus'   # 29.8 MiB Zero-Python ARMv7 zstd SquashFS OS (incl. HelixScreen v1.1.2)
nix build '.?submodules=1#helixscreen'     # Cross-compiled ARMv7 NEON-VFPv4 HelixScreen v1.1.2 package
nix build '.?submodules=1#kernel-k2plus'   # Mainline 6.18.64-k2plus kernel (boot-slotA.img + boot-slotB.img + zImage + DTBs)
nix build '.?submodules=1#k2-bins'         # Single ~9.0 MiB static ARMv7 Cortex-A7 NEON musl k2bin + libk2chelper.so
nix build '.?submodules=1#c-helper'        # Reference Klipper CFFI ABI verification wrapper around libk2chelper.so
nix build '.?submodules=1#mainsail'        # Hark Mainsail built from source
nix build '.?submodules=1#bundle'          # Assembled /opt/k2-openklipper runtime tree
```

```bash
# Read-only health & pre-flight audit of a live K2 / K2 Plus
export K2_PASSWORD='<root-password>'  # or configure SSH key auth
nix run '.?submodules=1#check-printer' -- --host 192.168.1.194

# A/B OS upgrade: dry-run preview (always targets the INACTIVE slot)
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --dry-run

# A/B OS upgrade: flash inactive slot, verify eMMC readback MD5, arm unquoted one-shot trial, reboot & verify
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194

# Persist boot_normal to the currently verified active slot (other slot stays boot_safe fallback)
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --persist-only
```

## Mainline Kernel (`6.18.64-k2plus`) Safe A/B Flashing

`deploy-os` automates inactive-slot flashing, page-cache-dropped eMMC readback MD5 verification, and one-shot U-Boot trial arming. If flashing a kernel manually, never overwrite the active fallback slot and always verify readback MD5:

```bash
# On the printer (confirm idle first):
dd if=/tmp/boot-slotA.img of=/dev/by-name/bootA bs=65536 conv=fsync
head -c "$(stat -c%s /tmp/boot-slotA.img)" /dev/by-name/bootA | md5sum

# Ensure fallback boot_safe + bootdelay=2 are set:
fw_setenv bootdelay 2
fw_setenv boot_safe 'sunxi_flash read 43000000 bootB;bootm 43000000'

# Arm ONE-SHOT trial (U-Boot immediately saves boot_normal=run boot_safe before bootm):
EXPECTED='setenv boot_normal run boot_safe;saveenv;sunxi_flash read 43000000 bootA;bootm 43000000'
fw_setenv boot_normal "$EXPECTED"
test "$(fw_printenv -n boot_normal)" = "$EXPECTED"

# Once verified live on 6.18.64-k2plus, persist bootA (bootB remains intact fallback):
PERSIST='sunxi_flash read 43000000 bootA;bootm 43000000'
fw_setenv boot_normal "$PERSIST"
test "$(fw_printenv -n boot_normal)" = "$PERSIST"
```

> [!CAUTION]
> **Never put double quotes (`"`) inside `boot_normal`!** Creality's U-Boot 2018.07 uses `cli_simple_parse_line` (no Hush parser) and does not strip quotes; embedded quotes will break auto-boot. Always compare `fw_printenv -n boot_normal` byte-for-byte against the unquoted string above before rebooting.

See [HARDWARE-AND-OS.md](HARDWARE-AND-OS.md) for the live K2 Plus hardware inventory, eMMC A/B partition table (`bootA/B` 16 MiB, `rootfsA/B` 300 MiB), mainline kernel details, and Nix SquashFS OS architecture.

## Native Rust Multi-Call Binary (`k2bin`)

All 12 crates share a root Cargo workspace (`Cargo.toml` + `Cargo.lock`):

- `packages.<sys>.k2-bins` — runs `cargo build --release --workspace --target armv7-unknown-linux-musleabihf` (`-C target-cpu=cortex-a7`), linked statically by `zig cc -target arm-linux-musleabihf -mcpu=cortex_a7 -mfpu=neon-vfpv4`, and verifies `k2bin` with [verify-arm-musl.py](../nix/verify-arm-musl.py) (ELF32 ARM EABI5, hard-float VFPv4/NEON, no `PT_INTERP`, zero `NEEDED` libraries).
- `checks.<sys>.rust-tests` — runs host `cargo test --workspace --offline` (`301` tests) and builds host binaries injected into `checks.<sys>.unit-tests` (`593` tests).

| Applet (`argv[0]` symlink → `/opt/k2-openklipper/k2bin/k2bin`) | Role on K2OS |
| --- | --- |
| `/bin/s6-svscan`, `/bin/s6-svc`, `/bin/s6-svstat`, `/usr/bin/systemctl` | `k2init` PID 1 supervisor & service control (`CPU0`, `~72 KiB` `RssAnon`) |
| `/usr/bin/k2host` (aliased by `klipper` & `moonraker` service symlinks) | Unified single-process runtime hosting `k2klippy` (`CPU1`, `SCHED_FIFO 50/80` + `mlockall`) + `k2raker` (`CPU0`, `:80`/`:4409`/`:4408`/`:7126`) + `k2busd` (`CPU0`, `SCHED_FIFO 40`) with zero-IPC `ArcSwap` telemetry |
| `/usr/bin/k2klippy`, `/usr/bin/k2raker`, `/usr/bin/k2busd` | Standalone / CLI entrypoints (`k2busd ctl ...` connects to `/var/run/k2busd.sock` served by `k2host`) |
| `/usr/bin/k2cam` | V4L2 H.264 → WebRTC (WHEP) + `/webcam/snapshot.h264` chamber camera server (`CPU0`, `127.0.0.1:8080`) |
| `/usr/bin/k2gcode`, `/usr/bin/k2pa`, `/usr/bin/k2vision` | CLI applets (`preprocess-cancellation`, PA/shaper/staircase solver, nozzle-camera optical calibration; also linked directly in-process) |

> [!IMPORTANT]
> `/dev/ttyS5` must only ever have one owner. On K2OS, `k2host` hosts `k2busd` on a dedicated `CPU0` `SCHED_FIFO 40` thread (`K2BusdInProcessTransport` for `k2klippy` + `/var/run/k2busd.sock` listener for `k2busd ctl`), eliminating inter-process socket latency while preserving single-owner RS485 arbitration.

```bash
nix develop                        # devShell includes cargo/rustc with the armv7 musl target
cargo test --workspace             # fast host iteration across all 12 Rust crates (301 tests)
nix build '.?submodules=1#k2-bins' # build + ABI-verify static ARMv7 Cortex-A7 NEON k2bin
```

## Updating Upstream Submodules

1. Advance the desired submodule (`git -C upstream/klipper checkout <commit>`).
2. Re-check patches with `python3 tools/assemble.py --out .assembled` (refresh or drop cherry-picked hunks in `patches/klipper/`).
3. If bumping `upstream/mainsail`, recompute `npmDepsHash` with `prefetch-npm-deps upstream/mainsail/package-lock.json` and update `flake.nix` + `os/etc/mainsail-meta/`.
4. Verify with `nix flake check '.?submodules=1'` and `nix run '.?submodules=1#qemu-test'` before deploying.
