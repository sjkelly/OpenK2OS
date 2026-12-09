# Nix Build, Submodules & A/B OS Deployment Guide

This repository builds, cross-compiles, tests, and deploys K2-OpenKlipper OS (`k2os`) declaratively via [flake.nix](../flake.nix).

> **Note on submodules:** Evaluate Nix flake commands with `'.?submodules=1'` so pinned upstream submodules (`upstream/klipper`, `upstream/mainsail`) are included in the flake source.

## Repository Architecture

- `upstream/klipper` — pinned upstream Klipper submodule (`d7cea5bb`)
- `upstream/mainsail` — pinned Hark K2 Mainsail submodule (`v2.18.2-hark.3`), built from source via `buildNpmPackage`
- `patches/klipper/` — minimal zero-fuzz numbered patch queue applied by `tools/assemble.py`
- `k2-extras/` — K2/Hark-specific Klipper extra modules overlaid into `klippy/extras/` during assembly
- `Cargo.toml` / `Cargo.lock` — unified Rust workspace cross-compiled in a single derivation (`k2-bins`) into 4 static ARMv7 Cortex-A7 musl binaries via `oxalica/rust-overlay` + `zig cc`:
  - `k2cam/` — V4L2 H.264 → WebRTC (WHEP) camera daemon (`str0m` + `dimpl`)
  - `k2pa/` — pressure-advance calibration math (`k2pa cal-run`, step-response / overshoot fits) so `klippy` never imports NumPy or forks for PA analysis
  - `k2busd/` — RS485 motor-bus daemon owning `/dev/ttyS5` (CRC8 framing, retries, `bus_errors`), serving `k2_motor_bus` over `/var/run/k2busd.sock`; `k2busd ctl stats|ping|xfer` for live inspection
  - `k2vision/` — nozzle-camera capture & optical calibration CLI (PA, flow ratio, focus, offset)
- `kernel/` (`sun8i-t113i-creality-k2plus.dts`, `k2plus.config`, `mkbootimg.py`), `patches/kernel/` (`cpux` PLL bypass, `pwm-sun20i`, and `brcmfmac` BCM43456 VHT40 cap), & `nix/kernel-k2plus.nix` — cross-compiled monolithic mainline Linux `6.18.64-k2plus` LTS kernel (LZ4, `1200 MHz` DVFS, PWM5 backlight, `RTL8201F` warm-reboot reset timing, `sun8i-ce` crypto, dual-NIC policy routing, BBR + `fq`, WireGuard) compiled once and packaged into both `boot-slotA.img` (`root=/dev/mmcblk0p6`) and `boot-slotB.img` (`root=/dev/mmcblk0p7`)
- `os/` (`init`, `src/systemctl.c`, `bin/`, `etc/`, `s6/services/`), `nix/helixscreen.nix`, & `nix/rootfs-k2plus.nix` — minimal declarative ARMv7 `zstd` SquashFS OS (BusyBox + `s6-svscan` PID 1 + native C `systemctl` + Dropbear + nginx + Hark Mainsail + HelixScreen `v1.1.2` + Python 3.12 + Klipper + Moonraker v0.9.3 + all 4 static Rust helpers + isolated `/overlay/k2os/upper`)
- `nix/usb-ota-img.nix` & `nix/mk-usb-ota.py` — Creality USB-stick `swupdate` `.img` builder (`CR0CN240110C10_R_*_ota_img_V1.2.0.0.img`, default flake package) for zero-SSH installation directly from the stock Creality touchscreen
- `nix/deploy-os.py`, `nix/check-printer.py`, & `tests/test_phase3_qemu.py` — atomic inactive-slot A/B OS deployer (`deploy-os`), read-only printer auditor (`check-printer`), and automated 15-check ARMv7 QEMU integration suite (`qemu-test`)
- `config/k2plus-overrides.cfg` — commissioned K2 Plus (`F008`, `CR0CN240319C13`) overrides (stock extruder, no CFS, calibrated Z endstop, belt tensioned shaper, PID tunes)

## Common Commands

```bash
# Run full host test suite (Cargo workspace tests, Python/OS/kernel unit tests, shellcheck)
nix flake check '.?submodules=1'

# Run full 15-check QEMU ARMv7 OS integration suite (boots Linux 6.18 + zstd SquashFS + s6 + Klipper + Moonraker + Dropbear + nginx)
nix run '.?submodules=1#qemu-test'

# Build artifacts locally
nix build '.?submodules=1#usb-ota-img'     # Creality USB-stick swupdate .img (default package, includes HelixScreen)
nix build '.?submodules=1#rootfs-k2plus'   # Minimal ARMv7 zstd SquashFS OS (with bundled HelixScreen v1.1.2)
nix build '.?submodules=1#helixscreen'     # Pinned static ARMv7 HelixScreen v1.1.2 package
nix build '.?submodules=1#kernel-k2plus'   # Mainline 6.18.64-k2plus kernel (boot-slotA.img + boot-slotB.img + zImage + DTBs)
nix build '.?submodules=1#k2-bins'         # All 4 static ARMv7 musl Rust binaries (k2busd, k2cam, k2pa, k2vision)
nix build '.?submodules=1#c-helper'        # ARMv7-A Cortex-A7 hard-float c_helper.so via Zig cc
nix build '.?submodules=1#mainsail'        # Hark Mainsail built from source
nix build '.?submodules=1#moonraker'       # Upstream Moonraker v0.9.3
nix build '.?submodules=1#bundle'          # Assembled /opt/k2-openklipper runtime tree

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

## Native Rust Binaries

All four crates share a root Cargo workspace (`Cargo.toml` + `Cargo.lock`):

- `packages.<sys>.k2-bins` — runs `cargo build --release --workspace --target armv7-unknown-linux-musleabihf`, linked statically by `zig cc -target arm-linux-musleabihf -mcpu=cortex_a7`, and verifies all 4 binaries with [verify-arm-musl.py](../nix/verify-arm-musl.py) (ELF32 ARM EABI5, hard-float VFP args, no `PT_INTERP`, zero `NEEDED` libraries).
- `checks.<sys>.rust-tests` — runs host `cargo test --workspace --offline` and builds host binaries injected into `checks.<sys>.unit-tests` via `K2BUSD_BIN`, `K2CAM_BIN`, `K2PA_BIN`, and `K2VISION_BIN`.

| Binary | Bundle path (`/opt/k2-openklipper/...`) | K2OS (`/usr/bin/...`) |
| --- | --- | --- |
| `k2cam` | `k2cam/k2cam` | `s6` service `k2cam` (CPU0, nice 10) |
| `k2busd` | `k2busd/k2busd` | `s6` service `k2busd` (CPU0, nice -5) |
| `k2pa` | `k2pa/k2pa` | spawned on demand by `pa_pressure_log` / `pa_tester` |
| `k2vision` | `k2vision/k2vision` | spawned on demand by `k2_nozzle_cam` |

> [!IMPORTANT]
> `/dev/ttyS5` must only ever have one owner. On K2OS, `s6` supervises `k2busd` directly on CPU0, and `os/s6/services/klipper/run` verifies `/var/run/k2busd.sock` responds to `ping` before launching `klippy.py`.

```bash
nix develop                        # devShell includes cargo/rustc with the armv7 musl target
cargo test --workspace             # fast host iteration across all 4 Rust crates
nix build '.?submodules=1#k2-bins' # build + ABI-verify all 4 static ARMv7 musl binaries
```

## Updating Upstream Submodules

1. Advance the desired submodule (`git -C upstream/klipper checkout <commit>`).
2. Re-check patches with `python3 tools/assemble.py --out .assembled` (refresh or drop cherry-picked hunks in `patches/klipper/`).
3. If bumping `upstream/mainsail`, recompute `npmDepsHash` with `prefetch-npm-deps upstream/mainsail/package-lock.json` and update `flake.nix` + `os/etc/mainsail-meta/`.
4. Verify with `nix flake check '.?submodules=1'` and `nix run '.?submodules=1#qemu-test'` before deploying.
