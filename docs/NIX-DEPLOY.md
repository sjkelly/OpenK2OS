# Nix Build, Submodules & Hardened Deployment Guide

This repository builds, cross-compiles, tests, and deploys K2-OpenKlipper declaratively via [flake.nix](../flake.nix).

> **Note on submodules:** Evaluate Nix flake commands with `'.?submodules=1'` so pinned upstream submodules (`upstream/klipper`, `upstream/mainsail`) are included in the flake source.

## Repository Architecture

- `upstream/klipper` — pinned upstream Klipper submodule (`d7cea5bb`)
- `upstream/mainsail` — pinned Hark K2 Mainsail submodule (`v2.18.2-hark.3`), built from source via `buildNpmPackage`
- `patches/klipper/` — minimal zero-fuzz numbered patch queue applied by `tools/assemble.py`
- `k2-extras/` — K2/Hark-specific Klipper extra modules overlaid into `klippy/extras/` during assembly
- `k2cam/` — pure-Rust static ARMv7 V4L2 H.264 → WebRTC (WHEP) daemon (`str0m` + `dimpl`), cross-compiled via `oxalica/rust-overlay` + `zig cc`
- `k2pa/` — pure-Rust pressure-advance calibration math (`k2pa cal-run`, step-response / overshoot fits) so `klippy` never imports NumPy or forks for PA analysis
- `k2busd/` — pure-Rust RS485 motor-bus daemon owning `/dev/ttyS5` (CRC8 framing, retries, `bus_errors`), serving `k2_motor_bus` over `/var/run/k2busd.sock`; `k2busd ctl stats|ping|xfer` for live inspection
- `k2relay/` — pure-Rust External Host USB-gadget ↔ UART relay (`/dev/ttyGS{0,1,2}` ↔ `/dev/ttyS{2,3,5}`) with independent per-link forwarding; `host/k2/start.sh` falls back to `relay.py` without it
- `system/wifi-open.init`, `system/tune-open.init`, `system/k2cam.init`, `system/k2busd.init` & `system/harden-open.sh` — reversible de-Creality hardening, eMMC/IRQ/CPU tuning, camera and motor-bus services (`apply`, `restore`, `audit`)
- `kernel/` (`sun8i-t113i-creality-k2plus.dts`, `k2plus.config`, `mkbootimg.py`), `patches/kernel/` (`cpux` PLL bypass + `pwm-sun20i`), & `nix/kernel-k2plus.nix` — cross-compiled monolithic mainline Linux `6.18.64-k2plus` LTS kernel (LZ4, `1200 MHz` DVFS, PWM5 backlight, `RTL8201F` warm-reboot reset timing, `sun8i-ce` crypto, BBR + `fq`, WireGuard) + Android `bootimg` v2 packager (`kernel-k2plus-slotA` / `kernel-k2plus-slotB`)
- `os/` (`init`, `src/systemctl.c`, `bin/`, `etc/nginx.conf`, `s6/services/`) & `nix/rootfs-k2plus.nix` — Phase 3 minimal declarative ARMv7 `zstd` SquashFS OS (~`42 MiB`: BusyBox + `s6-svscan` PID 1 + native C `systemctl` + Dropbear + nginx + Hark Mainsail + Python 3.12 + Klipper + Moonraker v0.9.3 + all 5 static Rust helpers + isolated `/overlay/k2os/upper`)
- `nix/deploy-os.py`, `nix/check-printer.py`, & `tests/test_phase3_qemu.py` — true A/B Phase 3 OS deployer (`deploy-os`), Phase 3-aware read-only auditor (`check-printer`), and automated 15-check ARMv7 QEMU integration suite (`qemu-test`)
- `config/k2plus-overrides.cfg` — commissioned K2 Plus (`F008`, `CR0CN240319C13`) overrides (stock extruder, no CFS, calibrated Z endstop, belt tensioned shaper, PID tunes)

## Common Commands

```bash
# Run full test suite (Python + Rust unit tests, ARMv7 ABI checks, shellcheck, Phase 3 OS tests, K2 Plus config sync)
nix flake check '.?submodules=1'

# Run full 15-check QEMU ARMv7 Phase 3 OS integration suite (boots Linux 6.18 + zstd SquashFS + s6 + Klipper + Moonraker + Dropbear + nginx)
nix run '.?submodules=1#qemu-test'

# Build artifacts locally
nix build '.?submodules=1#rootfs-k2plus'       # Phase 3 minimal ARMv7 zstd SquashFS OS (~42 MiB)
nix build '.?submodules=1#kernel-k2plus-slotA' # Mainline 6.18.64-k2plus Android boot.img (root=/dev/mmcblk0p6)
nix build '.?submodules=1#kernel-k2plus-slotB' # Mainline 6.18.64-k2plus Android boot.img (root=/dev/mmcblk0p7)
nix build '.?submodules=1#c-helper'            # ARMv7-A Cortex-A7 hard-float glibc 2.28 via Zig cc
nix build '.?submodules=1#k2cam'               # Static ARMv7 musl Rust V4L2 H.264 -> WebRTC WHEP binary
nix build '.?submodules=1#k2pa'                # Static ARMv7 musl Rust PA calibration math
nix build '.?submodules=1#k2busd'              # Static ARMv7 musl Rust RS485 motor-bus daemon
nix build '.?submodules=1#k2vision'            # Static ARMv7 musl Rust nozzle camera vision helper
nix build '.?submodules=1#k2relay'             # Static ARMv7 musl Rust External Host serial relay
nix build '.?submodules=1#mainsail'            # Hark Mainsail built from source
nix build '.?submodules=1#bundle'              # Complete offline deploy bundle

# Read-only health & pre-flight audit of a live K2 / K2 Plus (supports both Phase 3 K2OS and Phase 1 OpenWrt)
export K2_PASSWORD='<root-password>'  # or configure SSH key auth
nix run '.?submodules=1#check-printer' -- --host 192.168.1.194

# Phase 3 A/B OS upgrade: dry-run preview (always targets the INACTIVE slot)
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --dry-run

# Phase 3 A/B OS upgrade: flash inactive slot, verify eMMC readback MD5, arm unquoted one-shot trial, reboot & verify
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194

# Persist boot_normal to the currently verified active Phase 3 slot (other slot stays boot_safe fallback)
nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --persist-only

# Dry-run deployment preview (read-only)
nix run '.?submodules=1#deploy' -- --host 192.168.1.146 --dry-run

# Live declarative deploy (offline rsync staging, self-updaters disabled, reversible hardening + audit)
nix run '.?submodules=1#deploy' -- --host 192.168.1.146

# Re-provision from scratch with commissioned K2 Plus overrides
nix run '.?submodules=1#deploy' -- --host 192.168.1.146 \
  --overrides ./config/k2plus-overrides.cfg

# Safe rollback to stock firmware (restores overlay whiteouts, NTP, hosts, services)
nix run '.?submodules=1#rollback' -- --host 192.168.1.146

# Read-only inspection of any Creality OTA .img
nix run '.?submodules=1#inspect-img' -- ./CR0CN240110C10_R_202611020923_ota_img_V1.1.8.01.img

# Phase 1: build a deeply stripped, hardened SquashFS A/B OTA .img
# (omits uboot by default; removes Creality binaries/cloud libs/OpenCV/YOLOv5/
#  122 MiB factory gcodes/Fluidd/FFmpeg; installs wifi-open, tune-open, async
#  fstab, sysctl, OpenWrt NTP, and /etc/hosts sinkhole)
nix run '.?submodules=1#build-stripped-img' -- \
  ./CR0CN240110C10_R_202611020923_ota_img_V1.1.8.01.img \
  ./k2plus-1.1.8.0-stripped.img \
  --strip-cjk-font --strip-boot-anim --strip-stock-klipper
# Optional flags: --keep-ffmpeg, --include-uboot, --kernel <boot.img>, --ssh-pubkey <file>, --disable-ssh-password

# Validate strictly read-only on the printer BEFORE flashing (see docs/HARDWARE-AND-OS.md):
#   swupdate -c -i /mnt/UDISK/k2plus-1.1.8.0-stripped.img
#   swupdate -n -v -i /mnt/UDISK/k2plus-1.1.8.0-stripped.img -e stable,now_A_next_B

# Phase 2: cross-compile the mainline 6.18.64-k2plus kernel (outputs boot.img, zImage, DTB, config)
nix build '.?submodules=1#kernel-k2plus' -o result-kernel
```

## Phase 2: Mainline Kernel (`6.18.64-k2plus`) Safe A/B Flashing

Keep the working stock `5.4.61` kernel untouched in `bootB` (`boot_safe`) and flash `result-kernel/boot.img` only into `bootA` after verifying readback MD5:

```bash
# On the printer (confirm idle first, back up stock bootA once to /mnt/UDISK):
dd if=/tmp/boot-6.18.img of=/dev/by-name/bootA bs=65536 conv=fsync
head -c "$(stat -c%s /tmp/boot-6.18.img)" /dev/by-name/bootA | md5sum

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

See [HARDWARE-AND-OS.md](HARDWARE-AND-OS.md) for the full live K2 Plus hardware probe, eMMC A/B partition table (`bootA/B` 16 MiB, `rootfsA/B` 300 MiB), verified Phase 2 kernel findings, and the Phase 3 minimal Nix SquashFS roadmap.

## Native Rust Binaries

All four crates are cross-compiled by the same `flake.nix` helpers:

- `mkK2RustBin { pname, srcRoot, ... }` — `cargo build --release --target armv7-unknown-linux-musleabihf`, linked statically by `zig cc -target arm-linux-musleabihf -mcpu=cortex_a7`
- `mkK2RustUnitTests { pname, srcRoot, ... }` — host `cargo test --offline` (check `<crate>-unit-tests`); for `k2pa`/`k2busd`/`k2relay` it also installs a host-built binary that the Python suite receives as `K2PA_BIN` / `K2BUSD_BIN` / `K2RELAY_BIN`
- `mkK2ArmMuslAbiCheck { name, binPath }` — [verify-arm-musl.py](../nix/verify-arm-musl.py) asserts ELF32 ARM EABI5, hard-float VFP args, no `PT_INTERP`, zero `NEEDED` libraries (check `<crate>-abi`)

| Binary | Bundle path | Installed / run from | Started by |
| --- | --- | --- | --- |
| `k2cam` | `k2cam/k2cam` | `/mnt/UDISK/k2cam/k2cam` | `/etc/init.d/k2cam` (enabled, CPU0, nice 10) |
| `k2pa` | `k2pa/k2pa` | `<build>/k2pa/k2pa` (`K2PA_BIN` overrides) | spawned on demand by `pa_pressure_log` / `pa_tester` |
| `k2busd` | `k2busd/k2busd` | `/mnt/UDISK/k2busd/k2busd` | `/etc/init.d/k2busd` (installed, **not** boot-enabled) via `switch-to-mainline.sh` |
| `k2relay` | `host/k2/k2relay` | `/mnt/UDISK/k2-hostlink/k2relay` | `host/k2/start.sh` (External Host mode) |

> [!IMPORTANT]
> `/dev/ttyS5` must only ever have one owner. `switch-to-mainline.sh` starts `k2busd` after stock Klipper is stopped and waits until `k2busd ctl --socket /var/run/k2busd.sock ping` answers before launching klippy (if it never answers within 10 s it stops `k2busd`, removes the socket, and klippy falls back to direct pyserial). `switch-to-stock.sh` and `uninstall.sh` stop `k2busd` before stock Klipper starts, so rollback always gets the UART back. `tune-open` pins `k2busd` to CPU0.

```bash
nix develop                        # devShell includes cargo/rustc with the armv7 musl target
cd k2busd && cargo test            # fast host iteration
nix build '.?submodules=1#checks.x86_64-linux.k2busd-abi'
```

## Updating Upstream Submodules

1. Advance the desired submodule (`git -C upstream/klipper checkout <commit>`).
2. Re-check patches with `python3 tools/assemble.py --out .assembled` (refresh or drop cherry-picked hunks in `patches/klipper/`).
3. If bumping `upstream/mainsail`, recompute `npmDepsHash` with `prefetch-npm-deps upstream/mainsail/package-lock.json` and update `flake.nix` + `system/mainsail-meta/`.
4. Verify with `nix flake check '.?submodules=1'` before deploying.
