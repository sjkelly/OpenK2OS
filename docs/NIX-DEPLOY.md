# Nix Build, Submodules & Hardened Deployment Guide

This repository builds, cross-compiles, tests, and deploys K2-OpenKlipper declaratively via [flake.nix](../flake.nix).

> **Note on submodules:** Evaluate Nix flake commands with `'.?submodules=1'` so pinned upstream submodules (`upstream/klipper`, `upstream/mainsail`) are included in the flake source.

## Repository Architecture

- `upstream/klipper` — pinned upstream Klipper submodule (`d7cea5bb`)
- `upstream/mainsail` — pinned Hark K2 Mainsail submodule (`v2.18.2-hark.3`), built from source via `buildNpmPackage`
- `patches/klipper/` — minimal zero-fuzz numbered patch queue applied by `tools/assemble.py`
- `k2-extras/` — K2/Hark-specific Klipper extra modules overlaid into `klippy/extras/` during assembly
- `k2cam/` — pure-Rust static ARMv7 V4L2 H.264 → WebRTC (WHEP) daemon (`str0m` + `dimpl`), cross-compiled via `oxalica/rust-overlay` + `zig cc`
- `system/wifi-open.init`, `system/tune-open.init`, `system/k2cam.init`, & `system/harden-open.sh` — reversible de-Creality hardening, eMMC/IRQ/CPU tuning, and camera service (`apply`, `restore`, `audit`)
- `config/k2plus-overrides.cfg` — commissioned K2 Plus (`F008`, `CR0CN240319C13`) overrides (stock extruder, no CFS, calibrated Z endstop, belt tensioned shaper, PID tunes)

## Common Commands

```bash
# Run full test suite (Python + Rust unit tests, ARMv7 ABI checks, shellcheck, K2 Plus config sync)
nix flake check '.?submodules=1'

# Build artifacts locally
nix build '.?submodules=1#c-helper'   # ARMv7-A Cortex-A7 hard-float glibc 2.28 via Zig cc
nix build '.?submodules=1#k2cam'      # Static ARMv7 musl Rust V4L2 H.264 -> WebRTC WHEP binary
nix build '.?submodules=1#mainsail'   # Hark Mainsail built from source
nix build '.?submodules=1#bundle'     # Complete offline deploy bundle

# Read-only pre-flight audit of a live K2 / K2 Plus
export K2_PASSWORD='<root-password>'  # or configure SSH key auth
nix run '.?submodules=1#check-printer' -- --host 192.168.1.146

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

# Optional: build a physically stripped SquashFS A/B OTA .img (validate with `swupdate -c` first)
nix run '.?submodules=1#build-stripped-img' -- \
  ./CR0CN240110C10_R_202611020923_ota_img_V1.1.8.01.img \
  ./k2plus-1.1.8.0-stripped.img \
  --ssh-pubkey ~/.ssh/id_ed25519.pub
```

## Updating Upstream Submodules

1. Advance the desired submodule (`git -C upstream/klipper checkout <commit>`).
2. Re-check patches with `python3 tools/assemble.py --out .assembled` (refresh or drop cherry-picked hunks in `patches/klipper/`).
3. If bumping `upstream/mainsail`, recompute `npmDepsHash` with `prefetch-npm-deps upstream/mainsail/package-lock.json` and update `flake.nix` + `system/mainsail-meta/`.
4. Verify with `nix flake check '.?submodules=1'` before deploying.
