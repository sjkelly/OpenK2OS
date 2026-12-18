# Third-party software and provenance

This repository combines upstream software with open K2 / K2 Plus integration work.

## Klipper & Moonraker Compatibility

`k2klippy`, `k2chelper`, and `k2raker` are pure-Rust GNU GPLv3 reimplementations
built in this repository against Klipper and Moonraker host/MCU protocols. No
upstream Klipper (`klippy/`) or Python Moonraker source tree is bundled. See
`COPYING` and <https://www.klipper3d.org/> / <https://github.com/Arksine/moonraker>.

## Mainsail (Hark K2 edition)

Hark Mainsail (revision 3, based on Mainsail v2.18.2, GPLv3) is built from
source via `buildNpmPackage` from the `upstream/mainsail` submodule
(<https://github.com/grant0013/mainsail>, branch `hark-cfs-panel`; upstream
<https://github.com/mainsail-crew/mainsail>). Version metadata is kept in
`os/etc/mainsail-meta/release_info.json`.

## Inter Font (`k2screen`)

The **Inter** font family (`v4.1`, SIL Open Font License 1.1,
<https://rsms.me/inter/>) is pre-rasterized offline (`tools/gen_font_atlas.py`)
into `k2screen/src/font_atlas.rs` as a 4-bit anti-aliased proportional font
atlas with tabular numerals.

## Linux Kernel

`nix/kernel-k2plus.nix` cross-compiles mainline Linux `6.18` LTS (GPLv2) from
<https://cdn.kernel.org> with the device tree in `kernel/` and patches in
`patches/kernel/`.

## Creality K2 integration

The PRTouch and K2 integration work was derived through study of GPL-covered
Creality K2 Klipper source, upstream Klipper behaviour, captured logs, and
supervised testing on owned hardware.

No proprietary Creality firmware image is distributed here. Exact build
identity is recorded in `K2-BUILD-MANIFEST`.
