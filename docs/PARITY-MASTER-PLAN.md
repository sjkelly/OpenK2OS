# K2 Parity Master Plan

Comprehensive gap analysis and implementation tracker comparing **K2-OpenKlipper**
against:

- [`CrealityOfficial/K2_Series_Klipper`](https://github.com/CrealityOfficial/K2_Series_Klipper) (snapshot `bc0a520`)
- [`Jacob10383/k2-improvements`](https://github.com/Jacob10383/k2-improvements) (snapshot `cc487ab`)
- [`Jacob10383/k2-plus-custom-firmware`](https://github.com/Jacob10383/k2-plus-custom-firmware) (snapshot `54d761bf`, `motor_control.py` / `motor_map.json`)
- Live K2 Plus stock firmware `1.1.8.0` (`F008_CR0CN240319C13`)

Baseline commit: `88fd1c7` (`0.4.25-alpha.1`).
Current deployed state: **100% Zero-Python Pure-Rust K2OS** (**`29.8 MiB`** `zstd -19` SquashFS / `76 MiB` uncompressed / **`14` `/nix/store` paths** / **`42.5 MiB`** USB OTA `.img` — `0` Python, `0` Bash, `0` OpenSSL, `0` `s6`/`execline`, `0` `nginx`, `0` `iproute2`, `0` `sqlite`; single `~9.0 MiB` Cortex-A7 NEON/VFPv4 static ARMv7 musl `k2bin` across 12 Rust crates; **`301` Cargo tests + `593` Python/OS/kernel/OTA reference unit tests + `16` ARMv7 Linux `6.18.64` QEMU Zero-Python system integration checks + live K2 Plus 150-layer heated 3DBenchy verification (`21m 37.55s` vs `26m 09s+` Python, `~36.6 MiB` flat `O(1)` `k2klippy` RSS, `9.8–15.0s` warm `SMART_HOME_Z`) green**).
Verification printer: K2 Plus (`F008` / `CR0CN240319C13`, stock FW `1.1.8.0`).

### Progress Summary

| Track | Completed | Remaining |
| --- | --- | --- |
| High-Impact (`H1`–`H6`) | **6 / 6** (`H1`–`H6`) | — |
| Medium-Impact (`M1`–`M9`) | **9 / 9** (`M1`–`M9`) | — |
| Deferred / Post-Sprint (`D5`, `D6-cam`, `G1`–`G6`) | **7 / 8** (`D5`, `D6-cam`, `G1`–`G4`, `G6`) | `G5` (remaining supervised physical tests) |
| Hardware-Gated / Omitted (`D1`–`D4`, `D6-other`) | — | `D1` (multi-CFS), `D2` (F012 / rev1), `D3` (Cartographer), `D4` (bed shimming script), `D6` (Creality closed AI/cloud omitted) |

---

## Declarative & Safety Invariants

Every change in this plan must satisfy all of the following before commit:

1. **Declarative Nix capture:** All new patches, extras, scripts, shims, s6 services,
   and deploy flags are wired into [`flake.nix`](../flake.nix),
   [`tools/assemble.py`](../tools/assemble.py),
   [`nix/rootfs-k2plus.nix`](../nix/rootfs-k2plus.nix),
   [`nix/usb-ota-img.nix`](../nix/usb-ota-img.nix),
   [`nix/deploy-os.py`](../nix/deploy-os.py), and
   [`nix/check-printer.py`](../nix/check-printer.py).
2. **Generated config sync:** Never hand-edit
   [`config/mainline_stage2_k2plus.cfg`](../config/mainline_stage2_k2plus.cfg);
   edit [`config/mainline_stage2.cfg`](../config/mainline_stage2.cfg) and/or
   [`tools/k2plus/make_k2plus_cfg.py`](../tools/k2plus/make_k2plus_cfg.py) and
   regenerate so `k2plus-cfg-sync` stays green.
3. **Full check suite:** `unit-tests`, `k2plus-cfg-sync`, `shellcheck`,
   `bundle-layout`, and `bundle-no-nix-shebangs` pass before each commit.
4. **SSH lockout safety:** Password authentication on Dropbear is never disabled
   without a verified public key in `/etc/dropbear/authorized_keys` and explicit
   operator opt-in.
5. **Clean open-source implementation:** No Creality proprietary binaries or
   closed code copied.

---

## High-Impact Items (Active Sprint)

- [x] **H1 — Wire `[output_pin extruder_fan]` (`nozzle_mcu:PB1`)**
  - **Source:** `K2_Series_Klipper` (`F008`/`F021` `printer.cfg` + `gcode_macro.cfg`).
  - **Gap:** `nozzle_mcu:PB1` (extruder motor cooling fan) is unconfigured, leaving
    the extruder motor uncooled during prints and increasing heat-creep/skipping
    risk in heated chambers.
  - **Plan:**
    - Define `[output_pin extruder_fan]` (`pin: nozzle_mcu:PB1`, `value: 0`,
      `shutdown_value: 0`) in `config/mainline_stage2.cfg` (propagates to K2 Plus;
      update comment in `tools/k2plus/make_k2plus_cfg.py`).
    - Turn on (`SET_PIN PIN=extruder_fan VALUE=1`) right after probing/priming in
      `START_PRINT` and on `RESUME`.
    - Turn off (`SET_PIN PIN=extruder_fan VALUE=0`) before Z probing in
      `homing_override` (prevents vibration on strain-gauge tap), in `PAUSE`, in
      `END_PRINT`, and in `CANCEL_PRINT`.
  - **Verification:** Unit test covering config presence and macro lifecycle on
    both F021 and K2 Plus; live query of `output_pin extruder_fan`.

- [x] **H2 — Restore heater `max_temp` PID overshoot headroom**
  - **Source:** `K2_Series_Klipper` (`F008`/`F021` `printer.cfg`).
  - **Gap:** K2 Plus set `[heater_bed] max_temp: 120` and `[extruder] max_temp: 350`,
    which matched the exact `START_PRINT` maximums (`120 °C` bed / `350 °C` nozzle)
    with zero PID overshoot headroom (stock uses `135` / `390`). F021
    similarly set `[heater_bed] max_temp: 115` vs `110 °C` cap and `[extruder]
    max_temp: 350` vs `350 °C` cap (stock F021 uses `135` / `390`).
  - **Plan:**
    - Set `[heater_bed] max_temp: 135` and `[extruder] max_temp: 390` in
      `config/mainline_stage2.cfg` and `tools/k2plus/make_k2plus_cfg.py` (matching
      stock F008/F021 hardware limits while keeping `START_PRINT` software clamps
      at `110`/`120 °C` bed and `350 °C` nozzle).
    - Add unit test ensuring `max_temp >= START_PRINT_max + 15 °C` on both models.
  - **Verification:** Unit tests + `k2plus-cfg-sync`.

- [x] **H3 — `k2_z_align.py` dual-Z `retry_tolerance` loop & `zdown_force_stop` webhook**
  - **Source:** `K2_Series_Klipper` (`z_align.py`), `k2-improvements`.
  - **Gap:** `KZ_ALIGN_BOTTOM` currently runs a single pass even on dual-Z K2 Plus
    when `abs(delta)` is large, and `zdown_force_stop` is not wired as a webhook
    to abort an in-flight bottom alignment without waiting for the MCU timeout.
  - **Plan:**
    - Add `retries` (default `5`) and `retry_tolerance` (default `10` steps =
      `0.025 mm`) config options to `k2-extras/k2_z_align.py`. On multi-motor Z
      (`len(z_motors) > 1`), re-run `query_z_align` while `abs(delta) >=
      retry_tolerance` up to `retries` attempts; single-Z F021 finishes in 1 pass.
    - Register webhook `zdown_force_stop` that sets an abort flag, sends the MCU
      abort command, and completes the pending reactor completion immediately.
  - **Verification:** Unit tests in `tests/test_k2_z_align_switches.py` covering
    multi-pass convergence, retry exhaustion, single-Z single-pass, and webhook
    preemption.

- [x] **H4 — Reset `SILENT_MODE` cleanly across print lifecycle**
  - **Source:** `K2_Series_Klipper` (`Qmode` / `Qmode_exit`).
  - **Gap:** `SILENT_MODE ENABLE=1` clamps `M204` to `2500 mm/s²` and lowers
    velocity/SCV/speed factor, but `END_PRINT`, `CANCEL_PRINT`, and `START_PRINT`
    do not call `SILENT_MODE ENABLE=0`, leaking quiet-mode limits into the next
    print.
  - **Plan:**
    - Call `SILENT_MODE ENABLE=0` in `END_PRINT`, `CANCEL_PRINT` (both normal and
      `SAFE=1` branches), and near the start of `START_PRINT`.
  - **Verification:** Unit tests verifying `SILENT_MODE` state and `M204` behavior
    after `END_PRINT`, `CANCEL_PRINT`, and `START_PRINT`.

- [x] **H5 — Complete high-temp extruder PID (`>280 °C`) support**
  - **Source:** `K2_Series_Klipper` (`heaters.py`, `pid_calibrate.py`, `printer.cfg`).
  - **Gap:** `patches/klipper/0004-heaters-high-temp-pid.patch` patches `heaters.py`
    partially (leaves `temp_integ_max` tied to normal `Ki`, does not patch
    `pid_calibrate.py` to save `pid_*_high_temp`, and the config parameters remain
    commented out in `mainline_stage2.cfg` / `make_k2plus_cfg.py`).
  - **Plan:**
    - Update `patches/klipper/0004-heaters-high-temp-pid.patch` to:
      1. Compute `temp_integ_max` using the active `Ki` (`Ki` vs `Ki_high`) in
         `ControlPID`.
      2. Teach `pid_calibrate.py` to write `pid_Kp_high_temp`, `pid_Ki_high_temp`,
         and `pid_Kd_high_temp` when calibrating a heater with `high_temp_value`
         at `target > high_temp_value`.
    - Enable `high_temp_value: 280` and stock high-temp PID gains in
      `config/mainline_stage2.cfg` (`32.827 / 3.367 / 80.016`) and
      `tools/k2plus/make_k2plus_cfg.py` (`16.443 / 1.370 / 49.329`).
  - **Verification:** Expand `tests/test_pid_high_temp.py` for both `heaters.py`
    integral clamping and `pid_calibrate.py` save routing; full Nix check.

- [x] **H6 — Declarative Dropbear SSH key provisioning & guarded password hardening**
  - **Source:** `k2-improvements` (`features/ssh`).
  - **Gap:** `system/harden-open.sh` and `nix/deploy.py` do not declaratively
    install SSH public keys or optionally lock down Dropbear password auth, and
    `nix/build-stripped-img.py` installs keys without an option to disable password
    login.
  - **Plan:**
    - `system/harden-open.sh`: back up `/etc/config/dropbear` and
      `/etc/dropbear/authorized_keys`; install `OKL_SSH_AUTHORIZED_KEYS` if given;
      only disable `PasswordAuth`/`RootPasswordAuth` when
      `OKL_DISABLE_SSH_PASSWORD=1` **and** `/etc/dropbear/authorized_keys` has at
      least one valid SSH public key (fail closed otherwise); restore cleanly on
      `restore`; report status on `audit`.
    - `nix/deploy.py`: add `--ssh-pubkey <path>` and `--disable-ssh-password`
      (fails closed without a local pubkey or verified remote `authorized_keys`).
    - `nix/build-stripped-img.py`: add `--disable-ssh-password` (requires
      `--ssh-pubkey`).
    - `nix/check-printer.py`: report Dropbear `authorized_keys` count and UCI
      `PasswordAuth`/`RootPasswordAuth` state.
  - **Verification:** Sandbox unit tests for `harden-open.sh` (key install,
    refusal without key, restore, audit) + `shellcheck` + live `check-printer`.

---

## Medium-Impact Items (Active Sprint)

- [x] **M1 — Configure `[screws_tilt_adjust]` for K2 Plus**
  - **Source:** `k2-improvements` (`features/screws_tilt_adjust`).
  - **Plan:** Add `[screws_tilt_adjust]` with K2 Plus bed screw coordinates
    (`45,28`, `307,28`, `307,314`, `45,314`, `CW-M4`) and a `SCREWS_TILT_CALCULATE`
    wrapper macro (runs `Z_TILT_ADJUST` first if not applied unless `SKIP_Z_TILT=1`)
    in `tools/k2plus/make_k2plus_cfg.py` -> `config/mainline_stage2_k2plus.cfg`.
  - **Verification:** Unit test checking coordinates, screw thread, and macro
    forwarding; live object check on `192.168.1.146`.

- [x] **M2 — Non-destructive homing abort webhook (`force_stop_homing`)**
  - **Source:** `k2-improvements` (`features/abort_homing`).
  - **Plan:** Add `patches/klipper/0009-webhooks-force-stop-homing.patch`
    registering the `force_stop_homing` webhook endpoint and exposing
    `can_force_stop_homing: True` in `webhooks.get_status()`, using upstream
    Klipper's current `toolhead`/`motion_queuing` drip completion API so homing can
    be aborted safely without an emergency shutdown.
  - **Verification:** Unit test exercising drip-move preemption + status field;
    live query of `webhooks` status on `192.168.1.146`.

- [x] **M3 — Moonraker `[machine]` service control & host power shims for OpenWrt `procd`**
  - **Source:** `k2-improvements` (`features/moonraker-services`).
  - **Implemented (`1d01ecd`, `80be708`):** Shipped shellcheck-clean OpenWrt `procd`
    wrapper shims under `system/bin/` (`sudo`, `systemctl`, `shutdown`,
    `systemd-detect-virt`), deployed declaratively to `/mnt/UDISK/okl-bin` (added
    to `moonraker-mainline.init` `PATH` and `/etc/profile.d/okl-bin.sh`, removed
    by `uninstall.sh`). Switched `system/moonraker-mainline.conf` and `install.sh`
    from `provider: none` to `provider: systemd_cli`, tracking `klipper`,
    `moonraker`, `klipper-k2busd`, `webcamd`, and `KlipperScreen` cleanly under
    both stock and upstream Moonraker `v0.9.3` (G1).
  - **Verification:** Unit tests for shims, `shellcheck`, `bundle-no-nix-shebangs`,
    `bundle-layout`, and live `/machine/system_info` check on `192.168.1.146`.

- [x] **M4 — Chamber heating ergonomics (exhaust-vs-PTC interlock, `M191` bed-assist, `START_PRINT` `CHAMBER_TEMP`/`SOAK_TIME`)**
  - **Source:** `K2_Series_Klipper`, `k2-improvements` (`features/better-init`,
    `features/chamber-fan`).
  - **Plan:**
    - Update `_CHAMBER_FAN_LOOP` so `exhaust_fan` stays off when `hark_chamber` is
      actively heating (`requested > 0`) instead of venting heat on overshoot.
    - Enhance K2 Plus `M191` with safe pre-print bed-assist + `auxiliary_fan` air
      circulation (opt-out via `BED_ASSIST=0`, skipped while printing, restores
      original bed target afterwards).
    - Add optional `CHAMBER_TEMP` and `SOAK_TIME` parameters to `START_PRINT`
      (preserving existing behavior when omitted).
  - **Verification:** Macro rendering + `hark_chamber` unit tests.

- [x] **M5 — `hark_plr.py` K2 Plus saved Z-tilt restore, chamber fan target restore, & optional `resume_z_offset`**
  - **Source:** `K2_Series_Klipper` (`virtual_sdcard.py`, `z_tilt.py`).
  - **Plan:**
    - On K2 Plus PLR resume after `KZ_ALIGN_BOTTOM`, reapply saved `z_tilt`
      adjustments via `Z_TILT_APPLY_SAVED` before computing `_apply_z_frame` so
      dual-Z alignment matches the pre-outage plane.
    - Persist and restore `_CHAMBER_FAN` target (`M141 S...`) and `exhaust_fan`
      state alongside `chamber_heater`.
    - Add optional `resume_z_offset` config option (default `0.0`).
  - **Verification:** Unit tests in `tests/test_hark_plr.py`.

- [x] **M6 — `PAUSE` / `RESUME` retraction, fan save/restore, optional standby temp, & `END_PRINT` cooldown fan**
  - **Source:** `K2_Series_Klipper` (`gcode_macro.cfg`).
  - **Plan:**
    - `PAUSE`: retract configurable `variable_retract` (default `2.0 mm`, guarded
      by `can_extrude`), save & turn off part fan and `auxiliary_fan`, optional
      `variable_standby_temp` (default `0` = hold temperature).
    - `RESUME`: restore saved fan speeds, unretract when `can_extrude`.
    - `END_PRINT` / `CANCEL_PRINT`: optional post-print hotend cooldown fan loop
      (`_COOLDOWN_FAN`, stops at `40 °C`, cancelled immediately on `START_PRINT`).
  - **Verification:** Verify `tests/test_resume_reheat.py` + new pause/resume and
    cooldown macro unit tests.

- [x] **M7 — Missing sensors (`mcu_temp`, `nozzle_mcu_temp`), F021 `board_dissipation_fan` (`PA0`), & optional rear spool switch (`!PA5`)**
  - **Source:** `K2_Series_Klipper` (`F008`/`F021` `printer.cfg`).
  - **Plan:**
    - Add `[temperature_sensor mcu_temp]` and `[temperature_sensor nozzle_mcu_temp]`
      to `config/mainline_stage2.cfg` (propagates to K2 Plus; verified live on
      `192.168.1.146`).
    - Add F021 `[output_pin board_dissipation_fan]` (`pin: PA0`) on F021 and strip
      cleanly in `tools/k2plus/make_k2plus_cfg.py` (where `PA0` is `exhaust_fan`).
    - Document optional rear spool switch (`!PA5`) in override examples.
  - **Verification:** Unit tests checking pin exclusivity on F021 vs K2 Plus;
    live temperature sensor readings on `192.168.1.146`.

- [x] **M8 — Slicer compatibility macros (`M205`, `M900`, `G29`, `NOZZLE_PID`, `NOZZLE_PID_HIGH`, `BEDPID`, `INPUTSHAPER`) & `BELT_TENSION` maintenance reset**
  - **Source:** `K2_Series_Klipper`, `k2-improvements`.
  - **Plan:**
    - Add `M205` (`SQUARE_CORNER_VELOCITY`), `M900` (`PRESSURE_ADVANCE`), `G29`
      (`BED_MESH_CALIBRATE`), `BEDPID`, `NOZZLE_PID`, `NOZZLE_PID_HIGH`, and
      `INPUTSHAPER` macros to `config/mainline_stage2.cfg` (propagates to K2 Plus).
    - Auto-reset `hark_maintenance` `belt_tensioning` counter on successful
      `BELT_TENSION` completion in `k2-extras/k2_belt_tension.py`.
  - **Verification:** Macro tests + `tests/test_k2_belt_tension.py`.

- [x] **M9 — K2 Plus kinematic limits alignment (`max_accel`, `max_z_velocity`, `max_z_accel`)**
  - **Source:** `K2_Series_Klipper` (`F008` `printer.cfg`).
  - **Plan:** Align K2 Plus `[printer]` limits in `tools/k2plus/make_k2plus_cfg.py`
    from inherited F021 beta caps (`max_accel: 20000`, `max_z_velocity: 20`,
    `max_z_accel: 500`) to stock validated K2 Plus limits (`30000`, `30`,
    `1000`) while keeping safe probing/homing speeds and passing all existing
    K2 Plus tests.
  - **Verification:** Unit tests + `k2plus-cfg-sync`.

---

## Deferred / Broader-Scope Roadmap (Out of Current Sprint)

| ID | Area | Notes |
| --- | --- | --- |
| **D1** | Multi-CFS (2–4 boxes + RGB flush fallback) | `k2_cfs.py` currently supports a single 4-slot box (`T0`–`T3`). Multi-box addressing (`0x01`–`0x04`), buffer selection, and RGB-distance flush volume fallback require multi-box hardware testing. |
| **D2** | K2 Pro (`F012`) & K2 Plus `structure_version=1` | Hardware definitions and `make_k2pro_cfg.py` generator for F012 (`300×300×300`) and revised F008 `structure_version=1` board pinouts; waiting on hardware access. |
| **D3** | Cartographer v3/v4 probe support | Requires `usb_bridge_new` / USB serial helper and `is_non_critical` MCU patch from `k2-improvements/features/cartographer`. |
| **D4** | PC bed-shimming calculator (`bedlevel.py`) | Optional workstation script that reads a Moonraker bed mesh and computes physical foil/tape shim thickness per grid point (`k2-improvements/tools/bedlevel.py`). |
| **D5** | Stock `1.1.8.0` FOC servo tuning params (`motor_control.cfg`) | **Completed (`64990cc`) & live-verified.** Ported RAM-only (`0x06`) parameter encode/decode, safety blocklist (calibration `0x09`/`0x0a`/`0x19` & FAL `0x5e`/`0x6e`, never flash `0x07`), read-before-write + apply + read-back verification at wake, `MOTOR_SYS_PARAM`, `MOTOR_PARAM_STATUS`, and full stock `1.1.8.0` K2 Plus defaults (`0xbc=0.1` on `x/y/z/z1`, `x` `0x46=100` with `300 → 100` XY homing toggle, `z/z1` leadscrew `0x46=100 / 0x56=0.035 / 0x57=2.0`) informed by Jacob10383's `motor_control.py` / `motor_map.json`. |
| **D6** | Intentionally omitted / replaced features | **Nozzle-camera optical calibration + Load-Cell Sensor Fusion (`k2vision` + `k2_nozzle_cam.py`) — Completed & live-verified (`docs/NOZZLE-CAM-VISION.md`).** Replaced Creality's closed `master-server` + `EMdetection` + `cam_sub_app` nozzle-cam calibration with a 100% open-source pure-Rust static ARMv7 musl CV binary (`k2vision`, zero OpenCV/NCNN/cloud deps, 19/19 Rust unit/CLI tests) and `[k2_nozzle_cam]` Klipper extra (`NOZZLE_CAM_SNAPSHOT`, `NOZZLE_CAM_FOCUS_SWEEP`, `NOZZLE_CAM_CALIBRATE_OFFSET`, `NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_PA_FUSED`, `NOZZLE_CAM_FLOW_CAL`, automatic `0.2–1.2 mm` `nozzle_diameter` scaling, cold-start `140 °C` cool-wipe, `BED_MESH_CLEAR`, `Z_TILT_ADJUST`, transient local `3×3` Lagrange mesh `_nozzle_cam_tmp`, and `6 s` post-reheat settle). Live-verified on `192.168.1.146` with the **`0.8 mm` Unicorn nozzle** (`NOZZLE_CAM_PA_FUSED` in one heat cycle): load-cell `FLOW_CAL_RUN` measured `20.0 mm³/s` melt knee (`cap=16.5 mm³/s`) capping optical print speed to `46.2 mm/s` (`14.0 mm³/s`); load-cell `TEST_PRESSURE_ADVANCE` (`k2pa`, `2→14 mm³/s`) measured `0.0492 s` and auto-centered the 7-point optical sweep (`0.0123..0.0861`); optical `MODE=nested` (`pair_dy=3.2 mm`) solved **`best_pa=0.0461`** (`corr=-0.977`, `confidence=0.83`, **`empirical_scale=0.94` strong agreement**, optical Z-squish `1.13 mm` vs `0.92 mm` cmd; saved `PA=0.0461` to Slot `E`), alongside calibrated `offset_x=-0.25 mm`, `offset_y=-20.80 mm`, `capture_z=12.0 mm`, and 3-layer cross-hatched `NOZZLE_CAM_FLOW_CAL MODE=patch`. Still intentionally omitted: closed spaghetti/first-layer NCNN models (`yolo_attention`), cached `MESH_IF_NEEDED`, Entware/Fluidd/Obico/Tailscale overlays, and stock MCU firmware sources. |

---

## Post-Sprint Items (`G1`–`G6`)

Items surfaced during H1–H6, M1–M9, D5, live `192.168.1.146` testing, and review
of [`Jacob10383/k2-plus-custom-firmware`](https://github.com/Jacob10383/k2-plus-custom-firmware)
(`54d761bf`):

| ID | Status | Priority | Area | Details |
| --- | --- | --- | --- | --- |
| **G1** | **Done** (`10d29dd`) | Medium-High | **Upstream Moonraker packaging (`v0.9.3`, API `1.4.0`)** | Packaged upstream `Arksine/moonraker` `v0.9.3` declaratively via `pkgs.fetchFromGitHub` in `flake.nix` + `patches/moonraker/0001-pillow-8-compat.patch`, installed atomically to `/mnt/UDISK/moonraker-mainline` leaving stock `/usr/share/moonraker` untouched. Auto-migrated LMDB → SQLite (`moonraker-sql.db`) on live printer with `warnings: []`, `failed_components: []`, and all 5 `systemd_cli` services `active/running`. |
| **G2** | **Done** (`b86bb57`) | Medium | **Cutter & motor calibration commands (`CALIBRATE_CUT_POS`, `MOTOR_CALIBRATE`)** | Added `MOTOR_CALIBRATE` (opcodes `0x04` electrical offset & `0x03` 2-stage extruder encoder with `0xC0` progress filtering, `CONFIRM=1`, filament-unload, and printing interlocks), `CFS_CUTTER_CALIBRATE METHOD=STALL` automatic `x` `0x46` Kp `300 → 100` stiffening/restore, and stock-compatible `[gcode_macro CALIBRATE_CUT_POS]`. |
| **G3** | **Done** (`1b4e5d2`) | Low-Medium | **Motor MCU native `temperature_sensor` objects & extruder build-default check** | Added `mcu_temperature_sensors` registering native `temperature_sensor motor_<axis>_mcu` objects in `heaters.available_sensors` (`x, y, e` on K2; `x, y, z, z1, e` on K2 Plus, 15 s idle poll deferred while `stall_armed`), plus read-only wake check of `0x29`/`0x2b` (`R=2.00 ohm, Ke=0.0463 (ok)` on live printer). |
| **G4** | **Done** (`53d0561`) | Low-Medium | **`k2busd` (Rust) protocol guardrails & CLI parity** | Enforced motor TX safety guardrails inside `BusController::xfer` (blocking opcode `0x07` flash and `0x09`/`0x0a`/`0x19`/`0x5e`/`0x6e` writes before hitting `/dev/ttyS5`) and added `k2busd ctl faults|temps|param read|param write` (560.9 KiB static ARMv7 musl binary). |
| **G5** | **In Progress** (`27bdebf`) | High (Ops) | **Supervised physical-hardware validation backlog (`192.168.1.146`)** | **Verified live (`27bdebf`):** `G28` with D5 `0x46` `300 → 100` toggle under motion, `KZ_ALIGN_BOTTOM` (`H3`), `Z_TILT_ADJUST` (`0.0025 mm`) + follow-up `G28 Z` keeping tilt, `SCREWS_TILT_CALCULATE` (`M1`, 0.20 mm corner spread), `INPUTSHAPER` (`3hump_ei @ 83.6 Hz` X, `mzv @ 40.8 Hz` Y; verified `0011-shaper-calibrate-wait-moves.patch`), `FAN_MIN_CAL` (`8%` min), `M141 S45 → S0` chamber PTC/fan/M4 exhaust interlock, 60 °C 9×9 `BED_MESH_CALIBRATE` (`0.565 mm` range, saved `default`), and PLA `PA_CAL_STATIC` (`0.0579 × 1.34 = 0.0775` saved to Slot `E`). **Remaining:** high-temp extruder PID `>280 °C` (`H5`), full `M191` chamber soak (`M4`), live test print + `PAUSE`/`RESUME` (`M6`) + PLR (`M5`), and optional `--ssh-key` Dropbear hardening (`H6`). |
| **G6** | **Done** | Low | **Self-healing `x` Kp restore after aborted homing & MCU deprecation watch** | `k2_motor_bus` tracks verified RAM `0x46` parameters (`_verified_sys_params`) and `_temp_x_kp`, exposes `x_kp_unrestored` (alongside `stall_armed`) in `get_status()`, and automatically self-heals un-restored `x` (`0x81`) `Kp` (`0x46`) on `MOTOR_STALL_MODE DATA=2` and `START_PRINT` with idempotent single-write skip when already restored and verified. Continues tracking upstream Klipper deprecation notice for stock MCU features (`STEPPER_BOTH_EDGE`, `spi_set_sw_bus`). |

---

## Architecture Note: 100% Zero-Python Pure-Rust Firmware (`k2bin`)

Measured on live K2 Plus (`192.168.1.146`, dual-core ARMv7 Cortex-A7 @ `1.2 GHz`, `483 MiB` usable DRAM, **`~399 MiB` (`82.5%`) free RAM** alongside **`~51.8 MiB` `mlockall`-pinned** real-time pages, `0` swap used, **`29.8 MiB`** `zstd -19` SquashFS / **`14` `/nix/store` paths** / **`42.5 MiB`** USB OTA `.img`):

- **Zero Runtime Interpreter / Daemon Bloat:** Eliminates **`100%`** of Python, Bash, OpenSSL (`wpa_supplicant` uses internal TLS), `s6`/`execline`/`skalibs`, `nginx`, `iproute2` (dual-NIC policy routing uses BusyBox `ip`), and `sqlite`, shrinking the compressed SquashFS OS from `78.65 MiB` (Phase 0) → `47.88 MiB` (Sprint 1) → **`29.8 MiB`** (`<10%` of the `300 MiB` A/B slot) and the USB OTA `.img` to **`42.5 MiB`** (`<1/3` of stock Creality's `138.9 MiB` `.img`).
- **12-Crate Pure-Rust Workspace (`301` Cargo unit/integration tests, single `~9.0 MiB` fat-LTO Cortex-A7 NEON/VFPv4 static ARMv7 musl `k2bin` binary):**
  - **`k2bin`:** Dispatches all 12 applets (`s6-svscan`, `s6-svc`, `s6-svstat`, `systemctl`, `k2init`, `k2klippy`, `k2raker`, `k2cam`, `k2busd`, `k2gcode`, `k2pa`, `k2vision`, plus `preprocess-cancellation`) via `argv[0]` symlinks from one shared SquashFS inode.
  - **`k2init` (`PID 1`, `~72 KiB` `RssAnon`):** Static pure-Rust `s6-svscan` supervisor + binary-compatible `s6-svc`, `s6-svstat`, and `systemctl` control tools.
  - **`k2klippy` (`CPU1`, `~36.6 MiB` flat `O(1)` RSS during active prints, `27.6%` median `CPU1` load):** Pure-Rust Klipper host + 7-tag/17-filter Jinja2 macro AST compiler & runtime + signed-VLQ MCU `msgproto` dictionary engine + bounded `O(1)` 64 KiB `VirtualSdcard` streaming (`POSIX_FADV_DONTNEED` + `2.75s` lookahead gating) + `SMART_HOME_Z` warm fast-homing (`100.4s` cold → `9.8–15.0s` warm, `<1 µm` Z repeatability, cumulative `hark_z_tilt.json`), linking **`k2chelper`** (`#![no_std]` kinematics, `trapq` with `MoveRing` auto-compaction, `stepcompress`, `serialqueue`), **`k2fast`** (`2,048`-move / `750 ms` 7-segment S-curve jerk-limited motion planner & G-code/arc/exclude-object fastpath), **`k2prtouch`** (NEON HX711 load-cell delta-zip decoder, IIR/triplet filter, 9-rule contact detector, & 1600 Hz `lis2dw` unpacker), **`k2pa`** (load-cell PA & radix-2 FFT Welch PSD shaper solver), **`k2vision`** (NEON `vld3.8` `PF2`-gated toolhead microscope CV & sensor fusion), and **`k2busd`** (closed-loop FOC servo & 4-slot CFS client) **natively in-process with zero CFFI and zero subprocess forks**.
  - **`k2raker` (`CPU0`, `~6.1 MiB` total RSS):** Moonraker `API 1.4.0` HTTP/WebSocket JSON-RPC and `.gz`-only zero-copy `sendfile(2)` Hark Mainsail directly on **`:80`, `:4409`, `:4408`, and `:7126`** (`~19 ms` median latency) with transparent `flate2` gunzip fallback, `/webcam/*` WHEP signaling proxy to `k2cam`, `POSIX_FADV_DONTNEED` upload/download page-cache hygiene, read-only `moonraker-sql.db` B-tree migration, direct `/tmp/klippy_uds` `hark_cfs_slots.lanes` → `lane_data` sync, and zero-fork `s6` supervision (**`0.00 forks/s`**).
  - **`k2cam` (`236 KiB` `RssAnon`), `k2busd` (`~9.6 MiB` RSS), & `k2gcode`:** V4L2 `mmap` hardware H.264 WebRTC WHEP streamer, single-owner `/dev/ttyS5` RS485 daemon with hardware TX safety guardrails, and streaming G-code object preprocessor + metadata/thumbnail extractor.
  - **`helix-screen` (`v1.1.2`, C++/LVGL)** runs natively on `/dev/fb0` on `CPU0`.
- **Hard Real-Time Kernel & Scheduling Envelope (Live-Verified on `192.168.1.146`):**
  - Mainline Linux `6.18.64-k2plus` compiled with `CONFIG_RCU_NOCB_CPU=y`, booted with `irqaffinity=0 rcu_nocbs=1` and `vm.swappiness=10` so `CPU1` handles **only** `k2klippy` and `ttyS2`/`ttyS3` `ASYNC_LOW_LATENCY` MCU UART interrupts (`0` Wi-Fi/MMC/USB/RCU interruptions on `CPU1`).
  - `mlockall(MCL_CURRENT | MCL_FUTURE)` pins `k2klippy` and `k2busd` with **`SCHED_FIFO 80`** (`mcu` & `nozzle_mcu` `serialqueue`), **`SCHED_FIFO 50`** (`k2klippy` `CPU1` motion/host reactor), and **`SCHED_FIFO 40`** (`k2busd` `CPU0` RS485).
  - Verified across **`301` Cargo tests + `593` Python/OS/kernel/OTA reference unit tests + `16` ARMv7 QEMU Zero-Python system integration checks + live K2 Plus multi-bus & 150-layer heated 3DBenchy verification** (`1,297.55 s` / `21m 37.55s` total duration vs `1,521.40 s` cold-Z baseline and `1,569–1,601 s` Python stack; `0` stalls, `0` RS-485 bus errors, `0` invalid MCU packets, `~387–396 MiB` free RAM).

---

## Live Printer Audit (`192.168.1.146`, Stock `1.1.8.0` & Deployed OpenKlipper)

Audited on 2026-12-05 prior to deploy:

- **Deployed OpenKlipper (`88fd1c7`)**: `k2-openklipper.cfg`, `nginx.conf`,
  `moonraker-mainline.init`, `k2busd.init`, `k2cam.init`, `wifi-open.init`,
  `tune-open.init`, and `printer-overrides.cfg` matched the repository with zero
  functional drift.
- **Drift caught & fixed**: `/etc/init.d/helixscreen` and
  `/mnt/UDISK/helixscreen/platform/hooks.sh` were one commit behind because
  `install.sh` did not refresh them on updates. `install.sh` now syncs both
  declaratively whenever `/mnt/UDISK/helixscreen` is installed.
- **Live stock `1.1.8.0` (`F008_CR0CN240319C13`) vs public `K2_Series_Klipper`**:
  - Confirmed `M141` exhaust-vs-PTC interlock (stock `1.1.8.0` explicitly zeroes
    `chamber_fan` / `fan1` when `S > 40`, matching our M4 fix).
  - Confirmed `END_PRINT_Z_SAFE` (+2 mm Z hop, already in our `END_PRINT`).
  - Confirmed `1.1.8.0` `input_shaper` defaults (`50.8 / 23.6`, already in
    `make_k2plus_cfg.py`) and `gcode_arcs` tightening (`0.012`, superseded by our
    accuracy-bounded `max_deviation: 0.01`).
  - Noted new `motor_control.cfg` FOC PID/LESO parameters & `MOTOR_SYS_PARAM ID=70`
    homing toggle (tracked in D5 above).
- **Post-deploy live verification (`192.168.1.146`, 2026-12-05):**
  - Klipper `ready`, `motors_ready: True`, zero errors in `klippy.log`.
  - `output_pin extruder_fan` (`0.0`), `temperature_sensor mcu_temp` (`33.3 °C`,
    GD32F303XE), `temperature_sensor nozzle_mcu_temp` (`52.2 °C`, GD32F303XB),
    `screws_tilt_adjust`, `k2_z_align` (`retries=5, retry_tolerance=10`),
    `extruder` (`390 °C`, `high_temp_value=280`, `pid_kp_high_temp=16.443`),
    `heater_bed` (`135 °C`), `[printer]` (`30000 / 30 / 1000`) all verified live.
  - Webhooks `force_stop_homing` (`can_force_stop_homing: True`) and
    `zdown_force_stop` verified non-destructive via `/tmp/klippy_uds`.
  - Moonraker `systemd_cli` provider reporting `klipper`, `moonraker`,
    `klipper-k2busd`, `webcamd`, and `KlipperScreen` as `active / running`.
  - SSH password login kept enabled (`PasswordAuth=on`, `RootPasswordAuth=on`);
    `harden-open.sh audit` passed cleanly.
  - **D5 motor RAM overrides (`64990cc`):** All 11 stock `1.1.8.0` overrides
    applied and read-back verified on wake (`0a=0` decoded cleanly; `0` bus
    errors / retries), live `MOTOR_SYS_PARAM NUM=1 DATA=1 ID=70` (`100 → 300 →
    100`) verified, FAL write (`ID=94`) refused cleanly, and >6.5 min idle
    stability check passed (`11 ok / 0 mismatch / 0 error`, all 5 motors `ok`,
    temps `43.5–52.7 °C`).
  - **G1–G4 post-sprint items (`53d0561`–`10d29dd`):**
    - `G1`: Upstream Moonraker `v0.9.3-k2-open` (`API 1.4.0`) running from
      `/mnt/UDISK/moonraker-mainline` (26 MB RSS), auto-migrated `data.mdb` →
      `moonraker-sql.db`, `warnings: []`, `failed_components: []`, all 5
      `systemd_cli` services `active/running`.
    - `G2`: `MOTOR_CALIBRATE` filament-loaded interlock and `CALIBRATE_CUT_POS`
      `CONFIRM=1` guard verified non-destructively.
    - `G3`: All 5 `temperature_sensor motor_{x,y,z,z1,e}_mcu` objects live in
      `heaters.available_sensors` & Moonraker `data_store` (`41.2–51.2 °C`),
      extruder check `R=2.00 ohm Ke=0.0463 (ok)`.
    - `G4`: `k2busd ctl faults|temps|param read x 0x46` verified live with `0`
      bus errors; `k2busd ctl xfer` hard-blocked both `0x07` flash and `0x5e`
      FAL writes at the Rust daemon boundary.

---

## Verified Non-Issues

- **Chamber thermistor (`PC5`):** K2-OpenKlipper uses `EPCOS 100K B57560G104F`
  while stock uses `NTC 100K MGB18-104F39050L32`. Computed from upstream
  `temperature_sensors.cfg`, the Steinhart-Hart delta is only `+0.30 °C` at
  `35 °C` and `+0.66 °C` at `60 °C`. Keeping EPCOS on both `chamber_temperature`
  and `chamber_heater` prevents conflicting chamber readouts.
- **`axis_twist_compensation`:** Already present in upstream Klipper and
  intentionally disabled for zero-offset nozzle probes in
  `patches/klipper/0001-upstream-cherrypicks.patch`.
- **`k2_belt_tension.py`:** Improves on stock `belt_mdl.py` by disabling only
  X/Y motors (preventing K2 Plus bed drop from `M84`) and parking inside
  `purge_safe_y`.
- **Previously stale `PROJECT-STATUS.md` gaps:** Bed 110 V / 220 V power
  calibration (`hark_bed_power.py`), saved Z-tilt (`0007-z-tilt-save-load.patch`),
  maintenance counters (`hark_maintenance.py`), first-layer pause
  (`FIRST_LAYER_PAUSE`), silent mode (`SILENT_MODE`), and chamber fan control
  (`_CHAMBER_FAN`) are implemented in K2-OpenKlipper, and all rough edges from
  that pass (`H4`, `H5`, `M4`, `M5`, `M8`) are now resolved above.
