# K2 Parity Master Plan

Comprehensive gap analysis and implementation tracker comparing **K2-OpenKlipper**
against:

- [`CrealityOfficial/K2_Series_Klipper`](https://github.com/CrealityOfficial/K2_Series_Klipper) (snapshot `bc0a520`)
- [`Jacob10383/k2-improvements`](https://github.com/Jacob10383/k2-improvements) (snapshot `cc487ab`)

Baseline commit: `88fd1c7` (`0.4.25-alpha.1`).
Verification printer: K2 Plus (`F008` / `CR0CN240319C13`, stock FW `1.1.8.0`).

---

## Declarative & Safety Invariants

Every change in this plan must satisfy all of the following before commit:

1. **Declarative Nix capture:** All new patches, extras, scripts, shims, init files,
   and deploy flags are wired into [`flake.nix`](../flake.nix),
   [`tools/assemble.py`](../tools/assemble.py), [`install.sh`](../install.sh),
   [`uninstall.sh`](../uninstall.sh), [`nix/deploy.py`](../nix/deploy.py),
   [`nix/build-stripped-img.py`](../nix/build-stripped-img.py), and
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

- [ ] **H1 — Wire `[output_pin extruder_fan]` (`nozzle_mcu:PB1`)**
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

- [ ] **H2 — Restore heater `max_temp` PID overshoot headroom**
  - **Source:** `K2_Series_Klipper` (`F008`/`F021` `printer.cfg`).
  - **Gap:** K2 Plus sets `[heater_bed] max_temp: 125` and `[extruder] max_temp: 350`,
    which matches the exact `START_PRINT` maximums (`120 °C` bed / `350 °C` nozzle)
    with little or zero PID overshoot headroom (stock uses `135` / `390`). F021
    similarly sets `[heater_bed] max_temp: 115` vs `110 °C` cap and `[extruder]
    max_temp: 350` vs `350 °C` cap (stock F021 uses `135` / `390`).
  - **Plan:**
    - Set `[heater_bed] max_temp: 135` and `[extruder] max_temp: 390` in
      `config/mainline_stage2.cfg` and `tools/k2plus/make_k2plus_cfg.py` (matching
      stock F008/F021 hardware limits while keeping `START_PRINT` software clamps
      at `110`/`120 °C` bed and `350 °C` nozzle).
    - Add unit test ensuring `max_temp >= START_PRINT_max + 15 °C` on both models.
  - **Verification:** Unit tests + `k2plus-cfg-sync`.

- [ ] **H3 — `k2_z_align.py` dual-Z `retry_tolerance` loop & `zdown_force_stop` webhook**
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

- [ ] **H4 — Reset `SILENT_MODE` cleanly across print lifecycle**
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

- [ ] **H5 — Complete high-temp extruder PID (`>280 °C`) support**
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

- [ ] **H6 — Declarative Dropbear SSH key provisioning & guarded password hardening**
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

- [ ] **M1 — Configure `[screws_tilt_adjust]` for K2 Plus**
  - **Source:** `k2-improvements` (`features/screws_tilt_adjust`).
  - **Plan:** Add `[screws_tilt_adjust]` with K2 Plus bed screw coordinates
    (`45,28`, `307,28`, `307,314`, `45,314`, `CW-M4`) and a `SCREWS_TILT_CALCULATE`
    wrapper macro (runs `Z_TILT_ADJUST` first if not applied unless `SKIP_Z_TILT=1`)
    in `tools/k2plus/make_k2plus_cfg.py` -> `config/mainline_stage2_k2plus.cfg`.
  - **Verification:** Unit test checking coordinates, screw thread, and macro
    forwarding; live object check on `192.168.1.146`.

- [ ] **M2 — Non-destructive homing abort webhook (`force_stop_homing`)**
  - **Source:** `k2-improvements` (`features/abort_homing`).
  - **Plan:** Add `patches/klipper/0009-webhooks-force-stop-homing.patch`
    registering the `force_stop_homing` webhook endpoint and exposing
    `can_force_stop_homing: True` in `webhooks.get_status()`, using upstream
    Klipper's current `toolhead`/`motion_queuing` drip completion API so homing can
    be aborted safely without an emergency shutdown.
  - **Verification:** Unit test exercising drip-move preemption + status field;
    live query of `webhooks` status on `192.168.1.146`.

- [ ] **M3 — Moonraker `[machine]` service control & host power shims for OpenWrt `procd`**
  - **Source:** `k2-improvements` (`features/moonraker-services`).
  - **Plan:** Inspect Creality Moonraker's `SupervisordProvider` on `192.168.1.146`
    and ship shellcheck-clean OpenWrt wrapper shims under `system/bin/` deployed
    declaratively to `/mnt/UDISK/okl-bin` (added to `moonraker-mainline.init`
    `PATH` and `/etc/profile.d/okl-bin.sh`, removed by `uninstall.sh`). Switch
    `system/moonraker-mainline.conf` and `install.sh` migration from
    `provider: none` to the exact supported provider so Mainsail/Fluidd/HelixScreen
    can inspect and restart `klipper`, `moonraker`, `k2busd`, `k2cam`,
    `helixscreen`, `nginx`, and `wifi-open`, plus reboot/shutdown cleanly.
  - **Verification:** Unit tests for shims, `shellcheck`, `bundle-no-nix-shebangs`,
    `bundle-layout`, and live `/machine/system_info` check on `192.168.1.146`.

- [ ] **M4 — Chamber heating ergonomics (exhaust-vs-PTC interlock, `M191` bed-assist, `START_PRINT` `CHAMBER_TEMP`/`SOAK_TIME`)**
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

- [ ] **M5 — `hark_plr.py` K2 Plus saved Z-tilt restore, chamber fan target restore, & optional `resume_z_offset`**
  - **Source:** `K2_Series_Klipper` (`virtual_sdcard.py`, `z_tilt.py`).
  - **Plan:**
    - On K2 Plus PLR resume after `KZ_ALIGN_BOTTOM`, reapply saved `z_tilt`
      adjustments via `Z_TILT_APPLY_SAVED` before computing `_apply_z_frame` so
      dual-Z alignment matches the pre-outage plane.
    - Persist and restore `_CHAMBER_FAN` target (`M141 S...`) and `exhaust_fan`
      state alongside `chamber_heater`.
    - Add optional `resume_z_offset` config option (default `0.0`).
  - **Verification:** Unit tests in `tests/test_hark_plr.py`.

- [ ] **M6 — `PAUSE` / `RESUME` retraction, fan save/restore, optional standby temp, & `END_PRINT` cooldown fan**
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

- [ ] **M7 — Missing sensors (`mcu_temp`, `nozzle_mcu_temp`), F021 `board_dissipation_fan` (`PA0`), & optional rear spool switch (`!PA5`)**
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

- [ ] **M8 — Slicer compatibility macros (`M205`, `M900`, `G29`, `NOZZLE_PID`, `NOZZLE_PID_HIGH`, `BEDPID`, `INPUTSHAPER`) & `BELT_TENSION` maintenance reset**
  - **Source:** `K2_Series_Klipper`, `k2-improvements`.
  - **Plan:**
    - Add `M205` (`SQUARE_CORNER_VELOCITY`), `M900` (`PRESSURE_ADVANCE`), `G29`
      (`BED_MESH_CALIBRATE`), `BEDPID`, `NOZZLE_PID`, `NOZZLE_PID_HIGH`, and
      `INPUTSHAPER` macros to `config/mainline_stage2.cfg` (propagates to K2 Plus).
    - Auto-reset `hark_maintenance` `belt_tensioning` counter on successful
      `BELT_TENSION` completion in `k2-extras/k2_belt_tension.py`.
  - **Verification:** Macro tests + `tests/test_k2_belt_tension.py`.

- [ ] **M9 — K2 Plus kinematic limits alignment (`max_accel`, `max_z_velocity`, `max_z_accel`)**
  - **Source:** `K2_Series_Klipper` (`F008` `printer.cfg`).
  - **Plan:** Review conservative beta caps in `tools/k2plus/make_k2plus_cfg.py`
    (`max_accel: 12000`, `max_z_velocity: 10`, `max_z_accel: 200`) against stock
    validated K2 Plus limits (`30000`, `30`, `1000`) and align cleanly while
    keeping safe `START_PRINT` / probing speeds and passing all existing K2 Plus
    tests.
  - **Verification:** Unit tests + `k2plus-cfg-sync`.

---

## Deferred / Broader-Scope Roadmap (Out of Current Sprint)

| ID | Area | Notes |
| --- | --- | --- |
| **D1** | Multi-CFS (2–4 boxes + RGB flush fallback) | `k2_cfs.py` currently supports a single 4-slot box (`T0`–`T3`). Multi-box addressing (`0x01`–`0x04`), buffer selection, and RGB-distance flush volume fallback require multi-box hardware testing. |
| **D2** | K2 Pro (`F012`) & K2 Plus `structure_version=1` | Hardware definitions and `make_k2pro_cfg.py` generator for F012 (`300×300×300`) and revised F008 `structure_version=1` board pinouts; waiting on hardware access. |
| **D3** | Cartographer v3/v4 probe support | Requires `usb_bridge_new` / USB serial helper and `is_non_critical` MCU patch from `k2-improvements/features/cartographer`. |
| **D4** | PC bed-shimming calculator (`bedlevel.py`) | Optional workstation script that reads a Moonraker bed mesh and computes physical foil/tape shim thickness per grid point (`k2-improvements/tools/bedlevel.py`). |
| **D5** | Intentionally omitted / replaced features | On-board Creality closed AI (`EMdetection`/`yolo_attention`, replaced by external AI / `k2cam`), cached `MESH_IF_NEEDED` (replaced by validated adaptive mesh with contamination guard), Entware/Fluidd/Obico/Tailscale overlays (replaced by declarative Nix deploy + Mainsail + HelixScreen), and stock MCU firmware sources. |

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
  (`_CHAMBER_FAN`) are already implemented in K2-OpenKlipper; remaining rough
  edges are tracked in H4, H5, M4, M5, and M8 above.
