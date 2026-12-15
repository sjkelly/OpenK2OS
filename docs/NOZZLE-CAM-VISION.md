# K2 Plus Open-Source Nozzle-Camera Optical Calibration (`k2vision`)

100% open-source, pure-Rust optical calibration and inspection pipeline for the
Creality K2 Plus (`F008`) toolhead nozzle camera — replacing Creality's closed
`master-server` + `yolo_attention` + `EMdetection` + `cam_sub_app` stack with
the native **`k2vision`** crate linked **directly in-process inside `k2klippy`**
(and also exposed as the `k2vision` CLI applet inside `k2bin`).

Zero Creality daemons, zero cloud telemetry, zero OpenCV/NCNN C++ dependencies.

---

## 1. Verified Hardware (`192.168.1.146`, K2 Plus `F008`)

Live-probed directly on the printer:

| Property | Value |
| --- | --- |
| **Power control** | SoC `PF2` = `/sys/class/gpio/gpio162` (active-low: `0` = ON, `1` = OFF) |
| **USB hub port** | Internal EHCI hub port `1-1.2` (`usb-sunxi-ehci-1.2`) |
| **USB VID:PID / Product** | `32e6:9221` — `XWF-1080p6 Camera` |
| **Kernel driver** | Standard Linux `uvcvideo` |
| **Device symlink** | `/dev/v4l/by-id/sub-video*` (created by `/etc/hotplug.d/usb/60-v4l`) |
| **Capture formats** | Discrete `MJPG`: `1600×1200`, `1280×720`, `800×600`, `640×480`, `640×360` @ `5 fps` |
| **Lighting & AE** | Built-in coaxial white LEDs turn on automatically with `gpio162 = 0`; V4L2 AE (`exposure_auto=3`) needs `warmup_frames=10` (~2.0 s) on cold power-up and `3` on subsequent `--no-power` frames |
| **Live-calibrated geometry** | `offset_x ≈ -0.25 mm`, `offset_y ≈ -20.80 mm` (`±0.03 mm` repeatability across 4 independent prints; camera sits ~`20.8 mm` behind `+Y` and `0.25 mm` right `+X` of nozzle, pointing straight down with zero Z-parallax), `cam_rotation ≈ +1.2°`, sharpest focus at **`Z = 12.0 mm`** (`~48.5 px/mm`, FOV `33 × 25 mm`, bright coaxial-LED center `~16 × 14 mm`) |

*(Distinct from the chamber camera `1d6c:0103 CREALITY CAM` on `3-1:1.0` →
`/dev/v4l/by-id/main-video0` H.264 stream owned by `k2cam`.)*

---

## 2. Why Pure-Rust Classical CV (Not Black-Box Neural Nets)

1. **Resolution advantage:** At `1600×1200` and `Z = 12.0 mm` (`~48.5 px/mm`,
   i.e., **~20.6 µm/px**), a `0.45 mm` extrusion bead spans ~`22–40 px` —
   plenty of resolution for sub-pixel edge and geometry fitting.
2. **Sparkle-immune textured-PEI segmentation:** Textured black PEI under the
   coaxial white LED produces intense `220–255` specular glints (`5–14 px`) next
   to pitch-black valleys (`0–5`). `k2vision` applies an exact O(W·H) separable
   isotropic octagonal grayscale morphological opening (`erode → dilate`, `r = 7`
   at `1600×1200`, 99.5% circular) plus closing (`dilate → erode`), flattened
   against a single halo-free 2-pass masked IRLS 2D quadratic `open_luma`
   surface (`bright_fg = (open_luma - bg_open)+`, `dark_fg = (bg_open - close_luma)+`,
   plus border-neutralized opened chroma). Bare-PEI glints drop from `255` to
   `< 8` while opaque, dark, and colored/translucent filaments remain `150–230`
   SNR across PLA, PETG, ABS, ASA, and TPU.
3. **Self-calibrating scale:** Known pattern spacing (chevron leg length or
   parallel-line pitch) provides an in-frame `px/mm` ruler, eliminating
   sensitivity to small Z focus variations.
4. **Transparent diagnostics & confidence gating:** Every run writes an
   annotated summary PNG (viewable directly in Mainsail) showing fitted legs,
   measured widths, and per-candidate score curves. Low-confidence runs refuse
   to overwrite `hark_cfs_slots.json`.
5. **Static ARMv7 musl footprint:** Cross-compiled declaratively via Nix + `zig cc`
   (`armv7-unknown-linux-musleabihf`) using only `libc`, `serde`, `serde_json`,
   `zune-jpeg`, and `png` — zero dynamic shared library dependencies.

---

## 3. `k2vision` CLI & Subcommands

All subcommands emit structured JSON to `stdout` (matching `k2pa` and `k2busd`)
and return non-zero only on hard I/O or usage errors (low-confidence analyses
return exit `0` with `"ok": false` and `"reason"` so Klipper macros can handle
them cleanly).

### 3.1 `k2vision capture`
Powers on `gpio162` (with RAII `Drop` guaranteeing power-off on exit/error
unless `--keep-power` is requested during a multi-shot scan), waits for
`/dev/v4l/by-id/sub-video*`, opens V4L2 `MJPG` at `1600×1200`, discards warm-up
frames for auto-exposure settling, computes focus & exposure quality metrics,
and writes the JPEG (and optional PNG).

```sh
k2vision capture \
  --out /tmp/shot.jpg \
  --width 1600 --height 1200 \
  --warmup-frames 5 \
  [--gpio /sys/class/gpio/gpio162/value] \
  [--device /dev/v4l/by-id/sub-video2] \
  [--keep-power] [--no-power]
```

JSON response:
```json
{
  "ok": true,
  "device": "/dev/v4l/by-id/sub-video2",
  "width": 1600,
  "height": 1200,
  "bytes": 148320,
  "focus_score": 412.7,
  "mean_luma": 118.4,
  "clipped_dark_pct": 0.4,
  "clipped_bright_pct": 0.1,
  "out": "/tmp/shot.jpg"
}
```

### 3.2 `k2vision focus`
Scores a stack of `Z=image` inputs using Tenengrad gradient energy + Laplacian
variance (central ROI) and reports the sharpest focal Z height.

```sh
k2vision focus --sample 2.0=/tmp/z2.jpg --sample 4.0=/tmp/z4.jpg --sample 6.0=/tmp/z6.jpg
```

### 3.3 `k2vision calibrate-offset`
Detects printed calibration fiducial dot(s) against the build plate, returning
pixel centroids, self-calibrated `px_per_mm` (from a 2-dot pair of known
spacing, e.g. `10.0 mm`), and exact nozzle-to-camera `(offset_x, offset_y)`.

```sh
k2vision calibrate-offset \
  --image /tmp/dots.jpg \
  --dot1-mm 170,175 --dot2-mm 180,175 \
  --cam-pos-mm 175,196 \
  [--overlay /tmp/offset_overlay.png]
```

### 3.4 `k2vision analyze-pa`
Supports two zero-retract continuous PA patterns (`--mode nested` default, or `--mode chevron`):

- **Mode `nested` (default — single-layer closely nested speed-change hairpin zigzag):**
  1. Prints a compact single-layer (`~34 × 50 mm`, ~18 s) unbroken closely nested
     hairpin zigzag directly on the bed (`20 → 95 → 20 mm/s`, `ACCEL=5000`,
     `SCV=1.0`, `SMOOTH_TIME=0.02`, Input Shaper temporarily disabled and
     auto-restored in `finally:`). Each PA step prints a matched counter-propagating
     `+X` forward and `-X` return line `2.6 mm` apart.
  2. **Self-calibrating scale & tilt fit:** Locates both parallel lines via vertical
     projection, fits their shared camera rotation angle via Huber-IRLS, and
     self-calibrates `px_per_mm` directly from `2.6 mm` line spacing on every frame.
  3. **Illumination-cancelling double-difference:** Measures twin-normalized
     effective bead width (`peak_col = max(peak_top, peak_bot)`) across symmetric
     left (`L_win`) and right (`R_win`) transition windows (`±2.2..±7.8 mm`) and
     computes `bulge_index = 0.5 * ((w_top - w_bot)_L + (w_bot - w_top)_R) / w_steady`
     (10% trimmed mean). Comparing counter-propagating twins at the exact same
     image column cancels horizontal & vertical LED illumination gradients, bed
     tilt, and filament color/translucency bias while achieving 2× PA sensitivity
     (`bulge > 0` under-PA → `0` optimal → `bulge < 0` over-PA pinch/gap).
  4. Writes annotated overlay PNGs (green fitted centerlines, cyan transition boxes,
     orange/magenta detected decel/accel bead edges) and solves sub-step optimal PA
     by combining signed zero-crossing and local quadratic score minimum.
- **Mode `chevron` (unbroken 3-layer 90° continuous zigzag ribbon `/\/\/\/\`):**
  1. Uses sparkle-immune octagonal morphological opening (`open_gray`) and
     unbiased contiguous-span `sum(c)` per-slice ridge centroids with deterministic
     RANSAC leg fitting (`90.0° ± 0.9°`, `±3 px` apex repeatability).
  2. Measures steady-state leg width inside the bright coaxial-LED center (`s_eff_len`
     clamped to `0.32 * min(w,h)`) and radial apex bisector edges scanning outward
     from `peak_idx` at local FWHM (`apex_peak.max(c_nom)`).

### 3.5 `k2vision analyze-flow`
Analyzes stepped Extrusion Multiplier / Flow Ratio test patches (`m_1 .. m_n`,
e.g. `0.88 .. 1.08`), combining two complementary physical cues:

- **Mode `patch` (solid 3-layer cross-hatched raster patches at nozzle-scaled line spacing):**
  - Prints L0 (vertical, `0.92 × base`) to anchor without doming first-layer squish,
    L1 (horizontal cross-bridge, `flow_val`) to flatten bed texture, and L2 (vertical,
    `flow_val`) as an isolated top surface completely decoupled from first-layer Z.
  - Measures **inter-line gap depth** (periodic dark valleys aligned with the
    raster direction at the known line spacing `s_mm`, detected via 1D projected
    periodogram/profile along the cross-raster axis) — high when under-extruded,
    drops to zero as lines fuse.
  - Measures **over-extrusion ridge roughness** (high-frequency cross-raster
    gradient/kurtosis & bright specular ridge peaks from squished plastic) — low
    when under/ideal, climbs sharply when over-extruded.
  - Locates the optimal flow ratio at the **knee** where inter-line valleys
    close just before ridge roughness escalates.
- **Mode `lines` (isolated parallel single lines at known pitch `pitch_mm`):**
  - Self-calibrates `px/mm` directly from center-to-center line pitch in the
    same image, measures sub-pixel optical line width `w_meas(m)` vs commanded
    `w_cmd`, and solves `w_meas(m*) = w_cmd` via linear regression across all
    flow steps.

---

## 4. Load-Cell + Camera Sensor Fusion & Multi-Nozzle Support (`NOZZLE_CAM_PA_FUSED`)

The K2 Plus has **two complementary pure-Rust calibration sensors** — the hotend
strain-gauge load cell (`k2pa` + `hark_flow_cal` + `prtouch_v3`) and the coaxial-LED
nozzle camera (`k2vision`). Running them together in a single unified heat cycle
(`NOZZLE_CAM_PA_FUSED` or `NOZZLE_CAM_PA_CAL USE_LOADCELL=1 MEASURE_FLOW=1`)
eliminates every blind spot of either sensor alone:

1. **Load-cell max-flow ceiling (`FLOW_CAL_RUN`) → Optical speed cap:** While the
   hotend is heated over the rear purge chute, `FLOW_CAL_RUN APPLY=0` ramps
   volumetric extrusion to locate the exact hotend melt knee (`mm³/s`). The
   optical PA pass automatically caps `SPEED` so `Q_fast <= min(22, 0.85 × cap)` —
   preventing melt-zone starvation on large `0.6–0.8+ mm` nozzles while maximizing
   speed-step contrast.
2. **Load-cell static PA (`TEST_PRESSURE_ADVANCE` via `k2pa`) → Auto-bracketed
   narrow optical sweep:** Still over the chute (zero extra heat cycles, zero
   bed space), `pa_tester` runs a `5×+` pressure step (`SLOW_FLOW=2.0`,
   `HIGH_FLOW=10..14 mm³/s`) to measure the raw hydraulic time constant `τ_chute`.
   `k2klippy` automatically centers and narrows the optical hairpin sweep
   around `τ_chute × prior_scale` (`1.34` PLA / `1.13` PETG for `0.4 mm`, `1.00`
   for `>= 0.6 mm`) unless `START=` / `STEP=` are overridden.
3. **Cross-sensor corroboration & empirical `k_bed` self-calibration:** After
   `k2vision analyze-pa --mode nested` solves the on-bed zero-crossing `PA_optical`,
   `k2klippy` computes `empirical_scale = PA_optical / τ_chute` and grades
   cross-sensor agreement (`strong`: `0.65–1.65`, `moderate`: `0.45–2.25`, else
   `divergent`). On a `0.8 mm` nozzle this immediately exposed that `PA_bed / τ_chute`
   is **`0.94`** (not the `0.4 mm` default `1.34`), letting future spool swaps run
   chute-only `PA_CAL_STATIC` with the calibrated nozzle factor and zero bed prints.
4. **Load-cell `140 °C` `3×3` local mesh + Optical first-layer Z-squish check:**
   After double cool-wiping at `140 °C`, `PRTouch` probes a transient local `3×3`
   Lagrange mesh (`_nozzle_cam_tmp`, auto-restored to `default` in `finally:`)
   followed by a `6 s` post-reheat thermal settle over the chute (`G4 P6000`).
   From the self-calibrated `px_per_mm` and steady bead width `w_steady_px`,
   every PA run also reports `measured_width_mm` vs `commanded_width_mm`,
   `squish_ratio`, and estimated first-layer Z offset error (`est_z_error_mm`).
5. **Automatic `nozzle_diameter` scaling (`0.2–1.2 mm`):** All optical macros
   (`NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_PA_FUSED`, `NOZZLE_CAM_FLOW_CAL`,
   `NOZZLE_CAM_CALIBRATE_OFFSET`, `SMART_PRIME_CAL`, `POST_PRINT_SURFACE_AUDIT`)
   read `[extruder] nozzle_diameter` (overridable
   via `NOZZLE=`) and scale bead width, layer height, hairpin pair spacing (`2.6 mm`
   at `0.4 mm` → `3.2 mm` at `0.8 mm`), patch raster spacing (`0.40 mm` → `0.78 mm`),
   and volumetric feedrate caps automatically.

### 4.1 2-Stage Pre-Print `SMART_PRIME_CAL` & Post-Camera Anti-Ooze Re-Prime
- **Zero-wait `PF2` pre-warm:** Powers `gpio162` right before Stage 1's `5.0 s`
  `M106 S255` snap-off fan blast over the rear chute so USB enumeration and V4L2
  auto-exposure settle in parallel (`0.0 s` added wait).
- **2-frame Zone A + Zone B solve (`k2vision::smart_prime`):** Captures one frame
  over Zone A (decoupling Layer-2 `flow_ratio` from first-layer `Z_ADJUST`) and
  one frame over Zone B (solving Carreau `(PA k0, pa_exponent)` + high-flow
  `flow_droop_beta`), fuses them with Stage-1 `800 Hz` HX711 2-state viscoelastic
  relaxation parameters (`SLOW_SMOOTH_TIME`, `SLOW_WEIGHT`, `VE_LEAD`), and
  caches learned slot priors in `hark_cfs_slots.json` (`REUSE_HOURS` support).
- **Post-camera anti-ooze recovery:** Retracts before optical inspection and
  passes nozzle-scaled recovery extrusion (`smart_prime_post_camera_prime_mm`)
  straight into `_CREALITY_PRIME_LINE` so Layer 1 starts at full pressure with
  zero camera-dwell ooze starve.

### 4.2 Automatic Post-Print Top-Surface Audit (`POST_PRINT_SURFACE_AUDIT`)
- Enabled by default at normal print completion (`END_PRINT`
  `variable_surface_audit: 1`, skipped on `CANCEL_PRINT`).
- Positions the coaxial-LED microscope at `Z_cam = Z_top + 12.0 mm` (`48.5 px/mm`,
  `20.6 µm/px`) directly over the highest printed feature centroid, captures a
  `1600×1200` audit JPEG (`config/nozzle_cam/post_print_audit.jpg`), isolates the
  coaxial-LED top-plane mask (`0.76 × p95`), and scores top-skin track fusion,
  inter-line gap ratio, and ridge roughness alongside `PRINT_MODEL_REPORT`.

---

## 5. Phased Bring-Up & Live Verification (`192.168.1.146`)

| Phase | Scope | Status |
| --- | --- | --- |
| **Phase 0 (Crate + Nix)** | `k2vision` pure-Rust crate (~840 KB stripped static ARMv7 musl ELF; zero OpenCV/NCNN), synthetic textured-PEI + specular-glint + bridged-dot + bisector-glare + nested lighting-tilt/dark-filament/`0.8 mm`-wide-bead test suite (19/19 Rust tests), declarative Nix `k2vision-abi` & `k2vision-unit-tests` checks | **Done** (`e786b6d`..head) |
| **Phase 1 (Hardware Bring-Up & Offset)** | Verified `/dev/v4l/by-id/sub-video2`, `gpio162` RAII power-off, `NOZZLE_CAM_FOCUS_SWEEP` peak at `Z = 12–15 mm`, and live 2-dot `NOZZLE_CAM_CALIBRATE_OFFSET` with adaptive octagonal bridge splitting: **4/4** independent live prints across `Y = 130..270 mm` (`6 mm` & `7 mm` spacing) locked `offset_x = -0.25 ± 0.08 mm`, `offset_y = -20.80 ± 0.03 mm`, `cam_rotation = +1.3°`, `px_per_mm ≈ 48.5` (live `ok: true` on printer!) | **Live-verified** |
| **Phase 2 (Optical Flow Calibration)** | Live `NOZZLE_CAM_FLOW_CAL MODE=patch` verified across `0.88..1.04` (`0.4 mm` params gave symmetric defect bowl `0.224 → 0.149 → 0.235`, `best_flow_ratio = 0.9705`, `confidence = 0.87`; `MODE=lines` serpentine also verified `px_per_mm = 48.0–49.4`). Upgraded `MODE=patch` to nozzle-scaled 3-layer cross-hatched tiles (`0.8 mm` live check across `0.84..1.08` confirmed clean fused surface at `0.900`, `gap = 0.012` minimum, and plowed over-extrusion ridges at `0.960..1.080`; glossy translucent PLA specular clipping at `0.840` properly gated `ok: false` rather than saving a boundary point). | **Live-verified** |
| **Phase 3 (Optical PA & Load-Cell Fusion)** | Live `NOZZLE_CAM_PA_CAL MODE=nested` + **`NOZZLE_CAM_PA_FUSED`** verified end-to-end on the installed **`0.8 mm` Unicorn nozzle** (translucent gold PLA at `220 °C / 60 °C`, `X=150 Y=85`): Load-cell `FLOW_CAL_RUN` measured melt knee **`20.0 mm³/s`** (`cap = 16.5 mm³/s`) and auto-capped optical speed to **`46.2 mm/s`** (`14.0 mm³/s`); Load-cell `TEST_PRESSURE_ADVANCE` (`2.0 → 14.0 mm³/s`) measured **`loadcell_pa_raw = 0.0492 s`** and auto-centered the 7-point optical sweep (`0.0123 .. 0.0861`); Optical `k2vision analyze-pa --mode nested` (`pair_dy = 3.2 mm`, `w = 0.92 mm`, `Z = 0.36 mm`) returned **7/7 valid**, `SNR = 141–157`, `50.8 ± 0.7 px/mm`, strictly monotonic `bulge` (`+0.268 → +0.143 → +0.120 → -0.013 → -0.051 → -0.063 → -0.167`), **`corr = -0.977`**, **`confidence = 0.83`**, **`best_pa = 0.0461`** (`zero_crossing = 0.0480`, `min_score = 0.0427`), **`empirical_scale = 0.94` (`strong` agreement)**, and optical Z-squish check **`1.13 mm`** vs `0.92 mm` commanded (`squish_ratio = 1.23`). Visually verified on all 7 overlays (fixing the stale `+68%` over-PA `0.0775` from `0.4 mm` `1.34×` scaling; saved `PA = 0.0461` to Slot `E`). `MODE=chevron` continuous 3-layer 90° ribbon also retained as an explicit option. | **Live-verified** |
| **Phase 4 (Native `k2klippy` Integration)** | In-process `k2vision` integration inside `k2klippy` (`NOZZLE_CAM_POWER_OFF`, `NOZZLE_CAM_SNAPSHOT`, `NOZZLE_CAM_FOCUS_SWEEP`, `NOZZLE_CAM_CALIBRATE_OFFSET`, `NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_PA_FUSED`, `NOZZLE_CAM_FLOW_CAL`, `SMART_PRIME_CAL`, `POST_PRINT_SURFACE_AUDIT`), automatic `nozzle_diameter` scaling, load-cell + camera sensor fusion, RAII `PF2` GPIO power-off guard across errors/shutdown/idle, automatic shaper/kinematics/offset/heater restore, and Mainsail-viewable overlay PNGs/JPEGs in `config/nozzle_cam/`. | **Done & Deployed** |
