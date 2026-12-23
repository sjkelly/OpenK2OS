# Unit Test Coverage Tracking

K2-OpenKlipper tracks unit and integration test coverage across both its **21-crate pure-Rust workspace** (including `#![no_std]` bare-metal MCU/FOC/belt/RFID crates) and its **Python build/OS/config/SysML tooling** (`kernel/`, `nix/`, `tools/`), enforced by a committed baseline ratchet at [`tests/coverage-baseline.json`](../../tests/coverage-baseline.json).

## Tooling & Packages

All coverage tooling is declaratively provided by [`flake.nix`](../../flake.nix):

- **Rust:** `cargo-llvm-cov` + Rust `llvm-tools` (`llvm-cov`, `llvm-profdata`) in `devShells.default` and `apps.coverage`.
- **Python:** `coverage.py` (with branch coverage enabled) in `pythonTestEnv`, `devShells.default`, and `apps.coverage`.
- **Unified runner & ratchet:** [`tools/coverage.py`](../../tools/coverage.py).

## Quick Usage

Inside `nix develop` (or via `nix run '.?submodules=1#coverage' -- ...`):

```bash
# Measure both Rust and Python suites and compare against tests/coverage-baseline.json
python3 tools/coverage.py

# Fast single-crate iteration while adding Rust unit tests
python3 tools/coverage.py --crate k2klippy
python3 tools/coverage.py --crate k2raker --top-gaps 25

# Measure only Rust or only Python (reusing existing target/debug binaries)
python3 tools/coverage.py --suite rust
python3 tools/coverage.py --suite python --no-build

# Ratchet check: fail (exit 1) if any suite, crate, or Python group regresses > 0.10%
python3 tools/coverage.py --check
python3 tools/coverage.py --suite rust --check

# Generate browsable HTML and LCOV reports under coverage/ (gitignored)
python3 tools/coverage.py --suite rust --html --lcov

# Update tests/coverage-baseline.json after improving coverage
python3 tools/coverage.py --save-baseline
```

## Measurement Scope & Methodology

- **Rust (`cargo llvm-cov --workspace`):**
  - Instruments all workspace source files (`<crate>/src/**/*.rs`) with LLVM source-based coverage, reporting line, region, and function coverage per crate and per file.
  - Bare-metal target binaries (`k2mcu-fw`, `k2belt-fw`, `k2rfid-fw`) are additionally exercised end-to-end by instruction-level silicon & DFU emulators in `k2busd/tests/` (`ch32v303_emu_dfu`, `ch32v003_emu_dfu`, `gd32f303_emu_dfu`, `gd32e230_emu_dfu`).
- **Python (`coverage.py` with `branch = True`):**
  - Assembles the exact host test tree used by `nix flake check` (`tools/assemble.py` + host Rust binaries), runs `unittest discover -s tests`, and maps `kernel/`, `nix/`, and `tools/` back to repository paths.

## Committed Ratchet Baseline (`d0fefb9`, 2026-12-23)

All `21` Cargo workspace crates (including `k2belt-core`/`k2belt-fw` and `k2rfid-core`/`k2rfid-fw`) and `30` Python build/OS/tool modules are tracked in [`tests/coverage-baseline.json`](../../tests/coverage-baseline.json).

### Rust Workspace — `79.90%` lines (`127,045 / 159,004`; `80.97%` across 18 host-instrumented crates)

Baseline run: `592 passed`, `0 failed`, `1 ignored` (`k2cam/tests/live_whep.rs`) across `50` test binaries (`158` files).

| Crate | Files | Lines | Line % | Region % | Function % |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `k2gcode` | 7 | 2,762 / 3,730 | 74.05% | 72.84% | 77.59% |
| `k2raker` | 18 | 17,208 / 23,153 | 74.32% | 73.37% | 71.67% |
| `k2bin` | 2 | 846 / 1,135 | 74.54% | 70.45% | 59.81% |
| `k2klippy` | 14 | 44,481 / 59,508 | 74.75% | 73.54% | 65.41% |
| `k2cam` | 9 | 1,690 / 2,086 | 81.02% | 83.52% | 77.78% |
| `k2rfid-core` | 2 | 924 / 1,137 | 81.27% | 79.92% | 94.03% |
| `k2vision` | 10 | 5,404 / 6,482 | 83.37% | 83.28% | 78.59% |
| `k2busd` | 10 | 7,047 / 8,450 | 83.40% | 81.96% | 78.08% |
| `k2pa` | 9 | 4,124 / 4,913 | 83.94% | 85.70% | 82.22% |
| `k2init` | 2 | 1,692 / 1,965 | 86.11% | 87.15% | 83.04% |
| `k2belt-core` | 1 | 454 / 510 | 89.02% | 90.93% | 81.08% |
| `k2fast` | 8 | 5,530 / 6,212 | 89.02% | 90.39% | 95.35% |
| `k2chelper` | 11 | 8,279 / 9,205 | 89.94% | 91.46% | 93.24% |
| `k2screen` | 15 | 10,718 / 11,872 | 90.28% | 91.64% | 87.87% |
| `k2mcu-core` | 10 | 6,969 / 7,507 | 92.83% | 90.56% | 88.07% |
| `k2foc-fw` | 7 | 5,428 / 5,517 | 98.39% | 98.64% | 98.20% |
| `k2foc-core` | 5 | 2,432 / 2,466 | 98.62% | 98.87% | 100.00% |
| `k2prtouch` | 6 | 1,057 / 1,062 | 99.53% | 99.45% | 100.00% |
| `k2mcu-fw` | 5 | *(bare-metal)* | *(emu)* | *(emu)* | *(emu)* |
| `k2belt-fw` | 3 | *(bare-metal)* | *(emu)* | *(emu)* | *(emu)* |
| `k2rfid-fw` | 4 | *(bare-metal)* | *(emu)* | *(emu)* | *(emu)* |
| **Total (21 crates)** | **158** | **127,045 / 159,004** | **79.90%** | **79.99%** | **73.13%** |

### Python Build & Host Tooling — `50.74%` lines (`1,894 / 3,733`)

Baseline run: `129 ran`, `3 skipped`, `0 failed`, `0 errors` (`30` files).

| Group | Files | Statements | Line % | Branch % |
| :--- | ---: | ---: | ---: | ---: |
| `kernel` | 1 | 51 / 74 | 68.92% | 50.00% |
| `nix` | 8 | 869 / 1,493 | 58.20% | 51.26% |
| `tools` | 21 | 974 / 2,166 | 44.97% | 49.61% |
| **Total** | **30** | **1,894 / 3,733** | **50.74%** | **50.44%** |

## Workflow for Expanding Coverage

1. Pick a target crate or module using `python3 tools/coverage.py --crate <crate> --html`.
2. Inspect uncovered branches/functions in `coverage/rust/html/index.html` or `coverage/python/index.html`.
3. Add focused unit tests covering error paths, state transitions, and boundary conditions.
4. Run `python3 tools/coverage.py --check` to verify no regressions anywhere.
5. Ratchet the baseline upward with `python3 tools/coverage.py --save-baseline` and commit `tests/coverage-baseline.json` alongside the new tests.
