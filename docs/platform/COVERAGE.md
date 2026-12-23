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

## Committed Ratchet Baseline (`33803bb`, 2026-12-21)

*(Current `HEAD` carries `590` Rust `#[test]` functions across all `21` workspace crates, including `k2belt-core`/`k2belt-fw` and `k2rfid-core`/`k2rfid-fw` added after `33803bb`, plus `94` Python tests and `16` ARMv7 QEMU integration checks. Re-run `python3 tools/coverage.py --save-baseline` to promote the new crates into the ratchet.)*

### Rust Workspace — `80.63%` lines (`118,715 / 147,236`)

Baseline run: `534 passed`, `0 failed`, `1 ignored` (`k2cam/tests/live_whep.rs`) across `42` test binaries (`147` files).

| Crate | Files | Lines | Line % | Region % | Function % |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `k2gcode` | 7 | 2,754 / 3,713 | 74.17% | 72.94% | 77.59% |
| `k2bin` | 2 | 834 / 1,123 | 74.27% | 69.99% | 58.25% |
| `k2klippy` | 14 | 42,221 / 56,780 | 74.36% | 73.00% | 65.09% |
| `k2raker` | 18 | 17,241 / 23,148 | 74.48% | 73.51% | 71.71% |
| `k2vision` | 10 | 4,355 / 5,372 | 81.07% | 81.25% | 75.72% |
| `k2pa` | 9 | 3,940 / 4,712 | 83.62% | 85.39% | 82.30% |
| `k2cam` | 8 | 1,263 / 1,495 | 84.48% | 86.05% | 89.32% |
| `k2busd` | 10 | 6,103 / 7,067 | 86.36% | 85.68% | 80.29% |
| `k2init` | 2 | 1,582 / 1,821 | 86.88% | 87.83% | 84.38% |
| `k2fast` | 8 | 5,530 / 6,212 | 89.02% | 90.39% | 95.35% |
| `k2chelper` | 11 | 8,193 / 9,115 | 89.88% | 91.40% | 93.18% |
| `k2screen` | 15 | 10,567 / 11,708 | 90.25% | 91.63% | 88.00% |
| `k2mcu-core` | 10 | 5,444 / 5,732 | 94.98% | 91.74% | 92.00% |
| `k2foc-core` | 5 | 2,396 / 2,430 | 98.60% | 98.86% | 100.00% |
| `k2foc-fw` | 7 | 5,235 / 5,274 | 99.26% | 99.31% | 99.07% |
| `k2prtouch` | 6 | 1,057 / 1,062 | 99.53% | 99.45% | 100.00% |
| `k2mcu-fw` | 5 | *(bare-metal)* | *(emu)* | *(emu)* | *(emu)* |
| **Total (baseline)** | **147** | **118,715 / 147,236** | **80.63%** | **80.87%** | **73.71%** |

### Python Build & Host Tooling — `45.52%` lines (`1,411 / 3,100`)

| Group | Files | Statements | Line % | Branch % |
| :--- | ---: | ---: | ---: | ---: |
| `kernel` | 1 | 51 / 74 | 68.92% | 50.00% |
| `nix` | 6 | 553 / 1,123 | 49.24% | 47.50% |
| `tools` | 19 | 807 / 1,903 | 42.41% | 48.82% |
| **Total** | **26** | **1,411 / 3,100** | **45.52%** | **48.25%** |

## Workflow for Expanding Coverage

1. Pick a target crate or module using `python3 tools/coverage.py --crate <crate> --html`.
2. Inspect uncovered branches/functions in `coverage/rust/html/index.html` or `coverage/python/index.html`.
3. Add focused unit tests covering error paths, state transitions, and boundary conditions.
4. Run `python3 tools/coverage.py --check` to verify no regressions anywhere.
5. Ratchet the baseline upward with `python3 tools/coverage.py --save-baseline` and commit `tests/coverage-baseline.json` alongside the new tests.
