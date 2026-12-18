# Unit Test Coverage Tracking

K2-OpenKlipper tracks unit and integration test coverage across both its primary **Pure-Rust workspace** (14 crates, including `#![no_std]` `k2foc-core` and `k2foc-fw`) and its **Python build/host tooling** (`kernel/`, `nix/`, `tools/`), with a committed baseline ratchet at [`tests/coverage-baseline.json`](../tests/coverage-baseline.json).

## Tooling & Packages

All coverage tooling is declaratively provided by [`flake.nix`](../flake.nix):

- **Rust**: `cargo-llvm-cov` + Rust `llvm-tools` (`llvm-cov`, `llvm-profdata`) in `devShells.default` and `apps.coverage`.
- **Python**: `coverage.py` (with branch coverage enabled) in `pythonTestEnv`, `devShells.default`, and `apps.coverage`.
- **Unified runner & ratchet**: [`tools/coverage.py`](../tools/coverage.py).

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

- **Rust (`cargo llvm-cov --workspace`)**:
  - Measures all workspace source files (`<crate>/src/**/*.rs`; 114 files across 14 crates).
  - Integration tests under `<crate>/tests/*.rs` are excluded from coverage totals by `cargo llvm-cov`. Inline `#[cfg(test)]` modules within `src/` are instrumented by standard stable LLVM source-based coverage.
  - Reports line, region, and function coverage per crate and per file.
- **Python (`coverage.py` with `branch = True`)**:
  - Assembles the exact host test tree used by `nix flake check` (`tools/assemble.py` + host Rust binaries), runs `unittest discover -s tests`, and maps `kernel/`, `nix/`, and `tools/` back to repository paths.
  - Excludes test files so metrics reflect repository-owned build/OS/host scripts (`kernel/`, `nix/`, `tools/`), including files with `0%` coverage.

## Baseline (2026-12-17)

### Rust Workspace — `76.89%` lines (`88,169 / 114,665`)

`397 passed`, `0 failed`, `1 ignored` (`k2cam/tests/live_whep.rs`) across 33 test binaries.

| Crate | Files | Lines | Line % | Region % | Function % | Uncovered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `k2init` | 2 | 859 / 1,461 | 58.80% | 56.20% | 61.90% | 602 |
| `k2cam` | 8 | 730 / 1,236 | 59.06% | 60.79% | 60.92% | 506 |
| `k2prtouch` | 6 | 500 / 789 | 63.37% | 67.23% | 73.33% | 289 |
| `k2bin` | 2 | 586 / 865 | 67.75% | 62.90% | 48.81% | 279 |
| `k2raker` | 16 | 12,652 / 17,747 | 71.29% | 70.65% | 68.38% | 5,095 |
| `k2klippy` | 14 | 39,807 / 54,269 | 73.35% | 72.02% | 64.30% | 14,462 |
| `k2gcode` | 7 | 2,741 / 3,713 | 73.82% | 72.75% | 77.16% | 972 |
| `k2vision` | 10 | 4,355 / 5,372 | 81.07% | 81.25% | 75.72% | 1,017 |
| `k2busd` | 9 | 3,492 / 4,278 | 81.63% | 82.43% | 78.68% | 786 |
| `k2pa` | 9 | 3,940 / 4,712 | 83.62% | 85.39% | 82.30% | 772 |
| `k2chelper` | 11 | 7,895 / 8,836 | 89.35% | 90.92% | 93.06% | 941 |
| `k2fast` | 8 | 5,529 / 6,212 | 89.01% | 90.35% | 95.35% | 683 |
| `k2foc-core` | 5 | 1,756 / 1,818 | 96.59% | 96.71% | 100.00% | 62 |
| `k2foc-fw` | 7 | 3,327 / 3,357 | 99.11% | 99.22% | 98.06% | 30 |
| **Total** | **114** | **88,169 / 114,665** | **76.89%** | **77.13%** | **70.50%** | **26,496** |

### Python Build & Host Tooling — `26.15%` lines (`567 / 2,168`)

`100 ran`, `1 skipped`, `0 failed`, `0 errors`.

| Group | Files | Statements | Line % | Branch % | Uncovered |
| --- | ---: | ---: | ---: | ---: | ---: |
| `kernel` | 1 | 51 / 74 | 68.92% | 50.00% | 23 |
| `nix` | 5 | 273 / 825 | 33.09% | 28.31% | 552 |
| `tools` | 16 | 243 / 1,269 | 19.15% | 21.00% | 1,026 |
| **Total** | **22** | **567 / 2,168** | **26.15%** | **25.06%** | **1,601** |

## Workflow for Expanding Coverage

1. Pick a target crate or module using `python3 tools/coverage.py --crate <crate> --html`.
2. Inspect uncovered branches/functions in `coverage/rust/html/index.html` or `coverage/python/index.html`.
3. Add focused unit tests covering error paths, state transitions, and boundary conditions.
4. Run `python3 tools/coverage.py --check` to verify no regressions anywhere.
5. Ratchet the baseline upward with `python3 tools/coverage.py --save-baseline` and commit `tests/coverage-baseline.json` alongside the new tests.
