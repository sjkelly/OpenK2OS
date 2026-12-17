# Unit Test Coverage Tracking

K2-OpenKlipper tracks unit and integration test coverage across both its primary **Pure-Rust workspace** (14 crates, including `#![no_std]` `k2foc-core` and `k2foc-fw`) and its **Python codebase** (`k2-extras/`, `nix/`, `tools/`), with a committed baseline ratchet at [`tests/coverage-baseline.json`](../tests/coverage-baseline.json).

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

> **Note for git worktrees**: Ensure the `upstream/klipper` submodule is checked out (`git submodule update --init upstream/klipper`) before running the Python suite.

## Measurement Scope & Methodology

- **Rust (`cargo llvm-cov --workspace`)**:
  - Measures all workspace source files (`<crate>/src/**/*.rs`; 114 files across 14 crates).
  - Integration tests under `<crate>/tests/*.rs` are excluded from coverage totals by `cargo-llvm-cov`. Inline `#[cfg(test)]` modules within `src/` are instrumented by standard stable LLVM source-based coverage.
  - Reports line, region, and function coverage per crate and per file.
- **Python (`coverage.py` with `branch = True`)**:
  - Assembles the exact host test tree used by `nix flake check` (`tools/assemble.py` + host Rust binaries/CFFI libs), runs `unittest discover -s tests`, and maps `klippy/extras/*` back to `k2-extras/*`.
  - Excludes upstream Klipper files and test files so metrics reflect repository-owned code (`k2-extras/`, `nix/`, `tools/`), including files with `0%` coverage.

## Baseline (`cdf41c6`, 2026-12-17)

### Rust Workspace — `76.20%` lines (`86,716 / 113,799`)

`394 passed`, `0 failed`, `2 ignored` (`k2cam/tests/live_whep.rs`, `k2chelper/src/itersolve.rs`) across 33 test binaries.

| Crate | Files | Lines | Line % | Region % | Function % | Uncovered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `k2init` | 2 | 859 / 1,463 | 58.71% | 56.14% | 61.90% | 604 |
| `k2cam` | 8 | 730 / 1,236 | 59.06% | 60.79% | 60.92% | 506 |
| `k2prtouch` | 6 | 500 / 789 | 63.37% | 67.23% | 73.33% | 289 |
| `k2bin` | 2 | 586 / 865 | 67.75% | 62.90% | 48.81% | 279 |
| `k2raker` | 16 | 12,650 / 17,747 | 71.28% | 70.63% | 68.38% | 5,097 |
| `k2klippy` | 14 | 39,823 / 54,285 | 73.36% | 72.03% | 64.30% | 14,462 |
| `k2gcode` | 7 | 2,741 / 3,713 | 73.82% | 72.75% | 77.16% | 972 |
| `k2vision` | 10 | 4,355 / 5,372 | 81.07% | 81.25% | 75.72% | 1,017 |
| `k2busd` | 9 | 3,491 / 4,278 | 81.60% | 82.41% | 78.68% | 787 |
| `k2pa` | 9 | 3,940 / 4,712 | 83.62% | 85.39% | 82.30% | 772 |
| `k2chelper` | 11 | 7,871 / 9,284 | 84.78% | 84.38% | 91.94% | 1,413 |
| `k2fast` | 8 | 5,490 / 6,212 | 88.38% | 89.61% | 94.88% | 722 |
| `k2foc-core` | 5 | 1,414 / 1,478 | 95.67% | 95.53% | 98.80% | 64 |
| `k2foc-fw` | 7 | 2,266 / 2,365 | 95.81% | 96.33% | 97.66% | 99 |
| **Total** | **114** | **86,716 / 113,799** | **76.20%** | **76.13%** | **70.31%** | **27,083** |

### Python Codebase — `63.07%` lines in `k2-extras` (`56.34%` overall)

`630 ran`, `5 skipped`, `0 failed`, `0 errors`.

| Group | Files | Statements | Line % | Branch % | Uncovered |
| --- | ---: | ---: | ---: | ---: | ---: |
| `k2-extras` | 43 | 9,301 / 14,746 | 63.07% | 51.04% | 5,445 |
| `nix` | 6 | 268 / 881 | 30.42% | 25.74% | 613 |
| `tools` | 21 | 217 / 1,742 | 12.46% | 12.11% | 1,525 |
| **Total** | **70** | **9,786 / 17,369** | **56.34%** | **45.53%** | **7,583** |

## Workflow for Expanding Coverage

1. Pick a target crate or module using `python3 tools/coverage.py --crate <crate> --html`.
2. Inspect uncovered branches/functions in `coverage/rust/html/index.html` or `coverage/python/index.html`.
3. Add focused unit tests covering error paths, state transitions, and boundary conditions.
4. Run `python3 tools/coverage.py --check` to verify no regressions anywhere.
5. Ratchet the baseline upward with `python3 tools/coverage.py --save-baseline` and commit `tests/coverage-baseline.json` alongside the new tests.
