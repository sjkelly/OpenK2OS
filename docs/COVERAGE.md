# Unit Test Coverage Tracking

K2-OpenKlipper tracks unit and integration test coverage across both its primary **Pure-Rust workspace** (12 crates) and its **Python codebase** (`k2-extras/`, `nix/`, `tools/`), with a committed baseline ratchet at [`tests/coverage-baseline.json`](../tests/coverage-baseline.json).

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
  - Measures all workspace source files (`<crate>/src/**/*.rs`; 102 files across 12 crates).
  - Integration tests under `<crate>/tests/*.rs` are excluded from coverage totals by `cargo-llvm-cov`. Inline `#[cfg(test)]` modules within `src/` are instrumented by standard stable LLVM source-based coverage.
  - Reports line, region, and function coverage per crate and per file.
- **Python (`coverage.py` with `branch = True`)**:
  - Assembles the exact host test tree used by `nix flake check` (`tools/assemble.py` + host Rust binaries/CFFI libs), runs `unittest discover -s tests`, and maps `klippy/extras/*` back to `k2-extras/*`.
  - Excludes upstream Klipper files and test files so metrics reflect repository-owned code (`k2-extras/`, `nix/`, `tools/`), including files with `0%` coverage.

## Baseline (`c0f81a7`, 2026-12-15)

### Rust Workspace — `73.34%` lines (`77,705 / 105,953`)

`339 passed`, `0 failed`, `2 ignored` (`k2cam/tests/live_whep.rs`, `k2chelper/src/itersolve.rs`) across 28 test binaries.

| Crate | Files | Lines | Line % | Region % | Function % | Uncovered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `k2init` | 2 | 859 / 1,463 | 58.71% | 56.14% | 61.90% | 604 |
| `k2cam` | 8 | 731 / 1,236 | 59.14% | 60.85% | 60.92% | 505 |
| `k2prtouch` | 6 | 500 / 789 | 63.37% | 67.23% | 73.33% | 289 |
| `k2bin` | 2 | 584 / 865 | 67.51% | 62.61% | 48.81% | 281 |
| `k2klippy` | 14 | 36,097 / 51,541 | 70.04% | 68.70% | 60.60% | 15,444 |
| `k2raker` | 16 | 12,645 / 17,747 | 71.25% | 70.61% | 68.30% | 5,102 |
| `k2gcode` | 7 | 2,569 / 3,593 | 71.50% | 69.53% | 76.21% | 1,024 |
| `k2busd` | 9 | 3,099 / 3,859 | 80.31% | 80.52% | 77.70% | 760 |
| `k2vision` | 10 | 4,355 / 5,372 | 81.07% | 81.25% | 75.72% | 1,017 |
| `k2chelper` | 11 | 7,451 / 9,006 | 82.73% | 82.52% | 91.08% | 1,555 |
| `k2pa` | 9 | 3,940 / 4,712 | 83.62% | 85.39% | 82.30% | 772 |
| `k2fast` | 8 | 4,875 / 5,770 | 84.49% | 85.43% | 93.43% | 895 |
| **Total** | **102** | **77,705 / 105,953** | **73.34%** | **73.02%** | **67.41%** | **28,248** |

### Python Codebase — `53.03%` lines in `k2-extras` (`46.94%` overall)

`603 ran`, `5 skipped`, `0 failed`, `0 errors`.

| Group | Files | Statements | Line % | Branch % | Uncovered |
| --- | ---: | ---: | ---: | ---: | ---: |
| `k2-extras` | 43 | 7,786 / 14,682 | 53.03% | 43.44% | 6,896 |
| `nix` | 5 | 161 / 765 | 21.05% | 12.05% | 604 |
| `tools` | 20 | 30 / 1,548 | 1.94% | 2.37% | 1,518 |
| **Total** | **68** | **7,977 / 16,995** | **46.94%** | **37.99%** | **9,018** |

## Workflow for Expanding Coverage

1. Pick a target crate or module using `python3 tools/coverage.py --crate <crate> --html`.
2. Inspect uncovered branches/functions in `coverage/rust/html/index.html` or `coverage/python/index.html`.
3. Add focused unit tests covering error paths, state transitions, and boundary conditions.
4. Run `python3 tools/coverage.py --check` to verify no regressions anywhere.
5. Ratchet the baseline upward with `python3 tools/coverage.py --save-baseline` and commit `tests/coverage-baseline.json` alongside the new tests.
