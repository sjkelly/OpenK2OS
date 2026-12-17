#!/usr/bin/env python3
"""Unified Rust + Python unit-test coverage runner and baseline ratchet tracker.

Measures:
  1. Rust workspace unit & integration test coverage via `cargo llvm-cov`
     across all 12 crates (lines, regions, functions).
  2. Python unit & parity test coverage via `coverage.py` (statements +
     branches) against the assembled Klipper + k2-extras tree, mapping
     `klippy/extras/*` cleanly back to `k2-extras/*` and excluding upstream
     Klipper files.

Usage (inside `nix develop` or via `nix run '.?submodules=1#coverage' -- ...`):
  python3 tools/coverage.py                      # Measure Rust + Python and print report
  python3 tools/coverage.py --suite rust         # Measure Rust only
  python3 tools/coverage.py --crate k2klippy     # Focus Rust measurement on one crate
  python3 tools/coverage.py --suite python       # Measure Python only
  python3 tools/coverage.py --save-baseline      # Save measured results to tests/coverage-baseline.json
  python3 tools/coverage.py --check              # Fail if coverage regresses vs baseline
  python3 tools/coverage.py --html --lcov        # Also emit HTML and LCOV reports under coverage/
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

RUST_BIN_CRATES = (
    "k2busd",
    "k2cam",
    "k2gcode",
    "k2init",
    "k2klippy",
    "k2pa",
    "k2raker",
    "k2vision",
)
RUST_LIB_CRATES = (
    "k2chelper",
    "k2fast",
    "k2prtouch",
)
RUST_PURE_LIB_CRATES = (
    "k2foc-core",
    "k2foc-fw",
)
RUST_ALL_CRATES = ("k2bin",) + RUST_BIN_CRATES + RUST_LIB_CRATES + RUST_PURE_LIB_CRATES

PYTHON_EXCLUDED_REL = {
    "tools/coverage.py",
}


def detect_repo_root(explicit: str | None) -> Path:
    if explicit:
        return Path(explicit).resolve()
    cwd = Path.cwd().resolve()
    if (cwd / "Cargo.toml").is_file() and (cwd / "k2-extras").is_dir():
        return cwd
    script_root = Path(__file__).resolve().parents[1]
    if (script_root / "Cargo.toml").is_file():
        return script_root
    return cwd


def git_commit(repo_root: Path) -> str:
    git_bin = shutil.which("git")
    if not git_bin:
        return "unknown"
    res = subprocess.run(
        [git_bin, "-C", str(repo_root), "rev-parse", "--short=12", "HEAD"],
        capture_output=True,
        text=True,
    )
    return res.stdout.strip() if res.returncode == 0 and res.stdout.strip() else "unknown"


def make_metric(covered: int, count: int) -> dict[str, Any]:
    pct = round((100.0 * covered / count), 2) if count > 0 else 100.0
    return {
        "covered": covered,
        "count": count,
        "uncovered": max(0, count - covered),
        "percent": pct,
    }


def merge_metrics(items: list[dict[str, Any]]) -> dict[str, Any]:
    covered = sum(i["covered"] for i in items)
    count = sum(i["count"] for i in items)
    return make_metric(covered, count)


def clean_cargo_env() -> dict[str, str]:
    env = os.environ.copy()
    # Matches flake.nix: prevent aws-lc-sys from probing system OpenSSL/AWS-LC.
    env.pop("AWS_LC_SYS_USE_SYSTEM", None)
    return env


def copy_clean_dir(src: Path, dst: Path) -> None:
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(
        src,
        dst,
        symlinks=True,
        ignore=lambda _d, entries: [
            e for e in entries
            if e in ("__pycache__", ".git", ".DS_Store") or e.endswith((".pyc", ".pyo"))
        ],
    )


def parse_rust_test_counts(output: str) -> dict[str, int]:
    passed = failed = ignored = suites = 0
    pat = re.compile(
        r"test result: \w+\.\s+(\d+) passed;\s+(\d+) failed;\s+(\d+) ignored;"
    )
    for m in pat.finditer(output):
        suites += 1
        passed += int(m.group(1))
        failed += int(m.group(2))
        ignored += int(m.group(3))
    return {
        "suites": suites,
        "passed": passed,
        "failed": failed,
        "ignored": ignored,
    }


def measure_rust(
    repo_root: Path,
    crate: str | None = None,
    emit_html: bool = False,
    emit_lcov: bool = False,
    verbose: bool = False,
) -> dict[str, Any]:
    if not shutil.which("cargo"):
        raise RuntimeError("`cargo` not found in PATH. Enter `nix develop` first.")

    env = clean_cargo_env()
    cov_out_dir = repo_root / "coverage"

    with tempfile.TemporaryDirectory(prefix="k2-rust-cov-") as td:
        json_path = Path(td) / "rust-cov.json"
        cmd = ["cargo", "llvm-cov"]
        if crate:
            cmd.extend(["-p", crate])
        else:
            cmd.append("--workspace")
        cmd.extend(["--json", "--output-path", str(json_path)])

        print(f"==> Running Rust coverage: {' '.join(cmd)}", flush=True)
        proc = subprocess.run(
            cmd,
            cwd=str(repo_root),
            env=env,
            capture_output=not verbose,
            text=True,
        )
        combined_out = (proc.stdout or "") + "\n" + (proc.stderr or "")
        if proc.returncode != 0:
            if not verbose:
                sys.stderr.write(combined_out)
            raise RuntimeError(f"cargo llvm-cov failed with exit code {proc.returncode}")

        if emit_html:
            html_dir = cov_out_dir / "rust"
            html_dir.mkdir(parents=True, exist_ok=True)
            subprocess.run(
                ["cargo", "llvm-cov", "report", "--html", "--output-dir", str(html_dir)],
                cwd=str(repo_root),
                env=env,
                check=True,
            )
            print(f"    Rust HTML report: {html_dir / 'html' / 'index.html'}", flush=True)

        if emit_lcov:
            cov_out_dir.mkdir(parents=True, exist_ok=True)
            lcov_path = cov_out_dir / "rust.lcov"
            subprocess.run(
                ["cargo", "llvm-cov", "report", "--lcov", "--output-path", str(lcov_path)],
                cwd=str(repo_root),
                env=env,
                check=True,
            )
            print(f"    Rust LCOV report: {lcov_path}", flush=True)

        raw = json.loads(json_path.read_text(encoding="utf-8"))

    data = raw["data"][0]
    root_prefix = str(repo_root.resolve()) + os.sep

    files: dict[str, dict[str, Any]] = {}
    crate_buckets: dict[str, list[dict[str, Any]]] = {}

    for entry in data.get("files", []):
        filename = entry["filename"]
        if not filename.startswith(root_prefix):
            continue
        rel = Path(filename[len(root_prefix):]).as_posix()
        parts = rel.split("/")
        if len(parts) < 2 or parts[1] != "src":
            continue
        crate_name = parts[0]
        if crate and crate_name != crate:
            continue
        summary = entry["summary"]
        f_rec = {
            "crate": crate_name,
            "lines": make_metric(summary["lines"]["covered"], summary["lines"]["count"]),
            "regions": make_metric(summary["regions"]["covered"], summary["regions"]["count"]),
            "functions": make_metric(summary["functions"]["covered"], summary["functions"]["count"]),
        }
        files[rel] = f_rec
        crate_buckets.setdefault(crate_name, []).append(f_rec)

    crates: dict[str, dict[str, Any]] = {}
    for crate_name in sorted(crate_buckets):
        bucket = crate_buckets[crate_name]
        crates[crate_name] = {
            "files": len(bucket),
            "lines": merge_metrics([b["lines"] for b in bucket]),
            "regions": merge_metrics([b["regions"] for b in bucket]),
            "functions": merge_metrics([b["functions"] for b in bucket]),
        }

    all_file_recs = list(files.values())
    totals = {
        "files": len(all_file_recs),
        "lines": merge_metrics([f["lines"] for f in all_file_recs]),
        "regions": merge_metrics([f["regions"] for f in all_file_recs]),
        "functions": merge_metrics([f["functions"] for f in all_file_recs]),
    }

    test_counts = parse_rust_test_counts(combined_out) if not verbose else {
        "suites": 0,
        "passed": 0,
        "failed": 0,
        "ignored": 0,
    }

    return {
        "scope": crate or "workspace",
        "tests": test_counts,
        "totals": totals,
        "crates": crates,
        "files": dict(sorted(files.items())),
    }


def ensure_host_rust_artifacts(
    repo_root: Path,
    bins_dir: Path | None,
    libs_dir: Path | None,
    no_build: bool,
) -> tuple[Path, Path]:
    if bins_dir and libs_dir:
        return bins_dir.resolve(), libs_dir.resolve()

    default_dir = repo_root / "target" / "debug"
    bdir = bins_dir.resolve() if bins_dir else default_dir
    ldir = libs_dir.resolve() if libs_dir else default_dir

    needed_bins = ("k2bin",) + RUST_BIN_CRATES
    needed_libs = tuple(f"lib{name}.so" for name in RUST_LIB_CRATES)
    missing = [b for b in needed_bins if not (bdir / b).is_file()] + [
        l for l in needed_libs if not (ldir / l).is_file()
    ]

    if missing:
        if no_build:
            raise RuntimeError(
                f"Missing host Rust artifacts ({', '.join(missing)}) and --no-build was set."
            )
        print(
            "==> Building host Rust workspace binaries/libs for Python test suite...",
            flush=True,
        )
        subprocess.run(
            ["cargo", "build", "--workspace"],
            cwd=str(repo_root),
            env=clean_cargo_env(),
            check=True,
        )
    return bdir, ldir


def parse_unittest_counts(output: str) -> dict[str, int]:
    ran = skipped = failed = errors = 0
    m = re.search(r"Ran\s+(\d+)\s+tests?\s+in\s+", output)
    if m:
        ran = int(m.group(1))
    ms = re.search(r"skipped=(\d+)", output)
    if ms:
        skipped = int(ms.group(1))
    mf = re.search(r"failures=(\d+)", output)
    if mf:
        failed = int(mf.group(1))
    me = re.search(r"errors=(\d+)", output)
    if me:
        errors = int(me.group(1))
    return {
        "ran": ran,
        "skipped": skipped,
        "failed": failed,
        "errors": errors,
    }


def collect_repo_python_files(repo_root: Path) -> list[tuple[str, str]]:
    """Return [(group, repo_rel_posix_path)] for all tracked repo Python modules."""
    result: list[tuple[str, str]] = []
    for group in ("k2-extras", "nix", "tools"):
        base = repo_root / group
        if not base.is_dir():
            continue
        for p in sorted(base.rglob("*.py")):
            if "__pycache__" in p.parts:
                continue
            rel = p.relative_to(repo_root).as_posix()
            if rel in PYTHON_EXCLUDED_REL:
                continue
            result.append((group, rel))
    return result


def measure_python(
    repo_root: Path,
    bins_dir: Path | None = None,
    libs_dir: Path | None = None,
    no_build: bool = False,
    emit_html: bool = False,
    emit_lcov: bool = False,
    keep_tree: bool = False,
    verbose: bool = False,
) -> dict[str, Any]:
    upstream_klippy = repo_root / "upstream" / "klipper" / "klippy" / "klippy.py"
    if not upstream_klippy.is_file():
        raise RuntimeError(
            f"Missing upstream Klipper submodule at {upstream_klippy}. "
            "Run: git submodule update --init upstream/klipper"
        )

    # Verify coverage module is importable in the active Python interpreter.
    chk = subprocess.run(
        [sys.executable, "-m", "coverage", "--version"],
        capture_output=True,
        text=True,
    )
    if chk.returncode != 0:
        raise RuntimeError(
            "Python `coverage` package is not installed in this environment. "
            "Enter `nix develop` first."
        )

    bdir, ldir = ensure_host_rust_artifacts(repo_root, bins_dir, libs_dir, no_build)
    cov_out_dir = repo_root / "coverage"

    td_obj = tempfile.TemporaryDirectory(prefix="k2-py-cov-")
    td = Path(td_obj.name)
    try:
        tree = td / "tree"
        print("==> Assembling Python test tree via tools/assemble.py...", flush=True)
        subprocess.run(
            [
                sys.executable,
                str(repo_root / "tools" / "assemble.py"),
                "--source-root",
                str(repo_root),
                "--out",
                str(tree),
                "--c-helper",
                str(ldir / "libk2chelper.so"),
                "--bins-dir",
                str(bdir),
                "--libs-dir",
                str(ldir),
                "--keep-chelper-c-sources",
                "--skip-k2plus-regen",
            ],
            cwd=str(repo_root),
            check=True,
            capture_output=not verbose,
            text=True,
        )

        for sub in ("tests", "os", "kernel", "nix", "tools", "orca", "docs"):
            src_sub = repo_root / sub
            if src_sub.is_dir():
                copy_clean_dir(src_sub, tree / sub)

        os_bin = tree / "os" / "bin"
        os_bin.mkdir(parents=True, exist_ok=True)
        systemctl = os_bin / "systemctl"
        if systemctl.exists() or systemctl.is_symlink():
            systemctl.unlink()
        os.symlink(str(bdir / "k2bin"), systemctl)

        # Map each tracked repo Python file to its path inside the assembled tree.
        tracked = collect_repo_python_files(repo_root)
        tree_to_repo: dict[str, tuple[str, str]] = {}
        include_paths: list[str] = []
        for group, rel in tracked:
            if group == "k2-extras":
                sub_rel = rel[len("k2-extras/"):]
                tree_path = (tree / "klippy" / "extras" / sub_rel).resolve()
            else:
                tree_path = (tree / rel).resolve()
            if tree_path.is_file():
                tp_str = str(tree_path)
                tree_to_repo[tp_str] = (group, rel)
                include_paths.append(tp_str)

        source_dirs = sorted({str(Path(p).parent) for p in include_paths})
        rc_path = td / ".coveragerc"
        data_file = td / ".coverage"
        json_path = td / "py-cov.json"
        rc_lines = [
            "[run]",
            "branch = True",
            "source =",
        ] + [f"    {d}" for d in source_dirs] + [
            "include =",
        ] + [f"    {p}" for p in include_paths] + [
            "",
            "[report]",
            "ignore_errors = True",
            "include =",
        ] + [f"    {p}" for p in include_paths] + [""]
        rc_path.write_text("\n".join(rc_lines), encoding="utf-8")

        env = os.environ.copy()
        for name in RUST_BIN_CRATES:
            env[f"{name.upper()}_BIN"] = str(bdir / name)
        for name in RUST_LIB_CRATES:
            env[f"{name.upper()}_LIB"] = str(ldir / f"lib{name}.so")
        env["PYTHONDONTWRITEBYTECODE"] = "1"

        print("==> Running Python test suite under coverage.py...", flush=True)
        run_cmd = [
            sys.executable,
            "-m",
            "coverage",
            "run",
            f"--rcfile={rc_path}",
            f"--data-file={data_file}",
            "-m",
            "unittest",
            "discover",
            "-s",
            "tests",
            "-v",
        ]
        proc = subprocess.run(
            run_cmd,
            cwd=str(tree),
            env=env,
            capture_output=not verbose,
            text=True,
        )
        combined_out = (proc.stdout or "") + "\n" + (proc.stderr or "")
        if proc.returncode != 0:
            if not verbose:
                sys.stderr.write(combined_out)
            raise RuntimeError(f"Python unittest suite failed with exit code {proc.returncode}")

        subprocess.run(
            [
                sys.executable,
                "-m",
                "coverage",
                "json",
                f"--rcfile={rc_path}",
                f"--data-file={data_file}",
                "-o",
                str(json_path),
            ],
            cwd=str(tree),
            env=env,
            check=True,
            capture_output=True,
            text=True,
        )

        if emit_html:
            html_dir = cov_out_dir / "python"
            html_dir.mkdir(parents=True, exist_ok=True)
            subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "coverage",
                    "html",
                    f"--rcfile={rc_path}",
                    f"--data-file={data_file}",
                    "-d",
                    str(html_dir),
                ],
                cwd=str(tree),
                env=env,
                check=True,
                capture_output=True,
                text=True,
            )
            print(f"    Python HTML report: {html_dir / 'index.html'}", flush=True)

        if emit_lcov:
            cov_out_dir.mkdir(parents=True, exist_ok=True)
            lcov_path = cov_out_dir / "python.lcov"
            subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "coverage",
                    "lcov",
                    f"--rcfile={rc_path}",
                    f"--data-file={data_file}",
                    "-o",
                    str(lcov_path),
                ],
                cwd=str(tree),
                env=env,
                check=True,
                capture_output=True,
                text=True,
            )
            print(f"    Python LCOV report: {lcov_path}", flush=True)

        raw = json.loads(json_path.read_text(encoding="utf-8"))
        if keep_tree:
            print(f"    Keeping assembled tree at: {tree}", flush=True)
            td_obj._finalizer.detach()  # type: ignore[attr-defined]
    finally:
        if not keep_tree:
            td_obj.cleanup()

    files: dict[str, dict[str, Any]] = {}
    group_buckets: dict[str, list[dict[str, Any]]] = {}

    for raw_path, fdata in raw.get("files", {}).items():
        abs_key = str((tree / raw_path).resolve()) if not os.path.isabs(raw_path) else str(Path(raw_path).resolve())
        mapped = tree_to_repo.get(abs_key)
        if not mapped:
            continue
        group, rel = mapped
        s = fdata["summary"]
        f_rec = {
            "group": group,
            "lines": make_metric(s["covered_lines"], s["num_statements"]),
            "branches": make_metric(s["covered_branches"], s["num_branches"]),
        }
        files[rel] = f_rec
        group_buckets.setdefault(group, []).append(f_rec)

    groups: dict[str, dict[str, Any]] = {}
    for group in sorted(group_buckets):
        bucket = group_buckets[group]
        groups[group] = {
            "files": len(bucket),
            "lines": merge_metrics([b["lines"] for b in bucket]),
            "branches": merge_metrics([b["branches"] for b in bucket]),
        }

    all_recs = list(files.values())
    totals = {
        "files": len(all_recs),
        "lines": merge_metrics([f["lines"] for f in all_recs]),
        "branches": merge_metrics([f["branches"] for f in all_recs]),
    }

    test_counts = parse_unittest_counts(combined_out) if not verbose else {
        "ran": 0,
        "skipped": 0,
        "failed": 0,
        "errors": 0,
    }

    return {
        "tests": test_counts,
        "totals": totals,
        "groups": groups,
        "files": dict(sorted(files.items())),
    }


def fmt_delta(current: float, base: float | None) -> str:
    if base is None:
        return ""
    diff = current - base
    if abs(diff) < 0.005:
        return " ( 0.00%)"
    return f" ({diff:+.2f}%)"


def print_rust_report(
    rust: dict[str, Any],
    baseline_rust: dict[str, Any] | None,
    top_gaps: int,
) -> None:
    scope = rust.get("scope", "workspace")
    is_workspace = scope == "workspace"
    if is_workspace:
        print("\n=== Rust Workspace Coverage (cargo llvm-cov) ===")
    else:
        print(f"\n=== Rust Crate Coverage: {scope} (cargo llvm-cov -p {scope}) ===")
        print("Note: single-crate run excludes cross-crate coverage from dependent workspace tests.")
    t = rust.get("tests", {})
    if t.get("passed"):
        print(
            f"Tests: {t['passed']} passed, {t['failed']} failed, "
            f"{t['ignored']} ignored ({t['suites']} test binaries)"
        )
    has_base = baseline_rust is not None and is_workspace
    hdr = f"{'Crate':<12} {'Files':>5} {'Lines':>15} {'Line%':>8} {'Reg%':>8} {'Fn%':>8} {'Uncov':>7}"
    if has_base:
        hdr += f" {'Delta':>10}"
    print(hdr)
    print("-" * len(hdr))

    base_crates = (baseline_rust or {}).get("crates", {})
    for crate, c in rust["crates"].items():
        b_pct = base_crates.get(crate, {}).get("lines", {}).get("percent")
        line = (
            f"{crate:<12} {c['files']:>5} "
            f"{c['lines']['covered']:>7}/{c['lines']['count']:<7} "
            f"{c['lines']['percent']:>7.2f}% "
            f"{c['regions']['percent']:>7.2f}% "
            f"{c['functions']['percent']:>7.2f}% "
            f"{c['lines']['uncovered']:>7}"
        )
        if has_base:
            line += f" {fmt_delta(c['lines']['percent'], b_pct):>10}"
        print(line)

    tot = rust["totals"]
    b_tot = (baseline_rust or {}).get("totals", {}).get("lines", {}).get("percent")
    print("-" * len(hdr))
    tot_line = (
        f"{'TOTAL':<12} {tot['files']:>5} "
        f"{tot['lines']['covered']:>7}/{tot['lines']['count']:<7} "
        f"{tot['lines']['percent']:>7.2f}% "
        f"{tot['regions']['percent']:>7.2f}% "
        f"{tot['functions']['percent']:>7.2f}% "
        f"{tot['lines']['uncovered']:>7}"
    )
    if has_base:
        tot_line += f" {fmt_delta(tot['lines']['percent'], b_tot):>10}"
    print(tot_line)

    if top_gaps > 0 and rust["files"]:
        gaps = sorted(
            rust["files"].items(),
            key=lambda kv: (-kv[1]["lines"]["uncovered"], kv[1]["lines"]["percent"], kv[0]),
        )[:top_gaps]
        print(f"\nTop {len(gaps)} Rust files by uncovered lines:")
        print(f"  {'File':<42} {'Lines':>13} {'Line%':>8} {'Fn%':>8} {'Uncov':>7}")
        for rel, rec in gaps:
            print(
                f"  {rel:<42} "
                f"{rec['lines']['covered']:>6}/{rec['lines']['count']:<6} "
                f"{rec['lines']['percent']:>7.2f}% "
                f"{rec['functions']['percent']:>7.2f}% "
                f"{rec['lines']['uncovered']:>7}"
            )


def print_python_report(
    py: dict[str, Any],
    baseline_py: dict[str, Any] | None,
    top_gaps: int,
) -> None:
    print("\n=== Python Test Coverage (coverage.py) ===")
    t = py.get("tests", {})
    if t.get("ran"):
        print(
            f"Tests: {t['ran']} ran, {t['skipped']} skipped, "
            f"{t['failed']} failed, {t['errors']} errors"
        )
    has_base = baseline_py is not None
    hdr = f"{'Group':<12} {'Files':>5} {'Stmts':>15} {'Line%':>8} {'Branch%':>8} {'Uncov':>7}"
    if has_base:
        hdr += f" {'Delta':>10}"
    print(hdr)
    print("-" * len(hdr))

    base_groups = (baseline_py or {}).get("groups", {})
    for group, g in py["groups"].items():
        b_pct = base_groups.get(group, {}).get("lines", {}).get("percent")
        line = (
            f"{group:<12} {g['files']:>5} "
            f"{g['lines']['covered']:>7}/{g['lines']['count']:<7} "
            f"{g['lines']['percent']:>7.2f}% "
            f"{g['branches']['percent']:>7.2f}% "
            f"{g['lines']['uncovered']:>7}"
        )
        if has_base:
            line += f" {fmt_delta(g['lines']['percent'], b_pct):>10}"
        print(line)

    tot = py["totals"]
    b_tot = (baseline_py or {}).get("totals", {}).get("lines", {}).get("percent")
    print("-" * len(hdr))
    tot_line = (
        f"{'TOTAL':<12} {tot['files']:>5} "
        f"{tot['lines']['covered']:>7}/{tot['lines']['count']:<7} "
        f"{tot['lines']['percent']:>7.2f}% "
        f"{tot['branches']['percent']:>7.2f}% "
        f"{tot['lines']['uncovered']:>7}"
    )
    if has_base:
        tot_line += f" {fmt_delta(tot['lines']['percent'], b_tot):>10}"
    print(tot_line)

    if top_gaps > 0 and py["files"]:
        extras_files = [
            (rel, rec) for rel, rec in py["files"].items() if rec["group"] == "k2-extras"
        ]
        gaps = sorted(
            extras_files,
            key=lambda kv: (-kv[1]["lines"]["uncovered"], kv[1]["lines"]["percent"], kv[0]),
        )[:top_gaps]
        if gaps:
            print(f"\nTop {len(gaps)} k2-extras Python files by uncovered lines:")
            print(f"  {'File':<42} {'Stmts':>13} {'Line%':>8} {'Branch%':>8} {'Uncov':>7}")
            for rel, rec in gaps:
                print(
                    f"  {rel:<42} "
                    f"{rec['lines']['covered']:>6}/{rec['lines']['count']:<6} "
                    f"{rec['lines']['percent']:>7.2f}% "
                    f"{rec['branches']['percent']:>7.2f}% "
                    f"{rec['lines']['uncovered']:>7}"
                )


def check_regressions(
    current: dict[str, Any],
    baseline: dict[str, Any] | None,
    tolerance: float,
    min_rust_lines: float | None,
    min_python_lines: float | None,
) -> list[str]:
    failures: list[str] = []

    if "rust" in current:
        cur_rust = current["rust"]
        cur_pct = cur_rust["totals"]["lines"]["percent"]
        if min_rust_lines is not None and cur_pct < min_rust_lines:
            failures.append(
                f"Rust line coverage {cur_pct:.2f}% < required minimum {min_rust_lines:.2f}%"
            )
        base_rust = (baseline or {}).get("rust")
        if base_rust and cur_rust.get("scope") == "workspace":
            base_pct = base_rust["totals"]["lines"]["percent"]
            if cur_pct + tolerance < base_pct:
                failures.append(
                    f"Rust workspace line coverage regressed: "
                    f"{base_pct:.2f}% -> {cur_pct:.2f}% (tolerance {tolerance:.2f}%)"
                )
            for crate, cdata in cur_rust["crates"].items():
                bc = base_rust.get("crates", {}).get(crate)
                if not bc:
                    continue
                cp = cdata["lines"]["percent"]
                bp = bc["lines"]["percent"]
                if cp + tolerance < bp:
                    failures.append(
                        f"Rust crate `{crate}` line coverage regressed: "
                        f"{bp:.2f}% -> {cp:.2f}% (tolerance {tolerance:.2f}%)"
                    )

    if "python" in current:
        cur_py = current["python"]
        k2_pct = cur_py["groups"].get("k2-extras", {}).get("lines", {}).get("percent")
        if min_python_lines is not None and k2_pct is not None and k2_pct < min_python_lines:
            failures.append(
                f"Python k2-extras line coverage {k2_pct:.2f}% < required minimum {min_python_lines:.2f}%"
            )
        base_py = (baseline or {}).get("python")
        if base_py:
            for group, gdata in cur_py["groups"].items():
                bg = base_py.get("groups", {}).get(group)
                if not bg:
                    continue
                cp = gdata["lines"]["percent"]
                bp = bg["lines"]["percent"]
                if cp + tolerance < bp:
                    failures.append(
                        f"Python group `{group}` line coverage regressed: "
                        f"{bp:.2f}% -> {cp:.2f}% (tolerance {tolerance:.2f}%)"
                    )

    return failures


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo-root", default=None, help="Repository root directory")
    ap.add_argument(
        "--suite",
        choices=("all", "rust", "python"),
        default="all",
        help="Which test suites to measure (default: all)",
    )
    ap.add_argument(
        "--crate",
        default=None,
        choices=RUST_ALL_CRATES,
        help="Focus Rust measurement on a single workspace crate (implies --suite rust unless --suite is explicit)",
    )
    ap.add_argument(
        "--baseline",
        default="tests/coverage-baseline.json",
        help="Path to committed baseline JSON relative to repo root (default: tests/coverage-baseline.json)",
    )
    ap.add_argument(
        "--save-baseline",
        action="store_true",
        help="Update the baseline JSON file with the newly measured results",
    )
    ap.add_argument(
        "--check",
        action="store_true",
        help="Exit non-zero if measured coverage regresses below baseline",
    )
    ap.add_argument(
        "--tolerance",
        type=float,
        default=0.10,
        help="Allowed regression tolerance in percentage points for --check (default: 0.10)",
    )
    ap.add_argument(
        "--min-rust-lines",
        type=float,
        default=None,
        help="Optional hard minimum for Rust line coverage (%%)",
    )
    ap.add_argument(
        "--min-python-lines",
        type=float,
        default=None,
        help="Optional hard minimum for Python k2-extras line coverage (%%)",
    )
    ap.add_argument("--json", dest="json_out", default=None, help="Write full JSON report to this path")
    ap.add_argument("--html", action="store_true", help="Emit HTML reports under coverage/{rust,python}/")
    ap.add_argument("--lcov", action="store_true", help="Emit LCOV reports under coverage/{rust,python}.lcov")
    ap.add_argument("--top-gaps", type=int, default=15, help="Show top N uncovered files per suite (default: 15)")
    ap.add_argument("--bins-dir", default=None, help="Prebuilt host Rust binaries directory for Python suite")
    ap.add_argument("--libs-dir", default=None, help="Prebuilt host Rust shared libs directory for Python suite")
    ap.add_argument("--no-build", action="store_true", help="Do not run `cargo build --workspace` before Python suite")
    ap.add_argument("--keep-tree", action="store_true", help="Preserve temporary assembled Python test tree")
    ap.add_argument("-v", "--verbose", action="store_true", help="Stream underlying test runner output")
    args = ap.parse_args(argv)

    repo_root = detect_repo_root(args.repo_root)
    suite = args.suite
    if args.crate and "--suite" not in (argv if argv is not None else sys.argv[1:]):
        suite = "rust"

    baseline_path = Path(args.baseline)
    if not baseline_path.is_absolute():
        baseline_path = repo_root / baseline_path

    baseline_data: dict[str, Any] | None = None
    if baseline_path.is_file():
        baseline_data = json.loads(baseline_path.read_text(encoding="utf-8"))

    report: dict[str, Any] = {
        "schema_version": 1,
        "git_commit": git_commit(repo_root),
        "measured_at": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    }

    if suite in ("all", "rust"):
        report["rust"] = measure_rust(
            repo_root,
            crate=args.crate,
            emit_html=args.html,
            emit_lcov=args.lcov,
            verbose=args.verbose,
        )
        print_rust_report(
            report["rust"],
            (baseline_data or {}).get("rust"),
            top_gaps=args.top_gaps,
        )

    if suite in ("all", "python"):
        report["python"] = measure_python(
            repo_root,
            bins_dir=Path(args.bins_dir) if args.bins_dir else None,
            libs_dir=Path(args.libs_dir) if args.libs_dir else None,
            no_build=args.no_build,
            emit_html=args.html,
            emit_lcov=args.lcov,
            keep_tree=args.keep_tree,
            verbose=args.verbose,
        )
        print_python_report(
            report["python"],
            (baseline_data or {}).get("python"),
            top_gaps=args.top_gaps,
        )

    if args.json_out:
        out_p = Path(args.json_out)
        if not out_p.is_absolute():
            out_p = repo_root / out_p
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2, sort_keys=False) + "\n", encoding="utf-8")
        print(f"\nWrote JSON coverage report: {out_p}")

    if args.save_baseline:
        if args.crate:
            raise RuntimeError("Refusing to --save-baseline for a single --crate; run full --suite rust or --suite all.")
        merged = dict(baseline_data or {})
        merged["schema_version"] = 1
        merged["git_commit"] = report["git_commit"]
        merged["measured_at"] = report["measured_at"]
        if "rust" in report:
            merged["rust"] = report["rust"]
        if "python" in report:
            merged["python"] = report["python"]
        baseline_path.parent.mkdir(parents=True, exist_ok=True)
        baseline_path.write_text(json.dumps(merged, indent=2, sort_keys=False) + "\n", encoding="utf-8")
        print(f"\nSaved coverage baseline: {baseline_path}")

    if args.check:
        if args.crate and args.min_rust_lines is None:
            print(
                "\nERROR: --check against the workspace baseline cannot be used with --crate "
                "(single-crate runs omit cross-crate workspace coverage). "
                "Run `--suite rust --check` or pass `--min-rust-lines`.",
                file=sys.stderr,
            )
            return 2
        if baseline_data is None and args.min_rust_lines is None and args.min_python_lines is None:
            print(f"\nERROR: --check requested but baseline not found at {baseline_path}", file=sys.stderr)
            return 1
        failures = check_regressions(
            report,
            baseline_data,
            tolerance=args.tolerance,
            min_rust_lines=args.min_rust_lines,
            min_python_lines=args.min_python_lines,
        )
        if failures:
            print("\nCoverage check FAILED:", file=sys.stderr)
            for f in failures:
                print(f"  - {f}", file=sys.stderr)
            return 1
        print("\nCoverage check PASSED (no regressions vs baseline).")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
