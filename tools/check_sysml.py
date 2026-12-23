#!/usr/bin/env python3
"""Automated SysML v2 parity, integrity, link, and Mermaid checker.

Validates consistency across:
  - Cargo.toml ([workspace].members)
  - docs/sysml/k2_openklipper.sysml
  - docs/ARCHITECTURE-SYSML.md
  - docs/README.md
  - All repository markdown links (README.md, CONTRIBUTING.md, THIRD_PARTY.md, docs/**/*.md)

Stdlib-only Python 3. Exit code 0 on pass, 1 on any validation failure.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from urllib.parse import unquote

DELIM_PAIRS = {"(": ")", "[": "]", "{": "}"}
CLOSING_TO_OPENING = {v: k for k, v in DELIM_PAIRS.items()}
SUPPORTED_MERMAID_PREFIXES = (
    "flowchart ",
    "graph ",
    "stateDiagram-v2",
    "stateDiagram",
    "sequenceDiagram",
    "classDiagram",
    "erDiagram",
    "xychart-beta",
)
HTML_TAG_RE = re.compile(r"<\s*/?\s*(br|b|i|span|div)\b", re.IGNORECASE)
MD_LINK_RE = re.compile(r"\[[^\]]*\]\(([^)]+)\)")
REQ_ID_MD_RE = re.compile(r"\b(REQ-[A-Z]+-\d+)\b")
REQ_ID_SYSML_RE = re.compile(r"'(REQ-[A-Z]+-\d+)'")


def strip_sysml_comments_and_strings(
    text: str, *, strip_strings: bool = True
) -> tuple[str, list[str]]:
    """Strip SysML comments (and optionally quoted strings), preserving newlines."""
    out: list[str] = []
    errors: list[str] = []
    n = len(text)
    i = 0
    line = 1
    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if ch == "/" and nxt == "/":
            i += 2
            while i < n and text[i] != "\n":
                i += 1
        elif ch == "/" and nxt == "*":
            start_line = line
            i += 2
            closed = False
            while i < n:
                if text[i] == "*" and i + 1 < n and text[i + 1] == "/":
                    i += 2
                    closed = True
                    break
                if text[i] == "\n":
                    out.append("\n")
                    line += 1
                i += 1
            if not closed:
                errors.append(f"Unterminated block comment starting at line {start_line}")
        elif ch in ('"', "'"):
            quote = ch
            start_line = line
            if not strip_strings:
                out.append(ch)
            i += 1
            closed = False
            while i < n:
                c = text[i]
                if c == "\\" and i + 1 < n:
                    if not strip_strings:
                        out.append(c)
                        out.append(text[i + 1])
                    if text[i + 1] == "\n":
                        line += 1
                        if strip_strings:
                            out.append("\n")
                    i += 2
                    continue
                if c == "\n":
                    line += 1
                    out.append("\n")
                    i += 1
                    continue
                if c == quote:
                    if not strip_strings:
                        out.append(c)
                    i += 1
                    closed = True
                    break
                if not strip_strings:
                    out.append(c)
                i += 1
            if not closed:
                errors.append(f"Unterminated string literal ({quote}) starting at line {start_line}")
        else:
            if ch == "\n":
                line += 1
            out.append(ch)
            i += 1
    return "".join(out), errors


def check_sysml_delimiters(text: str, label: str = "k2_openklipper.sysml") -> list[str]:
    """Validate balanced (), [], and {} outside SysML comments and strings."""
    stripped, errors = strip_sysml_comments_and_strings(text, strip_strings=True)
    stack: list[tuple[str, int]] = []
    line = 1
    for ch in stripped:
        if ch == "\n":
            line += 1
        elif ch in DELIM_PAIRS:
            stack.append((ch, line))
        elif ch in CLOSING_TO_OPENING:
            expected_open = CLOSING_TO_OPENING[ch]
            if not stack:
                errors.append(f"{label}:{line}: unexpected closing '{ch}'")
            else:
                top_ch, top_line = stack.pop()
                if top_ch != expected_open:
                    errors.append(
                        f"{label}:{line}: mismatched delimiter '{top_ch}' "
                        f"(line {top_line}) closed by '{ch}'"
                    )
    for open_ch, open_line in stack:
        errors.append(f"{label}:{open_line}: unclosed delimiter '{open_ch}'")
    return errors


def sysml_crate_to_cargo(name: str) -> str:
    """Convert SysML `Crate_<CamelCase>` part def identifier to Cargo crate name."""
    raw = name.removeprefix("Crate_")
    return re.sub(r"([a-z0-9])([A-Z])", r"\1-\2", raw).lower()


def extract_cargo_workspace_members(cargo_text: str) -> list[str]:
    """Extract `[workspace].members` entries from Cargo.toml text."""
    header = re.search(r"(?m)^\[workspace\]\s*$", cargo_text)
    if not header:
        return []
    rest = cargo_text[header.end() :]
    next_sec = re.search(r"(?m)^\s*\[", rest)
    section = rest[: next_sec.start()] if next_sec else rest
    match = re.search(r"\bmembers\s*=\s*\[([^\]]*)\]", section)
    if not match:
        return []
    body = re.sub(r"#[^\n]*", "", match.group(1))
    return re.findall(r'"([^"]+)"', body)


def extract_sysml_crates(sysml_text: str) -> list[str]:
    """Extract `Crate_<CamelCase>` part defs mapped to Cargo crate names."""
    stripped, _ = strip_sysml_comments_and_strings(sysml_text, strip_strings=True)
    defs = re.findall(r"\bpart\s+def\s+(Crate_[A-Za-z0-9_]+)\b", stripped)
    return [sysml_crate_to_cargo(name) for name in defs]


def extract_md_crate_table(md_text: str) -> list[str] | None:
    """Extract backticked crate names from the first `| Crate | ... |` table."""
    lines = md_text.splitlines()
    for idx, line in enumerate(lines):
        if re.match(r"^\|\s*Crate\s*\|", line):
            crates: list[str] = []
            row_idx = idx + 1
            if row_idx < len(lines) and re.match(r"^\|\s*:?-{3,}", lines[row_idx]):
                row_idx += 1
            while row_idx < len(lines) and lines[row_idx].lstrip().startswith("|"):
                cells = lines[row_idx].split("|")
                m = re.search(r"`([^`]+)`", cells[1])
                if m:
                    crates.append(m.group(1))
                row_idx += 1
            return crates
    return None


def check_crate_parity(cargo_text: str, sysml_text: str, arch_md_text: str) -> list[str]:
    """Validate 100% crate parity across Cargo.toml, SysML model, and architecture doc."""
    errors: list[str] = []
    cargo_crates = set(extract_cargo_workspace_members(cargo_text))
    if not cargo_crates:
        errors.append("Cargo.toml: no [workspace].members entries found")
        return errors

    sysml_list = extract_sysml_crates(sysml_text)
    sysml_crates = set(sysml_list)
    if len(sysml_list) != len(sysml_crates):
        errors.append("SysML: duplicate Crate_* part def declarations found")

    missing_sysml = sorted(cargo_crates - sysml_crates)
    extra_sysml = sorted(sysml_crates - cargo_crates)
    if missing_sysml:
        errors.append(f"SysML missing crates from Cargo.toml: {', '.join(missing_sysml)}")
    if extra_sysml:
        errors.append(f"SysML extra crates not in Cargo.toml: {', '.join(extra_sysml)}")

    md_list = extract_md_crate_table(arch_md_text)
    if md_list is None:
        errors.append("ARCHITECTURE-SYSML.md: crate allocation table (`| Crate |`) not found")
        return errors

    md_crates = set(md_list)
    if len(md_list) != len(md_crates):
        errors.append("ARCHITECTURE-SYSML.md: duplicate crate rows in allocation table")

    missing_md = sorted(cargo_crates - md_crates)
    extra_md = sorted(md_crates - cargo_crates)
    if missing_md:
        errors.append(f"ARCHITECTURE-SYSML.md missing crates from Cargo.toml: {', '.join(missing_md)}")
    if extra_md:
        errors.append(f"ARCHITECTURE-SYSML.md extra crates not in Cargo.toml: {', '.join(extra_md)}")
    return errors


def extract_k2_system_spec_body(stripped_text: str) -> str | None:
    """Return the brace-balanced body inside `requirement k2SystemSpec { ... }`."""
    match = re.search(r"\brequirement\s+k2SystemSpec\s*\{", stripped_text)
    if not match:
        return None
    start = match.end()
    depth = 1
    i = start
    while i < len(stripped_text):
        ch = stripped_text[i]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return stripped_text[start:i]
        i += 1
    return None


def check_requirement_integrity(sysml_text: str, arch_md_text: str) -> list[str]:
    """Validate REQ-* parity and k2SystemSpec satisfy/verify coverage & references."""
    errors: list[str] = []
    no_comments, _ = strip_sysml_comments_and_strings(sysml_text, strip_strings=False)
    stripped, _ = strip_sysml_comments_and_strings(sysml_text, strip_strings=True)

    sysml_reqs = set(REQ_ID_SYSML_RE.findall(no_comments))
    md_reqs = set(REQ_ID_MD_RE.findall(arch_md_text))
    missing_md = sorted(sysml_reqs - md_reqs)
    extra_md = sorted(md_reqs - sysml_reqs)
    if missing_md:
        errors.append(f"ARCHITECTURE-SYSML.md missing REQ IDs from SysML: {', '.join(missing_md)}")
    if extra_md:
        errors.append(f"SysML missing REQ IDs referenced in ARCHITECTURE-SYSML.md: {', '.join(extra_md)}")

    spec_body = extract_k2_system_spec_body(stripped)
    if spec_body is None:
        errors.append("SysML: `requirement k2SystemSpec { ... }` block not found or unclosed")
        return errors

    declared = set(re.findall(r"\brequirement\s+(r[A-Za-z0-9_]+)\s*:", spec_body))
    satisfied = set(re.findall(r"\bsatisfy\s+k2SystemSpec\.(r[A-Za-z0-9_]+)\b", stripped))
    verified = set(re.findall(r"\bverify\s+k2SystemSpec\.(r[A-Za-z0-9_]+)\b", stripped))
    all_refs = set(re.findall(r"\bk2SystemSpec\.(r[A-Za-z0-9_]+)\b", stripped))

    unsatisfied = sorted(declared - satisfied)
    unverified = sorted(declared - verified)
    dangling = sorted(all_refs - declared)
    if unsatisfied:
        errors.append(f"SysML k2SystemSpec unsatisfied requirements: {', '.join(unsatisfied)}")
    if unverified:
        errors.append(f"SysML k2SystemSpec unverified requirements: {', '.join(unverified)}")
    if dangling:
        errors.append(f"SysML dangling k2SystemSpec references: {', '.join(dangling)}")
    return errors


def check_markdown_links(doc_path: Path) -> list[str]:
    """Validate all relative markdown links in `doc_path` exist on disk."""
    errors: list[str] = []
    text = doc_path.read_text(encoding="utf-8")
    in_fence = False
    for line_no, line in enumerate(text.splitlines(), start=1):
        if line.lstrip().startswith(("```", "~~~")):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        for match in MD_LINK_RE.finditer(line):
            target = match.group(1).strip()
            if not target or target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            rel_part = unquote(target.split("#", 1)[0])
            resolved = (doc_path.parent / rel_part).resolve()
            if not resolved.exists():
                errors.append(f"{doc_path.name}:{line_no}: broken relative link '{target}'")
    return errors


def check_mermaid_blocks(md_text: str, label: str = "ARCHITECTURE-SYSML.md") -> list[str]:
    """Validate Mermaid fenced block diagram headers and forbid raw HTML tags."""
    errors: list[str] = []
    lines = md_text.splitlines()
    in_mermaid = False
    start_line = 0
    block_lines: list[tuple[int, str]] = []

    for line_no, line in enumerate(lines, start=1):
        stripped = line.strip()
        if not in_mermaid:
            if re.match(r"^```mermaid\s*$", stripped):
                in_mermaid = True
                start_line = line_no
                block_lines = []
        else:
            if re.match(r"^```\s*$", stripped):
                in_mermaid = False
                first_content = next((s.strip() for _n, s in block_lines if s.strip()), "")
                if not any(first_content.startswith(p) for p in SUPPORTED_MERMAID_PREFIXES):
                    errors.append(
                        f"{label}:{start_line}: unsupported or empty mermaid diagram header '{first_content}'"
                    )
                for b_line_no, b_line in block_lines:
                    if HTML_TAG_RE.search(b_line):
                        errors.append(
                            f"{label}:{b_line_no}: raw HTML tag forbidden in mermaid block"
                        )
            else:
                block_lines.append((line_no, line))

    if in_mermaid:
        errors.append(f"{label}:{start_line}: unclosed mermaid fenced block")
    return errors


def validate_all(root: Path) -> list[str]:
    """Run all SysML parity, integrity, link, and Mermaid checks against `root`."""
    cargo_path = root / "Cargo.toml"
    sysml_path = root / "docs" / "sysml" / "k2_openklipper.sysml"
    arch_md_path = root / "docs" / "ARCHITECTURE-SYSML.md"
    docs_readme_path = root / "docs" / "README.md"

    errors: list[str] = []
    required = (cargo_path, sysml_path, arch_md_path, docs_readme_path)
    missing = [str(p.relative_to(root)) for p in required if not p.is_file()]
    if missing:
        return [f"Missing required file: {m}" for m in missing]

    cargo_text = cargo_path.read_text(encoding="utf-8")
    sysml_text = sysml_path.read_text(encoding="utf-8")
    arch_md_text = arch_md_path.read_text(encoding="utf-8")

    errors.extend(check_sysml_delimiters(sysml_text, str(sysml_path.relative_to(root))))
    errors.extend(check_crate_parity(cargo_text, sysml_text, arch_md_text))
    errors.extend(check_requirement_integrity(sysml_text, arch_md_text))

    md_targets: list[Path] = []
    for top in ("README.md", "CONTRIBUTING.md", "THIRD_PARTY.md"):
        tp = root / top
        if tp.is_file():
            md_targets.append(tp)
    md_targets.extend(sorted((root / "docs").rglob("*.md")))
    seen: set[Path] = set()
    for md_path in md_targets:
        resolved = md_path.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        errors.extend(check_markdown_links(md_path))

    errors.extend(check_mermaid_blocks(arch_md_text, str(arch_md_path.relative_to(root))))
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        default=str(Path(__file__).resolve().parents[1]),
        help="Repository root directory (default: parent of tools/)",
    )
    args = parser.parse_args(argv)
    root = Path(args.root).resolve()
    errors = validate_all(root)
    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        print(f"SysML check FAILED with {len(errors)} error(s).", file=sys.stderr)
        return 1
    print(f"OK: SysML model, crate/REQ parity, links, and Mermaid blocks valid ({root}).")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
