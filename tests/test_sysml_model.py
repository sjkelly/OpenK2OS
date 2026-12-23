"""Unit tests for tools/check_sysml.py and repository SysML v2 parity."""

from __future__ import annotations

import io
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import check_sysml  # noqa: E402


MINIMAL_CARGO = """\
[workspace]
resolver = "2"
members = [
  "k2alpha", # comment ignored
  "k2beta-core",
]
"""

MINIMAL_SYSML = """\
/* Header comment with 'unclosed quote and { braces } */
package Demo {
    // Line comment with ( unbalanced paren
    part def Crate_k2alpha {
        attribute note : String = "string with // and /* and { and \\" escaped";
        attribute path : String = 'single\\'quoted\\n';
    }
    part def Crate_k2betaCore {
        doc /* ok */
    }
    requirement def <'REQ-ACC-001'> AccReq;
    requirement k2SystemSpec {
        requirement rAcc001 : AccReq;
    }
    satisfy k2SystemSpec.rAcc001 by k2alpha;
    verify k2SystemSpec.rAcc001;
}
"""

MINIMAL_ARCH_MD = """\
# Architecture

See [model](sysml/demo.sysml) and [external](https://example.com) and [anchor](#section) and [mail](mailto:a@b) and [empty]().

```markdown
[ignored in fence](does-not-exist.md)
```

| Crate | Role |
| :--- | :--- |
| **`k2alpha`** | Alpha |
| **`k2beta-core`** | Beta |

Covers REQ-ACC-001.

```mermaid
flowchart LR
    A["Node A"] --> B["Node B"]
```
"""

MINIMAL_DOCS_README = """\
# Docs
- [Architecture](ARCHITECTURE-SYSML.md#top)
"""


def write_fixture(
    root: Path,
    *,
    cargo: str = MINIMAL_CARGO,
    sysml: str = MINIMAL_SYSML,
    arch_md: str = MINIMAL_ARCH_MD,
    docs_readme: str = MINIMAL_DOCS_README,
) -> None:
    (root / "Cargo.toml").write_text(cargo, encoding="utf-8")
    sysml_file = root / "docs" / "sysml" / "k2_openklipper.sysml"
    sysml_file.parent.mkdir(parents=True, exist_ok=True)
    sysml_file.write_text(sysml, encoding="utf-8")
    (root / "docs" / "sysml" / "demo.sysml").write_text("", encoding="utf-8")
    (root / "docs" / "ARCHITECTURE-SYSML.md").write_text(arch_md, encoding="utf-8")
    (root / "docs" / "README.md").write_text(docs_readme, encoding="utf-8")


class TestRepoSysmlParity(unittest.TestCase):
    def test_repo_passes_all_checks(self) -> None:
        if not (ROOT / "Cargo.toml").is_file():  # pragma: no cover
            self.skipTest("Cargo.toml absent in assembled test tree")
        errors = check_sysml.validate_all(ROOT)
        self.assertEqual(errors, [])

    def test_cli_main_passes_on_repo(self) -> None:
        if not (ROOT / "Cargo.toml").is_file():  # pragma: no cover
            self.skipTest("Cargo.toml absent in assembled test tree")
        stdout = io.StringIO()
        with redirect_stdout(stdout):
            rc = check_sysml.main(["--root", str(ROOT)])
        self.assertEqual(rc, 0)
        self.assertIn("OK:", stdout.getvalue())


class TestCheckSysmlDetectors(unittest.TestCase):
    def test_valid_synthetic_fixture_and_cli(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            write_fixture(root)
            self.assertEqual(check_sysml.validate_all(root), [])
            out = io.StringIO()
            with redirect_stdout(out):
                rc = check_sysml.main(["--root", str(root)])
            self.assertEqual(rc, 0)

    def test_missing_required_files_and_cli_failure(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            err = io.StringIO()
            with redirect_stderr(err):
                rc = check_sysml.main(["--root", str(root)])
            self.assertEqual(rc, 1)
            self.assertIn("Missing required file:", err.getvalue())

    def test_strip_comments_and_strings_edge_cases(self) -> None:
        stripped, errs = check_sysml.strip_sysml_comments_and_strings(
            "a = 'line1\\\nline2\nend'\n/* unclosed\ncomment", strip_strings=True
        )
        self.assertIn("a = ", stripped)
        self.assertEqual(len(errs), 1)
        self.assertIn("Unterminated block comment", errs[0])

        _s2, errs2 = check_sysml.strip_sysml_comments_and_strings(
            'x = "unterminated\nvalue', strip_strings=True
        )
        self.assertEqual(len(errs2), 1)
        self.assertIn("Unterminated string literal", errs2[0])

        preserved, errs3 = check_sysml.strip_sysml_comments_and_strings(
            "req = 'REQ-ACC-001' // cmt\n", strip_strings=False
        )
        self.assertEqual(errs3, [])
        self.assertIn("'REQ-ACC-001'", preserved)
        self.assertNotIn("cmt", preserved)

        preserved_esc, errs4 = check_sysml.strip_sysml_comments_and_strings(
            's = "a\\"b\\\nc" /* c */', strip_strings=False
        )
        self.assertEqual(errs4, [])
        self.assertIn('\\"b', preserved_esc)
        self.assertNotIn("/* c */", preserved_esc)

    def test_unbalanced_delimiters(self) -> None:
        self.assertTrue(
            any("unexpected closing" in e for e in check_sysml.check_sysml_delimiters("pkg }"))
        )
        self.assertTrue(
            any("mismatched delimiter" in e for e in check_sysml.check_sysml_delimiters("pkg { ] }"))
        )
        self.assertTrue(
            any("unclosed delimiter" in e for e in check_sysml.check_sysml_delimiters("pkg { ("))
        )

    def test_crate_parity_detectors(self) -> None:
        self.assertTrue(
            any(
                "no [workspace].members" in e
                for e in check_sysml.check_crate_parity("[package]\nname='x'\n", "", "")
            )
        )
        self.assertTrue(
            any(
                "no [workspace].members" in e
                for e in check_sysml.check_crate_parity(
                    "[workspace]\nresolver='2'\n[profile.release]\n", "", ""
                )
            )
        )
        # Missing & extra in SysML, duplicate in SysML
        bad_sysml = (
            "part def Crate_k2alpha {}\n"
            "part def Crate_k2alpha {}\n"
            "part def Crate_k2gamma {}\n"
        )
        errs = check_sysml.check_crate_parity(MINIMAL_CARGO, bad_sysml, MINIMAL_ARCH_MD)
        self.assertTrue(any("duplicate Crate_*" in e for e in errs))
        self.assertTrue(any("SysML missing crates" in e and "k2beta-core" in e for e in errs))
        self.assertTrue(any("SysML extra crates" in e and "k2gamma" in e for e in errs))

        # Missing table in Markdown
        errs_no_tbl = check_sysml.check_crate_parity(MINIMAL_CARGO, MINIMAL_SYSML, "# No table\n")
        self.assertTrue(any("table" in e for e in errs_no_tbl))

        # Table without separator, duplicate/missing/extra rows, empty row cell
        bad_md = "| Crate | Role |\n| **`k2alpha`** | dup |\n| **`k2alpha`** | dup |\n| **`k2delta`** | extra |\n| no backtick | skip |\n|"
        errs_md = check_sysml.check_crate_parity(MINIMAL_CARGO, MINIMAL_SYSML, bad_md)
        self.assertTrue(any("duplicate crate rows" in e for e in errs_md))
        self.assertTrue(any("ARCHITECTURE-SYSML.md missing crates" in e and "k2beta-core" in e for e in errs_md))
        self.assertTrue(any("ARCHITECTURE-SYSML.md extra crates" in e and "k2delta" in e for e in errs_md))

    def test_requirement_integrity_detectors(self) -> None:
        # Missing REQ in MD, extra REQ in MD, missing k2SystemSpec
        errs_missing_spec = check_sysml.check_requirement_integrity(
            "requirement def <'REQ-ACC-001'> A;", "REQ-ACC-001 REQ-RT-999"
        )
        self.assertTrue(any("SysML missing REQ IDs" in e and "REQ-RT-999" in e for e in errs_missing_spec))
        self.assertTrue(any("k2SystemSpec" in e for e in errs_missing_spec))

        # Unclosed k2SystemSpec block
        errs_unclosed = check_sysml.check_requirement_integrity(
            "requirement k2SystemSpec { requirement rA : A; { nested }", ""
        )
        self.assertTrue(any("k2SystemSpec" in e for e in errs_unclosed))

        # Unsatisfied, unverified, and dangling refs
        bad_req_sysml = """\
package P {
    requirement def <'REQ-ACC-001'> A;
    requirement def <'REQ-ACC-002'> B;
    requirement k2SystemSpec {
        requirement rAcc001 : A;
        requirement rAcc002 : B;
    }
    satisfy k2SystemSpec.rAcc001 by x;
    verify k2SystemSpec.rGhost;
}
"""
        errs = check_sysml.check_requirement_integrity(bad_req_sysml, "REQ-ACC-001")
        self.assertTrue(any("ARCHITECTURE-SYSML.md missing REQ IDs" in e and "REQ-ACC-002" in e for e in errs))
        self.assertTrue(any("unsatisfied" in e and "rAcc002" in e for e in errs))
        self.assertTrue(any("unverified" in e and "rAcc001" in e for e in errs))
        self.assertTrue(any("dangling" in e and "rGhost" in e for e in errs))

    def test_markdown_links_broken_and_fenced(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            doc = Path(td) / "test.md"
            doc.write_text(
                "Valid [ok](exists.md)\nBroken [bad](missing%20file.md)\n",
                encoding="utf-8",
            )
            (Path(td) / "exists.md").write_text("", encoding="utf-8")
            errs = check_sysml.check_markdown_links(doc)
            self.assertEqual(len(errs), 1)
            self.assertIn("missing%20file.md", errs[0])

    def test_validate_all_checks_nested_docs_and_top_readme_links(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            write_fixture(root)
            (root / "README.md").write_text("[ok](docs/README.md)\n", encoding="utf-8")
            nested = root / "docs" / "guides" / "sub.md"
            nested.parent.mkdir(parents=True, exist_ok=True)
            nested.write_text("[broken](../missing-target.md)\n", encoding="utf-8")
            errs = check_sysml.validate_all(root)
            self.assertEqual(len(errs), 1)
            self.assertIn("missing-target.md", errs[0])

    def test_mermaid_detectors(self) -> None:
        bad_md = """\
```mermaid
pie title Not Supported
    "a" : 1
```

```mermaid
flowchart TD
    A["line1<br/>line2"] --> B["<b>bold</b>"]
```

```mermaid
flowchart LR
    X --> Y
"""
        errs = check_sysml.check_mermaid_blocks(bad_md, "test.md")
        self.assertTrue(any("unsupported or empty" in e for e in errs))
        self.assertTrue(any("raw HTML tag" in e for e in errs))
        self.assertTrue(any("unclosed mermaid" in e for e in errs))


if __name__ == "__main__":
    unittest.main()
