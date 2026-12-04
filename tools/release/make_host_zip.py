#!/usr/bin/env python3
# Build k2-openklipper-host.zip for a release tag: the release for an
# external Klipper host (docs/EXTERNAL-HOST.md), installed and updated by
# Moonraker's Update Manager ([update_manager k2-openklipper], type: zip).
#
#   python3 tools/release/make_host_zip.py v0.4.3-alpha.1 k2-openklipper-host.zip
#
# Assembles the repository (upstream submodules + patches + k2-extras) without
# the K2's ARM C helper (an external host builds its own on first start), plus
# release_info.json naming the project and version for Moonraker.
#
# Copyright (C) 2026  Hark Tech
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import os
import stat
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ASSET_NAME = "k2-openklipper-host.zip"
SKIP = {"klippy/chelper/c_helper.so", "release_info.json"}


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: make_host_zip.py <tag> <out.zip>")
    tag, out = sys.argv[1:]
    root = Path(__file__).resolve().parents[2]
    info = {
        "project_name": "K2-OpenKlipper",
        "project_owner": "grant0013",
        "version": tag,
        "asset_name": ASSET_NAME,
    }
    count = 0
    with tempfile.TemporaryDirectory() as tmp:
        assembled = Path(tmp) / "assembled"
        subprocess.run(
            [
                sys.executable,
                str(root / "tools" / "assemble.py"),
                "--source-root", str(root),
                "--out", str(assembled),
                "--no-tests",
            ],
            check=True,
        )
        with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as zf:
            for p in sorted(assembled.rglob("*")):
                if p.is_dir():
                    continue
                if p.is_symlink():
                    sys.exit("unsupported archive entry (symlink?): %s" % p)
                rel = p.relative_to(assembled).as_posix()
                if rel in SKIP:
                    continue
                mode = stat.S_IMODE(os.stat(p).st_mode)
                zi = zipfile.ZipInfo(rel)
                # Moonraker sets each extracted file's mode from these bits
                zi.external_attr = (stat.S_IFREG | (mode & 0o777)) << 16
                zi.compress_type = zipfile.ZIP_DEFLATED
                zf.writestr(zi, p.read_bytes())
                count += 1
            zi = zipfile.ZipInfo("release_info.json")
            zi.external_attr = (stat.S_IFREG | 0o644) << 16
            zf.writestr(zi, json.dumps(info, indent=4) + "\n")
    print("%s: %d files from %s" % (out, count + 1, tag))


if __name__ == "__main__":
    main()
