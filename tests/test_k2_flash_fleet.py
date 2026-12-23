"""Unit tests for /usr/bin/k2-flash-fleet self-healing 10-MCU firmware updater."""

from __future__ import annotations

import json
import os
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "os" / "bin" / "k2-flash-fleet"


def _write_exec(path: Path, body: str) -> None:
    path.write_text(body, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class TestK2FlashFleet(unittest.TestCase):
    def _make_fixture(self, tmp: Path) -> tuple[Path, Path, Path, Path]:
        fw = tmp / "firmware"
        specs = [
            ("k2mcu/k2mcu-main-gd32f303xe", "k2mc_001_001", 69580, "0xbf6a"),
            ("k2mcu/k2mcu-noz-gd32f303xb", "k2nz_001_001", 76496, "0xd33a"),
            ("k2foc/k2foc-023-axis", "k2foc_03_023", 52136, "0x1111"),
            ("k2foc/k2foc-022-extruder", "k2foc_03_022", 52136, "0x2222"),
            ("k2belt/k2belt-ch32v003", "k2b0_023_002", 5128, "0x3333"),
            ("k2rfid/k2rfid-gd32e230", "k2r0_010_003", 12136, "0x658d"),
        ]
        for rel, tag, sz, crc in specs:
            bpath = fw / f"{rel}.bin"
            bpath.parent.mkdir(parents=True, exist_ok=True)
            bpath.write_bytes(b"\x00" * 64)
            (fw / f"{rel}.manifest.json").write_text(
                json.dumps(
                    {
                        "size_bytes": sz,
                        "header": {
                            "version_tag_ascii": tag,
                            "stored_crc16": crc,
                        },
                    }
                ),
                encoding="utf-8",
            )

        log_path = tmp / "calls.log"
        bin_dir = tmp / "bin"
        bin_dir.mkdir()
        svc_dir = tmp / "k2host_svc"
        svc_dir.mkdir()

        # Mock k2busd: logs calls; returns stale tag k2r0_010_002 for 0x11, up-to-date for others.
        def frame_hex(addr: int, tag: str) -> str:
            tbytes = tag.encode("ascii").ljust(12, b"\x00")
            body = bytes([0xF7, addr, len(tbytes) + 3, 0x00, 0x0F]) + tbytes + b"\xAA"
            return body.hex()

        mock_k2busd = bin_dir / "k2busd"
        _write_exec(
            mock_k2busd,
            f"""#!/bin/sh
echo "k2busd $*" >> "{log_path}"
if [ "$1" = "ctl" ] && [ "$2" = "xfer" ]; then
    case "$3" in
        0x81) echo '{{"ok":true,"resp":"{frame_hex(0x81, "k2foc_03_023")}"}}' ;;
        0x82) echo '{{"ok":true,"resp":"{frame_hex(0x82, "k2foc_03_023")}"}}' ;;
        0x83) echo '{{"ok":true,"resp":"{frame_hex(0x83, "k2foc_03_023")}"}}' ;;
        0x84) echo '{{"ok":true,"resp":"{frame_hex(0x84, "k2foc_03_023")}"}}' ;;
        0x21) echo '{{"ok":true,"resp":"{frame_hex(0x21, "k2b0_023_002")}"}}' ;;
        0x22) echo '{{"ok":true,"resp":"{frame_hex(0x22, "k2b0_023_002")}"}}' ;;
        0x11) echo '{{"ok":true,"resp":"{frame_hex(0x11, "k2r0_010_002")}"}}' ;;
    esac
fi
exit 0
""",
        )
        mock_k2klippy = bin_dir / "k2klippy"
        _write_exec(mock_k2klippy, f'#!/bin/sh\necho "k2klippy $*" >> "{log_path}"\nexit 0\n')
        mock_s6 = bin_dir / "s6-svc"
        _write_exec(mock_s6, f'#!/bin/sh\necho "s6-svc $*" >> "{log_path}"\nexit 0\n')
        mock_wget = bin_dir / "wget"
        _write_exec(
            mock_wget,
            """#!/bin/sh
url=""
for a in "$@"; do url="$a"; done
case "$url" in
    *nozzle_mcu*) echo '{"result":{"status":{"mcu nozzle_mcu":{"mcu_version":"k2mcu-fw-0.1.1-noz0-gd32f303xb-k2nz_001_001"}}}}' ;;
    *query?mcu*)  echo '{"result":{"status":{"mcu":{"mcu_version":"k2mcu-fw-0.1.0-mcu0-gd32f303xe"}}}}' ;;
    *extruder*)   echo '{"result":{"status":{"extruder":{"temperature":24.0,"target":0.0}}}}' ;;
esac
exit 0
""",
        )
        return fw, bin_dir, svc_dir, log_path

    def test_status_and_stale_only_self_heal_execution(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            fw, bin_dir, svc_dir, log_path = self._make_fixture(tmp)
            env = {
                **os.environ,
                "PATH": f"{bin_dir}:{os.environ.get('PATH', '/usr/bin:/bin')}",
                "K2_FW_ROOT": str(fw),
                "K2BUSD_BIN": str(bin_dir / "k2busd"),
                "K2KLIPPY_BIN": str(bin_dir / "k2klippy"),
                "K2HOST_SVC": str(svc_dir),
            }

            # 1. --status reports 0x11 STALE and all other probed MCUs UP_TO_DATE
            st = subprocess.run(
                ["sh", str(SCRIPT), "--status"], env=env, capture_output=True, text=True, check=True
            )
            self.assertIn("rfid(0x11)", st.stdout)
            self.assertIn("k2r0_010_002", st.stdout)
            self.assertIn("state=STALE", st.stdout)
            self.assertIn("state=UP_TO_DATE", st.stdout)

            # 2. --execute --only stale flashes ONLY stale 0x11 and mcu0, demotes bus, stops & restarts k2host!
            log_path.unlink(missing_ok=True)
            ex = subprocess.run(
                ["sh", str(SCRIPT), "--execute", "--only", "stale"],
                env=env,
                capture_output=True,
                text=True,
                check=True,
            )
            calls = log_path.read_text(encoding="utf-8")
            self.assertIn("k2busd ctl set-baud 230400", calls)
            self.assertIn("s6-svc -d", calls)
            self.assertIn("s6-svc -u", calls)
            self.assertIn("flash-rfid", calls)
            self.assertIn("--verify-wake --execute", calls)
            self.assertIn("flash-mcu", calls)
            self.assertIn("--target mcu0", calls)
            self.assertNotIn("--target noz0", calls)
            self.assertNotIn("flash-belt", calls)
            self.assertNotIn("flash-023", calls)
            self.assertIn("2 target(s) flashed", ex.stderr)

    def test_hot_heater_refuses_flash(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            fw, bin_dir, svc_dir, _ = self._make_fixture(tmp)
            _write_exec(
                bin_dir / "wget",
                """#!/bin/sh
echo '{"result":{"status":{"extruder":{"temperature":210.0,"target":220.0}}}}'
exit 0
""",
            )
            env = {
                **os.environ,
                "PATH": f"{bin_dir}:{os.environ.get('PATH', '/usr/bin:/bin')}",
                "K2_FW_ROOT": str(fw),
                "K2BUSD_BIN": str(bin_dir / "k2busd"),
                "K2HOST_SVC": str(svc_dir),
            }
            res = subprocess.run(
                ["sh", str(SCRIPT), "--execute", "--only", "rfid"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(res.returncode, 0)
            self.assertIn("refusing fleet flash", res.stderr)


if __name__ == "__main__":
    unittest.main()
