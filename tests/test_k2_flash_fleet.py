"""Unit tests for /usr/bin/k2-flash-fleet self-healing 10-MCU firmware updater & --auto mode."""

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
    def _make_fixture(
        self,
        tmp: Path,
        *,
        belt_x_tag: str = "k2b0_023_002",
        foc_e_tag: str = "k2foc_03_022",
        print_state: str = "standby",
        can_resume_plr: bool = False,
        extruder_temp: float = 24.0,
        extruder_target: float = 0.0,
    ) -> tuple[Path, Path, Path, Path, Path]:
        fw = tmp / "firmware"
        specs = [
            ("k2mcu/k2mcu-main-gd32f303xe", "k2mc_001_002", 69580, "0xbf6a"),
            ("k2mcu/k2mcu-noz-gd32f303xb", "k2nz_001_002", 76496, "0xd33a"),
            ("k2foc/k2foc-023-axis", "k2foc_03_023", 52136, "0x1111"),
            ("k2foc/k2foc-022-extruder", "k2foc_03_022", 52136, "0x2222"),
            ("k2belt/k2belt-ch32v003", "k2b0_023_002", 5128, "0x3333"),
            ("k2rfid/k2rfid-gd32e230", "k2r0_010_004", 12136, "0x658d"),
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
        stamp_dir = tmp / "stamps"
        stamp_dir.mkdir()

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
        0x21) echo '{{"ok":true,"resp":"{frame_hex(0x21, belt_x_tag)}"}}' ;;
        0x22) echo '{{"ok":true,"resp":"{frame_hex(0x22, "k2b0_023_002")}"}}' ;;
        0x11) echo '{{"ok":true,"resp":"{frame_hex(0x11, "k2r0_010_003")}"}}' ;;
    esac
fi
exit 0
""",
        )
        mock_k2klippy = bin_dir / "k2klippy"
        _write_exec(mock_k2klippy, f'#!/bin/sh\necho "k2klippy $*" >> "{log_path}"\nexit 0\n')
        mock_s6 = bin_dir / "s6-svc"
        _write_exec(mock_s6, f'#!/bin/sh\necho "s6-svc $*" >> "{log_path}"\nexit 0\n')
        plr_str = "true" if can_resume_plr else "false"
        mock_wget = bin_dir / "wget"
        _write_exec(
            mock_wget,
            f"""#!/bin/sh
url=""
for a in "$@"; do url="$a"; done
case "$url" in
    *webhooks*k2_motor_bus*)
        echo '{{"result":{{"status":{{"webhooks":{{"state":"ready"}},"k2_motor_bus":{{"motors_ready":true,"e_fw_version":"{foc_e_tag}"}},"print_stats":{{"state":"{print_state}"}},"hark_plr":{{"can_resume":{plr_str}}}}}}}}}' ;;
    *print_stats*hark_plr*)
        echo '{{"result":{{"status":{{"print_stats":{{"state":"{print_state}"}},"hark_plr":{{"can_resume":{plr_str}}}}}}}}}' ;;
    *k2_motor_bus*)
        echo '{{"result":{{"status":{{"k2_motor_bus":{{"motors_ready":true,"e_fw_version":"{foc_e_tag}"}}}}}}}}' ;;
    *nozzle_mcu*)
        echo '{{"result":{{"status":{{"mcu nozzle_mcu":{{"mcu_version":"k2mcu-fw-0.1.2-noz0-gd32f303xb-k2nz_001_002"}}}}}}}}' ;;
    *query?mcu*)
        echo '{{"result":{{"status":{{"mcu":{{"mcu_version":"k2mcu-fw-0.1.1-mcu0-gd32f303xe-k2mc_001_001"}}}}}}}}' ;;
    *extruder*)
        echo '{{"result":{{"status":{{"extruder":{{"temperature":{extruder_temp},"target":{extruder_target}}}}}}}}}' ;;
esac
exit 0
""",
        )
        return fw, bin_dir, svc_dir, stamp_dir, log_path

    def _env(self, fw: Path, bin_dir: Path, svc_dir: Path, stamp_dir: Path) -> dict[str, str]:
        return {
            **os.environ,
            "PATH": f"{bin_dir}:{os.environ.get('PATH', '/usr/bin:/bin')}",
            "K2_FW_ROOT": str(fw),
            "K2BUSD_BIN": str(bin_dir / "k2busd"),
            "K2KLIPPY_BIN": str(bin_dir / "k2klippy"),
            "K2HOST_SVC": str(svc_dir),
            "K2_FLEET_STAMP_DIR": str(stamp_dir),
            "K2_AUTO_WAIT_S": "3",
        }

    def test_status_10_mcu_audit_and_stale_only_self_heal(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            fw, bin_dir, svc_dir, stamp_dir, log_path = self._make_fixture(
                Path(td), belt_x_tag="bet0_023_000", foc_e_tag="k2foc_03_022"
            )
            env = self._env(fw, bin_dir, svc_dir, stamp_dir)

            # 1. --status audits all 10 MCUs including foc-e(022), distinguishes STALE_OSS vs STOCK!
            st = subprocess.run(
                ["sh", str(SCRIPT), "--status"], env=env, capture_output=True, text=True, check=True
            )
            self.assertIn("foc-e(022)", st.stdout)
            self.assertIn("k2foc_03_022", st.stdout)
            self.assertIn("state=STALE_OSS", st.stdout)
            self.assertIn("state=STOCK", st.stdout)
            self.assertIn("state=UP_TO_DATE", st.stdout)

            # 2. --auto flashes ONLY STALE_OSS (0x11 + mcu0), preserves STOCK rollback (belt-x),
            #    and stamps the bundle hash so a second --auto run is a guaranteed no-op!
            log_path.unlink(missing_ok=True)
            ex = subprocess.run(
                ["sh", str(SCRIPT), "--auto"], env=env, capture_output=True, text=True, check=True
            )
            calls = log_path.read_text(encoding="utf-8")
            self.assertIn("k2busd ctl set-baud 230400", calls)
            self.assertIn("s6-svc -d", calls)
            self.assertIn("s6-svc -u", calls)
            self.assertIn("flash-rfid", calls)
            self.assertIn("--target mcu0", calls)
            self.assertNotIn("--target noz0", calls)
            self.assertNotIn("flash-belt", calls, "STOCK rollback must NOT be overwritten by --auto!")
            self.assertNotIn("flash-022", calls)
            self.assertIn("2 target(s) flashed", ex.stderr)

            # 3. Second --auto run sees the manifest-hash stamp and exits 0 with ZERO bus/s6 calls!
            log_path.unlink(missing_ok=True)
            ex2 = subprocess.run(
                ["sh", str(SCRIPT), "--auto"], env=env, capture_output=True, text=True, check=True
            )
            self.assertFalse(log_path.exists(), "stamped --auto must make zero k2busd/s6 calls")
            self.assertIn("already completed/attempted", ex2.stderr)

    def test_auto_respects_opt_out_printing_plr_and_hot_heaters(self) -> None:
        # 1. Opt-out flag skips completely
        with tempfile.TemporaryDirectory() as td:
            fw, bin_dir, svc_dir, stamp_dir, log_path = self._make_fixture(Path(td))
            (stamp_dir / "no-auto-flash-fleet").write_text("1\n", encoding="utf-8")
            env = self._env(fw, bin_dir, svc_dir, stamp_dir)
            r = subprocess.run(["sh", str(SCRIPT), "--auto"], env=env, capture_output=True, text=True, check=True)
            self.assertIn("opted out", r.stderr)
            self.assertFalse(log_path.exists())

        # 2. Active print refuses --auto cleanly (exit 0, no flash, no stamp)
        with tempfile.TemporaryDirectory() as td:
            fw, bin_dir, svc_dir, stamp_dir, log_path = self._make_fixture(Path(td), print_state="printing")
            env = self._env(fw, bin_dir, svc_dir, stamp_dir)
            r = subprocess.run(["sh", str(SCRIPT), "--auto"], env=env, capture_output=True, text=True, check=True)
            self.assertIn("printing/paused", r.stderr)
            self.assertFalse(log_path.exists())

        # 3. Pending PLR job refuses --auto cleanly
        with tempfile.TemporaryDirectory() as td:
            fw, bin_dir, svc_dir, stamp_dir, log_path = self._make_fixture(Path(td), can_resume_plr=True)
            env = self._env(fw, bin_dir, svc_dir, stamp_dir)
            r = subprocess.run(["sh", str(SCRIPT), "--auto"], env=env, capture_output=True, text=True, check=True)
            self.assertIn("power-loss recovery", r.stderr)
            self.assertFalse(log_path.exists())

        # 4. Hot heater refuses --execute
        with tempfile.TemporaryDirectory() as td:
            fw, bin_dir, svc_dir, stamp_dir, _ = self._make_fixture(
                Path(td), extruder_temp=210.0, extruder_target=220.0
            )
            env = self._env(fw, bin_dir, svc_dir, stamp_dir)
            r = subprocess.run(
                ["sh", str(SCRIPT), "--execute", "--only", "rfid"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("refusing fleet flash", r.stderr)


if __name__ == "__main__":
    unittest.main()
