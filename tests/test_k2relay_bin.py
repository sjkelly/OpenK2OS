"""Tests for the native k2relay binary and host/k2/start.sh launcher logic."""

import os
import pty
import select
import signal
import stat
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
START_SH = REPO_ROOT / "host" / "k2" / "start.sh"


def find_host_k2relay_bin() -> str | None:
    """Resolve a host-runnable k2relay binary (preferring K2RELAY_BIN)."""
    env_bin = os.environ.get("K2RELAY_BIN")
    if env_bin and os.access(env_bin, os.X_OK):
        return env_bin
    for rel in (
        "target/release/k2relay",
        "target/debug/k2relay",
        "k2relay/target/release/k2relay",
        "k2relay/target/debug/k2relay",
    ):
        cand = REPO_ROOT / rel
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    return None


def read_exact(fd: int, n: int, timeout: float = 2.0) -> bytes:
    buf = bytearray()
    deadline = time.monotonic() + timeout
    while len(buf) < n:
        left = deadline - time.monotonic()
        if left <= 0:
            break
        r, _, _ = select.select([fd], [], [], min(left, 0.1))
        if not r:
            continue
        chunk = os.read(fd, n - len(buf))
        if not chunk:
            break
        buf.extend(chunk)
    return bytes(buf)


class StartScriptTests(unittest.TestCase):
    def test_start_sh_syntax_valid(self):
        res = subprocess.run(["sh", "-n", str(START_SH)], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, res.stderr)

    def test_start_sh_prefers_k2relay_with_relay_py_fallback(self):
        text = START_SH.read_text(encoding="utf-8")
        self.assertIn('if [ -x "$HL/k2relay" ]', text)
        self.assertIn('RELAY_CMD="$HL/k2relay"', text)
        self.assertIn('RELAY_CMD="python3 -u $HL/relay.py"', text)

        # Extract and execute the exact selection block against temporary dirs.
        lines = text.splitlines()
        start_idx = next(i for i, l in enumerate(lines) if 'if [ -x "$HL/k2relay" ]' in l)
        end_idx = next(i for i in range(start_idx, len(lines)) if lines[i].strip() == "fi")
        snippet = "\n".join(lines[start_idx : end_idx + 1])

        with tempfile.TemporaryDirectory() as tmp:
            # 1. No k2relay binary -> falls back to python3 -u $HL/relay.py
            res = subprocess.run(
                ["sh", "-c", f'HL="{tmp}"\n{snippet}\nprintf "%s" "$RELAY_CMD"'],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(res.stdout, f"python3 -u {tmp}/relay.py")

            # 2. Non-executable k2relay file -> still falls back to relay.py
            fake_bin = Path(tmp) / "k2relay"
            fake_bin.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            fake_bin.chmod(0o644)
            res = subprocess.run(
                ["sh", "-c", f'HL="{tmp}"\n{snippet}\nprintf "%s" "$RELAY_CMD"'],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(res.stdout, f"python3 -u {tmp}/relay.py")

            # 3. Executable k2relay binary -> prefers $HL/k2relay
            fake_bin.chmod(fake_bin.stat().st_mode | stat.S_IXUSR)
            res = subprocess.run(
                ["sh", "-c", f'HL="{tmp}"\n{snippet}\nprintf "%s" "$RELAY_CMD"'],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(res.stdout, f"{tmp}/k2relay")


class K2RelayBinaryTests(unittest.TestCase):
    def setUp(self):
        self.bin = find_host_k2relay_bin()
        if not self.bin:
            self.skipTest("K2RELAY_BIN not set and no host k2relay binary built")

    def test_help_version_and_bad_args(self):
        r_help = subprocess.run([self.bin, "--help"], capture_output=True, text=True)
        self.assertEqual(r_help.returncode, 0)
        self.assertIn("--pair", r_help.stdout)
        self.assertIn("--baud", r_help.stdout)

        r_ver = subprocess.run([self.bin, "--version"], capture_output=True, text=True)
        self.assertEqual(r_ver.returncode, 0)
        self.assertIn("k2relay", r_ver.stdout)

        r_bad = subprocess.run([self.bin, "--baud", "999"], capture_output=True, text=True)
        self.assertEqual(r_bad.returncode, 2)
        self.assertIn("unsupported --baud", r_bad.stderr)

    def test_pty_end_to_end_drain_forward_stats_and_sigterm(self):
        fds = []
        try:
            g0_m, g0_s = pty.openpty()
            u0_m, u0_s = pty.openpty()
            g1_m, g1_s = pty.openpty()
            u1_m, u1_s = pty.openpty()
            fds.extend([g0_m, g0_s, u0_m, u0_s, g1_m, g1_s, u1_m, u1_s])
        except OSError as exc:
            for fd in fds:
                os.close(fd)
            self.skipTest(f"PTY unavailable in this environment: {exc}")

        proc = None
        try:
            g0_path = os.ttyname(g0_s)
            u0_path = os.ttyname(u0_s)
            g1_path = os.ttyname(g1_s)
            u1_path = os.ttyname(u1_s)

            # Put master ends into raw non-echoing mode so our test side doesn't
            # transform control bytes before they reach the relay.
            import tty
            for mfd in (g0_m, u0_m, g1_m, u1_m):
                tty.setraw(mfd)

            # Pre-queue stale bytes on pair 0 before k2relay starts; startup drain
            # must discard them so the MCU never receives stale host bytes.
            os.write(g0_m, b"STALE-BEFORE-START")

            proc = subprocess.Popen(
                [
                    self.bin,
                    "--pair", f"{g0_path}:{u0_path}",
                    "--pair", f"{g1_path}:{u1_path}",
                    "--baud", "230400",
                    "--drain-ms", "80",
                    "--stats-interval", "1",
                    "--write-timeout-ms", "150",
                    "--reopen-ms", "100",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )

            # Wait until k2relay logs "relay up:" (meaning ports are open & drained).
            stderr_chunks = bytearray()
            ready_deadline = time.monotonic() + 3.0
            os.set_blocking(proc.stderr.fileno(), False)
            while b"relay up:" not in stderr_chunks and time.monotonic() < ready_deadline:
                r, _, _ = select.select([proc.stderr], [], [], 0.1)
                if r:
                    data = proc.stderr.read()
                    if data:
                        stderr_chunks.extend(data)
            self.assertIn(b"relay up:", stderr_chunks, stderr_chunks.decode("utf-8", "replace"))
            self.assertIn(b"discarded stale bytes", stderr_chunks)

            # Confirm stale bytes were NOT forwarded to u0_m.
            r, _, _ = select.select([u0_m], [], [], 0.05)
            self.assertEqual(r, [], "stale bytes leaked across link 0")

            # Raw binary forwarding on both pairs (including Ctrl-C, NUL, CR, LF, 0xFF).
            p0_tx = b"\x00\x03\x0a\x0d\x11\x13hello-mcu0\xff"
            os.write(g0_m, p0_tx)
            self.assertEqual(read_exact(u0_m, len(p0_tx)), p0_tx)

            p0_rx = b"mcu0-reply\x00\xfe"
            os.write(u0_m, p0_rx)
            self.assertEqual(read_exact(g0_m, len(p0_rx)), p0_rx)

            p1_tx = b"pair1-host-to-nozzle"
            os.write(g1_m, p1_tx)
            self.assertEqual(read_exact(u1_m, len(p1_tx)), p1_tx)

            # Wait briefly for a 1s periodic stats report.
            stats_deadline = time.monotonic() + 2.0
            g0_base = os.path.basename(g0_path).encode()
            while (g0_base + b"=") not in stderr_chunks and time.monotonic() < stats_deadline:
                r, _, _ = select.select([proc.stderr], [], [], 0.1)
                if r:
                    data = proc.stderr.read()
                    if data:
                        stderr_chunks.extend(data)

            # Clean SIGTERM exit.
            proc.send_signal(signal.SIGTERM)
            ret = proc.wait(timeout=2.0)
            self.assertEqual(ret, 0, f"expected clean SIGTERM exit 0, got {ret}")

            rest = proc.stderr.read()
            if rest:
                stderr_chunks.extend(rest)
            stderr_text = stderr_chunks.decode("utf-8", "replace")
            self.assertIn(f"{g0_path}: USB up", stderr_text)
            self.assertIn(f"{os.path.basename(g0_path)}={len(p0_tx)}", stderr_text)
            self.assertIn("k2relay: shutting down", stderr_text)
        finally:
            if proc is not None and proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2.0)
            if proc is not None:
                proc.stdout.close()
                proc.stderr.close()
            for fd in fds:
                try:
                    os.close(fd)
                except OSError:
                    pass


if __name__ == "__main__":
    unittest.main()
