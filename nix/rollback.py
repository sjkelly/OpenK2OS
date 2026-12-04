#!/usr/bin/env python3
"""Safe rollback wrapper invoking uninstall.sh on a K2 / K2 Plus over SSH."""

import argparse
import importlib.util
import os
import shlex
import subprocess
import sys
from pathlib import Path

_spec = importlib.util.spec_from_file_location(
    "check_printer", Path(__file__).resolve().parent / "check-printer.py"
)
check_printer = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check_printer)

REMOTE_BUILD = "/mnt/UDISK/k2-mainline-20260729-v62"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="192.168.1.146", help="Printer IP/hostname")
    ap.add_argument("--user", default="root", help="SSH user (default: root)")
    ap.add_argument("--port", type=int, default=22, help="SSH port (default: 22)")
    ap.add_argument("--backup", default="", help="Specific backup directory to restore")
    ap.add_argument("--purge", action="store_true", help="Also delete open-stack files and settings")
    ap.add_argument("--dry-run", action="store_true", help="Check printer idle and show rollback command only")
    args = ap.parse_args()

    info = check_printer.query_printer(args.host, args.user, args.port)
    check_printer.print_report(info, args.host)

    if info["print_state"] in ("printing", "paused"):
        sys.exit(f"ABORT: printer is currently {info['print_state']}. Wait until idle.")

    parts = ["sh", f"{REMOTE_BUILD}/uninstall.sh"]
    if args.purge:
        parts.append("--purge")
    if args.backup:
        parts.append(args.backup)
    remote_cmd = " ".join(shlex.quote(p) for p in parts)

    if args.dry_run:
        print(f"\n[DRY-RUN] Would run on {args.host}: {remote_cmd}")
        return 0

    env = dict(os.environ)
    if env.get("K2_PASSWORD"):
        env["SSHPASS"] = env["K2_PASSWORD"]
    ssh_cmd = check_printer.ssh_base_cmd(args.host, args.user, args.port) + [remote_cmd]
    subprocess.run(ssh_cmd, env=env, check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
