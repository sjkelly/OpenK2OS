#!/usr/bin/env python3
"""Declarative Nix deployer for K2-OpenKlipper onto a Creality K2 / K2 Plus.

Stages a pre-built Nix bundle to /mnt/UDISK/okl-nix-stage via rsync and invokes
install.sh --from-dir offline with zero GitHub downloads and optional reversible
de-Creality overlay hardening.

Use --dry-run to run read-only pre-flight checks and preview rsync/install steps
without modifying the printer.
"""

import argparse
import os
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

SSH_KEY_RE = re.compile(
    r"^\s*(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521)|"
    r"sk-(?:ssh-ed25519|ecdsa-sha2-nistp256)@openssh\.com)\s+[A-Za-z0-9+/=]+"
)


def validate_ssh_pubkey_file(path: Path) -> None:
    if not path.is_file():
        sys.exit(f"ERROR: --ssh-pubkey file not found: {path}")
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = line.strip()
        if s and not s.startswith("#") and SSH_KEY_RE.match(s):
            return
    sys.exit(f"ERROR: --ssh-pubkey file contains no valid SSH public key: {path}")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import importlib.util

_spec = importlib.util.spec_from_file_location(
    "check_printer", Path(__file__).resolve().parent / "check-printer.py"
)
check_printer = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check_printer)

REMOTE_STAGE = "/mnt/UDISK/okl-nix-stage"
REMOTE_BUILD = "/mnt/UDISK/k2-mainline-20260729-v62"


def make_ssh_env() -> dict[str, str]:
    env = dict(os.environ)
    if env.get("K2_PASSWORD"):
        env["SSHPASS"] = env["K2_PASSWORD"]
    return env


def rsync_rsh(port: int) -> str:
    base = f"ssh -p {port} -o ControlMaster=no -o ControlPath=none -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new"
    if os.environ.get("K2_PASSWORD"):
        if not shutil.which("sshpass"):
            sys.exit("ERROR: K2_PASSWORD is set but sshpass is not installed")
        return f"sshpass -e {base}"
    return base


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bundle", default=os.environ.get("OKL_BUNDLE_DIR", ""),
                    help="Path to assembled Nix bundle directory")
    ap.add_argument("--host", default="192.168.1.146", help="Printer IP/hostname")
    ap.add_argument("--user", default="root", help="SSH user (default: root)")
    ap.add_argument("--port", type=int, default=22, help="SSH port (default: 22)")
    ap.add_argument("--extruder", choices=("stock", "dxc2"), default="stock")
    ap.add_argument("--cfs", choices=("no", "yes", "auto"), default="no")
    ap.add_argument("--overrides", default="", help="Optional custom printer-overrides.cfg template")
    ap.add_argument("--ssh-pubkey", default="",
                    help="Optional SSH public key file to install into /etc/dropbear/authorized_keys")
    ap.add_argument("--disable-ssh-password", action="store_true",
                    help="Disable Dropbear SSH password auth (requires --ssh-pubkey or existing remote authorized_keys)")
    ap.add_argument("--no-harden", action="store_true", help="Skip OKL_HARDEN=1 de-Creality hardening")
    ap.add_argument("--enable-updaters", action="store_true", help="Keep upstream self-updaters enabled")
    ap.add_argument("--update", action="store_true", help="Force --update mode")
    ap.add_argument("--force", action="store_true",
                    help="Override non-fatal pre-flight guards (old firmware / stale overlay)")
    ap.add_argument("--dry-run", action="store_true",
                    help="Strictly read-only preview: check printer + rsync --dry-run, change nothing")
    args = ap.parse_args()

    bundle = Path(args.bundle).resolve() if args.bundle else None
    if not bundle or not (bundle / "klippy" / "klippy.py").is_file():
        sys.exit(f"ERROR: invalid --bundle directory: {bundle}")

    overrides_path = None
    if args.overrides:
        overrides_path = Path(args.overrides).resolve()
        if not overrides_path.is_file():
            sys.exit(f"ERROR: --overrides file not found: {overrides_path}")

    ssh_pubkey_path = None
    if args.ssh_pubkey:
        ssh_pubkey_path = Path(args.ssh_pubkey).resolve()
        validate_ssh_pubkey_file(ssh_pubkey_path)

    if (ssh_pubkey_path or args.disable_ssh_password) and args.no_harden:
        sys.exit("ERROR: --ssh-pubkey / --disable-ssh-password cannot be combined with --no-harden")

    # 1. Read-only pre-flight audit
    info = check_printer.query_printer(args.host, args.user, args.port)
    check_printer.print_report(info, args.host)

    # Hard blockers (always enforced)
    if info["print_state"] in ("printing", "paused"):
        sys.exit(f"ABORT: printer is currently {info['print_state']}. Wait until idle.")
    if info["udisk_free_mb"] < 200:
        sys.exit(f"ABORT: insufficient free space on /mnt/UDISK ({info['udisk_free_mb']} MiB < 200 MiB).")
    if args.disable_ssh_password and not ssh_pubkey_path and info.get("ssh_authorized_keys", 0) < 1:
        sys.exit(
            "ABORT: --disable-ssh-password requested, but neither --ssh-pubkey nor "
            "an existing valid /etc/dropbear/authorized_keys on the printer is present."
        )

    # Soft blockers (enforced unless --force or --dry-run)
    soft_issues = []
    if info["firmware"] not in ("1.1.7.0", "1.1.8.0"):
        soft_issues.append(f"Stock firmware is {info['firmware']} (flash 1.1.8.0 via USB first)")
    if info["has_entware_or_k2imp"]:
        soft_issues.append("Stale Entware / k2-improvements files detected in /overlay/upper")
    if soft_issues and not args.force:
        print("\n=== Pre-Flight Guard Triggered ===")
        for s in soft_issues:
            print(f"  - {s}")
        if not args.dry_run:
            sys.exit("ABORT: resolve the above items first (or pass --force to override).")
        print("  (Continuing preview because --dry-run is active; live deploy would abort without --force.)")

    # Determine install vs update mode
    is_update = args.update or (info["okl_installed"] != "none")
    env_vars = {
        "OKL_EXTRUDER": args.extruder,
        "OKL_CFS": args.cfs,
        "OKL_DISABLE_UPDATERS": "0" if args.enable_updaters else "1",
        "OKL_HARDEN": "0" if args.no_harden else "1",
    }
    if overrides_path:
        env_vars["OKL_OVERRIDES_FILE"] = f"{REMOTE_STAGE}/user-overrides.cfg"
    if ssh_pubkey_path:
        env_vars["OKL_SSH_AUTHORIZED_KEYS"] = f"{REMOTE_STAGE}/authorized_keys"
    if args.disable_ssh_password:
        env_vars["OKL_DISABLE_SSH_PASSWORD"] = "1"

    env_str = " ".join(f"{k}={shlex.quote(v)}" for k, v in env_vars.items())
    mode_flag = "--update " if is_update else ""
    remote_install_cmd = (
        f"{env_str} sh {REMOTE_STAGE}/install.sh {mode_flag}--from-dir {REMOTE_STAGE}"
    )

    # 2. Stage bundle via rsync (or preview with --dry-run).
    # Use --checksum because /nix/store files share epoch mtime (1970-01-01); without it,
    # same-size edits (e.g. page-aligned stripped ELFs or fixed-width config tweaks) would be skipped.
    rsync_cmd = [
        "rsync",
        "-azc",
        "--delete",
        "--stats",
        "-e", rsync_rsh(args.port),
    ]
    if args.dry_run:
        rsync_cmd.append("--dry-run")
    rsync_cmd.extend([
        f"{bundle}/",
        f"{args.user}@{args.host}:{REMOTE_STAGE}/",
    ])

    print(f"\n=== {'[DRY-RUN] ' if args.dry_run else ''}Staging Bundle ({bundle}) -> {args.host}:{REMOTE_STAGE} ===")
    env = make_ssh_env()
    res = subprocess.run(rsync_cmd, env=env)
    if res.returncode != 0:
        sys.exit(f"ERROR: rsync failed with exit code {res.returncode}")

    if args.dry_run:
        print("\n=== [DRY-RUN] Planned Remote Commands (NOT executed) ===")
        if overrides_path:
            print(f"  rsync {overrides_path} {args.user}@{args.host}:{REMOTE_STAGE}/user-overrides.cfg")
        if ssh_pubkey_path:
            print(f"  rsync {ssh_pubkey_path} {args.user}@{args.host}:{REMOTE_STAGE}/authorized_keys")
        print(f"  {remote_install_cmd}")
        if not args.no_harden:
            audit_prefix = "OKL_DISABLE_SSH_PASSWORD=1 " if args.disable_ssh_password else ""
            print(f"  {audit_prefix}sh {REMOTE_BUILD}/system/harden-open.sh audit")
        print("\nDRY-RUN COMPLETE: zero changes were made to the printer.")
        return 0

    # Upload custom overrides template if provided (use rsync rather than scp
    # because OpenWrt Dropbear does not ship sftp-server).
    if overrides_path:
        ov_cmd = [
            "rsync",
            "-az",
            "-e", rsync_rsh(args.port),
            str(overrides_path),
            f"{args.user}@{args.host}:{REMOTE_STAGE}/user-overrides.cfg",
        ]
        subprocess.run(ov_cmd, env=env, check=True)

    if ssh_pubkey_path:
        pk_cmd = [
            "rsync",
            "-az",
            "-e", rsync_rsh(args.port),
            str(ssh_pubkey_path),
            f"{args.user}@{args.host}:{REMOTE_STAGE}/authorized_keys",
        ]
        subprocess.run(pk_cmd, env=env, check=True)

    # 3. Execute offline staged install.sh
    print(f"\n=== Running Offline Install on {args.host} ===")
    ssh_cmd = check_printer.ssh_base_cmd(args.host, args.user, args.port) + [remote_install_cmd]
    subprocess.run(ssh_cmd, env=env, check=True)

    # 4. Post-deploy hardening audit
    if not args.no_harden:
        print(f"\n=== Verifying De-Creality Hardening on {args.host} ===")
        audit_prefix = "OKL_DISABLE_SSH_PASSWORD=1 " if args.disable_ssh_password else ""
        audit_env = dict(env)
        if args.disable_ssh_password:
            # Password auth was just turned off; verify key-based SSH works!
            audit_env.pop("K2_PASSWORD", None)
            audit_env.pop("SSHPASS", None)
            audit_base = [
                "ssh",
                "-p", str(args.port),
                "-o", "ControlMaster=no",
                "-o", "ControlPath=none",
                "-o", "ConnectTimeout=8",
                "-o", "StrictHostKeyChecking=accept-new",
                f"{args.user}@{args.host}",
            ]
        else:
            audit_base = check_printer.ssh_base_cmd(args.host, args.user, args.port)
        audit_cmd = audit_base + [
            f"{audit_prefix}sh {REMOTE_BUILD}/system/harden-open.sh audit"
        ]
        subprocess.run(audit_cmd, env=audit_env, check=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
