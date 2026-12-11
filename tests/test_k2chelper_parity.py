#!/usr/bin/env python3
"""Differential CFFI parity, wire-protocol, multi-MCU trdispatch, and step-gen
throughput benchmark suite for Klipper's `c_helper.so` / pure-Rust `k2chelper`.

Works seamlessly across:
  1. Repository checkout (`nix develop -c pytest tests/test_k2chelper_parity.py -v`
     or `nix develop -c python3 -m unittest tests/test_k2chelper_parity.py -v`),
     assembling patched `klippy/` via `tools/assemble.py` into a tempdir.
  2. Pre-assembled `nix flake check` `unit-tests` derivation (`ROOT / "klippy"`).
  3. Live Allwinner T113-i ARMv7 Cortex-A7 `CPU1` (`python3 tests/test_k2chelper_parity.py --bench`)
     where no C compiler is installed on the SquashFS rootfs.

When both a host C compiler (`gcc`/`cc`/`zig cc`) and the active `chelper.get_ffi()`
library are available, compiles a clean reference C `c_helper.so` from the
patched Klipper C sources in parallel into a temporary directory and asserts
100% bit-for-bit / byte-for-byte parity between the active library and reference C.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import gc
import importlib
import math
import os
import pathlib
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from dataclasses import dataclass

import cffi

ROOT = pathlib.Path(__file__).resolve().parents[1]

# From nix/verify-c-helper.py
REQUIRED_SYMBOLS = (
    "stepcompress_fill",
    "stepcompress_extract_old",
    "steppersyncmgr_alloc",
    "itersolve_set_position",
    "trapq_alloc",
    "trapq_append_segs",
    "trapq_extract_old",
    "serialqueue_alloc",
    "trdispatch_alloc",
    "extruder_stepper_alloc",
    "input_shaper_alloc",
    "corexy_stepper_alloc",
    "pollreactor_alloc",
    "msgblock_check",
)

EXTRA_INTERNAL_CDEFS = """
    struct pollreactor *pollreactor_alloc(int num_fds, int num_timers
        , void *callback_data);
    void pollreactor_free(struct pollreactor *pr);
    void pollreactor_do_exit(struct pollreactor *pr);
    int pollreactor_is_exit(struct pollreactor *pr);
    int msgblock_check(uint8_t *need_sync, uint8_t *buf, int buf_len);
"""

# Klipper wire protocol constants (msgblock.h)
MESSAGE_MIN = 5
MESSAGE_MAX = 64
MESSAGE_HEADER_SIZE = 2
MESSAGE_TRAILER_SIZE = 3
MESSAGE_POS_LEN = 0
MESSAGE_POS_SEQ = 1
MESSAGE_TRAILER_CRC = 3
MESSAGE_TRAILER_SYNC = 1
MESSAGE_SEQ_MASK = 0x0F
MESSAGE_DEST = 0x10
MESSAGE_SYNC = 0x7E

# Synthetic MCU tags for stepcompress / trdispatch tests
TAG_QUEUE_STEP = 21
TAG_SET_NEXT_STEP_DIR = 22
TAG_RESET_STEP_CLOCK = 23
TAG_TRSYNC_SET_TIMEOUT = 42
TAG_TRSYNC_TRIGGER = 43
TAG_TRSYNC_STATE = 143
TAG_PING_CMD = 55
TAG_PONG_RESP = 155

MCU_FREQ = 72_000_000.0
CLOCK_DIFF_MAX = 3 << 28  # 805,306,368 ticks (~11.18481s @ 72 MHz)
SDS_FILTER_TIME = 0.000750

_SESSION_TMPDIR: tempfile.TemporaryDirectory[str] | None = None
_KLIPPY_DIR: pathlib.Path | None = None
_BUNDLES_CACHE: tuple["ChelperBundle", "ChelperBundle | None"] | None = None


@dataclass
class ChelperBundle:
    label: str
    ffi: cffi.FFI
    lib: object
    so_path: pathlib.Path | None
    log_cb: object


def _get_session_tmpdir() -> pathlib.Path:
    global _SESSION_TMPDIR
    if _SESSION_TMPDIR is None:
        _SESSION_TMPDIR = tempfile.TemporaryDirectory(prefix="k2chelper-parity-")
    return pathlib.Path(_SESSION_TMPDIR.name)


def _ensure_assembled_klippy() -> pathlib.Path:
    """Return path to patched `klippy/` tree."""
    global _KLIPPY_DIR
    if _KLIPPY_DIR is not None:
        return _KLIPPY_DIR

    direct = ROOT / "klippy"
    if not (direct / "klippy.py").is_file() and pathlib.Path("/opt/k2-openklipper/klippy/klippy.py").is_file():
        direct = pathlib.Path("/opt/k2-openklipper/klippy")
    if (direct / "klippy.py").is_file() and (direct / "chelper" / "__init__.py").is_file():
        _KLIPPY_DIR = direct
    else:
        out_dir = _get_session_tmpdir() / "tree"
        subprocess.run(
            [
                sys.executable,
                str(ROOT / "tools" / "assemble.py"),
                "--source-root",
                str(ROOT),
                "--out",
                str(out_dir),
                "--skip-k2plus-regen",
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        _KLIPPY_DIR = out_dir / "klippy"

    if str(_KLIPPY_DIR) not in sys.path:
        sys.path.insert(0, str(_KLIPPY_DIR))
    return _KLIPPY_DIR


def _is_dlopenable(path: pathlib.Path) -> bool:
    if not path.is_file():
        return False
    try:
        cffi.FFI().dlopen(str(path))
        return True
    except Exception:
        return False


def _stamp_c_helper_mtime(c_helper_dst: pathlib.Path) -> None:
    chelper_dir = c_helper_dst.parent
    newest = 0.0
    for p in chelper_dir.iterdir():
        if p.name.endswith((".c", ".h")) or p.name == "__init__.py":
            newest = max(newest, p.stat().st_mtime)
    stamp = max(newest + 10.0, c_helper_dst.stat().st_mtime)
    os.utime(c_helper_dst, (stamp, stamp))


def _compile_reference_c_helper(chelper_mod, klippy_dir: pathlib.Path) -> pathlib.Path | None:
    """Compile upstream+patched Klipper C chelper/*.c in parallel into tmpdir."""
    c_dir = klippy_dir / "chelper"
    src_files = [c_dir / name for name in chelper_mod.SOURCE_FILES]
    if not all(p.is_file() for p in src_files):
        return None

    tmp_dir = _get_session_tmpdir() / "ref_build"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    out_so = tmp_dir / "ref_c_helper.so"
    if out_so.is_file():
        return out_so

    cc = shutil.which("gcc") or shutil.which("cc")
    if cc:
        extra_flags: list[str] = []
        probe = subprocess.run(
            [cc, "-mfpmath=sse", "-msse2", "-S", "-o", os.devnull, "-xc", os.devnull],
            capture_output=True,
        )
        if probe.returncode == 0:
            extra_flags = ["-mfpmath=sse", "-msse2"]

        def _compile_one(src: pathlib.Path) -> str:
            obj = tmp_dir / f"{src.stem}.o"
            subprocess.run(
                [cc, "-O2", "-fPIC", *extra_flags, "-I", str(c_dir), "-c", str(src), "-o", str(obj)],
                check=True,
                capture_output=True,
                text=True,
            )
            return str(obj)

        max_workers = min(len(src_files), max(1, os.cpu_count() or 4))
        with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as pool:
            objs = list(pool.map(_compile_one, src_files))

        subprocess.run(
            [cc, "-shared", "-o", str(out_so), *objs, "-lm", "-lpthread"],
            check=True,
            capture_output=True,
            text=True,
        )
        return out_so

    zig = shutil.which("zig")
    if zig:
        env = os.environ.copy()
        env["ZIG_GLOBAL_CACHE_DIR"] = str(tmp_dir / "zig-global")
        env["ZIG_LOCAL_CACHE_DIR"] = str(tmp_dir / "zig-local")
        subprocess.run(
            [
                zig,
                "cc",
                "-O2",
                "-shared",
                "-fPIC",
                "-Wno-unknown-attributes",
                "-I",
                str(c_dir),
                *[str(s) for s in src_files],
                "-o",
                str(out_so),
                "-lm",
                "-lpthread",
            ],
            env=env,
            check=True,
            capture_output=True,
            text=True,
        )
        return out_so

    return None


def _find_candidate_k2chelper_so() -> pathlib.Path | None:
    env_path = os.environ.get("K2CHELPER_LIB")
    candidates = []
    if env_path:
        candidates.append(pathlib.Path(env_path))
    candidates.extend(
        [
            ROOT / "k2chelper" / "libk2chelper.so",
            ROOT / "target" / "release" / "libk2chelper.so",
            ROOT / "target" / "debug" / "libk2chelper.so",
        ]
    )
    for cand in candidates:
        if _is_dlopenable(cand):
            return cand.resolve()
    return None


def _resolve_loaded_so_path(ffi: cffi.FFI, lib) -> pathlib.Path | None:
    """Resolve the exact filesystem path of the dlopen'd .so backing `lib.trapq_alloc`."""
    try:
        fn_addr = int(ffi.cast("uintptr_t", lib.trapq_alloc))
        maps_txt = pathlib.Path("/proc/self/maps").read_text(encoding="utf-8", errors="replace")
        for line in maps_txt.splitlines():
            parts = line.split(None, 5)
            if len(parts) < 6:
                continue
            lo_s, hi_s = parts[0].split("-", 1)
            if int(lo_s, 16) <= fn_addr < int(hi_s, 16):
                mapped = pathlib.Path(parts[5].strip())
                if mapped.is_file():
                    return mapped
    except Exception:
        pass
    return None


def get_chelper_bundles() -> tuple[ChelperBundle, ChelperBundle | None]:
    """Load `(active_bundle, ref_c_bundle)` via isolated `cffi` handles."""
    global _BUNDLES_CACHE
    if _BUNDLES_CACHE is not None:
        return _BUNDLES_CACHE

    klippy_dir = _ensure_assembled_klippy()
    chelper_mod = importlib.import_module("chelper")

    env_ref = os.environ.get("K2CHELPER_REF_LIB")
    if env_ref and _is_dlopenable(pathlib.Path(env_ref)):
        ref_so: pathlib.Path | None = pathlib.Path(env_ref).resolve()
    else:
        ref_so = _compile_reference_c_helper(chelper_mod, klippy_dir)

    chelper_dir = klippy_dir / "chelper"
    default_so = chelper_dir / "c_helper.so"
    init_src = (chelper_dir / "__init__.py").read_text(encoding="utf-8", errors="replace")
    k2_cand = _find_candidate_k2chelper_so()
    explicit_k2 = os.environ.get("K2CHELPER_LIB")

    if not default_so.is_file() and os.access(chelper_dir, os.W_OK):
        if k2_cand is not None and "k2chelper" not in init_src.lower():
            shutil.copy2(k2_cand, default_so)
            default_so.chmod(0o755)
            _stamp_c_helper_mtime(default_so)
        elif ref_so is not None and k2_cand is None and "k2chelper" not in init_src.lower():
            # Avoid redundant 4s serial GCC -flto -fwhole-program inside chelper.get_ffi()
            # when testing a pure-C tree, while keeping distinct .so files/inodes.
            shutil.copy2(ref_so, default_so)
            default_so.chmod(0o755)
            _stamp_c_helper_mtime(default_so)

    if explicit_k2 and k2_cand is not None and (not default_so.is_file() or default_so.resolve() != k2_cand):
        active_ffi = cffi.FFI()
        for d in chelper_mod.defs_all:
            active_ffi.cdef(d)
        active_lib = active_ffi.dlopen(str(k2_cand))
        active_cb = active_ffi.callback("void func(const char *)", lambda _msg: None)
        active_lib.set_python_logging_callback(active_cb)
        active_so: pathlib.Path | None = k2_cand
    else:
        active_ffi, active_lib = chelper_mod.get_ffi()
        active_cb = chelper_mod.pyhelper_logging_callback
        active_so = _resolve_loaded_so_path(active_ffi, active_lib)
        if active_so is None:
            if k2_cand is not None and explicit_k2:
                active_so = k2_cand
            elif default_so.is_file():
                active_so = default_so
            elif k2_cand is not None:
                active_so = k2_cand

    active_bundle = ChelperBundle(
        label="active",
        ffi=active_ffi,
        lib=active_lib,
        so_path=active_so,
        log_cb=active_cb,
    )

    ref_bundle: ChelperBundle | None = None
    if ref_so is not None:
        ref_ffi = cffi.FFI()
        for d in chelper_mod.defs_all:
            ref_ffi.cdef(d)
        ref_lib = ref_ffi.dlopen(str(ref_so))
        ref_cb = ref_ffi.callback("void func(const char *)", lambda _msg: None)
        ref_lib.set_python_logging_callback(ref_cb)
        ref_bundle = ChelperBundle(
            label="ref_c",
            ffi=ref_ffi,
            lib=ref_lib,
            so_path=ref_so,
            log_cb=ref_cb,
        )

    _BUNDLES_CACHE = (active_bundle, ref_bundle)
    return _BUNDLES_CACHE


# ---------------------------------------------------------------------------
# Klipper Wire Framing (CRC16-CCITT + Signed/Unsigned VLQ + 0x7e Sync)
# ---------------------------------------------------------------------------


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    crc = 0xFFFF
    for b in data:
        b ^= crc & 0xFF
        b ^= (b << 4) & 0xFF
        crc = (((b << 8) | (crc >> 8)) ^ (b >> 4) ^ (b << 3)) & 0xFFFF
    return crc


def vlq_encode_int(v: int) -> bytes:
    # Match msgblock.c encode_int() on uint32_t / int32_t two's complement
    u = v & 0xFFFFFFFF
    sv = u - 0x100000000 if (u & 0x80000000) else u
    out = bytearray()
    if not (-(1 << 26) <= sv < (3 << 26)):
        out.append(((u >> 28) & 0x7F) | 0x80)
    if not (-(1 << 19) <= sv < (3 << 19)):
        out.append(((u >> 21) & 0x7F) | 0x80)
    if not (-(1 << 12) <= sv < (3 << 12)):
        out.append(((u >> 14) & 0x7F) | 0x80)
    if not (-(1 << 5) <= sv < (3 << 5)):
        out.append(((u >> 7) & 0x7F) | 0x80)
    out.append(u & 0x7F)
    return bytes(out)


def vlq_encode_u32s(vals: list[int] | tuple[int, ...]) -> bytes:
    return b"".join(vlq_encode_int(v) for v in vals)


def vlq_decode_one(buf: bytes | memoryview, pos: int) -> tuple[int, int]:
    c = buf[pos]
    pos += 1
    v = c & 0x7F
    if (c & 0x60) == 0x60:
        v |= -0x20
    while c & 0x80:
        c = buf[pos]
        pos += 1
        v = ((v << 7) | (c & 0x7F)) & 0xFFFFFFFF
        if v & 0x80000000:
            v -= 0x100000000
    return v & 0xFFFFFFFF, pos


def build_mcu_frame(seq: int, payload: bytes = b"") -> bytes:
    frame_len = MESSAGE_MIN + len(payload)
    assert MESSAGE_MIN <= frame_len <= MESSAGE_MAX
    hdr_and_body = bytes([frame_len, MESSAGE_DEST | (seq & MESSAGE_SEQ_MASK)]) + payload
    crc = crc16_ccitt(hdr_and_body)
    return hdr_and_body + bytes([(crc >> 8) & 0xFF, crc & 0xFF, MESSAGE_SYNC])


def parse_wire_frames(raw: bytes) -> list[tuple[int, bytes]]:
    """Validate and extract all `(seq_nibble, payload_bytes)` frames from raw wire stream."""
    frames: list[tuple[int, bytes]] = []
    pos = 0
    n = len(raw)
    while pos < n:
        if raw[pos] == MESSAGE_SYNC:
            pos += 1
            continue
        if pos + MESSAGE_MIN > n:
            raise AssertionError(f"Truncated frame tail at byte {pos}/{n}")
        flen = raw[pos + MESSAGE_POS_LEN]
        fseq = raw[pos + MESSAGE_POS_SEQ]
        if not (MESSAGE_MIN <= flen <= MESSAGE_MAX):
            raise AssertionError(f"Invalid frame length {flen} at offset {pos}")
        if (fseq & ~MESSAGE_SEQ_MASK) != MESSAGE_DEST:
            raise AssertionError(f"Invalid frame dest nibble 0x{fseq:02x} at offset {pos}")
        if pos + flen > n:
            raise AssertionError(f"Incomplete frame ({pos}+{flen} > {n})")
        if raw[pos + flen - MESSAGE_TRAILER_SYNC] != MESSAGE_SYNC:
            raise AssertionError(f"Missing 0x7e sync trailer at offset {pos + flen - 1}")
        want_crc = (raw[pos + flen - MESSAGE_TRAILER_CRC] << 8) | raw[
            pos + flen - MESSAGE_TRAILER_CRC + 1
        ]
        got_crc = crc16_ccitt(raw[pos : pos + flen - MESSAGE_TRAILER_SIZE])
        if got_crc != want_crc:
            raise AssertionError(f"CRC mismatch at offset {pos}: 0x{got_crc:04x} != 0x{want_crc:04x}")
        frames.append((fseq & MESSAGE_SEQ_MASK, raw[pos + MESSAGE_HEADER_SIZE : pos + flen - MESSAGE_TRAILER_SIZE]))
        pos += flen
    return frames


def decode_step_commands(payload: bytes) -> list[tuple]:
    """Decode packed VLQ commands from a debugfile/MCU frame payload."""
    cmds: list[tuple] = []
    pos = 0
    end = len(payload)
    while pos < end:
        tag, pos = vlq_decode_one(payload, pos)
        if tag == TAG_QUEUE_STEP:
            oid, pos = vlq_decode_one(payload, pos)
            interval, pos = vlq_decode_one(payload, pos)
            count, pos = vlq_decode_one(payload, pos)
            add_u32, pos = vlq_decode_one(payload, pos)
            add_i32 = add_u32 - 0x100000000 if (add_u32 & 0x80000000) else add_u32
            cmds.append(("queue_step", oid, interval, count, add_i32))
        elif tag == TAG_SET_NEXT_STEP_DIR:
            oid, pos = vlq_decode_one(payload, pos)
            sdir, pos = vlq_decode_one(payload, pos)
            cmds.append(("set_next_step_dir", oid, sdir))
        elif tag == TAG_RESET_STEP_CLOCK:
            oid, pos = vlq_decode_one(payload, pos)
            clock, pos = vlq_decode_one(payload, pos)
            cmds.append(("reset_step_clock", oid, clock))
        elif tag == TAG_TRSYNC_SET_TIMEOUT:
            oid, pos = vlq_decode_one(payload, pos)
            clock, pos = vlq_decode_one(payload, pos)
            cmds.append(("trsync_set_timeout", oid, clock))
        elif tag == TAG_TRSYNC_TRIGGER:
            oid, pos = vlq_decode_one(payload, pos)
            reason, pos = vlq_decode_one(payload, pos)
            cmds.append(("trsync_trigger", oid, reason))
        elif tag == TAG_PING_CMD:
            token, pos = vlq_decode_one(payload, pos)
            cmds.append(("ping", token))
        else:
            raise AssertionError(f"Unknown VLQ command tag {tag} in payload {payload.hex()}")
    return cmds


def _parse_sq_stats(bundle: ChelperBundle, sq) -> dict[str, str]:
    buf = bundle.ffi.new("char[512]")
    bundle.lib.serialqueue_get_stats(sq, buf, 512)
    txt = bundle.ffi.string(buf).decode("ascii")
    out: dict[str, str] = {}
    for tok in txt.split():
        k, v = tok.split("=", 1)
        out[k] = v
    return out


def _wait_sq_drained(bundle: ChelperBundle, sq, timeout_s: float = 2.0) -> None:
    """Wait until serialqueue background thread has flushed all upcoming & ready bytes."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = _parse_sq_stats(bundle, sq)
        if st.get("ready_bytes") == "0" and st.get("upcoming_bytes") == "0":
            return
        time.sleep(0.0001)
    raise AssertionError(f"serialqueue did not drain within {timeout_s}s: {_parse_sq_stats(bundle, sq)}")


def _extract_pull_moves(
    bundle: ChelperBundle, tq, start_time: float, end_time: float, max_items: int = 2048
) -> list[tuple[float, ...]]:
    arr = bundle.ffi.new("struct pull_move[]", max_items)
    cnt = bundle.lib.trapq_extract_old(tq, arr, max_items, start_time, end_time)
    return [
        (
            arr[i].print_time,
            arr[i].move_t,
            arr[i].start_v,
            arr[i].accel,
            arr[i].start_x,
            arr[i].start_y,
            arr[i].start_z,
            arr[i].x_r,
            arr[i].y_r,
            arr[i].z_r,
        )
        for i in range(cnt)
    ]


def _extract_history_steps(
    bundle: ChelperBundle, sc, start_clock: int, end_clock: int, max_items: int = 8192
) -> list[tuple[int, int, int, int, int, int]]:
    arr = bundle.ffi.new("struct pull_history_steps[]", max_items)
    cnt = bundle.lib.stepcompress_extract_old(sc, arr, max_items, start_clock, end_clock)
    return [
        (
            int(arr[i].first_clock),
            int(arr[i].last_clock),
            int(arr[i].start_position),
            int(arr[i].step_count),
            int(arr[i].interval),
            int(arr[i].add),
        )
        for i in range(cnt)
    ]


# ---------------------------------------------------------------------------
# 1. Symbol & CFFI ABI Audit + GC Lifecycle Tests
# ---------------------------------------------------------------------------


class TestChelperAbiAndLifecycle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.active, cls.ref = get_chelper_bundles()
        cls.chelper_mod = importlib.import_module("chelper")

    def test_all_defs_all_and_required_symbols_bind(self):
        # Parse every C function name declared in chelper.defs_all
        fn_pattern = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*\(")
        skip_tokens = {"func", "void"}  # callback signature tokens in set_python_logging_callback
        declared_fns: set[str] = set()
        for block in self.chelper_mod.defs_all:
            cleaned = re.sub(r"struct\s+[A-Za-z_][A-Za-z0-9_]*\s*\{[^}]*\}\s*;", "", block, flags=re.S)
            for line in cleaned.splitlines():
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                for m in fn_pattern.finditer(line):
                    name = m.group(1)
                    if name not in skip_tokens:
                        declared_fns.add(name)

        self.assertGreaterEqual(len(declared_fns), 72)
        for sym in sorted(declared_fns):
            fn = getattr(self.active.lib, sym, None)
            self.assertIsNotNone(fn, f"Missing CFFI symbol in active c_helper.so: {sym}")
            self.assertTrue(callable(fn), f"Symbol not callable: {sym}")

        # Verify REQUIRED_SYMBOLS from nix/verify-c-helper.py (including pollreactor_alloc & msgblock_check)
        self.assertIsNotNone(self.active.so_path)
        ext_ffi = cffi.FFI()
        for d in self.chelper_mod.defs_all:
            ext_ffi.cdef(d)
        ext_ffi.cdef(EXTRA_INTERNAL_CDEFS)
        ext_lib = ext_ffi.dlopen(str(self.active.so_path))
        for req_sym in REQUIRED_SYMBOLS:
            fn = getattr(ext_lib, req_sym, None)
            self.assertIsNotNone(fn, f"Missing REQUIRED_SYMBOL from nix/verify-c-helper.py: {req_sym}")
            self.assertTrue(callable(fn), f"REQUIRED_SYMBOL not callable: {req_sym}")

    def test_pyhelper_pollreactor_and_msgblock_check_contracts(self):
        ffi, lib = self.active.ffi, self.active.lib

        # get_monotonic() uses CLOCK_MONOTONIC_RAW and increases monotonically
        t1 = lib.get_monotonic()
        time.sleep(0.001)
        t2 = lib.get_monotonic()
        self.assertGreater(t1, 0.0)
        self.assertGreater(t2, t1)

        # set_thread_name() on a dedicated worker thread so main test runner comm is untouched
        thread_rc: list[int] = []

        def _worker():
            rc = lib.set_thread_name(b"k2_abi_worker\x00")
            thread_rc.append(rc)

        th = threading.Thread(target=_worker)
        th.start()
        th.join(timeout=2.0)
        self.assertEqual(thread_rc, [0])

        # set_python_logging_callback() captures errorf() and restores cleanly
        captured_logs: list[bytes] = []

        @ffi.callback("void(const char *)")
        def _temp_cb(msg):
            captured_logs.append(ffi.string(msg))

        lib.set_python_logging_callback(_temp_cb)
        try:
            # Triggering stepcompress check_line / serialqueue non-empty cq warning or pollreactor:
            # Calling serialqueue_free_commandqueue(NULL) is a safe no-op
            lib.serialqueue_free_commandqueue(ffi.NULL)
        finally:
            lib.set_python_logging_callback(self.active.log_cb)

        # Direct pollreactor_alloc / pollreactor_free & msgblock_check tests
        ext_ffi = cffi.FFI()
        ext_ffi.cdef(EXTRA_INTERNAL_CDEFS)
        ext_lib = ext_ffi.dlopen(str(self.active.so_path))

        pr = ext_lib.pollreactor_alloc(2, 2, ext_ffi.NULL)
        self.assertNotEqual(pr, ext_ffi.NULL)
        self.assertEqual(ext_lib.pollreactor_is_exit(pr), 0)
        ext_lib.pollreactor_do_exit(pr)
        self.assertEqual(ext_lib.pollreactor_is_exit(pr), 1)
        ext_lib.pollreactor_free(pr)

        need_sync = ext_ffi.new("uint8_t *", 0)
        valid_ack = build_mcu_frame(3, b"")
        buf = ext_ffi.from_buffer("uint8_t[]", bytearray(valid_ack))
        # Partial buffer (< 5 bytes) -> 0 (need more data)
        self.assertEqual(ext_lib.msgblock_check(need_sync, buf, 3), 0)
        # Full valid 5-byte ACK -> 5
        self.assertEqual(ext_lib.msgblock_check(need_sync, buf, len(valid_ack)), 5)
        self.assertEqual(need_sync[0], 0)

        # Bad bytes without sync -> negative full length and sets need_sync = 1
        bad_nosync = bytearray(b"\xff\x00\x01\x02\x03\x04")
        rb1 = ext_lib.msgblock_check(need_sync, ext_ffi.from_buffer("uint8_t[]", bad_nosync), len(bad_nosync))
        self.assertEqual(rb1, -len(bad_nosync))
        self.assertEqual(need_sync[0], 1)

        # Resync across garbage + 0x7e + valid frame
        resync_stream = bytearray(b"\xaa\xbb" + bytes([MESSAGE_SYNC]) + valid_ack)
        rb2 = ext_lib.msgblock_check(
            need_sync, ext_ffi.from_buffer("uint8_t[]", resync_stream), len(resync_stream)
        )
        self.assertEqual(rb2, -3)
        self.assertEqual(need_sync[0], 0)
        tail = bytearray(resync_stream[3:])
        self.assertEqual(ext_lib.msgblock_check(need_sync, ext_ffi.from_buffer("uint8_t[]", tail), len(tail)), 5)

    def test_batch_trapq_append_segs_cubic_scurve_and_prebuilt_guard(self):
        """Verify bulk trapq_append_segs (trapezoidal + 7-seg cubic S-curve), prebuilt chelper guard, and ToolHead max_jerk."""
        ffi, lib = self.active.ffi, self.active.lib

        # 1. Prebuilt c_helper.so guard: check_build_c_library() must return existing c_helper.so
        # without invoking GCC even if __init__.py has a newer mtime than c_helper.so!
        klippy_dir = _ensure_assembled_klippy()
        chelper_init = (klippy_dir / "chelper" / "__init__.py").read_text(encoding="utf-8")
        self.assertIn("KLIPPER_REBUILD_CHELPER", chelper_init)
        th_src = (klippy_dir / "toolhead.py").read_text(encoding="utf-8")
        self.assertIn("max_jerk", th_src)
        self.assertIn("move.is_drip = True", th_src)

        # 2. Bulk trapq_append_segs with a 7-segment constant-jerk cubic S-curve move
        # through ShapedCoreXY+ and ExtruderPA!
        tq_xyz = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
        tq_e = ffi.gc(lib.trapq_alloc(), lib.trapq_free)

        segs_xyz = ffi.new("struct trapq_seg[7]")
        segs_e = ffi.new("struct trapq_seg[7]")
        jerk = 400_000.0
        tj = 0.0025
        ta = 0.0030
        tc = 0.0100
        specs = [(tj, jerk), (ta, 0.0), (tj, -jerk), (tc, 0.0), (tj, -jerk), (ta, 0.0), (tj, jerk)]

        pt = 1.0
        x, y, e = 50.0, 50.0, 0.0
        ux, uy = 0.8, 0.6
        v = 10.0
        a = 0.0
        er = 0.05
        for idx, (dt, j) in enumerate(specs):
            c1 = v
            c2 = 0.5 * a
            c3 = (1.0 / 6.0) * j
            s = segs_xyz[idx]
            s.print_time = pt
            s.move_t = dt
            s.c1 = c1
            s.c2 = c2
            s.c3 = c3
            s.start_x = x
            s.start_y = y
            s.start_z = 0.2
            s.axes_r_x = ux
            s.axes_r_y = uy
            s.axes_r_z = 0.0

            se = segs_e[idx]
            se.print_time = pt
            se.move_t = dt
            se.c1 = c1 * er
            se.c2 = c2 * er
            se.c3 = c3 * er
            se.start_x = e
            se.start_y = 0.0
            se.start_z = 0.0
            se.axes_r_x = 1.0
            se.axes_r_y = 1.0
            se.axes_r_z = 0.0

            dist = (c1 + (c2 + c3 * dt) * dt) * dt
            x += ux * dist
            y += uy * dist
            e += dist * er
            v += a * dt + 0.5 * j * dt * dt
            a += j * dt
            pt += dt

        lib.trapq_append_segs(tq_xyz, segs_xyz, 7)
        lib.trapq_append_segs(tq_e, segs_e, 7)

        # Generate real step pulses from the 7-segment cubic trajectory via ShapedCoreXY + ExtruderPA
        orig_x = ffi.gc(lib.corexy_stepper_alloc(b"+"), lib.free)
        sk_x = ffi.gc(lib.input_shaper_alloc(), lib.free)
        self.assertEqual(lib.input_shaper_set_sk(sk_x, orig_x), 0)
        c_ax = ffi.new("double[]", [0.25, 0.50, 0.25])
        c_tx = ffi.new("double[]", [-0.009, 0.0, 0.009])
        self.assertEqual(lib.input_shaper_set_shaper_params(sk_x, b"x", 3, c_ax, c_tx), 0)
        self.assertEqual(lib.input_shaper_set_shaper_params(sk_x, b"y", 3, c_ax, c_tx), 0)
        lib.itersolve_set_trapq(sk_x, tq_xyz, 0.0125)
        lib.itersolve_set_position(sk_x, 50.0, 50.0, 0.2)

        sk_e = ffi.gc(lib.extruder_stepper_alloc(), lib.extruder_stepper_free)
        lib.extruder_set_pressure_advance(sk_e, 0.0, 0.040, 0.040)
        lib.itersolve_set_trapq(sk_e, tq_e, 0.002)
        lib.itersolve_set_position(sk_e, 0.0, 0.0, 0.0)

        with open(os.devnull, "wb") as devnull_fh:
            sq = lib.serialqueue_alloc(devnull_fh.fileno(), b"f", 0, b"cubic_mcu")
            lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 1 << 50)
            try:
                ssm = ffi.gc(lib.steppersyncmgr_alloc(), lib.steppersyncmgr_free)
                ss = lib.steppersyncmgr_alloc_steppersync(ssm)
                se_x = lib.steppersync_alloc_syncemitter(ss, b"sx", 1)
                sc_x = lib.syncemitter_get_stepcompress(se_x)
                lib.stepcompress_fill(sc_x, 1, 1800, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
                lib.syncemitter_set_stepper_kinematics(se_x, sk_x)

                se_e = lib.steppersync_alloc_syncemitter(ss, b"se", 1)
                sc_e = lib.syncemitter_get_stepcompress(se_e)
                lib.stepcompress_fill(sc_e, 2, 1800, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
                lib.syncemitter_set_stepper_kinematics(se_e, sk_e)

                lib.steppersync_setup_movequeue(ss, sq, 256)
                lib.steppersync_set_time(ss, 0.0, MCU_FREQ)
                self.assertEqual(lib.stepcompress_reset(sc_x, 0), 0)
                self.assertEqual(lib.stepcompress_reset(sc_e, 0), 0)

                end_t = pt + 0.150
                failed = lib.steppersyncmgr_gen_steps(ssm, end_t, end_t, 0.0)
                self.assertEqual(failed, ffi.NULL)
                _wait_sq_drained(self.active, sq)

                hx = _extract_history_steps(self.active, sc_x, 0, int((end_t + 1.0) * MCU_FREQ))
                he = _extract_history_steps(self.active, sc_e, 0, int((end_t + 1.0) * MCU_FREQ))
                expected_xy_steps = round(((x - 50.0) + (y - 50.0)) / 0.0125)
                expected_e_steps = round(e / 0.002)
                self.assertEqual(sum(item[3] for item in hx), expected_xy_steps)
                self.assertEqual(sum(item[3] for item in he), expected_e_steps)
            finally:
                lib.serialqueue_exit(sq)
                lib.serialqueue_free(sq)

    def test_ffi_gc_free_lifecycle_on_all_allocators(self):
        """Verify ffi.gc(..., lib.free) never crashes/corrupts across all Klipper CFFI allocators."""
        for bundle in [b for b in (self.active, self.ref) if b is not None]:
            ffi, lib = bundle.ffi, bundle.lib
            with tempfile.NamedTemporaryFile(mode="wb") as dbg_f:
                sq = lib.serialqueue_alloc(dbg_f.fileno(), b"f", 0, b"gc_audit")
                cq = lib.serialqueue_alloc_commandqueue()
                try:
                    for _round in range(16):
                        managed = []
                        # All 9 flat *_stepper_alloc families freed directly by ffi_lib.free
                        sk_cart_x = ffi.gc(lib.cartesian_stepper_alloc(b"x"), lib.free)
                        sk_cart_y = ffi.gc(lib.cartesian_stepper_alloc(b"y"), lib.free)
                        sk_cart_z = ffi.gc(lib.cartesian_stepper_alloc(b"z"), lib.free)
                        sk_gen = ffi.gc(lib.generic_cartesian_stepper_alloc(1.0, -0.5, 0.25), lib.free)
                        lib.generic_cartesian_stepper_set_coeffs(sk_gen, 0.5, 0.5, 0.0)
                        sk_cxy_p = ffi.gc(lib.corexy_stepper_alloc(b"+"), lib.free)
                        sk_cxy_m = ffi.gc(lib.corexy_stepper_alloc(b"-"), lib.free)
                        sk_cxz_p = ffi.gc(lib.corexz_stepper_alloc(b"+"), lib.free)
                        sk_cxz_m = ffi.gc(lib.corexz_stepper_alloc(b"-"), lib.free)
                        sk_delta = ffi.gc(lib.delta_stepper_alloc(250.0**2, 0.0, 140.0), lib.free)
                        sk_deltesian = ffi.gc(lib.deltesian_stepper_alloc(250.0**2, -110.0), lib.free)
                        sk_pol_r = ffi.gc(lib.polar_stepper_alloc(b"r"), lib.free)
                        sk_pol_a = ffi.gc(lib.polar_stepper_alloc(b"a"), lib.free)
                        sk_rot = ffi.gc(
                            lib.rotary_delta_stepper_alloc(60.0, 300.0, 0.2, 110.0, 260.0), lib.free
                        )
                        sk_winch = ffi.gc(lib.winch_stepper_alloc(100.0, -150.0, 400.0), lib.free)

                        # dual_carriage_alloc + input_shaper_alloc freed directly by ffi_lib.free
                        sk_dc = ffi.gc(lib.dual_carriage_alloc(), lib.free)
                        lib.dual_carriage_set_sk(sk_dc, sk_cart_x)
                        self.assertEqual(lib.dual_carriage_set_transform(sk_dc, b"x", -1.0, 350.0), 0)

                        sk_is = ffi.gc(lib.input_shaper_alloc(), lib.free)
                        self.assertEqual(lib.input_shaper_set_sk(sk_is, sk_dc), 0)
                        a_arr = ffi.new("double[]", [0.5, 0.5])
                        t_arr = ffi.new("double[]", [0.0, 0.010])
                        self.assertEqual(lib.input_shaper_set_shaper_params(sk_is, b"x", 2, a_arr, t_arr), 0)
                        lib.input_shaper_update_sk(sk_is)

                        # extruder_stepper_alloc freed by extruder_stepper_free after multi-PA updates
                        sk_ext = ffi.gc(lib.extruder_stepper_alloc(), lib.extruder_stepper_free)
                        tq_tmp = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
                        lib.itersolve_set_trapq(sk_ext, tq_tmp, 0.002)
                        for idx, pa_val in enumerate((0.04, 0.06, 0.02, 0.05)):
                            lib.extruder_set_pressure_advance(sk_ext, float(idx + 1), pa_val, 0.040)

                        # trdispatch_alloc & trdispatch_mcu_alloc freed directly by ffi_lib.free
                        td = ffi.gc(lib.trdispatch_alloc(), lib.free)
                        tdm = ffi.gc(
                            lib.trdispatch_mcu_alloc(
                                td,
                                sq,
                                cq,
                                1,
                                TAG_TRSYNC_SET_TIMEOUT,
                                TAG_TRSYNC_TRIGGER,
                                TAG_TRSYNC_STATE,
                            ),
                            lib.free,
                        )
                        lib.trdispatch_mcu_setup(tdm, 1000, 5000, 2000, 500)
                        lib.trdispatch_start(td, 1)
                        lib.trdispatch_stop(td)

                        managed.extend(
                            [
                                sk_cart_x,
                                sk_cart_y,
                                sk_cart_z,
                                sk_gen,
                                sk_cxy_p,
                                sk_cxy_m,
                                sk_cxz_p,
                                sk_cxz_m,
                                sk_delta,
                                sk_deltesian,
                                sk_pol_r,
                                sk_pol_a,
                                sk_rot,
                                sk_winch,
                                sk_dc,
                                sk_is,
                                sk_ext,
                                tq_tmp,
                                tdm,
                                td,
                            ]
                        )
                        for ptr in managed:
                            self.assertNotEqual(ptr, ffi.NULL)
                        # Drop tdm before td explicitly, then collect all GC wrappers
                        del tdm
                        del td
                        del managed
                        gc.collect()
                finally:
                    lib.serialqueue_exit(sq)
                    lib.serialqueue_free_commandqueue(cq)
                    lib.serialqueue_free(sq)


# ---------------------------------------------------------------------------
# 2. 500-Move CoreXY + Z + Extruder Differential Trace & Edge-Case Invariants
# ---------------------------------------------------------------------------


def _generate_500_move_corexy_trace() -> list[dict]:
    """Build a deterministic 500-move CoreXY + Z + Extruder workload covering:
    - Diagonals, pure X/Y belt isolation moves, sharp 90/180 deg direction reversals
    - Tiny sub-step (< 0.55 * step_dist) reversals in < 0.75 ms triggering SDS_FILTER_TIME rollback
    - > 1024 queued steps + 11.35s gap (queue_append_far -> queue_append_extend 0001 cherry-pick)
    - > 12.5s idle gap triggering CLOCK_DIFF_MAX stepcompress_flush_far
    - Dynamic extruder_set_pressure_advance transitions & retractions/primes
    - Mid-stream G92 / SET_KINEMATIC_POSITION (trapq_set_position + stepcompress_set_last_position)
    """
    events: list[dict] = []
    x, y, z, e = 175.0, 175.0, 0.20, 0.0
    t = 1.000
    z_step_dist = 0.0025  # 8mm / 3200 microsteps

    for i in range(500):
        # Dynamic Pressure Advance changes mid-stream (exercises pa_list pruning + 0001 free(first_pa))
        if i == 0:
            events.append({"op": "pa", "time": t, "pa": 0.045, "smooth_time": 0.040, "flush": False})
        elif i == 110:
            events.append({"op": "pa", "time": t, "pa": 0.028, "smooth_time": 0.040, "flush": False})
        elif i == 230:
            # Changing smooth_time flushes step generation first, matching ExtruderStepper._set_pressure_advance
            events.append({"op": "pa", "time": t + 0.120, "pa": 0.062, "smooth_time": 0.028, "flush": True})
            t += 0.150
        elif i == 340:
            events.append({"op": "pa", "time": t, "pa": 0.0, "smooth_time": 0.028, "flush": False})
        elif i == 380:
            events.append({"op": "pa", "time": t, "pa": 0.038, "smooth_time": 0.028, "flush": False})

        # Mid-stream kinematic position reset (after full flush +BGFLUSH_EXTRA_TIME=0.250s) at move 260
        if i == 260:
            events.append({"op": "set_pos", "time": t + 0.350, "x": 160.0, "y": 140.0, "z": 1.20, "e": 10.0})
            x, y, z, e = 160.0, 140.0, 1.20, 10.0
            t += 0.450

        # >12.5s idle gap at move 410 -> triggers CLOCK_DIFF_MAX (> 11.1848s @ 72 MHz) far-step handling!
        if i == 410:
            t += 12.750

        # 11.35s gap after steady burst at move 155 -> tests queue_append_far -> queue_append_extend
        if i == 155:
            t += 11.350

        # Tiny sub-step bounce pairs on Z (unshaped axis) every 85 moves -> triggers SDS_FILTER_TIME (0.75ms) rollback!
        if i in (60, 145, 310, 445):
            dz = 0.56 * z_step_dist  # crosses +0.5*step_dist (+0.00125mm), stays < 1.0*step_dist (uncommitted)
            mt = 0.00036  # 0.36 ms < 0.75 ms SDS_FILTER_TIME
            v_micro = dz / mt
            events.append(
                {
                    "op": "move",
                    "t": t,
                    "accel_t": 0.0,
                    "cruise_t": mt,
                    "decel_t": 0.0,
                    "sx": x,
                    "sy": y,
                    "sz": z,
                    "se": e,
                    "nx": x,
                    "ny": y,
                    "nz": z + dz,
                    "ne": e,
                    "rx": 0.0,
                    "ry": 0.0,
                    "rz": 1.0,
                    "start_v": v_micro,
                    "cruise_v": v_micro,
                    "accel": 0.0,
                    "e_ratio": 0.0,
                    "can_pa": False,
                }
            )
            z += dz
            t += mt
            continue
        if i in (61, 146, 311, 446):
            dz = -0.56 * z_step_dist  # reverses immediately within 0.36 ms -> rolls back previous pending step!
            mt = 0.00036
            v_micro = abs(dz) / mt
            events.append(
                {
                    "op": "move",
                    "t": t,
                    "accel_t": 0.0,
                    "cruise_t": mt,
                    "decel_t": 0.0,
                    "sx": x,
                    "sy": y,
                    "sz": z,
                    "se": e,
                    "nx": x,
                    "ny": y,
                    "nz": z + dz,
                    "ne": e,
                    "rx": 0.0,
                    "ry": 0.0,
                    "rz": -1.0,
                    "start_v": v_micro,
                    "cruise_v": v_micro,
                    "accel": 0.0,
                    "e_ratio": 0.0,
                    "can_pa": False,
                }
            )
            z += dz
            t += mt
            continue

        # Retract / unretract extrude-only moves every 50th/51st move
        if i % 50 == 25:
            de = -0.65 if ((i // 50) % 2 == 0) else 0.65
            dist = abs(de)
            accel = 3500.0
            cruise_v = 45.0
            accel_t = min(cruise_v / accel, math.sqrt(dist / accel) * 0.45)
            v_peak = accel * accel_t
            d_acc = 0.5 * accel * accel_t * accel_t
            cruise_d = max(1e-6, dist - 2.0 * d_acc)
            cruise_t = cruise_d / v_peak
            events.append(
                {
                    "op": "move",
                    "t": t,
                    "accel_t": accel_t,
                    "cruise_t": cruise_t,
                    "decel_t": accel_t,
                    "sx": x,
                    "sy": y,
                    "sz": z,
                    "se": e,
                    "nx": x,
                    "ny": y,
                    "nz": z,
                    "ne": e + de,
                    "rx": 0.0,
                    "ry": 0.0,
                    "rz": 0.0,
                    "start_v": 0.0,
                    "cruise_v": v_peak,
                    "accel": accel,
                    "e_ratio": 1.0 if de > 0 else -1.0,
                    "can_pa": False,
                    "extrude_only": True,
                }
            )
            e += de
            t += 2.0 * accel_t + cruise_t
            continue

        # Rich CoreXY gyroid + diagonal + reversal trajectory with helical Z mesh ripple
        phase = i * 0.37
        if i % 9 == 0:
            # Sharp reversal back along opposite diagonal
            dx = -14.0 if (i % 18 == 0) else 14.0
            dy = 14.0 if (i % 18 == 0) else -14.0
        elif i % 7 == 0:
            # Pure X+Y / X-Y single-belt isolation diagonal
            s = 9.5 if ((i // 7) % 2 == 0) else -9.5
            dx, dy = s, s
        else:
            r = 55.0 + 18.0 * math.sin(i * 0.11)
            tx = 175.0 + r * math.cos(phase)
            ty = 175.0 + r * math.sin(phase * 1.13)
            dx = tx - x
            dy = ty - y
            if abs(dx) < 0.2 and abs(dy) < 0.2:
                dx = 4.5

        nx = min(335.0, max(15.0, x + dx))
        ny = min(335.0, max(15.0, y + dy))
        nz = z + (0.04 if (i % 20 == 0) else 0.004 * math.sin(i * 0.29))
        dx, dy, dz = nx - x, ny - y, nz - z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e-6:
            nx += 2.0
            dx = nx - x
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        rx, ry, rz = dx / dist, dy / dist, dz / dist
        accel = 16000.0 + (i % 5) * 2500.0
        start_v = 25.0 if (i % 4 != 0) else 0.0
        want_cruise = 260.0 + (i % 6) * 45.0

        # Exact trapezoidal profile whose integral equals `dist` to machine precision
        # d(accel_t) = start_v * accel_t + 0.5 * accel * accel_t^2 <= 0.4 * dist
        max_acc_d = 0.40 * dist
        t_to_cruise = max(0.0, (want_cruise - start_v) / accel)
        d_to_cruise = start_v * t_to_cruise + 0.5 * accel * t_to_cruise * t_to_cruise
        if d_to_cruise <= max_acc_d:
            accel_t = t_to_cruise
        else:
            accel_t = (-start_v + math.sqrt(start_v * start_v + 2.0 * accel * max_acc_d)) / accel
        cruise_v = start_v + accel * accel_t
        d_acc = start_v * accel_t + 0.5 * accel * accel_t * accel_t
        decel_t = accel_t
        d_dec = cruise_v * decel_t - 0.5 * accel * decel_t * decel_t
        cruise_d = max(1e-7, dist - d_acc - d_dec)
        cruise_t = cruise_d / cruise_v

        de = dist * 0.034 if (i % 11 != 0) else 0.0
        e_ratio = de / dist
        events.append(
            {
                "op": "move",
                "t": t,
                "accel_t": accel_t,
                "cruise_t": cruise_t,
                "decel_t": decel_t,
                "sx": x,
                "sy": y,
                "sz": z,
                "se": e,
                "nx": x + rx * (d_acc + cruise_d + d_dec),
                "ny": y + ry * (d_acc + cruise_d + d_dec),
                "nz": z + rz * (d_acc + cruise_d + d_dec),
                "ne": e + e_ratio * (d_acc + cruise_d + d_dec),
                "rx": rx,
                "ry": ry,
                "rz": rz,
                "start_v": start_v,
                "cruise_v": cruise_v,
                "accel": accel,
                "e_ratio": e_ratio,
                "can_pa": de > 0.0,
                "extrude_only": False,
            }
        )
        actual_d = d_acc + cruise_d + d_dec
        x += rx * actual_d
        y += ry * actual_d
        z += rz * actual_d
        e += e_ratio * actual_d
        t += accel_t + cruise_t + decel_t

    return events


def _run_500_move_trace_on_bundle(bundle: ChelperBundle, events: list[dict], out_file: pathlib.Path) -> dict:
    """Execute the 500-move CoreXY+Z+Extruder workload on `bundle` and collect all oracle artifacts."""
    shaper_defs = importlib.import_module("extras.shaper_defs")
    ffi, lib = bundle.ffi, bundle.lib

    ax_mzv, tx_mzv = shaper_defs.get_mzv_shaper(54.8, 0.1)
    ay_2hei, ty_2hei = shaper_defs.get_2hump_ei_shaper(43.2, 0.1)
    c_ax = ffi.new("double[]", ax_mzv)
    c_tx = ffi.new("double[]", tx_mzv)
    c_ay = ffi.new("double[]", ay_2hei)
    c_ty = ffi.new("double[]", ty_2hei)

    tq_xyz = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    tq_e = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    ssm = ffi.gc(lib.steppersyncmgr_alloc(), lib.steppersyncmgr_free)

    orig_x = ffi.gc(lib.corexy_stepper_alloc(b"+"), lib.free)
    orig_y = ffi.gc(lib.corexy_stepper_alloc(b"-"), lib.free)
    sk_x = ffi.gc(lib.input_shaper_alloc(), lib.free)
    sk_y = ffi.gc(lib.input_shaper_alloc(), lib.free)
    assert lib.input_shaper_set_sk(sk_x, orig_x) == 0
    assert lib.input_shaper_set_sk(sk_y, orig_y) == 0
    for sk_xy in (sk_x, sk_y):
        assert lib.input_shaper_set_shaper_params(sk_xy, b"x", len(ax_mzv), c_ax, c_tx) == 0
        assert lib.input_shaper_set_shaper_params(sk_xy, b"y", len(ay_2hei), c_ay, c_ty) == 0

    sk_z = ffi.gc(lib.cartesian_stepper_alloc(b"z"), lib.free)
    sk_e = ffi.gc(lib.extruder_stepper_alloc(), lib.extruder_stepper_free)

    step_dist_xy = 40.0 / 3200.0  # 0.0125 mm
    step_dist_z = 8.0 / 3200.0  # 0.0025 mm
    step_dist_e = 6.9 / 3200.0  # 0.00215625 mm

    lib.itersolve_set_trapq(sk_x, tq_xyz, step_dist_xy)
    lib.itersolve_set_trapq(sk_y, tq_xyz, step_dist_xy)
    lib.itersolve_set_trapq(sk_z, tq_xyz, step_dist_z)
    lib.itersolve_set_trapq(sk_e, tq_e, step_dist_e)

    lib.itersolve_set_position(sk_x, 175.0, 175.0, 0.20)
    lib.itersolve_set_position(sk_y, 175.0, 175.0, 0.20)
    lib.itersolve_set_position(sk_z, 175.0, 175.0, 0.20)
    lib.itersolve_set_position(sk_e, 0.0, 0.0, 0.0)

    pull_move_snapshots: list[list[tuple[float, ...]]] = []
    history_step_snapshots: dict[str, list[tuple[int, int, int, int, int, int]]] = {}
    past_pos_samples: list[tuple[str, int, int]] = []
    active_checks: list[float] = []

    with open(out_file, "wb") as out_fh:
        sq = lib.serialqueue_alloc(out_fh.fileno(), b"f", 0, b"mcu_sim")
        # Set high synthetic clock estimate so upcoming->ready releases deterministically on each batch
        lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 1 << 50)
        try:
            ss = lib.steppersyncmgr_alloc_steppersync(ssm)
            se_x = lib.steppersync_alloc_syncemitter(ss, b"stepper_x", 1)
            se_y = lib.steppersync_alloc_syncemitter(ss, b"stepper_y", 1)
            se_z = lib.steppersync_alloc_syncemitter(ss, b"stepper_z", 1)
            se_e = lib.steppersync_alloc_syncemitter(ss, b"extruder", 1)
            se_aux = lib.steppersync_alloc_syncemitter(ss, b"aux_msg", 0)

            assert lib.syncemitter_get_stepcompress(se_aux) == ffi.NULL

            sc_x = lib.syncemitter_get_stepcompress(se_x)
            sc_y = lib.syncemitter_get_stepcompress(se_y)
            sc_z = lib.syncemitter_get_stepcompress(se_z)
            sc_e = lib.syncemitter_get_stepcompress(se_e)

            max_err = int(0.000025 * MCU_FREQ)  # 1800 ticks (25 us)
            lib.stepcompress_fill(sc_x, 1, max_err, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
            lib.stepcompress_fill(sc_y, 2, max_err, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
            lib.stepcompress_fill(sc_z, 3, max_err, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
            lib.stepcompress_fill(sc_e, 4, max_err, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
            # Invert Y stepper dir to verify stepcompress_set_invert_sdir parity
            lib.stepcompress_set_invert_sdir(sc_y, 1)

            lib.syncemitter_set_stepper_kinematics(se_x, sk_x)
            lib.syncemitter_set_stepper_kinematics(se_y, sk_y)
            lib.syncemitter_set_stepper_kinematics(se_z, sk_z)
            lib.syncemitter_set_stepper_kinematics(se_e, sk_e)
            assert lib.syncemitter_get_stepper_kinematics(se_x) == sk_x

            lib.steppersync_setup_movequeue(ss, sq, 1024)
            lib.steppersync_set_time(ss, 0.0, MCU_FREQ)

            for sc, init_pos in ((sc_x, 28000), (sc_y, 0), (sc_z, 80), (sc_e, 0)):
                assert lib.stepcompress_reset(sc, 0) == 0
                assert lib.stepcompress_set_last_position(sc, 0, init_pos) == 0

            def _kin_delay() -> float:
                d = 0.002
                for sk in (sk_x, sk_y, sk_z, sk_e):
                    d = max(
                        d,
                        lib.itersolve_get_gen_steps_pre_active(sk),
                        lib.itersolve_get_gen_steps_post_active(sk),
                    )
                return d

            last_step_gen_t = 0.0
            last_flush_t = 0.0
            queued_end_t = 1.0
            move_counter = 0

            def _advance_flush(want_flush_t: float, want_sg_t: float, expire_t: float = 0.0) -> None:
                nonlocal last_flush_t, last_step_gen_t
                flush_t = max(want_flush_t, last_flush_t, want_sg_t - 0.050)
                sg_t = max(want_sg_t, last_step_gen_t, flush_t)
                failed = lib.steppersyncmgr_gen_steps(ssm, flush_t, sg_t, expire_t)
                assert failed == ffi.NULL, f"steppersyncmgr_gen_steps failed on {bundle.label}"
                _wait_sq_drained(bundle, sq)
                last_flush_t = flush_t
                last_step_gen_t = sg_t
                free_t = max(0.0, sg_t - _kin_delay() - 0.005)
                lib.trapq_finalize_moves(tq_xyz, free_t, expire_t)
                lib.trapq_finalize_moves(tq_e, free_t, expire_t)

            for ev in events:
                op = ev["op"]
                if op == "pa":
                    if ev.get("flush"):
                        sg_drain = queued_end_t + _kin_delay() + 0.050
                        _advance_flush(sg_drain, sg_drain, 0.0)
                    lib.extruder_set_pressure_advance(sk_e, ev["time"], ev["pa"], ev["smooth_time"])
                    continue

                if op == "set_pos":
                    # Drain all moves prior to kinematic reset, just like toolhead.wait_moves() + set_position()
                    full_t = queued_end_t + _kin_delay() + 0.250
                    _advance_flush(full_t, full_t, 0.0)

                    reset_t = max(ev["time"], full_t + 0.020)
                    reset_clk = int(reset_t * MCU_FREQ)
                    lib.trapq_set_position(tq_xyz, reset_t, ev["x"], ev["y"], ev["z"])
                    lib.trapq_set_position(tq_e, reset_t, ev["e"], 0.0, 0.0)
                    lib.itersolve_set_position(sk_x, ev["x"], ev["y"], ev["z"])
                    lib.itersolve_set_position(sk_y, ev["x"], ev["y"], ev["z"])
                    lib.itersolve_set_position(sk_z, ev["x"], ev["y"], ev["z"])
                    lib.itersolve_set_position(sk_e, ev["e"], 0.0, 0.0)

                    # Snapshot trapq_extract_old right after trapq_set_position to verify history marker
                    pull_move_snapshots.append(_extract_pull_moves(bundle, tq_xyz, reset_t - 0.5, reset_t + 0.5))

                    for sc, p_new in ((sc_x, 24000), (sc_y, 1600), (sc_z, 480), (sc_e, 4637)):
                        assert lib.stepcompress_reset(sc, reset_clk) == 0
                        assert lib.stepcompress_set_last_position(sc, reset_clk, p_new) == 0
                    reset_cmd = ffi.new("uint32_t[]", [TAG_RESET_STEP_CLOCK, 1, reset_clk & 0xFFFFFFFF])
                    lib.syncemitter_queue_msg(se_aux, reset_clk, reset_cmd, 3)
                    queued_end_t = reset_t
                    continue

                # Standard trapezoidal move
                mt = ev["accel_t"] + ev["cruise_t"] + ev["decel_t"]
                if not ev.get("extrude_only", False):
                    lib.trapq_append(
                        tq_xyz,
                        ev["t"],
                        ev["accel_t"],
                        ev["cruise_t"],
                        ev["decel_t"],
                        ev["sx"],
                        ev["sy"],
                        ev["sz"],
                        ev["rx"],
                        ev["ry"],
                        ev["rz"],
                        ev["start_v"],
                        ev["cruise_v"],
                        ev["accel"],
                    )
                if ev["e_ratio"] != 0.0:
                    er = ev["e_ratio"]
                    lib.trapq_append(
                        tq_e,
                        ev["t"],
                        ev["accel_t"],
                        ev["cruise_t"],
                        ev["decel_t"],
                        ev["se"],
                        0.0,
                        0.0,
                        1.0,
                        1.0 if ev["can_pa"] else 0.0,
                        0.0,
                        ev["start_v"] * er,
                        ev["cruise_v"] * er,
                        ev["accel"] * er,
                    )
                queued_end_t = max(queued_end_t, ev["t"] + mt)
                move_counter += 1

                if move_counter in (1, 80, 200, 350):
                    # Snapshot trapq_extract_old BEFORE trapq_check_sentinels (tail_sentinel->print_time == 0.0)
                    pull_move_snapshots.append(
                        _extract_pull_moves(bundle, tq_xyz, max(0.0, queued_end_t - 0.400), queued_end_t + 0.100)
                    )
                    active_checks.append(lib.itersolve_check_active(sk_x, queued_end_t + 0.100))

                # Incremental streaming flush every 18 moves while keeping 2*kin_delay lookahead margin
                # (skip flushing right around move 148..156 so >1024 steps accumulate before the 11.35s jump!)
                kd = _kin_delay()
                if move_counter % 18 == 0 and not (115 <= move_counter <= 160):
                    safe_sg = queued_end_t - 2.2 * kd
                    if safe_sg > last_step_gen_t + 0.040:
                        _advance_flush(0.0, safe_sg, 0.0)
                        # Snapshot trapq_extract_old straddling active `moves` and finalized `history`!
                        pull_move_snapshots.append(
                            _extract_pull_moves(bundle, tq_xyz, max(0.0, safe_sg - 0.250), queued_end_t + 0.050)
                        )

            # Final full flush of all remaining moves + shaper/PA post_active tails
            end_flush = queued_end_t + _kin_delay() + 0.500
            _advance_flush(end_flush, end_flush, 0.0)
            pull_move_snapshots.append(_extract_pull_moves(bundle, tq_xyz, 0.0, end_flush + 1.0))

            # Extract full stepcompress history & sample stepcompress_find_past_position across clocks
            max_clk = int((end_flush + 2.0) * MCU_FREQ)
            for sname, sc in (("x", sc_x), ("y", sc_y), ("z", sc_z), ("e", sc_e)):
                hsteps = _extract_history_steps(bundle, sc, 0, max_clk, max_items=16384)
                history_step_snapshots[sname] = hsteps
                if hsteps:
                    # Sample before, inside (both add==0 and add!=0 entries), and after history segments
                    past_pos_samples.append((sname, 0, int(lib.stepcompress_find_past_position(sc, 0))))
                    for hs in hsteps[:: max(1, len(hsteps) // 25)]:
                        fc, lc = hs[0], hs[1]
                        mid = (fc + lc) // 2
                        for qclk in (max(0, fc - 1), fc, mid, lc, lc + 100):
                            past_pos_samples.append(
                                (sname, qclk, int(lib.stepcompress_find_past_position(sc, qclk)))
                            )
        finally:
            lib.serialqueue_exit(sq)
            lib.serialqueue_free(sq)

    return {
        "raw_bytes": out_file.read_bytes(),
        "pull_moves": pull_move_snapshots,
        "history_steps": history_step_snapshots,
        "past_positions": past_pos_samples,
        "active_checks": active_checks,
    }


class TestDifferentialCoreXYMotionParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.active, cls.ref = get_chelper_bundles()

    def test_500_move_corexy_z_extruder_debugfile_bit_identical(self):
        events = _generate_500_move_corexy_trace()
        move_events = [e for e in events if e["op"] == "move"]
        self.assertEqual(len(move_events), 500)

        with tempfile.TemporaryDirectory() as td:
            td_path = pathlib.Path(td)
            res_act = _run_500_move_trace_on_bundle(self.active, events, td_path / "mcu_active.bin")

            # Deterministic wire & mathematical invariants on active c_helper.so
            frames = parse_wire_frames(res_act["raw_bytes"])
            self.assertGreater(len(frames), 150)
            decoded_cmds: list[tuple] = []
            for idx, (seq_nib, payload) in enumerate(frames):
                self.assertEqual(seq_nib, (idx + 1) & MESSAGE_SEQ_MASK)
                decoded_cmds.extend(decode_step_commands(payload))

            qstep_cmds = [c for c in decoded_cmds if c[0] == "queue_step"]
            sdir_cmds = [c for c in decoded_cmds if c[0] == "set_next_step_dir"]
            reset_cmds = [c for c in decoded_cmds if c[0] == "reset_step_clock"]
            self.assertGreater(len(qstep_cmds), 500)
            self.assertGreater(len(sdir_cmds), 10)
            self.assertEqual(len(reset_cmds), 1)
            # Verify at least one far-step (> CLOCK_DIFF_MAX, count == 1, add == 0) was emitted across the >12.5s gap
            self.assertTrue(
                any(c[2] >= CLOCK_DIFF_MAX and c[3] == 1 and c[4] == 0 for c in qstep_cmds),
                "Expected CLOCK_DIFF_MAX far-step command across >12.5s idle gap",
            )

            for sname in ("x", "y", "z", "e"):
                self.assertGreater(len(res_act["history_steps"][sname]), 20, f"No history steps for {sname}")
            # Verify set_position snapshot recorded exact reset marker (move_t == 0, start_v == 0, x=160, y=140, z=1.2)
            self.assertTrue(
                any(
                    any(m[1] == 0.0 and m[4] == 160.0 and m[5] == 140.0 and m[6] == 1.20 for m in snap)
                    for snap in res_act["pull_moves"]
                ),
                "Expected trapq_set_position marker in trapq_extract_old",
            )

            if self.ref is not None:
                res_ref = _run_500_move_trace_on_bundle(self.ref, events, td_path / "mcu_ref.bin")
                self.assertEqual(res_act["active_checks"], res_ref["active_checks"])
                self.assertEqual(res_act["pull_moves"], res_ref["pull_moves"])
                for sname in ("x", "y", "z", "e"):
                    self.assertEqual(
                        res_act["history_steps"][sname],
                        res_ref["history_steps"][sname],
                        f"pull_history_steps mismatch on stepper {sname}",
                    )
                self.assertEqual(res_act["past_positions"], res_ref["past_positions"])
                self.assertEqual(
                    res_act["raw_bytes"],
                    res_ref["raw_bytes"],
                    f"Raw MCU debugfile bytes differed (active={len(res_act['raw_bytes'])}B vs "
                    f"ref={len(res_ref['raw_bytes'])}B)",
                )

    def test_sds_filter_time_rollback_and_far_step_invariants(self):
        """Surgically verify SDS_FILTER_TIME (0.000750s) rollback vs commit and >12s far-step."""

        def _run_case(bundle: ChelperBundle, reverse_dt: float, idle_gap: float) -> tuple[bytes, list[tuple]]:
            ffi, lib = bundle.ffi, bundle.lib
            tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
            ssm = ffi.gc(lib.steppersyncmgr_alloc(), lib.steppersyncmgr_free)
            sk = ffi.gc(lib.cartesian_stepper_alloc(b"x"), lib.free)
            step_dist = 0.010
            lib.itersolve_set_trapq(sk, tq, step_dist)
            lib.itersolve_set_position(sk, 0.0, 0.0, 0.0)

            with tempfile.NamedTemporaryFile(mode="wb") as fh:
                sq = lib.serialqueue_alloc(fh.fileno(), b"f", 0, b"sds_test")
                lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 1 << 50)
                try:
                    ss = lib.steppersyncmgr_alloc_steppersync(ssm)
                    se = lib.steppersync_alloc_syncemitter(ss, b"sx", 1)
                    sc = lib.syncemitter_get_stepcompress(se)
                    lib.stepcompress_fill(sc, 1, 1800, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
                    lib.syncemitter_set_stepper_kinematics(se, sk)
                    lib.steppersync_setup_movequeue(ss, sq, 128)
                    lib.steppersync_set_time(ss, 0.0, MCU_FREQ)
                    assert lib.stepcompress_reset(sc, 0) == 0

                    # Move +0.55 * step_dist (+0.0055 mm -> crosses +0.0050 half-step, < +0.0100 commit threshold)
                    dx = 0.55 * step_dist
                    t0 = 0.100
                    lib.trapq_append(
                        tq, t0, 0.0, reverse_dt, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, dx / reverse_dt, dx / reverse_dt, 0.0
                    )
                    # Immediate reversal back to 0.0 in `reverse_dt`
                    lib.trapq_append(
                        tq,
                        t0 + reverse_dt,
                        0.0,
                        reverse_dt,
                        0.0,
                        dx,
                        0.0,
                        0.0,
                        -1.0,
                        0.0,
                        0.0,
                        dx / reverse_dt,
                        dx / reverse_dt,
                        0.0,
                    )
                    t_end = t0 + 2.0 * reverse_dt
                    if idle_gap > 0.0:
                        t_far = t_end + idle_gap
                        lib.trapq_append(tq, t_far, 0.0, 0.010, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 3.0, 3.0, 0.0)
                        t_end = t_far + 0.010

                    assert lib.steppersyncmgr_gen_steps(ssm, t_end + 0.5, t_end + 0.5, 0.0) == ffi.NULL
                    _wait_sq_drained(bundle, sq)
                    hs = _extract_history_steps(bundle, sc, 0, int((t_end + 1.0) * MCU_FREQ))
                finally:
                    lib.serialqueue_exit(sq)
                    lib.serialqueue_free(sq)
                raw = pathlib.Path(fh.name).read_bytes()
            return raw, hs

        # 0.35 ms (< 0.75 ms SDS_FILTER_TIME): both steps roll back -> 0 history steps, 0 wire bytes!
        raw_fast, hs_fast = _run_case(self.active, reverse_dt=0.00035, idle_gap=0.0)
        self.assertEqual(hs_fast, [])
        self.assertEqual(raw_fast, b"")

        # 10.0 ms (crossing delta = 2 * (0.05/0.55) * 10ms = 1.82 ms > 0.75 ms SDS_FILTER_TIME)
        # + 13.0s idle gap (> CLOCK_DIFF_MAX): emits +1 step, -1 step, and +3 steps across >12s far-step gap!
        raw_slow, hs_slow = _run_case(self.active, reverse_dt=0.010, idle_gap=13.0)
        total_pulses = sum(abs(h[3]) for h in hs_slow)
        net_pulses = sum(h[3] for h in hs_slow)
        self.assertEqual(total_pulses, 5)  # +1, -1, +3
        self.assertEqual(net_pulses, 3)

        if self.ref is not None:
            self.assertEqual((raw_fast, hs_fast), _run_case(self.ref, reverse_dt=0.00035, idle_gap=0.0))
            self.assertEqual((raw_slow, hs_slow), _run_case(self.ref, reverse_dt=0.010, idle_gap=13.0))


# ---------------------------------------------------------------------------
# 3. All Secondary Kinematics Parity Tests
# ---------------------------------------------------------------------------


def _drive_kinematics_trace(
    bundle: ChelperBundle,
    sk_builders,
    waypoints: list[tuple[float, float, float, float]],
    step_dist: float = 0.005,
    mid_hook=None,
) -> tuple[bytes, list[list[tuple]], list[float]]:
    """Run a multi-waypoint 3D trapq sequence through arbitrary kinematics on `bundle`."""
    ffi, lib = bundle.ffi, bundle.lib
    tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    ssm = ffi.gc(lib.steppersyncmgr_alloc(), lib.steppersyncmgr_free)

    kept_refs = []
    sk_list = sk_builders(ffi, lib, kept_refs)
    x0, y0, z0, _ = waypoints[0]
    for sk in sk_list:
        lib.itersolve_set_trapq(sk, tq, step_dist)
        lib.itersolve_set_position(sk, x0, y0, z0)

    with tempfile.NamedTemporaryFile(mode="wb") as fh:
        sq = lib.serialqueue_alloc(fh.fileno(), b"f", 0, b"kin_test")
        lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 1 << 50)
        try:
            ss = lib.steppersyncmgr_alloc_steppersync(ssm)
            sc_list = []
            for idx, sk in enumerate(sk_list):
                se = lib.steppersync_alloc_syncemitter(ss, f"s{idx}".encode(), 1)
                sc = lib.syncemitter_get_stepcompress(se)
                lib.stepcompress_fill(sc, idx + 1, 1800, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
                lib.syncemitter_set_stepper_kinematics(se, sk)
                sc_list.append(sc)

            lib.steppersync_setup_movequeue(ss, sq, 512)
            lib.steppersync_set_time(ss, 0.0, MCU_FREQ)
            for sc in sc_list:
                assert lib.stepcompress_reset(sc, 0) == 0

            t = 0.500
            px, py, pz = x0, y0, z0
            mid_idx = len(waypoints) // 2
            for w_idx, (nx, ny, nz, speed) in enumerate(waypoints[1:], start=1):
                if mid_hook is not None and w_idx == mid_idx:
                    assert lib.steppersyncmgr_gen_steps(ssm, t + 0.100, t + 0.100, 0.0) == ffi.NULL
                    _wait_sq_drained(bundle, sq)
                    lib.trapq_finalize_moves(tq, t, 0.0)
                    t += 0.150
                    mid_hook(ffi, lib, sk_list, (px, py, pz))

                dx, dy, dz = nx - px, ny - py, nz - pz
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                if dist < 1e-9:
                    continue
                rx, ry, rz = dx / dist, dy / dist, dz / dist
                accel = 4000.0
                acc_t = min(speed / accel, math.sqrt(0.4 * dist / accel))
                cv = accel * acc_t
                d_acc = 0.5 * accel * acc_t * acc_t
                cd = max(1e-7, dist - 2.0 * d_acc)
                ct = cd / cv
                lib.trapq_append(tq, t, acc_t, ct, acc_t, px, py, pz, rx, ry, rz, 0.0, cv, accel)
                actual_d = 2.0 * d_acc + cd
                px += rx * actual_d
                py += ry * actual_d
                pz += rz * actual_d
                t += 2.0 * acc_t + ct

            assert lib.steppersyncmgr_gen_steps(ssm, t + 0.300, t + 0.300, 0.0) == ffi.NULL
            _wait_sq_drained(bundle, sq)
            max_clk = int((t + 1.0) * MCU_FREQ)
            histories = [_extract_history_steps(bundle, sc, 0, max_clk) for sc in sc_list]
            cmd_positions = [lib.itersolve_get_commanded_pos(sk) for sk in sk_list]
        finally:
            lib.serialqueue_exit(sq)
            lib.serialqueue_free(sq)
        raw = pathlib.Path(fh.name).read_bytes()
    return raw, histories, cmd_positions


class TestSecondaryKinematicsParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.active, cls.ref = get_chelper_bundles()

    def _assert_kin_parity(self, sk_builders, waypoints, step_dist=0.005, mid_hook=None):
        res_act = _drive_kinematics_trace(self.active, sk_builders, waypoints, step_dist, mid_hook)
        frames = parse_wire_frames(res_act[0])
        self.assertGreater(len(frames), 0)
        if self.ref is not None:
            res_ref = _drive_kinematics_trace(self.ref, sk_builders, waypoints, step_dist, mid_hook)
            self.assertEqual(res_act[1], res_ref[1])
            self.assertEqual(res_act[2], res_ref[2])
            self.assertEqual(res_act[0], res_ref[0])
        return res_act

    def test_cartesian_and_corexz_parity(self):
        ffi, lib = self.active.ffi, self.active.lib
        sk_cx = ffi.gc(lib.cartesian_stepper_alloc(b"x"), lib.free)
        sk_cy = ffi.gc(lib.cartesian_stepper_alloc(b"y"), lib.free)
        sk_cz = ffi.gc(lib.cartesian_stepper_alloc(b"z"), lib.free)
        sk_xzp = ffi.gc(lib.corexz_stepper_alloc(b"+"), lib.free)
        sk_xzm = ffi.gc(lib.corexz_stepper_alloc(b"-"), lib.free)

        self.assertEqual([lib.itersolve_is_active_axis(sk_cx, a) for a in (b"x", b"y", b"z", b"e")], [1, 0, 0, 0])
        self.assertEqual([lib.itersolve_is_active_axis(sk_cy, a) for a in (b"x", b"y", b"z")], [0, 1, 0])
        self.assertEqual([lib.itersolve_is_active_axis(sk_cz, a) for a in (b"x", b"y", b"z")], [0, 0, 1])
        self.assertEqual([lib.itersolve_is_active_axis(sk_xzp, a) for a in (b"x", b"y", b"z")], [1, 0, 1])
        self.assertEqual([lib.itersolve_is_active_axis(sk_xzm, a) for a in (b"x", b"y", b"z")], [1, 0, 1])
        self.assertAlmostEqual(lib.itersolve_calc_position_from_coord(sk_xzp, 12.5, 99.0, -3.5), 9.0, places=12)
        self.assertAlmostEqual(lib.itersolve_calc_position_from_coord(sk_xzm, 12.5, 99.0, -3.5), 16.0, places=12)

        def _build(f, l, refs):
            sks = [
                f.gc(l.cartesian_stepper_alloc(b"x"), l.free),
                f.gc(l.cartesian_stepper_alloc(b"y"), l.free),
                f.gc(l.cartesian_stepper_alloc(b"z"), l.free),
                f.gc(l.corexz_stepper_alloc(b"+"), l.free),
                f.gc(l.corexz_stepper_alloc(b"-"), l.free),
            ]
            refs.extend(sks)
            return sks

        wps = [
            (10.0, 20.0, 5.0, 120.0),
            (25.0, 14.0, 8.5, 160.0),
            (18.0, 29.0, 3.0, 140.0),
            (10.0, 20.0, 5.0, 150.0),
        ]
        _, histories, _ = self._assert_kin_parity(_build, wps)
        # Closed loop back to start -> net step delta on every stepper is 0!
        for hs in histories:
            self.assertGreater(len(hs), 0)
            self.assertEqual(sum(h[3] for h in hs), 0)

    def test_generic_cartesian_and_set_coeffs_parity(self):
        ffi, lib = self.active.ffi, self.active.lib
        sk = ffi.gc(lib.generic_cartesian_stepper_alloc(1.5, -0.5, 0.0), lib.free)
        self.assertEqual([lib.itersolve_is_active_axis(sk, a) for a in (b"x", b"y", b"z")], [1, 1, 0])
        self.assertAlmostEqual(lib.itersolve_calc_position_from_coord(sk, 10.0, 4.0, 99.0), 13.0, places=12)
        lib.generic_cartesian_stepper_set_coeffs(sk, 0.0, 2.0, -1.0)
        self.assertEqual([lib.itersolve_is_active_axis(sk, a) for a in (b"x", b"y", b"z")], [0, 1, 1])
        self.assertAlmostEqual(lib.itersolve_calc_position_from_coord(sk, 10.0, 4.0, 3.0), 5.0, places=12)

        def _build(f, l, refs):
            g = f.gc(l.generic_cartesian_stepper_alloc(1.0, 0.5, -0.25), l.free)
            refs.append(g)
            return [g]

        def _mid(_f, l, sks, pos):
            l.generic_cartesian_stepper_set_coeffs(sks[0], 0.0, -1.0, 2.0)
            l.itersolve_set_position(sks[0], pos[0], pos[1], pos[2])

        wps = [
            (0.0, 0.0, 0.0, 100.0),
            (12.0, -6.0, 4.0, 140.0),
            (20.0, 4.0, 8.0, 140.0),
            (5.0, -2.0, 1.0, 120.0),
        ]
        self._assert_kin_parity(_build, wps, mid_hook=_mid)

    def test_delta_deltesian_rotary_delta_and_winch_parity(self):
        ffi, lib = self.active.ffi, self.active.lib

        # Closed-form math checks against Python formulas
        arm2 = 280.0**2
        tx, ty = 0.0, 150.0
        sk_d = ffi.gc(lib.delta_stepper_alloc(arm2, tx, ty), lib.free)
        self.assertAlmostEqual(
            lib.itersolve_calc_position_from_coord(sk_d, 15.0, -20.0, 42.5),
            math.sqrt(arm2 - (tx - 15.0) ** 2 - (ty - (-20.0)) ** 2) + 42.5,
            places=12,
        )

        sk_dt = ffi.gc(lib.deltesian_stepper_alloc(260.0**2, -120.0), lib.free)
        self.assertEqual([lib.itersolve_is_active_axis(sk_dt, a) for a in (b"x", b"y", b"z")], [1, 0, 1])
        self.assertAlmostEqual(
            lib.itersolve_calc_position_from_coord(sk_dt, 18.0, 77.0, 30.0),
            math.sqrt(260.0**2 - (18.0 - (-120.0)) ** 2) + 30.0,
            places=12,
        )

        sk_w = ffi.gc(lib.winch_stepper_alloc(250.0, -250.0, 450.0), lib.free)
        self.assertAlmostEqual(
            lib.itersolve_calc_position_from_coord(sk_w, 10.0, 20.0, 50.0),
            math.sqrt((250.0 - 10.0) ** 2 + (-250.0 - 20.0) ** 2 + (450.0 - 50.0) ** 2),
            places=12,
        )

        def _build(f, l, refs):
            sks = [
                f.gc(l.delta_stepper_alloc(280.0**2, 0.0, 150.0), l.free),
                f.gc(l.delta_stepper_alloc(280.0**2, -129.9038, -75.0), l.free),
                f.gc(l.deltesian_stepper_alloc(260.0**2, -120.0), l.free),
                f.gc(l.rotary_delta_stepper_alloc(65.0, 320.0, 0.0, 110.0, 270.0), l.free),
                f.gc(l.rotary_delta_stepper_alloc(65.0, 320.0, 2.0 * math.pi / 3.0, 110.0, 270.0), l.free),
                f.gc(l.winch_stepper_alloc(250.0, 250.0, 450.0), l.free),
            ]
            refs.extend(sks)
            return sks

        wps = [
            (0.0, 0.0, 50.0, 120.0),
            (25.0, -18.0, 62.0, 150.0),
            (-20.0, 22.0, 45.0, 150.0),
            (0.0, 0.0, 50.0, 130.0),
        ]
        _, histories, _ = self._assert_kin_parity(_build, wps, step_dist=0.002)
        for hs in histories:
            self.assertGreater(len(hs), 0)
            self.assertEqual(sum(h[3] for h in hs), 0)

    def test_polar_radius_and_angle_pi_wraparound_parity(self):
        """Test polar 'r' and 'a' across the +/-pi branch cut (both bare and wrapped by input_shaper)."""

        def _build(f, l, refs):
            sk_r = f.gc(l.polar_stepper_alloc(b"r"), l.free)
            sk_a = f.gc(l.polar_stepper_alloc(b"a"), l.free)
            orig_a2 = f.gc(l.polar_stepper_alloc(b"a"), l.free)
            sk_is_a = f.gc(l.input_shaper_alloc(), l.free)
            assert l.input_shaper_set_sk(sk_is_a, orig_a2) == 0
            ca = f.new("double[]", [0.5, 0.5])
            ct = f.new("double[]", [0.0, 0.008])
            assert l.input_shaper_set_shaper_params(sk_is_a, b"x", 2, ca, ct) == 0
            assert l.input_shaper_set_shaper_params(sk_is_a, b"y", 2, ca, ct) == 0
            refs.extend([sk_r, sk_a, orig_a2, sk_is_a])
            return [sk_r, sk_a, sk_is_a]

        # Start in Quadrant II (-40, +12, angle ~ +2.85 rad), cross -X axis (+pi/-pi) into
        # Quadrant III (-40, -15, angle ~ -2.78 rad), continue to (-35, -25), then wrap BACK
        # across -pi/+pi to (-40, +12)!
        wps = [
            (-40.0, 12.0, 0.0, 80.0),
            (-42.0, -15.0, 0.0, 80.0),
            (-35.0, -25.0, 0.0, 80.0),
            (-42.0, 15.0, 0.0, 80.0),
            (-40.0, 12.0, 0.0, 80.0),
        ]
        _, histories, cmd_pos = self._assert_kin_parity(_build, wps, step_dist=0.002)
        # Verify post_cb normalized angle commanded_pos back into [-pi, +pi]
        for ang_pos in (cmd_pos[1], cmd_pos[2]):
            self.assertGreaterEqual(ang_pos, -math.pi)
            self.assertLessEqual(ang_pos, math.pi)
        # Closed loop without winding around origin -> net angular & radial steps == 0!
        self.assertEqual(sum(h[3] for h in histories[0]), 0)
        self.assertEqual(sum(h[3] for h in histories[1]), 0)

    def test_dual_carriage_scale_offset_mirror_and_parked_parity(self):
        ffi, lib = self.active.ffi, self.active.lib
        base_x = ffi.gc(lib.cartesian_stepper_alloc(b"x"), lib.free)
        dc = ffi.gc(lib.dual_carriage_alloc(), lib.free)
        lib.dual_carriage_set_sk(dc, base_x)

        # Invalid axis returns -1
        self.assertEqual(lib.dual_carriage_set_transform(dc, b"z", 1.0, 0.0), -1)
        # Mirror mode: pos = -1.0 * x + 350.0
        self.assertEqual(lib.dual_carriage_set_transform(dc, b"x", -1.0, 350.0), 0)
        self.assertEqual(lib.itersolve_is_active_axis(dc, b"x"), 1)
        self.assertAlmostEqual(lib.itersolve_calc_position_from_coord(dc, 60.0, 10.0, 0.0), 290.0, places=12)
        # Parked mode: scale = 0.0 clears AF_X
        self.assertEqual(lib.dual_carriage_set_transform(dc, b"x", 0.0, 350.0), 0)
        self.assertEqual(lib.itersolve_is_active_axis(dc, b"x"), 0)

        def _build(f, l, refs):
            c_copy = f.gc(l.cartesian_stepper_alloc(b"x"), l.free)
            dc_copy = f.gc(l.dual_carriage_alloc(), l.free)
            l.dual_carriage_set_sk(dc_copy, c_copy)
            assert l.dual_carriage_set_transform(dc_copy, b"x", 1.0, 40.0) == 0

            c_mir = f.gc(l.corexy_stepper_alloc(b"+"), l.free)
            dc_mir = f.gc(l.dual_carriage_alloc(), l.free)
            l.dual_carriage_set_sk(dc_mir, c_mir)
            assert l.dual_carriage_set_transform(dc_mir, b"x", -1.0, 350.0) == 0
            assert l.dual_carriage_set_transform(dc_mir, b"y", 1.0, 0.0) == 0

            is_mir = f.gc(l.input_shaper_alloc(), l.free)
            assert l.input_shaper_set_sk(is_mir, dc_mir) == 0
            ca = f.new("double[]", [0.5, 0.5])
            ct = f.new("double[]", [0.0, 0.006])
            assert l.input_shaper_set_shaper_params(is_mir, b"x", 2, ca, ct) == 0
            assert l.input_shaper_set_shaper_params(is_mir, b"y", 2, ca, ct) == 0

            refs.extend([c_copy, dc_copy, c_mir, dc_mir, is_mir])
            return [dc_copy, is_mir, dc_mir]

        def _mid(_f, l, sks, pos):
            # Park X on dc_mir mid-stream and propagate via input_shaper_update_sk
            dc_mir = sks[2]
            is_mir = sks[1]
            assert l.dual_carriage_set_transform(dc_mir, b"x", 0.0, 350.0 - pos[0]) == 0
            l.input_shaper_update_sk(is_mir)
            l.itersolve_set_position(dc_mir, pos[0], pos[1], pos[2])
            l.itersolve_set_position(is_mir, pos[0], pos[1], pos[2])

        wps = [
            (50.0, 50.0, 0.0, 140.0),
            (90.0, 75.0, 0.0, 160.0),
            (120.0, 95.0, 0.0, 160.0),
            (80.0, 60.0, 0.0, 140.0),
        ]
        # Pass only [dc_copy, is_mir] to step generation while keeping dc_mir in closure
        holder: dict = {}

        def _build_two(f, l, refs):
            all_sks = _build(f, l, refs)
            holder["dc_mir"] = all_sks[2]
            return all_sks[:2]

        def _mid_two(f, l, sks, pos):
            _mid(f, l, [sks[0], sks[1], holder["dc_mir"]], pos)

        self._assert_kin_parity(_build_two, wps, mid_hook=_mid_two)


# ---------------------------------------------------------------------------
# 4. Full-Duplex `serialqueue` (`b'u'`) & 3-MCU `trdispatch` Parity
# ---------------------------------------------------------------------------


class _MockMcuPeer:
    """Lightweight Python mock MCU peer speaking Klipper VLQ + CRC16 + 0x7e framing."""

    def __init__(self, sock: socket.socket, *, drop_once_seq: int | None = None):
        self.sock = sock
        self.sock.settimeout(0.05)
        self.drop_once_seq = drop_once_seq
        self._dropped_already = False
        self.expected_seq = 1
        self.received_cmds: list[tuple] = []
        self.retransmit_syncs = 0
        self._cmd_cond = threading.Condition()
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def send_raw(self, data: bytes) -> None:
        with self._send_lock:
            self.sock.sendall(data)

    def send_response(self, u32_fields: list[int] | tuple[int, ...]) -> None:
        with self._send_lock:
            frame = build_mcu_frame(self.expected_seq, vlq_encode_u32s(u32_fields))
            self.sock.sendall(frame)

    def wait_for_cmd(self, predicate, timeout_s: float = 2.0) -> list[tuple]:
        deadline = time.monotonic() + timeout_s
        with self._cmd_cond:
            while True:
                matches = [c for c in self.received_cmds if predicate(c)]
                if matches:
                    return matches
                rem = deadline - time.monotonic()
                if rem <= 0:
                    raise AssertionError(f"Timed out waiting for MCU cmd; got {self.received_cmds}")
                self._cmd_cond.wait(timeout=min(0.05, rem))

    def _loop(self) -> None:
        buf = bytearray()
        while not self._stop.is_set():
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buf.extend(chunk)
            while buf:
                if buf[0] == MESSAGE_SYNC:
                    self.retransmit_syncs += 1
                    del buf[0]
                    continue
                if len(buf) < MESSAGE_MIN:
                    break
                flen = buf[MESSAGE_POS_LEN]
                if flen < MESSAGE_MIN or flen > MESSAGE_MAX:
                    # Resync to next 0x7e
                    idx = buf.find(bytes([MESSAGE_SYNC]))
                    if idx < 0:
                        buf.clear()
                        break
                    del buf[: idx + 1]
                    continue
                if len(buf) < flen:
                    break
                raw_frame = bytes(buf[:flen])
                del buf[:flen]
                want_crc = (raw_frame[flen - 3] << 8) | raw_frame[flen - 2]
                if raw_frame[flen - 1] != MESSAGE_SYNC or crc16_ccitt(raw_frame[: flen - 3]) != want_crc:
                    continue

                seq_nib = raw_frame[MESSAGE_POS_SEQ] & MESSAGE_SEQ_MASK
                if (
                    self.drop_once_seq is not None
                    and not self._dropped_already
                    and seq_nib == (self.drop_once_seq & MESSAGE_SEQ_MASK)
                ):
                    # Simulate packet loss by sending a duplicate 5-byte ACK for current expected_seq (NAK!)
                    self._dropped_already = True
                    self.send_raw(build_mcu_frame(self.expected_seq, b""))
                    continue

                if seq_nib == (self.expected_seq & MESSAGE_SEQ_MASK):
                    self.expected_seq += 1
                    payload = raw_frame[MESSAGE_HEADER_SIZE : flen - MESSAGE_TRAILER_SIZE]
                    cmds = decode_step_commands(payload)
                    with self._cmd_cond:
                        self.received_cmds.extend(cmds)
                        self._cmd_cond.notify_all()
                    for cmd in cmds:
                        if cmd[0] == "ping":
                            self.send_response([TAG_PONG_RESP, cmd[1] + 1000])
                    # Send 5-byte ACK for updated expected_seq
                    self.send_raw(build_mcu_frame(self.expected_seq, b""))
                else:
                    # Duplicate / out-of-order -> re-ACK current expected_seq
                    self.send_raw(build_mcu_frame(self.expected_seq, b""))

    def close(self) -> None:
        self._stop.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._thread.join(timeout=2.0)
        self.sock.close()


class TestSerialQueueAndTrDispatchParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.active, cls.ref = get_chelper_bundles()

    def _run_uart_protocol_scenario(self, bundle: ChelperBundle) -> dict:
        ffi, lib = bundle.ffi, bundle.lib
        quiet_cb = ffi.callback("void(const char *)", lambda _msg: None)
        lib.set_python_logging_callback(quiet_cb)
        host_sock, mcu_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        # Drop frame seq=2 once so duplicate-ACK NAK fast-retransmit fires!
        peer = _MockMcuPeer(mcu_sock, drop_once_seq=2)
        sq = lib.serialqueue_alloc(host_sock.fileno(), b"u", 0, b"uart_test")
        cq = lib.serialqueue_alloc_commandqueue()
        pulled: list[tuple[int, bytes, int]] = []
        pull_done = threading.Event()

        def _pull_worker():
            pqm = ffi.new("struct pull_queue_message *")
            while True:
                lib.serialqueue_pull(sq, pqm)
                if pqm.len < 0:
                    break
                raw_msg = bytes(ffi.buffer(pqm.msg, pqm.len)) if pqm.len > 0 else b""
                pulled.append((int(pqm.len), raw_msg, int(pqm.notify_id)))
                if len(pulled) >= 7:
                    pull_done.set()

        pull_th = threading.Thread(target=_pull_worker, daemon=True)
        pull_th.start()
        try:
            now = lib.get_monotonic()
            lib.serialqueue_set_wire_frequency(sq, 230400.0)
            lib.serialqueue_set_receive_window(sq, 192)
            lib.serialqueue_set_clock_est(sq, MCU_FREQ, now, 10_000_000)

            # Frame seq=1: PING(11) with notify_id=101
            p1 = vlq_encode_u32s([TAG_PING_CMD, 11])
            lib.serialqueue_send(sq, cq, ffi.from_buffer("uint8_t[]", bytearray(p1)), len(p1), 0, 0, 101)
            peer.wait_for_cmd(lambda c: c == ("ping", 11))
            time.sleep(0.003)

            # Inject 4 bytes of corrupted wire noise + 0x7e sync from MCU -> increments bytes_invalid by 5
            peer.send_raw(b"\xde\xad\xbe\xef" + bytes([MESSAGE_SYNC]))

            # Frame seq=2: PING(22) with notify_id=202 -> Mock MCU sends duplicate ACK (NAK) once,
            # triggering fast retransmit without waiting for RTO!
            p2 = vlq_encode_u32s([TAG_PING_CMD, 22])
            lib.serialqueue_send(
                sq, cq, ffi.from_buffer("uint8_t[]", bytearray(p2)), len(p2), 10_000_100, 10_000_200, 202
            )
            peer.wait_for_cmd(lambda c: c == ("ping", 22))

            # Frame seq=3: unsolicited MCU response + PING(33) with notify_id=303
            # (notify_id=303 only completes once the final 5-byte pure ACK has been read!)
            peer.send_response([TAG_PONG_RESP, 9999])
            p3 = vlq_encode_u32s([TAG_PING_CMD, 33])
            lib.serialqueue_send(sq, cq, ffi.from_buffer("uint8_t[]", bytearray(p3)), len(p3), 0, 0, 303)
            peer.wait_for_cmd(lambda c: c == ("ping", 33))

            self.assertTrue(pull_done.wait(timeout=2.0), f"Timed out waiting for pulled items: {pulled}")

            stats = _parse_sq_stats(bundle, sq)
            old_sent_buf = ffi.new("struct pull_queue_message[16]")
            old_recv_buf = ffi.new("struct pull_queue_message[16]")
            n_sent = lib.serialqueue_extract_old(sq, 1, old_sent_buf, 16)
            n_recv = lib.serialqueue_extract_old(sq, 0, old_recv_buf, 16)
            # Second call after atomic swap must return 0
            n_sent_after = lib.serialqueue_extract_old(sq, 1, old_sent_buf, 16)
        finally:
            lib.serialqueue_exit(sq)
            pull_th.join(timeout=2.0)
            lib.serialqueue_free_commandqueue(cq)
            lib.serialqueue_free(sq)
            peer.close()
            host_sock.close()
            lib.set_python_logging_callback(bundle.log_cb)

        notify_ids = sorted(nid for length, _raw, nid in pulled if length == 0 and nid != 0)
        pong_vals = []
        for length, raw, nid in pulled:
            if length > 0:
                self.assertEqual(nid, 0)
                payload = raw[MESSAGE_HEADER_SIZE : length - MESSAGE_TRAILER_SIZE]
                tag, pos = vlq_decode_one(payload, 0)
                val, pos = vlq_decode_one(payload, pos)
                self.assertEqual(pos, len(payload))
                pong_vals.append((tag, val))

        return {
            "received_cmds": peer.received_cmds,
            "retransmit_syncs": peer.retransmit_syncs,
            "notify_ids": notify_ids,
            "pong_vals": sorted(pong_vals),
            "stats": stats,
            "n_sent": n_sent,
            "n_recv": n_recv,
            "n_sent_after": n_sent_after,
        }

    def test_uart_full_duplex_send_pull_notify_nak_retransmit_stats_and_extract_old(self):
        expected_stat_keys = [
            "bytes_write",
            "bytes_read",
            "bytes_retransmit",
            "bytes_invalid",
            "send_seq",
            "receive_seq",
            "retransmit_seq",
            "srtt",
            "rttvar",
            "rto",
            "ready_bytes",
            "upcoming_bytes",
        ]
        res_act = self._run_uart_protocol_scenario(self.active)
        self.assertEqual(list(res_act["stats"].keys()), expected_stat_keys)
        self.assertEqual(res_act["received_cmds"], [("ping", 11), ("ping", 22), ("ping", 33)])
        self.assertEqual(res_act["notify_ids"], [101, 202, 303])
        self.assertEqual(
            res_act["pong_vals"],
            [(TAG_PONG_RESP, 1011), (TAG_PONG_RESP, 1022), (TAG_PONG_RESP, 1033), (TAG_PONG_RESP, 9999)],
        )
        self.assertGreater(int(res_act["stats"]["bytes_retransmit"]), 0)
        self.assertGreaterEqual(res_act["retransmit_syncs"], 1)
        self.assertEqual(int(res_act["stats"]["bytes_invalid"]), 5)
        self.assertEqual(int(res_act["stats"]["send_seq"]), 4)
        self.assertEqual(int(res_act["stats"]["receive_seq"]), 4)
        self.assertGreaterEqual(int(res_act["stats"]["retransmit_seq"]), 3)
        self.assertEqual(res_act["n_sent"], 3)
        self.assertEqual(res_act["n_recv"], 4)
        self.assertEqual(res_act["n_sent_after"], 0)

        if self.ref is not None:
            res_ref = self._run_uart_protocol_scenario(self.ref)
            for key in ("received_cmds", "notify_ids", "pong_vals", "n_sent", "n_recv", "n_sent_after"):
                self.assertEqual(res_act[key], res_ref[key], f"Mismatch on {key}")
            self.assertEqual(list(res_act["stats"].keys()), list(res_ref["stats"].keys()))
            for skey in ("bytes_write", "bytes_read", "bytes_retransmit", "bytes_invalid", "send_seq", "receive_seq"):
                self.assertEqual(res_act["stats"][skey], res_ref["stats"][skey], f"Stat {skey} differed")

    def _run_three_mcu_trdispatch_scenario(self, bundle: ChelperBundle) -> dict[str, list[tuple]]:
        ffi, lib = bundle.ffi, bundle.lib
        mcu_names = ("mcu", "nozzle_mcu", "leveling_mcu")
        trsync_oid = 7
        dispatch_reason = 4
        base_clock = 200_000_000
        expire_ticks = 3_600_000  # 50 ms @ 72 MHz
        min_extend_ticks = 720_000  # 10 ms @ 72 MHz

        peers: dict[str, _MockMcuPeer] = {}
        host_socks: list[socket.socket] = []
        sqs = []
        cqs = []
        tdms = []
        pull_threads: list[threading.Thread] = []

        td = ffi.gc(lib.trdispatch_alloc(), lib.free)
        now = lib.get_monotonic()
        try:
            for name in mcu_names:
                hs, ms = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
                host_socks.append(hs)
                peers[name] = _MockMcuPeer(ms)
                sq = lib.serialqueue_alloc(hs.fileno(), b"u", 0, name[:15].encode())
                cq = lib.serialqueue_alloc_commandqueue()
                lib.serialqueue_set_wire_frequency(sq, 230400.0)
                lib.serialqueue_set_clock_est(sq, MCU_FREQ, now, base_clock)
                sqs.append(sq)
                cqs.append(cq)

                tdm = ffi.gc(
                    lib.trdispatch_mcu_alloc(
                        td,
                        sq,
                        cq,
                        trsync_oid,
                        TAG_TRSYNC_SET_TIMEOUT,
                        TAG_TRSYNC_TRIGGER,
                        TAG_TRSYNC_STATE,
                    ),
                    lib.free,
                )
                lib.trdispatch_mcu_setup(
                    tdm, base_clock, base_clock + expire_ticks, expire_ticks, min_extend_ticks
                )
                tdms.append(tdm)

                def _drain_rx(sq_local):
                    pqm = ffi.new("struct pull_queue_message *")
                    while True:
                        lib.serialqueue_pull(sq_local, pqm)
                        if pqm.len < 0:
                            break

                th = threading.Thread(target=_drain_rx, args=(sq,), daemon=True)
                th.start()
                pull_threads.append(th)

            lib.trdispatch_start(td, dispatch_reason)

            # 1. Test 0001 unsigned underflow guard: clock slightly behind base_clock makes
            #    expire < expire_clock -> MUST NOT emit spurious backwards trsync_set_timeout!
            peers["mcu"].send_response([TAG_TRSYNC_STATE, trsync_oid, 1, 0, base_clock - 500_000])
            time.sleep(0.005)
            for name in mcu_names:
                self.assertEqual(peers[name].received_cmds, [])

            # 2. Advance `mcu` and `nozzle_mcu` to base_clock + 1,800,000 (+25 ms >= 10 ms min_extend_ticks)
            #    while `leveling_mcu` is still at base_clock:
            #    min_tdm is `leveling_mcu` (base_clock), next_min_time is base_clock + 1,800,000 ->
            #    `leveling_mcu` receives trsync_set_timeout(base_clock + 1,800,000 + expire_ticks)!
            peers["mcu"].send_response([TAG_TRSYNC_STATE, trsync_oid, 1, 0, base_clock + 1_800_000])
            peers["nozzle_mcu"].send_response([TAG_TRSYNC_STATE, trsync_oid, 1, 0, base_clock + 1_800_000])
            want_timeout = base_clock + 1_800_000 + expire_ticks
            peers["leveling_mcu"].wait_for_cmd(
                lambda c: c == ("trsync_set_timeout", trsync_oid, want_timeout)
            )

            # 3. Now `leveling_mcu` catches up to base_clock + 2,000,000 ->
            #    min_time rises to base_clock + 1,800,000, extending BOTH `mcu` and `nozzle_mcu`!
            peers["leveling_mcu"].send_response([TAG_TRSYNC_STATE, trsync_oid, 1, 0, base_clock + 2_000_000])
            peers["mcu"].wait_for_cmd(lambda c: c == ("trsync_set_timeout", trsync_oid, want_timeout))
            peers["nozzle_mcu"].wait_for_cmd(lambda c: c == ("trsync_set_timeout", trsync_oid, want_timeout))

            # 4. `nozzle_mcu` hits load-cell / endstop trigger (can_trigger=0)!
            #    `trdispatch` must broadcast `trsync_trigger` immediately to ALL 3 MCUs!
            peers["nozzle_mcu"].send_response([TAG_TRSYNC_STATE, trsync_oid, 0, 1, base_clock + 2_100_000])
            for name in mcu_names:
                peers[name].wait_for_cmd(lambda c: c == ("trsync_trigger", trsync_oid, dispatch_reason))

            # 5. Late `can_trigger=0` from `leveling_mcu` must be ignored (no duplicate trsync_trigger)
            peers["leveling_mcu"].send_response([TAG_TRSYNC_STATE, trsync_oid, 0, 2, base_clock + 2_200_000])
            time.sleep(0.005)

            lib.trdispatch_stop(td)
            return {name: list(peers[name].received_cmds) for name in mcu_names}
        finally:
            lib.trdispatch_stop(td)
            for sq in sqs:
                lib.serialqueue_exit(sq)
            for th in pull_threads:
                th.join(timeout=2.0)
            del tdms
            del td
            gc.collect()
            for cq, sq in zip(cqs, sqs):
                lib.serialqueue_free_commandqueue(cq)
                lib.serialqueue_free(sq)
            for peer in peers.values():
                peer.close()
            for hs in host_socks:
                hs.close()

    def test_three_mcu_trdispatch_timeout_extension_and_nozzle_trigger_broadcast(self):
        trace_act = self._run_three_mcu_trdispatch_scenario(self.active)
        expected_cmds = [
            ("trsync_set_timeout", 7, 200_000_000 + 1_800_000 + 3_600_000),
            ("trsync_trigger", 7, 4),
        ]
        for mcu_name in ("mcu", "nozzle_mcu", "leveling_mcu"):
            self.assertEqual(trace_act[mcu_name], expected_cmds, f"Unexpected cmds on {mcu_name}")

        if self.ref is not None:
            trace_ref = self._run_three_mcu_trdispatch_scenario(self.ref)
            self.assertEqual(trace_act, trace_ref)

    def test_serialqueue_multi_commandqueue_priority_and_clock_clamp_parity(self):
        """Verify multi-commandqueue req_clock priority ordering, BACKGROUND_PRIORITY_CLOCK,
        and 3<<29 min_clock overflow clamping.
        """
        bg_clock = 0x7FFFFFFF00000000  # BACKGROUND_PRIORITY_CLOCK

        def _run_prio(bundle: ChelperBundle) -> bytes:
            ffi, lib = bundle.ffi, bundle.lib
            with tempfile.NamedTemporaryFile(mode="wb") as fh:
                sq = lib.serialqueue_alloc(fh.fileno(), b"f", 0, b"prio_sq")
                cq_bg = lib.serialqueue_alloc_commandqueue()
                cq_far = lib.serialqueue_alloc_commandqueue()
                cq_hi = lib.serialqueue_alloc_commandqueue()
                cq_kick = lib.serialqueue_alloc_commandqueue()
                try:
                    # Hold ack_clock near 0 while queueing across multiple command_queues
                    now = lib.get_monotonic()
                    lib.serialqueue_set_clock_est(sq, 1000.0, now, 0)
                    hold_min = 100_000_000

                    m_bg = bytearray(vlq_encode_u32s([TAG_PING_CMD, 900]))
                    m_far = bytearray(vlq_encode_u32s([TAG_PING_CMD, 500]))
                    m_hi = bytearray(vlq_encode_u32s([TAG_PING_CMD, 100]))
                    m_kick = bytearray(vlq_encode_u32s([TAG_PING_CMD, 50]))

                    # 1. Queue BACKGROUND_PRIORITY_CLOCK message first on cq_bg
                    lib.serialqueue_send(
                        sq, cq_bg, ffi.from_buffer("uint8_t[]", m_bg), len(m_bg), hold_min, bg_clock, 0
                    )
                    # 2. Pass min_clock=0 with req_clock > (3<<29) + hold_min on cq_far:
                    #    serialqueue_send_batch must clamp min_clock up to req_clock - (3<<29) >= hold_min!
                    far_req = (3 << 29) + hold_min + 50_000_000
                    lib.serialqueue_send(
                        sq, cq_far, ffi.from_buffer("uint8_t[]", m_far), len(m_far), 0, far_req, 0
                    )
                    # 3. Queue higher-priority (lower req_clock) message on separate cq_hi
                    lib.serialqueue_send(
                        sq,
                        cq_hi,
                        ffi.from_buffer("uint8_t[]", m_hi),
                        len(m_hi),
                        hold_min,
                        hold_min + 10_000_000,
                        0,
                    )
                    time.sleep(0.002)
                    self.assertEqual(_parse_sq_stats(bundle, sq)["bytes_write"], "0")

                    # Release barrier and wake bg thread deterministically via empty cq_kick (min_clock=0)
                    lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 1 << 50)
                    lib.serialqueue_send(
                        sq, cq_kick, ffi.from_buffer("uint8_t[]", m_kick), len(m_kick), 0, 1000, 0
                    )
                    _wait_sq_drained(bundle, sq)
                finally:
                    lib.serialqueue_exit(sq)
                    lib.serialqueue_free(sq)
                    lib.serialqueue_free_commandqueue(cq_bg)
                    lib.serialqueue_free_commandqueue(cq_far)
                    lib.serialqueue_free_commandqueue(cq_hi)
                    lib.serialqueue_free_commandqueue(cq_kick)
                return pathlib.Path(fh.name).read_bytes()

        raw_act = _run_prio(self.active)
        frames = parse_wire_frames(raw_act)
        cmds = [c for _s, p in frames for c in decode_step_commands(p)]
        # Exact req_clock priority order across cq_kick (1000), cq_hi (110M), cq_bg (3<<29+150M), cq_bg (BG)!
        self.assertEqual(cmds, [("ping", 50), ("ping", 100), ("ping", 500), ("ping", 900)])

        if self.ref is not None:
            raw_ref = _run_prio(self.ref)
            self.assertEqual(raw_act, raw_ref)


# ---------------------------------------------------------------------------
# 5. Step-Gen Throughput Micro-Benchmark (`--bench` for live Cortex-A7 CPU1)
# ---------------------------------------------------------------------------


def run_stepgen_benchmark(num_moves: int = 10_000, bundle: ChelperBundle | None = None) -> dict[str, float | int | str]:
    """Measure `steppersyncmgr_gen_steps` over `num_moves` trapezoidal moves across
    K2 Plus 5-stepper topology: ShapedCoreXY (X+Y) + ExtruderPA + 2x Z steppers.
    """
    if bundle is None:
        bundle, _ = get_chelper_bundles()
    shaper_defs = importlib.import_module("extras.shaper_defs")
    ffi, lib = bundle.ffi, bundle.lib

    ax_mzv, tx_mzv = shaper_defs.get_mzv_shaper(54.8, 0.1)
    ay_2hei, ty_2hei = shaper_defs.get_2hump_ei_shaper(45.4, 0.1)
    c_ax = ffi.new("double[]", ax_mzv)
    c_tx = ffi.new("double[]", tx_mzv)
    c_ay = ffi.new("double[]", ay_2hei)
    c_ty = ffi.new("double[]", ty_2hei)

    # Precompute deterministic 10,000-move high-speed CoreXY gyroid + Z-mesh + ExtruderPA table
    # outside the timed CFFI section so Python trig doesn't dominate C/Rust step-gen timing.
    xyze_moves = []
    x, y, z, e = 175.0, 175.0, 0.20, 0.0
    t = 1.000
    for i in range(num_moves):
        ang = i * 0.21
        r = 75.0 + 12.0 * math.sin(i * 0.07)
        nx = 175.0 + r * math.cos(ang)
        ny = 175.0 + r * math.sin(ang)
        nz = 0.20 + 0.05 * math.sin(i * 0.03)
        dx, dy, dz = nx - x, ny - y, nz - z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        rx, ry, rz = dx / dist, dy / dist, dz / dist
        accel = 20000.0
        start_v = 180.0
        cruise_v = 320.0
        max_acc_d = 0.35 * dist
        t_acc = (cruise_v - start_v) / accel
        d_acc = start_v * t_acc + 0.5 * accel * t_acc * t_acc
        if d_acc > max_acc_d:
            t_acc = (-start_v + math.sqrt(start_v * start_v + 2.0 * accel * max_acc_d)) / accel
            cruise_v = start_v + accel * t_acc
            d_acc = start_v * t_acc + 0.5 * accel * t_acc * t_acc
        d_dec = cruise_v * t_acc - 0.5 * accel * t_acc * t_acc
        cd = max(1e-6, dist - d_acc - d_dec)
        ct = cd / cruise_v
        actual_d = d_acc + cd + d_dec
        er = 0.032
        xyze_moves.append((t, t_acc, ct, x, y, z, e, rx, ry, rz, start_v, cruise_v, accel, er))
        x += rx * actual_d
        y += ry * actual_d
        z += rz * actual_d
        e += er * actual_d
        t += 2.0 * t_acc + ct

    tq_xyz = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    tq_e = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    ssm = ffi.gc(lib.steppersyncmgr_alloc(), lib.steppersyncmgr_free)

    orig_x = ffi.gc(lib.corexy_stepper_alloc(b"+"), lib.free)
    orig_y = ffi.gc(lib.corexy_stepper_alloc(b"-"), lib.free)
    sk_x = ffi.gc(lib.input_shaper_alloc(), lib.free)
    sk_y = ffi.gc(lib.input_shaper_alloc(), lib.free)
    assert lib.input_shaper_set_sk(sk_x, orig_x) == 0
    assert lib.input_shaper_set_sk(sk_y, orig_y) == 0
    for sk_xy in (sk_x, sk_y):
        assert lib.input_shaper_set_shaper_params(sk_xy, b"x", len(ax_mzv), c_ax, c_tx) == 0
        assert lib.input_shaper_set_shaper_params(sk_xy, b"y", len(ay_2hei), c_ay, c_ty) == 0

    sk_z0 = ffi.gc(lib.cartesian_stepper_alloc(b"z"), lib.free)
    sk_z1 = ffi.gc(lib.cartesian_stepper_alloc(b"z"), lib.free)
    sk_e = ffi.gc(lib.extruder_stepper_alloc(), lib.extruder_stepper_free)
    lib.extruder_set_pressure_advance(sk_e, 0.0, 0.045, 0.040)

    lib.itersolve_set_trapq(sk_x, tq_xyz, 40.0 / 3200.0)
    lib.itersolve_set_trapq(sk_y, tq_xyz, 40.0 / 3200.0)
    lib.itersolve_set_trapq(sk_z0, tq_xyz, 8.0 / 3200.0)
    lib.itersolve_set_trapq(sk_z1, tq_xyz, 8.0 / 3200.0)
    lib.itersolve_set_trapq(sk_e, tq_e, 6.9 / 3200.0)

    for sk in (sk_x, sk_y, sk_z0, sk_z1):
        lib.itersolve_set_position(sk, 175.0, 175.0, 0.20)
    lib.itersolve_set_position(sk_e, 0.0, 0.0, 0.0)

    kin_delay = max(
        lib.itersolve_get_gen_steps_pre_active(sk_x),
        lib.itersolve_get_gen_steps_post_active(sk_x),
        lib.itersolve_get_gen_steps_pre_active(sk_e),
        lib.itersolve_get_gen_steps_post_active(sk_e),
    )

    with open(os.devnull, "wb") as devnull_fh:
        sq = lib.serialqueue_alloc(devnull_fh.fileno(), b"f", 0, b"bench_mcu")
        lib.serialqueue_set_clock_est(sq, 1e12, 0.0, 1 << 50)
        try:
            ss = lib.steppersyncmgr_alloc_steppersync(ssm)
            sc_all = []
            for oid, (sname, sk) in enumerate(
                (
                    (b"stepper_x", sk_x),
                    (b"stepper_y", sk_y),
                    (b"stepper_z", sk_z0),
                    (b"stepper_z1", sk_z1),
                    (b"extruder", sk_e),
                ),
                start=1,
            ):
                se = lib.steppersync_alloc_syncemitter(ss, sname, 1)
                sc = lib.syncemitter_get_stepcompress(se)
                lib.stepcompress_fill(sc, oid, 1800, TAG_QUEUE_STEP, TAG_SET_NEXT_STEP_DIR)
                lib.syncemitter_set_stepper_kinematics(se, sk)
                sc_all.append(sc)

            lib.steppersync_setup_movequeue(ss, sq, 2048)
            lib.steppersync_set_time(ss, 0.0, MCU_FREQ)
            for sc in sc_all:
                assert lib.stepcompress_reset(sc, 0) == 0

            trapq_append = lib.trapq_append
            trapq_finalize = lib.trapq_finalize_moves
            gen_steps = lib.steppersyncmgr_gen_steps
            null_ptr = ffi.NULL

            last_sg = 0.0
            gen_steps_s = 0.0
            t_wall_start = time.perf_counter()

            # Stream in realistic 50ms batches matching PrinterMotionQueuing
            for idx, m in enumerate(xyze_moves, start=1):
                mt, t_acc, ct, sx, sy, sz, se_pos, rx, ry, rz, sv, cv, acc, er = m
                trapq_append(tq_xyz, mt, t_acc, ct, t_acc, sx, sy, sz, rx, ry, rz, sv, cv, acc)
                trapq_append(
                    tq_e, mt, t_acc, ct, t_acc, se_pos, 0.0, 0.0, 1.0, 1.0, 0.0, sv * er, cv * er, acc * er
                )
                q_end = mt + 2.0 * t_acc + ct
                if idx % 32 == 0 and (q_end - 2.2 * kin_delay) > (last_sg + 0.050):
                    sg_t = q_end - 2.2 * kin_delay
                    fl_t = max(0.0, sg_t - 0.050)
                    tg0 = time.perf_counter()
                    failed = gen_steps(ssm, fl_t, sg_t, 0.0)
                    gen_steps_s += time.perf_counter() - tg0
                    assert failed == null_ptr
                    last_sg = sg_t
                    free_t = max(0.0, sg_t - kin_delay - 0.005)
                    trapq_finalize(tq_xyz, free_t, 0.0)
                    trapq_finalize(tq_e, free_t, 0.0)

            final_t = t + kin_delay + 0.300
            tg0 = time.perf_counter()
            failed = gen_steps(ssm, final_t, final_t, 0.0)
            gen_steps_s += time.perf_counter() - tg0
            assert failed == null_ptr
            total_wall_s = time.perf_counter() - t_wall_start
            _wait_sq_drained(bundle, sq)

            # Sum exact generated step pulses & queue_step commands from history
            end_clk = int((final_t + 1.0) * MCU_FREQ)
            total_steps = 0
            total_cmds = 0
            for sc in sc_all:
                h = _extract_history_steps(bundle, sc, 0, end_clk, max_items=65536)
                total_cmds += len(h)
                total_steps += sum(abs(item[3]) for item in h)
        finally:
            lib.serialqueue_exit(sq)
            lib.serialqueue_free(sq)

    return {
        "label": bundle.label,
        "so_path": str(bundle.so_path or ""),
        "moves": num_moves,
        "print_duration_s": round(t - 1.0, 3),
        "gen_steps_ms": gen_steps_s * 1000.0,
        "total_wall_ms": total_wall_s * 1000.0,
        "us_per_move": (gen_steps_s * 1e6) / max(1, num_moves),
        "moves_per_sec": num_moves / max(1e-9, gen_steps_s),
        "total_steps": total_steps,
        "queue_step_cmds": total_cmds,
        "steps_per_sec": total_steps / max(1e-9, gen_steps_s),
    }


class TestStepGenBenchmarkSmoke(unittest.TestCase):
    def test_benchmark_helper_smoke(self):
        metrics = run_stepgen_benchmark(num_moves=250)
        self.assertEqual(metrics["moves"], 250)
        self.assertGreater(int(metrics["total_steps"]), 10_000)
        self.assertGreater(int(metrics["queue_step_cmds"]), 100)
        self.assertGreater(float(metrics["steps_per_sec"]), 10_000.0)


def _run_cli_bench(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description="K2chelper steppersyncmgr_gen_steps micro-benchmark")
    ap.add_argument("--bench", action="store_true", help="Run 10,000-move 5-stepper step-gen benchmark")
    ap.add_argument("--moves", type=int, default=10_000, help="Number of trapezoidal moves (default: 10000)")
    ap.add_argument("--compare-ref", action="store_true", help="Also benchmark reference C c_helper.so if available")
    args = ap.parse_args(argv)

    active, ref = get_chelper_bundles()
    # Short warmup run
    run_stepgen_benchmark(num_moves=min(500, args.moves), bundle=active)
    m = run_stepgen_benchmark(num_moves=args.moves, bundle=active)

    print("k2chelper step-gen benchmark (ShapedCoreXY X+Y + ExtruderPA + 2xZ)")
    print(f"  library:          {m['so_path']}")
    print(f"  trapezoid moves:  {m['moves']:,} ({m['print_duration_s']:.2f}s simulated print time)")
    print(f"  total steps:      {m['total_steps']:,} across {m['queue_step_cmds']:,} queue_step commands")
    print(f"  gen_steps time:   {m['gen_steps_ms']:.2f} ms ({m['us_per_move']:.2f} us/move)")
    print(f"  total CFFI wall:  {m['total_wall_ms']:.2f} ms")
    print(f"  throughput:       {m['steps_per_sec']:,.0f} steps/sec | {m['moves_per_sec']:,.0f} moves/sec")

    if args.compare_ref and ref is not None:
        run_stepgen_benchmark(num_moves=min(500, args.moves), bundle=ref)
        mr = run_stepgen_benchmark(num_moves=args.moves, bundle=ref)
        speedup = float(mr["gen_steps_ms"]) / max(1e-9, float(m["gen_steps_ms"]))
        print(
            f"  ref_c gen_steps:  {mr['gen_steps_ms']:.2f} ms ({mr['steps_per_sec']:,.0f} steps/sec) "
            f"-> {speedup:.2f}x"
        )
    return 0


if __name__ == "__main__":
    if "--bench" in sys.argv:
        raise SystemExit(_run_cli_bench(sys.argv[1:]))
    unittest.main()
