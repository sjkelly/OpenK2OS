# _native.py — CFFI loader and fast-path wrappers for libk2prtouch.so
#
# Part of K2-OpenKlipper / K2-PRTouch.
# Distributed under the GNU GPLv3 license.
"""Optional CFFI fast-path bindings to the `k2prtouch` Rust shared library.

Search order for `libk2prtouch.so`:
  1. `K2PRTOUCH_LIB` environment variable (if set)
  2. `/opt/k2-openklipper/k2prtouch/libk2prtouch.so`
  3. Sibling directories relative to `prtouch_open/`
  4. Cargo `target/{release,debug}/libk2prtouch.so` in workspace root

Set `OKL_DISABLE_PRTOUCH_NATIVE=1` to bypass native dispatch and run the
pure-Python reference implementations (useful for side-by-side parity tests).
"""

import logging
import os
import pathlib
import struct
import threading

_CDEF = """
    uint32_t k2prtouch_abi_version(void);

    int32_t k2prtouch_unzip_data(
        const char *blob_ptr,
        size_t blob_len,
        int32_t signed_flag,
        int64_t *out_i64_ptr,
        size_t out_cap
    );

    int32_t k2prtouch_cal_offset(
        size_t s_count,
        const double *flat_in,
        size_t flat_in_len,
        const size_t *ch_lens,
        double lft_k1,
        size_t cut_len,
        double *out_vals,
        size_t out_vals_cap,
        size_t *out_vals_len,
        double *flat_tmp_out,
        size_t flat_tmp_cap,
        size_t *tmp_out_lens
    );

    int32_t k2prtouch_cal_filter(
        size_t s_count,
        const double *flat_in,
        size_t flat_in_len,
        const size_t *ch_lens,
        double hft_hz,
        double lft_k1,
        size_t cut_len,
        double *out_vals,
        size_t out_vals_cap,
        size_t *out_vals_len,
        double *flat_tmp_out,
        size_t flat_tmp_cap,
        size_t *tmp_out_lens
    );

    int32_t k2prtouch_check_trigger(
        int32_t arg_index,
        const double *fit_ptr,
        size_t fit_len,
        const double *unfit_ptr,
        size_t unfit_len,
        size_t pi_count,
        double lft_k1_oft,
        double min_hold,
        double max_hold
    );

    int32_t k2prtouch_extract_lis2dw(
        const char *concat_data,
        size_t concat_len,
        const size_t *block_lens,
        const uint16_t *sequences,
        size_t num_blocks,
        int64_t last_sequence,
        const int32_t *axes_pos,
        const double *axes_scale,
        double time_base,
        double chip_base,
        double inv_freq,
        double *out_samples_f64,
        size_t out_max_samples,
        int64_t *out_last_chip_clock
    );
"""

_EXPECTED_ABI_VERSION = 1
_DISABLED_TRUTHY = frozenset(("1", "true", "True", "TRUE", "yes", "Yes", "YES"))
_QUAD_STRUCT = struct.Struct("=dddd")

_ENV_OBJ = os.environ
_ENV_DATA = getattr(_ENV_OBJ, "_data", None)
if isinstance(_ENV_DATA, dict):
    _encodekey = getattr(_ENV_OBJ, "encodekey", None)
    _ENV_KEY = (
        b"OKL_DISABLE_PRTOUCH_NATIVE"
        if _encodekey is not None and isinstance(_encodekey("X"), bytes)
        else "OKL_DISABLE_PRTOUCH_NATIVE"
    )
else:
    _ENV_DATA = None
    _ENV_KEY = "OKL_DISABLE_PRTOUCH_NATIVE"

_FFI = None
_LIB = None
_LIB_PATH = None
_LOAD_ATTEMPTED = False
_LOAD_LOCK = threading.Lock()
_TLS = threading.local()


def _is_env_disabled():
    if _ENV_DATA is not None and os.environ is _ENV_OBJ:
        if _ENV_KEY not in _ENV_DATA:
            return False
    val = os.environ.get("OKL_DISABLE_PRTOUCH_NATIVE")
    return val is not None and val in _DISABLED_TRUTHY


def _candidate_paths():
    env_path = os.environ.get("K2PRTOUCH_LIB")
    if env_path:
        return [pathlib.Path(env_path)]

    here = pathlib.Path(__file__).resolve().parent
    candidates = [
        pathlib.Path("/opt/k2-openklipper/k2prtouch/libk2prtouch.so"),
        here / "libk2prtouch.so",
    ]

    # Sibling dirs (`../k2prtouch/libk2prtouch.so`, `../../k2prtouch/libk2prtouch.so`, etc.)
    for parent in list(here.parents)[:4]:
        candidates.append(parent / "k2prtouch" / "libk2prtouch.so")

    # Workspace Cargo target/{release,debug}/libk2prtouch.so
    roots = list(here.parents)[:4] + [pathlib.Path.cwd()]
    for root in roots:
        candidates.append(root / "target" / "release" / "libk2prtouch.so")
        candidates.append(root / "target" / "debug" / "libk2prtouch.so")

    seen = set()
    unique = []
    for p in candidates:
        key = str(p)
        if key not in seen:
            seen.add(key)
            unique.append(p)
    return unique


def _ensure_loaded():
    global _FFI, _LIB, _LIB_PATH, _LOAD_ATTEMPTED
    if _LOAD_ATTEMPTED:
        return _LIB
    with _LOAD_LOCK:
        if _LOAD_ATTEMPTED:
            return _LIB
        _LOAD_ATTEMPTED = True
        try:
            import cffi
        except ImportError:
            logging.debug("k2prtouch native disabled: python cffi not installed")
            return None

        ffi = cffi.FFI()
        ffi.cdef(_CDEF)

        for cand in _candidate_paths():
            if not cand.is_file():
                continue
            try:
                lib = ffi.dlopen(str(cand))
                ver = int(lib.k2prtouch_abi_version())
                if ver != _EXPECTED_ABI_VERSION:
                    logging.warning(
                        "k2prtouch ABI mismatch in %s: got %d, expected %d",
                        cand, ver, _EXPECTED_ABI_VERSION,
                    )
                    continue
                _FFI = ffi
                _LIB = lib
                _LIB_PATH = str(cand)
                logging.debug("k2prtouch native accelerator loaded from %s", _LIB_PATH)
                return _LIB
            except Exception as exc:
                logging.debug("k2prtouch dlopen(%s) failed: %s", cand, exc)

        return None


def reload_native():
    """Force re-discovery of `libk2prtouch.so` (used by test harnesses)."""
    global _FFI, _LIB, _LIB_PATH, _LOAD_ATTEMPTED, _TLS
    with _LOAD_LOCK:
        _FFI = None
        _LIB = None
        _LIB_PATH = None
        _LOAD_ATTEMPTED = False
        _TLS = threading.local()
    if not _is_env_disabled():
        _ensure_loaded()
    return is_available()


def is_available():
    """Return True when `libk2prtouch.so` is loaded and not disabled via env."""
    if _is_env_disabled():
        return False
    if _LIB is not None:
        return True
    if not _LOAD_ATTEMPTED:
        return _ensure_loaded() is not None
    return False


def loaded_path():
    """Return filesystem path of the loaded `libk2prtouch.so`, or None."""
    return _LIB_PATH if is_available() else None


class _Scratch:
    __slots__ = (
        "ffi",
        "unzip_out",
        "flat_in",
        "ch_lens",
        "out_vals",
        "out_vals_len",
        "flat_tmp",
        "tmp_lens",
        "fit_buf",
        "lis_lens",
        "lis_seqs",
        "lis_pos",
        "lis_scale",
        "lis_out",
        "lis_clk",
    )

    def __init__(self, ffi):
        self.ffi = ffi
        self.unzip_out = ffi.new("int64_t[256]")
        self.flat_in = ffi.new("double[1024]")
        self.ch_lens = ffi.new("size_t[4]")
        self.out_vals = ffi.new("double[256]")
        self.out_vals_len = ffi.new("size_t[1]")
        self.flat_tmp = ffi.new("double[1024]")
        self.tmp_lens = ffi.new("size_t[4]")
        self.fit_buf = ffi.new("double[256]")
        self.lis_lens = ffi.new("size_t[64]")
        self.lis_seqs = ffi.new("uint16_t[64]")
        self.lis_pos = ffi.new("int32_t[3]")
        self.lis_scale = ffi.new("double[3]")
        self.lis_out = ffi.new("double[2048]")  # 512 samples * 4 doubles
        self.lis_clk = ffi.new("int64_t[1]")


def _get_scratch():
    scratch = getattr(_TLS, "scratch", None)
    if scratch is None or scratch.ffi is not _FFI:
        scratch = _Scratch(_FFI)
        _TLS.scratch = scratch
    return scratch


# Eagerly load at import unless explicitly disabled via environment.
if not _is_env_disabled():
    _ensure_loaded()


# ---------------------------------------------------------------------------
# Fast-path wrappers
# ---------------------------------------------------------------------------

def unzip_data(blob, signed=True):
    """Decode PRTouch `ticks=` / `datas=` payload via `k2prtouch_unzip_data`.

    Returns `(count, values)` on success, or `(rc, None)` with `rc < 0` on
    truncated header (`-1`) / truncated payload (`-2`) so `zip.py` can raise
    the exact `ValueError` message.
    """
    if not blob:
        return 0, []

    ffi = _FFI
    lib = _LIB
    sc = _get_scratch()
    blob_len = len(blob)
    if isinstance(blob, bytes):
        buf = blob
    else:
        buf = ffi.from_buffer(blob)

    rc = lib.k2prtouch_unzip_data(
        buf, blob_len, 1 if signed else 0, sc.unzip_out, 256
    )
    if rc < 0:
        return rc, None
    if rc == 0:
        return 0, []
    return rc, ffi.unpack(sc.unzip_out, rc)


def _run_filter(is_bandpass, s_count, valss, hft_hz, lft_k1, cut_len):
    if s_count < 0 or s_count > 4 or cut_len < 0 or len(valss) < s_count:
        return None
    if s_count == 0:
        return [], [[], [], [], []]

    ffi = _FFI
    lib = _LIB
    sc = _get_scratch()

    total_in = 0
    max_len = 0
    ch_lens = sc.ch_lens
    for i in range(s_count):
        n = len(valss[i])
        ch_lens[i] = n
        total_in += n
        if n > max_len:
            max_len = n

    flat_in = sc.flat_in if total_in <= 1024 else ffi.new("double[]", max(total_in, 1))
    off = 0
    for i in range(s_count):
        ch = valss[i]
        n = len(ch)
        if n:
            flat_in[off:off + n] = ch
            off += n

    out_cap = max(max_len, 1)
    out_vals = sc.out_vals if out_cap <= 256 else ffi.new("double[]", out_cap)
    tmp_cap = max(total_in, 1)
    flat_tmp = sc.flat_tmp if tmp_cap <= 1024 else ffi.new("double[]", tmp_cap)

    if is_bandpass:
        rc = lib.k2prtouch_cal_filter(
            s_count,
            flat_in,
            total_in,
            ch_lens,
            float(hft_hz),
            float(lft_k1),
            cut_len,
            out_vals,
            out_cap,
            sc.out_vals_len,
            flat_tmp,
            tmp_cap,
            sc.tmp_lens,
        )
    else:
        rc = lib.k2prtouch_cal_offset(
            s_count,
            flat_in,
            total_in,
            ch_lens,
            float(lft_k1),
            cut_len,
            out_vals,
            out_cap,
            sc.out_vals_len,
            flat_tmp,
            tmp_cap,
            sc.tmp_lens,
        )

    if rc != 0:
        return None

    out_len = sc.out_vals_len[0]
    py_out = ffi.unpack(out_vals, out_len) if out_len else []

    if s_count == 1 and out_len:
        return py_out, [py_out.copy(), [], [], []]

    tmp_vals = [[], [], [], []]
    t_off = 0
    for i in range(s_count):
        t_len = sc.tmp_lens[i]
        if t_len:
            tmp_vals[i] = ffi.unpack(flat_tmp + t_off, t_len)
            t_off += t_len

    return py_out, tmp_vals


def cal_offset_by_vals(s_count, valss, lft_k1, cut_len):
    return _run_filter(False, s_count, valss, 0.0, lft_k1, cut_len)


def cal_filter_by_vals(s_count, valss, hft_hz, lft_k1, cut_len):
    return _run_filter(True, s_count, valss, hft_hz, lft_k1, cut_len)


def check_trigger(arg_index, fit_vals, _unfit_vals, pi_count, lft_k1_oft, min_hold, max_hold):
    """Run the 9-rule contact-detection cascade via `k2prtouch_check_trigger`.

    Returns `(triggered, reason)` or `None` if parameters require fallback.
    """
    if pi_count < 4:
        return None

    ffi = _FFI
    lib = _LIB
    sc = _get_scratch()

    fit_len = len(fit_vals)
    if fit_len == 0:
        fit_ptr = ffi.NULL
    elif fit_len <= 256:
        fit_ptr = sc.fit_buf
        fit_ptr[0:fit_len] = fit_vals
    else:
        fit_ptr = ffi.new("double[]", fit_vals)

    rc = lib.k2prtouch_check_trigger(
        int(arg_index),
        fit_ptr,
        fit_len,
        ffi.NULL,
        0,
        int(pi_count),
        float(lft_k1_oft),
        float(min_hold),
        float(max_hold),
    )
    if rc == 0:
        return False, None
    if rc == 1:
        return True, "out_max_hold"
    if rc == 2:
        return True, "fit_all_rules"
    return None


def extract_lis2dw_samples(raw_samples, axes_map, last_sequence, clock_sync):
    """Unpack a batch of `lis2dw_data` frames via `k2prtouch_extract_lis2dw`.

    Preserves exact `clock_sync.get_time_translation()` and
    `clock_sync.set_last_chip_clock(...)` call ordering.
    """
    (x_pos, x_scale), (y_pos, y_scale), (z_pos, z_scale) = axes_map
    time_base, chip_base, inv_freq = clock_sync.get_time_translation()

    num_blocks = len(raw_samples)
    if num_blocks == 0:
        clock_sync.set_last_chip_clock(0)
        return []

    ffi = _FFI
    lib = _LIB
    sc = _get_scratch()

    lens_buf = sc.lis_lens if num_blocks <= 64 else ffi.new("size_t[]", num_blocks)
    seqs_buf = sc.lis_seqs if num_blocks <= 64 else ffi.new("uint16_t[]", num_blocks)

    chunks = []
    total_samples = 0
    for idx, params in enumerate(raw_samples):
        d = params["data"]
        if not isinstance(d, (bytes, bytearray)):
            d = bytes(d)
        blen = len(d)
        chunks.append(d)
        lens_buf[idx] = blen
        seqs_buf[idx] = params["sequence"] & 0xffff
        total_samples += blen // 6

    concat_bytes = b"".join(chunks)

    pos_buf = sc.lis_pos
    pos_buf[0] = x_pos
    pos_buf[1] = y_pos
    pos_buf[2] = z_pos

    scale_buf = sc.lis_scale
    scale_buf[0] = x_scale
    scale_buf[1] = y_scale
    scale_buf[2] = z_scale

    max_samples = max(total_samples, 1)
    out_buf = (
        sc.lis_out
        if max_samples <= 512
        else ffi.new("double[]", max_samples * 4)
    )

    rc = lib.k2prtouch_extract_lis2dw(
        concat_bytes,
        len(concat_bytes),
        lens_buf,
        seqs_buf,
        num_blocks,
        int(last_sequence),
        pos_buf,
        scale_buf,
        float(time_base),
        float(chip_base),
        float(inv_freq),
        out_buf,
        max_samples,
        sc.lis_clk,
    )
    if rc < 0:
        return None

    clock_sync.set_last_chip_clock(int(sc.lis_clk[0]))
    if rc == 0:
        return []
    return list(_QUAD_STRUCT.iter_unpack(ffi.buffer(out_buf, rc * 32)))
