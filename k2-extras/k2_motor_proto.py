# k2_motor_proto.py - frame parsing and fault decoding for the K2's RS485
# closed-loop motor controllers (and the CFS, which shares the framing).
#
# Pure functions with no Klipper imports, so k2_motor_bus, hark_safety and
# the offline tests can all use them. This is not a config section.
#
# Reply frame (motor controllers and CFS):
#   f7 | addr | len | status | func | payload... | crc8
#     - len    = bytes after the len byte (status + func + payload + crc), so
#                a valid reply has len >= 3
#     - status = latch bits on a motor reply: 0x01 stall, 0x02 error,
#                0x04 warning. A motor with a latched fault answers 02 0c ...
#                (the CFS uses this byte for its own status codes instead)
#     - func   = echo of the request's function byte (payload[1] of the
#                request we build)
#     - crc8   = poly 0x07 over [len, status, func, payload...]
# Requests use the same layout; the status byte is 0x00 (motors) or 0xff
# (most CFS commands).
#
# Protection reply (request 00 0c 0b): payload = error_code (uint32 LE) +
# warning_code (uint32 LE), one bit per protection, labels below.
#
# Portions adapted from Jacob10383's K2 Plus custom firmware
# (https://github.com/Jacob10383/k2-plus-custom-firmware,
# extras/motor_control.py motor_fault_decoder, parse_response_frame and
# is_near_zero_calibration_value, and extras/serial_485.py
# check_485_frame_crc and _matches_response), GPLv3.
#
# Copyright (C) 2026  Hark Tech
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import struct

PACK_HEAD = 0xf7
PACK_LEN_MIN = 3        # status + func + crc
BROADCAST_ADDRS = (0xfe, 0xff)
# Motor controllers answer from 0x81..0x8f (addr = 0x81 + DIR + 2 * STEP
# latched at wake); the CFS boxes from 0x01..0x04.
MOTOR_ADDRS = range(0x81, 0x90)

FUNC_ENCODER_CALIBRATE = 0x03
FUNC_ELEC_OFFSET_CALIBRATE = 0x04
FUNC_SYS_PARAM = 0x06
FUNC_GET = 0x08
FUNC_PROTECTION = 0x0c
FUNC_READ_ADDR = 0x0e
FUNC_STALL_MODE = 0x11

# Calibration reply status codes (from mot2_002_081 / Jacob10383 motor_control)
CALIBRATION_OK_OFFSET = 0x01
CALIBRATION_OK_ENCODER = 0x0c
CALIBRATION_PROGRESS_ENCODER = 0xc0

# Sub-commands for FUNC_SYS_PARAM (0x06, RAM-only; reverts on power cycle).
# Opcode 0x07 (flash write/save) is intentionally not implemented.
SYS_PARAM_WRITE = 0x01
SYS_PARAM_READ = 0x02
SYS_PARAM_APPLY = 0x03
SYS_PARAM_UNREADABLE = 0xaf
SYS_PARAM_APPLY_PAYLOAD = (0x00, FUNC_SYS_PARAM, SYS_PARAM_APPLY)

# Indices for FUNC_GET, each a float32 reply (seen on 0x82 during stock
# homing; the units are the controller's: radians for position)
GET_POSITION = 0x05
GET_SPEED = 0x06
GET_ID = 0x07
GET_IQ = 0x08
# Motor MCU temperature, deg C
GET_MCU_TEMP = 0x11
GET_LABELS = {GET_POSITION: 'position', GET_SPEED: 'speed', GET_ID: 'id',
              GET_IQ: 'iq', GET_MCU_TEMP: 'mcu_temp'}
# Motor firmware limit (protection_param_mcu_temp_max, 0xbe)
MCU_TEMP_MAX = 115.

FRAME_STATUS_STALL = 0x01
FRAME_STATUS_ERROR = 0x02
FRAME_STATUS_WARNING = 0x04
FRAME_STATUS_KNOWN = (FRAME_STATUS_STALL | FRAME_STATUS_ERROR
                      | FRAME_STATUS_WARNING)

ERROR_CODE_LABELS = {
    0: "encoder mutation",
    1: "encoder read error",
    2: "software peak overcurrent",
    3: "software continuous overcurrent",
    4: "hardware overcurrent",
    5: "speed feedback continuously over limit",
    6: "position feedback over limit",
    7: "position command mutation",
    8: "excessive position tracking error",
    9: "motor check value abnormal",
    10: "motor check unstable",
    11: "motor phase not connected",
    12: "motor phase resistance mismatch",
    13: "motor check other error",
}

WARNING_CODE_LABELS = {
    0: "communication error",
    1: "motor power supply too low",
    2: "MCU overheating",
}

# Flash calibration parameters: electrical offset and its error. A value at
# or below this means the motor was never calibrated (their firmware warns
# not to use the motor then).
CALIBRATION_PARAM_IDS = (0x09, 0x19)
CALIBRATION_NEAR_ZERO = 0.15

# Extruder motor build-default diagnostic (all readable via RAM opcode 0x06):
# A bus-motor firmware build carries R=0.78 ohm (0x29) and Ke=0.098676 (0x2b),
# whereas the extruder build carries R=2.0 ohm and Ke=0.0463.
EXTRUDER_BUS_RAM_SIGNATURE = ((0x29, 0.78), (0x2b, 0.09867605566978455))

# Parameters that must NEVER be written via opcode 0x06:
#   0x09, 0x0a, 0x19 - factory encoder/phase calibration values
#   0x5e, 0x6e       - speed/current loop FAL enable (enabling FAL caused
#                      idle bus lockups with zazen mode; see MOTOR-CONTROLLER.md)
BLOCKED_WRITE_PARAM_IDS = frozenset((0x09, 0x0a, 0x19, 0x5e, 0x6e))

PARAM_TYPE_FORMATS = {
    'float': ('<f', 4),
    'int16_t': ('<h', 2),
    'uint16_t': ('<H', 2),
    'int32_t': ('<i', 4),
    'uint32_t': ('<I', 4),
}

PARAM_TYPE_ALIASES = {
    'float': 'float',
    'f32': 'float',
    'int16_t': 'int16_t',
    'int16': 'int16_t',
    'i16': 'int16_t',
    'uint16_t': 'uint16_t',
    'uint16': 'uint16_t',
    'u16': 'uint16_t',
    'int32_t': 'int32_t',
    'int32': 'int32_t',
    'i32': 'int32_t',
    'int': 'int32_t',
    'uint32_t': 'uint32_t',
    'uint32': 'uint32_t',
    'u32': 'uint32_t',
}

# Configurable system parameters exposed through opcode 0x06 (RAM), matching
# Creality's motor_control.cfg and Jacob10383's mot2_002_081 motor_map.json.
# Read-only / blocked IDs are still listed so read-back decoding knows their
# exact wire width and signedness.
SYS_PARAMS = {
    'param_elec_offset': (0x09, 'float'),
    'param_phase_order_invert': (0x0a, 'int16_t'),
    'param_stall_mode': (0x0c, 'uint16_t'),
    'param_stall_cur_A': (0x0d, 'float'),
    'param_stall_pos_err_rad': (0x0e, 'float'),
    'param_ud_cal_set': (0x14, 'float'),
    'param_motion_dir': (0x15, 'float'),
    'param_encoder_calibtate_official_ud_cal_set': (0x17, 'float'),
    'param_elec_offset_err_deg': (0x19, 'float'),
    'motor_param_R': (0x29, 'float'),
    'motor_param_L': (0x2a, 'float'),
    'motor_param_Ke': (0x2b, 'float'),
    'controller_param_en_feedforward_idiq': (0x42, 'uint16_t'),
    'controller_param_en_feedforward_uduq': (0x43, 'uint16_t'),
    'controller_pos_loop_pid_param_kp': (0x46, 'float'),
    'controller_spd_loop_pid_param_kp': (0x56, 'float'),
    'controller_spd_loop_pid_param_ki': (0x57, 'float'),
    'controller_spd_loop_pid_param_kc': (0x59, 'float'),
    'controller_spd_loop_pid_fal_param_en': (0x5e, 'uint16_t'),
    'controller_spd_loop_pid_fal_param_a': (0x5f, 'float'),
    'controller_spd_loop_pid_fal_param_zoom': (0x61, 'float'),
    'controller_cur_loop_pid_param_kp': (0x66, 'float'),
    'controller_cur_loop_pid_param_ki': (0x67, 'float'),
    'controller_cur_loop_pid_param_kc': (0x69, 'float'),
    'controller_cur_loop_pid_fal_param_en': (0x6e, 'uint16_t'),
    'controller_cur_loop_pid_fal_param_a': (0x6f, 'float'),
    'controller_cur_loop_pid_fal_param_zoom': (0x71, 'float'),
    'controller_leso_param_b0k': (0x74, 'float'),
    'controller_leso_param_z3k': (0x76, 'float'),
    'controller_leso_param_wp': (0x77, 'float'),
    'controller_leso_param_ws': (0x78, 'float'),
    'controller_leso_param_wd': (0x79, 'float'),
    'controller_fwc_param_en': (0x7a, 'uint16_t'),
    'controller_fwc_param_I_max': (0x7b, 'float'),
    'controller_fwc_param_wm_base': (0x7f, 'float'),
    'controller_cur_filter_param_en': (0x80, 'uint16_t'),
    'controller_cur_filter_param_fc': (0x82, 'float'),
    'protection_param_protect_en': (0xad, 'uint16_t'),
    'protection_param_prt_peak_cur_A': (0xb3, 'float'),
    'protection_param_prt_continuous_cur_A': (0xb4, 'float'),
    'protection_param_prt_continuous_time_s': (0xb5, 'float'),
    'protection_param_prt_over_speed_rad_s': (0xb6, 'float'),
    'protection_param_prt_over_speed_time_s': (0xb7, 'float'),
    'protection_param_prt_track_max_err': (0xbb, 'float'),
    'protection_param_prt_track_err_time': (0xbc, 'float'),
    'protection_param_power_voltage_min': (0xbd, 'float'),
    'protection_param_mcu_temp_max': (0xbe, 'float'),
    'step_controller_param_subdivision': (0xc8, 'uint16_t'),
    'zazen_param_zazen_en': (0xd9, 'uint16_t'),
    'zazen_param_zazen_trigger_time_s': (0xda, 'float'),
    'zazen_param_zazen_gain_spd_kp': (0xdc, 'float'),
    'zazen_param_zazen_gain_spd_ki': (0xdd, 'float'),
    'zazen_param_zazen_gain_cur_kp': (0xde, 'float'),
    'zazen_param_zazen_gain_cur_ki': (0xdf, 'float'),
    'protection_param_prt_continuous_clear_time_s': (0xe3, 'float'),
}

SYS_PARAMS_BY_LOWER = {k.lower(): (k, pid, vtype)
                       for k, (pid, vtype) in SYS_PARAMS.items()}
SYS_PARAMS_BY_ID = {pid: (k, vtype) for k, (pid, vtype) in SYS_PARAMS.items()}


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xff if crc & 0x80 \
                else (crc << 1) & 0xff
    return crc


def build_frame(addr, payload):
    body = bytes([len(payload) + 1]) + bytes(payload)
    return bytes([PACK_HEAD, addr]) + body + bytes([crc8(body)])


def check_crc(frame):
    """True when the last byte is the CRC of [len .. payload]."""
    frame = bytes(frame)
    return len(frame) >= 4 and crc8(frame[2:-1]) == frame[-1]


def request_func(addr, payload):
    """Function byte the reply must echo, or None when we do not check it.
    Only motor-controller replies are checked; CFS replies get CRC and
    address checks only."""
    if addr in MOTOR_ADDRS and len(payload) >= 2:
        return payload[1]
    return None


def reply_problem(frame, addr, func=None):
    """Why a complete frame is not the reply to a request for (addr, func),
    or None when it is. A broadcast request accepts any sender."""
    if not check_crc(frame):
        return 'crc'
    if frame[2] < PACK_LEN_MIN:
        return 'len'
    if addr not in BROADCAST_ADDRS and frame[1] != addr:
        return 'addr'
    if func is not None and frame[4] != func:
        return 'func'
    return None


def find_reply(buf, addr, func=None, max_len=None):
    """Scan buf for the reply to (addr, func).

    Returns (frame, rest, rejects): frame is the first valid reply or None,
    rest is the unread tail to keep scanning when more bytes arrive, rejects
    lists why frames were thrown away ('crc', 'len', 'addr', 'func'). A bad
    CRC or length skips one byte (the 0xf7 may be noise); a valid frame for
    someone else (a late CFS reply, say) is skipped whole."""
    buf = bytes(buf)
    rejects = []
    while True:
        start = buf.find(bytes([PACK_HEAD]))
        if start < 0:
            return None, b'', rejects
        buf = buf[start:]
        if len(buf) < 3:
            return None, buf, rejects
        total = buf[2] + 3
        if buf[2] < PACK_LEN_MIN or (max_len is not None and total > max_len):
            rejects.append('len')
            buf = buf[1:]
            continue
        if len(buf) < total:
            return None, buf, rejects
        frame = buf[:total]
        why = reply_problem(frame, addr, func)
        if why is None:
            return frame, buf[total:], rejects
        rejects.append(why)
        buf = buf[1:] if why in ('crc', 'len') else buf[total:]


def parse_frame(rx):
    """Split a reply frame. Raises ValueError if it is not a whole, valid
    frame."""
    rx = bytes(rx or b'')
    if len(rx) < 6:
        raise ValueError("short reply %s" % (rx.hex(' ') or '(none)',))
    if rx[0] != PACK_HEAD:
        raise ValueError("bad reply head %02x" % (rx[0],))
    if rx[2] < PACK_LEN_MIN or len(rx) != rx[2] + 3:
        raise ValueError("bad reply length %s" % (rx.hex(' '),))
    if not check_crc(rx):
        raise ValueError("bad reply crc %s" % (rx.hex(' '),))
    return {'addr': rx[1], 'status': rx[3], 'func': rx[4],
            'payload': rx[5:-1]}


def decode_frame_status(status):
    value = int(status or 0) & 0xff
    return {'status': value,
            'stalled': bool(value & FRAME_STATUS_STALL),
            'faulted': bool(value & FRAME_STATUS_ERROR),
            'warned': bool(value & FRAME_STATUS_WARNING),
            'unknown': value & ~FRAME_STATUS_KNOWN}


def decode_bits(mask, labels):
    """Names of the set bits; unnamed bits appear as 'bit N'."""
    out = []
    bit = 0
    mask = int(mask or 0)
    while mask:
        if mask & 1:
            out.append(labels.get(bit, "bit %d" % (bit,)))
        mask >>= 1
        bit += 1
    return out


def decode_protection(frame):
    """Decode a parsed reply to 00 0c 0b. has_error is what should stop a
    print: an error code from the controller. Warnings (low supply, MCU
    hot, comms) and status-byte latches without an error code are only
    reported."""
    payload = bytes(frame['payload'])
    error_code = int.from_bytes(payload[:4].ljust(4, b'\0'), 'little')
    warning_code = int.from_bytes(payload[4:8].ljust(4, b'\0'), 'little')
    out = decode_frame_status(frame['status'])
    out.update({
        'error_code': error_code,
        'warning_code': warning_code,
        'errors': decode_bits(error_code, ERROR_CODE_LABELS),
        'warnings': decode_bits(warning_code, WARNING_CODE_LABELS),
        'has_error': bool(error_code),
        'active': bool(error_code or warning_code),
    })
    return out


def describe_protection(detail):
    """One line for a console message, e.g. 'excessive position tracking
    error; warning: MCU overheating'."""
    parts = []
    if detail['errors']:
        parts.append(", ".join(detail['errors']))
    if detail['warnings']:
        parts.append("warning: " + ", ".join(detail['warnings']))
    flags = [name for name, on in (('stall', detail['stalled']),
                                   ('error', detail['faulted']),
                                   ('warning', detail['warned'])) if on]
    if flags and not (detail['errors'] or detail['warnings']):
        parts.append("status latch %s" % ("/".join(flags),))
    if detail['unknown']:
        parts.append("unknown status bits 0x%02x" % (detail['unknown'],))
    return "; ".join(parts) or "ok"


def decode_float(payload):
    payload = bytes(payload)
    if len(payload) != 4:
        raise ValueError("expected 4 bytes, got %s" % (payload.hex(' '),))
    return struct.unpack('<f', payload)[0]


def is_near_zero_calibration(value):
    return value is not None and abs(float(value)) <= CALIBRATION_NEAR_ZERO \
        + 1e-6


def is_extruder_bus_signature(values_by_id):
    """True when all signature IDs were read and match bus-motor build defaults
    (indicating an extruder controller holding bus-motor parameters)."""
    for pid, expected in EXTRUDER_BUS_RAM_SIGNATURE:
        val = values_by_id.get(pid)
        if val is None:
            return False
        if not param_values_match(val, expected, 'float', tol=1e-3):
            return False
    return True


def normalize_param_type(value_type):
    key = str(value_type or '').strip().lower()
    canonical = PARAM_TYPE_ALIASES.get(key)
    if canonical is None:
        raise ValueError("unsupported motor param type %r" % (value_type,))
    return canonical


def lookup_sys_param(name_or_id):
    """Look up (canonical_name, param_id, value_type) by name or numeric ID."""
    if isinstance(name_or_id, int) and not isinstance(name_or_id, bool):
        pid = int(name_or_id)
        entry = SYS_PARAMS_BY_ID.get(pid)
        if entry is None:
            raise ValueError("unknown motor param id 0x%02x (%d)" % (pid, pid))
        return entry[0], pid, entry[1]
    key = str(name_or_id or '').strip().lower()
    entry = SYS_PARAMS_BY_LOWER.get(key)
    if entry is None:
        raise ValueError("unknown motor param %r" % (name_or_id,))
    return entry


def encode_param_value(value, value_type):
    vtype = normalize_param_type(value_type)
    fmt, _width = PARAM_TYPE_FORMATS[vtype]
    if vtype == 'float':
        fval = float(value)
        if not math.isfinite(fval):
            raise ValueError("motor param float value must be finite")
        return struct.pack(fmt, fval)
    ival = int(round(float(value))) if isinstance(value, str) else int(value)
    try:
        return struct.pack(fmt, ival)
    except struct.error as exc:
        raise ValueError("value %r out of range for %s: %s"
                         % (value, vtype, exc))


def decode_param_value(payload, value_type='float'):
    payload = bytes(payload or b'')
    if payload == bytes((SYS_PARAM_UNREADABLE,)):
        raise ValueError("parameter not readable (0xaf)")
    vtype = normalize_param_type(value_type)
    fmt, width = PARAM_TYPE_FORMATS[vtype]
    if len(payload) != width:
        raise ValueError("expected %d bytes for %s, got %s"
                         % (width, vtype, payload.hex(' ') or '(empty)'))
    return struct.unpack(fmt, payload)[0]


def param_values_match(actual, expected, value_type='float', tol=1e-6):
    if actual is None or expected is None:
        return False
    vtype = normalize_param_type(value_type)
    if vtype == 'float':
        a = struct.unpack('<f', struct.pack('<f', float(actual)))[0]
        b = struct.unpack('<f', struct.pack('<f', float(expected)))[0]
        return abs(a - b) <= max(tol, tol * max(abs(a), abs(b)))
    return int(actual) == int(expected)


def build_sys_param_read(param_id):
    pid = int(param_id)
    if not (0 <= pid <= 0xff):
        raise ValueError("motor param id out of range: %r" % (param_id,))
    return (0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, pid)


def build_sys_param_write(param_id, value, value_type='float'):
    pid = int(param_id)
    if not (0 <= pid <= 0xff):
        raise ValueError("motor param id out of range: %r" % (param_id,))
    if pid in BLOCKED_WRITE_PARAM_IDS:
        name = SYS_PARAMS_BY_ID.get(pid, ('0x%02x' % pid,))[0]
        raise ValueError(
            "writing motor param 0x%02x (%s) is blocked for safety"
            % (pid, name))
    raw = encode_param_value(value, value_type)
    return bytes((0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, pid)) + raw


def decode_offset_calibration(payload):
    """Decode reply payload for FUNC_ELEC_OFFSET_CALIBRATE (0x04)."""
    payload = bytes(payload or b'')
    status_code = payload[0] if payload else None
    max_dev = mean_pulse = None
    if len(payload) >= 9:
        max_dev, mean_pulse = struct.unpack('<ff', payload[1:9])
    return {
        'status_code': status_code,
        'ok': status_code == CALIBRATION_OK_OFFSET,
        'max_deviation_deg': max_dev,
        'mean_pulse': mean_pulse,
    }


def decode_encoder_calibration(payload):
    """Decode reply payload for FUNC_ENCODER_CALIBRATE (0x03)."""
    payload = bytes(payload or b'')
    result_code = payload[0] if payload else None
    return {
        'result_code': result_code,
        'ok': result_code == CALIBRATION_OK_ENCODER,
        'in_progress': result_code == CALIBRATION_PROGRESS_ENCODER,
    }
