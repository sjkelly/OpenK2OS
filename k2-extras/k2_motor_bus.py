# k2_motor_bus.py - direct RS485 access to the K2's closed-loop motor bus
# for MAINLINE Klipper (the Creality stack drives this bus via its closed
# serial_485/motor_control .so modules; mainline never opens ttyS5, so this
# module can own it).
#
# Protocol (reverse-engineered 2026-07-07 from strace captures, see
# k2-dev:/root/k2-fork/motor_re/):
#   frame = 0xF7 | addr | len | payload... | crc8
#     - len   = number of bytes after the len byte (payload + crc)
#     - crc8  = poly 0x07, init 0x00, unreflected, xorout 0x00, computed over
#               [len, payload...] (preamble and addr EXCLUDED — verified
#               against 10 captured frames)
#   X/Y motor MCUs = addr 0x81, 0x82 (assigned by auto_addr; E motor is on a
#   separate bus behind the nozzle MCU's transparent_send bridge, also 0x81).
#
# Known commands (from live capture of stock homing):
#   00 11 <mode>  = MOTOR_STALL_MODE (mode 1 before homing arms stall-as-
#                   endstop on PB11/PB12; mode 2 after homing = print
#                   protection). Stock homing_override sends DATA=1 pre-home,
#                   DATA=2 post-home.
#   00 0c 0b      = periodic motor status/stall query (response seen:
#                   f7 <addr> 0b 00 0c 00*8 fb). Reply byte 3 is a status
#                   latch (1 stall, 2 error, 4 warning), so a faulted motor
#                   answers 02 0c <error u32> <warning u32>; decoded in
#                   k2_motor_proto.py
#   00 14 02      = seen once post-home (MOTOR_CHECK_PROTECTION_AFTER_HOME?)
#   00 08 <n>     = get value n, float32 reply: 5 position, 6 speed, 7 id,
#                   8 iq, 0x11 controller MCU temperature (seen with n=5..8
#                   on addr 0x82 during homing)
#
# Motor wake-up (captured from stock motor_control 2026-10-24, motors in
# power-on state). Until this runs the drivers ignore every command, so the
# stall watch can't be armed and homing fails ("Endstop stepper_y still
# triggered after retract"). Stock used to do it before mainline took over.
#   ff 00 0e 01   = broadcast wake to addr 0xff (no reply); stock then waits
#                   ~2.2 s before talking to the motors
#   00 0e 02      = handshake, reply 02 0e <own addr>
#   00 0c 0b      = status / protection check (MOTOR_..._PROTECTION DATA=11)
#   00 0c 05      = clear error/warning codes (no reply), sent twice
#   00 06 02 <id> = read one flash parameter (float32 LE); X/Y only
#   00 06 03      = end of parameter read-back, reply 00 06 01
# During the wake stock also holds the X/Y step/dir lines (main MCU PB7-PB10,
# shared with the steppers) at PB9=0 PB10=0 PB7=1 PB8=0, then lets them go.
# The drivers sample them: with PB7 low the 0x82 motor never answers. The
# extruder driver samples its lines too (nozzle MCU PB4 dir, PB5 step): with
# its dir line high, as a print often leaves it, it ignores the wake.
# wake_pins holds all of them and afterwards restores what the steppers left.
# The extruder motor is on its own RS485 bus behind the nozzle MCU, reached
# with transparent_send (oid, frame, timeout_ms) -> transparent_response.
# It gets the same broadcast, then 0e 02, 11 02, 0c 0b and 0c 05 x2 at 0x81.
#
# The CFS also forgets its bus address at power-off. Stock auto_addr gives it
# back with a broadcast to 0xfe: 00 a0 <addr> <12-byte unique id>, which the
# CFS answers from its new address. Without it k2_cfs sees no CFS at all.
#
# Config:
#   [k2_motor_bus]
#   #serial: /dev/ttyS5
#   #baud: 230400
#   #bus_socket: /var/run/k2busd.sock
#                            - k2busd's socket. When k2busd is running it owns
#                              the port and this module sends each frame
#                              through it, waiting on the socket (reactor fd)
#                              instead of polling the UART every 5 ms. With
#                              no daemon listening (External Host, a PC) the
#                              serial port above is opened directly, as
#                              before. Empty: always open it directly.
#   #init_motors: False      - wake the motors at klippy:ready
#   #extruder_motor_mcu:     - MCU with the extruder motor bus (nozzle_mcu)
#   #wake_delay: 2.2
#   #bus_motors: x=0x81, y=0x82
#                            - closed-loop motors on the main bus. The K2
#                              Plus adds its two Z motors: z=0x83, z1=0x84
#                              (addr = 0x81 + DIR + 2 * STEP, held by
#                              wake_pins). Stall mode only goes to x and y.
#   #extruder_addr: 0x81     - extruder controller address; a list is tried
#                              in order at wake and the first that answers
#                              is used (K2 Plus: 0x85, 0x81)
#   #wake_pins:              - main MCU pin levels held during the wake,
#                              e.g. PB9=0, PB10=0, PB7=1, PB8=0
#   #cfs_detect: True        - look for the CFS at ready and give it its
#                              address (k2_cfs sets False if cfs_fitted is)
#   #cfs_uniid:              - CFS unique id (hex, from [auto_addr]
#                              mb_addr_table_uniids), tried before the
#                              00 a1 discover; not needed
#   #cfs_addr: 1
#   #reply_check: strict     - strict: a reply must pass CRC, come from the
#                              address we asked (any for a broadcast) and,
#                              for a motor, echo our function byte; anything
#                              else (noise, a late CFS reply) is skipped and
#                              counted. Motor reads get one retry.
#                              log: count and log only, take replies as
#                              before. off: no checks.
#   #stall_mode_check: warn  - MOTOR_STALL_MODE reads the motor's echo of
#                              the mode. warn: report a missing echo; abort:
#                              raise an error (stops the homing); off.
#   #homing_fault_check: off - before MOTOR_STALL_MODE DATA=1: read X/Y
#                              protection, clear latched faults, read again.
#                              warn: report an error still latched after the
#                              clear; abort: raise an error; off: skip.
#   #temp_poll_interval: 0   - seconds between motor MCU temperature reads
#                              (00 08 11); 0 = only on MOTOR_TEMPS (defaults to
#                              15 s when mcu_temperature_sensors is set).
#                              Skipped while the bus is busy, stall homing is
#                              armed, or the CFS is working.
#   #temp_warn: 100          - warn above this (firmware limit 115 C)
#   #mcu_temperature_sensors: none
#                            - comma-separated motors (e.g. x, y, z, z1, e) to
#                              register as Klipper temperature_sensor objects
#                              (temperature_sensor motor_<axis>_mcu) so Mainsail
#                              and HelixScreen graph live motor driver temps.
#   #<axis>_<param>: <val>   - optional RAM-only (opcode 0x06) motor controller
#                              parameter override applied at wake (read-before-
#                              write, apply 00 06 03, read-back verify), e.g.
#                              x_protection_param_prt_track_err_time: 0.1.
#                              Calibration IDs (0x09, 0x0a, 0x19) and FAL
#                              enables (0x5e, 0x6e) are blocked; opcode 0x07
#                              (flash) is never used.
#
# Gcode:
#   MOTOR_STALL_MODE DATA=<1|2>     - sent to both 0x81 and 0x82
#   MOTOR_SYS_PARAM [NUM=<1..5>|MOTOR=<x|y|z|z1|e>] [DATA=<1|2|3>]
#                   [ID=<id>|PARAM=<name>] [PARAMS=<val>|VALUE=<val>]
#                   [PARAMS_TYPE=<type>]
#                                   - read/write/apply RAM parameter (0x06);
#                                     writes apply and read-back verify
#   MOTOR_PARAM_STATUS [MOTOR=<name>] - compare configured overrides vs live RAM
#   MOTOR_CALIBRATE AXIS=<X|Y|Z|Z1|XY|XYZZ1|E> [STAGE=encoder|offset|1|2]
#                   [CONFIRM=1]     - run motor controller electrical-offset
#                                     (0x04) or extruder encoder (0x03) calib
#   MOTOR_BUS_SEND ADDR=<int> PAYLOAD=<hex> [CHECK=1] - raw frame (len+crc
#                                     added); CHECK=1 waits for a valid reply
#   MOTOR_INIT                      - run the wake-up again
#   MOTOR_FAULTS                    - read and decode X/Y/E protection
#   MOTOR_CLEAR_FAULTS [BLOCK=1]    - read, clear, read again; BLOCK=1 raises
#                                     an error if an error is still latched
#   MOTOR_TEMPS                     - read the X/Y/E controller temperatures
#   MOTOR_E_ADDR                    - ask the extruder controller its address
#                                     (broadcast 00 0e 02); diagnostic only
#
# Reply validation, the protection, stall mode, temperature and address
# reads and the fault recovery: portions adapted from Jacob10383's K2 Plus
# custom firmware (https://github.com/Jacob10383/k2-plus-custom-firmware,
# extras/motor_control.py and extras/serial_485.py), GPLv3. See also
# k2_motor_proto.py.

import json
import logging
import os
import socket
import struct

import mcu
from . import k2_motor_proto as proto

WAKE = (0x00, 0x0e, 0x01)
HANDSHAKE = (0x00, 0x0e, 0x02)
STATUS = (0x00, 0x0c, 0x0b)
CLEAR_ERRORS = (0x00, 0x0c, 0x05)
END_PARAM_READ = (0x00, 0x06, 0x03)
# Flash parameters stock reads back from each X/Y motor at start-up
PARAM_IDS = (0x09, 0x0a, 0x19, 0x46, 0x56, 0x57, 0x66, 0x67, 0x74, 0x76,
             0x77, 0x78, 0x79, 0xbb, 0xbc)
BUS_MOTORS = (('x', 0x81), ('y', 0x82))
EXTRUDER_ADDR = 0x81
STALL_MOTORS = ('x', 'y')
WAKE_ATTEMPTS = 3
CFS_BOX_STATE = (0x00, 0xa2)
CHECK_MODES = {'strict': 'strict', 'log': 'log', 'off': 'off'}
GUARD_MODES = {'off': 'off', 'warn': 'warn', 'abort': 'abort'}
# Motor requests that only read, so a second try is harmless: protection
# status, parameter read, stall mode read. (The 0e 02 handshake has its own
# retries in the wake.)
READ_REQUESTS = ((0x0c, 0x0b), (0x06, 0x02), (0x11, 0x04))
# A CFS command this recent means a load/unload is likely still running
CFS_QUIET_TIME = 5.
TEMP_HYSTERESIS = 5.
DEFAULT_BUS_SOCKET = '/var/run/k2busd.sock'
# Seconds k2busd keeps other clients off the bus after MOTOR_STALL_MODE
# DATA=1, unless DATA=2 ends it first (a failed home never sends DATA=2)
STALL_QUIET_TTL = 120.
# Extra seconds to wait for k2busd past the request's own bus timeout (it
# may be finishing another client's transfer)
BUSD_REPLY_MARGIN = 5.


MOTOR_CALIBRATION_TIMEOUT = 60.
CALIBRATION_STAGE_ALIASES = {
    '1': 'encoder',
    'encoder': 'encoder',
    '2': 'offset',
    'offset': 'offset',
}
DEFAULT_TEMP_SENSOR_POLL = 15.


class MotorMcuTempSensor:
    """Klipper temperature_sensor adapter for one closed-loop motor MCU
    (modeled on Jacob10383's Mot2AxisTempSensor and PrinterSensorGeneric)."""

    def __init__(self, name):
        self.name = name
        self.temperature = 0.
        self.measured_min = 99999999.
        self.measured_max = 0.
        self._status = {
            'temperature': 0.,
            'measured_min_temp': 99999999.,
            'measured_max_temp': 0.,
        }

    def note(self, temp):
        val = float(temp)
        self.temperature = val
        if val:
            self.measured_min = min(self.measured_min, val)
            self.measured_max = max(self.measured_max, val)
        self._status = {
            'temperature': round(self.temperature, 2),
            'measured_min_temp': round(self.measured_min, 2),
            'measured_max_temp': round(self.measured_max, 2),
        }

    def get_temp(self, eventtime):
        return self.temperature, 0.

    def stats(self, eventtime):
        return False, '%s: temp=%.1f' % (self.name, self.temperature)

    def get_status(self, eventtime):
        return self._status


class BusdError(Exception):
    pass


class BusdUnavailable(BusdError):
    """k2busd is not listening (no socket, refused, or the connection
    dropped before the request went out)."""


class BusdClient:
    """Newline-delimited JSON client for k2busd on its Unix socket.

    Driven by the reactor: the socket is a registered fd, and its reply
    completes a reactor completion that wakes the waiting greenlet. Nothing
    polls while the daemon is on the bus, so a 20 s CFS stage costs klippy
    no wakeups. One request at a time per connection (lock); a request that
    times out drops the connection so a late reply cannot answer the next."""

    def __init__(self, reactor, path):
        self.reactor = reactor
        self.path = path
        self.sock = None
        self.fd_handle = None
        self.rx = b''
        self.pending = None
        self.lock = reactor.mutex()

    def connected(self):
        return self.sock is not None

    def _drop_if_closed(self):
        """Forget a connection the daemon closed while we were idle (a
        k2busd restart), so the next request reconnects instead of failing."""
        if self.sock is None:
            return
        try:
            peek = self.sock.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            peek = b''
        if not peek:
            self.close()

    def connect(self):
        self._drop_if_closed()
        if self.sock is not None:
            return
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            # A Unix connect to a listening daemon completes at once
            sock.settimeout(1.)
            sock.connect(self.path)
            sock.setblocking(False)
        except OSError as e:
            sock.close()
            raise BusdUnavailable("%s: %s" % (self.path, e))
        self.sock = sock
        self.rx = b''
        self.fd_handle = self.reactor.register_fd(sock.fileno(),
                                                  self._readable)
        logging.info("k2_motor_bus: connected to k2busd at %s", self.path)

    def close(self, why="connection to k2busd closed"):
        if self.fd_handle is not None:
            self.reactor.unregister_fd(self.fd_handle)
            self.fd_handle = None
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        self.rx = b''
        self._finish(BusdError(why))

    def _finish(self, result):
        pending, self.pending = self.pending, None
        if pending is not None and not pending.test():
            pending.complete(result)

    def _readable(self, eventtime):
        if self.sock is None:
            return
        try:
            data = self.sock.recv(65536)
        except (BlockingIOError, InterruptedError):
            return
        except OSError as e:
            self.close("k2busd connection error: %s" % (e,))
            return
        if not data:
            self.close("k2busd closed the connection")
            return
        self.rx += data
        while b'\n' in self.rx:
            line, self.rx = self.rx.split(b'\n', 1)
            if not line.strip():
                continue
            if self.pending is None:
                logging.info("k2_motor_bus: unexpected k2busd reply %r",
                             line[:120])
                continue
            try:
                reply = json.loads(line.decode('utf-8', 'replace'))
            except ValueError:
                reply = BusdError("bad reply from k2busd: %r" % (line[:80],))
            if not isinstance(reply, (dict, BusdError)):
                reply = BusdError("bad reply from k2busd: %r" % (line[:80],))
            self._finish(reply)

    def _send(self, data):
        while data:
            try:
                sent = self.sock.send(data)
            except (BlockingIOError, InterruptedError):
                # Not seen with requests this small; bounded, never a spin
                self.sock.settimeout(1.)
                try:
                    self.sock.sendall(data)
                finally:
                    self.sock.setblocking(False)
                return
            data = data[sent:]

    def request(self, msg, timeout):
        """Send one request and wait (reactor pause) for its reply dict.
        Raises BusdUnavailable when the request could not be sent, BusdError
        on a dropped connection or no reply within timeout seconds."""
        with self.lock:
            self.connect()
            completion = self.reactor.completion()
            self.pending = completion
            data = (json.dumps(msg, separators=(',', ':')) + '\n').encode()
            try:
                self._send(data)
            except OSError as e:
                self.pending = None
                self.close()
                raise BusdUnavailable("%s: %s" % (self.path, e))
            result = completion.wait(self.reactor.monotonic() + timeout, None)
            if result is None:
                self.pending = None
                self.close()
                raise BusdError("no reply from k2busd within %.1f s"
                                % (timeout,))
            if isinstance(result, Exception):
                raise result
            return result

def is_read_request(addr, payload):
    if addr in (0x21, 0x22) and len(payload) >= 2 and payload[0] == 0x00:
        return payload[1] in (0x00, 0x02, 0x06)
    if addr not in proto.MOTOR_ADDRS or len(payload) < 3:
        return False
    return (payload[1] == proto.FUNC_GET
            or (payload[1], payload[2]) in READ_REQUESTS)

class K2MotorBus:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.serialport = config.get('serial', '/dev/ttyS5')
        self.baud = config.getint('baud', 230400, minval=9600)
        self.ser = None
        # k2busd's socket ('' = always open the serial port directly)
        self.bus_socket = config.get('bus_socket', DEFAULT_BUS_SOCKET).strip()
        self.busd = None
        self.busd_mon = None
        self._monitor_configured = False
        self._monitor_wanted = False
        self._cfs_suppressed_until = 0.
        self.reactor = self.printer.get_reactor()
        # A reactor mutex: a caller waiting for the bus pauses its greenlet
        # instead of blocking the whole klippy thread.
        self._xfer_lock = self.reactor.mutex()
        self._e_lock = self.reactor.mutex()
        self.init_motors = config.getboolean('init_motors', False)
        self.wake_delay = config.getfloat('wake_delay', 2.2, minval=0.)
        self.bus_motors = self._parse_motors(config)
        self.stall_motors = tuple((name, addr) for name, addr
                                  in self.bus_motors if name in STALL_MOTORS)
        self.extruder_addrs = tuple(
            int(a, 0) for a in config.getlist('extruder_addr',
                                              ('0x%02x' % EXTRUDER_ADDR,)))
        self.extruder_addr = self.extruder_addrs[0]
        self.motors = {}
        self.motors_ready = not self.init_motors
        self.cfs_addr = config.getint('cfs_addr', 1, minval=1, maxval=127)
        uniid = config.get('cfs_uniid', '').replace(' ', '')
        self.cfs_uniid = bytes.fromhex(uniid) if uniid else None
        # Look for (and address) the CFS at ready. k2_cfs turns this off
        # when cfs_fitted is False.
        self.cfs_detect = config.getboolean('cfs_detect', True)
        self.cfs_detected = None
        self.cfs_found_uniid = None
        self.reply_check = config.getchoice('reply_check', CHECK_MODES,
                                            'strict')
        self.stall_mode_check = config.getchoice('stall_mode_check',
                                                 GUARD_MODES, 'warn')
        self.homing_fault_check = config.getchoice('homing_fault_check',
                                                   GUARD_MODES, 'off')
        self.temp_poll_interval = config.getfloat('temp_poll_interval', 0.,
                                                  minval=0.)
        if 0. < self.temp_poll_interval < 5.:
            raise config.error("temp_poll_interval must be 0 or at least 5")
        self.temp_warn = config.getfloat('temp_warn', 100., above=0.,
                                         maxval=proto.MCU_TEMP_MAX)
        # Raw bus frames in the console (they always go to klippy.log)
        self.console_frames = config.getboolean('console_frames', False)
        # Rejected replies by reason, plus retries and failed reads
        self.bus_errors = {'crc': 0, 'len': 0, 'addr': 0, 'func': 0,
                           'retries': 0, 'read_failures': 0}
        self._reject_logged = 0.
        self.temps = {}
        self._temp_hot = set()
        # MOTOR_LOG_START samples: next to the PA pressure logs by default
        # (pa_pressure_log's output_dir, else <config dir>/pa_logs)
        self.log_dir = config.get('log_dir', None)
        self.motor_log = None
        self.e_reported_addr = None
        self.calibration_warnings = []
        self.param_override_warnings = []
        self.param_overrides_applied = {}
        self._verified_sys_params = {}
        self._temp_x_kp = None
        self.last_faults = {}
        self.stall_armed = False
        self.stall_changed = 0.
        # (name, pin, oid, wake level, chip); chip = per-MCU commands
        self.wake_pins = []
        chips = {}
        for item in config.getlist('wake_pins', ()):
            name, value = [part.strip() for part in item.split('=')]
            chip_name, pin = (name.split(':', 1) if ':' in name
                              else ('mcu', name))
            chip = chips.get(chip_name)
            if chip is None:
                chip = chips[chip_name] = {
                    'mcu': mcu.get_printer_mcu(self.printer, chip_name)}
                chip['mcu'].register_config_callback(
                    lambda chip=chip: self._build_pin_config(chip))
            oid = chip['mcu'].create_oid()
            chip.setdefault('oid', oid)
            # Same pin as a stepper: value 0 matches its idle level
            chip['mcu'].add_config_cmd(
                "config_digital_out oid=%d pin=%s value=0 default_value=0"
                " max_duration=0" % (oid, pin))
            self.wake_pins.append((name, pin, oid, int(value), chip))
        self.e_mcu = self.e_send = None
        e_mcu_name = config.get('extruder_motor_mcu', None)
        if e_mcu_name:
            self.e_mcu = mcu.get_printer_mcu(self.printer, e_mcu_name)
            self.e_oid = self.e_mcu.create_oid()
            self.e_mcu.add_config_cmd("config_transparent oid=%d"
                                      % (self.e_oid,))
            self.e_mcu.register_config_callback(self._build_config)
        self.param_overrides = self._parse_param_overrides(config)
        self.mcu_temperature_sensors = self._parse_temp_sensors(config)
        self.temp_sensors = {}
        if self.mcu_temperature_sensors:
            if not self.temp_poll_interval:
                self.temp_poll_interval = DEFAULT_TEMP_SENSOR_POLL
            pheaters = self.printer.load_object(config, 'heaters')
            for axis in self.mcu_temperature_sensors:
                short_name = "motor_%s_mcu" % (axis,)
                obj_name = "temperature_sensor %s" % (short_name,)
                sensor = MotorMcuTempSensor(short_name)
                self.printer.add_object(obj_name, sensor)
                if obj_name not in pheaters.available_sensors:
                    pheaters.available_sensors.append(obj_name)
                self.temp_sensors[axis] = sensor
        if (self.init_motors or self.cfs_detect or self.temp_poll_interval
                or self.bus_socket):
            self.printer.register_event_handler("klippy:ready",
                                                self._handle_ready)
        gcode = self.gcode = self.printer.lookup_object('gcode')
        gcode.register_command('MOTOR_STALL_MODE', self.cmd_MOTOR_STALL_MODE,
                               desc="Set X/Y closed-loop motor stall mode "
                                    "(1=homing/endstop, 2=print protection)")
        gcode.register_command('MOTOR_SYS_PARAM', self.cmd_MOTOR_SYS_PARAM,
                               desc="Read, write (RAM-only + verify), or "
                                    "apply a motor controller parameter (0x06)")
        gcode.register_command('MOTOR_PARAM_STATUS',
                               self.cmd_MOTOR_PARAM_STATUS,
                               desc="Compare configured motor RAM overrides "
                                    "against live controller values")
        gcode.register_command('MOTOR_CALIBRATE', self.cmd_MOTOR_CALIBRATE,
                               desc="Run motor electrical-offset (0x04) or "
                                    "extruder encoder (0x03) calibration")
        gcode.register_command('MOTOR_BUS_SEND', self.cmd_MOTOR_BUS_SEND,
                               desc="Send raw frame on the motor RS485 bus")
        gcode.register_command('MOTOR_INIT', self.cmd_MOTOR_INIT,
                               desc="Wake the closed-loop motors")
        gcode.register_command('MOTOR_FAULTS', self.cmd_MOTOR_FAULTS,
                               desc="Read and decode X/Y/E motor protection")
        gcode.register_command('MOTOR_CLEAR_FAULTS',
                               self.cmd_MOTOR_CLEAR_FAULTS,
                               desc="Read, clear and re-read motor faults")
        gcode.register_command('MOTOR_TEMPS', self.cmd_MOTOR_TEMPS,
                               desc="Read the motor controller temperatures")
        gcode.register_command('MOTOR_E_ADDR', self.cmd_MOTOR_E_ADDR,
                               desc="Ask the extruder motor controller its "
                                    "bus address (diagnostic)")
        gcode.register_command('MOTOR_VALUES', self.cmd_MOTOR_VALUES,
                               desc="Read a motor's live position, speed, "
                                    "current and temperature")
        gcode.register_command('MOTOR_GET_PROBE', self.cmd_MOTOR_GET_PROBE,
                               desc="Try a range of 'get value' indices on "
                                    "one motor (diagnostic)")
        gcode.register_command('MOTOR_LOG_START', self.cmd_MOTOR_LOG_START,
                               desc="Sample a motor's live values to a CSV")
        gcode.register_command('MOTOR_LOG_STOP', self.cmd_MOTOR_LOG_STOP,
                               desc="Stop the motor log and write the CSV")
        self.printer.register_event_handler("klippy:disconnect",
                                            self._close)

    # --- wire helpers ---
    @staticmethod
    def _parse_motors(config):
        items = config.getlist('bus_motors', None)
        if items is None:
            return BUS_MOTORS
        motors = []
        for item in items:
            name, addr = [part.strip() for part in item.split('=')]
            addr = int(addr, 0)
            if addr not in proto.MOTOR_ADDRS:
                raise config.error("bus_motors: %s address 0x%02x is outside"
                                   " 0x81-0x8f" % (name, addr))
            motors.append((name.lower(), addr))
        names = [name for name, addr in motors]
        if 'e' in names or len(set(names)) != len(names):
            raise config.error("bus_motors: names must be unique and not e")
        return tuple(motors)

    def _parse_param_overrides(self, config):
        """Read optional <axis>_<param> RAM overrides from [k2_motor_bus]."""
        axes = [name for name, _addr in self.bus_motors]
        if self.e_mcu is not None:
            axes.append('e')
        overrides = {}
        for axis in axes:
            items = []
            for param_name, (pid, vtype) in sorted(
                    proto.SYS_PARAMS.items(), key=lambda kv: kv[1][0]):
                key = "%s_%s" % (axis, param_name)
                if pid in proto.BLOCKED_WRITE_PARAM_IDS:
                    if config.get(key, None) is not None:
                        raise config.error(
                            "k2_motor_bus: %s (0x%02x) is blocked for safety"
                            % (key, pid))
                    continue
                if vtype == 'float':
                    val = config.getfloat(key, None)
                else:
                    val = config.getint(key, None)
                if val is None:
                    continue
                try:
                    proto.encode_param_value(val, vtype)
                except ValueError as exc:
                    raise config.error("k2_motor_bus: %s: %s" % (key, exc))
                items.append((pid, param_name, vtype, val))
            if items:
                overrides[axis] = tuple(items)
        return overrides

    def _parse_temp_sensors(self, config):
        raw = config.get('mcu_temperature_sensors', 'none').strip().lower()
        if raw in ('', 'none'):
            return ()
        allowed = [name for name, _addr in self.bus_motors]
        if self.e_mcu is not None:
            allowed.append('e')
        axes = []
        for item in raw.split(','):
            axis = item.strip()
            if not axis:
                continue
            if axis not in allowed:
                raise config.error(
                    "k2_motor_bus: mcu_temperature_sensors: %r is not one of "
                    "%s" % (axis, ", ".join(allowed)))
            if axis not in axes:
                axes.append(axis)
        return tuple(axes)

    @staticmethod
    def _crc8(data):
        return proto.crc8(data)

    def _build(self, addr, payload):
        return proto.build_frame(addr, payload)

    def _open(self):
        if self.ser is not None:
            return
        import serial
        try:
            self.ser = serial.Serial(self.serialport, self.baud, timeout=0.2,
                                     exclusive=True)
        except (OSError, ValueError) as exc:
            # A bus that cannot open is a command error, not a shutdown
            raise self.printer.command_error(
                "Motor bus: cannot open %s: %s" % (self.serialport, exc))
        logging.info("k2_motor_bus: opened %s @ %d", self.serialport,
                     self.baud)

    def _close(self):
        self._monitor_configured = False
        for attr in ('busd_mon', 'busd'):
            client = getattr(self, attr, None)
            if client is not None:
                client.close()
                setattr(self, attr, None)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    # --- k2busd ---
    def _busd(self):
        """The k2busd client, or None to use the serial port directly: no
        bus_socket configured, or the port already open here (no daemon
        was listening, or a test injected one)."""
        path = getattr(self, 'bus_socket', '')
        if not path or self.ser is not None:
            return None
        client = getattr(self, 'busd', None)
        if client is None:
            client = self.busd = BusdClient(self.reactor, path)
        return client

    def _busd_xfer(self, addr, payload, read_len, timeout, mode, retry):
        """One transfer through k2busd (caller holds _xfer_lock). Returns
        the reply dict, or None when k2busd is not listening and the serial
        port should be opened directly."""
        client = self._busd()
        if client is None:
            return None
        msg = {'op': 'xfer', 'addr': addr, 'payload': bytes(payload).hex(),
               'read_len': read_len, 'timeout_ms': int(round(timeout * 1000.)),
               'mode': mode, 'retry': bool(retry),
               # Klipper's own requests pass while stall homing keeps the
               # bus quiet for other clients
               'force': True}
        wait = timeout * (2 if retry else 1) + BUSD_REPLY_MARGIN
        reply = None
        for attempt in range(2):
            try:
                reply = client.request(msg, wait)
                break
            except BusdUnavailable as e:
                # Never sent: try one fresh connection (the daemon may have
                # just restarted), then fall back to the port
                if attempt:
                    logging.info("k2_motor_bus: k2busd not reachable (%s); "
                                 "opening %s directly", e, self.serialport)
                    client.close()
                    self.busd = None
                    return None
            except BusdError as e:
                raise self.printer.command_error("Motor bus: k2busd: %s"
                                                 % (e,))
        if reply.get('suppressed'):
            return {'resp': '', 'rejects': [], 'retried': False,
                    'read_failed': False}
        if not reply.get('ok'):
            raise self.printer.command_error(
                "Motor bus: k2busd: %s" % (reply.get('error', 'failed'),))
        return reply

    def _busd_account(self, reply, match):
        rejects = [why for why in (reply.get('rejects') or ())
                   if why in ('crc', 'len', 'addr', 'func')]
        self._note_rejects(rejects, match)
        if reply.get('retried'):
            self.bus_errors['retries'] += 1
        if reply.get('read_failed'):
            self.bus_errors['read_failures'] += 1

    def _busd_quiet(self, quiet):
        """While stall homing is armed keep other k2busd clients (an
        operator's k2busd ctl over SSH) off the bus; our own requests pass.
        No-op without k2busd."""
        client = self._busd()
        if client is None:
            return
        msg = {'op': 'set_quiet', 'quiet': bool(quiet)}
        if quiet:
            msg['ttl_ms'] = int(STALL_QUIET_TTL * 1000.)
        try:
            client.request(msg, 2.)
        except BusdError as e:
            logging.info("k2_motor_bus: k2busd quiet=%s not set: %s",
                         quiet, e)

    def _busd_fast(self):
        """Return a non-blocked k2busd client for instant RAM ops
        (get_monitor / configure_monitor). Reuses the primary socket when
        idle, or opens a secondary socket if a foreground xfer holds it."""
        client = self._busd()
        if client is None:
            return None
        if not client.lock.test():
            return client
        mon = getattr(self, 'busd_mon', None)
        if mon is None:
            mon = self.busd_mon = BusdClient(self.reactor, self.bus_socket)
        return mon

    def _busd_rpc_fast(self, msg, timeout=1.):
        client = self._busd_fast()
        if client is None:
            return None
        for attempt in range(2):
            try:
                reply = client.request(msg, timeout)
                if isinstance(reply, dict) and reply.get('ok'):
                    return reply
                return None
            except BusdUnavailable:
                if attempt:
                    self._monitor_configured = False
                    return None
            except BusdError:
                self._monitor_configured = False
                return None
        return None

    def configure_busd_monitor(self, enabled=None, fault_interval_ms=None,
                               temp_interval_ms=None, cfs_addr=None,
                               cfs_interval_ms=None, cfs_cmds=None,
                               cfs_grace_ms=None, cfs_suppress_ms=None):
        """Configure k2busd's CPU0 background RS485 monitor for bus_motors
        and CFS. Extruder 'e' stays on nozzle_mcu transparent_send."""
        if self._busd() is None:
            self._monitor_configured = False
            return False
        lookup = getattr(self.printer, 'lookup_object', None)
        motors_ready = getattr(self, 'motors_ready', True)
        motors = [{'name': name, 'addr': int(addr)}
                  for name, addr in getattr(self, 'bus_motors', ())]

        if fault_interval_ms is None:
            safety = lookup('hark_safety', None) if lookup else None
            if safety is not None and motors_ready and motors:
                fault_interval_ms = int(round(
                    float(getattr(safety, 'poll_interval', 3.)) * 1000.))
            else:
                fault_interval_ms = 0

        if temp_interval_ms is None:
            tp = float(getattr(self, 'temp_poll_interval', 0.) or 0.)
            if tp > 0. and motors_ready and motors:
                temp_interval_ms = int(round(tp * 1000.))
            else:
                temp_interval_ms = 0

        cfs = lookup('k2_cfs', None) if lookup else None
        if cfs_addr is None:
            cfs_addr = int(getattr(cfs, 'addr', getattr(self, 'cfs_addr', 1)))
        if cfs_interval_ms is None or cfs_cmds is None:
            want_iv, want_cmds = 0, []
            if cfs is not None and hasattr(cfs, '_desired_busd_cfs_monitor'):
                want_iv, want_cmds = cfs._desired_busd_cfs_monitor()
            elif (cfs is not None and getattr(cfs, 'fitted', False)
                  and getattr(self, 'cfs_detected', None) is not False
                  and float(getattr(cfs, 'env_poll_interval', 0.) or 0.) > 0.):
                want_iv = int(round(float(cfs.env_poll_interval) * 1000.))
                want_cmds = [bytes(cfs.QUERIES['MEASURING'][0]).hex()]
            if cfs_interval_ms is None:
                cfs_interval_ms = want_iv
            if cfs_cmds is None:
                cfs_cmds = want_cmds

        if enabled is None:
            enabled = bool(fault_interval_ms > 0 or temp_interval_ms > 0
                           or (cfs_interval_ms > 0 and cfs_cmds))
        self._monitor_wanted = bool(enabled)

        msg = {
            'op': 'configure_monitor',
            'enabled': bool(enabled),
            'motors': motors,
            'fault_interval_ms': int(fault_interval_ms),
            'temp_interval_ms': int(temp_interval_ms),
            'cfs_addr': int(cfs_addr),
            'cfs_interval_ms': int(cfs_interval_ms),
            'cfs_cmds': list(cfs_cmds),
        }
        if cfs_grace_ms is not None:
            msg['cfs_grace_ms'] = int(cfs_grace_ms)
        if cfs_suppress_ms is not None:
            msg['cfs_suppress_ms'] = int(cfs_suppress_ms)

        reply = self._busd_rpc_fast(msg, timeout=2.)
        ok = bool(reply and reply.get('ok'))
        self._monitor_configured = ok and bool(enabled)
        if ok and cfs is not None:
            cfs._busd_cfs_cfg = (int(cfs_addr), int(cfs_interval_ms),
                                 tuple(cfs_cmds))
        return ok

    def update_busd_monitor(self, **patch):
        """Send a partial configure_monitor update to k2busd."""
        if self._busd() is None:
            return False
        msg = {'op': 'configure_monitor'}
        msg.update(patch)
        reply = self._busd_rpc_fast(msg, timeout=2.)
        if reply and 'enabled' in reply:
            self._monitor_configured = bool(reply.get('enabled'))
        return bool(reply and reply.get('ok'))

    def suppress_busd_cfs(self, duration_s=5.):
        """Suppress k2busd background polling during a CFS actuation."""
        if not getattr(self, '_monitor_configured', False):
            return False
        now = self.reactor.monotonic()
        until = now + float(duration_s)
        if until <= getattr(self, '_cfs_suppressed_until', 0.) + 1.:
            return True
        ms = int(round(max(1., float(duration_s)) * 1000.))
        ok = self.update_busd_monitor(cfs_suppress_ms=ms)
        if ok:
            self._cfs_suppressed_until = until
        return ok

    def get_busd_monitor(self):
        """Fetch k2busd's cached RS485 monitor snapshot (<0.1 ms RAM lookup),
        or None if k2busd is unavailable or its monitor is disabled."""
        if self._busd() is None:
            return None
        reply = self._busd_rpc_fast({'op': 'get_monitor'}, timeout=1.)
        if (not reply or not isinstance(reply.get('motors'), dict)
                or not isinstance(reply.get('cfs'), dict)):
            return None
        if not reply.get('enabled'):
            if getattr(self, '_monitor_wanted', False):
                self.configure_busd_monitor()
            return None
        return reply

    def get_cached_protections(self, max_age):
        """Return {motor_name: detail_or_None} for RS485 bus motors from ONE
        k2busd get_monitor lookup when fresh within max_age seconds, or None
        if the monitor cache is inactive."""
        snap = self.get_busd_monitor()
        if snap is None or int(snap.get('fault_interval_ms') or 0) <= 0:
            return None
        max_age_ms = max(0., float(max_age)) * 1000.
        motors_snap = snap.get('motors') or {}
        out = {}
        for name, addr in getattr(self, 'bus_motors', ()):
            entry = motors_snap.get(name)
            if not isinstance(entry, dict) or entry.get('addr') != addr:
                continue
            prot = entry.get('protection')
            failures = int(entry.get('protection_failures') or 0)
            attempt_age = entry.get('protection_attempt_age_ms')
            if (isinstance(prot, dict) and failures == 0
                    and prot.get('raw')
                    and float(prot.get('age_ms', 1e12)) <= max_age_ms):
                try:
                    raw = bytes.fromhex(prot['raw'])
                    frame = proto.parse_frame(raw)
                    if proto.reply_problem(
                            raw, addr, proto.FUNC_PROTECTION) is None:
                        detail = proto.decode_protection(frame)
                        detail['raw'] = raw.hex(' ')
                        self.last_faults[name] = detail
                        out[name] = detail
                except ValueError:
                    pass
            elif (failures > 0 and attempt_age is not None
                  and float(attempt_age) <= max_age_ms):
                out[name] = None
        return out or None

    def _read_frame(self, timeout, read_len, match=None):
        # Poll between reactor pauses rather than block in a serial read: a
        # CFS stage can take 20+ s to answer, and klippy has to keep driving
        # its heaters meanwhile (a blocked reactor let the hotend drift and
        # tripped verify_heater mid tool change).
        # match = (addr, func) keeps reading past frames that fail the CRC
        # or are not the reply we asked for, and returns b'' at the deadline.
        deadline = self.reactor.monotonic() + timeout
        self.ser.timeout = 0
        buf = b''
        while True:
            buf += self.ser.read(256)
            if match is not None:
                frame, buf, rejects = proto.find_reply(
                    buf, match[0], match[1], max_len=read_len)
                self._note_rejects(rejects, match)
                if frame is not None:
                    return frame
            else:
                # Ignore any stale/noise bytes until the next frame preamble.
                start = buf.find(b'\xf7')
                buf = buf[start:] if start >= 0 else b''
                if len(buf) >= 3:
                    frame_len = buf[2]
                    if frame_len < 1 or frame_len + 3 > read_len:
                        return buf[:3]
                    if len(buf) >= frame_len + 3:
                        return buf[:frame_len + 3]
            now = self.reactor.monotonic()
            if now >= deadline:
                return b'' if match is not None else buf
            self.reactor.pause(min(deadline, now + 0.005))

    def _note_rejects(self, rejects, match):
        if not rejects:
            return
        for why in rejects:
            self.bus_errors[why] += 1
        # One log line per 10 s at most: a noisy bus must not flood the log
        now = self.reactor.monotonic()
        if now - self._reject_logged >= 10.:
            self._reject_logged = now
            logging.info("k2_motor_bus: skipped reply frames (%s) waiting "
                         "for addr %02x; totals %s", ",".join(rejects),
                         match[0], self.bus_errors)

    def xfer(self, addr, payload, read_len=64, timeout=0.2, check=None,
             retry=None):
        """Build and send a frame, then return one bounded response frame.

        With reply_check strict (or check=True) only a valid reply from addr
        is returned, else b''; motor reads are sent a second time when the
        first gets no valid reply. k2_cfs calls this too: CFS replies get the
        CRC and address checks but not the function check."""
        mode = self.reply_check
        if check is not None:
            mode = 'strict' if check else 'off'
        func = proto.request_func(addr, payload)
        match = (addr, func) if mode == 'strict' else None
        if retry is None:
            retry = mode == 'strict' and is_read_request(addr, payload)
        frame = self._build(addr, payload)
        with self._xfer_lock:
            reply = self._busd_xfer(addr, payload, read_len, timeout, mode,
                                    retry)
            if reply is not None:
                # k2busd ran the same checks, retry and log-mode validation
                resp = bytes.fromhex(reply.get('resp') or '')
                self._busd_account(reply, (addr, func))
                return frame, resp
            self._open()
            for attempt in range(2 if retry else 1):
                if attempt:
                    self.bus_errors['retries'] += 1
                self.ser.reset_input_buffer()
                self.ser.write(frame)
                self.ser.flush()
                resp = self._read_frame(timeout, read_len, match)
                if resp or not retry:
                    break
            else:
                self.bus_errors['read_failures'] += 1
        if mode == 'log' and resp:
            why = proto.reply_problem(resp, addr, func) \
                if len(resp) >= 6 else 'len'
            if why is not None:
                self._note_rejects([why], (addr, func))
        return frame, resp

    # kept for any older references
    _xfer = xfer

    def _build_config(self):
        self.e_send = self.e_mcu.lookup_query_command(
            "transparent_send oid=%c write=%*s timeout_ms=%u",
            "transparent_response oid=%c read=%*s", oid=self.e_oid,
            cq=self.e_mcu.alloc_command_queue())

    def _build_pin_config(self, chip):
        chip['set'] = chip['mcu'].lookup_command(
            "update_digital_out oid=%c value=%c")
        chip['query'] = chip['mcu'].lookup_query_command(
            "query_gpio_status oid=%c gpio_pin=%c",
            "gpio_status oid=%c status=%c", oid=chip['oid'])

    def _read_wake_pins(self):
        return [chip['query'].send([chip['oid'], pin])['status']
                for name, pin, oid, value, chip in self.wake_pins]

    def _describe_pins(self, levels):
        return " ".join("%s=%d" % (pin[0], level)
                        for pin, level in zip(self.wake_pins, levels))

    def _hold_wake_pins(self):
        """Set the wake levels; return the levels to put back afterwards."""
        before = self._read_wake_pins()
        for name, pin, oid, value, chip in self.wake_pins:
            chip['set'].send([oid, value])
        logging.info("k2_motor_bus: wake pins before %s, held %s",
                     self._describe_pins(before),
                     self._describe_pins(self._read_wake_pins()))
        return before

    def _release_wake_pins(self, before):
        # Put back what the steppers left. A stepper flips its dir pin
        # relative to the current level, so forcing a level here would
        # reverse its later moves (after a print the extruder dir is often
        # left high).
        for (name, pin, oid, value, chip), level in zip(self.wake_pins,
                                                         before):
            chip['set'].send([oid, level])
        logging.info("k2_motor_bus: wake pins released %s",
                     self._describe_pins(self._read_wake_pins()))

    def e_xfer(self, addr, payload, timeout_ms=50):
        """Send a frame on the extruder motor bus behind the nozzle MCU.

        The bridge hands back whatever its receive buffer holds as soon as
        there is something in it, so a reply that lands after the bridge
        has answered sits there until the next request, which then gets
        the previous reply (11-03: every MOTOR_VALUES read on E was one
        request behind). Drain the buffer first, and when the read comes
        back without a whole frame, collect the rest with a second read."""
        frame = self._build(addr, payload)
        # One query at a time: the safety watch and the temperature poll
        # both talk to this bus from reactor timers
        with self._e_lock:
            self.e_send.send([self.e_oid, b'', 2])
            params = self.e_send.send([self.e_oid, frame, timeout_ms])
            data = bytes(params['read'])
            if proto.find_reply(data, addr, proto.request_func(
                    addr, payload))[0] is None:
                more = self.e_send.send([self.e_oid, b'', timeout_ms])
                data += bytes(more['read'])
        return frame, data

    # --- motor wake-up ---
    def _handle_ready(self):
        self.reactor.register_callback(lambda eventtime: self._start_up())

    def _start_up(self):
        if self.init_motors:
            self.wake_motors()
        if self.cfs_detect:
            self.address_cfs()
        self.configure_busd_monitor()
        if self.temp_sensors and self.motors_ready:
            try:
                self.read_temps()
            except Exception:
                logging.exception("k2_motor_bus: initial temperature read failed")
        if self.temp_poll_interval:
            self.reactor.register_timer(
                self._poll_temps,
                self.reactor.monotonic() + self.temp_poll_interval)

    def _cfs_reply_mode(self, resp, cmd):
        """The mode in a CFS 00 a0/a1/a2 reply: 0 app, 1 loader, or None."""
        if self._cfs_reply_uniid(resp, cmd) is None:
            return None
        return bytes(resp[3:-1])[3]

    def _cfs_start_app(self):
        """A CFS powered up while the printer runs waits in its loader. The
        loader-to-app broadcast (00 0b 01 to 0xff, Jacob10383's start_app)
        starts its firmware; it answers about 2 s later."""
        self.xfer(0xff, (0x00, 0x0b, 0x01), timeout=0.05)
        self._pause(2.0)

    def _cfs_answer(self):
        """Ask the CFS at cfs_addr (00 a2), starting its firmware if it is
        still in the loader. Returns the reply or b''."""
        resp = self.xfer(self.cfs_addr, CFS_BOX_STATE)[1]
        if resp and self._cfs_reply_mode(resp, 0xa2) == 1:
            logging.info("k2_motor_bus: CFS in loader mode; starting it")
            self._cfs_start_app()
            resp = self.xfer(self.cfs_addr, CFS_BOX_STATE)[1]
            if resp and self._cfs_reply_mode(resp, 0xa2) == 1:
                logging.warning("k2_motor_bus: CFS stayed in loader mode")
                return b''
        return resp

    def _cfs_reply_uniid(self, resp, cmd):
        """The 12-byte unique id in a CFS 00 a0/a1/a2 reply
        (00 <cmd> <type 1> <mode> <uniid>), or None."""
        if not resp or len(resp) < 5 or not proto.check_crc(resp):
            return None
        p = bytes(resp[3:-1])
        if len(p) < 16 or p[1] != cmd or p[2] != 1 or not any(p[4:16]):
            return None
        return p[4:16]

    def address_cfs(self):
        """Find the CFS and give it its bus address if it lost it at
        power-off. Returns True when a CFS answers at cfs_addr.

        An addressed CFS answers 00 a2 at cfs_addr. One that lost its address
        is given it with 00 a0 <addr> <uniid> to 0xfe: first with cfs_uniid
        when set, then with the id it reports to the 00 a1 discover broadcast
        (stock auto_addr / Jacob10383's AutoAddressClient), so any CFS is
        found without a configured id. cfs_detected stays None (searching)
        until the answer is known."""
        try:
            resp = self._cfs_answer()
            if resp:
                self.cfs_detected = True
                self.cfs_found_uniid = self._cfs_reply_uniid(resp, 0xa2)
                return True
            for attempt in range(2):
                ids = [self.cfs_uniid] if self.cfs_uniid else []
                found = self._cfs_reply_uniid(self.xfer(
                    0xfe, (0x00, 0xa1, 0xfe, 0xfe), timeout=1.)[1], 0xa1)
                if found and found not in ids:
                    ids.append(found)
                for uniid in ids:
                    self.xfer(0xfe, (0x00, 0xa0, self.cfs_addr) +
                              tuple(uniid))
                    self._pause(0.5)
                    resp = self._cfs_answer()
                    if resp:
                        self.cfs_detected = True
                        self.cfs_found_uniid = (
                            self._cfs_reply_uniid(resp, 0xa2) or uniid)
                        logging.info("k2_motor_bus: CFS %s given address %d",
                                     uniid.hex(), self.cfs_addr)
                        return True
                self._pause(0.5)
        except Exception:
            logging.exception("k2_motor_bus: CFS addressing failed")
        logging.warning("k2_motor_bus: no CFS answers at address %d",
                        self.cfs_addr)
        self.cfs_detected = False
        return False

    def _pause(self, delay):
        self.reactor.pause(self.reactor.monotonic() + delay)

    def _start_motor(self, name, addr, send, steps):
        for attempt in range(3):
            resp = send(addr, HANDSHAKE)
            if len(resp) >= 6 and resp[4] == 0x0e and resp[5] == addr:
                break
            self._pause(0.5)
        else:
            logging.warning("k2_motor_bus: motor %s (%02x) did not answer "
                            "the handshake", name, addr)
            return False
        for payload in steps:
            send(addr, payload)
        return True

    def _read_params(self, name, addr):
        values = []
        near_zero = {}
        for pid in PARAM_IDS:
            resp = self.xfer(addr, (0x00, 0x06, 0x02, pid))[1]
            entry = proto.SYS_PARAMS_BY_ID.get(pid)
            vtype = entry[1] if entry is not None else 'float'
            width = proto.PARAM_TYPE_FORMATS[vtype][1]
            value = None
            if len(resp) == 6 + width:
                try:
                    value = proto.decode_param_value(
                        resp[5:5 + width], vtype)
                except ValueError:
                    value = None
            elif len(resp) >= 10:
                value = struct.unpack('<f', resp[5:9])[0]
            values.append("%02x=%s" % (pid, '?' if value is None
                                       else "%g" % value))
            if pid in proto.CALIBRATION_PARAM_IDS:
                near_zero[pid] = proto.is_near_zero_calibration(value)
        # Electrical offset (09) and its error (19): near zero means the
        # motor was never calibrated (check from Jacob10383's firmware). The
        # K2 Plus motors read 19 = 0.15 on all four axes with 09 normal
        # (137-346) and home and probe to 0.0025 mm (11-01), so 19 alone is
        # not evidence: warn when the offset itself is near zero.
        if near_zero.get(0x09):
            self.calibration_warnings.append(
                "motor %s (%02x) calibration offset (param 09) is near zero: "
                "it may not be calibrated" % (name.upper(), addr))
        elif near_zero.get(0x19):
            logging.info("k2_motor_bus: motor %s param 19 at or below %.2f "
                         "with param 09 normal (K2 Plus motors read 0.15)",
                         name, proto.CALIBRATION_NEAR_ZERO)
        done = self.xfer(addr, END_PARAM_READ)[1]
        logging.info("k2_motor_bus: motor %s params %s, end %s", name,
                     " ".join(values), done.hex(' ') if done else '(none)')

    def _sys_param_cache(self):
        cache = getattr(self, '_verified_sys_params', None)
        if cache is None:
            cache = {}
            self._verified_sys_params = cache
        return cache

    def _configured_x_kp_override(self):
        for pid, param_name, vtype, target in getattr(
                self, 'param_overrides', {}).get('x', ()):
            if pid == 0x46:
                return param_name, vtype, target
        return None

    def _note_verified_sys_param(self, name, param_id, value,
                                 value_type='float'):
        pid = int(param_id)
        self._sys_param_cache()[(name, pid)] = value
        if name == 'x' and pid == 0x46:
            ov = self._configured_x_kp_override()
            if ov is not None:
                _pname, vtype, target = ov
                if proto.param_values_match(value, target, vtype):
                    self._temp_x_kp = None
                else:
                    self._temp_x_kp = float(value)
            else:
                self._temp_x_kp = None

    def restore_x_kp_if_needed(self, reason="MOTOR_STALL_MODE DATA=2"):
        """If motor x (0x81) has a configured 0x46 (Kp) override and a temporary
        homing/calibration write left it un-restored (e.g. Kp=300 after an
        aborted XY homing), restore the configured Kp idempotently."""
        ov = self._configured_x_kp_override()
        if ov is None:
            return False
        param_name, vtype, target = ov
        temp_val = getattr(self, '_temp_x_kp', None)
        cached = self._sys_param_cache().get(('x', 0x46))
        if temp_val is None and (
                cached is None
                or proto.param_values_match(cached, target, vtype)):
            return False
        res = self.set_sys_param('x', 0x46, target, vtype)
        if not res.get('ok'):
            logging.warning(
                "k2_motor_bus: %s failed restoring motor x %s (0x46) "
                "target=%g: %s", reason, param_name, target, res)
            return False
        logging.info(
            "k2_motor_bus: %s restored motor x %s (0x46) = %g (was %s)",
            reason, param_name, res['value'],
            "%g" % temp_val if temp_val is not None else "unverified")
        return True

    def read_sys_param(self, name, param_id, value_type=None, timeout=0.2):
        """Read one RAM system parameter (00 06 02 <id>), or None."""
        if value_type is None:
            entry = proto.SYS_PARAMS_BY_ID.get(int(param_id))
            value_type = entry[1] if entry is not None else 'float'
        frame, _raw = self.motor_request(
            name, proto.build_sys_param_read(param_id), timeout=timeout)
        if frame is None:
            return None
        try:
            val = proto.decode_param_value(frame['payload'], value_type)
        except ValueError as exc:
            logging.warning("k2_motor_bus: motor %s read param 0x%02x failed: "
                            "%s", name, int(param_id), exc)
            return None
        self._note_verified_sys_param(name, param_id, val, value_type)
        return val

    def write_sys_param(self, name, param_id, value, value_type=None,
                        timeout=0.2):
        """Write one RAM system parameter (00 06 01 <id> <val>). Does NOT send
        apply (00 06 03); call apply_sys_params() after writing."""
        if value_type is None:
            entry = proto.SYS_PARAMS_BY_ID.get(int(param_id))
            value_type = entry[1] if entry is not None else 'float'
        pid = int(param_id)
        payload = proto.build_sys_param_write(pid, value, value_type)
        self._sys_param_cache().pop((name, pid), None)
        frame, raw = self.motor_request(name, payload, timeout=timeout)
        if frame is None:
            return False, None, raw
        if frame['payload'] == bytes((proto.SYS_PARAM_UNREADABLE,)):
            return False, frame, raw
        if name == 'x' and pid == 0x46:
            ov = self._configured_x_kp_override()
            if ov is not None and not proto.param_values_match(
                    value, ov[2], ov[1]):
                self._temp_x_kp = float(value)
        return True, frame, raw

    def apply_sys_params(self, name, timeout=0.2):
        """Commit pending RAM parameter writes on one motor (00 06 03)."""
        frame, raw = self.motor_request(
            name, proto.SYS_PARAM_APPLY_PAYLOAD, timeout=timeout)
        return frame is not None, frame, raw

    def set_sys_param(self, name, param_id, value, value_type=None,
                      timeout=0.2):
        """Write one RAM parameter, apply (00 06 03), and read-back verify."""
        if value_type is None:
            entry = proto.SYS_PARAMS_BY_ID.get(int(param_id))
            value_type = entry[1] if entry is not None else 'float'
        ok, _frame, _raw = self.write_sys_param(
            name, param_id, value, value_type, timeout=timeout)
        if not ok:
            return {'ok': False, 'op': 'write_error', 'value': None,
                    'applied': False}
        applied, _aframe, _araw = self.apply_sys_params(name, timeout=timeout)
        verified = self.read_sys_param(
            name, param_id, value_type, timeout=timeout)
        if verified is None:
            return {'ok': False, 'op': 'verify_error', 'value': None,
                    'applied': applied}
        if not proto.param_values_match(verified, value, value_type):
            return {'ok': False, 'op': 'verify_mismatch', 'value': verified,
                    'applied': applied}
        return {'ok': True, 'op': 'write', 'value': verified,
                'applied': applied}

    def _apply_param_overrides(self, name):
        """Apply configured RAM overrides for one motor: read-before-write,
        write diffs, send apply once, then read-back verify (after Jacob10383's
        apply_overrides)."""
        specs = self.param_overrides.get(name)
        if not specs:
            return []
        changed = []
        actions = []
        for pid, param_name, vtype, target in specs:
            current = self.read_sys_param(name, pid, vtype)
            if current is None:
                msg = ("motor %s param %s (0x%02x): read failed"
                       % (name.upper(), param_name, pid))
                self.param_override_warnings.append(msg)
                actions.append({'pid': pid, 'name': param_name,
                                'op': 'read_error', 'target': target,
                                'value': None})
                continue
            if proto.param_values_match(current, target, vtype):
                actions.append({'pid': pid, 'name': param_name,
                                'op': 'unchanged', 'target': target,
                                'value': current})
                continue
            ok, _frame, _raw = self.write_sys_param(name, pid, target, vtype)
            if not ok:
                msg = ("motor %s param %s (0x%02x): write %g failed"
                       % (name.upper(), param_name, pid, target))
                self.param_override_warnings.append(msg)
                actions.append({'pid': pid, 'name': param_name,
                                'op': 'write_error', 'target': target,
                                'value': current})
                continue
            changed.append((pid, param_name, vtype, target, current))
        if changed:
            applied, _aframe, _araw = self.apply_sys_params(name)
            if not applied:
                self.param_override_warnings.append(
                    "motor %s: param apply (00 06 03) got no reply"
                    % (name.upper(),))
            summary = []
            for pid, param_name, vtype, target, before in changed:
                verified = self.read_sys_param(name, pid, vtype)
                if verified is None:
                    msg = ("motor %s param %s (0x%02x): read-back failed "
                           "after write %g"
                           % (name.upper(), param_name, pid, target))
                    self.param_override_warnings.append(msg)
                    actions.append({'pid': pid, 'name': param_name,
                                    'op': 'verify_error', 'target': target,
                                    'value': None})
                elif not proto.param_values_match(verified, target, vtype):
                    msg = ("motor %s param %s (0x%02x): read-back %g != "
                           "target %g"
                           % (name.upper(), param_name, pid, verified, target))
                    self.param_override_warnings.append(msg)
                    actions.append({'pid': pid, 'name': param_name,
                                    'op': 'verify_mismatch', 'target': target,
                                    'value': verified})
                else:
                    summary.append("%02x=%g (was %g)" % (pid, verified, before))
                    actions.append({'pid': pid, 'name': param_name,
                                    'op': 'write', 'target': target,
                                    'value': verified})
            if summary:
                logging.info("k2_motor_bus: motor %s overrides applied: %s",
                             name, ", ".join(summary))
        else:
            logging.info("k2_motor_bus: motor %s overrides already match (%d)",
                         name, len(specs))
        self.param_overrides_applied[name] = {
            a['name']: a['op'] for a in actions}
        return actions

    def wake_motors(self):
        """Replay stock motor_control's start-up handshake. After a power
        cycle one driver can miss the first pass, so repeat it a few times."""
        for attempt in range(1, WAKE_ATTEMPTS + 1):
            if self._wake_once():
                break
            logging.warning("k2_motor_bus: wake pass %d of %d incomplete: %s",
                            attempt, WAKE_ATTEMPTS, self.motors)
        self.motors_ready = bool(self.motors) and all(self.motors.values())
        logging.info("k2_motor_bus: motors %s, ready=%s", self.motors,
                     self.motors_ready)
        for msg in self.calibration_warnings:
            logging.warning("k2_motor_bus: %s", msg)
            self.gcode.respond_raw("!! Motor check: %s" % (msg,))
        for msg in self.param_override_warnings:
            logging.warning("k2_motor_bus: %s", msg)
            self.gcode.respond_raw("!! Motor param override: %s" % (msg,))
        if self.motors_ready:
            self.configure_busd_monitor()
        return self.motors_ready

    def _wake_once(self):
        before = None
        self.motors = {}
        self.calibration_warnings = []
        self.param_override_warnings = []
        self.param_overrides_applied = {}
        self._sys_param_cache().clear()
        self._temp_x_kp = None
        try:
            bus = lambda addr, payload: self.xfer(addr, payload)[1]
            if self.wake_pins:
                before = self._hold_wake_pins()
                self._pause(0.7)
            self.xfer(0xff, WAKE, timeout=0.05)
            if self.e_send is not None:
                self.e_xfer(0xff, WAKE, timeout_ms=20)
            self._pause(self.wake_delay)
            for name, addr in self.bus_motors:
                self.motors[name] = self._start_motor(
                    name, addr, bus, (STATUS, CLEAR_ERRORS, CLEAR_ERRORS))
            if before is not None:
                self._release_wake_pins(before)
                before = None
            for name, addr in self.bus_motors:
                if self.motors[name]:
                    self._read_params(name, addr)
                    if self.param_overrides.get(name):
                        self._apply_param_overrides(name)
            if self.e_send is not None:
                ebus = lambda addr, payload: self.e_xfer(addr, payload)[1]
                for addr in self.extruder_addrs:
                    self.motors['e'] = self._start_motor(
                        'e', addr, ebus, ((0x00, 0x11, 0x02), STATUS,
                                          CLEAR_ERRORS, CLEAR_ERRORS))
                    if self.motors['e']:
                        self.extruder_addr = addr
                        break
                if self.motors['e']:
                    self._log_extruder_addr()
                    self._check_extruder_build_defaults()
                    if self.param_overrides.get('e'):
                        self._apply_param_overrides('e')
        except Exception:
            logging.exception("k2_motor_bus: motor wake-up failed")
        if before is not None:
            self._release_wake_pins(before)
        return bool(self.motors) and all(self.motors.values())

    # --- protection, stall mode, temperature, address ---
    def motor_addr(self, name):
        return (self.extruder_addr if name == 'e'
                else dict(self.bus_motors)[name])

    def motor_names(self):
        names = [name for name, addr in self.bus_motors]
        if self.e_send is not None:
            names.append('e')
        return names

    def motor_request(self, name, payload, addr=None, timeout=0.2):
        """Send a request to motor x, y or e (via the nozzle MCU). Returns
        (parsed reply or None, raw reply bytes). Only a whole, valid reply
        from addr that echoes our function byte is parsed."""
        if addr is None:
            addr = self.motor_addr(name)
        func = proto.request_func(addr, payload)
        if name == 'e':
            if self.e_send is None:
                return None, b''
            # The nozzle MCU hands back whatever it read; find the reply
            for attempt in range(2 if is_read_request(addr, payload) else 1):
                raw = self.e_xfer(addr, payload)[1]
                resp = proto.find_reply(raw, addr, func)[0]
                if resp is not None:
                    break
        else:
            raw = resp = self.xfer(addr, payload, timeout=timeout)[1]
        try:
            frame = proto.parse_frame(resp)
        except ValueError:
            return None, raw
        if proto.reply_problem(resp, addr, func) is not None:
            return None, raw
        return frame, raw

    def query_protection(self, name, addr=None):
        """Decoded protection status (00 0c 0b) of one motor, or None when
        it gives no valid reply."""
        frame, raw = self.motor_request(name, STATUS, addr)
        if frame is None:
            return None
        detail = proto.decode_protection(frame)
        detail['raw'] = raw.hex(' ')
        self.last_faults[name] = detail
        return detail

    def clear_faults(self, name, addr=None):
        # No reply; stock sends it twice
        if addr is None:
            addr = self.motor_addr(name)
        for i in range(2):
            if name == 'e':
                if self.e_send is not None:
                    self.e_xfer(addr, CLEAR_ERRORS)
            else:
                self.xfer(addr, CLEAR_ERRORS, timeout=.05)

    def recover_faults(self, names=None, always_clear=False, addrs=None):
        """Read, clear what is latched, read again (after Jacob10383's
        recover_faults_for_homing_start). always_clear clears every motor
        even when it reads clean or does not answer. Returns (before, after,
        errors still latched after the clear)."""
        names = tuple(names or self.motor_names())
        addrs = addrs or {}
        before = dict((n, self.query_protection(n, addrs.get(n)))
                      for n in names)
        after = dict(before)
        for n in names:
            d = before[n]
            if always_clear or (d is not None
                                and (d['active'] or d['status'])):
                self.clear_faults(n, addrs.get(n))
                after[n] = self.query_protection(n, addrs.get(n))
        persistent = dict((n, d) for n, d in after.items()
                          if d is not None and d['has_error'])
        return before, after, persistent

    @staticmethod
    def describe_faults(details):
        return ", ".join("%s: %s" % (n.upper(), "no reply" if d is None
                                     else proto.describe_protection(d))
                         for n, d in sorted(details.items()))

    def _stall_ack(self, resp, addr):
        try:
            frame = proto.parse_frame(resp)
        except ValueError:
            return None
        if (proto.reply_problem(resp, addr, proto.FUNC_STALL_MODE)
                or not frame['payload']):
            return None
        return frame['payload'][0]

    def set_stall_mode(self, mode):
        """Send the stall mode to X and Y. The motor echoes the mode it
        took (Jacob10383's set_stall_mode validator); a missing echo gets
        one more try. Returns [(name, addr, confirmed, frame, resp)]."""
        results = []
        attempts = 1 if self.stall_mode_check == 'off' else 2
        for name, addr in self.stall_motors:
            for attempt in range(attempts):
                frame, resp = self.xfer(addr, [0x00, proto.FUNC_STALL_MODE,
                                               mode])
                ok = self._stall_ack(resp, addr) == mode
                if ok:
                    break
            results.append((name, addr, ok, frame, resp))
        return results

    def read_value(self, name, index):
        """One 'get value' (00 08 <index>) float from motor x, y or e, or
        None without a valid 4-byte reply."""
        frame, raw = self.motor_request(
            name, (0x00, proto.FUNC_GET, index), timeout=0.1)
        if frame is None or len(frame['payload']) != 4:
            return None
        return proto.decode_float(frame['payload'])

    def read_temp(self, name):
        temp = self.read_value(name, proto.GET_MCU_TEMP)
        return None if temp is None else round(temp, 1)

    def _motor_name(self, gcmd):
        name = gcmd.get('MOTOR', 'e').lower()
        if name not in self.motor_names():
            raise gcmd.error("MOTOR must be one of %s"
                             % (", ".join(self.motor_names()),))
        return name

    def _indices(self, gcmd, default):
        try:
            return [int(i, 0) for i in gcmd.get('INDEX', default).split(',')]
        except ValueError:
            raise gcmd.error("INDEX must be numbers separated by commas,"
                             " e.g. INDEX=5,6,0x11")

    def cmd_MOTOR_VALUES(self, gcmd):
        name = self._motor_name(gcmd)
        indices = self._indices(gcmd, '5,6,7,8,0x11')
        parts = []
        for index in indices:
            value = self.read_value(name, index)
            parts.append("%s(%02x)=%s" % (
                proto.GET_LABELS.get(index, 'value'), index,
                '?' if value is None else "%.4f" % value))
        gcmd.respond_info("Motor %s: %s" % (name.upper(), " ".join(parts)))

    def cmd_MOTOR_GET_PROBE(self, gcmd):
        """Raw replies to 00 08 <n> for a range of n, to find what else the
        controller exposes. Reads only; the reply's payload is shown as hex
        and, when it is 4 bytes, as a float."""
        name = self._motor_name(gcmd)
        first = gcmd.get_int('FIRST', 0, minval=0, maxval=255)
        last = gcmd.get_int('LAST', 0x1f, minval=first, maxval=255)
        lines = []
        for index in range(first, last + 1):
            frame, raw = self.motor_request(
                name, (0x00, proto.FUNC_GET, index), timeout=0.1)
            if frame is None:
                lines.append("%02x: %s" % (index, raw.hex(' ') or 'no reply'))
                continue
            payload = bytes(frame['payload'])
            text = payload.hex(' ') or '(empty)'
            if len(payload) == 4:
                text += " = %g" % (proto.decode_float(payload),)
            lines.append("%02x: status %02x %s" % (index, frame['status'],
                                                  text))
        gcmd.respond_info("Motor %s get-value probe:\n%s"
                          % (name.upper(), "\n".join(lines)))

    # --- motor value log ---
    def cmd_MOTOR_LOG_START(self, gcmd):
        if self.motor_log is not None:
            raise gcmd.error("Motor log is already running")
        name = self._motor_name(gcmd)
        interval = gcmd.get_float('INTERVAL', 0.1, minval=0.02, maxval=5.)
        indices = self._indices(gcmd, '5,6,8')
        self.motor_log = {'motor': name, 'interval': interval,
                          'indices': indices, 'rows': [], 'misses': 0,
                          'timer': None}
        self.motor_log['timer'] = self.reactor.register_timer(
            self._motor_log_poll, self.reactor.NOW)
        gcmd.respond_info("Motor %s log started: %s every %.0f ms"
                          % (name.upper(),
                             ",".join(proto.GET_LABELS.get(i, '%02x' % i)
                                      for i in indices),
                             interval * 1000.))

    def _motor_log_poll(self, eventtime):
        log = self.motor_log
        if log is None:
            return self.reactor.NEVER
        try:
            toolhead = self.printer.lookup_object('toolhead')
            mcu = self.printer.lookup_object('mcu')
            print_time = mcu.estimated_print_time(eventtime)
            extruder = toolhead.get_extruder()
            cmd_e = (extruder.find_past_position(print_time)
                     if hasattr(extruder, 'find_past_position') else 0.)
            values = [self.read_value(log['motor'], i)
                      for i in log['indices']]
            if any(v is None for v in values):
                log['misses'] += 1
            log['rows'].append((print_time, eventtime, cmd_e, values))
        except Exception:
            logging.exception("k2_motor_bus: motor log sample failed")
        return self.reactor.monotonic() + log['interval']

    def cmd_MOTOR_LOG_STOP(self, gcmd):
        log = self.motor_log
        if log is None:
            raise gcmd.error("Motor log is not running")
        self.reactor.unregister_timer(log['timer'])
        self.motor_log = None
        try:
            base = self._write_motor_log(gcmd.get('NAME', 'motor_log'), log)
        except OSError as e:
            # A gcode error, not an internal one: that would shut Klipper
            # down over a log file
            raise gcmd.error("Motor log not written: %s" % (e,))
        gcmd.respond_info("Motor %s log: %d samples (%d with a missed "
                          "read) -> %s" % (log['motor'].upper(),
                                           len(log['rows']), log['misses'],
                                           base))

    def _log_dir(self):
        if self.log_dir:
            return self.log_dir
        pa_log = self.printer.lookup_object('pa_pressure_log', None)
        if pa_log is not None and getattr(pa_log, 'out_dir', None):
            return pa_log.out_dir
        config_file = self.printer.get_start_args().get('config_file', '')
        return os.path.join(os.path.dirname(config_file), 'pa_logs')

    def _write_motor_log(self, name, log):
        log_dir = self._log_dir()
        os.makedirs(log_dir, exist_ok=True)
        base = os.path.join(log_dir, name + '_motor.csv')
        labels = [proto.GET_LABELS.get(i, 'get%02x' % i)
                  for i in log['indices']]
        with open(base, 'w') as f:
            f.write("print_time,monotonic,cmd_e," + ",".join(labels) + "\n")
            for print_time, mono, cmd_e, values in log['rows']:
                f.write("%.6f,%.6f,%.4f,%s\n" % (
                    print_time, mono, cmd_e,
                    ",".join('' if v is None else "%.6f" % v
                             for v in values)))
        return base

    def _record_temp(self, name, temp):
        temp_sensors = getattr(self, 'temp_sensors', {})
        self.temps[name] = temp
        sensor = temp_sensors.get(name)
        if sensor is not None:
            sensor.note(temp)
        if temp > self.temp_warn and name not in self._temp_hot:
            self._temp_hot.add(name)
            msg = ("Motor %s controller MCU at %.0f C (warning above "
                   "%.0f C, firmware limit %.0f C)"
                   % (name.upper(), temp, self.temp_warn,
                      proto.MCU_TEMP_MAX))
            logging.warning("k2_motor_bus: %s", msg)
            self.gcode.respond_raw("!! %s" % (msg,))
        elif temp < self.temp_warn - TEMP_HYSTERESIS:
            self._temp_hot.discard(name)

    def read_temps(self):
        for name in self.motor_names():
            temp = self.read_temp(name)
            if temp is None:
                continue
            self._record_temp(name, temp)
        return dict(self.temps)

    def _read_temps_cached(self, max_age):
        """Read RS485 motor temperatures from ONE k2busd get_monitor lookup
        plus extruder 'e' over nozzle_mcu. Returns True if served from
        k2busd's monitor cache, False to fall back to synchronous reads."""
        snap = self.get_busd_monitor()
        if snap is None or int(snap.get('temp_interval_ms') or 0) <= 0:
            return False
        max_age_ms = max(0., float(max_age)) * 1000.
        motors_snap = snap.get('motors') or {}
        cached = {}
        for name, addr in getattr(self, 'bus_motors', ()):
            entry = motors_snap.get(name)
            if not isinstance(entry, dict) or entry.get('addr') != addr:
                continue
            tinfo = entry.get('temp')
            failures = int(entry.get('temp_failures') or 0)
            attempt_age = entry.get('temp_attempt_age_ms')
            if (isinstance(tinfo, dict) and failures == 0
                    and tinfo.get('temp_c') is not None
                    and float(tinfo.get('age_ms', 1e12)) <= max_age_ms):
                cached[name] = round(float(tinfo['temp_c']), 1)
            elif (failures > 0 and attempt_age is not None
                  and float(attempt_age) <= max_age_ms):
                cached[name] = None
        if not cached:
            return False
        for name in self.motor_names():
            temp = cached[name] if name in cached else self.read_temp(name)
            if temp is not None:
                self._record_temp(name, temp)
        return True

    def _bus_quiet(self, eventtime):
        if getattr(self, 'stall_armed', False):
            return False
        if self._xfer_lock.test() or self._e_lock.test():
            return False
        cfs = self.printer.lookup_object('k2_cfs', None)
        last = getattr(cfs, 'last_actuation_time', 0.)
        return not (last and eventtime - last < CFS_QUIET_TIME)

    def _poll_temps(self, eventtime):
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        if not self.motors_ready:
            return eventtime + self.temp_poll_interval
        if not self._bus_quiet(eventtime):
            return eventtime + 1.
        try:
            max_age = max(2. * float(self.temp_poll_interval), 5.)
            if not (self._busd() is not None
                    and self._read_temps_cached(max_age)):
                self.read_temps()
        except Exception:
            logging.exception("k2_motor_bus: temperature poll failed")
        return self.reactor.monotonic() + self.temp_poll_interval

    def read_extruder_addr(self):
        """Ask the extruder controller its address with a broadcast 00 0e 02
        (it is the only device on its bus). 0x80 means it has none latched;
        None means no reply. Diagnostic only: we keep using extruder_addr."""
        frame, raw = self.motor_request('e', HANDSHAKE, addr=0xff)
        addr = None
        if (frame is not None and frame['func'] == proto.FUNC_READ_ADDR
                and len(frame['payload']) == 1):
            addr = frame['payload'][0]
        self.e_reported_addr = addr
        return addr

    def _log_extruder_addr(self):
        addr = self.read_extruder_addr()
        if addr == self.extruder_addr:
            logging.info("k2_motor_bus: extruder controller reports address "
                         "%02x", addr)
        else:
            logging.warning("k2_motor_bus: extruder controller reports "
                            "address %s, expected %02x",
                            "(no reply)" if addr is None else "%02x" % addr,
                            self.extruder_addr)

    def _check_extruder_build_defaults(self):
        """Read-only RAM check (0x29 motor_param_R, 0x2b motor_param_Ke) to
        warn if an extruder board holds bus-motor build defaults."""
        readings = {}
        for pid, _expected in proto.EXTRUDER_BUS_RAM_SIGNATURE:
            readings[pid] = self.read_sys_param('e', pid, 'float')
        if proto.is_extruder_bus_signature(readings):
            self.calibration_warnings.append(
                "extruder motor controller reads bus-motor defaults "
                "(R=%.2f ohm, Ke=%.4f instead of ~2.0 ohm / 0.0463): check "
                "extruder motor firmware"
                % (readings[0x29], readings[0x2b]))
        elif all(v is not None for v in readings.values()):
            logging.info("k2_motor_bus: extruder motor params R=%.2f ohm "
                         "Ke=%.4f (ok)", readings[0x29], readings[0x2b])

    def get_status(self, eventtime):
        faults = dict((n, {'status': d['status'],
                           'error_code': d['error_code'],
                           'warning_code': d['warning_code'],
                           'errors': list(d['errors']),
                           'warnings': list(d['warnings'])})
                      for n, d in self.last_faults.items())
        return {'motors_ready': self.motors_ready,
                'motors': dict(self.motors),
                'faults': faults,
                'temps': dict(self.temps),
                'e_reported_addr': self.e_reported_addr,
                'calibration_warnings': list(self.calibration_warnings),
                'param_override_warnings': list(
                    getattr(self, 'param_override_warnings', ())),
                'stall_armed': bool(getattr(self, 'stall_armed', False)),
                'x_kp_unrestored': getattr(self, '_temp_x_kp', None) is not None,
                'bus_errors': dict(self.bus_errors)}

    # --- gcode ---
    def cmd_MOTOR_STALL_MODE(self, gcmd):
        mode = gcmd.get_int('DATA', 1, minval=0, maxval=255)
        # hark_safety leaves the bus alone while stall homing is armed
        self.stall_armed = mode == 1
        self.stall_changed = self.reactor.monotonic()
        # and so does every other k2busd client
        self._busd_quiet(mode == 1)
        if mode == 1 and self.homing_fault_check != 'off':
            # Their homing start: a fault latched from before must not be
            # mistaken for the stall that ends the homing move
            before, after, persistent = self.recover_faults(('x', 'y'))
            if persistent:
                msg = ("motor error still latched after a clear: %s"
                       % (self.describe_faults(persistent),))
                logging.warning("k2_motor_bus: %s", msg)
                if self.homing_fault_check == 'abort':
                    raise gcmd.error("MOTOR_STALL_MODE: %s. Homing stopped; "
                                     "check the axis, then power cycle"
                                     % (msg,))
                gcmd.respond_raw("!! MOTOR_STALL_MODE: %s" % (msg,))
        frames = []
        missing = []
        confirmed = []
        for name, addr, ok, frame, resp in self.set_stall_mode(mode):
            frames.append("addr %02x: sent %s resp %s%s"
                          % (addr, frame.hex(' '),
                             resp.hex(' ') if resp else '(none)',
                             " (confirmed)" if ok else ""))
            (confirmed if ok else missing).append(
                name.upper() if ok else "%s (%02x)" % (name.upper(), addr))
        logging.info("k2_motor_bus: MOTOR_STALL_MODE DATA=%d\n%s", mode,
                     "\n".join(frames))
        meaning = {1: "homing (a stall ends the move)",
                   2: "print protection (a stall or tracking error stops "
                      "the print)"}.get(mode, "mode %d" % mode)
        gcmd.respond_info("Motors %s: stall mode %d, %s%s" % (
            ", ".join(confirmed) or "none", mode, meaning,
            ("\n" + "\n".join(frames)) if self.console_frames else ""))
        if missing and self.stall_mode_check != 'off':
            msg = ("stall mode %d not confirmed by motor %s"
                   % (mode, ", ".join(missing)))
            logging.warning("k2_motor_bus: %s", msg)
            if self.stall_mode_check == 'abort':
                raise gcmd.error("MOTOR_STALL_MODE: %s. Homing stopped"
                                 % (msg,))
            gcmd.respond_raw("!! MOTOR_STALL_MODE: %s" % (msg,))
        if mode == 2:
            self.restore_x_kp_if_needed("MOTOR_STALL_MODE DATA=2")

    def _resolve_motor_arg(self, gcmd):
        """Resolve MOTOR=<x|y|z|z1|e> or stock Creality NUM=<1..5>."""
        motor = gcmd.get('MOTOR', None)
        if motor is not None:
            name = motor.strip().lower()
            if name not in self.motor_names():
                raise gcmd.error("MOTOR must be one of %s"
                                 % (", ".join(self.motor_names()),))
            return name
        num = gcmd.get_int('NUM', None, minval=1)
        if num is None:
            raise gcmd.error("MOTOR_SYS_PARAM requires MOTOR or NUM")
        if num <= len(self.bus_motors):
            return self.bus_motors[num - 1][0]
        if num == 5 and self.e_send is not None:
            return 'e'
        raise gcmd.error("NUM=%d does not match any configured motor (%s)"
                         % (num, ", ".join(self.motor_names())))

    def _resolve_param_arg(self, gcmd):
        param_str = gcmd.get('PARAM', None)
        id_raw = gcmd.get('ID', None)
        if param_str is not None:
            try:
                param_name, pid, default_type = proto.lookup_sys_param(
                    param_str)
            except ValueError as exc:
                raise gcmd.error("MOTOR_SYS_PARAM: %s" % (exc,))
        elif id_raw is not None:
            try:
                pid = int(id_raw, 0)
            except ValueError:
                raise gcmd.error("MOTOR_SYS_PARAM: invalid ID=%r" % (id_raw,))
            if not (0 <= pid <= 0xff):
                raise gcmd.error("MOTOR_SYS_PARAM: ID %d out of range 0..255"
                                 % (pid,))
            entry = proto.SYS_PARAMS_BY_ID.get(pid)
            param_name = entry[0] if entry is not None else "0x%02x" % (pid,)
            default_type = entry[1] if entry is not None else 'float'
        else:
            raise gcmd.error("MOTOR_SYS_PARAM requires ID or PARAM")
        type_raw = gcmd.get('PARAMS_TYPE', None)
        if type_raw is not None:
            try:
                vtype = proto.normalize_param_type(type_raw)
            except ValueError as exc:
                raise gcmd.error("MOTOR_SYS_PARAM: %s" % (exc,))
        else:
            vtype = default_type
        return pid, param_name, vtype

    def cmd_MOTOR_SYS_PARAM(self, gcmd):
        """Stock-compatible RAM-only parameter read/write/apply (opcode 0x06).
        Stock homing syntax:
          MOTOR_SYS_PARAM NUM=1 DATA=1 ID=70 PARAMS=300 PARAMS_TYPE=float"""
        name = self._resolve_motor_arg(gcmd)
        op = gcmd.get_int('DATA', proto.SYS_PARAM_READ, minval=1, maxval=3)
        if op == proto.SYS_PARAM_APPLY:
            ok, _frame, _raw = self.apply_sys_params(name)
            if not ok:
                raise gcmd.error("MOTOR_SYS_PARAM: motor %s apply (00 06 03) "
                                 "got no reply" % (name.upper(),))
            gcmd.respond_info("Motor %s: system parameters applied"
                              % (name.upper(),))
            return
        pid, param_name, vtype = self._resolve_param_arg(gcmd)
        if op == proto.SYS_PARAM_READ:
            val = self.read_sys_param(name, pid, vtype)
            if val is None:
                raise gcmd.error("MOTOR_SYS_PARAM: motor %s read %s (0x%02x) "
                                 "failed" % (name.upper(), param_name, pid))
            gcmd.respond_info("Motor %s %s (0x%02x, %s) = %g"
                              % (name.upper(), param_name, pid, vtype, val))
            return
        # op == SYS_PARAM_WRITE (1): validate, write RAM, apply, read-back verify
        raw_val = gcmd.get('PARAMS', None)
        if raw_val is None:
            raw_val = gcmd.get('VALUE', None)
        if raw_val is None:
            raise gcmd.error("MOTOR_SYS_PARAM DATA=1 requires PARAMS or VALUE")
        try:
            value = float(raw_val) if vtype == 'float' else int(
                round(float(raw_val)))
            # Pre-validate blocked IDs and value range before touching the bus
            proto.build_sys_param_write(pid, value, vtype)
        except ValueError as exc:
            raise gcmd.error("MOTOR_SYS_PARAM: %s" % (exc,))
        # Idempotent restore: if MOTOR_STALL_MODE DATA=2 (or a prior restore)
        # already restored and verified motor x's configured 0x46 Kp, skip the
        # duplicate RS485 write+apply+readback cycle during normal homing.
        if (name == 'x' and pid == 0x46
                and getattr(self, '_temp_x_kp', None) is None):
            ov = self._configured_x_kp_override()
            cached = self._sys_param_cache().get(('x', 0x46))
            if (ov is not None and cached is not None
                    and proto.param_values_match(value, ov[2], vtype)
                    and proto.param_values_match(cached, value, vtype)):
                logging.info(
                    "k2_motor_bus: MOTOR_SYS_PARAM %s %s (0x%02x) = %g "
                    "(already verified, skipped duplicate write)",
                    name, param_name, pid, cached)
                gcmd.respond_info(
                    "Motor %s %s (0x%02x) = %g (RAM applied & verified)"
                    % (name.upper(), param_name, pid, cached))
                return
        res = self.set_sys_param(name, pid, value, vtype)
        if not res['ok']:
            logging.warning("k2_motor_bus: MOTOR_SYS_PARAM %s %s (0x%02x) "
                            "target=%g failed: %s", name, param_name, pid,
                            value, res)
            raise gcmd.error(
                "MOTOR_SYS_PARAM: motor %s %s (0x%02x) target=%g failed "
                "(%s, readback=%s)"
                % (name.upper(), param_name, pid, value, res['op'],
                   res['value']))
        logging.info("k2_motor_bus: MOTOR_SYS_PARAM %s %s (0x%02x) = %g "
                     "(verified)", name, param_name, pid, res['value'])
        gcmd.respond_info("Motor %s %s (0x%02x) = %g (RAM applied & verified)"
                          % (name.upper(), param_name, pid, res['value']))

    def cmd_MOTOR_PARAM_STATUS(self, gcmd):
        """Read back all configured RAM parameter overrides and compare."""
        motor = gcmd.get('MOTOR', None)
        if motor is not None:
            axes = [self._resolve_motor_arg(gcmd)]
        else:
            axes = [n for n in self.motor_names()
                    if self.param_overrides.get(n)]
        lines = []
        ok_count = mismatch_count = err_count = 0
        for axis in axes:
            for pid, param_name, vtype, target in self.param_overrides.get(
                    axis, ()):
                live = self.read_sys_param(axis, pid, vtype)
                if live is None:
                    err_count += 1
                    lines.append("%s %s (0x%02x): READ_ERROR (cfg=%g)"
                                 % (axis.upper(), param_name, pid, target))
                elif proto.param_values_match(live, target, vtype):
                    ok_count += 1
                    lines.append("%s %s (0x%02x): OK (cfg=%g, live=%g)"
                                 % (axis.upper(), param_name, pid, target,
                                    live))
                else:
                    mismatch_count += 1
                    lines.append("%s %s (0x%02x): MISMATCH (cfg=%g, live=%g)"
                                 % (axis.upper(), param_name, pid, target,
                                    live))
        if not lines:
            gcmd.respond_info("No motor parameter overrides configured")
            return
        gcmd.respond_info(
            "Motor param overrides (%d ok, %d mismatch, %d error):\n%s"
            % (ok_count, mismatch_count, err_count, "\n".join(lines)))

    def _wait_e_calibration_reply(self, addr, payload, func, timeout,
                                  ignore_in_progress=False):
        """Send a long-running calibration command on the extruder transparent
        bridge and poll without blocking Klipper's reactor until the final
        reply arrives."""
        if self.e_send is None:
            return None, b''
        frame = self._build(addr, payload)
        deadline = self.reactor.monotonic() + float(timeout)
        buf = b''
        with self._e_lock:
            self.e_send.send([self.e_oid, b'', 2])
            params = self.e_send.send([self.e_oid, frame, 500])
            buf += bytes(params['read'])
            while True:
                while True:
                    found, rest, _rej = proto.find_reply(buf, addr, func)
                    buf = rest
                    if found is None:
                        break
                    try:
                        parsed = proto.parse_frame(found)
                    except ValueError:
                        continue
                    if (ignore_in_progress and parsed['payload']
                            and parsed['payload'][0]
                            == proto.CALIBRATION_PROGRESS_ENCODER):
                        continue
                    return parsed, found
                now = self.reactor.monotonic()
                if now >= deadline:
                    return None, buf
                self.reactor.pause(min(deadline, now + 0.25))
                more = self.e_send.send([self.e_oid, b'', 250])
                buf += bytes(more['read'])

    def calibrate_elec_offset(self, name, timeout=MOTOR_CALIBRATION_TIMEOUT):
        """Run electrical-offset calibration (opcode 0x04) on one motor."""
        addr = self.motor_addr(name)
        payload = (0x00, proto.FUNC_ELEC_OFFSET_CALIBRATE, 0x00)
        if name == 'e':
            parsed, raw = self._wait_e_calibration_reply(
                addr, payload, proto.FUNC_ELEC_OFFSET_CALIBRATE, timeout)
        else:
            raw = self.xfer(addr, payload, timeout=timeout, retry=False)[1]
            try:
                parsed = proto.parse_frame(raw)
            except ValueError:
                parsed = None
            if (parsed is not None and proto.reply_problem(
                    raw, addr, proto.FUNC_ELEC_OFFSET_CALIBRATE) is not None):
                parsed = None
        if parsed is None:
            return None
        return proto.decode_offset_calibration(parsed['payload'])

    def calibrate_encoder(self, name='e', timeout=MOTOR_CALIBRATION_TIMEOUT):
        """Run official encoder calibration (opcode 0x03) on the extruder."""
        addr = self.motor_addr(name)
        payload = (0x00, proto.FUNC_ENCODER_CALIBRATE, 0x00)
        parsed, _raw = self._wait_e_calibration_reply(
            addr, payload, proto.FUNC_ENCODER_CALIBRATE, timeout,
            ignore_in_progress=True)
        if parsed is None:
            return None
        return proto.decode_encoder_calibration(parsed['payload'])

    @staticmethod
    def _parse_axis_spec(raw_value, allowed):
        compact = "".join(
            ch for ch in str(raw_value or '').strip().lower() if ch.isalnum())
        if not compact:
            raise ValueError("AXIS is required (e.g. X, XY, XYZZ1, E)")
        axes = []
        i = 0
        while i < len(compact):
            if compact.startswith('z1', i):
                axis = 'z1'
                i += 2
            else:
                axis = compact[i]
                i += 1
            if axis not in allowed:
                raise ValueError(
                    "unsupported AXIS=%r; available: %s"
                    % (raw_value, ", ".join(a.upper() for a in allowed)))
            if axis not in axes:
                axes.append(axis)
        return tuple(axes)

    def cmd_MOTOR_CALIBRATE(self, gcmd):
        """Run motor electrical-offset (0x04) or extruder encoder (0x03)
        calibration with explicit CONFIRM=1 and print/filament interlocks."""
        ps = self.printer.lookup_object('print_stats', None)
        if ps is not None:
            state = ps.get_status(self.reactor.monotonic()).get('state')
            if state in ('printing', 'paused'):
                raise gcmd.error(
                    "MOTOR_CALIBRATE refused while printer state is %s"
                    % (state,))
        try:
            axes = self._parse_axis_spec(
                gcmd.get('AXIS', None), self.motor_names())
        except ValueError as exc:
            raise gcmd.error("MOTOR_CALIBRATE: %s" % (exc,))
        stage_raw = gcmd.get('STAGE', None)
        confirm = gcmd.get_int('CONFIRM', 0, minval=0, maxval=1)

        if 'e' in axes:
            if axes != ('e',):
                raise gcmd.error(
                    "MOTOR_CALIBRATE: AXIS=E must be calibrated on its own")
            if stage_raw is None:
                raise gcmd.error(
                    "MOTOR_CALIBRATE: AXIS=E requires "
                    "STAGE=encoder|offset|1|2")
            stage = CALIBRATION_STAGE_ALIASES.get(
                stage_raw.strip().lower())
            if stage is None:
                raise gcmd.error(
                    "MOTOR_CALIBRATE: unsupported STAGE=%r "
                    "(use encoder|offset|1|2)" % (stage_raw,))
            if stage == 'encoder':
                fs = self.printer.lookup_object(
                    'filament_switch_sensor filament_sensor', None)
                if fs is not None and fs.get_status(
                        self.reactor.monotonic()).get('filament_detected'):
                    raise gcmd.error(
                        "MOTOR_CALIBRATE: unload filament before running "
                        "AXIS=E STAGE=encoder")
            if confirm != 1:
                raise gcmd.error(
                    "MOTOR_CALIBRATE AXIS=E STAGE=%s spins the extruder "
                    "motor and updates its calibration; unload filament and "
                    "re-run with CONFIRM=1" % (stage,))
            if stage == 'encoder':
                gcmd.respond_info("E: running encoder calibration (stage 1)...")
                res = self.calibrate_encoder('e')
                if res is None or not res['ok']:
                    code = None if res is None else res['result_code']
                    raise gcmd.error(
                        "MOTOR_CALIBRATE AXIS=E STAGE=encoder failed "
                        "(result_code=%s, expected 0x0c)" % (code,))
                gcmd.respond_info(
                    "E encoder calibration complete (0x0c). Power-cycle the "
                    "printer, then run: MOTOR_CALIBRATE AXIS=E STAGE=offset "
                    "CONFIRM=1")
                return
            before_off = self.read_sys_param('e', 0x09, 'float')
            before_err = self.read_sys_param('e', 0x19, 'float')
            gcmd.respond_info("E: running offset calibration (stage 2)...")
            res = self.calibrate_elec_offset('e')
            if res is None or not res['ok']:
                code = None if res is None else res['status_code']
                raise gcmd.error(
                    "MOTOR_CALIBRATE AXIS=E STAGE=offset failed "
                    "(status_code=%s)" % (code,))
            gcmd.respond_info(
                "E offset calibration OK | offset_err %s -> %s deg | "
                "offset %s -> %s pulse"
                % ("n/a" if before_err is None else "%.2f" % before_err,
                   "n/a" if res['max_deviation_deg'] is None
                   else "%.2f" % res['max_deviation_deg'],
                   "n/a" if before_off is None else "%.2f" % before_off,
                   "n/a" if res['mean_pulse'] is None
                   else "%.2f" % res['mean_pulse']))
            return

        if stage_raw is not None:
            raise gcmd.error(
                "MOTOR_CALIBRATE: STAGE is only valid with AXIS=E")
        if confirm != 1:
            se = self.printer.lookup_object('stepper_enable', None)
            if se is not None and hasattr(se, 'motor_off'):
                se.motor_off()
            raise gcmd.error(
                "MOTOR_CALIBRATE moves the selected motor(s) (%s): position "
                "the printhead in the middle and the bed at the bottom, then "
                "re-run with CONFIRM=1"
                % (",".join(a.upper() for a in axes),))
        failed = []
        for axis in axes:
            before_off = self.read_sys_param(axis, 0x09, 'float')
            before_err = self.read_sys_param(axis, 0x19, 'float')
            gcmd.respond_info("%s: calibrating electrical offset..."
                              % (axis.upper(),))
            res = self.calibrate_elec_offset(axis)
            if res is None or not res['ok']:
                code = None if res is None else res['status_code']
                failed.append("%s (status=%s)" % (axis.upper(), code))
                gcmd.respond_raw(
                    "!! %s: electrical offset calibration FAILED (status=%s)"
                    % (axis.upper(), code))
            else:
                gcmd.respond_info(
                    "%s: OK | offset_err %s -> %s deg | offset %s -> %s pulse"
                    % (axis.upper(),
                       "n/a" if before_err is None else "%.2f" % before_err,
                       "n/a" if res['max_deviation_deg'] is None
                       else "%.2f" % res['max_deviation_deg'],
                       "n/a" if before_off is None else "%.2f" % before_off,
                       "n/a" if res['mean_pulse'] is None
                       else "%.2f" % res['mean_pulse']))
        if failed:
            raise gcmd.error("MOTOR_CALIBRATE failed for: %s"
                             % (", ".join(failed),))
        gcmd.respond_info(
            "MOTOR_CALIBRATE: completed axes=%s"
            % (",".join(a.upper() for a in axes),))

    def cmd_MOTOR_FAULTS(self, gcmd):
        lines = []
        for name in self.motor_names():
            d = self.query_protection(name)
            if d is None:
                lines.append("%s: no valid reply" % (name.upper(),))
                continue
            codes = ""
            if d['status'] or d['error_code'] or d['warning_code'] \
                    or self.console_frames:
                codes = " (status %02x, error %08x, warning %08x)" % (
                    d['status'], d['error_code'], d['warning_code'])
            lines.append("%s: %s%s" % (name.upper(),
                                       proto.describe_protection(d), codes))
        gcmd.respond_info("Motor protection\n%s" % ("\n".join(lines),))

    def cmd_MOTOR_CLEAR_FAULTS(self, gcmd):
        block = gcmd.get_int('BLOCK', 0, minval=0, maxval=1)
        before, after, persistent = self.recover_faults()
        gcmd.respond_info("Motor faults before: %s\nafter: %s"
                          % (self.describe_faults(before),
                             self.describe_faults(after)))
        if persistent:
            msg = ("motor error still latched after a clear: %s"
                   % (self.describe_faults(persistent),))
            if block:
                raise gcmd.error("MOTOR_CLEAR_FAULTS: %s" % (msg,))
            gcmd.respond_raw("!! MOTOR_CLEAR_FAULTS: %s" % (msg,))

    def cmd_MOTOR_TEMPS(self, gcmd):
        temps = self.read_temps()
        gcmd.respond_info("Motor controller MCU temperatures: %s (warning "
                          "above %.0f C, firmware limit %.0f C)"
                          % (", ".join("%s %.1f C" % (n.upper(), t)
                                       for n, t in sorted(temps.items()))
                             or "no reply", self.temp_warn,
                             proto.MCU_TEMP_MAX))

    def cmd_MOTOR_E_ADDR(self, gcmd):
        if self.e_send is None:
            raise gcmd.error("No extruder_motor_mcu configured")
        addr = self.read_extruder_addr()
        if addr is None:
            msg = "no reply"
        elif addr == 0x80:
            msg = ("0x80: no address latched. Run MOTOR_INIT (it wakes the "
                   "controller with its dir and step lines low)")
        elif addr != self.extruder_addr:
            msg = ("0x%02x, but we talk to 0x%02x. The controller latches "
                   "0x81 + DIR + 2 * STEP at wake, so its lines were not "
                   "both low; run MOTOR_INIT" % (addr, self.extruder_addr))
        else:
            msg = "0x%02x (as expected)" % (addr,)
        gcmd.respond_info("Extruder motor controller address: %s" % (msg,))

    def cmd_MOTOR_INIT(self, gcmd):
        ok = self.wake_motors()
        gcmd.respond_info("Motors %s: %s" % ("ready" if ok else "NOT ready",
                                             self.motors))

    def cmd_MOTOR_BUS_SEND(self, gcmd):
        addr = gcmd.get_int('ADDR', minval=0, maxval=255)
        try:
            payload = bytes.fromhex(gcmd.get('PAYLOAD'))
        except ValueError:
            raise gcmd.error("PAYLOAD must be hex bytes, e.g. PAYLOAD=000c0b")
        # Telemetry records (pos/spd samples, error detail) run past 64 bytes
        read_len = gcmd.get_int('READ_LEN', 64, minval=8, maxval=1024)
        timeout = gcmd.get_float('TIMEOUT', 0.2, minval=0.05, maxval=2.)
        # Raw by default (as before); CHECK=1 waits for a valid reply
        check = bool(gcmd.get_int('CHECK', 0, minval=0, maxval=1))
        frame, resp = self.xfer(addr, payload, read_len, timeout,
                                check=check, retry=False)
        if len(payload) >= 2 and payload[:2] == bytes((0x00, proto.FUNC_SYS_PARAM)):
            self._sys_param_cache().clear()
        note = ""
        try:
            parsed = proto.parse_frame(resp)
        except ValueError:
            parsed = None
            if resp:
                note = "\n(not a valid frame)"
        if parsed is not None and parsed['func'] == proto.FUNC_PROTECTION \
                and len(parsed['payload']) == 8:
            note = "\n%s" % (proto.describe_protection(
                proto.decode_protection(parsed)),)
        elif parsed is not None and addr in proto.MOTOR_ADDRS:
            status = proto.decode_frame_status(parsed['status'])
            flags = [k for k in ('stalled', 'faulted', 'warned') if status[k]]
            if flags:
                note = "\nstatus %02x: %s" % (parsed['status'],
                                              ", ".join(flags))
        gcmd.respond_info("sent %s\nresp %s%s"
                          % (frame.hex(' '),
                             resp.hex(' ') if resp else '(none)', note))

def load_config(config):
    return K2MotorBus(config)
