# k2_motor_bus talking to k2busd over its Unix socket: request mapping,
# bus_errors accounting, event-driven waiting (no 5 ms polling), fallback to
# the serial port when no daemon listens, reconnects, timeouts, and the
# stall-homing quiet guard. The last class runs the real k2busd binary on a
# PTY when K2BUSD_BIN points at a host build (skipped otherwise).
#
# Run from the assembled tree:  python3 -m unittest tests/test_k2busd.py
import json
import os
import pathlib
import select
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import tty
import types
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "klippy"))
sys.modules.setdefault('mcu', types.ModuleType('mcu'))

from extras import k2_motor_bus as mb  # noqa: E402
from extras import k2_motor_proto as proto  # noqa: E402

HEALTHY = bytes.fromhex("f7 81 0b 00 0c 00 00 00 00 00 00 00 00 fb")
CFS_ERR8 = bytes.fromhex("f7 01 07 0c 10 c4 a7 18 42 50")
STATUS = (0x00, 0x0c, 0x0b)


# --- an event-driven reactor stand-in --------------------------------------
class FakeMutex:
    def __init__(self):
        self.locked = False

    def test(self):
        return self.locked

    def __enter__(self):
        self.locked = True

    def __exit__(self, *args):
        self.locked = False


class Completion:
    def __init__(self, reactor):
        self.reactor = reactor
        self.done = False
        self.result = None

    def test(self):
        return self.done

    def complete(self, result):
        self.done = True
        self.result = result

    def wait(self, waketime=9999999999999999., waketime_result=None):
        self.reactor.run_until(self.test, waketime)
        return self.result if self.done else waketime_result


class EventReactor:
    """Dispatches registered fds with select() like Klipper's reactor:
    `wakeups` counts loop iterations, so a reply that arrives after 300 ms
    must cost one or two, where a 5 ms poll loop would cost about 60."""
    NOW = 0.
    NEVER = 9999999999999999.

    def __init__(self):
        self.fds = {}
        self.wakeups = 0
        self.pauses = []

    def monotonic(self):
        return time.monotonic()

    def register_fd(self, fd, callback, write_callback=None):
        handle = types.SimpleNamespace(fd=fd, callback=callback)
        self.fds[fd] = handle
        return handle

    def unregister_fd(self, handle):
        self.fds.pop(handle.fd, None)

    def mutex(self):
        return FakeMutex()

    def completion(self):
        return Completion(self)

    def pause(self, waketime):
        self.pauses.append(waketime - self.monotonic())
        self.run_until(lambda: False, waketime)
        return self.monotonic()

    def run_until(self, done, waketime):
        while not done():
            now = self.monotonic()
            if now >= waketime:
                return
            ready = select.select(list(self.fds), [], [],
                                  min(waketime - now, 60.))[0]
            self.wakeups += 1
            for fd in ready:
                handle = self.fds.get(fd)
                if handle is not None:
                    handle.callback(self.monotonic())


class CommandError(Exception):
    pass


_BUSES = []


def close_buses():
    """Close every test bus's k2busd socket (no ResourceWarnings)."""
    while _BUSES:
        bus = _BUSES.pop()
        if bus.busd is not None:
            bus.busd.close()
            bus.busd = None


def make_bus(bus_socket, reply_check='strict'):
    bus = mb.K2MotorBus.__new__(mb.K2MotorBus)
    _BUSES.append(bus)
    bus.printer = types.SimpleNamespace(command_error=CommandError)
    bus.reactor = EventReactor()
    bus._xfer_lock = FakeMutex()
    bus._e_lock = FakeMutex()
    bus.serialport = '/dev/ttyS5-k2busd-test'
    bus.baud = 230400
    bus.ser = None
    bus.bus_socket = bus_socket
    bus.busd = None
    bus.reply_check = reply_check
    bus.bus_errors = {'crc': 0, 'len': 0, 'addr': 0, 'func': 0,
                      'retries': 0, 'read_failures': 0}
    bus._reject_logged = 0.
    bus.bus_motors = mb.BUS_MOTORS
    bus.stall_motors = mb.BUS_MOTORS
    bus.stall_mode_check = 'warn'
    bus.homing_fault_check = 'off'
    bus.console_frames = False
    bus.stall_armed = False
    bus.stall_changed = 0.
    bus.last_faults = {}
    return bus


# --- a scripted k2busd ----------------------------------------------------
CLOSE = object()


class MockBusd:
    """Newline-delimited JSON server on a Unix socket. handler(request)
    returns a reply dict, None for no reply, or CLOSE to hang up."""

    def __init__(self, path, handler):
        self.path = path
        self.handler = handler
        self.requests = []
        self.connections = 0
        self.conns = []
        self.stopping = False
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.bind(path)
        self.sock.listen(8)
        self.sock.settimeout(0.05)
        self.thread = threading.Thread(target=self._accept, daemon=True)
        self.thread.start()

    def _accept(self):
        while not self.stopping:
            try:
                conn, _ = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.connections += 1
            self.conns.append(conn)
            threading.Thread(target=self._serve, args=(conn,),
                             daemon=True).start()

    def _serve(self, conn):
        buf = b''
        try:
            while not self.stopping:
                data = conn.recv(4096)
                if not data:
                    return
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    req = json.loads(line)
                    self.requests.append(req)
                    reply = self.handler(req)
                    if reply is CLOSE:
                        conn.close()
                        return
                    if reply is not None:
                        conn.sendall(json.dumps(reply).encode() + b'\n')
        except OSError:
            pass

    def xfers(self):
        return [r for r in self.requests if r['op'] == 'xfer']

    def stop(self):
        self.stopping = True
        for conn in self.conns:
            try:
                conn.shutdown(socket.SHUT_RDWR)
                conn.close()
            except OSError:
                pass
        self.sock.close()
        self.thread.join(1.)
        try:
            os.unlink(self.path)
        except OSError:
            pass


def ok_reply(resp=b'', rejects=(), retried=False, read_failed=False):
    return {'ok': True, 'frame': '', 'resp': bytes(resp).hex(),
            'rejects': list(rejects), 'retried': retried,
            'read_failed': read_failed}


def echo_handler(req):
    """Answers every xfer like a healthy motor: f7 addr .. 00 func ..."""
    if req['op'] != 'xfer':
        return {'ok': True, 'quiet': bool(req.get('quiet'))}
    payload = bytes.fromhex(req['payload'])
    if tuple(payload[:3]) == STATUS:
        return ok_reply(HEALTHY)
    return ok_reply(proto.build_frame(req['addr'], list(payload)))


class FakeSerial:
    def __init__(self, replies=()):
        self.replies = list(replies)
        self.pending = []
        self.writes = []
        self.timeout = 0

    def reset_input_buffer(self):
        self.pending = []

    def write(self, data):
        self.writes.append(bytes(data))
        self.pending = list(self.replies.pop(0)) if self.replies else []

    def flush(self):
        pass

    def read(self, n):
        return self.pending.pop(0) if self.pending else b''

    def close(self):
        pass


class SocketTestCase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, 'k2busd.sock')
        self.servers = []

    def tearDown(self):
        close_buses()
        for server in self.servers:
            server.stop()
        self.tmp.cleanup()

    def serve(self, handler=echo_handler):
        server = MockBusd(self.path, handler)
        self.servers.append(server)
        return server


# --- tests ----------------------------------------------------------------
class RequestMappingTest(SocketTestCase):
    def test_default_socket_is_tmpfs_var_run(self):
        # /run does not exist on the K2; /var/run is tmpfs (/var -> /tmp)
        self.assertEqual(mb.DEFAULT_BUS_SOCKET, '/var/run/k2busd.sock')

    def test_xfer_goes_through_k2busd(self):
        server = self.serve()
        bus = make_bus(self.path)
        frame, resp = bus.xfer(0x81, STATUS)
        self.assertEqual(frame, proto.build_frame(0x81, list(STATUS)))
        self.assertEqual(resp, HEALTHY)
        self.assertIsNone(bus.ser, "serial port must stay closed")
        self.assertEqual(server.xfers(), [{
            'op': 'xfer', 'addr': 0x81, 'payload': '000c0b', 'read_len': 64,
            'timeout_ms': 200, 'mode': 'strict', 'retry': True,
            'force': True}])

    def test_modes_and_retry_follow_the_serial_path_rules(self):
        server = self.serve()
        bus = make_bus(self.path)
        bus.xfer(0x81, (0x00, 0x0c, 0x05), timeout=.05)     # clear: no retry
        bus.xfer(0x01, [0xff, 0x10, 0x01], read_len=260, timeout=30.)
        bus.xfer(0x21, [0x00, 6], check=True)                # belt tensioner read: retry
        bus.xfer(0x21, [0x00, 8, 1, 0, 0, 0, 5], check=True) # belt tensioner move: no retry
        bus.xfer(0x81, STATUS, check=False)                  # raw
        bus.xfer(0x81, STATUS, 1024, 2., check=True, retry=False)
        log_bus = make_bus(self.path, reply_check='log')
        log_bus.xfer(0x81, STATUS)
        got = [(r['addr'], r['mode'], r['retry'], r['timeout_ms'],
                r['read_len']) for r in server.xfers()]
        self.assertEqual(got, [
            (0x81, 'strict', False, 50, 64),
            (0x01, 'strict', False, 30000, 260),
            (0x21, 'strict', True, 200, 64),
            (0x21, 'strict', False, 200, 64),
            (0x81, 'off', False, 200, 64),
            (0x81, 'strict', False, 2000, 1024),
            (0x81, 'log', False, 200, 64)])

    def test_bus_errors_come_from_the_daemon_reply(self):
        replies = [ok_reply(HEALTHY, rejects=['addr', 'crc']),
                   ok_reply(b'', rejects=['crc', 'crc'], retried=True,
                            read_failed=True),
                   ok_reply(CFS_ERR8, rejects=['func', 'len', 'bogus'])]
        self.serve(lambda req: replies.pop(0))
        bus = make_bus(self.path)
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        self.assertEqual(bus.xfer(0x81, STATUS)[1], b'')
        self.assertEqual(bus.xfer(0x81, STATUS)[1], CFS_ERR8)
        self.assertEqual(bus.bus_errors, {'crc': 3, 'len': 1, 'addr': 1,
                                          'func': 1, 'retries': 1,
                                          'read_failures': 1})
        status = mb.K2MotorBus.get_status(types.SimpleNamespace(
            motors_ready=True, motors={}, last_faults={}, temps={},
            e_reported_addr=None, calibration_warnings=[],
            bus_errors=bus.bus_errors), 0.)
        self.assertEqual(status['bus_errors'], bus.bus_errors)

    def test_motor_request_parses_daemon_reply(self):
        self.serve()
        bus = make_bus(self.path)
        detail = bus.query_protection('x')
        self.assertIsNotNone(detail)
        self.assertFalse(detail['has_error'])
        self.assertEqual(detail['raw'], HEALTHY.hex(' '))


class EventDrivenTest(SocketTestCase):
    def test_reply_wakes_the_reactor_without_polling(self):
        def slow(req):
            time.sleep(0.3)
            return echo_handler(req)
        self.serve(slow)
        bus = make_bus(self.path)
        start = time.monotonic()
        frame, resp = bus.xfer(0x81, STATUS, timeout=1.)
        self.assertGreaterEqual(time.monotonic() - start, 0.29)
        self.assertEqual(resp, HEALTHY)
        # No reactor.pause() loop at all, and one or two select wakeups
        # where the 5 ms serial poll took about 60
        self.assertEqual(bus.reactor.pauses, [])
        self.assertLessEqual(bus.reactor.wakeups, 3)

    def test_long_cfs_stage_waits_past_its_bus_timeout(self):
        # The daemon may finish another client's transfer first
        def late(req):
            time.sleep(0.25)
            return ok_reply(CFS_ERR8)
        self.serve(late)
        bus = make_bus(self.path)
        self.assertEqual(bus.xfer(0x01, [0xff, 0x10, 0x01], timeout=.05)[1],
                         CFS_ERR8)


class FallbackTest(SocketTestCase):
    def setUp(self):
        super().setUp()
        self.opened = []
        fake = types.ModuleType('serial')

        def open_serial(port, baud, timeout=None, exclusive=False):
            self.opened.append((port, baud, exclusive))
            return FakeSerial([[HEALTHY]] * 4)
        fake.Serial = open_serial
        self.saved = sys.modules.get('serial')
        sys.modules['serial'] = fake

    def tearDown(self):
        if self.saved is None:
            sys.modules.pop('serial', None)
        else:
            sys.modules['serial'] = self.saved
        super().tearDown()

    def test_no_daemon_opens_the_port_directly(self):
        # External Host on a PC, or k2busd not installed
        bus = make_bus(os.path.join(self.tmp.name, 'missing.sock'))
        frame, resp = bus.xfer(0x81, STATUS)
        self.assertEqual(resp, HEALTHY)
        self.assertEqual(self.opened, [('/dev/ttyS5-k2busd-test', 230400,
                                        True)])
        self.assertEqual(len(bus.ser.writes), 1)
        bus.xfer(0x81, STATUS)
        self.assertEqual(len(self.opened), 1)
        self.assertEqual(len(bus.ser.writes), 2)

    def test_empty_bus_socket_forces_direct_serial(self):
        server = self.serve()
        bus = make_bus('')
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        self.assertEqual(server.requests, [])
        self.assertEqual(len(self.opened), 1)

    def test_injected_serial_is_used_as_before(self):
        server = self.serve()
        bus = make_bus(self.path)
        bus.ser = FakeSerial([[CFS_ERR8, HEALTHY]])
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        self.assertEqual(bus.bus_errors['addr'], 1)
        self.assertEqual(server.requests, [])
        self.assertEqual(self.opened, [])

    def test_daemon_gone_for_good_falls_back(self):
        server = self.serve()
        bus = make_bus(self.path)
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        server.stop()
        self.servers.remove(server)
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        self.assertEqual(len(self.opened), 1)
        self.assertIsNotNone(bus.ser)


class ConnectionTest(SocketTestCase):
    def test_daemon_error_is_a_command_error(self):
        self.serve(lambda req: {'ok': False,
                                'error': 'cannot open /dev/ttyS5: busy'})
        bus = make_bus(self.path)
        with self.assertRaisesRegex(CommandError, 'cannot open /dev/ttyS5'):
            bus.xfer(0x81, STATUS)

    def test_daemon_restart_reconnects(self):
        first = self.serve()
        bus = make_bus(self.path)
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        first.stop()
        self.servers.remove(first)
        second = self.serve()
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        self.assertEqual(len(second.xfers()), 1)
        self.assertIsNone(bus.ser)

    def test_hangup_mid_request_is_a_command_error(self):
        self.serve(lambda req: CLOSE)
        bus = make_bus(self.path)
        with self.assertRaisesRegex(CommandError, 'k2busd'):
            bus.xfer(0x81, STATUS)

    def test_timeout_drops_the_connection_and_late_reply(self):
        calls = []

        def handler(req):
            calls.append(req)
            if len(calls) == 1:
                time.sleep(0.4)      # answers after the client gave up
                return ok_reply(CFS_ERR8)
            return ok_reply(HEALTHY)
        server = self.serve(handler)
        bus = make_bus(self.path)
        saved = mb.BUSD_REPLY_MARGIN
        mb.BUSD_REPLY_MARGIN = 0.1
        try:
            with self.assertRaisesRegex(CommandError, 'no reply'):
                bus.xfer(0x81, (0x00, 0x0c, 0x05), timeout=.05)
        finally:
            mb.BUSD_REPLY_MARGIN = saved
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        self.assertEqual(server.connections, 2)

    def test_disconnect_closes_the_socket(self):
        self.serve()
        bus = make_bus(self.path)
        bus.xfer(0x81, STATUS)
        self.assertEqual(len(bus.reactor.fds), 1)
        bus._close()
        self.assertEqual(bus.reactor.fds, {})
        self.assertIsNone(bus.busd)


class FakeGcmd:
    def __init__(self, params):
        self.params = params
        self.info = []
        self.raw = []

    def get_int(self, name, default=None, **kw):
        return int(self.params.get(name, default))

    def respond_info(self, msg):
        self.info.append(msg)

    def respond_raw(self, msg):
        self.raw.append(msg)

    def error(self, msg):
        return CommandError(msg)


class QuietGuardTest(SocketTestCase):
    def test_stall_homing_keeps_other_clients_quiet(self):
        server = self.serve()
        bus = make_bus(self.path)
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({'DATA': 1}))
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({'DATA': 2}))
        ops = [(r['op'], r.get('quiet'), r.get('ttl_ms'), r.get('addr'),
                r.get('payload'), r.get('force')) for r in server.requests]
        self.assertEqual(ops, [
            ('set_quiet', True, 120000, None, None, None),
            ('xfer', None, None, 0x81, '001101', True),
            ('xfer', None, None, 0x82, '001101', True),
            ('set_quiet', False, None, None, None, None),
            ('xfer', None, None, 0x81, '001102', True),
            ('xfer', None, None, 0x82, '001102', True)])

    def test_quiet_without_daemon_is_harmless(self):
        bus = make_bus(os.path.join(self.tmp.name, 'missing.sock'))
        bus._busd_quiet(True)
        bus._busd_quiet(False)
        self.assertIsNone(bus.ser)


# --- the real daemon --------------------------------------------------------
def _find_k2busd():
    candidates = [os.environ.get('K2BUSD_BIN')]
    root = pathlib.Path(__file__).resolve().parents[1]
    candidates += [str(root / 'target' / kind / 'k2busd')
                   for kind in ('release', 'debug')]
    candidates += [str(root / 'k2busd' / 'target' / kind / 'k2busd')
                   for kind in ('release', 'debug')]
    for path in candidates:
        if not path or not os.access(path, os.X_OK):
            continue
        try:
            out = subprocess.run([path, '--version'], capture_output=True,
                                 timeout=5)
        except OSError:
            continue        # an ARM build on the host
        if out.returncode == 0 and out.stdout.startswith(b'k2busd'):
            return path
    return None


K2BUSD = _find_k2busd()


@unittest.skipUnless(K2BUSD, "set K2BUSD_BIN to a host k2busd build")
class RealDaemonTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.sock = os.path.join(self.tmp.name, 'k2busd.sock')
        self.master, self.slave = os.openpty()
        tty.setraw(self.master)
        os.set_blocking(self.master, False)
        self.proc = subprocess.Popen(
            [K2BUSD, '--serial', os.ttyname(self.slave), '--socket',
             self.sock], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 3.
        while not os.path.exists(self.sock) and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(os.path.exists(self.sock))
        self.stop_motor = False
        self.frames = []
        self.motor = threading.Thread(target=self._motor, daemon=True)
        self.motor.start()

    def tearDown(self):
        close_buses()
        self.stop_motor = True
        self.motor.join(1.)
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        os.close(self.master)
        os.close(self.slave)
        self.tmp.cleanup()

    def _motor(self):
        """Answers 00 0c 0b with noise, a bad CRC and a late CFS reply in
        front of the real one; echoes anything else."""
        buf = b''
        while not self.stop_motor:
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            try:
                buf += os.read(self.master, 256)
            except BlockingIOError:
                continue
            while True:
                start = buf.find(b'\xf7')
                if start < 0 or len(buf) < start + 3 \
                        or len(buf) < start + buf[start + 2] + 3:
                    break
                buf = buf[start:]
                frame, buf = buf[:buf[2] + 3], buf[buf[2] + 3:]
                self.frames.append(frame)
                if frame[3:6] == bytes(STATUS):
                    bad = bytearray(HEALTHY)
                    bad[-1] ^= 0xff
                    out = b'\x00\x13' + bytes(bad) + CFS_ERR8 + HEALTHY
                else:
                    out = proto.build_frame(frame[1], list(frame[3:-1]))
                os.write(self.master, out)

    def ctl(self, *args):
        out = subprocess.run([K2BUSD, 'ctl', '--socket', self.sock]
                             + list(args), capture_output=True, timeout=10)
        return out.returncode, json.loads(out.stdout)

    def test_end_to_end_with_klipper_side_and_ctl(self):
        bus = make_bus(self.sock)
        frame, resp = bus.xfer(0x81, STATUS)
        self.assertEqual(resp, HEALTHY)
        self.assertEqual(bus.bus_errors['addr'], 1)
        self.assertGreaterEqual(bus.bus_errors['crc'], 1)
        self.assertEqual(bus.reactor.pauses, [])

        code, stats = self.ctl('stats')
        self.assertEqual(code, 0)
        self.assertEqual((stats['tx_frames'], stats['rx_frames']), (1, 1))
        self.assertTrue(stats['serial_open'])
        self.assertEqual(stats['bus_errors']['addr'], 1)

        # Stall homing: an operator's ctl xfer is held off, Klipper's passes
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({'DATA': 1}))
        code, reply = self.ctl('xfer', '0x81', '000c0b')
        self.assertNotEqual(code, 0)
        self.assertTrue(reply['suppressed'])
        self.assertEqual(bus.xfer(0x81, STATUS)[1], HEALTHY)
        bus.cmd_MOTOR_STALL_MODE(FakeGcmd({'DATA': 2}))
        code, reply = self.ctl('xfer', '0x81', '000c0b')
        self.assertEqual(code, 0)
        self.assertEqual(reply['resp'], HEALTHY.hex())

        self.proc.send_signal(signal.SIGTERM)
        self.assertEqual(self.proc.wait(5), 0)
        self.assertFalse(os.path.exists(self.sock))


if __name__ == "__main__":
    unittest.main()
