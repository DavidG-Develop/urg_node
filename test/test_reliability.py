"""SCIP2 transport fault injection. No hardware, root privileges or third party Python modules."""
import fcntl
import os
import pty
import select
import signal
import socket
import subprocess
import sys
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix

BINARY = sys.argv[1]
del sys.argv[1]
CONTAINER = None
if '--test-container' in sys.argv:
    pos = sys.argv.index('--test-container')
    CONTAINER = sys.argv[pos + 1]
    del sys.argv[pos:pos + 2]
PREFIX = None
if '--plugin-prefix' in sys.argv:
    pos = sys.argv.index('--plugin-prefix')
    PREFIX = sys.argv[pos + 1]
    del sys.argv[pos:pos + 2]
BASELINE = None
if '--baseline' in sys.argv:
    pos = sys.argv.index('--baseline')
    BASELINE = sys.argv[pos + 1]
    del sys.argv[pos:pos + 2]


def reserve_domain():
    """Keep concurrent normal/sanitizer suites out of each other's ROS graph."""
    for domain in range(20, 100):
        handle = open('/tmp/urg_node-test-domain-%d.lock' % domain, 'w')
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            handle.close()
            continue
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        return handle
    raise RuntimeError('No isolated ROS test domain available')


DOMAIN_LOCK = reserve_domain()


def line(payload):
    return payload + bytes([(sum(payload) & 63) + 48]) + b'\n'


def encode(value, size=3):
    return bytes(((value >> (6 * i)) & 63) + 48 for i in reversed(range(size)))


def binary_frame(command, data):
    payload = command + b'00' + data
    body = ('%04X' % (len(payload) + 10)).encode() + payload
    checksum = 0
    for byte in body:
        checksum ^= byte
        for _ in range(8):
            checksum = (checksum >> 1) ^ (0x8408 if checksum & 1 else 0)
    return b'\x02' + body + ('%04X' % checksum).encode() + b'\x03'


class Sensor:
    def __init__(self, fault='normal'):
        self.fault = fault
        self.stop = threading.Event()
        self.listener = socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind(('127.0.0.1', 0))
        self.port = self.listener.getsockname()[1]
        self.listener.listen()
        self.listener.settimeout(0.05)
        self.clients = []
        self.threads = []
        self.injected = False
        self.refuse_until = 0
        self.commands = []
        self.lock = threading.Lock()
        self.start_time = time.monotonic()
        self.last_timestamp = 0
        self.starts = 0
        self.thread = threading.Thread(target=self.accept)
        self.thread.start()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.stop.set()
        self.thread.join(timeout=1)
        for client in self.clients:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        for thread in self.threads:
            thread.join(timeout=1)
            assert not thread.is_alive(), 'mock sensor leaked a thread'
        for client in self.clients:
            client.close()
        self.listener.close()
        assert not self.thread.is_alive()

    def accept(self):
        while not self.stop.is_set():
            if time.monotonic() < self.refuse_until:
                self.listener.close()
                while time.monotonic() < self.refuse_until and not self.stop.is_set():
                    self.stop.wait(0.01)
                if self.stop.is_set():
                    return
                self.listener = socket.socket()
                self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                self.listener.bind(('127.0.0.1', self.port))
                self.listener.listen()
                self.listener.settimeout(0.05)
            try:
                client, _ = self.listener.accept()
            except (socket.timeout, OSError):
                continue
            client.settimeout(0.5)
            self.clients.append(client)
            if time.monotonic() < self.refuse_until:
                client.close()
                continue
            thread = threading.Thread(target=self.serve, args=(client,))
            self.threads.append(thread)
            thread.start()

    def send(self, client, data):
        if self.fault == 'fragment':
            for i in range(0, len(data), 37):
                client.sendall(data[i:i + 37])
                time.sleep(0.00005)
        else:
            client.sendall(data)

    @staticmethod
    def response(command, fields):
        return command + b'\n' + line(b'00') + b''.join(line(x) for x in fields) + b'\n'

    def scan(self, command, index):
        first, last = int(command[2:6]), int(command[6:10])
        cluster = max(1, int(command[10:12]))
        multi = command[:1] in (b'N', b'H')
        intensity = command[1:2] == b'E'
        previous_timestamp = self.last_timestamp
        timestamp = int((time.monotonic() - self.start_time) * 1000) + 100
        if self.fault == 'wrap':
            timestamp += (1 << 24) - 160
        if self.fault != 'wrap':
            timestamp = max(timestamp, self.last_timestamp + 1)
            self.last_timestamp = timestamp
        timestamp %= 1 << 24
        value = encode(1000) + (encode(42) if intensity else b'')
        if multi:
            value += b'&' + encode(1100) + (encode(21) if intensity else b'')
        payload = value * ((last - first) // cluster + 1)
        header = command + b'\n' + line(b'99')
        stamp = line(encode(timestamp, 4))
        data = b''.join(line(payload[i:i + 64]) for i in range(0, len(payload), 64))
        armed = self.fault != 'echo_overflow' or self.starts >= 2
        inject = index == 2 and not self.injected and armed
        benign = ('normal', 'fragment', 'coalesce', 'cluster', 'wrap', 'detailed',
                  'detailed_crc', 'detailed_short')
        if inject and self.fault not in benign:
            with self.lock:
                self.injected = True
            fault = self.fault
            if fault in ('checksum', 'reconnect'):
                data = data[:-2] + b'!' + data[-1:]
            elif fault == 'timestamp_checksum':
                stamp = stamp[:-2] + b'!' + stamp[-1:]
            elif fault == 'repeat_stamp':
                stamp = line(encode(previous_timestamp, 4))
            elif fault == 'echo_overflow':
                data = line(encode(1000) + (b'&' + encode(1000)) * 3)
            elif fault == 'truncated':
                return header + stamp + data[:20], True
            elif fault == 'overlong':
                return header + stamp + b'0' * 1000 + b'\n\n', True
            elif fault == 'malformed':
                data = line(b'~~~')
            elif fault == 'unexpected':
                header = b'VV\n' + line(b'00')
            elif fault == 'beams':
                data = line(encode(1000))
            elif fault == 'echo':
                data = line(b'&' + encode(1000))
            elif fault == 'stopped':
                return b'QT\n00P\n\n', True
            elif fault == 'status':
                return command + b'\n' + line(b'02') + b'\n', True
            elif fault == 'ack_flood':
                return (command + b'\n00P\n\n') * 20, True
            elif fault == 'disconnect':
                return None, True
            elif fault == 'delayed':
                return b'', True
            return header + stamp + data + b'\n', True
        return header + stamp + data + b'\n', False

    def serve(self, client):
        command = None
        buffer = b''
        index = 0
        next_scan = 0
        broken = False
        try:
            while not self.stop.is_set():
                ready, _, _ = select.select([client], [], [], 0.002)
                if ready:
                    data = client.recv(8192)
                    if not data:
                        return
                    buffer += data
                    if buffer.startswith(b'\x02') and len(buffer) >= 14:
                        binary_command, buffer = buffer[:14], buffer[14:]
                        name = binary_command[5:9]
                        if name == b'AR00':
                            data = b'0000000'
                            if self.fault == 'detailed_short':
                                data = b'0'
                        else:
                            data = b'000003E80050' + b'0' * 52
                            data += b'FF' + b'0' * 62
                            data += b'0' * (28 * 64)
                        response = binary_frame(name, data)
                        if self.fault == 'detailed_crc':
                            response = response[:-5] + b'!!!!' + response[-1:]
                        self.send(client, response)
                    while b'\n' in buffer:
                        cmd, buffer = buffer.split(b'\n', 1)
                        self.commands.append(cmd)
                        if cmd == b'QT':
                            command = None
                            if broken and self.fault == 'reconnect':
                                # Keep old connection half-open, then refuse new clients briefly.
                                self.refuse_until = time.monotonic() + 0.8
                                continue
                            self.send(client, b'QT\n00P\n\n')
                        elif cmd == b'PP':
                            if self.fault == 'initialization':
                                self.send(client, self.response(cmd, [b'SCAN:0;']))
                                continue
                            if self.fault == 'half_open':
                                continue
                            self.send(client, self.response(cmd, [
                                b'MODL:UST-10LX;', b'DMIN:0020;', b'DMAX:10000;',
                                b'ARES:1440;', b'AMIN:0000;', b'AMAX:1008;', b'AFRT:0504;',
                                b'SCAN:2400;']))
                        elif cmd == b'VV':
                            if self.fault == 'metadata':
                                self.send(client, self.response(cmd, []))
                                continue
                            self.send(client, self.response(cmd, [
                                b'VEND:Hokuyo;', b'PROD:UST-10LX;',
                                b'FIRM:1.0(2020-01-01);',
                                b'PROT:SCIP 2.0;', b'SERI:MOCK;']))
                        elif cmd == b'II':
                            self.send(client, self.response(cmd, [
                                b'MODL:UST-10LX;', b'LASR:OFF;', b'SCSP:2400;',
                                b'MESM:IDLE;', b'SBPS:115200;', b'TIME:000000;',
                                b'STAT:Sensor works well.;']))
                        elif cmd in (b'TM0', b'TM2'):
                            self.send(client, self.response(cmd, []))
                        elif cmd == b'TM1':
                            if self.fault == 'calibration':
                                continue
                            timestamp = int((time.monotonic() - self.start_time) * 1000) + 100
                            self.send(client, self.response(cmd, [encode(timestamp, 4)]))
                        elif cmd[:2] in (b'MD', b'ME', b'ND', b'NE'):
                            command = cmd
                            self.starts += 1
                            index = 0
                            broken = False
                            self.send(client, cmd + b'\n00P\n\n')
                            next_scan = time.monotonic() + 0.01
                        else:
                            self.send(client, cmd + b'\n' + line(b'0E') + b'\n')
                if command and time.monotonic() >= next_scan and not broken:
                    index += 1
                    data, broken = self.scan(command, index)
                    if data is None:
                        client.shutdown(socket.SHUT_RDWR)
                        return
                    if self.fault == 'coalesce':
                        time.sleep(0.002)
                        extra, _ = self.scan(command, index + 1)
                        # The real device timestamp must advance in every coalesced frame.
                        self.send(client, data + extra)
                        index += 1
                    else:
                        self.send(client, data)
                    next_scan += 0.025
        except (OSError, ValueError):
            pass


class SerialBridge:
    """PTY exercises the real serial transport with the same SCIP emulator."""

    def __init__(self, port):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.socket = socket.create_connection(('127.0.0.1', port), timeout=1)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.forward)

    def forward(self):
        os.set_blocking(self.master, False)
        pending = bytearray()
        while not self.stop.is_set():
            readers = [self.master]
            if len(pending) < 65536:
                readers.append(self.socket)
            readable, writable, _ = select.select(
                readers, [self.master] if pending else [], [], 0.01)
            for endpoint in readable:
                if endpoint == self.master:
                    try:
                        data = os.read(self.master, 4096)
                    except BlockingIOError:
                        continue
                    self.socket.sendall(data)
                else:
                    data = self.socket.recv(4096)
                    if not data:
                        return
                    pending.extend(data)
            if writable:
                try:
                    written = os.write(self.master, pending)
                except BlockingIOError:
                    continue
                del pending[:written]

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *args):
        self.stop.set()
        self.thread.join(timeout=1)
        assert not self.thread.is_alive()
        self.socket.close()
        os.close(self.master)
        os.close(self.slave)


class Reliability(unittest.TestCase):
    def run_driver(self, *args):
        result = subprocess.run([BINARY, *map(str, args)], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout)

    @unittest.skipUnless(BASELINE, 'system urg_c baseline executable unavailable')
    def test_upstream_regression(self):
        with Sensor('reconnect') as server:
            environment = os.environ.copy()
            baseline_dir = environment.get('URG_BASELINE_LIBRARY_DIR')
            if baseline_dir:
                environment['LD_LIBRARY_PATH'] = baseline_dir + ':' + environment.get(
                    'LD_LIBRARY_PATH', '')
            result = subprocess.run([BASELINE, str(server.port)], stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True, timeout=10,
                                    env=environment)
            self.assertEqual(result.returncode, 0, result.stdout)
            self.assertIn('1009 -8 -5 -5 -13', result.stdout)

    def test_unit(self):
        self.run_driver('unit')

    def test_all_modes(self):
        for mode in range(4):
            with self.subTest(mode=mode), Sensor() as server:
                self.run_driver('wrapper', server.port, mode, 'normal')

    def test_framing(self):
        for fault in ('fragment', 'coalesce', 'cluster', 'wrap'):
            with self.subTest(fault=fault), Sensor(fault) as server:
                self.run_driver('wrapper', server.port, 0, fault)

    def test_protocol_faults(self):
        for fault in ('checksum', 'timestamp_checksum', 'truncated', 'malformed', 'unexpected',
                      'beams', 'echo', 'status', 'ack_flood', 'overlong', 'stopped',
                      'disconnect', 'delayed', 'repeat_stamp'):
            with self.subTest(fault=fault), Sensor(fault) as server:
                self.run_driver('wrapper', server.port, 0, fault)

    def test_two_nodes_recovery(self):
        with Sensor('checksum') as front, Sensor() as rear:
            self.run_driver('nodes', front.port, rear.port, 'recover')

    def test_exact_failure_reconnect(self):
        with Sensor('reconnect') as front, Sensor() as rear:
            self.run_driver('nodes', front.port, rear.port, 'reconnect')

    def test_extra_echo_rejected(self):
        with Sensor('echo_overflow') as server:
            self.run_driver('wrapper', server.port, 2, 'echo_overflow')

    def test_parallel_wrappers(self):
        with Sensor('checksum') as front, Sensor() as rear:
            self.run_driver('parallel_wrappers', front.port, rear.port)

    def test_simulated_time(self):
        with Sensor() as server:
            self.run_driver('sim_time', server.port)

    def test_calibration(self):
        with Sensor() as server:
            self.run_driver('calibration', server.port)

    def test_shutdown_calibration(self):
        with Sensor('calibration') as server:
            self.run_driver('shutdown_calibration', server.port)

    def test_metadata_constructor_cleanup(self):
        with Sensor('metadata') as server:
            self.run_driver('resources', server.port)

    def test_detailed_status(self):
        for fault in ('detailed', 'detailed_crc', 'detailed_short'):
            with self.subTest(fault=fault), Sensor(fault) as server:
                self.run_driver('wrapper', server.port, 0, fault)

    def test_serial_modes(self):
        for mode in range(4):
            with self.subTest(mode=mode), Sensor() as server, SerialBridge(server.port) as bridge:
                self.run_driver('wrapper', bridge.path, mode, 'normal')

    @unittest.skipUnless(PREFIX, 'component plugin installation prefix not supplied')
    def test_component_container(self):
        with Sensor() as front, Sensor() as rear:
            env = dict(os.environ)
            env['AMENT_PREFIX_PATH'] = PREFIX + ':' + env.get('AMENT_PREFIX_PATH', '')
            container_env = dict(env)
            sanitizers = os.environ.get('URG_TEST_SANITIZERS', '')
            program = CONTAINER if sanitizers and CONTAINER else os.path.join(
                get_package_prefix('rclcpp_components'),
                'lib/rclcpp_components/component_container_mt')
            runtime = None if CONTAINER else ('libasan.so' if 'address' in sanitizers else (
                'libtsan.so' if 'thread' in sanitizers else None))
            if runtime:
                container_env['LD_PRELOAD'] = subprocess.check_output(
                    ['cc', '-print-file-name=' + runtime], text=True).strip()
            container = subprocess.Popen(
                [program,
                 '--ros-args', '-r', '__node:=reliability_container',
                 '-p', 'thread_num:=4'], env=container_env,
                start_new_session=True,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            try:
                for name, server in [('front', front), ('rear', rear)]:
                    result = subprocess.run([
                        'ros2', 'component', 'load', '--no-daemon', '--spin-time', '3',
                        '/reliability_container', 'urg_node', 'urg_node::UrgNode',
                        '--node-namespace', '/' + name, '-n', 'urg_node',
                        '-p', 'ip_address:=127.0.0.1', '-p', 'ip_port:=' + str(server.port),
                        '-e', 'use_intra_process_comms:=true'], env=env, text=True,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=15)
                    self.assertEqual(result.returncode, 0, result.stdout)
                self.run_driver('observe')
                result = subprocess.run([
                    'ros2', 'component', 'unload', '--no-daemon', '--spin-time', '3',
                    '/reliability_container', '1'], env=env, text=True,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
                self.assertEqual(result.returncode, 0, result.stdout)
                self.run_driver('observe_rear')
            finally:
                if container.poll() is None:
                    os.killpg(container.pid, signal.SIGINT)
                try:
                    output, _ = container.communicate(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(container.pid, signal.SIGKILL)
                    output, _ = container.communicate(timeout=5)
                    self.fail('component container shutdown hung: ' + output)
                self.assertEqual(container.returncode, 0, output)

    def test_constructor_cleanup(self):
        with Sensor('initialization') as server:
            self.run_driver('resources', server.port)

    def test_shutdown_half_open(self):
        with Sensor('half_open') as server:
            self.run_driver('unavailable', server.port)

    def test_shutdown_refused(self):
        with socket.socket() as unused:
            unused.bind(('127.0.0.1', 0))
            self.run_driver('unavailable', unused.getsockname()[1])


if __name__ == '__main__':
    unittest.main(verbosity=2)
