"""Comprehensive deterministic verification suite for PantographLab.

Uses only the Python standard library. The suite independently verifies exact
homothety math, inverse kinematics, collision margins, binary STL validity,
generator determinism, browser behavior, offline/privacy posture, OpenSCAD
reference consistency, and documentation honesty.
"""

from __future__ import print_function

import ast
import base64
import functools
import hashlib
import http.server
import json
import math
import os
import re
import socket
import socketserver
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.parse
import urllib.request
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / 'cad'
CHROME_DEFAULT = Path('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome')
TAU = math.pi * 2.0
UNIT_MM = 30.0
RATIOS = (2, 3, 4)
LINK_BOSS_RADIUS_MM = 9.0
LINK_THICKNESS_MM = 4.0
LONG_LINK_SPAN_MM = 120.0
ADJUSTABLE_LINK_SPAN_MM = 90.0
PHI_MIN_DEG = 50.0
PHI_MAX_DEG = 130.0
TRACER_MIN_RADIUS_MM = 25.5
TRACER_MAX_RADIUS_MM = 54.0


# ---------------------------------------------------------------------------
# Binary STL helpers
# ---------------------------------------------------------------------------


def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84 or (len(data) - 84) % 50 != 0:
        raise AssertionError(path.name + ' has an invalid binary STL byte length')
    declared = struct.unpack('<I', data[80:84])[0]
    if declared != (len(data) - 84) // 50:
        raise AssertionError(path.name + ' triangle count does not match byte length')
    triangles = []
    offset = 84
    for _ in range(declared):
        normal = struct.unpack_from('<3f', data, offset)
        offset += 12
        vertices = []
        for _vertex in range(3):
            vertices.append(struct.unpack_from('<3f', data, offset))
            offset += 12
        attribute = struct.unpack_from('<H', data, offset)[0]
        offset += 2
        triangles.append({'normal': normal, 'vertices': vertices, 'attribute': attribute})
    if offset != len(data):
        raise AssertionError(path.name + ' has trailing bytes')
    return {'data': data, 'count': declared, 'triangles': triangles}


def sub3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def signed_volume(vertices):
    a, b, c = vertices
    return (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    ) / 6.0


def stl_component_volumes(mesh):
    parent = list(range(mesh['count']))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(first, second):
        root_first = find(first)
        root_second = find(second)
        if root_first != root_second:
            parent[root_second] = root_first

    vertex_to_triangles = {}
    for index, triangle in enumerate(mesh['triangles']):
        for vertex in triangle['vertices']:
            vertex_to_triangles.setdefault(vertex, []).append(index)
    for indices in vertex_to_triangles.values():
        for other in indices[1:]:
            union(indices[0], other)

    components = {}
    for index, triangle in enumerate(mesh['triangles']):
        components.setdefault(find(index), []).append(triangle['vertices'])
    return [
        sum(signed_volume(vertices) for vertices in triangles)
        for triangles in components.values()
    ]


# ---------------------------------------------------------------------------
# Independent pantograph kinematics and collision helpers
# ---------------------------------------------------------------------------


def vec_add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def vec_scale(a, factor):
    return (a[0] * factor, a[1] * factor)


def vec_len(a):
    return math.hypot(a[0], a[1])


def distance2(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def cross2(a, b):
    return a[0] * b[1] - a[1] * b[0]


def forward_pose(theta_deg, phi_deg, ratio):
    theta = math.radians(theta_deg)
    phi = math.radians(phi_deg)
    u = (math.cos(theta), math.sin(theta))
    v = (math.cos(theta + phi), math.sin(theta + phi))
    O = (0.0, 0.0)
    A = vec_scale(u, UNIT_MM)
    C = vec_scale(u, ratio * UNIT_MM)
    B = vec_add(C, vec_scale(v, UNIT_MM))
    P = vec_add(A, vec_scale(v, UNIT_MM))
    Q = vec_add(C, vec_scale(v, ratio * UNIT_MM))
    return {'O': O, 'A': A, 'C': C, 'B': B, 'P': P, 'Q': Q, 'u': u, 'v': v, 'ratio': ratio, 'phi_deg': phi_deg}


def inverse_pose(point, ratio, branch):
    r = vec_len(point)
    if r <= 0.0 or r > 2.0 * UNIT_MM + 1e-12:
        raise AssertionError('point outside independent inverse workspace')
    cos_alpha = (r * r + UNIT_MM * UNIT_MM - UNIT_MM * UNIT_MM) / (2.0 * UNIT_MM * r)
    alpha = math.acos(max(-1.0, min(1.0, cos_alpha)))
    gamma = math.atan2(point[1], point[0])
    theta = gamma + (alpha if branch >= 0 else -alpha)
    u = (math.cos(theta), math.sin(theta))
    A = vec_scale(u, UNIT_MM)
    along = vec_sub(point, A)
    along_length = vec_len(along)
    v = (along[0] / along_length, along[1] / along_length)
    C = vec_scale(u, ratio * UNIT_MM)
    B = vec_add(C, vec_scale(v, UNIT_MM))
    Q = vec_add(C, vec_scale(v, ratio * UNIT_MM))
    phi = math.degrees(math.atan2(abs(cross2(u, v)), u[0] * v[0] + u[1] * v[1]))
    return {'O': (0.0, 0.0), 'A': A, 'C': C, 'B': B, 'P': point, 'Q': Q, 'u': u, 'v': v, 'ratio': ratio, 'phi_deg': phi}


def closure_errors(pose):
    ratio = pose['ratio']
    return [
        abs(distance2(pose['O'], pose['A']) - UNIT_MM),
        abs(distance2(pose['O'], pose['C']) - ratio * UNIT_MM),
        abs(distance2(pose['C'], pose['B']) - UNIT_MM),
        abs(distance2(pose['C'], pose['Q']) - ratio * UNIT_MM),
        abs(distance2(pose['A'], pose['P']) - UNIT_MM),
        abs(distance2(pose['B'], pose['P']) - (ratio - 1.0) * UNIT_MM),
    ]


def point_segment_distance(point, a, b):
    ab = vec_sub(b, a)
    length_sq = ab[0] * ab[0] + ab[1] * ab[1]
    if length_sq <= 0.0:
        return distance2(point, a)
    t = ((point[0] - a[0]) * ab[0] + (point[1] - a[1]) * ab[1]) / length_sq
    t = max(0.0, min(1.0, t))
    closest = (a[0] + ab[0] * t, a[1] + ab[1] * t)
    return distance2(point, closest)


def orientation2(a, b, c):
    return cross2(vec_sub(b, a), vec_sub(c, a))


def on_segment(a, b, point):
    return (min(a[0], b[0]) - 1e-12 <= point[0] <= max(a[0], b[0]) + 1e-12
            and min(a[1], b[1]) - 1e-12 <= point[1] <= max(a[1], b[1]) + 1e-12)


def segments_intersect_2d(a, b, c, d):
    o1 = orientation2(a, b, c)
    o2 = orientation2(a, b, d)
    o3 = orientation2(c, d, a)
    o4 = orientation2(c, d, b)
    if o1 * o2 < 0.0 and o3 * o4 < 0.0:
        return True
    return ((abs(o1) <= 1e-12 and on_segment(a, b, c))
            or (abs(o2) <= 1e-12 and on_segment(a, b, d))
            or (abs(o3) <= 1e-12 and on_segment(c, d, a))
            or (abs(o4) <= 1e-12 and on_segment(c, d, b)))


def segment_segment_distance_2d(a, b, c, d):
    if segments_intersect_2d(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance(a, c, d),
        point_segment_distance(b, c, d),
        point_segment_distance(c, a, b),
        point_segment_distance(d, a, b),
    )


def physical_link_segments(pose):
    link1_end = vec_add(pose['O'], vec_scale(pose['u'], LONG_LINK_SPAN_MM))
    link2_end = vec_add(pose['C'], vec_scale(pose['v'], LONG_LINK_SPAN_MM))
    link4_end = vec_add(pose['B'], vec_scale(pose['u'], -ADJUSTABLE_LINK_SPAN_MM))
    return {
        'link1_OC': (pose['O'], link1_end),
        'link2_CQ': (pose['C'], link2_end),
        'link3_AP': (pose['A'], pose['P']),
        'link4_BP': (pose['B'], link4_end),
    }


def independent_collision_sweep():
    link_z = {
        'link1_OC': (0.0, LINK_THICKNESS_MM),
        'link2_CQ': (LINK_THICKNESS_MM, 2.0 * LINK_THICKNESS_MM),
        'link3_AP': (LINK_THICKNESS_MM, 2.0 * LINK_THICKNESS_MM),
        'link4_BP': (2.0 * LINK_THICKNESS_MM, 3.0 * LINK_THICKNESS_MM),
    }
    adjacent = {
        tuple(sorted(('link1_OC', 'link2_CQ'))),
        tuple(sorted(('link2_CQ', 'link4_BP'))),
        tuple(sorted(('link4_BP', 'link3_AP'))),
        tuple(sorted(('link3_AP', 'link1_OC'))),
    }
    names = sorted(link_z)
    min_margin = float('inf')
    min_vertical = float('inf')
    collisions = []
    count = 0
    for ratio in RATIOS:
        for theta_index in range(24):
            theta = theta_index * 15.0
            for phi_index in range(41):
                phi = PHI_MIN_DEG + (PHI_MAX_DEG - PHI_MIN_DEG) * phi_index / 40.0
                pose = forward_pose(theta, phi, ratio)
                segments = physical_link_segments(pose)
                count += 1
                for first_index, first in enumerate(names):
                    for second in names[first_index + 1:]:
                        pair = tuple(sorted((first, second)))
                        if pair in adjacent:
                            continue
                        z0a, z1a = link_z[first]
                        z0b, z1b = link_z[second]
                        vertical_gap = max(z0a, z0b) - min(z1a, z1b)
                        if vertical_gap > 0.0:
                            min_vertical = min(min_vertical, vertical_gap)
                            continue
                        distance = segment_segment_distance_2d(
                            segments[first][0], segments[first][1],
                            segments[second][0], segments[second][1])
                        margin = distance - 2.0 * LINK_BOSS_RADIUS_MM
                        min_margin = min(min_margin, margin)
                        if margin <= 0.0:
                            collisions.append((ratio, theta, phi, first, second, margin))
    return {
        'sample_count': count,
        'min_margin': min_margin,
        'min_vertical': min_vertical,
        'collisions': collisions,
    }


def chord_distance_to_point(point, a, b):
    bx = b[0] - a[0]
    by = b[1] - a[1]
    length = math.hypot(bx, by)
    if length <= 0.0:
        raise AssertionError('zero-length bore chord')
    return abs((point[0] - a[0]) * by - (point[1] - a[1]) * bx) / length


# ---------------------------------------------------------------------------
# Minimal Chrome DevTools Protocol harness, stdlib only
# ---------------------------------------------------------------------------


def chrome_executable():
    configured = Path(os.environ.get('CHROME_PATH', str(CHROME_DEFAULT)))
    if not configured.is_file():
        raise unittest.SkipTest('Chrome is unavailable for browser smoke tests')
    return configured


class WebSocketConnection(object):
    """Minimal RFC 6455 client sufficient for loopback Chrome DevTools messages."""

    def __init__(self, url, timeout=5.0):
        prefix = 'ws' + '://'
        if not url.startswith(prefix):
            raise ValueError('only websocket URLs are supported')
        rest = url[len(prefix):]
        hostport, _slash, path = rest.partition('/')
        host, _colon, port_text = hostport.partition(':')
        if host not in ('127.0.0.1', 'localhost'):
            raise ValueError('only loopback websocket URLs are supported')
        self.sock = socket.create_connection((host, int(port_text)), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode('ascii')
        request = (
            'GET /' + path + ' HTTP/1.1\r\n'
            'Host: ' + hostport + '\r\n'
            'Upgrade: websocket\r\n'
            'Connection: Upgrade\r\n'
            'Sec-WebSocket-Key: ' + key + '\r\n'
            'Sec-WebSocket-Version: 13\r\n\r\n'
        )
        self.sock.sendall(request.encode('ascii'))
        response = self._read_http_headers()
        status = response.split(b'\r\n', 1)[0]
        if b' 101' not in status:
            raise ConnectionError('websocket upgrade failed: ' + status.decode('latin1', 'replace'))

    def _read_http_headers(self):
        data = b''
        while b'\r\n\r\n' not in data:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError('websocket closed during upgrade')
            data += chunk
            if len(data) > 16384:
                raise ConnectionError('websocket upgrade response too large')
        return data

    def _read_exactly(self, count):
        data = b''
        while len(data) < count:
            chunk = self.sock.recv(count - len(data))
            if not chunk:
                raise ConnectionError('websocket closed unexpectedly')
            data += chunk
        return data

    def _send_frame(self, opcode, payload):
        length = len(payload)
        if length < 126:
            header = bytes(bytearray([0x80 | opcode, 0x80 | length]))
        elif length < 65536:
            header = bytes(bytearray([0x80 | opcode, 0x80 | 126])) + struct.pack('!H', length)
        else:
            header = bytes(bytearray([0x80 | opcode, 0x80 | 127])) + struct.pack('!Q', length)
        mask = os.urandom(4)
        masked = bytes(bytearray([value ^ mask[index % 4] for index, value in enumerate(bytearray(payload))]))
        self.sock.sendall(header + mask + masked)

    def send_json(self, value):
        self._send_frame(1, json.dumps(value, separators=(',', ':')).encode('utf-8'))

    def recv_json(self):
        fragments = b''
        started = False
        while True:
            first, second = self._read_exactly(2)
            final = bool(first & 0x80)
            opcode = first & 0x0f
            masked = bool(second & 0x80)
            length = second & 0x7f
            if length == 126:
                length = struct.unpack('!H', self._read_exactly(2))[0]
            elif length == 127:
                length = struct.unpack('!Q', self._read_exactly(8))[0]
            mask = self._read_exactly(4) if masked else b''
            payload = self._read_exactly(length)
            if masked:
                payload = bytes(bytearray([value ^ mask[index % 4] for index, value in enumerate(bytearray(payload))]))
            if opcode == 8:
                raise ConnectionError('websocket close frame received')
            if opcode == 9:
                self._send_frame(10, payload)
                continue
            if opcode == 10:
                continue
            if opcode in (1, 2):
                fragments = payload
                started = True
            elif opcode == 0 and started:
                fragments += payload
            else:
                continue
            if final:
                return json.loads(fragments.decode('utf-8'))

    def settimeout(self, timeout):
        self.sock.settimeout(timeout)

    def close(self):
        try:
            self._send_frame(8, b'')
        except Exception:
            pass
        self.sock.close()


class CDPSession(object):
    def __init__(self, websocket_url):
        self.connection = WebSocketConnection(websocket_url)
        self.next_id = 0
        self.events = []

    def call(self, method, params=None, timeout=10.0):
        self.next_id += 1
        message_id = self.next_id
        self.connection.send_json({'id': message_id, 'method': method, 'params': params or {}})
        deadline = time.monotonic() + timeout
        self.connection.settimeout(timeout)
        while time.monotonic() < deadline:
            try:
                message = self.connection.recv_json()
            except socket.timeout:
                continue
            if message.get('id') == message_id:
                if 'error' in message:
                    raise AssertionError(method + ' failed: ' + json.dumps(message['error']))
                return dict(message.get('result', {}))
            self.events.append(message)
        raise TimeoutError('timed out waiting for ' + method)

    def pump_events(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            self.connection.settimeout(min(0.2, max(0.01, remaining)))
            try:
                self.events.append(self.connection.recv_json())
            except socket.timeout:
                pass

    def evaluate(self, expression, timeout=10.0):
        result = self.call('Runtime.evaluate', {
            'expression': expression,
            'returnByValue': True,
            'awaitPromise': True,
        }, timeout=timeout)
        if 'exceptionDetails' in result:
            details = result['exceptionDetails']
            text = details.get('text', 'evaluation exception')
            exception = details.get('exception', {})
            raise AssertionError(text + ': ' + str(exception.get('description', exception.get('value', ''))))
        return result.get('result', {}).get('value')

    def navigate(self, url):
        self.call('Page.navigate', {'url': url})

    def wait_until(self, expression, timeout=10.0, interval=0.1):
        deadline = time.monotonic() + timeout
        last_error = ''
        while time.monotonic() < deadline:
            try:
                value = self.evaluate(expression, timeout=2.0)
                if value:
                    return value
            except Exception as exc:
                last_error = str(exc)
            self.pump_events(interval)
        raise TimeoutError('condition did not become true: ' + expression + ('; last error ' + last_error if last_error else ''))

    def close(self):
        self.connection.close()


@contextmanager
def headless_chrome():
    chrome = chrome_executable()
    with tempfile.TemporaryDirectory(prefix='pantograph-cdp-') as profile:
        command = [
            str(chrome), '--headless=new', '--disable-gpu', '--no-first-run',
            '--no-default-browser-check', '--disable-dev-shm-usage', '--mute-audio',
            '--disable-background-networking', '--disable-component-update', '--disable-sync',
            '--metrics-recording-only', '--deny-permission-prompts',
            '--user-data-dir=' + profile, '--remote-debugging-port=0', 'about:blank',
        ]
        proc = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        session = None
        try:
            port_file = Path(profile) / 'DevToolsActivePort'
            deadline = time.monotonic() + 8.0
            while not port_file.is_file() and time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise AssertionError('Chrome exited before opening DevTools')
                time.sleep(0.05)
            if not port_file.is_file():
                raise AssertionError('Chrome did not write DevToolsActivePort')
            port = port_file.read_text(encoding='utf-8').splitlines()[0].strip()
            endpoint = 'http' + '://127.0.0.1:' + port + '/json/list'
            targets = None
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline:
                try:
                    targets = json.loads(urllib.request.urlopen(endpoint, timeout=1).read().decode('utf-8'))
                    break
                except Exception:
                    time.sleep(0.05)
            if targets is None:
                raise AssertionError('Chrome DevTools target list unavailable')
            pages = [target for target in targets if target.get('type') == 'page' and target.get('url') == 'about:blank']
            if not pages:
                raise AssertionError('Chrome page target unavailable')
            session = CDPSession(pages[0]['webSocketDebuggerUrl'])
            session.call('Runtime.enable')
            session.call('Page.enable')
            session.call('Log.enable')
            session.call('Network.enable')
            yield session
        finally:
            if session is not None:
                try:
                    session.close()
                except Exception:
                    pass
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=4)


class QuietRequestHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, format_string, *args):
        del format_string, args


class ReusableTCPServer(socketserver.TCPServer):
    allow_reuse_address = True


@contextmanager
def local_static_server():
    handler = functools.partial(QuietRequestHandler, directory=str(ROOT))
    server = ReusableTCPServer(('127.0.0.1', 0), handler)
    thread = threading.Thread(target=server.serve_forever)
    thread.daemon = True
    thread.start()
    try:
        yield 'http' + '://127.0.0.1:' + str(server.server_address[1]) + '/index.html'
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=3)


def browser_error_messages(events):
    errors = []
    for event in events:
        method = event.get('method')
        params = event.get('params', {})
        if method == 'Runtime.exceptionThrown':
            details = params.get('exceptionDetails', {})
            exception = details.get('exception', {})
            errors.append(details.get('text', 'exception') + ' ' + str(exception.get('description', exception.get('value', ''))))
        elif method == 'Runtime.consoleAPICalled' and params.get('type') in ('error', 'assert'):
            parts = []
            for argument in params.get('args', []):
                parts.append(str(argument.get('value', argument.get('description', ''))))
            errors.append('console ' + str(params.get('type')) + ': ' + ' '.join(parts))
        elif method == 'Log.entryAdded':
            entry = params.get('entry', {})
            if entry.get('level') == 'error':
                errors.append(str(entry.get('source', 'log')) + ': ' + str(entry.get('text', '')))
    return errors


def external_network_requests(events):
    external = []
    for event in events:
        if event.get('method') != 'Network.requestWillBeSent':
            continue
        url = event.get('params', {}).get('request', {}).get('url', '')
        parsed = urllib.parse.urlparse(url)
        if parsed.scheme in ('http', 'https') and parsed.hostname not in ('127.0.0.1', 'localhost'):
            external.append(url)
    return external


def assert_clean_browser(testcase, browser):
    testcase.assertEqual([], browser_error_messages(browser.events), 'browser errors')
    testcase.assertEqual([], external_network_requests(browser.events), 'external network requests')


# ---------------------------------------------------------------------------
# Exact affine kinematics tests
# ---------------------------------------------------------------------------


class ExactPantographMathTests(unittest.TestCase):
    def test_forward_constructor_preserves_all_joint_distances(self):
        worst = 0.0
        for ratio in RATIOS:
            for theta in (-170.0, -45.0, 0.0, 38.0, 127.0):
                for phi in (50.0, 73.0, 105.0, 130.0):
                    pose = forward_pose(theta, phi, ratio)
                    worst = max(worst, max(closure_errors(pose)))
        self.assertLess(worst, 1.0e-11)

    def test_homothety_collinearity_and_ratio_dense_sweep(self):
        worst_cross = 0.0
        worst_ratio = 0.0
        samples = 0
        for ratio in RATIOS:
            for theta_index in range(24):
                theta = theta_index * 15.0
                for phi_index in range(17):
                    phi = PHI_MIN_DEG + (PHI_MAX_DEG - PHI_MIN_DEG) * phi_index / 16.0
                    pose = forward_pose(theta, phi, ratio)
                    worst_cross = max(worst_cross, abs(cross2(pose['P'], pose['Q'])))
                    worst_ratio = max(worst_ratio, abs(vec_len(pose['Q']) / vec_len(pose['P']) - ratio))
                    samples += 1
        self.assertEqual(1224, samples)
        self.assertLess(worst_cross, 1.0e-9)
        self.assertLess(worst_ratio, 1.0e-12)

    def test_inverse_solver_round_trips_both_parallelogram_branches(self):
        worst_point = 0.0
        worst_ratio = 0.0
        worst_closure = 0.0
        samples = [
            (30.0, 0.0), (38.0, 12.0), (44.0, -17.0),
            (-32.0, 18.0), (-41.0, -13.0), (12.0, 35.0),
        ]
        for point in samples:
            self.assertGreaterEqual(vec_len(point), TRACER_MIN_RADIUS_MM)
            self.assertLessEqual(vec_len(point), TRACER_MAX_RADIUS_MM)
            for ratio in RATIOS:
                for branch in (-1, 1):
                    pose = inverse_pose(point, ratio, branch)
                    worst_point = max(worst_point, distance2(pose['P'], point))
                    worst_ratio = max(worst_ratio, abs(vec_len(pose['Q']) / vec_len(pose['P']) - ratio))
                    worst_closure = max(worst_closure, max(closure_errors(pose)))
        self.assertLess(worst_point, 1.0e-12)
        self.assertLess(worst_ratio, 1.0e-12)
        self.assertLess(worst_closure, 1.0e-10)

    def test_equal_unit_geometry_maps_workspace_to_safe_angle_envelope(self):
        for index in range(101):
            radius = TRACER_MIN_RADIUS_MM + (TRACER_MAX_RADIUS_MM - TRACER_MIN_RADIUS_MM) * index / 100.0
            phi = math.degrees(2.0 * math.acos(radius / (2.0 * UNIT_MM)))
            self.assertGreaterEqual(phi, PHI_MIN_DEG - 1e-12)
            self.assertLessEqual(phi, PHI_MAX_DEG + 1e-12)

    def test_exact_vector_identity_is_not_a_numerical_fit(self):
        point = (37.0, -19.0)
        for ratio in RATIOS:
            scaled = vec_scale(point, ratio)
            self.assertEqual(scaled[0], ratio * point[0])
            self.assertEqual(scaled[1], ratio * point[1])
            self.assertEqual(0.0, cross2(point, scaled))
            self.assertEqual(ratio, vec_len(scaled) / vec_len(point))

    def test_dimensions_embed_the_exact_vector_proof_and_hole_map(self):
        dims = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))
        self.assertIn('Q = k*a*u + k*b*v = k*P', dims['pantograph']['vector_proof'])
        self.assertEqual(30.0, dims['pantograph']['unit_a_mm'])
        self.assertEqual(30.0, dims['pantograph']['unit_b_mm'])
        for ratio in RATIOS:
            entry = dims['pantograph']['ratio_hole_map'][str(ratio)]
            self.assertEqual(30.0 * ratio, entry['link1_O_to_C']['C_x_mm'])
            self.assertEqual(30.0 * ratio, entry['link2_C_to_Q']['Q_x_mm'])
            self.assertEqual(30.0 * (ratio - 1), entry['link4_B_to_P']['P_x_mm'])

    def test_generator_kinematic_audit_matches_independent_sweep(self):
        dims = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))
        audit = dims['pantograph']['kinematic_audit']
        self.assertEqual(1224, audit['sample_count'])
        self.assertLess(audit['max_abs_opq_cross_mm2'], 1.0e-9)
        self.assertLess(audit['max_abs_ratio_error'], 1.0e-12)
        self.assertLess(audit['max_abs_link_closure_error_mm'], 1.0e-12)


class CollisionAuditTests(unittest.TestCase):
    def test_independent_workspace_sweep_has_zero_unintended_collisions(self):
        result = independent_collision_sweep()
        self.assertEqual(2952, result['sample_count'])
        self.assertEqual([], result['collisions'])
        self.assertGreater(result['min_margin'], 0.0)

    def test_analytic_same_height_margin_matches_dense_worst_case(self):
        result = independent_collision_sweep()
        analytic = (min(RATIOS) - 1.0) * UNIT_MM * math.sin(math.radians(PHI_MIN_DEG)) - 2.0 * LINK_BOSS_RADIUS_MM
        self.assertAlmostEqual(4.981333293569328, analytic, delta=1e-12)
        self.assertAlmostEqual(analytic, result['min_margin'], delta=1e-9)

    def test_vertical_layering_separates_non_parallel_crossing_pairs(self):
        result = independent_collision_sweep()
        self.assertAlmostEqual(4.0, result['min_vertical'], delta=1e-12)

    def test_dimensions_collision_audit_matches_independent_sweep(self):
        dims = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))
        audit = dims['workspace']['collision_audit']
        result = independent_collision_sweep()
        self.assertEqual(0, audit['unintended_collision_count'])
        self.assertEqual(result['sample_count'], audit['sample_count'])
        self.assertAlmostEqual(result['min_margin'], audit['min_same_height_planar_margin_mm'], delta=1e-9)
        self.assertAlmostEqual(result['min_vertical'], audit['min_vertical_gap_for_separated_pairs_mm'], delta=1e-12)
        self.assertTrue(audit['adjacent_joint_pairs_are_intentional_interfaces'])

    def test_collision_audit_includes_full_adjustment_tails(self):
        dims = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))
        self.assertEqual(120.0, LONG_LINK_SPAN_MM)
        self.assertEqual(90.0, ADJUSTABLE_LINK_SPAN_MM)
        long_meta = dims['link_geometry']
        self.assertEqual(18.0, long_meta['width_mm'])
        worst = dims['workspace']['collision_audit']['worst_same_height_case']
        self.assertEqual(['link2_CQ', 'link3_AP'], worst['pair'])
        self.assertEqual(2, worst['ratio'])
        self.assertAlmostEqual(PHI_MIN_DEG, worst['phi_deg'], delta=1e-12)


# ---------------------------------------------------------------------------
# Binary STL and CAD metadata tests
# ---------------------------------------------------------------------------


class BinaryStlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.files = {
            'links': CAD / 'pantograph_links.stl',
            'anchor': CAD / 'pantograph_anchor_foot.stl',
            'pins': CAD / 'pantograph_pivot_pins.stl',
            'collets': CAD / 'pantograph_collets.stl',
        }
        cls.meshes = {}
        for key, path in cls.files.items():
            if not path.is_file():
                raise unittest.SkipTest('missing generated STL ' + path.name + '; run cad/generate_pantograph.py')
            cls.meshes[key] = read_binary_stl(path)
        cls.dimensions = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))

    def test_binary_stl_exact_byte_length_structure_and_metadata(self):
        for key, mesh in self.meshes.items():
            with self.subTest(mesh=key):
                self.assertEqual(84 + mesh['count'] * 50, len(mesh['data']))
                metadata = self.dimensions['stl_files'][self.files[key].name]
                self.assertEqual(mesh['count'], metadata['triangles'])
                self.assertEqual(len(mesh['data']), metadata['bytes'])
                self.assertGreater(mesh['count'], 100)
                for triangle in mesh['triangles']:
                    self.assertEqual(0, triangle['attribute'])
                    self.assertEqual(3, len(triangle['vertices']))

    def test_all_vertices_are_finite_and_print_side_is_nonnegative(self):
        for key, mesh in self.meshes.items():
            with self.subTest(mesh=key):
                for triangle in mesh['triangles']:
                    for vertex in triangle['vertices']:
                        self.assertTrue(all(math.isfinite(component) for component in vertex))
                        self.assertGreaterEqual(vertex[2], -1e-6)

    def test_zero_degenerate_triangles_and_consistent_outward_normals(self):
        for key, mesh in self.meshes.items():
            with self.subTest(mesh=key):
                worst_error = 0.0
                for triangle in mesh['triangles']:
                    a, b, c = triangle['vertices']
                    cross = cross3(sub3(b, a), sub3(c, a))
                    length = norm3(cross)
                    self.assertGreater(length, 1.0e-10, 'degenerate triangle in ' + key)
                    geometric = (cross[0] / length, cross[1] / length, cross[2] / length)
                    stored = triangle['normal']
                    self.assertAlmostEqual(1.0, norm3(stored), delta=2.0e-6)
                    error = max(abs(geometric[index] - stored[index]) for index in range(3))
                    worst_error = max(worst_error, error)
                    self.assertLess(error, 5.0e-5, 'stored normal inconsistent with winding')
                self.assertGreater(worst_error, 0.0, 'test did not inspect real float32 normal rounding')

    def test_watertight_manifold_edges_exactly_two_triangles(self):
        for key, mesh in self.meshes.items():
            with self.subTest(mesh=key):
                undirected = {}
                directed = {}
                for triangle in mesh['triangles']:
                    vertices = triangle['vertices']
                    for edge_index in range(3):
                        a = vertices[edge_index]
                        b = vertices[(edge_index + 1) % 3]
                        directed[(a, b)] = directed.get((a, b), 0) + 1
                        undirected_key = (a, b) if a <= b else (b, a)
                        undirected[undirected_key] = undirected.get(undirected_key, 0) + 1
                bad_undirected = [edge for edge, count in undirected.items() if count != 2]
                bad_directed = []
                for edge, count in directed.items():
                    reverse = (edge[1], edge[0])
                    if count != 1 or directed.get(reverse, 0) != 1:
                        bad_directed.append(edge)
                self.assertEqual([], bad_undirected, 'non-manifold undirected edges')
                self.assertEqual([], bad_directed, 'oriented edge mismatch')
                self.assertEqual(mesh['count'] * 3 // 2, len(undirected))

    def test_positive_signed_volumes_match_dimensions_and_components(self):
        expected_components = {'links': 4, 'anchor': 1, 'pins': 6, 'collets': 2}
        for key, mesh in self.meshes.items():
            with self.subTest(mesh=key):
                volume = sum(signed_volume(triangle['vertices']) for triangle in mesh['triangles'])
                metadata = self.dimensions['stl_files'][self.files[key].name]
                self.assertGreater(volume, 0.0)
                self.assertAlmostEqual(metadata['signed_volume_mm3'], volume, delta=max(0.02, abs(volume) * 2.0e-6))
                component_volumes = stl_component_volumes(mesh)
                self.assertEqual(expected_components[key], len(component_volumes))
                self.assertTrue(all(component_volume > 0.0 for component_volume in component_volumes))

    def test_every_stl_fits_180mm_bed_and_expected_spans(self):
        expected_spans = {
            'links': (138.0, 99.0),
            'anchor': (84.0, 60.0),
            'pins': (61.6, 23.6),
            'collets': (38.0, 16.0),
        }
        for key, mesh in self.meshes.items():
            with self.subTest(mesh=key):
                xs = []
                ys = []
                for triangle in mesh['triangles']:
                    for vertex in triangle['vertices']:
                        xs.append(vertex[0])
                        ys.append(vertex[1])
                span = (max(xs) - min(xs), max(ys) - min(ys))
                self.assertLessEqual(span[0], 180.0)
                self.assertLessEqual(span[1], 180.0)
                self.assertAlmostEqual(expected_spans[key][0], span[0], delta=1e-4)
                self.assertAlmostEqual(expected_spans[key][1], span[1], delta=1e-4)
                metadata = self.dimensions['stl_files'][self.files[key].name]
                self.assertAlmostEqual(span[0], metadata['span_xy_mm'][0], delta=1e-4)
                self.assertAlmostEqual(span[1], metadata['span_xy_mm'][1], delta=1e-4)

    def test_generator_is_deterministic_byte_for_byte(self):
        watched = [path for path in self.files.values()] + [CAD / 'dimensions.json']
        before = {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in watched}
        with tempfile.TemporaryDirectory(prefix='pantograph-generator-') as temporary:
            temporary_cad = Path(temporary)
            shutil.copy2(CAD / 'generate_pantograph.py', temporary_cad / 'generate_pantograph.py')
            subprocess.check_output(
                [sys.executable, str(temporary_cad / 'generate_pantograph.py')],
                cwd=str(temporary_cad), stderr=subprocess.STDOUT,
            )
            after = {
                path.name: hashlib.sha256((temporary_cad / path.name).read_bytes()).hexdigest()
                for path in watched
            }
        self.assertEqual(before, after)

    def test_pin_fit_clearance_and_inscribed_bore_compensation(self):
        fit = self.dimensions['pin_fit']
        self.assertEqual(6.0, fit['pin_nominal_diameter_mm'])
        self.assertEqual(0.30, fit['specified_diametral_clearance_mm'])
        self.assertGreaterEqual(fit['specified_diametral_clearance_mm'], 0.30)
        self.assertEqual(6.30, fit['ideal_bore_diameter_mm'])
        self.assertEqual(48, fit['bore_segments'])
        self.assertAlmostEqual(
            fit['ideal_bore_radius_mm'],
            fit['bore_polygon_circumradius_mm'] * math.cos(math.pi / fit['bore_segments']),
            delta=1e-11,
        )
        self.assertAlmostEqual(fit['ideal_bore_radius_mm'], fit['bore_polygon_apothem_mm'], delta=1e-12)

    def bore_apothems(self, center):
        mesh = self.meshes['anchor']
        by_angle = {}
        for triangle in mesh['triangles']:
            for vertex in triangle['vertices']:
                dx = vertex[0] - center[0]
                dy = vertex[1] - center[1]
                radius = math.hypot(dx, dy)
                if 3.05 < radius < 3.26:
                    angle = math.atan2(dy, dx) % TAU
                    by_angle[round(angle, 8)] = (vertex[0], vertex[1])
        if len(by_angle) != 48:
            raise AssertionError('expected 48 bore vertices, found %d' % len(by_angle))
        ordered = [by_angle[key] for key in sorted(by_angle)]
        values = []
        for index, point in enumerate(ordered):
            following = ordered[(index + 1) % len(ordered)]
            values.append(chord_distance_to_point(center, point, following))
        return values

    def test_anchor_bore_geometry_matches_compensated_ideal_circle(self):
        center = self.dimensions['anchor_foot']['anchor_bore_center_xy_mm']
        apothems = self.bore_apothems(center)
        self.assertEqual(48, len(apothems))
        self.assertAlmostEqual(3.15, min(apothems), delta=4.0e-4)
        self.assertAlmostEqual(3.15, max(apothems), delta=4.0e-4)

    def test_link_layouts_indexed_holes_and_wall_budgets(self):
        layout = self.dimensions['link_layout']
        self.assertEqual(4, len(layout))
        expected_spans = {
            'long_link_1_O_to_C': 120.0,
            'long_link_2_C_to_Q': 120.0,
            'adjustable_link_4_B_to_P': 90.0,
            'short_link_3_A_to_P': 30.0,
        }
        for item in layout:
            with self.subTest(part=item['part']):
                self.assertEqual(expected_spans[item['part']], item['end_center_span_mm'])
                holes = item['indexed_hole_centers_world_xy_mm']
                spacing = [holes[index + 1][0] - holes[index][0] for index in range(len(holes) - 1)]
                self.assertTrue(all(abs(step - 30.0) < 1e-12 for step in spacing))
                self.assertGreaterEqual(item['radial_edge_wall_mm'], 2.4)
                self.assertGreaterEqual(item['adjacent_hole_ligament_mm'], 2.4)
        self.assertAlmostEqual(5.85, self.dimensions['link_geometry']['radial_edge_wall_mm'], delta=1e-12)

    def test_ratio_index_pips_are_fused_and_dimensioned(self):
        geometry = self.dimensions['indexed_link_geometry']
        for kind in ('long_indexed', 'adjustable_indexed'):
            with self.subTest(kind=kind):
                pips = geometry[kind]['ratio_index_pips']
                self.assertEqual(9, len(pips))
                for ratio in (2, 3, 4):
                    selected = [pip for pip in pips if pip['ratio'] == ratio]
                    self.assertEqual(ratio, len(selected))
                    target = selected[0]['target_hole_x_mm']
                    self.assertTrue(all(pip['target_hole_x_mm'] == target for pip in selected))
                    ordered = sorted(pip['center_xy_mm'][0] for pip in selected)
                    expected = sorted(target - 6.0 - 5.0 * index for index in range(ratio))
                    self.assertEqual(expected, ordered)
                    for pip in selected:
                        self.assertEqual(0.8, pip['radius_mm'])
                        self.assertEqual(0.7, pip['depth_mm'])
        self.assertEqual([], geometry['short_tracer']['ratio_index_pips'])
        z_bounds = self.dimensions['stl_files']['pantograph_links.stl']['bounds_mm']['z_mm']
        self.assertEqual([0.0, 4.0], z_bounds)

    def test_anchor_foot_dimensions_and_wall(self):
        anchor = self.dimensions['anchor_foot']
        self.assertEqual(84.0, anchor['width_mm'])
        self.assertEqual(60.0, anchor['height_mm'])
        self.assertEqual(5.0, anchor['thickness_mm'])
        self.assertGreaterEqual(anchor['edge_wall_at_anchor_bore_mm'], 2.4)
        self.assertEqual([42.0, 30.0], anchor['anchor_bore_center_xy_mm'])

    def test_pin_layout_counts_lengths_slots_and_finger_walls(self):
        pins = self.dimensions['pin_layout']
        self.assertEqual(6, len(pins))
        self.assertEqual(1, sum(1 for item in pins if item['kind'] == 'anchor'))
        self.assertEqual(5, sum(1 for item in pins if item['kind'] == 'joint'))
        for item in pins:
            with self.subTest(part=item['part']):
                self.assertEqual(4, item['slot_count'])
                self.assertEqual(20.0, item['slot_width_deg'])
                self.assertEqual(70.0, item['finger_width_deg'])
                self.assertEqual(6.0, item['shank_diameter_mm'])
                self.assertGreaterEqual(item['flange_thickness_mm'], 2.4)
                self.assertGreaterEqual(item['minimum_finger_wall_mm'], 2.4)
                self.assertGreater(item['snap_ridge_max_diameter_mm'], item['shank_diameter_mm'])
        anchor = [item for item in pins if item['kind'] == 'anchor'][0]
        joint = [item for item in pins if item['kind'] == 'joint'][0]
        self.assertGreater(anchor['shaft_top_z_mm'], joint['shaft_top_z_mm'])

    def test_seated_snap_pins_do_not_protrude_into_foot_or_table(self):
        audit = self.dimensions['pin_seating_audit']
        self.assertTrue(audit['zero_tip_collision_verified'])
        expected_lengths = {'joint': 7.75, 'anchor': 8.75}
        expected_stacks = {'joint': 8.0, 'anchor': 9.0}
        for item in self.dimensions['pin_layout']:
            center = item['center_xy_mm']
            vertices = []
            for triangle in self.meshes['pins']['triangles']:
                for point in triangle['vertices']:
                    if math.hypot(point[0] - center[0], point[1] - center[1]) < 5.0:
                        vertices.append(point)
            measured_length = max(point[2] for point in vertices) - item['flange_thickness_mm']
            kind = item['kind']
            with self.subTest(part=item['part']):
                self.assertAlmostEqual(expected_lengths[kind], measured_length, delta=3.0e-5)
                self.assertAlmostEqual(expected_stacks[kind] - measured_length, 0.25, delta=3.0e-5)
                self.assertLess(measured_length, expected_stacks[kind])
                row = audit['joints'][kind]
                self.assertAlmostEqual(0.25, row['tip_recess_above_lower_face_mm'], places=12)
                self.assertEqual(0.0, row['tip_protrusion_below_lower_face_mm'])
                self.assertAlmostEqual(0.83, row['snap_ridge_recess_above_lower_face_mm'], places=12)
                self.assertGreater(row['elastic_radial_interference_in_bore_mm'], 0.0)

    def test_pin_mesh_cross_section_matches_nominal_shank_and_clearance(self):
        pin_centers = [item['center_xy_mm'] for item in self.dimensions['pin_layout']]
        section_z = 2.5
        section_points = []
        for triangle in self.meshes['pins']['triangles']:
            crossings = []
            vertices = triangle['vertices']
            for edge_index in range(3):
                a = vertices[edge_index]
                b = vertices[(edge_index + 1) % 3]
                za = a[2] - section_z
                zb = b[2] - section_z
                if za == 0.0:
                    crossings.append(a)
                if za * zb < 0.0:
                    fraction = za / (za - zb)
                    crossings.append((
                        a[0] + (b[0] - a[0]) * fraction,
                        a[1] + (b[1] - a[1]) * fraction,
                        section_z,
                    ))
            if len(crossings) >= 2:
                section_points.extend(crossings[:2])
        radii = []
        for point in section_points:
            center = min(pin_centers, key=lambda item: math.hypot(point[0] - item[0], point[1] - item[1]))
            distance_from_center = math.hypot(point[0] - center[0], point[1] - center[1])
            if distance_from_center < 4.0:
                radii.append(distance_from_center)
        self.assertGreater(len(radii), 100)
        self.assertAlmostEqual(3.0, max(radii), delta=4.0e-4)
        self.assertAlmostEqual(0.15, 3.15 - max(radii), delta=5.0e-4)

    def test_collet_layout_clearances_walls_and_tool_fit(self):
        collets = self.dimensions['collet_layout']
        self.assertEqual(2, len(collets))
        by_name = dict((item['part'], item) for item in collets)
        self.assertIn('pencil_collet_Q', by_name)
        self.assertIn('stylus_collet_P', by_name)
        for item in collets:
            with self.subTest(part=item['part']):
                self.assertGreaterEqual(item['tool_diametral_clearance_mm'], 0.30)
                self.assertGreaterEqual(item['pilot_diametral_clearance_mm'], 0.30)
                self.assertGreaterEqual(item['upper_collet_wall_mm'], 2.4)
                self.assertGreaterEqual(item['minimum_pilot_tip_wall_mm'], 2.4)
        self.assertEqual(7.8, by_name['pencil_collet_Q']['tool_bore_diameter_mm'])
        self.assertEqual(5.3, by_name['stylus_collet_P']['tool_bore_diameter_mm'])
        self.assertEqual(5.0, by_name['pencil_collet_Q']['pilot_length_mm'])
        self.assertEqual(9.0, by_name['stylus_collet_P']['pilot_length_mm'])

    def test_volume_metrics_reported_in_readme_are_generator_metrics(self):
        readme = (ROOT / 'README.md').read_text(encoding='ascii')
        for filename in sorted(self.dimensions['stl_files']):
            meta = self.dimensions['stl_files'][filename]
            self.assertIn(filename, readme)
            self.assertIn('{:,}'.format(meta['bytes']), readme)
            self.assertIn('{:,.3f} mm^3'.format(meta['signed_volume_mm3']), readme)
            self.assertIn('{:.2f} x {:.2f}'.format(meta['span_xy_mm'][0], meta['span_xy_mm'][1]), readme)


# ---------------------------------------------------------------------------
# Browser behavior tests
# ---------------------------------------------------------------------------


class BrowserStudioTests(unittest.TestCase):
    def test_browser_studio_loads_offline_and_self_test_passes(self):
        with local_static_server() as url, headless_chrome() as browser:
            browser.navigate(url)
            browser.wait_until("document.readyState === 'complete' && document.getElementById('status-line').textContent.includes('Offline self-tests passed')", timeout=10)
            audit = browser.evaluate('PantographMath.selfTest()')
            self.assertTrue(audit['pass'])
            self.assertEqual(1224, audit['samples'])
            self.assertLess(audit['maxCrossMm2'], 1e-9)
            self.assertLess(audit['maxRatioError'], 1e-12)
            self.assertGreater(audit['minCollisionMarginMm'], 0.0)
            readout = browser.evaluate("document.getElementById('ratio-readout').textContent")
            self.assertTrue(readout.startswith('2.000000'))
            resources = browser.evaluate("performance.getEntriesByType('resource').map((entry) => entry.name)")
            prefix = 'http' + '://127.0.0.1:'
            for resource in resources:
                self.assertTrue(resource.startswith(prefix), 'non-loopback resource ' + resource)
            assert_clean_browser(self, browser)

    def test_browser_controls_canvas_workspace_and_svg_export_contract(self):
        with local_static_server() as url, headless_chrome() as browser:
            browser.navigate(url)
            browser.wait_until("document.readyState === 'complete' && document.getElementById('status-line').textContent.includes('Offline self-tests passed')", timeout=10)
            browser.evaluate("""(function () {
              const select = document.getElementById('scale-select');
              select.value = '4';
              select.dispatchEvent(new Event('change', {bubbles: true}));
              return true;
            })()""")
            browser.pump_events(0.2)
            hole_map = browser.evaluate("document.getElementById('active-hole-map').textContent")
            self.assertIn('120 mm', hole_map)
            workspace = browser.evaluate("""(function () {
              const names = ['circle', 'square', 'star', 'heart', 'lissajous'];
              return names.map((name) => {
                const points = PantographMath.samplePreset(name, 120);
                const radii = points.map((point) => Math.hypot(point.x, point.y));
                return {name: name, min: Math.min.apply(null, radii), max: Math.max.apply(null, radii)};
              });
            })()""")
            for item in workspace:
                with self.subTest(preset=item['name']):
                    self.assertGreaterEqual(item['min'], 25.5 - 1e-9)
                    self.assertLessEqual(item['max'], 54.0 + 1e-9)
            svg = browser.evaluate("PantographMath.svgTemplate(PantographMath.samplePreset('circle', 24), 3, 'browser test')")
            self.assertIn('<svg', svg)
            self.assertIn('Q = 3 times P', svg)
            self.assertIn('stroke="#2563eb"', svg)
            self.assertIn('stroke="#ea580c"', svg)
            namespace_uri = 'http' + '://www.w3.org/2000/svg'
            self.assertNotIn('http' + '://', svg.replace(namespace_uri, ''))
            browser.evaluate("document.getElementById('export-svg').click(); true")
            browser.pump_events(0.25)
            export_status = browser.evaluate("document.getElementById('status-line').textContent")
            self.assertIn('SVG template exported locally', export_status)
            freehand = browser.evaluate("""(function () {
              const canvas = document.getElementById('pantograph-canvas');
              const rect = canvas.getBoundingClientRect();
              function fire(type, x, y) {
                canvas.dispatchEvent(new PointerEvent(type, {
                  bubbles: true,
                  isPrimary: true,
                  pointerId: 7,
                  clientX: rect.left + x * rect.width / canvas.width,
                  clientY: rect.top + y * rect.height / canvas.height
                }));
              }
              fire('pointerdown', 612, 360);
              fire('pointermove', 620, 354);
              fire('pointermove', 628, 348);
              fire('pointerup', 628, 348);
              return {
                preset: document.getElementById('preset-select').value,
                status: document.getElementById('status-line').textContent,
                countText: document.getElementById('trail-count').textContent
              };
            })()""")
            self.assertEqual('freehand', freehand['preset'])
            self.assertIn('Freehand tracer input active', freehand['status'])
            browser.pump_events(0.2)
            count_text = browser.evaluate("document.getElementById('trail-count').textContent")
            self.assertNotIn('0 recorded', count_text)
            pixel_check = browser.evaluate("""(function () {
              const canvas = document.getElementById('pantograph-canvas');
              const data = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
              let colored = 0;
              for (let index = 0; index < data.length; index += 400) {
                if (data[index + 3] > 0 && (data[index] !== data[index + 1] || data[index + 1] !== data[index + 2])) {
                  colored += 1;
                }
              }
              return {width: canvas.width, height: canvas.height, colored: colored};
            })()""")
            self.assertEqual(1100, pixel_check['width'])
            self.assertEqual(720, pixel_check['height'])
            self.assertGreater(pixel_check['colored'], 100)
            assert_clean_browser(self, browser)


# ---------------------------------------------------------------------------
# Static offline, privacy, documentation, and repository hygiene tests
# ---------------------------------------------------------------------------


def read_text(relative):
    return (ROOT / relative).read_text(encoding='utf-8')


def repo_files():
    ignored_parts = {'.git', '__pycache__'}
    result = []
    for path in ROOT.rglob('*'):
        if not path.is_file():
            continue
        if ignored_parts.intersection(path.parts):
            continue
        if path.name == '.DS_Store':
            continue
        result.append(path)
    return result


def scrub_first_party_social_meta(text):
    social_root = 'https' + '://' + 'aariv.xyz/pantograph-scaling-lab/'
    allowed_urls = {social_root, social_root + 'docs/og-preview.png'}
    social_url_pattern = re.compile('https?' + '://' + r'[^"\']+')
    scrubbed = text.replace('<link rel="canonical" href="' + social_root + '" />', '', 1)
    social_meta = re.findall(r'<meta\s+(?:property="og:|name="twitter:)[^>]*>', text)
    for tag in social_meta:
        urls = social_url_pattern.findall(tag)
        if all(url in allowed_urls for url in urls):
            scrubbed = scrubbed.replace(tag, '', 1)
    return scrubbed


class StaticHygieneTests(unittest.TestCase):
    def test_required_deliverable_files_present(self):
        required = [
            'index.html', 'styles.css', 'src/pantograph-math.js', 'src/app.js',
            'cad/generate_pantograph.py', 'cad/pantograph_reference.scad',
            'cad/pantograph_links.stl', 'cad/pantograph_anchor_foot.stl',
            'cad/pantograph_pivot_pins.stl', 'cad/pantograph_collets.stl',
            'cad/dimensions.json', 'README.md', 'INSTRUCTABLES_WORKSHEET.md',
            'tests/test_suite.py', 'LICENSE', '.gitignore', 'favicon.svg'
        ]
        missing = [name for name in required if not (ROOT / name).is_file()]
        self.assertEqual([], missing, 'missing required deliverables')

    def test_docs_and_source_are_ascii_only(self):
        for path in repo_files():
            if path.suffix == '.stl':
                continue
            try:
                text = path.read_text(encoding='utf-8')
            except UnicodeDecodeError:
                continue
            try:
                text.encode('ascii')
            except UnicodeEncodeError as exc:
                self.fail(str(path.relative_to(ROOT)) + ' contains non-ASCII text: ' + str(exc))

    def test_html_asset_references_are_local_and_exist(self):
        html = read_text('index.html')
        social_root = 'https' + '://' + 'aariv.xyz/pantograph-scaling-lab/'
        canonical_tag = '<link rel="canonical" href="' + social_root + '" />'
        self.assertIn(canonical_tag, html)
        refs = re.findall(r'\b(?:src|href)=["\']([^"\']+)["\']', html)
        self.assertGreaterEqual(len(refs), 4)
        bad = []
        for ref in refs:
            if ref.startswith('#') or ref == social_root:
                continue
            if not ref.startswith('./'):
                bad.append(ref)
                continue
            self.assertTrue((ROOT / ref[2:]).is_file(), 'missing referenced asset ' + ref)
        self.assertEqual([], bad, 'non-local HTML references')

    def test_titles_stand_without_eyebrow_or_tagline_helper_text(self):
        html = read_text('index.html')
        self.assertNotIn('class="eyebrow"', html)
        self.assertNotIn('class="tagline"', html)
        self.assertNotIn('<p class="eyebrow"', html)

    def test_content_security_policy_blocks_network_embedding(self):
        html = read_text('index.html')
        self.assertIn('Content-Security-Policy', html)
        for token in ("connect-src 'none'", "object-src 'none'", "base-uri 'none'", "form-action 'none'", "script-src 'self'", "style-src 'self'"):
            self.assertIn(token, html)

    def test_social_preview_metadata_and_png(self):
        html = read_text('index.html')
        social_root = 'https' + '://' + 'aariv.xyz/pantograph-scaling-lab/'
        expected_tags = [
            '<meta property="og:title" content="PantographLab">',
            '<meta property="og:description" content="An offline affine-scaling drawing studio and printable pantograph CAD kit.">',
            '<meta property="og:url" content="' + social_root + '">',
            '<meta property="og:image" content="' + social_root + 'docs/og-preview.png">',
            '<meta name="twitter:card" content="summary_large_image">',
            '<meta name="twitter:image" content="' + social_root + 'docs/og-preview.png">',
        ]
        for tag in expected_tags:
            self.assertIn(tag, html)
        data = (ROOT / 'docs' / 'og-preview.png').read_bytes()
        self.assertTrue(data.startswith(b'\x89PNG\r\n\x1a\n'))
        self.assertEqual(data[12:16], b'IHDR')
        width, height = struct.unpack('>II', data[16:24])
        self.assertEqual((1200, 630), (width, height))
        self.assertEqual(8, data[24])
        self.assertEqual(2, data[25])

    def test_scripts_are_local_deferred_plain_and_network_free(self):
        html = read_text('index.html')
        math_pos = html.index('<script src="./src/pantograph-math.js" defer>')
        app_pos = html.index('<script src="./src/app.js" defer>')
        self.assertLess(math_pos, app_pos)
        self.assertNotIn('type="module"', html)
        for relative in ('src/pantograph-math.js', 'src/app.js'):
            text = read_text(relative)
            self.assertNotIn('import ', text)
            self.assertNotIn('require(', text)
            self.assertNotIn('fetch(', text)
            self.assertNotIn('XMLHttpRequest', text)
            self.assertNotIn('navigator.sendBeacon', text)
            self.assertNotIn('WebSocket', text)

    def test_every_dom_id_requested_by_app_exists(self):
        html = read_text('index.html')
        app = read_text('src/app.js')
        requested = sorted(set(re.findall(r"byId\('([^']+)'\)", app)))
        self.assertGreaterEqual(len(requested), 18)
        missing = [element_id for element_id in requested if 'id="' + element_id + '"' not in html]
        self.assertEqual([], missing, 'missing DOM ids')

    def test_math_engine_exposes_required_geometry_and_export_functions(self):
        text = read_text('src/pantograph-math.js')
        for token in (
            'forwardPose', 'poseFromTracer', 'analyzePose', 'collisionMarginMm',
            'clampTracerToWorkspace', 'samplePreset', 'scalePoints', 'svgTemplate', 'selfTest'
        ):
            self.assertIn(token, text)
        html = read_text('index.html')
        self.assertIn('Q = kP', html)
        self.assertIn('OQ / OP = k', html)
        self.assertIn('homothety', html.lower())

    def test_no_external_urls_or_cdn_references(self):
        external_pattern = re.compile('https?' + '://')
        namespace_uri = 'http' + '://www.w3.org/2000/svg'
        cdn_needles = [('c'+'dn'+'.'), ('un'+'pkg'), ('js'+'delivr'), ('cloud'+'flare')]
        hits = []
        for path in repo_files():
            try:
                text = path.read_text(encoding='utf-8')
            except (UnicodeDecodeError, UnicodeError):
                continue
            scrubbed = text.replace(namespace_uri, '')
            if str(path.relative_to(ROOT)) == 'index.html':
                scrubbed = scrub_first_party_social_meta(scrubbed)
            if external_pattern.search(scrubbed):
                hits.append(str(path.relative_to(ROOT)) + ':url')
            lowered = scrubbed.lower()
            for needle in cdn_needles:
                if needle in lowered:
                    hits.append(str(path.relative_to(ROOT)) + ':cdn')
        self.assertEqual([], hits, 'external URL or CDN references found')

    def test_no_personal_paths_emails_or_secret_material(self):
        personal_markers = [('/' + 'Users' + '/'), ('/' + 'home' + '/'), ('C:' + '\\' + 'Users' + '\\')]
        email_pattern = re.compile(r'\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b')
        private_key = '-----BEGIN ' + 'PRIVATE KEY-----'
        hits = []
        for path in repo_files():
            try:
                text = path.read_text(encoding='utf-8')
            except (UnicodeDecodeError, UnicodeError):
                continue
            relative = str(path.relative_to(ROOT))
            if any(marker in text for marker in personal_markers):
                hits.append(relative + ':personal-path')
            if email_pattern.search(text):
                hits.append(relative + ':email')
            if private_key in text or ('AK'+'IA') in text or ('gh'+'p_') in text:
                hits.append(relative + ':secret-like')
        self.assertEqual([], hits, 'personal paths, emails, or secret-like material found')

    def test_no_runtime_package_dependencies_or_node_artifacts(self):
        self.assertFalse((ROOT / 'package.json').exists(), 'package.json should not be required')
        self.assertFalse((ROOT / 'node_modules').exists(), 'node_modules should not exist')
        self.assertFalse((ROOT / 'requirements.txt').exists(), 'Python dependencies should not be required')
        self.assertFalse((ROOT / 'pyproject.toml').exists(), 'Python packaging should not be required')

    def test_readme_documents_exact_math_offline_operation_and_scope(self):
        readme = read_text('README.md')
        for phrase in (
            'offline-first', 'P = a u + b v', 'Q = k (a u + b v) = kP',
            'OQ / OP = k', 'python3 cad/generate_pantograph.py',
            'python3 -m unittest',
            'nothing in this repository registers, submits, deploys, or transmits an entry',
            'not load-rated machine components', 'CAD-render-only'
        ):
            self.assertIn(phrase, readme)

    def test_documentation_contains_zero_fabricated_physical_print_claims(self):
        combined = (read_text('README.md') + '\n' + read_text('INSTRUCTABLES_WORKSHEET.md')).lower()
        forbidden = [
            'i printed', 'we printed', 'tested on my printer', 'photo shows the printed',
            'as shown in my print', 'proven on my printer', 'successfully printed',
            'physical prototype worked', 'print photos below'
        ]
        for phrase in forbidden:
            self.assertNotIn(phrase, combined)
        self.assertIn('zero physical build claims', combined)
        self.assertIn('cad-render-only', combined)

    def test_instructables_worksheet_is_honest_prompt_based_and_pii_free(self):
        text = read_text('INSTRUCTABLES_WORKSHEET.md')
        self.assertIn('student-authored planning worksheet', text)
        self.assertIn('Student prompt bullets:', text)
        self.assertIn('parent-consent requirements checked', text)
        self.assertIn('Every blank completed in the student', text)
        self.assertIn('CAD RENDER OR SCREEN CAPTURE 1', text)
        self.assertIn('OPTIONAL REAL PHOTO ONLY IF ACTUALLY TAKEN', text)
        self.assertNotRegex(text, r'!\[[^\]]*\]\([^)]+\)', 'worksheet contains an embedded image claim')
        self.assertNotIn('stock photo here', text.lower())
        self.assertNotIn('generated image here', text.lower())

    def test_openscad_reference_is_parametric_local_and_bed_aware(self):
        text = read_text('cad/pantograph_reference.scad')
        for token in (
            'unit_mm = 30', 'pin_clearance_d = 0.30', 'bore_d = pin_nominal_d + pin_clearance_d',
            'module indexed_link', 'pip_targets', 'module anchor_foot', 'module slotted_pin',
            'module pencil_collet', 'module stylus_collet', 'rotate_extrude',
            'part = "links"', 'bed_x = 180', 'bed_y = 180'
        ):
            self.assertIn(token, text)
        self.assertNotIn('include <', text)
        self.assertNotIn('use <', text)
        self.assertNotIn('import(', text)

    def test_python_generator_is_stdlib_only_and_has_no_local_paths(self):
        text = read_text('cad/generate_pantograph.py')
        parsed = ast.parse(text)
        imports = []
        for node in ast.walk(parsed):
            if isinstance(node, ast.Import):
                imports.extend(alias.name for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imports.append(node.module)
        self.assertEqual(['json', 'math', 'pathlib', 'struct'], sorted(imports))
        self.assertNotIn('subprocess', text)
        self.assertNotIn('socket', text)

    def test_license_is_mit_and_neutral(self):
        text = read_text('LICENSE')
        self.assertIn('MIT License', text)
        self.assertIn('PantographLab contributors', text)
        self.assertIn('THE SOFTWARE IS PROVIDED "AS IS"', text)

    def test_git_author_metadata_is_neutral_not_local_when_repo_exists(self):
        git_dir = ROOT / '.git'
        if not git_dir.is_dir():
            self.skipTest('git repository has not been initialized yet')
        output = subprocess.check_output(
            ['git', '-C', str(ROOT), 'log', '-1', '--format=%an <%ae>%n%cn <%ce>'],
            text=True,
        )
        self.assertNotIn('.local', output)
        self.assertNotRegex(output, r'[A-Za-z0-9._%+-]+@(?:gmail|outlook|hotmail|icloud)\.com')
        expected_domain = 'users' + '.noreply.github' + '.com'
        self.assertIn(expected_domain, output)


if __name__ == '__main__':
    unittest.main()
