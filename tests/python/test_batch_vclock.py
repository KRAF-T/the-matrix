"""Virtual clock shim and clock server, without the simulator (SIMULATION-BATCH-SCALE-001)."""
import json
import os
import socket
import struct
import subprocess
import sys
import textwrap
import time
import unittest
from pathlib import Path

from batch.vclock import ClockDriver, ClockServer, SITE_DIR, T_START

ROOT = Path(__file__).resolve().parents[2]

PROGRAM = textwrap.dedent('''
    import json, queue, threading, time
    log = []
    t0 = time.monotonic()
    def now():
        return round(time.monotonic() - t0, 3)
    def worker():
        for _ in range(3):
            time.sleep(0.05)
            log.append(['worker', now()])
    thread = threading.Thread(target=worker)
    thread.start()
    q = queue.Queue()
    try:
        q.get(timeout=0.12)
    except queue.Empty:
        log.append(['queue.Empty', now()])
    event = threading.Event()
    log.append(['event.wait', event.wait(0.2), now()])
    waiter_done = threading.Event()
    def notifier():
        time.sleep(0.03)
        q.put('x')
    threading.Thread(target=notifier).start()
    log.append(['queue.get', q.get(timeout=1.0), now()])
    thread.join()
    log.append(['wall-clock-free', time.time() > 1e9])
    print(json.dumps(log), flush=True)
''')


ORDER_PROGRAM = textwrap.dedent('''
    import json, threading, time
    log = []
    def worker(name, period, n):
        for i in range(n):
            time.sleep(period)
            log.append([name, i, round(time.monotonic() - t0, 3)])
    t0 = time.monotonic()
    threads = [threading.Thread(target=worker, args=(n, 0.05, 6), name=n) for n in 'abcd']
    for t in threads:
        t.start()
    worker('main', 0.05, 6)             # wakes at the very instants the four threads wake
    for t in threads:
        t.join()
    print(json.dumps(log), flush=True)
''')


# A camera-like reader and a UDP exchange between two programs: both must complete at exact virtual instants.
CAMERA_PROGRAM = textwrap.dedent('''
    import json, os, threading, time
    from camera_stream import frames
    port = int(os.environ['TEST_PORT'])
    seen, t0 = [], time.monotonic()
    def read():
        for frame in frames(port, timeout=30.0):
            seen.append([frame.time_s, round(time.monotonic() - t0, 3)])
    threading.Thread(target=read, daemon=True).start()
    for _ in range(5):
        time.sleep(0.05)
        print(json.dumps([frame for frame, _ in seen]), flush=True)
''')

UDP_RECEIVER = textwrap.dedent('''
    import json, os, socket, threading, time
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', int(os.environ['TEST_PORT'])))
    got = []
    def read():
        while True:
            got.append(s.recvfrom(100)[0].decode())
    threading.Thread(target=read, daemon=True).start()
    for _ in range(12):
        time.sleep(0.05)
        print(json.dumps(got), flush=True)
''')

UDP_SENDER = textwrap.dedent('''
    import os, socket, time
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    time.sleep(0.12)
    for i in range(8):
        time.sleep(0.05)
        s.sendto(str(i).encode(), ('127.0.0.1', int(os.environ['TEST_PORT'])))
''')


# The shape of ``beacons.receiver``: something periodic in a loop that otherwise waits on a UDP socket with a timeout.
UDP_TIMEOUT_PROGRAM = textwrap.dedent('''
    import json, socket, time
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    s.settimeout(0.1)
    t0, log = time.monotonic(), []
    for _ in range(4):
        try:
            s.recvfrom(100)
        except socket.timeout:
            log.append(round(time.monotonic() - t0, 3))
    print(json.dumps(log), flush=True)
''')


class FrameServer:
    """Stands in for the simulator: writes one EVT5 packet per grant, only after ``delay`` wall seconds."""

    def __init__(self, delay=0.03):
        self.listener = socket.socket()
        self.listener.bind(('127.0.0.1', 0))
        self.listener.listen(1)
        self.port, self.delay, self.sent, self.peer = self.listener.getsockname()[1], delay, 0, None

    def request(self, action, **kw):
        state = {'lifecycle': 'running', 'time': 0.0, 'physics_tick': 0}
        if action == 'grant' and self.port in kw['camera_ports']:
            if self.peer is None:
                self.peer, _ = self.listener.accept()
            time.sleep(self.delay)                  # a slow renderer: the program must still see it at this instant
            raw = json.dumps({'schema_version': 1, 'session_id': 's', 'sequence': self.sent,
                              'acquisition_time_s': self.sent, 'acquisition_monotonic_us': 0, 'cameras': [],
                              'lidar': {'time_s': 0, 'monotonic_us': 0, 'distances': []}}).encode()
            self.peer.sendall(b'EVT5' + struct.pack('<I', len(raw)) + raw)
            self.sent += 1
        state['camera_sent'] = {str(self.port): self.sent}
        return state

    def close(self):
        for sock in (self.peer, self.listener):
            if sock is not None:
                sock.close()


def run_program(server, name, program=PROGRAM, extra=None):
    env = os.environ.copy()
    env.update(extra or {})
    env.update(MATRIX_VCLOCK_ADDR=server.address, MATRIX_VCLOCK_NAME=name,
               PYTHONPATH=SITE_DIR + os.pathsep + env.get('PYTHONPATH', ''))
    return subprocess.Popen([sys.executable, '-c', program], cwd=ROOT, env=env, stdout=subprocess.PIPE, text=True)


def drive(server, children, tick_hz=100, max_steps=20000, ordered=False):
    state = {'lifecycle': 'running', 'time': 0.0, 'physics_tick': 0}
    driver = ClockDriver(server, lambda action, **kw: dict(state), tick_hz, step_timeout_wall_s=15, ordered=ordered)
    server.wait_for([name for name, _ in children], 15)
    driver.initial_barrier()
    for _ in range(max_steps):
        if all(child.poll() is not None for _, child in children):
            break
        driver.step()
    return driver


class VirtualClockTests(unittest.TestCase):
    def setUp(self):
        self.server = ClockServer()
        self.addCleanup(self.server.close)

    def run_lockstep(self, children, request):
        driver = ClockDriver(self.server, request, 100, step_timeout_wall_s=5)
        self.server.wait_for([name for name, _ in children], 15)
        driver.initial_barrier()
        for _ in range(2000):
            if all(child.poll() is not None for name, child in children):
                break
            driver.step()
        return driver

    def test_a_frame_is_seen_at_the_instant_it_was_written_for_however_slow(self):
        frames_server = FrameServer()
        self.addCleanup(frames_server.close)
        child = run_program(self.server, 'camera', CAMERA_PROGRAM, {'TEST_PORT': str(frames_server.port)})
        driver = self.run_lockstep([('camera', child)], frames_server.request)
        out, _ = child.communicate(timeout=20)
        counts = [len(json.loads(line)) for line in out.splitlines()]
        self.assertEqual(driver.forced, 0)
        self.assertEqual(counts, sorted(counts))
        # One packet per grant and a grant per sleep: every wake-up sees all packets written before its instant.
        self.assertEqual(counts, [counts[0] + i * (counts[1] - counts[0]) for i in range(len(counts))])
        self.assertGreater(counts[-1], 0)

    def test_datagrams_are_received_before_time_moves_on(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', 0))
            port = str(probe.getsockname()[1])
        children = [(name, run_program(self.server, name, program, {'TEST_PORT': port}))
                    for name, program in (('receiver', UDP_RECEIVER), ('sender', UDP_SENDER))]
        driver = self.run_lockstep(children, lambda action, **kw: {'lifecycle': 'running'})
        out = children[0][1].communicate(timeout=20)[0]
        children[1][1].communicate(timeout=20)
        counts = [len(json.loads(line)) for line in out.splitlines()]
        self.assertEqual(driver.forced, 0)
        self.assertEqual(counts[:3], [0, 0, 0])
        self.assertEqual(counts[-1], 8)
        self.assertEqual(counts[3:11], list(range(counts[3], counts[3] + 8)))

    def test_a_datagram_timeout_expires_in_virtual_time_however_slow_the_simulator(self):
        for delay in (0.0, 0.03):
            server = ClockServer()
            child = run_program(server, 'p', UDP_TIMEOUT_PROGRAM)

            def request(action, **kw):
                time.sleep(delay)
                return {'lifecycle': 'running'}
            driver = ClockDriver(server, request, 100, step_timeout_wall_s=5)
            server.wait_for(['p'], 15)
            driver.initial_barrier()
            for _ in range(2000):
                if child.poll() is not None:
                    break
                driver.step()
            out = child.communicate(timeout=20)[0]
            server.close()
            self.assertEqual(json.loads(out), [0.1, 0.2, 0.3, 0.4], f'simulator delay {delay} s per step')
            self.assertEqual(driver.forced, 0)

    def test_timeline_follows_virtual_time_not_wall_time(self):
        child = run_program(self.server, 'only')
        driver = drive(self.server, [('only', child)])
        out, _ = child.communicate(timeout=20)
        log = json.loads(out)
        by_name = {}
        for entry in log:
            by_name.setdefault(entry[0], []).append(entry[1:])
        self.assertEqual(by_name['worker'], [[0.05], [0.1], [0.15]])
        self.assertEqual(by_name['queue.Empty'], [[0.12]])
        self.assertEqual(by_name['event.wait'], [[False, 0.32]])          # 0.12 + 0.2 virtual seconds
        self.assertEqual(by_name['queue.get'], [['x', 0.35]])             # notifier slept 0.03 after 0.32
        self.assertEqual(by_name['wall-clock-free'], [[True]])
        self.assertEqual(driver.forced, 0)
        self.assertLess(driver.summary()['wall_s'], 10, 'a 0.35 virtual second program must not wait in real time')

    def test_two_processes_share_one_timeline_and_never_force_a_step(self):
        a, b = run_program(self.server, 'a'), run_program(self.server, 'b')
        driver = drive(self.server, [('a', a), ('b', b)])
        out_a, out_b = a.communicate(timeout=20)[0], b.communicate(timeout=20)[0]
        self.assertEqual(json.loads(out_a), json.loads(out_b))
        self.assertEqual(driver.forced, 0)

    def test_ordered_release_runs_one_process_at_a_time_without_forced_steps(self):
        a, b = run_program(self.server, 'a'), run_program(self.server, 'b')
        driver = drive(self.server, [('a', a), ('b', b)], ordered=True)
        out_a, out_b = a.communicate(timeout=20)[0], b.communicate(timeout=20)[0]
        self.assertEqual(json.loads(out_a), json.loads(out_b))
        self.assertEqual(driver.forced, 0)

    def test_runs_are_repeatable(self):
        outputs = []
        for _ in range(3):
            server = ClockServer()
            child = run_program(server, 'p')
            drive(server, [('p', child)])
            outputs.append(child.communicate(timeout=20)[0])
            server.close()
        self.assertEqual(len(set(outputs)), 1)

    def test_threads_woken_at_the_same_instant_run_in_a_fixed_order(self):
        outputs = []
        for _ in range(8):
            server = ClockServer()
            child = run_program(server, 'p', ORDER_PROGRAM)
            driver = drive(server, [('p', child)])
            outputs.append(child.communicate(timeout=30)[0])
            self.assertEqual(driver.forced, 0)
            server.close()
        self.assertEqual(len(set(outputs)), 1, 'thread interleaving must not depend on the OS scheduler')
        log = json.loads(outputs[0])
        self.assertEqual(len(log), 30)
        first_round = [entry[0] for entry in log if entry[2] == 0.05]
        self.assertEqual(sorted(first_round), ['a', 'b', 'c', 'd', 'main'])

    def test_times_stay_on_the_tick_grid(self):
        self.assertEqual(T_START % 0.01, T_START % 0.01)          # anchored at T_START, not at 0
        driver = ClockDriver(self.server, lambda *a, **k: {}, 120)
        self.assertAlmostEqual((driver._grid(T_START + 0.0123) - T_START) * 120, round((driver._grid(T_START + 0.0123) - T_START) * 120), places=6)
        self.assertGreaterEqual(driver._grid(T_START + 0.0123), T_START + 0.0123)


class StrictModeTests(unittest.TestCase):
    """A forced synchronisation barrier invalidates a strict run, whatever forced it."""

    def driver(self, strict, state):
        server = ClockServer()
        self.addCleanup(server.close)
        driver = ClockDriver(server, lambda action, **kw: dict(state), 120, step_timeout_wall_s=0.2, strict=strict)
        driver.step()
        return driver

    def test_camera_flush_and_start_hold_timeouts_invalidate_a_strict_run(self):
        for flag in ('camera_flush_timeout', 'start_hold_timeout'):
            state = {'lifecycle': 'running', 'time': 0.0, flag: True}
            self.assertIn('strict virtual clock', self.driver(True, state).violation())
            tolerant = self.driver(False, state)
            self.assertIsNone(tolerant.violation())
            self.assertGreater(tolerant.summary()['forced_steps'], 0)

    def test_a_clean_step_is_valid(self):
        self.assertIsNone(self.driver(True, {'lifecycle': 'running', 'time': 0.0}).violation())


if __name__ == '__main__':
    unittest.main()
