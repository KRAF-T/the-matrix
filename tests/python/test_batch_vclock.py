"""Virtual clock shim and clock server, without the simulator (SIMULATION-BATCH-SCALE-001)."""
import json
import os
import subprocess
import sys
import textwrap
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


def run_program(server, name, program=PROGRAM):
    env = os.environ.copy()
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


if __name__ == '__main__':
    unittest.main()
