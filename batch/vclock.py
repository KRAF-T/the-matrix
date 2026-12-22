"""Virtual clock: lockstep between the simulator and the Python match programs.

The master time ``T`` (virtual seconds, on the physics-tick grid) lives here. A step is:

    1. grant the simulator up to ``T_next`` (Godot ``--virtual-clock`` replies once it has reached it);
    2. broadcast ``T_next`` to every shimmed process (``batch/vclock_site/sitecustomize.py``);
    3. wait until every process reports it is quiescent again (all its threads asleep on virtual time), with the
       instant of its next wake-up;
    4. ``T_next`` of the following step is the earliest of those wake-ups, rounded up to the tick grid
       (at least one tick, at most ``max_step_s``).

Nothing here looks at the wall clock to decide *what happens*; the wall clock only bounds how long the launcher is
willing to wait for a process (``step_timeout_wall_s``). A step that hits that bound is counted in ``forced_steps``:
a run with ``forced_steps == 0`` had every decision ordered by the virtual clock alone. ``settle_wall_s`` is the one
heuristic: pushed data (camera frames over a TCP stream) can still be in flight when a process reports quiescence.

The simulator keeps modelling latencies in simulated time (sensor latency, command latency, radio): they are
unaffected by this module.
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
from pathlib import Path

SITE_DIR = str(Path(__file__).resolve().parent / 'vclock_site')
T_START = 1000.0       # virtual time at launch (positive and far from 0, so ``monotonic() > 0`` assumptions hold)


class _Client:
    def __init__(self, name, sock, pid):
        self.name, self.sock, self.pid = name, sock, pid
        self.quiescent = False
        self.epoch = -1
        self.wake = None
        self.alive = True
        self.changed_at = time.monotonic()
        self.channels, self.tx, self.rx = [], {}, {}      # camera ports read; UDP datagrams sent / received


class ClockServer:
    """Accepts shimmed processes and runs the barrier. Thread-safe; one instance per match."""

    def __init__(self, host='127.0.0.1'):
        self.listener = socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind((host, 0))
        self.listener.listen(16)
        self.port = self.listener.getsockname()[1]
        self.T = T_START
        self.epoch = 0
        self.clients: dict[str, _Client] = {}
        self.cv = threading.Condition()
        self.version = 0
        self.closed = False
        self.late: list[dict] = []
        self.unreceived: dict[str, int] = {}    # UDP port -> datagrams that will never arrive (sent before bind, lost)
        threading.Thread(target=self._accept, daemon=True, name='vclock-accept').start()

    @property
    def address(self):
        return f'127.0.0.1:{self.port}'

    # -- connections ----------------------------------------------------------------------------
    def _accept(self):
        while not self.closed:
            try:
                sock, _ = self.listener.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(sock,), daemon=True, name='vclock-client').start()

    def _serve(self, sock):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        stream = sock.makefile('rb')
        client = None
        try:
            hello = json.loads(stream.readline())
            if hello.get('op') != 'hello':
                return
            name = str(hello.get('name', 'unnamed'))
            with self.cv:
                base, n = name, 1
                while name in self.clients and self.clients[name].alive:
                    n += 1
                    name = f'{base}#{n}'
                client = _Client(name, sock, hello.get('pid'))
                client.epoch = self.epoch
                self.clients[name] = client
                sock.sendall((json.dumps({'ok': True, 't': self.T, 'epoch': self.epoch}) + '\n').encode())
                self._touch()
            for line in stream:
                message = json.loads(line)
                with self.cv:
                    if message.get('op') == 'q':
                        # Datagram counts are facts whatever the epoch; only quiescence is per epoch.
                        client.channels = message.get('channels', [])
                        client.tx, client.rx = message.get('tx', {}), message.get('rx', {})
                        if message['epoch'] == self.epoch:
                            client.quiescent, client.epoch, client.wake = True, self.epoch, message.get('wake')
                    elif message.get('op') == 'a':
                        client.quiescent = False
                    self._touch(client)
        except (OSError, ValueError):
            pass
        finally:
            with self.cv:
                if client is not None:
                    client.alive = False
                self._touch()
            try:
                sock.close()
            except OSError:
                pass

    def _touch(self, client=None):
        self.version += 1
        if client is not None:
            client.changed_at = time.monotonic()
        self.cv.notify_all()

    def wait_for(self, names, timeout):
        """Block until every named process has connected (its interpreter has started)."""
        deadline = time.monotonic() + timeout
        with self.cv:
            while not all(n in self.clients and self.clients[n].alive for n in names):
                left = deadline - time.monotonic()
                if left <= 0:
                    missing = [n for n in names if n not in self.clients or not self.clients[n].alive]
                    raise TimeoutError('virtual clock: processes did not connect: ' + ', '.join(missing))
                self.cv.wait(min(left, 0.05))

    # -- barrier --------------------------------------------------------------------------------
    def live(self):
        return [c for c in self.clients.values() if c.alive]

    def camera_ports(self):
        """Camera ports some program is reading: the simulator must have written them before a step is granted."""
        with self.cv:
            return sorted({port for c in self.live() for port in c.channels})

    def _missing_datagrams(self):
        """UDP port -> datagrams sent by the programs and not yet read by its receiver."""
        sent = {}
        for c in self.clients.values():
            for port, n in c.tx.items():
                sent[port] = sent.get(port, 0) + n
        missing = {}
        for c in self.live():
            for port, n in c.rx.items():
                if port not in self.unreceived:       # first sight of this receiver: it was not bound before
                    self.unreceived[port] = max(0, sent.get(port, 0) - n)
                left = sent.get(port, 0) - n - self.unreceived[port]
                if left > 0:
                    missing[port] = left
        return missing

    def broadcast(self, t, expect=None):
        """Move virtual time to ``t``; every live process becomes 'active' until it reports quiescence."""
        with self.cv:
            self.T = t
            self.epoch += 1
            message = (json.dumps({'op': 't', 't': t, 'epoch': self.epoch, 'expect': expect or {}}) + '\n').encode()
            for client in self.live():
                client.quiescent = False
                try:
                    client.sock.sendall(message)
                except OSError:
                    client.alive = False
            self._touch()

    def advance_ordered(self, t, timeout, expect=None):
        """Like ``broadcast`` + ``wait_quiescent``, but the processes run ONE AT A TIME, in name order.

        Two processes woken together would otherwise race to the simulator (which request is served first decides,
        for instance, which of two radio messages is drawn first). Cost: one round trip per process per step.
        """
        with self.cv:
            self.T = t
            self.epoch += 1
            # The emulated radio first, so that what it forwards at this instant is received before the programs run.
            order = sorted(self.live(), key=lambda c: ('netem' not in c.name, c.name))
            for client in order:
                client.quiescent = False
            self._touch()
            epoch = self.epoch
        message = (json.dumps({'op': 't', 't': t, 'epoch': epoch, 'expect': expect or {}}) + '\n').encode()
        for client in order:
            with self.cv:
                if not client.alive:
                    continue
                try:
                    client.sock.sendall(message)
                except OSError:
                    client.alive = False
                    continue
            self.wait_quiescent(timeout, only=[client])
        return self.wait_quiescent(timeout)

    def wait_quiescent(self, timeout, only=None):
        """Wait until all live processes are quiescent for this epoch and every datagram between them has arrived.

        Returns (complete, earliest_wake). ``complete`` is False when ``timeout`` ran out first.
        """
        deadline = time.monotonic() + timeout
        with self.cv:
            while True:
                live = [c for c in self.live() if only is None or c in only]
                if all(c.quiescent and c.epoch == self.epoch for c in live) and not self._missing_datagrams():
                    wakes = [c.wake for c in live if c.wake is not None]
                    return True, (min(wakes) if wakes else None)
                left = deadline - time.monotonic()
                if left <= 0:
                    missing = self._missing_datagrams()
                    for port, n in missing.items():      # reported once; do not stall every following step
                        self.unreceived[port] += n
                    self.late.append({'t': self.T, 'epoch': self.epoch,
                                      'busy': [c.name for c in live if not (c.quiescent and c.epoch == self.epoch)],
                                      'missing_datagrams': missing})
                    wakes = [c.wake for c in live if c.wake is not None and c.quiescent]
                    return False, (min(wakes) if wakes else None)
                self.cv.wait(max(0.0002, min(0.05, left)))

    def close(self):
        self.closed = True
        with self.cv:
            for client in self.clients.values():
                try:
                    client.sock.shutdown(socket.SHUT_RDWR)     # the shim must see the end even with a reader open
                except OSError:
                    pass
                try:
                    client.sock.close()
                except OSError:
                    pass
        try:
            self.listener.close()
        except OSError:
            pass


class ClockDriver:
    """Runs the steps. ``request(action, **kw)`` is the supervisor's RPC to Godot."""

    def __init__(self, server, request, tick_hz, *, max_step_s=0.1, step_timeout_wall_s=20.0,
                 trace_path=None, ordered=False, strict=False):
        if tick_hz <= 0:
            raise ValueError('tick_hz must be positive')
        self.server, self.request = server, request
        self.dt = 1.0 / tick_hz
        self.max_step_s = max(self.dt, float(max_step_s))
        self.timeout = float(step_timeout_wall_s)
        self.ordered = bool(ordered)
        self.strict = bool(strict)
        self.t0 = None                 # virtual time at which the match started (simulated time 0)
        self.next_wake = None
        self.steps = 0
        self.forced = 0
        self.trace = open(trace_path, 'w', encoding='utf-8') if trace_path else None
        self.started_wall = time.monotonic()
        self.wall_grant = 0.0          # wall seconds spent waiting for the simulator to reach each grant
        self.wall_barrier = 0.0        # wall seconds spent waiting for the programs to become quiescent

    def _grid(self, t):
        """Round ``t`` up to the tick grid (anchored at T_START)."""
        n = math.ceil((t - T_START) / self.dt - 1e-9)
        return T_START + n * self.dt

    def initial_barrier(self):
        """After every process connected: let each of them run until its first sleep.

        All at once, never one at a time: a "start" request is only answered when both teams have sent theirs
        (match_bridge.gd), so a program released alone would wait for one that is not running.
        """
        self.server.broadcast(self.server.T)
        complete, self.next_wake = self.server.wait_quiescent(self.timeout)
        if not complete:
            self.forced += 1

    def step(self):
        """One lockstep step. Returns the simulator state of the grant/status reply."""
        server = self.server
        target = server.T + self.dt if self.next_wake is None else max(server.T + self.dt, self._grid(self.next_wake))
        target = min(target, server.T + self.max_step_s)
        target = self._grid(target)
        mark = time.monotonic()
        if self.t0 is None:
            state = self.request('status', now_s=round(server.T, 9))
            if state['lifecycle'] == 'running':
                self.t0 = server.T          # simulated time 0 == the virtual instant both controllers were ready
        if self.t0 is not None:
            state = self.request('grant', until_s=round(target - self.t0, 9), now_s=round(target, 9),
                                 camera_ports=server.camera_ports())
            if state.get('camera_flush_timeout'):
                self.forced += 1
        else:
            state = self.request('status', now_s=round(target, 9))
        if state.get('start_hold_timeout'):
            self.forced += 1
        if state['lifecycle'] == 'ended':
            return state
        now = time.monotonic()
        self.wall_grant += now - mark
        mark = now
        expect = state.get('camera_sent', {})
        # Before the start they run together, for the same reason as in ``initial_barrier``.
        if self.ordered and self.t0 is not None:
            complete, self.next_wake = server.advance_ordered(target, self.timeout, expect)
        else:
            server.broadcast(target, expect)
            complete, self.next_wake = server.wait_quiescent(self.timeout)
        self.wall_barrier += time.monotonic() - mark
        if not complete:
            self.forced += 1
        self.steps += 1
        if self.trace is not None:
            self.trace.write(json.dumps({'step': self.steps, 'virtual_s': round(target - T_START, 6),
                                         'sim_s': state.get('time'), 'tick': state.get('physics_tick'),
                                         'complete': complete}, separators=(',', ':')) + '\n')
        return state

    def violation(self):
        """In strict mode, why the run is invalid (a synchronisation barrier was forced), else None.

        A forced barrier means the wall clock decided what happened: the match may look normal and still depend on
        the load of the machine."""
        if not self.strict or not self.forced:
            return None
        return (f'strict virtual clock: {self.forced} forced synchronisation barrier(s), '
                f'first {json.dumps(self.server.late[:1]) if self.server.late else "camera flush or start hold"}')

    def summary(self):
        return {'steps': self.steps, 'strict': self.strict, 'forced_steps': self.forced, 'late': self.server.late[:20],
                'wall_s': round(time.monotonic() - self.started_wall, 3),
                'wall_grant_s': round(self.wall_grant, 3), 'wall_barrier_s': round(self.wall_barrier, 3)}

    def close(self):
        if self.trace is not None:
            self.trace.close()
