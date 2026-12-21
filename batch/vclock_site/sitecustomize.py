"""Virtual-clock shim for Python match programs (SIMULATION-BATCH-SCALE-001).

Imported automatically at interpreter start when ``batch/vclock_site`` is on ``PYTHONPATH``. It does nothing unless
``MATRIX_VCLOCK_ADDR`` is set, which only ``match_supervisor.py`` does when its configuration has ``virtual_clock``.
Match programs are *not* modified: they keep calling ``time.sleep``, ``time.monotonic`` and the usual threading
primitives, and the shim replaces the notion of "now" behind them.

What is virtualised (a program sees the same API and semantics, on simulated time):
  * ``time.sleep``, ``time.monotonic``/``perf_counter``/``time`` (and ``*_ns``);
  * every timed wait built on ``threading.Condition.wait``: ``Event.wait``, ``queue.Queue.get/put(timeout=...)``,
    ``Condition.wait_for``, ``Semaphore``, ``Barrier``..., and ``Thread.join``.

What is not (it stays on the wall clock, on purpose): socket timeouts, ``Lock.acquire(timeout=)``, subprocesses.
Blocking socket I/O counts as "running": a thread waiting for the simulator's reply holds the barrier until it arrives.

Lockstep protocol (see batch/vclock.py): the clock server broadcasts the new virtual time T; the shim wakes the threads
whose virtual deadline has passed; when every registered thread of the process is waiting again it tells the server it
is quiescent, with its next wake-up instant. The simulator only advances once every program is quiescent.

Determinism inside one process: threads that become runnable together (several deadlines at the same instant, a
notify, a thread start) are run ONE AT A TIME, in a fixed order (deadline, then thread creation order; notifications in
the order they were issued; a new thread runs before its creator resumes), each until it blocks again. Without this,
two threads woken at the same virtual instant race on the OS scheduler. Consequence: the threads of a program are
interleaved cooperatively. A thread that blocks on a *real* lock held by a thread that sleeps on virtual time would
wait for the barrier's wall-clock timeout; the SDK does not do that.

Threads named ``sensor-camera`` (the SDK's camera socket reader) are tracked through ``socket.recv``: while blocked in
recv with nothing readable they are idle; if bytes are already in the kernel buffer the process is not quiescent until
the thread has consumed them and delivered the frame (so a frame is seen at a deterministic virtual instant).
Remaining wall-clock race: bytes still in flight when the barrier is evaluated (covered by the supervisor's
``settle_wall_s``, a heuristic).
"""
import os
import sys

_ADDR = os.environ.get('MATRIX_VCLOCK_ADDR')


def _chain():
    """Run the next ``sitecustomize`` on the path (e.g. Homebrew's), which this module shadows."""
    import importlib.machinery
    import importlib.util
    here = os.path.dirname(os.path.abspath(__file__))
    paths = [p for p in sys.path if os.path.abspath(p or '.') != here]
    spec = importlib.machinery.PathFinder.find_spec('sitecustomize', paths)
    if spec is not None and spec.loader is not None:
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)


_chain()


def _install(addr, name):
    import collections
    import itertools
    import json
    import queue
    import select
    import socket
    import threading
    import time

    real_select = select.select
    real = {'sleep': time.sleep, 'cond_wait': threading.Condition.wait,
            'thread_start': threading.Thread.start, 'thread_join': threading.Thread.join}
    wall_offset = None
    reg = threading.RLock()
    st = {'T': 0.0, 'epoch': 0, 'reported': None, 'sock': None}
    records = {}                    # id(Thread) -> Record
    pending = collections.deque()   # Waiters ready to run, in the order they will run (one at a time)
    io_pending = collections.deque()  # wake-ups caused by I/O threads: only run once everything else is idle
    local = threading.local()
    seq = itertools.count()
    IO_TRACKED = {'sensor-camera'}   # socket-reader threads: idle while blocked in recv with nothing to read

    class Record:
        __slots__ = ('thread', 'waiting', 'deadline', 'waiter', 'counted', 'seq', 'io_tracked', 'io_sock')

        def __init__(self, thread, counted=True):
            self.thread, self.waiting, self.deadline, self.waiter, self.counted = thread, False, None, None, counted
            self.seq = next(seq)
            self.io_tracked = thread.name in IO_TRACKED
            self.io_sock = None

        def io_idle(self):
            """Blocked in recv and nothing is readable: waiting for the outside world, not running."""
            sock = self.io_sock
            if sock is None:
                return False
            try:
                return not real_select([sock], [], [], 0)[0]
            except (OSError, ValueError):
                return False

    def record_for_current():
        rec = getattr(local, 'rec', None)
        if rec is None:
            thread = threading.current_thread()
            with reg:
                rec = records.get(id(thread))
                if rec is None:
                    rec = records[id(thread)] = Record(thread)
            local.rec = rec
        return rec

    def send(message):
        sock = st['sock']
        if sock is None:
            return
        try:
            sock.sendall((json.dumps(message, separators=(',', ':')) + '\n').encode())
        except OSError:
            pass

    def counted_running():
        for key, rec in list(records.items()):
            if rec.thread.ident is not None and not rec.thread.is_alive():
                del records[key]
            elif rec.counted and not rec.waiting and not rec.io_idle():
                return True
        return False

    def next_wake():
        wake = None
        for rec in records.values():
            if rec.counted and rec.waiting and rec.deadline is not None and (wake is None or rec.deadline < wake):
                wake = rec.deadline
        return wake

    def schedule():
        """Run the next ready thread if none is running. Caller holds ``reg``.

        Wake-ups caused by an I/O thread (a camera frame handed over) come last: when they arrive in wall time is not
        reproducible, so they are only released once the process has nothing else to do."""
        while not counted_running():
            if pending:
                pending.popleft().resume()
            elif io_pending:
                pending.append(io_pending.popleft())
            else:
                return

    def report():
        """Run ready threads, else tell the server this process is quiescent (once per state)."""
        schedule()
        if counted_running() or pending or io_pending:
            if st['reported'] is not None:
                st['reported'] = None
                send({'op': 'a', 'epoch': st['epoch']})
            return
        key = (st['epoch'], next_wake())
        if st['reported'] != key:
            st['reported'] = key
            send({'op': 'q', 'epoch': st['epoch'], 'wake': key[1]})

    class Waiter:
        """Stands in for the lock ``Condition.wait`` queues; ``release`` is what ``notify`` calls."""
        def __init__(self, rec):
            self.rec = rec
            self.lock = threading.Lock()
            self.lock.acquire()
            self.done = False
            self.notified = False

        def release(self):                     # a notify: run it when the notifier blocks
            with reg:
                if self.done:
                    raise RuntimeError('already released')
                self.done = True
                self.notified = True
                notifier = records.get(id(threading.current_thread()))
                (io_pending if notifier is not None and notifier.io_tracked else pending).append(self)
                schedule()

        def resume(self):                      # caller holds reg; the thread becomes the running one
            rec = self.rec
            rec.waiting, rec.deadline, rec.waiter = False, None, None
            self.lock.release()

    def block(rec, timeout):
        waiter = Waiter(rec)
        with reg:
            rec.waiting = True
            rec.waiter = waiter
            rec.deadline = None if timeout is None else st['T'] + max(0.0, timeout)
            if timeout is not None and timeout <= 0:
                waiter.done = True
                pending.append(waiter)
            report()
        waiter.lock.acquire()
        return waiter

    def v_sleep(seconds):
        if seconds is None or seconds < 0:
            raise ValueError('sleep length must be non-negative')
        if seconds == 0:
            real['sleep'](0)
            return
        block(record_for_current(), seconds)

    def v_wait(self, timeout=None):
        if not self._is_owned():
            raise RuntimeError('cannot wait on un-acquired lock')
        rec = record_for_current()
        if not rec.counted:
            return real['cond_wait'](self, timeout)
        waiter = Waiter(rec)
        # Same structure as threading.Condition.wait, with a virtual deadline instead of lock.acquire(timeout).
        self._waiters.append(waiter)
        saved = self._release_save()
        try:
            with reg:
                rec.waiting, rec.waiter = True, waiter
                rec.deadline = None if timeout is None else st['T'] + max(0.0, timeout)
                if timeout is not None and timeout <= 0:
                    waiter.done = True
                    pending.append(waiter)
                report()
            waiter.lock.acquire()
            return waiter.notified
        finally:
            self._acquire_restore(saved)
            if not waiter.notified:
                try:
                    self._waiters.remove(waiter)
                except ValueError:
                    pass

    def v_start(self):
        rec = Record(self)
        gate = None
        with reg:
            records[id(self)] = rec
            if rec.counted:
                # The new thread waits for its turn (it runs as soon as its creator blocks, which ``start`` does
                # while waiting for the thread to report itself started).
                gate = Waiter(rec)
                rec.waiting, rec.waiter = True, gate
                gate.done = True
                pending.append(gate)
        # ``join`` must wait on virtual time too. Completion is announced through a Condition.
        done = threading.Condition(threading.Lock())
        self._vjoin = [done, False]
        run = self.run

        def run_and_announce():
            try:
                if gate is not None:
                    gate.lock.acquire()
                run()
            finally:
                with done:
                    self._vjoin[1] = True
                    done.notify_all()
                with reg:               # a thread that ends is no longer running: the process may be quiescent now
                    records.pop(id(self), None)
                    report()
        self.run = run_and_announce
        real['thread_start'](self)
        if gate is not None and getattr(local, 'rec', None) is not None and local.rec.counted:
            # The new thread always runs first, up to its first wait: whether ``start`` itself had to block for
            # the thread to report itself started is a wall-clock race, so yield explicitly.
            rec = local.rec
            waiter = Waiter(rec)
            with reg:
                rec.waiting, rec.waiter, rec.deadline = True, waiter, None
                waiter.done = True
                pending.append(waiter)
                report()
            waiter.lock.acquire()

    def v_join(self, timeout=None):
        vjoin = getattr(self, '_vjoin', None)
        if vjoin is None or self is threading.current_thread():
            return real['thread_join'](self, timeout)
        done, _ = vjoin
        with done:
            done.wait_for(lambda: self._vjoin[1], timeout)
        if self._vjoin[1]:
            real['thread_join'](self)           # the thread is exiting: this only reaps it

    def listener(sock, buffer=b''):
        while True:
            if b'\n' not in buffer:       # messages that arrived with the hello reply are handled first
                try:
                    chunk = sock.recv(65536)
                except OSError:
                    chunk = b''
                if not chunk:
                    with reg:           # server gone: never block the program on a dead clock
                        for rec in list(records.values()):
                            if rec.waiter is not None and not rec.waiter.done:
                                rec.waiter.done = True
                                rec.waiter.resume()
                    return
                buffer += chunk
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                message = json.loads(line)
                if message.get('op') == 't':
                    with reg:
                        st['T'] = float(message['t'])
                        st['epoch'] = int(message['epoch'])
                        st['reported'] = None
                        due = [r for r in records.values() if r.counted and r.waiting and r.waiter is not None
                               and not r.waiter.done and r.deadline is not None and r.deadline <= st['T'] + 1e-12]
                        for rec in sorted(due, key=lambda r: (r.deadline, r.seq)):
                            rec.waiter.done = True        # timed out (not notified)
                            pending.append(rec.waiter)
                        report()

    host, port = addr.rsplit(':', 1)
    sock = socket.create_connection((host, int(port)), timeout=10)
    sock.settimeout(None)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.sendall((json.dumps({'op': 'hello', 'name': name, 'pid': os.getpid()}) + '\n').encode())
    first = b''
    while b'\n' not in first:
        chunk = sock.recv(4096)
        if not chunk:
            return
        first += chunk
    line, rest = first.split(b'\n', 1)
    hello = json.loads(line)
    st['T'], st['epoch'] = float(hello['t']), int(hello['epoch'])
    wall_offset = time.time() - st['T']       # time.time() reads like the wall clock at launch, then follows T
    st['sock'] = sock

    main = threading.main_thread()
    records[id(main)] = Record(main)
    local.rec = records[id(main)]

    # The listener is the clock itself: start it unregistered, before anything is patched.
    threading.Thread(target=listener, args=(sock, rest), name='vclock-listener', daemon=True).start()
    virtual_now = lambda: st['T']
    time.sleep = v_sleep
    time.monotonic = virtual_now
    time.perf_counter = virtual_now
    time.time = lambda: wall_offset + st['T']
    time.monotonic_ns = lambda: int(st['T'] * 1e9)
    time.perf_counter_ns = time.monotonic_ns
    time.time_ns = lambda: int((wall_offset + st['T']) * 1e9)
    def tracked_io(real_fn):
        def wrapper(self, *args, **kwargs):
            rec = getattr(local, 'rec', None) or records.get(id(threading.current_thread()))
            if rec is None or not rec.io_tracked:      # unregistered threads (the clock listener) pass through
                return real_fn(self, *args, **kwargs)
            with reg:
                rec.io_sock = self
                report()                # nothing readable: the process may be quiescent while this thread waits
            try:
                return real_fn(self, *args, **kwargs)
            finally:
                with reg:
                    rec.io_sock = None
        return wrapper
    socket.socket.recv = tracked_io(socket.socket.recv)
    socket.socket.recv_into = tracked_io(socket.socket.recv_into)
    threading.Condition.wait = v_wait
    threading.Thread.start = v_start
    threading.Thread.join = v_join
    # Modules that bound ``time.monotonic`` at import time must follow, or their deadlines mix both clocks.
    threading._time = virtual_now
    queue.time = virtual_now
    sys.modules['matrix_vclock_state'] = type(sys)('matrix_vclock_state')
    sys.modules['matrix_vclock_state'].now = virtual_now

    def dump():
        with reg:
            return {'T': st['T'], 'epoch': st['epoch'], 'reported': st['reported'],
                    'pending': [(w.rec.thread.name, w.done) for w in pending], 'io_pending': len(io_pending),
                    'records': [(r.thread.name, r.seq, r.counted, r.waiting, r.deadline, r.thread.is_alive())
                                for r in records.values()]}
    sys.modules['matrix_vclock_state'].dump = dump


if _ADDR:
    _install(_ADDR, os.environ.get('MATRIX_VCLOCK_NAME', 'unnamed'))
