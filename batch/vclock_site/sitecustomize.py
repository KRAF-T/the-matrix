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

Explicit delivery accounting (no timing heuristic):
  * camera streams: the simulator states, with each new instant, how many packets it has written on each camera port.
    ``camera_stream.frames`` acknowledges a packet once the program has consumed it (``reader(...).wait(count)``).
    A process runs no deadline of the new instant, and does not report quiescence, until it has acknowledged them all.
    Frames that arrive before the instant is announced are held back until it is;
  * UDP datagrams between shimmed processes (beacon radio): every process reports how many it sent to and received
    from each loopback port; the clock server does not advance until the receivers have caught up.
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

    real = {'sleep': time.sleep, 'cond_wait': threading.Condition.wait,
            'thread_start': threading.Thread.start, 'thread_join': threading.Thread.join}
    wall_offset = None
    reg = threading.RLock()
    st = {'T': 0.0, 'epoch': 0, 'reported': None, 'sock': None, 'due': False, 'dead': False}
    expected = {}                   # camera port -> packets the simulator has written for this instant
    early_io = collections.deque()  # wake-ups caused by frames of an instant that is not announced yet
    udp_tx = collections.Counter()  # loopback UDP port -> datagrams sent by this process
    udp_rx = collections.Counter()  # own bound UDP port -> datagrams received
    records = {}                    # id(Thread) -> Record
    pending = collections.deque()   # Waiters ready to run, in the order they will run (one at a time)
    io_pending = collections.deque()  # wake-ups caused by I/O threads: only run once everything else is idle
    local = threading.local()
    seq = itertools.count()

    class Channel:
        """A socket a thread reads from outside the virtual clock: camera stream (tcp) or datagrams (udp)."""
        __slots__ = ('kind', 'port', 'sock', 'timeout', 'delivered', 'blocked', 'since', 'deadline', 'wake')

        def __init__(self, kind, port, sock=None, timeout=None):
            self.kind, self.port, self.sock, self.timeout = kind, port, sock, timeout
            self.delivered, self.blocked, self.since = 0, False, 0.0
            self.deadline, self.wake = None, None     # datagram timeout, in virtual time, and how to end the wait

        def owes(self):
            return self.kind == 'tcp' and expected.get(self.port, 0) > self.delivered

    class Record:
        __slots__ = ('thread', 'waiting', 'deadline', 'waiter', 'seq', 'channel')

        def __init__(self, thread):
            self.thread, self.waiting, self.deadline, self.waiter = thread, False, None, None
            self.seq = next(seq)
            self.channel = None

        def running(self):
            if self.waiting:
                return False
            channel = self.channel
            # Blocked on its socket with everything announced already consumed: waiting for the outside world.
            return channel is None or not channel.blocked or channel.owes()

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
            elif rec.running():
                return True
        return False

    def next_wake():
        wake = None
        for rec in records.values():
            channel = rec.channel
            if rec.waiting:
                deadline = rec.deadline
            else:
                deadline = channel.deadline if channel is not None and channel.blocked else None
            if deadline is not None and (wake is None or deadline < wake):
                wake = deadline
        return wake

    def release_due():
        """Queue the threads whose virtual deadline has passed, and end virtual-time socket timeouts."""
        st['due'] = False
        due = [r for r in records.values() if r.waiting and r.waiter is not None and not r.waiter.done
               and r.deadline is not None and r.deadline <= st['T'] + 1e-12]
        expired = [(rec.deadline, rec.seq, rec.waiter) for rec in due]
        for rec in records.values():
            ch = rec.channel
            if ch is not None and ch.blocked and ch.deadline is not None and ch.deadline <= st['T'] + 1e-12:
                expired.append((ch.deadline, rec.seq, DatagramTimeout(rec, ch)))
                ch.deadline = None
        for _, _, waiter in sorted(expired, key=lambda item: item[:2]):
            waiter.done = True            # timed out (not notified)
            pending.append(waiter)
        for rec in sorted(records.values(), key=lambda r: r.seq):
            ch = rec.channel
            if (ch is not None and ch.kind == 'tcp' and ch.blocked and ch.timeout is not None
                    and st['T'] - ch.since > ch.timeout):
                ch.since = st['T']
                try:
                    ch.sock.shutdown(socket.SHUT_RDWR)     # the reader sees end of stream and reconnects
                except OSError:
                    pass

    def schedule():
        """Run the next ready thread if none is running. Caller holds ``reg``.

        Order at a new instant, whatever the wall clock did: every announced frame is consumed first (their readers
        count as running until then), then expired deadlines, then the wake-ups the frames caused."""
        while not counted_running():
            if st['due']:
                release_due()
            elif pending:
                pending.popleft().resume()
            elif io_pending:
                ordered = sorted(io_pending, key=lambda w: w.order)
                io_pending.clear()
                pending.extend(ordered)
            else:
                return

    def report():
        """Run ready threads, else tell the server this process is quiescent (once per state)."""
        schedule()
        if counted_running() or pending or io_pending or st['due']:
            if st['reported'] is not None:
                st['reported'] = None
                send({'op': 'a', 'epoch': st['epoch']})
            return
        channels = sorted({r.channel.port for r in records.values() if r.channel is not None and r.channel.kind == 'tcp'})
        udp_ports = {r.channel.port for r in records.values() if r.channel is not None and r.channel.kind == 'udp'}
        key = (st['epoch'], next_wake(), tuple(channels), tuple(sorted(udp_tx.items())),
               tuple((p, udp_rx[p]) for p in sorted(udp_ports)))
        if st['reported'] != key:
            st['reported'] = key
            send({'op': 'q', 'epoch': st['epoch'], 'wake': key[1], 'channels': channels,
                  'tx': dict(key[3]), 'rx': dict(key[4])})

    class Reader:
        """Acknowledgement handle of one camera connection, used by ``camera_stream.frames``."""
        def __init__(self, sock, port, timeout):
            self.rec = record_for_current()
            self.channel = Channel('tcp', int(port), sock, timeout)
            with reg:
                expected.pop(self.channel.port, None)     # counts are per connection
                self.rec.channel = self.channel

        def wait(self, consumed):
            """The program has consumed ``consumed`` packets of this connection and now waits for the next one."""
            with reg:
                self.channel.delivered = consumed
                self.channel.since = st['T']
                self.channel.blocked = True
                report()

        def data(self):
            with reg:
                self.channel.blocked = False

        def close(self):
            with reg:
                if self.rec.channel is self.channel:
                    self.rec.channel = None
                expected.pop(self.channel.port, None)
                report()

    class Waiter:
        """Stands in for the lock ``Condition.wait`` queues; ``release`` is what ``notify`` calls."""
        def __init__(self, rec):
            self.rec = rec
            self.lock = threading.Lock()
            self.lock.acquire()
            self.done = False
            self.notified = False
            self.order = (0, 0, 0)

        def release(self):                     # a notify: run it when the notifier blocks
            with reg:
                if self.done:
                    raise RuntimeError('already released')
                self.done = True
                self.notified = True
                notifier = records.get(id(threading.current_thread()))
                channel = notifier.channel if notifier is not None else None
                if channel is None:
                    pending.append(self)
                else:
                    self.order = (channel.port, self.rec.seq, next(seq))
                    early = channel.kind == 'tcp' and channel.delivered >= expected.get(channel.port, 0)
                    (early_io if early else io_pending).append(self)
                schedule()

        def resume(self):                      # caller holds reg; the thread becomes the running one
            rec = self.rec
            rec.waiting, rec.deadline, rec.waiter = False, None, None
            self.lock.release()

    class DatagramTimeout:
        """A datagram wait whose virtual deadline has passed: queued like a sleeper, so threads still run one at
        a time."""
        def __init__(self, rec, channel):
            self.rec, self.channel, self.done = rec, channel, False

        def resume(self):                      # caller holds reg
            if self.rec.channel is self.channel and self.channel.blocked:     # else a datagram got there first
                self.channel.blocked = False
                self.channel.wake.send(b'x')

    def wake_pair():
        pair = getattr(local, 'wake', None)
        if pair is None:
            pair = local.wake = socket.socketpair()
            pair[0].setblocking(False)
        return pair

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
        if st['dead']:                  # clock server gone (end of match): sleep for real so the program can stop
            real['sleep'](seconds)
            st['T'] += seconds
            return
        if seconds == 0:
            real['sleep'](0)
            return
        block(record_for_current(), seconds)

    def v_wait(self, timeout=None):
        if not self._is_owned():
            raise RuntimeError('cannot wait on un-acquired lock')
        if st['dead']:
            notified = real['cond_wait'](self, timeout)
            if not notified and timeout:
                st['T'] += timeout
            return notified
        rec = record_for_current()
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
        with reg:
            records[id(self)] = rec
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
        if getattr(local, 'rec', None) is not None:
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
                        st['dead'] = True
                        for rec in list(records.values()):
                            ch = rec.channel
                            if ch is not None and ch.blocked and ch.wake is not None:
                                ch.blocked = False
                                ch.wake.send(b'x')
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
                        expected.clear()
                        expected.update({int(p): int(n) for p, n in message.get('expect', {}).items()})
                        io_pending.extend(early_io)
                        early_io.clear()
                        st['due'] = True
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
    real_sendto, real_recvfrom = socket.socket.sendto, socket.socket.recvfrom

    def v_sendto(self, data, *args):
        sent = real_sendto(self, data, *args)
        address = args[-1]
        if self.type == socket.SOCK_DGRAM and self.family == socket.AF_INET and address[0] == '127.0.0.1':
            with reg:
                udp_tx[int(address[1])] += 1
        return sent

    def v_recvfrom(self, *args):
        rec = getattr(local, 'rec', None) or records.get(id(threading.current_thread()))
        if (rec is None or self.type != socket.SOCK_DGRAM or self.family != socket.AF_INET
                or self.gettimeout() == 0):
            result = real_recvfrom(self, *args)
            if rec is not None and self.type == socket.SOCK_DGRAM and self.family == socket.AF_INET:
                with reg:
                    udp_rx[self.getsockname()[1]] += 1
            return result
        port = self.getsockname()[1]
        timeout = self.gettimeout()
        channel = Channel('udp', port)
        if timeout is not None and not st['dead']:
            # The socket's own timeout runs on the wall clock: wait for the datagram here, against a virtual deadline.
            wake_read, channel.wake = wake_pair()
        with reg:
            rec.channel = channel
            channel.blocked = True
            if channel.wake is not None:
                channel.deadline = st['T'] + timeout
            report()
        received = False
        try:
            if channel.wake is not None:
                readable = select.select([self, wake_read], [], [])[0]
                with reg:
                    channel.deadline = None
                    try:
                        wake_read.recv(64)
                    except BlockingIOError:
                        pass
                if self not in readable:
                    if st['dead']:
                        return real_recvfrom(self, *args)
                    raise socket.timeout('timed out')
            result = real_recvfrom(self, *args)
            received = True
            return result
        finally:
            with reg:
                channel.blocked = False
                channel.deadline = None
                if received:
                    udp_rx[port] += 1
                    st['reported'] = None

    socket.socket.sendto = v_sendto
    socket.socket.recvfrom = v_recvfrom
    threading.Condition.wait = v_wait
    threading.Thread.start = v_start
    threading.Thread.join = v_join
    # Modules that bound ``time.monotonic`` at import time must follow, or their deadlines mix both clocks.
    threading._time = virtual_now
    queue.time = virtual_now
    sys.modules['matrix_vclock_state'] = type(sys)('matrix_vclock_state')
    sys.modules['matrix_vclock_state'].now = virtual_now
    sys.modules['matrix_vclock_state'].reader = Reader

    def dump():
        with reg:
            return {'T': st['T'], 'epoch': st['epoch'], 'reported': st['reported'],
                    'pending': [(w.rec.thread.name, w.done) for w in pending], 'io_pending': len(io_pending),
                    'expected': dict(expected),
                    'records': [(r.thread.name, r.seq, r.waiting, r.deadline, r.thread.is_alive(),
                                 None if r.channel is None else (r.channel.port, r.channel.delivered, r.channel.blocked))
                                for r in records.values()]}
    sys.modules['matrix_vclock_state'].dump = dump


if _ADDR:
    _install(_ADDR, os.environ.get('MATRIX_VCLOCK_NAME', 'unnamed'))
