"""Robot side of the beacon link: authenticated UDP reception.

``ObservationReceiver`` is the only beacon interface the match code needs (``drain()``).  It accepts only
batches signed with the team key and addressed to the team, drops duplicates and batches older than the newest
one of the same beacon, and keeps reception statistics.  A hardware robot would use the same class on its Wi-Fi
interface.
"""
from __future__ import annotations

import collections
import socket
import threading
import time

from .contract import ContractError, decode


class ObservationReceiver:
    def __init__(self, team, key: bytes, bind=("127.0.0.1", 0)):
        self.team, self.key = team, key
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind(bind)
        self.sock.settimeout(0.2)
        self.address = self.sock.getsockname()
        self.queue = collections.deque()
        self.lock = threading.Lock()
        self.last_seq = {}
        self.stats = collections.Counter()
        self.gaps = collections.Counter()
        self.bytes = 0
        self.net_delay_ms = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="beacon-receiver")
        self.t0 = time.monotonic()

    def start(self):
        self._thread.start()
        return self

    def _run(self):
        while not self._stop.is_set():
            try:
                packet, _ = self.sock.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            now = time.monotonic()
            self.stats["packets"] += 1
            self.bytes += len(packet)
            try:
                batch = decode(packet, self.key, self.team)
            except ContractError as exc:
                self.stats["rejected:" + str(exc).split(" ")[0]] += 1
                continue
            last = self.last_seq.get(batch.beacon_id)
            if last is not None and batch.sequence <= last:
                self.stats["stale_or_duplicate"] += 1
                continue
            if last is not None and batch.sequence > last + 1:
                self.gaps[batch.beacon_id] += batch.sequence - last - 1
            self.last_seq[batch.beacon_id] = batch.sequence
            sent = batch.diag.get("send_mono_us") if isinstance(batch.diag, dict) else None
            delay = None if sent is None else 1000.0 * (now - sent / 1e6)
            if delay is not None:
                self.net_delay_ms.append(delay)
            batch.diag = {**(batch.diag or {}), "recv_mono_us": int(now * 1e6), "net_delay_ms": delay,
                          "bytes": len(packet)}
            with self.lock:
                self.queue.append(batch)
            self.stats["accepted"] += 1

    def drain(self):
        with self.lock:
            items = list(self.queue)
            self.queue.clear()
        return items

    def summary(self):
        d = sorted(self.net_delay_ms)
        q = (lambda f: round(d[min(len(d) - 1, int(f * len(d)))], 2)) if d else (lambda f: None)
        wall = max(time.monotonic() - self.t0, 1e-9)
        return {"counts": dict(self.stats), "sequence_gaps": dict(self.gaps), "bytes": self.bytes,
                "kbps": round(8 * self.bytes / wall / 1000, 2), "net_delay_ms": {"p50": q(0.5), "p95": q(0.95), "max": q(1.0)}}

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.sock.close()
