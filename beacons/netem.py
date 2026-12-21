"""Network emulator between a team's beacons and its robot (one process per team).

    python -m beacons.netem --listen 127.0.0.1:8820 --forward 127.0.0.1:8821 --config net.json --stats net.json

UDP datagrams received on ``--listen`` are forwarded to every ``--forward`` address (comma-separated: one radio
transmission heard by several consumers, e.g. the robot and the team station) after the configured impairments:

* ``latency_ms`` + ``jitter_ms`` (normal, truncated at 0; reordering follows from jitter, as on a real link);
* ``bandwidth_kbps`` with a tail-drop queue of ``queue_limit_bytes`` (serialisation delay, congestion losses);
  ``background_kbps`` of competing traffic shares the same link (other Wi-Fi users, video of other teams...);
* ``loss`` (independent) and ``burst`` (two-state Gilbert-Elliott: ``p_enter``, ``p_exit``, ``loss_in_burst``);
* ``outages``: windows of **match time** (read from the batch header) during which the link is down.

The impairments are emulated in wall time on loopback sockets; the simulator runs close to real time, and the
run report gives the real-time factor so the conversion can be checked.  The parameters are scenario
assumptions, not measurements of the venue's network.
"""
from __future__ import annotations

import argparse
import heapq
import json
import random
import signal
import socket
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from beacons.contract import peek  # noqa: E402

DEFAULTS = {"latency_ms": 2.0, "jitter_ms": 0.5, "loss": 0.0, "bandwidth_kbps": None, "background_kbps": 0.0,
            "queue_limit_bytes": 65536, "burst": None, "outages": [], "seed": 0}


class NetworkEmulator:
    def __init__(self, listen, forward, config):
        unknown = set(config) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown network keys: {sorted(unknown)}")
        self.cfg = {**DEFAULTS, **config}
        self.forwards = forward if isinstance(forward, list) else [forward]
        self.rng = random.Random(self.cfg["seed"])
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.rx.bind(listen)
        self.rx.settimeout(0.2)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.heap, self.lock, self.cv = [], threading.Lock(), threading.Condition(threading.Lock())
        self.link_free = 0.0
        self.in_burst = False
        self.counter = 0
        self.stop = threading.Event()
        self.stats = {"received": 0, "forwarded": 0, "bytes_in": 0, "bytes_out": 0, "dropped_loss": 0,
                      "dropped_burst": 0, "dropped_outage": 0, "dropped_queue": 0, "delay_ms": []}
        self.t0 = None

    def _drop_reason(self, packet, now):
        header = peek(packet) or {}
        t = header.get("publish_time_s")
        for w in self.cfg["outages"]:
            if t is not None and w["start_s"] <= t <= w["end_s"]:
                return "outage"
        burst = self.cfg["burst"]
        if burst:
            self.in_burst = (self.rng.random() >= burst["p_exit"]) if self.in_burst else (self.rng.random() < burst["p_enter"])
            if self.in_burst and self.rng.random() < burst.get("loss_in_burst", 1.0):
                return "burst"
        if self.rng.random() < self.cfg["loss"]:
            return "loss"
        bw = self.cfg["bandwidth_kbps"]
        if bw:
            effective = max(1.0, bw - self.cfg["background_kbps"]) * 1000.0 / 8.0     # bytes / s
            backlog = max(0.0, self.link_free - now) * effective
            if backlog + len(packet) > self.cfg["queue_limit_bytes"]:
                return "queue"
            self.link_free = max(now, self.link_free) + len(packet) / effective
        return None

    def receive_loop(self):
        while not self.stop.is_set():
            try:
                packet, _ = self.rx.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.monotonic()
            self.stats["received"] += 1
            self.stats["bytes_in"] += len(packet)
            reason = self._drop_reason(packet, now)
            if reason:
                self.stats["dropped_" + reason] += 1
                continue
            depart = max(now, self.link_free) if self.cfg["bandwidth_kbps"] else now
            delay = max(0.0, self.rng.gauss(self.cfg["latency_ms"], self.cfg["jitter_ms"])) / 1000.0
            with self.cv:
                self.counter += 1
                heapq.heappush(self.heap, (depart + delay, self.counter, now, packet))
                self.cv.notify()

    def send_loop(self):
        while not self.stop.is_set():
            with self.cv:
                while not self.heap and not self.stop.is_set():
                    self.cv.wait(0.2)
                if self.stop.is_set():
                    return
                due, _, arrived, packet = self.heap[0]
                wait = due - time.monotonic()
                if wait > 0:
                    self.cv.wait(min(wait, 0.2))
                    continue
                heapq.heappop(self.heap)
            try:
                for forward in self.forwards:
                    self.tx.sendto(packet, forward)
                self.stats["forwarded"] += 1
                self.stats["bytes_out"] += len(packet)
                self.stats["delay_ms"].append(1000.0 * (time.monotonic() - arrived))
            except OSError:
                self.stats["dropped_loss"] += 1

    def run(self):
        self.t0 = time.monotonic()
        threads = [threading.Thread(target=self.receive_loop, daemon=True), threading.Thread(target=self.send_loop, daemon=True)]
        for t in threads:
            t.start()
        while not self.stop.is_set():
            self.stop.wait(0.2)
        for t in threads:
            t.join(timeout=1.0)
        self.rx.close()
        self.tx.close()

    def summary(self):
        d = sorted(self.stats["delay_ms"])
        q = (lambda f: round(d[min(len(d) - 1, int(f * len(d)))], 2)) if d else (lambda f: None)
        wall = max(time.monotonic() - (self.t0 or time.monotonic()), 1e-9)
        s = {k: v for k, v in self.stats.items() if k != "delay_ms"}
        s.update({"delay_ms": {"p50": q(0.5), "p95": q(0.95), "max": q(1.0)}, "wall_s": round(wall, 2),
                  "in_kbps": round(8 * self.stats["bytes_in"] / wall / 1000, 2),
                  "out_kbps": round(8 * self.stats["bytes_out"] / wall / 1000, 2), "config": self.cfg})
        return s


def _addr(text):
    host, port = text.rsplit(":", 1)
    return host, int(port)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--listen", required=True)
    ap.add_argument("--forward", required=True)
    ap.add_argument("--config")
    ap.add_argument("--stats")
    args = ap.parse_args(argv)
    emu = NetworkEmulator(_addr(args.listen), [_addr(a) for a in args.forward.split(",")], json.loads(Path(args.config).read_text()) if args.config else {})

    def _term(*_):
        emu.stop.set()
    signal.signal(signal.SIGTERM, _term)
    signal.signal(signal.SIGINT, _term)
    try:
        emu.run()
    finally:
        if args.stats:
            Path(args.stats).write_text(json.dumps(emu.summary(), indent=1))


if __name__ == "__main__":
    main()
