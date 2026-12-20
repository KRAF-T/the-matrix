"""Consumer side of the beacon link (robot or team station): authenticated UDP reception.

``ObservationReceiver`` is the only beacon interface the match code needs (``drain()``).  It accepts only batches
signed with the team key and addressed to the team, and orders them per beacon:

* within one boot of a beacon, a batch whose ``sequence`` is not above the last one is a duplicate or arrived late:
  dropped; a jump counts the missing batches (``sequence_gaps``);
* a batch from a **new boot** (``boot_id`` never seen for that ``beacon_id``, started later than the current one)
  is a restart: the sequence tracking starts again from it (``restarts``);
* a batch from an **older boot** (started earlier, or a boot already replaced) is a late packet of a dead process:
  dropped (``stale_boot``).

With ``report_to`` set, the receiver sends each beacon a small authenticated report every ``report_period_s``
(batches received, lost, and an echo of the last publish time with how long it was held), which drives the
beacon's adaptive rate (``beacons.node.AdaptiveRate``).  A hardware robot would use the same class on its Wi-Fi.
"""
from __future__ import annotations

import collections
import hashlib
import hmac
import json
import socket
import threading
import time

from .contract import ContractError, decode

REPORT_MAGIC = b"BRP2"


def encode_report(report: dict, key: bytes) -> bytes:
    body = json.dumps(report, separators=(",", ":")).encode()
    return REPORT_MAGIC + hmac.new(key, body, hashlib.sha256).digest()[:16] + body


def decode_report(packet: bytes, key: bytes):
    if not packet.startswith(REPORT_MAGIC) or len(packet) < 21:
        return None
    mac, body = packet[4:20], packet[20:]
    if not hmac.compare_digest(mac, hmac.new(key, body, hashlib.sha256).digest()[:16]):
        return None
    try:
        return json.loads(body)
    except ValueError:
        return None


class _BeaconTrack:
    def __init__(self, batch, now):
        self.boot_id = batch.boot_id
        self.boot_started_s = batch.boot_started_s
        self.last_seq = batch.sequence
        self.dead_boots = set()
        self.received = 0
        self.lost = 0
        self.last_publish_s = batch.publish_time_s
        self.last_wall = now


class ObservationReceiver:
    def __init__(self, team, key: bytes, bind=("127.0.0.1", 0), report_to=None, report_period_s=0.5, name="robot"):
        self.team, self.key, self.name = team, key, name
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind(bind)
        self.sock.settimeout(0.1)
        self.address = self.sock.getsockname()
        self.report_to, self.report_period_s = report_to, report_period_s
        self.queue = collections.deque()
        self.lock = threading.Lock()
        self.tracks: dict[str, _BeaconTrack] = {}
        self.stats = collections.Counter()
        self.gaps = collections.Counter()
        self.restarts = collections.Counter()
        self.bytes = 0
        self.net_delay_ms = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name=f"beacon-receiver-{name}")
        self.t0 = time.monotonic()
        self.next_report = self.t0 + report_period_s

    def start(self):
        self._thread.start()
        return self

    def accept(self, batch, now):
        """Ordering rules (module docstring).  Returns a verdict; True when the batch is new and kept."""
        track = self.tracks.get(batch.beacon_id)
        if track is None:
            self.tracks[batch.beacon_id] = _BeaconTrack(batch, now)
            return "new_beacon"
        if batch.boot_id != track.boot_id:
            # A boot never seen, not started before the current one (an unknown start time cannot prove it older).
            newer = batch.boot_id not in track.dead_boots and (
                batch.boot_started_s is None or track.boot_started_s is None
                or batch.boot_started_s >= track.boot_started_s)
            if not newer:
                return "stale_boot"
            track.dead_boots.add(track.boot_id)
            track.boot_id, track.boot_started_s, track.last_seq = batch.boot_id, batch.boot_started_s, batch.sequence
            track.received, track.lost = 0, 0
            self.restarts[batch.beacon_id] += 1
            return "restart"
        if track.boot_started_s is None and batch.boot_started_s is not None:
            track.boot_started_s = batch.boot_started_s
        if batch.sequence <= track.last_seq:
            return "stale_or_duplicate"
        if batch.sequence > track.last_seq + 1:
            missing = batch.sequence - track.last_seq - 1
            self.gaps[batch.beacon_id] += missing
            track.lost += missing
        track.last_seq = batch.sequence
        return "next"

    def _run(self):
        report_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if self.report_to else None
        try:
            while not self._stop.is_set():
                if report_sock is not None and time.monotonic() >= self.next_report:
                    self._send_reports(report_sock)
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
                verdict = self.accept(batch, now)
                if verdict in ("stale_boot", "stale_or_duplicate"):
                    self.stats[verdict] += 1
                    continue
                track = self.tracks[batch.beacon_id]
                track.received += 1
                track.last_publish_s, track.last_wall = batch.publish_time_s, now
                sent = batch.diag.get("send_mono_us") if isinstance(batch.diag, dict) else None
                delay = None if sent is None else 1000.0 * (now - sent / 1e6)
                if delay is not None:
                    self.net_delay_ms.append(delay)
                batch.diag = {**(batch.diag or {}), "recv_mono_us": int(now * 1e6), "net_delay_ms": delay,
                              "bytes": len(packet), "encoding": "compact" if packet[:4] == b"BOC2" else "json"}
                with self.lock:
                    self.queue.append(batch)
                self.stats["accepted"] += 1
        finally:
            if report_sock is not None:
                report_sock.close()

    def _send_reports(self, sock):
        now = time.monotonic()
        self.next_report = now + self.report_period_s
        for beacon_id, track in list(self.tracks.items()):
            report = {"beacon_id": beacon_id, "boot_id": track.boot_id, "consumer": self.name,
                      "received": track.received, "lost": track.lost, "echo_publish_s": track.last_publish_s,
                      "publish_time_s": track.last_publish_s,
                      "held_ms": round(1000.0 * (now - track.last_wall), 2)}
            try:
                sock.sendto(encode_report(report, self.key), self.report_to)
                self.stats["reports_sent"] += 1
            except OSError:
                self.stats["report_errors"] += 1
            track.received, track.lost = 0, 0

    def drain(self):
        with self.lock:
            items = list(self.queue)
            self.queue.clear()
        return items

    def summary(self):
        d = sorted(self.net_delay_ms)
        q = (lambda f: round(d[min(len(d) - 1, int(f * len(d)))], 2)) if d else (lambda f: None)
        wall = max(time.monotonic() - self.t0, 1e-9)
        return {"counts": dict(self.stats), "sequence_gaps": dict(self.gaps), "restarts": dict(self.restarts),
                "boots": {b: t.boot_id for b, t in self.tracks.items()}, "bytes": self.bytes,
                "kbps": round(8 * self.bytes / wall / 1000, 2), "net_delay_ms": {"p50": q(0.5), "p95": q(0.95), "max": q(1.0)}}

    def close(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self.sock.close()
