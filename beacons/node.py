"""One beacon computer: its camera in, observations out.

    BEACON_CAMERA_TOKEN=... BEACON_TEAM_KEY=<hex> python -m beacons.node --team yellow --camera-id central \\
        --camera-port 8800 --calibration central.json --publish 127.0.0.1:8820 --config node.json --stats stats.json

The process stands for the Raspberry Pi of one fixed camera.  It receives only the JPEG images of its own camera
(the simulator's per-beacon port stands for the camera cable) and its calibration file, never the simulator state.
It reproduces separately:

* acquisition rate   : the camera rate is set in the simulator (``simulation.cameras.<id>.hz``); ``acquisition_hz``
                       can decimate further on the beacon;
* processing time    : measured on this machine, optionally scaled / increased to emulate a slower computer
                       (``processing.time_scale``, ``processing.extra_ms``) — an assumption, not a Pi benchmark.
                       ``processing.model`` replaces the measurement by a stated cost that depends only on the image
                       and on a seed (see ``modelled_ms``). Under the virtual clock, where work takes no time, the
                       model is always used (``DEFAULT_MODEL`` when the configuration gives none);
* publication rate   : ``publish_hz`` (periodic batches, heartbeat even with no observation) or ``on_result``;
* beacon outages     : ``outages`` windows (match clock) during which the computer neither analyses nor publishes;
* view occlusions    : ``occlusions`` windows during which part of the image is masked (the beacon keeps
                       publishing "analysed, nothing seen").

Network latency, loss and disconnections are applied by ``beacons.netem`` between this process and the robot.
Raw frames can be kept locally (``record_raw``) for diagnosis; the robot never needs them.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import random
import secrets
import signal
import socket
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from sensor_foundations.contracts import CameraCalibration, from_json  # noqa: E402

from .contract import BeaconStatus, ContractError, ObservationBatch, encode  # noqa: E402
from .receiver import decode_report  # noqa: E402
from .perception import BeaconPipeline, occlusion_mask  # noqa: E402


@dataclass
class NodeConfig:
    acquisition_hz: float | None = None
    publish_hz: float | None = 10.0          # None: publish each result as soon as it is ready ("immediate")
    processing: dict = field(default_factory=lambda: {"time_scale": 1.0, "extra_ms": 0.0})
    outages: list = field(default_factory=list)       # [{"start_s", "end_s"}]: computer up, analysis stopped
    reboots: list = field(default_factory=list)       # [{"at_s", "down_s"}]: process restart (new boot_id)
    occlusions: list = field(default_factory=list)    # [{"start_s", "end_s", "region": [x0, y0, x1, y1]}]
    detect_stones: bool = False
    robot_markers: dict | None = None        # {marker_id: team}; default: the simulator's plates (6 yellow, 1 blue)
    min_side_px: float = 18.0
    max_reprojection_px: float = 1.5
    robot_method: str = "plane"              # "plane" (known plate height) or "pnp" (previous controller method)
    detection: dict = field(default_factory=dict)     # BeaconPipeline detection options (scale, decode_reduced, roi)
    coverage: dict = field(default_factory=dict)      # CoverageModel options; {"enabled": false} to omit the grid
    record_raw: dict = field(default_factory=lambda: {"enabled": False, "every_n": 1})
    # Saturated networks (see docs/distributed-perception.md, "Protocol under congestion")
    compact: bool = False                    # binary body (BOC2) instead of JSON (BOB2)
    coalesce: bool = True                    # per batch: latest observation per object only
    max_batch_bytes: int | None = None       # lowest-priority observations dropped (counted) beyond this size
    coverage_every_s: float = 0.0            # send the coverage grid at most this often (0: in every batch)
    adaptive: dict = field(default_factory=dict)      # {"enabled", "min_hz", "max_hz", "step_hz", "max_loss",
                                                      #  "max_rtt_ms", "report_timeout_s"}

    @classmethod
    def from_dict(cls, data):
        known = {f for f in cls.__dataclass_fields__}
        unknown = set(data or {}) - known
        if unknown:
            raise ValueError(f"unknown beacon node keys: {sorted(unknown)}")
        return cls(**(data or {}))


# Calibrated on the development Mac (median 13.5 ms for a 1920x1080 image, decoding included, see
# docs/validation/DISTRIBUTED-PERCEPTION-001.md). It is a placeholder for the beacon computer, not a Pi measurement.
DEFAULT_MODEL = {"fixed_ms": 2.0, "per_megapixel_ms": 5.5, "jitter_ms": 0.0, "seed": 0}


def modelled_ms(model, megapixels, beacon_id, sequence):
    """Processing time of one image: a function of its size, the beacon and the frame number only, never of the
    host. The jitter is drawn from a generator seeded with (seed, beacon, sequence)."""
    unknown = set(model) - set(DEFAULT_MODEL)
    if unknown:
        raise ValueError(f"unknown processing model keys: {sorted(unknown)}")
    m = {**DEFAULT_MODEL, **model}
    ms = float(m["fixed_ms"]) + float(m["per_megapixel_ms"]) * megapixels
    if m["jitter_ms"]:
        key = hashlib.sha256(f"{m['seed']}:{beacon_id}:{sequence}".encode()).digest()
        ms += random.Random(key).gauss(0.0, float(m["jitter_ms"]))
    return max(0.0, ms)


ADAPTIVE_DEFAULTS = {"enabled": False, "min_hz": 2.0, "max_hz": 20.0, "step_hz": 1.0, "max_loss": 0.05,
                     "max_rtt_ms": 250.0, "report_timeout_s": 1.5}
PRIORITY = {"own_robot": 0, "opponent_robot": 1, "pami": 2, "construction": 3, "stone": 4, "unknown": 5}


class AdaptiveRate:
    """AIMD publication rate driven by the receivers' reports (loss and round-trip time).

    Multiplicative decrease (halve) when a report shows loss above ``max_loss`` or a round trip above
    ``max_rtt_ms``, or when no report arrived for ``report_timeout_s`` (the reports are lost too: congestion);
    additive increase otherwise.  The round trip needs no clock synchronisation: the report echoes the batch's
    publish time and how long the receiver held it.
    """

    def __init__(self, cfg, initial_hz):
        self.cfg = {**ADAPTIVE_DEFAULTS, **(cfg or {})}
        self.hz = min(self.cfg["max_hz"], max(self.cfg["min_hz"], initial_hz or self.cfg["max_hz"]))
        self.last_report_wall = None
        self.history = []

    @property
    def enabled(self):
        return bool(self.cfg["enabled"])

    def on_report(self, wall, loss, rtt_ms):
        c = self.cfg
        if (loss is not None and loss > c["max_loss"]) or (rtt_ms is not None and rtt_ms > c["max_rtt_ms"]):
            self.hz = max(c["min_hz"], self.hz / 2.0)
        else:
            self.hz = min(c["max_hz"], self.hz + c["step_hz"])
        self.last_report_wall = wall
        self.history.append((round(wall, 3), round(self.hz, 2), loss, None if rtt_ms is None else round(rtt_ms, 1)))

    def tick(self, wall):
        c = self.cfg
        if self.last_report_wall is not None and wall - self.last_report_wall > c["report_timeout_s"]:
            self.hz = max(c["min_hz"], self.hz / 2.0)
            self.last_report_wall = wall
            self.history.append((round(wall, 3), round(self.hz, 2), "timeout", None))


def _in(windows, t):
    for w in windows:
        if t is not None and w["start_s"] <= t <= w["end_s"]:
            return w
    return None


class LatestFrame:
    """Camera receiver: keeps only the newest image (a busy processor skips frames, it never queues them)."""

    def __init__(self, port, token, raw_dir=None, every_n=1):
        self.port, self.token = port, token
        self.frame, self.received, self.overwritten, self.bytes = None, 0, 0, 0
        self.wall_at = None
        self.raw_dir, self.every_n = raw_dir, max(1, int(every_n))
        self.raw_index = open(raw_dir / "index.jsonl", "a") if raw_dir else None
        self.error = None
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="beacon-camera")
        self._thread.start()

    def _run(self):
        from camera_stream import frames
        while not self._stop.is_set():
            source = None
            try:
                source = frames(self.port, timeout=2.0, token=self.token)
                for frame in source:
                    now = time.monotonic()
                    size = sum(len(v) for v in frame.jpeg.values())
                    if self.raw_index is not None and self.received % self.every_n == 0:
                        for cam, jpeg in frame.jpeg.items():
                            name = f"{cam}_{frame.camera_sequences[cam]:06d}.jpg"
                            (self.raw_dir / name).write_bytes(jpeg)
                            self.raw_index.write(json.dumps({"file": name, "time_s": frame.time_s,
                                                             "sequence": frame.camera_sequences[cam]}) + "\n")
                    with self._lock:
                        if self.frame is not None:
                            self.overwritten += 1
                        self.frame, self.wall_at = frame, now
                        self.received += 1
                        self.bytes += size
                    if self._stop.is_set():
                        break
            except (OSError, EOFError, ValueError) as exc:
                if repr(exc) != self.error:
                    print(f"camera {self.port}: {exc!r}", file=sys.stderr, flush=True)
                self.error = repr(exc)
                self._stop.wait(0.3)
            finally:
                if source is not None:
                    source.close()

    def take(self):
        with self._lock:
            frame, wall, self.frame = self.frame, self.wall_at, None
            return frame, wall

    def close(self):
        self._stop.set()
        if self.raw_index:
            self.raw_index.close()


class BeaconNode:
    def __init__(self, team, camera_id, calibration, camera_port, token, publish_addrs, key, config: NodeConfig,
                 raw_dir=None, report_bind=None):
        self.team, self.camera_id = team, camera_id
        self.beacon_id = f"{team}-{camera_id}"
        self.cfg = config
        self.key = key
        self.publish_addrs = list(publish_addrs) if isinstance(publish_addrs, list) else [publish_addrs]
        coverage_cfg = dict(config.coverage or {})
        self.coverage_enabled = coverage_cfg.pop("enabled", True)
        self.pipeline = BeaconPipeline(team, calibration, robot_markers=config.robot_markers,
                                       detect_stones=config.detect_stones, min_side_px=config.min_side_px,
                                       max_reprojection_px=config.max_reprojection_px, camera_id=camera_id,
                                       robot_method=config.robot_method, detection=config.detection,
                                       coverage=coverage_cfg)
        proc = config.processing or {}
        self.model = proc.get("model")
        if self.model is None and os.environ.get("MATRIX_VCLOCK_ADDR"):
            self.model = dict(DEFAULT_MODEL)
        self.megapixels = calibration.width * calibration.height / 1e6
        self.camera = LatestFrame(camera_port, token, raw_dir, config.record_raw.get("every_n", 1))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.reports = None
        if report_bind is not None:
            self.reports = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.reports.bind(report_bind)
            self.reports.setblocking(False)
        self.adaptive = AdaptiveRate(config.adaptive, config.publish_hz)
        self.clock_offset = None     # match time - wall monotonic, from received frames
        self.proc_ms = []
        self.stats = {"batches": 0, "bytes_sent": 0, "observations": 0, "valid": 0, "send_errors": 0,
                      "outage_skipped": 0, "decimated": 0, "processed": 0, "coalesced": 0, "dropped_budget": 0,
                      "reports": 0, "reboots": 0, "down_skipped": 0, "model_overruns": 0, "boots": []}
        self.down_until = None
        self.done_reboots = set()
        self.stop = threading.Event()
        self._new_boot()

    # -- boot ------------------------------------------------------------------------------------------------
    def _new_boot(self):
        """A process start: new boot id, sequence restarts at 0, nothing carried over from the previous boot."""
        self.boot_id = secrets.token_hex(8)
        self.boot_started_s = self.match_now()
        self.sequence = 0
        self.status = BeaconStatus()
        self.pending = []            # observations not yet published
        self.analysed = None         # {"frames", "first_time_s", "last_time_s"}
        self.coverage = None
        self.last_coverage_sent = None
        self.last_acquired = None
        self.boot_frames = 0
        self.stats["boots"].append({"boot_id": self.boot_id, "started_s": self.boot_started_s})

    # -- clock ---------------------------------------------------------------------------------------------
    def match_now(self):
        return None if self.clock_offset is None else time.monotonic() + self.clock_offset

    def _clock(self, frame, wall):
        offset = frame.time_s - wall
        # The frame arrives after its exposure: the largest offset is the least delayed one.  Slowly forget it
        # so that a drift of the simulated clock against the wall clock (simulation slower than real time) is
        # followed.
        if self.clock_offset is None or offset > self.clock_offset:
            self.clock_offset = offset
        else:
            self.clock_offset += 0.05 * (offset - self.clock_offset)
        if self.boot_started_s is None:
            self.boot_started_s = self.match_now()
            self.stats["boots"][-1]["started_s"] = self.boot_started_s

    def _down(self, t):
        """Emulated reboot: nothing runs while down; the process comes back with a new boot."""
        if self.down_until is not None:
            if t < self.down_until:
                return True
            self.down_until = None
            self._new_boot()
            return False
        for k, w in enumerate(self.cfg.reboots):
            if k not in self.done_reboots and t is not None and t >= w["at_s"]:
                self.done_reboots.add(k)
                self.stats["reboots"] += 1
                self.down_until = w["at_s"] + w.get("down_s", 3.0)
                return True
        return False

    # -- processing ----------------------------------------------------------------------------------------
    def step(self):
        frame, wall = self.camera.take()
        if frame is None:
            return False
        self._clock(frame, wall)
        t = frame.time_s
        if self._down(t):
            self.stats["down_skipped"] += 1
            return True
        if _in(self.cfg.outages, t):
            self.stats["outage_skipped"] += 1
            self.status.state = "no_camera"
            self.pending.clear()
            self.analysed = None
            return True
        if self.cfg.acquisition_hz and self.last_acquired is not None and t - self.last_acquired < 1.0 / self.cfg.acquisition_hz - 1e-6:
            self.stats["decimated"] += 1
            return True
        self.last_acquired = t
        jpeg = frame.jpeg.get(self.camera_id)
        if jpeg is None:
            return True
        occ = _in(self.cfg.occlusions, t)
        region = occ.get("region", [0, 0, 1, 1]) if occ else None
        t0 = time.perf_counter()
        observations = self.pipeline.process_jpeg(jpeg, t, frame.camera_sequences[self.camera_id],
                                                  occlusion_mask(region) if occ else None, region)
        measured = time.perf_counter() - t0
        proc = self.cfg.processing or {}
        base = measured if self.model is None else modelled_ms(
            self.model, self.megapixels, self.beacon_id, frame.camera_sequences[self.camera_id]) / 1000.0
        emulated = base * float(proc.get("time_scale", 1.0)) + float(proc.get("extra_ms", 0.0)) / 1000.0
        if self.model is not None and measured > emulated:
            self.stats["model_overruns"] += 1          # real time only: the host is slower than the modelled computer
        if emulated > measured:
            time.sleep(emulated - measured)
        ms = 1000.0 * emulated
        self.proc_ms.append(ms)
        self.stats["processed"] += 1
        self.boot_frames += 1
        for o in observations:
            o.quality["processing_ms"] = round(ms, 2)
        self.pending.extend(observations)
        if self.coverage_enabled:
            self.coverage = self.pipeline.last_coverage
        if self.analysed is None:
            self.analysed = {"frames": 0, "first_time_s": t, "last_time_s": t, "kinds": self.pipeline.kinds}
        self.analysed["frames"] += 1
        self.analysed["last_time_s"] = t
        self.status.state = "ok"
        self.status.last_frame_time_s = t
        self.status.processing_ms_last = round(ms, 2)
        self.status.processing_ms_mean = round(sum(self.proc_ms[-50:]) / len(self.proc_ms[-50:]), 2)
        return True

    # -- publication -----------------------------------------------------------------------------------------
    def _prioritised(self):
        """Latest observation per object (``coalesce``), most useful first: own robot, opponent, PAMI, ..."""
        obs = self.pending
        if self.cfg.coalesce:
            latest, stones = {}, []
            last_frame_t = max((o.acquisition_time_s for o in obs), default=None)
            for o in obs:
                object_id = o.identity.get("object_id")
                if object_id:
                    current = latest.get(object_id)
                    if current is None or (o.valid, o.acquisition_time_s) >= (current.valid, current.acquisition_time_s):
                        latest[object_id] = o
                elif o.acquisition_time_s == last_frame_t:
                    stones.append(o)
            kept = list(latest.values()) + stones
            self.stats["coalesced"] += len(obs) - len(kept)
            obs = kept

        def rank(o):
            role = (("own_robot" if o.team == self.team else "opponent_robot") if o.kind == "robot" else o.kind)
            return (0 if o.valid else 1, PRIORITY.get(role, 9), -o.acquisition_time_s)
        return sorted(obs, key=rank)

    def _batch(self, now, observations, dropped, with_coverage):
        return ObservationBatch(self.team, self.beacon_id, self.camera_id, self.sequence, now, self.status,
                                self.analysed or {"frames": 0, "kinds": self.pipeline.kinds}, observations,
                                {"send_mono_us": int(time.monotonic() * 1e6)}, self.boot_id, self.boot_started_s,
                                self.coverage if with_coverage else None, dropped)

    def publish(self):
        now = self.match_now()
        if now is None or self.down_until is not None or _in(self.cfg.outages, now):
            return
        self.status.frames_received = self.camera.received
        self.status.frames_processed = self.boot_frames
        self.status.frames_skipped = self.camera.overwritten + self.stats["decimated"]
        if self.camera.error and self.status.state == "starting":
            self.status.detail = self.camera.error
        observations = self._prioritised()
        wall = time.monotonic()
        with_coverage = self.coverage is not None and (
            self.cfg.coverage_every_s <= 0 or self.last_coverage_sent is None
            or wall - self.last_coverage_sent >= self.cfg.coverage_every_s)
        dropped = 0
        try:
            packet = encode(self._batch(now, observations, dropped, with_coverage), self.key, self.cfg.compact)
            if self.cfg.max_batch_bytes and len(packet) > self.cfg.max_batch_bytes and with_coverage:
                with_coverage = False                     # the grid waits for the next batch, not the observations
                packet = encode(self._batch(now, observations, dropped, False), self.key, self.cfg.compact)
            while self.cfg.max_batch_bytes and len(packet) > self.cfg.max_batch_bytes and observations:
                observations = observations[:-1]          # lowest priority last
                dropped += 1
                packet = encode(self._batch(now, observations, dropped, with_coverage), self.key, self.cfg.compact)
            for addr in self.publish_addrs:
                self.sock.sendto(packet, addr)
            self.stats["bytes_sent"] += len(packet)
            if with_coverage:
                self.last_coverage_sent = wall
        except (OSError, ContractError):
            self.stats["send_errors"] += 1
        self.stats["dropped_budget"] += dropped
        self.stats["batches"] += 1
        self.stats["observations"] += len(observations)
        self.stats["valid"] += sum(1 for o in observations if o.valid)
        self.sequence += 1
        self.pending = []
        self.analysed = None

    def poll_reports(self):
        """Receiver reports (adaptive rate): {"beacon_id", "boot_id", "received", "lost", "echo_publish_s", "held_ms"}."""
        if self.reports is None:
            return
        while True:
            try:
                packet, _ = self.reports.recvfrom(4096)
            except (BlockingIOError, OSError):
                return
            report = decode_report(packet, self.key)
            if report is None or report.get("beacon_id") != self.beacon_id or report.get("boot_id") != self.boot_id:
                continue
            self.stats["reports"] += 1
            received, lost = report.get("received", 0), report.get("lost", 0)
            loss = lost / (received + lost) if received + lost else None
            rtt = None
            now = self.match_now()
            if report.get("echo_publish_s") is not None and now is not None:
                rtt = max(0.0, 1000.0 * (now - report["echo_publish_s"]) - float(report.get("held_ms", 0.0)))
            if self.adaptive.enabled:
                self.adaptive.on_report(time.monotonic(), loss, rtt)

    def current_period(self):
        if self.adaptive.enabled:
            return 1.0 / self.adaptive.hz
        return None if not self.cfg.publish_hz else 1.0 / self.cfg.publish_hz

    def run(self):
        last_pub = 0.0
        while not self.stop.is_set():
            worked = self.step()
            self.poll_reports()
            wall = time.monotonic()
            if self.adaptive.enabled:
                self.adaptive.tick(wall)
            period = self.current_period()
            immediate = self.cfg.publish_hz is None
            due = (self.pending or self.analysed) if immediate else True
            if self.clock_offset is not None and due and wall - last_pub >= (period or 0.0):
                self.publish()
                last_pub = wall
            if not worked:
                time.sleep(0.002)

    def summary(self):
        p = sorted(self.proc_ms)
        q = (lambda f: round(p[min(len(p) - 1, int(f * len(p)))], 2)) if p else (lambda f: None)
        timing = {k: round(1000 * v / max(1, self.pipeline.frames), 2) for k, v in self.pipeline.timing.items()}
        return {"beacon_id": self.beacon_id, **self.stats, "camera_frames": self.camera.received,
                "camera_overwritten": self.camera.overwritten, "camera_bytes": self.camera.bytes,
                "camera_error": self.camera.error, "processing_ms": {"mean": round(sum(p) / len(p), 2) if p else None,
                                                                     "p50": q(0.5), "p95": q(0.95), "max": q(1.0)},
                "pipeline_ms_per_frame": timing, "full_scans": self.pipeline.full_scans,
                "rejected_too_small_reduced": self.pipeline.rejected_reduced,
                "rejected_unconfirmed": self.pipeline.rejected_unconfirmed,
                "adaptive": {"final_hz": round(self.adaptive.hz, 2), "history": self.adaptive.history[-200:]}
                if self.adaptive.enabled else None,
                "processing_model": self.model, "config": self.cfg.__dict__}


def _addr(text):
    host, port = text.rsplit(":", 1)
    return host, int(port)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--team", choices=("yellow", "blue"), required=True)
    ap.add_argument("--camera-id", required=True)
    ap.add_argument("--camera-port", type=int, required=True)
    ap.add_argument("--calibration", required=True, help="CameraCalibration JSON (frame world)")
    ap.add_argument("--publish", required=True, action="append",
                    help="host:port of a consumer link (robot, team station, or the network emulator); repeatable")
    ap.add_argument("--reports", help="host:port to receive the consumers' reports on (adaptive rate)")
    ap.add_argument("--config", help="NodeConfig JSON")
    ap.add_argument("--stats", help="write a JSON summary here on exit")
    ap.add_argument("--record-raw", help="directory for local raw JPEG frames (diagnosis)")
    args = ap.parse_args(argv)
    key = bytes.fromhex(os.environ["BEACON_TEAM_KEY"])
    token = os.environ.get("BEACON_CAMERA_TOKEN", "")
    calibration = from_json(CameraCalibration, Path(args.calibration).read_text())
    cfg = NodeConfig.from_dict(json.loads(Path(args.config).read_text()) if args.config else {})
    raw_dir = None
    if args.record_raw or cfg.record_raw.get("enabled"):
        raw_dir = Path(args.record_raw or f"beacon-raw-{args.team}-{args.camera_id}")
        raw_dir.mkdir(parents=True, exist_ok=True)
    node = BeaconNode(args.team, args.camera_id, calibration, args.camera_port, token,
                      [_addr(a) for a in args.publish], key, cfg, raw_dir,
                      _addr(args.reports) if args.reports else None)

    def _term(*_):
        node.stop.set()
    signal.signal(signal.SIGTERM, _term)
    signal.signal(signal.SIGINT, _term)
    try:
        node.run()
    finally:
        node.status.state = "stopping"
        node.camera.close()
        node.sock.close()
        if node.reports is not None:
            node.reports.close()
        if args.stats:
            Path(args.stats).write_text(json.dumps(node.summary(), indent=1, default=str))


if __name__ == "__main__":
    main()
