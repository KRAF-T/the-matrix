"""One beacon computer: its camera in, observations out.

    BEACON_CAMERA_TOKEN=... BEACON_TEAM_KEY=<hex> python -m beacons.node --team yellow --camera-id central \\
        --camera-port 8800 --calibration central.json --publish 127.0.0.1:8820 --config node.json --stats stats.json

The process stands for the Raspberry Pi of one fixed camera.  It receives only the JPEG images of its own camera
(the simulator's per-beacon port stands for the camera cable) and its calibration file, never the simulator state.
It reproduces separately:

* acquisition rate   : the camera rate is set in the simulator (``simulation.cameras.<id>.hz``); ``acquisition_hz``
                       can decimate further on the beacon;
* processing time    : measured on this machine, optionally scaled / increased to emulate a slower computer
                       (``processing.time_scale``, ``processing.extra_ms``) — an assumption, not a Pi benchmark;
* publication rate   : ``publish_hz`` (periodic batches, heartbeat even with no observation) or ``on_result``;
* beacon outages     : ``outages`` windows (match clock) during which the computer neither analyses nor publishes;
* view occlusions    : ``occlusions`` windows during which part of the image is masked (the beacon keeps
                       publishing "analysed, nothing seen").

Network latency, loss and disconnections are applied by ``beacons.netem`` between this process and the robot.
Raw frames can be kept locally (``record_raw``) for diagnosis; the robot never needs them.
"""
from __future__ import annotations

import argparse
import json
import os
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

from .contract import BeaconStatus, ObservationBatch, encode  # noqa: E402
from .perception import BeaconPipeline, occlusion_mask  # noqa: E402


@dataclass
class NodeConfig:
    acquisition_hz: float | None = None
    publish_hz: float | None = 10.0          # None: publish each result as soon as it is ready
    processing: dict = field(default_factory=lambda: {"time_scale": 1.0, "extra_ms": 0.0})
    outages: list = field(default_factory=list)       # [{"start_s", "end_s"}]
    occlusions: list = field(default_factory=list)    # [{"start_s", "end_s", "region": [x0, y0, x1, y1]}]
    detect_stones: bool = False
    own_marker: int | None = None
    opponent_marker: int | None = None
    min_side_px: float = 18.0
    max_reprojection_px: float = 1.5
    robot_method: str = "plane"              # "plane" (known plate height) or "pnp" (previous controller method)
    record_raw: dict = field(default_factory=lambda: {"enabled": False, "every_n": 1})

    @classmethod
    def from_dict(cls, data):
        known = {f for f in cls.__dataclass_fields__}
        unknown = set(data or {}) - known
        if unknown:
            raise ValueError(f"unknown beacon node keys: {sorted(unknown)}")
        return cls(**(data or {}))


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
    def __init__(self, team, camera_id, calibration, camera_port, token, publish_addr, key, config: NodeConfig,
                 raw_dir=None):
        self.team, self.camera_id = team, camera_id
        self.beacon_id = f"{team}-{camera_id}"
        self.cfg = config
        self.key = key
        self.publish_addr = publish_addr
        self.pipeline = BeaconPipeline(team, calibration, own_marker=config.own_marker,
                                       opponent_marker=config.opponent_marker, detect_stones=config.detect_stones,
                                       min_side_px=config.min_side_px, max_reprojection_px=config.max_reprojection_px,
                                       camera_id=camera_id, robot_method=config.robot_method)
        self.camera = LatestFrame(camera_port, token, raw_dir, config.record_raw.get("every_n", 1))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.status = BeaconStatus()
        self.sequence = 0
        self.pending = []            # observations not yet published
        self.analysed = None         # {"frames", "first_time_s", "last_time_s"}
        self.clock_offset = None     # match time - wall monotonic, from received frames
        self.last_acquired = None
        self.proc_ms = []
        self.stats = {"batches": 0, "bytes_sent": 0, "observations": 0, "valid": 0, "send_errors": 0,
                      "outage_skipped": 0, "decimated": 0, "processed": 0}
        self.stop = threading.Event()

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

    # -- processing ----------------------------------------------------------------------------------------
    def step(self):
        frame, wall = self.camera.take()
        if frame is None:
            return False
        self._clock(frame, wall)
        t = frame.time_s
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
        t0 = time.perf_counter()
        observations = self.pipeline.process_jpeg(jpeg, t, frame.camera_sequences[self.camera_id],
                                                  occlusion_mask(occ.get("region", [0, 0, 1, 1])) if occ else None)
        measured = time.perf_counter() - t0
        proc = self.cfg.processing or {}
        emulated = measured * float(proc.get("time_scale", 1.0)) + float(proc.get("extra_ms", 0.0)) / 1000.0
        if emulated > measured:
            time.sleep(emulated - measured)
        ms = 1000.0 * emulated
        self.proc_ms.append(ms)
        self.stats["processed"] += 1
        for o in observations:
            o.quality["processing_ms"] = round(ms, 2)
        self.pending.extend(observations)
        if self.analysed is None:
            self.analysed = {"frames": 0, "first_time_s": t, "last_time_s": t, "kinds": self.pipeline.kinds}
        self.analysed["frames"] += 1
        self.analysed["last_time_s"] = t
        self.status.state = "ok"
        self.status.last_frame_time_s = t
        self.status.processing_ms_last = round(ms, 2)
        self.status.processing_ms_mean = round(sum(self.proc_ms[-50:]) / len(self.proc_ms[-50:]), 2)
        if self.cfg.publish_hz is None:
            self.publish()
        return True

    def publish(self):
        now = self.match_now()
        if _in(self.cfg.outages, now):
            return
        self.status.frames_received = self.camera.received
        self.status.frames_processed = self.stats["processed"]
        self.status.frames_skipped = self.camera.overwritten + self.stats["decimated"]
        if self.camera.error and self.status.state == "starting":
            self.status.detail = self.camera.error
        batch = ObservationBatch(self.team, self.beacon_id, self.camera_id, self.sequence, now, self.status,
                                 self.analysed or {"frames": 0, "kinds": self.pipeline.kinds}, self.pending,
                                 {"send_mono_us": int(time.monotonic() * 1e6)})
        try:
            packet = encode(batch, self.key)
            self.sock.sendto(packet, self.publish_addr)
            self.stats["bytes_sent"] += len(packet)
        except OSError:
            self.stats["send_errors"] += 1
        self.stats["batches"] += 1
        self.stats["observations"] += len(self.pending)
        self.stats["valid"] += sum(1 for o in self.pending if o.valid)
        self.sequence += 1
        self.pending = []
        self.analysed = None

    def run(self):
        next_pub = time.monotonic()
        period = None if not self.cfg.publish_hz else 1.0 / self.cfg.publish_hz
        while not self.stop.is_set():
            worked = self.step()
            if period is not None and time.monotonic() >= next_pub:
                if self.clock_offset is not None:
                    self.publish()
                next_pub = max(next_pub + period, time.monotonic() - period)
            if not worked:
                time.sleep(0.002)

    def summary(self):
        p = sorted(self.proc_ms)
        q = (lambda f: round(p[min(len(p) - 1, int(f * len(p)))], 2)) if p else (lambda f: None)
        return {"beacon_id": self.beacon_id, **self.stats, "camera_frames": self.camera.received,
                "camera_overwritten": self.camera.overwritten, "camera_bytes": self.camera.bytes,
                "camera_error": self.camera.error, "processing_ms": {"mean": round(sum(p) / len(p), 2) if p else None,
                                                                     "p50": q(0.5), "p95": q(0.95), "max": q(1.0)},
                "config": self.cfg.__dict__}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--team", choices=("yellow", "blue"), required=True)
    ap.add_argument("--camera-id", required=True)
    ap.add_argument("--camera-port", type=int, required=True)
    ap.add_argument("--calibration", required=True, help="CameraCalibration JSON (frame world)")
    ap.add_argument("--publish", required=True, help="host:port of the robot link (or the network emulator)")
    ap.add_argument("--config", help="NodeConfig JSON")
    ap.add_argument("--stats", help="write a JSON summary here on exit")
    ap.add_argument("--record-raw", help="directory for local raw JPEG frames (diagnosis)")
    args = ap.parse_args(argv)
    key = bytes.fromhex(os.environ["BEACON_TEAM_KEY"])
    token = os.environ.get("BEACON_CAMERA_TOKEN", "")
    calibration = from_json(CameraCalibration, Path(args.calibration).read_text())
    cfg = NodeConfig.from_dict(json.loads(Path(args.config).read_text()) if args.config else {})
    host, port = args.publish.rsplit(":", 1)
    raw_dir = None
    if args.record_raw or cfg.record_raw.get("enabled"):
        raw_dir = Path(args.record_raw or f"beacon-raw-{args.team}-{args.camera_id}")
        raw_dir.mkdir(parents=True, exist_ok=True)
    node = BeaconNode(args.team, args.camera_id, calibration, args.camera_port, token, (host, int(port)), key, cfg, raw_dir)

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
        if args.stats:
            Path(args.stats).write_text(json.dumps(node.summary(), indent=1, default=str))


if __name__ == "__main__":
    main()
