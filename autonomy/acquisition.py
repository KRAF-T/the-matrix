"""Sensor acquisition: a background pump over any ``SensorSource`` and fault injection.

The pump only moves contract objects; it never touches the simulator directly.
``FaultInjector`` reproduces stage-C measurement faults on the *consumer* side
(dropped camera frames / occlusion windows, delayed or missing IMU/encoder data)
without modifying the simulator.
"""
from __future__ import annotations

import collections
import queue
import random
import threading
from dataclasses import dataclass, field

from sensor_foundations.contracts import CameraFrame, ImuSample, LidarScan, WheelEncoderSample


@dataclass
class FaultWindow:
    sensor: str            # sensor_id ("robot", "central", "imu", "wheel_encoders", "lidar")
    start_s: float
    end_s: float
    mode: str = "drop"     # "drop" | "delay" | "occlude"
    delay_s: float = 0.0
    probability: float = 1.0
    region: list | None = None     # "occlude": masked area as image fractions [x0, y0, x1, y1]


@dataclass
class FaultConfig:
    windows: list = field(default_factory=list)
    seed: int = 0

    @classmethod
    def from_dict(cls, data):
        return cls([FaultWindow(**w) for w in (data or {}).get("windows", [])], int((data or {}).get("seed", 0)))


class FaultInjector:
    """Applies drops, delays and occlusions by acquisition time (simulation clock)."""

    def __init__(self, config: FaultConfig):
        self.cfg = config
        self.rng = random.Random(config.seed)
        self.delayed: collections.deque = collections.deque()
        self.counts = collections.Counter()

    def apply(self, item, now_s: float):
        out = []
        while self.delayed and self.delayed[0][0] <= now_s:
            out.append(self.delayed.popleft()[1])
        sid = item.metadata.sensor_id
        t = item.metadata.acquisition_time_s
        for w in self.cfg.windows:
            if w.sensor == sid and w.start_s <= t <= w.end_s and self.rng.random() < w.probability:
                self.counts[f"{sid}:{w.mode}"] += 1
                if w.mode == "drop":
                    return out
                if w.mode == "delay":
                    self.delayed.append((t + w.delay_s, item))
                    return out
                if w.mode == "occlude" and isinstance(item, CameraFrame):
                    item = _occluded(item, w.region)
        out.append(item)
        return out


def _occluded(frame: CameraFrame, region=None):
    import cv2
    import numpy as np
    from dataclasses import replace
    img = cv2.imdecode(np.frombuffer(frame.image, np.uint8), cv2.IMREAD_COLOR)
    h, w = img.shape[:2]
    x0, y0, x1, y1 = region or (0.25, 0.2, 0.75, 0.95)
    cv2.rectangle(img, (int(w * x0), int(h * y0)), (int(w * x1), int(h * y1)), (40, 40, 40), -1)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return replace(frame, image=buf.tobytes())


class SensorPump:
    """Consume ``source.measurements()`` on a thread and hand items to the controller."""

    def __init__(self, source, maxsize=20000):
        self.source = source
        self.queue: queue.Queue = queue.Queue(maxsize=maxsize)
        self.dropped = 0
        self.error: BaseException | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="sensor-pump")

    def start(self):
        self._thread.start()

    def _run(self):
        try:
            for item in self.source.measurements():
                if self._stop.is_set():
                    break
                try:
                    self.queue.put_nowait(item)
                except queue.Full:
                    self.dropped += 1
        except BaseException as exc:  # surfaced to the controller as a sensor failure
            self.error = exc

    def drain(self, limit=5000):
        items = []
        for _ in range(limit):
            try:
                items.append(self.queue.get_nowait())
            except queue.Empty:
                break
        return items

    def close(self):
        self._stop.set()
        try:
            self.source.close()
        finally:
            self._thread.join(timeout=3.0)


SENSOR_TYPES = (CameraFrame, ImuSample, LidarScan, WheelEncoderSample)
