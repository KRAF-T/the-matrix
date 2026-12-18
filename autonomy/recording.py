"""Run artefacts: asynchronous sensor recording and structured JSONL logs.

Sensor measurements go to a standard ``SessionRecorder`` SQLite session (replayable
with ``ReplaySensorSource``), written on a dedicated thread so disk latency never
stalls the control loop.  Controller decisions go to ``controller.jsonl``.
"""
from __future__ import annotations

import json
import math
import queue
import threading
import time
from pathlib import Path

import numpy as np


def _clean(value):
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v) for v in value]
    if isinstance(value, np.ndarray):
        return _clean(value.tolist())
    if isinstance(value, (np.floating,)):
        value = float(value)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class JsonlLog:
    def __init__(self, path: Path):
        self.file = open(path, "w", encoding="utf-8")
        self.lock = threading.Lock()

    def __call__(self, _event, **values):
        """Write one record; an event's own ``kind`` field is stored as ``type``."""
        values = _clean(values)
        if "kind" in values:
            values["type"] = values.pop("kind")
        values["kind"] = _event
        values.setdefault("wall", time.monotonic())
        with self.lock:
            self.file.write(json.dumps(values, separators=(",", ":")) + "\n")

    def close(self):
        with self.lock:
            self.file.close()


class AsyncSessionRecorder:
    def __init__(self, path: Path, configuration, calibrations, metadata, sensors=None, maxsize=50000):
        self.path = Path(path)
        self.args = (configuration, calibrations, metadata)
        self.sensors = set(sensors) if sensors else None
        self.queue: queue.Queue = queue.Queue(maxsize=maxsize)
        self.dropped = 0
        self.written = 0
        self.error = None
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name="session-recorder")
        self.thread.start()
        self.ready.wait(5.0)

    def _run(self):
        from sensor_foundations.recording import SessionRecorder
        try:
            rec = SessionRecorder(self.path, configuration=self.args[0], calibrations=self.args[1], metadata=self.args[2])
        except BaseException as exc:
            self.error = exc
            self.ready.set()
            return
        self.ready.set()
        complete = False
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    complete = True
                    break
                kind, payload = item
                if kind == "m":
                    rec.write(payload)
                    self.written += 1
                else:
                    rec.event(payload[0], payload[1], payload[2])
        except BaseException as exc:
            self.error = exc
        finally:
            rec.close(complete=complete)

    def write(self, measurement):
        if self.sensors is not None and measurement.metadata.sensor_id not in self.sensors:
            return
        try:
            self.queue.put_nowait(("m", measurement))
        except queue.Full:
            self.dropped += 1

    def event(self, kind, t, value):
        try:
            self.queue.put_nowait(("e", (kind, t, _clean(value))))
        except queue.Full:
            self.dropped += 1

    def close(self, timeout=120.0):
        self.queue.put(None)
        self.thread.join(timeout)
