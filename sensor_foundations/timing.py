"""Bounded latency/jitter samples with percentile summaries (CONTROL-LOOP-STABILITY-001).

Every series keeps its last ``maxlen`` samples; ``summary()`` reports count, mean, p50, p95, p99 and max.  Units are
whatever the caller records (the transport records milliseconds of wall time).
"""
from __future__ import annotations

import collections
import math
import threading


def percentile(sorted_values, q):
    """Nearest-rank percentile of an already sorted sequence (q in [0, 1])."""
    if not sorted_values:
        return math.nan
    return sorted_values[min(len(sorted_values) - 1, max(0, round(q * (len(sorted_values) - 1))))]


def summarise(values):
    values = sorted(v for v in values if v is not None and math.isfinite(v))
    if not values:
        return {"n": 0}
    return {"n": len(values), "mean": sum(values) / len(values), "p50": percentile(values, 0.50),
            "p95": percentile(values, 0.95), "p99": percentile(values, 0.99), "max": values[-1]}


class TimingStats:
    """Thread-safe named series of samples."""

    def __init__(self, maxlen=20000):
        self.maxlen = maxlen
        self._series = collections.defaultdict(lambda: collections.deque(maxlen=self.maxlen))
        self._lock = threading.Lock()

    def add(self, key, value):
        with self._lock:
            self._series[key].append(value)

    def values(self, key):
        with self._lock:
            return list(self._series.get(key, ()))

    def summary(self):
        with self._lock:
            snapshot = {k: list(v) for k, v in self._series.items()}
        return {k: summarise(v) for k, v in sorted(snapshot.items())}
