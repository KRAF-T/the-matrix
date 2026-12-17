"""Explicit age policy for live sensor consumers; never used by offline replay."""
import time


class FreshSensorSource:
    def __init__(self, source, max_age_s, *, clock_offset_s=0.0, now=time.monotonic):
        if max_age_s < 0:
            raise ValueError('maximum age must be nonnegative')
        self.source = source
        self.max_age_s = max_age_s
        self.clock_offset_s = clock_offset_s
        self.now = now
        self.stale = 0
        self.missing_timestamp = 0
        self.delivered = 0

    def measurements(self):
        for item in self.source.measurements():
            stamp = item.metadata.acquisition_monotonic_us
            if stamp is None:
                self.missing_timestamp += 1
                continue
            if self.now() - (stamp / 1e6 + self.clock_offset_s) > self.max_age_s:
                self.stale += 1
                continue
            self.delivered += 1
            yield item

    def close(self):
        self.source.close()
