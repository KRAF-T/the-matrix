"""Team-station source fed by the team's beacon computers (DISTRIBUTED-PERCEPTION-001), without any video.

The beacons publish ``beacon-observation/2`` batches (UDP, authenticated with the team key).  The supervisor
gives the station its own consumer address of that radio (``MATRIX_STATION_BEACON_PORT``) and the team key
(``MATRIX_STATION_BEACON_KEY``, hex); the station opens an ``ObservationReceiver`` on it (sequence and restart
handling, team check) and maps:

* each valid observation to an ``AnalysedObservation`` (robot of our team -> ``own_robot``, of the other team ->
  ``opponent_robot``, stones and other kinds unchanged);
* each beacon's coverage grid (cell 0 not visible, 1 visible, 2 occluded at plate height) to a ``Coverage``: a
  grid is used while the frame it describes is younger than ``coverage_max_age_s`` (match time), so a silent,
  rebooting or disconnected beacon stops making anything visible.  Batches without a grid
  (``coverage_every_s``) keep the previous grid, still subject to that age limit.
"""
from __future__ import annotations

import threading

from beacons.contract import CELL_OCCLUDED, CELL_VISIBLE, coverage_cell
from beacons.receiver import ObservationReceiver

from .observations import OCCLUDED, UNKNOWN, VISIBLE, AnalysedObservation, station_kind


class BeaconCoverage:
    def __init__(self, max_age_s):
        self.max_age_s = max_age_s
        self.grids = {}                  # beacon id -> (grid, time of the frame it describes)
        self.lock = threading.Lock()

    def update(self, beacon_id, grid, frame_time_s):
        with self.lock:
            self.grids[beacon_id] = (grid, frame_time_s)

    def state(self, x, y, now_s):
        result = UNKNOWN
        with self.lock:
            grids = list(self.grids.values())
        for grid, t in grids:
            if t is None or now_s - t > self.max_age_s:
                continue
            cell = coverage_cell(grid, x, y)
            if cell == CELL_VISIBLE:
                return VISIBLE
            if cell == CELL_OCCLUDED:
                result = OCCLUDED
        return result

    def observed(self, x, y, now_s):
        return self.state(x, y, now_s) == VISIBLE

    def fresh(self, now_s):
        with self.lock:
            return sorted(b for b, (_, t) in self.grids.items() if t is not None and now_s - t <= self.max_age_s)


class BeaconSource:
    name = "beacons"

    def __init__(self, team, key: bytes, port: int, coverage_max_age_s=1.0, receiver=None):
        self.team = team
        self.receiver = receiver or ObservationReceiver(team, key, bind=("127.0.0.1", port), name="station").start()
        self._coverage = BeaconCoverage(coverage_max_age_s)
        self.batches = 0
        self.observations = 0
        self.dropped = 0

    def poll(self, now_s):
        out = []
        for batch in self.receiver.drain():
            self.batches += 1
            self.dropped += batch.dropped
            if batch.coverage is not None:
                frame_time = (batch.analysed or {}).get("last_time_s", batch.status.last_frame_time_s)
                self._coverage.update(batch.beacon_id, batch.coverage, frame_time)
            for o in batch.observations:
                if not o.valid or o.position_m is None:
                    continue
                out.append(AnalysedObservation(station_kind(o.kind, o.identity, self.team), float(o.position_m[0]),
                                               float(o.position_m[1]), o.acquisition_time_s, batch.beacon_id,
                                               identity=o.identity.get("object_id"), sigma_m=o.sigma_xy))
        self.observations += len(out)
        return out

    def coverage(self):
        return self._coverage

    def describe(self, now_s):
        summary = self.receiver.summary()
        return {"source": self.name, "batches": self.batches, "observations": self.observations,
                "dropped_by_beacons": self.dropped, "fresh_coverage": self._coverage.fresh(now_s),
                "restarts": summary["restarts"], "sequence_gaps": summary["sequence_gaps"],
                "kbps": summary["kbps"]}

    def close(self):
        self.receiver.close()
