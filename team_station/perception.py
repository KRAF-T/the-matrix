"""Robots seen from the team's fixed cameras: identification plates (ArUco 4x4, 70 mm, 0.45 m high).

Each detection becomes an obstacle disc in the world frame.  Plates seen by several cameras are merged by
marker id, keeping the most recent estimate.  What a fixed camera cannot see (occlusion, out of view, tag too
small) is simply absent: the station must not treat "unseen" as "free" for long, hence ``max_age_s``.
Stones moved during the match are NOT perceived yet (TODO): only robots are.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .selection import Obstacle

ROBOT_RADIUS_M = 0.21              # circumscribed radius of the 280 x 300 mm chassis
OWN_TAG = {"yellow": 6, "blue": 1}


@dataclass
class Track:
    marker_id: int
    x: float
    y: float
    time_s: float
    camera_id: str


class RobotTracker:
    def __init__(self, team, calibrations, max_age_s=1.0):
        from autonomy.vision import BeaconLocalizer, MarkerDetector, ROBOT_TAG_SIZE_M
        self.team = team
        self.calibrations = calibrations
        self.max_age_s = max_age_s
        self.detector = MarkerDetector()
        self.sizes = {1: ROBOT_TAG_SIZE_M, 6: ROBOT_TAG_SIZE_M}
        self.localizers = {marker: BeaconLocalizer(tag_id=marker, min_side_px=10.0, max_reprojection_px=3.0)
                           for marker in self.sizes}
        self.tracks: dict[int, Track] = {}
        self.frames = 0

    def update(self, frame):
        """``frame``: camera_stream.Frame with one image per fixed camera."""
        import cv2
        import numpy as np
        self.frames += 1
        for camera_id, jpeg in frame.jpeg.items():
            calibration = self.calibrations.get(camera_id)
            if calibration is None or calibration.parent_frame != "world":
                continue
            gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue
            for detection in self.detector.detect(gray, calibration, self.sizes):
                estimate = self.localizers[detection.marker_id].estimate(detection, calibration)
                if estimate is None:
                    continue
                self.tracks[detection.marker_id] = Track(detection.marker_id, estimate["x"], estimate["y"],
                                                         frame.time_s, camera_id)

    def obstacles(self, now_s):
        out = []
        for track in self.tracks.values():
            if now_s - track.time_s > self.max_age_s:
                continue
            label = "own_robot" if track.marker_id == OWN_TAG[self.team] else "opponent_robot"
            out.append(Obstacle(track.x, track.y, ROBOT_RADIUS_M, label, track.time_s))
        return out

    def describe(self, now_s):
        return {("own" if m == OWN_TAG[self.team] else "opponent"): {"xy": [round(t.x, 3), round(t.y, 3)],
                                                                      "age_s": round(now_s - t.time_s, 3), "camera": t.camera_id}
                for m, t in self.tracks.items()}
