"""Temporary local perception of the team station: fixed-camera JPEGs analysed on the station itself.

This is one ``ObservationSource`` among others (``team_station.observations``).  It turns robot identification
plates (ArUco 4x4, 70 mm, 0.45 m high) into ``AnalysedObservation`` records, and reports as **observed** the table
points where such a plate would be visible to a camera that delivered a frame recently: inside the image with a
margin, in front of the camera, and large enough to be detected.  It does not model occlusion by other objects.

When analysed observations arrive from elsewhere (beacons, DISTRIBUTED-PERCEPTION-001), the station uses a
``PushSource`` instead and needs neither this module nor the JPEG stream.
Stones moved during the match are NOT perceived here: only robots are.
"""
from __future__ import annotations

import threading

from .observations import AnalysedObservation

ROBOT_RADIUS_M = 0.21              # circumscribed radius of the 280 x 300 mm chassis
PLATE_HEIGHT_M = 0.4503            # robot identification plate above the table
OWN_TAG = {"yellow": 6, "blue": 1}


class LatestFrame:
    """Background receiver keeping only the newest frame group (processing must never lag the match)."""

    def __init__(self, port):
        self.port, self.frame, self.received, self.error = port, None, 0, None
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="station-cameras")
        self._thread.start()

    def _run(self):
        from pami.link import station_frames
        while not self._stop.is_set():
            try:
                source = station_frames(self.port, timeout=2.0)
                for frame in source:
                    with self._lock:
                        self.frame, self.received = frame, self.received + 1
                    if self._stop.is_set():
                        break
                source.close()
            except (OSError, EOFError, ValueError) as exc:
                self.error = exc
                self._stop.wait(0.5)

    def take(self):
        with self._lock:
            frame, self.frame = self.frame, None
            return frame

    def close(self):
        self._stop.set()


class CameraCoverage:
    """Points where a robot plate would be seen by a camera that delivered a frame less than ``max_age_s`` ago."""

    def __init__(self, calibrations, height_m=PLATE_HEIGHT_M, tag_size_m=0.07, min_side_px=10.0, margin_px=8.0,
                 max_age_s=1.0):
        import numpy as np
        self.np = np
        self.height_m, self.tag_size_m, self.min_side_px = height_m, tag_size_m, min_side_px
        self.margin_px, self.max_age_s = margin_px, max_age_s
        self.cameras = {}
        for camera_id, calibration in calibrations.items():
            if calibration.parent_frame != "world":
                continue
            T = np.array(calibration.parent_from_optical, dtype=float)
            self.cameras[camera_id] = {
                "K": np.array(calibration.intrinsic_matrix, dtype=float),
                "dist": np.array(calibration.distortion_coefficients, dtype=float) if calibration.distortion_coefficients else None,
                "R": T[:3, :3].T, "t": -T[:3, :3].T @ T[:3, 3],          # world -> optical
                "size": (calibration.width, calibration.height)}
        self.last_frame_s: dict = {}

    def saw(self, camera_id, time_s):
        self.last_frame_s[camera_id] = max(time_s, self.last_frame_s.get(camera_id, time_s))

    def visible_by(self, camera_id, x, y):
        import cv2
        np, cam = self.np, self.cameras[camera_id]
        p = cam["R"] @ np.array([x, y, self.height_m]) + cam["t"]
        if p[2] <= 0.05:
            return False
        if self.tag_size_m * cam["K"][0, 0] / p[2] < self.min_side_px:
            return False
        rvec, _ = cv2.Rodrigues(cam["R"])
        pixel, _ = cv2.projectPoints(np.array([[x, y, self.height_m]]), rvec, cam["t"], cam["K"], cam["dist"])
        u, v = pixel.reshape(2)
        w, h = cam["size"]
        return self.margin_px <= u <= w - self.margin_px and self.margin_px <= v <= h - self.margin_px

    def observed(self, x, y, now_s):
        return any(now_s - self.last_frame_s.get(camera_id, -1e9) <= self.max_age_s and self.visible_by(camera_id, x, y)
                   for camera_id in self.cameras)


class RobotTracker:
    """Plates of both robots in one frame group -> observations (world frame)."""

    def __init__(self, team, calibrations):
        from autonomy.vision import BeaconLocalizer, MarkerDetector, ROBOT_TAG_SIZE_M
        self.team = team
        self.calibrations = calibrations
        self.detector = MarkerDetector()
        self.sizes = {1: ROBOT_TAG_SIZE_M, 6: ROBOT_TAG_SIZE_M}
        self.localizers = {marker: BeaconLocalizer(tag_id=marker, min_side_px=10.0, max_reprojection_px=3.0)
                           for marker in self.sizes}
        self.frames = 0

    def analyse(self, frame):
        """``frame``: camera_stream.Frame with one image per fixed camera.  Returns observations."""
        import cv2
        import numpy as np
        self.frames += 1
        out = []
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
                kind = "own_robot" if detection.marker_id == OWN_TAG[self.team] else "opponent_robot"
                out.append(AnalysedObservation(kind, estimate["x"], estimate["y"], frame.time_s, camera_id,
                                               radius_m=ROBOT_RADIUS_M, identity=f"aruco-{detection.marker_id}",
                                               sigma_m=float(estimate.get("sigma_xy", 0.0))))
        return out


class CameraTagSource:
    """``ObservationSource`` analysing the team's fixed-camera JPEG stream on the station."""
    name = "station_cameras"

    def __init__(self, team, calibrations, port=None, max_age_s=1.0):
        self.tracker = RobotTracker(team, calibrations)
        self._coverage = CameraCoverage(calibrations, max_age_s=max_age_s)
        self.feed = LatestFrame(port)
        self.observations = 0

    def poll(self, now_s):
        frame = self.feed.take()
        if frame is None:
            return []
        for camera_id in frame.jpeg:
            self._coverage.saw(camera_id, frame.time_s)
        found = self.tracker.analyse(frame)
        self.observations += len(found)
        return found

    def coverage(self):
        return self._coverage

    def describe(self, now_s):
        return {"source": self.name, "frames": self.feed.received, "observations": self.observations,
                "cameras_fresh": sorted(c for c, t in self._coverage.last_frame_s.items()
                                        if now_s - t <= self._coverage.max_age_s)}

    def close(self):
        self.feed.close()
