"""Image -> observations, for one fixed (world-mounted) camera.

The algorithms are those that previously ran inside the match controller (``autonomy.vision``): ArUco
DICT_4X4_50 detection with sub-pixel corners, IPPE square PnP with both solutions kept, ``BeaconLocalizer`` for the
70 mm horizontal robot plates and ``stone_hypotheses`` for the 80 mm stone markers.  Only the packaging changes:
the output is a list of contract ``Observation`` objects in the world frame, including the rejected detections
(``valid=False`` with a reason), so the robot can tell "seen but unusable" from "not seen".

The pipeline is used by the beacon process (distributed architecture) and, for the comparison runs only, inline
by the controller (``ControllerConfig.beacon_cameras``, the previous architecture).
"""
from __future__ import annotations

import math
import time

import cv2
import numpy as np

from autonomy.vision import (ROBOT_TAG_SIZE_M, STONE_MARKER_ID, STONE_MARKER_SIZE_M, BeaconLocalizer, MarkerDetector,
                             stone_hypotheses)

from .contract import Observation, isotropic_covariance

# Identification plates in the simulator (the real ones are assigned by the organisers: configurable).
DEFAULT_TAGS = {"yellow": 6, "blue": 1}


class BeaconPipeline:
    def __init__(self, team, calibration, *, own_marker=None, opponent_marker=None, detect_stones=False,
                 min_side_px=18.0, max_reprojection_px=1.5, camera_id=None, robot_method="plane", plane_model=None):
        if calibration.parent_frame != "world":
            raise ValueError("a beacon camera must be calibrated in the world frame")
        self.team = team
        self.calibration = calibration
        self.camera_id = camera_id or calibration.calibration_id
        other = "blue" if team == "yellow" else "yellow"
        self.own_marker = DEFAULT_TAGS[team] if own_marker is None else int(own_marker)
        self.opponent_marker = DEFAULT_TAGS[other] if opponent_marker is None else int(opponent_marker)
        self.detect_stones = detect_stones
        self.detector = MarkerDetector()
        self.localizers = {m: BeaconLocalizer(m, min_side_px=min_side_px, max_reprojection_px=max_reprojection_px)
                           for m in (self.own_marker, self.opponent_marker)}
        self.sizes = {self.own_marker: ROBOT_TAG_SIZE_M, self.opponent_marker: ROBOT_TAG_SIZE_M}
        if detect_stones:
            self.sizes[STONE_MARKER_ID] = STONE_MARKER_SIZE_M
        self.kinds = ["robot", "opponent_robot"] + (["stone"] if detect_stones else [])
        if robot_method not in ("pnp", "plane"):
            raise ValueError("robot_method must be 'pnp' or 'plane'")
        self.robot_method = robot_method
        self.plane = PlaneTagLocalizer(calibration, **(plane_model or {})) if robot_method == "plane" else None
        self.frames = 0
        self.processing_s = 0.0

    def decode(self, jpeg: bytes):
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)

    def process_jpeg(self, jpeg: bytes, time_s: float, frame_sequence: int, mask=None):
        """Decode and analyse one image.  ``mask`` (callable gray -> gray) injects occlusions in experiments."""
        t0 = time.perf_counter()
        gray = self.decode(jpeg)
        if gray is None:
            return []
        if mask is not None:
            gray = mask(gray)
        out = self.process_gray(gray, time_s, frame_sequence)
        self.processing_s += time.perf_counter() - t0
        return out

    def process_gray(self, gray, time_s, frame_sequence):
        self.frames += 1
        source = {"camera_id": self.camera_id, "calibration_id": self.calibration.calibration_id,
                  "frame_sequence": int(frame_sequence)}
        observations = []
        for k, det in enumerate(self.detector.detect(gray, self.calibration, self.sizes)):
            obs_id = f"{self.team}-{self.camera_id}:{frame_sequence}:{k}"
            if det.marker_id in self.localizers:
                observations.append(self._robot(det, time_s, source, obs_id))
            elif det.marker_id == STONE_MARKER_ID:
                o = self._stone(det, time_s, source, obs_id)
                if o is not None:
                    observations.append(o)
        return observations

    def _robot(self, det, time_s, source, obs_id):
        own = det.marker_id == self.own_marker
        loc = self.localizers[det.marker_id]
        fix = loc.estimate(det, self.calibration)
        if self.plane is not None and (fix is not None or loc.last_reason == "reprojection"):
            # Same detection and acceptance test on the image (size, PnP must find the upward solution); the
            # position comes from the known plate height instead of the PnP depth.
            fix = self.plane.estimate(det.corners) or fix
        identity = {"marker_id": det.marker_id, "team": self.team if own else ("blue" if self.team == "yellow" else "yellow"),
                    "label": "own_robot" if own else "opponent_robot"}
        kind = "robot" if own else "opponent_robot"
        center = det.corners.mean(axis=0)
        if fix is None:
            # Detected but not usable: position unknown (zeros) with an infinite-like covariance is not
            # representable in JSON, so the observation is flagged invalid and carries only the image evidence.
            return Observation(kind, time_s, [0.0, 0.0, 0.0], isotropic_covariance(0.0), None, 2 * math.pi, identity,
                               False, loc.last_reason or "rejected",
                               {"side_px": loc.last_side_px, "image_xy": [float(center[0]), float(center[1])]},
                               source, obs_id)
        return Observation(kind, time_s, [fix["x"], fix["y"], fix["z"]], isotropic_covariance(fix["sigma_xy"], fix["sigma_yaw"]),
                           fix["yaw"], 2 * math.pi, identity, True, "ok",
                           {"side_px": fix["side_px"], "reprojection_px": fix["reprojection_px"],
                            "image_xy": [float(center[0]), float(center[1])]}, source, obs_id)

    def _stone(self, det, time_s, source, obs_id):
        h = stone_hypotheses(det, self.calibration, self.camera_id, time_s)
        if h is None:
            return None
        ambiguous = h.face == "ambiguous"
        sigma = 0.01 + 0.01 * h.distance_m          # heuristic (documented), not a calibrated error model
        yaw = None if ambiguous or not math.isfinite(h.long_axis_yaw) else float(h.long_axis_yaw)
        return Observation("stone", time_s, [float(v) for v in h.center], isotropic_covariance(sigma, None if yaw is None else 0.1),
                           yaw, math.pi, {"marker_id": STONE_MARKER_ID, "label": "stone", "level": int(h.level), "face": h.face},
                           not ambiguous, "ambiguous" if ambiguous else "ok",
                           {"reprojection_px": float(h.reprojection_px), "ambiguity_ratio": float(min(h.ambiguity_ratio, 1e6)),
                            "distance_m": float(h.distance_m)}, source, obs_id)


def occlusion_mask(region):
    """Mask factory for experiments: ``region`` = (x0, y0, x1, y1) as fractions of the image, filled grey."""
    def apply(gray):
        h, w = gray.shape[:2]
        x0, y0, x1, y1 = region
        out = gray.copy()
        out[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)] = 40
        return out
    return apply


class PlaneTagLocalizer:
    """Robot plate pose from the known plate height (``ROBOT_TAG_HEIGHT_M``) instead of the PnP depth.

    The four corners are undistorted, back-projected and intersected with the horizontal plane z = h.  The
    centre and the heading (tag +Y = robot +X) follow directly.  Seen from a mast at a grazing angle, the PnP
    depth of a 70 mm tag is its weakest component; the plane intersection only depends on the pixel position
    and on the calibration.  The projected side length is checked against the tag size (plane assumption).

    Uncertainty (heuristic, documented): ``pixel_sigma_px`` of corner noise propagated through the plane
    intersection, plus ``height_sigma_m`` of plate-height error times the cotangent of the elevation, plus a
    ``floor_m`` for calibration error.  These are assumptions to be measured on the real table.
    """

    def __init__(self, calibration, tag_size_m=ROBOT_TAG_SIZE_M, height_m=None, pixel_sigma_px=0.5,
                 height_sigma_m=0.003, floor_m=0.004, size_tolerance=0.15):
        from autonomy.vision import ROBOT_TAG_HEIGHT_M, calibration_arrays
        self.K, self.dist, T = calibration_arrays(calibration)
        self.R, self.c = T[:3, :3], T[:3, 3]
        self.size = tag_size_m
        self.h = ROBOT_TAG_HEIGHT_M if height_m is None else height_m
        self.pixel_sigma_px, self.height_sigma_m, self.floor_m = pixel_sigma_px, height_sigma_m, floor_m
        self.size_tolerance = size_tolerance
        self.last_reason = ""

    def _ground(self, pixels, h=None):
        pts = cv2.undistortPoints(np.asarray(pixels, np.float64).reshape(-1, 1, 2), self.K, self.dist).reshape(-1, 2)
        rays = (self.R @ np.column_stack([pts, np.ones(len(pts))]).T).T
        h = self.h if h is None else h
        if np.any(rays[:, 2] >= -1e-9):
            return None
        s = (h - self.c[2]) / rays[:, 2]
        return self.c + rays * s[:, None]

    def estimate(self, corners):
        P = self._ground(corners)
        if P is None:
            self.last_reason = "above_horizon"
            return None
        sides = np.linalg.norm(np.roll(P, -1, axis=0) - P, axis=1)
        if np.any(np.abs(sides / self.size - 1.0) > self.size_tolerance):
            self.last_reason = "plane_size"
            return None
        center = P.mean(axis=0)
        forward = (P[0] + P[1]) / 2 - (P[3] + P[2]) / 2
        yaw = math.atan2(forward[1], forward[0])
        # Propagation: ground displacement per pixel at the tag centre, and per metre of height error.
        cpx = np.asarray(corners, np.float64).mean(axis=0)
        g0 = self._ground([cpx])
        gu = self._ground([cpx + [1.0, 0.0]])
        gv = self._ground([cpx + [0.0, 1.0]])
        per_px = max(np.linalg.norm(gu[0, :2] - g0[0, :2]), np.linalg.norm(gv[0, :2] - g0[0, :2]))
        gh = self._ground([cpx], self.h + 0.01)
        per_h = np.linalg.norm(gh[0, :2] - g0[0, :2]) / 0.01
        sigma_xy = math.sqrt((self.pixel_sigma_px / 2.0 * per_px) ** 2 + (self.height_sigma_m * per_h) ** 2 + self.floor_m ** 2)
        side_px = float(np.mean(np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)))
        sigma_yaw = math.atan2(self.pixel_sigma_px * per_px, self.size) + 0.01
        self.last_reason = ""
        return {"x": float(center[0]), "y": float(center[1]), "z": float(self.h), "yaw": yaw, "sigma_xy": sigma_xy,
                "sigma_yaw": sigma_yaw, "side_px": side_px, "reprojection_px": None, "method": "plane",
                "plane_side_m": [round(float(v), 4) for v in sides]}
