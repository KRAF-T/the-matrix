"""ArUco perception: detection, calibrated pose, frame transforms, stone hypotheses.

* Stone markers are ID 13 (DICT_4X4_50), 80 mm black square, centred on the four
  large faces of a 320 x 110 x 110 mm stone, 55 mm from its centre.  The ID is
  repeated on every face of every stone, so it is never used as an identity:
  stones are hypotheses built from geometry only.
* Robot identification plates (ID 6 yellow / ID 1 blue in the simulation, 70 mm,
  horizontal, 0.4503 m above the base) are used by ``BeaconLocalizer`` from
  world-mounted cameras, when their resolution allows it.
* Square-marker PnP has a two-fold ambiguity.  Both IPPE solutions are kept and
  a hypothesis is accepted only if exactly one solution is consistent with the
  known face orientations (vertical side face or horizontal top face) and its
  reprojection error is clearly better.  Otherwise the observation is reported
  as ``face="ambiguous"``: it still says that a marker exists at that height
  (presence/level, used to know which stone is on top of a stack), but it is
  never used for a stone pose or for gripper alignment.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

STONE_MARKER_ID = 13
STONE_MARKER_SIZE_M = 0.080
STONE_FACE_OFFSET_M = 0.0552
ROBOT_TAG_SIZE_M = 0.070
ROBOT_TAG_HEIGHT_M = 0.4503
LEVEL_Z = (0.055, 0.165, 0.275)


def calibration_arrays(calibration):
    K = np.array(calibration.intrinsic_matrix, dtype=np.float64)
    dist = np.array(calibration.distortion_coefficients, dtype=np.float64) if calibration.distortion_coefficients else None
    T = np.array(calibration.parent_from_optical, dtype=np.float64)
    return K, dist, T


@dataclass
class MarkerDetection:
    marker_id: int
    corners: np.ndarray            # (4, 2) pixels, ArUco order TL, TR, BR, BL
    candidates: list               # [(R (3x3) optical_from_marker, t (3,), reprojection_px)]


@dataclass
class StoneObservation:
    """A stone hypothesis from one marker, in the parent frame of the camera."""
    camera_id: str
    time_s: float
    frame: str                     # "robot_base" or "world"
    center: np.ndarray             # stone centre (3,)
    long_axis_yaw: float           # yaw of the 320 mm axis, modulo pi
    face: str                      # "side" or "top"
    level: int                     # 1..3 estimated from height, 0 if not observable
    normal: np.ndarray             # outward face normal (3,)
    distance_m: float
    reprojection_px: float
    ambiguity_ratio: float
    corners: np.ndarray = field(repr=False, default=None)


@dataclass
class VisionStats:
    frames: int = 0
    detections: int = 0
    accepted: int = 0
    ambiguous: int = 0
    rejected_geometry: int = 0
    decode_s: float = 0.0
    detect_s: float = 0.0


class MarkerDetector:
    def __init__(self):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)
        self.stats = VisionStats()

    def decode(self, frame):
        t0 = time.perf_counter()
        img = cv2.imdecode(np.frombuffer(frame.image, np.uint8), cv2.IMREAD_GRAYSCALE)
        self.stats.decode_s += time.perf_counter() - t0
        return img

    def detect(self, gray, calibration, sizes: dict[int, float]) -> list[MarkerDetection]:
        t0 = time.perf_counter()
        corners, ids, _ = self.detector.detectMarkers(gray)
        out = []
        if ids is not None:
            K, dist, _ = calibration_arrays(calibration)
            for c, i in zip(corners, ids.ravel()):
                i = int(i)
                if i not in sizes:
                    continue
                pts = c.reshape(4, 2).astype(np.float64)
                out.append(MarkerDetection(i, pts, square_pose_candidates(pts, sizes[i], K, dist)))
        self.stats.frames += 1
        self.stats.detections += len(out)
        self.stats.detect_s += time.perf_counter() - t0
        return out


def square_pose_candidates(corners, size, K, dist):
    h = size / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    try:
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, corners, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        return []
    result = []
    for k in range(n):
        R, _ = cv2.Rodrigues(rvecs[k])
        result.append((R, tvecs[k].reshape(3), float(np.ravel(errs[k])[0]) if errs is not None else float("nan")))
    result.sort(key=lambda c: c[2])
    return result


def t_of(detection):
    return detection.candidates[0][1]


def _transform(T, R, t):
    return T[:3, :3] @ R, T[:3, :3] @ t + T[:3, 3]


def stone_hypotheses(detection: MarkerDetection, calibration, camera_id, time_s,
                     max_reprojection_px=2.0, min_ambiguity_ratio=1.5, stats: VisionStats | None = None):
    """Turn one ID-13 detection into at most one stone observation (parent frame)."""
    _, _, T = calibration_arrays(calibration)
    cam_origin = T[:3, 3]
    consistent = []
    for R, t, err in detection.candidates:
        Rp, tp = _transform(T, R, t)
        normal = Rp[:, 2]
        if np.dot(normal, cam_origin - tp) < 0:
            normal = -normal
        if abs(normal[2]) < 0.35:
            face = "side"
        elif normal[2] > 0.85:
            face = "top"
        else:
            continue
        consistent.append((err, face, Rp, tp, normal))
    if not consistent:
        if stats:
            stats.rejected_geometry += 1
        return None
    errs = [c[2] for c in detection.candidates]
    ratio = (errs[1] / max(errs[0], 1e-6)) if len(errs) > 1 else float("inf")
    best = consistent[0]
    if len(consistent) > 1 and ratio < min_ambiguity_ratio and consistent[1][1] == best[1]:
        alt_n = consistent[1][4]
        if np.degrees(np.arccos(np.clip(np.dot(best[4], alt_n), -1, 1))) > 8.0:
            # Two plausible orientations that the image cannot separate.  The marker
            # position (hence the stone level) is still well determined, so keep a
            # presence-only observation; it is never used for pose or alignment.
            if stats:
                stats.ambiguous += 1
            tp = 0.5 * (best[3] + consistent[1][3])
            n_mean = best[4] + alt_n
            n_mean = n_mean / max(np.linalg.norm(n_mean), 1e-9)
            center = tp - STONE_FACE_OFFSET_M * n_mean
            level = int(np.argmin([abs(center[2] - lz) for lz in LEVEL_Z])) + 1
            return StoneObservation(camera_id, time_s, calibration.parent_frame, center, float("nan"), "ambiguous",
                                    level, n_mean, float(np.linalg.norm(t_of(detection))), best[0], ratio, detection.corners)
    err, face, Rp, tp, normal = best
    if err > max_reprojection_px:
        if stats:
            stats.rejected_geometry += 1
        return None
    center = tp - STONE_FACE_OFFSET_M * normal
    if face == "side":
        # Long axis is horizontal and perpendicular to the face normal.
        long_yaw = math.atan2(normal[1], normal[0]) + math.pi / 2
        z = center[2]
        level = int(np.argmin([abs(z - lz) for lz in LEVEL_Z])) + 1 if min(abs(z - lz) for lz in LEVEL_Z) < 0.03 else 0
    else:
        # Marker x axis of the printed tag runs along the stone's long axis.
        axis = Rp[:, 0]
        long_yaw = math.atan2(axis[1], axis[0])
        level = int(np.argmin([abs(center[2] - lz) for lz in LEVEL_Z])) + 1
    long_yaw = math.atan2(math.sin(2 * long_yaw), math.cos(2 * long_yaw)) / 2  # modulo pi
    if stats:
        stats.accepted += 1
    return StoneObservation(camera_id, time_s, calibration.parent_frame, center, long_yaw, face, level, normal,
                            float(np.linalg.norm(tp - cam_origin)), err, ratio, detection.corners)


@dataclass
class StoneColumn:
    """Observations grouped by horizontal position (a quarry stack or a single stone)."""
    center_xy: np.ndarray
    observations: list

    @property
    def top_level(self):
        return max((o.level for o in self.observations), default=0)

    def top(self):
        """Observations of the highest level seen (any face, including presence-only)."""
        lvl = self.top_level
        return [o for o in self.observations if o.level == lvl]


def group_columns(observations, radius=0.07):
    """Associate repeated-ID observations by geometry, never by identity."""
    columns: list[StoneColumn] = []
    for o in observations:
        xy = o.center[:2]
        for col in columns:
            if np.linalg.norm(col.center_xy - xy) < radius:
                col.observations.append(o)
                col.center_xy = np.mean([q.center[:2] for q in col.observations], axis=0)
                break
        else:
            columns.append(StoneColumn(xy.copy(), [o]))
    return columns


def robust_stone_estimate(observations):
    """Median position/orientation of side-face observations of one stone."""
    side = [o for o in observations if o.face == "side"]
    if not side:
        return None
    c = np.median(np.array([o.center for o in side]), axis=0)
    # Orientation modulo pi: average doubled angles.
    ang = np.array([o.long_axis_yaw for o in side])
    yaw = math.atan2(np.median(np.sin(2 * ang)), np.median(np.cos(2 * ang))) / 2
    normals = np.array([o.normal for o in side])
    n = np.median(normals, axis=0)
    spread = float(np.max(np.linalg.norm(np.array([o.center for o in side]) - c, axis=1))) if len(side) > 1 else 0.0
    return {"center": c, "long_axis_yaw": yaw, "normal": n / max(np.linalg.norm(n), 1e-9),
            "count": len(side), "spread_m": spread, "level": int(np.median([o.level for o in side]))}


class BeaconLocalizer:
    """Absolute robot pose from a world-mounted camera seeing our identification plate.

    The plate is horizontal; the printed tag's +Y axis points along robot +X.  An
    estimate is accepted only when the tag is large enough in the image and the
    PnP solution is unambiguous; otherwise it is ignored (no false fix is better
    than a wrong one).
    """

    def __init__(self, tag_id=6, min_side_px=18.0, max_reprojection_px=1.5):
        self.tag_id = tag_id
        self.min_side_px = min_side_px
        self.max_reprojection_px = max_reprojection_px
        self.attempts = 0
        self.accepted = 0
        self.last_reason = ""          # why the last estimate() returned None (beacons report it)
        self.last_side_px = None
        self.rejected = {"frame_or_id": 0, "too_small": 0, "orientation_or_reprojection": 0}

    def estimate(self, detection: MarkerDetection, calibration):
        self.last_reason, self.last_side_px = "", None
        if detection.marker_id != self.tag_id or calibration.parent_frame != "world":
            self.last_reason = "not_applicable"
            self.rejected["frame_or_id"] += 1
            return None
        self.attempts += 1
        side = float(np.mean(np.linalg.norm(np.roll(detection.corners, -1, axis=0) - detection.corners, axis=1)))
        self.last_side_px = side
        if side < self.min_side_px:
            self.last_reason = "too_small"
            self.rejected["too_small"] += 1
            return None
        _, _, T = calibration_arrays(calibration)
        best = None
        for R, t, err in detection.candidates:
            Rw, tw = _transform(T, R, t)
            if Rw[2, 2] < 0.95:          # tag normal must point up
                continue
            if best is None or err < best[2]:
                best = (Rw, tw, err)
        if best is None or best[2] > self.max_reprojection_px:
            self.last_reason = "no_upward_solution" if best is None else "reprojection"
            self.rejected["orientation_or_reprojection"] += 1
            return None
        Rw, tw, err = best
        forward = Rw[:, 1]
        yaw = math.atan2(forward[1], forward[0])
        # Uncertainty grows with distance / pixel size (heuristic, documented).
        dist = float(np.linalg.norm(tw - T[:3, 3]))
        sigma_xy = 0.004 + 0.4 * dist / max(side, 1.0) * 0.02
        sigma_yaw = 0.02 + 2.0 / side
        self.accepted += 1
        return {"x": float(tw[0]), "y": float(tw[1]), "z": float(tw[2]), "yaw": yaw,
                "sigma_xy": sigma_xy, "sigma_yaw": sigma_yaw, "side_px": side, "reprojection_px": err}


def view_obstructed(gray, threshold_std=6.0):
    """True when the central part of the image has almost no texture.

    Something close to the lens (an object, a hand, another robot, a deliberate
    occlusion) shows up as a large uniform region.  The central band is where the
    stones sit in every observation pose, so it is never uniform in normal use.
    """
    h, w = gray.shape[:2]
    roi = gray[int(h * 0.3):int(h * 0.9), int(w * 0.3):int(w * 0.7)]
    return float(roi.std()) < threshold_std
