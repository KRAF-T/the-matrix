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

from autonomy.vision import (ROBOT_TAG_SIZE_M, STONE_MARKER_ID, STONE_MARKER_SIZE_M, BeaconLocalizer, MarkerDetection,
                             MarkerDetector, calibration_arrays, square_pose_candidates, stone_hypotheses)

from .contract import (CELL_NOT_VISIBLE, CELL_OCCLUDED, CELL_VISIBLE, Observation, isotropic_covariance, rle,
                       robot_identity)

# Identification plates in the simulator, marker id -> team owning the robot (the real ones are assigned by the
# organisers: configurable).  Identities are absolute: the beacon's own team does not change them.
DEFAULT_ROBOT_MARKERS = {6: "yellow", 1: "blue"}
TABLE_X, TABLE_Y = (-1.0, 1.0), (-1.5, 1.5)


class BeaconPipeline:
    """One fixed camera: image -> observations (world frame) + coverage grid.

    ``detection`` (resolution study, see ``beacons/resolution_study.py``):
      * ``scale`` < 1: detect on a downsampled image (``INTER_AREA``), then **confirm** each marker at full
        resolution: it is detected again in a small full-resolution window around it, and those corners are
        used; a marker not found again (a wrong quadrilateral of the reduced image) is reported invalid
        (``rejected``);
      * ``decode_reduced``: 2, 4 or 8 to let the JPEG decoder produce the reduced image directly (simulation input
        only: a camera module delivers raw frames);
      * ``roi``: ``{"enabled", "margin_px", "full_scan_every"}``: between full scans, detect only in windows around
        the markers found in the previous frame;
      * ``min_side_px`` (default 16): when the searched image is reduced (``scale`` < 1 or ``decode_reduced`` > 1),
        a marker whose side **in that reduced image** is smaller is reported invalid (``too_small``) instead of
        localised.  The resolution study found positions wrong by 2.5 to 20 cm for markers of about 14 px or less
        in the reduced image, which the other checks (projected size, reprojection, upward normal) let through.
        ``decode_reduced`` has no full-resolution image to confirm with: only this threshold protects it.
    """

    def __init__(self, team, calibration, *, robot_markers=None, detect_stones=False, min_side_px=18.0,
                 max_reprojection_px=1.5, camera_id=None, robot_method="plane", plane_model=None, detection=None,
                 coverage=None):
        if calibration.parent_frame != "world":
            raise ValueError("a beacon camera must be calibrated in the world frame")
        self.team = team
        self.calibration = calibration
        self.camera_id = camera_id or calibration.calibration_id
        self.robot_markers = {int(k): v for k, v in (robot_markers or DEFAULT_ROBOT_MARKERS).items()}
        self.detect_stones = detect_stones
        self.detector = MarkerDetector()
        self.localizers = {m: BeaconLocalizer(m, min_side_px=min_side_px, max_reprojection_px=max_reprojection_px)
                           for m in self.robot_markers}
        self.sizes = {m: ROBOT_TAG_SIZE_M for m in self.robot_markers}
        if detect_stones:
            self.sizes[STONE_MARKER_ID] = STONE_MARKER_SIZE_M
        self.kinds = ["robot"] + (["stone"] if detect_stones else [])
        if robot_method not in ("pnp", "plane"):
            raise ValueError("robot_method must be 'pnp' or 'plane'")
        self.robot_method = robot_method
        self.plane = PlaneTagLocalizer(calibration, **(plane_model or {})) if robot_method == "plane" else None
        self.detection = {"scale": 1.0, "decode_reduced": 1, "min_side_px": 16.0,
                          "roi": {"enabled": False, "margin_px": 120, "full_scan_every": 10}, **(detection or {})}
        unknown = set(self.detection) - {"scale", "decode_reduced", "min_side_px", "roi"}
        if unknown:
            raise ValueError(f"unknown detection options: {sorted(unknown)}")
        self.rejected_reduced = 0
        self.rejected_unconfirmed = 0
        self.coverage_model = CoverageModel(calibration, min_side_px=min_side_px, **(coverage or {}))
        self.K, self.dist, _ = calibration_arrays(calibration)
        self.frames = 0
        self.processing_s = 0.0
        self.timing = {"decode_s": 0.0, "detect_s": 0.0, "pose_s": 0.0, "coverage_s": 0.0}
        self.roi_boxes = []
        self.full_scans = 0
        self.last_coverage = None

    # ------------------------------------------------------------------ image input
    def decode(self, jpeg: bytes):
        reduced = int(self.detection.get("decode_reduced", 1))
        flag = {1: cv2.IMREAD_GRAYSCALE, 2: cv2.IMREAD_REDUCED_GRAYSCALE_2, 4: cv2.IMREAD_REDUCED_GRAYSCALE_4,
                8: cv2.IMREAD_REDUCED_GRAYSCALE_8}.get(reduced)
        if flag is None:
            raise ValueError("decode_reduced must be 1, 2, 4 or 8")
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), flag)

    def process_jpeg(self, jpeg: bytes, time_s: float, frame_sequence: int, mask=None, mask_region=None):
        """Decode and analyse one image.  ``mask`` (callable gray -> gray) injects occlusions in experiments;
        ``mask_region`` (fractions of the image) is then reported as occluded in the coverage."""
        t0 = time.perf_counter()
        gray = self.decode(jpeg)
        self.timing["decode_s"] += time.perf_counter() - t0
        if gray is None:
            return []
        if mask is not None:
            gray = mask(gray)
        out = self.process_gray(gray, time_s, frame_sequence, mask_region=mask_region)
        self.processing_s += time.perf_counter() - t0
        return out

    # ------------------------------------------------------------------ detection
    @staticmethod
    def _side(pts):
        return float(np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)]))

    def _detect_in(self, image, scale, offset=(0.0, 0.0)):
        """Raw ArUco detection on ``image`` (possibly reduced by ``scale``).

        Returns ``(marker_id, corners in the input image's pixels, side in the searched image)``."""
        corners, ids, _ = self.detector.detector.detectMarkers(image)
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.ravel()):
            if int(i) in self.sizes:
                raw = c.reshape(4, 2).astype(np.float64)
                out.append((int(i), raw / scale + np.asarray(offset), self._side(raw)))
        return out

    def _confirm(self, gray, marker, pts):
        """Detect ``marker`` again at full resolution around ``pts``; its full-resolution corners, or None."""
        h, w = gray.shape[:2]
        side = self._side(pts)
        margin = max(8.0, 0.6 * side)
        xa, ya = max(0, int(pts[:, 0].min() - margin)), max(0, int(pts[:, 1].min() - margin))
        xb, yb = min(w, int(pts[:, 0].max() + margin) + 1), min(h, int(pts[:, 1].max() + margin) + 1)
        if xb - xa < 8 or yb - ya < 8:
            return None
        centre = pts.mean(axis=0)
        best = None
        for i, full, _ in self._detect_in(gray[ya:yb, xa:xb], 1.0, (xa, ya)):
            d = float(np.linalg.norm(full.mean(axis=0) - centre))
            if i == marker and d < 0.5 * side and (best is None or d < best[0]):
                best = (d, full)
        return None if best is None else best[1]

    def detect(self, gray):
        """[(marker_id, corners at calibration resolution, side in the searched image)] with the configured
        downsampling / ROI strategy."""
        cfg = self.detection
        reduced = int(cfg.get("decode_reduced", 1))
        scale = float(cfg.get("scale", 1.0))
        roi = cfg.get("roi") or {}
        h, w = gray.shape[:2]
        found = []
        full = (not roi.get("enabled") or not self.roi_boxes
                or self.frames % max(1, int(roi.get("full_scan_every", 10))) == 0)
        if full:
            self.full_scans += 1
            image = gray if scale >= 1.0 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            found = self._detect_in(image, scale)
            if scale < 1.0:
                # Corners of the reduced image are only a hint: confirmed (or not) at full resolution.
                found = [(i, full if full is not None else pts, side if full is not None else -1.0)
                         for i, pts, side in found for full in [self._confirm(gray, i, pts)]]
        else:
            margin = int(roi.get("margin_px", 120)) / reduced
            for x0, y0, x1, y1 in self.roi_boxes:
                xa, ya = max(0, int(x0 - margin)), max(0, int(y0 - margin))
                xb, yb = min(w, int(x1 + margin)), min(h, int(y1 + margin))
                if xb - xa < 8 or yb - ya < 8:
                    continue
                found += self._detect_in(gray[ya:yb, xa:xb], 1.0, (xa, ya))
            seen = {}
            for i, pts, side in found:                # overlapping windows may find a marker twice
                seen.setdefault((i, int(pts[:, 0].mean() // 4), int(pts[:, 1].mean() // 4)), (i, pts, side))
            found = list(seen.values())
        self.roi_boxes = [(pts[:, 0].min(), pts[:, 1].min(), pts[:, 0].max(), pts[:, 1].max()) for _, pts, _ in found]
        # Back to the calibration's pixel grid when the decoder reduced the image.
        return [(i, pts * reduced + (reduced - 1) / 2.0, side) for i, pts, side in found] if reduced > 1 else found

    def reduced_search(self):
        """True when markers are searched in an image smaller than the calibration's."""
        cfg = self.detection
        return int(cfg.get("decode_reduced", 1)) > 1 or float(cfg.get("scale", 1.0)) < 1.0

    def process_gray(self, gray, time_s, frame_sequence, mask_region=None):
        self.frames += 1
        source = {"camera_id": self.camera_id, "calibration_id": self.calibration.calibration_id,
                  "frame_sequence": int(frame_sequence)}
        t0 = time.perf_counter()
        detections = self.detect(gray)
        t1 = time.perf_counter()
        observations = []
        min_side = float(self.detection.get("min_side_px", 14.0))
        reduced = self.reduced_search()
        for k, (marker, pts, searched_side) in enumerate(detections):
            obs_id = f"{self.team}-{self.camera_id}:{frame_sequence}:{k}"
            if searched_side < 0:
                # Found in the reduced image, not confirmed at full resolution: not localised.
                self.rejected_unconfirmed += 1
                if marker in self.localizers:
                    observations.append(self._too_small_reduced(marker, pts, searched_side, time_s, source, obs_id,
                                                                "rejected"))
                continue
            if reduced and searched_side < min_side:
                # Too small where it was found: its corners are not reliable enough to localise it.
                self.rejected_reduced += 1
                if marker in self.localizers:
                    observations.append(self._too_small_reduced(marker, pts, searched_side, time_s, source, obs_id))
                continue
            det = MarkerDetection(marker, pts, square_pose_candidates(pts, self.sizes[marker], self.K, self.dist))
            if marker in self.localizers:
                observations.append(self._robot(det, time_s, source, obs_id))
            elif marker == STONE_MARKER_ID:
                o = self._stone(det, time_s, source, obs_id)
                if o is not None:
                    observations.append(o)
        t2 = time.perf_counter()
        occluders = [(o.position_m[0], o.position_m[1]) for o in observations if o.valid and o.kind == "robot"]
        self.last_coverage = self.coverage_model.grid(occluders, mask_region)
        t3 = time.perf_counter()
        self.timing["detect_s"] += t1 - t0
        self.timing["pose_s"] += t2 - t1
        self.timing["coverage_s"] += t3 - t2
        return observations

    def _too_small_reduced(self, marker, pts, searched_side, time_s, source, obs_id, validity="too_small"):
        center = pts.mean(axis=0)
        return Observation("robot", time_s, None, isotropic_covariance(0.0), None, 2 * math.pi,
                           robot_identity(self.robot_markers[marker], marker), False, validity,
                           {"side_px": self._side(pts), "detect_side_px": round(max(searched_side, 0.0), 2),
                            "image_xy": [float(center[0]), float(center[1])]}, source, obs_id)

    def _robot(self, det, time_s, source, obs_id):
        loc = self.localizers[det.marker_id]
        fix = loc.estimate(det, self.calibration)
        if self.plane is not None and (fix is not None or loc.last_reason == "reprojection"):
            # Same detection and acceptance test on the image (size, PnP must find the upward solution); the
            # position comes from the known plate height instead of the PnP depth.
            fix = self.plane.estimate(det.corners) or fix
        identity = robot_identity(self.robot_markers[det.marker_id], det.marker_id)
        center = det.corners.mean(axis=0)
        if fix is None:
            # Detected but not usable: no position; the image evidence stays in ``quality``.
            return Observation("robot", time_s, None, isotropic_covariance(0.0), None, 2 * math.pi, identity,
                               False, loc.last_reason or "rejected",
                               {"side_px": loc.last_side_px, "image_xy": [float(center[0]), float(center[1])]},
                               source, obs_id)
        return Observation("robot", time_s, [fix["x"], fix["y"], fix["z"]], isotropic_covariance(fix["sigma_xy"], fix["sigma_yaw"]),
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
        identity = {"object_id": None, "team": None, "marker": {"family": "aruco_4x4_50", "id": STONE_MARKER_ID},
                    "level": int(h.level), "face": h.face}
        return Observation("stone", time_s, None if ambiguous else [float(v) for v in h.center],
                           isotropic_covariance(sigma, None if yaw is None else 0.1), yaw, math.pi, identity,
                           not ambiguous, "ambiguous" if ambiguous else "ok",
                           {"reprojection_px": float(h.reprojection_px), "ambiguity_ratio": float(min(h.ambiguity_ratio, 1e6)),
                            "distance_m": float(h.distance_m)}, source, obs_id)


class CoverageModel:
    """Which table cells this camera can see at ``height_m``, and which are hidden right now.

    Static part, computed once from the calibration: a cell is visible when its centre at ``height_m`` projects
    inside the image (``margin_px``) in front of the camera, close enough for a plate to measure ``min_side_px``.
    Dynamic part, per frame: cells behind a detected robot (cylinder ``occluder_radius_m`` × ``occluder_height_m``
    seen from the camera) and cells whose projection falls in a masked part of the image are *occluded*; the
    cells of the detected robots themselves stay visible (they are observed, occupied).
    """

    def __init__(self, calibration, cell_m=0.05, height_m=None, min_side_px=18.0, margin_px=8.0, tag_size_m=None,
                 occluder_radius_m=0.21, occluder_height_m=0.5):
        from autonomy.vision import ROBOT_TAG_HEIGHT_M
        self.cell_m = cell_m
        self.height_m = ROBOT_TAG_HEIGHT_M if height_m is None else height_m
        self.occluder_radius_m, self.occluder_height_m = occluder_radius_m, occluder_height_m
        self.nx = int(round((TABLE_X[1] - TABLE_X[0]) / cell_m))
        self.ny = int(round((TABLE_Y[1] - TABLE_Y[0]) / cell_m))
        xs = TABLE_X[0] + (np.arange(self.nx) + 0.5) * cell_m
        ys = TABLE_Y[0] + (np.arange(self.ny) + 0.5) * cell_m
        gx, gy = np.meshgrid(xs, ys)                         # row-major, y outer
        self.points = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, self.height_m)])
        K, dist, T = calibration_arrays(calibration)
        R, c = T[:3, :3], T[:3, 3]
        self.camera = c
        cam = (R.T @ (self.points - c).T).T                  # optical frame
        in_front = cam[:, 2] > 0.05
        rvec, _ = cv2.Rodrigues(R.T)
        pixels, _ = cv2.projectPoints(self.points, rvec, -R.T @ c, K, dist)
        self.pixels = pixels.reshape(-1, 2)
        w, h = calibration.width, calibration.height
        inside = ((self.pixels[:, 0] >= margin_px) & (self.pixels[:, 0] <= w - margin_px)
                  & (self.pixels[:, 1] >= margin_px) & (self.pixels[:, 1] <= h - margin_px))
        size = (tag_size_m or ROBOT_TAG_SIZE_M) * K[0, 0] / np.maximum(cam[:, 2], 1e-6)
        self.visible = in_front & inside & (size >= min_side_px)
        self.size = (w, h)

    def grid(self, occluders=(), mask_region=None):
        cells = np.where(self.visible, CELL_VISIBLE, CELL_NOT_VISIBLE).astype(np.int8)
        if mask_region is not None:
            x0, y0, x1, y1 = mask_region
            w, h = self.size
            u, v = self.pixels[:, 0] / w, self.pixels[:, 1] / h
            hidden = self.visible & (u >= x0) & (u <= x1) & (v >= y0) & (v <= y1)
            cells[hidden] = CELL_OCCLUDED
        if occluders:
            P, C = self.points, self.camera
            d = P - C
            dxy2 = np.maximum(d[:, 0] ** 2 + d[:, 1] ** 2, 1e-12)
            r = self.occluder_radius_m
            length = np.sqrt(dxy2)
            for ox, oy in occluders:
                # Horizontal closest approach of the ray to the cylinder axis, then the part of the ray inside the
                # cylinder [s_in, s_out]; the ray is hidden if it is below the top anywhere there (lowest at an end).
                s = ((ox - C[0]) * d[:, 0] + (oy - C[1]) * d[:, 1]) / dxy2
                px, py = C[0] + s * d[:, 0], C[1] + s * d[:, 1]
                gap2 = (px - ox) ** 2 + (py - oy) ** 2
                inside = gap2 < r * r
                half = np.sqrt(np.maximum(r * r - gap2, 0.0)) / length
                s_in, s_out = np.clip(s - half, 0.0, 1.0), np.clip(s + half, 0.0, 1.0)
                z_low = np.minimum(C[2] + s_in * d[:, 2], C[2] + s_out * d[:, 2])
                own = np.hypot(P[:, 0] - ox, P[:, 1] - oy) < r
                hidden = self.visible & inside & (s_out > s_in) & (z_low < self.occluder_height_m) & ~own
                cells[hidden] = CELL_OCCLUDED
        return {"cell_m": self.cell_m, "x0": TABLE_X[0], "y0": TABLE_Y[0], "nx": self.nx, "ny": self.ny,
                "height_m": round(self.height_m, 4), "rle": rle(cells.tolist())}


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
