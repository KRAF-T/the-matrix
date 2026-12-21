"""Beacon detection cost and quality from 1 MP to the 16 MP of the Arducam Hawkeye, with downsampling and ROIs.

    python -m beacons.resolution_study [--calibration runs/.../central_calibration.json] [--frames 12]
                                       [--out docs/validation/distributed-perception-resolution]

Images are synthetic, rendered from the geometry of the simulator's central beacon (position, orientation,
vertical field of view 76 deg): the four robot plates (70 mm ArUco, 0.45 m high) of a two-team match placed
near, mid-table and in the two far corners, moving 10 mm per frame, on a noisy grey background, JPEG-encoded
(quality 92).  Resolutions: 1280x720, 1920x1080, 2328x1748 (4 MP, a 2x2 binned Hawkeye mode) and 4624x3472
(16 MP, the ``hawkeye_reference`` profile).

Strategies (``BeaconPipeline`` ``detection`` options):

* ``full``: decode and detect at full resolution;
* ``decode/2``, ``decode/4``: the JPEG decoder produces the reduced image (``IMREAD_REDUCED_GRAYSCALE_n``);
* ``scale 0.5``, ``scale 0.25``: full decode, detection on an ``INTER_AREA`` downsampled copy, each marker
  confirmed by a detection in a full-resolution window around it (corners from that detection);
* ``roi``: windows (margin 120 px) around the markers of the previous frame, full scan every 10 frames.

Reported per resolution x strategy: median decode, detection, pose and coverage time per frame, markers found per
frame (of the plates in view; plates under 18 px are rejected by the pipeline's size gate), median and maximum
position error against the rendered truth (each truth plate matched to the nearest estimate with the same
marker id: two plates per marker id), smallest plate side in pixels at full resolution.

**Measured on the development computer, not on a Raspberry Pi.**  The ratios between strategies are what this
study is for; absolute times on a Pi 5 must be measured on the hardware.  The JPEG decode is a simulation
artefact: a beacon reading its camera through libcamera gets YUV frames, whose Y plane is already the greyscale
image (the "detect" column is then the relevant cost; the decode column is not paid).
"""
from __future__ import annotations

import argparse
import json
import math
import platform
import statistics
import time
from pathlib import Path

import cv2
import numpy as np

from sensor_foundations.contracts import CameraCalibration, from_json

from .perception import BeaconPipeline

REPO = Path(__file__).resolve().parents[1]
RESOLUTIONS = [(1280, 720), (1920, 1080), (2328, 1748), (4624, 3472)]
STRATEGIES = {
    "full": {},
    "decode/2": {"decode_reduced": 2},
    "decode/4": {"decode_reduced": 4},
    "scale 0.5": {"scale": 0.5},
    "scale 0.25": {"scale": 0.25},
    "roi": {"roi": {"enabled": True, "margin_px": 120, "full_scan_every": 10}},
}
# (marker id, x, y, yaw) world frame; velocity applied per frame along +y / -y.
PLATES = [(6, 0.55, 0.0, 0.3), (1, 0.0, 0.7, 1.2), (6, -0.75, -1.2, 2.0), (1, -0.75, 1.2, -0.8)]
DEFAULT_CALIBRATION = {
    "calibration_id": "study_central", "width": 1920, "height": 1080,
    "intrinsic_matrix": [[691.168481384262, 0, 960.0], [0, 691.168481384262, 540.0], [0, 0, 1]],
    "distortion_model": "none", "distortion_coefficients": [], "parent_frame": "world",
    "parent_from_optical": [[0.0912840217351913, 0.763700067996979, -0.639084815979004, 1.12000000476837],
                            [0.995824933052063, -0.0700058937072754, 0.0585828237235546, -0.109999999403954],
                            [0.0, -0.641764283180237, -0.766901969909668, 1.44000005722046], [0, 0, 0, 1]]}


def calibration_at(base: CameraCalibration, w, h):
    """Same pose and vertical field of view as ``base``, at ``w`` x ``h`` (square pixels, centred)."""
    vfov = 2 * math.atan(base.height / 2 / base.intrinsic_matrix[1][1])
    f = (h / 2) / math.tan(vfov / 2)
    K = ((f, 0.0, w / 2), (0.0, f, h / 2), (0.0, 0.0, 1.0))
    return CameraCalibration(f"study_{w}x{h}", w, h, K, "none", (), "world", base.parent_from_optical)


class Renderer:
    def __init__(self, cal: CameraCalibration, seed=0):
        from autonomy.vision import ROBOT_TAG_HEIGHT_M, ROBOT_TAG_SIZE_M
        self.cal, self.height, self.size = cal, ROBOT_TAG_HEIGHT_M, ROBOT_TAG_SIZE_M
        self.K = np.array(cal.intrinsic_matrix)
        T = np.array(cal.parent_from_optical)
        self.R, self.t = T[:3, :3], T[:3, 3]
        rng = np.random.default_rng(seed)
        self.background = np.clip(rng.normal(140, 12, (cal.height, cal.width)), 0, 255).astype(np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.tags = {m: cv2.copyMakeBorder(cv2.aruco.generateImageMarker(dictionary, m, 600), 100, 100, 100, 100,
                                           cv2.BORDER_CONSTANT, value=255) for m in (1, 6)}

    def project(self, p):
        q = self.R.T @ (p - self.t)
        if q[2] <= 0.05:
            return None
        return [self.K[0, 0] * q[0] / q[2] + self.K[0, 2], self.K[1, 1] * q[1] / q[2] + self.K[1, 2]]

    def render(self, plates):
        img = self.background.copy()
        shown = []
        for marker, x, y, yaw in plates:
            c, s = math.cos(yaw), math.sin(yaw)
            fwd, left = np.array([c, s, 0]), np.array([-s, c, 0])
            centre = np.array([x, y, self.height])
            k = self.size / 2 * 800 / 600          # the 600 px marker sits in an 800 px white square
            corners = [centre + k * left + k * fwd, centre - k * left + k * fwd, centre - k * left - k * fwd,
                       centre + k * left - k * fwd]
            pix = [self.project(p) for p in corners]
            if any(p is None for p in pix):
                continue
            pix = np.float32(pix)
            if pix[:, 0].min() < 2 or pix[:, 1].min() < 2 or pix[:, 0].max() > self.cal.width - 2 or pix[:, 1].max() > self.cal.height - 2:
                continue
            x0, y0 = np.floor(pix.min(axis=0)).astype(int)
            x1, y1 = np.ceil(pix.max(axis=0)).astype(int) + 1
            src = np.float32([[0, 0], [800, 0], [800, 800], [0, 800]])
            H = cv2.getPerspectiveTransform(src, pix - np.float32([x0, y0]))
            size = (x1 - x0, y1 - y0)
            warped = cv2.warpPerspective(self.tags[marker], H, size, flags=cv2.INTER_AREA, borderValue=0)
            mask = cv2.warpPerspective(np.full_like(self.tags[marker], 255), H, size, flags=cv2.INTER_NEAREST)
            region = img[y0:y1, x0:x1]
            region[mask > 0] = warped[mask > 0]
            side = float(np.linalg.norm(pix[0] - pix[1]))
            shown.append((marker, x, y, side))
        return img, shown


def run(base_cal, frames=12, resolutions=RESOLUTIONS, strategies=STRATEGIES):
    rows = []
    for w, h in resolutions:
        cal = calibration_at(base_cal, w, h)
        renderer = Renderer(cal)
        sequence = []
        for f in range(frames):
            plates = [(m, x, y + (0.01 * f if k % 2 == 0 else -0.01 * f), yaw) for k, (m, x, y, yaw) in enumerate(PLATES)]
            img, shown = renderer.render(plates)
            ok, jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            sequence.append((jpeg.tobytes(), shown))
        for name, detection in strategies.items():
            pipeline = BeaconPipeline("yellow", cal, camera_id="central", detection=detection,
                                      coverage={"cell_m": 0.05})
            times = {"decode": [], "detect": [], "pose": [], "coverage": []}
            found, expected, errors = [], [], []
            for f, (jpeg, shown) in enumerate(sequence):
                before = dict(pipeline.timing)
                out = pipeline.process_jpeg(jpeg, float(f) * 0.1, f)
                for key in times:
                    times[key].append(1000 * (pipeline.timing[key + "_s"] - before[key + "_s"]))
                valid = [o for o in out if o.valid]
                found.append(len(valid))
                expected.append(len(shown))
                for o in valid:
                    marker = o.identity["marker"]["id"]
                    truth = min((s for s in shown if s[0] == marker),
                                key=lambda s: math.hypot(s[1] - o.position_m[0], s[2] - o.position_m[1]), default=None)
                    if truth is not None:
                        errors.append(1000 * math.hypot(truth[1] - o.position_m[0], truth[2] - o.position_m[1]))
            med = {k: round(statistics.median(v), 2) for k, v in times.items()}
            rows.append({"resolution": f"{w}x{h}", "megapixels": round(w * h / 1e6, 1), "strategy": name,
                         "decode_ms": med["decode"], "detect_ms": med["detect"],
                         "detect_ms_mean": round(statistics.mean(times["detect"]), 2), "pose_ms": med["pose"],
                         "coverage_ms": med["coverage"],
                         "total_ms": round(med["decode"] + med["detect"] + med["pose"] + med["coverage"], 2),
                         "found_per_frame": round(sum(found) / frames, 2), "in_view_per_frame": round(sum(expected) / frames, 2),
                         "error_mm_p50": round(statistics.median(errors), 1) if errors else None,
                         "error_mm_max": round(max(errors), 1) if errors else None,
                         "min_side_px": round(min(s[3] for _, shown in sequence for s in shown), 1) if any(shown for _, shown in sequence) else None,
                         "jpeg_kb": round(statistics.median(len(j) for j, _ in sequence) / 1024, 1),
                         "full_scans": pipeline.full_scans, "rejected_too_small": pipeline.rejected_reduced,
                         "rejected_unconfirmed": pipeline.rejected_unconfirmed})
            print(json.dumps(rows[-1]), flush=True)
    return rows


def markdown(rows, machine):
    lines = [f"Measured on: {machine} (OpenCV {cv2.__version__}). **Not a Raspberry Pi measurement.**", "",
             "Times: medians per frame, except 'Detect mean' (includes the ROI strategy's periodic full scans).", "",
             "| Resolution | Strategy | Decode ms | Detect ms | Detect mean | Pose ms | Coverage ms | Total ms | Found / in view | Rejected small / unconfirmed | Error p50 / max (mm) | Min side px |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f'| {r["resolution"]} ({r["megapixels"]} MP) | {r["strategy"]} | {r["decode_ms"]} | {r["detect_ms"]} | '
                     f'{r["detect_ms_mean"]} | {r["pose_ms"]} | {r["coverage_ms"]} | {r["total_ms"]} | {r["found_per_frame"]} / {r["in_view_per_frame"]} | '
                     f'{r["rejected_too_small"]} / {r["rejected_unconfirmed"]} | '
                     f'{r["error_mm_p50"]} / {r["error_mm_max"]} | {r["min_side_px"]} |')
    return "\n".join(lines) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--calibration", help="CameraCalibration JSON of a beacon (default: the simulator's central mast)")
    ap.add_argument("--frames", type=int, default=12)
    ap.add_argument("--out", default="docs/validation/distributed-perception-resolution")
    args = ap.parse_args(argv)
    base = (from_json(CameraCalibration, Path(args.calibration).read_text()) if args.calibration
            else from_json(CameraCalibration, json.dumps(DEFAULT_CALIBRATION)))
    machine = f"{platform.machine()} {platform.system()} {platform.release()}, {platform.processor() or 'cpu'}"
    rows = run(base, args.frames)
    out = REPO / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    out.with_suffix(".json").write_text(json.dumps({"machine": machine, "opencv": cv2.__version__, "rows": rows}, indent=1))
    out.with_suffix(".md").write_text(markdown(rows, machine))
    print(markdown(rows, machine))


if __name__ == "__main__":
    main()
