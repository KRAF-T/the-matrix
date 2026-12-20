"""Compare plate localisation methods (PnP vs known-height plane) on raw beacon frames recorded with
``record_raw`` against the evaluation ground truth of the same run (evaluation only).

    python -m beacons.compare_methods runs/<run recorded with record_raw>
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from beacons.analysis import load_truth, truth_at  # noqa: E402
from beacons.perception import BeaconPipeline  # noqa: E402
from sensor_foundations.contracts import CameraCalibration, from_json  # noqa: E402


def _q(values, f, scale=1000.0, nd=1):
    v = sorted(values)
    return round(scale * v[min(len(v) - 1, int(f * len(v)))], nd) if v else None


def compare(run: Path, cameras=("central", "lateral"), team="yellow"):
    ts, poses = load_truth(run)
    out = {}
    for cam in cameras:
        raw = run / "beacons" / f"{cam}_raw"
        if not raw.exists():
            continue
        cal = from_json(CameraCalibration, (run / "beacons" / f"{cam}_calibration.json").read_text())
        out[cam] = {}
        for method in ("pnp", "plane"):
            pipeline = BeaconPipeline(team, cal, camera_id=cam, robot_method=method)
            errs, yaw_errs, sigmas, frames = [], [], [], 0
            for line in (raw / "index.jsonl").open():
                d = json.loads(line)
                frames += 1
                for o in pipeline.process_jpeg((raw / d["file"]).read_bytes(), d["time_s"], d["sequence"]):
                    if o.kind != "robot" or o.team != team or not o.valid:
                        continue
                    truth = truth_at(ts, poses, o.acquisition_time_s)
                    if truth is None:
                        continue
                    errs.append(math.hypot(o.position_m[0] - truth[0], o.position_m[1] - truth[1]))
                    yaw_errs.append(abs(math.atan2(math.sin(o.yaw_rad - truth[2]), math.cos(o.yaw_rad - truth[2]))))
                    sigmas.append(o.sigma_xy)
            out[cam][method] = {"frames": frames, "fixes": len(errs), "err_p50_mm": _q(errs, .5), "err_p95_mm": _q(errs, .95),
                                "err_max_mm": _q(errs, 1.0), "yaw_p95_deg": _q(yaw_errs, .95, 180 / math.pi, 2),
                                "sigma_p50_mm": _q(sigmas, .5),
                                "within_2sigma": round(sum(e <= 2 * s for e, s in zip(errs, sigmas)) / len(errs), 2) if errs else None}
    return out


if __name__ == "__main__":
    print(json.dumps(compare(Path(sys.argv[1])), indent=1))
