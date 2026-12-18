"""Offline perception regression over a recorded session (no simulator needed).

    python -m autonomy.replay runs/stage_b_s0/session --out /tmp/replay.json

Re-runs wheel odometry, gyro heading, the complementary estimator, LiDAR obstacle
and landmark processing, and ArUco stone perception over the *recorded*
measurements, and reports deterministic summaries (and a digest) suitable for
regression tests.

Replaying fixed observations validates perception code paths and numerical
behaviour only.  The recorded sensor data were produced by the trajectory that
was actually driven; a modified controller would have driven differently, so a
replay says nothing about a new closed-loop trajectory.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sensor_foundations.contracts import CameraFrame, ImuSample, LidarScan, WheelEncoderSample  # noqa: E402
from sensor_foundations.recording import ReplaySensorSource, inspect_session  # noqa: E402

from .estimator import EstimatorConfig, StateEstimator  # noqa: E402
from .field import LIDAR_LANDMARKS, YELLOW_START_POSE  # noqa: E402
from .imu import GyroHeading  # noqa: E402
from .lidar import LandmarkLocalizer, LidarPerception  # noqa: E402
from .odometry import MecanumOdometry, WheelGeometry  # noqa: E402
from .vision import STONE_MARKER_ID, STONE_MARKER_SIZE_M, MarkerDetector, stone_hypotheses  # noqa: E402


def _command_stops(session):
    """(time, stationary) commands from a controller log next to the session, if any."""
    log = Path(session).parent / "controller.jsonl"
    out = []
    if log.exists():
        for line in log.open():
            r = json.loads(line)
            if r.get("kind") == "command":
                out.append((r["t"], bool(r.get("stationary"))))
    return out


def replay(session, *, landmarks=True, vision=True, bias_window_s=0.5, estimator_config=None, start_pose=YELLOW_START_POSE,
           use_commands=True):
    info = inspect_session(session)
    config = info.get("configuration") or {}
    source = ReplaySensorSource(session)
    odo = MecanumOdometry(WheelGeometry.from_configuration(config))
    gyro = GyroHeading()
    est = StateEstimator(start_pose, odo, gyro, estimator_config or EstimatorConfig())
    lidar = LidarPerception()
    loc = LandmarkLocalizer(LIDAR_LANDMARKS)
    det = MarkerDetector()
    digest = hashlib.sha256()
    trajectory, stones, fixes = [], [], []
    first_t = None
    commands = _command_stops(session) if use_commands else []
    ci = 0
    try:
        for m in source.measurements():
            t = m.metadata.acquisition_time_s
            first_t = t if first_t is None else first_t
            while ci < len(commands) and commands[ci][0] <= t:
                est.set_commanded_stationary(commands[ci][1], commands[ci][0])
                ci += 1
            if isinstance(m, WheelEncoderSample):
                est.on_encoders(m)
                if est.history and (not trajectory or est.time - trajectory[-1][0] >= 0.05):
                    trajectory.append((est.time, est.x, est.y, est.yaw, est.sigma_xy))
            elif isinstance(m, ImuSample):
                if t - first_t < bias_window_s:
                    gyro.observe_stationary(m)
                est.on_imu(m)
            elif isinstance(m, LidarScan):
                lidar.process(m, est.pose_at)
                if landmarks and t - first_t >= bias_window_s:
                    fix = loc.correction(lidar.outside_clusters, est.pose_at(t), est.sigma_xy, t, math.sqrt(est.var_yaw))
                    if fix:
                        fixes.append((t, est.apply_absolute(t, fix["x"], fix["y"], fix["yaw"], fix["sigma_xy"],
                                                            fix["sigma_yaw"], direction=fix["direction"])))
            elif isinstance(m, CameraFrame) and vision and m.camera_id == "robot":
                cal = source.calibrations[m.camera_id]
                for d in det.detect(det.decode(m), cal, {STONE_MARKER_ID: STONE_MARKER_SIZE_M}):
                    o = stone_hypotheses(d, cal, m.camera_id, t, stats=det.stats)
                    if o is not None:
                        stones.append((t, o.face, o.level, [round(float(v), 5) for v in o.center]))
    finally:
        source.close()
    for row in trajectory:
        digest.update(json.dumps([round(v, 6) for v in row]).encode())
    for row in stones:
        digest.update(json.dumps(row).encode())
    return {"trajectory": trajectory, "stone_observations": stones, "landmark_fixes": fixes,
            "obstacle_tracks_seen": lidar._next_id, "vision": vars(det.stats),
            "odometry": {"samples": odo.samples, "gaps": odo.gaps}, "imu": {"samples": gyro.samples, "gaps": gyro.gaps, "bias": gyro.bias},
            "digest": digest.hexdigest()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("--out")
    ap.add_argument("--no-landmarks", action="store_true")
    ap.add_argument("--no-vision", action="store_true")
    args = ap.parse_args(argv)
    result = replay(args.session, landmarks=not args.no_landmarks, vision=not args.no_vision)
    summary = {k: v for k, v in result.items() if k not in ("trajectory", "stone_observations", "landmark_fixes")}
    summary["final_pose"] = result["trajectory"][-1][1:4] if result["trajectory"] else None
    summary["stone_observation_count"] = len(result["stone_observations"])
    summary["landmark_fixes"] = len(result["landmark_fixes"])
    print(json.dumps(summary, indent=1, default=str))
    if args.out:
        Path(args.out).write_text(json.dumps(result, default=str))


if __name__ == "__main__":
    main()
