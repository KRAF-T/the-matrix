"""Replay-based perception regression.

* A synthetic session (encoders, IMU, LiDAR) is written with the project's own
  ``SessionRecorder`` and replayed through ``autonomy.replay``: the result must
  match the driven path and be bit-for-bit deterministic.
* ``AUTONOMY_REPLAY_SESSION=<runs/.../session>`` additionally replays a real
  recorded simulator session and checks determinism and basic sanity.

Replay validates perception and estimation code on fixed inputs only; it does
not validate closed-loop behaviour (a different controller would have driven a
different trajectory and seen different data).
"""
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sensor_foundations.recording import SessionRecorder  # noqa: E402

from test_autonomy_perception import WHEELS, enc, imu, scan_of, wheel_ticks  # noqa: E402


def synthetic_session(path):
    """Stationary 0.6 s, 0.25 m/s forward for 2 s, a 90 degree turn, then stationary."""
    configuration = {"physical_provisional": {"wheel_radius_m": 0.042, "wheel_half_track_m": 0.1215,
                                              "wheel_half_wheelbase_m": 0.092}}
    writer = SessionRecorder(path, configuration=configuration, calibrations={})
    ticks = {w: 0.0 for w in WHEELS}
    dt = 0.01
    for k in range(0, 521):
        t = k * dt
        if t < 0.6:
            vx, wz = 0.0, 0.0
        elif t < 2.6:
            vx, wz = 0.25, 0.0
        else:
            vx, wz = 0.0, (math.pi / 2) / 1.9 if t < 4.5 else 0.0
        if k:
            ticks = wheel_ticks(vx, 0.0, wz, dt, ticks)
        writer.write(imu(k, t, wz + 0.002))
        writer.write(enc(k, t, ticks))
        if k % 10 == 0:
            writer.write(scan_of([(0.8, dy) for dy in (-0.02, 0.0, 0.02)], seq=k // 10, t0=t))
    writer.close(complete=True)


class SyntheticReplayTest(unittest.TestCase):
    def test_replay_follows_path_and_is_deterministic(self):
        from autonomy.geometry import Pose2D
        from autonomy.replay import replay
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp) / "session"
            synthetic_session(session)
            a = replay(session, landmarks=False, vision=False, start_pose=Pose2D(0, 0, 0), use_commands=False)
            b = replay(session, landmarks=False, vision=False, start_pose=Pose2D(0, 0, 0), use_commands=False)
        self.assertEqual(a["digest"], b["digest"])
        t, x, y, yaw, sigma = a["trajectory"][-1]
        self.assertAlmostEqual(x, 0.5, delta=0.01)
        self.assertAlmostEqual(y, 0.0, delta=0.01)
        self.assertAlmostEqual(yaw, math.pi / 2, delta=0.02)
        self.assertAlmostEqual(a["imu"]["bias"], 0.002, delta=1e-6)
        self.assertGreater(a["obstacle_tracks_seen"], 0)


@unittest.skipUnless(os.environ.get("AUTONOMY_REPLAY_SESSION"), "set AUTONOMY_REPLAY_SESSION to a recorded session")
class RecordedSessionReplayTest(unittest.TestCase):
    def test_recorded_session(self):
        from autonomy.replay import replay
        session = Path(os.environ["AUTONOMY_REPLAY_SESSION"])
        a = replay(session)
        b = replay(session)
        self.assertEqual(a["digest"], b["digest"])
        self.assertGreater(len(a["trajectory"]), 100)
        self.assertGreater(len(a["stone_observations"]), 0)
        expected = os.environ.get("AUTONOMY_REPLAY_DIGEST")
        if expected:
            self.assertEqual(a["digest"], expected)


if __name__ == "__main__":
    unittest.main()
