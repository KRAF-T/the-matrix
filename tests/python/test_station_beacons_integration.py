"""Regression tests of the team station fed by the beacons (DISTRIBUTED-PERCEPTION-001 x PAMI).

* ``SourcesAreTrackedTest``: every Python module of the match, station, PAMI and beacon code is tracked by git.
  The first published version of the finalisation lacked ``team_station/beacons.py`` (created, never added),
  although ``team_station/main.py`` imports it: the tests passed locally and the published commit was broken.
* ``StationBeaconLinkTest``: the station's ``--perception beacons`` source, built as ``team_station.main`` builds
  it from the supervisor's environment, receives real authenticated UDP batches of both encodings, turns them
  into obstacles and coverage, and rejects the other team's batches.
* ``FullMatchTest`` (``RUN_FULL_MATCH=1``, windowed Godot, about 2 minutes): one complete two-team match through
  ``match_supervisor.py`` with both teams' beacons, the PAMIs and the station in ``beacons`` mode, checked end
  to end (exit code, beacon batches at the robot and the station, accepted pose fixes, station decisions).
"""
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from beacons.contract import (BeaconStatus, Observation, ObservationBatch, encode, isotropic_covariance,  # noqa: E402
                              rle, robot_identity)

KEY_Y, KEY_B = b"y" * 32, b"b" * 32
PACKAGES = ("autonomy", "beacons", "pami", "team_station", "match_sdk", "sensor_foundations",
            "examples/distributed_perception", "examples/pami_match")


class SourcesAreTrackedTest(unittest.TestCase):
    def test_python_sources_are_tracked(self):
        try:
            tracked = set(subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True, text=True,
                                         check=True).stdout.splitlines())
        except (OSError, subprocess.CalledProcessError):
            self.skipTest("not a git checkout")
        missing = []
        for package in PACKAGES:
            for path in sorted((ROOT / package).rglob("*.py")):
                rel = path.relative_to(ROOT).as_posix()
                if "__pycache__" not in rel and rel not in tracked:
                    missing.append(rel)
        self.assertEqual(missing, [], "Python sources not added to git (the published commit would lack them)")


def _batch(team, seq, observations, coverage=None, time_s=81.0, boot="boot-1"):
    return ObservationBatch(team, f"{team}-central", "central", seq, time_s + 0.02, BeaconStatus("ok"),
                            {"frames": 1, "first_time_s": time_s, "last_time_s": time_s, "kinds": ["robot"]},
                            observations, {}, boot, 0.0, coverage)


def _robot(owner, marker, x, y, t=81.0):
    return Observation("robot", t, [x, y, 0.45], isotropic_covariance(0.01), 0.0, 6.283, robot_identity(owner, marker),
                       True, "ok", {}, {"camera_id": "central"}, f"{owner}-{x}")


class StationBeaconLinkTest(unittest.TestCase):
    def test_station_receives_beacons_without_video(self):
        from team_station.main import build_sources
        from team_station.observations import WorldModel
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]

        class Link:                       # what build_sources reads from the PAMI station link
            team = "yellow"
        events = []
        sources = build_sources("auto", Link(), None, lambda event, **data: events.append((event, data)),
                                beacon_port=port, beacon_key=KEY_Y.hex())
        world = WorldModel(sources)
        self.addCleanup(world.close)
        self.assertEqual(events[0][1]["source"], "beacons")
        grid = {"cell_m": 0.5, "x0": -1.0, "y0": -1.5, "nx": 4, "ny": 6, "height_m": 0.45,
                "rle": rle([1] * 20 + [2] * 4)}           # last row (y > 1.0) occluded
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(tx.close)
        tx.sendto(encode(_batch("yellow", 0, [_robot("blue", 1, 0.78, 0.40)], grid), KEY_Y), ("127.0.0.1", port))
        tx.sendto(encode(_batch("yellow", 1, [_robot("yellow", 6, -0.5, -0.5)]), KEY_Y, compact=True),
                  ("127.0.0.1", port))
        tx.sendto(encode(_batch("blue", 0, [_robot("blue", 1, 0.0, 0.0)]), KEY_B), ("127.0.0.1", port))   # other team
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and len(world.obstacles(81.1)) < 2:
            world.update(81.1)
            time.sleep(0.02)
        kinds = sorted((o.label, round(o.x, 2)) for o in world.obstacles(81.1))
        self.assertEqual(kinds, [("opponent_robot", 0.78), ("own_robot", -0.5)])
        self.assertEqual(world.state(0.0, 0.0, 81.1), "visible")
        self.assertEqual(world.state(0.0, 1.3, 81.1), "occluded")
        self.assertEqual(world.state(0.0, 0.0, 83.0), "unknown")          # the grid is too old by then
        description = sources[0].describe(81.1)
        self.assertEqual(description["batches"], 2)
        self.assertGreaterEqual(sum(v for k, v in sources[0].receiver.stats.items() if k.startswith("rejected")), 1)


@unittest.skipUnless(os.environ.get("RUN_FULL_MATCH") == "1", "complete windowed match (Godot, ~2 min)")
class FullMatchTest(unittest.TestCase):
    def test_two_teams_pami_station_beacons(self):
        from examples.distributed_perception import full_match
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "nominal"
            supervisor = full_match.build("nominal", out)
            with open(out / "supervisor.log", "w") as log:
                code = subprocess.run([sys.executable, "match_supervisor.py", str(supervisor)], cwd=ROOT,
                                      stdout=log, stderr=subprocess.STDOUT, timeout=600).returncode
            text = (out / "supervisor.log").read_text(errors="replace")
            self.assertEqual(code, 0, text[-3000:])
            result = full_match.summarise("nominal", out)
            station = result["station"]
            self.assertEqual(station["perception"]["source"], "beacons")
            self.assertGreater(station["perception"]["batches"], 500)
            self.assertEqual(sorted(station["perception"]["fresh_coverage"]), ["yellow-central", "yellow-lateral"])
            self.assertGreaterEqual(station["decisions"], 1)
            self.assertTrue(all(s in ("blocked", "occluded", "unknown", "free")
                                for s in (station["last_status"] or {}).values()))
            for team in ("yellow", "blue"):
                t = result["teams"][team]
                self.assertGreater(t["robot_receiver"]["accepted"], 500, team)
                self.assertEqual(t["robot_receiver"]["rejected"], {}, team)
                self.assertGreater((t["fusion"]["counts"] or {}).get("own_accepted", 0), 500, team)
            self.assertIsNotNone(result["score"]["yellow"])
            self.assertTrue(all(p["state"] is not None for p in result["pamis"].values()))
            sensors = json.loads((out / "sensors.json").read_text())["simulation"]["pami"]
            self.assertEqual(sensors["station_cameras"], [])        # no video to the station


if __name__ == "__main__":
    unittest.main()
