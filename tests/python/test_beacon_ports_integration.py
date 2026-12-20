"""Opt-in graphical test: per-team beacon camera ports (DISTRIBUTED-PERCEPTION-001).

    RUN_CAMERA_GRAPHICAL=1 python3 -m unittest tests/python/test_beacon_ports_integration.py

Starts a real, graphical Godot with two teams, team tokens and ``simulation.beacons`` enabled, then checks:
each beacon port only opens with its own team's token, delivers only its own camera (real JPEG images, the
team's calibration), and the robot streams no longer carry the beacon cameras.
"""
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from camera_stream import frames  # noqa: E402
from sensor_foundations.simulation import SimulationConnection  # noqa: E402
from test_dual_lifecycle_integration import ports  # noqa: E402

BEACONS = ["central", "lateral"]


def take(port, token, count, store, key):
    try:
        source = frames(port, timeout=20, token=token)
        got = []
        for frame in source:
            got.append(frame)
            if len(got) >= count:
                break
        source.close()
        store[key] = got
    except Exception as exc:
        store[key] = exc


@unittest.skipUnless(os.environ.get("RUN_CAMERA_GRAPHICAL") == "1", "requires graphical Godot and local TCP ports")
class BeaconPortsTest(unittest.TestCase):
    def test_team_isolation_and_withholding(self):
        base = ports(40)                  # ephemeral ports are sequential on macOS: carve disjoint ranges from one block
        command, stream, beacon_base = base, base + 4, base + 10
        config = json.loads((ROOT / "examples/configs/dual-team-symmetry.json").read_text())
        config["simulation"]["beacons"] = {"enabled": True, "base_port": beacon_base, "cameras": BEACONS, "withhold_from_robot": True}
        tmp = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        json.dump(config, tmp)
        tmp.close()
        self.addCleanup(os.unlink, tmp.name)
        tokens = {"yellow": "y" * 64, "blue": "b" * 64}
        env = os.environ.copy()
        env.update(MATRIX_YELLOW_TOKEN=tokens["yellow"], MATRIX_BLUE_TOKEN=tokens["blue"])
        env.pop("MATRIX_ROBOT_TOKEN", None)
        proc = subprocess.Popen(["godot", "--path", str(ROOT), "--", "--sensor-foundations", "--dual-robot", "--controller-auth",
                                 "--clean", f"--command-port={command}", f"--stream-port={stream}", f"--sensor-config={tmp.name}"],
                                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(300):
            try:
                socket.create_connection(("127.0.0.1", command + 1), timeout=1).close()
                break
            except OSError:
                self.assertIsNone(proc.poll(), "simulator exited before listening")
                time.sleep(.1)
        time.sleep(1.0)
        beacon_ports = {team: {cam: beacon_base + (10 if team == "blue" else 0) + i for i, cam in enumerate(BEACONS)}
                        for team in tokens}

        # 1. A beacon port refuses the other team's token and no token.
        for owner, other in (("yellow", "blue"), ("blue", "yellow")):
            for port in beacon_ports[other].values():
                with socket.create_connection(("127.0.0.1", port), timeout=2) as sock:
                    sock.sendall(json.dumps({"action": "authenticate", "token": tokens[owner]}).encode() + b"\n")
                    sock.settimeout(3)
                    try:
                        data = sock.recv(4)
                    except ConnectionResetError:          # refused: the simulator drops the connection
                        data = b""
                    self.assertEqual(data, b"", f"{owner} token accepted on {other} beacon port {port}")
                time.sleep(.1)

        connections = {t: SimulationConnection(port=command + (1 if t == "blue" else 0), timeout=3, token=tokens[t]) for t in tokens}
        for c in connections.values():
            self.addCleanup(c.close)
        cals = {t: connections[t].calibrations()[1] for t in tokens}
        store = {}
        threads = [threading.Thread(target=take, args=(beacon_ports[t][cam], tokens[t], 5, store, (t, cam)), daemon=True)
                   for t in tokens for cam in BEACONS]
        threads += [threading.Thread(target=take, args=(stream + (3 if t == "blue" else 0), tokens[t], 20, store, (t, "robot_stream")), daemon=True)
                    for t in tokens]
        for th in threads:
            th.start()
        for c in connections.values():
            c.start()
        for th in threads:
            th.join(timeout=60)

        # 2. Each beacon port delivers only its own camera, the team's calibration, real JPEG images.
        images = {}
        for team in tokens:
            for cam in BEACONS:
                got = store.get((team, cam))
                self.assertIsInstance(got, list, f"{team}/{cam}: {got!r}")
                self.assertEqual(len(got), 5)
                for frame in got:
                    self.assertEqual(set(frame.jpeg), {cam})
                    self.assertEqual(frame.calibration_ids[cam], cals[team][cam].calibration_id)
                    self.assertTrue(frame.jpeg[cam].startswith(b"\xff\xd8"))
                    self.assertEqual(frame.camera_metadata[cam]["owner_id"], team)
                images[(team, cam)] = got[-1].jpeg[cam]
        self.assertNotEqual(images[("yellow", "central")], images[("blue", "central")])

        # 3. The robot streams carry no beacon camera.
        for team in tokens:
            got = store.get((team, "robot_stream"))
            self.assertIsInstance(got, list, f"{team}: {got!r}")
            seen = set().union(*(set(f.jpeg) for f in got))
            self.assertIn("robot", seen)
            self.assertFalse(seen & set(BEACONS), f"{team} robot stream carries {seen & set(BEACONS)}")


if __name__ == "__main__":
    unittest.main()
