"""Simulation harness: start a team's beacon computers and network emulator around a match program.

Used by ``autonomy.run`` (section ``"distributed_perception"`` of a run configuration).  This module belongs to the
test bench, not to the match code: on the real table the beacons are started on their own computers and the
robot only opens an ``ObservationReceiver``.

Run-configuration section::

    "distributed_perception": {
      "mode": "distributed",            # "distributed" | "inline" (previous architecture) | "off" (on-board only)
      "robot_method": "plane",          # own-plate localisation: "plane" (known height) or "pnp"
      "cameras": {"central": {"hz": 10, "resolution_px": [1920, 1080]}, "lateral": {...}},
      "base_port": null,                # simulator beacon camera ports (default: stream port + 100)
      "node": {...},                    # beacons.node.NodeConfig for every beacon
      "nodes": {"central": {...}},      # per-camera overrides
      "network": {...},                 # beacons.netem (one emulated link per team)
      "fusion": {...}                   # beacons.fusion.FusionConfig (both architectures)
    }
"""
from __future__ import annotations

import json
import os
import secrets
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

from sensor_foundations.contracts import to_json

from .receiver import ObservationReceiver

REPO = Path(__file__).resolve().parents[1]
MODES = ("distributed", "inline", "off")


def section(run_cfg):
    dp = run_cfg.get("distributed_perception")
    if not dp:
        return None
    if dp.get("mode") not in MODES:
        raise ValueError(f"distributed_perception.mode must be one of {MODES}")
    return dp


def base_port(dp, stream_port):
    return int(dp.get("base_port") or stream_port + 100)


def apply_sim_config(sim_cfg, dp, stream_port):
    """Camera rates/resolutions of the beacon cameras and the simulator's per-beacon ports."""
    sim = sim_cfg.setdefault("simulation", {})
    cams = sim.setdefault("cameras", {})
    for cam, values in dp.get("cameras", {}).items():
        cams[cam] = {**cams.get(cam, {}), **values, "enabled": True}
    if dp["mode"] in ("distributed", "off"):
        sim["beacons"] = {"enabled": True, "base_port": base_port(dp, stream_port),
                          "cameras": list(dp.get("cameras", {})), "withhold_from_robot": True}
    return sim_cfg


def controller_overrides(dp):
    out = {"beacon_fusion": dp.get("fusion", {}), "beacon_robot_method": dp.get("robot_method", "plane")}
    if dp["mode"] == "inline":
        out["beacon_cameras"] = list(dp.get("cameras", {}))
        out["beacon_period_s"] = float(dp.get("inline_period_s", 0.0))
    return out


def _free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class BeaconDeployment:
    """One team's beacons: N node processes -> netem process -> consumers.

    ``consumers`` are the UDP addresses that hear the beacon "radio" (the robot program, the team station); with
    ``own_receiver`` (``autonomy.run``) the deployment also opens the robot's ``ObservationReceiver`` in this
    process.  A reverse emulated link carries the consumer reports back to every node (adaptive rate): give its
    address to the consumer that reports (``reports_address``).  Each deployment has its own random team key:
    nothing of one team is readable or accepted by the other team's consumers.
    """

    def __init__(self, dp, team, calibrations, token, stream_port, out_dir: Path, *, key=None, consumers=(),
                 own_receiver=True, camera_base_port=None, env_hook=None, port=None):
        self.dp, self.team, self.out = dp, team, out_dir
        self.env_hook, self.port = env_hook, port or _free_port
        self.out.mkdir(parents=True, exist_ok=True)
        self.key = key or secrets.token_bytes(32)
        self.processes = []
        self.names = []
        self.reports_address = ("127.0.0.1", self.port())
        self.receiver = (ObservationReceiver(team, self.key, report_to=self.reports_address).start()
                         if own_receiver else None)
        self.consumers = ([self.receiver.address] if self.receiver else []) + [tuple(c) for c in consumers]
        if not self.consumers:
            raise ValueError("a beacon deployment needs at least one consumer")
        env = {**os.environ, "BEACON_TEAM_KEY": self.key.hex(), "BEACON_CAMERA_TOKEN": token or "",
               "PYTHONPATH": str(REPO)}
        for name in ("MATRIX_YELLOW_TOKEN", "MATRIX_BLUE_TOKEN", "MATRIX_ROBOT_TOKEN"):
            env.pop(name, None)
        try:
            self._start(dp, team, calibrations,
                        camera_base_port if camera_base_port is not None else base_port(dp, stream_port), env)
        except BaseException:
            self.close()                  # never leave orphan beacon or emulator processes behind
            raise

    def _start(self, dp, team, calibrations, camera_base, env):
        relay = ("127.0.0.1", self.port())
        net_cfg = self.out / "network.json"
        net_cfg.write_text(json.dumps(dp.get("network", {}), indent=1))
        self._spawn("netem", [sys.executable, "-m", "beacons.netem", "--listen", f"{relay[0]}:{relay[1]}",
                              "--forward", ",".join(f"{h}:{p}" for h, p in self.consumers),
                              "--config", str(net_cfg), "--stats", str(self.out / "netem_stats.json")], env)
        cameras = list(dp.get("cameras", {}))
        report_ports = [("127.0.0.1", self.port()) for _ in cameras]
        reverse_cfg = self.out / "network_reverse.json"
        reverse_cfg.write_text(json.dumps(dp.get("network_reverse", dp.get("network", {})), indent=1))
        self._spawn("netem_reverse", [sys.executable, "-m", "beacons.netem", "--listen",
                                      f"{self.reports_address[0]}:{self.reports_address[1]}",
                                      "--forward", ",".join(f"{h}:{p}" for h, p in report_ports),
                                      "--config", str(reverse_cfg), "--stats", str(self.out / "netem_reverse_stats.json")], env)
        time.sleep(0.3)
        base = camera_base + (10 if team == "blue" else 0)
        for index, cam in enumerate(cameras):
            cal = calibrations.get(cam)
            if cal is None:
                raise RuntimeError(f"no calibration for beacon camera {cam}")
            cal_path = self.out / f"{cam}_calibration.json"
            cal_path.write_text(to_json(cal))
            node_cfg = {"robot_method": dp.get("robot_method", "plane"), **dp.get("node", {}), **dp.get("nodes", {}).get(cam, {})}
            cfg_path = self.out / f"{cam}_node.json"
            cfg_path.write_text(json.dumps(node_cfg, indent=1))
            h, p = report_ports[index]
            self._spawn(cam, [sys.executable, "-m", "beacons.node", "--team", team, "--camera-id", cam,
                              "--camera-port", str(base + index), "--calibration", str(cal_path),
                              "--publish", f"{relay[0]}:{relay[1]}", "--config", str(cfg_path),
                              "--reports", f"{h}:{p}", "--stats", str(self.out / f"{cam}_stats.json")]
                        + (["--record-raw", str(self.out / f"{cam}_raw")] if node_cfg.get("record_raw", {}).get("enabled") else []), env)

    def _spawn(self, name, cmd, env):
        log = open(self.out / f"{name}.log", "w")
        if self.env_hook is not None:
            env = self.env_hook(dict(env), f"beacon-{self.team}-{name}")
        self.names.append(f"beacon-{self.team}-{name}")
        proc = subprocess.Popen(cmd, cwd=REPO, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.processes.append((name, proc, log))

    def close(self):
        for _, proc, _ in reversed(self.processes):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        for _, proc, log in self.processes:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
            log.close()
        if self.receiver is not None:
            self.receiver.close()

    def summary(self):
        out = {"receiver": self.receiver.summary() if self.receiver else None, "nodes": {}, "network": None,
               "network_reverse": None,
               "exit_codes": {name: proc.returncode for name, proc, _ in self.processes}}
        for name, _, _ in self.processes:
            path = self.out / f"{name}_stats.json"
            data = json.loads(path.read_text()) if path.exists() else None
            if name == "netem":
                out["network"] = data
            elif name == "netem_reverse":
                out["network_reverse"] = data
            else:
                out["nodes"][name] = data
        return out
