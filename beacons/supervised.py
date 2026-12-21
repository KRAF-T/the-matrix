"""Beacon computers of both teams under the match supervisor (``match_supervisor.py``, key ``"beacons"``).

Supervisor configuration::

    "sensor_config": "examples/configs/....json",       # required: the beacon cameras are configured there
    "beacons": {
      "teams": ["yellow", "blue"],                       # default: both
      "cameras": {"central": {"hz": 10}, "lateral": {"hz": 10}},
      "base_port": 8800,                                  # simulator beacon camera ports (blue: +10)
      "udp_base_port": null,                              # radio/report ports, 18 consecutive (default: any free)
      "robot_method": "plane",
      "node": {...}, "nodes": {"central": {...}},         # beacons.node.NodeConfig
      "network": {...}, "network_reverse": {...},         # beacons.netem, per team
      "teams_override": {"blue": {"network": {...}}},     # any key above, for one team
      "station": true,                                    # also feed the PAMI team's station (default true)
      "out_dir": "runs/x/beacons"                         # logs and statistics (default: temporary directory)
    }

What the supervisor does with it:

1. writes a derived sensor configuration (beacon cameras enabled, ``simulation.beacons`` with the calibration
   directory) and starts the simulator with it;
2. once the simulator is up, starts per team the beacon nodes, the emulated radio and the reverse report link
   (``beacons.deploy.BeaconDeployment``), with a **random key per team**;
3. gives each team's programs, and only them, the address and key of their consumer link:
   ``MATRIX_BEACON_PORT`` / ``MATRIX_BEACON_KEY`` / ``MATRIX_BEACON_REPORTS`` for the robot program,
   ``MATRIX_STATION_BEACON_PORT`` / ``MATRIX_STATION_BEACON_KEY`` for the team station.

Isolation: one team's batches are signed with its key and carry its name; the other team's receivers reject them
(``rejected:bad`` / ``rejected:team``).  Ports are distinct, no environment variable of one team reaches the other.
Like the tokens, this is protection against mistakes in a trusted local setup, not an OS-level sandbox.
"""
from __future__ import annotations

import itertools
import json
import secrets
import socket
import tempfile
import time
from pathlib import Path

from sensor_foundations.contracts import CameraCalibration, from_json

from .deploy import BeaconDeployment

TEAMS = ("yellow", "blue")


def _free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def team_section(cfg, team):
    base = {k: v for k, v in cfg.items()
            if k not in ("teams", "teams_override", "station", "out_dir", "udp_base_port")}
    return {**base, **(cfg.get("teams_override", {}).get(team, {})), "mode": "distributed"}


class SupervisedBeacons:
    def __init__(self, cfg, sensor_config_path, root: Path):
        if not isinstance(cfg, dict):
            raise ValueError("beacons must be an object")
        if not sensor_config_path:
            raise ValueError("beacons requires sensor_config")
        self.cfg = cfg
        self.teams = list(cfg.get("teams", TEAMS))
        if not self.teams or any(t not in TEAMS for t in self.teams) or len(set(self.teams)) != len(self.teams):
            raise ValueError("beacons.teams must list yellow and/or blue")
        if not cfg.get("cameras"):
            raise ValueError("beacons.cameras must name at least one fixed camera")
        self.out = Path(cfg["out_dir"]) if cfg.get("out_dir") else Path(tempfile.mkdtemp(prefix="matrix-beacons-"))
        self.out.mkdir(parents=True, exist_ok=True)
        self.calibration_dir = self.out / "calibrations"
        self.calibration_dir.mkdir(exist_ok=True)
        for stale in self.calibration_dir.glob("*.json"):
            stale.unlink()
        path = Path(sensor_config_path)
        settings = json.loads((path if path.is_absolute() else root / path).read_text())
        sim = settings.setdefault("simulation", {})
        cams = sim.setdefault("cameras", {})
        for cam, values in cfg["cameras"].items():
            cams[cam] = {**cams.get(cam, {}), **values, "enabled": True}
        self.base_port = int(cfg.get("base_port", 8800))
        sim["beacons"] = {"enabled": True, "base_port": self.base_port, "cameras": list(cfg["cameras"]),
                          "withhold_from_robot": True, "calibration_dir": str(self.calibration_dir.resolve())}
        pami = sim.get("pami", {})
        self.pami_team = pami.get("team", "yellow") if pami.get("enabled") else None
        self.sensor_config = self.out / "sensor_config.json"
        self.sensor_config.write_text(json.dumps(settings, indent=1))
        self.keys = {team: secrets.token_bytes(32) for team in self.teams}
        if cfg.get("udp_base_port"):
            ports = itertools.count(int(cfg["udp_base_port"]))
            self._port = lambda: next(ports)
        else:
            self._port = _free_port
        self.robot_ports = {team: self._port() for team in self.teams}
        self.station_port = self._port()
        self.deployments = {}

    def robot_env(self, team):
        if team not in self.deployments:
            return {}
        d = self.deployments[team]
        return {"MATRIX_BEACON_PORT": str(self.robot_ports[team]), "MATRIX_BEACON_KEY": self.keys[team].hex(),
                "MATRIX_BEACON_REPORTS": f"{d.reports_address[0]}:{d.reports_address[1]}"}

    def station_env(self, team):
        if team not in self.deployments or not self.cfg.get("station", True):
            return {}
        return {"MATRIX_STATION_BEACON_PORT": str(self.station_port), "MATRIX_STATION_BEACON_KEY": self.keys[team].hex()}

    def wait_calibrations(self, timeout_s=15.0):
        expected = {f"{team}_{cam}.json" for team in self.teams for cam in self.cfg["cameras"]}
        deadline = time.monotonic() + timeout_s
        while True:
            present = {p.name for p in self.calibration_dir.glob("*.json") if p.stat().st_size > 0}
            if expected <= present:
                return
            if time.monotonic() > deadline:
                raise TimeoutError(f"beacon calibrations missing: {sorted(expected - present)}")
            time.sleep(0.1)

    def process_names(self):
        return [name for d in self.deployments.values() for name in d.names]

    def start(self, tokens, station_team=None, env_hook=None):
        """Start every team's beacons; ``station_team``: the team whose station also listens (PAMI team)."""
        self.wait_calibrations()
        for team in self.teams:
            section = team_section(self.cfg, team)
            calibrations = {cam: from_json(CameraCalibration, (self.calibration_dir / f"{team}_{cam}.json").read_text())
                            for cam in self.cfg["cameras"]}
            consumers = [("127.0.0.1", self.robot_ports[team])]
            if team == station_team and self.cfg.get("station", True):
                consumers.append(("127.0.0.1", self.station_port))
            self.deployments[team] = BeaconDeployment(section, team, calibrations, tokens.get(team, ""), None,
                                                      self.out / team, key=self.keys[team], consumers=consumers,
                                                      own_receiver=False, camera_base_port=self.base_port,
                                                      env_hook=env_hook, port=self._port)

    def close(self):
        summaries = {}
        for team, deployment in self.deployments.items():
            deployment.close()
            summary = deployment.summary()
            (self.out / team / "summary.json").write_text(json.dumps(summary, indent=1, default=str))
            nodes = summary["nodes"]
            summaries[team] = {
                "batches": sum((n or {}).get("batches", 0) for n in nodes.values()),
                "reboots": sum((n or {}).get("reboots", 0) for n in nodes.values()),
                "bytes_sent": sum((n or {}).get("bytes_sent", 0) for n in nodes.values()),
                "network": {k: (summary["network"] or {}).get(k) for k in
                                               ("received", "forwarded", "dropped_loss", "dropped_burst",
                                                "dropped_outage", "dropped_queue")},
                "out": str(self.out / team)}
        return summaries
