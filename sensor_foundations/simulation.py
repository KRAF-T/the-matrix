"""Experimental match-mode actuator and encoder polling adapter.

Camera and LiDAR acquisition are not yet exposed by this adapter.
"""
from __future__ import annotations

import json
import socket
from .contracts import RobotCommand, WheelEncoderSample, from_json


class SimulationConnection:
    def __init__(self, host="127.0.0.1", port=8766, timeout=5.0):
        self.socket = socket.create_connection((host, port), timeout)
        self.stream = self.socket.makefile("rb")

    def request(self, action, **values):
        message = json.dumps({"action": action, "sensor_only": True, **values}, allow_nan=False).encode() + b"\n"
        self.socket.sendall(message)
        line = self.stream.readline(1_000_001)
        if not line or len(line) > 1_000_000 or not line.endswith(b"\n"):
            raise ConnectionError("missing or oversized simulator response")
        result = json.loads(line)
        if "odometry" in result:
            raise ValueError("unsafe legacy simulator response includes ground truth")
        if not result["ok"]:
            raise RuntimeError(result["error"])
        return result

    def start(self):
        self.request("start")

    def send(self, command: RobotCommand):
        self.request("drive", forward=command.forward, right=command.right, turn=command.turn)
        if command.gripper is not None:
            self.request("gripper", command=command.gripper)

    def encoder_samples(self):
        response = self.request("encoder_samples")
        return [from_json(WheelEncoderSample, json.dumps(item)) for item in response["encoder_samples"]]

    def close(self):
        try:
            self.request("stop")
        except (OSError, RuntimeError, ConnectionError, ValueError):
            pass
        finally:
            self.stream.close()
            self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
