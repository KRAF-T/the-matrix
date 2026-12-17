"""Experimental match-mode actuator and encoder polling adapter.

The separate camera stream supplies images and LiDAR; encoder polling shares the control connection.
"""
from __future__ import annotations

import json
import socket
import math
import time
from .contracts import (RobotCommand, WheelEncoderSample, CameraCalibration, CameraFrame, LidarScan, Metadata, from_json)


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

    def clock_offset(self, attempts=8):
        """Estimate client monotonic minus simulator monotonic; return offset and RTT/2 bound."""
        samples = []
        for _ in range(attempts):
            before = time.monotonic()
            stamp = self.request("clock_sync")["monotonic_us"] / 1e6
            after = time.monotonic()
            samples.append((after - before, (after + before) / 2 - stamp))
        rtt, offset = min(samples)
        return offset, rtt / 2

    def start(self):
        self.request("start")

    def send(self, command: RobotCommand):
        self.request("drive", forward=command.forward, right=command.right, turn=command.turn)
        if command.gripper is not None:
            self.request("gripper", command=command.gripper)

    def calibrations(self):
        data = self.request("calibrations")
        self.lidar_hz = data.get("lidar_hz", 10)
        return data["session_id"], {name: from_json(CameraCalibration, json.dumps(value))
                                    for name, value in data["calibrations"].items()}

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


class SimulationSensorSource:
    """Consume the camera TCP stream and poll encoders through a shared connection.

    Camera and encoder delivery can be delayed; sequence numbers expose losses.
    LiDAR scans attached to multiple camera frames are yielded only once.
    """
    def __init__(self, connection, camera_port=8765):
        from camera_stream import frames
        self.connection = connection
        self.session_id, self.calibrations = connection.calibrations()
        self._frames = frames(camera_port)
        self._last_scan_time = None

    def measurements(self):
        for frame in self._frames:
            for camera_id, jpeg in frame.jpeg.items():
                calibration = self.calibrations[camera_id]
                meta = Metadata(camera_id, frame.camera_sequences[camera_id] if frame.camera_sequences else frame.frame_id, frame.time_s,
                                "camera_" + camera_id, session_id=self.session_id,
                                acquisition_monotonic_us=frame.acquisition_monotonic_us)
                yield CameraFrame(meta, camera_id, "jpeg", calibration.width,
                                  calibration.height, calibration.calibration_id, jpeg)
            if frame.lidar is not None and frame.lidar_time_s and frame.lidar_time_s != self._last_scan_time:
                self._last_scan_time = frame.lidar_time_s
                count = len(frame.lidar)
                seq = max(0, round(frame.lidar_time_s * getattr(self.connection, "lidar_hz", 10)) - 1)
                meta = Metadata("lidar", seq, frame.lidar_time_s, "lidar", session_id=self.session_id,
                                acquisition_monotonic_us=frame.lidar_monotonic_us)
                # Match mode computes all rays from the current pose in one physics step.
                yield LidarScan(meta, seq, frame.lidar_time_s, frame.lidar_time_s,
                                frame.lidar, 0.0, -2 * math.pi / count, (0.0,) * count,
                                0.02, 12.0, tuple(distance > 0 for distance in frame.lidar))
            yield from self.connection.encoder_samples()

    def close(self):
        self._frames.close()
