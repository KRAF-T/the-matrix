"""Experimental match-mode actuator and encoder polling adapter.

The separate camera stream supplies images and LiDAR; encoder polling shares the control connection.
"""
from __future__ import annotations

import json
import socket
import math
import os
import time
import threading
import queue
from .timing import TimingStats
from .contracts import (RobotCommand, WheelEncoderSample, CameraCalibration, CameraFrame, LidarScan, Metadata, ImuSample, from_json)


class SimulationConnection:
    def __init__(self, host="127.0.0.1", port=8766, timeout=5.0, token=None):
        self.auth_token = os.environ.get("MATRIX_ROBOT_TOKEN", "") if token is None else token
        if not isinstance(self.auth_token, str):
            raise ValueError("controller token must be a string")
        self.socket = socket.create_connection((host, port), timeout)
        # Request/response protocol: a small command must leave at once, not wait for Nagle's algorithm.
        # MATRIX_TCP_NODELAY=0 restores the previous behaviour (diagnostic comparison only).
        if os.environ.get("MATRIX_TCP_NODELAY", "1") != "0":
            self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.stream = self.socket.makefile("rb")
        self._lock = threading.Lock()
        # Wall-time instrumentation, milliseconds: ``lock_wait.<action>`` (waiting for another request on this
        # connection, e.g. the sensor poller) and ``rtt.<action>`` (send to complete response line).
        self.timing = TimingStats()
        if self.auth_token:
            try:
                self.request("authenticate", token=self.auth_token)
            except BaseException:
                self.stream.close()
                self.socket.close()
                raise

    def request(self, action, **values):
        message = json.dumps({"action": action, "sensor_only": True, **values}, allow_nan=False).encode() + b"\n"
        waiting = time.perf_counter()
        with self._lock:
            sent = time.perf_counter()
            self.socket.sendall(message)
            line = self.stream.readline(16_000_001)
            received = time.perf_counter()
        timing = getattr(self, "timing", None)
        if timing is not None:
            timing.add("lock_wait." + action, 1000.0 * (sent - waiting))
            timing.add("rtt." + action, 1000.0 * (received - sent))
        if not line or len(line) > 16_000_000 or not line.endswith(b"\n"):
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
        self.configuration = data.get("configuration")
        self.lidar_hz = data.get("lidar_hz", 10)
        self.imu_mount = data.get("imu_mount")
        self.gravity_m_s2 = data.get("gravity_m_s2")
        self.session_id = data["session_id"]
        self.match_session_id = data.get("match_session_id", "")
        self.owner_id = data.get("owner_id", "")
        if bool(self.match_session_id) != bool(self.owner_id):
            raise ValueError("incomplete simulator identity")
        return data["session_id"], {name: from_json(CameraCalibration, json.dumps(value))
                                    for name, value in data["calibrations"].items()}

    def _decode_sample(self, cls, item):
        sample = from_json(cls, json.dumps(item))
        expected_match = getattr(self, "match_session_id", "")
        if expected_match and (sample.metadata.match_session_id != expected_match
                               or sample.metadata.owner_id != self.owner_id
                               or sample.metadata.session_id != self.session_id):
            raise ValueError("measurement identity does not match assigned robot")
        return sample

    def encoder_samples(self):
        response = self.request("encoder_samples")
        return [self._decode_sample(WheelEncoderSample, item) for item in response["encoder_samples"]]

    def sensor_samples(self):
        response = self.request("sensor_samples")
        return ([self._decode_sample(WheelEncoderSample, item) for item in response["encoder_samples"]]
                + [self._decode_sample(ImuSample, item) for item in response["imu_samples"]]
                + [self._decode_sample(LidarScan, item) for item in response["lidar_samples"]])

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
    """Poll encoders independently of a bounded, reconnecting camera receiver.

    This is a single-consumer iterator. By default camera queue overflow drops
    oldest packets. With lossless=True, the receiver blocks on a full queue so
    TCP can backpressure a compatible source. Close it before its connection.
    """
    def __init__(self, connection, camera_port=8765, poll_interval=0.02, lossless=False):
        if poll_interval <= 0:
            raise ValueError("poll_interval must be positive")
        self.connection = connection
        self.session_id, self.calibrations = connection.calibrations()
        self.camera_port = camera_port
        self.poll_interval = poll_interval
        self.lossless = lossless
        self._last_scan_time = None
        self._stop = threading.Event()
        self._queue = queue.Queue(maxsize=8)
        self.dropped_packets = 0
        self._worker = None

    def _receive(self):
        from camera_stream import frames
        while not self._stop.is_set():
            source = frames(self.camera_port, timeout=0.5, token=getattr(self.connection, "auth_token", ""))
            try:
                for frame in source:
                    if self._stop.is_set():
                        return
                    if self.lossless:
                        while not self._stop.is_set():
                            try:
                                self._queue.put(frame, timeout=0.1)
                                break
                            except queue.Full:
                                continue
                        continue
                    try:
                        self._queue.put_nowait(frame)
                    except queue.Full:
                        try:
                            self._queue.get_nowait()
                        except queue.Empty:
                            pass
                        self.dropped_packets += 1
                        self._queue.put_nowait(frame)
            except (OSError, EOFError, ValueError):
                pass
            finally:
                source.close()
            self._stop.wait(0.1)

    def _decode_frame(self, frame):
        if frame.session_id is not None and frame.session_id != self.session_id:
            raise RuntimeError("simulation session changed; reconnect sensor source")
        for camera_id, jpeg in frame.jpeg.items():
            calibration = self.calibrations[camera_id]
            if frame.calibration_ids is not None and frame.calibration_ids[camera_id] != calibration.calibration_id:
                raise ValueError("camera calibration changed; reconnect sensor source")
            info = frame.camera_metadata[camera_id] if frame.camera_metadata else None
            if info is not None and (info["width"], info["height"]) != (calibration.width, calibration.height):
                raise ValueError("camera resolution does not match calibration")
            match_id = getattr(self.connection, "match_session_id", "")
            owner_id = getattr(self.connection, "owner_id", "")
            shared_central = (camera_id == "central" and
                              getattr(self.connection, "configuration", {}).get("simulation", {}).get("central_camera_owner") == "both")
            expected_owner = "shared" if shared_central else owner_id
            if match_id and (info is None or info.get("match_session_id") != match_id or info.get("owner_id") != expected_owner):
                raise ValueError("camera identity does not match assigned robot")
            meta = Metadata(camera_id, frame.camera_sequences[camera_id] if frame.camera_sequences else frame.frame_id, frame.time_s,
                            "camera_" + camera_id, valid=info["valid"] if info else True,
                            session_id=self.session_id, acquisition_monotonic_us=frame.acquisition_monotonic_us,
                            match_session_id=match_id, owner_id=expected_owner)
            yield CameraFrame(meta, camera_id, "jpeg", calibration.width,
                              calibration.height, calibration.calibration_id, jpeg)

    def measurements(self):
        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("sensor source is already consumed or closed")
        self._worker = threading.Thread(target=self._receive, daemon=True, name="sensor-camera")
        self._worker.start()
        next_poll = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_poll:
                samples = sorted(self.connection.sensor_samples(), key=lambda sample: sample.metadata.acquisition_time_s)
                for sample in samples:
                    if self._stop.is_set():
                        return
                    yield sample
                next_poll = time.monotonic() + self.poll_interval
            try:
                frame = self._queue.get(timeout=max(0.0, next_poll - time.monotonic()))
            except queue.Empty:
                continue
            yield from self._decode_frame(frame)

    def close(self):
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=2.0)
            if self._worker.is_alive():
                raise RuntimeError("camera receiver did not stop")
