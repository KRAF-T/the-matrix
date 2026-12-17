from __future__ import annotations

"""Interfaces for independent perception and control implementations."""
from typing import Protocol, Iterator
from .contracts import CameraFrame, LidarScan, WheelEncoderSample, RobotCommand


class SensorSource(Protocol):
    def measurements(self) -> Iterator[CameraFrame | LidarScan | WheelEncoderSample]: ...
    def close(self) -> None: ...


class RobotActuator(Protocol):
    def send(self, command: RobotCommand) -> None: ...
    def close(self) -> None: ...
