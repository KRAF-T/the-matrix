from __future__ import annotations

"""Version 1 transport-independent measurement and command contracts.

Times are seconds on the source's simulation or acquisition clock, not wall time.
Delivery timestamps, when available, belong to the consumer's monotonic clock and
must not be subtracted from acquisition timestamps without clock synchronization.
"""
from dataclasses import asdict, dataclass
import json
from typing import Any

SCHEMA_VERSION = 1


@dataclass(frozen=True)
class Metadata:
    sensor_id: str
    sequence: int
    acquisition_time_s: float
    frame_id: str
    valid: bool = True
    schema_version: int = SCHEMA_VERSION
    session_id: str = ""
    acquisition_monotonic_us: int | None = None
    # Empty for legacy recordings; together these scope sensor_id and sequence.
    match_session_id: str = ""
    owner_id: str = ""

    def __post_init__(self):
        if self.schema_version != SCHEMA_VERSION:
            raise ValueError("unsupported schema version")
        if not self.sensor_id or not self.frame_id or self.sequence < 0 or self.acquisition_time_s < 0:
            raise ValueError("invalid measurement metadata")
        if not isinstance(self.match_session_id, str) or not isinstance(self.owner_id, str) or bool(self.match_session_id) != bool(self.owner_id):
            raise ValueError("match and owner identity must be supplied together")


@dataclass(frozen=True)
class CameraCalibration:
    calibration_id: str
    width: int
    height: int
    intrinsic_matrix: tuple[tuple[float, ...], ...]
    distortion_model: str
    distortion_coefficients: tuple[float, ...]
    parent_frame: str
    # Rigid transformation from the optical frame to parent_frame, row-major 4x4.
    parent_from_optical: tuple[tuple[float, ...], ...]


@dataclass(frozen=True)
class CameraFrame:
    metadata: Metadata
    camera_id: str
    encoding: str
    width: int
    height: int
    calibration_id: str
    image: bytes


@dataclass(frozen=True)
class WheelEncoderSample:
    metadata: Metadata
    wheel_ids: tuple[str, ...]
    cumulative_ticks: tuple[int, ...]
    ticks_per_revolution: int

    def __post_init__(self):
        if self.ticks_per_revolution <= 0 or len(self.wheel_ids) != len(self.cumulative_ticks):
            raise ValueError("invalid encoder sample")


@dataclass(frozen=True)
class ImuSample:
    metadata: Metadata
    angular_velocity_rad_s: tuple[float, float, float]
    specific_force_m_s2: tuple[float, float, float]

    def __post_init__(self):
        import math
        if (len(self.angular_velocity_rad_s) != 3 or len(self.specific_force_m_s2) != 3
                or not all(math.isfinite(value) for value in self.angular_velocity_rad_s + self.specific_force_m_s2)):
            raise ValueError("invalid IMU sample")


@dataclass(frozen=True)
class LidarScan:
    metadata: Metadata
    scan_id: int
    start_time_s: float
    end_time_s: float
    distances_m: tuple[float, ...]
    angle_min_rad: float
    angle_increment_rad: float
    point_time_offsets_s: tuple[float, ...]
    min_range_m: float
    max_range_m: float
    valid_points: tuple[bool, ...]
    intensity: tuple[float, ...] | None = None

    def __post_init__(self):
        n = len(self.distances_m)
        if (self.start_time_s > self.end_time_s or len(self.point_time_offsets_s) != n
                or len(self.valid_points) != n or (self.intensity is not None and len(self.intensity) != n)):
            raise ValueError("invalid lidar scan")


@dataclass(frozen=True)
class RobotCommand:
    forward: float = 0.0
    right: float = 0.0
    turn: float = 0.0
    gripper: str | None = None
    schema_version: int = SCHEMA_VERSION


def to_json(value: Any) -> str:
    """Serialize a contract; binary image data is encoded explicitly as base64."""
    import base64
    def encode(item):
        if isinstance(item, bytes):
            return {"base64": base64.b64encode(item).decode("ascii")}
        raise TypeError(type(item).__name__)
    return json.dumps(asdict(value), default=encode, allow_nan=False, separators=(",", ":"))


def from_json(cls, payload: str):
    """Deserialize a known contract type, rejecting unknown schema versions."""
    import base64
    value = json.loads(payload)
    if "metadata" in value:
        value["metadata"] = Metadata(**value["metadata"])
    if cls is CameraFrame:
        value["image"] = base64.b64decode(value["image"]["base64"], validate=True)
    for key in ("wheel_ids", "cumulative_ticks", "distances_m", "point_time_offsets_s", "valid_points", "intensity", "distortion_coefficients", "angular_velocity_rad_s", "specific_force_m_s2"):
        if key in value and value[key] is not None:
            value[key] = tuple(value[key])
    for key in ("intrinsic_matrix", "parent_from_optical"):
        if key in value:
            value[key] = tuple(tuple(row) for row in value[key])
    if "schema_version" in value and value["schema_version"] != SCHEMA_VERSION:
        raise ValueError("unsupported schema version")
    return cls(**value)
