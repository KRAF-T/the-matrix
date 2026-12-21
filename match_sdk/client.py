"""Thin robot-scoped wrapper over the existing sensor-foundations transport."""
from dataclasses import dataclass
import math
import os
import sys
import time

from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource


MATCH_DURATION_S = 100.0

# Simulated identification plates; the real assignment depends on the organiser.
TEAM_MARKER_IDS = {'yellow': 6, 'blue': 1}


@dataclass(frozen=True)
class GripperState:
    """Gripper feedback. ``holding`` is a simulated abstraction (no hardware equivalent without a presence sensor)."""
    height_m: float
    target_height_m: float
    status: str
    holding: bool


@dataclass(frozen=True)
class MatchStatus:
    """Match clock (simulation seconds), lifecycle and this robot's gripper feedback."""
    time_s: float
    started: bool
    ended: bool
    lifecycle: str
    end_reason: str
    gripper: GripperState
    raw: dict

    @property
    def remaining_s(self):
        """Simulation seconds left in the official 100 s match (0 once ended)."""
        return 0.0 if self.ended else max(0.0, MATCH_DURATION_S - self.time_s)


class SensorStream:
    """Iterable sensor feed of a robot; closing it does not close the command connection."""
    def __init__(self, source):
        self._source = source

    def measurements(self):
        return self._source.measurements()

    def close(self):
        self._source.close()


def _script_name():
    main = sys.modules.get('__main__')
    spec = getattr(main, '__spec__', None)
    if spec is not None and spec.name and spec.name != '__main__':
        return spec.name  # python -m package.module
    argv0 = sys.argv[0] if sys.argv else ''
    return os.path.splitext(os.path.basename(argv0))[0] if argv0 and argv0 != '-c' else ''


def program_identity(program=None):
    """Self-description sent to the simulator: explicit values, then MATRIX_PROGRAM_* variables, else empty."""
    program = dict(program or {})
    unknown = set(program) - {'name', 'version', 'author'}
    if unknown:
        raise ValueError(f'unknown program fields: {sorted(unknown)}')
    info = {'language': 'Python'}
    for field in ('name', 'version', 'author'):
        value = program.get(field)
        if value is None:
            value = os.environ.get('MATRIX_PROGRAM_' + field.upper(), '')
        if not isinstance(value, str):
            raise ValueError(f'program {field} must be a string')
        info[field] = value
    if not info['name']:
        info['name'] = _script_name()
    return info


def _supervised_port(team, variable):
    """Port the supervisor assigned to this process for ``team`` (MATRIX_TEAM must match), else None.

    Without it a program that does not take the ports on its command line would talk to whatever listens on the
    default ports, which is another match when several run on one machine."""
    value = os.environ.get(variable)
    if value and os.environ.get('MATRIX_TEAM') == team and value.isdigit():
        return int(value)
    return None


class MatchRobot:
    """One controller connection; use one instance per robot and process.

    TCP ports are loopback-only. The supervisor enables team tokens by default;
    direct Godot launches require --controller-auth to enable them. Tokens do
    not isolate untrusted processes running as the same operating-system user.
    """
    def __init__(self, team, *, host='127.0.0.1', command_port=None,
                 camera_port=None, timeout=5.0, token=None, program=None):
        """``program``: optional ``{'name', 'version', 'author'}`` shown on the dashboard under "programme
        connecté". Missing keys fall back to ``MATRIX_PROGRAM_NAME`` / ``_VERSION`` / ``_AUTHOR``, the name to the
        script's name; the language is always "Python". Unknown fields stay empty."""
        if team not in ('yellow', 'blue'):
            raise ValueError('team must be yellow or blue')
        info = program_identity(program)
        self.team = team
        self.connection = SimulationConnection(host=host, port=command_port or _supervised_port(team, 'MATRIX_COMMAND_PORT') or (8766 if team == 'yellow' else 8767), timeout=timeout, token=token)
        self.source = None
        try:
            # Current camera receiver is loopback-only, independently of host.
            if host != '127.0.0.1':
                raise ValueError('camera transport currently supports loopback only')
            self.source = SimulationSensorSource(self.connection, camera_port=camera_port or _supervised_port(team, 'MATRIX_CAMERA_PORT') or (8765 if team == 'yellow' else 8768))
        except Exception:
            self.connection.close()
            raise
        self._closed = False
        self.last_status = None
        try:
            self.connection.request('identify', **info)
        except RuntimeError:
            pass  # simulator without "identify": the dashboard just shows no program details

    def _track(self, result):
        if not isinstance(result, dict):
            return None
        g = result.get('gripper') or {}
        self.last_status = MatchStatus(
            float(result.get('time', 0.0)), bool(result.get('started')), bool(result.get('ended')),
            str(result.get('lifecycle', '')), str(result.get('end_reason', '')),
            GripperState(float(g.get('height', 0.0)), float(g.get('target_height', 0.0)), str(g.get('status', '')), bool(g.get('holding', False))),
            result)
        return self.last_status

    @property
    def marker_id(self):
        """ArUco ID of this robot's identification plate (simulated assignment: yellow 6, blue 1)."""
        return TEAM_MARKER_IDS[self.team]

    @property
    def configuration(self):
        """Copy of the robot's sensor and drivetrain configuration (geometry, rates)."""
        import copy
        return copy.deepcopy(self.connection.configuration)

    @property
    def imu_mount(self):
        return self.connection.imu_mount

    @property
    def gravity_m_s2(self):
        return self.connection.gravity_m_s2

    def clock_offset(self, attempts=8):
        """Estimate ``(offset_s, error_bound_s)`` where offset = this process's ``time.monotonic()`` minus the
        simulator's monotonic clock, so ``acquisition_monotonic_us / 1e6 + offset`` is a sample's acquisition
        instant on your clock (same machine). Use it to measure delivery latency."""
        return self.connection.clock_offset(attempts)

    def transport_timing(self):
        """Wall-time latency summary of this robot's command connection, in milliseconds:
        ``rtt.<action>`` (request sent to response received) and ``lock_wait.<action>`` (time a request waited for
        another one on the same connection, such as the background sensor poll). Count, mean, p50, p95, p99, max."""
        return self.connection.timing.summary()

    def start_sensors(self):
        """Start (once) and return a ``SensorCache``; do not combine with direct ``measurements()`` use."""
        if getattr(self, '_cache', None) is None:
            from .sensors import SensorCache
            self._cache = SensorCache(self)
        return self._cache

    def sensor_stream(self):
        """Sensor feed object for background consumers (``measurements()``/``close()``)."""
        return SensorStream(self.source)

    @property
    def session_id(self):
        return self.source.session_id

    @property
    def match_session_id(self):
        return self.connection.match_session_id

    @property
    def owner_id(self):
        return self.connection.owner_id

    @property
    def camera_calibrations(self):
        return dict(self.source.calibrations)

    def inventory(self):
        """Return enabled sensors and camera IDs from the active configuration."""
        settings = self.connection.configuration['simulation']
        return {'cameras': tuple(self.source.calibrations),
                'lidar': bool(settings.get('lidar_enabled', True)),
                'imu': bool(settings.get('imu_enabled', True)),
                'wheel_encoders': bool(settings.get('encoders_enabled', True))}

    def experimental_hardware_samples(self):
        """Consume opt-in physical range, depth-map and binary-contact samples.

        This independent polling channel has bounded buffering and is not part of
        ``measurements()`` or session recording. Distances are metres, times are
        simulation seconds; see configuration for sensor frames and geometry.
        """
        response = self.connection.request('hardware_samples')
        if response.get('hardware_owner_id') != self.team:
            raise ValueError('hardware sensor owner does not match robot')
        if response.get('hardware_session_id') != self.session_id:
            raise ValueError('hardware sensor session does not match robot')
        if response.get('hardware_match_session_id', '') != self.match_session_id:
            raise ValueError('hardware sensor match session does not match robot')
        samples = response['hardware_samples']
        if any(sample.get('team') != self.team for sample in samples):
            raise ValueError('hardware sample team does not match robot')
        return samples

    def ready(self):
        """Signal readiness; both controllers must signal before the clock runs."""
        return self._track(self.connection.request('start'))

    def status(self):
        """Get shared clock and lifecycle plus this robot's gripper feedback."""
        return self._track(self.connection.request('status'))

    def wait_started(self, timeout=30.0, poll_interval=0.05):
        """Wait using wall-clock time; raise TimeoutError if the other side is absent."""
        if timeout <= 0 or poll_interval <= 0:
            raise ValueError('timeouts must be positive')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.status()
            if status.started:
                return status
            if status.ended:
                raise RuntimeError('match already ended')
            time.sleep(min(poll_interval, max(0.0, deadline - time.monotonic())))
        raise TimeoutError('other controller did not become ready')

    def drive(self, forward=0.0, right=0.0, turn=0.0):
        """Request normalized chassis motion; renew before 0.5 simulation seconds."""
        values = (forward, right, turn)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) and -1 <= v <= 1 for v in values):
            raise ValueError('motion commands must be finite values in [-1, 1]')
        return self._track(self.connection.request('drive', forward=forward, right=right, turn=turn))

    def set_wheels(self, front_left=0.0, rear_left=0.0, front_right=0.0, rear_right=0.0):
        """Command the four Mecanum motors independently.

        Values are normalized to [-1, 1] of the maximum wheel speed (0.35 m/s at
        the wheel rim, about 8.33 rad/s); positive rolls the wheel forward.
        This replaces any chassis ``drive`` command and, like it, must be
        renewed before 0.5 simulation seconds or the motors stop.
        """
        values = (front_left, rear_left, front_right, rear_right)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) and -1 <= v <= 1 for v in values):
            raise ValueError('wheel commands must be finite values in [-1, 1]')
        return self._track(self.connection.request('wheels', fl=front_left, rl=rear_left, fr=front_right, rr=rear_right))

    def stop(self):
        return self._track(self.connection.request('stop'))

    def gripper(self, command):
        if command not in ('open', 'close', 'lift', 'lift_stack', 'level1', 'level2', 'level3'):
            raise ValueError('unknown gripper command')
        return self._track(self.connection.request('gripper', command=command))

    def measurements(self):
        """Yield timestamped camera, LiDAR, IMU and encoder contracts once."""
        return self.source.measurements()

    def close(self):
        if not self._closed:
            self._closed = True
            try:
                if getattr(self, '_cache', None) is not None:
                    self._cache.close()
                else:
                    self.source.close()
            finally:
                self.connection.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
