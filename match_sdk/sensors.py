"""Background cache of the latest measurement of each sensor.

A robot program that does not want to manage the ``measurements()`` iterator
itself can start one ``SensorCache`` per robot and read the most recent sample,
its age and its effective rate whenever it wants. All times are simulation
seconds from the sample metadata (acquisition time); ages are relative to the
newest acquisition time seen so far, so a stalled sensor is detected even if the
match clock keeps running (use ``MatchRobot.status().time_s`` for the clock).
"""
import collections
import threading

from sensor_foundations.contracts import CameraFrame, ImuSample, LidarScan, WheelEncoderSample

HISTORY = 32


def kind_of(sample):
    return {CameraFrame: 'camera', ImuSample: 'imu', LidarScan: 'lidar', WheelEncoderSample: 'encoders'}[type(sample)]


class SensorCache:
    def __init__(self, robot):
        self._robot = robot
        self._lock = threading.Lock()
        self._latest = {}
        self._times = collections.defaultdict(lambda: collections.deque(maxlen=HISTORY))
        self._counts = collections.Counter()
        self._newest = 0.0
        self.error = None
        self._stream = robot.sensor_stream()
        self._thread = threading.Thread(target=self._run, daemon=True, name='match-sensor-cache')
        self._thread.start()

    def _run(self):
        try:
            for sample in self._stream.measurements():
                key = sample.metadata.sensor_id
                t = sample.metadata.acquisition_time_s
                with self._lock:
                    self._latest[key] = sample
                    self._times[key].append(t)
                    self._counts[key] += 1
                    self._newest = max(self._newest, t)
        except BaseException as exc:      # surfaced through .error and .check()
            self.error = exc

    def check(self):
        """Raise the error that stopped the sensor feed (disconnection, session change), if any."""
        if self.error is not None:
            raise self.error

    def ids(self):
        with self._lock:
            return tuple(self._latest)

    def latest(self, sensor_id):
        """Most recent sample for ``sensor_id`` (``lidar``, ``imu``, ``wheel_encoders`` or a camera ID), or ``None``."""
        with self._lock:
            return self._latest.get(sensor_id)

    def age_s(self, sensor_id):
        """Simulation seconds between the newest sample of any sensor and this sensor's latest; ``None`` if never seen."""
        with self._lock:
            sample = self._latest.get(sensor_id)
            return None if sample is None else max(0.0, self._newest - sample.metadata.acquisition_time_s)

    def rate_hz(self, sensor_id):
        """Effective rate over the last samples, in simulation time."""
        with self._lock:
            times = self._times.get(sensor_id)
            if not times or len(times) < 2 or times[-1] <= times[0]:
                return 0.0
            return (len(times) - 1) / (times[-1] - times[0])

    def count(self, sensor_id):
        with self._lock:
            return self._counts[sensor_id]

    def is_stale(self, sensor_id, max_age_s):
        age = self.age_s(sensor_id)
        return age is None or age > max_age_s

    def close(self):
        self._stream.close()
