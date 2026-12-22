"""Runtime loop: sensors -> estimation/perception -> strategy -> actuation.

Inputs are limited to a ``SensorSource`` (contracts), camera calibrations, the
run configuration (static field map, known start pose), and a ``RobotInterface``
(actuation, match clock, actuator feedback).  No ground truth is reachable from
here: this module does not import ``autonomy.evaluation``.
"""
from __future__ import annotations

import collections
import math
import time
from dataclasses import dataclass, field

from sensor_foundations.contracts import CameraFrame, ImuSample, LidarScan, WheelEncoderSample

from .acquisition import FaultInjector, SensorPump
from .control import BodyCommand
from .estimator import EstimatorConfig, StateEstimator
from .field import YELLOW_START_POSE
from .imu import GyroHeading
from .field import team_landmarks
from .lidar import LandmarkLocalizer, LidarConfig, LidarPerception
from .manipulation import GripperSequencer
from .odometry import MecanumOdometry, WheelGeometry
from .strategy import Context, MatchStrategy, StrategyConfig
from .vision import view_obstructed, STONE_MARKER_ID, STONE_MARKER_SIZE_M, MarkerDetector, stone_hypotheses


@dataclass
class ControllerConfig:
    tick_s: float = 0.02
    estimate_log_period_s: float = 0.05
    # Inline beacon processing (architecture before DISTRIBUTED-PERCEPTION-001, kept for comparison): fixed
    # cameras whose raw frames reach the controller and are analysed in its loop.  Empty disables.
    beacon_cameras: list = field(default_factory=list)   # e.g. ["central"]
    beacon_period_s: float = 0.2
    beacon_fusion: dict = field(default_factory=dict)    # beacons.fusion.FusionConfig, both architectures
    beacon_robot_method: str = "plane"                   # beacons.perception: "plane" or "pnp"
    start_timeout_wall_s: float = 60.0   # wait for the other controller before the clock starts
    team: str = "yellow"           # frame in which the strategy works; same code plays both teams
    robot_tag_id: int = 6           # identification plate of this robot (SDK: MatchRobot.marker_id)
    observation_memory_s: float = 1.5
    lidar_landmarks: bool = True


class AutonomousController:
    def __init__(self, robot, source, calibrations, configuration, log, *, recorder=None,
                 strategy_config: StrategyConfig | None = None, estimator_config: EstimatorConfig | None = None,
                 lidar_config: LidarConfig | None = None, controller_config: ControllerConfig | None = None,
                 faults: FaultInjector | None = None, imu_mount=None, gravity=9.8, frame_sink=None, strategy_factory=None,
                 observation_source=None):
        self.robot = robot
        self.calibrations = calibrations
        self.log = log
        self.recorder = recorder
        self.cfg = controller_config or ControllerConfig()
        self.faults = faults
        self.frame_sink = frame_sink
        self.pump = SensorPump(source)
        self.odometry = MecanumOdometry(WheelGeometry.from_configuration(configuration))
        self.gyro = GyroHeading(imu_mount, gravity)
        self.estimator = StateEstimator(YELLOW_START_POSE, self.odometry, self.gyro, estimator_config)
        self.lidar = LidarPerception(lidar_config)
        self.landmarks = LandmarkLocalizer(team_landmarks(self.cfg.team))
        self._last_stationary = None
        self.detector = MarkerDetector()
        from beacons.fusion import BeaconFusion, FusionConfig
        # Distributed perception: ``observation_source`` (beacons.receiver.ObservationReceiver) delivers the
        # beacons' observation batches; no fixed-camera image is needed by the match code.
        self.observation_source = observation_source
        self.fusion = BeaconFusion(self.estimator, self.cfg.team, log, FusionConfig(**self.cfg.beacon_fusion))
        self.beacon_pipelines = {}
        self.gripper = GripperSequencer(robot)
        strategy_config = strategy_config or StrategyConfig()
        self.strategy = strategy_factory(strategy_config, log) if strategy_factory else MatchStrategy(strategy_config, log)
        self.hardware_descriptors = configuration.get('experimental_hardware_sensors', [])
        self.range_mode = strategy_config.range_final_mode
        self.range_enabled = strategy_config.range_final_mode != 'off'
        self.next_hardware_poll = 0.0
        self.observations: collections.deque = collections.deque()
        self.robot_camera_time = None
        self.camera_obstructed = False
        self.last_beacon = {}
        self.beacon_fix_time = None
        self.match_time = 0.0
        self.timing = collections.defaultdict(lambda: [0, 0.0, 0.0])  # count, total, max
        self.counts = collections.Counter()
        self.stationary_bias = True
        # Control-loop instrumentation (CONTROL-LOOP-STABILITY-001): wall and simulated loop periods, bridge round
        # trip, age of the pose given to the strategy, sensor delivery latency and sequence gaps.
        from sensor_foundations.timing import TimingStats
        self.loop_stats = TimingStats()
        self.clock_offset_s = None
        self._last_seq = {}
        self.sequence_gaps = collections.Counter()

    # -- timing helper ---------------------------------------------------------------
    def _timed(self, key, fn, *args):
        t0 = time.perf_counter()
        out = fn(*args)
        dt = time.perf_counter() - t0
        rec = self.timing[key]
        rec[0] += 1
        rec[1] += dt
        rec[2] = max(rec[2], dt)
        return out

    # -- per-measurement processing --------------------------------------------------------
    def _track_delivery(self, item, now_mono):
        meta = item.metadata
        key = meta.sensor_id
        last = self._last_seq.get(key)
        if last is not None and meta.sequence > last + 1:
            self.sequence_gaps[key] += meta.sequence - last - 1
        if last is None or meta.sequence > last:
            self._last_seq[key] = meta.sequence
        acquired = getattr(meta, "acquisition_monotonic_us", None)
        if self.clock_offset_s is not None and acquired:
            self.loop_stats.add("delivery_ms." + key, 1000.0 * (now_mono - (acquired / 1e6 + self.clock_offset_s)))

    def _handle(self, item):
        self.counts[type(item).__name__] += 1
        if self.recorder is not None:
            self.recorder.write(item)
        if isinstance(item, WheelEncoderSample):
            self._timed("encoders", self.estimator.on_encoders, item)
        elif isinstance(item, ImuSample):
            if self.strategy.state == "INIT" and self.stationary_bias:
                self.gyro.observe_stationary(item)
            self._timed("imu", self.estimator.on_imu, item)
        elif isinstance(item, LidarScan):
            clusters = self._timed("lidar", self.lidar.process, item, self._pose_at)
            if self.cfg.lidar_landmarks and self.strategy.state != "INIT":
                t = item.metadata.acquisition_time_s
                pose = self.estimator.pose_at(t)
                fix = self.landmarks.correction(self.lidar.outside_clusters, pose, self.estimator.sigma_xy, t,
                                                 math.sqrt(self.estimator.var_yaw))
                if fix is not None:
                    accepted = self.estimator.apply_absolute(t, fix["x"], fix["y"], fix["yaw"], fix["sigma_xy"],
                                                             fix["sigma_yaw"], direction=fix["direction"])
                    self.log("landmark_fix", t=t, accepted=accepted, prior=[pose.x, pose.y, pose.yaw], **fix)
            self.log("lidar", t=item.metadata.acquisition_time_s, seq=item.metadata.sequence,
                     clusters=[list(c) for c in clusters], confirmed=[tr.to_dict() for tr in self.lidar.confirmed()],
                     points=len(self.lidar.last_points_world))
        elif isinstance(item, CameraFrame):
            self._camera(item)

    def _pose_at(self, t):
        return self.estimator.pose_at(t)

    def _camera(self, frame):
        cal = self.calibrations.get(frame.camera_id)
        if cal is None or not frame.metadata.valid:
            self.counts["camera_invalid"] += 1
            return
        t = frame.metadata.acquisition_time_s
        if frame.camera_id == "robot":
            gray = self._timed("jpeg_decode", self.detector.decode, frame)
            obstructed = view_obstructed(gray)
            if obstructed != self.camera_obstructed:
                self.log("camera_obstructed" if obstructed else "camera_clear", t=t)
                self.camera_obstructed = obstructed
            dets = self._timed("aruco_robot", self.detector.detect, gray, cal, {STONE_MARKER_ID: STONE_MARKER_SIZE_M})
            obs = []
            for d in dets:
                o = stone_hypotheses(d, cal, frame.camera_id, t, stats=self.detector.stats)
                if o is not None:
                    obs.append(o)
                    self.observations.append(o)
            self.robot_camera_time = t
            while self.observations and self.observations[0].time_s < t - self.cfg.observation_memory_s:
                self.observations.popleft()
            self.log("vision", t=t, camera="robot", seq=frame.metadata.sequence, detections=len(dets),
                     accepted=[{"c": o.center.tolist(), "level": o.level, "face": o.face, "yaw": o.long_axis_yaw,
                                "err": o.reprojection_px, "amb": o.ambiguity_ratio, "corners": o.corners.tolist()} for o in obs],
                     rejected=len(dets) - len(obs))
            if self.frame_sink is not None:
                self.frame_sink(frame, dets, obs)
        elif frame.camera_id in self.cfg.beacon_cameras:
            last = self.last_beacon.get(frame.camera_id, -1e9)
            if t - last < self.cfg.beacon_period_s:
                return
            self.last_beacon[frame.camera_id] = t
            pipeline = self.beacon_pipelines.get(frame.camera_id)
            if pipeline is None:
                from beacons.perception import DEFAULT_ROBOT_MARKERS, BeaconPipeline
                pipeline = self.beacon_pipelines[frame.camera_id] = BeaconPipeline(
                    self.cfg.team, cal, robot_markers={self.cfg.robot_tag_id: self.cfg.team,
                                                       **{m: t for m, t in DEFAULT_ROBOT_MARKERS.items() if t != self.cfg.team}},
                    camera_id=frame.camera_id,
                    robot_method=self.cfg.beacon_robot_method)
            observations = self._timed("beacon_inline", pipeline.process_jpeg, frame.image, t, frame.metadata.sequence)
            self.fusion.on_observations(observations, self.match_time, beacon_id="inline-" + frame.camera_id)
            self.beacon_fix_time = self.fusion.last_fix_time

    # -- main loop ------------------------------------------------------------------------------
    def run(self, max_wall_s=200.0):
        self.pump.start()
        self.robot.start()
        self.robot.wait_started(timeout=self.cfg.start_timeout_wall_s)
        try:
            offset, bound = self.robot.clock_offset()
            self.clock_offset_s = offset
            self.log("clock_offset", t=0.0, offset_s=offset, bound_s=bound)
        except (AttributeError, RuntimeError, OSError, KeyError):
            self.clock_offset_s = None
        self.log("start", t=0.0)
        wall0 = time.monotonic()
        next_log = 0.0
        command = BodyCommand()
        previous_tick = None
        previous_match_time = None
        try:
            while True:
                tick0 = time.perf_counter()
                if previous_tick is not None:
                    self.loop_stats.add("loop_wall_ms", 1000.0 * (tick0 - previous_tick))
                previous_tick = tick0
                if self.pump.error is not None:
                    self.log("sensor_source_error", t=self.match_time, error=repr(self.pump.error))
                    raise self.pump.error
                items = self.pump.drain()
                items.sort(key=lambda m: m.metadata.acquisition_time_s)
                now_mono = time.monotonic()
                for item in items:
                    self._track_delivery(item, now_mono)
                for item in items:
                    for out in (self.faults.apply(item, self.match_time) if self.faults else (item,)):
                        self._handle(out)
                if self.observation_source is not None:
                    for batch in self.observation_source.drain():
                        self._timed("beacon_fusion", self.fusion.on_batch, batch, self.match_time)
                    self.beacon_fix_time = self.fusion.last_fix_time
                self.estimator.flush(self.match_time)
                # The previous drive/stop response carries the match clock and actuator
                # feedback, so one bridge round trip per tick suffices.
                clock = self.robot.last_clock
                if clock is None:
                    clock = self._timed("bridge_status", self.robot.status)
                self.match_time = clock.time_s
                if clock.ended:
                    self.log("match_ended", t=clock.time_s)
                    break
                snap = self.estimator.snapshot()
                pose_age = self.match_time - snap.time_s if snap.time_s is not None else None
                if pose_age is not None:
                    self.loop_stats.add("pose_age_sim_ms", 1000.0 * pose_age)
                if previous_match_time is not None:
                    self.loop_stats.add("loop_sim_ms", 1000.0 * (self.match_time - previous_match_time))
                previous_match_time = self.match_time
                hardware_samples = []
                polling_phase = (self.range_mode == 'tof' and self.strategy.state == 'ALIGNMENT'
                                 and self.strategy.substep == 2) or (self.range_mode == 'tf_luna_coarse'
                                                                     and self.strategy.state == 'APPROACH')
                if self.range_enabled and polling_phase and self.match_time >= self.next_hardware_poll:
                    self.next_hardware_poll = self.match_time + 0.09
                    if self.hardware_descriptors:
                        try:
                            hardware_samples = self.robot.experimental_hardware_samples()
                            for sample in hardware_samples:
                                self.log('hardware_sample', t=self.match_time, sample=sample)
                        except (RuntimeError, ValueError, KeyError) as exc:
                            self.log('hardware_sensor_error', t=self.match_time, error=str(exc))
                ctx = Context(self.match_time, snap, self.estimator, list(self.observations), self.robot_camera_time,
                              self.estimator.last_encoder_time, self.estimator.last_imu_time, self.lidar, self.gripper,
                              self.beacon_fix_time, self.camera_obstructed, hardware_samples, self.hardware_descriptors,
                              self.fusion.opponents(self.match_time))
                previous_state = self.strategy.state
                command = self._timed("strategy", self.strategy.step, ctx)
                if previous_state == "INIT" and self.strategy.state != "INIT":
                    self.stationary_bias = False
                    self.log("gyro_bias", t=self.match_time, bias=self.gyro.bias, samples=self.gyro.bias_samples)
                f, r, w = command.normalised()
                stationary = command.is_zero
                if stationary != self._last_stationary:
                    self.log("command", t=self.match_time, stationary=stationary)
                    self._last_stationary = stationary
                self.estimator.set_commanded_stationary(stationary, self.match_time)
                bridge0 = time.perf_counter()
                try:
                    if command.is_zero:
                        self._timed("bridge_command", self.robot.stop)
                    else:
                        self._timed("bridge_command", self.robot.drive, f, r, w)
                except RuntimeError as exc:
                    self.log("bridge_error", t=self.match_time, error=str(exc))
                bridge_ms = 1000.0 * (time.perf_counter() - bridge0)
                self.loop_stats.add("bridge_ms", bridge_ms)
                self.log("loop", t=self.match_time, wall=round(tick0 - wall0, 5), bridge_ms=round(bridge_ms, 3),
                         pose_t=snap.time_s, x=snap.pose.x, y=snap.pose.y, yaw=snap.pose.yaw,
                         cmd=[round(command.vx, 4), round(command.vy, 4), round(command.wz, 4)], n=len(items),
                         state=self.strategy.state)
                if self.match_time >= next_log:
                    fb = self.robot.gripper_feedback()
                    self.log("estimate", **snap.to_dict(), match_t=self.match_time, state=self.strategy.state,
                             hold=self.strategy.hold_reason, cmd=[command.vx, command.vy, command.wz],
                             gripper=None if fb is None else {"h": fb.height_m, "target": fb.target_height_m,
                                                              "status": fb.status, "holding": fb.holding},
                             queue=self.pump.queue.qsize())
                    if self.recorder is not None:
                        self.recorder.event("command", self.match_time, {"forward": f, "right": r, "turn": w,
                                                                          "state": self.strategy.state})
                    next_log = self.match_time + self.cfg.estimate_log_period_s
                rec = self.timing["tick"]
                dt = time.perf_counter() - tick0
                rec[0] += 1
                rec[1] += dt
                rec[2] = max(rec[2], dt)
                if time.monotonic() - wall0 > max_wall_s:
                    self.log("wall_timeout", t=self.match_time)
                    break
                self._tick_sleep(dt)
        finally:
            try:
                self.robot.stop()
            except Exception:
                pass
            self.pump.close()

    def _tick_sleep(self, busy_s):
        """Pace the loop to ``tick_s`` (benches override this to impose a rate or inject jitter)."""
        time.sleep(max(0.0, self.cfg.tick_s - busy_s))

    def _transport_timing(self):
        try:
            return self.robot.transport_timing()
        except AttributeError:
            return {}

    def summary(self):
        return {"strategy": self.strategy.result, "final_state": self.strategy.state,
                "estimate": self.estimator.snapshot().to_dict(),
                "timing": {k: {"count": v[0], "mean_ms": 1000 * v[1] / max(v[0], 1), "max_ms": 1000 * v[2]}
                           for k, v in self.timing.items()},
                "counts": dict(self.counts), "pump_dropped": self.pump.dropped,
                "odometry": {"samples": self.odometry.samples, "gaps": self.odometry.gaps, "rejected": self.odometry.rejected},
                "imu": {"samples": self.gyro.samples, "gaps": self.gyro.gaps, "bias": self.gyro.bias},
                "estimator": {"gyro_fallbacks": self.estimator.gyro_fallbacks, "fixes": self.estimator.fixes,
                              "fix_rejections": self.estimator.fix_rejections, "travel_m": self.estimator.travel_m},
                "lidar": {"scans": self.lidar.scans, "gaps": self.lidar.gaps,
                          "landmark_attempts": self.landmarks.attempts, "landmark_matches": self.landmarks.matches},
                "vision": vars(self.detector.stats), "beacon": self.fusion.summary(),
                "faults": dict(self.faults.counts) if self.faults else {},
                "loop": self.loop_stats.summary(), "sequence_gaps": dict(self.sequence_gaps),
                "transport": self._transport_timing(),
                "gripper_history": self.gripper.history}
