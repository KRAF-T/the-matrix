"""Experimental sensor-only match runner; stops when required sensors are absent."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import cv2
import json
import time
from dataclasses import asdict, replace
from pathlib import Path

from sensor_foundations.contracts import CameraFrame, ImuSample, LidarScan, RobotCommand, WheelEncoderSample
from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource
from sensor_foundations.recording import SessionRecorder
from .camera import detect
from .control import SafetyMonitor
from .lidar import clusters, stop_required
from .localization import Localizer
from .strategy import MatchStrategy, Observation, State
from .tracking import select_stack_marker, ShortOcclusionTracker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=['yellow', 'blue'], required=True)
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--camera-port', type=int, default=8765)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--start-match', action='store_true')
    parser.add_argument('--record', type=Path, help='Write a replayable, explicitly incomplete live session')
    args = parser.parse_args()
    # The static starting pose is supplied by match setup, never by evaluation.
    start = (0., 1.16, 1.57079632679) if args.side == 'yellow' else (0., -1.16, -1.57079632679)
    # Placeholder route: do not infer targets from simulated stone state.
    side = 1 if args.side == 'yellow' else -1
    # Known quarry viewing region, mirrored about the table centre.
    departure = [(0., side * .75, start[2]),
                 (0., side * .75, -side * 1.57079632679),
                 (-side * .50, side * .53, -side * 1.57079632679)]
    placement = (0., side * .90, -side * 1.57079632679)
    arrival = (start[0], side * 1.32, placement[2])
    strategy = MatchStrategy(departure, placement, arrival)
    loc, safety = Localizer(start), SafetyMonitor()
    source = None
    recorder = None
    detector_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="marker-detector")
    cv2.setNumThreads(1)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with args.log.open('w', encoding='utf-8') as log:
        def event(kind, **data):
            record = {'kind': kind, 'side': args.side, 'wall_monotonic': time.monotonic(), **data}
            log.write(json.dumps(record, allow_nan=False) + '\n')
            log.flush()
        try:
            with SimulationConnection(port=args.port, timeout=2) as robot:
                try:
                    source = SimulationSensorSource(robot, camera_port=args.camera_port)
                    if args.record:
                        recorder = SessionRecorder(args.record, configuration=robot.configuration,
                                                   calibrations=source.calibrations,
                                                   metadata={'side': args.side, 'purpose': 'live perception debug'})
                    # Wait for the shared match to start; the launcher starts it once.
                    event('ready')
                    if args.start_match:
                        robot.start()
                        event('match_started')
                    target = None
                    target_time = float('-inf')
                    last_command = RobotCommand()
                    previous_state = strategy.state
                    detection_future = None
                    detection_time = float("-inf")
                    detection_pose = None
                    last_detection_log = float("-inf")
                    selected_height = None
                    tracker = ShortOcclusionTracker()
                    last_control_time = 0.0
                    for sample in source.measurements():
                        t = sample.metadata.acquisition_time_s
                        if recorder is not None:
                            recorder.write(sample)
                        if isinstance(sample, WheelEncoderSample):
                            loc.update_encoder(sample)
                            safety.observe('encoder', t, sample.metadata.valid)
                        elif isinstance(sample, ImuSample):
                            loc.update_imu(sample)
                            safety.observe('imu', t, sample.metadata.valid)
                        elif isinstance(sample, LidarScan):
                            safety.observe('lidar', t, sample.metadata.valid)
                            speed = .35
                            obstacles = clusters(sample)
                            safety.observe_obstacle(stop_required(obstacles, last_command.forward * speed, -last_command.right * speed))
                        elif isinstance(sample, CameraFrame) and sample.camera_id == 'robot':
                            safety.observe('camera', t, sample.metadata.valid)
                            if detection_future is not None and detection_future.done():
                                detections = detection_future.result()
                                if t - last_detection_log >= 1.0:
                                    event('camera_detections', time_s=detection_time, count=len(detections), ambiguous=sum(d.ambiguous for d in detections), positions=[d.position_parent_m for d in detections], position_spreads=[d.position_spread_m for d in detections])
                                    last_detection_log = t
                                target = select_stack_marker(detections, selected_height)
                                if target is not None and selected_height is None:
                                    # Only a visibly top-level stone can be lifted from a stack.
                                    if target[2] < .24:
                                        target = None
                                    else:
                                        selected_height = target[2]
                                if target is not None:
                                    tracker.observe(target, detection_pose, detection_time)
                                target_time = detection_time
                                detection_future = None
                            if strategy.state in (State.TARGET_SELECTION, State.APPROACH, State.ALIGNMENT) and detection_future is None:
                                detection_future = detector_pool.submit(detect, sample, source.calibrations['robot'])
                                detection_time = t
                                detection_pose = replace(loc.pose)
                        if not all(sensor in safety.seen for sensor in safety.ages):
                            continue
                        # Encoder/IMU arrive in batches; process the batch before
                        # making a decision instead of polling status on every sample.
                        if not isinstance(sample, CameraFrame) or sample.camera_id != 'robot':
                            continue
                        if t - last_control_time < .1:
                            continue
                        last_control_time = t
                        status = robot.request('status')
                        now = status['time']
                        if safety.blocked and safety.clear_count > 0 and now < 2.0:
                            robot.send(RobotCommand())
                            continue
                        decision = safety.check(now, loc.pose)
                        current_target = target if now - target_time < .5 else None
                        if current_target is None and strategy.state is State.ALIGNMENT:
                            current_target = tracker.predict(loc.pose, now)
                        observation = Observation(now, loc.pose, decision.allowed, decision.reason,
                                                  current_target, status['gripper'])
                        command = strategy.step(observation)
                        robot.send(command)
                        if recorder is not None:
                            recorder.event("command", now, asdict(command))
                        last_command = command
                        if strategy.state != previous_state:
                            event('transition', time_s=now, state=strategy.state.name,
                                  reason=strategy.failure, pose=asdict(loc.pose), gripper=status['gripper'], target=observation.target_robot, sensor_age_s={key: now - stamp for key, stamp in safety.seen.items()}, camera_drops=source.dropped_packets)
                            previous_state = strategy.state
                        if strategy.state is State.SAFE_STOP or status['ended']:
                            break
                    if strategy.failure is not None:
                        return 2
                finally:
                    if source is not None:
                        source.close()
                    if recorder is not None:
                        recorder.close()
        except Exception as exc:
            event('failure', error=f'{type(exc).__name__}: {exc}')
            return 1
        finally:
            detector_pool.shutdown(wait=True, cancel_futures=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
