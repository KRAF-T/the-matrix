"""Fail-closed match state machine; observations are explicit inputs."""
from dataclasses import dataclass
from enum import Enum, auto
from math import hypot
from sensor_foundations.contracts import RobotCommand
from .control import waypoint, clamp


class State(Enum):
    INITIALIZATION = auto()
    DEPARTURE = auto()
    TARGET_SELECTION = auto()
    APPROACH = auto()
    ALIGNMENT = auto()
    GRASP = auto()
    LIFT = auto()
    TRANSPORT = auto()
    RELEASE = auto()
    RETURN = auto()
    SAFE_STOP = auto()


@dataclass(frozen=True)
class Observation:
    time_s: float
    pose: object
    safe: bool
    safety_reason: str
    # Marker position in robot_base. None means unavailable or ambiguous.
    target_robot: tuple | None
    gripper: dict


class MatchStrategy:
    """One attempt with bounded deadlines. The targets are field configuration.

    This is not yet a validated manipulation strategy. State transitions and
    actuator commands are returned to the runner for logging and execution.
    """
    def __init__(self, departure, placement, arrival, duration_s=100.):
        self.departure = departure if isinstance(departure, list) else [departure]
        self.placement, self.arrival = placement, arrival
        self.departure_index = 0
        self.duration = duration_s
        self.state = State.INITIALIZATION
        self.entered = None
        self.sent = False
        self.failure = None
        self.transitions = []

    def transition(self, state, now, reason=''):
        self.transitions.append((now, self.state.name, state.name, reason))
        self.state, self.entered, self.sent = state, now, False

    def stop(self, now, reason):
        self.failure = reason
        self.transition(State.SAFE_STOP, now, reason)
        return RobotCommand()

    def step(self, obs):
        now = obs.time_s
        if self.entered is None:
            self.entered = now
        if self.state is State.SAFE_STOP:
            return RobotCommand()
        if now >= self.duration - 1:
            return self.stop(now, 'match deadline')
        if not obs.safe:
            return self.stop(now, obs.safety_reason)
        age = now - self.entered
        deadlines = {State.INITIALIZATION: 5, State.DEPARTURE: 30, State.TARGET_SELECTION: 8,
                     State.APPROACH: 12, State.ALIGNMENT: 12, State.GRASP: 3, State.LIFT: 5,
                     State.TRANSPORT: 25, State.RELEASE: 6, State.RETURN: 25}
        if age > deadlines[self.state]:
            return self.stop(now, self.state.name.lower() + ' timeout')
        if self.state is State.INITIALIZATION:
            self.transition(State.DEPARTURE, now)
            return RobotCommand(gripper='open')
        if self.state in (State.DEPARTURE, State.TRANSPORT, State.RETURN):
            target, next_state = {State.DEPARTURE: (self.departure[self.departure_index], State.TARGET_SELECTION),
                                  State.TRANSPORT: (self.placement, State.RELEASE),
                                  State.RETURN: (self.arrival, State.SAFE_STOP)}[self.state]
            command, done = waypoint(obs.pose, target, position_tolerance=.008 if self.state is State.RETURN else .025)
            if done:
                if self.state is State.DEPARTURE and self.departure_index + 1 < len(self.departure):
                    self.departure_index += 1
                    return RobotCommand()
                self.transition(next_state, now, 'waypoint reached')
                return RobotCommand()
            return command
        if self.state is State.TARGET_SELECTION:
            if obs.target_robot is not None:
                height = obs.target_robot[2]
                level = min(range(3), key=lambda i: abs(height - (.055 + .11 * i))) + 1
                self.transition(State.APPROACH, now)
                return RobotCommand(gripper=f'level{level}')
            return RobotCommand()
        if self.state in (State.APPROACH, State.ALIGNMENT):
            if obs.target_robot is None:
                # Wait motionless for a fresh observation until the state timeout.
                return RobotCommand()
            x, y, _ = obs.target_robot
            if x <= 0 or hypot(x, y) > 2:
                return self.stop(now, 'target outside reachable view')
            # Marker lies on a stone face. The desired calibrated face offset
            # requires simulator testing; do not treat this as a grasp guarantee.
            distance_error = x - .195
            if self.state is State.APPROACH and distance_error <= .12:
                self.transition(State.ALIGNMENT, now)
                return RobotCommand()
            if self.state is State.ALIGNMENT and abs(distance_error) < .006 and abs(y) < .003:
                self.transition(State.GRASP, now)
                return RobotCommand()
            # The open jaws have only millimetres of lateral clearance around
            # a stone. Centre them before advancing into the stack, otherwise a
            # jaw hits the stone and disturbs the visual reference.
            if abs(y) > .0015:
                return RobotCommand(right=clamp(-y * 1.8, .12))
            return RobotCommand(forward=clamp(distance_error * 2.4, .12))
        if self.state is State.GRASP:
            if not self.sent:
                self.sent = True
                return RobotCommand(gripper='close')
            if age >= .8 and obs.gripper.get('holding'):
                self.transition(State.LIFT, now)
            return RobotCommand()
        if self.state is State.LIFT:
            if not self.sent:
                self.sent = True
                return RobotCommand(gripper='lift')
            if not obs.gripper.get('holding'):
                return self.stop(now, 'grasp lost')
            if age >= 2.5:
                self.transition(State.TRANSPORT, now)
            return RobotCommand()
        if self.state is State.RELEASE:
            if not self.sent:
                self.sent = True
                return RobotCommand(gripper='level1')
            if age >= 3 and obs.gripper.get('holding'):
                return RobotCommand(gripper='open')
            if age >= 3 and not obs.gripper.get('holding'):
                self.transition(State.RETURN, now)
            return RobotCommand()
        return self.stop(now, 'unknown state')
