"""Audit: the autonomous controller cannot reach simulator ground truth.

Static checks on the runtime modules plus behavioural checks on the restricted
robot interface.  Evaluation tooling (``evaluation``, ``run``'s probe, ``matrix``,
``visualize``) is allowed to read ground truth but must stay outside the runtime
import graph.
"""
import ast
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

PACKAGE = ROOT / "autonomy"
EVALUATION_ONLY = {"evaluation.py", "run.py", "matrix.py", "visualize.py", "scoring.py", "timeline.py"}
RUNTIME = sorted(p for p in PACKAGE.glob("*.py") if p.name not in EVALUATION_ONLY)
# the match-coordination layer runs inside the robot: same rules (calibrate.py only reads logs, offline)
RUNTIME += sorted(p for p in (PACKAGE / "coordination").glob("*.py") if p.name != "calibrate.py")
FORBIDDEN_STRINGS = {"evaluation", "camera_truth", "world_truth", "ground_truth", "recording_mode", "recording_barrier"}
FORBIDDEN_NAMES = {"world_truth", "GroundTruthProbe", "SimulationConnection", "evaluation_state"}


def imported_modules(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                yield a.name
        elif isinstance(node, ast.ImportFrom):
            yield ("." * node.level) + (node.module or "")


class StaticAuditTest(unittest.TestCase):
    def test_runtime_modules_exist(self):
        names = {p.name for p in RUNTIME}
        for required in ("controller.py", "strategy.py", "estimator.py", "vision.py", "lidar.py", "interface.py"):
            self.assertIn(required, names)

    def test_no_runtime_import_of_evaluation_or_raw_connection(self):
        for path in RUNTIME:
            tree = ast.parse(path.read_text(), str(path))
            for mod in imported_modules(tree):
                self.assertNotIn("evaluation", mod, f"{path.name} imports {mod}")
                self.assertNotIn("matrix", mod, f"{path.name} imports {mod}")
                self.assertNotIn("visualize", mod, f"{path.name} imports {mod}")
                if path.name != "replay.py":  # replay reads recorded sessions only
                    self.assertNotEqual(mod, "sensor_foundations.simulation", f"{path.name} imports the simulator client")

    def test_no_forbidden_requests_or_names(self):
        for path in RUNTIME:
            tree = ast.parse(path.read_text(), str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Name):
                    self.assertNotIn(node.id, FORBIDDEN_NAMES, f"{path.name}:{node.lineno}")
                if isinstance(node, ast.Attribute):
                    self.assertNotIn(node.attr, FORBIDDEN_NAMES, f"{path.name}:{node.lineno}")
                    if path.name != "interface.py":
                        self.assertNotIn(node.attr, {"_connection", "connection"}, f"{path.name}:{node.lineno}")
                if isinstance(node, ast.Constant) and isinstance(node.value, str) and path.name != "interface.py":
                    self.assertNotIn(node.value, FORBIDDEN_STRINGS, f"{path.name}:{node.lineno} literal {node.value!r}")

    def test_controller_receives_restricted_interface(self):
        src = (PACKAGE / "run.py").read_text()
        self.assertIn("RobotInterface(", src)
        self.assertIn("AutonomousController(", src)
        tree = ast.parse(src)
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "AutonomousController":
                for arg in list(node.args) + [k.value for k in node.keywords]:
                    self.assertFalse(isinstance(arg, ast.Name) and arg.id in {"connection", "conn", "probe_connection", "sdk_robot"},
                                     "controller must not receive a raw SimulationConnection")


class FakeConnection:
    def __init__(self, extra=None):
        self.calls = []
        self.extra = extra or {}

    def request(self, action, **values):
        self.calls.append(action)
        return {"time": 1.5, "started": True, "ended": False,
                "gripper": {"height": 0.165, "target_height": 0.165, "status": "ouverte", "holding": False}, **self.extra}


def sdk_robot(extra=None):
    from match_sdk import MatchRobot
    robot = object.__new__(MatchRobot)
    robot.connection = FakeConnection(extra)
    robot.last_status = None
    return robot


class InterfaceTest(unittest.TestCase):
    def test_public_surface_has_no_truth_or_raw_access(self):
        from autonomy.interface import RobotInterface
        from match_sdk import MatchRobot
        for name in ("evaluation", "camera_truth", "recording_mode", "recording_barrier", "set_pose", "teleport", "world_truth"):
            self.assertFalse(hasattr(MatchRobot, name), name)
            self.assertFalse(hasattr(RobotInterface, name), name)
        self.assertFalse(hasattr(RobotInterface(sdk_robot()), "connection"))

    def test_leaked_response_keys_are_refused(self):
        from autonomy.interface import GroundTruthAccessError, RobotInterface
        for key in ("odometry", "evaluation", "camera_truth"):
            with self.assertRaises(GroundTruthAccessError):
                RobotInterface(sdk_robot({key: {}})).stop()

    def test_feedback_and_clock(self):
        from autonomy.interface import RobotInterface
        robot = RobotInterface(sdk_robot())
        robot.drive(0.1, 0.0, 0.0)
        self.assertEqual(robot.last_clock.time_s, 1.5)
        self.assertEqual(robot.gripper_feedback().status, "ouverte")
        self.assertFalse(robot.gripper_feedback().holding)


if __name__ == "__main__":
    unittest.main()
