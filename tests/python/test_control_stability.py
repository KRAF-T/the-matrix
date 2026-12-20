"""Pose controller robustness to the command-loop timing (CONTROL-LOOP-STABILITY-001).

Unit checks of autonomy/control.py, then closed-loop checks on the simulated plant of validation/control_bench:
every bench maneuver must converge without persistent oscillation at 8, 15, 30 and 60 Hz, with latency and
jitter, and the legacy controller is kept as a reference for the oscillation it used to produce.
"""
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import autonomy.control as control  # noqa: E402
from autonomy.control import BodyCommand, MotionLimits, PoseController, braking_speed  # noqa: E402
from autonomy.geometry import Pose2D  # noqa: E402
from validation.control_bench.plant import ESTIMATES, PROFILES, TimingProfile, run_maneuver  # noqa: E402
from validation.control_bench.run_bench import CONTROLLERS, TIMINGS  # noqa: E402
from validation.control_bench.scenarios import MANEUVERS, RATES_HZ  # noqa: E402


class LimitsMixin:
    def setUp(self):
        self._saved = control.MAX_LINEAR_M_S, control.MAX_TURN_RAD_S
        control.MAX_LINEAR_M_S, control.MAX_TURN_RAD_S = 1.2, 3.0

    def tearDown(self):
        control.MAX_LINEAR_M_S, control.MAX_TURN_RAD_S = self._saved


class ControllerUnitTest(LimitsMixin, unittest.TestCase):
    def test_braking_speed_stops_within_distance_with_delay(self):
        for d in (0.01, 0.1, 1.0):
            for tau in (0.0, 0.05, 0.15):
                v = braking_speed(d, 2.0, tau)
                # travel during the delay plus the braking distance
                self.assertLessEqual(v * tau + v * v / (2 * 2.0), d + 1e-9)
        self.assertEqual(braking_speed(0.0, 2.0, 0.1), 0.0)

    def test_gain_is_bounded_by_the_measured_period_not_the_speed(self):
        lim = MotionLimits(max_speed=1.2, accel=100.0, k_pos=5.0, latency_s=0.0)
        c = PoseController()
        c.set_goal(Pose2D(0.2, 0.0, 0.0), limits=lim)
        c.step(Pose2D(0, 0, 0), 0.0)
        cmd, _ = c.step(Pose2D(0, 0, 0), 0.2)           # 200 ms period: k_eff = 0.5 / 0.2 = 2.5
        self.assertAlmostEqual(cmd.vx, min(2.5 * 0.2, braking_speed(0.2, 100.0, 0.2)), places=6)
        c2 = PoseController()
        c2.set_goal(Pose2D(5.0, 0.0, 0.0), limits=lim)
        c2.step(Pose2D(0, 0, 0), 0.0)
        cmd2, _ = c2.step(Pose2D(0, 0, 0), 0.2)         # far away: the maximum speed is not reduced
        self.assertAlmostEqual(cmd2.vx, 1.2, places=6)

    def test_acceleration_limit_is_vectorial(self):
        lim = MotionLimits(max_speed=1.0, accel=1.0, k_pos=50.0, latency_s=0.0)
        c = PoseController()
        c.set_goal(Pose2D(3.0, 3.0, 0.0), limits=lim)
        first, _ = c.step(Pose2D(0, 0, 0), 0.0)
        self.assertLessEqual(math.hypot(first.vx, first.vy), 1.0 * 0.05 + 1e-9)   # from rest, default period
        cmd, _ = c.step(Pose2D(0, 0, 0), 0.1)
        self.assertLessEqual(math.hypot(cmd.vx - first.vx, cmd.vy - first.vy), 1.0 * 0.1 + 1e-9)
        self.assertAlmostEqual(cmd.vx, cmd.vy, places=9)     # direction kept (per-axis limits would not)

    def test_turn_rate_has_an_acceleration_limit(self):
        lim = MotionLimits(max_turn=3.0, turn_accel=2.0, k_yaw=50.0)
        c = PoseController()
        c.set_goal(Pose2D(0.0, 0.0, 1.5), limits=lim)
        first, _ = c.step(Pose2D(0, 0, 0), 0.0)
        cmd, _ = c.step(Pose2D(0, 0, 0), 0.05)
        self.assertLessEqual(abs(first.wz), 2.0 * 0.05 + 1e-9)
        self.assertLessEqual(abs(cmd.wz - first.wz), 2.0 * 0.05 + 1e-9)

    def test_wheel_saturation_keeps_direction(self):
        control.MAX_LINEAR_M_S = 0.5
        lim = MotionLimits(max_speed=0.5, max_turn=3.0, accel=100.0, turn_accel=100.0, k_pos=100.0, k_yaw=100.0)
        c = PoseController()
        c.set_goal(Pose2D(1.0, 1.0, 1.0), limits=lim)
        c.step(Pose2D(0, 0, 0), 0.0)
        cmd, _ = c.step(Pose2D(0, 0, 0), 0.05)
        peak = abs(cmd.vx) + abs(cmd.vy) + lim.wheel_lever_m * abs(cmd.wz)
        self.assertLessEqual(peak, 0.5 + 1e-9)
        self.assertAlmostEqual(cmd.vx, cmd.vy, places=9)

    def test_minimum_speed_never_jumps_over_the_goal(self):
        lim = MotionLimits(min_speed=0.05, pos_tolerance=0.002, k_pos=0.1, accel=100.0, latency_s=0.0)
        c = PoseController()
        c.set_goal(Pose2D(0.006, 0.0, 0.0), limits=lim)
        c.step(Pose2D(0, 0, 0), 0.0)
        cmd, _ = c.step(Pose2D(0, 0, 0), 0.125)       # 8 Hz
        self.assertLessEqual(cmd.vx * 0.125, 0.5 * 0.006 + 1e-9)

    def test_hold_ignores_noise_but_not_a_persistent_offset(self):
        lim = MotionLimits(pos_tolerance=0.01, yaw_tolerance=0.02, settle_s=1.0, hold_exit_s=0.2)
        c = PoseController()
        c.set_goal(Pose2D(0.0, 0.0, 0.0), limits=lim)
        cmd, _ = c.step(Pose2D(0.005, 0, 0), 0.0)
        self.assertTrue(c.holding)
        self.assertTrue(cmd.is_zero)
        cmd, _ = c.step(Pose2D(0.014, 0, 0), 0.05)      # noise: out of tolerance, inside the wide band
        self.assertTrue(c.holding and cmd.is_zero)
        cmd, _ = c.step(Pose2D(0.004, 0, 0), 0.1)
        cmd, _ = c.step(Pose2D(0.014, 0, 0), 0.15)
        cmd, _ = c.step(Pose2D(0.014, 0, 0), 0.40)      # persistent for 0.25 s: resume
        self.assertFalse(c.holding)
        self.assertFalse(cmd.is_zero)
        c.set_goal(Pose2D(0.0, 0.0, 0.0), limits=lim)
        c.step(Pose2D(0.0, 0, 0), 1.0)
        cmd, _ = c.step(Pose2D(0.05, 0, 0), 1.05)       # beyond the wide band: resume at once
        self.assertFalse(c.holding)

    def test_stale_pose_slows_down(self):
        lim = MotionLimits(max_speed=1.0, accel=100.0, k_pos=100.0, stale_pose_s=0.25, latency_s=0.0)
        fresh, stale = PoseController(), PoseController()
        for c, age in ((fresh, 0.0), (stale, 0.4)):
            c.set_goal(Pose2D(2.0, 0.0, 0.0), limits=lim)
            c.step(Pose2D(0, 0, 0), 10.0, 10.0 - age)
        a, _ = fresh.step(Pose2D(0, 0, 0), 10.05, 10.05)
        b, _ = stale.step(Pose2D(0, 0, 0), 10.05, 10.05 - 0.4)
        self.assertLess(b.vx, 0.5 * a.vx)

    def test_prediction_uses_the_commands_sent(self):
        c = PoseController(MotionLimits())
        c.set_goal(Pose2D(1.0, 0.0, 0.0))
        c._history.append((0.0, BodyCommand(0.5, 0.0, 0.0)))
        p = c.predict(Pose2D(0.0, 0.0, 0.0), 0.0, 0.1)
        self.assertAlmostEqual(p.x, 0.05, places=9)
        c._history.appendleft((-1.0, BodyCommand(0.5, 0.0, 0.0)))
        far = c.predict(Pose2D(0.0, 0.0, 0.0), -1.0, 0.1)      # horizon bounded by max_prediction_s
        self.assertAlmostEqual(far.x, 0.5 * c.limits.max_prediction_s, places=9)

    def test_done_and_zero_command_after_settling(self):
        lim = MotionLimits(settle_s=0.1)
        c = PoseController()
        c.set_goal(Pose2D(0.0, 0.0, 0.0), limits=lim)
        _, done = c.step(Pose2D(0.001, 0, 0), 0.0)
        self.assertFalse(done)
        cmd, done = c.step(Pose2D(0.001, 0, 0), 0.12)
        self.assertTrue(done and cmd.is_zero)


class ClosedLoopBenchTest(LimitsMixin, unittest.TestCase):
    """Simulated plant: nominal drivetrain, smooth estimate, nominal and laggy delays, 8/15/30/60 Hz."""

    def run_all(self, controller, timing, seeds=(0, 1)):
        mod = CONTROLLERS[controller]
        for rate in RATES_HZ:
            for m in MANEUVERS:
                for seed in seeds:
                    _, met = run_maneuver(mod.PoseController, mod.MotionLimits, m, PROFILES["nominal"],
                                          TimingProfile(rate_hz=rate, **TIMINGS[timing]), ESTIMATES["smooth"],
                                          seed=seed, control_module=mod)
                    yield rate, m, met

    def test_every_maneuver_converges_without_oscillation(self):
        for timing in ("nominal", "laggy"):
            for rate, m, met in self.run_all("new", timing):
                with self.subTest(timing=timing, rate=rate, maneuver=m.name):
                    self.assertTrue(met["converged"], met)
                    # laggy: 60 +- 30 ms of latency the controller does not know, recovered in one swing
                    self.assertLessEqual(met["reversals"] + met["turn_reversals"], 2 if timing == "nominal" else 3, met)

    def test_overshoot_is_bounded_with_nominal_delays(self):
        for rate, m, met in self.run_all("new", "nominal"):
            with self.subTest(rate=rate, maneuver=m.name):
                # a few centimetres at 1.2 m/s, whatever the loop rate
                self.assertLess(met["overshoot_m"], 0.05, met)

    def test_maximum_speed_is_still_reached_at_low_rate(self):
        long = next(m for m in MANEUVERS if m.name == "long_position")
        for rate in RATES_HZ:
            _, met = run_maneuver(PoseController, MotionLimits, long, PROFILES["nominal"],
                                  TimingProfile(rate_hz=rate, **TIMINGS["nominal"]), ESTIMATES["smooth"], seed=0,
                                  control_module=control)
            # Mecanum: a diagonal move is limited by the wheels to MAX_LINEAR / (|cos| + |sin|) (the simulator
            # scales the wheels the same way); that limit, not the loop rate, must cap the speed.
            g = long.goal
            u = math.hypot(g.x, g.y)
            reachable = min(long.limits["max_speed"], control.MAX_LINEAR_M_S / (abs(g.x) / u + abs(g.y) / u))
            self.assertGreater(met["peak_speed"], 0.95 * reachable, (rate, met))

    def test_legacy_controller_reference_oscillates(self):
        """The bench reproduces the reported problem with the controller of fast-stack-match."""
        legacy_reversals = sum(met["reversals"] + met["turn_reversals"] for _, _, met in self.run_all("legacy", "laggy", (0,)))
        new_reversals = sum(met["reversals"] + met["turn_reversals"] for _, _, met in self.run_all("new", "laggy", (0,)))
        self.assertGreater(legacy_reversals, 4 * max(1, new_reversals))

    def test_degraded_profiles_and_stalls_stay_stable(self):
        for profile in ("stress", "revd"):
            for timing in ("nominal", "stalls"):
                for rate in (8, 30):
                    for m in MANEUVERS:
                        if m.name == "precise_approach" and timing == "stalls":
                            continue
                        _, met = run_maneuver(PoseController, MotionLimits, m, PROFILES[profile],
                                              TimingProfile(rate_hz=rate, **TIMINGS[timing]), ESTIMATES["smooth"],
                                              seed=0, control_module=control)
                        with self.subTest(profile=profile, timing=timing, rate=rate, maneuver=m.name):
                            self.assertLessEqual(met["reversals"] + met["turn_reversals"], 3, met)


if __name__ == "__main__":
    unittest.main()
