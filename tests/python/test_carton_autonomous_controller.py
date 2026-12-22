import math
import unittest
from autonomy.control import PoseController
from autonomy.geometry import Pose2D
from hardware_lab.carton_autonomous_controller import carry_limits
from hardware_lab.carton_autonomous_range_scan import retry_lateral_offset


class CartonMotionTests(unittest.TestCase):
    def test_gentle_profile_is_bounded_and_slower(self):
        gentle,fast=carry_limits('gentle'),carry_limits('fast')
        self.assertLess(gentle.max_speed,fast.max_speed)
        self.assertLess(gentle.accel,fast.accel)
        self.assertLess(gentle.max_turn,fast.max_turn)
        self.assertLess(gentle.turn_accel,fast.turn_accel)
        control=PoseController(gentle)
        control.set_goal(Pose2D(2.,2.,1.))
        previous=None
        for i in range(1,30):
            command,_=control.step(Pose2D(0.,0.,0.),i*.05)
            self.assertLessEqual(math.hypot(command.vx,command.vy),gentle.max_speed+1e-9)
            self.assertLessEqual(abs(command.wz),gentle.max_turn+1e-9)
            if previous is not None:
                self.assertLessEqual(math.hypot(command.vx-previous.vx,command.vy-previous.vy),gentle.accel*.05+1e-8)
                self.assertLessEqual(abs(command.wz-previous.wz),gentle.turn_accel*.05+1e-8)
            previous=command

    def test_unknown_profile_rejected(self):
        with self.assertRaises(ValueError):carry_limits('unknown')

    def test_alignment_retry_is_small_symmetric_and_bounded(self):
        self.assertEqual(retry_lateral_offset(0), -.004)
        self.assertEqual(retry_lateral_offset(1), .004)
        for index in (-1, 2):
            with self.assertRaises(ValueError):retry_lateral_offset(index)

if __name__=='__main__':unittest.main()
