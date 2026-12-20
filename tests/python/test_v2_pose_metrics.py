import math
import unittest
from hardware_lab.v2_pose_metrics import interpolate, calculate

class PoseTruthTests(unittest.TestCase):
    def test_team_frame_and_angle_wrap(self):
        truth=[{'time_s':0.,'blue_godot':[1.,2.,3.1]}, {'time_s':.1,'blue_godot':[1.,2.,-3.1]}]
        p=interpolate(truth,[0.,.1],'blue',.05)
        self.assertAlmostEqual(p[0],2.); self.assertAlmostEqual(p[1],1.)
        self.assertLess(abs(p[2]),.001)

    def test_gaps_are_not_filled(self):
        truth=[{'time_s':0.,'yellow_godot':[0.,0.,0.]},{'time_s':1.,'yellow_godot':[0.,0.,0.]}]
        summary,errors=calculate(truth,[{'kind':'estimate','t':.5,'x':0,'y':0,'yaw':0}],'yellow')
        self.assertEqual(summary['matched_estimates'],0); self.assertEqual(summary['unmatched_estimates'],1)
        self.assertEqual(errors,[])
