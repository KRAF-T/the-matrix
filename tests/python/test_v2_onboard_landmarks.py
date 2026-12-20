import unittest
from types import SimpleNamespace
from autonomy.field import QUARRIES
from autonomy.geometry import Pose2D
from hardware_lab.v2_onboard_landmarks import OnboardQuarryFix

class OnboardFixTests(unittest.TestCase):
    def test_requires_three_distinct_frames_and_does_not_use_excluded_quarry(self):
        q=QUARRIES[0]; p=Pose2D(q.center[0]-.5,q.center[1],0)
        o=SimpleNamespace(center=[.5,0,.2]); gate=OnboardQuarryFix()
        self.assertIsNone(gate.observe(1,p,[o]));self.assertIsNone(gate.observe(1.1,p,[o]))
        fix=gate.observe(1.2,p,[o]);self.assertEqual(fix['quarry'],q.name)
        gate=OnboardQuarryFix()
        for t in (1,1.1,1.2):self.assertIsNone(gate.observe(t,p,[o],{q.name}))

    def test_unstable_or_ambiguous_frames_do_not_create_fix(self):
        q=QUARRIES[0];p=Pose2D(q.center[0]-.5,q.center[1],0);g=OnboardQuarryFix()
        for t,x in ((1,.49),(1.1,.51),(1.2,.49)):
            self.assertIsNone(g.observe(t,p,[SimpleNamespace(center=[x,0,.2])]))
