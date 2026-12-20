import json
from pathlib import Path
import unittest
from hardware_lab.v2_baseline import sensor_config

ROOT=Path(__file__).resolve().parents[2]

class V2Profiles(unittest.TestCase):
    def test_symmetric_realistic_minima(self):
        c=json.loads((ROOT/'hardware_lab/configs/v2_tf_luna_tof_ideal.json').read_text())
        sides=c['simulation']['experimental_hardware']
        self.assertEqual(sides['yellow'],sides['blue'])
        self.assertEqual(sides['yellow']['front_range']['min_range_m'],.2)
        self.assertEqual(sides['yellow']['front_tof']['min_range_m'],.02)

    def test_revd_uses_wheel_geometry_and_not_nominal_override(self):
        revd=sensor_config('revd',17)
        self.assertEqual(revd['physical_provisional']['wheel_radius_m'],.03)
        self.assertEqual(revd['simulation']['encoder_ticks_per_revolution'],65536)
        self.assertNotIn('dynamics_overrides',revd['simulation'])
        self.assertTrue(revd['physical_provisional']['gripper']['carry_stack'])
        self.assertEqual(revd['simulation']['central_camera_owner'],'per_team')
        self.assertEqual(revd['simulation']['random_seed'],17)

    def test_stress_keeps_declared_wheel_limits(self):
        self.assertNotIn('dynamics_overrides',sensor_config('stress',1)['simulation'])
        self.assertEqual(sensor_config('nominal',1)['simulation']['dynamics_overrides']['drivetrain']['max_wheel_rad_s'],30)

if __name__=='__main__': unittest.main()

class V2ToFStrategy(unittest.TestCase):
    def test_missing_sensor_stops_and_does_not_grasp(self):
        from types import SimpleNamespace
        from autonomy.geometry import Pose2D
        from autonomy.strategy import StrategyConfig
        from hardware_lab.v2_range_stack import V2RangeStackStrategy
        strategy=V2RangeStackStrategy(StrategyConfig(range_final_mode='tof'),lambda *a,**k:None)
        strategy.state='ALIGNMENT'; strategy.substep=2; strategy.target={'center':[.4,0,.055]}
        ctx=SimpleNamespace(t=2.,gripper=SimpleNamespace(action=None),hardware_descriptors=[],hardware_samples=[],
                            estimate=SimpleNamespace(pose=Pose2D(0,0,0)))
        self.assertTrue(strategy.state_alignment(ctx).is_zero)
        ctx.t=3.1
        self.assertTrue(strategy.state_alignment(ctx).is_zero)
        self.assertNotEqual(strategy.state,'GRASP')
        self.assertEqual(strategy.result['first_failure']['kind'],'perception')

class V2TFLunaStrategy(unittest.TestCase):
    def test_blind_zone_uses_handoff_and_missing_sensor_stops_at_range(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from autonomy.control import BodyCommand
        from autonomy.geometry import Pose2D
        from autonomy.stack_match import StackMatchStrategy
        from autonomy.strategy import StrategyConfig
        from hardware_lab.v2_tfluna_stack import V2TFLunaStackStrategy
        s=V2TFLunaStackStrategy(StrategyConfig(range_final_mode='tf_luna_coarse'),lambda *a,**k:None)
        s.state='APPROACH'; s.target={'center':[.55,0,.055]}
        d={'id':'front_range','position_m':[0,.055,-.15],'rpy_rad':[0,0,0],'min_range_m':.2,'max_range_m':8}
        c=SimpleNamespace(t=2.,hardware_descriptors=[d],hardware_samples=[],estimate=SimpleNamespace(pose=Pose2D(0,0,0)))
        self.assertTrue(s.state_approach(c).is_zero)
        s.target['center'][0]=.4
        with patch.object(StackMatchStrategy,'state_approach',return_value=BodyCommand(vx=.1)):
            self.assertEqual(s.state_approach(c).vx,.1)
        self.assertTrue(s.handoff)
