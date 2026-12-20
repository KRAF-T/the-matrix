import unittest
from hardware_lab.v2_stack_envelope import envelope
from hardware_lab.v2_stop_envelope import stop_distance

class EnvelopeTests(unittest.TestCase):
    def test_symmetric_grip_force_scales_with_mass_and_inverse_friction(self):
        a=envelope(.09,.4,.4,1.8)
        b=envelope(.18,.4,.4,1.8)
        c=envelope(.09,.2,.4,1.8)
        self.assertAlmostEqual(b['jaw_normal_per_side_n_min_with_sf'],2*a['jaw_normal_per_side_n_min_with_sf'])
        self.assertAlmostEqual(c['jaw_normal_per_side_n_min_with_sf'],2*a['jaw_normal_per_side_n_min_with_sf'])
        self.assertAlmostEqual(a['ideal_slide_limit_m_s2'],3.924)

    def test_stopping_distance_increases_with_latency_and_falls_with_deceleration(self):
        self.assertAlmostEqual(stop_distance(1.2,.15,2.5),.468)
        self.assertGreater(stop_distance(1.2,.3,2.5),stop_distance(1.2,.15,2.5))
        self.assertGreater(stop_distance(1.2,.15,1),stop_distance(1.2,.15,2.5))
        with self.assertRaises(ValueError): stop_distance(1,0,0)

if __name__ == '__main__': unittest.main()
