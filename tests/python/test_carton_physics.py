import copy
import json
from pathlib import Path
import unittest
from hardware_lab.run_carton_physics import check_config

ROOT=Path(__file__).resolve().parents[2]

class CartonConfigTests(unittest.TestCase):
    def setUp(self):
        self.config=json.loads((ROOT/'hardware_lab/configs/carton_physics.json').read_text())

    def test_nominal_dimensions_mass_and_sweep(self):
        check_config(self.config)
        self.assertEqual(self.config['stone_size_m'],[.320,.110,.110])
        self.assertEqual(self.config['nominal_stone_mass_kg'],.09)
        self.assertIn(.09,self.config['mass_values_kg'])
        self.assertIn(0.,self.config['acceleration_values_m_s2'])

    def test_invalid_friction_mass_and_rate_are_rejected(self):
        for update in ({'mass_values_kg':[0]}, {'friction_values':[1.1]},
                       {'support_friction_values':[-.1]}, {'sample_hz':31},
                       {'acceleration_values_m_s2':[float('nan')]}):
            c=copy.deepcopy(self.config);c.update(update)
            with self.subTest(update=update),self.assertRaises(ValueError):check_config(c)

if __name__=='__main__':unittest.main()
