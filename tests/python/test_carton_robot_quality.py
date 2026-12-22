import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from hardware_lab.analyze_carton_robot import read_run, MODES, FRICTIONS


class CartonRobotQualityTests(unittest.TestCase):
    def make_records(self):
        rows = []
        for mu in FRICTIONS:
            for mode in MODES:
                for i in range(91):
                    rows.append({'kind': 'sample', 'hz': 240, 'mu': mu, 'mode': mode, 't_s': i / 30})
                rows.append({'kind': 'result', 'hz': 240, 'mu': mu, 'mode': mode,
                             'grasped': True, 'lifted': True, 'held_final': True,
                             'upper_free_always': True, 'robot_distance_m': 0 if mode in ('stationary','rotation') else .5,
                             'max_yaw_rad': 1.4 if mode in ('rotation','combined') else 0, 'max_shear_m': 0})
        return rows

    def test_incomplete_or_frozen_run_is_rejected(self):
        rows = self.make_records()
        with TemporaryDirectory() as d:
            path = Path(d) / 'run.jsonl'
            def write(): path.write_text(''.join(json.dumps(x) + '\n' for x in rows))
            write()
            read_run(path, 240)
            rows[91]['upper_free_always'] = False
            write()
            with self.assertRaises(ValueError): read_run(path, 240)
            rows[91]['upper_free_always'] = True
            rows.pop(0)
            write()
            with self.assertRaises(ValueError): read_run(path, 240)

if __name__ == '__main__': unittest.main()
