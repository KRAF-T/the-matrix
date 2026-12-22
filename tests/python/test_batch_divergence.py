import json
import tempfile
import unittest
from pathlib import Path

from batch.divergence import first_differences, load


def write(path, records):
    path.write_text(''.join(json.dumps({'tick': t, 'channel': c, 'value': v}) + '\n' for t, c, v in records))


class DivergenceTests(unittest.TestCase):
    def test_earliest_difference_comes_first_and_missing_records_count(self):
        with tempfile.TemporaryDirectory() as directory:
            a, b = Path(directory, 'a.jsonl'), Path(directory, 'b.jsonl')
            write(a, [(480, 'command.yellow', 'open'), (567, 'pose.yellow', 'x'), (600, 'stones', 's')])
            write(b, [(486, 'command.yellow', 'open'), (567, 'pose.yellow', 'y')])
            found = first_differences(load(a), load(b))
            self.assertEqual([(row[0], row[1]) for row in found],
                             [(480, 'command.yellow'), (567, 'pose.yellow'), (600, 'stones')])
            self.assertIsNone(found[2][4])
            self.assertEqual(first_differences(load(a), load(a)), [])


if __name__ == '__main__':
    unittest.main()
