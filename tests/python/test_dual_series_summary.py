"""A partial series must not silently convert missing runs to zero scores."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class DualSeriesSummaryTest(unittest.TestCase):
    def test_partial_and_failed_runs_do_not_change_mean(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'manifest.json').write_text(json.dumps({'profiles': ['nominal'],
                'assignments': ['yellow', 'blue'], 'seeds': [1, 2]}))
            (root / 'summary.json').write_text(json.dumps([
                {'profile': 'nominal', 'seed': 1, 'variant_team': 'yellow', 'exit': 0,
                 'score': {'yellow': 18, 'blue': 11}},
                {'profile': 'nominal', 'seed': 2, 'variant_team': 'yellow', 'exit': 1, 'score': None}]))
            subprocess.run([sys.executable, str(ROOT / 'hardware_lab/summarize_dual_series.py'), str(root)],
                           check=True, stdout=subprocess.DEVNULL)
            result = json.loads((root / 'analysis.json').read_text())
            self.assertEqual(result['expected_matches'], 4)
            self.assertEqual(result['completed_matches'], 1)
            group = result['groups'][0]
            self.assertEqual(group['completed'], 1)
            self.assertEqual(group['variant_mean_partial_score'], 18)
            self.assertEqual(result['matches'][1]['status'], 'failed')
            self.assertIsNone(result['groups'][1]['variant_mean_partial_score'])


if __name__ == '__main__':
    unittest.main()
