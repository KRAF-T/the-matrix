"""Campaign runner against the real simulator: isolation, reproducibility, timeout, interruption and resume.

Needs Godot and local TCP ports; each match of the PAMI scenario takes about a minute of wall time.
    RUN_GODOT_INTEGRATION=1 python3 -m unittest tests.python.test_batch_integration -v
"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from batch import campaign as campaign_module, resources, spec

ROOT = Path(spec.ROOT)
BASE = json.loads((ROOT / 'batch/campaigns/pami-determinism.json').read_text())


def only(profile, repeats, **limits):
    c = json.loads(json.dumps(BASE))
    c['matrix'] = [{'scenario': 'radio_stress', 'strategy': 'pami', 'profile': profile, 'seeds': [11], 'repeats': repeats}]
    c['limits'].update(limits)
    return c


def listening(first, last):
    out = subprocess.run(['lsof', '-nP', '-iTCP:%d-%d' % (first, last), '-sTCP:LISTEN'], capture_output=True, text=True).stdout
    return [line for line in out.splitlines()[1:] if line.strip()]


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class CampaignIntegrationTests(unittest.TestCase):
    PORT_BASE = 47000

    def test_parallel_matches_are_isolated_and_reproducible_with_the_virtual_clock(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            summary = campaign_module.run_campaign(only('virtual', 2), out, workers=2, port_base=self.PORT_BASE, quiet=True)
            self.assertEqual((summary['ok'], summary['not_ok']), (2, 0))
            results = campaign_module.load_results(out)
            a, b = (results[k] for k in sorted(results))
            self.assertNotEqual(a['ports'], b['ports'])                                   # one port block per match
            self.assertTrue(a['trace_sha256'] and a['trace_sha256'] == b['trace_sha256'])  # same seed, same physics trace
            # Decision chronologies are NOT compared: they are identical in most but not all repeats (docs, section 4.4).
            self.assertEqual((a['score_yellow'], a['score_blue']), (b['score_yellow'], b['score_blue']))
            self.assertEqual(a['virtual_clock']['forced_steps'], 0)
            self.assertEqual(listening(self.PORT_BASE, self.PORT_BASE + 100), [])         # nothing left behind

    def test_a_match_over_its_wall_deadline_is_killed_with_all_its_processes(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            c = only('realtime', 1, task_timeout_wall_s=12)
            summary = campaign_module.run_campaign(c, out, workers=1, port_base=self.PORT_BASE + 400, quiet=True)
            self.assertEqual(summary['not_ok'], 1)
            (result,) = campaign_module.load_results(out).values()
            self.assertEqual(result['status'], 'timeout')
            self.assertLess(result['wall_s'], 30)
            self.assertEqual(listening(self.PORT_BASE + 400, self.PORT_BASE + 500), [])

    def test_interrupted_campaign_resumes_and_keeps_finished_matches(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, cfg = Path(tmp) / 'out', Path(tmp) / 'c.json'
            c = only('virtual', 2)
            cfg.write_text(json.dumps(c))
            command = [sys.executable, '-m', 'batch.campaign', 'run', str(cfg), '--out', str(out), '--workers', '1',
                       '--port-base', str(self.PORT_BASE + 800)]
            proc = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            first = out / 'matches' / 'radio_stress__pami__virtual__s11__r0' / 'result.json'
            deadline = time.monotonic() + 150
            while not first.exists() and time.monotonic() < deadline:
                time.sleep(1)
            self.assertTrue(first.exists(), 'first match did not finish')
            proc.send_signal(signal.SIGINT)                       # while the second one runs
            proc.communicate(timeout=60)
            self.assertEqual(proc.returncode, 130)
            self.assertEqual(listening(self.PORT_BASE + 800, self.PORT_BASE + 900), [])
            kept = json.loads(first.read_text())
            resumed = campaign_module.run_campaign(c, out, workers=1, resume=True, port_base=self.PORT_BASE + 800, quiet=True)
            self.assertEqual(resumed['kept_from_previous'], 1)
            self.assertEqual(resumed['run_now'], 1)
            results = campaign_module.load_results(out)
            self.assertEqual({r['status'] for r in results.values()}, {'ok'})
            self.assertEqual(json.loads(first.read_text())['trace_sha256'], kept['trace_sha256'])     # untouched
            self.assertEqual(len({r['trace_sha256'] for r in results.values()}), 1)                   # resumed == original


if __name__ == '__main__':
    unittest.main()
