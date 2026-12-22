"""Campaign expansion, per-match isolation of ports/paths/seeds, and result analysis (no simulator needed)."""
import gzip
import json
import tempfile
import unittest
from pathlib import Path

from batch import analyze, spec

CAMPAIGN = json.loads((Path(spec.ROOT) / 'batch/campaigns/pami-determinism.json').read_text())


class ExpansionTests(unittest.TestCase):
    def test_full_product_and_unique_ids(self):
        tasks = spec.expand({**CAMPAIGN, 'seeds': [1, 2], 'repeats': 3})
        self.assertEqual(len(tasks), 2 * 1 * 2 * 2 * 3)           # scenarios x strategies x profiles x seeds x repeats
        self.assertEqual(len({t.id for t in tasks}), len(tasks))

    def test_matrix_rows_override_the_product(self):
        tasks = spec.expand({**CAMPAIGN, 'matrix': [{'scenario': 'nominal', 'strategy': 'pami', 'profile': 'virtual', 'seeds': [5], 'repeats': 2}]})
        self.assertEqual([t.id for t in tasks], ['nominal__pami__virtual__s5__r0', 'nominal__pami__virtual__s5__r1'])

    def test_virtual_clock_refuses_a_non_python_program(self):
        bad = json.loads(json.dumps(CAMPAIGN))
        bad['strategies']['pami']['yellow'] = ['sdk/rust/target/release/examples/starter']
        with self.assertRaisesRegex(ValueError, 'only supports Python'):
            spec.expand(bad)

    def test_unknown_profile_key_is_rejected(self):
        bad = json.loads(json.dumps(CAMPAIGN))
        bad['profiles']['virtual']['speedup'] = 10
        with self.assertRaises(ValueError):
            spec.expand(bad)


class IsolationTests(unittest.TestCase):
    def build(self, task, slot, root):
        ports = {'command': 30000 + 32 * slot, 'camera': 30008 + 32 * slot, 'supervisor': 30016 + 32 * slot,
                 'pami_base': 30020 + 32 * slot, 'station_command': 30024 + 32 * slot, 'station_camera': 30025 + 32 * slot}
        run_dir = root / task.id
        return spec.build(task, CAMPAIGN, run_dir, ports), run_dir

    def test_two_matches_share_no_port_path_or_seed(self):
        with tempfile.TemporaryDirectory() as tmp:
            a, dir_a = self.build(spec.Task('nominal', 'pami', 'virtual', 11, 0), 0, Path(tmp))
            b, dir_b = self.build(spec.Task('radio_stress', 'pami', 'virtual', 12, 0), 1, Path(tmp))
            ports_a = {a['command_port'], a['command_port'] + 1, a['camera_port'], a['camera_port'] + 3, a['supervisor_port']}
            ports_b = {b['command_port'], b['command_port'] + 1, b['camera_port'], b['camera_port'] + 3, b['supervisor_port']}
            sensors_a = json.loads((dir_a / 'sensors.json').read_text())['simulation']
            sensors_b = json.loads((dir_b / 'sensors.json').read_text())['simulation']
            pami_ports_a = {sensors_a['pami']['base_port'] + i for i in range(2)} | {sensors_a['pami']['station_command_port'], sensors_a['pami']['station_camera_port']}
            pami_ports_b = {sensors_b['pami']['base_port'] + i for i in range(2)} | {sensors_b['pami']['station_command_port'], sensors_b['pami']['station_camera_port']}
            self.assertFalse((ports_a | pami_ports_a) & (ports_b | pami_ports_b))
            self.assertNotEqual(dir_a, dir_b)
            for path in json.dumps(a), json.dumps(b):
                self.assertNotIn('/runs/', path)                   # nothing points at a shared, fixed location
            self.assertIn(str(dir_a), json.dumps(a))
            self.assertNotIn(str(dir_b), json.dumps(a))
            self.assertEqual((sensors_a['random_seed'], sensors_b['random_seed']), (11, 12))
            self.assertEqual((sensors_a['pami']['random_seed'], sensors_b['pami']['random_seed']), (11, 12))
            self.assertEqual(sensors_b['pami']['radio']['loss_probability'], 0.3)
            self.assertEqual(sensors_a['pami']['radio']['loss_probability'], 0.0)          # scenarios do not leak
            self.assertEqual(a['env']['MATRIX_RUN_ID'], 'nominal__pami__virtual__s11__r0')

    def test_default_ports_are_never_used(self):
        with tempfile.TemporaryDirectory() as tmp:
            config, _ = self.build(spec.Task('nominal', 'pami', 'virtual', 1, 0), 0, Path(tmp))
            self.assertNotIn(config['command_port'], (8766, 8767))
            self.assertNotIn(config['supervisor_port'], (8770,))

    def test_port_blocks_are_disjoint_and_free(self):
        _, p0 = spec.ports_for_slot(41000, 0)
        _, p1 = spec.ports_for_slot(41000, 1)
        self.assertGreaterEqual(p1['command'] - p0['command'], spec.PORT_STRIDE)
        self.assertTrue(spec.port_is_free(p0['command']))

    def test_busy_port_moves_the_slot_to_another_block(self):
        import socket
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            busy = s.getsockname()[1]
            block, ports = spec.ports_for_slot(busy, 0)       # first block starts on the busy port
            self.assertEqual(block, 1)
            self.assertNotEqual(ports['command'], busy)


class BeaconIsolationTests(unittest.TestCase):
    def test_parallel_distributed_matches_get_their_own_beacon_ports_directory_and_radio_seed(self):
        campaign = json.loads((spec.ROOT / 'batch/campaigns/distributed.json').read_text())
        configs = []
        with tempfile.TemporaryDirectory() as tmp:
            for slot, seed in ((0, 1), (1, 2)):
                _, ports = spec.ports_for_slot(20000, slot)
                task = spec.Task('nominal', 'distributed', 'virtual', seed, 0)
                configs.append(spec.build(task, campaign, Path(tmp) / str(seed), ports))
        a, b = (c['beacons'] for c in configs)
        def tcp(x):
            return {x['base_port'] + team + camera for team in (0, 10) for camera in range(4)}
        def udp(x):
            return set(range(x['udp_base_port'], x['udp_base_port'] + 18))
        self.assertFalse(tcp(a) & tcp(b))
        self.assertFalse(udp(a) & udp(b))
        self.assertNotEqual(a['out_dir'], b['out_dir'])
        self.assertNotEqual(a['network']['seed'], b['network']['seed'])

    def test_beacons_are_refused_without_rendering(self):
        campaign = json.loads((spec.ROOT / 'batch/campaigns/distributed.json').read_text())
        campaign['profiles']['virtual']['headless'] = True
        _, ports = spec.ports_for_slot(20000, 0)
        with tempfile.TemporaryDirectory() as tmp, self.assertRaises(ValueError):
            spec.build(spec.Task('nominal', 'distributed', 'virtual', 1, 0), campaign, Path(tmp), ports)


class AnalysisTests(unittest.TestCase):
    def test_mann_whitney_detects_a_shift_and_accepts_equal_samples(self):
        a = [40, 41, 42, 43, 44, 45, 46, 47]
        self.assertGreater(analyze.mann_whitney_p(a, [x + 0.1 for x in a]), 0.5)
        self.assertLess(analyze.mann_whitney_p(a, [x + 20 for x in a]), 0.01)
        self.assertEqual(analyze.mann_whitney_p([1, 1, 1], [1, 1, 1]), 1.0)

    def test_trace_comparison_locates_the_first_divergence(self):
        with tempfile.TemporaryDirectory() as tmp:
            rows = [[i, i / 120, 0.1 * i, 0.0, 0.0, -0.1 * i, 0.0, 0.0, 7, 9, [0, 0, 0, 0]] for i in range(1, 50)]
            other = [list(r) for r in rows]
            for r in other[30:]:
                r[2] += 0.002
            for name, data in (('a', rows), ('b', other), ('c', rows)):
                d = Path(tmp) / 'matches' / name
                d.mkdir(parents=True)
                with gzip.open(d / 'physics_trace.jsonl.gz', 'wt') as f:
                    f.write('\n'.join(json.dumps(r) for r in data) + '\n')
            same = analyze.compare_traces(Path(tmp) / 'matches' / 'a', Path(tmp) / 'matches' / 'c')
            diff = analyze.compare_traces(Path(tmp) / 'matches' / 'a', Path(tmp) / 'matches' / 'b')
            self.assertTrue(same['identical'])
            self.assertFalse(diff['identical'])
            self.assertAlmostEqual(diff['first_divergence_s'], 31 / 120)
            self.assertAlmostEqual(diff['max_dev_yellow_m'], 0.002)
            self.assertEqual(diff['max_dev_blue_m'], 0.0)


class BeaconProcessingModelTests(unittest.TestCase):
    """The beacon computer's processing time is stated, not measured on the host."""

    def test_depends_on_image_beacon_and_frame_only(self):
        from beacons.node import modelled_ms
        model = {'fixed_ms': 2.0, 'per_megapixel_ms': 5.0, 'jitter_ms': 3.0, 'seed': 4}
        first = [modelled_ms(model, 2.0, 'yellow-central', n) for n in range(50)]
        self.assertEqual(first, [modelled_ms(model, 2.0, 'yellow-central', n) for n in range(50)])
        self.assertNotEqual(first, [modelled_ms(model, 2.0, 'blue-central', n) for n in range(50)])
        self.assertTrue(all(ms >= 0.0 for ms in first))
        self.assertEqual(modelled_ms({'fixed_ms': 1.0, 'per_megapixel_ms': 4.0}, 2.5, 'x', 0), 11.0)

    def test_unknown_key_is_refused(self):
        from beacons.node import modelled_ms
        with self.assertRaises(ValueError):
            modelled_ms({'per_pixel_ms': 1.0}, 2.0, 'x', 0)


if __name__ == '__main__':
    unittest.main()
