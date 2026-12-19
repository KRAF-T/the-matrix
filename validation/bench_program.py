"""Benchmark / validation match program (public SDK only).

Reads all sensors for the whole match, drives a gentle pattern, and writes a JSON summary: effective rates,
sequence gaps, maximum ages, delivery latency (wall), and the behaviour at the end of the match.

    python3 -m validation.bench_program --out DIR [--leave-at SECONDS] [--no-drive]
"""
import argparse
import collections
import dataclasses
import hashlib
import json
import os
import pathlib
import signal
import time

from match_sdk import MatchRobot


class Probe:
    """What the program really received: identity fields, calibration, image content, sensor values."""
    def __init__(self, robot, frames_dir, result):
        self.dir = frames_dir
        self.dir.mkdir(parents=True, exist_ok=True)
        self.seen = {}
        self.identity = collections.defaultdict(set)
        self.images = {}
        self.values = collections.defaultdict(lambda: {'n': 0})
        self.first_time = {}
        calibrations = robot.camera_calibrations
        result['probe'] = {
            'owner_id': robot.owner_id, 'match_session_id': robot.match_session_id, 'session_id': robot.session_id,
            'inventory': {k: (list(v) if isinstance(v, tuple) else v) for k, v in robot.inventory().items()},
            'calibrations': {cid: dataclasses.asdict(cal) for cid, cal in calibrations.items()},
            'configuration_cameras': robot.configuration['simulation'].get('cameras'),
            'configuration_keys': sorted(robot.configuration),
        }
        self.result = result

    def observe(self, sid, sample):
        if sample is None or self.seen.get(sid) == sample.metadata.sequence:
            return
        self.seen[sid] = sample.metadata.sequence
        meta = sample.metadata
        self.identity[sid].add((meta.owner_id, meta.match_session_id, meta.session_id, meta.frame_id,
                                getattr(sample, 'calibration_id', '')))
        if hasattr(sample, 'image'):
            digest = hashlib.sha256(sample.image).hexdigest()
            record = self.images.setdefault(sid, {'count': 0, 'distinct': set(), 'bytes_min': None, 'bytes_max': 0,
                                                  'size': [sample.width, sample.height], 'valid_false': 0})
            record['count'] += 1
            record['distinct'].add(digest)
            record['bytes_min'] = len(sample.image) if record['bytes_min'] is None else min(record['bytes_min'], len(sample.image))
            record['bytes_max'] = max(record['bytes_max'], len(sample.image))
            record['valid_false'] += int(not meta.valid)
            record.setdefault('jpeg_framing_ok', sample.image[:2] == b'\xff\xd8' and sample.image[-2:] == b'\xff\xd9')
            first = self.first_time.setdefault(sid, meta.acquisition_time_s)
            for label, due in (('first', True), ('mid', meta.acquisition_time_s - first >= 50.0)):
                path = self.dir / f'{sid}-{label}.jpg'
                if due and not path.exists():
                    path.write_bytes(sample.image)
            (self.dir / f'{sid}-last.jpg').write_bytes(sample.image)
        elif hasattr(sample, 'distances_m'):
            valid = [d for d, ok in zip(sample.distances_m, sample.valid_points) if ok]
            v = self.values['lidar']
            v['n'] += 1
            v['points'] = len(sample.distances_m)
            v['valid_fraction_last'] = round(len(valid) / max(1, len(sample.distances_m)), 3)
            v['min_range_m'] = round(min(valid), 3) if valid and (v.get('min_range_m') is None or min(valid) < v['min_range_m']) else v.get('min_range_m')
        elif hasattr(sample, 'angular_velocity_rad_s'):
            v = self.values['imu']
            v['n'] += 1
            v['last_gyro_rad_s'] = [round(x, 4) for x in sample.angular_velocity_rad_s]
            v['last_specific_force_m_s2'] = [round(x, 3) for x in sample.specific_force_m_s2]
        elif hasattr(sample, 'cumulative_ticks'):
            v = self.values['wheel_encoders']
            v['n'] += 1
            v['wheel_ids'] = list(sample.wheel_ids)
            v['last_ticks'] = list(sample.cumulative_ticks)
            v['ticks_per_revolution'] = sample.ticks_per_revolution

    def summary(self):
        return {
            'identity': {sid: sorted(map(list, ids)) for sid, ids in self.identity.items()},
            'images': {sid: {**{k: v for k, v in rec.items() if k != 'distinct'}, 'distinct_images': len(rec['distinct']),
                             'sha256_of_first_distinct': sorted(rec['distinct'])[:1]} for sid, rec in self.images.items()},
            'values': dict(self.values)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--team', default=os.environ.get('MATRIX_TEAM'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--leave-at', type=float, help='disconnect (close) at this simulated time')
    ap.add_argument('--no-drive', action='store_true')
    ap.add_argument('--probe', action='store_true',
                    help='also record what was really received: identifiers, calibrations, image hashes/statistics, sensor values; '
                         'save the first, middle and last frame of every camera under OUT/frames-TEAM/')
    args = ap.parse_args()
    out = pathlib.Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    robot = MatchRobot(args.team)
    robot.ready()
    robot.wait_started(timeout=120)
    cache = robot.start_sensors()
    offset, offset_error = robot.clock_offset()
    cache.set_clock_offset(offset)
    max_age = collections.defaultdict(float)
    gaps = collections.Counter()
    last_seq = {}
    latency = collections.defaultdict(list)
    seen_seq = {}
    wall0 = time.monotonic()
    status = robot.status()
    sim0 = status.time_s
    clock_checks = []
    phase_t = 0.0
    result = {'team': args.team, 'left_early': False, 'clock_offset_error_ms': round(1000 * offset_error, 2)}
    probe = Probe(robot, out / f'frames-{args.team}', result) if args.probe else None
    last_write = time.monotonic()
    first_status = status

    def write(final_status, error):
        result['final_status'] = None if final_status is None else {'time_s': final_status.time_s, 'ended': final_status.ended, 'end_reason': final_status.end_reason}
        result['error'] = error
        if probe is not None:
            result['probe'].update(probe.summary())
        result['rates_hz'] = {sid: round(cache.count(sid) / max(1e-9, (final_status.time_s - sim0)), 2) for sid in cache.ids()} if final_status else {}
        result['window_rates_hz'] = {sid: round(cache.rate_hz(sid), 2) for sid in cache.ids()}
        result['counts'] = {sid: cache.count(sid) for sid in cache.ids()}
        result['sequence_gaps'] = {sid: cache.dropped(sid) for sid in cache.ids()}
        result['max_age_s'] = {k: round(v, 3) for k, v in max_age.items()}
        result['latency_wall_ms'] = {sid: {'mean': round(1000 * m, 1), 'max': round(1000 * w, 1), 'n': n}
                                     for sid in cache.ids() for (m, w, n) in [cache.latency_s(sid) or (0, 0, 0)] if n}
        result['camera_dropped_packets'] = robot.source.dropped_packets if hasattr(robot, 'source') else None
        result['wall_s'] = time.monotonic() - wall0
        result['sim_s'] = (final_status.time_s - sim0) if final_status else None
        (out / f'{args.team}.json').write_text(json.dumps(result, indent=1))

    def on_term(*_):
        write(status, 'terminated by supervisor')
        os._exit(0)
    signal.signal(signal.SIGTERM, on_term)
    try:
        while True:
            status = robot.status()
            cache.check()
            if status.ended:
                break
            if args.leave_at is not None and status.time_s >= args.leave_at:
                result['left_early'] = True
                result['left_at_sim_s'] = status.time_s
                break
            for sid in cache.ids():
                age = cache.age_s(sid)
                if age is not None:
                    max_age[sid] = max(max_age[sid], age)
                if probe is not None:
                    probe.observe(sid, cache.latest(sid))
            if time.monotonic() - last_write > 5:
                write(status, None)
                last_write = time.monotonic()
            if not args.no_drive:
                t = status.time_s
                try:
                    robot.drive(forward=-0.3 if int(t / 4) % 2 == 0 else 0.3, turn=0.0)
                except RuntimeError:
                    if not robot.status().ended:
                        raise
                    status = robot.status()
                    break
            time.sleep(0.05)
        if status.ended:
            time.sleep(0.3)
            enc = cache.latest('wheel_encoders')
            time.sleep(0.4)
            enc2 = cache.latest('wheel_encoders')
            result['encoders_after_end_delta_ticks'] = None if enc is None or enc2 is None else [b - a for a, b in zip(enc.cumulative_ticks, enc2.cumulative_ticks)]
            try:
                robot.drive(forward=0.5)
                result['drive_after_end'] = 'accepted'
            except RuntimeError as exc:
                result['drive_after_end'] = 'refused: ' + str(exc)
    except Exception as exc:
        result['exception'] = repr(exc)
        raise
    finally:
        write(status, result.get('exception'))
        try:
            robot.stop()
        except Exception:
            pass
        robot.close()


if __name__ == '__main__':
    main()
