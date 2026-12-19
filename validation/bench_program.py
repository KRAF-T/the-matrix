"""Benchmark / validation match program (public SDK only).

Reads all sensors for the whole match, drives a gentle pattern, and writes a JSON summary: effective rates,
sequence gaps, maximum ages, delivery latency (wall), and the behaviour at the end of the match.

    python3 -m validation.bench_program --out DIR [--leave-at SECONDS] [--no-drive]
"""
import argparse
import collections
import json
import os
import pathlib
import time

from match_sdk import MatchRobot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--team', default=os.environ.get('MATRIX_TEAM'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--leave-at', type=float, help='disconnect (close) at this simulated time')
    ap.add_argument('--no-drive', action='store_true')
    args = ap.parse_args()
    out = pathlib.Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    robot = MatchRobot(args.team)
    robot.ready()
    robot.wait_started(timeout=120)
    cache = robot.start_sensors()
    offset, offset_error = robot.clock_offset()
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
                s = cache.latest(sid)
                seq = s.metadata.sequence
                if seen_seq.get(sid) != seq:
                    if sid in last_seq and seq != last_seq[sid] + 1:
                        gaps[sid] += seq - last_seq[sid] - 1
                    last_seq[sid] = seq
                    seen_seq[sid] = seq
                    mono = s.metadata.acquisition_monotonic_us
                    if mono:
                        latency[sid].append(time.monotonic() - (mono / 1e6 + offset))   # acquisition -> observed by this loop
            if not args.no_drive:
                t = status.time_s
                robot.drive(forward=-0.3 if int(t / 4) % 2 == 0 else 0.3, turn=0.0)
            time.sleep(0.05)
        result['final_status'] = {'time_s': status.time_s, 'ended': status.ended, 'end_reason': status.end_reason}
        if status.ended:
            time.sleep(0.5)
            enc = cache.latest('wheel_encoders')
            time.sleep(0.5)
            enc2 = cache.latest('wheel_encoders')
            result['encoders_after_end_delta_ticks'] = None if enc is None or enc2 is None else [b - a for a, b in zip(enc.cumulative_ticks, enc2.cumulative_ticks)]
            try:
                robot.drive(forward=0.5)
                result['drive_after_end'] = 'accepted'
            except RuntimeError as exc:
                result['drive_after_end'] = 'refused: ' + str(exc)
    finally:
        result['rates_hz'] = {sid: round(cache.rate_hz(sid), 2) for sid in cache.ids()}
        result['counts'] = {sid: cache.count(sid) for sid in cache.ids()}
        result['sequence_gaps'] = dict(gaps)
        result['max_age_s'] = {k: round(v, 3) for k, v in max_age.items()}
        result['latency_wall_ms'] = {k: {'mean': round(1000 * sum(v) / len(v), 1), 'max': round(1000 * max(v), 1), 'n': len(v)}
                                     for k, v in latency.items() if v}
        result['camera_dropped_packets'] = robot.source.dropped_packets
        result['wall_s'] = time.monotonic() - wall0
        result['sim_s'] = status.time_s - sim0
        (out / f'{args.team}.json').write_text(json.dumps(result, indent=1))
        try:
            robot.stop()
        except Exception:
            pass
        robot.close()


if __name__ == '__main__':
    main()
