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
import signal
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
    last_write = time.monotonic()
    first_status = status

    def write(final_status, error):
        result['final_status'] = None if final_status is None else {'time_s': final_status.time_s, 'ended': final_status.ended, 'end_reason': final_status.end_reason}
        result['error'] = error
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
