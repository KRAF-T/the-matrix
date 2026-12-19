"""Check that both teams receive the same camera acquisition, from benchmark program reports.

    python3 -m validation.check_symmetry SCENARIO_DIR [--tolerance 0.02]
Reads SCENARIO_DIR/bench/{yellow,blue}.json (written by validation.bench_program). For every sensor present in
both, the effective rate and the number of sequence gaps must agree within the tolerance (relative; 0 gaps
tolerated as equal). Exit status 1 and a list of differences otherwise.
"""
import json
import pathlib
import sys


def compare(yellow, blue, tolerance=0.02):
    problems = []
    for sensor in sorted(set(yellow['rates_hz']) & set(blue['rates_hz'])):
        ry, rb = yellow['rates_hz'][sensor], blue['rates_hz'][sensor]
        if abs(ry - rb) > tolerance * max(ry, rb, 1e-9):
            problems.append(f'{sensor}: rate yellow {ry} Hz vs blue {rb} Hz')
        gy, gb = yellow['sequence_gaps'].get(sensor, 0), blue['sequence_gaps'].get(sensor, 0)
        if abs(gy - gb) > max(tolerance * max(gy, gb), 15):      # 10-11 samples are lost once when the stream connects
            problems.append(f'{sensor}: sequence gaps yellow {gy} vs blue {gb}')
    for sensor in sorted(set(yellow['rates_hz']) ^ set(blue['rates_hz'])):
        problems.append(f'{sensor}: only delivered to one team')
    return problems


def main(argv):
    directory = pathlib.Path(argv[1])
    tolerance = float(argv[argv.index('--tolerance') + 1]) if '--tolerance' in argv else 0.02
    reports = [json.loads((directory / 'bench' / f'{team}.json').read_text()) for team in ('yellow', 'blue')]
    problems = compare(*reports, tolerance=tolerance)
    print(directory.name, 'SYMMETRIC' if not problems else 'ASYMMETRIC')
    for problem in problems:
        print('  ', problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
