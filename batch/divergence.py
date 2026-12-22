"""First difference between two tick logs (``--tick-log``, see tick_log.gd).

    python3 -m batch.divergence runA/tick_log.jsonl runB/tick_log.jsonl

Records are compared channel by channel, in order; the report lists, for every channel that differs, the tick of its
first difference, earliest first. The earliest one is where the two runs parted; the later ones are its consequences.
"""
from __future__ import annotations

import collections
import gzip
import json
import sys
from pathlib import Path


def load(path):
    path = Path(path)
    opener = gzip.open if path.suffix == '.gz' else open
    channels = collections.defaultdict(list)
    with opener(path, 'rt', encoding='utf-8') as stream:
        for line in stream:
            try:
                record = json.loads(line)
            except json.JSONDecodeError:        # the last line of an interrupted run
                continue
            channels[record['channel']].append((record['tick'], record['value']))
    return channels


def first_differences(a, b):
    """``[(tick, channel, index, record_a, record_b)]``, earliest first. A missing record is ``None``."""
    out = []
    for channel in sorted(set(a) | set(b)):
        left, right = a.get(channel, []), b.get(channel, [])
        for index in range(max(len(left), len(right))):
            x = left[index] if index < len(left) else None
            y = right[index] if index < len(right) else None
            if x != y:
                out.append((min(r[0] for r in (x, y) if r is not None), channel, index, x, y))
                break
    return sorted(out, key=lambda row: (row[0], row[1]))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    a, b = load(argv[0]), load(argv[1])
    differences = first_differences(a, b)
    if not differences:
        print(f'identical: {sum(map(len, a.values()))} records on {len(a)} channels')
        return 0
    for tick, channel, index, x, y in differences:
        print(f'tick {tick}  {channel}  (record {index})\n    A {json.dumps(x)[:300]}\n    B {json.dumps(y)[:300]}')
    return 1


if __name__ == '__main__':
    sys.exit(main())
