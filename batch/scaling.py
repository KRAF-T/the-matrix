"""Write one campaign file per worker count, to measure throughput and cost against parallelism.

    python -m batch.scaling batch/campaigns/mirror-cameras.json --out runs/scaling --workers 1 2 4 8 \
        --profiles virtual_noview realtime_noview --scenario nominal --seeds-from 201
    python -m batch.campaign run runs/scaling/w4.json --out runs/scaling/w4 --workers 4

Each level runs ``max(min_tasks, workers)`` matches per profile, with consecutive seeds from ``--seeds-from`` (the same
seeds at every level, so that levels are compared on the same matches).
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path


def levels(base, workers, profiles, scenario, seeds_from, min_tasks, match_timeout):
    for n in workers:
        campaign = copy.deepcopy(base)
        campaign.pop('matrix', None)
        campaign['name'] = f'{base["name"]}-w{n}'
        campaign['profiles'] = {name: base['profiles'][name] for name in profiles}
        campaign['scenarios'] = {scenario: base['scenarios'][scenario]}
        campaign['seeds'] = list(range(seeds_from, seeds_from + max(min_tasks, n)))
        campaign['repeats'] = 1
        campaign.setdefault('limits', {})['match_timeout_wall_s'] = match_timeout
        yield n, campaign


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaign', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--workers', type=int, nargs='+', default=[1, 2, 4, 8])
    parser.add_argument('--profiles', nargs='+', required=True)
    parser.add_argument('--scenario', default='nominal')
    parser.add_argument('--seeds-from', type=int, default=201)
    parser.add_argument('--min-tasks', type=int, default=1)
    parser.add_argument('--match-timeout', type=float, default=900)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    base = json.loads(args.campaign.read_text(encoding='utf-8'))
    for n, campaign in levels(base, args.workers, args.profiles, args.scenario, args.seeds_from, args.min_tasks,
                              args.match_timeout):
        path = args.out / f'w{n}.json'
        path.write_text(json.dumps(campaign, indent=1), encoding='utf-8')
        print(path)


if __name__ == '__main__':
    main()
