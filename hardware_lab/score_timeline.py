#!/usr/bin/env python3
"""Evaluation-only snapshot score history; not an official live score."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autonomy.evaluation import load_jsonl
from autonomy.scoring import score_final


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run', type=Path)
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    rows = load_jsonl(args.run / 'evaluation' / 'ground_truth.jsonl')
    selected = []
    next_t = 0.0
    for row in rows:
        if row['t'] + 1e-6 >= next_t:
            score = score_final(row)
            selected.append({k: score[k] for k in ('t', 'stones_in_zones', 'walls', 'arrival', 'total')})
            next_t += 1.0
    args.out.write_text(json.dumps({'meaning': 'counterfactual partial score per snapshot, not official live score',
                                    'samples': selected}, indent=2))


if __name__ == '__main__':
    main()
