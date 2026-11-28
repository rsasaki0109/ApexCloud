#!/usr/bin/env python3
"""Summarize alternating baseline/current external adapter and ICP rounds.

Each input CSV is one process run (`*_baseline_*` or `*_current_*`) whose rows
already report a median over its own repeats. This script requires every row to
be verified, checks that each library/operation appears in every round for both
builds, and reports the median of the per-round medians plus their range. Rows
for unchanged PCL/small_gicp code are drift controls, not optimization results.
"""
import argparse
import csv
import re
from collections import defaultdict
from pathlib import Path
from statistics import median

NAME = re.compile(r'kdtree_prune_(lidar|icp)_(baseline|current)_(q\d+_)?r(\d+)\.csv$')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    samples = defaultdict(lambda: defaultdict(dict))
    for path in sorted(args.directory.glob('kdtree_prune_*_r*.csv')):
        match = NAME.search(path.name)
        if not match:
            continue
        kind, build, queries, round_ = match.group(1), match.group(2), (match.group(3) or '').strip('_'), int(match.group(4))
        with path.open(newline='') as stream:
            for row in csv.DictReader(stream):
                verified = row.get('equivalence_verified', row.get('objective_accuracy_verified'))
                if verified != 'true':
                    raise ValueError(f'unverified row in {path}')
                key = (kind, queries or '-', row['algorithm' if kind == 'lidar' else 'operation'], row['library'])
                if round_ in samples[key][build]:
                    raise ValueError(f'duplicate sample {key} in {path}')
                samples[key][build][round_] = float(row['median_ns']) / 1e6
    if not samples:
        raise ValueError('no samples')
    with args.output.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['adapter', 'queries', 'operation', 'library', 'rounds',
                         'baseline_ms', 'current_ms', 'baseline_over_current',
                         'baseline_min_ms', 'baseline_max_ms', 'current_min_ms', 'current_max_ms'])
        for key, builds in samples.items():
            before, after = builds.get('baseline', {}), builds.get('current', {})
            if not before or set(before) != set(after):
                raise ValueError(f'unpaired rounds: {key}')
            a, b = list(before.values()), list(after.values())
            writer.writerow([*key, len(a), median(a), median(b), median(a) / median(b),
                             min(a), max(a), min(b), max(b)])


if __name__ == '__main__':
    main()
