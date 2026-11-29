#!/usr/bin/env python3
"""Validate paired KD leaf CSV samples and summarize their measured medians."""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from statistics import median


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--candidate-label', default='bucket',
                        help='implementation label of the candidate rows (bucket or candidate)')
    args = parser.parse_args()
    label = args.candidate_label
    groups = defaultdict(lambda: defaultdict(dict))
    for path in args.inputs:
        with path.open(newline='') as stream:
            for row in csv.DictReader(stream):
                if row['equivalence_verified'] != 'true':
                    raise ValueError(f'unverified sample in {path}')
                key = tuple(row[k] for k in ('dataset', 'points', 'queries', 'leaf_size', 'operation'))
                method, repeat = row['implementation'], int(row['repeat'])
                if method not in ('baseline', label) or repeat in groups[key][method]:
                    raise ValueError(f'invalid or duplicate sample in {path}')
                groups[key][method][repeat] = (float(row['milliseconds']), row['checksum'])
    if not groups:
        raise ValueError('no samples')
    fields = ['dataset', 'points', 'queries', 'leaf_size', 'operation', 'repeats',
              'baseline_ms', f'{label}_ms', f'baseline_over_{label}',
              'baseline_min_ms', 'baseline_max_ms', f'{label}_min_ms', f'{label}_max_ms']
    with args.output.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        for key, methods in groups.items():
            if set(methods) != {'baseline', label}:
                raise ValueError(f'unpaired methods: {key}')
            before, after = methods['baseline'], methods[label]
            if set(before) != set(after) or set(before) != set(range(len(before))):
                raise ValueError(f'unpaired repeats: {key}')
            if any(before[r][1] != after[r][1] for r in before):
                raise ValueError(f'checksum mismatch: {key}')
            a, b = [before[r][0] for r in before], [after[r][0] for r in after]
            if len({sample[1] for sample in before.values()}) != 1:
                raise ValueError(f'changing input/output checksum: {key}')
            if any(not math.isfinite(t) or t <= 0 for t in a + b):
                raise ValueError(f'invalid timing: {key}')
            writer.writerow([*key, len(a), median(a), median(b), median(a) / median(b),
                             min(a), max(a), min(b), max(b)])


if __name__ == '__main__':
    main()
