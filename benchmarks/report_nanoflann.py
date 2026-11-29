#!/usr/bin/env python3
"""Validate nanoflann comparison CSV samples and summarize medians and ranges.

Rows must be verified, repeats complete and unique, and query checksums equal
across implementations (they mix returned distance bits only).
"""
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
    args = parser.parse_args()
    groups = defaultdict(lambda: defaultdict(dict))
    for path in args.inputs:
        with path.open(newline='') as stream:
            for row in csv.DictReader(stream):
                if row['equivalence_verified'] != 'true':
                    raise ValueError(f'unverified sample in {path}')
                key = (path.stem, row['dataset'], row['points'], row['queries'], row['operation'])
                impl = (row['implementation'], row['leaf_size'])
                repeat = int(row['repeat'])
                if repeat in groups[key][impl]:
                    raise ValueError(f'duplicate sample {key} {impl}')
                ms = float(row['milliseconds'])
                if not math.isfinite(ms) or ms <= 0:
                    raise ValueError(f'invalid timing {key} {impl}')
                groups[key][impl][repeat] = (ms, row['checksum'])
    if not groups:
        raise ValueError('no samples')
    with args.output.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['run', 'dataset', 'points', 'queries', 'operation', 'implementation', 'leaf_size',
                         'repeats', 'median_ms', 'min_ms', 'max_ms', 'apexcloud_over_this'])
        for key, impls in groups.items():
            repeats = {len(v) for v in impls.values()}
            if len(repeats) != 1 or any(set(v) != set(range(len(v))) for v in impls.values()):
                raise ValueError(f'incomplete repeats: {key}')
            if key[4] != 'build' and len({s[1] for v in impls.values() for s in v.values()}) != 1:
                raise ValueError(f'checksum differs across implementations: {key}')
            apex = [v for (name, _), v in impls.items() if name.startswith('apexcloud')]
            if len(apex) != 1:
                raise ValueError(f'expected one ApexCloud implementation: {key}')
            apex_median = median(s[0] for s in apex[0].values())
            for (name, leaf), samples in impls.items():
                times = [s[0] for s in samples.values()]
                writer.writerow([*key, name, leaf, len(times), median(times), min(times), max(times),
                                 apex_median / median(times)])


if __name__ == '__main__':
    main()
