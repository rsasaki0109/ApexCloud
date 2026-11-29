#!/usr/bin/env python3
"""Summarise run_gap_round.py output: medians per job, version and row key.

Thread and nanoflann rows pool every timed repeat of every round. GICP rows
report per-run medians already; the summary takes the median of those.
"""
import argparse
import csv
import statistics
from collections import defaultdict
from pathlib import Path


def rows(path: Path):
    lines = [l for l in path.read_text().splitlines() if l and not l.startswith('#')]
    return list(csv.DictReader(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args()
    samples = defaultdict(list)
    for path in sorted(args.results.glob('*_r[0-9]*.csv')):
        stem = path.stem
        job, version, _ = stem.rsplit('_', 2)
        for r in rows(path):
            if job.startswith('threads'):
                key = (r['operation'], r['implementation'], r['threads'])
                samples[(job, key, version)].append(float(r['milliseconds']))
            elif job.startswith('gicp'):
                key = (r['case'], r['library'], r['threads'])
                samples[(job, key, version)].append(float(r['median_ms']))
            else:
                key = (r['dataset'], r['operation'], f"{r['implementation']}_{r['leaf_size']}")
                samples[(job, key, version)].append(float(r['milliseconds']))
    keys = sorted({(job, key) for job, key, _ in samples})
    with args.csv.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['job', 'key', 'baseline_median_ms', 'candidate_median_ms', 'baseline_over_candidate', 'samples_each'])
        for job, key in keys:
            b, c = samples.get((job, key, 'baseline'), []), samples.get((job, key, 'candidate'), [])
            bm = statistics.median(b) if b else None
            cm = statistics.median(c) if c else None
            ratio = f'{bm / cm:.3f}' if bm and cm else ''
            w.writerow([job, '/'.join(key), f'{bm:.3f}' if bm else '', f'{cm:.3f}' if cm else '', ratio, f'{len(b)}/{len(c)}'])
            print(job, '/'.join(key), bm and round(bm, 2), cm and round(cm, 2), ratio)


if __name__ == '__main__':
    main()
