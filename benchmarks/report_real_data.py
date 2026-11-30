#!/usr/bin/env python3
"""Summarise run_real_data.py output as same-process ratios (CSV + stdout)."""
import argparse
import csv
import statistics
from collections import defaultdict
from pathlib import Path


def rows(path: Path):
    return list(csv.DictReader([l for l in path.read_text().splitlines() if l and not l.startswith('#')]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args()
    out = []
    for path in sorted(args.results.glob('gicp_*.csv')):
        label = path.stem[5:]
        r = {(x['library'], x['threads']): x for x in rows(path)}
        a, s, a4 = r[('apexcloud_gicp', '1')], r[('small_gicp_gicp', '1')], r[('apexcloud_gicp', '4')]
        out.append(['gicp', label, 'apexcloud_1t_ms', a['median_ms'], 'small_gicp_1t_ms', s['median_ms'],
                    f"{float(a['median_ms']) / float(s['median_ms']):.3f}",
                    f"apex4={float(a4['median_ms']):.1f}ms rot_err={float(a['rotation_error_rad']):.2e} "
                    f"trans_err={float(a['translation_error_m']):.3f} agreement={float(s['agreement_translation_m']):.1e}m "
                    f"iterations={a['iterations']}/{s['iterations']}"])
    for path in sorted(args.results.glob('nanoflann_*.csv')):
        label = path.stem[10:]
        t = defaultdict(list)
        for x in rows(path):
            t[(x['operation'], x['implementation'], x['leaf_size'])].append(float(x['milliseconds']))
        m = {k: statistics.median(v) for k, v in t.items()}
        for op in ['build', 'nearest', 'knn1', 'knn10', 'knn17', 'knn64', 'radius_0.5']:
            nano = m[(op, 'nanoflann_inplace' if op == 'build' else 'nanoflann', '16')]
            for impl in (['apexcloud_snapshot', 'apexcloud_midpoint_snapshot'] if op == 'build' else ['apexcloud', 'apexcloud_midpoint']):
                out.append(['nanoflann', label, f'{op}/{impl}_ms', f'{m[(op, impl, "16")]:.3f}', 'nanoflann16_ms', f'{nano:.3f}',
                            f'{m[(op, impl, "16")] / nano:.3f}', ''])
    for path in sorted(args.results.glob('lidar_*.csv')):
        label = path.stem[6:]
        r = defaultdict(dict)
        for x in rows(path):
            r[x['algorithm']][x['library']] = float(x['median_ns']) / 1e6
        for alg, libs in r.items():
            base = libs.get('apexcloud_workspace', libs.get('apexcloud'))
            for lib, ms in libs.items():
                if lib.startswith('apexcloud'):
                    continue
                out.append(['lidar', label, f'{alg}/apexcloud_ms', f'{base:.3f}', f'{lib}_ms', f'{ms:.3f}', f'{base / ms:.3f}', ''])
    for path in sorted(args.results.glob('threads_*.csv')):
        t = defaultdict(list)
        for x in rows(path):
            t[(x['operation'], x['implementation'], x['threads'])].append(float(x['milliseconds']))
        m = {k: statistics.median(v) for k, v in t.items()}
        for (op, impl, th), v in sorted(m.items()):
            if impl != 'apexcloud':
                continue
            nano = m.get((op, 'nanoflann_leaf10_inplace', th))
            out.append(['threads', path.stem[8:], f'{op}/{th}t_ms', f'{v:.3f}', 'nanoflann_ms' if nano else '',
                        f'{nano:.3f}' if nano else '', f'{v / nano:.3f}' if nano else '', ''])
    with args.csv.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['suite', 'input', 'apexcloud_metric', 'apexcloud_value', 'competitor_metric', 'competitor_value',
                    'apexcloud_over_competitor', 'notes'])
        w.writerows(out)
    for row in out:
        print(' '.join(row))


if __name__ == '__main__':
    main()
