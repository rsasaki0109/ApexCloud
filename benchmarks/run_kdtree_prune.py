#!/usr/bin/env python3
"""Run the KD cell-bound/candidate-set experiment and record its environment.

Every command runs sequentially after all builds have finished. Each command's
stdout/stderr and exit status are kept; a nonzero exit aborts the run. The
same-binary paired comparison embeds the frozen baseline. External adapter and
ICP before/after rows alternate separately built baseline and current binaries
over identical inputs, so unchanged PCL/small_gicp rows act as drift controls.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

BASELINE = 'ad4f851fd58e1d78536730aad16974f753551ea5'
SOURCES = ['include/apexcloud/spatial/kdtree.hpp', 'tests/test_spatial.cpp',
           'benchmarks/kdtree_prune_compare.cpp', 'benchmarks/report_kdtree_leaf.py',
           'benchmarks/lidar_compare.cpp', 'benchmarks/small_gicp_icp_compare.cpp',
           'benchmarks/query_allocation_compare.cpp', 'benchmarks/run_kdtree_prune.py']


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(command):
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, required=True,
                        help='directory holding build-release, build-pcl, build-base-pcl, datasets and ext')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--rounds', type=int, default=3, help='alternating external/ICP rounds')
    args = parser.parse_args()
    if args.rounds <= 0:
        raise ValueError('rounds must be positive')
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output
    out.mkdir(parents=True, exist_ok=True)
    scan = work / 'datasets/boreas/boreas_first_scan.ply'
    prune = work / 'build-release/apexcloud_kdtree_prune_compare'
    alloc = work / 'build-release/apexcloud_query_allocation_compare'
    lidar = {'current': work / 'build-pcl/apexcloud_lidar_compare',
             'baseline': work / 'build-base-pcl/apexcloud_lidar_compare'}
    icp = {'current': work / 'build-pcl/apexcloud_small_gicp_icp_compare',
           'baseline': work / 'build-base-pcl/apexcloud_small_gicp_icp_compare'}
    binaries = [prune, alloc, *lidar.values(), *icp.values()]
    for binary in binaries:
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = [
        ('kdtree_prune_synthetic.csv', [prune, '--points', '1000000', '--queries', '1000',
                                        '--repeats', '7', '--build-repeats', '3']),
        ('kdtree_prune_boreas.csv', [prune, '--input', scan, '--queries', '1000',
                                     '--repeats', '7', '--build-repeats', '3']),
        ('kdtree_prune_batch_volume.csv', [prune, '--points', '1000000', '--queries', '10000',
                                           '--repeats', '7', '--build-repeats', '3',
                                           '--scenario', 'volume', '--radius', '0']),
        ('kdtree_prune_batch_boreas.csv', [prune, '--input', scan, '--queries', '10000',
                                           '--repeats', '7', '--build-repeats', '3', '--radius', '0']),
        ('kdtree_prune_allocations_boreas.txt', [alloc, '1', '1000', '3', '17', '--input', scan]),
    ]
    for r in range(args.rounds):
        order = ['baseline', 'current'] if r % 2 == 0 else ['current', 'baseline']
        for which in order:
            commands.append((f'kdtree_prune_lidar_{which}_q256_r{r}.csv', [lidar[which], scan, '7', '256']))
        for which in order:
            commands.append((f'kdtree_prune_lidar_{which}_q10000_r{r}.csv', [lidar[which], scan, '7', '10000']))
        for which in order:
            commands.append((f'kdtree_prune_icp_{which}_r{r}.csv', [icp[which], '100000', '7']))
    environment = {
        'baseline_revision': BASELINE,
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0],
        'flags': 'CMake Release -O3 -DNDEBUG -std=gnu++20; no fast-math or architecture flags',
        'eigen': '3.4.0 (distribution libeigen3-dev)',
        'os': platform.platform(),
        'cpu': text(['lscpu']),
        'threads': 1,
        'host': 'shared cloud VM; no affinity; dynamic frequency; commands sequential after builds; '
                'no hardware performance counters collected',
        'leaf_size': 16,
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'pcl': '1.14.0; template kernels PCL_NO_PRECOMPILE=1, distribution supporting libraries',
        'fixture_provenance': 'lidar_boreas_provenance.json',
        'fixture_sha256': sha256(scan),
        'source_sha256': {s: sha256(root / s) for s in SOURCES},
        'binary_sha256': {str(b.relative_to(work.parent)): sha256(b) for b in binaries},
        'commands': [[name, [str(Path(c).relative_to(work.parent)) if isinstance(c, Path) else c
                             for c in command]] for name, command in commands],
        'exit_codes': {},
    }
    for name, command in commands:
        result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
        (out / name).write_text(result.stdout)
        (out / f'{name}.stderr').write_text(result.stderr)
        environment['exit_codes'][name] = result.returncode
        if result.returncode:
            raise RuntimeError(f'{name} failed: {result.stderr}')
    environment['all_stderr_empty'] = all(not (out / f'{n}.stderr').read_text() for n, _ in commands)
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'kdtree_prune_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
