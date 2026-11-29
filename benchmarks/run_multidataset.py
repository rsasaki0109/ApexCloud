#!/usr/bin/env python3
"""Repeat the main comparisons on additional Boreas fixtures (winter, Aeva).

For each fixture: the PCL/small_gicp adapter (256 and 10,000 k10 probes, voxel
centroids), the nanoflann adapter, and the same-binary voxel (vs 115e81b) and KD
(vs 9ab5b17) harnesses. Commands run sequentially; a nonzero exit aborts.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

SOURCES = ['include/apexcloud/spatial/kdtree.hpp', 'include/apexcloud/filters/filters.hpp',
           'benchmarks/lidar_compare.cpp', 'benchmarks/nanoflann_compare.cpp',
           'benchmarks/voxel_radix_compare.cpp', 'benchmarks/kdtree_ties_compare.cpp',
           'benchmarks/fetch_lidar_sample.py', 'benchmarks/run_multidataset.py']


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(command):
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output
    out.mkdir(parents=True, exist_ok=True)
    scans = {'winter': work / 'datasets/boreas/boreas_winter_scan.ply',
             'aeva': work / 'datasets/boreas/boreas_aeva_scan.ply'}
    lidar = work / 'build-pcl/apexcloud_lidar_compare'
    nano = work / 'build-release/apexcloud_nanoflann_compare'
    voxel = work / 'build-release/apexcloud_voxel_radix_compare'
    kd = work / 'build-release/apexcloud_kdtree_ties_compare'
    binaries = (lidar, nano, voxel, kd)
    for binary in binaries + tuple(scans.values()):
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = []
    for name, scan in scans.items():
        commands += [
            (f'multi_{name}_lidar_q256.csv', [lidar, scan, '7', '256']),
            (f'multi_{name}_lidar_q10000.csv', [lidar, scan, '7', '10000']),
            (f'multi_{name}_nanoflann.csv', [nano, '--input', scan, '--queries', '10000', '--repeats', '7', '--build-repeats', '5']),
            (f'multi_{name}_voxel.csv', [voxel, '--input', scan, '--leaf', '0.5', '--repeats', '11']),
            (f'multi_{name}_kdtree.csv', [kd, '--input', scan, '--queries', '1000', '--repeats', '7', '--build-repeats', '3']),
        ]
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) else p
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
        'pcl': '1.14.0; template kernels PCL_NO_PRECOMPILE=1, distribution supporting libraries',
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'fixture_provenance': ['lidar_winter_provenance.json', 'lidar_aeva_provenance.json'],
        'fixture_sha256': {k: sha256(v) for k, v in scans.items()},
        'nanoflann_commit': text(['git', '-C', str(work / 'ext/nanoflann'), 'rev-parse', 'HEAD']).strip(),
        'source_sha256': {s: sha256(root / s) for s in SOURCES},
        'binary_sha256': {rel(b): sha256(b) for b in binaries},
        'commands': [[name, [rel(c) for c in command]] for name, command in commands],
        'exit_codes': {},
    }
    for name, command in commands:
        result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
        (out / name).write_text(result.stdout)
        (out / f'{name}.stderr').write_text(result.stderr)
        environment['exit_codes'][name] = result.returncode
        if result.returncode:
            raise RuntimeError(f'{name} failed: {result.stderr}')
    environment['stderr_note'] = 'nanoflann adapter stderr holds one validation line; others empty'
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'multidataset_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
