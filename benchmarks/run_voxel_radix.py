#!/usr/bin/env python3
"""Run the voxel-centroid radix/fast-key experiment and record its environment.

Same-binary before/after against the frozen 115e81b implementation, then three
runs of the external Boreas adapter (ApexCloud, PCL, small_gicp; current tree).
Commands run sequentially after builds finish; a nonzero exit aborts the run.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

BASELINE = '115e81bc40eb825836501b7b7b413d4caa4c1aff'
SOURCES = ['include/apexcloud/filters/filters.hpp', 'tests/test_filters.cpp',
           'benchmarks/voxel_radix_compare.cpp', 'benchmarks/lidar_compare.cpp',
           'benchmarks/run_voxel_radix.py']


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
    scan = work / 'datasets/boreas/boreas_first_scan.ply'
    harness = work / 'build-release/apexcloud_voxel_radix_compare'
    lidar = work / 'build-pcl/apexcloud_lidar_compare'
    for binary in (harness, lidar):
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = [
        ('voxel_radix_synthetic.csv', [harness, '--points', '1000000', '--repeats', '7']),
        ('voxel_radix_boreas.csv', [harness, '--input', scan, '--leaf', '0.5', '--repeats', '11']),
    ] + [(f'voxel_radix_lidar_r{r}.csv', [lidar, scan, '7', '256']) for r in range(3)]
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
        'fixture_provenance': 'lidar_boreas_provenance.json',
        'fixture_sha256': sha256(scan),
        'source_sha256': {s: sha256(root / s) for s in SOURCES},
        'binary_sha256': {rel(b): sha256(b) for b in (harness, lidar)},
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
    environment['all_stderr_empty'] = all(not (out / f'{n}.stderr').read_text() for n, _ in commands)
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'voxel_radix_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
