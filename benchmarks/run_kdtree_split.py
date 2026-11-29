#!/usr/bin/env python3
"""Run the median/midpoint KD split-rule comparison and record its environment.

Each command validates identical outputs between the rules before timing. The
Aeva scan is run whole and cropped to 1 km (its far returns reach 1.3e8 m).
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

SOURCES = ['include/apexcloud/spatial/kdtree.hpp', 'tests/test_spatial.cpp',
           'benchmarks/kdtree_split_rules.cpp', 'benchmarks/run_kdtree_split.py']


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
    harness = work / 'build-release/apexcloud_kdtree_split_rules'
    data = work / 'datasets/boreas'
    for binary in (harness,):
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = [
        ('kdtree_split_first.csv', [harness, '--input', scan, '--label', 'first', '--repeats', '7']),
        ('kdtree_split_winter.csv', [harness, '--input', data / 'boreas_winter_scan.ply', '--label', 'winter', '--repeats', '7']),
        ('kdtree_split_aeva.csv', [harness, '--input', data / 'boreas_aeva_scan.ply', '--label', 'aeva', '--repeats', '7']),
        ('kdtree_split_aeva_1km.csv', [harness, '--input', data / 'boreas_aeva_scan.ply', '--label', 'aeva_within_1km',
                                       '--max-range', '1000', '--repeats', '7']),
    ]
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) else p
    environment = {
        'threads': 1,
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0],
        'flags': 'CMake Release -O3 -DNDEBUG -std=gnu++20; no fast-math or architecture flags',
        'eigen': '3.4.0 (distribution libeigen3-dev)',
        'os': platform.platform(),
        'cpu': text(['lscpu']),
        'host': 'shared cloud VM; no affinity; dynamic frequency; commands sequential after builds; '
                'no hardware performance counters collected',
        'fixture_provenance': 'lidar_boreas_provenance.json',
        'fixture_sha256': sha256(scan),
        'source_sha256': {s: sha256(root / s) for s in SOURCES},
        'binary_sha256': {rel(b): sha256(b) for b in (harness,)},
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
    environment['stderr_note'] = 'stderr holds one validation line per command'
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'kdtree_split_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
