#!/usr/bin/env python3
"""Run the KD thread-scaling benchmark and record its environment.

Construction and batch kNN/radius at 1, 2, 4... threads on Boreas and a 1M-point
volume cloud; every threaded result is validated against threads = 1. With the
nanoflann checkout configured, nanoflann's concurrent build is timed as well.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

SOURCES = ['include/apexcloud/spatial/kdtree.hpp', 'include/apexcloud/parallel/parallel.hpp',
           'tests/test_spatial.cpp', 'benchmarks/kdtree_threads.cpp', 'benchmarks/run_kdtree_threads.py']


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
    harness = work / 'build-release/apexcloud_kdtree_threads'
    for binary in (harness,):
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = [
        ('kdtree_threads_boreas.csv', [harness, '--input', scan, '--queries', '20000', '--repeats', '7']),
        ('kdtree_threads_volume.csv', [harness, '--points', '1000000', '--queries', '20000', '--repeats', '7']),
    ]
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) else p
    environment = {
        'nanoflann_commit': text(['git', '-C', str(work / 'ext/nanoflann'), 'rev-parse', 'HEAD']).strip(),
        'hardware_concurrency_note': 'shared cloud VM with 4 vCPUs; thread scaling depends on host load',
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
    environment['stderr_note'] = 'stderr holds one validation line per dataset'
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'kdtree_threads_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
