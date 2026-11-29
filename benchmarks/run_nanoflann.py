#!/usr/bin/env python3
"""Run the ApexCloud/nanoflann exact-search comparison and record its environment.

Commands run sequentially after builds finish; stdout, stderr and exit codes
are kept and any failure aborts the run. Validation runs inside each command
before timing (see benchmarks/nanoflann_compare.cpp).
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

SOURCES = ['include/apexcloud/spatial/kdtree.hpp', 'benchmarks/nanoflann_compare.cpp',
           'benchmarks/run_nanoflann.py', 'benchmarks/report_nanoflann.py']


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(command):
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, required=True,
                        help='directory holding build-release, datasets and ext/nanoflann')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output
    out.mkdir(parents=True, exist_ok=True)
    scan = work / 'datasets/boreas/boreas_first_scan.ply'
    binary = work / 'build-release/apexcloud_nanoflann_compare'
    nanoflann = work / 'ext/nanoflann'
    if not binary.is_file():
        raise FileNotFoundError(binary)
    commands = [
        ('nanoflann_boreas.csv', [binary, '--input', scan, '--queries', '1000',
                                  '--repeats', '7', '--build-repeats', '5']),
        ('nanoflann_boreas_q10000.csv', [binary, '--input', scan, '--queries', '10000',
                                         '--repeats', '7', '--build-repeats', '5']),
        ('nanoflann_synthetic.csv', [binary, '--points', '1000000', '--queries', '1000',
                                     '--repeats', '7', '--build-repeats', '3']),
    ]
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) else p
    environment = {
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0],
        'flags': 'CMake Release -O3 -DNDEBUG -std=gnu++20; no fast-math or architecture flags',
        'eigen': '3.4.0 (distribution libeigen3-dev)',
        'os': platform.platform(),
        'cpu': text(['lscpu']),
        'threads': 1,
        'host': 'shared cloud VM; no affinity; dynamic frequency; commands sequential after builds; '
                'no hardware performance counters collected',
        'nanoflann_version': text(['git', '-C', str(nanoflann), 'describe', '--tags']).strip(),
        'nanoflann_commit': text(['git', '-C', str(nanoflann), 'rev-parse', 'HEAD']).strip(),
        'nanoflann_license': 'BSD-2-Clause; benchmark-only include from caller checkout, not vendored',
        'nanoflann_settings': 'KDTreeSingleIndexAdaptor, L2_Simple_Adaptor<double>, DIM=3, uint32 indices, '
                              'n_thread_build=1, leaf 10 (default) and 16, eps=0, radius sorted=true',
        'apexcloud_revision': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'fixture_provenance': 'lidar_boreas_provenance.json',
        'fixture_sha256': sha256(scan),
        'source_sha256': {s: sha256(root / s) for s in SOURCES},
        'binary_sha256': {rel(binary): sha256(binary)},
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
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    environment['stderr_note'] = 'stderr holds one validation summary line per dataset'
    (out / 'nanoflann_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
