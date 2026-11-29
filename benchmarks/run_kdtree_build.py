#!/usr/bin/env python3
"""Run the KD construction/coincident-leaf/candidate-set/radius_into experiment and record its environment.

Same-binary paired before/after against the frozen 8fa9d84 tree, a rerun of
the nanoflann adapter with the current tree, and allocation counts. Commands
run sequentially after builds finish; a nonzero exit aborts the run.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

BASELINE = '8fa9d848e645d1d4f4bdd7c1e2b44f0cbaa59273'
SOURCES = ['include/apexcloud/spatial/kdtree.hpp', 'tests/test_spatial.cpp',
           'benchmarks/kdtree_build_compare.cpp', 'benchmarks/nanoflann_compare.cpp',
           'benchmarks/report_kdtree_leaf.py', 'benchmarks/report_nanoflann.py',
           'benchmarks/run_kdtree_build.py']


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
    harness = work / 'build-release/apexcloud_kdtree_build_compare'
    nano = work / 'build-release/apexcloud_nanoflann_compare'
    alloc = work / 'build-release/apexcloud_query_allocation_compare'
    for binary in (harness, nano, alloc):
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = [
        ('kdtree_build_synthetic.csv', [harness, '--points', '1000000', '--queries', '1000',
                                         '--repeats', '7', '--build-repeats', '3']),
        ('kdtree_build_boreas.csv', [harness, '--input', scan, '--queries', '1000',
                                      '--repeats', '7', '--build-repeats', '3']),
        ('kdtree_build_batch_boreas.csv', [harness, '--input', scan, '--queries', '10000',
                                            '--repeats', '7', '--build-repeats', '3', '--radius', '0']),
        ('kdtree_build_batch_duplicates.csv', [harness, '--points', '1000000', '--queries', '10000',
                                          '--repeats', '7', '--build-repeats', '3', '--scenario', 'duplicates',
                                          '--radius', '0']),
        ('kdtree_build_allocations_boreas.txt', [alloc, '1', '1000', '3', '17', '--input', scan]),
        ('nanoflann_build_boreas_q10000.csv', [nano, '--input', scan, '--queries', '10000',
                                                '--repeats', '7', '--build-repeats', '5']),
        ('nanoflann_build_synthetic.csv', [nano, '--points', '1000000', '--queries', '1000',
                                            '--repeats', '7', '--build-repeats', '3']),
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
        'leaf_size': 16,
        'nanoflann_version': text(['git', '-C', str(work / 'ext/nanoflann'), 'describe', '--tags']).strip(),
        'nanoflann_commit': text(['git', '-C', str(work / 'ext/nanoflann'), 'rev-parse', 'HEAD']).strip(),
        'fixture_provenance': 'lidar_boreas_provenance.json',
        'fixture_sha256': sha256(scan),
        'source_sha256': {s: sha256(root / s) for s in SOURCES},
        'binary_sha256': {rel(b): sha256(b) for b in (harness, nano, alloc)},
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
    environment['stderr_note'] = 'nanoflann adapter stderr holds one validation summary line per dataset; others empty'
    (out / 'kdtree_build_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
