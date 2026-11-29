#!/usr/bin/env python3
"""Run the plain-kNN paired harness and the GICP comparison; record the environment.

Known-transform fixtures: a synthetic walls-plus-cylinder scene and each pinned
Boreas scan resampled on two voxel grids. Every timed run must recover the
transform within the stated accuracy. Single thread for both libraries, plus
ApexCloud at four threads.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

SOURCES = ['include/apexcloud/registration/gicp.hpp', 'include/apexcloud/spatial/kdtree.hpp',
           'tests/test_registration.cpp', 'benchmarks/small_gicp_gicp_compare.cpp', 'benchmarks/kdtree_plainknn_compare.cpp',
           'benchmarks/run_gicp_v2.py']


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
    harness = work / 'build-pcl/apexcloud_small_gicp_gicp_compare'
    paired = work / 'build-release/apexcloud_kdtree_plainknn_compare'
    for binary in (harness, paired):
        if not binary.is_file():
            raise FileNotFoundError(binary)
    commands = [
        ('plainknn_synthetic.csv', [paired, '--points', '1000000', '--queries', '1000', '--repeats', '7', '--build-repeats', '3']),
        ('plainknn_boreas.csv', [paired, '--input', scan, '--queries', '10000', '--repeats', '7', '--build-repeats', '3', '--radius', '0']),
        ('plainknn_aeva.csv', [paired, '--input', work / 'datasets/boreas/boreas_aeva_scan.ply', '--queries', '10000', '--repeats', '7', '--build-repeats', '3', '--radius', '0']),
        ('gicp_v2_first.csv', [harness, '--input', scan, '--repeats', '7']),
        ('gicp_v2_winter.csv', [harness, '--input', work / 'datasets/boreas/boreas_winter_scan.ply', '--repeats', '7']),
        ('gicp_v2_aeva.csv', [harness, '--input', work / 'datasets/boreas/boreas_aeva_scan.ply', '--repeats', '7']),
    ]
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) else p
    environment = {
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'threads': '1 for both libraries; ApexCloud additionally at 4 (4-vCPU shared VM)',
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
        'binary_sha256': {rel(b): sha256(b) for b in (harness, paired)},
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
    (out / 'gicp_v2_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
