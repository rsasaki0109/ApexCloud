#!/usr/bin/env python3
"""Real-data-only evaluation on hash-pinned Boreas scans (fetch_boreas_pairs.py).

No synthetic inputs. For each sequence (autumn, winter, summer, night, spring
Velodyne; Aeva FMCW, read with its documented 40-byte record):
- GICP: two consecutive real scans registered against the ground-truth relative
  pose, ApexCloud (1 and 4 threads) and small_gicp (1 thread) in one process;
  both poses must be within the stated limits and are compared with each other.
- Search: nanoflann comparison on the first scan (exhaustive oracle; ApexCloud
  median and midpoint split rules), radius 0.5 m, 10,000 probes.
- PCL / small_gicp voxel and k10 adapters on the first scan (lidar_compare).
A real ~2-million-point cloud (ten summer scans stitched with ground-truth poses)
measures threaded construction and batch queries against nanoflann's concurrent
build. Every harness validates its own output before timing.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

FLAGS = ['-O3', '-DNDEBUG', '-std=c++20', '-pthread']


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(command):
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, required=True, help='work dir with datasets/real, ext/ and build-pcl/')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    bins = out / 'bin'
    bins.mkdir(exist_ok=True)
    data = work / 'datasets/real'
    pairs = json.loads((data / 'pairs.json').read_text())
    eigen = '/usr/include/eigen3'
    nano, small = work / 'ext/nanoflann/include', work / 'ext/small_gicp/include'
    build = {
        'gicp': ('benchmarks/small_gicp_gicp_compare.cpp', [f'-I{small}']),
        'nanoflann': ('benchmarks/nanoflann_compare.cpp', [f'-I{nano}']),
        'threads': ('benchmarks/kdtree_threads.cpp', ['-DAPEXCLOUD_THREADS_NANOFLANN', f'-I{nano}']),
    }
    binaries = {}
    for name, (source, extra) in build.items():
        binaries[name] = bins / name
        subprocess.run(['c++', *FLAGS, f'-I{root / "include"}', *extra, f'-I{eigen}', str(root / source),
                        '-o', str(binaries[name])], check=True)
    subprocess.run(['cmake', '--build', str(work / 'build-pcl'), '--target', 'apexcloud_lidar_compare'], check=True,
                   capture_output=True)
    binaries['lidar'] = work / 'build-pcl/apexcloud_lidar_compare'
    jobs = []
    for label, seq in pairs['sequences'].items():
        truth = ' '.join(repr(x) for row in seq['T_target_source'][:3] for x in row)
        target, source = data / seq['target_ply'], data / seq['source_ply']
        jobs.append((f'gicp_{label}.csv', [binaries['gicp'], '--pair', target, source, '--truth', truth,
                                           '--label', label, '--repeats', '5']))
        jobs.append((f'nanoflann_{label}.csv', [binaries['nanoflann'], '--input', target, '--queries', '10000',
                                                '--repeats', '5', '--radius', '0.5']))
        jobs.append((f'lidar_{label}.csv', [binaries['lidar'], target, '7', '256']))
    jobs.append(('threads_summer_map.csv', [binaries['threads'], '--input', data / 'summer_map.ply',
                                            '--queries', '20000', '--repeats', '5']))
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) and p.is_relative_to(work.parent) else str(p)
    environment = {
        'commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include', 'benchmarks'])),
        'nanoflann_commit': text(['git', '-C', str(work / 'ext/nanoflann'), 'rev-parse', 'HEAD']).strip(),
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'pcl': 'distribution libpcl-dev 1.14 via build-pcl (CMake Release)',
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0],
        'flags': ' '.join(FLAGS) + ' for the c++-built harnesses; no fast-math or architecture flags',
        'eigen': '3.4.0 (distribution libeigen3-dev)',
        'os': platform.platform(),
        'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); no affinity; dynamic frequency; jobs sequential; '
                'competitors run in the same process with alternating order and their own warmups',
        'fixtures': {p.name: sha256(p) for p in sorted(data.glob('*.ply'))},
        'pairs_json_sha256': sha256(data / 'pairs.json'),
        'binary_sha256': {k: sha256(v) for k, v in binaries.items()},
        'jobs': [[name, [rel(a) for a in argv]] for name, argv in jobs],
        'exit_codes': {},
    }
    for name, argv in jobs:
        result = subprocess.run([str(a) for a in argv], capture_output=True, text=True)
        (out / name).write_text(result.stdout)
        (out / f'{name}.stderr').write_text(result.stderr)
        environment['exit_codes'][name] = result.returncode
        if result.returncode:
            raise RuntimeError(f'{name} failed: {result.stderr}')
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'real_data_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
