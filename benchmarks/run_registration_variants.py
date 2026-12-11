#!/usr/bin/env python3
"""Record the local registration variants and local-map odometry on real sequences.

Uses the hash-pinned 100-frame Boreas sequences from fetch_boreas_sequence.py.
Builds registration_variants_compare.cpp and local_map_odometry.cpp against the
working tree and the small_gicp checkout, writes a manifest per sequence, and
runs per sequence:

- variants_<seq>: point-to-plane ICP (plain, Huber), GICP + Huber against
  small_gicp's Huber GICP, VGICP against small_gicp's VGICP (scan to scan); the
  harness exports its clouds with normals for the Open3D side;
- open3d_<seq>: registration_variants_open3d.py on those clouds (point-to-plane
  plain and Huber; own stop rule and fixed iteration count), 1 thread;
- local_map_<seq>: scan-to-scan VGICP, the local map with and without deskew,
  and small_gicp's scan-to-model VGICP odometry.

Records CSVs, stderr, exit codes, environment and hashes. Point-time origins are
those of run_odometry.py (Velodyne: scan middle; Aeva: scan middle, -0.05 s).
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
    parser.add_argument('--work', type=Path, required=True, help='work dir with datasets/seq and ext/small_gicp')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--python', default='', help='python with open3d (skip the Open3D runs when empty)')
    parser.add_argument('--only', nargs='*', help='job-name prefixes to run (default: all)')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    binaries = {}
    for name in ('registration_variants_compare', 'local_map_odometry'):
        binaries[name] = out / name
        subprocess.run(['c++', *FLAGS, f'-I{root / "include"}', f'-I{work / "ext/small_gicp/include"}', '-I/usr/include/eigen3',
                        str(root / f'benchmarks/{name}.cpp'), '-o', str(binaries[name])], check=True)
    environment = {
        'commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include', 'benchmarks'])),
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0], 'flags': ' '.join(FLAGS),
        'eigen': '3.4.0 (distribution libeigen3-dev)', 'os': platform.platform(), 'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); no affinity; runs sequential within each process, one warmup per run',
        'binary_sha256': {n: sha256(b) for n, b in binaries.items()}, 'runs': {}, 'exit_codes': {},
    }
    if args.python:
        environment['open3d'] = text([args.python, '-c', 'import open3d; print(open3d.__version__)']).strip()
    time_args = {'summer': ['--time-field', 'relative_time'],
                 'aeva': ['--time-field', 'time_offset', '--time-scale', '1e-9', '--time-offset', '-0.05']}
    jobs = []
    for label in ('summer', 'aeva'):
        jobs.append((f'variants_{label}', label))
        if args.python:
            jobs.append((f'open3d_{label}', label))
        jobs.append((f'local_map_{label}', label))
    if args.only:
        jobs = [j for j in jobs if any(j[0].startswith(p) for p in args.only)]
    for name, label in jobs:
        seq = work / 'datasets/seq' / label
        trajectory = json.loads((seq / 'trajectory.json').read_text())
        manifest = out / f'{label}_manifest.txt'
        manifest.write_text(''.join(f"{seq / f['ply']} " + ' '.join(repr(x) for row in f['T_enu_sensor'][:3] for x in row)
                                    + f" {f['timestamp_us']}\n" for f in trajectory['frames']))
        exported = out / f'clouds_{label}'
        if name.startswith('variants_'):
            command = [str(binaries['registration_variants_compare']), '--manifest', str(manifest), '--export', str(exported)]
        elif name.startswith('open3d_'):
            command = [args.python, str(root / 'benchmarks/registration_variants_open3d.py'), '--frames', str(exported), '--threads', '1']
        else:
            command = [str(binaries['local_map_odometry']), '--manifest', str(manifest), *time_args[label]]
        result = subprocess.run(command, capture_output=True, text=True)
        (out / f'{name}.csv').write_text(result.stdout)
        (out / f'{name}.csv.stderr').write_text(result.stderr)
        environment['exit_codes'][name] = result.returncode
        environment['runs'][name] = {'command': [Path(c).name if c.startswith('/') else c for c in command],
                                     'sequence': trajectory['sequence'], 'frames': len(trajectory['frames']),
                                     'trajectory_sha256': sha256(seq / 'trajectory.json'),
                                     'ply_sha256': {f['ply']: f['ply_sha256'] for f in trajectory['frames']}}
        if result.returncode:
            raise RuntimeError(f'{name} failed: {result.stderr}')
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'registration_variants_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
