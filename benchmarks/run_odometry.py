#!/usr/bin/env python3
"""Record scan-to-scan odometry on 100-frame real Boreas sequences.

Uses frames from fetch_boreas_sequence.py. Builds odometry_compare.cpp against
the working tree and the small_gicp checkout, writes a manifest per sequence from
its trajectory.json, runs ApexCloud GICP (1 and 4 threads) and small_gicp GICP
(1 thread) over every consecutive pair, and records CSVs, stderr, exit codes,
environment and hashes.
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
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    binary = out / 'odometry_compare'
    subprocess.run(['c++', *FLAGS, f'-I{root / "include"}', f'-I{work / "ext/small_gicp/include"}', '-I/usr/include/eigen3',
                    str(root / 'benchmarks/odometry_compare.cpp'), '-o', str(binary)], check=True)
    environment = {
        'commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include', 'benchmarks'])),
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0], 'flags': ' '.join(FLAGS),
        'eigen': '3.4.0 (distribution libeigen3-dev)', 'os': platform.platform(), 'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); no affinity; libraries run sequentially in one process after one warmup pair',
        'binary_sha256': sha256(binary), 'runs': {}, 'exit_codes': {},
    }
    for label in ('summer', 'aeva'):
        seq = work / 'datasets/seq' / label
        trajectory = json.loads((seq / 'trajectory.json').read_text())
        manifest = out / f'{label}_manifest.txt'
        manifest.write_text(''.join(f"{seq / f['ply']} " + ' '.join(repr(x) for row in f['T_enu_sensor'][:3] for x in row) + '\n'
                                    for f in trajectory['frames']))
        command = [str(binary), '--manifest', str(manifest)]
        result = subprocess.run(command, capture_output=True, text=True)
        (out / f'odometry_{label}.csv').write_text(result.stdout)
        (out / f'odometry_{label}.csv.stderr').write_text(result.stderr)
        environment['exit_codes'][label] = result.returncode
        environment['runs'][label] = {'sequence': trajectory['sequence'], 'frames': len(trajectory['frames']),
                                      'trajectory_sha256': sha256(seq / 'trajectory.json'),
                                      'ply_sha256': {f['ply']: f['ply_sha256'] for f in trajectory['frames']}}
        if result.returncode:
            raise RuntimeError(f'{label} failed: {result.stderr}')
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'odometry_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
