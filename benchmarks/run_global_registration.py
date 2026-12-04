#!/usr/bin/env python3
"""Record initialisation-free registration (FPFH + RANSAC + GICP) on real scan
pairs 5-20 frames apart: ApexCloud (global_registration_compare.cpp) and Open3D
(global_registration_open3d.py, benchmark-only) on the same voxel clouds and
pairs, with 1 and 4 threads (Open3D via OMP_NUM_THREADS).

Needs frames from fetch_boreas_sequence.py and a Python with open3d (--python).
"""
import argparse
import datetime
import hashlib
import json
import os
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
    parser.add_argument('--work', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--python', type=Path, required=True, help='Python interpreter with open3d installed')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    binary = out / 'global_registration_compare'
    subprocess.run(['c++', *FLAGS, f'-I{root / "include"}', '-I/usr/include/eigen3',
                    str(root / 'benchmarks/global_registration_compare.cpp'), '-o', str(binary)], check=True)
    script = root / 'benchmarks/global_registration_open3d.py'
    environment = {
        'commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include', 'benchmarks'])),
        'open3d': text([str(args.python), '-c', 'import open3d;print(open3d.__version__)']).strip(),
        'python': text([str(args.python), '--version']).strip(),
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0], 'flags': ' '.join(FLAGS),
        'os': platform.platform(), 'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); libraries run sequentially; no warmup pair (first pair includes cold caches for both)',
        'binary_sha256': sha256(binary), 'script_sha256': sha256(script), 'runs': [], 'exit_codes': {},
    }
    for label in ('summer', 'aeva'):
        seq = work / 'datasets/seq' / label
        trajectory = json.loads((seq / 'trajectory.json').read_text())
        manifest = out / f'{label}_manifest.txt'
        manifest.write_text(''.join(f"{seq / f['ply']} " + ' '.join(repr(x) for row in f['T_enu_sensor'][:3] for x in row) + '\n'
                                    for f in trajectory['frames']))
        clouds = out / 'clouds'
        for threads in (1, 4):
            for library, command, env in (
                ('apexcloud', [str(binary), '--manifest', str(manifest), '--label', label, '--cloud-dir', str(clouds), '--threads', str(threads)], None),
                ('open3d', [str(args.python), '-I', str(script), '--manifest', str(manifest), '--label', label, '--cloud-dir', str(clouds),
                            '--threads', str(threads)], {**os.environ, 'OMP_NUM_THREADS': str(threads)})):
                name = f'global_{label}_{library}_{threads}t'
                result = subprocess.run(command, capture_output=True, text=True, env=env)
                (out / f'{name}.csv').write_text(result.stdout)
                (out / f'{name}.csv.stderr').write_text(result.stderr)
                environment['exit_codes'][name] = result.returncode
                environment['runs'].append(name)
                if result.returncode:
                    raise RuntimeError(f'{name} failed: {result.stderr}')
    environment['cloud_sha256'] = {p.name: sha256(p) for p in sorted((out / 'clouds').glob('*.ply'))}
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'global_registration_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
