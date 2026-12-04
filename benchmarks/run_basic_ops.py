#!/usr/bin/env python3
"""Record basic operations against Open3D (kNN, radius, voxel, normals) on the six
real Boreas scans and the Stanford dragon, plus the dragon in the PCL feature and
nanoflann comparisons (object-scale lengths: x0.004).

ApexCloud runs basic_ops_apex.cpp, which writes probes and outputs; Open3D runs
basic_ops_open3d.py on the same cloud and probes and checks its outputs against
them. Threads 1 and 4 (Open3D via o3d.utility.set_max_threads). Needs
fetch_boreas_pairs.py and fetch_stanford.py outputs, the PCL build in
work/build-pcl, the nanoflann checkout in work/ext and a Python with open3d.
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
    parser.add_argument('--python', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    basic = out / 'basic_ops_apex'
    nano = out / 'nanoflann_compare'
    subprocess.run(['c++', *FLAGS, f'-I{root / "include"}', '-I/usr/include/eigen3', str(root / 'benchmarks/basic_ops_apex.cpp'),
                    '-o', str(basic)], check=True)
    subprocess.run(['c++', *FLAGS, f'-I{root / "include"}', f'-I{work / "ext/nanoflann/include"}', '-I/usr/include/eigen3',
                    str(root / 'benchmarks/nanoflann_compare.cpp'), '-o', str(nano)], check=True)
    subprocess.run(['cmake', '--build', str(work / 'build-pcl'), '--target', 'apexcloud_features_compare'], check=True, capture_output=True)
    features = work / 'build-pcl/apexcloud_features_compare'
    script = root / 'benchmarks/basic_ops_open3d.py'
    pairs = json.loads((work / 'datasets/real/pairs.json').read_text())
    clouds = [(label, work / 'datasets/real' / seq['target_ply'], 0.5, 0.5, 1.0) for label, seq in pairs['sequences'].items()]
    dragon = work / 'datasets/stanford/out/dragon.ply'
    clouds.append(('dragon', dragon, 0.002, 0.002, 0.004))
    environment = {
        'commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include', 'benchmarks'])),
        'open3d': text([str(args.python), '-c', 'import open3d;print(open3d.__version__)']).strip(),
        'nanoflann_commit': text(['git', '-C', str(work / 'ext/nanoflann'), 'rev-parse', 'HEAD']).strip(),
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0], 'flags': ' '.join(FLAGS),
        'os': platform.platform(), 'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); ApexCloud and Open3D run in separate processes, alternately per cloud and thread count',
        'fixtures': {label: {'ply': path.name, 'sha256': sha256(path)} for label, path, *_ in clouds},
        'binary_sha256': {'basic_ops_apex': sha256(basic), 'nanoflann_compare': sha256(nano), 'features_compare': sha256(features)},
        'exit_codes': {},
    }

    def run(name, command, env=None):
        result = subprocess.run([str(c) for c in command], capture_output=True, text=True, env=env)
        (out / f'{name}.csv').write_text(result.stdout)
        (out / f'{name}.csv.stderr').write_text(result.stderr)
        environment['exit_codes'][name] = result.returncode
        if result.returncode:
            raise RuntimeError(f'{name} failed: {result.stderr}')

    for label, path, radius, voxel, scale in clouds:
        for threads in (1, 4):
            dump = out / 'dumps' / f'{label}_{threads}t'
            run(f'basic_{label}_apexcloud_{threads}t', [basic, '--input', path, '--label', label, '--dump-dir', dump, '--threads', threads,
                                                       '--radius', radius, '--voxel', voxel, '--probe-scale', scale])
            run(f'basic_{label}_open3d_{threads}t', [args.python, '-I', script, '--input', path, '--label', label, '--dump-dir', dump,
                                                    '--threads', threads, '--radius', radius, '--voxel', voxel],
                {**os.environ, 'OMP_NUM_THREADS': str(threads)})
    run('features_dragon', [features, '--input', dragon, '--label', 'dragon', '--repeats', '5', '--scale', '0.004'])
    run('nanoflann_dragon', [nano, '--input', dragon, '--queries', '10000', '--repeats', '5', '--radius', '0.002'])
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'basic_ops_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
