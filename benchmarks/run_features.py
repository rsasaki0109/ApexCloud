#!/usr/bin/env python3
"""Record normals, outlier filters and FPFH against PCL on the six real scans.

Uses the first scan of each pair from fetch_boreas_pairs.py and the CMake target
apexcloud_features_compare (APEXCLOUD_BENCHMARK_PCL=ON build in work/build-pcl).
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path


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
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run(['cmake', '--build', str(work / 'build-pcl'), '--target', 'apexcloud_features_compare'], check=True, capture_output=True)
    binary = work / 'build-pcl/apexcloud_features_compare'
    pairs = json.loads((work / 'datasets/real/pairs.json').read_text())
    environment = {
        'commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include', 'benchmarks'])),
        'pcl': 'distribution libpcl-dev 1.14, OpenMP variants with 4 threads',
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0], 'build': 'CMake Release (-O3 -DNDEBUG), work/build-pcl',
        'os': platform.platform(), 'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); no affinity; one warmup then 5 timed repeats per operation',
        'binary_sha256': sha256(binary), 'fixtures': {}, 'exit_codes': {},
    }
    for label, seq in pairs['sequences'].items():
        scan = work / 'datasets/real' / seq['target_ply']
        environment['fixtures'][label] = {'ply': scan.name, 'sha256': sha256(scan)}
        result = subprocess.run([str(binary), '--input', str(scan), '--label', label, '--repeats', '5'], capture_output=True, text=True)
        (out / f'features_{label}.csv').write_text(result.stdout)
        (out / f'features_{label}.csv.stderr').write_text(result.stderr)
        environment['exit_codes'][label] = result.returncode
        if result.returncode:
            raise RuntimeError(f'{label} failed: {result.stderr}')
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'features_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
