#!/usr/bin/env python3
"""Run the optional small_gicp comparison after compiling its external adapter."""
import argparse
import csv
import datetime
import json
import hashlib
import os
import pathlib
import platform
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('--binary', required=True)
parser.add_argument('--upstream', required=True)
parser.add_argument('--sizes', nargs='+', type=int, default=[1000, 10000, 100000, 1000000])
parser.add_argument('--distributions', nargs='+', default=['uniform', 'clustered', 'skewed', 'sparse'])
parser.add_argument('--repeats', type=int, default=5)
parser.add_argument('--queries', type=int, default=1000)
args = parser.parse_args()
root = pathlib.Path(__file__).resolve().parents[1]
output = root / 'docs' / 'benchmarks'
output.mkdir(parents=True, exist_ok=True)
upstream = pathlib.Path(args.upstream).resolve()
binary = pathlib.Path(args.binary).resolve()
def command(argv):
    result = subprocess.run(argv, capture_output=True, text=True, check=True)
    return result.stdout.strip()
metadata = {
    'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
    'status': 'running',
    'upstream': 'https://github.com/koide3/small_gicp',
    'upstream_commit': command(['git', '-C', str(upstream), 'rev-parse', 'HEAD']),
    'upstream_license': 'MIT; ann/kdtree.hpp additionally retains nanoflann BSD attribution',
    'upstream_license_text': (upstream / 'LICENSE').read_text(),
    'platform': platform.platform(), 'machine': platform.machine(),
    'logical_cpus': os.cpu_count(),
    'compiler': command(['g++', '--version']),
    'compiler_flags': '-std=c++20 -O3 -DNDEBUG; Eigen /usr/include/eigen3; no OpenMP/TBB',
    'eigen_macros': command(['bash', '-c', "g++ -dM -E -x c++ -I/usr/include/eigen3 -include Eigen/Core /dev/null | rg '^#define EIGEN_(WORLD|MAJOR|MINOR)_VERSION'"]),
    'args': vars(args), 'threads': 1, 'warmups_per_kernel': 1,
    'cache_policy': 'warm process/cache; no eviction or CPU pinning',
    'contention': 'shared host; other benchmark/build tasks may contend; no isolation or universal speed claims',
    'allocation_and_rss': 'not instrumented in this adapter',
    'input': 'identical XYZ double Eigen 3xN matrix for both through custom small_gicp traits; no unused covariance/color buffers',
    'validation': 'all timed kNN queries compared exhaustively with independent full input scan; all voxel cells and centroids against independent input accumulator; normal directions compared for all points with 1-abs(dot)<=1e-7',
    'timing_scope': 'input generation/validation excluded; build includes owned XYZ snapshot and one nearest probe; query excludes build; voxel includes output allocation; normal end-to-end includes input snapshot/tree and normals output',
    'covariance_comparison': 'excluded: small_gicp regularizes local eigenvalues to (0.001,1,1), unlike raw ApexCloud covariance',
    'registration_comparison': 'excluded: small_gicp nonlinear ICP solver and ApexCloud SVD update/convergence metrics are not matched in this adapter',
}
if pathlib.Path('/proc/cpuinfo').exists():
    metadata['cpuinfo'] = pathlib.Path('/proc/cpuinfo').read_text()
metadata['binary_sha256']=hashlib.sha256(pathlib.Path(args.binary).read_bytes()).hexdigest()
metadata['public_header_sha256']={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((root/'include').rglob('*.hpp'))}
metadata_path = output / 'small_gicp_environment.json'
metadata_path.write_text(json.dumps(metadata, indent=2) + '\n')
rows = []
try:
    for n in args.sizes:
        for distribution in args.distributions:
            argv = [str(binary), str(n), distribution, str(args.repeats), str(args.queries)]
            print('Running', *argv, flush=True)
            result = subprocess.run(argv, capture_output=True, text=True, check=True)
            current = list(csv.DictReader(result.stdout.splitlines()))
            if not current:
                raise RuntimeError('adapter produced no measurements')
            rows.extend(current)
            # Preserve completed results even if a later independent case fails.
            with (output / 'small_gicp.csv').open('w', newline='') as handle:
                writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
    metadata['status'] = 'complete'
except Exception as error:
    metadata['status'] = 'failed'
    metadata['error'] = str(error)
    raise
finally:
    metadata['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
    metadata['rows_written'] = len(rows)
    metadata_path.write_text(json.dumps(metadata, indent=2) + '\n')
print('Saved', output / 'small_gicp.csv')
