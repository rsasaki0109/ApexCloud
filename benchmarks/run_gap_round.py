#!/usr/bin/env python3
"""Before/after evidence for KD-tree, GICP and nanoflann follow-ups.

Builds each harness twice from the same source file with the same compiler
command: once against the baseline headers (a git worktree of --baseline) and
once against the working tree. Baseline and candidate binaries then run in
alternating order, each round in a fresh process. Every harness validates its
own output before timing (thread-count equivalence, nanoflann/oracle
equivalence, GICP known-transform accuracy). Competitors stay benchmark-only:
nanoflann and small_gicp come from caller-supplied checkouts.
"""
import argparse
import datetime
import hashlib
import json
import platform
import subprocess
from pathlib import Path

HARNESSES = {
    'threads': ('benchmarks/kdtree_threads.cpp', ['-DAPEXCLOUD_THREADS_NANOFLANN'], 'nanoflann'),
    'nanoflann': ('benchmarks/nanoflann_compare.cpp', [], 'nanoflann'),
    'gicp': ('benchmarks/small_gicp_gicp_compare.cpp', [], 'small_gicp'),
}
FLAGS = ['-O3', '-DNDEBUG', '-std=c++20', '-pthread']


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(command):
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, required=True, help='work dir with datasets/ and ext/')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--baseline', default='a8abdf6')
    parser.add_argument('--rounds', type=int, default=2)
    parser.add_argument('--only', nargs='*', help='job-name prefixes to run (default: all)')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    work, out = args.work.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    bins = out / 'bin'
    bins.mkdir(exist_ok=True)
    tree = work / f'baseline-{args.baseline}'
    if not tree.exists():
        subprocess.run(['git', '-C', str(root), 'worktree', 'add', '--detach', str(tree), args.baseline], check=True)
    eigen = '/usr/include/eigen3'
    ext = {'nanoflann': work / 'ext/nanoflann/include', 'small_gicp': work / 'ext/small_gicp/include'}
    binaries = {}
    for name, (source, defines, dep) in HARNESSES.items():
        for version, include in (('baseline', tree / 'include'), ('candidate', root / 'include')):
            binary = bins / f'{name}_{version}'
            subprocess.run(['c++', *FLAGS, *defines, f'-I{include}', f'-I{ext[dep]}', f'-I{eigen}',
                            str(root / source), '-o', str(binary)], check=True)
            binaries[(name, version)] = binary
    boreas = work / 'datasets/boreas'
    scans = {s: boreas / f'boreas_{s}_scan.ply' for s in ('first', 'winter', 'aeva')}
    jobs = [
        ('threads_volume', 'threads', ['--points', '1000000', '--queries', '20000', '--repeats', '5']),
        ('threads_boreas', 'threads', ['--input', scans['first'], '--queries', '20000', '--repeats', '5']),
        ('gicp_first', 'gicp', ['--input', scans['first'], '--repeats', '5']),
        ('gicp_winter', 'gicp', ['--input', scans['winter'], '--repeats', '5']),
        ('gicp_aeva', 'gicp', ['--input', scans['aeva'], '--repeats', '5']),
        ('nanoflann_aeva', 'nanoflann', ['--input', scans['aeva'], '--queries', '10000', '--repeats', '5', '--radius', '0.5']),
        ('nanoflann_first', 'nanoflann', ['--input', scans['first'], '--queries', '10000', '--repeats', '5', '--radius', '0.5']),
        ('nanoflann_winter', 'nanoflann', ['--input', scans['winter'], '--queries', '10000', '--repeats', '5', '--radius', '0.5']),
        ('nanoflann_synthetic', 'nanoflann', ['--scenario', 'all', '--queries', '1000', '--repeats', '5', '--radius', '1.0']),
    ]
    real = work / 'datasets/real'
    if (real / 'pairs.json').exists():
        # Real Boreas scans from fetch_boreas_pairs.py (first scan of each pair).
        for label, seq in json.loads((real / 'pairs.json').read_text())['sequences'].items():
            jobs.append((f'real_nanoflann_{label}', 'nanoflann', ['--input', real / seq['target_ply'], '--queries', '10000',
                                                                 '--repeats', '5', '--radius', '0.5']))
    stanford = work / 'datasets/stanford/out/dragon.ply'
    if stanford.exists():
        # Object-scale real scan (fetch_stanford.py): probes on/near the surface
        # (scale 0.004, about 0.2 mm), 4.9 mm, 14.8 mm and 49 mm off it.
        for scale in ('0.004', '0.1', '0.3', '1'):
            jobs.append((f'dragon_nanoflann_p{scale}', 'nanoflann', ['--input', stanford, '--queries', '10000', '--repeats', '5',
                                                                    '--radius', '0.002', '--probe-scale', scale]))
    if args.only:
        jobs = [j for j in jobs if any(j[0].startswith(p) for p in args.only)]
    rel = lambda p: str(p.relative_to(work.parent)) if isinstance(p, Path) and p.is_relative_to(work.parent) else str(p)
    environment = {
        'baseline_commit': text(['git', '-C', str(root), 'rev-parse', args.baseline]).strip(),
        'candidate_commit': text(['git', '-C', str(root), 'rev-parse', 'HEAD']).strip(),
        'candidate_worktree_dirty': bool(text(['git', '-C', str(root), 'status', '--porcelain', '--', 'include'])),
        'nanoflann_commit': text(['git', '-C', str(work / 'ext/nanoflann'), 'rev-parse', 'HEAD']).strip(),
        'small_gicp_commit': text(['git', '-C', str(work / 'ext/small_gicp'), 'rev-parse', 'HEAD']).strip(),
        'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
        'compiler': text(['c++', '--version']).splitlines()[0],
        'flags': ' '.join(FLAGS) + '; no fast-math or architecture flags; same command for both versions',
        'eigen': '3.4.0 (distribution libeigen3-dev)',
        'os': platform.platform(),
        'cpu': text(['lscpu']),
        'host': 'shared cloud VM (4 vCPUs); no affinity; dynamic frequency; jobs sequential; '
                'baseline/candidate alternate within each round; each harness has its own warmup',
        'rounds': args.rounds,
        'fixture_sha256': {**{s: sha256(p) for s, p in scans.items()}, **({'dragon': sha256(stanford)} if stanford.exists() else {})},
        'binary_sha256': {f'{n}_{v}': sha256(b) for (n, v), b in binaries.items()},
        'jobs': [[name, harness, [rel(a) if isinstance(a, Path) else a for a in argv]] for name, harness, argv in jobs],
        'exit_codes': {},
    }
    for r in range(args.rounds):
        for name, harness, argv in jobs:
            order = ('baseline', 'candidate') if r % 2 == 0 else ('candidate', 'baseline')
            for version in order:
                tag = f'{name}_{version}_r{r}'
                result = subprocess.run([str(binaries[(harness, version)]), *map(str, argv)], capture_output=True, text=True)
                (out / f'{tag}.csv').write_text(result.stdout)
                (out / f'{tag}.csv.stderr').write_text(result.stderr)
                environment['exit_codes'][tag] = result.returncode
                if result.returncode:
                    raise RuntimeError(f'{tag} failed: {result.stderr}')
    environment['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    environment['status'] = 'complete'
    (out / 'gap_round_environment.json').write_text(json.dumps(environment, indent=2) + '\n')


if __name__ == '__main__':
    main()
