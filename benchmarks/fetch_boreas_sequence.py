#!/usr/bin/env python3
"""Fetch hash-pinned consecutive Boreas frames for odometry evaluation.

Pins (size and SHA-256 of every frame and pose file) are in
boreas_sequence_pins.json next to this script: 100 consecutive frames
(sensor-listing indices 900-999) of the summer Velodyne sequence and of the Aeva
sequence. Outputs per label: <label>/<index>_<timestamp>.ply (all source fields
bit-for-bit) and <label>/trajectory.json with the ground-truth T_enu_sensor of
every frame (pyboreas convention, as in fetch_boreas_pairs.py). Data: Boreas,
CC-BY-4.0; nothing is bundled with ApexCloud.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import urllib.request

BUCKET = 'https://boreas.s3.us-west-2.amazonaws.com/'
REFERENCE_REVISION = '8e100ff82ecd4992511da61b016398dbd230f205'
# (name, PLY type, struct code). Aeva: eight float32 values and a 64-bit flag word
# kept as two uint32 halves (pyboreas DATA_RT_REFERENCE.md, utils.load_lidar).
F = lambda *names: [(n, 'float', 'f') for n in names]
FIELDS = {'lidar': F('x', 'y', 'z', 'intensity', 'ring', 'relative_time'),
          'aeva': F('x', 'y', 'z', 'radial_velocity', 'intensity', 'signal_quality', 'reflectivity', 'time_offset') +
                  [('flags_low', 'uint', 'I'), ('flags_high', 'uint', 'I')]}
def fetch(url, size, sha, cache: Path):
    if cache.exists() and cache.stat().st_size == size:
        data = cache.read_bytes()
    else:
        request = urllib.request.Request(url, headers={'User-Agent': 'ApexCloud-lidar-fixture/1'})
        with urllib.request.urlopen(request, timeout=120) as response:
            data = response.read(size + 1)
    if len(data) != size or hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f'size/SHA256 mismatch for {url}; refusing to use it')
    tmp = cache.with_suffix(cache.suffix + '.tmp')
    tmp.write_bytes(data)
    tmp.replace(cache)
    return data


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def pose(row):
    v = [float(x) for x in row.split(',')]
    r, p, y = v[7], v[8], v[9]
    roll = [[1, 0, 0], [0, math.cos(r), math.sin(r)], [0, -math.sin(r), math.cos(r)]]
    pitch = [[math.cos(p), 0, -math.sin(p)], [0, 1, 0], [math.sin(p), 0, math.cos(p)]]
    yaw = [[math.cos(y), math.sin(y), 0], [-math.sin(y), math.cos(y), 0], [0, 0, 1]]
    c = matmul(matmul(roll, pitch), yaw)
    return [c[0] + [v[1]], c[1] + [v[2]], c[2] + [v[3]], [0.0, 0.0, 0.0, 1.0]]


def inverse(t):
    rt = [[t[j][i] for j in range(3)] for i in range(3)]
    tr = [-sum(rt[i][k] * t[k][3] for k in range(3)) for i in range(3)]
    return [rt[0] + [tr[0]], rt[1] + [tr[1]], rt[2] + [tr[2]], [0.0, 0.0, 0.0, 1.0]]


def write_ply(path: Path, fields, payload: bytes, count: int, comment: str):
    header = ('ply\nformat binary_little_endian 1.0\n' f'comment {comment}\n' f'element vertex {count}\n' +
              ''.join(f'property {kind} {name}\n' for name, kind, _ in fields) + 'end_header\n').encode('ascii')
    tmp = path.with_suffix('.ply.tmp')
    tmp.write_bytes(header + payload)
    tmp.replace(path)
    return hashlib.sha256(header + payload).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    pins = json.loads((Path(__file__).resolve().parent / 'boreas_sequence_pins.json').read_text())
    for label, spec in pins.items():
        seq, sensor = spec['sequence'], spec['sensor']
        out = args.output_dir / label
        out.mkdir(parents=True, exist_ok=True)
        fields = FIELDS[sensor]
        width = 4 * len(fields)
        size, sha = spec['poses']
        text = fetch(f'{BUCKET}{seq}/applanix/{sensor}_poses.csv', size, sha, out / f'{sensor}_poses.csv').decode()
        rows = {line.split(',')[0]: line for line in text.splitlines()[1:] if line}
        frames = []
        for index, (stamp, fsize, fsha) in enumerate(spec['frames']):
            raw = fetch(f'{BUCKET}{seq}/{sensor}/{stamp}.bin', fsize, fsha, out / f'{stamp}.bin')
            if len(raw) % width:
                raise ValueError('incomplete record')
            count = len(raw) // width
            values = struct.unpack('<' + ''.join(c for _, _, c in fields) * count, raw)
            floats = [j for j, (_, kind, _) in enumerate(fields) if kind == 'float']
            if not all(math.isfinite(values[i * len(fields) + j]) for i in range(count) for j in floats):
                raise ValueError(f'nonfinite field in {seq}/{stamp}; no points dropped')
            ply = out / f'{index:03d}_{stamp}.ply'
            digest = write_ply(ply, fields, raw, count, f'Boreas {seq} {stamp} CC-BY-4.0; see trajectory.json')
            frames.append({'timestamp_us': int(stamp), 'points': count, 'ply': ply.name, 'ply_sha256': digest,
                           'T_enu_sensor': pose(rows[stamp])})
            (out / f'{stamp}.bin').unlink()
        (out / 'trajectory.json').write_text(json.dumps({
            'sequence': seq, 'sensor': sensor, 'data_license': 'CC-BY-4.0',
            'attribution': 'Boreas: A Multi-Season Autonomous Driving Dataset, Keenan Burnett et al., ASRL, University of Toronto',
            'pose_convention': f'pyboreas {REFERENCE_REVISION} utils.get_transform: T_enu_sensor',
            'frames': frames}, indent=1) + '\n')
        print(label, len(frames), 'frames')


if __name__ == '__main__':
    main()
