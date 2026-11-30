#!/usr/bin/env python3
"""Fetch hash-pinned consecutive Boreas scans with ground-truth poses.

Uses Python's standard library; no data is bundled with ApexCloud (CC-BY-4.0).
For each sequence two consecutive frames (indices 990 and 991 of the sensor
directory listing; ten frames 990-999 for `summer`) and the sequence's applanix
pose file are downloaded and verified by size and SHA-256.

Outputs in --output-dir:
- <label>_<timestamp>.ply: the scan, all source fields bit-for-bit (float32).
- pairs.json: per label, T_enu_sensor for each frame and the ground-truth
  relative transform T_target_source mapping the second frame (source) into the
  first (target): inv(T_enu_target) @ T_enu_source.
- summer_map.ply: the ten summer frames transformed into the first frame with
  their ground-truth poses and concatenated (float32 x, y, z), a real cloud of
  about two million points.

Pose convention follows pyboreas (revision 8e100ff8, utils.get_transform): a row
t,x,y,z,vx,vy,vz,r,p,y,... gives T_enu_sensor = [[C, (x,y,z)], [0, 1]] with
C = roll(r) @ pitch(p) @ yaw(y), where roll/pitch/yaw are the transposed
elementary rotations. Points are in the sensor frame and are not motion
compensated, so registration against these poses has the intra-scan motion
(about 0.1 s of driving) as an accuracy floor.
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
SEQUENCES = {
    'autumn': {'sequence': 'boreas-2020-11-26-13-58', 'sensor': 'lidar',
        'poses': (2597071, 'c1bfd60f5400e613aac248a146b492535dcf9adb2ea036356a098aa69ac1887f'),
        'frames': [
            ('1606417200170288', 5156688, 'b6fbb0ed21d4f56932f6465519ad03ac7bf8c14509b77c061bf3ff6d200b848f'),
            ('1606417200274170', 5144040, 'e1d7d5fddd5f08554241779b30c12107403f7bd0d7266d2ac2a3cc8f7f2eeaef'),
        ]},
    'winter': {'sequence': 'boreas-2021-01-26-11-22', 'sensor': 'lidar',
        'poses': (3560588, '516b9e86d050e5ee09b4c048271f2372efeaaede4e176b78e3fa0ea631c490ef'),
        'frames': [
            ('1611678241231445', 5413464, '1a88196df746c9bc11d7b43f6b59110f46a7d0ac494f13b2f113d7c22ef491f0'),
            ('1611678241335083', 5428368, '84975f8a38a00919500bf77a03d51b54fdf7d89a771bd7b0761be807807fb49c'),
        ]},
    'summer': {'sequence': 'boreas-2021-07-27-14-43', 'sensor': 'lidar',
        'poses': (2518617, '40f806b0f2d8faf2941bc92ce07c34eb46c93d9eaaeb798ee03f3c7007645269'),
        'frames': [
            ('1627411578757571', 4767096, 'db8c1ed43825e00a668e5d1550d51a43f92acb512db36fbdfb95fb97397f88d0'),
            ('1627411578861240', 4642728, 'fb875a8b69148490a68502e9e3994127fe17273deb1a25b076226afa1c777c07'),
            ('1627411578964908', 4701168, '014c5f3c5a9a5e9af31db61d9f6ae6cd7d5415a039757dd691caf12f33385a7d'),
            ('1627411579068545', 4768272, '88c459dec60d19feba8816bdad83ab35ddd5c621def542d679f9d78f0369ce39'),
            ('1627411579172214', 4770192, 'b2758157d342cb1cf34993c43d0f21e06d2faf83d7ae376baebb88544278f9aa'),
            ('1627411579275790', 4729128, 'a00454e0b4f47d42fa5f50f0debdfbfad83fe8af9988d0bb38932da0a507d909'),
            ('1627411579379519', 4735704, 'ccc21900ea322f82955e5240d7337fc6e8e4361c98554b8934aa3993faef3d9d'),
            ('1627411579483249', 4710528, '0b8b4555483406c92483e9a0f829265cac62d51eb35fdb946e557dfc173673af'),
            ('1627411579586947', 4715928, '9f9e3bc9f888e09b148f56af630b937e7148379e84ce2d96734cad8d2a211873'),
            ('1627411579690676', 4749048, '65d6115ffe8280aa4f51b05a9c45472d02c10517587890ba4f624aff721d78d0'),
        ]},
    'night': {'sequence': 'boreas-2021-09-14-20-00', 'sensor': 'lidar',
        'poses': (2445605, '128ac99d099f3920f542216ef4659903d2949f1318ecc72ca5681dd146424d91'),
        'frames': [
            ('1631664172822685', 4799832, '9d784766d6ffc4dcd5f4961738e8374ec5fd7170bed83b5863f5a82964347e3c'),
            ('1631664172926499', 4871592, '45dfd336033decd7d2ac8c750b10e867f11bf33387e5f14128580d48436885d2'),
        ]},
    'spring': {'sequence': 'boreas-2021-04-29-15-55', 'sensor': 'lidar',
        'poses': (2694013, '8497040f262eae17e4f8557e5e956adaa4193f17259be542d88e2b3c7885feaf'),
        'frames': [
            ('1619726217522217', 4867320, '69001a8f4532b9ad57d8edef0b5e68064b04079eb6dbb5cc2e64e10a99318711'),
            ('1619726217625855', 4853856, '8e7307a61592148954ffba86973ee0700fecc810e9aaf2b47849092abf9f5e4c'),
        ]},
    'aeva': {'sequence': 'boreas-2024-12-03-10-24', 'sensor': 'aeva',
        'poses': (2549922, '65fb6ad537dfd0c05f3256c9211454b994873e3450eacf8a3ccce79e7a6a00f0'),
        'frames': [
            ('1733239599200138', 3518720, '6637e0ec3af09142cefdf682e4bb7c7e17b0f0a2ff8fb1d753c13845d71ae2b7'),
            ('1733239599300149', 3520040, '05c9fb74c66f9023a3a7a791af5fb970809923905f2dc4b67ff21a461eb241cd'),
        ]},
}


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
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    pairs = {'data_license': 'CC-BY-4.0',
             'attribution': 'Boreas: A Multi-Season Autonomous Driving Dataset, Keenan Burnett et al., ASRL, University of Toronto',
             'license_url': f'https://github.com/utiasASRL/pyboreas/blob/{REFERENCE_REVISION}/DATA_LICENSE.md',
             'pose_convention': f'pyboreas {REFERENCE_REVISION} utils.get_transform: T_enu_sensor',
             'immutability': 'S3 URLs have no version ID; SHA256 pins exact bytes and changed data is rejected',
             'sequences': {}}
    for label, spec in SEQUENCES.items():
        seq, sensor = spec['sequence'], spec['sensor']
        fields = FIELDS[sensor]
        width = 4 * len(fields)
        size, sha = spec['poses']
        poses_text = fetch(f'{BUCKET}{seq}/applanix/{sensor}_poses.csv', size, sha, out / f'{seq}_{sensor}_poses.csv').decode()
        rows = {line.split(',')[0]: line for line in poses_text.splitlines()[1:] if line}
        entry = {'sequence': seq, 'sensor': sensor, 'frames': []}
        clouds = []
        for stamp, fsize, fsha in spec['frames']:
            raw = fetch(f'{BUCKET}{seq}/{sensor}/{stamp}.bin', fsize, fsha, out / f'{seq}_{stamp}.bin')
            if len(raw) % width:
                raise ValueError('incomplete record')
            count = len(raw) // width
            values = struct.unpack('<' + ''.join(c for _, _, c in fields) * count, raw)
            if not all(math.isfinite(values[i * len(fields) + j]) for i in range(count)
                       for j, (_, kind, _) in enumerate(fields) if kind == 'float'):
                raise ValueError(f'nonfinite field in {seq}/{stamp}; no points dropped')
            count = len(raw) // width
            ply = out / f'{label}_{stamp}.ply'
            digest = write_ply(ply, fields, raw, count, f'Boreas {seq} {stamp} CC-BY-4.0; see pairs.json')
            entry['frames'].append({'timestamp_us': int(stamp), 'points': count, 'ply': ply.name, 'ply_sha256': digest,
                                    'source_sha256': fsha, 'T_enu_sensor': pose(rows[stamp])})
            clouds.append((values, count, len(fields)))
        target, source = entry['frames'][0]['T_enu_sensor'], entry['frames'][1]['T_enu_sensor']
        entry['T_target_source'] = matmul(inverse(target), source)
        entry['target_ply'], entry['source_ply'] = entry['frames'][0]['ply'], entry['frames'][1]['ply']
        pairs['sequences'][label] = entry
        if label == 'summer':
            base = inverse(entry['frames'][0]['T_enu_sensor'])
            xyz = bytearray()
            total = 0
            for frame, (values, count, nf) in zip(entry['frames'], clouds):
                t = matmul(base, frame['T_enu_sensor'])
                for i in range(count):
                    x, y, z = values[i * nf], values[i * nf + 1], values[i * nf + 2]
                    xyz += struct.pack('<3f', *(t[r][0] * x + t[r][1] * y + t[r][2] * z + t[r][3] for r in range(3)))
                total += count
            digest = write_ply(out / 'summer_map.ply', F('x', 'y', 'z'), bytes(xyz), total,
                               f'Boreas {seq} ten frames in the first frame via ground-truth poses; CC-BY-4.0')
            pairs['summer_map'] = {'ply': 'summer_map.ply', 'points': total, 'ply_sha256': digest,
                                   'frames': [f['timestamp_us'] for f in entry['frames']]}
    (out / 'pairs.json').write_text(json.dumps(pairs, indent=1) + '\n')
    print(json.dumps({k: [f['points'] for f in v['frames']] for k, v in pairs['sequences'].items()}))


if __name__ == '__main__':
    main()
