#!/usr/bin/env python3
"""Fetch hash-pinned Stanford 3D Scanning Repository data (not LiDAR, not Boreas).

Data: Stanford Computer Graphics Laboratory, 3D Scanning Repository
(https://graphics.stanford.edu/data/3Dscanrep/). The repository asks users to
acknowledge the source; nothing is bundled with ApexCloud.

- bunny.tar.gz: ten real range scans from a Cyberware 3030MS optical
  triangulation scanner with bun.conf, the per-scan rigid transforms that bring
  every scan into one coordinate system (used here as registration ground truth).
- dragon_recon.tar.gz: the dragon reconstruction (437,645 vertices).

Archives are verified by size and SHA-256 before extraction (tarfile 'data'
filter). Only PLY vertices are kept: each output is a binary little-endian PLY
with float x, y, z (the sources store float vertices in ASCII). Outputs in
--output-dir: bunny_<scan>.ply, dragon.ply and stanford.json (poses as given in
bun.conf: translation t and quaternion q in x y z w order, plus the 4x4
matrix mapping scan points into the common frame).

bun.conf does not state its convention. It was determined from the data: with
R = R(q), p -> R^T p + t aligns bun045, bun090 and bun315 to bun000 at a 25th-
percentile nearest-neighbour distance of 0.24-0.40 mm (median 0.33-2.45 mm,
partial overlap), while R p + t, R^T (p - t), R (p - t), R (p + t) and a
w-first quaternion leave at least 9.7 mm (identity: 6.1-11.1 mm).
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import tarfile
import urllib.request

BASE = 'https://graphics.stanford.edu/pub/3Dscanrep/'
ARCHIVES = {
    'bunny.tar.gz': (4894286, 'a5720bd96d158df403d153381b8411a727a1d73cff2f33dc9b212d6f75455b84'),
    'dragon/dragon_recon.tar.gz': (11197764, '74ac1d90989c9b1732edee82d57e9ce71452144cf4355f108d8c9c616d28d02f'),
}


def fetch(name, size, sha, cache: Path):
    path = cache / name.rsplit('/', 1)[-1]
    if not (path.exists() and path.stat().st_size == size):
        request = urllib.request.Request(BASE + name, headers={'User-Agent': 'ApexCloud-fixture/1'})
        with urllib.request.urlopen(request, timeout=120) as response:
            data = response.read(size + 1)
        path.write_bytes(data)
    data = path.read_bytes()
    if len(data) != size or hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f'size/SHA256 mismatch for {name}; refusing to extract')
    return path


def ascii_vertices(text: str):
    lines = text.splitlines()
    end = lines.index('end_header')
    count = next(int(l.split()[2]) for l in lines[:end] if l.startswith('element vertex'))
    props = []
    in_vertex = False
    for l in lines[:end]:
        if l.startswith('element'):
            in_vertex = l.startswith('element vertex')
        elif in_vertex and l.startswith('property'):
            props.append(l.split()[-1])
    if props[:3] != ['x', 'y', 'z'] or not lines[1].startswith('format ascii'):
        raise ValueError('expected an ASCII PLY with x, y, z first')
    out = []
    for l in lines[end + 1:end + 1 + count]:
        x, y, z = (float(v) for v in l.split()[:3])
        if not all(math.isfinite(v) for v in (x, y, z)):
            raise ValueError('nonfinite vertex')
        out.append((x, y, z))
    if len(out) != count:
        raise ValueError('truncated vertex list')
    return out


def write_xyz(path: Path, points, comment):
    header = (f'ply\nformat binary_little_endian 1.0\ncomment {comment}\nelement vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\nend_header\n').encode('ascii')
    payload = b''.join(struct.pack('<3f', *p) for p in points)
    path.write_bytes(header + payload)
    return hashlib.sha256(header + payload).hexdigest()


def scan_to_common(t, q):
    """[R(q)^T | t]: maps scan points into the common frame (see module doc)."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    r = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    rt = [[r[j][i] for j in range(3)] for i in range(3)]
    return [rt[0] + [t[0]], rt[1] + [t[1]], rt[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir
    cache = out / 'archives'
    cache.mkdir(parents=True, exist_ok=True)
    meta = {'source': 'Stanford 3D Scanning Repository, Stanford Computer Graphics Laboratory',
            'url': 'https://graphics.stanford.edu/data/3Dscanrep/',
            'acknowledgement': 'Please acknowledge the Stanford Computer Graphics Laboratory as the source.',
            'archives': {}, 'clouds': {}, 'bunny_poses': {}}
    for name, (size, sha) in ARCHIVES.items():
        path = fetch(name, size, sha, cache)
        meta['archives'][name] = {'size': size, 'sha256': sha}
        with tarfile.open(path) as tar:
            members = {m.name: m for m in tar.getmembers() if m.isfile()}
            if 'bunny' in name:
                conf = tar.extractfile(members['bunny/data/bun.conf']).read().decode()
                for line in conf.splitlines():
                    f = line.split()
                    if not f or f[0] != 'bmesh':
                        continue
                    scan = f[1][:-4]
                    pts = ascii_vertices(tar.extractfile(members[f'bunny/data/{f[1]}']).read().decode())
                    digest = write_xyz(out / f'bunny_{scan}.ply', pts, f'Stanford bunny range scan {scan}')
                    t, q = [float(v) for v in f[2:5]], [float(v) for v in f[5:9]]
                    meta['clouds'][f'bunny_{scan}.ply'] = {'points': len(pts), 'sha256': digest}
                    meta['bunny_poses'][scan] = {'translation': t, 'quaternion_xyzw': q, 'scan_to_common': scan_to_common(t, q)}
            else:
                pts = ascii_vertices(tar.extractfile(members['dragon_recon/dragon_vrip.ply']).read().decode())
                digest = write_xyz(out / 'dragon.ply', pts, 'Stanford dragon reconstruction (dragon_vrip)')
                meta['clouds']['dragon.ply'] = {'points': len(pts), 'sha256': digest}
    (out / 'stanford.json').write_text(json.dumps(meta, indent=1) + '\n')
    print(json.dumps({k: v['points'] for k, v in meta['clouds'].items()}))


if __name__ == '__main__':
    main()
