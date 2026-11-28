#!/usr/bin/env python3
"""Fetch a hash-pinned CC-BY-4.0 Boreas scan and write lossless binary PLY.

Uses Python's standard library. No dataset is bundled with ApexCloud.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import urllib.request

URL = 'https://boreas.s3.us-west-2.amazonaws.com/boreas-2020-11-26-13-58/lidar/1606417097502930.bin'
SHA256 = '9158150711120daaa375a8d57363605eea46f906d7ae8d02e3a271e0d7ff5b05'
SIZE = 5120304
REFERENCE_REVISION = '8e100ff82ecd4992511da61b016398dbd230f205'


def convert(raw: bytes, destination: Path) -> dict:
    """Six little-endian float32 fields: XYZ, intensity, ring, relative time.

    Preserve every point and field bit-for-bit. Reject nonfinite values explicitly.
    Ring/time are retained as float source fields, without pretending they are
    exact integral IDs or absolute timestamps.
    """
    if len(raw) != SIZE or hashlib.sha256(raw).hexdigest() != SHA256:
        raise ValueError('Boreas source size/SHA256 mismatch; refusing conversion')
    if len(raw) % 24:
        raise ValueError('Boreas scan has an incomplete six-float record')
    low, high = [math.inf] * 3, [-math.inf] * 3
    for index, values in enumerate(struct.iter_unpack('<6f', raw)):
        if not all(math.isfinite(v) for v in values):
            raise ValueError(f'nonfinite source field at point {index}; no points dropped')
        for axis in range(3):
            low[axis] = min(low[axis], values[axis])
            high[axis] = max(high[axis], values[axis])
    count = len(raw) // 24
    header = ('ply\nformat binary_little_endian 1.0\n'
              'comment Boreas CC-BY-4.0; see source.json\n'
              f'element vertex {count}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property float intensity\nproperty float ring\n'
              'property float relative_time\nend_header\n').encode('ascii')
    temporary = destination.with_suffix('.ply.tmp')
    temporary.write_bytes(header + raw)
    temporary.replace(destination)
    return {'points': count, 'bounds_min_m': low, 'bounds_max_m': high,
            'ply_sha256': hashlib.sha256(header + raw).hexdigest(),
            'source_fields': ['x', 'y', 'z', 'intensity', 'ring', 'relative_time'],
            'source_record': 'six little-endian IEEE-754 float32 values (24 bytes)',
            'conversion': 'PLY header prepended; payload bit-for-bit unchanged; all fields finite'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True,
                        help='External dataset cache, e.g. ../../work/datasets/boreas')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    source = args.output_dir / '1606417097502930.bin'
    if source.exists():
        raw = source.read_bytes()
    else:
        request = urllib.request.Request(URL, headers={'User-Agent': 'ApexCloud-lidar-fixture/1'})
        with urllib.request.urlopen(request, timeout=60) as response:
            raw = response.read(SIZE + 1)
        if len(raw) != SIZE or hashlib.sha256(raw).hexdigest() != SHA256:
            raise ValueError('download size/SHA256 mismatch; not saving')
        temporary = source.with_suffix('.bin.tmp')
        temporary.write_bytes(raw)
        temporary.replace(source)
    metadata = convert(raw, args.output_dir / 'boreas_first_scan.ply')
    metadata.update({'url': URL, 'sha256': SHA256, 'source_size_bytes': SIZE,
                     'data_license': 'CC-BY-4.0',
                     'attribution': 'Boreas: A Multi-Season Autonomous Driving Dataset, Keenan Burnett et al., ASRL, University of Toronto',
                     'license_url': f'https://github.com/utiasASRL/pyboreas/blob/{REFERENCE_REVISION}/DATA_LICENSE.md',
                     'format_reference_url': f'https://github.com/utiasASRL/pyboreas/blob/{REFERENCE_REVISION}/DATA_REFERENCE.md',
                     's3_version_id': None,
                     'immutability': 'S3 URL has no version ID; SHA256 pins exact bytes and changed data is rejected'})
    (args.output_dir / 'source.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(json.dumps(metadata, indent=2))


if __name__ == '__main__':
    main()
