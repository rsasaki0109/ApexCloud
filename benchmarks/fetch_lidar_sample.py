#!/usr/bin/env python3
"""Fetch hash-pinned CC-BY-4.0 Boreas scans and write lossless binary PLY.

Uses Python's standard library. No dataset is bundled with ApexCloud.
`--scan first` (default) is the original 2020-11-26 Velodyne fixture; `winter`
is a snowy 2021-01-26 Velodyne scan; `aeva` is a 2024-12-03 Aeva FMCW scan
from the Boreas Road Trip sequences, a different sensor.

Aeva records are 40 bytes: x, y, z, radial velocity, intensity, signal quality,
reflectivity and time offset as float32, then a 64-bit flag word, per pyboreas
DATA_RT_REFERENCE.md and utils.load_lidar ("pointflags is a float64, so counts
as two fields if you're loading 10 fields as float32"). The flag word is kept
bit-for-bit as two uint32 PLY properties (low, high). Earlier revisions of this
script read Aeva as 28-byte, 7-field records (a stale note in DATA_REFERENCE.md),
which misplaced every field; see docs/aeva_layout_erratum.md.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import urllib.request

REFERENCE_REVISION = '8e100ff82ecd4992511da61b016398dbd230f205'
BUCKET = 'https://boreas.s3.us-west-2.amazonaws.com/'
SCANS = {
    'first': {
        'key': 'boreas-2020-11-26-13-58/lidar/1606417097502930.bin',
        'sha256': '9158150711120daaa375a8d57363605eea46f906d7ae8d02e3a271e0d7ff5b05',
        'size': 5120304,
        'fields': ['x', 'y', 'z', 'intensity', 'ring', 'relative_time'],
        'output': 'boreas_first_scan.ply', 'metadata': 'source.json',
        'sensor': 'Velodyne Alpha Prime (128 beams), autumn sequence',
    },
    'winter': {
        'key': 'boreas-2021-01-26-10-59/lidar/1611676773087158.bin',
        'sha256': '53f2b0095995f3562ac7786518db5a0719c730c1dfd0fe12585414a161f3e3ec',
        'size': 4032648,
        'fields': ['x', 'y', 'z', 'intensity', 'ring', 'relative_time'],
        'output': 'boreas_winter_scan.ply', 'metadata': 'source_winter.json',
        'sensor': 'Velodyne Alpha Prime (128 beams), snowy winter sequence',
    },
    'aeva': {
        'key': 'boreas-2024-12-03-10-24/aeva/1733239500199995.bin',
        'sha256': '015d248f62a9810f6166f60f8f0a77deac5ee562689d405d89f20c2a90642407',
        'size': 3218880,
        'fields': ['x', 'y', 'z', 'radial_velocity', 'intensity', 'signal_quality', 'reflectivity',
                   'time_offset', ('flags_low', 'uint'), ('flags_high', 'uint')],
        'output': 'boreas_aeva_scan.ply', 'metadata': 'source_aeva.json',
        'sensor': 'Aeva FMCW LiDAR (Boreas Road Trip sequences)',
    },
}


def field_types(fields):
    """(name, PLY type, struct code) per 4-byte field; plain names are float32."""
    out = []
    for f in fields:
        name, kind = (f, 'float') if isinstance(f, str) else f
        out.append((name, kind, 'f' if kind == 'float' else 'I'))
    return out


def convert(raw: bytes, destination: Path, spec: dict) -> dict:
    """Little-endian 4-byte records with the scan's fields.

    Preserve every point and field bit-for-bit. Reject nonfinite values explicitly.
    Integer-like fields (ring, laser number) and relative times are retained as
    float source fields, without pretending they are exact integral IDs or
    absolute timestamps.
    """
    if len(raw) != spec['size'] or hashlib.sha256(raw).hexdigest() != spec['sha256']:
        raise ValueError('Boreas source size/SHA256 mismatch; refusing conversion')
    types = field_types(spec['fields'])
    width = 4 * len(types)
    if len(raw) % width:
        raise ValueError('Boreas scan has an incomplete record')
    low, high = [math.inf] * 3, [-math.inf] * 3
    floats = [i for i, t in enumerate(types) if t[1] == 'float']
    for index, values in enumerate(struct.iter_unpack('<' + ''.join(t[2] for t in types), raw)):
        if not all(math.isfinite(values[i]) for i in floats):
            raise ValueError(f'nonfinite source field at point {index}; no points dropped')
        for axis in range(3):
            low[axis] = min(low[axis], values[axis])
            high[axis] = max(high[axis], values[axis])
    count = len(raw) // width
    header = ('ply\nformat binary_little_endian 1.0\n'
              f'comment Boreas CC-BY-4.0; see {spec["metadata"]}\n'
              f'element vertex {count}\n' +
              ''.join(f'property {kind} {name}\n' for name, kind, _ in types) +
              'end_header\n').encode('ascii')
    temporary = destination.with_suffix('.ply.tmp')
    temporary.write_bytes(header + raw)
    temporary.replace(destination)
    return {'points': count, 'bounds_min_m': low, 'bounds_max_m': high,
            'ply_sha256': hashlib.sha256(header + raw).hexdigest(),
            'source_fields': [f'{name}:{kind}' for name, kind, _ in types], 'sensor': spec['sensor'],
            'source_record': f'{len(types)} little-endian 4-byte values ({width} bytes)',
            'conversion': 'PLY header prepended; payload bit-for-bit unchanged; all fields finite'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True,
                        help='External dataset cache, e.g. ../../work/datasets/boreas')
    parser.add_argument('--scan', choices=sorted(SCANS), default='first')
    args = parser.parse_args()
    spec = SCANS[args.scan]
    url = BUCKET + spec['key']
    args.output_dir.mkdir(parents=True, exist_ok=True)
    source = args.output_dir / spec['key'].rsplit('/', 1)[1]
    if source.exists():
        raw = source.read_bytes()
    else:
        request = urllib.request.Request(url, headers={'User-Agent': 'ApexCloud-lidar-fixture/1'})
        with urllib.request.urlopen(request, timeout=60) as response:
            raw = response.read(spec['size'] + 1)
        if len(raw) != spec['size'] or hashlib.sha256(raw).hexdigest() != spec['sha256']:
            raise ValueError('download size/SHA256 mismatch; not saving')
        temporary = source.with_suffix('.bin.tmp')
        temporary.write_bytes(raw)
        temporary.replace(source)
    metadata = convert(raw, args.output_dir / spec['output'], spec)
    metadata.update({'url': url, 'sha256': spec['sha256'], 'source_size_bytes': spec['size'],
                     'data_license': 'CC-BY-4.0',
                     'attribution': 'Boreas: A Multi-Season Autonomous Driving Dataset, Keenan Burnett et al., ASRL, University of Toronto',
                     'license_url': f'https://github.com/utiasASRL/pyboreas/blob/{REFERENCE_REVISION}/DATA_LICENSE.md',
                     'format_reference_url': f'https://github.com/utiasASRL/pyboreas/blob/{REFERENCE_REVISION}/DATA_REFERENCE.md',
                     's3_version_id': None,
                     'immutability': 'S3 URL has no version ID; SHA256 pins exact bytes and changed data is rejected'})
    (args.output_dir / spec['metadata']).write_text(json.dumps(metadata, indent=2) + '\n')
    print(json.dumps(metadata, indent=2))


if __name__ == '__main__':
    main()
