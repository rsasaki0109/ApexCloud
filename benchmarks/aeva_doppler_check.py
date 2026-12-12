#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check the ego-velocity that Aeva FMCW Doppler alone gives against ground truth.

For a static scene, a point at unit direction d measured from a sensor moving
with linear velocity v has radial velocity -d.v (the angular velocity adds no
radial component because d is parallel to the point). Each scan therefore gives
v by linear least squares over its points; here with Huber-style iterative
reweighting (scale 2 x 1.4826 MAD). The reference is the ground-truth relative
translation between consecutive scans divided by their time difference,
expressed in the earlier scan's frame.

Input: a manifest of run_registration_variants.py (path, 12 numbers of
T_world_sensor, timestamp in microseconds) of Aeva PLY scans with a
`radial_velocity` property. Needs numpy. Prints per-scan velocities and the
speed ratio statistics.
"""
import argparse
import numpy as np


def read_ply(path):
    data = open(path, 'rb').read()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    names, types = [], []
    for line in data[:end].decode().splitlines():
        part = line.split()
        if part[:1] == ['property']:
            names.append(part[2])
            types.append({'float': '<f4', 'double': '<f8', 'uint': '<u4', 'int': '<i4'}[part[1]])
        if part[:1] == ['format'] and part[1] != 'binary_little_endian':
            raise SystemExit(f'{path}: only binary_little_endian PLY is supported')
    return np.frombuffer(data[end:], dtype=np.dtype(list(zip(names, types))))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('manifest')
    args = parser.parse_args()
    rows = [line.split() for line in open(args.manifest) if line.strip()]
    if len(rows) < 2:
        raise SystemExit('need at least two scans')
    ratios = []
    for k in range(1, len(rows)):
        scan = read_ply(rows[k][0])
        if 'radial_velocity' not in scan.dtype.names:
            raise SystemExit(f'{rows[k][0]}: no radial_velocity property')
        p = np.stack([scan['x'], scan['y'], scan['z']], 1).astype(float)
        r = np.linalg.norm(p, axis=1)
        keep = (r > 1) & np.isfinite(scan['radial_velocity']) & np.isfinite(r)
        d, vr = p[keep] / r[keep, None], scan['radial_velocity'][keep].astype(float)
        if len(vr) < 100:
            raise SystemExit(f'{rows[k][0]}: too few valid points')
        w = np.ones(len(vr))
        for _ in range(10):
            v = np.linalg.lstsq(d * w[:, None], -vr * w, rcond=None)[0]
            e = d @ v + vr
            scale = 1.4826 * np.median(np.abs(e))
            if not scale > 0:
                break
            w = 1 / np.maximum(1, np.abs(e) / (2 * scale))
        pose = []
        for row in (rows[k - 1], rows[k]):
            m = np.eye(4)
            m[:3, :4] = np.array(row[1:13], float).reshape(3, 4)
            pose.append(m)
        dt = (float(rows[k][13]) - float(rows[k - 1][13])) * 1e-6
        if not dt > 0:
            raise SystemExit('timestamps must increase')
        truth = (np.linalg.inv(pose[0]) @ pose[1])[:3, 3] / dt
        ratios.append(np.linalg.norm(v) / np.linalg.norm(truth))
        print(f'{k},{v[0]:.4f},{v[1]:.4f},{v[2]:.4f},{truth[0]:.4f},{truth[1]:.4f},{truth[2]:.4f},{scale:.4f}')
    ratios = np.array(ratios)
    if not np.all(np.isfinite(ratios)):
        raise SystemExit('nonfinite speed ratio')
    print(f'# scans={len(ratios)}; doppler/truth speed ratio mean={ratios.mean():.4f} std={ratios.std():.4f} '
          f'min={ratios.min():.4f} max={ratios.max():.4f}')


if __name__ == '__main__':
    main()
