#!/usr/bin/env python3
"""Open3D side of the basic-operation comparison (benchmark-only dependency).

Times the operations of basic_ops_apex.cpp on the same cloud and the same probes
(read from its dump directory), with float64 data, and checks Open3D's outputs
against ApexCloud's:
- build: open3d.core.nns.NearestNeighborSearch(...).knn_index();
- knn10: knn_search(probes, 10); squared distances must match to 1e-12 relative;
- radius: fixed_radius_search(probes, r, sort=True) on an index built before
  timing; per-probe counts are compared (Open3D's boundary convention may differ);
- voxel: legacy PointCloud.voxel_down_sample (its grid is anchored at the cloud's
  minimum bound, ApexCloud's at the origin, so only counts are reported);
- normals_k20: legacy estimate_normals(KDTreeSearchParamKNN(20)); angle to
  ApexCloud's normals (orientation ignored).
Threads: o3d.utility.set_max_threads(--threads); Open3D's TBB-parallel parts
ignore OMP_NUM_THREADS (without this call a '1-thread' run used about 3.5 cores). Medians over --repeats after one warmup.
"""
import argparse
import time
from pathlib import Path

import numpy as np
import open3d as o3d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True)
    parser.add_argument('--label', required=True)
    parser.add_argument('--dump-dir', required=True)
    parser.add_argument('--threads', type=int, required=True, help='worker threads: o3d.utility.set_max_threads and OMP_NUM_THREADS')
    parser.add_argument('--radius', type=float, required=True)
    parser.add_argument('--voxel', type=float, required=True)
    parser.add_argument('--repeats', type=int, default=5)
    args = parser.parse_args()
    o3d.utility.set_max_threads(args.threads)
    dump = Path(args.dump_dir)
    legacy = o3d.io.read_point_cloud(args.input)
    points = np.asarray(legacy.points, dtype=np.float64)
    tensor = o3d.core.Tensor(points)
    probes = np.fromfile(dump / 'probes.f64').reshape(-1, 3)
    q = o3d.core.Tensor(probes)
    print(f'# open3d={o3d.__version__}; points={len(points)}; queries={len(probes)}; radius={args.radius}; voxel={args.voxel}; '
          f'threads={args.threads}; warmups=1; repeats={args.repeats}')
    print('library,dataset,operation,threads,median_ms,min_ms,max_ms')

    def timed(op, fn):
        result = fn()
        ms = []
        for _ in range(args.repeats):
            start = time.perf_counter()
            result = fn()
            ms.append((time.perf_counter() - start) * 1e3)
        ms.sort()
        print(f'open3d,{args.label},{op},{args.threads},{ms[len(ms) // 2]:.6f},{ms[0]:.6f},{ms[-1]:.6f}')
        return result

    def build():
        nns = o3d.core.nns.NearestNeighborSearch(tensor)
        nns.knn_index()
        return nns
    nns = timed('build', build)
    _, d2 = timed('knn10', lambda: nns.knn_search(q, 10))
    radius_nns = o3d.core.nns.NearestNeighborSearch(tensor)
    radius_nns.fixed_radius_index(args.radius)
    _, _, splits = timed('radius', lambda: radius_nns.fixed_radius_search(q, args.radius, sort=True))
    down = timed('voxel', lambda: legacy.voxel_down_sample(args.voxel))

    def normals():
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
        cloud.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(20))
        return cloud
    with_normals = timed('normals_k20', normals)

    apex_knn = np.fromfile(dump / 'knn_dist.f64').reshape(-1, 10)
    o3d_knn = np.sort(d2.numpy().reshape(-1, 10), axis=1)
    knn_ok = np.allclose(o3d_knn, apex_knn, rtol=1e-12, atol=0)
    counts = np.diff(splits.numpy())
    apex_counts = np.fromfile(dump / 'radius_count.u64', dtype=np.uint64).astype(np.int64)
    apex_voxels = np.fromfile(dump / 'voxel.f64').reshape(-1, 3)
    apex_normals = np.fromfile(dump / 'normals.f64').reshape(-1, 3)
    o3d_normals = np.asarray(with_normals.normals)
    valid = np.isfinite(apex_normals).all(axis=1)
    dots = np.abs(np.sum(apex_normals[valid] * o3d_normals[valid], axis=1))
    angles = np.arccos(np.clip(dots, -1, 1))
    print(f'# check knn10_squared_distances_match={knn_ok} max_relative_difference='
          f'{float(np.max(np.abs(o3d_knn - apex_knn) / np.maximum(apex_knn, 1e-300))):.3e}')
    print(f'# check radius_count_mismatches={int(np.sum(counts != apex_counts))} of {len(counts)} '
          f'(open3d total {int(counts.sum())}, apexcloud total {int(apex_counts.sum())})')
    print(f'# check voxel_count open3d={len(down.points)} apexcloud={len(apex_voxels)} (different grid anchors)')
    print(f'# check normal_angle_rad median={float(np.median(angles)):.3e} p99={float(np.quantile(angles, 0.99)):.3e} '
          f'compared={int(valid.sum())}')
    if not knn_ok:
        raise SystemExit('knn10 distances differ from ApexCloud')


if __name__ == '__main__':
    main()
