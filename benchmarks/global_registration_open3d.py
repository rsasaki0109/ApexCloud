#!/usr/bin/env python3
"""Open3D side of the initialisation-free registration comparison.

Reads the clouds that global_registration_compare.cpp wrote (same voxel clouds)
and the same manifest, and runs the same pairs with matching settings:
normals from 20 nearest neighbours oriented towards the sensor origin, FPFH
within --fpfh-radius (no neighbour cap), mutual feature matches, RANSAC with
3-point samples, edge-length checker 0.9, inlier distance --ransac-distance, at
most 100000 iterations and confidence 0.999; then generalized ICP on the fine
clouds with 20-neighbour covariances, correspondences within 1 m and 64
iterations. Threads: o3d.utility.set_max_threads(--threads); Open3D's TBB-parallel parts
ignore OMP_NUM_THREADS (without this call a '1-thread' run used about 3.5 cores). Output matches the C++ CSV columns.
Open3D is a benchmark-only dependency (MIT).
"""
import argparse
import math
import time
from pathlib import Path

import numpy as np
import open3d as o3d


def read_manifest(path):
    poses = []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        fields = line.split()
        t = np.eye(4)
        t[:3, :] = np.array([float(x) for x in fields[1:13]]).reshape(3, 4)
        poses.append(t)
    return poses


def errors(expected, got):
    d = np.linalg.inv(expected) @ got
    angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(d[:3, :3]) - 1) / 2))))
    return angle, float(np.linalg.norm(d[:3, 3]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True)
    parser.add_argument('--label', required=True)
    parser.add_argument('--cloud-dir', required=True)
    parser.add_argument('--threads', type=int, required=True, help='worker threads: o3d.utility.set_max_threads and OMP_NUM_THREADS')
    parser.add_argument('--fpfh-radius', type=float, default=5.0)
    parser.add_argument('--ransac-distance', type=float, default=1.5)
    parser.add_argument('--success-rotation-deg', type=float, default=2.0)
    parser.add_argument('--success-translation', type=float, default=0.3)
    parser.add_argument('--pairs', default='', help='a-b,c-d manifest indices (default: gaps 5, 10, 20 every 10th frame)')
    parser.add_argument('--gicp-distance', type=float, default=1.0)
    args = parser.parse_args()
    o3d.utility.set_max_threads(args.threads)
    o3d.utility.random.seed(0)
    poses = read_manifest(args.manifest)
    pairs = ([tuple(int(v) for v in item.split('-')) for item in args.pairs.split(',')] if args.pairs
             else [(i, i + gap) for gap in (5, 10, 20) for i in range(0, len(poses) - gap, 10)])
    load = lambda f, kind: o3d.io.read_point_cloud(f'{args.cloud_dir}/{args.label}_{f:03d}_{kind}.ply')
    print(f'# open3d={o3d.__version__}; fpfh_radius={args.fpfh_radius}; ransac_distance={args.ransac_distance}; threads={args.threads}')
    print('library,threads,source,target,gap,source_points,target_points,matches,inliers,ransac_iterations,global_ms,refine_ms,'
          'global_rotation_error_deg,global_translation_error_m,rotation_error_deg,translation_error_m,success')
    successes = 0
    reg = o3d.pipelines.registration
    for s, t in pairs:
        src, tgt = load(s, 'coarse'), load(t, 'coarse')
        src_fine, tgt_fine = load(s, 'fine'), load(t, 'fine')
        start = time.perf_counter()
        feats = []
        for cloud in (src, tgt):
            cloud.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(20))
            cloud.orient_normals_towards_camera_location(np.zeros(3))
            feats.append(reg.compute_fpfh_feature(cloud, o3d.geometry.KDTreeSearchParamRadius(args.fpfh_radius)))
        result = reg.registration_ransac_based_on_feature_matching(
            src, tgt, feats[0], feats[1], True, args.ransac_distance,
            reg.TransformationEstimationPointToPoint(False), 3,
            [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9)],
            reg.RANSACConvergenceCriteria(100000, 0.999))
        global_ms = (time.perf_counter() - start) * 1e3
        start = time.perf_counter()
        for cloud in (src_fine, tgt_fine):
            cloud.estimate_covariances(o3d.geometry.KDTreeSearchParamKNN(20))
        refined = reg.registration_generalized_icp(src_fine, tgt_fine, args.gicp_distance, result.transformation,
                                                   reg.TransformationEstimationForGeneralizedICP(),
                                                   reg.ICPConvergenceCriteria(max_iteration=64))
        refine_ms = (time.perf_counter() - start) * 1e3
        expected = np.linalg.inv(poses[t]) @ poses[s]
        gr, gt = errors(expected, result.transformation)
        rr, rt = errors(expected, refined.transformation)
        ok = rr <= args.success_rotation_deg and rt <= args.success_translation
        successes += ok
        print(f'open3d,{args.threads},{s},{t},{t - s},{len(src.points)},{len(tgt.points)},,{len(result.correspondence_set)},,'
              f'{global_ms:.6f},{refine_ms:.6f},{gr:.10g},{gt:.10g},{rr:.10g},{rt:.10g},{"true" if ok else "false"}')
    print(f'# summary: {successes} of {len(pairs)} pairs within {args.success_rotation_deg} deg and {args.success_translation} m')


if __name__ == '__main__':
    main()
