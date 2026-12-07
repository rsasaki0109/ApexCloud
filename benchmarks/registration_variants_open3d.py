#!/usr/bin/env python3
"""Open3D side of the point-to-plane comparison in registration_variants_compare.cpp.

Reads the frames that harness exported with --export (frames.txt: PLY name and
row-major 3x4 T_world_sensor; each PLY holds the voxel cloud and its normals in
double precision), so both libraries register identical clouds with identical
normals. Runs scan-to-scan point-to-plane ICP with a constant-velocity initial
guess, correspondences within --max-distance, plain and with HuberLoss(--huber):

- default: at most 64 iterations with Open3D's own stop rule (relative fitness
  and RMSE change 1e-6); ApexCloud stops on a 1e-7 step instead, so these runs
  compare accuracy, not time;
- fixed: relative thresholds 0, so exactly --fixed-iterations iterations, like
  ApexCloud's *_fixed runs with zero step tolerances: the like-for-like timing.

The time per pair is registration_icp alone (it builds its own KD tree; normals
are precomputed on both sides). Threads: o3d.utility.set_max_threads(--threads);
Open3D's TBB-parallel parts ignore OMP_NUM_THREADS. Output columns match the C++
CSV. Open3D is a benchmark-only dependency (MIT).
"""
import argparse
import math
import time
from pathlib import Path

import numpy as np
import open3d as o3d


def difference(a, b):
    d = np.linalg.inv(a) @ b
    angle = math.acos(max(-1.0, min(1.0, (np.trace(d[:3, :3]) - 1) / 2)))
    return angle, float(np.linalg.norm(d[:3, 3]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', required=True, help='directory written by registration_variants_compare --export')
    parser.add_argument('--threads', type=int, default=1)
    parser.add_argument('--max-distance', type=float, default=1.0)
    parser.add_argument('--huber', type=float, default=0.1)
    parser.add_argument('--fixed-iterations', type=int, default=30)
    parser.add_argument('--max-translation-error', type=float, default=0.5)
    parser.add_argument('--max-rotation-error', type=float, default=0.05)
    args = parser.parse_args()
    o3d.utility.set_max_threads(args.threads)
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
    root = Path(args.frames)
    clouds, truth = [], []
    for line in (root / 'frames.txt').read_text().splitlines():
        fields = line.split()
        cloud = o3d.io.read_point_cloud(str(root / fields[0]))
        if not cloud.has_normals() or len(cloud.points) == 0:
            raise SystemExit(f'{fields[0]}: missing points or normals')
        normals = np.asarray(cloud.normals)
        if not np.all(np.abs(np.linalg.norm(normals, axis=1) - 1) < 1e-6):
            raise SystemExit(f'{fields[0]}: normals are not unit length')
        t = np.eye(4)
        t[:3, :] = np.array([float(x) for x in fields[1:13]]).reshape(3, 4)
        clouds.append(cloud)
        truth.append(t)
    length = sum(float(np.linalg.norm(truth[i][:3, 3] - truth[i - 1][:3, 3])) for i in range(1, len(truth)))
    reg = o3d.pipelines.registration
    runs = []
    for robust in (False, True):
        for fixed in (False, True):
            name = 'open3d_point_to_plane' + ('_huber' if robust else '') + ('_fixed' if fixed else '')
            criteria = (reg.ICPConvergenceCriteria(relative_fitness=0.0, relative_rmse=0.0, max_iteration=args.fixed_iterations) if fixed
                        else reg.ICPConvergenceCriteria(max_iteration=64))
            estimation = (reg.TransformationEstimationPointToPlane(reg.HuberLoss(args.huber)) if robust
                          else reg.TransformationEstimationPointToPlane())
            runs.append((name, criteria, estimation))
    print(f'# open3d {o3d.__version__}; frames={len(clouds)}; max_distance={args.max_distance}; huber={args.huber}; '
          f'fixed_iterations={args.fixed_iterations}; threads={args.threads}; warmups=1 pair per run; path_length_m={length}')
    print('run,threads,pair,source_points,target_points,milliseconds,iterations,rotation_error_rad,translation_error_m')
    summary = []
    for name, criteria, estimation in runs:
        reg.registration_icp(clouds[1], clouds[0], args.max_distance, np.eye(4), estimation, criteria)  # warmup
        velocity, rel, ms, over = np.eye(4), [], [], 0
        for i in range(1, len(clouds)):
            start = time.perf_counter()
            result = reg.registration_icp(clouds[i], clouds[i - 1], args.max_distance, velocity, estimation, criteria)
            elapsed = (time.perf_counter() - start) * 1e3
            pose = np.asarray(result.transformation)
            if not np.all(np.isfinite(pose)):
                raise SystemExit(f'{name}: nonfinite pose at pair {i}')
            re, te = difference(np.linalg.inv(truth[i - 1]) @ truth[i], pose)
            over += re > args.max_rotation_error or te > args.max_translation_error
            # Open3D does not report its iteration count.
            print(f'{name},{args.threads},{i},{len(clouds[i].points)},{len(clouds[i - 1].points)},{elapsed},NA,{re},{te}')
            rel.append(pose)
            ms.append(elapsed)
            velocity = pose
        pose = truth[0]
        rs = ts = 0.0
        for i, r in enumerate(rel):
            pose = pose @ r
            re, te = difference(np.linalg.inv(truth[i]) @ truth[i + 1], r)
            rs += re
            ts += te
        fr, ft = difference(truth[-1], pose)
        summary.append(f'{name},{args.threads},{len(rel)},{sorted(ms)[len(ms) // 2]},{sum(ms)},{rs / len(rel)},{ts / len(rel)},'
                       f'{ft},{100 * ft / length},{fr},{over},NA')
    print(f'# summary (pairs_over_limit: relative-pose error above {args.max_translation_error} m or {args.max_rotation_error} rad)')
    print('run,threads,pairs,median_ms,total_ms,mean_rotation_error_rad,mean_translation_error_m,final_drift_m,'
          'final_drift_percent,final_rotation_drift_rad,pairs_over_limit,max_agreement_m')
    print('\n'.join(summary))


if __name__ == '__main__':
    main()
