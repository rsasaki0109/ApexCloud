# Point-to-plane ICP, robust kernels, VGICP and local-map odometry

This page records the local registration variants added after GICP and the
scan-to-local-map odometry built on VGICP, measured on real LiDAR sequences
against small_gicp and Open3D. Raw CSVs, stderr, exit codes, binary hashes and
the environment are in `docs/benchmarks/registration_variants/`.

## What is implemented

- `point_to_plane_icp(source, target, target_normals, options, initial)`:
  residual `n·(q − T p)`, Gauss-Newton on SE(3), correspondences within
  `max_correspondence_distance`; target normals must be unit length or fully NaN
  (NaN normals are skipped). An overload estimates the normals.
- Robust kernels for point-to-plane and GICP (`RobustKernel::huber`,
  `RobustKernel::cauchy`, scale `robust_scale` on the residual norm; Huber
  weight 1 for `e ≤ c`, `c/e` above; Cauchy `1/(1+(e/c)^2)`). small_gicp applies
  its Huber kernel to `sqrt(0.5 rᵀWr)`, so its scale is ours divided by √2 in
  the comparisons below.
- `GaussianVoxelMap` and `vgicp(...)`: per-voxel mean and mean covariance;
  each source point is paired with the nearest voxel mean among 1, 7 (face
  neighbours, default) or 27 voxels.
- `LocalMapOdometry`: per scan it drops non-finite points, optionally deskews
  with the constant-velocity motion, voxel-filters, registers against a VGICP
  map of the last `keyframes` keyframes with the constant-velocity prediction
  as the initial guess, and inserts a keyframe every
  `keyframe_translation` metres or `keyframe_rotation` radians.
- All of these share one deterministic Gauss-Newton kernel (fixed chunking,
  ordered reduction): the 1- and 4-thread results below are bit-identical, and
  the harness enforces that for the local map.

Tests (`tests/test_registration.cpp`) cover kernel weights, recovery of known
transforms on a walls-and-cylinder scene, outlier rejection by the robust
kernels, rejection of non-unit normals and non-finite options, voxel-map
neighbourhoods, VGICP on scenes with walls on voxel faces and the odometry on a
synthetic trajectory. `examples/odometry.cpp` runs the odometry on a synthetic
corridor (exits nonzero beyond 5 cm / 0.2°) or on a list of PLY scans and
prints a TUM trajectory.

## Setup

- Sequences: the hash-pinned 100-frame Boreas sequences of
  `fetch_boreas_sequence.py`: `summer` (boreas-2021-07-27-14-43, Velodyne,
  55.4 m) and `aeva` (boreas-2024-12-03-10-24, Aeva FMCW, 91.9 m).
- Every run: 0.25 m voxel filter, 20-neighbour normals/covariances
  (epsilon 1e-3), correspondences within 1 m, at most 64 iterations,
  constant-velocity initial guess, one warmup.
- Host: shared 4-vCPU cloud VM (Intel Xeon @ 2.30 GHz), GCC 13.3,
  `-O3 -DNDEBUG`, Eigen 3.4.0, small_gicp fa0cfc9, Open3D 0.20.0 (pip),
  ApexCloud 7495e0c; runner `benchmarks/run_registration_variants.py`.
- Timings are per pair (scan to scan) or per frame end to end (odometry);
  median over frames. Drift is the final pose error over the path length.

## Scan-to-scan variants (1 thread unless noted)

summer (Velodyne):

| run | median ms | mean trans. error m | final drift |
|---|---:|---:|---:|
| ApexCloud point-to-plane | 355 | 0.0166 | 2.23% |
| Open3D point-to-plane | 298 | 0.0166 | 2.23% |
| ApexCloud point-to-plane, 30 fixed iterations | 891 | 0.0166 | 2.23% |
| Open3D point-to-plane, 30 fixed iterations | 1155 | 0.0166 | 2.23% |
| ApexCloud point-to-plane + Huber (0.1 m) | 421 | 0.0191 | 3.23% |
| Open3D point-to-plane + Huber (0.1 m) | 332 | 0.0191 | 3.23% |
| ApexCloud GICP + Huber | 831 | 0.0220 | 3.80% |
| small_gicp GICP + Huber | 592 | 0.0220 | 3.79% |
| ApexCloud VGICP (1 voxel) | 543 | 0.0203 | 3.27% |
| small_gicp VGICP | 510 | 0.0203 | 3.27% |
| ApexCloud VGICP (1 voxel), 4 threads | 197 | 0.0203 | 3.27% |
| ApexCloud VGICP (7 voxels) | 661 | 0.0203 | 3.10% |

aeva (FMCW):

| run | median ms | mean trans. error m | final drift |
|---|---:|---:|---:|
| ApexCloud point-to-plane | 107 | 0.0430 | 1.68% |
| Open3D point-to-plane | 101 | 0.0430 | 1.68% |
| ApexCloud point-to-plane, 30 fixed iterations | 198 | 0.0430 | 1.68% |
| Open3D point-to-plane, 30 fixed iterations | 255 | 0.0430 | 1.68% |
| ApexCloud point-to-plane + Huber (0.1 m) | 181 | 0.0437 | 1.98% |
| Open3D point-to-plane + Huber (0.1 m) | 146 | 0.0436 | 1.98% |
| ApexCloud GICP + Huber | 275 | 0.0473 | 2.03% |
| small_gicp GICP + Huber | 177 | 0.0467 | 2.00% |
| ApexCloud VGICP (1 voxel) | 132 | 0.0507 | 2.12% |
| small_gicp VGICP | 120 | 0.0507 | 2.12% |
| ApexCloud VGICP (1 voxel), 4 threads | 53 | 0.0507 | 2.12% |
| ApexCloud VGICP (7 voxels) | 166 | 0.0507 | 1.98% |

Reading:

- Accuracy matches the reference implementations: point-to-plane agrees with
  Open3D to the fourth digit of drift; VGICP poses agree with small_gicp
  exactly on summer and within 0.1 mm on aeva (`max_agreement_m`).
- Speed: with each library's own stopping rule Open3D is 6–27% faster for
  point-to-plane (plain and Huber), and small_gicp is 1.4–1.6× faster for Huber
  GICP and 6–10% faster for single-thread VGICP. With an equal fixed iteration
  count ApexCloud's point-to-plane is 1.3× faster than Open3D, so the
  own-rule gap comes from the stopping criterion and iteration counts, not the
  per-iteration cost. No speedup over small_gicp is claimed.
- The Huber kernel at 0.1 m did not reduce drift on these clean sequences; it
  is meant for outliers (tested synthetically).

## Local-map odometry

| run | summer median ms | summer drift | aeva median ms | aeva drift |
|---|---:|---:|---:|---:|
| ApexCloud scan-to-scan VGICP | 477 | 3.22% | 122 | 2.28% |
| ApexCloud local map | 328 | 0.53% | 147 | 1.56% |
| ApexCloud local map, 4 threads | 132 | 0.53% | 68 | 1.56% |
| ApexCloud local map + deskew | 322 | **0.09%** | 131 | **1.36%** |
| small_gicp scan-to-model VGICP | 315 | 0.77% | 103 | 1.56% |

(Final rotation drift, summer: 0.0027 rad with deskew, 0.0017 rad small_gicp;
aeva: 0.0091 rad with deskew, 0.0105 rad small_gicp. Unconverged frames at the
1e-4 tolerance within 64 iterations: summer 1 / 0 / 0 for local map / deskew /
small_gicp, aeva 7 / 5 / 7.)

- The local map cuts the summer drift from 3.2% (scan to scan) to 0.53%;
  deskewing with the constant-velocity prediction brings it to 0.09% (5 cm
  over 55 m), against 1.30% for scan-to-scan GICP with deskew in
  `deskew_and_global_registration.md`.
- On aeva the local map with deskew reaches 1.36% against small_gicp's 1.56%,
  but it does not beat the scan-to-scan GICP with deskew recorded earlier
  (1.26%, `deskew_and_global_registration.md`): on this FMCW sequence the
  VGICP map approximation costs about as much as the map gains. Combining a
  GICP (kd-tree) local map with deskew is not evaluated here.
- small_gicp is faster single-threaded (31 s vs 45 s total on summer); the
  4-thread local map is faster than both single-thread runs, with identical
  poses. Two 100-frame sequences are a small sample; the drift numbers are
  evidence for the method, not a general accuracy ranking.

Reproduce:

```bash
python3 benchmarks/run_registration_variants.py --work ../work --output ../work/results-variants --python ../work/venv-o3d/bin/python
```
