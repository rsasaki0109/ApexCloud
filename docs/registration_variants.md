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
- The kernel converges when the rotation and translation steps fall below
  their tolerances, or when the cost decrease its quadratic model predicts for
  the step, `bᵀH⁻¹b`, is at most `relative_cost_tolerance` (default 1e-6)
  times the current weighted cost. The second test was added after the first
  round of this comparison showed that the 1e-7 step tolerances alone spent
  most of the time on sub-millimetre refinements (see "Stopping rule" below).
- It also stops on a correspondence 2-cycle: a step that returns within both
  step tolerances to the pose of two iterations earlier would only alternate
  between two poses, so the kernel keeps the lower-cost one and reports
  convergence. This was found by the WebAssembly test run, where last-bit
  differences in `cos`/`sin` moved a few synthetic points across voxel
  boundaries and point-map GICP alternated between poses 0.1 mm apart until the
  64-iteration cap. With all three tolerances at zero (fixed iterations) the
  check is off. It occurs natively too: on the 99-pair summer and aeva chains
  (library defaults), the rule fires on 2–3 pairs per run of GICP, VGICP
  (1 voxel) and VGICP (7 voxels) that used to stop unconverged at the cap.
  - Mean errors and drift change by at most 0.001 percentage points, and the
    over-limit counts are unchanged.
  - Point-to-plane (also with fixed iterations) and NDT poses are bit-identical.
  - The tables below were measured before the rule. The A/B covers plain GICP,
    not the Huber GICP rows.
  - A/B summary and tools: [benchmarks/cycle/](benchmarks/cycle/).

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
  ApexCloud 78ee8b5; runner `benchmarks/run_registration_variants.py`.
  All rows of one table come from the same run on the same host.
- Timings are per pair (scan to scan) or per frame end to end (odometry);
  median over frames. Drift is the final pose error over the path length.

## Scan-to-scan variants (1 thread unless noted)

summer (Velodyne):

| run | median ms | median iterations | mean trans. error m | final drift |
|---|---:|---:|---:|---:|
| ApexCloud point-to-plane | 145 | 5 | 0.0165 | 2.23% |
| Open3D point-to-plane | 217 | – | 0.0166 | 2.23% |
| ApexCloud point-to-plane, 30 fixed iterations | 652 | 30 | 0.0166 | 2.23% |
| Open3D point-to-plane, 30 fixed iterations | 848 | 30 | 0.0166 | 2.23% |
| ApexCloud point-to-plane + Huber (0.1 m) | 172 | 6 | 0.0191 | 3.23% |
| Open3D point-to-plane + Huber (0.1 m) | 248 | – | 0.0191 | 3.23% |
| ApexCloud GICP + Huber | 490 | 6 | 0.0220 | 3.80% |
| small_gicp GICP + Huber | 445 | 5 | 0.0220 | 3.79% |
| ApexCloud VGICP (1 voxel) | 396 | 4 | 0.0203 | 3.27% |
| small_gicp VGICP | 403 | 7 | 0.0203 | 3.27% |
| ApexCloud VGICP (1 voxel), 4 threads | 131 | 4 | 0.0203 | 3.27% |
| ApexCloud VGICP (7 voxels) | 441 | 4 | 0.0203 | 3.10% |

aeva (FMCW):

| run | median ms | median iterations | mean trans. error m | final drift |
|---|---:|---:|---:|---:|
| ApexCloud point-to-plane | 50 | 9 | 0.0430 | 1.67% |
| Open3D point-to-plane | 79 | – | 0.0430 | 1.68% |
| ApexCloud point-to-plane, 30 fixed iterations | 152 | 30 | 0.0430 | 1.68% |
| Open3D point-to-plane, 30 fixed iterations | 198 | 30 | 0.0430 | 1.68% |
| ApexCloud point-to-plane + Huber (0.1 m) | 78 | 14 | 0.0436 | 1.98% |
| Open3D point-to-plane + Huber (0.1 m) | 111 | – | 0.0436 | 1.98% |
| ApexCloud GICP + Huber | 148 | 11 | 0.0473 | 2.03% |
| small_gicp GICP + Huber | 133 | 10.5 | 0.0467 | 2.00% |
| ApexCloud VGICP (1 voxel) | 93 | 7 | 0.0507 | 2.12% |
| small_gicp VGICP | 97 | 10 | 0.0507 | 2.12% |
| ApexCloud VGICP (1 voxel), 4 threads | 36 | 7 | 0.0507 | 2.12% |
| ApexCloud VGICP (7 voxels) | 113 | 7 | 0.0506 | 1.98% |

(Open3D does not report its iteration count. small_gicp's count includes the
first linearisation, as in the harness. Iteration medians are over the 99 pairs.)

Reading:

- Accuracy matches the reference implementations: point-to-plane agrees with
  Open3D to the fourth digit of drift. VGICP poses differ from small_gicp's by
  at most 0.4 mm (summer) and 1.1 mm (aeva) on any pair (`max_agreement_m`);
  with step tolerances only they agreed to 0 and 0.1 mm, so this is the cost
  of stopping earlier, comparable to where small_gicp itself stops
  points. Huber GICP differs by at most 1.5 mm and 13 mm, unchanged.
- Speed, each library with its own stopping rule, single thread:
  - ApexCloud point-to-plane is 1.4–1.6× faster than Open3D (plain and Huber,
    both sequences); with an equal fixed iteration count it is 1.3× faster, so
    both the per-iteration cost and the stopping rule contribute.
  - VGICP is on par with small_gicp (−2% on summer, −4% on aeva: within
    what one run on a shared VM can resolve).
  - Huber GICP is still 10–11% slower than small_gicp.
  - These are one run per configuration on a shared VM with medians over 99
    pairs; they show the order of magnitude, not a precise ratio.

### Stopping rule

The previous round (ApexCloud 7495e0c, step tolerances only) measured Open3D
6–27% faster for point-to-plane and small_gicp 1.4–1.6× faster for Huber GICP.
Profiling on summer pairs showed the per-iteration cost was equal or lower
than small_gicp's. The difference was the stop: small_gicp's
Levenberg–Marquardt stops (reporting no convergence) once a step cannot
reduce the error at fixed correspondences, while 1e-7 step tolerances keep
refining to far below a millimetre. The relative cost test cut the median
iterations from 11 to 5 (point-to-plane), 11 to 6 (Huber GICP) and 7 to 4
(VGICP) on summer, and from 15 to 9, 21 to 11 and 10 to 7 on aeva. Final
drifts changed by at most 0.005 percentage points in the scan-to-scan tables
and 0.03 in the odometry table (aeva scan-to-scan VGICP, 2.28% to 2.30%).
On three summer pairs its poses lie within 0.11 mm and 1.6 µrad of fully
step-converged ones; small_gicp stops up to 0.13 mm away on the same pairs.
The previous round ran on a different CPU model of the same VM type, so its
timings are not compared with these. `relative_cost_tolerance=0` restores the
step-only rule.

- The Huber kernel at 0.1 m did not reduce drift on these clean sequences; it
  is meant for outliers (tested synthetically).

## Local-map odometry

| run | summer median ms | summer drift | aeva median ms | aeva drift |
|---|---:|---:|---:|---:|
| ApexCloud scan-to-scan VGICP | 363 | 3.22% | 87 | 2.30% |
| ApexCloud local map | 259 | 0.53% | 105 | 1.55% |
| ApexCloud local map, 4 threads | 97 | 0.53% | 47 | 1.55% |
| ApexCloud local map + deskew | 254 | **0.09%** | 91 | **1.35%** |
| small_gicp scan-to-model VGICP | 278 | 0.77% | 78 | 1.56% |

(Final rotation drift, summer: 0.0027 rad with deskew, 0.0017 rad small_gicp;
aeva: 0.0094 rad with deskew, 0.0105 rad small_gicp. Unconverged frames at the
1e-4 tolerance within 64 iterations: summer 0 / 0 / 0 for local map / deskew /
small_gicp, aeva 5 / 2 / 7.)

- The local map cuts the summer drift from 3.2% (scan to scan) to 0.53%;
  deskewing with the constant-velocity prediction brings it to 0.09% (5 cm
  over 55 m), against 1.30% for scan-to-scan GICP with deskew in
  `deskew_and_global_registration.md`.
- On aeva the local map with deskew reaches 1.35% against small_gicp's 1.56%,
  but it does not beat the scan-to-scan GICP with deskew recorded earlier
  (1.26%, `deskew_and_global_registration.md`): on this FMCW sequence the
  VGICP map approximation costs about as much as the map gains. The point map
  below (GICP on a kd-tree) with deskew reaches 1.25%.
- Single-threaded, the local map with deskew is 9% faster than small_gicp's
  scan-to-model odometry per frame on summer (254 vs 278 ms median) and 16%
  slower on aeva (91 vs 78 ms); the 4-thread local map is faster than both
  single-thread runs, with identical poses. Two 100-frame sequences are a small
  sample; the drift numbers are evidence for the method, not a general
  accuracy ranking.

## Point map (GICP on a kd-tree)

`LocalMapOdometryOptions::map_type = LocalMapType::points` keeps the same
keyframes but registers against their points instead of a voxel map: the
keyframes are merged, thinned by the scan voxel filter, given covariances
re-estimated on the map (20 neighbours) and indexed by a kd-tree; each frame is
registered by GICP against the nearest map points (`gicp` overload with a
prepared target, which the plain `gicp` call now also uses). Same options as
the voxel runs otherwise (keyframes 20, every 1 m or 0.25 rad, correspondences
within 1 m, 1e-4 step tolerances). ApexCloud 64d0e53, same host as above,
`docs/benchmarks/points_map/`:

| run | summer median ms | summer drift | aeva median ms | aeva drift | aeva path scale |
|---|---:|---:|---:|---:|---:|
| local map (voxels) + deskew | 244 | **0.09%** | 96 | 1.35% | 1.0033 |
| point map + deskew | 429 | 0.10% | 277 | **1.25%** | 1.0031 |
| point map, no deskew | 589 | 0.60% | 294 | 1.42% | 1.0104 |
| small_gicp scan-to-model VGICP | 235 | 0.77% | 73 | 1.56% | 1.0044 |

- On aeva the point map with deskew lowers the drift from 1.35% to 1.25%,
  level with the earlier scan-to-scan GICP with deskew (1.26%). One option at
  a time changed on aeva (`aeva_sensitivity.txt`: 40 or 10 keyframes,
  keyframes every 0.5 m, correspondences within 0.5 or 2 m, 0.15 m scan
  voxel, 0.5 m map voxel), the point map stays at 1.20–1.28% and the voxel
  map at 1.27–1.37%; the point map is lower in each of the seven settings.
  The best setting (keyframes every 0.5 m, 1.20%) was found on this sequence
  and is not adopted as a default.
- On summer the point map is slightly worse (0.10% vs 0.09%), and it costs
  1.8× (summer) to 2.9× (aeva) the time of the voxel map per frame (it
  rebuilds the kd-tree and re-estimates the map covariances whenever a
  keyframe is added; the split of that cost was not profiled). The voxel map
  stays the default.
- Where the aeva drift comes from: the estimated path length is within 0.3%
  of the true one (path scale 1.003). The position error is lateral: a single
  rotation of 0.012 rad (about the vertical) about the start aligns the
  voxel-map trajectory with ground truth to 0.29 m at the end (from 1.24 m).
  The heading error is a real drift, not a fixed frame offset: it grows to
  0.027 rad around frame 70 and falls back to 0.014 rad by frame 90.

### Aeva Doppler velocity

The aeva scans carry a per-point `radial_velocity`. For a static scene it
equals `-d·v` for the unit direction `d` and the sensor's linear velocity `v`
(rotation adds no radial component), so every scan gives `v` by a robust
linear fit. `benchmarks/aeva_doppler_check.py` compares it with the
ground-truth velocity between consecutive scans: speed ratio 1.010 ± 0.007
(min 0.995, max 1.029) over 99 scans (`aeva_doppler.csv`). The 1% bias is
larger than the odometry's 0.3% path-scale error and the Doppler fit does not
constrain rotation, which dominates the drift here, so Doppler aiding is not
added. The bias could come from the sensor's velocity calibration, timing, or
the finite-difference ground-truth velocity; it is not resolved here.
(numpy 2.5.5.)

### Aeva gyro

The sequence also has the Aeva's built-in IMU (`imu/aeva_imu.csv`, 100 Hz;
its calibration to the Aeva frame has an identity rotation).
`benchmarks/aeva_gyro_check.py` integrates the gyro between consecutive scans
and compares it with the ground-truth rotation (`docs/benchmarks/aeva_imu/`):

| gyro bias removed | per-pair RMS error x / y / z (mrad) | rotation error over the 99 pairs |
|---|---:|---:|
| none | 1.07 / 1.03 / 0.64 | 0.138 rad |
| mean over the first 4 s of the recording (standing still, 107 s before the first scan) | 0.38 / 0.46 / 0.20 | 0.018 rad |
| mean error against ground truth (oracle, not usable online) | 0.38 / 0.43 / 0.17 | 0.0015 rad |

Per pair the bias-corrected gyro error (0.63 mrad RMS angle) is about a third
of the odometry's (1.8 mrad mean angle per frame). Over the sequence, though,
the standstill bias differs from the oracle bias by up to 0.0015 rad/s, and the integrated rotation drifts by 0.018 rad, twice the odometry's
0.0094 rad. Using the gyro as the initial rotation, or as a rotation prior in
the Gauss–Newton solve (a prototype outside the repository, weights 1e3–1e12),
did not lower the final position drift below 1.33% for the voxel map: weights
that let the gyro dominate made it worse (1.5–1.8%). Without an online bias
estimate the gyro cannot correct a heading drift of this size, so the library
has no IMU input. Estimating the bias online needs a filter or smoother and
longer sequences than these 10 s to evaluate.

Reproduce:

```bash
python3 benchmarks/run_registration_variants.py --work ../work --output ../work/results-variants --python ../work/venv-o3d/bin/python
```

The point-map tables (local-map jobs only) and the Doppler check:

```bash
python3 benchmarks/run_registration_variants.py --work ../work --output ../work/results-points-map --only local_map
```

```bash
python3 -I benchmarks/aeva_doppler_check.py ../work/results-points-map/aeva_manifest.txt
```

```bash
python3 -I benchmarks/aeva_gyro_check.py ../work/results-points-map/aeva_manifest.txt aeva_imu.csv --rotation-check T_imu_aeva.txt
```
