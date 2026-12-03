# Real-sequence odometry and point features against PCL

This page continues the [real-data evaluation](real_data_evaluation.md):
- odometry over 100 consecutive real frames, against small_gicp;
- normals, outlier filters and the new FPFH against PCL 1.14, on the six real
  scans.

Every input is hash-pinned Boreas data (CC-BY-4.0). Ratios are measured in the
same process, on the shared 4-vCPU VM.

## Scan-to-scan odometry (100 frames)

`benchmarks/fetch_boreas_sequence.py` fetches frames 900–999 of the summer
Velodyne sequence and of the Aeva sequence, with ground-truth poses. The pins are
in `benchmarks/boreas_sequence_pins.json`.

`benchmarks/odometry_compare.cpp` registers frame i to frame i−1 after a 0.25 m
voxel filter, with the previous estimated motion as the initial guess. Both
libraries use the same plane-to-plane GICP settings:
- 20-neighbour covariances regularised to (1e-3, 1, 1);
- correspondences within 1 m;
- at most 64 iterations;
- 1e-7 step tolerances.

A pair's time is end to end: both trees, both covariance sets and the solve.
Every pair must stay within 0.5 m and 0.05 rad of the ground-truth relative pose.
Recorded with `python3 benchmarks/run_odometry.py --work work --output
results-odo` at commit `cff3574`; the GICP code has been unchanged since then.

| Sequence (path length) | Library | Threads | Median ms per pair | Total s | Mean relative error | Final drift | Max deviation from small_gicp |
|---|---|---:|---:|---:|---|---|---:|
| summer Velodyne (55.4 m) | ApexCloud | 1 | 524.3 | 56.7 | 0.017°, 2.29 cm | 2.14 m (3.87%), 0.24° | 1.8e-9 m |
| | small_gicp | 1 | 543.1 | 59.9 | 0.017°, 2.29 cm | 2.14 m (3.87%), 0.24° | — |
| | ApexCloud | 4 | 187.2 | 20.0 | same as 1 thread | same | 1.8e-9 m |
| Aeva (91.9 m) | ApexCloud | 1 | 143.7 | 21.3 | 0.145°, 4.89 cm | 1.81 m (1.97%), 1.80° | 8.5e-4 m |
| | small_gicp | 1 | 154.1 | 24.2 | 0.145°, 4.89 cm | 1.81 m (1.97%), 1.79° | — |
| | ApexCloud | 4 | 55.3 | 7.8 | same as 1 thread | same | 8.5e-4 m |

- **Trajectories:** both libraries produce the same trajectory. The largest
  per-pair difference is 1.8e-9 m on summer and 0.85 mm on Aeva.
- **Speed:** ApexCloud takes 0.97× (summer) and 0.93× (Aeva) of small_gicp's
  median time per pair. Four threads are 2.6–2.8× faster than one.
- **Drift:** the drift (2–4%) is the same for both libraries. It comes from the
  inputs: the scans are not motion compensated, and this is plain
  frame-to-frame registration without a map. It is not a library difference.

## Normals, outlier filters and FPFH against PCL

`benchmarks/features_compare.cpp` runs the CMake target
`apexcloud_features_compare` in the PCL build. Recorded with `python3
benchmarks/run_features.py --work work --output results-features` at commit
`9a93570`. Settings and agreement checks per operation:

| Operation | Settings | Agreement checked |
|---|---|---|
| Normals | k = 20 including the point; oriented to the sensor origin (PCL's default viewpoint) | per-point angle between the normals |
| Statistical outlier removal (SOR) | k = 20, multiplier 1 | kept points compared by original index |
| Radius outlier removal (ROR) | 0.5 m, at least 5 other points | kept points compared by original index |
| FPFH | 0.5 m voxel cloud, radius 1.25 m; both libraries get exactly the same (float) normals | per-point L1 between the 33-bin histograms (total mass 300) |

Times are in ms, the median of five runs after one warmup. Columns give
ApexCloud / PCL unless marked otherwise.

| Scan | Normals 1 thread | Normals 4 threads (PCL OMP) | Normal angle diff (median / p99, rad) | SOR (Apex 1t / Apex 4t / PCL) | ROR (Apex 1t / Apex 4t / PCL) | FPFH 1 thread | FPFH 4 threads (PCL OMP) | FPFH L1 < 0.1 / points with L1 > 10 |
|---|---|---|---|---|---|---|---|---|
| autumn | 459 / 482 | 131 / 167 | 1.3e-7 / 1.8e-4 | 392 / 143 / 486 | 85 / 35 / 276 | 208 / 368 | 93 / 126 | 99.76% / 3 of 46,879 |
| winter | 485 / 514 | 139 / 168 | 7.7e-8 / 2.8e-4 | 383 / 111 / 461 | 66 / 27 / 285 | 156 / 249 | 53 / 80 | 99.90% / 10 of 28,103 |
| summer | 388 / 403 | 122 / 149 | 6.7e-8 / 5.6e-4 | 314 / 119 / 425 | 67 / 25 / 248 | 168 / 308 | 73 / 114 | 99.62% / 15 of 43,061 |
| night | 380 / 396 | 120 / 138 | 5.4e-8 / 5.8e-4 | 306 / 93 / 415 | 60 / 26 / 237 | 190 / 344 | 69 / 116 | 99.91% / 0 of 55,087 |
| spring | 440 / 461 | 127 / 182 | 1.3e-7 / 1.1e-4 | 369 / 117 / 441 | 67 / 35 / 265 | 190 / 304 | 103 / 126 | 99.79% / 7 of 43,653 |
| aeva | 152 / 144 | 67 / 61 | 1.0e-7 / 5.0e-5 | 114 / 40 / 140 | 20 / 11 / 82 | 27 / 61 | 11 / 21 | 100.00% / 0 of 9,848 |

### Agreement

- **Normals:**
  - Validity agrees for every point on every scan.
  - Median angle differences are 5e-8 to 1.3e-7 rad, PCL's float32 arithmetic.
  - 7–97 points per scan have opposite orientations. These are normals nearly
    perpendicular to the viewing ray, where float rounding decides the sign.
- **Outlier filters:** both filters keep exactly the same points as PCL on all
  six scans (symmetric difference 0).
- **FPFH:**
  - With identical normals, 99.6–100% of the points agree to an L1 below 0.1,
    and p99 L1 is at most 0.0013.
  - The few larger differences (0–15 points per scan) are at points with a
    median of 2 neighbours. There, one bin flip from float rounding moves a whole
    section.
  - This confirms that `compute_fpfh` follows the same definitions as PCL's FPFH.

### Speed (ApexCloud / PCL)

- **Normals:** 0.94–0.96× single-threaded on the Velodyne scans and 1.06× on the
  small Aeva scan. Four threads: 0.70–0.87× of PCL OMP (Aeva 1.11×).
- **SOR:** 0.74–0.84× single-threaded. With four threads, 0.22–0.29× of PCL's
  single-threaded filter; PCL has no threaded variant.
- **ROR:** 0.23–0.31× single-threaded and 0.09–0.13× with four threads. It now
  uses `KDTree::radius_count`, which stops counting once the threshold is met.
  Before this change ROR built sorted neighbour lists and was 2.4× slower than
  PCL.
- **FPFH:** 0.44–0.63× single-threaded and 0.52–0.82× of PCL OMP with four
  threads.

### Changes in this round

- `apexcloud/features/fpfh.hpp`: `compute_fpfh(cloud, normals, radius, threads)`.
  - It uses exact radius neighbourhoods and excludes points without a finite
    normal.
  - The output is identical for any thread count.
  - Tests check:
    - analytical pair features;
    - a planar grid (all mass in the centre bins);
    - rigid-motion invariance on a sphere;
    - thread equality;
    - invalid normals and invalid inputs.
- `KDTree::radius_count(q, r, cap)`: the exact inclusive count, stopping early at
  `cap`. Tests compare it with `radius_into` sizes, with caps, on lattice and
  off-lattice clouds.
- `radius_outlier_removal` and `statistical_outlier_removal` take an optional
  `threads` argument. New tests check both against brute-force oracles and
  require identical output for 1, 4 and hardware threads.
- `estimate_normals` reuses one query workspace per fixed chunk and builds its
  tree with the requested threads.

All 13 suites pass in Release, ASan/UBSan, TSan, Clang
`-march=native -ffp-contract=fast`, GCC FMA and Eigen 5.0.0.

Evidence:
- [odometry CSVs, manifests and environment](benchmarks/odometry/);
- [feature CSVs and environment](benchmarks/features/).
