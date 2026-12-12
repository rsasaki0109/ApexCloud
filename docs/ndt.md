# NDT registration (vs PCL 1.14)

## What is implemented

`apexcloud/registration/ndt.hpp`:

- `NDTVoxelMap`: target voxels of `floor(p / resolution)` with at least
  `min_points_per_voxel` points (default 6) keep their mean and sample
  covariance (denominator n − 1, computed in two passes about the mean).
  - Eigenvalues below `covariance_eigenvalue_ratio` × the largest (default 0.01)
    are raised to that bound.
  - Voxels whose points all coincide are dropped.
  - Voxels are numbered in order of first appearance, so the map is deterministic.
- `ndt(source, target_or_map, options, initial)`: point-to-distribution NDT
  (Biber & Strasser 2003; Magnusson 2009).
  - Each source point is scored by the voxel containing it, plus its face
    neighbours (`neighbor_voxels = 7`, default) or all 26 neighbours (27).
  - The score of one point-voxel term is −d1·exp(−d2·q/2), where q is the
    Mahalanobis distance squared. d1 and d2 come from Magnusson's Gaussian fit
    of the Gaussian-plus-uniform likelihood (`outlier_ratio`, default 0.55).
    `detail::ndt_gaussian_fit` writes the fit with `log1p` so it stays accurate.
  - Optimisation uses Gauss-Newton on SE(3) with reweighting at every iteration.
    - The cost term −d1·(1 − exp(−d2·q/2)) is concave in q.
    - It is replaced by its tangent w·q, with w = −d1·d2/2·exp(−d2·q/2). The
      tangent bounds the term from above, so each step is a majorise-minimise
      step.
    - Magnusson and PCL instead take Newton steps with a line search.
  - Uses the same solver, convergence tests and thread-independent fixed-chunk
    reduction as GICP and VGICP.
  - `rmse` and `fitness` mean the following:
    - Target-cloud overload: Euclidean nearest target points within
      `max_correspondence_distance`.
    - Prebuilt-map overload: the nearest scoring voxel mean within that distance.
    - In both cases the distance only filters these metrics; the score has no
      cut-off.
- `ndt_score(source, map, options, transform)`: the summed score. PCL's
  transformation probability is this divided by the point count.

Tests (`tests/test_ndt.cpp`):

- The Gaussian fit is checked against the exact likelihood at x = 0, x = 1 and
  x = 40. Degenerate fits and invalid inputs throw.
- Map statistics are checked against hand-computed values:
  - planar, collinear and cube-corner voxels;
  - clamping, and the isotropic ratio-1 case;
  - dropped sparse and coincident voxels;
  - accuracy far from the origin;
  - neighbour enumeration and coordinate overflow.
- Score values are checked at Mahalanobis distances 0 and 1.
- Motion recovery is checked on a noisy walls-and-cylinder scene:
  - the score at the result reaches the score at the truth;
  - poses are identical for 1, 3 and all threads;
  - the prebuilt map gives the same pose;
  - the 1- and 27-voxel searches also recover the motion;
  - every invalid option is rejected, and float clouds work.
- Mutation check: 10 hand mutations of the header.
  - 8 are detected.
  - 2 survive, and both are equivalent:
    - skipping the scatter of sparse voxels, which is only an optimisation;
    - the explicit largest-eigenvalue guard, which the finite-inverse check also
      catches.

Known weakness: in the synthetic test, the 27-voxel search started from the
full motion (0.06 rad, 0.15 m) at resolution 0.5 stops in a local optimum 0.15 m
off in z. The thin, tilted floor distributions no longer reach the points, and
the score there is 7940 against 10881 at the truth. From halfway, it converges.
The 1- and 7-voxel searches recover the motion from the full offset.

## Setup

- Data: the hash-pinned 100-frame Boreas sequences `summer` (Velodyne, 55.4 m)
  and `aeva` (Aeva FMCW, 91.9 m), as in [registration_variants.md](registration_variants.md).
- Every scan is voxel-filtered at 0.25 m. Each pair starts from the run's
  previous estimate (constant velocity). Each run has one warmup pair.
- Shared parameters: resolution 1.0 m or 2.0 m, outlier ratio 0.55, 6 points per
  voxel, eigenvalue ratio 0.01 (PCL's defaults), at most 64 iterations.
- ApexCloud: tolerances 1e-7, relative cost tolerance 1e-6.
- PCL `NormalDistributionsTransform`:
  - It scores the voxels whose means lie within one resolution (a radius search).
  - Step size 0.1, transformation epsilon 1e-4.
  - At epsilon 0.01 (a common setting) PCL stopped after one iteration on most
    pairs and drifted 29% in a 10-frame trial. 1e-4 is therefore used.
- Host:
  - shared 4-vCPU cloud VM (Intel Xeon @ 2.30 GHz);
  - GCC 13.3, Release build;
  - Eigen 3.4.0, PCL 1.14.0 (Ubuntu package);
  - ApexCloud be2a3e1.
- One run per configuration; timings are the median per pair. Runner:
  `benchmarks/ndt_compare.cpp` (`-DAPEXCLOUD_BUILD_BENCHMARKS=ON -DAPEXCLOUD_BENCHMARK_PCL=ON`).
- Raw CSVs: [benchmarks/ndt/](benchmarks/ndt/). The benchmark also checks that
  poses are identical with 1 and 4 threads.

## Results (1 thread unless noted)

| sequence, resolution | run | median ms | median iterations | not converged | mean trans. error m | final drift |
|---|---|---:|---:|---:|---:|---:|
| summer, 1.0 m | ApexCloud (7 voxels) | 216 | 6 | 0 | 0.0181 | 3.12% |
| | ApexCloud (27 voxels) | 526 | 6 | 0 | 0.0180 | 3.09% |
| | ApexCloud (7 voxels), 4 threads | 96 | 6 | 0 | 0.0181 | 3.12% |
| | PCL | 265 | 1 | 0 | 0.0185 | 3.16% |
| summer, 2.0 m | ApexCloud (7 voxels) | 197 | 5 | 0 | 0.0163 | 2.72% |
| | ApexCloud (27 voxels) | 440 | 5 | 0 | 0.0158 | 2.61% |
| | ApexCloud (7 voxels), 4 threads | 84 | 5 | 0 | 0.0163 | 2.72% |
| | PCL | 317 | 1 | 0 | 0.0165 | 2.74% |
| aeva, 1.0 m | ApexCloud (7 voxels) | 127 | 22 | 6 | 0.0396 | 1.96% |
| | ApexCloud (27 voxels) | 336 | 22 | 7 | 0.0393 | 1.90% |
| | ApexCloud (7 voxels), 4 threads | 50 | 22 | 6 | 0.0396 | 1.96% |
| | PCL | 118 | 3 | 0 | 0.0407 | 1.89% |
| aeva, 2.0 m | ApexCloud (7 voxels) | 95 | 13 | 0 | 0.0452 | 1.47% |
| | ApexCloud (27 voxels) | 239 | 12 | 0 | 0.0453 | 1.45% |
| | ApexCloud (7 voxels), 4 threads | 39 | 13 | 0 | 0.0452 | 1.47% |
| | PCL | 144 | 3 | 0 | 0.0454 | 1.50% |

Reading:

- Accuracy:
  - Pair errors and drift match PCL within a few percent in all four settings.
  - Over-limit pairs (0.1 m or 0.01 rad) are the same for ApexCloud with 7
    voxels and for PCL: 0, 0, 4 and 8.
  - With 27 voxels there is one more over-limit pair on aeva at 2.0 m.
- Time:
  - With 7 voxels and 1 thread, ApexCloud's median per pair is 1.2× (summer
    1.0 m), 1.6× (summer 2.0 m) and 1.5× (aeva 2.0 m) shorter than PCL's.
  - On aeva at 1.0 m it is 8% slower.
  - These come from one run each on a shared VM.
  - The 27-voxel search costs 2.2–2.7× the 7-voxel search and gains little.
- Convergence: the reweighted steps converge linearly. On aeva at 1.0 m they
  need a median of 22 iterations, and 6 pairs stop at the 64-iteration cap.
  Those 6 pairs have translation errors of 0.06–0.14 m, and 2 of them are over
  the limit. The over-limit count still equals PCL's. PCL's Newton steps take 1–3 iterations,
  each much more expensive. A Newton or line-search variant was not tried.
- PCL 1.14's NDT here is single-threaded. ApexCloud's 4-thread rows are
  identical in pose and 2.2–2.5× faster than its own single thread.
