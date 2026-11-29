# Generalized-ICP

`apexcloud::gicp(source, target, options, initial)` adds plane-to-plane
Generalized-ICP (Segal et al., 2009). It is an original implementation; no
small_gicp or PCL code was copied.

## Method

- Local covariances come from the `covariance_neighbors` (default 20) nearest
  points, including the point itself. Each is regularised in its eigenbasis to
  eigenvalues `(covariance_epsilon, 1, 1)` (default 1e-3), the same model small_gicp
  uses.
- Correspondences are the nearest target points within
  `max_correspondence_distance`. Each residual `q − T p` is weighted by
  `(C_q + R C_p Rᵀ)⁻¹`.
- Gauss–Newton steps on SE(3) use a left perturbation and a Rodrigues update,
  solved by LDLT. The iteration stops when both the rotation and translation steps
  fall below their tolerances. It also stops without convergence when there are
  fewer than six correspondences or the normal matrix is not positive definite.
- Covariance estimation and linearisation run on 64 fixed chunks, reduced in
  order. Results, including the exact transform, are identical for any `threads`
  value.
- `RegistrationResult` reports Euclidean nearest-neighbour RMSE and fitness at the
  returned transform, comparable with `icp()`. Like ICP, GICP is local and needs
  adequate initialisation. Inputs are validated: finite coordinates, a rigid
  initial transform, options, and at least `covariance_neighbors` points in each cloud.

## Tests

A synthetic scene has three orthogonal walls and a cylinder, sampled on grids
offset by half a cell between source and target, under a known transform of
0.06 rad and 0.15 m. The tests check that GICP recovers it (rotation < 2e-3 rad,
translation < 5e-3 m, fitness > 0.95). They also check:
- identical results with 1, 2, 4 and hardware threads;
- warm starts;
- every invalid option and input case;
- out-of-range sources, which give no correspondences, `converged = false`,
  fitness 0 and infinite RMSE.

All suites pass in Release, ASan/UBSan, TSan, Eigen 5.0.0, GCC and Clang
`-march=native -ffp-contract=fast`, and the PCL/small_gicp build.

## Comparison with small_gicp GICP

`benchmarks/small_gicp_gicp_compare.cpp` uses the same model for both
libraries: k = 20, eigenvalues (1e-3, 1, 1), the same correspondence distance,
at most 64 iterations and step tolerances of 1e-7. Timings are end to end: both
KD trees, both covariance sets and the solve. Each fixture has a known rigid
transform (0.05 rad, about 0.3 m):
- **Synthetic:** walls plus cylinder at twice the test density, 57,600 points.
- **Each pinned Boreas scan:** voxel-downsampled at 0.25 m on two grids offset by
  (0.11, 0.07, 0.03) m, so source and target are different samplings of the same
  surfaces.

Every timed run must recover the transform within the stated accuracy. Whether
the step criterion converged is recorded rather than required. Seven repeats
follow one warmup on the shared 4-vCPU VM.

| Fixture | Source/target points | Library | Threads | Median ms | Range ms | Iterations | Step converged | Rotation error rad | Translation error m |
|---|---|---|---:|---:|---|---:|---|---:|---:|
| synthetic | 57600/57600 | apexcloud_gicp | 1 | 488.8 | 420.7–577.4 | 6 | true | 1.26e-05 | 2.26e-04 |
| synthetic | 57600/57600 | small_gicp_gicp | 1 | 471.7 | 466.0–528.1 | 13 | true | 2.51e-05 | 2.26e-04 |
| synthetic | 57600/57600 | apexcloud_gicp | 4 | 174.9 | 171.3–183.3 | 6 | true | 1.26e-05 | 2.26e-04 |
| first (autumn) | 43208/43263 | apexcloud_gicp | 1 | 312.7 | 311.2–415.9 | 10 | true | 5.02e-06 | 8.32e-04 |
| first (autumn) | 43208/43263 | small_gicp_gicp | 1 | 264.8 | 263.8–267.2 | 10 | true | 5.02e-06 | 8.32e-04 |
| first (autumn) | 43208/43263 | apexcloud_gicp | 4 | 139.0 | 121.6–180.7 | 10 | true | 5.02e-06 | 8.32e-04 |
| winter | 31953/31931 | apexcloud_gicp | 1 | 277.4 | 271.4–358.5 | 12 | true | 2.20e-05 | 1.61e-03 |
| winter | 31953/31931 | small_gicp_gicp | 1 | 231.4 | 229.0–325.6 | 12 | true | 2.20e-05 | 1.61e-03 |
| winter | 31953/31931 | apexcloud_gicp | 4 | 92.5 | 83.3–99.2 | 12 | true | 2.20e-05 | 1.61e-03 |
| Aeva | 78771/79067 | apexcloud_gicp | 1 | 2992.3 | 2562.5–3371.3 | 64 | false | 3.94e-05 | 1.26e-02 |
| Aeva | 78771/79067 | small_gicp_gicp | 1 | 2456.5 | 2291.0–2875.5 | 64 | false | 4.00e-05 | 9.74e-03 |
| Aeva | 78771/79067 | apexcloud_gicp | 4 | 1265.7 | 1080.7–1342.9 | 64 | false | 3.94e-05 | 1.26e-02 |

The synthetic case was run once per recorded command (three runs):

| Run | Library | Threads | Median ms | Iterations |
|---|---|---:|---:|---:|
| 1 | apexcloud_gicp | 1 | 488.8 | 6 |
| 1 | small_gicp_gicp | 1 | 471.7 | 13 |
| 1 | apexcloud_gicp | 4 | 174.9 | 6 |
| 2 | apexcloud_gicp | 1 | 464.2 | 6 |
| 2 | small_gicp_gicp | 1 | 625.2 | 13 |
| 2 | apexcloud_gicp | 4 | 165.9 | 6 |
| 3 | apexcloud_gicp | 1 | 402.8 | 6 |
| 3 | small_gicp_gicp | 1 | 474.7 | 13 |
| 3 | apexcloud_gicp | 4 | 143.9 | 6 |

Findings:
- **Accuracy:** on the real-scan fixtures both libraries reach the same pose,
  with errors equal to about 1e-12 on the autumn and winter scans. This
  cross-validates the implementation.
- **Speed, single thread:** ApexCloud is 1.18–1.22× slower than small_gicp on the
  real scans (e.g. 312.7 versus 264.8 ms). On the synthetic scene it needs half the
  iterations (6 versus 13), and timings are mixed across runs. Profiling attributes
  about half of ApexCloud's time to the 20-neighbour covariance searches.
- **Speed, four threads:** ApexCloud is 2.2–3.0× faster than its single-thread
  time. small_gicp was built without OpenMP/TBB here, so no threaded small_gicp
  comparison is claimed.
- **Aeva scan:** neither library meets the 1e-7 step criterion within 64
  iterations. Both still reach about 4e-5 rad and 1 cm. Nearly half of that scan's
  points are returns beyond 1 km, which keep switching correspondences.

Evidence: [autumn](benchmarks/gicp_first.csv), [winter](benchmarks/gicp_winter.csv),
[Aeva](benchmarks/gicp_aeva.csv) and [environment](benchmarks/gicp_environment.json).
Reproduce with `python3 benchmarks/run_gicp.py --work work --output results`.
