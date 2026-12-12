# Generalized-ICP

> **Erratum (Aeva):** the Aeva fixture used here was decoded with the wrong record
> layout, so its Aeva rows and Aeva-specific findings are withdrawn. See
> [the erratum](aeva_layout_erratum.md) and the [real-data evaluation](real_data_evaluation.md).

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
  solved by LDLT. The iteration converges when both the rotation and translation
  steps fall below their tolerances, or when the cost decrease the Gauss–Newton
  model predicts for the step, `bᵀH⁻¹b`, is at most `relative_cost_tolerance`
  (default 1e-6, 0 disables it) times the current weighted cost; the step is
  applied in both cases. It also stops without convergence when there are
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


## Follow-up: plain kNN fast path

Phase timing on the Boreas fixture showed the k = 20 covariance searches taking
120–160 ms of a roughly 270 ms run. small_gicp's own k = 20 searches were
1.3–1.5× faster on the same clouds. Insertion comparisons on the scaled
`{value, exponent}` type dominated the kNN profile. kNN for k ≤ 64 now first runs
with plain `{index, double}` candidates ordered by (distance, index), written
straight into the workspace results. The first non-ordinary distance falls back
to the exact scaled search, so results are unchanged.

Two other attempts were measured and not kept:
- Querying in tree leaf order: only 3% faster.
- Eigen's closed-form 3×3 eigensolver: no reliable gain, and it carries an
  accuracy risk for near-degenerate covariances.

Same-binary harness against `4b2aba8` (`benchmarks/kdtree_plainknn_compare.cpp`,
full-output equality for every query), selected rows:

| Dataset | Queries | Operation | `4b2aba8` ms | Current ms | Ratio | Ranges |
|---|---:|---|---:|---:|---:|---|
| volume | 1000 | build | 191.491 | 192.372 | 0.995× | 190.20–194.90 / 189.97–194.18 |
| volume | 1000 | nearest | 0.518 | 0.527 | 0.982× | 0.45–1.23 / 0.45–0.82 |
| volume | 1000 | knn1 | 0.498 | 0.440 | 1.132× | 0.43–0.55 / 0.37–0.49 |
| volume | 1000 | knn10 | 2.744 | 2.368 | 1.159× | 2.36–3.32 / 2.25–3.03 |
| volume | 1000 | knn17 | 4.503 | 3.430 | 1.313× | 3.81–5.12 / 3.02–4.95 |
| volume | 1000 | knn64 | 13.649 | 11.919 | 1.145× | 12.44–13.93 / 11.72–12.48 |
| thin | 1000 | build | 140.891 | 141.446 | 0.996× | 139.09–141.86 / 139.99–142.43 |
| thin | 1000 | nearest | 0.679 | 0.698 | 0.974× | 0.61–1.57 / 0.65–1.23 |
| thin | 1000 | knn1 | 0.652 | 0.628 | 1.038× | 0.59–0.70 / 0.58–0.64 |
| thin | 1000 | knn10 | 1.376 | 1.246 | 1.105× | 1.29–1.69 / 1.17–1.44 |
| thin | 1000 | knn17 | 1.762 | 1.567 | 1.125× | 1.73–1.86 / 1.49–1.67 |
| thin | 1000 | knn64 | 7.362 | 6.588 | 1.118× | 6.76–7.60 / 6.00–6.93 |
| duplicates | 1000 | build | 165.178 | 163.426 | 1.011× | 164.90–167.10 / 161.14–166.20 |
| duplicates | 1000 | nearest | 0.239 | 0.243 | 0.983× | 0.22–0.26 / 0.23–0.28 |
| duplicates | 1000 | knn1 | 0.260 | 0.217 | 1.196× | 0.24–0.27 / 0.20–0.22 |
| duplicates | 1000 | knn10 | 0.385 | 0.319 | 1.207× | 0.38–0.40 / 0.30–0.35 |
| duplicates | 1000 | knn17 | 0.537 | 0.444 | 1.210× | 0.49–0.77 / 0.39–0.55 |
| duplicates | 1000 | knn64 | 1.810 | 1.502 | 1.206× | 1.71–2.21 / 1.37–1.86 |
| Boreas autumn | 10000 | build | 30.362 | 30.274 | 1.003× | 30.32–30.89 / 30.09–31.69 |
| Boreas autumn | 10000 | nearest | 8.422 | 8.132 | 1.036× | 7.40–9.22 / 7.57–10.12 |
| Boreas autumn | 10000 | knn1 | 7.542 | 7.264 | 1.038× | 7.01–8.71 / 6.51–8.04 |
| Boreas autumn | 10000 | knn10 | 23.037 | 20.808 | 1.107× | 18.71–26.12 / 16.10–23.39 |
| Boreas autumn | 10000 | knn17 | 26.237 | 27.151 | 0.966× | 23.73–33.85 / 21.69–30.04 |
| Boreas autumn | 10000 | knn64 | 84.627 | 75.323 | 1.124× | 82.09–112.43 / 73.41–88.30 |
| Boreas Aeva | 10000 | build | 14.899 | 14.981 | 0.995× | 14.87–15.22 / 14.97–15.26 |
| Boreas Aeva | 10000 | nearest | 6.484 | 6.402 | 1.013× | 5.50–7.75 / 5.73–8.17 |
| Boreas Aeva | 10000 | knn1 | 5.985 | 5.358 | 1.117× | 5.13–6.25 / 5.01–6.49 |
| Boreas Aeva | 10000 | knn10 | 21.563 | 18.407 | 1.171× | 19.97–23.63 / 16.73–20.16 |
| Boreas Aeva | 10000 | knn17 | 25.117 | 22.200 | 1.131× | 24.44–25.63 / 21.27–28.12 |
| Boreas Aeva | 10000 | knn64 | 87.420 | 78.928 | 1.108× | 86.10–97.19 / 77.04–88.34 |

kNN improves 1.04–1.31× across datasets and k (Boreas k17 0.97× with overlapping
ranges). Construction, nearest and radius rows are unchanged within variation.

GICP rerun with the same harness and settings as above:

| Fixture | ApexCloud 1 thread ms | small_gicp 1 thread ms | ApexCloud / small_gicp | ApexCloud 4 threads ms | Iterations (ApexCloud / small_gicp) |
|---|---:|---:|---:|---:|---|
| synthetic (run with autumn) | 382.6 | 587.6 | 0.651× | 148.5 | 6 / 13 |
| autumn | 295.8 | 264.9 | 1.116× | 115.1 | 10 / 10 |
| synthetic (run with winter) | 380.1 | 498.5 | 0.763× | 151.8 | 6 / 13 |
| winter | 273.4 | 246.7 | 1.108× | 109.4 | 12 / 12 |
| synthetic (run with Aeva) | 371.1 | 617.5 | 0.601× | 140.7 | 6 / 13 |
| Aeva | 2920.7 | 2400.6 | 1.217× | 1183.7 | 64 / 64 |

On the real-scan fixtures, ApexCloud single-thread GICP is now 1.11× slower
than small_gicp on the autumn and winter scans (previously 1.18–1.22×) and
1.22× on Aeva. On the synthetic scene it is 1.3–1.6× faster, because it needs
6 iterations against small_gicp's 13. Accuracy is unchanged and identical to
small_gicp on the real scans. Evidence: `plainknn_*`, `gicp_v2_*` and
[environment](benchmarks/gicp_v2_environment.json); reproduce with
`python3 benchmarks/run_gicp_v2.py --work work --output results`.

## Follow-up: plain nearest

A plain-double `nearest` path and cheaper candidate insertion changed the
single-thread ratio to small_gicp, measured in the same process:
- Aeva: from 1.05–1.12 to 0.87–0.92 (now faster).
- Velodyne scans: from 1.06–1.13 to 1.00–1.13.

Poses and iteration counts are unchanged. [Report](kdtree_gap_followup.md).
