# KD construction, coincident points, k64 and reusable radius

Follow-up to [the root-bounds phase](kdtree_root_bounds.md), addressing the four
remaining nanoflann gaps: construction, duplicate-heavy data, k64 and radius
queries. Every change keeps exact results, `(distance, original index)` tie order
and the extreme-coordinate metric.

## Changes

- **Construction on contiguous records.** Median selection partitions temporary
  32-byte `{x, y, z, index}` records instead of an index array into the coordinate
  matrix, so box scans and `nth_element` comparisons no longer go through an
  indirection. `(value, index)` is a total order, so medians, splits and leaf
  membership are unchanged. Peak construction memory is one record per point
  next to the final coordinates and indices.
- **Coincident leaves.** A subtree whose points all have identical coordinates
  (equal on every axis; +0 and -0 give equal distances) becomes one leaf sorted by
  original index. All its points share one distance. kNN takes them in index order
  and stops at the first tie that cannot enter the set. Nearest takes only the
  first point, and radius computes one distance for the whole leaf.
- **Sorted candidates up to k=64.** k ≤ 32 keeps element-wise insertion; 33 ≤ k
  ≤ 64 uses binary search plus one bulk shift; larger k keeps the heap. The strategy
  is chosen once per query. A first version tested `k` inside each insertion and
  slowed k10/k17 by 5–15% in the paired harness; dispatching per query removed
  that. Pure binary insertion for all k ≤ 64 slowed k10/k17 by 5–13% and was rejected.
- **`radius_into(q, r, workspace)`.** Sorted radius results go into reusable
  `QueryWorkspace` buffers. `radius()` now calls it with a temporary workspace. A
  counting `operator new` measured 0 allocations over 1,000 warm Boreas
  `radius_into` queries (radius 0.5 m), versus about 10.9 per `radius()` call.
- **One distance expression.** Leaf scans, the nearest seed and
  `wide_squared_distance` share `plain_square_sum`. Clang
  `-march=native -ffp-contract=fast` exposed a test oracle that computed distances
  in its own loop and was contracted differently. The oracle now uses the library
  metric, and all library paths now go through the same expression.

## Tests

New tests cover coincident leaves: 900 copies over five sites with shuffled
indices, ±0 coordinates, scattered points, leaves 1/4/16/64, k up to 1000 and
radius against an oracle, plus an all-identical cloud. Other new tests check that
`radius_into` matches `radius` across reused workspaces, empty results and invalid
inputs. All 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen
5.0.0, GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.

## Same-binary before/after against `8fa9d84`

`benchmarks/kdtree_build_compare.cpp` embeds the `8fa9d84` tree and checks every
query's complete output, including `radius_into`, for exact equality. Protocol
otherwise matches earlier phases. Rows labelled "baseline radius() vs radius_into()"
compare the old allocating API with the new reusable one.

### 1,000 queries

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| volume | build | 342.632 | 197.717 | 1.733× | 338.857–343.841 | 197.475–218.998 |
| volume | nearest | 0.639 | 0.659 | 0.970× | 0.496–1.230 | 0.514–0.841 |
| volume | knn1 | 0.644 | 0.622 | 1.035× | 0.485–0.708 | 0.506–0.710 |
| volume | knn10 | 2.693 | 2.460 | 1.095× | 2.499–3.277 | 2.427–3.209 |
| volume | knn17 | 3.590 | 3.630 | 0.989× | 3.420–3.821 | 3.385–4.197 |
| volume | knn64 | 14.671 | 13.477 | 1.089× | 13.769–15.561 | 11.759–14.064 |
| volume | radius 0.5 m | 0.824 | 0.804 | 1.026× | 0.670–1.295 | 0.685–0.868 |
| volume | radius 0.5 m: baseline radius() vs radius_into() | 0.804 | 0.784 | 1.026× | 0.674–0.824 | 0.616–0.826 |
| thin | build | 255.844 | 149.514 | 1.711× | 255.774–261.419 | 143.805–150.940 |
| thin | nearest | 0.879 | 0.862 | 1.020× | 0.772–1.725 | 0.810–1.363 |
| thin | knn1 | 0.843 | 0.853 | 0.988× | 0.790–0.879 | 0.778–0.883 |
| thin | knn10 | 1.563 | 1.608 | 0.972× | 1.533–1.884 | 1.560–1.923 |
| thin | knn17 | 2.086 | 2.090 | 0.998× | 1.938–2.143 | 1.982–2.172 |
| thin | knn64 | 8.814 | 7.426 | 1.187× | 8.464–9.180 | 7.097–7.725 |
| thin | radius 0.5 m | 253.517 | 243.288 | 1.042× | 251.889–255.156 | 242.579–245.242 |
| thin | radius 0.5 m: baseline radius() vs radius_into() | 258.843 | 240.578 | 1.076× | 254.933–300.244 | 236.245–278.988 |
| duplicates | build | 394.624 | 195.120 | 2.022× | 394.553–402.418 | 179.579–199.747 |
| duplicates | nearest | 15.105 | 2.490 | 6.065× | 14.249–16.524 | 1.531–2.881 |
| duplicates | knn1 | 13.103 | 2.235 | 5.863× | 12.628–14.498 | 1.653–2.441 |
| duplicates | knn10 | 35.527 | 4.680 | 7.591× | 32.957–44.446 | 3.455–6.005 |
| duplicates | knn17 | 43.277 | 6.534 | 6.624× | 41.491–45.789 | 5.473–7.978 |
| duplicates | knn64 | 81.758 | 12.620 | 6.479× | 78.300–86.597 | 11.351–13.430 |
| duplicates | radius 0.5 m | 39.984 | 42.339 | 0.944× | 39.323–41.181 | 40.983–43.646 |
| duplicates | radius 0.5 m: baseline radius() vs radius_into() | 40.522 | 41.250 | 0.982× | 39.722–41.280 | 40.737–42.107 |
| Boreas | build | 37.616 | 30.037 | 1.252× | 37.166–37.854 | 29.462–34.440 |
| Boreas | nearest | 0.634 | 0.587 | 1.080× | 0.444–1.016 | 0.428–0.793 |
| Boreas | knn1 | 0.593 | 0.585 | 1.013× | 0.481–0.657 | 0.501–0.658 |
| Boreas | knn10 | 1.513 | 1.496 | 1.011× | 1.466–1.721 | 1.483–1.779 |
| Boreas | knn17 | 2.087 | 2.117 | 0.985× | 2.005–2.206 | 2.088–2.208 |
| Boreas | knn64 | 9.269 | 8.020 | 1.156× | 8.868–9.832 | 7.499–8.454 |
| Boreas | radius 0.5 m | 92.494 | 87.933 | 1.052× | 90.401–99.495 | 86.252–113.432 |
| Boreas | radius 0.5 m: baseline radius() vs radius_into() | 92.351 | 84.536 | 1.092× | 90.507–94.356 | 83.717–95.039 |

### 10,000 queries, radius 0

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| Boreas | build | 35.344 | 29.504 | 1.198× | 35.167–36.545 | 29.230–30.275 |
| Boreas | nearest | 5.061 | 4.631 | 1.093× | 4.403–6.589 | 4.382–6.125 |
| Boreas | knn1 | 4.672 | 4.759 | 0.982× | 4.614–6.114 | 4.614–6.081 |
| Boreas | knn10 | 14.797 | 14.261 | 1.038× | 12.692–15.570 | 12.783–15.331 |
| Boreas | knn17 | 18.507 | 18.756 | 0.987× | 17.910–20.049 | 18.098–35.195 |
| Boreas | knn64 | 91.932 | 77.017 | 1.194× | 82.583–123.830 | 72.670–80.998 |
| Boreas | radius 0 m | 3.974 | 3.717 | 1.069× | 3.551–4.665 | 3.523–4.005 |
| Boreas | radius 0 m: baseline radius() vs radius_into() | 3.766 | 3.792 | 0.993× | 3.573–4.298 | 3.476–4.293 |
| duplicates | build | 447.087 | 188.901 | 2.367× | 377.378–549.962 | 187.428–203.764 |
| duplicates | nearest | 159.998 | 17.789 | 8.994× | 138.908–165.363 | 16.102–18.688 |
| duplicates | knn1 | 182.664 | 18.573 | 9.835× | 169.219–194.817 | 16.961–19.058 |
| duplicates | knn10 | 367.909 | 45.879 | 8.019× | 360.426–399.991 | 39.935–47.526 |
| duplicates | knn17 | 433.903 | 54.702 | 7.932× | 422.696–477.004 | 53.071–60.512 |
| duplicates | knn64 | 810.166 | 126.489 | 6.405× | 791.472–851.264 | 119.156–131.016 |
| duplicates | radius 0 m | 98.574 | 53.784 | 1.833× | 97.304–105.000 | 52.299–68.276 |
| duplicates | radius 0 m: baseline radius() vs radius_into() | 96.595 | 50.941 | 1.896× | 93.094–102.977 | 50.690–51.555 |

Construction is 1.20–1.25× faster on Boreas, 1.71–1.73× on the million-point
volume and thin clouds, and 2.0–2.4× on duplicates. Duplicate nearest and kNN are
5.9–9.8× faster. k64 is 1.09–1.19× faster on every dataset. Other query rows are
within run-to-run variation (0.97–1.10×, overlapping ranges). Duplicate radius
0.5 m measures 0.94–0.98×; its cost is dominated by emitting about 977 results
per query. `radius_into` gains are small for large outputs (up to 1.09×) and
1.9× for the duplicate radius-0 case. Zero C++ allocations remain for nearest and
reserved kNN.

## nanoflann 2.0.2 rerun

Same adapter and validation as [the comparison](nanoflann_comparison.md);
ApexCloud radius rows now use `radius_into`, matching nanoflann's reused vector.
Ratio is nanoflann time / ApexCloud time; above 1 means ApexCloud is faster.

| Workload | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time |
|---|---:|---:|---:|---:|
| Boreas build | 30.952 | 32.129 | 29.160 | 1.038×, 0.942× |
| Boreas 10K nearest | 8.500 | 8.539 | 7.543 | 1.005×, 0.887× |
| Boreas 10K knn10 | 17.175 | 19.886 | 17.929 | 1.158×, 1.044× |
| Boreas 10K knn64 | 83.082 | 93.856 | 88.513 | 1.130×, 1.065× |
| Boreas 10K radius 0.5 m | 827.366 | 689.065 | 667.751 | 0.833×, 0.807× |
| Volume build | 205.307 | 267.591 | 244.320 | 1.303×, 1.190× |
| Volume 1K nearest | 0.707 | 0.624 | 0.637 | 0.882×, 0.900× |
| Volume 1K knn10 | 2.706 | 2.755 | 2.766 | 1.018×, 1.022× |
| Volume 1K knn64 | 14.533 | 22.492 | 20.344 | 1.548×, 1.400× |
| Volume 1K radius 0.5 m | 0.974 | 0.803 | 0.775 | 0.824×, 0.796× |
| Thin build | 151.983 | 231.072 | 216.721 | 1.520×, 1.426× |
| Thin 1K nearest | 0.948 | 0.914 | 0.887 | 0.964×, 0.936× |
| Thin 1K knn10 | 1.680 | 1.713 | 1.782 | 1.020×, 1.061× |
| Thin 1K knn64 | 8.210 | 14.365 | 13.281 | 1.750×, 1.618× |
| Thin 1K radius 0.5 m | 244.995 | 304.825 | 292.327 | 1.244×, 1.193× |
| Duplicates build | 174.188 | 139.598 | 148.746 | 0.801×, 0.854× |
| Duplicates 1K nearest | 1.814 | 8.319 | 7.394 | 4.585×, 4.075× |
| Duplicates 1K knn10 | 3.704 | 7.478 | 6.803 | 2.019×, 1.837× |
| Duplicates 1K knn64 | 19.929 | 23.094 | 17.237 | 1.159×, 0.865× |
| Duplicates 1K radius 0.5 m | 41.071 | 27.570 | 20.894 | 0.671×, 0.509× |

ApexCloud now leads construction on volume and thin (1.19–1.49×) and matches it
on Boreas. It leads k64 on Boreas, volume and thin (1.07–1.75×), and duplicate
nearest/k1–k17 (1.5–4.6×), with deterministic tie order. It still trails radius
queries on Boreas, volume and duplicates (0.51–0.83×) and duplicate construction
(0.85×). Small-k results are close to parity either way on volume and thin. Times
are from one shared VM; compare only within a table.

Evidence: [1K samples](benchmarks/kdtree_build_synthetic.csv) and
[Boreas](benchmarks/kdtree_build_boreas.csv), [summary](benchmarks/kdtree_build_summary.csv),
[10K Boreas](benchmarks/kdtree_build_batch_boreas.csv), [10K duplicates](benchmarks/kdtree_build_batch_duplicates.csv),
[10K summary](benchmarks/kdtree_build_batch_summary.csv),
[allocations](benchmarks/kdtree_build_allocations_boreas.txt),
[nanoflann Boreas](benchmarks/nanoflann_build_boreas_q10000.csv),
[nanoflann synthetic](benchmarks/nanoflann_build_synthetic.csv),
[nanoflann summary](benchmarks/nanoflann_build_summary.csv), and
[commands, environment and hashes](benchmarks/kdtree_build_environment.json).
Reproduce with `python3 benchmarks/run_kdtree_build.py --work work --output results`.
