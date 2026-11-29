# KD search root bounding-box bound

The [nanoflann comparison](nanoflann_comparison.md) showed ApexCloud about 2×
slower than nanoflann for small-k queries on the million-point thin cloud.
That cloud spans 200 m in x but only about 0.02 m in y and 2e-4 m in z, while
displaced probes are offset by 0.027 m in y and 0.039 m in z. The tree never
splits y or z, so the cell bounds of
[the previous phase](kdtree_prune_optimization.md) could not see those offsets.

## Change

Construction keeps the bounding box of all points, which the root node already
computes for axis selection, so no extra pass is needed. Each nearest, kNN and
radius query starts its per-axis cell offsets at the query's distance to that
box (zero inside it) instead of zero. Every point lies in the box, so each offset
is no larger than the point's own delta on that axis. A split inside the box can
only replace an offset with a larger one. Overflowing offsets
take the existing scaled single-plane fallback. Results, tie order and the tree
layout are unchanged.

A second candidate also stored each left child's real maximum on the split axis
(nanoflann-style child extents). In a scratch three-way run it gave no query gain
on Boreas, volume, thin or duplicate data and slowed construction by 3–10%, so it
was rejected and is not part of this change.

## Tests

New tests use a thin slab cloud with duplicate points. Queries lie outside the
box on one, two or three axes, including offsets of 1e200, ±1e300 and ±DBL_MAX
whose squares or differences overflow, plus a tiny -1e-300 offset. They run with
leaves 1 and 16, k=1/5/32/33/64 and radius, against an exhaustive oracle that uses
the library metric. All 12 suites pass in Release, ASan/UBSan, TSan, Eigen 5.0.0,
GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.

## Same-binary before/after

`benchmarks/kdtree_bounds_compare.cpp` embeds the tree from `30bf5d4` (namespace
change only) and checks every query's complete output for exact equality with the
current tree. The first 16 probes per dataset are also checked against an
exhaustive oracle. Protocol, probes and datasets match the previous phase:
seven query repeats, three construction repeats, one warmup, alternating order,
shared cloud Xeon VM, GCC 13.3 `-O3 -DNDEBUG`.

### 1,000 queries

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| volume | build | 313.880 | 317.826 | 0.988× | 313.022–339.106 | 317.341–326.024 |
| volume | nearest | 0.475 | 0.464 | 1.025× | 0.401–1.104 | 0.411–0.725 |
| volume | knn1 | 0.476 | 0.477 | 0.999× | 0.403–0.512 | 0.437–0.517 |
| volume | knn10 | 1.803 | 1.826 | 0.987× | 1.762–2.574 | 1.724–2.529 |
| volume | knn17 | 2.539 | 2.520 | 1.007× | 2.416–2.733 | 2.408–2.765 |
| volume | knn64 | 19.295 | 16.913 | 1.141× | 12.190–21.020 | 11.698–21.376 |
| volume | radius 0.5 m | 0.886 | 0.868 | 1.020× | 0.798–1.815 | 0.803–1.068 |
| thin | build | 242.221 | 248.629 | 0.974× | 238.627–245.340 | 246.507–253.600 |
| thin | nearest | 1.830 | 0.823 | 2.225× | 1.716–2.843 | 0.661–1.414 |
| thin | knn1 | 1.816 | 0.801 | 2.266× | 1.738–1.846 | 0.760–0.907 |
| thin | knn10 | 2.378 | 1.539 | 1.546× | 2.330–2.622 | 1.463–1.805 |
| thin | knn17 | 2.721 | 1.905 | 1.428× | 2.688–3.263 | 1.807–2.007 |
| thin | knn64 | 9.051 | 7.929 | 1.141× | 8.595–9.497 | 7.684–8.377 |
| thin | radius 0.5 m | 248.821 | 252.433 | 0.986× | 245.902–252.542 | 246.004–268.943 |
| duplicates | build | 355.836 | 356.099 | 0.999× | 353.963–361.611 | 343.523–358.229 |
| duplicates | nearest | 15.507 | 15.192 | 1.021× | 11.475–18.987 | 11.083–17.460 |
| duplicates | knn1 | 14.945 | 13.589 | 1.100× | 11.988–15.980 | 12.063–16.173 |
| duplicates | knn10 | 34.327 | 34.388 | 0.998× | 31.843–35.302 | 32.059–35.003 |
| duplicates | knn17 | 44.450 | 44.128 | 1.007× | 42.836–56.900 | 42.756–82.300 |
| duplicates | knn64 | 75.804 | 75.220 | 1.008× | 72.498–77.413 | 71.411–105.790 |
| duplicates | radius 0.5 m | 40.591 | 40.843 | 0.994× | 39.622–45.511 | 39.482–53.043 |
| Boreas | build | 35.678 | 36.990 | 0.965× | 35.669–38.151 | 36.973–37.804 |
| Boreas | nearest | 0.492 | 0.463 | 1.062× | 0.382–0.931 | 0.374–0.863 |
| Boreas | knn1 | 0.444 | 0.443 | 1.002× | 0.406–0.480 | 0.407–0.476 |
| Boreas | knn10 | 1.246 | 1.271 | 0.981× | 1.208–1.443 | 1.189–1.411 |
| Boreas | knn17 | 1.768 | 1.736 | 1.019× | 1.732–1.975 | 1.717–1.877 |
| Boreas | knn64 | 8.440 | 8.589 | 0.983× | 8.257–9.252 | 8.174–8.744 |
| Boreas | radius 0.5 m | 87.331 | 87.058 | 1.003× | 85.514–90.509 | 84.656–94.771 |

### 10,000 queries, radius 0

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| Boreas | build | 36.058 | 36.787 | 0.980× | 34.932–36.337 | 36.674–38.303 |
| Boreas | nearest | 4.408 | 4.418 | 0.998× | 4.338–5.196 | 4.369–5.057 |
| Boreas | knn1 | 4.588 | 4.556 | 1.007× | 4.497–4.663 | 4.496–4.660 |
| Boreas | knn10 | 12.649 | 12.785 | 0.989× | 12.212–13.538 | 12.225–13.665 |
| Boreas | knn17 | 18.323 | 18.332 | 1.000× | 17.225–18.816 | 17.417–19.969 |
| Boreas | knn64 | 85.776 | 85.787 | 1.000× | 82.560–87.161 | 83.885–87.952 |
| Boreas | radius 0 m | 2.792 | 2.799 | 0.997× | 2.728–3.438 | 2.730–2.857 |
| thin | build | 248.632 | 254.732 | 0.976× | 244.390–272.846 | 250.788–257.704 |
| thin | nearest | 21.294 | 11.721 | 1.817× | 19.238–23.790 | 9.630–14.164 |
| thin | knn1 | 19.531 | 11.224 | 1.740× | 18.596–22.485 | 9.612–14.001 |
| thin | knn10 | 29.688 | 20.927 | 1.419× | 25.957–32.076 | 17.120–22.701 |
| thin | knn17 | 33.790 | 25.812 | 1.309× | 29.352–36.362 | 21.392–26.991 |
| thin | knn64 | 97.738 | 86.755 | 1.127× | 93.888–106.456 | 83.544–87.253 |
| thin | radius 0 m | 6.571 | 6.314 | 1.041× | 5.757–7.821 | 5.862–7.101 |

Thin-cloud nearest, k1, k10 and k17 improve by 1.31–2.27× in both batch sizes,
and k64 by about 1.13×. Boreas, volume and duplicate queries are unchanged
within run-to-run variation. Isolated rows such as volume k64 1.141× and
duplicates k1 1.100× have wide overlapping ranges and are not claimed.
Construction measures 1–3.5% slower for the candidate in every dataset, although
the construction code differs only by storing the root box. The cause is
unexplained (possibly code placement), and it is reported as a measured cost
rather than discounted. Zero C++ allocations remain for nearest and reserved kNN.

## nanoflann rerun with the current tree

The same nanoflann 2.0.2 adapter and validation as the
[comparison report](nanoflann_comparison.md) were run again. The run used 10,000
Boreas probes and 1,000 probes per synthetic dataset, with an exhaustive oracle
on every query. Ratio is nanoflann time / ApexCloud time; above 1 means
ApexCloud is faster.

| Workload | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time |
|---|---:|---:|---:|---:|
| Boreas build | 38.025 | 31.618 | 29.776 | 0.832×, 0.783× |
| Boreas 10K nearest | 7.475 | 8.401 | 8.248 | 1.124×, 1.103× |
| Boreas 10K kNN10 | 15.239 | 17.111 | 15.972 | 1.123×, 1.048× |
| Boreas 10K kNN17 | 21.726 | 24.467 | 22.797 | 1.126×, 1.049× |
| Boreas 10K kNN64 | 88.480 | 83.208 | 77.446 | 0.940×, 0.875× |
| Boreas 10K radius 0.5 m | 832.936 | 663.029 | 659.120 | 0.796×, 0.791× |
| Volume nearest | 0.687 | 0.580 | 0.598 | 0.844×, 0.870× |
| Volume kNN10 | 2.520 | 2.544 | 2.599 | 1.009×, 1.031× |
| Volume radius 0.5 m | 0.805 | 0.672 | 0.732 | 0.835×, 0.909× |
| Thin nearest | 0.657 | 0.620 | 0.640 | 0.944×, 0.975× |
| Thin kNN1 | 0.681 | 0.617 | 0.640 | 0.907×, 0.940× |
| Thin kNN10 | 1.347 | 1.273 | 1.319 | 0.945×, 0.979× |
| Thin kNN17 | 1.761 | 1.773 | 1.795 | 1.007×, 1.020× |
| Thin kNN64 | 7.372 | 6.251 | 6.187 | 0.848×, 0.839× |
| Duplicates nearest | 11.189 | 9.325 | 8.168 | 0.833×, 0.730× |
| Duplicates kNN17 | 46.464 | 12.636 | 10.455 | 0.272×, 0.225× |
| Duplicates kNN64 | 74.793 | 14.805 | 11.146 | 0.198×, 0.149× |

Thin-cloud small-k search moved from about 2× slower than nanoflann to within
about 10%: nearest 0.657 ms versus 0.620/0.640 ms (leaf 10/16), k10 1.347 versus
1.273/1.319 ms, and k17 slightly ahead. Construction, Boreas k64 and
radius, volume nearest and radius, thin k64 and duplicate-heavy queries still
favor nanoflann. Duplicate rows include ApexCloud's guaranteed index order among
equal distances. Absolute times drift between runs on this VM, so compare only
within a table.

Evidence: [1K samples](benchmarks/kdtree_bounds_synthetic.csv) and
[Boreas](benchmarks/kdtree_bounds_boreas.csv), [summary](benchmarks/kdtree_bounds_summary.csv),
[10K Boreas](benchmarks/kdtree_bounds_batch_boreas.csv), [10K thin](benchmarks/kdtree_bounds_batch_thin.csv),
[10K summary](benchmarks/kdtree_bounds_batch_summary.csv),
[allocations](benchmarks/kdtree_bounds_allocations_boreas.txt),
[nanoflann Boreas](benchmarks/nanoflann_bounds_boreas_q10000.csv),
[nanoflann synthetic](benchmarks/nanoflann_bounds_synthetic.csv),
[nanoflann summary](benchmarks/nanoflann_bounds_summary.csv), and
[commands, environment and hashes](benchmarks/kdtree_bounds_environment.json).
Reproduce with `python3 benchmarks/run_kdtree_bounds.py --work work --output results`
after building with `-DAPEXCLOUD_NANOFLANN_ROOT`.
