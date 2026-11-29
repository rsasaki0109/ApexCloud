# KD radius output and tie-aware median splits

Follow-up to [the construction/coincident-points phase](kdtree_build_optimization.md),
targeting the two remaining nanoflann gaps: radius queries and duplicate-heavy
construction. Results, `(distance, original index)` tie order and the extreme-scale
metric are unchanged.

## Changes

- **Direct ordinary radius results.** Profiling 300 Boreas radius-0.5 m queries
  attributed about 75% of the work to the tree walk, which built 24-byte scaled
  candidates for every returned point, and about 25% to sorting them with the
  scaled comparator. When the squared radius is ordinary, `radius_into` now writes
  `{index, distance}` directly and sorts by `(double distance, index)`, which is the
  same order for exponent-0 distances. The first non-ordinary distance aborts that
  pass, and the exact scaled search reruns, so extreme coordinates keep the previous path.
- **Tie-aware median split.** Median selection now compares axis values only and
  is followed by a read-only count of values equal to the median. If there are
  ties, the boundary moves to the edge of the equal-value run when both sides keep
  at least a quarter of the points. Otherwise the run is split by original index as
  before, so depth stays logarithmic. On tie-free data the split is unchanged. Copies
  of one coordinate now stay in one subtree and become a single coincident leaf
  instead of being fragmented across many.
- Two rejected attempts:
  - Always partitioning both halves around the median made construction 4–7% slower
    on every dataset.
  - A custom three-way quickselect made Boreas, volume and thin construction
    1.36–1.58× slower, because it swaps many more records than `nth_element`.

## Tests

New tests use clouds where 10%, 30%, 60% or 95% of points share the split-axis
value. This exercises runs placed left, placed right, and split by index, with
leaves 1/8/16, k across the candidate-set thresholds, and radius queries through
`radius_into`, all against an oracle using the library metric. All 12 suites pass
in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen 5.0.0, GCC and Clang
`-march=native -ffp-contract=fast`, and the PCL/small_gicp build.

## Same-binary before/after against `9ab5b17`

`benchmarks/kdtree_ties_compare.cpp` embeds the `9ab5b17` tree and checks every
query's full output, including `radius_into`, for exact equality.

### 1,000 queries

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| volume | build | 193.216 | 210.865 | 0.916× | 187.411–195.774 | 201.178–221.119 |
| volume | nearest | 0.648 | 0.653 | 0.993× | 0.635–1.161 | 0.616–1.029 |
| volume | knn1 | 0.670 | 0.661 | 1.013× | 0.608–0.761 | 0.608–0.753 |
| volume | knn10 | 2.034 | 1.959 | 1.038× | 1.835–3.711 | 1.895–3.709 |
| volume | knn17 | 2.696 | 2.736 | 0.985× | 2.638–2.982 | 2.623–3.283 |
| volume | knn64 | 11.862 | 11.641 | 1.019× | 10.742–12.941 | 10.837–13.199 |
| volume | radius 0.5 m | 0.577 | 0.577 | 1.000× | 0.496–0.624 | 0.499–0.652 |
| volume | radius 0.5 m: baseline radius() vs radius_into() | 0.607 | 0.562 | 1.080× | 0.495–0.625 | 0.529–0.615 |
| thin | build | 138.262 | 141.634 | 0.976× | 138.158–138.756 | 141.216–148.753 |
| thin | nearest | 0.717 | 0.706 | 1.016× | 0.605–1.596 | 0.604–1.334 |
| thin | knn1 | 0.644 | 0.675 | 0.954× | 0.593–0.717 | 0.579–0.678 |
| thin | knn10 | 1.348 | 1.321 | 1.020× | 1.280–1.624 | 1.273–1.528 |
| thin | knn17 | 1.739 | 1.729 | 1.006× | 1.709–1.858 | 1.667–1.835 |
| thin | knn64 | 6.342 | 6.307 | 1.006× | 6.310–6.580 | 6.244–6.490 |
| thin | radius 0.5 m | 237.274 | 202.654 | 1.171× | 236.345–238.891 | 201.198–205.969 |
| thin | radius 0.5 m: baseline radius() vs radius_into() | 237.624 | 199.430 | 1.192× | 235.296–245.506 | 198.239–237.854 |
| duplicates | build | 171.220 | 147.817 | 1.158× | 170.554–171.682 | 147.151–147.990 |
| duplicates | nearest | 1.301 | 0.282 | 4.621× | 1.250–1.456 | 0.215–0.323 |
| duplicates | knn1 | 1.388 | 0.295 | 4.710× | 1.317–1.428 | 0.233–0.347 |
| duplicates | knn10 | 3.569 | 0.481 | 7.419× | 3.505–3.626 | 0.375–0.484 |
| duplicates | knn17 | 5.738 | 0.560 | 10.255× | 5.655–5.814 | 0.494–0.646 |
| duplicates | knn64 | 13.045 | 1.931 | 6.754× | 12.862–13.255 | 1.824–2.155 |
| duplicates | radius 0.5 m | 43.556 | 14.986 | 2.906× | 43.282–43.980 | 14.612–15.242 |
| duplicates | radius 0.5 m: baseline radius() vs radius_into() | 43.756 | 14.683 | 2.980× | 43.363–44.137 | 14.324–14.769 |
| Boreas | build | 29.085 | 28.963 | 1.004× | 28.683–29.316 | 28.917–30.279 |
| Boreas | nearest | 0.673 | 0.675 | 0.998× | 0.537–1.123 | 0.619–1.014 |
| Boreas | knn1 | 0.652 | 0.642 | 1.016× | 0.601–1.216 | 0.615–0.700 |
| Boreas | knn10 | 1.803 | 1.789 | 1.007× | 1.681–1.909 | 1.703–1.971 |
| Boreas | knn17 | 2.580 | 2.622 | 0.984× | 2.522–2.621 | 2.539–2.738 |
| Boreas | knn64 | 10.052 | 10.303 | 0.976× | 9.736–10.459 | 8.841–10.677 |
| Boreas | radius 0.5 m | 84.541 | 74.196 | 1.139× | 83.239–103.528 | 73.511–94.666 |
| Boreas | radius 0.5 m: baseline radius() vs radius_into() | 84.493 | 72.787 | 1.161× | 83.412–85.201 | 71.769–73.329 |

### 10,000 queries, radius 0

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| Boreas | build | 29.903 | 29.957 | 0.998× | 29.899–29.973 | 29.800–30.105 |
| Boreas | nearest | 7.299 | 7.212 | 1.012× | 5.524–7.637 | 5.662–7.477 |
| Boreas | knn1 | 6.614 | 6.382 | 1.036× | 5.521–7.512 | 5.329–14.401 |
| Boreas | knn10 | 20.273 | 20.373 | 0.995× | 14.141–23.392 | 13.745–23.394 |
| Boreas | knn17 | 21.097 | 20.767 | 1.016× | 19.396–21.431 | 19.045–21.023 |
| Boreas | knn64 | 75.831 | 75.968 | 0.998× | 74.357–76.374 | 74.773–76.571 |
| Boreas | radius 0 m | 3.190 | 3.038 | 1.050× | 2.751–3.870 | 2.886–3.274 |
| Boreas | radius 0 m: baseline radius() vs radius_into() | 2.867 | 2.994 | 0.958× | 2.812–3.158 | 2.863–3.064 |
| duplicates | build | 173.167 | 150.652 | 1.149× | 172.150–175.148 | 150.180–155.324 |
| duplicates | nearest | 13.062 | 2.441 | 5.350× | 12.864–13.163 | 2.143–2.474 |
| duplicates | knn1 | 13.924 | 2.702 | 5.153× | 13.637–13.967 | 2.325–2.734 |
| duplicates | knn10 | 36.152 | 4.125 | 8.763× | 35.774–36.409 | 3.657–4.418 |
| duplicates | knn17 | 58.549 | 5.494 | 10.657× | 58.294–59.099 | 5.263–5.638 |
| duplicates | knn64 | 137.589 | 18.853 | 7.298× | 136.576–144.709 | 18.537–21.006 |
| duplicates | radius 0 m | 51.908 | 38.616 | 1.344× | 51.112–52.818 | 37.881–38.750 |
| duplicates | radius 0 m: baseline radius() vs radius_into() | 52.082 | 37.325 | 1.395× | 51.088–52.463 | 36.849–37.554 |

Radius queries are 1.14–1.19× faster on Boreas and the thin cloud and 2.9×
faster on duplicates. Duplicate nearest/kNN improve a further 4.6–10.7×, and
duplicate construction 1.15×. Boreas and thin construction are unchanged within
about 2.5%. **Volume construction is 0.916× (193.2 → 210.9 ms, non-overlapping
ranges)**: the extra read-only tie check is a measured cost on tie-free data,
accepted here for the duplicate-data gains. Other query rows are within
variation. Zero C++ allocations remain for nearest and reserved kNN.

## nanoflann 2.0.2 rerun

| Workload | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time |
|---|---:|---:|---:|---:|
| Boreas build | 34.190 | 34.629 | 32.676 | 1.013×, 0.956× |
| Boreas 10K nearest | 11.702 | 11.763 | 11.677 | 1.005×, 0.998× |
| Boreas 10K knn10 | 17.519 | 19.557 | 17.400 | 1.116×, 0.993× |
| Boreas 10K knn64 | 85.780 | 106.860 | 95.709 | 1.246×, 1.116× |
| Boreas 10K radius 0.5 m | 731.069 | 723.653 | 711.737 | 0.990×, 0.974× |
| Volume build | 222.381 | 291.021 | 273.433 | 1.309×, 1.230× |
| Volume 1K nearest | 0.546 | 0.467 | 0.482 | 0.854×, 0.882× |
| Volume 1K knn10 | 3.265 | 2.924 | 2.700 | 0.896×, 0.827× |
| Volume 1K knn64 | 13.719 | 19.363 | 17.784 | 1.411×, 1.296× |
| Volume 1K radius 0.5 m | 0.735 | 0.560 | 0.560 | 0.762×, 0.762× |
| Thin build | 150.909 | 219.017 | 203.238 | 1.451×, 1.347× |
| Thin 1K nearest | 0.779 | 0.633 | 0.685 | 0.814×, 0.880× |
| Thin 1K knn10 | 1.465 | 1.363 | 1.364 | 0.931×, 0.931× |
| Thin 1K knn64 | 10.459 | 17.180 | 17.895 | 1.643×, 1.711× |
| Thin 1K radius 0.5 m | 200.425 | 300.486 | 275.737 | 1.499×, 1.376× |
| Duplicates build | 162.739 | 216.459 | 173.537 | 1.330×, 1.066× |
| Duplicates 1K nearest | 0.475 | 12.748 | 11.661 | 26.815×, 24.529× |
| Duplicates 1K knn10 | 0.747 | 17.130 | 15.339 | 22.920×, 20.524× |
| Duplicates 1K knn64 | 2.260 | 18.532 | 15.276 | 8.201×, 6.760× |
| Duplicates 1K radius 0.5 m | 14.582 | 31.164 | 29.025 | 2.137×, 1.991× |

Boreas radius is now at parity (0.97–0.99×), and duplicate construction favors
ApexCloud (1.07–1.36×). Duplicate queries are 2–30× faster with deterministic
tie order. Volume and thin construction and k64 favor ApexCloud. nanoflann still
leads volume radius and volume/thin small-k by roughly 7–20% in this run, and
Boreas nearest/k1/k10 range from 0.93× to 1.12× depending on nanoflann leaf size. Absolute times on this VM drift between runs.

Evidence: [1K samples](benchmarks/kdtree_ties_synthetic.csv), [Boreas](benchmarks/kdtree_ties_boreas.csv),
[summary](benchmarks/kdtree_ties_summary.csv), [10K Boreas](benchmarks/kdtree_ties_batch_boreas.csv),
[10K duplicates](benchmarks/kdtree_ties_batch_duplicates.csv), [10K summary](benchmarks/kdtree_ties_batch_summary.csv),
[allocations](benchmarks/kdtree_ties_allocations_boreas.txt),
[nanoflann Boreas](benchmarks/nanoflann_ties_boreas_q10000.csv), [nanoflann synthetic](benchmarks/nanoflann_ties_synthetic.csv),
[nanoflann summary](benchmarks/nanoflann_ties_summary.csv), and
[commands, environment and hashes](benchmarks/kdtree_ties_environment.json).
Reproduce with `python3 benchmarks/run_kdtree_ties.py --work work --output results`.
