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


## Addendum: construction cost recovered

The volume construction cost above (0.916×) was investigated in the same paired
harness. An A/A build, with `9ab5b17` on both sides, showed no harness bias.
Swapping candidate headers isolated the cause:
- Value-only `nth_element` (without the index tie-break) was by itself 1.16×
  faster to construct on Boreas.
- The tie handling cost about 20%: float32 LiDAR coordinates often have exact
  ties at the median, so the counting and partition passes ran frequently.

Final construction (`fef6c45`, `b7a996d`):
- Medians are ordered by axis value only.
- The parent computes the left half's box once. It serves as the tie check, since
  copies of the median value can be split only if the left half reaches it, and it
  is then passed to the left child.
- When ties exist, a single partition of the left half finds the start of the equal
  run, and the boundary moves there if the left side keeps at least a quarter of the
  points. Otherwise the median split stays. That is valid because search never
  relies on tie layout.

A first box-hint version that still counted and partitioned both halves remained
5–13% slower than `9ab5b17` in the paired harness. A scratch three-way harness had
suggested otherwise, and the paired harness is used as the reference.

Re-run of the same `9ab5b17` paired harness on the final code (selected rows; all
rows are in the summaries):

| Dataset | Queries | Operation | `9ab5b17` ms | Current ms | Ratio | Ranges |
|---|---:|---|---:|---:|---:|---|
| volume | 1000 | build | 198.171 | 182.532 | 1.086× | 197.276–199.249 / 178.025–189.903 |
| volume | 1000 | knn10 | 2.339 | 2.397 | 0.976× | 2.254–3.159 / 2.311–3.206 |
| volume | 1000 | knn64 | 13.277 | 12.544 | 1.058× | 11.925–13.939 / 11.660–12.998 |
| volume | 1000 | radius 0.5 m | 0.798 | 0.783 | 1.019× | 0.644–0.867 / 0.676–0.805 |
| volume | 1000 | radius 0.5 m: radius() vs radius_into() | 0.749 | 0.770 | 0.973× | 0.633–0.801 / 0.659–0.780 |
| thin | 1000 | build | 149.776 | 139.496 | 1.074× | 149.144–150.104 / 139.369–140.701 |
| thin | 1000 | knn10 | 1.618 | 1.607 | 1.007× | 1.547–1.956 / 1.529–1.924 |
| thin | 1000 | knn64 | 7.220 | 6.793 | 1.063× | 6.969–7.467 / 6.711–7.041 |
| thin | 1000 | radius 0.5 m | 243.794 | 203.593 | 1.197× | 238.278–324.204 / 198.030–209.948 |
| thin | 1000 | radius 0.5 m: radius() vs radius_into() | 245.104 | 203.557 | 1.204× | 237.742–252.783 / 198.351–208.091 |
| duplicates | 1000 | build | 173.297 | 133.609 | 1.297× | 171.270–190.463 / 132.797–141.697 |
| duplicates | 1000 | knn10 | 3.665 | 0.475 | 7.719× | 3.636–3.723 / 0.389–0.502 |
| duplicates | 1000 | knn64 | 17.147 | 2.389 | 7.177× | 13.293–17.696 / 1.761–2.921 |
| duplicates | 1000 | radius 0.5 m | 55.018 | 19.301 | 2.851× | 54.305–55.857 / 18.788–20.160 |
| duplicates | 1000 | radius 0.5 m: radius() vs radius_into() | 47.156 | 18.305 | 2.576× | 43.172–54.740 / 14.244–26.193 |
| Boreas | 1000 | build | 35.087 | 31.377 | 1.118× | 32.855–44.016 / 28.957–50.520 |
| Boreas | 1000 | knn10 | 1.731 | 1.739 | 0.995× | 1.631–1.994 / 1.653–1.905 |
| Boreas | 1000 | knn64 | 8.104 | 8.169 | 0.992× | 7.978–8.882 / 7.963–9.107 |
| Boreas | 1000 | radius 0.5 m | 90.632 | 78.314 | 1.157× | 87.612–98.634 / 76.212–79.129 |
| Boreas | 1000 | radius 0.5 m: radius() vs radius_into() | 89.299 | 76.652 | 1.165× | 87.682–93.580 / 74.329–80.505 |
| Boreas | 10000 | build | 31.073 | 29.209 | 1.064× | 31.056–31.327 / 28.565–29.317 |
| Boreas | 10000 | nearest | 6.286 | 7.581 | 0.829× | 4.523–7.895 / 4.745–11.055 |
| Boreas | 10000 | knn10 | 14.103 | 13.792 | 1.023× | 13.097–16.271 / 13.174–15.165 |
| Boreas | 10000 | knn64 | 74.989 | 74.768 | 1.003× | 72.718–81.238 / 73.700–81.125 |
| Boreas | 10000 | radius 0 m | 2.817 | 2.964 | 0.950× | 2.788–3.062 / 2.934–3.018 |
| Boreas | 10000 | radius 0 m: radius() vs radius_into() | 2.862 | 2.876 | 0.995× | 2.796–2.918 / 2.839–3.005 |
| duplicates | 10000 | build | 213.524 | 166.928 | 1.279× | 213.410–215.737 / 159.644–170.981 |
| duplicates | 10000 | nearest | 19.183 | 3.341 | 5.742× | 17.820–20.634 / 2.867–4.136 |
| duplicates | 10000 | knn10 | 48.915 | 6.986 | 7.002× | 44.081–61.392 / 5.235–11.822 |
| duplicates | 10000 | knn64 | 140.392 | 17.293 | 8.118× | 138.547–142.163 / 16.887–17.469 |
| duplicates | 10000 | radius 0 m | 54.822 | 42.143 | 1.301× | 52.685–70.402 / 38.246–49.949 |
| duplicates | 10000 | radius 0 m: radius() vs radius_into() | 68.822 | 49.776 | 1.383× | 62.105–74.486 / 44.489–52.113 |

Construction is now 1.06–1.30× faster than `9ab5b17` on every dataset, and the
duplicate and radius gains are retained. Other query rows are within variation.
Boreas 10K nearest measured 0.83× with heavily overlapping ranges
(4.5–7.9 ms versus 4.7–11.1 ms), which is not taken as a regression. The nanoflann rerun
([summary](benchmarks/nanoflann_hint_summary.csv)) shows ApexCloud construction
ahead on Boreas (leaf-10 nanoflann), volume, thin and duplicates (0.95–1.55×). k64
favors ApexCloud on Boreas, volume and thin (1.13–1.51×). Duplicate queries are
2–26× faster. Boreas radius is within about 8%, and nanoflann still leads volume
and thin small-k by up to about 18%.
Evidence: `kdtree_hint_*` and `nanoflann_hint_*` files and
[environment](benchmarks/kdtree_hint_environment.json).
