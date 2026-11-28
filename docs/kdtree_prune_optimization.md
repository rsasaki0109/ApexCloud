# KD-tree cell bounds, leaf rejection and candidate sets

This phase investigates the remaining exact-search gap to PCL (FLANN) and
small_gicp. `benchmarks/kdtree_prune_compare.cpp` embeds the KD-tree from
`ad4f851fd58e1d78536730aad16974f753551ea5`; only its namespace changes, so the
baseline and candidate run in one process with the same 16-point leaves, the
same owned double coordinates, the same splits and the same queries.
Construction is unchanged and is measured only as a drift control.

## Where the time went

A callgrind profile of 50,000 Boreas k10 queries on `ad4f851` measured about
10,800 instructions per query for roughly 6.6 visited leaves and 86 scanned
points. The scaled distance helper was not inlined (about 36 instructions per
point), every scanned point built a scaled candidate, `ScaledSquaredDistance`
tie comparisons expanded into three out-of-line `operator<` calls, and heap
extraction cost about 660 instructions per query. small_gicp's tree is not more
selective (it also prunes by the single split plane); it simply does less work
per scanned point and keeps a sorted fixed-size result.

## Changes

- **Leaf rejection.** Each leaf point first computes the ordinary-double square
  in the same arithmetic as the library metric. A value strictly beyond the
  current limit (k-th candidate, best nearest or radius) is rejected without
  building a scaled candidate. The limit is widened by `1+2^-48`, so a point is
  rejected only when its defined distance is certainly larger; equal distances
  always reach the exact `(distance, original index)` comparison.
- **Reuse of the computed square.** Accepted points reuse that value whenever
  it is the exact metric, instead of recomputing the distance.
- **Cell lower bounds.** Traversal tracks the per-axis offset from the query to
  the split planes bounding the far cell (as in incremental-distance KD search)
  and prunes by their summed squares rather than by one split plane. The bound
  is shrunk by `2^-40` so rounding, evaluation order or FMA contraction cannot
  lift it above any point inside; equality still visits the cell. Bounds below
  `2^-900` or above `2^1000` fall back to the previous scaled single-plane test.
- **Candidate sets.** `k <= 32` keeps an ascending array with insertion and
  in-order extraction; larger `k` keeps the previous max heap with one-sift
  replacement. Sorted `k=64` was measured and rejected: it improved Boreas
  (2.04×) but halved the 1,024-position duplicate case (0.50×) in a preliminary run.
- **Inline ordinary comparison.** Candidates with equal scale exponents compare
  value then index directly; other exponents use the scaled comparison.

## Extreme-coordinate fix found during this work

New lattice tests showed that the previous scaled fallback broke ties and ranks
at extreme scales: it divided by a non-power-of-two coordinate magnitude, so,
for example, unit distances at scale `2^-600` evaluated to `1` or
`0.99999999999999956` depending on the coordinates. The `ad4f851` tree fails
the new tests. The metric is now defined as the same summation order evaluated
with an unbounded exponent range. Ordinary arithmetic is used exactly when it is
that evaluation (every nonzero delta has magnitude at least `2^-511`, so every
square is normal, and the sum is finite); otherwise deltas are scaled by an exact
power of two, with exact halving for differences beyond `DBL_MAX`. Equal and
mirrored distances are now bit-identical at every scale, and the metric is
monotone in each `|delta|`, which octree box bounds and the KD fallback rely on.
Distances in the ordinary range, including every distance in the benchmark
fixtures, are unchanged. The previous subnormal-sum fast path is no longer used
for sums dominated by subnormal squares. Public `squared_distance` values can
still saturate to zero/infinity outside double range.

## Validation

Before timing, every query in every run must produce identical nearest, kNN
(`k=1,10,17,64`) and radius results from baseline and candidate, including exact
indices and squared-distance bits. The first 16 queries per dataset are also
checked against an independent exhaustive oracle. New library tests cover:

- integer lattices with three duplicates per position, split-plane and
  half-integer queries, leaves 1/2/16, `k` on both sides of the 32 threshold,
  boundary radii, and power-of-two scales `2^-600` through `2^600` (ordinary,
  near-bound fallback, underflow and overflow regimes);
- direct metric checks for equal and mirrored extreme-scale distances and for
  opposite `DBL_MAX` coordinates (exactly four times the one-sided square);
- randomized clouds at scales `2^-530` through `2^520` against an exhaustive
  oracle ordered by the defined metric.

The query/probe protocol is the one in [the kernel report](kdtree_kernel_optimization.md):
seed 7701, one quarter exact source points, the rest displaced by
`(0.013, 0.027, 0.039)`; synthetic seed 20261128; volume, thin and 1,024-position
duplicate scenarios; and the hash-pinned Boreas scan.

## Reproduce

```sh
cmake -S . -B work/build-release -DCMAKE_BUILD_TYPE=Release -DAPEXCLOUD_BUILD_BENCHMARKS=ON
cmake -S . -B work/build-pcl -DCMAKE_BUILD_TYPE=Release -DAPEXCLOUD_BUILD_BENCHMARKS=ON \
  -DAPEXCLOUD_BENCHMARK_PCL=ON -DAPEXCLOUD_SMALL_GICP_ROOT=work/ext/small_gicp
git worktree add work/base-ad4f851 ad4f851
cmake -S work/base-ad4f851 -B work/build-base-pcl -DCMAKE_BUILD_TYPE=Release \
  -DAPEXCLOUD_BUILD_BENCHMARKS=ON -DAPEXCLOUD_BENCHMARK_PCL=ON \
  -DAPEXCLOUD_SMALL_GICP_ROOT=work/ext/small_gicp
# build all three trees, then with no other load:
python3 benchmarks/run_kdtree_prune.py --work work --output results --rounds 3
python3 benchmarks/report_kdtree_leaf.py results/kdtree_prune_synthetic.csv \
  results/kdtree_prune_boreas.csv --candidate-label candidate --output summary.csv
```

`work/datasets/boreas` is produced by `benchmarks/fetch_lidar_sample.py`;
small_gicp is checked out at the commit recorded in the environment file.

## Results

All commands ran sequentially on a shared cloud VM (Intel Xeon @ 2.10 GHz,
4 vCPUs, Linux 6.18, GCC 13.3, Eigen 3.4.0, `-O3 -DNDEBUG`, no fast-math or
architecture flags, one benchmark thread, no affinity). **This is a different
host from the Core i5-1145G7 used by earlier reports**, so absolute times must
not be compared with earlier tables; every comparison below is within this run.
All 23 commands exited 0 with empty stderr. No hardware counters or memory use
were measured.

### Same-binary before/after: 1,000 queries

Seven query repeats and three construction repeats after one warmup; medians
and min–max ranges in milliseconds for the whole batch. Ratio is
baseline/candidate (above one is faster). Synthetic datasets have 1,000,000
points; Boreas has 213,346. All baseline/candidate outputs matched exactly.

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| volume | build | 445.138 | 417.911 | 1.065× | 413.006–492.179 | 410.084–450.964 |
| volume | nearest | 0.837 | 0.828 | 1.010× | 0.679–1.897 | 0.630–1.253 |
| volume | knn1 | 1.031 | 0.862 | 1.196× | 0.823–1.091 | 0.819–0.929 |
| volume | knn10 | 8.696 | 5.473 | 1.589× | 7.769–9.651 | 4.013–6.240 |
| volume | knn17 | 9.508 | 6.207 | 1.532× | 8.771–10.223 | 5.128–6.918 |
| volume | knn64 | 26.408 | 19.793 | 1.334× | 24.061–28.595 | 18.421–21.439 |
| volume | radius 0.5 m | 1.234 | 1.098 | 1.124× | 1.037–1.834 | 0.882–1.309 |
| thin | build | 327.205 | 324.836 | 1.007× | 299.063–330.258 | 303.092–326.943 |
| thin | nearest | 5.958 | 2.702 | 2.205× | 5.161–6.811 | 2.344–3.352 |
| thin | knn1 | 5.258 | 2.478 | 2.122× | 5.062–5.388 | 2.242–2.705 |
| thin | knn10 | 6.550 | 3.283 | 1.995× | 6.413–7.320 | 3.095–3.772 |
| thin | knn17 | 8.174 | 4.589 | 1.781× | 7.735–8.807 | 4.007–4.800 |
| thin | knn64 | 16.236 | 12.285 | 1.322× | 14.883–21.419 | 11.473–16.959 |
| thin | radius 0.5 m | 385.136 | 303.167 | 1.270× | 380.449–396.003 | 302.353–310.162 |
| duplicates | build | 460.467 | 420.857 | 1.094× | 425.816–524.140 | 406.862–443.266 |
| duplicates | nearest | 27.855 | 20.051 | 1.389× | 25.497–28.483 | 18.461–21.692 |
| duplicates | knn1 | 27.798 | 23.048 | 1.206× | 25.954–29.095 | 21.582–23.260 |
| duplicates | knn10 | 73.962 | 43.549 | 1.698× | 72.719–75.659 | 42.562–44.793 |
| duplicates | knn17 | 92.846 | 54.325 | 1.709× | 91.476–94.582 | 52.722–72.184 |
| duplicates | knn64 | 125.729 | 94.576 | 1.329× | 124.542–133.946 | 91.066–103.574 |
| duplicates | radius 0.5 m | 70.613 | 48.863 | 1.445× | 70.091–77.977 | 48.508–50.695 |
| Boreas | build | 45.299 | 45.440 | 0.997× | 45.070–45.853 | 44.786–47.214 |
| Boreas | nearest | 0.750 | 0.648 | 1.158× | 0.675–1.337 | 0.508–0.751 |
| Boreas | knn1 | 0.829 | 0.600 | 1.383× | 0.703–0.929 | 0.564–0.665 |
| Boreas | knn10 | 2.856 | 1.704 | 1.676× | 2.527–3.188 | 1.617–1.911 |
| Boreas | knn17 | 4.163 | 2.374 | 1.754× | 3.972–4.615 | 2.285–2.676 |
| Boreas | knn64 | 15.895 | 11.657 | 1.364× | 14.294–23.423 | 10.880–21.810 |
| Boreas | radius 0.5 m | 146.751 | 110.334 | 1.330× | 141.283–151.596 | 107.039–130.388 |

Construction code is unchanged; its 0.997–1.094× spread is timing drift on
this host. Volume nearest (1.010×, overlapping ranges) is **not** a measured
improvement. No row regressed in this run. Multi-neighbor queries show the
clearest gains: Boreas k10/k17 1.676×/1.754×, thin-cloud nearest 2.205×.

### Query-count sensitivity: 10,000 queries, radius 0

Same seed sequence extended to 10,000 probes; radius 0 m, so radius rows are a
different workload from the main run. Not pooled with the 1,000-query samples.

| Dataset | Operation | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---|---:|---:|---:|---|---|
| volume | build | 423.930 | 411.965 | 1.029× | 419.452–433.480 | 411.449–416.328 |
| volume | nearest | 12.360 | 10.726 | 1.152× | 10.853–13.568 | 9.062–11.259 |
| volume | knn1 | 13.135 | 11.302 | 1.162× | 11.658–13.802 | 9.591–11.591 |
| volume | knn10 | 63.664 | 38.418 | 1.657× | 57.713–84.891 | 33.762–50.667 |
| volume | knn17 | 85.892 | 49.804 | 1.725× | 78.488–110.137 | 44.731–61.917 |
| volume | knn64 | 226.180 | 171.263 | 1.321× | 221.712–252.282 | 169.764–197.975 |
| volume | radius 0 m | 9.947 | 8.913 | 1.116× | 8.036–11.328 | 7.253–10.158 |
| Boreas | build | 45.519 | 45.759 | 0.995× | 45.058–46.079 | 45.150–46.041 |
| Boreas | nearest | 8.879 | 7.587 | 1.170× | 7.590–9.709 | 6.532–8.484 |
| Boreas | knn1 | 9.257 | 7.577 | 1.222× | 7.372–10.370 | 6.831–8.195 |
| Boreas | knn10 | 28.437 | 18.534 | 1.534× | 26.912–30.069 | 16.517–20.667 |
| Boreas | knn17 | 44.412 | 26.096 | 1.702× | 43.029–45.087 | 24.240–27.037 |
| Boreas | knn64 | 149.299 | 114.685 | 1.302× | 145.245–152.229 | 109.469–149.848 |
| Boreas | radius 0 m | 5.033 | 4.289 | 1.173× | 4.040–5.307 | 3.848–4.882 |

### External Boreas adapter, baseline and current builds

`apexcloud_lidar_compare` was built from `ad4f851` and from the current tree with
the same PCL 1.14 and small_gicp `fa0cfc9` inputs. Three rounds alternate the two
binaries; each process reports a median of seven repeats after one warmup, and
the table gives the median of round medians. Every query passes the adapter's
independent exhaustive k10 check. PCL and small_gicp code is identical in both
builds, so their rows show host drift (here up to about ±10%).

10,000 probes (the adapter's sequential scan-order probes, not the seeded probes above):

| Library | Baseline-build ms | Current-build ms | Baseline / current | Per-round ranges |
|---|---:|---:|---:|---|
| ApexCloud convenience | 22.444 | 14.174 | 1.583× | 22.424–22.573 / 14.096–14.223 |
| ApexCloud reserved workspace | 22.123 | 13.650 | 1.621× | 22.062–22.871 / 13.649–13.884 |
| small_gicp (unchanged control) | 18.746 | 18.691 | 1.003× | 18.547–23.672 / 18.669–18.930 |
| PCL (unchanged control) | 16.470 | 16.496 | 0.998× | 16.209–17.467 / 16.357–19.084 |

The original 256-probe contract (sub-millisecond batches; noisier):

| Library | Baseline-build ms | Current-build ms | Baseline / current | Per-round ranges |
|---|---:|---:|---:|---|
| ApexCloud convenience | 0.669 | 0.337 | 1.987× | 0.633–0.906 / 0.315–0.382 |
| ApexCloud reserved workspace | 0.618 | 0.310 | 1.992× | 0.584–0.891 / 0.308–0.460 |
| small_gicp (unchanged control) | 0.560 | 0.548 | 1.021× | 0.534–0.583 / 0.535–0.573 |
| PCL (unchanged control) | 0.375 | 0.418 | 0.899× | 0.366–0.380 / 0.382–0.497 |

On this host and fixture, current ApexCloud k10 search is faster than both
external libraries in both probe counts: 13.650 ms versus small_gicp 18.691 ms
and PCL 16.496 ms for 10,000 probes. Before this change the same host measured
22.123 ms, i.e. slower than both. Internal precision still differs (PCL searches
float coordinates; ApexCloud and small_gicp use double) and ApexCloud additionally
guarantees `(distance, index)` tie ordering. This is one scan on one host, not a
general ranking. Construction (`snapshot_build_plus_probe`) and voxel rows are
unchanged code; PCL construction remains faster than ApexCloud.

### Known-transform ICP, 100K points

Three alternating rounds of `apexcloud_small_gicp_icp_compare 100000 7`:
ApexCloud SVD end-to-end 267.479 → 253.159 ms
(1.057×, ranges 253.077–280.273 /
246.982–269.435). The unchanged small_gicp LM control moved
301.044 → 317.612 ms (0.948×), so the ApexCloud change is within
host drift and **no ICP speedup is claimed**. Both builds converge in four outer
iterations with fitness 1 and identical final NN RMSE (8.02e-15); accuracy checks
pass. The solvers still differ, as documented in [the small_gicp report](small_gicp_comparison.md).

### Allocations

`apexcloud_query_allocation_compare` on Boreas (k17, 1,000 queries, three repeats)
still reports zero C++ allocations for nearest and reserved `knn_into` with
Eigen's malloc guard active.

## Limitations

- One shared VM and one real scan; dynamic frequency, no pinning. Sub-millisecond
  batches vary substantially; ranges are retained.
- The four kernel changes are evaluated together; their individual
  contributions are not isolated except for the preliminary sorted-k64 rejection.
- Sorted candidate arrays favor small k. Duplicate-heavy data with k close to 32
  performs more insertion shifts than a heap would.
- Radius queries still allocate and sort their result vector.

Evidence: [synthetic](benchmarks/kdtree_prune_synthetic.csv),
[Boreas](benchmarks/kdtree_prune_boreas.csv),
[summary](benchmarks/kdtree_prune_summary.csv),
[10K volume](benchmarks/kdtree_prune_batch_volume.csv),
[10K Boreas](benchmarks/kdtree_prune_batch_boreas.csv),
[10K summary](benchmarks/kdtree_prune_batch_summary.csv),
[external and ICP rounds](benchmarks/) (`kdtree_prune_lidar_*`, `kdtree_prune_icp_*`),
[external summary](benchmarks/kdtree_prune_external_summary.csv),
[allocations](benchmarks/kdtree_prune_allocations_boreas.txt), and
[commands, environment, source/binary hashes and exit codes](benchmarks/kdtree_prune_environment.json).
