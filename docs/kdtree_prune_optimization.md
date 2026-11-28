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
