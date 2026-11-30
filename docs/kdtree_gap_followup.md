# Closing the remaining KD and GICP gaps

> **Erratum (Aeva):** the Aeva fixture used here was decoded with the wrong record
> layout, so its Aeva rows and Aeva-specific findings are withdrawn. See
> [the erratum](aeva_layout_erratum.md) and the [real-data evaluation](real_data_evaluation.md).

This round addressed three gaps left open by
[threads](kdtree_threads.md), [GICP](gicp.md) and [split rules](kdtree_split_rules.md):
- four-thread construction on a million points, where nanoflann was faster;
- single-thread GICP on real scans, where ApexCloud was about 1.1× slower than small_gicp;
- small-k kNN on the Aeva scan, where nanoflann was faster.

Query results are unchanged throughout: exact distances, ties ordered by
original index, and extreme-coordinate handling as before.

## Changes

- **Construction setup.** The construction records are filled, the root box is
  reduced and the final coordinate/index layout is copied in parallel chunks. A
  profile showed that this serial setup, mostly first-touch page faults on the
  32-byte records, cost about twice the root median selection. The records now
  use default-initialised storage, so pages are first touched inside the
  parallel fill.
- **Median selection on large ranges.** Ranges of at least 32,768 points select
  the median as follows:
  - Two pivots bracket the target rank in a fixed strided sample of 1,024 values.
  - Two in-place block partitions (16,384-record blocks, each partitioned on its
    own, then misplaced records swapped pairwise in block order) narrow the range.
  - `nth_element` finishes on the remainder.

  The block layout depends only on the range, never on the thread count, so the
  tree remains identical for any thread count. A range concentrated on one value
  ends the narrowing without the final selection. A range concentrated between
  the two pivots falls back to `nth_element`. Boxes and tie partitions of large
  ranges use the same blocks.
- **Plain `nearest`.** `nearest()` first runs a plain-double search, like the
  existing kNN path. At the first non-ordinary distance it reruns the exact
  scaled search.
- **Candidate insertion.** Linear insertion now compares distances strictly
  first, then moves past equal distances with larger indices in a separate
  (rare) pass. With that cost removed, linear insertion beat binary search plus
  a bulk shift for every k up to 64. The binary strategy has been removed, so
  k ≤ 64 uses a sorted array and larger k a heap.

## Rejected

- **Adaptive split rule.** This rule used midpoint only when a sampled median
  split cut the occupied span more unevenly than 16:1. Deciding after a real
  median selection made Aeva queries 1.08–1.15× faster but construction 1.5×
  slower. A cheap sampled decision removed the Aeva gain, and autumn k10 was
  slower in two runs. Median stays the default and midpoint stays opt-in.
- **Making midpoint the default.** Midpoint was faster on all three real scans
  in some runs, but 1.16–1.27× slower for k17/k64 on the uniform million-point
  volume.
- **Prefilled +∞ candidate sentinels** instead of size checks: no measurable gain.
- **Leaf sizes 6–32** for the GICP covariance kNN: differences within noise.

## Tests

A new block builds 110,000-point clouds that take the block-partition path:
- a dominant x value;
- sorted and reverse-sorted input;
- a cloud with only six distinct points;
- mixed scales of 2⁻⁶⁰⁰ and 2⁵⁰⁰.

Each is built with 1 and 4 threads and with both split rules. `nearest` and k40
must match the exhaustive oracle exactly. The existing threaded tests (90,000
points with ties, thread counts 1/2/3/4/0) and the extreme-scale oracle tests
also cover the new paths.

All 12 suites pass in Release, ASan/UBSan, TSan, Clang
`-march=native -ffp-contract=fast`, GCC `-march=native` FMA, and Eigen 5.0.0.

## Measurements

`benchmarks/run_gap_round.py` compiles each harness twice from the same source
with the same command (`c++ -O3 -DNDEBUG -std=c++20`):
- against the baseline headers (`a8abdf6`, a git worktree);
- against the candidate (`67586de`).

It then runs baseline and candidate binaries alternately for two rounds. Each
harness validates its own output before timing:
- thread-count equivalence;
- bit-identical distances against nanoflann, plus the exhaustive oracle;
- recovery of a known transform for GICP.

nanoflann 2.0.2 and small_gicp `fa0cfc9` are benchmark-only checkouts. The host
is a shared 4-vCPU VM. Unchanged competitor code varied by up to 1.25× between
processes. Therefore the ratio to the competitor measured **in the same process**
is the primary like-for-like figure below; absolute times are medians over both
rounds.

### Threaded construction (million uniform points)

| Threads | ApexCloud before ms | ApexCloud after ms | nanoflann (same runs, after) ms | ApexCloud / nanoflann before → after |
|---:|---:|---:|---:|---|
| 1 | 232.1 | 215.6 | 269.9 | 0.91 → 0.80 |
| 2 | 151.2 | 129.0 | 140.7 | 1.05 → 0.92 |
| 4 | 116.2 | 84.6 | 88.3 | 1.23 → 0.96 |

On the Boreas autumn scan, four-thread construction is 15.2 ms versus 24.2 ms
for nanoflann (0.62 → 0.63). Batch queries are unchanged or faster. The
million-point four-thread gap is closed in these runs.

### GICP, single thread, versus small_gicp in the same process

| Scan (resampled, known transform) | Before (two rounds) | After (two rounds) |
|---|---|---|
| Autumn Velodyne | 1.098, 1.133 | 1.068, 1.000 |
| Winter Velodyne | 1.092, 1.059 | 1.064, 1.126 |
| Aeva FMCW | 1.115, 1.045 | 0.865, 0.923 |
| Synthetic walls/cylinder | 0.69–0.80 | 0.71–0.74 |

Values are ApexCloud time / small_gicp time. Poses and iteration counts are
unchanged.
- **Aeva:** ApexCloud is now faster than small_gicp.
- **Velodyne:** the gap narrowed to 1.00–1.13 but is not consistently closed.

A profile of the autumn case puts the remaining difference in the 20-neighbour
covariance search. The same tree searched without tie ordering and ordinary-range
checks ran in about 84 ms versus 110–115 ms. About half of that overhead is index
tie ordering, which the exact contract requires.

### nanoflann, same process (ApexCloud / nanoflann leaf 16, before → after)

| Input | nearest | k10 | k64 | radius |
|---|---|---|---|---|
| Aeva, median rule | 1.21 → 0.95 | 1.24 → 1.29 | 1.21 → 1.16 | 1.01 → 1.07 |
| Aeva, midpoint rule | 1.07 → 0.88 | 1.11 → 1.16 | 1.05 → 0.96 | 1.04 → 1.10 |
| Autumn Velodyne | 1.02 → 1.01 | 0.92 → 0.88 | 0.90 → 0.64 | 1.08 → 1.00 |
| Winter Velodyne | 1.28 → 0.97 | 1.01 → 1.03 | 1.07 → 0.72 | 1.05 → 1.02 |
| Uniform 1M | 1.32 → 1.13 | 0.96 → 0.92 | 0.63 → 0.52 | 1.76 → 1.27 |
| Thin 1M | 1.24 → 1.10 | 1.06 → 0.90 | 0.59 → 0.35 | 0.77 → 0.65 |

On the duplicates cloud, k64 is 0.12 → 0.19, still about 5× faster than
nanoflann. Linear insertion costs more there than the removed binary insertion
did.

### Remaining gap

On the Aeva scan:
- **Closed:** nearest and k64 (with the midpoint rule).
- **Still open:** k10, which remains 1.16× (midpoint) to 1.29× (median) slower
  than nanoflann in these runs.

The visit counts explain it. With the median rule, far-return queries examine
about 140 points per k10 query versus 59 with midpoint. Midpoint instead deepens
the tree for near queries (average depth 23 versus 13). No per-node rule tried so
far gets both benefits without costing construction or other inputs.

Evidence: [raw CSVs, stderr and environment](benchmarks/gap_round/) and the
[summary](benchmarks/gap_round/gap_round_summary.csv). Reproduce with:

```
python3 benchmarks/run_gap_round.py --work work --output results-gap
python3 benchmarks/report_gap_round.py results-gap --csv results-gap/summary.csv
```

## Second round: unchecked plain search on lattice coordinates

The profile above put most of the remaining cost in the per-candidate
ordinary-range checks and index tie ordering. The checks can be removed safely
for a common class of inputs:
- If a coordinate is zero or has magnitude in [2⁻⁴⁵⁹, 2⁵⁰⁰], it is a multiple of
  2⁻⁵¹¹.
- A nonzero difference of two such values is therefore at least 2⁻⁵¹¹, also after
  rounding, and at most 2⁵⁰¹.
- So every squared distance between them is finite and ordinary.

Construction records whether every tree coordinate satisfies this. For a query
that does too, `nearest`, kNN (k ≤ 64) and radius run the plain search without:
- the per-candidate checks;
- the rejection slack;
- the fallback rerun.

Ordinary LiDAR coordinates and every float cloud qualify. Any other point or
query keeps the checked path, so results are unchanged.

Tests:
- A lattice cloud with values at ±2⁻⁴⁵⁹, ±2⁵⁰⁰, near-equal neighbours and zeros
  is compared against the oracle for nearest, k = 1/7/64/65 and radius.
- A cloud with one off-lattice point is checked the same way, including queries
  whose delta to that point is 2⁻⁵²².
- So are off-lattice queries.
- Forcing the unchecked path in a mutated build makes the suite fail.
- All 12 suites pass in all seven configurations.

Recorded runs (same runner, `--only gicp nanoflann`) compared baseline `ed6384e`
with candidate `9ccfa0c` over two alternating rounds. Ratios are measured in the
same process.

| ApexCloud / nanoflann leaf 16 | k10 | k17 | k64 | nearest |
|---|---|---|---|---|
| Aeva, median rule | 1.07 → 1.00 | 1.10 → 1.05 | 1.13 → 1.03 | 0.59 → 0.62 |
| Aeva, midpoint rule | 0.99 → 0.95 | 1.07 → 0.98 | 1.00 → 0.93 | 0.74 → 0.69 |
| Autumn Velodyne | 0.92 → 0.87 | 0.89 → 0.81 | 0.78 → 0.74 | 0.82 → 0.79 |
| Winter Velodyne | 1.09 → 1.00 | 1.02 → 0.95 | 0.89 → 0.97 | 0.84 → 0.87 |

| ApexCloud GICP / small_gicp GICP (single thread, two rounds) | Before | After |
|---|---|---|
| Autumn Velodyne | 1.142, 1.012 | 0.984, 0.997 |
| Winter Velodyne | 1.285, 0.983 | 1.006, 0.949 |
| Aeva | 0.951, 0.980 | 0.973, 0.907 |

What this means:
- **GICP:** single-thread GICP is now level with or faster than small_gicp on all
  three real scans (0.91–1.01).
- **Aeva kNN:** with the default median rule, k10 is at parity with nanoflann
  (1.00) and k17/k64 are within 5%. With the midpoint rule, every Aeva kNN size is
  faster than nanoflann.
- **Uniform synthetic volume:** nearest, k1, k10 and radius remain 1.07–1.23×
  slower than nanoflann, as before this round.

Evidence: [raw CSVs, stderr and environment](benchmarks/gap_round2/) and the
[summary](benchmarks/gap_round2/gap_round2_summary.csv). Reproduce with:

```
python3 benchmarks/run_gap_round.py --work work --output results-gap2 --baseline ed6384e --only gicp nanoflann
```
