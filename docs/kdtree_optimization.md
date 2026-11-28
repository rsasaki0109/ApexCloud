# KD-tree split selection

The initial tree selected `axis = depth % 3`. The measured small_gicp comparison exposed poor pruning on the thin `skewed` cloud: at 1M points, 256 exact k10 queries took 15.848 ms in ApexCloud versus 0.501 ms in upstream small_gicp on this host. The input's Z scale is roughly 0.003 versus an XY extent 100, so every third cyclic split spent a tree level on a nearly constant coordinate.

The revised builder scans each occupied subtree's coordinate bounds and chooses its widest axis, then uses the existing deterministic median partition. This changes the partition geometry without changing the owned snapshot, exact search, tie ordering, or public API. Width comparisons reuse the portable scaled-distance representation, including finite coordinate extremes whose squared span overflows double. Distance calculations are unchanged so the before/after experiment isolates split selection.

The additional bounds scans add build work. Query savings and build cost must both be reported, especially for single-use indexes. This does not claim that one split heuristic dominates every point distribution or upstream implementation.

## Measurement provenance

The complete initial run is preserved in [small_gicp_baseline.csv](benchmarks/small_gicp_baseline.csv) and [its environment](benchmarks/small_gicp_baseline_environment.json). The exact initial header was also preserved outside the deliverable under `work/kdtree_baseline.hpp` during this session. The final adapter uses the same benchmark source, compiler flags, generated XYZ double inputs, 256 queries, 5 repeats and exhaustive correctness checks. See [small_gicp comparison](small_gicp_comparison.md) for upstream revision, sources, ownership and timing scope.

The host is shared and measurements are sequential warm-cache runs without CPU pinning; min/median/max are retained in CSV. Timing differences are observations for these executions, not a universal performance guarantee.

## Validation

Existing randomized full 3D exhaustive kNN/radius tests, ties, snapshot/copy lifetime, empty/nonfinite inputs, huge and tiny coordinate cases remain. New thin 4,096-point fixtures check 32 queries against independent exhaustive k10 and radius results. The tests verify observable results without asserting an internal tree layout.

Before/after figures are taken from the preserved baseline and final [small_gicp.csv](benchmarks/small_gicp.csv); the final runner records its completed status and exact arguments in [small_gicp_environment.json](benchmarks/small_gicp_environment.json).

<!-- MEASURED_RESULTS -->

## Recorded before/after results

Both completed runs use the same adapter source and `-O3 -DNDEBUG`, one thread, one warmup, five repeats, and 256 exact k10 queries. Times below are medians in milliseconds. Build includes the owned coordinate snapshot and one nearest probe; query timing excludes build.

| Points | Distribution | Build before | Build after | 256 queries before | 256 queries after |
|---:|---|---:|---:|---:|---:|
| 100,000 | uniform | 27.688 | 33.422 | 1.790 | 1.127 |
| 100,000 | skewed | 27.898 | 37.606 | 3.574 | 1.024 |
| 1,000,000 | uniform | 405.626 | 568.070 | 3.478 | 3.697 |
| 1,000,000 | skewed | 416.455 | 536.906 | 15.848 | 1.108 |

The 1M-point thin-cloud query batch changed from 15.848 to 1.108 ms, about 14.3× lower observed latency, while build time increased from 416.455 to 536.906 ms (+28.9%). This is a build/query tradeoff. The 1M uniform query batch instead changed from 3.478 to 3.697 ms (+6.3%), and its build increased by 40.0%. The measurements support a substantial improvement for this thin input, with regressions on other measured workloads.

The final upstream small_gicp 1M thin-cloud query median was 0.582 ms; the improved ApexCloud result remains slower in this test. CSV files retain min/max and the upstream control rows. The baseline and revised runs occurred at different times on the same shared host, so their differences include host variation as well as the code change. Every timed query was independently exhaustively checked before either timing run.

