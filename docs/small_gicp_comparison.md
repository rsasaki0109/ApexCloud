# small_gicp comparison

The optional adapters compile and run actual upstream small_gicp code. Core ApexCloud has no small_gicp dependency. Timings describe this shared host and these generated inputs; they do not establish a universal speed ranking.

Upstream revision: [`fa0cfc983417c044b6036f71dfa448038bb9c820`](https://github.com/koide3/small_gicp/tree/fa0cfc983417c044b6036f71dfa448038bb9c820). License: [MIT](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/LICENSE); its KD-tree header additionally retains nanoflann BSD attribution. External code stays in a separate checkout and is not copied into ApexCloud headers.

## Reproduce

```sh
git clone https://github.com/koide3/small_gicp.git /tmp/small_gicp
git -C /tmp/small_gicp checkout fa0cfc983417c044b6036f71dfa448038bb9c820
g++ -std=c++20 -O3 -DNDEBUG -Iinclude -I/tmp/small_gicp/include -I/usr/include/eigen3 benchmarks/small_gicp_compare.cpp -o /tmp/small_gicp_compare
g++ -std=c++20 -O3 -DNDEBUG -Iinclude -I/tmp/small_gicp/include -I/usr/include/eigen3 benchmarks/small_gicp_icp_compare.cpp -o /tmp/small_gicp_icp_compare
python3 benchmarks/run_small_gicp.py --binary /tmp/small_gicp_compare --upstream /tmp/small_gicp --queries 256
python3 benchmarks/run_small_gicp_icp.py --binary /tmp/small_gicp_icp_compare --upstream /tmp/small_gicp
```

Both are sequential C++ header-only paths requiring Eigen. No OpenMP, TBB, PCL, Python extension, or linked small_gicp helper library is used. Run the runners sequentially on an otherwise idle host for cleaner timings. Each kernel has one warmup and five measured repetitions, and reports minimum/median/maximum. Input generation and correctness checks are excluded; outputs are consumed.

## KD tree, voxel centroids, and normals

`small_gicp_compare.cpp` adapts small_gicp traits to the **same XYZ double Eigen 3×N matrix** used by ApexCloud. It does not use upstream's native point cloud, whose additional normal/covariance/color buffers would change the allocation workload. This measures small_gicp algorithms through its documented custom-cloud interface, rather than comparing default point types.

- Snapshot/index build includes a full XYZ copy and one nearest query for each implementation. ApexCloud owns its snapshot; the upstream safe wrapper owns an explicitly copied shared cloud. Upstream uses its default sequential builder/leaf capacity 20.
- Exact dynamic k10 queries exclude index construction. Every timed query is checked against an independent exhaustive scan of every input point, comparing all ten indices and distances. Query outputs follow each public API: ApexCloud returns an allocated vector; small_gicp writes caller-provided fixed buffers. Inputs use continuous deterministic random coordinates and do not exercise ambiguous duplicate-point ties.
- Voxel rows use leaf sizes 0.5 and 5, identical coordinates and floor-cell centroids. Every occupied cell, uniqueness, output count, and centroid is checked against an independent input accumulator. Native output order differs and is ignored. The generated coordinate range stays within upstream's documented signed 21-bit voxel range; overflow behavior is not equivalent outside it.
- Normal rows use k=20 and orientation toward the origin. Every output direction is compared with `1-abs(dot)<=1e-7`. End-to-end timing includes one XYZ snapshot, index construction and output allocation for both; ApexCloud also returns curvature and validity, while small_gicp returns normals. These are comparable normal-direction workloads with different extra outputs, not identical instruction paths. Normals run through 100K; 1M cases time KD/voxel only.

Raw [local covariance](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/include/small_gicp/util/normal_estimation.hpp) timings are excluded because upstream replaces eigenvalues with `(0.001,1,1)` for registration, while ApexCloud exposes population covariance. Treating these as equivalent covariance outputs would be incorrect.

Primary APIs inspected: [KD tree](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/include/small_gicp/ann/kdtree.hpp), [voxel sampling](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/include/small_gicp/util/downsampling.hpp), and [point-cloud traits](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/include/small_gicp/points/traits.hpp).

## Point-to-point registration

`small_gicp_icp_compare.cpp` measures the same nearest-neighbor point-to-point objective, with identity initialization, distance cutoff 1, at most 50 outer iterations, and translation/rotation tolerances 1e-7 (rotation in radians). The source is XYZ double uniform in `[-10,10]`, seed 42. The target is exactly the source transformed by angle 0.008 rad around normalized `(0.3,-0.4,0.5)` and translation `(0.02,0.03,-0.01)`.

ApexCloud uses SVD rigid fits; actual upstream [ICPFactor](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/include/small_gicp/factors/icp_factor.hpp), `SerialReduction`, and default [Levenberg–Marquardt](https://github.com/koide3/small_gicp/blob/fa0cfc983417c044b6036f71dfa448038bb9c820/include/small_gicp/registration/optimizer.hpp) optimize a 6D tangent update. Same numeric tolerances do not make their convergence tests identical. CSV explicitly records `algorithm_equivalent=false`, completed outer iterations, convergence, ground-truth translation/rotation error, final common nearest-neighbor RMSE/fitness, and known-pair RMSE. Upstream's zero-based iteration counter is converted to completed outer iterations; LM inner trials remain uncounted.

Every timed final transform must converge, have translation/rotation error below 1e-6, both RMSE values below 1e-6, and fitness 1. A common external metric evaluator recomputes final nearest neighbors outside the timer. Every final nearest squared residual is checked against its known corresponding point; the evaluator is also spot-checked against eight exhaustive searches. Upstream's potentially stale native error/inlier fields are not substituted for final common metrics.

Target snapshot/index time is recorded separately. End-to-end registration includes target snapshot/index construction for both. A separate upstream solve-only row reuses a prebuilt index and has no direct ApexCloud solve-only counterpart. ApexCloud's API additionally recomputes its native final metrics within its call; upstream does not. This is disclosed end-to-end API overhead, not hidden from the comparison.

These clean, complete-overlap synthetic registration inputs test local convergence with a small initial error. They do not establish robustness to LiDAR noise, occlusion, outliers, large initial error, or GICP/point-to-plane performance. Allocations and peak memory are not instrumented in these adapters.


## Recorded results

The completed runs contain 152 preprocessing/search/normal rows and 15 registration rows. Input sizes were 1K, 10K, 100K, and 1M for search/voxel operations; normals stop at 100K. Registration uses 1K, 10K, and 100K. All rows use one thread, one warmup and five measured repetitions; query rows use 256 queries per case. Tables show median milliseconds; raw CSV retains minimum and maximum.

Sources: [search/voxel/normal CSV](benchmarks/small_gicp.csv), [environment and exact arguments](benchmarks/small_gicp_environment.json), [registration CSV](benchmarks/small_gicp_icp.csv), and [registration environment](benchmarks/small_gicp_icp_environment.json).

### 1M-point index and search

| Distribution | Operation | ApexCloud ms | small_gicp ms |
|---|---|---:|---:|
| uniform | Snapshot/index + probe | 568.070 | 560.859 |
| uniform | 256 exact k10 queries | 3.697 | 1.712 |
| clustered | Snapshot/index + probe | 615.638 | 560.391 |
| clustered | 256 exact k10 queries | 3.972 | 1.282 |
| skewed | Snapshot/index + probe | 536.906 | 527.292 |
| skewed | 256 exact k10 queries | 1.108 | 0.582 |
| sparse | Snapshot/index + probe | 565.428 | 560.685 |
| sparse | 256 exact k10 queries | 2.942 | 1.588 |

Both indexes own a fresh XYZ snapshot for the build rows. Query rows use each API's native result handling. The measured upstream query medians are lower in these four cases; the tables should not be generalized to other inputs, query counts or hardware. The thin-cloud result uses the revised widest-axis builder; [the preserved before/after study](kdtree_optimization.md) includes its added build cost and the uniform-input regression.

### 1M-point voxel centroids

| Distribution | Leaf size | ApexCloud ms | small_gicp ms |
|---|---:|---:|---:|
| uniform | 0.5 | 243.177 | 172.495 |
| uniform | 5 | 210.403 | 122.627 |
| clustered | 0.5 | 175.941 | 92.767 |
| clustered | 5 | 134.912 | 73.459 |
| skewed | 0.5 | 206.411 | 129.421 |
| skewed | 5 | 200.259 | 101.835 |
| sparse | 0.5 | 219.289 | 138.610 |
| sparse | 5 | 214.202 | 133.585 |

All occupied-cell sets and centroids were checked independently, with output ordering ignored. These inputs remain within upstream's voxel-coordinate range; arbitrary attributes and out-of-range behavior are outside this comparison.

### 100K-point normals

| Distribution | ApexCloud ms | small_gicp ms |
|---|---:|---:|
| uniform | 1377.246 | 528.497 |
| clustered | 1470.274 | 594.724 |
| skewed | 875.934 | 365.425 |
| sparse | 1489.294 | 624.844 |

Normal directions pass the stated angular check for every point. ApexCloud also produces curvature/validity. Timings compare end-to-end APIs with those disclosed extra outputs, rather than identical output structures.

### 100K-point point-to-point registration

| Solver / scope | Median ms | Outer iterations | Translation error | Rotation error rad | Final NN RMSE | Fitness |
|---|---:|---:|---:|---:|---:|---:|
| ApexCloud SVD / end-to-end | 519.123 | 4 | 2.783e-16 | 1.360e-16 | 8.017e-15 | 1.0 |
| small_gicp LM / end-to-end | 252.289 | 4 | 1.375e-16 | 4.718e-19 | 1.470e-15 | 1.0 |
| small_gicp LM / prebuilt index | 308.744 | 4 | 1.375e-16 | 4.718e-19 | 1.470e-15 | 1.0 |

The solve-only median happened to exceed the end-to-end median despite excluding index construction. These independently timed warm-cache batches experienced host variation; their values must not be treated as additive costs or evidence that omitting work makes execution slower.

Both solvers converged on this noiseless small-error fixture and passed the ground-truth and final residual checks. Their algorithms and stop rules differ; CSV records `algorithm_equivalent=false`. The prebuilt-index row is a separate upstream reuse scenario, not a direct comparison against an ApexCloud solve-only API. End-to-end times include each API's own work, including ApexCloud's native final metric pass; common reported metrics are recomputed outside timing. These observations do not establish superiority on noisy or partial-overlap registration.
