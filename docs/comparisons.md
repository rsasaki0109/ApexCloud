# External comparison overview

These are measurements on the recorded Linux x86-64 shared development host, not a claim of a general performance lead. Every within-pair comparison uses the same logical input and documented parameters. Inputs and scalar precision differ between experiments, so do not compare unrelated rows as a single ranking. Lower times are better.

## Current: Open3D and Stanford object scans

Against Open3D 0.20, on the six Boreas scans and the Stanford dragon, with
identical outputs (k10 distances, radius counts and normals agree):
- **Build:** 0.18–0.56× of Open3D's time.
- **k10:** 0.47–0.81×.
- **Radius:** 0.34–0.59×.
- **Normals:** 0.62–0.99×.
- **Voxel:** 0.32–0.66× on LiDAR, but 1.08–1.28× on the dense dragon.

On the dragon against PCL, the outlier filters keep identical sets in 0.28–0.82×
of PCL's time, and FPFH matches PCL in 0.47×.

**Open weakness:** k10 for probes far off a thin surface is up to 5× slower than
nanoflann. A tight-box bound prototype closes most of it.

[Report](broad_evaluation.md).

## Current: deskew and global registration

On the 100-frame real Boreas sequences:
- **Deskew:** constant-velocity deskew cuts odometry drift from 3.87% to 1.30%
  (summer) and from 1.97% to 1.26% (Aeva), at no measurable cost per pair.
- **Global registration against Open3D 0.20:** FPFH + RANSAC + GICP, with no
  initial guess, on pairs 2.5–11 m apart.
  - ApexCloud registers 62 of 65 pairs (Boreas plus Stanford bunny), Open3D 59
    of 65.
  - The ApexCloud global stage takes 0.50–0.67× of Open3D's time
    single-threaded and 0.61–0.82× with four threads.
  - Open3D's thread count is now set with `set_max_threads`. An earlier "1-thread"
    figure used about 3.5 cores and has been corrected.

[Report](deskew_and_global_registration.md).

## Earlier: real-sequence odometry and point features

On real Boreas data, ratios to the competitor measured in the same process:
- **Odometry (100 consecutive frames, scan to scan):** ApexCloud and small_gicp
  produce the same trajectory, differing by at most 1.8e-9 m (summer Velodyne)
  and 0.85 mm (Aeva). ApexCloud is 0.93–0.97× of small_gicp per pair
  single-threaded, and four threads are 2.6–2.8× faster.
- **Against PCL 1.14 on six scans:**
  - normals agree to a median angle of about 1e-7 rad, at 0.94–0.96× of PCL's
    time on Velodyne (four threads 0.70–0.87× of PCL OMP);
  - statistical and radius outlier removal keep identical point sets, in
    0.74–0.84× and 0.23–0.31× of PCL's time;
  - the new FPFH matches PCL's histograms for 99.6–100% of points (L1 < 0.1) in
    0.44–0.63× of PCL's time.

[Report](odometry_and_features.md).

## Earlier: real-data evaluation (six Boreas sequences)

On real data only (five Velodyne sequences, the Aeva FMCW scan read with its
documented layout, and a real two-million-point map), ratios to the competitor
measured in the same process:
- **GICP on consecutive scans:** 0.99–1.07× of small_gicp single-threaded, with
  identical poses within 2–5 cm of the ground truth.
- **nanoflann, Velodyne:** every query type at parity or faster (k64 0.72–0.79).
- **nanoflann, Aeva:** k10 1.06 and radius 1.10 with the median rule; 0.98 and
  1.03 with midpoint.
- **PCL:** k10 0.57–0.88 and 0.5 m voxels 0.73–0.91.
- **Construction:** single-thread median construction is 1.08–1.25× of nanoflann
  (midpoint 0.73–0.95). Four-thread construction of the real map is 0.92×.

A follow-up bucket-sorts radius results. Radius 0.5 m on the six real scans is
now 0.49–0.73 of nanoflann's time (previously 0.90–1.02). Median-rule
construction remains 1.08–1.35× (midpoint 0.80–1.01×).
[Report](real_data_evaluation.md).

**Erratum:** earlier Aeva results came from a fixture decoded with the wrong
record layout and are withdrawn. [Erratum](aeva_layout_erratum.md).

## Earlier: threaded construction, GICP and Aeva follow-up

Ratios to the competitor measured in the same process:
- **Construction:** parallel setup and a block-partition median selection make
  four-thread construction of a million points 84.6 ms versus 88.3 ms for
  nanoflann (previously 116.2 ms, 1.23× slower).
- **GICP:** single-thread GICP versus small_gicp went from 1.05–1.12 to
  0.87–0.92 on Aeva (now faster). On the Velodyne scans it went from 1.06–1.13
  to 1.00–1.13 (narrowed, not consistently closed).
- **Aeva search against nanoflann:** nearest went from 1.21 to 0.95; k64 with
  the midpoint rule from 1.05 to 0.96. k10 remains 1.16–1.29× slower and is
  still open.
- **k64 elsewhere:** linear insertion up to k=64 makes k64 0.52–0.72 of
  nanoflann's time on the Velodyne and synthetic inputs.

A second round skips the per-candidate range checks when every coordinate is
zero or has magnitude in [2⁻⁴⁵⁹, 2⁵⁰⁰]. With it, single-thread GICP is
0.91–1.01× small_gicp on all three scans. Aeva k10 is at parity with nanoflann
(1.00 with the median rule, 0.95 with midpoint), and k17/k64 are within 5%.
[Report](kdtree_gap_followup.md).

## Earlier: additional scans and GICP

Repeating the comparisons on a snowy Velodyne scan and an Aeva FMCW scan
(nearly half of its points are returns beyond 1 km) gave mixed results:
- **Winter:** the Velodyne picture largely holds.
- **Aeva:** PCL k10 is about 20% faster and nanoflann kNN 1.2–1.7× faster than
  ApexCloud. On the other hand, small_gicp and PCL voxel outputs fail the
  centroid oracle, while ApexCloud passes.
- **Voxel bug:** the Aeva scan exposed a pre-existing ApexCloud voxel-centroid
  rounding bug, which is now fixed. [Report](multidataset_evaluation.md).

New plane-to-plane GICP recovers the same poses as small_gicp GICP (identical to
about 1e-12 on two scans). After a plain-double kNN fast path (kNN 1.04–1.31×
faster), it is 1.11× slower single-threaded on the autumn and winter scans
(1.22× on Aeva), and 1.3–1.6× faster on the synthetic scene. With four threads
it is 2.2–3.0× faster than its own single-thread time. An opt-in midpoint KD
split rule speeds up the Aeva scan by 1.10–1.34×. [GICP report](gicp.md),
[split rules](kdtree_split_rules.md).

## Earlier: threaded KD construction and batch queries

`KDTree(cloud, leaf, threads)` and threaded `batch_knn`/`batch_radius` give
identical results for any thread count. At four threads on the 4-vCPU VM, batch
queries scale 2.35–3.49× and construction about 1.9–2.0×. nanoflann's
concurrent build scales better on a million points (97 ms versus 109 ms at four
threads). [Report](kdtree_threads.md).

## Earlier: voxel centroids at parity with PCL

Radix-sorted compact keys, an exact fast voxel key and hoisted attribute channels
make `voxel_downsample` 2.0–2.7× faster than `115e81b` on uniform and real data,
with bit-identical outputs; the wide-coordinate fallback is 0.93×. On the Boreas
adapter, the median of three runs is 6.324 ms for ApexCloud versus 7.100 ms for
PCL and 16.821 ms for small_gicp at leaf 0.5 m, and 5.471 versus 5.251 and 12.163 ms at
2 m. [Report](voxel_radix_optimization.md).

## Earlier: direct radius results and tie-aware splits

Same-binary against `9ab5b17`, exact outputs checked for every query: radius
1.14–1.19× faster on Boreas/thin and 2.9× on duplicates. Duplicate nearest/kNN
are 4.6–10.7× faster and duplicate construction 1.15×. Volume construction
initially measured 0.92× because of the tie check; a follow-up made construction
1.06–1.30× faster than `9ab5b17` on every dataset (see the report addendum). Against nanoflann 2.0.2, Boreas
radius is now at parity and duplicate construction and queries favor ApexCloud.
Volume radius and volume/thin small-k still favor nanoflann by about 7–20%.
[Report](kdtree_ties_optimization.md).

## Earlier: construction, coincident points, k64 and radius reuse

Same-binary against `8fa9d84`, exact outputs checked for every query:
construction 1.20–2.37× faster, duplicate-heavy nearest/kNN 5.9–9.8×, k64
1.09–1.19×, other queries unchanged within variation. New `radius_into` reuses
a workspace with zero allocations once warm. Against nanoflann 2.0.2 on the same
host:

| Workload | ApexCloud ms | nanoflann ms (leaf 16) | nanoflann / ApexCloud |
| :--- | ---: | ---: | ---: |
| Boreas build | 30.952 | 29.160 | 0.942× |
| Volume build | 205.307 | 244.320 | 1.190× |
| Boreas 10K kNN10 | 17.175 | 17.929 | 1.044× |
| Boreas 10K kNN64 | 83.082 | 88.513 | 1.065× |
| Boreas 10K radius 0.5 m | 827.366 | 667.751 | 0.807× |
| Thin 1K kNN64 | 8.210 | 13.281 | 1.618× |
| Duplicates 1K kNN10 | 3.704 | 6.803 | 1.837× |
| Duplicates 1K radius 0.5 m | 41.071 | 20.894 | 0.509× |

Radius queries and duplicate construction still favor nanoflann; small-k
volume/thin results are near parity. [Report](kdtree_build_optimization.md).

## Earlier: root bounding-box bound

KD queries now start from the query's distance to the box of all points. This
helps axes that the tree never splits. Same-binary before/after against `30bf5d4`
with exact output checks: million-point thin cloud nearest/k1/k10/k17 improve
1.31–2.27× in 1K- and 10K-query runs. Boreas, volume and duplicate queries are
unchanged within variation, and construction measures 1–3.5% slower. Against
nanoflann 2.0.2, thin small-k moved from about 2× slower to within about 10%.
Construction, k64, radius and duplicate-heavy queries still favor nanoflann.
[Report](kdtree_root_bounds.md).

## Earlier: nanoflann 2.0.2 exact-search comparison

Same host and inputs as the cell-bound section below, single thread, double
coordinates, bit-identical distances checked for every query (exhaustive oracle
on all queries). Ratio is nanoflann time / ApexCloud time; above 1 means
ApexCloud is faster. nanoflann leaf 16 shown; leaf 10 is in the
[full report](nanoflann_comparison.md).

| Workload | ApexCloud ms | nanoflann ms | Ratio |
| :--- | ---: | ---: | ---: |
| Boreas build (ApexCloud snapshot / nanoflann in place) | 35.946 | 27.857 | 0.775× |
| Boreas 10K nearest | 7.157 | 7.941 | 1.110× |
| Boreas 10K kNN10 | 17.563 | 19.551 | 1.113× |
| Boreas 10K kNN64 | 92.148 | 75.972 | 0.824× |
| Boreas 10K radius 0.5 m | 835.260 | 621.453 | 0.744× |
| Thin 1M, 1K nearest | 2.401 | 1.137 | 0.474× |
| Duplicates 1M, 1K kNN17 | 50.924 | 14.815 | 0.291× |

ApexCloud is ahead for small-k kNN on Boreas and uniform data. nanoflann is
ahead for construction, large k, radius, thin clouds and duplicate-heavy data.
On duplicates, part of the gap is ApexCloud's guaranteed index order among equal
distances, which nanoflann does not provide. ApexCloud is therefore not the
fastest exact KD search overall.

## Current: cell bounds, leaf rejection and sorted small-k candidates

KD search now prunes far cells by accumulated per-axis offsets, rejects leaf
points whose ordinary distance is strictly beyond the current limit before any
scaled work, keeps an ascending candidate array for k ≤ 32 (heap above) and
compares equal-exponent candidates inline. Distance values, tie order and the
16-point tree are unchanged in the ordinary range. The
[report](kdtree_prune_optimization.md) also fixes a pre-existing extreme-scale
tie bug found by new tests (details there).

These measurements come from **a different host** (shared cloud Xeon VM) than
the earlier sections, so compare only within this section. The same-binary run
freezes `ad4f851` and checks every query's complete output exactly.

| Boreas, prebuilt tree, 10,000 queries | Previous ms | Current ms | Previous / current |
| :--- | ---: | ---: | ---: |
| nearest | 8.879 | 7.587 | 1.170× |
| kNN1, reserved workspace | 9.257 | 7.577 | 1.222× |
| kNN10, reserved workspace | 28.437 | 18.534 | 1.534× |
| kNN17, reserved workspace | 44.412 | 26.096 | 1.702× |
| kNN64, reserved workspace | 149.299 | 114.685 | 1.302× |

The 1,000-query main run and million-point volume/thin/duplicate scenarios show
1.01–2.21× with no regressed row; volume nearest (1.010×) is within noise.

External k10 adapter, separately built `ad4f851` and current binaries alternated
over three rounds on the same scan and float32 logical XYZ inputs:

| Boreas k10 adapter | 10,000 probes, previous → current ms | 256 probes, previous → current ms |
| :--- | ---: | ---: |
| ApexCloud reserved workspace | 22.123 → 13.650 | 0.618 → 0.310 |
| small_gicp fixed buffers (unchanged) | 18.746 → 18.691 | 0.560 → 0.548 |
| PCL reused vectors (unchanged) | 16.470 → 16.496 | 0.375 → 0.418 |

On this host and scan, ApexCloud k10 search moved from slower than both libraries
to faster than both. Precision contracts still differ (PCL float; ApexCloud and
small_gicp double), and ApexCloud also guarantees index tie ordering. PCL
construction remains faster. The 100K known-transform ICP change
(267.479 → 253.159 ms) is within the drift of the unchanged small_gicp control,
so no ICP speedup is claimed. Zero C++ allocations remain for nearest and
reserved kNN. [Raw data, commands and environment](benchmarks/kdtree_prune_environment.json)
are retained.

## Earlier: distance and candidate-update kernels

The 16-point leaf layout is unchanged. Ordinary squared distances defer coordinate
scaling/equality work to the zero/nonfinite-square path, retaining the previous
scaled-distance fallback. kNN replaces its worst candidate with one downward heap
sift. Float inputs still convert to double before subtraction; accumulation order
and distance/index tie rules are unchanged.

The same-binary [kernel experiment](kdtree_kernel_optimization.md) freezes
`4d935ba` and compares every query's complete outputs exactly. The first 1,000-query
run showed improvements plus regressions in uniform nearest and thin-cloud k10.
A separate 10,000-query sensitivity run extends the same seeded probes and uses
radius 0. Results below are its Boreas medians over seven single-thread repeats:

| Prebuilt tree, 10,000 queries | Previous ms | Current ms | Previous / current |
| :--- | ---: | ---: | ---: |
| nearest | 6.715 | 6.622 | 1.014× |
| kNN1, reserved workspace | 7.787 | 6.918 | 1.126× |
| kNN10, reserved workspace | 30.615 | 25.877 | 1.183× |
| kNN17, reserved workspace | 44.486 | 37.619 | 1.183× |
| kNN64, reserved workspace | 153.688 | 132.385 | 1.161× |

This supports modest multi-neighbor gains on the recorded workload. Nearest timing
ranges overlap substantially: no stable meaningful nearest speedup is claimed.
Initial regressions remain in the full report; samples from different batch sizes
are not pooled. Construction is unchanged and measured as a noise control. Both
kernel changes are evaluated together, so their individual contributions are not
isolated. C++ allocation counts remain zero for nearest and reserved kNN, with
Eigen's malloc guard active. No RSS or hardware-counter result is claimed.

The separate current external k10 adapter uses the established shared float32
logical XYZ/query coordinates and its original 256-probe workload:

| Current Boreas query adapter | Median ms / 256 queries |
| :--- | ---: |
| ApexCloud convenience API | 0.686 |
| ApexCloud reserved workspace | 0.563 |
| small_gicp fixed result buffers | 0.486 |
| PCL reused result vectors | 0.421 |

PCL/small_gicp search remains faster in this run. Internal precision and output
handling differ as documented in [the real-data contract](lidar_evaluation.md).
These probes differ from the kernel experiment; their absolute times must not be
interchanged. [Current external raw data](benchmarks/kdtree_kernel_lidar_boreas.csv),
[commands](benchmarks/kdtree_kernel_commands.json) and
[environment/source/binary hashes](benchmarks/kdtree_kernel_environment.json) are retained.

The current 100K-point known-transform ICP run reports **202.740 ms ApexCloud SVD**
and **239.930 ms small_gicp LM**, both four outer iterations, fitness 1 and final NN
RMSE below 1e-14. Different solvers/stopping/native metrics make this a matched-objective
experiment, not identical algorithms or a paired before/after ICP result.
[Current ICP samples](benchmarks/kdtree_kernel_icp.csv) and
[conditions](benchmarks/kdtree_kernel_icp_environment.json) preserve these limits.

## Earlier contiguous KD-tree bucket leaves

The default KD-tree now scans contiguous leaves of up to 16 points. The same-binary
[before/after experiment](kdtree_leaf_optimization.md) freezes the preceding
`67cd66a` tree and checks every measured query's original indices and distances
exactly. On the 213,346-point Boreas scan:

| Operation | Previous tree ms | Bucket tree ms | Previous / bucket |
| :--- | ---: | ---: | ---: |
| Construction, including coordinate reorder | 64.691 | 47.724 | 1.36× |
| 1,000 nearest queries | 1.888 | 1.030 | 1.83× |
| 1,000 k17 queries, reserved workspace | 11.040 | 6.195 | 1.78× |
| 1,000 radius queries, radius 0.5 m | 228.527 | 171.602 | 1.33× |

Query medians use seven repetitions; construction uses three, all after warmup.
Million-point synthetic query results also improve, but duplicate-heavy construction
regresses 13.8%. Leaves 8/16/32 expose different build/query tradeoffs; 16 is an
intermediate default, not a claim of an optimal value for every dataset. Allocation
checks retain zero C++ allocations for nearest and reserved kNN, with Eigen's malloc
guard active. Snapshot reordering temporarily holds another XYZ matrix; no RSS claim.

A separate current external run uses the unchanged float32 logical XYZ/query inputs
and ownership/precision contracts in [the real-data report](lidar_evaluation.md).
These query probes and k differ from the before/after experiment above.

| Current Boreas operation | ApexCloud ms | small_gicp ms | PCL ms |
| :--- | ---: | ---: | ---: |
| Owning snapshot/build plus probe | 49.882 | 68.892 | 40.144 |
| 256 k10 queries, convenience API | 0.788 | 0.431 | 0.437 |
| 256 k10 queries, reserved workspace | 0.745 | — | — |
| Voxel centroids, 0.5 m | 19.162 | 17.164 | 7.885 |

Search still trails both external implementations; construction is faster than
small_gicp in this run but slower than PCL. Voxel code did not change in this phase;
new elapsed times are a repeat observation, not evidence of a voxel optimization.
Shared-host frequency/cache effects remain visible. See [raw current external data](benchmarks/kdtree_leaf_lidar_boreas.csv),
[all commands](benchmarks/kdtree_leaf_commands.json) and
[environment/source/binary hashes](benchmarks/kdtree_leaf_environment.json).

The same current build also runs the existing known-transform, 100K-point ICP
experiment: **233.351 ms ApexCloud SVD**, **259.801 ms small_gicp LM**, both four
outer iterations, fitness 1, final NN RMSE below 1e-14. These are different solvers
for a matched objective, with different stopping/native metric work; this is not
an identical-algorithm ranking or a paired before/after ICP experiment. The common
accuracy checks pass. [Current ICP samples](benchmarks/kdtree_leaf_icp.csv),
[current ICP conditions](benchmarks/kdtree_leaf_icp_environment.json) and
[solver/fairness details](small_gicp_comparison.md) are retained.

## Earlier compact-key/query-workspace phase: real Boreas scan

The compact voxel-key and reusable KD-query changes are measured separately from
older synthetic results below. On 213,346 real LiDAR points, seven single-thread
repeats after one warmup produced these medians:

| Operation | ApexCloud ms | small_gicp ms | PCL ms |
| :--- | ---: | ---: | ---: |
| Owning snapshot/tree build plus one probe | 56.351 | 53.334 | 36.930 |
| 256 k10 queries, convenience API | 0.984 | 0.378 | 0.359 |
| 256 k10 queries, reusable workspace | 0.934 | — | — |
| Voxel centroids, 0.5 m | 22.904 | 16.345 | 7.946 |
| Voxel centroids, 2 m | 19.813 | 18.248 | 7.831 |

Every measured query and every output centroid passed independent exhaustive
validation. These are shared float32 logical XYZ inputs; PCL computes with float
and ApexCloud/small_gicp with double. The [real-data report](lidar_evaluation.md)
details tolerances, ownership, timing scopes and data attribution. ApexCloud still
trails both competitors on this scan; workspace reuse alone does not close the gap.

The separate, same-binary [voxel before/after experiment](voxel_sort_optimization.md)
retains all attributes: real scan 27.631 → 21.527 ms (**1.28×**); synthetic million-point
cases improve 1.23–1.25×. The wide-coordinate fallback slows about 4.6%.
[Query allocation measurements](query_allocation_optimization.md) show nearest
2 → 0 C++ allocations per query and k17 7 → 0 with a reserved workspace and Eigen's
malloc guard. Timing gains are modest and input-dependent; real-scan nearest and
duplicate-heavy kNN have measured regressions. All repeats and environment details
are retained; no universal speedup is claimed.

## Historical synthetic comparisons

The measurements below predate the compact-key/query-workspace change. They remain
as recorded evidence and must not be presented as current same-build rankings.

## PCL 1.14: one million uniform float32 XYZ points

Leaf size 0.5, one thread, five repeats after one warmup. PCL template kernels are rebuilt with `PCL_NO_PRECOMPILE`; supporting shared libraries are distribution packages. Full coordinate outputs are compared before a pair is accepted. Timings include result consumption as documented in the full report.

| Operation | ApexCloud median ms | PCL median ms | Output equivalence verified |
| :--- | ---: | ---: | :--- |
| pass_through | 6.591 | 7.627 | True |
| voxel_downsample | 200.825 | 71.614 | True |

[Full results, validation logs and environment](benchmark_results.md). The 10M-point clustered precision-only fixture did not meet the specified output-equivalence tolerance; its [observed difference](benchmarks/pcl_dense_validation.json) is retained, without an equivalent-accuracy speed ratio.

## small_gicp: one million XYZ doubles

One thread; 256 k10 queries; same coordinate matrix through upstream custom-cloud traits. All measured queries and every voxel centroid are checked against independent exhaustive references.

| Distribution / operation | ApexCloud median ms | small_gicp median ms |
| :--- | ---: | ---: |
| uniform / kdtree_snapshot_build_plus_probe | 568.070 | 560.859 |
| uniform / knn10_queries | 3.697 | 1.712 |
| skewed / knn10_queries | 1.108 | 0.582 |
| uniform / voxel_centroid_leaf0.5 | 243.177 | 172.495 |

[Contracts and complete results](small_gicp_comparison.md). The [widest-axis change](kdtree_optimization.md) improved the initial thin-cloud query time while adding build work; it did not make all distributions faster.

### Registration: 100K points, known rigid transform

The same point-to-point nearest-neighbor objective and known noiseless transform are used. ApexCloud solves each iteration with SVD; small_gicp uses LM. Stopping rules, per-iteration work and native final-metric collection differ, so this is a matched-objective experiment, not identical-algorithm timing.

| Implementation | End-to-end median ms | Outer iterations | Final NN RMSE | Translation error |
| :--- | ---: | ---: | ---: | ---: |
| apexcloud_svd | 519.123 | 4 | 8.02e-15 | 2.78e-16 |
| small_gicp_lm | 252.289 | 4 | 1.47e-15 | 1.38e-16 |

## Bonxai: one million occupied cells

Resolution 0.25, float values, one thread. Dense occupancy fills each 8³ block; sparse occupancy uses eight cells per block. Insertion includes allocation; grid destruction and verification are outside timers.

| Distribution | Implementation | Insert ms | Find ms | Update ms | Full-process peak RSS MiB |
| :--- | :--- | ---: | ---: | ---: | ---: |
| dense | ApexCloudHash | 404.918 | 297.687 | 310.084 | 117.61 |
| dense | ApexCloudHierarchical | 38.934 | 45.921 | 44.698 | 68.42 |
| dense | Bonxai | 9.022 | 10.626 | 9.051 | 64.92 |
| sparse | ApexCloudHash | 411.100 | 301.885 | 300.958 | 117.47 |
| sparse | ApexCloudHierarchical | 243.812 | 120.403 | 117.189 | 556.00 |
| sparse | Bonxai | 15.923 | 30.562 | 12.961 | 330.13 |

RSS includes generated inputs, setup and validation. Each RSS value is a single separate process, not isolated grid allocation bytes. [Methodology, upstream SHA and complete records](bonxai_comparison.md).

## Cloudini: one million uniform float32 XYZI records

One thread; complete independently decodable streams; all lossless float bits and schema checked on every roundtrip. Both use the recorded SSE4.1 adapter target. Different predictors, entropy coding and integrity mechanisms are part of the codecs.

| Codec | Encode median ms | Decode median ms | Complete stream bytes | Bit-exact |
| :--- | ---: | ---: | ---: | :--- |
| apexcloud / lossless_xor_uleb128_crc32 | 163.857 | 152.492 | 17,979,187 | true |
| cloudini / v6_lossless_zstd | 29.192 | 20.337 | 14,920,269 | true |

Cloudini was faster and produced smaller lossless streams on these highlighted cases. Quantized Cloudini rows are reported separately with maximum coordinate/attribute error and RMSE; they are not presented as equivalent lossless speedups. [Full results and settings](cloudini_comparison.md).

## Scope and next measurements

- Synthetic data, warm caches, dynamic CPU frequency, no CPU affinity or isolated hardware. Raw minimum/median/maximum and source revisions accompany each experiment.
- Layout measurements cover 1K through 10M points; external algorithm comparisons currently cover 1K through 1M, and ICP through 100K. The separate dense PCL precision fixture uses 10M.
- No real LiDAR, GICP/VGICP/NDT, multi-threaded upstream registration, allocation counts, or broad per-operation memory comparison is claimed here.
- Shared CI performance is informational. Rerun on pinned hardware and real application data before deciding a performance regression or production migration.
