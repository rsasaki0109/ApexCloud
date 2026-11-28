# Real LiDAR evaluation fixture

The fixture is one real scan from the [Boreas dataset](https://www.boreas.utias.utoronto.ca/),
sequence `boreas-2020-11-26-13-58`, timestamp `1606417097502930` microseconds UTC.
The [publisher's data reference](https://github.com/utiasASRL/pyboreas/blob/8e100ff82ecd4992511da61b016398dbd230f205/DATA_REFERENCE.md)
describes a vehicle-mounted Velodyne Alpha Prime 128-beam spinning LiDAR, 10 Hz,
recorded on driving routes in Toronto, Canada. This single scan is not evidence
about all scenes, seasons, or registration accuracy; no particular street or
weather is inferred from its filename.

## License and attribution

The [publisher's dataset-specific license](https://github.com/utiasASRL/pyboreas/blob/8e100ff82ecd4992511da61b016398dbd230f205/DATA_LICENSE.md)
explicitly licenses Boreas data under **CC BY 4.0**. The
[AWS Open Data registry](https://registry.opendata.aws/boreas/) independently
identifies the same data license and unsigned public S3 access. This permission
comes from the dataset license, independently of the Python devkit's source license.

Attribution: **Boreas: A Multi-Season Autonomous Driving Dataset**, Keenan Burnett
et al., Autonomous Space Robotics Lab, University of Toronto. Paper:
[arXiv:2203.10168](https://arxiv.org/abs/2203.10168).
Boreas Autonomous Driving Dataset accessed 2026-11-28 from the AWS Open Data registry.
Data is provided under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/):
retain attribution, link the license, and identify modifications when sharing.
The conversion below adds a PLY header without modifying the scan payload.
No dataset bytes are committed to ApexCloud.

## Reproduce the fixture

Run from the repository, choosing a cache outside the repository:

```sh
python3 benchmarks/fetch_lidar_sample.py --output-dir /path/to/work/datasets/boreas
```

This explicitly invoked command fetches 5,120,304 bytes, verifies the pinned
SHA256, validates all six fields of every point as finite, and produces
`boreas_first_scan.ply` plus `source.json`. Existing raw data is verified again.
No registration or signed download is required. The resulting scan has 213,346
points. Both source and output hashes, coordinate bounds and exact reference
revision are in [the provenance record](benchmarks/lidar_boreas_provenance.json).

The S3 object has no immutable version ID; its URL is stable but does not guarantee
immutable content. The SHA256 pins the exact bytes: changed content is rejected.
The license and format documentation URLs are pinned to a Git commit.

Each source record contains six little-endian float32 values: XYZ in metres,
intensity, laser/ring number, and relative scan time. The converter preserves
all fields, all points and input order bit-for-bit. It does not infer absolute
time, transform coordinates, remove points, deskew, or reinterpret intensity.
The binary PLY has those same six float properties. Nonfinite records fail with
a point index; they are not silently dropped.

## Measured comparison (2026-11-28)

The complete 213,346-point scan passed all measured-query and full voxel-output
validation. The following are medians of seven runs after one warmup, using one
thread; query rows contain 256 queries of ten neighbors each. Timings are from
one machine and one scan, with the internal scalar differences described below.
The [raw CSV](benchmarks/lidar_boreas.txt),
[environment and revisions](benchmarks/optimization_environment.json), and
[reproduction commands](benchmarks/optimization_commands.json) preserve the
measurement context.

| Workload | ApexCloud convenience | ApexCloud workspace | small_gicp | PCL |
|---|---:|---:|---:|---:|
| Snapshot build + probe | 56.351 ms | — | 53.334 ms | 36.930 ms |
| 256 × kNN10 queries | 0.984 ms | 0.934 ms | 0.378 ms | 0.359 ms |
| Centroid voxel, 0.5 m | 22.904 ms | — | 16.345 ms | 7.946 ms |
| Centroid voxel, 2 m | 19.813 ms | — | 18.248 ms | 7.831 ms |

ApexCloud remains slower than both competitors in these measured workloads.
The workspace API reduces the measured ApexCloud query median modestly, but
this scan does not show a competitive query speed. Further optimization claims
need additional measurements; this one scan does not establish general LiDAR
performance.

## Benchmark contract

`apexcloud_lidar_compare scan.ply [repeats=7] [queries=256]` compares exact KD-tree
snapshot construction plus one nearest probe, 10-neighbor queries against an
already-built tree, and centroid voxel reduction at 0.5 m and 2 m. One warmup
precedes every repeated workload; median/min/max nanoseconds and checksums are
CSV fields. Run timing workloads sequentially on an otherwise idle machine and
record compiler, CPU, build flags, source revisions, thread settings, and fixture
hash alongside results. CSV values alone are not a complete performance report.

XYZ is the explicit shared contract. Input float32 XYZ and queries are promoted
exactly to double for ApexCloud and small_gicp; PCL keeps the same float32 values.
Query offsets are rounded to float32 before any promotion, so every adapter uses
the same logical input and query coordinates. Intensity, ring and time stay in
the fixture, but are excluded from every timed implementation. This does not
measure attribute aggregation performance. Different internal precision is
reported rather than hidden: PCL computes float distances/centroids, while
ApexCloud and small_gicp use doubles.

Before query timing, **every measured query** is checked against an independent
full scan of all input points. Every returned index must be in range and unique;
returned distances and selected point distances must match the sorted ten
smallest oracle distances. Equal-distance ties may select different original
indices. Relative/absolute distance tolerance is `1e-11 * max(1, distance)` for
double implementations and `2e-5 * max(1, distance)` for PCL.

Before voxel timing, independent integer cell grouping and long-double sums
check the complete output's occupied-cell count, uniqueness, cell presence, and
every centroid component. The same double/PCL tolerances apply to centroid
coordinates. Leaf sizes are binary-exact, keeping floor-division grouping
consistent with PCL's reciprocal multiplication. Small_gicp's supported voxel
key range is sufficient for this scan. Validation is outside timing.

Snapshot construction includes the cloud copy needed to give each implementation
independent ownership, tree allocations, construction, one probe, and destruction.
The PCL adapter may also copy coordinates internally. Query timing excludes tree
construction, includes normal convenience API result handling, and consumes all
distances. ApexCloud's convenience API returns a vector that may allocate for
each query. Its separately reported workspace API reuses caller-owned output
and scratch buffers. PCL uses reused caller vectors, and small_gicp uses fixed
arrays. Voxel timing includes
output allocation, reduction, complete output consumption, and destruction.
No allocation counts are claimed: this adapter measures elapsed time, not a
malloc/RSS profiler. Do not attribute a timing difference solely to allocations.

A checksum is consumed for every timed output and checked for repeatability;
checksums are not used as a substitute for output equivalence. CMake builds
`apexcloud_lidar_compare` with `APEXCLOUD_BUILD_BENCHMARKS=ON`. Existing options
`APEXCLOUD_BENCHMARK_PCL=ON` and `APEXCLOUD_SMALL_GICP_ROOT=/path/to/small_gicp`
select the optional adapters, defining `APEXCLOUD_LIDAR_PCL` and
`APEXCLOUD_LIDAR_SMALL_GICP` internally without adding core dependencies.

## Bucket-leaf KD follow-up

The original table above records the compact-key/query-workspace phase. The
subsequent contiguous-leaf KD implementation has a new [current comparison](comparisons.md)
and separate [raw external CSV](benchmarks/kdtree_leaf_lidar_boreas.csv).
[Paired old/new KD measurements](kdtree_leaf_optimization.md) use k17 and a different
probe distribution, so their absolute times are not interchangeable with k10 here.
The data license, fixture and external-adapter validation/precision contracts are
unchanged. Old results remain available rather than being silently overwritten.

The subsequent distance/candidate-kernel follow-up is now the current section of
[the comparison overview](comparisons.md). Its separate
[external raw CSV](benchmarks/kdtree_kernel_lidar_boreas.csv) retains the same fixture,
precision and validation contracts. Its larger 10K-probe before/after experiment
is reported separately and does not replace this adapter's 256-query contract.

The cell-bound/leaf-rejection phase is the current section of
[the comparison overview](comparisons.md). It reruns this adapter's 256-query
contract and a 10,000-probe variant with alternating `ad4f851` and current
binaries on a different host; fixture, precision and validation contracts are
unchanged. See [its report](kdtree_prune_optimization.md).
