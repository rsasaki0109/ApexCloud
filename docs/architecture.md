# Architecture and implementation order

## Contracts

The baseline is a header-only C++20 target, `apexcloud::apexcloud`, linking Eigen only.
`PointCloud<S>` owns compact Eigen column-major 3xN XYZ coordinates (12 bytes/point
for float, 24 for double), without mandatory homogeneous padding. Named Eigen
attribute matrices have N columns and arbitrary component counts. Attribute scalars
currently use the coordinate scalar; exact uint64 timestamps and packed RGB bit
patterns therefore need an external typed channel or future typed channel API.
This limitation is deliberate and documented rather than hidden behind conversions.

`PointCloudView<S>` is a non-owning strided Eigen map; constness is part of S.
External AoS and SoA buffers can be exposed without copies. Owners must outlive
views; resizing owners invalidates views. Views do not own attribute buffers.
Raw coordinate and channel access is public for numerical interoperability;
algorithms validate schema at their boundaries. Arbitrary channel values are not
implicitly transformed as normals: transform changes XYZ and preserves channels.

Core statistics reject nonfinite coordinates. Empty centroid/covariance is undefined
and raises an exception; an empty bounding box is optional. Covariance is population
covariance. KD-tree selects the widest occupied axis at each median split (when the median value is tied, the split moves to the edge of the equal-value run if both sides keep at least a quarter of the points) and stores an owning
coordinate snapshot to avoid dangling references and stale indexes after caller
mutations. Its default leaves hold at most 16 points; callers can choose any positive
leaf size. Coordinates are reordered into contiguous leaf ranges, while a separate
permutation preserves original point indices. Internal split nodes store no candidate
point; both child ranges collectively contain every input point exactly once.
Construction partitions temporary 32-byte {x, y, z, index} records (one per point) alongside the final coordinates and indices. Ranges of at least 32,768 points select the median with two sampled pivots and fixed-size block partitions before a final `nth_element`; the block layout depends only on the range, so the tree is identical for any thread count. Subtrees whose points all have identical coordinates become one leaf sorted by original index. Distances are squared Euclidean doubles, defined as the fixed x/y/z summation evaluated with an unbounded exponent (exact power-of-two scaling outside ordinary double range);
neighbor results sort by distance then original index. Rebuild after source changes.

I/O is intentionally strict: PCD binary_compressed uses an in-library LZF codec
whose decoder rejects any reference outside the output and any size mismatch; no mesh reconstruction,
or implicit packed-color interpretation. See README for the supported scalar subset.
Selection preserves attributes; voxel centroid aggregation averages numeric channels,
which is inappropriate for categorical labels and packed colors. Use representative
sampling when arithmetic aggregation is inappropriate.

## Layout decision

Keep public storage independent from a promise that one layout is universally fastest.
`benchmarks/layout.cpp` compares compact AoS, SoA and 16-point AoSoA for streaming
centroid and affine transform at 1K through 10M points. Compact XYZ enables a direct
Eigen map and neighborhood operations without padding. It is the initial engineering
baseline, subject to published measurement and broader neighborhood benchmarks.
No AVX-specific compile flags are exported to consumers. Eigen can vectorize for the
consumer's target; portable code remains usable on x86-64 and ARM64.

## Dependency graph and milestones

1. Research → core ownership/views/statistics → selection and transform.
2. Core → strict PCD/PLY I/O, analytic tests, installable CMake package.
3. Core → KD-tree → neighborhood filters, local geometry, clustering and ICP.
4. Benchmark harness → layout measurements → profile-driven storage/kernel tuning.
5. More spatial structures → descriptors/models → robust/local/global registration.
6. Mapping/compression/reconstruction → optional Python/NumPy/ROS2/CUDA adapters.

The README status table is authoritative for delivered algorithms. A milestone does
not become implemented merely because a directory or roadmap item exists.

## Performance and execution policy

Start with deterministic sequential kernels. A standard-library parallel_for provides
explicit thread count and static chunks, propagates worker exceptions and joins before
return. Users own disjoint output ranges; thread-safe immutable KD queries are allowed.
Avoid global thread pools and nested automatic parallelism until profiling warrants it.
Return-by-value APIs are the convenience layer; transform in-place and reusable scratch
paths are introduced only with alias-safe contracts and measurements.

CI builds Linux/macOS/Windows, runs correctness tests, and separates ASan/UBSan from
TSan. Hosted performance results are uploaded with metadata; no noisy hard thresholds.
Dedicated pinned hardware and repeated baseline distributions are required before
performance regression enforcement. External LiDAR paths are caller-supplied; no
unlicensed dataset is bundled or downloaded automatically.

## Findings from the initial external comparisons

The Bonxai comparison demonstrates that sparse block storage alone does not imply
fast access: the initial hierarchical grid has neither a cached accessor nor
pooled block allocation. At low occupancy its optional-value blocks also have a
large memory cost. See the [measured timing and process RSS](bonxai_comparison.md).
Accessor caching, occupancy masks and allocation policy are candidates for separate
measured changes, not implemented capabilities implied by the current class name.

The [Cloudini comparison](cloudini_comparison.md) shows that the initial APXC codec
is a correctness baseline rather than a competitive compression backend. Complete
stream size, encoding time and decoding time must all be optimized. Cloudini's
entropy coding, block framing and threading options are distinct from dependency
or license choices; the core can remain independent while optional benchmark
adapters expose those tradeoffs.
