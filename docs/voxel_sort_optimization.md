# Compact voxel sort records

The previous centroid filter stably sorted `{int64 x, int64 y, int64 z,
size_t input_index}` records. The new path stably sorts `{uint64 cell_id,
size_t input_index}` records when the occupied bounding grid fits in uint64.
On this 64-bit ABI the record shrinks from 32 bytes to 16 bytes. This is a
record-storage calculation, not a measured process-memory or allocation claim;
`std::stable_sort` also requests implementation-dependent scratch storage.
The number of per-point allocations remains zero in both sort implementations.

The linear ID is `((x - min_x) * extent_y + (y - min_y)) * extent_z + (z - min_z)`.
X is most significant, preserving the existing full signed-key lexicographic
output order. Unsigned subtraction handles negative minima and cross-zero
spans without signed overflow. Checked extent multiplication rejects products
that cannot be represented in uint64, including exactly 2^64 cells; those
inputs use the original full-key path. Coordinate conversion retains the
original long-double division/floor and exclusive int64 upper bound.
No reciprocal approximation changes points on voxel boundaries.

Stable sorting preserves input order inside each voxel. Coordinate and attribute
means retain the previous expression and iteration order. The generic reducer
supports float/double points, arbitrary attribute row counts (including zero),
and empty clouds. Tests compare the entire output against independent sorted-map
grouping, including negative grids, spans larger than INT64_MAX across zero,
exactly 2^64 cells, overflowing extent products and huge valid coordinates.

A 32-bit key with a size_t index would still occupy 16 bytes on this ABI due to
alignment. A separate 32-bit-index contract and radix-sort scratch policy were
therefore deferred; the first measured change isolates key width with the same
standard stable-sort algorithm. No upstream source was copied.

## Reproduce

Build from the repository root (or use the CMake benchmark target when enabled):

```sh
c++ -O3 -DNDEBUG -std=c++20 -Iinclude -I/usr/include/eigen3 benchmarks/voxel_sort_compare.cpp -o voxel_sort_compare
./voxel_sort_compare --points 1000000 --repeats 7
./voxel_sort_compare --input /path/to/input.ply --leaf 0.5 --repeats 7
```

The adapter includes a snapshot of the immediately preceding full-key sort
implementation in `namespace baseline`; both versions execute in the same binary.
It validates complete XYZ and every attribute matrix before timing, uses one
warmup per implementation, alternates execution order, and reports median times
for single-thread execution. Output checksums consume XYZ and attribute results.
PLY input loading is excluded from timings and preserves the reader's supported
numeric attributes. Synthetic runs cover uniform sparse/dense cells, a thin line,
and wide ranges requiring fallback. Record compiler flags, CPU and operating
system alongside the CSV; shared-host timings are evidence, not regression gates.

## Measured comparison

Recorded 2026-11-28 on the shared Linux x86-64 host with GCC 13.3.0, Eigen 3.4.0,
and Release optimization (`-O3 -DNDEBUG`). Each entry is the median of seven
single-thread runs after one warmup, with alternating baseline/new execution
order. The before/after implementations run in the same executable and complete
XYZ plus every attribute matrix compare exactly before timing. Synthetic clouds
include intensity; the Boreas scan includes intensity, ring and time attributes.
Input generation and PLY loading are excluded from the timings.

| Input | Points | Leaf | Output cells | Full-key baseline (ms) | New (ms) | Baseline / new |
|---|---:|---:|---:|---:|---:|---:|
| Uniform, negative coordinates | 1,000,000 | 0.5 | 939,985 | 266.364 | 217.045 | 1.227× |
| Uniform, dense cells | 1,000,000 | 5 | 8,000 | 177.818 | 143.977 | 1.235× |
| Line | 1,000,000 | 0.5 | 200 | 155.265 | 123.789 | 1.254× |
| Wide range, full-key fallback | 1,000,000 | 1 | 6 | 119.700 | 125.198 | 0.956× |
| Boreas LiDAR scan | 213,346 | 0.5 | 21,806 | 27.631 | 21.527 | 1.284× |

The compact path improved these measured synthetic and real inputs. The wide-range
fallback was **4.6% slower** in this run; it retains full records and adds the
bounding-range check. These results do not establish a universal speedup. The
host was shared, CPU affinity was not pinned, and CPU frequency varied; statistical
significance is unknown. The recorded medians are observations, not performance
regression thresholds.

Raw output: [synthetic](benchmarks/compact_voxel_synthetic.txt) and
[Boreas](benchmarks/compact_voxel_boreas.txt). The shared
[environment and source hashes](benchmarks/optimization_environment.json),
[exact commands](benchmarks/optimization_commands.json), and
[Boreas provenance](benchmarks/lidar_boreas_provenance.json) accompany the results.
The adapter reports 32-byte wide records and 16-byte compact records on this ABI;
these sizes do not measure total RSS or allocation counts.
