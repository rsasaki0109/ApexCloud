# Design research

Research date: 2026-11-28. Sources below were read before implementation.
This is a source/design review, not a reproduced performance comparison. Upstream
speed claims are not ApexCloud measurements. All ApexCloud algorithms are original
implementations; no reference implementation is vendored or translated.

| Project and primary sources | Findings and tradeoffs | ApexCloud decision |
|---|---|---|
| [PCL](https://github.com/PointCloudLibrary/pcl), `common/include/pcl/point_cloud.h`, `filters/include/pcl/filters/impl/voxel_grid.hpp` | PointT AoS preserves rich record semantics; alignment can enlarge XYZ records. Voxel sorting groups linear voxel IDs, with coordinate range checks. Generic field handling and compatibility have real costs. BSD-3-Clause. | Compact coordinates and separate attributes; validate boundaries; preserve attributes on selection. Do not assume simpler filters have equivalent semantics. |
| [Bonxai](https://github.com/facontidavide/Bonxai), `bonxai_core/include/bonxai/bonxai.hpp`, README | Sparse hierarchy amortizes lookup over local blocks. Accessors cache visited nodes; each reader needs its own accessor and writes require synchronization. Sparse scattered data can waste blocks. MPL-2.0. | Consider block locality for a future sparse grid, benchmark occupancy before adopting a block size. No code imported. |
| [Cloudini](https://github.com/facontidavide/cloudini), README and LICENSE | Quantization explicitly exchanges coordinate precision for compression; field metadata and order preservation matter. Compression ratio depends on data distribution and codec. Apache-2.0. | Compression needs explicit error bounds, format versioning, malformed-input tests and codec-specific benchmarks before becoming supported. |
| [CPP Optimizations Diary](https://github.com/facontidavide/CPP_Optimizations_Diary), `docs/pcl_filter.md`, `docs/dont_need_map.md`, `docs/2d_matrix_iteration.md` | Measure first; avoid per-point dynamic dispatch, repeated work and pointer-heavy structures. Filtering example explicitly warns that simplified comparison has different checks. Dense integer indexing can replace trees; traversal must follow storage order. CC BY-SA 4.0 content. | Direct templated loops, reserve working vectors, compare identical contracts; keep attribute lookup outside hot coordinate loops. Ideas summarized here; code and prose not copied. |
| [small_gicp](https://github.com/koide3/small_gicp), README, `include/small_gicp/points/point_cloud.hpp` | Padded Vector4 coordinates suit homogeneous transforms and alignment. Parallel preprocessing and reductions matter as much as optimizer kernels. OpenMP/TBB are optional backend choices. MIT. | Separate geometry from execution policy; keep Eigen-only baseline. Compact XYZ avoids a fourth scalar but needs measured transform comparison. |
| [cilantro](https://github.com/kzampog/cilantro), README | Eigen column matrices and scalar/dimension templates enable direct numerical work. Modular ICP allows flexibility at template/compile-time complexity cost; some utility dependencies are bundled/optional. MIT. | Eigen 3xN coordinates and independent channels, with a deliberately small API. |
| [nanoflann](https://github.com/jlblancoc/nanoflann), `include/nanoflann.hpp`, README | Static dimensions, adapters, bounded result sets and squared-distance pruning avoid abstraction overhead. Leaf size balances build cost, traversal and brute-force work. Dynamic indexes trade cached coordinates and rebuild work against memory. BSD. | Original exact balanced KD-tree, deterministic ties and independent brute-force tests. Snapshot ownership initially favors safety over zero-copy indexing; tune leaves only from measurements. |
| [Open3D](https://github.com/isl-org/Open3D), `cpp/open3d/geometry/PointCloud.h`, README | Legacy PointCloud separates coordinate, normal and color vectors; broad geometry and device APIs serve different use cases. Separate attributes reduce irrelevant traffic but require explicit length invariants. MIT. | Validate attribute column counts; keep device/UI dependencies out of core. |

## Working hypotheses to measure

Compact AoS XYZ favors per-point neighborhood geometry. SoA favors per-axis streaming;
AoSoA may help explicit SIMD but requires block-tail handling and Eigen strided maps.
None dominates every workload. The layout benchmark runs identical centroid and affine
transform kernels on identical coordinates, consumes results to prevent elimination,
and checks numerical agreement. The initial owning layout is provisional; views expose
strides so interchange need not force a copy. Benchmark allocation and build/query costs
separately; do not hide KD-tree construction in a competitor's query time.

## License boundary

ApexCloud source is MIT. Eigen is a separately installed dependency under its own
license (predominantly MPL-2.0). Reference projects are not linked into the core.
Future borrowed code must retain its applicable notices and cannot simply be relabeled
MIT. Check exact upstream revisions before importing any code. This research used
upstream branch snapshots; performance results must pin compiler/build/environment.

## I/O format references

The original readers/writers were checked against the [PCD format specification](https://pointclouds.org/documentation/tutorials/pcd_file_format.html) and [Stanford PLY format](https://graphics.stanford.edu/data/3Dscanrep/). Independent byte fixtures exercise field order, scalar widths and both PLY endiannesses. Unsupported PCD compression/counts are explicit errors.
