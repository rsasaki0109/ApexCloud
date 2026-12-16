# Changelog

All notable changes are listed here. Versions follow [Semantic Versioning](https://semver.org/);
before 1.0 the API, the custom compression format and the defaults can still change in a
minor release.

## Unreleased (development version 0.1.0)

No release has been made yet. This section records what the development branch contains
so far: a C++20 header-only library with Eigen as its only required dependency. See the [feature table](README.md#features-and-supported-algorithms) for
the delivered algorithms and what is not implemented yet.

### Library

**Core and I/O**
- `PointCloud` (float or double) with named attribute channels.
- Strided `PointCloudView`.
- Compensated statistics and transforms.
- PCD reader and writer: ASCII, binary and LZF `binary_compressed`.
- PCD `COUNT` > 1 fields become multi-row channels (for example a 33-row `fpfh`), and are
  written back with `COUNT` = rows.
- Repeated `_` padding fields are skipped.
- The PCD formats are cross-checked with PCL 1.14 in both directions
  (`benchmarks/pcd_pcl_interop.cpp`):
  - XYZI in `binary_compressed`;
  - XYZ + FPFH33 in all three encodings.
- PLY readers (ASCII and binary, either endianness).
- Little-endian writers.

**Filters**
- Exact and representative voxel downsampling, uniform, stride, random and
  farthest-point sampling.
- Pass-through and crop box.
- Statistical and radius outlier removal.

**Spatial search**
- Exact KD-tree:
  - nearest, kNN and radius search, plus capped radius counts;
  - batch queries and reusable workspaces;
  - threaded build;
  - tight-box bounds for queries far from the points.
- Octree, incremental spatial hash grid and sparse block voxel grid.

**Features and geometry**
- Normals and curvature.
- FPFH.
- PCA and point-to-line/plane distances.
- Voxel change detection.

**Segmentation**
- Plane RANSAC.
- Euclidean clustering and DBSCAN.

**Registration**
- Point-to-point ICP, point-to-plane ICP, GICP and VGICP:
  - Huber and Cauchy kernels;
  - thread-count deterministic;
  - stop when the predicted relative cost decrease is small (`relative_cost_tolerance`).
- GICP overload that takes a prepared target tree and covariances.
- Point-to-distribution NDT (`NDTVoxelMap`, `ndt`, `ndt_score`):
  - reweighted Gauss-Newton (majorise-minimise) steps;
  - 1/7/27-voxel scoring;
  - thread-count deterministic.
- `LocalMapOdometry` with a keyframe voxel map or point map and optional constant-velocity
  deskew.
- Feature RANSAC global registration.
- The Gauss-Newton kernel (GICP, VGICP, point-to-plane, NDT) also stops on a
  correspondence 2-cycle and keeps the lower-cost pose; found by the WebAssembly test run.

**Compression**
- Lossless XOR/varint compression with CRC32.

**Version**
- `apexcloud/version.hpp`: `APEXCLOUD_VERSION_*` macros, `apexcloud::version` and
  `apexcloud::version_string`.

### Packaging and checks
- Installable CMake package `apexcloud::apexcloud` with a same-major version file. CI
  builds an installed consumer on Linux, macOS and Windows.
- Every public header is compiled on its own (`apexcloud_header_check`).
- `APEXCLOUD_STRICT_WARNINGS` builds tests, examples and header checks with
  `-Wall -Wextra -Wpedantic -Werror` on GCC/Clang; CI enables it on Linux and macOS.
- Sanitizer CI jobs: AddressSanitizer + UndefinedBehaviorSanitizer, and
  ThreadSanitizer.
- WebAssembly CI job: the whole test suite under Node (Emscripten, pthreads), and a
  browser demo published to GitHub Pages from `main` (`web/`).

### Measured results
Every number comes from the linked document, measured on the stated host. Each result is
a like-for-like comparison against the named library and is not a general claim.
- [Registration variants](docs/registration_variants.md), against Open3D and small_gicp:
  - Point-to-plane ICP is 1.4–1.6× faster than Open3D.
  - VGICP is on par with small_gicp.
  - Huber GICP is 10–11% slower than small_gicp.
- [NDT](docs/ndt.md), against PCL 1.14 on two Boreas sequences at 1 m and 2 m resolution:
  - Accuracy and drift match PCL.
  - The single-threaded median per pair is 1.2–1.6× shorter in three settings and 8% longer
    in the fourth (Aeva, 1 m), where the reweighted steps need many iterations.
- [KD-tree against nanoflann](docs/broad_evaluation.md):
  - Far queries are within 4–26% of nanoflann for k ≤ 10, and faster for k64 and radius.
  - Near LiDAR queries pay a few percent for the box test; the follow-up found no layout
    that removes it.
- [Local-map odometry](docs/registration_variants.md): the point map with deskew reaches
  1.25% drift on the Aeva sequence, against 1.35% for the voxel map, at 1.8–2.9× the time.
  The voxel map stays the default.

### Known limitations
- Not a PCL replacement:
  - no distribution-to-distribution NDT, loop closure or surface reconstruction;
  - PLY list properties are skipped rather than read as channels;
  - no Python, ROS 2 or CUDA adapters.
- Local measurements are Linux x86-64 only. CI runs, but does not time, macOS, Windows
  and ARM64.
