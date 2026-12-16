# ApexCloud

**Point cloud processing, reengineered for performance.**

ApexCloud is a C++20, header-only point cloud library with Eigen as its only
required external library. It implements compact storage, strict I/O, filtering,
spatial search and selected geometry, segmentation and registration algorithms.

**Status: experimental initial implementation.** This is not yet a complete PCL
replacement. The table below distinguishes delivered algorithms from the roadmap.
The API and custom compression format are not yet stable. No release has been
made yet; the development version is 0.1.0 (`apexcloud/version.hpp`). See the
[changelog](CHANGELOG.md) for what it contains.

## Design philosophy

- Measure before optimizing. Keep raw measurements and comparison conditions.
- Compact XYZ coordinates, separate attributes and non-owning strided views.
- Direct numerical kernels with explicit parameter and degeneracy contracts.
- No PCL, Boost, FLANN, Open3D or ROS dependency in the library target.
- Portable baseline code; no exported `-march=native`, mandatory AVX or CUDA.
- Correctness before speed: analytical tests and independent brute-force oracles.

Measured [external comparisons](docs/comparisons.md) include PCL, small_gicp,
Bonxai and Cloudini. [Real LiDAR evaluation](docs/lidar_evaluation.md) uses a
hash-pinned Boreas scan with an explicit data license.

See [research](docs/research.md), [architecture](docs/architecture.md) and
[development rules](AGENTS.md).

**Try it in the browser:** the [WebAssembly demo](https://rsasaki0109.github.io/ApexCloud/)
runs the registration methods on a synthetic scene or your own PLY/PCD file
locally and checks them against a known motion. The same CI job runs the whole
test suite under WebAssembly ([details](docs/web_demo.md)).

## Features and supported algorithms

| Area | Implemented | Not implemented yet |
|---|---|---|
| Core | float/double PointCloud, const-safe strided PointCloudView, named component channels, bounds, compensated centroid/population covariance, affine transform, in-place/reusable-output transform, concatenate, indexed extraction | Exact heterogeneous typed channels; complete reusable-output API for all algorithms |
| I/O | PCD ASCII/binary/binary_compressed (LZF) read and write, with COUNT > 1 fields as multi-row channels (e.g. 33-bin FPFH); checked against PCL 1.14 in both directions; PLY ASCII/binary little/big-endian readers; little-endian writers; scalar PLY properties | PLY list/multi-row properties as channels, mesh preservation, packed RGB bit semantics |
| Filtering | Exact voxel centroid, representative voxel sampling, spatial uniform sampling, index-stride sampling, seeded random sampling, pass-through, crop box, statistical/radius outlier removal, NaN/Inf removal, farthest point sampling | Bounded-memory streaming approximate voxel centroid |
| Spatial | Exact KD-tree and real octree nearest/kNN/radius, capped radius count, KD batch queries and reusable kNN workspace, incremental spatial hash grid with stable IDs, voxel hash map, two-level sparse 8³-block voxel grid | Incremental KD/octree mutation, lock-free concurrent updates |
| Geometry/features | PCA, neighborhood normal/covariance-based curvature, FPFH (33-bin, threaded, deterministic), point-to-line/plane distances, voxel occupancy change detection | PFH, SHOT, ISS, convex hull |
| Segmentation | Seeded plane RANSAC with TLS refinement, Euclidean clustering, DBSCAN | Generic model RANSAC, line/sphere/cylinder models, region growing, ground extraction |
| Registration | Rigid point-to-point ICP, point-to-plane ICP, plane-to-plane GICP and voxelized GICP (VGICP, 1/7/27-voxel search), point-to-distribution NDT (1/7/27-voxel scoring), Huber/Cauchy robust kernels, all threaded and thread-count deterministic; scan-to-local-map odometry (`LocalMapOdometry`, keyframe voxel or point map, optional deskew); feature RANSAC global registration (deterministic), constant-velocity deskew with SE(3) exp/log, distance correspondence rejection, final RMSE/fitness | Distribution-to-distribution NDT, TEASER-style certifiable registration, loop closure |
| Advanced | Lossless XOR/varint compression with CRC32, incremental point/hash updates, voxel change detection | Probabilistic occupancy mapping, ray casting, surface reconstruction |
| Parallel | Explicit std::jthread static chunks; parallel normal estimation and query benchmark | Persistent pool, runtime SIMD dispatch, OpenMP backend |
| Ecosystem | Installable CMake package, standalone examples, CI workflows, benchmark/report tools | Python/NumPy bindings, ROS2 adapters, CUDA backend, PCL conversion utilities |

## Installation

Requires a C++20 compiler, CMake 3.20+, Eigen 3.3+ (including 5.x) and the platform's standard
thread library. Eigen 3.4 / GCC 13 is used for the included local measurements.

```sh
# Ubuntu/Debian
sudo apt-get install cmake g++ libeigen3-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
cmake --install build --prefix /your/prefix
```

On macOS install Eigen with `brew install eigen`. Windows can use
`vcpkg install eigen3:x64-windows` and the vcpkg CMake toolchain. CI definitions
cover Linux, macOS and Windows; local validation is Linux x86-64. ARM64 is an
intended portable target; no local ARM64 results are claimed.

Consumer CMake:

```cmake
find_package(ApexCloud 0.1 CONFIG REQUIRED)
target_link_libraries(my_application PRIVATE apexcloud::apexcloud)
```

Or use `add_subdirectory(ApexCloud)` and the same target. Do not manually include
optional benchmark dependencies in your application's ApexCloud configuration.

## Quick start

```cpp
#include <apexcloud/apexcloud.hpp>

auto cloud = apexcloud::read_pcd("scan.pcd");
auto finite = apexcloud::remove_nonfinite(cloud);
auto filtered = apexcloud::voxel_downsample(finite, 0.1);
auto normals = apexcloud::estimate_normals(filtered, 20);

apexcloud::KDTree tree(filtered);
auto neighbors = tree.knn(Eigen::Vector3f(0, 0, 0), 10);
// For repeated queries, reserve once and reuse both result and candidate buffers.
apexcloud::KDTree<float>::QueryWorkspace workspace;
workspace.reserve(10);
const auto& reused = tree.knn_into(Eigen::Vector3f(0, 0, 0), 10, workspace);
// Reusing the workspace overwrites the result `reused` refers to.
const auto& nearby = tree.radius_into(Eigen::Vector3f(0, 0, 0), 0.5f, workspace);
apexcloud::write_ply("filtered.ply", filtered, apexcloud::IoEncoding::binary);
```

KD-tree leaves contain at most 16 points by default. `KDTree(cloud, leaf_size)`
accepts a positive size to trade construction against query work; see the
[measured leaf-size comparison](docs/kdtree_leaf_optimization.md). Original input
indices and deterministic distance/index ordering are preserved.

Each coordinate column is one point. Attributes have matching point columns:

```cpp
apexcloud::PointCloud<double> cloud(100);
cloud.points.setRandom();
cloud.attributes["intensity"] = Eigen::MatrixXd::Ones(1, 100);
cloud.attributes["normal"] = Eigen::MatrixXd::Zero(3, 100);

// Borrow packed XYZ or external SoA without copying.
float packed_xyz[] = {1, 2, 3, 4, 5, 6};
apexcloud::PointCloudView<float> view(packed_xyz, 2);
auto center = apexcloud::centroid(view);

Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
matrix(0, 3) = 1;
apexcloud::transform_inplace(cloud, matrix);
apexcloud::PointCloud<double> output;
apexcloud::transform_into(cloud, matrix, output); // reuse on subsequent same-shape calls
```

View storage must outlive the view. Attributes are opaque numeric channels using
coordinate precision: float timestamps do not preserve exact large integers.
Transforms preserve attributes unchanged; rotate normal channels explicitly.
Voxel centroids average attributes, so use representative sampling for categorical
labels or colors. I/O writers accept only single-component channels and reject
multi-component channels instead of silently flattening them.

Queries return `{index, squared_distance}`, sorted by distance then index. KD-tree
and octree own immutable coordinate snapshots. Rebuild after input changes. Public
squared distances can saturate at infinity/zero for extreme double coordinates;
internal comparisons evaluate distances with exact power-of-two scaling beyond
that range, so ordering and ties are preserved at any finite scale.
Statistics/search reject nonfinite coordinates. Normal estimation returns a
`valid` byte per point, NaN normal/curvature for degenerate neighborhoods, and
includes the query point in its `k` neighbors. An optional viewpoint orients normals.
DBSCAN `min_points` includes self; radius-outlier counts exclude self. ICP is local,
requires adequate initialization and rejects collinear fits; `converged` alone is
not proof of a correct alignment. `rmse` and `fitness` describe the final transform.

Run `build/apexcloud_pipeline [input.pcd] [output.ply]` for a complete example.

### Registration without an initial guess

```cpp
// Coarse clouds for the global stage (voxel v), finer ones for refinement.
auto src = apexcloud::voxel_downsample(source, v), tgt = apexcloud::voxel_downsample(target, v);
auto sn = apexcloud::estimate_normals(src, 20), tn = apexcloud::estimate_normals(tgt, 20);
auto sf = apexcloud::compute_fpfh(src, sn.normals, 5 * v), tf = apexcloud::compute_fpfh(tgt, tn.normals, 5 * v);
apexcloud::FeatureRANSACOptions ransac;
ransac.max_correspondence_distance = 1.5 * v;
auto coarse = apexcloud::feature_ransac(src, sf.histograms, tgt, tf.histograms, ransac);
apexcloud::GICPOptions options;
options.max_correspondence_distance = 2 * v;
auto fine = apexcloud::gicp(fine_source, fine_target, options, coarse.transformation);
```

`compute_fpfh`, `feature_ransac` and `gicp` give identical results for any
`threads` value. `feature_ransac` is seeded (`options.seed`) and reports
`converged = false` when no consensus is found. For moving LiDAR, `deskew(cloud,
times, motion, duration)` removes intra-scan motion under constant velocity, for
example with the previous frame-to-frame estimate. `KDTree::radius_count(q, r,
cap)` counts neighbours and stops at `cap`. `build/apexcloud_registration
[source.ply target.ply [voxel]]` runs the whole pipeline; without arguments it
registers a synthetic scene under a known motion.

## Benchmark results

Published local data, environment and limitations:

- [External comparison overview](docs/comparisons.md)

- [AoS / SoA / AoSoA measurements and chart](docs/layout_results.md)
- [Algorithm and optional PCL comparisons](docs/benchmark_results.md)
- [small_gicp search, voxel, normals and ICP comparison](docs/small_gicp_comparison.md)
- [Bonxai sparse grid timing and peak RSS](docs/bonxai_comparison.md)
- [Cloudini lossless and quantized compression](docs/cloudini_comparison.md)
- [Measured KD-tree split optimization](docs/kdtree_optimization.md)
- [KD-tree cell bounds, leaf rejection and candidate sets](docs/kdtree_prune_optimization.md)
- [nanoflann exact-search comparison](docs/nanoflann_comparison.md)
- [KD search root bounding-box bound](docs/kdtree_root_bounds.md)
- [KD construction, coincident points, k64 and radius reuse](docs/kdtree_build_optimization.md)
- [KD radius output and tie-aware splits](docs/kdtree_ties_optimization.md)
- [Threaded KD construction and batch queries](docs/kdtree_threads.md)
- [Evaluation on additional LiDAR scans](docs/multidataset_evaluation.md)
- [Generalized-ICP and small_gicp comparison](docs/gicp.md)
- [KD split rules and the Aeva gap](docs/kdtree_split_rules.md)
- [Threaded construction, GICP and Aeva follow-up](docs/kdtree_gap_followup.md)
- [Real-data evaluation (six Boreas sequences, real GICP pairs)](docs/real_data_evaluation.md)
- [Erratum: Aeva fixture record layout](docs/aeva_layout_erratum.md)
- [Real-sequence odometry and point features vs PCL](docs/odometry_and_features.md)
- [Deskew and global registration (vs Open3D)](docs/deskew_and_global_registration.md)
- [Point-to-plane ICP, robust kernels, VGICP and local-map odometry (vs small_gicp and Open3D)](docs/registration_variants.md)
- [NDT registration (vs PCL 1.14)](docs/ndt.md)
- [Browser demo and WebAssembly test run](docs/web_demo.md)
- [Open3D and Stanford object scans](docs/broad_evaluation.md)
- [Measured voxel implementation optimization](docs/voxel_optimization.md)
- [Voxel centroids: radix sort and fast exact keys](docs/voxel_radix_optimization.md)
- [Raw CSV and environment](docs/benchmarks/)

There is no blanket claim of outperforming PCL or achieving a 2–10× speedup.
The layout microbenchmark does not establish a universal best storage format.
The standalone centroid kernels differ from the compensated library statistic.
PCL comparisons use the same generated coordinates and leaf size. `PCL_NO_PRECOMPILE`
rebuilds the compared template kernels with the adapter compiler/flags; supporting
PCL shared libraries remain distribution packages.
output equivalence is checked before a successful run is accepted. PCL bounding
voxel grids exceeding its signed 32-bit range are excluded from voxel comparison.

```sh
cmake -S . -B build-bench -DCMAKE_BUILD_TYPE=Release \
  -DAPEXCLOUD_BUILD_BENCHMARKS=ON
cmake --build build-bench --parallel 2
python3 benchmarks/run.py --build build-bench --output results \
  --sizes 1000 10000 100000 1000000 10000000 \
  --distributions uniform clustered sparse skewed --threads 1 4
./build-bench/apexcloud_layout --sizes 1000,10000,100000,1000000,10000000 \
  --warmup 2 --repeats 7 > results/layout.csv
python3 benchmarks/report.py results/layout.csv --metadata results/environment.json
python3 benchmarks/algorithm_report.py results/algorithms.csv --metadata results/environment.json
# After all external runners have produced their CSVs:
python3 benchmarks/summary.py
```

Enable optional PCL comparisons with `-DAPEXCLOUD_BENCHMARK_PCL=ON` (requires PCL
common/filters/kdtree, and its transitive dependencies, for the benchmark executable
only). This is not a runtime/core dependency. Other upstream comparison checkouts
are also optional and external; set `APEXCLOUD_SMALL_GICP_ROOT`,
`APEXCLOUD_BONXAI_ROOT`, or `APEXCLOUD_CLOUDINI_ROOT` plus
`APEXCLOUD_CLOUDINI_LIBRARY` when building benchmarks. See each linked comparison
for pinned revisions, build commands, equivalent contracts and measured limitations.
Pass `--pcd /path/to/lidar.pcd` for local real data. KITTI/SemanticKITTI raw `.bin`
conversion is not implemented; convert externally to PCD and observe dataset terms.
No real LiDAR accuracy/performance result is claimed without running that dataset.
Peak RSS and allocation counts are not yet in the CSV; use OS/heap profilers and
record their overhead. Normal timings currently cap point counts at 100K. Query
throughput uses query count (`n`); the indexed cloud size is recorded as `input_n`.

## Testing and CI

```sh
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug \
  -DAPEXCLOUD_SANITIZER=address,undefined
cmake --build build-asan --parallel 2
ctest --test-dir build-asan --output-on-failure
# Separate build: -DAPEXCLOUD_SANITIZER=thread
```

`-DAPEXCLOUD_STRICT_WARNINGS=ON` (GCC/Clang) builds tests, examples and the
per-header checks with `-Wall -Wextra -Wpedantic -Werror`. The checks compile each public
header in its own translation unit; CI enables this option on Linux and macOS.

Tests use analytical statistics/geometry, known transforms, randomized brute-force
neighbor oracles, malformed independent binary fixtures, float/double edge cases,
attribute invariants, negative cells and dynamic grid updates. Release checks stay
active without relying on `assert`. CI uploads benchmark artifacts without failing
on noisy hosted-runner performance thresholds. See [validation](docs/validation.md)
for actual local checks and environment limitations.

## Roadmap

1. Stabilize typed attributes, reusable query buffers and measured data layout.
2. Expand equivalent PCL/small_gicp comparisons, allocation/RSS/build-time metrics,
   and licensed real LiDAR fixtures on dedicated hardware.
3. Complete descriptors, geometric models and robust registration in dependency order.
4. Add mapping, reconstruction and standardized/comparative compression evaluation.
5. Add optional Python/NumPy, ROS2 and CUDA adapters without changing core dependencies.

## License

ApexCloud code is [MIT](LICENSE). Eigen and optional comparison libraries retain
their own licenses. Reference design and license notes are in [research](docs/research.md).
