# Bonxai voxel-grid comparison

The optional benchmark compares ApexCloud `VoxelHashMap<float>`, ApexCloud `HierarchicalSparseVoxelGrid<float>`, and Bonxai `VoxelGrid<float>` on equivalent occupied voxels and values. Measured runs completed for 1,000, 10,000, 100,000 and 1,000,000 voxels with one warmup and five measured repetitions. All 72 timing rows passed full output checks; matching cases produced identical checksums. Bonxai had the lowest median times for all three operations in both one-million-voxel distributions. The plain ApexCloud hash map had the lowest full-process peak RSS in the sparse case.

## Measured one-million-voxel results

The recorded run used an Intel Core i5-1145G7, x86-64 Linux, GCC 13.3.0 and `-O3 -DNDEBUG -std=c++20`, without `-march=native` or fast-math. Timing runs were single-threaded and executed sequentially on 2026-11-28. CPU isolation and frequency locking were not configured; the recorded one-minute system load was 2.54 before and 2.44 afterward on an eight-logical-CPU machine. Treat these results as this shared-machine run, rather than stable hardware limits.

Times below are medians in milliseconds from the five-repetition timing run. Peak RSS comes from a separate fresh process for each implementation/distribution, with one measured repetition and no warmup. The two measurements therefore describe different runs; RSS is not the timing run's per-operation memory usage.

| Distribution | Implementation | Insert ms | Find ms | Update ms | Full-process peak RSS MiB |
| :--- | :--- | ---: | ---: | ---: | ---: |
| dense | ApexCloud hash | 404.92 | 297.69 | 310.08 | 117.61 |
| dense | ApexCloud hierarchical | 38.93 | 45.92 | 44.70 | 68.42 |
| dense | Bonxai | 9.02 | 10.63 | 9.05 | 64.92 |
| sparse | ApexCloud hash | 411.10 | 301.88 | 300.96 | 117.47 |
| sparse | ApexCloud hierarchical | 243.81 | 120.40 | 117.19 | 556.00 |
| sparse | Bonxai | 15.92 | 30.56 | 12.96 | 330.13 |

The hierarchical ApexCloud grid was faster than its cell hash map in these six operation/distribution cases, but its low-occupancy block allocation raised sparse peak RSS substantially. Dense peak RSS was 68.42 MiB for ApexCloud hierarchical and 64.92 MiB for Bonxai; sparse peak RSS was 556.00 MiB and 330.13 MiB respectively. The cell hash map stayed near 117.5 MiB in both distributions, trading higher measured operation times for lower sparse process memory.

The dense input requires 1,954 occupied leaf blocks; the sparse input requires 125,000. Both hold the same one million active float values. This approximately 64-fold difference in occupied block count is a property of the dataset and helps interpret the block-based storage costs. The comparison does not measure allocations, cache misses or CPU instruction costs. It cannot attribute a percentage of runtime to a particular source-code feature.

All RSS numbers include the large common input and read-output buffers, runtime, setup and validation, as well as the tested grid. They are process high-water marks, not isolated grid payload, and should not be subtracted to claim precise data-structure allocation sizes. Each RSS case was measured once; there is no repeated-run RSS uncertainty estimate. Full timing minima/maxima and exact RSS KiB remain in the raw CSV files.

## Dependency and reproducibility

Bonxai is checked out separately at commit [`8ba04b20f34da1d066db48b88313be101e6ee10e`](https://github.com/facontidavide/Bonxai/tree/8ba04b20f34da1d066db48b88313be101e6ee10e). Its [license](https://github.com/facontidavide/Bonxai/blob/8ba04b20f34da1d066db48b88313be101e6ee10e/LICENSE) is MPL-2.0; ApexCloud and this original benchmark harness are MIT. No Bonxai implementation is copied into ApexCloud headers. Building this optional executable includes Bonxai's headers; building the core library does not require them.

From the ApexCloud source directory, with a separate Bonxai checkout:

```sh
c++ -O3 -DNDEBUG -std=c++20 -Iinclude -I/usr/include/eigen3 \
  -I/path/to/Bonxai/bonxai_core/include \
  benchmarks/bonxai_compare.cpp -o bonxai_compare
./bonxai_compare --sizes 1000,10000,100000,1000000 \
  --repeats 5 --warmup 1 > docs/benchmarks/bonxai.csv
```

The standalone include directory is `Bonxai/bonxai_core/include`; the benchmark needs no Bonxai linked library. `--distribution dense` or `--distribution sparse` selects one distribution. The `--implementation all|apexcloud_hash|apexcloud_hierarchical|bonxai` selector supports separate-process measurements. Tiny validation used `--sizes 17,1031 --repeats 1 --warmup 0`. Recorded full-run environment and compiler information are in [bonxai_environment.json](benchmarks/bonxai_environment.json). Shared-machine load and CPU frequency can affect times; runs should be scheduled sequentially, without treating that as CPU isolation.

## Sequential timing and RSS runner

The runner records timing CSV, exact executable SHA-256, Bonxai commit/worktree status, compiler declarations, machine details, load snapshots, commands, and optional separate-process GNU time logs:

```sh
python3 benchmarks/run_bonxai.py \
  --executable /path/to/bonxai_compare \
  --bonxai-source /path/to/Bonxai \
  --sizes 1000,10000,100000,1000000 --repeats 5 --warmup 1 \
  --rss-size 1000000 --compiler g++ \
  --cxxflags='-O3 -DNDEBUG -std=c++20' \
  --build-command='actual compiler command used'
```

Recorded results are [timings](benchmarks/bonxai.csv), [environment](benchmarks/bonxai_environment.json), [peak RSS](benchmarks/bonxai_rss.csv), and raw [GNU time logs](benchmarks/bonxai_rss_logs/). `--skip-rss` disables RSS jobs; otherwise the runner skips them if GNU time is unavailable. Build flags are caller declarations rather than facts recoverable from the executable. All subprocesses run sequentially. A tiny end-to-end runner fixture used 17 points for timings and RSS, writing only to the temporary work directory; those timings are not published as performance results.

## Equivalent operations and data

Resolution is exactly 0.25. All implementations compute `floor(world / resolution)` within each timed operation. Bonxai multiplies by its cached reciprocal; division and multiplication are equivalent for the selected binary-exact resolution and generated coordinates. Coordinates are centered around the origin and include negative values. Independent negative-coordinate and near-boundary fixtures check floor behavior before timing. Every generated point's coordinate is compared with the intended integer voxel in all three implementations.

Every point occupies a distinct voxel. Values are exact binary fractions, `float(i % 1021) / 8`; update writes that value plus 1.25. Data is block-major, x then y then z. Dense input fills all 512 cells of each 8×8×8 leaf before moving to the next block. Sparse input uses its eight corners, or 8/512 occupancy, before moving to the next block. Blocks are spatially contiguous; there are no artificially huge gaps between block coordinates. The final block can be partially filled. These are specified locality/occupancy patterns, not representative claims about all point clouds.

The timed operations are:

- **Insert:** set every voxel from an empty grid. All node, block and cell allocations occur inside this interval. Grid construction and accessor construction occur before it.
- **Find:** query every occupied voxel in the same order, writing the returned value to an equally sized preallocated float output array. Each output value and its checksum are verified afterward.
- **Update:** overwrite every existing voxel with its updated value through the same set-value API used for insertion. All occupied cells and the active-cell count are verified afterward.

Each repetition constructs a fresh grid, executes insert/find/update, and then destroys the grid. Construction, destruction, coordinate-validation setup, full output checks and checksum computation are excluded. Full validation also warms the grid before find/update. Warmup repetitions run all three operations and are discarded; measured repetitions report median/min/max. Min/max describe the observed range, not a confidence interval. Implementations run in fixed order, which can introduce allocator/cache/temperature effects. Bonxai uses one persistent accessor per grid, following upstream guidance; the accessor's node cache remains active during operations and validation.

`checksum` sums all voxel values deterministically; `error_count=0` is emitted only after full coordinate/value/count validation succeeds. The harness throws on a discrepancy. `active_cells` is checked against the unique voxel count. `expected_leaf_blocks` is a property of the generated data, not a claimed actual allocation count. The plain hash map does not allocate leaf blocks.

Six separate-process peak-RSS jobs were measured (one implementation and distribution per process), using `/usr/bin/time -v`, one measured repetition and no warmup. Full-process peak RSS includes generated inputs, executable/runtime, coordinate validation, output buffers, grid/accessor construction, insertion/read/update work and verification. It does not isolate live grid bytes or per-operation allocations. Bonxai's internal memory estimate, optional-cell payload sizes, process high-water RSS and true per-operation allocations have different scopes. At one million sparse voxels ApexCloud's hierarchical grid has about 125,000 leaf blocks, making this an intentionally substantial low-occupancy case. Ten million sparse voxels are omitted from defaults because their block storage can exceed several GiB; the CLI permits explicitly requested larger sizes.

## Architectural differences that affect interpretation

ApexCloud's hash map stores individual occupied cells in a standard unordered map with 64-bit coordinates. Its hierarchical grid hashes 8×8×8 block coordinates and stores 512 `std::optional<float>` values per block. This allows arbitrary value types and straightforward per-cell lifetime management. Optional metadata and alignment consume space beyond each float. Sparse occupancy therefore amortizes block storage over fewer active values. Both ApexCloud APIs validate finite world coordinates and 64-bit range during each operation; the benchmark includes that public-API work.

At this pinned Bonxai version, the default hierarchy has 8×8×8 leaf blocks and an inner grid of 4×4×4 leaf references. It uses separate occupancy masks, pooled leaf-value storage, a custom open-addressed root index and cached accessors. Consecutive accesses within a leaf or inner node can reuse cached nodes. The dense sequence has much more leaf reuse than the eight-corner sparse sequence. Its public discretization uses 32-bit coordinates; all benchmark coordinates lie safely within that range. These implementation/API differences remain part of the measured end-to-end operation rather than being normalized away.

The source suggests plausible reasons for the measured ordering: Bonxai's persistent accessor can bypass repeated upper-level lookups within a block, its separate masks avoid a `std::optional` flag per cell, and its leaf allocator amortizes allocations. ApexCloud's checked world-coordinate conversion, unordered-map lookup and optional-backed blocks execute different work. These are source-based hypotheses, not profiler findings. In particular, the larger sparse RSS is consistent with allocating many mostly empty blocks, but this run does not isolate the exact contribution of masks, allocator slack, node headers or alignment. Relevant pinned Bonxai sources are [VoxelGrid/accessors](https://github.com/facontidavide/Bonxai/blob/8ba04b20f34da1d066db48b88313be101e6ee10e/bonxai_core/include/bonxai/bonxai.hpp), [root index](https://github.com/facontidavide/Bonxai/blob/8ba04b20f34da1d066db48b88313be101e6ee10e/bonxai_core/include/bonxai/coord_map.hpp) and [leaf allocator](https://github.com/facontidavide/Bonxai/blob/8ba04b20f34da1d066db48b88313be101e6ee10e/bonxai_core/include/bonxai/grid_allocator.hpp); ApexCloud's implementation is in [grid.hpp](../include/apexcloud/spatial/grid.hpp).

A useful follow-up is shuffled access with the same voxels, varying leaf occupancy, missing-cell queries, and explicit coordinate-only lookup APIs. Those would isolate different costs; they are not implied by the current measurements. There is no basis here for labeling either implementation universally superior or less capable.
