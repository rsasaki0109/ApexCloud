# Voxel implementation optimization experiment

This local experiment compared the previous tree-based implementation with the
adopted implementation on identical generated clouds. It is an internal algorithm
comparison, not a PCL comparison or a general performance guarantee. The raw results
are [voxel_optimization.csv](benchmarks/voxel_optimization.csv).

## Method

- Date: 2026-11-28, Linux x86-64, Intel Core i5-1145G7 @ 2.60 GHz,
  8 logical CPUs. Frequency scaling remained enabled; no CPU affinity was set.
- Compiler: Ubuntu GCC 13.3.0 (`c++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0`).
- Compilation: `c++ -std=c++20 -O3 -DNDEBUG`, repository include directory and
  system `/usr/include/eigen3`. No explicit CPU-specific flags or parallel backend.
- `PointCloud<float>`, 100,000 or 1,000,000 points, three coordinates drawn
  sequentially per point using `std::mt19937(42)` and
  `std::uniform_real_distribution<float>(-50,50)`. Each size resets the generator.
  A scalar `intensity` attribute is constant 3. Distribution sequences are tied to
  this compiler/standard library; C++ distributions need not match across vendors.
- Leaf sizes: 0.5 (mostly distinct cells) and 5.0 (8,000 populated cells).
- One untimed invocation of each implementation checks complete coordinate and
  attribute matrices for exact equality before timing. This also warms the kernels.
- Four timed invocations per implementation/configuration using
  `std::chrono::steady_clock`; the CSV records the **minimum of four**, in
  milliseconds. Output checksum consumption occurs after the timing interval.
  Each interval includes the complete filter call, including its output/internal
  allocations, but excludes input generation and checksum calculation.
- Measurements run sequentially within one executable: baseline exact, adopted
  exact, baseline representative, adopted representative, four runs of each.
  Outputs remain alive until after the end timestamp. No cache eviction occurs.
  The program validates output equality before collecting every configuration.

The baseline exact filter groups input indices in
`std::map<std::array<int64_t,3>, std::vector<size_t>>`, then computes incremental
means in original input order for XYZ and every attribute component. The adopted
filter stores one contiguous key/index record per point, uses stable lexicographic
key sorting, scans contiguous groups, and reuses a double attribute scratch vector.
Stable sorting preserves the exact original accumulation order. The implementation
uses a sort scratch buffer; the experiment does not count its allocations.

The representative baseline uses `std::map<key,size_t>` to detect occupied cells.
The adopted implementation uses a reserved `std::unordered_set` with mixed full
integer coordinates. Both retain the first input point and return representatives
in input order; neither averages attributes. Negative-coordinate floor semantics
and overflow guards remain identical in both algorithms.

## Recorded minima

| Points | Leaf | Output cells | Exact baseline ms | Exact adopted ms | Representative baseline ms | Representative adopted ms |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100,000 | 0.5 | 99,369 | 106.650 | 22.951 | 61.617 | 25.035 |
| 100,000 | 5.0 | 8,000 | 26.908 | 20.701 | 19.498 | 9.652 |
| 1,000,000 | 0.5 | 939,899 | 1,981.890 | 310.564 | 1,243.790 | 459.595 |
| 1,000,000 | 5.0 | 8,000 | 266.753 | 252.352 | 167.486 | 91.876 |

These minima suggest a substantial improvement for the mostly distinct-cell
workload. The exact filter's dense 1M-point result is close to the baseline;
its small difference should not be presented as a robust speedup. An earlier
unstable key/index sort trial regressed that workload and was replaced by stable
sorting before adoption. The raw evidence above contains only the final trial.

## Limits and checks

No median, maximum, confidence interval, allocation count, peak RSS, hardware
counter, or build-time measurement was captured in this experiment; none can be
reconstructed from these minima. Other processes and dynamic CPU frequency may
influence the results. This was an exploratory local experiment, without CPU
pinning, randomized run order, or cross-machine replication. It does not establish
performance for real LiDAR scans, multi-component attribute throughput, adversarial
hash inputs, or parallel execution.

The filter tests additionally check lexicographic exact cell ordering, negative
coordinates, first-input representative ordering, multi-component/zero-component
attributes, float/double behavior, invalid leaf sizes and voxel-key overflow.
The profiling harness checks exact full-output equality against the baseline on
all four measured configurations. ASan and UBSan checks accompany the correctness
suite; they do not supply performance numbers.
