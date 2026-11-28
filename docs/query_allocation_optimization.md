# Reusable exact KD queries

`nearest(q)` keeps its optional-value API and now tracks one scalar incumbent on
the recursion stack. It performs no C++ or Eigen heap allocation for a valid query.
An empty tree still validates the query before returning `std::nullopt`.

For repeated kNN queries, callers can retain the candidate heap and result buffer:

```cpp
apexcloud::KDTree<double> tree(cloud);
apexcloud::KDTree<double>::QueryWorkspace workspace;
workspace.reserve(17);
for (Eigen::Index j = 0; j < queries.cols(); ++j) {
  const auto& hits = tree.knn_into(queries.col(j), 17, workspace);
  // Consume hits here, before reusing workspace.
}
```

Each concurrent caller needs its own workspace; the immutable tree remains shared.
`reserve(k)` prepares both buffers. Queries requesting a larger result count can
allocate to grow them. The returned vector belongs to the workspace and its contents
are replaced by the next query. Use `const auto&`, because `auto` copies the vector
and introduces a caller allocation. `knn(q,k)` remains a return-by-value convenience
API and allocates its own buffers. No changes to radius or batch output ownership
are implied by this optimization.

The same widest-occupied-axis tree construction and owning coordinate snapshot
are retained. Candidate comparisons and pruning retain binary-scaled squared
distances, including ordering when public doubles overflow or underflow. Equality
at a pruning plane visits the other branch to preserve lowest-original-index ties.
The result contract is exact neighbors ordered by distance, then original index.

## Reproduction

`benchmarks/query_allocation_compare.cpp` contains the pre-change KD-tree from
`f874fb2009542ad1c5082f0bd829e50c345735b9` in an isolated namespace. Both versions
are compiled into the same executable with identical flags and receive identical
point clouds and queries. Tree construction, workspace reservation, I/O, brute-force
verification and reporting are outside the measured query regions.

```sh
c++ -std=c++20 -O3 -Iinclude -I/usr/include/eigen3 \
  benchmarks/query_allocation_compare.cpp -o query_allocation_compare
./query_allocation_compare 100000 1000 3 17
./query_allocation_compare 100000 1000 3 17 --input /path/to/cloud.ply
```

Arguments are point count, query count, repeats and k. Synthetic runs use volume,
thin and duplicate-coordinate inputs with seed 42. For an external PLY, all loaded
points are used (the first argument is ignored); queries sample source points and
add independent uniform offsets in [-0.1, 0.1] on each axis. Record the dataset
provenance, units and checksum alongside external-input results. These are
controlled local queries, not an end-to-end registration benchmark.

The benchmark prints compiler/Eigen versions, sizes, warmup count and CSV timings,
allocation counts and consumed-output checksums. Each method has one untimed
warmup; order alternates between repeats. Every returned neighbor contributes both
index and squared distance to the checksum; before/after checksums must match.
Up to 32 queries per shape are independently checked against a long-double
brute-force sort by distance and original index. This oracle uses ordinary-range
inputs; spatial unit tests separately exercise overflow/underflow and deterministic
ties. Long-double precision varies by compiler/platform.

Replaceable ordinary and aligned C++ `new`/`new[]` operators count allocations only
inside query loops. In optimized methods the benchmark also disables Eigen malloc
with `EIGEN_RUNTIME_NO_MALLOC`; assertions are enabled explicitly in this benchmark
even when a build supplies `NDEBUG`. This covers Eigen's separate malloc path,
which overriding C++ operators alone would miss. It does not claim to trace every
possible C allocation by the C++ runtime. Valid queries with preallocated workspace
must report zero C++ allocations and pass Eigen's malloc guard.

## Measured allocation counts and timings

The recorded run used GCC 13.3, Eigen 3.4 and an Intel Core i5-1145G7 on Linux.
Each table entry is the median of seven repetitions of 1,000 queries, after one
warmup, with one thread and k=17. Synthetic clouds contain 1,000,000 points;
the real Boreas scan contains 213,346. Both versions ran in the same executable,
with method order alternating between repetitions. See the
[environment and source hashes](benchmarks/optimization_environment.json),
[exact commands](benchmarks/optimization_commands.json),
[synthetic raw output](benchmarks/query_allocations_synthetic.txt),
[Boreas raw output](benchmarks/query_allocations_boreas.txt) and
[dataset provenance](benchmarks/lidar_boreas_provenance.json).

| Input | Query | Before median (ms / 1,000) | After median (ms / 1,000) | Before / after |
|---|---|---:|---:|---:|
| Volume | nearest | 4.509213 | 3.987520 | 1.131x |
| Volume | kNN, k=17 | 21.194262 | 20.760137 | 1.021x |
| Thin | nearest | 2.670215 | 2.589622 | 1.031x |
| Thin | kNN, k=17 | 11.608571 | 11.172517 | 1.039x |
| Duplicates | nearest | 311.908375 | 299.250547 | 1.042x |
| Duplicates | kNN, k=17 | 378.981023 | 399.596160 | 0.948x |
| Boreas | nearest | 3.186257 | 3.542427 | 0.899x |
| Boreas | kNN, k=17 | 11.124212 | 10.000845 | 1.112x |

The ratio divides the two independently computed medians; values below 1 mean
the new method took longer. Boreas nearest and duplicate-cloud kNN regressed
in this sample, even though allocations were eliminated. The host was shared,
CPU affinity was not pinned and CPU frequency varied, so these timings are noisy
observations rather than a blanket speedup claim or a regression threshold.
Duplicate inputs also require extensive exact tie handling; allocation removal
does not reduce the number of candidates that geometry requires visiting.

Across every measured shape and repetition, baseline nearest performed 2 C++
allocations per query (2,000 per region), while scalar nearest performed zero.
Baseline k=17 performed 7 per query (7,000 per region), while preallocated
`knn_into` performed zero. All optimized regions also passed Eigen's malloc guard;
all before/after output checksums matched. Eliminating these query allocations is
the established result; improvements to elapsed time depend on the workload and
need further measurement on dedicated hardware.
