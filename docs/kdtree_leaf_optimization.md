# KD-tree bucket-leaf measurements

The default leaf size of 16 improves all measured query workloads relative to
the previous one-point-node tree on this machine. On the real Boreas scan,
nearest improves **1.83×**, reused kNN17 **1.78×**, radius **1.33×**, and construction
**1.36×**. Construction is not universally faster: the repeated-coordinate
fixture takes **13.8% longer** (443.843 → 504.888 ms). These measurements do not
establish a universal best leaf size or performance across LiDAR datasets.

## Paired before/after results

Medians in milliseconds; speedup is baseline / bucket. Query timings contain
1,000 probes against an already-built index. Each row compares the same input,
probe sequence, ownership and output contract. Construction has three timed
repetitions; query rows have seven, after one warmup and with alternating order.

| Dataset | Workload | Previous tree | Bucket, leaf 16 | Speedup |
|---|---|---:|---:|---:|
| Volume, 1M | Build | 419.532 | 366.644 | 1.14× |
| Volume, 1M | 1,000 nearest | 1.896 | 0.923 | 2.05× |
| Volume, 1M | 1,000 kNN17 | 20.093 | 7.373 | 2.73× |
| Volume, 1M | 1,000 radius 0.5 m | 2.335 | 1.124 | 2.08× |
| Thin, 1M | Build | 542.732 | 391.344 | 1.39× |
| Thin, 1M | 1,000 nearest | 33.908 | 7.538 | 4.50× |
| Thin, 1M | 1,000 kNN17 | 42.248 | 10.854 | 3.89× |
| Thin, 1M | 1,000 radius 0.5 m | 1028.572 | 522.746 | 1.97× |
| Duplicates, 1M | Build | 443.843 | 504.888 | 0.88× |
| Duplicates, 1M | 1,000 nearest | 129.222 | 37.795 | 3.42× |
| Duplicates, 1M | 1,000 kNN17 | 341.967 | 136.247 | 2.51× |
| Duplicates, 1M | 1,000 radius 0.5 m | 192.133 | 102.849 | 1.87× |
| Boreas, 213,346 | Build | 64.691 | 47.724 | 1.36× |
| Boreas, 213,346 | 1,000 nearest | 1.888 | 1.030 | 1.83× |
| Boreas, 213,346 | 1,000 kNN17 | 11.040 | 6.195 | 1.78× |
| Boreas, 213,346 | 1,000 radius 0.5 m | 228.527 | 171.602 | 1.33× |

The large radius-query timings include every returned neighbor, result
allocation and distance/index sorting. Dense neighborhood output can dominate
that workload. These probes and k=17 differ from earlier experiments and the
external kNN10 adapter: timing values should not be compared across those
contracts.

## Leaf-size tradeoff on Boreas

Candidate medians in milliseconds, using the same scan and probes:

| Workload | Leaf 8 | Leaf 16 | Leaf 32 |
|---|---:|---:|---:|
| Build | 51.860 | 47.724 | 40.594 |
| 1,000 nearest | 0.998 | 1.030 | 1.201 |
| 1,000 kNN17 | 5.760 | 6.195 | 6.504 |
| 1,000 radius 0.5 m | 174.131 | 171.602 | 170.447 |

Leaf 8 has the lowest measured nearest and kNN17 medians on this scan; leaf 32
builds fastest and has the lowest radius median. Leaf 16 is an intermediate
default balancing build and query costs, rather than the optimum for every
operation. The constructor accepts a positive caller-selected leaf size for
workload-specific tuning. Baseline measurements are repeated beside each leaf
candidate, so cache/frequency variation between pairs is visible in the raw CSV.

The new tree owns coordinates reordered into contiguous leaves and retains the
original-index permutation. Construction temporarily holds a second coordinate
matrix. No reduction in peak RSS or construction memory is claimed.

## Evidence and environment

All measured probes passed exact full-output comparison, including indices,
distances, ties and radius membership; the first 32 probes also passed the
independent exhaustive oracle. The source below describes those checks.
[Raw synthetic samples](benchmarks/kdtree_leaf_synthetic.csv),
[raw Boreas samples](benchmarks/kdtree_leaf_boreas.csv),
[environment, source and binary hashes](benchmarks/kdtree_leaf_environment.json),
and [exact commands](benchmarks/kdtree_leaf_commands.json) preserve the evidence.

Measurements used GCC 13.3, Eigen 3.4, C++20 Release `-O3 -DNDEBUG`, one thread,
and an Intel Core i5-1145G7 on Linux. Runs were sequential after builds on a
shared host with dynamic frequency and no CPU affinity. No hardware performance
counter data was collected.

A [separate allocation-instrumented run](benchmarks/kdtree_leaf_allocations_boreas.txt)
reports **zero C++ allocations during nearest and pre-reserved `knn_into`
queries**, preserving their allocation contract after the layout change. Its
baseline predates the allocation API optimization and uses different probe
coordinates; its elapsed times are not the before/after leaf comparison above.
Radius, construction and convenience `knn` are not covered by that zero-allocation
claim.

## Benchmark contract and reproduction

`benchmarks/kdtree_leaf_compare.cpp` embeds the full original KD-tree from commit
`67cd66a4a7fd852ea626f40d8b682ec232e98ca9`, changing only its namespace. This
freezes the existing one-point-node implementation independently of later header
edits. The candidate uses the public `KDTree(cloud, leaf_size)` constructor with
8, 16 and 32 points per leaf. Both own a double coordinate snapshot, split on the
widest occupied axis and resolve distance ties by original point index.

Build cost includes coordinate copying and allocation but excludes destruction.
Queries time an already-built index, one caller, and the same deterministic probe
coordinates. The measured operations are scalar nearest, kNN with k=17 and a
pre-reserved per-caller workspace, and radius 0.5 including sorted returned
results and their allocations. Each operation consumes every returned index and
distance in a checksum. Radius and kNN output cardinality can affect relative
cost, especially in the duplicate fixture.

Before timing, every probe's full nearest, kNN and radius output is compared
between the frozen baseline and every candidate, including exact distances and
tie indices. For the first 32 probes an independent exhaustive distance scan,
sort and radius filter additionally checks all outputs. Inputs use ordinary
finite coordinate ranges; the core correctness suite separately covers extreme
coordinate magnitudes and invalid inputs.

The default is 100,000 points and 1,000 probes in each of a uniform volume, a
thin cloud and a repeated-coordinate cloud. Probes include exact source points
and displaced source points. A PLY input replaces the synthetic fixtures and
preserves its coordinates and point order. All candidates use identical input.
The published run uses 1,000,000 points per synthetic fixture and all 213,346
points of the [licensed Boreas fixture](lidar_evaluation.md), with 1,000 probes each.

Each operation has one unrecorded warmup. Seven query repetitions and three
build repetitions alternate baseline-first and candidate-first order. CSV stores
individual samples in milliseconds, rather than only an aggregate. Shared CPU
frequency, cache and background activity remain sources of measurement noise.
Do not infer universal speedups or regression thresholds from one run.

Reproduction, from the repository root:

```sh
cmake -S . -B ../../work/build-leaf -DCMAKE_BUILD_TYPE=Release -DAPEXCLOUD_BUILD_BENCHMARKS=ON
cmake --build ../../work/build-leaf --target apexcloud_kdtree_leaf_compare -j2
../../work/build-leaf/apexcloud_kdtree_leaf_compare --points 1000000 > leaf-synthetic.csv
../../work/build-leaf/apexcloud_kdtree_leaf_compare --input /absolute/path/to/scan.ply > leaf-real.csv
```

The executable also accepts `--scenario volume|thin|duplicates|all`, `--queries`,
`--repeats`, and `--build-repeats`. A quick correctness smoke run uses
`--points 1000 --queries 40 --repeats 1 --build-repeats 1`. Record the exact
source revision, compiler flags, binary hash, operating system and CPU alongside
published measurements. The measurements above were collected sequentially after
builds, without concurrent benchmark runs. Timings remain observations on one
shared host, not regression gates.
