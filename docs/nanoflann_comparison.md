# nanoflann exact-search comparison

nanoflann is a widely used header-only exact KD-tree (Open3D's KD search is
built on it). This compares it with ApexCloud on the same inputs, single
threaded, to locate where ApexCloud is and is not competitive. It is one host
and a small set of workloads, not a general ranking.

A later rerun with the root bounding-box bound is in
[the root-bounds report](kdtree_root_bounds.md); the tables below are the
original run.

## Setup

- nanoflann **2.0.2** (`79c9a8ad8b80bf32add3be4529a5bda250fd276b`, BSD-2-Clause),
  included from a separate checkout by the benchmark-only CMake option
  `APEXCLOUD_NANOFLANN_ROOT`; nothing is vendored and the core gains no dependency.
- `KDTreeSingleIndexAdaptor` with `L2_Simple_Adaptor<double>`, `DIM=3`, 32-bit
  indices, `n_thread_build=1`, `eps=0`, sorted radius results; leaf sizes 10
  (nanoflann default) and 16 (ApexCloud default). ApexCloud uses its defaults:
  16-point leaves and a reserved `QueryWorkspace` for kNN.
- Both index the same owned 3xN double matrix. nanoflann indexes it in place;
  ApexCloud copies it into an owning snapshot. A separate nanoflann row copies the
  matrix before building, matching ApexCloud's ownership.
- Each library uses its natural API: ApexCloud `nearest`, `knn_into` and
  `radius` (which returns a new vector each call); nanoflann `knnSearch` (k=1 for
  nearest) and `radiusSearch` into a reused vector.
- Datasets and probes are the ones in [the cell-bound report](kdtree_prune_optimization.md):
  the hash-pinned 213,346-point Boreas scan, and million-point volume, thin and
  1,024-position duplicate clouds; seed-7701 probes with 75% displaced.
- Seven query repeats (five or three for construction) after one untimed warmup.
  Each repeat rotates which implementation runs first. Shared cloud Xeon VM,
  GCC 13.3, `-O3 -DNDEBUG`, no architecture flags, no pinning.

## Validation

Before timing, for every query and both nanoflann leaf sizes: kNN (k=1,10,17,64)
and radius distances must be **bit-identical** between the libraries (both sum
squared x/y/z differences in double in the same order). Every returned index must
be valid and distinct, with its recomputed distance equal to the reported one, and
radius index sets must be equal. ApexCloud's `(distance, original index)` order is
checked, and an exhaustive oracle checked every query in all five datasets (index
and distance for ApexCloud; distances for nanoflann, which does not order ties).
Timed checksums mix returned distance bits and must agree between libraries.

## Results

Medians in milliseconds per batch; the last column is nanoflann time divided by
ApexCloud time, so **values above 1 mean ApexCloud is faster**. Ranges are in
[the summary CSV](benchmarks/nanoflann_summary.csv).

### Boreas, 1,000 queries

| Operation | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time (L10, L16) |
|---|---:|---:|---:|---:|
| build (ApexCloud snapshot vs nanoflann in place) | 35.946 | 30.212 | 27.857 | 0.840×, 0.775× |
| build, nanoflann also copying the matrix (L10) | 35.946 | 30.779 | — | 0.856× |
| nearest | 0.629 | 0.676 | 0.661 | 1.074×, 1.050× |
| knn1 | 0.607 | 0.656 | 0.646 | 1.081×, 1.065× |
| knn10 | 1.473 | 1.604 | 1.556 | 1.089×, 1.056× |
| knn17 | 2.041 | 2.281 | 2.161 | 1.118×, 1.058× |
| knn64 | 8.999 | 7.506 | 7.121 | 0.834×, 0.791× |
| radius 0.5 m | 89.247 | 70.912 | 68.262 | 0.795×, 0.765× |

### Boreas, 10,000 queries

| Operation | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time (L10, L16) |
|---|---:|---:|---:|---:|
| build (ApexCloud snapshot vs nanoflann in place) | 39.390 | 32.443 | 30.072 | 0.824×, 0.763× |
| build, nanoflann also copying the matrix (L10) | 39.390 | 33.871 | — | 0.860× |
| nearest | 7.157 | 8.111 | 7.941 | 1.133×, 1.110× |
| knn1 | 6.953 | 8.020 | 7.867 | 1.153×, 1.132× |
| knn10 | 17.563 | 20.232 | 19.551 | 1.152×, 1.113× |
| knn17 | 24.861 | 29.257 | 27.463 | 1.177×, 1.105× |
| knn64 | 92.148 | 80.863 | 75.972 | 0.878×, 0.824× |
| radius 0.5 m | 835.260 | 648.856 | 621.453 | 0.777×, 0.744× |

### Million-point volume

| Operation | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time (L10, L16) |
|---|---:|---:|---:|---:|
| build (ApexCloud snapshot vs nanoflann in place) | 350.454 | 260.383 | 247.096 | 0.743×, 0.705× |
| build, nanoflann also copying the matrix (L10) | 350.454 | 265.265 | — | 0.757× |
| nearest | 0.850 | 0.726 | 0.832 | 0.854×, 0.978× |
| knn1 | 0.741 | 0.775 | 0.813 | 1.046×, 1.097× |
| knn10 | 2.957 | 3.156 | 3.242 | 1.067×, 1.096× |
| knn17 | 3.951 | 4.515 | 4.560 | 1.143×, 1.154× |
| knn64 | 13.896 | 15.355 | 14.948 | 1.105×, 1.076× |
| radius 0.5 m | 1.039 | 0.954 | 0.970 | 0.918×, 0.933× |

### Million-point thin cloud

| Operation | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time (L10, L16) |
|---|---:|---:|---:|---:|
| build (ApexCloud snapshot vs nanoflann in place) | 268.076 | 227.560 | 212.777 | 0.849×, 0.794× |
| build, nanoflann also copying the matrix (L10) | 268.076 | 231.417 | — | 0.863× |
| nearest | 2.401 | 1.110 | 1.137 | 0.462×, 0.474× |
| knn1 | 2.316 | 1.111 | 1.136 | 0.480×, 0.490× |
| knn10 | 3.026 | 2.012 | 2.064 | 0.665×, 0.682× |
| knn17 | 3.457 | 2.780 | 2.784 | 0.804×, 0.805× |
| knn64 | 9.660 | 9.880 | 9.670 | 1.023×, 1.001× |
| radius 0.5 m | 243.400 | 231.340 | 216.548 | 0.950×, 0.890× |

### Million-point duplicates (1,024 positions)

| Operation | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann/ApexCloud time (L10, L16) |
|---|---:|---:|---:|---:|
| build (ApexCloud snapshot vs nanoflann in place) | 464.700 | 236.735 | 230.634 | 0.509×, 0.496× |
| build, nanoflann also copying the matrix (L10) | 464.700 | 238.090 | — | 0.512× |
| nearest | 16.476 | 15.770 | 14.970 | 0.957×, 0.909× |
| knn1 | 18.930 | 15.797 | 15.254 | 0.834×, 0.806× |
| knn10 | 38.105 | 16.231 | 15.110 | 0.426×, 0.397× |
| knn17 | 50.924 | 17.078 | 14.815 | 0.335×, 0.291× |
| knn64 | 77.686 | 17.902 | 15.208 | 0.230×, 0.196× |
| radius 0.5 m | 40.260 | 22.140 | 19.190 | 0.550×, 0.477× |

## Findings

- **ApexCloud is faster for small k on real LiDAR and volume data:** Boreas
  nearest/k1/k10/k17 by roughly 5–15% at both batch sizes, and volume kNN
  k1–k64 by roughly 5–15%. Volume `nearest` and radius favor nanoflann
  (leaf 10) by about 7–17%; thin-cloud k64 is even.
- **nanoflann is faster elsewhere:**
  - Construction in every dataset (1.2–2.0×, about 1.2× even when it also copies
    the matrix).
  - Boreas k64 and radius queries (1.14–1.34×).
  - Thin clouds for small k (about 2× for nearest).
  - Duplicate-heavy data (2.3–5.1× for k10–k64).
- Likely causes, from reading nanoflann's source (not separately measured):
  - Search starts from the query's distance to the root bounding box.
  - Nodes store the actual child extents along the split axis (`divlow`/`divhigh`),
    giving tighter bounds than split planes. This matters most for the thin cloud,
    whose y/z extents are smaller than the probe offset.
  - Midpoint splits with partitioning build faster than ApexCloud's median
    `nth_element` with index tie-breaking.
  - `radiusSearch` reuses the caller's vector.
  - On duplicates nanoflann accepts only strictly closer points and leaves the
    order among equal distances unspecified. ApexCloud must visit every
    equal-distance point to return the lowest original indices, which is the cost
    of its deterministic tie contract.
- ApexCloud therefore is **not** the fastest exact KD search overall: it wins
  small-k queries on the measured LiDAR and uniform workloads and loses
  construction, large-k, radius, thin and duplicate-heavy workloads to nanoflann.

## Reproduce

```sh
git clone https://github.com/jlblancoc/nanoflann work/ext/nanoflann
git -C work/ext/nanoflann checkout 2.0.2
cmake -S . -B work/build-release -DCMAKE_BUILD_TYPE=Release -DAPEXCLOUD_BUILD_BENCHMARKS=ON \
  -DAPEXCLOUD_NANOFLANN_ROOT=work/ext/nanoflann
cmake --build work/build-release --target apexcloud_nanoflann_compare
python3 benchmarks/run_nanoflann.py --work work --output results
python3 benchmarks/report_nanoflann.py results/nanoflann_boreas.csv \
  results/nanoflann_boreas_q10000.csv results/nanoflann_synthetic.csv --output summary.csv
```

Evidence: [Boreas 1K](benchmarks/nanoflann_boreas.csv), [Boreas 10K](benchmarks/nanoflann_boreas_q10000.csv),
[synthetic](benchmarks/nanoflann_synthetic.csv), [summary](benchmarks/nanoflann_summary.csv) and
[environment, commands and hashes](benchmarks/nanoflann_environment.json). The run's recorded
`apexcloud_revision` is the merge base `30bf5d4`. The adapter source was committed
afterwards in `4ee7635`, unchanged; its SHA-256 is recorded.
