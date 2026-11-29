# Threaded KD construction and batch queries

## API

- `KDTree(cloud, leaf_size = 16, threads = 1)`, where `threads = 0` means
  hardware concurrency. After each split of a node with at least 32,768 points,
  its two subtrees are built concurrently into separate node arrays (up to
  log2(threads) levels deep) and then spliced in preorder. Record ranges are
  disjoint and each is processed exactly as in a serial build, so the tree and
  every query result are identical for any thread count.
- `batch_knn(queries, k, threads = 1)` and `batch_radius(queries, r, threads = 1)`
  split the query columns into one contiguous chunk per thread, each with its own
  `QueryWorkspace`. A worker exception, such as a nonfinite query, is rethrown
  after all workers join.
- Existing calls are unchanged: the new parameters default to one thread.

## Tests

A 90,000-point cloud with exact ties is built with 1, 2, 3, 4 and hardware
threads. Threaded batch kNN/radius and nearest results must equal the
single-thread results exactly. Other tests cover nonfinite queries inside a
threaded batch, empty batches and invalid leaf sizes. All 12 suites pass in
Release, ASan/UBSan, TSan, Eigen 5.0.0, GCC and Clang
`-march=native -ffp-contract=fast`, and the PCL/small_gicp build.

## Measurements

`benchmarks/kdtree_threads.cpp` compares every threaded result with the
single-thread result (indices and distance bits) before timing. It ran 20,000
probes (seed 7701, 75% displaced), with radius 0.5 m on Boreas and 1.0 on the
volume cloud, using seven repeats after one warmup and rotating the thread-count
order. nanoflann 2.0.2's own concurrent construction (`n_thread_build`, leaf 10,
in place) is timed on the same coordinates for reference. The host is a shared
cloud VM with 4 vCPUs, so scaling depends on its load.

| Dataset | Operation | Implementation | Threads | Median ms | Range ms | Speedup vs 1 thread |
|---|---|---|---:|---:|---|---:|
| Boreas | batch kNN10 | apexcloud | 1 | 33.500 | 29.257–39.443 | 1.00× |
| Boreas | batch kNN10 | apexcloud | 2 | 19.600 | 15.602–29.055 | 1.71× |
| Boreas | batch kNN10 | apexcloud | 4 | 14.229 | 12.775–16.578 | 2.35× |
| Boreas | batch radius 0.5 | apexcloud | 1 | 1747.277 | 1616.532–1851.388 | 1.00× |
| Boreas | batch radius 0.5 | apexcloud | 2 | 959.172 | 878.349–1141.321 | 1.82× |
| Boreas | batch radius 0.5 | apexcloud | 4 | 515.420 | 503.079–575.340 | 3.39× |
| Boreas | build | apexcloud | 1 | 29.884 | 28.460–33.745 | 1.00× |
| Boreas | build | apexcloud | 2 | 20.237 | 17.771–25.622 | 1.48× |
| Boreas | build | apexcloud | 4 | 15.403 | 12.810–15.975 | 1.94× |
| Boreas | build | nanoflann (leaf 10, in place) | 1 | 35.098 | 33.830–45.196 | 1.00× |
| Boreas | build | nanoflann (leaf 10, in place) | 2 | 31.991 | 30.971–42.473 | 1.10× |
| Boreas | build | nanoflann (leaf 10, in place) | 4 | 24.756 | 19.257–29.315 | 1.42× |
| Volume 1M | batch kNN10 | apexcloud | 1 | 81.515 | 58.884–87.502 | 1.00× |
| Volume 1M | batch kNN10 | apexcloud | 2 | 40.043 | 29.809–47.666 | 2.04× |
| Volume 1M | batch kNN10 | apexcloud | 4 | 23.342 | 19.638–28.852 | 3.49× |
| Volume 1M | batch radius 1 | apexcloud | 1 | 34.362 | 21.426–35.903 | 1.00× |
| Volume 1M | batch radius 1 | apexcloud | 2 | 14.367 | 9.474–19.874 | 2.39× |
| Volume 1M | batch radius 1 | apexcloud | 4 | 9.981 | 8.801–11.974 | 3.44× |
| Volume 1M | build | apexcloud | 1 | 216.069 | 201.869–272.222 | 1.00× |
| Volume 1M | build | apexcloud | 2 | 135.834 | 128.398–165.209 | 1.59× |
| Volume 1M | build | apexcloud | 4 | 108.509 | 95.101–128.649 | 1.99× |
| Volume 1M | build | nanoflann (leaf 10, in place) | 1 | 286.345 | 245.415–300.657 | 1.00× |
| Volume 1M | build | nanoflann (leaf 10, in place) | 2 | 157.273 | 128.690–177.452 | 1.82× |
| Volume 1M | build | nanoflann (leaf 10, in place) | 4 | 97.337 | 84.053–129.598 | 2.94× |

At four threads:
- Batch queries scale 2.35–3.49×.
- Construction scales about 1.9–2.0×. The root and second-level median selections
  still run serially, which limits it.
- nanoflann's concurrent build scales better on the million-point cloud (2.94×) and
  is faster there at four threads (97.3 ms versus 108.5 ms). ApexCloud remains
  faster at one and two threads, and on Boreas at every count measured.
- Parallelising the top-level selection itself is a possible follow-up.
  Done in the [gap follow-up](kdtree_gap_followup.md): four-thread construction
  of the million-point cloud is now 84.6 ms versus 88.3 ms for nanoflann in the
  same runs.

Evidence: [Boreas](benchmarks/kdtree_threads_boreas.csv), [volume](benchmarks/kdtree_threads_volume.csv),
[summary](benchmarks/kdtree_threads_summary.csv) and
[environment](benchmarks/kdtree_threads_environment.json). Reproduce with
`python3 benchmarks/run_kdtree_threads.py --work work --output results`.
