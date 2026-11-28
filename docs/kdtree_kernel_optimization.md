# KD-tree distance and candidate kernels

The comparison harness in `benchmarks/kdtree_kernel_compare.cpp` embeds the
original KD-tree from commit
`4d935baf2a2e22d7555727251d2461f3256bf849`. Only its namespace is changed, so it
can execute alongside the candidate header in one process. Both use 16-point
leaves, the same owned double coordinates, the same occupied-span splits and
the same queries. This isolates kernel changes from the previous leaf-layout
optimization.

The candidate keeps scaled-distance fallbacks for extreme finite coordinates.
The ordinary positive finite squared-distance sum now returns before equality
and coordinate-scale bookkeeping. Each input coefficient is promoted to double
before subtraction, including float-cloud queries. Replacing the worst full-heap
kNN candidate uses one downward sift instead of pop-heap followed by push-heap.
Correctness must still include original-index ordering for equal distances. Extreme-coordinate and tie coverage belongs to the library tests,
while the benchmark validates all returned indices and squared distances.

## Method

Each dataset receives deterministic queries seeded with 7701. One quarter are
exact source points; the others add `(0.013, 0.027, 0.039)`. The synthetic cloud
seed is 20261128. Scenarios include uniform volume, thin geometry and 1024
repeated positions. The real-data input option reads the same PLY conversion
used in the licensed Boreas evaluation.

Before timing, every query must have identical nearest, kNN (`k=1,10,17,64`)
and radius results from baseline and candidate. For the first 16 queries,
independent exhaustive distances sorted by `(squared_distance, original_index)`
also validate both methods. This exhaustive oracle is outside timed regions.
The checks compare complete outputs; checksums only consume results during
timing and guard against changing outputs between repeats.

Build timing includes snapshot allocation, construction and coordinate
reordering, and excludes destruction. Query timing excludes construction and
uses workspaces reserved for 64 neighbors. Radius timing includes its
return-vector allocations and sorting. There is one untimed warmup per query
operation; baseline/candidate execution order alternates by repeat. Defaults
are 100,000 points, 1,000 queries, seven query repeats and three build repeats.
All tests and builds must finish before timing runs start.

The CSV uses `baseline` and `bucket` labels for compatibility with
`report_kdtree_leaf.py`; **`bucket` here means the candidate kernel**, not a new
leaf-layout experiment. Ratios are baseline median divided by candidate median;
values above one mean a measured improvement. Raw minimum/maximum values are
retained to show repeat variation. Compile both implementations in the same
binary with `-O3 -DNDEBUG`, without `-ffast-math`.

## Reproduce

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DAPEXCLOUD_BUILD_BENCHMARKS=ON
cmake --build build --target apexcloud_kdtree_kernel_compare -j2
build/apexcloud_kdtree_kernel_compare --points 1000000 --queries 1000 \
  --repeats 7 --build-repeats 3 > kernel_synthetic.csv
build/apexcloud_kdtree_kernel_compare --input /path/to/boreas_first_scan.ply \
  --queries 1000 --repeats 7 --build-repeats 3 > kernel_boreas.csv
python3 benchmarks/report_kdtree_leaf.py kernel_synthetic.csv kernel_boreas.csv \
  --output kernel_summary.csv
```

Use `--scenario volume|thin|duplicates` to run a single synthetic scenario.
`--radius` accepts a finite nonnegative distance and defaults to 0.5 metres;
the CSV operation name records the selected value. Dataset coordinates are in
metres for the Boreas sample.

## Results

The main run used 1,000 queries per dataset, seven query repeats and three
construction repeats. Synthetic datasets each contain 1,000,000 points; the
Boreas scan contains 213,346 points. All before/after outputs matched exactly,
including indices and public squared-distance bits. The independent exhaustive
checks also passed. The combined experiment changes both distance and heap
kernels; these measurements do not isolate their individual contributions.

Times below are medians in milliseconds for the entire query batch (or one
construction). The ratio is baseline/candidate. The construction algorithm is
unchanged; build rows are controls and their differences should be treated as
timing variation rather than construction improvements.

| Dataset | Operation | Baseline ms | Candidate ms | Ratio |
|---|---|---:|---:|---:|
| volume | build | 370.451 | 370.258 | 1.001× |
| volume | nearest | 0.853 | 0.921 | 0.925× |
| volume | knn1 | 0.812 | 0.745 | 1.089× |
| volume | knn10 | 5.210 | 4.785 | 1.089× |
| volume | knn17 | 7.023 | 6.887 | 1.020× |
| volume | knn64 | 24.217 | 21.549 | 1.124× |
| volume | radius 0.5 m | 1.114 | 1.105 | 1.008× |
| thin | build | 295.700 | 299.519 | 0.987× |
| thin | nearest | 7.137 | 6.557 | 1.088× |
| thin | knn1 | 7.508 | 6.851 | 1.096× |
| thin | knn10 | 8.392 | 8.730 | 0.961× |
| thin | knn17 | 10.839 | 8.788 | 1.233× |
| thin | knn64 | 18.312 | 16.651 | 1.100× |
| thin | radius 0.5 m | 408.705 | 366.206 | 1.116× |
| duplicates | build | 290.130 | 289.565 | 1.002× |
| duplicates | nearest | 33.255 | 30.217 | 1.101× |
| duplicates | knn1 | 35.258 | 31.125 | 1.133× |
| duplicates | knn10 | 99.510 | 84.971 | 1.171× |
| duplicates | knn17 | 130.039 | 109.456 | 1.188× |
| duplicates | knn64 | 159.786 | 149.403 | 1.069× |
| duplicates | radius 0.5 m | 99.517 | 80.403 | 1.238× |
| Boreas | build | 40.377 | 39.219 | 1.030× |
| Boreas | nearest | 0.694 | 0.631 | 1.101× |
| Boreas | knn1 | 0.917 | 0.774 | 1.184× |
| Boreas | knn10 | 3.359 | 3.131 | 1.073× |
| Boreas | knn17 | 5.078 | 4.526 | 1.122× |
| Boreas | knn64 | 17.281 | 15.280 | 1.131× |
| Boreas | radius 0.5 m | 163.229 | 153.291 | 1.065× |

The measured regressions are retained: volume nearest is **0.925×**
(0.853→0.921 ms), and thin kNN10 is **0.961×** (8.392→8.730 ms).
The Boreas main run improves nearest by 1.101×, kNN10 by 1.073×,
kNN17 by 1.122× and kNN64 by 1.131×. These are workload-specific medians,
not a guarantee of universal query improvement.

Measurements used GCC 13.3, Eigen 3.4 and a shared Intel Core i5-1145G7 host,
with one benchmark thread, dynamic CPU frequency and no affinity. Both methods
were compiled together with `-O3 -DNDEBUG` and no fast-math or architecture
flags. Runs were sequential after builds completed. Small sub-millisecond
batches show substantial variation; the raw samples and summary retain minima
and maxima. No hardware performance counters were collected, and these runs
make no memory-use claims.

Evidence: [synthetic raw samples](benchmarks/kdtree_kernel_synthetic.csv),
[Boreas raw samples](benchmarks/kdtree_kernel_boreas.csv),
[median and range summary](benchmarks/kdtree_kernel_summary.csv),
[exact commands](benchmarks/kdtree_kernel_commands.json), and
[environment, source/binary hashes and exit codes](benchmarks/kdtree_kernel_environment.json).
The [Boreas provenance](benchmarks/lidar_boreas_provenance.json) records the
source, conversion and data-specific license.

### Query-count sensitivity

A separate run extends the same seed-7701 probe sequence to 10,000 queries on
the volume and Boreas datasets. Seven query repeats and three construction
repeats are retained. Its radius is **0 metres**, rather than the main run's
0.5 metres; radius rows therefore measure a different workload. These samples
are reported separately and are not pooled with the 1,000-query samples.
All full-output comparisons and independent oracle checks passed again.

| Dataset | Operation | Baseline ms | Candidate ms | Ratio |
|---|---|---:|---:|---:|
| volume | build | 360.969 | 357.182 | 1.011× |
| volume | nearest | 7.657 | 7.248 | 1.057× |
| volume | knn1 | 7.790 | 7.318 | 1.065× |
| volume | knn10 | 47.129 | 44.550 | 1.058× |
| volume | knn17 | 68.270 | 64.482 | 1.059× |
| volume | knn64 | 226.803 | 202.798 | 1.118× |
| volume | radius 0 m | 6.127 | 5.827 | 1.051× |
| Boreas | build | 35.063 | 35.213 | 0.996× |
| Boreas | nearest | 6.715 | 6.622 | 1.014× |
| Boreas | knn1 | 7.787 | 6.918 | 1.126× |
| Boreas | knn10 | 30.615 | 25.877 | 1.183× |
| Boreas | knn17 | 44.486 | 37.619 | 1.183× |
| Boreas | knn64 | 153.688 | 132.385 | 1.161× |
| Boreas | radius 0 m | 3.700 | 3.641 | 1.016× |

Volume nearest changes from 0.925× in the main run to 1.057× in this larger
batch. Boreas nearest is 1.014×, with baseline ranges of 6.317–8.520 ms and
candidate ranges of 5.947–8.769 ms. This variation and substantial overlap do
not support a stable, meaningful nearest-neighbor speedup claim. The clearer
result is a modest gain for multi-neighbor queries: Boreas kNN10/17/64 measures
1.183×/1.183×/1.161× in the larger batch. The initial main-run regressions
remain part of the evidence; changing query count does not erase them.

Evidence: [volume batch samples](benchmarks/kdtree_kernel_batch_volume.csv),
[Boreas batch samples](benchmarks/kdtree_kernel_batch_boreas.csv), and
[separate batch medians and ranges](benchmarks/kdtree_kernel_batch_summary.csv).
The shared command/environment records above also include these runs.
