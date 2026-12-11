# Validation record

Local environment: Linux x86-64, GCC 13.3.0, Eigen 3.4, CMake Release and Debug.
This file records performed checks; CI workflow definitions alone are not evidence
that remote operating-system jobs have passed.

- Release CTest: core, IO, spatial, filters, geometry, segmentation, registration,
  parallel, grid, octree, compression and change-detection suites.
- Debug AddressSanitizer + UndefinedBehaviorSanitizer CTest: same suites.
- Individual spatial, grid and octree tests also passed `-mlong-double-64` to
  validate that distance comparison does not require wider-than-double long double.
- Public-header self-containment compilation and warning-enabled standalone tests.
- Eigen runtime no-malloc checks for same-shape reusable and in-place transforms.
- Complete pipeline example on synthetic points.
- CMake install plus a separate consumer using `find_package(ApexCloud)`.
- Layout benchmark at 1K, 10K, 100K, 1M and 10M points; full output validation.
- Algorithm benchmark seeded distributions and optional PCL output comparisons.

Final integrated Release: **12/12 passed** (0.11 seconds). Final integrated
Debug ASan/UBSan: **12/12 passed** (2.54 seconds). Installed consumer configured,
built and ran successfully. The TSan test binary compiled, but this host failed
before test execution with `FATAL: ThreadSanitizer: unexpected memory mapping`;
there is no local race-free TSan claim. The separate CI job remains configured. No local Windows/macOS/ARM64 execution or real LiDAR run is implied.

The final Release build also compiled every optional upstream adapter through CMake:
small_gicp preprocessing/ICP, Bonxai, and Cloudini. All comparison libraries are
external checkouts or installed packages, not required by the exported core target.
The KD split optimization was followed by a complete repeat of Release and
ASan/UBSan correctness checks.

## Eigen 5 package compatibility follow-up

The initial GitHub correctness run at `3115aa4` passed Linux Release, ASan/UBSan
and TSan. macOS and Windows failed during configure because their Eigen 5.0.1
packages reject a 3.x version request. This was a package discovery constraint,
not a completed compiler/test failure on those platforms.

The project and installed config now discover Eigen without a major-version
constraint and explicitly enforce the minimum version 3.3. Local GCC Release
builds against installed Eigen 3.4.0 and official Eigen 5.0.1 each passed all
12 suites, including benchmark/example compilation. Independent installed-package
consumers built and ran against both versions. CI also builds and runs the
installed pipeline consumer on Linux, macOS and Windows. Remote macOS/Windows
results for this fix must be checked in the new workflow run before claiming
those platforms passed. Published performance measurements remain the original
Eigen 3.4 measurements.

## Compact voxel keys, reusable KD queries and real scan

For code revision `ad7862a`, GCC 13.3 / Eigen 3.4 Release passed all 12 suites
(0.15 s); Debug AddressSanitizer + UndefinedBehaviorSanitizer passed all 12
(4.21 s). New independent map/brute-force tests cover voxel ordering and attributes,
uint64 extent overflow/full-range fallback, workspace reuse, extreme distances,
empty inputs and deterministic ties. The query adapter counts ordinary/aligned
C++ allocations and enforces Eigen's no-malloc guard for optimized queries.

The complete 213,346-point Boreas fixture passed all measured-query exhaustive
checks and complete voxel-centroid reference checks for ApexCloud, PCL 1.14 and
small_gicp. Its dataset license, exact source/PLY hashes, transformation and
attribution are recorded in [the real LiDAR report](lidar_evaluation.md).
Before/after voxel outputs match exactly including all scalar attributes.
Performance regressions and noisy timings are retained in the reports.

The earlier [Eigen compatibility CI run](https://github.com/rsasaki0109/ApexCloud/actions/runs/46135531562)
passed Linux, macOS, ASan/UBSan and TSan. Windows reached tests but failed ASCII IO
on MSVC's `-nan(ind)` spelling. ASCII writers now emit canonical NaN/Inf text;
readers also accept validated NaN payload spellings. Release and sanitizer IO
tests passed locally. The [new code CI run](https://github.com/rsasaki0109/ApexCloud/actions/runs/46137888338)
subsequently passed Windows, Linux, macOS, ASan/UBSan and TSan. Its Windows job
also built the benchmark adapters and installed consumer successfully.

The same optimized code passed all 12 Release suites against official Eigen 5.0.1
(0.18 s). Every public header compiled independently as C++20. A fresh install
and separate `find_package(ApexCloud)` consumer configured, built and passed its
pipeline test. All five sequential measurement commands exited successfully with
empty stderr; raw logs, executable/source hashes and command lines are retained.

## Contiguous KD bucket leaves

The default16 bucket tree and configurable leaves passed all 12 GCC 13.3 Release
suites (0.15 s), all 12 ASan/UBSan suites (4.28 s), and all 12 official Eigen 5.0.1
Release suites (0.14 s). A fresh installation rebuilt and passed the external
pipeline consumer. The spatial suite also passed `-mlong-double-64`; the KD header
compiled independently with `-Wall -Wextra -Wpedantic` without diagnostics.
New tests cover leaf sizes1/2/3/8/16/32/SIZE_MAX; empty and boundary counts;
all-coincident points across many leaves; invalid zero leaf size; extreme scaled
distances; exact tie indices; all-neighbor kNN and radius results.

The same-binary baseline freezes `67cd66a`. Every timed synthetic/Boreas probe's
complete nearest, k17 and radius outputs match the old tree exactly, including
original indices and double distances. The first32 probes per fixture and leaf
also pass independent full-scan/sort checks. All five sequential measurement
commands exit0 with empty stderr. Raw per-repeat data, binary/source hashes,
reproducible summary generation and the duplicate-heavy build regression are in
[the leaf report](kdtree_leaf_optimization.md). Allocation/Eigen malloc checks still
report zero for nearest and reserved kNN on the complete Boreas scan.

The current external Boreas adapter passes every query/voxel oracle check for
ApexCloud, PCL and small_gicp. The 100K known-transform ICP rerun passes all common
accuracy checks for both distinct solvers. The prior code revision's cross-platform
CI success above does not imply remote results for these new bucket-leaf changes;
new CI remains to run after the push.

## Distance/candidate kernel follow-up

The preceding bucket-leaf code's [remote correctness run](https://github.com/rsasaki0109/ApexCloud/actions/runs/46142362963)
passed Windows, Linux, macOS, ASan/UBSan and TSan. This establishes the previous
revision's platform results, independently of the new kernel changes below.

The new code passed all 12 Release suites (0.15 s), all 12 ASan/UBSan suites
(4.16 s), and all 12 official Eigen 5.0.1 Release suites (0.18 s). A fresh install
rebuilt and passed the external package consumer. The spatial suite passed
`-mlong-double-64`; standalone warning-enabled KD header compilation produced no
diagnostics. Additional independent analytical ranks exercise k1/2/3/4/7/8/10/17/64/256/300,
duplicate ties and scales 1e-300 through1e300, including public 0/Inf squared values.
Float input tests verify double promotion before subtraction, including opposite
float extrema.

All seven sequential measurement commands completed with empty stderr. Every main
and larger-batch query has identical old/new nearest, k1/10/17/64 and radius outputs,
including exact indices and double squared distances. The first 16 probes per fixture
also pass independent exhaustive references. Both initial regressions and larger-batch
sensitivity results are retained in [the kernel report](kdtree_kernel_optimization.md).
The current allocation adapter still reports zero C++ allocations for valid nearest
and reserved kNN regions and passes Eigen's no-malloc guard. External Boreas and
known-transform ICP adapters pass their complete accuracy checks. A new remote CI
run is required after pushing these kernel changes; previous success does not imply
its result.

## Cell-bound/leaf-rejection follow-up

The preceding kernel revision's [remote correctness run](https://github.com/rsasaki0109/ApexCloud/actions/runs/46197879797)
passed. New local results on a different host (shared cloud Xeon VM, GCC 13.3):
all 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, the official
Eigen 5.0.0 tarball, GCC `-march=native -ffp-contract=fast` and Clang
`-march=native -ffp-contract=fast -Wall -Wextra` (no KD-header diagnostics).

New spatial tests (see [the report](kdtree_prune_optimization.md)) cover exact
integer lattices with duplicates and cross-split ties at power-of-two scales
2^-600 through 2^600, both candidate-set paths (k on either side of 32), boundary
radii, direct extreme-metric identities and randomized clouds checked against
an exhaustive oracle that uses the defined metric. The `ad4f851` tree fails the
extreme-scale tests; this exposed and fixed a pre-existing tie bug in the scaled
fallback.

All 23 recorded measurement commands completed with exit 0 and empty stderr.
Every main and 10K-batch query has identical old/new nearest, k1/10/17/64 and
radius outputs (indices and squared-distance bits), and the first 16 probes per
fixture pass independent exhaustive references. The external Boreas adapter
passes its exhaustive k10 check for every query in both builds; ICP accuracy
checks pass for both builds. Remote CI must run again for this revision.

## Root bounding-box follow-up

All 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen 5.0.0,
GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.
New tests cover queries outside the bounding box on one to three axes, including
overflowing offsets, against an exhaustive oracle. All recorded commands exited 0.
Every same-binary query matched `30bf5d4` exactly. The nanoflann adapter
validated bit-identical distances and an exhaustive oracle on every query.
Allocation counts remain zero for nearest and reserved kNN. Remote CI must run
for this revision.

## Construction/coincident/k64/radius follow-up

All 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen 5.0.0,
GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.
Clang fast-contract initially failed one new test: its oracle computed
distances in its own loop and was contracted differently. The oracle now uses the
library metric, and every library path shares one distance expression. Remote CI
for the intermediate commits `f7d51b3` and `ea352f4` failed the spatial suite only
on `ubuntu-latest`, which is now an Ubuntu 26.04 image with GCC 15.2. Windows,
macOS and the sanitizer jobs passed. That toolchain was not reproduced locally; the
failure matches the contraction-sensitive oracle, and `9ab5b17` passes every remote
job ([run](https://github.com/rsasaki0109/ApexCloud/actions/runs/46225126071)). New tests
cover coincident leaves and `radius_into`. All recorded commands exited 0. Every
same-binary query, including `radius_into`, matched `8fa9d84` exactly. The
nanoflann adapter validated bit-identical distances and an exhaustive oracle on
every query. Allocation counts remain zero for nearest and reserved kNN, and
`radius_into` measured zero allocations once warm.

## Radius-output/tie-split follow-up

All 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen 5.0.0,
GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.
New tests cover tied split-axis values (runs placed left, placed right, and split by
index) through kNN, nearest and `radius_into`. All recorded commands exited 0.
Every same-binary query matched `9ab5b17` exactly. The nanoflann adapter validated
bit-identical distances and an exhaustive oracle on every query. Allocation
counts remain zero for nearest and reserved kNN.

## Voxel radix/fast-key follow-up

All 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen 5.0.0,
GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.
Clang 18 initially crashed compiling a local struct inside the generic reducer
lambda; it is now declared at function scope. New tests check `voxel_key`
against an independent long-double floor at leaf multiples and neighbours. Every
same-binary output matched `115e81b` exactly, and the external adapter's
centroid oracle passed in all three runs.

## Threads, additional scans and GICP

All 12 suites pass in Release (Eigen 3.4.0), ASan/UBSan, TSan, Eigen 5.0.0,
GCC and Clang `-march=native -ffp-contract=fast`, and the PCL/small_gicp build.
New tests cover threaded construction and batches (identical to serial), voxel
centroids of identical far-field points on cell boundaries, and GICP (accuracy,
thread determinism, warm start, invalid inputs). The Aeva fixture exposed the
voxel rounding bug fixed in `69f76cc`. The multi-dataset, thread and GICP
recorded runs exited 0. Competitor voxel outputs that fail the oracle are
recorded as unverified rows without timing.

## Split rule and plain kNN follow-up

All 12 suites pass in all seven configurations. New tests run the midpoint split
rule against the oracle on far outliers, exponential spacing, and quantized,
duplicate and threaded cases. The existing extreme-scale tests exercise the
plain-kNN fallback. A validation run on the cropped Aeva cloud found that
nanoflann's radius search is exclusive; the adapter now requests an inclusive
radius. All recorded commands exited 0 with full-output equality checks.

## Threaded construction, plain nearest and k64 follow-up

All 12 suites pass in Release, ASan/UBSan, TSan, Clang
`-march=native -ffp-contract=fast`, GCC `-march=native` FMA and Eigen 5.0.0. A
new block runs block-partition median selection on 110,000-point clouds with a
dominant value, sorted and reverse-sorted input, six distinct points and mixed
2⁻⁶⁰⁰/2⁵⁰⁰ scales. It uses 1 and 4 threads and both split rules, and checks
`nearest` and k40 against the exhaustive oracle. The before/after runner exited 0
for every job, after its own thread-equivalence, nanoflann/oracle and GICP
accuracy checks. [Report](kdtree_gap_followup.md).

## Lattice unchecked-search follow-up

All 12 suites pass in all seven configurations. New tests compare the unchecked
lattice path against the oracle at the lattice bounds (±2⁻⁴⁵⁹, ±2⁵⁰⁰). They also
check that one off-lattice point or query keeps the checked path, including a
2⁻⁵²² delta. A build that forces the unchecked path fails the suite. The recorded
GICP/nanoflann runs exited 0 after their own accuracy and equivalence checks.

## Real-data evaluation and Aeva erratum

- **Erratum.** The Aeva fixture had been decoded as 28-byte records; the
  documented layout is 40 bytes. Both fetch scripts now use the documented layout,
  and the affected conclusions are withdrawn in the
  [erratum](aeva_layout_erratum.md). The unit tests do not use the fixture and are
  unaffected.
- **Real-data runner.** `run_real_data.py` covers six hash-pinned Boreas
  sequences and a stitched real map. It exited 0 for every job after each
  harness's own checks:
  - GICP accuracy against ground truth;
  - bit-identical nanoflann distances and the exhaustive oracle;
  - PCL/small_gicp k10 and voxel oracles (all pass on every scan);
  - thread equivalence.

## Radius bucket-sort follow-up

All 12 suites pass in all seven configurations. The new radius test covers
thousands of results, coincident points, radii 0, 2⁻⁵¹¹ and 2⁻⁵⁰⁰, and ordinary
radii, all against the oracle. Mutations of either in-bucket sort fail it. The
real-scan A/B runner exited 0 after nanoflann bit-identity and oracle checks.

## FPFH, radius count and outlier-filter follow-up

All 13 suites pass in Release, ASan/UBSan, TSan, Clang
`-march=native -ffp-contract=fast`, GCC FMA and Eigen 5.0.0. New tests:
- **FPFH:** analytical pair features, a planar grid, rigid-motion invariance,
  thread equality, and invalid normals and inputs.
- **`radius_count`:** compared with `radius_into` sizes, with caps, on lattice and
  off-lattice clouds.
- **Outlier filters:** checked against brute-force oracles, with identical output
  for any thread count.

The odometry and PCL feature runners exited 0 after their own checks: per-pair
ground-truth limits, and PCL set and histogram agreement.

## Deskew and global-registration follow-up

All 13 suites pass in Release, ASan/UBSan, TSan, Clang
`-march=native -ffp-contract=fast`, GCC FMA and Eigen 5.0.0. New tests cover:
- SE(3) exp/log;
- exact deskew of a scene seen under constant velocity, with a negative control;
- the feature tree against brute force, including ties and duplicates;
- RANSAC recovery of a large motion followed by GICP precision, for two seeds;
- thread equality and invalid inputs.

The RANSAC test checks a coarse basin before the precise refined check. It was
first written with tighter RANSAC-only tolerances, which failed under FMA and
`-ffp-contract=fast`: tiny feature changes alter which near-threshold matches join
the consensus set.

The odometry, time-origin study and global-registration runners exited 0. The
diverging scan-start study job is recorded as its result.

## Open3D, Stanford scans and registration example

All 14 suites pass in all seven configurations. The new test is
`example_registration`, a synthetic run of the full FPFH + RANSAC + GICP example.
It uses a portable generator; 8 of 8 seeds recover the motion to within 6e-5 rad
and 0.6 mm.

The basic-operation, Stanford and global-registration runners exited 0:
- Open3D outputs were checked against ApexCloud's.
- Open3D threads are set with `set_max_threads`. A first global run that set only
  `OMP_NUM_THREADS` was superseded, and its single-thread claim corrected.

## Box bounds, point-to-plane, VGICP and local-map odometry

All 15 suites (the 14 above plus `example_odometry`) pass in Release, Clang,
Eigen 5, FMA (`-march=native -ffp-contract=fast`), ASan+UBSan and TSan.
Sanitizer builds now compile at `-O1` (assertions stay on); the full ASan+UBSan
run takes 79 s and TSan 42 s on the 4-vCPU host, against more than 20 minutes
at `-O0` for the registration test and odometry example.

New checks:
- KD tree: `storage_order()` is a permutation; far-query results identical to
  brute force on the scaled and plain paths (existing oracles), for the box
  bounds and the sample-median split.
- Voxel filter: an independent sum/count-clamped oracle, identical output for
  1, 2, 3 and all hardware threads, wide and signed key ranges, overflow fallback.
- Normals: tilted plane, sphere and needle against a reference eigensolver;
  coordinates near 1.5e308 give finite normals or explicit invalidity.
- Registration: robust-kernel weights; point-to-plane, Huber GICP and VGICP
  recover known transforms; with a share of floor points lifted 0.25 m, Huber
  at least halves and Cauchy quarters the plain solver's translation bias (and
  Huber reduces GICP's); non-unit normals, non-finite options and degenerate inputs
  are rejected; voxel-map neighbour sets; VGICP with walls on voxel faces;
  local-map odometry on a synthetic trajectory with and without deskew.

The registration-variant, local-map, dragon and LiDAR KD rounds, basic-operation
and feature runners exited 0 (`docs/benchmarks/registration_variants/`,
`docs/benchmarks/kdtree_far_queries/`, `docs/benchmarks/round_1234/`). The
first new-code basic-operation run failed to build the PCL harness and was
re-run; the baseline PCL feature runs measured current code and were discarded
(see `docs/benchmarks/round_1234/README.md`).
