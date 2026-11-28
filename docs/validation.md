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
