# Deskew and global registration on real sequences

Two new registration building blocks, evaluated on the hash-pinned 100-frame
Boreas sequences from `benchmarks/fetch_boreas_sequence.py`:
- summer Velodyne, 55.4 m;
- Aeva, 91.9 m.

Ratios to a competitor are measured in the same run on the shared 4-vCPU VM.

## Constant-velocity deskew

`apexcloud/registration/deskew.hpp` adds:
- `se3_exp` and `se3_log`, with Taylor coefficients near zero;
- `deskew(cloud, times, motion, duration, threads)`.

`deskew` maps a point measured at time t (seconds relative to the reference) by
exp((t / duration) · log(motion)). `motion` is the sensor's pose after `duration`
seconds, expressed in the reference frame. Channels are copied unchanged, and the
output is identical for any thread count.

Tests:
- exp/log round trips and composition along one twist;
- a static scene seen by a sensor under constant velocity is restored to 1e-9;
- identity motion and zero times are no-ops;
- a wrong motion scale leaves a residual (negative control);
- invalid inputs throw.

### Odometry with deskew

`odometry_compare.cpp` gains an ApexCloud run that deskews every frame before
registration:
- **Motion:** the previous pair's estimate over the frame interval (constant
  velocity), the same initial guess the other runs use.
- **Timing:** the time per pair includes deskewing and voxelizing the source.

Point times per sensor:
- **Velodyne:** `relative_time` is in seconds from the scan middle, which is the
  pose timestamp.
- **Aeva:** `time_offset` is in nanoseconds from the scan start. The Boreas
  documentation says Aeva poses are stamped at the scan start, but only the
  scan-middle origin is consistent with the poses (table below). The Aeva run
  therefore uses an offset of −0.05 s. This choice was made on the evaluation data
  itself; all three origins are reported.

Recorded with `python3 benchmarks/run_odometry.py --work work --output
results-odo2` at `150aaa3`. The working tree was dirty only with the uncommitted
`registration/global.hpp`, which this harness does not include.

| Sequence | Run | Median ms per pair | Mean relative error | Final drift |
|---|---|---:|---|---|
| summer | ApexCloud GICP | 595.9 | 0.017°, 2.29 cm | 2.14 m (3.87%) |
| | small_gicp GICP | 585.7 | 0.017°, 2.29 cm | 2.14 m (3.87%) |
| | **ApexCloud GICP + deskew** | 592.9 | 0.018°, **1.20 cm** | **0.72 m (1.30%)** |
| aeva | ApexCloud GICP | 167.3 | 0.145°, 4.89 cm | 1.81 m (1.97%) |
| | small_gicp GICP | 167.9 | 0.145°, 4.89 cm | 1.81 m (1.97%) |
| | **ApexCloud GICP + deskew** | 161.3 | 0.119°, **3.83 cm** | **1.15 m (1.26%)** |

| Aeva time origin | Result over 100 frames |
|---|---|
| scan start (as documented) | diverged at pair 51 (4.9 m relative error) |
| scan middle (used) | 1.26% drift, 3.83 cm mean relative error |
| scan end | 1.81% drift, 13.3 cm mean relative error |

- **Accuracy:** deskew cuts final drift by 3.0× on summer and 1.6× on Aeva.
  Mean translation error per pair improves 1.9× and 1.3×.
- **Cost:** none measurable per pair; the time is within run-to-run variation.
- **Other runs:** ApexCloud and small_gicp still produce the same trajectories
  without deskew, at 0.99–1.02× of each other's time in this run.

## Feature-based global registration

`apexcloud/registration/global.hpp` adds `feature_ransac(source,
source_features, target, target_features, options)`:
- **Matching:** mutual nearest feature matches. The search is exact: squared L2
  on the original values, ties to the lower index.
- **Feature-space KD-tree:**
  - It splits the highest-variance principal axis, an orthogonal change of
    basis used only for pruning.
  - The cell bound accumulates the offsets of every split axis crossed and is
    lowered by a margin that covers the rotation's rounding.
  - Leaf distances stop accumulating once they exceed the current best.
- **RANSAC:**
  - 3-point samples from a portable seeded generator;
  - an edge-length similarity check;
  - fixed-batch parallel scoring, so the result is identical for any thread
    count;
  - a confidence-based early stop and a final inlier refit.

The intended pipeline is `estimate_normals` → `compute_fpfh` → `feature_ransac`
→ `gicp`.

Tests:
- the feature tree against brute force: integer data with ties and unusable
  columns, and 33-D FPFH-scale data with duplicates;
- recovery of a motion (2.1 rad about z, then 0.4 rad about x, 11.6 m translation)
  of a randomly sampled scene, for two
  seeds: RANSAC lands in the right basin, and GICP from there is within 1e-3 rad
  and 1 cm;
- thread equality, too few matches, and invalid inputs.

### Real pairs without an initial guess, against Open3D 0.20

`global_registration_compare.cpp` (ApexCloud) and
`global_registration_open3d.py` (Open3D, benchmark-only) register real pairs
starting from the identity: frames 5, 10 and 20 apart, about 2.5–11 m of motion.
There are 27 pairs per sequence. Both libraries get the same clouds and settings:

| Stage | Settings (both libraries) |
|---|---|
| Inputs | identical voxel clouds written by the C++ side (1 m for the global stage, 0.25 m for refinement) |
| Normals | 20 nearest neighbours, oriented to the sensor |
| FPFH | radius 5 m, no neighbour cap |
| RANSAC | mutual matches, 3-point samples, edge-length check 0.9, inlier distance 1.5 m, at most 100,000 iterations, confidence 0.999 |
| Refinement | GICP with 20-neighbour covariances, correspondences within 1 m |

Success means the refined pose is within 2° and 0.3 m of ground truth. Recorded
with `python3 benchmarks/run_global_registration.py --work work --output
results-global --python <python with open3d>` at `1c1030f`.

| Sequence | Library | Threads | Successes | Global stage median ms | Refined error (median, successes) |
|---|---|---:|---:|---:|---|
| summer | ApexCloud | 1 | 27/27 | 2114 | 0.036°, 8.4 cm |
| | ApexCloud | 4 | 27/27 | 744 | same |
| | Open3D | 1 | 27/27 | 913 | 0.035°, 6.7 cm |
| | Open3D | 4 | 27/27 | 914 | same |
| aeva | ApexCloud | 1 | 27/27 | 316 | 0.302°, 9.5 cm |
| | ApexCloud | 4 | 27/27 | 124 | same |
| | Open3D | 1 | 24/27 | 178 | 0.282°, 11.3 cm |
| | Open3D | 4 | 24/27 | 194 | same |

- **Success:** ApexCloud registers all 54 pairs. Open3D misses three Aeva pairs,
  which it refines to 0.35–0.6 m.
- **Global stage, four threads:** ApexCloud takes 0.81× (summer) and 0.64× (Aeva)
  of Open3D's time.
- **Global stage, one thread:** ApexCloud is 2.3× and 1.8× slower. Exact 33-D
  feature matching dominates. The principal-axis tree made it 1.4× faster, but
  Open3D's single-thread matching is still faster.
- **Open3D threads:** its timings did not change with `OMP_NUM_THREADS` in this
  build.
- **Refinement times** are not like-for-like. The libraries' convergence criteria
  differ: ApexCloud stops on a 1e-7 step, Open3D on relative fitness and RMSE
  change.

Evidence:
- [deskew/odometry CSVs, manifests and environment](benchmarks/deskew/);
- [global-registration CSVs and environment](benchmarks/global_registration/).
