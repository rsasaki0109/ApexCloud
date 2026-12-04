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

Success means the refined pose is within 2° and 0.3 m of ground truth.

The same runner also registers Stanford bunny range scans (object scale, see the
[broad evaluation](broad_evaluation.md)). It uses 11 pairs of views, `bun.conf`
poses, a 5 mm / 1 mm voxel, FPFH radius 25 mm, RANSAC inlier distance 7.5 mm,
GICP distance 5 mm, and success within 2° and 5 mm.

Recorded with `python3 benchmarks/run_global_registration.py --work work --output
results-global --python <python with open3d>` at `e3fda1c`. Open3D's thread count
is set with `o3d.utility.set_max_threads`; its TBB-parallel parts ignore
`OMP_NUM_THREADS`.

> **Correction.** An earlier version of this table came from a run that set only
> `OMP_NUM_THREADS`. Open3D's "1-thread" timings then used about 3.5 cores, and
> the page wrongly concluded that ApexCloud was 1.8–2.3× slower single-threaded.

| Data | Library | Threads | Successes | Global stage median ms | Refined error (median, successes) |
|---|---|---:|---:|---:|---|
| summer (Boreas) | ApexCloud | 1 | 27/27 | 2203 | 0.036°, 8.4 cm |
| | ApexCloud | 4 | 27/27 | 729 | same |
| | Open3D | 1 | 27/27 | 3456 | 0.035°, 6.7 cm |
| | Open3D | 4 | 27/27 | 887 | same |
| aeva (Boreas) | ApexCloud | 1 | 27/27 | 310 | 0.302°, 9.6 cm |
| | ApexCloud | 4 | 27/27 | 134 | same |
| | Open3D | 1 | 24/27 | 614 | 0.282°, 11.3 cm |
| | Open3D | 4 | 24/27 | 219 | same |
| bunny (Stanford) | ApexCloud | 1 | 8/11 | 61.0 | 0.086°, 0.2 mm |
| | ApexCloud | 4 | 8/11 | 26.5 | same |
| | Open3D | 1 | 8/11 | 91.3 | 0.083°, 0.2 mm |
| | Open3D | 4 | 8/11 | 38.7 | same |

- **Success:** ApexCloud registers 62 of 65 pairs, Open3D 59 of 65.
  - Open3D misses three Aeva pairs, refined to 0.35–0.6 m.
  - Both miss the same three bunny pairs: a 90° pair, refined to 2.3° (ApexCloud)
    and 2.9° (Open3D), and two pairs between the top views and a side view.
- **Global stage:** ApexCloud takes 0.50–0.67× of Open3D's time single-threaded
  and 0.61–0.82× with four threads.
- **Refined accuracy:** equal at the median.
- **Refinement times** are not like-for-like. The convergence criteria differ:
  ApexCloud stops on a 1e-7 step, Open3D on relative fitness and RMSE change.

Evidence:
- [deskew/odometry CSVs, manifests and environment](benchmarks/deskew/);
- [global-registration CSVs and environment](benchmarks/global_registration/).
