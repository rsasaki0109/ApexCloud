# Real-data evaluation

All inputs on this page are real Boreas LiDAR data (CC-BY-4.0); there are no
synthetic clouds. `benchmarks/fetch_boreas_pairs.py` pins every scan and pose file
by SHA-256. [Provenance](benchmarks/real_data/boreas_pairs_provenance.json).

| Label | Sequence | Sensor | Points per scan | Ground-truth motion between the two scans |
|---|---|---|---:|---|
| autumn | boreas-2020-11-26-13-58 | Velodyne Alpha Prime | 214,862 / 214,335 | 0.85 m, 0.27° |
| winter | boreas-2021-01-26-11-22 | Velodyne Alpha Prime | 225,561 / 226,182 | 0.55 m, 0.90° |
| summer | boreas-2021-07-27-14-43 | Velodyne Alpha Prime | 198,629 / 193,447 | 0.53 m, 0.03° |
| night | boreas-2021-09-14-20-00 | Velodyne Alpha Prime | 199,993 / 202,983 | 1.17 m, 0.37° |
| spring | boreas-2021-04-29-15-55 | Velodyne Alpha Prime | 202,805 / 202,244 | 1.10 m, 1.16° |
| aeva | boreas-2024-12-03-10-24 | Aeva FMCW (40-byte records, see [erratum](aeva_layout_erratum.md)) | 87,968 / 88,001 | 0.99 m, 0.52° |
| summer map | the ten consecutive summer scans in the first scan's frame (ground-truth poses) | Velodyne | 1,970,408 | — |

Labels name the sequence's calendar date or time of day only; no weather or
lighting claims are made. Each pair is frames 990 and 991 of the sequence's
sensor listing, and the ground truth is the applanix `*_poses.csv`, converted as
in pyboreas.

`python3 benchmarks/run_real_data.py --work work --output results-real` built
every harness from commit `7519bc4`. The harnesses used `c++ -O3 -DNDEBUG
-std=c++20`; PCL used the CMake Release `build-pcl`. Competitors run in the same
process in alternating order with their own warmups:
- nanoflann 2.0.2;
- small_gicp `fa0cfc9`;
- PCL 1.14.

Every harness validates its own output before timing:
- GICP poses must meet the accuracy limits;
- nanoflann distances must be bit-identical, and every query must match the
  exhaustive oracle;
- PCL/small_gicp k10 and voxel outputs must match the oracle;
- threaded results must equal single-thread results.

The host is a shared 4-vCPU VM. Ratios below are ApexCloud time divided by
competitor time, measured in the same process; lower is better for ApexCloud.
[Summary CSV](benchmarks/real_data/real_data_summary.csv),
[raw data and environment](benchmarks/real_data/).

## GICP on real consecutive scans

Both scans are voxel-downsampled at 0.25 m outside the timing. Settings are the
same for both libraries:
- 20-neighbour covariances regularised to (1e-3, 1, 1);
- correspondences within 2 m;
- at most 64 iterations;
- 1e-7 step tolerances.

Timing covers both trees, both covariance sets and the solve. The scans are not
motion compensated, so the remaining error against ground truth includes
intra-scan motion.

| Pair | ApexCloud 1 thread ms | small_gicp 1 thread ms | Ratio | ApexCloud 4 threads ms | Rotation error | Translation error | Library pose agreement | Iterations |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| autumn | 817.3 | 802.2 | 1.019 | 310.9 | 5.1e-4 rad | 0.036 m | 9e-14 m | 11 / 11 |
| winter | 474.3 | 451.5 | 1.050 | 151.5 | 2.3e-3 rad | 0.040 m | 4e-14 m | 8 / 8 |
| summer | 726.7 | 715.7 | 1.015 | 231.3 | 1.8e-4 rad | 0.020 m | 4e-14 m | 11 / 11 |
| night | 833.8 | 828.7 | 1.006 | 236.2 | 6.0e-4 rad | 0.038 m | 4e-14 m | 10 / 10 |
| spring | 831.0 | 838.3 | 0.991 | 249.8 | 7.7e-4 rad | 0.045 m | 1e-10 m | 14 / 14 |
| aeva | 171.7 | 160.4 | 1.070 | 63.5 | 1.8e-3 rad | 0.032 m | 4e-12 m | 14 / 14 |

- **Accuracy:** both libraries recover the ground-truth motion to 2–5 cm and
  0.01–0.13°, and their poses agree to 1e-10 m or better.
- **Speed:** single-threaded, ApexCloud is within 0.99–1.07× of small_gicp; with
  four threads it is 2.6–3.5× faster than its own single-thread time.

## Search against nanoflann (first scan of each pair)

10,000 probes (75% displaced), leaf 16 for both libraries, radius 0.5 m.

| Scan | build (median / midpoint) | nearest | k10 | k17 | k64 | radius 0.5 m |
|---|---|---|---|---|---|---|
| autumn | 1.08 / 0.73 | 0.79 | 0.99 | 0.88 | 0.77 | 0.98 |
| winter | 1.18 / 0.95 | 0.87 | 0.91 | 0.92 | 0.72 | 0.94 |
| summer | 1.11 / 0.83 | 0.90 | 0.88 | 0.92 | 0.79 | 0.94 |
| night | 1.09 / 0.80 | 0.88 | 0.94 | 0.92 | 0.75 | 0.91 |
| spring | 1.21 / 0.86 | 0.89 | 0.89 | 0.95 | 0.79 | 0.95 |
| aeva | 1.25 / 0.84 | 0.89 | 1.06 | 1.01 | 0.95 | 1.10 |

Query columns use the default median rule.
- **Velodyne scans:** every query type is at parity or faster: nearest 0.79–0.90,
  k64 0.72–0.79.
- **Aeva with the median rule:** k10 is 1.06 and radius 1.10. With the midpoint
  rule they are 0.98 and 1.03, and every kNN size is 0.81–0.98.
- **Construction:** single-thread construction with the default median rule is
  1.08–1.25× slower than nanoflann's in-place build. ApexCloud copies the
  coordinates into its own snapshot. The midpoint rule builds 0.73–0.95× of
  nanoflann's time.

## PCL and small_gicp adapters (first scan of each pair)

Ratios of ApexCloud to each library:

| Scan | build + probe vs PCL / small_gicp | k10 (256 probes) vs PCL / small_gicp | voxel 0.5 m vs PCL / small_gicp | voxel 2 m vs PCL / small_gicp |
|---|---|---|---|---|
| autumn | 1.08 / 0.68 | 0.61 / 0.54 | 0.82 / 0.40 | 0.93 / 0.38 |
| winter | 1.00 / 0.63 | 0.64 / 0.46 | 0.73 / 0.37 | 1.01 / 0.42 |
| summer | 0.95 / 0.66 | 0.57 / 0.54 | 0.76 / 0.41 | 1.02 / 0.41 |
| night | 1.05 / 0.60 | 0.66 / 0.53 | 0.85 / 0.43 | 0.97 / 0.36 |
| spring | 1.07 / 0.71 | 0.65 / 0.52 | 0.80 / 0.38 | 1.09 / 0.41 |
| aeva | 1.03 / 0.64 | 0.88 / 0.56 | 0.91 / 0.44 | 1.08 / 0.46 |

The `lidar_compare` harness labels every dataset `boreas_first_scan`; the file
name identifies the scan. All voxel outputs pass the centroid oracle on every
scan, including Aeva. PCL is checked with a float tolerance.

## Real two-million-point map: threads

The ten summer scans are stitched into one cloud of 1,970,408 points. It is run
with 20,000 probes, radius 0.5 m, rotating thread order, and nanoflann's
concurrent in-place build (leaf 10) as reference.

| Threads | ApexCloud build ms | nanoflann build ms | Ratio | batch k10 ms | batch radius ms |
|---:|---:|---:|---:|---:|---:|
| 1 | 469.5 | 459.3 | 1.02 | 54.4 | 648.2 |
| 2 | 264.7 | 292.3 | 0.91 | 31.5 | 350.1 |
| 4 | 179.2 | 193.8 | 0.92 | 19.1 | 178.3 |

## Remaining gaps on real data

- **Single-thread construction, median rule:** 1.08–1.25× of nanoflann on single
  scans and 1.02 on the map. The midpoint rule is faster than nanoflann everywhere.
- **Aeva with the median rule:** k10 1.06 and radius 1.10. With midpoint: k10 0.98
  and radius 1.03.
- **GICP single thread:** 0.99–1.07× of small_gicp, with identical poses.
- **Against PCL:** build + probe 0.95–1.08 and 2 m voxels 0.93–1.09. ApexCloud is
  ahead for k10 and 0.5 m voxels.

## Follow-up: radius result sorting

Sorting the radius output by (distance, index) took 23 of 39 ms of the Aeva
radius 0.5 m queries (about 94 results each). The plain radius path now sorts as
follows:
- **Bucket pass:** a counting sort into n buckets by floor(d·n/r²). This key is
  nondecreasing in d because every result lies in [0, r²].
- **Within buckets:** an exact (distance, index) sort inside each bucket.
- **Fallback:** outputs under 48 results, a nonfinite bucket scale and crowded
  buckets (over 16 entries) use comparison sorts, so the worst case stays
  O(n log n).

The radius fast path also uses the plain cell test. Results are unchanged.

New tests cover:
- thousands of results;
- 200 coincident points;
- radii of 0, 2⁻⁵¹¹ (bucket scale overflows) and 2⁻⁵⁰⁰;
- ordinary radii, all against the oracle.

Removing either in-bucket sort makes the suite fail.

Recorded A/B on the same six real scans (`run_gap_round.py --only real_nanoflann`)
compared baseline `a52adf3` with candidate `b381f0f`. It ran two alternating
rounds, 10,000 probes, radius 0.5 m.

| Scan | Radius before → after, ms | Radius vs nanoflann before → after (same process) |
|---|---|---|
| autumn | 52.8 → 34.8 | 0.90 → 0.61 |
| winter | 154.8 → 79.7 | 0.90 → 0.49 |
| summer | 35.0 → 26.4 | 0.89 → 0.66 |
| night | 24.6 → 20.7 | 0.95 → 0.73 |
| spring | 80.8 → 45.5 | 0.95 → 0.54 |
| aeva | 42.1 → 26.4 | 1.02 → 0.63 |

Other query types are unchanged within noise. In the same runs, Aeva k10 was
1.02–1.04 with the median rule and 0.92–0.95 with midpoint.

### Construction with the median rule (not closed)

A phase profile of the autumn scan (single thread) breaks down as:
- median selection: 21 ms;
- boxes: 4.5 ms;
- record fill: 5 ms;
- final layout copy: 2.6 ms.

The selection does an exact median per node: `nth_element`, about 2–3 passes.
nanoflann's midpoint split is one partition per node. Two faster-selection
variants measured no gain:
- extending the two-pivot narrowing to ranges of 128–8,192 points;
- a one-pass three-way partition.

Median-rule construction therefore stays 1.08–1.35× of nanoflann in these runs.
The midpoint rule, with identical query results, builds in 0.80–1.01× of
nanoflann's time. It is the option for construction-bound workloads.

Evidence: [raw CSVs, stderr and environment](benchmarks/gap_round3/) and the
[summary](benchmarks/gap_round3/gap_round3_summary.csv).
