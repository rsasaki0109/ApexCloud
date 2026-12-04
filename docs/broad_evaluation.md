# Broader evaluation: Open3D and non-LiDAR scans

This page broadens the earlier comparisons in two directions:
- **Another library:** Open3D 0.20, alongside PCL, small_gicp and nanoflann.
- **Another data type:** real object scans from the Stanford 3D Scanning
  Repository, which are not Boreas LiDAR.

`benchmarks/fetch_stanford.py` pins `bunny.tar.gz` (ten Cyberware range scans
plus `bun.conf` alignments) and the dragon reconstruction (437,645 points) by
SHA-256. It keeps only their vertices. The `bun.conf` convention is not stated in
the data; it was determined from the data itself (see the script's
documentation). [Provenance](benchmarks/broad/stanford_provenance.json).

Data: Stanford Computer Graphics Laboratory; please acknowledge the source when
using these scans.

Recorded with `python3 benchmarks/run_basic_ops.py --work work --output
results-basic --python <python with open3d>` at `bcfb8ac` (bunny registration:
[global registration](deskew_and_global_registration.md)).

## Basic operations against Open3D

`basic_ops_apex.cpp` and `basic_ops_open3d.py` run on the same cloud and the same
10,000 probes. ApexCloud writes its probes and outputs, and the Open3D script
checks its own outputs against them:

| Operation | Open3D API |
|---|---|
| build | `core.nns.NearestNeighborSearch.knn_index` |
| k10 | `knn_search` |
| radius | `fixed_radius_search(sort=True)` on a prebuilt index |
| voxel | legacy `voxel_down_sample` |
| normals | legacy `estimate_normals(KNN 20)` |

Radius and voxel sizes are 0.5 m for the LiDAR scans and 2 mm for the dragon,
whose probe offsets are scaled by 0.004. Threads are 1 and 4; Open3D's are set
with `o3d.utility.set_max_threads`. ApexCloud and Open3D run in separate
processes. Times are median ms, ApexCloud / Open3D.

| Cloud | build | k10 | radius | voxel | normals k20 |
|---|---|---|---|---|---|
| **1 thread** | | | | | |
| autumn | 34.0 / 93.4 | 16.1 / 34.2 | 45.1 / 113.6 | 8.5 / 18.6 | 541 / 635 |
| winter | 36.4 / 95.7 | 16.1 / 30.1 | 94.4 / 277.6 | 10.1 / 15.2 | 532 / 716 |
| summer | 29.0 / 86.8 | 13.8 / 26.0 | 27.8 / 69.5 | 7.9 / 20.4 | 395 / 482 |
| night | 34.7 / 80.8 | 14.7 / 27.5 | 23.1 / 49.9 | 7.8 / 24.3 | 420 / 617 |
| spring | 37.5 / 93.0 | 18.2 / 34.1 | 73.7 / 149.2 | 7.8 / 19.6 | 520 / 619 |
| aeva | 14.2 / 25.3 | 14.3 / 19.2 | 35.6 / 81.1 | 3.0 / 4.5 | 164 / 167 |
| dragon | 84.4 / 153.2 | 17.3 / 29.9 | 49.1 / 102.1 | 16.2 / 15.0 | 1003 / 1030 |
| **4 threads** | | | | | |
| autumn | 16.8 / 91.3 | 4.9 / 8.4 | 12.8 / 27.9 | 9.6 / 21.4 | 157 / 254 |
| winter | 19.7 / 97.8 | 5.6 / 8.5 | 29.8 / 76.7 | 8.4 / 12.1 | 181 / 232 |
| summer | 15.9 / 84.2 | 4.6 / 8.6 | 10.3 / 20.2 | 10.6 / 19.3 | 135 / 206 |
| night | 18.7 / 92.7 | 5.4 / 9.3 | 8.9 / 18.0 | 8.3 / 30.3 | 157 / 223 |
| spring | 15.1 / 80.0 | 5.4 / 8.1 | 22.0 / 40.3 | 8.5 / 16.7 | 147 / 237 |
| aeva | 6.8 / 29.6 | 4.9 / 6.1 | 13.6 / 23.0 | 2.8 / 3.3 | 49 / 70 |
| dragon | 34.1 / 175.2 | 5.9 / 8.4 | 15.5 / 27.3 | 17.2 / 13.4 | 311 / 431 |

### Agreement

- **k10:** squared distances are identical on every cloud (maximum relative
  difference 0).
- **Radius:** per-probe counts are identical on every cloud, so no probe here hit
  a boundary disagreement.
- **Normals:** they agree to a p99 angle of at most 3.3e-8 rad.
- **Voxel:** counts differ by 0.02–0.8%, because Open3D anchors its grid at the
  cloud's minimum bound and ApexCloud at the origin. The outputs are therefore
  not compared point by point.

### Speed

ApexCloud is faster in every operation except voxelizing the dragon:
- **Build:** 0.33–0.56× of Open3D's time single-threaded, and 0.18–0.23× with four
  threads. Open3D's index build did not speed up with threads.
- **k10:** 0.47–0.74× single-threaded and 0.54–0.81× with four threads.
- **Radius:** 0.34–0.49× single-threaded and 0.39–0.59× with four threads.
- **Normals:** 0.68–0.99× single-threaded and 0.62–0.78× with four threads.
- **Voxel:** 0.32–0.66× on the LiDAR scans; ApexCloud's voxel filter is
  single-threaded. On the dense dragon, with 18 points per voxel, it is 1.08× and
  1.28× of Open3D's time (1 and 4 threads).

## Dragon against PCL and nanoflann

**PCL** (`features_compare --scale 0.004`: outlier radius 2 mm, FPFH on a 2 mm
voxel cloud with radius 5 mm):

| Operation | ApexCloud / PCL time | Agreement |
|---|---|---|
| Normals | 1.07 single-threaded; 0.81 with four threads (PCL OMP) | median angle 4.7e-8 rad |
| Statistical outlier removal | 0.82 | identical kept sets |
| Radius outlier removal | 0.28 | identical kept sets |
| FPFH | 0.47 single-threaded; 0.72 with four threads | 99.4% of points with L1 < 0.1, none above 10 |

**nanoflann:** the harness's probe offsets are LiDAR-sized (about 4.9 cm, a
quarter of the dragon's size), so most probes lie well off the surface. ApexCloud
/ nanoflann leaf 16:

| Operation | Median rule | Midpoint rule |
|---|---|---|
| build | 1.46 | 0.91 |
| nearest | 5.60 | 5.24 |
| k10 | 3.76 | 3.94 |
| k64 | 1.67 | 1.83 |
| radius 2 mm | 1.02 | 0.92 |

### Far queries: an open weakness

These far probes expose a real gap. On the dragon, k10 time against nanoflann
depends on how far the probes are from the surface:

| Probe offset | ApexCloud / nanoflann k10 |
|---|---|
| 0 mm | 1.00 |
| 0.5 mm | 0.95 |
| 4.9 mm | 0.82 |
| 14.8 mm | 1.26 |
| 49 mm | 5.04 |

**Cause.** ApexCloud prunes with split-plane offsets. Around a thin surface the
split cells are much larger than the points inside them, so a query far off the
surface cannot discard cells whose points are all far away.

**Prototype.** A scratch prototype (not in the library) used each node's tight
point bounding box to choose the child order and as the bound, at 49 mm offset:
- **All nodes:** points examined per query fell from 5,543 to 330 and time from
  309 to 52 ms. Near queries became about 10–20% slower.
- **Nodes with at least 256 points only:** time fell from 309 to 74 ms, with
  5–10% extra cost on near LiDAR queries.

**Next step.** Carrying this into the exact search (scaled and plain paths,
radius and nearest) needs the same rounding arguments as the existing bounds.
The box faces are point coordinates, so the existing monotone-subtraction
argument applies. This is the next KD-tree task.
