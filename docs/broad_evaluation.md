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

### Far queries: the weakness before tight-box bounds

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

### Far queries: tight-box bounds (implemented)

The library now stores a tight point bounding box for every node with at least
512 points and uses it, only when the query lies outside the node's own box, to
order the children and as an exact lower bound on both the scaled and plain
search paths. The median split also takes a 1023-point sample median for ranges
of at least 1024 points (exact median when a side would hold less than a
quarter). Measured with `run_gap_round.py --only dragon_nanoflann --rounds 2
--baseline 16bb96c` (`docs/benchmarks/kdtree_far_queries/`; baseline and
candidate alternate in each round, every output verified by the harness),
ApexCloud / nanoflann leaf 16 medians on the same run:

| Probe offset (`--probe-scale`) | nearest | k1 | k10 | k64 | radius 2 mm | build (1 thread) |
|---|---|---|---|---|---|---|
| 0.2 mm (0.004) | 1.06 → 1.15 | 1.16 → 1.30 | 1.03 → 1.15 | 0.82 → 0.84 | 0.76 → 0.76 | 1.48 → 1.32 |
| 4.9 mm (0.1) | 1.21 → 1.20 | 1.32 → 1.25 | 1.12 → 1.12 | 0.86 → 0.80 | 0.88 → 0.90 | 1.51 → 1.34 |
| 14.8 mm (0.3) | 1.77 → 1.20 | 1.88 → 1.26 | 1.55 → 1.16 | 1.04 → 0.89 | 1.00 → 0.90 | 1.68 → 1.28 |
| 49 mm (1) | 4.57 → 1.21 | 5.23 → 1.26 | 3.65 → 1.04 | 1.73 → 0.82 | 0.96 → 0.76 | 1.59 → 1.26 |

- At 49 mm, ApexCloud nearest fell from 211 to 49 ms and k10 from 244 to
  70 ms; far queries are now within 4–26% of nanoflann for k ≤ 10 and faster
  for k64 and radius.
- Near probes (0.2 mm) became 7–12% slower relative to nanoflann for
  nearest/k1/k10 (two rounds on a shared VM; the absolute medians moved by
  −7% to +14%), the cost of the box test at large nodes.
- The single-thread median build is 18–28% faster than before but still
  1.26–1.34× nanoflann's in-place build; the midpoint rule remains the faster
  build (0.87–0.95×).

On the six Boreas LiDAR scans (`run_gap_round.py --only real_nanoflann
--rounds 1`, `docs/benchmarks/round_1234/real/`), where queries are near the
points, the same change costs a little: ApexCloud / nanoflann leaf 16 for
nearest went from 0.81–0.91 to 0.89–1.07 and for k10 from 0.90–1.07 to
1.01–1.22 (k64 0.76–0.89 → 0.79–1.02, radius 0.5 m 0.45–0.75 → 0.49–0.80);
the build ratio moved from 0.89–1.31 to 0.92–1.16. A follow-up A/B on three
scans (current, boxes disabled, sample median disabled; 1–2 rounds) put each
variant within 3–7% of the others, so the near-query cost is a few percent
shared by the box test and the sampled split, at the level of run-to-run
noise on this host. It is accepted for the 4× gain on far queries; no
LiDAR-query speedup is claimed.

**Follow-up after 0949b98, mostly negative.** A scratch harness timed
ApexCloud against nanoflann (leaf 10) on the same queries. Setup:
- 20,000 probes per cloud, with the same probe rule as `nanoflann_compare.cpp`.
- One warmup, then the median of 6 timed repeats per process.
- Equal distance checksums for both libraries.
- Variants run alternately, 3 rounds, on the six Boreas scans and the dragon.

Variants and results:
- **Boxes disabled vs the current tree (LiDAR):** the geometric-mean ratio
  improved by 4–5% for nearest (0.92 → 0.88 in one run, 0.96 → 0.90 in
  another) and by about 3–4% for k10. That is the remaining cost of the box
  test on near queries.
- **Sampled median disabled:** k10 became about 10% slower (0.87 → 0.97), so
  the sampled split is not the cause.
- **Boxes only at nodes with at least 2048 points:** it gives up much of the
  far-query gain (dragon at 49 mm, nearest 1.14 → 1.58), so it was rejected.
- **Compact box storage (592351d):** boxes held only for box nodes, in
  preorder, with the slot kept in the node padding. Absolute time for nearest
  did not change, and k10 was 5–15% slower in every round, so it was reverted
  (11e8752).

The library is unchanged. The remaining cost is a few percent on near queries
in exchange for 3–4× faster far queries.

## Voxel filter and normals after this round

`run_basic_ops.py` at 16bb96c and at 9c564dc
(`docs/benchmarks/round_1234/basic_{base,new}/`; ApexCloud and Open3D 0.20.0
alternate per cloud and thread count):

| Cloud | voxel 4 threads ms (/ Open3D) | normals k20 1 thread ms | normals k20 4 threads ms |
|---|---|---|---|
| summer | 7.9 (0.56) → 3.5 (0.25) | 479 → 461 | 143 → 120 |
| winter | 8.7 (0.76) → 4.7 (0.47) | 591 → 542 | 189 → 166 |
| aeva | 2.8 (0.87) → 1.9 (0.58) | 178 → 158 | 65 → 52 |
| autumn | 9.1 (0.58) → 5.0 (0.30) | 567 → 539 | 172 → 162 |
| night | 9.1 (0.49) → 3.9 (0.21) | 510 → 483 | 128 → 132 |
| spring | 8.2 (0.49) → 3.7 (0.27) | 550 → 511 | 191 → 149 |
| dragon | 18.8 (1.31) → 5.2 (0.37) | 1120 → 1029 | 380 → 261 |

- The voxel filter now uses the requested threads (parallel radix sort; output
  identical for any thread count) and is 1.5–3.6× faster with four threads.
  Single-thread voxel times are unchanged within noise (dragon 16.0 →
  14.6 ms; Open3D's own dragon time varied from 20.5 to 13.4 ms between the
  two runs, so no single-thread ratio is claimed).
- Normals (two-pass moments, closed-form eigensolver with an iterative
  fallback) are 4–11% faster single-threaded and up to 1.5× faster with four
  threads on the dragon (one round each).
- Against PCL on the dragon (`features_dragon`, two runs of the current code):
  0.93 and 0.96 of PCL's time single-threaded (previously 1.07) and 0.74 and
  0.75 of PCL OMP with four threads; on the LiDAR scans 0.82–0.86 single-
  threaded (`docs/benchmarks/round_1234/features/`). The two runs differed by
  up to 10% per scan, so these ratios carry that uncertainty.

