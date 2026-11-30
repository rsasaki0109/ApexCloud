# Evaluation on additional LiDAR scans

> **Erratum (Aeva):** the Aeva fixture used here was decoded with the wrong record
> layout, so its Aeva rows and Aeva-specific findings are withdrawn. See
> [the erratum](aeva_layout_erratum.md) and the [real-data evaluation](real_data_evaluation.md).

Earlier results all used one Boreas Velodyne scan. This phase repeats the main
comparisons on two more hash-pinned CC BY 4.0 Boreas scans, fetched with
`benchmarks/fetch_lidar_sample.py --scan winter|aeva`:

| Fixture | Sensor and conditions | Points | Notes |
|---|---|---:|---|
| `first` (existing) | Velodyne Alpha Prime, 128 beams, autumn 2020 | 213,346 | [provenance](benchmarks/lidar_boreas_provenance.json) |
| `winter` | same Velodyne, snowy January 2021 sequence | 168,027 | [provenance](benchmarks/lidar_winter_provenance.json) |
| `aeva` | Aeva FMCW LiDAR, Boreas Road Trip sequence, December 2024 | 114,960 | 55,171 points lie beyond 1 km (up to 1.3×10⁸ m); [provenance as misread](benchmarks/lidar_aeva_provenance_misread_28byte.json); withdrawn, see the [erratum](aeva_layout_erratum.md) |

The PLY conversion keeps every field bit-for-bit. The `first` PLY is
byte-identical to the earlier fixture.

## Bug found: voxel centroids could leave their cells

On the Aeva scan, float32-quantized far-field coordinates often lie exactly on
voxel boundaries (for example x = 147458.0 with 0.5 m cells). The incremental
mean of identical boundary points could round one ulp below the boundary,
putting the centroid in the neighbouring cell. In double precision this affected
15 cells at 0.5 m and 22 at 2 m. The bug predates this work. Because the exact
mean lies within the per-axis [min, max] of the averaged values, coordinates and
attributes are now clamped to that range (`69f76cc`). Outputs on all earlier
fixtures are unchanged; the voxel harness accepts only differences equal to the
clamp. A regression test covers identical far-field points on boundaries.

## PCL and small_gicp adapter (current tree)

One run of each adapter command: seven repeats, float32 logical inputs, every
k10 query checked against an exhaustive oracle and every centroid against an
independent oracle. "fails oracle" means the library's output was rejected and
not timed. On the Aeva scan:
- small_gicp warns "voxel coord is out of range" and returns the wrong number of
  cells;
- PCL returns missing or repeated cells;
- ApexCloud passes.

| Scan | Operation | ApexCloud ms | small_gicp ms | PCL ms |
|---|---|---:|---:|---:|
| Winter (Velodyne, snow) | k10, 256 probes | 0.308 | 0.657 | 0.341 |
| Winter (Velodyne, snow) | k10, 10000 probes | 15.728 | 16.712 | 13.103 |
| Winter (Velodyne, snow) | build + probe | 25.261 | 36.717 | 24.999 |
| Winter (Velodyne, snow) | voxel 0.5 m | 7.630 | 12.148 | 5.529 |
| Winter (Velodyne, snow) | voxel 2 m | 4.322 | 9.990 | 4.047 |
| Aeva FMCW | k10, 256 probes | 0.510 | 0.651 | 0.397 |
| Aeva FMCW | k10, 10000 probes | 14.705 | 19.695 | 11.979 |
| Aeva FMCW | build + probe | 16.207 | 23.548 | 24.212 |
| Aeva FMCW | voxel 0.5 m | 12.263 | fails oracle | fails oracle |
| Aeva FMCW | voxel 2 m | 15.181 | fails oracle | fails oracle |

## nanoflann 2.0.2

| Scan | Operation | ApexCloud ms | nanoflann L10 ms | nanoflann L16 ms | nanoflann / ApexCloud |
|---|---|---:|---:|---:|---:|
| Winter | build | 26.114 | 25.917 | 23.201 | 0.99×, 0.89× |
| Winter | nearest | 7.644 | 7.459 | 7.307 | 0.98×, 0.96× |
| Winter | knn1 | 7.818 | 7.429 | 7.464 | 0.95×, 0.95× |
| Winter | knn10 | 19.985 | 20.714 | 20.180 | 1.04×, 1.01× |
| Winter | knn17 | 27.145 | 28.038 | 26.991 | 1.03×, 0.99× |
| Winter | knn64 | 90.642 | 103.306 | 94.484 | 1.14×, 1.04× |
| Winter | radius 0.5 m | 295.008 | 281.155 | 287.091 | 0.95×, 0.97× |
| Aeva | build | 15.113 | 20.570 | 18.791 | 1.36×, 1.24× |
| Aeva | nearest | 6.563 | 5.683 | 5.208 | 0.87×, 0.79× |
| Aeva | knn1 | 6.106 | 5.172 | 5.299 | 0.85×, 0.87× |
| Aeva | knn10 | 17.794 | 13.494 | 11.946 | 0.76×, 0.67× |
| Aeva | knn17 | 23.879 | 18.258 | 16.485 | 0.76×, 0.69× |
| Aeva | knn64 | 82.847 | 52.364 | 49.040 | 0.63×, 0.59× |
| Aeva | radius 0.5 m | 28.388 | 27.663 | 26.443 | 0.97×, 0.93× |

## Same-binary before/after on the new scans

KD harness against `9ab5b17` (1,000 queries):

| Scan | Operation | `9ab5b17` ms | Current ms | Ratio |
|---|---|---:|---:|---:|
| Winter | build | 31.767 | 32.684 | 0.972× |
| Winter | nearest | 0.659 | 0.654 | 1.008× |
| Winter | knn1 | 0.678 | 0.683 | 0.992× |
| Winter | knn10 | 1.955 | 1.946 | 1.005× |
| Winter | knn17 | 2.789 | 2.924 | 0.954× |
| Winter | knn64 | 11.366 | 11.817 | 0.962× |
| Winter | radius 0.5 m | 49.449 | 39.771 | 1.243× |
| Winter | radius 0.5 m: radius() vs radius_into() | 36.224 | 30.783 | 1.177× |
| Aeva | build | 16.124 | 17.025 | 0.947× |
| Aeva | nearest | 0.499 | 0.512 | 0.974× |
| Aeva | knn1 | 0.508 | 0.521 | 0.976× |
| Aeva | knn10 | 1.667 | 1.596 | 1.044× |
| Aeva | knn17 | 2.238 | 2.289 | 0.978× |
| Aeva | knn64 | 8.551 | 8.879 | 0.963× |
| Aeva | radius 0.5 m | 3.726 | 3.278 | 1.137× |
| Aeva | radius 0.5 m: radius() vs radius_into() | 3.696 | 3.082 | 1.199× |

Voxel harness against `115e81b`:

| Scan | Variant | Leaf | `115e81b` ms | Current ms | Ratio |
|---|---|---:|---:|---:|---:|
| Winter | attributes | 0.5 | 18.188 | 8.179 | 2.224× |
| Winter | attributes | 2 | 15.227 | 6.267 | 2.430× |
| Winter | xyz | 0.5 | 14.855 | 7.265 | 2.045× |
| Winter | xyz | 2 | 13.197 | 4.877 | 2.706× |
| Aeva | attributes | 0.5 | 20.786 | 15.381 | 1.351× |
| Aeva | attributes | 2 | 18.014 | 14.358 | 1.255× |
| Aeva | xyz | 0.5 | 13.267 | 12.705 | 1.044× |
| Aeva | xyz | 2 | 17.172 | 18.012 | 0.953× |

## Findings

- **Winter (same Velodyne, snow):**
  - k10 is roughly on par with PCL, within run noise: 0.308 versus 0.341 ms at
    256 probes. At 10,000 probes the ApexCloud reserved-workspace row is 15.7 ms
    and the convenience-API row in the same run is 11.8 ms, against 13.1 ms for
    PCL. One run cannot rank them.
  - ApexCloud is faster than small_gicp.
  - Voxel centroids are close to PCL at 2 m and slower at 0.5 m.
  - Against nanoflann the results are near parity (0.95–1.14×), with ApexCloud
    ahead at k64.
  - Voxel before/after gains are 2.0–2.7×.
- **Aeva (different sensor, extreme far returns):** the conclusions do **not** all
  hold.
  - PCL k10 is about 20% faster than ApexCloud.
  - nanoflann is 1.2–1.7× faster for nearest and kNN (k64 0.59–0.63×). The gap
    is larger for far-field queries.
  - ApexCloud still builds 1.24–1.36× faster and is the only library whose voxel
    output passes the oracle. That output is slower than on Velodyne data, because
    the far returns force the wide-key fallback.
  - Two attempted remedies were measured and rejected:
    - Choosing the near child by its actual extent gave no Aeva gain and slowed
      most other datasets by 2–14%.
    - Reusing leaf deltas gave no gain beyond noise.
  - The cause of the Aeva kNN gap remains open. A follow-up
    [split-rule investigation](kdtree_split_rules.md) traced part of it to far
    returns and coordinate quantization and adds an opt-in midpoint rule.

Evidence: `multi_winter_*` and `multi_aeva_*` files and
[environment](benchmarks/multidataset_environment.json). Reproduce with
`python3 benchmarks/run_multidataset.py --work work --output results` after
fetching the fixtures.
