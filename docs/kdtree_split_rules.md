# KD split rules and the Aeva gap

> **Erratum (Aeva):** the Aeva fixture used here was decoded with the wrong record
> layout, so its Aeva rows and Aeva-specific findings are withdrawn. See
> [the erratum](aeva_layout_erratum.md) and the [real-data evaluation](real_data_evaluation.md).

The [multi-scan evaluation](multidataset_evaluation.md) found nanoflann 1.2–1.7×
faster than ApexCloud for kNN on the Aeva FMCW scan. This page records the
investigation and the resulting opt-in split rule.

## Investigation

- **Far returns.** 55,171 of the 114,960 Aeva points lie at 10⁶–1.3×10⁸ m. A pure
  sliding-midpoint split, as in nanoflann, made far-field k10 queries 1.9×
  faster (7.25 → 3.83 ms per 5,000 queries). The same split made dense Velodyne
  near-field queries 1.13–1.4× slower.
- **Quantization.** Even after cropping to 1 km, nanoflann stayed 1.3–1.85× faster.
  The cropped cloud has only 34,159 distinct x and 24,705 distinct z values among
  59,789 points; the Velodyne scans are about 99% distinct. ApexCloud visits a
  similar number of leaves per k10 query as on Velodyne data (7.9 versus 5.9–7.4).
- **Radius semantics.** Validating on the cropped cloud exposed a difference in
  contracts, not a bug: nanoflann's radius search is exclusive (`dist < r²`),
  while ApexCloud's is inclusive. An exhaustive count agrees with ApexCloud. The
  nanoflann adapter now requests `nextafter(r², ∞)`, which for doubles is exactly
  `dist ≤ r²`.
- **Rejected remedies:**
  - Choosing the near child by its real extent: no Aeva gain, 2–14% slower elsewhere.
  - Reusing leaf deltas: no gain beyond noise.
  - Hybrid midpoint/median thresholds of 1/10, 1/4 and 0.4: no consistent result.

## `KDTreeSplitRule::midpoint`

`KDTree(cloud, leaf_size, threads, KDTreeSplitRule::midpoint)` splits the
occupied span of the widest axis in half (values below go left). The rule falls
back to the median split, including its tie handling, when the span overflows or
when either side would hold less than 1/64 of the points. That fallback bounds the
depth on pathological spacings to about 64·ln n. The default stays
`KDTreeSplitRule::median`. Query results are identical for either rule. Tests cover:
- far outliers;
- exponential spacing (the depth guard);
- quantized and duplicate coordinates;
- threaded construction;
- comparison against the oracle for nearest, kNN and `radius_into`.

## Measurement

`benchmarks/kdtree_split_rules.cpp` checks that every query output (indices and
distance bits) is identical between the rules, then times both in alternating
order: 10,000 seed-7701 probes (75% displaced), seven repeats after one warmup.

| Scan | Operation | Median rule ms | Midpoint rule ms | Median / midpoint | Ranges |
|---|---|---:|---:|---:|---|
| Autumn (Velodyne) | build | 36.552 | 28.589 | 1.279× | 32.33–49.60 / 27.14–32.12 |
| Autumn (Velodyne) | nearest | 8.127 | 8.809 | 0.923× | 6.09–12.67 / 8.27–9.32 |
| Autumn (Velodyne) | knn10 | 17.653 | 18.081 | 0.976× | 13.38–25.69 / 17.55–19.04 |
| Autumn (Velodyne) | knn64 | 79.581 | 75.693 | 1.051× | 70.71–111.69 / 74.37–87.71 |
| Autumn (Velodyne) | radius 0.5 m | 744.629 | 751.614 | 0.991× | 710.97–819.75 / 730.57–872.85 |
| Winter (Velodyne) | build | 26.052 | 20.170 | 1.292× | 25.59–28.49 / 19.64–28.82 |
| Winter (Velodyne) | nearest | 6.666 | 6.388 | 1.043× | 5.59–7.29 / 5.47–12.01 |
| Winter (Velodyne) | knn10 | 14.837 | 13.813 | 1.074× | 14.14–16.42 / 13.23–21.59 |
| Winter (Velodyne) | knn64 | 80.463 | 73.191 | 1.099× | 76.01–86.85 / 69.23–77.48 |
| Winter (Velodyne) | radius 0.5 m | 295.195 | 293.708 | 1.005× | 289.67–340.87 / 287.74–298.36 |
| Aeva, all points | build | 17.105 | 15.409 | 1.110× | 16.84–17.89 / 14.48–31.98 |
| Aeva, all points | nearest | 6.031 | 5.499 | 1.097× | 5.49–8.16 / 5.12–7.58 |
| Aeva, all points | knn10 | 17.646 | 15.505 | 1.138× | 16.19–20.09 / 14.13–17.28 |
| Aeva, all points | knn64 | 80.959 | 72.037 | 1.124× | 78.50–87.40 / 69.97–92.00 |
| Aeva, all points | radius 0.5 m | 28.581 | 29.148 | 0.981× | 27.49–30.71 / 28.04–39.57 |
| Aeva, within 1 km | build | 11.766 | 9.182 | 1.281× | 8.88–12.08 / 6.97–9.36 |
| Aeva, within 1 km | nearest | 8.747 | 6.548 | 1.336× | 5.14–9.58 / 5.01–9.58 |
| Aeva, within 1 km | knn10 | 24.617 | 20.481 | 1.202× | 15.87–25.50 / 14.30–23.58 |
| Aeva, within 1 km | knn64 | 117.335 | 106.546 | 1.101× | 82.46–119.17 / 78.81–107.98 |
| Aeva, within 1 km | radius 0.5 m | 66.410 | 64.605 | 1.028× | 46.79–67.08 / 47.10–65.40 |

Findings:
- **Construction:** midpoint is 1.11–1.29× faster on every input.
- **Aeva:** midpoint queries are 1.10–1.34× faster (radius unchanged).
- **Winter:** midpoint is roughly neutral to 1.10× faster.
- **Autumn:** nearest measured 0.92× and k10 0.98× with overlapping ranges. A
  real slowdown there cannot be excluded.

Midpoint is therefore recommended for heavily quantized or far-return sensors such
as this Aeva scan, but it is not the default. nanoflann remains faster on the Aeva
scan even with midpoint: k10 is about 15.5 ms here versus 11.9–13.5 ms in the
[multi-scan run](multidataset_evaluation.md), measured in separate runs. The
remaining gap is open.

Evidence: `kdtree_split_*` files, [summary](benchmarks/kdtree_split_summary.csv)
and [environment](benchmarks/kdtree_split_environment.json). Reproduce with
`python3 benchmarks/run_kdtree_split.py --work work --output results`.

## Follow-up

See the [gap follow-up](kdtree_gap_followup.md):
- With the midpoint rule, Aeva nearest and k64 are now faster than nanoflann in
  the same process.
- k10 remains 1.16× slower.
- An adaptive median/midpoint rule was measured and rejected.
