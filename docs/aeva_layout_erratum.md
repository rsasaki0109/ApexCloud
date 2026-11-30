# Erratum: the Aeva fixture was read with the wrong record layout

## What was wrong

`benchmarks/fetch_lidar_sample.py --scan aeva` decoded the Boreas Aeva scan
`boreas-2024-12-03-10-24/aeva/1733239500199995.bin` as 28-byte records of seven
float32 fields: x, y, z, intensity, Doppler, laser number, time. That list comes
from a stale comment in pyboreas `DATA_REFERENCE.md`.

The documented layout, in pyboreas `DATA_RT_REFERENCE.md` ("### Aeva") and
`utils.load_lidar`, is different:
- each point is 40 bytes;
- x, y, z, radial velocity, intensity, signal quality, reflectivity and time
  offset are float32;
- a 64-bit flag word follows. The loader notes that "pointflags is a float64, so
  counts as two fields if you're loading 10 fields as float32".

The file size (3,218,880 bytes) is divisible by both 28 and 40, so the wrong
stride raised no error. Read with 28-byte records:
- **Point count:** 114,960 "points" instead of 80,472.
- **Coordinates:** most coordinates came from other fields. The time offset
  (about 6.4×10⁶) and the two flag halves (about 1.7×10⁷ and 1.3×10⁵) landed in
  coordinate slots.
- **Far returns:** these produced the "55,171 returns at 10⁶–1.3×10⁸ m".
- **Quantization:** they also produced the apparent coordinate quantization.

With the documented layout:
- the scan has 80,472 points, all within 192 m;
- it covers a forward-facing field of view (x from 1.0 to 191.8 m).

A second Aeva pair fetched by `fetch_boreas_pairs.py` has the same 40-byte layout.
Its sizes are not divisible by 28, which exposed the error.

## Corrected

- `fetch_lidar_sample.py` and `fetch_boreas_pairs.py` decode Aeva as eight float32
  fields plus the flag word, kept bit-for-bit as two `uint` PLY properties
  (`flags_low`, `flags_high`).
- The corrected `boreas_aeva_scan.ply` has SHA-256
  `e3e69ca932a0da481dc7ac2a949139ce7b235990868451b465335003667e7a85`. The source
  `.bin` hash is unchanged.

## Affected conclusions

These statements described the misread cloud, not the Aeva sensor. They are
withdrawn:
- [Multi-scan evaluation](multidataset_evaluation.md): the Aeva rows (search,
  voxel and ICP timings), the "far returns" description, and the statement that
  small_gicp and PCL voxel outputs fail the centroid oracle on Aeva.
- [Split rules](kdtree_split_rules.md): the Aeva investigation ("far returns",
  "quantization") and the Aeva rows of the split-rule table. The
  `KDTreeSplitRule::midpoint` option and its Velodyne measurements are unaffected;
  only its motivation came from the misread cloud.
- [GICP](gicp.md) and the [gap follow-up](kdtree_gap_followup.md): every Aeva row,
  including the Aeva GICP ratios and the Aeva nanoflann ratios.
- [Comparisons](comparisons.md): the Aeva statements in the "Current" and
  "Earlier: additional scans and GICP" sections.

## Not affected

- **Voxel centroid rounding fix (`69f76cc`).** The misread cloud contained real
  float values of 10⁶–10⁸, and centroids of identical far-field points could
  escape their cell. That bug is real for such inputs. It is fixed, and its
  regression test builds its own far-field points, independent of the fixture.
- **Velodyne results.** All Velodyne results, synthetic results and the
  optimizations themselves. Query results never depended on the fixture.

The corrected Aeva scan, other Boreas sequences and real consecutive-scan GICP
pairs are measured in the [real-data evaluation](real_data_evaluation.md).
