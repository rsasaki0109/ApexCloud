# Voxel centroids: radix sort, fast exact keys and hoisted channels

`voxel_downsample` was about 2.5× slower than PCL on the Boreas scan in earlier
reports. A callgrind profile (Boreas, leaf 0.5 m, three attribute channels)
attributed about 32% of the work to `std::stable_sort`. About 18% went to key
computation, which used a `long double` division and floor per coordinate, and
the rest to the reduction, including a `std::map` lookup by channel name for every
output cell. Output must stay bit-identical: the same cells in the same
lexicographic order, with means computed by the same incremental expression in
input order.

## Changes

- **Stable LSD radix sort** (11-bit digits) on the compact `uint64` cell key.
  It is stable, so equal keys keep input order exactly like `stable_sort`. Wide
  keys that cannot be packed still use `stable_sort`.
- **Fast exact voxel key.** The key is computed as a double quotient `q = x/leaf`
  using truncation instead of a `floor` library call. It is used when `|q| < 2^52`
  and `q` is not an integer. A correctly rounded quotient that is not an integer
  cannot have crossed an integer, so its floor equals the exact floor. Any
  long-double rounding that would land on an integer forces the double quotient
  onto that integer too. Integral or huge quotients take the original
  `long double` computation, so keys are identical by construction. The change
  applies to every user of `voxel_key` (voxel, approximate voxel, uniform sampling).
- **Channels resolved once.** Attribute matrices are looked up once per call;
  single-row channels use a scalar loop with the same per-element expression.
- A local struct inside the generic reducer lambda crashed Clang 18's front end.
  It is declared at function scope instead.

## Tests

New tests check `voxel_key` against an independent `long double` floor at 6,000
multiples of each leaf and their `nextafter` neighbours, on both signs. Leaves
include 0.1, 0.3 and 1/3, which are not exactly representable, and 1e-7.
Values near 2^51, 2^52, 2^53 and 2^60 times the leaf cover the fallback boundary.
Existing tests compare complete outputs with an independent sorted-map grouping,
including wide and overflowing grids. All 12 suites pass in Release (Eigen
3.4.0), ASan/UBSan, TSan, Eigen 5.0.0, GCC and Clang
`-march=native -ffp-contract=fast`, and the PCL/small_gicp build.

## Same-binary before/after against `115e81b`

`benchmarks/voxel_radix_compare.cpp` freezes the `115e81b` `voxel_downsample`
and `voxel_key`, and requires complete XYZ and attribute outputs to match
exactly before timing. Median of 7 (synthetic) or 11 (Boreas) alternating
repeats after one warmup; single thread; float input.

| Dataset | Channels | Leaf | Cells | Baseline ms | Candidate ms | Ratio | Baseline range | Candidate range |
|---|---:|---:|---:|---:|---:|---:|---|---|
| uniform-negative | 1 | 0.5 | 939985 | 185.858 | 68.706 | 2.705× | 181.584–200.195 | 63.842–71.604 |
| uniform-dense | 1 | 5 | 8000 | 127.726 | 51.418 | 2.484× | 124.386–129.888 | 48.741–53.893 |
| line | 1 | 0.5 | 200 | 175.548 | 118.683 | 1.479× | 108.374–182.352 | 60.172–126.984 |
| wide-fallback | 1 | 1 | 6 | 139.751 | 150.056 | 0.931× | 136.413–141.422 | 147.944–152.363 |
| input-ply-attributes | 3 | 0.5 | 21806 | 20.259 | 8.986 | 2.254× | 20.017–21.348 | 8.411–9.383 |
| input-ply-attributes | 3 | 2 | 3849 | 17.517 | 7.200 | 2.433× | 17.388–17.755 | 6.954–8.865 |
| input-ply-xyz | 0 | 0.5 | 21806 | 17.569 | 8.507 | 2.065× | 16.803–24.948 | 7.999–10.808 |
| input-ply-xyz | 0 | 2 | 3849 | 15.279 | 5.777 | 2.645× | 15.074–17.691 | 5.548–10.636 |

The uniform, dense and real-scan cases are 2.0–2.7× faster, and the line case
1.48× (wide baseline range). **The wide-coordinate fallback is 0.93× slower**:
its keys exceed the fast-path range, so each coordinate pays the fast-path test
before the original computation.

## External Boreas adapter (current tree)

Three runs of `apexcloud_lidar_compare` (seven repeats each, XYZ only, float32
logical inputs; PCL computes in float, ApexCloud and small_gicp in double). Every
output centroid passes the adapter's independent oracle.

| Operation | Library | Round medians ms | Median of rounds ms |
|---|---|---|---:|
| voxel centroids, leaf 0.5 m | apexcloud | 10.338, 6.288, 6.324 | 6.324 |
| voxel centroids, leaf 0.5 m | small_gicp | 20.018, 14.934, 16.821 | 16.821 |
| voxel centroids, leaf 0.5 m | pcl | 10.071, 7.048, 7.100 | 7.100 |
| voxel centroids, leaf 2 m | apexcloud | 8.784, 5.384, 5.471 | 5.471 |
| voxel centroids, leaf 2 m | small_gicp | 16.273, 12.069, 12.163 | 12.163 |
| voxel centroids, leaf 2 m | pcl | 7.628, 5.238, 5.251 | 5.251 |

ApexCloud voxel centroids are now roughly at parity with PCL on this scan and
about 2.2–2.8× faster than small_gicp. Earlier reports measured ApexCloud about
2.5× slower than PCL. Times drift between rounds on this shared VM.

Evidence: [synthetic](benchmarks/voxel_radix_synthetic.csv), [Boreas](benchmarks/voxel_radix_boreas.csv),
external rounds `voxel_radix_lidar_r*.csv`, and
[commands, environment and hashes](benchmarks/voxel_radix_environment.json).
Reproduce with `python3 benchmarks/run_voxel_radix.py --work work --output results`.
