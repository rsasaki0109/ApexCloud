# XYZ storage measurements

These results describe this executable, compiler, machine, and run. They do not establish a universal storage-layout winner.

## Run metadata

- **timestamp_utc**: 2026-11-28T09:32:28Z
- **platform**: Linux-7.0.0-42-generic-x86_64-with-glibc2.39
- **machine**: x86_64
- **cpu**: Intel Core i5-1145G7 @ 2.60GHz
- **logical_cpus**: 8
- **sizes**: [1000, 10000, 100000, 1000000, 10000000]
- **distributions**: ["uniform", "clustered", "sparse", "skewed"]
- **threads**: [1, 4]
- **warmups**: {"algorithms": 1, "layout": 2}
- **repeats**: {"algorithms": 5, "normals": 3, "layout": 7}
- **command**: {"build": "work/build-pcl", "output": "outputs/ApexCloud/docs/benchmarks", "sizes": [1000, 10000, 100000, 1000000, 10000000], "distributions": ["uniform", "clustered", "sparse", "skewed"], "threads": [1, 4], "pcd": null}
- **peak_rss_scope**: not measured; use /usr/bin/time -v per invocation
- **allocations**: not measured; use heaptrack on per-kernel invocations; Eigen may bypass C++ new
- **cache_policy**: warm cache; no eviction; input generation and index build excluded from query timing
- **numerics**: KD queries checked against brute force; layout compares same formulas and values
- **compiler**: c++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0 Copyright (C) 2023 Free Software Foundation, Inc. This is free software; see the source for copying conditions.  There is NO warranty; not even for MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
- **commit**: uncommitted
- **pcl_version**: 1.14.0
- **layout_command**: apexcloud_layout --sizes 1000,10000,100000,1000000,10000000 --repeats 7 --warmup 2
- **measurement_limitations**: Shared development host; some smaller-size algorithm measurements overlapped compilation. No fixed CPU affinity/frequency or isolated-hardware claim. Rerun for performance decisions.
- **binary_sha256**: {"apexcloud_bench": "d5801448c1475db73108bcfb27f3fe494aa9d8b6dba714413bcd8deb6b93669d", "apexcloud_layout": "1997cf0d4a5821a4eaf4d6ce9bde690a4f1f5d3380d04b38ef9d9ce57a8cb5bf"}
- **benchmark_source_sha256**: e2620aa95d3ceec3c19d2975e72cf023a7a2060bfd87de8ba0f00a212bdfe892

Input CSV: `layout.csv`.

## Method

Packed AoS stores three adjacent float coordinates. SoA uses three separate float arrays. AoSoA16 uses 64-byte-aligned blocks with 16 floats per coordinate; its final block can contain unused padding. Identical deterministic points feed every layout. Centroid accumulates in double. The affine kernel reads the source and writes a distinct preallocated destination.

Allocation, point generation, checksums, and correctness checks are outside the timed intervals. Warmup runs precede repeated measurements. Each result reports the median and observed minimum/maximum; the range is not a confidence interval. Full-output checksum consumption follows each interval. Every transformed coordinate is checked against the same affine formula, and centroid is checked against a double reference.

Centroid bytes count source storage; transform bytes count source plus destination storage, including block padding. These are allocated payload bytes, not measured memory traffic. The centroid and affine kernels touch all coordinates; subsets of fields, neighborhood search, insertion, and concurrent workloads can favor different layouts. This harness uses direct float-array kernels rather than Eigen expressions; library API performance also needs separate measurement.

![Median kernel timings](layout_results.svg)

## Measurements

| Points | Kernel | Layout | Median ms | Min–max ms | Payload bytes | Checksum | Max abs. error |
| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: |
| 1,000 | centroid | AoS | 0.001773 | 0.001734–0.001925 | 12,000 | -144.646187 | 0 |
| 1,000 | centroid | SoA | 0.002104 | 0.002048–0.002245 | 12,000 | -144.646187 | 0 |
| 1,000 | centroid | AoSoA16 | 0.002199 | 0.002142–0.002263 | 12,096 | -144.646187 | 0 |
| 10,000 | centroid | AoS | 0.017114 | 0.017059–0.017191 | 120,000 | -7.7154375 | 0 |
| 10,000 | centroid | SoA | 0.02055 | 0.020439–0.021022 | 120,000 | -7.7154375 | 0 |
| 10,000 | centroid | AoSoA16 | 0.022499 | 0.022315–0.022668 | 120,000 | -7.7154375 | 0 |
| 100,000 | centroid | AoS | 0.177855 | 0.171395–0.862271 | 1,200,000 | -0.889565 | 0 |
| 100,000 | centroid | SoA | 0.203771 | 0.200585–0.210375 | 1,200,000 | -0.889565 | 0 |
| 100,000 | centroid | AoSoA16 | 0.225826 | 0.224604–0.232353 | 1,200,000 | -0.889565 | 0 |
| 1,000,000 | centroid | AoS | 1.99488 | 1.95625–2.03099 | 12,000,000 | -0.097302375 | 0 |
| 1,000,000 | centroid | SoA | 2.61509 | 2.55742–2.88917 | 12,000,000 | -0.097302375 | 0 |
| 1,000,000 | centroid | AoSoA16 | 2.90605 | 2.87894–3.33877 | 12,000,000 | -0.097302375 | 0 |
| 10,000,000 | centroid | AoS | 23.9931 | 22.9257–25.6981 | 120,000,000 | -0.0109691438 | 0 |
| 10,000,000 | centroid | SoA | 26.9521 | 26.5928–27.2156 | 120,000,000 | -0.0109691438 | 0 |
| 10,000,000 | centroid | AoSoA16 | 25.0587 | 24.9381–25.7628 | 120,000,000 | -0.0109691438 | 0 |
| 1,000 | transform | AoS | 0.002632 | 0.002603–0.002841 | 24,000 | 58152.4531 | 0 |
| 1,000 | transform | SoA | 0.001006 | 0.000987–0.00107 | 24,000 | 58152.4531 | 0 |
| 1,000 | transform | AoSoA16 | 0.005339 | 0.005296–0.005364 | 24,192 | 58152.4531 | 0 |
| 10,000 | transform | AoS | 0.025889 | 0.025691–0.026364 | 240,000 | -56720.1562 | 0 |
| 10,000 | transform | SoA | 0.014494 | 0.014408–0.014608 | 240,000 | -56720.1562 | 0 |
| 10,000 | transform | AoSoA16 | 0.053231 | 0.052793–0.053772 | 240,000 | -56720.1562 | 0 |
| 100,000 | transform | AoS | 0.275747 | 0.259004–0.319017 | 2,400,000 | -21495.8438 | 0 |
| 100,000 | transform | SoA | 0.318695 | 0.312108–0.325142 | 2,400,000 | -21495.8438 | 0 |
| 100,000 | transform | AoSoA16 | 0.541324 | 0.535029–0.545149 | 2,400,000 | -21495.8438 | 0 |
| 1,000,000 | transform | AoS | 3.22004 | 3.02314–4.21652 | 24,000,000 | 53683.0625 | 0 |
| 1,000,000 | transform | SoA | 4.58035 | 4.53789–5.25312 | 24,000,000 | 53683.0625 | 0 |
| 1,000,000 | transform | AoSoA16 | 6.28193 | 6.2334–6.77397 | 24,000,000 | 53683.0625 | 0 |
| 10,000,000 | transform | AoS | 35.2583 | 34.0355–36.23 | 240,000,000 | 84994.4844 | 0 |
| 10,000,000 | transform | SoA | 28.1579 | 27.372–28.846 | 240,000,000 | 84994.4844 | 0 |
| 10,000,000 | transform | AoSoA16 | 70.6677 | 63.5869–90.177 | 240,000,000 | 84994.4844 | 0 |

## Scope of the design decision

The current core uses packed XYZ columns to provide compact ownership and direct Eigen access. This benchmark supplies evidence about two access patterns; it does not require changing that contract. Borrowed strided views allow external AoS or SoA memory. An internal layout change should also account for neighborhood kernels, adapter copies, allocation behavior, and real application workloads.
