# ApexCloud and Cloudini compression comparison

The optional [adapter](../benchmarks/cloudini_compare.cpp) builds against the real
[Cloudini library](https://github.com/facontidavide/cloudini), outside the ApexCloud
core. Cloudini 1.5.1, commit `02984ecc5b5b6ffcef84e569dd02c98c949b5b71`, is Apache-2.0.
No Cloudini code is copied into ApexCloud. Its library uses ZSTD and LZ4; the
ApexCloud core remains Eigen-only. [Environment and codec metadata](benchmarks/cloudini_environment.json)
record the actual compiled configuration.

## Reproduction

From a checkout root, with a separate Cloudini checkout at the recorded revision:

```sh
cmake -S /path/to/cloudini/cloudini_lib -B /path/to/cloudini-build \
  -DCMAKE_BUILD_TYPE=Release -DCLOUDINI_FORCE_VENDORED_DEPS=OFF \
  -DCLOUDINI_BUILD_TOOLS=OFF -DCLOUDINI_BUILD_BENCHMARKS=OFF \
  -DCLOUDINI_WITH_PCL=OFF -DBUILD_TESTING=OFF -DCLOUDINI_INSTALL=OFF
cmake --build /path/to/cloudini-build -j2
c++ -std=c++20 -O3 -DNDEBUG -msse4.1 \
  -I include -I /usr/include/eigen3 \
  -I /path/to/cloudini/cloudini_lib/include benchmarks/cloudini_compare.cpp \
  -L /path/to/cloudini-build -Wl,-rpath,/path/to/cloudini-build \
  -lcloudini_lib -pthread -o cloudini_compare
./cloudini_compare --sizes 1000 10000 100000 1000000 --repeats 5 \
  --output docs/benchmarks/cloudini.csv
```

This example reflects the measured x86 host. Cloudini automatically adds
`-msse4.1`; the adapter uses the same target flag for ApexCloud. ARM builds require
the corresponding native configuration instead of that x86 flag. The host supplied
ZSTD 1.5.5 and LZ4 1.9.4. Upstream detected an installed ament package and therefore
built a shared library; this changes linkage without adding a ROS runtime API to
the adapter. Shared ZSTD/LZ4 dependencies are resolved by that library. A standalone
static build may require explicit `-lzstd -llz4` linkage.

## Compared contracts

The lossless rows compare APXC format 1 XOR/ULEB128 plus CRC32 against Cloudini
format 6 `LOSSLESS` plus ZSTD level 1. Cloudini's public API explicitly supports
lossless floating-point encoding, even though its README focuses on quantization.
Both reconstruct the complete schema and every float32 object bit for the tested
XYZ and XYZI inputs. The codecs use different formats, predictors and integrity
mechanisms: this experiment does not imply identical corruption-detection behavior.

Separately labeled Cloudini `LOSSY` rows use a 0.001 resolution for every float32
field, ZSTD level 1, format 6, and no data-dependent resolution refinement. These
rows report coordinate maximum absolute error/RMSE and intensity maximum absolute
error. They are not equivalent to lossless compression; do not calculate a
lossless speedup from them. Every decoded scalar must satisfy half-resolution
absolute error plus two input-float ULPs. Nonfinite raw-bit fixtures are exercised
only in the lossless modes.

`encoded_bytes` counts the entire independently decodable stream: Cloudini's
schema/YAML header and block framing, or ApexCloud's metadata and CRC32. No external
schema/header is omitted. `raw_bytes` is the logical 12-byte XYZ or 16-byte XYZI
payload with no padding. A raw/encoded ratio below one indicates expansion.

## Data, timing and validation

- Sizes: 1K, 10K, 100K and 1M points when the full scheduled run completes.
- XYZ and optional scalar intensity are float32. Uniform inputs draw each field
  from `[-50,50]` with `std::mt19937(42)`, reset for each case. Adding intensity
  interleaves additional random draws, so compare codecs within the same schema.
- Structured inputs repeat each grid record 16 times. The grid uses 0.03125 steps,
  256 columns and 64 rows; intensity is `(point_index / 16) % 256`.
- Cloudini receives packed row records; ApexCloud receives its native compact XYZ
  matrix and separate intensity row. Both contain identical logical float32 values.
  Construction and conversion between layouts are outside timed intervals.
- Every call creates a fresh encoder/output or decoder/output. Cloudini's
  `use_threads=false` selects one calling thread. Its internal thread-local ZSTD
  contexts can persist; this is not a cold-process benchmark or reused-encoder
  streaming benchmark. ApexCloud's current API has no persistent encoder.
- One complete untimed roundtrip warms and validates each configuration. Five
  subsequent encode/decode rounds yield median, minimum and maximum nanoseconds.
  Encode and decode alternate within a configuration; configurations run in a fixed
  order. Allocation and public-call setup are timed; validation, adapter unpacking,
  input generation and output destruction are outside the timestamps.
- Every lossless output is checked bit-for-bit, not by checksum alone. A tiny
  fixture additionally covers signed zero, subnormal values, infinity and distinct
  NaN payloads. Quantized outputs are checked over every scalar and reported with
  measured error. Output size/schema and deterministic encoded bytes are checked.

The CSV reports decimal MB/s of **raw** payload, not compressed transfer bandwidth.
No allocation count, peak RSS, hardware-counter or energy measurement is included.
No affinity or frequency control is applied on this shared host; min/max ranges are
not confidence intervals. Synthetic scans do not establish performance on real
LiDAR datasets. These results may favor either implementation and are retained
without a universal speedup claim.

## Measured results

Full measured [CSV](benchmarks/cloudini.csv) includes median/minimum/maximum nanoseconds, complete stream sizes and all error metrics. The tables below show medians in milliseconds; raw bytes and errors are taken from validated outputs. Shared-host variation limits these measurements to this run.

### Lossless roundtrips

Both codecs reconstructed every tested object bit. Different encoded formats and CRC/integrity behavior remain part of their contracts. No generalized speedup claim is made.

| Points | Distribution | Schema | Apex bytes | Cloudini bytes | Apex encode ms | Cloudini encode ms | Apex decode ms | Cloudini decode ms |
| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1,000 | structured_repeated | xyz | 3,157 | 550 | 0.029256 | 0.01646 | 0.026829 | 0.015188 |
| 10,000 | structured_repeated | xyz | 31,355 | 840 | 0.300044 | 0.099653 | 0.286356 | 0.080585 |
| 100,000 | structured_repeated | xyz | 313,343 | 2,284 | 2.8968 | 0.993434 | 2.78405 | 0.820443 |
| 1,000,000 | structured_repeated | xyz | 3,133,176 | 18,226 | 28.9602 | 9.59034 | 26.4556 | 7.61021 |
| 1,000 | structured_repeated | xyzi | 4,313 | 651 | 0.041411 | 0.022067 | 0.037274 | 0.019655 |
| 10,000 | structured_repeated | xyzi | 42,701 | 1,263 | 0.405731 | 0.172149 | 0.389764 | 0.197936 |
| 100,000 | structured_repeated | xyzi | 426,620 | 3,557 | 4.17407 | 1.25726 | 4.0722 | 0.98316 |
| 1,000,000 | structured_repeated | xyzi | 4,265,767 | 28,702 | 37.3605 | 12.1306 | 35.0327 | 9.1969 |
| 1,000 | uniform | xyz | 13,494 | 11,538 | 0.127006 | 0.045289 | 0.122113 | 0.032627 |
| 10,000 | uniform | xyz | 135,002 | 112,190 | 1.24605 | 0.189182 | 1.38718 | 0.14834 |
| 100,000 | uniform | xyz | 1,348,458 | 1,119,513 | 12.7343 | 2.06146 | 12.6719 | 1.54232 |
| 1,000,000 | uniform | xyz | 13,484,042 | 11,191,169 | 151.696 | 25.6407 | 137.312 | 17.4751 |
| 1,000 | uniform | xyzi | 17,990 | 15,347 | 0.17106 | 0.035978 | 0.164896 | 0.027832 |
| 10,000 | uniform | xyzi | 179,900 | 149,602 | 1.51971 | 0.25741 | 1.51202 | 0.195911 |
| 100,000 | uniform | xyzi | 1,797,816 | 1,492,459 | 16.9562 | 2.76748 | 15.8759 | 2.20329 |
| 1,000,000 | uniform | xyzi | 17,979,187 | 14,920,269 | 163.857 | 29.1919 | 152.492 | 20.3369 |

For the recorded 1M-point uniform XYZI case, ApexCloud lossless encoding took
163.857 ms and produced 17,979,187 bytes from a 16,000,000-byte raw payload;
Cloudini lossless encoding took 29.1919 ms and produced 14,920,269 bytes.
Decoding medians were 152.492 ms and 20.3369 ms respectively. On the repeated
structured XYZI case, stream sizes were 4,265,767 bytes and 28,702 bytes.
These measurements identify substantial work remaining in ApexCloud's initial
codec; no performance lead over Cloudini is claimed.

### Quantized Cloudini, separate contract

These rows permit quantization error and are not a lossless speed comparison. Resolution is 0.001 for every float32 field.

| Points | Distribution | Schema | Encoded bytes | Encode ms | Decode ms | Max XYZ error | XYZ RMSE | Max intensity error |
| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1,000 | structured_repeated | xyz | 392 | 0.057807 | 0.011459 | 0.000499997 | 0.000176064 | 0 |
| 10,000 | structured_repeated | xyz | 634 | 0.286769 | 0.055912 | 0.000499997 | 0.000234073 | 0 |
| 100,000 | structured_repeated | xyz | 1,465 | 1.39577 | 0.48267 | 0.000499997 | 0.000248901 | 0 |
| 1,000,000 | structured_repeated | xyz | 11,243 | 11.248 | 4.23276 | 0.000499997 | 0.000306963 | 0 |
| 1,000 | structured_repeated | xyzi | 485 | 0.060597 | 0.014345 | 0.000499997 | 0.000176064 | 3.8147e-06 |
| 10,000 | structured_repeated | xyzi | 744 | 0.334424 | 0.085071 | 0.000499997 | 0.000234073 | 1.52588e-05 |
| 100,000 | structured_repeated | xyzi | 1,663 | 1.5883 | 0.683091 | 0.000499997 | 0.000248901 | 1.52588e-05 |
| 1,000,000 | structured_repeated | xyzi | 13,301 | 12.6034 | 7.22891 | 0.000499997 | 0.000306963 | 1.52588e-05 |
| 1,000 | uniform | xyz | 8,054 | 0.180206 | 0.027757 | 0.000499725 | 0.000289208 | 0 |
| 10,000 | uniform | xyz | 75,549 | 0.858711 | 0.143996 | 0.00050354 | 0.00028894 | 0 |
| 100,000 | uniform | xyz | 751,911 | 2.95837 | 1.30007 | 0.00050354 | 0.000288644 | 0 |
| 1,000,000 | uniform | xyz | 7,515,989 | 25.9265 | 13.4625 | 0.00050354 | 0.000288695 | 0 |
| 1,000 | uniform | xyzi | 10,708 | 0.16189 | 0.030576 | 0.000499725 | 0.000288899 | 0.000498533 |
| 10,000 | uniform | xyzi | 100,670 | 0.852906 | 0.209099 | 0.00050354 | 0.000288525 | 0.000499725 |
| 100,000 | uniform | xyzi | 1,002,636 | 3.66344 | 1.74351 | 0.00050354 | 0.000288866 | 0.00050354 |
| 1,000,000 | uniform | xyzi | 10,021,228 | 32.7571 | 17.3769 | 0.00050354 | 0.000288704 | 0.00050354 |
