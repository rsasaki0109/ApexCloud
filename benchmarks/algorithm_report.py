#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Report measured algorithm CSV, with no third-party Python dependencies.

python3 benchmarks/algorithm_report.py docs/benchmarks/algorithms.csv \
  --metadata docs/benchmarks/environment.json --output docs/benchmark_results.md

Rows are retained individually: repeated invocations are not pooled into an
invented sample distribution. PCL ratios require matching source/workload fields
and an explicit equivalence_verified=true flag from the measuring executable.
"""
import argparse
import csv
import json
import math
import os
from collections import defaultdict
from pathlib import Path


def cell(value):
    return str(value).replace("|", "\\|").replace("\n", " ").replace("\r", " ")


def verified(value):
    return str(value).strip().lower() in {"1", "true", "yes"}


def load_rows(path):
    required = {"algorithm", "distribution", "n", "threads", "median_ns", "min_ns", "max_ns", "checksum", "points_per_second"}
    rows = []
    with path.open(encoding="utf-8", newline="") as source:
        reader = csv.DictReader(source)
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError("CSV is missing required algorithm benchmark columns")
        for line, raw in enumerate(reader, 2):
            row = dict(raw)
            if not raw.get("algorithm") or not raw.get("distribution"):
                raise ValueError(f"line {line}: missing algorithm/distribution")
            for field in ("n", "threads"):
                row[field] = int(raw[field])
                if row[field] <= 0:
                    raise ValueError(f"line {line}: {field} must be positive")
            row["input_n"] = int(raw["input_n"]) if raw.get("input_n") else None
            if row["input_n"] is not None and row["input_n"] <= 0:
                raise ValueError(f"line {line}: input_n must be positive")
            for field in ("median_ns", "min_ns", "max_ns", "checksum", "points_per_second"):
                row[field] = float(raw[field])
                if not math.isfinite(row[field]):
                    raise ValueError(f"line {line}: nonfinite {field}")
            if not 0 < row["min_ns"] <= row["median_ns"] <= row["max_ns"]:
                raise ValueError(f"line {line}: invalid timing interval")
            expected_rate = row["n"] * 1e9 / row["median_ns"]
            if not math.isclose(row["points_per_second"], expected_rate, rel_tol=1e-5):
                raise ValueError(f"line {line}: throughput does not match n / median")
            row["equivalence_verified"] = verified(raw.get("equivalence_verified", ""))
            row["line"] = line
            rows.append(row)
    if not rows:
        raise ValueError("CSV contains no measurements")
    return rows


def comparison_pairs(rows):
    """Pair same-order occurrences only when full input/workload keys match.

    A checksum match alone cannot prove voxel equivalence, especially when
    libraries use different voxel ordering. The executable must check results.
    """
    groups = defaultdict(lambda: {"apex": [], "pcl": []})
    for row in rows:
        pcl = row["algorithm"].startswith("pcl_")
        algorithm = row["algorithm"][4:] if pcl else row["algorithm"]
        if algorithm not in {"pass_through", "voxel_downsample"}:
            continue
        # Source size is mandatory for a comparison. input_id/run_id, when
        # emitted, prevent mixing two files or independent invocation contexts.
        if row["input_n"] is None or not row.get("run_id") or not row["equivalence_verified"]:
            continue
        key = (algorithm, row["distribution"], row["input_n"], row["n"], row["threads"], row.get("input_id", ""), row.get("run_id", ""))
        groups[key]["pcl" if pcl else "apex"].append(row)
    result = []
    for key, group in groups.items():
        if len(group["apex"]) != len(group["pcl"]):
            continue  # Missing rows are not a basis for choosing a favorable pair.
        for apex, pcl in zip(group["apex"], group["pcl"]):
            result.append((key, apex, pcl))
    return result


def markdown(rows, metadata, csv_path, metadata_path, output):
    relative = lambda p: Path(os.path.relpath(p, output.parent)).as_posix()
    lines = ["# Algorithm measurements", "", "These measurements apply to the recorded input, executable, compiler, and machine. They do not establish a general speed advantage.", "", f"Measured data: [{csv_path.name}]({relative(csv_path)}). Run metadata: [{metadata_path.name}]({relative(metadata_path)}).", "", "## Run conditions", ""]
    keys = ("timestamp_utc", "platform", "machine", "cpu", "logical_cpus", "compiler", "commit", "warmups", "repeats", "cache_policy", "numerics", "command")
    for key in keys:
        if key not in metadata:
            continue
        value = metadata[key]
        if isinstance(value, (dict, list)):
            value = json.dumps(value, ensure_ascii=False, sort_keys=True)
        if key == "compiler":
            value = str(value).splitlines()[0] if str(value).splitlines() else "not recorded"
        lines.append(f"- **{cell(key)}**: {cell(value)}")
    cache = metadata.get("cmake_cache", "")
    flags = [line for line in str(cache).splitlines() if line.startswith(("CMAKE_BUILD_TYPE:", "CMAKE_CXX_COMPILER:", "CMAKE_CXX_FLAGS:", "CMAKE_CXX_FLAGS_RELEASE:", "APEXCLOUD_BENCHMARK_PCL:"))]
    if flags:
        lines.extend(["", "Recorded build configuration:", "", "```text", *flags, "```"])
    else:
        lines.extend(["", "Compiler flags were not extracted from a CMake cache; consult the complete run metadata before reproducing or comparing timings."])
    lines.extend(["", "## Measurements", "", "Each CSV row retains its own median and observed minimum/maximum. Repeated invocations remain separate rows; the report does not calculate a median from medians. The range is descriptive, not a confidence interval. Timing and throughput are taken from the measured CSV; no missing result is estimated.", "", "`Items` is the workload count used for throughput. For `knn10_queries` it counts queries, while `Source points` counts indexed points. Missing source counts are shown as `unknown` for query rows. Serial algorithms retain their actual thread count even when the runner was invoked with another query thread count.", "", "| Algorithm | Distribution | Source points | Items | Threads | Median ms | Min–max ms | Items/s |", "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |"])
    for row in rows:
        source = row["input_n"]
        if source is None and "queries" not in row["algorithm"]:
            source = row["n"]
        source_text = f"{source:,}" if source is not None else "unknown"
        lines.append(f'| {cell(row["algorithm"])} | {cell(row["distribution"])} | {source_text} | {row["n"]:,} | {row["threads"]} | {row["median_ns"] / 1e6:.6g} | {row["min_ns"] / 1e6:.6g}–{row["max_ns"] / 1e6:.6g} | {row["points_per_second"]:.6g} |')
    pairs = comparison_pairs(rows)
    lines.extend(["", "## Paired PCL comparisons", "", "Ratios are emitted only for rows with the same algorithm, distribution, source size, workload size, thread count, and recorded input/run identifiers, with a nonempty matching `run_id` and `equivalence_verified=true` on both rows. The measuring executable must compare the full outputs using appropriate tolerances and ordering rules. A matching checksum alone is insufficient. The ratio is PCL median divided by ApexCloud median; a value above 1 means the recorded ApexCloud interval was shorter.", ""])
    if pairs:
        lines.extend(["| Algorithm | Distribution | Source points | Threads | ApexCloud ms | PCL ms | PCL / ApexCloud |", "| :--- | :--- | ---: | ---: | ---: | ---: | ---: |"])
        for key, apex, pcl in pairs:
            lines.append(f'| {cell(key[0])} | {cell(key[1])} | {key[2]:,} | {key[4]} | {apex["median_ns"] / 1e6:.6g} | {pcl["median_ns"] / 1e6:.6g} | {pcl["median_ns"] / apex["median_ns"]:.3g} |')
    else:
        lines.append("No fully identified, explicitly verified PCL pairs are present. No comparative speedup is claimed.")
    logs=[(entry.get("run_id", "unknown"),entry.get("validation_log", "").strip()) for entry in metadata.get("invocations", []) if entry.get("validation_log", "").strip()]
    if logs:
        lines.extend(["", "## Numerical comparison logs", "", "Output discrepancies remain visible; non-equivalent rows have no comparative speed ratio.", "", "| Run | Validation result |", "| :--- | :--- |"])
        lines.extend(f"| {cell(run)} | {cell(log)} |" for run,log in logs)
    lines.extend(["", "## Correctness and measurement scope", "", "The harness consumes result checksums and rejects nonfinite or inconsistent repeated results. This checks repeatability, not complete algorithm correctness. KD query timing follows a separate brute-force oracle for sampled queries; index construction is timed separately. Unit tests supply analytical and independent references. PCL comparison eligibility depends on the executable's full-output checks, not on this renderer reconstructing the inputs.", "", "Point generation and file loading occur outside the algorithm intervals. Unless metadata says otherwise, intervals include the public API call, its allocations, and checksum work inside the callable. Query intervals exclude the already-built index. Normal estimation uses its recorded smaller repeat count and may be omitted above the harness size cap. Actual requested thread counts do not imply all algorithms scale across threads.", "", "Allocation count, allocated bytes, peak RSS, memory traffic, CPU utilization, build time, and strong/weak scaling efficiency are not measured CSV fields. `peak_rss_scope` and `allocations` entries in metadata describe this limitation; they are not measurements. Use dedicated allocation/RSS tools and controlled repeated runs before drawing memory or scalability conclusions. Warm-cache synthetic distributions do not replace validation on caller-supplied LiDAR data.", ""])
    return "\n".join(lines)


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--metadata", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=root / "docs" / "benchmark_results.md")
    args = parser.parse_args()
    rows = load_rows(args.csv)
    metadata = json.loads(args.metadata.read_text(encoding="utf-8"))
    if not isinstance(metadata, dict):
        parser.error("metadata must contain a JSON object")
    report = markdown(rows, metadata, args.csv.resolve(), args.metadata.resolve(), args.output.resolve())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(report, encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
