#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Render layout CSV to Markdown and SVG using only Python's standard library.

Usage: python3 benchmarks/report.py results.csv --metadata metadata.json
       [--output docs/layout_results.md] [--chart docs/layout_results.svg]
Metadata is a JSON object, e.g. {"cpu": "...", "compiler": "...", "flags":
"-O3 -DNDEBUG -std=c++20", "command": "...", "repeats": 7, "warmup": 2}.
The caller supplies actual machine/run metadata; this script does not infer it.
"""
import argparse
import csv
import html
import json
import math
from pathlib import Path

LAYOUTS = ("AoS", "SoA", "AoSoA16")
KERNELS = ("centroid", "transform")
COLORS = {"AoS": "#2563eb", "SoA": "#d97706", "AoSoA16": "#16a34a"}


def load_rows(path):
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        required = {"n", "layout", "kernel", "median_ns", "min_ns", "max_ns", "checksum", "max_error", "bytes"}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError("CSV is missing required benchmark columns")
        rows = []
        seen = set()
        for raw in reader:
            row = {key: raw[key] for key in ("layout", "kernel")}
            for key in ("n", "bytes"):
                row[key] = int(raw[key])
            for key in ("median_ns", "min_ns", "max_ns", "checksum", "max_error"):
                row[key] = float(raw[key])
                if not math.isfinite(row[key]):
                    raise ValueError(f"non-finite {key}")
            if row["n"] <= 0 or row["bytes"] <= 0 or row["min_ns"] <= 0:
                raise ValueError("size, bytes, and timing must be positive")
            if not row["min_ns"] <= row["median_ns"] <= row["max_ns"]:
                raise ValueError("timing range does not contain median")
            if row["max_error"] < 0 or row["layout"] not in LAYOUTS or row["kernel"] not in KERNELS:
                raise ValueError("invalid layout, kernel, or error")
            key = (row["n"], row["layout"], row["kernel"])
            if key in seen:
                raise ValueError(f"duplicate measurement {key}")
            seen.add(key)
            rows.append(row)
    if not rows:
        raise ValueError("CSV has no measurements")
    sizes = sorted({row["n"] for row in rows})
    expected = {(n, layout, kernel) for n in sizes for layout in LAYOUTS for kernel in KERNELS}
    if seen != expected:
        raise ValueError("each point count requires all three layouts and both kernels")
    # The C++ executable also validates each coordinate against generated input.
    # Cross-layout agreement catches accidental CSV mixing or corrupt output.
    for n in sizes:
        for kernel in KERNELS:
            group = [r for r in rows if r["n"] == n and r["kernel"] == kernel]
            reference = group[0]["checksum"]
            if any(not math.isclose(r["checksum"], reference, rel_tol=1e-6, abs_tol=1e-6) for r in group):
                raise ValueError(f"cross-layout checksum mismatch at n={n}, kernel={kernel}")
            tolerance = 1e-10 if kernel == "centroid" else 0.001
            if any(r["max_error"] > tolerance for r in group):
                raise ValueError(f"numerical error exceeds benchmark tolerance at n={n}, kernel={kernel}")
    return sorted(rows, key=lambda r: (r["kernel"], r["n"], LAYOUTS.index(r["layout"])))


def chart(rows):
    width, height = 1000, 710
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" role="img" aria-labelledby="title desc">',
             '<title id="title">Measured XYZ storage kernel timings</title>',
             '<desc id="desc">Median runtime in milliseconds, logarithmic axes. Lower is faster. Lines connect tested point counts.</desc>',
             '<rect width="100%" height="100%" fill="white"/>',
             '<g font-family="sans-serif" fill="#172033">',
             '<text x="60" y="30" font-size="20">XYZ storage kernel timings</text>',
             '<text x="60" y="52" font-size="13">Median milliseconds; logarithmic axes; lower is faster</text>']
    for j, layout in enumerate(LAYOUTS):
        x = 620 + j * 110
        parts.extend([f'<line x1="{x}" y1="30" x2="{x + 20}" y2="30" stroke="{COLORS[layout]}" stroke-width="3"/>',
                      f'<text x="{x + 25}" y="34" font-size="12">{layout}</text>'])
    for panel, kernel in enumerate(KERNELS):
        group = [r for r in rows if r["kernel"] == kernel]
        left, top, plot_width, plot_height = 100, 110 + panel * 300, 820, 205
        sizes = sorted({r["n"] for r in group})
        lx = [math.log10(n) for n in sizes]
        xmin, xmax = min(lx), max(lx)
        if xmin == xmax:
            xmin -= 0.5
            xmax += 0.5
        ly = [math.log10(r["median_ns"] / 1e6) for r in group]
        ymin, ymax = math.floor(min(ly)), math.ceil(max(ly))
        if ymin == ymax:
            ymax += 1
        xcoord = lambda n: left + (math.log10(n) - xmin) / (xmax - xmin) * plot_width
        ycoord = lambda ns: top + plot_height - (math.log10(ns / 1e6) - ymin) / (ymax - ymin) * plot_height
        parts.append(f'<text x="{left}" y="{top - 17}" font-size="16">{kernel}</text>')
        for tick in range(ymin, ymax + 1):
            y = ycoord(10 ** tick * 1e6)
            parts.append(f'<line x1="{left}" y1="{y:.2f}" x2="{left + plot_width}" y2="{y:.2f}" stroke="#e2e8f0"/>')
            parts.append(f'<text x="{left - 10}" y="{y + 4:.2f}" text-anchor="end" font-size="12">{10 ** tick:g} ms</text>')
        for n in sizes:
            x = xcoord(n)
            parts.append(f'<text x="{x:.2f}" y="{top + plot_height + 20}" text-anchor="middle" font-size="12">{n:,}</text>')
        for layout in LAYOUTS:
            series = sorted((r for r in group if r["layout"] == layout), key=lambda r: r["n"])
            coords = " ".join(f'{xcoord(r["n"]):.2f},{ycoord(r["median_ns"]):.2f}' for r in series)
            parts.append(f'<polyline points="{coords}" fill="none" stroke="{COLORS[layout]}" stroke-width="2"/>')
            for r in series:
                parts.append(f'<circle cx="{xcoord(r["n"]):.2f}" cy="{ycoord(r["median_ns"]):.2f}" r="4" fill="{COLORS[layout]}"><title>{html.escape(layout)}: {r["n"]:,} points, {r["median_ns"] / 1e6:.6g} ms</title></circle>')
        parts.append(f'<text x="{left + plot_width / 2}" y="{top + plot_height + 43}" text-anchor="middle" font-size="12">Point count</text>')
    parts.extend(['</g>', '</svg>'])
    return "\n".join(parts) + "\n"


def markdown(rows, metadata, csv_path, svg_link):
    lines = ["# XYZ storage measurements", "", "These results describe this executable, compiler, machine, and run. They do not establish a universal storage-layout winner.", "", "## Run metadata", ""]
    if metadata:
        for key, value in metadata.items():
            if key in {"cpuinfo", "cmake_cache"}:
                continue
            if isinstance(value, (dict, list)):
                value = json.dumps(value, ensure_ascii=False)
            lines.append(f"- **{str(key).replace('*', '')}**: {str(value).replace(chr(10), ' ')}")
    else:
        lines.append("Machine/compiler/run metadata was not supplied; do not use these measurements for cross-machine comparisons.")
    lines.extend(["", f"Input CSV: `{csv_path.name}`.", "", "## Method", "", "Packed AoS stores three adjacent float coordinates. SoA uses three separate float arrays. AoSoA16 uses 64-byte-aligned blocks with 16 floats per coordinate; its final block can contain unused padding. Identical deterministic points feed every layout. Centroid accumulates in double. The affine kernel reads the source and writes a distinct preallocated destination.", "", "Allocation, point generation, checksums, and correctness checks are outside the timed intervals. Warmup runs precede repeated measurements. Each result reports the median and observed minimum/maximum; the range is not a confidence interval. Full-output checksum consumption follows each interval. Every transformed coordinate is checked against the same affine formula, and centroid is checked against a double reference.", "", "Centroid bytes count source storage; transform bytes count source plus destination storage, including block padding. These are allocated payload bytes, not measured memory traffic. The centroid and affine kernels touch all coordinates; subsets of fields, neighborhood search, insertion, and concurrent workloads can favor different layouts. This harness uses direct float-array kernels rather than Eigen expressions; library API performance also needs separate measurement.", "", f"![Median kernel timings]({svg_link})", "", "## Measurements", "", "| Points | Kernel | Layout | Median ms | Min–max ms | Payload bytes | Checksum | Max abs. error |", "| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: |"])
    for row in rows:
        lines.append(f'| {row["n"]:,} | {row["kernel"]} | {row["layout"]} | {row["median_ns"] / 1e6:.6g} | {row["min_ns"] / 1e6:.6g}–{row["max_ns"] / 1e6:.6g} | {row["bytes"]:,} | {row["checksum"]:.9g} | {row["max_error"]:.3g} |')
    lines.extend(["", "## Scope of the design decision", "", "The current core uses packed XYZ columns to provide compact ownership and direct Eigen access. This benchmark supplies evidence about two access patterns; it does not require changing that contract. Borrowed strided views allow external AoS or SoA memory. An internal layout change should also account for neighborhood kernels, adapter copies, allocation behavior, and real application workloads.", ""])
    return "\n".join(lines)


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--metadata", type=Path, help="JSON object with actual machine/compiler/run metadata")
    parser.add_argument("--output", type=Path, default=root / "docs" / "layout_results.md")
    parser.add_argument("--chart", type=Path, default=root / "docs" / "layout_results.svg")
    args = parser.parse_args()
    rows = load_rows(args.csv)
    metadata = json.loads(args.metadata.read_text(encoding="utf-8")) if args.metadata else {}
    if not isinstance(metadata, dict):
        parser.error("metadata must be a JSON object")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.chart.parent.mkdir(parents=True, exist_ok=True)
    import os
    svg_link = Path(os.path.relpath(args.chart, args.output.parent)).as_posix()
    args.chart.write_text(chart(rows), encoding="utf-8")
    args.output.write_text(markdown(rows, metadata, args.csv, svg_link), encoding="utf-8")
    print(args.output)
    print(args.chart)


if __name__ == "__main__":
    main()
