#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run sequential Bonxai timing and optional independent-process GNU time RSS jobs.

The executable must already be built. No compilation or dependency installation
is performed. Exact build flags are recorded as caller declarations, not inferred
from a binary. Each RSS job uses one implementation, one distribution, one measured
repetition and no warmup, measuring the entire process (including input/setup).
"""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import tempfile
import time

IMPLEMENTATIONS = ("apexcloud_hash", "apexcloud_hierarchical", "bonxai")


def capture(command):
    try:
        return subprocess.check_output(command, text=True, stderr=subprocess.STDOUT).strip()
    except (OSError, subprocess.CalledProcessError) as error:
        return f"unavailable: {error}"


def run_csv(command, output, environment):
    # A failed run must not replace the last successful measurement artifact.
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=output.parent,
                                     suffix=".tmp", delete=False) as handle:
        temporary = Path(handle.name)
        try:
            subprocess.run(command, check=True, stdout=handle, env=environment)
            handle.flush()
            with temporary.open(newline="", encoding="utf-8") as result:
                rows = list(csv.DictReader(result))
            if not rows or any(row.get("error_count") != "0" for row in rows):
                raise RuntimeError("benchmark emitted no rows or failed correctness validation")
            os.replace(temporary, output)
            return len(rows)
        finally:
            temporary.unlink(missing_ok=True)


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--bonxai-source", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=root / "docs" / "benchmarks")
    parser.add_argument("--sizes", default="1000,10000,100000,1000000")
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--warmup", type=int, default=1)
    parser.add_argument("--rss-size", type=int, default=1000000)
    parser.add_argument("--skip-rss", action="store_true")
    parser.add_argument("--compiler", default="c++")
    parser.add_argument("--cxxflags", default="-O3 -DNDEBUG -std=c++20")
    parser.add_argument("--build-command", default="not supplied")
    parser.add_argument("--time-executable", type=Path, default=Path("/usr/bin/time"))
    parser.add_argument("--load-note", default="Shared machine; CPU isolation and frequency locking were not configured by this runner.")
    args = parser.parse_args()
    executable = args.executable.resolve(strict=True)
    bonxai = args.bonxai_source.resolve(strict=True)
    if args.repeats <= 0 or args.warmup < 0 or args.rss_size <= 0:
        parser.error("repeats and rss-size must be positive; warmup must be nonnegative")
    environment = dict(os.environ, LC_ALL="C", LANG="C")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    base_command = [str(executable), "--sizes", args.sizes, "--repeats", str(args.repeats),
                    "--warmup", str(args.warmup), "--distribution", "both", "--implementation", "all"]
    metadata_path = output / "bonxai_environment.json"
    metadata = {
        "status": "running",
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "executable": str(executable),
        "executable_sha256": hashlib.sha256(executable.read_bytes()).hexdigest(),
        "working_directory": str(Path.cwd()),
        "bonxai_repository": "https://github.com/facontidavide/Bonxai",
        "bonxai_commit": capture(["git", "-C", str(bonxai), "rev-parse", "HEAD"]),
        "bonxai_worktree_status": capture(["git", "-C", str(bonxai), "status", "--porcelain"]),
        "bonxai_license": "MPL-2.0", "apexcloud_license": "MIT",
        "declared_compiler": args.compiler,
        "declared_compiler_version": capture([args.compiler, "--version"]),
        "declared_cxxflags": args.cxxflags,
        "declared_build_command": args.build_command,
        "build_metadata_note": "Compiler/flags/build command are caller declarations; the executable hash identifies the actual binary.",
        "platform": platform.platform(), "processor": platform.processor(),
        "lscpu": capture(["lscpu"]),
        "load_before": capture(["uptime"]), "load_note": args.load_note,
        "timing_command": base_command,
        "resolution": 0.25, "bonxai_inner_bits": 2, "bonxai_leaf_bits": 3,
        "dense_occupied_cells_per_leaf": 512, "sparse_occupied_cells_per_leaf": 8,
        "repeats": args.repeats, "warmup": args.warmup,
        "rss_scope": "Full-process peak resident set size: includes executable/runtime, generated inputs, coordinate validation fixtures, read-output buffer, grid/accessor setup, allocations during insert/find/update, and verification. It is not isolated grid memory, live payload bytes, or per-operation heap allocation counts.",
        "rss_runs": [],
    }
    def save_metadata():
        metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    save_metadata()
    started = time.monotonic()
    try:
        print("Running timing measurements sequentially", flush=True)
        metadata["timing_rows"] = run_csv(base_command, output / "bonxai.csv", environment)
        version = capture([str(args.time_executable), "--version"]) if args.time_executable.exists() else "unavailable"
        metadata["time_version"] = version
        if args.skip_rss:
            metadata["rss_status"] = "skipped by request"
        elif "GNU" not in version:
            metadata["rss_status"] = "skipped: GNU /usr/bin/time is unavailable"
        else:
            rss_rows = []
            log_directory = output / "bonxai_rss_logs"
            log_directory.mkdir(exist_ok=True)
            for distribution in ("dense", "sparse"):
                for implementation in IMPLEMENTATIONS:
                    name = f"{distribution}_{implementation}"
                    log_path = log_directory / f"{name}.txt"
                    csv_path = log_directory / f"{name}.csv"
                    command = [str(args.time_executable.resolve()), "-v", "-o", str(log_path), str(executable),
                               "--sizes", str(args.rss_size), "--repeats", "1", "--warmup", "0",
                               "--distribution", distribution, "--implementation", implementation]
                    print(f"Measuring full-process peak RSS: {distribution}, {implementation}", flush=True)
                    row_count = run_csv(command, csv_path, environment)
                    log = log_path.read_text(encoding="utf-8")
                    peak = re.search(r"Maximum resident set size \(kbytes\):\s*(\d+)", log)
                    status = re.search(r"Exit status:\s*(\d+)", log)
                    if not peak or not status or status.group(1) != "0":
                        raise RuntimeError(f"missing successful GNU time RSS result: {log_path}")
                    result = {"n": args.rss_size, "distribution": distribution, "implementation": implementation,
                              "peak_rss_kib": int(peak.group(1)), "exit_status": int(status.group(1)),
                              "scope": "full_process_including_input_setup_validation",
                              "log": str(log_path.relative_to(output)), "timing_rows": row_count}
                    rss_rows.append(result)
                    metadata["rss_runs"].append({"command": command, **result})
                    save_metadata()
            with (output / "bonxai_rss.csv").open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=list(rss_rows[0]))
                writer.writeheader()
                writer.writerows(rss_rows)
            metadata["rss_status"] = "completed six separate-process measurements"
        metadata["status"] = "completed"
    except Exception as error:
        metadata["status"] = "failed"
        metadata["error"] = str(error)
        raise
    finally:
        metadata["finished_utc"] = datetime.now(timezone.utc).isoformat()
        metadata["elapsed_seconds"] = time.monotonic() - started
        metadata["load_after"] = capture(["uptime"])
        save_metadata()
    print(output / "bonxai.csv")
    print(metadata_path)


if __name__ == "__main__":
    main()
