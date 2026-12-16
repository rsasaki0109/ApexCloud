#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Write build-info.json for the browser demo: commit, Emscripten version and
the WebAssembly test-suite result from a CTest JUnit file.

usage: build_info.py <ctest-junit.xml> <commit> <emscripten-version> <out.json>
"""
import json
import sys
import xml.etree.ElementTree as ET


def main() -> int:
    if len(sys.argv) != 5:
        print(__doc__, file=sys.stderr)
        return 2
    junit, commit, emscripten, out = sys.argv[1:]
    cases = ET.parse(junit).getroot().iter("testcase")
    names, failed = [], []
    for case in cases:
        name = case.get("name", "?")
        names.append(name)
        status = case.get("status", "")
        if case.find("failure") is not None or case.find("error") is not None or status not in ("", "run"):
            failed.append(name)
    if not names:
        print("no test cases in " + junit, file=sys.stderr)
        return 1
    info = {
        "commit": commit,
        "emscripten": emscripten,
        "tests": {"total": len(names), "passed": len(names) - len(failed),
                  "failed": len(failed), "failed_names": failed},
    }
    with open(out, "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)
    print(json.dumps(info["tests"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
