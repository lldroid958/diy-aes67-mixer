#!/usr/bin/env python3
"""Validate a cocotb JUnit XML results file (non-empty, zero failures/errors)."""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(f"Usage: {argv[0]} <results.xml>", file=sys.stderr)
        return 2
    path = argv[1]
    root = ET.parse(path)
    tests = root.findall(".//testcase")
    failures = root.findall(".//failure")
    errors = root.findall(".//error")
    print(f"{path}: {len(tests)} tests, {len(failures)} failures, {len(errors)} errors")
    return 0 if (len(tests) > 0 and len(failures) == 0 and len(errors) == 0) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
