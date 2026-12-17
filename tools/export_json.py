#!/usr/bin/env python3
"""Export merged params/*.yaml into build/export/params.json."""
import json
import pathlib
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
PARAMS = ROOT / "params"
OUT = ROOT / "build" / "export" / "params.json"


def main() -> None:
    merged = {}
    for p in sorted(PARAMS.glob("*.yaml")):
        with open(p, "r", encoding="utf-8") as f:
            merged[p.stem] = yaml.safe_load(f)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with open(OUT, "w", encoding="utf-8") as f:
        json.dump(merged, f, indent=2, sort_keys=True)
        f.write("\n")
    print(f"Exported {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
