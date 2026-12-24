"""Repository verification entry point."""
import json
import argparse
from verification_lib import preflight
from pathlib import Path
import ci_plan

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["validate", "list", "preflight"])
    parser.add_argument("target", nargs="?")
    args = parser.parse_args()
    plan = ci_plan.build_plan(ROOT)
    if args.command == "preflight":
        rows = json.loads((ROOT / ci_plan.REGISTRY).read_text())["targets"]
        selected = [e for e in rows if not args.target or args.target == e["id"]]
        if not selected:
            parser.error("unknown target")
        for entry in selected:
            preflight.check(ROOT, entry, ROOT / "build/verify" / entry["id"].replace(":", "_"))
            print("preflight PASS", entry["id"])
        return
    for suite in ("rtl", "formal"):
        targets = plan[suite + "_targets"]
        if args.command == "list":
            for t in targets:
                print(f"{suite}:{t.target}")
        else:
            print(f"{suite}: {len(targets)} registered")


if __name__ == "__main__":
    main()
