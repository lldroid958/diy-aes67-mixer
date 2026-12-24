"""Repository verification entry point."""
import argparse
from pathlib import Path
import ci_plan

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["validate", "list"])
    args = parser.parse_args()
    plan = ci_plan.build_plan(ROOT)
    for suite in ("rtl", "formal"):
        targets = plan[suite + "_targets"]
        if args.command == "list":
            for t in targets:
                print(f"{suite}:{t.target}")
        else:
            print(f"{suite}: {len(targets)} registered")


if __name__ == "__main__":
    main()
