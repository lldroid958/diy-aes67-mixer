"""Repository verification entry point."""
import sys
import subprocess
import time
import json
import argparse
from verification_lib import preflight, results, simulator
from pathlib import Path
import ci_plan

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["validate", "list", "preflight", "check", "report"])
    parser.add_argument("target", nargs="?")
    parser.add_argument("--changed", action="store_true")
    parser.add_argument("--base", default="main")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--level", choices=["quick", "standard", "full"], default="standard")
    args = parser.parse_args()
    base = ROOT / "build/verification"
    if args.command == "report":
        print((base / "run.json").read_text())
        return
    if args.command == "check":
        base.mkdir(parents=True, exist_ok=True)
        results.save(base / "run.json", dict(status="INCOMPLETE", command=sys.argv))
    simulator.shards(ROOT)
    plan = ci_plan.build_plan(ROOT)
    if args.command in ("preflight", "check"):
        index = {t.suite + ":" + t.target: t for suite in ("rtl", "formal")
                 for t in plan[suite + "_targets"]}
        if args.level == "full" and (args.changed or args.target):
            parser.error("full requires all targets")
        if args.target and args.changed:
            parser.error("choose target or --changed")
        if not 0 <= args.seed < 2**32:
            parser.error("seed out of range")
        rows = json.loads((ROOT / ci_plan.REGISTRY).read_text())["targets"]
        selected = [e for e in rows if not args.target or args.target == e["id"]]
        if args.target == "rtl:crossbar":
            selected = [e for e in rows if e["id"].startswith("rtl:crossbar_")]
        if not selected:
            parser.error("unknown target")
        if args.changed:
            changes = ci_plan.detect_changed_files(ROOT, args.base)
            if changes is not None:
                for cmd in (["diff", "--name-only", "HEAD"], ["ls-files", "--others", "--exclude-standard"]):
                    changes.extend(subprocess.check_output(["git", *cmd], cwd=ROOT, text=True).splitlines())
                selected = [e for e in rows if set(changes).intersection(index[e["id"]].deps)]
        if args.command == "check":
            run_id = str(time.time_ns())
            out = base / run_id
            out.mkdir(parents=True)
            summary = dict(run=run_id, level=args.level, selected=len(selected), results=[],
                           command=sys.argv, status="INCOMPLETE",
                           revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                           excluded=[e["id"] for e in rows if e not in selected],
                           selection="affected" if args.changed else args.target or "all")
            if args.level == "quick":
                subprocess.run([sys.executable, "-m", "unittest", "tools.test_ci_plan",
                                "tools.test_verify"], cwd=ROOT, check=True)
            else:
                blocked = simulator.missing_verilator_bridge(ROOT, selected)
                if blocked:
                    reason = "Installed cocotb lacks the Verilator VPI library"
                    summary.update(status="ERROR", reason=reason)
                    for entry in selected:
                        unavailable = entry["id"] in blocked
                        summary["results"].append(dict(
                            target=entry["id"], status="ERROR" if unavailable else "SKIPPED",
                            reason=reason if unavailable else "Environment preflight failed before execution"))
                    results.save(out / "run.json", summary)
                    results.save(base / "run.json", summary)
                    sys.exit(f"{reason}. Affected targets: {', '.join(blocked)}. See {out}")
            failed = False
            for entry in selected:
                target = entry["id"]
                record = results.run(ROOT, entry, index[target], out / target.replace(":", "_"),
                                     args.level, args.seed)
                summary["results"].append(record)
                if record["status"] not in ("PASS", "SKIPPED"):
                    print("Evidence", out / target.replace(":", "_"))
                    for task in record["tasks"]:
                        print(task["task"], task["status"], task.get("limit") or "")
                print(args.level, target, record["status"], record.get("error", record.get("reason", "")), flush=True)
                failed |= record.get("performance") == "FAIL" or record["status"] != ("SKIPPED" if args.level == "quick" else "PASS")
                results.save(out / "run.json", summary)
            if not selected:
                summary["reason"] = "no affected targets"
                print(summary["reason"])
            summary["status"] = ("UNSUCCESSFUL" if failed else "SKIPPED" if not selected else
                                 "QUICK_ONLY" if args.level == "quick" else "PASS")
            results.save(out / "run.json", summary)
            results.save(base / "run.json", summary)
            sys.exit(int(failed))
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
