import json
import os
import shutil
import subprocess
import re
from verify_config import versions
from . import metrics, regression
from . import formal, preflight, simulator


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf8")
    tmp.replace(path)


def run(root, entry, plan, out, level, seed):
    out.mkdir(parents=True)
    config = entry["config"]
    shutil.copy(root / config, out)
    result = dict(target=entry["id"], configuration_hash=plan.hash16,
                  level=level, seed=seed, tasks=[], status="ERROR")
    try:
        result["versions"] = versions()
        policy = json.loads((root / "tools/verification/policies.yaml").read_text())["performance"][entry["type"]]
        preflight.check(root, entry, out / "preflight")
        result["preflight"] = "PASS"
        if level == "quick":
            result.update(status="SKIPPED", reason="quick level stops after preflight and unit tests")
            return result
        for name, options in entry.get("tasks", {"simulation": {}}).items():
            task = dict(task=name, options=options, status="ERROR")
            result["tasks"].append(task)
            work = out / name
            is_formal = entry["type"] == "formal"
            cmd = (["sby", "-f", "-d", str(work), config, name] if is_formal
                   else simulator.command(root, entry))
            task["command"] = cmd
            log = out / (name + ".log")
            if not is_formal:
                recipe = (root / config).read_text()
                previous = {p:p.stat().st_mtime_ns for p in simulator.xml_inputs(root, recipe) if p.is_file()}
            with log.open("w") as stream:
                task.update(metrics.execute(cmd, root, stream,
                    dict(os.environ, RANDOM_SEED=str(seed), COCOTB_RANDOM_SEED=str(seed),
                         PYTHONHASHSEED=str(seed)), int(options.get("timeout", entry["job_seconds"])),
                    policy.get("memory_mb")))
            if task["limit"]:
                task["status"] = "TIMEOUT"
            elif is_formal:
                task["status"] = formal.status(work, task["returncode"])
                text = log.read_text(errors="replace")
                steps = re.findall(r"(?:Checking assertions in step|Trying induction in step|Reached cover statement in step) (\d+)", text)
                task["max_step_observed"] = max(map(int, steps), default=None)
                if "Treating undriven bit" in text:
                    task.update(status="ERROR", error="backend introduced undriven bits")
            else:
                task["tests"] = simulator.collect(root, recipe, out, previous)
                if any(t["failed"] for t in task["tests"]):
                    task["status"] = "FAIL"
                elif task["returncode"] or any(t["skipped"] for t in task["tests"]):
                    task["status"] = "ERROR"
                else:
                    task["status"] = "PASS"
            if task["status"] == "PASS":
                regression.record(root, result, task, policy)
                if any(v in ("WARN", "FAIL") for k,v in task.items() if k.endswith("_regression")):
                    print("performance regression", entry["id"], task)
            save(out / "result.json", result)
        result["status"] = next((t["status"] for t in result["tasks"] if t["status"] != "PASS"), "PASS")
        if any(v == "FAIL" for t in result["tasks"] for k,v in t.items() if k.endswith("_regression")):
            result["performance"] = "FAIL"
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError, ImportError) as exc:
        result["error"] = str(exc)
    finally:
        save(out / "result.json", result)
    return result
