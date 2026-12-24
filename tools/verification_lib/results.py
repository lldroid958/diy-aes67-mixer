import json
import os
import shutil
import subprocess
import time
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
            start = time.monotonic()
            with log.open("w") as stream:
                proc = subprocess.run(cmd, cwd=root, stdout=stream, stderr=subprocess.STDOUT,
                                      env=dict(os.environ, RANDOM_SEED=str(seed),
                                               COCOTB_RANDOM_SEED=str(seed), PYTHONHASHSEED=str(seed)))
            task["runtime_seconds"] = time.monotonic() - start
            task["returncode"] = proc.returncode
            if is_formal:
                task["status"] = formal.status(work, proc.returncode)
            else:
                task["tests"] = simulator.collect(root, (root / config).read_text(), out)
                task["status"] = "PASS" if not proc.returncode else (
                    "FAIL" if any(t["failed"] for t in task["tests"]) else "ERROR")
            save(out / "result.json", result)
        result["status"] = next((t["status"] for t in result["tasks"] if t["status"] != "PASS"), "PASS")
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        result["error"] = str(exc)
    finally:
        save(out / "result.json", result)
    return result
