"""Compare successful runs with the first measured cohort."""
import json
from statistics import median


def compare(samples, value, policy):
    n = policy["samples"]
    if len(samples) < n:
        return "PENDING"
    baseline = median(samples[:n])
    if len(samples) > n and min(samples[-1], value) >= baseline * policy["fail_ratio"]:
        return "FAIL"
    return "WARN" if value >= baseline * policy["warn_ratio"] else "OK"


def record(root, result, task, policy):
    path = root / "build/verification/history.jsonl"
    key = [result["target"], task["task"], result["configuration_hash"],
           result["versions"], result["seed"]]
    samples = []
    if path.exists():
        for line in path.read_text().splitlines():
            row = json.loads(line)
            if row["key"] == key:
                samples.append(row)
    fields = ("runtime_seconds", "peak_memory_mb")
    for field in fields:
        if task[field] is not None:
            task[field + "_regression"] = compare(
                [s[field] for s in samples if s[field] is not None], task[field], policy)
    with path.open("a") as stream:
        stream.write(json.dumps(dict(key=key, **{f:task[f] for f in fields})) + "\n")
