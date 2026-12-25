"""Validate reviewed metadata against independent discovery."""
import json
import re

REGISTRY = "tools/verification/fpga_verification.yaml"
COUNTS = "tools/verification/elaborated.json"


def validate_counts(entries, expected):
    keys = {row["id"] + "/" + task for row in entries if row["type"] == "formal"
            for task in row["tasks"]}
    if not isinstance(expected, dict) or set(expected) != keys:
        raise ValueError("elaborated counts must cover exactly the registered formal tasks")
    for key, counts in expected.items():
        if (not isinstance(counts, dict) or set(counts) != {"assert", "assume", "cover"}
                or any(type(n) is not int or n < 0 for n in counts.values())
                or not counts["cover" if key.endswith("/cover") else "assert"]):
            raise ValueError(f"invalid elaborated property counts for {key}")


def lines(path):
    return [s for line in path.read_text(encoding="utf8").splitlines()
            if (s := line.partition("#")[0].strip())]


def section(source, name, task=None):
    active = False
    group = None
    result = []
    for line in source:
        if line.startswith("["):
            active = line == f"[{name}]"
            group = None
        elif active:
            if line == "--":
                group = None
                continue
            tag, sep, body = line.partition(":")
            if sep and not body.strip():
                group = tag
            elif (tag if sep else group) in (None, task):
                result.append(body.strip() if sep else line)
    return result


def metadata(root, plan):
    formal = plan.suite == "formal"
    config = "fpga/sim/" + (plan.target + ".sby" if formal else "targets/" + plan.target + ".mk")
    if config not in plan.deps or not (root / config).is_file():
        raise ValueError(f"unhashed or missing {config}")
    source = lines(root / config)
    rtl = sorted(d for d in plan.deps if d.startswith("fpga/rtl/") and d.endswith(".sv"))
    if not rtl:
        raise ValueError(f"missing ownership for {config}")
    row = dict(type=plan.suite, config=config, rtl=rtl, expected="PASS",
               job_seconds=2700 if formal else 1800, exceptions=[])
    if formal:
        headers = [line for line in source if line.startswith("[")]
        if sorted(headers) != sorted(["[tasks]", "[options]", "[engines]", "[script]", "[files]"]):
            raise ValueError(f"unexpected sections in {config}")
        tasks = section(source, "tasks")
        for line in source:
            if ":" in line and line.split(":")[0] not in tasks:
                raise ValueError(f"unknown task prefix {line}")
        for line in section(source, "files"):
            path = line.split()[-1]
            if path not in plan.deps or not (root / path).is_file():
                raise ValueError(f"missing dependency {path}")
        if not tasks or len(set(tasks)) != len(tasks):
            raise ValueError(config)
        row["tasks"] = {}
        for task in tasks:
            opts = section(source, "options", task)
            options = dict(x.split(None, 1) for x in opts)
            engines = section(source, "engines", task)
            if (len(options) != len(opts) or options.get("mode") != task
                    or task not in {"bmc", "prove", "cover"}
                    or int(options["depth"]) <= 0 or int(options.get("timeout", 1)) <= 0
                    or not engines or any(e not in ("smtbmc bitwuzla", "smtbmc z3", "smtbmc --nomem z3", "smtbmc --nomem bitwuzla", "abc bmc3", "abc pdr") for e in engines)):
                raise ValueError(f"invalid task {config}:{task}")
            row["tasks"][task] = dict(options, engines=engines,
                parameters=[s for s in section(source, "script", task) if s.startswith("chparam")])
        row["evidence"] = ["status", "log", "failure traces", "reachable covers"]
    else:
        row["parameters"] = re.findall(r'(?:TESTCASE|TOPLEVEL|MODULE|EXTRA_ARGS|COMPILE_ARGS)=(?:"[^"]*"|[^ ]+)', " ".join(source))
        row["evidence"] = [s for s in source if "grep " in s or "check_cocotb_xml" in s]
        if not row["evidence"]:
            raise ValueError(f"missing test gate {config}")
    return row


def validate(root, plans):
    entries = json.loads((root / REGISTRY).read_text(encoding="utf8"))["targets"]
    index = {f"{t.suite}:{t.target}": t for t in plans}
    names = [entry["id"] for entry in entries]
    if len(names) != len(set(names)) or set(names) != set(index):
        raise ValueError(f"duplicate or unregistered targets: {set(names) ^ set(index)}")
    for entry in entries:
        name = entry["id"]
        other = "formal" if entry["type"] == "rtl" else "rtl"
        links = sorted(k for k,t in index.items() if t.suite == other and
                       set(entry["rtl"]).intersection(t.deps))
        if entry != dict(metadata(root, index[name]), id=name, related=links):
            raise ValueError(f"registry mismatch: {name}")
    validate_counts(entries, json.loads((root / COUNTS).read_text()))
    return [index[name] for name in names]
