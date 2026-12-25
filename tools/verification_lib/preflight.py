"""Elaborate staged SBY inputs before any solver or conversion."""
import json
import re
import shutil
import subprocess
from pathlib import Path
from .manifest import COUNTS, lines, section


def structural(script):
    result = []
    for line in script:
        if ";" in line or line.split()[0] not in {
                "read", "read_verilog", "chparam", "prep", "memory_map", "opt"}:
            raise ValueError(f"unreviewed Yosys command: {line}")
        if line.startswith("prep -top "):
            result.extend(["hierarchy -check " + line[5:], "proc", "check -assert"])
        result.append(line)
    if "check -assert" not in result:
        raise ValueError("missing structural boundary")
    return ";\n".join(result + ["check -assert"]) + "\n"


def stage(root, config, task, work):
    source = lines(root / config)
    work.mkdir(parents=True, exist_ok=True)
    for item in section(source, "files", task):
        parts = item.split()
        src = root / parts[-1]
        dest = work / (parts[0] if len(parts) == 2 else src.name)
        if not dest.resolve().is_relative_to(work.resolve()) or not src.resolve().is_relative_to(root):
            raise ValueError(item)
        dest.parent.mkdir(parents=True, exist_ok=True)
        if src.name.endswith("_formal.sv"):
            code = re.sub(r"//[^\n]*|/\*.*?\*/", "", src.read_text(encoding="utf8"), flags=re.S)
            if re.search(r"===|!==", code) and re.search(r"(?i)'[bhd]?x\b", code):
                raise ValueError(f"two-state X test in {src}")
        shutil.copyfile(src, dest)
    (work / "check.ys").write_text(structural(section(source, "script", task)))
    return ["yosys", "-s", "check.ys", "-p", "tee -q -o properties.txt dump t:$check"]


def property_counts(path, task):
    """Inspect the actual elaborated cells including task-specific macros."""
    text = path.read_text(encoding="utf8")
    counts = {kind: text.count(f'parameter \\FLAVOR "{kind}"')
              for kind in ("assert", "assume", "cover")}
    required = "cover" if task == "cover" else "assert"
    if not counts[required]:
        raise ValueError(f"{path}: no active {required} cells for {task}")
    return counts


def check_counts(cwd, key, expected):
    counts = property_counts(cwd / "properties.txt", key.split("/")[-1])
    (cwd / "counts.json").write_text(json.dumps(counts))
    if counts != expected:
        raise ValueError(f"{key}: elaborated properties changed. Expected {expected}, got {counts}")


def lint(root, entry):
    recipe = (root / entry["config"]).read_text()
    if re.search(r"(?:-D|\+define\+)\s*\w*(?:FORMAL|PCIE_INSERT_PROPERTIES|COVER_FAST|PTP_BMC)", recipe):
        raise ValueError("formal define in simulation")
    exe = "verilator" if shutil.which("verilator") else "verilator_bin"
    args = [exe, "--lint-only", "-Wall", "-Wno-fatal", "-Ifpga/rtl", *entry["rtl"]]
    tops = re.findall(r"TOPLEVEL=(\w+)", recipe)
    if entry["id"] == "rtl:spi_ctrl_bridge":
        tops = ["spi_ctrl_bridge"]
    if tops:
        args.extend(["--top-module", tops[0]])
    variants = re.findall(r'EXTRA_ARGS="([^"]*)"', recipe) or [""]
    return [args + [a for a in v.split() if a.startswith("-G")] for v in variants]


def check(root, entry, out):
    out.mkdir(parents=True, exist_ok=True)
    if entry["type"] == "formal":
        jobs = [(task, out / task, stage(root, entry["config"], task, out / task))
                for task in entry["tasks"]]
    else:
        jobs = [(str(i), root, cmd) for i, cmd in enumerate(lint(root, entry))]
    for label, cwd, cmd in jobs:
        log = out / (label + ".log")
        with log.open("w") as stream:
            result = subprocess.run(cmd, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError(f"{cmd[0]} failed: {log}")
        if entry["type"] == "formal":
            key = entry["id"] + "/" + label
            check_counts(cwd, key, json.loads((root / COUNTS).read_text())[key])
        if entry["type"] == "rtl":
            policy = json.loads((root / "tools/verification/policies.yaml").read_text())
            accepted = policy["existing"].get(entry["id"] + "/" + label, [])
            check_warnings(root, log, accepted)


def diagnostics(log):
    return [line.replace(chr(92), "/") for line in log.read_text(errors="replace").splitlines()
            if line.startswith("%Warning")]


def warning_key(root, warning):
    """Match the actual statement and diagnostic across unrelated line movement."""
    match = re.fullmatch(r"%Warning-([A-Z0-9_]+): (fpga/rtl/[^:]+):(\d+):\d+: (.+)", warning)
    if not match or match[1].startswith("WIDTH"):
        raise RuntimeError(f"unwaivable warning: {warning}")
    category, source, line, message = match.groups()
    statement = (root / source).read_text(encoding="utf8").splitlines()[int(line)-1].strip()
    return f"{category}: {source}: {message} | {statement}"


def check_warnings(root, log, accepted):
    remaining = list(accepted)
    for warning in diagnostics(log):
        key = warning_key(root, warning)
        if key not in remaining:
            raise RuntimeError(f"new warning: {warning}")
        remaining.remove(key)
    if remaining:
        raise RuntimeError(f"stale lint exceptions in {log}: {remaining}")
