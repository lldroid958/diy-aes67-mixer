"""Run a single deterministic simulation shard."""
import ast
import os
import re
import shlex
import shutil
import subprocess
import sys
from xml.etree import ElementTree


def shards(root):
    sim = root / "fpga/sim"
    tree = ast.parse((sim / "test_tier1_crossbar.py").read_text(encoding="utf8"))
    tests = sorted(n.name for n in tree.body if isinstance(n, ast.AsyncFunctionDef)
                   and n.name.startswith("test_"))
    for prefix in ("crossbar", "crossbar_wd"):
        names = []
        for part in ("a", "b"):
            text = (sim / f"targets/{prefix}_{part}.mk").read_text()
            names.extend(re.search(r"TESTCASE=(\S+)", text)[1].split(","))
        if not tests or sorted(names) != tests:
            raise ValueError(f"incomplete or overlapping shards: {prefix}")


def native_icarus(root, recipe):
    """Execute the restricted Icarus-only recipe without MSYS pipe translation."""
    commands = recipe.split("\nall:\n")[1].replace("\\\n", " ").strip().splitlines()
    output = None
    for line in commands:
        args = shlex.split(line)
        if args[:2] == ["grep", "-q"]:
            if output is None or args[3] != output or args[2] not in (root / output).read_text():
                raise RuntimeError("missing testbench PASS marker")
        elif args[0] == "vvp" and args[2:4] == ["|", "tee"]:
            output = args[4]
            with (root / output).open("w") as stream:
                subprocess.run(args[:2], cwd=root, stdout=stream, check=True)
            print((root / output).read_text())
        elif args == ["mkdir", "-p", "build"]:
            (root / "build").mkdir(exist_ok=True)
        elif args[0] in ("iverilog", "python3"):
            if args[0] == "python3":
                args[0] = sys.executable
            subprocess.run(args, cwd=root, check=True)
        else:
            raise ValueError(line)
    if output is None or args[:2] != ["grep", "-q"]:
        raise ValueError("missing Icarus gate")


def command(root, entry):
    if os.name == "nt" and "TOOLSET := iverilog" in (root / entry["config"]).read_text():
        return [sys.executable, "tools/verification_lib/simulator.py", entry["config"]]
    cmd = ["make", "-f", entry["config"]]
    if os.name == "nt":
        if os.environ.get("VERILATOR_ROOT"):
            cmd.append("VERILATOR_ROOT=" + os.environ["VERILATOR_ROOT"].replace(chr(92), "/"))
        git = shutil.which("git")
        if git:
            from pathlib import Path
            cmd.append("SHELL=" + (Path(git).parents[1] / "bin/bash.exe").as_posix())
    return cmd


def collect(root, recipe, out):
    tests = []
    for path in re.findall(r"COCOTB_RESULTS_FILE=(\S+)", recipe):
        src = root / path
        if src.is_file():
            shutil.copyfile(src, out / src.name)
            for case in ElementTree.parse(src).iter("testcase"):
                tests.append(dict(case.attrib, failed=case.find("failure") is not None,
                                  skipped=case.find("skipped") is not None))
    return tests


if __name__ == "__main__":
    from pathlib import Path
    native_icarus(Path.cwd(), Path(sys.argv[1]).read_text())
