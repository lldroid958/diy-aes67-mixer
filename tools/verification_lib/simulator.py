"""Run a single deterministic simulation shard."""
import ast
import os
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree


def missing_verilator_bridge(root, entries):
    """Check the actual wheel, not just cocotb's Python version."""
    from importlib.metadata import distribution
    targets = [entry["id"] for entry in entries if entry["type"] == "rtl"
               and "SIM=verilator" in (root / entry["config"]).read_text()]
    if targets:
        libs = distribution("cocotb").locate_file("cocotb/libs")
        if not any(p.is_file() and p.suffix in {".dll", ".so", ".dylib"}
                   for p in libs.glob("*cocotbvpi_verilator*")):
            return targets
    return []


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


def cocotb_icarus(root, line, log=None):
    """Mirror the pinned Makefile.icarus invocation without an MSYS pipe."""
    from pathlib import Path
    def config(*args):
        return subprocess.check_output(["cocotb-config", *args], text=True).strip()

    before, after = line.split('$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim"')
    options = dict(token.split("=", 1) for token in
                   shlex.split((before + after).replace("$(CURDIR)", root.as_posix())))
    if options.pop("SIM") != "icarus":
        raise ValueError("expected Icarus recipe")
    build = root / options.pop("SIM_BUILD")
    build.mkdir(parents=True, exist_ok=True)
    cmds = build / "cmds.f"
    cmds.write_text("+timescale+1ns/1ps\n")
    image = build / "sim.vvp"
    subprocess.run(["iverilog", "-DCOCOTB_SIM=1", "-s", options["TOPLEVEL"],
                    "-f", str(cmds), "-o", str(image), *shlex.split(options.pop("COMPILE_ARGS")),
                    options.pop("VERILOG_SOURCES")], cwd=root, check=True)
    libs = config("--lib-dir")
    dll = config("--libpython")
    options["PYTHONPATH"] += os.pathsep + str(Path(sys.prefix) / "Lib/site-packages")
    env = dict(os.environ, **options, LIBPYTHON_LOC=dll, VIRTUAL_ENV=sys.prefix,
               PYGPI_PYTHON_BIN=sys.executable,
               PATH=os.pathsep.join([str(Path(dll).parent), libs, os.environ["PATH"]]))
    xml = (root / options["COCOTB_RESULTS_FILE"]).resolve()
    if not xml.is_relative_to((root / "build").resolve()) or xml.suffix != ".xml":
        raise ValueError("unexpected simulation result path")
    if xml.exists():
        xml.rename(xml.with_suffix(".xml.previous." + str(xml.stat().st_mtime_ns)))
    subprocess.run(["vvp", "-M", libs, "-m", config("--lib-name", "vpi", "icarus"),
                    str(image)], cwd=root, env=env, check=True, stdout=log, stderr=subprocess.STDOUT)
    if not xml.is_file():
        raise RuntimeError("cocotb produced no results")


def native_icarus(root, recipe):
    """Execute the restricted Icarus-only recipe without MSYS pipe translation."""
    commands = recipe.split("\nall:\n")[1].replace("\\\n", " ").strip().splitlines()
    output = None
    for line in commands:
        args = shlex.split(line)
        if "$(MAKE)" in line:
            cocotb_icarus(root, line)
        elif args[:2] == ["grep", "-q"]:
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
    if output is None or (args[:2] != ["grep", "-q"] and args[1] != "fpga/sim/check_cocotb_xml.py"):
        raise ValueError("missing Icarus gate")


def vvp_command(exe, args):
    """Keep the OSS CAD Suite loader but let cocotb embed the active Python."""
    path = Path(exe).resolve()
    with path.open("rb") as stream:
        if stream.read(2) != b"#!":
            return [exe, *args]
    script = path.read_text()
    if 'export PYTHONHOME="$release_topdir_abs"' not in script:
        return [exe, *args]
    # bash -c gets the original filename as $0, so relative loader paths
    # still resolve against the suite. Leave the installed wrapper untouched.
    script = script.replace("${BASH_SOURCE[0]}", "$0")
    script = re.sub(r"^export (?:PYTHONEXECUTABLE|PYTHONHOME)=.*$",
                    "", script, flags=re.M)
    return ["bash", "-c", script, str(path), *args]


def command(root, entry):
    if os.name == "nt" and "SIM=verilator" not in (root / entry["config"]).read_text():
        return [sys.executable, "tools/verification_lib/simulator.py", entry["config"]]
    cmd = ["make", "-f", entry["config"]]
    if sys.platform == "linux" and "SIM=icarus" in (root / entry["config"]).read_text():
        cmd.append("SIM_CMD_PREFIX=python tools/verification_lib/simulator.py --vvp")
    if os.name == "nt":
        if os.environ.get("VERILATOR_ROOT"):
            cmd.append("VERILATOR_ROOT=" + os.environ["VERILATOR_ROOT"].replace(chr(92), "/"))
        git = shutil.which("git")
        if git:
            from pathlib import Path
            cmd.append("SHELL=" + (Path(git).parents[1] / "bin/bash.exe").as_posix())
    return cmd


def xml_inputs(root, recipe):
    for path in re.findall(r"COCOTB_RESULTS_FILE=(\S+)", recipe):
        src = (root / path).resolve()
        if src.suffix != ".xml" or not src.is_relative_to((root / "build").resolve()):
            raise ValueError(f"invalid result path {src}")
        yield src


def collect(root, recipe, out, previous=None):
    tests = []
    for src in xml_inputs(root, recipe):
        if not src.is_file() or (previous or {}).get(src) == src.stat().st_mtime_ns:
            raise ValueError(f"missing or stale results: {src}")
        shutil.copyfile(src, out / src.name)
        try:
            cases = list(ElementTree.parse(src).iter("testcase"))
        except ElementTree.ParseError as exc:
            raise ValueError(f"invalid results: {src}") from exc
        if not cases:
            raise ValueError(f"empty results: {src}")
        for case in cases:
            tests.append(dict(case.attrib, xml=src.name,
                              failed=case.find("failure") is not None or case.find("error") is not None,
                              skipped=case.find("skipped") is not None))
        if any(case["failed"] for case in tests):
            break  # Make stops before generating the next XML on a failed shard.
    return tests


if __name__ == "__main__":
    if sys.argv[1] == "--vvp":
        if sys.prefix != sys.base_prefix:
            os.environ["VIRTUAL_ENV"] = sys.prefix
        cmd = vvp_command(sys.argv[2], sys.argv[3:])
        os.execvp(cmd[0], cmd)
    native_icarus(Path.cwd(), Path(sys.argv[1]).read_text())
