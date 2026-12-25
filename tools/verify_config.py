"""Install into an active venv and verify the pinned FPGA tools."""
import hashlib
import functools
import importlib.metadata
import json
import platform
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOCK = json.loads((ROOT / "tools/verification/toolchain.yaml").read_text())


def install():
    if platform.python_version() != LOCK["python"] or sys.prefix == sys.base_prefix:
        raise ValueError("Activate a Python " + LOCK["python"] + " virtual environment")
    packages = [f"{k}=={v}" for k,v in LOCK["packages"].items()]
    subprocess.run([sys.executable, "-m", "pip", "install", *packages], check=True)
    dest = ROOT / "build/cad"
    dest.mkdir(exist_ok=True, parents=True)
    system = platform.system().lower()
    release = LOCK["release"]
    archive = dest / f"oss-cad-suite-{system}-x64-{release.replace('-', '')}.tgz"
    url = f"https://github.com/YosysHQ/oss-cad-suite-build/releases/download/{release}/{archive.name}"
    if not archive.exists():
        subprocess.run(["curl", "-fL", "--retry", "3", "-o", str(archive), url], check=True)
    with archive.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != LOCK[system]:
            raise ValueError("OSS CAD archive digest mismatch")
    subprocess.run(["tar", "-xzf", str(archive), "-C", str(dest)], check=True)


@functools.lru_cache(maxsize=1)
def versions():
    actual = {"python": platform.python_version(), "platform": platform.system()}
    for package in LOCK["packages"]:
        actual[package] = importlib.metadata.version(package)
    for name, expected in dict(LOCK["packages"], python=LOCK["python"]).items():
        if actual[name] != expected:
            raise ValueError(f"{name} expected {expected}, got {actual[name]}")
    for name, expected in LOCK["tools"].items():
        exe = "verilator_bin" if name == "verilator" and not shutil.which(name) else name
        flags = {"yosys": ["-V"], "iverilog": ["-V"], "yosys-abc": ["-c", "version"]}
        proc = subprocess.run([exe, *flags.get(name, ["--version"])], capture_output=True,
                              text=True, check=True, errors="replace")
        lines = (proc.stdout + proc.stderr).splitlines()
        actual[name] = next((line for line in lines if expected in line), None)
        if not actual[name]:
            raise ValueError(f"{name} expected {expected}, got {lines[:1]}")
    return actual


if __name__ == "__main__":
    if sys.argv[1:] == ["install"]:
        install()
    else:
        print(json.dumps(versions(), indent=2))
