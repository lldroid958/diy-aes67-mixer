"""Run one committed Verilator shard on the on-demand authoring worker."""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
VM = "cocotb-with-verilator"
ZONE = "--zone=us-central1-f"


def validate_target(target):
    entries = json.loads((ROOT / "tools/verification/fpga_verification.yaml").read_text())["targets"]
    if re.fullmatch(r"rtl:[a-zA-Z0-9_]+", target):
        for row in entries:
            if row["id"] == target and row["type"] == "rtl" and "SIM=verilator" in (
                    ROOT / row["config"]).read_text():
                return
    raise ValueError("Select one registered SIM=verilator shard, without group aliases")


def cloud(*args):
    cli = shutil.which("gcloud") or shutil.which("gcloud.cmd")
    if not cli and os.name == "nt" and os.environ.get("LOCALAPPDATA"):
        sdk = Path(os.environ["LOCALAPPDATA"]) / "Google/Cloud SDK/google-cloud-sdk/bin/gcloud.cmd"
        if sdk.is_file():
            cli = str(sdk)
    if not cli:
        raise RuntimeError("Add the Google Cloud SDK bin directory to PATH")
    subprocess.run([cli, "compute", *args, ZONE, "--quiet"], cwd=ROOT, check=True)


def run(target, bundle, revision):
    validate_target(target)
    if not re.fullmatch(r"[0-9a-f]{40}", revision):
        raise ValueError("Expected the full Git commit ID")
    remote = f"mixer-{revision}.bundle"
    cloud("instances", "start", VM)
    try:
        cloud("ssh", VM, "--command=sudo shutdown -h +120")
        cloud("scp", str(bundle), VM + ":~/" + remote)
        script = (
            "set -eu; source ~/cocotb-env/bin/activate; "
            "mkdir -p ~/mixer-authoring; cd ~/mixer-authoring; "
            "git init -q; git status --porcelain | grep -q . && exit 1; "
            f"git fetch ~/{remote} HEAD; git checkout -q --detach {revision}; "
            f"rm ~/{remote}; "
            "export PATH=$VIRTUAL_ENV/bin:$PWD/build/cad/oss-cad-suite/bin:$PATH; "
            "if command -v ccache >/dev/null; then export OBJCACHE=ccache; fi; "
            f"python tools/verify.py check {target}"
        )
        cloud("ssh", VM, "--command=" + script)
    finally:
        cloud("instances", "stop", VM)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target")
    args = parser.parse_args()
    validate_target(args.target)
    if subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT):
        parser.error("Commit the authoring changes before sending the Git bundle")
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    with tempfile.TemporaryDirectory() as folder:
        bundle = Path(folder) / "authoring.bundle"
        subprocess.run(["git", "bundle", "create", str(bundle), "HEAD"], cwd=ROOT, check=True)
        run(args.target, bundle, revision)


if __name__ == "__main__":
    main()
