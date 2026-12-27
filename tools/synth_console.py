"""Run strict OOC implementation at the locked console dimensions."""
import argparse
from pathlib import Path
import shutil
import subprocess

import yaml

ROOT = Path(__file__).resolve().parents[1]


def locked(name, key):
    data = yaml.safe_load((ROOT / "params" / name).read_text(encoding="utf8"))[key]
    if data["status"] != "LOCKED":
        raise ValueError(f"{name}.{key} must be LOCKED")
    return data


def command(upgrade=False, bringup=False):
    system = locked("system.yaml", "system")
    fpga = locked("fpga_and_latency.yaml", "fpga")
    device = fpga["production_upgrade_device" if upgrade else "production_device"]
    part = device.lower().replace("-", "") + fpga["speed_grade_initial"]
    rate = system["bringup_sample_rate_hz" if bringup else "dimensioning_sample_rate_hz"]
    if rate not in system["sample_rates_hz"]:
        raise ValueError(f"Unsupported rate {rate}")
    # Frequency mapping and transport, stereo main and PDC arguments follow
    # fpga/syn/synth_mixer_top.tcl. This sizes DSP, not external I/O capacity.
    clock = {48000: "98.304", 96000: "147.456"}[rate]
    sizes = [system[k] for k in ("mix_strips", "mix_buses", "matrix_outputs")]
    if any(type(n) is not int or n <= 0 for n in sizes):
        raise ValueError("Invalid console dimensions")
    strips, buses, matrix = map(str, sizes)
    return ["vivado", "-mode", "batch", "-source", str(ROOT / "fpga/syn/synth_mixer_top.tcl"),
            "-tclargs", part, clock, "1", strips, "8", "48", "32", "8",
            buses, "2", matrix, "1024"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upgrade", action="store_true")
    parser.add_argument("--bringup", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    cmd = command(args.upgrade, args.bringup)
    print(subprocess.list2cmdline(cmd), flush=True)
    if args.dry_run:
        return
    exe = shutil.which(cmd[0])
    if not exe:
        parser.error("Vivado missing from PATH. Utilization and timing PENDING_MEASUREMENT")
    if not (ROOT / "fpga/rtl/comp_luts.svh").is_file():
        parser.error("Run python fpga/sim/gen_comp_luts.py first")
    out = ROOT / "build/syn"
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run([exe, *cmd[1:]], cwd=out, check=True)


if __name__ == "__main__":
    main()

