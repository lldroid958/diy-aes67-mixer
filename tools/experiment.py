"""Independent PTP multiplier cutpoint BMC. Never produces a pass stamp."""
import argparse
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def experiment_config(source, engine):
    """Change only the BMC engine and cutpoints in the experimental copy."""
    prep = "prep -top ptp_vcxo_pi_servo"
    bmc = "bmc: smtbmc --nomem bitwuzla"
    if source.count(prep) != 1 or source.splitlines().count(bmc) != 1:
        raise ValueError("PTP configuration changed")
    return source.replace(prep, prep + """
bmc: select -assert-count 2 w:p_prod w:i_prod
bmc: cutpoint w:p_prod w:i_prod
bmc: check -assert""").replace(bmc, "bmc: " + engine)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--engine", choices=["smtbmc --nomem z3", "abc bmc3"],
                        default="smtbmc --nomem z3")
    args = parser.parse_args()
    name = "ptp_vcxo_pi_servo"
    subprocess.run([sys.executable, "tools/verify.py", "preflight", "formal:" + name],
                   cwd=ROOT, check=True)
    out = ROOT / "build/experiments" / str(time.time_ns())
    out.mkdir(parents=True)
    config = out / "cut.sby"
    source = (ROOT / f"fpga/sim/{name}.sby").read_text()
    config.write_text(experiment_config(source, args.engine))
    start = time.monotonic()
    result = subprocess.run(["sby", "-f", "-d", str(out / "task"), str(config), "bmc"], cwd=ROOT)
    print("EXPERIMENT ONLY", args.engine, time.monotonic() - start, out)
    return result.returncode


if __name__ == "__main__":
    sys.exit(main())
