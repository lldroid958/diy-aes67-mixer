"""Isolated negative controls. A solver error never counts as detection."""
from pathlib import Path
import shutil
import subprocess
import time

ROOT = Path.cwd()
CASES = [
    ("atomic_ctrl_regbank", "commit_applied <= apply;", "commit_applied <= ~apply;", "bmc"),
    ("compressor_core", "assign x_ready  = (~y_valid) | y_ready;",
     "assign x_ready  = y_valid & y_ready;", "prove"),
]


def main():
    for target, before, after, task in CASES:
        folder = ROOT / "build/mutations" / str(time.time_ns())
        config = Path(f"fpga/sim/{target}.sby")
        for item in [config, *[Path(line.split()[-1]) for line in
                config.read_text().split("[files]")[1].splitlines() if line.strip() and not line.startswith("#")]]:
            (folder / item).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(item, folder / item)
        rtl = folder / f"fpga/rtl/{target}.sv"
        text = rtl.read_text(encoding="utf8")
        if text.count(before) != 1:
            raise ValueError(target)
        rtl.write_text(text.replace(before, after), encoding="utf8")
        log = folder / "mutation.log"
        with log.open("w") as stream:
            result = subprocess.run(["sby", "-f", "-d", "work", str(config), task],
                                    cwd=folder, stdout=stream, stderr=subprocess.STDOUT)
        expected = "atomic_ctrl_regbank_formal.sv" if target == "atomic_ctrl_regbank" else "compressor_core: a_ready"
        if (not any("Assert failed" in line and expected in line for line in log.read_text().splitlines())
                or not list((folder / "work").rglob("*.vcd"))
                or result.returncode == 0 or (folder / "work/status").read_text().split()[0] != "FAIL"
                or "Assert failed" not in log.read_text()):
            raise RuntimeError(f"mutation undetected or inconclusive: {log}")
        print(target, "detected", log)


if __name__ == "__main__":
    main()

