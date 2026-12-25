"""Repeat an isolated handshake mutation with the same cocotb seed."""
import os
from pathlib import Path
import time
from xml.etree import ElementTree

from verification_lib.simulator import cocotb_icarus


def main():
    root = Path(__file__).resolve().parents[1]
    recipe = (root / "fpga/sim/targets/channel_meter_and_hit_det.mk").read_text()
    line = next(s for s in recipe.replace("\\\n", " ").splitlines() if "$(MAKE)" in s)
    src = "fpga/rtl/channel_meter_and_hit_det.sv"
    text = (root / src).read_text(encoding="utf8")
    old = "assign in_ready = 1'b1;"
    if text.count(old) != 1 or line.count(src) != 1:
        raise ValueError("unexpected meter configuration")
    out = Path("build/mutations") / str(time.time_ns())
    (root / out).mkdir(parents=True)
    mutant = out / "meter.sv"
    (root / mutant).write_text(text.replace(old, "assign in_ready = 1'b0;"), encoding="utf8")
    os.environ.update(RANDOM_SEED="7", COCOTB_RANDOM_SEED="7", TESTCASE="test_reset_values")
    times = []
    for trial in ("first", "repeat"):
        xml = out / (trial + ".xml")
        cmd = line.replace(src, mutant.as_posix()).replace("build/results_channel_meter.xml", xml.as_posix())
        cmd = cmd.replace("build/sim_channel_meter", (out / trial).as_posix())
        log = root / out / (trial + ".log")
        with log.open("w") as stream:
            cocotb_icarus(root, cmd, log=stream)
        if "AssertionError: reset: in_ready != 1" not in log.read_text(errors="replace"):
            raise RuntimeError(f"wrong failure in {log}")
        cases = list(ElementTree.parse(root / xml).iter("testcase"))
        if len(cases) != 1 or cases[0].get("name") != "test_reset_values" or cases[0].find("failure") is None:
            raise RuntimeError(f"expected one failing reset case in {xml}")
        times.append(cases[0].attrib["sim_time_ns"])
    if times[0] != times[1]:
        raise RuntimeError(f"non-reproducible failure times: {times}")
    print("Replayed reset failure at", times[0], "ns, seed 7", out)


if __name__ == "__main__":
    main()
