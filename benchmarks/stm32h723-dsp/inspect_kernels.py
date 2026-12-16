#!/usr/bin/env python3
"""Find the innermost loop and stack spills for the bench kernels."""
import re
import shutil
import subprocess
import sys

obj = sys.argv[1] if len(sys.argv) > 1 else "dsp_bench.o"
objdump = shutil.which("arm-none-eabi-objdump") or shutil.which("arm-none-eabi-objdump.exe")
if not objdump:
    sys.exit("error: arm-none-eabi-objdump not found in PATH")
text = subprocess.check_output(
    [objdump, "-d", obj], text=True
)

func_re = re.compile(r"^([0-9a-f]+) <([^>]+)>:$")


def parse_insn(line):
    if "\t" not in line:
        return None
    parts = [p.strip() for p in line.split("\t") if p.strip()]
    if len(parts) < 3:
        return None
    m = re.match(r"([0-9a-f]+):", parts[0])
    if not m:
        return None
    addr = int(m.group(1), 16)
    mn = parts[2]
    ops = parts[3] if len(parts) > 3 else ""
    return addr, mn, ops


funcs, cur = {}, None
for line in text.splitlines():
    m = func_re.match(line)
    if m:
        cur = m.group(2)
        funcs[cur] = []
        continue
    if cur:
        ins = parse_insn(line)
        if ins:
            funcs[cur].append(ins)

targets = [
    "q31_biquad_chain",
    "f64_biquad_hpf",
    "q31_compressor",
    "sends_dense",
    "sends_sparse",
]

sp_re = re.compile(r"\bsp\b")

for target in targets:
    matched = [k for k in funcs if k == target or k.startswith(target + ".")]
    if not matched:
        print(f"{target:28s} NOT FOUND")
        continue
    for name in matched:
        insns = funcs[name]
        loops = []
        for addr, mn, ops in insns:
            if mn in ("bl", "blx", "bx") or not mn.startswith("b"):
                continue
            m = re.match(r"([0-9a-f]+)", ops)
            if not m:
                continue
            tgt = int(m.group(1), 16)
            if tgt < addr:  # backward branch = loop
                body = [x for x in insns if tgt <= x[0] <= addr]
                loops.append((len(body), tgt, addr, body))
        if not loops:
            print(f"{name:28s} no backward branch")
            continue
        loops.sort(key=lambda x: x[0])
        count, tgt, br, body = loops[0]
        spills = [(a, mn, o) for a, mn, o in body if sp_re.search(o)]
        print(f"{name:28s} inner-loop insns = {count:3d} "
              f"[{tgt:#010x}..{br:#010x}]  SP refs = {len(spills)}")
        for a, mn, o in spills:
            print(f"    spill? {a:#010x}: {mn} {o}")
