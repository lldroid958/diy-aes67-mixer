#!/usr/bin/env python3
"""Offline validation & Icarus 12.0 smoke-test wrapper for FPGA Slice 4 (mixer_fpga_top)."""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
RTL_DIR = REPO_ROOT / "fpga" / "rtl"
SIM_DIR = REPO_ROOT / "fpga" / "sim"
SYN_TCL = REPO_ROOT / "fpga" / "syn" / "synth_mixer_top.tcl"
PARAMS_YAML = REPO_ROOT / "params" / "fpga_and_latency.yaml"
TB_FILE = SIM_DIR / "tb_mixer_fpga_top.sv"
BUILD_DIR = REPO_ROOT / "build"

EXCLUDED_MODULES = {
    "svf_tpt_band",
    "halfband_fir",
    "channel_meter_and_hit_det",
    "gate_b1_m3a_wrapper",
    "gate_b1_uart_trx",
    "m3a_pilot_top",
    "m3a_system_top",
}

SAMPLE_UTIL_5COL = """
+-------------------------+-------+-------+------------+-----------+-------+
|        Site Type        | Used  | Fixed | Prohibited | Available | Util% |
+-------------------------+-------+-------+------------+-----------+-------+
| Slice LUTs              | 34120 |     0 |          0 |     63400 | 53.82 |
| Slice Registers         | 28900 |     0 |          0 |    126800 | 22.79 |
| Block RAM Tile          |    42 |     0 |          0 |       135 | 31.11 |
| DSPs                    |   112 |     0 |          0 |       240 | 46.67 |
+-------------------------+-------+-------+------------+-----------+-------+
"""


def _strip_sv_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", "", text)


def _strip_ifdef_formal(text: str) -> str:
    """Drop `ifdef FORMAL / `ifdef PCIE_*_PROPERTIES blocks (non-formal Vivado/sim path)."""
    out: list[str] = []
    stack: list[tuple[bool, bool]] = []
    for line in text.splitlines():
        m = re.match(r"^\s*`(ifdef|ifndef|else|endif)\b\s*(\S*)", line)
        if m:
            d, arg = m.group(1), m.group(2)
            if d == "ifdef":
                is_skip = arg in {"FORMAL", "PCIE_INSERT_PROPERTIES", "PCIE_XDMA_SHIM_PROPERTIES"}
                stack.append((is_skip, not is_skip))
            elif d == "ifndef":
                is_skip = arg in {"FORMAL", "PCIE_INSERT_PROPERTIES", "PCIE_XDMA_SHIM_PROPERTIES"}
                stack.append((is_skip, is_skip))
            elif d == "else" and stack:
                is_skip, act = stack[-1]
                stack[-1] = (is_skip, not act if is_skip else True)
            elif d == "endif" and stack:
                stack.pop()
            continue
        if all(act for _, act in stack):
            out.append(line)
    return "\n".join(out)


def _parse_sv_module_names(rtl_dir: Path) -> dict[str, Path]:
    modules: dict[str, Path] = {}
    for sv in sorted(rtl_dir.glob("*.sv")):
        text = _strip_sv_comments(sv.read_text(encoding="utf-8"))
        for m in re.finditer(r"^\s*module\s+([A-Za-z_]\w*)\b", text, flags=re.MULTILINE):
            modules[m.group(1)] = sv
    return modules


def _parse_sv_instantiations(sv_path: Path, known_modules: set[str]) -> set[str]:
    text = _strip_ifdef_formal(_strip_sv_comments(sv_path.read_text(encoding="utf-8")))
    found: set[str] = set()
    for mod in known_modules:
        if mod == sv_path.stem:
            continue
        if re.search(rf"\b{re.escape(mod)}\s*(?:#\s*\(|\b[A-Za-z_]\w*\s*\()", text):
            found.add(mod)
    return found


def _parse_sv_parameters(sv_path: Path) -> set[str]:
    text = _strip_ifdef_formal(_strip_sv_comments(sv_path.read_text(encoding="utf-8")))
    m_param = re.search(r"module\s+\w+\s*#\s*\((.*?)\)\s*\(", text, flags=re.DOTALL)
    params: set[str] = set()
    if m_param:
        for line in m_param.group(1).splitlines():
            pm = re.search(r"\bparameter\b.*?(\b[A-Za-z_]\w*)\s*=", line)
            if pm:
                params.add(pm.group(1))
    return params


def collect_tcl_sv_files(tcl_text: str) -> list[str]:
    return re.findall(r"read_verilog\s+-sv\s+\[file\s+join\s+\$rtl\s+([^\s\]]+\.sv)\]", tcl_text)


def compute_rtl_closure(root_mod: str, rtl_dir: Path = RTL_DIR) -> list[str]:
    modules = _parse_sv_module_names(rtl_dir)
    if root_mod not in modules:
        raise ValueError(f"Module {root_mod} not found in {rtl_dir}")
    known = set(modules.keys())
    seen: set[str] = set()
    order: list[str] = []

    def dfs(mod: str) -> None:
        if mod in seen:
            return
        seen.add(mod)
        for child in sorted(_parse_sv_instantiations(modules[mod], known)):
            dfs(child)
        order.append(f"{mod}.sv")

    dfs(root_mod)
    return order


def load_fpga_device_budgets(params_path: Path = PARAMS_YAML) -> tuple[dict[str, int], dict[str, int], int]:
    """Zero-fallback loader for params/fpga_and_latency.yaml."""
    fallback_count = 0
    raw = yaml.safe_load(params_path.read_text(encoding="utf-8"))
    fpga = raw["fpga"]
    avail_100 = fpga["xc7a100t_available"]
    avail_200 = fpga["xc7a200t_available"]
    d100 = {
        "luts": int(avail_100["luts"]),
        "dsp48e1": int(avail_100["dsp48e1"]),
        "bram36": int(avail_100["bram36"]),
    }
    d200 = {
        "dsp48e1": int(avail_200["dsp48e1"]),
        "bram36": int(avail_200["bram36"]),
    }
    return d100, d200, fallback_count


def _find_tool(name: str, env: dict[str, str]) -> str:
    found = shutil.which(name, path=env.get("PATH"))
    if found:
        return found
    raise FileNotFoundError(f"Required tool '{name}' not found on PATH")


def run_icarus_smoke(patch=False) -> subprocess.CompletedProcess[str]:
    env = os.environ.copy()
    iverilog = _find_tool("iverilog", env)
    vvp = _find_tool("vvp", env)

    rtl_files = [RTL_DIR / f for f in compute_rtl_closure("mixer_fpga_top")]
    if not (RTL_DIR / "comp_luts.svh").is_file():
        raise FileNotFoundError("Missing fpga/rtl/comp_luts.svh")

    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    vvp_out = BUILD_DIR / "tb_mixer_fpga_top.vvp"

    compile_cmd = [
        iverilog,
        "-g2012",
        "-Wall",
        "-I",
        str(RTL_DIR),
        "-o",
        str(vvp_out),
        *[str(p) for p in rtl_files],
        str(TB_FILE),
    ]
    if patch:
        compile_cmd[1:1] = ["-Ptb_mixer_fpga_top.PATCH_TEST=1"]
    comp = subprocess.run(compile_cmd, cwd=REPO_ROOT, env=env, text=True, capture_output=True)
    if comp.returncode != 0:
        raise RuntimeError(
            f"iverilog failed (rc={comp.returncode}):\nSTDOUT:\n{comp.stdout}\nSTDERR:\n{comp.stderr}"
        )

    # Allow only known benign Icarus diagnostics from pre-existing frozen submodules.
    # Zero errors, zero unallowlisted warnings, and zero diagnostics from Slice 3 files.
    benign_patterns = (
        re.compile(r"warning: timescale for \w+ inherited from another file\."),
        re.compile(r"\.\.\.: The inherited timescale is here\."),
        re.compile(r"warning: @\* is sensitive to all \d+ words in array '\w+'\."),
        re.compile(r"sorry: constant selects in always_\* processes are not fully supported"),
    )
    unexpected_diags: list[str] = []
    for raw_line in (comp.stdout + "\n" + comp.stderr).splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if ("mixer_fpga_top.sv" in line) or ("tb_mixer_fpga_top.sv" in line):
            unexpected_diags.append(f"[Slice3 diagnostic] {line}")
        elif not any(p.search(line) for p in benign_patterns):
            unexpected_diags.append(f"[Unallowlisted diagnostic] {line}")
    if unexpected_diags:
        raise RuntimeError(
            "iverilog -Wall emitted unexpected diagnostics:\n" + "\n".join(unexpected_diags)
        )

    sim = subprocess.run([vvp, str(vvp_out)], cwd=REPO_ROOT, env=env, text=True, capture_output=True)
    (BUILD_DIR / ("tb_patch.log" if patch else "tb_mixer_fpga_top.log")).write_text(sim.stdout + sim.stderr, encoding="utf-8")
    if sim.returncode != 0 or "TB_MIXER_FPGA_TOP: PASS" not in sim.stdout:
        raise RuntimeError(
            f"vvp smoke test failed (rc={sim.returncode}):\nSTDOUT:\n{sim.stdout}\nSTDERR:\n{sim.stderr}"
        )
    return sim


class TestSynthMixerTopTcl(unittest.TestCase):
    def test_rtl_file_list_matches_transitive_closure(self) -> None:
        closure = compute_rtl_closure("mixer_fpga_top")
        tcl_text = SYN_TCL.read_text(encoding="utf-8")
        tcl_files = collect_tcl_sv_files(tcl_text)

        self.assertEqual(len(tcl_files), len(set(tcl_files)), "Duplicate SV file in synth_mixer_top.tcl")
        self.assertEqual(set(tcl_files), set(closure), "synth_mixer_top.tcl RTL list mismatch")
        self.assertEqual(tcl_files[-1], "mixer_fpga_top.sv", "Top-level must be read last")

        # Every dependency must appear before mixer_fpga_top.sv and exist on disk.
        for fname in tcl_files:
            self.assertTrue((RTL_DIR / fname).is_file(), f"Missing RTL file: {fname}")
        self.assertTrue((RTL_DIR / "comp_luts.svh").is_file(), "Missing comp_luts.svh include")

        # Excluded standalone/legacy modules must stay out of the unified closure.
        closure_mods = {f[:-3] for f in closure}
        self.assertTrue(closure_mods.isdisjoint(EXCLUDED_MODULES), closure_mods & EXCLUDED_MODULES)

    def test_required_submodules_present(self) -> None:
        closure_mods = {f[:-3] for f in compute_rtl_closure("mixer_fpga_top")}
        required = {
            "mixer_console_engine",
            "insert_tap_router",
            "pdc_delay_and_ping",
            "aes67_rtp_l24_engine",
            "eth_switch_3port_ptp",
            "ptp_hw_timestamper",
            "ptp_vcxo_pi_servo",
            "pcie_insert_wrapper",
            "pcie_xdma_shim",
            "lvds_expansion_link",
            "spi_ctrl_bridge",
            "atomic_ctrl_regbank",
            "tdm8_i2s_framer",
            "unit_failover_crossfader",
            "biquad_cascade_5band",
            "compressor_core",
            "tdm_crossbar_router",
        }
        self.assertTrue(required.issubset(closure_mods), f"Missing: {required - closure_mods}")

    def test_parts_gates_generics_and_params_consistency(self) -> None:
        d100, d200, fallback_count = load_fpga_device_budgets()
        self.assertEqual(fallback_count, 0)

        txt = SYN_TCL.read_text(encoding="utf-8")
        for req in (
            "xc7a100tfgg484-2",
            "xc7a200tfbg484-2",
            "98.304",
            "80.0",
            "comp_luts.svh",
            "report_cdc",
            "report_clock_interaction",
            "report_drc",
            "get_timing_paths -delay_type max",
            "get_timing_paths -delay_type min",
            "WNS_ns=",
            "WHS_ns=",
            "FMAX_EST_MHz=",
            "GAP02_RECOMMENDATION=",
            "TRIGGER_XC7A200TFBG484",
            "STRICT",
            "exit 1",
        ):
            self.assertIn(req, txt)

        # Verify default part is xc7a100tfgg484-2 and resource ceilings match params YAML.
        self.assertIn("{ set part xc7a100tfgg484-2 }", txt)
        self.assertIn(f"set avail_lut    {d100['luts']}.0", txt)
        self.assertIn(f"set avail_dsp    {d100['dsp48e1']}.0", txt)
        self.assertIn(f"set avail_bram36 {d100['bram36']}.0", txt)
        self.assertIn(f"set avail_dsp    {d200['dsp48e1']}.0", txt)
        self.assertIn(f"set avail_bram36 {d200['bram36']}.0", txt)

        # Verify all Tcl generics are real parameters of mixer_fpga_top.sv.
        rtl_params = _parse_sv_parameters(RTL_DIR / "mixer_fpga_top.sv")
        m_gen = re.search(r"set generics \[list\s*(.*?)\]", txt, flags=re.DOTALL)
        self.assertIsNotNone(m_gen)
        gen_names = set(re.findall(r"\b([A-Z][A-Z0-9_]*)=", m_gen.group(1)))
        self.assertGreater(len(gen_names), 0)
        self.assertTrue(gen_names.issubset(rtl_params), f"Unknown generics: {gen_names - rtl_params}")
        for req_gen in ("CONSOLE_N_STRIPS", "CONSOLE_N_BUSES", "CONSOLE_N_MAIN", "CONSOLE_N_MATRIX", "PDC_MAX_DELAY"):
            self.assertIn(req_gen, gen_names)

        # Verify utilization regex matches both 4-column and 5-column Vivado tables.
        util_regexes = re.findall(r"parse_util_row \$util_txt \{([^}]+)\}", txt)
        self.assertEqual(len(util_regexes), 4)
        sample_4col = "\n".join([
            "| Slice LUTs* | 34120 | 0 | 63400 | 53.82 |",
            "| Slice Registers | 28900 | 0 | 126800 | 22.79 |",
            "| Block RAM Tile | 42 | 0 | 135 | 31.11 |",
            "| DSPs | 112 | 0 | 240 | 46.67 |",
        ])
        for pat in util_regexes:
            self.assertTrue(re.search(pat, sample_4col, flags=re.MULTILINE), f"4-col mismatch: {pat}")
            self.assertTrue(re.search(pat, SAMPLE_UTIL_5COL, flags=re.MULTILINE), f"5-col mismatch: {pat}")


class TestMixerFpgaTopIcarus(unittest.TestCase):
    def test_icarus_smoke(self) -> None:
        if not shutil.which("iverilog") or not shutil.which("vvp"):
            self.skipTest("iverilog/vvp not on PATH")
        sim = run_icarus_smoke()
        self.assertIn("TB_MIXER_FPGA_TOP: PASS", sim.stdout)
        self.assertIn("PASS (frame patch)", run_icarus_smoke(patch=True).stdout)


def main() -> int:
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    res = runner.run(suite)
    return 0 if res.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
