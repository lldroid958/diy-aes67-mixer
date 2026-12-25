#!/usr/bin/env python3
"""Offline static validation & CLI unit tests for Nexys Video Gate B1 / M1/M2 bring-up."""
from __future__ import annotations

import io
import re
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "tools"))

import run_gate_b1_hw as hw  # noqa: E402

GATE_B1_XDC = REPO_ROOT / "fpga" / "constraints" / "nexys_video_gate_b1.xdc"
I2S2_RGMII_XDC = REPO_ROOT / "fpga" / "constraints" / "nexys_video_i2s2_rgmii.xdc"
BUILD_TCL = REPO_ROOT / "fpga" / "syn" / "build_gate_b1.tcl"
SYNTH_TCL = REPO_ROOT / "fpga" / "syn" / "synth_m3a.tcl"
RTL_DIR = REPO_ROOT / "fpga" / "rtl"
TEMPLATE_MD = REPO_ROOT / "reports" / "GATE-B1-template.md"

# Cross-checked against Digilent Nexys-Video-Master.xdc & Pmod I2S2 Reference Manual.
# Bank 13 = 2.5 V (LVCMOS25), Bank 14 = 3.3 V (LVCMOS33), Bank 16 = VADJ 1.2 V default (LVCMOS12),
# Bank 34 = 3.3 V (LVCMOS33), Bank 35 = 1.5 V (LVCMOS15).
DIGILENT_PIN_STANDARDS: dict[str, tuple[str, int, str]] = {
    "R4": ("LVCMOS33", 34, "sysclk"),
    "AA19": ("LVCMOS33", 14, "uart_rx_out"),
    "V18": ("LVCMOS33", 14, "uart_tx_in"),
    "T14": ("LVCMOS25", 13, "led[0]"),
    "T15": ("LVCMOS25", 13, "led[1]"),
    "T16": ("LVCMOS25", 13, "led[2]"),
    "U16": ("LVCMOS25", 13, "led[3]"),
    "V15": ("LVCMOS25", 13, "led[4]"),
    "W16": ("LVCMOS25", 13, "led[5]"),
    "W15": ("LVCMOS25", 13, "led[6]"),
    "Y13": ("LVCMOS25", 13, "led[7]"),
    "B22": ("LVCMOS12", 16, "btnc"),
    "E22": ("LVCMOS12", 16, "sw[0]"),
    # Pmod JB (primary I2S2 header, 0-ohm shunts)
    "V9": ("LVCMOS33", 34, "jb_p[1]"),
    "V8": ("LVCMOS33", 34, "jb_n[1]"),
    "V7": ("LVCMOS33", 34, "jb_p[2]"),
    "W7": ("LVCMOS33", 34, "jb_n[2]"),
    "W9": ("LVCMOS33", 34, "jb_p[3]"),
    "Y9": ("LVCMOS33", 34, "jb_n[3]"),
    "Y8": ("LVCMOS33", 34, "jb_p[4]"),
    "Y7": ("LVCMOS33", 34, "jb_n[4]"),
    # Pmod JA (alternate header, 200-ohm series resistors)
    "AB22": ("LVCMOS33", 14, "ja[1]"),
    "AB21": ("LVCMOS33", 14, "ja[2]"),
    "AB20": ("LVCMOS33", 14, "ja[3]"),
    "AB18": ("LVCMOS33", 14, "ja[4]"),
    "Y21": ("LVCMOS33", 14, "ja[7]"),
    "AA21": ("LVCMOS33", 14, "ja[8]"),
    "AA20": ("LVCMOS33", 14, "ja[9]"),
    "AA18": ("LVCMOS33", 14, "ja[10]"),
    # Onboard Realtek RTL8211E-VL RGMII PHY
    "V13": ("LVCMOS25", 13, "eth_rxck"),
    "W10": ("LVCMOS25", 13, "eth_rxctl"),
    "AB16": ("LVCMOS25", 13, "eth_rxd[0]"),
    "AA15": ("LVCMOS25", 13, "eth_rxd[1]"),
    "AB15": ("LVCMOS25", 13, "eth_rxd[2]"),
    "AB11": ("LVCMOS25", 13, "eth_rxd[3]"),
    "AA14": ("LVCMOS25", 13, "eth_txck"),
    "V10": ("LVCMOS25", 13, "eth_txctl"),
    "Y12": ("LVCMOS25", 13, "eth_txd[0]"),
    "W12": ("LVCMOS25", 13, "eth_txd[1]"),
    "W11": ("LVCMOS25", 13, "eth_txd[2]"),
    "Y11": ("LVCMOS25", 13, "eth_txd[3]"),
    "AA16": ("LVCMOS25", 13, "eth_mdc"),
    "Y16": ("LVCMOS25", 13, "eth_mdio"),
    "Y14": ("LVCMOS25", 13, "eth_int_b"),
    "W14": ("LVCMOS25", 13, "eth_pme_b"),
    "U7": ("LVCMOS33", 34, "eth_rst_b"),
    # Optional CPU_RESETN
    "G4": ("LVCMOS15", 35, "cpu_resetn"),
}

_XDC_PIN_RE = re.compile(
    r"^\s*set_property\s+-dict\s+\{\s*PACKAGE_PIN\s+(\S+)\s+IOSTANDARD\s+(\S+)\s*\}\s*"
    r"\[get_ports\s+(?:\{\s*([^}]+?)\s*\}|([^\s\]]+))\s*\]",
    re.MULTILINE,
)

SAMPLE_TIMING_PASS = """
------------------------------------------------------------------------------------------------
| Design Timing Summary
| ---------------------
------------------------------------------------------------------------------------------------

    WNS(ns)      TNS(ns)  TNS Failing Endpoints  TNS Total Endpoints      WHS(ns)      THS(ns)  THS Failing Endpoints  THS Total Endpoints     WPWS(ns)     TPWS(ns)  TPWS Failing Endpoints  TPWS Total Endpoints
    -------      -------  ---------------------  -------------------      -------      -------  ---------------------  -------------------     --------     --------  ----------------------  --------------------
      1.245        0.000                      0                 4321        0.068        0.000                      0                 4321        4.500        0.000                       0                  1024
"""

SAMPLE_TIMING_FAIL_WNS = SAMPLE_TIMING_PASS.replace("      1.245", "     -0.312")
SAMPLE_TIMING_FAIL_WHS = SAMPLE_TIMING_PASS.replace("      0.068", "     -0.025")

SAMPLE_UTIL_PASS = """
+-------------------------+------+-------+------------+-----------+-------+
|        Site Type        | Used | Fixed | Prohibited | Available | Util% |
+-------------------------+------+-------+------------+-----------+-------+
| Slice LUTs              | 4120 |     0 |          0 |    134600 |  3.06 |
| Slice Registers         | 2890 |     0 |          0 |    269200 |  1.07 |
| Block RAM Tile          |   12 |     0 |          0 |       365 |  3.29 |
| DSPs                    |   24 |     0 |          0 |       740 |  3.24 |
+-------------------------+------+-------+------------+-----------+-------+
"""

SAMPLE_DRC_PASS = """
1. REPORT SUMMARY
-----------------
            Netlist: netlist
          Floorplan: design_1
      Design limits: <entire design considered>
           Ruledeck: default
             Max violations: <unlimited>
             Violations found: 0
+----------+--------+-------------------+----------+------------+
| Ruledeck | Errors | Critical Warnings | Warnings | Advisories |
+----------+--------+-------------------+----------+------------+
| default  |      0 |                 0 |        0 |          0 |
+----------+--------+-------------------+----------+------------+
"""

SAMPLE_DRC_CRIT = SAMPLE_DRC_PASS.replace(
    "| default  |      0 |                 0 |",
    "| default  |      0 |                 2 |",
)

SAMPLE_DRC_ERR = SAMPLE_DRC_PASS.replace(
    "| default  |      0 |                 0 |",
    "| default  |      1 |                 0 |",
)

SAMPLE_DETECT_OK = """
Jtag frequency : requested 6.00MHz -> real 6.00MHz
index 0:
\tidcode 0x13631093
\tmanufacturer xilinx
\tfamily artix a7 200t
\tmodel  xc7a200t
\tirlength 6
"""

SAMPLE_CAPTURE_PASS = """
== vector set 'identity' (64 frames, fs=48000) ==
  COMPARE: 64 frames, 0 bit mismatches (gate: 0), sat_sticky=0
== vector set 'active' (64 frames, fs=48000) ==
  COMPARE: 64 frames, 0 bit mismatches (gate: 0), sat_sticky=1
GATE_B1_CAPTURE: PASS (0 total mismatches)
"""

SAMPLE_CAPTURE_FAIL = """
== vector set 'identity' (64 frames, fs=48000) ==
  COMPARE: 64 frames, 0 bit mismatches (gate: 0), sat_sticky=0
== vector set 'active' (64 frames, fs=48000) ==
  COMPARE: 64 frames, 3 bit mismatches (gate: 0), sat_sticky=1
GATE_B1_CAPTURE: FAIL (3 total mismatches)
"""


def _strip_sv_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", "", text)


def _strip_ifdef_formal(text: str) -> str:
    """Drop lines inside `ifdef FORMAL ... `endif blocks (non-formal Vivado path)."""
    out: list[str] = []
    stack: list[tuple[bool, bool]] = []
    for line in text.splitlines():
        m = re.match(r"^\s*`(ifdef|ifndef|else|endif)\b\s*(\S*)", line)
        if m:
            d, arg = m.group(1), m.group(2)
            if d == "ifdef":
                stack.append((arg == "FORMAL", arg != "FORMAL"))
            elif d == "ifndef":
                stack.append((arg == "FORMAL", arg == "FORMAL"))
            elif d == "else" and stack:
                is_f, act = stack[-1]
                stack[-1] = (is_f, not act if is_f else True)
            elif d == "endif" and stack:
                stack.pop()
            continue
        if all(act for _, act in stack):
            out.append(line)
    return "\n".join(out)


def _parse_xdc_pins(xdc_text: str) -> list[tuple[str, str, str]]:
    """Return list of (port, package_pin, iostandard) for active XDC lines."""
    return [
        ((m.group(3) or m.group(4)).strip(), m.group(1), m.group(2))
        for m in _XDC_PIN_RE.finditer(xdc_text)
    ]


def _parse_sv_module_header(sv_path: Path) -> tuple[set[str], set[str]]:
    """Return (parameter_names, expanded_port_names) for the module in sv_path."""
    text = _strip_ifdef_formal(_strip_sv_comments(sv_path.read_text(encoding="utf-8")))
    m_param = re.search(r"module\s+\w+\s*#\s*\((.*?)\)\s*\(", text, flags=re.DOTALL)
    params: set[str] = set()
    if m_param:
        for line in m_param.group(1).splitlines():
            pm = re.search(r"\bparameter\b.*?(\b[A-Za-z_]\w*)\s*=", line)
            if pm:
                params.add(pm.group(1))
    m_ports = re.search(r"module\s+\w+\s*(?:#\s*\(.*?\))?\s*\((.*?)\)\s*;", text, flags=re.DOTALL)
    if not m_ports:
        raise AssertionError(f"Could not parse ports from {sv_path}")
    ports: set[str] = set()
    for raw in m_ports.group(1).split(","):
        line = raw.strip()
        if not line:
            continue
        wm = re.search(r"\[\s*(\d+)\s*:\s*(\d+)\s*\]\s*([A-Za-z_]\w*)\s*$", line)
        if wm:
            hi, lo, name = int(wm.group(1)), int(wm.group(2)), wm.group(3)
            for idx in range(min(hi, lo), max(hi, lo) + 1):
                ports.add(f"{name}[{idx}]")
        else:
            nm = re.search(r"([A-Za-z_]\w*)\s*$", line)
            if nm:
                ports.add(nm.group(1))
    return params, ports


def _parse_sv_module_names(rtl_dir: Path) -> dict[str, Path]:
    modules: dict[str, Path] = {}
    for sv in rtl_dir.glob("*.sv"):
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


def _collect_tcl_sv_files(tcl_text: str) -> list[str]:
    return re.findall(r"read_verilog\s+-sv\s+\[file\s+join\s+\$rtl\s+([^\s\]]+\.sv)\]", tcl_text)


def _write_sample_reports(
    out_dir: Path,
    *,
    timing: str = SAMPLE_TIMING_PASS,
    util: str = SAMPLE_UTIL_PASS,
    drc: str = SAMPLE_DRC_PASS,
    write_bit: bool = True,
) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "gate_b1_timing.rpt").write_text(timing, encoding="utf-8")
    (out_dir / "gate_b1_utilization.rpt").write_text(util, encoding="utf-8")
    (out_dir / "gate_b1_drc.rpt").write_text(drc, encoding="utf-8")
    if write_bit:
        (out_dir / "gate_b1_m3a.bit").write_bytes(b"BITSTREAM")


class TestNexysVideoXdc(unittest.TestCase):
    def _assert_xdc_pins_valid(self, xdc_path: Path) -> dict[str, tuple[str, str]]:
        txt = xdc_path.read_text(encoding="utf-8")
        self.assertIn("set_property CFGBVS VCCO [current_design]", txt)
        self.assertIn("set_property CONFIG_VOLTAGE 3.3 [current_design]", txt)
        self.assertIn("set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]", txt)
        entries = _parse_xdc_pins(txt)
        self.assertGreater(len(entries), 0, f"No pin entries parsed from {xdc_path}")
        seen_pins: dict[str, str] = {}
        by_port: dict[str, tuple[str, str]] = {}
        for port, pin, iostd in entries:
            self.assertNotIn(pin, seen_pins, f"Duplicate pin {pin} in {xdc_path}")
            seen_pins[pin] = port
            self.assertIn(pin, DIGILENT_PIN_STANDARDS, f"Unverified pin {pin} ({port})")
            exp_iostd, _bank, _sch = DIGILENT_PIN_STANDARDS[pin]
            self.assertEqual(
                iostd,
                exp_iostd,
                f"{xdc_path.name}: {port} ({pin}) has {iostd}, expected {exp_iostd}",
            )
            by_port[port] = (pin, iostd)
        return by_port

    def test_gate_b1_xdc_pins_and_wrapper_ports_exact(self) -> None:
        by_port = self._assert_xdc_pins_valid(GATE_B1_XDC)
        self.assertEqual(by_port["rst_btn"], ("B22", "LVCMOS12"))
        self.assertEqual(by_port["sw[0]"], ("E22", "LVCMOS12"))
        self.assertEqual(by_port["uart_txd"], ("AA19", "LVCMOS33"))
        self.assertEqual(by_port["uart_rxd"], ("V18", "LVCMOS33"))
        self.assertEqual(by_port["clk100"], ("R4", "LVCMOS33"))
        _params, rtl_ports = _parse_sv_module_header(RTL_DIR / "gate_b1_m3a_wrapper.sv")
        self.assertEqual(set(by_port.keys()), rtl_ports)

    def test_i2s2_rgmii_xdc_complete(self) -> None:
        by_port = self._assert_xdc_pins_valid(I2S2_RGMII_XDC)
        txt = I2S2_RGMII_XDC.read_text(encoding="utf-8")
        expected_i2s2 = {
            "i2s2_tx_mclk": ("V9", "LVCMOS33"),
            "i2s2_tx_lrck": ("V8", "LVCMOS33"),
            "i2s2_tx_sclk": ("V7", "LVCMOS33"),
            "i2s2_tx_sdin": ("W7", "LVCMOS33"),
            "i2s2_rx_mclk": ("W9", "LVCMOS33"),
            "i2s2_rx_lrck": ("Y9", "LVCMOS33"),
            "i2s2_rx_sclk": ("Y8", "LVCMOS33"),
            "i2s2_rx_sdout": ("Y7", "LVCMOS33"),
        }
        expected_rgmii = {
            "eth_rxck": ("V13", "LVCMOS25"),
            "eth_rxctl": ("W10", "LVCMOS25"),
            "eth_rxd[0]": ("AB16", "LVCMOS25"),
            "eth_rxd[1]": ("AA15", "LVCMOS25"),
            "eth_rxd[2]": ("AB15", "LVCMOS25"),
            "eth_rxd[3]": ("AB11", "LVCMOS25"),
            "eth_txck": ("AA14", "LVCMOS25"),
            "eth_txctl": ("V10", "LVCMOS25"),
            "eth_txd[0]": ("Y12", "LVCMOS25"),
            "eth_txd[1]": ("W12", "LVCMOS25"),
            "eth_txd[2]": ("W11", "LVCMOS25"),
            "eth_txd[3]": ("Y11", "LVCMOS25"),
            "eth_mdc": ("AA16", "LVCMOS25"),
            "eth_mdio": ("Y16", "LVCMOS25"),
            "eth_int_b": ("Y14", "LVCMOS25"),
            "eth_pme_b": ("W14", "LVCMOS25"),
            "eth_rst_b": ("U7", "LVCMOS33"),
        }
        for port, exp in {**expected_i2s2, **expected_rgmii}.items():
            self.assertEqual(by_port.get(port), exp, f"Mismatch on {port}")
        self.assertIn("create_clock -name clk100 -period 10.000", txt)
        self.assertIn("create_clock -name eth_rxck -period 8.000", txt)
        self.assertIn("set_clock_groups -asynchronous", txt)
        # Commented alternate JA pins must match Digilent master XDC too.
        for pin in ("AB22", "AB21", "AB20", "AB18", "Y21", "AA21", "AA20", "AA18"):
            self.assertRegex(txt, rf"PACKAGE_PIN\s+{pin}\s+IOSTANDARD\s+LVCMOS33")


class TestVivadoTclScripts(unittest.TestCase):
    def test_transitive_rtl_dependencies_and_svf_audit(self) -> None:
        modules = _parse_sv_module_names(RTL_DIR)
        known = set(modules.keys())

        def closure(root_mod: str) -> set[str]:
            seen: set[str] = set()
            stack = [root_mod]
            while stack:
                cur = stack.pop()
                if cur in seen:
                    continue
                seen.add(cur)
                for child in _parse_sv_instantiations(modules[cur], known):
                    if child not in seen:
                        stack.append(child)
            return seen

        b1_closure = closure("gate_b1_m3a_wrapper")
        m3a_closure = closure("m3a_pilot_top")
        self.assertNotIn("svf_tpt_band", b1_closure)
        self.assertNotIn("svf_tpt_band", m3a_closure)

        b1_files = _collect_tcl_sv_files(BUILD_TCL.read_text(encoding="utf-8"))
        m3a_files = _collect_tcl_sv_files(SYNTH_TCL.read_text(encoding="utf-8"))
        self.assertEqual(set(b1_files), {f"{m}.sv" for m in b1_closure})
        self.assertEqual(set(m3a_files), {f"{m}.sv" for m in m3a_closure})
        for f in set(b1_files) | set(m3a_files):
            self.assertTrue((RTL_DIR / f).is_file(), f"Missing RTL file {f}")

    def test_build_gate_b1_tcl_gates_generics_and_order(self) -> None:
        txt = BUILD_TCL.read_text(encoding="utf-8")
        for req in (
            "report_cdc",
            "report_clock_interaction",
            "report_drc",
            "get_timing_paths -delay_type max",
            "get_timing_paths -delay_type min",
            "comp_luts.svh",
            "Slice LUTs",
            "Block RAM Tile",
            "DSPs",
            "WHS_ns=",
            "WNS_ns=",
            "exit 1",
        ):
            self.assertIn(req, txt)
        # Bitstream must be emitted AFTER timing, utilization, and DRC checks.
        self.assertLess(txt.index("report_drc"), txt.index("write_bitstream"))
        self.assertLess(txt.index("set overall_ok"), txt.index("write_bitstream"))
        # Generics match gate_b1_m3a_wrapper.sv parameters.
        rtl_params, _ = _parse_sv_module_header(RTL_DIR / "gate_b1_m3a_wrapper.sv")
        m_gen = re.search(r"set generics \[list (.*?)\]", txt, flags=re.DOTALL)
        self.assertIsNotNone(m_gen)
        gen_names = set(re.findall(r"\b([A-Z][A-Z0-9_]*)=", m_gen.group(1)))
        self.assertTrue(gen_names.issubset(rtl_params), f"Unknown generics: {gen_names - rtl_params}")
        # Check utilization row regex matches both 4-column and 5-column (Prohibited) Vivado tables.
        util_regexes = re.findall(r"parse_util_row \$util_txt \{([^}]+)\}", txt)
        self.assertEqual(len(util_regexes), 4)
        sample_4col = "\n".join([
            "| Slice LUTs* | 1234 | 0 | 134600 | 0.92 |",
            "| Slice Registers | 567 | 0 | 269200 | 0.21 |",
            "| Block RAM Tile | 4 | 0 | 365 | 1.10 |",
            "| DSPs | 16 | 0 | 740 | 2.16 |",
        ])
        for pat, sample_txt in zip(util_regexes, (sample_4col, sample_4col, sample_4col, sample_4col)):
            self.assertTrue(re.search(pat, sample_txt, flags=re.MULTILINE), f"4-col mismatch: {pat}")
            self.assertTrue(re.search(pat, SAMPLE_UTIL_PASS, flags=re.MULTILINE), f"5-col mismatch: {pat}")

    def test_synth_m3a_tcl_gates_and_wrapper_ports(self) -> None:
        txt = SYNTH_TCL.read_text(encoding="utf-8")
        for req in (
            "report_cdc",
            "report_clock_interaction",
            "report_drc",
            "get_timing_paths -delay_type max",
            "get_timing_paths -delay_type min",
            "comp_luts.svh",
            "WHS_ns=",
            "exit 1",
            "STRICT",
        ):
            self.assertIn(req, txt)
        # Ensure stray backslash continuation bug in generated SV instantiation is gone.
        self.assertNotIn(", \\\\", txt)
        self.assertNotIn("merge PR #32", txt)
        # Ensure generated wrapper binds every port of m3a_pilot_top.
        _p, m3a_ports = _parse_sv_module_header(RTL_DIR / "m3a_pilot_top.sv")
        base_m3a_ports = {p.split("[")[0] for p in m3a_ports}
        wrap_section = txt[txt.index("m3a_pilot_top #(") : txt.index("assign led")]
        bound_ports = set(re.findall(r"\.([a-z][a-z0-9_]*)\s*\(", wrap_section))
        # Exclude module parameters inside #( ... ).
        rtl_params, _ = _parse_sv_module_header(RTL_DIR / "m3a_pilot_top.sv")
        bound_ports -= rtl_params
        self.assertEqual(bound_ports, base_m3a_ports)


class TestRunGateB1Hw(unittest.TestCase):
    def test_load_fpga_params_zero_fallback(self) -> None:
        p = hw.load_fpga_params()
        self.assertEqual(p.fallback_count, 0)
        self.assertEqual(p.board_id, "nexysVideo")
        self.assertEqual(p.dsp48e1_avail, 740)
        self.assertEqual(p.bram36_avail, 365)
        self.assertEqual(p.luts_avail, 134600)
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(FileNotFoundError):
                hw.load_fpga_params(Path(td) / "missing.yaml")

    def test_report_parsers_pass_and_fail(self) -> None:
        params = hw.load_fpga_params()
        t_ok = hw.parse_timing_report(SAMPLE_TIMING_PASS)
        self.assertAlmostEqual(t_ok.wns_ns, 1.245)
        self.assertAlmostEqual(t_ok.whs_ns, 0.068)
        u_ok = hw.parse_utilization_report(SAMPLE_UTIL_PASS, params)
        self.assertEqual(u_ok.lut_used, 4120)
        self.assertEqual(u_ok.ff_used, 2890)
        self.assertEqual(u_ok.dsp_used, 24)
        self.assertEqual(u_ok.bram36_used, 12.0)
        d_ok = hw.parse_drc_report(SAMPLE_DRC_PASS)
        self.assertEqual((d_ok.errors, d_ok.critical_warnings), (0, 0))
        ev_ok = hw.evaluate_vivado_gates(t_ok, u_ok, d_ok)
        self.assertTrue(ev_ok.passed, ev_ok.failures)

        # WNS < 0, WHS < 0, LUT/DSP/BRAM ceiling, DRC error/critical warning
        self.assertFalse(hw.evaluate_vivado_gates(hw.parse_timing_report(SAMPLE_TIMING_FAIL_WNS), u_ok, d_ok).passed)
        self.assertFalse(hw.evaluate_vivado_gates(hw.parse_timing_report(SAMPLE_TIMING_FAIL_WHS), u_ok, d_ok).passed)
        self.assertFalse(hw.evaluate_vivado_gates(t_ok, u_ok, d_ok, max_lut_pct=2.0).passed)
        self.assertFalse(hw.evaluate_vivado_gates(t_ok, u_ok, d_ok, max_dsp_pct=2.0).passed)
        self.assertFalse(hw.evaluate_vivado_gates(t_ok, u_ok, d_ok, max_bram_pct=2.0).passed)
        self.assertFalse(hw.evaluate_vivado_gates(t_ok, u_ok, hw.parse_drc_report(SAMPLE_DRC_ERR)).passed)
        self.assertFalse(hw.evaluate_vivado_gates(t_ok, u_ok, hw.parse_drc_report(SAMPLE_DRC_CRIT)).passed)

        # Malformed/missing reports must raise ReportParseError
        for bad in ("", "no table here", SAMPLE_TIMING_PASS.replace("1.245", "inf")):
            with self.assertRaises(hw.ReportParseError):
                hw.parse_timing_report(bad)
        with self.assertRaises(hw.ReportParseError):
            hw.parse_utilization_report("| Slice LUTs | 10 | 0 | 100 | 10.0 |", params)
        with self.assertRaises(hw.ReportParseError):
            hw.parse_drc_report("empty report")

    def test_idcode_and_capture_parsing(self) -> None:
        self.assertEqual(hw.parse_idcode(SAMPLE_DETECT_OK), "0x13631093")
        cap_ok = hw.parse_capture_output(SAMPLE_CAPTURE_PASS)
        self.assertTrue(cap_ok.passed)
        self.assertEqual(cap_ok.vector_count, 128)
        self.assertEqual(cap_ok.mismatches, 0)
        cap_fail = hw.parse_capture_output(SAMPLE_CAPTURE_FAIL)
        self.assertFalse(cap_fail.passed)
        self.assertEqual(cap_fail.mismatches, 3)
        with self.assertRaises(hw.ReportParseError):
            hw.parse_capture_output("no verdict line")

    def test_dry_run_executes_nothing_and_marks_pending(self) -> None:
        calls: list[Sequence[str]] = []

        def fake_runner(cmd: Sequence[str], _cwd: Path) -> hw.CmdResult:
            calls.append(cmd)
            return hw.CmdResult(0)

        with tempfile.TemporaryDirectory() as td:
            report_path = Path(td) / "dry.md"
            buf = io.StringIO()
            args = hw.build_arg_parser().parse_args(
                ["--dry-run", "--date", "2026-12-25", "--report", str(report_path)]
            )
            rc = hw.run_bringup(args, runner=fake_runner, stream=buf)
            self.assertEqual(rc, 0)
            self.assertEqual(calls, [])
            out = buf.getvalue()
            self.assertIn("GATE_B1_HW: DRY_RUN", out)
            self.assertIn("build_gate_b1.tcl", out)
            self.assertIn("openFPGALoader -b nexysVideo", out)
            self.assertIn("gate_b1_capture.py", out)
            md = report_path.read_text(encoding="utf-8")
            self.assertIn("DRY_RUN", md)
            self.assertIn("PENDING_MEASUREMENT", md)
            self.assertNotIn("`PASS", md)

    def test_mocked_end_to_end_pass_and_template_headings(self) -> None:
        template_headings = [
            ln for ln in TEMPLATE_MD.read_text(encoding="utf-8").splitlines() if ln.startswith("## ")
        ]
        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td) / "syn_b1"
            report_path = Path(td) / "GATE-B1-m3a_pilot_top-2026-12-25.md"
            calls: list[list[str]] = []

            def fake_runner(cmd: Sequence[str], _cwd: Path) -> hw.CmdResult:
                calls.append(list(cmd))
                if cmd[0] == "vivado":
                    _write_sample_reports(out_dir)
                    return hw.CmdResult(0)
                if cmd[0] == "openFPGALoader" and "--detect" in cmd:
                    return hw.CmdResult(0, stdout=SAMPLE_DETECT_OK)
                if cmd[0] == "openFPGALoader":
                    return hw.CmdResult(0, stdout="Done\n")
                return hw.CmdResult(0, stdout=SAMPLE_CAPTURE_PASS)

            args = hw.build_arg_parser().parse_args(
                [
                    "--port",
                    "COM7",
                    "--out-dir",
                    str(out_dir),
                    "--report",
                    str(report_path),
                    "--date",
                    "2026-12-25",
                ]
            )
            rc = hw.run_bringup(args, runner=fake_runner, stream=io.StringIO())
            self.assertEqual(rc, 0)
            self.assertEqual(len(calls), 4)
            md = report_path.read_text(encoding="utf-8")
            for h in template_headings:
                self.assertIn(h, md)
            self.assertIn("0x13631093", md)
            self.assertIn("WNS=1.245 ns", md)
            self.assertIn("WHS=0.068 ns", md)
            self.assertIn("128", md)
            self.assertIn("PASS (timing, utilization, DRC, and 0-mismatch hardware capture)", md)
            self.assertNotIn("`PENDING", md)

    def test_mocked_failures_abort_before_flash_and_capture_fail_returns_1(self) -> None:
        # 1. Vivado timing failure (WNS < 0) stops before openFPGALoader / capture.
        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td) / "syn_b1"
            report_path = Path(td) / "fail_wns.md"
            calls: list[list[str]] = []

            def fake_runner(cmd: Sequence[str], _cwd: Path) -> hw.CmdResult:
                calls.append(list(cmd))
                _write_sample_reports(out_dir, timing=SAMPLE_TIMING_FAIL_WNS)
                return hw.CmdResult(0)

            args = hw.build_arg_parser().parse_args(
                ["--port", "COM7", "--out-dir", str(out_dir), "--report", str(report_path), "--date", "2026-12-25"]
            )
            rc = hw.run_bringup(args, runner=fake_runner, stream=io.StringIO())
            self.assertEqual(rc, 1)
            self.assertEqual(len(calls), 1)
            self.assertIn("FAIL (WNS=-0.312 ns < 0)", report_path.read_text(encoding="utf-8"))

        # 2. Vivado non-zero exit stops immediately.
        with tempfile.TemporaryDirectory() as td:
            calls = []

            def fake_runner(cmd: Sequence[str], _cwd: Path) -> hw.CmdResult:
                calls.append(list(cmd))
                return hw.CmdResult(1, stderr="synth failed")

            args = hw.build_arg_parser().parse_args(
                ["--port", "COM7", "--out-dir", str(Path(td) / "syn_b1"), "--report", str(Path(td) / "r.md")]
            )
            self.assertEqual(hw.run_bringup(args, runner=fake_runner, stream=io.StringIO()), 1)
            self.assertEqual(len(calls), 1)

        # 3. Capture mismatch fails with exit code 1 and records FAIL in report.
        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td) / "syn_b1"
            report_path = Path(td) / "fail_cap.md"
            _write_sample_reports(out_dir)

            def fake_runner(cmd: Sequence[str], _cwd: Path) -> hw.CmdResult:
                if cmd[0] == "openFPGALoader" and "--detect" in cmd:
                    return hw.CmdResult(0, stdout=SAMPLE_DETECT_OK)
                if cmd[0] == "openFPGALoader":
                    return hw.CmdResult(0)
                return hw.CmdResult(1, stdout=SAMPLE_CAPTURE_FAIL)

            args = hw.build_arg_parser().parse_args(
                [
                    "--port",
                    "COM7",
                    "--skip-vivado",
                    "--out-dir",
                    str(out_dir),
                    "--report",
                    str(report_path),
                    "--date",
                    "2026-12-25",
                ]
            )
            rc = hw.run_bringup(args, runner=fake_runner, stream=io.StringIO())
            self.assertEqual(rc, 1)
            md = report_path.read_text(encoding="utf-8")
            self.assertIn("`3`", md)
            self.assertIn("FAIL (capture rc=1 mismatches=3)", md)


if __name__ == "__main__":
    unittest.main()
