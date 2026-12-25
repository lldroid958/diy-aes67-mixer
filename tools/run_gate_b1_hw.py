#!/usr/bin/env python3
"""End-to-end Gate B1 hardware bring-up CLI for Digilent Nexys Video (ECO-001).

Pipeline:
  1. Load XC7A200T ceilings and board ID from params/fpga_and_latency.yaml (zero fallbacks)
  2. Vivado batch build (fpga/syn/build_gate_b1.tcl)
  3. Parse Vivado timing (WNS/WHS), utilization (LUT/FF/DSP48E1/BRAM36), and DRC reports
  4. openFPGALoader detect (IDCODE) and bitstream flash
  5. tools/gate_b1_capture.py UART capture vs frozen golden (0 bit mismatches required)
  6. Generate dated Markdown report matching reports/GATE-B1-template.md
"""
from __future__ import annotations

import argparse
import datetime as dt
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PARAMS_PATH = REPO_ROOT / "params" / "fpga_and_latency.yaml"
DEFAULT_TCL_PATH = REPO_ROOT / "fpga" / "syn" / "build_gate_b1.tcl"
DEFAULT_XDC_PATH = REPO_ROOT / "fpga" / "constraints" / "nexys_video_gate_b1.xdc"
DEFAULT_CAPTURE_SCRIPT = REPO_ROOT / "tools" / "gate_b1_capture.py"

# ASSUMPTION: AMD/Xilinx DS180 Table 1 (33,650 slices x 4 LUTs = 134,600 Slice LUTs);
# params/fpga_and_latency.yaml currently records dsp48e1 and bram36 for xc7a200t_available only.
XC7A200T_LUTS_DS180 = 134600

M3A_LATENCY_SAMPLES = 3
DEFAULT_MAX_UTIL_PCT = 80.0  # ECO-001 D2 re-open trigger policy


class ReportParseError(ValueError):
    """Raised when a required Vivado/tool report is missing or cannot be parsed."""


class BringUpError(RuntimeError):
    """Raised when a bring-up stage fails."""


@dataclass(frozen=True)
class CmdResult:
    returncode: int
    stdout: str = ""
    stderr: str = ""


RunnerFn = Callable[[Sequence[str], Path], CmdResult]


@dataclass(frozen=True)
class FpgaParams:
    board_id: str
    dsp48e1_avail: int
    bram36_avail: int
    luts_avail: int
    fallback_count: int


@dataclass(frozen=True)
class TimingSummary:
    wns_ns: float
    whs_ns: float


@dataclass(frozen=True)
class UtilizationSummary:
    lut_used: int
    lut_avail: int
    lut_pct: float
    ff_used: int
    dsp_used: int
    dsp_avail: int
    dsp_pct: float
    bram36_used: float
    bram36_avail: float
    bram36_pct: float


@dataclass(frozen=True)
class DrcSummary:
    errors: int
    critical_warnings: int
    warnings: int


@dataclass(frozen=True)
class GateEvaluation:
    passed: bool
    timing: TimingSummary
    utilization: UtilizationSummary
    drc: DrcSummary
    failures: tuple[str, ...]


@dataclass(frozen=True)
class CaptureSummary:
    passed: bool
    vector_count: int
    mismatches: int
    raw_verdict: str


def _require_key(mapping: Any, key: str, ctx: str) -> Any:
    if not isinstance(mapping, dict) or key not in mapping or mapping[key] is None:
        raise KeyError(f"Missing required parameter '{ctx}.{key}'")
    return mapping[key]


def load_fpga_params(params_path: Path | None = None) -> FpgaParams:
    """Load XC7A200T board ID and resource totals with zero silent fallbacks."""
    path = Path(params_path) if params_path is not None else DEFAULT_PARAMS_PATH
    if not path.is_file():
        raise FileNotFoundError(f"Missing params file: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    fpga = _require_key(data, "fpga", "params")
    board_id = str(_require_key(fpga, "openfpgaloader_board_id", "fpga"))
    avail = _require_key(fpga, "xc7a200t_available", "fpga")
    dsp48e1_avail = int(_require_key(avail, "dsp48e1", "fpga.xc7a200t_available"))
    bram36_avail = int(_require_key(avail, "bram36", "fpga.xc7a200t_available"))
    if dsp48e1_avail <= 0 or bram36_avail <= 0:
        raise ValueError("Device resource totals must be positive")
    return FpgaParams(
        board_id=board_id,
        dsp48e1_avail=dsp48e1_avail,
        bram36_avail=bram36_avail,
        luts_avail=XC7A200T_LUTS_DS180,
        fallback_count=0,
    )


def _default_runner(cmd: Sequence[str], cwd: Path) -> CmdResult:
    proc = subprocess.run(
        list(cmd),
        cwd=str(cwd),
        capture_output=True,
        text=True,
        check=False,
    )
    return CmdResult(returncode=proc.returncode, stdout=proc.stdout, stderr=proc.stderr)


def parse_timing_report(text: str) -> TimingSummary:
    """Parse WNS(ns) and WHS(ns) from Vivado report_timing_summary output."""
    lines = text.splitlines()
    for idx, line in enumerate(lines):
        if "WNS(ns)" in line and "WHS(ns)" in line:
            headers = re.split(r"\s{2,}", line.strip())
            try:
                wns_col = headers.index("WNS(ns)")
                whs_col = headers.index("WHS(ns)")
            except ValueError as exc:
                raise ReportParseError("Malformed Design Timing Summary header") from exc
            for cand in lines[idx + 1 : idx + 6]:
                stripped = cand.strip()
                if not stripped or set(stripped) <= {"-", " ", "\t"}:
                    continue
                cols = stripped.split()
                if len(cols) != len(headers):
                    raise ReportParseError(
                        f"Timing summary column mismatch: header={len(headers)} data={len(cols)}"
                    )
                wns_tok, whs_tok = cols[wns_col], cols[whs_col]
                try:
                    wns = float(wns_tok)
                    whs = float(whs_tok)
                except ValueError as exc:
                    raise ReportParseError(
                        f"Non-numeric WNS/WHS in timing summary: {wns_tok!r}, {whs_tok!r}"
                    ) from exc
                if wns != wns or whs != whs or abs(wns) == float("inf") or abs(whs) == float("inf"):
                    raise ReportParseError(
                        f"Unconstrained or invalid WNS/WHS slack: {wns_tok!r}, {whs_tok!r}"
                    )
                return TimingSummary(wns_ns=wns, whs_ns=whs)
            break
    raise ReportParseError("Could not locate WNS(ns)/WHS(ns) table in timing report")


def _extract_util_used(text: str, row_regex: str, label: str) -> float:
    for line in text.splitlines():
        m = re.match(row_regex, line)
        if m:
            raw = m.group(1).replace(",", "").strip()
            try:
                return float(raw)
            except ValueError as exc:
                raise ReportParseError(f"Non-numeric {label} value: {raw!r}") from exc
    raise ReportParseError(f"Missing '{label}' row in utilization report")


def parse_utilization_report(text: str, params: FpgaParams) -> UtilizationSummary:
    """Parse Slice LUTs, Slice Registers, DSP48E1, and Block RAM Tile from report_utilization."""
    lut_used = int(round(_extract_util_used(text, r"^\|\s*Slice LUTs\*?\s*\|\s*([0-9,.]+)\s*\|", "Slice LUTs")))
    ff_used = int(round(_extract_util_used(text, r"^\|\s*Slice Registers\s*\|\s*([0-9,.]+)\s*\|", "Slice Registers")))
    bram_used = _extract_util_used(text, r"^\|\s*Block RAM Tile\s*\|\s*([0-9,.]+)\s*\|", "Block RAM Tile")
    dsp_used = int(round(_extract_util_used(text, r"^\|\s*DSPs\s*\|\s*([0-9,.]+)\s*\|", "DSPs")))
    return UtilizationSummary(
        lut_used=lut_used,
        lut_avail=params.luts_avail,
        lut_pct=round(100.0 * lut_used / params.luts_avail, 2),
        ff_used=ff_used,
        dsp_used=dsp_used,
        dsp_avail=params.dsp48e1_avail,
        dsp_pct=round(100.0 * dsp_used / params.dsp48e1_avail, 2),
        bram36_used=bram_used,
        bram36_avail=float(params.bram36_avail),
        bram36_pct=round(100.0 * bram_used / float(params.bram36_avail), 2),
    )


def parse_drc_report(text: str) -> DrcSummary:
    """Parse DRC severity counts from Vivado report_drc output."""
    if "report_drc" not in text and "DRC" not in text and "Violation" not in text:
        raise ReportParseError("Unrecognized DRC report format")

    # Prefer the Ruledeck/Summary table counts when present.
    errors: int | None = None
    crit: int | None = None
    warn: int | None = None

    table_match = re.search(
        r"\|\s*Ruledeck\s*\|\s*Errors\s*\|\s*Critical Warnings\s*\|\s*Warnings\s*\|\s*Advisories\s*\|",
        text,
    )
    if table_match:
        for line in text[table_match.end() :].splitlines():
            m = re.match(
                r"^\|\s*[A-Za-z0-9_.-]+\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|",
                line,
            )
            if m:
                errors = int(m.group(1))
                crit = int(m.group(2))
                warn = int(m.group(3))
                break

    if errors is None or crit is None:
        m_no_viol = re.search(r"No violations found|0 Violations", text, re.IGNORECASE)
        if m_no_viol:
            return DrcSummary(errors=0, critical_warnings=0, warnings=0)
        errors = len(re.findall(r"^\s*Severity:\s*Error\b", text, re.MULTILINE | re.IGNORECASE))
        crit = len(re.findall(r"^\s*Severity:\s*Critical Warning\b", text, re.MULTILINE | re.IGNORECASE))
        warn = len(re.findall(r"^\s*Severity:\s*Warning\b", text, re.MULTILINE | re.IGNORECASE))
        if errors == 0 and crit == 0 and warn == 0:
            # Guard against empty/truncated text sneaking past as zero errors.
            if not re.search(r"2\.?\s*REPORT DETAILS|Violations found", text, re.IGNORECASE):
                raise ReportParseError("Could not determine DRC violation counts from report")

    return DrcSummary(errors=errors, critical_warnings=crit, warnings=warn or 0)


def evaluate_vivado_gates(
    timing: TimingSummary,
    utilization: UtilizationSummary,
    drc: DrcSummary,
    *,
    max_lut_pct: float = DEFAULT_MAX_UTIL_PCT,
    max_dsp_pct: float = DEFAULT_MAX_UTIL_PCT,
    max_bram_pct: float = DEFAULT_MAX_UTIL_PCT,
) -> GateEvaluation:
    """Evaluate WNS/WHS timing, LUT/DSP/BRAM utilization, and DRC sign-off gates."""
    failures: list[str] = []
    if timing.wns_ns < 0.0:
        failures.append(f"WNS={timing.wns_ns:.3f} ns < 0")
    if timing.whs_ns < 0.0:
        failures.append(f"WHS={timing.whs_ns:.3f} ns < 0")
    if utilization.lut_pct > max_lut_pct:
        failures.append(f"LUT={utilization.lut_pct:.2f}% > {max_lut_pct:.2f}%")
    if utilization.dsp_pct > max_dsp_pct:
        failures.append(f"DSP48E1={utilization.dsp_pct:.2f}% > {max_dsp_pct:.2f}%")
    if utilization.bram36_pct > max_bram_pct:
        failures.append(f"BRAM36={utilization.bram36_pct:.2f}% > {max_bram_pct:.2f}%")
    if drc.errors > 0:
        failures.append(f"DRC errors={drc.errors}")
    if drc.critical_warnings > 0:
        failures.append(f"DRC critical_warnings={drc.critical_warnings}")
    return GateEvaluation(
        passed=not failures,
        timing=timing,
        utilization=utilization,
        drc=drc,
        failures=tuple(failures),
    )


def parse_idcode(output: str) -> str:
    """Extract FPGA JTAG IDCODE from openFPGALoader --detect output."""
    m = re.search(r"idcode\s*[:=]?\s*(0x[0-9a-fA-F]+)", output, re.IGNORECASE)
    if m:
        return m.group(1)
    return "UNKNOWN"


def parse_capture_output(output: str) -> CaptureSummary:
    """Parse summary line and total frame count from tools/gate_b1_capture.py output."""
    frame_counts = [int(x) for x in re.findall(r"COMPARE:\s*(\d+)\s*frames", output)]
    verdict_match = re.search(
        r"GATE_B1_CAPTURE:\s*(PASS|FAIL)\s*\((\d+)\s*total\s*mismatches\)",
        output,
    )
    if not verdict_match:
        raise ReportParseError("Missing GATE_B1_CAPTURE verdict line in capture output")
    raw_verdict = verdict_match.group(1)
    mismatches = int(verdict_match.group(2))
    vector_count = sum(frame_counts)
    passed = raw_verdict == "PASS" and mismatches == 0 and vector_count > 0
    return CaptureSummary(
        passed=passed,
        vector_count=vector_count,
        mismatches=mismatches,
        raw_verdict=raw_verdict,
    )


def render_gate_b1_report(
    *,
    module: str,
    fs_hz: int,
    date_str: str,
    idcode: str | None = None,
    evaluation: GateEvaluation | None = None,
    capture: CaptureSummary | None = None,
    dry_run: bool = False,
    failure_note: str | None = None,
) -> str:
    """Render a dated Gate B1 report matching reports/GATE-B1-template.md."""
    idcode_field = f"`{idcode}`" if idcode else "`PENDING`"
    if evaluation is not None:
        timing_field = (
            f"`WNS={evaluation.timing.wns_ns:.3f} ns`, "
            f"`WHS={evaluation.timing.whs_ns:.3f} ns` @ `100.000 MHz`"
        )
        u = evaluation.utilization
        util_field = (
            f"`LUT={u.lut_used}/{u.lut_avail} ({u.lut_pct:.2f}%)` / "
            f"`FF={u.ff_used}` / "
            f"`DSP48E1={u.dsp_used}/{u.dsp_avail} ({u.dsp_pct:.2f}%)` / "
            f"`BRAM36={u.bram36_used:g}/{int(u.bram36_avail)} ({u.bram36_pct:.2f}%)`"
        )
        drc_field = f"`errors={evaluation.drc.errors}`, `critical_warnings={evaluation.drc.critical_warnings}`"
    else:
        timing_field = "`PENDING_MEASUREMENT`"
        util_field = "`PENDING_MEASUREMENT`"
        drc_field = "`PENDING_MEASUREMENT`"

    if capture is not None:
        vec_field = f"`{capture.vector_count}`"
        mism_field = f"`{capture.mismatches}`"
        lat_field = f"`{M3A_LATENCY_SAMPLES}` samples (EQ=1 + COMP=1 + CROSSBAR=1)"
    else:
        vec_field = "`PENDING`"
        mism_field = "`PENDING`"
        lat_field = f"`{M3A_LATENCY_SAMPLES}` samples (declared; unmeasured)" if dry_run else "`PENDING`"

    if dry_run:
        disposition = "DRY_RUN (no hardware or Vivado executed; PENDING_MEASUREMENT)"
    elif failure_note:
        disposition = f"FAIL ({failure_note})"
    elif evaluation is not None and not evaluation.passed:
        disposition = "FAIL (" + "; ".join(evaluation.failures) + ")"
    elif capture is not None and not capture.passed:
        disposition = f"FAIL (capture mismatches={capture.mismatches})"
    elif evaluation is not None and capture is not None and evaluation.passed and capture.passed:
        disposition = "PASS (timing, utilization, DRC, and 0-mismatch hardware capture)"
    else:
        disposition = "PENDING"

    lines = [
        f"# GATE-B1 — `{module}` Hardware Pattern-RAM Capture Report",
        "",
        "- **Board:** Digilent Nexys Video (`XC7A200T-1SBG484C`), `openFPGALoader -b nexysVideo` (`ECO-001`)",
        "- **Constraints:** `fpga/constraints/nexys_video_gate_b1.xdc`",
        f"- **Module / Sample Rate:** `{module}` / `{fs_hz} Hz`",
        f"- **Oracle:** `fpga/golden/` (`svf_tpt`, `compressor`, `tdm_crossbar`; bit-exact `0` mismatches required, `docs/13` Tier-1)",
        f"- **Date:** `{date_str}`",
        "",
        "## 1. JTAG & Bitstream Load",
        f"- `openFPGALoader -b nexysVideo --detect`: {idcode_field} (IDCODE)",
        f"- Vivado post-route timing (`WNS` / `WHS` @ `100 MHz`): {timing_field}",
        f"- Utilization (`LUT` / `FF` / `DSP48E1` / `BRAM36`): {util_field}",
        f"- Vivado DRC: {drc_field}",
        "",
        "## 2. Pattern-RAM Capture vs. Golden (`0` Tolerance)",
        f"- Vector count: {vec_field}",
        f"- Bit mismatches vs. golden: {mism_field} (gate: `0`)",
        f"- Declared sample-index latency: {lat_field}",
        "",
        "## 3. Disposition",
        f"- **Gate B1:** `{disposition}`",
        "",
    ]
    return "\n".join(lines)


def _write_report_if_requested(report_path: Path | None, content: str) -> None:
    if report_path is None:
        return
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(content, encoding="utf-8")


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="End-to-end Gate B1 Nexys Video hardware bring-up runner (ECO-001)."
    )
    ap.add_argument("--dry-run", action="store_true", help="Print commands without running tools/hardware")
    ap.add_argument("--module", default="m3a_pilot_top")
    ap.add_argument("--port", default=None, help="FT2232H UART serial port (required unless --dry-run)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--fs", type=int, default=48000, choices=[48000, 96000])
    ap.add_argument("--frames", type=int, default=64)
    ap.add_argument("--vector-set", choices=["identity", "active", "all"], default="all")
    ap.add_argument("--nc", type=int, default=4)
    ap.add_argument("--ns", type=int, default=4)
    ap.add_argument("--nd", type=int, default=4)
    ap.add_argument("--depth", type=int, default=256)
    ap.add_argument("--ramp", type=int, default=None)
    ap.add_argument("--seq-band", type=int, default=1)
    ap.add_argument("--seq-mac", type=int, default=1)
    ap.add_argument("--max-lut-pct", type=float, default=DEFAULT_MAX_UTIL_PCT)
    ap.add_argument("--max-dsp-pct", type=float, default=DEFAULT_MAX_UTIL_PCT)
    ap.add_argument("--max-bram-pct", type=float, default=DEFAULT_MAX_UTIL_PCT)
    ap.add_argument("--vivado-bin", default="vivado")
    ap.add_argument("--openfpgaloader-bin", default="openFPGALoader")
    ap.add_argument("--out-dir", type=Path, default=REPO_ROOT / "build" / "syn_b1")
    ap.add_argument("--report", type=Path, default=None)
    ap.add_argument("--params", type=Path, default=DEFAULT_PARAMS_PATH)
    ap.add_argument("--skip-vivado", action="store_true")
    ap.add_argument("--skip-flash", action="store_true")
    ap.add_argument("--date", default=None, help="ISO date override (YYYY-MM-DD)")
    return ap


def run_bringup(
    args: argparse.Namespace,
    *,
    repo_root: Path = REPO_ROOT,
    runner: RunnerFn = _default_runner,
    stream=sys.stdout,
) -> int:
    """Execute the Gate B1 hardware bring-up pipeline and return process exit code."""
    params = load_fpga_params(args.params)
    ramp = args.ramp if args.ramp is not None else (96 if args.fs == 48000 else 192)
    date_str = args.date or dt.date.today().isoformat()
    out_dir = Path(args.out_dir)
    if not out_dir.is_absolute():
        out_dir = repo_root / out_dir

    bit_path = out_dir / "gate_b1_m3a.bit"
    timing_rpt = out_dir / "gate_b1_timing.rpt"
    util_rpt = out_dir / "gate_b1_utilization.rpt"
    drc_rpt = out_dir / "gate_b1_drc.rpt"
    tcl_path = repo_root / "fpga" / "syn" / "build_gate_b1.tcl"
    capture_script = repo_root / "tools" / "gate_b1_capture.py"

    report_path = args.report
    if report_path is None and not args.dry_run:
        report_path = repo_root / "reports" / f"GATE-B1-{args.module}-{date_str}.md"

    vivado_cmd = [
        args.vivado_bin,
        "-mode",
        "batch",
        "-source",
        str(tcl_path),
        "-tclargs",
        str(args.nc),
        str(args.ns),
        str(args.nd),
        str(args.depth),
        str(args.fs),
        str(ramp),
        str(args.seq_band),
        str(args.seq_mac),
        str(args.max_lut_pct),
        str(args.max_dsp_pct),
        str(args.max_bram_pct),
    ]
    detect_cmd = [args.openfpgaloader_bin, "-b", params.board_id, "--detect"]
    flash_cmd = [args.openfpgaloader_bin, "-b", params.board_id, str(bit_path)]
    port_arg = args.port or "<UART_PORT>"
    capture_cmd = [
        sys.executable,
        str(capture_script),
        "--port",
        port_arg,
        "--baud",
        str(args.baud),
        "--fs",
        str(args.fs),
        "--frames",
        str(args.frames),
        "--vector-set",
        args.vector_set,
        "--nc",
        str(args.nc),
        "--ns",
        str(args.ns),
        "--nd",
        str(args.nd),
        "--depth",
        str(args.depth),
        "--ramp",
        str(ramp),
    ]

    if args.dry_run:
        print("GATE_B1_HW: DRY_RUN", file=stream)
        print(f"  board_id={params.board_id} params_fallbacks={params.fallback_count}", file=stream)
        if not args.skip_vivado:
            print("  [1/4] " + " ".join(vivado_cmd), file=stream)
        print("  [2/4] parse reports: " + f"{timing_rpt}, {util_rpt}, {drc_rpt}", file=stream)
        if not args.skip_flash:
            print("  [3/4] " + " ".join(detect_cmd), file=stream)
            print("  [3/4] " + " ".join(flash_cmd), file=stream)
        print("  [4/4] " + " ".join(capture_cmd), file=stream)
        md = render_gate_b1_report(
            module=args.module,
            fs_hz=args.fs,
            date_str=date_str,
            dry_run=True,
        )
        _write_report_if_requested(report_path, md)
        if report_path is not None:
            print(f"  report: {report_path}", file=stream)
        return 0

    if not args.port:
        print("ERROR: --port is required unless --dry-run is set", file=stream)
        return 2

    evaluation: GateEvaluation | None = None
    idcode: str | None = None
    capture: CaptureSummary | None = None

    # Stage 1: Vivado batch build
    if not args.skip_vivado:
        print(f"[1/4] Running Vivado batch build ({tcl_path.name})...", file=stream)
        res = runner(vivado_cmd, repo_root)
        if res.returncode != 0:
            msg = f"Vivado build failed (rc={res.returncode})"
            print(f"ERROR: {msg}", file=stream)
            _write_report_if_requested(
                report_path,
                render_gate_b1_report(
                    module=args.module, fs_hz=args.fs, date_str=date_str, failure_note=msg
                ),
            )
            return 1

    # Stage 2: Parse Vivado reports & evaluate sign-off gates
    try:
        for req_path in (timing_rpt, util_rpt, drc_rpt):
            if not req_path.is_file():
                raise ReportParseError(f"Missing required Vivado report: {req_path}")
        timing = parse_timing_report(timing_rpt.read_text(encoding="utf-8", errors="replace"))
        utilization = parse_utilization_report(
            util_rpt.read_text(encoding="utf-8", errors="replace"), params
        )
        drc = parse_drc_report(drc_rpt.read_text(encoding="utf-8", errors="replace"))
        evaluation = evaluate_vivado_gates(
            timing,
            utilization,
            drc,
            max_lut_pct=args.max_lut_pct,
            max_dsp_pct=args.max_dsp_pct,
            max_bram_pct=args.max_bram_pct,
        )
    except ReportParseError as exc:
        msg = f"Vivado report parse error: {exc}"
        print(f"ERROR: {msg}", file=stream)
        _write_report_if_requested(
            report_path,
            render_gate_b1_report(
                module=args.module, fs_hz=args.fs, date_str=date_str, failure_note=msg
            ),
        )
        return 1

    if not evaluation.passed:
        msg = "; ".join(evaluation.failures)
        print(f"ERROR: Vivado sign-off gates failed: {msg}", file=stream)
        _write_report_if_requested(
            report_path,
            render_gate_b1_report(
                module=args.module,
                fs_hz=args.fs,
                date_str=date_str,
                evaluation=evaluation,
                failure_note=msg,
            ),
        )
        return 1

    # Stage 3: openFPGALoader detect & flash
    if not args.skip_flash:
        print(f"[3/4] Detecting {params.board_id} via openFPGALoader...", file=stream)
        det = runner(detect_cmd, repo_root)
        if det.returncode != 0:
            msg = f"openFPGALoader --detect failed (rc={det.returncode})"
            print(f"ERROR: {msg}", file=stream)
            _write_report_if_requested(
                report_path,
                render_gate_b1_report(
                    module=args.module,
                    fs_hz=args.fs,
                    date_str=date_str,
                    evaluation=evaluation,
                    failure_note=msg,
                ),
            )
            return 1
        idcode = parse_idcode(det.stdout + "\n" + det.stderr)

        if not bit_path.is_file():
            msg = f"Missing bitstream: {bit_path}"
            print(f"ERROR: {msg}", file=stream)
            _write_report_if_requested(
                report_path,
                render_gate_b1_report(
                    module=args.module,
                    fs_hz=args.fs,
                    date_str=date_str,
                    idcode=idcode,
                    evaluation=evaluation,
                    failure_note=msg,
                ),
            )
            return 1

        print(f"[3/4] Flashing {bit_path}...", file=stream)
        fl = runner(flash_cmd, repo_root)
        if fl.returncode != 0:
            msg = f"openFPGALoader flash failed (rc={fl.returncode})"
            print(f"ERROR: {msg}", file=stream)
            _write_report_if_requested(
                report_path,
                render_gate_b1_report(
                    module=args.module,
                    fs_hz=args.fs,
                    date_str=date_str,
                    idcode=idcode,
                    evaluation=evaluation,
                    failure_note=msg,
                ),
            )
            return 1

    # Stage 4: UART pattern-RAM capture vs frozen golden
    print(f"[4/4] Running UART capture on {args.port} @ {args.baud}...", file=stream)
    cap_res = runner(capture_cmd, repo_root)
    combined_cap = cap_res.stdout + ("\n" + cap_res.stderr if cap_res.stderr else "")
    try:
        capture = parse_capture_output(combined_cap)
    except ReportParseError as exc:
        msg = f"Capture output error (rc={cap_res.returncode}): {exc}"
        print(f"ERROR: {msg}", file=stream)
        _write_report_if_requested(
            report_path,
            render_gate_b1_report(
                module=args.module,
                fs_hz=args.fs,
                date_str=date_str,
                idcode=idcode,
                evaluation=evaluation,
                failure_note=msg,
            ),
        )
        return 1

    ok = cap_res.returncode == 0 and capture.passed
    md = render_gate_b1_report(
        module=args.module,
        fs_hz=args.fs,
        date_str=date_str,
        idcode=idcode,
        evaluation=evaluation,
        capture=capture,
        failure_note=None if ok else f"capture rc={cap_res.returncode} mismatches={capture.mismatches}",
    )
    _write_report_if_requested(report_path, md)
    print(
        f"GATE_B1_HW: {'PASS' if ok else 'FAIL'} "
        f"(WNS={evaluation.timing.wns_ns:.3f}ns WHS={evaluation.timing.whs_ns:.3f}ns "
        f"mismatches={capture.mismatches})",
        file=stream,
    )
    return 0 if ok else 1


def main(argv: Sequence[str] | None = None) -> int:
    ap = build_arg_parser()
    args = ap.parse_args(argv)
    return run_bringup(args)


if __name__ == "__main__":
    sys.exit(main())
