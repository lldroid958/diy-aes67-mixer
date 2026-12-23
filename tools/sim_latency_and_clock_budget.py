#!/usr/bin/env python3
"""GAP-14/15/16: analytical PCIe DMA block, clock-drift, and end-to-end latency ledger.

Reads (never writes):
  params/fpga_and_latency.yaml   (required)  pcie_gtp_stream geometry + latency_budget_ms
  params/clocking.yaml           (required)  fsync rates, MCLK, superframe, VCXO, WMAS RF clk
  params/system.yaml             (optional)  matrix_outputs (FOH alignment channel count)
  fpga/golden/contracts/{halfband_fir,pcie_insert_wrapper,tdm_crossbar_router}.yaml
                                 (optional, read-only) frozen exact latencies / deadline window

Every YAML-sourced number is pulled live from those files. Scenario inputs that are NOT in
params (ECO-003 notice alternatives and analysis knobs) are CLI-overridable and labeled:
  --dma-candidates 32,64     notice DMA block alternatives (params value always included)
  --render-fraction 0.60     ECO-003 GAP-15 worst-case render target (<60% of block period)
  --transport-us 65.0        docs/14 Sec.2.1 worst TB bridge+wakeup estimate (UNVERIFIED,
                             PENDING_MEASUREMENT; used only for the render-scaled L_min column)
  --ppm 5,10,20,50           free-run clock drift scenarios (ECO-003 uses +/-20 ppm)
  --elastic-ms 0.05,0.26,1.0 elastic-buffer depths (ECO-003 range 0.05-0.26 ms)
  --foh-max-ms 15            FOH delay-alignment sizing sweep 1..15 ms (GAP-16)

Unmeasured latencies are printed as TBD / PENDING_MEASUREMENT -- never invented (AGENTS.md
rule 1). Control-surface latency is excluded from the audio ledger (GAP-17 / ECO-003 2.4).

--self-test validates the core formulas and prints LATENCY_CLOCK_BUDGET: PASS.
Pure Python 3 stdlib + pyyaml.
"""
import argparse
import math
import pathlib
import sys
from fractions import Fraction

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
BRAM36_BYTES = 4608  # Xilinx 36 Kb BRAM = 4608 bytes (device primitive, not a params value)
PM = "PENDING_MEASUREMENT"


# ----------------------------- core formulas -----------------------------
def block_period_us(b, fs):
    return b / fs * 1e6


def io_floor_us(b, fs):
    """Double-buffered block insert floor: accumulate B + pace playout B = 2B samples."""
    return 2 * b / fs * 1e6


def render_budget_us(b, fs, frac):
    return frac * block_period_us(b, fs)


def deadline_window_samples(l, b):
    """Frozen wrapper geometry: block b completes at 8b+B, plays out at 8b+L => W = L - B."""
    return l - b


def min_dry_align_keep_window(b, w):
    """Smallest wet/dry-align latency preserving the frozen W-sample host return window."""
    return b + w


def min_dry_align_render_scaled(b, fs, frac, transport_us):
    """L_min if render may use frac*B samples and transport needs transport_us (worst case)."""
    return b + math.ceil(frac * b + transport_us * fs / 1e6)


def drift_samples_per_s(ppm, fs):
    return ppm * 1e-6 * fs


def buffer_samples(d_ms, fs):
    return d_ms * 1e-3 * fs


def slip_interval_s(d_ms, ppm):
    """Time for a free-running +/-ppm clock to slip a D-ms elastic buffer (rate-independent)."""
    return (d_ms * 1e-3) / (ppm * 1e-6)


def fir_group_delay_samples(n_taps):
    if n_taps % 2 != 1:
        raise ValueError("symmetric linear-phase FIR requires odd tap count")
    return (n_taps - 1) // 2


def samples_to_us(n, fs):
    return n / fs * 1e6


def foh_samples(d_ms, fs):
    return math.ceil(d_ms * fs / 1000.0)


def bram36_count(n_bytes):
    return math.ceil(n_bytes / BRAM36_BYTES)


# ----------------------------- io helpers -----------------------------
def load_yaml(path):
    if not path.is_file():
        return {}
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def dig(doc, dotted, default=None):
    cur = doc
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur


def print_table(title, headers, rows):
    print()
    if title:
        print(title)
    cols = list(zip(*([headers] + rows))) if rows else [(h,) for h in headers]
    widths = [max(len(str(c)) for c in col) for col in cols]
    line = "  ".join("-" * w for w in widths)
    print("  ".join(str(h).ljust(w) for h, w in zip(headers, widths)))
    print(line)
    for row in rows:
        print("  ".join(str(c).ljust(w) for c, w in zip(row, widths)))


def fmt_us(x):
    return f"{x:.2f}"


def fmt_budget(v):
    if isinstance(v, (list, tuple)):
        return f"[{v[0]}, {v[1]}] ms (YAML budget)"
    return f"{v} ms (YAML budget)"


# ----------------------------- inputs -----------------------------
class Inputs:
    def __init__(self, root):
        self.root = root
        self.fpga_doc = load_yaml(root / "params" / "fpga_and_latency.yaml")
        self.clk_doc = load_yaml(root / "params" / "clocking.yaml")
        self.sys_doc = load_yaml(root / "params" / "system.yaml")
        if not self.fpga_doc or not self.clk_doc:
            raise SystemExit("ERROR: params/fpga_and_latency.yaml and params/clocking.yaml are required")
        self.hb = load_yaml(root / "fpga/golden/contracts" / "halfband_fir.yaml")
        self.pcie = load_yaml(root / "fpga/golden/contracts" / "pcie_insert_wrapper.yaml")
        self.xbar = load_yaml(root / "fpga/golden/contracts" / "tdm_crossbar_router.yaml")

        p = "fpga.pcie_gtp_stream."
        self.fs_pcie = dig(self.fpga_doc, p + "sample_rate_hz")
        self.b_cur = dig(self.fpga_doc, p + "dma_block_samples")
        self.l_cur = dig(self.fpga_doc, p + "dry_align_delay_samples")
        self.r_cur = dig(self.fpga_doc, p + "watchdog_crossfade_samples")
        self.ch_in = dig(self.fpga_doc, p + "channels_in")
        self.ch_out = dig(self.fpga_doc, p + "channels_out")
        self.lanes = dig(self.fpga_doc, p + "lanes")
        self.gen = dig(self.fpga_doc, p + "gen")
        for name in ("fs_pcie", "b_cur", "l_cur", "r_cur", "ch_in", "ch_out", "lanes", "gen"):
            if getattr(self, name) is None:
                raise SystemExit(f"ERROR: missing params path fpga.pcie_gtp_stream for {name}")

        self.fs48 = dig(self.clk_doc, "clocking.audio_fsync_48k_hz")
        self.fs96 = dig(self.clk_doc, "clocking.audio_fsync_96k_hz")
        self.mclk = dig(self.clk_doc, "clocking.mclk_master_hz")
        self.superframe_hz = dig(self.clk_doc, "clocking.superframe_hz")
        self.vcxo_pull = dig(self.clk_doc, "clocking.vcxo_pull_ppm")
        self.vcxo_bits = dig(self.clk_doc, "clocking.vcxo_dac_bits")
        self.wmas_clk = dig(self.clk_doc, "wmas_coherent_sync.wmas_rf_clk_hz")
        if self.fs48 is None or self.fs96 is None:
            raise SystemExit("ERROR: missing clocking.audio_fsync_48k_hz / audio_fsync_96k_hz")

        self.foh_ch = dig(self.sys_doc, "system.matrix_outputs", 8)
        self.bram36_avail = dig(self.fpga_doc, "fpga.xc7a100t_available.bram36")

        # Frozen contract constants (read-only); fall back to params-derived geometry.
        self.w_contract = dig(self.pcie, "control.deadline_window_samples")
        self.w_from_contract = self.w_contract is not None
        if self.w_contract is None:
            self.w_contract = self.l_cur - self.b_cur
        self.wrap_lat = dig(self.pcie, "interface.latency_samples")
        self.wrap_from_contract = self.wrap_lat is not None
        if self.wrap_lat is None:
            self.wrap_lat = self.l_cur
        self.hb_taps = dig(self.hb, "numerics.num_taps")
        self.hb_gd = dig(self.hb, "interface.latency_samples_at_96k",
                         fir_group_delay_samples(self.hb_taps) if self.hb_taps else None)
        self.hb_core_fs = dig(self.hb, "sample_rate_policy.filter_core_rate_hz", self.fs96)
        self.xbar_lat = dig(self.xbar, "interface.latency_samples")
        self.word_bytes = dig(self.xbar, "tdm_geometry.tdm8.slot_width_bits", 32) // 8
        self.ring_slots = dig(self.pcie, "pcie_geometry.ring_slots")

        self.lb = "latency_budget_ms."
        self.lb_status = dig(self.fpga_doc, "latency_budget_ms.status", PM)


# ----------------------------- table 1 -----------------------------
def table_dma(inp, args):
    fs = inp.fs_pcie
    cands = sorted(set([inp.b_cur] + args.dma_candidates))
    w = inp.w_contract
    rows, geo = [], []
    for b in cands:
        win = deadline_window_samples(inp.l_cur, b)
        l_keep = min_dry_align_keep_window(b, w)
        l_render = min_dry_align_render_scaled(b, fs, args.render_fraction, args.transport_us)
        dl = l_keep - inp.l_cur
        if b == inp.b_cur:
            verdict = "CURRENT"
        elif win <= 0:
            verdict = f"INFEASIBLE @ L={inp.l_cur}"
        else:
            verdict = "fits window"
        rows.append([
            b, fmt_us(block_period_us(b, fs)), fmt_us(io_floor_us(b, fs)),
            fmt_us(render_budget_us(b, fs, args.render_fraction)),
            f"{win} ({fmt_us(samples_to_us(win, fs))} us)",
            l_keep, l_render,
            f"{dl:+d} ({fmt_us(samples_to_us(dl, fs))} us)",
            verdict,
        ])
        geo.append([
            b, f"{fs / b:.0f}", b * inp.ch_in * inp.word_bytes,
            (b * inp.ch_in * inp.word_bytes * inp.ring_slots) if inp.ring_slots else "n/a",
            "yes" if inp.r_cur <= b else "NO (R>B)",
        ])
    print_table(
        f"TABLE 1a -- PCIe DMA block comparison @ {fs} Hz "
        f"(params: B={inp.b_cur}, L={inp.l_cur}, R={inp.r_cur}; return window W={w} samples)",
        ["B", "period us", "I/O floor us", f"render {args.render_fraction:.0%} us",
         f"W=L-B @ L={inp.l_cur}", "L_min keep W", "L_min render*", "dL_min vs cur", "verdict"],
        rows,
    )
    print_table(
        "TABLE 1b -- DMA geometry / watchdog invariant (payload rate is block-size independent)",
        ["B", "blocks/s", "bytes/block (TX)", "ring bytes (16 slots)", f"R={inp.r_cur} <= B"],
        geo,
    )
    payload = inp.ch_in * fs * inp.word_bytes
    ceiling = inp.lanes * inp.gen * 250000000  # Gen1 2.5 GT/s, Gen2 5 GT/s; 8b/10b => 250 MB/s per GT/s
    print(f"  payload {payload / 1e6:.3f} MB/s/dir ({inp.ch_in} ch x {fs} Hz x {inp.word_bytes} B); "
          f"Gen{inp.gen} x{inp.lanes} raw ceiling {ceiling / 1e6:.0f} MB/s => {payload / ceiling * 100:.2f}% "
          f"(TLP overhead PENDING_MEASUREMENT)")
    if inp.w_from_contract:
        print(f"  W source: pcie_insert_wrapper.yaml control.deadline_window_samples={w} (frozen Gate A1); "
              f"L_min keep W = B + W.")
    else:
        print(f"  W source: params fallback L-B = {inp.l_cur}-{inp.b_cur} = {w} samples "
              f"(pcie_insert_wrapper.yaml absent); L_min keep W = B + W.")
    print(f"  * L_min render = B + ceil({args.render_fraction:.2f}*B + transport_samples); "
          f"transport={args.transport_us:.1f} us is the docs/14 Sec.2.1 worst-case estimate "
          f"(TB bridge 25-40 us + wakeup 10-25 us), PENDING_MEASUREMENT.")
    print(f"  I/O floor = 2B (accumulate B + playout B). 64-vs-32 fallback cost = 2*(64-32) samples "
          f"= {fmt_us(io_floor_us(64, fs) - io_floor_us(32, fs))} us (ECO-003 '+0.67 ms'); "
          f"32-vs-current floor delta = {fmt_us(io_floor_us(32, fs) - io_floor_us(inp.b_cur, fs))} us.")
    print(f"  Changing B or L requires re-freezing fpga/golden/contracts/pcie_insert_wrapper.yaml "
          f"(Gate A1 re-run) + params/fpga_and_latency.yaml + docs/14 together (GAP-11/GAP-14).")


# ----------------------------- table 2 -----------------------------
def table_clock(inp, args):
    rows = []
    for ppm in args.ppm:
        for fs in (inp.fs48, inp.fs96):
            slips = []
            for d in args.elastic_ms:
                n = buffer_samples(d, fs)
                t = slip_interval_s(d, ppm)
                slips.append(f"{n:g} smp -> {t:g} s")
            rows.append([f"+/-{ppm:g}", fs, f"{drift_samples_per_s(ppm, fs):.4f}"] + slips)
    headers = ["drift ppm", "fs Hz", "drift samples/s"] + [f"{d:g} ms buffer" for d in args.elastic_ms]
    print_table("TABLE 2 -- Free-run clock drift vs elastic-buffer slip interval (single clock vs nominal)",
                headers, rows)
    if 20 in args.ppm:
        d20 = drift_samples_per_s(20, inp.fs48)
        print(f"  ECO-003 check: +/-20 ppm @ {inp.fs48} Hz = {d20:.2f} samples/s "
              f"(0.96 expected); 0.05-0.26 ms buffers slip every "
              f"{slip_interval_s(0.05, 20):g}-{slip_interval_s(0.26, 20):g} s.")
    print("  Slip interval = buffer_duration / ppm_fraction: independent of fs. Worst-case TWO clocks")
    print("  at opposite +/-ppm corners doubles relative drift (e.g. 40 ppm => 1.92 samples/s @ 48 kHz,")
    print("  halving every interval above; docs/11 quotes the 0.96-1.92 samples/s range).")
    if inp.vcxo_pull and inp.vcxo_bits:
        lsb_ppm = 2.0 * inp.vcxo_pull / (2 ** inp.vcxo_bits)
        print(f"  VCXO servo authority: +/-{inp.vcxo_pull:g} ppm pull (params) covers +/-20 ppm free-run "
              f"with {inp.vcxo_pull / 20:.1f}x margin; {inp.vcxo_bits}-bit DAC => {lsb_ppm:.6f} ppm/LSB "
              f"({drift_samples_per_s(lsb_ppm, inp.fs48):.2e} samples/s @ {inp.fs48} Hz). "
              f"Slips only apply in free-run/CS2100 fallback, not under PTP lock.")
    if inp.mclk and inp.wmas_clk and inp.superframe_hz:
        r = Fraction(inp.wmas_clk, inp.mclk)
        print(f"  Clock tree: {inp.wmas_clk} Hz / {inp.mclk} Hz = {r.numerator}/{r.denominator} "
              f"(ECO-003 Option B '2500/3' notation = 2500/1536); both divide the "
              f"{inp.superframe_hz} Hz superframe ({inp.mclk // inp.superframe_hz} and "
              f"{inp.wmas_clk // inp.superframe_hz} cycles) => synchronous SRC, no free-running ASRC.")


# ----------------------------- table 3 -----------------------------
def ledger_rows(inp):
    # (a) Analog -> Analog @ 48k
    a = [["ADC + clock sync (TLV320ADC5140)", "TBD", PM, "docs/03 estimate; bench M3B"],
         ["FPGA crossbar core", f"{inp.xbar_lat} sample = {fmt_us(samples_to_us(inp.xbar_lat, inp.fs48))} us"
          if inp.xbar_lat is not None else "TBD", "LOCKED (frozen contract)" if inp.xbar_lat is not None else PM,
          "tdm_crossbar_router.yaml interface.latency_samples"],
         ["Strip/bus serial EQ+comp pipeline", "TBD", PM, "GAP-15; Gate B1 fabric timestamps"],
         ["DAC + analog out (PCM3168A)", "TBD", PM, "bench M3B"],
         ["TOTAL analog->analog", fmt_budget(dig(inp.fpga_doc, inp.lb + "analog_to_analog_fpga_48k")),
          inp.lb_status, "params/fpga_and_latency.yaml latency_budget_ms"]]
    # (b) Analog -> AES67 -> Dante @ 48k
    pt48 = dig(inp.fpga_doc, inp.lb + "aes67_ptime_48k_ms")
    pt96 = dig(inp.fpga_doc, inp.lb + "aes67_ptime_96k_ms")
    b = [["AES67 ptime 48k / 96k", f"{pt48} ms / {pt96} ms "
          f"({int(pt48 * inp.fs48 / 1000)} / {int(pt96 * inp.fs96 / 1000)} samples)",
          "config (block " + inp.lb_status + ")", "params latency_budget_ms.aes67_ptime_*"],
         ["Wire out (SAI DMA + RTP + RGMII)", fmt_budget(dig(inp.fpga_doc, inp.lb + "aes67_wire_out_48k")),
          inp.lb_status, "params latency_budget_ms"],
         ["Dante RX jitter buffer", "TBD", PM, "docs/03 ~2 ms typical (unverified)"],
         ["TOTAL e2e Dante", fmt_budget(dig(inp.fpga_doc, inp.lb + "aes67_e2e_dante_48k")),
          inp.lb_status, "params latency_budget_ms"]]
    # (c) Guitar/Drum -> PCIe VST3 -> WMAS IEM @ 96k
    hb_us = fmt_us(samples_to_us(inp.hb_gd, inp.hb_core_fs)) if inp.hb_gd is not None else "TBD"
    wrap = inp.wrap_lat
    wrap_status = "LOCKED (frozen contract)" if inp.wrap_from_contract else "params (contract absent)"
    wrap_src = ("pcie_insert_wrapper.yaml" if inp.wrap_from_contract else "params pcie_gtp_stream")
    c = [["WMAS TX pack ADC + encode", "TBD", PM, "GAP-15 / Notice 3.D (WMAS)"],
         ["WMAS RF uplink (TDD wait + air)", "TBD", PM, "GAP-15 / Notice 3.D (WMAS)"],
         ["LVDS + 48->96 HB SRC (up)", f"HB {inp.hb_gd} smp = {hb_us} us + LVDS TBD",
          "HB LOCKED (GAP-10); LVDS " + PM, "halfband_fir.yaml; LVDS ~15 us est (docs/11)"],
         ["PCIe insert wrapper wet latency", f"{wrap} smp = {fmt_us(samples_to_us(wrap, inp.fs_pcie))} us",
          wrap_status,
          wrap_src + "; params RT budget "
          + str(dig(inp.fpga_doc, inp.lb + "pcie_tb4_m4_mac_roundtrip_96k")) + " ms (" + inp.lb_status + ")"],
         ["Neural DSP PDC / native 96k", "TBD", PM, "GAP-15; docs/14 0.65-0.95 ms unverified"],
         ["Artix-7 mix engine + serial EQ/comp", "TBD", PM, "GAP-15; Gate B1 timestamps"],
         ["96->48 HB SRC + LVDS (down)", f"HB {inp.hb_gd} smp = {hb_us} us + LVDS TBD",
          "HB LOCKED (GAP-10); LVDS " + PM, "halfband_fir.yaml"],
         ["WMAS RF downlink + IEM DAC", "TBD", PM, "GAP-15 / Notice 3.D (WMAS)"],
         ["Drum hit-detection lever (slope vs peak-scan)", "TBD (up to 1.2 ms method lever)", PM,
          "GAP-15 decision"]]
    if inp.hb_gd is not None:
        locked = 2 * inp.hb_gd + wrap
        c.append(["Subtotal (2x HB SRC + insert wrapper)",
                  f"{locked} smp = {fmt_us(samples_to_us(locked, inp.fs_pcie))} us @ {inp.fs_pcie} Hz",
                  "derived (frozen contracts)" if inp.wrap_from_contract else "derived (params fallback)",
                  "exact sample-index math"])
    c.append(["TOTAL glass-to-glass", "TBD (docs/14 4.15-5.85 ms estimate UNVERIFIED)", PM,
              "sign-off held for WMAS + host data"])
    return a, b, c


def table_ledger(inp, args):
    a, b, c = ledger_rows(inp)
    print_table(f"TABLE 3a -- Analog -> Analog @ {inp.fs48} Hz (bring-up path)",
                ["stage", "value", "status", "source / method"], a)
    print_table(f"TABLE 3b -- Analog -> AES67 -> Dante @ {inp.fs48} Hz",
                ["stage", "value", "status", "source / method"], b)
    print("  Note: Dante e2e budget is above live-IEM comfort targets; IEM monitoring uses the")
    print("  synchronous WMAS LVDS path (docs/11), not AES67/Dante hops.")
    print_table(f"TABLE 3c -- Guitar/Drum -> PCIe VST3 -> WMAS IEM @ {inp.fs_pcie} Hz",
                ["stage", "value", "status", "source / method"], c)

    # (d) FOH delay alignment sizing
    print()
    print(f"TABLE 3d -- FOH delay-alignment buffer sizing (GAP-16), {inp.foh_ch} matrix outputs, "
          f"{inp.word_bytes} B/sample (Q1.23 in {inp.word_bytes * 8}-bit words)")
    print("  D_align = max(0, L_IEM_path - L_FOH_path) + margin; both path latencies are")
    print("  PENDING_MEASUREMENT, so the 1..15 ms sweep below is a sizing envelope, not a claim.")
    print("  samples = ceil(D_ms * fs / 1000); bytes = samples * word_bytes * n_ch; "
          f"BRAM36 = ceil(bytes / {BRAM36_BYTES}).")
    rows = []
    for d in range(1, args.foh_max_ms + 1):
        n48, n96 = foh_samples(d, inp.fs48), foh_samples(d, inp.fs96)
        kb48 = n48 * inp.word_bytes / 1024
        kb96 = n96 * inp.word_bytes / 1024
        tot48 = kb48 * inp.foh_ch
        tot96 = kb96 * inp.foh_ch
        rows.append([d, n48, n96, f"{kb48:.3f}", f"{kb96:.3f}",
                     f"{tot48:.2f}", bram36_count(n48 * inp.word_bytes * inp.foh_ch),
                     f"{tot96:.2f}", bram36_count(n96 * inp.word_bytes * inp.foh_ch)])
    print_table("", ["D ms", "smp/ch 48k", "smp/ch 96k", "KiB/ch 48k", "KiB/ch 96k",
                     "KiB tot 48k", "BRAM36 48k", "KiB tot 96k", "BRAM36 96k"], rows)
    if inp.bram36_avail:
        worst = bram36_count(foh_samples(args.foh_max_ms, inp.fs96) * inp.word_bytes * inp.foh_ch)
        print(f"  Worst case {args.foh_max_ms} ms @ {inp.fs96} Hz x {inp.foh_ch} ch = {worst} BRAM36 "
              f"= {worst / inp.bram36_avail * 100:.1f}% of XC7A100T {inp.bram36_avail} BRAM36 (params).")
    print("  GAP-17: control-surface latency is EXCLUDED from this ledger (ECO-003 2.4).")
    print("  IEM buses may cap/bypass auto-PDC (docs/11); FOH alignment must not leak into IEM paths.")


# ----------------------------- self-test -----------------------------
def self_test(inp):
    close = math.isclose
    # ECO-003 mandated drift check: 20 ppm * 48000 Hz = 0.96 samples/s.
    assert close(drift_samples_per_s(20, 48000), 0.96, rel_tol=1e-12)
    assert close(drift_samples_per_s(20, 96000), 1.92, rel_tol=1e-12)
    assert close(slip_interval_s(0.05, 20), 2.5, rel_tol=1e-12)
    assert close(slip_interval_s(0.26, 20), 13.0, rel_tol=1e-12)
    assert close(slip_interval_s(1.0, 20), 50.0, rel_tol=1e-12)
    # Slip interval is rate-independent: buffer_samples/drift must equal slip_interval_s.
    for fs in (48000, 96000):
        for d in (0.05, 0.26, 1.0):
            assert close(buffer_samples(d, fs) / drift_samples_per_s(20, fs),
                         slip_interval_s(d, 20), rel_tol=1e-12)
    # 47-tap symmetric FIR group delay = 23 samples = 239.58 us @ 96 kHz.
    assert fir_group_delay_samples(47) == 23
    assert close(samples_to_us(23, 96000), 239.583, abs_tol=1e-3)
    assert close(samples_to_us(23, 96000) * 2, 479.167, abs_tol=1e-3)
    assert close(23 / 2, 11.5)  # decim effective delay in 48 kHz output samples
    # Generic formula fixtures (independent of params values).
    assert min_dry_align_keep_window(16, 5) == 21
    assert deadline_window_samples(20, 8) == 12
    assert min_dry_align_render_scaled(16, 100000, 0.5, 100.0) == 16 + 18
    assert close(block_period_us(8, 96000), 83.333, abs_tol=1e-3)
    assert close(io_floor_us(8, 96000), 166.667, abs_tol=1e-3)
    assert close(render_budget_us(8, 96000, 0.60), 50.0, abs_tol=1e-9)
    assert close(samples_to_us(12, 96000), 125.0, abs_tol=1e-9)
    assert close(io_floor_us(64, 96000) - io_floor_us(32, 96000), 666.667, abs_tol=1e-3)
    # FOH sizing math.
    assert foh_samples(15, 96000) == 1440 and foh_samples(15, 48000) == 720
    assert foh_samples(1, 96000) == 96
    assert bram36_count(1440 * 4 * 8) == 10 and bram36_count(720 * 4 * 8) == 5
    # Rational clock relationship 40.000 MHz / 24.576 MHz = 625/384 (= 2500/1536).
    assert Fraction(40000000, 24576000) == Fraction(625, 384)
    assert 24576000 % 2000 == 0 and 40000000 % 2000 == 0
    # Repo cross-checks (only when the frozen contracts / params are present).
    if inp is not None:
        assert deadline_window_samples(inp.l_cur, inp.b_cur) == inp.w_contract
        assert inp.r_cur <= inp.b_cur, "watchdog R <= B invariant violated in params"
        if inp.hb_taps and inp.hb_gd is not None:
            assert fir_group_delay_samples(inp.hb_taps) == inp.hb_gd
            us = dig(inp.hb, "interface.latency_us_at_96k")
            if us is not None:
                assert close(samples_to_us(inp.hb_gd, inp.hb_core_fs), us, abs_tol=1e-3)
        if inp.mclk and inp.wmas_clk and inp.superframe_hz:
            assert inp.mclk % inp.superframe_hz == 0
            assert inp.wmas_clk % inp.superframe_hz == 0
    print("LATENCY_CLOCK_BUDGET: PASS")
    return 0


# ----------------------------- main -----------------------------
def parse_list(s, cast):
    return [cast(x) for x in s.split(",") if x.strip()]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--self-test", action="store_true", help="validate core formulas and exit")
    ap.add_argument("--dma-candidates", default="32,64", help="notice DMA block alternatives (default 32,64)")
    ap.add_argument("--render-fraction", type=float, default=0.60, help="ECO-003 render-time target fraction")
    ap.add_argument("--transport-us", type=float, default=65.0,
                    help="docs/14 worst TB bridge+wakeup estimate (UNVERIFIED, PENDING_MEASUREMENT)")
    ap.add_argument("--ppm", default="5,10,20,50", help="free-run drift scenarios in ppm")
    ap.add_argument("--elastic-ms", default="0.05,0.26,1.0", help="elastic buffer depths in ms")
    ap.add_argument("--foh-max-ms", type=int, default=15, help="FOH alignment sweep 1..N ms")
    ap.add_argument("--foh-channels", type=int, default=None, help="override FOH channel count (default system.matrix_outputs)")
    ap.add_argument("--root", default=str(ROOT), help="repo root (default: parent of tools/)")
    args = ap.parse_args()
    args.dma_candidates = parse_list(args.dma_candidates, int)
    args.ppm = parse_list(args.ppm, float)
    args.elastic_ms = parse_list(args.elastic_ms, float)

    root = pathlib.Path(args.root).resolve()
    if args.self_test:
        try:
            inp = Inputs(root)
        except SystemExit:
            inp = None
        return self_test(inp)

    inp = Inputs(root)
    if args.foh_channels is not None:
        inp.foh_ch = args.foh_channels
    print("GAP-14/15/16 analytical ledger -- sources: params/fpga_and_latency.yaml, params/clocking.yaml,")
    print("params/system.yaml + frozen fpga/golden/contracts (read-only). Unmeasured items stay TBD.")
    table_dma(inp, args)
    table_clock(inp, args)
    table_ledger(inp, args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
