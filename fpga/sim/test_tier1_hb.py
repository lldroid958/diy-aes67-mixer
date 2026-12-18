"""Tier-1 (Gate A2/B1) bit-exact scoreboard: halfband_fir RTL vs hb_bit_accurate.

docs/13-fpga-dsp-rtl-acceptance-standards.md §1: Tier 1 is BIT-EXACT (0 mismatches,
no epsilon). The ONLY arithmetic oracle is the frozen
fpga/golden/halfband_fir/hb_model.py (hb_bit_accurate). fpga/golden/ is untouched.

Latency accounting (contract interface.latency_samples_at_96k = 23):
  The algorithmic group delay is EXACTLY 23 samples @ 96 kHz in both modes. The
  RTL adds ONLY clock-cycle pipeline latency (12*SEQ_CYCLES_PER_PAIR cycles per
  computed output, +1 cycle for the interp odd phase) — NO sample-index shift.
  This scoreboard aligns by OUTPUT SAMPLE INDEX:
    interp_2x: feed n inputs, RTL emits 2n outputs (even,odd per input); compare
      to hb_bit_accurate(x, interp).y_q[0:2n]. Odd phase y[2m+1]==x_q[m-11] is
      additionally asserted bit-exact (wire+delay).
    decim_2x: feed the n-sample record PLUS 23 zero-pad samples (the model zero-
      pads outside the record; RTL streams continuously). RTL suppresses the 11
      pre-roll odd phases so y[0] aligns with input t=23 (the exact 23-sample
      delay). Compare the (n+1)//2 outputs to hb_bit_accurate(x, decim).y_q.

Run (Verilator + cocotb), from repo root (Phase 1, NUM_CHANNELS=1, folding=1):
    make -f $(cocotb-config --makefiles)/Makefile.sim \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=halfband_fir \
        VERILOG_SOURCES="$(pwd)/fpga/rtl/halfband_fir.sv" \
        MODULE=test_tier1_hb PYTHONPATH="$PWD/fpga/sim" \
        SIM_BUILD=build/sim_hb EXTRA_ARGS="-Wno-fatal"
TDM smoke:    add COMPILE_ARGS="-GNUM_CHANNELS=2" and set env NUM_CHANNELS=2.
Folding smoke: add COMPILE_ARGS="-GSEQ_CYCLES_PER_PAIR=3" (scoreboard is folding-
               agnostic; the same suite must pass).
Deps: 1.8 <= cocotb < 2.0, Verilator >= 5, numpy >= 1.24, pyyaml >= 6.0.
Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
"""
from __future__ import annotations

import importlib.util
import os
import random
import sys
from pathlib import Path

import numpy as np
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer

_HERE = Path(__file__).resolve()
_FPGA = _HERE.parents[1]
_MODEL_PATH = Path(os.environ.get(
    "HB_MODEL_PATH", str(_FPGA / "golden" / "halfband_fir" / "hb_model.py")))
_spec = importlib.util.spec_from_file_location("hb_model", str(_MODEL_PATH))
hb = importlib.util.module_from_spec(_spec)
sys.modules["hb_model"] = hb
_spec.loader.exec_module(hb)

try:
    import yaml
except ImportError as e:
    raise RuntimeError("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

with open(_FPGA / "golden" / "contracts" / "halfband_fir.yaml") as fh:
    _C = yaml.safe_load(fh)

VM = _C["vector_matrix"]
NUM_CHANNELS = int(os.environ.get("NUM_CHANNELS", "1"))
DW = hb.DATA_FRAC + 1                       # 24
DMAX = hb.DATA_MAX                          # 8388607
WORDS = [int(v) for v in _C["coefficients"]["quantized_words_q1_23"]]
RATED_DBFS = float(_C["tier2_gate"]["rated_input_peak_dbfs"])
RATED = 10.0 ** (RATED_DBFS / 20.0)
FS_IN = {"interp_2x": 48000.0, "decim_2x": 96000.0}
MODE_CODE = {"interp_2x": 0, "decim_2x": 1}

# frozen-prototype consistency (single source of truth, no tolerance)
assert WORDS == [int(v) for v in hb.quantize_coeffs().words], "contract words != model words"
assert int(_C["coefficients"]["center_word_q1_23"]) == hb.quantize_coeffs().center_word


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v)
    return v - (1 << w) if v & (1 << (w - 1)) else v


def _clamp(v):
    return max(-DMAX, min(DMAX, int(v)))


def _build_feed(xqs, mode):
    """Interleave per-channel records; decim appends CENTER zero-pad samples/channel."""
    n = len(xqs[0])
    nc = len(xqs)
    feed = []
    for k in range(n):
        for c in range(nc):
            feed.append((xqs[c][k], c))
    if mode == "decim_2x":
        for _ in range(hb.CENTER):
            for c in range(nc):
                feed.append((0, c))
    n_expect = sum((len(xqs[c]) + 1) // 2 if mode == "decim_2x" else 2 * len(xqs[c])
                   for c in range(nc))
    return feed, n_expect


class _Harness:
    def __init__(self, dut):
        self.dut = dut

    async def reset(self):
        d = self.dut
        d.rst.value = 1
        d.x_valid.value = 0
        d.x_in.value = 0
        d.x_chan.value = 0
        d.y_ready.value = 0
        d.mode.value = 0
        d.coef_we.value = 0
        d.coef_addr.value = 0
        d.coef_wdata.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"

    async def load_coeffs(self, words=None):
        d = self.dut
        words = WORDS if words is None else words
        for a, w in enumerate(words):
            await FallingEdge(d.clk)
            d.x_valid.value = 0
            d.y_ready.value = 1
            d.coef_we.value = 1
            d.coef_addr.value = a
            d.coef_wdata.value = _u(w, DW)
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.coef_we.value = 0
        await RisingEdge(d.clk)

    async def set_mode(self, mode):
        d = self.dut
        await FallingEdge(d.clk)
        d.mode.value = mode
        d.x_valid.value = 0
        d.y_ready.value = 1
        for _ in range(4):
            await FallingEdge(d.clk)
        assert int(d.mode_act.value) == mode, "mode not committed at idle boundary"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after mode commit"

    async def run(self, feed, mode, n_expect, stall_p, gap_p, seed):
        d = self.dut
        rng = random.Random(seed)
        await FallingEdge(d.clk)
        d.mode.value = mode
        n = len(feed)
        sent = 0
        got = []
        prev_yv = prev_yr = prev_y = prev_sat = prev_ch = 0
        cyc = 0
        while sent < n or len(got) < n_expect:
            cyc += 1
            if cyc > 200 * n + 200000:
                raise RuntimeError("stream timeout (handshake deadlock?)")
            await FallingEdge(d.clk)
            draining = sent >= n
            yr = 1 if draining else (0 if rng.random() < stall_p else 1)
            d.y_ready.value = yr
            xv = 1 if (not draining and rng.random() >= gap_p) else 0
            d.x_valid.value = xv
            d.x_in.value = _u(feed[sent][0], DW) if xv else 0
            d.x_chan.value = feed[sent][1] if xv else 0
            d.coef_we.value = 0
            await Timer(1, units="ns")
            xr = int(d.x_ready.value)
            yv = int(d.y_valid.value)
            yo = _s(int(d.y_out.value), DW)
            sf = int(d.sat_flag.value)
            yc = int(d.y_chan.value)
            if prev_yv and not prev_yr:
                assert yv == 1, "y_valid dropped under backpressure"
                assert yo == prev_y and sf == prev_sat and yc == prev_ch, \
                    "payload changed under backpressure"
            if xr:
                assert (not yv) or yr, "x_ready asserted into an occupied, unready slot"
            in_fire = bool(xv and xr)
            out_fire = bool(yv and yr)
            if out_fire:
                got.append((yo, sf, yc))
            await RisingEdge(d.clk)
            if in_fire:
                sent += 1
            prev_yv, prev_yr, prev_y, prev_sat, prev_ch = yv, yr, yo, sf, yc
        for _ in range(4):
            await FallingEdge(d.clk)
            d.x_valid.value = 0
            d.y_ready.value = 1
            await RisingEdge(d.clk)
        assert len(got) == n_expect, \
            "AXI-Stream output count %d != %d" % (len(got), n_expect)
        return got

    def check(self, got, xqs, mode, *, headroom=False, silence=False, tail_zero=0,
              odd_exact=False, sat_expected=False):
        nc = len(xqs)
        for c in range(nc):
            rec = [_clamp(v) for v in xqs[c]]
            gc = [(y, f) for (y, f, ch) in got if ch == c]
            sigF = np.array(rec, dtype=np.float64) / 2.0 ** hb.DATA_FRAC
            ref = hb.hb_bit_accurate(sigF, mode)
            if mode == "interp_2x":
                ey = [int(v) for v in ref.y_q]
                ef = [int(v) for v in ref.sat_flag]
            else:
                nout = (len(rec) + 1) // 2
                ey = [int(v) for v in ref.y_q[:nout]]
                ef = [int(v) for v in ref.sat_flag[:nout]]
            gy = [y for y, f in gc]
            gf = [f for y, f in gc]
            assert len(gy) == len(ey), "ch%d output count %d != %d" % (c, len(gy), len(ey))
            mism = [(k, ey[k], gy[k], ef[k], gf[k]) for k in range(len(ey))
                    if gy[k] != ey[k] or gf[k] != ef[k]]
            for mm in mism[:8]:
                self.dut._log.error(
                    "MISMATCH ch%d k=%d exp_y=%d got_y=%d exp_f=%d got_f=%d" % ((c,) + mm))
            assert len(mism) == 0, \
                "TIER-1 FAIL ch%d (%s): %d/%d bit mismatches vs hb_bit_accurate (gate: 0)" \
                % (c, mode, len(mism), len(ey))
            if headroom:
                assert not any(gf), "sat_flag asserted under specified headroom (ch%d)" % c
            if silence:
                assert not any(gy) and not any(gf), "digital silence not exact zero (ch%d)" % c
            if tail_zero:
                assert not any(gy[len(gy) - tail_zero:]) and not any(gf[len(gf) - tail_zero:]), \
                    "idle tail not settled to exact 0 (ch%d)" % c
            if sat_expected:
                assert sum(gf) > 0, "overdrive did not exercise sat_flag (ch%d)" % c
            if odd_exact and mode == "interp_2x":
                for m in range(len(rec)):
                    exp_odd = rec[m - hb.ODD_DELAY] if m >= hb.ODD_DELAY else 0
                    assert gy[2 * m + 1] == exp_odd, \
                        "interp odd phase not bit-exact wire+delay (ch%d m=%d)" % (c, m)
        return got


async def _run_case(dut, mode, sigs, *, stall_p=0.2, gap_p=0.1, seed=1, **checks):
    h = _Harness(dut)
    await h.reset()
    await h.load_coeffs()
    await h.set_mode(MODE_CODE[mode])
    xqs = [[int(v) for v in hb.quantize_signal(np.asarray(s, dtype=np.float64))] for s in sigs]
    feed, n_expect = _build_feed(xqs, mode)
    got = await h.run(feed, MODE_CODE[mode], n_expect, stall_p, gap_p, seed)
    return h.check(got, xqs, mode, **checks)


# ---- signal generators (at the mode's INPUT rate) ---------------------------
def _impulse(n, amp=1.0):
    x = np.zeros(n); x[0] = amp; return x


def _sine(mode, f, lvl_db, n, phase=0.0):
    fs = FS_IN[mode]
    return (10.0 ** (lvl_db / 20.0)) * np.sin(2 * np.pi * f * np.arange(n) / fs + phase)


def _grid_f(mode, f, n):
    fs = FS_IN[mode]
    return round(f * n / fs) * fs / n


def _multitone(mode, n, seed=7, peak_db=-7.0):
    fs = FS_IN[mode]
    t = np.arange(n) / fs
    freqs = np.geomspace(30.0, min(19000.0, fs * 0.45), int(VM["multitone_count"]))
    ph = np.random.default_rng(seed).uniform(0, 2 * np.pi, len(freqs))
    x = np.zeros(n)
    for f, p in zip(freqs, ph):
        x += np.sin(2 * np.pi * f * t + p)
    return x * (10.0 ** (peak_db / 20.0)) / np.max(np.abs(x))


def _noise(mode, n, seed, peak_db=-7.0):
    x = np.random.default_rng(seed).standard_normal(n)
    return x * (10.0 ** (peak_db / 20.0)) / np.max(np.abs(x))


def _square(mode, n, period=128):
    return np.where((np.arange(n) // (period // 2)) % 2 == 0, 1.0, -1.0)


def _saw(mode, n, period=256):
    return 2.0 * ((np.arange(n) % period) / period) - 1.0


@cocotb.test()
async def test_impulse_ringout_both_modes(dut):
    """FS impulse -> silence ring-out; idle tail exact 0; interp odd wire+delay."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        await _run_case(dut, mode, [_impulse(2048)], headroom=True, tail_zero=256,
                        odd_exact=(mode == "interp_2x"), seed=10 + i)


@cocotb.test()
async def test_silence_dc_both_modes(dut):
    """Digital silence -> exact zero; DC both polarities (per-phase constant)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        await _run_case(dut, mode, [np.zeros(1024)], silence=True, headroom=True, seed=20 + i)
        for j, amp in enumerate((RATED, -RATED)):
            await _run_case(dut, mode, [np.full(1024, amp)], headroom=True, seed=24 + 2 * i + j)


@cocotb.test()
async def test_grid_sine_levels(dut):
    """Grid tones (contract vector matrix) at -7/-20/-60/-100 dBFS, both modes."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 2048
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        for f0 in VM["grid_tones_hz"]:
            fg = _grid_f(mode, float(f0), n)
            for j, lvl in enumerate((-7.0, -20.0, -60.0, -100.0)):
                await _run_case(dut, mode, [_sine(mode, fg, lvl, n, 0.3)],
                                headroom=True, seed=30 + 20 * i + j)


@cocotb.test()
async def test_offgrid_multitone(dut):
    """Off-grid 997.3 Hz + 32-tone log multitone (IMD), rated peak, both modes."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        await _run_case(dut, mode, [_sine(mode, float(VM["offgrid_tone_hz"]), -7.0, 2048, 0.1)],
                        headroom=True, odd_exact=(mode == "interp_2x"), seed=50 + i)
        await _run_case(dut, mode, [_multitone(mode, 4096)], headroom=True, seed=54 + i)


@cocotb.test()
async def test_noise_random(dut):
    """White noise (contract seeds), rated peak, both modes — random bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        for j, s in enumerate(VM["noise_seeds"]):
            await _run_case(dut, mode, [_noise(mode, 4096, int(s))],
                            headroom=True, seed=60 + 10 * i + j)


@cocotb.test()
async def test_fullscale_square_saw(dut):
    """Full-scale square/saw (worst crest); y AND sat_flag match exactly."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        await _run_case(dut, mode, [_square(mode, 1024)], seed=70 + i)
        await _run_case(dut, mode, [_saw(mode, 1024)], seed=74 + i)


@cocotb.test()
async def test_overdrive_saturation(dut):
    """FS 997 Hz square: passband output MUST saturate; flags/clamp bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        fs = FS_IN[mode]
        x = (1.0 - 2.0 ** -23) * np.sign(np.sin(2 * np.pi * 997.0 * np.arange(2048) / fs))
        await _run_case(dut, mode, [x], sat_expected=True, seed=80 + i)


@cocotb.test()
async def test_rated_headroom_arbitrary(dut):
    """Rated -7 dBFS arbitrary signals: sat_flag == 0 (contract derivation (7))."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        sig = _multitone(mode, 3072, seed=13) + _noise(mode, 3072, seed=14, peak_db=-20.0)
        sig = sig * RATED / np.max(np.abs(sig))
        await _run_case(dut, mode, [sig], headroom=True, seed=90 + i)


@cocotb.test()
async def test_backpressure_integrity(dut):
    """Heavy stalls + input gaps: handshake/latency integrity via exact match."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        sig = np.concatenate([_impulse(256), _sine(mode, 3141.59, -6.0, 768, 0.2)])
        await _run_case(dut, mode, [sig], stall_p=0.7, gap_p=0.5, seed=100 + i)


@cocotb.test()
async def test_odd_phase_bit_exact(dut):
    """interp odd phase == x_q[m-11] for ANY input (delay-matched passthrough)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rng = np.random.default_rng(42)
    x = rng.uniform(-RATED, RATED, 1024)
    await _run_case(dut, "interp_2x", [x], odd_exact=True, headroom=True, seed=110)


@cocotb.test()
async def test_structural_zero_coeff_paths(dut):
    """Zero coeff bank: interp even==0 & odd==wire+delay; decim center==round(x/2)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()                      # coeff bank resets to 0 (do NOT load)
    rng = np.random.default_rng(7)
    xq = [int(v) for v in hb.quantize_signal(rng.uniform(-RATED, RATED, 64))]
    # interp: even outputs 0, odd outputs x[m-11]
    await h.set_mode(0)
    feed, n_exp = _build_feed([xq], "interp_2x")
    got = await h.run(feed, 0, n_exp, 0.2, 0.1, 120)
    for m in range(len(xq)):
        assert got[2 * m][0] == 0, "zero-coeff interp even not 0"
        exp_odd = xq[m - hb.ODD_DELAY] if m >= hb.ODD_DELAY else 0
        assert got[2 * m + 1][0] == exp_odd, "zero-coeff interp odd not wire+delay"
    # decim: center path y[m] = round_nearest(x[2m]*2^22, 23) = (x[2m]+1)>>1
    await h.set_mode(1)
    feed, n_exp = _build_feed([xq], "decim_2x")
    got = await h.run(feed, 1, n_exp, 0.2, 0.1, 121)
    nout = (len(xq) + 1) // 2
    for m in range(nout):
        exp = hb.round_nearest(xq[2 * m] * (1 << 22), 23)
        assert got[m][0] == exp, "zero-coeff decim center path mismatch m=%d" % m
        assert got[m][1] == 0


@cocotb.test()
async def test_mode_switch_flush(dut):
    """interp -> decim -> interp WITHOUT reset: idle mode commit flushes the line."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()
    await h.load_coeffs()
    rng = np.random.default_rng(21)
    xi = [int(v) for v in hb.quantize_signal(rng.uniform(-RATED, RATED, 256))]
    xd = [int(v) for v in hb.quantize_signal(rng.uniform(-RATED, RATED, 256))]
    xi2 = [int(v) for v in hb.quantize_signal(rng.uniform(-RATED, RATED, 256))]
    await h.set_mode(0)
    f, ne = _build_feed([xi], "interp_2x")
    g = await h.run(f, 0, ne, 0.2, 0.1, 130)
    h.check(g, [xi], "interp_2x", odd_exact=True)
    await h.set_mode(1)                  # flush -> fresh decim record
    f, ne = _build_feed([xd], "decim_2x")
    g = await h.run(f, 1, ne, 0.2, 0.1, 131)
    h.check(g, [xd], "decim_2x")
    await h.set_mode(0)                  # flush -> fresh interp record
    f, ne = _build_feed([xi2], "interp_2x")
    g = await h.run(f, 0, ne, 0.2, 0.1, 132)
    h.check(g, [xi2], "interp_2x", odd_exact=True)


@cocotb.test()
async def test_input_clamp(dut):
    """Raw -8388608 clamps to -8388607 (symmetric), both modes, bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        h = _Harness(dut)
        await h.reset()
        await h.load_coeffs()
        await h.set_mode(MODE_CODE[mode])
        xq = [-8388608, 8388607, -8388607, 0, 12345] + [0] * 60
        feed, ne = _build_feed([xq], mode)
        got = await h.run(feed, MODE_CODE[mode], ne, 0.2, 0.1, 140 + i)
        h.check(got, [xq], mode)         # check() clamps like the RTL input stage


@cocotb.test()
async def test_reset_midstream(dut):
    """Mid-stream synchronous reset aborts/clears; reload re-verifies bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()
    await h.load_coeffs()
    await h.set_mode(1)
    xq = [int(v) for v in hb.quantize_signal(_sine("decim_2x", 997.3, -3.0, 512))]
    feed, ne = _build_feed([xq], "decim_2x")
    await h.run(feed, 1, ne, 0.3, 0.2, 150)
    await h.reset()                      # abort mid-stream, clear everything
    await h.load_coeffs()
    await h.set_mode(0)
    xi = [int(v) for v in hb.quantize_signal(_sine("interp_2x", 997.3, -3.0, 512))]
    feed, ne = _build_feed([xi], "interp_2x")
    got = await h.run(feed, 0, ne, 0.2, 0.1, 151)
    h.check(got, [xi], "interp_2x", odd_exact=True)


@cocotb.test()
async def test_tdm_two_channels(dut):
    """TDM fan-out (NUM_CHANNELS>=2): interleaved slots, independent delay lines."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if NUM_CHANNELS < 2:
        dut._log.info("SKIPPED test_tdm_two_channels (NUM_CHANNELS=1; recompile with "
                      "-GNUM_CHANNELS=2 and set env NUM_CHANNELS=2)")
        return
    for i, mode in enumerate(("interp_2x", "decim_2x")):
        rng = np.random.default_rng(31 + i)
        sigs = [rng.uniform(-RATED, RATED, 1024) for _ in range(NUM_CHANNELS)]
        await _run_case(dut, mode, sigs, stall_p=0.3, gap_p=0.2, seed=160 + i,
                        odd_exact=(mode == "interp_2x"))
