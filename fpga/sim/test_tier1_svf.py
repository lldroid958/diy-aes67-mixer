"""Tier-1 (Gate A2/B1) bit-exact scoreboard: svf_tpt_band RTL vs svf_bit_accurate.

docs/13-fpga-dsp-rtl-acceptance-standards.md §1: Tier 1 is BIT-EXACT (0 mismatches,
no epsilon). The ONLY arithmetic oracle is fpga/golden/svf_tpt/svf_model.py
(svf_bit_accurate).

Run (Verilator + cocotb), from repo root:
    make -f $(cocotb-config --makefiles)/Makefile.sim \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=svf_tpt_band \
        VERILOG_SOURCES=$(pwd)/fpga/rtl/svf_tpt_band.sv \
        MODULE=test_tier1_svf PYTHONPATH=$(pwd)/fpga/sim \
        SIM_BUILD=build/sim_svf EXTRA_ARGS="-Wno-fatal"
Deps: cocotb>=1.8, Verilator>=5, numpy>=1.24, pyyaml>=6.0.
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
    "SVF_MODEL_PATH", str(_FPGA / "golden" / "svf_tpt" / "svf_model.py")))
_spec = importlib.util.spec_from_file_location("svf_model", str(_MODEL_PATH))
svf = importlib.util.module_from_spec(_spec)
sys.modules["svf_model"] = svf
_spec.loader.exec_module(svf)

try:
    import yaml
except ImportError as e:
    raise RuntimeError("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

with open(_FPGA / "golden" / "contracts" / "biquad_cascade.yaml") as fh:
    _C = yaml.safe_load(fh)

FS = float(_C["sample_rate_policy"]["bringup_order_hz"][0])      # Phase 1: 48000
VM = _C["vector_matrix"]
FRAC = int(os.environ.get("COEFF_FRAC", str(svf.COEFF_FRAC_DEFAULT)))
DW = svf.DATA_FRAC + 1                                          # 24
CW = FRAC + 2                                                   # 35
FT_CODE = {"bell": 0, "low_shelf": 1, "high_shelf": 2, "hpf": 3, "lpf": 4}


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v)
    return v - (1 << w) if v & (1 << (w - 1)) else v


class _CommitMirror:
    """Cycle-exact mirror of the RTL coefficient commit FSM ONLY (no arithmetic)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.sh = [0] * 8
        self.act = [0] * 8
        self.sh_ft = 0
        self.act_ft = 0
        self.pend = False

    def eff(self):
        return (tuple(self.sh), self.sh_ft) if self.pend else (tuple(self.act), self.act_ft)

    def edge(self, we, addr, wdata, ft, commit, in_fire):
        if in_fire and self.pend:
            self.act = list(self.sh)
            self.act_ft = self.sh_ft
        if we:
            self.sh[addr] = wdata
            self.sh_ft = ft
        if commit:
            self.pend = True
        elif in_fire and self.pend:
            self.pend = False


class _Harness:
    def __init__(self, dut):
        self.dut = dut
        self.mirror = _CommitMirror()
        self.registry = {}

    def packet(self, f0, Q, gain, ftype):
        iq = svf.quantize_coeffs(float(f0), float(Q), float(gain), ftype, FS, FRAC).iq
        key = (tuple(int(v) for v in iq), FT_CODE[ftype])
        self.registry[key] = (float(f0), float(Q), float(gain), ftype)
        return key

    async def reset(self):
        d = self.dut
        d.rst.value = 1
        d.x_valid.value = 0
        d.x_in.value = 0
        d.y_ready.value = 0
        d.bypass.value = 0
        d.coef_we.value = 0
        d.coef_addr.value = 0
        d.coef_wdata.value = 0
        d.coef_ftype.value = 0
        d.coef_commit.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        self.mirror.reset()
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"

    async def _idle_cycle(self, we=0, addr=0, wdata=0, ft=0, commit=0):
        d = self.dut
        await FallingEdge(d.clk)
        d.x_valid.value = 0
        d.y_ready.value = 1
        d.bypass.value = 0
        d.coef_we.value = we
        d.coef_addr.value = addr
        d.coef_wdata.value = _u(wdata, CW)
        d.coef_ftype.value = ft
        d.coef_commit.value = commit
        await RisingEdge(d.clk)
        self.mirror.edge(we, addr, wdata, ft, commit, False)

    async def load_packet(self, key):
        iq, ft = key
        for a in range(8):
            await self._idle_cycle(we=1, addr=a, wdata=iq[a], ft=ft)
        await self._idle_cycle(commit=1)
        await self._idle_cycle()

    async def run(self, xq, bypass, swaps, stall_p, gap_p, seed):
        d = self.dut
        rng = random.Random(seed)
        xq_e = list(xq) + [0]
        by_e = list(bypass) + [False]
        n = len(xq_e)
        sw = sorted(swaps, key=lambda t: t[0])
        sw_i = 0
        writing, waddr, cur, wait = False, 0, None, 0
        sent = 0
        got_y, got_f, rec = [], [], []
        cyc = 0
        while sent < n or len(got_y) < n:
            cyc += 1
            if cyc > 40 * n + 10000:
                raise RuntimeError("stream timeout (handshake deadlock?)")
            await FallingEdge(d.clk)
            yr = 0 if rng.random() < stall_p else 1
            d.y_ready.value = yr
            xv = 1 if (sent < n and rng.random() >= gap_p) else 0
            d.x_valid.value = xv
            d.x_in.value = _u(xq_e[sent], DW) if xv else 0
            d.bypass.value = int(by_e[sent]) if xv else 0

            we = addr = wdata = ft = commit = 0
            if not writing and sw_i < len(sw) and sent >= sw[sw_i][0]:
                writing, waddr, cur = True, 0, sw[sw_i]
                sw_i += 1
                wait = rng.randint(0, 4)
            if writing:
                if waddr < 8:
                    we, addr, wdata, ft = 1, waddr, cur[1][waddr], cur[2]
                elif wait > 0:
                    pass
                else:
                    commit = 1
            d.coef_we.value = we
            d.coef_addr.value = addr
            d.coef_wdata.value = _u(wdata, CW)
            d.coef_ftype.value = ft
            d.coef_commit.value = commit

            await Timer(1, units="ns")
            xr = int(d.x_ready.value)
            yv = int(d.y_valid.value)
            in_fire = bool(xv and xr)
            out_fire = bool(yv and yr)
            if out_fire:
                got_y.append(_s(int(d.y_out.value), DW))
                got_f.append(int(d.sat_flag.value))
            eff = self.mirror.eff()
            await RisingEdge(d.clk)
            self.mirror.edge(we, addr, wdata, ft, commit, in_fire)
            if in_fire:
                rec.append((sent, bool(by_e[sent]), eff))
                sent += 1
            if writing:
                if waddr < 8:
                    waddr += 1
                elif wait > 0:
                    wait -= 1
                else:
                    writing = False
        assert len(got_y) == n, "AXI-Stream sample count mismatch"
        return xq_e, by_e, rec, got_y, got_f

    def check(self, xq_e, by_e, rec, got_y, got_f, ftype, *, unity=False,
              headroom=False, tail_zero=0, silence=False, min_packets=1):
        n_real = len(xq_e) - 1
        F = [k for k in range(len(xq_e)) if not by_e[k]]
        exp_y = [0] * len(xq_e)
        exp_f = [0] * len(xq_e)
        if F:
            metas = [self.registry[rec[k][2]] for k in F]
            assert all(m[3] == ftype for m in metas), "ftype must be constant within one oracle call"
            sigF = np.array([xq_e[k] for k in F], dtype=np.float64) / 2.0 ** svf.DATA_FRAC
            params = dict(fs=FS, ftype=ftype,
                          f0=np.array([m[0] for m in metas]),
                          Q=np.array([m[1] for m in metas]),
                          gain_db=np.array([m[2] for m in metas]))
            ref = svf.svf_bit_accurate(sigF, params, coeff_frac_bits=FRAC)
            j = 0
            for k in range(n_real):
                if by_e[k]:
                    exp_y[k] = int(xq_e[k])
                    exp_f[k] = 0
                else:
                    exp_y[k] = int(ref.y_q[j + 1])
                    exp_f[k] = int(ref.sat_flag[j + 1])
                    j += 1
        else:
            for k in range(n_real):
                exp_y[k] = int(xq_e[k])

        mism = [(k, int(xq_e[k]), by_e[k], exp_y[k], got_y[k], exp_f[k], got_f[k])
                for k in range(n_real)
                if got_y[k] != exp_y[k] or got_f[k] != exp_f[k]]
        for m in mism[:8]:
            self.dut._log.error(
                "MISMATCH k=%d x=%d bypass=%s exp_y=%d got_y=%d exp_f=%d got_f=%d" % m)
        assert len(mism) == 0, \
            "TIER-1 FAIL: %d/%d bit mismatches vs svf_bit_accurate (gate: 0)" % (len(mism), n_real)

        if unity:
            assert all(got_y[k] == int(xq_e[k]) for k in range(n_real)), \
                "0 dB is not bit-exact unity through the band"
            assert not any(got_f[:n_real]), "sat_flag asserted during 0 dB unity"
        if headroom:
            assert not any(got_f[:n_real]), "sat_flag asserted under specified headroom"
        if silence:
            assert not any(got_y[:n_real]) and not any(got_f[:n_real]), \
                "digital silence did not produce exact zero"
        if tail_zero:
            assert not any(got_y[n_real - tail_zero:n_real]) and \
                   not any(got_f[n_real - tail_zero:n_real]), \
                "idle tail not settled to exact 0 (limit cycle?)"
        if min_packets > 1:
            assert len({r[2] for r in rec}) >= min_packets, \
                "mid-stream coefficient swaps did not take effect"
        return exp_y, exp_f


async def _run_case(dut, ftype, f0, Q, gain, sig, *, swap_specs=(), bypass=None,
                    stall_p=0.2, gap_p=0.1, seed=1, **checks):
    h = _Harness(dut)
    await h.reset()
    await h.load_packet(h.packet(f0, Q, gain, ftype))
    xq = [int(v) for v in svf.quantize_signal(np.asarray(sig, dtype=np.float64))]
    if bypass is None:
        bypass = [False] * len(xq)
    swaps = [(t, *h.packet(a, b, c, ftype)) for (t, (a, b, c)) in swap_specs]
    xq_e, by_e, rec, gy, gf = await h.run(xq, bypass, swaps, stall_p, gap_p, seed)
    return h.check(xq_e, by_e, rec, gy, gf, ftype, **checks)


def _impulse(n, amp=1.0):
    x = np.zeros(n); x[0] = amp; return x

def _sine(f, lvl_db, n, phase=0.0):
    return (10.0 ** (lvl_db / 20.0)) * np.sin(2 * np.pi * f * np.arange(n) / FS + phase)

def _grid_f(f, n):
    return round(f * n / FS) * FS / n

def _multitone(n, seed=7, peak_db=-6.0):
    t = np.arange(n) / FS
    freqs = np.geomspace(30.0, min(18000.0, FS * 0.45), 32)
    ph = np.random.default_rng(seed).uniform(0, 2 * np.pi, 32)
    x = np.zeros(n)
    for f, p in zip(freqs, ph):
        x += np.sin(2 * np.pi * f * t + p)
    return x * (10.0 ** (peak_db / 20.0)) / np.max(np.abs(x))

def _noise(n, seed, peak_db=-6.0):
    x = np.random.default_rng(seed).standard_normal(n)
    return x * (10.0 ** (peak_db / 20.0)) / np.max(np.abs(x))

def _square(n, period=128):
    return np.where((np.arange(n) // (period // 2)) % 2 == 0, 1.0, -1.0)

def _saw(n, period=256):
    return 2.0 * ((np.arange(n) % period) / period) - 1.0

def _nyquist(n, amp=0.4):
    return amp * np.where(np.arange(n) % 2 == 0, 1.0, -1.0)

def _bypass_runs(n, seed, p=0.4, maxlen=120):
    rng = random.Random(seed)
    out, cur, left = [], False, 0
    for _ in range(n):
        if left == 0:
            cur = rng.random() < p
            left = rng.randint(1, maxlen)
        out.append(cur); left -= 1
    return out


@cocotb.test()
async def test_impulse_ringout_all_types(dut):
    """FS impulse -> silence ring-out; idle tail must settle to exact 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, ft in enumerate(svf.TYPES):
        await _run_case(dut, ft, 1000.0, 0.7071, 0.0, _impulse(2048),
                        headroom=True, tail_zero=256, seed=10 + i)


@cocotb.test()
async def test_grid_sine_levels(dut):
    """Grid sine at 0/-6/-20/-60/-100 dBFS through a +6 dB bell."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 4096
    fg = _grid_f(1000.0, n)
    for i, lvl in enumerate((0.0, -6.0, -20.0, -60.0, -100.0)):
        _, exp_f = await _run_case(dut, "bell", 1000.0, 2.0, 6.0,
                                   _sine(fg, lvl, n, 0.3),
                                   headroom=(lvl <= -6.0), seed=20 + i)
        if lvl == 0.0:
            assert sum(exp_f) > 0, "0 dBFS +6 dB bell should exercise saturation"


@cocotb.test()
async def test_offgrid_sines_corners(dut):
    """Off-grid drive incl. contract vector-matrix corners."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    corners = [("bell", 20.0, 10.0, 18.0), ("high_shelf", 18000.0, 0.7071, -6.0),
               ("bell", 12000.0, 2.0, 6.0), ("hpf", 40.0, 0.1, 0.0),
               ("low_shelf", 200.0, 10.0, -18.0), ("lpf", 18000.0, 0.7071, 18.0)]
    for i, (ft, f0, q, g) in enumerate(corners):
        await _run_case(dut, ft, f0, q, g, _sine(997.3, -3.0, 2048, 0.1), seed=30 + i)
        await _run_case(dut, ft, f0, q, g, _sine(f0 * 1.013, -3.0, 2048, 0.7), seed=40 + i)


@cocotb.test()
async def test_multitone32_all_types(dut):
    """32-tone log multitone (IMD), -6 dBFS peak, all five types."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    mt = _multitone(4096)
    for i, ft in enumerate(svf.TYPES):
        await _run_case(dut, ft, 1000.0, 0.7071, 0.0, mt, headroom=True, seed=50 + i)
    await _run_case(dut, "bell", 1000.0, 2.0, 6.0, mt, seed=60)


@cocotb.test()
async def test_silence_dc_nyquist(dut):
    """Digital silence, DC (structural HPF DC zero), Nyquist (LPF zero)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _run_case(dut, "bell", 1000.0, 2.0, 6.0, np.zeros(1024),
                    silence=True, headroom=True, seed=70)
    for i, amp in enumerate((0.5, -0.5, 1.0, -1.0)):
        await _run_case(dut, "hpf", 1000.0, 0.7071, 0.0, np.full(1024, amp),
                        tail_zero=256, seed=71 + i)
        await _run_case(dut, "lpf", 1000.0, 0.7071, 0.0, np.full(1024, amp), seed=80 + i)
    await _run_case(dut, "lpf", 1000.0, 0.7071, 0.0, _nyquist(1024),
                    tail_zero=256, seed=90)


@cocotb.test()
async def test_unity_0db(dut):
    """0 dB bell/shelves: BIT-EXACT unity, sat_flag == 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _multitone(2048) + _noise(2048, seed=3, peak_db=-20.0)
    for i, ft in enumerate(("bell", "low_shelf", "high_shelf")):
        await _run_case(dut, ft, 1000.0, 2.0, 0.0, sig, unity=True, seed=100 + i)


@cocotb.test()
async def test_bypass_toggle(dut):
    """Delay-matched bypass: random toggling, all-bypass, bypass-then-filter."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _sine(997.3, -3.0, 2048) + _noise(2048, seed=5, peak_db=-12.0)
    await _run_case(dut, "bell", 1000.0, 2.0, 6.0, sig,
                    bypass=_bypass_runs(2048, seed=11), seed=110)
    await _run_case(dut, "bell", 1000.0, 2.0, 6.0, sig[:512],
                    bypass=[True] * 512, seed=111)
    await _run_case(dut, "bell", 1000.0, 2.0, 6.0, sig,
                    bypass=[True] * 300 + [False] * (2048 - 300), seed=112)


@cocotb.test()
async def test_random_coeff_swaps(dut):
    """Randomized MID-STREAM atomic 8-word swaps under stalls/gaps, all types."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 3072
    sig = _multitone(n, seed=13) + _noise(n, seed=14, peak_db=-12.0)
    for i, ft in enumerate(svf.TYPES):
        rng = random.Random(200 + i)
        trig = sorted(rng.sample(range(64, n - 64), 6))
        specs = [(t, (rng.choice(VM["f0_hz"]), rng.choice(VM["q_values"]),
                      rng.choice(VM["gain_db"]))) for t in trig]
        await _run_case(dut, ft, 1000.0, 0.7071, 0.0, sig, swap_specs=specs,
                        stall_p=0.3, gap_p=0.2, seed=210 + i, min_packets=2)


@cocotb.test()
async def test_backpressure_integrity(dut):
    """Heavy stalls + input gaps: latency/handshake integrity via exact match."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = np.concatenate([_impulse(256), _sine(3141.59, -6.0, 768, 0.2)])
    await _run_case(dut, "lpf", 1000.0, 0.7071, 0.0, sig,
                    stall_p=0.7, gap_p=0.5, seed=220)


@cocotb.test()
async def test_saturation_corners(dut):
    """Hot corners: y AND sat_flag must match the oracle exactly (flags > 0)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    hot = [("bell", 20.0, 10.0, 18.0), ("bell", 1000.0, 10.0, 18.0),
           ("hpf", 1000.0, 0.7071, 18.0), ("lpf", 1000.0, 0.7071, 18.0)]
    for i, (ft, f0, q, g) in enumerate(hot):
        _, exp_f = await _run_case(dut, ft, f0, q, g, _sine(f0, 0.0, 4096), seed=230 + i)
        assert sum(exp_f) > 0, "corner did not exercise saturation in the oracle"


@cocotb.test()
async def test_param_step_midstream(dut):
    """Single parameter step 20 Hz -> 10 kHz mid-stream."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _sine(997.3, -6.0, 2048, 0.4)
    await _run_case(dut, "bell", 20.0, 10.0, 18.0, sig,
                    swap_specs=[(1024, (10000.0, 0.7071, 0.0))],
                    seed=240, min_packets=2)


@cocotb.test()
async def test_square_saw_fullscale(dut):
    """Full-scale square/saw (worst crest) through LPF; exact match incl. flags."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _run_case(dut, "lpf", 1000.0, 0.7071, 0.0, _square(1024), seed=250)
    await _run_case(dut, "lpf", 1000.0, 0.7071, 0.0, _saw(1024), seed=251)
