"""Tier-1 (Gate A2/B1) bit-exact scoreboard: biquad_cascade_5band RTL vs a
5-stage chain of svf_bit_accurate.

docs/13-fpga-dsp-rtl-acceptance-standards.md §1: Tier 1 is BIT-EXACT (0
mismatches, no epsilon). The ONLY arithmetic oracle is the frozen
fpga/golden/svf_tpt/svf_model.py (svf_bit_accurate). fpga/golden/ is untouched.

Latency accounting: each svf_bit_accurate call carries LATENCY=1 (the band's
output register). The folded cascade computes all 5 bands within ONE sample
period (contract latency_samples:1), so the scoreboard DE-LATENCIES each oracle
call (y_q[1:]) before chaining, then compares the RTL output (1 accepted-sample
latency) against the composed zero-latency chain. Per-band bypass samples are
spliced out of that band's oracle subsequence (state frozen) exactly as in
test_tier1_svf.py. ftype is held constant per band within a case (the oracle
uses a single ftype per call); ftype coverage is achieved across cases / resets.

Run (Verilator + cocotb), from repo root (Phase 1, NUM_CHANNELS=1):
    make -f $(cocotb-config --makefiles)/Makefile.sim \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=biquad_cascade_5band \
        VERILOG_SOURCES="$(pwd)/fpga/rtl/biquad_cascade_5band.sv" \
        MODULE=test_tier1_cascade PYTHONPATH="$PWD/fpga/sim" \
        SIM_BUILD=build/sim_cascade EXTRA_ARGS="-Wno-fatal"

TDM smoke (NUM_CHANNELS=2): add  COMPILE_ARGS="-GNUM_CHANNELS=2"  and set
env NUM_CHANNELS=2 (the test_tdm_two_channels case then runs).

Deps: 1.8 <= cocotb < 2.0, Verilator 5.032 compatible, numpy>=1.24, pyyaml>=6.0.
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
NUM_CHANNELS = int(os.environ.get("NUM_CHANNELS", "1"))
NUM_BANDS = 5
DW = svf.DATA_FRAC + 1                                          # 24
CW = FRAC + 2                                                   # 35
DMAX = svf.DATA_MAX
FT_CODE = {"bell": 0, "low_shelf": 1, "high_shelf": 2, "hpf": 3, "lpf": 4}


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v)
    return v - (1 << w) if v & (1 << (w - 1)) else v


def _clamp(v):
    return max(-DMAX, min(DMAX, int(v)))


class _CommitMirror:
    """Cycle-exact mirror of the per-(channel,band) commit FSM ONLY (no math).
    Identical ordering to svf_tpt_band: act<=sh on in_fire&&pend, then shadow
    write, then commit (commit priority over clear)."""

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
        self.mirror = [[_CommitMirror() for _ in range(NUM_BANDS)]
                       for _ in range(NUM_CHANNELS)]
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
        d.x_chan.value = 0
        d.y_ready.value = 0
        d.bypass.value = 0
        d.band_bypass.value = 0
        d.sat_clear.value = 0
        d.coef_we.value = 0
        d.coef_chan.value = 0
        d.coef_band.value = 0
        d.coef_addr.value = 0
        d.coef_wdata.value = 0
        d.coef_ftype.value = 0
        d.coef_commit.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        for c in range(NUM_CHANNELS):
            for b in range(NUM_BANDS):
                self.mirror[c][b].reset()
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.sat_sticky.value) == 0, "sat_sticky not cleared by reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"

    async def _idle_cycle(self, we=0, chan=0, band=0, addr=0, wdata=0, ft=0, commit=0):
        d = self.dut
        await FallingEdge(d.clk)
        d.x_valid.value = 0
        d.y_ready.value = 1
        d.bypass.value = 0
        d.band_bypass.value = 0
        d.sat_clear.value = 0
        d.coef_we.value = we
        d.coef_chan.value = chan
        d.coef_band.value = band
        d.coef_addr.value = addr
        d.coef_wdata.value = _u(wdata, CW)
        d.coef_ftype.value = ft
        d.coef_commit.value = commit
        await RisingEdge(d.clk)
        self._mirror_edge(we, chan, band, addr, wdata, ft, commit, False, 0)

    def _mirror_edge(self, we, wchan, wband, addr, wdata, ft, commit, in_fire, xchan):
        for c in range(NUM_CHANNELS):
            for b in range(NUM_BANDS):
                self.mirror[c][b].edge(
                    bool(we and wchan == c and wband == b), addr, wdata, ft,
                    bool(commit and wchan == c and wband == b),
                    bool(in_fire and xchan == c))

    async def load_packet(self, chan, band, key):
        iq, ft = key
        for a in range(8):
            await self._idle_cycle(we=1, chan=chan, band=band, addr=a, wdata=iq[a], ft=ft)
        await self._idle_cycle(chan=chan, band=band, commit=1)
        await self._idle_cycle()

    async def run(self, xq, chans, bypass, band_byp, swaps, stall_p, gap_p, seed):
        d = self.dut
        rng = random.Random(seed)
        n = len(xq)
        sw = sorted(swaps, key=lambda t: t[0])
        sw_i = 0
        writing = False
        waddr = 0
        cur = None
        wait = 0
        sent = 0
        got_y, got_f, got_c, rec = [], [], [], []
        prev_yv, prev_yr, prev_y, prev_sat = 0, 1, 0, 0
        cyc = 0
        while sent < n or len(got_y) < n:
            cyc += 1
            if cyc > 80 * n + 20000:
                raise RuntimeError("stream timeout (handshake deadlock?)")
            await FallingEdge(d.clk)
            draining = sent >= n
            yr = 1 if draining else (0 if rng.random() < stall_p else 1)
            d.y_ready.value = yr
            xv = 1 if (not draining and rng.random() >= gap_p) else 0
            d.x_valid.value = xv
            d.x_in.value = _u(xq[sent], DW) if xv else 0
            xc = int(chans[sent]) if not draining else 0
            d.x_chan.value = xc
            d.bypass.value = int(bypass[sent]) if xv else 0
            d.band_bypass.value = int(band_byp[sent]) if xv else 0
            d.sat_clear.value = 0

            we = wchan = wband = addr = wdata = ft = commit = 0
            if not writing and sw_i < len(sw) and sent >= sw[sw_i][0]:
                writing, waddr, cur = True, 0, sw[sw_i]
                sw_i += 1
                wait = rng.randint(0, 4)
            if writing:
                _, wc, wb, key = cur
                wchan, wband = wc, wb
                if waddr < 8:
                    we, addr, wdata, ft = 1, waddr, key[0][waddr], key[1]
                elif wait > 0:
                    pass
                else:
                    commit = 1
            d.coef_we.value = we
            d.coef_chan.value = wchan
            d.coef_band.value = wband
            d.coef_addr.value = addr
            d.coef_wdata.value = _u(wdata, CW)
            d.coef_ftype.value = ft
            d.coef_commit.value = commit

            await Timer(1, units="ns")
            xr = int(d.x_ready.value)
            yv = int(d.y_valid.value)
            yo = _s(int(d.y_out.value), DW)
            sf = int(d.sat_flag.value)
            yc = int(d.y_chan.value)
            # explicit AXI hold-under-stall check
            if prev_yv and not prev_yr:
                assert yv == 1, "y_valid dropped under backpressure"
                assert yo == prev_y and sf == prev_sat, "payload changed under backpressure"
            if xr:
                assert (not yv) or yr, "x_ready asserted into an occupied, unready slot"
            in_fire = bool(xv and xr)
            out_fire = bool(yv and yr)
            if out_fire:
                got_y.append(yo)
                got_f.append(sf)
                got_c.append(yc)
            effs = tuple(self.mirror[xc][b].eff() for b in range(NUM_BANDS))
            byp_eff = int(band_byp[sent]) | (0x1F if bypass[sent] else 0) if not draining else 0
            await RisingEdge(d.clk)
            self._mirror_edge(we, wchan, wband, addr, wdata, ft, commit, in_fire, xc)
            if in_fire:
                rec.append((xc, byp_eff, effs))
                sent += 1
            prev_yv, prev_yr, prev_y, prev_sat = yv, yr, yo, sf
            if writing:
                if waddr < 8:
                    waddr += 1
                elif wait > 0:
                    wait -= 1
                else:
                    writing = False
        assert len(got_y) == n, "AXI-Stream sample count mismatch"
        return rec, got_y, got_f, got_c

    def check(self, xq, rec, got_y, got_f, got_c, *, unity=False, headroom=False,
              tail_zero=0, silence=False, min_packets=1):
        n = len(xq)
        exp_y = [0] * n
        exp_f = [0] * n
        exp_c = [0] * n
        for c in range(NUM_CHANNELS):
            K = [k for k in range(n) if rec[k][0] == c]
            if not K:
                continue
            u = [_clamp(xq[k]) for k in K]
            fl = [0] * len(K)
            for b in range(NUM_BANDS):
                F = [j for j in range(len(K)) if not ((rec[K[j]][1] >> b) & 1)]
                un = list(u)
                if F:
                    metas = [self.registry[rec[K[j]][2][b]] for j in F]
                    fts = {m[3] for m in metas}
                    assert len(fts) == 1, "ftype must be constant per band within one oracle call"
                    ft = metas[0][3]
                    m = len(F)
                    sig = np.array([u[j] for j in F] + [0], dtype=np.float64) / 2.0 ** svf.DATA_FRAC
                    params = dict(
                        fs=FS, ftype=ft,
                        f0=np.array([mm[0] for mm in metas] + [metas[-1][0]]),
                        Q=np.array([mm[1] for mm in metas] + [metas[-1][1]]),
                        gain_db=np.array([mm[2] for mm in metas] + [metas[-1][2]]))
                    ref = svf.svf_bit_accurate(sig, params, coeff_frac_bits=FRAC)
                    for idx, j in enumerate(F):
                        un[j] = int(ref.y_q[idx + 1])
                        fl[j] |= int(ref.sat_flag[idx + 1])
                u = un
            for j, k in enumerate(K):
                exp_y[k] = u[j]
                exp_f[k] = fl[j]
                exp_c[k] = c

        mism = [(k, int(xq[k]), rec[k][0], exp_y[k], got_y[k], exp_f[k], got_f[k],
                 exp_c[k], got_c[k])
                for k in range(n)
                if got_y[k] != exp_y[k] or got_f[k] != exp_f[k] or got_c[k] != exp_c[k]]
        for m in mism[:8]:
            self.dut._log.error(
                "MISMATCH k=%d x=%d ch=%d exp_y=%d got_y=%d exp_f=%d got_f=%d exp_c=%d got_c=%d" % m)
        assert len(mism) == 0, \
            "TIER-1 FAIL: %d/%d bit mismatches vs svf_bit_accurate chain (gate: 0)" % (len(mism), n)

        if unity:
            assert all(got_y[k] == _clamp(xq[k]) for k in range(n)), "0 dB strip not bit-exact unity"
            assert not any(got_f), "sat_flag asserted during unity"
        if headroom:
            assert not any(got_f), "sat_flag asserted under specified headroom"
        if silence:
            assert not any(got_y) and not any(got_f), "digital silence did not produce exact zero"
        if tail_zero:
            assert not any(got_y[n - tail_zero:n]) and not any(got_f[n - tail_zero:n]), \
                "idle tail not settled to exact 0 (limit cycle?)"
        if min_packets > 1:
            seen = {(b, rec[k][2][b]) for k in range(n) for b in range(NUM_BANDS)}
            assert len(seen) >= min_packets, "mid-stream coefficient swaps did not take effect"
        # sticky status must equal the cumulative OR of per-sample flags
        sticky = int(self.dut.sat_sticky.value)
        assert sticky == (1 if any(exp_f) else 0), "sat_sticky != OR of per-sample sat_flag"
        return exp_y, exp_f


async def _run_case(dut, strip, sig, *, swap_specs=(), bypass=None, band_byp=None,
                    stall_p=0.2, gap_p=0.1, seed=1, chans=None, **checks):
    """strip: list of 5 (f0, Q, gain_db, ftype) tuples (slot0 HPF, slots1-4 PEQ)."""
    h = _Harness(dut)
    await h.reset()
    keys = [h.packet(*spec) for spec in strip]
    for b in range(NUM_BANDS):
        await h.load_packet(0, b, keys[b])
    xq = [int(v) for v in svf.quantize_signal(np.asarray(sig, dtype=np.float64))]
    n = len(xq)
    if bypass is None:
        bypass = [False] * n
    if band_byp is None:
        band_byp = [0] * n
    if chans is None:
        chans = [0] * n
    swaps = [(t, c, b, h.packet(a, q, g, strip[b][3]))
             for (t, c, b, (a, q, g)) in swap_specs]
    rec, gy, gf, gc = await h.run(xq, chans, bypass, band_byp, swaps, stall_p, gap_p, seed)
    return h.check(xq, rec, gy, gf, gc, **checks)


# ---- signal generators (same classes as test_tier1_svf.py) ------------------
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


# Default strip: HPF + 4 PEQ (bell), moderate settings.
def _strip(hpf=(40.0, 0.7071, 0.0), peq=None):
    if peq is None:
        peq = [(200.0, 0.7071, 0.0), (1000.0, 2.0, 0.0),
               (4000.0, 0.7071, 0.0), (12000.0, 0.7071, 0.0)]
    return [(hpf[0], hpf[1], hpf[2], "hpf")] + [(a, q, g, "bell") for (a, q, g) in peq]


@cocotb.test()
async def test_impulse_ringout_strip(dut):
    """FS impulse -> silence through HPF+4 unity PEQ; idle tail settles to exact 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 3500 if FS <= 48000 else 6400
    await _run_case(dut, _strip(), _impulse(n), headroom=True, tail_zero=256, seed=10)


@cocotb.test()
async def test_grid_sine_levels(dut):
    """Grid sine 0/-6/-20/-60/-100 dBFS through a +6 dB PEQ strip."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 4096
    fg = _grid_f(1000.0, n)
    strip = _strip(peq=[(200.0, 0.7071, 0.0), (1000.0, 2.0, 6.0),
                        (4000.0, 0.7071, 0.0), (12000.0, 0.7071, 0.0)])
    for i, lvl in enumerate((0.0, -6.0, -9.0, -20.0, -60.0, -100.0)):
        _, exp_f = await _run_case(dut, strip, _sine(fg, lvl, n, 0.3),
                                   headroom=(lvl <= -9.0), seed=20 + i)
        if lvl == 0.0:
            assert sum(exp_f) > 0, "0 dBFS +6 dB strip should exercise saturation"


@cocotb.test()
async def test_offgrid_corners_mixed_types(dut):
    """Contract vector-matrix corners; HPF + bell/shelf PEQ slots, off-grid drive."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strip = [(40.0, 0.1, 0.0, "hpf"),
             (20.0, 10.0, 18.0, "bell"),
             (18000.0, 0.7071, -6.0, "high_shelf"),
             (200.0, 10.0, -18.0, "low_shelf"),
             (12000.0, 2.0, 6.0, "bell")]
    await _run_case(dut, strip, _sine(997.3, -3.0, 2048, 0.1), seed=30)
    await _run_case(dut, strip, _sine(1013.0, -3.0, 2048, 0.7), seed=31)


@cocotb.test()
async def test_multitone32(dut):
    """32-tone log multitone (IMD), -6 dBFS peak, through the strip."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _run_case(dut, _strip(), _multitone(4096), headroom=True, seed=50)


@cocotb.test()
async def test_silence_dc_nyquist(dut):
    """Digital silence; DC through HPF (structural DC zero); Nyquist via LPF slot."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _run_case(dut, _strip(), np.zeros(1024), silence=True, headroom=True, seed=70)
    n_dc = 4800 if FS <= 48000 else 9600
    for i, amp in enumerate((0.5, -0.5, 1.0, -1.0)):
        await _run_case(dut, _strip(), np.full(n_dc, amp), tail_zero=256, seed=71 + i)
    lpf_strip = _strip()
    lpf_strip[4] = (18000.0, 0.7071, 0.0, "lpf")     # datapath coverage: LPF in a slot
    await _run_case(dut, lpf_strip, _nyquist(1024), tail_zero=256, seed=90)


@cocotb.test()
async def test_unity_0db(dut):
    """All 5 slots 0 dB bell/shelf: BIT-EXACT unity, sat_flag == 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _multitone(2048) + _noise(2048, seed=3, peak_db=-20.0)
    unity = [(1000.0, 2.0, 0.0, "bell"), (200.0, 0.7071, 0.0, "low_shelf"),
             (1000.0, 2.0, 0.0, "bell"), (8000.0, 0.7071, 0.0, "high_shelf"),
             (4000.0, 2.0, 0.0, "bell")]
    await _run_case(dut, unity, sig, unity=True, seed=100)


@cocotb.test()
async def test_bypass_toggle(dut):
    """Whole-strip + per-band bypass toggling (delay-matched, state frozen)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _sine(997.3, -3.0, 2048) + _noise(2048, seed=5, peak_db=-12.0)
    strip = _strip(peq=[(200.0, 0.7071, 0.0), (1000.0, 2.0, 6.0),
                        (4000.0, 0.7071, 0.0), (12000.0, 0.7071, 0.0)])
    await _run_case(dut, strip, sig, bypass=_bypass_runs(2048, seed=11), seed=110)
    await _run_case(dut, strip, sig[:512], bypass=[True] * 512, seed=111)
    rng = random.Random(12)
    bb = [rng.choice([0, 0x02, 0x08, 0x10, 0x1F]) for _ in range(2048)]
    await _run_case(dut, strip, sig, band_byp=bb, seed=112)
    await _run_case(dut, strip, sig, bypass=[True] * 300 + [False] * (2048 - 300), seed=113)


@cocotb.test()
async def test_random_coeff_swaps(dut):
    """Randomized MID-STREAM atomic 8-word swaps on random bands under stalls/gaps."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 3072
    sig = _multitone(n, seed=13) + _noise(n, seed=14, peak_db=-12.0)
    strip = _strip()
    rng = random.Random(200)
    trig = sorted(rng.sample(range(64, n - 64), 8))
    specs = [(t, 0, rng.randrange(NUM_BANDS),
              (rng.choice(VM["f0_hz"]), rng.choice(VM["q_values"]), rng.choice(VM["gain_db"])))
             for t in trig]
    await _run_case(dut, strip, sig, swap_specs=specs, stall_p=0.3, gap_p=0.2,
                    seed=210, min_packets=3)


@cocotb.test()
async def test_backpressure_integrity(dut):
    """Heavy stalls + input gaps: latency/handshake integrity via exact match."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = np.concatenate([_impulse(256), _sine(3141.59, -6.0, 768, 0.2)])
    await _run_case(dut, _strip(), sig, stall_p=0.7, gap_p=0.5, seed=220)


@cocotb.test()
async def test_saturation_corners(dut):
    """Hot corners: y AND sat_flag must match the oracle exactly (flags > 0)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    hot = [(40.0, 0.7071, 0.0, "hpf"), (20.0, 10.0, 18.0, "bell"),
           (1000.0, 10.0, 18.0, "bell"), (4000.0, 0.7071, 0.0, "bell"),
           (12000.0, 0.7071, 0.0, "bell")]
    _, exp_f = await _run_case(dut, hot, _sine(1000.0, 0.0, 4096), seed=230)
    assert sum(exp_f) > 0, "corner did not exercise saturation in the oracle"


@cocotb.test()
async def test_param_step_midstream(dut):
    """Single parameter step 20 Hz -> 10 kHz mid-stream on a PEQ band."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _sine(997.3, -6.0, 2048, 0.4)
    strip = _strip(peq=[(20.0, 10.0, 18.0), (1000.0, 2.0, 0.0),
                        (4000.0, 0.7071, 0.0), (12000.0, 0.7071, 0.0)])
    await _run_case(dut, strip, sig, swap_specs=[(1024, 0, 1, (10000.0, 0.7071, 0.0))],
                    seed=240, min_packets=2)


@cocotb.test()
async def test_square_saw_fullscale(dut):
    """Full-scale square/saw (worst crest) through the strip; exact match incl. flags."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _run_case(dut, _strip(), _square(1024), seed=250)
    await _run_case(dut, _strip(), _saw(1024), seed=251)


@cocotb.test()
async def test_input_clamp_and_sticky_clear(dut):
    """Raw -8388608 clamps to -8388607 (unity strip); sat_clear clears sticky."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()
    unity = [(1000.0, 2.0, 0.0, "bell")] * NUM_BANDS
    keys = [h.packet(*s) for s in unity]
    for b in range(NUM_BANDS):
        await h.load_packet(0, b, keys[b])
    xq = [-8388608, 8388607, -8388607, 0, 12345]
    rec, gy, gf, gc = await h.run(xq, [0] * 5, [False] * 5, [0] * 5, [], 0.2, 0.1, 300)
    h.check(xq, rec, gy, gf, gc, unity=True)
    # exercise sat_clear on the sticky bit
    d = dut
    await FallingEdge(d.clk)
    d.sat_clear.value = 1
    d.x_valid.value = 0
    await RisingEdge(d.clk)
    await FallingEdge(d.clk)
    d.sat_clear.value = 0
    await RisingEdge(d.clk)
    await FallingEdge(d.clk)
    assert int(d.sat_sticky.value) == 0, "sat_clear did not clear sat_sticky"


@cocotb.test()
async def test_reset_midstream(dut):
    """Mid-stream synchronous reset clears state/banks/sticky; reload re-verifies."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()
    strip = _strip()
    keys = [h.packet(*s) for s in strip]
    for b in range(NUM_BANDS):
        await h.load_packet(0, b, keys[b])
    sig = _sine(997.3, -3.0, 512)
    xq = [int(v) for v in svf.quantize_signal(sig)]
    await h.run(xq, [0] * 512, [False] * 512, [0] * 512, [], 0.2, 0.1, 310)
    await h.reset()                       # abort mid-stream, clear everything
    for b in range(NUM_BANDS):
        await h.load_packet(0, b, keys[b])
    rec, gy, gf, gc = await h.run(xq, [0] * 512, [False] * 512, [0] * 512, [], 0.2, 0.1, 311)
    h.check(xq, rec, gy, gf, gc)


@cocotb.test()
async def test_ftype_reload_after_reset(dut):
    """ftype change coverage across resets (oracle: one ftype per call)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for ft in ("hpf", "lpf", "bell", "low_shelf", "high_shelf"):
        h = _Harness(dut)
        await h.reset()
        strip = [(1000.0, 0.7071, 0.0, ft)] * NUM_BANDS
        keys = [h.packet(*s) for s in strip]
        for b in range(NUM_BANDS):
            await h.load_packet(0, b, keys[b])
        sig = _sine(997.3, -6.0, 1024, 0.2)
        xq = [int(v) for v in svf.quantize_signal(sig)]
        rec, gy, gf, gc = await h.run(xq, [0] * 1024, [False] * 1024, [0] * 1024,
                                      [], 0.2, 0.1, 320)
        h.check(xq, rec, gy, gf, gc)


@cocotb.test()
async def test_tdm_two_channels(dut):
    """TDM fan-out (NUM_CHANNELS>=2): interleaved slots, independent coeff sets."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if NUM_CHANNELS < 2:
        dut._log.info("SKIPPED test_tdm_two_channels (NUM_CHANNELS=1; "
                      "recompile with -GNUM_CHANNELS=2 and set env NUM_CHANNELS=2)")
        return
    h = _Harness(dut)
    await h.reset()
    stripA = _strip()
    stripB = _strip(hpf=(80.0, 0.7071, 0.0),
                    peq=[(300.0, 2.0, 6.0), (1500.0, 0.7071, -6.0),
                         (5000.0, 2.0, 3.0), (10000.0, 0.7071, 0.0)])
    for c, strip in ((0, stripA), (1, stripB)):
        for b in range(NUM_BANDS):
            await h.load_packet(c, b, h.packet(*strip[b]))
    n = 2048
    sig = _multitone(n, seed=21) + _noise(n, seed=22, peak_db=-12.0)
    xq = [int(v) for v in svf.quantize_signal(sig)]
    chans = [k % NUM_CHANNELS for k in range(n)]
    rec, gy, gf, gc = await h.run(xq, chans, [False] * n, [0] * n, [], 0.3, 0.2, 330)
    h.check(xq, rec, gy, gf, gc)
