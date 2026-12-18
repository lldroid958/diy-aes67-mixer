"""Tier-1 (Gate A2) bit-exact scoreboard: compressor_core RTL vs comp_bit_accurate.

docs/13-fpga-dsp-rtl-acceptance-standards.md §1: Tier 1 is BIT-EXACT (0 mismatches,
no epsilon). The ONLY arithmetic oracle is fpga/golden/compressor/comp_model.py
(comp_bit_accurate, frozen Gate A1). y, GR meter (Q9.15) and sat_flag are ALL
compared per accepted sample — the GR trajectory is the §4 dynamic-nonlinear
metric, checked here at 0 tolerance instead of a dB mask.

Coverage: peak + rms detectors, hard/soft knee (0/1/6/24 dB), impulse/burst/
saturation, bypass/freeze, atomic parameter swap mid-stream (incl. detector
flip at a provably zero-state boundary), silence-to-zero, release-to-unity,
backpressure/gaps, frame-boundary commit.

Run (Verilator + cocotb), from repo root (generate the LUT header first):
    python3 fpga/sim/gen_comp_luts.py
    make -f $(cocotb-config --makefiles)/Makefile.sim \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=compressor_core \
        VERILOG_SOURCES=$(pwd)/fpga/rtl/compressor_core.sv \
        MODULE=test_tier1_comp PYTHONPATH=$(pwd)/fpga/sim \
        SIM_BUILD=build/sim_comp EXTRA_ARGS="+incdir+$(pwd)/fpga/rtl -Wno-fatal"
Deps: 1.8 <= cocotb < 2.0, Verilator >= 5 (5.032 compatible), numpy >= 1.24,
pyyaml >= 6.0.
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
    "COMP_MODEL_PATH", str(_FPGA / "golden" / "compressor" / "comp_model.py")))
_spec = importlib.util.spec_from_file_location("comp_model", str(_MODEL_PATH))
cm = importlib.util.module_from_spec(_spec)
sys.modules["comp_model"] = cm
_spec.loader.exec_module(cm)

try:
    import yaml
except ImportError as e:
    raise RuntimeError("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

with open(_FPGA / "golden" / "contracts" / "compressor.yaml") as fh:
    _C = yaml.safe_load(fh)

FS = float(_C["sample_rate_policy"]["bringup_order_hz"][0])      # Phase 1: 48000
VM = _C["vector_matrix"]
DW = cm.DATA_FRAC + 1                                           # 24
EW = cm.GR_FRAC + 10                                            # 25
CW = cm.COEFF_FRAC + 1                                          # 32
DET_CODE = {"peak": 0, "rms": 1}
FRAME = int(FS / 1000)                                          # 48 samples @ 48 kHz

def _u(v, w):
    return int(v) & ((1 << w) - 1)

def _s(v, w):
    v = int(v)
    return v - (1 << w) if v & (1 << (w - 1)) else v

class _CommitMirror:
    """Cycle-exact mirror of the RTL parameter commit FSM ONLY (no arithmetic)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.sh = [0] * 8
        self.act = [0] * 8
        self.sh_det = 0
        self.act_det = 0
        self.pend = False

    def eff(self):
        return (tuple(self.sh), self.sh_det) if self.pend else (tuple(self.act), self.act_det)

    def edge(self, we, addr, wdata, det, commit, in_fire):
        if in_fire and self.pend:
            self.act = list(self.sh)
            self.act_det = self.sh_det
        if we:
            self.sh[addr] = wdata
            self.sh_det = det
        if commit:
            self.pend = True
        elif in_fire and self.pend:
            self.pend = False

class _Harness:
    def __init__(self, dut):
        self.dut = dut
        self.mirror = _CommitMirror()
        self.registry = {}

    def packet(self, threshold_db=-20.0, ratio=4.0, knee_db=6.0, attack_ms=10.0,
               release_ms=100.0, makeup_db=0.0, detector="peak", rms_ms=10.0):
        pk = cm.quantize_params(FS, float(threshold_db), float(ratio), float(knee_db),
                                float(attack_ms), float(release_ms), float(makeup_db),
                                detector, float(rms_ms))
        iq = (pk.T_q, pk.W_q, pk.slope_q, pk.knee_q, pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q)
        key = (iq, DET_CODE[detector])
        self.registry[key] = dict(threshold_db=float(threshold_db), ratio=float(ratio),
                                  knee_db=float(knee_db), attack_ms=float(attack_ms),
                                  release_ms=float(release_ms), makeup_db=float(makeup_db),
                                  detector=detector, rms_ms=float(rms_ms))
        return key

    async def reset(self):
        d = self.dut
        d.rst.value = 1
        d.x_valid.value = 0
        d.x_in.value = 0
        d.y_ready.value = 0
        d.bypass.value = 0
        d.param_we.value = 0
        d.param_addr.value = 0
        d.param_wdata.value = 0
        d.param_det.value = 0
        d.param_commit.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        self.mirror.reset()
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.gr_meter.value) == 0, "gr_meter not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"

    async def _idle_cycle(self, we=0, addr=0, wdata=0, det=0, commit=0):
        d = self.dut
        await FallingEdge(d.clk)
        d.x_valid.value = 0
        d.y_ready.value = 1
        d.bypass.value = 0
        d.param_we.value = we
        d.param_addr.value = addr
        d.param_wdata.value = _u(wdata, CW)
        d.param_det.value = det
        d.param_commit.value = commit
        await RisingEdge(d.clk)
        self.mirror.edge(we, addr, wdata, det, commit, False)

    async def load_packet(self, key):
        iq, det = key
        for a in range(8):
            await self._idle_cycle(we=1, addr=a, wdata=iq[a], det=det)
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
        got_y, got_gr, got_f, rec = [], [], [], []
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

            we = addr = wdata = det = commit = 0
            if not writing and sw_i < len(sw) and sent >= sw[sw_i][0]:
                writing, waddr, cur = True, 0, sw[sw_i]
                sw_i += 1
                wait = rng.randint(0, 4)
            if writing:
                if waddr < 8:
                    we, addr, wdata, det = 1, waddr, cur[1][waddr], cur[2]
                elif wait > 0:
                    pass
                else:
                    commit = 1
            d.param_we.value = we
            d.param_addr.value = addr
            d.param_wdata.value = _u(wdata, CW)
            d.param_det.value = det
            d.param_commit.value = commit

            await Timer(1, units="ns")
            xr = int(d.x_ready.value)
            yv = int(d.y_valid.value)
            in_fire = bool(xv and xr)
            out_fire = bool(yv and yr)
            if out_fire:
                got_y.append(_s(int(d.y_out.value), DW))
                got_gr.append(_s(int(d.gr_meter.value), EW))
                got_f.append(int(d.sat_flag.value))
            eff = self.mirror.eff()
            await RisingEdge(d.clk)
            self.mirror.edge(we, addr, wdata, det, commit, in_fire)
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
        return xq_e, by_e, rec, got_y, got_gr, got_f

    def check(self, xq_e, by_e, rec, got_y, got_gr, got_f, *, unity=False,
              headroom=False, tail_zero=0, silence=False, min_packets=1,
              gr_tail_zero=0, release_monotonic=None):
        n_real = len(xq_e) - 1
        F = [k for k in range(len(xq_e)) if not by_e[k]]
        exp_y = [0] * len(xq_e)
        exp_gr = [0] * len(xq_e)
        exp_f = [0] * len(xq_e)
        if F:
            metas = [self.registry[rec[k][2]] for k in F]
            assert all(m["detector"] == metas[0]["detector"] for m in metas), \
                "detector must be constant within one oracle call (comp_bit_accurate)"
            sigF = np.array([xq_e[k] for k in F], dtype=np.float64) / 2.0 ** cm.DATA_FRAC
            params = dict(fs=FS, detector=metas[0]["detector"])
            for fld in ("threshold_db", "ratio", "knee_db", "attack_ms",
                        "release_ms", "makeup_db", "rms_ms"):
                params[fld] = np.array([m[fld] for m in metas])
            ref = cm.comp_bit_accurate(sigF, params)
            j = 0
            for k in range(n_real):
                if by_e[k]:
                    exp_y[k] = int(xq_e[k])
                    exp_gr[k] = 0
                    exp_f[k] = 0
                else:
                    exp_y[k] = int(ref.y_q[j + 1])
                    exp_gr[k] = int(ref.gr_q[j + 1])
                    exp_f[k] = int(ref.sat_flag[j + 1])
                    j += 1
        else:
            for k in range(n_real):
                exp_y[k] = int(xq_e[k])

        mism = [(k, int(xq_e[k]), by_e[k], exp_y[k], got_y[k],
                 exp_gr[k], got_gr[k], exp_f[k], got_f[k])
                for k in range(n_real)
                if got_y[k] != exp_y[k] or got_gr[k] != exp_gr[k] or got_f[k] != exp_f[k]]
        for m in mism[:8]:
            self.dut._log.error(
                "MISMATCH k=%d x=%d bypass=%s exp_y=%d got_y=%d exp_gr=%d got_gr=%d exp_f=%d got_f=%d" % m)
        assert len(mism) == 0, \
            "TIER-1 FAIL: %d/%d bit mismatches vs comp_bit_accurate (gate: 0)" % (len(mism), n_real)

        if unity:
            assert all(got_y[k] == int(xq_e[k]) for k in range(n_real)), \
                "structural unity is not bit-exact (GR==0, makeup==0)"
            assert not any(got_gr[:n_real]), "GR meter nonzero during structural unity"
            assert not any(got_f[:n_real]), "sat_flag asserted during structural unity"
        if headroom:
            assert not any(got_f[:n_real]), "sat_flag asserted under specified headroom"
        if silence:
            assert not any(got_y[:n_real]) and not any(got_gr[:n_real]) \
                and not any(got_f[:n_real]), "digital silence did not produce exact zero"
        if tail_zero:
            assert not any(got_y[n_real - tail_zero:n_real]) and \
                   not any(got_f[n_real - tail_zero:n_real]), \
                "idle tail not settled to exact 0 (limit cycle?)"
        if gr_tail_zero:
            assert not any(got_gr[n_real - gr_tail_zero:n_real]), \
                "GR release tail did not decay to EXACT zero (1-LSB stall?)"
            assert all(got_y[k] == int(xq_e[k]) for k in range(n_real - gr_tail_zero, n_real)
                       if not by_e[k]), "unity not restored bit-exactly after release"
        if release_monotonic is not None:
            a, b = release_monotonic
            seg = [got_gr[k] for k in range(a, b) if not by_e[k]]
            assert all(x >= y for x, y in zip(seg, seg[1:])), \
                "release tail is not monotonic non-increasing"
            assert seg[0] > seg[-1], "release tail stalled (no decay)"
        if min_packets > 1:
            assert len({r[2] for r in rec}) >= min_packets, \
                "mid-stream parameter swaps did not take effect"
        return exp_y, exp_gr, exp_f

async def _run_case(dut, pkt_kw, sig, *, swap_specs=(), bypass=None,
                    stall_p=0.2, gap_p=0.1, seed=1, **checks):
    h = _Harness(dut)
    await h.reset()
    await h.load_packet(h.packet(**pkt_kw))
    xq = [int(v) for v in cm.quantize_signal(np.asarray(sig, dtype=np.float64))]
    if bypass is None:
        bypass = [False] * len(xq)
    swaps = [(t, *h.packet(**kw)) for (t, kw) in swap_specs]
    xq_e, by_e, rec, gy, ggr, gf = await h.run(xq, bypass, swaps, stall_p, gap_p, seed)
    return h.check(xq_e, by_e, rec, gy, ggr, gf, **checks)

def _impulse(n, amp=1.0):
    x = np.zeros(n); x[0] = amp; return x

def _sine(f, lvl_db, n, phase=0.0):
    return (10.0 ** (lvl_db / 20.0)) * np.sin(2 * np.pi * f * np.arange(n) / FS + phase)

def _grid_f(f, n):
    return round(f * n / FS) * FS / n

def _burst(n, on, off, lvl_db, f=997.0):
    """Gated 997 Hz tone burst (contract burst_tone_hz)."""
    t = np.arange(n) / FS
    gate = ((np.arange(n) % (on + off)) < on).astype(float)
    return gate * (10.0 ** (lvl_db / 20.0)) * np.sin(2 * np.pi * f * t)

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

def _bypass_runs(n, seed, p=0.4, maxlen=120):
    rng = random.Random(seed)
    out, cur, left = [], False, 0
    for _ in range(n):
        if left == 0:
            cur = rng.random() < p
            left = rng.randint(1, maxlen)
        out.append(cur); left -= 1
    return out

def _rand_pkt(rng, detector):
    return dict(threshold_db=rng.choice(VM["threshold_db"]),
                ratio=rng.choice(VM["ratio"]),
                knee_db=rng.choice(VM["knee_db"]),
                attack_ms=rng.choice(VM["attack_ms"]),
                release_ms=rng.choice(VM["release_ms"]),
                makeup_db=rng.choice(VM["makeup_db"]),
                rms_ms=rng.choice([1.0, 10.0, 100.0]),
                detector=detector)

@cocotb.test()
async def test_impulse_ringout_both_detectors(dut):
    """FS impulse -> silence ring-out; y AND GR tails settle to exact 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 5500 if FS <= 48000 else 9600
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det, attack_ms=1.0, release_ms=10.0),
                        _impulse(n), headroom=True, tail_zero=512,
                        gr_tail_zero=512, seed=10 + i)

@cocotb.test()
async def test_burst_tone_knees(dut):
    """997 Hz burst, hard + soft knees (0/1/6/24 dB), both detectors."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _burst(3072, 480, 480, -3.0)
    for i, det in enumerate(cm.DETECTORS):
        for j, w in enumerate((0.0, 1.0, 6.0, 24.0)):
            await _run_case(dut, dict(detector=det, knee_db=w, threshold_db=-20.0,
                                      ratio=4.0, attack_ms=1.0, release_ms=10.0),
                            sig, headroom=True, seed=20 + 10 * i + j)

@cocotb.test()
async def test_grid_sine_levels(dut):
    """Grid sine at 0/-6/-20/-60/-100 dBFS, both detectors (makeup 0: no sat)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 2048
    fg = _grid_f(1000.0, n)
    for i, det in enumerate(cm.DETECTORS):
        for j, lvl in enumerate((0.0, -6.0, -20.0, -60.0, -100.0)):
            await _run_case(dut, dict(detector=det), _sine(fg, lvl, n, 0.3),
                            headroom=True, seed=40 + 10 * i + j)

@cocotb.test()
async def test_saturation_corners(dut):
    """Makeup gain drives output into symmetric saturation; flags must match."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    hot = [dict(threshold_db=0.0, ratio=1.0, knee_db=0.0, makeup_db=24.0),
           dict(threshold_db=0.0, ratio=1.0, knee_db=0.0, makeup_db=12.0),
           dict(threshold_db=-6.0, ratio=2.0, knee_db=6.0, makeup_db=24.0,
                attack_ms=100.0)]
    for i, det in enumerate(cm.DETECTORS):
        for j, kw in enumerate(hot):
            kw = dict(kw, detector=det)
            _, _, exp_f = await _run_case(dut, kw, _sine(997.0, 0.0, 2048),
                                          seed=60 + 10 * i + j)
            assert sum(exp_f) > 0, "corner did not exercise saturation in the oracle"

@cocotb.test()
async def test_silence_dc(dut):
    """Digital silence -> exact zero out AND zero GR; DC both polarities."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det), np.zeros(1024),
                        silence=True, headroom=True, seed=80 + i)
        for j, amp in enumerate((0.5, -0.5)):
            await _run_case(dut, dict(detector=det), np.full(1024, amp),
                            headroom=True, seed=84 + 2 * i + j)

@cocotb.test()
async def test_structural_unity(dut):
    """ratio == 1 (slope 0) and below-threshold (T=0, makeup=0): bit-exact unity."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _multitone(2048) + _noise(2048, seed=3, peak_db=-20.0)
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det, ratio=1.0), sig, unity=True, seed=90 + i)
        await _run_case(dut, dict(detector=det, threshold_db=0.0, makeup_db=0.0),
                        sig, unity=True, seed=94 + i)

@cocotb.test()
async def test_bypass_freeze(dut):
    """Delay-matched bypass: random toggling, all-bypass, bypass-then-compress.
    State freeze is proven by the oracle on the extracted non-bypass subsequence."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = _sine(997.3, -3.0, 2048) + _noise(2048, seed=5, peak_db=-12.0)
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det), sig,
                        bypass=_bypass_runs(2048, seed=11 + i), seed=100 + i)
        await _run_case(dut, dict(detector=det), sig[:512],
                        bypass=[True] * 512, seed=104 + i)
        await _run_case(dut, dict(detector=det), sig,
                        bypass=[True] * 300 + [False] * (2048 - 300), seed=108 + i)

@cocotb.test()
async def test_release_to_unity_no_stall(dut):
    """Hot burst -> quiet tail: GR decays to EXACT zero (fraction saving),
    unity restored bit-exactly; long-tau release monotonic and never stalls."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 6000
    hot = 0.5 * np.sin(2 * np.pi * 997.0 * np.arange(1000) / FS)
    sig = np.concatenate([hot, np.full(n - 1000, 1e-4)])
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det, threshold_db=-40.0, ratio=20.0,
                                  knee_db=0.0, attack_ms=0.1, release_ms=1.0),
                        sig, gr_tail_zero=1024, seed=120 + i)
        # long tau_R = 100 ms: monotonic decay over the release window, no 1-LSB freeze
        await _run_case(dut, dict(detector=det, threshold_db=-40.0, ratio=20.0,
                                  knee_db=0.0, attack_ms=0.1, release_ms=100.0),
                        sig, release_monotonic=(1200, n - 1), seed=124 + i)

@cocotb.test()
async def test_random_param_swaps(dut):
    """Randomized MID-STREAM atomic 8-word swaps under stalls/gaps, both detectors."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 3072
    sig = _multitone(n, seed=13) + _noise(n, seed=14, peak_db=-12.0)
    for i, det in enumerate(cm.DETECTORS):
        rng = random.Random(200 + i)
        trig = sorted(rng.sample(range(64, n - 64), 6))
        specs = [(t, _rand_pkt(rng, det)) for t in trig]
        await _run_case(dut, dict(detector=det), sig, swap_specs=specs,
                        stall_p=0.3, gap_p=0.2, seed=210 + i, min_packets=2)

@cocotb.test()
async def test_detector_swap_zero_state(dut):
    """Atomic detector flip mid-stream at a provably zero-state (silence)
    boundary: prefix silence in mode A, swap, then signal scored in mode B."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    m = 256
    sig = np.concatenate([np.zeros(m), _burst(1536, 480, 480, -3.0)])
    for i, (da, db) in enumerate((("peak", "rms"), ("rms", "peak"))):
        h = _Harness(dut)
        await h.reset()
        ka = h.packet(detector=da)
        kb = h.packet(detector=db)
        await h.load_packet(ka)
        xq = [int(v) for v in cm.quantize_signal(sig)]
        swaps = [(32, kb[0], kb[1])]
        xq_e, by_e, rec, gy, ggr, gf = await h.run(xq, [False] * len(xq), swaps,
                                                   0.2, 0.1, 230 + i)
        sw_pts = [k for k in range(1, m) if rec[k - 1][2] == ka and rec[k][2] == kb]
        assert rec[0][2] == ka and len(sw_pts) == 1 and rec[m][2] == kb, \
            "detector swap did not commit atomically during the silence prefix"
        n_real = len(xq_e) - 1
        assert not any(gy[:m]) and not any(ggr[:m]) and not any(gf[:m]), \
            "silence prefix not exact zero"
        ref = cm.comp_bit_accurate(np.asarray(xq_e[m:], dtype=np.float64) / 2.0 ** cm.DATA_FRAC,
                                   dict(fs=FS, detector=db))
        mism = 0
        for k in range(m, n_real):
            j = k - m + 1
            if gy[k] != int(ref.y_q[j]) or ggr[k] != int(ref.gr_q[j]) \
                    or gf[k] != int(ref.sat_flag[j]):
                mism += 1
                if mism <= 8:
                    dut._log.error("MISMATCH k=%d exp_y=%d got_y=%d exp_gr=%d got_gr=%d"
                                   % (k, ref.y_q[j], gy[k], ref.gr_q[j], ggr[k]))
        assert mism == 0, "TIER-1 FAIL: %d mismatches after detector swap (gate: 0)" % mism

@cocotb.test()
async def test_frame_boundary_commit(dut):
    """Commit on a 48-sample frame boundary with a continuous stream (no gaps)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 2048
    sig = _sine(997.0, -3.0, n)
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det), sig,
                        swap_specs=[(10 * FRAME, dict(detector=det, threshold_db=-40.0,
                                                      ratio=20.0, knee_db=0.0,
                                                      attack_ms=0.1, release_ms=10.0))],
                        stall_p=0.0, gap_p=0.0, seed=240 + i, min_packets=2)

@cocotb.test()
async def test_backpressure_integrity(dut):
    """Heavy stalls + input gaps: latency/handshake integrity via exact match."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    sig = np.concatenate([_impulse(256), _sine(3141.59, -6.0, 768, 0.2)])
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det), sig, stall_p=0.7, gap_p=0.5,
                        seed=250 + i)

@cocotb.test()
async def test_offgrid_multitone_square(dut):
    """Off-grid sine, 32-tone multitone (IMD), full-scale square; both detectors."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for i, det in enumerate(cm.DETECTORS):
        await _run_case(dut, dict(detector=det), _sine(997.3, -3.0, 2048, 0.1),
                        headroom=True, seed=260 + i)
        await _run_case(dut, dict(detector=det, knee_db=24.0),
                        _multitone(2048, seed=17), headroom=True, seed=264 + i)
        await _run_case(dut, dict(detector=det), _square(1024), seed=268 + i)
