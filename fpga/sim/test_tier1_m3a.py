"""Tier-1 (Gate A2/B1) END-TO-END bit-exact scoreboard: m3a_pilot_top RTL vs the
chained frozen oracles svf_bit_accurate -> comp_bit_accurate -> crossbar_bit_accurate.

docs/13-fpga-dsp-rtl-acceptance-standards.md Sec.1: Tier 1 is BIT-EXACT (0 mismatches,
no epsilon). The ONLY arithmetic oracles are the frozen fpga/golden/ models;
fpga/golden/ and the three module RTLs are untouched.

LATENCY (declared, exact): M3A_LATENCY_SAMPLES = 3 accepted frames = EQ(1)+COMP(1)+
XB(1). Output beat k = route_k(comp(eq(x[k]))). The EQ and COMP oracle calls are
DE-LATENCED (y_q[1:]) before chaining; the crossbar oracle keeps its +1 (output beat
k == crossbar_bit_accurate(...).y_q[k+1]) and the input record is padded with ONE zero
frame. got[k] <-> y_q[k+1], k = 0..n-1. Additive clock pipeline latency adds NO
sample-index shift (verified beat-exact + a constant wall-clock-delay probe).

GEOMETRY (N_SRC free): N_SRC > NUM_CHANNELS ties the extra crossbar sources to 0
(mute); N_SRC < NUM_CHANNELS leaves the extra strip outputs computed but unrouted
(still checked on sat_strip / gr_meter). check() models both; the N_SRC==NUM_CHANNELS
hard assert is removed. Dedicated cases test_src_gt_channels_muted_tie /
test_src_lt_channels_unrouted run when elaborated with the matching geometry.

COMMIT SEMANTICS (unified): a cfg_commit issued after top frame j-1 acceptance and
before frame j acceptance (idle cycle) is effective for top input frame j for ALL
three blocks. A SAME-EDGE commit (cfg_commit && in_fire on the acceptance edge of
frame j) is effective for frame j+1 (strictly-after semantics); test_same_edge_commit
exercises this for EQ, COMP and ROUTE and checks first-change == commit_frame+1.
EQ/COMP mirrors use top-frame-granularity pend semantics; ROUTE commits are recorded
with target = frames-accepted-at-commit (+1 when same-edge). Host spacing: ROUTE
>= max(RAMP,4), COMP >= 4 frames; EQ back-to-back to distinct (chan,band) allowed.
ftype is constant per band within a case and detector constant per channel within a
case (oracle API limitation); ftype/detector coverage is across cases.

SIGNAL MATRIX (docs/13 Sec.5): silence/DC, impulse ring-out, grid/off-grid sine
levels, 32-tone multitone, white noise, full-scale square AND saw, pink noise,
controlled crest (low ~3 dB / high ~18 dB), and a long mixed soak. Every case logs
its PRNG seed(s). test_mutation_negative_control verifies check() FAILS on an
injected single-word flip (y and GR) and passes again after restore.

Run (Verilator + cocotb), from repo root. Generate the COMP LUT header first:
    python3 fpga/sim/gen_comp_luts.py
    make -f "$(cocotb-config --makefiles)/Makefile.sim" \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_pilot_top \
        VERILOG_SOURCES="$PWD/fpga/rtl/biquad_cascade_5band.sv \
            $PWD/fpga/rtl/compressor_core.sv $PWD/fpga/rtl/tdm_crossbar_router.sv \
            $PWD/fpga/rtl/m3a_pilot_top.sv" \
        MODULE=test_tier1_m3a PYTHONPATH="$PWD/fpga/sim" \
        SIM_BUILD=build/sim_m3a EXTRA_ARGS="+incdir+$PWD/fpga/rtl -Wno-fatal"
96 kHz corner:  M3A_FS=96000 M3A_RAMP=192 ... EXTRA_ARGS="... -GFS_HZ=96000 -GRAMP_SAMPLES=192"
32-strip pilot: M3A_NUM_CHANNELS=32 M3A_N_SRC=32 M3A_N_DST=32 ... -GNUM_CHANNELS=32 -GN_SRC=32 -GN_DST=32
Watchdog ramp:  M3A_RAMP=4 ... -GRAMP_SAMPLES=4
Muted tie:      M3A_NUM_CHANNELS=4 M3A_N_SRC=6 M3A_N_DST=4 ... -GNUM_CHANNELS=4 -GN_SRC=6 -GN_DST=4
Unrouted strips:M3A_NUM_CHANNELS=4 M3A_N_SRC=2 M3A_N_DST=4 ... -GNUM_CHANNELS=4 -GN_SRC=2 -GN_DST=4
Deps: 1.8 <= cocotb < 2.0, Verilator >= 5, numpy >= 1.24, pyyaml >= 6.0.
"""
from __future__ import annotations

import importlib.util
import inspect
import logging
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
_LOG = logging.getLogger("cocotb.m3a.scoreboard")


def _load(name, env, default):
    p = Path(os.environ.get(env, str(default)))
    spec = importlib.util.spec_from_file_location(name, str(p))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


svf = _load("svf_model", "SVF_MODEL_PATH", _FPGA / "golden" / "svf_tpt" / "svf_model.py")
cm = _load("comp_model", "COMP_MODEL_PATH", _FPGA / "golden" / "compressor" / "comp_model.py")
m = _load("crossbar_model", "CROSSBAR_MODEL_PATH", _FPGA / "golden" / "tdm_crossbar" / "crossbar_model.py")

try:
    import yaml
except ImportError as e:
    raise RuntimeError("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

with open(_FPGA / "golden" / "contracts" / "biquad_cascade.yaml") as fh:
    _C_EQ = yaml.safe_load(fh)
with open(_FPGA / "golden" / "contracts" / "compressor.yaml") as fh:
    _C_CP = yaml.safe_load(fh)
with open(_FPGA / "golden" / "contracts" / "tdm_crossbar_router.yaml") as fh:
    _C_XB = yaml.safe_load(fh)

FS = float(os.environ.get("M3A_FS", "48000"))
NUM_CHANNELS = int(os.environ.get("M3A_NUM_CHANNELS", "4"))
N_SRC = int(os.environ.get("M3A_N_SRC", str(NUM_CHANNELS)))
N_DST = int(os.environ.get("M3A_N_DST", str(NUM_CHANNELS)))
RAMP = int(os.environ.get("M3A_RAMP", str(m.RAMP_SAMPLES[int(FS)])))
SEQ_BAND = int(os.environ.get("M3A_SEQ_BAND", "1"))
SEQ_MAC = int(os.environ.get("M3A_SEQ_MAC", "1"))
FRAC = int(os.environ.get("COEFF_FRAC", str(svf.COEFF_FRAC_DEFAULT)))
# N_SRC is free: N_SRC > NUM_CHANNELS ties extra crossbar sources to 0 (mute);
# N_SRC < NUM_CHANNELS leaves extra strip outputs computed but unrouted (still
# visible on sat_strip / gr_meter). The scoreboard models both (see check()).
N_ROUTE_SRC = min(N_SRC, NUM_CHANNELS)   # strip-driven crossbar sources
assert int(_C_XB["interface"]["latency_samples"]) == m.LATENCY == 1
assert int(_C_EQ["interface"]["latency_samples"]) == svf.LATENCY == 1
assert int(_C_CP["interface"]["latency_samples"]) == cm.LATENCY == 1

NUM_BANDS = 5
DW = svf.DATA_FRAC + 1                       # 24
CW_EQ = FRAC + 2                             # 35
CW_CP = cm.COEFF_FRAC + 1                    # 32
GW = cm.GR_FRAC + 10                         # 25
DMAX = svf.DATA_MAX
UNITY = m.UNITY_Q
LATENCY = 3                                  # EQ(1)+COMP(1)+XB(1), declared
VM_EQ = _C_EQ["vector_matrix"]
VM_CP = _C_CP["vector_matrix"]
VM_XB = _C_XB["vector_matrix"]
MID_OFF = int(VM_XB["commit_mid_block_offset"])
FT_CODE = {"bell": 0, "low_shelf": 1, "high_shelf": 2, "hpf": 3, "lpf": 4}
DET_CODE = {"peak": 0, "rms": 1}
BIG = NUM_CHANNELS > 8                       # 32-strip run: reduced frame counts / subset


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v) & ((1 << w) - 1)
    return v - (1 << w) if v & (1 << (w - 1)) else v


def _clamp(v):
    return max(-DMAX, min(DMAX, int(v)))


def pack_frame(vals):
    acc = 0
    for c, v in enumerate(vals):
        acc |= _u(v, DW) << (DW * c)
    return acc


def unpack_frame(word, n):
    return [_s(int(word) >> (DW * d), DW) for d in range(n)]


def unpack_bits(word, n):
    return [(int(word) >> d) & 1 for d in range(n)]


def _crest_db(x):
    """Crest factor (dB) of a frame-domain signal array (peak / RMS)."""
    x = np.asarray(x, dtype=float)
    pk = float(np.max(np.abs(x)))
    rms = float(np.sqrt(np.mean(x * x)))
    return 20.0 * np.log10(max(pk, 1e-30) / max(rms, 1e-30))


class _EqMirror:
    """Cycle-exact mirror of the per-(channel,band) EQ commit FSM (no arithmetic)."""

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


class _CpMirror:
    """Top-frame-granularity mirror of the COMP commit (scheduler makes it EQ-like)."""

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
        self.eq_mirror = [[_EqMirror() for _ in range(NUM_BANDS)] for _ in range(NUM_CHANNELS)]
        self.cp_mirror = [_CpMirror() for _ in range(NUM_CHANNELS)]
        self.reg_eq = {}
        self.reg_cp = {}
        self.shadow = [[0] * N_SRC for _ in range(N_DST)]
        self.route_commits = []          # (target_frame, words snapshot)
        self.sent = 0
        self.cyc = 0
        self.stop_mon = False
        self.got_y, self.got_f, self.got_strip, self.got_gr, self.out_cyc = [], [], [], [], []
        self.in_cyc = []
        self.rec_eq = []                 # per frame: [chan][band] effective key
        self.rec_cp = []                 # per frame: [chan] effective key
        self.rec_byp = []                # per frame: [chan] effective band mask
        self.rec_bypc = []               # per frame: [chan] comp bypass

    # ---- packet builders (frozen quantizers) ----
    def eqkey(self, spec):
        f0, Q, g, ft = spec
        iq = svf.quantize_coeffs(float(f0), float(Q), float(g), ft, FS, FRAC).iq
        key = (tuple(int(v) for v in iq), FT_CODE[ft])
        self.reg_eq[key] = (float(f0), float(Q), float(g), ft)
        return key

    def cpkey(self, kw):
        pk = cm.quantize_params(FS, float(kw["threshold_db"]), float(kw["ratio"]),
                                float(kw["knee_db"]), float(kw["attack_ms"]),
                                float(kw["release_ms"]), float(kw["makeup_db"]),
                                kw["detector"], float(kw["rms_ms"]))
        iq = (pk.T_q, pk.W_q, pk.slope_q, pk.knee_q, pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q)
        key = (iq, DET_CODE[kw["detector"]])
        self.reg_cp[key] = dict(kw)
        return key

    async def reset(self):
        d = self.dut
        d.rst.value = 1
        d.x_valid.value = 0
        d.x_in.value = 0
        d.y_ready.value = 0
        d.hard_mute.value = 0
        d.bypass_eq.value = 0
        d.bypass_band.value = 0
        d.bypass_comp.value = 0
        d.sat_clear.value = 0
        d.cfg_we.value = 0
        d.cfg_block.value = 0
        d.cfg_chan.value = 0
        d.cfg_band.value = 0
        d.cfg_src.value = 0
        d.cfg_addr.value = 0
        d.cfg_wdata.value = 0
        d.cfg_ftype.value = 0
        d.cfg_det.value = 0
        d.cfg_commit.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        for c in range(NUM_CHANNELS):
            for b in range(NUM_BANDS):
                self.eq_mirror[c][b].reset()
            self.cp_mirror[c].reset()
        self.shadow = [[0] * N_SRC for _ in range(N_DST)]
        self.route_commits = []
        self.sent = 0
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.sat_strip.value) == 0, "sat_strip not cleared by reset"
        assert int(d.gr_meter.value) == 0, "gr_meter not cleared by reset"
        assert int(d.sat_sticky.value) == 0, "sat_sticky not cleared by reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"

    def _mirror_idle(self, we, block, chan, band, src, addr, wdata, ft, det, commit):
        for c in range(NUM_CHANNELS):
            for b in range(NUM_BANDS):
                self.eq_mirror[c][b].edge(
                    bool(we and block == 0 and chan == c and band == b),
                    addr, wdata, ft,
                    bool(commit and block == 0 and chan == c and band == b), False)
            self.cp_mirror[c].edge(
                bool(we and block == 1 and chan == c), addr, wdata, det,
                bool(commit and block == 1 and chan == c), False)
        if we and block == 2:
            self.shadow[chan][src] = 0 if wdata < 0 else int(wdata)
        if commit and block == 2:
            self.route_commits.append((self.sent, [row[:] for row in self.shadow]))

    async def _idle(self, we=0, block=0, chan=0, band=0, src=0, addr=0, wdata=0,
                    ft=0, det=0, commit=0):
        d = self.dut
        await FallingEdge(d.clk)
        d.x_valid.value = 0
        d.y_ready.value = 1
        d.cfg_we.value = we
        d.cfg_block.value = block
        d.cfg_chan.value = chan
        d.cfg_band.value = band
        d.cfg_src.value = src
        d.cfg_addr.value = addr
        d.cfg_wdata.value = _u(wdata, CW_EQ)
        d.cfg_ftype.value = ft
        d.cfg_det.value = det
        d.cfg_commit.value = commit
        await RisingEdge(d.clk)
        self._mirror_idle(we, block, chan, band, src, addr, wdata, ft, det, commit)

    async def load_eq(self, chan, band, key):
        iq, ft = key
        for a in range(8):
            await self._idle(we=1, block=0, chan=chan, band=band, addr=a, wdata=iq[a], ft=ft)
        await self._idle(block=0, chan=chan, band=band, commit=1)
        await self._idle()

    async def load_eq_shadow(self, chan, band, key):
        """Write the EQ shadow packet only (no commit) — for same-edge commit tests."""
        iq, ft = key
        for a in range(8):
            await self._idle(we=1, block=0, chan=chan, band=band, addr=a, wdata=iq[a], ft=ft)

    async def load_comp(self, chan, key):
        iq, det = key
        for a in range(8):
            await self._idle(we=1, block=1, chan=chan, addr=a, wdata=iq[a], det=det)
        await self._idle(block=1, chan=chan, commit=1)
        await self._idle()

    async def load_comp_shadow(self, chan, key):
        """Write the COMP shadow packet only (no commit) — for same-edge commit tests."""
        iq, det = key
        for a in range(8):
            await self._idle(we=1, block=1, chan=chan, addr=a, wdata=iq[a], det=det)

    async def write_route(self, Gm):
        words = m.quantize_gains(np.asarray(Gm, dtype=float))
        for dd in range(N_DST):
            for ss in range(N_SRC):
                w = int(words[dd, ss])
                if w == self.shadow[dd][ss]:
                    continue
                await self._idle(we=1, block=2, chan=dd, src=ss, wdata=w)
        await self._idle(block=2, commit=1)
        await self._idle()

    async def write_route_shadow(self, Gm):
        """Write route shadow words only (no commit) — for same-edge commit tests."""
        words = m.quantize_gains(np.asarray(Gm, dtype=float))
        for dd in range(N_DST):
            for ss in range(N_SRC):
                w = int(words[dd, ss])
                if w == self.shadow[dd][ss]:
                    continue
                await self._idle(we=1, block=2, chan=dd, src=ss, wdata=w)

    async def _monitor(self):
        d = self.dut
        prev_yv = prev_yr = 0
        prev_y = prev_f = prev_s = prev_g = 0
        while not self.stop_mon:
            await FallingEdge(d.clk)
            await Timer(2, units="ns")     # after stimulus drives y_ready (1 ns settle)
            self.cyc += 1
            if int(d.rst.value):
                prev_yv = prev_yr = 0
                continue
            yv = int(d.y_valid.value)
            yr = int(d.y_ready.value)
            yo = int(d.y_out.value)
            sf = int(d.sat_flag.value)
            ss = int(d.sat_strip.value)
            gg = int(d.gr_meter.value)
            if prev_yv and not prev_yr:
                assert yv == 1, "y_valid dropped under backpressure"
                assert yo == prev_y and sf == prev_f and ss == prev_s and gg == prev_g, \
                    "payload changed under backpressure"
            if yv and yr:
                self.got_y.append(unpack_frame(yo, N_DST))
                self.got_f.append(unpack_bits(sf, N_DST))
                self.got_strip.append(unpack_bits(ss, NUM_CHANNELS))
                self.got_gr.append([_s(gg >> (GW * c), GW) for c in range(NUM_CHANNELS)])
                self.out_cyc.append(self.cyc)
            prev_yv, prev_yr = yv, yr
            prev_y, prev_f, prev_s, prev_g = yo, sf, ss, gg

    async def run(self, frames, route_commits, eq_swaps, comp_swaps, byp_eq, byp_band,
                  byp_comp, stall_p, gap_p, seed, mute_frames=frozenset(),
                  edge_commits=None, eq_shadow=(), comp_shadow=(), route_shadow=None):
        d = self.dut
        rng = random.Random(seed)
        n = len(frames)
        edge_commits = edge_commits or {}
        route_shadow = route_shadow or {}
        self.got_y, self.got_f, self.got_strip, self.got_gr, self.out_cyc = [], [], [], [], []
        self.in_cyc = []
        self.rec_eq, self.rec_cp, self.rec_byp, self.rec_bypc = [], [], [], []
        self.stop_mon = False
        mon = cocotb.start_soon(self._monitor())
        applied_r, applied_e, applied_c = set(), set(), set()
        applied_es, applied_cs, applied_rs = set(), set(), set()
        cyc = 0
        budget = 40 * n * (N_DST * N_SRC * SEQ_MAC + 16) + 400000
        while self.sent < n:
            cyc += 1
            if cyc > budget:
                raise RuntimeError("stream timeout (handshake deadlock?)")
            f = self.sent
            if f in route_commits and f not in applied_r:
                await self.write_route(route_commits[f])
                applied_r.add(f)
            for i, (sf_, c, b, key) in enumerate(eq_swaps):
                if sf_ == f and i not in applied_e:
                    await self.load_eq(c, b, key)
                    applied_e.add(i)
            for i, (sf_, c, key) in enumerate(comp_swaps):
                if sf_ == f and i not in applied_c:
                    await self.load_comp(c, key)
                    applied_c.add(i)
            # shadow-only pre-loads (committed later on a same-edge acceptance)
            for i, (sf_, c, b, key) in enumerate(eq_shadow):
                if sf_ == f and i not in applied_es:
                    await self.load_eq_shadow(c, b, key)
                    applied_es.add(i)
            for i, (sf_, c, key) in enumerate(comp_shadow):
                if sf_ == f and i not in applied_cs:
                    await self.load_comp_shadow(c, key)
                    applied_cs.add(i)
            if f in route_shadow and f not in applied_rs:
                await self.write_route_shadow(route_shadow[f])
                applied_rs.add(f)
            await FallingEdge(d.clk)
            yr = 0 if rng.random() < stall_p else 1
            xv = 1 if rng.random() >= gap_p else 0
            d.y_ready.value = yr
            d.x_valid.value = xv
            d.x_in.value = pack_frame(frames[f]) if xv else 0
            d.bypass_eq.value = sum((1 << c) for c in range(NUM_CHANNELS) if byp_eq[f][c]) if xv else 0
            bb = 0
            for c in range(NUM_CHANNELS):
                bb |= (int(byp_band[f][c]) & 0x1F) << (NUM_BANDS * c)
            d.bypass_band.value = bb if xv else 0
            d.bypass_comp.value = sum((1 << c) for c in range(NUM_CHANNELS) if byp_comp[f][c]) if xv else 0
            d.hard_mute.value = 1 if (len(self.got_y) in mute_frames) else 0
            d.cfg_we.value = 0
            d.cfg_commit.value = 0
            await Timer(1, units="ns")
            xr = int(d.x_ready.value)
            in_fire = bool(xv and xr)
            # same-edge cfg transaction: assert ONLY on the firing acceptance edge
            ec = dict(we=0, block=0, chan=0, band=0, src=0, addr=0, wdata=0, ft=0, det=0, commit=0)
            if f in edge_commits and xv and xr:
                ec.update(edge_commits[f])
                d.cfg_we.value = ec["we"]
                d.cfg_block.value = ec["block"]
                d.cfg_chan.value = ec["chan"]
                d.cfg_band.value = ec["band"]
                d.cfg_src.value = ec["src"]
                d.cfg_addr.value = ec["addr"]
                d.cfg_wdata.value = _u(ec["wdata"], CW_EQ)
                d.cfg_ftype.value = ec["ft"]
                d.cfg_det.value = ec["det"]
                d.cfg_commit.value = ec["commit"]
            eff_eq = [[self.eq_mirror[c][b].eff() for b in range(NUM_BANDS)] for c in range(NUM_CHANNELS)]
            eff_cp = [self.cp_mirror[c].eff() for c in range(NUM_CHANNELS)]
            byp_eff = [int(byp_band[f][c]) | (0x1F if byp_eq[f][c] else 0) for c in range(NUM_CHANNELS)]
            await RisingEdge(d.clk)
            for c in range(NUM_CHANNELS):
                for b in range(NUM_BANDS):
                    self.eq_mirror[c][b].edge(
                        bool(ec["we"] and ec["block"] == 0 and ec["chan"] == c and ec["band"] == b),
                        ec["addr"], ec["wdata"], ec["ft"],
                        bool(ec["commit"] and ec["block"] == 0 and ec["chan"] == c and ec["band"] == b),
                        in_fire)
                self.cp_mirror[c].edge(
                    bool(ec["we"] and ec["block"] == 1 and ec["chan"] == c),
                    ec["addr"], ec["wdata"], ec["det"],
                    bool(ec["commit"] and ec["block"] == 1 and ec["chan"] == c), in_fire)
            if ec["we"] and ec["block"] == 2:
                self.shadow[ec["chan"]][ec["src"]] = 0 if ec["wdata"] < 0 else int(ec["wdata"])
            if ec["commit"] and ec["block"] == 2:
                # same-edge ROUTE commit targets the NEXT acceptance (sent+1)
                self.route_commits.append((self.sent + (1 if in_fire else 0),
                                           [row[:] for row in self.shadow]))
            if in_fire:
                self.in_cyc.append(self.cyc)
                self.rec_eq.append(eff_eq)
                self.rec_cp.append(eff_cp)
                self.rec_byp.append(byp_eff)
                self.rec_bypc.append([bool(byp_comp[f][c]) for c in range(NUM_CHANNELS)])
                self.sent += 1
        # drain
        drain = 0
        while len(self.got_y) < n:
            drain += 1
            if drain > budget:
                raise RuntimeError("drain timeout")
            await FallingEdge(d.clk)
            d.x_valid.value = 0
            d.y_ready.value = 1
            d.hard_mute.value = 1 if (len(self.got_y) in mute_frames) else 0
            d.cfg_we.value = 0
            d.cfg_commit.value = 0
            await RisingEdge(d.clk)
        self.stop_mon = True
        await FallingEdge(d.clk)
        await RisingEdge(d.clk)
        assert len(self.got_y) == n, "AXI-Stream output count %d != %d" % (len(self.got_y), n)

    # ---- BIT-EXACT chained scoreboard ----
    def check(self, xq, *, mute_frames=frozenset(), unity=False, headroom=False,
              silence=False, tail_zero=0, gr_tail_zero=0, sat_expected=False,
              min_eq_packets=1, min_cp_packets=1, min_route_commits=1):
        n = len(xq)
        eq_out = [[0] * NUM_CHANNELS for _ in range(n)]
        eq_fl = [[0] * NUM_CHANNELS for _ in range(n)]
        cp_out = [[0] * NUM_CHANNELS for _ in range(n)]
        cp_gr = [[0] * NUM_CHANNELS for _ in range(n)]
        cp_fl = [[0] * NUM_CHANNELS for _ in range(n)]
        for c in range(NUM_CHANNELS):
            u = [_clamp(xq[j][c]) for j in range(n)]
            fl = [0] * n
            for b in range(NUM_BANDS):
                F = [j for j in range(n) if not ((self.rec_byp[j][c] >> b) & 1)]
                un = list(u)
                if F:
                    metas = [self.reg_eq[self.rec_eq[j][c][b]] for j in F]
                    fts = {mm[3] for mm in metas}
                    assert len(fts) == 1, "ftype must be constant per band within a case"
                    ft = metas[0][3]
                    sig = np.array([u[j] for j in F] + [0], dtype=np.float64) / 2.0 ** svf.DATA_FRAC
                    params = dict(fs=FS, ftype=ft,
                                  f0=np.array([mm[0] for mm in metas] + [metas[-1][0]]),
                                  Q=np.array([mm[1] for mm in metas] + [metas[-1][1]]),
                                  gain_db=np.array([mm[2] for mm in metas] + [metas[-1][2]]))
                    ref = svf.svf_bit_accurate(sig, params, coeff_frac_bits=FRAC)
                    for idx, j in enumerate(F):
                        un[j] = int(ref.y_q[idx + 1])
                        fl[j] |= int(ref.sat_flag[idx + 1])
                u = un
            F = [j for j in range(n) if not self.rec_bypc[j][c]]
            o, g, ff = list(u), [0] * n, [0] * n
            if F:
                metas = [self.reg_cp[self.rec_cp[j][c]] for j in F]
                assert all(mm["detector"] == metas[0]["detector"] for mm in metas), \
                    "detector must be constant per channel within a case"
                sig = np.array([u[j] for j in F] + [0], dtype=np.float64) / 2.0 ** cm.DATA_FRAC
                params = dict(fs=FS, detector=metas[0]["detector"])
                for fld in ("threshold_db", "ratio", "knee_db", "attack_ms",
                            "release_ms", "makeup_db", "rms_ms"):
                    params[fld] = np.array([mm[fld] for mm in metas] + [metas[-1][fld]])
                ref = cm.comp_bit_accurate(sig, params)
                for idx, j in enumerate(F):
                    o[j] = int(ref.y_q[idx + 1])
                    g[j] = int(ref.gr_q[idx + 1])
                    ff[j] = int(ref.sat_flag[idx + 1])
            for j in range(n):
                eq_out[j][c] = u[j]
                eq_fl[j][c] = fl[j]
                cp_out[j][c] = o[j]
                cp_gr[j][c] = g[j]
                cp_fl[j][c] = ff[j]

        # Crossbar source record: strip outputs drive the low N_ROUTE_SRC sources;
        # sources >= NUM_CHANNELS (N_SRC > NUM_CHANNELS) are tied to 0 (mute); when
        # N_SRC < NUM_CHANNELS the extra strips are simply not placed (unrouted).
        X = np.zeros((n, N_SRC), dtype=np.float64)
        for c in range(N_ROUTE_SRC):
            X[:, c] = np.array([cp_out[j][c] for j in range(n)], dtype=np.float64) / 2.0 ** m.DATA_FRAC
        Xp = np.vstack([X, np.zeros((1, N_SRC))])
        cl = [m.Commit(fr, np.asarray(w, dtype=np.float64) / 2.0 ** m.GAIN_FRAC)
              for fr, w in sorted(self.route_commits, key=lambda t: t[0])]
        ref = m.crossbar_bit_accurate(Xp, cl, RAMP)
        ey = ref.y_q[1:]
        ef = ref.sat_flag[1:]

        mism = []
        for j in range(n):
            for d in range(N_DST):
                e_y = 0 if j in mute_frames else int(ey[j, d])
                e_f = 0 if j in mute_frames else int(ef[j, d])
                if self.got_y[j][d] != e_y or self.got_f[j][d] != e_f:
                    mism.append(("y", j, d, e_y, self.got_y[j][d], e_f, self.got_f[j][d]))
            for c in range(NUM_CHANNELS):
                e_s = eq_fl[j][c] | cp_fl[j][c]
                if self.got_strip[j][c] != e_s:
                    mism.append(("strip", j, c, e_s, self.got_strip[j][c], 0, 0))
                if self.got_gr[j][c] != cp_gr[j][c]:
                    mism.append(("gr", j, c, cp_gr[j][c], self.got_gr[j][c], 0, 0))
        for mm in mism[:8]:
            self.dut._log.error("MISMATCH kind=%s frame=%d idx=%d exp=%s got=%s expf=%s gotf=%s" % mm)
        assert len(mism) == 0, \
            "TIER-1 FAIL: %d bit mismatches vs chained svf->comp->crossbar (gate: 0)" % len(mism)

        allf = [f for row in self.got_f for f in row]
        alls = [s for row in self.got_strip for s in row]
        allg = [g for row in self.got_gr for g in row]
        if unity:
            for j in range(n):
                for d in range(N_DST):
                    if d < N_ROUTE_SRC:
                        assert self.got_y[j][d] == _clamp(xq[j][d]), "unity not bit-exact wire"
                    else:
                        assert self.got_y[j][d] == 0, "unity dst not zero (tied/unrouted source)"
            assert not any(allf) and not any(alls) and not any(allg), "unity flags/GR nonzero"
        if headroom:
            assert not any(allf) and not any(alls), "sat_flag asserted under headroom"
        if silence:
            assert not any(y for row in self.got_y for y in row) and not any(allf) \
                and not any(alls) and not any(allg), "silence not exact zero"
        if tail_zero:
            assert not any(self.got_y[j][d] for j in range(n - tail_zero, n) for d in range(N_DST)), \
                "idle tail not exact zero (limit cycle?)"
        if gr_tail_zero:
            assert not any(self.got_gr[j][c] for j in range(n - gr_tail_zero, n)
                           for c in range(NUM_CHANNELS)), "GR release tail not exact zero"
        if sat_expected:
            assert sum(allf) > 0, "overdrive did not exercise crossbar sat_flag"
            assert sum(alls) > 0, "overdrive did not exercise strip sat_flag"
        if min_eq_packets > 1:
            seen = {(c, b, self.rec_eq[j][c][b]) for j in range(n)
                    for c in range(NUM_CHANNELS) for b in range(NUM_BANDS)}
            assert len(seen) >= min_eq_packets, "EQ swaps did not take effect"
        if min_cp_packets > 1:
            seen = {(c, self.rec_cp[j][c]) for j in range(n) for c in range(NUM_CHANNELS)}
            assert len(seen) >= min_cp_packets, "COMP swaps did not take effect"
        if min_route_commits > 1:
            assert len(self.route_commits) >= min_route_commits, "route commits missing"
        sticky = int(self.dut.sat_sticky.value)
        exp_sticky = 1 if (any(allf) or any(alls)) else 0
        assert sticky == exp_sticky, "sat_sticky != OR of per-beat flags"
        return ey, ef


# ---- signal generators (frame domain) ----
def stim(kind, n, amp, seed=7):
    _LOG.info("STIM kind=%s n=%d amp=%.6g seed=%d", kind, n, amp, seed)
    t = np.arange(n) / FS
    rng = np.random.default_rng(seed)
    ph = rng.uniform(0, 2 * np.pi, NUM_CHANNELS)
    if kind == "silence":
        return np.zeros((n, NUM_CHANNELS))
    if kind == "dc":
        return np.full((n, NUM_CHANNELS), amp)
    if kind == "impulse":
        x = np.zeros((n, NUM_CHANNELS)); x[0, :] = amp; return x
    if kind == "sine_grid":
        f = round(997.0 / FS * n) * FS / n
        return amp * np.sin(2 * np.pi * f * t[:, None] + ph[None, :])
    if kind == "sine_off":
        return amp * np.sin(2 * np.pi * 997.3 * t[:, None] + ph[None, :])
    if kind == "multitone":
        freqs = np.geomspace(30.0, min(18000.0, FS * 0.45), 32)
        x = np.zeros((n, NUM_CHANNELS))
        for c in range(NUM_CHANNELS):
            p = rng.uniform(0, 2 * np.pi, 32)
            for f, pp in zip(freqs, p):
                x[:, c] += np.sin(2 * np.pi * f * t + pp)
            x[:, c] *= amp / np.max(np.abs(x[:, c]))
        return x
    if kind == "noise":
        x = rng.standard_normal((n, NUM_CHANNELS))
        return x * (amp / np.max(np.abs(x))) * 0.9
    if kind == "square":
        return amp * np.sign(np.sin(2 * np.pi * 997.0 * t[:, None] + 0.1 + ph[None, :]))
    if kind == "saw":
        # full-scale bandlimited-ish sawtooth (rising ramp), per-channel phase
        cyc = (t[:, None] * 997.0 + ph[None, :] / (2 * np.pi)) % 1.0
        return amp * (2.0 * cyc - 1.0)
    if kind == "pink":
        # 1/f-shaped noise via FFT (DC removed), per-channel peak-normalized
        x = rng.standard_normal((n, NUM_CHANNELS))
        Xf = np.fft.rfft(x, axis=0)
        f = np.fft.rfftfreq(n, d=1.0 / FS)
        scale = np.zeros_like(f)
        nz = f > 0
        scale[nz] = 1.0 / np.sqrt(f[nz])
        Xf *= scale[:, None]
        y = np.fft.irfft(Xf, n=n, axis=0)
        pk = np.max(np.abs(y), axis=0)
        pk[pk == 0] = 1.0
        return (y / pk[None, :]) * amp * 0.9
    if kind == "crest_low":
        # near-sine: crest factor ~3.01 dB
        return amp * np.sin(2 * np.pi * 997.0 * t[:, None] + ph[None, :])
    if kind == "crest_high":
        # sparse periodic impulse train, duty 1/64 -> crest ~18.06 dB
        x = np.zeros((n, NUM_CHANNELS))
        period = 64
        for c in range(NUM_CHANNELS):
            idx = np.arange(c % period, n, period)
            x[idx, c] = amp
        return x
    raise ValueError(kind)


def unity_strip():
    return [(1000.0, 2.0, 0.0, "bell")] * NUM_BANDS


def default_strip():
    return [(40.0, 0.7071, 0.0, "hpf"), (200.0, 0.7071, 0.0, "bell"),
            (1000.0, 2.0, 0.0, "bell"), (4000.0, 0.7071, 0.0, "bell"),
            (12000.0, 0.7071, 0.0, "bell")]


def unity_comp():
    return dict(threshold_db=-20.0, ratio=1.0, knee_db=0.0, attack_ms=10.0,
                release_ms=100.0, makeup_db=0.0, detector="peak", rms_ms=10.0)


def default_comp(det="peak"):
    return dict(threshold_db=-20.0, ratio=4.0, knee_db=6.0, attack_ms=1.0,
                release_ms=10.0, makeup_db=0.0, detector=det, rms_ms=10.0)


def identity_table():
    G = np.zeros((N_DST, N_SRC))
    for d in range(N_DST):
        if d < N_SRC:
            G[d, d] = 1.0
    return G


def _nn(n):
    return min(n, 64) if BIG else n


def _log_seed(dut, case, **seeds):
    parts = " ".join("%s=%s" % (k, v) for k, v in seeds.items())
    dut._log.info("SEED case=%s %s NC=%d N_SRC=%d N_DST=%d FS=%g RAMP=%d"
                  % (case, parts, NUM_CHANNELS, N_SRC, N_DST, FS, RAMP))


async def _run_case(dut, strips, comps, routes, sig, *, eq_swaps=(), comp_swaps=(),
                    byp_eq=None, byp_band=None, byp_comp=None, stall_p=0.2, gap_p=0.1,
                    seed=1, mute_frames=frozenset(), edge_commits=None,
                    eq_shadow=(), comp_shadow=(), route_shadow=None, **checks):
    case = inspect.stack()[1].function
    _log_seed(dut, case, stream_seed=seed)
    h = _Harness(dut)
    await h.reset()
    for c in range(NUM_CHANNELS):
        for b in range(NUM_BANDS):
            await h.load_eq(c, b, h.eqkey(strips[c][b]))
        await h.load_comp(c, h.cpkey(comps[c]))
    xq = m.quantize_signal(np.asarray(sig, dtype=float))
    n = len(xq)
    frames = [[int(v) for v in row] for row in xq]
    if byp_eq is None:
        byp_eq = [[False] * NUM_CHANNELS for _ in range(n)]
    if byp_band is None:
        byp_band = [[0] * NUM_CHANNELS for _ in range(n)]
    if byp_comp is None:
        byp_comp = [[False] * NUM_CHANNELS for _ in range(n)]
    es = [(f, c, b, h.eqkey(spec)) for (f, c, b, spec) in eq_swaps]
    cs = [(f, c, h.cpkey(kw)) for (f, c, kw) in comp_swaps]
    esh = [(f, c, b, h.eqkey(spec)) for (f, c, b, spec) in eq_shadow]
    csh = [(f, c, h.cpkey(kw)) for (f, c, kw) in comp_shadow]
    await h.run(frames, routes, es, cs, byp_eq, byp_band, byp_comp,
                stall_p, gap_p, seed, mute_frames,
                edge_commits=edge_commits, eq_shadow=esh, comp_shadow=csh,
                route_shadow=route_shadow)
    return h.check(xq, mute_frames=mute_frames, **checks), h


def _skip_big(dut, name):
    if BIG:
        dut._log.info("SKIPPED %s (NUM_CHANNELS=%d > 8; run the 4-strip config for full coverage)"
                      % (name, NUM_CHANNELS))
        return True
    return False


@cocotb.test()
async def test_silence_dc_idle(dut):
    """Silence -> exact 0 (y/GR/flags); DC -> constant out, zero LSB toggling."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: identity_table()},
                    stim("silence", _nn(256), 0.0), seed=10, silence=True, headroom=True)
    for i, amp in enumerate((0.5, -0.5)):
        _, h = await _run_case(dut, strips, comps, {0: identity_table()},
                               stim("dc", _nn(256), amp), seed=12 + i, headroom=True)
        for d in range(N_DST):
            col = [row[d] for row in h.got_y]
            assert len(set(col)) == 1, "DC output toggling dst%d" % d


@cocotb.test()
async def test_impulse_ringout_latency(dut):
    """FS impulse frame 0 -> beat 0 nonzero (beat correspondence); tails -> exact 0.
    Also probes constant wall-clock pipeline delay (deterministic latency)."""
    if _skip_big(dut, "test_impulse_ringout_latency"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [dict(default_comp(), threshold_db=-40.0, ratio=4.0, release_ms=10.0)
             for _ in range(NUM_CHANNELS)]
    # 40 Hz HPF + 1 ms attack / 10 ms release decays to exact 0 by 5037 (48k) / 9413 (96k)
    n = 5500 if FS <= 48000 else 10000
    _, h = await _run_case(dut, strips, comps, {0: identity_table()},
                           stim("impulse", n, m.OUT_LIM), stall_p=0.0, gap_p=0.0,
                           seed=20, tail_zero=256, gr_tail_zero=256)
    assert any(h.got_y[0]), "latency/beat correspondence wrong (impulse beat 0 empty)"
    delays = [h.out_cyc[j] - h.in_cyc[j] for j in range(n)]
    # Frames 0..3 fill the 4 pipeline stages (EQ, COMP, hold skid, XB); steady state (j>=4) is constant.
    assert len(set(delays[4:])) == 1, "non-deterministic steady-state pipeline delay: %r" % sorted(set(delays[4:]))
    assert delays[0] > 0 and delays[0] <= delays[4], "invalid pipeline fill delay: %r" % delays[:5]
    dut._log.info("M3A declared sample latency = %d frames; empty->steady clock delay = %d->%d cycles"
                  % (LATENCY, delays[0], delays[4]))


@cocotb.test()
async def test_multitone_headroom(dut):
    """32-tone multitone per channel, gentle EQ/comp, sparse gained route: sat == 0."""
    if _skip_big(dut, "test_multitone_headroom"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    rng = np.random.default_rng(7)
    G = (rng.random((N_DST, N_SRC)) < 0.25) * rng.uniform(0.0, 1.0, (N_DST, N_SRC))
    await _run_case(dut, strips, comps, {0: G}, stim("multitone", 512, _amp(-12.0)),
                    seed=30, headroom=True)


@cocotb.test()
async def test_overdrive_saturation(dut):
    """Hot EQ (+18 dB) + makeup (+24 dB) + fan-in route: EQ, COMP and XB sat all fire."""
    if _skip_big(dut, "test_overdrive_saturation"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    hot = [(40.0, 0.7071, 0.0, "hpf"), (1000.0, 10.0, 18.0, "bell"),
           (1000.0, 2.0, 0.0, "bell"), (4000.0, 0.7071, 0.0, "bell"),
           (12000.0, 0.7071, 0.0, "bell")]
    strips = [hot for _ in range(NUM_CHANNELS)]
    comps = [dict(threshold_db=0.0, ratio=1.0, knee_db=0.0, attack_ms=10.0,
                  release_ms=100.0, makeup_db=24.0, detector="peak", rms_ms=10.0)
             for _ in range(NUM_CHANNELS)]
    G = np.zeros((N_DST, N_SRC)); G[0, 0] = 1.0
    if N_SRC > 1:
        G[0, 1] = 1.0
    n = _nn(256)
    t = np.arange(n) / FS
    sig = np.sin(2 * np.pi * 1000.0 * t)[:, None] * np.ones((1, NUM_CHANNELS))
    await _run_case(dut, strips, comps, {0: G}, sig, seed=40, sat_expected=True)


@cocotb.test()
async def test_grid_sine_levels(dut):
    """Grid sine 0/-6/-20/-60/-100 dBFS through +6 dB EQ + comp; headroom <= -6."""
    if _skip_big(dut, "test_grid_sine_levels"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strip = default_strip()
    strip[2] = (1000.0, 2.0, 6.0, "bell")
    strips = [strip for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    n = 1024
    fg = round(1000.0 / FS * n) * FS / n
    # Combined default_strip + 6 dB @ 1 kHz bell has +6.12 dB gain at 1 kHz,
    # so -6.0 dBFS legitimately clips (+0.12 dBFS); headroom holds for <= -9 dBFS.
    for i, lvl in enumerate((0.0, -6.0, -9.0, -20.0, -60.0, -100.0)):
        t = np.arange(n) / FS
        sig = (10.0 ** (lvl / 20.0)) * np.sin(2 * np.pi * fg * t)[:, None] * np.ones((1, NUM_CHANNELS))
        await _run_case(dut, strips, comps, {0: identity_table()}, sig,
                        headroom=(lvl <= -9.0), seed=50 + i)


@cocotb.test()
async def test_midstream_atomic_commits(dut):
    """EQ swap (ch,band) + COMP swap + ROUTE swap mid-block: all effective at their
    commit frame, bit-exact, atomic (first-change == commit frame)."""
    if _skip_big(dut, "test_midstream_atomic_commits"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    c_eq = 8 * int(FS / 1000) + MID_OFF
    c_cp = c_eq + max(RAMP, 8)
    c_rt = c_cp + max(RAMP, 8)
    n = c_rt + RAMP + 64
    if BIG:
        n = min(n, 192)
        c_eq, c_cp, c_rt = 40, 60, 80
    sig = stim("noise", n, _amp(-6.0), seed=11)
    G1 = identity_table()
    G2 = G1.copy()
    G2[0, 0] = 0.0
    G2[0, 1 % N_SRC] = 1.0
    if N_DST > 1:
        G2[1, 1 % N_SRC] = 0.5
    eq_sw = [(c_eq, 1 % NUM_CHANNELS, 2, (3000.0, 2.0, -6.0, "bell"))]
    cp_sw = [(c_cp, 2 % NUM_CHANNELS, dict(default_comp(), threshold_db=-40.0, ratio=20.0))]
    _, h = await _run_case(dut, strips, comps, {0: G1, c_rt: G2}, sig,
                           eq_swaps=eq_sw, comp_swaps=cp_sw, seed=60,
                           min_eq_packets=2, min_cp_packets=2, min_route_commits=2)
    # atomicity: compare against a no-swap run, first change must be at the commit frame
    _, h0 = await _run_case(dut, strips, comps, {0: G1}, sig, seed=61)
    first = None
    for j in range(n):
        if h.got_y[j] != h0.got_y[j]:
            first = j
            break
    assert first is not None and first >= min(c_eq, c_cp, c_rt), "commit leaked early"
    dut._log.info("M3A atomic commits: first output change at frame %d" % first)


@cocotb.test()
async def test_multi_route_commits(dut):
    """4 route commits spaced >= RAMP: every frame bit-exact, no mixed-table frame."""
    if _skip_big(dut, "test_multi_route_commits"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = _nn(4 * RAMP + 200)
    routes = {0: identity_table()}
    for j in range(1, 4):
        G = np.zeros((N_DST, N_SRC))
        for d in range(N_DST):
            G[d, (d + 3 * j) % N_SRC] = 1.0
        routes[j * RAMP + MID_OFF] = G
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, routes, stim("noise", n, _amp(-6.0), seed=12),
                    seed=70, headroom=True, min_route_commits=4)


@cocotb.test()
async def test_backpressure_integrity(dut):
    """Heavy stalls + gaps + mid-run route commit: handshake/latency via exact match."""
    if _skip_big(dut, "test_backpressure_integrity"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    c = RAMP + MID_OFF
    n = _nn(2 * RAMP + 128)
    G2 = identity_table()[::-1].copy() if N_DST == N_SRC else identity_table()
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: identity_table(), c: G2},
                    stim("sine_off", n, _amp(-6.0), seed=14),
                    stall_p=0.7, gap_p=0.5, seed=80, min_route_commits=2)


@cocotb.test()
async def test_bypass_freeze(dut):
    """Per-frame EQ / per-band / COMP bypass toggling (delay-matched, state frozen)."""
    if _skip_big(dut, "test_bypass_freeze"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512
    rng = random.Random(15)
    byp_eq = [[rng.random() < 0.2 for _ in range(NUM_CHANNELS)] for _ in range(n)]
    byp_band = [[rng.choice([0, 0x02, 0x08, 0x10]) for _ in range(NUM_CHANNELS)] for _ in range(n)]
    byp_comp = [[rng.random() < 0.2 for _ in range(NUM_CHANNELS)] for _ in range(n)]
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: identity_table()},
                    stim("sine_off", n, _amp(-6.0), seed=16),
                    byp_eq=byp_eq, byp_band=byp_band, byp_comp=byp_comp, seed=90)


@cocotb.test()
async def test_bus_summing_headroom(dut):
    """All-unity fan-in bus == EXACT integer sum of strip outputs; sat == 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    n = _nn(256)
    for K in [k for k in (2, 4) if k <= N_SRC and k <= NUM_CHANNELS]:
        G = np.zeros((N_DST, N_SRC)); G[0, :K] = 1.0
        amp = _amp(-20.0 * np.log10(K) - 3.0)
        _, h = await _run_case(dut, strips, comps, {0: G},
                               stim("sine_grid", n, amp, seed=17), seed=100 + K, headroom=True)
        xq = m.quantize_signal(stim("sine_grid", n, amp, seed=17))
        for j in range(n):
            assert h.got_y[j][0] == int(xq[j, :K].sum()), "unity bus sum not exact (K=%d)" % K


@cocotb.test()
async def test_input_clamp_sticky_clear(dut):
    """Raw -8388608 clamps to -8388607 (unity chain); sat_clear clears sticky."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    _log_seed(dut, "test_input_clamp_sticky_clear", stream_seed=110)
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    h = _Harness(dut)
    await h.reset()
    for c in range(NUM_CHANNELS):
        for b in range(NUM_BANDS):
            await h.load_eq(c, b, h.eqkey(strips[c][b]))
        await h.load_comp(c, h.cpkey(comps[c]))
    raw = [[-8388608, 8388607, -8388607, 0][:NUM_CHANNELS] + [0] * max(0, NUM_CHANNELS - 4)]
    raw += [[0] * NUM_CHANNELS for _ in range(63)]
    frames = [[int(v) for v in row] for row in raw]
    await h.run(frames, {0: identity_table()}, [], [],
                [[False] * NUM_CHANNELS for _ in range(64)],
                [[0] * NUM_CHANNELS for _ in range(64)],
                [[False] * NUM_CHANNELS for _ in range(64)], 0.2, 0.1, 110)
    clamped = [[_clamp(v) for v in row] for row in raw]
    h.check(clamped, unity=True)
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
    if _skip_big(dut, "test_reset_midstream"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    sig = stim("sine_off", _nn(256), _amp(-6.0), seed=18)
    await _run_case(dut, strips, comps, {0: identity_table()}, sig, seed=120)
    await _run_case(dut, strips, comps, {0: identity_table()}, sig, seed=121)


@cocotb.test()
async def test_hard_mute(dut):
    """hard_mute: emergency zero of y_out/sat_flag, exact resume after deassert."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    n = _nn(64)
    mute = frozenset((5, 6, 7))
    _, h = await _run_case(dut, strips, comps, {0: identity_table()},
                           stim("noise", n, _amp(-6.0), seed=19), seed=130, mute_frames=mute)
    for j in mute:
        assert not any(h.got_y[j]) and not any(h.got_f[j]), "hard_mute output not zero"
    for j in (4, 8):
        assert any(h.got_y[j]), "hard_mute did not resume exactly"


@cocotb.test()
async def test_rms_detector(dut):
    """RMS detector corner: GR trajectory + y bit-exact end-to-end."""
    if _skip_big(dut, "test_rms_detector"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp("rms") for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: identity_table()},
                    stim("multitone", 512, _amp(-12.0), seed=21), seed=140, headroom=True)


@cocotb.test()
async def test_watchdog_ramp(dut):
    """Watchdog 4-sample ramp: endpoint exact at c+3 (RAMP=4 corner)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if RAMP != 4:
        dut._log.info("SKIPPED test_watchdog_ramp (RAMP=%d; recompile -GRAMP_SAMPLES=4, "
                      "set M3A_RAMP=4)" % RAMP)
        return
    n = 4 * 4 + 100
    c = 9
    G1 = np.zeros((N_DST, N_SRC)); G1[0, 0] = 1.0
    G2 = np.zeros((N_DST, N_SRC)); G2[0, 1 % N_SRC] = 1.0
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: G1, c: G2},
                    stim("noise", n, _amp(-6.0), seed=22), seed=150,
                    headroom=True, min_route_commits=2)


@cocotb.test()
async def test_32ch_smoke(dut):
    """32-strip pilot smoke (NUM_CHANNELS>=32): identity + one atomic route commit."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if NUM_CHANNELS < 32:
        dut._log.info("SKIPPED test_32ch_smoke (NUM_CHANNELS=%d; recompile -GNUM_CHANNELS=32 "
                      "-GN_SRC=32 -GN_DST=32, set M3A_NUM_CHANNELS=32 M3A_N_SRC=32 M3A_N_DST=32)"
                      % NUM_CHANNELS)
        return
    c = RAMP + 4
    n = c + RAMP + 16
    G1 = identity_table()
    G2 = G1.copy()
    G2[0, 0] = 0.0; G2[0, 1] = 1.0
    G2[31, 31] = 0.0; G2[31, 30] = 1.0
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: G1, c: G2},
                    stim("noise", n, _amp(-12.0), seed=23), seed=160,
                    headroom=True, min_route_commits=2)


# =============================================================================
# NEW COVERAGE (closes reports/AUDIT-m3a-scoreboards.md Sec.2 gaps)
# =============================================================================

@cocotb.test()
async def test_saw_square_edges(dut):
    """Full-scale square AND saw (docs/13 Sec.5 fast-edge class): bit-exact through
    the default strip + comp; exercises sharp transitions / aliasing-sensitive edges."""
    if _skip_big(dut, "test_saw_square_edges"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    n = 512
    for i, kind in enumerate(("square", "saw")):
        await _run_case(dut, strips, comps, {0: identity_table()},
                        stim(kind, n, _amp(-6.0), seed=200 + i), seed=210 + i)


@cocotb.test()
async def test_pink_noise(dut):
    """1/f pink noise (low-frequency energy stresses the HPF / recursive state):
    bit-exact end-to-end, headroom held at -12 dBFS."""
    if _skip_big(dut, "test_pink_noise"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    await _run_case(dut, strips, comps, {0: identity_table()},
                    stim("pink", 1024, _amp(-12.0), seed=24), seed=220, headroom=True)


@cocotb.test()
async def test_controlled_crest(dut):
    """Controlled crest factor: low (~3 dB sine) vs high (~18 dB impulse train)
    through the comp detector; logs measured crest and stays bit-exact."""
    if _skip_big(dut, "test_controlled_crest"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    n = 1024
    for i, kind in enumerate(("crest_low", "crest_high")):
        sig = stim(kind, n, _amp(-6.0), seed=25 + i)
        cr = _crest_db(sig)
        dut._log.info("CREST case=%s measured=%.2f dB" % (kind, cr))
        await _run_case(dut, strips, comps, {0: identity_table()}, sig, seed=230 + i)
    assert _crest_db(stim("crest_low", n, _amp(-6.0), seed=25)) < 6.0, "low-crest not ~3 dB"
    assert _crest_db(stim("crest_high", n, _amp(-6.0), seed=26)) > 12.0, "high-crest not sparse"


@cocotb.test()
async def test_soak(dut):
    """Long mixed-signal soak (reduced from multi-hour to a sustained sim run):
    concatenated sine/noise/square/saw/pink segments + spaced route commits;
    every frame bit-exact (no drift / limit cycle over endurance)."""
    if _skip_big(dut, "test_soak"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    n = 20000
    seg = n // 5
    parts = [stim("sine_off", seg, _amp(-9.0), seed=31),
             stim("noise", seg, _amp(-9.0), seed=32),
             stim("square", seg, _amp(-9.0), seed=33),
             stim("saw", seg, _amp(-9.0), seed=34),
             stim("pink", n - 4 * seg, _amp(-9.0), seed=35)]
    sig = np.vstack(parts)
    mid = n // 2
    G1 = identity_table()
    G2 = np.zeros((N_DST, N_SRC))
    for d in range(N_DST):
        G2[d, (d + 1) % N_SRC] = 1.0
    await _run_case(dut, strips, comps, {0: G1, mid: G2}, sig,
                    stall_p=0.15, gap_p=0.1, seed=240, min_route_commits=2)


@cocotb.test()
async def test_src_gt_channels_muted_tie(dut):
    """N_SRC > NUM_CHANNELS: extra crossbar sources are tied to 0 (mute). A route
    crosspoint patched to a tied source contributes exactly nothing; bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if N_SRC <= NUM_CHANNELS:
        dut._log.info("SKIPPED test_src_gt_channels_muted_tie (N_SRC=%d <= NUM_CHANNELS=%d; "
                      "recompile -GN_SRC=%d -GN_DST=%d, set M3A_N_SRC=%d M3A_N_DST=%d)"
                      % (N_SRC, NUM_CHANNELS, NUM_CHANNELS + 2, N_DST, NUM_CHANNELS + 2, N_DST))
        return
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    n = _nn(256)
    sig = stim("noise", n, _amp(-9.0), seed=36)
    # dst0 = strip0 + (tied source NUM_CHANNELS) -> tied crosspoint must add 0
    G = np.zeros((N_DST, N_SRC))
    G[0, 0] = 1.0
    G[0, NUM_CHANNELS] = 1.0          # tied source (>= NUM_CHANNELS) -> mute
    if N_DST > 1:
        G[1, 1 % NUM_CHANNELS] = 1.0
    _, h = await _run_case(dut, strips, comps, {0: G}, sig, seed=250, unity=False, headroom=True)
    xq = m.quantize_signal(sig)
    for j in range(n):
        assert h.got_y[j][0] == _clamp(xq[j][0]), "tied-source crosspoint leaked signal"
    # equivalence: removing the tied crosspoint must not change any output word
    Gm = G.copy(); Gm[0, NUM_CHANNELS] = 0.0
    _, h2 = await _run_case(dut, strips, comps, {0: Gm}, sig, seed=251, headroom=True)
    assert h.got_y == h2.got_y, "muted tie changed output vs plain identity"


@cocotb.test()
async def test_src_lt_channels_unrouted(dut):
    """N_SRC < NUM_CHANNELS: extra strip outputs are computed but unrouted; they
    remain visible on sat_strip / gr_meter (checked for ALL channels) while the
    crossbar only sums the low N_SRC sources. Bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if N_SRC >= NUM_CHANNELS:
        dut._log.info("SKIPPED test_src_lt_channels_unrouted (N_SRC=%d >= NUM_CHANNELS=%d; "
                      "recompile -GN_SRC=%d -GN_DST=%d, set M3A_N_SRC=%d M3A_N_DST=%d)"
                      % (N_SRC, NUM_CHANNELS, max(1, NUM_CHANNELS - 2), N_DST,
                         max(1, NUM_CHANNELS - 2), N_DST))
        return
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    n = _nn(512)
    # hot signal so unrouted strips still produce GR / sat diagnostics
    sig = stim("sine_off", n, _amp(-3.0), seed=37)
    G = np.zeros((N_DST, N_SRC))
    for d in range(min(N_DST, N_SRC)):
        G[d, d] = 1.0
    _, h = await _run_case(dut, strips, comps, {0: G}, sig, seed=260)
    # unrouted strips (c >= N_SRC) must still have live GR diagnostics somewhere
    assert any(h.got_gr[j][c] for j in range(n) for c in range(N_SRC, NUM_CHANNELS)), \
        "unrouted strip GR diagnostics missing"


@cocotb.test()
async def test_same_edge_commit(dut):
    """cfg_commit && in_fire on the SAME acceptance edge (EQ, COMP, ROUTE): the
    swap is effective for frame commit_frame+1 (strictly-after), bit-exact, and
    the first output change vs a never-committed baseline is exactly f_eq+1."""
    if _skip_big(dut, "test_same_edge_commit"):
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [default_strip() for _ in range(NUM_CHANNELS)]
    comps = [default_comp() for _ in range(NUM_CHANNELS)]
    n = 320
    f_eq, f_cp, f_rt = 40, 120, 200      # f_rt+1 >= RAMP spacing from frame 0
    sig = stim("noise", n, _amp(-6.0), seed=38)
    eq_new = (3000.0, 2.0, -9.0, "bell")
    cp_new = dict(default_comp(), threshold_db=-40.0, ratio=20.0)
    G2 = identity_table().copy()
    G2[0, 0] = 0.0
    G2[0, 1 % N_SRC] = 1.0
    ec = {f_eq: dict(block=0, chan=1 % NUM_CHANNELS, band=2, commit=1),
          f_cp: dict(block=1, chan=2 % NUM_CHANNELS, commit=1),
          f_rt: dict(block=2, commit=1)}
    _, h = await _run_case(dut, strips, comps, {0: identity_table()}, sig,
                           stall_p=0.0, gap_p=0.0, seed=270,
                           eq_shadow=[(f_eq, 1 % NUM_CHANNELS, 2, eq_new)],
                           comp_shadow=[(f_cp, 2 % NUM_CHANNELS, cp_new)],
                           route_shadow={f_rt: G2}, edge_commits=ec,
                           min_eq_packets=2, min_cp_packets=2, min_route_commits=2)
    # baseline: identical shadow pre-loads but NO commit ever -> no swap
    _, h0 = await _run_case(dut, strips, comps, {0: identity_table()}, sig,
                            stall_p=0.0, gap_p=0.0, seed=271,
                            eq_shadow=[(f_eq, 1 % NUM_CHANNELS, 2, eq_new)],
                            comp_shadow=[(f_cp, 2 % NUM_CHANNELS, cp_new)],
                            route_shadow={f_rt: G2})
    first = next((j for j in range(n) if h.got_y[j] != h0.got_y[j]), None)
    assert first == f_eq + 1, \
        "same-edge commit not effective at f+1 (first change=%r, expected %d)" % (first, f_eq + 1)
    dut._log.info("M3A same-edge commit: first output change at frame %d (== f_eq+1)" % first)


@cocotb.test()
async def test_mutation_negative_control(dut):
    """Negative control: check() MUST fail on an injected single-word flip (y and
    GR), and pass again after restore — proves the scoreboard is not vacuous."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    strips = [unity_strip() for _ in range(NUM_CHANNELS)]
    comps = [unity_comp() for _ in range(NUM_CHANNELS)]
    sig = stim("noise", 64, _amp(-12.0), seed=39)
    (_, _), h = await _run_case(dut, strips, comps, {0: identity_table()}, sig,
                                seed=280, unity=True, headroom=True)
    xq = m.quantize_signal(sig)

    def _must_fail(mutate, restore, label):
        mutate()
        failed = False
        try:
            h.check(xq, unity=True, headroom=True)
        except AssertionError:
            failed = True
        finally:
            restore()
        assert failed, "negative control: check() did not catch injected %s flip" % label

    # y word flip
    j0, d0 = 3, 0
    oy = h.got_y[j0][d0]
    _must_fail(lambda: h.got_y[j0].__setitem__(d0, oy ^ 1),
               lambda: h.got_y[j0].__setitem__(d0, oy), "y")
    # GR word flip
    j1, c1 = 5, 0
    og = h.got_gr[j1][c1]
    _must_fail(lambda: h.got_gr[j1].__setitem__(c1, og ^ 1),
               lambda: h.got_gr[j1].__setitem__(c1, og), "gr")
    # restored record passes again
    h.check(xq, unity=True, headroom=True)
    dut._log.info("M3A negative control: injected y/GR flips correctly rejected by check()")


def _amp(db):
    return 10.0 ** (db / 20.0) * m.OUT_LIM
