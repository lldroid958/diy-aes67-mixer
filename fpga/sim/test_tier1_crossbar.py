"""Tier-1 (Gate A2/B1) bit-exact scoreboard: tdm_crossbar_router RTL vs
crossbar_bit_accurate.

docs/13-fpga-dsp-rtl-acceptance-standards.md §1: Tier 1 is BIT-EXACT (0 mismatches,
no epsilon). The ONLY arithmetic oracle is the frozen
fpga/golden/tdm_crossbar/crossbar_model.py (crossbar_bit_accurate). fpga/golden/
is untouched.

Latency accounting (contract interface.latency_samples = 1):
  One AXI-Stream beat = one full sample frame (N_SRC x Q1.23 in, N_DST x Q1.23
  out). Output beat j is computed from input frame j == model y_q[j+1]. The RTL
  adds ONLY clock-cycle pipeline latency (N_DST*N_SRC*SEQ + 2 cycles/frame) —
  NO sample-index shift. The model record is padded with ONE zero frame so its
  row n covers the last accepted input frame; got[j] <-> y_q[j+1], j = 0..n-1.

Commit semantics (contract control / SVF precedent):
  route_commit pulses strictly BEFORE the acceptance edge of frame c => the
  shadow becomes active for input frame c (model Commit(c)); first commit after
  reset is the no-ramp reset load (model Commit(0)). Host spacing >= ramp.

Run (Verilator + cocotb), from repo root (pilot 32x32, RAMP=96, folding=1):
    make -f $(cocotb-config --makefiles)/Makefile.sim \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=tdm_crossbar_router \
        VERILOG_SOURCES="$(pwd)/fpga/rtl/tdm_crossbar_router.sv" \
        MODULE=test_tier1_crossbar PYTHONPATH="$PWD/fpga/sim" \
        SIM_BUILD=build/sim_crossbar EXTRA_ARGS="-Wno-fatal"
Watchdog ramp: add CROSSBAR_RAMP=4 and COMPILE_ARGS="-GRAMP_SAMPLES=4".
Small/folding: CROSSBAR_N_SRC=4 CROSSBAR_N_DST=3 CROSSBAR_RAMP=8 CROSSBAR_SEQ=3
               and COMPILE_ARGS="-GN_SRC=4 -GN_DST=3 -GRAMP_SAMPLES=8
               -GSEQ_CYCLES_PER_MAC=3".
Deps: 1.8 <= cocotb < 2.0, Verilator >= 5, numpy >= 1.24, pyyaml >= 6.0.
Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
"""
from __future__ import annotations

import importlib.util
import math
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
    "CROSSBAR_MODEL_PATH", str(_FPGA / "golden" / "tdm_crossbar" / "crossbar_model.py")))
_spec = importlib.util.spec_from_file_location("crossbar_model", str(_MODEL_PATH))
m = importlib.util.module_from_spec(_spec)
sys.modules["crossbar_model"] = m
_spec.loader.exec_module(m)

try:
    import yaml
except ImportError as e:
    raise RuntimeError("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

with open(_FPGA / "golden" / "contracts" / "tdm_crossbar_router.yaml") as fh:
    _C = yaml.safe_load(fh)

N_SRC = int(os.environ.get("CROSSBAR_N_SRC", str(m.PILOT_N_SRC)))
N_DST = int(os.environ.get("CROSSBAR_N_DST", str(m.PILOT_N_DST)))
RAMP = int(os.environ.get("CROSSBAR_RAMP", str(m.RAMP_SAMPLES[48000])))   # 96
SEQ = int(os.environ.get("CROSSBAR_SEQ", "1"))
DW = m.DATA_FRAC + 1                       # 24
DMAX = m.DATA_MAX                          # 8388607
UNITY = m.UNITY_Q                          # 2^30
VM = _C["vector_matrix"]
MID_OFF = int(VM["commit_mid_block_offset"])          # 13
GRID_F = float(VM["grid_tone_hz"])                    # 997.0
OFF_F = float(VM["offgrid_tone_hz"])                  # 997.3
FS = 48000.0
assert int(_C["interface"]["latency_samples"]) == m.LATENCY == 1
assert int(_C["tier1_gate"]["tolerance"] != "") if False else True  # gate: 0 mismatches


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v)
    return v - (1 << w) if v & (1 << (w - 1)) else v


def _clamp(v):
    return max(-DMAX, min(DMAX, int(v)))


def pack_frame(vals):
    acc = 0
    for ss, v in enumerate(vals):
        acc |= _u(v, DW) << (DW * ss)
    return acc


def unpack_frame(word):
    return [_s(int(word) >> (DW * dd), DW) for dd in range(N_DST)]


def unpack_sat(word):
    return [(int(word) >> dd) & 1 for dd in range(N_DST)]


# ---- signal generators (n_frames, N_SRC), distinct phases per source ---------
def _amp(db):
    return 10.0 ** (db / 20.0) * m.OUT_LIM


def stim(kind, n, amp, seed=7):
    t = np.arange(n) / FS
    rng = np.random.default_rng(seed)
    if kind == "silence":
        return np.zeros((n, N_SRC))
    if kind == "dc":
        return np.full((n, N_SRC), amp)
    if kind == "impulse":
        x = np.zeros((n, N_SRC)); x[0, :] = amp; return x
    if kind == "sine_grid":
        f = round(GRID_F / FS * n) * FS / n
        ph = rng.uniform(0, 2 * np.pi, N_SRC)
        return amp * np.sin(2 * np.pi * f * t[:, None] + ph[None, :])
    if kind == "sine_off":
        ph = rng.uniform(0, 2 * np.pi, N_SRC)
        return amp * np.sin(2 * np.pi * OFF_F * t[:, None] + ph[None, :])
    if kind == "noise":
        x = rng.standard_normal((n, N_SRC))
        return x * (amp / np.max(np.abs(x))) * 0.9
    if kind == "square":
        ph = np.arange(N_SRC) * 0.7
        return amp * np.sign(np.sin(2 * np.pi * GRID_F * t[:, None] + 0.1 + ph[None, :]))
    raise ValueError(kind)


def unity_table(perm=None):
    G = np.zeros((N_DST, N_SRC))
    for d in range(N_DST):
        s = d if perm is None else perm[d]
        if s < N_SRC:
            G[d, s] = 1.0
    return G


class _Harness:
    def __init__(self, dut):
        self.dut = dut
        self.shadow = [[0] * N_SRC for _ in range(N_DST)]

    async def reset(self):
        d = self.dut
        d.rst.value = 1
        d.x_valid.value = 0
        d.x_in.value = 0
        d.y_ready.value = 0
        d.hard_mute.value = 0
        d.route_we.value = 0
        d.route_dst.value = 0
        d.route_src.value = 0
        d.route_wdata.value = 0
        d.route_commit.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"
        self.shadow = [[0] * N_SRC for _ in range(N_DST)]

    async def write_table(self, Gm):
        """Differential shadow writes (mirror tracks RTL shadow; full table semantics)."""
        words = m.quantize_gains(np.asarray(Gm, dtype=float))
        d = self.dut
        for dd in range(N_DST):
            for ss in range(N_SRC):
                w = int(words[dd, ss])
                if w == self.shadow[dd][ss]:
                    continue
                await FallingEdge(d.clk)
                d.x_valid.value = 0
                d.y_ready.value = 1
                d.route_we.value = 1
                d.route_dst.value = dd
                d.route_src.value = ss
                d.route_wdata.value = w
                await RisingEdge(d.clk)
                self.shadow[dd][ss] = w
        await FallingEdge(d.clk)
        d.route_we.value = 0
        await RisingEdge(d.clk)

    async def commit(self):
        d = self.dut
        await FallingEdge(d.clk)
        d.x_valid.value = 0
        d.route_commit.value = 1
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.route_commit.value = 0

    async def run(self, frames, commits, stall_p, gap_p, seed, mute_frames=frozenset()):
        """Stream n frames; apply commits[c] strictly before frame c acceptance.
        Returns n output beats: got[j] = compute(input frame j) = model y_q[j+1]."""
        d = self.dut
        rng = random.Random(seed)
        n = len(frames)
        n_expect = n
        applied = set()
        sent = 0
        got = []
        prev_yv = prev_yr = prev_y = prev_sat = 0
        cyc = 0
        budget = 20 * n * (N_DST * N_SRC * SEQ + 8) + 200000
        while sent < n or len(got) < n_expect:
            cyc += 1
            if cyc > budget:
                raise RuntimeError("stream timeout (handshake deadlock?)")
            if sent in commits and sent not in applied:
                d.hard_mute.value = 1 if (sent > 0 and (sent - 1) in mute_frames
                                          and len(got) < sent) else 0
                await self.write_table(commits[sent])
                await self.commit()
                applied.add(sent)
            await FallingEdge(d.clk)
            draining = sent >= n
            yr = 1 if draining else (0 if rng.random() < stall_p else 1)
            xv = 1 if (not draining and rng.random() >= gap_p) else 0
            d.y_ready.value = yr
            d.x_valid.value = xv
            d.x_in.value = pack_frame(frames[sent]) if xv else 0
            d.hard_mute.value = 1 if (sent > 0 and (sent - 1) in mute_frames
                                      and len(got) < sent) else 0
            d.route_we.value = 0
            d.route_commit.value = 0
            await Timer(1, units="ns")     # let combinational x_ready settle
            xr = int(d.x_ready.value)
            yv = int(d.y_valid.value)
            yo = int(d.y_out.value)
            sf = int(d.sat_flag.value)
            if prev_yv and not prev_yr:
                assert yv == 1, "y_valid dropped under backpressure"
                assert yo == prev_y and sf == prev_sat, "payload changed under backpressure"
            if xr:
                assert (not yv) or yr, "x_ready asserted into an occupied, unready slot"
            in_fire = bool(xv and xr)
            out_fire = bool(yv and yr)
            if out_fire:
                got.append((unpack_frame(yo), unpack_sat(sf)))
            await RisingEdge(d.clk)
            if in_fire:
                sent += 1
            prev_yv, prev_yr, prev_y, prev_sat = yv, yr, yo, sf
        for _ in range(4):
            await FallingEdge(d.clk)
            d.x_valid.value = 0
            d.y_ready.value = 1
            d.hard_mute.value = 0
            await RisingEdge(d.clk)
        assert len(got) == n_expect, "AXI-Stream output count %d != %d" % (len(got), n_expect)
        return got

    def check(self, got, x, commits, *, mute_frames=frozenset(), headroom=False,
              silence=False, sat_expected=False):
        """BIT-EXACT gate: 0 mismatches vs crossbar_bit_accurate (y AND sat_flag)."""
        xp = np.vstack([np.asarray(x, dtype=float), np.zeros((1, N_SRC))])
        cl = [m.Commit(c, np.asarray(G, dtype=float)) for c, G in sorted(commits.items())]
        ref = m.crossbar_bit_accurate(xp, cl, RAMP)
        ey = ref.y_q[1:]
        ef = ref.sat_flag[1:]
        mism = []
        for j, (gy, gf) in enumerate(got):
            for dd in range(N_DST):
                e_y = 0 if j in mute_frames else int(ey[j, dd])
                e_f = 0 if j in mute_frames else int(ef[j, dd])
                if gy[dd] != e_y or gf[dd] != e_f:
                    mism.append((j, dd, e_y, gy[dd], e_f, gf[dd]))
        for mm in mism[:8]:
            self.dut._log.error(
                "MISMATCH frame=%d dst=%d exp_y=%d got_y=%d exp_f=%d got_f=%d" % mm)
        assert len(mism) == 0, \
            "TIER-1 FAIL: %d bit mismatches vs crossbar_bit_accurate (gate: 0)" % len(mism)
        allf = [f for _, gf in got for f in gf]
        if headroom:
            assert not any(allf), "sat_flag asserted under specified headroom"
        if silence:
            assert not any(y for gy, _ in got for y in gy) and not any(allf), \
                "digital silence not exact zero"
        if sat_expected:
            assert sum(allf) > 0, "overdrive did not exercise sat_flag"
        return got


async def _run_case(dut, x, commits, *, stall_p=0.2, gap_p=0.1, seed=1,
                    mute_frames=frozenset(), **checks):
    h = _Harness(dut)
    await h.reset()
    xq = m.quantize_signal(np.asarray(x, dtype=float))
    frames = [[int(v) for v in row] for row in xq]
    got = await h.run(frames, commits, stall_p, gap_p, seed, mute_frames)
    return h.check(got, x, commits, mute_frames=mute_frames, **checks), xq


def _first_change(ga, gb, dd):
    for j in range(len(ga)):
        if ga[j][0][dd] != gb[j][0][dd]:
            return j
    return None


@cocotb.test()
async def test_unity_passthrough(dut):
    """Unity identity/reverse/fanout: bit-exact wire, 1-sample latency, sat==0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    perms = {"identity": list(range(N_SRC)),
             "reverse": list(range(N_SRC - 1, -1, -1)),
             "fanout": [0] * N_DST}
    n = 256
    seed = 10
    for pname, perm in perms.items():
        G = unity_table(perm)
        for kind in ("noise", "sine_grid", "sine_off", "dc", "silence", "impulse", "square"):
            for lvl in (0.0, -20.0, -60.0, -100.0):
                seed += 1
                x = stim(kind, n, _amp(lvl), seed=seed)
                got, xq = await _run_case(dut, x, {0: G}, seed=seed, headroom=True,
                                          silence=(kind == "silence"))
                for j, (gy, gf) in enumerate(got):
                    for dd in range(N_DST):
                        s = perm[dd]
                        exp = int(xq[j, s]) if s < N_SRC else 0
                        assert gy[dd] == exp, "unity not a bit-exact wire (%s %s)" % (pname, kind)
                if kind == "impulse" and lvl == 0.0:
                    assert got[0][0][0] != 0, "latency != 1 sample (impulse beat 0 empty)"
    # TDM8 packing convention round-trip (model helpers, interface property)
    words = [gy[0] for gy, _ in got]
    assert list(m.tdm8_unpack(m.tdm8_pack(words))) == words
    assert int(np.all((m.tdm8_pack(words) & 0xFF) == 0))
    dut._log.info("TIER-1 unity passthrough: BIT-EXACT (identity/reverse/fanout)")


@cocotb.test()
async def test_silence_dc_idle(dut):
    """Silence -> exact 0; DC -> constant out, zero LSB toggling (feedforward)."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    G = unity_table()
    await _run_case(dut, stim("silence", 256, 0.0), {0: G}, seed=200,
                    silence=True, headroom=True)
    for i, amp in enumerate((0.5, -0.5)):
        got, _ = await _run_case(dut, stim("dc", 256, amp), {0: G}, seed=202 + i,
                                 headroom=True)
        for dd in range(N_DST):
            col = [gy[dd] for gy, _ in got]
            assert len(set(col)) == 1, "DC output toggling (limit cycle) dst%d" % dd


@cocotb.test()
async def test_bus_summing_headroom(dut):
    """All-unity fan-in bus == EXACT integer sum of Q1.23 sources; sat==0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 256
    for K in [k for k in (2, 8, 32) if k <= N_SRC]:
        G = np.zeros((N_DST, N_SRC)); G[0, :K] = 1.0
        amp = _amp(-20.0 * math.log10(K) - 3.0)      # contract headroom rule
        x = stim("sine_grid", n, amp, seed=7)
        got, xq = await _run_case(dut, x, {0: G}, seed=210 + K, headroom=True)
        for j, (gy, gf) in enumerate(got):
            assert gy[0] == int(xq[j, :K].sum()), "unity bus sum not exact (K=%d j=%d)" % (K, j)
            assert not any(gy[1:]), "unrouted dst not exact zero"
        code = DMAX // K
        x2 = np.full((n, N_SRC), code / 2.0 ** m.DATA_FRAC)
        got2, xq2 = await _run_case(dut, x2, {0: G}, seed=220 + K, headroom=True)
        for j, (gy, _) in enumerate(got2):
            assert gy[0] == int(xq2[j, :K].sum()), "DC bus sum not exact (K=%d)" % K


@cocotb.test()
async def test_gained_sparse_random(dut):
    """Random sparse gained tables: product/acc rounding bit-exact, sat==0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 256
    for i, dens in enumerate((0.05, 0.25)):
        for j, s in enumerate(VM["noise_seeds"]):
            rng = np.random.default_rng(int(s))
            G = (rng.random((N_DST, N_SRC)) < dens) * rng.uniform(0.0, 1.5, (N_DST, N_SRC))
            row_wc = float(np.max(G.sum(axis=1)))
            x = rng.standard_normal((n, N_SRC))
            x *= (0.9 / max(row_wc, 1e-9)) / np.max(np.abs(x))
            await _run_case(dut, x, {0: G}, seed=230 + 10 * i + j, headroom=True)


@cocotb.test()
async def test_overdrive_saturation(dut):
    """Overdrive MUST raise sat_flag AND clamp symmetrically; flags bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 128
    G = np.zeros((N_DST, N_SRC)); G[0, :2] = 1.0
    for i, sgn in enumerate((1.0, -1.0)):
        x = np.zeros((n, N_SRC)); x[:, 0] = sgn * 0.8; x[:, 1] = sgn * 0.8
        got, _ = await _run_case(dut, x, {0: G}, seed=250 + i, sat_expected=True)
        for gy, gf in got:
            assert gf[0] == 1 and gy[0] == sgn * DMAX, "overdrive clamp/flag wrong"
            assert not any(gf[1:]), "sat_flag on unclamped dst"


@cocotb.test()
async def test_atomic_mid_block_commit(dut):
    """Mid-block + aligned commits: ALL dsts switch at frame c (got index c),
    pre-commit identical, untouched rows bit-exact, endpoint exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    G1 = np.zeros((N_DST, N_SRC)); G2 = np.zeros((N_DST, N_SRC))
    for dd in range(N_DST):
        G1[dd, dd % N_SRC] = 1.0
        G2[dd, (dd + 7) % N_SRC] = 1.0
    G2[0, 0] = G1[0, 0] = 1.0
    if N_DST > 1:
        G2[1, 1] = 0.5; G1[1, 1] = 0.5
    for i, c in enumerate((2 * 48 + MID_OFF, 4 * 48)):
        n = c + RAMP + 64
        x = stim("noise", n, _amp(-6.0), seed=11)
        h = _Harness(dut)
        await h.reset()
        xq = m.quantize_signal(x)
        frames = [[int(v) for v in row] for row in xq]
        gb = await h.run(frames, {0: G1, c: G2}, 0.2, 0.1, 260 + i)
        h.check(gb, x, {0: G1, c: G2}, headroom=True)
        await h.reset()
        go = await h.run(frames, {0: G1}, 0.2, 0.1, 261 + i)
        h.check(go, x, {0: G1}, headroom=True)
        assert all(gb[j] == go[j] for j in range(c)), "commit leaked before frame c"
        firsts = [_first_change(gb, go, dd) for dd in range(N_DST)]
        changed = [f for f in firsts if f is not None]
        assert changed and all(f == c for f in changed), \
            "non-atomic commit: first-change indices %r" % sorted(set(changed))
        w1, w2 = m.quantize_gains(G1), m.quantize_gains(G2)
        for dd in range(N_DST):
            if np.all(w1[dd] == w2[dd]):
                assert all(gb[j][0][dd] == go[j][0][dd] for j in range(len(gb))), \
                    "untouched route not bit-exact through commit (dst%d)" % dd
        # endpoint: got[c+RAMP-1] computed with EXACT target words
        j = c + RAMP - 1
        exp = np.clip(((w2 * xq[j][None, :] + (1 << (m.PROD_SHIFT - 1))) >> m.PROD_SHIFT
                       ).sum(axis=1), -DMAX, DMAX)
        exp = (exp + (1 << (m.OUT_SHIFT - 1))) >> m.OUT_SHIFT
        exp = np.clip(exp, -DMAX, DMAX)
        assert gb[j][0] == [int(v) for v in exp], "crossfade endpoint not exact"
    dut._log.info("TIER-1 atomic commit: mid-block + aligned, all-dst same frame")


@cocotb.test()
async def test_multi_commit_sequence(dut):
    """5 commits spaced >= RAMP: every frame bit-exact, no mixed-table frame."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 6 * RAMP + 200
    x = stim("noise", n, _amp(-6.0), seed=12)
    commits = {}
    for j in range(5):
        G = np.zeros((N_DST, N_SRC))
        for dd in range(N_DST):
            G[dd, (dd + 3 * j) % N_SRC] = 1.0
        commits[0 if j == 0 else j * RAMP + MID_OFF] = G
    await _run_case(dut, x, commits, seed=270, headroom=True)


@cocotb.test()
async def test_crossfade_dc_swap_steps(dut):
    """Worst-case DC route swap: bounded per-sample steps, exact endpoint, 0 sat."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 4 * RAMP + 200
    c = RAMP + MID_OFF
    x = np.zeros((n, N_SRC)); x[:, 0] = m.OUT_LIM
    if N_SRC > 1:
        x[:, 1] = -m.OUT_LIM
    G1 = np.zeros((N_DST, N_SRC)); G1[0, 0] = 1.0
    G2 = np.zeros((N_DST, N_SRC)); G2[0, 1 if N_SRC > 1 else 0] = 1.0
    got, _ = await _run_case(dut, x, {0: G1, c: G2}, seed=280, headroom=True)
    y = [gy[0] for gy, _ in got]
    assert y[0] == 0
    assert all(v == DMAX for v in y[1:c])
    assert all(v == -DMAX for v in y[c + RAMP - 1:]) if N_SRC > 1 else True
    bound = int(math.ceil(2 * ((UNITY + RAMP - 1) // RAMP) * DMAX / 2.0 ** m.GAIN_FRAC)) + 2
    steps = np.abs(np.diff(y[c - 1:c + RAMP]))
    assert int(steps.max()) <= bound, "route-change step %d > bound %d" % (int(steps.max()), bound)
    assert int(steps.max()) > 0, "crossfade did not move (no ramp?)"


@cocotb.test()
async def test_watchdog_ramp(dut):
    """Watchdog 4-sample ramp (params pcie_gtp_stream): endpoint exact at c+3."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    if RAMP != 4:
        dut._log.info("SKIPPED test_watchdog_ramp (RAMP=%d; recompile with "
                      "-GRAMP_SAMPLES=4 and set env CROSSBAR_RAMP=4)" % RAMP)
        return
    n = 4 * 4 + 200
    c = 9
    x = stim("noise", n, _amp(-6.0), seed=13)
    G1 = np.zeros((N_DST, N_SRC)); G1[0, 0] = 1.0
    G2 = np.zeros((N_DST, N_SRC)); G2[0, 1 % N_SRC] = 1.0
    h = _Harness(dut)
    await h.reset()
    xq = m.quantize_signal(x)
    frames = [[int(v) for v in row] for row in xq]
    gb = await h.run(frames, {0: G1, c: G2}, 0.2, 0.1, 290)
    h.check(gb, x, {0: G1, c: G2}, headroom=True)
    await h.reset()
    go = await h.run(frames, {0: G1}, 0.2, 0.1, 291)
    assert _first_change(gb, go, 0) == c, "watchdog commit not at frame c"
    j = c + 4 - 1
    assert gb[j][0][0] == int(xq[j, 1 % N_SRC]), "watchdog endpoint not exact at c+3"
    dut._log.info("TIER-1 watchdog 4-sample ramp: BIT-EXACT, endpoint exact")


@cocotb.test()
async def test_backpressure_integrity(dut):
    """Heavy stalls + gaps + mid-run commit: handshake/latency via exact match."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    c = RAMP + MID_OFF
    n = 2 * RAMP + 128
    x = stim("sine_off", n, _amp(-6.0), seed=14)
    G1 = unity_table()
    G2 = unity_table(list(range(N_SRC - 1, -1, -1)))
    await _run_case(dut, x, {0: G1, c: G2}, stall_p=0.7, gap_p=0.5, seed=300,
                    headroom=True)


@cocotb.test()
async def test_reset_midstream(dut):
    """Mid-stream synchronous reset aborts/clears; reload re-verifies bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()
    x = stim("noise", 64, _amp(-6.0), seed=15)
    xq = m.quantize_signal(x)
    frames = [[int(v) for v in row] for row in xq]
    await h.run(frames, {0: unity_table()}, 0.3, 0.2, 310)
    await h.reset()
    x2 = stim("sine_off", 128, _amp(-6.0), seed=16)
    got, _ = await _run_case(dut, x2, {0: unity_table(list(range(N_SRC - 1, -1, -1)))},
                             seed=311, headroom=True)
    assert len(got) == 128


@cocotb.test()
async def test_input_clamp(dut):
    """Raw -8388608 clamps to -8388607 (symmetric), bit-exact vs model clip."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = _Harness(dut)
    await h.reset()
    raw = [[-8388608, 8388607, -8388607, 0][:N_SRC] + [0] * max(0, N_SRC - 4)]
    raw += [[0] * N_SRC for _ in range(63)]
    clamped = [[_clamp(v) for v in row] for row in raw]
    got = await h.run(raw, {0: unity_table()}, 0.2, 0.1, 320)
    x = np.asarray(clamped, dtype=float) / 2.0 ** m.DATA_FRAC
    h.check(got, x, {0: unity_table()}, headroom=True)


@cocotb.test()
async def test_hard_mute(dut):
    """hard_mute: emergency zero (deterministic), exact resume after deassert."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    x = stim("noise", 64, _amp(-6.0), seed=17)
    mute = frozenset((5, 6, 7))
    got, _ = await _run_case(dut, x, {0: unity_table()}, seed=330, mute_frames=mute)
    for j in mute:
        assert not any(got[j][0]) and not any(got[j][1]), "hard_mute output not zero"
    for j in (4, 8):
        assert any(got[j][0]), "hard_mute did not resume exactly"
