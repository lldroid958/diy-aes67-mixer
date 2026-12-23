"""Tier-1 (Gate A2/B1) bit-exact scoreboard: pcie_insert_wrapper RTL vs
pcie_insert_bit_accurate.

Results: PENDING CI — not executed on this Windows host (no Verilator/cocotb).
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
    "PCIE_MODEL_PATH", str(_FPGA / "golden" / "pcie_insert" / "pcie_insert_model.py")))
_spec = importlib.util.spec_from_file_location("pcie_insert_model", str(_MODEL_PATH))
m = importlib.util.module_from_spec(_spec)
sys.modules["pcie_insert_model"] = m
_spec.loader.exec_module(m)

N_CH = int(os.environ.get("PCIE_N_CH", "32"))
FS = int(os.environ.get("PCIE_FS", "48000"))
assert FS in m.RATES, "PCIE_FS must be one of %r" % (m.RATES,)
B, L, R = m.B, m.L, m.R
U = m.UNITY_Q
DMAX = m.DATA_MAX
DW = m.DATA_FRAC + 1
NW = N_CH * B
MODEL_NCH = m.N_CH
WET, TO_DRY, DRY, TO_WET = m.WET, m.TO_DRY, m.DRY, m.TO_WET


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v)
    return v - (1 << w) if v & (1 << (w - 1)) else v


def pack_frame(vals):
    acc = 0
    for c, v in enumerate(vals):
        acc |= _u(v, DW) << (DW * c)
    return acc


def unpack_frame(word, n):
    return [_s((int(word) >> (DW * c)) & ((1 << DW) - 1), DW) for c in range(n)]


def unpack_sat(word, n):
    return [(int(word) >> c) & 1 for c in range(n)]


def _amp(db):
    return 10.0 ** (db / 20.0) * m.OUT_LIM


def stim(kind, n, amp, seed=7):
    t = np.arange(n) / float(FS)
    rng = np.random.default_rng(seed)
    if kind == "silence":
        return np.zeros((n, N_CH))
    if kind == "dc":
        return np.full((n, N_CH), amp)
    if kind == "impulse":
        x = np.zeros((n, N_CH)); x[0, :] = amp; return x
    if kind == "sine_grid":
        f = round(997.0 / FS * n) * FS / n
        ph = rng.uniform(0, 2 * np.pi, N_CH)
        return amp * np.sin(2 * np.pi * f * t[:, None] + ph[None, :])
    if kind == "sine_off":
        ph = rng.uniform(0, 2 * np.pi, N_CH)
        return amp * np.sin(2 * np.pi * 997.3 * t[:, None] + ph[None, :])
    if kind == "noise":
        x = rng.standard_normal((n, N_CH))
        return x * (amp / np.max(np.abs(x))) * 0.9
    raise ValueError(kind)


def embed(x):
    x32 = np.zeros((len(x), MODEL_NCH))
    x32[:, :N_CH] = x
    return x32


def embed_host(host):
    if host is None:
        return None
    def h32(blk, b):
        r = np.zeros((B, MODEL_NCH))
        r[:, :N_CH] = host(blk[:, :N_CH], b)
        return r
    return h32


class _Harness:
    def __init__(self, dut):
        self.dut = dut

    async def reset(self):
        d = self.dut
        d.rst.value = 1
        d.x_valid.value = 0
        d.x_in.value = 0
        d.y_ready.value = 0
        d.dma_tx_ready.value = 0
        d.dma_rx_valid.value = 0
        d.dma_rx_data.value = 0
        d.dma_rx_sat.value = 0
        d.dma_rx_seq.value = 0
        d.dma_rx_last.value = 0
        for _ in range(4):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        await FallingEdge(d.clk)
        assert int(d.y_valid.value) == 0, "y_valid not cleared by reset"
        assert int(d.y_out.value) == 0, "y_out not cleared by reset"
        assert int(d.sat_flag.value) == 0, "sat_flag not cleared by reset"
        assert int(d.dma_tx_valid.value) == 0, "dma_tx_valid not cleared by reset"
        assert int(d.wd_state.value) == WET, "watchdog not WET after reset"
        assert int(d.wd_a_q.value) == 0, "a_q not 0 after reset"
        assert int(d.x_ready.value) == 1, "x_ready not 1 after reset"
        assert int(d.dma_rx_ready.value) == 1, "dma_rx_ready not 1 after reset"

    async def run(self, frames, host32, arrivals, *, stall_p=0.2, gap_p=0.1,
                  tx_stall_p=0.1, seed=1, pace=None, raw_rx=False):
        d = self.dut
        rng = random.Random(seed)
        n = len(frames)
        if pace is None:
            pace = NW + 2
        jobs = []
        txblk = {}
        got = []
        discards = 0
        late_delivered = set()
        sent = 0
        cyc = 0
        last_in = -10 ** 9
        budget = 40 * n * pace + 200000
        prev_yv = prev_yr = prev_y = prev_sat = 0
        prev_a = prev_st = prev_m = prev_r = 0
        prev_tv = prev_tr = prev_td = 0
        while sent < n or len(got) < n:
            cyc += 1
            if cyc > budget:
                raise RuntimeError("stream timeout (handshake deadlock?)")
            draining = sent >= n
            xv = 0 if draining else (1 if (rng.random() >= gap_p and cyc - last_in >= pace) else 0)
            yr = 1 if draining else (0 if rng.random() < stall_p else 1)
            tr = 1 if draining else (0 if rng.random() < tx_stall_p else 1)
            rxv = rxd = rxs = rxseq = rxl = 0
            job = None
            pend = [j for j in jobs if j["idx"] < NW and j["arr"] is not None]
            if pend:
                job = min(pend, key=lambda j: (j["arr"], j["seq"]))
                idx = job["idx"]
                c, s = idx // B, idx % B
                if idx < NW - 1:
                    if sent >= job["seq"] * B + B:
                        rxv = 1
                        rxd = int(job["q"][s, c]); rxs = int(job["fl"][s, c])
                        rxseq = job["seq"]; rxl = 0
                else:
                    if sent == job["arr"]:
                        rxv = 1
                        rxd = int(job["q"][s, c]); rxs = int(job["fl"][s, c])
                        rxseq = job["seq"]; rxl = 1
            await FallingEdge(d.clk)
            d.x_valid.value = xv
            d.x_in.value = pack_frame(frames[sent]) if xv else 0
            d.y_ready.value = yr
            d.dma_tx_ready.value = tr
            d.dma_rx_valid.value = rxv
            d.dma_rx_data.value = (_u(rxd, DW) << 8) if rxv else 0
            d.dma_rx_sat.value = rxs
            d.dma_rx_seq.value = rxseq & 0xFFFF
            d.dma_rx_last.value = rxl
            await Timer(1, units="ns")
            xr = int(d.x_ready.value)
            yv = int(d.y_valid.value)
            yo = int(d.y_out.value)
            sf = int(d.sat_flag.value)
            aq = int(d.wd_a_q.value)
            stt = int(d.wd_state.value)
            mp = int(d.miss_pulse.value)
            rp = int(d.recov_pulse.value)
            tv = int(d.dma_tx_valid.value)
            td = int(d.dma_tx_data.value)
            ts = int(d.dma_tx_smp.value)
            tb = int(d.dma_tx_blk.value)
            tl = int(d.dma_tx_last.value)
            dr = int(d.dma_rx_ready.value)
            disc = int(d.dma_rx_discard.value)
            if prev_yv and not prev_yr:
                assert yv == 1, "y_valid dropped under backpressure"
                assert yo == prev_y and sf == prev_sat, "payload changed under backpressure"
                assert aq == prev_a and stt == prev_st and mp == prev_m and rp == prev_r, \
                    "watchdog telemetry changed under backpressure"
            if prev_tv and not prev_tr:
                assert tv == 1 and td == prev_td, "TX payload changed under backpressure"
            if xr:
                assert (not yv) or yr, "x_ready asserted into an occupied, unready slot"
            in_fire = bool(xv and xr)
            out_fire = bool(yv and yr)
            tx_fire = bool(tv and tr)
            rx_fire = bool(rxv and dr)
            if out_fire:
                got.append((unpack_frame(yo, N_CH), unpack_sat(sf, N_CH), aq, stt, mp, rp))
            if disc:
                discards += 1
            if tx_fire:
                assert tl == int(ts == B - 1), "TX last framing wrong"
                words = []
                for c in range(N_CH):
                    w = (td >> (32 * c)) & 0xFFFFFFFF
                    assert (w & 0xFF) == 0, "TX low byte != 0"
                    words.append(_s(w >> 8, DW))
                assert words == [int(v) for v in frames[tb * B + ts]], "TX block content mismatch"
                txblk.setdefault(tb, {})[ts] = words
                if ts == B - 1:
                    blk = np.zeros((B, MODEL_NCH))
                    for s in range(B):
                        blk[s, :N_CH] = np.array(txblk[tb][s]) / 2.0 ** m.DATA_FRAC
                    ret = blk if host32 is None else np.asarray(host32(blk, tb), dtype=float)
                    q, fl = m.quantize_words_with_flag(ret[:, :N_CH])
                    if raw_rx:
                        q2 = np.floor(ret[:, :N_CH] * 2.0 ** m.DATA_FRAC + 0.5).astype(np.int64)
                        q = np.clip(q2, -(1 << m.DATA_FRAC), (1 << m.DATA_FRAC) - 1)
                        fl = np.zeros_like(fl)
                    jobs.append({"seq": tb, "q": q, "fl": fl,
                                 "arr": arrivals.get(tb), "idx": 0})
            await RisingEdge(d.clk)
            if in_fire:
                sent += 1
                last_in = cyc
            if rx_fire and job is not None:
                job["idx"] += 1
                if job["idx"] == NW and job["arr"] is not None \
                        and job["arr"] >= job["seq"] * B + L:
                    late_delivered.add(job["seq"])
            prev_yv, prev_yr, prev_y, prev_sat = yv, yr, yo, sf
            prev_a, prev_st, prev_m, prev_r = aq, stt, mp, rp
            prev_tv, prev_tr, prev_td = tv, tr, td
        for _ in range(4):
            await FallingEdge(d.clk)
            d.x_valid.value = 0
            d.y_ready.value = 1
            d.dma_tx_ready.value = 1
            d.dma_rx_valid.value = 0
            await RisingEdge(d.clk)
        assert len(got) == n, "AXI-Stream output count %d != %d" % (len(got), n)
        return got, discards, late_delivered

    def check(self, got, discards, late_delivered, x, host, arrivals, *,
              headroom=False, silence=False, sat_expected=False):
        x32 = embed(x)
        h32 = embed_host(host)
        ref = m.pcie_insert_bit_accurate(x32, host_fn=h32, arrivals=arrivals, fs=FS)
        ey = ref.y_q[:, :N_CH]
        es = ref.sat_flag[:, :N_CH]
        miss_exp = np.zeros(len(x), dtype=int)
        rec_exp = np.zeros(len(x), dtype=int)
        for _, i in ref.misses:
            miss_exp[i] = 1
        for _, i in ref.recoveries:
            rec_exp[i] = 1
        mism = []
        for j, (gy, gf, ga, gst, gm, gr) in enumerate(got):
            for c in range(N_CH):
                if gy[c] != int(ey[j, c]) or gf[c] != int(es[j, c]):
                    mism.append((j, c, int(ey[j, c]), gy[c], int(es[j, c]), gf[c]))
            if ga != int(ref.a_q[j]) or gst != int(ref.state[j]):
                mism.append((j, -1, int(ref.a_q[j]), ga, int(ref.state[j]), gst))
            if gm != int(miss_exp[j]) or gr != int(rec_exp[j]):
                mism.append((j, -2, int(miss_exp[j]), gm, int(rec_exp[j]), gr))
        for mm in mism[:8]:
            self.dut._log.error("MISMATCH n=%d ch=%d exp=%d got=%d expf=%d gotf=%d" % mm)
        assert len(mism) == 0, \
            "TIER-1 FAIL: %d bit mismatches vs pcie_insert_bit_accurate (gate: 0)" % len(mism)
        assert discards == len(late_delivered), \
            "late-discard count %d != %d" % (discards, len(late_delivered))
        allf = [f for _, gf, _, _, _, _ in got for f in gf]
        if headroom:
            assert not any(allf), "sat_flag asserted under specified headroom"
        if silence:
            assert not any(y for gy, _, _, _, _, _ in got for y in gy) and not any(allf), \
                "digital silence not exact zero"
        if sat_expected:
            assert sum(allf) > 0, "overdrive did not exercise sat_flag"
        return ref


async def _run_case(dut, x, host, arrivals, *, seed=1, raw_rx=False,
                    headroom=False, silence=False, sat_expected=False, **kw):
    h = _Harness(dut)
    await h.reset()
    xq = m.quantize_signal(np.asarray(x, dtype=float))
    frames = [[int(v) for v in row] for row in xq]
    got, disc, late = await h.run(frames, embed_host(host), arrivals, seed=seed,
                                  raw_rx=raw_rx, **kw)
    return h, got, disc, late, xq


def _default_arrivals(n, T=10):
    nb = (n + B - 1) // B
    return {b: b * B + B + T for b in range(nb)}


@cocotb.test()
async def test_reset_zero_prefix_and_impulse_latency(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 64
    x = stim("impulse", n, _amp(0.0), seed=1)
    arr = _default_arrivals(n)
    h, got, disc, late, xq = await _run_case(dut, x, None, arr, seed=1, headroom=True)
    h.check(got, disc, late, x, None, arr, headroom=True)
    for j in range(L):
        assert all(v == 0 for v in got[j][0]), "prefix n=%d not zero" % j
    assert got[L][0][0] == DMAX, "impulse latency != 20"
    nz = [j for j in range(n) if got[j][0][0] != 0]
    assert nz == [L], "impulse response not a single sample at n=20"
    dut._log.info("TIER-1 reset prefix + 20-sample impulse latency: BIT-EXACT")


@cocotb.test()
async def test_unity_wet_and_dry_steady(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512 if N_CH <= 8 else 256
    x = stim("noise", n, _amp(-6.0), seed=2)
    arr = _default_arrivals(n)
    h, got, disc, late, xq = await _run_case(dut, x, None, arr, seed=2, headroom=True)
    h.check(got, disc, late, x, None, arr, headroom=True)
    for j in range(L, n):
        assert got[j][0] == [int(v) for v in xq[j - L]], "WET unity not a wire"
    arr2 = _default_arrivals(n)
    for b in range(3, 12):
        arr2[b] = None
    h2, got2, d2, l2, _ = await _run_case(dut, x, None, arr2, seed=3, headroom=True)
    h2.check(got2, d2, l2, x, None, arr2, headroom=True)
    n0 = 3 * B + L
    for j in range(n0 + R, 12 * B + L):
        assert got2[j][0] == [int(v) for v in xq[j - L]], "DRY steady != x_q[n-20]"
    n1 = 12 * B + L
    for j in range(n1, n1 + R):
        assert got2[j][0] == [int(v) for v in xq[j - L]], "unity recovery fade not exact"
    dut._log.info("TIER-1 WET/DRY steady + unity recovery: BIT-EXACT")


@cocotb.test()
async def test_on_time_jitter_and_deadline_boundary(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512 if N_CH <= 8 else 256
    x = stim("sine_off", n, _amp(-6.0), seed=4)
    rng = np.random.default_rng(7)
    nb = (n + B - 1) // B
    arr = {b: b * B + B + int(rng.integers(4, 12)) for b in range(nb)}
    h, got, disc, late, xq = await _run_case(dut, x, None, arr, seed=4, headroom=True)
    ref = h.check(got, disc, late, x, None, arr, headroom=True)
    assert len(ref.misses) == 0, "on-time jitter triggered a miss"
    b = 5
    a11 = _default_arrivals(n); a11[b] = b * B + B + (m.DEADLINE_SAMPLES - 1)
    h11, g11, d11, l11, _ = await _run_case(dut, x, None, a11, seed=5, headroom=True)
    r11 = h11.check(g11, d11, l11, x, None, a11, headroom=True)
    assert len(r11.misses) == 0, "T=11 must be on-time"
    a12 = _default_arrivals(n); a12[b] = b * B + B + m.DEADLINE_SAMPLES
    h12, g12, d12, l12, _ = await _run_case(dut, x, None, a12, seed=6)
    r12 = h12.check(g12, d12, l12, x, None, a12)
    assert r12.misses == [(b, b * B + L)], "T=12 must miss at the boundary"
    dut._log.info("TIER-1 jitter absorption + deadline boundary: BIT-EXACT")


@cocotb.test()
async def test_late_block_discard_fade_recovery(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512 if N_CH <= 8 else 256
    x = stim("noise", n, _amp(-6.0), seed=7)
    b = 5
    arr = _default_arrivals(n)
    arr[b] = b * B + L + 3
    host = lambda blk, bb: -blk if bb == b else blk
    h, got, disc, late, xq = await _run_case(dut, x, host, arr, seed=7)
    ref = h.check(got, disc, late, x, host, arr)
    assert b in ref.late_blocks, "model did not mark block late"
    assert disc == 1, "late block not discarded"
    assert (b, b * B + L) in ref.misses, "late block did not trigger miss"
    dut._log.info("TIER-1 late discard + fade/recovery: BIT-EXACT")


@cocotb.test()
async def test_watchdog_miss_recovery_trajectory(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512 if N_CH <= 8 else 256
    x = stim("noise", n, _amp(-6.0), seed=8)
    b = 5
    arr = _default_arrivals(n); arr[b] = None
    h, got, disc, late, xq = await _run_case(dut, x, None, arr, seed=8, headroom=True)
    ref = h.check(got, disc, late, x, None, arr, headroom=True)
    n0 = b * B + L
    n1 = (b + 1) * B + L
    assert ref.misses == [(b, n0)] and ref.recoveries == [(b + 1, n1)]
    assert got[n0 + R - 1][2] == U, "TO_DRY endpoint not exact"
    assert got[n1 + R - 1][2] == 0, "TO_WET endpoint not exact"
    for k in range(1, R + 1):
        assert got[n0 + k - 1][2] == int(ref.a_q[n0 + k - 1])
        assert got[n1 + k - 1][2] == int(ref.a_q[n1 + k - 1])
    dut._log.info("TIER-1 watchdog trajectory + endpoints: BIT-EXACT")


@cocotb.test()
async def test_overdrive_saturation(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 256
    x = stim("sine_grid", n, _amp(-6.0), seed=9)
    arr = _default_arrivals(n)
    host = lambda blk, bb: 2.0 * blk
    h, got, disc, late, xq = await _run_case(dut, x, host, arr, seed=9, sat_expected=True)
    h.check(got, disc, late, x, host, arr, sat_expected=True)
    for gy, gf, _, _, _, _ in got:
        for c in range(N_CH):
            if gf[c]:
                assert abs(gy[c]) == DMAX, "overdrive not clamped to +/-FS"
    xr = stim("sine_grid", n, _amp(-6.0) / 1.6, seed=10)
    hr = lambda blk, bb: 1.6 * blk
    h2, g2, d2, l2, _ = await _run_case(dut, xr, hr, arr, seed=10, headroom=True)
    h2.check(g2, d2, l2, xr, hr, arr, headroom=True)
    xdc = stim("dc", n, 0.0, seed=11)
    hraw = lambda blk, bb: np.full_like(blk, -1.0)
    h3, g3, d3, l3, _ = await _run_case(dut, xdc, hraw, arr, seed=11, raw_rx=True)
    h3.check(g3, d3, l3, xdc, hraw, arr)
    dut._log.info("TIER-1 overdrive clamp/flag + headroom + raw-code clamp: BIT-EXACT")


@cocotb.test()
async def test_backpressure_multiblock(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512 if N_CH <= 8 else 256
    x = stim("sine_off", n, _amp(-6.0), seed=12)
    arr = _default_arrivals(n)
    h, got, disc, late, xq = await _run_case(dut, x, None, arr, seed=12,
                                             stall_p=0.7, gap_p=0.5, tx_stall_p=0.5,
                                             headroom=True)
    h.check(got, disc, late, x, None, arr, headroom=True)
    dut._log.info("TIER-1 backpressure integrity: BIT-EXACT (no drop/dup)")


@cocotb.test()
async def test_silence_dc_idle(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 256
    arr = _default_arrivals(n)
    xs = stim("silence", n, 0.0)
    h, got, disc, late, _ = await _run_case(dut, xs, None, arr, seed=13, silence=True,
                                            headroom=True)
    h.check(got, disc, late, xs, None, arr, silence=True, headroom=True)
    for amp in (0.5, -0.5):
        xd = stim("dc", n, amp)
        arr2 = _default_arrivals(n)
        for b in range(3, 12):
            arr2[b] = None
        h2, g2, d2, l2, _ = await _run_case(dut, xd, None, arr2, seed=14, headroom=True)
        h2.check(g2, d2, l2, xd, None, arr2, headroom=True)
        for c in range(N_CH):
            col = [g[0][c] for g in g2[L:]]
            assert len(set(col)) == 1, "DC output toggling (limit cycle) ch%d" % c
    dut._log.info("TIER-1 silence/DC idle: exact zero, zero toggling")


@cocotb.test()
async def test_periodic_and_burst_miss(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    n = 512 if N_CH <= 8 else 256
    x = stim("noise", n, _amp(-6.0), seed=15)
    host = lambda blk, bb: 1.6 * blk
    nb = (n + B - 1) // B
    arrp = _default_arrivals(n)
    for b in range(1, nb, 2):
        arrp[b] = None
    h, got, disc, late, _ = await _run_case(dut, x, host, arrp, seed=15)
    h.check(got, disc, late, x, host, arrp)
    arrb = _default_arrivals(n)
    for b in range(3, 12):
        arrb[b] = None
    h2, g2, d2, l2, _ = await _run_case(dut, x, host, arrb, seed=16)
    h2.check(g2, d2, l2, x, host, arrb)
    dut._log.info("TIER-1 periodic/burst miss crossfade: BIT-EXACT")
