"""M3A full-chain end-to-end scoreboard: m3a_system_top (TDM8 serial loopback).

Tier-1 (docs/13 Sec.1) BIT-EXACT, 0 tolerance. The ONLY arithmetic oracles are the
frozen fpga/golden/ models (svf -> comp -> crossbar), reused exactly as in
test_tier1_m3a.py. The failover crossfader is checked with an EXACT INTEGER mirror
of unit_failover_crossfader.mix_clamp (round-nearest ties+inf, symmetric clamp) --
not a float epsilon -- so the whole serial round-trip is bit-exact.

Serial protocol proven (MODE=1 TDM/LJ, 24 audio bits MSB-first + 8 zero pad):
  TX serial frame j (j>=2) = crossfade(beat j-2, unit_b[j-1], pos_at_tick[j-1]);
  TX frames 0 and 1 = 0 (2 boot TX underruns). beat k = route_k(comp(eq(x[k]))).
  The pilot pipeline (<< TDM frame period) makes the 2-frame loopback delay deterministic.

Frame-atomic commit: atomic_ctrl_regbank swaps the ACTIVE bank at frame_tick;
the wrapper replay + pilot unified scheduler make EQ/COMP/ROUTE effective for the
first RX acceptance strictly after the apply edge. F_eff = (#frame_ticks seen when
commit_applied pulses) - 1. Checking EVERY frame bit-exact against the atomic oracle
proves zero mid-frame tearing (any tear would mismatch).

Run (Verilator + cocotb), repo root:
    python3 fpga/sim/gen_comp_luts.py
    make -f "$(cocotb-config --makefiles)/Makefile.sim" \
        SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_system_top \
        VERILOG_SOURCES="$PWD/fpga/rtl/svf_tpt_band.sv \
            $PWD/fpga/rtl/biquad_cascade_5band.sv $PWD/fpga/rtl/compressor_core.sv \
            $PWD/fpga/rtl/halfband_fir.sv $PWD/fpga/rtl/tdm_crossbar_router.sv \
            $PWD/fpga/rtl/m3a_pilot_top.sv $PWD/fpga/rtl/tdm8_i2s_framer.sv \
            $PWD/fpga/rtl/atomic_ctrl_regbank.sv \
            $PWD/fpga/rtl/unit_failover_crossfader.sv $PWD/fpga/rtl/m3a_system_top.sv" \
        MODULE=test_m3a_system_top PYTHONPATH="$PWD/fpga/sim" \
        SIM_BUILD=build/sim_m3a_system \
        EXTRA_ARGS="+incdir+$PWD/fpga/rtl -Wno-fatal -GCLK_PER_BCLK=2 -GHB_TIMEOUT_CYCLES=64"
Deps: 1.8 <= cocotb < 2.0, Verilator >= 5, numpy >= 1.24, pyyaml >= 6.0.
Results: PENDING CI -- not executed in the authoring environment (AGENTS Sec.2.1).
"""
from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

import numpy as np
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer

_HERE = Path(__file__).resolve()
_FPGA = _HERE.parents[1]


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

FS = float(os.environ.get("M3A_FS", "48000"))
NC = int(os.environ.get("M3A_NUM_CHANNELS", "8"))
RAMP = int(os.environ.get("M3A_RAMP", str(m.RAMP_SAMPLES[int(FS)])))
SHIFT = int(os.environ.get("M3A_XFADE_SHIFT", "2"))
CPB = int(os.environ.get("M3A_CLK_PER_BCLK", "2"))
FRAC = int(os.environ.get("COEFF_FRAC", str(svf.COEFF_FRAC_DEFAULT)))
DW = 24
SLOT_BITS = 32
AUDIO_BITS = 24
FRAME_BITS = NC * SLOT_BITS
DMAX = (1 << 23) - 1
UNITY = m.UNITY_Q
DESC_BASE = (NC * 5 + 31) // 32 + 2
NXF = 1 << SHIFT


def _u(v, w):
    return int(v) & ((1 << w) - 1)


def _s(v, w):
    v = int(v) & ((1 << w) - 1)
    return v - (1 << w) if v & (1 << (w - 1)) else v


def _clamp(v):
    return max(-DMAX, min(DMAX, int(v)))


def pack(vals):
    acc = 0
    for c, v in enumerate(vals):
        acc |= _u(v, DW) << (DW * c)
    return acc


def unpack(word):
    return [_s(int(word) >> (DW * c), DW) for c in range(NC)]


def xf_mix(p, b, pos):
    """EXACT integer mirror of unit_failover_crossfader.mix_clamp (per channel)."""
    half = (1 << (SHIFT - 1)) if SHIFT > 0 else 0
    acc = int(p) * (NXF - pos) + int(b) * pos
    sh = (acc + half) >> SHIFT
    return _clamp(sh)


def desc(op, chan=0, band=0, src=0, addr=0, ft=0, det=0, wdata=0, valid=1):
    lo = int(wdata) & 0xFFFFFFFF
    whi = (int(wdata) >> 32) & 0x7
    hi = (whi | (op << 3) | ((chan & 0xF) << 6) | ((band & 7) << 10)
          | ((src & 0xF) << 13) | ((addr & 7) << 17) | ((ft & 7) << 20)
          | ((det & 1) << 23) | ((valid & 1) << 31))
    return lo, hi


def eq_packet(f0, Q, gain_db, ft="bell"):
    return svf.quantize_coeffs(float(f0), float(Q), float(gain_db), ft, FS, FRAC).iq


def comp_packet():
    pk = cm.quantize_params(FS, -20.0, 1.0, 0.0, 10.0, 100.0, 0.0, "peak", 10.0)
    return (pk.T_q, pk.W_q, pk.slope_q, pk.knee_q, pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q)


def identity_words():
    G = np.zeros((NC, NC))
    for d in range(NC):
        G[d, d] = 1.0
    return m.quantize_gains(G)


class Harness:
    def __init__(self, dut):
        self.d = dut
        self.stop = False
        self.tick = 0
        self.pos_at_tick = []
        self.ub_at_tick = []
        self.applied = []
        self.tx = []
        self.audio_start = 1 << 30
        self.audio = []
        self.ub_fun = lambda j: [0] * NC
        self.rx_f = 0
        self.prev_desc_cnt = 0

    async def reset(self):
        d = self.d
        d.rst.value = 1
        d.rx_sd_in.value = 0
        d.unit_b_in.value = 0
        d.unit_b_ok.value = 0
        d.reg_we.value = 0
        d.reg_addr.value = 0
        d.reg_wdata.value = 0
        d.reg_be.value = 0xF
        d.reg_commit.value = 0
        d.reg_epoch.value = 0
        d.reg_scene_recall.value = 0
        d.reg_rd_addr.value = 0
        d.reg_rd_sel_shadow.value = 0
        d.hard_mute.value = 0
        d.sat_clear.value = 0
        for _ in range(6):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        d.unit_b_ok.value = 1
        self.tick = 0
        self.pos_at_tick = []
        self.ub_at_tick = []
        self.applied = []
        self.tx = []
        self.rx_f = 0
        self.prev_desc_cnt = 0
        self.stop = False
        await RisingEdge(d.clk)
        assert int(d.commit_pending.value) == 0
        assert int(d.active_epoch.value) == 0
        assert int(d.sat_sticky.value) == 0

    async def reg_wr(self, a, data):
        d = self.d
        await FallingEdge(d.clk)
        d.reg_we.value = 1
        d.reg_addr.value = a
        d.reg_wdata.value = int(data) & 0xFFFFFFFF
        d.reg_be.value = 0xF
        d.reg_commit.value = 0
        await FallingEdge(d.clk)
        d.reg_we.value = 0

    async def commit(self, epoch=1):
        d = self.d
        await FallingEdge(d.clk)
        d.reg_commit.value = 1
        d.reg_epoch.value = epoch
        await FallingEdge(d.clk)
        d.reg_commit.value = 0
        for _ in range(4 * FRAME_BITS * CPB):
            await RisingEdge(d.clk)
            if int(d.commit_applied.value) == 1:
                return
        raise RuntimeError("commit_applied timeout")

    async def load_descriptors(self, descs, live_ctrl=0, epoch=1):
        await self.reg_wr(0, live_ctrl)
        for i, (lo, hi) in enumerate(descs):
            await self.reg_wr(DESC_BASE + 2 * i, lo)
            await self.reg_wr(DESC_BASE + 2 * i + 1, hi)
        for i in range(len(descs), self.prev_desc_cnt):
            await self.reg_wr(DESC_BASE + 2 * i, 0)
            await self.reg_wr(DESC_BASE + 2 * i + 1, 0)
        self.prev_desc_cnt = len(descs)
        await self.commit(epoch)

    async def tick_mon(self):
        d = self.d
        while not self.stop:
            await RisingEdge(d.clk)
            if int(d.rst.value):
                continue
            if int(d.frame_tick.value) == 1:
                j = self.tick
                self.pos_at_tick.append(int(d.xfade_pos.value))
                ub = self.ub_fun(j)
                self.ub_at_tick.append(ub)
                d.unit_b_in.value = pack(ub)
                self.tick += 1
            if int(d.commit_applied.value) == 1:
                self.applied.append(self.tick)

    async def rx_drv(self):
        d = self.d
        b = 0
        w = 0
        while not self.stop:
            await FallingEdge(d.rx_bclk_out)
            await Timer(1, units="ns")
            if int(d.rst.value):
                b = 0
                continue
            if int(d.rx_fsync_out.value) == 1:
                b = 0
                f = self.rx_f
                if f >= self.audio_start and (f - self.audio_start) < len(self.audio):
                    w = pack(self.audio[f - self.audio_start])
                else:
                    w = 0
                self.rx_f += 1
            slot, bit = divmod(b, SLOT_BITS)
            if bit < AUDIO_BITS and slot < NC:
                d.rx_sd_in.value = (w >> (slot * AUDIO_BITS + (AUDIO_BITS - 1 - bit))) & 1
            else:
                d.rx_sd_in.value = 0
            b += 1

    async def tx_mon(self):
        d = self.d
        b = 0
        w = 0
        while not self.stop:
            await RisingEdge(d.tx_bclk_out)
            if int(d.rst.value):
                b = 0
                w = 0
                continue
            if int(d.tx_fsync_out.value) == 1:
                if b == FRAME_BITS:
                    self.tx.append(unpack(w))
                b = 0
                w = 0
            slot, bit = divmod(b, SLOT_BITS)
            sd = int(d.tx_sd_out.value)
            if bit < AUDIO_BITS and slot < NC:
                w |= sd << (slot * AUDIO_BITS + (AUDIO_BITS - 1 - bit))
            else:
                assert sd == 0, "TX non-zero pad bit"
            b += 1

    def start(self):
        cocotb.start_soon(self.tick_mon())
        cocotb.start_soon(self.rx_drv())
        cocotb.start_soon(self.tx_mon())

    async def wait_tx(self, n):
        for _ in range(max(80, n - len(self.tx) + 20) * FRAME_BITS * CPB):
            if len(self.tx) >= n:
                return
            await RisingEdge(self.d.clk)
        raise RuntimeError("TX capture timeout got=%d exp=%d" % (len(self.tx), n))

    async def wait_tick(self, n):
        for _ in range(max(80, n - self.tick + 20) * FRAME_BITS * CPB):
            if self.tick >= n:
                return
            await RisingEdge(self.d.clk)
        raise RuntimeError("tick timeout")

    def beat_global(self, g, beats):
        if g < self.audio_start:
            return [0] * NC
        idx = g - self.audio_start
        if idx < len(beats):
            return [int(v) for v in beats[idx]]
        return [0] * NC

    def check_serial(self, beats, n_tx):
        """Bit-exact serial round-trip vs oracle beats + exact crossfader mirror."""
        assert self.tx[0] == [0] * NC, "TX frame0 not zero"
        assert self.tx[1] == [0] * NC, "TX frame1 not zero"
        mism = []
        for j in range(2, n_tx):
            if j - 1 >= len(self.pos_at_tick):
                break
            pos = self.pos_at_tick[j - 1]
            ub = self.ub_at_tick[j - 1]
            bg = self.beat_global(j - 2, beats)
            exp = [xf_mix(ub[c], bg[c], pos) for c in range(NC)]
            if self.tx[j] != exp:
                mism.append((j, pos, exp, self.tx[j]))
        for mm in mism[:8]:
            self.d._log.error("MISMATCH frame=%d pos=%d exp=%s got=%s" % mm)
        assert not mism, "TIER-1 FAIL: %d serial bit mismatches (gate: 0)" % len(mism)


def _beats_unity(xq):
    return np.array([[_clamp(v) for v in row] for row in xq], dtype=np.int64)


def _beats_atomic(xq, f2, g2_words):
    n = len(xq)
    cp = np.array([[_clamp(v) for v in row] for row in xq], dtype=np.int64)
    # ch0 band2: 0 dB bell for frames < f2, +6 dB bell for frames >= f2
    u = cp[:, 0].astype(np.float64) / 2.0 ** svf.DATA_FRAC
    sig = np.concatenate([u, [0.0]])
    gain = np.array([0.0] * f2 + [6.0] * (n - f2) + [6.0])
    params = dict(fs=FS, ftype="bell",
                  f0=np.full(n + 1, 1000.0), Q=np.full(n + 1, 2.0), gain_db=gain)
    ref = svf.svf_bit_accurate(sig, params, coeff_frac_bits=FRAC)
    cp[:, 0] = ref.y_q[1:]
    # unity COMP is an exact wire (frozen header); other channels/strips unity.
    X = cp.astype(np.float64) / 2.0 ** m.DATA_FRAC
    Xp = np.vstack([X, np.zeros((1, NC))])
    G1 = np.zeros((NC, NC))
    for d in range(NC):
        G1[d, d] = 1.0
    G2 = G1.copy()
    G2[0, 0] = 0.0
    G2[0, 1] = 1.0
    commits = [m.Commit(0, G1), m.Commit(f2, G2)]
    refx = m.crossbar_bit_accurate(Xp, commits, RAMP)
    return refx.y_q[1:]


@cocotb.test()
async def test_unity_bypass_roundtrip(dut):
    """Serial TDM8 RX -> pilot(unity) -> crossfader -> TX bit-exact round-trip."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = Harness(dut)
    await h.reset()
    h.start()
    # boot: force_backup=1 (local Unit A), identity route. EQ/COMP reset = unity.
    descs = []
    for d in range(NC):
        descs.append(desc(3, chan=d, src=d, wdata=UNITY))
    descs.append(desc(6))
    await h.load_descriptors(descs, live_ctrl=0x1, epoch=1)
    await h.wait_tick(h.applied[0] + 6)
    n = 64
    rng = np.random.default_rng(7)
    sig = rng.uniform(-0.5, 0.5, (n, NC))
    xq = m.quantize_signal(sig)
    h.audio = [[int(v) for v in row] for row in xq]
    h.audio_start = h.tick + 2
    a0 = h.audio_start
    await h.wait_tx(a0 + n + 4)
    h.stop = True
    await RisingEdge(dut.clk)
    beats = _beats_unity(xq)
    h.check_serial(beats, a0 + n + 2)
    # steady-state unity wire: TX frame j == RX frame j-2 (pos == N)
    for j in range(a0 + 6, a0 + n + 2):
        assert h.tx[j] == [_clamp(v) for v in xq[j - 2 - a0]], "unity wire not exact"
    assert int(dut.active_is_backup.value) == 1
    assert int(dut.xfade_pos.value) == NXF
    assert int(dut.sat_sticky.value) == 0
    assert int(dut.rx_overrun_cnt.value) == 0
    assert int(dut.tx_underrun_cnt.value) == 2
    dut._log.info("UNITY round-trip bit-exact; A0=%d underrun=%d" % (a0, int(dut.tx_underrun_cnt.value)))


@cocotb.test()
async def test_atomic_eq_route_commit(dut):
    """One regbank commit swaps EQ(ch0,band2) + crossbar route; zero mid-frame tear."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = Harness(dut)
    await h.reset()
    h.start()
    iq0 = eq_packet(1000.0, 2.0, 0.0, "bell")
    cp0 = comp_packet()
    boot = []
    for a in range(8):
        boot.append(desc(1, chan=0, band=2, addr=a, ft=0, wdata=iq0[a]))
    boot.append(desc(4, chan=0, band=2))
    for a in range(8):
        boot.append(desc(2, chan=0, addr=a, det=0, wdata=cp0[a]))
    boot.append(desc(5, chan=0))
    for d in range(NC):
        boot.append(desc(3, chan=d, src=d, wdata=UNITY))
    boot.append(desc(6))
    assert len(boot) <= (64 - DESC_BASE) // 2
    await h.load_descriptors(boot, live_ctrl=0x1, epoch=1)
    await h.wait_tick(h.applied[0] + 6)
    n = 2 * RAMP + 128
    rng = np.random.default_rng(11)
    sig = rng.uniform(-0.25, 0.25, (n, NC))
    xq = m.quantize_signal(sig)
    h.audio = [[int(v) for v in row] for row in xq]
    h.audio_start = h.tick + 2
    a0 = h.audio_start
    # arm the unified switch at audio-relative frame RAMP+10 (spacing >= RAMP)
    await h.wait_tick(a0 + RAMP + 10)
    iq6 = eq_packet(1000.0, 2.0, 6.0, "bell")
    sw = []
    for a in range(8):
        sw.append(desc(1, chan=0, band=2, addr=a, ft=0, wdata=iq6[a]))
    sw.append(desc(4, chan=0, band=2))
    sw.append(desc(3, chan=0, src=0, wdata=0))
    sw.append(desc(3, chan=0, src=1, wdata=UNITY))
    sw.append(desc(6))
    await h.load_descriptors(sw, live_ctrl=0x1, epoch=2)
    f_eff2 = h.applied[-1] - 1
    f2 = f_eff2 - a0
    assert f2 >= RAMP, "route commit spacing < RAMP (f2=%d)" % f2
    await h.wait_tx(a0 + f2 + RAMP + 32)
    h.stop = True
    await RisingEdge(dut.clk)
    beats = _beats_atomic(xq, f2, None)
    h.check_serial(beats, a0 + f2 + RAMP + 16)
    assert int(dut.sat_sticky.value) == 0
    assert int(dut.rx_overrun_cnt.value) == 0
    dut._log.info("ATOMIC commit bit-exact; F_eff2=%d f2=%d (no tearing)" % (f_eff2, f2))


@cocotb.test()
async def test_failover_crossfade(dut):
    """unit_b_ok drop -> smooth ramp to local Unit A; clear_fault -> recover."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    h = Harness(dut)
    await h.reset()
    h.start()
    boot = []
    for d in range(NC):
        boot.append(desc(3, chan=d, src=d, wdata=UNITY))
    boot.append(desc(6))
    await h.load_descriptors(boot, live_ctrl=0x0, epoch=1)  # force=0, auto=0, clear=0
    await h.wait_tick(h.applied[0] + 4)

    def ub_fun(j):
        return [_clamp(((c * 7919 + j * 104729 + 12345) % 16777215) - 8388607) for c in range(NC)]

    h.ub_fun = ub_fun
    n = 64
    rng = np.random.default_rng(21)
    sig = rng.uniform(-0.25, 0.25, (n, NC))
    xq = m.quantize_signal(sig)
    h.audio = [[int(v) for v in row] for row in xq]
    h.audio_start = h.tick + 2
    a0 = h.audio_start
    dut.unit_b_ok.value = 1
    # phase 1: primary passthrough (pos == 0)
    await h.wait_tx(a0 + 12)
    for j in range(a0 + 2, a0 + 12):
        assert h.pos_at_tick[j - 1] == 0
        assert h.tx[j] == [_clamp(v) for v in ub_fun(j - 1)], "primary passthrough not exact"
    # drop Unit B health -> watchdog timeout -> ramp to backup
    dut.unit_b_ok.value = 0
    await h.wait_tx(a0 + 30)
    assert int(dut.fault_latched.value) == 1
    assert int(dut.active_is_backup.value) == 1
    assert int(dut.xfade_pos.value) == NXF
    # backup endpoint: TX == local Unit A audio (unity identity chain)
    for j in range(a0 + 24, a0 + 30):
        assert h.tx[j] == [_clamp(v) for v in xq[j - 2 - a0]], "backup endpoint not exact"
    # recover: Unit B healthy + clear_fault (latch mode)
    dut.unit_b_ok.value = 1
    await h.load_descriptors([], live_ctrl=0x4, epoch=3)  # clear_fault=1
    await h.wait_tx(a0 + 48)
    assert int(dut.active_is_backup.value) == 0
    assert int(dut.xfade_pos.value) == 0
    for j in range(a0 + 42, a0 + 48):
        assert h.tx[j] == [_clamp(v) for v in ub_fun(j - 1)], "recovery passthrough not exact"
    # single-step pos invariant across the whole run
    for j in range(1, len(h.pos_at_tick)):
        assert abs(h.pos_at_tick[j] - h.pos_at_tick[j - 1]) <= 1, "xfade_pos teleported"
    h.stop = True
    await RisingEdge(dut.clk)
    beats = _beats_unity(xq)
    h.check_serial(beats, a0 + 48)
    assert int(dut.rx_overrun_cnt.value) == 0
    dut._log.info("FAILOVER bit-exact (primary/ramp/backup/recover); A0=%d" % a0)
