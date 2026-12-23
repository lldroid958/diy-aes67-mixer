"""Tier-1 BIT-EXACT scoreboard: channel_meter_and_hit_det RTL vs an IN-TEST
integer reference model (0 tolerance, every cycle).

The integer model below is the arithmetic oracle: it is the Q1.23/Q0.16
fixed-point port of tools/sim_drum_hit_detector.py :: detect_slope (leaky-max
envelope + rising ENV_GATE crossing + refractory-from-last-accepted-hit) plus
the GAP-13 peak-hold/clip metering. A separate, clearly-labelled Tier-2-style
cross-check compares the integer model's hit indices against the repo float64
model on the repo's deterministic synthetic signals.

Run (Icarus + cocotb>=1.8,<2.0), from repo root — see
fpga/sim/targets/channel_meter_and_hit_det.mk. Parameters are passed both via
iverilog -P (compile) and matching env vars (this model).
"""
from __future__ import annotations

import importlib.util
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

_HERE = Path(__file__).resolve()
_ROOT = _HERE.parents[2]

# ---- elaboration parameters (must match the -P overrides in the .mk) --------
N        = int(os.environ.get("NUM_CHANNELS", "4"))
DW       = int(os.environ.get("DATA_W", "24"))
HCW      = int(os.environ.get("HIT_CNT_W", "16"))
R        = int(os.environ.get("REFRACTORY_SAMPLES", "480"))
GATE     = int(os.environ.get("ENV_GATE", str(round(0.12 * 2**23))))
ENV_DEC  = int(os.environ.get("ENV_DECAY", "65513"))
BASE_DEC = int(os.environ.get("BASE_DECAY", "65534"))
PEAK_DEF = int(os.environ.get("PEAK_DECAY_DEFAULT", "65531"))
CLIP_TH  = int(os.environ.get("CLIP_THRESH", str(2**23 - 1)))
MAXRECT  = 2 ** (DW - 1)
CNT_MAX  = (1 << HCW) - 1
UMASK    = (1 << DW) - 1


def _u(v, w):
    return int(v) & ((1 << w) - 1)


class RefModel:
    """Cycle-exact integer mirror of the RTL (the Tier-1 oracle)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.peak = [0] * N
        self.clip = [0] * N
        self.envf = [0] * N
        self.envs = [0] * N
        self.refr = [0] * N
        self.cnt  = [0] * N

    def step(self, rst, in_valid, in_ch, in_sample, peak_decay,
             clr_clip, clr_clip_all, clr_peak, clr_peak_all):
        hp = [0] * N
        if rst:
            self.reset()
        else:
            fire = bool(in_valid) and (0 <= in_ch < N)   # in_ready == 1
            if fire:
                c = in_ch
                r = abs(int(in_sample))
                if not (clr_peak_all or ((clr_peak >> c) & 1)):
                    pd = (self.peak[c] if peak_decay == 0xFFFF
                          else (self.peak[c] * peak_decay) >> 16)
                    self.peak[c] = r if r > pd else pd
                if not (clr_clip_all or ((clr_clip >> c) & 1)):
                    if r >= CLIP_TH:
                        self.clip[c] = 1
                df = (self.envf[c] * ENV_DEC) >> 16
                enf = r if r > df else df
                cross = (enf > GATE) and (self.envf[c] <= GATE)
                rn = self.refr[c] - 1 if self.refr[c] > 0 else 0
                hit = cross and (rn == 0)
                self.refr[c] = R if hit else rn
                self.envf[c] = enf
                ds = (self.envs[c] * BASE_DEC) >> 16
                self.envs[c] = r if r > ds else ds
                if hit:
                    self.cnt[c] = CNT_MAX if self.cnt[c] == CNT_MAX else self.cnt[c] + 1
                    hp[c] = 1
            for c in range(N):                          # clears dominant
                if clr_peak_all or ((clr_peak >> c) & 1):
                    self.peak[c] = 0
                if clr_clip_all or ((clr_clip >> c) & 1):
                    self.clip[c] = 0
        return {"peak": list(self.peak), "clip": list(self.clip),
                "envf": list(self.envf), "envs": list(self.envs),
                "cnt": list(self.cnt), "hit_pulse": hp}


def _read_outputs(dut):
    mp = int(dut.meter_peak.value)
    ef = int(dut.env_fast_level.value)
    bl = int(dut.base_level.value)
    hc = int(dut.hit_count.value)
    cf = int(dut.clip_flag.value)
    hp = int(dut.hit_pulse.value)
    return {
        "peak": [(mp >> (c * DW)) & UMASK for c in range(N)],
        "envf": [(ef >> (c * DW)) & UMASK for c in range(N)],
        "envs": [(bl >> (c * DW)) & UMASK for c in range(N)],
        "cnt":  [(hc >> (c * HCW)) & CNT_MAX for c in range(N)],
        "clip": [(cf >> c) & 1 for c in range(N)],
        "hit_pulse": [(hp >> c) & 1 for c in range(N)],
    }


def _compare(dut, exp, tag):
    got = _read_outputs(dut)
    for k in exp:
        assert got[k] == exp[k], f"{tag}: {k} mismatch got={got[k]} exp={exp[k]}"
    assert int(dut.in_ready.value) == 1, f"{tag}: in_ready != 1"
    assert int(dut.hit_any.value) == (1 if any(exp["hit_pulse"]) else 0), \
        f"{tag}: hit_any mismatch"


class Harness:
    def __init__(self, dut):
        self.dut = dut
        self.model = RefModel()

    async def start(self):
        cocotb.start_soon(Clock(self.dut.clk, 10, units="ns").start())

    async def cycle(self, rst=0, in_valid=0, in_ch=0, in_sample=0,
                    peak_decay=None, clr_clip=0, clr_clip_all=0,
                    clr_peak=0, clr_peak_all=0, tag=""):
        d = self.dut
        if peak_decay is None:
            peak_decay = PEAK_DEF
        await FallingEdge(d.clk)
        d.rst.value = rst
        d.in_valid.value = in_valid
        d.in_ch.value = in_ch
        d.in_sample.value = _u(in_sample, DW)
        d.peak_decay.value = peak_decay
        d.clr_clip.value = clr_clip
        d.clr_clip_all.value = clr_clip_all
        d.clr_peak.value = clr_peak
        d.clr_peak_all.value = clr_peak_all
        exp = self.model.step(rst, in_valid, in_ch, int(in_sample), peak_decay,
                              clr_clip, clr_clip_all, clr_peak, clr_peak_all)
        await RisingEdge(d.clk)
        await ReadOnly()
        _compare(d, exp, tag or "cycle")
        return exp

    async def do_reset(self):
        for _ in range(4):
            await self.cycle(rst=1, tag="reset")
        await self.cycle(rst=0, tag="post-reset")


def _load_drum():
    p = _ROOT / "tools" / "sim_drum_hit_detector.py"
    spec = importlib.util.spec_from_file_location("drum_ref", str(p))
    mod = importlib.util.module_from_spec(spec)
    sys.modules["drum_ref"] = mod
    spec.loader.exec_module(mod)
    return mod


def _int_hits(xq, gate=GATE, decay=ENV_DEC, refr=R):
    env = 0
    rc = 0
    out = []
    for idx, x in enumerate(xq):
        r = abs(int(x))
        d = (env * decay) >> 16
        en = r if r > d else d
        cross = (en > gate) and (env <= gate)
        rn = rc - 1 if rc > 0 else 0
        if cross and rn == 0:
            out.append(idx)
            rc = refr
        else:
            rc = rn
        env = en
    return out


@cocotb.test()
async def test_reset_values(dut):
    h = Harness(dut)
    await h.start()
    await h.do_reset()
    got = _read_outputs(dut)
    for k in ("peak", "clip", "envf", "envs", "cnt", "hit_pulse"):
        assert got[k] == [0] * N, f"reset: {k} not cleared"


@cocotb.test()
async def test_meter_peak_clip(dut):
    h = Harness(dut)
    await h.start()
    await h.do_reset()
    # instantaneous attack + infinite hold
    await h.cycle(in_valid=1, in_ch=0, in_sample=0x400000, peak_decay=0xFFFF, tag="atk0")
    await h.cycle(in_valid=1, in_ch=0, in_sample=0x100000, peak_decay=0xFFFF, tag="hold")
    assert h.model.peak[0] == 0x400000
    # negative full-scale -> rect 2^23, clip set
    await h.cycle(in_valid=1, in_ch=1, in_sample=-(2**23), tag="negfs")
    assert h.model.clip[1] == 1 and h.model.peak[1] == MAXRECT
    # clip threshold boundary on ch2
    await h.cycle(in_valid=1, in_ch=2, in_sample=CLIP_TH - 1, tag="below")
    assert h.model.clip[2] == 0
    await h.cycle(in_valid=1, in_ch=2, in_sample=CLIP_TH, tag="at")
    assert h.model.clip[2] == 1
    # per-channel clip clear (mask) + global peak clear, dominant over set
    await h.cycle(in_valid=1, in_ch=1, in_sample=-(2**23),
                  clr_clip=(1 << 1), clr_peak_all=1, tag="clr")
    assert h.model.clip[1] == 0 and all(p == 0 for p in h.model.peak)
    # programmable decay: peak_decay=0 -> peak follows |x|
    await h.cycle(in_valid=1, in_ch=3, in_sample=0x300000, peak_decay=0, tag="d0")
    await h.cycle(in_valid=1, in_ch=3, in_sample=0x010000, peak_decay=0, tag="d0b")
    assert h.model.peak[3] == 0x010000
    for _ in range(40):
        await h.cycle(in_valid=1, in_ch=3, in_sample=0, peak_decay=60000, tag="decay")


@cocotb.test()
async def test_hit_refractory(dut):
    h = Harness(dut)
    await h.start()
    await h.do_reset()
    loud = GATE + 1
    accepted = []
    idx = 0
    # alternate loud/quiet to force repeated gate crossings; spacing R enforced
    for k in range(6 * R + 20):
        s = loud if (k % 2 == 0) else 0
        exp = await h.cycle(in_valid=1, in_ch=0, in_sample=s, tag=f"refr{k}")
        if exp["hit_pulse"][0]:
            accepted.append(idx)
        idx += 1
    for a, b in zip(accepted, accepted[1:]):
        assert b - a >= R, f"refractory violated: {a} -> {b} (R={R})"
    assert len(accepted) >= 2, "no hits observed"


@cocotb.test()
async def test_hit_count_saturation(dut):
    if HCW > 8:
        dut._log.info("HIT_CNT_W=%d > 8; saturation reached only in fast run", HCW)
        return
    h = Harness(dut)
    await h.start()
    await h.do_reset()
    target = CNT_MAX + 5
    hits = 0
    k = 0
    while hits < target and k < target * (R + 2) + 100:
        s = (GATE + 1) if (k % (R + 1) == 0) else 0
        exp = await h.cycle(in_valid=1, in_ch=0, in_sample=s, tag=f"sat{k}")
        hits += exp["hit_pulse"][0]
        k += 1
    assert h.model.cnt[0] == CNT_MAX, f"counter did not saturate: {h.model.cnt[0]}"


@cocotb.test()
async def test_repo_signal_rtl(dut):
    if R != 480:
        dut._log.info("REFRACTORY_SAMPLES=%d != 480; skipping 48 kHz replay", R)
        return
    drum = _load_drum()
    import numpy as np
    fs = 48000
    seed = drum._seed_for(fs, -28.0)
    mix, _clean, _bleed, _onsets, _rp = drum.build_signals(fs, -28.0, seed)
    xq = np.clip(np.round(mix * 2**23), -2**23, 2**23 - 1).astype(np.int64)
    h = Harness(dut)
    await h.start()
    await h.do_reset()
    n_hits = 0
    for i, x in enumerate(xq):
        exp = await h.cycle(in_valid=1, in_ch=0, in_sample=int(x), tag=f"repo{i}")
        n_hits += exp["hit_pulse"][0]
    expect = _int_hits(xq)
    assert n_hits == len(expect), f"RTL hits {n_hits} != integer model {len(expect)}"
    assert n_hits == 5, f"expected 5 detections on repo -28 dB vector, got {n_hits}"


@cocotb.test()
async def test_repo_crosscheck_int_vs_float(dut):
    """Tier-2-style intent check (NOT the bit-exact gate): integer fixed-point
    hit indices vs repo float64 detect_slope on the deterministic repo vectors.
    Verified Delta==0 at 48 kHz for all bleed levels; +/-2 samples tolerance
    guards only against numpy-version ULP jitter at the gate boundary."""
    drum = _load_drum()
    import numpy as np
    fs = 48000
    for bdb in (None, -40.0, -28.0, -20.0, -14.0):
        seed = drum._seed_for(fs, bdb)
        mix, _c, _b, _o, _r = drum.build_signals(fs, bdb, seed)
        xq = np.clip(np.round(mix * 2**23), -2**23, 2**23 - 1).astype(np.int64)
        ih = _int_hits(xq, refr=480)
        fh = [d[0] for d in drum.detect_slope(mix, fs)]
        assert len(ih) == len(fh), f"bleed={bdb}: count {len(ih)} != {len(fh)}"
        for a, b in zip(ih, fh):
            assert abs(a - b) <= 2, f"bleed={bdb}: index {a} vs {b}"


@cocotb.test()
async def test_random_stress(dut):
    h = Harness(dut)
    await h.start()
    await h.do_reset()
    rng = random.Random(20261224)
    for k in range(2500):
        iv = 1 if rng.random() < 0.8 else 0
        ch = rng.randrange(N)
        s = rng.randint(-(2**23), 2**23 - 1)
        pd = rng.choice([0xFFFF, 0, PEAK_DEF, 60000, 65513, rng.randrange(65536)])
        cc = rng.randrange(1 << N) if rng.random() < 0.05 else 0
        cp = rng.randrange(1 << N) if rng.random() < 0.05 else 0
        cca = 1 if rng.random() < 0.02 else 0
        cpa = 1 if rng.random() < 0.02 else 0
        await h.cycle(in_valid=iv, in_ch=ch, in_sample=s, peak_decay=pd,
                      clr_clip=cc, clr_clip_all=cca, clr_peak=cp,
                      clr_peak_all=cpa, tag=f"rnd{k}")
