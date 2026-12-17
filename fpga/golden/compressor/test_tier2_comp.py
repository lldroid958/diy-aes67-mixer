"""Tier-2 (Gate A1) Python verification for the compressor — Phase 0 (docs/13 §4).

Run from repo root:
    python3 -m unittest fpga/golden/compressor/test_tier2_comp.py
or: python3 fpga/golden/compressor/test_tier2_comp.py
Deps (stdlib + these): python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"
Optional fast mode: TIER2_FAST=1 (shrinks the corner matrix, keeps every gate).

Gates & vectors are READ from fpga/golden/contracts/compressor.yaml (single source
of truth, AGENTS.md §1). Nothing is weakened to pass (AGENTS.md §2.2). Block class
is dynamic_nonlinear: the primary metrics are gain-reduction trajectory in dB vs
time, attack/release timing, and overshoot — NOT sample-wise waveform diff.
"""
from __future__ import annotations
import math
import os
import sys
import unittest
from pathlib import Path
import numpy as np

try:
    from . import comp_model as m
except ImportError:  # direct-script execution
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import comp_model as m

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "compressor.yaml"
FAST = os.environ.get("TIER2_FAST", "0") == "1"
WORST = {}
MUT = []
APPROX = {}


def load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)


C = load_contract()
G = C.get("tier2_gate", C.get("tier2_gate_preliminary"))
RATES = list(C["interface"]["sample_rates_hz"])
VM = C["vector_matrix"]
DETS = VM["detector"] if not FAST else ["peak"]
STEADY = float(G["gr_steady_mask_db"])
TRANS = float(G["gr_transient_mask_db"])
ATK_PCT = float(G["attack_time_error_pct_max"])
REL_PCT = float(G["release_time_error_pct_max"])
TIM_FLOOR = float(G["timing_error_floor_samples"])
OVER = float(G["gr_overshoot_db_max"])
SAT_MAX = int(G["sat_flag_events_max"])
IDLE_LSB = float(G["idle_tail_lsb_max"])
XMASK = float(G["cross_rate_gr_time_mask_db"])
LOG_ERR = float(G["log2_lut_max_err_db"])
EXP_ERR = float(G["exp2_lut_max_err_db"])
GC_ERR = float(G["gain_curve_error_db_max"])
GC_LO, GC_HI = (float(v) for v in G["gain_curve_domain_db"])
OUT_LVL = float(G["output_level_steady_mask_db"])
ZIP_MAX = float(G["sweep_zipper_dbc_max"])
BURST_F = float(VM["burst_tone_hz"])
CARRIER = float(VM["sweep_carrier_hz"])
LONG_REL = float(VM["long_release_ms"])
TAIL_TAU = int(VM["tail_window_tau"]) if not FAST else 4
INV_E = 1.0 / math.e


def record(fs, det, **kw):
    d = WORST.setdefault((fs, det), {})
    for k, v in kw.items():
        if k == "sat":
            d[k] = d.get(k, 0) + v
        elif k in ("unity", "bypass", "idle_zero", "tail_mono", "tail_nostall"):
            d[k] = d.get(k, True) and v
        elif k == "idle_lsb":
            d[k] = max(d.get(k, 0), v)
        else:
            d[k] = max(d.get(k, -1e9), v)


def frame_hold(values, n, frame):
    """Atomic frame-boundary parameter trajectory: one packet held for a whole frame."""
    values = np.asarray(values, dtype=float)
    nf = (n + frame - 1) // frame
    per = np.interp(np.linspace(0, 1, nf), np.linspace(0, 1, len(values)), values)
    return np.repeat(per, frame)[:n]


def burst_signal(fs, ta_ms, tr_ms, hi_db=-6.0, lo_db=-30.0, mk_db=0.0, f=BURST_F):
    headroom = 10.0 ** (-mk_db / 20.0)
    hi = min(0.99 * headroom, 10.0 ** (hi_db / 20.0))
    lo = 10.0 ** (lo_db / 20.0)
    n_sil = int(0.03 * fs)
    n_hi = int(max(0.25, 6 * ta_ms * 1e-3 + 0.1) * fs)
    n_lo = int(max(0.25, 6 * tr_ms * 1e-3 + 0.1) * fs)
    n_tail = int(max(0.15, 2 * tr_ms * 1e-3) * fs)
    n = n_sil + n_hi + n_lo + n_tail
    x = np.zeros(n)
    t_hi = np.arange(n_hi) / fs
    t_lo = np.arange(n_lo) / fs
    x[n_sil:n_sil + n_hi] = hi * np.sin(2 * np.pi * f * t_hi)
    x[n_sil + n_hi:n_sil + n_hi + n_lo] = lo * np.sin(2 * np.pi * f * t_lo + 0.7)
    a, b = n_sil, n_sil + n_hi
    c = b + n_lo
    steady_hi = slice(a + int(0.6 * n_hi), b)
    steady_lo = slice(b + int(0.6 * n_lo), c)
    return x, dict(a=a, b=b, c=c, n=n, steady_hi=steady_hi, steady_lo=steady_lo, hi=hi, lo=lo)


def burst_metrics(rb, rf, w):
    a, b, c = w["a"], w["b"], w["c"]
    gb, gf = rb.gr_db, rf.gr_db
    steady = np.concatenate([gb[w["steady_hi"]] - gf[w["steady_hi"]],
                             gb[w["steady_lo"]] - gf[w["steady_lo"]]])
    mask = np.ones(c - a, dtype=bool)
    mask[w["steady_hi"].start - a:w["steady_hi"].stop - a] = False
    mask[w["steady_lo"].start - a:w["steady_lo"].stop - a] = False
    trans = (gb[a:c] - gf[a:c])[mask]
    # Overshoot = over-compression vs the intent trajectory (bit GR above float GR).
    # The absolute settled-target overshoot is measured on DC steps in the timing test.
    over = float(np.max(gb[a:b] - gf[a:b]))
    return dict(gr_steady=float(np.max(np.abs(steady))),
                gr_trans=float(np.max(np.abs(trans))),
                overshoot=max(0.0, over),
                sat=int(rb.sat_flag.sum()))


def cross_time(gr, fs, n0, level, rising=True):
    seg = gr[n0 + 1:]
    idx = np.where(seg >= level)[0] if rising else np.where(seg <= level)[0]
    if len(idx) == 0:
        return float("nan")
    k = int(idx[0]) + n0 + 1
    g1 = gr[k]; g0 = gr[k - 1]
    frac = (level - g0) / (g1 - g0) if g1 != g0 else 0.0
    frac = min(1.0, max(0.0, frac))
    return (k - 1 + frac - n0) / fs


def timing_allowance(tau_s, fs, pct):
    return max(pct * 1e-2 * tau_s, TIM_FLOOR / fs)


class TestStaticTransferCurve(unittest.TestCase):
    def test_curve(self):
        knees = [0.0, 6.0, 24.0] if not FAST else [0.0, 6.0]
        ratios = [1.0, 4.0, 20.0, 64.0] if not FAST else [4.0, 64.0]
        levels = np.arange(-70.0, -0.5, 2.0 if not FAST else 6.0)
        T = -20.0
        tau = 0.2e-3
        for fs in RATES:
            N = int(30 * tau * fs) + 10
            for det in DETS:
                for W in knees:
                    for R in ratios:
                        p = m.CompParams(fs=fs, threshold_db=T, ratio=R, knee_db=W,
                                         attack_ms=tau * 1e3, release_ms=tau * 1e3,
                                         detector=det, rms_ms=tau * 1e3)
                        for L in levels:
                            xx = 10.0 ** (L / 20.0)
                            x = np.full(N, xx)
                            rb = m.comp_bit_accurate(x, p)
                            rf = m.comp_float64(x, p)
                            gr_an = m._knee_gr(L, T, R, W)
                            tag = "%dHz %s W=%g R=%g L=%g" % (fs, det, W, R, L)
                            with self.subTest(intent=tag):
                                self.assertLess(abs(rf.gr_db[-1] - gr_an), 1e-7)
                            with self.subTest(gr=tag):
                                self.assertLessEqual(abs(rb.gr_db[-1] - rf.gr_db[-1]), STEADY)
                            sl = slice(int(0.8 * N), N)
                            dl = abs(m.dbfs_rms(rb.y[sl]) - m.dbfs_rms(rf.y[sl]))
                            with self.subTest(outlvl=tag):
                                self.assertLessEqual(dl, OUT_LVL)
                            self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                            record(fs, det, gr_steady=abs(rb.gr_db[-1] - rf.gr_db[-1]),
                                   out_lvl=dl, sat=int(rb.sat_flag.sum()))


class TestSteppedBursts(unittest.TestCase):
    CORNERS = [
        dict(T=-20.0, R=4.0, W=6.0, ta=10.0, tr=100.0, mk=0.0),
        dict(T=-40.0, R=2.0, W=0.0, ta=0.1, tr=1.0, mk=0.0),
        dict(T=-6.0, R=20.0, W=24.0, ta=100.0, tr=100.0, mk=0.0),
        dict(T=-20.0, R=64.0, W=0.0, ta=1.0, tr=10.0, mk=0.0),
        dict(T=-60.0, R=4.0, W=6.0, ta=10.0, tr=100.0, mk=12.0),
        dict(T=0.0, R=2.0, W=6.0, ta=10.0, tr=100.0, mk=0.0),
        dict(T=-20.0, R=1.0, W=6.0, ta=10.0, tr=100.0, mk=0.0),
        dict(T=-20.0, R=4.0, W=1.0, ta=0.1, tr=100.0, mk=0.0),
    ]

    def test_bursts(self):
        corners = self.CORNERS if not FAST else self.CORNERS[:4]
        for fs in RATES:
            for det in DETS:
                for co in corners:
                    p = m.CompParams(fs=fs, threshold_db=co["T"], ratio=co["R"],
                                     knee_db=co["W"], attack_ms=co["ta"],
                                     release_ms=co["tr"], makeup_db=co["mk"], detector=det)
                    x, w = burst_signal(fs, co["ta"], co["tr"], mk_db=co["mk"])
                    rb = m.comp_bit_accurate(x, p)
                    rf = m.comp_float64(x, p)
                    met = burst_metrics(rb, rf, w)
                    tag = "%dHz %s T=%g R=%g W=%g ta=%g tr=%g mk=%g" % (
                        fs, det, co["T"], co["R"], co["W"], co["ta"], co["tr"], co["mk"])
                    with self.subTest(steady=tag):
                        self.assertLessEqual(met["gr_steady"], STEADY)
                    with self.subTest(trans=tag):
                        self.assertLessEqual(met["gr_trans"], TRANS)
                    with self.subTest(over=tag):
                        self.assertLessEqual(met["overshoot"], OVER)
                    with self.subTest(sat=tag):
                        self.assertEqual(met["sat"], SAT_MAX)
                    idle = rb.y_q[w["c"] + int(0.5 * (w["n"] - w["c"])):]
                    with self.subTest(idle=tag):
                        self.assertTrue(np.all(idle == 0))
                    record(fs, det, gr_steady=met["gr_steady"], gr_trans=met["gr_trans"],
                           overshoot=met["overshoot"], sat=met["sat"], idle_zero=True)


class TestAttackReleaseTiming(unittest.TestCase):
    """DC-step ballistics timing. Peak det: vs nominal tau. RMS det: bit-vs-float
    crossing agreement (the detected level is a tau_rms/tau cascade, not a clean step)."""

    def _attack(self, fs, det, ta_ms):
        ta = ta_ms * 1e-3
        p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=0.0,
                         attack_ms=ta_ms, release_ms=100.0, detector=det)
        n0 = 100
        N = n0 + int(6 * ta * fs) + 16
        x = np.zeros(N); x[n0:] = 0.5
        rb = m.comp_bit_accurate(x, p); rf = m.comp_float64(x, p)
        G = float(rf.gr_db[-1])
        tb = cross_time(rb.gr_db, fs, n0, (1 - INV_E) * G, rising=True)
        tf = cross_time(rf.gr_db, fs, n0, (1 - INV_E) * G, rising=True)
        allow = timing_allowance(ta, fs, ATK_PCT)
        over = float(np.max(rb.gr_db[n0:] - G))
        return tb, tf, allow, over, int(rb.sat_flag.sum())

    def _release(self, fs, det, tr_ms):
        tr = tr_ms * 1e-3
        ta = 1e-3
        p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=0.0,
                         attack_ms=1.0, release_ms=tr_ms, detector=det)
        n0 = int(20 * ta * fs) + 100
        n1 = n0 + int(20 * ta * fs)
        N = n1 + int((2.5 * tr + (0.06 if det == "rms" else 0.0)) * fs) + 16
        x = np.zeros(N); x[n0:n1] = 0.5
        rb = m.comp_bit_accurate(x, p); rf = m.comp_float64(x, p)
        G0 = float(rf.gr_db[n1])
        tb = cross_time(rb.gr_db, fs, n1, G0 * INV_E, rising=False)
        tf = cross_time(rf.gr_db, fs, n1, G0 * INV_E, rising=False)
        allow = timing_allowance(tr, fs, REL_PCT)
        return tb, tf, allow, int(rb.sat_flag.sum())

    def test_attack_corners(self):
        corners = [0.1, 1.0, 10.0, 100.0] if not FAST else [0.1, 10.0]
        for fs in RATES:
            for det in DETS:
                for ta in corners:
                    tb, tf, allow, over, sat = self._attack(fs, det, ta)
                    tag = "%dHz %s ta=%gms" % (fs, det, ta)
                    if det == "peak":
                        with self.subTest(bit=tag):
                            self.assertLessEqual(abs(tb - ta * 1e-3), allow)
                        with self.subTest(float=tag):
                            self.assertLessEqual(abs(tf - ta * 1e-3), allow)
                        err = abs(tb - ta * 1e-3) / (ta * 1e-3) * 100
                    else:
                        with self.subTest(bit_vs_float=tag):
                            self.assertLessEqual(abs(tb - tf), allow)
                        err = abs(tb - tf) / (ta * 1e-3) * 100
                    with self.subTest(over=tag):
                        self.assertLessEqual(over, OVER)
                    self.assertEqual(sat, SAT_MAX)
                    record(fs, det, atk_err=err, overshoot=max(0.0, over), sat=sat)

    def test_release_corners(self):
        corners = [1.0, 10.0, 100.0, 2000.0] if not FAST else [10.0, 100.0]
        for fs in RATES:
            for det in DETS:
                for tr in corners:
                    tb, tf, allow, sat = self._release(fs, det, tr)
                    tag = "%dHz %s tr=%gms" % (fs, det, tr)
                    if det == "peak":
                        with self.subTest(bit=tag):
                            self.assertLessEqual(abs(tb - tr * 1e-3), allow)
                        with self.subTest(float=tag):
                            self.assertLessEqual(abs(tf - tr * 1e-3), allow)
                        err = abs(tb - tr * 1e-3) / (tr * 1e-3) * 100
                    else:
                        with self.subTest(bit_vs_float=tag):
                            self.assertLessEqual(abs(tb - tf), allow)
                        err = abs(tb - tf) / (tr * 1e-3) * 100
                    self.assertEqual(sat, SAT_MAX)
                    record(fs, det, rel_err=err, sat=sat)


class TestLongReleaseTail(unittest.TestCase):
    def test_long_tail(self):
        tr = LONG_REL * 1e-3
        for fs in RATES:
            for det in DETS:
                p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=0.0,
                                 attack_ms=1.0, release_ms=LONG_REL, detector=det)
                n0 = 100; n1 = n0 + int(0.2 * fs)
                N = n1 + int(TAIL_TAU * tr * fs)
                x = np.zeros(N); x[n0:n1] = 0.5
                rb = m.comp_bit_accurate(x, p); rf = m.comp_float64(x, p)
                gb, gf = rb.gr_db[n1:], rf.gr_db[n1:]
                dev = float(np.max(np.abs(gb - gf)))
                mono = bool(np.all(np.diff(gb) <= 0))
                ws = fs
                nostall = all(not (gb[k] > 0 and gb[k + ws] >= gb[k])
                              for k in range(0, len(gb) - ws, ws))
                tag = "%dHz %s tauR=%gs" % (fs, det, tr)
                with self.subTest(mask=tag):
                    self.assertLessEqual(dev, TRANS)
                with self.subTest(mono=tag):
                    self.assertTrue(mono)
                with self.subTest(nostall=tag):
                    self.assertTrue(nostall)
                self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                record(fs, det, tail_dev=dev, tail_mono=mono, tail_nostall=nostall,
                       sat=int(rb.sat_flag.sum()))

    def test_release_to_exact_zero_unity(self):
        tr = 200e-3
        for fs in RATES:
            for det in DETS:
                p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=0.0,
                                 attack_ms=1.0, release_ms=tr * 1e3, detector=det)
                n1 = int(0.1 * fs)
                n_tail = int((tr * (math.log(20.0 / 2.0 ** -m.GR_FRAC) + 2)) * fs)
                tone = 0.01 * np.sin(2 * np.pi * BURST_F * np.arange(int(0.05 * fs)) / fs)
                x = np.concatenate([np.full(n1, 0.5), np.zeros(n_tail), tone])
                rb = m.comp_bit_accurate(x, p)
                gr = rb.gr_db
                nz = np.nonzero(gr)[0]
                last = int(nz[-1]) if len(nz) else 0
                zero_after = bool(np.all(gr[last + 1:n1 + n_tail] == 0))
                seg = rb.y_q[n1 + n_tail + 1:]
                xq = m.quantize_signal(x)[n1 + n_tail:-1]
                unity = bool(np.array_equal(seg, xq))
                tag = "%dHz %s" % (fs, det)
                with self.subTest(zero=tag):
                    self.assertTrue(zero_after, "release tail did not reach exact zero")
                with self.subTest(unity=tag):
                    self.assertTrue(unity, "unity not restored after release")
                record(fs, det, unity=unity, idle_zero=zero_after, idle_lsb=0)


class TestCrestFactor(unittest.TestCase):
    def test_crest(self):
        for fs in RATES:
            for det in DETS:
                p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=6.0,
                                 attack_ms=0.1, release_ms=100.0, detector=det)
                N = int(0.5 * fs)
                xi = np.zeros(N)
                xi[::int(0.05 * fs)] = 0.9
                xg = np.zeros(N)
                on = int(0.001 * fs); per = int(0.1 * fs)
                tt = np.arange(on) / fs
                for s in range(0, N - on, per):
                    xg[s:s + on] = 0.7 * np.sin(2 * np.pi * 1000.0 * tt)
                for kind, x in (("impulse", xi), ("gated", xg)):
                    rb = m.comp_bit_accurate(x, p); rf = m.comp_float64(x, p)
                    dev = float(np.max(np.abs(rb.gr_db - rf.gr_db)))
                    tag = "%dHz %s %s" % (fs, det, kind)
                    with self.subTest(gr=tag):
                        self.assertLessEqual(dev, TRANS)
                    with self.subTest(sat=tag):
                        self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                    record(fs, det, gr_trans=dev, sat=int(rb.sat_flag.sum()))


class TestLiveSweepAtomic(unittest.TestCase):
    def test_sweep(self):
        for fs in RATES:
            frame = 48 if fs == 48000 else 96
            N = int(1.0 * fs)
            t = np.arange(N) / fs
            x = 0.25 * np.sin(2 * np.pi * CARRIER * t)
            for det in DETS:
                for kind in ("threshold", "ratio"):
                    if kind == "threshold":
                        Tv = frame_hold(np.linspace(-40.0, -6.0, 64), N, frame)
                        Rv = 4.0
                    else:
                        Tv = -20.0
                        Rv = frame_hold(np.linspace(2.0, 20.0, 64), N, frame)
                    p = m.CompParams(fs=fs, threshold_db=Tv, ratio=Rv, knee_db=6.0,
                                     attack_ms=10.0, release_ms=100.0, detector=det)
                    rb = m.comp_bit_accurate(x, p); rf = m.comp_float64(x, p)
                    dev = float(np.max(np.abs(rb.gr_db - rf.gr_db)))
                    self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                    w = np.hanning(N)
                    R = np.abs(np.fft.rfft((rb.y - rf.y) * w)) / (N / 2)
                    Rc = np.abs(np.fft.rfft(rf.y * w)) / (N / 2)
                    kp = int(round(CARRIER / fs * N))
                    carrier = float(np.max(Rc[kp - 3:kp + 4]))
                    side = R.copy(); side[kp - 6:kp + 7] = 0
                    zip_dbc = 20 * math.log10(float(np.max(side)) / max(carrier, 1e-30))
                    tag = "%dHz %s %s" % (fs, det, kind)
                    with self.subTest(gr=tag):
                        self.assertLessEqual(dev, TRANS)
                    with self.subTest(zip=tag):
                        self.assertLess(zip_dbc, ZIP_MAX)
                    record(fs, det, gr_trans=dev, zipper=zip_dbc, sat=int(rb.sat_flag.sum()))


class TestUnityBypassIdle(unittest.TestCase):
    def test_unity_bypass_idle(self):
        for fs in RATES:
            for det in DETS:
                N = int(0.1 * fs)
                tt = np.arange(N) / fs
                xq_ref = m.quantize_signal
                p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=6.0, detector=det)
                x = 0.01 * np.sin(2 * np.pi * BURST_F * tt)
                rb = m.comp_bit_accurate(x, p)
                u1 = bool(np.array_equal(rb.y_q[1:], xq_ref(x)[:-1]))
                p1 = m.CompParams(fs=fs, threshold_db=-20.0, ratio=1.0, detector=det)
                x2 = 0.5 * np.sin(2 * np.pi * BURST_F * tt)
                rb1 = m.comp_bit_accurate(x2, p1)
                u2 = bool(np.array_equal(rb1.y_q[1:], xq_ref(x2)[:-1]))
                pb = m.CompParams(fs=fs, bypass=True, detector=det)
                rbb = m.comp_bit_accurate(x2, pb)
                bp = bool(np.array_equal(rbb.y_q[1:], xq_ref(x2)[:-1])) and bool(np.all(rbb.gr_db == 0))
                xi = np.zeros(N)
                rbi = m.comp_bit_accurate(xi, p)
                idle = bool(np.all(rbi.y_q == 0)) and bool(np.all(rbi.gr_db == 0))
                tag = "%dHz %s" % (fs, det)
                with self.subTest(unity=tag):
                    self.assertTrue(u1 and u2)
                with self.subTest(bypass=tag):
                    self.assertTrue(bp)
                with self.subTest(idle=tag):
                    self.assertTrue(idle)
                record(fs, det, unity=u1 and u2, bypass=bp, idle_zero=idle, idle_lsb=0,
                       sat=int(rb.sat_flag.sum() + rb1.sat_flag.sum() + rbb.sat_flag.sum() + rbi.sat_flag.sum()))


class TestCrossRate(unittest.TestCase):
    def test_cross_rate(self):
        co = dict(T=-20.0, R=4.0, W=6.0, ta=10.0, tr=100.0)
        grs = {}
        for fs in RATES:
            p = m.CompParams(fs=fs, threshold_db=co["T"], ratio=co["R"], knee_db=co["W"],
                             attack_ms=co["ta"], release_ms=co["tr"], detector="peak")
            x, w = burst_signal(fs, co["ta"], co["tr"])
            rb = m.comp_bit_accurate(x, p)
            grs[fs] = (np.arange(w["n"]) / fs, rb.gr_db)
        if len(RATES) < 2:
            self.skipTest("need two rates")
        f0, f1 = RATES[0], RATES[1]
        t0, g0 = grs[f0]; t1, g1 = grs[f1]
        tc = np.arange(0, min(t0[-1], t1[-1]), 1e-3)
        d = np.abs(np.interp(tc, t0, g0) - np.interp(tc, t1, g1))
        self.assertLessEqual(float(np.max(d)), XMASK)
        for fs in RATES:
            record(fs, "peak", cross_rate=float(np.max(d)))


class TestApproxMathDenseSweep(unittest.TestCase):
    def test_log2_dense(self):
        rng = np.random.default_rng(7)
        ds = list(rng.integers(1, 1 << m.RMS_FRAC, 200000 if not FAST else 40000))
        for e in range(m.RMS_FRAC + 1):
            for k in (-1, 0, 1):
                v = (1 << e) + k
                if v >= 1:
                    ds.append(v)
        err = 0.0
        for d in ds:
            l2 = m.log2_lut(int(d)) / 2.0 ** m.LOG_FRAC
            err = max(err, abs(l2 - math.log2(d)) * 20 * math.log10(2))
        APPROX["log2"] = err
        self.assertLessEqual(err, LOG_ERR)

    def test_exp2_exhaustive(self):
        err = 0.0
        for f in range(1 << m.GR_FRAC):
            i = f >> (m.GR_FRAC - 6); r = f & ((1 << (m.GR_FRAC - 6)) - 1)
            mant = m.EXP_VAL[i] + m.round_nearest(m.EXP_SLP[i] * r, m.GR_FRAC - 6)
            gt = 2.0 ** (f / 2.0 ** m.GR_FRAC) * 2.0 ** m.EXP_FRAC
            err = max(err, abs(20 * math.log10(mant / gt)))
        APPROX["exp2"] = err
        self.assertLessEqual(err, EXP_ERR)

    def test_gain_curve(self):
        err = 0.0
        for gr in np.arange(GC_LO, GC_HI + 1e-9, 0.05 if not FAST else 0.25):
            gq = m.gr_to_gain_q(int(round(gr * 2 ** m.GR_FRAC))) / 2.0 ** m.GAIN_FRAC
            gt = 10.0 ** (-gr / 20.0)
            err = max(err, abs(20 * math.log10(gq / gt)))
        APPROX["gain_curve"] = err
        self.assertLessEqual(err, GC_ERR)


class TestMutation(unittest.TestCase):
    def test_truncate_fails_release_tail(self):
        fs = 96000
        tr = 1.0
        p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=0.0,
                         attack_ms=1.0, release_ms=tr * 1e3, detector="peak")
        n0 = 100; n1 = n0 + int(0.2 * fs); N = n1 + int(6 * tr * fs)
        x = np.zeros(N); x[n0:n1] = 0.5
        rf = m.comp_float64(x, p)
        clean = m.comp_bit_accurate(x, p)
        mut = m.comp_bit_accurate(x, p, truncate=True)
        cd = float(np.max(np.abs(clean.gr_db[n1:] - rf.gr_db[n1:])))
        md = float(np.max(np.abs(mut.gr_db[n1:] - rf.gr_db[n1:])))
        MUT.append(("truncate", "release-tail GR dev (dB)", cd, md, TRANS, md > TRANS))
        self.assertLessEqual(cd, TRANS)
        self.assertGreater(md, TRANS, "truncate must FAIL the release-tail transient mask")

    def test_narrow_env_fails_steady(self):
        fs = 96000
        p = m.CompParams(fs=fs, threshold_db=-20.0, ratio=4.0, knee_db=6.0,
                         attack_ms=10.0, release_ms=100.0, detector="peak")
        N = int(0.6 * fs)
        x = np.zeros(N); x[int(0.05 * fs):int(0.3 * fs)] = 0.3 * np.sin(
            2 * np.pi * BURST_F * np.arange(int(0.25 * fs)) / fs)
        rf = m.comp_float64(x, p)
        clean = m.comp_bit_accurate(x, p)
        mut = m.comp_bit_accurate(x, p, narrow_env=True)
        sl = slice(int(0.2 * fs), int(0.3 * fs))
        cd = float(np.max(np.abs(clean.gr_db[sl] - rf.gr_db[sl])))
        md = float(np.max(np.abs(mut.gr_db[sl] - rf.gr_db[sl])))
        MUT.append(("narrow_env", "steady GR dev (dB)", cd, md, STEADY, md > STEADY))
        self.assertLessEqual(cd, STEADY)
        self.assertGreater(md, STEADY, "narrow_env must FAIL the steady GR mask")


def tearDownModule():
    print("\n\n## GATE-A1-compressor — Tier-2 measured summary (paste into reports/GATE-A1-compressor.md)")
    print("\nGate thresholds (from compressor.yaml): GR steady<=%g dB, transient<=%g dB, "
          "atk/rel<=%g%% (+%g sample floor), overshoot<=%g dB, unity bit-exact, sat=%d, "
          "idle<%g LSB, cross-rate<=%g dB, zipper<%g dBc"
          % (STEADY, TRANS, ATK_PCT, TIM_FLOOR, OVER, SAT_MAX, IDLE_LSB, XMASK, ZIP_MAX))
    print("\n| fs | det | GR steady dB | GR trans dB | atk err % | rel err % | overshoot dB | tail dB | cross-rate dB | zipper dBc | unity | bypass | idle | sat |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for (fs, det), d in sorted(WORST.items()):
        def f(k, fmt="%.4f"):
            v = d.get(k)
            return (fmt % v) if isinstance(v, (int, float)) else "—"
        print("| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d |" % (
            fs, det, f("gr_steady"), f("gr_trans"), f("atk_err", "%.3f"), f("rel_err", "%.3f"),
            f("overshoot"), f("tail_dev"), f("cross_rate"), f("zipper", "%.1f"),
            "yes" if d.get("unity") else "NO", "yes" if d.get("bypass") else "NO",
            "yes" if d.get("idle_zero") else "NO", d.get("sat", 0)))
    print("\nApproximated-Math dense sweeps: log2 max err %.6f dB (<=%g), exp2 exhaustive %.6f dB (<=%g), "
          "gain curve %.6f dB (<=%g over [%g,%g] dB)"
          % (APPROX.get("log2", float("nan")), LOG_ERR, APPROX.get("exp2", float("nan")), EXP_ERR,
             APPROX.get("gain_curve", float("nan")), GC_ERR, GC_LO, GC_HI))
    if MUT:
        print("\n### Mutation tests (every mutant must be caught)")
        print("| mutant | metric | clean | mutant | gate | caught |")
        print("|---|---|---|---|---|---|")
        for name, met, cd, md, gate, caught in MUT:
            print("| %s | %s | %.4f | %.4f | %g | %s |" % (
                name, met, cd, md, gate, "YES" if caught else "NO"))
    print("\nNOTE: values above are produced by THIS local run; they are not pre-baked.")


if __name__ == "__main__":
    unittest.main(verbosity=2)
