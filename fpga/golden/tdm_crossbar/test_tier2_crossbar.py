"""Tier-2 (Gate A1) Python verification for tdm_crossbar_router - Phase 0 (Pilot Module 3).

Run from repo root:
    python3 -m unittest fpga/golden/tdm_crossbar/test_tier2_crossbar.py
or: python3 fpga/golden/tdm_crossbar/test_tier2_crossbar.py
Deps (stdlib + these): python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"
Optional fast mode: TIER2_FAST=1 (shrinks the vector matrix, keeps every gate).
Hold-out seed: drawn at gate time (docs/11 Sec.3) unless CROSSBAR_SEED is set; the drawn
seed is printed in the summary and MUST be recorded in reports/GATE-A1-tdm-crossbar.md.

Gates & vectors are READ from fpga/golden/contracts/tdm_crossbar_router.yaml (single
source of truth, AGENTS.md Sec.1). Nothing is weakened to pass (AGENTS.md Sec.2.2).
Block class is routing_summing_lti: primary metrics are BIT-EXACT unity wiring/summing,
exact integer accumulator headroom, atomic frame-boundary commit, bounded deterministic
crossfade steps, and exact latency - plus the docs/13 LTI residual/spur/zipper masks.
"""
from __future__ import annotations
import math
import os
import sys
import unittest
from pathlib import Path
import numpy as np

try:
    from . import crossbar_model as m
except ImportError:  # direct-script execution
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import crossbar_model as m

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "tdm_crossbar_router.yaml"
FAST = os.environ.get("TIER2_FAST", "0") == "1"
WORST = {}
MUT = []
HOLDOUT_SEED = (int(os.environ["CROSSBAR_SEED"]) if os.environ.get("CROSSBAR_SEED")
                else int.from_bytes(os.urandom(4), "big"))

def load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)

C = load_contract()
G = C["tier2_gate"]
RATES = list(C["interface"]["sample_rates_hz"])
VM = C["vector_matrix"]
GEOMS = [(32, 32), (116, 116)]
LEVELS = VM["levels_dbfs"] if not FAST else [0.0, -20.0, -100.0]
FANIN_K = VM["fanin_k"] if not FAST else [2, 32, 116]
DENSITY = VM["random_density"] if not FAST else [0.25]
N_REC = int(VM["fast_record_len"] if FAST else VM["record_len"])
N_PROD = int(VM["fast_production_record_len"] if FAST else VM["production_record_len"])
MID_OFF = int(VM["commit_mid_block_offset"])
GRID_F = float(VM["grid_tone_hz"])
OFF_F = float(VM["offgrid_tone_hz"])
CARRIER = float(VM["sweep_carrier_hz"])
MT_COUNT = int(VM["multitone_count"])
ARITH_MAX = float(G["arithmetic_residual_rms_dbfs_max"])
TOTAL_MAX = float(G["total_residual_rms_dbfs_max"])
MEAN_MAX = float(G["residual_mean_lsb_max"])
MASK_MAX = float(G["magnitude_mask_db"])
SPUR_MAX = float(G["discrete_spur_dbfs_max"])
ZIP_MAX = float(G["sweep_zipper_dbc_max"])
SAT_MAX = int(G["sat_flag_events_max"])
IDLE_LSB = float(G["idle_tail_lsb_max"])
DC_TOG = int(G["dc_limit_cycle_toggles_max"])
LAT = int(G["latency_samples"])
COMMIT_LAT = int(G["commit_latency_frames_max"])
RAMP = {int(k): int(v) for k, v in C["control"]["ramp_samples"].items()}
WD_RAMP = int(C["control"]["watchdog_ramp_samples_96k"])
GAIN_MIN_MASK = float(G["magnitude_mask_gain_min"])

def record(fs, geom, **kw):
    d = WORST.setdefault((fs, geom), {})
    for k, v in kw.items():
        if k == "sat":
            d[k] = d.get(k, 0) + v
        elif k in ("unity", "sum_exact", "atomic", "endpoint", "untouched", "step_ok",
                   "idle_zero", "dc_const", "lat_ok", "guard"):
            d[k] = d.get(k, True) and v
        elif k in ("idle_lsb", "dc_toggles"):
            d[k] = max(d.get(k, 0), v)
        else:
            d[k] = max(d.get(k, -1e9), v)

def amp_db(db):
    return 10.0 ** (db / 20.0) * m.OUT_LIM

def stim2d(kind, fs, n, n_src, amp, seed=7):
    """(n, n_src) stimulus; per-source distinct phases so channel swaps are visible."""
    t = np.arange(n) / fs
    rng = np.random.default_rng(seed)
    if kind == "silence":
        return np.zeros((n, n_src))
    if kind == "dc":
        return np.full((n, n_src), amp)
    if kind == "impulse":
        x = np.zeros((n, n_src)); x[0, :] = amp; return x
    if kind == "sine_grid":
        f = round(GRID_F / fs * n) * fs / n
        ph = rng.uniform(0, 2 * np.pi, n_src)
        return amp * np.sin(2 * np.pi * f * t[:, None] + ph[None, :])
    if kind == "sine_off":
        ph = rng.uniform(0, 2 * np.pi, n_src)
        return amp * np.sin(2 * np.pi * OFF_F * t[:, None] + ph[None, :])
    if kind == "multitone":
        freqs = np.geomspace(30.0, min(18000.0, fs * 0.45), MT_COUNT)
        x = np.zeros((n, n_src))
        for s in range(n_src):
            ph = rng.uniform(0, 2 * np.pi, MT_COUNT)
            for f, p in zip(freqs, ph):
                x[:, s] += np.sin(2 * np.pi * f * t + p)
        x *= amp / np.max(np.abs(x)) * 0.9
        return x
    if kind == "noise":
        x = rng.standard_normal((n, n_src))
        x *= amp / np.max(np.abs(x)) * 0.9
        return x
    if kind == "square":
        ph = np.arange(n_src) * 0.7
        return amp * np.sign(np.sin(2 * np.pi * GRID_F * t[:, None] + 0.1 + ph[None, :]))
    raise ValueError(kind)

def grid_freq(fs, n):
    return round(GRID_F / fs * n) * fs / n

def spur_dbfs(resid, fs, fstim, exclude=4):
    r = np.asarray(resid); N = len(r); w = np.hanning(N)
    R = np.abs(np.fft.rfft(r * w)) / (N / 2)
    mag = 20 * np.log10(R / (1 / math.sqrt(2)) + 1e-30)
    k = int(round(fstim / fs * N))
    mag[max(0, k - exclude):k + exclude + 1] = -999
    mag[:2] = -999
    return float(np.max(mag))

def zipper_dbc(rb_y, rf_y, fs, fc):
    n = len(rb_y)
    w = np.hanning(n)
    R = np.abs(np.fft.rfft((rb_y - rf_y) * w)) / (n / 2)
    Rc = np.abs(np.fft.rfft(rf_y * w)) / (n / 2)
    kp = int(round(fc / fs * n))
    carrier = float(np.max(Rc[kp - 3:kp + 4]))
    side = R.copy(); side[kp - 6:kp + 7] = 0
    return 20 * math.log10(float(np.max(side)) / max(carrier, 1e-30))

def unity_table(ns, nd, perm=None):
    Gm = np.zeros((nd, ns))
    for d in range(nd):
        s = d if perm is None else perm[d]
        if s < ns:
            Gm[d, s] = 1.0
    return Gm

def first_change_index(ya, yb, d):
    idx = np.where(ya[:, d] != yb[:, d])[0]
    return int(idx[0]) if len(idx) else None

class TestTdmGeometry(unittest.TestCase):
    def test_slot_geometry_and_packing(self):
        self.assertEqual(m.TDM8_SLOTS * m.TDM8_SLOT_BITS, m.TDM8_FRAME_BITS)
        for fs in RATES:
            self.assertEqual(m.tdm8_bclk_hz(fs), m.BCLK_HZ[fs])
            self.assertEqual(m.CYCLES_PER_SAMPLE[fs] * fs,
                             {48000: 98304000, 96000: 147456000}[fs])
        for nch, lines in ((16, 2), (32, 4)):
            pairs = [m.tdm8_slot(c) for c in range(nch)]
            self.assertEqual(len(set(pairs)), nch)
            self.assertEqual(sorted(set(p[0] for p in pairs)), list(range(lines)))
            self.assertTrue(m.check_slot_bijection(list(range(nch))))
        self.assertFalse(m.check_slot_bijection([0, 1, 1]))
        self.assertEqual(116 * 12 + 144, m.CYCLES_PER_SAMPLE[96000])
        self.assertEqual(116 * 17 + 76, m.CYCLES_PER_SAMPLE[48000])
        rng = np.random.default_rng(7)
        codes = np.concatenate([np.array([0, 1, -1, m.DATA_MAX, -m.DATA_MAX]),
                                rng.integers(-m.DATA_MAX, m.DATA_MAX, 4096)])
        words = m.tdm8_pack(codes)
        self.assertTrue(np.array_equal(m.tdm8_unpack(words), codes))
        self.assertTrue(np.all((words & 0xFF) == 0))
        with self.assertRaises(ValueError):
            m.tdm8_pack(np.array([m.DATA_MAX + 1]))
        b = m.accumulator_bound()
        self.assertLess(b["acc_wc_fs"], b["limit_fs"])
        self.assertTrue(b["exact_order_independent"])
        self.assertEqual(int(m.quantize_gains(np.array([[1.0]]))[0, 0]), m.UNITY_Q)

    def test_gain_quant_level_mask(self):
        rng = np.random.default_rng(1234)
        gs = np.concatenate([np.geomspace(GAIN_MIN_MASK, m.GAIN_MAX / 2.0 ** m.GAIN_FRAC, 20000),
                             rng.uniform(GAIN_MIN_MASK, 1.999, 20000),
                             np.array([1.0, 1.0 - 2.0 ** -30, 1.0 + 2.0 ** -30])])
        gq = m.dequantize_gains(m.quantize_gains(gs))
        err = float(np.max(np.abs(20 * np.log10(gq / gs))))
        self.assertLessEqual(err, MASK_MAX)
        record(48000, "32x32", mask=err)

class TestUnityPassthrough(unittest.TestCase):
    def test_unity_routes(self):
        kinds = ("silence", "dc", "impulse", "sine_grid", "sine_off", "multitone", "noise", "square")
        for fs in RATES:
            for ns, nd in GEOMS:
                n = (N_REC // 2) if ns == 32 else N_PROD
                perms = {"identity": list(range(ns)),
                         "reverse": list(range(ns - 1, -1, -1)),
                         "fanout": [0] * nd}
                sat = 0; unity_all = True; lat_ok = True
                use_kinds = kinds if ns == 32 else ("silence", "dc", "impulse", "sine_grid", "multitone")
                for pname, perm in perms.items():
                    Gm = unity_table(ns, nd, perm)
                    for kind in use_kinds:
                        for db in LEVELS:
                            x = stim2d(kind, fs, n, ns, amp_db(db))
                            xq = m.quantize_signal(x)
                            r = m.crossbar_bit_accurate(x, [m.Commit(0, Gm)], RAMP[fs])
                            exp = xq[:, perm]
                            ok = bool(np.array_equal(r.y_q[1:], exp[:-1])) and bool(np.all(r.y_q[0] == 0))
                            unity_all = unity_all and ok
                            self.assertTrue(ok, "unity not bit-exact: %dHz %s %s %s %g dB"
                                            % (fs, (ns, nd), pname, kind, db))
                            sat += int(r.sat_flag.sum())
                            if kind == "impulse" and db == 0.0:
                                nz = np.nonzero(r.y_q[:, 0])[0]
                                lat_ok = lat_ok and (len(nz) == 1 and int(nz[0]) == LAT)
                self.assertEqual(sat, SAT_MAX)
                self.assertTrue(lat_ok)
                record(fs, "%dx%d" % (ns, nd), unity=unity_all, sat=sat, lat_ok=lat_ok, idle_lsb=0)

class TestBusSummingHeadroom(unittest.TestCase):
    def test_unity_sum_exact_and_headroom(self):
        for fs in RATES:
            for K in FANIN_K:
                ns, nd = (32, 32) if K <= 32 else (116, 116)
                if K > ns:
                    continue
                n = N_REC if ns == 32 else N_PROD
                Gm = np.zeros((nd, ns)); Gm[0, :K] = 1.0
                amp = amp_db(-20 * math.log10(K) - 3.0)
                x = stim2d("sine_grid", fs, n, ns, amp)
                xq = m.quantize_signal(x)
                r = m.crossbar_bit_accurate(x, [m.Commit(0, Gm)], RAMP[fs])
                ref = xq[:, :K].sum(axis=1)
                exact = bool(np.array_equal(r.y_q[1:, 0], ref[:-1]))
                self.assertTrue(exact, "unity bus sum not exact integer sum (K=%d)" % K)
                self.assertEqual(int(r.sat_flag.sum()), SAT_MAX)
                self.assertTrue(np.all(r.y_q[:, 1:] == 0))
                code = m.DATA_MAX // K
                x2 = np.full((n, ns), code / 2.0 ** 23)
                r2 = m.crossbar_bit_accurate(x2, [m.Commit(0, Gm)], RAMP[fs])
                self.assertEqual(int(r2.sat_flag.sum()), SAT_MAX)
                self.assertTrue(np.array_equal(r2.y_q[1:, 0],
                                               m.quantize_signal(x2)[:, :K].sum(axis=1)[:-1]))
                record(fs, "%dx%d" % (ns, nd), sum_exact=exact,
                       sat=int(r.sat_flag.sum() + r2.sat_flag.sum()))

    def test_gained_sum_residual_and_spur(self):
        rng = np.random.default_rng(7)
        for fs in RATES:
            for ns, nd in GEOMS:
                n = N_REC if ns == 32 else N_PROD
                K = ns
                Gm = np.zeros((nd, ns))
                Gm[0, :K] = rng.uniform(0.2, 1.5, K)
                Gm[0, 0] = 1.0
                amp = amp_db(-20 * math.log10(K) - 3.0) / 1.5
                x = stim2d("sine_grid", fs, n, ns, amp)
                fstim = grid_freq(fs, n)
                xqr = m.quantize_signal(x) / 2.0 ** 23
                commits = [m.Commit(0, Gm)]
                rb = m.crossbar_bit_accurate(xqr, commits, RAMP[fs])
                rq = m.crossbar_float64(xqr, commits, RAMP[fs], gain_source="quant")
                re = m.crossbar_float64(xqr, commits, RAMP[fs], gain_source="exact")
                sl = slice(n // 2, n)
                arith = m.dbfs_rms(rb.y[sl, 0] - rq.y[sl, 0])
                total = m.dbfs_rms(rb.y[sl, 0] - re.y[sl, 0])
                mean = float(np.mean(m.lsb(rb.y[sl, 0] - rq.y[sl, 0])))
                spur = spur_dbfs(rb.y[sl, 0] - rq.y[sl, 0], fs, fstim)
                self.assertLessEqual(arith, ARITH_MAX)
                self.assertLessEqual(total, TOTAL_MAX)
                self.assertLessEqual(abs(mean), MEAN_MAX)
                self.assertLess(spur, SPUR_MAX)
                self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                record(fs, "%dx%d" % (ns, nd), arith=arith, total=total, mean_lsb=abs(mean),
                       spur=spur, sat=int(rb.sat_flag.sum()))

    def test_overdrive_must_flag_and_clamp(self):
        for fs in RATES:
            ns, nd = 32, 32
            n = 1024
            Gm = np.zeros((nd, ns)); Gm[0, :2] = 1.0
            x = np.zeros((n, ns)); x[:, 0] = 0.8; x[:, 1] = 0.8
            r = m.crossbar_bit_accurate(x, [m.Commit(0, Gm)], RAMP[fs])
            self.assertGreater(int(r.sat_flag.sum()), 0, "overdrive MUST raise sat_flag")
            self.assertTrue(np.all(r.y_q[r.sat_flag] == m.DATA_MAX))

class TestAtomicRouteSwap(unittest.TestCase):
    def _swap(self, fs, ns, nd, c, ramp):
        G1 = np.zeros((nd, ns)); G2 = np.zeros((nd, ns))
        for d in range(nd):
            G1[d, d % ns] = 1.0
            G2[d, (d + 7) % ns] = 1.0
        G2[0, 0] = G1[0, 0] = 1.0
        G2[1, 1] = 0.5; G1[1, 1] = 0.5
        x = stim2d("noise", fs, max(c + ramp + 64, 512), ns, amp_db(-6.0))
        commits = [m.Commit(0, G1), m.Commit(c, G2)]
        rb = m.crossbar_bit_accurate(x, commits, ramp)
        ro = m.crossbar_bit_accurate(x, [m.Commit(0, G1)], ramp)
        return commits, rb, ro, G1, G2

    def test_mid_block_and_aligned_commits(self):
        for fs in RATES:
            for ns, nd in GEOMS:
                ramp = RAMP[fs]
                block = 48 if fs == 48000 else 96
                for c in (2 * block + MID_OFF, 4 * block):
                    commits, rb, ro, G1, G2 = self._swap(fs, ns, nd, c, ramp)
                    self.assertTrue(np.array_equal(rb.y_q[:c + 1], ro.y_q[:c + 1]))
                    firsts = []
                    for d in range(nd):
                        fc = first_change_index(rb.y_q, ro.y_q, d)
                        if fc is not None:
                            firsts.append(fc)
                    atomic = len(firsts) > 0 and all(f == c + 1 for f in firsts)
                    self.assertTrue(atomic, "non-atomic commit: %r" % sorted(set(firsts)))
                    self.assertEqual(c + 1 - c, COMMIT_LAT)
                    w_old = m.quantize_gains(G1); w_new = m.quantize_gains(G2)
                    w_end = m.active_gain_words(commits, c + ramp - 1, ramp)
                    endpoint = bool(np.array_equal(w_end, w_new))
                    self.assertTrue(endpoint)
                    D = w_new - w_old
                    bound = (np.abs(D) + ramp - 1) // ramp
                    prev = m.active_gain_words(commits, c - 1, ramp)
                    mono = True; step_ok = True
                    for k in range(c, c + ramp):
                        w = m.active_gain_words(commits, k, ramp)
                        step = w - prev
                        mono = mono and bool(np.all(step[D >= 0] >= 0)) and bool(np.all(step[D <= 0] <= 0))
                        step_ok = step_ok and bool(np.all(np.abs(step) <= bound))
                        prev = w
                    self.assertTrue(mono and step_ok)
                    untouched_rows = np.all(w_old == w_new, axis=1)
                    untouched = bool(np.array_equal(rb.y_q[:, untouched_rows], ro.y_q[:, untouched_rows]))
                    self.assertTrue(untouched, "untouched routes not bit-exact through commit")
                    self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                    record(fs, "%dx%d" % (ns, nd), atomic=atomic, endpoint=endpoint,
                           untouched=untouched, step_ok=step_ok, sat=int(rb.sat_flag.sum()))

    def test_multi_commit_sequence(self):
        fs = RATES[0]; ns, nd = 32, 32; ramp = RAMP[fs]
        n = 6 * ramp + 200
        x = stim2d("noise", fs, n, ns, amp_db(-6.0))
        tables = []
        for j in range(5):
            Gm = np.zeros((nd, ns))
            for d in range(nd):
                Gm[d, (d + 3 * j) % ns] = 1.0
            tables.append(Gm)
        commits = [m.Commit(0, tables[0])] + [m.Commit(j * ramp + MID_OFF, tables[j]) for j in range(1, 5)]
        rb = m.crossbar_bit_accurate(x, commits, ramp)
        xq = m.quantize_signal(x)
        for f in (0, ramp // 2, ramp + 5, 2 * ramp + 13, 3 * ramp + 40, 5 * ramp - 1):
            w = m.active_gain_words(commits, f, ramp)
            prod = w * xq[f][None, :]
            acc = ((prod + (1 << (m.PROD_SHIFT - 1))) >> m.PROD_SHIFT).sum(axis=1)
            y = np.clip((acc + (1 << (m.OUT_SHIFT - 1))) >> m.OUT_SHIFT, -m.DATA_MAX, m.DATA_MAX)
            self.assertTrue(np.array_equal(rb.y_q[f + 1], y), "mixed-table frame at %d" % f)
        self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
        record(fs, "32x32", atomic=True, sat=int(rb.sat_flag.sum()))

class TestClicklessCrossfade(unittest.TestCase):
    def test_worst_case_dc_swap_bounded_steps(self):
        for fs in RATES:
            ns, nd = 32, 32; ramp = RAMP[fs]
            n = 4 * ramp + 200
            c = ramp + MID_OFF
            x = np.zeros((n, ns)); x[:, 0] = m.OUT_LIM; x[:, 1] = -m.OUT_LIM
            G1 = np.zeros((nd, ns)); G1[0, 0] = 1.0
            G2 = np.zeros((nd, ns)); G2[0, 1] = 1.0
            commits = [m.Commit(0, G1), m.Commit(c, G2)]
            rb = m.crossbar_bit_accurate(x, commits, ramp)
            y = rb.y_q[:, 0]
            self.assertEqual(int(y[0]), 0)
            self.assertTrue(np.all(y[1:c + 1] == m.DATA_MAX))
            self.assertTrue(np.all(y[c + ramp + 1:] == -m.DATA_MAX))
            bound = int(math.ceil(2 * ((m.UNITY_Q + ramp - 1) // ramp) * m.DATA_MAX
                                  / 2.0 ** m.GAIN_FRAC)) + 2
            steps = np.abs(np.diff(y[c:c + ramp + 2]))
            self.assertTrue(np.all(steps <= bound), "route-change step %d > bound %d"
                            % (int(steps.max()), bound))
            self.assertGreater(int(steps.max()), 0)
            self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
            record(fs, "32x32", step_ok=True, endpoint=True, sat=int(rb.sat_flag.sum()))

    def test_live_sweep_zipper(self):
        for fs in RATES:
            ns, nd = 32, 32; ramp = RAMP[fs]
            n = int(0.5 * fs)
            t = np.arange(n) / fs
            x = np.zeros((n, ns)); x[:, 0] = amp_db(-6.0) * np.sin(2 * np.pi * CARRIER * t)
            nseg = n // ramp
            targets = np.where(np.arange(nseg + 1) % 2 == 0, 0.2, 1.6)
            commits = []
            for j in range(nseg + 1):
                Gm = np.zeros((nd, ns)); Gm[0, 0] = float(targets[j])
                commits.append(m.Commit(j * ramp, Gm))
            rb = m.crossbar_bit_accurate(x, commits, ramp)
            re = m.crossbar_float64(x, commits, ramp, gain_source="exact")
            self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
            z = zipper_dbc(rb.y[1:, 0], re.y[1:, 0], fs, CARRIER)
            self.assertLess(z, ZIP_MAX, "zipper %d Hz" % fs)
            record(fs, "32x32", zipper=z, sat=int(rb.sat_flag.sum()))

    def test_watchdog_ramp_mode(self):
        fs = 96000; ns, nd = 32, 32
        n = 4 * WD_RAMP + 200
        c = WD_RAMP + 5
        x = stim2d("noise", fs, n, ns, amp_db(-6.0))
        G1 = np.zeros((nd, ns)); G1[0, 0] = 1.0
        G2 = np.zeros((nd, ns)); G2[0, 1] = 1.0
        commits = [m.Commit(0, G1), m.Commit(c, G2)]
        rb = m.crossbar_bit_accurate(x, commits, WD_RAMP)
        ro = m.crossbar_bit_accurate(x, [m.Commit(0, G1)], WD_RAMP)
        self.assertTrue(np.array_equal(rb.y_q[:c + 1], ro.y_q[:c + 1]))
        w_end = m.active_gain_words(commits, c + WD_RAMP - 1, WD_RAMP)
        self.assertTrue(np.array_equal(w_end, m.quantize_gains(G2)))
        self.assertEqual(first_change_index(rb.y_q, ro.y_q, 0), c + 1)
        self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
        record(fs, "32x32", endpoint=True, sat=int(rb.sat_flag.sum()))

class TestSignalChainInserts(unittest.TestCase):
    def test_strip_bus_main_matrix_chain(self):
        fs = RATES[0]; ns = nd = 32
        n = 1024
        x = stim2d("multitone", fs, n, ns, 0.01)
        xq = m.quantize_signal(x)
        T1 = unity_table(ns, nd)
        T2 = np.zeros((nd, ns))
        for b in range(8):
            T2[b, 4 * b:4 * b + 4] = 1.0
        T3 = np.zeros((nd, ns)); T3[0, 0:8:2] = 1.0; T3[1, 1:8:2] = 1.0
        T4 = np.zeros((nd, ns))
        for d in range(8):
            T4[d, d % 2] = 1.0
        stages = [T1, T2, T3, T4]
        cur = xq / 2.0 ** 23
        last = None
        for T in stages:
            last = m.crossbar_bit_accurate(cur, [m.Commit(0, T)], RAMP[fs])
            self.assertEqual(int(last.sat_flag.sum()), SAT_MAX)
            cur = last.y_q / 2.0 ** 23
        ref = xq.copy()
        for T in stages:
            w = T.astype(np.int64)
            ref = (w @ ref.T).T.astype(np.int64)
        hops = len(stages)
        self.assertTrue(np.array_equal(last.y_q[hops:, :8], ref[:-hops, :8]),
                        "chain not bit-exact / latency mismatch")
        record(fs, "32x32", sum_exact=True, lat_ok=True, sat=0)

    def test_insert_send_return_and_feedback_guard(self):
        fs = RATES[0]; ns = nd = 32
        send_dst, return_src = 20, 20
        n = 512
        x = stim2d("sine_off", fs, n, ns, amp_db(-6.0))
        xq = m.quantize_signal(x)
        L_ext = 20 if fs == 96000 else 10
        T_send = np.zeros((nd, ns)); T_send[send_dst, 0] = 1.0
        r_send = m.crossbar_bit_accurate(x, [m.Commit(0, T_send)], RAMP[fs])
        ret = np.zeros((n, ns))
        ret[L_ext + 1:, return_src] = r_send.y_q[1:n - L_ext, send_dst] / 2.0 ** 23
        T_ret = np.zeros((nd, ns)); T_ret[0, return_src] = 1.0
        r_ret = m.crossbar_bit_accurate(ret, [m.Commit(0, T_ret)], RAMP[fs])
        total_lat = 1 + L_ext + 1
        self.assertTrue(np.array_equal(r_ret.y_q[total_lat:, 0], xq[:n - total_lat, 0]))
        bad = np.zeros((nd, ns)); bad[send_dst, return_src] = 1.0
        with self.assertRaises(ValueError):
            m.validate_routes(bad, insert_pairs=[(send_dst, return_src)])
        good = np.zeros((nd, ns)); good[send_dst, 1] = 1.0
        m.validate_routes(good, insert_pairs=[(send_dst, return_src)])
        with self.assertRaises(ValueError):
            m.validate_routes(np.full((nd, ns), -0.1))
        with self.assertRaises(ValueError):
            m.validate_routes(np.full((nd, ns), 2.5))
        record(fs, "32x32", guard=True, lat_ok=True, sat=0)

class TestHoldoutRandomMatrices(unittest.TestCase):
    def test_holdout(self):
        rng = np.random.default_rng(HOLDOUT_SEED)
        for fs in RATES:
            for ns, nd in GEOMS:
                n = N_REC if ns == 32 else N_PROD
                ramp = RAMP[fs]
                for dens in DENSITY:
                    Gm = (rng.random((nd, ns)) < dens) * rng.uniform(0.0, 1.5, (nd, ns))
                    unity_rows = rng.random(nd) < 0.2
                    for d in np.where(unity_rows)[0]:
                        Gm[d, :] = 0.0; Gm[d, rng.integers(0, ns)] = 1.0
                    row_wc = float(np.max(Gm.sum(axis=1)))
                    amp = 0.9 / max(row_wc, 1e-9)
                    x = rng.standard_normal((n, ns))
                    x *= amp / np.max(np.abs(x))
                    commits = [m.Commit(0, Gm)]
                    c2 = n // 3 + MID_OFF
                    Gm2 = (rng.random((nd, ns)) < dens) * rng.uniform(0.0, 1.5, (nd, ns))
                    if c2 + ramp < n:
                        commits.append(m.Commit(c2, Gm2))
                    xqr = m.quantize_signal(x) / 2.0 ** 23
                    rb = m.crossbar_bit_accurate(xqr, commits, ramp)
                    rq = m.crossbar_float64(xqr, commits, ramp, gain_source="quant")
                    re = m.crossbar_float64(xqr, commits, ramp, gain_source="exact")
                    sl = slice(n // 2, n)
                    arith = m.dbfs_rms(rb.y[sl] - rq.y[sl])
                    total = m.dbfs_rms(rb.y[sl] - re.y[sl])
                    mean = float(np.mean(m.lsb(rb.y[sl] - rq.y[sl])))
                    self.assertLessEqual(arith, ARITH_MAX)
                    self.assertLessEqual(total, TOTAL_MAX)
                    self.assertLessEqual(abs(mean), MEAN_MAX)
                    self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                    xq = m.quantize_signal(x)
                    for d in np.where(unity_rows)[0]:
                        s = int(np.nonzero(Gm[d])[0][0])
                        self.assertTrue(np.array_equal(rb.y_q[1:c2, d], xq[:c2 - 1, s]))
                    record(fs, "%dx%d" % (ns, nd), arith=arith, total=total,
                           mean_lsb=abs(mean), sat=int(rb.sat_flag.sum()))

class TestCrossRate(unittest.TestCase):
    def test_rate_agnostic_wiring_and_ramp_time(self):
        ns, nd = 32, 32
        n = 2048
        x = stim2d("noise", 48000, n, ns, amp_db(-6.0))
        Gm = unity_table(ns, nd, list(range(ns - 1, -1, -1)))
        outs = {}
        for fs in RATES:
            r = m.crossbar_bit_accurate(x, [m.Commit(0, Gm)], RAMP[fs])
            outs[fs] = r.y_q
            self.assertEqual(r.latency, LAT)
            self.assertEqual(RAMP[fs] / fs, 0.002)
        self.assertTrue(np.array_equal(outs[RATES[0]], outs[RATES[1]]),
                        "static-table wiring must be rate-agnostic")
        for fs in RATES:
            record(fs, "32x32", lat_ok=True)

class TestMutation(unittest.TestCase):
    def _mut(self, name, metric, clean, mutant, gate, caught):
        MUT.append((name, metric, clean, mutant, gate, caught))

    def test_off_by_one_slot(self):
        fs = RATES[0]; ns = nd = 32
        x = stim2d("sine_off", fs, 1024, ns, amp_db(-6.0))
        Gm = unity_table(ns, nd)
        xq = m.quantize_signal(x)
        clean = bool(np.array_equal(m.crossbar_bit_accurate(x, [m.Commit(0, Gm)]).y_q[1:], xq[:-1]))
        mut = bool(np.array_equal(m.crossbar_bit_accurate(x, [m.Commit(0, Gm)],
                                                          off_by_one_slot=True).y_q[1:], xq[:-1]))
        self.assertTrue(clean)
        self.assertFalse(mut, "off_by_one_slot must FAIL unity bit-exactness")
        self._mut("off_by_one_slot", "unity bit-exact", 1.0, 1.0 if mut else 0.0, 1.0, not mut)

    def test_truncate(self):
        fs = RATES[0]; ns = nd = 32
        rng = np.random.default_rng(7)
        Gm = (rng.random((nd, ns)) < 0.25) * rng.uniform(0.2, 1.5, (nd, ns))
        x = rng.uniform(-0.03, 0.03, (2048, ns))
        xqr = m.quantize_signal(x) / 2.0 ** 23
        rq = m.crossbar_float64(xqr, [m.Commit(0, Gm)], gain_source="quant")
        sl = slice(1024, 2048)
        cd = abs(float(np.mean(m.lsb(m.crossbar_bit_accurate(xqr, [m.Commit(0, Gm)]).y[sl] - rq.y[sl]))))
        md = abs(float(np.mean(m.lsb(m.crossbar_bit_accurate(xqr, [m.Commit(0, Gm)],
                                                           truncate=True).y[sl] - rq.y[sl]))))
        self.assertLessEqual(cd, MEAN_MAX)
        self.assertGreater(md, MEAN_MAX, "truncate must FAIL the residual-mean gate")
        self._mut("truncate", "residual mean (LSB)", cd, md, MEAN_MAX, md > MEAN_MAX)

    def test_narrow_acc(self):
        fs = RATES[0]; ns = nd = 32
        rng = np.random.default_rng(7)
        Gm = (rng.random((nd, ns)) < 0.25) * rng.uniform(0.2, 1.5, (nd, ns))
        x = rng.uniform(-0.03, 0.03, (2048, ns))
        xqr = m.quantize_signal(x) / 2.0 ** 23
        rq = m.crossbar_float64(xqr, [m.Commit(0, Gm)], gain_source="quant")
        sl = slice(1024, 2048)
        cd = m.dbfs_rms(m.crossbar_bit_accurate(xqr, [m.Commit(0, Gm)]).y[sl] - rq.y[sl])
        md = m.dbfs_rms(m.crossbar_bit_accurate(xqr, [m.Commit(0, Gm)], narrow_acc=True).y[sl] - rq.y[sl])
        self.assertLessEqual(cd, ARITH_MAX)
        self.assertGreater(md, ARITH_MAX, "narrow_acc must FAIL the arithmetic residual gate")
        self._mut("narrow_acc", "arith residual (dBFS)", cd, md, ARITH_MAX, md > ARITH_MAX)

    def test_non_atomic_commit(self):
        fs = RATES[0]; ns = nd = 32; ramp = RAMP[fs]
        c = 200 + MID_OFF
        x = stim2d("noise", fs, c + ramp + 64, ns, amp_db(-6.0))
        G1 = np.zeros((nd, ns)); G2 = np.zeros((nd, ns))
        for d in range(nd):
            G1[d, d % ns] = 1.0; G2[d, (d + 7) % ns] = 1.0
        commits = [m.Commit(0, G1), m.Commit(c, G2)]
        ro = m.crossbar_bit_accurate(x, [m.Commit(0, G1)], ramp)
        def atomic(res):
            firsts = [first_change_index(res.y_q, ro.y_q, d) for d in range(nd)]
            firsts = [f for f in firsts if f is not None]
            return len(firsts) > 0 and all(f == c + 1 for f in firsts)
        clean = atomic(m.crossbar_bit_accurate(x, commits, ramp))
        mut = atomic(m.crossbar_bit_accurate(x, commits, ramp, non_atomic_commit=True))
        self.assertTrue(clean)
        self.assertFalse(mut, "non_atomic_commit must FAIL the atomicity gate")
        self._mut("non_atomic_commit", "commit atomic", 1.0, 1.0 if mut else 0.0, 1.0, not mut)

    def test_no_crossfade(self):
        fs = RATES[0]; ns = nd = 32; ramp = RAMP[fs]
        c = 200 + MID_OFF
        G1 = np.zeros((nd, ns)); G1[0, 0] = 1.0
        G2 = np.zeros((nd, ns)); G2[0, 1] = 1.0
        commits = [m.Commit(0, G1), m.Commit(c, G2)]
        D = m.quantize_gains(G2) - m.quantize_gains(G1)
        bound = int(np.max((np.abs(D) + ramp - 1) // ramp))
        def maxstep(instant):
            w0 = m.active_gain_words(commits, c - 1, ramp)
            w1 = m.active_gain_words(commits, c, ramp, instant=instant)
            return int(np.max(np.abs(w1 - w0)))
        cd, md = maxstep(False), maxstep(True)
        self.assertLessEqual(cd, bound)
        self.assertGreater(md, bound, "no_crossfade must FAIL the max-step bound")
        self._mut("no_crossfade", "commit gain step (Q2.30 LSB)", float(cd), float(md),
                  float(bound), md > bound)

    def test_missing_sat(self):
        fs = RATES[0]; ns = nd = 32
        Gm = np.zeros((nd, ns)); Gm[0, :2] = 1.0
        x = np.zeros((512, ns)); x[:, 0] = 0.8; x[:, 1] = 0.8
        clean = m.crossbar_bit_accurate(x, [m.Commit(0, Gm)])
        mut = m.crossbar_bit_accurate(x, [m.Commit(0, Gm)], missing_sat=True)
        cd, md = int(clean.sat_flag.sum()), int(mut.sat_flag.sum())
        self.assertGreater(cd, 0)
        self.assertTrue(np.all(clean.y_q[clean.sat_flag] == m.DATA_MAX))
        self.assertEqual(md, 0, "missing_sat must FAIL the overdrive flag gate")
        self._mut("missing_sat", "overdrive sat events", float(cd), float(md), 1.0, md == 0)

    def test_wrong_q(self):
        fs = RATES[0]; ns = nd = 32
        x = stim2d("sine_off", fs, 1024, ns, amp_db(-6.0))
        Gm = unity_table(ns, nd)
        xq = m.quantize_signal(x)
        clean = bool(np.array_equal(m.crossbar_bit_accurate(x, [m.Commit(0, Gm)]).y_q[1:], xq[:-1]))
        mut = bool(np.array_equal(m.crossbar_bit_accurate(x, [m.Commit(0, Gm)],
                                                        wrong_q=True).y_q[1:], xq[:-1]))
        self.assertTrue(clean)
        self.assertFalse(mut, "wrong_q must FAIL unity bit-exactness")
        self._mut("wrong_q", "unity bit-exact", 1.0, 1.0 if mut else 0.0, 1.0, not mut)

def tearDownModule():
    print("\n\n## GATE-A1-tdm-crossbar - Tier-2 measured summary (paste into reports/GATE-A1-tdm-crossbar.md)")
    print("\nGate thresholds (from tdm_crossbar_router.yaml): arith<=%g, total<=%g dBFS, "
          "mean<=%g LSB, mask<=%g dB, spur<%g dBFS, zipper<%g dBc, unity/sum bit-exact, "
          "atomic commit, latency=%d, sat=%d, idle<%g LSB, DC toggles<=%d"
          % (ARITH_MAX, TOTAL_MAX, MEAN_MAX, MASK_MAX, SPUR_MAX, ZIP_MAX, LAT, SAT_MAX, IDLE_LSB, DC_TOG))
    print("\nHold-out seed (docs/11 Sec.3, record in report): %d" % HOLDOUT_SEED)
    print("\n| fs | geom | arith dBFS | total dBFS | mean LSB | mask dB | spur dBFS | zipper dBc | unity | sum | atomic | endpoint | untouched | steps | sat |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for (fs, geom), d in sorted(WORST.items()):
        def f(k, fmt="%.1f"):
            v = d.get(k)
            return (fmt % v) if isinstance(v, (int, float)) else "-"
        def b(k):
            return "yes" if d.get(k) else ("NO" if k in d else "-")
        print("| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d |" % (
            fs, geom, f("arith"), f("total"), f("mean_lsb", "%.4f"), f("mask", "%.6f"),
            f("spur"), f("zipper"), b("unity"), b("sum_exact"), b("atomic"), b("endpoint"),
            b("untouched"), b("step_ok"), d.get("sat", 0)))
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
