"""Tier-2 (Gate A1) Python verification for pcie_insert_wrapper - Phase 0 (GAP-11).

Run from repo root:
    python3 -m unittest fpga/golden/pcie_insert/test_tier2_pcie_insert.py
or: python3 fpga/golden/pcie_insert/test_tier2_pcie_insert.py
Deps (stdlib + these): python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"
Optional fast mode: TIER2_FAST=1 (shrinks the vector matrix, keeps every gate).
Hold-out seed: drawn at gate time (docs/11 Sec.3) unless PCIE_INSERT_SEED is set; the drawn
seed is printed in the summary and MUST be recorded in reports/GATE-A1-pcie-insert.md.

Gates & vectors are READ from fpga/golden/contracts/pcie_insert_wrapper.yaml (single source
of truth, AGENTS.md Sec.1). Nothing is weakened to pass (AGENTS.md Sec.2.2). Block class is
delay_matched_wire_time_varying_control: primary metrics are BIT-EXACT unity wiring / 20-sample
dry-align / 8-sample DMA framing / exact deadline & watchdog timing, bounded deterministic
crossfade steps, and exact latency - plus the docs/13 residual/spur/zipper masks on the
mixer-active samples (steady state is an exact wire with ZERO added arithmetic).
"""
from __future__ import annotations
import math
import os
import sys
import unittest
from pathlib import Path
import numpy as np

try:
    from . import pcie_insert_model as m
except ImportError:  # direct-script execution
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import pcie_insert_model as m

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "pcie_insert_wrapper.yaml"
PARAMS_PATH = Path(__file__).resolve().parents[3] / "params" / "fpga_and_latency.yaml"
FAST = os.environ.get("TIER2_FAST", "0") == "1"
WORST = {}
MUT = []
HOLDOUT_SEED = (int(os.environ["PCIE_INSERT_SEED"]) if os.environ.get("PCIE_INSERT_SEED")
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
N_CH = int(VM["channels"])
LEVELS = VM["levels_dbfs"] if not FAST else [0.0, -20.0, -100.0]
N_REC = int(VM["fast_record_len"] if FAST else VM["record_len"])
GRID_F = float(VM["grid_tone_hz"])
OFF_F = float(VM["offgrid_tone_hz"])
CARRIER = float(VM["sweep_carrier_hz"])
MT_COUNT = int(VM["multitone_count"])
HOST_GAINS = list(VM["host_gains"])
JITTER = list(VM["host_latency_jitter_samples"])
PAD = int(VM["fade_region_pad"])
ARITH_MAX = float(G["arithmetic_residual_rms_dbfs_max"])
TOTAL_MAX = float(G["total_residual_rms_dbfs_max"])
MEAN_MAX = float(G["residual_mean_lsb_max"])
MEAN_MIN = float(G["residual_mean_lsb_min"])
SPUR_MAX = float(G["discrete_spur_dbfs_max"])
ZIP_MAX = float(G["crossfade_zipper_dbc_max"])
SAT_MAX = int(G["sat_flag_events_max"])
IDLE_LSB = float(G["idle_tail_lsb_max"])
DC_TOG = int(G["dc_limit_cycle_toggles_max"])
LAT = int(G["latency_samples"])
DISC_MAX = int(G["discontinuity_events_max"])
B = m.B; L = m.L; R = m.R; U = m.UNITY_Q
DEADLINE = m.DEADLINE_SAMPLES
STEP_BOUND = m.fade_step_bound_lsb()

def record(fs, **kw):
    d = WORST.setdefault(fs, {})
    for k, v in kw.items():
        if k == "sat":
            d[k] = d.get(k, 0) + v
        elif k in ("unity", "dry_align", "framing", "deadline", "watchdog", "endpoint",
                   "monotonic", "step_ok", "idle_zero", "dc_const", "lat_ok", "cross_rate",
                   "recovery_unity"):
            d[k] = d.get(k, True) and v
        elif k in ("idle_lsb", "dc_toggles", "step_lsb", "disc"):
            d[k] = max(d.get(k, 0), v)
        elif k == "mean_lsb":
            if abs(v) > abs(d.get(k, 0.0)):
                d[k] = v
        else:
            d[k] = max(d.get(k, -1e9), v)

def amp_db(db):
    return 10.0 ** (db / 20.0) * m.OUT_LIM

def stim2d(kind, fs, n, amp, seed=7):
    """(n, N_CH) stimulus; per-channel distinct phases so lane swaps are visible."""
    t = np.arange(n) / fs
    rng = np.random.default_rng(seed)
    if kind == "silence":
        return np.zeros((n, N_CH))
    if kind == "dc":
        return np.full((n, N_CH), amp)
    if kind == "impulse":
        x = np.zeros((n, N_CH)); x[0, :] = amp; return x
    if kind == "sine_grid":
        f = round(GRID_F / fs * n) * fs / n
        ph = rng.uniform(0, 2 * np.pi, N_CH)
        return amp * np.sin(2 * np.pi * f * t[:, None] + ph[None, :])
    if kind == "sine_off":
        ph = rng.uniform(0, 2 * np.pi, N_CH)
        return amp * np.sin(2 * np.pi * OFF_F * t[:, None] + ph[None, :])
    if kind == "multitone":
        freqs = np.geomspace(30.0, min(18000.0, fs * 0.45), MT_COUNT)
        x = np.zeros((n, N_CH))
        for c in range(N_CH):
            ph = rng.uniform(0, 2 * np.pi, MT_COUNT)
            for f, p in zip(freqs, ph):
                x[:, c] += np.sin(2 * np.pi * f * t + p)
        x *= amp / np.max(np.abs(x)) * 0.9
        return x
    if kind == "noise":
        x = rng.standard_normal((n, N_CH))
        x *= amp / np.max(np.abs(x)) * 0.9
        return x
    if kind == "square":
        ph = np.arange(N_CH) * 0.7
        return amp * np.sign(np.sin(2 * np.pi * GRID_F * t[:, None] + 0.1 + ph[None, :]))
    raise ValueError(kind)

def grid_freq(fs, n):
    return round(GRID_F / fs * n) * fs / n

def spur_dbfs(resid, fs, fstim, exclude=4):
    r = np.asarray(resid); N = len(r); w = np.hanning(N)
    Rmag = np.abs(np.fft.rfft(r * w)) / (N / 2)
    mag = 20 * np.log10(Rmag / (1 / math.sqrt(2)) + 1e-30)
    k = int(round(fstim / fs * N))
    mag[max(0, k - exclude):k + exclude + 1] = -999
    mag[:2] = -999
    return float(np.max(mag))

def zipper_dbc(rb_y, rf_y, fs, fc):
    n = len(rb_y); w = np.hanning(n)
    Rr = np.abs(np.fft.rfft((rb_y - rf_y) * w)) / (n / 2)
    Rc = np.abs(np.fft.rfft(rf_y * w)) / (n / 2)
    kp = int(round(fc / fs * n))
    carrier = float(np.max(Rc[kp - 3:kp + 4]))
    side = Rr.copy(); side[kp - 6:kp + 7] = 0
    return 20 * math.log10(float(np.max(side)) / max(carrier, 1e-30))

def mix_ref(w_q, d_q, a_q):
    """Independent integer recompute of the contract mix (NOT model internals)."""
    w_q = np.asarray(w_q, dtype=np.int64); d_q = np.asarray(d_q, dtype=np.int64)
    gw = U - a_q; gd = a_q
    pw = w_q * gw; pd = d_q * gd
    prw = (pw + (1 << (m.PROD_SHIFT - 1))) >> m.PROD_SHIFT
    prd = (pd + (1 << (m.PROD_SHIFT - 1))) >> m.PROD_SHIFT
    acc = prw + prd
    y = (acc + (1 << (m.OUT_SHIFT - 1))) >> m.OUT_SHIFT
    return np.clip(y, -m.DATA_MAX, m.DATA_MAX)

def active_mask(res):
    return (res.a_q > 0) & (res.a_q < U)

def periodic_miss_arrivals(n, period=2, start=1):
    return {b: None for b in range(start, (n + B - 1) // B, period)}

class TestDmaGeometryAndParams(unittest.TestCase):
    def test_word_pack_and_geometry(self):
        self.assertEqual(m.WORD_BITS, 32)
        self.assertEqual(m.AUDIO_BITS, 24)
        self.assertEqual(m.WORD_SHIFT, 8)
        self.assertEqual(B, 8); self.assertEqual(L, 20); self.assertEqual(R, 4)
        self.assertEqual(DEADLINE, L - B)
        self.assertEqual(m.DRY_L, L)
        self.assertLessEqual(R, B)
        for fs in RATES:
            self.assertAlmostEqual(DEADLINE / fs * 1e6, {48000: 250.0, 96000: 125.0}[fs], places=3)
            self.assertAlmostEqual(R / fs * 1e6, {48000: 83.333, 96000: 41.667}[fs], places=2)
            self.assertAlmostEqual(B / fs * 1e6, {48000: 166.667, 96000: 83.333}[fs], places=2)
        rng = np.random.default_rng(7)
        codes = np.concatenate([np.array([0, 1, -1, m.DATA_MAX, -m.DATA_MAX]),
                                rng.integers(-m.DATA_MAX, m.DATA_MAX, 4096)])
        words = m.dma_pack(codes)
        self.assertTrue(np.array_equal(m.dma_unpack(words), codes))
        self.assertTrue(np.all((words & 0xFF) == 0))
        with self.assertRaises(ValueError):
            m.dma_pack(np.array([m.DATA_MAX + 1]))
        b = m.accumulator_bound()
        self.assertLess(b["acc_wc_fs"], b["limit_fs"])
        self.assertTrue(b["exact_order_independent"])
        self.assertFalse(b["output_clamp_reachable_in_range"])
        self.assertEqual(U, 1 << 30)
        self.assertEqual(m.fade_step_bound_lsb(), int(math.ceil(2 * m.DATA_MAX * ((U + R - 1) // R) / U)) + 2)

    def test_contract_matches_params(self):
        if not PARAMS_PATH.exists():
            self.skipTest("params/fpga_and_latency.yaml not on this checkout")
        with open(PARAMS_PATH) as fh:
            params = yaml.safe_load(fh)
        pcie = params.get("fpga", {}).get("pcie_gtp_stream")
        if pcie is None:
            self.skipTest("params pcie_gtp_stream not on this checkout (PR #33); contract is draft source")
        self.assertEqual(int(pcie["channels_in"]), N_CH)
        self.assertEqual(int(pcie["channels_out"]), N_CH)
        self.assertEqual(int(pcie["sample_rate_hz"]), 96000)
        self.assertEqual(int(pcie["dma_block_samples"]), B)
        self.assertEqual(int(pcie["dry_align_delay_samples"]), L)
        self.assertEqual(int(pcie["watchdog_crossfade_samples"]), R)
        self.assertEqual(int(pcie["gtp_bank"]), int(C["pcie_geometry"]["gtp_bank"]))
        self.assertEqual(int(pcie["lanes"]), int(C["pcie_geometry"]["lanes"]))
        self.assertEqual(int(pcie["gen"]), int(C["pcie_geometry"]["gen"]))
        self.assertEqual(int(pcie["channels_in"]) * int(pcie["sample_rate_hz"]) * 4,
                         int(C["pcie_geometry"]["payload_bytes_per_s_per_dir"]))

class TestUnityPassthrough(unittest.TestCase):
    def test_unity_healthy_wire(self):
        kinds = ("silence", "dc", "impulse", "sine_grid", "sine_off", "multitone", "noise", "square")
        for fs in RATES:
            n = N_REC
            unity_all = True; lat_ok = True; sat = 0
            for kind in kinds:
                for db in LEVELS:
                    x = stim2d(kind, fs, n, amp_db(db))
                    xq = m.quantize_signal(x)
                    r = m.pcie_insert_bit_accurate(x, fs=fs)
                    ok = bool(np.array_equal(r.y_q[L:], xq[:-L])) and bool(np.all(r.y_q[:L] == 0))
                    unity_all = unity_all and ok
                    self.assertTrue(ok, "unity not bit-exact: %dHz %s %g dB" % (fs, kind, db))
                    sat += int(r.sat_flag.sum())
                    if kind == "impulse" and db == 0.0:
                        nz = np.nonzero(r.y_q[:, 0])[0]
                        lat_ok = lat_ok and (len(nz) == 1 and int(nz[0]) == LAT)
            self.assertEqual(sat, SAT_MAX)
            self.assertTrue(lat_ok)
            record(fs, unity=unity_all, sat=sat, lat_ok=lat_ok, idle_lsb=0)

class TestDryAlignPhaseMatch(unittest.TestCase):
    def test_dry_steady_and_recovery_unity(self):
        for fs in RATES:
            n = N_REC
            x = stim2d("noise", fs, n, amp_db(-6.0))
            xq = m.quantize_signal(x)
            arr = {b: None for b in range(3, 12)}
            r = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs)
            n0 = m.playout_start(3)
            dry_start = n0 + R
            dry_end = m.playout_start(12)
            dry_ok = bool(np.array_equal(r.y_q[dry_start:dry_end], xq[dry_start - L:dry_end - L]))
            self.assertTrue(dry_ok, "DRY steady != x_q[n-20] (dry-align phase mismatch) %dHz" % fs)
            n1 = m.playout_start(12)
            rec_ok = bool(np.array_equal(r.y_q[n1:n1 + R], xq[n1 - L:n1 - L + R]))
            self.assertTrue(rec_ok, "unity recovery fade not bit-exact %dHz" % fs)
            post_ok = bool(np.array_equal(r.y_q[n1 + R:], xq[n1 + R - L:-L]))
            self.assertTrue(post_ok)
            self.assertEqual(int(r.sat_flag.sum()), SAT_MAX)
            record(fs, dry_align=dry_ok, recovery_unity=rec_ok, unity=post_ok,
                   sat=int(r.sat_flag.sum()))

    def test_dc_through_recovery_constant(self):
        for fs in RATES:
            n = 1024
            x = np.full((n, N_CH), amp_db(-6.0))
            xq = m.quantize_signal(x)
            arr = {b: None for b in range(3, 12)}
            r = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs)
            n1 = m.playout_start(12)
            seg = r.y_q[n1 - 1:]
            toggles = int(np.count_nonzero(np.diff(seg, axis=0)))
            self.assertEqual(toggles, DC_TOG)
            self.assertTrue(np.all(seg == xq[0]))
            record(fs, dc_const=(toggles == DC_TOG), dc_toggles=toggles)

class TestDmaFraming(unittest.TestCase):
    def test_block_boundaries_and_tx_content(self):
        for fs in RATES:
            n = 1024
            x = stim2d("noise", fs, n, amp_db(-6.0))
            xq = m.quantize_signal(x)
            seen = []
            def marker_host(blk, b):
                seen.append((b, blk.copy()))
                val = ((b % 16) + 1) / 64.0
                return np.full((B, N_CH), val) + np.arange(N_CH)[None, :] / 4096.0
            r = m.pcie_insert_bit_accurate(x, host_fn=marker_host, fs=fs)
            nb = (n + B - 1) // B
            self.assertEqual([b for b, _ in seen], list(range(nb)))
            for b, blk in seen:
                v = min(B, n - b * B)
                self.assertTrue(np.array_equal(m.quantize_signal(blk[:v]), xq[b * B:b * B + v]))
            framing = True
            for b in range(nb):
                ps = m.playout_start(b)
                if ps >= n:
                    break
                v = min(B, n - ps)
                expect = m.quantize_signal(marker_host(np.zeros((B, N_CH)), b))[:v]
                framing = framing and bool(np.array_equal(r.y_q[ps:ps + v], expect))
            self.assertTrue(framing, "DMA block playout boundary != 8b+20")
            self.assertEqual(int(r.sat_flag.sum()), SAT_MAX)
            record(fs, framing=framing, sat=int(r.sat_flag.sum()))

class TestDeadlinePacing(unittest.TestCase):
    def test_jitter_absorbed_and_boundary(self):
        for fs in RATES:
            n = N_REC
            x = stim2d("sine_off", fs, n, amp_db(-6.0))
            xq = m.quantize_signal(x)
            rng = np.random.default_rng(7)
            nb = (n + B - 1) // B
            arr = {b: m.completion(b) + int(rng.integers(JITTER[0], JITTER[1] + 1)) for b in range(nb)}
            r = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs)
            jitter_ok = bool(np.array_equal(r.y_q[L:], xq[:-L]))
            self.assertTrue(jitter_ok, "on-time jitter not absorbed %dHz" % fs)
            self.assertEqual(len(r.misses), 0)
            b = 5
            r11 = m.pcie_insert_bit_accurate(x, arrivals={b: m.completion(b) + (DEADLINE - 1)}, fs=fs)
            r12 = m.pcie_insert_bit_accurate(x, arrivals={b: m.completion(b) + DEADLINE}, fs=fs)
            self.assertEqual(len(r11.misses), 0)
            self.assertTrue(np.array_equal(r11.y_q[L:], xq[:-L]))
            self.assertEqual(r12.misses, [(b, m.playout_start(b))])
            rl = m.pcie_insert_bit_accurate(x, arrivals={b: m.playout_start(b) + 3}, fs=fs)
            self.assertIn(b, rl.late_blocks)
            self.assertEqual(rl.misses, [(b, m.playout_start(b))])
            with self.assertRaises(ValueError):
                m.pcie_insert_bit_accurate(x, arrivals={b: m.completion(b) - 1}, fs=fs)
            record(fs, deadline=(jitter_ok and len(r11.misses) == 0 and len(r12.misses) == 1),
                   sat=int(r.sat_flag.sum()))

class TestWatchdogCrossfade(unittest.TestCase):
    def test_miss_fade_recovery_trajectory(self):
        for fs in RATES:
            n = 2048
            x = stim2d("noise", fs, n, amp_db(-6.0))
            xq = m.quantize_signal(x)
            b = 5
            arr = {b: None}
            r = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs)
            n0 = m.playout_start(b)
            self.assertEqual(r.misses, [(b, n0)])
            self.assertEqual(r.recoveries, [(b + 1, m.playout_start(b + 1))])
            self.assertTrue(np.array_equal(r.y_q[L:n0], xq[:n0 - L]))
            hold = xq[n0 - 1 - L]
            mono = True; step_ok = True; prev_a = 0
            for k in range(1, R + 1):
                i = n0 + k - 1
                a = int(r.a_q[i])
                expect = mix_ref(hold, xq[i - L], a)
                self.assertTrue(np.array_equal(r.y_q[i], expect),
                                "TO_DRY fade sample %d != contract mix" % i)
                da = a - prev_a
                mono = mono and (da >= 0)
                step_ok = step_ok and (da <= (U + R - 1) // R)
                prev_a = a
            self.assertEqual(int(r.a_q[n0 + R - 1]), U)
            self.assertTrue(mono and step_ok)
            n1 = m.playout_start(b + 1)
            self.assertTrue(np.array_equal(r.y_q[n0 + R:n1], xq[n0 + R - L:n1 - L]))
            prev_a = U
            for k in range(1, R + 1):
                i = n1 + k - 1
                a = int(r.a_q[i])
                self.assertTrue(np.array_equal(r.y_q[i], xq[i - L]))
                da = prev_a - a
                mono = mono and (da >= 0)
                step_ok = step_ok and (da <= (U + R - 1) // R)
                prev_a = a
            self.assertEqual(int(r.a_q[n1 + R - 1]), 0)
            self.assertTrue(np.array_equal(r.y_q[n1 + R:], xq[n1 + R - L:-L]))
            self.assertEqual(int(r.sat_flag.sum()), SAT_MAX)
            record(fs, watchdog=True, endpoint=True, monotonic=mono, step_ok=step_ok,
                   sat=int(r.sat_flag.sum()))

    def test_consecutive_misses_and_multi_cycle(self):
        for fs in RATES:
            n = 4096
            x = stim2d("sine_grid", fs, n, amp_db(-6.0))
            xq = m.quantize_signal(x)
            arr = {b: None for b in range(4, 20)}
            arr.update({b: None for b in range(30, 34)})
            r = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs)
            s = m.playout_start(4) + R; e = m.playout_start(20)
            self.assertTrue(np.array_equal(r.y_q[s:e], xq[s - L:e - L]))
            self.assertTrue(np.all(r.state[m.playout_start(4) + R:m.playout_start(20)] == m.DRY))
            exp_miss = sorted(arr.keys())
            self.assertEqual([b for b, _ in r.misses], exp_miss)
            self.assertEqual([b for b, _ in r.recoveries], [20, 34])
            self.assertEqual(int(r.sat_flag.sum()), SAT_MAX)
            record(fs, watchdog=True, sat=int(r.sat_flag.sum()))

class TestBoundedStepZipper(unittest.TestCase):
    def test_worst_case_dc_swap_bounded_steps(self):
        for fs in RATES:
            n = 2048
            x = np.zeros((n, N_CH)); x[:, 0] = m.OUT_LIM
            arr = {b: None for b in range(3, 40, 4)}
            r = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: -blk, arrivals=arr, fs=fs)
            y = r.y_q[:, 0].astype(np.int64)
            steps = np.abs(np.diff(y))
            disc = int((steps[L:] > STEP_BOUND).sum())
            self.assertEqual(disc, DISC_MAX, "crossfade step above bound: %d" % disc)
            self.assertGreater(int(steps[L:].max()), 0)
            self.assertLessEqual(int(steps[L:].max()), STEP_BOUND)
            self.assertEqual(int(r.sat_flag.sum()), SAT_MAX)
            record(fs, step_ok=(disc == DISC_MAX), step_lsb=int(steps[L:].max()), disc=disc,
                   sat=int(r.sat_flag.sum()))

    def test_bandlimited_step_bound(self):
        for fs in RATES:
            n = 2048
            x = stim2d("sine_grid", fs, n, amp_db(-6.0))
            xq = m.quantize_signal(x)
            arr = {b: None for b in range(3, 60, 4)}
            r = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: 0.5 * blk, arrivals=arr, fs=fs)
            max_slope = int(np.abs(np.diff(xq, axis=0)).max())
            steps = np.abs(np.diff(r.y_q.astype(np.int64), axis=0))
            self.assertTrue(np.all(steps[L:] <= max_slope + STEP_BOUND))
            record(fs, step_ok=True)

    def test_live_zipper_and_spur(self):
        for fs in RATES:
            n = int(0.5 * fs) if not FAST else 4096
            t = np.arange(n) / fs
            x = np.zeros((n, N_CH))
            x[:, 0] = amp_db(-6.0) * np.sin(2 * np.pi * CARRIER * t)
            arr = periodic_miss_arrivals(n, period=2, start=1)
            host = lambda blk, b: 1.6 * blk
            rb = m.pcie_insert_bit_accurate(x, host_fn=host, arrivals=arr, fs=fs)
            re = m.pcie_insert_float64(x, host_fn=host, arrivals=arr, fs=fs, gain_source="exact")
            self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
            z = zipper_dbc(rb.y[L:, 0], re.y[L:, 0], fs, CARRIER)
            self.assertLess(z, ZIP_MAX, "zipper %d Hz" % fs)
            ng = N_REC
            xg = stim2d("sine_grid", fs, ng, amp_db(-6.0))
            arrg = periodic_miss_arrivals(ng, period=2, start=1)
            rb2 = m.pcie_insert_bit_accurate(xg, host_fn=host, arrivals=arrg, fs=fs)
            rq2 = m.pcie_insert_float64(xg, host_fn=host, arrivals=arrg, fs=fs, gain_source="quant")
            spur = spur_dbfs(rb2.y[L:, 0] - rq2.y[L:, 0], fs, grid_freq(fs, ng))
            self.assertLess(spur, SPUR_MAX)
            record(fs, zipper=z, spur=spur, sat=int(rb.sat_flag.sum()))

class TestSignalMatrixResidual(unittest.TestCase):
    def test_residual_gates_and_idle(self):
        kinds = ("multitone", "noise", "sine_off")
        for fs in RATES:
            n = N_REC
            for kind in kinds:
                for db in (-6.0, -20.0):
                    x = stim2d(kind, fs, n, amp_db(db))
                    arr = periodic_miss_arrivals(n, period=2, start=1)
                    host = lambda blk, b: 1.6 * blk
                    rb = m.pcie_insert_bit_accurate(x, host_fn=host, arrivals=arr, fs=fs)
                    rq = m.pcie_insert_float64(x, host_fn=host, arrivals=arr, fs=fs, gain_source="quant")
                    re = m.pcie_insert_float64(x, host_fn=host, arrivals=arr, fs=fs, gain_source="exact")
                    mask = active_mask(rb)
                    self.assertGreater(int(mask.sum()), 64)
                    arith = m.dbfs_rms((rb.y - rq.y)[mask])
                    total = m.dbfs_rms((rb.y - re.y)[mask])
                    mean = float(np.mean(m.lsb((rb.y - rq.y)[mask])))
                    self.assertLessEqual(arith, ARITH_MAX, "%dHz %s %g" % (fs, kind, db))
                    self.assertLessEqual(total, TOTAL_MAX)
                    self.assertLessEqual(mean, MEAN_MAX)
                    self.assertGreaterEqual(mean, MEAN_MIN)
                    self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
                    record(fs, arith=arith, total=total, mean_lsb=mean, sat=int(rb.sat_flag.sum()))
            xs = stim2d("silence", fs, n, 0.0)
            rs = m.pcie_insert_bit_accurate(xs, host_fn=lambda blk, b: 1.6 * blk,
                                            arrivals=periodic_miss_arrivals(n), fs=fs)
            self.assertTrue(np.all(rs.y_q == 0))
            self.assertEqual(int(rs.sat_flag.sum()), SAT_MAX)
            record(fs, idle_zero=True, idle_lsb=0, sat=int(rs.sat_flag.sum()))

class TestOverdriveSaturation(unittest.TestCase):
    def test_overdrive_flags_and_rated_headroom(self):
        for fs in RATES:
            n = 1024
            x = stim2d("sine_grid", fs, n, amp_db(-6.0))
            r = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: 2.0 * blk, fs=fs)
            self.assertGreater(int(r.sat_flag.sum()), 0, "host overdrive MUST raise sat_flag")
            self.assertGreater(r.rx_sat_events, 0)
            self.assertTrue(np.all(np.abs(r.y_q[r.sat_flag]) == m.DATA_MAX))
            xr = stim2d("sine_grid", fs, n, amp_db(-6.0) / 1.6)
            rr = m.pcie_insert_bit_accurate(xr, host_fn=lambda blk, b: 1.6 * blk, fs=fs)
            self.assertEqual(int(rr.sat_flag.sum()), SAT_MAX)
            record(fs, sat=int(rr.sat_flag.sum()))

class TestHoldout(unittest.TestCase):
    def test_holdout_random_schedule_and_gains(self):
        rng = np.random.default_rng(HOLDOUT_SEED)
        for fs in RATES:
            n = N_REC
            gains = rng.uniform(0.2, 1.5, N_CH)
            unity_ch = rng.random(N_CH) < 0.25
            gains[unity_ch] = 1.0
            x = rng.standard_normal((n, N_CH))
            x *= 0.9 / (float(np.max(gains)) * float(np.max(np.abs(x))))
            nb = (n + B - 1) // B
            arr = {}
            for b in range(nb):
                u = rng.random()
                if u < 0.15:
                    arr[b] = None
                elif u < 0.25:
                    arr[b] = m.playout_start(b) + int(rng.integers(0, 4))
                else:
                    arr[b] = m.completion(b) + int(rng.integers(JITTER[0], JITTER[1] + 1))
            host = lambda blk, b: blk * gains[None, :]
            rb = m.pcie_insert_bit_accurate(x, host_fn=host, arrivals=arr, fs=fs)
            rq = m.pcie_insert_float64(x, host_fn=host, arrivals=arr, fs=fs, gain_source="quant")
            re = m.pcie_insert_float64(x, host_fn=host, arrivals=arr, fs=fs, gain_source="exact")
            mask = active_mask(rb)
            self.assertGreater(int(mask.sum()), 64)
            arith = m.dbfs_rms((rb.y - rq.y)[mask])
            total = m.dbfs_rms((rb.y - re.y)[mask])
            mean = float(np.mean(m.lsb((rb.y - rq.y)[mask])))
            self.assertLessEqual(arith, ARITH_MAX)
            self.assertLessEqual(total, TOTAL_MAX)
            self.assertLessEqual(mean, MEAN_MAX)
            self.assertGreaterEqual(mean, MEAN_MIN)
            self.assertEqual(int(rb.sat_flag.sum()), SAT_MAX)
            xq = m.quantize_signal(x)
            wet = rb.state == m.WET
            idx = np.where(wet)[0]; idx = idx[idx >= L]
            for c in np.where(unity_ch)[0]:
                self.assertTrue(np.array_equal(rb.y_q[idx, c], xq[idx - L, c]))
            exp_miss = sorted(b for b in range(nb)
                              if m.playout_start(b) < n
                              and (arr.get(b) is None or arr[b] >= m.playout_start(b)))
            self.assertEqual([b for b, _ in rb.misses], exp_miss)
            record(fs, arith=arith, total=total, mean_lsb=mean, sat=int(rb.sat_flag.sum()),
                   unity=True, watchdog=True)

class TestCrossRate(unittest.TestCase):
    def test_identical_sample_index_semantics(self):
        n = 2048
        x = stim2d("noise", 96000, n, amp_db(-6.0))
        arr = {b: None for b in range(3, 30, 5)}
        outs = {}
        for fs in RATES:
            r = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: 0.5 * blk, arrivals=arr, fs=fs)
            outs[fs] = r.y_q
            self.assertEqual(r.latency, LAT)
        self.assertTrue(np.array_equal(outs[RATES[0]], outs[RATES[1]]),
                        "identical input+schedule must give identical Q1.23 output at both rates")
        for fs in RATES:
            record(fs, cross_rate=True, lat_ok=True)

class TestMutation(unittest.TestCase):
    def _mut(self, name, metric, clean, mutant, gate, caught):
        MUT.append((name, metric, clean, mutant, gate, caught))

    def test_off_by_one_channel(self):
        fs = RATES[0]
        x = stim2d("sine_off", fs, 1024, amp_db(-6.0))
        xq = m.quantize_signal(x)
        clean = bool(np.array_equal(m.pcie_insert_bit_accurate(x, fs=fs).y_q[L:], xq[:-L]))
        mut = bool(np.array_equal(m.pcie_insert_bit_accurate(x, fs=fs, off_by_one_channel=True).y_q[L:], xq[:-L]))
        self.assertTrue(clean)
        self.assertFalse(mut, "off_by_one_channel must FAIL unity bit-exactness")
        self._mut("off_by_one_channel", "unity bit-exact", 1.0, 1.0 if mut else 0.0, 1.0, not mut)

    def test_truncate(self):
        fs = RATES[0]
        x = stim2d("noise", fs, 4096, amp_db(-20.0))
        arr = periodic_miss_arrivals(4096)
        host = lambda blk, b: 1.6 * blk
        rq = m.pcie_insert_float64(x, host_fn=host, arrivals=arr, fs=fs, gain_source="quant")
        rc = m.pcie_insert_bit_accurate(x, host_fn=host, arrivals=arr, fs=fs)
        rt = m.pcie_insert_bit_accurate(x, host_fn=host, arrivals=arr, fs=fs, truncate=True)
        mask = active_mask(rc)
        cd = float(np.mean(m.lsb((rc.y - rq.y)[mask])))
        md = float(np.mean(m.lsb((rt.y - rq.y)[mask])))
        self.assertGreaterEqual(cd, MEAN_MIN)
        self.assertLessEqual(cd, MEAN_MAX)
        self.assertLess(md, MEAN_MIN, "truncate must FAIL the residual-mean lower gate")
        self._mut("truncate", "residual mean (LSB)", cd, md, MEAN_MIN, md < MEAN_MIN)

    def test_dry_align_off_by_one(self):
        fs = RATES[0]
        x = stim2d("noise", fs, 2048, amp_db(-6.0))
        xq = m.quantize_signal(x)
        arr = {b: None for b in range(3, 12)}
        s = m.playout_start(3) + R; e = m.playout_start(12)
        clean = bool(np.array_equal(m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs).y_q[s:e], xq[s - L:e - L]))
        mut = bool(np.array_equal(m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs, dry_align_off_by_one=True).y_q[s:e], xq[s - L:e - L]))
        self.assertTrue(clean)
        self.assertFalse(mut, "dry_align_off_by_one must FAIL the dry-align phase match")
        self._mut("dry_align_off_by_one", "dry-align bit-exact", 1.0, 1.0 if mut else 0.0, 1.0, not mut)

    def test_no_crossfade(self):
        fs = RATES[0]
        x = np.zeros((1024, N_CH)); x[:, 0] = m.OUT_LIM
        arr = {5: None}
        n0 = m.playout_start(5)
        def maxstep(no_cf):
            r = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: -blk, arrivals=arr,
                                           fs=fs, no_crossfade=no_cf)
            y = r.y_q[:, 0].astype(np.int64)
            return int(np.abs(np.diff(y[n0 - 1:n0 + R + 1])).max())
        cd, md = maxstep(False), maxstep(True)
        self.assertLessEqual(cd, STEP_BOUND)
        self.assertGreater(md, STEP_BOUND, "no_crossfade must FAIL the max-step bound")
        self._mut("no_crossfade", "crossfade step (LSB)", float(cd), float(md), float(STEP_BOUND), md > STEP_BOUND)

    def test_missing_sat(self):
        fs = RATES[0]
        x = stim2d("sine_grid", fs, 1024, amp_db(-6.0))
        clean = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: 2.0 * blk, fs=fs)
        mut = m.pcie_insert_bit_accurate(x, host_fn=lambda blk, b: 2.0 * blk, fs=fs, missing_sat=True)
        cd, md = int(clean.sat_flag.sum()), int(mut.sat_flag.sum())
        self.assertGreater(cd, 0)
        self.assertEqual(md, 0, "missing_sat must FAIL the overdrive flag gate")
        self._mut("missing_sat", "overdrive sat events", float(cd), float(md), 1.0, md == 0)

    def test_wrong_q(self):
        fs = RATES[0]
        x = stim2d("noise", fs, 1024, amp_db(-6.0))
        arr = {5: None}
        n0 = m.playout_start(5)
        def endpoint_ok(wq):
            r = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs, wrong_q=wq)
            i = n0 + R - 1
            return int(r.a_q[i]) == U and bool(np.array_equal(r.y_q[i], m.quantize_signal(x)[i - L]))
        clean = endpoint_ok(False)
        mut = endpoint_ok(True)
        self.assertTrue(clean)
        self.assertFalse(mut, "wrong_q must FAIL the crossfade endpoint exactness")
        self._mut("wrong_q", "crossfade endpoint exact", 1.0, 1.0 if mut else 0.0, 1.0, not mut)

    def test_deadline_off_by_one_block(self):
        fs = RATES[0]
        x = stim2d("noise", fs, 2048, amp_db(-6.0))
        b = 5
        arr = {b: m.playout_start(b) + 3}
        clean = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs)
        mut = m.pcie_insert_bit_accurate(x, arrivals=arr, fs=fs, deadline_off_by_one_block=True)
        cd, md = len(clean.misses), len(mut.misses)
        self.assertEqual(cd, 1)
        self.assertEqual(md, 0, "deadline_off_by_one_block must FAIL watchdog trigger detection")
        self._mut("deadline_off_by_one_block", "watchdog miss events", float(cd), float(md), 1.0, md == 0)

def tearDownModule():
    print("\n\n## GATE-A1-pcie-insert - Tier-2 measured summary (paste into reports/GATE-A1-pcie-insert.md)")
    print("\nGate thresholds (from pcie_insert_wrapper.yaml): arith<=%g, total<=%g dBFS, "
          "mean in [%g, %g] LSB, spur<%g dBFS, zipper<%g dBc, unity/dry-align/framing bit-exact, "
          "deadline/watchdog exact, latency=%d, step<=%d LSB, disc=%d, sat=%d, idle<%g LSB, DC toggles<=%d"
          % (ARITH_MAX, TOTAL_MAX, MEAN_MIN, MEAN_MAX, SPUR_MAX, ZIP_MAX, LAT, STEP_BOUND, DISC_MAX,
             SAT_MAX, IDLE_LSB, DC_TOG))
    print("\nHold-out seed (docs/11 Sec.3, record in report): %d" % HOLDOUT_SEED)
    print("\n| fs | arith dBFS | total dBFS | mean LSB | spur dBFS | zipper dBc | step LSB | unity | dry | frame | deadline | watchdog | endpoint | sat |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for fs, d in sorted(WORST.items()):
        def f(k, fmt="%.1f"):
            v = d.get(k)
            return (fmt % v) if isinstance(v, (int, float)) else "-"
        def b(k):
            return "yes" if d.get(k) else ("NO" if k in d else "-")
        print("| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d |" % (
            fs, f("arith"), f("total"), f("mean_lsb", "%.4f"), f("spur"), f("zipper"),
            f("step_lsb", "%d"), b("unity"), b("dry_align"), b("framing"), b("deadline"),
            b("watchdog"), b("endpoint"), d.get("sat", 0)))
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
