"""Tier-2 (Gate A1) Python verification for pdc_delay_and_ping (Phase 0).

Run from repo root:
    python -m unittest fpga/golden/pdc_delay_ping/test_tier2_pdc_delay_ping.py
Fast mode: TIER2_FAST=1.
Gates and budgets are loaded directly from fpga/golden/contracts/pdc_delay_ping.yaml
with zero silent fallbacks (AGENTS.md Sec. 1, Sec. 2.2, Sec. 4.6).
"""
from __future__ import annotations

import math
import os
import sys
import unittest
from pathlib import Path

import numpy as np

try:
    from . import pdc_delay_ping_model as m
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import pdc_delay_ping_model as m

C = m.CONTRACT
G = C["tier2_gate"]
VM = C["vector_matrix"]
RATES = [int(v) for v in C["interface"]["sample_rates_hz"]]
FAST = os.environ.get("TIER2_FAST", "0") == "1"
N_REC = int(VM["fast_record_len"] if FAST else VM["record_len"])
MAX_D = int(C["interface"]["max_delay_samples"])
XF_SHIFT = int(C["numerics"]["xfade_shift"])
N_XF = 1 << XF_SHIFT
ARITH_MAX = float(G["arithmetic_residual_rms_dbfs_max"])
TOTAL_MAX = float(G["total_residual_rms_dbfs_max"])
MEAN_MAX = float(G["residual_mean_lsb_max"])
MEAN_MIN = float(G["residual_mean_lsb_min"])
SPUR_MAX = float(G["discrete_spur_dbfs_max"])
ZIP_MAX = float(G["crossfade_zipper_dbc_max"])
STEP_BOUND = m.crossfade_step_bound_lsb(XF_SHIFT)
TIMEOUT = int(C["ping_insert"]["timeout_samples"])
IMP_AMP = int(C["ping_insert"]["impulse_amplitude_q23"])


def _amp(db: float) -> float:
    return (10.0 ** (db / 20.0)) * m.OUT_LIM


def _stim(kind: str, fs: int, n: int, n_ch: int, amp: float, seed: int = 7) -> np.ndarray:
    t = np.arange(n, dtype=np.float64) / float(fs)
    rng = np.random.default_rng(seed)
    if kind == "silence":
        return np.zeros((n, n_ch), dtype=np.float64)
    if kind == "dc":
        return np.full((n, n_ch), amp, dtype=np.float64)
    if kind == "impulse":
        x = np.zeros((n, n_ch), dtype=np.float64)
        x[0, :] = amp
        return x
    if kind == "sine_grid":
        f = round(float(VM["grid_tone_hz"]) / fs * n) * fs / n
        ph = rng.uniform(0.0, 2.0 * np.pi, n_ch)
        return amp * np.sin(2.0 * np.pi * f * t[:, None] + ph[None, :])
    if kind == "noise":
        x = rng.standard_normal((n, n_ch))
        return x * (amp / np.max(np.abs(x))) * 0.9
    raise ValueError(kind)


def _spur_dbfs(resid: np.ndarray, fs: int, fstim: float, exclude: int = 4) -> float:
    r = np.asarray(resid, dtype=np.float64)
    n = len(r)
    w = np.hanning(n)
    rmag = np.abs(np.fft.rfft(r * w)) / (n / 2.0)
    mag = 20.0 * np.log10(rmag / (1.0 / math.sqrt(2.0)) + 1e-30)
    k = int(round(fstim / fs * n))
    mag[max(0, k - exclude):k + exclude + 1] = -999.0
    mag[:2] = -999.0
    return float(np.max(mag))


def _zipper_dbc(y_bit: np.ndarray, y_flt: np.ndarray, fs: int, fc: float) -> float:
    n = len(y_bit)
    w = np.hanning(n)
    rr = np.abs(np.fft.rfft((y_bit - y_flt) * w)) / (n / 2.0)
    rc = np.abs(np.fft.rfft(y_flt * w)) / (n / 2.0)
    kp = int(round(fc / fs * n))
    carrier = float(np.max(rc[max(0, kp - 3):kp + 4]))
    side = rr.copy()
    side[max(0, kp - 6):kp + 7] = 0.0
    return 20.0 * math.log10(float(np.max(side)) / max(carrier, 1e-30))


class TestSteadyDelayAndBounds(unittest.TestCase):
    def test_contract_parameters(self):
        self.assertEqual(MAX_D, 1024)
        self.assertEqual(N_XF, 8)
        self.assertAlmostEqual(MAX_D / 48000.0 * 1e3, 21.3333, places=3)
        self.assertAlmostEqual(MAX_D / 96000.0 * 1e3, 10.6667, places=3)
        self.assertAlmostEqual(1.0 / 48000.0 * 1e6, 20.8333, places=3)
        self.assertAlmostEqual(1.0 / 96000.0 * 1e6, 10.4167, places=3)
        # Accumulator headroom proof
        self.assertLess(N_XF * m.SYM_MAX, 1 << 29)

    def test_steady_delay_exact_and_unwritten_zero(self):
        delays = [int(d) for d in VM["test_delays"]]
        n_ch = len(delays)
        n = MAX_D + 256
        x_q = m.quantize_q23(_stim("noise", 48000, n, n_ch, _amp(-6.0), seed=11))
        d_seq = np.tile(np.array(delays, dtype=np.int64), (n, 1))
        # Initialize model directly at each target delay (skipping fade) to verify pure wire
        cfg = m.EngineConfig(n_ch=n_ch, max_delay=MAX_D, xfade_shift=XF_SHIFT)
        mdl = m.PdcDelayPingModel(cfg)
        mdl.cur_delay = list(delays)
        y = np.zeros((n, n_ch), dtype=np.int64)
        sat = np.zeros((n, n_ch), dtype=np.int64)
        for i in range(n):
            out = mdl.step_sample(x_q[i].tolist(), d_manual=delays)
            y[i] = out.audio_out
            sat[i] = out.sat_flag
        self.assertEqual(int(sat.sum()), 0)
        for c, d in enumerate(delays):
            # Unwritten prefix must be exact zero
            if d > 0:
                self.assertTrue(np.all(y[:d, c] == 0), f"ch {c} d={d} unwritten prefix non-zero")
                self.assertTrue(np.array_equal(y[d:, c], x_q[:n - d, c]), f"ch {c} d={d} mismatch")
            else:
                self.assertTrue(np.array_equal(y[:, c], x_q[:, c]), f"ch {c} d=0 mismatch")

    def test_cross_rate_identical_and_silence_dc(self):
        n_ch = 4
        n = 512
        x_q = m.quantize_q23(_stim("noise", 96000, n, n_ch, _amp(-6.0), seed=19))
        d_seq = np.zeros((n, n_ch), dtype=np.int64)
        d_seq[128:, :] = np.array([1, 7, 32, 64])
        cfg = m.EngineConfig(n_ch=n_ch, max_delay=MAX_D, xfade_shift=XF_SHIFT)
        y_a, sat_a, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg)
        y_b, sat_b, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg)
        self.assertTrue(np.array_equal(y_a, y_b))
        self.assertEqual(int(sat_a.sum()) + int(sat_b.sum()), 0)
        # Silence -> exact zero
        xs = np.zeros((256, n_ch), dtype=np.int64)
        ys, sats, _ = m.run_sequence(xs, d_manual_seq=d_seq[:256], cfg=cfg)
        self.assertTrue(np.all(ys == 0))
        self.assertEqual(int(sats.sum()), 0)
        # DC -> constant bit-exact through crossfade
        for amp in (m.SYM_MAX // 2, -m.SYM_MAX // 2):
            xdc = np.full((256, n_ch), amp, dtype=np.int64)
            ydc, _, _ = m.run_sequence(xdc, d_manual_seq=d_seq[:256], cfg=cfg)
            self.assertTrue(np.all(ydc[64:] == amp))


class TestCrossfadeNumericsTier2(unittest.TestCase):
    def test_derived_error_budget_both_rates(self):
        for fs in RATES:
            n_ch = 2
            n = N_REC
            x_q = m.quantize_q23(_stim("noise", fs, n, n_ch, _amp(-6.0), seed=101 + fs))
            # Toggle delay every N_XF samples so nearly every sample after warmup is mixer-active
            d_seq = np.zeros((n, n_ch), dtype=np.int64)
            for i in range(n):
                if i >= 64:
                    phase = ((i - 64) // N_XF) % 2
                    d_seq[i, 0] = 32 if phase == 0 else 47
                    d_seq[i, 1] = 8 if phase == 0 else 23
            cfg = m.EngineConfig(n_ch=n_ch, max_delay=MAX_D, xfade_shift=XF_SHIFT)
            yb_q, sat_b, mpos = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=False)
            yf, sat_f, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=True)
            self.assertEqual(int(sat_b.sum()), 0)
            self.assertEqual(int(sat_f.sum()), 0)
            yb = yb_q.astype(np.float64) / (2.0 ** m.DATA_FRAC)
            active = (mpos > 0) & (mpos < N_XF)
            self.assertGreater(int(active.sum()), 100)
            resid = (yb - yf)[active]
            rms_db = m.dbfs_rms(resid)
            mean_lsb = float(np.mean(m.to_lsb(resid)))
            self.assertLessEqual(rms_db, ARITH_MAX, f"fs={fs} arith rms {rms_db:.2f} > {ARITH_MAX}")
            self.assertLessEqual(rms_db, TOTAL_MAX, f"fs={fs} total rms {rms_db:.2f} > {TOTAL_MAX}")
            self.assertGreaterEqual(mean_lsb, MEAN_MIN, f"fs={fs} mean {mean_lsb:.4f} < {MEAN_MIN}")
            self.assertLessEqual(mean_lsb, MEAN_MAX, f"fs={fs} mean {mean_lsb:.4f} > {MEAN_MAX}")

    def test_spur_zipper_and_step_bound(self):
        for fs in RATES:
            n = N_REC
            f_grid = round(float(VM["grid_tone_hz"]) / fs * n) * fs / n
            x_q = m.quantize_q23(_stim("sine_grid", fs, n, 1, _amp(-6.0), seed=33))
            d_seq = np.zeros((n, 1), dtype=np.int64)
            for i in range(n):
                if i >= 64:
                    d_seq[i, 0] = 20 if (((i - 64) // (2 * N_XF)) % 2 == 0) else 37
            cfg = m.EngineConfig(n_ch=1, max_delay=MAX_D, xfade_shift=XF_SHIFT)
            yb_q, sat, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=False)
            yf, _, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=True)
            self.assertEqual(int(sat.sum()), 0)
            yb = yb_q.astype(np.float64) / (2.0 ** m.DATA_FRAC)
            resid_full = yb[64:, 0] - yf[64:, 0]
            spur = _spur_dbfs(resid_full, fs, f_grid)
            zip_dbc = _zipper_dbc(yb[64:, 0], yf[64:, 0], fs, f_grid)
            self.assertLess(spur, SPUR_MAX, f"fs={fs} spur {spur:.2f} >= {SPUR_MAX}")
            self.assertLess(zip_dbc, ZIP_MAX, f"fs={fs} zipper {zip_dbc:.2f} >= {ZIP_MAX}")
            # Anti-phase DC worst-case step bound (evaluated across the active fade 40..47,
            # where tap_a = -SYM_MAX and tap_b = +SYM_MAX are both constant: zero input edge!)
            xdc = np.zeros((64, 1), dtype=np.int64)
            xdc[:32, 0] = m.SYM_MAX
            xdc[32:, 0] = m.SYM_MIN
            d2 = np.zeros((64, 1), dtype=np.int64)
            d2[40:, 0] = 16
            y2, _, _ = m.run_sequence(xdc, d_manual_seq=d2, cfg=cfg)
            steps = np.abs(np.diff(y2[39:40 + N_XF, 0]))
            self.assertLessEqual(int(steps.max()), STEP_BOUND)

    def test_mid_fade_update_deferred_and_clamp_corner(self):
        cfg = m.EngineConfig(n_ch=1, max_delay=64, xfade_shift=XF_SHIFT)
        mdl = m.PdcDelayPingModel(cfg)
        seq = []
        for i in range(64):
            d_t = 0 if i < 16 else (10 if i < 20 else 25)
            out = mdl.step_sample([m.RAW_MIN], d_manual=[d_t])
            self.assertEqual(out.in_sat_flag[0], 1)
            self.assertGreaterEqual(out.audio_out[0], m.SYM_MIN)
            self.assertLessEqual(out.audio_out[0], m.SYM_MAX)
            self.assertNotEqual(out.audio_out[0], m.RAW_MIN)
            if i < 24 or i >= 25 + N_XF:
                self.assertEqual(out.audio_out[0], m.SYM_MIN)
            seq.append((out.active_delay[0], out.xfade_active[0], out.mix_pos[0]))
        # Fade started at i=16 targeting 10 -> finishes at i=16+N_XF-1=23 (active_delay becomes 10)
        self.assertEqual(seq[16][0], 0)
        self.assertEqual(seq[22][0], 0)
        self.assertEqual(seq[23][0], 10)
        # Immediately starts second fade to 25 at i=24
        self.assertEqual(seq[24][1], 1)
        self.assertEqual(seq[24][2], 1)
        self.assertEqual(seq[24 + N_XF - 1][0], 25)


class TestPdcAndPingInsert(unittest.TestCase):
    def test_pdc_formula_opt_in_and_cap(self):
        l_int = [10, 10, 10, 10]
        l_ins = [0, 30, 500, 100]
        ch_en = [True, True, True, False]
        d_man = [2, 0, 5, 7]
        # Bus PDC enabled, cap = 240 (5 ms @ 48k)
        lmax, td, cl = m.compute_pdc(l_int, l_ins, True, ch_en, 240, d_man, max_delay=1024)
        self.assertEqual(lmax, 510)
        self.assertEqual(td, [242, 240, 5, 7])
        self.assertEqual(cl, [True, True, False, False])
        # Bus PDC disabled (IEM/monitor bypass)
        _, td_off, cl_off = m.compute_pdc(l_int, l_ins, False, ch_en, 240, d_man, max_delay=1024)
        self.assertEqual(td_off, d_man)
        self.assertEqual(cl_off, [False, False, False, False])
        # MAX_DELAY saturation
        _, td_sat, cl_sat = m.compute_pdc([0, 0], [0, 1024], True, [True, True], 1024, [100, 0], max_delay=1024)
        self.assertEqual(td_sat, [1024, 0])
        self.assertEqual(cl_sat, [True, False])

    def test_ping_impulse_mute_latch_polarity_timeout_abort(self):
        cfg = m.EngineConfig(n_ch=2, max_delay=64, xfade_shift=XF_SHIFT, ping_timeout_samples=20)
        mdl = m.PdcDelayPingModel(cfg)
        for ext_delay in (0, 1, 7, 20):
            for sign in (1, -1):
                mdl.reset()
                line = [0] * (ext_delay + 1)
                latched = None
                sent_impulses = 0
                for step in range(ext_delay + 6):
                    p_start = [1, 0] if step == 2 else [0, 0]
                    ret_sample = line[0]
                    out = mdl.step_sample(
                        [123456, 654321],
                        ping_start=p_start,
                        ping_thresh=65536,
                        insert_return_in=[ret_sample, 0],
                    )
                    if out.insert_send_out[0] == IMP_AMP:
                        sent_impulses += 1
                    # Verify downstream mute when active
                    if step >= 3 and latched is None:
                        self.assertEqual(out.audio_out[0], 0, f"d={ext_delay} step={step} unmuted")
                    if out.ping_done[0]:
                        latched = out.ping_latency[0]
                    # Shift external loopback delay line
                    next_in = sign * out.insert_send_out[0] if step >= 3 else 0
                    line.append(next_in)
                    line.pop(0)
                self.assertEqual(sent_impulses, 1)
                self.assertEqual(latched, ext_delay)
                self.assertEqual(mdl.ping_valid[0], 1)
                self.assertEqual(mdl.ping_timeout[0], 0)
        # Timeout preserves prior valid latency (20) and clears mute
        mdl.step_sample([1000, 0], ping_start=[1, 0], ping_thresh=65536, insert_return_in=[0, 0])
        for _ in range(25):
            out = mdl.step_sample([1000, 0], ping_thresh=65536, insert_return_in=[0, 0])
        self.assertEqual(out.ping_timeout[0], 1)
        self.assertEqual(out.ping_valid[0], 1)
        self.assertEqual(out.ping_latency[0], 20)
        self.assertEqual(out.ping_mute[0], 0)
        # Abort mid-ping clears mute and preserves prior valid latency (20)
        mdl.step_sample([1000, 0], ping_start=[1, 0], ping_thresh=65536, insert_return_in=[0, 0])
        out = mdl.step_sample([1000, 0], ping_abort=[1, 0], ping_thresh=65536, insert_return_in=[0, 0])
        self.assertEqual(out.ping_mute[0], 0)
        self.assertEqual(out.ping_valid[0], 1)
        self.assertEqual(out.ping_latency[0], 20)


class TestMutations(unittest.TestCase):
    def test_delay_off_by_one(self):
        cfg = m.EngineConfig(n_ch=1, max_delay=64, xfade_shift=XF_SHIFT)
        x_q = m.quantize_q23(_stim("noise", 48000, 128, 1, _amp(-6.0), seed=5))
        clean = m.PdcDelayPingModel(cfg)
        mut = m.PdcDelayPingModel(cfg, delay_off_by_one=True)
        clean.cur_delay = [10]
        mut.cur_delay = [10]
        yc = [clean.step_sample(x_q[i].tolist(), d_manual=[10]).audio_out[0] for i in range(128)]
        ym = [mut.step_sample(x_q[i].tolist(), d_manual=[10]).audio_out[0] for i in range(128)]
        self.assertEqual(yc[10:], x_q[:-10, 0].tolist())
        self.assertNotEqual(ym[10:], x_q[:-10, 0].tolist())

    def test_truncate(self):
        cfg = m.EngineConfig(n_ch=1, max_delay=64, xfade_shift=XF_SHIFT)
        x_q = m.quantize_q23(_stim("noise", 48000, 2048, 1, _amp(-20.0), seed=9))
        d_seq = np.array([[16 if ((i // N_XF) % 2 == 0) else 29] for i in range(2048)], dtype=np.int64)
        yf, _, mpos = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=True)
        yc, _, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=False)
        yt, _, _ = m.run_sequence(x_q, d_manual_seq=d_seq, cfg=cfg, use_float=False, truncate=True)
        mask = (mpos > 0) & (mpos < N_XF)
        c_mean = float(np.mean(m.to_lsb((yc / (2.0 ** m.DATA_FRAC) - yf)[mask])))
        t_mean = float(np.mean(m.to_lsb((yt / (2.0 ** m.DATA_FRAC) - yf)[mask])))
        self.assertGreaterEqual(c_mean, MEAN_MIN)
        self.assertLessEqual(c_mean, MEAN_MAX)
        self.assertLess(t_mean, MEAN_MIN)

    def test_no_crossfade(self):
        cfg = m.EngineConfig(n_ch=1, max_delay=64, xfade_shift=XF_SHIFT)
        mc = m.PdcDelayPingModel(cfg)
        mm = m.PdcDelayPingModel(cfg, no_crossfade=True)
        oc = mc.step_sample([100], d_manual=[8])
        om = mm.step_sample([100], d_manual=[8])
        self.assertEqual(oc.xfade_active[0], 1)
        self.assertEqual(om.xfade_active[0], 0)

    def test_pdc_mutants(self):
        _, tc, _ = m.compute_pdc([0, 0], [0, 500], True, [True, True], 100, [0, 0])
        _, tm1, _ = m.compute_pdc([0, 0], [0, 500], True, [True, True], 100, [0, 0], pdc_ignore_cap=True)
        self.assertEqual(tc[0], 100)
        self.assertEqual(tm1[0], 500)
        _, tb, _ = m.compute_pdc([0, 0], [0, 500], False, [True, True], 100, [0, 0])
        _, tm2, _ = m.compute_pdc([0, 0], [0, 500], False, [True, True], 100, [0, 0], pdc_ignore_bus_en=True)
        self.assertEqual(tb[0], 0)
        self.assertEqual(tm2[0], 100)

    def test_ping_and_clamp_mutants(self):
        cfg = m.EngineConfig(n_ch=1, max_delay=32, xfade_shift=XF_SHIFT, ping_timeout_samples=10)
        mc = m.PdcDelayPingModel(cfg)
        mm = m.PdcDelayPingModel(cfg, ping_no_mute=True)
        mc.step_sample([5000], ping_start=[1])
        mm.step_sample([5000], ping_start=[1])
        self.assertEqual(mc.step_sample([5000]).audio_out[0], 0)
        self.assertNotEqual(mm.step_sample([5000]).audio_out[0], 0)

        mc2 = m.PdcDelayPingModel(cfg)
        mm2 = m.PdcDelayPingModel(cfg, ping_latency_off_by_one=True)
        for mdl in (mc2, mm2):
            mdl.step_sample([0], ping_start=[1])
            mdl.step_sample([0])
        oc = mc2.step_sample([0], ping_thresh=1000, insert_return_in=[IMP_AMP])
        om = mm2.step_sample([0], ping_thresh=1000, insert_return_in=[IMP_AMP])
        self.assertEqual(oc.ping_latency[0], 0)
        self.assertEqual(om.ping_latency[0], 1)

        mc3 = m.PdcDelayPingModel(cfg)
        mm3 = m.PdcDelayPingModel(cfg, missing_clamp=True)
        self.assertEqual(mc3.step_sample([m.RAW_MIN]).audio_out[0], m.SYM_MIN)
        self.assertEqual(mm3.step_sample([m.RAW_MIN]).audio_out[0], m.RAW_MIN)


if __name__ == "__main__":
    unittest.main(verbosity=2)
