#!/usr/bin/env python3
"""Unit tests for tools/sim_drum_hit_detector.py (GAP-15 item 4 / ECO-003 S2.2).

Stdlib + numpy only, deterministic, no repo-tree side effects. Run from the
worktree root:
    python -m unittest tools/test_sim_drum_hit_detector.py -v
"""

import contextlib
import io
import math
import subprocess
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import sim_drum_hit_detector as dhd

# ASSUMPTION: float64 comparison tolerances for log-domain vs sequential math.
# ATOL covers the vectorized 1e-12 log floor, which exp(log(1e-12)) rounds up
# to ~1.000000000000001e-12 where the sequential reference is exactly 0.
RTOL = 1e-9
ATOL = 2e-12


def _seq_peak_envelope(rect, fs, release_ms):
    """Direct sequential leaky-max reference: e[n] = max(rect[n], e[n-1]*decay)."""
    decay = math.exp(-1.0 / (release_ms * 1e-3 * fs))
    out = np.empty(len(rect), dtype=np.float64)
    e = 0.0
    for i, v in enumerate(rect):
        e = max(float(v), e * decay)
        out[i] = e
    return out


def _rms(x):
    return float(np.sqrt(np.mean(np.asarray(x) ** 2)))


class SignalHelperTests(unittest.TestCase):
    def test_bp_noise_peak_length_and_band(self):
        rng = np.random.default_rng(7)
        n, fs, lo, hi = 4096, 48000, 300.0, 3000.0
        y = dhd._bp_noise(rng, n, fs, lo, hi)
        self.assertEqual(len(y), n)
        self.assertLessEqual(float(np.max(np.abs(y))), 1.0)
        self.assertAlmostEqual(float(np.max(np.abs(y))), 1.0, places=12)
        spec = np.fft.rfft(y)
        freqs = np.fft.rfftfreq(n, d=1.0 / fs)
        power = np.abs(spec) ** 2
        in_band = power[(freqs >= lo) & (freqs <= hi)].sum()
        out_band = power[(freqs < lo) | (freqs > hi)].sum()
        self.assertGreater(in_band, 0.0)
        # ASSUMPTION: out-of-band energy ratio bound (FFT roundoff only).
        self.assertLess(out_band / in_band, 1e-18)

    def test_attack_decay_formula(self):
        n, fs, attack_s, tau_s = 1000, 48000, 2e-4, 0.01
        env = dhd._attack_decay(n, fs, attack_s, tau_s)
        t = np.arange(n, dtype=np.float64) / fs
        expected = np.exp(-t / tau_s) * np.clip(t / attack_s, 0.0, 1.0)
        np.testing.assert_allclose(env, expected, rtol=1e-12, atol=0.0)
        self.assertEqual(env[0], 0.0)

    def test_attack_decay_zero_attack(self):
        env = dhd._attack_decay(500, 48000, 0.0, 0.02)
        self.assertEqual(env[0], 1.0)
        self.assertTrue(np.all(np.diff(env) < 0.0))

    def test_kick_snare_lengths_and_peaks(self):
        for fs in dhd.FS_LIST:
            rng = np.random.default_rng(dhd._seed_for(fs, -28.0))
            kick = dhd._kick(rng, fs)
            snare = dhd._snare(rng, fs)
            self.assertEqual(len(kick), int(round(0.30 * fs)))
            self.assertEqual(len(snare), int(round(0.25 * fs)))
            for x in (kick, snare):
                self.assertLessEqual(float(np.max(np.abs(x))), 1.0)
                self.assertAlmostEqual(float(np.max(np.abs(x))), 1.0, places=12)

    def test_seed_for_formula(self):
        self.assertEqual(dhd._seed_for(48000, None), dhd.SEED_BASE + 48000)
        self.assertEqual(dhd._seed_for(96000, -28.0), dhd.SEED_BASE + 96000 + 28000)
        self.assertEqual(dhd._seed_for(48000, -14.0), dhd.SEED_BASE + 48000 + 14000)

    def test_build_signals_deterministic_and_seed_sensitive(self):
        fs, db, seed = 48000, -28.0, 12345
        a = dhd.build_signals(fs, db, seed)
        b = dhd.build_signals(fs, db, seed)
        for i in (0, 1, 2):
            self.assertTrue(np.array_equal(a[i], b[i]))
        self.assertEqual(a[3], b[3])
        self.assertEqual(a[4], b[4])
        c = dhd.build_signals(fs, db, seed + 1)
        self.assertFalse(np.array_equal(a[0], c[0]))

    def test_build_signals_lengths_onsets_and_ref_peaks(self):
        for fs in dhd.FS_LIST:
            mix, clean, bleed, onsets, ref_peaks = dhd.build_signals(
                fs, -28.0, dhd._seed_for(fs, -28.0))
            n = int(round(dhd.DURATION_S * fs))
            for x in (mix, clean, bleed):
                self.assertEqual(len(x), n)
            self.assertEqual(onsets, [int(round(t * fs)) for _, t, _ in dhd.HITS])
            w = int(round(dhd.REF_PEAK_WIN_MS * 1e-3 * fs))
            expected = [float(np.max(np.abs(clean[o:o + w]))) for o in onsets]
            self.assertEqual(ref_peaks, expected)
            self.assertTrue(np.array_equal(mix, clean + bleed))

    def test_zero_bleed_when_none(self):
        for fs in dhd.FS_LIST:
            mix, clean, bleed, _, _ = dhd.build_signals(fs, None, dhd._seed_for(fs, None))
            self.assertTrue(np.all(bleed == 0.0))
            self.assertTrue(np.array_equal(mix, clean))

    def test_bleed_rms_monotonic_in_level(self):
        fs = 48000
        levels = (-40.0, -28.0, -20.0, -14.0)
        rms = [_rms(dhd.build_signals(fs, db, dhd._seed_for(fs, db))[2])
               for db in levels]
        for lo, hi in zip(rms, rms[1:]):
            self.assertLess(lo, hi)


class EnvelopeTests(unittest.TestCase):
    def test_matches_sequential_reference(self):
        rng = np.random.default_rng(3)
        rect = rng.uniform(0.0, 1.0, 2000)
        rect[::7] = 0.0
        for fs in dhd.FS_LIST:
            got = dhd._peak_envelope(rect, fs, dhd.ENV_RELEASE_MS)
            ref = _seq_peak_envelope(rect, fs, dhd.ENV_RELEASE_MS)
            np.testing.assert_allclose(got, ref, rtol=RTOL, atol=ATOL)

    def test_zero_input_floor(self):
        env = dhd._peak_envelope(np.zeros(512), 48000, dhd.ENV_RELEASE_MS)
        np.testing.assert_allclose(env, 1e-12, rtol=RTOL, atol=0.0)

    def test_impulse_response_and_decay_rate(self):
        fs, release_ms, n, p, amp = 48000, 60.0, 1000, 100, 0.8
        rect = np.zeros(n)
        rect[p] = amp
        env = dhd._peak_envelope(rect, fs, release_ms)
        decay = math.exp(-1.0 / (release_ms * 1e-3 * fs))
        self.assertAlmostEqual(env[p], amp, delta=amp * RTOL)
        self.assertAlmostEqual(env[p + 1] / env[p], decay, delta=RTOL)
        k = np.arange(p, n, dtype=np.float64)
        expected = amp * np.exp(-(k - p) / (release_ms * 1e-3 * fs))
        np.testing.assert_allclose(env[p:], expected, rtol=RTOL, atol=ATOL)
        np.testing.assert_allclose(env[:p], 1e-12, rtol=RTOL, atol=0.0)


class OnsetCrossingTests(unittest.TestCase):
    def test_step_single_crossing(self):
        fs = 48000
        x = np.zeros(4800)
        x[500:] = 0.5
        self.assertEqual(dhd._onset_crossings(x, fs).tolist(), [500])

    def test_pulse_train_one_crossing_per_burst(self):
        fs = 48000
        x = np.zeros(28800)
        starts = (480, 12000, 24000)
        burst = int(round(0.005 * fs))
        for s in starts:
            x[s:s + burst] = 0.9
        self.assertEqual(dhd._onset_crossings(x, fs).tolist(), list(starts))

    def test_no_crossing_below_gate(self):
        fs = 48000
        for level in (0.5 * dhd.ENV_GATE, 0.9 * dhd.ENV_GATE):
            x = np.full(4800, level)
            self.assertEqual(dhd._onset_crossings(x, fs).size, 0)


class DetectorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = {}
        for fs in dhd.FS_LIST:
            mix, _, _, onsets, ref_peaks = dhd.build_signals(
                fs, -28.0, dhd._seed_for(fs, -28.0))
            cls.cases[fs] = (mix, onsets, ref_peaks,
                             set(int(c) for c in dhd._onset_crossings(mix, fs)))

    def test_tuple_contract_and_causality(self):
        for fs, (mix, onsets, ref_peaks, crossings) in self.cases.items():
            rect = np.abs(mix)
            n = len(mix)
            for name, fn in dhd.DETECTORS:
                dets = fn(mix, fs)
                self.assertTrue(dets, f"{name} @ {fs} produced no detections")
                for dec, evt, amp in dets:
                    self.assertIsInstance(dec, int)
                    self.assertIsInstance(evt, int)
                    self.assertIsInstance(amp, float)
                    self.assertGreaterEqual(dec, evt)
                    self.assertGreaterEqual(evt, 0)
                    self.assertLessEqual(dec, n - 1)
                    self.assertGreaterEqual(amp, 0.0)
                    if name == "slope":
                        self.assertEqual(dec, evt)
                        self.assertEqual(amp, float(rect[dec]))
                    else:
                        lookahead_ms = 0.5 if name == "scan_0.5ms" else 1.2
                        L = max(1, int(round(lookahead_ms * 1e-3 * fs)))
                        c = dec - L
                        self.assertIn(c, crossings)
                        seg = rect[c:dec + 1]
                        self.assertEqual(amp, float(np.max(seg)))
                        self.assertEqual(evt, c + int(np.argmax(seg)))
                        self.assertGreaterEqual(evt, c)
                ev = dhd.evaluate(dets, onsets, ref_peaks, fs)
                self.assertTrue(all(l >= 0 for l in ev["lats"]),
                                f"{name} @ {fs} negative causal latency")

    def test_refractory_holdoff(self):
        # Impulses at 0 / 8 / 25 ms: amplitude just above ENV_GATE so the
        # envelope re-crosses after ~4.8 ms of release decay; the 8 ms
        # re-crossing is inside the 10 ms refractory and must be suppressed.
        fs = 48000
        x = np.zeros(4800)
        idx = (1000, 1384, 2200)
        amp = 0.13
        for i in idx:
            x[i] = amp
        self.assertEqual(dhd._onset_crossings(x, fs).tolist(), list(idx))
        slope = dhd.detect_slope(x, fs)
        self.assertEqual(slope, [(1000, 1000, amp), (2200, 2200, amp)])
        for lookahead_ms in (0.5, 1.2):
            L = max(1, int(round(lookahead_ms * 1e-3 * fs)))
            dets = dhd.detect_peak_scan(x, fs, lookahead_ms)
            self.assertEqual([d for d, _, _ in dets], [1000 + L, 2200 + L])

    def test_end_of_buffer_clamping(self):
        fs = 48000
        n = 4800
        x = np.zeros(n)
        x[n - 3] = 1.0
        for name, fn in dhd.DETECTORS:
            dets = fn(x, fs)
            self.assertEqual(len(dets), 1, f"{name}")
            dec, evt, amp = dets[0]
            self.assertLessEqual(dec, n - 1)
            self.assertGreaterEqual(evt, n - 3)
            self.assertLessEqual(evt, dec)
            self.assertEqual(amp, 1.0)
            if name != "slope":
                self.assertEqual(dec, n - 1)
                self.assertEqual(evt, n - 3)

    def test_latency_ordering_structural(self):
        for fs, (mix, onsets, ref_peaks, _) in self.cases.items():
            means = {name: dhd.evaluate(fn(mix, fs), onsets, ref_peaks, fs)["lat_ms"]
                     for name, fn in dhd.DETECTORS}
            self.assertLessEqual(means["slope"], means["scan_0.5ms"] + 1e-9)
            self.assertLessEqual(means["scan_0.5ms"], means["scan_1.2ms"] + 1e-9)


class EvaluateTests(unittest.TestCase):
    FS = 48000  # post window = 288 samples at MATCH_POST_MS = 6 ms

    def test_window_boundaries_inclusive(self):
        for dec, lat in ((1000, 0), (1288, 288)):
            ev = dhd.evaluate([(dec, dec, 1.0)], [1000], [1.0], self.FS)
            self.assertEqual(ev["missed"], 0)
            self.assertEqual(ev["dup"], 0)
            self.assertEqual(ev["lats"], [lat])

    def test_detections_outside_window_excluded(self):
        for dec in (999, 1289):
            ev = dhd.evaluate([(dec, dec, 1.0)], [1000], [1.0], self.FS)
            self.assertEqual(ev["missed"], 1)
            self.assertEqual(ev["dup"], 1)
            self.assertEqual(ev["lats"], [])

    def test_counts_dup_and_missed(self):
        dets = [
            (990, 985, 0.7),     # before onset -> unmatched
            (1010, 1005, 0.9),   # matches onset 0
            (1050, 1040, 0.8),   # in window but detection already used -> dup
            (5289, 5200, 0.6),   # past onset 1 window -> unmatched
        ]
        ev = dhd.evaluate(dets, [1000, 5000], [1.0, 0.8], self.FS)
        self.assertEqual(ev["missed"], 1)
        self.assertEqual(ev["dup"], 3)
        self.assertEqual(ev["n"], 2)
        self.assertEqual(ev["lats"], [10])
        self.assertEqual(ev["lat_samp"], 10.0)
        self.assertAlmostEqual(ev["lat_ms"], 10.0 / self.FS * 1000.0, places=12)
        self.assertAlmostEqual(ev["amp_db"], 20.0 * math.log10(0.9), places=9)

    def test_one_to_one_no_reuse(self):
        # Detection at 1150 falls in both [1000, 1288] and [1100, 1388];
        # it must match onset 0 only and not be reused for onset 1.
        ev = dhd.evaluate([(1150, 1140, 0.9)], [1000, 1100], [1.0, 1.0], self.FS)
        self.assertEqual(ev["lats"], [150])
        self.assertEqual(ev["missed"], 1)
        self.assertEqual(ev["dup"], 0)

    def test_amp_db_accuracy_and_floor(self):
        ev = dhd.evaluate([(1000, 1000, 0.4)], [1000], [0.8], self.FS)
        self.assertAlmostEqual(ev["amp_db"], 20.0 * math.log10(0.5), places=9)
        ev = dhd.evaluate([(1000, 1000, 0.0)], [1000], [1.0], self.FS)
        self.assertAlmostEqual(ev["amp_db"], 20.0 * math.log10(1e-12), places=9)

    def test_nan_summary_when_nothing_matches(self):
        ev = dhd.evaluate([], [1000], [1.0], self.FS)
        for key in ("lat_samp", "lat_ms", "amp_db"):
            self.assertTrue(math.isnan(ev[key]))
        self.assertEqual(ev["missed"], 1)
        self.assertEqual(ev["dup"], 0)
        self.assertEqual(ev["lats"], [])


class SelfTestAndCliTests(unittest.TestCase):
    def test_self_test_returns_zero(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = dhd.self_test()
        self.assertEqual(rc, 0)
        self.assertIn("DRUM_HIT_DETECTOR: PASS", buf.getvalue())

    def test_main_seed_table_output(self):
        saved = dhd.SEED_BASE
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                rc = dhd.main(["--seed", "424242"])
            self.assertEqual(rc, 0)
            self.assertEqual(dhd.SEED_BASE, 424242)
            out = buf.getvalue()
            for token in ("fs_Hz", "bleed_dB", "detector", "lat_ms", "amp_dB",
                          "48000", "96000", "slope", "scan_0.5ms", "scan_1.2ms",
                          "seed_base=424242"):
                self.assertIn(token, out)
        finally:
            dhd.SEED_BASE = saved

    def test_subprocess_self_test(self):
        script = Path(__file__).resolve().with_name("sim_drum_hit_detector.py")
        # ASSUMPTION: generous subprocess timeout; the self-test runs ~1 s.
        proc = subprocess.run([sys.executable, str(script), "--self-test"],
                              capture_output=True, text=True, timeout=60)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("DRUM_HIT_DETECTOR: PASS", proc.stdout)


if __name__ == "__main__":
    unittest.main()
