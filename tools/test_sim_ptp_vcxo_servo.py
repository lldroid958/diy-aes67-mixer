#!/usr/bin/env python3
"""M2 / PTPv2 regression coverage for tools/sim_ptp_vcxo_servo.py (ECO-001 / GAP-01).

Covers the integer-only PtpVcxoPiServoTwin (reset, hold, step direction, DAC
saturation/clamping, slew limit, P blanking, lock hysteresis, anti-windup), the
VcxoPlant / thermal_ppm model, closed_loop convergence + determinism + GM step
response, rail_windup_scenario recovery, a read-only constant/width cross-check
against fpga/rtl/ptp_vcxo_pi_servo.sv, and a subprocess smoke run of the sim.

Runtime budget: closed_loop is exercised in-process at the nominal fs=1 Hz
(RATE_SHIFT=0) only; RATE_SHIFT=4 and 7 are covered by the smoke run of
sim_ptp_vcxo_servo.py::main(), which asserts its own M2 gates for all three
rates. This keeps the whole suite under ~5 s.

Usage:
    python3 -m unittest tools/test_sim_ptp_vcxo_servo.py -v
    python3 tools/test_sim_ptp_vcxo_servo.py
"""
import inspect
import math
import pathlib
import re
import subprocess
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import sim_ptp_vcxo_servo as sim

SIM_PATH = ROOT / "tools" / "sim_ptp_vcxo_servo.py"
RTL_PATH = ROOT / "fpga" / "rtl" / "ptp_vcxo_pi_servo.sv"

DAC_MID = 0x8000
DAC_HI = 0xFFFF
DAC_LO = 0

# fs = 1 Hz nominal loop (RATE_SHIFT=0), lock_count=16 as used by sim main().
NOMINAL_RATE_SHIFT = 0
NOMINAL_LOCK_COUNT = 16


def twin_defaults():
    """Constructor defaults of the twin (no silent fallback: KeyError on drift)."""
    params = inspect.signature(sim.PtpVcxoPiServoTwin.__init__).parameters
    return {name: p.default for name, p in params.items() if name != "self"}


def rtl_search(text, pattern, what):
    """Required regex match; fail loudly instead of substituting a default."""
    m = re.search(pattern, text)
    if m is None:
        raise AssertionError("RTL cross-check: %s not found (pattern %r)" % (what, pattern))
    return m


class TwinResetTests(unittest.TestCase):
    def test_reset_state(self):
        s = sim.PtpVcxoPiServoTwin()
        self.assertEqual(s.dac, DAC_MID)
        self.assertEqual(s.acc, 0)
        self.assertEqual(s.lock_cnt, 0)
        self.assertEqual(s.blank, 0)
        self.assertFalse(s.locked)
        self.assertFalse(s.sat_hi)
        self.assertFalse(s.sat_lo)
        self.assertFalse(s.dac_valid)

    def test_reset_restores_state_after_activity(self):
        s = sim.PtpVcxoPiServoTwin(lock_count=4)
        for _ in range(50):
            s.step(True, -20000)
        self.assertNotEqual(s.dac, DAC_MID)
        self.assertNotEqual(s.acc, 0)
        s.reset()
        self.assertEqual((s.dac, s.acc, s.lock_cnt, s.blank), (DAC_MID, 0, 0, 0))
        self.assertFalse(s.locked or s.sat_hi or s.sat_lo or s.dac_valid)

    def test_zero_error_hold(self):
        s = sim.PtpVcxoPiServoTwin(lock_count=8)
        for k in range(200):
            s.step(True, 0)
            self.assertEqual(s.dac, DAC_MID, "idle DAC moved at step %d" % k)
            self.assertEqual(s.acc, 0)
            self.assertTrue(s.dac_valid)
            self.assertFalse(s.sat_hi or s.sat_lo)
            self.assertEqual(s.lock_cnt, min(k + 1, 8))
            self.assertEqual(s.locked, k >= 7)

    def test_invalid_sample_is_noop(self):
        s = sim.PtpVcxoPiServoTwin(lock_count=4)
        for _ in range(4):
            s.step(True, 0)
        snapshot = (s.dac, s.acc, s.lock_cnt, s.locked, s.blank)
        for _ in range(10):
            s.step(False, 500000)
            self.assertFalse(s.dac_valid)
            self.assertEqual((s.dac, s.acc, s.lock_cnt, s.locked, s.blank), snapshot)

    def test_holdover_freezes_dac_and_integrator(self):
        s = sim.PtpVcxoPiServoTwin(lock_count=4)
        for _ in range(20):
            s.step(True, 200)
        snapshot = (s.dac, s.acc, s.lock_cnt, s.locked, s.blank)
        for _ in range(50):
            s.step(True, -900000, holdover_en=True, gm_switch_pulse=True)
            self.assertFalse(s.dac_valid)
            self.assertEqual((s.dac, s.acc, s.lock_cnt, s.locked, s.blank), snapshot)


class TwinStepResponseTests(unittest.TestCase):
    def test_positive_phase_error_lowers_dac(self):
        s = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
        s.step(True, 1000)
        # err = -e; p = (err * kp_q) >>> 16 = -197 LSB (Q0.16, arithmetic shift).
        self.assertEqual(s.dac, 32571)
        self.assertLess(s.dac, DAC_MID)
        self.assertEqual(s.dac, DAC_MID + ((-1000 * sim.KP_Q_DEFAULT) >> sim.GAIN_FRAC))
        self.assertEqual(s.acc, -1000 * sim.KI_Q_DEFAULT)
        self.assertTrue(s.dac_valid)

    def test_negative_phase_error_raises_dac(self):
        s = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
        s.step(True, -1000)
        self.assertEqual(s.dac, 32964)
        self.assertGreater(s.dac, DAC_MID)
        self.assertEqual(s.acc, 1000 * sim.KI_Q_DEFAULT)

    def test_step_direction_is_monotone_in_error(self):
        codes = []
        for e in (-4000, -1000, 0, 1000, 4000):
            s = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
            s.step(True, e)
            codes.append(s.dac)
        self.assertEqual(codes, sorted(codes, reverse=True))
        self.assertEqual(codes[2], DAC_MID)

    def test_slew_rate_limit_both_directions(self):
        for e, expected in ((1000000, DAC_MID - 256), (-1000000, DAC_MID + 256)):
            s = sim.PtpVcxoPiServoTwin(max_step_lsb=256)
            s.step(True, e)
            self.assertEqual(s.dac, expected)
        s = sim.PtpVcxoPiServoTwin(max_step_lsb=256)
        prev = s.dac
        for k in range(400):
            s.step(True, 1000000 if k < 200 else -1000000)
            self.assertLessEqual(abs(s.dac - prev), 256)
            self.assertTrue(DAC_LO <= s.dac <= DAC_HI)
            prev = s.dac

    def test_dac_saturates_at_16bit_rails(self):
        lo = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
        lo.step(True, sim.PHASE_CLAMP_NS)
        self.assertEqual(lo.dac, DAC_LO)
        self.assertTrue(lo.sat_lo)
        self.assertFalse(lo.sat_hi)
        hi = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
        hi.step(True, -sim.PHASE_CLAMP_NS)
        self.assertEqual(hi.dac, DAC_HI)
        self.assertTrue(hi.sat_hi)
        self.assertFalse(hi.sat_lo)

    def test_dac_never_leaves_16bit_range(self):
        s = sim.PtpVcxoPiServoTwin(max_step_lsb=4096)
        rng = np.random.default_rng(20261225)
        for e in rng.integers(-4000000, 4000000, size=2000):
            s.step(True, int(e))
            self.assertTrue(DAC_LO <= s.dac <= DAC_HI)
            self.assertFalse(s.sat_hi and s.sat_lo)

    def test_phase_error_clamp_is_symmetric(self):
        for e in (1000000, -1000000):
            big = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
            ref = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
            for _ in range(20):
                big.step(True, 1000 * e)
                ref.step(True, e)
            self.assertEqual((big.dac, big.acc), (ref.dac, ref.acc))

    def test_integrator_clamps_at_int_lim(self):
        # P is blanked by the GM pulse, so a full-scale error can drive the
        # accumulator into its limit without the DAC saturating first.
        for e in (sim.PHASE_CLAMP_NS, -sim.PHASE_CLAMP_NS):
            s = sim.PtpVcxoPiServoTwin(ki_q=DAC_HI, max_step_lsb=0)
            s.step(True, e, gm_switch_pulse=True)
            expected = -s.int_lim if e > 0 else s.int_lim
            self.assertEqual(s.acc, expected)
            self.assertEqual(s.int_lim, 32768 << (sim.GAIN_FRAC + 4))
            self.assertEqual(s.dac, DAC_MID)

    def test_integration_inhibited_while_pushing_into_rail(self):
        for e, rail in ((-sim.PHASE_CLAMP_NS, DAC_HI), (sim.PHASE_CLAMP_NS, DAC_LO)):
            s = sim.PtpVcxoPiServoTwin(max_step_lsb=0)
            s.step(True, e)
            acc0 = s.acc
            for _ in range(100):
                s.step(True, e)
                self.assertEqual(s.dac, rail)
                self.assertEqual(s.acc, acc0, "integrator wound up at the rail")

    def test_gm_pulse_blanks_p_and_clears_lock(self):
        s = sim.PtpVcxoPiServoTwin(lock_count=8, max_step_lsb=0)
        for _ in range(8):
            s.step(True, 0)
        self.assertTrue(s.locked)
        s.step(True, 100, gm_switch_pulse=True)
        self.assertFalse(s.locked)
        self.assertEqual(s.lock_cnt, 0)
        self.assertEqual(s.blank, sim.P_BLANK_UPDATES)
        self.assertEqual(s.dac, DAC_MID)          # P blanked, I still 0 LSB
        for k in range(sim.P_BLANK_UPDATES):
            s.step(True, 100)
            self.assertEqual(s.blank, sim.P_BLANK_UPDATES - 1 - k)
            self.assertEqual(s.dac, DAC_MID + (s.acc >> s.acc_frac))
        before = s.dac
        s.step(True, 100)                          # first un-blanked update
        self.assertEqual(s.blank, 0)
        self.assertLess(s.dac, before)

    def test_lock_hysteresis_and_unlock_threshold(self):
        s = sim.PtpVcxoPiServoTwin(lock_count=4, max_step_lsb=0)
        for _ in range(4):
            s.step(True, 0)
        self.assertTrue(s.locked)
        s.step(True, sim.LOCK_THRESH_NS + 200)     # between lock and unlock thresholds
        self.assertTrue(s.locked, "hysteresis band must not drop lock")
        self.assertEqual(s.lock_cnt, 0)
        s.step(True, sim.UNLOCK_THRESH_NS)
        self.assertFalse(s.locked)
        self.assertEqual(s.lock_cnt, 0)


class PlantTests(unittest.TestCase):
    def test_thermal_ppm_finite_bounded_and_deterministic(self):
        ts = np.linspace(0.0, 4000.0, 4001)
        vals = np.array([sim.thermal_ppm(float(t)) for t in ts])
        self.assertTrue(np.all(np.isfinite(vals)))
        # Analytic bound from the two model terms: 0.3 + 0.05 ppm.
        self.assertLessEqual(float(np.max(np.abs(vals))), 0.35 + 1e-12)
        self.assertEqual(sim.thermal_ppm(0.0), 0.0)
        self.assertEqual([sim.thermal_ppm(12.5) for _ in range(3)],
                         [sim.thermal_ppm(12.5)] * 3)

    def test_freq_ppm_mid_code_and_pull_range(self):
        p = sim.VcxoPlant(crystal_ppm=15.0)
        self.assertEqual(p.freq_ppm(32768, 0.0), 15.0)
        self.assertAlmostEqual(p.freq_ppm(32768, 37.0), 15.0 + sim.thermal_ppm(37.0),
                               places=12)
        self.assertAlmostEqual(p.freq_ppm(0, 0.0), 15.0 - 50.0, places=9)
        span = p.freq_ppm(DAC_HI, 0.0) - p.freq_ppm(DAC_LO, 0.0)
        self.assertAlmostEqual(span, 100.0, delta=0.01)  # +/-50 ppm VCXO pull
        self.assertEqual(sim.KVCO_PPM_PER_LSB, 100.0 / 65536.0)

    def test_advance_integrates_frequency(self):
        p = sim.VcxoPlant(crystal_ppm=0.0)
        self.assertEqual(p.advance(32768, 0.0, 1.0 / 16.0), 0.0)
        self.assertEqual(p.phase_ns, 0.0)
        f = p.advance(DAC_HI, 0.0, 1.0 / 16.0)
        self.assertGreater(f, 0.0)
        self.assertAlmostEqual(p.phase_ns, f * 1000.0 / 16.0, places=9)
        before = p.phase_ns
        f_neg = p.advance(DAC_LO, 0.0, 1.0 / 16.0)
        self.assertLess(f_neg, 0.0)
        self.assertLess(p.phase_ns, before)
        self.assertTrue(math.isfinite(p.phase_ns))

    def test_measure_is_seeded_and_jitter_bounded(self):
        a, b = sim.VcxoPlant(), sim.VcxoPlant()
        a.phase_ns = b.phase_ns = 1234.0
        a.gm_offset_ns = b.gm_offset_ns = -3000.0
        ra, rb = np.random.default_rng(4242), np.random.default_rng(4242)
        sa = [a.measure(ra) for _ in range(4000)]
        sb = [b.measure(rb) for _ in range(4000)]
        self.assertEqual(sa, sb)
        self.assertTrue(all(isinstance(v, int) for v in sa))
        arr = np.array(sa, dtype=float)
        self.assertTrue(np.all(np.isfinite(arr)))
        mean, std = float(arr.mean()), float(arr.std())
        # ASSUMPTION: 15 ns mean tolerance ~ 6 sigma of the mean for 4000 draws
        # of a 150 ns RMS jitter (sigma_mean = 2.4 ns); fixed seed keeps it exact.
        self.assertAlmostEqual(mean, 1234.0 - 3000.0, delta=15.0)
        # ASSUMPTION: +/-15 % spread window around the modelled 150 ns RMS.
        self.assertGreater(std, 0.85 * sim.JITTER_RMS_NS)
        self.assertLess(std, 1.15 * sim.JITTER_RMS_NS)

    def test_measure_seed_changes_noise(self):
        p = sim.VcxoPlant()
        p.phase_ns = 500.0
        a = [p.measure(np.random.default_rng(1)) for _ in range(64)]
        b = [p.measure(np.random.default_rng(2)) for _ in range(64)]
        self.assertNotEqual(a, b)


class ClosedLoopTests(unittest.TestCase):
    """fs = 1 Hz nominal loop; rs=4/7 are covered by the smoke run of main()."""

    @classmethod
    def setUpClass(cls):
        cls.base = sim.closed_loop(NOMINAL_RATE_SHIFT, lock_count=NOMINAL_LOCK_COUNT)
        cls.repeat = sim.closed_loop(NOMINAL_RATE_SHIFT, lock_count=NOMINAL_LOCK_COUNT)
        cls.no_step = sim.closed_loop(NOMINAL_RATE_SHIFT, lock_count=NOMINAL_LOCK_COUNT,
                                      gm_step_ns=0.0)

    def test_convergence_and_steady_state(self):
        r = self.base
        self.assertEqual(r["fs"], 2 ** NOMINAL_RATE_SHIFT)
        self.assertIsNotNone(r["acq"])
        self.assertIsNotNone(r["relock"])
        self.assertTrue(r["locked_end"])
        # Gates below mirror sim_ptp_vcxo_servo.py::main() for rs=0.
        self.assertLess(r["acq"], 300.0)
        self.assertLess(r["peak"], 1000.0)
        self.assertLess(r["rms"], 300.0)
        self.assertLess(abs(r["res_ppm"]), 1.0)
        self.assertLess(r["relock"], 150.0)
        # ASSUMPTION: tighter regression pins (~2x margin on the observed
        # acq=63 s, rms=131 ns, peak=392 ns for seed=12345).
        self.assertLess(r["acq"], 120.0)
        self.assertLess(r["rms"], 200.0)
        self.assertLess(r["peak"], 500.0)
        # ASSUMPTION: 0.01 ppm (10 ppb) residual pin, 100x tighter than the 1 ppm spec.
        self.assertLess(abs(r["res_ppm"]), 0.01)

    def test_holdover_quality(self):
        r = self.base
        self.assertLess(r["hold_df"], 1.0)         # main() gate: < 1 ppm
        self.assertLess(r["hold_drift"], 25000.0)  # main() gate: < 25 us
        self.assertTrue(math.isfinite(r["hold_df"]))
        self.assertTrue(math.isfinite(r["hold_drift"]))
        self.assertGreater(r["hold_drift"], 0.0)

    def test_slew_limit_respected(self):
        r = self.base
        self.assertGreater(r["max_delta"], 0)
        self.assertLessEqual(r["max_delta"], 4096 >> NOMINAL_RATE_SHIFT)

    def test_determinism_for_same_seed(self):
        self.assertEqual(self.base, self.repeat)

    def test_grandmaster_step_response(self):
        r, quiet = self.base, self.no_step
        self.assertIsNotNone(r["gm_relock"])
        self.assertLess(r["gm_relock"], 150.0)     # main() gate
        self.assertLess(r["gm_peak"], 10000.0)     # main() gate
        # A -3000 ns GM step must show up as at least that much phase excursion.
        self.assertGreaterEqual(r["gm_peak"], 3000.0)
        self.assertLess(r["gm_peak"], 4000.0)      # ASSUMPTION: 3000 ns step + <1 us loop error
        self.assertIsNotNone(quiet["gm_relock"])
        # ASSUMPTION: with no GM offset step the excursion stays inside the
        # steady-state envelope (<1 us) instead of the 3 us step response.
        self.assertLess(quiet["gm_peak"], 1000.0)
        self.assertLess(quiet["gm_relock"], r["gm_relock"])
        self.assertTrue(quiet["locked_end"])


class RailWindupTests(unittest.TestCase):
    def test_rail_windup_scenario_preserves_learned_frequency(self):
        learned = sim.rail_windup_scenario()      # asserts anti-windup internally
        self.assertTrue(math.isfinite(learned))
        # ASSUMPTION: learned code offset stays inside the +/-50 ppm pull range
        # expressed in LSB (+/-32768); observed -9829.25 LSB for seed=777.
        self.assertGreater(abs(learned), 0.0)
        self.assertLess(abs(learned), 32768.0)
        self.assertLess(learned, 0.0)             # +15 ppm crystal needs a negative offset

    def test_error_reversal_escapes_both_rails(self):
        s = sim.PtpVcxoPiServoTwin(rate_shift=4, max_step_lsb=256)
        for _ in range(200):
            s.step(True, 50000000)
        self.assertEqual(s.dac, DAC_LO)
        self.assertTrue(s.sat_lo)
        acc_lo = s.acc
        s.step(True, -50000000)
        self.assertEqual(s.dac, 256, "still latched at the low rail after reversal")
        self.assertTrue(s.sat_hi)
        for _ in range(399):
            s.step(True, -50000000)
        self.assertEqual(s.dac, DAC_HI)
        self.assertEqual(s.acc, acc_lo, "integrator wound up while saturated")
        for _ in range(300):
            s.step(True, 0)
        self.assertFalse(s.sat_hi or s.sat_lo)
        self.assertEqual(s.dac, DAC_MID + (acc_lo >> s.acc_frac))
        idle = s.dac
        for _ in range(200):
            s.step(True, 0)
        self.assertEqual(s.dac, idle, "idle limit cycle")


class RtlConsistencyTests(unittest.TestCase):
    """Read-only cross-check of the RTL parameters/widths (RTL is never edited)."""

    @classmethod
    def setUpClass(cls):
        cls.text = RTL_PATH.read_text(encoding="utf-8")
        cls.params = {m.group(1): int(m.group(2)) for m in re.finditer(
            r"parameter\s+int\s+unsigned\s+(\w+)\s*=\s*(\d+)", cls.text)}
        if not cls.params:
            raise AssertionError("no RTL parameters parsed from %s" % RTL_PATH)

    def req_param(self, name):
        if name not in self.params:
            raise AssertionError("missing RTL parameter %s" % name)
        return self.params[name]

    def test_parameter_defaults_match_twin(self):
        defaults = twin_defaults()
        pairs = (("RATE_SHIFT", "rate_shift"),
                 ("PHASE_CLAMP_NS", "phase_clamp_ns"),
                 ("LOCK_THRESH_NS", "lock_thresh_ns"),
                 ("UNLOCK_THRESH_NS", "unlock_thresh_ns"),
                 ("LOCK_COUNT", "lock_count"),
                 ("P_BLANK_UPDATES", "p_blank_updates"))
        for rtl_name, py_name in pairs:
            self.assertEqual(self.req_param(rtl_name), defaults[py_name],
                             "%s vs twin %s" % (rtl_name, py_name))
        self.assertEqual(self.req_param("PHASE_CLAMP_NS"), sim.PHASE_CLAMP_NS)
        self.assertEqual(self.req_param("LOCK_THRESH_NS"), sim.LOCK_THRESH_NS)
        self.assertEqual(self.req_param("UNLOCK_THRESH_NS"), sim.UNLOCK_THRESH_NS)
        self.assertEqual(self.req_param("LOCK_COUNT"), sim.LOCK_COUNT_DEFAULT)
        self.assertEqual(self.req_param("P_BLANK_UPDATES"), sim.P_BLANK_UPDATES)

    def test_gain_fraction_and_accumulator_scaling(self):
        gain_frac = int(rtl_search(self.text, r"localparam\s+int\s+GAIN_FRAC\s*=\s*(\d+)",
                                   "GAIN_FRAC").group(1))
        self.assertEqual(gain_frac, sim.GAIN_FRAC)
        acc_frac_expr = rtl_search(self.text, r"localparam\s+int\s+ACC_FRAC\s*=\s*([^;]+);",
                                   "ACC_FRAC").group(1).strip()
        self.assertEqual(acc_frac_expr.replace(" ", ""), "GAIN_FRAC+RATE_SHIFT")
        rtl_search(self.text, r"INT_LIM\s*=\s*SUM_ONE\s*<<<\s*\(15\s*\+\s*ACC_FRAC\)",
                   "INT_LIM = 1 << (15 + ACC_FRAC)")
        for rs in range(8):                        # documented RATE_SHIFT range 0..7
            s = sim.PtpVcxoPiServoTwin(rate_shift=rs)
            self.assertEqual(s.acc_frac, gain_frac + rs)
            self.assertEqual(s.int_lim, 32768 << (gain_frac + rs))

    def test_port_widths(self):
        widths = {}
        for m in re.finditer(r"(?:input\s+wire|output)\s+logic\s+(signed\s+)?"
                             r"\[(\d+):(\d+)\]\s+(\w+)", self.text):
            widths[m.group(4)] = (int(m.group(2)) - int(m.group(3)) + 1,
                                  bool(m.group(1)))
        for name in ("kp_q", "ki_q", "max_step_lsb", "dac_code"):
            self.assertEqual(widths[name], (16, False), "%s width/signedness" % name)
        self.assertEqual(widths["phase_err_ns"], (32, True))
        defaults = twin_defaults()
        for name in ("kp_q", "ki_q", "max_step_lsb"):
            self.assertTrue(0 <= defaults[name] <= DAC_HI,
                            "twin default %s does not fit the 16-bit port" % name)
        self.assertTrue(sim.KP_Q_DEFAULT <= DAC_HI and sim.KI_Q_DEFAULT <= DAC_HI)
        self.assertLess(self.req_param("PHASE_CLAMP_NS"), 2 ** 31)

    def test_dac_mid_and_rail_constants(self):
        rtl_search(self.text, r"dac_q\s*<=\s*16'h8000", "reset dac_q = 0x8000")
        rtl_search(self.text, r"DAC_MID\s*=\s*RAW_ONE\s*<<<\s*15", "DAC_MID = 1 << 15")
        rtl_search(self.text, r"DAC_HI\s*=\s*\(RAW_ONE\s*<<<\s*16\)\s*-\s*RAW_ONE",
                   "DAC_HI = (1 << 16) - 1")
        rtl_search(self.text, r"dac_target\s*=\s*16'hFFFF", "high rail 0xFFFF")
        rtl_search(self.text, r"dac_target\s*=\s*16'h0000", "low rail 0x0000")
        self.assertEqual((DAC_MID, DAC_HI), (1 << 15, (1 << 16) - 1))


class SimScriptSmokeTests(unittest.TestCase):
    def test_script_runs_and_reports_pass(self):
        # ASSUMPTION: 180 s wall-clock cap; the full three-rate sim takes ~4 s locally.
        proc = subprocess.run([sys.executable, str(SIM_PATH)], cwd=str(ROOT),
                              capture_output=True, text=True, timeout=180)
        self.assertEqual(proc.returncode, 0,
                         "sim failed:\n%s\n%s" % (proc.stdout, proc.stderr))
        self.assertIn("SIM_PTP_VCXO_SERVO: PASS", proc.stdout)
        for fs in (16, 1, 128):
            self.assertIn("[fs=%3d Hz]" % fs, proc.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
