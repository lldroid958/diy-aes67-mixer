#!/usr/bin/env python3
"""GAP-06 / M3B regression coverage for tools/sim_afe_noise_budget.py.

Self-contained stdlib unittest suite (PyYAML is the repo's params dependency).
Expected values are derived from the script's exact formulas or from
params/analog_frontend.yaml; test-only fixture constants and tolerances are
tagged '# ASSUMPTION:'. No bench measurements are asserted.

Usage:
    python3 -m unittest -v tools/test_sim_afe_noise_budget.py
    python3 tools/test_sim_afe_noise_budget.py
"""
import math
import pathlib
import subprocess
import sys
import unittest

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import sim_afe_noise_budget as afe  # noqa: E402

PARAMS_PATH = ROOT / "params" / "analog_frontend.yaml"
SCRIPT_PATH = ROOT / "tools" / "sim_afe_noise_budget.py"

# Zero silent fallbacks: this suite never substitutes a default for a missing
# params key. load_params() raises loudly and FALLBACK_COUNT stays 0 (asserted).
FALLBACK_COUNT = 0

# ASSUMPTION: numerical comparison tolerances for float round-trips (not repo
# values). Tight enough to catch formula regressions, loose enough for IEEE754.
RTOL = 1e-9
DBU_RTOL = 1e-6


def load_params():
    """Load the real repo params with zero silent fallbacks."""
    with open(str(PARAMS_PATH), "r", encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    if not isinstance(doc, dict) or "analog_frontend" not in doc:
        raise AssertionError("params/analog_frontend.yaml missing analog_frontend root")
    return doc


def req(node, key, path):
    if not isinstance(node, dict) or key not in node:
        raise AssertionError("missing required params key: %s.%s" % (path, key))
    return node[key]


class TestUnitConversions(unittest.TestCase):
    def test_lin_known_points(self):
        self.assertEqual(afe.lin(0.0), 1.0)
        self.assertAlmostEqual(afe.lin(20.0), 10.0, places=12)
        self.assertAlmostEqual(afe.lin(-20.0), 0.1, places=12)
        self.assertAlmostEqual(afe.lin(40.0), 100.0, places=9)

    def test_lin_monotonic_and_positive(self):
        prev = None
        for g in (-40.0, -20.0, 0.0, 6.0, 20.0, 60.0):
            v = afe.lin(g)
            self.assertGreater(v, 0.0)
            if prev is not None:
                self.assertGreater(v, prev)
            prev = v

    def test_vref_dbu_definition(self):
        # 0 dBu = sqrt(1 mW * 600 Ohm)
        self.assertAlmostEqual(afe.VREF_DBU, math.sqrt(0.6), places=15)
        self.assertAlmostEqual(afe.v_from_dbu(0.0), math.sqrt(0.6), places=15)
        self.assertAlmostEqual(afe.dbu(math.sqrt(0.6)), 0.0, places=12)

    def test_dbu_round_trip(self):
        for x in (-130.8, -20.06, 0.0, 8.2, 12.34, 24.0):
            self.assertAlmostEqual(afe.dbu(afe.v_from_dbu(x)), x, places=9)
        for v in (1e-6, 0.7745966692, 2.0, 10.0):
            self.assertAlmostEqual(afe.v_from_dbu(afe.dbu(v)), v, delta=v * RTOL)

    def test_dbu_sign_and_boundary(self):
        self.assertLess(afe.dbu(0.1), 0.0)
        self.assertGreater(afe.dbu(10.0), 0.0)
        self.assertAlmostEqual(afe.dbu(afe.VREF_DBU), 0.0, places=12)
        with self.assertRaises(ValueError):
            afe.dbu(0.0)
        with self.assertRaises(ValueError):
            afe.dbu(-1.0)

    def test_v_from_dbu_monotonic(self):
        self.assertLess(afe.v_from_dbu(-10.0), afe.v_from_dbu(0.0))
        self.assertLess(afe.v_from_dbu(0.0), afe.v_from_dbu(24.0))


class TestThermalHelpers(unittest.TestCase):
    def test_johnson_exact_formula(self):
        for r, t, bw in ((150.0, 298.15, 20000.0), (4990.0, 300.0, 21978.0),
                         (1.0, 1.0, 1.0)):
            expect = math.sqrt(4.0 * 1.380649e-23 * t * r * bw)
            self.assertAlmostEqual(afe.johnson_vrms(r, t, bw), expect,
                                   delta=expect * RTOL)

    def test_johnson_zero_resistance(self):
        self.assertEqual(afe.johnson_vrms(0.0, 298.15, 20000.0), 0.0)

    def test_johnson_monotonic(self):
        base = afe.johnson_vrms(150.0, 298.15, 20000.0)
        self.assertGreater(afe.johnson_vrms(300.0, 298.15, 20000.0), base)
        self.assertGreater(afe.johnson_vrms(150.0, 310.0, 20000.0), base)
        self.assertGreater(afe.johnson_vrms(150.0, 298.15, 40000.0), base)

    def test_johnson_sqrt_scaling(self):
        base = afe.johnson_vrms(150.0, 298.15, 20000.0)
        self.assertAlmostEqual(afe.johnson_vrms(600.0, 298.15, 20000.0),
                               2.0 * base, delta=2.0 * base * RTOL)

    def test_rss(self):
        self.assertEqual(afe.rss(), 0.0)
        self.assertEqual(afe.rss(0.0, 0.0), 0.0)
        self.assertAlmostEqual(afe.rss(3.0, 4.0), 5.0, places=12)
        self.assertAlmostEqual(afe.rss(-3.0, -4.0), 5.0, places=12)
        self.assertAlmostEqual(afe.rss(7.0), 7.0, places=12)
        self.assertAlmostEqual(afe.rss(1.0, 2.0, 2.0), 3.0, places=12)

    def test_par_equal_resistors(self):
        for r in (1.0, 150.0, 1100.0, 4990.0, 1e6):
            self.assertAlmostEqual(afe.par(r, r), r / 2.0, delta=(r / 2.0) * RTOL)

    def test_par_two_resistor_formula(self):
        a, b = 9980.0, 1100.0
        self.assertAlmostEqual(afe.par(a, b), a * b / (a + b),
                               delta=(a * b / (a + b)) * RTOL)
        self.assertAlmostEqual(afe.par(5.0), 5.0, places=12)

    def test_par_ignores_nonpositive_and_decreases(self):
        self.assertAlmostEqual(afe.par(0.0, 100.0), 100.0, places=9)
        self.assertAlmostEqual(afe.par(-5.0, 100.0), 100.0, places=9)
        self.assertLess(afe.par(100.0, 100.0), afe.par(100.0))
        with self.assertRaises(ZeroDivisionError):
            afe.par(0.0, -1.0)


class TestAWeighting(unittest.TestCase):
    def test_unity_at_1khz(self):
        # IEC 61672-1 normalization: |A(1 kHz)| ~ 0 dB
        db = 10.0 * math.log10(afe.a_weight_mag2(1000.0))
        self.assertLessEqual(abs(db), 0.02)

    def test_low_frequency_attenuation(self):
        self.assertLess(afe.a_weight_mag2(20.0), 1e-3)
        self.assertLess(afe.a_weight_mag2(100.0), afe.a_weight_mag2(1000.0))
        self.assertGreater(afe.a_weight_mag2(1000.0), 0.0)

    def test_mag2_positive_and_highfreq_rolloff(self):
        for f in (20.0, 100.0, 1000.0, 4000.0, 20000.0):
            self.assertGreater(afe.a_weight_mag2(f), 0.0)
        self.assertLess(afe.a_weight_mag2(20000.0), afe.a_weight_mag2(2000.0))

    def test_enbw_range_and_below_flat_span(self):
        enbw = afe.enbw_a_weighted(20.0, 20000.0)
        # ASSUMPTION: physical sanity window for A-weighted ENBW (matches the
        # script's own self-test bracket, not a bench measurement).
        self.assertGreaterEqual(enbw, 11000.0)
        self.assertLessEqual(enbw, 14000.0)
        self.assertLess(enbw, 20000.0 - 20.0)

    def test_enbw_monotonic_with_upper_band(self):
        self.assertLess(afe.enbw_a_weighted(20.0, 20000.0),
                        afe.enbw_a_weighted(20.0, 40000.0))

    def test_enbw_grid_convergence(self):
        coarse = afe.enbw_a_weighted(20.0, 20000.0, n=3001)
        fine = afe.enbw_a_weighted(20.0, 20000.0, n=6001)
        # ASSUMPTION: <0.5% change on grid doubling (script claims <0.1% at 6001).
        self.assertLess(abs(fine - coarse) / fine, 0.005)


class TestHPad(unittest.TestCase):
    def setUp(self):
        doc = load_params()["analog_frontend"]
        hp = req(doc, "h_pad", "analog_frontend")
        self.rs = req(hp, "r_series_ohm", "h_pad")
        self.rp = req(hp, "r_shunt_ohm", "h_pad")

    def test_unloaded_exact(self):
        a, a_db, zin, rth = afe.hpad(self.rs, self.rp)
        self.assertAlmostEqual(zin, 2.0 * self.rs + self.rp, places=9)
        self.assertAlmostEqual(a, self.rp / (2.0 * self.rs + self.rp),
                               delta=a * RTOL)
        self.assertAlmostEqual(a_db, 20.0 * math.log10(a), places=9)
        self.assertAlmostEqual(rth, afe.par(2.0 * self.rs, self.rp),
                               delta=rth * RTOL)
        self.assertAlmostEqual(zin, 11080.0, places=6)

    def test_attenuation_matches_params_target(self):
        doc = load_params()["analog_frontend"]
        target = req(req(doc, "h_pad", "analog_frontend"),
                     "target_attenuation_db", "h_pad")
        _, a_db, _, _ = afe.hpad(self.rs, self.rp)
        # check_params.py rule: within 0.25 dB of target
        self.assertLess(abs(a_db - target), 0.25)

    def test_source_loading_reduces_attenuation_factor(self):
        a0 = afe.hpad(self.rs, self.rp)[0]
        a1 = afe.hpad(self.rs, self.rp, zsrc=100.0)[0]
        self.assertLess(a1, a0)

    def test_finite_load_shunts_rp(self):
        a_un, _, zin_un, _ = afe.hpad(self.rs, self.rp)
        a_ld, _, zin_ld, rth_ld = afe.hpad(self.rs, self.rp, zload=40e3)
        rp_eff = afe.par(self.rp, 40e3)
        self.assertLess(rp_eff, self.rp)
        self.assertAlmostEqual(zin_ld, 2.0 * self.rs + rp_eff, places=6)
        self.assertLess(a_ld, a_un)
        self.assertLess(zin_ld, zin_un)
        self.assertLess(rth_ld, min(2.0 * self.rs, rp_eff))

    def test_rth_below_both_branches(self):
        _, _, _, rth = afe.hpad(self.rs, self.rp, zsrc=100.0, zload=40e3)
        rp_eff = afe.par(self.rp, 40e3)
        self.assertLess(rth, 2.0 * self.rs + 100.0)
        self.assertLess(rth, rp_eff)

    def test_explicit_noise_equals_thevenin(self):
        temp, bw = 298.15, 21978.0
        for zsrc, zload in ((0.0, math.inf), (100.0, math.inf),
                            (100.0, 40e3), (0.0, 20e3)):
            rth = afe.hpad(self.rs, self.rp, zsrc, zload)[3]
            e_th = afe.johnson_vrms(rth, temp, bw)
            e_ex = afe.hpad_noise_explicit(self.rs, self.rp, zsrc, zload, temp, bw)
            self.assertTrue(math.isclose(e_th, e_ex, rel_tol=1e-9),
                            "zsrc=%s zload=%s: %g vs %g" % (zsrc, zload, e_th, e_ex))


class TestClipRails(unittest.TestCase):
    def test_exact_formula(self):
        for rail, hr in ((15.0, 1.0), (5.0, 1.5), (18.0, 2.0)):
            expect = afe.dbu(2.0 * (rail - hr) / math.sqrt(2.0))
            self.assertAlmostEqual(afe.clip_dbu_rails(rail, hr), expect, places=9)

    def test_monotonic(self):
        self.assertGreater(afe.clip_dbu_rails(18.0, 1.0), afe.clip_dbu_rails(15.0, 1.0))
        self.assertGreater(afe.clip_dbu_rails(15.0, 0.5), afe.clip_dbu_rails(15.0, 1.5))

    def test_positive_for_realistic_rails(self):
        self.assertGreater(afe.clip_dbu_rails(15.0, 1.0), 0.0)


class TestFitTwoParam(unittest.TestCase):
    def setUp(self):
        # ASSUMPTION: test fixture EIN anchors (dBu) and gains (dB) chosen to
        # exercise the fit; not datasheet values. Rsrc/temp/bw are fixture too.
        self.rsrc, self.temp, self.bw = 150.0, 298.15, 20000.0
        self.ein_lo, self.g_lo = -100.0, 0.0
        self.ein_hi, self.g_hi = -125.0, 40.0

    def test_defining_equations_exact(self):
        e_n, e_out = afe.fit_two_param(self.ein_lo, self.g_lo,
                                       self.ein_hi, self.g_hi,
                                       self.rsrc, self.temp, self.bw)
        e_src = afe.johnson_vrms(self.rsrc, self.temp, self.bw)
        p_lo = math.sqrt(afe.v_from_dbu(self.ein_lo) ** 2 - e_src ** 2) / math.sqrt(self.bw)
        p_hi = math.sqrt(afe.v_from_dbu(self.ein_hi) ** 2 - e_src ** 2) / math.sqrt(self.bw)
        self.assertGreater(e_n, 0.0)
        self.assertGreater(e_out, 0.0)
        self.assertAlmostEqual(e_out, p_lo * afe.lin(self.g_lo), delta=e_out * RTOL)
        self.assertAlmostEqual(e_n ** 2, p_hi ** 2 - (e_out / afe.lin(self.g_hi)) ** 2,
                               delta=(e_n ** 2) * 1e-6)

    def test_high_anchor_reconstructed_exactly(self):
        # EIN anchors are TOTAL input-referred noise (incl. Rsrc Johnson), so
        # reconstruct by RSS-ing the source noise back onto the preamp EIN.
        e_n, e_out = afe.fit_two_param(self.ein_lo, self.g_lo,
                                       self.ein_hi, self.g_hi,
                                       self.rsrc, self.temp, self.bw)
        model = {"e_n": e_n, "e_out": e_out}
        e_src = afe.johnson_vrms(self.rsrc, self.temp, self.bw)
        recon = afe.dbu(afe.rss(afe.pre_ein_vrms(model, self.g_hi, self.rsrc,
                                                 self.temp, self.bw), e_src))
        self.assertAlmostEqual(recon, self.ein_hi, places=6)

    def test_low_anchor_approximate_and_upper_bound(self):
        e_n, e_out = afe.fit_two_param(self.ein_lo, self.g_lo,
                                       self.ein_hi, self.g_hi,
                                       self.rsrc, self.temp, self.bw)
        model = {"e_n": e_n, "e_out": e_out}
        e_src = afe.johnson_vrms(self.rsrc, self.temp, self.bw)
        recon = afe.dbu(afe.rss(afe.pre_ein_vrms(model, self.g_lo, self.rsrc,
                                                 self.temp, self.bw), e_src))
        # fit drops e_n at low gain, so reconstruction is >= anchor; bounded error
        self.assertGreaterEqual(recon, self.ein_lo - DBU_RTOL)
        # ASSUMPTION: low-gain approximation error bound for this fixture.
        self.assertLess(recon - self.ein_lo, 0.5)

    def test_en_monotonic_with_high_anchor(self):
        _, e_out_a = afe.fit_two_param(self.ein_lo, self.g_lo, -125.0, self.g_hi,
                                       self.rsrc, self.temp, self.bw)
        e_n_b, _ = afe.fit_two_param(self.ein_lo, self.g_lo, -120.0, self.g_hi,
                                     self.rsrc, self.temp, self.bw)
        e_n_a, _ = afe.fit_two_param(self.ein_lo, self.g_lo, -125.0, self.g_hi,
                                     self.rsrc, self.temp, self.bw)
        self.assertGreater(e_n_b, e_n_a)
        self.assertGreater(e_out_a, 0.0)


class TestPreampModels(unittest.TestCase):
    def setUp(self):
        # ASSUMPTION: synthetic two-parameter preamp fixture (V/rtHz), not a
        # datasheet part. Used to exercise pre_density / pre_ein_vrms math.
        self.model = {"e_n": 1.0e-9, "e_out": 18.0e-9, "i_n": 1.5e-12,
                      "ra_rb": 4420.0, "unity_is_eout": True}
        self.temp, self.bw, self.rsrc = 298.15, 20000.0, 150.0

    def test_unity_is_eout(self):
        self.assertEqual(afe.pre_density(self.model, 0.0, self.temp), self.model["e_out"])
        self.assertEqual(afe.pre_density(self.model, -5.0, self.temp), self.model["e_out"])

    def test_density_no_rg_exact(self):
        m = {"e_n": 1.0e-9, "e_out": 18.0e-9}
        g = 20.0
        expect = math.sqrt(m["e_n"] ** 2 + (m["e_out"] / afe.lin(g)) ** 2)
        self.assertAlmostEqual(afe.pre_density(m, g, self.temp), expect,
                               delta=expect * RTOL)

    def test_density_with_rg_term(self):
        g = 20.0
        rg = self.model["ra_rb"] / (afe.lin(g) - 1.0)
        expect = math.sqrt(self.model["e_n"] ** 2
                           + (self.model["e_out"] / afe.lin(g)) ** 2
                           + 4.0 * afe.K_B * self.temp * rg)
        self.assertAlmostEqual(afe.pre_density(self.model, g, self.temp), expect,
                               delta=expect * RTOL)

    def test_density_monotonic_decreasing_with_gain(self):
        vals = [afe.pre_density(self.model, g, self.temp) for g in (2.0, 10.0, 20.0, 40.0, 60.0)]
        for hi, lo in zip(vals, vals[1:]):
            self.assertGreater(hi, lo)

    def test_density_approaches_en_at_high_gain(self):
        d = afe.pre_density(self.model, 120.0, self.temp)
        self.assertAlmostEqual(d, self.model["e_n"], delta=self.model["e_n"] * 1e-3)

    def test_pre_ein_exact_rss(self):
        g = 30.0
        e = afe.pre_density(self.model, g, self.temp) * math.sqrt(self.bw)
        i_term = self.model["i_n"] * self.rsrc * math.sqrt(self.bw)
        expect = afe.rss(e, i_term)
        self.assertAlmostEqual(afe.pre_ein_vrms(self.model, g, self.rsrc, self.temp, self.bw),
                               expect, delta=expect * RTOL)

    def test_pre_ein_no_current_noise(self):
        m = {"e_n": 1.0e-9, "e_out": 18.0e-9}
        g = 20.0
        expect = afe.pre_density(m, g, self.temp) * math.sqrt(self.bw)
        self.assertAlmostEqual(afe.pre_ein_vrms(m, g, self.rsrc, self.temp, self.bw),
                               expect, delta=expect * RTOL)

    def test_pre_ein_monotonic_and_bw_scaling(self):
        e20 = afe.pre_ein_vrms(self.model, 20.0, self.rsrc, self.temp, self.bw)
        e40 = afe.pre_ein_vrms(self.model, 40.0, self.rsrc, self.temp, self.bw)
        self.assertGreater(e20, e40)
        e20_double_bw = afe.pre_ein_vrms(self.model, 20.0, self.rsrc, self.temp, 2 * self.bw)
        self.assertAlmostEqual(e20_double_bw, e20 * math.sqrt(2.0), delta=e20 * 1e-6)

    def test_pre_ein_increases_with_rsrc_when_in_present(self):
        lo = afe.pre_ein_vrms(self.model, 20.0, 150.0, self.temp, self.bw)
        hi = afe.pre_ein_vrms(self.model, 20.0, 1000.0, self.temp, self.bw)
        self.assertGreater(hi, lo)


class TestAdcModel(unittest.TestCase):
    def setUp(self):
        doc = load_params()["analog_frontend"]
        self.fs = req(doc, "adc_full_scale_vrms", "analog_frontend")
        self.enbw = afe.enbw_a_weighted(20.0, 20000.0)
        self.ncore, self.npga = afe.adc_model(self.fs, self.enbw)

    def test_nonnegative(self):
        self.assertGreaterEqual(self.ncore, 0.0)
        self.assertGreaterEqual(self.npga, 0.0)

    def test_reproduces_datasheet_dr_anchors(self):
        dr0 = -20.0 * math.log10(afe.rss(self.ncore, self.npga) / self.fs)
        dr12 = -20.0 * math.log10(afe.rss(self.ncore / afe.lin(12.0), self.npga)
                                  / (self.fs / afe.lin(12.0)))
        self.assertAlmostEqual(dr0, 108.0, places=6)
        self.assertAlmostEqual(dr12, 103.0, places=6)

    def test_independent_of_enbw_argument(self):
        other = afe.adc_model(self.fs, 12345.0)
        self.assertEqual(other, (self.ncore, self.npga))

    def test_adc_noise_exact_awt(self):
        for g in (0.0, 12.0, 30.0):
            expect = afe.rss(self.ncore / afe.lin(g), self.npga)
            got = afe.adc_noise_vrms(g, "awt", self.fs, self.enbw, 21978.0,
                                     self.ncore, self.npga)
            self.assertAlmostEqual(got, expect, delta=expect * RTOL)

    def test_adc_noise_flat_scaling(self):
        flat_bw = 21978.0
        awt = afe.adc_noise_vrms(12.0, "awt", self.fs, self.enbw, flat_bw,
                                 self.ncore, self.npga)
        flat = afe.adc_noise_vrms(12.0, "flat", self.fs, self.enbw, flat_bw,
                                  self.ncore, self.npga)
        self.assertAlmostEqual(flat, awt * math.sqrt(flat_bw / self.enbw),
                               delta=flat * RTOL)

    def test_adc_noise_monotonic_decreasing_with_gain(self):
        vals = [afe.adc_noise_vrms(g, "awt", self.fs, self.enbw, 21978.0,
                                   self.ncore, self.npga) for g in (0.0, 10.0, 20.0, 42.0)]
        for hi, lo in zip(vals, vals[1:]):
            self.assertGreater(hi, lo)


class TestSplitGainB(unittest.TestCase):
    def test_max_feasible_front_end(self):
        best, rem = afe.split_gain_b(30.0, -8.0, 34.0, 3.0, adc_max=42.0)
        self.assertAlmostEqual(best, 28.0, places=9)
        self.assertAlmostEqual(rem, 2.0, places=9)

    def test_gmax_limits_front_end(self):
        # split maximizes front-end gain; at total=60 the grid tops out at gmax=34
        # and the 26 dB remainder is within adc_max=42.
        best, rem = afe.split_gain_b(60.0, -8.0, 34.0, 3.0, adc_max=42.0)
        self.assertAlmostEqual(best, 34.0, places=9)
        self.assertAlmostEqual(rem, 26.0, places=9)
        self.assertLessEqual(rem, 42.0 + 1e-9)

    def test_infeasible_total_falls_back_to_gmin(self):
        # total=80 > gmax+adc_max (34+42=76): no grid point satisfies both bounds,
        # so the function returns its initialized gmin (documented behavior).
        best, rem = afe.split_gain_b(80.0, -8.0, 34.0, 3.0, adc_max=42.0)
        self.assertAlmostEqual(best, -8.0, places=9)
        self.assertAlmostEqual(rem, 88.0, places=9)

    def test_small_total_all_front_end(self):
        best, rem = afe.split_gain_b(-5.0, -8.0, 34.0, 3.0, adc_max=42.0)
        self.assertAlmostEqual(best, -5.0, places=9)
        self.assertAlmostEqual(rem, 0.0, places=9)

    def test_split_sums_and_grid(self):
        for total in (-8.0, 0.0, 15.0, 34.0, 50.0, 76.0):
            best, rem = afe.split_gain_b(total, -8.0, 34.0, 3.0, adc_max=42.0)
            self.assertAlmostEqual(best + rem, total, places=9)
            self.assertLessEqual(best, total + 1e-9)
            self.assertLessEqual(rem, 42.0 + 1e-9)
            self.assertGreaterEqual(best, -8.0 - 1e-9)
            self.assertLessEqual(best, 34.0 + 1e-9)
            # best lies on the -8 + 3k grid
            k = (best - (-8.0)) / 3.0
            self.assertAlmostEqual(k, round(k), places=6)

    def test_monotonic_front_end_with_total(self):
        b1, _ = afe.split_gain_b(20.0, -8.0, 34.0, 3.0)
        b2, _ = afe.split_gain_b(40.0, -8.0, 34.0, 3.0)
        self.assertGreaterEqual(b2, b1)


class TestProvenance(unittest.TestCase):
    def test_pget_params_hit(self):
        doc = {"a": {"b": 42.0}}
        prov = afe.Prov()
        val = afe.pget(doc, "a.b", 0.0, None, prov, "x", "u", "ref")
        self.assertEqual(val, 42.0)
        self.assertEqual(prov.rows[-1]["tag"], "PARAMS")

    def test_pget_cli_override_wins(self):
        doc = {"a": {"b": 42.0}}
        prov = afe.Prov()
        val = afe.pget(doc, "a.b", 0.0, 99.0, prov, "x", "u", "ref")
        self.assertEqual(val, 99.0)
        self.assertEqual(prov.rows[-1]["tag"], "CLI")

    def test_pget_missing_key_fallback_flagged(self):
        prov = afe.Prov()
        val = afe.pget({}, "a.b", 7.0, None, prov, "x", "u", "ref")
        self.assertEqual(val, 7.0)
        self.assertEqual(prov.rows[-1]["tag"], "FALLBACK")

    def test_pget_nonnumeric_fallback_flagged(self):
        prov = afe.Prov()
        val = afe.pget({"a": {"b": "text"}}, "a.b", 7.0, None, prov, "x", "u", "ref")
        self.assertEqual(val, 7.0)
        self.assertEqual(prov.rows[-1]["tag"], "FALLBACK")

    def test_real_params_load_zero_fallbacks(self):
        doc = load_params()
        prov = afe.Prov()
        keys = [
            ("analog_frontend.h_pad.r_series_ohm", "h_pad.r_series_ohm"),
            ("analog_frontend.h_pad.r_shunt_ohm", "h_pad.r_shunt_ohm"),
            ("analog_frontend.adc_full_scale_vrms", "adc_full_scale_vrms"),
            ("analog_frontend.max_line_input_dbu", "max_line_input_dbu"),
            ("analog_frontend.that6263.min_gain_db", "that6263.min_gain_db"),
            ("analog_frontend.that6263.max_gain_db", "that6263.max_gain_db"),
            ("analog_frontend.that6263.step_db", "that6263.step_db"),
            ("analog_frontend.phantom_48v.feed_resistor_ohm", "phantom_48v.feed_resistor_ohm"),
        ]
        for path, name in keys:
            val = afe.pget(doc, path, None, None, prov, name, "u", "ref")
            self.assertIsInstance(val, (int, float))
        self.assertTrue(all(r["tag"] == "PARAMS" for r in prov.rows))
        self.assertEqual(sum(1 for r in prov.rows if r["tag"] == "FALLBACK"), 0)
        self.assertEqual(FALLBACK_COUNT, 0)

    def test_real_params_values_match_yaml(self):
        doc = load_params()["analog_frontend"]
        hp = req(doc, "h_pad", "analog_frontend")
        self.assertEqual(req(hp, "r_series_ohm", "h_pad"), 4990.0)
        self.assertEqual(req(hp, "r_shunt_ohm", "h_pad"), 1100.0)
        self.assertEqual(req(doc, "adc_full_scale_vrms", "analog_frontend"), 2.0)
        self.assertEqual(req(doc, "max_line_input_dbu", "analog_frontend"), 24.0)


class TestPhantomHelpers(unittest.TestCase):
    def test_rc_time_round_trip(self):
        r, c, v0, vt = 100e3, 22e-6, 48.0, 1.0
        t = afe.rc_time(v0, vt, r, c)
        self.assertAlmostEqual(v0 * math.exp(-t / (r * c)), vt, delta=1e-9)

    def test_rc_time_ratio(self):
        t1 = afe.rc_time(48.0, 1.0, 1e5, 22e-6)
        t01 = afe.rc_time(48.0, 0.1, 1e5, 22e-6)
        self.assertAlmostEqual(t01 / t1, math.log(480.0) / math.log(48.0), places=9)

    def test_phantom_rows_structure(self):
        doc = load_params()["analog_frontend"]
        ph = req(doc, "phantom_48v", "analog_frontend")
        P = {"feed_r": req(ph, "feed_resistor_ohm", "phantom_48v"),
             "c_block_list": [10.0, 22.0, 47.0],
             "c_cable_nf": 10.0,
             "r_mic_list": [2000.0, 3300.0, 10000.0],
             "bleed_list": [10e3, 100e3],
             "r_switched": 2200.0}
        rows = afe.phantom_rows(P, 298.15)
        self.assertTrue(rows)
        for r in rows:
            self.assertGreater(r["t01_s"], r["t1_s"])
            self.assertIn(r["scenario"], ("S1 rail-collapse via feed",
                                          "S3 mic present (K_48V open)",
                                          "S2 CM bleed, no mic",
                                          "S4 switched bleed (discharge only)"))


class TestSmokeRun(unittest.TestCase):
    def _run(self, extra):
        return subprocess.run([sys.executable, str(SCRIPT_PATH)] + extra,
                              cwd=str(ROOT), capture_output=True, text=True,
                              timeout=60)

    def test_self_test_pass(self):
        proc = self._run(["--self-test"])
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("AFE_NOISE_BUDGET: PASS", proc.stdout)
        self.assertIn("[SELF-TEST]", proc.stdout)
        self.assertNotIn("AFE_NOISE_BUDGET: FAIL", proc.stdout)

    def test_full_report_sections(self):
        proc = self._run([])
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        for section in ("[1] CONSTANT PROVENANCE",
                        "[2] THERMAL BUILDING BLOCKS",
                        "[3] MIC MODE",
                        "[4] LINE MODE",
                        "[5] +48 V PHANTOM DISCHARGE SCREENING",
                        "[6] ADC DIGITAL HEADROOM",
                        "[7] VERIFY_DATASHEET ITEMS"):
            self.assertIn(section, proc.stdout)
        self.assertIn("Done.", proc.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
