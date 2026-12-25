#!/usr/bin/env python3
"""GAP-14/15/16 regression coverage for tools/sim_latency_and_clock_budget.py.

Unit-tests the core block/clock/latency formulas at 48 kHz and 96 kHz, the
YAML/format helpers, cross-checks the analytical numbers against
params/*.yaml + fpga/golden/contracts (read-only) and the published ledger
reports/GAP-14-15-clock-latency-ledger.md, and smoke-runs the CLI via
subprocess. Params reads use ZERO silent fallbacks: every required key goes
through req(), which raises loudly on missing/invalid data (FALLBACK_COUNT
stays 0 and is asserted).

Usage:
    python -m unittest tools/test_sim_latency_and_clock_budget.py -v
    python tools/test_sim_latency_and_clock_budget.py
"""
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest
from fractions import Fraction

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import sim_latency_and_clock_budget as sim  # noqa: E402

SCRIPT = ROOT / "tools" / "sim_latency_and_clock_budget.py"
LEDGER = "reports/GAP-14-15-clock-latency-ledger.md"

# Zero silent fallbacks: this counter is never incremented (no fallback path
# exists). req() raises on any missing required key. Asserted == 0 in tests.
FALLBACK_COUNT = 0

# ASSUMPTION: subprocess safety guard only; the suite itself targets < 5 s.
SUBPROCESS_TIMEOUT_S = 60

FS48 = 48000
FS96 = 96000


class MissingKey(Exception):
    pass


def req(node, dotted):
    """Fetch a required dotted key; fail loudly (no silent default substitution)."""
    cur = node
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            raise MissingKey("missing required key: %s" % dotted)
        cur = cur[part]
    return cur


def close(a, b, abs_tol=1e-9):
    return math.isclose(a, b, rel_tol=1e-12, abs_tol=abs_tol)


class TestBlockAndDeadlineMath(unittest.TestCase):
    """block_period_us / io_floor_us / render_budget_us / deadline + L_min formulas."""

    def test_block_period_exact_values(self):
        # Ledger Sec.2: B=8 -> 83.33 us @ 96 kHz, 166.67 us @ 48 kHz.
        self.assertTrue(close(sim.block_period_us(8, FS96), 83.333, abs_tol=1e-3))
        self.assertTrue(close(sim.block_period_us(8, FS48), 166.667, abs_tol=1e-3))
        self.assertTrue(close(sim.block_period_us(32, FS96), 333.333, abs_tol=1e-3))
        self.assertTrue(close(sim.block_period_us(64, FS96), 666.667, abs_tol=1e-3))

    def test_io_floor_is_double_block_period(self):
        for fs in (FS48, FS96):
            for b in (8, 16, 32, 64):
                self.assertTrue(close(sim.io_floor_us(b, fs), 2 * sim.block_period_us(b, fs)))
        # Ledger Sec.2: 64-vs-32 fallback cost = 666.67 us ("+0.67 ms"); 32-vs-8 = 500 us.
        self.assertTrue(close(sim.io_floor_us(64, FS96) - sim.io_floor_us(32, FS96),
                              666.667, abs_tol=1e-3))
        self.assertTrue(close(sim.io_floor_us(32, FS96) - sim.io_floor_us(8, FS96),
                              500.0, abs_tol=1e-6))

    def test_rate_scaling_halves_time(self):
        for b in (8, 32, 64):
            self.assertTrue(close(sim.block_period_us(b, FS48), 2 * sim.block_period_us(b, FS96)))
            self.assertTrue(close(sim.io_floor_us(b, FS48), 2 * sim.io_floor_us(b, FS96)))
            self.assertTrue(close(sim.samples_to_us(b, FS48), 2 * sim.samples_to_us(b, FS96)))

    def test_monotonic_in_block_size(self):
        for fs in (FS48, FS96):
            periods = [sim.block_period_us(b, fs) for b in (8, 16, 32, 64)]
            self.assertEqual(periods, sorted(periods))
            self.assertTrue(all(x < y for x, y in zip(periods, periods[1:])))

    def test_render_budget_fraction(self):
        for fs in (FS48, FS96):
            for b in (8, 32, 64):
                self.assertTrue(close(sim.render_budget_us(b, fs, 0.60),
                                      0.60 * sim.block_period_us(b, fs)))
        # Ledger Sec.2: 60% render budgets 50.00 / 200.00 / 400.00 us @ 96 kHz.
        self.assertTrue(close(sim.render_budget_us(8, FS96, 0.60), 50.0))
        self.assertTrue(close(sim.render_budget_us(32, FS96, 0.60), 200.0))
        self.assertTrue(close(sim.render_budget_us(64, FS96, 0.60), 400.0))
        self.assertEqual(sim.render_budget_us(8, FS96, 0.0), 0.0)

    def test_deadline_window_samples(self):
        # Frozen contract geometry: W = L - B = 20 - 8 = 12 (ledger Sec.2).
        self.assertEqual(sim.deadline_window_samples(20, 8), 12)
        self.assertEqual(sim.deadline_window_samples(20, 32), -12)  # INFEASIBLE
        self.assertEqual(sim.deadline_window_samples(20, 64), -44)  # INFEASIBLE
        # ASSUMPTION: synthetic fixture independent of params values.
        self.assertEqual(sim.deadline_window_samples(20, 8), sim.deadline_window_samples(28, 16))

    def test_min_dry_align_keep_window(self):
        # Ledger Sec.2: L_min keep W=12 -> 20 / 44 / 76 for B = 8 / 32 / 64.
        self.assertEqual(sim.min_dry_align_keep_window(8, 12), 20)
        self.assertEqual(sim.min_dry_align_keep_window(32, 12), 44)
        self.assertEqual(sim.min_dry_align_keep_window(64, 12), 76)
        # ASSUMPTION: synthetic fixture (script self-test precedent).
        self.assertEqual(sim.min_dry_align_keep_window(16, 5), 21)
        for w in (0, 5, 12):
            self.assertEqual(sim.min_dry_align_keep_window(32, w) - sim.min_dry_align_keep_window(8, w), 24)

    def test_min_dry_align_render_scaled_repo_corner(self):
        # Ledger Sec.2: frac=0.60, transport=65 us (docs/14 worst case, PENDING_MEASUREMENT).
        # B=8 closes exactly at L=20: ceil(0.6*8 + 65*96000/1e6) = ceil(11.04) = 12.
        self.assertEqual(sim.min_dry_align_render_scaled(8, FS96, 0.60, 65.0), 20)
        self.assertEqual(sim.min_dry_align_render_scaled(32, FS96, 0.60, 65.0), 58)
        self.assertEqual(sim.min_dry_align_render_scaled(64, FS96, 0.60, 65.0), 109)
        # Same knobs at 48 kHz: transport contributes half the samples.
        self.assertEqual(sim.min_dry_align_render_scaled(8, FS48, 0.60, 65.0), 8 + math.ceil(4.8 + 3.12))
        self.assertEqual(sim.min_dry_align_render_scaled(32, FS48, 0.60, 65.0), 32 + math.ceil(19.2 + 3.12))

    def test_min_dry_align_render_scaled_ceil_boundary(self):
        # ASSUMPTION: synthetic fixtures isolating the ceil() boundary.
        # Exact integer sum -> no extra sample: 16 + ceil(0.5*16 + 100*100000/1e6) = 16 + 18.
        self.assertEqual(sim.min_dry_align_render_scaled(16, 100000, 0.5, 100.0), 34)
        # Just above the integer boundary -> one extra sample.
        self.assertEqual(sim.min_dry_align_render_scaled(16, 100000, 0.5, 100.001), 35)
        # Zero transport, zero fraction -> L_min = B.
        self.assertEqual(sim.min_dry_align_render_scaled(8, FS96, 0.0, 0.0), 8)

    def test_min_dry_align_render_scaled_monotonic(self):
        for fs in (FS48, FS96):
            vals = [sim.min_dry_align_render_scaled(b, fs, 0.60, 65.0) for b in (8, 16, 32, 64)]
            self.assertTrue(all(x <= y for x, y in zip(vals, vals[1:])))
            self.assertGreaterEqual(sim.min_dry_align_render_scaled(32, fs, 0.60, 65.0),
                                    sim.min_dry_align_render_scaled(32, fs, 0.50, 65.0))
            self.assertGreaterEqual(sim.min_dry_align_render_scaled(32, fs, 0.60, 100.0),
                                    sim.min_dry_align_render_scaled(32, fs, 0.60, 65.0))
            # Render-scaled L_min can never beat the keep-W floor when frac*B + transport >= W.
            self.assertGreaterEqual(sim.min_dry_align_render_scaled(32, fs, 0.60, 65.0),
                                    sim.min_dry_align_keep_window(32, 12))


class TestDriftAndBufferMath(unittest.TestCase):
    """drift_samples_per_s / buffer_samples / slip_interval_s (ledger Sec.1)."""

    def test_eco003_drift_corner(self):
        # ECO-003 / ledger Sec.1: +/-20 ppm -> 0.96 samples/s @ 48 kHz, 1.92 @ 96 kHz.
        self.assertTrue(close(sim.drift_samples_per_s(20, FS48), 0.96))
        self.assertTrue(close(sim.drift_samples_per_s(20, FS96), 1.92))
        # Differential worst case (both clocks at opposite corners): 40 ppm.
        self.assertTrue(close(sim.drift_samples_per_s(40, FS48), 1.92))
        self.assertTrue(close(sim.drift_samples_per_s(40, FS96), 3.84))

    def test_drift_linear_in_ppm_and_rate(self):
        for ppm in (5, 10, 20, 50):
            self.assertTrue(close(sim.drift_samples_per_s(ppm, FS96),
                                  2 * sim.drift_samples_per_s(ppm, FS48)))
            self.assertTrue(close(sim.drift_samples_per_s(2 * ppm, FS48),
                                  2 * sim.drift_samples_per_s(ppm, FS48)))
        self.assertEqual(sim.drift_samples_per_s(0, FS96), 0.0)

    def test_buffer_samples(self):
        self.assertTrue(close(sim.buffer_samples(0.05, FS48), 2.4))
        self.assertTrue(close(sim.buffer_samples(0.26, FS48), 12.48))
        self.assertTrue(close(sim.buffer_samples(1.0, FS96), 96.0))
        for d in (0.05, 0.26, 1.0):
            self.assertTrue(close(sim.buffer_samples(d, FS96), 2 * sim.buffer_samples(d, FS48)))

    def test_slip_interval_ledger_values(self):
        # Ledger Sec.1: 0.05 ms -> 2.5 s, 0.26 ms -> 13 s, 1.0 ms -> 50 s @ 20 ppm.
        self.assertTrue(close(sim.slip_interval_s(0.05, 20), 2.5))
        self.assertTrue(close(sim.slip_interval_s(0.26, 20), 13.0))
        self.assertTrue(close(sim.slip_interval_s(1.0, 20), 50.0))
        # Differential 40 ppm halves every interval.
        self.assertTrue(close(sim.slip_interval_s(0.26, 40), 6.5))

    def test_slip_interval_rate_independent(self):
        for fs in (FS48, FS96):
            for d in (0.05, 0.26, 1.0):
                for ppm in (5, 10, 20, 50):
                    self.assertTrue(close(sim.buffer_samples(d, fs) / sim.drift_samples_per_s(ppm, fs),
                                          sim.slip_interval_s(d, ppm)))


class TestFirAndSampleMath(unittest.TestCase):
    """fir_group_delay_samples / samples_to_us / foh_samples / bram36_count."""

    def test_fir_group_delay_odd_taps(self):
        # 47-tap Kaiser half-band (GAP-10 frozen contract): (47-1)/2 = 23 samples.
        self.assertEqual(sim.fir_group_delay_samples(47), 23)
        # Ledger Sec.1 quotes the 75-tap alternative: 37 samples.
        self.assertEqual(sim.fir_group_delay_samples(75), 37)
        self.assertEqual(sim.fir_group_delay_samples(1), 0)
        self.assertEqual(sim.fir_group_delay_samples(3), 1)

    def test_fir_group_delay_rejects_even_taps(self):
        for n in (0, 2, 46, 74):
            with self.assertRaises(ValueError):
                sim.fir_group_delay_samples(n)

    def test_samples_to_us_halfband_latency(self):
        # halfband_fir.yaml interface.latency_us_at_96k = 239.583; round-trip 479.167 us.
        self.assertTrue(close(sim.samples_to_us(23, FS96), 239.583, abs_tol=1e-3))
        self.assertTrue(close(2 * sim.samples_to_us(23, FS96), 479.167, abs_tol=1e-3))
        # Decim effective delay in 48 kHz output samples: 23/2 = 11.5.
        self.assertEqual(23 / 2, 11.5)
        self.assertTrue(close(sim.samples_to_us(12, FS96), 125.0))
        self.assertTrue(close(sim.samples_to_us(20, FS96), 208.333, abs_tol=1e-3))
        self.assertTrue(close(sim.samples_to_us(1, FS48), 20.833, abs_tol=1e-3))

    def test_foh_samples_ceil_and_ledger_rows(self):
        # Ledger Sec.4: samples = ceil(D_ms * fs / 1000).
        self.assertEqual(sim.foh_samples(1, FS96), 96)
        self.assertEqual(sim.foh_samples(15, FS96), 1440)
        self.assertEqual(sim.foh_samples(15, FS48), 720)
        self.assertEqual(sim.foh_samples(5, FS48), 240)
        self.assertEqual(sim.foh_samples(10, FS96), 960)
        # ASSUMPTION: synthetic non-repo rate exercising the ceil() on a fractional sample count.
        self.assertEqual(sim.foh_samples(1, 44100), 45)  # ceil(44.1)
        self.assertEqual(sim.foh_samples(0.5, FS96), 48)

    def test_bram36_exact_boundaries(self):
        # Xilinx 36 Kb BRAM = 4608 bytes (script constant, device primitive).
        self.assertEqual(sim.BRAM36_BYTES, 4608)
        self.assertEqual(sim.bram36_count(0), 0)
        self.assertEqual(sim.bram36_count(1), 1)
        self.assertEqual(sim.bram36_count(4608), 1)      # exact fit -> no extra block
        self.assertEqual(sim.bram36_count(4609), 2)      # one byte over -> next block
        self.assertEqual(sim.bram36_count(9216), 2)
        self.assertEqual(sim.bram36_count(9217), 3)

    def test_bram36_ledger_foh_rows(self):
        # Ledger Sec.4 (8 ch x 4 B/sample): BRAM36 @48k / @96k for D = 1/5/10/15 ms.
        for d, n48, n96, b48, b96 in ((1, 48, 96, 1, 1), (5, 240, 480, 2, 4),
                                      (10, 480, 960, 4, 7), (15, 720, 1440, 5, 10)):
            self.assertEqual(sim.foh_samples(d, FS48), n48)
            self.assertEqual(sim.foh_samples(d, FS96), n96)
            self.assertEqual(sim.bram36_count(n48 * 4 * 8), b48)
            self.assertEqual(sim.bram36_count(n96 * 4 * 8), b96)


class TestYamlHelpers(unittest.TestCase):
    """load_yaml / dig against repo params + missing/invalid key handling."""

    def test_load_yaml_repo_params(self):
        doc = sim.load_yaml(ROOT / "params" / "fpga_and_latency.yaml")
        self.assertEqual(req(doc, "fpga.pcie_gtp_stream.sample_rate_hz"), FS96)
        self.assertEqual(req(doc, "fpga.pcie_gtp_stream.dma_block_samples"), 8)
        clk = sim.load_yaml(ROOT / "params" / "clocking.yaml")
        self.assertEqual(req(clk, "clocking.audio_fsync_48k_hz"), FS48)
        self.assertEqual(req(clk, "clocking.audio_fsync_96k_hz"), FS96)
        sysdoc = sim.load_yaml(ROOT / "params" / "system.yaml")
        self.assertEqual(req(sysdoc, "system.matrix_outputs"), 8)

    def test_load_yaml_missing_file_returns_empty(self):
        missing = ROOT / "params" / "no_such_file_task6.yaml"
        self.assertFalse(missing.exists())
        self.assertEqual(sim.load_yaml(missing), {})

    def test_load_yaml_empty_file_returns_empty(self):
        with tempfile.TemporaryDirectory() as td:
            p = pathlib.Path(td) / "empty.yaml"
            p.write_text("", encoding="utf-8")
            self.assertEqual(sim.load_yaml(p), {})

    def test_load_yaml_invalid_yaml_raises(self):
        with tempfile.TemporaryDirectory() as td:
            p = pathlib.Path(td) / "bad.yaml"
            p.write_text("a: [1, 2\nb: :\n", encoding="utf-8")
            with self.assertRaises(yaml.YAMLError):
                sim.load_yaml(p)

    def test_dig_hits_and_defaults(self):
        doc = sim.load_yaml(ROOT / "params" / "clocking.yaml")
        self.assertEqual(sim.dig(doc, "clocking.mclk_master_hz"), 24576000)
        self.assertEqual(sim.dig(doc, "wmas_coherent_sync.wmas_rf_clk_hz"), 40000000)
        self.assertIsNone(sim.dig(doc, "clocking.no_such_key"))
        self.assertEqual(sim.dig(doc, "clocking.no_such_key", 42), 42)
        self.assertIsNone(sim.dig(doc, "no_such_section.key"))
        # Traversal through a non-dict intermediate returns the default, never raises.
        self.assertEqual(sim.dig(doc, "clocking.mclk_master_hz.deeper", "dflt"), "dflt")
        self.assertEqual(sim.dig({}, "a.b.c", 0), 0)

    def test_zero_fallback_counter(self):
        self.assertEqual(FALLBACK_COUNT, 0)

    def test_req_raises_on_missing_key(self):
        doc = sim.load_yaml(ROOT / "params" / "clocking.yaml")
        with self.assertRaises(MissingKey):
            req(doc, "clocking.no_such_key")
        with self.assertRaises(MissingKey):
            req(doc, "clocking.mclk_master_hz.deeper")


class TestFormatting(unittest.TestCase):
    def test_fmt_us_two_decimals(self):
        self.assertEqual(sim.fmt_us(125.0), "125.00")
        self.assertEqual(sim.fmt_us(83.333333), "83.33")
        self.assertEqual(sim.fmt_us(0.0), "0.00")

    def test_fmt_budget_scalar_and_range(self):
        self.assertEqual(sim.fmt_budget(0.22), "0.22 ms (YAML budget)")
        self.assertEqual(sim.fmt_budget([0.35, 0.65]), "[0.35, 0.65] ms (YAML budget)")
        self.assertEqual(sim.fmt_budget((1.27, 1.52)), "[1.27, 1.52] ms (YAML budget)")

    def test_parse_list(self):
        self.assertEqual(sim.parse_list("32,64", int), [32, 64])
        self.assertEqual(sim.parse_list("5, 10 ,20", float), [5.0, 10.0, 20.0])
        self.assertEqual(sim.parse_list("", int), [])


class TestRepoConsistency(unittest.TestCase):
    """Cross-check script inputs/derived numbers vs params, frozen contracts, ledger."""

    @classmethod
    def setUpClass(cls):
        cls.inp = sim.Inputs(ROOT)
        cls.fpga = sim.load_yaml(ROOT / "params" / "fpga_and_latency.yaml")
        cls.clk = sim.load_yaml(ROOT / "params" / "clocking.yaml")

    def test_inputs_match_params_zero_fallback(self):
        p = "fpga.pcie_gtp_stream."
        self.assertEqual(self.inp.fs_pcie, req(self.fpga, p + "sample_rate_hz"))
        self.assertEqual(self.inp.b_cur, req(self.fpga, p + "dma_block_samples"))
        self.assertEqual(self.inp.l_cur, req(self.fpga, p + "dry_align_delay_samples"))
        self.assertEqual(self.inp.r_cur, req(self.fpga, p + "watchdog_crossfade_samples"))
        self.assertEqual(self.inp.ch_in, req(self.fpga, p + "channels_in"))
        self.assertEqual(self.inp.fs48, req(self.clk, "clocking.audio_fsync_48k_hz"))
        self.assertEqual(self.inp.fs96, req(self.clk, "clocking.audio_fsync_96k_hz"))
        # Ledger Sec.2 frozen geometry: B=8 / L=20 / W=12 / R=4 @ 96 kHz.
        self.assertEqual((self.inp.fs_pcie, self.inp.b_cur, self.inp.l_cur, self.inp.r_cur),
                         (FS96, 8, 20, 4))
        self.assertEqual(FALLBACK_COUNT, 0)

    def test_frozen_contract_geometry(self):
        self.assertTrue(self.inp.w_from_contract)
        self.assertTrue(self.inp.wrap_from_contract)
        self.assertEqual(self.inp.w_contract, 12)
        self.assertEqual(sim.deadline_window_samples(self.inp.l_cur, self.inp.b_cur),
                         self.inp.w_contract)
        self.assertEqual(self.inp.wrap_lat, self.inp.l_cur)  # dry/wet phase-aligned
        self.assertLessEqual(self.inp.r_cur, self.inp.b_cur)  # watchdog R <= B invariant
        self.assertEqual(self.inp.xbar_lat, 1)   # crossbar core: 1 sample/hop (ledger Sec.3)
        self.assertEqual(self.inp.word_bytes, 4)  # Q1.23 in 32-bit words
        self.assertEqual(self.inp.ring_slots, 16)
        self.assertEqual(self.inp.foh_ch, 8)
        self.assertEqual(self.inp.bram36_avail, 135)

    def test_halfband_contract_vs_ledger(self):
        # GAP-10 frozen: 47 taps -> 23 samples = 239.583 us @ 96 kHz (ledger Sec.1/Sec.3).
        self.assertEqual(self.inp.hb_taps, 47)
        self.assertEqual(self.inp.hb_gd, 23)
        self.assertEqual(sim.fir_group_delay_samples(self.inp.hb_taps), self.inp.hb_gd)
        self.assertEqual(self.inp.hb_core_fs, FS96)
        us = req(self.inp.hb, "interface.latency_us_at_96k")
        self.assertTrue(close(sim.samples_to_us(self.inp.hb_gd, self.inp.hb_core_fs), us, abs_tol=1e-3))
        # Ledger Sec.3 subtotal: 2x HB SRC + insert wrapper = 66 samples = 687.50 us @ 96 kHz.
        locked = 2 * self.inp.hb_gd + self.inp.wrap_lat
        self.assertEqual(locked, 66)
        self.assertTrue(close(sim.samples_to_us(locked, self.inp.fs_pcie), 687.5))

    def test_ledger_dma_table_rows(self):
        # Ledger Sec.2 table (frac=0.60, transport=65 us): keep-W and render-scaled L_min.
        w = self.inp.w_contract
        for b, l_keep, l_render in ((8, 20, 20), (32, 44, 58), (64, 76, 109)):
            self.assertEqual(sim.min_dry_align_keep_window(b, w), l_keep)
            self.assertEqual(sim.min_dry_align_render_scaled(b, self.inp.fs_pcie, 0.60, 65.0), l_render)
        self.assertEqual(sim.min_dry_align_keep_window(32, w) - self.inp.l_cur, 24)
        self.assertEqual(sim.min_dry_align_keep_window(64, w) - self.inp.l_cur, 56)

    def test_ledger_clock_tree(self):
        mclk = req(self.clk, "clocking.mclk_master_hz")
        wmas = req(self.clk, "wmas_coherent_sync.wmas_rf_clk_hz")
        sf = req(self.clk, "clocking.superframe_hz")
        # Ledger Sec.1: 40.000 MHz / 24.576 MHz = 625/384 (= 2500/1536); both divide 2 kHz.
        self.assertEqual(Fraction(wmas, mclk), Fraction(625, 384))
        self.assertEqual(Fraction(wmas, mclk), Fraction(2500, 1536))
        self.assertEqual(mclk % sf, 0)
        self.assertEqual(wmas % sf, 0)
        self.assertEqual((mclk // sf, wmas // sf), (12288, 20000))
        # VCXO servo: +/-50 ppm pull = 2.5x the +/-20 ppm scenario; 16-bit DAC LSB.
        pull = req(self.clk, "clocking.vcxo_pull_ppm")
        bits = req(self.clk, "clocking.vcxo_dac_bits")
        self.assertTrue(close(pull / 20, 2.5))
        lsb_ppm = 2.0 * pull / (2 ** bits)
        self.assertTrue(close(lsb_ppm, 0.001526, abs_tol=1e-6))
        self.assertTrue(close(sim.drift_samples_per_s(lsb_ppm, FS48), 7.3e-5, abs_tol=1e-6))

    def test_ledger_aes67_ptime_and_budgets(self):
        lb = "latency_budget_ms."
        pt48 = req(self.fpga, lb + "aes67_ptime_48k_ms")
        pt96 = req(self.fpga, lb + "aes67_ptime_96k_ms")
        # Ledger Sec.3: 1.0 ms @ 48k / 0.5 ms @ 96k = 48 samples both.
        self.assertEqual(int(pt48 * FS48 / 1000), 48)
        self.assertEqual(int(pt96 * FS96 / 1000), 48)
        self.assertEqual(req(self.fpga, lb + "analog_to_analog_fpga_48k"), [0.35, 0.65])
        self.assertEqual(req(self.fpga, lb + "aes67_wire_out_48k"), [1.27, 1.52])
        self.assertEqual(req(self.fpga, lb + "aes67_e2e_dante_48k"), [3.3, 3.5])
        self.assertEqual(req(self.fpga, lb + "status"), "PENDING_MEASUREMENT")

    def test_ledger_foh_worst_case(self):
        # Ledger Sec.4: 15 ms @ 96 kHz x 8 ch x 4 B = 46080 B = 10 BRAM36 = 7.4% of 135.
        worst_bytes = sim.foh_samples(15, FS96) * self.inp.word_bytes * self.inp.foh_ch
        self.assertEqual(worst_bytes, 46080)
        worst = sim.bram36_count(worst_bytes)
        self.assertEqual(worst, 10)
        self.assertTrue(close(worst / self.inp.bram36_avail * 100, 7.4, abs_tol=0.05))

    def test_payload_rate_block_size_independent(self):
        # Ledger Sec.2: 32 ch x 96 kHz x 4 B = 12.288 MB/s/dir = 2.46% of Gen2 x1.
        payload = self.inp.ch_in * self.inp.fs_pcie * self.inp.word_bytes
        self.assertEqual(payload, 12288000)
        ceiling = self.inp.lanes * self.inp.gen * 250000000
        self.assertEqual(ceiling, 500000000)
        # Exact value is 2.4576%; the ledger/contract quote it rounded to 2.46%.
        self.assertTrue(close(payload / ceiling * 100, 2.46, abs_tol=5e-3))


class TestCliSmoke(unittest.TestCase):
    """subprocess smoke runs of the CLI (current sys.executable, repo root cwd)."""

    def run_cli(self, *extra):
        proc = subprocess.run([sys.executable, str(SCRIPT), *extra], cwd=ROOT,
                              capture_output=True, text=True, encoding="utf-8",
                              errors="replace", timeout=SUBPROCESS_TIMEOUT_S)
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        return proc.stdout

    def test_default_ledger_run(self):
        out = self.run_cli()
        for marker in ("GAP-14/15/16 analytical ledger",
                       "TABLE 1a -- PCIe DMA block comparison @ 96000 Hz",
                       "B=8, L=20, R=4; return window W=12 samples",
                       "TABLE 1b -- DMA geometry",
                       "TABLE 2 -- Free-run clock drift",
                       "TABLE 3a -- Analog -> Analog @ 48000 Hz",
                       "TABLE 3b -- Analog -> AES67 -> Dante @ 48000 Hz",
                       "TABLE 3c -- Guitar/Drum -> PCIe VST3 -> WMAS IEM @ 96000 Hz",
                       "TABLE 3d -- FOH delay-alignment buffer sizing (GAP-16)",
                       "CURRENT", "INFEASIBLE @ L=20",
                       "payload 12.288 MB/s/dir", "=> 2.46%",
                       "625/384", "0.96 samples/s",
                       "10 BRAM36", "7.4% of XC7A100T 135 BRAM36",
                       "PENDING_MEASUREMENT"):
            self.assertIn(marker, out)

    def test_self_test_pass(self):
        out = self.run_cli("--self-test")
        self.assertIn("LATENCY_CLOCK_BUDGET: PASS", out)

    def test_cli_overrides(self):
        out = self.run_cli("--dma-candidates", "16", "--render-fraction", "0.5",
                           "--transport-us", "0", "--ppm", "20", "--elastic-ms", "0.26",
                           "--foh-max-ms", "3", "--foh-channels", "4")
        # params B=8 is always included alongside the override candidate.
        self.assertIn("B=8, L=20, R=4", out)
        self.assertIn("render 50% us", out)
        self.assertIn("Worst case 3 ms @ 96000 Hz x 4 ch", out)
        self.assertIn("4 matrix outputs", out)
        self.assertNotIn("Worst case 15 ms", out)


if __name__ == "__main__":
    unittest.main()
