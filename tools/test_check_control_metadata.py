#!/usr/bin/env python3
"""Stdlib unittest regression coverage for tools/check_control_metadata.py (GAP-13 / ECO-002).

All mutations run on copy.deepcopy() of the loaded document; no repository file is
ever written. Requires stdlib + pyyaml only (Python 3.12+).
"""
from __future__ import annotations

import contextlib
import copy
import io
import subprocess
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import check_control_metadata as ccm  # noqa: E402

# ASSUMPTION: 60 s subprocess ceiling is generous; a normal CLI run takes ~1-2 s.
CLI_TIMEOUT_S = 60


def _load_baseline():
    ctx = ccm.build_context()
    doc = ccm._load("params/control_metadata.yaml")
    return doc, ctx


class HelperTests(unittest.TestCase):
    def test_is_num_accepts_int_and_float(self):
        for x in (0, -3, 42, 0.0, -8.5, 1e6):
            self.assertTrue(ccm._is_num(x), repr(x))

    def test_is_num_rejects_bool_str_none(self):
        for x in (True, False, "1", "0.5", "", None, [1], {"a": 1}):
            self.assertFalse(ccm._is_num(x), repr(x))

    def test_on_grid_exact(self):
        self.assertTrue(ccm._on_grid(0.0, 0.0, 0.5))
        self.assertTrue(ccm._on_grid(1.5, 0.0, 0.5))
        self.assertTrue(ccm._on_grid(-8.0, -8.0, 3.0))
        self.assertTrue(ccm._on_grid(1.0, -8.0, 3.0))  # -8 + 3*3

    def test_on_grid_near_tolerance(self):
        # ASSUMPTION: 1e-9 perturbation is well inside the checker's 1e-6 grid tolerance.
        self.assertTrue(ccm._on_grid(1.0 + 1e-9, 0.0, 0.5))
        self.assertTrue(ccm._on_grid(1.0 - 1e-9, 0.0, 0.5))

    def test_on_grid_off_grid_rejected(self):
        self.assertFalse(ccm._on_grid(0.25, 0.0, 0.5))
        self.assertFalse(ccm._on_grid(0.1, 0.0, 0.3))
        self.assertFalse(ccm._on_grid(2.0, -8.0, 3.0))

    def test_walk_status_accepts_valid_statuses(self):
        gaps = {"GAP-05", "GAP-06"}
        for st in ("LOCKED", "PENDING_MEASUREMENT", "VALIDATED"):
            errors = []
            ccm._walk_status({"status": st}, "root", errors, gaps)
            self.assertEqual(errors, [], st)
        errors = []
        ccm._walk_status({"status": "PENDING_DECISION", "gap": "GAP-05"},
                         "root", errors, gaps)
        self.assertEqual(errors, [])

    def test_walk_status_rejects_invalid_status(self):
        errors = []
        ccm._walk_status({"status": "APPROVED"}, "root", errors, set())
        self.assertEqual(len(errors), 1)
        self.assertIn("invalid status", errors[0])

    def test_walk_status_pending_decision_requires_gap(self):
        errors = []
        ccm._walk_status({"status": "PENDING_DECISION"}, "root", errors, {"GAP-05"})
        self.assertEqual(len(errors), 1)
        self.assertIn("must reference a GAP-XX", errors[0])

    def test_walk_status_rejects_malformed_gap(self):
        for g in ("GAP-5", "gap-05", "GAP-005", "ECO-002", 5):
            errors = []
            ccm._walk_status({"status": "PENDING_DECISION", "gap": g},
                             "root", errors, {"GAP-05"})
            self.assertEqual(len(errors), 1, repr(g))
            self.assertIn("must reference a GAP-XX", errors[0])

    def test_walk_status_rejects_gap_absent_from_backlog(self):
        errors = []
        ccm._walk_status({"status": "PENDING_DECISION", "gap": "GAP-99"},
                         "root", errors, {"GAP-05"})
        self.assertEqual(len(errors), 1)
        self.assertIn("not present in eco/BACKLOG.md", errors[0])

    def test_walk_status_traverses_nested_dicts_and_lists(self):
        obj = {"outer": {"items": [{"status": "BOGUS"},
                                   {"status": "PENDING_DECISION"}]}}
        errors = []
        ccm._walk_status(obj, "root", errors, set())
        self.assertEqual(len(errors), 2)
        self.assertIn("root.outer.items[0]", errors[0])
        self.assertIn("root.outer.items[1]", errors[1])


class FindTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.doc, _ = _load_baseline()

    def test_find_parameter(self):
        self.assertIs(ccm._find(self.doc, "comp.ratio"),
                      next(p for p in self.doc["control_metadata"]["parameters"]
                           if p["id"] == "comp.ratio"))

    def test_find_meter(self):
        self.assertEqual(ccm._find(self.doc, "meter.comp_gr")["kind"], "bar_downward")

    def test_find_ui_control(self):
        self.assertEqual(ccm._find(self.doc, "ui.send_select")["type"], "index")

    def test_find_unknown_id_raises_keyerror(self):
        with self.assertRaises(KeyError):
            ccm._find(self.doc, "no.such.parameter")


class BaselineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.doc, cls.ctx = _load_baseline()

    def test_build_context_loads_all_contracts_and_params(self):
        self.assertEqual(set(self.ctx["contracts"]),
                         {"biquad_cascade", "compressor", "halfband_fir",
                          "tdm_crossbar_router", "pcie_insert_wrapper"})
        for name, contract in self.ctx["contracts"].items():
            self.assertIsInstance(contract, dict, name)
            self.assertTrue(contract, name)
        for key in ("afe", "sys", "fpga"):
            self.assertIsInstance(self.ctx[key], dict, key)
            self.assertTrue(self.ctx[key], key)
        self.assertTrue(self.ctx["gaps"])
        self.assertTrue(all(ccm.GAP_RE.match(g) for g in self.ctx["gaps"]))

    def test_validate_real_file_passes(self):
        summary = ccm.validate(self.doc, self.ctx)
        self.assertIn("CONTROL_METADATA OK", summary)

    def test_self_test_returns_zero(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = ccm.self_test(self.doc, self.ctx)
        self.assertEqual(rc, 0)
        self.assertIn("CONTROL_METADATA SELF-TEST OK:", buf.getvalue())


class MutationTests(unittest.TestCase):
    """Each mutation must be rejected; mutants never touch files on disk."""

    @classmethod
    def setUpClass(cls):
        cls.doc, cls.ctx = _load_baseline()

    def assert_rejected(self, mutate, needle=None):
        mutant = copy.deepcopy(self.doc)
        mutate(mutant)
        with self.assertRaises(ccm.ValidationError) as caught:
            ccm.validate(mutant, self.ctx)
        if needle is not None:
            self.assertIn(needle, str(caught.exception))
        return str(caught.exception)

    def cm(self, d):
        return d["control_metadata"]

    def p(self, d, pid):
        return ccm._find(d, pid)

    # ---- schema integrity
    def test_missing_required_section(self):
        self.assert_rejected(lambda d: self.cm(d).pop("non_user_facing"),
                             "missing section: non_user_facing")

    def test_incomplete_eco002_item_map(self):
        self.assert_rejected(lambda d: self.cm(d)["eco002_item_map"].pop(10),
                             "eco002_item_map")

    def test_missing_curve_definition(self):
        self.assert_rejected(lambda d: self.cm(d)["curves"].pop("log"),
                             "curves registry")

    def test_unit_missing_suffix(self):
        self.assert_rejected(lambda d: self.cm(d)["units"]["db"].pop("suffix"),
                             "units.db needs suffix + decimals")

    def test_unit_missing_decimals(self):
        self.assert_rejected(lambda d: self.cm(d)["units"]["hz"].pop("decimals"),
                             "units.hz needs suffix + decimals")

    # ---- item 1: ID registry
    def test_num_id_out_of_range(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("num_id", 2 ** 16),
            "num_id")

    def test_num_id_reserved(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("num_id", 0), "num_id")

    def test_num_id_bool_rejected(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("num_id", True), "num_id")

    def test_unallowed_id_placeholder(self):
        self.assert_rejected(
            lambda d: self.p(d, "route.send_tap").__setitem__(
                "id", "route.send_tap{bogus}"),
            "unallowed ID placeholder")

    def test_allocation_not_append_only(self):
        self.assert_rejected(
            lambda d: self.cm(d)["id_policy"].__setitem__("allocation", "reuse_ok"),
            "append_only")

    # ---- parameter schema branches
    def test_name_short_empty(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("name_short", ""),
            "name_short")

    def test_name_short_over_limit(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.knee_db").__setitem__("name_short", "KneeWidth9"),
            "name_short")

    def test_bad_type(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("type", "widget"),
            "bad type")

    def test_bad_curve(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.threshold_db").__setitem__("curve", "exp"),
            "bad curve")

    def test_bad_unit(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("unit", "furlong"),
            "not in units registry")

    def test_bad_processing_location(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("processing_location", "cloud"),
            "unknown processing_location")

    def test_bad_scope(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("scope", ["bogus_scope"]),
            "bad scope list")

    def test_empty_scope(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio").__setitem__("scope", []),
            "bad scope list")

    def test_dsp_prefix_without_fpga_badge(self):
        self.assert_rejected(
            lambda d: self.p(d, "eq.bypass").__setitem__("processing_location", "host_pcie"),
            "must carry the fpga badge")

    def test_enum_duplicate_values(self):
        self.assert_rejected(
            lambda d: self.p(d, "in.pad").__setitem__("values", ["pad_out", "pad_out"]),
            "unique strings")

    def test_enum_label_mismatch(self):
        self.assert_rejected(
            lambda d: self.p(d, "in.pad")["labels"].pop("pad_in"),
            "labels must cover every enum value")

    def test_bool_non_bool_default(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.bypass").__setitem__("default", 1),
            "YAML boolean")

    def test_action_non_null_default(self):
        self.assert_rejected(
            lambda d: self.p(d, "insert.ping").__setitem__("default", "ping"),
            "null default")

    def test_routing_id_bad_domain_ref(self):
        self.assert_rejected(
            lambda d: self.p(d, "route.src_id").__setitem__("domain_ref", "naming.other"),
            "routing_id needs domain_ref")

    def test_routing_id_non_null_default(self):
        self.assert_rejected(
            lambda d: self.p(d, "route.dst_id").__setitem__("default", "A:In 1"),
            "routing_id needs domain_ref")

    def test_index_non_int_min(self):
        self.assert_rejected(
            lambda d: self.p(d, "ui.eq_band_select").__setitem__("min", 1.0),
            "index needs int")

    def test_index_step_not_one(self):
        self.assert_rejected(
            lambda d: self.p(d, "ui.send_select").__setitem__("step", 2),
            "index needs int")

    def test_number_pending_decision_all_null_allowed(self):
        p = copy.deepcopy(ccm._find(self.doc, "in.digital_trim_db"))
        self.assertEqual(p["status"], "PENDING_DECISION")
        self.assertIsNone(p["min"])
        self.assertIsNone(p["max"])
        self.assertIsNone(p["default"])
        errors = []
        ccm._check_param(p, self.doc["control_metadata"], errors)
        self.assertEqual(errors, [])

    def test_number_default_outside_range(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.makeup_db").__setitem__("default", -1.0),
            "outside")

    def test_linear_step_not_positive(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.threshold_db").__setitem__("step", 0),
            "step > 0")

    def test_linear_default_off_grid(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.makeup_db").__setitem__("default", 0.25),
            "step grid")

    def test_linear_max_off_grid(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.knee_db").__setitem__("max", 23.5),
            "step grid")

    def test_log_with_linear_step(self):
        self.assert_rejected(
            lambda d: self.p(d, "eq.band{band}.q").__setitem__("step", 0.1),
            "must not set a linear step")

    def test_log_missing_detents(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.attack_ms").pop("detents_per_decade"),
            "detents_per_octave/decade")

    def test_stepped_unsorted(self):
        def mutate(d):
            steps = self.p(d, "comp.ratio")["steps"]
            steps[1], steps[2] = steps[2], steps[1]
        self.assert_rejected(mutate, "strictly increasing")

    def test_stepped_missing_endpoint(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.ratio")["steps"].__setitem__(-1, 60.0),
            "span [min,max]")

    def test_stepped_missing_default(self):
        def mutate(d):
            steps = self.p(d, "comp.ratio")["steps"]
            steps.remove(2.0)
        self.assert_rejected(mutate, "contain default")

    # ---- item 7: meters
    def test_meter_bad_kind(self):
        self.assert_rejected(
            lambda d: self.p(d, "meter.comp_gr").__setitem__("kind", "gauge"),
            "bad meter kind")

    def test_meter_unknown_unit(self):
        self.assert_rejected(
            lambda d: self.p(d, "meter.channel_level").__setitem__("unit", "vu"),
            "unit not in registry")

    def test_meter_name_short_too_long(self):
        self.assert_rejected(
            lambda d: self.p(d, "meter.sat_flag").__setitem__("name_short", "CLIPFLAG9"),
            "name_short too long")

    def test_meter_ballistics_not_display_only(self):
        self.assert_rejected(
            lambda d: self.p(d, "meter.channel_level")["ballistics"].__setitem__(
                "scope", "dsp"),
            "display_only")

    def test_sat_flag_unknown_source(self):
        self.assert_rejected(
            lambda d: self.p(d, "meter.sat_flag")["sources"].append("mystery_module"),
            "sat_flag source")

    def test_afe_state_bad_states_ref(self):
        self.assert_rejected(
            lambda d: self.p(d, "meter.afe_state").__setitem__("states_ref", "afe.other"),
            "afe.afe_sequence")

    # ---- items 4/5: frozen contract cross-checks
    def test_comp_detector_mode_order_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "comp.detector_mode").__setitem__("values", ["rms", "peak"]),
            "detector_mode values")

    def test_eq_type_enum_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "eq.band{band}.type")["values"].append("notch"),
            "EQ type enum")

    def test_eq_f0_max_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "eq.band{band}.f0_hz").__setitem__("max", 25000.0),
            "EQ f0 range")

    def test_eq_q_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "eq.band{band}.q").__setitem__("max", 12.0),
            "EQ Q range")

    def test_eq_gain_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "eq.band{band}.gain_db").__setitem__("min", -20.0),
            "EQ gain range")

    def test_crosspoint_default_non_zero(self):
        self.assert_rejected(
            lambda d: self.p(d, "route.crosspoint_gain_db").__setitem__("default", 0.5),
            "default must be unity")

    def test_crosspoint_min_not_mute(self):
        self.assert_rejected(
            lambda d: self.p(d, "route.crosspoint_gain_db").__setitem__("min", -60.0),
            "exact mute word 0")

    def test_delay_max_samples_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "delay.manual_samples").__setitem__("max", 2048),
            "0..1024 samples")

    def test_delay_max_ms_display_drift(self):
        self.assert_rejected(
            lambda d: self.p(d, "delay.manual_samples")["max_ms_display"].__setitem__(
                48000, 21.4),
            "max_ms_display")

    def test_pcie_wrapper_constant_drift(self):
        self.assert_rejected(
            lambda d: self.cm(d)["non_user_facing"]["pcie_insert_wrapper"].__setitem__(
                "dma_block_samples", 16),
            "pcie_insert_wrapper.dma_block_samples")

    def test_preamp_bypass_not_confirmed_absent(self):
        self.assert_rejected(
            lambda d: self.cm(d)["absent_controls"]["preamp_bypass"].__setitem__(
                "confirmed_absent", False),
            "confirmed absent")

    # ---- item 8: analog front-end
    def test_mode_interlock_pad_in_with_phantom_on(self):
        self.assert_rejected(
            lambda d: self.p(d, "in.mode")["mode_map"]["line"].__setitem__(
                "phantom_48v", "on"),
            "K_LINE=1 => K_48V=0 interlock")

    # ---- item 9: naming
    def test_naming_domain_count_drift(self):
        self.assert_rejected(
            lambda d: self.cm(d)["naming"]["domains"]["adc"].__setitem__("count", 17),
            "naming.domains.adc count")

    def test_palette_bad_hex(self):
        self.assert_rejected(
            lambda d: self.cm(d)["naming"]["color_palette"].__setitem__("red", "#ff3b30"),
            "RGB888 #RRGGBB")

    def test_default_label_non_ascii(self):
        self.assert_rejected(
            lambda d: self.cm(d)["naming"]["domains"]["main"].__setitem__(
                "label", "{unit}:Ma\u00efn"),
            "non-ASCII")

    # ---- item 1: scope instance counts
    def test_scope_count_drift(self):
        self.assert_rejected(
            lambda d: self.cm(d)["id_policy"]["scopes"]["mix_bus"].__setitem__("count", 31),
            "id_policy.scopes.mix_bus count")

    # ---- item 6: encoder surface
    def test_encoder_total_wrong(self):
        self.assert_rejected(
            lambda d: self.cm(d)["encoder_surface"].__setitem__("encoders_total", 33),
            "32 = strips_visible x encoders_per_strip")

    def test_page_slot_count_wrong(self):
        self.assert_rejected(
            lambda d: self.cm(d)["encoder_surface"]["pages"]["comp_main"]["slots"].pop(),
            "must fill 4 slots")

    def test_bad_slot_fallback(self):
        self.assert_rejected(
            lambda d: self.cm(d)["encoder_surface"]["pages"]["input"][
                "slot_fallbacks"].__setitem__("in.input_select", "no.such.id"),
            "bad slot fallback")

    def test_eq_band_plan_count_drift(self):
        self.assert_rejected(
            lambda d: self.cm(d)["encoder_surface"]["eq_band_plan"]["mix_bus"].__setitem__(
                "band_count", 5),
            "eq_band_plan.mix_bus band_count")

    # ---- item 10: badges
    def test_host_pcie_status_drift(self):
        self.assert_rejected(
            lambda d: self.cm(d)["processing_location"]["host_pcie"].__setitem__(
                "status", "LOCKED"),
            "host_pcie badge must be PENDING_DECISION on GAP-11")

    def test_host_pcie_gap_drift(self):
        self.assert_rejected(
            lambda d: self.cm(d)["processing_location"]["host_pcie"].__setitem__(
                "gap", "GAP-05"),
            "host_pcie badge must be PENDING_DECISION on GAP-11")

    # ---- structural error handling
    def test_empty_doc_wraps_structure_error(self):
        with self.assertRaises(ccm.ValidationError) as caught:
            ccm.validate({}, self.ctx)
        self.assertIn("schema structure error", str(caught.exception))

    def test_non_dict_control_metadata_wraps_structure_error(self):
        with self.assertRaises(ccm.ValidationError) as caught:
            ccm.validate({"control_metadata": None}, self.ctx)
        self.assertIn("schema structure error", str(caught.exception))


class CliSmokeTests(unittest.TestCase):
    def _run(self, *extra):
        return subprocess.run(
            [sys.executable, str(REPO_ROOT / "tools" / "check_control_metadata.py"), *extra],
            cwd=str(REPO_ROOT), capture_output=True, text=True, timeout=CLI_TIMEOUT_S)

    def test_default_invocation_passes(self):
        proc = self._run()
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("CONTROL_METADATA OK", proc.stdout)

    def test_self_test_invocation_passes(self):
        proc = self._run("--self-test")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("CONTROL_METADATA OK", proc.stdout)
        self.assertIn("CONTROL_METADATA SELF-TEST OK:", proc.stdout)


if __name__ == "__main__":
    unittest.main()
