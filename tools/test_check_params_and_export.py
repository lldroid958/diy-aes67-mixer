#!/usr/bin/env python3
"""Stdlib unit tests for tools/check_params.py and tools/export_json.py.

All mutation tests run against tempfile copies of params/*.yaml with
check_params.PARAMS / export_json.PARAMS / export_json.OUT patched via
unittest.mock; the real params/ directory and build/export/params.json are
never written.
"""
from __future__ import annotations

import contextlib
import io
import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from collections import Counter
from pathlib import Path
from unittest import mock

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import check_params  # noqa: E402
import export_json  # noqa: E402


def _load_yaml(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _stringify_keys(obj):
    # control_metadata.yaml uses integer keys (sample rates, band/item ids);
    # json.dump coerces dict keys to strings, so mirror that for comparison.
    if isinstance(obj, dict):
        return {str(k): _stringify_keys(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_stringify_keys(v) for v in obj]
    return obj


class TestCheckStatuses(unittest.TestCase):
    def test_counts_valid_statuses_recursively(self) -> None:
        doc = {
            "status": "LOCKED",
            "nested": {
                "status": "PENDING_DECISION",
                "gap": "GAP-07",
                "deeper": {"status": "VALIDATED"},
            },
            "other": {"status": "PENDING_MEASUREMENT"},
        }
        counts: Counter = Counter()
        check_params.check_statuses(doc, "root", counts)
        self.assertEqual(counts["LOCKED"], 1)
        self.assertEqual(counts["PENDING_DECISION"], 1)
        self.assertEqual(counts["PENDING_MEASUREMENT"], 1)
        self.assertEqual(counts["VALIDATED"], 1)
        self.assertEqual(sum(counts.values()), 4)

    def test_each_valid_status_accepted(self) -> None:
        for status in sorted(check_params.VALID_STATUSES):
            doc = {"status": status}
            if status == "PENDING_DECISION":
                doc["gap"] = "GAP-01"
            counts: Counter = Counter()
            check_params.check_statuses(doc, "root", counts)
            self.assertEqual(counts[status], 1)

    def test_invalid_status_raises(self) -> None:
        counts: Counter = Counter()
        with self.assertRaisesRegex(AssertionError, "Invalid status 'BOGUS'"):
            check_params.check_statuses({"status": "BOGUS"}, "root", counts)
        self.assertEqual(sum(counts.values()), 0)

    def test_pending_decision_without_gap_raises(self) -> None:
        counts: Counter = Counter()
        with self.assertRaisesRegex(AssertionError, "must reference a GAP-XX"):
            check_params.check_statuses(
                {"status": "PENDING_DECISION"}, "root", counts
            )

    def test_non_dict_entries_ignored(self) -> None:
        # Implementation only recurses into dict values: list entries (even
        # dicts with invalid statuses) and leaf scalars are never visited.
        doc = {
            "status": "LOCKED",
            "a_list": [{"status": "BOGUS"}, 1, "text", None],
            "a_scalar": 42,
            "a_string": "LOCKED",
            "a_none": None,
        }
        counts: Counter = Counter()
        check_params.check_statuses(doc, "root", counts)
        self.assertEqual(dict(counts), {"LOCKED": 1})

    def test_non_dict_root_is_noop(self) -> None:
        for obj in ([{"status": "BOGUS"}], "LOCKED", 7, None):
            counts: Counter = Counter()
            check_params.check_statuses(obj, "root", counts)
            self.assertEqual(sum(counts.values()), 0)


class TestCheckParamsLoad(unittest.TestCase):
    def test_load_roundtrip_from_patched_params_dir(self) -> None:
        doc = {"system": {"status": "LOCKED", "analog_inputs": 16}}
        with tempfile.TemporaryDirectory() as tmp:
            tmp_params = Path(tmp) / "params"
            tmp_params.mkdir()
            (tmp_params / "sample.yaml").write_text(
                yaml.safe_dump(doc), encoding="utf-8"
            )
            with mock.patch.object(check_params, "PARAMS", tmp_params):
                self.assertEqual(check_params.load("sample.yaml"), doc)

    def test_load_missing_file_fails_immediately(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            with mock.patch.object(check_params, "PARAMS", Path(tmp)):
                with self.assertRaises(FileNotFoundError):
                    check_params.load("missing.yaml")


class TestCheckParamsMain(unittest.TestCase):
    def test_main_on_real_repo_params(self) -> None:
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            rc = check_params.main()
        self.assertEqual(rc, 0)
        text = stdout.getvalue()
        self.assertIn("PARAMS OK:", text)
        self.assertIn("Status(", text)
        for status in sorted(check_params.VALID_STATUSES):
            self.assertIn(f"{status}=", text)

    def _assert_mutation_fails(
        self, filename: str, mutate, message: str | None = None
    ) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_params = Path(tmp) / "params"
            shutil.copytree(REPO_ROOT / "params", tmp_params)
            path = tmp_params / filename
            doc = _load_yaml(path)
            mutate(doc)
            path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
            with mock.patch.object(check_params, "PARAMS", tmp_params):
                with contextlib.redirect_stdout(io.StringIO()):
                    if message is None:
                        with self.assertRaises(AssertionError):
                            check_params.main()
                    else:
                        with self.assertRaisesRegex(AssertionError, re.escape(message)):
                            check_params.main()

    def test_analog_input_split_mismatch(self) -> None:
        self._assert_mutation_fails(
            "system.yaml",
            lambda d: d["system"].__setitem__("front_combo_jacks", 13),
            "Analog input split mismatch",
        )

    def test_analog_output_split_mismatch(self) -> None:
        self._assert_mutation_fails(
            "system.yaml",
            lambda d: d["system"].__setitem__("rear_xlr_outputs", 9),
            "Analog output split mismatch",
        )

    def test_mclk_not_divisible_by_superframe(self) -> None:
        self._assert_mutation_fails(
            "clocking.yaml",
            lambda d: d["clocking"].__setitem__("mclk_master_hz", 24576001),
            "MCLK not divisible",
        )

    def test_wmas_rf_clk_not_divisible_by_superframe(self) -> None:
        self._assert_mutation_fails(
            "clocking.yaml",
            lambda d: d["wmas_coherent_sync"].__setitem__("wmas_rf_clk_hz", 40000001),
            "WMAS 40 MHz not divisible",
        )

    def test_fabric_clk_48k_relationship(self) -> None:
        self._assert_mutation_fails(
            "clocking.yaml",
            lambda d: d["clocking"].__setitem__("fpga_dsp_clk_48k_hz", 98304001),
            "98.304 MHz != 4 * 24.576 MHz",
        )

    def test_fabric_clk_96k_relationship(self) -> None:
        self._assert_mutation_fails(
            "clocking.yaml",
            lambda d: d["clocking"].__setitem__("fpga_dsp_clk_96k_hz", 147456001),
            "147.456 MHz != 1536 * 96 kHz",
        )

    def test_h_pad_z_in_below_bridging_minimum(self) -> None:
        # 2*1000 + 1100 = 3100 Ohm < 10000 Ohm minimum.
        self._assert_mutation_fails(
            "analog_frontend.yaml",
            lambda d: d["analog_frontend"]["h_pad"].__setitem__("r_series_ohm", 1000.0),
            "H-pad Z_in",
        )

    def test_h_pad_attenuation_drift(self) -> None:
        # rp=1200 keeps Z_in=11180 >= 10000 but atten ~ -19.39 dB,
        # drifting ~0.61 dB from the -20 dB target (>= 0.25 dB tolerance).
        self._assert_mutation_fails(
            "analog_frontend.yaml",
            lambda d: d["analog_frontend"]["h_pad"].__setitem__("r_shunt_ohm", 1200.0),
            "H-pad atten",
        )

    def test_that6263_headroom_clipping(self) -> None:
        # 40 dBu + (~-20.06 dB pad) ~= +19.9 dBu >= 16.5 dBu max input.
        self._assert_mutation_fails(
            "analog_frontend.yaml",
            lambda d: d["analog_frontend"].__setitem__("max_line_input_dbu", 40.0),
            "THAT6263 clips",
        )

    def test_bank35_pin_budget_exceeded(self) -> None:
        # 10 + 5 + 5 + 100 = 120 pins > 50 ios_per_bank.
        self._assert_mutation_fails(
            "fpga_and_latency.yaml",
            lambda d: d["fpga"]["bank35_budget"].__setitem__("clocks_mgmt_misc_max_pins", 100),
            "Bank 35 pins",
        )

    def test_dsp48e1_headroom_at_half_limit(self) -> None:
        # 120 == 240 * 0.5: strict < must reject the boundary.
        self._assert_mutation_fails(
            "fpga_and_latency.yaml",
            lambda d: d["fpga"]["xc7a100t_116ch_96k_est"].__setitem__("dsp48e1_max", 120),
        )

    def test_bram36_headroom_above_half_limit(self) -> None:
        # 68 > 135 * 0.5 = 67.5.
        self._assert_mutation_fails(
            "fpga_and_latency.yaml",
            lambda d: d["fpga"]["xc7a100t_116ch_96k_est"].__setitem__("bram36", 68),
        )

    def test_luts_headroom_at_half_limit(self) -> None:
        # 31700 == 63400 * 0.5: strict < must reject the boundary.
        self._assert_mutation_fails(
            "fpga_and_latency.yaml",
            lambda d: d["fpga"]["xc7a100t_116ch_96k_est"].__setitem__("luts", 31700),
        )


class TestExportJson(unittest.TestCase):
    def test_export_real_params_to_temp_out(self) -> None:
        raw = {
            p.stem: _load_yaml(p)
            for p in sorted((REPO_ROOT / "params").glob("*.yaml"))
        }
        self.assertGreater(len(raw), 0)
        expected = {stem: _stringify_keys(doc) for stem, doc in raw.items()}
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            # Nested, non-existent parents exercise mkdir(parents=True).
            tmp_out = tmp_root / "build" / "export" / "params.json"
            stdout = io.StringIO()
            with mock.patch.object(export_json, "ROOT", tmp_root), \
                    mock.patch.object(export_json, "OUT", tmp_out):
                with contextlib.redirect_stdout(stdout):
                    export_json.main()
            self.assertIn("Exported ", stdout.getvalue())
            self.assertTrue(tmp_out.is_file())
            data = json.loads(tmp_out.read_text(encoding="utf-8"))
            self.assertEqual(set(data), set(expected))
            for stem, doc in expected.items():
                self.assertEqual(data[stem], doc)
            text = tmp_out.read_text(encoding="utf-8")
            # Serialize the raw docs: json.dump sorts integer keys numerically
            # before coercing them to strings (1, 2, ..., 10, not "1", "10", "2").
            self.assertEqual(text, json.dumps(raw, indent=2, sort_keys=True) + "\n")
            self.assertTrue(text.endswith("\n"))
            # Deterministic: a second run produces byte-identical output.
            with mock.patch.object(export_json, "ROOT", tmp_root), \
                    mock.patch.object(export_json, "OUT", tmp_out):
                with contextlib.redirect_stdout(io.StringIO()):
                    export_json.main()
            self.assertEqual(tmp_out.read_text(encoding="utf-8"), text)

    def test_export_synthetic_params_sorted_keys_no_extras(self) -> None:
        docs = {
            "zeta": {"z_key": 1, "nested": {"b": 2, "a": 1}},
            "alpha": {"a_key": [1, 2], "status": "LOCKED"},
        }
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            tmp_params = tmp_root / "params"
            tmp_params.mkdir()
            # Create zeta first so alphabetical ordering is not creation order.
            for stem in ("zeta", "alpha"):
                (tmp_params / f"{stem}.yaml").write_text(
                    yaml.safe_dump(docs[stem]), encoding="utf-8"
                )
            tmp_out = tmp_root / "deep" / "nested" / "params.json"
            stdout = io.StringIO()
            with mock.patch.object(export_json, "ROOT", tmp_root), \
                    mock.patch.object(export_json, "PARAMS", tmp_params), \
                    mock.patch.object(export_json, "OUT", tmp_out):
                with contextlib.redirect_stdout(stdout):
                    export_json.main()
            self.assertIn("Exported ", stdout.getvalue())
            text = tmp_out.read_text(encoding="utf-8")
            data = json.loads(text)
            self.assertEqual(list(data), ["alpha", "zeta"])
            self.assertEqual(data, docs)
            self.assertEqual(text, json.dumps(docs, indent=2, sort_keys=True) + "\n")


class TestCliSmoke(unittest.TestCase):
    def test_check_params_cli_exit_zero(self) -> None:
        proc = subprocess.run(
            [sys.executable, str(REPO_ROOT / "tools" / "check_params.py")],
            capture_output=True,
            text=True,
            timeout=30,  # ASSUMPTION: generous cap; normal run is well under 1 s.
            cwd=str(REPO_ROOT),
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("PARAMS OK", proc.stdout)


if __name__ == "__main__":
    unittest.main()
