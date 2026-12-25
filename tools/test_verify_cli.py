"""CLI regression tests for tools/verify.py main() (stdlib unittest only).

All file-writing commands run against a temporary ROOT so the real repo's
build/verification/run.json and build/verify/ are never touched. The plan,
simulator, subprocess, results.run and preflight.check layers are mocked;
results.save stays real so run.json contents are asserted end to end.
"""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import ci_plan
import verify

# ASSUMPTION: synthetic fixture targets; ids mirror real registry naming but
# the rows/plans below are self-contained and do not read the real registry.
FIXTURE_TARGETS = [
    ("rtl", "cascade", ("fpga/sim/targets/cascade.mk", "fpga/rtl/biquad_cascade_5band.sv")),
    ("rtl", "crossbar_a", ("fpga/sim/targets/crossbar_a.mk",)),
    ("rtl", "crossbar_b", ("fpga/sim/targets/crossbar_b.mk",)),
    ("rtl", "channel_meter_and_hit_det", ("fpga/sim/targets/channel_meter_and_hit_det.mk",)),
    ("formal", "halfband_fir", ("fpga/sim/halfband_fir.sby",)),
]
# ASSUMPTION: placeholder digests/revision for fixtures only (no real hashing).
FAKE_HASH = "0" * 16
FAKE_REVISION = "f" * 40


def fixture_rows():
    return [dict(id=f"{suite}:{name}", type=suite,
                 config=f"fpga/sim/targets/{name}.mk" if suite == "rtl"
                 else f"fpga/sim/{name}.sby")
            for suite, name, _ in FIXTURE_TARGETS]


def fixture_plan():
    plans = {suite: [] for suite in ("rtl", "formal")}
    for suite, name, deps in FIXTURE_TARGETS:
        plans[suite].append(ci_plan.TargetPlan(
            suite=suite, target=name, hash16=FAKE_HASH,
            cache_key=f"{suite}-{name}-{FAKE_HASH}",
            toolset="sim" if suite == "rtl" else "formal",
            gen_comp_luts=False, deps=deps))
    return {"rtl_targets": plans["rtl"], "formal_targets": plans["formal"]}


class VerifyCliTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        registry = self.root / ci_plan.REGISTRY
        registry.parent.mkdir(parents=True)
        self.rows = fixture_rows()
        registry.write_text(json.dumps({"targets": self.rows}), encoding="utf8")
        self.plan = fixture_plan()

        stack = contextlib.ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch("verify.ROOT", self.root))
        self.build_plan = stack.enter_context(
            patch("verify.ci_plan.build_plan", return_value=self.plan))
        self.simulator = stack.enter_context(patch("verify.simulator"))
        self.simulator.missing_verilator_bridge.return_value = []
        self.subprocess = stack.enter_context(patch("verify.subprocess"))
        self.subprocess.check_output.return_value = FAKE_REVISION + "\n"
        self.results_run = stack.enter_context(patch("verify.results.run"))
        self.preflight_check = stack.enter_context(patch("verify.preflight.check"))

    def run_cli(self, *argv):
        out, err = io.StringIO(), io.StringIO()
        with patch.object(sys, "argv", ["verify.py", *argv]), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                verify.main()
            except SystemExit as exc:
                code = exc.code
            else:
                code = 0
        return code, out.getvalue(), err.getvalue()

    def run_json(self):
        return json.loads((self.root / "build/verification/run.json").read_text(encoding="utf8"))

    def row(self, target_id):
        return next(e for e in self.rows if e["id"] == target_id)

    def skipped_record(self, root, entry, plan, out, level, seed):
        return dict(target=entry["id"], status="SKIPPED", tasks=[],
                    reason="quick level stops after preflight and unit tests")

    def test_validate_counts_match_plan(self):
        code, out, err = self.run_cli("validate")
        self.assertEqual(code, 0)
        self.assertEqual(err, "")
        self.assertEqual(out, f"rtl: {len(self.plan['rtl_targets'])} registered\n"
                              f"formal: {len(self.plan['formal_targets'])} registered\n")
        self.build_plan.assert_called_once_with(self.root)
        self.simulator.shards.assert_called_once_with(self.root)

    def test_list_prints_every_target(self):
        code, out, err = self.run_cli("list")
        self.assertEqual(code, 0)
        self.assertEqual(err, "")
        expected = [f"rtl:{t.target}" for t in self.plan["rtl_targets"]] + \
                   [f"formal:{t.target}" for t in self.plan["formal_targets"]]
        self.assertEqual(out.splitlines(), expected)

    def test_report_prints_saved_run_json(self):
        base = self.root / "build/verification"
        base.mkdir(parents=True)
        payload = dict(status="PASS", run="123", results=[])
        (base / "run.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf8")
        code, out, err = self.run_cli("report")
        self.assertEqual(code, 0)
        self.assertEqual(err, "")
        self.assertEqual(out, (base / "run.json").read_text(encoding="utf8") + "\n")
        self.simulator.shards.assert_not_called()

    def test_argument_validation_errors(self):
        cases = [
            ("check", "--level", "full", "--changed"),
            ("check", "--level", "full", "rtl:cascade"),
            ("check", "rtl:cascade", "--changed"),
            ("check", "--seed", "-1"),
            ("check", "--seed", "4294967296"),
            ("check", "rtl:does_not_exist"),
        ]
        for argv in cases:
            with self.subTest(argv=argv):
                code, out, err = self.run_cli(*argv)
                self.assertEqual(code, 2)
                self.assertIn("usage:", err)
                self.results_run.assert_not_called()

    def test_crossbar_alias_selects_only_crossbar_shards(self):
        self.results_run.side_effect = self.skipped_record
        code, out, err = self.run_cli("check", "--level", "quick", "rtl:crossbar")
        self.assertEqual(code, 0)
        selected = [call.args[1]["id"] for call in self.results_run.call_args_list]
        self.assertEqual(selected, ["rtl:crossbar_a", "rtl:crossbar_b"])
        summary = self.run_json()
        self.assertEqual(summary["status"], "QUICK_ONLY")
        self.assertEqual(summary["selected"], 2)
        self.assertEqual(summary["selection"], "rtl:crossbar")
        self.assertNotIn("rtl:crossbar_a", summary["excluded"])
        self.assertNotIn("rtl:crossbar_b", summary["excluded"])
        for unrelated in ("rtl:cascade", "rtl:channel_meter_and_hit_det", "formal:halfband_fir"):
            self.assertIn(unrelated, summary["excluded"])

    def test_preflight_checks_only_selected_target(self):
        code, out, err = self.run_cli("preflight", "rtl:cascade")
        self.assertEqual(code, 0)
        self.assertEqual(err, "")
        self.assertIn("preflight PASS rtl:cascade", out)
        self.preflight_check.assert_called_once_with(
            self.root, self.row("rtl:cascade"),
            self.root / "build/verify" / "rtl_cascade")
        self.results_run.assert_not_called()

    def test_quick_runs_unit_tests_and_records_quick_only(self):
        self.results_run.side_effect = self.skipped_record
        code, out, err = self.run_cli("check", "--level", "quick", "rtl:cascade")
        self.assertEqual(code, 0)
        self.subprocess.run.assert_called_once_with(
            [sys.executable, "-m", "unittest", "tools.test_ci_plan", "tools.test_verify"],
            cwd=self.root, check=True)
        self.simulator.missing_verilator_bridge.assert_not_called()
        summary = self.run_json()
        self.assertEqual(summary["status"], "QUICK_ONLY")
        self.assertEqual(summary["level"], "quick")
        self.assertEqual(summary["revision"], FAKE_REVISION)
        self.assertEqual([r["status"] for r in summary["results"]], ["SKIPPED"])
        self.assertEqual(summary["results"][0]["target"], "rtl:cascade")

    def test_standard_missing_bridge_single_target_errors(self):
        self.simulator.missing_verilator_bridge.return_value = ["rtl:cascade"]
        code, out, err = self.run_cli("check", "rtl:cascade")
        self.assertIsInstance(code, str)
        self.assertIn("rtl:cascade", code)
        summary = self.run_json()
        self.assertEqual(summary["status"], "ERROR")
        self.assertEqual([(r["target"], r["status"]) for r in summary["results"]],
                         [("rtl:cascade", "ERROR")])
        self.results_run.assert_not_called()

    def test_standard_missing_bridge_marks_unrelated_targets_skipped(self):
        self.simulator.missing_verilator_bridge.return_value = ["rtl:crossbar_a"]
        code, out, err = self.run_cli("check", "rtl:crossbar")
        self.assertIsInstance(code, str)
        self.assertIn("rtl:crossbar_a", code)
        summary = self.run_json()
        self.assertEqual(summary["status"], "ERROR")
        self.assertEqual({r["target"]: r["status"] for r in summary["results"]},
                         {"rtl:crossbar_a": "ERROR", "rtl:crossbar_b": "SKIPPED"})
        self.results_run.assert_not_called()

    def test_standard_pass_exits_zero(self):
        self.results_run.return_value = dict(target="rtl:cascade", status="PASS", tasks=[])
        code, out, err = self.run_cli("check", "rtl:cascade")
        self.assertEqual(code, 0)
        self.assertIn("standard rtl:cascade PASS", out)
        summary = self.run_json()
        self.assertEqual(summary["status"], "PASS")
        self.assertEqual(summary["results"][0]["status"], "PASS")

    def test_standard_fail_prints_evidence_and_exits_one(self):
        self.results_run.return_value = dict(
            target="rtl:cascade", status="FAIL",
            tasks=[dict(task="simulation", status="FAIL", limit=None)])
        code, out, err = self.run_cli("check", "rtl:cascade")
        self.assertEqual(code, 1)
        self.assertIn("Evidence", out)
        self.assertIn("simulation FAIL", out)
        summary = self.run_json()
        self.assertEqual(summary["status"], "UNSUCCESSFUL")
        self.assertEqual(summary["results"][0]["status"], "FAIL")

    def test_standard_performance_fail_exits_one(self):
        self.results_run.return_value = dict(
            target="rtl:cascade", status="PASS", performance="FAIL", tasks=[])
        code, out, err = self.run_cli("check", "rtl:cascade")
        self.assertEqual(code, 1)
        summary = self.run_json()
        self.assertEqual(summary["status"], "UNSUCCESSFUL")
        self.assertEqual(summary["results"][0]["status"], "PASS")

    def test_changed_without_affected_targets_skips(self):
        self.subprocess.check_output.side_effect = ["", "", FAKE_REVISION + "\n"]
        with patch("verify.ci_plan.detect_changed_files", return_value=["README.md"]) as detect:
            code, out, err = self.run_cli("check", "--changed")
        self.assertEqual(code, 0)
        detect.assert_called_once_with(self.root, "main")
        self.assertIn("no affected targets", out)
        summary = self.run_json()
        self.assertEqual(summary["status"], "SKIPPED")
        self.assertEqual(summary["reason"], "no affected targets")
        self.assertEqual(summary["selection"], "affected")
        self.assertEqual(summary["results"], [])
        self.results_run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
