import json
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import ci_plan
from verification_lib.manifest import validate, REGISTRY


class RegistryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plans = ci_plan.discover_rtl_targets(ROOT) + ci_plan.discover_formal_targets(ROOT)

    def test_missing_registration(self):
        for suite in ("rtl", "formal"):
            data = json.loads((ROOT / REGISTRY).read_text())
            data["targets"].remove(next(t for t in data["targets"] if t["type"] == suite))
            with patch.object(Path, "read_text", return_value=json.dumps(data)):
                with self.assertRaisesRegex(ValueError, "unregistered"):
                    validate(ROOT, self.plans)

    def test_stale_registration(self):
        original = Path.read_text
        for field in ("rtl", "type", "config", "related"):
            data = json.loads((ROOT / REGISTRY).read_text())
            data["targets"][0][field] = []
            def read(path, **kw):
                return json.dumps(data) if path == ROOT / REGISTRY else original(path, **kw)
            with patch.object(Path, "read_text", read), self.assertRaises(ValueError):
                validate(ROOT, self.plans)

    @patch("ci_plan.subprocess.run")
    def test_git_failure_runs_all(self, run):
        run.side_effect = subprocess.CalledProcessError(1, "git")
        plan = ci_plan.build_plan(ROOT, base_ref="main")
        self.assertTrue(plan["run_rtl"] and plan["run_formal"])
        self.assertEqual(run.call_count, 2)

    def test_registry_hashed(self):
        for plan in self.plans:
            self.assertIn(REGISTRY, plan.deps)


class PreflightTests(unittest.TestCase):
    def test_elaboration_cannot_drop_obligations(self):
        from verification_lib.preflight import property_counts
        import tempfile
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "properties.txt"
            path.write_text(r'parameter \FLAVOR "assume"')
            for task in ("bmc", "prove", "cover"):
                with self.assertRaises(ValueError):
                    property_counts(path, task)
            path.write_text(r'parameter \FLAVOR "assert"')
            self.assertEqual(property_counts(path, "bmc")["assert"], 1)
            with self.assertRaises(ValueError):
                property_counts(path, "cover")

    def test_conversion_blocked(self):
        from verification_lib.preflight import structural
        for cmd in ("setundef -undriven -anyseq", "opt; setundef -zero", "write_aiger x"):
            with self.assertRaises(ValueError):
                structural(["prep -top t", cmd])

    def test_undriven(self):
        import shutil
        import tempfile
        from verification_lib.preflight import structural
        if not shutil.which("yosys"):
            self.skipTest("needs Yosys")
        with tempfile.TemporaryDirectory() as work:
            for attr, expected in [("", False), ("(* anyseq *)", True)]:
                Path(work, "t.sv").write_text(
                    f"module t(output y); {attr} wire x; assign y=x; endmodule")
                cmd = structural(["read -formal t.sv", "prep -top t"])
                result = subprocess.run(["yosys", "-p", cmd], cwd=work,
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode == 0, expected, result.stderr)
                if not expected:
                    self.assertIn("no driver", result.stdout + result.stderr)


class StrengthTests(unittest.TestCase):
    def test_experiment_replaces_bmc_only(self):
        from experiment import experiment_config
        from verification_lib.manifest import section
        source = (ROOT / "fpga/sim/ptp_vcxo_pi_servo.sby").read_text()
        for engine in ("abc bmc3", "smtbmc --nomem z3"):
            config = experiment_config(source, engine)
            lines = [s for s in config.splitlines() if s and not s.startswith("#")]
            self.assertEqual(section(lines, "engines", "bmc"), [engine])
            self.assertEqual(section(lines, "engines", "cover"), ["smtbmc --nomem z3"])
            self.assertEqual(config.count("bmc: cutpoint w:p_prod w:i_prod"), 1)
        with self.assertRaises(ValueError):
            experiment_config(source.replace("bitwuzla", "abc"), "abc bmc3")

    def test_unreviewed_change(self):
        from verification_lib.strength import verify_strength
        with self.assertRaisesRegex(ValueError, "strength review"):
            verify_strength(ROOT, [])


class RunnerTests(unittest.TestCase):
    def test_missing_bridge_is_scoped_to_verilator(self):
        import tempfile
        from verification_lib.simulator import missing_verilator_bridge
        entries = json.loads((ROOT / REGISTRY).read_text())["targets"]
        with tempfile.TemporaryDirectory() as directory, patch("importlib.metadata.distribution") as dist:
            dist.return_value.locate_file.return_value = Path(directory)
            blocked = missing_verilator_bridge(ROOT, entries)
            self.assertIn("rtl:cascade", blocked)
            self.assertNotIn("rtl:channel_meter_and_hit_det", blocked)
            self.assertNotIn("formal:atomic_ctrl_regbank", blocked)
            Path(directory, "libcocotbvpi_verilator.so").touch()
            self.assertEqual(missing_verilator_bridge(ROOT, entries), [])

    def test_shards(self):
        from verification_lib.simulator import shards
        shards(ROOT)

    def test_status(self):
        from verification_lib.formal import status
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)
            self.assertEqual(status(path, 0), "ERROR")
            for value in ("PASS", "FAIL", "UNKNOWN", "TIMEOUT", "ERROR"):
                (path / "status").write_text(value + " 0 0")
                self.assertEqual(status(path, int(value != "PASS")), value)
            (path / "status").write_text("PASS")
            self.assertEqual(status(path, 1), "ERROR")

    def test_changed(self):
        result = ci_plan.build_plan(ROOT, changed_files=["fpga/sim/ptp_vcxo_pi_servo.sby"])
        self.assertEqual(result["rtl_matrix"]["include"], [])
        self.assertEqual([t["target"] for t in result["formal_matrix"]["include"]],
                         ["ptp_vcxo_pi_servo"])


class PerformanceTests(unittest.TestCase):
    def test_sustained(self):
        from verification_lib.regression import compare
        policy = dict(samples=3, warn_ratio=1.5, fail_ratio=3)
        self.assertEqual(compare([], 50, policy), "PENDING")
        self.assertEqual(compare([5, 5, 6], 20, policy), "WARN")
        self.assertEqual(compare([5, 5, 6, 20], 20, policy), "FAIL")
        self.assertEqual(compare([5, 5, 6, 20], 5, policy), "OK")

    def test_timeout(self):
        from verification_lib.metrics import execute
        import os
        import tempfile
        with tempfile.TemporaryFile() as stream:
            result = execute([sys.executable, "-c", "import time; time.sleep(30)"],
                             ROOT, stream, os.environ, 0.3)
        self.assertEqual(result["limit"], "wall time")
        self.assertGreater(result["peak_memory_mb"], 0)

class EvidenceTests(unittest.TestCase):
    def test_xml_freshness_and_failure(self):
        import tempfile
        from verification_lib.simulator import collect
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "build").mkdir()
            xml = root / "build/test.xml"
            recipe = "COCOTB_RESULTS_FILE=build/test.xml"
            with self.assertRaises(ValueError):
                collect(root, recipe, root)
            xml.write_text("<testsuite/>")
            with self.assertRaises(ValueError):
                collect(root, recipe, root)
            xml.write_text("<testsuite><testcase><error/></testcase></testsuite>")
            with self.assertRaises(ValueError):
                collect(root, recipe, root, {xml.resolve():xml.stat().st_mtime_ns})
            self.assertTrue(collect(root, recipe, root)[0]["failed"])
