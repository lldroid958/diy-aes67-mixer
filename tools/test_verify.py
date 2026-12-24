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
