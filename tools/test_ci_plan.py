#!/usr/bin/env python3
"""Stdlib unit tests for tools/ci_plan.py and CI workflow invariants."""
from __future__ import annotations

import re
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import ci_plan  # noqa: E402

try:
    import yaml  # type: ignore[import-untyped]
except ImportError:  # pragma: no cover - optional for YAML structural check
    yaml = None

_HEX16_RE = re.compile(r"^[0-9a-f]{16}$")


def _copy_plan_inputs(dst: Path) -> None:
    """Copy the minimal repo subset needed by ci_plan into a temp workspace."""
    for rel_dir in ("fpga/rtl", "fpga/sim", "fpga/golden", "params"):
        src_dir = REPO_ROOT / rel_dir
        if src_dir.exists():
            shutil.copytree(src_dir, dst / rel_dir)
    for rel_file in (".github/workflows/ci.yml", "tools/ci_plan.py"):
        src_file = REPO_ROOT / rel_file
        if src_file.exists():
            target = dst / rel_file
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src_file, target)


def _hash_map(targets: list[ci_plan.TargetPlan]) -> dict[str, str]:
    return {t.target: t.hash16 for t in targets}


class TestCIPlan(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.rtl_targets = ci_plan.discover_rtl_targets(REPO_ROOT)
        cls.formal_targets = ci_plan.discover_formal_targets(REPO_ROOT)
        cls.rtl_by_name = {t.target: t for t in cls.rtl_targets}
        cls.formal_by_name = {t.target: t for t in cls.formal_targets}

    def test_dynamic_target_discovery(self) -> None:
        expected_rtl = sorted(p.stem for p in (REPO_ROOT / "fpga/sim/targets").glob("*.mk"))
        expected_formal = sorted(p.stem for p in (REPO_ROOT / "fpga/sim").glob("*.sby"))

        self.assertGreaterEqual(len(expected_rtl), 10)
        self.assertGreaterEqual(len(expected_formal), 5)
        self.assertEqual([t.target for t in self.rtl_targets], expected_rtl)
        self.assertEqual([t.target for t in self.formal_targets], expected_formal)

    def test_hashes_determinism_and_existing_deps(self) -> None:
        rtl_again = ci_plan.discover_rtl_targets(REPO_ROOT)
        formal_again = ci_plan.discover_formal_targets(REPO_ROOT)

        self.assertEqual(_hash_map(self.rtl_targets), _hash_map(rtl_again))
        self.assertEqual(_hash_map(self.formal_targets), _hash_map(formal_again))

        for t in self.rtl_targets + self.formal_targets:
            self.assertRegex(t.hash16, _HEX16_RE)
            self.assertEqual(t.cache_key, f"{t.suite}-{t.target}-{t.hash16}")
            self.assertGreater(len(t.deps), 2)
            for dep in t.deps:
                self.assertTrue((REPO_ROOT / dep).is_file(), f"Missing dep {dep} for {t.target}")
                self.assertNotIn("\\", dep)

    def test_transitive_deps_on_real_targets(self) -> None:
        svf = self.rtl_by_name["svf"]
        self.assertIn("fpga/rtl/svf_tpt_band.sv", svf.deps)
        self.assertIn("fpga/golden/svf_tpt/svf_model.py", svf.deps)
        self.assertIn("fpga/golden/contracts/biquad_cascade.yaml", svf.deps)
        self.assertNotIn("fpga/sim/svf_tpt_band_formal.sv", svf.deps)
        self.assertNotIn("fpga/rtl/halfband_fir.sv", svf.deps)

        svf_formal = self.formal_by_name["svf_tpt_band"]
        self.assertIn("fpga/sim/svf_tpt_band_formal.sv", svf_formal.deps)

        pcie = self.rtl_by_name["pcie_insert"]
        self.assertIn("fpga/golden/pcie_insert/pcie_insert_model.py", pcie.deps)
        self.assertIn("fpga/golden/contracts/pcie_insert_wrapper.yaml", pcie.deps)

        for name in ("comp", "m3a_4ch", "m3a_32ch", "gate_b1_wrapper"):
            t = self.rtl_by_name[name]
            self.assertTrue(t.gen_comp_luts, f"{name} should set gen_comp_luts=True")
            self.assertIn("fpga/rtl/comp_luts.svh", t.deps)
            self.assertIn("fpga/sim/gen_comp_luts.py", t.deps)
            self.assertIn("fpga/golden/compressor/comp_model.py", t.deps)

        for name in ("compressor_core", "m3a_pilot_top"):
            t = self.formal_by_name[name]
            self.assertTrue(t.gen_comp_luts, f"{name} should set gen_comp_luts=True")
            self.assertIn("fpga/rtl/comp_luts.svh", t.deps)
            self.assertIn("fpga/sim/gen_comp_luts.py", t.deps)
            self.assertIn("fpga/golden/compressor/comp_model.py", t.deps)

        self.assertFalse(self.rtl_by_name["svf"].gen_comp_luts)
        self.assertFalse(self.formal_by_name["svf_tpt_band"].gen_comp_luts)

    def test_per_target_dependency_isolation(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _copy_plan_inputs(ws)

            base_rtl = _hash_map(ci_plan.discover_rtl_targets(ws))
            base_formal = _hash_map(ci_plan.discover_formal_targets(ws))

            # 1. Editing svf_tpt_band.sv changes ONLY svf (RTL) and svf_tpt_band (formal).
            svf_rtl = ws / "fpga/rtl/svf_tpt_band.sv"
            orig_svf_rtl = svf_rtl.read_bytes()
            svf_rtl.write_bytes(orig_svf_rtl + b"\n// test comment\n")

            rtl_changed = {
                k for k, v in _hash_map(ci_plan.discover_rtl_targets(ws)).items() if v != base_rtl[k]
            }
            formal_changed = {
                k for k, v in _hash_map(ci_plan.discover_formal_targets(ws)).items() if v != base_formal[k]
            }
            self.assertEqual(rtl_changed, {"svf"})
            self.assertEqual(formal_changed, {"svf_tpt_band"})
            svf_rtl.write_bytes(orig_svf_rtl)

            # 2. Editing svf_tpt_band_formal.sv changes ONLY svf_tpt_band (formal).
            svf_fml = ws / "fpga/sim/svf_tpt_band_formal.sv"
            orig_svf_fml = svf_fml.read_bytes()
            svf_fml.write_bytes(orig_svf_fml + b"\n// formal comment\n")

            rtl_changed = {
                k for k, v in _hash_map(ci_plan.discover_rtl_targets(ws)).items() if v != base_rtl[k]
            }
            formal_changed = {
                k for k, v in _hash_map(ci_plan.discover_formal_targets(ws)).items() if v != base_formal[k]
            }
            self.assertEqual(rtl_changed, set())
            self.assertEqual(formal_changed, {"svf_tpt_band"})
            svf_fml.write_bytes(orig_svf_fml)

            # 3. Adding new dummy targets discovers them without busting existing caches.
            (ws / "fpga/sim/targets/new_dummy.mk").write_text(
                "TOOLSET := iverilog\nSHELL := /bin/bash\n.PHONY: all\nall:\n\t@true\n",
                encoding="utf-8",
            )
            (ws / "fpga/sim/new_dummy.sby").write_text(
                "[tasks]\nbmc\n[files]\nfpga/rtl/svf_tpt_band.sv\n",
                encoding="utf-8",
            )

            new_rtl = _hash_map(ci_plan.discover_rtl_targets(ws))
            new_formal = _hash_map(ci_plan.discover_formal_targets(ws))
            self.assertIn("new_dummy", new_rtl)
            self.assertIn("new_dummy", new_formal)
            for k, v in base_rtl.items():
                self.assertEqual(new_rtl[k], v, f"Existing RTL target {k} hash changed")
            for k, v in base_formal.items():
                self.assertEqual(new_formal[k], v, f"Existing formal target {k} hash changed")

    def test_crlf_hash_normalization(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _copy_plan_inputs(ws)

            base_rtl = _hash_map(ci_plan.discover_rtl_targets(ws))
            base_formal = _hash_map(ci_plan.discover_formal_targets(ws))

            for subdir in ("fpga/rtl", "fpga/sim", "fpga/golden"):
                for f in (ws / subdir).rglob("*"):
                    if f.is_file() and f.suffix in (".sv", ".svh", ".py", ".mk", ".sby", ".yaml"):
                        raw = f.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n")
                        f.write_bytes(raw)

            self.assertEqual(_hash_map(ci_plan.discover_rtl_targets(ws)), base_rtl)
            self.assertEqual(_hash_map(ci_plan.discover_formal_targets(ws)), base_formal)

    def test_path_filtering(self) -> None:
        def flags(files, event="pull_request", force_all=False):
            return ci_plan.compute_run_flags(
                event=event,
                force_all=force_all,
                changed_files=files,
                rtl_targets=self.rtl_targets,
                formal_targets=self.formal_targets,
            )

        self.assertEqual(
            flags(["docs/01-architecture.md"]),
            {"run_rtl": False, "run_formal": False, "run_pdf": False},
        )
        self.assertEqual(
            flags(["firmware/ch32h417/stack_dfac.c"]),
            {"run_rtl": False, "run_formal": False, "run_pdf": False},
        )
        self.assertEqual(
            flags(["spec/sections/a-system.md"]),
            {"run_rtl": False, "run_formal": False, "run_pdf": True},
        )
        self.assertEqual(
            flags(["params/system.yaml"]),
            {"run_rtl": False, "run_formal": False, "run_pdf": True},
        )
        self.assertEqual(
            flags(["fpga/sim/svf_tpt_band_formal.sv"]),
            {"run_rtl": False, "run_formal": True, "run_pdf": False},
        )
        self.assertEqual(
            flags(["fpga/sim/test_tier1_hb.py"]),
            {"run_rtl": True, "run_formal": False, "run_pdf": False},
        )
        self.assertEqual(
            flags(["fpga/rtl/svf_tpt_band.sv"]),
            {"run_rtl": True, "run_formal": True, "run_pdf": False},
        )
        self.assertEqual(
            flags([".github/workflows/ci.yml"]),
            {"run_rtl": True, "run_formal": True, "run_pdf": True},
        )
        self.assertEqual(
            flags(["docs/01-architecture.md"], event="push"),
            {"run_rtl": True, "run_formal": True, "run_pdf": True},
        )
        self.assertEqual(
            flags(["docs/01-architecture.md"], event="schedule"),
            {"run_rtl": True, "run_formal": True, "run_pdf": True},
        )
        self.assertEqual(
            flags(["docs/01-architecture.md"], event="workflow_dispatch"),
            {"run_rtl": True, "run_formal": True, "run_pdf": True},
        )
        self.assertEqual(
            flags(["docs/01-architecture.md"], force_all=True),
            {"run_rtl": True, "run_formal": True, "run_pdf": True},
        )
        self.assertEqual(
            flags(None),
            {"run_rtl": True, "run_formal": True, "run_pdf": True},
        )

    def test_mk_target_syntax(self) -> None:
        mk_files = sorted((REPO_ROOT / "fpga/sim/targets").glob("*.mk"))
        self.assertGreaterEqual(len(mk_files), 10)
        for mk in mk_files:
            text = mk.read_bytes().replace(b"\r\n", b"\n").decode("utf-8")
            m = re.search(r"^TOOLSET\s*:=\s*(\S+)", text, re.MULTILINE)
            self.assertIsNotNone(m, f"{mk.name} missing TOOLSET")
            self.assertIn(m.group(1), {"sim", "iverilog"}, f"{mk.name} bad TOOLSET")
            lines = text.split("\n")
            self.assertIn("all:", lines, f"{mk.name} missing all: target")
            all_idx = lines.index("all:")
            recipe_lines = [l for l in lines[all_idx + 1 :] if l.strip()]
            self.assertGreater(len(recipe_lines), 0, f"{mk.name} empty all: recipe")
            for rline in recipe_lines:
                self.assertTrue(
                    rline.startswith("\t"),
                    f"{mk.name} recipe line not tab-indented: {rline!r}",
                )

    @unittest.skipIf(yaml is None, "PyYAML not installed")
    def test_ci_workflow_structure(self) -> None:
        doc = yaml.safe_load((REPO_ROOT / ".github/workflows/ci.yml").read_text(encoding="utf-8"))
        triggers = doc.get("on", doc.get(True))
        self.assertEqual(triggers["push"]["branches"], ["main"])
        self.assertIn("pull_request", triggers)
        self.assertEqual(triggers["workflow_dispatch"]["inputs"]["force_all"]["type"], "boolean")
        self.assertEqual(triggers["schedule"], [{"cron": "0 20 */6 * *"}])

        jobs = doc["jobs"]
        planner = next(s for s in jobs["plan"]["steps"] if s.get("id") == "plan")
        self.assertIn('--force-all "${{ github.event_name == \'pull_request\' ||', planner["run"])
        self.assertIn("rtl-tier1", jobs)
        self.assertIn("rtl-formal", jobs)
        self.assertIn("plan", jobs)
        self.assertIn("pdf", jobs)

        for run_job in ("rtl-tier1-run", "rtl-formal-run"):
            self.assertEqual(jobs[run_job]["runs-on"], "ubuntu-24.04")
            steps = jobs[run_job]["steps"]
            restore_steps = [s for s in steps if str(s.get("uses", "")).startswith("actions/cache@")]
            save_steps = [s for s in steps if str(s.get("uses", "")).startswith("actions/cache/save@")]
            self.assertEqual(len(restore_steps), 1, f"{run_job} expected 1 cache restore step")
            history = [s for s in save_steps if s["with"]["path"] == "build/verification/history.jsonl"]
            self.assertEqual(len(history), 1)
            self.assertIn("matrix.cache_key", history[0]["with"]["key"])
            save_steps = [s for s in save_steps if s not in history]
            self.assertEqual(len(save_steps), 1, f"{run_job} expected 1 cache save step")
            restore_if = restore_steps[0].get("if", "")
            self.assertIn("force_all", restore_if)
            self.assertIn("schedule", restore_if)
            self.assertNotIn("pull_request", restore_if)
            save_if = save_steps[0].get("if", "")
            self.assertIn("force_all", save_if)
            self.assertIn("schedule", save_if)
            self.assertNotIn("pull_request", save_if)
            self.assertTrue(
                save_steps[0].get("continue-on-error"),
                f"{run_job} cache/save must set continue-on-error: true",
            )


if __name__ == "__main__":
    unittest.main()
