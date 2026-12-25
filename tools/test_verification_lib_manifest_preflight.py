"""Stdlib-only regression coverage for verification_lib manifest/preflight/strength/formal.

Pure Python: no Yosys/Verilator invocation, no network, no writes to the real
repo. All filesystem side effects live inside tempfile.TemporaryDirectory().
"""
import hashlib
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from verification_lib import formal, manifest, preflight, strength

FORMAL_SBY = """\
# synthetic formal harness
[tasks]
bmc
prove
cover

[options]
bmc: mode bmc
bmc: depth 20
prove: mode prove
prove: depth 6
cover: mode cover
cover: depth 20
cover: timeout 60

[engines]
bmc: smtbmc bitwuzla
prove: smtbmc z3
cover: smtbmc --nomem z3

[script]
read -formal fpga/rtl/t.sv
bmc: chparam -set W 8 t
prep -top t
memory_map
opt

[files]
fpga/rtl/t.sv
fpga/sim/t_formal.sv
"""

RTL_MK = """\
# synthetic RTL recipe
TOPLEVEL=t
MODULE=test_t
EXTRA_ARGS="-GWIDTH=8 -GDEPTH=4"
check_cocotb_xml build/results.xml
"""

FORMAL_DEPS = ["fpga/sim/t.sby", "fpga/rtl/t.sv", "fpga/sim/t_formal.sv"]


class ManifestLinesTests(unittest.TestCase):
    def test_strips_comments_blanks_and_whitespace_preserving_order(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "cfg"
            path.write_text(
                "# full line comment\n"
                "\n"
                "  [tasks]  \n"
                "bmc   # inline comment\n"
                "   prove\n"
                "# another\n"
                "cover\t\n",
                encoding="utf8")
            self.assertEqual(manifest.lines(path), ["[tasks]", "bmc", "prove", "cover"])


class ManifestSectionTests(unittest.TestCase):
    SOURCE = [
        "[tasks]", "bmc", "prove",
        "[options]",
        "depth 20",
        "bmc: mode bmc",
        "prove: mode prove",
        "cover:", "mode cover", "depth 5",
        "--",
        "timeout 60",
        "[engines]",
        "smtbmc z3",
    ]

    def test_unscoped_lines_only_without_task(self):
        self.assertEqual(manifest.section(self.SOURCE, "options"),
                         ["depth 20", "timeout 60"])

    def test_inline_tags_and_group_headers(self):
        self.assertEqual(manifest.section(self.SOURCE, "options", "bmc"),
                         ["depth 20", "mode bmc", "timeout 60"])
        self.assertEqual(manifest.section(self.SOURCE, "options", "prove"),
                         ["depth 20", "mode prove", "timeout 60"])
        self.assertEqual(manifest.section(self.SOURCE, "options", "cover"),
                         ["depth 20", "mode cover", "depth 5", "timeout 60"])

    def test_group_reset_returns_to_unscoped(self):
        source = ["[options]", "bmc:", "depth 9", "--", "timeout 3"]
        self.assertEqual(manifest.section(source, "options"), ["timeout 3"])
        self.assertEqual(manifest.section(source, "options", "bmc"),
                         ["depth 9", "timeout 3"])

    def test_section_headers_scope_and_reset(self):
        self.assertEqual(manifest.section(self.SOURCE, "tasks"), ["bmc", "prove"])
        self.assertEqual(manifest.section(self.SOURCE, "engines"), ["smtbmc z3"])
        self.assertEqual(manifest.section(self.SOURCE, "missing"), [])


class ManifestMetadataTests(unittest.TestCase):
    def make_formal_repo(self, sby=FORMAL_SBY, deps=None):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "fpga/sim").mkdir(parents=True)
        (root / "fpga/rtl").mkdir(parents=True)
        (root / "fpga/sim/t.sby").write_text(sby, encoding="utf8")
        (root / "fpga/rtl/t.sv").write_text("module t; endmodule\n", encoding="utf8")
        (root / "fpga/sim/t_formal.sv").write_text("// properties\n", encoding="utf8")
        plan = SimpleNamespace(suite="formal", target="t",
                               deps=FORMAL_DEPS if deps is None else deps)
        return root, plan

    def make_rtl_repo(self, mk=RTL_MK):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "fpga/sim/targets").mkdir(parents=True)
        (root / "fpga/rtl").mkdir(parents=True)
        (root / "fpga/sim/targets/t.mk").write_text(mk, encoding="utf8")
        (root / "fpga/rtl/t.sv").write_text("module t; endmodule\n", encoding="utf8")
        plan = SimpleNamespace(suite="rtl", target="t",
                               deps=["fpga/sim/targets/t.mk", "fpga/rtl/t.sv"])
        return root, plan

    def test_valid_formal_metadata(self):
        root, plan = self.make_formal_repo()
        self.assertEqual(manifest.metadata(root, plan), {
            "type": "formal",
            "config": "fpga/sim/t.sby",
            "rtl": ["fpga/rtl/t.sv"],
            "expected": "PASS",
            "job_seconds": 2700,
            "exceptions": [],
            "tasks": {
                "bmc": {"mode": "bmc", "depth": "20",
                        "engines": ["smtbmc bitwuzla"],
                        "parameters": ["chparam -set W 8 t"]},
                "prove": {"mode": "prove", "depth": "6",
                          "engines": ["smtbmc z3"], "parameters": []},
                "cover": {"mode": "cover", "depth": "20", "timeout": "60",
                          "engines": ["smtbmc --nomem z3"], "parameters": []},
            },
            "evidence": ["status", "log", "failure traces", "reachable covers"],
        })

    def test_valid_rtl_metadata(self):
        root, plan = self.make_rtl_repo()
        self.assertEqual(manifest.metadata(root, plan), {
            "type": "rtl",
            "config": "fpga/sim/targets/t.mk",
            "rtl": ["fpga/rtl/t.sv"],
            "expected": "PASS",
            "job_seconds": 1800,
            "exceptions": [],
            "parameters": ["TOPLEVEL=t", "MODULE=test_t",
                           'EXTRA_ARGS="-GWIDTH=8 -GDEPTH=4"'],
            "evidence": ["check_cocotb_xml build/results.xml"],
        })

    def test_rtl_grep_gate_accepted(self):
        root, plan = self.make_rtl_repo(mk="TOPLEVEL=t\ngrep -q PASS build/log\n")
        row = manifest.metadata(root, plan)
        self.assertEqual(row["evidence"], ["grep -q PASS build/log"])

    def test_unhashed_config(self):
        root, plan = self.make_formal_repo(
            deps=["fpga/rtl/t.sv", "fpga/sim/t_formal.sv"])
        with self.assertRaisesRegex(ValueError, "unhashed or missing"):
            manifest.metadata(root, plan)

    def test_missing_config_file(self):
        root, plan = self.make_formal_repo()
        (root / "fpga/sim/t.sby").unlink()
        with self.assertRaisesRegex(ValueError, "unhashed or missing"):
            manifest.metadata(root, plan)

    def test_missing_rtl_ownership(self):
        root, plan = self.make_formal_repo(
            deps=["fpga/sim/t.sby", "fpga/sim/t_formal.sv"])
        with self.assertRaisesRegex(ValueError, "missing ownership"):
            manifest.metadata(root, plan)

    def test_unexpected_sections(self):
        root, plan = self.make_formal_repo(sby=FORMAL_SBY + "\n[extra]\nx\n")
        with self.assertRaisesRegex(ValueError, "unexpected sections"):
            manifest.metadata(root, plan)

    def test_unknown_task_prefix(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("bmc: mode bmc", "bogus: mode bmc"))
        with self.assertRaisesRegex(ValueError, "unknown task prefix"):
            manifest.metadata(root, plan)

    def test_missing_file_dependency(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("[files]\n", "[files]\nfpga/rtl/ghost.sv\n"))
        with self.assertRaisesRegex(ValueError, "missing dependency"):
            manifest.metadata(root, plan)

    def test_duplicate_tasks(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("[tasks]\nbmc\n", "[tasks]\nbmc\nbmc\n"))
        with self.assertRaisesRegex(ValueError, r"fpga/sim/t\.sby"):
            manifest.metadata(root, plan)

    def test_invalid_task_mode(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("bmc: mode bmc", "bmc: mode prove"))
        with self.assertRaisesRegex(ValueError, "invalid task"):
            manifest.metadata(root, plan)

    def test_nonpositive_depth(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("bmc: depth 20", "bmc: depth 0"))
        with self.assertRaisesRegex(ValueError, "invalid task"):
            manifest.metadata(root, plan)

    def test_nonpositive_timeout(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("cover: timeout 60", "cover: timeout 0"))
        with self.assertRaisesRegex(ValueError, "invalid task"):
            manifest.metadata(root, plan)

    def test_unapproved_engine(self):
        root, plan = self.make_formal_repo(
            sby=FORMAL_SBY.replace("bmc: smtbmc bitwuzla", "bmc: smtbmc yices"))
        with self.assertRaisesRegex(ValueError, "invalid task"):
            manifest.metadata(root, plan)

    def test_rtl_missing_gate(self):
        root, plan = self.make_rtl_repo(mk="TOPLEVEL=t\nMODULE=test_t\n")
        with self.assertRaisesRegex(ValueError, "missing test gate"):
            manifest.metadata(root, plan)


class ManifestValidateCountsTests(unittest.TestCase):
    ENTRIES = [
        {"id": "formal:t", "type": "formal", "tasks": ["bmc", "prove", "cover"]},
        {"id": "rtl:x", "type": "rtl"},
    ]

    def valid(self):
        return {
            "formal:t/bmc": {"assert": 3, "assume": 1, "cover": 0},
            "formal:t/prove": {"assert": 3, "assume": 1, "cover": 0},
            "formal:t/cover": {"assert": 0, "assume": 0, "cover": 2},
        }

    def test_valid_counts_pass(self):
        manifest.validate_counts(self.ENTRIES, self.valid())

    def test_missing_key(self):
        counts = self.valid()
        del counts["formal:t/cover"]
        with self.assertRaises(ValueError):
            manifest.validate_counts(self.ENTRIES, counts)

    def test_extra_key(self):
        counts = self.valid()
        counts["formal:t/stale"] = {"assert": 1, "assume": 0, "cover": 0}
        with self.assertRaises(ValueError):
            manifest.validate_counts(self.ENTRIES, counts)

    def test_not_a_dict(self):
        with self.assertRaises(ValueError):
            manifest.validate_counts(self.ENTRIES, [])

    def test_wrong_subkeys(self):
        for bad in ({"assert": 1, "assume": 1},
                    {"assert": 1, "assume": 1, "cover": 0, "extra": 0}):
            counts = self.valid()
            counts["formal:t/bmc"] = bad
            with self.assertRaises(ValueError):
                manifest.validate_counts(self.ENTRIES, counts)

    def test_counts_not_a_dict(self):
        counts = self.valid()
        counts["formal:t/bmc"] = 5
        with self.assertRaises(ValueError):
            manifest.validate_counts(self.ENTRIES, counts)

    def test_negative_count(self):
        counts = self.valid()
        counts["formal:t/bmc"]["assert"] = -1
        with self.assertRaises(ValueError):
            manifest.validate_counts(self.ENTRIES, counts)

    def test_bool_values_rejected(self):
        for value in (True, False):
            counts = self.valid()
            counts["formal:t/bmc"]["cover"] = value
            with self.assertRaises(ValueError):
                manifest.validate_counts(self.ENTRIES, counts)

    def test_zero_assert_for_bmc_and_prove(self):
        for key in ("formal:t/bmc", "formal:t/prove"):
            counts = self.valid()
            counts[key]["assert"] = 0
            with self.assertRaises(ValueError):
                manifest.validate_counts(self.ENTRIES, counts)

    def test_zero_cover_for_cover(self):
        counts = self.valid()
        counts["formal:t/cover"]["cover"] = 0
        with self.assertRaises(ValueError):
            manifest.validate_counts(self.ENTRIES, counts)


class PreflightStructuralTests(unittest.TestCase):
    def test_allowed_commands_and_injection(self):
        script = ["read -formal t.sv", "chparam -set W 8 t",
                  "prep -top t", "memory_map", "opt"]
        self.assertEqual(preflight.structural(script),
                         "read -formal t.sv;\n"
                         "chparam -set W 8 t;\n"
                         "hierarchy -check -top t;\n"
                         "proc;\n"
                         "check -assert;\n"
                         "prep -top t;\n"
                         "memory_map;\n"
                         "opt;\n"
                         "check -assert\n")

    def test_read_verilog_allowed(self):
        out = preflight.structural(["read_verilog t.v", "prep -top t"])
        self.assertIn("read_verilog t.v;", out)
        self.assertIn("hierarchy -check -top t;", out)

    def test_semicolon_chaining_rejected(self):
        with self.assertRaisesRegex(ValueError, "unreviewed"):
            preflight.structural(["prep -top t", "opt; setundef -zero"])

    def test_unreviewed_commands_rejected(self):
        for cmd in ("setundef -undriven -anyseq", "write_aiger x"):
            with self.assertRaisesRegex(ValueError, "unreviewed"):
                preflight.structural(["prep -top t", cmd])

    def test_missing_prep_top_rejected(self):
        with self.assertRaisesRegex(ValueError, "missing structural boundary"):
            preflight.structural(["read -formal t.sv"])


class PreflightStageTests(unittest.TestCase):
    STAGE_SBY = """\
[files]
fpga/rtl/t_formal.sv
renamed.sv fpga/rtl/helper.sv

[script]
read -formal t_formal.sv
prep -top t
"""

    def make_repo(self, formal_code="module t_formal; endmodule\n",
                  files=None):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        base = Path(tmp.name)
        root = base / "repo"
        (root / "fpga/sim").mkdir(parents=True)
        (root / "fpga/rtl").mkdir(parents=True)
        sby = self.STAGE_SBY
        if files is not None:
            sby = sby.replace("fpga/rtl/t_formal.sv\nrenamed.sv fpga/rtl/helper.sv",
                              files)
        (root / "fpga/sim/t.sby").write_text(sby, encoding="utf8")
        (root / "fpga/rtl/t_formal.sv").write_text(formal_code, encoding="utf8")
        (root / "fpga/rtl/helper.sv").write_text("module helper; endmodule\n",
                                                 encoding="utf8")
        return root, base

    def test_stages_files_and_generates_check_script(self):
        root, base = self.make_repo()
        work = base / "work"
        cmd = preflight.stage(root, "fpga/sim/t.sby", "bmc", work)
        self.assertEqual(cmd, ["yosys", "-s", "check.ys", "-p",
                               "tee -q -o properties.txt dump t:$check"])
        self.assertEqual((work / "t_formal.sv").read_text(encoding="utf8"),
                         "module t_formal; endmodule\n")
        self.assertEqual((work / "renamed.sv").read_text(encoding="utf8"),
                         "module helper; endmodule\n")
        self.assertEqual((work / "check.ys").read_text(encoding="utf8"),
                         preflight.structural(["read -formal t_formal.sv", "prep -top t"]))

    def test_destination_traversal_rejected(self):
        root, base = self.make_repo(files="../evil.sv fpga/rtl/helper.sv")
        with self.assertRaises(ValueError):
            preflight.stage(root, "fpga/sim/t.sby", "bmc", base / "work")

    def test_source_traversal_rejected(self):
        root, base = self.make_repo(files="alias.sv ../outside.sv")
        (base / "outside.sv").write_text("module outside; endmodule\n", encoding="utf8")
        with self.assertRaises(ValueError):
            preflight.stage(root, "fpga/sim/t.sby", "bmc", base / "work")

    def test_two_state_x_checks_rejected(self):
        for code in ("if (a === 'bx) x;\n",
                     "if (a !== 'hx) x;\n",
                     "if (a === 'dx) x;\n"):
            root, base = self.make_repo(formal_code=code)
            with self.assertRaisesRegex(ValueError, "two-state X test"):
                preflight.stage(root, "fpga/sim/t.sby", "bmc", base / "work")

    def test_two_state_x_in_comments_ignored(self):
        for code in ("// if (a === 'bx) x;\nmodule t_formal; endmodule\n",
                     "/* if (a !== 'hx) x; */\nmodule t_formal; endmodule\n"):
            root, base = self.make_repo(formal_code=code)
            work = base / "work"
            preflight.stage(root, "fpga/sim/t.sby", "bmc", work)
            self.assertTrue((work / "t_formal.sv").is_file())

    def test_case_equality_without_x_allowed(self):
        root, base = self.make_repo(formal_code="if (a === 1'b1) x;\n")
        work = base / "work"
        preflight.stage(root, "fpga/sim/t.sby", "bmc", work)
        self.assertTrue((work / "t_formal.sv").is_file())


class PreflightLintTests(unittest.TestCase):
    def make_repo(self, recipe):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "fpga/sim/targets").mkdir(parents=True)
        (root / "fpga/sim/targets/t.mk").write_text(recipe, encoding="utf8")
        return root

    def entry(self, id="rtl:t"):
        return {"id": id, "type": "rtl", "config": "fpga/sim/targets/t.mk",
                "rtl": ["fpga/rtl/t.sv"]}

    def test_formal_defines_rejected(self):
        for define in ("-DFORMAL", "+define+COVER_FAST",
                       "-DPCIE_INSERT_PROPERTIES", "+define+PTP_BMC"):
            root = self.make_repo(define + "\nTOPLEVEL=t\n")
            with self.assertRaisesRegex(ValueError, "formal define"):
                preflight.lint(root, self.entry())

    def test_base_command_flags(self):
        root = self.make_repo("TOPLEVEL=t\n")
        with patch.object(preflight.shutil, "which", return_value="/usr/bin/verilator"):
            commands = preflight.lint(root, self.entry())
        self.assertEqual(len(commands), 1)
        cmd = commands[0]
        self.assertEqual(cmd[0], "verilator")
        for flag in ("--lint-only", "-Wall", "-Wno-fatal", "-Ifpga/rtl"):
            self.assertIn(flag, cmd)
        self.assertIn("fpga/rtl/t.sv", cmd)
        self.assertEqual(cmd[-2:], ["--top-module", "t"])

    def test_verilator_bin_fallback(self):
        root = self.make_repo("TOPLEVEL=t\n")
        with patch.object(preflight.shutil, "which", return_value=None):
            commands = preflight.lint(root, self.entry())
        self.assertEqual(commands[0][0], "verilator_bin")

    def test_spi_ctrl_bridge_top_override(self):
        root = self.make_repo("TOPLEVEL=other\n")
        with patch.object(preflight.shutil, "which", return_value="verilator"):
            commands = preflight.lint(root, self.entry(id="rtl:spi_ctrl_bridge"))
        self.assertEqual(commands[0][-2:], ["--top-module", "spi_ctrl_bridge"])

    def test_extra_args_g_variants_expanded(self):
        root = self.make_repo(
            'TOPLEVEL=t\nEXTRA_ARGS="--assert -GWIDTH=8 -GDEPTH=4"\n'
            'EXTRA_ARGS="-GWIDTH=16"\n')
        with patch.object(preflight.shutil, "which", return_value="verilator"):
            commands = preflight.lint(root, self.entry())
        self.assertEqual(len(commands), 2)
        self.assertEqual(commands[0][-2:], ["-GWIDTH=8", "-GDEPTH=4"])
        self.assertEqual(commands[1][-1:], ["-GWIDTH=16"])
        self.assertNotIn("--assert", commands[0])

    def test_no_extra_args_single_command(self):
        root = self.make_repo("TOPLEVEL=t\n")
        with patch.object(preflight.shutil, "which", return_value="verilator"):
            commands = preflight.lint(root, self.entry())
        self.assertEqual(len(commands), 1)
        self.assertFalse(any(a.startswith("-G") for a in commands[0]))

    def test_no_toplevel_omits_top_module(self):
        root = self.make_repo("MODULE=test_t\n")
        with patch.object(preflight.shutil, "which", return_value="verilator"):
            commands = preflight.lint(root, self.entry())
        self.assertNotIn("--top-module", commands[0])


class PreflightWarningTests(unittest.TestCase):
    def make_root(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "fpga/rtl").mkdir(parents=True)
        return root

    def test_diagnostics_normalizes_and_filters(self):
        root = self.make_root()
        log = root / "lint.log"
        log.write_text(
            "%Warning-UNUSEDSIGNAL: fpga\\rtl\\a.sv:1:1: unused\n"
            "%Error: bad\n"
            "plain line\n", encoding="utf8")
        self.assertEqual(preflight.diagnostics(log),
                         ["%Warning-UNUSEDSIGNAL: fpga/rtl/a.sv:1:1: unused"])

    def test_warning_key_malformed_rejected(self):
        root = self.make_root()
        with self.assertRaisesRegex(RuntimeError, "unwaivable"):
            preflight.warning_key(root, "%Warning-UNUSEDSIGNAL: not valid")

    def test_width_warnings_unwaivable(self):
        root = self.make_root()
        for category in ("WIDTH", "WIDTHEXPAND", "WIDTHTRUNC", "WIDTHXZEXPAND"):
            with self.assertRaisesRegex(RuntimeError, "unwaivable"):
                preflight.warning_key(
                    root, f"%Warning-{category}: fpga/rtl/a.sv:1:3: mismatch")

    def test_warning_key_matches_trimmed_statement(self):
        root = self.make_root()
        src = root / "fpga/rtl/a.sv"
        src.write_text("logic a;\n", encoding="utf8")
        key = preflight.warning_key(
            root, "%Warning-UNUSEDSIGNAL: fpga/rtl/a.sv:1:1: unused")
        self.assertEqual(key, "UNUSEDSIGNAL: fpga/rtl/a.sv: unused | logic a;")

    def test_check_warnings_multiset_matching(self):
        root = self.make_root()
        src = root / "fpga/rtl/a.sv"
        src.write_text("logic a;\n", encoding="utf8")
        line = "%Warning-UNUSEDSIGNAL: fpga/rtl/a.sv:1:1: unused"
        key = preflight.warning_key(root, line)
        log = root / "lint.log"
        src.write_text("// heading\n  logic a;\n", encoding="utf8")
        moved = line.replace(":1:1:", ":2:3:") + "\n"
        log.write_text(moved, encoding="utf8")
        preflight.check_warnings(root, log, [key])
        with self.assertRaisesRegex(RuntimeError, "stale"):
            preflight.check_warnings(root, log, [key, key])
        log.write_text(moved * 2, encoding="utf8")
        with self.assertRaisesRegex(RuntimeError, "new warning"):
            preflight.check_warnings(root, log, [key])
        src.write_text("// heading\nlogic b;\n", encoding="utf8")
        with self.assertRaisesRegex(RuntimeError, "new warning"):
            preflight.check_warnings(root, log, [key, key])


class StrengthSnapshotTests(unittest.TestCase):
    def make_repo(self, files):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for rel, content in files.items():
            path = root / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf8")
        return root

    def test_extracts_properties_and_hashes_inputs(self):
        sv = ("// assert (ignored);\n"
              "/* cover (also_ignored); */\n"
              "assert (a ==\n  b);\n"
              "assume (c);\n"
              "cover (d);\n")
        svh = "// header\n"
        sby = "[tasks]\nbmc\n"
        root = self.make_repo({"fpga/rtl/t.sv": sv, "fpga/rtl/t.svh": svh,
                               "fpga/sim/t.sby": sby, "fpga/sim/t.mk": "TOPLEVEL=t\n"})
        plan = SimpleNamespace(suite="formal", target="t",
                               deps=["fpga/rtl/t.sv", "fpga/rtl/t.svh",
                                     "fpga/sim/t.sby", "fpga/sim/t.mk"])
        result = strength.snapshot(root, [plan])
        self.assertEqual(set(result), {"t"})
        row = result["t"]
        self.assertEqual(row["properties"], ["assert (a == b);", "assume (c);", "cover (d);"])
        self.assertEqual(set(row["inputs"]),
                         {"fpga/rtl/t.sv", "fpga/rtl/t.svh", "fpga/sim/t.sby"})
        for rel, content in (("fpga/rtl/t.sv", sv), ("fpga/rtl/t.svh", svh),
                             ("fpga/sim/t.sby", sby)):
            self.assertEqual(row["inputs"][rel],
                             hashlib.sha256(content.encode()).hexdigest())

    def test_non_formal_plans_ignored(self):
        root = self.make_repo({"fpga/rtl/t.sv": "module t; endmodule\n"})
        plan = SimpleNamespace(suite="rtl", target="t", deps=["fpga/rtl/t.sv"])
        self.assertEqual(strength.snapshot(root, [plan]), {})

    def test_missing_assert_rejected(self):
        root = self.make_repo({"fpga/rtl/t.sv": "cover (d);\n"})
        plan = SimpleNamespace(suite="formal", target="t", deps=["fpga/rtl/t.sv"])
        with self.assertRaisesRegex(ValueError, "missing assert"):
            strength.snapshot(root, [plan])

    def test_missing_cover_rejected(self):
        root = self.make_repo({"fpga/rtl/t.sv": "assert (a);\n"})
        plan = SimpleNamespace(suite="formal", target="t", deps=["fpga/rtl/t.sv"])
        with self.assertRaisesRegex(ValueError, "missing cover"):
            strength.snapshot(root, [plan])


class FormalStatusTests(unittest.TestCase):
    def make_folder(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        return Path(tmp.name)

    def test_missing_file_is_error(self):
        self.assertEqual(formal.status(self.make_folder(), 0), "ERROR")

    def test_empty_file_is_error(self):
        folder = self.make_folder()
        (folder / "status").write_text("", encoding="utf8")
        self.assertEqual(formal.status(folder, 0), "ERROR")

    def test_unknown_word_is_error(self):
        folder = self.make_folder()
        (folder / "status").write_text("BOGUS 0 0", encoding="utf8")
        self.assertEqual(formal.status(folder, 0), "ERROR")

    def test_pass_requires_zero_exit(self):
        folder = self.make_folder()
        (folder / "status").write_text("PASS 0 0", encoding="utf8")
        self.assertEqual(formal.status(folder, 0), "PASS")
        self.assertEqual(formal.status(folder, 1), "ERROR")

    def test_non_pass_words_preserved_across_exit_codes(self):
        folder = self.make_folder()
        for word in ("FAIL", "UNKNOWN", "TIMEOUT", "ERROR"):
            (folder / "status").write_text(word + " 0 0", encoding="utf8")
            for code in (0, 1):
                self.assertEqual(formal.status(folder, code), word)


if __name__ == "__main__":
    unittest.main()
