"""Offline unit tests for tools/mutations.py and tools/replay_meter_mutation.py.

Every solver / simulator invocation is mocked; no real sby, iverilog, vvp or
cocotb_icarus execution happens, and nothing is written to the real build/
directory. Real-repo fixture checks are strictly read-only.
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import mutations
import replay_meter_mutation

METER_SRC = "fpga/rtl/channel_meter_and_hit_det.sv"
METER_OLD = "assign in_ready = 1'b1;"
METER_NEW = "assign in_ready = 1'b0;"
RESET_ASSERT = "AssertionError: reset: in_ready != 1"
# ASSUMPTION: synthetic JUnit sim_time_ns value (ns); not a measured result.
SIM_TIME_NS = "10.0"
# ASSUMPTION: synthetic time.time_ns() values for deterministic folder names.
MUTATION_NS = [101, 202]
REPLAY_NS = 4242

# Synthetic stand-in for fpga/sim/targets/channel_meter_and_hit_det.mk with the
# same backslash-continued $(MAKE) recipe shape the replay script rewrites.
METER_MK = (
    "all:\n"
    "\tPYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_channel_meter.xml \\\n"
    "\t$(MAKE) -f \"$$(cocotb-config --makefiles)/Makefile.sim\" \\\n"
    "\t  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=channel_meter_and_hit_det \\\n"
    "\t  VERILOG_SOURCES=\"$(CURDIR)/fpga/rtl/channel_meter_and_hit_det.sv\" \\\n"
    "\t  MODULE=test_channel_meter_and_hit_det SIM_BUILD=build/sim_channel_meter\n"
)


def expected_assert(target):
    return ("atomic_ctrl_regbank_formal.sv" if target == "atomic_ctrl_regbank"
            else "compressor_core: a_ready")


def mutation_files(target):
    files = [f"fpga/rtl/{target}.sv"]
    if target == "compressor_core":
        files.append("fpga/rtl/comp_luts.svh")
    files.append(f"fpga/sim/{target}_formal.sv")
    return files


def make_mutations_repo(root, cases, rtl_texts=None):
    """Synthetic repo: .sby with comment/blank lines in [files] plus sources."""
    for target, before, after, task in cases:
        files = mutation_files(target)
        sby = root / f"fpga/sim/{target}.sby"
        sby.parent.mkdir(parents=True, exist_ok=True)
        sby.write_text("\n".join(["[tasks]", task, "", "[files]",
                                  "# comment ignored", "",
                                  *[f"{f} {f}" for f in files]]) + "\n",
                       encoding="utf8")
        for f in files:
            p = root / f
            p.parent.mkdir(parents=True, exist_ok=True)
            if f == f"fpga/rtl/{target}.sv":
                text = (rtl_texts or {}).get(
                    target, f"module {target};\n  {before}\nendmodule\n")
            else:
                text = "// formal helper fixture\n"
            p.write_text(text, encoding="utf8")


def fake_sby(returncode=1, status="FAIL\n", vcd=True, assert_line=None):
    """Mock subprocess.run for sby: writes status, trace and log output."""
    def run(cmd, cwd=None, stdout=None, stderr=None):
        target = Path(cmd[-2]).stem
        work = cwd / "work"
        (work / "engine_0").mkdir(parents=True, exist_ok=True)
        (work / "status").write_text(status, encoding="utf8")
        if vcd:
            (work / "engine_0" / "trace.vcd").write_text(
                "$enddefinitions $end\n", encoding="utf8")
        line = (assert_line if assert_line is not None
                else f"Assert failed in {expected_assert(target)} (step 3)")
        stdout.write(line + "\n")
        return subprocess.CompletedProcess(cmd, returncode)
    return run


@contextlib.contextmanager
def isolated_mutations(cases, rtl_texts=None, sby=None):
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        make_mutations_repo(root, cases, rtl_texts)
        ns_values = MUTATION_NS[:len(cases)]
        with mock.patch.object(mutations, "ROOT", root), \
             mock.patch.object(mutations, "CASES", cases), \
             mock.patch.object(mutations.time, "time_ns",
                               side_effect=ns_values), \
             mock.patch.object(mutations.subprocess, "run",
                               side_effect=sby or fake_sby()) as run, \
             contextlib.chdir(root):
            yield root, run, ns_values


def junit_xml(name="test_reset_values", sim_time=SIM_TIME_NS, failure=True,
              cases=1):
    parts = ['<testsuite name="results">']
    for _ in range(cases):
        parts.append(f'<testcase name="{name}" sim_time_ns="{sim_time}">')
        if failure:
            parts.append("<failure/>")
        parts.append("</testcase>")
    parts.append("</testsuite>")
    return "".join(parts)


def fake_cocotb(log_text=RESET_ASSERT + "\n", xml_texts=None):
    """Mock cocotb_icarus: writes the trial log and its JUnit XML."""
    xml_texts = xml_texts or {}

    def run(root, cmd, log=None):
        match = re.search(r"build/mutations/\d+/(first|repeat)\.xml", cmd)
        if match is None:
            raise AssertionError(f"no rewritten XML path in command: {cmd}")
        log.write(log_text)
        (root / match.group(0)).write_text(
            xml_texts.get(match.group(1), junit_xml()), encoding="utf8")
    return run


def make_replay_repo(root, rtl_text=None, mk_text=METER_MK):
    (root / "fpga/sim/targets").mkdir(parents=True)
    (root / "fpga/sim/targets/channel_meter_and_hit_det.mk").write_text(
        mk_text, encoding="utf8")
    (root / "fpga/rtl").mkdir(parents=True)
    (root / METER_SRC).write_text(
        rtl_text if rtl_text is not None
        else f"module channel_meter_and_hit_det;\n  {METER_OLD}\nendmodule\n",
        encoding="utf8")


@contextlib.contextmanager
def isolated_replay(rtl_text=None, mk_text=METER_MK, cocotb=None):
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        make_replay_repo(root, rtl_text, mk_text)
        with mock.patch.object(replay_meter_mutation, "__file__",
                               str(root / "tools/replay_meter_mutation.py")), \
             mock.patch.object(replay_meter_mutation.time, "time_ns",
                               return_value=REPLAY_NS), \
             mock.patch.dict(os.environ, {}, clear=False), \
             mock.patch.object(replay_meter_mutation, "cocotb_icarus",
                               side_effect=cocotb or fake_cocotb()) as sim:
            yield root, sim


class MutationsFixtureTests(unittest.TestCase):
    """Read-only compatibility of mutations.CASES with the real repo."""

    def test_cases_resolve_to_unique_rtl_patterns(self):
        for target, before, after, task in mutations.CASES:
            with self.subTest(target=target):
                sby = ROOT / f"fpga/sim/{target}.sby"
                rtl = ROOT / f"fpga/rtl/{target}.sv"
                self.assertTrue(sby.is_file(), sby)
                self.assertTrue(rtl.is_file(), rtl)
                self.assertEqual(rtl.read_text(encoding="utf8").count(before), 1)
                self.assertIn(task, sby.read_text(encoding="utf8"))


class MutationsMainTests(unittest.TestCase):

    def test_happy_path_isolates_mutates_and_detects(self):
        cases = list(mutations.CASES)
        out = io.StringIO()
        with isolated_mutations(cases) as (root, run, ns_values), \
             contextlib.redirect_stdout(out):
            mutations.main()
            self.assertEqual(run.call_count, len(cases))
            for i, (target, before, after, task) in enumerate(cases):
                with self.subTest(target=target):
                    folder = root / "build/mutations" / str(ns_values[i])
                    config = Path(f"fpga/sim/{target}.sby")
                    expected = {config.as_posix(),
                                *[Path(f).as_posix() for f in mutation_files(target)]}
                    copied = {p.relative_to(folder).as_posix()
                              for p in folder.rglob("*")
                              if p.is_file() and p.name != "mutation.log"
                              and p.relative_to(folder).parts[0] != "work"}
                    self.assertEqual(copied, expected)
                    text = (folder / f"fpga/rtl/{target}.sv").read_text(encoding="utf8")
                    self.assertIn(after, text)
                    self.assertNotIn(before, text)
                    helper = (folder / f"fpga/sim/{target}_formal.sv").read_text(encoding="utf8")
                    self.assertEqual(helper, "// formal helper fixture\n")
                    call = run.call_args_list[i]
                    self.assertEqual(call.args[0],
                                     ["sby", "-f", "-d", "work", str(config), task])
                    self.assertEqual(call.kwargs["cwd"], folder)
                    self.assertEqual(call.kwargs["stderr"], subprocess.STDOUT)
                    log = (folder / "mutation.log").read_text(encoding="utf8")
                    self.assertIn("Assert failed", log)
                    self.assertIn(expected_assert(target), log)
                    self.assertIn(f"{target} detected", out.getvalue())
        for target, before, after, task in cases:
            self.assertEqual(
                (ROOT / f"fpga/rtl/{target}.sv").read_text(encoding="utf8").count(before), 1)

    def test_missing_or_duplicate_before_raises_valueerror(self):
        for target, before, after, task in mutations.CASES:
            for count in (0, 2):
                with self.subTest(target=target, count=count):
                    rtl = f"module {target};\n" + f"  {before}\n" * count + "endmodule\n"
                    with isolated_mutations([(target, before, after, task)],
                                            rtl_texts={target: rtl}) as (_, run, _):
                        with self.assertRaisesRegex(ValueError, target):
                            mutations.main()
                    run.assert_not_called()

    def test_zero_exit_is_not_detection(self):
        for target, before, after, task in mutations.CASES:
            with self.subTest(target=target):
                with isolated_mutations([(target, before, after, task)],
                                        sby=fake_sby(returncode=0)):
                    with self.assertRaisesRegex(RuntimeError, "undetected or inconclusive"):
                        mutations.main()

    def test_non_fail_status_is_inconclusive(self):
        for status in ("PASS\n", "UNKNOWN\n", "ERROR\n"):
            for target, before, after, task in mutations.CASES:
                with self.subTest(target=target, status=status.strip()):
                    with isolated_mutations([(target, before, after, task)],
                                            sby=fake_sby(status=status)):
                        with self.assertRaisesRegex(RuntimeError, "undetected or inconclusive"):
                            mutations.main()

    def test_missing_vcd_is_inconclusive(self):
        for target, before, after, task in mutations.CASES:
            with self.subTest(target=target):
                with isolated_mutations([(target, before, after, task)],
                                        sby=fake_sby(vcd=False)):
                    with self.assertRaisesRegex(RuntimeError, "undetected or inconclusive"):
                        mutations.main()

    def test_missing_assert_line_is_inconclusive(self):
        for target, before, after, task in mutations.CASES:
            with self.subTest(target=target):
                with isolated_mutations([(target, before, after, task)],
                                        sby=fake_sby(assert_line="sby: DONE (UNKNOWN)")):
                    with self.assertRaisesRegex(RuntimeError, "undetected or inconclusive"):
                        mutations.main()

    def test_assert_for_wrong_property_is_inconclusive(self):
        for target, before, after, task in mutations.CASES:
            with self.subTest(target=target):
                with isolated_mutations(
                        [(target, before, after, task)],
                        sby=fake_sby(assert_line="Assert failed in unrelated_module.sv")):
                    with self.assertRaisesRegex(RuntimeError, "undetected or inconclusive"):
                        mutations.main()


class ReplayFixtureTests(unittest.TestCase):
    """Read-only compatibility of the replay recipe with the real repo."""

    def test_meter_recipe_and_rtl_pattern(self):
        recipe = (ROOT / "fpga/sim/targets/channel_meter_and_hit_det.mk").read_text()
        lines = [s for s in recipe.replace("\\\n", " ").splitlines() if "$(MAKE)" in s]
        self.assertTrue(lines)
        # replay_meter_mutation selects the first $(MAKE) line (the non-fast
        # shard) and requires exactly one reference to the RTL source in it.
        self.assertEqual(lines[0].count(METER_SRC), 1)
        self.assertEqual(
            sum("build/results_channel_meter.xml" in s for s in lines), 1)
        rtl = (ROOT / METER_SRC).read_text(encoding="utf8")
        self.assertEqual(rtl.count(METER_OLD), 1)


class ReplayMainTests(unittest.TestCase):

    def test_happy_path_replays_reset_failure(self):
        out = io.StringIO()
        with isolated_replay() as (root, sim), contextlib.redirect_stdout(out):
            replay_meter_mutation.main()
            self.assertEqual(os.environ["RANDOM_SEED"], "7")
            self.assertEqual(os.environ["COCOTB_RANDOM_SEED"], "7")
            self.assertEqual(os.environ["TESTCASE"], "test_reset_values")
            ns_out = Path("build/mutations") / str(REPLAY_NS)
            folder = root / ns_out
            mutant = folder / "meter.sv"
            self.assertTrue(mutant.is_file(), mutant)
            text = mutant.read_text(encoding="utf8")
            self.assertIn(METER_NEW, text)
            self.assertNotIn(METER_OLD, text)
            self.assertEqual(sim.call_count, 2)
            for i, trial in enumerate(("first", "repeat")):
                with self.subTest(trial=trial):
                    root_arg, cmd = sim.call_args_list[i].args
                    self.assertEqual(root_arg, root)
                    self.assertIn((ns_out / "meter.sv").as_posix(), cmd)
                    self.assertNotIn(METER_SRC, cmd)
                    self.assertIn((ns_out / (trial + ".xml")).as_posix(), cmd)
                    self.assertNotIn("build/results_channel_meter.xml", cmd)
                    self.assertIn((ns_out / trial).as_posix(), cmd)
                    self.assertNotIn("build/sim_channel_meter", cmd)
                    self.assertIn(RESET_ASSERT,
                                  (folder / (trial + ".log")).read_text(encoding="utf8"))
            self.assertIn(f"Replayed reset failure at {SIM_TIME_NS} ns, seed 7",
                          out.getvalue())

    def test_missing_or_duplicate_pattern_raises_valueerror(self):
        for count in (0, 2):
            with self.subTest(count=count):
                rtl = ("module channel_meter_and_hit_det;\n"
                       + f"  {METER_OLD}\n" * count + "endmodule\n")
                with isolated_replay(rtl_text=rtl) as (_, sim):
                    with self.assertRaisesRegex(ValueError, "unexpected meter configuration"):
                        replay_meter_mutation.main()
                sim.assert_not_called()

    def test_duplicate_recipe_reference_raises_valueerror(self):
        mk = METER_MK.replace(
            f'VERILOG_SOURCES="$(CURDIR)/{METER_SRC}"',
            f'VERILOG_SOURCES="$(CURDIR)/{METER_SRC} $(CURDIR)/{METER_SRC}"')
        with isolated_replay(mk_text=mk) as (_, sim):
            with self.assertRaisesRegex(ValueError, "unexpected meter configuration"):
                replay_meter_mutation.main()
        sim.assert_not_called()

    def test_wrong_failure_in_log_raises(self):
        with isolated_replay(cocotb=fake_cocotb(log_text="AssertionError: something else\n")):
            with self.assertRaisesRegex(RuntimeError, "wrong failure"):
                replay_meter_mutation.main()

    def test_invalid_junit_xml_raises(self):
        scenarios = {
            "no_failure": {"first": junit_xml(failure=False)},
            "wrong_name": {"first": junit_xml(name="test_other")},
            "two_cases": {"first": junit_xml(cases=2)},
            "zero_cases": {"first": junit_xml(cases=0)},
        }
        for label, xml_texts in scenarios.items():
            with self.subTest(scenario=label):
                with isolated_replay(cocotb=fake_cocotb(xml_texts=xml_texts)):
                    with self.assertRaisesRegex(RuntimeError, "expected one failing reset case"):
                        replay_meter_mutation.main()

    def test_non_reproducible_sim_time_raises(self):
        xml_texts = {"first": junit_xml(sim_time=SIM_TIME_NS),
                     # ASSUMPTION: differing synthetic sim_time_ns for the repeat trial.
                     "repeat": junit_xml(sim_time="12.0")}
        with isolated_replay(cocotb=fake_cocotb(xml_texts=xml_texts)):
            with self.assertRaisesRegex(RuntimeError, "non-reproducible failure times"):
                replay_meter_mutation.main()


if __name__ == "__main__":
    unittest.main()
