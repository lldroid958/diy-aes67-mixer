"""Stdlib unittest regression coverage for fpga/sim Python helpers.

Covers check_cocotb_xml.py (direct + CLI), gen_comp_luts.py (case_fn format,
frozen-oracle anchors, byte-for-byte regeneration into a temp dir), and
scoreboard_template.py (two-tier pass/fail paths via asyncio.run).

Run (repo root):  python -m unittest tools/test_fpga_sim_helpers.py -v
No simulator, no network, no writes to fpga/rtl/ or build/.
"""
from __future__ import annotations

import asyncio
import contextlib
import importlib.util
import io
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

_REPO = Path(__file__).resolve().parents[1]
_SIM = _REPO / "fpga" / "sim"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


check_cocotb_xml = _load("check_cocotb_xml", _SIM / "check_cocotb_xml.py")
gen_comp_luts = _load("gen_comp_luts", _SIM / "gen_comp_luts.py")
scoreboard_template = _load("scoreboard_template", _SIM / "scoreboard_template.py")


class CheckCocotbXmlDirectTests(unittest.TestCase):
    """Direct main(argv) calls with stderr captured."""

    def _main(self, argv):
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            rc = check_cocotb_xml.main(argv)
        return rc, err.getvalue()

    def _run_xml(self, xml_text):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "results.xml"
            path.write_text(xml_text, encoding="utf8")
            return self._main(["check_cocotb_xml.py", str(path)])

    def test_wrong_arg_count_one(self):
        rc, err = self._main(["check_cocotb_xml.py"])
        self.assertEqual(rc, 2)
        self.assertIn("Usage:", err)

    def test_wrong_arg_count_three(self):
        rc, err = self._main(["check_cocotb_xml.py", "a.xml", "b.xml"])
        self.assertEqual(rc, 2)
        self.assertIn("Usage:", err)

    def test_valid_passing_testcases(self):
        rc, _ = self._run_xml(
            '<testsuite><testcase name="a"/><testcase name="b"/></testsuite>'
        )
        self.assertEqual(rc, 0)

    def test_nested_testsuites(self):
        rc, _ = self._run_xml(
            "<testsuites><testsuite><testcase/></testsuite></testsuites>"
        )
        self.assertEqual(rc, 0)

    def test_empty_testsuite(self):
        rc, _ = self._run_xml("<testsuite/>")
        self.assertEqual(rc, 1)

    def test_failure_element(self):
        rc, _ = self._run_xml("<testsuite><testcase><failure/></testcase></testsuite>")
        self.assertEqual(rc, 1)

    def test_error_element(self):
        rc, _ = self._run_xml("<testsuite><testcase><error/></testcase></testsuite>")
        self.assertEqual(rc, 1)

    def test_mixed_pass_and_fail(self):
        rc, _ = self._run_xml(
            "<testsuite><testcase/><testcase><failure/></testcase></testsuite>"
        )
        self.assertEqual(rc, 1)

    def test_malformed_xml_raises_parse_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bad.xml"
            path.write_text("<testsuite><testcase>", encoding="utf8")
            with self.assertRaises(ET.ParseError):
                check_cocotb_xml.main(["check_cocotb_xml.py", str(path)])

    def test_nonexistent_file_raises_file_not_found(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing = str(Path(tmp) / "missing.xml")
            with self.assertRaises(FileNotFoundError):
                check_cocotb_xml.main(["check_cocotb_xml.py", missing])


class CheckCocotbXmlCliTests(unittest.TestCase):
    """subprocess.run CLI checks against the real script."""

    _SCRIPT = str(_SIM / "check_cocotb_xml.py")

    def _cli(self, *args):
        return subprocess.run(
            [sys.executable, self._SCRIPT, *args],
            capture_output=True,
            text=True,
            timeout=30,
        )

    def _cli_xml(self, xml_text):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "results.xml"
            path.write_text(xml_text, encoding="utf8")
            return self._cli(str(path))

    def test_cli_wrong_arg_count(self):
        proc = self._cli()
        self.assertEqual(proc.returncode, 2)
        self.assertIn("Usage:", proc.stderr)

    def test_cli_valid_passing(self):
        proc = self._cli_xml("<testsuite><testcase/></testsuite>")
        self.assertEqual(proc.returncode, 0)

    def test_cli_empty_testsuite(self):
        proc = self._cli_xml("<testsuite/>")
        self.assertEqual(proc.returncode, 1)

    def test_cli_failure_element(self):
        proc = self._cli_xml("<testsuite><testcase><failure/></testcase></testsuite>")
        self.assertEqual(proc.returncode, 1)

    def test_cli_malformed_nonzero(self):
        proc = self._cli_xml("<testsuite><testcase>")
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("ParseError", proc.stderr)

    def test_cli_nonexistent_nonzero(self):
        with tempfile.TemporaryDirectory() as tmp:
            proc = self._cli(str(Path(tmp) / "missing.xml"))
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("FileNotFoundError", proc.stderr)


class GenCompLutsCaseFnTests(unittest.TestCase):
    def test_case_fn_exact_format(self):
        # ASSUMPTION: synthetic 3-entry vector exercising index numbering and
        # the vals[0] default fallback (not a repo-derived LUT).
        vals = [7, 11, 13]
        expected = "\n".join(
            [
                "  function automatic logic [14:0] f(input int idx);",
                "    case (idx)",
                "      0: f = 15'd7;",
                "      1: f = 15'd11;",
                "      2: f = 15'd13;",
                "      default: f = 15'd7;",
                "    endcase",
                "  endfunction",
            ]
        )
        self.assertEqual(gen_comp_luts.case_fn("f", 15, vals), expected)

    def test_case_fn_32bit_width_and_default(self):
        # ASSUMPTION: synthetic values; default must repeat vals[0], not 0.
        vals = [2124350982, 5]
        expected = "\n".join(
            [
                "  function automatic logic [31:0] g(input int idx);",
                "    case (idx)",
                "      0: g = 32'd2124350982;",
                "      1: g = 32'd5;",
                "      default: g = 32'd2124350982;",
                "    endcase",
                "  endfunction",
            ]
        )
        self.assertEqual(gen_comp_luts.case_fn("g", 32, vals), expected)


class GenCompLutsOracleTests(unittest.TestCase):
    def test_frozen_oracle_anchors(self):
        cm = gen_comp_luts.cm
        self.assertEqual(cm.K_DB_Q, 1616142483)
        self.assertEqual(cm.K_EXP_Q, 356689313)
        self.assertEqual(max(cm.LOG_VAL), 32397)
        self.assertEqual(max(cm.LOG_SLP), 733)
        self.assertEqual(max(cm.EXP_VAL), 2124350982)
        self.assertEqual(max(cm.EXP_SLP), 23132666)

    def test_main_regenerates_committed_svh_in_temp_dir(self):
        committed = (_REPO / "fpga" / "rtl" / "comp_luts.svh").read_text(
            encoding="utf8"
        )
        with tempfile.TemporaryDirectory() as tmp:
            fake_fpga = Path(tmp)
            (fake_fpga / "rtl").mkdir()
            with mock.patch.object(gen_comp_luts, "_FPGA", fake_fpga):
                gen_comp_luts.main()
            generated = (fake_fpga / "rtl" / "comp_luts.svh").read_text(
                encoding="utf8"
            )
        # Line-for-line comparison (newline-agnostic: checkout may be CRLF).
        self.assertEqual(generated.splitlines(), committed.splitlines())


class _Recorder:
    """Records (args, kwargs) of each call; returns a fixed value."""

    def __init__(self, result):
        self.result = result
        self.calls = []

    def __call__(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        return self.result


class ScoreboardTemplateTests(unittest.TestCase):
    # ASSUMPTION: synthetic sample values and metric returns for exercising
    # pass/fail branches; not repo-derived thresholds. Repo defaults from
    # scoreboard_template.py are -118.0 dBFS RMS, -125.0 dBFS spur, 0.02 dB tol.
    Y_BIT = 100
    Y_F64 = 99.5

    def _run(self, *, y_rtl=None, sat=0, rms=-120.0, spur=-130.0, mask=True,
             idle=True, mag_tol=0.02):
        if y_rtl is None:
            y_rtl = self.Y_BIT
        dut = SimpleNamespace(sat_flag=SimpleNamespace(value=sat))
        sig = object()
        params = object()

        async def drive(d, s, p):
            drive.calls.append(((d, s, p), {}))
            return y_rtl

        drive.calls = []
        rec = {
            "drive": drive,
            "bit": _Recorder(self.Y_BIT),
            "f64": _Recorder(self.Y_F64),
            "rms": _Recorder(rms),
            "spur": _Recorder(spur),
            "mask": _Recorder(mask),
            "idle": _Recorder(idle),
        }
        asyncio.run(
            scoreboard_template.score_lti_block(
                dut,
                drive,
                rec["bit"],
                rec["f64"],
                sig,
                params,
                rms_dbfs_fn=rec["rms"],
                max_spur_dbfs_fn=rec["spur"],
                mag_mask_ok_fn=rec["mask"],
                idle_settles_fn=rec["idle"],
                tier2_mag_tol_db=mag_tol,
            )
        )
        return dut, sig, params, rec

    def test_happy_path_and_call_arguments(self):
        # ASSUMPTION: custom mag tolerance to prove keyword forwarding.
        mag_tol = 0.05
        dut, sig, params, rec = self._run(mag_tol=mag_tol)
        self.assertEqual(rec["drive"].calls, [((dut, sig, params), {})])
        self.assertEqual(rec["bit"].calls, [((sig, params), {})])
        self.assertEqual(rec["f64"].calls, [((sig, params), {})])
        diff = self.Y_BIT - self.Y_F64
        self.assertEqual(rec["rms"].calls, [((diff,), {})])
        self.assertEqual(rec["spur"].calls, [((diff,), {})])
        self.assertEqual(
            rec["mask"].calls,
            [((self.Y_BIT, self.Y_F64), {"tol_db": mag_tol})],
        )
        self.assertEqual(rec["idle"].calls, [((self.Y_BIT,), {})])

    def test_tier1_mismatch(self):
        with self.assertRaisesRegex(AssertionError, "TIER 1 FAIL"):
            self._run(y_rtl=self.Y_BIT + 1)

    def test_tier2_rms_at_limit_fails(self):
        with self.assertRaisesRegex(AssertionError, "TIER 2 FAIL"):
            self._run(rms=-118.0)

    def test_tier2_rms_above_limit_fails(self):
        with self.assertRaisesRegex(AssertionError, "TIER 2 FAIL"):
            self._run(rms=-100.0)

    def test_tier2_spur_at_limit_fails(self):
        with self.assertRaisesRegex(AssertionError, "TIER 2 FAIL"):
            self._run(spur=-125.0)

    def test_tier2_spur_above_limit_fails(self):
        with self.assertRaisesRegex(AssertionError, "TIER 2 FAIL"):
            self._run(spur=-120.0)

    def test_tier2_mag_mask_false_fails(self):
        with self.assertRaisesRegex(AssertionError, "TIER 2 FAIL"):
            self._run(mask=False)

    def test_saturation_flag_asserts(self):
        with self.assertRaisesRegex(AssertionError, "ASSERTION FAIL: saturation"):
            self._run(sat=1)

    def test_idle_settles_false_asserts(self):
        with self.assertRaisesRegex(AssertionError, "ASSERTION FAIL: idle"):
            self._run(idle=False)


if __name__ == "__main__":
    unittest.main()
