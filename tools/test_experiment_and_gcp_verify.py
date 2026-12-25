"""Offline unit tests for tools/experiment.py and tools/gcp_verify.py.

100% mocked: no network, no gcloud, no VM lifecycle, no sby execution, and
no writes to the real build/experiments/ tree. Python 3.12+.
"""

import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import call, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import experiment
import gcp_verify

SBY_NAME = "ptp_vcxo_pi_servo"
PREP = "prep -top ptp_vcxo_pi_servo"
BITWUZLA_LINE = "bmc: smtbmc --nomem bitwuzla"
CUTPOINT_LINES = [
    "bmc: select -assert-count 2 w:p_prod w:i_prod",
    "bmc: cutpoint w:p_prod w:i_prod",
    "bmc: check -assert",
]
ENGINES = ["smtbmc --nomem z3", "abc bmc3"]

SYNTHETIC_SBY = """\
[tasks]
bmc
cover

[options]
bmc: mode bmc
bmc: depth 8
cover: mode cover
cover: depth 4

[engines]
bmc: smtbmc --nomem bitwuzla
cover: smtbmc --nomem z3

[script]
bmc: read -formal demo.sv
cover: read -formal demo.sv
prep -top ptp_vcxo_pi_servo

[files]
demo.sv
"""


class ExperimentConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.real_sby = (ROOT / f"fpga/sim/{SBY_NAME}.sby").read_text()

    def _check_transform(self, source, engine):
        result = experiment.experiment_config(source, engine)
        lines = result.splitlines()
        prep_index = lines.index(PREP)
        self.assertEqual(lines[prep_index + 1:prep_index + 4], CUTPOINT_LINES)
        self.assertNotIn(BITWUZLA_LINE, lines)
        self.assertIn("bmc: " + engine, lines)
        self.assertEqual(lines.count("bmc: " + engine), 1)
        # Non-BMC tasks and sections stay intact.
        self.assertIn("cover: smtbmc --nomem z3", lines)
        self.assertIn("cover: mode cover", lines)
        self.assertEqual(result.split("[files]", 1)[1], source.split("[files]", 1)[1])
        for line in source.splitlines():
            if not line.startswith("bmc:") and line != PREP:
                self.assertIn(line, lines)
        return result

    def test_real_sby_both_engines(self):
        for engine in ENGINES:
            with self.subTest(engine=engine):
                self._check_transform(self.real_sby, engine)

    def test_synthetic_sby_both_engines(self):
        for engine in ENGINES:
            with self.subTest(engine=engine):
                self._check_transform(SYNTHETIC_SBY, engine)

    def test_missing_prep_rejected(self):
        source = SYNTHETIC_SBY.replace(PREP, "prep -top other_module")
        with self.assertRaises(ValueError):
            experiment.experiment_config(source, ENGINES[0])

    def test_duplicate_prep_rejected(self):
        source = SYNTHETIC_SBY.replace(PREP, PREP + "\n" + PREP)
        with self.assertRaises(ValueError):
            experiment.experiment_config(source, ENGINES[0])

    def test_missing_bmc_engine_line_rejected(self):
        source = SYNTHETIC_SBY.replace(BITWUZLA_LINE, "bmc: smtbmc --nomem z3")
        with self.assertRaises(ValueError):
            experiment.experiment_config(source, ENGINES[0])

    def test_duplicate_bmc_engine_line_rejected(self):
        source = SYNTHETIC_SBY.replace(BITWUZLA_LINE, BITWUZLA_LINE + "\n" + BITWUZLA_LINE)
        with self.assertRaises(ValueError):
            experiment.experiment_config(source, ENGINES[0])

    def test_bmc_engine_line_must_be_full_line(self):
        source = SYNTHETIC_SBY.replace(BITWUZLA_LINE, BITWUZLA_LINE + " ")
        with self.assertRaises(ValueError):
            experiment.experiment_config(source, ENGINES[0])


class ExperimentMainTests(unittest.TestCase):
    # ASSUMPTION: fixed fake timestamp so the experiment directory name is deterministic.
    FAKE_NS = 1700000000000000000

    def _run_main(self, extra_argv, sby_returncode):
        source = (ROOT / f"fpga/sim/{SBY_NAME}.sby").read_text()
        calls = []

        def fake_run(cmd, **kwargs):
            calls.append((cmd, kwargs))
            rc = sby_returncode if cmd and cmd[0] == "sby" else 0
            return SimpleNamespace(returncode=rc)

        with tempfile.TemporaryDirectory() as folder:
            tmp_root = Path(folder)
            sby_dir = tmp_root / "fpga" / "sim"
            sby_dir.mkdir(parents=True)
            (sby_dir / f"{SBY_NAME}.sby").write_text(source)
            with patch.object(experiment, "ROOT", tmp_root), \
                    patch.object(experiment.time, "time_ns", return_value=self.FAKE_NS), \
                    patch.object(experiment.subprocess, "run", side_effect=fake_run), \
                    patch.object(sys, "argv", ["experiment.py"] + extra_argv), \
                    contextlib.redirect_stdout(io.StringIO()):
                rc = experiment.main()
            out = tmp_root / "build" / "experiments" / str(self.FAKE_NS)
            config = out / "cut.sby"
            self.assertTrue(config.is_file())
            config_text = config.read_text()
            self.assertEqual(len(calls), 2)
            preflight_cmd, preflight_kwargs = calls[0]
            self.assertEqual(preflight_cmd, [sys.executable, "tools/verify.py",
                                             "preflight", "formal:" + SBY_NAME])
            self.assertEqual(preflight_kwargs, {"cwd": tmp_root, "check": True})
            sby_cmd, sby_kwargs = calls[1]
            self.assertEqual(sby_cmd, ["sby", "-f", "-d", str(out / "task"),
                                       str(config), "bmc"])
            self.assertEqual(sby_kwargs, {"cwd": tmp_root})
        return rc, config_text

    def test_default_engine_and_success_returncode(self):
        rc, config_text = self._run_main([], 0)
        self.assertEqual(rc, 0)
        source = (ROOT / f"fpga/sim/{SBY_NAME}.sby").read_text()
        self.assertEqual(config_text, experiment.experiment_config(source, ENGINES[0]))

    def test_nonzero_sby_returncode_propagates(self):
        rc, _ = self._run_main([], 1)
        self.assertEqual(rc, 1)

    def test_abc_bmc3_engine(self):
        rc, config_text = self._run_main(["--engine", "abc bmc3"], 0)
        self.assertEqual(rc, 0)
        self.assertIn("bmc: abc bmc3", config_text.splitlines())
        self.assertNotIn(BITWUZLA_LINE, config_text.splitlines())

    def test_invalid_engine_rejected_before_any_run(self):
        with tempfile.TemporaryDirectory() as folder:
            tmp_root = Path(folder)
            sby_dir = tmp_root / "fpga" / "sim"
            sby_dir.mkdir(parents=True)
            (sby_dir / f"{SBY_NAME}.sby").write_text(SYNTHETIC_SBY)
            with patch.object(experiment, "ROOT", tmp_root), \
                    patch.object(experiment.subprocess, "run") as run_mock, \
                    patch.object(sys, "argv", ["experiment.py", "--engine", "yices"]), \
                    contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as caught:
                    experiment.main()
            self.assertEqual(caught.exception.code, 2)
            run_mock.assert_not_called()
            self.assertFalse((tmp_root / "build" / "experiments").exists())


class ValidateTargetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        entries = json.loads(
            (ROOT / "tools/verification/fpga_verification.yaml").read_text())["targets"]
        cls.verilator_ids = []
        cls.non_verilator_rtl_ids = []
        for row in entries:
            if row["type"] != "rtl":
                continue
            if "SIM=verilator" in (ROOT / row["config"]).read_text():
                cls.verilator_ids.append(row["id"])
            else:
                cls.non_verilator_rtl_ids.append(row["id"])

    def test_accepts_every_registered_verilator_shard(self):
        self.assertTrue(self.verilator_ids)
        self.assertIn("rtl:cascade", self.verilator_ids)
        self.assertIn("rtl:crossbar_a", self.verilator_ids)
        for target in self.verilator_ids:
            with self.subTest(target=target):
                self.assertIsNone(gcp_verify.validate_target(target))

    def test_rejects_icarus_and_other_non_verilator_shards(self):
        self.assertIn("rtl:channel_meter_and_hit_det", self.non_verilator_rtl_ids)
        self.assertIn("rtl:ptp_vcxo_servo", self.non_verilator_rtl_ids)
        for target in self.non_verilator_rtl_ids:
            with self.subTest(target=target):
                with self.assertRaises(ValueError):
                    gcp_verify.validate_target(target)

    def test_rejects_group_alias(self):
        with self.assertRaises(ValueError):
            gcp_verify.validate_target("rtl:crossbar")

    def test_rejects_formal_targets(self):
        for target in ("formal:ptp_vcxo_pi_servo", "formal:compressor_core"):
            with self.subTest(target=target):
                with self.assertRaises(ValueError):
                    gcp_verify.validate_target(target)

    def test_rejects_unknown_and_malformed_targets(self):
        for target in ("rtl:does_not_exist", "rtl:foo;bar", "../etc", "",
                       "rtl:", "rtl:../escape", "RTL:cascade", "rtl:cascade ",
                       "rtl:cascade\n", "rtl:crossbar_a;rm -rf /"):
            with self.subTest(target=target):
                with self.assertRaises(ValueError):
                    gcp_verify.validate_target(target)


class CloudTests(unittest.TestCase):
    def test_gcloud_from_path(self):
        # ASSUMPTION: fake POSIX gcloud location; only the wiring is under test.
        cli = "/usr/bin/gcloud"
        with patch.object(gcp_verify.shutil, "which",
                          side_effect=lambda name: cli if name == "gcloud" else None), \
                patch.object(gcp_verify.subprocess, "run") as run_mock:
            gcp_verify.cloud("instances", "start", gcp_verify.VM)
        run_mock.assert_called_once_with(
            [cli, "compute", "instances", "start", gcp_verify.VM,
             gcp_verify.ZONE, "--quiet"],
            cwd=gcp_verify.ROOT, check=True)

    def test_gcloud_cmd_from_path(self):
        # ASSUMPTION: fake Windows gcloud.cmd location on PATH.
        cli = r"C:\sdk\bin\gcloud.cmd"
        with patch.object(gcp_verify.shutil, "which",
                          side_effect=lambda name: cli if name == "gcloud.cmd" else None), \
                patch.object(gcp_verify.subprocess, "run") as run_mock:
            gcp_verify.cloud("instances", "stop", gcp_verify.VM)
        run_mock.assert_called_once_with(
            [cli, "compute", "instances", "stop", gcp_verify.VM,
             gcp_verify.ZONE, "--quiet"],
            cwd=gcp_verify.ROOT, check=True)

    def test_windows_localappdata_fallback(self):
        # ASSUMPTION: fake LOCALAPPDATA root for the per-user Cloud SDK install.
        local = r"C:\Users\tester\AppData\Local"
        expected = str(Path(local) / "Google/Cloud SDK/google-cloud-sdk/bin/gcloud.cmd")
        with patch.object(gcp_verify.shutil, "which", return_value=None), \
                patch.object(gcp_verify.os, "name", "nt"), \
                patch.dict(gcp_verify.os.environ, {"LOCALAPPDATA": local}), \
                patch.object(Path, "is_file", return_value=True), \
                patch.object(gcp_verify.subprocess, "run") as run_mock:
            gcp_verify.cloud("ssh", gcp_verify.VM, "--command=true")
        run_mock.assert_called_once_with(
            [expected, "compute", "ssh", gcp_verify.VM, "--command=true",
             gcp_verify.ZONE, "--quiet"],
            cwd=gcp_verify.ROOT, check=True)

    def test_missing_gcloud_on_posix_raises(self):
        with patch.object(gcp_verify.shutil, "which", return_value=None), \
                patch.object(gcp_verify.os, "name", "posix"), \
                patch.object(gcp_verify.subprocess, "run") as run_mock:
            with self.assertRaises(RuntimeError):
                gcp_verify.cloud("instances", "start", gcp_verify.VM)
        run_mock.assert_not_called()

    def test_windows_fallback_missing_file_raises(self):
        with patch.object(gcp_verify.shutil, "which", return_value=None), \
                patch.object(gcp_verify.os, "name", "nt"), \
                patch.dict(gcp_verify.os.environ,
                           {"LOCALAPPDATA": r"C:\Users\tester\AppData\Local"}), \
                patch.object(Path, "is_file", return_value=False), \
                patch.object(gcp_verify.subprocess, "run") as run_mock:
            with self.assertRaises(RuntimeError):
                gcp_verify.cloud("instances", "start", gcp_verify.VM)
        run_mock.assert_not_called()

    def test_windows_without_localappdata_raises(self):
        with patch.object(gcp_verify.shutil, "which", return_value=None), \
                patch.object(gcp_verify.os, "name", "nt"), \
                patch.dict(gcp_verify.os.environ, {"LOCALAPPDATA": ""}), \
                patch.object(gcp_verify.subprocess, "run") as run_mock:
            with self.assertRaises(RuntimeError):
                gcp_verify.cloud("instances", "start", gcp_verify.VM)
        run_mock.assert_not_called()


class RunTests(unittest.TestCase):
    TARGET = "rtl:cascade"
    # ASSUMPTION: synthetic 40-char lowercase hex commit ID for offline tests.
    REV = "0123456789abcdef0123456789abcdef01234567"
    BUNDLE = Path("authoring.bundle")

    def test_invalid_target_rejected_before_cloud(self):
        with patch.object(gcp_verify, "cloud") as cloud_mock:
            with self.assertRaises(ValueError):
                gcp_verify.run("rtl:crossbar", self.BUNDLE, self.REV)
        cloud_mock.assert_not_called()

    def test_bad_revisions_rejected_before_cloud(self):
        bad = ["a" * 39, "a" * 41, "A" * 40, "g" * 40, self.REV + " ", ""]
        with patch.object(gcp_verify, "cloud") as cloud_mock:
            for revision in bad:
                with self.subTest(revision=revision):
                    with self.assertRaises(ValueError):
                        gcp_verify.run(self.TARGET, self.BUNDLE, revision)
        cloud_mock.assert_not_called()

    def test_happy_path_call_order(self):
        with patch.object(gcp_verify, "cloud") as cloud_mock:
            gcp_verify.run(self.TARGET, self.BUNDLE, self.REV)
        calls = cloud_mock.call_args_list
        self.assertEqual(len(calls), 5)
        self.assertEqual(calls[0], call("instances", "start", gcp_verify.VM))
        self.assertEqual(calls[1], call("ssh", gcp_verify.VM,
                                        "--command=sudo shutdown -h +120"))
        remote = f"mixer-{self.REV}.bundle"
        self.assertEqual(calls[2], call("scp", str(self.BUNDLE),
                                        gcp_verify.VM + ":~/" + remote))
        self.assertEqual(calls[3].args[0], "ssh")
        self.assertEqual(calls[3].args[1], gcp_verify.VM)
        script = calls[3].args[2]
        self.assertTrue(script.startswith("--command="))
        self.assertIn(f"python tools/verify.py check {self.TARGET}", script)
        self.assertIn(f"git checkout -q --detach {self.REV}", script)
        self.assertIn(f"git fetch ~/{remote} HEAD", script)
        self.assertEqual(calls[4], call("instances", "stop", gcp_verify.VM))

    def test_scp_failure_still_stops_vm(self):
        def side_effect(*args):
            if args[0] == "scp":
                raise RuntimeError("scp failed")

        with patch.object(gcp_verify, "cloud", side_effect=side_effect) as cloud_mock:
            with self.assertRaises(RuntimeError):
                gcp_verify.run(self.TARGET, self.BUNDLE, self.REV)
        self.assertEqual(cloud_mock.call_args_list[-1],
                         call("instances", "stop", gcp_verify.VM))
        self.assertEqual(cloud_mock.call_count, 4)

    def test_verify_ssh_failure_still_stops_vm(self):
        def side_effect(*args):
            if args[0] == "ssh" and "verify.py check" in args[2]:
                raise RuntimeError("verification failed")

        with patch.object(gcp_verify, "cloud", side_effect=side_effect) as cloud_mock:
            with self.assertRaises(RuntimeError):
                gcp_verify.run(self.TARGET, self.BUNDLE, self.REV)
        self.assertEqual(cloud_mock.call_args_list[-1],
                         call("instances", "stop", gcp_verify.VM))
        self.assertEqual(cloud_mock.call_count, 5)

    def test_start_failure_does_not_stop(self):
        def side_effect(*args):
            if args[0] == "instances" and args[1] == "start":
                raise RuntimeError("start failed")

        with patch.object(gcp_verify, "cloud", side_effect=side_effect) as cloud_mock:
            with self.assertRaises(RuntimeError):
                gcp_verify.run(self.TARGET, self.BUNDLE, self.REV)
        cloud_mock.assert_called_once_with("instances", "start", gcp_verify.VM)


class GcpMainTests(unittest.TestCase):
    TARGET = "rtl:cascade"
    # ASSUMPTION: synthetic 40-char lowercase hex HEAD for offline tests.
    REV = "0123456789abcdef0123456789abcdef01234567"

    def test_dirty_tree_exits_2_without_cloud(self):
        with patch.object(sys, "argv", ["gcp_verify.py", self.TARGET]), \
                patch.object(gcp_verify.subprocess, "check_output",
                             return_value=b" M tools/gcp_verify.py\n") as check_mock, \
                patch.object(gcp_verify.subprocess, "run") as run_mock, \
                patch.object(gcp_verify, "run") as gcp_run_mock, \
                patch.object(gcp_verify, "cloud") as cloud_mock, \
                contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit) as caught:
                gcp_verify.main()
        self.assertEqual(caught.exception.code, 2)
        check_mock.assert_called_once_with(["git", "status", "--porcelain"],
                                           cwd=gcp_verify.ROOT)
        run_mock.assert_not_called()
        gcp_run_mock.assert_not_called()
        cloud_mock.assert_not_called()

    def test_clean_tree_bundles_head_and_runs(self):
        def check_output(cmd, **kwargs):
            self.assertEqual(kwargs.get("cwd"), gcp_verify.ROOT)
            if cmd == ["git", "status", "--porcelain"]:
                return b""
            if cmd == ["git", "rev-parse", "HEAD"]:
                return self.REV + "\n"
            raise AssertionError(f"unexpected git call: {cmd}")

        with patch.object(sys, "argv", ["gcp_verify.py", self.TARGET]), \
                patch.object(gcp_verify.subprocess, "check_output",
                             side_effect=check_output), \
                patch.object(gcp_verify.subprocess, "run") as run_mock, \
                patch.object(gcp_verify, "run") as gcp_run_mock, \
                patch.object(gcp_verify, "cloud") as cloud_mock:
            gcp_verify.main()
        run_mock.assert_called_once()
        bundle_cmd = run_mock.call_args.args[0]
        self.assertEqual(bundle_cmd[:3], ["git", "bundle", "create"])
        self.assertEqual(bundle_cmd[4], "HEAD")
        self.assertEqual(run_mock.call_args.kwargs,
                         {"cwd": gcp_verify.ROOT, "check": True})
        bundle = Path(bundle_cmd[3])
        self.assertEqual(bundle.name, "authoring.bundle")
        gcp_run_mock.assert_called_once_with(self.TARGET, bundle, self.REV)
        cloud_mock.assert_not_called()

    def test_invalid_target_rejected_before_git(self):
        with patch.object(sys, "argv", ["gcp_verify.py", "rtl:crossbar"]), \
                patch.object(gcp_verify.subprocess, "check_output") as check_mock, \
                patch.object(gcp_verify, "cloud") as cloud_mock:
            with self.assertRaises(ValueError):
                gcp_verify.main()
        check_mock.assert_not_called()
        cloud_mock.assert_not_called()


if __name__ == "__main__":
    unittest.main()
