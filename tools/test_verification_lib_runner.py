"""Unit tests for the verification_lib runner, metrics, regression and simulator helpers.

All filesystem side effects stay inside tempfile.TemporaryDirectory(); the real
repository build/ directory is never written. psutil is exercised only through
metrics.execute (repo verify-env pins it); the orphan check itself is stdlib.
"""
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from verification_lib import metrics, regression, results, simulator

# ASSUMPTION: test-only policy values mirroring the formal performance policy
# shape in tools/verification/policies.yaml (samples=3, warn_ratio=1.5, fail_ratio=3).
POLICY = dict(samples=3, warn_ratio=1.5, fail_ratio=3)
VERSIONS = {"python": "3.12.10"}  # ASSUMPTION: pinned toolchain.yaml python version.


def metrics_result(returncode=0, limit=None):
    # ASSUMPTION: synthetic measurements; only the fields results.run reads matter.
    return dict(runtime_seconds=0.25, peak_memory_mb=12.0, returncode=returncode, limit=limit)


def make_root(directory, kind, tasks=None, recipe="SIM=icarus\n"):
    root = Path(directory)
    config = ("fpga/sim/targets/unit.mk" if kind == "rtl" else "fpga/sim/unit.sby")
    (root / config).parent.mkdir(parents=True, exist_ok=True)
    (root / config).write_text(recipe, encoding="utf8")
    policies = root / "tools/verification/policies.yaml"
    policies.parent.mkdir(parents=True, exist_ok=True)
    policies.write_text(json.dumps({"performance": {kind: POLICY}}), encoding="utf8")
    entry = dict(id=kind + ":unit", type=kind, config=config, job_seconds=60)
    if tasks is not None:
        entry["tasks"] = tasks
    return root, entry


def runner_patches(entry, execute=None, collect=None, formal_status="PASS", record=None):
    execute = execute or (lambda *a, **k: metrics_result())
    return (
        patch.object(results, "versions", return_value=dict(VERSIONS)),
        patch.object(results.preflight, "check"),
        patch.object(results.metrics, "execute", side_effect=execute),
        patch.object(results.simulator, "command",
                     return_value=["make", "-f", entry["config"]]),
        patch.object(results.simulator, "collect",
                     side_effect=collect or (lambda *a, **k: [dict(name="t", failed=False, skipped=False)])),
        patch.object(results.formal, "status", return_value=formal_status),
        patch.object(results.regression, "record", side_effect=record),
    )


def run_isolated(entry, level="standard", execute=None, collect=None,
                 formal_status="PASS", record=None):
    """Run results.run against a fresh temp root with every external step mocked."""
    with tempfile.TemporaryDirectory() as directory:
        root, entry = make_root(directory, entry["type"], entry.get("tasks"),
                                entry.get("recipe", "SIM=icarus\n"))
        out = root / "out" / "run"
        plan = SimpleNamespace(hash16="0123456789abcdef")
        patches = runner_patches(entry, execute, collect, formal_status, record)
        for p in patches:
            p.start()
        try:
            result = results.run(root, entry, plan, out, level, 7)
        finally:
            for p in reversed(patches):
                p.stop()
        saved = json.loads((out / "result.json").read_text(encoding="utf8"))
        return result, saved, out


class SaveTests(unittest.TestCase):
    def test_atomic_write_utf8_newline_and_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "result.json"
            data = dict(status="PASS", note="caf\u00e9", tasks=[dict(task="bmc")])
            original = Path.replace
            seen = {}

            def spy(self, target):
                seen["src"] = self
                seen["text"] = self.read_text(encoding="utf8")
                return original(self, target)

            with patch.object(Path, "replace", spy):
                results.save(path, data)
            self.assertEqual(seen["src"], path.with_suffix(".tmp"))
            self.assertEqual(json.loads(seen["text"]), data)
            raw = path.read_bytes()
            self.assertTrue(raw.endswith(b"\n"))
            self.assertEqual(json.loads(raw.decode("utf8")), data)
            self.assertFalse(path.with_suffix(".tmp").exists())
            results.save(path, dict(status="FAIL"))
            self.assertEqual(json.loads(path.read_text(encoding="utf8")), dict(status="FAIL"))
            self.assertFalse(path.with_suffix(".tmp").exists())


class RunnerTests(unittest.TestCase):
    def test_quick_stops_after_preflight(self):
        entry = dict(type="rtl")
        result, saved, out = run_isolated(entry, level="quick")
        self.assertEqual(result["status"], "SKIPPED")
        self.assertEqual(result["tasks"], [])
        self.assertEqual(result["preflight"], "PASS")
        self.assertIn("quick", result["reason"])
        self.assertEqual(saved, result)
        self.assertFalse((out / "result.tmp").exists())

    def formal_entry(self):
        # ASSUMPTION: single formal task named "bmc" with a per-task timeout override.
        return dict(type="formal", tasks={"bmc": {"timeout": 30}})

    def test_formal_pass_max_step(self):
        lines = ("Checking assertions in step 4\n"
                 "Trying induction in step 17\n"
                 "Reached cover statement in step 9\n")

        def execute(cmd, root, stream, env, timeout, memory_mb=None):
            stream.write(lines)
            return metrics_result()

        result, saved, out = run_isolated(self.formal_entry(), execute=execute)
        task = result["tasks"][0]
        self.assertEqual(task["status"], "PASS")
        self.assertEqual(task["max_step_observed"], 17)
        self.assertEqual(task["command"],
                         ["sby", "-f", "-d", str(out / "bmc"), "fpga/sim/unit.sby", "bmc"])
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(saved, result)

    def test_formal_pass_without_step_lines(self):
        def execute(cmd, root, stream, env, timeout, memory_mb=None):
            stream.write("SBY finished without step output\n")
            return metrics_result()

        result, _, _ = run_isolated(self.formal_entry(), execute=execute)
        self.assertEqual(result["tasks"][0]["status"], "PASS")
        self.assertIsNone(result["tasks"][0]["max_step_observed"])

    def test_formal_timeout(self):
        result, saved, _ = run_isolated(
            self.formal_entry(), execute=lambda *a, **k: metrics_result(limit="wall time"))
        self.assertEqual(result["tasks"][0]["status"], "TIMEOUT")
        self.assertEqual(result["status"], "TIMEOUT")
        self.assertEqual(saved["status"], "TIMEOUT")

    def test_formal_undriven_bit_is_error(self):
        def execute(cmd, root, stream, env, timeout, memory_mb=None):
            stream.write("Warning: Treating undriven bit top.x as free.\n")
            return metrics_result()

        result, _, _ = run_isolated(self.formal_entry(), execute=execute)
        task = result["tasks"][0]
        self.assertEqual(task["status"], "ERROR")
        self.assertEqual(task["error"], "backend introduced undriven bits")
        self.assertEqual(result["status"], "ERROR")

    def test_formal_fail_propagates(self):
        result, saved, _ = run_isolated(self.formal_entry(), formal_status="FAIL")
        self.assertEqual(result["tasks"][0]["status"], "FAIL")
        self.assertEqual(result["status"], "FAIL")
        self.assertEqual(saved["status"], "FAIL")

    def test_rtl_pass(self):
        result, saved, _ = run_isolated(dict(type="rtl"))
        self.assertEqual(result["tasks"][0]["status"], "PASS")
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(saved, result)

    def test_rtl_failed_test(self):
        result, _, _ = run_isolated(
            dict(type="rtl"),
            collect=lambda *a, **k: [dict(name="t", failed=True, skipped=False)])
        self.assertEqual(result["tasks"][0]["status"], "FAIL")
        self.assertEqual(result["status"], "FAIL")

    def test_rtl_nonzero_returncode_is_error(self):
        result, _, _ = run_isolated(
            dict(type="rtl"), execute=lambda *a, **k: metrics_result(returncode=1))
        self.assertEqual(result["tasks"][0]["status"], "ERROR")
        self.assertEqual(result["status"], "ERROR")

    def test_rtl_skipped_test_is_error(self):
        result, _, _ = run_isolated(
            dict(type="rtl"),
            collect=lambda *a, **k: [dict(name="t", failed=False, skipped=True)])
        self.assertEqual(result["tasks"][0]["status"], "ERROR")
        self.assertEqual(result["status"], "ERROR")

    def test_performance_regression_marks_fail(self):
        def record(root, result, task, policy):
            task["runtime_seconds_regression"] = "FAIL"

        result, saved, _ = run_isolated(dict(type="rtl"), record=record)
        self.assertEqual(result["tasks"][0]["status"], "PASS")
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(result["performance"], "FAIL")
        self.assertEqual(saved["performance"], "FAIL")

    def test_performance_warn_or_ok_does_not_mark_fail(self):
        for verdict in ("WARN", "OK", "PENDING"):
            def record(root, result, task, policy, verdict=verdict):
                task["runtime_seconds_regression"] = verdict

            result, _, _ = run_isolated(dict(type="rtl"), record=record)
            self.assertEqual(result["status"], "PASS")
            self.assertNotIn("performance", result)

    def test_exceptions_record_error_and_still_save(self):
        for exc in (ValueError("bad value"), RuntimeError("bad run"), OSError("bad io")):
            with self.subTest(exc=type(exc).__name__):
                with tempfile.TemporaryDirectory() as directory:
                    root, entry = make_root(directory, "rtl")
                    out = root / "out" / "run"
                    plan = SimpleNamespace(hash16="0123456789abcdef")
                    patches = runner_patches(entry)
                    for p in patches:
                        p.start()
                    try:
                        with patch.object(results.preflight, "check", side_effect=exc):
                            result = results.run(root, entry, plan, out, "standard", 7)
                    finally:
                        for p in reversed(patches):
                            p.stop()
                    self.assertEqual(result["status"], "ERROR")
                    self.assertEqual(result["error"], str(exc))
                    self.assertEqual(result["tasks"], [])
                    saved = json.loads((out / "result.json").read_text(encoding="utf8"))
                    self.assertEqual(saved, result)
                    self.assertFalse((out / "result.tmp").exists())


class MetricsTests(unittest.TestCase):
    def execute(self, code, timeout=10, argv=()):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with (root / "stream.log").open("w") as stream:
                result = metrics.execute([sys.executable, "-c", code, *argv],
                                         root, stream, dict(os.environ), timeout)
            return result, (root / "stream.log").read_text(encoding="utf8")

    def test_normal_exit(self):
        # ASSUMPTION: 0.15 s sleep guarantees at least one memory sample on slow VMs.
        result, _ = self.execute("import time; time.sleep(0.15)")
        self.assertEqual(result["returncode"], 0)
        self.assertIsNone(result["limit"])
        self.assertGreaterEqual(result["runtime_seconds"], 0)
        self.assertGreater(result["peak_memory_mb"], 0)

    def test_nonzero_exit_preserved(self):
        result, _ = self.execute("import sys, time; time.sleep(0.1); sys.exit(3)")
        self.assertEqual(result["returncode"], 3)
        self.assertIsNone(result["limit"])

    def test_stdout_and_stderr_redirected(self):
        code = ("import sys, time; print('to-stdout'); "
                "print('to-stderr', file=sys.stderr); time.sleep(0.15)")
        result, text = self.execute(code)
        self.assertEqual(result["returncode"], 0)
        self.assertIn("to-stdout", text)
        self.assertIn("to-stderr", text)

    def test_wall_time_limit_kills(self):
        result, _ = self.execute("import time; time.sleep(30)", timeout=0.3)
        self.assertEqual(result["limit"], "wall time")
        self.assertNotEqual(result["returncode"], 0)
        self.assertGreater(result["peak_memory_mb"], 0)

    def test_timeout_kills_child_tree(self):
        # ASSUMPTION: 2 s wall limit covers two Python startups on a slow Windows
        # runner; the 30 s child sleep must never run to completion.
        child_code = (
            "import socket, sys, time, pathlib\n"
            "s = socket.socket()\n"
            "s.bind(('127.0.0.1', 0))\n"
            "s.listen(1)\n"
            "pathlib.Path(sys.argv[1]).write_text(str(s.getsockname()[1]))\n"
            "time.sleep(30)\n")
        parent_code = (
            "import os, pathlib, subprocess, sys, time\n"
            "child = subprocess.Popen([sys.executable, '-c', sys.argv[3], sys.argv[1]])\n"
            "deadline = time.monotonic() + 10\n"
            "while not pathlib.Path(sys.argv[1]).exists() and time.monotonic() < deadline:\n"
            "    time.sleep(0.02)\n"
            "pathlib.Path(sys.argv[2]).write_text(f'{os.getpid()} {child.pid}')\n"
            "time.sleep(30)\n")

        def listening(port):
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                    return True
            except OSError:
                return False

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            port_file, pid_file = root / "port.txt", root / "pids.txt"
            pids = []
            try:
                with (root / "stream.log").open("w") as stream:
                    result = metrics.execute(
                        [sys.executable, "-c", parent_code,
                         str(port_file), str(pid_file), child_code],
                        root, stream, dict(os.environ), 2)
                self.assertEqual(result["limit"], "wall time")
                self.assertTrue(port_file.is_file(), "child never started")
                self.assertTrue(pid_file.is_file(), "parent never recorded pids")
                port = int(port_file.read_text())
                pids = [int(p) for p in pid_file.read_text().split()]
                # ASSUMPTION: 3 s grace for the OS to reap the killed child's socket.
                deadline = time.monotonic() + 3
                while listening(port) and time.monotonic() < deadline:
                    time.sleep(0.05)
                self.assertFalse(listening(port), "child survived the process-tree kill")
            finally:
                for pid in pids:  # generous cleanup guard so no orphan lingers
                    try:
                        if os.name == "nt":
                            subprocess.run(["taskkill", "/F", "/PID", str(pid)],
                                           capture_output=True)
                        else:
                            os.kill(pid, signal.SIGKILL)
                    except OSError:
                        pass


class RegressionCompareTests(unittest.TestCase):
    def test_pending_below_sample_count(self):
        for samples in ([], [5], [5, 5]):
            self.assertEqual(regression.compare(samples, 5, POLICY), "PENDING")

    def test_warn_ratio_boundary(self):
        # baseline median([5, 5, 6]) == 5; warn threshold 5 * 1.5 == 7.5
        self.assertEqual(regression.compare([5, 5, 6], 7.49, POLICY), "OK")
        self.assertEqual(regression.compare([5, 5, 6], 7.5, POLICY), "WARN")

    def test_fail_ratio_boundary(self):
        # fail threshold 5 * 3 == 15; FAIL also needs a prior spike in samples
        self.assertEqual(regression.compare([5, 5, 6, 20], 14.99, POLICY), "WARN")
        self.assertEqual(regression.compare([5, 5, 6, 20], 15, POLICY), "FAIL")
        self.assertEqual(regression.compare([5, 5, 6, 15], 15, POLICY), "FAIL")

    def test_spike_then_recovery(self):
        self.assertEqual(regression.compare([5, 5, 6], 20, POLICY), "WARN")
        self.assertEqual(regression.compare([5, 5, 6, 20], 20, POLICY), "FAIL")
        self.assertEqual(regression.compare([5, 5, 6, 20], 5, POLICY), "OK")


class RegressionRecordTests(unittest.TestCase):
    def result(self):
        return dict(target="rtl:unit", configuration_hash="0123456789abcdef",
                    versions=dict(VERSIONS), seed=7)

    def test_write_and_read_history(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "build/verification").mkdir(parents=True)
            task = dict(task="simulation", runtime_seconds=1.0, peak_memory_mb=2.0)
            regression.record(root, self.result(), task, POLICY)
            self.assertEqual(task["runtime_seconds_regression"], "PENDING")
            self.assertEqual(task["peak_memory_mb_regression"], "PENDING")
            path = root / "build/verification/history.jsonl"
            rows = [json.loads(line) for line in path.read_text(encoding="utf8").splitlines()]
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["key"],
                             ["rtl:unit", "simulation", "0123456789abcdef", dict(VERSIONS), 7])
            self.assertEqual(rows[0]["runtime_seconds"], 1.0)
            self.assertEqual(rows[0]["peak_memory_mb"], 2.0)

    def test_key_matching_and_none_fields(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            history = root / "build/verification/history.jsonl"
            history.parent.mkdir(parents=True)
            result = self.result()
            key = [result["target"], "simulation", result["configuration_hash"],
                   result["versions"], result["seed"]]
            rows = [dict(key=key, runtime_seconds=v, peak_memory_mb=None) for v in (5, 5, 6)]
            rows.append(dict(key=key, runtime_seconds=None, peak_memory_mb=None))
            rows.append(dict(key=key[:4] + [8], runtime_seconds=1000, peak_memory_mb=None))
            history.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf8")
            task = dict(task="simulation", runtime_seconds=5, peak_memory_mb=None)
            regression.record(root, result, task, POLICY)
            # None samples and the mismatched seed are excluded: baseline is [5, 5, 6].
            self.assertEqual(task["runtime_seconds_regression"], "OK")
            self.assertNotIn("peak_memory_mb_regression", task)
            written = [json.loads(line) for line in history.read_text(encoding="utf8").splitlines()]
            self.assertEqual(len(written), len(rows) + 1)
            self.assertEqual(written[-1]["key"], key)
            self.assertEqual(written[-1]["runtime_seconds"], 5)
            self.assertIsNone(written[-1]["peak_memory_mb"])


class XmlInputsTests(unittest.TestCase):
    def test_accepts_build_xml(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            recipe = ("COCOTB_RESULTS_FILE=build/a.xml\n"
                      "COCOTB_RESULTS_FILE=build/b.xml\n")
            self.assertEqual(list(simulator.xml_inputs(root, recipe)),
                             [(root / "build/a.xml").resolve(),
                              (root / "build/b.xml").resolve()])

    def test_rejects_non_xml_and_escape(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for recipe in ("COCOTB_RESULTS_FILE=build/a.txt",
                           "COCOTB_RESULTS_FILE=../outside.xml"):
                with self.subTest(recipe=recipe):
                    with self.assertRaises(ValueError):
                        list(simulator.xml_inputs(root, recipe))


class CollectTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / "build").mkdir()
        self.out = self.root / "out"
        self.out.mkdir()

    def write_xml(self, name, body):
        path = self.root / "build" / name
        path.write_text(body, encoding="utf8")
        return path

    def test_passing(self):
        self.write_xml("a.xml", '<testsuite><testcase name="t1"/></testsuite>')
        tests = simulator.collect(self.root, "COCOTB_RESULTS_FILE=build/a.xml", self.out)
        self.assertEqual(len(tests), 1)
        self.assertFalse(tests[0]["failed"])
        self.assertFalse(tests[0]["skipped"])
        self.assertEqual(tests[0]["name"], "t1")
        self.assertTrue((self.out / "a.xml").is_file())

    def test_failure_and_error_markers(self):
        for marker in ("failure", "error"):
            with self.subTest(marker=marker):
                self.write_xml("a.xml", f'<testsuite><testcase name="t"><{marker}/></testcase></testsuite>')
                tests = simulator.collect(self.root, "COCOTB_RESULTS_FILE=build/a.xml", self.out)
                self.assertTrue(tests[0]["failed"])
                self.assertFalse(tests[0]["skipped"])

    def test_skipped(self):
        self.write_xml("a.xml", '<testsuite><testcase name="t"><skipped/></testcase></testsuite>')
        tests = simulator.collect(self.root, "COCOTB_RESULTS_FILE=build/a.xml", self.out)
        self.assertTrue(tests[0]["skipped"])
        self.assertFalse(tests[0]["failed"])

    def test_parse_error(self):
        self.write_xml("a.xml", "<testsuite><testcase>")
        with self.assertRaisesRegex(ValueError, "invalid results"):
            simulator.collect(self.root, "COCOTB_RESULTS_FILE=build/a.xml", self.out)

    def test_missing_file(self):
        with self.assertRaisesRegex(ValueError, "missing or stale"):
            simulator.collect(self.root, "COCOTB_RESULTS_FILE=build/a.xml", self.out)

    def test_stale_mtime(self):
        path = self.write_xml("a.xml", '<testsuite><testcase name="t"/></testsuite>')
        previous = {path.resolve(): path.stat().st_mtime_ns}
        with self.assertRaisesRegex(ValueError, "missing or stale"):
            simulator.collect(self.root, "COCOTB_RESULTS_FILE=build/a.xml", self.out, previous)

    def test_multi_xml_short_circuits_on_failure(self):
        self.write_xml("a.xml", '<testsuite><testcase name="t"><failure/></testcase></testsuite>')
        recipe = ("COCOTB_RESULTS_FILE=build/a.xml\n"
                  "COCOTB_RESULTS_FILE=build/b.xml\n")  # b.xml deliberately missing
        tests = simulator.collect(self.root, recipe, self.out)
        self.assertEqual([t["xml"] for t in tests], ["a.xml"])
        self.assertTrue(tests[0]["failed"])
        self.assertFalse((self.out / "b.xml").exists())


class CommandTests(unittest.TestCase):
    def command(self, recipe, name, platform, environ, git=None):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = "fpga/sim/targets/unit.mk"
            (root / config).parent.mkdir(parents=True)
            (root / config).write_text(recipe, encoding="utf8")
            with patch("os.name", name), patch("sys.platform", platform), \
                 patch("os.environ", environ), patch("shutil.which", return_value=git):
                return simulator.command(root, {"config": config})

    def test_windows_non_verilator_uses_python_wrapper(self):
        cmd = self.command("SIM=icarus\n", "nt", "win32", {})
        self.assertEqual(cmd, [sys.executable, "tools/verification_lib/simulator.py",
                               "fpga/sim/targets/unit.mk"])

    def test_windows_verilator_passes_verilator_root(self):
        # ASSUMPTION: representative OSS CAD Suite install path with backslashes.
        env = {"VERILATOR_ROOT": "C:\\oss-cad-suite\\share\\verilator"}
        cmd = self.command("SIM=verilator\n", "nt", "win32", env)
        self.assertEqual(cmd, ["make", "-f", "fpga/sim/targets/unit.mk",
                               "VERILATOR_ROOT=C:/oss-cad-suite/share/verilator"])

    def test_windows_verilator_adds_git_bash_shell(self):
        git = "C:/Program Files/Git/cmd/git.exe"
        cmd = self.command("SIM=verilator\n", "nt", "win32", {}, git=git)
        self.assertEqual(cmd[-1], "SHELL=C:/Program Files/Git/bin/bash.exe")

    def test_linux_icarus_uses_vvp_prefix(self):
        cmd = self.command("SIM=icarus\n", "posix", "linux", {})
        self.assertEqual(cmd, ["make", "-f", "fpga/sim/targets/unit.mk",
                               "SIM_CMD_PREFIX=python tools/verification_lib/simulator.py --vvp"])

    def test_linux_verilator_plain_make(self):
        cmd = self.command("SIM=verilator\n", "posix", "linux", {})
        self.assertEqual(cmd, ["make", "-f", "fpga/sim/targets/unit.mk"])


class NativeIcarusTests(unittest.TestCase):
    def recipe(self, commands):
        # native_icarus splits on "\nall:\n", so a preamble line must precede it.
        return "SHELL=/bin/sh\nall:\n" + "\n".join("\t" + line for line in commands) + "\n"

    def run_native(self, commands, run=None, check=None):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with patch("verification_lib.simulator.subprocess.run",
                       side_effect=run or (lambda *a, **k: None)) as mocked:
                simulator.native_icarus(root, self.recipe(commands))
            if check:
                check(root, mocked)

    def test_mkdir_and_iverilog(self):
        def check(root, mocked):
            self.assertTrue((root / "build").is_dir())
            calls = [c.args[0] for c in mocked.call_args_list]
            self.assertEqual(calls[0], ["iverilog", "-g2012", "-s", "top",
                                        "-o", "build/sim.vvp", "tb.sv"])
            self.assertEqual(calls[1], ["vvp", "build/sim.vvp"])
            self.assertEqual(calls[2][0], sys.executable)
            self.assertEqual(calls[2][1:], ["fpga/sim/check_cocotb_xml.py", "build/results.xml"])

        self.run_native([
            "mkdir -p build",
            "iverilog -g2012 -s top -o build/sim.vvp tb.sv",
            "vvp build/sim.vvp | tee build/tb.log",
            "python3 fpga/sim/check_cocotb_xml.py build/results.xml",
        ], check=check)

    def test_vvp_tee_and_grep_pass(self):
        def run(args, **kwargs):
            if args[0] == "vvp":
                kwargs["stdout"].write("TB_UNIT: PASS\n")

        def check(root, mocked):
            self.assertEqual((root / "build/tb.log").read_text(encoding="utf8"),
                             "TB_UNIT: PASS\n")

        self.run_native([
            "mkdir -p build",
            "vvp build/sim.vvp | tee build/tb.log",
            'grep -q "TB_UNIT: PASS" build/tb.log',
        ], run=run, check=check)

    def test_grep_missing_marker_raises(self):
        def run(args, **kwargs):
            if args[0] == "vvp":
                kwargs["stdout"].write("TB_UNIT: FAIL\n")

        with self.assertRaisesRegex(RuntimeError, "missing testbench PASS marker"):
            self.run_native([
                "mkdir -p build",
                "vvp build/sim.vvp | tee build/tb.log",
                'grep -q "TB_UNIT: PASS" build/tb.log',
            ], run=run)

    def test_grep_without_output_raises(self):
        with self.assertRaisesRegex(RuntimeError, "missing testbench PASS marker"):
            self.run_native([
                'grep -q "TB_UNIT: PASS" build/tb.log',
                "python3 fpga/sim/check_cocotb_xml.py build/results.xml",
            ])

    def test_make_dispatches_to_cocotb_icarus(self):
        line = ('$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" '
                'SIM=icarus SIM_BUILD=build/sim TOPLEVEL=top')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with patch("verification_lib.simulator.cocotb_icarus") as mocked, \
                 patch("verification_lib.simulator.subprocess.run"):
                simulator.native_icarus(root, self.recipe([
                    "mkdir -p build",
                    "vvp build/sim.vvp | tee build/tb.log",
                    line,
                    "python3 fpga/sim/check_cocotb_xml.py build/results.xml",
                ]))
            # Recipe lines after the first keep their leading make tab.
            mocked.assert_called_once_with(root, "\t" + line)

    def test_unexpected_command_raises(self):
        with self.assertRaises(ValueError):
            self.run_native([
                "rm -rf build",
                "python3 fpga/sim/check_cocotb_xml.py build/results.xml",
            ])

    def test_missing_icarus_gate_raises(self):
        with self.assertRaisesRegex(ValueError, "missing Icarus gate"):
            self.run_native(["mkdir -p build"])


class ShardsTests(unittest.TestCase):
    def test_real_repository_shards_are_disjoint_and_exhaustive(self):
        simulator.shards(ROOT)

    def make_shard_tree(self, root, tests, parts):
        sim = root / "fpga/sim"
        (sim / "targets").mkdir(parents=True)
        (sim / "test_tier1_crossbar.py").write_text(
            "".join(f"async def {name}():\n    pass\n" for name in tests), encoding="utf8")
        for prefix, names in parts.items():
            for part, case in zip(("a", "b"), names):
                (sim / "targets" / f"{prefix}_{part}.mk").write_text(
                    f"TESTCASE={case}\n", encoding="utf8")

    def test_missing_testcase_raises(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            # test_beta is unassigned and test_gamma is unknown to the testbench.
            self.make_shard_tree(root, ["test_alpha", "test_beta"],
                                 {"crossbar": ("test_alpha", "test_gamma"),
                                  "crossbar_wd": ("test_alpha", "test_beta")})
            with self.assertRaisesRegex(ValueError, "crossbar"):
                simulator.shards(root)

    def test_overlapping_testcase_raises(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.make_shard_tree(root, ["test_alpha", "test_beta"],
                                 {"crossbar": ("test_alpha,test_beta", "test_beta"),
                                  "crossbar_wd": ("test_alpha", "test_beta")})
            with self.assertRaisesRegex(ValueError, "crossbar"):
                simulator.shards(root)


if __name__ == "__main__":
    unittest.main()
