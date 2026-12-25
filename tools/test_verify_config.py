#!/usr/bin/env python3
"""Offline, fully mocked unit tests for tools/verify_config.py (Python 3.12+)."""
from __future__ import annotations

import contextlib
import hashlib
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import verify_config  # noqa: E402

# ASSUMPTION: synthetic archive payload; real OSS CAD archives are never
# downloaded or extracted by these tests.
SYNTHETIC_ARCHIVE = b"synthetic oss-cad-suite archive bytes for unit tests\n"
SYNTHETIC_DIGEST = hashlib.sha256(SYNTHETIC_ARCHIVE).hexdigest()

TOOL_FLAGS = {
    "yosys": ["-V"],
    "iverilog": ["-V"],
    "yosys-abc": ["-c", "version"],
}


def _fake_sys(prefix="/venv", base_prefix="/base", executable="/venv/bin/python"):
    # ASSUMPTION: fake venv paths; only equality of prefix/base_prefix and the
    # executable string matter to verify_config.install().
    return SimpleNamespace(prefix=prefix, base_prefix=base_prefix, executable=executable)


def _archive_name(system: str) -> str:
    release = verify_config.LOCK["release"]
    return f"oss-cad-suite-{system.lower()}-x64-{release.replace('-', '')}.tgz"


class TestLockSchema(unittest.TestCase):
    def test_required_keys_present(self) -> None:
        for key in ("release", "linux", "windows", "python", "packages", "tools"):
            self.assertIn(key, verify_config.LOCK)

    def test_digests_are_sha256_hex(self) -> None:
        for key in ("linux", "windows"):
            self.assertRegex(verify_config.LOCK[key], r"^[0-9a-f]{64}$")

    def test_packages_and_tools_nonempty(self) -> None:
        self.assertGreater(len(verify_config.LOCK["packages"]), 0)
        self.assertGreater(len(verify_config.LOCK["tools"]), 0)
        for mapping in (verify_config.LOCK["packages"], verify_config.LOCK["tools"]):
            for name, version in mapping.items():
                self.assertIsInstance(name, str)
                self.assertIsInstance(version, str)
                self.assertTrue(version)


class TestInstall(unittest.TestCase):
    @contextlib.contextmanager
    def _install_env(self, system, *, digest=SYNTHETIC_DIGEST, preexisting=False,
                     archive_bytes=SYNTHETIC_ARCHIVE):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        archive = root / "build/cad" / _archive_name(system)
        if preexisting:
            archive.parent.mkdir(parents=True, exist_ok=True)
            archive.write_bytes(archive_bytes)

        def fake_run(cmd, **kwargs):
            if cmd[0] == "curl":
                Path(cmd[cmd.index("-o") + 1]).write_bytes(archive_bytes)
            return subprocess.CompletedProcess(cmd, 0)

        with mock.patch.object(verify_config, "ROOT", root), \
             mock.patch.object(verify_config, "sys", _fake_sys()), \
             mock.patch("verify_config.platform.python_version",
                       return_value=verify_config.LOCK["python"]), \
             mock.patch("verify_config.platform.system", return_value=system), \
             mock.patch.dict(verify_config.LOCK, {system.lower(): digest}), \
             mock.patch("verify_config.subprocess.run", side_effect=fake_run) as run:
            yield root, archive, run

    def test_python_version_mismatch_even_in_venv(self) -> None:
        with mock.patch.object(verify_config, "sys", _fake_sys()), \
             mock.patch("verify_config.platform.python_version", return_value="0.0.0"), \
             mock.patch("verify_config.subprocess.run") as run:
            with self.assertRaisesRegex(ValueError, re.escape(verify_config.LOCK["python"])):
                verify_config.install()
        run.assert_not_called()

    def test_requires_active_virtualenv(self) -> None:
        with mock.patch.object(verify_config, "sys",
                               _fake_sys(prefix="/same", base_prefix="/same")), \
             mock.patch("verify_config.platform.python_version",
                       return_value=verify_config.LOCK["python"]), \
             mock.patch("verify_config.subprocess.run") as run:
            with self.assertRaisesRegex(ValueError, "virtual environment"):
                verify_config.install()
        run.assert_not_called()

    def _assert_happy_path(self, system: str) -> None:
        with self._install_env(system) as (root, archive, run):
            verify_config.install()

        self.assertEqual(run.call_count, 3)
        pip_call, curl_call, tar_call = run.call_args_list

        expected_packages = [f"{k}=={v}" for k, v in verify_config.LOCK["packages"].items()]
        self.assertEqual(pip_call.args[0],
                         ["/venv/bin/python", "-m", "pip", "install", *expected_packages])
        self.assertIs(pip_call.kwargs["check"], True)
        for pkg in expected_packages:
            self.assertIn(pkg, pip_call.args[0])

        release = verify_config.LOCK["release"]
        expected_url = (
            "https://github.com/YosysHQ/oss-cad-suite-build/releases/download/"
            f"{release}/{archive.name}"
        )
        self.assertEqual(curl_call.args[0],
                         ["curl", "-fL", "--retry", "3", "-o", str(archive), expected_url])
        self.assertIs(curl_call.kwargs["check"], True)
        self.assertIn(release, curl_call.args[0][-1])
        self.assertEqual(archive.name, _archive_name(system))

        self.assertEqual(tar_call.args[0],
                         ["tar", "-xzf", str(archive), "-C", str(root / "build/cad")])
        self.assertIs(tar_call.kwargs["check"], True)
        self.assertEqual(archive.read_bytes(), SYNTHETIC_ARCHIVE)

    def test_happy_path_windows(self) -> None:
        self._assert_happy_path("Windows")

    def test_happy_path_linux(self) -> None:
        self._assert_happy_path("Linux")

    def test_existing_archive_skips_download(self) -> None:
        with self._install_env("Linux", preexisting=True) as (root, archive, run):
            verify_config.install()
        commands = [call.args[0] for call in run.call_args_list]
        self.assertFalse(any(cmd[0] == "curl" for cmd in commands))
        self.assertEqual(
            commands,
            [["/venv/bin/python", "-m", "pip", "install",
              *[f"{k}=={v}" for k, v in verify_config.LOCK["packages"].items()]],
             ["tar", "-xzf", str(archive), "-C", str(root / "build/cad")]],
        )

    def test_digest_mismatch_existing_archive(self) -> None:
        other_digest = hashlib.sha256(b"not the locked archive").hexdigest()
        with self._install_env("Linux", digest=other_digest, preexisting=True) as (_, _, run):
            with self.assertRaisesRegex(ValueError, "OSS CAD archive digest mismatch"):
                verify_config.install()
        commands = [call.args[0] for call in run.call_args_list]
        self.assertFalse(any(cmd[0] == "tar" for cmd in commands))
        self.assertFalse(any(cmd[0] == "curl" for cmd in commands))

    def test_digest_mismatch_after_download(self) -> None:
        other_digest = hashlib.sha256(b"not the locked archive").hexdigest()
        with self._install_env("Windows", digest=other_digest) as (_, _, run):
            with self.assertRaisesRegex(ValueError, "OSS CAD archive digest mismatch"):
                verify_config.install()
        commands = [call.args[0] for call in run.call_args_list]
        self.assertTrue(any(cmd[0] == "curl" for cmd in commands))
        self.assertFalse(any(cmd[0] == "tar" for cmd in commands))


class TestVersions(unittest.TestCase):
    def setUp(self) -> None:
        verify_config.versions.cache_clear()

    def tearDown(self) -> None:
        verify_config.versions.cache_clear()

    @contextlib.contextmanager
    def _versions_env(self, *, python_version=None, package_versions=None,
                      which=None, tool_run=None, system="Linux"):
        python_version = python_version or verify_config.LOCK["python"]
        package_versions = package_versions or (
            lambda pkg: verify_config.LOCK["packages"][pkg])
        # ASSUMPTION: fake POSIX tool paths; only truthiness of shutil.which
        # matters to verify_config.versions().
        which = which or (lambda name: "/usr/bin/" + name)

        def default_tool_run(cmd, **kwargs):
            name = "verilator" if cmd[0] == "verilator_bin" else cmd[0]
            expected = verify_config.LOCK["tools"][name]
            # ASSUMPTION: synthetic version banner; real tools only need to
            # print the expected substring on some line.
            return subprocess.CompletedProcess(cmd, 0, stdout=f"{name} {expected}\n",
                                               stderr="")

        tool_run = tool_run or default_tool_run
        with mock.patch("verify_config.platform.python_version",
                       return_value=python_version), \
             mock.patch("verify_config.platform.system", return_value=system), \
             mock.patch("verify_config.importlib.metadata.version",
                       side_effect=package_versions), \
             mock.patch("verify_config.shutil.which", side_effect=which), \
             mock.patch("verify_config.subprocess.run", side_effect=tool_run) as run:
            yield run

    def test_happy_path(self) -> None:
        with self._versions_env() as run:
            actual = verify_config.versions()

        self.assertEqual(actual["python"], verify_config.LOCK["python"])
        self.assertEqual(actual["platform"], "Linux")
        for pkg, ver in verify_config.LOCK["packages"].items():
            self.assertEqual(actual[pkg], ver)
        for tool, expected in verify_config.LOCK["tools"].items():
            self.assertIn(expected, actual[tool])

        self.assertEqual(run.call_count, len(verify_config.LOCK["tools"]))
        seen = set()
        for call in run.call_args_list:
            cmd = call.args[0]
            name = cmd[0]
            seen.add(name)
            self.assertEqual(cmd, [name, *TOOL_FLAGS.get(name, ["--version"])])
            self.assertIs(call.kwargs["check"], True)
            self.assertIs(call.kwargs["capture_output"], True)
            self.assertIs(call.kwargs["text"], True)
            self.assertEqual(call.kwargs["errors"], "replace")
        self.assertEqual(seen, set(verify_config.LOCK["tools"]))
        self.assertIn("verilator", seen)  # shutil.which("verilator") is non-empty

    def test_verilator_fallback_when_not_on_path(self) -> None:
        def which(name):
            return None if name == "verilator" else "/usr/bin/" + name

        with self._versions_env(which=which) as run:
            actual = verify_config.versions()

        commands = [call.args[0] for call in run.call_args_list]
        self.assertIn(["verilator_bin", "--version"], commands)
        self.assertFalse(any(cmd[0] == "verilator" for cmd in commands))
        self.assertIn(verify_config.LOCK["tools"]["verilator"], actual["verilator"])

    def test_python_version_mismatch(self) -> None:
        with self._versions_env(python_version="0.0.0"):
            with self.assertRaisesRegex(ValueError, "python expected"):
                verify_config.versions()

    def test_package_version_mismatch(self) -> None:
        def package_versions(pkg):
            return "0.0.0" if pkg == "cocotb" else verify_config.LOCK["packages"][pkg]

        with self._versions_env(package_versions=package_versions):
            with self.assertRaisesRegex(ValueError, "cocotb expected"):
                verify_config.versions()

    def test_tool_output_missing_version(self) -> None:
        def tool_run(cmd, **kwargs):
            if cmd[0] == "yosys":
                return subprocess.CompletedProcess(cmd, 0, stdout="unrelated banner\n",
                                                   stderr="")
            name = "verilator" if cmd[0] == "verilator_bin" else cmd[0]
            expected = verify_config.LOCK["tools"][name]
            return subprocess.CompletedProcess(cmd, 0, stdout=f"{name} {expected}\n",
                                               stderr="")

        with self._versions_env(tool_run=tool_run):
            with self.assertRaisesRegex(ValueError, "yosys expected"):
                verify_config.versions()

    def test_cache_until_cleared(self) -> None:
        tool_count = len(verify_config.LOCK["tools"])
        with self._versions_env() as run:
            first = verify_config.versions()
            second = verify_config.versions()
            self.assertIs(first, second)
            self.assertEqual(run.call_count, tool_count)

            verify_config.versions.cache_clear()
            third = verify_config.versions()
            self.assertEqual(third, first)
            self.assertEqual(run.call_count, 2 * tool_count)


if __name__ == "__main__":
    unittest.main()
