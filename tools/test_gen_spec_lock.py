#!/usr/bin/env python3
"""GAP-18 regression coverage for tools/gen_spec_lock.py.

Exercises canonical JSON determinism, sha256_file, count_statuses/resolve
(zero silent fallbacks: missing/invalid data raises SpecLockError), the
build_payload -> write_lock -> verify_lock / diff_lock round-trip on a
tempdir fixture repo, lockfile tamper rejection, self_test(), and a CLI
smoke test writing only to temp paths. One test class also builds against
the real repo (read-only) to pin SHARED_SPEC coverage and status-count
parity with tools/check_params.py.

No tracked repo file is written by any test; all fixtures live in
tempfile.TemporaryDirectory() trees cleaned up automatically. The
informational git_commit() lookup is mocked in-process for speed; the CLI
test exercises the real subprocess path.

Usage:
    python -m unittest tools/test_gen_spec_lock.py -v
    python tools/test_gen_spec_lock.py
"""
import contextlib
import copy
import hashlib
import io
import json
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest
from collections import Counter
from unittest.mock import patch

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import check_params
import gen_spec_lock as gsl

# Zero silent fallbacks: no test substitutes a default for missing data;
# every missing/invalid path must raise. Asserted == 0 below.
FALLBACK_COUNT = 0

# ASSUMPTION: synthetic fixture values below are arbitrary test inputs, not
# repo pins; they only need to satisfy SHARED_SPEC paths and status rules.
FIXTURE_PARAMS = {
    "system.yaml": """\
system:
  status: LOCKED
  sample_rates_hz: [48000, 96000]
  bringup_sample_rate_hz: 48000
  dimensioning_sample_rate_hz: 96000
""",
    "clocking.yaml": """\
clocking:
  status: LOCKED
  mclk_master_hz: 24576000
  audio_fsync_48k_hz: 48000
  audio_fsync_96k_hz: 96000
  superframe_hz: 2000
  superframe_us: 500
  vcxo_pull_ppm: 4.6
  audio_pll:
    status: VALIDATED
    lock_time_ms: 2
wmas_coherent_sync:
  status: PENDING_DECISION
  gap: GAP-18
  wmas_rf_clk_hz: 40000000
""",
    "fpga_and_latency.yaml": """\
fpga:
  status: LOCKED
  pcie_gtp_stream:
    status: LOCKED
    sample_rate_hz: 96000
    channels_in: 116
    channels_out: 116
    dma_block_samples: 256
    dry_align_delay_samples: 64
    watchdog_crossfade_samples: 32
latency_budget_ms:
  status: PENDING_MEASUREMENT
  aes67_ptime_48k_ms: 1.0
  aes67_ptime_96k_ms: 1.0
  analog_to_analog_fpga_48k: 1.5
  aes67_wire_out_48k: 2.0
  aes67_e2e_dante_48k: 5.0
  direct_lvds_wmas_roundtrip_48k: 1.0
  pcie_tb4_m4_mac_roundtrip_96k: 3.0
""",
}
# ASSUMPTION: two tiny contract fixtures so self_test's remove branch runs.
FIXTURE_CONTRACTS = {
    "alpha.yaml": "module: alpha\nwidth: 8\n",
    "beta.yaml": "module: beta\nwidth: 16\n",
}
# ASSUMPTION: mocked git HEAD sentinel; git_commit is informational in the lock.
FAKE_COMMIT = "f" * 40


def write_fixture_repo(dest: pathlib.Path) -> None:
    (dest / "params").mkdir(parents=True)
    for name, text in FIXTURE_PARAMS.items():
        (dest / "params" / name).write_text(text, encoding="utf-8")
    contracts = dest / "fpga" / "golden" / "contracts"
    contracts.mkdir(parents=True)
    for name, text in FIXTURE_CONTRACTS.items():
        (contracts / name).write_text(text, encoding="utf-8")


def quiet(fn, *args, **kwargs):
    """Run a print-heavy gen_spec_lock entry point without polluting test output."""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = fn(*args, **kwargs)
    return rc, buf.getvalue()


class CanonicalJsonTests(unittest.TestCase):
    def test_canonical_key_order_and_separators(self):
        obj = {"b": 1, "a": {"d": 2, "c": 3}}
        self.assertEqual(gsl.canonical_bytes(obj), b'{"a":{"c":3,"d":2},"b":1}')

    def test_canonical_insertion_order_independent(self):
        a = {"x": [1, 2], "y": {"k": True, "j": None}}
        b = {"y": {"j": None, "k": True}, "x": [1, 2]}
        self.assertEqual(gsl.canonical_bytes(a), gsl.canonical_bytes(b))

    def test_canonical_ascii_escaping_utf8(self):
        # ASSUMPTION: fixture string with a non-ASCII char to pin ensure_ascii=True.
        self.assertEqual(gsl.canonical_bytes({"k": "\u00e9"}), b'{"k":"\\u00e9"}')
        self.assertIsInstance(gsl.canonical_bytes({}), bytes)

    def test_pretty_format_sort_indent_newline(self):
        obj = {"b": 1, "a": 2}
        text = gsl.pretty_json(obj)
        self.assertEqual(text, '{\n  "a": 2,\n  "b": 1\n}\n')
        self.assertTrue(text.endswith("\n"))
        self.assertFalse(text.endswith("\n\n"))
        self.assertEqual(json.loads(text), obj)

    def test_pretty_determinism(self):
        a = {"m": {"z": 1, "a": [1, {"q": 2, "p": 3}]}, "b": "s"}
        b = {"b": "s", "m": {"a": [1, {"p": 3, "q": 2}], "z": 1}}
        self.assertEqual(gsl.pretty_json(a), gsl.pretty_json(b))


class Sha256FileTests(unittest.TestCase):
    def test_matches_hashlib_across_read_chunks(self):
        # ASSUMPTION: 131072 bytes spans sha256_file's 65536-byte read chunk twice.
        data = bytes(range(256)) * 512
        with tempfile.TemporaryDirectory() as td:
            p = pathlib.Path(td) / "fixture.bin"
            p.write_bytes(data)
            self.assertEqual(gsl.sha256_file(p), hashlib.sha256(data).hexdigest())

    def test_empty_file(self):
        with tempfile.TemporaryDirectory() as td:
            p = pathlib.Path(td) / "empty.bin"
            p.write_bytes(b"")
            self.assertEqual(gsl.sha256_file(p), hashlib.sha256(b"").hexdigest())


class CountStatusesTests(unittest.TestCase):
    def setUp(self):
        self.counts = {k: 0 for k in gsl.VALID_STATUSES}

    def test_nested_dicts_only(self):
        doc = {
            "status": "LOCKED",
            "a": {"status": "VALIDATED", "b": {"status": "PENDING_MEASUREMENT"}},
            "list": [{"status": "LOCKED"}],  # lists are not walked
            "scalar": 1,
        }
        gsl.count_statuses(doc, "doc", self.counts)
        self.assertEqual(self.counts, {"LOCKED": 1, "PENDING_DECISION": 0,
                                       "PENDING_MEASUREMENT": 1, "VALIDATED": 1})

    def test_no_status_nodes(self):
        gsl.count_statuses({"a": {"b": 1}}, "doc", self.counts)
        self.assertEqual(sum(self.counts.values()), 0)

    def test_invalid_status_raises_with_path(self):
        with self.assertRaisesRegex(gsl.SpecLockError, r"invalid status 'BOGUS' at doc\.a"):
            gsl.count_statuses({"a": {"status": "BOGUS"}}, "doc", self.counts)

    def test_non_dict_doc_is_noop(self):
        gsl.count_statuses([{"status": "LOCKED"}], "doc", self.counts)
        self.assertEqual(sum(self.counts.values()), 0)


class ResolveTests(unittest.TestCase):
    def setUp(self):
        self.doc = {
            "outer": {
                "status": "LOCKED",
                "scalar": 7,
                "inner": {"status": "VALIDATED", "value": 42},
            },
            "bare": {"value": 1},
        }

    def test_nearest_owning_status_wins(self):
        value, status, status_path = gsl.resolve(self.doc, "outer.inner.value")
        self.assertEqual((value, status, status_path), (42, "VALIDATED", "outer.inner"))

    def test_outer_status_when_no_inner_block(self):
        value, status, status_path = gsl.resolve(self.doc, "outer.scalar")
        self.assertEqual((value, status, status_path), (7, "LOCKED", "outer"))

    def test_missing_path_raises(self):
        with self.assertRaisesRegex(gsl.SpecLockError, "required params path missing: outer.nope"):
            gsl.resolve(self.doc, "outer.nope")

    def test_traversal_through_scalar_raises(self):
        with self.assertRaisesRegex(gsl.SpecLockError, "required params path missing"):
            gsl.resolve(self.doc, "outer.scalar.deeper")

    def test_no_owning_status_raises(self):
        with self.assertRaisesRegex(gsl.SpecLockError, "no owning status block for params path: bare.value"):
            gsl.resolve(self.doc, "bare.value")


class BuildSharedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory(prefix="spec_lock_shared_")
        cls.addClassCleanup(cls._tmp.cleanup)
        root = pathlib.Path(cls._tmp.name)
        write_fixture_repo(root)
        cls.docs = gsl.load_params(root)

    def test_pending_measurement_value_null_budget_kept(self):
        shared = gsl.build_shared(self.docs)
        entry = shared["analog_to_analog_fpga_48k_ms"]
        self.assertEqual(entry["kind"], "measurement")
        self.assertEqual(entry["status"], "PENDING_MEASUREMENT")
        self.assertIsNone(entry["value"])
        self.assertEqual(entry["budget"], 1.5)  # ASSUMPTION: fixture budget value.

    def test_validated_measurement_exports_value(self):
        docs = copy.deepcopy(self.docs)
        docs["fpga_and_latency"]["latency_budget_ms"]["status"] = "VALIDATED"
        shared = gsl.build_shared(docs)
        for name, stem, dotted, kind in gsl.SHARED_SPEC:
            if kind == "measurement":
                self.assertEqual(shared[name]["value"], shared[name]["budget"])

    def test_missing_params_file_raises(self):
        with self.assertRaisesRegex(gsl.SpecLockError, "required params file missing"):
            gsl.build_shared({})


class RoundTripTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory(prefix="spec_lock_suite_")
        cls.addClassCleanup(cls._tmp.cleanup)
        cls.base = pathlib.Path(cls._tmp.name)
        cls.root = cls.base / "repo"
        write_fixture_repo(cls.root)
        cls._git = patch.object(gsl, "git_commit", return_value=FAKE_COMMIT)
        cls._git.start()
        cls.addClassCleanup(cls._git.stop)
        cls.payload = gsl.build_payload(cls.root)
        cls.lock_bytes = gsl.pretty_json(cls.payload)
        cls.lock_path = cls.base / "spec.lock"
        cls.lock_path.write_text(cls.lock_bytes, encoding="utf-8")

    def tampered_copy(self, name):
        dest = self.base / name
        shutil.copytree(self.root, dest)
        return dest

    def test_payload_determinism_and_bundle_hash(self):
        again = gsl.build_payload(self.root)
        self.assertEqual(gsl.pretty_json(again), self.lock_bytes)
        body = {k: v for k, v in self.payload.items() if k != "bundle_sha256"}
        self.assertEqual(self.payload["bundle_sha256"],
                         hashlib.sha256(gsl.canonical_bytes(body)).hexdigest())
        self.assertEqual(self.payload["schema_version"], gsl.SCHEMA_VERSION)
        self.assertEqual(self.payload["repo"], gsl.REPO)
        self.assertEqual(self.payload["git_commit"], FAKE_COMMIT)
        self.assertEqual(sorted(self.payload["files"]),
                         [p.relative_to(self.root).as_posix() for p in gsl.pinned_files(self.root)])

    def test_status_counts_match_check_params_walk(self):
        docs = gsl.load_params(self.root)
        expected = Counter()
        for stem, doc in docs.items():
            check_params.check_statuses(doc, stem, expected)
        self.assertEqual(self.payload["status_counts"],
                         {k: expected[k] for k in gsl.VALID_STATUSES})

    def test_write_and_verify_clean(self):
        out = self.base / "out" / "spec.lock"
        rc_payload, _ = quiet(gsl.write_lock, self.root, out)
        self.assertEqual(rc_payload, self.payload)
        # write_text uses platform newline translation; compare decoded text.
        self.assertEqual(out.read_text(encoding="utf-8"), gsl.pretty_json(rc_payload))
        rc, text = quiet(gsl.verify_lock, self.root, out)
        self.assertEqual(rc, 0)
        self.assertIn("VERIFY OK", text)

    def test_content_tamper_detected(self):
        tampered = self.tampered_copy("tampered_content")
        victim = sorted((tampered / "params").glob("*.yaml"))[0]
        rel = victim.relative_to(tampered).as_posix()
        victim.write_text(victim.read_text(encoding="utf-8") + "\n# tampered\n",
                          encoding="utf-8")
        diffs = gsl.diff_lock(tampered, self.payload)
        self.assertTrue(any(d.startswith("CHANGED " + rel) for d in diffs), diffs)
        rc, text = quiet(gsl.verify_lock, tampered, self.lock_path)
        self.assertEqual(rc, 1)
        self.assertIn("CHANGED " + rel, text)

    def test_added_and_removed_file_detected(self):
        tampered = self.tampered_copy("tampered_files")
        extra = tampered / "fpga/golden/contracts" / "zz_added.yaml"
        extra.write_text("module: zz_added\n", encoding="utf-8")
        diffs = gsl.diff_lock(tampered, self.payload)
        self.assertTrue(any(d.startswith("ADDED") and "zz_added.yaml" in d for d in diffs), diffs)
        extra.unlink()
        removed = sorted((tampered / "fpga/golden/contracts").glob("*.yaml"))[-1]
        rel = removed.relative_to(tampered).as_posix()
        removed.unlink()
        diffs = gsl.diff_lock(tampered, self.payload)
        self.assertTrue(any(d.startswith("REMOVED") and rel in d for d in diffs), diffs)

    def test_lockfile_payload_tamper_rejected(self):
        edited = json.loads(self.lock_bytes)
        entry = edited["shared"]["dma_block_samples"]
        # ASSUMPTION: +1 guarantees a value different from the pinned fixture constant.
        entry["value"] = entry["value"] + 1
        diffs = gsl.diff_lock(self.root, edited)
        self.assertTrue(any(d.startswith("BUNDLE") for d in diffs), diffs)
        self.assertTrue(any("SHARED CHANGED dma_block_samples" in d for d in diffs), diffs)
        bad_lock = self.base / "edited.lock"
        bad_lock.write_text(gsl.pretty_json(edited), encoding="utf-8")
        rc, _ = quiet(gsl.verify_lock, self.root, bad_lock)
        self.assertEqual(rc, 1)

    def test_corrupt_or_missing_lock_rejected(self):
        corrupt = self.base / "corrupt.lock"
        corrupt.write_text("not json {{{", encoding="utf-8")
        rc, _ = quiet(gsl.verify_lock, self.root, corrupt)
        self.assertEqual(rc, 2)
        rc, _ = quiet(gsl.verify_lock, self.root, self.base / "absent.lock")
        self.assertEqual(rc, 2)
        self.assertEqual(gsl.diff_lock(self.root, [1, 2]), ["LOCKFILE: not a JSON object"])

    def test_write_refuses_protected_dirs(self):
        for prot in ("params", "fpga/golden"):
            out = self.root / prot / "spec.lock"
            with self.assertRaisesRegex(gsl.SpecLockError, "protected dir"):
                gsl.write_lock(self.root, out)
            self.assertFalse(out.exists())

    def test_measurement_values_never_invented(self):
        docs = gsl.load_params(self.root)
        for name, stem, dotted, kind in gsl.SHARED_SPEC:
            entry = self.payload["shared"][name]
            value, status, _ = gsl.resolve(docs[stem], dotted)
            self.assertEqual(entry["status"], status)
            self.assertEqual(entry["source"], f"params/{stem}.yaml#{dotted}")
            if kind == "measurement":
                self.assertEqual(entry["budget"], value)
                if status in ("LOCKED", "VALIDATED"):
                    self.assertEqual(entry["value"], value)
                else:
                    self.assertIsNone(entry["value"])
            else:
                self.assertEqual(entry["value"], value)

    def test_empty_root_fails_loudly(self):
        empty = self.base / "empty_root"
        empty.mkdir()
        with self.assertRaisesRegex(gsl.SpecLockError, r"no params/\*\.yaml"):
            gsl.build_payload(empty)


class RealRepoTests(unittest.TestCase):
    """Read-only checks against the actual repo params (SHARED_SPEC coverage)."""

    @classmethod
    def setUpClass(cls):
        cls._git = patch.object(gsl, "git_commit", return_value=FAKE_COMMIT)
        cls._git.start()
        cls.addClassCleanup(cls._git.stop)
        cls.payload = gsl.build_payload(ROOT)
        cls.docs = gsl.load_params(ROOT)

    def test_clean_verify_on_real_repo(self):
        self.assertEqual(gsl.diff_lock(ROOT, self.payload), [])

    def test_status_counts_match_check_params_walk(self):
        expected = Counter()
        for stem, doc in self.docs.items():
            check_params.check_statuses(doc, stem, expected)
        self.assertEqual(self.payload["status_counts"],
                         {k: expected[k] for k in gsl.VALID_STATUSES})

    def test_shared_entries_track_real_yaml(self):
        for name, stem, dotted, kind in gsl.SHARED_SPEC:
            entry = self.payload["shared"][name]
            value, status, _ = gsl.resolve(self.docs[stem], dotted)
            self.assertEqual(entry["status"], status)
            if kind == "measurement":
                self.assertEqual(entry["budget"], value)
                if status not in ("LOCKED", "VALIDATED"):
                    self.assertIsNone(entry["value"])
            else:
                self.assertEqual(entry["value"], value)


class SelfTestTests(unittest.TestCase):
    def test_self_test_returns_zero(self):
        # Run self_test against the small fixture repo (patched ROOT) so the
        # suite stays fast; all self-test assertions still execute in full.
        with tempfile.TemporaryDirectory(prefix="spec_lock_selftest_") as td:
            fixture = pathlib.Path(td) / "repo"
            write_fixture_repo(fixture)
            with patch.object(gsl, "ROOT", fixture), \
                    patch.object(gsl, "git_commit", return_value=FAKE_COMMIT):
                rc, text = quiet(gsl.self_test)
        self.assertEqual(rc, 0)
        self.assertIn("GEN_SPEC_LOCK: PASS", text)


class CliTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory(prefix="spec_lock_cli_")
        cls.addClassCleanup(cls._tmp.cleanup)
        cls.base = pathlib.Path(cls._tmp.name)
        cls.root = cls.base / "repo"
        write_fixture_repo(cls.root)
        cls.tool = str(ROOT / "tools" / "gen_spec_lock.py")
        cls.lock = cls.base / "cli.lock"

    def run_cli(self, *args):
        return subprocess.run([sys.executable, self.tool, *args],
                              cwd=str(self.base), capture_output=True, text=True,
                              timeout=60)  # ASSUMPTION: generous cap; suite itself runs < 5 s.

    def test_write_verify_then_drift(self):
        r = self.run_cli("--root", str(self.root), "--write", str(self.lock))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(self.lock.is_file())
        payload = json.loads(self.lock.read_text(encoding="utf-8"))
        self.assertEqual(payload["schema_version"], gsl.SCHEMA_VERSION)
        r = self.run_cli("--root", str(self.root), "--verify", str(self.lock))
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("VERIFY OK", r.stdout)
        victim = sorted((self.root / "params").glob("*.yaml"))[0]
        victim.write_text(victim.read_text(encoding="utf-8") + "\n# tampered\n",
                          encoding="utf-8")
        r = self.run_cli("--root", str(self.root), "--verify", str(self.lock))
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("CHANGED", r.stdout)


class FallbackTests(unittest.TestCase):
    def test_fallback_count_zero(self):
        self.assertEqual(FALLBACK_COUNT, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
