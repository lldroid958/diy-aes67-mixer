#!/usr/bin/env python3
"""GAP-18: deterministic, hash-pinned `spec.lock` export for cross-project pinning.

Reads (never writes) `params/*.yaml` and `fpga/golden/contracts/*.yaml`, and emits a
canonical JSON lockfile that `diy-aes67-mixer`, `mixer-control`, `Quad-Link`, and `WMAS`
can pin so shared numerical budgets cannot drift silently (ECO-003 GAP-18).

Lockfile schema (schema_version 1):
  schema_version : 1
  repo           : "lldroid958/diy-aes67-mixer"
  git_commit     : `git rev-parse HEAD` at generation time, or "UNKNOWN" outside git
  files          : { "<repo-relative path>": "<sha256 of raw file bytes>" } for every
                   params/*.yaml and fpga/golden/contracts/*.yaml, sorted lexicographically
  status_counts  : LOCKED / PENDING_DECISION / PENDING_MEASUREMENT / VALIDATED node counts
                   across params/*.yaml (same walk semantics as tools/check_params.py)
  shared         : exported cross-project constants. Each entry carries:
                     kind   : "config" (design constant) | "measurement" (latency budget)
                     value  : YAML value for config; for measurement entries whose owning
                              block is PENDING_MEASUREMENT the measured value is null
                              (never invented) and the YAML design budget is kept in
                              "budget" so consumers can still dimension against it.
                     status : nearest owning YAML block status (verbatim)
                     source : "params/<file>.yaml#<dotted.path>"
  bundle_sha256  : SHA-256 over the compact canonical JSON (sort_keys, separators
                   (",", ":")) of the whole payload EXCLUDING bundle_sha256 itself.

The on-disk file is pretty canonical JSON (indent=2, sort_keys=True, trailing newline),
matching tools/export_json.py conventions. Same inputs + same git HEAD => identical bytes.

Modes:
  --write [PATH]   write lockfile (default build/export/spec.lock; never inside params/
                   or fpga/golden/). With no mode flag, behaves like --write default.
  --verify PATH    recompute hashes/counts/shared constants; exit 1 with an exact diff
                   list on any drift (changed/added/removed files, lockfile tamper,
                   shared-constant or status-count drift). git_commit is informational.
  --self-test      tempdir round-trip: determinism, clean verify, tamper detection on a
                   modified copy (content edit, added file, removed file, lock edit).
                   Prints GEN_SPEC_LOCK: PASS.

Pure Python 3 stdlib + pyyaml. No repo files are modified by any mode.
"""
import argparse
import hashlib
import json
import pathlib
import shutil
import subprocess
import sys
import tempfile

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
REPO = "lldroid958/diy-aes67-mixer"
SCHEMA_VERSION = 1
DEFAULT_OUT = ROOT / "build" / "export" / "spec.lock"
VALID_STATUSES = ("LOCKED", "PENDING_DECISION", "PENDING_MEASUREMENT", "VALIDATED")
FILE_GLOBS = ("params/*.yaml", "fpga/golden/contracts/*.yaml")
PROTECTED_DIRS = ("params", "fpga/golden")

# Exported shared constants: (export_name, params file stem, dotted path, kind).
# Values are pulled live from params/*.yaml -- nothing is duplicated here.
SHARED_SPEC = (
    ("sample_rates_hz",              "system",           "system.sample_rates_hz",                          "config"),
    ("bringup_sample_rate_hz",       "system",           "system.bringup_sample_rate_hz",                   "config"),
    ("dimensioning_sample_rate_hz",  "system",           "system.dimensioning_sample_rate_hz",              "config"),
    ("mclk_master_hz",               "clocking",         "clocking.mclk_master_hz",                         "config"),
    ("audio_fsync_48k_hz",           "clocking",         "clocking.audio_fsync_48k_hz",                     "config"),
    ("audio_fsync_96k_hz",           "clocking",         "clocking.audio_fsync_96k_hz",                     "config"),
    ("superframe_hz",                "clocking",         "clocking.superframe_hz",                          "config"),
    ("superframe_us",                "clocking",         "clocking.superframe_us",                          "config"),
    ("vcxo_pull_ppm",                "clocking",         "clocking.vcxo_pull_ppm",                          "config"),
    ("wmas_rf_clk_hz",               "clocking",         "wmas_coherent_sync.wmas_rf_clk_hz",               "config"),
    ("pcie_sample_rate_hz",          "fpga_and_latency", "fpga.pcie_gtp_stream.sample_rate_hz",             "config"),
    ("pcie_channels_in",             "fpga_and_latency", "fpga.pcie_gtp_stream.channels_in",                "config"),
    ("pcie_channels_out",            "fpga_and_latency", "fpga.pcie_gtp_stream.channels_out",               "config"),
    ("dma_block_samples",            "fpga_and_latency", "fpga.pcie_gtp_stream.dma_block_samples",          "config"),
    ("dry_align_delay_samples",      "fpga_and_latency", "fpga.pcie_gtp_stream.dry_align_delay_samples",    "config"),
    ("watchdog_crossfade_samples",   "fpga_and_latency", "fpga.pcie_gtp_stream.watchdog_crossfade_samples", "config"),
    ("aes67_ptime_48k_ms",           "fpga_and_latency", "latency_budget_ms.aes67_ptime_48k_ms",            "config"),
    ("aes67_ptime_96k_ms",           "fpga_and_latency", "latency_budget_ms.aes67_ptime_96k_ms",            "config"),
    ("analog_to_analog_fpga_48k_ms", "fpga_and_latency", "latency_budget_ms.analog_to_analog_fpga_48k",     "measurement"),
    ("aes67_wire_out_48k_ms",        "fpga_and_latency", "latency_budget_ms.aes67_wire_out_48k",            "measurement"),
    ("aes67_e2e_dante_48k_ms",       "fpga_and_latency", "latency_budget_ms.aes67_e2e_dante_48k",           "measurement"),
    ("direct_lvds_wmas_roundtrip_48k_ms", "fpga_and_latency", "latency_budget_ms.direct_lvds_wmas_roundtrip_48k", "measurement"),
    ("pcie_tb4_m4_mac_roundtrip_96k_ms",  "fpga_and_latency", "latency_budget_ms.pcie_tb4_m4_mac_roundtrip_96k",  "measurement"),
)


class SpecLockError(Exception):
    pass


def canonical_bytes(obj) -> bytes:
    """Compact canonical JSON used for hashing (deterministic across runs/platforms)."""
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode("utf-8")


def pretty_json(obj) -> str:
    """On-disk canonical form, matching tools/export_json.py (indent=2, sort_keys, newline)."""
    return json.dumps(obj, indent=2, sort_keys=True, ensure_ascii=True) + "\n"


def sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def git_commit(root: pathlib.Path) -> str:
    try:
        r = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=str(root),
            capture_output=True, text=True, timeout=10,
        )
        if r.returncode == 0 and r.stdout.strip():
            return r.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return "UNKNOWN"


def pinned_files(root: pathlib.Path):
    paths = []
    for pattern in FILE_GLOBS:
        paths.extend(root.glob(pattern))
    return sorted(set(paths), key=lambda p: p.relative_to(root).as_posix())


def load_params(root: pathlib.Path):
    docs = {}
    for p in sorted((root / "params").glob("*.yaml")):
        with open(p, "r", encoding="utf-8") as f:
            docs[p.stem] = yaml.safe_load(f) or {}
    if not docs:
        raise SpecLockError(f"no params/*.yaml found under {root}")
    return docs


def count_statuses(doc, path, counts):
    """Same walk semantics as tools/check_params.py: dicts only, count 'status' nodes."""
    if isinstance(doc, dict):
        if "status" in doc:
            st = doc["status"]
            if st not in VALID_STATUSES:
                raise SpecLockError(f"invalid status '{st}' at {path}")
            counts[st] += 1
        for k, v in doc.items():
            if isinstance(v, dict):
                count_statuses(v, f"{path}.{k}", counts)


def resolve(doc, dotted):
    """Return (value, nearest owning block status, status path) for a dotted params path."""
    cur = doc
    status = None
    status_path = None
    trail = []
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            raise SpecLockError(f"required params path missing: {dotted}")
        cur = cur[part]
        trail.append(part)
        if isinstance(cur, dict) and "status" in cur:
            status = cur["status"]
            status_path = ".".join(trail)
    if status is None:
        raise SpecLockError(f"no owning status block for params path: {dotted}")
    return cur, status, status_path


def build_shared(docs):
    shared = {}
    for name, stem, dotted, kind in SHARED_SPEC:
        if stem not in docs:
            raise SpecLockError(f"required params file missing: params/{stem}.yaml")
        value, status, status_path = resolve(docs[stem], dotted)
        entry = {
            "kind": kind,
            "status": status,
            "status_from": status_path,
            "source": f"params/{stem}.yaml#{dotted}",
        }
        if kind == "measurement":
            # Never invent a measurement: unmeasured => value null, YAML budget preserved.
            entry["value"] = value if status in ("LOCKED", "VALIDATED") else None
            entry["budget"] = value
        else:
            entry["value"] = value
        shared[name] = entry
    return shared


def build_payload(root: pathlib.Path):
    files = {p.relative_to(root).as_posix(): sha256_file(p) for p in pinned_files(root)}
    docs = load_params(root)
    counts = {k: 0 for k in VALID_STATUSES}
    for stem, doc in docs.items():
        count_statuses(doc, stem, counts)
    payload = {
        "schema_version": SCHEMA_VERSION,
        "repo": REPO,
        "git_commit": git_commit(root),
        "files": files,
        "status_counts": counts,
        "shared": build_shared(docs),
    }
    payload["bundle_sha256"] = hashlib.sha256(canonical_bytes(payload)).hexdigest()
    return payload


def diff_lock(root: pathlib.Path, lock):
    """Exact diff list between a lockfile payload and the current repo state."""
    diffs = []
    if not isinstance(lock, dict):
        return ["LOCKFILE: not a JSON object"]
    if lock.get("schema_version") != SCHEMA_VERSION:
        diffs.append(f"SCHEMA_VERSION: lock={lock.get('schema_version')!r} expected={SCHEMA_VERSION}")
    if lock.get("repo") != REPO:
        diffs.append(f"REPO: lock={lock.get('repo')!r} expected={REPO!r}")

    stored_bundle = lock.get("bundle_sha256")
    recomputed = hashlib.sha256(canonical_bytes({k: v for k, v in lock.items() if k != "bundle_sha256"})).hexdigest()
    if stored_bundle != recomputed:
        diffs.append(f"BUNDLE: lock={stored_bundle} recomputed={recomputed} (lockfile payload was edited)")

    try:
        current = build_payload(root)
    except SpecLockError as e:
        diffs.append(f"REPO: {e}")
        return diffs

    lock_files = lock.get("files", {})
    if not isinstance(lock_files, dict):
        diffs.append("FILES: lock 'files' is not an object")
        lock_files = {}
    cur_files = current["files"]
    for path in sorted(set(lock_files) | set(cur_files)):
        a, b = lock_files.get(path), cur_files.get(path)
        if a is None:
            diffs.append(f"ADDED   {path}: in repo, not in lock (sha256={b})")
        elif b is None:
            diffs.append(f"REMOVED {path}: in lock, not in repo (sha256={a})")
        elif a != b:
            diffs.append(f"CHANGED {path}: lock={a} repo={b}")

    for k in VALID_STATUSES:
        a = lock.get("status_counts", {}).get(k)
        b = current["status_counts"][k]
        if a != b:
            diffs.append(f"STATUS_COUNTS {k}: lock={a} repo={b}")

    lock_shared = lock.get("shared", {})
    if not isinstance(lock_shared, dict):
        diffs.append("SHARED: lock 'shared' is not an object")
        lock_shared = {}
    for name in sorted(set(lock_shared) | set(current["shared"])):
        a, b = lock_shared.get(name), current["shared"].get(name)
        if a is None:
            diffs.append(f"SHARED ADDED   {name}: in repo, not in lock")
        elif b is None:
            diffs.append(f"SHARED REMOVED {name}: in lock, not in repo")
        elif canonical_bytes(a) != canonical_bytes(b):
            diffs.append(f"SHARED CHANGED {name}: lock={json.dumps(a, sort_keys=True)} repo={json.dumps(b, sort_keys=True)}")
    return diffs


def write_lock(root: pathlib.Path, out: pathlib.Path):
    out = out.resolve()
    for prot in PROTECTED_DIRS:
        pdir = (root / prot).resolve()
        if pdir == out or pdir in out.parents:
            raise SpecLockError(f"refusing to write inside protected dir {prot}/: {out}")
    payload = build_payload(root)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(pretty_json(payload), encoding="utf-8")
    counts = payload["status_counts"]
    print(f"Wrote {out} ({len(payload['files'])} files pinned, git_commit={payload['git_commit'][:12]})")
    print(f"bundle_sha256={payload['bundle_sha256']}")
    print("status_counts: " + ", ".join(f"{k}={counts[k]}" for k in VALID_STATUSES))
    return payload


def verify_lock(root: pathlib.Path, path: pathlib.Path) -> int:
    try:
        lock = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as e:
        print(f"SPEC_LOCK: VERIFY FAIL (cannot read lockfile {path}: {e})")
        return 2
    diffs = diff_lock(root, lock)
    if diffs:
        print(f"SPEC_LOCK: VERIFY FAIL ({len(diffs)} drift item(s)):")
        for d in diffs:
            print(f"  {d}")
        return 1
    n = len(lock.get("files", {}))
    print(f"SPEC_LOCK: VERIFY OK ({n} files pinned, bundle_sha256={lock.get('bundle_sha256')})")
    if lock.get("git_commit") != git_commit(root):
        print("  note: git_commit differs from current HEAD (informational; hashes are the pin)")
    return 0


def self_test() -> int:
    with tempfile.TemporaryDirectory(prefix="spec_lock_test_") as td:
        base = pathlib.Path(td)
        clean = base / "clean"
        for sub in ("params", "fpga/golden/contracts"):
            src = ROOT / sub
            if src.is_dir():
                shutil.copytree(src, clean / sub)
        if not (clean / "params").is_dir():
            raise SpecLockError("self-test requires params/*.yaml in the repo")

        # 1. Determinism: two independent builds are byte-identical.
        b1 = pretty_json(build_payload(clean))
        b2 = pretty_json(build_payload(clean))
        assert b1 == b2, "non-deterministic lockfile bytes"
        lock_path = base / "spec.lock"
        lock_path.write_text(b1, encoding="utf-8")

        # 2. Clean verify passes.
        assert diff_lock(clean, json.loads(b1)) == [], "clean verify reported drift"

        # 3. Tamper: modified YAML copy must be detected with the exact path.
        tampered = base / "tampered"
        shutil.copytree(clean, tampered)
        victim = sorted((tampered / "params").glob("*.yaml"))[0]
        victim.write_text(victim.read_text(encoding="utf-8") + "\n# tampered\n", encoding="utf-8")
        d = diff_lock(tampered, json.loads(b1))
        assert any(x.startswith("CHANGED") and victim.name in x for x in d), f"content tamper missed: {d}"

        # 4. Tamper: added contract file must be detected.
        extra = tampered / "fpga/golden/contracts" / "zz_added.yaml"
        extra.parent.mkdir(parents=True, exist_ok=True)
        extra.write_text("module: zz_added\n", encoding="utf-8")
        d = diff_lock(tampered, json.loads(b1))
        assert any(x.startswith("ADDED") and "zz_added.yaml" in x for x in d), f"added file missed: {d}"

        # 5. Tamper: removed contract file must be detected.
        extra.unlink()
        contracts = sorted((tampered / "fpga/golden/contracts").glob("*.yaml"))
        if contracts:
            removed_name = contracts[-1].name
            contracts[-1].unlink()
            d = diff_lock(tampered, json.loads(b1))
            assert any(x.startswith("REMOVED") and removed_name in x for x in d), f"removed file missed: {d}"

        # 6. Tamper: edited lockfile payload (shared constant) must break the bundle hash.
        edited = json.loads(b1)
        edited["shared"]["dma_block_samples"]["value"] = 32
        d = diff_lock(clean, edited)
        assert any(x.startswith("BUNDLE") for x in d), f"lockfile tamper missed: {d}"
        assert any("SHARED CHANGED dma_block_samples" in x for x in d), f"shared drift missed: {d}"

    print("GEN_SPEC_LOCK: PASS (determinism, clean verify, content/add/remove tamper, lockfile tamper)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--write", nargs="?", const=str(DEFAULT_OUT), metavar="PATH",
                      help=f"write lockfile (default {DEFAULT_OUT})")
    mode.add_argument("--verify", metavar="PATH", help="verify a lockfile against the current repo")
    mode.add_argument("--self-test", action="store_true", help="tempdir round-trip + tamper self-test")
    ap.add_argument("--root", metavar="PATH", default=str(ROOT),
                    help="repo root to read (default: parent of tools/)")
    args = ap.parse_args()
    root = pathlib.Path(args.root).resolve()
    try:
        if args.self_test:
            return self_test()
        if args.verify:
            return verify_lock(root, pathlib.Path(args.verify).resolve())
        out = pathlib.Path(args.write) if args.write else DEFAULT_OUT
        if not out.is_absolute():
            out = pathlib.Path.cwd() / out
        write_lock(root, out)
        return 0
    except SpecLockError as e:
        print(f"SPEC_LOCK: ERROR {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
