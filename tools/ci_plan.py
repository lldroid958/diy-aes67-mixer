#!/usr/bin/env python3
"""Content-addressed CI planner for diy-aes67-mixer (stdlib only).

Discovers RTL simulation targets (fpga/sim/targets/*.mk) and SymbiYosys formal
targets (fpga/sim/*.sby), traces per-target transitive dependencies (Makefiles,
SBY [files], SystemVerilog `include directives, generated LUTs, Python imports
and AST path references), computes CRLF-normalized 16-char SHA-256 cache keys,
and emits path-filtered run flags for GitHub Actions.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import re
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

if __package__:
    from .verification_lib.strength import verify_strength
    from .verification_lib.manifest import REGISTRY, validate
else:
    from verification_lib.strength import verify_strength
    from verification_lib.manifest import REGISTRY, validate

CACHE_VERSION = "v3"
SHARED_DEPS = (".github/workflows/ci.yml", "tools/ci_plan.py", REGISTRY, "tools/verification_lib/manifest.py", "tools/verify.py", "tools/verification_lib/preflight.py", "tools/verification/policies.yaml",
               "tools/verification_lib/simulator.py", "tools/verification_lib/formal.py",
               "tools/verification_lib/results.py", "tools/verification_lib/metrics.py",
               "tools/verification_lib/regression.py", "tools/verify_config.py",
               "tools/verification/elaborated.json", "tools/verification/toolchain.yaml")
IGNORED_TOP_DIRS = frozenset({"build", ".ci-cache", "__pycache__", ".git"})

_MAKE_VAR_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)\s*(?::=|=)\s*(.*)$")
_MAKE_REF_RE = re.compile(r"\$\(([A-Za-z_][A-Za-z0-9_]*)\)")
_MODULE_RE = re.compile(r"\bMODULE=([A-Za-z_][A-Za-z0-9_]*)\b")
_PATH_TOKEN_RE = re.compile(r"(?:fpga|tools|params)/[A-Za-z0-9_./-]+")

_SV_BLOCK_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)
_SV_LINE_COMMENT_RE = re.compile(r"//[^\n]*")
_SV_DIRECTIVE_RE = re.compile(
    r"^\s*`(ifdef|ifndef|elsif|else|endif|include)\b(.*)$",
    re.MULTILINE,
)
_SV_INCLUDE_ARG_RE = re.compile(r'"([^"]+)"')


@dataclass(frozen=True)
class TargetPlan:
    suite: str
    target: str
    hash16: str
    cache_key: str
    toolset: str
    gen_comp_luts: bool
    deps: tuple[str, ...] = field(default_factory=tuple)

    def to_matrix_entry(self) -> dict[str, object]:
        entry: dict[str, object] = {
            "target": self.target,
            "hash": self.hash16,
            "cache_key": self.cache_key,
            "gen_comp_luts": self.gen_comp_luts,
        }
        if self.suite == "rtl":
            entry["toolset"] = self.toolset
        return entry


def _to_rel_posix(path: Path, repo_root: Path) -> str | None:
    """Return repo-relative POSIX path if `path` is a real file inside `repo_root`."""
    try:
        resolved = path.resolve()
        root_resolved = repo_root.resolve()
        rel = resolved.relative_to(root_resolved)
    except ValueError:
        return None
    if not rel.parts or rel.parts[0] in IGNORED_TOP_DIRS:
        return None
    if not resolved.is_file():
        return None
    return rel.as_posix()


def _strip_make_comments(text: str) -> str:
    """Strip # comments outside single/double quotes."""
    out_lines: list[str] = []
    for line in text.split("\n"):
        in_single = False
        in_double = False
        cut = len(line)
        for i, ch in enumerate(line):
            if ch == "'" and not in_double:
                in_single = not in_single
            elif ch == '"' and not in_single:
                in_double = not in_double
            elif ch == "#" and not in_single and not in_double:
                cut = i
                break
        out_lines.append(line[:cut])
    return "\n".join(out_lines)


def _expand_make_vars(text: str, vars_map: dict[str, str]) -> str:
    """Iteratively expand $(VAR) references and strip CURDIR/PWD prefixes."""
    cur = text
    for _ in range(5):
        def _repl(match: re.Match[str]) -> str:
            name = match.group(1)
            if name in ("CURDIR", "PWD"):
                return ""
            return vars_map.get(name, match.group(0))

        nxt = _MAKE_REF_RE.sub(_repl, cur)
        if nxt == cur:
            break
        cur = nxt
    cur = cur.replace("$PWD/", "")
    cur = re.sub(r"(?<!\S)/+(fpga|tools|params)/", r"\1/", cur)
    cur = re.sub(r'(["\'=+])/+(fpga|tools|params)/', r"\1\2/", cur)
    return cur


def _strip_sv_comments(text: str) -> str:
    no_block = _SV_BLOCK_COMMENT_RE.sub(
        lambda m: "\n" * m.group(0).count("\n"),
        text,
    )
    return _SV_LINE_COMMENT_RE.sub("", no_block)


def trace_sv_includes(
    sv_path: Path,
    repo_root: Path,
    *,
    include_formal: bool,
    visited: set[str] | None = None,
) -> set[str]:
    """Recursively trace SystemVerilog `include directives.

    When include_formal is False, `include directives guarded by `ifdef FORMAL
    (or the `else branch of `ifndef FORMAL) are skipped so formal-only property
    edits do not invalidate RTL simulation caches.
    """
    if visited is None:
        visited = set()
    rel = _to_rel_posix(sv_path, repo_root)
    if rel is None or rel in visited:
        return set()
    visited.add(rel)

    deps: set[str] = {rel}
    raw = sv_path.read_bytes().replace(b"\r\n", b"\n").decode("utf-8", errors="replace")
    cleaned = _strip_sv_comments(raw)

    # Stack entries: (is_formal_guard, active_in_branch)
    # active_in_branch tracks whether this branch is considered reachable.
    stack: list[tuple[bool, bool]] = []

    def _is_active() -> bool:
        return all(active for _, active in stack)

    search_dirs = [
        sv_path.parent,
        repo_root / "fpga" / "rtl",
        repo_root / "fpga" / "sim",
        repo_root,
    ]

    for match in _SV_DIRECTIVE_RE.finditer(cleaned):
        directive = match.group(1)
        arg = match.group(2).strip()
        if directive == "ifdef":
            macro = arg.split()[0] if arg else ""
            if macro == "FORMAL":
                stack.append((True, include_formal))
            else:
                stack.append((False, True))
        elif directive == "ifndef":
            macro = arg.split()[0] if arg else ""
            if macro == "FORMAL":
                stack.append((True, not include_formal))
            else:
                stack.append((False, True))
        elif directive == "elsif":
            if stack:
                macro = arg.split()[0] if arg else ""
                if macro == "FORMAL":
                    stack[-1] = (True, include_formal)
                else:
                    stack[-1] = (False, True)
        elif directive == "else":
            if stack:
                is_formal, active = stack[-1]
                stack[-1] = (is_formal, (not active) if is_formal else True)
        elif directive == "endif":
            if stack:
                stack.pop()
        elif directive == "include" and _is_active():
            inc_match = _SV_INCLUDE_ARG_RE.search(arg)
            if not inc_match:
                continue
            inc_name = inc_match.group(1)
            for base in search_dirs:
                candidate = base / inc_name
                inc_rel = _to_rel_posix(candidate, repo_root)
                if inc_rel is not None:
                    deps.add(inc_rel)
                    deps.update(
                        trace_sv_includes(
                            candidate,
                            repo_root,
                            include_formal=include_formal,
                            visited=visited,
                        )
                    )
                    if inc_rel == "fpga/rtl/comp_luts.svh":
                        gen_py = repo_root / "fpga" / "sim" / "gen_comp_luts.py"
                        gen_rel = _to_rel_posix(gen_py, repo_root)
                        if gen_rel is not None:
                            deps.add(gen_rel)
                    break

    return deps


def _docstring_node_ids(tree: ast.AST) -> set[int]:
    """Collect AST node ids of module/class/function docstrings."""
    ids: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            if (
                node.body
                and isinstance(node.body[0], ast.Expr)
                and isinstance(node.body[0].value, ast.Constant)
                and isinstance(node.body[0].value.value, str)
            ):
                ids.add(id(node.body[0].value))
    return ids


def _extract_div_string_tail(node: ast.BinOp) -> list[str]:
    """Extract contiguous trailing string constants from a Path '/' chain."""
    parts: list[str] = []
    cur: ast.AST = node
    while isinstance(cur, ast.BinOp) and isinstance(cur.op, ast.Div):
        if isinstance(cur.right, ast.Constant) and isinstance(cur.right.value, str):
            parts.append(cur.right.value)
        else:
            break
        cur = cur.left
    if isinstance(cur, ast.Constant) and isinstance(cur.value, str):
        parts.append(cur.value)
    parts.reverse()
    return parts


def _resolve_module_file(mod_parts: list[str], search_roots: list[Path], repo_root: Path) -> str | None:
    if not mod_parts:
        return None
    rel_stem = Path(*mod_parts)
    for root in search_roots:
        for cand in (root / rel_stem.with_suffix(".py"), root / rel_stem / "__init__.py"):
            rel = _to_rel_posix(cand, repo_root)
            if rel is not None:
                return rel
    return None


def trace_python_deps(
    py_path: Path,
    repo_root: Path,
    visited: set[str] | None = None,
) -> set[str]:
    """Recursively trace local Python imports and AST-referenced repo files."""
    if visited is None:
        visited = set()
    rel = _to_rel_posix(py_path, repo_root)
    if rel is None or rel in visited:
        return set()
    visited.add(rel)

    deps: set[str] = {rel}
    src = py_path.read_bytes().replace(b"\r\n", b"\n").decode("utf-8", errors="replace")
    try:
        tree = ast.parse(src, filename=rel)
    except SyntaxError:
        return deps

    doc_ids = _docstring_node_ids(tree)
    import_roots = [
        py_path.parent,
        repo_root / "fpga" / "sim",
        repo_root / "fpga" / "golden",
        repo_root,
    ]
    div_roots = [
        py_path.parent,
        py_path.parent.parent,
        py_path.parent.parent.parent,
        repo_root,
    ]
    str_roots = [
        repo_root,
        py_path.parent,
        repo_root / "fpga",
    ]

    discovered_py: list[Path] = []

    def _add_file_rel(found_rel: str | None) -> None:
        if found_rel is None or found_rel in deps:
            return
        deps.add(found_rel)
        if found_rel.endswith(".py"):
            discovered_py.append(repo_root / found_rel)

    # Track child BinOp(Div) nodes so we inspect only outermost chains.
    inner_div_ids: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
            if isinstance(node.left, ast.BinOp) and isinstance(node.left.op, ast.Div):
                inner_div_ids.add(id(node.left))

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                found = _resolve_module_file(alias.name.split("."), import_roots, repo_root)
                _add_file_rel(found)
        elif isinstance(node, ast.ImportFrom):
            base_roots = import_roots
            if node.level and node.level > 0:
                anchor = py_path.parent
                for _ in range(node.level - 1):
                    anchor = anchor.parent
                base_roots = [anchor]
            mod_parts = node.module.split(".") if node.module else []
            if mod_parts:
                _add_file_rel(_resolve_module_file(mod_parts, base_roots, repo_root))
            for alias in node.names:
                if alias.name == "*":
                    continue
                _add_file_rel(
                    _resolve_module_file(mod_parts + [alias.name], base_roots, repo_root)
                )
        elif isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
            if id(node) in inner_div_ids:
                continue
            segs = _extract_div_string_tail(node)
            if not segs or any(not s or "\n" in s or any(c.isspace() for c in s) for s in segs):
                continue
            if any(s in ("..", ".") for s in segs):
                continue
            tail = Path(*segs)
            for root in div_roots:
                found = _to_rel_posix(root / tail, repo_root)
                if found is not None:
                    _add_file_rel(found)
                    break
        elif (
            isinstance(node, ast.Constant)
            and isinstance(node.value, str)
            and id(node) not in doc_ids
        ):
            val = node.value
            if (
                not val
                or len(val) > 200
                or "\n" in val
                or any(c.isspace() for c in val)
                or val.startswith(("/", "\\", "http://", "https://"))
            ):
                continue
            if "/" not in val and "." not in val:
                continue
            if val.startswith(".") or val.endswith("/"):
                continue
            # Require a file extension to avoid matching arbitrary dotted identifiers
            # unless it explicitly contains a path separator.
            if "/" not in val and Path(val).suffix not in (".py", ".yaml", ".yml", ".json", ".sv", ".svh", ".txt", ".md"):
                continue
            for root in str_roots:
                found = _to_rel_posix(root / val, repo_root)
                if found is not None:
                    _add_file_rel(found)
                    break

    for sub_py in discovered_py:
        deps.update(trace_python_deps(sub_py, repo_root, visited=visited))

    return deps


def _expand_all_transitive(seed_deps: set[str], repo_root: Path, *, include_formal: bool) -> set[str]:
    """Expand seed repo-relative files through SV includes, LUT gen, and Python AST."""
    deps = set(seed_deps)
    sv_visited: set[str] = set()
    py_visited: set[str] = set()

    while True:
        before = len(deps)
        for rel in sorted(deps):
            full = repo_root / rel
            if rel.endswith((".sv", ".svh")) and rel not in sv_visited:
                deps.update(
                    trace_sv_includes(
                        full,
                        repo_root,
                        include_formal=include_formal,
                        visited=sv_visited,
                    )
                )
            elif rel.endswith(".py") and rel not in py_visited:
                deps.update(trace_python_deps(full, repo_root, visited=py_visited))
            elif rel == "fpga/rtl/comp_luts.svh":
                gen_rel = _to_rel_posix(repo_root / "fpga" / "sim" / "gen_comp_luts.py", repo_root)
                if gen_rel is not None:
                    deps.add(gen_rel)
        if len(deps) == before:
            break
    return deps


def _add_shared_deps(deps: set[str], repo_root: Path) -> None:
    for rel in SHARED_DEPS:
        found = _to_rel_posix(repo_root / rel, repo_root)
        if found is not None:
            deps.add(found)


def parse_mk_target(mk_path: Path, repo_root: Path) -> tuple[str, set[str]]:
    """Parse a standalone target .mk recipe and return (toolset, transitive_deps)."""
    raw = mk_path.read_bytes().replace(b"\r\n", b"\n").decode("utf-8", errors="replace")
    joined = raw.replace("\\\n", " ")
    stripped = _strip_make_comments(joined)

    toolset = "sim"
    vars_map: dict[str, str] = {}
    for line in stripped.split("\n"):
        if line.startswith("\t"):
            continue
        m = _MAKE_VAR_RE.match(line.strip())
        if not m:
            continue
        name, val = m.group(1), m.group(2).strip()
        if name == "TOOLSET":
            toolset = val
        elif name not in ("SHELL", ".SHELLFLAGS"):
            vars_map[name] = val

    expanded = _expand_make_vars(stripped, vars_map)

    seed: set[str] = set()
    mk_rel = _to_rel_posix(mk_path, repo_root)
    if mk_rel is not None:
        seed.add(mk_rel)

    for tok in _PATH_TOKEN_RE.findall(expanded):
        found = _to_rel_posix(repo_root / tok, repo_root)
        if found is not None:
            seed.add(found)

    for mod_name in _MODULE_RE.findall(expanded):
        found = _to_rel_posix(repo_root / "fpga" / "sim" / f"{mod_name}.py", repo_root)
        if found is not None:
            seed.add(found)

    deps = _expand_all_transitive(seed, repo_root, include_formal=False)
    _add_shared_deps(deps, repo_root)
    return toolset, deps


def parse_sby_target(sby_path: Path, repo_root: Path) -> set[str]:
    """Parse a SymbiYosys .sby file's [files] section and return transitive deps."""
    raw = sby_path.read_bytes().replace(b"\r\n", b"\n").decode("utf-8", errors="replace")
    seed: set[str] = set()
    sby_rel = _to_rel_posix(sby_path, repo_root)
    if sby_rel is not None:
        seed.add(sby_rel)

    in_files = False
    for line in raw.split("\n"):
        clean = line.split("#", 1)[0].strip()
        if not clean:
            continue
        if clean.startswith("[") and clean.endswith("]"):
            in_files = clean.lower() == "[files]"
            continue
        if in_files:
            tokens = clean.split()
            src_tok = tokens[-1]
            found = _to_rel_posix(repo_root / src_tok, repo_root)
            if found is not None:
                seed.add(found)

    deps = _expand_all_transitive(seed, repo_root, include_formal=True)
    _add_shared_deps(deps, repo_root)
    return deps


def compute_target_hash(
    suite: str,
    target: str,
    deps: set[str],
    repo_root: Path,
    *,
    metadata: dict[str, object] | None = None,
) -> str:
    """Compute a deterministic CRLF-normalized 16-char SHA-256 hex digest."""
    h = hashlib.sha256()
    h.update(f"cache_version={CACHE_VERSION}\n".encode("utf-8"))
    h.update(f"suite={suite}\n".encode("utf-8"))
    h.update(f"target={target}\n".encode("utf-8"))
    if metadata:
        for key in sorted(metadata):
            h.update(f"meta:{key}={metadata[key]}\n".encode("utf-8"))
    for rel in sorted(deps):
        data = (repo_root / rel).read_bytes().replace(b"\r\n", b"\n")
        h.update(f"file:{rel}:{len(data)}\n".encode("utf-8"))
        h.update(data)
        h.update(b"\n")
    return h.hexdigest()[:16]


def discover_rtl_targets(repo_root: Path) -> list[TargetPlan]:
    targets_dir = repo_root / "fpga" / "sim" / "targets"
    plans: list[TargetPlan] = []
    for mk_path in sorted(targets_dir.glob("*.mk")):
        target = mk_path.stem
        toolset, deps = parse_mk_target(mk_path, repo_root)
        gen_comp_luts = "fpga/sim/gen_comp_luts.py" in deps
        meta = {"toolset": toolset, "gen_comp_luts": gen_comp_luts}
        hash16 = compute_target_hash("rtl", target, deps, repo_root, metadata=meta)
        plans.append(
            TargetPlan(
                suite="rtl",
                target=target,
                hash16=hash16,
                cache_key=f"rtl-{target}-{hash16}",
                toolset=toolset,
                gen_comp_luts=gen_comp_luts,
                deps=tuple(sorted(deps)),
            )
        )
    return plans


def discover_formal_targets(repo_root: Path) -> list[TargetPlan]:
    sim_dir = repo_root / "fpga" / "sim"
    plans: list[TargetPlan] = []
    for sby_path in sorted(sim_dir.rglob("*.sby")):
        if sby_path.parent != sim_dir:
            raise ValueError(f"unregistered nested formal configuration: {sby_path}")
        target = sby_path.stem
        deps = parse_sby_target(sby_path, repo_root)
        if target == "atomic_ctrl_regbank" and (repo_root / "tools/mutations.py").exists():
            deps.add("tools/mutations.py")
        gen_comp_luts = "fpga/sim/gen_comp_luts.py" in deps
        meta = {"toolset": "formal", "gen_comp_luts": gen_comp_luts}
        hash16 = compute_target_hash("formal", target, deps, repo_root, metadata=meta)
        plans.append(
            TargetPlan(
                suite="formal",
                target=target,
                hash16=hash16,
                cache_key=f"formal-{target}-{hash16}",
                toolset="formal",
                gen_comp_luts=gen_comp_luts,
                deps=tuple(sorted(deps)),
            )
        )
    return plans


def compute_run_flags(
    event: str,
    force_all: bool,
    changed_files: list[str] | None,
    rtl_targets: list[TargetPlan],
    formal_targets: list[TargetPlan],
) -> dict[str, bool]:
    """Compute path-filtered run flags for rtl, formal, and pdf jobs."""
    if force_all or event in ("push", "schedule", "workflow_dispatch") or changed_files is None:
        return {"run_rtl": True, "run_formal": True, "run_pdf": True}

    norm_changed = [p.replace("\\", "/") for p in changed_files]
    rtl_deps = set().union(*(t.deps for t in rtl_targets)) if rtl_targets else set()
    formal_deps = set().union(*(t.deps for t in formal_targets)) if formal_targets else set()
    shared_set = set(SHARED_DEPS)

    run_rtl = False
    run_formal = False
    run_pdf = False

    for path in norm_changed:
        if path in shared_set:
            run_rtl = True
            run_formal = True
            run_pdf = True
            continue
        if (
            path in rtl_deps
            or path.startswith(("fpga/rtl/", "fpga/sim/targets/", "fpga/golden/"))
        ):
            run_rtl = True
        if (
            path in formal_deps
            or (path.startswith("fpga/sim/") and path.endswith((".sby", "_formal.sv")))
        ):
            run_formal = True
        if path.startswith(("spec/", "params/")) or path == "Makefile":
            run_pdf = True

    return {"run_rtl": run_rtl, "run_formal": run_formal, "run_pdf": run_pdf}


def detect_changed_files(repo_root: Path, base_ref: str) -> list[str] | None:
    """Return changed files vs base_ref, or None on error (fail-open)."""
    if not base_ref:
        return None
    for ref in (f"origin/{base_ref}...HEAD", f"{base_ref}...HEAD"):
        try:
            proc = subprocess.run(
                ["git", "diff", "--name-only", ref],
                cwd=repo_root,
                check=True,
                capture_output=True,
                text=True,
            )
            return [line.strip() for line in proc.stdout.splitlines() if line.strip()]
        except (OSError, subprocess.CalledProcessError):
            continue
    return None


def build_plan(
    repo_root: Path,
    event: str = "pull_request",
    base_ref: str = "",
    force_all: bool = False,
    changed_files: list[str] | None = None,
) -> dict[str, object]:
    rtl_targets = discover_rtl_targets(repo_root)
    formal_targets = discover_formal_targets(repo_root)
    verify_strength(repo_root, formal_targets)
    ordered = validate(repo_root, rtl_targets + formal_targets)
    rtl_targets = [t for t in ordered if t.suite == "rtl"]
    formal_targets = [t for t in ordered if t.suite == "formal"]
    if changed_files is None and not force_all and event == "pull_request" and base_ref:
        changed_files = detect_changed_files(repo_root, base_ref)
    flags = compute_run_flags(event, force_all, changed_files, rtl_targets, formal_targets)
    if event == "pull_request" and not force_all and changed_files is not None:
        paths = {p.replace(chr(92), "/") for p in changed_files}
        rtl_targets = [t for t in rtl_targets if paths.intersection(t.deps)]
        formal_targets = [t for t in formal_targets if paths.intersection(t.deps)]
        flags.update(run_rtl=bool(rtl_targets), run_formal=bool(formal_targets))
    return {
        **flags,
        "rtl_matrix": {"include": [t.to_matrix_entry() for t in rtl_targets]},
        "formal_matrix": {"include": [t.to_matrix_entry() for t in formal_targets]},
        "rtl_targets": rtl_targets,
        "formal_targets": formal_targets,
    }


def _parse_bool(val: str) -> bool:
    return val.strip().lower() in ("1", "true", "yes", "on")


def _print_summary(plan: dict[str, object], stream) -> None:
    print(
        f"CI Plan: run_rtl={plan['run_rtl']} run_formal={plan['run_formal']} run_pdf={plan['run_pdf']}",
        file=stream,
    )
    print("RTL targets:", file=stream)
    for t in plan["rtl_targets"]:  # type: ignore[union-attr]
        print(
            f"  - {t.target:26s} toolset={t.toolset:8s} gen_comp_luts={str(t.gen_comp_luts):5s} "
            f"hash={t.hash16} deps={len(t.deps)}",
            file=stream,
        )
    print("Formal targets:", file=stream)
    for t in plan["formal_targets"]:  # type: ignore[union-attr]
        print(
            f"  - {t.target:26s} gen_comp_luts={str(t.gen_comp_luts):5s} "
            f"hash={t.hash16} deps={len(t.deps)}",
            file=stream,
        )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Compute content-addressed CI plan.")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
    )
    parser.add_argument("--event", default="pull_request")
    parser.add_argument("--base-ref", default="")
    parser.add_argument("--force-all", default="false")
    parser.add_argument("--github-output", type=Path, default=None)
    parser.add_argument("--json", action="store_true", dest="emit_json")
    args = parser.parse_args(argv)

    plan = build_plan(
        repo_root=args.repo_root.resolve(),
        event=args.event,
        base_ref=args.base_ref,
        force_all=_parse_bool(args.force_all),
    )

    if args.github_output is not None:
        lines = [
            f"run_rtl={'true' if plan['run_rtl'] else 'false'}",
            f"run_formal={'true' if plan['run_formal'] else 'false'}",
            f"run_pdf={'true' if plan['run_pdf'] else 'false'}",
            f"rtl_matrix={json.dumps(plan['rtl_matrix'], separators=(',', ':'))}",
            f"formal_matrix={json.dumps(plan['formal_matrix'], separators=(',', ':'))}",
        ]
        with open(args.github_output, "a", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(lines) + "\n")

    if args.emit_json:
        serializable = {
            "run_rtl": plan["run_rtl"],
            "run_formal": plan["run_formal"],
            "run_pdf": plan["run_pdf"],
            "rtl_matrix": plan["rtl_matrix"],
            "formal_matrix": plan["formal_matrix"],
        }
        print(json.dumps(serializable, indent=2))
        _print_summary(plan, sys.stderr)
    else:
        _print_summary(plan, sys.stdout)
    return 0


if __name__ == "__main__":
    sys.exit(main())
