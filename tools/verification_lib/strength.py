"""Snapshot proof inputs and exact property inventory for review."""
import hashlib
import json
import re

LEDGER = "tools/verification/strength.json"


def snapshot(root, plans):
    result = {}
    for plan in plans:
        if plan.suite != "formal":
            continue
        files = {}
        properties = []
        for path in plan.deps:
            if not path.endswith((".sv", ".svh", ".sby")):
                continue
            source = (root / path).read_text(encoding="utf8")
            files[path] = hashlib.sha256(source.encode()).hexdigest()
            if path.endswith(".sv"):
                code = re.sub(r"//[^\n]*|/\*.*?\*/", "", source, flags=re.S)
                properties.extend(" ".join(m.split()) for m in re.findall(
                    r"\b(?:assert|assume|cover)\s*\(.*?\)\s*;", code, re.S))
        for kind in ("assert", "cover"):
            if not any(prop.startswith(kind) for prop in properties):
                raise ValueError(f"{plan.target}: missing {kind}")
        result[plan.target] = dict(inputs=files, properties=properties)
    return result


def verify_strength(root, plans):
    current = snapshot(root, plans)
    reviewed = json.loads((root / LEDGER).read_text(encoding="utf8"))
    if current != reviewed:
        changed = [k for k in sorted(set(current) | set(reviewed))
                   if current.get(k) != reviewed.get(k)]
        raise ValueError(f"proof inputs changed, strength review required: {changed}")
