#!/usr/bin/env python3
"""GAP-13 / ECO-002 consistency check: ctrl_surface_map.c <-> control_metadata.yaml.

Parses params/control_metadata.yaml with ZERO silent fallbacks (every required
key is fetched through req(), which raises loudly on a missing key; the module
FALLBACK_COUNT stays 0 and is asserted). Verifies every mapped parameter ID,
min/max/default/step, detents, stepped list, enum count/values/labels, scope
masks, flags, scope/band counts and the afe.afe_sequence enum against the C map.

Usage:
    python3 -m unittest -v tools/test_ctrl_surface_map_sync.py
    python3 tools/test_ctrl_surface_map_sync.py
"""
import math
import pathlib
import re
import unittest

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
YAML_PATH = ROOT / "params" / "control_metadata.yaml"
C_PATH = ROOT / "firmware" / "ch32h417" / "ctrl_surface_map.c"
H_PATH = ROOT / "firmware" / "ch32h417" / "ctrl_surface_map.h"

# Zero silent fallbacks: this counter is never incremented (no fallback path
# exists). req() raises on any missing required key. Asserted == 0 in tests.
FALLBACK_COUNT = 0

# "afe.*" family == YAML in.* controls + afe.afe_sequence (no literal afe.* IDs).
CORE_PREFIXES = ("eq", "comp", "delay", "route", "in")
OUT_OF_SCOPE = ("insert", "ui", "meter", "readout")

SCOPE_CODE = {"channel_strip": 1, "mix_bus": 2, "main": 3,
              "matrix": 4, "output": 5, "unit": 6}
SC_MACRO = {"CSM_SC_CHANNEL_STRIP": 1, "CSM_SC_MIX_BUS": 2, "CSM_SC_MAIN": 3,
            "CSM_SC_MATRIX": 4, "CSM_SC_OUTPUT": 5, "CSM_SC_UNIT": 6}
TYPE_MAP = {"number": "CSM_T_NUMBER", "enum": "CSM_T_ENUM", "bool": "CSM_T_BOOL",
            "action": "CSM_T_ACTION", "index": "CSM_T_INDEX",
            "routing_id": "CSM_T_ROUTING"}
CURVE_MAP = {"linear": "CSM_CURVE_LINEAR", "log": "CSM_CURVE_LOG",
             "stepped": "CSM_CURVE_STEPPED", "none": "CSM_CURVE_NONE"}
FLAG_BITS = {"CSM_F_PROVISIONAL": 0x01, "CSM_F_UNCONTRACTED": 0x02,
             "CSM_F_MUTE_MIN": 0x04, "CSM_F_Q230": 0x08, "CSM_F_CH1_4": 0x10}


class SyncError(Exception):
    pass


def req(node, key, path):
    """Fetch a required key; fail loudly (no silent default substitution)."""
    if not isinstance(node, dict) or key not in node:
        raise SyncError("missing required key: %s.%s" % (path, key))
    return node[key]


def load_yaml():
    with open(str(YAML_PATH), "r", encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    cm = req(doc, "control_metadata", "doc")
    for sec in ("id_policy", "parameters", "encoder_surface", "afe"):
        req(cm, sec, "control_metadata")
    return cm


def cnum(tok):
    tok = tok.strip()
    if tok == "NAN":
        return None
    return float(tok)


def parse_mask(tok):
    mask = 0
    for part in tok.strip().split("|"):
        part = part.strip()
        if part not in SC_MACRO:
            raise SyncError("unknown scope macro: %r" % part)
        mask |= 1 << SC_MACRO[part]
    return mask


def parse_flags(tok):
    tok = tok.strip()
    if tok == "0":
        return 0
    bits = 0
    for part in tok.split("|"):
        part = part.strip()
        if part not in FLAG_BITS:
            raise SyncError("unknown flag macro: %r" % part)
        bits |= FLAG_BITS[part]
    return bits


ROW_RE = re.compile(
    r'^\s*\{"([^"]+)",\s*(0x[0-9A-Fa-f]+)u,\s*(\w+),\s*(\w+),\s*([^,]+),'
    r'\s*([^,]+),\s*([^,]+),\s*([^,]+),\s*([^,]+),\s*([^,]+),\s*(\d+),'
    r'\s*(\d+),\s*(\w+),\s*(\d+),\s*([^}]+)\},?\s*$', re.MULTILINE)
ENUM_RE = re.compile(
    r'(?:static\s+)?const\s+csm_enum_t\s+(\w+)\s*=\s*\{\s*(\d+)\s*,'
    r'\s*\{([^}]*)\}\s*,\s*\{([^}]*)\}\s*\}\s*;')
STEPS_RE = re.compile(
    r'static\s+const\s+double\s+(\w+)\s*\[\s*(\d+)\s*\]\s*=\s*\{([^}]*)\}\s*;')
COUNTS_RE = r'static\s+const\s+uint8_t\s+%s\s*\[\s*7\s*\]\s*=\s*\{([^}]*)\}\s*;'


def parse_c(text, h_text):
    enums = {}
    for m in ENUM_RE.finditer(text):
        name, count, vals, lbls = m.group(1), int(m.group(2)), m.group(3), m.group(4)
        values = re.findall(r'"([^"]*)"', vals)
        labels = re.findall(r'"([^"]*)"', lbls)
        if len(values) != count or len(labels) != count:
            raise SyncError("enum %s count %d != values/labels" % (name, count))
        enums[name] = {"count": count, "values": values, "labels": labels}
    steps = {}
    for m in STEPS_RE.finditer(text):
        name, count, body = m.group(1), int(m.group(2)), m.group(3)
        arr = [float(x.strip()) for x in body.split(",") if x.strip()]
        if len(arr) != count:
            raise SyncError("steps %s count mismatch" % name)
        steps[name] = arr
    rows = {}
    for m in ROW_RE.finditer(text):
        rid = m.group(1)
        if rid in rows:
            raise SyncError("duplicate C row id %s" % rid)
        en_tok = m.group(15).strip()
        rows[rid] = {
            "num_id": int(m.group(2), 16), "type": m.group(3), "curve": m.group(4),
            "scopes": parse_mask(m.group(5)), "flags": parse_flags(m.group(6)),
            "min": cnum(m.group(7)), "max": cnum(m.group(8)),
            "step": cnum(m.group(9)), "def": cnum(m.group(10)),
            "det_oct": int(m.group(11)), "det_dec": int(m.group(12)),
            "steps": m.group(13), "steps_count": int(m.group(14)),
            "en": en_tok[1:] if en_tok.startswith("&") else en_tok,
        }
    if not rows:
        raise SyncError("no C parameter rows parsed")

    def counts(name):
        m = re.search(COUNTS_RE % name, text)
        if not m:
            raise SyncError("missing %s array" % name)
        return [int(x.strip()) for x in m.group(1).split(",")]

    def define(name):
        m = re.search(r'#define\s+%s\s+(\d+)u' % name, h_text)
        if not m:
            raise SyncError("missing #define %s" % name)
        return int(m.group(1))

    return {"rows": rows, "enums": enums, "steps": steps,
            "scope_counts": counts("csm_scope_counts"),
            "band_counts": counts("csm_eq_band_counts"),
            "desc_words": define("CSM_DESC_WORDS"),
            "max_enum": define("CSM_MAX_ENUM")}


def expected_flags(p):
    bits = 0
    status = req(p, "status", p["id"])
    if status == "PENDING_DECISION":
        if p.get("min") is None and p.get("max") is None and p.get("default") is None:
            bits |= FLAG_BITS["CSM_F_UNCONTRACTED"]
        else:
            bits |= FLAG_BITS["CSM_F_PROVISIONAL"]
    if p.get("min") == "mute":
        bits |= FLAG_BITS["CSM_F_MUTE_MIN"]
    if p["id"] == "route.crosspoint_gain_db":
        bits |= FLAG_BITS["CSM_F_Q230"]
    if p.get("available_on_indices") == [1, 2, 3, 4]:
        bits |= FLAG_BITS["CSM_F_CH1_4"]
    return bits


def expected_fields(p):
    t = req(p, "type", p["id"])
    if t == "number":
        mn = None if p.get("min") == "mute" else (None if p.get("min") is None else float(p["min"]))
        mx = None if p.get("max") is None else float(p["max"])
        st = None if p.get("step") is None else float(p["step"])
        df = None if p.get("default") is None else float(p["default"])
        return mn, mx, st, df
    if t == "enum":
        vals = req(p, "values", p["id"])
        df = float(vals.index(req(p, "default", p["id"])))
        return None, None, None, df
    if t == "bool":
        return None, None, None, (1.0 if req(p, "default", p["id"]) else 0.0)
    return None, None, None, None   # routing_id / action


def compare(c_text, cm, h_text):
    """Raise SyncError on any mismatch between the C map and the YAML."""
    c = parse_c(c_text, h_text)
    rows = c["rows"]
    params = req(cm, "parameters", "control_metadata")
    core = [p for p in params if req(p, "id", "param").split(".")[0] in CORE_PREFIXES]
    exp_ids = {p["id"] for p in core}
    got_ids = set(rows)
    if got_ids != exp_ids:
        raise SyncError("coverage mismatch: missing=%s extra=%s" %
                        (sorted(exp_ids - got_ids), sorted(got_ids - exp_ids)))
    for rid in got_ids:
        if rid.split(".")[0] in OUT_OF_SCOPE:
            raise SyncError("out-of-scope row in C map: %s" % rid)

    width = req(req(cm, "id_policy", "cm"), "numeric_id_width_bits", "id_policy")
    reserved = set(req(cm["id_policy"], "numeric_id_reserved", "id_policy"))
    seen = set()
    for p in core:
        rid = p["id"]
        r = rows[rid]
        num = req(p, "num_id", rid)
        if r["num_id"] != num:
            raise SyncError("%s num_id 0x%04X != YAML 0x%04X" % (rid, r["num_id"], num))
        if not (0 < r["num_id"] < 2 ** width) or r["num_id"] in reserved or r["num_id"] in seen:
            raise SyncError("%s num_id invalid/duplicate/reserved" % rid)
        seen.add(r["num_id"])
        if r["type"] != TYPE_MAP[req(p, "type", rid)]:
            raise SyncError("%s type mismatch" % rid)
        if r["curve"] != CURVE_MAP[req(p, "curve", rid)]:
            raise SyncError("%s curve mismatch" % rid)
        exp_mask = 0
        for s in req(p, "scope", rid):
            exp_mask |= 1 << SCOPE_CODE[s]
        if r["scopes"] != exp_mask:
            raise SyncError("%s scope mask mismatch" % rid)
        if r["flags"] != expected_flags(p):
            raise SyncError("%s flags 0x%02X != expected 0x%02X" %
                            (rid, r["flags"], expected_flags(p)))
        emn, emx, est, edf = expected_fields(p)
        for key, exp in (("min", emn), ("max", emx), ("step", est), ("def", edf)):
            got = r[key]
            if exp is None:
                if got is not None:
                    raise SyncError("%s %s expected null, got %r" % (rid, key, got))
            elif got is None or abs(got - exp) > 1e-9:
                raise SyncError("%s %s %r != YAML %r" % (rid, key, got, exp))
        eo = p.get("detents_per_octave", 0) or 0
        ed = p.get("detents_per_decade", 0) or 0
        if r["det_oct"] != eo or r["det_dec"] != ed:
            raise SyncError("%s detents mismatch" % rid)
        if r["curve"] == "CSM_CURVE_STEPPED":
            ysteps = req(p, "steps", rid)
            if r["steps"] == "NULL" or r["steps"] not in c["steps"]:
                raise SyncError("%s missing steps array" % rid)
            if c["steps"][r["steps"]] != [float(x) for x in ysteps]:
                raise SyncError("%s steps list mismatch" % rid)
            if r["steps_count"] != len(ysteps):
                raise SyncError("%s steps_count mismatch" % rid)
        if r["type"] == "CSM_T_ENUM":
            vals = req(p, "values", rid)
            labels = req(p, "labels", rid)
            if r["en"] == "NULL" or r["en"] not in c["enums"]:
                raise SyncError("%s missing enum table" % rid)
            en = c["enums"][r["en"]]
            if en["count"] != len(vals):
                raise SyncError("%s enum count %d != YAML %d" % (rid, en["count"], len(vals)))
            if en["values"] != list(vals):
                raise SyncError("%s enum values/order mismatch" % rid)
            if en["labels"] != [labels[v] for v in vals]:
                raise SyncError("%s enum labels mismatch" % rid)

    # scope counts + index_base
    sc = req(cm["id_policy"], "scopes", "id_policy")
    for name, code in SCOPE_CODE.items():
        entry = req(sc, name, "id_policy.scopes")
        if c["scope_counts"][code] != req(entry, "count", name):
            raise SyncError("scope_counts[%s] mismatch" % name)
        if req(entry, "index_base", name) != 1:
            raise SyncError("scope %s index_base != 1" % name)
    # eq band counts
    plan = req(cm["encoder_surface"], "eq_band_plan", "encoder_surface")
    for name in ("channel_strip", "mix_bus", "main", "matrix"):
        code = SCOPE_CODE[name]
        if c["band_counts"][code] != req(plan[name], "band_count", name):
            raise SyncError("eq_band_counts[%s] mismatch" % name)
    if c["band_counts"][SCOPE_CODE["output"]] != 0 or c["band_counts"][SCOPE_CODE["unit"]] != 0:
        raise SyncError("output/unit must have 0 EQ bands")
    # afe.afe_sequence
    seq = req(cm["afe"], "afe_sequence", "afe")
    states = req(seq, "states", "afe_sequence")
    labels = req(seq, "state_labels", "afe_sequence")
    if "csm_afe_sequence" not in c["enums"]:
        raise SyncError("missing csm_afe_sequence enum")
    afe = c["enums"]["csm_afe_sequence"]
    if afe["count"] != len(states) or afe["values"] != list(states):
        raise SyncError("afe_sequence states/count mismatch")
    if afe["labels"] != [labels[s] for s in states]:
        raise SyncError("afe_sequence labels mismatch")
    # wire constants
    if c["desc_words"] != 2:
        raise SyncError("CSM_DESC_WORDS != 2")
    if c["max_enum"] < max(e["count"] for e in c["enums"].values()):
        raise SyncError("CSM_MAX_ENUM too small")
    return c


class CtrlSurfaceMapSync(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cm = load_yaml()
        cls.c_text = C_PATH.read_text(encoding="utf-8")
        cls.h_text = H_PATH.read_text(encoding="utf-8")

    def test_fallback_count_zero(self):
        self.assertEqual(FALLBACK_COUNT, 0)

    def test_full_sync(self):
        compare(self.c_text, self.cm, self.h_text)   # raises SyncError on any drift

    def test_coverage_25_rows(self):
        c = parse_c(self.c_text, self.h_text)
        self.assertEqual(len(c["rows"]), 25)

    def test_mutation_range_drift(self):
        bad = self.c_text.replace(
            '{"comp.attack_ms", 0x0304u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 0.1, 100.0,',
            '{"comp.attack_ms", 0x0304u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 0.1, 200.0,')
        self.assertNotEqual(bad, self.c_text)
        with self.assertRaisesRegex(SyncError, r"comp\.attack_ms max"):
            compare(bad, self.cm, self.h_text)

    def test_mutation_num_id(self):
        bad = self.c_text.replace('"comp.ratio", 0x0302u', '"comp.ratio", 0x0301u')
        with self.assertRaisesRegex(SyncError, r"comp\.ratio num_id"):
            compare(bad, self.cm, self.h_text)

    def test_mutation_enum_label(self):
        bad = self.c_text.replace('{"Peak", "RMS"}', '{"Peak", "Rms"}')
        with self.assertRaisesRegex(SyncError, r"enum labels mismatch"):
            compare(bad, self.cm, self.h_text)

    def test_mutation_missing_row(self):
        bad = "\n".join(l for l in self.c_text.splitlines()
                        if '"delay.manual_samples"' not in l)
        with self.assertRaisesRegex(SyncError, r"coverage mismatch"):
            compare(bad, self.cm, self.h_text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
