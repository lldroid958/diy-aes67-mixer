#!/usr/bin/env python3
"""Validate params/control_metadata.yaml (ECO-002 / GAP-13 control-surface metadata).

Checks schema integrity (unique append-only IDs, types/units/curves, defaults within
[min, max] and on the step grid, enum label coverage, paging references, naming limits)
and cross-checks every contracted number against the frozen Gate A1 contracts in
fpga/golden/contracts/*.yaml and params/*.yaml. Contracts are READ-ONLY here; this
tool never writes outside stdout (AGENTS.md: no changes to fpga/golden|rtl|sim).

Usage:
    python3 tools/check_control_metadata.py              # -> CONTROL_METADATA OK
    python3 tools/check_control_metadata.py --self-test  # + mutation self-tests
"""
import argparse
import copy
import pathlib
import re
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
VALID_STATUSES = {"LOCKED", "PENDING_DECISION", "PENDING_MEASUREMENT", "VALIDATED"}
GAP_RE = re.compile(r"^GAP-\d{2}$")
PARAM_TYPES = {"number", "enum", "bool", "action", "index", "routing_id"}
CURVES = {"linear", "log", "stepped", "none"}
METER_KINDS = {"bar_downward", "bar_peak", "lamp", "readout"}
CHAIN_LOCATIONS = ("fpga", "host_pcie", "external_insert")
DSP_PREFIXES = ("eq", "comp", "delay", "route", "insert")
# docs/01: strip = HPF + 4-band PEQ (5 biquad slots); bus/main/matrix = 4-band PEQ.
EQ_BAND_COUNTS = {"channel_strip": 5, "mix_bus": 4, "main": 4, "matrix": 4}
SEQ_STATES = ["mute_fade", "phantom_off_latch", "discharge_wait", "relay_latch",
              "relay_settle", "gain_apply", "fade_up"]
COMP_RANGE_KEYS = ["threshold_db", "ratio", "knee_db", "attack_ms", "release_ms",
                   "makeup_db", "rms_ms"]


class ValidationError(Exception):
    pass


def _load(rel):
    with open(str(ROOT / rel), "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def build_context():
    contracts = {}
    for name in ("biquad_cascade", "compressor", "halfband_fir",
                 "tdm_crossbar_router", "pcie_insert_wrapper"):
        contracts[name] = _load("fpga/golden/contracts/%s.yaml" % name)
    backlog = (ROOT / "eco" / "BACKLOG.md").read_text(encoding="utf-8")
    gaps = set(re.findall(r"\*\*(GAP-\d{2})\*\*", backlog))
    return {
        "contracts": contracts,
        "afe": _load("params/analog_frontend.yaml")["analog_frontend"],
        "sys": _load("params/system.yaml")["system"],
        "fpga": _load("params/fpga_and_latency.yaml")["fpga"],
        "gaps": gaps,
    }


def _is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _on_grid(x, anchor, step):
    k = (x - anchor) / step
    return abs(k - round(k)) < 1e-6


def _walk_status(obj, path, errors, gaps):
    if isinstance(obj, dict):
        if "status" in obj:
            st = obj["status"]
            if st not in VALID_STATUSES:
                errors.append("%s: invalid status %r" % (path, st))
            if st == "PENDING_DECISION":
                g = obj.get("gap")
                if not g or not GAP_RE.match(str(g)):
                    errors.append("%s: PENDING_DECISION must reference a GAP-XX" % path)
                elif g not in gaps:
                    errors.append("%s: gap %s not present in eco/BACKLOG.md" % (path, g))
        for k, v in obj.items():
            _walk_status(v, "%s.%s" % (path, k), errors, gaps)
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            _walk_status(v, "%s[%d]" % (path, i), errors, gaps)


def _check_param(p, cm, errors, is_ui=False):
    pid = p["id"]
    short, long = p["name_short"], p["name_long"]
    if not isinstance(short, str) or not short or \
            len(short) > cm["display"]["encoder_short_max_chars"]:
        errors.append("%s: name_short must be 1..%d chars" %
                      (pid, cm["display"]["encoder_short_max_chars"]))
    if not isinstance(long, str) or not long:
        errors.append("%s: name_long missing" % pid)
    t, curve, unit = p["type"], p["curve"], p["unit"]
    if t not in PARAM_TYPES:
        errors.append("%s: bad type %r" % (pid, t))
    if curve not in CURVES:
        errors.append("%s: bad curve %r" % (pid, curve))
    if unit not in cm["units"]:
        errors.append("%s: unit %r not in units registry" % (pid, unit))
    if p.get("processing_location") not in cm["processing_location"]:
        errors.append("%s: unknown processing_location" % pid)
    if not is_ui:
        scopes = p["scope"]
        if not scopes or not set(scopes) <= set(cm["id_policy"]["scopes"]):
            errors.append("%s: bad scope list" % pid)
        if pid.split(".")[0] in DSP_PREFIXES and p.get("processing_location") != "fpga":
            errors.append("%s: contracted DSP must carry the fpga badge" % pid)
    df = p.get("default")
    if t == "enum":
        vals = p["values"]
        if not vals or not all(isinstance(v, str) for v in vals) or \
                len(set(vals)) != len(vals):
            errors.append("%s: enum values must be unique strings (beware YAML off/on)" % pid)
        if set(p["labels"]) != set(vals) or \
                not all(isinstance(v, str) and v for v in p["labels"].values()):
            errors.append("%s: labels must cover every enum value" % pid)
        if df not in vals or curve != "none":
            errors.append("%s: enum default/curve invalid" % pid)
    elif t == "bool":
        if not isinstance(df, bool) or curve != "none":
            errors.append("%s: bool default must be a YAML boolean" % pid)
    elif t == "action":
        if df is not None or curve != "none":
            errors.append("%s: action must have null default" % pid)
    elif t == "routing_id":
        if p.get("domain_ref") != "naming.domains" or df is not None or \
                not p.get("default_policy") or curve != "none":
            errors.append("%s: routing_id needs domain_ref/default_policy, null default" % pid)
    elif t == "index":
        if not (isinstance(p["min"], int) and isinstance(p["max"], int) and
                isinstance(df, int) and p["min"] <= df <= p["max"] and
                p.get("step") == 1 and curve == "linear"):
            errors.append("%s: index needs int min/max/default, step 1, linear" % pid)
    elif t == "number":
        pending_null = (p["status"] == "PENDING_DECISION" and p["min"] is None
                        and p["max"] is None and df is None)
        if pending_null:
            return  # range not yet contracted; gap enforced by _walk_status
        mn, mx = p["min"], p["max"]
        mute = (mn == "mute")
        if not _is_num(mx) or not _is_num(df) or (not mute and not _is_num(mn)):
            errors.append("%s: min/max/default must be numeric (or min: mute)" % pid)
            return
        lo = float("-inf") if mute else mn
        if not lo <= df <= mx:
            errors.append("%s: default %r outside [%r, %r]" % (pid, df, mn, mx))
        if curve == "linear":
            st = p.get("step")
            if not _is_num(st) or st <= 0:
                errors.append("%s: linear curve needs numeric step > 0" % pid)
                return
            anchor = 0.0 if mute else mn
            if not _on_grid(df, anchor, st):
                errors.append("%s: default %r off the %r step grid" % (pid, df, st))
            if not _on_grid(mx, anchor, st):
                errors.append("%s: max %r off the %r step grid" % (pid, mx, st))
        elif curve == "log":
            if mute or mn <= 0:
                errors.append("%s: log curve needs min > 0" % pid)
            if p.get("step") is not None:
                errors.append("%s: log curve must not set a linear step" % pid)
            if not (p.get("detents_per_octave") or p.get("detents_per_decade")):
                errors.append("%s: log curve needs detents_per_octave/decade" % pid)
        elif curve == "stepped":
            steps = p.get("steps") or []
            if not all(_is_num(s) for s in steps) or \
                    any(b <= a for a, b in zip(steps, steps[1:])):
                errors.append("%s: steps must be strictly increasing numbers" % pid)
            elif steps[0] != mn or steps[-1] != mx or df not in steps:
                errors.append("%s: steps must span [min,max] and contain default" % pid)
        else:
            errors.append("%s: number curve must be linear/log/stepped" % pid)


def validate(doc, ctx):
    """Raise ValidationError with all findings; return a summary string on pass."""
    errors = []
    E = errors.append
    try:
        return _validate(doc, ctx, errors, E)
    except (KeyError, TypeError, AttributeError, IndexError) as exc:
        raise ValidationError("schema structure error: %r\n%s" %
                              (exc, "\n".join(errors)))


def _validate(doc, ctx, errors, E):
    cm = doc["control_metadata"]
    _walk_status(cm, "control_metadata", errors, ctx["gaps"])
    for sec in ("id_policy", "display", "units", "curves", "parameters",
                "encoder_surface", "meters", "afe", "naming", "processing_location",
                "non_user_facing", "absent_controls", "eco002_item_map"):
        if sec not in cm:
            E("missing section: " + sec)
    if set(cm["eco002_item_map"]) != set(range(1, 11)):
        E("eco002_item_map must cover items 1..10")
    if set(cm["curves"]) != CURVES:
        E("curves registry must define linear/log/stepped/none")
    for u, d in cm["units"].items():
        if "suffix" not in d or "decimals" not in d:
            E("units.%s needs suffix + decimals" % u)

    params = cm["parameters"]
    meters = cm["meters"]
    ui = cm["encoder_surface"]["ui_controls"]
    entries = params + meters + ui
    # ---- item 1: stable ID registry
    ids = [e["id"] for e in entries]
    nums = [e["num_id"] for e in entries]
    if len(set(ids)) != len(ids):
        E("duplicate string parameter IDs")
    if len(set(nums)) != len(nums):
        E("duplicate numeric parameter IDs")
    width = cm["id_policy"]["numeric_id_width_bits"]
    reserved = set(cm["id_policy"]["numeric_id_reserved"])
    allowed_ph = set(cm["id_policy"]["allowed_placeholders"])
    for e in entries:
        n = e["num_id"]
        if not isinstance(n, int) or isinstance(n, bool) or \
                not 0 < n < 2 ** width or n in reserved:
            E("%s: num_id must be a non-reserved uint%d" % (e["id"], width))
        if not set(re.findall(r"\{[a-z_]+\}", e["id"])) <= allowed_ph:
            E("%s: unallowed ID placeholder" % e["id"])
    if cm["id_policy"]["allocation"] != "append_only":
        E("id_policy.allocation must be append_only")
    byid = {p["id"]: p for p in params}
    mbyid = {m["id"]: m for m in meters}
    ubyid = {u["id"]: u for u in ui}
    all_ids = set(ids)
    for p in params:
        _check_param(p, cm, errors)
    for u in ui:
        _check_param(u, cm, errors, is_ui=True)
    for m in meters:
        if m["kind"] not in METER_KINDS:
            E("%s: bad meter kind" % m["id"])
        if m.get("unit", "none") not in cm["units"]:
            E("%s: unit not in registry" % m["id"])
        if len(m["name_short"]) > cm["display"]["encoder_short_max_chars"]:
            E("%s: name_short too long" % m["id"])

    # ---- items 4/5: contract cross-checks (frozen Gate A1 envelopes)
    C = ctx["contracts"]
    comp, bq, cb = C["compressor"], C["biquad_cascade"], C["tdm_crossbar_router"]
    hb, pw = C["halfband_fir"], C["pcie_insert_wrapper"]
    for key in COMP_RANGE_KEYS:
        p, rng = byid["comp." + key], comp["parameter_ranges"][key]
        if p["min"] != rng[0] or p["max"] != rng[1]:
            E("comp.%s range != frozen compressor parameter_ranges %r" % (key, rng))
    if byid["comp.detector_mode"]["values"] != comp["numerics"]["detector_modes"]:
        E("comp.detector_mode values != contract numerics.detector_modes")
    vm = bq["vector_matrix"]
    if set(byid["eq.band{band}.type"]["values"]) != set(vm["types"]):
        E("EQ type enum != biquad vector_matrix.types")
    f0 = byid["eq.band{band}.f0_hz"]
    fr = bq["tier2_gate"]["freq_range_hz"]
    if f0["min"] != min(vm["f0_hz"]) or not fr[0] <= f0["min"] or f0["max"] > fr[1]:
        E("EQ f0 range outside contract-verified envelope %r" % fr)
    q = byid["eq.band{band}.q"]
    if q["min"] != min(vm["q_values"]) or q["max"] != max(vm["q_values"]):
        E("EQ Q range != contract vector q extremes")
    g = byid["eq.band{band}.gain_db"]
    if g["min"] != min(vm["gain_db"]) or g["max"] != max(vm["gain_db"]):
        E("EQ gain range != contract vector gain extremes")
    cp = byid["route.crosspoint_gain_db"]
    grng = cb["parameter_ranges"]["crosspoint_gain"]
    if cp["min"] != "mute" or grng[0] != 0.0:
        E("crosspoint bottom endpoint must be the exact mute word 0")
    if 10.0 ** (cp["max"] / 20.0) > grng[1]:
        E("crosspoint max dB exceeds contract Q2.30 gain range")
    if cp["default"] != 0.0:
        E("crosspoint default must be unity (gain word 2^30 exact)")
    d = byid["delay.manual_samples"]
    rates = ctx["sys"]["sample_rates_hz"]
    if d["min"] != 0 or d["max"] != 1024 or d["step"] != 1:
        E("alignment delay must be 0..1024 samples, step 1 (docs/11 sec.4.3 BRAM line)")
    if set(d["max_ms_display"]) != set(rates):
        E("delay max_ms_display must cover params sample_rates_hz")
    for fs, val in d["max_ms_display"].items():
        if abs(val - round(1024.0 / fs * 1000.0, 1)) > 1e-9:
            E("delay max_ms_display[%d] != round(1024/fs*1000, 1)" % fs)

    # ---- non-user-facing fixed constants == contracts + params
    nuf = cm["non_user_facing"]
    if nuf["halfband_fir"]["coeff_update"] != hb["control"]["coeff_update"] or \
            hb["control"]["coeff_update"] != "static_frozen_prototype" or \
            nuf["halfband_fir"]["user_visible"] is not False:
        E("halfband_fir must stay static_frozen_prototype and non-user-facing")
    x = nuf["tdm_crossbar_router"]
    if x["ramp_ms"] != cb["control"]["ramp_ms"]:
        E("crossbar ramp_ms != contract control.ramp_ms")
    if x["ramp_samples"] != cb["control"]["ramp_samples"]:
        E("crossbar ramp_samples != contract control.ramp_samples")
    pcie = ctx["fpga"]["pcie_gtp_stream"]
    if x["watchdog_ramp_samples_96k"] != cb["control"]["watchdog_ramp_samples_96k"] or \
            x["watchdog_ramp_samples_96k"] != pcie["watchdog_crossfade_samples"]:
        E("crossbar watchdog ramp != contract/params (4 samples @ 96k)")
    w = nuf["pcie_insert_wrapper"]
    for k in ("dma_block_samples", "dry_align_delay_samples"):
        if w[k] != pcie[k] or w[k] != pw["interface"][k]:
            E("pcie_insert_wrapper.%s != params/contract" % k)
    if w["watchdog_crossfade_samples"] != pcie["watchdog_crossfade_samples"] or \
            w["watchdog_crossfade_samples"] != pw["control"]["watchdog_crossfade_samples"]:
        E("pcie watchdog crossfade != params/contract")
    if cm["absent_controls"]["preamp_bypass"]["confirmed_absent"] is not True:
        E("preamp_bypass must be recorded as confirmed absent (ECO-002 audit)")

    # ---- item 8: analog front-end vs params/analog_frontend.yaml
    afe = ctx["afe"]
    pre = byid["in.preamp_gain_db"]
    th = afe["that6263"]
    if pre["min"] != th["min_gain_db"] or pre["max"] != th["max_gain_db"] or \
            pre["step"] != th["step_db"] or pre["default"] != th["default_line_mode_gain_db"]:
        E("preamp provisional range/step/default != params that6263 (GAP-06)")
    if pre["status"] != "PENDING_DECISION" or pre["gap"] != th["gap"] or \
            th["status"] != "PENDING_DECISION":
        E("preamp gain must stay PENDING_DECISION on %s" % th["gap"])
    if byid["in.pad"]["attenuation_db"] != afe["h_pad"]["target_attenuation_db"]:
        E("pad label dB != params h_pad.target_attenuation_db")
    if byid["in.input_select"]["available_on_indices"] != \
            list(range(1, ctx["sys"]["rear_db25_vocal_inputs"] + 1)):
        E("XFMR input select must cover exactly Ch 1..rear_db25_vocal_inputs")
    seq, ph = cm["afe"]["afe_sequence"], afe["phantom_48v"]
    if seq["status"] != ph["status"] or seq["status"] != "PENDING_MEASUREMENT":
        E("+48V sequence timings must stay PENDING_MEASUREMENT (params phantom_48v)")
    if seq["states"] != SEQ_STATES or set(seq["state_labels"]) != set(SEQ_STATES):
        E("+48V sequence states/labels mismatch")
    for k in ("mute_fade_ms", "discharge_wait_ms", "relay_settle_ms"):
        if seq[k] != ph[k]:
            E("+48V %s != params phantom_48v.%s" % (k, k))
    rc = cm["afe"]["remote_confirm"]
    if rc["status"] != "PENDING_DECISION" or rc["gap"] != "GAP-05":
        E("remote relay/+48V confirmation must be PENDING_DECISION on GAP-05")
    mm = byid["in.mode"]["mode_map"]
    if set(mm) != set(byid["in.mode"]["values"]):
        E("in.mode mode_map must cover every mode")
    if mm["line"].get("gain_default_db") != th["default_line_mode_gain_db"]:
        E("line-mode gain default != params default_line_mode_gain_db")
    for mode, m in mm.items():
        if m["pad"] == "pad_in" and m["phantom_48v"] != "off":
            E("mode %s violates K_LINE=1 => K_48V=0 interlock" % mode)

    # ---- item 9: naming vs params/system.yaml + contract port-map envelope
    nam, sysp = cm["naming"], ctx["sys"]
    counts = {"adc": sysp["analog_inputs"], "dac": sysp["analog_outputs"],
              "bus": sysp["mix_buses"], "main": 1, "matrix": sysp["matrix_outputs"],
              "usb_in": sysp["usb_audio_channels_in"],
              "usb_out": sysp["usb_audio_channels_out"]}
    for k, v in counts.items():
        if nam["domains"][k]["count"] != v:
            E("naming.domains.%s count != params/system.yaml (%d)" % (k, v))
    pd = cb["tdm_geometry"]["production_dimensioning"]
    for dom, side, key in (("aes67_in", "src_domains", "aes67_rx"),
                           ("aes67_out", "dst_domains", "aes67_tx"),
                           ("wmas_in", "src_domains", "wmas_rx"),
                           ("wmas_out", "dst_domains", "wmas_tx")):
        dd = nam["domains"][dom]
        if dd["count"] != pd[side][key] or dd["status"] != pd["status"] or dd["gap"] != pd["gap"]:
            E("naming.domains.%s must mirror contract production_dimensioning (%s)" % (dom, pd["gap"]))
    if nam["storage_location"] not in ("scene", "console", "unit"):
        E("naming.storage_location must be scene/console/unit")
    if nam["unit_prefixes"] != ["A", "B"]:
        E("naming.unit_prefixes must be [A, B] (docs/05 namespaces)")
    if nam["encoder_truncation_chars"] != cm["display"]["encoder_short_max_chars"]:
        E("naming truncation width != display.encoder_short_max_chars")
    palette = nam["color_palette"]
    for cname, hexv in palette.items():
        if not re.match(r"^#[0-9A-F]{6}$", str(hexv)):
            E("palette %s must be RGB888 #RRGGBB" % cname)
    maxlen = nam["max_length_chars"]
    for dom, dd in nam["domains"].items():
        if dd["default_color"] not in palette:
            E("naming.domains.%s default_color not in palette" % dom)
        units = nam["unit_prefixes"] if dd["unit_prefixed"] else [None]
        ns = range(1, dd["count"] + 1) if "{n}" in dd["label"] else [None]
        for u in units:
            for n in ns:
                s = dd["label"]
                if u is not None:
                    s = s.replace("{unit}", u)
                if n is not None:
                    s = s.replace("{n}", str(n))
                if "{" in s or len(s) > maxlen or \
                        not all(32 <= ord(ch) < 127 for ch in s):
                    E("default label %r exceeds %d chars / non-ASCII" % (s, maxlen))

    # ---- item 1: scope instance counts
    sc = cm["id_policy"]["scopes"]
    for k, v in (("channel_strip", sysp["mix_strips"]), ("mix_bus", sysp["mix_buses"]),
                 ("main", 1), ("matrix", sysp["matrix_outputs"]),
                 ("output", sysp["analog_outputs"]), ("unit", 2)):
        if sc[k]["count"] != v or sc[k]["index_base"] != 1:
            E("id_policy.scopes.%s count != params/system.yaml (%d)" % (k, v))

    # ---- item 7: meters vs contracts
    gr = mbyid["meter.comp_gr"]
    if gr["telemetry_format"] != comp["interface"]["gr_meter_format"]:
        E("GR meter format != compressor interface.gr_meter_format")
    dom_db = comp["tier2_gate"]["gain_curve_domain_db"]
    if not dom_db[0] <= gr["display_range_db"][0] < gr["display_range_db"][1] <= dom_db[1]:
        E("GR display range outside contract gain_curve_domain_db")
    for src in mbyid["meter.sat_flag"]["sources"]:
        if src not in C or C[src]["numerics"]["saturation_policy"] != "symmetric_saturate_with_flag":
            E("sat_flag source %s has no symmetric_saturate_with_flag contract" % src)
    lvl = mbyid["meter.channel_level"]
    if lvl["display_range_dbfs"][0] != min(comp["vector_matrix"]["levels_dbfs"]) or \
            lvl["display_range_dbfs"][1] != 0.0:
        E("level meter range must span [contract levels floor, 0] dBFS")
    if lvl["default_tap"] not in lvl["tap_points"] or \
            set(lvl["tap_labels"]) != set(lvl["tap_points"]):
        E("meter tap_points/labels/default_tap mismatch")
    ping = mbyid["readout.ping_insert_latency"]
    if ping["resolution_samples"] != cb["interface"]["latency_samples"] or \
            ping["resolution_samples"] != 1:
        E("ping resolution must equal the 1-sample crossbar fabric latency")
    if set(ping["resolution_us"]) != set(rates):
        E("ping resolution_us must cover params sample_rates_hz")
    for fs in rates:
        if abs(ping["resolution_us"][fs] - 1e6 / fs) > 1e-5:
            E("ping resolution_us[%d] != 1e6/fs" % fs)
    if round(ping["resolution_us"][48000], 1) != 20.8 or \
            round(ping["resolution_us"][96000], 1) != 10.4:
        E("ping readout must render 20.8 us @ 48k / 10.4 us @ 96k (docs/01, docs/11)")
    for mid in ("meter.comp_gr", "meter.channel_level"):
        if mbyid[mid]["ballistics"]["scope"] != "display_only":
            E("%s ballistics must be display_only (never DSP ballistics)" % mid)
    if mbyid["meter.afe_state"]["states_ref"] != "afe.afe_sequence":
        E("meter.afe_state must reference afe.afe_sequence")

    # ---- item 6: encoder paging + band plan
    es = cm["encoder_surface"]
    if es["encoders_total"] != es["strips_visible"] * es["encoders_per_strip"] or \
            es["encoders_total"] != 32:
        E("encoder surface must be 32 = strips_visible x encoders_per_strip")
    if es["page_order"] != list(es["pages"]):
        E("page_order must list pages in order")
    plan = es["eq_band_plan"]
    for scope, cnt in EQ_BAND_COUNTS.items():
        if plan[scope]["band_count"] != cnt:
            E("eq_band_plan.%s band_count must be %d (docs/01)" % (scope, cnt))
    for page, pd_ in es["pages"].items():
        if len(pd_["slots"]) != es["encoders_per_strip"]:
            E("page %s must fill %d slots" % (page, es["encoders_per_strip"]))
        for s in pd_["slots"]:
            if s not in all_ids:
                E("page %s references unknown slot id %s" % (page, s))
        for k, v in pd_.get("slot_fallbacks", {}).items():
            if k not in pd_["slots"] or v not in all_ids:
                E("page %s bad slot fallback" % page)
    for scope in EQ_BAND_COUNTS:
        bands = plan[scope].get("bands")
        if bands is None:
            bands = plan[plan[scope]["bands_ref"]]["bands"]
        if set(bands) != set(range(1, plan[scope]["band_count"] + 1)):
            E("eq_band_plan.%s band indices mismatch" % scope)
        for b, bd in bands.items():
            if bd["type"] not in byid["eq.band{band}.type"]["values"] or \
                    bd["f0_hz"] not in vm["f0_hz"] or bd["q"] not in vm["q_values"] or \
                    not g["min"] <= bd["gain_db"] <= g["max"] or \
                    not f0["min"] <= bd["f0_hz"] <= f0["max"]:
                E("eq_band_plan.%s band %s outside contract vectors/envelope" % (scope, b))
    if ubyid["ui.eq_band_select"]["max"] != plan["channel_strip"]["band_count"]:
        E("ui.eq_band_select max != channel band count")
    if ubyid["ui.send_select"]["max"] != sysp["mix_buses"]:
        E("ui.send_select max != params mix_buses")

    # ---- item 10: badges
    pl = cm["processing_location"]
    if not set(CHAIN_LOCATIONS) <= set(pl):
        E("processing_location must define fpga/host_pcie/external_insert")
    for loc in CHAIN_LOCATIONS:
        if not pl[loc]["badge"] or pl[loc]["color"] not in palette:
            E("badge %s needs a label + palette color" % loc)
    if pl["host_pcie"]["status"] != "PENDING_DECISION" or pl["host_pcie"]["gap"] != "GAP-11":
        E("host_pcie badge must be PENDING_DECISION on GAP-11")

    if errors:
        raise ValidationError("\n".join("  - " + e for e in errors))
    return ("CONTROL_METADATA OK: %d parameters, %d meters, %d ui controls | "
            "IDs unique (uint16 append-only) | contracts cross-checked: "
            "biquad/compressor/crossbar/halfband/pcie | pending: GAP-06 gain+trim, "
            "GAP-05 remote confirm, GAP-11 HOST badge, GAP-02 port-map counts | "
            "+48V timings PENDING_MEASUREMENT" % (len(params), len(meters), len(ui)))


def _find(doc, pid):
    cm = doc["control_metadata"]
    for e in cm["parameters"] + cm["meters"] + cm["encoder_surface"]["ui_controls"]:
        if e["id"] == pid:
            return e
    raise KeyError(pid)


def self_test(doc, ctx):
    """Every mutation below MUST be rejected (docs/11 sec.3 mutation-governance style)."""
    def m_dup_num(d):
        _find(d, "comp.ratio")["num_id"] = _find(d, "comp.threshold_db")["num_id"]
    def m_dup_id(d):
        _find(d, "in.digital_trim_db")["id"] = "in.preamp_gain_db"
    def m_default_range(d):
        _find(d, "comp.threshold_db")["default"] = 5.0
    def m_comp_range(d):
        _find(d, "comp.attack_ms")["max"] = 200.0
    def m_phantom_timing(d):
        d["control_metadata"]["afe"]["afe_sequence"]["discharge_wait_ms"] = [200, 600]
    def m_no_gap(d):
        del _find(d, "in.preamp_gain_db")["gap"]
    def m_short_name(d):
        _find(d, "eq.band{band}.f0_hz")["name_short"] = "FrequencyHz"
    def m_ramp(d):
        d["control_metadata"]["non_user_facing"]["tdm_crossbar_router"]["ramp_ms"] = 3.0
    def m_cp_max(d):
        _find(d, "route.crosspoint_gain_db")["max"] = 6.1
    def m_label_missing(d):
        del _find(d, "comp.detector_mode")["labels"]["rms"]
    def m_preamp_drift(d):
        _find(d, "in.preamp_gain_db")["max"] = 60.0
    def m_label_len(d):
        d["control_metadata"]["naming"]["max_length_chars"] = 8
    def m_dangling_slot(d):
        d["control_metadata"]["encoder_surface"]["pages"]["eq"]["slots"][1] = "eq.band{band}.nope"
    def m_bandplan_f0(d):
        d["control_metadata"]["encoder_surface"]["eq_band_plan"]["channel_strip"]["bands"][5]["f0_hz"] = 25000.0
    def m_ping_res(d):
        _find(d, "readout.ping_insert_latency")["resolution_us"][48000] = 25.0
    def m_halfband(d):
        d["control_metadata"]["non_user_facing"]["halfband_fir"]["coeff_update"] = "runtime_stream"
    def m_log_min(d):
        _find(d, "eq.band{band}.f0_hz")["min"] = 0.0
    def m_bool_str(d):
        _find(d, "eq.bypass")["default"] = "false"
    def m_yaml_bool(d):
        _find(d, "in.phantom_48v")["values"] = [False, True]
    def m_watchdog(d):
        d["control_metadata"]["non_user_facing"]["tdm_crossbar_router"]["watchdog_ramp_samples_96k"] = 8
    mutations = [
        ("duplicate numeric ID", m_dup_num),
        ("duplicate string ID", m_dup_id),
        ("default outside [min,max]", m_default_range),
        ("compressor range drift vs frozen contract", m_comp_range),
        ("+48V discharge timing drift vs params", m_phantom_timing),
        ("PENDING_DECISION without GAP ref", m_no_gap),
        ("encoder short name > 8 chars", m_short_name),
        ("fixed crossbar ramp_ms drift", m_ramp),
        ("crosspoint max beyond Q2.30 contract", m_cp_max),
        ("enum label coverage hole", m_label_missing),
        ("preamp provisional range drift (GAP-06)", m_preamp_drift),
        ("default label exceeds max length", m_label_len),
        ("dangling page slot reference", m_dangling_slot),
        ("band-plan f0 outside contract envelope", m_bandplan_f0),
        ("ping resolution drift vs 1e6/fs", m_ping_res),
        ("halfband prototype unfrozen", m_halfband),
        ("log curve with min <= 0", m_log_min),
        ("string instead of YAML boolean", m_bool_str),
        ("YAML off/on boolean trap in enum", m_yaml_bool),
        ("watchdog ramp drift vs contract/params", m_watchdog),
    ]
    caught = 0
    for name, fn in mutations:
        mutant = copy.deepcopy(doc)
        fn(mutant)
        try:
            validate(mutant, ctx)
        except ValidationError:
            caught += 1
        else:
            print("SELF-TEST FAIL: mutation not caught: " + name, file=sys.stderr)
            return 1
    print("CONTROL_METADATA SELF-TEST OK: %d/%d mutations caught" % (caught, len(mutations)))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--self-test", action="store_true",
                    help="run mutation self-tests after validating the real file")
    args = ap.parse_args()
    ctx = build_context()
    doc = _load("params/control_metadata.yaml")
    try:
        summary = validate(doc, ctx)
    except ValidationError as exc:
        print("CONTROL_METADATA FAIL:\n%s" % exc, file=sys.stderr)
        return 1
    print(summary)
    if args.self_test:
        return self_test(doc, ctx)
    return 0


if __name__ == "__main__":
    sys.exit(main())
