#!/usr/bin/env python3
"""
sim_afe_noise_budget.py -- GAP-06 / Milestone M3B analog front-end (AFE) noise,
headroom, phantom-discharge and relay-switching budget model.

Repo   : lldroid958/diy-aes67-mixer (standalone addition; touches no existing file)
Spec   : spec/sections/b-analog-and-clocking.md, docs/08, docs/09 (M3B), eco/BACKLOG.md GAP-06
Params : params/analog_frontend.yaml is the single source of truth for the H-pad
         (R_s = 4990 Ohm x2, R_p = 1100 Ohm), ADC full scale (2.0 Vrms), +24 dBu
         line limit, THAT6263 gain window and phantom timing windows. Values are
         read live from params/; missing keys fall back to CLI flags / built-in
         defaults and are tagged FALLBACK in the provenance table.

Every number printed by this tool is one of:
  PARAMS           - read from params/*.yaml (path shown)
  DATASHEET        - published vendor figure (device + condition + reference)
  VERIFY_DATASHEET - recalled/approximate vendor figure: human must double-check
  ASSUMPTION       - explicit modeling assumption (CLI-overridable)
  DERIVED/MODEL    - computed here from the above (physics, never a measurement)
Nothing in this file is a bench measurement. All bench items remain
PENDING_MEASUREMENT in reports/M3B-afe-bench-plan.md.

Usage:
  python3 tools/sim_afe_noise_budget.py --self-test
  python3 tools/sim_afe_noise_budget.py [--json out.json]
Dependencies: Python 3 stdlib (math/json/argparse/pathlib). PyYAML used if present
(CI 'check' job installs pyyaml+numpy); without it the tool runs on flagged defaults.
"""

import argparse
import json
import math
import pathlib
import sys

try:
    import yaml  # pyyaml (installed by CI 'check' job)
except ImportError:  # graceful degradation, provenance shows FALLBACK
    yaml = None

ROOT = pathlib.Path(__file__).resolve().parent.parent

# -----------------------------------------------------------------------------
# Physics constants / unit helpers
# -----------------------------------------------------------------------------
K_B = 1.380649e-23          # Boltzmann constant, J/K (SI exact)
VREF_DBU = math.sqrt(0.6)   # 0 dBu = sqrt(1 mW * 600 Ohm) = 0.7745966692 Vrms
T_DEFAULT = 298.15          # 25 degC in kelvin


def lin(g_db):
    return 10.0 ** (g_db / 20.0)


def dbu(v_rms):
    return 20.0 * math.log10(v_rms / VREF_DBU)


def v_from_dbu(x_dbu):
    return VREF_DBU * lin(x_dbu)


def johnson_vrms(r_ohm, temp_k, bw_hz):
    """Open-circuit Johnson-Nyquist RMS noise of a resistor."""
    return math.sqrt(4.0 * K_B * temp_k * r_ohm * bw_hz)


def rss(*vals):
    return math.sqrt(sum(v * v for v in vals))


def par(*rs):
    return 1.0 / sum(1.0 / r for r in rs if r > 0)


# -----------------------------------------------------------------------------
# IEC 61672-1 A-weighting and equivalent noise bandwidth (ANALYTICAL)
# -----------------------------------------------------------------------------
def a_weight_mag2(f):
    f2 = f * f
    num = (12194.0 ** 2) * f2 * f2
    den = ((f2 + 20.6 ** 2)
           * math.sqrt((f2 + 107.7 ** 2) * (f2 + 737.9 ** 2))
           * (f2 + 12194.0 ** 2))
    ra = num / den
    return (ra * 10.0 ** (2.0 / 20.0)) ** 2  # +2.00 dB normalization at 1 kHz


def enbw_a_weighted(lo=20.0, hi=20000.0, n=6001):
    """Equivalent noise bandwidth of A-weighting for white noise, trapezoid on
    a log-frequency grid (converged to <0.1% at n=6001)."""
    pts = [lo * (hi / lo) ** (i / (n - 1)) for i in range(n)]
    acc = 0.0
    for i in range(n - 1):
        f0, f1 = pts[i], pts[i + 1]
        acc += 0.5 * (a_weight_mag2(f0) + a_weight_mag2(f1)) * (f1 - f0)
    return acc


# -----------------------------------------------------------------------------
# Provenance registry
# -----------------------------------------------------------------------------
class Prov:
    def __init__(self):
        self.rows = []

    def add(self, name, value, unit, tag, ref):
        self.rows.append({"name": name, "value": value, "unit": unit,
                          "tag": tag, "ref": ref})
        return value

    def table(self):
        out = ["  %-34s %-18s %-16s %s" % ("CONSTANT", "VALUE", "SOURCE", "REFERENCE / CONDITION")]
        out.append("  " + "-" * 108)
        for r in self.rows:
            v = r["value"]
            vs = ("%.6g" % v) if isinstance(v, (int, float)) else str(v)
            out.append("  %-34s %-18s %-16s %s"
                       % (r["name"], vs + " " + r["unit"], r["tag"], r["ref"]))
        return "\n".join(out)


def pget(doc, path, default, cli, prov, name, unit, ref_default):
    """Fetch dotted key from a params doc; CLI override wins; else fallback."""
    if cli is not None:
        return prov.add(name, cli, unit, "CLI", "command-line override")
    cur = doc
    for k in path.split("."):
        if isinstance(cur, dict) and k in cur:
            cur = cur[k]
        else:
            return prov.add(name, default, unit, "FALLBACK",
                            "params key '%s' missing; %s" % (path, ref_default))
    if isinstance(cur, (int, float)):
        return prov.add(name, cur, unit, "PARAMS", "params/analog_frontend.yaml:" + path)
    return prov.add(name, default, unit, "FALLBACK", "non-numeric at " + path)


# -----------------------------------------------------------------------------
# H-pad (balanced H, values from params/) -- ANALYTICAL
# -----------------------------------------------------------------------------
def hpad(rs, rp, zsrc=0.0, zload=math.inf):
    """Return (a_lin, a_db, zin_diff, rth_out) with source/load loading.
    Unloaded convention matches tools/check_params.py: zin = 2*rs + rp."""
    rp_eff = par(rp, zload) if math.isfinite(zload) else rp
    zin = 2.0 * rs + rp_eff
    a = rp_eff / (2.0 * rs + zsrc + rp_eff)
    rth = par(2.0 * rs + zsrc, rp_eff)
    return a, 20.0 * math.log10(a), zin, rth


def hpad_noise_explicit(rs, rp, zsrc, zload, temp, bw):
    """Series+shunt+load Johnson noise at pad output, summed per-resistor (RSS
    of individually transferred sources). Equals sqrt(4kT*Rth*B) -- self-tested.
    Differential model: Rser = 2*rs + zsrc feeds node B; rp and zload shunt B."""
    rser = 2.0 * rs + zsrc
    rl = rp if not math.isfinite(zload) else par(rp, zload)
    e_ser = johnson_vrms(rser, temp, bw) * (rl / (rser + rl))
    if math.isfinite(zload):
        e_sh = johnson_vrms(rp, temp, bw) * (par(rser, zload) / (rp + par(rser, zload)))
        e_ld = johnson_vrms(zload, temp, bw) * (par(rser, rp) / (zload + par(rser, rp)))
    else:
        e_sh = johnson_vrms(rp, temp, bw) * (rser / (rser + rp))
        e_ld = 0.0
    return rss(e_ser, e_sh, e_ld)


# -----------------------------------------------------------------------------
# Preamp noise models (two-parameter e_n / e_out, DATASHEET-anchored)
# e_pre(g)^2 = e_n^2 + 4kT*Rg(g) + (e_out/g)^2   [V/rtHz, input-referred]
# -----------------------------------------------------------------------------
DS_1580 = {  # THAT1580 datasheet doc 600187 rev 01 (thatcorp.com, Mouser mirror)
    "e_n": 1.0e-9, "e_out": 18.3e-9, "i_n": 1.5e-12, "ra_rb": 4420.0,
    "ein_fig3_150_22k": {0: -109.0, 10: -117.0, 20: -123.0, 30: -127.0,
                        40: -128.5, 50: -129.5, 60: -129.8},
    "ein_fig3_150_awt": {0: -112.0, 10: -120.0, 20: -125.0, 30: -129.0,
                         40: -130.5, 50: -131.5, 60: -132.0},
}
DS_626X = {  # THAT626x datasheet rev 05 (6263 column), Rs=150 Ohm, 20 kHz unwt
    "ein_20k": {-8: -102.5, 1: -111.0, 10: -118.5, 22: -125.0, 34: -126.0},
}
DS_PGA2500_EIN30 = -128.0   # TI PGA2500 (SBOS232): Zs=150 Ohm, G=30 dB
DS_ADC = {  # TLV320ADC5140 datasheet rev A: A-wt, AVDD=3.3 V, 10k input-Z sel.
    "dr_dre_off_g0": 108.0, "dr_dre_off_g12": 103.0,
    "dr_dre_on_2k5": 120.0, "dr_dre_on_10k": 117.0,
}


def fit_two_param(ein_lo_db, g_lo_db, ein_hi_db, g_hi_db, rsrc, temp, bw):
    """Fit (e_n, e_out) density pair to two EIN anchors that include Rsrc."""
    e_src = johnson_vrms(rsrc, temp, bw)
    p_lo = math.sqrt(max(v_from_dbu(ein_lo_db) ** 2 - e_src ** 2, 1e-30)) / math.sqrt(bw)
    p_hi = math.sqrt(max(v_from_dbu(ein_hi_db) ** 2 - e_src ** 2, 1e-30)) / math.sqrt(bw)
    g_lo, g_hi = lin(g_lo_db), lin(g_hi_db)
    e_out = p_lo * g_lo                      # e_n negligible at low gain
    e_n = math.sqrt(max(p_hi ** 2 - (e_out / g_hi) ** 2, 1e-30))
    return e_n, e_out


def pre_density(model, g_db, temp):
    g = lin(g_db)
    if g <= 1.0 + 1e-9 and model.get("unity_is_eout", False):
        return model["e_out"]
    terms = [model["e_n"] ** 2, (model["e_out"] / g) ** 2]
    if model.get("ra_rb") and g > 1.0:
        rg = model["ra_rb"] / (g - 1.0)
        terms.append(4.0 * K_B * temp * rg)
    return math.sqrt(sum(terms))


def pre_ein_vrms(model, g_db, rsrc, temp, bw):
    e = pre_density(model, g_db, temp) * math.sqrt(bw)
    i_term = model.get("i_n", 0.0) * rsrc * math.sqrt(bw)
    return rss(e, i_term)


def clip_dbu_rails(rail_v, headroom_v):
    """Balanced differential clip: each leg swings to (rail - headroom)."""
    return dbu(2.0 * (rail_v - headroom_v) / math.sqrt(2.0))


# -----------------------------------------------------------------------------
# TLV320ADC5140 noise model, DRE disabled (DATASHEET-anchored, ANALYTICAL)
# n(g)^2 = (n_core/G)^2 + n_pga^2, anchored at DR(0 dB)=108, DR(12 dB)=103 dB A-wt
# -----------------------------------------------------------------------------
def adc_model(fs_vrms, enbw_a):
    """Two-point fit: n(0)=FS*10^(-108/20), n(12)=(FS/10^(12/20))*10^(-103/20).
    n_core is modulator/reference noise referred to the ADC input at unity
    channel gain; n_pga is the PGA's own input-referred floor (A-weighted)."""
    n0 = fs_vrms * lin(-DS_ADC["dr_dre_off_g0"])
    g12 = lin(12.0)
    n12 = (fs_vrms / g12) * lin(-DS_ADC["dr_dre_off_g12"])
    k = 1.0 - 1.0 / (g12 * g12)
    n_pga = math.sqrt(max((n12 ** 2 - n0 ** 2 / (g12 * g12)) / k, 0.0))
    n_core = math.sqrt(max(n0 ** 2 - n_pga ** 2, 0.0))
    return n_core, n_pga


def adc_noise_vrms(g_db, bw, fs_vrms, enbw_a, flat_bw, n_core, n_pga):
    n = rss(n_core / lin(g_db), n_pga)          # A-weighted domain
    if bw == "flat":                            # ASSUMPTION: white ADC noise
        n *= math.sqrt(flat_bw / enbw_a)
    return n


# -----------------------------------------------------------------------------
# Option definitions
# -----------------------------------------------------------------------------
def build_models(P, temp):
    rs150 = P["rsrc_mic"]
    bw20 = 20000.0
    e_n6, e_o6 = fit_two_param(DS_626X["ein_20k"][-8], -8.0,
                               DS_626X["ein_20k"][34], 34.0, rs150, temp, bw20)
    v30 = v_from_dbu(DS_PGA2500_EIN30)
    e_src20 = johnson_vrms(rs150, temp, bw20)
    pre30_dens = math.sqrt(max(v30 ** 2 - e_src20 ** 2, 0.0)) / math.sqrt(bw20)
    # subtract the (assumed) unity e_out/g term so the 30 dB anchor is exact
    e_npg = math.sqrt(max(pre30_dens ** 2 - (P["pga2500_eout"] / lin(30.0)) ** 2, 1e-30))
    return {
        "A1_THAT1580": {
            "kind": "pre", "gains": (0.0, 65.0), "grid": None,
            "e_n": DS_1580["e_n"], "e_out": DS_1580["e_out"],
            "i_n": DS_1580["i_n"], "ra_rb": DS_1580["ra_rb"],
            "unity_is_eout": True,
            "rails": P["rails_1580"], "clip": clip_dbu_rails(P["rails_1580"], 1.0),
            "in_limit": 26.0,  # DATASHEET max diff input typ, RG=open
            "zpre_line": P["zin_line_a1"],
            "line_gain": 0.0,
        },
        "A2_PGA2500": {
            "kind": "pre", "gains": (0.0, 65.0), "grid": "0 or 10..65 x1dB",
            "e_n": e_npg, "e_out": P["pga2500_eout"], "i_n": 0.0, "ra_rb": None,
            "unity_is_eout": True,
            "rails": 5.0, "clip": clip_dbu_rails(5.0, 1.5),
            "in_limit": None,
            "zpre_line": P["zin_line_a2"],
            "line_gain": 0.0,
        },
        "B_THAT6263_ADCPGA": {
            "kind": "pre+adc", "gains": (P["g6263_min"], P["g6263_max"]),
            "grid": P["g6263_step"],
            "e_n": e_n6, "e_out": e_o6, "i_n": 0.0, "ra_rb": None,
            "unity_is_eout": False,
            "rails": 5.0, "clip": dbu((P["vad"] - 1.0) / math.sqrt(2.0)),
            "in_limit": P["g6263_maxin"],
            "zpre_line": P["zin_line_b"],
            "line_gain": P["g6263_line"],
        },
    }


def split_gain_b(g_total, gmin, gmax, step, adc_max=42.0):
    """Noise-optimal: max front-end gain on its 3 dB grid, remainder in ADC PGA."""
    best = gmin
    g = gmin
    while g <= gmax + 1e-9:
        if g <= g_total + 1e-9 and g_total - g <= adc_max + 1e-9:
            best = g
        g += step
    return best, g_total - best


def system_mic(opt, g_total, bw_hz, bwkind, P, models, adc, enbw_a, flat_bw, temp):
    m = models[opt]
    if m["kind"] == "pre+adc":
        gp, ga = split_gain_b(g_total, m["gains"][0], m["gains"][1], m["grid"])
    else:
        gp, ga = g_total, 0.0
        if opt == "A2_PGA2500" and 0.0 < g_total < 10.0:
            return None  # PGA2500 has no 1..9 dB settings
    e_src = johnson_vrms(P["rsrc_mic"], temp, bw_hz)
    e_pre = pre_ein_vrms(m, gp, P["rsrc_mic"], temp, bw_hz)
    n_adc = adc_noise_vrms(ga, bwkind, P["fs_vrms"], enbw_a, flat_bw, *adc)
    n_adc_in = n_adc / lin(gp)
    ein = rss(e_src, e_pre, n_adc_in)
    gtot = gp + ga
    fs_dbu = dbu(P["fs_vrms"])
    analog_max = m["clip"] - gp
    if m["in_limit"] is not None:
        analog_max = min(analog_max, m["in_limit"])
    adc_max_in = fs_dbu - gtot
    max_in = min(analog_max, adc_max_in)
    return {
        "option": opt, "g_total": g_total, "g_pre": gp, "g_adc": ga,
        "ein_dbu": dbu(ein), "ein_no_src_dbu": dbu(rss(e_pre, n_adc_in)),
        "out_noise_dbu": dbu(ein) + gtot,
        "adc_noise_dbfs": dbu(ein) + gtot - fs_dbu,
        "max_in_dbu": max_in, "analog_clip_in_dbu": analog_max,
        "adc_fs_in_dbu": adc_max_in,
        "dr_db": max_in - dbu(ein),
        "limiter": "ADC" if adc_max_in < analog_max else "analog",
    }


def system_line(opt, bw_hz, bwkind, P, models, adc, enbw_a, flat_bw, temp):
    m = models[opt]
    gp = m["line_gain"]
    ga = 0.0
    a, a_db, zin, rth = hpad(P["rs"], P["rp"], P["zsrc_line"], m["zpre_line"])
    e_src = johnson_vrms(P["zsrc_line"], temp, bw_hz)
    e_pad = johnson_vrms(rth, temp, bw_hz) / a
    e_pre = pre_ein_vrms(m, gp, par(2 * P["rs"] + P["zsrc_line"], P["rp"]),
                         temp, bw_hz) / a
    n_adc = adc_noise_vrms(ga, bwkind, P["fs_vrms"], enbw_a, flat_bw, *adc) / (a * lin(gp))
    ein = rss(e_src, e_pad, e_pre, n_adc)
    fs_dbu = dbu(P["fs_vrms"])
    dbfs24 = P["max_line"] + a_db + gp + ga - fs_dbu
    dbfs_ov = dbfs24 + P["overshoot"]
    analog_margin = m["clip"] - (P["max_line"] + P["overshoot"] + a_db + gp)
    return {
        "option": opt, "a_db": a_db, "zin": zin, "g_pre": gp,
        "ein_line_dbu": dbu(ein), "pad_share_dbu": dbu(e_pad),
        "adc_share_dbu": dbu(n_adc),
        "dr_line_db": P["max_line"] - dbu(ein),
        "dbfs_at_24": dbfs24, "dbfs_at_24_plus_ov": dbfs_ov,
        "analog_margin_db": analog_margin,
    }


# -----------------------------------------------------------------------------
# Phantom discharge screening (first-order RC, per leg; no clamp diodes modeled)
# -----------------------------------------------------------------------------
def rc_time(v0, v_target, r, c):
    return r * c * math.log(v0 / v_target)


def phantom_rows(P, temp):
    rows = []
    v0 = 48.0
    feed = P["feed_r"]
    for c_uf in P["c_block_list"]:
        c = c_uf * 1e-6 + P["c_cable_nf"] * 1e-9
        # S1: rail actively collapsed to 0 V while K_48V still closed
        rows.append({"scenario": "S1 rail-collapse via feed", "r_ohm": feed,
                     "c_uf": c_uf, "t1_s": rc_time(v0, 1.0, feed, c),
                     "t01_s": rc_time(v0, 0.1, feed, c),
                     "p_w": None, "v_mic5mA": None,
                     "note": "K_48V closed, rail pulled to 0 V (active discharge)"})
        # S3: mic present, K_48V open (mic CM path only)
        for rmic in P["r_mic_list"]:
            rows.append({"scenario": "S3 mic present (K_48V open)", "r_ohm": rmic,
                         "c_uf": c_uf, "t1_s": rc_time(v0, 1.0, rmic, c),
                         "t01_s": rc_time(v0, 0.1, rmic, c),
                         "p_w": None, "v_mic5mA": None,
                         "note": "R_mic CM path ASSUMPTION; reservoir caps ignored"})
        # S2: K_48V open, no mic, permanent CM bleed per leg
        for rb in P["bleed_list"]:
            vth = v0 * rb / (rb + feed)          # no-mic steady state (phantom ON)
            rth = par(rb, feed)
            p = vth * vth / rb
            v5 = vth - 0.005 * rth               # node V with 5 mA/leg mic draw
            rows.append({"scenario": "S2 CM bleed, no mic", "r_ohm": rb,
                         "c_uf": c_uf, "t1_s": rc_time(v0, 1.0, rb, c),
                         "t01_s": rc_time(v0, 0.1, rb, c),
                         "p_w": p, "v_mic5mA": v5,
                         "note": "permanent bleed loads phantom; V(mic 5mA/leg)"})
        # S4: switched bleed only during discharge (no phantom loading)
        rsw = P["r_switched"]
        rows.append({"scenario": "S4 switched bleed (discharge only)", "r_ohm": rsw,
                     "c_uf": c_uf, "t1_s": rc_time(v0, 1.0, rsw, c),
                     "t01_s": rc_time(v0, 0.1, rsw, c),
                     "p_w": v0 * v0 / rsw, "v_mic5mA": None,
                     "note": "pulse only: E=0.5*C*V^2=%.1f mJ; P listed is initial"
                             % (0.5 * c * v0 * v0 * 1e3)})
    return rows


# -----------------------------------------------------------------------------
# Self-test
# -----------------------------------------------------------------------------
def self_test(P, models, adc, enbw_a, flat_bw, temp, params_loaded):
    fails = []
    n = 0

    def check(name, ok, detail=""):
        nonlocal n
        n += 1
        print("  [%s] %02d %s %s" % ("PASS" if ok else "FAIL", n, name, detail))
        if not ok:
            fails.append(name)

    e150 = johnson_vrms(150.0, 298.15, 20000.0)
    check("150 Ohm Johnson @20 kHz/25C ~= -130.8 dBu",
          abs(dbu(e150) - (-130.8)) <= 0.1, "(%.3f dBu)" % dbu(e150))

    a, a_db, zin, rth = hpad(P["rs"], P["rp"])
    check("H-pad atten vs docs -20.06 dB within 0.05 dB",
          abs(a_db - (-20.06)) <= 0.05, "(%.4f dB)" % a_db)
    check("H-pad atten vs params target within 0.25 dB (check_params rule)",
          abs(a_db - P["pad_target"]) < 0.25, "(target %.1f)" % P["pad_target"])
    check("H-pad Z_in >= min bridging and == 11080 Ohm +-1",
          zin >= P["zin_min"] and abs(zin - 11080.0) <= 1.0, "(%.1f Ohm)" % zin)

    i24 = v_from_dbu(P["max_line"]) / zin
    check("H-pad current at +24 dBu < 1.3 mA (docs/08 claim)",
          i24 < 1.3e-3, "(%.3f mA)" % (i24 * 1e3))

    check("A-weighting |A(1 kHz)| <= 0.02 dB",
          abs(10 * math.log10(a_weight_mag2(1000.0))) <= 0.02)
    check("A-weighted ENBW(20 Hz-20 kHz) in [11k,14k] Hz",
          11000.0 <= enbw_a <= 14000.0, "(%.0f Hz)" % enbw_a)
    pen = -10 * math.log10(enbw_a / 20000.0)
    check("A-wt white-noise credit vs 20 kHz flat in [1.5,3.0] dB",
          1.5 <= pen <= 3.0, "(%.2f dB)" % pen)

    tau = 100e3 * 22e-6
    t1 = rc_time(48.0, 1.0, 100e3, 22e-6)
    check("RC decay matches exp(-t/RC) (round trip 1e-9)",
          abs(48.0 * math.exp(-t1 / tau) - 1.0) < 1e-9)
    check("RC t(<0.1 V) > t(<1.0 V), ln(480)/ln(48) ratio",
          abs(rc_time(48, 0.1, 1e5, 22e-6) / t1 - math.log(480) / math.log(48)) < 1e-9)

    check("dBu round trip + 2 Vrms FS = +8.238 dBu vs params 8.2 +-0.05",
          abs(dbu(v_from_dbu(12.34)) - 12.34) < 1e-9
          and abs(dbu(P["fs_vrms"]) - P["fs_dbu_params"]) <= 0.05,
          "(%.3f vs %.1f)" % (dbu(P["fs_vrms"]), P["fs_dbu_params"]))

    zl = 40e3
    e_th = johnson_vrms(hpad(P["rs"], P["rp"], 100.0, zl)[3], temp, flat_bw)
    e_ex = hpad_noise_explicit(P["rs"], P["rp"], 100.0, zl, temp, flat_bw)
    check("Thevenin pad noise == per-resistor RSS within 0.01 dB",
          abs(dbu(e_th) - dbu(e_ex)) <= 0.01, "(%.4f vs %.4f dBu)" % (dbu(e_th), dbu(e_ex)))

    m1 = models["A1_THAT1580"]
    for g, ref in ((0, -109.0), (20, -123.0), (40, -128.5), (60, -129.8)):
        ein = dbu(rss(johnson_vrms(150, temp, flat_bw),
                      pre_ein_vrms(m1, float(g), 150, temp, flat_bw)))
        check("THAT1580 model vs DS fig3 @%d dB (150R,22Hz-22kHz) +-1.2 dB" % g,
              abs(ein - ref) <= 1.2, "(model %.2f vs DS %.1f)" % (ein, ref))

    m6 = models["B_THAT6263_ADCPGA"]
    for g, ref in ((-8, -102.5), (1, -111.0), (22, -125.0), (34, -126.0)):
        ein = dbu(rss(johnson_vrms(150, temp, 20000.0),
                      pre_ein_vrms(m6, float(g), 150, temp, 20000.0)))
        check("THAT6263 model vs DS EIN @%+d dB (150R,20kHz) +-1.2 dB" % g,
              abs(ein - ref) <= 1.2, "(model %.2f vs DS %.1f)" % (ein, ref))

    mpg = models["A2_PGA2500"]
    ein30 = dbu(rss(johnson_vrms(150, temp, 20000.0),
                    pre_ein_vrms(mpg, 30.0, 150, temp, 20000.0)))
    check("PGA2500 model reproduces DS EIN@30 dB = -128 dBu +-0.15",
          abs(ein30 - DS_PGA2500_EIN30) <= 0.15, "(%.2f)" % ein30)

    ncore, npga = adc
    dr0 = -20 * math.log10(rss(ncore, npga) / P["fs_vrms"])
    dr12 = -20 * math.log10(rss(ncore / lin(12), npga) / (P["fs_vrms"] / lin(12)))
    check("ADC model reproduces DS DR 108/103 dB (DRE off, A-wt) +-0.05",
          abs(dr0 - 108.0) <= 0.05 and abs(dr12 - 103.0) <= 0.05,
          "(%.2f / %.2f)" % (dr0, dr12))

    rb = 100e3
    vth = 48.0 * rb / (rb + P["feed_r"])
    check("Phantom bleed divider 100k: V=44.95 V, P=20.2 mW +-1%",
          abs(vth - 44.947) < 0.01 and abs(vth * vth / rb - 0.0202) < 2e-4,
          "(%.3f V, %.2f mW)" % (vth, vth * vth / rb * 1e3))
    check("RC screening t1(6810 Ohm,10 uF) = 0.264 s +-1 ms",
          abs(rc_time(48, 1.0, 6810.0, 10e-6) - 0.2636) < 1e-3)

    e0 = system_mic("A1_THAT1580", 0.0, flat_bw, "flat", P, models, adc, enbw_a, flat_bw, temp)
    e20 = system_mic("A1_THAT1580", 20.0, flat_bw, "flat", P, models, adc, enbw_a, flat_bw, temp)
    e60 = system_mic("A1_THAT1580", 60.0, flat_bw, "flat", P, models, adc, enbw_a, flat_bw, temp)
    check("EIN monotonic with gain (A1: 0>20>60 dB)",
          e0["ein_dbu"] > e20["ein_dbu"] > e60["ein_dbu"])
    check("ADC-FS input point falls 1 dB per dB of gain",
          abs((e20["adc_fs_in_dbu"] - e60["adc_fs_in_dbu"]) - 40.0) < 1e-9)

    if params_loaded:
        check("Baseline constants sourced from params/ (rs,rp,fs,+24 dBu)",
              all(r["tag"] == "PARAMS" for r in P["prov"].rows
                  if r["name"] in ("h_pad.r_series_ohm", "h_pad.r_shunt_ohm",
                                   "adc_full_scale_vrms", "max_line_input_dbu")))
    print("  %d checks, %d failures" % (n, len(fails)))
    return fails


# -----------------------------------------------------------------------------
# Main
# -----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="GAP-06/M3B AFE noise & headroom budget (ANALYTICAL model, no bench data)")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--params-dir", default=str(ROOT / "params"))
    ap.add_argument("--json", default=None, help="also write full results as JSON")
    ap.add_argument("--temperature-k", type=float, default=T_DEFAULT)
    ap.add_argument("--gains", default="0,10,20,30,40,50,60,65")
    ap.add_argument("--rsrc-mic", type=float, default=None, help="mic source R (default 150, EIN convention)")
    ap.add_argument("--zsrc-line", type=float, default=None, help="line source R (default 100 ASSUMPTION)")
    ap.add_argument("--rails-1580", type=float, default=None, help="THAT1580 +/- rail (default 15 ASSUMPTION)")
    ap.add_argument("--vad", type=float, default=None, help="626x ADC-driver supply (default 5.0 DATASHEET)")
    ap.add_argument("--zin-line-a1", type=float, default=None, help="1580 stage diff Z in line mode (default 20k ASSUMPTION)")
    ap.add_argument("--zin-line-a2", type=float, default=None, help="PGA2500 diff input Z (default 4k VERIFY_DATASHEET)")
    ap.add_argument("--zin-line-b", type=float, default=None, help="6263 diff Z in line mode, termination switched out (default 40k DATASHEET app)")
    ap.add_argument("--pga2500-eout", type=float, default=None, help="PGA2500 unity input-referred noise density V/rtHz (default 20n ASSUMPTION)")
    ap.add_argument("--overshoot-db", type=float, default=None, help="line transient overshoot above +24 dBu (default 3 ASSUMPTION)")
    ap.add_argument("--c-block-uf", default=None, help="comma list of C_block candidates uF (default 10,22,47)")
    ap.add_argument("--bleed-ohm", default=None, help="comma list of CM bleed candidates Ohm (default 10k,22k,47k,100k,220k,330k)")
    ap.add_argument("--r-mic-cm", default=None, help="comma list of mic CM discharge path R (default 2000,3300,10000 ASSUMPTION)")
    ap.add_argument("--r-switched", type=float, default=None, help="switched discharge R (default 2200 ASSUMPTION)")
    ap.add_argument("--c-cable-nf", type=float, default=None, help="cable+stray C per leg nF (default 10 ASSUMPTION)")
    args = ap.parse_args()

    prov = Prov()
    pdir = pathlib.Path(args.params_dir)
    afe = {}
    params_loaded = False
    if yaml is not None and (pdir / "analog_frontend.yaml").is_file():
        with open(pdir / "analog_frontend.yaml", "r", encoding="utf-8") as f:
            afe = yaml.safe_load(f) or {}
        params_loaded = True
    else:
        print("WARNING: pyyaml or params/analog_frontend.yaml unavailable; "
              "using flagged FALLBACK defaults (repo values as of GAP-06 handoff).")

    def pg(path, default, cli, name, unit, ref="built-in default"):
        return pget(afe, path, default, cli, prov, name, unit, ref)

    P = {}
    P["rs"] = pg("analog_frontend.h_pad.r_series_ohm", 4990.0, None, "h_pad.r_series_ohm", "Ohm")
    P["rp"] = pg("analog_frontend.h_pad.r_shunt_ohm", 1100.0, None, "h_pad.r_shunt_ohm", "Ohm")
    P["pad_tol"] = pg("analog_frontend.h_pad.resistor_tolerance_pct", 0.1, None, "h_pad.resistor_tolerance_pct", "%")
    P["pad_target"] = pg("analog_frontend.h_pad.target_attenuation_db", -20.0, None, "h_pad.target_attenuation_db", "dB")
    P["zin_min"] = pg("analog_frontend.h_pad.min_bridging_impedance_ohm", 10000.0, None, "h_pad.min_bridging_impedance_ohm", "Ohm")
    P["max_line"] = pg("analog_frontend.max_line_input_dbu", 24.0, None, "max_line_input_dbu", "dBu")
    P["fs_vrms"] = pg("analog_frontend.adc_full_scale_vrms", 2.0, None, "adc_full_scale_vrms", "Vrms")
    P["fs_dbu_params"] = pg("analog_frontend.adc_full_scale_dbu", 8.2, None, "adc_full_scale_dbu", "dBu")
    P["g6263_min"] = pg("analog_frontend.that6263.min_gain_db", -8.0, None, "that6263.min_gain_db", "dB")
    P["g6263_max"] = pg("analog_frontend.that6263.max_gain_db", 34.0, None, "that6263.max_gain_db", "dB")
    P["g6263_step"] = pg("analog_frontend.that6263.step_db", 3.0, None, "that6263.step_db", "dB")
    P["g6263_maxin"] = pg("analog_frontend.that6263.max_input_dbu", 16.5, None, "that6263.max_input_dbu", "dBu")
    P["g6263_line"] = pg("analog_frontend.that6263.default_line_mode_gain_db", 1.0, None, "that6263.default_line_mode_gain_db", "dB")
    P["feed_r"] = pg("analog_frontend.phantom_48v.feed_resistor_ohm", 6810.0, None, "phantom_48v.feed_resistor_ohm", "Ohm")
    P["discharge_win"] = afe.get("analog_frontend", {}).get("phantom_48v", {}).get("discharge_wait_ms", [200, 500])
    prov.add("phantom_48v.discharge_wait_ms", str(P["discharge_win"]), "ms",
             "PARAMS" if params_loaded else "FALLBACK", "params/analog_frontend.yaml")
    P["mute_fade"] = afe.get("analog_frontend", {}).get("phantom_48v", {}).get("mute_fade_ms", [10, 20])
    P["settle"] = afe.get("analog_frontend", {}).get("phantom_48v", {}).get("relay_settle_ms", [10, 15])

    def opt_cli(val, default):
        return val if val is not None else default

    P["rsrc_mic"] = prov.add("mic source R (EIN conv.)", opt_cli(args.rsrc_mic, 150.0), "Ohm",
                             "ASSUMPTION", "EIN standard 150 Ohm source (docs/08, THAT/TI conditions)")
    P["zsrc_line"] = prov.add("line source R", opt_cli(args.zsrc_line, 100.0), "Ohm",
                              "ASSUMPTION", "typical pro line output 50-200 Ohm; CLI --zsrc-line")
    P["rails_1580"] = prov.add("THAT1580 rails +/-", opt_cli(args.rails_1580, 15.0), "V",
                               "ASSUMPTION", "docs/08 +26 dBu class I/O at +-15 V; DS allows +-5..+-18 V")
    P["vad"] = prov.add("626x VAD", opt_cli(args.vad, 5.0), "V",
                        "DATASHEET", "THAT626x DS: VAD=+5 V, LV out 0.5..VAD-0.5 V")
    P["zin_line_a1"] = prov.add("1580 stage Zin (line)", opt_cli(args.zin_line_a1, 20e3), "Ohm",
                                "ASSUMPTION", "bias network design choice; >=100k recommended (see T1)")
    P["zin_line_a2"] = prov.add("PGA2500 diff Zin", opt_cli(args.zin_line_a2, 4e3), "Ohm",
                                "VERIFY_DATASHEET", "TI SBOS232 input R per pin not confirmed; placeholder 2k/pin")
    P["zin_line_b"] = prov.add("6263 Zin (line, R9 out)", opt_cli(args.zin_line_b, 40e3), "Ohm",
                               "DATASHEET", "THAT626x app: R5/R6=20k bias; R9 termination MUST switch out in line mode")
    P["pga2500_eout"] = prov.add("PGA2500 unity e_out", opt_cli(args.pga2500_eout, 20e-9), "V/rtHz",
                                 "VERIFY_DATASHEET", "unity-gain EIN not published in extracted sources")
    P["overshoot"] = prov.add("line overshoot above +24", opt_cli(args.overshoot_db, 3.0), "dB",
                              "ASSUMPTION", "worst-case transient margin scenario; CLI --overshoot-db")
    P["c_block_list"] = [float(x) for x in (args.c_block_uf or "10,22,47").split(",")]
    prov.add("C_block candidates", str(P["c_block_list"]), "uF", "ASSUMPTION",
             "22 uF = THAT626x app C4/C5; 47 uF = THAT1580 app C4/C5; 10 uF = fast-discharge candidate")
    P["bleed_list"] = [float(x) for x in (args.bleed_ohm or "10e3,22e3,47e3,100e3,220e3,330e3").split(",")]
    prov.add("CM bleed candidates/leg", str([int(x) for x in P["bleed_list"]]), "Ohm", "ASSUMPTION", "sizing sweep")
    P["r_mic_list"] = [float(x) for x in (args.r_mic_cm or "2000,3300,10000").split(",")]
    prov.add("mic CM path candidates", str([int(x) for x in P["r_mic_list"]]), "Ohm", "ASSUMPTION", "condenser output stage DC path; bench TBD")
    P["r_switched"] = prov.add("switched discharge R", opt_cli(args.r_switched, 2200.0), "Ohm", "ASSUMPTION", "MOSFET/relay-engaged only during discharge")
    P["c_cable_nf"] = prov.add("cable C per leg", opt_cli(args.c_cable_nf, 10.0), "nF", "ASSUMPTION", "~100 m x 100 pF/m")
    P["prov"] = prov

    prov.add("THAT1580 e_n / e_out / i_n", "1.0n / 18.3n / 1.5p", "V/rtHz,A/rtHz", "DATASHEET",
             "THAT1580 DS 600187r01: eN@60dB=1.0n, eN@0dB=18.3n (inputs gnd, 1 kHz), iN@60dB=1.5p; RA=RB=2.21k")
    prov.add("THAT1580 EIN anchors", "fig3 150R 22Hz-22kHz", "dBu", "DATASHEET",
             "0:-109 20:-123 40:-128.5 60:-129.8; A-wt 60:-132 (thatcorp.com DS)")
    prov.add("THAT1580 max out / in", "28.1 / 26", "dBu", "DATASHEET",
             "DS fig10 RL=2k @+-15 V typ 28.1; max diff in 26 dBu typ RG=open; swing (V+)-1 V/leg")
    prov.add("THAT5171 grid (production)", "5.6; 13.6..68.6 x1", "dB", "DATASHEET",
             "thatcorp.com 1580/5171 page; EIN -128 dBu @60 dB w/ controller (~2 dB vs fixed-RG coupon)")
    prov.add("PGA2500 EIN @30 dB", -128.0, "dBu", "DATASHEET",
             "TI PGA2500 page/SBOS232: Zs=150 Ohm, G=30 dB; BW condition VERIFY_DATASHEET (assumed 20 kHz unwt)")
    prov.add("PGA2500 gain / rails", "0 or 10..65 x1 / +-5", "dB/V", "DATASHEET",
             "TI PGA2500: unity + 10-65 dB 1 dB steps; requires +-5 V supplies")
    prov.add("THAT6263 EIN anchors", "-102.5/-111/-118.5/-125/-126", "dBu", "DATASHEET",
             "THAT626x DS rev05: -8/+1/+10/+22/+34 dB, Rs=150 Ohm, 20 kHz unweighted (6263 col.)")
    prov.add("THAT6263 rails / clip", "+-5 or +10/0; 2.83 Vrms", "V", "DATASHEET",
             "626x DS: VA=+-5 V typ, VAD=5 V, LV swing 0.5..4.5 V/leg -> +11.26 dBu diff clip")
    prov.add("ADC5140 DR (DRE off)", "108 / 103", "dB", "DATASHEET",
             "TI TLV320ADC5140 DS revA: A-wt, 10k input-Z, ch gain 0 / 12 dB, AVDD 3.3 V, FS 2 Vrms diff")
    prov.add("ADC5140 DR (DRE on)", "120 / 117", "dB", "DATASHEET",
             "2.5k / 10k input-Z sel., DRE_LVL=-36 dB, MAXGAIN=24 dB; level-dependent, NOT a fixed floor")
    prov.add("ADC5140 PGA / THD+N", "0..42 x1 / -98", "dB/dB", "DATASHEET",
             "channel gain 0-42 dB 1 dB steps; THD+N typ -98 dB @-1 dBFS; digital vol -100..+27 dB")
    prov.add("G6K-2F-Y DC5 coil", "237 Ohm, 21.1 mA, ~100 mW", "", "DATASHEET",
             "Omron en-g6k.pdf: 23 C +-10%; must-operate <=80%, must-release >=10%, max 150%")
    prov.add("G6K-2F-Y timing", "op<=3 ms, rel<=3 ms, bounce<=0.7 ms", "", "DATASHEET",
             "Omron en-g6k.pdf characteristics + distribution charts (23 C)")
    prov.add("G6K-2F-Y contacts", "1 A@30 VDC; max 60 VDC/125 VAC, 1 A", "", "DATASHEET",
             "Omron en-g6k.pdf: rated load 0.3 A@125 VAC / 1 A@30 VDC; UL 0.5 A@60 VDC; Ag(Au) bifurcated")
    prov.add("IEC 61938 P48 budget", "48 V / 6.81k / 10 mA", "", "DATASHEET",
             "phantom feed standard; params feed_resistor_ohm=6810 matches")

    temp = args.temperature_k
    flat_bw = 22000.0 - 22.0
    enbw_a = enbw_a_weighted(20.0, 20000.0)
    models = build_models(P, temp)
    adc = adc_model(P["fs_vrms"], enbw_a)
    gains = [float(x) for x in args.gains.split(",")]

    print("=" * 118)
    print("GAP-06 / M3B AFE NOISE & HEADROOM BUDGET -- ANALYTICAL MODEL (no bench data; all bench items PENDING_MEASUREMENT)")
    print("T = %.2f K | A-wt = IEC 61672 over 20 Hz-20 kHz (ENBW %.0f Hz) | unweighted = 22 Hz-22 kHz (%.0f Hz flat)"
          % (temp, enbw_a, flat_bw))
    print("=" * 118)
    print("\n[1] CONSTANT PROVENANCE")
    print(prov.table())

    if args.self_test:
        print("\n[SELF-TEST] physics sanity checks")
        fails = self_test(P, models, adc, enbw_a, flat_bw, temp, params_loaded)
        if fails:
            print("AFE_NOISE_BUDGET: FAIL (%s)" % ", ".join(fails))
            return 1
        print("AFE_NOISE_BUDGET: PASS")
        return 0

    # ---- thermal building blocks
    print("\n[2] THERMAL BUILDING BLOCKS (Johnson noise, ANALYTICAL)")
    a, a_db, zin, rth = hpad(P["rs"], P["rp"])
    rows2 = [
        ("150 Ohm mic source", johnson_vrms(150, temp, 20000.0), "20 kHz flat (EIN self-test anchor)"),
        ("150 Ohm mic source", johnson_vrms(150, temp, flat_bw), "22 Hz-22 kHz flat"),
        ("150 Ohm mic source", johnson_vrms(150, temp, enbw_a), "A-wt equivalent BW"),
        ("H-pad Thevenin Rth=%.0f Ohm (unloaded, Zsrc=0)" % rth, johnson_vrms(rth, temp, flat_bw), "pad output, 22 Hz-22 kHz"),
        ("H-pad Rth -> line input (+%.2f dB)" % -a_db, johnson_vrms(rth, temp, flat_bw) / a, "referred to line input, flat"),
        ("H-pad Rth -> line input", johnson_vrms(rth, temp, enbw_a) / a, "referred to line input, A-wt"),
    ]
    print("  %-52s %14s %14s   %s" % ("ELEMENT", "uVrms", "dBu", "CONDITION"))
    for name, v, cond in rows2:
        print("  %-52s %14.4f %14.2f   %s" % (name, v * 1e6, dbu(v), cond))
    print("  H-pad: atten=%.4f dB, Zin=%.0f Ohm (unloaded, params convention), series legs %.0f Ohm x2, shunt %.0f Ohm"
          % (a_db, zin, P["rs"], P["rp"]))
    i24 = v_from_dbu(P["max_line"]) / zin
    print("  +24 dBu through pad: I=%.3f mA rms; P(Rs)=%.2f mW each; P(Rp)=%.2f mW  -> 0603 fine (ANALYTICAL)"
          % (i24 * 1e3, i24 * i24 * P["rs"] * 1e3, (i24 * P["rp"]) ** 2 / P["rp"] * 1e3))

    # ---- mic-mode gain sweep
    results = {"mic": {}, "line": {}, "phantom": [], "meta": {
        "temperature_k": temp, "enbw_a_hz": enbw_a, "flat_bw_hz": flat_bw,
        "pad_atten_db": a_db, "pad_zin_ohm": zin}}
    for opt in models:
        print("\n[3] MIC MODE (PAD_OUT, 150 Ohm source) -- %s" % opt)
        print("  gain split: preamp dB + ADC PGA dB | EIN incl. 150R | DR vs min(analog clip, ADC FS) | all MODEL")
        print("  %5s %11s %9s %9s %9s %9s %9s %10s %8s" %
              ("G dB", "pre+adc", "EIN A", "EIN U", "DR A", "DR U", "MaxIn", "ADCn dBFS", "limit"))
        results["mic"][opt] = []
        for g in gains:
            ra = system_mic(opt, g, enbw_a, "awt", P, models, adc, enbw_a, flat_bw, temp)
            ru = system_mic(opt, g, flat_bw, "flat", P, models, adc, enbw_a, flat_bw, temp)
            if ra is None:
                print("  %5.0f %11s   n/a -- PGA2500 has no 1..9 dB gain settings (DATASHEET)" % (g, "-"))
                continue
            print("  %5.0f %5.0f+%-5.0f %9.2f %9.2f %9.2f %9.2f %9.2f %10.1f %8s" %
                  (g, ra["g_pre"], ra["g_adc"], ra["ein_dbu"], ru["ein_dbu"],
                   ra["dr_db"], ru["dr_db"], ru["max_in_dbu"], ru["adc_noise_dbfs"], ru["limiter"]))
            results["mic"][opt].append({"awt": ra, "flat": ru})
        if opt == "A1_THAT1580":
            print("  NOTE: coupon uses fixed RG=4420/(G-1); production THAT5171 grid is 5.6 / 13.6-68.6 dB")
            print("        and costs ~2 dB EIN at 60 dB (DATASHEET 1580/5171 page: -128 dBu vs -129.8 fixed-RG).")
            print("        BW at 65 dB extrapolates to ~200 kHz (MODEL from DS fig5) -- still >> 22 kHz.")
        if opt == "A2_PGA2500":
            print("  NOTE: flat e_n model saturates EIN above ~50 dB (model limitation; DS curve improves slightly).")
            print("        Unity-gain noise is an ASSUMPTION (VERIFY_DATASHEET); 1..9 dB gains do not exist on this part.")
        if opt == "B_THAT6263_ADCPGA":
            print("  NOTE: 6263 grid is -8,-5,...,+34 dB; remainder in ADC PGA (0-42 dB); DSP 0.1 dB trim interpolates.")
            print("        High-gain EIN is 6263-limited (~-126 dBu DS); ADC PGA noise / 50.1 is negligible there.")

    # ---- line mode
    print("\n[4] LINE MODE (PAD_IN, +24 dBu, source Z=%.0f Ohm ASSUMPTION) -- loaded pad math" % P["zsrc_line"])
    print("  %22s %8s %9s %8s %9s %9s %8s %9s %9s %9s" %
          ("OPTION", "atten", "Zin", "gpre", "EIN A", "EIN U", "DR A", "dBFS@24", "dBFS@+ov", "an.marg"))
    for opt in models:
        la = system_line(opt, enbw_a, "awt", P, models, adc, enbw_a, flat_bw, temp)
        lu = system_line(opt, flat_bw, "flat", P, models, adc, enbw_a, flat_bw, temp)
        print("  %22s %8.2f %9.0f %8.1f %9.2f %9.2f %8.2f %9.2f %9.2f %9.2f" %
              (opt, la["a_db"], la["zin"], la["g_pre"], la["ein_line_dbu"], lu["ein_line_dbu"],
               la["dr_line_db"], la["dbfs_at_24"], la["dbfs_at_24_plus_ov"], la["analog_margin_db"]))
        results["line"][opt] = {"awt": la, "flat": lu}
    print("  atten/Zin deviate from unloaded -20.06 dB / 11080 Ohm because preamp Zin loads Rp.")
    print("  To hold -20.06 +-0.05 dB need Zin(preamp,line) >= ~200 kOhm, or calibrate pad to actual load.")
    print("  6263 mic termination R9 MUST be switched out in line mode (else ~-22 dB atten, MODEL).")
    print("  Line DR is ADC-limited for BOTH options (DRE off); pad thermal noise sits ~20 dB below ADC floor.")

    # ---- phantom
    print("\n[5] +48 V PHANTOM DISCHARGE SCREENING (first-order RC per leg, V0=48 V worst case, no mic)")
    print("    params discharge_wait_ms = %s; mute_fade_ms = %s; relay_settle_ms = %s" %
          (P["discharge_win"], P["mute_fade"], P["settle"]))
    print("    NOTE: ignores clamp diodes / mic reservoir caps; THAT R3/R4+D1..D4 dump C_block charge into rails")
    print("          (220 uF on VA- per 626x DS). Real timing is PENDING_MEASUREMENT (bench T3).")
    print("  %-38s %9s %7s %9s %9s %9s %10s  %s" %
          ("SCENARIO", "R Ohm", "C uF", "t<1V s", "t<0.1V s", "P mW", "V@5mA/leg", "WINDOW t<1V"))
    wlo, whi = P["discharge_win"][0] / 1e3, P["discharge_win"][1] / 1e3
    for r in phantom_rows(P, temp):
        inwin = "IN" if wlo <= r["t1_s"] <= whi else ("FAST" if r["t1_s"] < wlo else "SLOW")
        p = "-" if r["p_w"] is None else "%.1f" % (r["p_w"] * 1e3)
        v5 = "-" if r["v_mic5mA"] is None else "%.1f" % r["v_mic5mA"]
        print("  %-38s %9.0f %7.0f %9.3f %9.3f %9s %10s  %s" %
              (r["scenario"], r["r_ohm"], r["c_uf"], r["t1_s"], r["t01_s"], p, v5, inwin))
        results["phantom"].append(r)
    print("  Feed resistors: P=(5 mA)^2*6810 = 170 mW each at 10 mA mic; short-fault P=48^2/6810 = 338 mW")
    print("  continuous -> use >=0.5 W parts (ANALYTICAL). Permanent bleed <=22k starves a 10 mA mic (<11 V).")
    print("  200-500 ms window is only met with C_block<=~12 uF via feed path, or mic present (~3.3k), or a")
    print("  switched ~2.2k bleed. With 22-47 uF and K_48V open + no mic, passive bleed cannot meet it -> M3B decision.")

    # ---- headroom / transient
    print("\n[6] ADC DIGITAL HEADROOM & WORST-CASE TRANSIENT MARGIN (ANALYTICAL; assumptions flagged above)")
    fs = dbu(P["fs_vrms"])
    for opt in models:
        la = results["line"][opt]["awt"]
        print("  %-22s default line gain %+5.1f dB: +24 dBu -> %6.2f dBFS (margin %5.2f dB); +%d dB overshoot -> %6.2f dBFS %s"
              % (opt, la["g_pre"], la["dbfs_at_24"], -la["dbfs_at_24"], int(P["overshoot"]),
                 la["dbfs_at_24_plus_ov"], "CLIPS" if la["dbfs_at_24_plus_ov"] > 0 else "ok"))
    print("  Residual phantom DC step switched into preamp (why <0.1 V target + mute matter):")
    for gpre in (34.0, 1.0):
        for vres in (1.0, 0.1):
            out_dbu = dbu(vres) + gpre
            print("    g=%+5.1f dB, Vres=%.1f V -> %+.1f dBu at ADC = %+.1f dBFS -> %s (MODEL)"
                  % (gpre, vres, out_dbu, out_dbu - fs,
                     "HARD CLIP" if out_dbu > fs else "within FS (still a loud thump)"))
    print("  DRE ON (optional bench row): low-level DR rises 108->117 dB A-wt (10k Z sel., DATASHEET) only for")
    print("  signals below DRE_LVL=-36 dBFS with <=24 dB dynamic gain; it is NOT a fixed noise floor and does")
    print("  not improve large-signal line DR. Keep DRE OFF for the GAP-06 A/B comparison (deterministic).")
    print("  626x power-up: CG=470 uF vs internal RG=250k at min gain -> tau ~2 min; DS procedure: enable at")
    print("  +34 dB (tau ~21 ms) with system muted, wait a few hundred ms, then set target gain (DATASHEET).")
    print("  Relay budget: 2x G6K-2F-Y DC5 coils in parallel = 42.2 mA/ch @5 V; 16 ch simultaneous = 675 mA")
    print("  (DATASHEET coil 237 Ohm/21.1 mA) -> 74HC595 + transistor drivers; stagger scene recalls (MODEL).")
    print("  Phantom break: 48 V x <=14.1 mA inrush = 0.68 W < 30 W max, but 48 VDC > 30 VDC rated-load voltage")
    print("  (max 60 VDC) -> interlock K_LINE=1 => K_48V=0 + discharge wait is MANDATORY (docs/05, docs/08).")

    print("\n[7] VERIFY_DATASHEET ITEMS (human double-check before schematic freeze)")
    for r in prov.rows:
        if r["tag"] == "VERIFY_DATASHEET":
            print("  - %s = %s %s : %s" % (r["name"], r["value"], r["unit"], r["ref"]))
    print("  - PGA2500 EIN bandwidth/weighting condition (assumed 20 kHz unweighted incl. 150 Ohm)")
    print("  - PGA2500 max output swing / input limit at +-5 V (clip model uses 1.5 V/leg headroom ASSUMPTION)")
    print("  - THAT1580 bandwidth & THD at 65 dB fixed RG=2.49 Ohm (extrapolated from DS fig5/fig6)")
    print("  - TLV320ADC5140 unweighted noise (converted from A-wt DR assuming white noise)")
    print("  - THAT5171 EIN penalty vs fixed-RG at each grid gain (page quotes -128 dBu @60 dB only)")
    print("  - G6K-2F-Y DC endurance at 48 VDC / <=15 mA (rated load is 1 A @ 30 VDC; UL 0.5 A @ 60 VDC)")

    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump({"provenance": prov.rows, "results": results}, f, indent=2)
        print("\nJSON written: %s" % args.json)
    print("\nDone. All figures above are ANALYTICAL/DATASHEET; bench verification is PENDING_MEASUREMENT.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
