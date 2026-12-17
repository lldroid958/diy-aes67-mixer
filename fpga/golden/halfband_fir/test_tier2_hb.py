"""Tier-2 (Gate A1) Python verification for halfband_fir - WMAS 48<->96 kHz bridge, Phase 0.

Run from repo root:
    python3 -m unittest fpga/golden/halfband_fir/test_tier2_hb.py
or: python3 fpga/golden/halfband_fir/test_tier2_hb.py
Deps (stdlib + these): python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"

Gates & vectors are READ from fpga/golden/contracts/halfband_fir.yaml (single source
of truth, AGENTS.md Sec.1). Nothing is weakened to pass (AGENTS.md Sec.2.2).

PHASE-0 EXPECTATION (derived bottom-up in the contract, NOT fitted): the 23-tap
prototype is ORDER-limited (~39 dB stopband / ~0.1 dB ripple vs the 90 dB / 0.01 dB
gates). TestMagnitudeOrder is therefore expected to FAIL until an ECO resolves the
latency-vs-rejection trade (docs/11 Sec.5 ~11 samples @ 96 kHz). TestRemedyOrder
verifies the longer-filter remedy. All arithmetic/structural/mutation gates pass.
"""
from __future__ import annotations
import math
import os
import sys
import unittest
from pathlib import Path
import numpy as np

try:
    from . import hb_model as m
except ImportError:  # direct-script execution
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import hb_model as m

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "halfband_fir.yaml"
FAST = os.environ.get("TIER2_FAST", "0") == "1"
WORST = {}          # mode -> worst-case measured values
FINDINGS = []       # Phase-0 gate shortfalls for the report

def load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)

C = load_contract()
G = C.get("tier2_gate", C.get("tier2_gate_preliminary"))
VM = C["vector_matrix"]
MODES = list(G["run_at_modes"])
N = int(VM["fast_record_len"] if FAST else VM["record_len"])
LEVELS = list(VM["levels_dbfs"]) if not FAST else [-7.0, -60.0]
GRID_TONES = list(VM["grid_tones_hz"]) if not FAST else [997.0, 19000.0]
OFFGRID = float(VM["offgrid_tone_hz"])
ALIAS_TONES = list(VM["alias_tones_hz"])
SEEDS = list(VM["noise_seeds"]) if not FAST else [7]
NTONE = int(VM["multitone_count"]) if not FAST else 16
FS_CORE = float(C["sample_rate_policy"]["filter_core_rate_hz"])
PB_LO, PB_HI = (float(v) for v in G["passband_hz"])
SB_LO, SB_HI = (float(v) for v in G["stopband_hz"])
RIPPLE_MAX = float(G["passband_ripple_db_max"])
STOP_MIN = float(G["stopband_atten_db_min"])
GD_NOM = float(G["group_delay_samples_at_96k"])
GD_ERR = float(G["group_delay_error_samples_max"])
GD_EPS = float(G["group_delay_numerical_eps"])
ARITH_MAX = float(G["arithmetic_residual_rms_dbfs_max"])
TOTAL_MAX = float(G["total_residual_rms_dbfs_max"])
MASK_MAX = float(G["magnitude_mask_db"])
SPUR_MAX = float(G["discrete_spur_dbfs_max"])
THDN_MAX = float(G["thdn_dbc_max"])
SNR_MIN = float(G["snr_db_min"])
BIAS_MAX = float(G["residual_mean_lsb_max"])
RATED_DBFS = float(G["rated_input_peak_dbfs"])
RATED = 10.0 ** (RATED_DBFS / 20.0)
SAT_MAX = int(G["sat_flag_events_max"])
DC_TOGGLES_MAX = int(G["dc_limit_cycle_toggles_max"])
ODD_EXACT = bool(G["interp_odd_phase_bit_exact"])
FS_IN = {"interp_2x": 48000.0, "decim_2x": 96000.0}
FS_OUT = {"interp_2x": 96000.0, "decim_2x": 48000.0}
Q = 2.0 ** -m.DATA_FRAC

def record(mode, **kw):
    d = WORST.setdefault(mode, {})
    for k, v in kw.items():
        if k == "sat":
            d[k] = d.get(k, 0) + v
        elif k in ("odd_exact", "struct"):
            d[k] = d.get(k, True) and v
        else:
            d[k] = max(d.get(k, -1e9), v)

def amp_dbfs(db):
    return 10.0 ** (db / 20.0)

def stim(kind, mode, n, amp, f0=997.0, seed=7):
    """Stimulus at the mode's INPUT rate. Returns (x, grid_freq_at_output_rate or None)."""
    fs_in, fs_out = FS_IN[mode], FS_OUT[mode]
    t = np.arange(n) / fs_in
    if kind == "grid":
        nout = 2 * n if mode == "interp_2x" else n // 2
        fo = round(f0 / fs_out * nout) * fs_out / nout
        return amp * np.sin(2 * np.pi * fo * t + 0.3), fo
    if kind == "offgrid":
        return amp * np.sin(2 * np.pi * OFFGRID * t + 0.1), None
    if kind == "multitone":
        freqs = np.geomspace(30.0, min(19000.0, fs_in * 0.45), NTONE)
        rng = np.random.default_rng(seed)
        ph = rng.uniform(0, 2 * np.pi, len(freqs))
        x = np.zeros(n)
        for f, p in zip(freqs, ph):
            x += np.sin(2 * np.pi * f * t + p)
        x *= amp / np.max(np.abs(x))
        return x, None
    if kind == "noise":
        rng = np.random.default_rng(seed)
        return amp * rng.uniform(-1.0, 1.0, n), None
    if kind == "silence":
        return np.zeros(n), None
    if kind == "dc":
        return np.full(n, amp), None
    if kind == "impulse":
        x = np.zeros(n); x[0] = amp
        return x, None
    if kind == "step":
        return np.full(n, amp), None
    raise ValueError(kind)

def steady(mode):
    return slice(64, None)   # skip the 23-tap fill transient (aligned by declared latency)

def arith_pred(mode):
    """Bottom-up single-site rounding prediction (contract derivation (4))."""
    sig = Q / math.sqrt(12.0 if mode == "decim_2x" else 24.0)
    return 20.0 * math.log10(sig / (1.0 / math.sqrt(2.0)))

def response(coeffs, f, source):
    return m.freq_response(coeffs, f, FS_CORE, source)

def mag_metrics(coeffs, source):
    f = np.linspace(0.0, FS_CORE / 2, 20001)
    H = np.abs(response(coeffs, f, source))
    pb = (f >= PB_LO) & (f <= PB_HI)
    sb = (f >= SB_LO) & (f <= SB_HI)
    ripple = float(np.max(np.abs(20 * np.log10(H[pb]))))
    stop = float(-np.max(20 * np.log10(H[sb])))
    fsig = np.linspace(100.0, PB_HI, 2001)
    Hs = np.abs(response(coeffs, fsig, source))
    Hi = np.abs(response(coeffs, 48000.0 - fsig, source))
    image = float(np.min(20 * np.log10(Hs / Hi)))
    return ripple, stop, image

def spur_dbfs(resid, fs, fstim, exclude=4, extra_bins=()):
    r = np.asarray(resid); nn = len(r); w = np.hanning(nn)
    R = np.abs(np.fft.rfft(r * w)) / (nn / 2)
    mag = 20 * np.log10(R / (1 / math.sqrt(2)) + 1e-30)
    k = int(round(fstim / fs * nn))
    mag[max(0, k - exclude):k + exclude + 1] = -999
    mag[:2] = -999
    for fe in extra_bins:
        ke = int(round(fe / fs * nn))
        mag[max(0, ke - 2):ke + 3] = -999
    return float(np.max(mag))

def mean_lsb(resid):
    return float(np.mean(m.lsb(resid)))

class TestContractConsistency(unittest.TestCase):
    def test_contract_and_model_agree(self):
        self.assertEqual(C["status"], "draft_pending_phase0_tier2_vetting")
        self.assertEqual(C["block_class"], "linear_fir")
        self.assertEqual(m.NTAPS, 23); self.assertEqual(m.CENTER, 11)
        self.assertEqual(m.LATENCY_96K, 11)
        self.assertEqual(m.COEFF_FRAC, 23)
        self.assertEqual(int(C["numerics"]["accumulator_width_bits"]), 48)
        c = m.quantize_coeffs()
        self.assertEqual(list(c.words), list(C["coefficients"]["quantized_words_q1_23"]))
        self.assertEqual(c.center_word, int(C["coefficients"]["center_word_q1_23"]))
        b = m.accumulator_bounds(c)
        for g in (b["interp_output_gain_wc"], b["decim_output_gain_wc"]):
            self.assertLess(g * RATED, 1.0 - Q)
        for k in ("decim_L1", "interp_even_pre_gain", "interp_odd"):
            self.assertLess(b[k], b["limit"])

class TestStructural(unittest.TestCase):
    def test_exact_integer_structure(self):
        c = m.quantize_coeffs()
        sc = m.structural_checks(c)
        for mode in MODES:
            with self.subTest(mode=mode):
                self.assertTrue(sc["symmetry_exact"])
                self.assertTrue(sc["even_offsets_zero"])
                self.assertTrue(sc["center_word_exact"])
                self.assertTrue(sc["halfband_dc_nyquist_identity"])
                record(mode, struct=True)

    def test_interp_odd_phase_bit_exact(self):
        if not ODD_EXACT:
            self.skipTest("disabled by contract")
        rng = np.random.default_rng(42)
        x = rng.uniform(-RATED, RATED, 512)
        rb = m.hb_bit_accurate(x, "interp_2x")
        xq = m.quantize_signal(x)
        ok = all(int(rb.y_q[2 * mm + 1]) == (int(xq[mm - 5]) if mm >= 5 else 0)
                 for mm in range(len(x)))
        self.assertTrue(ok, "interp odd phase must be bit-exact delayed input")
        record("interp_2x", odd_exact=ok)

    def test_decim_center_path(self):
        X = 1234567
        x = np.zeros(64); x[0] = X / 2.0 ** m.DATA_FRAC
        rb = m.hb_bit_accurate(x, "decim_2x")
        self.assertEqual(int(rb.y_q[0]), m.round_nearest(X * (1 << 22), 23))
        self.assertTrue(np.all(rb.y_q[1:] == 0))

class TestGroupDelay(unittest.TestCase):
    def test_group_delay_exact_11(self):
        c = m.quantize_coeffs()
        fg = np.linspace(100.0, 19900.0, 2001)
        for src in ("exact", "quant"):
            gd = m.group_delay_samples(c, fg, source=src)
            for mode in MODES:
                with self.subTest(mode=mode, source=src):
                    self.assertLessEqual(abs(gd - GD_NOM), GD_ERR + GD_EPS)
                    record(mode, gd_err=abs(gd - GD_NOM))
        x = np.zeros(64); x[0] = RATED
        ri = m.hb_bit_accurate(x, "interp_2x")
        idx = np.arange(len(ri.y_q))
        centroid = float(np.sum(idx * np.abs(ri.y_q)) / np.sum(np.abs(ri.y_q)))
        self.assertLessEqual(abs(centroid - GD_NOM), GD_ERR + 1e-9)

    def test_latency_alignment_zero_lag(self):
        for mode in MODES:
            x, _ = stim("offgrid", mode, 4096, RATED)
            rb = m.hb_bit_accurate(x, mode)
            rf = m.hb_float64(x, mode, "exact")
            a = rb.y[64:]; b = rf.y[64:]
            xc = np.correlate(a - np.mean(a), b - np.mean(b), "full")
            lag = int(np.argmax(xc)) - (len(b) - 1)
            with self.subTest(mode=mode):
                self.assertEqual(lag, 0)

class TestQuantMask(unittest.TestCase):
    def test_quant_vs_float_mask(self):
        c = m.quantize_coeffs()
        f = np.linspace(PB_LO, PB_HI, 4001)
        dq = 20 * np.log10(np.abs(response(c, f, "quant")))
        de = 20 * np.log10(np.abs(response(c, f, "exact")))
        mask = float(np.max(np.abs(dq - de)))
        for mode in MODES:
            with self.subTest(mode=mode):
                self.assertLessEqual(mask, MASK_MAX + 1e-9)
                record(mode, mask=mask)

class TestMagnitudeOrder(unittest.TestCase):
    """THE order-limited gates (contract derivation (1)). Expected Phase-0 FAIL for N=23."""
    def test_passband_stopband_both_modes(self):
        c = m.quantize_coeffs()
        n_fail = 0
        for mode in MODES:
            for src in ("exact", "quant"):
                ripple, stop, image = mag_metrics(c, src)
                record(mode, ripple=ripple, stop=stop, image=image)
                tag = "%s/%s" % (mode, src)
                if ripple > RIPPLE_MAX:
                    n_fail += 1
                    FINDINGS.append(("passband_ripple_db", ripple, RIPPLE_MAX, tag))
                if stop < STOP_MIN:
                    n_fail += 1
                    FINDINGS.append(("stopband_atten_db", stop, STOP_MIN, tag))
                if mode == "interp_2x" and image < STOP_MIN:
                    n_fail += 1
                    FINDINGS.append(("interp_image_rejection_db", image, STOP_MIN, tag))
        msg = ("PHASE-0 FINDING (ORDER, not bits): %d magnitude-gate violations. The 23-tap "
               "half-band is order-limited: bottom-up Kaiser/Harris predicts ~34-42 dB at "
               "N=23 for an 8 kHz transition @ 96 kHz, vs the 90 dB / 0.01 dB gates. "
               "Per AGENTS.md Sec.2.2 / docs/13 Sec.1: change topology, NEVER widen the gate. "
               "Remedy verified by TestRemedyOrder (Kaiser N=75, beta=9.51) but group delay "
               "37 > 11-sample latency budget (docs/11 Sec.5) => ECO decision required."
               % n_fail)
        self.assertEqual(n_fail, 0, msg)

class TestResiduals(unittest.TestCase):
    def test_arithmetic_and_total_matrix(self):
        for mode in MODES:
            for db in LEVELS:
                amp = amp_dbfs(db)
                kinds = [("grid", f) for f in GRID_TONES] + [("offgrid", None), ("multitone", None)] + [("noise", s) for s in SEEDS]
                for kind, par in kinds:
                    if kind == "grid":
                        x, fo = stim(kind, mode, N, amp, f0=par)
                    elif kind == "noise":
                        x, fo = stim(kind, mode, N, amp, seed=par)
                    else:
                        x, fo = stim(kind, mode, N, amp)
                    rb = m.hb_bit_accurate(x, mode)
                    xqf = m.quantize_signal(x) / 2.0 ** m.DATA_FRAC
                    rq = m.hb_float64(xqf, mode, coeff_source="quant")
                    rf = m.hb_float64(x, mode, coeff_source="exact")
                    sl = steady(mode)
                    arith = m.dbfs_rms(rb.y[sl] - rq.y[sl])
                    total = m.dbfs_rms(rb.y[sl] - rf.y[sl])
                    sat = int(rb.sat_flag.sum())
                    tag = "%s %g dBFS %s" % (mode, db, kind)
                    with self.subTest(arith=tag):
                        self.assertLessEqual(arith, ARITH_MAX)
                        self.assertLessEqual(abs(arith - arith_pred(mode)), 3.0,
                                             "arith meas %.2f vs bottom-up pred %.2f" % (arith, arith_pred(mode)))
                    with self.subTest(total=tag):
                        self.assertLessEqual(total, TOTAL_MAX)
                    with self.subTest(sat=tag):
                        self.assertLessEqual(sat, SAT_MAX)
                    record(mode, arith=arith, total=total, sat=sat)

    def test_steady_state_total_crosscheck(self):
        c = m.quantize_coeffs()
        fg = np.geomspace(50.0, 19900.0, 3000)
        dH = np.abs(response(c, fg, "quant") - response(c, fg, "exact"))
        fw = float(fg[int(np.argmax(dH))])
        pred = 20 * math.log10(max(float(np.max(dH)) * RATED, 1e-30) / (1 / math.sqrt(2)))
        for mode in MODES:
            t = np.arange(N) / FS_IN[mode]
            x = RATED * np.sin(2 * np.pi * fw * t + 0.3)
            rb = m.hb_bit_accurate(x, mode)
            rf = m.hb_float64(x, mode, "exact")
            sl = steady(mode)
            meas = m.dbfs_rms(rb.y[sl] - rf.y[sl])
            with self.subTest(mode=mode):
                if pred > -140.0:
                    self.assertLess(abs(meas - pred), 6.0,
                                    "total meas %.1f vs grid-|dH| pred %.1f dBFS" % (meas, pred))
                self.assertLessEqual(meas, TOTAL_MAX)
                record(mode, total=meas)

class TestSpurThdnImd(unittest.TestCase):
    def test_grid_sine_spur_thdn_snr(self):
        for mode in MODES:
            for f0 in GRID_TONES:
                x, fo = stim("grid", mode, N, RATED, f0=f0)
                rb = m.hb_bit_accurate(x, mode)
                rq = m.hb_float64(m.quantize_signal(x) / 2.0 ** m.DATA_FRAC, mode, "quant")
                sl = steady(mode)
                resid = rb.y[sl] - rq.y[sl]
                spur = spur_dbfs(resid, FS_OUT[mode], fo)
                sig = m.dbfs_rms(rq.y[sl])
                thdn = m.dbfs_rms(resid) - sig
                snr = -thdn
                tag = "%s %g Hz" % (mode, f0)
                with self.subTest(spur=tag):
                    self.assertLess(spur, SPUR_MAX)
                with self.subTest(thdn=tag):
                    self.assertLessEqual(thdn, THDN_MAX)
                with self.subTest(snr=tag):
                    self.assertGreaterEqual(snr, SNR_MIN)
                record(mode, spur=spur, thdn=thdn, snr=snr)

    def test_multitone_imd(self):
        for mode in MODES:
            x, _ = stim("multitone", mode, N, RATED)
            rb = m.hb_bit_accurate(x, mode)
            rq = m.hb_float64(m.quantize_signal(x) / 2.0 ** m.DATA_FRAC, mode, "quant")
            sl = steady(mode)
            resid = rb.y[sl] - rq.y[sl]
            arith = m.dbfs_rms(resid)
            freqs = np.geomspace(30.0, min(19000.0, FS_IN[mode] * 0.45), NTONE)
            spur = spur_dbfs(resid, FS_OUT[mode], freqs[0], exclude=2, extra_bins=freqs[1:])
            with self.subTest(mode=mode):
                self.assertLessEqual(arith, ARITH_MAX)
                self.assertLess(spur, SPUR_MAX)
            record(mode, arith=arith, spur=spur)

class TestIdleDcRingout(unittest.TestCase):
    def test_silence_exact_zero(self):
        for mode in MODES:
            x, _ = stim("silence", mode, N, 0.0)
            rb = m.hb_bit_accurate(x, mode)
            with self.subTest(mode=mode):
                self.assertTrue(np.all(rb.y_q == 0), "idle silence not exact zero")
                self.assertEqual(int(rb.sat_flag.sum()), 0)
            record(mode, sat=0)

    def test_dc_no_limit_cycle(self):
        # No-limit-cycle = the steady state is bit-constant. For decim that is one level;
        # for interp the deterministic DC steady state has TWO constant polyphase levels
        # (even = filtered DC, odd = exact delayed DC; the two-level pattern is the
        # prototype's finite Nyquist rejection, NOT a limit cycle). Each phase must be
        # bit-constant. Fill (first 64) and zero-pad drain (last 16) windows are excluded.
        c = m.quantize_coeffs()
        dc_gain_err = abs(float(np.sum(c.hq)) - float(np.sum(c.ex)))
        for mode in MODES:
            for sgn in (1.0, -1.0):
                x, _ = stim("dc", mode, N, sgn * RATED)
                rb = m.hb_bit_accurate(x, mode)
                rf = m.hb_float64(x, mode, "exact")
                tail = rb.y_q[64:len(rb.y_q) - 16]
                if mode == "interp_2x":
                    toggles = (int(np.count_nonzero(np.diff(tail[0::2])))
                               + int(np.count_nonzero(np.diff(tail[1::2]))))
                else:
                    toggles = int(np.count_nonzero(np.diff(tail)))
                err_lsb = float(np.max(np.abs(m.lsb(rb.y[64:] - rf.y[64:]))))
                # Deterministic DC bound (3 sources, worst-case, NOT fitted):
                #   coeff-quant DC-gain error * mode gain * input,
                #   input quantization (<= 0.5 LSB) * mode gain,
                #   output rounding (<= 0.5 LSB). gain = 2 (interp even phase) / 1 (decim).
                gain = 2.0 if mode == "interp_2x" else 1.0
                bound = gain * (dc_gain_err * RATED * 2.0 ** m.DATA_FRAC + 0.5) + 0.5 + 1e-6
                with self.subTest(mode=mode, sign=sgn):
                    self.assertLessEqual(toggles, DC_TOGGLES_MAX, "DC tail toggling (limit cycle)")
                    self.assertLessEqual(err_lsb, bound)
                    self.assertEqual(int(rb.sat_flag.sum()), 0)
                record(mode, sat=0)

    def test_impulse_ringout_exact_zero(self):
        for mode in MODES:
            x, _ = stim("impulse", mode, N, RATED)
            rb = m.hb_bit_accurate(x, mode)
            nz = np.nonzero(rb.y_q)[0]
            last = int(nz[-1]) if len(nz) else -1
            span = 2 * m.NTAPS if mode == "interp_2x" else m.NTAPS
            with self.subTest(mode=mode):
                self.assertLess(last, span, "ring-out exceeds tap span")
                self.assertTrue(np.all(rb.y_q[last + 1:] == 0), "persistent LSB toggling after ring-out")
                self.assertEqual(int(rb.sat_flag.sum()), 0)
            record(mode, sat=0)

    def test_step_settles(self):
        for mode in MODES:
            x, _ = stim("step", mode, N, RATED)
            rb = m.hb_bit_accurate(x, mode)
            tail = rb.y_q[64:len(rb.y_q) - 16]
            if mode == "interp_2x":
                toggles = (int(np.count_nonzero(np.diff(tail[0::2])))
                           + int(np.count_nonzero(np.diff(tail[1::2]))))
            else:
                toggles = int(np.count_nonzero(np.diff(tail)))
            with self.subTest(mode=mode):
                self.assertEqual(toggles, 0, "step tail not settled (per-phase for interp)")

    def test_rounding_bias_gate(self):
        for mode in MODES:
            for kind in ("noise", "multitone", "offgrid"):
                x, _ = stim(kind, mode, N, RATED, seed=7)
                rb = m.hb_bit_accurate(x, mode)
                rq = m.hb_float64(m.quantize_signal(x) / 2.0 ** m.DATA_FRAC, mode, "quant")
                bias = abs(mean_lsb(rb.y[steady(mode)] - rq.y[steady(mode)]))
                with self.subTest(mode=mode, kind=kind):
                    self.assertLessEqual(bias, BIAS_MAX)
                record(mode, bias=bias)

class TestSaturation(unittest.TestCase):
    def test_rated_headroom_sat_zero(self):
        for mode in MODES:
            for kind in ("grid", "offgrid", "multitone", "noise", "impulse", "step"):
                x, _ = stim(kind, mode, N, RATED, f0=19000.0)
                rb = m.hb_bit_accurate(x, mode)
                with self.subTest(mode=mode, kind=kind):
                    self.assertLessEqual(int(rb.sat_flag.sum()), SAT_MAX)
                record(mode, sat=int(rb.sat_flag.sum()))

    def test_adversarial_sign_aligned_sat_zero(self):
        c = m.quantize_coeffs()
        # decim worst case: every odd sample aligned with its tap sign, even sample +rated
        x = np.zeros(256)
        for midx in range(20, 100):
            x[2 * midx] = RATED
            for k, w in zip(m.PAIR_OFFSETS, c.words):
                sgn = 1.0 if w >= 0 else -1.0
                if 2 * midx - k >= 0:
                    x[2 * midx - k] = sgn * RATED
                if 2 * midx + k < 256:
                    x[2 * midx + k] = sgn * RATED
        rb = m.hb_bit_accurate(x, "decim_2x")
        self.assertEqual(int(rb.sat_flag.sum()), 0)
        self.assertLessEqual(float(np.max(np.abs(rb.y))), 1.0 - Q + 1e-12)
        # interp: align the 12 even-phase inputs with tap signs around m=64
        xi = np.zeros(128)
        for i in range(6):
            sgn = 1.0 if c.hq[2 * i] >= 0 else -1.0
            xi[64 - i] = sgn * RATED
            xi[64 - 11 + i] = sgn * RATED
        ri = m.hb_bit_accurate(xi, "interp_2x")
        self.assertEqual(int(ri.sat_flag.sum()), 0)
        self.assertLessEqual(float(np.max(np.abs(ri.y))), 1.0 - Q + 1e-12)

    def test_overdrive_flag_alive(self):
        # Full-scale 997 Hz SQUARE into decim: fundamental ~ 4/pi * FS > FS, so the
        # passband output MUST saturate and clamp symmetrically. (A Nyquist-rate square
        # would be stopped by the half-band and is NOT an overdrive test.)
        t = np.arange(N) / FS_IN["decim_2x"]
        x = (1.0 - Q) * np.sign(np.sin(2 * np.pi * 997.0 * t))
        rb = m.hb_bit_accurate(x, "decim_2x")
        self.assertGreater(int(rb.sat_flag.sum()), 0, "sat_flag is dead")
        self.assertLessEqual(int(np.max(np.abs(rb.y_q))), m.DATA_MAX)
        self.assertEqual(int(np.max(rb.y_q)), m.DATA_MAX)
        self.assertEqual(int(np.min(rb.y_q)), -m.DATA_MAX)

class TestMutation(unittest.TestCase):
    def test_truncate_fails_bias_gate(self):
        for mode in MODES:
            x, _ = stim("noise", mode, N, RATED, seed=7)
            rq = m.hb_float64(m.quantize_signal(x) / 2.0 ** m.DATA_FRAC, mode, "quant")
            sl = steady(mode)
            clean = mean_lsb(m.hb_bit_accurate(x, mode).y[sl] - rq.y[sl])
            mut = mean_lsb(m.hb_bit_accurate(x, mode, truncate=True).y[sl] - rq.y[sl])
            with self.subTest(mode=mode):
                self.assertLessEqual(abs(clean), BIAS_MAX)
                self.assertGreater(abs(mut), BIAS_MAX, "truncate must FAIL the bias gate")
                self.assertLess(mut, -0.2, "truncate signature is a negative DC bias")

    def test_narrow_coeff_fails_total_residual(self):
        for mode in MODES:
            x, _ = stim("offgrid", mode, N, RATED)
            rf = m.hb_float64(x, mode, "exact")
            sl = steady(mode)
            clean = m.dbfs_rms(m.hb_bit_accurate(x, mode).y[sl] - rf.y[sl])
            mut = m.dbfs_rms(m.hb_bit_accurate(x, mode, narrow_coeff=True).y[sl] - rf.y[sl])
            with self.subTest(mode=mode):
                self.assertLessEqual(clean, TOTAL_MAX)
                self.assertGreater(mut, TOTAL_MAX, "narrow_coeff must FAIL the total-residual gate")

class TestRemedyOrder(unittest.TestCase):
    """Verified 'change topology' remedy (AGENTS.md Sec.2.2): longer half-band meets the
    magnitude gates. NOT frozen: group delay 37 > 11-sample budget => ECO required."""
    def test_kaiser75_passes_magnitude_gates(self):
        rc = C["remedy_candidate"]
        Nr = int(rc["num_taps"]); beta = float(rc["kaiser_beta"])
        hr = m.kaiser_halfband(Nr, beta)
        S = 2.0 ** m.COEFF_FRAC
        hq = np.floor(hr * S + 0.5) / S
        cr = (Nr - 1) // 2
        f = np.linspace(0.0, FS_CORE / 2, 40001)
        w = 2 * np.pi * f / FS_CORE
        E = np.exp(-1j * w[:, None] * np.arange(Nr)[None, :])
        Hf = np.abs(E @ hr); Hq = np.abs(E @ hq)
        pb = (f >= PB_LO) & (f <= PB_HI); sb = (f >= SB_LO) & (f <= SB_HI)
        ripple = float(np.max(np.abs(20 * np.log10(Hq[pb]))))
        stop = float(-np.max(20 * np.log10(Hq[sb])))
        mask = float(np.max(np.abs(20 * np.log10(Hq[pb]) - 20 * np.log10(Hf[pb]))))
        gd = float(-np.polyfit(w[pb], np.unwrap(np.angle(E[pb] @ hq)), 1)[0])
        fsig = 19000.0
        Hs = abs(np.dot(hq, np.exp(-1j * 2 * np.pi * fsig / FS_CORE * np.arange(Nr))))
        Hi = abs(np.dot(hq, np.exp(-1j * 2 * np.pi * (48000 - fsig) / FS_CORE * np.arange(Nr))))
        image = 20 * math.log10(Hs / Hi)
        self.assertLessEqual(ripple, RIPPLE_MAX)
        self.assertGreaterEqual(stop, STOP_MIN)
        self.assertGreaterEqual(image, STOP_MIN)
        self.assertLessEqual(mask, MASK_MAX)
        self.assertLessEqual(abs(gd - cr), GD_ERR + 1e-6)
        record("remedy", ripple=ripple, stop=stop, image=image, gd_err=abs(gd - cr))
        print("\n[remedy] Kaiser N=%d beta=%.2f: ripple %.5f dB, stop %.2f dB, image %.2f dB, "
              "gd=%d samples @96k (%.1f us) vs budget 11 samples (114.6 us) => ECO required"
              % (Nr, beta, ripple, stop, image, cr, cr / FS_CORE * 1e6))

def tearDownModule():
    print("\n\n## GATE-A1-halfband-fir - Tier-2 measured summary (paste into reports/GATE-A1-halfband-fir.md)")
    print("\nGate thresholds (from halfband_fir.yaml): ripple<=%g dB, stop>=%g dB, gd err<=%g (+eps %g), "
          "arith<=%g, total<=%g dBFS, mask<=%g dB, spur<%g dBFS, THD+N<=%g dBc, SNR>=%g dB, "
          "bias<=%g LSB, sat<=%d, DC toggles<=%d, odd-phase bit-exact"
          % (RIPPLE_MAX, STOP_MIN, GD_ERR, GD_EPS, ARITH_MAX, TOTAL_MAX, MASK_MAX, SPUR_MAX,
             THDN_MAX, SNR_MIN, BIAS_MAX, SAT_MAX, DC_TOGGLES_MAX))
    print("\n| mode | arith dBFS | total dBFS | mask dB | spur dBFS | THD+N dBc | SNR dB | bias LSB | ripple dB | stop dB | image dB | gd err | sat | struct | odd |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for mode, d in sorted(WORST.items()):
        def f(k, fmt="%.2f"):
            v = d.get(k)
            return (fmt % v) if isinstance(v, (int, float)) else "-"
        print("| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d | %s | %s |" % (
            mode, f("arith"), f("total"), f("mask", "%.6f"), f("spur"), f("thdn"), f("snr"),
            f("bias", "%.4f"), f("ripple", "%.5f"), f("stop"), f("image"), f("gd_err", "%.2e"),
            d.get("sat", 0), "yes" if d.get("struct") else "-", "yes" if d.get("odd_exact") else "-"))
    if FINDINGS:
        print("\n### Phase-0 findings (ORDER-limited magnitude gates, N=23)")
        for name, meas, gate, tag in FINDINGS:
            print("- %s: measured %.3f vs gate %.3f @ %s" % (name, meas, gate, tag))
        print("Remedy (verified by TestRemedyOrder): Kaiser N=75 beta=9.51 meets magnitude gates,")
        print("but gd=37 samples @96k exceeds the ~11-sample latency budget => ECO decision required.")
        print("Gates are NOT weakened (AGENTS.md Sec.2.2).")
    print("\nNOTE: values above are produced by THIS local run; they are not pre-baked and not repo CI.")

if __name__ == "__main__":
    unittest.main(verbosity=2)
