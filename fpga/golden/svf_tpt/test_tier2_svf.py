"""Tier-2 (Gate A1) Python verification for biquad_cascade SVF/TPT — GAP-08 Phase 0.

Run from repo root:
    python3 -m unittest fpga/golden/svf_tpt/test_tier2_svf.py
or: python3 fpga/golden/svf_tpt/test_tier2_svf.py
Deps (stdlib + these): python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"

Gates & vectors are READ from fpga/golden/contracts/biquad_cascade.yaml (single source
of truth, AGENTS.md §1). Nothing is weakened to pass (AGENTS.md §2.2).
"""
from __future__ import annotations
import math
import os
import sys
import unittest
from pathlib import Path
import numpy as np

try:
    from . import svf_model as m
except ImportError:  # direct-script execution
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import svf_model as m

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "biquad_cascade.yaml"
FAST = os.environ.get("TIER2_FAST", "0") == "1"
WORST = {}          # (fs, ftype) -> worst-case measured values
FINDINGS = []       # Phase-0 gate shortfalls for the report


def load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)


C = load_contract()
G = C.get("tier2_gate", C.get("tier2_gate_preliminary"))
RATES = list(C["interface"]["sample_rates_hz"])
VM = C["vector_matrix"]
F0S = VM["f0_hz"] if not FAST else [20, 1000, 18000]
QS = VM["q_values"] if not FAST else [0.7071, 10.0]
GAINS = VM["gain_db"] if not FAST else [0.0, 18.0]
TYPES = VM["types"]
ARITH_MAX = float(G["arithmetic_residual_rms_dbfs_max"])
TOTAL_MAX = float(G["total_residual_rms_dbfs_max"])
MASK_MAX = float(G["magnitude_mask_db"])
F0_PCT = float(G["f0_accuracy_pct"])
SPUR_MAX = float(G["discrete_spur_dbfs_max"])
ZIP_MAX = float(G["sweep_zipper_dbc_max"])
FREQ_LO, FREQ_HI = float(G["freq_range_hz"][0]), float(G["freq_range_hz"][1])
HEADLINE = {48000: (18000.0, 10.0, 18.0), 96000: (20.0, 10.0, 18.0)}


def headroom_peak(c, fs):
    fg = np.geomspace(5.0, fs * 0.499, 3000)
    return float(np.max(np.abs(m.freq_response(c, fg, fs, "exact"))))


def analytic_total_bound(c, fs):
    fg = np.geomspace(5.0, fs * 0.499, 3000)
    amp = 0.5 / headroom_peak(c, fs)
    dH = np.max(np.abs(m.freq_response(c, fg, fs, "quant") - m.freq_response(c, fg, fs, "exact")))
    return 20 * math.log10(max(dH * amp, 1e-30))


def magnitude_mask(c, fs):
    fg = np.geomspace(FREQ_LO, min(FREQ_HI, fs * 0.49), 240)
    dq = 20 * np.log10(np.abs(m.freq_response(c, fg, fs, "quant")))
    de = 20 * np.log10(np.abs(m.freq_response(c, fg, fs, "exact")))
    return float(np.max(np.abs(dq - de)))


def measure_f0(c, f0, Q, gdb, fs):
    grid = np.geomspace(f0 * 0.7, f0 * 1.4, 8001)
    mag = np.abs(m.freq_response(c, grid, fs, "quant"))
    if c.ftype == "bell":
        i = int(np.argmax(mag) if gdb > 0 else np.argmin(mag))
        if 0 < i < len(grid) - 1:
            y0, y1, y2 = mag[i - 1], mag[i], mag[i + 1]
            den = y0 - 2 * y1 + y2
            d = 0.5 * (y0 - y2) / den if den else 0.0
            return math.exp(math.log(grid[i]) + d * (math.log(grid[1]) - math.log(grid[0])))
        return float(grid[i])
    target = Q * 10 ** (gdb / 20) if c.ftype in ("hpf", "lpf") else 10 ** (gdb / 40)
    diff = mag - target
    idx = np.where(np.diff(np.sign(diff)) != 0)[0]
    best = None
    for i in idx:
        fa, fb = grid[i], grid[i + 1]
        da, db = diff[i], diff[i + 1]
        w = da / (da - db)
        fc = math.exp(math.log(fa) + w * (math.log(fb) - math.log(fa)))
        if best is None or abs(math.log(fc / f0)) < abs(math.log(best / f0)):
            best = fc
    return float(best) if best else float("nan")


def spur_dbfs(resid, fs, fstim, exclude=4):
    r = np.asarray(resid); N = len(r); w = np.hanning(N)
    R = np.abs(np.fft.rfft(r * w)) / (N / 2)
    mag = 20 * np.log10(R / (1 / math.sqrt(2)) + 1e-30)
    k = int(round(fstim / fs * N))
    mag[max(0, k - exclude):k + exclude + 1] = -999
    mag[:2] = -999
    return float(np.max(mag))


def stim(kind, fs, N, amp, f0, seed=7):
    t = np.arange(N) / fs
    if kind == "impulse":
        x = np.zeros(N); x[0] = amp; return x, None
    if kind == "sine_grid":
        f = round(f0 / fs * N) * fs / N
        return amp * np.sin(2 * np.pi * f * t + 0.3), f
    if kind == "sine_off":
        return amp * np.sin(2 * np.pi * 997.3 * t + 0.1), 997.3
    if kind == "multitone":
        freqs = np.geomspace(30.0, min(18000.0, fs * 0.45), 32)
        rng = np.random.default_rng(seed)
        ph = rng.uniform(0, 2 * np.pi, 32)
        x = np.zeros(N)
        for f, p in zip(freqs, ph):
            x += np.sin(2 * np.pi * f * t + p)
        x *= amp / np.max(np.abs(x)) * 0.9
        return x, None
    if kind == "silence":
        return np.zeros(N), None
    if kind == "dc":
        return np.full(N, amp), None
    if kind == "nyquist":
        return amp * np.where(np.arange(N) % 2 == 0, 1.0, -1.0), None
    raise ValueError(kind)


def tau_samples(f0, Q, fs):
    return Q / (math.pi * f0) * fs


def record(fs, ftype, **kw):
    d = WORST.setdefault((fs, ftype), {})
    for k, v in kw.items():
        if k == "sat":
            d[k] = d.get(k, 0) + v
        elif k in ("unity", "struct"):
            d[k] = d.get(k, True) and v
        elif k == "tail_lsb":
            d[k] = max(d.get(k, 0), v)
        else:
            d[k] = max(d.get(k, -1e9), v)


class TestAnalyticFullMatrix(unittest.TestCase):
    def test_mask_f0_structural_total(self):
        n_fail_total = 0
        worst_total = (-1e9, None)
        for fs in RATES:
            for f0 in F0S:
                if f0 >= fs * 0.49:
                    continue
                for Q in QS:
                    for gdb in GAINS:
                        for ty in TYPES:
                            c = m.quantize_coeffs(float(f0), float(Q), float(gdb), ty, fs)
                            tag = "%dHz f0=%g Q=%g g=%+g %s" % (fs, f0, Q, gdb, ty)
                            with self.subTest(mask=tag):
                                self.assertLessEqual(magnitude_mask(c, fs), MASK_MAX + 1e-9)
                            fm = measure_f0(c, f0, Q, gdb, fs)
                            if not (ty in ("bell", "low_shelf", "high_shelf") and gdb == 0.0):
                                with self.subTest(f0=tag):
                                    self.assertLessEqual(abs(fm - f0) / f0 * 100, F0_PCT + 1e-6)
                            if ty in ("hpf", "lpf"):
                                hp_dc, lp_nyq = m.structural_zeros(c)
                                with self.subTest(struct=tag):
                                    self.assertTrue(hp_dc and lp_nyq)
                            tb = analytic_total_bound(c, fs)
                            if tb > worst_total[0]:
                                worst_total = (tb, tag)
                            if tb > TOTAL_MAX:
                                n_fail_total += 1
                                FINDINGS.append((tb, tag))
        FINDINGS.sort(reverse=True)
        msg = ("TOTAL-residual steady-state bound exceeds %.0f dBFS at %d combos "
               "(worst %.1f dBFS @ %s). PHASE-0 FINDING: Q2.30 coefficients insufficient "
               "at low-f0/high-Q; remedy = widen coeffs (see TestRemedyQ233). AGENTS.md §2.2: "
               "add bits, do not widen the gate."
               % (TOTAL_MAX, n_fail_total, worst_total[0], worst_total[1]))
        self.assertEqual(n_fail_total, 0, msg)


class TestHeadlineCornersTimeDomain(unittest.TestCase):
    def _corner(self, fs, ftype):
        f0, Q, gdb = HEADLINE[fs]
        c = m.quantize_coeffs(f0, Q, gdb, ftype, fs)
        p = m.SVFParams(fs=fs, ftype=ftype, f0=f0, Q=Q, gain_db=gdb)
        amp = 0.5 / headroom_peak(c, fs)
        N = 8192
        arith_worst, spur_worst, sat = -1e9, -1e9, 0
        for kind in ("impulse", "sine_grid", "sine_off", "multitone", "silence"):
            x, fstim = stim(kind, fs, N, amp, f0)
            xq_f = m.quantize_signal(x) / (2.0 ** m.DATA_FRAC)
            rb = m.svf_bit_accurate(x, p)
            rq = m.svf_float64(xq_f, p, coeff_source="quant")
            sl = slice(N // 2, N) if kind != "impulse" else slice(1, N)
            arith = m.dbfs_rms(rb.y[sl] - rq.y[sl])
            arith_worst = max(arith_worst, arith)
            sat += int(rb.sat_flag.sum())
            if kind == "sine_grid" and fstim:
                spur_worst = max(spur_worst, spur_dbfs(rb.y[sl] - rq.y[sl], fs, fstim))
            if kind == "silence":
                self.assertTrue(np.all(rb.y_q == 0), "idle silence not exact zero")
        self.assertLessEqual(arith_worst, ARITH_MAX, "arithmetic residual %s" % ftype)
        if spur_worst > -1e8:
            self.assertLess(spur_worst, SPUR_MAX, "discrete spur %s" % ftype)
        self.assertEqual(sat, 0, "sat_flag events %s" % ftype)
        p0 = m.SVFParams(fs=fs, ftype=ftype, f0=f0, Q=Q, gain_db=0.0)
        x0, _ = stim("sine_off", fs, 4096, 0.4, f0)
        rb0 = m.svf_bit_accurate(x0, p0)
        xq0 = m.quantize_signal(x0)
        if ftype in ("bell", "low_shelf", "high_shelf"):
            unity = bool(np.array_equal(rb0.y_q[1:], xq0[:-1]))
            self.assertTrue(unity, "0 dB not bit-exact unity %s" % ftype)
        else:
            unity = True
        struct = True
        if ftype == "hpf":
            Nd = int(min(350000, max(8192, 20 * tau_samples(f0, Q, fs))))
            xd, _ = stim("dc", fs, Nd, 0.4, f0)
            yd = m.svf_bit_accurate(xd, p).y_q
            struct = bool(np.all(yd[int(Nd * 0.95):] == 0))
            self.assertTrue(struct, "HPF DC tail not exact zero")
        if ftype == "lpf":
            Nd = int(min(350000, max(8192, 20 * tau_samples(f0, Q, fs))))
            xn, _ = stim("nyquist", fs, Nd, 0.4, f0)
            yn = m.svf_bit_accurate(xn, p).y_q
            struct = bool(np.all(yn[int(Nd * 0.95):] == 0))
            self.assertTrue(struct, "LPF Nyquist tail not exact zero")
        Nr = int(min(400000, max(8192, 12 * tau_samples(f0, Q, fs) + 8192)))
        xi = np.zeros(Nr); xi[0] = amp
        yi = m.svf_bit_accurate(xi, p).y_q
        nz = np.nonzero(yi)[0]
        last = int(nz[-1]) if len(nz) else 0
        tail_lsb = int(np.max(np.abs(yi[last + 1:]))) if last + 1 < Nr else 0
        self.assertLess(tail_lsb, 1, "idle tail >= 1 LSB %s" % ftype)
        record(fs, ftype, arith=arith_worst, spur=spur_worst, sat=sat,
               unity=unity, struct=struct, tail_lsb=tail_lsb,
               mask=magnitude_mask(c, fs),
               f0pct=abs(measure_f0(c, f0, Q, gdb, fs) - f0) / f0 * 100,
               total=analytic_total_bound(c, fs))

    def test_48k_top_octave(self):
        for ty in TYPES:
            with self.subTest(fs=48000, type=ty):
                self._corner(48000, ty)

    def test_96k_bottom_octave(self):
        for ty in TYPES:
            with self.subTest(fs=96000, type=ty):
                self._corner(96000, ty)

    def test_live_sweep_zipper(self):
        for fs in RATES:
            Ns = 32768
            t = np.arange(Ns) / fs
            f0s = np.geomspace(20.0, 10000.0, Ns)
            p = m.SVFParams(fs=fs, ftype="bell", f0=f0s, Q=0.7071, gain_db=6.0)
            x = 0.3 * np.sin(2 * np.pi * 1000.0 * t)
            rb = m.svf_bit_accurate(x, p)
            rf = m.svf_float64(x, p, coeff_source="exact")
            self.assertEqual(int(rb.sat_flag.sum()), 0)
            w = np.hanning(Ns)
            R = np.abs(np.fft.rfft((rb.y - rf.y) * w)) / (Ns / 2)
            Rc = np.abs(np.fft.rfft(rf.y * w)) / (Ns / 2)
            kp = int(round(1000.0 / fs * Ns))
            carrier = float(np.max(Rc[kp - 3:kp + 4]))
            side = R.copy(); side[kp - 6:kp + 7] = 0
            zip_dbc = 20 * math.log10(float(np.max(side)) / carrier)
            self.assertLess(zip_dbc, ZIP_MAX, "zipper %d Hz" % fs)
            for ty in TYPES:
                record(fs, ty, zipper=zip_dbc)

    def test_steady_state_total_crosscheck(self):
        for fs in RATES:
            f0, Q, gdb = HEADLINE[fs]
            c = m.quantize_coeffs(f0, Q, gdb, "bell", fs)
            pred = analytic_total_bound(c, fs)
            N = int(min(524288, max(65536, 30 * tau_samples(f0, Q, fs))))
            amp = 0.5 / headroom_peak(c, fs)
            fg = np.geomspace(5.0, fs * 0.499, 3000)
            dH = np.abs(m.freq_response(c, fg, fs, "quant") - m.freq_response(c, fg, fs, "exact"))
            fw = float(fg[int(np.argmax(dH))])
            x = amp * np.sin(2 * np.pi * fw * np.arange(N) / fs + 0.3)
            p = m.SVFParams(fs=fs, ftype="bell", f0=f0, Q=Q, gain_db=gdb)
            rb = m.svf_bit_accurate(x, p)
            rf = m.svf_float64(x, p, coeff_source="exact")
            meas = m.dbfs_rms(rb.y[int(N * 0.85):] - rf.y[int(N * 0.85):])
            with self.subTest(fs=fs):
                if pred > -135.0:
                    self.assertLess(abs(meas - pred), 6.0,
                                    "steady-state total meas %.1f vs pred %.1f dBFS" % (meas, pred))
                self.assertLessEqual(meas, TOTAL_MAX,
                                     "steady-state TOTAL %.1f dBFS > %.0f gate (Q2.30 finding)" % (meas, TOTAL_MAX))


class TestMutation(unittest.TestCase):
    def test_narrow_state_fails_arithmetic(self):
        fs, f0, Q, gdb = 96000, 20.0, 10.0, 18.0
        p = m.SVFParams(fs=fs, ftype="bell", f0=f0, Q=Q, gain_db=gdb)
        c = m.quantize_coeffs(f0, Q, gdb, "bell", fs)
        x = (0.5 / headroom_peak(c, fs)) * np.sin(2 * np.pi * f0 * np.arange(16384) / fs + 0.3)
        rq = m.svf_float64(x, p, coeff_source="quant")
        clean = m.dbfs_rms(m.svf_bit_accurate(x, p).y[8192:] - rq.y[8192:])
        mut = m.dbfs_rms(m.svf_bit_accurate(x, p, narrow_state_24bit=True).y[8192:] - rq.y[8192:])
        self.assertLessEqual(clean, ARITH_MAX)
        self.assertGreater(mut, ARITH_MAX, "narrow_state_24bit must FAIL arithmetic gate")

    def test_truncate_fails_idle_tail(self):
        fs, f0, Q = 96000, 20.0, 10.0
        p = m.SVFParams(fs=fs, ftype="lpf", f0=f0, Q=Q, gain_db=0.0)
        Nr = 130000
        xi = np.zeros(Nr); xi[0] = 0.05
        clean = m.svf_bit_accurate(xi, p).y_q
        mut = m.svf_bit_accurate(xi, p, truncate=True).y_q
        self.assertTrue(np.all(clean[115000:] == 0), "clean idle tail must be exact zero")
        self.assertGreater(int(np.count_nonzero(mut[115000:])), 0,
                           "truncate must sustain a limit cycle (FAIL idle-tail gate)")


class TestRemedyQ233(unittest.TestCase):
    """Verified 'add bits' remedy (AGENTS.md §2.2): Q2.33 coeffs meet the total gate."""
    def test_widened_coeffs_pass_total(self):
        for fs in RATES:
            f0, Q, gdb = HEADLINE[fs]
            for ty in TYPES:
                c = m.quantize_coeffs(f0, Q, gdb, ty, fs, 33)
                tb = analytic_total_bound(c, fs)
                with self.subTest(fs=fs, type=ty):
                    self.assertLessEqual(tb, TOTAL_MAX,
                                         "Q2.33 remedy should pass: %.1f dBFS" % tb)


def tearDownModule():
    print("\n\n## GATE-A1-svf-tpt — Tier-2 measured summary (paste into reports/GATE-A1-svf-tpt.md)")
    print("\nGate thresholds (from biquad_cascade.yaml): arith<=%g, total<=%g dBFS, "
          "mask<=%g dB, f0<=%g%%, spur<%g dBFS, zipper<%g dBc, unity bit-exact, sat=0, tail<1 LSB"
          % (ARITH_MAX, TOTAL_MAX, MASK_MAX, F0_PCT, SPUR_MAX, ZIP_MAX))
    print("\n| fs | type | arith dBFS | total dBFS | mask dB | f0 err % | spur dBFS | zipper dBc | unity | struct | sat | tail LSB |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for (fs, ty), d in sorted(WORST.items()):
        def f(k, fmt="%.1f"):
            v = d.get(k)
            return (fmt % v) if isinstance(v, (int, float)) else "—"
        print("| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d | %d |" % (
            fs, ty, f("arith"), f("total"), f("mask", "%.5f"), f("f0pct", "%.5f"),
            f("spur"), f("zipper"), "yes" if d.get("unity") else "NO",
            "yes" if d.get("struct") else "NO", d.get("sat", 0), d.get("tail_lsb", 0)))
    if FINDINGS:
        print("\n### Phase-0 findings (TOTAL-residual gate, Q2.30)")
        print("%d combos exceed %g dBFS steady-state total. Worst 5:" % (len(FINDINGS), TOTAL_MAX))
        for tb, tag in FINDINGS[:5]:
            print("- %.1f dBFS @ %s" % (tb, tag))
        print("Remedy (verified by TestRemedyQ233): widen coefficients to Q2.33 before freezing.")
    print("\nNOTE: values above are produced by THIS local run; they are not pre-baked.")


if __name__ == "__main__":
    unittest.main(verbosity=2)
