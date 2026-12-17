"""Half-band FIR golden models for the WMAS 48 <-> 96 kHz bridge (Phase 0 Tier-2).

Tier-2 intent oracle (float64) + bit-accurate fixed-point model. NO RTL here.
Numeric spec per fpga/golden/contracts/halfband_fir.yaml (single source of truth):
  data Q1.23 (24-bit signed), coeffs Q1.23 (24-bit signed, width derived bottom-up),
  accumulator Q1.46 (48-bit signed == DSP48E1 P width), ONE rounding site at the output
  (round-to-nearest, ties toward +inf), symmetric saturation with sat_flag.

23-tap linear-phase Type-I half-band (23 = 4*5+3), center index 11:
  h[11] = 0.5 exactly, h[11 +/- 2k] = 0 exactly, h[11-k] = h[11+k] exactly.
Even-offset structural zeros + symmetric pre-add folding => 6 MACs + 1 center shift
per computed output (12 off-center taps halved to 6 multiplies).

Modes (both use the SAME frozen prototype, two polyphase wirings):
  interp_2x (48 -> 96 kHz): zero-stuff x2, filter, gain 2 (exact shift folded into the
    output rounding). EVEN outputs y[2m] use the 6 pre-add pairs; ODD outputs
    y[2m+1] == x_q[m-5] BIT-EXACT (center 0.5 * 2 = wire + delay, no MAC, no rounding).
  decim_2x (96 -> 48 kHz): y[m] = sum_k h[k]*x[2m+11-k] (center-aligned odd 96 kHz
    phase): center sees x[2m] (shift), the 6 pairs see odd samples x[2m +/- j].
Group delay is EXACTLY 11 samples @ 96 kHz in both modes (docs/11 ~11-sample budget).

Mutants (docs/11 Sec.3 governance): truncate (floor at the output site) and
narrow_coeff (Q1.15 coefficients). The Tier-2 suite must catch both.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional
import numpy as np

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "halfband_fir.yaml"

def _load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)

_C = _load_contract()
DATA_FRAC = 23
ACC_FRAC = 46                                  # Q1.46, 48-bit signed
COEFF_FRAC = int(_C["numerics"]["coeff_frac_bits"])   # 23 (Q1.23), derived in contract
DATA_MAX = (1 << DATA_FRAC) - 1                # symmetric +/- (FS - 1 LSB)
ACC_MAX = (1 << (ACC_FRAC + 1)) - 1            # 48-bit signed limit
OUT_LIM = DATA_MAX / 2.0 ** DATA_FRAC
ACC_LIM = ACC_MAX / 2.0 ** ACC_FRAC
NTAPS = int(_C["numerics"]["num_taps"])        # 47
CENTER = int(_C["numerics"]["center_index"])   # 23
NUM_PAIRS = (NTAPS + 1) // 4                   # 12 symmetric odd-offset pairs
ODD_DELAY = (CENTER - 1) // 2                  # 11 @ 48 kHz -> y[2m+1] == x[m-11]
LATENCY_96K = int(_C["interface"]["latency_samples_at_96k"])  # 23
FS_CORE = float(_C["sample_rate_policy"]["filter_core_rate_hz"])  # 96000
MODES = tuple(_C["interface"]["modes"])
PAIR_OFFSETS = tuple(range(1, CENTER + 1, 2))  # odd offsets from center (nonzero taps)
NARROW_COEFF_FRAC = 15                         # mutant: Q1.15 (16-bit)

def round_nearest(prod: int, shift: int) -> int:
    """Round-to-nearest, ties toward +infinity: floor(prod/2^shift + 1/2). Exact int."""
    return (prod + (1 << (shift - 1))) >> shift

def _clip(v: float, lim: float):
    if v > lim:
        return lim, True
    if v < -lim:
        return -lim, True
    return v, False

@dataclass(frozen=True)
class HBCoeffs:
    words: tuple          # 6 pair words (Q1.frac), offsets 1,3,5,7,9,11
    center_word: int      # 0.5 * 2^frac
    hq: np.ndarray        # dequantized 23-tap float64 array (exact symmetry)
    ex: np.ndarray        # exact float64 prototype (exact symmetry)
    frac: int

def prototype_float() -> np.ndarray:
    """Frozen 23-tap float64 prototype from the contract; symmetry EXACT by construction."""
    pairs = [float(v) for v in _C["coefficients"]["prototype_pairs_float64"]]
    h = np.zeros(NTAPS)
    h[CENTER] = float(_C["coefficients"]["center_float64"])
    for k, v in zip(PAIR_OFFSETS, pairs):
        h[CENTER + k] = v
        h[CENTER - k] = v
    return h

def quantize_coeffs(frac: int = COEFF_FRAC) -> HBCoeffs:
    """Round-to-nearest ties+inf on the 6 unique pairs; symmetry/zeros/center stay EXACT."""
    ex = prototype_float()
    S = 2.0 ** frac
    words = tuple(int(math.floor(ex[CENTER + k] * S + 0.5)) for k in PAIR_OFFSETS)
    cw = int(math.floor(ex[CENTER] * S + 0.5))
    hq = np.zeros(NTAPS)
    hq[CENTER] = cw / S
    for k, w in zip(PAIR_OFFSETS, words):
        hq[CENTER + k] = w / S
        hq[CENTER - k] = w / S
    return HBCoeffs(words, cw, hq, ex, frac)

def quantize_signal(x) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    q = np.floor(x * 2.0 ** DATA_FRAC + 0.5).astype(np.int64)
    return np.clip(q, -DATA_MAX, DATA_MAX)

@dataclass
class HBResult:
    y: np.ndarray                 # float64 normalized to full scale (y_q / 2^23)
    sat_flag: np.ndarray          # per-output saturation flags
    y_q: Optional[np.ndarray]     # exact Q1.23 integers (bit-accurate only)
    mode: str
    latency_96k: int = LATENCY_96K

def hb_bit_accurate(sig, mode: str, truncate: bool = False, narrow_coeff: bool = False,
                    coeff_frac_bits: Optional[int] = None) -> HBResult:
    """Bit-accurate Q1.23 / Q1.23 / Q1.46 polyphase datapath, both modes.

    Mutants: truncate (floor instead of round-to-nearest at the single output site),
    narrow_coeff (coefficients Q1.15 instead of Q1.23). Accumulator is exact 48-bit;
    its bound |acc| < 2^47 is proved in the contract, so no intermediate saturation.
    """
    if mode not in MODES:
        raise ValueError("unknown mode: %r" % mode)
    frac = NARROW_COEFF_FRAC if narrow_coeff else (COEFF_FRAC if coeff_frac_bits is None else coeff_frac_bits)
    c = quantize_coeffs(frac)
    xq = quantize_signal(sig)
    n = len(xq)
    # product = C(Q.frac) * Xsum(Q.23) -> Q.(frac+23); normalize into the Q.46 accumulator.
    up = ACC_FRAC - frac - DATA_FRAC               # >= 0 for frac <= 23
    cw46 = c.center_word << up                     # center 0.5 expressed in Q.46 units

    def out(acc: int, gain2: bool):
        if acc > ACC_MAX or acc < -ACC_MAX:
            raise AssertionError("accumulator overflow: contract bound proof violated")
        s = (ACC_FRAC - DATA_FRAC) - (1 if gain2 else 0)   # 23 (decim) or 22 (interp x2)
        y = (acc >> s) if truncate else round_nearest(acc, s)
        f = False
        if y > DATA_MAX:
            y = DATA_MAX; f = True
        elif y < -DATA_MAX:
            y = -DATA_MAX; f = True
        return y, f

    if mode == "interp_2x":
        # y[2m]   = 2 * sum_{i=0..NUM_PAIRS-1} h[2i] * (x[m-i] + x[m-CENTER+i])
        # y[2m+1] = x[m-ODD_DELAY] exactly (center 0.5 * gain 2)
        yq = np.zeros(2 * n, dtype=np.int64)
        flags = np.zeros(2 * n, dtype=bool)
        pair_words = [c.words[PAIR_OFFSETS.index(CENTER - 2 * i)] for i in range(NUM_PAIRS)]
        for m in range(n):
            acc = 0
            for i in range(NUM_PAIRS):
                a = int(xq[m - i]) if m - i >= 0 else 0
                b = int(xq[m - CENTER + i]) if m - CENTER + i >= 0 else 0
                acc += (pair_words[i] * (a + b)) << up
            y, f = out(acc, gain2=True)
            yq[2 * m] = y; flags[2 * m] = f
            yq[2 * m + 1] = int(xq[m - ODD_DELAY]) if m - ODD_DELAY >= 0 else 0
        return HBResult(yq / 2.0 ** DATA_FRAC, flags, yq, mode)

    # decim_2x: y[m] = 0.5*x[2m] + sum_{j odd} h[11+j]*(x[2m-j] + x[2m+j])
    nout = (n + 1) // 2
    yq = np.zeros(nout, dtype=np.int64)
    flags = np.zeros(nout, dtype=bool)
    for m in range(nout):
        acc = (int(xq[2 * m]) * cw46) if 2 * m < n else 0   # center: 0.5 * x (exact shift)
        for k, w in zip(PAIR_OFFSETS, c.words):
            a = int(xq[2 * m - k]) if 2 * m - k >= 0 else 0
            b = int(xq[2 * m + k]) if 2 * m + k < n else 0
            acc += (w * (a + b)) << up
        y, f = out(acc, gain2=False)
        yq[m] = y; flags[m] = f
    return HBResult(yq / 2.0 ** DATA_FRAC, flags, yq, mode)

def hb_float64(sig, mode: str, coeff_source: str = "exact",
               coeff_frac_bits: Optional[int] = None) -> HBResult:
    """float64 intent model, identical structure/latency/phase to the bit-accurate model.

    coeff_source='exact' -> total-residual reference (frozen float prototype);
    'quant' -> dequantized coefficients (arithmetic-only residual reference).
    Input is used AS GIVEN (feed the Q1.23-quantized signal for arithmetic isolation).
    """
    if mode not in MODES:
        raise ValueError("unknown mode: %r" % mode)
    c = quantize_coeffs(COEFF_FRAC if coeff_frac_bits is None else coeff_frac_bits)
    h = c.ex if coeff_source == "exact" else c.hq
    x = np.asarray(sig, dtype=float)
    n = len(x)

    if mode == "interp_2x":
        y = np.zeros(2 * n); flags = np.zeros(2 * n, dtype=bool)
        for m in range(n):
            acc = 0.0
            for i in range(NUM_PAIRS):
                a = x[m - i] if m - i >= 0 else 0.0
                b = x[m - CENTER + i] if m - CENTER + i >= 0 else 0.0
                acc += h[2 * i] * (a + b)
            acc = _clip(acc, ACC_LIM)[0]
            y[2 * m], flags[2 * m] = _clip(2.0 * acc, OUT_LIM)
            y[2 * m + 1] = x[m - ODD_DELAY] if m - ODD_DELAY >= 0 else 0.0
        return HBResult(y, flags, None, mode)

    nout = (n + 1) // 2
    y = np.zeros(nout); flags = np.zeros(nout, dtype=bool)
    for m in range(nout):
        acc = 0.5 * (x[2 * m] if 2 * m < n else 0.0)
        for k in PAIR_OFFSETS:
            a = x[2 * m - k] if 2 * m - k >= 0 else 0.0
            b = x[2 * m + k] if 2 * m + k < n else 0.0
            acc += h[CENTER + k] * (a + b)
        acc = _clip(acc, ACC_LIM)[0]
        y[m], flags[m] = _clip(acc, OUT_LIM)
    return HBResult(y, flags, None, mode)

def freq_response(coeffs: HBCoeffs, f, fs: float = FS_CORE, source: str = "exact"):
    """Analytic H(e^jw) of the 23-tap prototype at the 96 kHz core rate."""
    h = coeffs.ex if source == "exact" else coeffs.hq
    w = 2 * np.pi * np.asarray(f, dtype=float) / fs
    return np.exp(-1j * w[:, None] * np.arange(NTAPS)[None, :]) @ h

def group_delay_samples(coeffs: HBCoeffs, f, fs: float = FS_CORE, source: str = "quant"):
    """Group delay from the unwrapped phase slope (passband, where A(w) > 0)."""
    H = freq_response(coeffs, f, fs, source)
    ph = np.unwrap(np.angle(H))
    w = 2 * np.pi * np.asarray(f, dtype=float) / fs
    return float(-np.polyfit(w, ph, 1)[0])

def structural_checks(coeffs: HBCoeffs) -> dict:
    """Exact integer proofs on the ACTUAL quantized words (no tolerance)."""
    w = np.zeros(NTAPS, dtype=np.int64)
    w[CENTER] = coeffs.center_word
    for k, v in zip(PAIR_OFFSETS, coeffs.words):
        w[CENTER + k] = v; w[CENTER - k] = v
    sym = all(int(w[CENTER - k]) == int(w[CENTER + k]) for k in range(1, CENTER + 1))
    zeros = all(int(w[CENTER + k]) == 0 for k in range(2, CENTER + 1, 2))
    center = int(w[CENTER]) == (1 << (coeffs.frac - 1))
    s = int(w.sum())
    alt = int(np.sum(w * np.where(np.arange(NTAPS) % 2 == 0, 1, -1)))
    halfband_id = (s - alt) == 2 * int(w[CENTER])      # odd-index sum is the center alone; A(0)+A(pi)=1
    return {"symmetry_exact": sym, "even_offsets_zero": zeros, "center_word_exact": center,
            "halfband_dc_nyquist_identity": halfband_id, "words": w}

def accumulator_bounds(coeffs: HBCoeffs) -> dict:
    """Worst-case |acc| (FS units, pre interp gain) for |x| <= FS; must be < 2 (Q1.46)."""
    hq = np.abs(coeffs.hq)
    return {"decim_L1": float(hq.sum()),
            "interp_even_pre_gain": float(hq[0:NTAPS:2].sum()),
            "interp_output_gain_wc": float(2.0 * hq[0:NTAPS:2].sum()),
            "decim_output_gain_wc": float(hq.sum()),
            "interp_odd": 0.5, "limit": 2.0}

def kaiser_halfband(N: int, beta: float) -> np.ndarray:
    """Closed-form Kaiser-windowed sinc half-band at fc = fs/4 (numpy-only, reproducible).

    Ideal half-band impulse response 0.5*sinc(j/2) is EXACTLY zero at even offsets j;
    only odd offsets and the center are constructed, so structure is exact by construction.
    Used for the remedy candidate (contract remedy_candidate), never for the baseline.
    """
    if N % 4 != 3:
        raise ValueError("half-band Type-I center-tap form needs N = 4m+3")
    c = (N - 1) // 2
    w = np.kaiser(N, beta)
    h = np.zeros(N)
    h[c] = 0.5
    for k in range(1, c + 1, 2):
        v = 0.5 * np.sinc(k / 2.0) * w[c + k]
        h[c + k] = v; h[c - k] = v
    return h

def dbfs_rms(residual) -> float:
    """RMS in dBFS relative to a full-scale sine (AES17: 0 dBFS = FS sine RMS)."""
    r = np.asarray(residual, dtype=float)
    rms = math.sqrt(float(np.mean(r * r))) if r.size else 0.0
    return 20.0 * math.log10(max(rms, 1e-300) / (1.0 / math.sqrt(2.0)))

def lsb(x) -> np.ndarray:
    """Express a normalized residual in Q1.23 LSBs."""
    return np.asarray(x, dtype=float) * (2.0 ** DATA_FRAC)
