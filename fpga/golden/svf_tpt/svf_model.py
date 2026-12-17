"""Simper SVF/TPT golden models for biquad_cascade (GAP-08, Phase 0 Tier-2).

Tier-2 intent oracle (float64) + bit-accurate fixed-point model. NO RTL here.
Numeric spec per fpga/golden/contracts/biquad_cascade.yaml:
  data Q1.23 (24-bit signed), coeffs Q2.30 (32-bit signed), state Q5.43 (48-bit).
Topology: Simper linear TPT SVF, g=tan(pi*f0/fs), k=1/Q; analog prototype preserved
across fs (bilinear warping is intentional, not a bug). Round-to-nearest (ties toward
+inf). Symmetric saturation with sat_flag. Declared pipeline latency = 1 sample.

Coefficient packet (8 x Q2.30 words, atomic double-buffered commit in RTL Phase 1):
  a1, a2, g/4, k/16, dhp/16, dbp/16, dlp/16, G/16
a3 is DERIVED in the datapath as g*(a2*v3) (reuses the a2*v3 product) so the tiny
low-frequency a3=g^2*a1 keeps full Q2.30 relative precision. /4 and /16 are exact
power-of-two packings to fit the +/-2 Q2.30 range; restored by exact left shifts.

Output mix uses the structural identity x = hp + k*bp + lp, in incremental form
  y = x + dhp*hp + dbp*bp + dlp*lp   (bell/shelf)
  y = G*hp  or  G*lp                 (hpf/lpf)
so gain=0 dB (all deltas exactly 0, G=1) is BIT-EXACT unity through the band, and the
HPF DC zero / LPF Nyquist zero are structural (proved exactly in structural_zeros()).
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from functools import lru_cache
from fractions import Fraction
from typing import Optional, Sequence, Union
import numpy as np

DATA_FRAC = 23
STATE_FRAC = 43
COEFF_FRAC_DEFAULT = 33                       # frozen Gate A1 value (Q2.33)
DATA_MAX = (1 << DATA_FRAC) - 1               # symmetric output limit (+/- FS minus 1 LSB)
STATE_MAX = (1 << (STATE_FRAC + 4)) - 1       # Q5.43 -> 48-bit signed, +/- (16 - 2^-43)
OUT_LIM = DATA_MAX / 2.0 ** DATA_FRAC
ST_LIM = STATE_MAX / 2.0 ** STATE_FRAC
LATENCY = 1
TYPES = ("bell", "low_shelf", "high_shelf", "hpf", "lpf")
Num = Union[float, Sequence[float], np.ndarray]


def round_nearest(prod: int, shift: int) -> int:
    """Round-to-nearest, ties toward +infinity: floor(prod/2^shift + 1/2). Exact int."""
    return (prod + (1 << (shift - 1))) >> shift


def _sat_state(v: int):
    if v > STATE_MAX:
        return STATE_MAX, True
    if v < -STATE_MAX:
        return -STATE_MAX, True
    return v, False


def _clip(v: float, lim: float):
    if v > lim:
        return lim, True
    if v < -lim:
        return -lim, True
    return v, False


@dataclass
class SVFParams:
    fs: float
    ftype: str
    f0: Num
    Q: Num
    gain_db: Num
    bypass: bool = False

    @classmethod
    def from_obj(cls, obj) -> "SVFParams":
        if isinstance(obj, SVFParams):
            return obj
        d = dict(obj)
        return cls(fs=float(d["fs"]), ftype=d.get("type", d.get("ftype")),
                   f0=d["f0"], Q=d["Q"], gain_db=d.get("gain_db", 0.0),
                   bypass=bool(d.get("bypass", False)))


@dataclass
class SVFResult:
    y: np.ndarray                          # float64, normalized to full scale (y_q / 2^23)
    sat_flag: np.ndarray                   # per-sample saturation event flags
    y_q: Optional[np.ndarray] = None       # exact Q1.23 integers (bit-accurate only)
    latency: int = LATENCY


@dataclass(frozen=True)
class Coeffs:
    iq: tuple        # integer packet (a1,a2,g4,k16,dhp16,dbp16,dlp16,G16)
    dq: tuple        # dequantized floats (a1,a2,a3,k,dhp,dbp,dlp,G)
    ex: tuple        # exact floats
    ftype: str
    frac: int


def _analog(f0, Q, gain_db, ftype, fs):
    g = math.tan(math.pi * f0 / fs)
    if ftype in ("bell", "low_shelf", "high_shelf"):
        A = 10.0 ** (gain_db / 40.0)
        if ftype == "bell":
            ge, k = g, 1.0 / (A * Q)
            dhp, dbp, dlp = 0.0, A / Q - k, 0.0
        elif ftype == "low_shelf":
            ge, k = g / math.sqrt(A), 1.0 / Q
            dhp, dbp, dlp = 0.0, A / Q - k, A * A - 1.0
        else:  # high_shelf
            ge, k = g * math.sqrt(A), 1.0 / Q
            dhp, dbp, dlp = A * A - 1.0, A / Q - k, 0.0
        G = 1.0
    elif ftype in ("hpf", "lpf"):
        ge, k, dhp, dbp, dlp = g, 1.0 / Q, 0.0, 0.0, 0.0
        G = 10.0 ** (gain_db / 20.0)
    else:
        raise ValueError("unknown filter type: %r" % ftype)
    a1 = 1.0 / (1.0 + ge * (ge + k))
    a2 = ge * a1
    a3 = ge * a2
    return ge, a1, a2, a3, k, dhp, dbp, dlp, G


@lru_cache(maxsize=1 << 16)
def quantize_coeffs(f0, Q, gain_db, ftype, fs, frac=COEFF_FRAC_DEFAULT) -> Coeffs:
    ge, a1, a2, a3, k, dhp, dbp, dlp, G = _analog(f0, Q, gain_db, ftype, fs)
    S = 2.0 ** frac
    hi, lo = (1 << (frac + 1)) - 1, -(1 << (frac + 1))

    def qc(v):
        return max(lo, min(hi, int(math.floor(v * S + 0.5))))

    iq = (qc(a1), qc(a2), qc(ge / 4.0), qc(k / 16.0),
          qc(dhp / 16.0), qc(dbp / 16.0), qc(dlp / 16.0), qc(G / 16.0))
    a1d, a2d, gd = iq[0] / S, iq[1] / S, iq[2] * 4.0 / S
    dq = (a1d, a2d, gd * a2d, iq[3] * 16.0 / S, iq[4] * 16.0 / S,
          iq[5] * 16.0 / S, iq[6] * 16.0 / S, iq[7] * 16.0 / S)
    return Coeffs(iq, dq, (a1, a2, a3, k, dhp, dbp, dlp, G), ftype, frac)


def _trajectory(params: SVFParams, n: int, frac: int):
    f0 = np.broadcast_to(np.asarray(params.f0, dtype=float), (n,))
    Q = np.broadcast_to(np.asarray(params.Q, dtype=float), (n,))
    g = np.broadcast_to(np.asarray(params.gain_db, dtype=float), (n,))
    if np.all(f0 == f0[0]) and np.all(Q == Q[0]) and np.all(g == g[0]):
        return quantize_coeffs(float(f0[0]), float(Q[0]), float(g[0]),
                               params.ftype, float(params.fs), frac)
    return [quantize_coeffs(float(f0[i]), float(Q[i]), float(g[i]),
                            params.ftype, float(params.fs), frac) for i in range(n)]


def quantize_signal(x) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    q = np.floor(x * 2.0 ** DATA_FRAC + 0.5).astype(np.int64)
    return np.clip(q, -DATA_MAX, DATA_MAX)


def svf_bit_accurate(sig, params, truncate=False, narrow_state_24bit=False,
                     coeff_frac_bits=COEFF_FRAC_DEFAULT) -> SVFResult:
    """Bit-accurate Q1.23/Q2.30/Q5.43 datapath. Mutants: truncate (floor instead of
    round-to-nearest) and narrow_state_24bit (round recursive state to 24-bit)."""
    p = SVFParams.from_obj(params)
    xq = quantize_signal(sig)
    n = len(xq)
    yq = np.zeros(n, dtype=np.int64)
    flags = np.zeros(n, dtype=bool)
    if p.bypass:                                   # delay-matched direct thru
        yq[LATENCY:] = xq[:n - LATENCY]
        return SVFResult(yq / 2.0 ** DATA_FRAC, flags, yq, LATENCY)
    traj = _trajectory(p, n, coeff_frac_bits)
    dyn = isinstance(traj, list)
    c0 = traj[0] if dyn else traj
    ty = c0.ftype
    a1, a2, g4, k16, dhp, dbp, dlp, g16 = c0.iq
    sh = coeff_frac_bits
    s1 = s2 = 0
    half = 1 << (sh - 1)
    for i in range(n):
        if dyn:
            a1, a2, g4, k16, dhp, dbp, dlp, g16 = traj[i].iq
        x = int(xq[i]); f = False
        x43 = x << (STATE_FRAC - DATA_FRAC)
        v3 = x43 - s2
        if truncate:
            p1 = (a1 * s1) >> sh; p2 = (a2 * v3) >> sh
            p3 = (a2 * s1) >> sh; p4 = ((g4 * p2) << 2) >> sh
        else:
            p1 = (a1 * s1 + half) >> sh; p2 = (a2 * v3 + half) >> sh
            p3 = (a2 * s1 + half) >> sh; p4 = (((g4 * p2) << 2) + half) >> sh
        v1, t = _sat_state(p1 + p2); f |= t
        v2, t = _sat_state(s2 + p3 + p4); f |= t
        s1, t = _sat_state(2 * v1 - s1); f |= t
        s2, t = _sat_state(2 * v2 - s2); f |= t
        if narrow_state_24bit:
            s1 = ((s1 + (1 << 19)) >> 20) << 20
            s2 = ((s2 + (1 << 19)) >> 20) << 20
        kv = (k16 * v1) << 4
        kv1 = (kv >> sh) if truncate else (kv + half) >> sh
        kv1, t = _sat_state(kv1); f |= t
        hp = x43 - kv1 - v2                        # structural: x = hp + k*bp + lp
        if ty == "hpf":
            t16 = (g16 * hp) << 4
            yf = (t16 >> sh) if truncate else (t16 + half) >> sh
            yf, t = _sat_state(yf); f |= t
        elif ty == "lpf":
            t16 = (g16 * v2) << 4
            yf = (t16 >> sh) if truncate else (t16 + half) >> sh
            yf, t = _sat_state(yf); f |= t
        else:
            yf = x43
            for d, b in ((dhp, hp), (dbp, v1), (dlp, v2)):
                if d:
                    t16 = (d * b) << 4
                    pp = (t16 >> sh) if truncate else (t16 + half) >> sh
                    pp, t = _sat_state(pp); f |= t
                    yf += pp
        y = (yf >> (STATE_FRAC - DATA_FRAC)) if truncate else round_nearest(yf, STATE_FRAC - DATA_FRAC)
        if y > DATA_MAX:
            y = DATA_MAX; f = True
        elif y < -DATA_MAX:
            y = -DATA_MAX; f = True
        if i + LATENCY < n:
            yq[i + LATENCY] = y; flags[i + LATENCY] = f
    return SVFResult(yq / 2.0 ** DATA_FRAC, flags, yq, LATENCY)


def svf_float64(sig, params, coeff_source="exact",
                coeff_frac_bits=COEFF_FRAC_DEFAULT) -> SVFResult:
    """float64 intent model. coeff_source='exact' -> total residual reference;
    'quant' -> dequantized coefficients (arithmetic-only residual reference)."""
    p = SVFParams.from_obj(params)
    x = np.asarray(sig, dtype=float)
    n = len(x)
    y = np.zeros(n); flags = np.zeros(n, dtype=bool)
    if p.bypass:
        y[LATENCY:] = x[:n - LATENCY]
        return SVFResult(y, flags, None, LATENCY)
    traj = _trajectory(p, n, coeff_frac_bits)
    dyn = isinstance(traj, list)
    c0 = traj[0] if dyn else traj
    ty = c0.ftype
    a1, a2, a3, k, dhp, dbp, dlp, G = c0.dq if coeff_source == "quant" else c0.ex
    s1 = s2 = 0.0
    for i in range(n):
        if dyn:
            cc = traj[i]
            a1, a2, a3, k, dhp, dbp, dlp, G = cc.dq if coeff_source == "quant" else cc.ex
        xx = x[i]; f = False
        v3 = xx - s2
        v1 = a1 * s1 + a2 * v3
        v2 = s2 + a2 * s1 + a3 * v3
        v1, t = _clip(v1, ST_LIM); f |= t
        v2, t = _clip(v2, ST_LIM); f |= t
        s1, t = _clip(2 * v1 - s1, ST_LIM); f |= t
        s2, t = _clip(2 * v2 - s2, ST_LIM); f |= t
        kv, t = _clip(k * v1, ST_LIM); f |= t
        hp = xx - kv - v2
        if ty == "hpf":
            yy = G * hp
        elif ty == "lpf":
            yy = G * v2
        else:
            yy = xx + dhp * hp + dbp * v1 + dlp * v2
        yy, t = _clip(yy, OUT_LIM); f |= t
        if i + LATENCY < n:
            y[i + LATENCY] = yy; flags[i + LATENCY] = f
    return SVFResult(y, flags, None, LATENCY)


def freq_response(coeffs: Coeffs, f, fs, source="exact"):
    """Analytic H(e^jw) of the SVF band (exact or dequantized coefficients)."""
    a1, a2, a3, k, dhp, dbp, dlp, G = coeffs.dq if source == "quant" else coeffs.ex
    z = np.exp(2j * np.pi * np.asarray(f, dtype=float) / fs)
    u, w = z + 1, z - 1
    Nc = 2 * a2 * a2 + a3 * (u - 2 * a1)
    D = w * (u - 2 * a1) + 2 * Nc
    Hlp = u * Nc / D
    Hbp = a2 * u * w / D
    Hhp = 1 - k * Hbp - Hlp
    if coeffs.ftype == "hpf":
        return G * Hhp
    if coeffs.ftype == "lpf":
        return G * Hlp
    return 1 + dhp * Hhp + dbp * Hbp + dlp * Hlp


def structural_zeros(coeffs: Coeffs):
    """Exact rational proof on the ACTUAL quantized integers: HPF DC zero and LPF
    Nyquist zero hold for any positive a1<1,a2,a3,k (coupled numerator topology)."""
    S = Fraction(2 ** coeffs.frac)
    a1 = Fraction(coeffs.iq[0]) / S
    a2 = Fraction(coeffs.iq[1]) / S
    g = Fraction(coeffs.iq[2]) * 4 / S
    a3 = g * a2
    k = Fraction(coeffs.iq[3]) * 16 / S

    def Hlp(z):
        u, w = z + 1, z - 1
        Nc = 2 * a2 * a2 + a3 * (u - 2 * a1)
        D = w * (u - 2 * a1) + 2 * Nc
        return u * Nc / D

    def Hbp(z):
        u, w = z + 1, z - 1
        Nc = 2 * a2 * a2 + a3 * (u - 2 * a1)
        D = w * (u - 2 * a1) + 2 * Nc
        return a2 * u * w / D

    hp_dc = 1 - k * Hbp(Fraction(1)) - Hlp(Fraction(1))
    lp_nyq = Hlp(Fraction(-1))
    return hp_dc == 0, lp_nyq == 0


def dbfs_rms(residual) -> float:
    """RMS in dBFS relative to a full-scale sine (AES17: 0 dBFS = FS sine RMS)."""
    r = np.asarray(residual, dtype=float)
    rms = math.sqrt(float(np.mean(r * r))) if r.size else 0.0
    return 20.0 * math.log10(max(rms, 1e-300) / (1.0 / math.sqrt(2.0)))
