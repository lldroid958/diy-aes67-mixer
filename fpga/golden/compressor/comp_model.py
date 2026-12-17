"""Feedforward log-domain compressor golden models (Phase 0 Tier-2, Gate A1).

Tier-2 intent oracle (float64) + bit-accurate fixed-point model. NO RTL here.
Numeric spec per fpga/golden/contracts/compressor.yaml (single source of truth):
  data Q1.23 (24-bit signed), GR/envelope Q9.15 dB (25-bit signed) with a Q0.31
  fraction-saving residue (first-order error feedback, docs/13 §5), RMS power
  Q2.46 (48-bit signed), ballistics/computer coefficients Q0.31 (store 1-alpha,
  never alpha), gain Q5.27 (33-bit signed). Round-to-nearest (ties toward +inf)
  at every quantization site. Symmetric output saturation with sat_flag.
  Declared pipeline latency = 1 sample; bypass is delay-matched direct thru.

Topology (locked): feedforward, log-domain, GMR-style static soft/hard-knee gain
computer followed by smooth *branching* ballistics on the gain-reduction signal
GR_dB >= 0 (attack one-pole when GR rises, release one-pole when GR falls):

    detector  : peak |x|  or  RMS sqrt(one-pole(x^2, tau_rms))
    level dB  : 20*log10(peak)  or  10*log10(power), silence floor -160 dB
    computer  : GR = f(L - T; R, W)   (quadratic soft knee, W = 0 -> hard)
    ballistics: GR_s += (1-alpha_{A,R}) * (GR - GR_s),  alpha = exp(-1/(tau*fs))
    gain      : g = 10^((makeup - GR_s)/20);  y[n+1] = g[n] * x[n]

Analog time constants are preserved across fs (alpha recomputed per rate), so
GR(t) matches in *seconds* at 48 kHz and 96 kHz by construction; the discrete
one-pole samples the analog exponential exactly at its own sample instants.

Fixed-point log2/exp2 are 64-segment piecewise-linear LUTs (nested Approximated
Math blocks, docs/13 §4): max error is bounded analytically by f''*Delta^2/8 plus
endpoint/slope quantization (see contract error_budget_derivation). The ballistics
update carries a fraction-saving residue so long release tails decay to EXACT
zero (no 1-LSB stall, no limit cycle) and unity is restored bit-exactly; a target
clamp guarantees GR_s never crosses the static target (zero overshoot).

Mutant flags (mutation testing, docs/11 §3):
  truncate=True  : floor instead of round-to-nearest at every site AND discard
                   the fraction-saving residue (the classic truncation bug:
                   release tail collapses linearly at 1 LSB/sample).
  narrow_env=True: round the GR envelope to Q9.7 (16-bit) after every update and
                   discard the residue (naive narrow envelope register: stalls
                   far above 1 LSB for long time constants).
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Optional, Sequence, Union
import numpy as np

DATA_FRAC = 23
GR_FRAC = 15                    # Q9.15 dB envelope / gain-reduction meter
COEFF_FRAC = 31                 # Q0.31 coefficients (beta = 1-alpha, slope, knee)
RMS_FRAC = 46                   # Q2.46 RMS power state (exact x^2 of Q1.23)
GAIN_FRAC = 27                  # Q5.27 linear gain (0 .. <16)
LOG_SEG = 64                    # log2 LUT segments on mantissa [1,2)
LOG_FRAC = 15                   # log2 LUT value/slope fractional bits
EXP_SEG = 64                    # exp2 LUT segments on fraction [0,1)
EXP_FRAC = 30                   # exp2 LUT value/scale fractional bits (Q2.30)
K_DB_Q = int(math.floor(20.0 * math.log10(2.0) * 2.0 ** 28 + 0.5))   # Q3.28
K_EXP_Q = int(math.floor(math.log2(10.0) / 20.0 * 2.0 ** 31 + 0.5))  # Q0.31
FLOOR_DB = -160.0
FLOOR_Q = int(round(FLOOR_DB * 2.0 ** GR_FRAC))
DATA_MAX = (1 << DATA_FRAC) - 1
GR_MAX = (1 << (GR_FRAC + 9)) - 1       # Q9.15 -> 25-bit signed
RMS_MAX = (1 << (RMS_FRAC + 1)) - 1     # Q2.46 -> 48-bit signed
GAIN_MAX = (1 << (GAIN_FRAC + 5)) - 1   # Q5.27 -> 33-bit signed
OUT_LIM = DATA_MAX / 2.0 ** DATA_FRAC
LATENCY = 1
DETECTORS = ("peak", "rms")
Num = Union[float, Sequence[float], np.ndarray]

LOG_VAL = tuple(int(math.floor(math.log2(1.0 + i / LOG_SEG) * 2.0 ** LOG_FRAC + 0.5))
                for i in range(LOG_SEG))
LOG_SLP = tuple(int(math.floor((math.log2(1.0 + (i + 1) / LOG_SEG)
                                - math.log2(1.0 + i / LOG_SEG)) * 2.0 ** LOG_FRAC + 0.5))
                for i in range(LOG_SEG))
EXP_VAL = tuple(int(math.floor(2.0 ** (i / EXP_SEG) * 2.0 ** EXP_FRAC + 0.5))
                for i in range(EXP_SEG))
EXP_SLP = tuple(int(math.floor((2.0 ** ((i + 1) / EXP_SEG) - 2.0 ** (i / EXP_SEG))
                               * 2.0 ** EXP_FRAC + 0.5))
                for i in range(EXP_SEG))


def round_nearest(prod: int, shift: int) -> int:
    """Round-to-nearest, ties toward +infinity: floor(prod/2^shift + 1/2). Exact int."""
    return (prod + (1 << (shift - 1))) >> shift


@dataclass
class CompParams:
    fs: float
    threshold_db: Num = -20.0
    ratio: Num = 4.0
    knee_db: Num = 6.0
    attack_ms: Num = 10.0
    release_ms: Num = 100.0
    makeup_db: Num = 0.0
    detector: str = "peak"
    rms_ms: Num = 10.0
    bypass: bool = False

    @classmethod
    def from_obj(cls, obj) -> "CompParams":
        if isinstance(obj, CompParams):
            return obj
        d = dict(obj)
        return cls(fs=float(d["fs"]), threshold_db=d.get("threshold_db", -20.0),
                   ratio=d.get("ratio", 4.0), knee_db=d.get("knee_db", 6.0),
                   attack_ms=d.get("attack_ms", 10.0), release_ms=d.get("release_ms", 100.0),
                   makeup_db=d.get("makeup_db", 0.0), detector=d.get("detector", "peak"),
                   rms_ms=d.get("rms_ms", 10.0), bypass=bool(d.get("bypass", False)))


@dataclass
class CompResult:
    y: np.ndarray
    gr_db: np.ndarray
    sat_flag: np.ndarray
    y_q: Optional[np.ndarray] = None
    gr_q: Optional[np.ndarray] = None
    latency: int = LATENCY


@dataclass(frozen=True)
class Packet:
    T_q: int
    W_q: int
    slope_q: int
    knee_q: int
    bA_q: int
    bR_q: int
    bRMS_q: int
    mk_q: int
    detector: str


def _beta_q(tau_ms: float, fs: float) -> int:
    beta = 1.0 - math.exp(-1.0 / (tau_ms * 1e-3 * fs))
    return int(math.floor(beta * 2.0 ** COEFF_FRAC + 0.5))


@lru_cache(maxsize=1 << 16)
def quantize_params(fs, threshold_db, ratio, knee_db, attack_ms, release_ms,
                    makeup_db, detector, rms_ms) -> Packet:
    if detector not in DETECTORS:
        raise ValueError("unknown detector: %r" % detector)
    slope = 1.0 - 1.0 / float(ratio)
    knee = slope / (2.0 * float(knee_db)) if knee_db >= 1.0 else 0.0
    return Packet(
        T_q=int(math.floor(float(threshold_db) * 2.0 ** GR_FRAC + 0.5)),
        W_q=int(math.floor(float(knee_db) * 2.0 ** GR_FRAC + 0.5)),
        slope_q=int(math.floor(slope * 2.0 ** COEFF_FRAC + 0.5)),
        knee_q=int(math.floor(knee * 2.0 ** COEFF_FRAC + 0.5)),
        bA_q=_beta_q(float(attack_ms), float(fs)),
        bR_q=_beta_q(float(release_ms), float(fs)),
        bRMS_q=_beta_q(float(rms_ms), float(fs)),
        mk_q=int(math.floor(float(makeup_db) * 2.0 ** GR_FRAC + 0.5)),
        detector=detector)


def _trajectory(p: CompParams, n: int):
    fields = [np.broadcast_to(np.asarray(v, dtype=float), (n,)) for v in
              (p.threshold_db, p.ratio, p.knee_db, p.attack_ms, p.release_ms,
               p.makeup_db, p.rms_ms)]
    if all(np.all(f == f[0]) for f in fields):
        return quantize_params(float(p.fs), float(fields[0][0]), float(fields[1][0]),
                               float(fields[2][0]), float(fields[3][0]), float(fields[4][0]),
                               float(fields[5][0]), p.detector, float(fields[6][0]))
    return [quantize_params(float(p.fs), float(fields[0][i]), float(fields[1][i]),
                            float(fields[2][i]), float(fields[3][i]), float(fields[4][i]),
                            float(fields[5][i]), p.detector, float(fields[6][i]))
            for i in range(n)]


def quantize_signal(x) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    q = np.floor(x * 2.0 ** DATA_FRAC + 0.5).astype(np.int64)
    return np.clip(q, -DATA_MAX, DATA_MAX)


def log2_lut(d: int, truncate: bool = False) -> int:
    e = d.bit_length() - 1
    if e <= DATA_FRAC:
        mant = d << (DATA_FRAC - e)
    else:
        mant = (d >> (e - DATA_FRAC)) if truncate else round_nearest(d, e - DATA_FRAC)
    if mant >= (1 << (DATA_FRAC + 1)):
        e += 1
        mant = 1 << DATA_FRAC
    u = mant - (1 << DATA_FRAC)
    i = u >> (DATA_FRAC - 6)
    r = u & ((1 << (DATA_FRAC - 6)) - 1)
    prod = LOG_SLP[i] * r
    val = LOG_VAL[i] + ((prod >> (DATA_FRAC - 6)) if truncate
                        else round_nearest(prod, DATA_FRAC - 6))
    return (e << LOG_FRAC) + val


def exp2_gain_lut(z_q: int, truncate: bool = False) -> int:
    e = z_q >> GR_FRAC
    frac = z_q - (e << GR_FRAC)
    i = frac >> (GR_FRAC - 6)
    r = frac & ((1 << (GR_FRAC - 6)) - 1)
    prod = EXP_SLP[i] * r
    mant = EXP_VAL[i] + ((prod >> (GR_FRAC - 6)) if truncate
                         else round_nearest(prod, GR_FRAC - 6))
    sh = EXP_FRAC - GAIN_FRAC
    if e >= sh:
        return mant << (e - sh)
    return (mant >> (sh - e)) if truncate else round_nearest(mant, sh - e)


def gr_to_gain_q(gr_q: int, mk_q: int = 0, truncate: bool = False) -> int:
    gdb = mk_q - gr_q
    prod = gdb * K_EXP_Q
    z_q = (prod >> COEFF_FRAC) if truncate else round_nearest(prod, COEFF_FRAC)
    return exp2_gain_lut(z_q, truncate)


def _sat_out(y: int):
    if y > DATA_MAX:
        return DATA_MAX, True
    if y < -DATA_MAX:
        return -DATA_MAX, True
    return y, False


def comp_bit_accurate(sig, params, truncate=False, narrow_env=False) -> CompResult:
    p = CompParams.from_obj(params)
    xq = quantize_signal(sig)
    n = len(xq)
    yq = np.zeros(n, dtype=np.int64)
    grq = np.zeros(n, dtype=np.int64)
    flags = np.zeros(n, dtype=bool)
    if p.bypass:
        yq[LATENCY:] = xq[:n - LATENCY]
        return CompResult(yq / 2.0 ** DATA_FRAC, grq / 2.0 ** GR_FRAC, flags, yq, grq, LATENCY)
    traj = _trajectory(p, n)
    dyn = isinstance(traj, list)
    pk = traj[0] if dyn else traj
    T_q, W_q, slope_q, knee_q = pk.T_q, pk.W_q, pk.slope_q, pk.knee_q
    bA_q, bR_q, bRMS_q, mk_q = pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q
    det = pk.detector
    rnd = (lambda prod, sh: prod >> sh) if truncate else round_nearest
    gr = 0; r_gr = 0
    P = 0; r_p = 0
    for i in range(n):
        if dyn:
            pk = traj[i]
            T_q, W_q, slope_q, knee_q = pk.T_q, pk.W_q, pk.slope_q, pk.knee_q
            bA_q, bR_q, bRMS_q, mk_q = pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q
        x = int(xq[i])
        if det == "peak":
            d = x if x >= 0 else -x
            if d == 0:
                L_q = FLOOR_Q
            else:
                L_q = rnd((log2_lut(d, truncate) - (DATA_FRAC << LOG_FRAC)) * K_DB_Q, 28)
        else:
            x2 = x * x
            dP = x2 - P
            if dP != 0:
                prod = dP * bRMS_q + (0 if truncate else r_p)
                step = rnd(prod, COEFF_FRAC)
                if dP > 0:
                    if step > dP: step = dP
                elif step < dP:
                    step = dP
                P += step
                r_p = 0 if truncate else prod - (step << COEFF_FRAC)
                if P == x2:
                    r_p = 0
            if P <= 0:
                L_q = FLOOR_Q
            else:
                L_q = rnd((log2_lut(P, truncate) - (RMS_FRAC << LOG_FRAC)) * K_DB_Q, 29)
        o = L_q - T_q
        if W_q == 0 or 2 * o >= W_q:
            gs = rnd(o * slope_q, COEFF_FRAC) if o > 0 else 0
        elif 2 * o <= -W_q:
            gs = 0
        else:
            t = 2 * o + W_q
            gs = rnd(t * t * knee_q, GR_FRAC + COEFF_FRAC + 2)
        if gs < 0:
            gs = 0
        dg = gs - gr
        if dg != 0:
            beta = bA_q if dg > 0 else bR_q
            prod = dg * beta + (0 if truncate else r_gr)
            step = rnd(prod, COEFF_FRAC)
            if dg > 0:
                if step > dg: step = dg
            elif step < dg:
                step = dg
            gr += step
            r_gr = 0 if truncate else prod - (step << COEFF_FRAC)
            if gr == gs:
                r_gr = 0
        if narrow_env:
            gr = rnd(gr, GR_FRAC - 7)
            r_gr = 0
        g = gr_to_gain_q(gr, mk_q, truncate)
        if g > GAIN_MAX:
            g = GAIN_MAX
        y, f = _sat_out(rnd(x * g, GAIN_FRAC))
        if i + LATENCY < n:
            yq[i + LATENCY] = y
            grq[i + LATENCY] = gr
            flags[i + LATENCY] = f
    return CompResult(yq / 2.0 ** DATA_FRAC, grq / 2.0 ** GR_FRAC, flags, yq, grq, LATENCY)


def _knee_gr(L, T, R, W):
    o = L - T
    s = 1.0 - 1.0 / R
    if W <= 0.0:
        return s * o if o > 0.0 else 0.0
    if 2.0 * o < -W:
        return 0.0
    if 2.0 * o <= W:
        return s * (o + W / 2.0) ** 2 / (2.0 * W)
    return s * o


def comp_float64(sig, params) -> CompResult:
    p = CompParams.from_obj(params)
    x = np.asarray(sig, dtype=float)
    n = len(x)
    y = np.zeros(n); gr_out = np.zeros(n); flags = np.zeros(n, dtype=bool)
    if p.bypass:
        y[LATENCY:] = x[:n - LATENCY]
        return CompResult(y, gr_out, flags, None, None, LATENCY)
    T = np.broadcast_to(np.asarray(p.threshold_db, dtype=float), (n,))
    R = np.broadcast_to(np.asarray(p.ratio, dtype=float), (n,))
    W = np.broadcast_to(np.asarray(p.knee_db, dtype=float), (n,))
    ta = np.broadcast_to(np.asarray(p.attack_ms, dtype=float), (n,)) * 1e-3
    tr = np.broadcast_to(np.asarray(p.release_ms, dtype=float), (n,)) * 1e-3
    mk = np.broadcast_to(np.asarray(p.makeup_db, dtype=float), (n,))
    trms = np.broadcast_to(np.asarray(p.rms_ms, dtype=float), (n,)) * 1e-3
    bA = 1.0 - np.exp(-1.0 / (ta * p.fs))
    bR = 1.0 - np.exp(-1.0 / (tr * p.fs))
    bRMS = 1.0 - np.exp(-1.0 / (trms * p.fs))
    floor_lin = 10.0 ** (FLOOR_DB / 20.0)
    gr = 0.0; P = 0.0
    for i in range(n):
        xx = x[i]
        if p.detector == "peak":
            L = 20.0 * math.log10(max(abs(xx), floor_lin))
        else:
            P += bRMS[i] * (xx * xx - P)
            L = 10.0 * math.log10(max(P, floor_lin * floor_lin))
        gs = _knee_gr(L, T[i], R[i], W[i])
        beta = bA[i] if gs > gr else bR[i]
        gr += beta * (gs - gr)
        g = 10.0 ** ((mk[i] - gr) / 20.0)
        yy = g * xx
        f = False
        if yy > OUT_LIM:
            yy = OUT_LIM; f = True
        elif yy < -OUT_LIM:
            yy = -OUT_LIM; f = True
        if i + LATENCY < n:
            y[i + LATENCY] = yy
            gr_out[i + LATENCY] = gr
            flags[i + LATENCY] = f
    return CompResult(y, gr_out, flags, None, None, LATENCY)


def dbfs_rms(x) -> float:
    r = np.asarray(x, dtype=float)
    rms = math.sqrt(float(np.mean(r * r))) if r.size else 0.0
    return 20.0 * math.log10(max(rms, 1e-300) / (1.0 / math.sqrt(2.0)))
