"""TDM crossbar router golden models for tdm_crossbar_router (Phase 0 Tier-2, Pilot Module 3).

Tier-2 intent oracle (float64) + bit-accurate fixed-point model. NO RTL here.
Numeric spec per fpga/golden/contracts/tdm_crossbar_router.yaml (single source of truth):
  data Q1.23 (24-bit signed), crosspoint gain Q2.30 (32-bit signed, unity = 2^30 EXACT),
  product Q1.23 x Q2.30 -> Q3.53 exact, round-to-nearest -> Q9.38 per-product site,
  accumulator Q9.38 (48-bit signed == DSP48E1 P width, exact & order-independent by the
  contract L1 bound K_max*g_max*FS = 232 < 512), SINGLE per-dst output rounding site
  Q9.38 -> Q1.23 (round-to-nearest, ties toward +inf), symmetric saturation with sat_flag.

Routing semantics (docs/01, docs/11, docs/12 Sec.7, spec C):
  non-blocking N_SRC x N_DST crosspoint matrix + gain/mute; unlimited source fan-out;
  bus/main/matrix summing = multiple crosspoints into one dst; TDM8 = 8 slots x 32-bit,
  24-bit audio left-justified; route table double-buffered, atomic commit at AUDIO_FSYNC
  frame boundary (write during frame f -> active for frame f+1, ALL dsts same frame);
  default route change = linear gain-word crossfade (2.0 ms: 96 @ 48k / 192 @ 96k),
  watchdog mode = 4 samples @ 96k (params pcie_gtp_stream). Declared latency = 1 sample.

Unity is STRUCTURAL: g_q == 2^30 makes every shift exact, so a unity crosspoint is a
bit-exact wire and an all-unity bus sum is the EXACT integer sum of the Q1.23 sources.

The datapath is stateless per frame and the accumulator is exact/order-independent, so a
STATIC single-table record is evaluated in chunked batches (bit-identical to the per-frame
loop, just faster); multi-commit ramp records use the explicit per-frame loop.

Mutants (docs/11 Sec.3 governance): off_by_one_slot, truncate, narrow_acc,
non_atomic_commit, no_crossfade, missing_sat, wrong_q. The Tier-2 suite must catch all.
"""
from __future__ import annotations
import math
from bisect import bisect_right
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence
import numpy as np

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "tdm_crossbar_router.yaml"

def _load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)

_C = _load_contract()
DATA_FRAC = 23
ACC_FRAC = 38                                   # Q9.38, 48-bit signed
PROD_SHIFT = int(_C["numerics"]["product_shift"])   # 15 = 23 + 30 - 38
OUT_SHIFT = int(_C["numerics"]["output_shift"])     # 15 = 38 - 23
GAIN_FRAC = PROD_SHIFT + ACC_FRAC - DATA_FRAC       # 30 (Q2.30), derived from the contract shifts
assert GAIN_FRAC == 30 and PROD_SHIFT == DATA_FRAC + GAIN_FRAC - ACC_FRAC
assert OUT_SHIFT == ACC_FRAC - DATA_FRAC
DATA_MAX = (1 << DATA_FRAC) - 1                 # symmetric +/- (FS - 1 LSB)
GAIN_MAX = (1 << (GAIN_FRAC + 1)) - 1           # Q2.30 -> 32-bit signed, 0 .. <2
ACC_MAX = (1 << (ACC_FRAC + 9)) - 1             # Q9.38 -> 48-bit signed
OUT_LIM = DATA_MAX / 2.0 ** DATA_FRAC
ACC_LIM = ACC_MAX / 2.0 ** ACC_FRAC
UNITY_Q = 1 << GAIN_FRAC                        # exact unity gain word
LATENCY = int(_C["interface"]["latency_samples"])   # 1
RAMP_SAMPLES = {int(k): int(v) for k, v in _C["control"]["ramp_samples"].items()}
WATCHDOG_RAMP_96K = int(_C["control"]["watchdog_ramp_samples_96k"])   # 4
PILOT_N_SRC = int(_C["tdm_geometry"]["pilot_geometry"]["n_src"])
PILOT_N_DST = int(_C["tdm_geometry"]["pilot_geometry"]["n_dst"])
PROD_N_SRC = int(_C["tdm_geometry"]["production_dimensioning"]["n_src"])
PROD_N_DST = int(_C["tdm_geometry"]["production_dimensioning"]["n_dst"])
FANIN_K_MAX = int(_C["parameter_ranges"]["fanin_k_max"])
TDM8_SLOTS = int(_C["tdm_geometry"]["tdm8"]["slots_per_frame"])       # 8
TDM8_SLOT_BITS = int(_C["tdm_geometry"]["tdm8"]["slot_width_bits"])   # 32
TDM8_AUDIO_BITS = int(_C["tdm_geometry"]["tdm8"]["audio_bits"])       # 24
TDM8_FRAME_BITS = int(_C["tdm_geometry"]["tdm8"]["bits_per_frame"])   # 256
BCLK_HZ = {int(k): int(v) for k, v in _C["tdm_geometry"]["tdm8"]["bclk_hz"].items()}
CYCLES_PER_SAMPLE = {int(k): int(v) for k, v in _C["tdm_geometry"]["fabric_cycles_per_sample"].items()}
RATES = tuple(int(v) for v in _C["interface"]["sample_rates_hz"])

def round_nearest(prod: int, shift: int) -> int:
    """Round-to-nearest, ties toward +infinity: floor(prod/2^shift + 1/2). Exact int."""
    return (prod + (1 << (shift - 1))) >> shift

def div_round_nearest(num: int, den: int) -> int:
    """Round-to-nearest integer division, ties toward +infinity (den > 0). Exact int."""
    return (2 * num + den) // (2 * den)

def ramp_word(g0: int, g1: int, k: int, ramp: int) -> int:
    """Linear gain-word crossfade step k in [1, ramp]; k == ramp returns g1 EXACTLY."""
    return g0 + div_round_nearest((g1 - g0) * k, ramp)

def quantize_signal(x) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    q = np.floor(x * 2.0 ** DATA_FRAC + 0.5).astype(np.int64)
    return np.clip(q, -DATA_MAX, DATA_MAX)

def quantize_gains(g) -> np.ndarray:
    """Crosspoint gains -> Q2.30 words, round-to-nearest ties+inf, clipped to [0, GAIN_MAX]."""
    g = np.asarray(g, dtype=float)
    q = np.floor(g * 2.0 ** GAIN_FRAC + 0.5).astype(np.int64)
    return np.clip(q, 0, GAIN_MAX)

def dequantize_gains(gq) -> np.ndarray:
    return np.asarray(gq, dtype=np.int64) / 2.0 ** GAIN_FRAC

@dataclass(frozen=True)
class Commit:
    """Route-table commit: `gains` (n_dst, n_src) float becomes active for INPUT frame `frame`.

    A shadow write completing during frame f commits at frame f+1 (next AUDIO_FSYNC).
    Commit 0 must sit at frame 0 (reset load, applied without ramp). Later commits ramp
    from the previous target over `ramp_samples` frames and must be spaced >= ramp apart.
    """
    frame: int
    gains: np.ndarray

def _check_commits(commits: Sequence[Commit], n_src: int, ramp: int):
    if len(commits) == 0:
        raise ValueError("at least one commit (initial table at frame 0) is required")
    frames = [int(c.frame) for c in commits]
    if frames[0] != 0:
        raise ValueError("initial commit must be at frame 0")
    if any(b <= a for a, b in zip(frames, frames[1:])):
        raise ValueError("commit frames must be strictly ascending")
    if any(b - a < ramp for a, b in zip(frames, frames[1:])):
        raise ValueError("commit spacing < ramp_samples (host must coalesce faster updates)")
    nd = np.asarray(commits[0].gains).shape[0]
    for c in commits:
        g = np.asarray(c.gains, dtype=float)
        if g.shape != (nd, n_src):
            raise ValueError("commit gain shape mismatch: %r vs (%d, %d)" % (g.shape, nd, n_src))
        if not np.all(np.isfinite(g)):
            raise ValueError("non-finite crosspoint gain")
    return frames, nd

def _commit_words(commits: Sequence[Commit]) -> list:
    return [quantize_gains(c.gains) for c in commits]

def _words_at(words: list, frames: list, f: int, ramp: int, instant: bool) -> np.ndarray:
    """Dense active gain-word matrix for INPUT frame f (all dsts, atomic)."""
    i = max(0, bisect_right(frames, f) - 1)
    if i <= 0 or instant or ramp <= 1:
        return words[i]
    k = f - frames[i] + 1
    if k >= ramp:
        return words[i]
    g0, g1 = words[i - 1], words[i]
    d = g1 - g0
    return g0 + (2 * d * k + ramp) // (2 * ramp)

def active_gain_words(commits: Sequence[Commit], f: int, ramp_samples: int,
                      stagger: bool = False, instant: bool = False) -> np.ndarray:
    """Public helper: active Q2.30 gain words at input frame f (for structural asserts).

    stagger=True applies the non_atomic_commit mutant (dst d commits at frame c + d%4).
    instant=True applies the no_crossfade mutant (raw table swap, no ramp).
    """
    n_src = np.asarray(commits[0].gains).shape[1]
    frames, nd = _check_commits(commits, n_src, 1 if instant else ramp_samples)
    words = _commit_words(commits)
    if not stagger:
        return _words_at(words, frames, f, ramp_samples, instant)
    out = np.empty((nd, n_src), dtype=np.int64)
    for r in range(4):
        sel = np.arange(nd) % 4 == r
        out[sel] = _words_at(words, frames, f - r, ramp_samples, instant)[sel]
    return out

def _frame_out(prod: np.ndarray, truncate: bool, narrow_acc: bool, missing_sat: bool):
    """Exact per-frame output stage on products (..., n_dst, n_src) -> (y, sat_flag) (..., n_dst).

    Shared by the per-frame loop and the chunked static-table batch so the two paths are
    bit-identical by construction. Accumulation is exact integer addition (contract bound).
    """
    if narrow_acc:
        p24 = (prod + (1 << (GAIN_FRAC - 1))) >> GAIN_FRAC   # round each product to Q1.23
        acc = np.zeros(prod.shape[:-1], dtype=np.int64)
        for s in range(prod.shape[-1]):                      # 24-bit saturating, ascending slots
            acc = np.clip(acc + p24[..., s], -DATA_MAX, DATA_MAX)
        y = acc
    else:
        pr = (prod >> PROD_SHIFT) if truncate else (prod + (1 << (PROD_SHIFT - 1))) >> PROD_SHIFT
        acc = pr.sum(axis=-1)                                # exact Q9.38 integer sum
        if np.any(acc > ACC_MAX) or np.any(acc < -ACC_MAX):
            raise AssertionError("accumulator overflow: contract bound proof violated")
        y = (acc >> OUT_SHIFT) if truncate else (acc + (1 << (OUT_SHIFT - 1))) >> OUT_SHIFT
    if missing_sat:
        y = ((y + (1 << DATA_FRAC)) % (1 << (DATA_FRAC + 1))) - (1 << DATA_FRAC)
        fl = np.zeros(y.shape, dtype=bool)                   # wrap-around: flag never raised
    else:
        fl = (y > DATA_MAX) | (y < -DATA_MAX)
        y = np.clip(y, -DATA_MAX, DATA_MAX)
    return y, fl

@dataclass
class CrossbarResult:
    y: np.ndarray                 # float64 normalized to full scale (y_q / 2^23), (frames, n_dst)
    sat_flag: np.ndarray          # per-output saturation flags, (frames, n_dst)
    y_q: Optional[np.ndarray] = None   # exact Q1.23 integers (bit-accurate only)
    latency: int = LATENCY

def crossbar_bit_accurate(x, commits: Sequence[Commit], ramp_samples: int = 96,
                          truncate: bool = False, narrow_acc: bool = False,
                          off_by_one_slot: bool = False, non_atomic_commit: bool = False,
                          no_crossfade: bool = False, missing_sat: bool = False,
                          wrong_q: bool = False) -> CrossbarResult:
    """Bit-accurate Q1.23 / Q2.30 / Q9.38 crosspoint datapath, atomic frame-boundary commit.

    x: (n_frames, n_src) float; quantized to Q1.23 exactly like the sibling golden models.
    Output frame f+1 = saturate(round(sum_s round(x_q[f,s]*g_q[f,d,s], 15), 15)); the
    accumulator is exact (contract L1 bound) so accumulation order is irrelevant.
    Mutants are the docs/11 Sec.3 governance set; see contract mutation_tests.
    """
    xq = quantize_signal(x)
    n, n_src = xq.shape
    ramp = 1 if no_crossfade else int(ramp_samples)
    frames, nd = _check_commits(commits, n_src, ramp)
    words = _commit_words(commits)
    yq = np.zeros((n, nd), dtype=np.int64)
    flags = np.zeros((n, nd), dtype=bool)
    xs = np.roll(xq, -1, axis=1) if off_by_one_slot else xq   # source s reads slot (s+1) mod N_SRC
    if len(commits) == 1 and not non_atomic_commit:
        # STATIC table: stateless + exact/order-independent => chunked batch == per-frame loop.
        gq = words[0] << 2 if wrong_q else words[0]
        chunk = 256
        for a in range(0, n - 1, chunk):
            b = min(a + chunk, n - 1)
            prod = xs[a:b, None, :] * gq[None, :, :]         # (ch, nd, ns), exact Q3.53
            y, fl = _frame_out(prod, truncate, narrow_acc, missing_sat)
            yq[a + 1:b + 1] = y
            flags[a + 1:b + 1] = fl
        return CrossbarResult(yq / 2.0 ** DATA_FRAC, flags, yq, LATENCY)
    for f in range(n):
        if non_atomic_commit:
            gq = np.empty((nd, n_src), dtype=np.int64)
            for r in range(4):
                sel = np.arange(nd) % 4 == r
                gq[sel] = _words_at(words, frames, f - r, ramp, no_crossfade)[sel]
        else:
            gq = _words_at(words, frames, f, ramp, no_crossfade)
        if wrong_q:
            gq = gq << 2                     # Q2.30 words misread as Q2.28 -> gain x4
        prod = gq * xs[f][None, :]           # exact Q3.53, |prod| < 2^54 (int64-safe)
        y, fl = _frame_out(prod, truncate, narrow_acc, missing_sat)
        if f + LATENCY < n:
            yq[f + LATENCY] = y
            flags[f + LATENCY] = fl
    return CrossbarResult(yq / 2.0 ** DATA_FRAC, flags, yq, LATENCY)

def crossbar_float64(x, commits: Sequence[Commit], ramp_samples: int = 96,
                     gain_source: str = "exact") -> CrossbarResult:
    """float64 intent model, identical structure/latency/commit/ramp semantics.

    gain_source='exact' -> total-residual reference (exact float endpoint gains, float-linear
    ramp); 'quant' -> the SAME per-frame Q2.30 words as the bit model, dequantized
    (arithmetic-only residual reference). Input is used AS GIVEN (feed the Q1.23-quantized
    signal for arithmetic isolation, per contract error_budget_derivation (6)).
    """
    x = np.asarray(x, dtype=float)
    n, n_src = x.shape
    frames, nd = _check_commits(commits, n_src, int(ramp_samples))
    y = np.zeros((n, nd)); flags = np.zeros((n, nd), dtype=bool)
    if gain_source == "quant":
        words = _commit_words(commits)
        for f in range(n):
            gq = _words_at(words, frames, f, int(ramp_samples), False)
            gf = dequantize_gains(gq)
            yy = gf @ x[f]
            fl = (yy > OUT_LIM) | (yy < -OUT_LIM)
            if f + LATENCY < n:
                y[f + LATENCY] = np.clip(yy, -OUT_LIM, OUT_LIM)
                flags[f + LATENCY] = fl
        return CrossbarResult(y, flags, None, LATENCY)
    ex = [np.asarray(c.gains, dtype=float) for c in commits]
    for f in range(n):
        i = max(0, bisect_right(frames, f) - 1)
        if i <= 0:
            gf = ex[i]
        else:
            k = f - frames[i] + 1
            if k >= ramp_samples:
                gf = ex[i]
            else:
                gf = ex[i - 1] + (ex[i] - ex[i - 1]) * (k / float(ramp_samples))
        yy = gf @ x[f]
        fl = (yy > OUT_LIM) | (yy < -OUT_LIM)
        if f + LATENCY < n:
            y[f + LATENCY] = np.clip(yy, -OUT_LIM, OUT_LIM)
            flags[f + LATENCY] = fl
    return CrossbarResult(y, flags, None, LATENCY)

# ---------------- TDM8 framing helpers (slot geometry, bit-exact packing) ----------------

def tdm8_slot(channel: int):
    """Global channel index -> (TDM8 line, slot). 8 slots/line, slot = channel % 8."""
    return channel // TDM8_SLOTS, channel % TDM8_SLOTS

def tdm8_pack(samples_q) -> np.ndarray:
    """Q1.23 integers -> 32-bit TDM8 slot words: 24-bit two's complement left-justified [31:8]."""
    q = np.asarray(samples_q, dtype=np.int64)
    if np.any(q > DATA_MAX) or np.any(q < -DATA_MAX):
        raise ValueError("sample outside Q1.23 range")
    return ((q & 0xFFFFFF) << (TDM8_SLOT_BITS - TDM8_AUDIO_BITS)).astype(np.int64)

def tdm8_unpack(words) -> np.ndarray:
    """32-bit TDM8 slot words -> Q1.23 integers (sign-extend the 24-bit field)."""
    w = np.asarray(words, dtype=np.int64)
    q = (w >> (TDM8_SLOT_BITS - TDM8_AUDIO_BITS)) & 0xFFFFFF
    q = np.where(q >= (1 << (TDM8_AUDIO_BITS - 1)), q - (1 << TDM8_AUDIO_BITS), q)
    return q.astype(np.int64)

def tdm8_bclk_hz(fs: int) -> int:
    return TDM8_FRAME_BITS * int(fs)

def check_slot_bijection(dst_of_slot) -> bool:
    """Each physical TX slot driven by exactly one dst (no collisions, no duplicates)."""
    d = np.asarray(dst_of_slot)
    return len(np.unique(d)) == len(d)

def validate_routes(gains, insert_pairs=()) -> None:
    """Pre-commit route validation (docs/01 routing constraints). Raises ValueError on:
    negative gains, gains above the Q2.30 range, and Insert Send -> own Insert Return
    (zero-delay digital feedback loop). insert_pairs: (send_dst_id, return_src_id) tuples.
    A rejected table is never partially applied (validation precedes shadow commit)."""
    g = np.asarray(gains, dtype=float)
    if g.ndim != 2:
        raise ValueError("route table must be (n_dst, n_src)")
    if not np.all(np.isfinite(g)):
        raise ValueError("non-finite crosspoint gain")
    if np.any(g < 0.0):
        raise ValueError("negative crosspoint gain (use mute=0; polarity is not a crossbar function)")
    if np.any(g > GAIN_MAX / 2.0 ** GAIN_FRAC):
        raise ValueError("crosspoint gain above Q2.30 range (+6.02 dB)")
    for send_dst, return_src in insert_pairs:
        if g[send_dst, return_src] != 0.0:
            raise ValueError("feedback-loop guard: Insert Send dst %d patched to own Insert Return src %d"
                             % (send_dst, return_src))

def accumulator_bound(k: int = FANIN_K_MAX) -> dict:
    """Worst-case |acc| in FS units for |x| <= FS, g <= g_max; must be < 512 (Q9.38 limit)."""
    g_max = GAIN_MAX / 2.0 ** GAIN_FRAC
    return {"k": k, "g_max": g_max, "acc_wc_fs": k * g_max * OUT_LIM,
            "limit_fs": 2.0 ** 9,
            "exact_order_independent": k * g_max * OUT_LIM < 2.0 ** 9}

def dbfs_rms(residual) -> float:
    """RMS in dBFS relative to a full-scale sine (AES17: 0 dBFS = FS sine RMS)."""
    r = np.asarray(residual, dtype=float)
    rms = math.sqrt(float(np.mean(r * r))) if r.size else 0.0
    return 20.0 * math.log10(max(rms, 1e-300) / (1.0 / math.sqrt(2.0)))

def lsb(x) -> np.ndarray:
    """Express a normalized residual in Q1.23 LSBs."""
    return np.asarray(x, dtype=float) * (2.0 ** DATA_FRAC)
