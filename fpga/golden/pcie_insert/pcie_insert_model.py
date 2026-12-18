"""PCIe Gen2 x1 insert wrapper golden models for pcie_insert_wrapper (Phase 0 Tier-2, GAP-11).

Tier-2 intent oracle (float64) + bit-accurate fixed-point model. NO RTL here.
Numeric spec per fpga/golden/contracts/pcie_insert_wrapper.yaml (single source of truth):
  data Q1.23 (24-bit signed, packed left-justified [31:8] in 32-bit PCIe DMA words),
  watchdog fade coefficient Q2.30 (a_q in [0, 2^30]; wet gain = 2^30 - a_q EXACT complement),
  product Q1.23 x Q2.30 -> Q3.53 exact, round-to-nearest -> Q9.38 per-product site,
  accumulator Q9.38 (48-bit signed == DSP48E1 P width, exact 2-term sum, |acc| < 2^39),
  SINGLE output rounding site Q9.38 -> Q1.23 (round-to-nearest, ties toward +inf),
  symmetric saturation with sat_flag (RX word-formation clamp + defensive output clamp).

Behavior (docs/14, params/fpga_and_latency.yaml pcie_gtp_stream):
  32x32 @ 96 kHz (+ 48 kHz compatibility, identical sample-index semantics), 8-sample DMA
  blocks, EXACT 20-sample wet latency paced against a 20-sample BRAM dry-align line, host
  return deadline window L - B = 12 samples (125 us @ 96k). On a missed deadline the watchdog
  crossfades to the delayed dry signal over 4 samples (holding the last good wet sample),
  and crossfades back to wet over 4 samples at the first on-time block after the outage.

Unity is STRUCTURAL: a_q == 0 / 2^30 makes the mix an exact wire, and because the complementary
gains sum EXACTLY to 2^30, a unity host (wet == dry at the mixer) stays bit-exact x_q[n-20]
through the healthy bypass and the TO_WET recovery fade.

The datapath is an exact wire in steady state (WET/DRY) and only the few crossfade samples
perform arithmetic, so steady regions are evaluated with vectorized gathers (bit-identical to
the per-sample mix by the structural unity proofs) and fade samples use the explicit integer
mix. Mutants (docs/11 Sec.3): off_by_one_channel, truncate, dry_align_off_by_one, no_crossfade,
missing_sat, wrong_q, deadline_off_by_one_block. The Tier-2 suite must catch all.
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional
import numpy as np

try:
    import yaml
except ImportError as e:
    raise SystemExit("Missing dependency: python3 -m pip install 'pyyaml>=6.0' 'numpy>=1.24'") from e

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "pcie_insert_wrapper.yaml"

def _load_contract():
    if not CONTRACT_PATH.exists():
        raise SystemExit("Contract not found: %s (run from repo root)" % CONTRACT_PATH)
    with open(CONTRACT_PATH) as fh:
        return yaml.safe_load(fh)

_C = _load_contract()
DATA_FRAC = 23
ACC_FRAC = 38
PROD_SHIFT = int(_C["numerics"]["product_shift"])
OUT_SHIFT = int(_C["numerics"]["output_shift"])
FADE_FRAC = PROD_SHIFT + ACC_FRAC - DATA_FRAC
assert FADE_FRAC == 30 and PROD_SHIFT == DATA_FRAC + FADE_FRAC - ACC_FRAC
assert OUT_SHIFT == ACC_FRAC - DATA_FRAC
DATA_MAX = (1 << DATA_FRAC) - 1
UNITY_Q = 1 << FADE_FRAC
ACC_MAX = (1 << (ACC_FRAC + 9)) - 1
OUT_LIM = DATA_MAX / 2.0 ** DATA_FRAC
N_CH = int(_C["interface"]["channels_in"])
assert int(_C["interface"]["channels_out"]) == N_CH
B = int(_C["interface"]["dma_block_samples"])
L = int(_C["interface"]["latency_samples"])
DRY_L = int(_C["interface"]["dry_align_delay_samples"])
R = int(_C["control"]["watchdog_crossfade_samples"])
HOST_LAT_NOM = int(_C["control"]["host_latency_nominal_samples"])
DEADLINE_SAMPLES = L - B
assert DRY_L == L, "dry line must delay-match the wet latency (0-sample comb offset)"
assert R <= B, "watchdog fade must fit inside one DMA block window (no mid-fade flapping)"
assert DEADLINE_SAMPLES == int(_C["control"]["deadline_window_samples"])
assert UNITY_Q == int(_C["numerics"]["fade_word_unity"])
RATES = tuple(int(v) for v in _C["interface"]["sample_rates_hz"])
RING_SLOTS = int(_C["pcie_geometry"]["ring_slots"])
WORD_BITS = int(_C["interface"]["dma_word_bits"])
AUDIO_BITS = DATA_FRAC + 1
WORD_SHIFT = WORD_BITS - AUDIO_BITS

WET, TO_DRY, DRY, TO_WET = 0, 1, 2, 3

def round_nearest(prod: int, shift: int) -> int:
    """Round-to-nearest, ties toward +infinity: floor(prod/2^shift + 1/2). Exact int."""
    return (prod + (1 << (shift - 1))) >> shift

def div_round_nearest(num: int, den: int) -> int:
    """Round-to-nearest integer division, ties toward +infinity (den > 0). Exact int."""
    return (2 * num + den) // (2 * den)

def ramp_word(a0: int, a1: int, k: int, ramp: int) -> int:
    """Linear fade-word crossfade step k in [1, ramp]; k == ramp returns a1 EXACTLY."""
    return a0 + div_round_nearest((a1 - a0) * k, ramp)

def quantize_signal(x) -> np.ndarray:
    """float -> Q1.23 integers, round-to-nearest ties+inf, symmetric clamp (interface quant)."""
    x = np.asarray(x, dtype=float)
    q = np.floor(x * 2.0 ** DATA_FRAC + 0.5).astype(np.int64)
    return np.clip(q, -DATA_MAX, DATA_MAX)

def quantize_words_with_flag(x, missing_sat: bool = False):
    """Host float return -> Q1.23 DMA words + per-word clamp flag (RX word formation)."""
    x = np.asarray(x, dtype=float)
    q = np.floor(x * 2.0 ** DATA_FRAC + 0.5).astype(np.int64)
    fl = (q > DATA_MAX) | (q < -DATA_MAX)
    if missing_sat:
        q = ((q + (1 << DATA_FRAC)) % (1 << (DATA_FRAC + 1))) - (1 << DATA_FRAC)
        fl = np.zeros(q.shape, dtype=bool)
    else:
        q = np.clip(q, -DATA_MAX, DATA_MAX)
    return q, fl

def dma_pack(samples_q) -> np.ndarray:
    """Q1.23 integers -> 32-bit DMA words: 24-bit two's complement left-justified [31:8]."""
    q = np.asarray(samples_q, dtype=np.int64)
    if np.any(q > DATA_MAX) or np.any(q < -DATA_MAX):
        raise ValueError("sample outside Q1.23 range")
    return ((q & 0xFFFFFF) << WORD_SHIFT).astype(np.int64)

def dma_unpack(words) -> np.ndarray:
    """32-bit DMA words -> Q1.23 integers (sign-extend the 24-bit field)."""
    w = np.asarray(words, dtype=np.int64)
    q = (w >> WORD_SHIFT) & 0xFFFFFF
    q = np.where(q >= (1 << (AUDIO_BITS - 1)), q - (1 << AUDIO_BITS), q)
    return q.astype(np.int64)

def playout_start(block: int) -> int:
    """First output sample index of DMA block b: 8b + 20 (exact paced playout)."""
    return block * B + L

def completion(block: int) -> int:
    """Sample boundary at which DMA block b is fully accumulated: 8b + 8."""
    return block * B + B

def is_on_time(block: int, arrival) -> bool:
    """On-time iff words land strictly before first consumption (arr < 8b+20)."""
    return arrival is not None and int(arrival) < playout_start(block)

def fade_step_bound_lsb(ramp: int = R) -> int:
    """Worst-case per-sample output step (LSB) during a full-range fade, anti-phase DC."""
    da = (UNITY_Q + ramp - 1) // ramp
    return int(math.ceil(2 * DATA_MAX * da / UNITY_Q)) + 2

def accumulator_bound() -> dict:
    """Worst-case |acc| in FS units for the 2-term convex mix; must be < 512 (Q9.38 limit)."""
    wc = 2.0 * OUT_LIM
    return {"acc_wc_fs": wc, "limit_fs": 2.0 ** 9,
            "exact_order_independent": wc < 2.0 ** 9,
            "output_clamp_reachable_in_range": False}

def dbfs_rms(residual) -> float:
    """RMS in dBFS relative to a full-scale sine (AES17: 0 dBFS = FS sine RMS)."""
    r = np.asarray(residual, dtype=float)
    rms = math.sqrt(float(np.mean(r * r))) if r.size else 0.0
    return 20.0 * math.log10(max(rms, 1e-300) / (1.0 / math.sqrt(2.0)))

def lsb(x) -> np.ndarray:
    """Express a normalized residual in Q1.23 LSBs."""
    return np.asarray(x, dtype=float) * (2.0 ** DATA_FRAC)

def _pace(n: int, arr: dict, *, deadline_slack: int = 0, no_crossfade: bool = False):
    """Watchdog fade schedule for n output samples -> (a_q, a_exact, state, misses, recov)."""
    a_q = np.zeros(n, dtype=np.int64)
    a_ex = np.zeros(n, dtype=float)
    state = np.zeros(n, dtype=np.int8)
    st = WET; k = 0; a_start = 0; a_cur = 0; af_start = 0.0; af_cur = 0.0
    misses = []; recov = []
    for i in range(n):
        if i >= L and (i - L) % B == 0:
            b = (i - L) // B
            ok = is_on_time(b, arr.get(b)) if deadline_slack == 0 else (
                arr.get(b) is not None and int(arr[b]) < i + deadline_slack)
            assert st in (WET, DRY), "R <= B invariant violated: fade active at a playout boundary"
            if not ok:
                misses.append((b, i))
                if st == WET:
                    if no_crossfade:
                        st = DRY; a_cur = UNITY_Q; af_cur = 1.0
                    else:
                        a_start = a_cur; af_start = af_cur; st = TO_DRY; k = 0
            else:
                if st == DRY:
                    recov.append((b, i))
                    if no_crossfade:
                        st = WET; a_cur = 0; af_cur = 0.0
                    else:
                        a_start = a_cur; af_start = af_cur; st = TO_WET; k = 0
        if st == TO_DRY:
            k += 1
            a_cur = ramp_word(a_start, UNITY_Q, k, R)
            af_cur = af_start + (1.0 - af_start) * (k / R)
            if k >= R: st = DRY
        elif st == TO_WET:
            k += 1
            a_cur = ramp_word(a_start, 0, k, R)
            af_cur = af_start * (1.0 - k / R)
            if k >= R: st = WET
        elif st == WET:
            a_cur = 0; af_cur = 0.0
        else:
            a_cur = UNITY_Q; af_cur = 1.0
        a_q[i] = a_cur; a_ex[i] = af_cur; state[i] = st
    return a_q, a_ex, state, misses, recov

def _prepare(x, host_fn, arrivals, host_latency: int, missing_sat: bool):
    """Quantize input, run the host per 8-sample block, form RX words, build arrival schedule."""
    xq = quantize_signal(x)
    if xq.ndim != 2 or xq.shape[1] != N_CH:
        raise ValueError("x must be (n_samples, %d)" % N_CH)
    n = len(xq)
    nb = (n + B - 1) // B
    rxw = np.zeros((nb, B, N_CH), dtype=np.int64)
    rxf = np.zeros((nb, B, N_CH), dtype=bool)
    for b in range(nb):
        blk = np.zeros((B, N_CH), dtype=float)
        v = min(B, n - b * B)
        blk[:v] = xq[b * B:b * B + v] / 2.0 ** DATA_FRAC
        ret = blk if host_fn is None else np.asarray(host_fn(blk, b), dtype=float)
        if ret.shape != (B, N_CH):
            raise ValueError("host_fn must return (%d, %d)" % (B, N_CH))
        q, fl = quantize_words_with_flag(ret, missing_sat)
        rxw[b] = q; rxf[b] = fl
    arr = {}
    for b in range(nb):
        a = b * B + B + host_latency
        if arrivals is not None and b in arrivals:
            a = arrivals[b]
        if a is not None:
            a = int(a)
            if a < completion(b):
                raise ValueError("non-causal arrival for block %d (before block completion)" % b)
        arr[b] = a
    return xq, rxw, rxf, arr

def _gather(xq, rxw, rxf, state, dl, off_by_one_channel):
    """Vectorized wet/dry word gather + hold fill (data path is an exact wire in steady state)."""
    n = len(xq)
    ii = np.arange(n)
    live = ((state == WET) | (state == TO_WET)) & (ii >= L)
    bidx = (ii - L) // B; jidx = (ii - L) % B
    wet = np.zeros((n, N_CH), dtype=np.int64)
    wetf = np.zeros((n, N_CH), dtype=bool)
    wet[live] = rxw[bidx[live], jidx[live]]
    wetf[live] = rxf[bidx[live], jidx[live]]
    if off_by_one_channel:
        wet[live] = np.roll(wet[live], -1, axis=1)
        wetf[live] = np.roll(wetf[live], -1, axis=1)
    prev = np.concatenate(([WET], state[:-1]))
    starts = np.where((state == TO_DRY) & (prev == WET))[0]
    live_idx = np.where(live)[0]
    for s in starts:
        hv = wet[s - 1] if s - 1 >= L else np.zeros(N_CH, dtype=np.int64)
        nxt = live_idx[live_idx > s]
        e = int(nxt[0]) if len(nxt) else n
        wet[s:e] = hv; wetf[s:e] = False
    dry = np.zeros((n, N_CH), dtype=np.int64)
    if n > dl:
        dry[dl:] = xq[:n - dl]
    return wet, wetf, dry

@dataclass
class InsertResult:
    y: np.ndarray
    sat_flag: np.ndarray
    a_q: np.ndarray
    state: np.ndarray
    misses: list = field(default_factory=list)
    recoveries: list = field(default_factory=list)
    late_blocks: list = field(default_factory=list)
    rx_sat_events: int = 0
    y_q: Optional[np.ndarray] = None
    latency: int = L

def pcie_insert_bit_accurate(x, host_fn: Optional[Callable] = None, arrivals: Optional[dict] = None,
                             *, fs: int = 96000, host_latency_samples: int = HOST_LAT_NOM,
                             truncate: bool = False, off_by_one_channel: bool = False,
                             dry_align_off_by_one: bool = False, no_crossfade: bool = False,
                             missing_sat: bool = False, wrong_q: bool = False,
                             deadline_off_by_one_block: bool = False) -> InsertResult:
    """Bit-accurate Q1.23 / Q2.30 / Q9.38 insert wrapper, exact 20-sample paced latency."""
    if int(fs) not in RATES:
        raise ValueError("fs must be one of %r" % (RATES,))
    xq, rxw, rxf, arr = _prepare(x, host_fn, arrivals, host_latency_samples, missing_sat)
    n = len(xq)
    dl = L - 1 if dry_align_off_by_one else L
    a_q, _a_ex, state, misses, recov = _pace(
        n, arr, deadline_slack=(B if deadline_off_by_one_block else 0), no_crossfade=no_crossfade)
    wet, wetf, dry = _gather(xq, rxw, rxf, state, dl, off_by_one_channel)
    ii = np.arange(n)
    yq = np.zeros((n, N_CH), dtype=np.int64)
    flags = np.zeros((n, N_CH), dtype=bool)
    if not wrong_q:
        ws = (a_q == 0) & (ii >= L)          # WET steady: exact wire y = wet
        ds = (a_q == UNITY_Q)                # DRY steady: exact wire y = dry
        yq[ws] = wet[ws]; yq[ds] = dry[ds]
        flags[ws] = wetf[ws]                 # RX clamp flag of the consumed wet word
        fidx = np.where((a_q > 0) & (a_q < UNITY_Q))[0]
    else:
        fidx = np.where(ii >= L)[0]          # wrong_q breaks the DRY wire shortcut: full mix
    for i in fidx:
        a = int(a_q[i]); gd = (a << 2) if wrong_q else a; gw = UNITY_Q - gd
        w = wet[i]; d = dry[i]
        pw = w * gw; pd = d * gd             # exact Q3.53, |prod| < 2^55 (int64-safe)
        if truncate:
            acc = (pw >> PROD_SHIFT) + (pd >> PROD_SHIFT)
            y = acc >> OUT_SHIFT
        else:
            acc = ((pw + (1 << (PROD_SHIFT - 1))) >> PROD_SHIFT) \
                + ((pd + (1 << (PROD_SHIFT - 1))) >> PROD_SHIFT)
            y = (acc + (1 << (OUT_SHIFT - 1))) >> OUT_SHIFT
        if np.any(acc > ACC_MAX) or np.any(acc < -ACC_MAX):
            raise AssertionError("accumulator overflow: contract bound proof violated")
        fl = (y > DATA_MAX) | (y < -DATA_MAX) | (wetf[i] & (a < UNITY_Q))
        yq[i] = np.clip(y, -DATA_MAX, DATA_MAX); flags[i] = fl
    late = sorted(b for b, a in arr.items() if a is not None and a >= playout_start(b))
    return InsertResult(yq / 2.0 ** DATA_FRAC, flags, a_q, state, misses, recov, late,
                        int(rxf.sum()), yq, L)

def pcie_insert_float64(x, host_fn: Optional[Callable] = None, arrivals: Optional[dict] = None,
                        *, fs: int = 96000, host_latency_samples: int = HOST_LAT_NOM,
                        gain_source: str = "exact") -> InsertResult:
    """float64 intent model, identical structure/latency/pacing/watchdog semantics."""
    if int(fs) not in RATES:
        raise ValueError("fs must be one of %r" % (RATES,))
    xq, rxw, rxf, arr = _prepare(x, host_fn, arrivals, host_latency_samples, False)
    n = len(xq)
    a_q, a_ex, state, misses, recov = _pace(n, arr)
    wet_q, wetf, dry_q = _gather(xq, rxw, rxf, state, L, False)
    wet = wet_q / 2.0 ** DATA_FRAC
    dry = dry_q / 2.0 ** DATA_FRAC
    ii = np.arange(n)
    y = np.zeros((n, N_CH), dtype=float)
    flags = np.zeros((n, N_CH), dtype=bool)
    ws = (a_q == 0) & (ii >= L)
    ds = (a_q == UNITY_Q)
    y[ws] = wet[ws]; y[ds] = dry[ds]
    flags[ws] = wetf[ws]
    fidx = np.where((a_q > 0) & (a_q < UNITY_Q))[0]
    for i in fidx:
        a = (int(a_q[i]) / UNITY_Q) if gain_source == "quant" else float(a_ex[i])
        yy = (1.0 - a) * wet[i] + a * dry[i]
        fl = (np.abs(yy) > OUT_LIM) | (wetf[i] & (a < 1.0))
        y[i] = np.clip(yy, -OUT_LIM, OUT_LIM); flags[i] = fl
    late = sorted(b for b, a in arr.items() if a is not None and a >= playout_start(b))
    return InsertResult(y, flags, a_q, state, misses, recov, late, int(rxf.sum()), None, L)
