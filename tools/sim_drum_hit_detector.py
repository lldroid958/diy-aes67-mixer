#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# sim_drum_hit_detector.py -- GAP-15 item 4 (ECO-003 S2.2): slope-based vs
#   peak-scan drum hit detection. Pure Python 3 + numpy, deterministic seeded
#   synthetic signals at 48 kHz and 96 kHz, no external WAV files.
#
# Signals: sharp kick (60 Hz damped sine + click transient), snare (180 Hz body
#   + bandpassed noise burst), double-stroke flams at 35 ms / 15 ms spacing
#   (2nd stroke -3 dB), and low-level cymbal/stage bleed (negative test).
#
# Method (controls the onset front-end to isolate the ECO-003 latency lever):
#   All three detectors share ONE causal peak-envelope onset gate (fast-attack /
#   slow-release leaky-max follower, rising crossing of ENV_GATE). They differ
#   ONLY in lookahead L:
#     slope      : L = 0     -- causal envelope-derivative-gated onset trigger
#                             (d(env)/dt > 0 at the rising gate crossing),
#                             minimal latency; amplitude = |x| at decision
#                             (early, biased low).
#     scan_0.5ms : L = 0.5 ms -- decision at crossing+L, event backdated to the
#                             window argmax, amplitude = window peak.
#     scan_1.2ms : L = 1.2 ms -- ECO-003 upper bound; best amplitude accuracy.
#   "Latency" = DECISION latency: first sample index at which the algorithm can
#   emit the hit, minus the ground-truth onset index (NOT the backdated event
#   timestamp peak-scan can additionally report). Because the front-end is
#   shared, latency ordering slope <= scan_0.5ms <= scan_1.2ms is structural.
#
# Honest shared limitation surfaced: a slow-release envelope onset gate misses
#   superimposed attacks -- the flam 2nd stroke rides on the 1st stroke's decay
#   (no new gate crossing), so all three miss it (missed=2 at moderate bleed).
#   Catching it needs a derivative re-arm that also re-triggers on the kick/snare
#   body; that trade-off is the RTL/host topology decision GAP-15 item 4 defers.
#   Refractory (10 ms) sits between the kick body half-period (~8.3 ms) and the
#   15 ms flam; envelope release (60 ms) suppresses body-ripple re-crossings.
#
# Self-test: deterministic repeatability + latency ordering + non-negative
#   causal latency. Prints DRUM_HIT_DETECTOR: PASS.
# -----------------------------------------------------------------------------
from __future__ import annotations

import argparse
import math
import sys

import numpy as np

FS_LIST = (48000, 96000)
DURATION_S = 1.0
SEED_BASE = 20261222
BLEED_LEVELS_DB = (None, -40.0, -28.0, -20.0, -14.0)

ENV_GATE = 0.12          # peak-envelope onset gate (hits normalized ~1.0)
ENV_RELEASE_MS = 60.0    # leaky-max release: holds through body, no ripple re-cross
REFRACTORY_MS = 10.0     # post-decision holdoff (>8.3 ms kick body, <15 ms flam)
MATCH_POST_MS = 6.0      # causal truth->detection window [onset, onset+6 ms]
REF_PEAK_WIN_MS = 5.0    # clean-signal window for ground-truth peak amplitude

# (kind, onset_seconds, gain). Flams: 35 ms pair 0.500/0.535, 15 ms 0.700/0.715.
HITS = (
    ("kick",  0.100, 1.00),
    ("snare", 0.300, 0.90),
    ("snare", 0.500, 0.90),
    ("snare", 0.535, 0.63),
    ("snare", 0.700, 0.90),
    ("snare", 0.715, 0.63),
)


def _bp_noise(rng, n, fs, lo_hz, hi_hz):
    x = rng.standard_normal(n)
    spec = np.fft.rfft(x)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs)
    spec[(freqs < lo_hz) | (freqs > hi_hz)] = 0.0
    y = np.fft.irfft(spec, n=n)
    peak = float(np.max(np.abs(y)))
    return y / peak if peak > 0.0 else y


def _attack_decay(n, fs, attack_s, tau_s):
    t = np.arange(n, dtype=np.float64) / fs
    env = np.exp(-t / tau_s)
    if attack_s > 0.0:
        env *= np.clip(t / attack_s, 0.0, 1.0)
    return env


def _kick(rng, fs):
    n = int(round(0.30 * fs))
    click = _bp_noise(rng, n, fs, 400.0, 0.45 * fs) * _attack_decay(n, fs, 1e-4, 4e-4)
    t = np.arange(n, dtype=np.float64) / fs
    body = np.sin(2.0 * np.pi * 60.0 * t) * _attack_decay(n, fs, 5e-4, 0.080)
    x = click + 0.7 * body
    return x / float(np.max(np.abs(x)))


def _snare(rng, fs):
    n = int(round(0.25 * fs))
    noise = _bp_noise(rng, n, fs, 150.0, 8000.0) * _attack_decay(n, fs, 1.5e-4, 0.040)
    t = np.arange(n, dtype=np.float64) / fs
    body = np.sin(2.0 * np.pi * 180.0 * t) * _attack_decay(n, fs, 4e-4, 0.060)
    x = noise + 0.5 * body
    return x / float(np.max(np.abs(x)))


def _bleed(rng, fs, level_db):
    n = int(round(DURATION_S * fs))
    x = _bp_noise(rng, n, fs, 3000.0, min(16000.0, 0.49 * fs))
    t = np.arange(n, dtype=np.float64) / fs
    phase = float(rng.uniform(0.0, 2.0 * np.pi))
    swell = 0.55 + 0.45 * np.sin(2.0 * np.pi * 0.7 * t + phase)
    return x * swell * (10.0 ** (level_db / 20.0))


def build_signals(fs, bleed_db, seed):
    """Return (mix, clean, bleed, onset_indices, clean_ref_peaks). Deterministic."""
    n = int(round(DURATION_S * fs))
    rng = np.random.default_rng(seed)
    clean = np.zeros(n, dtype=np.float64)
    onsets = []
    for kind, t_s, gain in HITS:
        comp = _kick(rng, fs) if kind == "kick" else _snare(rng, fs)
        o = int(round(t_s * fs))
        onsets.append(o)
        m = min(len(comp), n - o)
        clean[o:o + m] += gain * comp[:m]
    bleed = _bleed(rng, fs, bleed_db) if bleed_db is not None else np.zeros(n)
    mix = clean + bleed
    w = int(round(REF_PEAK_WIN_MS * 1e-3 * fs))
    ref_peaks = [float(np.max(np.abs(clean[o:o + w]))) for o in onsets]
    return mix, clean, bleed, onsets, ref_peaks


def _peak_envelope(rect, fs, release_ms):
    """Causal fast-attack / slow-release leaky-max follower (vectorized).

    env[n] = max_{k<=n} rect[k] * decay**(n-k), decay = exp(-1/(release*fs)).
    Computed exactly via log-domain running max: with lam = 1/(release*fs),
    env[n] = exp( cummax(log(rect)+k*lam)[n] - n*lam ).
    Note: float64 exp() overflows if k*lam > ~700 (i.e. audio > ~40 s at 60 ms
    release); for longer captures use a sequential sample-by-sample loop.
    """
    lam = 1.0 / (release_ms * 1e-3 * fs)
    k = np.arange(len(rect), dtype=np.float64)
    a = np.log(np.maximum(rect, 1e-12)) + k * lam
    return np.exp(np.maximum.accumulate(a) - k * lam)


def _onset_crossings(x, fs):
    env = _peak_envelope(np.abs(x), fs, ENV_RELEASE_MS)
    return np.flatnonzero((env[1:] > ENV_GATE) & (env[:-1] <= ENV_GATE)) + 1


def detect_slope(x, fs):
    """Zero-lookahead causal onset (envelope-derivative-gated rising crossing)."""
    rect = np.abs(x)
    refr = int(round(REFRACTORY_MS * 1e-3 * fs))
    out, last = [], -(10 ** 9)
    for c in _onset_crossings(x, fs):
        c = int(c)
        if c - last >= refr:           # rising crossing => d(env)/dt > 0 here
            out.append((c, c, float(rect[c])))
            last = c
    return out


def detect_peak_scan(x, fs, lookahead_ms):
    """Onset-gated forward peak scan: decision at crossing+L, event at argmax."""
    rect = np.abs(x)
    L = max(1, int(round(lookahead_ms * 1e-3 * fs)))
    refr = int(round(REFRACTORY_MS * 1e-3 * fs))
    out, last = [], -(10 ** 9)
    n = len(rect)
    for c in _onset_crossings(x, fs):
        c = int(c)
        dec = min(c + L, n - 1)
        if dec - last < refr:
            continue
        seg = rect[c:dec + 1]
        k = int(np.argmax(seg))
        out.append((dec, c + k, float(seg[k])))
        last = dec
    return out


DETECTORS = (
    ("slope", detect_slope),
    ("scan_0.5ms", lambda x, fs: detect_peak_scan(x, fs, 0.5)),
    ("scan_1.2ms", lambda x, fs: detect_peak_scan(x, fs, 1.2)),
)


def evaluate(dets, onsets, ref_peaks, fs):
    """Causal onset-locked matching: first unused detection in [onset, onset+6ms]."""
    post = int(round(MATCH_POST_MS * 1e-3 * fs))
    used = set()
    lats, amp_errs = [], []
    missed = 0
    for o, rp in zip(onsets, ref_peaks):
        pick = None
        for i, (dec, _evt, _amp) in enumerate(dets):
            if i in used:
                continue
            if o <= dec <= o + post:
                pick = i
                break
        if pick is None:
            missed += 1
        else:
            used.add(pick)
            dec, _evt, amp = dets[pick]
            lats.append(dec - o)
            amp_errs.append(20.0 * math.log10(max(amp, 1e-12) / max(rp, 1e-12)))
    return {
        "lat_samp": float(np.mean(lats)) if lats else float("nan"),
        "lat_ms": (float(np.mean(lats)) / fs * 1000.0) if lats else float("nan"),
        "amp_db": float(np.mean(amp_errs)) if amp_errs else float("nan"),
        "missed": missed,
        "dup": len(dets) - len(used),
        "n": len(onsets),
        "lats": lats,
    }


def _seed_for(fs, bleed_db):
    bi = 0 if bleed_db is None else int(round(-bleed_db))
    return SEED_BASE + fs + 1000 * bi


def self_test():
    ok = True
    for fs in FS_LIST:
        seed = _seed_for(fs, -28.0)
        a = build_signals(fs, -28.0, seed)
        b = build_signals(fs, -28.0, seed)
        if not (np.array_equal(a[0], b[0]) and np.array_equal(a[2], b[2])):
            print(f"FAIL: non-deterministic signals @ {fs}")
            ok = False
        means = {}
        for name, fn in DETECTORS:
            d1, d2 = fn(a[0], fs), fn(b[0], fs)
            if d1 != d2:
                print(f"FAIL: non-deterministic detector {name} @ {fs}")
                ok = False
            ev = evaluate(d1, a[3], a[4], fs)
            means[name] = ev["lat_ms"]
            if any(l < 0 for l in ev["lats"]):
                print(f"FAIL: negative causal decision latency {name} @ {fs}")
                ok = False
            if ev["missed"] == ev["n"]:
                print(f"FAIL: detector {name} matched no hits @ {fs}")
                ok = False
        if not (means["slope"] <= means["scan_0.5ms"] + 1e-9
                and means["scan_0.5ms"] <= means["scan_1.2ms"] + 1e-9):
            print(f"FAIL: latency ordering violated @ {fs}: {means}")
            ok = False
        print(f"  self-test {fs} Hz mean decision latency (ms): "
              + ", ".join(f"{k}={v:.4f}" for k, v in means.items()))
    if ok:
        print("DRUM_HIT_DETECTOR: PASS")
        return 0
    print("DRUM_HIT_DETECTOR: FAIL")
    return 1


def run_table():
    print("GAP-15 item 4 -- drum hit detector comparison (decision latency)")
    print(f"  gate={ENV_GATE} release={ENV_RELEASE_MS} ms refractory={REFRACTORY_MS} ms "
          f"match=[onset,+{MATCH_POST_MS} ms] seed_base={SEED_BASE}")
    print(f"  ground-truth hits: {len(HITS)} (kick, snare, flam35 x2, flam15 x2); "
          "false = detections on bleed-only per 1.0 s")
    hdr = (f"{'fs_Hz':>7} {'bleed_dB':>8} {'detector':>11} "
           f"{'lat_ms':>8} {'lat_samp':>9} {'amp_dB':>8} "
           f"{'missed':>7} {'dup':>4} {'false/s':>7}")
    print(hdr)
    print("-" * len(hdr))
    for fs in FS_LIST:
        for bleed_db in BLEED_LEVELS_DB:
            seed = _seed_for(fs, bleed_db)
            mix, _clean, bleed, onsets, ref_peaks = build_signals(fs, bleed_db, seed)
            bstr = "clean" if bleed_db is None else f"{bleed_db:.0f}"
            for name, fn in DETECTORS:
                ev = evaluate(fn(mix, fs), onsets, ref_peaks, fs)
                false_n = len(fn(bleed, fs)) if bleed_db is not None else 0
                lat_ms = f"{ev['lat_ms']:.4f}" if ev["lats"] else "--"
                lat_s = f"{ev['lat_samp']:.1f}" if ev["lats"] else "--"
                amp = f"{ev['amp_db']:.2f}" if ev["lats"] else "--"
                print(f"{fs:>7} {bstr:>8} {name:>11} {lat_ms:>8} {lat_s:>9} "
                      f"{amp:>8} {ev['missed']:>4}/{ev['n']:<2} {ev['dup']:>4} {false_n:>7}")
    print("\nNotes:")
    print("  * latency = decision latency (when the hit can be emitted), not the")
    print("    backdated event timestamp peak-scan can additionally report.")
    print("  * amp_dB = 20*log10(amplitude known at decision / clean local peak);")
    print("    slope fires at onset so its amplitude-at-decision is biased low;")
    print("    longer lookahead captures the true peak (amplitude accuracy lever).")
    print("  * shared onset front-end isolates the lookahead variable: ordering")
    print("    slope <= scan_0.5ms <= scan_1.2ms is structural (~0 / 0.5 / 1.2 ms).")
    print("  * missed=2: superimposed flam 2nd strokes (no new envelope crossing);")
    print("    dup = unmatched extra detections on hits; false/s = bleed-only.")
    return 0


def main(argv=None):
    global SEED_BASE
    ap = argparse.ArgumentParser(description="GAP-15 drum hit detector benchmark")
    ap.add_argument("--self-test", action="store_true",
                    help="deterministic repeatability + latency ordering checks")
    ap.add_argument("--seed", type=int, default=SEED_BASE,
                    help="base RNG seed (default %(default)s)")
    args = ap.parse_args(argv)
    SEED_BASE = args.seed
    if args.self_test:
        return self_test()
    return run_table()


if __name__ == "__main__":
    sys.exit(main())
