#!/usr/bin/env python3
"""
test_aes67_rtp_c_interop.py - C99 <-> Python RTP/L24 cross-check (M1).

Drives build/test_aes67_rtp_l24 (firmware/ch32h417/test_aes67_rtp_l24.c)
against tools/aes67_rtp_codec.py in both directions:
  1. C --emit-rtp-hex vectors must equal ref.rtp_encode byte-for-byte
     (10 named vectors incl. the repo rtp_48k_8ch_1ms / rtp_96k_4ch_0p5ms,
     seq/ts wrap maxima, M=1, PT 96..127, 12/48-sample ptime, 1..8 ch,
     and the PR #36 symmetric-clamp edges).
  2. Python-generated packets fed to C --decode-rtp-hex must decode to
     identical header fields and samples, re-encode to identical bytes
     (incl. the 0x800000 -> -8388608 -> 0x800001 clamp round-trip), and
     reject malformed packets with the same Aes67Error code suffix.

Usage:
    python3 tools/test_aes67_rtp_c_interop.py [--rebuild]
Builds build/test_aes67_rtp_l24 with the CI flags if missing (or --rebuild).
Prints "AES67_RTP_C_INTEROP: PASS" on success.
"""

import os
import struct
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import aes67_rtp_codec as ref

BIN = os.path.join(
    ROOT,
    "build",
    "test_aes67_rtp_l24.exe" if os.name == "nt" else "test_aes67_rtp_l24",
)
SRCS = [os.path.join(ROOT, "firmware", "ch32h417", f)
        for f in ("aes67_rtp_l24.c", "test_aes67_rtp_l24.c")]
GCC = ["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2"]

G4 = [1, -2, 8388607, -8388607]
E8 = [0, 8388607, -8388607, -8388608, 8388608, -8388609, 1, -2]

# (name, seq, ts, ssrc, ch, pt, marker, kind, frames) - mirrors VEC[] in
# firmware/ch32h417/test_aes67_rtp_l24.c. kind 0 = ramp(ch*frames),
# kind 1 = G4, kind 2 = E8.
VECTORS = [
    ("rtp_48k_8ch_1ms",   0x1234, 0x0001E240, 0xDEADBEEF, 8,  96, 0, 0, 48),
    ("rtp_96k_4ch_0p5ms", 0x0007, 0x00020000, 0xC0FFEE01, 4,  97, 0, 0, 48),
    ("rtp_golden_2ch",    0x1234, 0x0001E240, 0xDEADBEEF, 2,  96, 0, 1,  2),
    ("rtp_wrap_max",      0xFFFF, 0xFFFFFFFF, 0x00000001, 8,  96, 1, 0, 48),
    ("rtp_clamp_edges",   0x0000, 0x00000000, 0x12345678, 2,  96, 0, 2,  4),
    ("rtp_12spp_8ch",     0x1000, 0x00030000, 0xA5A5A5A5, 8,  96, 0, 0, 12),
    ("rtp_1ch_48",        0xFFFE, 0xFFFFFF00, 0x0BADC0DE, 1, 127, 0, 0, 48),
    ("rtp_3ch_12",        0x0005, 0x00123456, 0x76543210, 3, 100, 1, 0, 12),
    ("rtp_5ch_48",        0x7FFF, 0x80000000, 0xFFFFFFFF, 5, 110, 0, 0, 48),
    ("rtp_2pkt_2ch",      0x0009, 0x000001E0, 0x00000002, 2,  96, 0, 0, 48),
]


def ramp(n):
    return [((i * 37) % 2001) - 1000 for i in range(n)]


def vec_samples(kind, ch, frames):
    if kind == 1:
        return list(G4)
    if kind == 2:
        return list(E8)
    return ramp(ch * frames)


def build():
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    subprocess.run(GCC + SRCS + ["-o", BIN], check=True, cwd=ROOT)


def run(args, inp=None):
    return subprocess.run([BIN] + args, input=inp, capture_output=True,
                          text=True, check=True, cwd=ROOT).stdout


def check_encode():
    out = run(["--emit-rtp-hex"])
    got = {}
    for line in out.strip().splitlines():
        name, hx = line.split()
        got[name] = hx.lower()
    assert set(got) == {v[0] for v in VECTORS}, "vector name set mismatch"
    for name, seq, ts, ssrc, ch, pt, m, kind, frames in VECTORS:
        expect = ref.rtp_encode(seq, ts, ssrc, vec_samples(kind, ch, frames),
                                ch, payload_type=pt, marker=m)
        assert got[name] == expect.hex(), "encode mismatch: " + name
    print("  C encode -> Python: %d vectors byte-for-byte: ok" % len(VECTORS))


def raw_wire(seq, ts, ssrc, pt, marker, u24s):
    """Manual wire assembly: allows unclamped 0x800000 (-8388608)."""
    head = bytes((0x80, (marker << 7) | pt)) + struct.pack(">HII", seq, ts, ssrc)
    pay = b"".join(bytes(((u >> 16) & 255, (u >> 8) & 255, u & 255))
                   for u in u24s)
    return head + pay


def decode_cases():
    cases = []
    for name, seq, ts, ssrc, ch, pt, m, kind, frames in VECTORS:
        cases.append((ch, ref.rtp_encode(seq, ts, ssrc,
                                         vec_samples(kind, ch, frames),
                                         ch, payload_type=pt, marker=m)))
    # Full two's-complement wire values the encoder itself never emits.
    cases.append((2, raw_wire(0x2222, 0x33333333, 0x44444444, 96, 0,
                              [0x800000, 0x7FFFFF, 0x000000, 0xFFFFFF])))
    cases.append((1, raw_wire(0, 0, 1, 127, 1,
                              [0x800000, 0x800001, 0x7FFFFF])))
    # Deterministic LCG sweep: every channel count, both ptimes, random
    # samples across the full L24 range, random PT/marker/seq/ts/ssrc.
    state = [0x12345678]

    def lcg():
        state[0] = (1103515245 * state[0] + 12345) & 0x7FFFFFFF
        return state[0]

    for ch in range(1, 9):
        for spp in (12, 48):
            n = ch * spp
            samples = [(lcg() % 16777216) - 8388608 for _ in range(n)]
            cases.append((ch, ref.rtp_encode(lcg() & 0xFFFF,
                                             lcg() & 0xFFFFFFFF,
                                             lcg() & 0xFFFFFFFF, samples, ch,
                                             payload_type=96 + (lcg() % 32),
                                             marker=lcg() & 1)))
    # Malformed matrix: error-code parity with ref.rtp_decode.
    g = ref.rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF, G4, 2)
    p8 = ref.rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF, ramp(384), 8)
    cases += [
        (2, g[:11]), (2, g[:0]),
        (2, b"\x40" + g[1:]), (2, b"\xC0" + g[1:]), (2, b"\x00" + g[1:]),
        (2, b"\x81" + g[1:]), (2, b"\xA0" + g[1:]), (2, b"\x90" + g[1:]),
        (2, g[:12]), (2, g + b"\x00"), (2, g + b"\x00\x00\x00"),
        (8, p8[:11]), (8, p8[:12]), (8, p8[:1163]), (8, p8 + b"\x00"),
        (3, p8[:12 + 8]),
        (2, b""),
    ]
    return cases


def check_decode():
    cases = decode_cases()
    inp = "".join("%d %s\n" % (ch, raw.hex()) for ch, raw in cases)
    out = run(["--decode-rtp-hex"], inp)
    lines = out.strip().splitlines()
    assert len(lines) == len(cases), \
        "line count %d != %d" % (len(lines), len(cases))
    nerr = 0
    for (ch, raw), line in zip(cases, lines):
        tok = line.split()
        try:
            d = ref.rtp_decode(raw, ch)
        except ref.Aes67Error as e:
            assert tok == ["ERR", e.code[len("ERR_"):]], \
                "error parity: %r vs %s" % (tok, e.code)
            nerr += 1
            continue
        assert tok[0] == "OK", line
        seq, ts, ssrc, pt, marker, frames, ns = (int(x) for x in tok[1:8])
        samples = [int(x) for x in tok[8:8 + ns]]
        rehex = tok[8 + ns]
        assert (seq, ts, ssrc, pt, marker, frames) == \
            (d["seq"], d["timestamp"], d["ssrc"], d["payload_type"],
             d["marker"], d["frames"]), "header parity: " + line
        assert ns == len(d["samples"]) and samples == d["samples"], \
            "sample parity"
        expect_re = ref.rtp_encode(d["seq"], d["timestamp"], d["ssrc"],
                                   d["samples"], ch,
                                   payload_type=d["payload_type"],
                                   marker=d["marker"])
        assert rehex.lower() == expect_re.hex(), "re-encode parity"
    print("  Python -> C decode: %d packets (%d malformed) "
          "fields/samples/re-encode/error parity: ok" % (len(cases), nerr))


def main():
    if "--rebuild" in sys.argv or not os.path.isfile(BIN):
        build()
    assert "AES67_RTP_L24_TEST: PASS" in run([])
    check_encode()
    check_decode()
    print("AES67_RTP_C_INTEROP: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
