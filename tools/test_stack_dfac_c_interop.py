#!/usr/bin/env python3
"""
test_stack_dfac_c_interop.py - C99 <-> Python 0xDFAC cross-check (GAP-05).

Drives build/test_stack_dfac (firmware/ch32h417/test_stack_dfac.c) against
tools/dfac_codec.py in both directions:
  1. C --emit-hex vectors must equal ref.encode byte-for-byte (17 named
     vectors: all 7 message types, CRC on/off, REQ_ACK/IS_RETRY/SAFE_FALLBACK
     combinations, seq/epoch 0 and 0xFFFFFFFF, GAIN_MIN_X10/GAIN_MAX_X10,
     i16/i32 extremes, broadcast dst, and a zero-length payload).
  2. Python-generated frames fed to C --decode-hex must decode to identical
     header fields and payload, re-encode to identical bytes, and reject
     malformed frames with the same STATUS code name (short header, bad
     magic/version/type/flags, length mismatch, plen > cap, trailing bytes,
     corrupted CRC-16, truncated payload).

Usage:
    python3 tools/test_stack_dfac_c_interop.py [--rebuild]
Builds build/test_stack_dfac with the CI flags if missing (or --rebuild).
Prints "STACK_DFAC_C_INTEROP: PASS" on success.
"""

import os
import struct
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import dfac_codec as ref

BIN = os.path.join(
    ROOT,
    "build",
    "test_stack_dfac.exe" if os.name == "nt" else "test_stack_dfac",
)
SRCS = [os.path.join(ROOT, "firmware", "ch32h417", f)
        for f in ("stack_dfac.c", "test_stack_dfac.c")]
GCC = ["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2"]

# (name, type, flags, seq, src, dst, payload) - mirrors VEC[] in
# firmware/ch32h417/test_stack_dfac.c.
VECTORS = [
    ("hb_master_crc", ref.MSG_HEARTBEAT, ref.FLAG_CRC16, 1, 1, 2,
     ref.pack_heartbeat(0, 1, 42, 7)),
    ("hb_worker_nocrc", ref.MSG_HEARTBEAT, 0, 0, 2, 0xFF,
     ref.pack_heartbeat(1, 0, 0, 0)),
    ("hb_fallback_retry", ref.MSG_HEARTBEAT,
     ref.FLAG_REQ_ACK | ref.FLAG_IS_RETRY | ref.FLAG_SAFE_FALLBACK |
     ref.FLAG_CRC16, 0xFFFFFFFF, 3, 1,
     ref.pack_heartbeat(1, 2, 0xFFFFFFFF, 0xFFFFFFFF)),
    ("hb_reqack_nocrc", ref.MSG_HEARTBEAT, ref.FLAG_REQ_ACK, 2, 1, 2,
     ref.pack_heartbeat(0, 3, 1, 0xFFFFFFFF)),
    ("param_set_crc", ref.MSG_PARAM_SET, ref.FLAG_REQ_ACK | ref.FLAG_CRC16,
     0x12345678, 1, 2, ref.pack_param(0x1234, 5, -123456)),
    ("param_sync_nocrc", ref.MSG_PARAM_SYNC, ref.FLAG_REQ_ACK, 0, 1, 0xFF,
     ref.pack_param(0xFFFF, 7, 2147483647)),
    ("param_set_retry_min", ref.MSG_PARAM_SET,
     ref.FLAG_REQ_ACK | ref.FLAG_IS_RETRY | ref.FLAG_CRC16,
     0xFFFFFFFF, 4, 2, ref.pack_param(0, 0, -2147483648)),
    ("scene_golden_crc", ref.MSG_SCENE_RELAY,
     ref.FLAG_REQ_ACK | ref.FLAG_CRC16, 101, 1, 2,
     ref.pack_scene(3, 1, 0, 0, 10, 7)),
    ("scene_gain_min_nocrc", ref.MSG_SCENE_RELAY, ref.FLAG_REQ_ACK, 0, 1, 2,
     ref.pack_scene(0, 0, 0, 2, ref.GAIN_MIN_X10, 0)),
    ("scene_gain_max_crc", ref.MSG_SCENE_RELAY,
     ref.FLAG_REQ_ACK | ref.FLAG_IS_RETRY | ref.FLAG_CRC16,
     0xFFFFFFFF, 7, 0xFF,
     ref.pack_scene(15, 1, 0, 1, ref.GAIN_MAX_X10, 0xFFFFFFFF)),
    ("scene_interlock_req", ref.MSG_SCENE_RELAY,
     ref.FLAG_REQ_ACK | ref.FLAG_SAFE_FALLBACK | ref.FLAG_CRC16,
     0xFFFFFFFE, 2, 3, ref.pack_scene(5, 1, 1, 2, 0, 1)),
    ("meter_crc", ref.MSG_METER_TELEM, ref.FLAG_CRC16, 0x12345678, 2, 1,
     ref.pack_meter(9, 1, -235, -120, 7)),
    ("meter_nocrc_extremes", ref.MSG_METER_TELEM, ref.FLAG_SAFE_FALLBACK,
     0xFFFFFFFF, 2, 0xFF, ref.pack_meter(15, 0xFF, -32768, 32767, 0xFFFF)),
    ("ack_golden_crc", ref.MSG_ACK, ref.FLAG_CRC16, 5, 2, 1,
     ref.pack_ack(101, 0, ref.MSG_SCENE_RELAY)),
    ("nack_interlock_nocrc", ref.MSG_NACK, ref.FLAG_IS_RETRY, 0, 2, 1,
     ref.pack_ack(0xFFFFFFFF, 15, ref.MSG_SCENE_RELAY)),
    ("ack_retry_crc", ref.MSG_ACK,
     ref.FLAG_REQ_ACK | ref.FLAG_IS_RETRY | ref.FLAG_CRC16,
     0xFFFFFFFF, 3, 4, ref.pack_ack(0, 13, ref.MSG_PARAM_SET)),
    ("ack_empty_nocrc", ref.MSG_ACK, 0, 7, 2, 1, b""),
]


def build():
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    subprocess.run(GCC + SRCS + ["-o", BIN], check=True, cwd=ROOT)


def run(args, inp=None):
    return subprocess.run([BIN] + args, input=inp, capture_output=True,
                          text=True, check=True, cwd=ROOT).stdout


def check_encode():
    out = run(["--emit-hex"])
    got = {}
    for line in out.strip().splitlines():
        name, hx = line.split()
        got[name] = hx.lower()
    assert set(got) == {v[0] for v in VECTORS}, "vector name set mismatch"
    for name, t, flags, seq, src, dst, pl in VECTORS:
        expect = ref.encode(t, flags, seq, src, dst, pl)
        assert got[name] == expect.hex(), "encode mismatch: " + name
    print("  C encode -> Python: %d vectors byte-for-byte: ok" % len(VECTORS))


def lcg_payload(t, lcg):
    """Random but structurally valid payload for message type t."""
    if t == ref.MSG_HEARTBEAT:
        return ref.pack_heartbeat(lcg() & 1, lcg() & 3, lcg(), lcg())
    if t in (ref.MSG_PARAM_SET, ref.MSG_PARAM_SYNC):
        return ref.pack_param(lcg() & 0xFFFF, lcg() & 0xFF,
                              lcg() - 0x80000000)
    if t == ref.MSG_SCENE_RELAY:
        return ref.pack_scene(lcg() % 16, lcg() & 1, lcg() & 1, lcg() % 3,
                              (lcg() % (ref.GAIN_MAX_X10 - ref.GAIN_MIN_X10
                                        + 1)) + ref.GAIN_MIN_X10, lcg())
    if t == ref.MSG_METER_TELEM:
        return ref.pack_meter(lcg() % 16, lcg() & 0xFF,
                              (lcg() & 0xFFFF) - 0x8000,
                              (lcg() & 0xFFFF) - 0x8000, lcg() & 0xFFFF)
    return ref.pack_ack(lcg(), lcg() % 22, lcg() & 7)


def decode_cases():
    cases = [ref.encode(t, flags, seq, src, dst, pl)
             for _n, t, flags, seq, src, dst, pl in VECTORS]
    # Every message type with CRC on and off (codec self-test payloads).
    payloads = {
        ref.MSG_HEARTBEAT: ref.pack_heartbeat(0, 1, 42, 7),
        ref.MSG_PARAM_SET: ref.pack_param(0x1234, 5, -123456),
        ref.MSG_PARAM_SYNC: ref.pack_param(0x1234, 5, -123456),
        ref.MSG_SCENE_RELAY: ref.pack_scene(3, 1, 0, 0, 10, 7),
        ref.MSG_METER_TELEM: ref.pack_meter(9, 1, -235, -120, 7),
        ref.MSG_ACK: ref.pack_ack(101, 0, ref.MSG_SCENE_RELAY),
        ref.MSG_NACK: ref.pack_ack(101, 15, ref.MSG_SCENE_RELAY),
    }
    for t, pl in payloads.items():
        for flags in (ref.FLAG_REQ_ACK, ref.FLAG_REQ_ACK | ref.FLAG_CRC16):
            cases.append(ref.encode(t, flags, 0x12345678, 1, 2, pl))
    # Deterministic LCG sweep: all 7 types x 16 frames, random low-nibble
    # flags (CRC on/off), seq/src/dst and payload fields; every 8th frame
    # carries a zero-length payload (decode accepts plen == 0).
    state = [0x12345678]

    def lcg():
        state[0] = (1103515245 * state[0] + 12345) & 0x7FFFFFFF
        return state[0]

    for t in range(ref.MSG_HEARTBEAT, ref.MSG_NACK + 1):
        for i in range(16):
            pl = b"" if i % 8 == 7 else lcg_payload(t, lcg)
            cases.append(ref.encode(t, lcg() & 0x0F, lcg(),
                                    lcg() & 0xFF, lcg() & 0xFF, pl))
    # Malformed matrix: error-code parity with ref.decode.
    g = bytes.fromhex("DFAC1309000000650102000A03010000000A00000007F7E6")
    gn = ref.encode(ref.MSG_SCENE_RELAY, ref.FLAG_REQ_ACK, 101, 1, 2,
                    ref.pack_scene(3, 1, 0, 0, 10, 7))
    cases += [
        g[:11], g[:0], b"",                     # short header / empty
        b"\x00" + g[1:], b"\xDF\xAD" + g[2:],   # bad magic
        b"\xDF\xAC\x23" + g[3:],                # version 2
        b"\xDF\xAC\x03" + g[3:],                # version 0
        b"\xDF\xAC\x1F" + g[3:],                # type 15 reserved
        b"\xDF\xAC\x17" + g[3:],                # type 7 reserved
        b"\xDF\xAC\x13\x80" + g[4:],            # reserved flag bit 7
        b"\xDF\xAC\x13\x10" + g[4:],            # reserved flag bit 4
        b"\xDF\xAC\x13\xF9" + g[4:],            # all reserved bits
        g[:10] + struct.pack(">H", 11) + g[12:],   # plen mismatch
        g[:10] + struct.pack(">H", 9) + g[12:],    # plen mismatch (short)
        g[:10] + struct.pack(">H", 0xFFFF) + g[12:],  # plen > cap
        g[:10] + struct.pack(">H", 65) + g[12:],   # plen = cap + 1
        g[:23],                                 # truncated CRC trailer
        g[:22],                                 # payload cut mid-field
        g[:12],                                 # header only, plen = 10
        g + b"\x00",                            # trailing byte
        g + b"\x00\x00\x00",                    # trailing bytes
        g[:-1] + bytes([g[-1] ^ 0x01]),         # CRC corrupt (low bit)
        g[:23] + bytes([g[23] ^ 0x80]),         # CRC corrupt (high bit)
        gn[:21],                                # no-CRC frame truncated
        gn + b"\x00",                           # no-CRC trailing byte
    ]
    return cases


def check_decode():
    cases = decode_cases()
    inp = "".join(raw.hex() + "\n" for raw in cases)
    out = run(["--decode-hex"], inp)
    lines = out.strip().splitlines()
    assert len(lines) == len(cases), \
        "line count %d != %d" % (len(lines), len(cases))
    nerr = 0
    for raw, line in zip(cases, lines):
        tok = line.split()
        try:
            d = ref.decode(raw)
        except ref.DfacError as e:
            assert tok == ["ERR", e.code], \
                "error parity: %r vs %s" % (tok, e.code)
            nerr += 1
            continue
        assert tok[0] == "OK", line
        t, flags, seq, src, dst, plen, crc_present = (int(x) for x in tok[1:8])
        payload_hex, rehex = tok[8], tok[9]
        assert (t, flags, seq, src, dst, plen, crc_present) == \
            (d["type"], d["flags"], d["seq"], d["src"], d["dst"],
             d["payload_len"], int(d["crc_present"])), "header parity: " + line
        payload = b"" if payload_hex == "-" else bytes.fromhex(payload_hex)
        assert payload == d["payload"], "payload parity: " + line
        expect_re = ref.encode(d["type"], d["flags"], d["seq"], d["src"],
                               d["dst"], d["payload"])
        assert rehex.lower() == expect_re.hex(), "re-encode parity: " + line
    print("  Python -> C decode: %d frames (%d malformed) "
          "header/payload/re-encode/error parity: ok" % (len(cases), nerr))


def main():
    if "--rebuild" in sys.argv or not os.path.isfile(BIN):
        build()
    assert "TEST_STACK_DFAC: PASS" in run([])
    check_encode()
    check_decode()
    print("STACK_DFAC_C_INTEROP: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
