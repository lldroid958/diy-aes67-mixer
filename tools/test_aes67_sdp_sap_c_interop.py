#!/usr/bin/env python3
"""
test_aes67_sdp_sap_c_interop.py - C99 <-> Python SAP/SDP cross-check (M1).

Drives build/test_aes67_sdp_sap (firmware/ch32h417/test_aes67_sdp_sap.c)
against tools/aes67_rtp_codec.py in both directions:
  1. C --emit-sap-hex vectors must equal ref.sap_encode/ref.sdp_encode
     byte-for-byte (48k/1ms/8ch, 96k/0.5ms/4ch, 10-ch MTU boundary at both
     rates, 1-ch minimum, sendonly/recvonly/sendrecv, non-zero PTP domain &
     mediaclk offset, and a delete reusing the announce CRC-16/CCITT-FALSE
     hash).
  2. Python-generated packets fed to C --decode-sap-hex must decode to
     identical header/SDP fields and re-encode to identical canonical SDP
     bytes (incl. LF-only line endings, reordered lines after v=0, ignored
     unknown a= attributes, lowercase GM ids, and o=-only / never-parsed
     delete payloads), and reject malformed packets with the same
     Aes67Error code suffix (IPv6 A=1, R/E/C flags, auth_len, MIME, >10 ch
     MTU violation, invalid rate/ptime combos, bad clock-domain/rtpmap).

Usage:
    python3 tools/test_aes67_sdp_sap_c_interop.py [--rebuild]
Builds build/test_aes67_sdp_sap with the CI flags if missing (or --rebuild).
Prints "AES67_SDP_SAP_C_INTEROP: PASS" on success.
"""

import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import aes67_rtp_codec as ref

BIN = os.path.join(
    ROOT,
    "build",
    "test_aes67_sdp_sap.exe" if os.name == "nt" else "test_aes67_sdp_sap",
)
SRCS = [os.path.join(ROOT, "firmware", "ch32h417", f)
        for f in ("aes67_sdp_sap.c", "test_aes67_sdp_sap.c")]
GCC = ["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2"]

# Mirrors SAP_VEC[] in firmware/ch32h417/test_aes67_sdp_sap.c. The delete
# entry repeats the 48k announce SDP, so sap_hash() reproduces the announce
# hash (RFC 2974: deletes MUST reuse it).
VECTORS = [
    ("sap_announce_48k", ref.SAP_ANNOUNCE, {
        "sess_id": 12345, "sess_version": 1, "origin_ip": "192.168.1.10",
        "name": "DIY-Mixer A", "mcast_ip": "239.69.0.1", "ttl": 32,
        "port": 5004, "payload_type": 96, "sample_rate": 48000,
        "ptime_us": 1000, "channels": 8, "ptp_domain": 0,
        "gm_id": "00-1D-C1-FF-FE-12-34-56", "mediaclk_offset": 0,
        "direction": "sendonly"}),
    ("sap_announce_96k", ref.SAP_ANNOUNCE, {
        "sess_id": 0xFFFFFFFFFFFFFFFF, "sess_version": 2,
        "origin_ip": "192.168.1.11", "name": "DIY-Mixer B 96k",
        "mcast_ip": "239.69.0.2", "ttl": 16, "port": 5006,
        "payload_type": 97, "sample_rate": 96000, "ptime_us": 500,
        "channels": 4, "ptp_domain": 4,
        "gm_id": "00-1D-C1-FF-FE-AB-CD-EF", "mediaclk_offset": 96000,
        "direction": "recvonly"}),
    ("sap_announce_10ch", ref.SAP_ANNOUNCE, {
        "sess_id": 777, "sess_version": 3, "origin_ip": "192.168.1.12",
        "name": "DIY-Mixer 10ch", "mcast_ip": "239.69.0.3", "ttl": 32,
        "port": 5008, "payload_type": 98, "sample_rate": 48000,
        "ptime_us": 1000, "channels": 10, "ptp_domain": 0,
        "gm_id": "00-1D-C1-FF-FE-12-34-56", "mediaclk_offset": 0,
        "direction": "sendonly"}),
    ("sap_announce_10ch_96k", ref.SAP_ANNOUNCE, {
        "sess_id": 778, "sess_version": 1, "origin_ip": "192.168.1.15",
        "name": "DIY-Mixer 10ch 96k", "mcast_ip": "239.69.0.6", "ttl": 32,
        "port": 5014, "payload_type": 101, "sample_rate": 96000,
        "ptime_us": 500, "channels": 10, "ptp_domain": 4,
        "gm_id": "00-1D-C1-FF-FE-AB-CD-EF", "mediaclk_offset": 48000,
        "direction": "sendonly"}),
    ("sap_announce_1ch", ref.SAP_ANNOUNCE, {
        "sess_id": 42, "sess_version": 7, "origin_ip": "192.168.1.13",
        "name": "DIY-Mixer 1ch", "mcast_ip": "239.69.0.4", "ttl": 16,
        "port": 5010, "payload_type": 99, "sample_rate": 96000,
        "ptime_us": 500, "channels": 1, "ptp_domain": 4,
        "gm_id": "00-1D-C1-FF-FE-AB-CD-EF", "mediaclk_offset": 96000,
        "direction": "recvonly"}),
    ("sap_announce_sendrecv", ref.SAP_ANNOUNCE, {
        "sess_id": 99, "sess_version": 1, "origin_ip": "192.168.1.14",
        "name": "DIY-Mixer SR", "mcast_ip": "239.69.0.5", "ttl": 8,
        "port": 5012, "payload_type": 100, "sample_rate": 48000,
        "ptime_us": 1000, "channels": 2, "ptp_domain": 127,
        "gm_id": "00-1D-C1-FF-FE-12-34-56", "mediaclk_offset": 0xFFFFFFFF,
        "direction": "sendrecv"}),
    ("sap_delete_48k", ref.SAP_DELETE, {
        "sess_id": 12345, "sess_version": 1, "origin_ip": "192.168.1.10",
        "name": "DIY-Mixer A", "mcast_ip": "239.69.0.1", "ttl": 32,
        "port": 5004, "payload_type": 96, "sample_rate": 48000,
        "ptime_us": 1000, "channels": 8, "ptp_domain": 0,
        "gm_id": "00-1D-C1-FF-FE-12-34-56", "mediaclk_offset": 0,
        "direction": "sendonly"}),
]


def vec_packet(msg_type, fields):
    sdp = ref.sdp_encode(fields)
    return ref.sap_encode(msg_type, ref.sap_hash(sdp), fields["origin_ip"],
                          sdp)


def build():
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    subprocess.run(GCC + SRCS + ["-o", BIN], check=True, cwd=ROOT)


def run(args, inp=None):
    return subprocess.run([BIN] + args, input=inp, capture_output=True,
                          text=True, check=True, cwd=ROOT).stdout


def check_encode():
    out = run(["--emit-sap-hex"])
    got = {}
    for line in out.strip().splitlines():
        name, hx = line.split()
        got[name] = hx.lower()
    assert set(got) == {v[0] for v in VECTORS}, "vector name set mismatch"
    for name, msg_type, fields in VECTORS:
        expect = vec_packet(msg_type, fields)
        assert got[name] == expect.hex(), "encode mismatch: " + name
    # The delete must carry the announce CRC-16/CCITT-FALSE hash.
    ann = bytes.fromhex(got["sap_announce_48k"])
    dele = bytes.fromhex(got["sap_delete_48k"])
    assert ann[2:4] == dele[2:4] == b"\xbd\x76", "delete hash reuse"
    print("  C encode -> Python: %d vectors byte-for-byte: ok" % len(VECTORS))


def sdp48():
    return ref.sdp_encode(VECTORS[0][2])


def sdp96():
    return ref.sdp_encode(VECTORS[1][2])


def announce(sdp, origin="192.168.1.10"):
    return ref.sap_encode(ref.SAP_ANNOUNCE, ref.sap_hash(sdp48()), origin,
                          sdp)


def mutate(sdp, old, new):
    assert old in sdp, "mutation target missing: %r" % old
    return sdp.replace(old, new)


def drop_line(sdp, prefix):
    lines = sdp.split(b"\r\n")
    out = [ln for ln in lines if not ln.startswith(prefix)]
    assert len(out) == len(lines) - 1, "drop_line: " + repr(prefix)
    return b"\r\n".join(out)


def decode_cases():
    cases = []
    # All emit vectors, both directions.
    for _, msg_type, fields in VECTORS:
        cases.append(vec_packet(msg_type, fields))
    g48, g96 = sdp48(), sdp96()
    h48 = ref.sap_hash(g48)

    # LF-only line endings (parser liberal, re-encode canonical CRLF).
    cases.append(announce(g48.replace(b"\r\n", b"\n")))
    # Reordered SDP lines after v=0 (reverse everything below v=0).
    lines = g48.split(b"\r\n")[:-1]
    cases.append(announce(b"\r\n".join([lines[0]] + lines[:0:-1]) + b"\r\n"))
    # Ignored unknown a= attributes (a=source-filter and a vendor line).
    cases.append(announce(mutate(
        g48, b"t=0 0\r\n",
        b"t=0 0\r\na=source-filter:incl IN IP4 192.168.1.10\r\n"
        b"a=x-vendor:whatever\r\n")))
    # LF-only + reorder + unknown attributes combined on the 96k profile.
    l96 = g96.replace(b"\r\n", b"\n").split(b"\n")[:-1]
    reorder = [l96[0]] + l96[:0:-1]
    reorder.insert(3, b"a=source-filter:incl IN IP4 192.168.1.11")
    cases.append(ref.sap_encode(ref.SAP_ANNOUNCE, ref.sap_hash(g96),
                                "192.168.1.11", b"\n".join(reorder) + b"\n"))
    # Lowercase GM id parses to the same struct; re-encode is uppercase.
    cases.append(announce(mutate(g48, b"00-1D-C1-FF-FE-12-34-56",
                                 b"00-1d-c1-ff-fe-12-34-56")))
    # Delete with o=-only payload (RFC 2974 identity match, never parsed).
    cases.append(ref.sap_encode(ref.SAP_DELETE, h48, "192.168.1.10",
                                b"o=- 12345 1 IN IP4 192.168.1.10\r\n"))
    # Delete payload is never SDP-parsed: even garbage is accepted.
    cases.append(ref.sap_encode(ref.SAP_DELETE, h48, "192.168.1.10",
                                b"not sdp at all\r\n"))
    # Valid profile boundaries: 1 ch @ 48k, ttl/port/PT/domain maxima,
    # sess id/version 0, 31-char name, lowest multicast address.
    b = dict(VECTORS[0][2])
    b.update({"sess_id": 0, "sess_version": 0, "channels": 1, "ttl": 255,
              "port": 65535, "payload_type": 127, "ptp_domain": 255,
              "mcast_ip": "224.0.0.1", "name": "X" * 31,
              "mediaclk_offset": 0, "direction": "sendrecv"})
    cases.append(vec_packet(ref.SAP_ANNOUNCE, b))

    # --- malformed SAP wire header / framing ---
    g = announce(g48)
    cases += [
        b"", g[:7], g[:8], g[:20], g[:23], g[:24],
        b"\x40" + g[1:],            # V=2
        b"\x00" + g[1:],            # V=0
        b"\x30" + g[1:],            # A=1 IPv6
        b"\x31" + g[1:],            # A=1 + C=1 (addr type wins)
        b"\x28" + g[1:],            # R=1
        b"\x2c" + g[1:],            # delete + R=1 (flags still rejected)
        b"\x22" + g[1:],            # E=1
        b"\x21" + g[1:],            # C=1 zlib
        g[:1] + b"\x01" + g[2:],    # auth_len = 1
        g[:1] + b"\xff" + g[2:],    # auth_len = 255
        g[:8] + b"x" + g[9:],       # MIME corruption
        g[:23] + b"x" + g[24:],     # MIME missing NUL terminator
    ]

    # --- malformed SDP inside a well-formed SAP announce ---
    cases += [
        announce(drop_line(g48, b"a=ts-refclk:")),
        announce(drop_line(g48, b"a=mediaclk:")),
        announce(drop_line(g48, b"a=clock-domain:")),
        announce(drop_line(g48, b"a=sendonly")),
        announce(mutate(g48, b"v=0", b"v=1")),
        announce(drop_line(g48, b"v=0")),
        announce(mutate(g48, b"239.69.0.1", b"239.69.0.999")),
        announce(mutate(g48, b"239.69.0.1", b"239.69.0.01")),
        announce(mutate(g48, b"239.69.0.1", b"192.168.1.5")),
        announce(mutate(g48, b"239.69.0.1", b"224.0.0.01")),
        announce(mutate(g48, b"/32", b"/0")),
        announce(mutate(g48, b"/32", b"/256")),
        announce(mutate(g48, b"c=IN IP4", b"c=IN IP6")),
        announce(mutate(g48, b"m=audio 5004", b"m=audio 0")),
        announce(mutate(g48, b"m=audio 5004", b"m=audio 70000")),
        announce(mutate(g48, b"RTP/AVP 96", b"RTP/AVP 95")),
        announce(mutate(g48, b"RTP/AVP 96", b"RTP/AVP 128")),
        announce(mutate(g48, b"L24/48000/8", b"L16/48000/8")),
        announce(mutate(g48, b"L24/48000/8", b"L24/44100/8")),
        announce(mutate(g48, b"L24/48000/8", b"L24/48000/0")),
        announce(mutate(g48, b"L24/48000/8", b"L24/48000/33")),
        announce(mutate(g48, b"L24/48000/8", b"L24/48000/11")),  # MTU
        announce(mutate(g48, b"L24/48000/8", b"L24/48000/32")),  # MTU
        announce(mutate(g48, b"a=rtpmap:96", b"a=rtpmap:97")),   # PT mismatch
        announce(mutate(g48, b"a=ptime:1", b"a=ptime:2")),
        announce(mutate(g48, b"a=ptime:1", b"a=ptime:0.5")),     # 48k combo
        announce(mutate(g96, b"a=ptime:0.5", b"a=ptime:1")),     # 96k combo
        announce(mutate(g48, b"PTPv2 0", b"PTPv2 256")),
        announce(mutate(g48, b"-34-56:0", b"-34-56:1")),         # domain mismatch
        announce(mutate(g48, b"00-1D-C1-FF-FE-12-34-56", b"00-1D-C1")),
        announce(mutate(g48, b"direct=0", b"direct=4294967296")),
        announce(g48 + b"m=audio 5006 RTP/AVP 96\r\n"),          # duplicate m=
        announce(g48 + b"a=sendonly\r\n"),                       # duplicate dir
        announce(mutate(g48, b"s=DIY", b"s=DI\tY")),
        announce(mutate(g48, b"s=DIY-Mixer A", b"s=")),
        announce(mutate(g48, b"s=DIY-Mixer A", b"s=" + b"X" * 32)),
        announce(mutate(g48, b"t=0 0", b"t=0 1")),
        announce(g48 + b"x=unknown\r\n"),
        announce(g48 + b"\r\n"),                                 # blank line
        announce(g48[:-2] + b"\xff\r\n"),                        # non-ASCII
        announce(mutate(g48, b"o=- 12345", b"o=- 18446744073709551616")),
        announce(mutate(g48, b"o=- ", b"o=seventeenchars123 ")),
        announce(g48[:g48.index(b"c=") + 12]),                   # mid-IP cut
    ]
    return cases


def check_decode():
    cases = decode_cases()
    inp = "".join(raw.hex() + "\n" for raw in cases)
    out = run(["--decode-sap-hex"], inp)
    lines = out.strip().splitlines()
    assert len(lines) == len(cases), \
        "line count %d != %d" % (len(lines), len(cases))
    nerr = 0
    for raw, line in zip(cases, lines):
        tok = line.split()
        try:
            d = ref.sap_decode(raw)
            if d["msg_type"] == ref.SAP_DELETE:
                assert tok == ["OK_DEL", str(d["msg_id_hash"]),
                               d["origin_ip"]], "delete parity: " + line
                continue
            p = ref.sdp_parse(d["sdp"])
        except ref.Aes67Error as e:
            assert tok == ["ERR", e.code[len("ERR_"):]], \
                "error parity: %r vs %s" % (tok, e.code)
            nerr += 1
            continue
        assert tok[0] == "OK_ANN", line
        assert len(tok) == 19, "OK_ANN token count: " + line
        assert tok[1] == str(d["msg_id_hash"]), "hash parity: " + line
        assert tok[2] == d["origin_ip"], "SAP origin parity: " + line
        assert tok[3] == str(p["sess_id"]), "sess_id parity: " + line
        assert tok[4] == str(p["sess_version"]), "sess_version parity: " + line
        assert tok[5] == ref._ip4_str(p["origin_ip"]), "SDP origin parity"
        assert tok[6] == ref._ip4_str(p["mcast_ip"]), "mcast parity"
        assert [int(x) for x in tok[7:14]] == \
            [p["ttl"], p["port"], p["payload_type"], p["sample_rate"],
             p["ptime_us"], p["channels"], p["ptp_domain"]], \
            "numeric field parity: " + line
        assert tok[14] == p["gm_id"], "gm_id parity: " + line
        assert int(tok[15]) == p["mediaclk_offset"], "mediaclk parity"
        assert tok[16] == p["direction"], "direction parity: " + line
        assert bytes.fromhex(tok[17]) == p["name"].encode("ascii"), \
            "name parity: " + line
        assert tok[18].lower() == ref.sdp_encode(p).hex(), \
            "canonical re-encode parity: " + line
    print("  Python -> C decode: %d packets (%d malformed) "
          "fields/re-encode/error parity: ok" % (len(cases), nerr))


def main():
    if "--rebuild" in sys.argv or not os.path.isfile(BIN):
        build()
    assert "TEST_AES67_SDP_SAP: PASS" in run([])
    check_encode()
    check_decode()
    print("AES67_SDP_SAP_C_INTEROP: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
