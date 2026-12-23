#!/usr/bin/env python3
"""
aes67_rtp_codec.py - AES67 RTP/L24 + SAP/SDP + PTPv2 wire codec (M1 bench tool).

Standard-library Python 3 mirror of firmware/ch32h417/aes67_sdp_sap.h/.c
(SAP/SDP is byte-for-byte compatible; shared golden vectors are asserted in
both the C host test and --self-test here) plus byte-exact RTP/L24 and
IEEE 1588-2008 (PTPv2) Sync / Follow_Up / Delay_Req / Delay_Resp codecs for
M1 endpoint interop and cocotb/Icarus packet vectors.

RTP/L24 (RFC 3550 + RFC 3190): 12-byte fixed header (V=2, P=0, X=0, CC=0),
then 24-bit signed two's-complement samples, big-endian, channel-interleaved
per frame. Samples use the PR #36 symmetric clamp convention:
    [-8388607, +8388607]  (-8388608 is clamped to -8388607).

PTPv2 common header: 34 bytes, big-endian:
    off 0     transportSpecific[7:4] | messageType[3:0]
    off 1     reserved[7:4] | versionPTP[3:0] = 2
    off 2..3  messageLength u16 (whole message)
    off 4     domainNumber u8
    off 5     reserved u8
    off 6..7  flagField u16 (twoStep = 0x0002, unicast = 0x0004, ...)
    off 8..15 correctionField i64 (nanoseconds << 16)
    off 16..19 messageTypeSpecific (reserved, 0)
    off 20..27 sourcePortIdentity: clockIdentity[8] + portNumber u16
    off 28..29 sequenceId u16
    off 30    controlField u8 (v1 compat: 0/1/2/3)
    off 31    logMessageInterval i8
Bodies: Sync/Delay_Req originTimestamp(10), Follow_Up
preciseOriginTimestamp(10), Delay_Resp receiveTimestamp(10) +
requestingPortIdentity(10). Timestamps: 48-bit seconds + 32-bit ns (< 1e9).

Usage:
    python3 tools/aes67_rtp_codec.py --self-test
    python3 tools/aes67_rtp_codec.py --decode-rtp 8060... --channels 2
    python3 tools/aes67_rtp_codec.py --decode-sap 2000BD76...
    python3 tools/aes67_rtp_codec.py --decode-ptp 0002002C...
    python3 tools/aes67_rtp_codec.py --vectors
    python3 tools/aes67_rtp_codec.py --emit-vectors build/aes67_vectors
"""

import argparse
import binascii
import json
import os
import re
import struct
import sys

# ---------------- shared constants (mirror aes67_sdp_sap.h) ----------------
SAP_UDP_PORT = 9875              # SAP_UDP_PORT in aes67_config.h
SAP_VERSION = 1
SAP_HEADER_BYTES = 8
SAP_MIME = b"application/sdp\0"  # 16 bytes
SAP_ANNOUNCE = 0
SAP_DELETE = 1
SDP_MAX_TEXT = 512
SDP_NAME_MAX = 32

ETH_MTU = 1500
IPV4_BYTES = 20
UDP_HDR_BYTES = 8
RTP_HDR_BYTES = 12
UDP_MAX_BYTES = ETH_MTU - IPV4_BYTES - UDP_HDR_BYTES      # 1472
L24_MAX_BYTES = UDP_MAX_BYTES - RTP_HDR_BYTES             # 1460
SAMPLES_PER_PKT = 48             # 48k@1ms and 96k@0.5ms
BYTES_PER_SAMPLE = 3
CH_MAX = 32
CH_MTU_MAX = L24_MAX_BYTES // (SAMPLES_PER_PKT * BYTES_PER_SAMPLE)  # 10

L24_MIN = -8388607               # PR #36 symmetric clamp convention
L24_MAX = 8388607

DIRECTIONS = ("sendonly", "recvonly", "sendrecv")


class Aes67Error(ValueError):
    """Wire-format violation; .code mirrors the C aes67_status_t name."""

    def __init__(self, code):
        super().__init__(code)
        self.code = code


def _digits(tok):
    return re.fullmatch(r"[0-9]+", tok) is not None


def _u64(tok):
    if not _digits(tok) or int(tok) > 0xFFFFFFFFFFFFFFFF:
        raise Aes67Error("ERR_FORMAT")
    return int(tok)


def _ip4_parse(tok):
    parts = tok.split(".")
    if len(parts) != 4:
        raise Aes67Error("ERR_FORMAT")
    acc = 0
    for p in parts:
        if not re.fullmatch(r"[0-9]{1,3}", p) or (len(p) > 1 and p[0] == "0"):
            raise Aes67Error("ERR_FORMAT")
        v = int(p)
        if v > 255:
            raise Aes67Error("ERR_FORMAT")
        acc = (acc << 8) | v
    return acc


def _ip4_str(v):
    return "%d.%d.%d.%d" % ((v >> 24) & 255, (v >> 16) & 255, (v >> 8) & 255,
                            v & 255)


def _printable(s):
    return all(0x20 <= ord(c) <= 0x7E for c in s)


# ---------------- RTP / L24 ----------------
def clamp24(v):
    """Symmetric clamp, mirrors quantize_signal (PR #36): -8388608 -> -8388607."""
    v = int(v)
    return L24_MIN if v < L24_MIN else (L24_MAX if v > L24_MAX else v)


def l24_pack(samples):
    out = bytearray()
    for v in samples:
        u = clamp24(v) & 0xFFFFFF
        out += bytes(((u >> 16) & 0xFF, (u >> 8) & 0xFF, u & 0xFF))
    return bytes(out)


def l24_unpack(payload, channels):
    payload = bytes(payload)
    if not 1 <= channels <= CH_MAX:
        raise Aes67Error("ERR_PARAM")
    if len(payload) == 0 or len(payload) % (BYTES_PER_SAMPLE * channels):
        raise Aes67Error("ERR_LENGTH")
    samples = []
    for i in range(0, len(payload), 3):
        u = (payload[i] << 16) | (payload[i + 1] << 8) | payload[i + 2]
        samples.append(u - (1 << 24) if u & 0x800000 else u)
    return samples


def rtp_encode(seq, timestamp, ssrc, samples, channels, payload_type=96,
               marker=0):
    if not 1 <= channels <= CH_MAX or not 0 <= payload_type <= 127:
        raise Aes67Error("ERR_PARAM")
    if marker not in (0, 1):
        raise Aes67Error("ERR_PARAM")
    if not (0 <= seq <= 0xFFFF and 0 <= timestamp <= 0xFFFFFFFF
            and 0 <= ssrc <= 0xFFFFFFFF):
        raise Aes67Error("ERR_PARAM")
    if len(samples) == 0 or len(samples) % channels:
        raise Aes67Error("ERR_LENGTH")
    payload = l24_pack(samples)
    if len(payload) > L24_MAX_BYTES:
        raise Aes67Error("ERR_MTU")
    head = bytes((0x80, (marker << 7) | payload_type))
    head += struct.pack(">HII", seq, timestamp, ssrc)
    return head + payload


def rtp_decode(buf, channels):
    buf = bytes(buf)
    if len(buf) < RTP_HDR_BYTES:
        raise Aes67Error("ERR_BOUNDS")
    if buf[0] >> 6 != 2:
        raise Aes67Error("ERR_VERSION")
    if buf[0] != 0x80:
        raise Aes67Error("ERR_PARAM")   # P/X/CC must be 0 on this profile
    seq, ts, ssrc = struct.unpack_from(">HII", buf, 2)
    samples = l24_unpack(buf[RTP_HDR_BYTES:], channels)
    return {
        "version": 2, "marker": buf[1] >> 7, "payload_type": buf[1] & 0x7F,
        "seq": seq, "timestamp": ts, "ssrc": ssrc,
        "samples": samples, "frames": len(samples) // channels,
        "channels": channels,
    }


# ---------------- SDP (byte-exact mirror of aes67_sdp_sap.c) ----------------
def sap_hash(sdp):
    """CRC-16/CCITT-FALSE over the announce SDP text (deletes reuse it)."""
    return binascii.crc_hqx(bytes(sdp), 0xFFFF)


def mtu_check(sample_rate, ptime_us, channels):
    if not ((sample_rate == 48000 and ptime_us == 1000)
            or (sample_rate == 96000 and ptime_us == 500)):
        raise Aes67Error("ERR_PARAM")
    if not 1 <= channels <= CH_MAX:
        raise Aes67Error("ERR_PARAM")
    if channels * SAMPLES_PER_PKT * BYTES_PER_SAMPLE > L24_MAX_BYTES:
        raise Aes67Error("ERR_MTU")


def _sdp_validate(s):
    name = s["name"]
    if not 1 <= len(name) <= SDP_NAME_MAX - 1 or not _printable(name):
        raise Aes67Error("ERR_PARAM")
    if not 1 <= s["port"] <= 65535:
        raise Aes67Error("ERR_PARAM")
    if not 96 <= s["payload_type"] <= 127:
        raise Aes67Error("ERR_PARAM")
    if not 1 <= s["ttl"] <= 255:
        raise Aes67Error("ERR_PARAM")
    if not 0xE0000000 <= s["mcast_ip"] <= 0xEFFFFFFF:
        raise Aes67Error("ERR_PARAM")
    if s["direction"] not in DIRECTIONS:
        raise Aes67Error("ERR_PARAM")
    if not 0 <= s["ptp_domain"] <= 255:
        raise Aes67Error("ERR_PARAM")
    if not 0 <= s["mediaclk_offset"] <= 0xFFFFFFFF:
        raise Aes67Error("ERR_PARAM")
    if not 0 <= s["sess_id"] <= 0xFFFFFFFFFFFFFFFF:
        raise Aes67Error("ERR_PARAM")
    if not 0 <= s["sess_version"] <= 0xFFFFFFFFFFFFFFFF:
        raise Aes67Error("ERR_PARAM")
    if not re.fullmatch(r"[0-9A-F]{2}(-[0-9A-F]{2}){7}", s["gm_id"]):
        raise Aes67Error("ERR_PARAM")
    mtu_check(s["sample_rate"], s["ptime_us"], s["channels"])


def sdp_encode(s):
    s = dict(s)
    s["mcast_ip"] = _ip4_parse(s["mcast_ip"]) if isinstance(s["mcast_ip"], str) \
        else s["mcast_ip"]
    s["origin_ip"] = _ip4_parse(s["origin_ip"]) if isinstance(s["origin_ip"], str) \
        else s["origin_ip"]
    s["gm_id"] = s["gm_id"].upper()
    _sdp_validate(s)
    lines = [
        "v=0",
        "o=- %d %d IN IP4 %s" % (s["sess_id"], s["sess_version"],
                                 _ip4_str(s["origin_ip"])),
        "s=%s" % s["name"],
        "c=IN IP4 %s/%d" % (_ip4_str(s["mcast_ip"]), s["ttl"]),
        "t=0 0",
        "a=clock-domain:PTPv2 %d" % s["ptp_domain"],
        "m=audio %d RTP/AVP %d" % (s["port"], s["payload_type"]),
        "a=rtpmap:%d L24/%d/%d" % (s["payload_type"], s["sample_rate"],
                                   s["channels"]),
        "a=ptime:1" if s["ptime_us"] == 1000 else "a=ptime:0.5",
        "a=ts-refclk:ptp=IEEE1588-2008:%s:%d" % (s["gm_id"], s["ptp_domain"]),
        "a=mediaclk:direct=%d" % s["mediaclk_offset"],
        "a=%s" % s["direction"],
    ]
    text = ("\r\n".join(lines) + "\r\n").encode("ascii")
    if len(text) > SDP_MAX_TEXT:
        raise Aes67Error("ERR_LENGTH")
    return text


_GM_RE = re.compile(r"([0-9A-Fa-f]{2}(?:-[0-9A-Fa-f]{2}){7}):([0-9]+)")
_MAP_RE = re.compile(r"a=rtpmap:([0-9]+) L24/([0-9]+)/([0-9]+)")


def sdp_parse(text):
    if isinstance(text, bytes):
        try:
            text = text.decode("ascii")
        except UnicodeDecodeError:
            raise Aes67Error("ERR_FORMAT")
    if len(text) == 0:
        raise Aes67Error("ERR_LENGTH")
    s = {"sess_id": 0, "sess_version": 0, "origin_ip": 0, "mcast_ip": 0,
         "ttl": 0, "port": 0, "payload_type": 0, "sample_rate": 0,
         "ptime_us": 0, "channels": 0, "ptp_domain": 0, "gm_id": "",
         "mediaclk_offset": 0, "direction": "", "name": ""}
    seen = set()
    m_pt = map_pt = clk_dom = ts_dom = None

    def mark(key):
        if key in seen:
            raise Aes67Error("ERR_FORMAT")
        seen.add(key)

    for i, raw in enumerate(text.split("\n")):
        if i == len(text.split("\n")) - 1 and raw == "":
            break                       # trailing newline, not a blank line
        line = raw[:-1] if raw.endswith("\r") else raw
        if line == "" or not _printable(line):
            raise Aes67Error("ERR_FORMAT")
        if i == 0:
            if line == "v=0":
                seen.add("v")
                continue
            raise Aes67Error("ERR_VERSION" if line.startswith("v=")
                             else "ERR_FORMAT")
        if line.startswith("v="):
            raise Aes67Error("ERR_FORMAT")
        elif line.startswith("o="):
            mark("o")
            tok = line[2:].split(" ")
            if len(tok) != 6 or not 1 <= len(tok[0]) <= 16:
                raise Aes67Error("ERR_FORMAT")
            s["sess_id"] = _u64(tok[1])
            s["sess_version"] = _u64(tok[2])
            if tok[3] != "IN" or tok[4] != "IP4":
                raise Aes67Error("ERR_FORMAT")
            s["origin_ip"] = _ip4_parse(tok[5])
        elif line.startswith("s="):
            mark("s")
            if not 1 <= len(line) - 2 <= SDP_NAME_MAX - 1:
                raise Aes67Error("ERR_PARAM")
            s["name"] = line[2:]
        elif line.startswith("c="):
            mark("c")
            if not line.startswith("c=IN IP4 ") or "/" not in line:
                raise Aes67Error("ERR_FORMAT")
            ip, _, ttl = line[len("c=IN IP4 "):].partition("/")
            s["mcast_ip"] = _ip4_parse(ip)
            ttl_v = _u64(ttl)
            if not 1 <= ttl_v <= 255:
                raise Aes67Error("ERR_PARAM")
            s["ttl"] = ttl_v
            if not 0xE0000000 <= s["mcast_ip"] <= 0xEFFFFFFF:
                raise Aes67Error("ERR_PARAM")
        elif line.startswith("t="):
            mark("t")
            if line != "t=0 0":
                raise Aes67Error("ERR_PARAM")
        elif line.startswith("a=clock-domain:"):
            mark("clk")
            if not line.startswith("a=clock-domain:PTPv2 "):
                raise Aes67Error("ERR_FORMAT")
            v = _u64(line[len("a=clock-domain:PTPv2 "):])
            if v > 255:
                raise Aes67Error("ERR_PARAM")
            clk_dom = v
        elif line.startswith("m="):
            mark("m")
            tok = line.split(" ")
            if len(tok) != 4 or tok[0] != "m=audio" or tok[2] != "RTP/AVP":
                raise Aes67Error("ERR_FORMAT")
            port, pt = _u64(tok[1]), _u64(tok[3])
            if not 1 <= port <= 65535 or not 96 <= pt <= 127:
                raise Aes67Error("ERR_PARAM")
            s["port"], m_pt = port, pt
        elif line.startswith("a=rtpmap:"):
            mark("map")
            m = _MAP_RE.fullmatch(line)
            if m is None:
                raise Aes67Error("ERR_FORMAT")
            pt, rate, ch = _u64(m.group(1)), _u64(m.group(2)), _u64(m.group(3))
            if pt > 255 or rate not in (48000, 96000) or not 1 <= ch <= CH_MAX:
                raise Aes67Error("ERR_PARAM")
            map_pt, s["sample_rate"], s["channels"] = pt, rate, ch
        elif line.startswith("a=ptime:"):
            mark("pt")
            if line == "a=ptime:1":
                s["ptime_us"] = 1000
            elif line == "a=ptime:0.5":
                s["ptime_us"] = 500
            else:
                raise Aes67Error("ERR_PARAM")
        elif line.startswith("a=ts-refclk:"):
            mark("ts")
            if not line.startswith("a=ts-refclk:ptp=IEEE1588-2008:"):
                raise Aes67Error("ERR_FORMAT")
            m = _GM_RE.fullmatch(line[len("a=ts-refclk:ptp=IEEE1588-2008:"):])
            if m is None:
                raise Aes67Error("ERR_FORMAT")
            v = _u64(m.group(2))
            if v > 255:
                raise Aes67Error("ERR_PARAM")
            s["gm_id"], ts_dom = m.group(1).upper(), v
        elif line.startswith("a=mediaclk:"):
            mark("mc")
            if not line.startswith("a=mediaclk:direct="):
                raise Aes67Error("ERR_FORMAT")
            v = _u64(line[len("a=mediaclk:direct="):])
            if v > 0xFFFFFFFF:
                raise Aes67Error("ERR_PARAM")
            s["mediaclk_offset"] = v
        elif line in ("a=sendonly", "a=recvonly", "a=sendrecv"):
            mark("dir")
            s["direction"] = line[2:]
        elif line.startswith("a="):
            pass                        # unknown attribute: ignored
        else:
            raise Aes67Error("ERR_FORMAT")

    if seen != {"v", "o", "s", "c", "t", "clk", "m", "map", "pt", "ts",
                "mc", "dir"}:
        raise Aes67Error("ERR_MISSING")
    if map_pt != m_pt or ts_dom != clk_dom:
        raise Aes67Error("ERR_PARAM")
    s["payload_type"], s["ptp_domain"] = m_pt, clk_dom
    _sdp_validate(s)
    return s


# ---------------- SAP (RFC 2974, IPv4 profile) ----------------
def sap_encode(msg_type, msg_id_hash, origin_ip, sdp):
    if msg_type not in (SAP_ANNOUNCE, SAP_DELETE):
        raise Aes67Error("ERR_PARAM")
    sdp = bytes(sdp)
    if not 1 <= len(sdp) <= SDP_MAX_TEXT:
        raise Aes67Error("ERR_LENGTH")
    if not 0 <= msg_id_hash <= 0xFFFF:
        raise Aes67Error("ERR_PARAM")
    ip = _ip4_parse(origin_ip) if isinstance(origin_ip, str) else origin_ip
    need = SAP_HEADER_BYTES + len(SAP_MIME) + len(sdp)
    if need > UDP_MAX_BYTES:
        raise Aes67Error("ERR_LENGTH")
    head = bytes(((SAP_VERSION << 5) | (msg_type << 2), 0))
    head += struct.pack(">HI", msg_id_hash, ip)
    return head + SAP_MIME + sdp


def sap_decode(buf):
    buf = bytes(buf)
    if len(buf) < SAP_HEADER_BYTES:
        raise Aes67Error("ERR_BOUNDS")
    b0 = buf[0]
    if b0 >> 5 != SAP_VERSION:
        raise Aes67Error("ERR_VERSION")
    if b0 & 0x10:
        raise Aes67Error("ERR_ADDR_TYPE")
    if b0 & 0x08:
        raise Aes67Error("ERR_FLAGS")
    if b0 & 0x02:
        raise Aes67Error("ERR_ENCRYPTED")
    if b0 & 0x01:
        raise Aes67Error("ERR_COMPRESSED")
    if buf[1] != 0:
        raise Aes67Error("ERR_AUTH")
    if len(buf) < SAP_HEADER_BYTES + len(SAP_MIME):
        raise Aes67Error("ERR_LENGTH")
    if buf[SAP_HEADER_BYTES:SAP_HEADER_BYTES + len(SAP_MIME)] != SAP_MIME:
        raise Aes67Error("ERR_MIME")
    if len(buf) == SAP_HEADER_BYTES + len(SAP_MIME):
        raise Aes67Error("ERR_LENGTH")
    h, ip = struct.unpack_from(">HI", buf, 2)
    return {
        "version": SAP_VERSION, "msg_type": (b0 >> 2) & 1,
        "msg_type_name": "DELETE" if (b0 >> 2) & 1 else "ANNOUNCE",
        "msg_id_hash": h, "origin_ip": _ip4_str(ip),
        "sdp": buf[SAP_HEADER_BYTES + len(SAP_MIME):],
    }


# ---------------- PTPv2 (IEEE 1588-2008) ----------------
PTP_HEADER_BYTES = 34
PTP_TYPES = {"Sync": 0x0, "Delay_Req": 0x1, "Follow_Up": 0x8, "Delay_Resp": 0x9}
PTP_NAMES = {v: k for k, v in PTP_TYPES.items()}
PTP_CONTROL = {0x0: 0x00, 0x1: 0x01, 0x8: 0x02, 0x9: 0x03}
PTP_BODY_BYTES = {0x0: 10, 0x1: 10, 0x8: 10, 0x9: 20}

FLAG_ALT_MASTER = 0x0001
FLAG_TWO_STEP = 0x0002
FLAG_UNICAST = 0x0004
FLAG_PTP_TIMESCALE = 0x0800

_PTP_HDR = struct.Struct(">BBHBBhqI8sHHBb")


def _clk_bytes(clock_id):
    if isinstance(clock_id, str):
        clock_id = bytes.fromhex(clock_id.replace("-", "").replace(":", ""))
    clock_id = bytes(clock_id)
    if len(clock_id) != 8:
        raise Aes67Error("ERR_PARAM")
    return clock_id


def _ts_pack(ts):
    sec, ns = ts
    if not (0 <= sec < (1 << 48) and 0 <= ns < 1000000000):
        raise Aes67Error("ERR_PARAM")
    return struct.pack(">Q", sec)[2:] + struct.pack(">I", ns)


def _ts_unpack(b):
    sec = int.from_bytes(b[:6], "big")
    ns = struct.unpack_from(">I", b, 6)[0]
    if ns >= 1000000000:
        raise Aes67Error("ERR_PARAM")
    return (sec, ns)


def ptp_encode(msg_type, domain=0, flags=0, correction_ns=0,
               clock_id=b"\x00" * 8, port=1, seq=0, log_interval=-3,
               timestamp=(0, 0), requesting_clock_id=None, requesting_port=0,
               transport_specific=0):
    t = PTP_TYPES.get(msg_type) if isinstance(msg_type, str) else msg_type
    if t not in PTP_TYPES.values():
        raise Aes67Error("ERR_PARAM")
    if not (0 <= domain <= 255 and 0 <= flags <= 0xFFFF
            and 0 <= port <= 0xFFFF and 0 <= seq <= 0xFFFF
            and -128 <= log_interval <= 127 and 0 <= transport_specific <= 15):
        raise Aes67Error("ERR_PARAM")
    corr = int(round(correction_ns * 65536))
    if not -(1 << 63) <= corr < (1 << 63):
        raise Aes67Error("ERR_PARAM")
    clk = _clk_bytes(clock_id)
    if t == 0x9:
        if requesting_clock_id is None or not 0 <= requesting_port <= 0xFFFF:
            raise Aes67Error("ERR_PARAM")
        body = _ts_pack(timestamp) + _clk_bytes(requesting_clock_id)
        body += struct.pack(">H", requesting_port)
    else:
        body = _ts_pack(timestamp)
    head = _PTP_HDR.pack((transport_specific << 4) | t, 2,
                         PTP_HEADER_BYTES + len(body), domain, 0, flags,
                         corr, 0, clk, port, seq, PTP_CONTROL[t],
                         log_interval)
    return head + body


def ptp_decode(buf):
    buf = bytes(buf)
    if len(buf) < PTP_HEADER_BYTES:
        raise Aes67Error("ERR_BOUNDS")
    (b0, b1, mlen, domain, _r1, flags, corr, _r2, clk, port, seq, ctrl,
     log) = _PTP_HDR.unpack_from(buf)
    if b1 & 0x0F != 2:
        raise Aes67Error("ERR_VERSION")
    if mlen != len(buf):
        raise Aes67Error("ERR_LENGTH")
    t = b0 & 0x0F
    d = {
        "transport_specific": b0 >> 4, "version": b1 & 0x0F,
        "message_type": t,
        "message_type_name": PTP_NAMES.get(t, "0x%X" % t),
        "message_length": mlen, "domain": domain, "flags": flags,
        "two_step": bool(flags & FLAG_TWO_STEP),
        "correction_raw": corr, "correction_ns": corr / 65536.0,
        "clock_id": clk.hex().upper(), "port": port, "seq": seq,
        "control": ctrl, "log_interval": log,
    }
    if t in PTP_BODY_BYTES:
        if mlen != PTP_HEADER_BYTES + PTP_BODY_BYTES[t]:
            raise Aes67Error("ERR_LENGTH")
        body = buf[PTP_HEADER_BYTES:]
        ts = _ts_unpack(body[:10])
        if t == 0x0:
            d["origin_timestamp"] = ts
        elif t == 0x1:
            d["origin_timestamp"] = ts
        elif t == 0x8:
            d["precise_origin_timestamp"] = ts
        else:
            d["receive_timestamp"] = ts
            d["requesting_clock_id"] = body[10:18].hex().upper()
            d["requesting_port"] = struct.unpack_from(">H", body, 18)[0]
    else:
        d["body"] = buf[PTP_HEADER_BYTES:]
    return d


# ---------------- packet vector generator (cocotb / Icarus) ----------------
def _ramp(n):
    """Deterministic stim: sample[i] = ((i*37) % 2001) - 1000."""
    return [((i * 37) % 2001) - 1000 for i in range(n)]


def vectors():
    sdp48 = sdp_encode({
        "sess_id": 12345, "sess_version": 1, "origin_ip": "192.168.1.10",
        "name": "DIY-Mixer A", "mcast_ip": "239.69.0.1", "ttl": 32,
        "port": 5004, "payload_type": 96, "sample_rate": 48000,
        "ptime_us": 1000, "channels": 8, "ptp_domain": 0,
        "gm_id": "00-1D-C1-FF-FE-12-34-56", "mediaclk_offset": 0,
        "direction": "sendonly"})
    sdp96 = sdp_encode({
        "sess_id": 0xFFFFFFFFFFFFFFFF, "sess_version": 2,
        "origin_ip": "192.168.1.11", "name": "DIY-Mixer B 96k",
        "mcast_ip": "239.69.0.2", "ttl": 16, "port": 5006, "payload_type": 97,
        "sample_rate": 96000, "ptime_us": 500, "channels": 4, "ptp_domain": 4,
        "gm_id": "00-1D-C1-FF-FE-AB-CD-EF", "mediaclk_offset": 96000,
        "direction": "recvonly"})
    clk = "001DC1FFFE123456"
    clk2 = "001DC1FFFEABCDEF"
    v = {
        "rtp_48k_8ch_1ms": {
            "hex": rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF,
                              _ramp(48 * 8), 8).hex().upper(),
            "meta": {"channels": 8, "samples_per_pkt": 48, "seq": 0x1234,
                     "rtp_ts": 0x0001E240, "ssrc": 0xDEADBEEF,
                     "sample_formula": "((i*37)%2001)-1000"}},
        "rtp_96k_4ch_0p5ms": {
            "hex": rtp_encode(0x0007, 0x00020000, 0xC0FFEE01,
                              _ramp(48 * 4), 4, payload_type=97).hex().upper(),
            "meta": {"channels": 4, "samples_per_pkt": 48, "seq": 7,
                     "rtp_ts": 0x00020000, "ssrc": 0xC0FFEE01,
                     "payload_type": 97,
                     "sample_formula": "((i*37)%2001)-1000"}},
        "sap_announce_48k": {
            "hex": sap_encode(SAP_ANNOUNCE, sap_hash(sdp48), "192.168.1.10",
                              sdp48).hex().upper(),
            "meta": {"udp_port": SAP_UDP_PORT}},
        "sap_announce_96k": {
            "hex": sap_encode(SAP_ANNOUNCE, sap_hash(sdp96), "192.168.1.11",
                              sdp96).hex().upper(),
            "meta": {"udp_port": SAP_UDP_PORT}},
        "sap_delete_48k": {
            "hex": sap_encode(SAP_DELETE, sap_hash(sdp48), "192.168.1.10",
                              sdp48).hex().upper(),
            "meta": {"udp_port": SAP_UDP_PORT}},
        "ptp_sync": {
            "hex": ptp_encode("Sync", flags=FLAG_TWO_STEP, clock_id=clk,
                              port=1, seq=1, log_interval=-3).hex().upper(),
            "meta": {"udp_port": 319}},
        "ptp_follow_up": {
            "hex": ptp_encode("Follow_Up", correction_ns=12.5, clock_id=clk,
                              port=1, seq=1, log_interval=-3,
                              timestamp=(0x000012345678, 123456789)
                              ).hex().upper(),
            "meta": {"udp_port": 320}},
        "ptp_delay_req": {
            "hex": ptp_encode("Delay_Req", clock_id=clk2, port=2, seq=7,
                              log_interval=-3).hex().upper(),
            "meta": {"udp_port": 319}},
        "ptp_delay_resp": {
            "hex": ptp_encode("Delay_Resp", correction_ns=-25.75,
                              clock_id=clk, port=1, seq=7, log_interval=0x7F,
                              timestamp=(0x0000ABCDEF01, 500000000),
                              requesting_clock_id=clk2,
                              requesting_port=2).hex().upper(),
            "meta": {"udp_port": 320}},
    }
    return v


# ---------------- self-test ----------------
def _expect_error(code, fn, *a, **kw):
    try:
        fn(*a, **kw)
    except Aes67Error as e:
        assert e.code == code, "expected %s got %s" % (code, e.code)
        return
    raise AssertionError("expected Aes67Error(%s), none raised" % code)


def self_test():
    # --- L24 symmetric clamp (PR #36 convention) ---
    assert clamp24(-8388608) == -8388607 and clamp24(8388608) == 8388607
    assert clamp24(-8388607) == -8388607 and clamp24(8388607) == 8388607
    assert l24_pack([1, -2, 8388607, -8388607, -8388608, 8388608]) == \
        bytes.fromhex("000001FFFFFE7FFFFF8000018000017FFFFF")
    assert l24_unpack(bytes.fromhex("000001FFFFFE7FFFFF800001"), 2) == \
        [1, -2, 8388607, -8388607]
    assert l24_unpack(l24_pack(_ramp(384)), 8) == _ramp(384)

    # --- RTP golden + round-trip + malformed ---
    golden_rtp = bytes.fromhex(
        "806012340001E240DEADBEEF000001FFFFFE7FFFFF800001")
    assert rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF,
                      [1, -2, 8388607, -8388607], 2) == golden_rtp
    d = rtp_decode(golden_rtp, 2)
    assert (d["seq"], d["timestamp"], d["ssrc"], d["payload_type"]) == \
        (0x1234, 0x0001E240, 0xDEADBEEF, 96)
    assert d["samples"] == [1, -2, 8388607, -8388607] and d["frames"] == 2
    m = rtp_encode(0xFFFF, 0xFFFFFFFF, 1, _ramp(384), 8, marker=1)
    dm = rtp_decode(m, 8)
    assert dm["marker"] == 1 and dm["seq"] == 0xFFFF and dm["samples"] == _ramp(384)
    _expect_error("ERR_BOUNDS", rtp_decode, golden_rtp[:11], 2)
    _expect_error("ERR_VERSION", rtp_decode, b"\x40" + golden_rtp[1:], 2)
    _expect_error("ERR_PARAM", rtp_decode, b"\x81" + golden_rtp[1:], 2)  # CC=1
    _expect_error("ERR_PARAM", rtp_decode, b"\xA0" + golden_rtp[1:], 2)  # X=1
    _expect_error("ERR_PARAM", rtp_decode, b"\x90" + golden_rtp[1:], 2)  # P=1
    _expect_error("ERR_LENGTH", rtp_decode, golden_rtp[:12], 2)
    _expect_error("ERR_LENGTH", rtp_decode, golden_rtp + b"\x00", 2)
    _expect_error("ERR_LENGTH", rtp_encode, 1, 1, 1, [1, 2, 3], 2)
    _expect_error("ERR_MTU", rtp_encode, 1, 1, 1, _ramp(48 * 11), 11)
    assert len(rtp_encode(1, 1, 1, _ramp(48 * 10), 10)) == 1452  # 10-ch fits
    assert CH_MTU_MAX == 10 and UDP_MAX_BYTES == 1472 and L24_MAX_BYTES == 1460

    # --- SDP/SAP golden vectors shared byte-for-byte with test_aes67_sdp_sap.c ---
    golden_sap48 = bytes.fromhex(
        "2000BD76C0A8010A6170706C69636174696F6E2F73647000763D300D0A6F3D2D20"
        "3132333435203120494E20495034203139322E3136382E312E31300D0A733D4449"
        "592D4D6978657220410D0A633D494E20495034203233392E36392E302E312F3332"
        "0D0A743D3020300D0A613D636C6F636B2D646F6D61696E3A505450763220300D0A"
        "6D3D617564696F2035303034205254502F4156502039360D0A613D7274706D6170"
        "3A3936204C32342F34383030302F380D0A613D7074696D653A310D0A613D74732D"
        "726566636C6B3A7074703D49454545313538382D323030383A30302D31442D4331"
        "2D46462D46452D31322D33342D35363A300D0A613D6D65646961636C6B3A646972"
        "6563743D300D0A613D73656E646F6E6C790D0A")
    golden_sap96 = bytes.fromhex(
        "20007EA6C0A8010B6170706C69636174696F6E2F73647000763D300D0A6F3D2D20"
        "3138343436373434303733373039353531363135203220494E2049503420313932"
        "2E3136382E312E31310D0A733D4449592D4D6978657220422039366B0D0A633D49"
        "4E20495034203233392E36392E302E322F31360D0A743D3020300D0A613D636C6F"
        "636B2D646F6D61696E3A505450763220340D0A6D3D617564696F20353030362052"
        "54502F4156502039370D0A613D7274706D61703A3937204C32342F39363030302F"
        "340D0A613D7074696D653A302E350D0A613D74732D726566636C6B3A7074703D49"
        "454545313538382D323030383A30302D31442D43312D46462D46452D41422D4344"
        "2D45463A340D0A613D6D65646961636C6B3A6469726563743D39363030300D0A61"
        "3D726563766F6E6C790D0A")
    vv = vectors()
    assert vv["sap_announce_48k"]["hex"] == golden_sap48.hex().upper()
    assert vv["sap_announce_96k"]["hex"] == golden_sap96.hex().upper()
    assert vv["sap_delete_48k"]["hex"] == ("24" + golden_sap48.hex()[2:]).upper()
    assert sap_hash(b"123456789") == 0x29B1
    assert sap_hash(golden_sap48[24:]) == 0xBD76
    assert sap_hash(golden_sap96[24:]) == 0x7EA6

    s48 = sap_decode(golden_sap48)
    assert s48["msg_type"] == 0 and s48["msg_id_hash"] == 0xBD76
    assert s48["origin_ip"] == "192.168.1.10"
    p48 = sdp_parse(s48["sdp"])
    assert (p48["sample_rate"], p48["channels"], p48["ptime_us"],
            p48["port"], p48["payload_type"], p48["direction"]) == \
        (48000, 8, 1000, 5004, 96, "sendonly")
    assert sdp_encode(p48) == s48["sdp"]
    p96 = sdp_parse(sap_decode(golden_sap96)["sdp"])
    assert (p96["sess_id"], p96["sample_rate"], p96["channels"],
            p96["ptime_us"], p96["ptp_domain"], p96["mediaclk_offset"]) == \
        (0xFFFFFFFFFFFFFFFF, 96000, 4, 500, 4, 96000)
    assert sdp_encode(p96) == sap_decode(golden_sap96)["sdp"]
    # LF-only + unknown attribute tolerance (mirrors the C parser)
    lf = s48["sdp"].replace(b"\r\n", b"\n") + b"a=source-filter:incl IN IP4 x\r\n"
    assert sdp_parse(lf)["channels"] == 8

    # SAP malformed parity with the C decoder
    _expect_error("ERR_BOUNDS", sap_decode, golden_sap48[:7])
    _expect_error("ERR_LENGTH", sap_decode, golden_sap48[:23])
    _expect_error("ERR_LENGTH", sap_decode, golden_sap48[:24])
    for byte, code in ((0x40, "ERR_VERSION"), (0x30, "ERR_ADDR_TYPE"),
                       (0x28, "ERR_FLAGS"), (0x22, "ERR_ENCRYPTED"),
                       (0x21, "ERR_COMPRESSED")):
        _expect_error(code, sap_decode, bytes([byte]) + golden_sap48[1:])
    b = bytearray(golden_sap48); b[1] = 1
    _expect_error("ERR_AUTH", sap_decode, b)
    b = bytearray(golden_sap48); b[8] = ord("x")
    _expect_error("ERR_MIME", sap_decode, b)

    # SDP malformed parity with the C parser
    t = s48["sdp"].decode()
    _expect_error("ERR_MISSING", sdp_parse,
                  t.replace("a=ts-refclk:ptp=IEEE1588-2008:"
                            "00-1D-C1-FF-FE-12-34-56:0\r\n", ""))
    _expect_error("ERR_MISSING", sdp_parse, t.replace("a=mediaclk:direct=0\r\n", ""))
    _expect_error("ERR_VERSION", sdp_parse, t.replace("v=0", "v=1", 1))
    _expect_error("ERR_FORMAT", sdp_parse, t.replace("239.69.0.1", "239.69.0.999"))
    _expect_error("ERR_FORMAT", sdp_parse, t.replace("239.69.0.1", "239.69.0.01"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("239.69.0.1", "192.168.1.5"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("/32", "/0"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("m=audio 5004", "m=audio 0"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("m=audio 5004", "m=audio 70000"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("L24/48000/8", "L24/48000/0"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("L24/48000/8", "L24/48000/33"))
    _expect_error("ERR_MTU", sdp_parse, t.replace("L24/48000/8", "L24/48000/11"))
    _expect_error("ERR_FORMAT", sdp_parse, t.replace("L24/48000/8", "L16/48000/8"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("a=ptime:1", "a=ptime:2"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("a=ptime:1", "a=ptime:0.5"))
    _expect_error("ERR_PARAM", sdp_parse, t.replace("-34-56:0", "-34-56:1"))
    _expect_error("ERR_FORMAT", sdp_parse, t + "m=audio 5006 RTP/AVP 96\r\n")
    _expect_error("ERR_FORMAT", sdp_parse, t.replace("s=DIY", "s=DI\tY"))
    _expect_error("ERR_LENGTH", sdp_parse, "")
    _expect_error("ERR_MTU", mtu_check, 48000, 1000, 11)
    _expect_error("ERR_MTU", mtu_check, 96000, 500, 32)
    _expect_error("ERR_PARAM", mtu_check, 96000, 1000, 4)
    mtu_check(48000, 1000, 10)
    mtu_check(96000, 500, 10)

    # --- PTPv2 golden vectors (independent manual assembly) ---
    g_sync = ("0002002C00000002000000000000000000000000001DC1FFFE123456"
              "0001000100FD00000000000000000000")
    g_fu = ("0802002C0000000000000000000C800000000000001DC1FFFE123456"
            "0001000102FD000012345678075BCD15")
    g_dreq = ("0102002C00000000000000000000000000000000001DC1FFFEABCDEF"
              "0002000701FD00000000000000000000")
    g_dresp = ("0902003600000000FFFFFFFFFFE6400000000000001DC1FFFE123456"
               "00010007037F0000ABCDEF011DCD6500001DC1FFFEABCDEF0002")
    assert vv["ptp_sync"]["hex"] == g_sync
    assert vv["ptp_follow_up"]["hex"] == g_fu
    assert vv["ptp_delay_req"]["hex"] == g_dreq
    assert vv["ptp_delay_resp"]["hex"] == g_dresp
    assert _PTP_HDR.size == PTP_HEADER_BYTES == 34
    assert FLAG_TWO_STEP == 0x0002

    ds = ptp_decode(bytes.fromhex(g_sync))
    assert ds["message_type_name"] == "Sync" and ds["two_step"] is True
    assert ds["domain"] == 0 and ds["seq"] == 1 and ds["control"] == 0
    assert ds["log_interval"] == -3 and ds["origin_timestamp"] == (0, 0)
    assert ds["clock_id"] == "001DC1FFFE123456" and ds["port"] == 1
    df = ptp_decode(bytes.fromhex(g_fu))
    assert df["precise_origin_timestamp"] == (0x000012345678, 123456789)
    assert df["correction_ns"] == 12.5 and df["correction_raw"] == 819200
    dq = ptp_decode(bytes.fromhex(g_dreq))
    assert dq["message_type_name"] == "Delay_Req" and dq["seq"] == 7
    dr = ptp_decode(bytes.fromhex(g_dresp))
    assert dr["receive_timestamp"] == (0x0000ABCDEF01, 500000000)
    assert dr["requesting_clock_id"] == "001DC1FFFEABCDEF"
    assert dr["requesting_port"] == 2 and dr["correction_ns"] == -25.75
    assert dr["log_interval"] == 0x7F
    # round-trip all four types
    for name, hx in (("Sync", g_sync), ("Follow_Up", g_fu),
                     ("Delay_Req", g_dreq), ("Delay_Resp", g_dresp)):
        d = ptp_decode(bytes.fromhex(hx))
        kw = {}
        if name == "Delay_Resp":
            kw = {"requesting_clock_id": d["requesting_clock_id"],
                  "requesting_port": d["requesting_port"]}
        ts = d.get("origin_timestamp") or d.get("precise_origin_timestamp") \
            or d.get("receive_timestamp")
        re_enc = ptp_encode(name, domain=d["domain"], flags=d["flags"],
                            correction_ns=d["correction_ns"],
                            clock_id=d["clock_id"], port=d["port"],
                            seq=d["seq"], log_interval=d["log_interval"],
                            timestamp=ts, **kw)
        assert re_enc == bytes.fromhex(hx), name
    # PTP malformed
    _expect_error("ERR_BOUNDS", ptp_decode, bytes.fromhex(g_sync)[:33])
    b = bytearray.fromhex(g_sync); b[1] = 1
    _expect_error("ERR_VERSION", ptp_decode, b)
    _expect_error("ERR_LENGTH", ptp_decode, bytes.fromhex(g_sync) + b"\x00")
    b = bytearray.fromhex(g_fu); b[40] = 0x77  # ns MSB -> >= 1e9
    _expect_error("ERR_PARAM", ptp_decode, b)
    _expect_error("ERR_PARAM", ptp_encode, "Sync", timestamp=(0, 1000000000))
    _expect_error("ERR_PARAM", ptp_encode, "Sync", timestamp=(1 << 48, 0))
    _expect_error("ERR_PARAM", ptp_encode, "Announce")

    # --- vector generator sanity (decode everything it emits) ---
    for name, v in vv.items():
        raw = bytes.fromhex(v["hex"])
        if name.startswith("rtp_"):
            dd = rtp_decode(raw, v["meta"]["channels"])
            assert dd["frames"] == 48
            assert len(raw) <= UDP_MAX_BYTES
        elif name.startswith("sap_"):
            dd = sap_decode(raw)
            if dd["msg_type"] == SAP_ANNOUNCE:
                sdp_parse(dd["sdp"])
        elif name.startswith("ptp_"):
            ptp_decode(raw)
    print("AES67_RTP_CODEC: PASS")


def main():
    ap = argparse.ArgumentParser(description="AES67 RTP/L24 + SAP/SDP + PTPv2 codec (M1)")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--decode-rtp", metavar="HEX")
    ap.add_argument("--decode-sap", metavar="HEX")
    ap.add_argument("--decode-ptp", metavar="HEX")
    ap.add_argument("--channels", type=int, default=8)
    ap.add_argument("--vectors", action="store_true",
                    help="print named packet vectors as JSON")
    ap.add_argument("--emit-vectors", metavar="DIR",
                    help="write one-byte-per-line .hex files + manifest.json")
    args = ap.parse_args()

    if args.self_test:
        self_test()
        return 0
    if args.decode_rtp:
        d = rtp_decode(bytes.fromhex(args.decode_rtp), args.channels)
        print(json.dumps(d, indent=2, sort_keys=True))
        return 0
    if args.decode_sap:
        d = sap_decode(bytes.fromhex(args.decode_sap))
        d["sdp"] = d["sdp"].decode("ascii", errors="replace")
        print(json.dumps(d, indent=2, sort_keys=True))
        return 0
    if args.decode_ptp:
        d = ptp_decode(bytes.fromhex(args.decode_ptp))
        if "body" in d:
            d["body"] = d["body"].hex()
        print(json.dumps(d, indent=2, sort_keys=True))
        return 0
    if args.vectors:
        print(json.dumps(vectors(), indent=2, sort_keys=True))
        return 0
    if args.emit_vectors:
        os.makedirs(args.emit_vectors, exist_ok=True)
        vv = vectors()
        for name, v in vv.items():
            raw = bytes.fromhex(v["hex"])
            path = os.path.join(args.emit_vectors, name + ".hex")
            with open(path, "w") as f:
                f.write("".join("%02x\n" % b for b in raw))
        with open(os.path.join(args.emit_vectors, "manifest.json"), "w") as f:
            json.dump({k: v["meta"] for k, v in vv.items()}, f, indent=2,
                      sort_keys=True)
        print("wrote %d vectors to %s" % (len(vv), args.emit_vectors))
        return 0
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
