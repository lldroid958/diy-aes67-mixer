#!/usr/bin/env python3
"""
test_aes67_rtp_codec.py - standalone pure-Python regression suite (M1).

Stdlib-only unittest coverage for tools/aes67_rtp_codec.py (RTP/L24,
SAP/SDP, PTPv2 wire codecs): protocol constants, symmetric-clamp L24
edges, golden vectors shared byte-for-byte with the C host tests,
round-trips, every Aes67Error code path, and CLI smoke checks. No C
compiler, no network, no third-party packages; Python 3.12+.

Usage:
    python3 -m unittest tools/test_aes67_rtp_codec.py -v
    python3 tools/test_aes67_rtp_codec.py
"""

import json
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import aes67_rtp_codec as ref  # noqa: E402

CODEC = str(ROOT / "tools" / "aes67_rtp_codec.py")

# Golden bytes mirrored from aes67_rtp_codec.self_test() and the C host
# tests (firmware/ch32h417/test_aes67_sdp_sap.c); kept as literals so this
# suite stays independent of the module's own self-test.
GOLDEN_RTP_2CH = bytes.fromhex(
    "806012340001E240DEADBEEF000001FFFFFE7FFFFF800001")
GOLDEN_SAP48 = bytes.fromhex(
    "2000BD76C0A8010A6170706C69636174696F6E2F73647000763D300D0A6F3D2D20"
    "3132333435203120494E20495034203139322E3136382E312E31300D0A733D4449"
    "592D4D6978657220410D0A633D494E20495034203233392E36392E302E312F3332"
    "0D0A743D3020300D0A613D636C6F636B2D646F6D61696E3A505450763220300D0A"
    "6D3D617564696F2035303034205254502F4156502039360D0A613D7274706D6170"
    "3A3936204C32342F34383030302F380D0A613D7074696D653A310D0A613D74732D"
    "726566636C6B3A7074703D49454545313538382D323030383A30302D31442D4331"
    "2D46462D46452D31322D33342D35363A300D0A613D6D65646961636C6B3A646972"
    "6563743D300D0A613D73656E646F6E6C790D0A")
GOLDEN_SAP96 = bytes.fromhex(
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
SDP48 = GOLDEN_SAP48[ref.SAP_HEADER_BYTES + len(ref.SAP_MIME):]
SDP96 = GOLDEN_SAP96[ref.SAP_HEADER_BYTES + len(ref.SAP_MIME):]

G_PTP_SYNC = ("0002002C00000002000000000000000000000000001DC1FFFE123456"
              "0001000100FD00000000000000000000")
G_PTP_FU = ("0802002C0000000000000000000C800000000000001DC1FFFE123456"
            "0001000102FD000012345678075BCD15")
G_PTP_DREQ = ("0102002C00000000000000000000000000000000001DC1FFFEABCDEF"
              "0002000701FD00000000000000000000")
G_PTP_DRESP = ("0902003600000000FFFFFFFFFFE6400000000000001DC1FFFE123456"
               "00010007037F0000ABCDEF011DCD6500001DC1FFFEABCDEF0002")

CLK = "001DC1FFFE123456"
CLK2 = "001DC1FFFEABCDEF"


def ramp(n):
    """Same deterministic stim as the codec's _ramp()."""
    return [((i * 37) % 2001) - 1000 for i in range(n)]


def base_sdp(**over):
    s = {
        "sess_id": 12345, "sess_version": 1, "origin_ip": "192.168.1.10",
        "name": "DIY-Mixer A", "mcast_ip": "239.69.0.1", "ttl": 32,
        "port": 5004, "payload_type": 96, "sample_rate": 48000,
        "ptime_us": 1000, "channels": 8, "ptp_domain": 0,
        "gm_id": "00-1D-C1-FF-FE-12-34-56", "mediaclk_offset": 0,
        "direction": "sendonly",
    }
    s.update(over)
    return s


def sdp_text(**over):
    return ref.sdp_encode(base_sdp(**over)).decode("ascii")


def run_cli(*args):
    return subprocess.run([sys.executable, CODEC, *args], capture_output=True,
                          text=True, cwd=str(ROOT), timeout=30)


class TestConstants(unittest.TestCase):
    def test_sap_sdp_constants(self):
        self.assertEqual(ref.SAP_UDP_PORT, 9875)
        self.assertEqual(ref.SAP_VERSION, 1)
        self.assertEqual(ref.SAP_HEADER_BYTES, 8)
        self.assertEqual(ref.SAP_MIME, b"application/sdp\0")
        self.assertEqual(len(ref.SAP_MIME), 16)
        self.assertEqual(ref.SAP_ANNOUNCE, 0)
        self.assertEqual(ref.SAP_DELETE, 1)
        self.assertEqual(ref.SDP_MAX_TEXT, 512)
        self.assertEqual(ref.SDP_NAME_MAX, 32)

    def test_mtu_constants(self):
        self.assertEqual(ref.ETH_MTU, 1500)
        self.assertEqual(ref.IPV4_BYTES, 20)
        self.assertEqual(ref.UDP_HDR_BYTES, 8)
        self.assertEqual(ref.RTP_HDR_BYTES, 12)
        self.assertEqual(ref.UDP_MAX_BYTES, 1472)
        self.assertEqual(ref.L24_MAX_BYTES, 1460)
        self.assertEqual(ref.SAMPLES_PER_PKT, 48)
        self.assertEqual(ref.BYTES_PER_SAMPLE, 3)
        self.assertEqual(ref.CH_MAX, 32)
        self.assertEqual(ref.CH_MTU_MAX, 10)
        self.assertEqual(ref.L24_MIN, -8388607)
        self.assertEqual(ref.L24_MAX, 8388607)
        self.assertEqual(ref.DIRECTIONS, ("sendonly", "recvonly", "sendrecv"))

    def test_ptp_constants(self):
        self.assertEqual(ref.PTP_HEADER_BYTES, 34)
        self.assertEqual(ref._PTP_HDR.size, ref.PTP_HEADER_BYTES)
        self.assertEqual(ref.PTP_TYPES,
                         {"Sync": 0x0, "Delay_Req": 0x1,
                          "Follow_Up": 0x8, "Delay_Resp": 0x9})
        self.assertEqual(ref.PTP_NAMES,
                         {0x0: "Sync", 0x1: "Delay_Req",
                          0x8: "Follow_Up", 0x9: "Delay_Resp"})
        self.assertEqual(ref.PTP_CONTROL, {0x0: 0x00, 0x1: 0x01,
                                           0x8: 0x02, 0x9: 0x03})
        self.assertEqual(ref.PTP_BODY_BYTES, {0x0: 10, 0x1: 10,
                                              0x8: 10, 0x9: 20})
        self.assertEqual(ref.FLAG_ALT_MASTER, 0x0001)
        self.assertEqual(ref.FLAG_TWO_STEP, 0x0002)
        self.assertEqual(ref.FLAG_UNICAST, 0x0004)
        self.assertEqual(ref.FLAG_PTP_TIMESCALE, 0x0800)


class TestL24(unittest.TestCase):
    def test_clamp24_symmetric(self):
        self.assertEqual(ref.clamp24(-8388608), -8388607)
        self.assertEqual(ref.clamp24(8388608), 8388607)
        self.assertEqual(ref.clamp24(-(1 << 62)), ref.L24_MIN)
        self.assertEqual(ref.clamp24(1 << 62), ref.L24_MAX)
        for v in (-8388607, -1, 0, 1, 8388607):
            self.assertEqual(ref.clamp24(v), v)

    def test_l24_pack_golden(self):
        self.assertEqual(
            ref.l24_pack([1, -2, 8388607, -8388607, -8388608, 8388608]),
            bytes.fromhex("000001FFFFFE7FFFFF8000018000017FFFFF"))
        self.assertEqual(ref.l24_pack([]), b"")

    def test_raw_800000_unpack_then_repack_clamps(self):
        raw = bytes.fromhex("800000")
        self.assertEqual(ref.l24_unpack(raw, 1), [-8388608])
        self.assertEqual(ref.l24_pack([-8388608]), bytes.fromhex("800001"))

    def test_l24_unpack_container_types(self):
        raw = bytes.fromhex("000001FFFFFE7FFFFF800001")
        want = [1, -2, 8388607, -8388607]
        self.assertEqual(ref.l24_unpack(raw, 2), want)
        self.assertEqual(ref.l24_unpack(bytearray(raw), 2), want)
        self.assertEqual(ref.l24_unpack(memoryview(raw), 2), want)

    def test_l24_roundtrip_ramp(self):
        stim = ramp(384)
        self.assertEqual(ref.l24_unpack(ref.l24_pack(stim), 8), stim)

    def test_l24_unpack_errors(self):
        for ch in (0, 33, -1):
            with self.assertRaises(ref.Aes67Error) as cm:
                ref.l24_unpack(b"\x00\x00\x01", ch)
            self.assertEqual(cm.exception.code, "ERR_PARAM")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.l24_unpack(b"", 1)
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.l24_unpack(b"\x00\x00\x01\x00", 1)
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.l24_unpack(b"\x00\x00\x01", 2)
        self.assertEqual(cm.exception.code, "ERR_LENGTH")


class TestRtp(unittest.TestCase):
    def test_golden_vector_exact(self):
        enc = ref.rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF,
                             [1, -2, 8388607, -8388607], 2)
        self.assertEqual(enc, GOLDEN_RTP_2CH)
        d = ref.rtp_decode(GOLDEN_RTP_2CH, 2)
        self.assertEqual(d["version"], 2)
        self.assertEqual(d["marker"], 0)
        self.assertEqual(d["payload_type"], 96)
        self.assertEqual(d["seq"], 0x1234)
        self.assertEqual(d["timestamp"], 0x0001E240)
        self.assertEqual(d["ssrc"], 0xDEADBEEF)
        self.assertEqual(d["samples"], [1, -2, 8388607, -8388607])
        self.assertEqual(d["frames"], 2)
        self.assertEqual(d["channels"], 2)

    def test_roundtrip_channel_counts(self):
        for ch in range(1, ref.CH_MTU_MAX + 1):
            stim = ramp(48 * ch)
            pkt = ref.rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF, stim, ch)
            d = ref.rtp_decode(pkt, ch)
            self.assertEqual(d["samples"], stim)
            self.assertEqual(d["frames"], 48)
            self.assertEqual(d["channels"], ch)

    def test_roundtrip_payload_type_sweep(self):
        stim = ramp(48 * 2)
        for pt in range(0, 128):
            marker = pt & 1
            pkt = ref.rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF, stim, 2,
                                 payload_type=pt, marker=marker)
            d = ref.rtp_decode(pkt, 2)
            self.assertEqual(d["payload_type"], pt)
            self.assertEqual(d["marker"], marker)
            self.assertEqual(d["samples"], stim)

    def test_roundtrip_header_extremes(self):
        stim = ramp(48 * 2)
        for marker in (0, 1):
            for seq in (0, 0xFFFF):
                for ts in (0, 0xFFFFFFFF):
                    for ssrc in (0, 0xFFFFFFFF):
                        pkt = ref.rtp_encode(seq, ts, ssrc, stim, 2,
                                             marker=marker)
                        d = ref.rtp_decode(pkt, 2)
                        self.assertEqual(d["marker"], marker)
                        self.assertEqual(d["seq"], seq)
                        self.assertEqual(d["timestamp"], ts)
                        self.assertEqual(d["ssrc"], ssrc)
                        self.assertEqual(d["samples"], stim)

    def test_ten_channel_packet_fits_udp(self):
        pkt = ref.rtp_encode(1, 1, 1, ramp(48 * 10), 10)
        self.assertEqual(len(pkt), 1452)
        self.assertLessEqual(len(pkt), ref.UDP_MAX_BYTES)
        self.assertEqual(len(pkt) - ref.RTP_HDR_BYTES, 10 * 48 * 3)
        self.assertLessEqual(len(pkt) - ref.RTP_HDR_BYTES, ref.L24_MAX_BYTES)

    def test_encode_param_errors(self):
        stim = ramp(48)
        cases = [
            dict(channels=0), dict(channels=33), dict(channels=-1),
            dict(payload_type=-1), dict(payload_type=128),
            dict(marker=-1), dict(marker=2),
            dict(seq=-1), dict(seq=0x10000),
            dict(timestamp=-1), dict(timestamp=0x100000000),
            dict(ssrc=-1), dict(ssrc=0x100000000),
        ]
        for over in cases:
            kw = dict(seq=1, timestamp=1, ssrc=1, samples=stim, channels=1)
            kw.update(over)
            with self.subTest(over=over):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.rtp_encode(**kw)
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_encode_length_errors(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_encode(1, 1, 1, [], 2)
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_encode(1, 1, 1, [1, 2, 3], 2)
        self.assertEqual(cm.exception.code, "ERR_LENGTH")

    def test_encode_mtu_error(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_encode(1, 1, 1, ramp(48 * 11), 11)
        self.assertEqual(cm.exception.code, "ERR_MTU")

    def test_decode_bounds_version_param(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_decode(GOLDEN_RTP_2CH[:11], 2)
        self.assertEqual(cm.exception.code, "ERR_BOUNDS")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_decode(b"", 2)
        self.assertEqual(cm.exception.code, "ERR_BOUNDS")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_decode(b"\x40" + GOLDEN_RTP_2CH[1:], 2)
        self.assertEqual(cm.exception.code, "ERR_VERSION")
        for b0 in (0x81, 0xA0, 0x90):  # CC=1, X=1, P=1
            with self.subTest(b0=hex(b0)):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.rtp_decode(bytes([b0]) + GOLDEN_RTP_2CH[1:], 2)
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_decode_length_errors(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_decode(GOLDEN_RTP_2CH[:12], 2)  # header only
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_decode(GOLDEN_RTP_2CH + b"\x00", 2)  # trailing byte
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.rtp_decode(GOLDEN_RTP_2CH[:-1], 2)  # truncated sample
        self.assertEqual(cm.exception.code, "ERR_LENGTH")


class TestSapHashMtu(unittest.TestCase):
    def test_sap_hash_crc16(self):
        self.assertEqual(ref.sap_hash(b"123456789"), 0x29B1)
        self.assertEqual(ref.sap_hash(SDP48), 0xBD76)
        self.assertEqual(ref.sap_hash(SDP96), 0x7EA6)
        self.assertEqual(ref.sap_hash(bytearray(SDP48)), 0xBD76)

    def test_mtu_check_valid(self):
        for ch in range(1, ref.CH_MTU_MAX + 1):
            ref.mtu_check(48000, 1000, ch)
            ref.mtu_check(96000, 500, ch)

    def test_mtu_check_param_errors(self):
        for rate, ptime, ch in ((48000, 500, 2), (96000, 1000, 4),
                                (44100, 1000, 2), (48000, 1000, 0),
                                (48000, 1000, 33)):
            with self.subTest(rate=rate, ptime=ptime, ch=ch):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.mtu_check(rate, ptime, ch)
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_mtu_check_mtu_errors(self):
        for ch in range(11, ref.CH_MAX + 1):
            for rate, ptime in ((48000, 1000), (96000, 500)):
                with self.subTest(ch=ch, rate=rate):
                    with self.assertRaises(ref.Aes67Error) as cm:
                        ref.mtu_check(rate, ptime, ch)
                    self.assertEqual(cm.exception.code, "ERR_MTU")


class TestSdpEncode(unittest.TestCase):
    def test_golden_byte_exact(self):
        self.assertEqual(ref.sdp_encode(base_sdp()), SDP48)
        self.assertEqual(ref.sdp_encode(base_sdp(
            sess_id=0xFFFFFFFFFFFFFFFF, sess_version=2,
            origin_ip="192.168.1.11", name="DIY-Mixer B 96k",
            mcast_ip="239.69.0.2", ttl=16, port=5006, payload_type=97,
            sample_rate=96000, ptime_us=500, channels=4, ptp_domain=4,
            gm_id="00-1D-C1-FF-FE-AB-CD-EF", mediaclk_offset=96000,
            direction="recvonly")), SDP96)

    def test_ip_str_and_int_equivalence(self):
        a = ref.sdp_encode(base_sdp(origin_ip="192.168.1.10",
                                    mcast_ip="239.69.0.1"))
        b = ref.sdp_encode(base_sdp(origin_ip=0xC0A8010A,
                                    mcast_ip=0xEF450001))
        self.assertEqual(a, b)
        self.assertEqual(a, SDP48)

    def test_gm_id_normalized_uppercase(self):
        low = ref.sdp_encode(base_sdp(gm_id="00-1d-c1-ff-fe-12-34-56"))
        self.assertEqual(low, SDP48)

    def test_ptime_formatting(self):
        self.assertIn(b"a=ptime:1\r\n", ref.sdp_encode(base_sdp()))
        self.assertIn(b"a=ptime:0.5\r\n", ref.sdp_encode(base_sdp(
            sample_rate=96000, ptime_us=500)))

    def test_all_directions(self):
        for d in ref.DIRECTIONS:
            text = ref.sdp_encode(base_sdp(direction=d))
            self.assertIn(("a=%s\r\n" % d).encode("ascii"), text)
            self.assertEqual(ref.sdp_parse(text)["direction"], d)

    def test_length_guard(self):
        # ASSUMPTION: with all fields at their validated maxima the SDP text
        # stays under 512 bytes, so the >SDP_MAX_TEXT branch is exercised by
        # temporarily lowering the cap (restored in finally).
        longest = ref.sdp_encode(base_sdp(
            sess_id=0xFFFFFFFFFFFFFFFF, sess_version=0xFFFFFFFFFFFFFFFF,
            name="N" * (ref.SDP_NAME_MAX - 1), ttl=255, port=65535,
            payload_type=127, ptp_domain=255, mediaclk_offset=0xFFFFFFFF,
            channels=10, direction="sendrecv"))
        self.assertLessEqual(len(longest), ref.SDP_MAX_TEXT)
        old = ref.SDP_MAX_TEXT
        try:
            ref.SDP_MAX_TEXT = len(longest) - 1
            with self.assertRaises(ref.Aes67Error) as cm:
                ref.sdp_encode(base_sdp(
                    sess_id=0xFFFFFFFFFFFFFFFF,
                    sess_version=0xFFFFFFFFFFFFFFFF,
                    name="N" * (ref.SDP_NAME_MAX - 1), ttl=255, port=65535,
                    payload_type=127, ptp_domain=255,
                    mediaclk_offset=0xFFFFFFFF, channels=10,
                    direction="sendrecv"))
            self.assertEqual(cm.exception.code, "ERR_LENGTH")
        finally:
            ref.SDP_MAX_TEXT = old

    def test_ip_format_errors(self):
        for bad in ("239.69.0", "239.69.0.1.2", "239.69.0.01",
                    "239.69.0.256", "a.b.c.d", "239.69.0.-1",
                    "239.69.0.1 ", ""):
            for field in ("origin_ip", "mcast_ip"):
                with self.subTest(bad=bad, field=field):
                    with self.assertRaises(ref.Aes67Error) as cm:
                        ref.sdp_encode(base_sdp(**{field: bad}))
                    self.assertEqual(cm.exception.code, "ERR_FORMAT")

    def test_param_errors(self):
        cases = [
            dict(mcast_ip="192.168.1.5"), dict(mcast_ip=0xC0A80105),
            dict(mcast_ip="240.0.0.1"),
            dict(name=""), dict(name="N" * ref.SDP_NAME_MAX),
            dict(name="bad\tname"),
            dict(port=0), dict(port=65536),
            dict(payload_type=95), dict(payload_type=128),
            dict(ttl=0), dict(ttl=256),
            dict(ptp_domain=-1), dict(ptp_domain=256),
            dict(mediaclk_offset=-1), dict(mediaclk_offset=0x100000000),
            dict(gm_id="00-1D-C1-FF-FE-12-34"),
            dict(gm_id="GG-1D-C1-FF-FE-12-34-56"),
            dict(gm_id="001DC1FFFE123456"),
            dict(sess_id=-1), dict(sess_id=1 << 64),
            dict(sess_version=-1), dict(sess_version=1 << 64),
            dict(direction="duplex"),
        ]
        for over in cases:
            with self.subTest(over=over):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sdp_encode(base_sdp(**over))
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_mtu_error_propagates(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sdp_encode(base_sdp(channels=11))
        self.assertEqual(cm.exception.code, "ERR_MTU")


class TestSdpParse(unittest.TestCase):
    def test_golden_roundtrip(self):
        p48 = ref.sdp_parse(SDP48)
        self.assertEqual(
            (p48["sess_id"], p48["sess_version"], p48["sample_rate"],
             p48["channels"], p48["ptime_us"], p48["port"],
             p48["payload_type"], p48["direction"], p48["ptp_domain"],
             p48["mediaclk_offset"], p48["ttl"]),
            (12345, 1, 48000, 8, 1000, 5004, 96, "sendonly", 0, 0, 32))
        self.assertEqual(p48["origin_ip"], 0xC0A8010A)
        self.assertEqual(p48["mcast_ip"], 0xEF450001)
        self.assertEqual(p48["gm_id"], "00-1D-C1-FF-FE-12-34-56")
        self.assertEqual(p48["name"], "DIY-Mixer A")
        self.assertEqual(ref.sdp_encode(p48), SDP48)
        p96 = ref.sdp_parse(SDP96)
        self.assertEqual(
            (p96["sess_id"], p96["sample_rate"], p96["channels"],
             p96["ptime_us"], p96["ptp_domain"], p96["mediaclk_offset"]),
            (0xFFFFFFFFFFFFFFFF, 96000, 4, 500, 4, 96000))
        self.assertEqual(ref.sdp_encode(p96), SDP96)

    def test_bytes_and_str_equivalence(self):
        self.assertEqual(ref.sdp_parse(SDP48), ref.sdp_parse(SDP48.decode()))

    def test_lf_only_and_unknown_attribute(self):
        lf = SDP48.replace(b"\r\n", b"\n")
        self.assertEqual(ref.sdp_parse(lf), ref.sdp_parse(SDP48))
        extra = lf + b"a=source-filter:incl IN IP4 x\r\n"
        self.assertEqual(ref.sdp_parse(extra)["channels"], 8)

    def test_format_errors(self):
        t = SDP48.decode()
        cases = [
            t.replace("239.69.0.1", "239.69.0.999"),
            t.replace("239.69.0.1", "239.69.0.01"),
            t.replace("L24/48000/8", "L16/48000/8"),
            t.replace("s=DIY", "s=DI\tY"),
            t + "m=audio 5006 RTP/AVP 96\r\n",   # duplicate m= line
            t + "s=dup\r\n",                     # duplicate s= line
            t.replace("v=0\r\n", "v=0\r\nv=0\r\n", 1),
            t.replace("t=0 0", "x=0 0"),
            t.replace("o=- ", "o=-  12345"),     # empty username token
        ]
        for text in cases:
            with self.subTest(text=text[:60]):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sdp_parse(text)
                self.assertEqual(cm.exception.code, "ERR_FORMAT")

    def test_non_ascii_bytes(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sdp_parse(SDP48.replace(b"DIY-Mixer A", b"DIY-\xffMixer"))
        self.assertEqual(cm.exception.code, "ERR_FORMAT")

    def test_version_error(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sdp_parse(SDP48.decode().replace("v=0", "v=1", 1))
        self.assertEqual(cm.exception.code, "ERR_VERSION")

    def test_length_error(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sdp_parse("")
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sdp_parse(b"")
        self.assertEqual(cm.exception.code, "ERR_LENGTH")

    def test_missing_errors(self):
        t = SDP48.decode()
        for line in ("a=ts-refclk:ptp=IEEE1588-2008:"
                     "00-1D-C1-FF-FE-12-34-56:0\r\n",
                     "a=mediaclk:direct=0\r\n",
                     "a=sendonly\r\n",
                     "t=0 0\r\n"):
            with self.subTest(line=line):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sdp_parse(t.replace(line, ""))
                self.assertEqual(cm.exception.code, "ERR_MISSING")

    def test_param_errors(self):
        t = SDP48.decode()
        cases = [
            t.replace("239.69.0.1", "192.168.1.5"),  # non-multicast
            t.replace("/32", "/0"),
            t.replace("/32", "/256"),
            t.replace("m=audio 5004", "m=audio 0"),
            t.replace("m=audio 5004", "m=audio 70000"),
            t.replace("L24/48000/8", "L24/48000/0"),
            t.replace("L24/48000/8", "L24/48000/33"),
            t.replace("a=ptime:1", "a=ptime:2"),
            t.replace("a=ptime:1", "a=ptime:0.5"),  # rate/ptime mismatch
            t.replace("-34-56:0", "-34-56:1"),      # ts-refclk domain mismatch
            t.replace("a=clock-domain:PTPv2 0", "a=clock-domain:PTPv2 1"),
            t.replace("RTP/AVP 96", "RTP/AVP 97"),  # m= vs rtpmap mismatch
            t.replace("t=0 0", "t=1 2"),
            t.replace("a=clock-domain:PTPv2 0", "a=clock-domain:PTPv2 256"),
        ]
        for text in cases:
            with self.subTest(text=text[:60]):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sdp_parse(text)
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_mtu_error(self):
        t = SDP48.decode().replace("L24/48000/8", "L24/48000/11")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sdp_parse(t)
        self.assertEqual(cm.exception.code, "ERR_MTU")


class TestSap(unittest.TestCase):
    def test_roundtrip_announce_delete_str_int_ip(self):
        for msg_type, name in ((ref.SAP_ANNOUNCE, "ANNOUNCE"),
                               (ref.SAP_DELETE, "DELETE")):
            for ip in ("192.168.1.10", 0xC0A8010A):
                pkt = ref.sap_encode(msg_type, ref.sap_hash(SDP48), ip, SDP48)
                d = ref.sap_decode(pkt)
                self.assertEqual(d["version"], ref.SAP_VERSION)
                self.assertEqual(d["msg_type"], msg_type)
                self.assertEqual(d["msg_type_name"], name)
                self.assertEqual(d["msg_id_hash"], 0xBD76)
                self.assertEqual(d["origin_ip"], "192.168.1.10")
                self.assertEqual(d["sdp"], SDP48)
        self.assertEqual(
            ref.sap_encode(ref.SAP_ANNOUNCE, 0xBD76, "192.168.1.10", SDP48),
            GOLDEN_SAP48)
        self.assertEqual(
            ref.sap_encode(ref.SAP_DELETE, 0xBD76, "192.168.1.10", SDP48),
            bytes([0x24]) + GOLDEN_SAP48[1:])
        self.assertEqual(
            ref.sap_encode(ref.SAP_ANNOUNCE, 0x7EA6, "192.168.1.11", SDP96),
            GOLDEN_SAP96)

    def test_encode_param_errors(self):
        for msg_type in (2, -1, 255):
            with self.subTest(msg_type=msg_type):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sap_encode(msg_type, 0, "192.168.1.10", SDP48)
                self.assertEqual(cm.exception.code, "ERR_PARAM")
        for h in (-1, 0x10000):
            with self.subTest(hash=h):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sap_encode(ref.SAP_ANNOUNCE, h, "192.168.1.10", SDP48)
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_encode_bad_ip(self):
        # Malformed IPv4 text surfaces as ERR_FORMAT from the shared parser.
        for bad in ("256.1.1.1", "1.2.3", "1.2.3.04"):
            with self.subTest(bad=bad):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sap_encode(ref.SAP_ANNOUNCE, 0, bad, SDP48)
                self.assertEqual(cm.exception.code, "ERR_FORMAT")

    def test_encode_length_errors(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_encode(ref.SAP_ANNOUNCE, 0, "192.168.1.10", b"")
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_encode(ref.SAP_ANNOUNCE, 0, "192.168.1.10",
                           b"x" * (ref.SDP_MAX_TEXT + 1))
        self.assertEqual(cm.exception.code, "ERR_LENGTH")

    def test_decode_bounds(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_decode(GOLDEN_SAP48[:7])
        self.assertEqual(cm.exception.code, "ERR_BOUNDS")

    def test_decode_header_flag_errors(self):
        for byte, code in ((0x40, "ERR_VERSION"), (0x30, "ERR_ADDR_TYPE"),
                           (0x28, "ERR_FLAGS"), (0x22, "ERR_ENCRYPTED"),
                           (0x21, "ERR_COMPRESSED")):
            with self.subTest(byte=hex(byte)):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.sap_decode(bytes([byte]) + GOLDEN_SAP48[1:])
                self.assertEqual(cm.exception.code, code)
        b = bytearray(GOLDEN_SAP48)
        b[1] = 1
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_decode(b)
        self.assertEqual(cm.exception.code, "ERR_AUTH")

    def test_decode_mime_and_length_errors(self):
        b = bytearray(GOLDEN_SAP48)
        b[8] = ord("x")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_decode(b)
        self.assertEqual(cm.exception.code, "ERR_MIME")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_decode(GOLDEN_SAP48[:23])  # truncated MIME
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.sap_decode(GOLDEN_SAP48[:24])  # MIME only, no SDP body
        self.assertEqual(cm.exception.code, "ERR_LENGTH")


class TestPtp(unittest.TestCase):
    def test_golden_vectors_exact(self):
        self.assertEqual(ref.ptp_encode(
            "Sync", flags=ref.FLAG_TWO_STEP, clock_id=CLK, port=1, seq=1,
            log_interval=-3).hex().upper(), G_PTP_SYNC)
        self.assertEqual(ref.ptp_encode(
            "Follow_Up", correction_ns=12.5, clock_id=CLK, port=1, seq=1,
            log_interval=-3,
            timestamp=(0x000012345678, 123456789)).hex().upper(), G_PTP_FU)
        self.assertEqual(ref.ptp_encode(
            "Delay_Req", clock_id=CLK2, port=2, seq=7,
            log_interval=-3).hex().upper(), G_PTP_DREQ)
        self.assertEqual(ref.ptp_encode(
            "Delay_Resp", correction_ns=-25.75, clock_id=CLK, port=1, seq=7,
            log_interval=0x7F, timestamp=(0x0000ABCDEF01, 500000000),
            requesting_clock_id=CLK2, requesting_port=2).hex().upper(),
            G_PTP_DRESP)

    def test_decode_golden_fields(self):
        ds = ref.ptp_decode(bytes.fromhex(G_PTP_SYNC))
        self.assertEqual(ds["message_type_name"], "Sync")
        self.assertIs(ds["two_step"], True)
        self.assertEqual(ds["domain"], 0)
        self.assertEqual(ds["seq"], 1)
        self.assertEqual(ds["control"], 0)
        self.assertEqual(ds["log_interval"], -3)
        self.assertEqual(ds["origin_timestamp"], (0, 0))
        self.assertEqual(ds["clock_id"], CLK)
        self.assertEqual(ds["port"], 1)
        df = ref.ptp_decode(bytes.fromhex(G_PTP_FU))
        self.assertEqual(df["precise_origin_timestamp"],
                         (0x000012345678, 123456789))
        self.assertEqual(df["correction_ns"], 12.5)
        self.assertEqual(df["correction_raw"], 819200)
        dq = ref.ptp_decode(bytes.fromhex(G_PTP_DREQ))
        self.assertEqual(dq["message_type_name"], "Delay_Req")
        self.assertEqual(dq["seq"], 7)
        dr = ref.ptp_decode(bytes.fromhex(G_PTP_DRESP))
        self.assertEqual(dr["receive_timestamp"], (0x0000ABCDEF01, 500000000))
        self.assertEqual(dr["requesting_clock_id"], CLK2)
        self.assertEqual(dr["requesting_port"], 2)
        self.assertEqual(dr["correction_ns"], -25.75)
        self.assertEqual(dr["log_interval"], 0x7F)

    def test_roundtrip_all_types_str_and_numeric(self):
        for name, hx in (("Sync", G_PTP_SYNC), ("Follow_Up", G_PTP_FU),
                         ("Delay_Req", G_PTP_DREQ),
                         ("Delay_Resp", G_PTP_DRESP)):
            d = ref.ptp_decode(bytes.fromhex(hx))
            kw = {}
            if name == "Delay_Resp":
                kw = {"requesting_clock_id": d["requesting_clock_id"],
                      "requesting_port": d["requesting_port"]}
            ts = (d.get("origin_timestamp")
                  or d.get("precise_origin_timestamp")
                  or d.get("receive_timestamp"))
            for key in (name, ref.PTP_TYPES[name]):
                re_enc = ref.ptp_encode(
                    key, domain=d["domain"], flags=d["flags"],
                    correction_ns=d["correction_ns"], clock_id=d["clock_id"],
                    port=d["port"], seq=d["seq"],
                    log_interval=d["log_interval"], timestamp=ts, **kw)
                self.assertEqual(re_enc, bytes.fromhex(hx), name)

    def test_fractional_negative_correction(self):
        for corr in (12.5, -25.75, 0.0, -0.5):
            pkt = ref.ptp_encode("Follow_Up", correction_ns=corr,
                                 clock_id=CLK)
            d = ref.ptp_decode(pkt)
            self.assertEqual(d["correction_ns"], corr)
            self.assertEqual(d["correction_raw"], int(round(corr * 65536)))

    def test_transport_specific_flags_clock_id_forms(self):
        clk_bytes = bytes.fromhex(CLK)
        variants = [
            dict(clock_id=clk_bytes),
            dict(clock_id="00-1D-C1-FF-FE-12-34-56"),
            dict(clock_id="00:1D:C1:FF:FE:12:34:56"),
        ]
        for over in variants:
            pkt = ref.ptp_encode("Sync", transport_specific=3,
                                 flags=ref.FLAG_TWO_STEP | ref.FLAG_UNICAST,
                                 **over)
            self.assertEqual(pkt, ref.ptp_encode(
                "Sync", transport_specific=3,
                flags=ref.FLAG_TWO_STEP | ref.FLAG_UNICAST, clock_id=CLK))
            d = ref.ptp_decode(pkt)
            self.assertEqual(d["transport_specific"], 3)
            self.assertIs(d["two_step"], True)
            self.assertEqual(d["flags"],
                             ref.FLAG_TWO_STEP | ref.FLAG_UNICAST)
            self.assertEqual(d["clock_id"], CLK)

    def test_timestamp_and_interval_boundaries(self):
        pkt = ref.ptp_encode("Sync", timestamp=((1 << 48) - 1, 999999999),
                             log_interval=-128, clock_id=CLK)
        d = ref.ptp_decode(pkt)
        self.assertEqual(d["origin_timestamp"], ((1 << 48) - 1, 999999999))
        self.assertEqual(d["log_interval"], -128)
        pkt = ref.ptp_encode("Delay_Req", log_interval=127, clock_id=CLK)
        self.assertEqual(ref.ptp_decode(pkt)["log_interval"], 127)

    def test_decode_unknown_type_raw_body(self):
        body = bytes(range(12))
        pkt = ref.ptp_encode("Sync", clock_id=CLK)
        pkt = bytes([0x0B]) + pkt[1:3] + bytes([34 + len(body)]) + pkt[4:34] \
            + body
        d = ref.ptp_decode(pkt)
        self.assertEqual(d["message_type"], 0xB)
        self.assertEqual(d["message_type_name"], "0xB")
        self.assertEqual(d["body"], body)
        self.assertEqual(d["message_length"], len(pkt))
        self.assertNotIn("origin_timestamp", d)

    def test_encode_param_errors(self):
        cases = [
            dict(msg_type="Announce"), dict(msg_type=0xB), dict(msg_type=-1),
            dict(msg_type="Sync", domain=256), dict(msg_type="Sync", domain=-1),
            dict(msg_type="Sync", flags=0x10000),
            dict(msg_type="Sync", port=0x10000),
            dict(msg_type="Sync", seq=0x10000),
            dict(msg_type="Sync", log_interval=-129),
            dict(msg_type="Sync", log_interval=128),
            dict(msg_type="Sync", transport_specific=16),
            dict(msg_type="Sync", clock_id=b"\x00" * 7),
            dict(msg_type="Sync", clock_id=b"\x00" * 9),
            dict(msg_type="Sync", clock_id="00-1D-C1-FF-FE-12-34"),
            dict(msg_type="Sync", clock_id="001DC1FFFE12345678"),
            dict(msg_type="Sync", timestamp=(0, 1000000000)),
            dict(msg_type="Sync", timestamp=(1 << 48, 0)),
            dict(msg_type="Sync", timestamp=(-1, 0)),
            dict(msg_type="Delay_Resp"),
            dict(msg_type="Delay_Resp", requesting_port=0x10000,
                 requesting_clock_id=CLK2),
            dict(msg_type="Sync", correction_ns=1e15),
            dict(msg_type="Sync", correction_ns=-1e15),
        ]
        for kw in cases:
            with self.subTest(kw=kw):
                with self.assertRaises(ref.Aes67Error) as cm:
                    ref.ptp_encode(**kw)
                self.assertEqual(cm.exception.code, "ERR_PARAM")

    def test_decode_bounds_version_length(self):
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.ptp_decode(bytes.fromhex(G_PTP_SYNC)[:33])
        self.assertEqual(cm.exception.code, "ERR_BOUNDS")
        b = bytearray.fromhex(G_PTP_SYNC)
        b[1] = 1
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.ptp_decode(b)
        self.assertEqual(cm.exception.code, "ERR_VERSION")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.ptp_decode(bytes.fromhex(G_PTP_SYNC) + b"\x00")
        self.assertEqual(cm.exception.code, "ERR_LENGTH")
        b = bytearray.fromhex(G_PTP_SYNC)  # known-type body size mismatch
        b[2:4] = (34 + 11).to_bytes(2, "big")
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.ptp_decode(bytes(b) + b"\x00")
        self.assertEqual(cm.exception.code, "ERR_LENGTH")

    def test_decode_ns_param_error(self):
        b = bytearray.fromhex(G_PTP_FU)
        b[40] = 0x77  # ns MSB -> >= 1e9
        with self.assertRaises(ref.Aes67Error) as cm:
            ref.ptp_decode(b)
        self.assertEqual(cm.exception.code, "ERR_PARAM")


class TestVectorsAndSelfTest(unittest.TestCase):
    def test_vectors_decode_and_golden(self):
        vv = ref.vectors()
        self.assertEqual(set(vv), {
            "rtp_48k_8ch_1ms", "rtp_96k_4ch_0p5ms", "sap_announce_48k",
            "sap_announce_96k", "sap_delete_48k", "ptp_sync",
            "ptp_follow_up", "ptp_delay_req", "ptp_delay_resp"})
        self.assertEqual(vv["sap_announce_48k"]["hex"],
                         GOLDEN_SAP48.hex().upper())
        self.assertEqual(vv["sap_announce_96k"]["hex"],
                         GOLDEN_SAP96.hex().upper())
        self.assertEqual(vv["sap_delete_48k"]["hex"],
                         ("24" + GOLDEN_SAP48.hex()[2:]).upper())
        self.assertEqual(vv["ptp_sync"]["hex"], G_PTP_SYNC)
        self.assertEqual(vv["ptp_follow_up"]["hex"], G_PTP_FU)
        self.assertEqual(vv["ptp_delay_req"]["hex"], G_PTP_DREQ)
        self.assertEqual(vv["ptp_delay_resp"]["hex"], G_PTP_DRESP)
        for name, v in vv.items():
            raw = bytes.fromhex(v["hex"])
            with self.subTest(name=name):
                if name.startswith("rtp_"):
                    dd = ref.rtp_decode(raw, v["meta"]["channels"])
                    self.assertEqual(dd["frames"], 48)
                    self.assertLessEqual(len(raw), ref.UDP_MAX_BYTES)
                elif name.startswith("sap_"):
                    dd = ref.sap_decode(raw)
                    if dd["msg_type"] == ref.SAP_ANNOUNCE:
                        ref.sdp_parse(dd["sdp"])
                elif name.startswith("ptp_"):
                    ref.ptp_decode(raw)

    def test_self_test_passes(self):
        ref.self_test()


class TestCli(unittest.TestCase):
    def test_self_test_cli(self):
        r = run_cli("--self-test")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("AES67_RTP_CODEC: PASS", r.stdout)

    def test_no_args_exits_2(self):
        r = run_cli()
        self.assertEqual(r.returncode, 2)

    def test_vectors_json(self):
        r = run_cli("--vectors")
        self.assertEqual(r.returncode, 0, r.stderr)
        vv = json.loads(r.stdout)
        self.assertEqual(set(vv), set(ref.vectors()))
        for name, v in vv.items():
            self.assertEqual(v, ref.vectors()[name])
            self.assertIn("hex", v)
            self.assertIn("meta", v)

    def test_decode_rtp_json(self):
        r = run_cli("--decode-rtp", GOLDEN_RTP_2CH.hex(), "--channels", "2")
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["seq"], 0x1234)
        self.assertEqual(d["timestamp"], 0x0001E240)
        self.assertEqual(d["ssrc"], 0xDEADBEEF)
        self.assertEqual(d["samples"], [1, -2, 8388607, -8388607])
        self.assertEqual(d["frames"], 2)

    def test_decode_sap_json(self):
        r = run_cli("--decode-sap", GOLDEN_SAP48.hex())
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["msg_type"], ref.SAP_ANNOUNCE)
        self.assertEqual(d["msg_id_hash"], 0xBD76)
        self.assertEqual(d["origin_ip"], "192.168.1.10")
        self.assertEqual(d["sdp"].encode("ascii"), SDP48)

    def test_decode_ptp_json(self):
        r = run_cli("--decode-ptp", G_PTP_SYNC)
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["message_type_name"], "Sync")
        self.assertIs(d["two_step"], True)
        self.assertEqual(d["clock_id"], CLK)
        body = bytes(range(12))
        pkt = bytes([0x0B, 0x02]) + (34 + len(body)).to_bytes(2, "big") \
            + bytes.fromhex(G_PTP_SYNC)[4:34] + body
        r = run_cli("--decode-ptp", pkt.hex())
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["message_type_name"], "0xB")
        self.assertEqual(bytes.fromhex(d["body"]), body)

    def test_emit_vectors(self):
        with tempfile.TemporaryDirectory() as td:
            r = run_cli("--emit-vectors", td)
            self.assertEqual(r.returncode, 0, r.stderr)
            vv = ref.vectors()
            names = sorted(os.listdir(td))
            self.assertEqual(names, sorted(
                [n + ".hex" for n in vv] + ["manifest.json"]))
            for name, v in vv.items():
                raw = bytes.fromhex(v["hex"])
                with open(os.path.join(td, name + ".hex")) as f:
                    lines = f.read().splitlines()
                self.assertEqual(len(lines), len(raw))
                self.assertEqual(bytes(int(x, 16) for x in lines), raw)
            with open(os.path.join(td, "manifest.json")) as f:
                manifest = json.load(f)
            self.assertEqual(manifest, {k: v["meta"] for k, v in vv.items()})


if __name__ == "__main__":
    unittest.main()