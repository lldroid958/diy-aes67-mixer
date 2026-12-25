"""Offline unit tests for tools/gate_b1_capture.py (Gate B1 host capture harness).

No serial hardware or pyserial is required: every test exercises the pure-Python
protocol / helper layer, an in-memory reader callable, or the numpy-backed
LoopbackDevice. Run with:  python -m unittest -v tools/test_gate_b1_capture.py
"""
import contextlib
import io
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import gate_b1_capture as g


def ref_crc8(data):
    # Independent CRC-8 (poly 0x07, init 0, no reflect/xorout) via polynomial
    # long division over the whole message, structurally different from the
    # harness's per-byte shift loop. Used to cross-check g.crc8.
    if not data:
        return 0
    rem = int.from_bytes(bytes(data), "big") << 8
    poly = 0x107  # x^8 + x^2 + x + 1
    for i in range(len(data) * 8 + 7, 7, -1):
        if rem & (1 << i):
            rem ^= poly << (i - 8)
    return rem & 0xFF


class Stream:
    """Deterministic in-memory reader callable for read_packet.

    fragment=1 pulls one byte per underlying read and loops to fulfil n
    (fragmented transport); fragment=0 reads n at once. A short/truncated
    stream raises ProtoError exactly like SerialLink._read.
    """

    def __init__(self, data, fragment=0):
        self.buf = bytes(data)
        self.pos = 0
        self.fragment = fragment

    def __call__(self, n):
        out = b""
        while len(out) < n:
            avail = len(self.buf) - self.pos
            take = min(self.fragment or n, n - len(out), avail)
            if take <= 0:
                raise g.ProtoError("serial timeout (%d/%d bytes)" % (len(out), n))
            out += self.buf[self.pos:self.pos + take]
            self.pos += take
        return out


class Crc8Tests(unittest.TestCase):
    def test_known_vectors(self):
        # ASSUMPTION: canonical CRC-8/0x07 (CRC-8/SMBUS) check values.
        known = {
            b"": 0x00,
            b"\x00": 0x00,
            b"\x01": 0x07,
            b"\x02": 0x0E,
            b"\x03": 0x09,
            b"123456789": 0xF4,
        }
        for data, want in known.items():
            self.assertEqual(g.crc8(data), want, "crc8(%r)" % data)

    def test_matches_independent_reference(self):
        for ln in (0, 1, 2, 5, 16, 64, 300, 1024):
            data = bytes((i * 37 + ln) & 0xFF for i in range(ln))
            self.assertEqual(g.crc8(data), ref_crc8(data), "len=%d" % ln)

    def test_single_byte_all_values(self):
        for b in range(256):
            self.assertEqual(g.crc8(bytes([b])), ref_crc8(bytes([b])))


class PacketRoundTripTests(unittest.TestCase):
    def test_every_opcode_empty_payload(self):
        for op in range(g.OP_PING, g.OP_STATUS + 1):
            o, s, p = g.parse_packet(g.enc_packet(op, 0xA5))
            self.assertEqual((o, s, p), (op, 0xA5, b""))

    def test_every_opcode_varied_payloads(self):
        for op in range(g.OP_PING, g.OP_STATUS + 1):
            for ln in (0, 1, 5, 300):
                payload = bytes((i * 37 + op) & 0xFF for i in range(ln))
                o, s, p = g.parse_packet(g.enc_packet(op, 0x5A, payload))
                self.assertEqual((o, s, p), (op, 0x5A, payload))

    def test_large_payload_1024(self):
        payload = bytes((i * 13 + 7) & 0xFF for i in range(1024))
        o, s, p = g.parse_packet(g.enc_packet(g.OP_LOAD_PATTERN, 0x11, payload))
        self.assertEqual((o, s, p), (g.OP_LOAD_PATTERN, 0x11, payload))

    def test_seq_is_masked_to_byte(self):
        o, s, p = g.parse_packet(g.enc_packet(g.OP_PING, 0x1FF, b""))
        self.assertEqual(s, 0xFF)

    def test_max_length_boundary(self):
        payload = bytes(0xFFFF)
        pkt = g.enc_packet(g.OP_STATUS, 1, payload)
        self.assertEqual(len(pkt), 6 + 0xFFFF)
        self.assertEqual(g.parse_packet(pkt)[2], payload)


class PacketErrorTests(unittest.TestCase):
    def test_payload_too_long(self):
        with self.assertRaises(g.ProtoError):
            g.enc_packet(g.OP_PING, 0, bytes(0x10000))

    def test_short_packet(self):
        for n in range(0, 6):
            with self.assertRaises(g.ProtoError):
                g.parse_packet(bytes(n))

    def test_bad_magic(self):
        pkt = bytearray(g.enc_packet(g.OP_PING, 1, b"abc"))
        pkt[0] = 0x00
        with self.assertRaises(g.ProtoError):
            g.parse_packet(pkt)

    def test_length_mismatch_truncated(self):
        pkt = g.enc_packet(g.OP_PING, 1, b"abc")
        with self.assertRaises(g.ProtoError):
            g.parse_packet(pkt[:-1])

    def test_length_mismatch_extended(self):
        pkt = g.enc_packet(g.OP_PING, 1, b"abc")
        with self.assertRaises(g.ProtoError):
            g.parse_packet(pkt + b"\x00")

    def test_corrupted_crc(self):
        pkt = bytearray(g.enc_packet(g.OP_PING, 1, b"abc"))
        pkt[-1] ^= 0x01
        with self.assertRaises(g.ProtoError):
            g.parse_packet(pkt)

    def test_corrupted_payload_detected_by_crc(self):
        pkt = bytearray(g.enc_packet(g.OP_PING, 1, b"abc"))
        pkt[6] ^= 0x01
        with self.assertRaises(g.ProtoError):
            g.parse_packet(pkt)


class ReadPacketTests(unittest.TestCase):
    def test_whole_read(self):
        pkt = g.enc_packet(g.OP_STATUS, 0x22, b"hello")
        op, seq, pl = g.read_packet(Stream(pkt))
        self.assertEqual((op, seq, pl), (g.OP_STATUS, 0x22, b"hello"))

    def test_fragmented_one_byte_reads(self):
        payload = bytes((i * 11) & 0xFF for i in range(517))
        pkt = g.enc_packet(g.OP_READ_CAPTURE, 0x33, payload)
        op, seq, pl = g.read_packet(Stream(pkt, fragment=1))
        self.assertEqual((op, seq, pl), (g.OP_READ_CAPTURE, 0x33, payload))

    def test_empty_payload_fragmented(self):
        pkt = g.enc_packet(g.OP_PING, 0x44)
        self.assertEqual(g.read_packet(Stream(pkt, fragment=1)), (g.OP_PING, 0x44, b""))

    def test_truncated_header_raises(self):
        pkt = g.enc_packet(g.OP_PING, 1, b"abc")
        with self.assertRaises(g.ProtoError):
            g.read_packet(Stream(pkt[:3]))

    def test_truncated_body_raises(self):
        pkt = g.enc_packet(g.OP_PING, 1, b"abcdef")
        with self.assertRaises(g.ProtoError):
            g.read_packet(Stream(pkt[:-2]))

    def test_bad_magic_raises(self):
        pkt = bytearray(g.enc_packet(g.OP_PING, 1))
        pkt[0] = 0x00
        with self.assertRaises(g.ProtoError):
            g.read_packet(Stream(pkt))

    def test_bad_crc_raises(self):
        pkt = bytearray(g.enc_packet(g.OP_PING, 1, b"xyz"))
        pkt[-1] ^= 0xFF
        with self.assertRaises(g.ProtoError):
            g.read_packet(Stream(pkt))


class HelperTests(unittest.TestCase):
    def test_s24_u24_roundtrip(self):
        for v in (-8388608, -123456, -1, 0, 1, 123, 8388607):
            self.assertEqual(g.s24(g.u24(v)), v)
            self.assertEqual(len(g.u24(v)), 3)

    def test_s32_u32_roundtrip(self):
        for v in (-2147483648, -655360, -1, 0, 1, 32767, 2147483647):
            self.assertEqual(g.s32(g.u32(v)), v)
            self.assertEqual(len(g.u32(v)), 4)

    def test_w40(self):
        self.assertEqual(len(g.w40(8282906490)), 5)
        self.assertEqual(int.from_bytes(g.w40(8282906490), "little") & ((1 << 35) - 1),
                         8282906490)
        self.assertEqual(int.from_bytes(g.w40(-655360), "little") & ((1 << 35) - 1),
                         (-655360) & ((1 << 35) - 1))

    def test_u16(self):
        self.assertEqual(g.u16(0x1234), b"\x34\x12")
        self.assertEqual(g.u16(0), b"\x00\x00")

    def test_clamp(self):
        self.assertEqual(g.clamp(10**9), g.DMAX)
        self.assertEqual(g.clamp(-10**9), -g.DMAX)
        self.assertEqual(g.clamp(123), 123)

    def test_cfg_record_lengths(self):
        self.assertEqual(len(g.cfg_write(0, 0, 0, 0, 0, 8282906490)), 13)
        self.assertEqual(len(g.cfg_commit(2, 0, 0)), 13)
        recs = [g.cfg_write(2, d, 0, d, 0, 1 << 30) for d in range(4)]
        recs.append(g.cfg_commit(2, 0, 0))
        self.assertEqual(g.cfg_payload(recs), g.u16(5) + b"".join(recs))

    def test_capture_record_size(self):
        self.assertEqual(g.cap_record_bytes(4, 4), 3 * 4 + 1 + 1 + 4 * 4)

    def test_capture_pack_parse_roundtrip(self):
        fr = dict(y=[-8388607, 0, 123, 8388607], sf=0x5, ss=0xA,
                  gr=[-100, 0, 32767, -32768])
        rec = g.pack_capture_frame(fr, 4, 4)
        self.assertEqual(len(rec), g.cap_record_bytes(4, 4))
        self.assertEqual(g.parse_capture(rec, 4, 4, 1)[0], fr)

    def test_parse_capture_length_mismatch(self):
        with self.assertRaises(g.ProtoError):
            g.parse_capture(b"\x00" * 5, 4, 4, 1)

    def test_compare_capture(self):
        exp = dict(y=[[1, 2, 3, 4]], f=[0], s=[0], gr=[[5, 6, 7, 8]])
        good = [dict(y=[1, 2, 3, 4], sf=0, ss=0, gr=[5, 6, 7, 8])]
        self.assertEqual(g.compare_capture(good, exp, 4, 4), [])
        bad = [dict(y=[1, 2, 3, 9], sf=0, ss=0, gr=[5, 6, 7, 8])]
        self.assertTrue(g.compare_capture(bad, exp, 4, 4))

    def test_stim_frames_deterministic_and_identity_clamp(self):
        a = g.stim_frames(8, "identity", 4)
        b = g.stim_frames(8, "identity", 4)
        self.assertEqual(a, b)
        self.assertEqual(a[0][0], -8388608)

    def test_check_resp(self):
        g._check_resp(g.OP_PING, 5, g.OP_PING | 0x80, 5, bytes([g.ST_OK]))
        with self.assertRaises(g.ProtoError):
            g._check_resp(g.OP_PING, 5, g.OP_PING, 5, bytes([g.ST_OK]))
        with self.assertRaises(g.ProtoError):
            g._check_resp(g.OP_PING, 5, g.OP_PING | 0x80, 6, bytes([g.ST_OK]))
        with self.assertRaises(g.ProtoError):
            g._check_resp(g.OP_PING, 5, g.OP_PING | 0x80, 5, bytes([g.ST_CRC]))

    def test_dump_roundtrip(self):
        cap = [dict(y=[1, -2, 3, -4], sf=1, ss=2, gr=[-5, 6, -7, 8]),
               dict(y=[0, 0, 0, 0], sf=0, ss=0, gr=[0, 0, 0, 0])]
        with tempfile.TemporaryDirectory() as td:
            dp = Path(td) / "dump.txt"
            g.write_dump(dp, "active", cap, 4, 4, 4, 48000)
            geom, cap2 = g.read_dump(dp)
        self.assertEqual(geom["set"], "active")
        self.assertEqual(geom["frames"], 2)
        self.assertEqual(cap2, cap)

    def test_dry_run_request(self):
        dev = g.DryRun(4, 4, 4)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            op, seq, pl = dev.request(g.OP_PING, 9)
        self.assertEqual(op, g.OP_PING | 0x80)
        self.assertEqual(seq, 9)
        self.assertEqual(pl[0], g.ST_OK)
        self.assertEqual(dev.count, 1)


class LoopbackFlowTests(unittest.TestCase):
    """Offline end-to-end flow through LoopbackDevice (no serial / pyserial)."""

    def _run(self, name, n):
        dev = g.LoopbackDevice()
        v = g.build_set(name, n, 48000, 4, 4, 4)
        dev.program(v)
        cap, sat = g.run_flow(dev, v, 4, 4, 4, 256, 48000, verbose=False)
        exp = g.expected_capture(v["frames"], v["strips"], v["comps"], v["G"],
                                 48000, 4, 4, 4, 96)
        self.assertEqual(g.compare_capture(cap, exp, 4, 4), [])
        return cap, sat, exp

    def test_identity_flow_zero_mismatches(self):
        cap, sat, exp = self._run("identity", 8)
        self.assertEqual(sat, 0)
        self.assertEqual(len(cap), 8)

    def test_active_flow_zero_mismatches(self):
        cap, sat, exp = self._run("active", 8)
        self.assertEqual(len(cap), 8)
        self.assertTrue(any(any(r) for r in exp["gr"]))


class SelfTestTests(unittest.TestCase):
    def test_builtin_self_test_passes(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = g.self_test()
        self.assertEqual(rc, 0)
        self.assertIn("SELF-TEST: PASS", buf.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
