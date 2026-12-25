#!/usr/bin/env python3
"""GAP-05 standalone pure-Python regression tests for tools/dfac_codec.py.

Stdlib-only (Python 3.12+): no C compiler, no third-party packages, no
network. Covers protocol constants, CRC-16/CCITT-FALSE, the three shared
golden frames, encode/decode round-trips and exact DfacError codes, the
fixed v1 payload pack/unpack helpers, self_test(), and CLI smoke tests.

Usage:
    python -m unittest tools/test_dfac_codec.py -v
    python tools/test_dfac_codec.py
"""
from __future__ import annotations

import binascii
import contextlib
import io
import json
import struct
import subprocess
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import dfac_codec as codec  # noqa: E402

CODEC_PATH = REPO_ROOT / "tools" / "dfac_codec.py"

# ASSUMPTION: per-CLI-subprocess wall-clock cap; generous for cold Windows
# process startup, far above the observed <1 s runtime.
CLI_TIMEOUT_S = 30

# Golden vectors embedded in dfac_codec.py self_test() (shared byte-for-byte
# with firmware/ch32h417/test_stack_dfac.c).
GOLDEN_SCENE_HEX = "DFAC1309000000650102000A03010000000A00000007F7E6"
GOLDEN_HB_HEX = "DFAC1008000000010102000A00010000002A00000007E2F8"
GOLDEN_ACK_HEX = "DFAC15080000000502010006000000650003D33F"

ALL_MSG_TYPES = (
    codec.MSG_HEARTBEAT, codec.MSG_PARAM_SET, codec.MSG_PARAM_SYNC,
    codec.MSG_SCENE_RELAY, codec.MSG_METER_TELEM, codec.MSG_ACK, codec.MSG_NACK,
)


def run_cli(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(CODEC_PATH), *args],
        capture_output=True, text=True, timeout=CLI_TIMEOUT_S, cwd=REPO_ROOT,
    )


class DfacTestCase(unittest.TestCase):
    def assertDfacError(self, code: str, fn, *args, **kwargs) -> None:
        with self.assertRaises(codec.DfacError) as cm:
            fn(*args, **kwargs)
        self.assertEqual(cm.exception.code, code)


class TestConstants(DfacTestCase):
    def test_protocol_constants(self) -> None:
        self.assertEqual(codec.MAGIC, 0xDFAC)
        self.assertEqual(codec.VERSION, 1)
        self.assertEqual(codec.UDP_PORT, 57260)
        self.assertEqual(codec.HEADER_BYTES, 12)
        self.assertEqual(codec.CRC_BYTES, 2)
        self.assertEqual(codec.MAX_PAYLOAD, 64)

    def test_message_ids_and_names(self) -> None:
        self.assertEqual(
            (codec.MSG_HEARTBEAT, codec.MSG_PARAM_SET, codec.MSG_PARAM_SYNC,
             codec.MSG_SCENE_RELAY, codec.MSG_METER_TELEM, codec.MSG_ACK,
             codec.MSG_NACK),
            (0, 1, 2, 3, 4, 5, 6),
        )
        self.assertEqual(codec.MSG_NAMES, {
            0: "HEARTBEAT", 1: "PARAM_SET", 2: "PARAM_SYNC", 3: "SCENE_RELAY",
            4: "METER_TELEM", 5: "ACK", 6: "NACK",
        })

    def test_payload_byte_sizes(self) -> None:
        self.assertEqual(codec.HEARTBEAT_BYTES, 10)
        self.assertEqual(codec.PARAM_BYTES, 8)
        self.assertEqual(codec.SCENE_BYTES, 10)
        self.assertEqual(codec.METER_BYTES, 8)
        self.assertEqual(codec.ACK_BYTES, 6)

    def test_flag_bitmasks(self) -> None:
        self.assertEqual(codec.FLAG_REQ_ACK, 0x01)
        self.assertEqual(codec.FLAG_IS_RETRY, 0x02)
        self.assertEqual(codec.FLAG_SAFE_FALLBACK, 0x04)
        self.assertEqual(codec.FLAG_CRC16, 0x08)
        self.assertEqual(codec.FLAG_RESERVED_MASK, 0xF0)
        defined = (codec.FLAG_REQ_ACK | codec.FLAG_IS_RETRY
                   | codec.FLAG_SAFE_FALLBACK | codec.FLAG_CRC16)
        self.assertEqual(defined & codec.FLAG_RESERVED_MASK, 0)

    def test_gain_limits(self) -> None:
        self.assertEqual(codec.GAIN_MIN_X10, -80)
        self.assertEqual(codec.GAIN_MAX_X10, 650)

    def test_status_table(self) -> None:
        self.assertEqual(codec.STATUS, {
            0: "OK", 1: "ERR_NULL", 2: "ERR_BOUNDS", 3: "ERR_MAGIC",
            4: "ERR_VERSION", 5: "ERR_TYPE", 6: "ERR_FLAGS", 7: "ERR_LENGTH",
            8: "ERR_CRC", 9: "ERR_PARAM", 10: "ERR_BUSY", 11: "ERR_NO_SPACE",
            12: "ERR_HW", 13: "ST_DUPLICATE", 14: "ST_STALE",
            15: "ST_INTERLOCK", 16: "ST_LINK_LOST", 17: "ST_STALE_EPOCH",
            18: "ST_IGNORED", 19: "ST_RESUMED", 20: "ST_PROTO", 21: "ST_NOOP",
        })
        self.assertEqual(codec.STATUS[0], "OK")
        self.assertEqual(codec.STATUS[15], "ST_INTERLOCK")
        self.assertEqual(codec.STATUS[16], "ST_LINK_LOST")
        self.assertEqual(codec.STATUS[21], "ST_NOOP")


class TestCrc16(DfacTestCase):
    def test_check_vector(self) -> None:
        self.assertEqual(codec.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_binascii_oracle_cross_check(self) -> None:
        lengths = list(range(0, 80)) + [127, 128, 255, 256, 1024]
        for n in lengths:
            data = bytes((i * 7 + 3) & 0xFF for i in range(n))
            self.assertEqual(codec.crc16_ccitt_false(data),
                             binascii.crc_hqx(data, 0xFFFF), f"len={n}")
        self.assertEqual(codec.crc16_ccitt_false(b""), 0xFFFF)

    def test_single_bit_flip_changes_crc(self) -> None:
        for data in (b"123456789", bytes(range(64))):
            base = codec.crc16_ccitt_false(data)
            for i in range(len(data)):
                for bit in range(8):
                    flipped = bytearray(data)
                    flipped[i] ^= 1 << bit
                    self.assertNotEqual(codec.crc16_ccitt_false(flipped), base,
                                        f"byte {i} bit {bit}")


class TestGoldenFrames(DfacTestCase):
    def test_scene_relay_golden(self) -> None:
        golden = bytes.fromhex(GOLDEN_SCENE_HEX)
        payload = bytes.fromhex("03010000000A00000007")
        frame = codec.encode(codec.MSG_SCENE_RELAY,
                             codec.FLAG_REQ_ACK | codec.FLAG_CRC16,
                             101, 1, 2, payload)
        self.assertEqual(frame, golden)
        d = codec.decode(golden)
        self.assertEqual(d, {
            "magic": 0xDFAC, "ver": 1, "type": 3, "type_name": "SCENE_RELAY",
            "flags": 0x09, "seq": 101, "src": 1, "dst": 2, "payload_len": 10,
            "payload": payload, "crc_present": True, "crc": 0xF7E6,
        })
        self.assertEqual(codec.unpack_scene(d["payload"]), {
            "channel": 3, "k_line": 1, "k_48v": 0, "k_xfmr_sel": 0,
            "preamp_gain_db_x10": 10, "epoch_id": 7,
        })

    def test_heartbeat_golden(self) -> None:
        golden = bytes.fromhex(GOLDEN_HB_HEX)
        payload = bytes.fromhex("00010000002A00000007")
        frame = codec.encode(codec.MSG_HEARTBEAT, codec.FLAG_CRC16,
                             1, 1, 2, payload)
        self.assertEqual(frame, golden)
        d = codec.decode(golden)
        self.assertEqual(d, {
            "magic": 0xDFAC, "ver": 1, "type": 0, "type_name": "HEARTBEAT",
            "flags": 0x08, "seq": 1, "src": 1, "dst": 2, "payload_len": 10,
            "payload": payload, "crc_present": True, "crc": 0xE2F8,
        })
        self.assertEqual(codec.unpack_heartbeat(d["payload"]), {
            "role": 0, "state": 1, "boot_id": 42, "epoch": 7,
        })

    def test_ack_golden(self) -> None:
        golden = bytes.fromhex(GOLDEN_ACK_HEX)
        payload = bytes.fromhex("000000650003")
        frame = codec.encode(codec.MSG_ACK, codec.FLAG_CRC16, 5, 2, 1, payload)
        self.assertEqual(frame, golden)
        d = codec.decode(golden)
        self.assertEqual(d, {
            "magic": 0xDFAC, "ver": 1, "type": 5, "type_name": "ACK",
            "flags": 0x08, "seq": 5, "src": 2, "dst": 1, "payload_len": 6,
            "payload": payload, "crc_present": True, "crc": 0xD33F,
        })
        self.assertEqual(codec.unpack_ack(d["payload"]), {
            "ack_seq": 101, "status": 0, "status_name": "OK", "orig_type": 3,
        })


class TestEncodeDecodeRoundTrip(DfacTestCase):
    FLAG_SETS = (
        0,
        codec.FLAG_REQ_ACK,
        codec.FLAG_IS_RETRY,
        codec.FLAG_SAFE_FALLBACK,
        codec.FLAG_CRC16,
        codec.FLAG_REQ_ACK | codec.FLAG_CRC16,
        codec.FLAG_IS_RETRY | codec.FLAG_CRC16,
        codec.FLAG_SAFE_FALLBACK | codec.FLAG_CRC16,
        codec.FLAG_REQ_ACK | codec.FLAG_IS_RETRY | codec.FLAG_SAFE_FALLBACK,
        codec.FLAG_REQ_ACK | codec.FLAG_IS_RETRY | codec.FLAG_SAFE_FALLBACK
        | codec.FLAG_CRC16,
    )

    def test_all_types_all_flag_combinations(self) -> None:
        payloads = {
            codec.MSG_HEARTBEAT: codec.pack_heartbeat(0, 1, 42, 7),
            codec.MSG_PARAM_SET: codec.pack_param(0x1234, 5, -123456),
            codec.MSG_PARAM_SYNC: codec.pack_param(0x1234, 5, -123456),
            codec.MSG_SCENE_RELAY: codec.pack_scene(3, 1, 0, 0, 10, 7),
            codec.MSG_METER_TELEM: codec.pack_meter(9, 1, -235, -120, 7),
            codec.MSG_ACK: codec.pack_ack(101, 0, codec.MSG_SCENE_RELAY),
            codec.MSG_NACK: codec.pack_ack(101, 15, codec.MSG_SCENE_RELAY),
        }
        for t in ALL_MSG_TYPES:
            pl = payloads[t]
            for flags in self.FLAG_SETS:
                with self.subTest(type=t, flags=flags):
                    frame = codec.encode(t, flags, 0x12345678, 1, 2, pl)
                    crc_on = bool(flags & codec.FLAG_CRC16)
                    self.assertEqual(
                        len(frame),
                        codec.HEADER_BYTES + len(pl)
                        + (codec.CRC_BYTES if crc_on else 0))
                    d = codec.decode(frame)
                    self.assertEqual(d["magic"], codec.MAGIC)
                    self.assertEqual(d["ver"], codec.VERSION)
                    self.assertEqual(d["type"], t)
                    self.assertEqual(d["type_name"], codec.MSG_NAMES[t])
                    self.assertEqual(d["flags"], flags)
                    self.assertEqual(d["seq"], 0x12345678)
                    self.assertEqual(d["src"], 1)
                    self.assertEqual(d["dst"], 2)
                    self.assertEqual(d["payload"], pl)
                    self.assertEqual(d["payload_len"], len(pl))
                    self.assertEqual(d["crc_present"], crc_on)
                    if crc_on:
                        self.assertEqual(
                            d["crc"],
                            codec.crc16_ccitt_false(
                                frame[:codec.HEADER_BYTES + len(pl)]))
                        self.assertEqual(
                            frame[-codec.CRC_BYTES:],
                            struct.pack(">H", d["crc"]))
                    else:
                        self.assertIsNone(d["crc"])

    def test_empty_and_max_payload(self) -> None:
        for pl in (b"", bytes(range(codec.MAX_PAYLOAD))):
            for flags in (0, codec.FLAG_CRC16):
                with self.subTest(payload_len=len(pl), flags=flags):
                    frame = codec.encode(codec.MSG_METER_TELEM, flags,
                                         7, 3, 4, pl)
                    d = codec.decode(frame)
                    self.assertEqual(d["payload"], pl)
                    self.assertEqual(d["payload_len"], len(pl))
                    self.assertEqual(d["crc_present"], bool(flags))

    def test_seq_src_dst_boundaries(self) -> None:
        for seq in (0, 0xFFFFFFFF):
            for src in (0, 255):
                for dst in (0, 255):
                    with self.subTest(seq=seq, src=src, dst=dst):
                        frame = codec.encode(codec.MSG_HEARTBEAT,
                                             codec.FLAG_CRC16, seq, src, dst,
                                             b"\xAA\x55")
                        d = codec.decode(frame)
                        self.assertEqual((d["seq"], d["src"], d["dst"]),
                                         (seq, src, dst))

    def test_header_big_endian_layout(self) -> None:
        frame = codec.encode(codec.MSG_PARAM_SET, 0, 0x12345678,
                             0xAB, 0xCD, b"\x01\x02")
        self.assertEqual(frame.hex().upper(),
                         "DFAC110012345678ABCD00020102")

    def test_decode_accepts_buffer_types(self) -> None:
        golden = bytes.fromhex(GOLDEN_SCENE_HEX)
        expected = codec.decode(golden)
        self.assertEqual(codec.decode(bytearray(golden)), expected)
        self.assertEqual(codec.decode(memoryview(golden)), expected)
        self.assertEqual(codec.decode(memoryview(bytearray(golden))), expected)


class TestEncodeErrors(DfacTestCase):
    def test_err_type(self) -> None:
        for t in (-1, 7, 15, 256):
            with self.subTest(type=t):
                self.assertDfacError("ERR_TYPE", codec.encode, t, 0, 1, 1, 2)

    def test_err_flags_each_reserved_bit(self) -> None:
        for bit in (0x10, 0x20, 0x40, 0x80):
            with self.subTest(bit=bit):
                self.assertDfacError("ERR_FLAGS", codec.encode,
                                     codec.MSG_SCENE_RELAY, bit, 1, 1, 2)
        self.assertDfacError("ERR_FLAGS", codec.encode,
                             codec.MSG_SCENE_RELAY, 0xF0, 1, 1, 2)

    def test_err_length(self) -> None:
        self.assertDfacError("ERR_LENGTH", codec.encode,
                             codec.MSG_SCENE_RELAY, 0, 1, 1, 2, bytes(65))

    def test_err_param(self) -> None:
        cases = (
            {"seq": -1}, {"seq": 0x100000000},
            {"src": -1}, {"src": 256},
            {"dst": -1}, {"dst": 256},
        )
        for kw in cases:
            with self.subTest(**kw):
                args = {"msg_type": codec.MSG_HEARTBEAT, "flags": 0,
                        "seq": 1, "src": 1, "dst": 2}
                args.update(kw)
                self.assertDfacError("ERR_PARAM", codec.encode, **args)


class TestDecodeErrors(DfacTestCase):
    def setUp(self) -> None:
        self.golden = bytes.fromhex(GOLDEN_SCENE_HEX)

    def mutated(self, index: int, value: int) -> bytes:
        b = bytearray(self.golden)
        b[index] = value
        return bytes(b)

    def test_err_bounds_short_header(self) -> None:
        for n in range(0, codec.HEADER_BYTES):
            with self.subTest(len=n):
                self.assertDfacError("ERR_BOUNDS", codec.decode,
                                     self.golden[:n])

    def test_err_magic(self) -> None:
        self.assertDfacError("ERR_MAGIC", codec.decode,
                             self.mutated(0, 0x00))
        self.assertDfacError("ERR_MAGIC", codec.decode,
                             self.mutated(1, 0x00))

    def test_err_version(self) -> None:
        for vt in (0x03, 0x23):  # version nibble 0 and 2, type still valid
            with self.subTest(vt=vt):
                self.assertDfacError("ERR_VERSION", codec.decode,
                                     self.mutated(2, vt))

    def test_err_type(self) -> None:
        for t in range(7, 16):
            with self.subTest(type=t):
                self.assertDfacError("ERR_TYPE", codec.decode,
                                     self.mutated(2, 0x10 | t))

    def test_err_flags_reserved(self) -> None:
        for bit in (0x10, 0x20, 0x40, 0x80):
            with self.subTest(bit=bit):
                self.assertDfacError("ERR_FLAGS", codec.decode,
                                     self.mutated(3, 0x09 | bit))

    def test_err_length_plen_too_large(self) -> None:
        for plen in (65, 0xFFFF):
            with self.subTest(plen=plen):
                b = bytearray(self.golden)
                b[10:12] = struct.pack(">H", plen)
                self.assertDfacError("ERR_LENGTH", codec.decode, b)

    def test_err_length_truncated_payload(self) -> None:
        # Header claims 10 payload bytes but fewer are present.
        self.assertDfacError("ERR_LENGTH", codec.decode, self.golden[:20])
        truncated = self.golden[:17] + self.golden[22:]
        self.assertDfacError("ERR_LENGTH", codec.decode, truncated)

    def test_err_length_truncated_crc_trailer(self) -> None:
        self.assertDfacError("ERR_LENGTH", codec.decode, self.golden[:23])
        self.assertDfacError("ERR_LENGTH", codec.decode, self.golden[:22])

    def test_err_length_trailing_extra_byte(self) -> None:
        self.assertDfacError("ERR_LENGTH", codec.decode,
                             self.golden + b"\x00")

    def test_err_length_no_crc_frame(self) -> None:
        pl = bytes.fromhex("03010000000A00000007")
        frame = codec.encode(codec.MSG_SCENE_RELAY, 0, 101, 1, 2, pl)
        self.assertDfacError("ERR_LENGTH", codec.decode, frame[:-1])
        self.assertDfacError("ERR_LENGTH", codec.decode, frame + b"\x00")
        b = bytearray(frame)
        b[10:12] = struct.pack(">H", 11)
        self.assertDfacError("ERR_LENGTH", codec.decode, b)

    def test_err_crc_header_bit_flip(self) -> None:
        for index, mask in ((4, 0x01), (8, 0x80), (3, 0x01)):
            with self.subTest(index=index):
                b = bytearray(self.golden)
                b[index] ^= mask
                self.assertDfacError("ERR_CRC", codec.decode, b)

    def test_err_crc_payload_bit_flip(self) -> None:
        for index in (12, 21):
            with self.subTest(index=index):
                b = bytearray(self.golden)
                b[index] ^= 0x01
                self.assertDfacError("ERR_CRC", codec.decode, b)

    def test_err_crc_trailer_bit_flip(self) -> None:
        for index in (22, 23):
            with self.subTest(index=index):
                b = bytearray(self.golden)
                b[index] ^= 0x01
                self.assertDfacError("ERR_CRC", codec.decode, b)


class TestPayloadHelpers(DfacTestCase):
    def test_heartbeat_layout_and_round_trip(self) -> None:
        p = codec.pack_heartbeat(0x12, 0x34, 0xDEADBEEF, 0x01020304)
        self.assertEqual(len(p), codec.HEARTBEAT_BYTES)
        self.assertEqual(p.hex().upper(), "1234DEADBEEF01020304")
        self.assertEqual(codec.unpack_heartbeat(p), {
            "role": 0x12, "state": 0x34,
            "boot_id": 0xDEADBEEF, "epoch": 0x01020304,
        })
        for boot_id, epoch in ((0, 0), (0xFFFFFFFF, 0xFFFFFFFF)):
            q = codec.pack_heartbeat(255, 255, boot_id, epoch)
            self.assertEqual(codec.unpack_heartbeat(q), {
                "role": 255, "state": 255, "boot_id": boot_id, "epoch": epoch,
            })

    def test_param_layout_and_signed_round_trip(self) -> None:
        p = codec.pack_param(0x1234, 0x56, -2)
        self.assertEqual(len(p), codec.PARAM_BYTES)
        self.assertEqual(p.hex().upper(), "12345600FFFFFFFE")
        self.assertEqual(codec.unpack_param(p),
                         {"param_id": 0x1234, "src_id": 0x56, "value": -2})
        for value in (0, 1, -1, -123456, -(2**31), 2**31 - 1):
            with self.subTest(value=value):
                q = codec.pack_param(0xBEEF, 7, value)
                self.assertEqual(codec.unpack_param(q),
                                 {"param_id": 0xBEEF, "src_id": 7,
                                  "value": value})

    def test_scene_layout_and_signed_gain_round_trip(self) -> None:
        p = codec.pack_scene(3, 1, 0, 1, -80, 7)
        self.assertEqual(len(p), codec.SCENE_BYTES)
        self.assertEqual(p.hex().upper(), "03010001FFB000000007")
        self.assertEqual(codec.unpack_scene(p), {
            "channel": 3, "k_line": 1, "k_48v": 0, "k_xfmr_sel": 1,
            "preamp_gain_db_x10": -80, "epoch_id": 7,
        })
        for gain in (codec.GAIN_MIN_X10, codec.GAIN_MAX_X10, 0, 10, -1):
            with self.subTest(gain=gain):
                q = codec.pack_scene(0, 0, 0, 0, gain, 0xFFFFFFFF)
                self.assertEqual(codec.unpack_scene(q), {
                    "channel": 0, "k_line": 0, "k_48v": 0, "k_xfmr_sel": 0,
                    "preamp_gain_db_x10": gain, "epoch_id": 0xFFFFFFFF,
                })

    def test_meter_layout_and_signed_round_trip(self) -> None:
        p = codec.pack_meter(9, 1, -235, -120, 7)
        self.assertEqual(len(p), codec.METER_BYTES)
        self.assertEqual(p.hex().upper(), "0901FF15FF880007")
        self.assertEqual(codec.unpack_meter(p), {
            "channel": 9, "flags": 1, "rms_dbfs_x10": -235,
            "peak_dbfs_x10": -120, "clip_count": 7,
        })
        for rms, peak in ((0, 0), (-960, -960), (-32768, 32767)):
            with self.subTest(rms=rms, peak=peak):
                q = codec.pack_meter(255, 255, rms, peak, 0xFFFF)
                self.assertEqual(codec.unpack_meter(q), {
                    "channel": 255, "flags": 255, "rms_dbfs_x10": rms,
                    "peak_dbfs_x10": peak, "clip_count": 0xFFFF,
                })

    def test_ack_layout_and_status_names(self) -> None:
        p = codec.pack_ack(0x12345678, 15, 3)
        self.assertEqual(len(p), codec.ACK_BYTES)
        self.assertEqual(p.hex().upper(), "123456780F03")
        self.assertEqual(codec.unpack_ack(p), {
            "ack_seq": 0x12345678, "status": 15,
            "status_name": "ST_INTERLOCK", "orig_type": 3,
        })
        for status, name in ((0, "OK"), (16, "ST_LINK_LOST"), (21, "ST_NOOP")):
            q = codec.pack_ack(0xFFFFFFFF, status, codec.MSG_NACK)
            self.assertEqual(codec.unpack_ack(q), {
                "ack_seq": 0xFFFFFFFF, "status": status,
                "status_name": name, "orig_type": codec.MSG_NACK,
            })

    def test_ack_unknown_status_is_question_mark(self) -> None:
        for status in (22, 128, 255):
            with self.subTest(status=status):
                d = codec.unpack_ack(codec.pack_ack(1, status, 0))
                self.assertEqual(d["status"], status)
                self.assertEqual(d["status_name"], "?")

    def test_unpack_length_errors(self) -> None:
        cases = (
            (codec.unpack_heartbeat, codec.pack_heartbeat(0, 1, 42, 7)),
            (codec.unpack_param, codec.pack_param(1, 2, 3)),
            (codec.unpack_scene, codec.pack_scene(0, 0, 0, 0, 10, 7)),
            (codec.unpack_meter, codec.pack_meter(0, 0, -1, -2, 0)),
            (codec.unpack_ack, codec.pack_ack(1, 0, 3)),
        )
        for fn, p in cases:
            with self.subTest(helper=fn.__name__):
                self.assertDfacError("ERR_LENGTH", fn, p[:-1])
                self.assertDfacError("ERR_LENGTH", fn, p + b"\x00")
                self.assertDfacError("ERR_LENGTH", fn, b"")


class TestSelfTestAndCli(DfacTestCase):
    def test_self_test_function(self) -> None:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            codec.self_test()
        self.assertIn("DFAC_CODEC: PASS", buf.getvalue())

    def test_cli_self_test(self) -> None:
        r = run_cli("--self-test")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("DFAC_CODEC: PASS", r.stdout)

    def test_cli_encode_golden_with_hex_args_and_crc(self) -> None:
        r = run_cli("--encode", "--type", "0x3", "--seq", "0x65",
                    "--src", "0x1", "--dst", "0x2", "--flags", "0x1",
                    "--payload-hex", "03010000000A00000007", "--crc")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), GOLDEN_SCENE_HEX)

    def test_cli_encode_without_crc(self) -> None:
        r = run_cli("--encode", "--type", "3", "--seq", "101",
                    "--src", "1", "--dst", "2", "--flags", "1",
                    "--payload-hex", "03010000000A00000007")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(),
                         "DFAC1301000000650102000A03010000000A00000007")

    def test_cli_encode_empty_payload(self) -> None:
        r = run_cli("--encode", "--type", "0", "--seq", "0",
                    "--src", "0", "--dst", "0", "--flags", "0")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), "DFAC10000000000000000000")

    def test_cli_decode_scene_json(self) -> None:
        r = run_cli("--decode", GOLDEN_SCENE_HEX)
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["type_name"], "SCENE_RELAY")
        self.assertEqual(d["seq"], 101)
        self.assertEqual(d["crc"], 0xF7E6)
        self.assertEqual(d["payload"], "03010000000a00000007")
        self.assertEqual(d["scene"], {
            "channel": 3, "k_line": 1, "k_48v": 0, "k_xfmr_sel": 0,
            "preamp_gain_db_x10": 10, "epoch_id": 7,
        })
        self.assertNotIn("ack", d)

    def test_cli_decode_ack_and_nack_json(self) -> None:
        r = run_cli("--decode", GOLDEN_ACK_HEX)
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["type_name"], "ACK")
        self.assertEqual(d["ack"], {
            "ack_seq": 101, "status": 0, "status_name": "OK", "orig_type": 3,
        })
        self.assertNotIn("scene", d)

        nack_pl = codec.pack_ack(101, 15, codec.MSG_SCENE_RELAY)
        nack_hex = codec.encode(codec.MSG_NACK, codec.FLAG_CRC16,
                                9, 2, 1, nack_pl).hex().upper()
        r = run_cli("--decode", nack_hex)
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["type_name"], "NACK")
        self.assertEqual(d["ack"]["status_name"], "ST_INTERLOCK")
        self.assertNotIn("scene", d)

    def test_cli_decode_heartbeat_omits_scene_and_ack(self) -> None:
        r = run_cli("--decode", GOLDEN_HB_HEX)
        self.assertEqual(r.returncode, 0, r.stderr)
        d = json.loads(r.stdout)
        self.assertEqual(d["type_name"], "HEARTBEAT")
        self.assertNotIn("scene", d)
        self.assertNotIn("ack", d)

    def test_cli_no_args_exits_2(self) -> None:
        r = run_cli()
        self.assertEqual(r.returncode, 2)


if __name__ == "__main__":
    unittest.main()