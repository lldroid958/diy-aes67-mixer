#!/usr/bin/env python3
"""
dfac_codec.py - UDP 0xDFAC stacking wire codec (GAP-05 bench tool).

Standard-library Python 3 mirror of firmware/ch32h417/stack_dfac.h/.c.
Byte-for-byte compatible (shared golden vectors are asserted in both the
C host test and --self-test here).

Wire header (docs/05-stacking-protocol.md section 5), 12 bytes, big-endian:
    off 0..1   Magic        u16 = 0xDFAC
    off 2      Ver[7:4] | Type[3:0]
    off 3      Flags      u8
    off 4..7   Sequence   u32
    off 8      Src Unit   u8
    off 9      Dst Unit   u8
    off 10..11 PayloadLen u16   (payload only; CRC-16 trailer excluded)

Optional trailer: CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflect,
xorout 0x0000), 2 bytes big-endian, present iff FLAG_CRC16. Covers
header+payload including the flags byte with the CRC bit set.

Usage:
    python3 tools/dfac_codec.py --self-test
    python3 tools/dfac_codec.py --decode DFAC1309...F7E6
    python3 tools/dfac_codec.py --encode --type 3 --seq 101 --src 1 --dst 2 \\
        --flags 1 --payload-hex 03010000000A00000007 --crc
"""

import argparse
import binascii
import json
import struct
import sys

MAGIC = 0xDFAC
VERSION = 1
UDP_PORT = 57260                 # STACK_UDP_PORT in aes67_config.h
HEADER_BYTES = 12
CRC_BYTES = 2
MAX_PAYLOAD = 64

MSG_HEARTBEAT = 0x0
MSG_PARAM_SET = 0x1
MSG_PARAM_SYNC = 0x2
MSG_SCENE_RELAY = 0x3
MSG_METER_TELEM = 0x4
MSG_ACK = 0x5
MSG_NACK = 0x6
MSG_NAMES = {
    MSG_HEARTBEAT: "HEARTBEAT", MSG_PARAM_SET: "PARAM_SET",
    MSG_PARAM_SYNC: "PARAM_SYNC", MSG_SCENE_RELAY: "SCENE_RELAY",
    MSG_METER_TELEM: "METER_TELEM", MSG_ACK: "ACK", MSG_NACK: "NACK",
}

FLAG_REQ_ACK = 0x01
FLAG_IS_RETRY = 0x02
FLAG_SAFE_FALLBACK = 0x04
FLAG_CRC16 = 0x08
FLAG_RESERVED_MASK = 0xF0

HEARTBEAT_BYTES = 10             # role u8, state u8, boot_id u32, epoch u32
PARAM_BYTES = 8                  # param_id u16, src_id u8, rsvd u8, val i32
SCENE_BYTES = 10                 # ch,k_line,k_48v,k_xfmr u8; gain i16; epoch u32
METER_BYTES = 8                  # ch u8, flags u8, rms i16, peak i16, clips u16
ACK_BYTES = 6                    # ack_seq u32, status u8, orig_type u8

GAIN_MIN_X10 = -80
GAIN_MAX_X10 = 650

# Mirrors dfac_status_t in stack_dfac.h (ACK/NACK status byte).
STATUS = {
    0: "OK", 1: "ERR_NULL", 2: "ERR_BOUNDS", 3: "ERR_MAGIC", 4: "ERR_VERSION",
    5: "ERR_TYPE", 6: "ERR_FLAGS", 7: "ERR_LENGTH", 8: "ERR_CRC",
    9: "ERR_PARAM", 10: "ERR_BUSY", 11: "ERR_NO_SPACE", 12: "ERR_HW",
    13: "ST_DUPLICATE", 14: "ST_STALE", 15: "ST_INTERLOCK", 16: "ST_LINK_LOST",
    17: "ST_STALE_EPOCH", 18: "ST_IGNORED", 19: "ST_RESUMED", 20: "ST_PROTO",
    21: "ST_NOOP",
}

_HDR = struct.Struct(">HBBIBBH")  # magic, ver<<4|type, flags, seq, src, dst, plen


class DfacError(ValueError):
    """Wire-format violation; .code mirrors the C dfac_status_t name."""

    def __init__(self, code):
        super().__init__(code)
        self.code = code


def crc16_ccitt_false(data):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect, xorout 0."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(msg_type, flags, seq, src, dst, payload=b""):
    """Build one 0xDFAC frame. Appends the CRC trailer iff FLAG_CRC16."""
    if not 0 <= msg_type <= MSG_NACK:
        raise DfacError("ERR_TYPE")
    if flags & FLAG_RESERVED_MASK:
        raise DfacError("ERR_FLAGS")
    if len(payload) > MAX_PAYLOAD:
        raise DfacError("ERR_LENGTH")
    if not (0 <= seq <= 0xFFFFFFFF and 0 <= src <= 0xFF and 0 <= dst <= 0xFF):
        raise DfacError("ERR_PARAM")
    head = _HDR.pack(MAGIC, (VERSION << 4) | msg_type, flags, seq, src, dst,
                     len(payload))
    frame = head + bytes(payload)
    if flags & FLAG_CRC16:
        frame += struct.pack(">H", crc16_ccitt_false(frame))
    return frame


def decode(buf):
    """Strict decode: exact length, magic/version/type/flags/CRC checks."""
    buf = bytes(buf)
    if len(buf) < HEADER_BYTES:
        raise DfacError("ERR_BOUNDS")
    magic, vt, flags, seq, src, dst, plen = _HDR.unpack_from(buf)
    if magic != MAGIC:
        raise DfacError("ERR_MAGIC")
    if vt >> 4 != VERSION:
        raise DfacError("ERR_VERSION")
    msg_type = vt & 0x0F
    if msg_type > MSG_NACK:
        raise DfacError("ERR_TYPE")
    if flags & FLAG_RESERVED_MASK:
        raise DfacError("ERR_FLAGS")
    if plen > MAX_PAYLOAD:
        raise DfacError("ERR_LENGTH")
    crc_present = bool(flags & FLAG_CRC16)
    need = HEADER_BYTES + plen + (CRC_BYTES if crc_present else 0)
    if len(buf) != need:
        raise DfacError("ERR_LENGTH")
    payload = buf[HEADER_BYTES:HEADER_BYTES + plen]
    crc = None
    if crc_present:
        crc = struct.unpack_from(">H", buf, HEADER_BYTES + plen)[0]
        if crc != crc16_ccitt_false(buf[:HEADER_BYTES + plen]):
            raise DfacError("ERR_CRC")
    return {
        "magic": magic, "ver": vt >> 4, "type": msg_type,
        "type_name": MSG_NAMES[msg_type], "flags": flags, "seq": seq,
        "src": src, "dst": dst, "payload_len": plen, "payload": payload,
        "crc_present": crc_present, "crc": crc,
    }


# ---------------- payload helpers (fixed v1 structs) ----------------
def pack_heartbeat(role, state, boot_id, epoch):
    return struct.pack(">BBII", role, state, boot_id, epoch)


def unpack_heartbeat(p):
    if len(p) != HEARTBEAT_BYTES:
        raise DfacError("ERR_LENGTH")
    role, state, boot_id, epoch = struct.unpack(">BBII", p)
    return {"role": role, "state": state, "boot_id": boot_id, "epoch": epoch}


def pack_param(param_id, src_id, value):
    return struct.pack(">HBBi", param_id, src_id, 0, value)


def unpack_param(p):
    if len(p) != PARAM_BYTES:
        raise DfacError("ERR_LENGTH")
    param_id, src_id, _rsvd, value = struct.unpack(">HBBi", p)
    return {"param_id": param_id, "src_id": src_id, "value": value}


def pack_scene(channel, k_line, k_48v, k_xfmr_sel, gain_db_x10, epoch_id):
    return struct.pack(">BBBBhI", channel, k_line, k_48v, k_xfmr_sel,
                       gain_db_x10, epoch_id)


def unpack_scene(p):
    if len(p) != SCENE_BYTES:
        raise DfacError("ERR_LENGTH")
    ch, kl, k48, kx, gain, epoch = struct.unpack(">BBBBhI", p)
    return {"channel": ch, "k_line": kl, "k_48v": k48, "k_xfmr_sel": kx,
            "preamp_gain_db_x10": gain, "epoch_id": epoch}


def pack_meter(channel, flags, rms_dbfs_x10, peak_dbfs_x10, clip_count):
    return struct.pack(">BBhhH", channel, flags, rms_dbfs_x10,
                       peak_dbfs_x10, clip_count)


def unpack_meter(p):
    if len(p) != METER_BYTES:
        raise DfacError("ERR_LENGTH")
    ch, fl, rms, peak, clips = struct.unpack(">BBhhH", p)
    return {"channel": ch, "flags": fl, "rms_dbfs_x10": rms,
            "peak_dbfs_x10": peak, "clip_count": clips}


def pack_ack(ack_seq, status, orig_type):
    return struct.pack(">IBB", ack_seq, status, orig_type)


def unpack_ack(p):
    if len(p) != ACK_BYTES:
        raise DfacError("ERR_LENGTH")
    ack_seq, status, orig = struct.unpack(">IBB", p)
    return {"ack_seq": ack_seq, "status": status,
            "status_name": STATUS.get(status, "?"), "orig_type": orig}


# ---------------- self-test ----------------
def _expect_error(code, fn, *a):
    try:
        fn(*a)
    except DfacError as e:
        assert e.code == code, "expected %s got %s" % (code, e.code)
        return
    raise AssertionError("expected DfacError(%s), none raised" % code)


def self_test():
    # CRC check value + independent oracle (binascii.crc_hqx == CCITT-FALSE).
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    for n in range(0, 80):
        data = bytes((i * 7 + 3) & 0xFF for i in range(n))
        assert crc16_ccitt_false(data) == binascii.crc_hqx(data, 0xFFFF)

    # Golden vectors shared byte-for-byte with test_stack_dfac.c.
    golden_scene = bytes.fromhex(
        "DFAC1309000000650102000A03010000000A00000007F7E6")
    golden_hb = bytes.fromhex(
        "DFAC1008000000010102000A00010000002A00000007E2F8")
    golden_ack = bytes.fromhex(
        "DFAC15080000000502010006000000650003D33F")

    scene_pl = pack_scene(3, 1, 0, 0, 10, 7)
    assert scene_pl.hex() == "03010000000a00000007"
    f = encode(MSG_SCENE_RELAY, FLAG_REQ_ACK | FLAG_CRC16, 101, 1, 2, scene_pl)
    assert f == golden_scene, f.hex()
    d = decode(golden_scene)
    assert (d["type"], d["seq"], d["src"], d["dst"], d["flags"]) == (3, 101, 1, 2, 0x09)
    assert unpack_scene(d["payload"]) == {
        "channel": 3, "k_line": 1, "k_48v": 0, "k_xfmr_sel": 0,
        "preamp_gain_db_x10": 10, "epoch_id": 7}
    assert d["crc"] == 0xF7E6

    hb_pl = pack_heartbeat(0, 1, 42, 7)
    assert encode(MSG_HEARTBEAT, FLAG_CRC16, 1, 1, 2, hb_pl) == golden_hb
    assert unpack_heartbeat(decode(golden_hb)["payload"]) == {
        "role": 0, "state": 1, "boot_id": 42, "epoch": 7}

    ack_pl = pack_ack(101, 0, MSG_SCENE_RELAY)
    assert encode(MSG_ACK, FLAG_CRC16, 5, 2, 1, ack_pl) == golden_ack
    assert unpack_ack(decode(golden_ack)["payload"]) == {
        "ack_seq": 101, "status": 0, "status_name": "OK", "orig_type": 3}

    # Round-trip every message type, CRC on and off.
    payloads = {
        MSG_HEARTBEAT: hb_pl, MSG_PARAM_SET: pack_param(0x1234, 5, -123456),
        MSG_PARAM_SYNC: pack_param(0x1234, 5, -123456),
        MSG_SCENE_RELAY: scene_pl,
        MSG_METER_TELEM: pack_meter(9, 1, -235, -120, 7),
        MSG_ACK: ack_pl, MSG_NACK: pack_ack(101, 15, MSG_SCENE_RELAY),
    }
    for t, pl in payloads.items():
        for flags in (FLAG_REQ_ACK, FLAG_REQ_ACK | FLAG_CRC16):
            fr = encode(t, flags, 0x12345678, 1, 2, pl)
            dd = decode(fr)
            assert dd["type"] == t and dd["seq"] == 0x12345678
            assert dd["payload"] == pl and dd["payload_len"] == len(pl)
            assert dd["crc_present"] == bool(flags & FLAG_CRC16)
    assert unpack_param(payloads[MSG_PARAM_SET])["value"] == -123456
    assert unpack_meter(payloads[MSG_METER_TELEM])["rms_dbfs_x10"] == -235
    # negative gain round-trip (i16 two's complement)
    assert unpack_scene(pack_scene(0, 0, 0, 0, -80, 1))["preamp_gain_db_x10"] == -80

    # Malformed rejection parity with the C decoder.
    b = bytearray(golden_scene); b[0] ^= 0xFF
    _expect_error("ERR_MAGIC", decode, b)
    b = bytearray(golden_scene); b[2] = 0x23
    _expect_error("ERR_VERSION", decode, b)
    b = bytearray(golden_scene); b[2] = 0x1F
    _expect_error("ERR_TYPE", decode, b)
    b = bytearray(golden_scene); b[3] |= 0x80
    _expect_error("ERR_FLAGS", decode, b)
    _expect_error("ERR_BOUNDS", decode, golden_scene[:11])
    _expect_error("ERR_LENGTH", decode, golden_scene[:23])
    _expect_error("ERR_LENGTH", decode, golden_scene + b"\x00")
    b = bytearray(golden_scene); b[10:12] = struct.pack(">H", 11)
    _expect_error("ERR_LENGTH", decode, b)
    b = bytearray(golden_scene); b[10:12] = struct.pack(">H", 0xFFFF)
    _expect_error("ERR_LENGTH", decode, b)
    b = bytearray(golden_scene); b[23] ^= 0x01
    _expect_error("ERR_CRC", decode, b)
    _expect_error("ERR_TYPE", encode, 7, 0, 1, 1, 2, b"")
    _expect_error("ERR_FLAGS", encode, 3, 0x10, 1, 1, 2, b"")
    _expect_error("ERR_LENGTH", encode, 3, 0, 1, 1, 2, bytes(65))

    # Interlock note: the codec is a pure wire mirror; the K_LINE/K_48V
    # coercion lives in the C core (DFAC_ST_INTERLOCK). Verify the status
    # table value used on the wire matches stack_dfac.h.
    assert STATUS[15] == "ST_INTERLOCK" and STATUS[16] == "ST_LINK_LOST"
    assert HEADER_BYTES == _HDR.size == 12 and UDP_PORT == 57260
    print("DFAC_CODEC: PASS")


def main():
    ap = argparse.ArgumentParser(description="UDP 0xDFAC wire codec (GAP-05)")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--decode", metavar="HEX", help="decode a hex frame")
    ap.add_argument("--encode", action="store_true")
    ap.add_argument("--type", type=lambda x: int(x, 0), default=MSG_SCENE_RELAY)
    ap.add_argument("--seq", type=lambda x: int(x, 0), default=1)
    ap.add_argument("--src", type=lambda x: int(x, 0), default=1)
    ap.add_argument("--dst", type=lambda x: int(x, 0), default=2)
    ap.add_argument("--flags", type=lambda x: int(x, 0), default=FLAG_REQ_ACK)
    ap.add_argument("--payload-hex", default="")
    ap.add_argument("--crc", action="store_true", help="append CRC trailer")
    args = ap.parse_args()

    if args.self_test:
        self_test()
        return 0
    if args.decode:
        d = decode(bytes.fromhex(args.decode))
        d["payload"] = d["payload"].hex()
        if d["type"] == MSG_SCENE_RELAY:
            d["scene"] = unpack_scene(bytes.fromhex(d["payload"]))
        elif d["type"] in (MSG_ACK, MSG_NACK):
            d["ack"] = unpack_ack(bytes.fromhex(d["payload"]))
        print(json.dumps(d, indent=2, sort_keys=True))
        return 0
    if args.encode:
        flags = args.flags | (FLAG_CRC16 if args.crc else 0)
        fr = encode(args.type, flags, args.seq, args.src, args.dst,
                    bytes.fromhex(args.payload_hex))
        print(fr.hex().upper())
        return 0
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
