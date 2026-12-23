#!/usr/bin/env python3
"""Gate B1 host capture harness for gate_b1_m3a_wrapper (Digilent Nexys Video, ECO-001)."""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FPGA = ROOT / "fpga"


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


svf = _load("svf_model", FPGA / "golden" / "svf_tpt" / "svf_model.py")
cm = _load("comp_model", FPGA / "golden" / "compressor" / "comp_model.py")
xb = _load("crossbar_model", FPGA / "golden" / "tdm_crossbar" / "crossbar_model.py")

MAGIC = 0xB1
PROTO_VER = 0x01
OP_PING, OP_RESET, OP_LOAD_CFG, OP_LOAD_PATTERN, OP_RUN, OP_READ_CAPTURE, OP_STATUS = range(1, 8)
OP_NAMES = {1: "PING", 2: "RESET", 3: "LOAD_CFG", 4: "LOAD_PATTERN",
            5: "RUN", 6: "READ_CAPTURE", 7: "STATUS"}
ST_OK, ST_CRC, ST_OPCODE, ST_LEN, ST_RANGE, ST_CFG, ST_BUSY, ST_TIMEOUT, ST_STATE = range(9)
FT_CODE = {"bell": 0, "low_shelf": 1, "high_shelf": 2, "hpf": 3, "lpf": 4}
DET_CODE = {"peak": 0, "rms": 1}
DW, GW = 24, 25
DMAX = (1 << 23) - 1
M3A_LATENCY_SAMPLES = 3


class ProtoError(Exception):
    pass


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def enc_packet(op, seq, payload=b""):
    payload = bytes(payload)
    if len(payload) > 0xFFFF:
        raise ProtoError("payload too long (%d)" % len(payload))
    body = bytes([op, seq & 0xFF, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    return bytes([MAGIC]) + body + bytes([crc8(body)])


def parse_packet(buf):
    buf = bytes(buf)
    if len(buf) < 6:
        raise ProtoError("short packet (%d bytes)" % len(buf))
    if buf[0] != MAGIC:
        raise ProtoError("bad magic 0x%02x" % buf[0])
    op, seq = buf[1], buf[2]
    ln = buf[3] | (buf[4] << 8)
    if len(buf) != 6 + ln:
        raise ProtoError("length mismatch: have %d want %d" % (len(buf), 6 + ln))
    body = buf[1:5 + ln]
    if crc8(body) != buf[5 + ln]:
        raise ProtoError("bad CRC")
    return op, seq, buf[5:5 + ln]


def read_packet(rd):
    hdr = rd(5)
    if hdr[0] != MAGIC:
        raise ProtoError("bad response magic 0x%02x" % hdr[0])
    ln = hdr[3] | (hdr[4] << 8)
    rest = rd(ln + 1)
    body = hdr[1:5] + rest[:-1]
    if crc8(body) != rest[-1]:
        raise ProtoError("bad response CRC")
    return hdr[1], hdr[2], rest[:-1]


def u24(v):
    v = int(v) & 0xFFFFFF
    return bytes([v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF])


def s24(b):
    v = b[0] | (b[1] << 8) | (b[2] << 16)
    return v - (1 << 24) if v & (1 << 23) else v


def u32(v):
    v = int(v) & 0xFFFFFFFF
    return bytes([v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >> 24) & 0xFF])


def s32(b):
    v = int.from_bytes(bytes(b), "little")
    return v - (1 << 32) if v & (1 << 31) else v


def w40(v):
    return (int(v) & ((1 << 40) - 1)).to_bytes(5, "little")


def u16(v):
    return bytes([v & 0xFF, (v >> 8) & 0xFF])


def clamp(v):
    return max(-DMAX, min(DMAX, int(v)))


def cfg_write(block, chan, band, src, addr, wdata, ftype=0, det=0):
    return bytes([1, block, chan, band, src, addr, ftype, det]) + w40(wdata)


def cfg_commit(block, chan=0, band=0):
    return bytes([2, block, chan, band, 0, 0, 0, 0]) + w40(0)


def cfg_payload(records):
    return u16(len(records)) + b"".join(records)


def stim_frames(n, kind, nc):
    fr = []
    for f in range(n):
        row = []
        for c in range(nc):
            v = ((c * 7919 + f * 104729 + 12345) % 16777215) - 8388607
            if kind == "identity" and f == 0 and c == 0:
                v = -8388608
            row.append(v)
        fr.append(row)
    return fr


def unity_strip():
    return [(1000.0, 2.0, 0.0, "bell")] * 5


def default_strip():
    return [(40.0, 0.7071, 0.0, "hpf"), (200.0, 0.7071, 0.0, "bell"),
            (1000.0, 2.0, 0.0, "bell"), (4000.0, 0.7071, 0.0, "bell"),
            (12000.0, 0.7071, 0.0, "bell")]


def unity_comp():
    return dict(threshold_db=-20.0, ratio=1.0, knee_db=0.0, attack_ms=10.0,
                release_ms=100.0, makeup_db=0.0, detector="peak", rms_ms=10.0)


def default_comp():
    return dict(threshold_db=-20.0, ratio=4.0, knee_db=6.0, attack_ms=1.0,
                release_ms=10.0, makeup_db=0.0, detector="peak", rms_ms=10.0)


def identity_table(ns, nd):
    G = np.zeros((nd, ns))
    for d in range(min(nd, ns)):
        G[d, d] = 1.0
    return G


def active_table(ns, nd):
    G = identity_table(ns, nd)
    if ns >= 2 and nd >= 1:
        G[0, 1] = 0.5
    if ns >= 3 and nd >= 2:
        G[1, 1] = 0.0
        G[1, 2] = 1.0
    if ns >= 4 and nd >= 3:
        G[2, 2] = 0.0
        G[2, 3] = 1.0
    if ns >= 4 and nd >= 4:
        G[3, 0] = 0.25
        G[3, 3] = 0.75
    return G


def eq_records(chan, band, spec, fs):
    f0, Q, g, ft = spec
    iq = svf.quantize_coeffs(float(f0), float(Q), float(g), ft, float(fs), 33).iq
    recs = [cfg_write(0, chan, band, 0, a, iq[a], ftype=FT_CODE[ft]) for a in range(8)]
    recs.append(cfg_commit(0, chan, band))
    return recs


def comp_records(chan, kw, fs):
    pk = cm.quantize_params(float(fs), float(kw["threshold_db"]), float(kw["ratio"]),
                            float(kw["knee_db"]), float(kw["attack_ms"]),
                            float(kw["release_ms"]), float(kw["makeup_db"]),
                            kw["detector"], float(kw["rms_ms"]))
    iq = (pk.T_q, pk.W_q, pk.slope_q, pk.knee_q, pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q)
    det = DET_CODE[kw["detector"]]
    recs = [cfg_write(1, chan, 0, 0, a, iq[a], det=det) for a in range(8)]
    recs.append(cfg_commit(1, chan, 0))
    return recs


def route_records(G):
    wq = xb.quantize_gains(np.asarray(G, dtype=float))
    nd, ns = wq.shape
    recs = [cfg_write(2, d, 0, s, 0, int(wq[d, s])) for d in range(nd) for s in range(ns)]
    recs.append(cfg_commit(2, 0, 0))
    return recs


def build_set(name, n, fs, nc, ns, nd):
    frames = stim_frames(n, name, nc)
    if name == "identity":
        strips = [unity_strip() for _ in range(nc)]
        comps = [unity_comp() for _ in range(nc)]
        G = identity_table(ns, nd)
        records = []
    elif name == "active":
        strips = [default_strip() for _ in range(nc)]
        comps = [default_comp() for _ in range(nc)]
        G = active_table(ns, nd)
        records = []
        for c in range(nc):
            for b in range(5):
                records += eq_records(c, b, strips[c][b], fs)
        for c in range(nc):
            records += comp_records(c, comps[c], fs)
    else:
        raise ValueError("unknown vector set %r" % name)
    records += route_records(G)
    return dict(name=name, frames=frames, strips=strips, comps=comps, G=G, records=records)


def expected_capture(frames, strips, comps, G, fs, nc, ns, nd, ramp):
    n = len(frames)
    xq = [[clamp(v) for v in row] for row in frames]
    cp_out = [[0] * nc for _ in range(n)]
    cp_gr = [[0] * nc for _ in range(n)]
    strip_fl = [[0] * nc for _ in range(n)]
    for c in range(nc):
        u = [xq[j][c] for j in range(n)]
        fl = [0] * n
        for b in range(5):
            f0, Q, g, ft = strips[c][b]
            sig = np.array(u + [0], dtype=np.float64) / 2.0 ** svf.DATA_FRAC
            params = dict(fs=fs, ftype=ft, f0=f0, Q=Q, gain_db=g)
            ref = svf.svf_bit_accurate(sig, params, coeff_frac_bits=33)
            u = [int(ref.y_q[j + 1]) for j in range(n)]
            fl = [fl[j] | int(ref.sat_flag[j + 1]) for j in range(n)]
        sig = np.array(u + [0], dtype=np.float64) / 2.0 ** cm.DATA_FRAC
        kw = dict(comps[c])
        params = dict(fs=fs, detector=kw["detector"])
        for fld in ("threshold_db", "ratio", "knee_db", "attack_ms",
                    "release_ms", "makeup_db", "rms_ms"):
            params[fld] = kw[fld]
        ref = cm.comp_bit_accurate(sig, params)
        for j in range(n):
            cp_out[j][c] = int(ref.y_q[j + 1])
            cp_gr[j][c] = int(ref.gr_q[j + 1])
            strip_fl[j][c] = fl[j] | int(ref.sat_flag[j + 1])
    X = np.array(cp_out, dtype=np.float64) / 2.0 ** xb.DATA_FRAC
    Xp = np.vstack([X, np.zeros((1, ns))])
    cl = [xb.Commit(0, np.asarray(G, dtype=float))]
    ref = xb.crossbar_bit_accurate(Xp, cl, ramp)
    ey = ref.y_q[1:n + 1]
    ef = ref.sat_flag[1:n + 1]
    y = [[int(ey[j, d]) for d in range(nd)] for j in range(n)]
    f = [sum(int(ef[j, d]) << d for d in range(nd)) for j in range(n)]
    s = [sum(int(strip_fl[j][c]) << c for c in range(nc)) for j in range(n)]
    gr = [[int(cp_gr[j][c]) for c in range(nc)] for j in range(n)]
    return dict(y=y, f=f, s=s, gr=gr)


def cap_record_bytes(nd, nc):
    return 3 * nd + (nd + 7) // 8 + (nc + 7) // 8 + 4 * nc


def pack_capture_frame(fr, nd, nc):
    out = b"".join(u24(fr["y"][d]) for d in range(nd))
    out += int(fr["sf"]).to_bytes((nd + 7) // 8, "little")
    out += int(fr["ss"]).to_bytes((nc + 7) // 8, "little")
    out += b"".join(u32(fr["gr"][c]) for c in range(nc))
    return out


def parse_capture(payload, nd, nc, n):
    rec = cap_record_bytes(nd, nc)
    if len(payload) != n * rec:
        raise ProtoError("capture payload len %d != %d" % (len(payload), n * rec))
    sfw, ssw = (nd + 7) // 8, (nc + 7) // 8
    frames = []
    for i in range(n):
        off = i * rec
        y = [s24(payload[off + 3 * d:off + 3 * d + 3]) for d in range(nd)]
        p = off + 3 * nd
        sf = int.from_bytes(payload[p:p + sfw], "little")
        ss = int.from_bytes(payload[p + sfw:p + sfw + ssw], "little")
        p += sfw + ssw
        gr = [s32(payload[p + 4 * c:p + 4 * c + 4]) for c in range(nc)]
        frames.append(dict(y=y, sf=sf, ss=ss, gr=gr))
    return frames


def compare_capture(cap, exp, nd, nc):
    mism = []
    for j in range(len(exp["y"])):
        g = cap[j]
        for d in range(nd):
            if g["y"][d] != exp["y"][j][d]:
                mism.append(("y", j, d, exp["y"][j][d], g["y"][d]))
        if g["sf"] != exp["f"][j]:
            mism.append(("sat_flag", j, 0, exp["f"][j], g["sf"]))
        if g["ss"] != exp["s"][j]:
            mism.append(("sat_strip", j, 0, exp["s"][j], g["ss"]))
        for c in range(nc):
            if g["gr"][c] != exp["gr"][j][c]:
                mism.append(("gr", j, c, exp["gr"][j][c], g["gr"][c]))
    return mism


class SerialLink:
    def __init__(self, port, baud, timeout=3.0):
        import serial
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.ser.reset_input_buffer()

    def _read(self, n):
        b = self.ser.read(n)
        if len(b) != n:
            raise ProtoError("serial timeout (%d/%d bytes)" % (len(b), n))
        return b

    def request(self, op, seq, payload=b""):
        self.ser.write(enc_packet(op, seq, payload))
        self.ser.flush()
        return read_packet(self._read)

    def close(self):
        self.ser.close()


class LoopbackDevice:
    def __init__(self, nc=4, ns=4, nd=4, depth=256, fs=48000):
        self.nc, self.ns, self.nd, self.depth, self.fs = nc, ns, nd, depth, fs
        self.ramp = xb.RAMP_SAMPLES[int(fs)]
        self.programmed = None
        self.reset()

    def reset(self):
        self.pat = []
        self.cap = []
        self.err = 0
        self.route_committed = False
        self.nrec = 0

    def program(self, vset):
        self.programmed = vset

    def request(self, op, seq, payload=b""):
        pl = self._handle(op, bytes(payload))
        return parse_packet(enc_packet(op | 0x80, seq, pl))

    def _handle(self, op, pl):
        if op == OP_PING:
            return bytes([ST_OK, MAGIC, PROTO_VER, self.nc, self.ns, self.nd,
                          self.depth & 0xFF, (self.depth >> 8) & 0xFF, self.fs // 1000])
        if op == OP_RESET:
            self.reset()
            return bytes([ST_OK])
        if op == OP_STATUS:
            return bytes([ST_OK, 0, len(self.pat) & 0xFF, (len(self.pat) >> 8) & 0xFF,
                          len(self.cap) & 0xFF, (len(self.cap) >> 8) & 0xFF,
                          self.err, 0, 0])
        if op == OP_LOAD_CFG:
            nrec = pl[0] | (pl[1] << 8)
            if len(pl) != 2 + 13 * nrec:
                return bytes([ST_LEN])
            for i in range(nrec):
                r = pl[2 + 13 * i:2 + 13 * (i + 1)]
                if r[0] not in (1, 2) or r[1] > 2:
                    return bytes([ST_CFG])
                if r[0] == 2 and r[1] == 2:
                    if self.route_committed:
                        return bytes([ST_CFG])
                    self.route_committed = True
            self.nrec += nrec
            return bytes([ST_OK, nrec & 0xFF, (nrec >> 8) & 0xFF])
        if op == OP_LOAD_PATTERN:
            start = pl[0] | (pl[1] << 8)
            n = pl[2] | (pl[3] << 8)
            if len(pl) != 4 + n * self.nc * 3 or start + n > self.depth:
                return bytes([ST_RANGE])
            while len(self.pat) < start + n:
                self.pat.append([0] * self.nc)
            for i in range(n):
                off = 4 + i * self.nc * 3
                self.pat[start + i] = [s24(pl[off + 3 * c:off + 3 * c + 3]) for c in range(self.nc)]
            return bytes([ST_OK, len(self.pat) & 0xFF, (len(self.pat) >> 8) & 0xFF])
        if op == OP_RUN:
            n = pl[0] | (pl[1] << 8)
            if n < 1 or n > self.depth or n > len(self.pat):
                return bytes([ST_RANGE])
            vs = self.programmed
            if vs is None:
                strips = [unity_strip() for _ in range(self.nc)]
                comps = [unity_comp() for _ in range(self.nc)]
                G = np.zeros((self.nd, self.ns))
            else:
                strips, comps, G = vs["strips"], vs["comps"], vs["G"]
            exp = expected_capture(self.pat[:n], strips, comps, G,
                                   self.fs, self.nc, self.ns, self.nd, self.ramp)
            self.cap = [dict(y=exp["y"][j], sf=exp["f"][j], ss=exp["s"][j], gr=exp["gr"][j])
                        for j in range(n)]
            sat = 1 if (any(exp["f"]) or any(exp["s"])) else 0
            return bytes([ST_OK, n & 0xFF, (n >> 8) & 0xFF, sat])
        if op == OP_READ_CAPTURE:
            start = pl[0] | (pl[1] << 8)
            n = pl[2] | (pl[3] << 8)
            if start + n > len(self.cap):
                return bytes([ST_RANGE])
            out = bytes([ST_OK, start & 0xFF, (start >> 8) & 0xFF, n & 0xFF, (n >> 8) & 0xFF])
            for i in range(n):
                out += pack_capture_frame(self.cap[start + i], self.nd, self.nc)
            return out
        return bytes([ST_OPCODE])


class DryRun:
    def __init__(self, nc=4, ns=4, nd=4):
        self.count = 0
        self.nc, self.ns, self.nd = nc, ns, nd

    def request(self, op, seq, payload=b""):
        pkt = enc_packet(op, seq, payload)
        self.count += 1
        print("  [%02d] %-13s seq=%3d len=%5d crc=0x%02x  %s%s" %
              (self.count, OP_NAMES.get(op, "?"), seq, len(payload), pkt[-1],
               pkt[:12].hex(), "..." if len(pkt) > 12 else ""))
        if op == OP_PING:
            pl = bytes([ST_OK, MAGIC, PROTO_VER, 4, 4, 4, 0, 1, 48])
        elif op == OP_RUN:
            pl = bytes([ST_OK, payload[0], payload[1], 0])
        elif op == OP_LOAD_CFG:
            n = payload[0] | (payload[1] << 8)
            pl = bytes([ST_OK, n & 0xFF, (n >> 8) & 0xFF])
        elif op == OP_LOAD_PATTERN:
            pl = bytes([ST_OK, 0, 0])
        elif op == OP_READ_CAPTURE:
            k = payload[2] | (payload[3] << 8)
            pl = bytes([ST_OK, payload[0], payload[1], payload[2], payload[3]])
            pl += bytes(k * cap_record_bytes(self.nd, self.nc))
        else:
            pl = bytes([ST_OK])
        return op | 0x80, seq, pl


def write_dump(path, set_name, cap, nc, ns, nd, fs):
    lines = ["# GATE-B1 capture dump v1",
             "# set=%s nc=%d nsrc=%d ndst=%d fs=%d frames=%d" % (set_name, nc, ns, nd, fs, len(cap))]
    for j, fr in enumerate(cap):
        vals = [j, fr["sf"], fr["ss"]] + list(fr["y"]) + list(fr["gr"])
        lines.append("F " + " ".join(str(int(v)) for v in vals))
    Path(path).write_text("\n".join(lines) + "\n")


def read_dump(path):
    geom = None
    cap = []
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if line.startswith("#"):
            if "set=" in line:
                kv = dict(tok.split("=", 1) for tok in line.lstrip("# ").split() if "=" in tok)
                geom = dict(set=kv["set"], nc=int(kv["nc"]), ns=int(kv["nsrc"]),
                            nd=int(kv["ndst"]), fs=int(kv["fs"]), frames=int(kv["frames"]))
            continue
        if not line or not line.startswith("F "):
            continue
        t = [int(x) for x in line.split()[1:]]
        sf, ss = t[1], t[2]
        nd, nc = geom["nd"], geom["nc"]
        y = t[3:3 + nd]
        gr = t[3 + nd:3 + nd + nc]
        cap.append(dict(y=y, sf=sf, ss=ss, gr=gr))
    if geom is None:
        raise ProtoError("dump missing geometry header")
    if len(cap) != geom["frames"]:
        raise ProtoError("dump frame count %d != header %d" % (len(cap), geom["frames"]))
    return geom, cap


def _check_resp(op, seq, rop, rseq, pl, want_status=ST_OK):
    if rop != (op | 0x80):
        raise ProtoError("response opcode 0x%02x != 0x%02x" % (rop, op | 0x80))
    if rseq != (seq & 0xFF):
        raise ProtoError("response seq %d != %d" % (rseq, seq & 0xFF))
    if pl[0] != want_status:
        raise ProtoError("%s status=%d (want %d)" % (OP_NAMES.get(op, op), pl[0], want_status))


def run_flow(link, vset, nc, ns, nd, depth, fs, verbose=True):
    seq = 0

    def req(op, payload=b"", want=ST_OK):
        nonlocal seq
        seq = (seq + 1) & 0xFF
        rop, rseq, pl = link.request(op, seq, payload)
        _check_resp(op, seq, rop, rseq, pl, want)
        return pl

    pl = req(OP_PING)
    if pl[1] != MAGIC or pl[2] != PROTO_VER:
        raise ProtoError("PING magic/version mismatch")
    g_nc, g_ns, g_nd = pl[3], pl[4], pl[5]
    g_depth = pl[6] | (pl[7] << 8)
    g_fs = pl[8] * 1000
    if (g_nc, g_ns, g_nd, g_fs) != (nc, ns, nd, fs):
        raise ProtoError("geometry mismatch: got nc=%d ns=%d nd=%d fs=%d" % (g_nc, g_ns, g_nd, g_fs))
    if verbose:
        print("  PING ok: nc=%d ns=%d nd=%d depth=%d fs=%d" % (g_nc, g_ns, g_nd, g_depth, g_fs))

    req(OP_RESET)
    recs = vset["records"]
    for a in range(0, len(recs), 256):
        chunk = recs[a:a + 256]
        pl = req(OP_LOAD_CFG, cfg_payload(chunk))
        if (pl[1] | (pl[2] << 8)) != len(chunk):
            raise ProtoError("LOAD_CFG applied count mismatch")
    if verbose:
        print("  LOAD_CFG ok: %d records" % len(recs))
    frames = vset["frames"]
    n = len(frames)
    for a in range(0, n, 64):
        chunk = frames[a:a + 64]
        payload = u16(a) + u16(len(chunk))
        for row in chunk:
            payload += b"".join(u24(v) for v in row)
        req(OP_LOAD_PATTERN, payload)
    if verbose:
        print("  LOAD_PATTERN ok: %d frames" % n)
    pl = req(OP_RUN, u16(n))
    cap_count = pl[1] | (pl[2] << 8)
    sat_sticky = pl[3]
    if cap_count != n:
        raise ProtoError("RUN captured %d != %d" % (cap_count, n))
    if verbose:
        print("  RUN ok: captured=%d sat_sticky=%d" % (cap_count, sat_sticky))
    cap = []
    for a in range(0, n, 64):
        k = min(64, n - a)
        pl = req(OP_READ_CAPTURE, u16(a) + u16(k))
        if (pl[1] | (pl[2] << 8)) != a or (pl[3] | (pl[4] << 8)) != k:
            raise ProtoError("READ_CAPTURE prefix mismatch")
        cap += parse_capture(pl[5:], nd, nc, k)
    if verbose:
        print("  READ_CAPTURE ok: %d frames" % len(cap))
    return cap, sat_sticky


def report_snippet(results, fs, hw):
    total_frames = sum(r["frames"] for r in results)
    total_mism = sum(r["mismatches"] for r in results)
    disp = "PENDING"
    if hw and total_mism == 0:
        disp = "PASS (hardware capture, 0 mismatches)"
    elif hw:
        disp = "FAIL (%d mismatches)" % total_mism
    return "\n".join([
        "# GATE-B1 — m3a_pilot_top Hardware Pattern-RAM Capture Report",
        "",
        "- **Board:** Digilent Nexys Video (`XC7A200T-1SBG484C`), `openFPGALoader -b nexysVideo` (`ECO-001`)",
        "- **Module / Sample Rate:** `m3a_pilot_top` / `%d Hz`" % fs,
        "- **Vector count:** `%d`" % total_frames,
        "- **Bit mismatches vs. golden:** `%d` (gate: `0`)" % total_mism,
        "- **Gate B1:** `%s`" % disp,
        "",
    ])


def self_test():
    checks = 0

    def ok(cond, msg):
        nonlocal checks
        checks += 1
        if not cond:
            raise AssertionError("SELF-TEST FAIL: " + msg)

    ok(crc8(b"123456789") == 0xF4, "CRC-8/SMBUS check value 0xF4")
    for op in range(1, 8):
        for ln in (0, 1, 5, 300):
            payload = bytes((i * 37 + op) & 0xFF for i in range(ln))
            pkt = enc_packet(op, 0xA5, payload)
            o, s, p = parse_packet(pkt)
            ok(o == op and s == 0xA5 and p == payload, "roundtrip op=%d len=%d" % (op, ln))
    pkt = bytearray(enc_packet(OP_PING, 1, b"abc"))
    bad = bytearray(pkt); bad[6] ^= 0x01
    try:
        parse_packet(bad); ok(False, "corrupt payload accepted")
    except ProtoError:
        ok(True, "corrupt payload rejected")
    bad = bytearray(pkt); bad[-1] ^= 0x01
    try:
        parse_packet(bad); ok(False, "corrupt CRC accepted")
    except ProtoError:
        ok(True, "corrupt CRC rejected")
    bad = bytearray(pkt); bad[0] = 0x00
    try:
        parse_packet(bad); ok(False, "bad magic accepted")
    except ProtoError:
        ok(True, "bad magic rejected")
    try:
        parse_packet(pkt[:-1]); ok(False, "truncated accepted")
    except ProtoError:
        ok(True, "truncated rejected")
    for v in (-8388608, -1, 0, 1, 8388607, -123456):
        ok(s24(u24(v)) == v, "s24/u24 roundtrip %d" % v)
    for v in (-655360, 0, 2147483647, -2147483648):
        ok(s32(u32(v)) == v, "s32/u32 roundtrip %d" % v)
    ok(len(cfg_write(0, 0, 0, 0, 0, 8282906490)) == 13, "cfg record 13 bytes")
    ok(int.from_bytes(w40(8282906490), "little") & ((1 << 35) - 1) == 8282906490, "w40 low35")
    ok(int.from_bytes(w40(-655360), "little") & ((1 << 35) - 1) == ((-655360) & ((1 << 35) - 1)), "w40 negative")
    fr = dict(y=[-8388607, 0, 123, 8388607], sf=0x5, ss=0xA, gr=[-100, 0, 32767, -32768])
    rec = pack_capture_frame(fr, 4, 4)
    ok(len(rec) == cap_record_bytes(4, 4), "capture record size")
    ok(parse_capture(rec, 4, 4, 1)[0] == fr, "capture pack/parse roundtrip")
    vs = build_set("identity", 16, 48000, 4, 4, 4)
    exp = expected_capture(vs["frames"], vs["strips"], vs["comps"], vs["G"], 48000, 4, 4, 4, 96)
    ok(all(exp["y"][j][d] == clamp(vs["frames"][j][d]) for j in range(16) for d in range(4)),
       "identity golden == clamped input")
    ok(not any(exp["f"]) and not any(exp["s"]) and not any(any(r) for r in exp["gr"]),
       "identity flags/GR zero")
    ok(exp["y"][0][0] == -8388607, "identity input clamp -8388608 -> -8388607")
    va = build_set("active", 16, 48000, 4, 4, 4)
    ea = expected_capture(va["frames"], va["strips"], va["comps"], va["G"], 48000, 4, 4, 4, 96)
    ea2 = expected_capture(va["frames"], va["strips"], va["comps"], va["G"], 48000, 4, 4, 4, 96)
    ok(ea == ea2, "active golden deterministic")
    ok(any(ea["y"][j][d] != clamp(va["frames"][j][d]) for j in range(16) for d in range(4)),
       "active golden non-trivial")
    ok(any(any(r) for r in ea["gr"]), "active GR nonzero (compressor exercised)")
    for name in ("identity", "active"):
        dev = LoopbackDevice()
        v = build_set(name, 16, 48000, 4, 4, 4)
        dev.program(v)
        cap, _ = run_flow(dev, v, 4, 4, 4, 256, 48000, verbose=False)
        e = expected_capture(v["frames"], v["strips"], v["comps"], v["G"], 48000, 4, 4, 4, 96)
        ok(not compare_capture(cap, e, 4, 4), "loopback %s 0 mismatches" % name)
    cap = [dict(y=ea["y"][j], sf=ea["f"][j], ss=ea["s"][j], gr=ea["gr"][j]) for j in range(16)]
    with tempfile.TemporaryDirectory() as td:
        dp = Path(td) / "gb1_dump_test.txt"
        write_dump(dp, "active", cap, 4, 4, 4, 48000)
        geom, cap2 = read_dump(dp)
        ok(geom["set"] == "active" and cap2 == cap, "dump write/read roundtrip")
    print("GATE_B1_CAPTURE SELF-TEST: PASS (%d checks)" % checks)
    return 0


def emit_tb_expected():
    va = build_set("active", 16, 48000, 4, 4, 4)
    ea = expected_capture(va["frames"], va["strips"], va["comps"], va["G"], 48000, 4, 4, 4, 96)
    strip = default_strip()
    print("initial begin")
    for b in range(5):
        iq = svf.quantize_coeffs(float(strip[b][0]), float(strip[b][1]), float(strip[b][2]),
                                 strip[b][3], 48000.0, 33).iq
        for a in range(8):
            print("  eq_act[%d] = 35'sd%d;" % (b * 8 + a, iq[a]))
    pk = cm.quantize_params(48000.0, -20.0, 4.0, 6.0, 1.0, 10.0, 0.0, "peak", 10.0)
    cpq = (pk.T_q, pk.W_q, pk.slope_q, pk.knee_q, pk.bA_q, pk.bR_q, pk.bRMS_q, pk.mk_q)
    for a in range(8):
        print("  cp_act[%d] = 35'sd%d;" % (a, cpq[a]))
    wq = xb.quantize_gains(active_table(4, 4))
    for d in range(4):
        for s in range(4):
            print("  rt_act[%d] = 32'd%d;" % (d * 4 + s, int(wq[d, s])))
    for j in range(16):
        for d in range(4):
            print("  exp_y[%d] = 24'sd%d;" % (j * 4 + d, ea["y"][j][d]))
    for j in range(16):
        for c in range(4):
            print("  exp_gr[%d] = 25'sd%d;" % (j * 4 + c, ea["gr"][j][c]))
    for j in range(16):
        print("  exp_f[%d] = 4'd%d;" % (j, ea["f"][j]))
    for j in range(16):
        print("  exp_s[%d] = 4'd%d;" % (j, ea["s"][j]))
    print("end")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="Gate B1 host capture harness (bit-exact vs fpga/golden)")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--loopback-file")
    ap.add_argument("--capture-file")
    ap.add_argument("--dump")
    ap.add_argument("--report")
    ap.add_argument("--vector-set", choices=["identity", "active", "all"], default="all")
    ap.add_argument("--frames", type=int, default=64)
    ap.add_argument("--fs", type=int, default=48000, choices=[48000, 96000])
    ap.add_argument("--nc", type=int, default=4)
    ap.add_argument("--ns", type=int, default=4)
    ap.add_argument("--nd", type=int, default=4)
    ap.add_argument("--depth", type=int, default=256)
    ap.add_argument("--ramp", type=int, default=None)
    ap.add_argument("--emit-tb-expected", action="store_true")
    args = ap.parse_args(argv)

    if args.emit_tb_expected:
        return emit_tb_expected()
    if args.self_test:
        return self_test()

    ramp = args.ramp if args.ramp is not None else xb.RAMP_SAMPLES[args.fs]
    nc, ns, nd, depth, fs = args.nc, args.ns, args.nd, args.depth, args.fs
    sets = ["identity", "active"] if args.vector_set == "all" else [args.vector_set]

    if args.capture_file:
        geom, cap = read_dump(args.capture_file)
        v = build_set(geom["set"], geom["frames"], geom["fs"], geom["nc"], geom["ns"], geom["nd"])
        exp = expected_capture(v["frames"], v["strips"], v["comps"], v["G"],
                               geom["fs"], geom["nc"], geom["ns"], geom["nd"], ramp)
        mism = compare_capture(cap, exp, geom["nd"], geom["nc"])
        print("capture-file %s: set=%s frames=%d mismatches=%d" %
              (args.capture_file, geom["set"], geom["frames"], len(mism)))
        if args.report:
            Path(args.report).write_text(report_snippet(
                [dict(frames=geom["frames"], mismatches=len(mism))], geom["fs"], hw=False))
        return 0 if not mism else 1

    if args.dry_run:
        link = DryRun(nc, ns, nd)
        for name in sets:
            v = build_set(name, args.frames, fs, nc, ns, nd)
            print("== vector set '%s' (%d frames, fs=%d) ==" % (name, args.frames, fs))
            run_flow(link, v, nc, ns, nd, depth, fs, verbose=False)
        print("dry-run: %d packets printed" % link.count)
        return 0
    if args.loopback_file:
        link = LoopbackDevice(nc, ns, nd, depth, fs)
        hw = False
    elif args.port:
        link = SerialLink(args.port, args.baud)
        hw = True
    else:
        ap.print_help()
        return 2

    results = []
    transcript = []
    try:
        for name in sets:
            v = build_set(name, args.frames, fs, nc, ns, nd)
            if isinstance(link, LoopbackDevice):
                link.program(v)
            print("== vector set '%s' (%d frames, fs=%d) ==" % (name, args.frames, fs))
            cap, sat = run_flow(link, v, nc, ns, nd, depth, fs, verbose=True)
            exp = expected_capture(v["frames"], v["strips"], v["comps"], v["G"], fs, nc, ns, nd, ramp)
            mism = compare_capture(cap, exp, nd, nc)
            print("  COMPARE: %d frames, %d bit mismatches (gate: 0), sat_sticky=%d" %
                  (len(cap), len(mism), sat))
            results.append(dict(set=name, frames=len(cap), mismatches=len(mism), sat_sticky=sat))
            transcript.append(dict(set=name, frames=len(cap), mismatches=len(mism),
                                   sat_sticky=sat, capture=cap))
            if args.dump:
                write_dump(args.dump if len(sets) == 1 else args.dump + "." + name,
                           name, cap, nc, ns, nd, fs)
    finally:
        if isinstance(link, SerialLink):
            link.close()

    if args.loopback_file:
        Path(args.loopback_file).write_text(json.dumps(
            dict(mode="loopback", fs=fs, nc=nc, ns=ns, nd=nd, results=transcript), indent=1))
    if args.report:
        Path(args.report).write_text(report_snippet(results, fs, hw=hw))
    total = sum(r["mismatches"] for r in results)
    print("GATE_B1_CAPTURE: %s (%d total mismatches)" % ("PASS" if total == 0 else "FAIL", total))
    return 0 if total == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
