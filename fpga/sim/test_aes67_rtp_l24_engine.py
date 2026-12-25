# -----------------------------------------------------------------------------
# Tier-1 bit-exact cocotb scoreboard for aes67_rtp_l24_engine against
# tools/aes67_rtp_codec.py (RFC 3550 + RFC 3190 L24, PR #36 symmetric clamp).
#
# Parameterized via env vars matching compiled DUT parameters:
#   AES67_N_CH, AES67_SPP, AES67_JB_SLOTS, AES67_CNT_W
#   AES67_FULL_SCALE=1 skips exhaustive drop/wrap tests and runs full-scale
#   TDM8 1 ms (N_CH=8, SPP=48, 1164-byte packet) bit-exact TX/RX/loopback.
# -----------------------------------------------------------------------------
from __future__ import annotations

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools"))
import aes67_rtp_codec as codec  # noqa: E402

N_CH = int(os.environ.get("AES67_N_CH", "4"))
SPP = int(os.environ.get("AES67_SPP", "4"))
JB_SLOTS = int(os.environ.get("AES67_JB_SLOTS", "4"))
CNT_W = int(os.environ.get("AES67_CNT_W", "16"))
FULL_SCALE = os.environ.get("AES67_FULL_SCALE", "0") == "1"
PKT_BYTES = 12 + SPP * N_CH * 3


def pack_frame(samples_s24: list[int]) -> int:
    val = 0
    for c, s in enumerate(samples_s24):
        val |= (s & 0xFFFFFF) << (24 * c)
    return val


def unpack_frame(word: int) -> list[int]:
    out = []
    for c in range(N_CH):
        raw = (word >> (24 * c)) & 0xFFFFFF
        if raw & 0x800000:
            raw -= 1 << 24
        out.append(raw)
    return out


def flat_to_frames(samples_flat: list[int]) -> list[list[int]]:
    return [samples_flat[s * N_CH : (s + 1) * N_CH] for s in range(SPP)]


def frames_to_flat(frames: list[list[int]]) -> list[int]:
    flat: list[int] = []
    for fr in frames:
        flat.extend(fr)
    return flat


async def init_and_reset(dut, cycles: int = 4, jb_depth: int = 2, pt: int = 96,
                         tx_ssrc: int = 0x11223344, init_seq: int = 0,
                         init_ts: int = 0):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    dut.rst.value = 1
    dut.cfg_payload_type.value = pt
    dut.cfg_tx_ssrc.value = tx_ssrc
    dut.cfg_tx_init_seq.value = init_seq
    dut.cfg_tx_init_ts.value = init_ts
    dut.cfg_tx_en.value = 0
    dut.cfg_tx_marker.value = 0
    dut.cfg_rx_en.value = 0
    dut.cfg_rx_flush.value = 0
    dut.cfg_jb_depth_pkts.value = jb_depth
    dut.tx_audio_valid.value = 0
    dut.tx_audio_data.value = 0
    dut.tx_axis_tready.value = 0
    dut.rx_axis_tdata.value = 0
    dut.rx_axis_tvalid.value = 0
    dut.rx_axis_tlast.value = 0
    dut.rx_axis_tuser.value = 0
    dut.rx_playout_tick.value = 0
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def send_tx_packet(dut, frames: list[list[int]], marker: int = 0):
    assert len(frames) == SPP
    dut.cfg_tx_marker.value = marker
    for s in range(SPP):
        dut.tx_audio_valid.value = 1
        dut.tx_audio_data.value = pack_frame(frames[s])
        while True:
            await RisingEdge(dut.clk)
            if int(dut.tx_audio_ready.value) == 1:
                break
    dut.tx_audio_valid.value = 0


async def recv_tx_axis_packet(dut, stall_rng: random.Random | None = None,
                              stall_prob: float = 0.0) -> bytes:
    buf = bytearray()
    while True:
        ready = 1
        if stall_rng is not None and stall_rng.random() < stall_prob:
            ready = 0
        dut.tx_axis_tready.value = ready
        await RisingEdge(dut.clk)
        if ready and int(dut.tx_axis_tvalid.value) == 1:
            buf.append(int(dut.tx_axis_tdata.value))
            if int(dut.tx_axis_tlast.value) == 1:
                break
    dut.tx_axis_tready.value = 0
    return bytes(buf)


async def send_rx_axis_packet(dut, pkt: bytes, tuser_at: int | None = None,
                              gap_rng: random.Random | None = None):
    n = len(pkt)
    for i, b in enumerate(pkt):
        if gap_rng is not None and gap_rng.random() < 0.15:
            dut.rx_axis_tvalid.value = 0
            await RisingEdge(dut.clk)
        dut.rx_axis_tvalid.value = 1
        dut.rx_axis_tdata.value = b
        dut.rx_axis_tlast.value = 1 if i == n - 1 else 0
        dut.rx_axis_tuser.value = 1 if (tuser_at is not None and i == tuser_at) else 0
        while True:
            await RisingEdge(dut.clk)
            if int(dut.rx_axis_tready.value) == 1:
                break
    dut.rx_axis_tvalid.value = 0
    dut.rx_axis_tlast.value = 0
    dut.rx_axis_tuser.value = 0
    await RisingEdge(dut.clk)


async def playout_one_sample(dut) -> tuple[list[int], int]:
    dut.rx_playout_tick.value = 1
    await RisingEdge(dut.clk)
    dut.rx_playout_tick.value = 0
    await RisingEdge(dut.clk)
    assert int(dut.rx_audio_valid.value) == 1
    return unpack_frame(int(dut.rx_audio_data.value)), int(dut.rx_audio_underrun.value)


def make_rand_frames(rng: random.Random) -> list[list[int]]:
    frames = []
    for _ in range(SPP):
        frames.append([rng.randint(-8388608, 8388607) for _ in range(N_CH)])
    return frames


@cocotb.test()
async def test_tx_packetizer_bit_exact(dut):
    """TX byte stream matches aes67_rtp_codec.rtp_encode bit-exact with clamp, marker, wrap, backpressure."""
    rng = random.Random(20261225 + N_CH * 17 + SPP)
    pt = 98
    ssrc = 0xDEADBEEF
    init_seq = 0xFFFE
    init_ts = (0x100000000 - SPP) & 0xFFFFFFFF
    await init_and_reset(dut, jb_depth=1, pt=pt, tx_ssrc=ssrc,
                         init_seq=init_seq, init_ts=init_ts)
    dut.cfg_tx_en.value = 1

    # Packet 0: edge values including -8388608 (must clamp to -8388607) and marker=1
    edge_vals = [-8388608, -8388607, -1, 0, 1, 8388606, 8388607, -0x400000]
    frames0 = [[edge_vals[(s * N_CH + c) % len(edge_vals)] for c in range(N_CH)]
               for s in range(SPP)]
    frames1 = make_rand_frames(rng)
    frames2 = make_rand_frames(rng)

    tx_specs = [
        (frames0, 1, init_seq, init_ts),
        (frames1, 0, (init_seq + 1) & 0xFFFF, (init_ts + SPP) & 0xFFFFFFFF),
        (frames2, 1, (init_seq + 2) & 0xFFFF, (init_ts + 2 * SPP) & 0xFFFFFFFF),
    ]

    for idx, (frames, marker, exp_seq, exp_ts) in enumerate(tx_specs):
        await send_tx_packet(dut, frames, marker=marker)
        got = await recv_tx_axis_packet(
            dut,
            stall_rng=rng if not FULL_SCALE else None,
            stall_prob=0.35 if idx == 1 else 0.0,
        )
        exp = codec.rtp_encode(
            exp_seq,
            exp_ts,
            ssrc,
            frames_to_flat(frames),
            N_CH,
            payload_type=pt,
            marker=marker,
        )
        assert len(got) == PKT_BYTES
        assert got == exp, f"TX pkt {idx} mismatch:\n  got={got.hex()}\n  exp={exp.hex()}"

    await RisingEdge(dut.clk)
    assert int(dut.tx_pkt_cnt.value) == 3


@cocotb.test()
async def test_rx_jitter_buffer_and_full_decode(dut):
    """RX decodes 0x800000 un-clamped, primes, reorders, tracks gaps & underruns, and flushes cleanly."""
    rng = random.Random(20261226 + N_CH * 31 + SPP)
    pt = 97
    ssrc = 0xCAFEBABE
    depth = 1 if FULL_SCALE else 2
    await init_and_reset(dut, jb_depth=depth, pt=pt, tx_ssrc=0x1)
    dut.cfg_rx_en.value = 1

    if FULL_SCALE:
        # Full-scale 8ch x 48spp (1164-byte packet): verify bit-exact 0x800000 decode + playout
        frames = make_rand_frames(rng)
        frames[0][0] = -8388608
        # Build raw packet directly so byte 0..2 of sample 0 is literally 0x800000
        pkt = bytearray(codec.rtp_encode(10, 48000, ssrc, frames_to_flat(frames),
                                         N_CH, payload_type=pt))
        pkt[12] = 0x80
        pkt[13] = 0x00
        pkt[14] = 0x00
        await send_rx_axis_packet(dut, bytes(pkt))
        assert int(dut.rx_ssrc_locked.value) == 1
        assert int(dut.rx_primed.value) == 1
        assert int(dut.rx_pkt_cnt.value) == 1
        for s in range(SPP):
            got_fr, und = await playout_one_sample(dut)
            assert und == 0
            assert got_fr == frames[s], f"full-scale sample {s}: got {got_fr} exp {frames[s]}"
        return

    # Compact exhaustive jitter buffer tests
    base_ts = (0x100000000 - 2 * SPP) & 0xFFFFFFFF
    base_seq = 0xFFFE

    def make_pkt(seq_off: int, ts_off: int, frames: list[list[int]],
                 pkt_pt: int = pt, pkt_ssrc: int = ssrc,
                 raw_neg_fs: bool = False) -> bytes:
        seq = (base_seq + seq_off) & 0xFFFF
        ts = (base_ts + ts_off * SPP) & 0xFFFFFFFF
        b = bytearray(codec.rtp_encode(seq, ts, pkt_ssrc, frames_to_flat(frames),
                                       N_CH, payload_type=pkt_pt))
        if raw_neg_fs:
            b[12:15] = b"\x80\x00\x00"
        return bytes(b)

    f0 = make_rand_frames(rng)
    f0[0][0] = -8388608
    f1 = make_rand_frames(rng)
    f2 = make_rand_frames(rng)
    f3 = make_rand_frames(rng)
    f4 = make_rand_frames(rng)

    # First packet locks SSRC, NOT yet primed (depth=2)
    await send_rx_axis_packet(dut, make_pkt(0, 0, f0, raw_neg_fs=True))
    assert int(dut.rx_ssrc_locked.value) == 1
    assert int(dut.rx_locked_ssrc.value) == ssrc
    assert int(dut.rx_primed.value) == 0
    assert int(dut.rx_fill_pkts.value) == 1
    assert int(dut.rx_playout_ts.value) == base_ts

    # Unprimed playout yields silence without underrun or ts advance
    sil, und = await playout_one_sample(dut)
    assert sil == [0] * N_CH and und == 0
    assert int(dut.rx_playout_ts.value) == base_ts
    assert int(dut.rx_underrun_cnt.value) == 0

    # Out-of-order packet ts+2 arrives next (primes buffer, creates seq gap of 1)
    await send_rx_axis_packet(dut, make_pkt(2, 2, f2), gap_rng=rng)
    assert int(dut.rx_primed.value) == 1
    assert int(dut.rx_fill_pkts.value) == 2
    assert int(dut.rx_seq_gap_cnt.value) == 1

    # Duplicate packet ts+2 rejected
    await send_rx_axis_packet(dut, make_pkt(2, 2, f2))
    assert int(dut.rx_dup_cnt.value) == 1

    # Late packet ts-1 rejected (wrap-safe)
    await send_rx_axis_packet(dut, make_pkt(-1, -1, f3))
    assert int(dut.rx_late_cnt.value) == 1

    # Overrun packet ts+JB_SLOTS rejected
    await send_rx_axis_packet(dut, make_pkt(JB_SLOTS, JB_SLOTS, f3))
    assert int(dut.rx_overrun_cnt.value) == 1

    # Malformed packets: wrong version, wrong PT, wrong SSRC, truncated, oversized, tuser=1, unaligned ts
    bad_ver = bytearray(make_pkt(1, 1, f1))
    bad_ver[0] = 0x90
    await send_rx_axis_packet(dut, bytes(bad_ver))
    await send_rx_axis_packet(dut, make_pkt(1, 1, f1, pkt_pt=99))
    await send_rx_axis_packet(dut, make_pkt(1, 1, f1, pkt_ssrc=0x11111111))
    await send_rx_axis_packet(dut, make_pkt(1, 1, f1)[:-1])
    await send_rx_axis_packet(dut, make_pkt(1, 1, f1) + b"\x00")
    await send_rx_axis_packet(dut, make_pkt(1, 1, f1), tuser_at=5)
    unaligned = bytearray(make_pkt(1, 1, f1))
    bad_ts = (base_ts + SPP + 1) & 0xFFFFFFFF
    unaligned[4:8] = bad_ts.to_bytes(4, "big")
    await send_rx_axis_packet(dut, bytes(unaligned))
    assert int(dut.rx_malformed_cnt.value) == 7

    # Late gap fill for ts+1 arrives in time before playout reaches ts+1
    await send_rx_axis_packet(dut, make_pkt(1, 1, f1))
    assert int(dut.rx_fill_pkts.value) == 3
    assert int(dut.rx_seq_gap_cnt.value) == 1  # gap counter stays sticky

    # Playout pkt 0 (verify raw 0x800000 decoded to -8388608), pkt 1, pkt 2
    for exp_frames in (f0, f1, f2):
        for s in range(SPP):
            got_fr, und = await playout_one_sample(dut)
            assert und == 0
            assert got_fr == exp_frames[s], f"RX mismatch sample {s}: got={got_fr} exp={exp_frames[s]}"

    # Now buffer is empty (fill=0): playout pkt 3 -> underrun silence
    assert int(dut.rx_fill_pkts.value) == 0
    for s in range(SPP):
        got_fr, und = await playout_one_sample(dut)
        assert got_fr == [0] * N_CH and und == 1
    assert int(dut.rx_underrun_cnt.value) == 1

    # Recovery: pkt 4 arrives and plays out cleanly
    await send_rx_axis_packet(dut, make_pkt(4, 4, f4))
    for s in range(SPP):
        got_fr, und = await playout_one_sample(dut)
        assert und == 0 and got_fr == f4[s]

    # Soft flush clears lock/primed/fill and permits locking a new SSRC
    dut.cfg_rx_flush.value = 1
    await RisingEdge(dut.clk)
    dut.cfg_rx_flush.value = 0
    await RisingEdge(dut.clk)
    assert int(dut.rx_ssrc_locked.value) == 0
    assert int(dut.rx_primed.value) == 0
    assert int(dut.rx_fill_pkts.value) == 0

    new_ssrc = 0x55AA1234
    f_new = make_rand_frames(rng)
    pkt_new = codec.rtp_encode(1, 1000, new_ssrc, frames_to_flat(f_new),
                               N_CH, payload_type=pt)
    await send_rx_axis_packet(dut, pkt_new)
    assert int(dut.rx_ssrc_locked.value) == 1
    assert int(dut.rx_locked_ssrc.value) == new_ssrc


@cocotb.test()
async def test_tx_rx_full_duplex_loopback(dut):
    """TX -> RX loopback transfers PR #36-clamped L24 audio bit-exact end-to-end."""
    rng = random.Random(20261227 + N_CH * 13 + SPP)
    await init_and_reset(dut, jb_depth=1, pt=96, tx_ssrc=0xABCD0123,
                         init_seq=42, init_ts=4800)
    dut.cfg_tx_en.value = 1
    dut.cfg_rx_en.value = 1

    n_pkts = 1 if FULL_SCALE else 3
    for p in range(n_pkts):
        frames = make_rand_frames(rng)
        if p == 0:
            frames[0][0] = -8388608
        exp_frames = [[codec.clamp24(v) for v in fr] for fr in frames]
        await send_tx_packet(dut, frames, marker=p & 1)
        wire_pkt = await recv_tx_axis_packet(dut)
        await send_rx_axis_packet(dut, wire_pkt)
        for s in range(SPP):
            got_fr, und = await playout_one_sample(dut)
            assert und == 0
            assert got_fr == exp_frames[s], f"loopback pkt {p} sample {s}: got={got_fr} exp={exp_frames[s]}"
