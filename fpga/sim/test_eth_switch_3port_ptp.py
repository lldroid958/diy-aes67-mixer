# -----------------------------------------------------------------------------
# Tier-1 bit-exact cocotb scoreboard for eth_switch_3port_ptp +
# ptp_hw_timestamper cross-checked against tools/aes67_rtp_codec.py.
#
# Env vars matching compiled DUT parameters:
#   SW_MAX_FRAME_BYTES, SW_MIN_FRAME_BYTES, SW_FDB_ENTRIES, SW_CNT_W
#   SW_FULL_MTU=1 runs full-MTU (1522B, min 60B) 8ch x 48spp AES67 RTP/L24
#   (1206-byte Eth/IPv4/UDP/RTP frame) ST 2022-7 dual-path forwarding + 60-byte
#   padded L2 PTPv2 Sync timestamping.
# -----------------------------------------------------------------------------
from __future__ import annotations

import os
import random
import struct
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools"))
import aes67_rtp_codec as codec  # noqa: E402

MAX_FRAME = int(os.environ.get("SW_MAX_FRAME_BYTES", "256"))
MIN_FRAME = int(os.environ.get("SW_MIN_FRAME_BYTES", "14"))
FDB_ENTRIES = int(os.environ.get("SW_FDB_ENTRIES", "4"))
CNT_W = int(os.environ.get("SW_CNT_W", "16"))
FULL_MTU = os.environ.get("SW_FULL_MTU", "0") == "1"

MAC_PTP_L2 = bytes.fromhex("011B19000000")
MAC_BCAST = bytes.fromhex("FFFFFFFFFFFF")
MAC_AES67_MC = bytes.fromhex("01005E450001")
MAC_A = bytes.fromhex("02000000000A")
MAC_B = bytes.fromhex("02000000000B")
MAC_C = bytes.fromhex("02000000000C")
MAC_D = bytes.fromhex("02000000000D")


def pack_time(sec: int, ns: int) -> int:
    return ((sec & ((1 << 48) - 1)) << 32) | (ns & 0xFFFFFFFF)


def make_eth(dst: bytes, src: bytes, eth_type: int, payload: bytes,
             min_len: int = 0) -> bytes:
    frame = dst + src + struct.pack(">H", eth_type) + payload
    if len(frame) < min_len:
        frame += b"\x00" * (min_len - len(frame))
    return frame


def make_ipv4_udp(dst_mac: bytes, src_mac: bytes, dst_port: int, payload: bytes,
                  src_port: int = 5004, proto: int = 17, ihl: int = 5,
                  frag_word: int = 0, ip_len_override: int | None = None,
                  udp_len_override: int | None = None) -> bytes:
    udp_len = (8 + len(payload)) if udp_len_override is None else udp_len_override
    udp_hdr = struct.pack(">HHHH", src_port, dst_port, udp_len, 0)
    ip_hdr_bytes = ihl * 4
    ip_tot_len = (ip_hdr_bytes + 8 + len(payload)) if ip_len_override is None else ip_len_override
    opts = b"\x00" * (ip_hdr_bytes - 20)
    ip_hdr = struct.pack(
        ">BBHHHBBH4s4s",
        (4 << 4) | ihl, 0, ip_tot_len, 0, frag_word, 64, proto, 0,
        bytes([192, 168, 1, 10]), bytes([224, 0, 1, 129]),
    ) + opts
    return make_eth(dst_mac, src_mac, 0x0800, ip_hdr + udp_hdr + payload)


def get_port_field(sig, port: int, width: int) -> int:
    return (int(sig.value) >> (port * width)) & ((1 << width) - 1)


def get_port_signed(sig, port: int, width: int) -> int:
    raw = get_port_field(sig, port, width)
    if raw & (1 << (width - 1)):
        raw -= 1 << width
    return raw


def set_port_field(sig, port: int, width: int, val: int):
    cur = int(sig.value)
    mask = ((1 << width) - 1) << (port * width)
    cur = (cur & ~mask) | ((val & ((1 << width) - 1)) << (port * width))
    sig.value = cur


def ts_diff_oracle_ns(a: tuple[int, int], b: tuple[int, int]) -> int:
    dsec = a[0] - b[0]
    dns = a[1] - b[1]
    if dsec == 0:
        return dns
    if dsec == 1:
        return min(dns + 1_000_000_000, 1_000_000_000)
    if dsec == -1:
        return max(dns - 1_000_000_000, -1_000_000_000)
    return 1_000_000_000 if dsec > 0 else -1_000_000_000


def sub_corr_oracle(raw_ns: int, corr_ns: int) -> int:
    v = raw_ns - corr_ns
    return max(-1_000_000_000, min(1_000_000_000, v))


async def init_and_reset(dut, cycles: int = 4):
    cocotb.start_soon(Clock(dut.clk, 8, units="ns").start())
    dut.rst.value = 1
    dut.ptp_time_in.value = 0
    dut.cfg_port_fwd_en.value = 0b111
    dut.cfg_port_link_up.value = 0b11
    dut.cfg_rx_drop_on_busy.value = 0
    dut.cfg_learn_en.value = 0
    dut.cfg_uuc_flood_en.value = 1
    dut.cfg_mcast_flood_en.value = 1
    dut.cfg_ptp_trap_local.value = 1
    dut.cfg_domain_filter_en.value = 0
    dut.cfg_ptp_domain.value = 0
    dut.cfg_ptp_servo_port.value = 0
    dut.cfg_st2022_7_dup_en.value = 0
    dut.cfg_st2022_7_rx_mode.value = 0
    dut.fdb_wr_en.value = 0
    dut.fdb_wr_idx.value = 0
    dut.fdb_wr_valid.value = 0
    dut.fdb_wr_mac.value = 0
    dut.fdb_wr_port_mask.value = 0
    dut.fdb_wr_static.value = 0
    dut.rx_axis_tdata.value = 0
    dut.rx_axis_tvalid.value = 0
    dut.rx_axis_tlast.value = 0
    dut.rx_axis_tuser.value = 0
    dut.tx_axis_tready.value = 0b111
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def write_fdb(dut, idx: int, mac: bytes, port_mask: int,
                    valid: int = 1, static: int = 1):
    dut.fdb_wr_en.value = 1
    dut.fdb_wr_idx.value = idx
    dut.fdb_wr_valid.value = valid
    dut.fdb_wr_mac.value = int.from_bytes(mac, "big")
    dut.fdb_wr_port_mask.value = port_mask
    dut.fdb_wr_static.value = static
    await RisingEdge(dut.clk)
    dut.fdb_wr_en.value = 0
    await RisingEdge(dut.clk)


async def send_frame_capture(
    dut,
    port: int,
    frame: bytes,
    sof_time: tuple[int, int] | None = None,
    tuser_at: int | None = None,
    capture_ports: tuple[int, ...] = (0, 1, 2),
    drain_cycles: int | None = None,
    time_step_ns: int = 8,
):
    """Send frame on `port` while capturing TX frames, PTP RX/TX TS pulses, and servo pulses."""
    if drain_cycles is None:
        drain_cycles = len(frame) + 25
    tx_cur = {p: bytearray() for p in capture_ports}
    tx_frames: dict[int, list[bytes]] = {p: [] for p in capture_ports}
    rx_ts: dict[int, list[dict]] = {0: [], 1: [], 2: []}
    tx_ts: dict[int, list[dict]] = {0: [], 1: [], 2: []}
    servo_ev: list[dict] = []
    gm_switches: list[int] = []

    base_sec, base_ns = sof_time if sof_time is not None else (0, 0)
    idx = 0
    n = len(frame)
    total_after = 0

    def sample_outputs():
        for p in capture_ports:
            tv = (int(dut.tx_axis_tvalid.value) >> p) & 1
            tr = (int(dut.tx_axis_tready.value) >> p) & 1
            if tv and tr:
                b = (int(dut.tx_axis_tdata.value) >> (p * 8)) & 0xFF
                tx_cur[p].append(b)
                if (int(dut.tx_axis_tlast.value) >> p) & 1:
                    tx_frames[p].append(bytes(tx_cur[p]))
                    tx_cur[p] = bytearray()
        for p in range(3):
            if (int(dut.ptp_rx_ts_valid.value) >> p) & 1:
                rx_ts[p].append({
                    "hw": get_port_field(dut.ptp_rx_ts_hw_value, p, 80),
                    "msg_type": get_port_field(dut.ptp_rx_ts_msg_type, p, 4),
                    "seq": get_port_field(dut.ptp_rx_ts_seq_id, p, 16),
                    "domain": get_port_field(dut.ptp_rx_ts_domain, p, 8),
                    "is_l4": get_port_field(dut.ptp_rx_ts_is_l4, p, 1),
                    "two_step": get_port_field(dut.ptp_rx_ts_two_step, p, 1),
                    "corr_q16": get_port_signed(dut.ptp_rx_ts_corr_q16, p, 64),
                    "body_sec": get_port_field(dut.ptp_rx_ts_body_sec, p, 48),
                    "body_ns": get_port_field(dut.ptp_rx_ts_body_ns, p, 32),
                    "clock_id": f"{get_port_field(dut.ptp_rx_ts_clock_id, p, 64):016X}",
                    "port_num": get_port_field(dut.ptp_rx_ts_port_num, p, 16),
                })
            if (int(dut.ptp_tx_ts_valid.value) >> p) & 1:
                tx_ts[p].append({
                    "hw": get_port_field(dut.ptp_tx_ts_hw_value, p, 80),
                    "msg_type": get_port_field(dut.ptp_tx_ts_msg_type, p, 4),
                    "seq": get_port_field(dut.ptp_tx_ts_seq_id, p, 16),
                    "domain": get_port_field(dut.ptp_tx_ts_domain, p, 8),
                    "is_l4": get_port_field(dut.ptp_tx_ts_is_l4, p, 1),
                    "two_step": get_port_field(dut.ptp_tx_ts_two_step, p, 1),
                    "corr_q16": get_port_signed(dut.ptp_tx_ts_corr_q16, p, 64),
                    "body_sec": get_port_field(dut.ptp_tx_ts_body_sec, p, 48),
                    "body_ns": get_port_field(dut.ptp_tx_ts_body_ns, p, 32),
                    "clock_id": f"{get_port_field(dut.ptp_tx_ts_clock_id, p, 64):016X}",
                    "port_num": get_port_field(dut.ptp_tx_ts_port_num, p, 16),
                })
        if int(dut.servo_sample_valid.value) == 1:
            pe = int(dut.servo_phase_err_ns.value.signed_integer)
            pd = int(dut.servo_path_delay_ns.value.signed_integer)
            servo_ev.append({"phase_err_ns": pe, "path_delay_ns": pd})
        if int(dut.servo_gm_switch_pulse.value) == 1:
            gm_switches.append(int(dut.servo_gm_clock_id.value))

    cycle = 0
    while idx < n or total_after < drain_cycles:
        if sof_time is not None:
            tot_ns = base_ns + cycle * time_step_ns
            sec = base_sec + (tot_ns // 1_000_000_000)
            ns = tot_ns % 1_000_000_000
            dut.ptp_time_in.value = pack_time(sec, ns)
        if idx < n:
            set_port_field(dut.rx_axis_tvalid, port, 1, 1)
            set_port_field(dut.rx_axis_tdata, port, 8, frame[idx])
            set_port_field(dut.rx_axis_tlast, port, 1, 1 if idx == n - 1 else 0)
            set_port_field(dut.rx_axis_tuser, port, 1, 1 if (tuser_at is not None and idx == tuser_at) else 0)
            await RisingEdge(dut.clk)
            if (int(dut.rx_axis_tready.value) >> port) & 1:
                idx += 1
        else:
            set_port_field(dut.rx_axis_tvalid, port, 1, 0)
            set_port_field(dut.rx_axis_tlast, port, 1, 0)
            set_port_field(dut.rx_axis_tuser, port, 1, 0)
            await RisingEdge(dut.clk)
            total_after += 1
        sample_outputs()
        cycle += 1

    set_port_field(dut.rx_axis_tvalid, port, 1, 0)
    set_port_field(dut.rx_axis_tlast, port, 1, 0)
    set_port_field(dut.rx_axis_tuser, port, 1, 0)
    return tx_frames, rx_ts, tx_ts, servo_ev, gm_switches


@cocotb.test()
async def test_l2_and_l4_ptpv2_timestamping(dut):
    """L2 (0x88F7) and L4 (IPv4/UDP 319/320) PTPv2 timestampers match aes67_rtp_codec.py."""
    await init_and_reset(dut)
    dut.cfg_ptp_trap_local.value = 1

    if FULL_MTU:
        # Verify 60-byte padded L2 PTPv2 Sync at full MTU build
        sync_bytes = bytes.fromhex(codec.vectors()["ptp_sync"]["hex"])
        d_sync = codec.ptp_decode(sync_bytes)
        frame = make_eth(MAC_PTP_L2, MAC_A, 0x88F7, sync_bytes, min_len=60)
        sof = (0x00001234, 555_000_123)
        tx_f, rx_ts, tx_ts, _, _ = await send_frame_capture(dut, 0, frame, sof_time=sof)
        assert tx_f[2] == [frame] and tx_f[1] == []
        assert len(rx_ts[0]) == 1 and len(tx_ts[2]) == 1
        ev = rx_ts[0][0]
        assert ev["hw"] == pack_time(*sof)
        assert ev["msg_type"] == d_sync["message_type"]
        assert ev["seq"] == d_sync["seq"]
        assert ev["clock_id"] == d_sync["clock_id"]
        assert ev["is_l4"] == 0 and ev["two_step"] == 1
        return

    vecs = codec.vectors()
    cases = [
        ("ptp_sync", False, 319, 60, (100, 1000)),
        ("ptp_follow_up", False, 320, 60, (100, 5000)),
        ("ptp_delay_req", False, 319, 60, (100, 9000)),
        ("ptp_delay_resp", False, 320, 0, (100, 12000)),
        ("ptp_sync", True, 319, 0, (200, 2000)),
        ("ptp_follow_up", True, 320, 0, (200, 6000)),
        ("ptp_delay_req", True, 319, 0, (200, 10000)),
        ("ptp_delay_resp", True, 320, 0, (200, 14000)),
    ]
    for name, is_l4, udp_port, min_len, sof in cases:
        raw = bytes.fromhex(vecs[name]["hex"])
        dec = codec.ptp_decode(raw)
        if is_l4:
            frame = make_ipv4_udp(MAC_PTP_L2, MAC_A, udp_port, raw, src_port=udp_port)
        else:
            frame = make_eth(MAC_PTP_L2, MAC_A, 0x88F7, raw, min_len=min_len)
        tx_f, rx_ts, tx_ts, _, _ = await send_frame_capture(dut, 0, frame, sof_time=sof)
        assert tx_f[2] == [frame], f"{name} l4={is_l4} did not trap to port 2"
        assert tx_f[1] == [], f"{name} l4={is_l4} leaked to port 1"
        assert len(rx_ts[0]) == 1, f"{name} l4={is_l4}: expected 1 RX TS, got {rx_ts[0]}"
        assert len(tx_ts[2]) == 1, f"{name} l4={is_l4}: expected 1 TX TS on port 2"
        ev = rx_ts[0][0]
        assert ev["hw"] == pack_time(*sof), f"{name}: SOF TS mismatch"
        assert ev["msg_type"] == dec["message_type"]
        assert ev["seq"] == dec["seq"]
        assert ev["domain"] == dec["domain"]
        assert ev["is_l4"] == (1 if is_l4 else 0)
        assert ev["two_step"] == (1 if dec["two_step"] else 0)
        assert ev["corr_q16"] == dec["correction_raw"]
        assert ev["clock_id"] == dec["clock_id"]
        assert ev["port_num"] == dec["port"]
        if "origin_timestamp" in dec:
            exp_ts = dec["origin_timestamp"]
        elif "precise_origin_timestamp" in dec:
            exp_ts = dec["precise_origin_timestamp"]
        else:
            exp_ts = dec["receive_timestamp"]
        assert (ev["body_sec"], ev["body_ns"]) == exp_ts

    # Domain filter: reject domain 0 when filter enabled for domain 4
    dut.cfg_domain_filter_en.value = 1
    dut.cfg_ptp_domain.value = 4
    raw_sync = bytes.fromhex(vecs["ptp_sync"]["hex"])
    _, rx_ts, _, _, _ = await send_frame_capture(
        dut, 0, make_eth(MAC_PTP_L2, MAC_A, 0x88F7, raw_sync), sof_time=(300, 100)
    )
    assert rx_ts[0] == []
    dut.cfg_domain_filter_en.value = 0

    # Malformed PTP rejections: wrong UDP port (Sync on 320), bad version, bad msg len, ns>=1e9, tuser, frag IPv4
    err_before = get_port_field(dut.ptp_rx_ts_err_cnt, 0, CNT_W)
    bad_frames = [
        (make_ipv4_udp(MAC_PTP_L2, MAC_A, 320, raw_sync), None),
        (make_eth(MAC_PTP_L2, MAC_A, 0x88F7, bytes([0x00, 0x01]) + raw_sync[2:]), None),
        (make_eth(MAC_PTP_L2, MAC_A, 0x88F7, raw_sync[:2] + b"\x00\x30" + raw_sync[4:]), None),
        (make_eth(MAC_PTP_L2, MAC_A, 0x88F7, raw_sync[:40] + (1_000_000_000).to_bytes(4, "big")), None),
        (make_eth(MAC_PTP_L2, MAC_A, 0x88F7, raw_sync), 20),
    ]
    for bf, tu in bad_frames:
        _, rx_ts, _, _, _ = await send_frame_capture(dut, 0, bf, sof_time=(400, 0), tuser_at=tu)
        assert rx_ts[0] == [], f"malformed PTP unexpectedly emitted timestamp: {rx_ts[0]}"
    assert get_port_field(dut.ptp_rx_ts_err_cnt, 0, CNT_W) == err_before + len(bad_frames)

    # Fragmented IPv4 UDP 319 must be ignored (no timestamp)
    frag = make_ipv4_udp(MAC_PTP_L2, MAC_A, 319, raw_sync, frag_word=0x2000)
    _, rx_ts, _, _, _ = await send_frame_capture(dut, 0, frag, sof_time=(400, 10))
    assert rx_ts[0] == []


@cocotb.test()
async def test_servo_offset_and_gm_switch(dut):
    """IEEE 1588-2008 2-step/1-step offset calculator with corrField, rollover & GM switch."""
    if FULL_MTU:
        return
    await init_and_reset(dut)
    dut.cfg_ptp_servo_port.value = 0
    dut.cfg_ptp_trap_local.value = 1

    gm1 = "001DC1FFFE123456"
    gm2 = "001DC1FFFEABCDEF"
    local_clk = "001DC1FFFE000099"

    # Case 1: Second rollover + positive/negative correctionField (2-step)
    t1 = (10, 999_999_900)
    t2 = (11, 50)                # raw m2s = +150 ns
    sync_corr = 12.25            # +12.25 ns
    fu_corr = 12.75              # total sync+fu = +25.0 ns -> m2s = 125 ns
    t3 = (11, 5000)
    t4 = (11, 4940)              # raw s2m = -60 ns
    dresp_corr = -25.75          # floor(-25.75) = -26 ns -> s2m = -60 - (-26) = -34 ns

    sync_pkt = codec.ptp_encode("Sync", flags=codec.FLAG_TWO_STEP,
                                correction_ns=sync_corr, clock_id=gm1, port=1, seq=11)
    fu_pkt = codec.ptp_encode("Follow_Up", correction_ns=fu_corr, clock_id=gm1,
                              port=1, seq=11, timestamp=t1)
    dreq_pkt = codec.ptp_encode("Delay_Req", clock_id=local_clk, port=1, seq=22)
    dresp_pkt = codec.ptp_encode("Delay_Resp", correction_ns=dresp_corr, clock_id=gm1,
                                 port=1, seq=22, timestamp=t4,
                                 requesting_clock_id=local_clk, requesting_port=1)

    await send_frame_capture(dut, 0, make_eth(MAC_PTP_L2, MAC_A, 0x88F7, sync_pkt), sof_time=t2)
    await send_frame_capture(dut, 0, make_eth(MAC_PTP_L2, MAC_A, 0x88F7, fu_pkt), sof_time=(11, 1000))
    # Delay_Req exits Port 0 (sent from Port 2)
    _, _, tx_ts, _, _ = await send_frame_capture(
        dut, 2, make_eth(MAC_PTP_L2, MAC_B, 0x88F7, dreq_pkt), sof_time=t3
    )
    assert len(tx_ts[0]) == 1
    t3_actual_hw = tx_ts[0][0]["hw"]
    t3_actual = (t3_actual_hw >> 32, t3_actual_hw & 0xFFFFFFFF)
    # Delay_Resp arrives on Port 0 -> fires servo_sample_valid!
    _, _, _, servo_ev, gm_sw = await send_frame_capture(
        dut, 0, make_eth(MAC_PTP_L2, MAC_A, 0x88F7, dresp_pkt), sof_time=(11, 9000)
    )
    assert gm_sw == []
    assert len(servo_ev) == 1
    tot_corr_q16 = int(round(sync_corr * 65536)) + int(round(fu_corr * 65536))
    m2s_exp = sub_corr_oracle(ts_diff_oracle_ns(t2, t1), tot_corr_q16 >> 16)
    s2m_exp = sub_corr_oracle(ts_diff_oracle_ns(t4, t3_actual), int(round(dresp_corr * 65536)) >> 16)
    exp_pe = (m2s_exp - s2m_exp) >> 1
    exp_pd = (m2s_exp + s2m_exp) >> 1
    assert servo_ev[0]["phase_err_ns"] == exp_pe, (
        f"pe got={servo_ev[0]['phase_err_ns']} exp={exp_pe} m2s={m2s_exp} s2m={s2m_exp} t3={t3_actual}"
    )
    assert servo_ev[0]["path_delay_ns"] == exp_pd, (
        f"pd got={servo_ev[0]['path_delay_ns']} exp={exp_pd}"
    )

    # Case 2: 1-step Sync from new GM -> triggers servo_gm_switch_pulse
    sync_gm2 = codec.ptp_encode("Sync", flags=0, clock_id=gm2, port=1, seq=1,
                                timestamp=(12, 1000))
    _, _, _, _, gm_sw = await send_frame_capture(
        dut, 0, make_eth(MAC_PTP_L2, MAC_A, 0x88F7, sync_gm2), sof_time=(12, 1200)
    )
    assert gm_sw == [int(gm2, 16)]


@cocotb.test()
async def test_switch_forwarding_fdb_learning_and_st2022_7(dut):
    """FDB unicast, SA learning, multicast pruning, broadcast, loop prevention & ST 2022-7."""
    if FULL_MTU:
        return
    await init_and_reset(dut)
    dut.cfg_uuc_flood_en.value = 0
    dut.cfg_mcast_flood_en.value = 0
    dut.cfg_learn_en.value = 1

    # Static FDB: MAC_B -> Port 1, MAC_AES67_MC -> Port 2
    await write_fdb(dut, 0, MAC_B, 0b010, valid=1, static=1)
    await write_fdb(dut, 1, MAC_AES67_MC, 0b100, valid=1, static=1)

    # Unknown unicast dropped when uuc_flood_en=0
    f_uuc = make_eth(MAC_C, MAC_A, 0x88B5, b"\xAA\xBB\xCC\xDD")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, f_uuc)
    assert tx_f == {0: [], 1: [], 2: []}
    assert get_port_field(dut.drop_filter_cnt, 0, CNT_W) == 1

    # Known unicast MAC_B from Port 0 -> Port 1 only; also learns MAC_A -> Port 0!
    f_ab = make_eth(MAC_B, MAC_A, 0x88B5, b"\x11\x22\x33\x44")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, f_ab)
    assert tx_f == {0: [], 1: [f_ab], 2: []}

    # Reply from Port 1 to learned MAC_A -> Port 0 only (even with uuc_flood_en=0)
    f_ba = make_eth(MAC_A, MAC_B, 0x88B5, b"\x55\x66\x77\x88")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 1, f_ba)
    assert tx_f == {0: [f_ba], 1: [], 2: []}

    # Static entry protection: frame with SA=MAC_B arriving on Port 2 must NOT move static entry
    f_b_spoof = make_eth(MAC_A, MAC_B, 0x88B5, b"\x99\x00")
    await send_frame_capture(dut, 2, f_b_spoof)
    f_to_b = make_eth(MAC_B, MAC_A, 0x88B5, b"\xDE\xAD")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, f_to_b)
    assert tx_f == {0: [], 1: [f_to_b], 2: []}

    # Broadcast floods to other ports only (split-horizon loop prevention)
    f_bc = make_eth(MAC_BCAST, MAC_A, 0x88B5, b"\xBE\xEF")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, f_bc)
    assert tx_f == {0: [], 1: [f_bc], 2: [f_bc]}

    # Multicast pruned by static FDB entry: MAC_AES67_MC from Port 0 -> Port 2 only
    f_mc = make_eth(MAC_AES67_MC, MAC_C, 0x88B5, b"\xCA\xFE")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, f_mc)
    assert tx_f == {0: [], 1: [], 2: [f_mc]}

    # ST 2022-7 TX duplication: Port 2 -> Port 0 & Port 1 simultaneously
    dut.cfg_st2022_7_dup_en.value = 1
    dut.cfg_port_link_up.value = 0b11
    f_dup = make_eth(MAC_B, MAC_D, 0x88B5, b"\x01\x02\x03\x04")
    tx_f, _, _, _, _ = await send_frame_capture(dut, 2, f_dup)
    assert tx_f == {0: [f_dup], 1: [f_dup], 2: []}
    assert int(dut.st2022_7_dup_cnt.value) == 1

    # Link failover: Port 1 link down -> dup sends to Port 0 only
    dut.cfg_port_link_up.value = 0b01
    tx_f, _, _, _, _ = await send_frame_capture(dut, 2, f_dup)
    assert tx_f == {0: [f_dup], 1: [], 2: []}

    # ST 2022-7 RX mode = P0 only (2'b01): Port 1 -> Port 2 gated off
    dut.cfg_port_link_up.value = 0b11
    dut.cfg_st2022_7_rx_mode.value = 0b01
    tx_f, _, _, _, _ = await send_frame_capture(dut, 1, f_mc)
    assert tx_f == {0: [], 1: [], 2: []}
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, f_mc)
    assert tx_f == {0: [], 1: [], 2: [f_mc]}


@cocotb.test()
async def test_arbitration_backpressure_and_drops(dut):
    """Round-robin fairness under contention, AXI-Stream backpressure, and all drop counters."""
    if FULL_MTU:
        return
    rng = random.Random(20261225)
    await init_and_reset(dut)
    await write_fdb(dut, 0, MAC_C, 0b100, valid=1, static=1)

    # Error (tuser), runt (<14 B), oversize (>MAX_FRAME)
    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, make_eth(MAC_C, MAC_A, 0x88B5, b"\x01\x02"), tuser_at=5)
    assert tx_f == {0: [], 1: [], 2: []}
    assert get_port_field(dut.drop_err_cnt, 0, CNT_W) == 1

    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, b"\x01\x02\x03\x04\x05")
    assert tx_f == {0: [], 1: [], 2: []}
    assert get_port_field(dut.drop_runt_cnt, 0, CNT_W) == 1

    tx_f, _, _, _, _ = await send_frame_capture(dut, 0, make_eth(MAC_C, MAC_A, 0x88B5, b"\xAA" * MAX_FRAME))
    assert tx_f == {0: [], 1: [], 2: []}
    assert get_port_field(dut.drop_ovf_cnt, 0, CNT_W) == 1

    # Simultaneous Port 0 and Port 1 -> Port 2 with random Port 2 backpressure
    f0 = make_eth(MAC_C, MAC_A, 0x88B5, bytes(range(16)))
    f1 = make_eth(MAC_C, MAC_B, 0x88B5, bytes(range(16, 32)))
    dut.tx_axis_tready.value = 0b011  # stall Port 2 initially so both queue up
    for i in range(len(f0)):
        dut.rx_axis_tvalid.value = 0b011
        dut.rx_axis_tdata.value = f0[i] | (f1[i] << 8)
        dut.rx_axis_tlast.value = 0b011 if i == len(f0) - 1 else 0
        await RisingEdge(dut.clk)
    dut.rx_axis_tvalid.value = 0
    dut.rx_axis_tlast.value = 0

    # With cfg_rx_drop_on_busy=1, sending a 3rd frame on busy Port 0 drops it
    dut.cfg_rx_drop_on_busy.value = 1
    f_busy = make_eth(MAC_C, MAC_D, 0x88B5, b"\xDE\xAD\xBE\xEF")
    for i, b in enumerate(f_busy):
        set_port_field(dut.rx_axis_tvalid, 0, 1, 1)
        set_port_field(dut.rx_axis_tdata, 0, 8, b)
        set_port_field(dut.rx_axis_tlast, 0, 1, 1 if i == len(f_busy) - 1 else 0)
        await RisingEdge(dut.clk)
    set_port_field(dut.rx_axis_tvalid, 0, 1, 0)
    set_port_field(dut.rx_axis_tlast, 0, 1, 0)
    dut.cfg_rx_drop_on_busy.value = 0
    await RisingEdge(dut.clk)
    assert get_port_field(dut.drop_busy_cnt, 0, CNT_W) == 1

    # Now drain Port 2 with random backpressure: must receive f0 and f1 bit-exact
    got2 = []
    cur = bytearray()
    for _ in range(250):
        rdy2 = 1 if rng.random() > 0.35 else 0
        dut.tx_axis_tready.value = 0b011 | (rdy2 << 2)
        await RisingEdge(dut.clk)
        if rdy2 and ((int(dut.tx_axis_tvalid.value) >> 2) & 1):
            cur.append(get_port_field(dut.tx_axis_tdata, 2, 8))
            if (int(dut.tx_axis_tlast.value) >> 2) & 1:
                got2.append(bytes(cur))
                cur = bytearray()
                if len(got2) == 2:
                    break
    assert got2 == [f0, f1], f"round-robin mismatch: {len(got2)} frames"


@cocotb.test()
async def test_aes67_rtp_frame_passthrough(dut):
    """Real AES67 L24 RTP packet inside Eth/IPv4/UDP(5004) passes bit-exact with 0 PTP events."""
    await init_and_reset(dut)
    dut.cfg_st2022_7_dup_en.value = 1
    dut.cfg_port_link_up.value = 0b11
    await write_fdb(dut, 0, MAC_AES67_MC, 0b011, valid=1, static=1)

    if FULL_MTU:
        channels, spp = 8, 48
        samples = [((i * 37) % 2001) - 1000 for i in range(channels * spp)]
    else:
        channels, spp = 4, 4
        samples = [((i * 19) % 1001) - 500 for i in range(channels * spp)]

    rtp_pkt = codec.rtp_encode(0x1234, 48000, 0xDEADBEEF, samples, channels)
    eth_frame = make_ipv4_udp(MAC_AES67_MC, MAC_A, 5004, rtp_pkt, src_port=5004)
    assert len(eth_frame) <= MAX_FRAME

    # Port 2 -> Port 0 & Port 1 (ST 2022-7 dual-path)
    tx_f, rx_ts, tx_ts, _, _ = await send_frame_capture(dut, 2, eth_frame)
    assert tx_f == {0: [eth_frame], 1: [eth_frame], 2: []}
    assert rx_ts[2] == [] and tx_ts[0] == [] and tx_ts[1] == []
    decoded = codec.rtp_decode(tx_f[0][0][42:], channels)
    assert decoded["samples"] == samples
    assert decoded["seq"] == 0x1234 and decoded["ssrc"] == 0xDEADBEEF

    # Port 0 -> Port 2 bit-exact
    await write_fdb(dut, 0, MAC_AES67_MC, 0b100, valid=1, static=1)
    tx_f, rx_ts, tx_ts, _, _ = await send_frame_capture(dut, 0, eth_frame)
    assert tx_f == {0: [], 1: [], 2: [eth_frame]}
    assert rx_ts[0] == [] and tx_ts[2] == []
