# -----------------------------------------------------------------------------
# GAP-19 LVDS-EXP v1.0 compliance suite (cocotb >=1.8,<2.0; Verilator per CI,
# also runs on Icarus). Tier-1 philosophy (docs/13): audio round-trip is
# BIT-EXACT (0 tolerance). A Python far-end emulator forwards DUT TX symbols
# into DUT RX (models an autonomously transmitting third-party module), and can
# rewrite proto_major (with recomputed CRC), inject single-bit/burst errors,
# and pause (RX_CLK stop / unplug).
#
# Run (repo root): see CI-style make invocation in the task answer; env vars
# LVDS_N_CH / LVDS_SYM_DIV / LVDS_FRAME_SYMS / LVDS_FRAMES_PER_SF / ... must
# mirror any -G parameter overrides (repo convention, cf. test_tier1_crossbar).
# Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
# -----------------------------------------------------------------------------
from __future__ import annotations

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer
from cocotb.utils import get_sim_time

N_CH          = int(os.environ.get("LVDS_N_CH", "8"))
SYM_DIV       = int(os.environ.get("LVDS_SYM_DIV", "4"))
FRAME_SYMS    = int(os.environ.get("LVDS_FRAME_SYMS", "512"))
FRAMES_PER_SF = int(os.environ.get("LVDS_FRAMES_PER_SF", "24"))
LOCK_THRESH   = int(os.environ.get("LVDS_LOCK_THRESH", "3"))
CRC_ERR_LIMIT = int(os.environ.get("LVDS_CRC_ERR_LIMIT", "3"))
RX_TIMEOUT_CYC = int(os.environ.get("LVDS_RX_TIMEOUT_CYC", str(2 * FRAME_SYMS * SYM_DIV)))
MAJOR     = int(os.environ.get("LVDS_PROTO_MAJOR", "1"))
MINOR     = int(os.environ.get("LVDS_PROTO_MINOR", "0"))
DEVICE_ID = int(os.environ.get("LVDS_DEVICE_ID", "0xF0"), 0)

PAY_BITS      = N_CH * 24
PAY_NIBS      = 6 * N_CH
SYNC_WORD     = 0xF65A
CRC_INIT      = 0xFFFF
IDX_CRC_FIRST = 12 + PAY_NIBS
IDX_CRC_LAST  = 15 + PAY_NIBS
FRAME_CLKS    = FRAME_SYMS * SYM_DIV
HDR_SF_BIT    = 8
HDR_AV_BIT    = 9
CLK_NS        = 10


def crc16_nib(crc: int, nib: int) -> int:
    """CRC-16/CCITT-FALSE nibble step, MSB-first (mirrors RTL exactly)."""
    for i in range(3, -1, -1):
        fb = ((crc >> 15) & 1) ^ ((nib >> i) & 1)
        crc = (crc << 1) & 0xFFFF
        if fb:
            crc ^= 0x1021
    return crc


def pack_samples(samples):
    v = 0
    for c in range(N_CH):
        v |= (samples[c] & 0xFFFFFF) << (24 * c)
    return v


def unpack_samples(v):
    return [(v >> (24 * c)) & 0xFFFFFF for c in range(N_CH)]


class FarEnd:
    """Far-end module emulator. 'loop': verbatim turnaround (1-clk delay).
    'mismatch': rewrite proto_major + recompute CRC (CRC-valid, wrong version).
    'pause': stop forwarding (RX_CLK stop / unplug)."""

    def __init__(self, dut, state):
        self.dut = dut
        self.state = state
        self.mode = "loop"
        self.bad_major = (MAJOR + 1) & 0xF
        self.enabled = True
        self.reset()

    def reset(self):
        self.shift = 0
        self.idx = None
        self.crc = CRC_INIT
        self.frame_no = 0
        self.injections = []          # [frames_ahead, symbol_idx, xor_mask]
        self.records = {}             # seq -> {av,samples,hdr,t_ps,corrupt}
        self.audit = []               # ordered (seq, av, samples) pre-corruption
        self.hdr_nibs = []
        self.pay_nibs = []
        self._cur_seq = None
        self._cur_hdr = 0
        self._cur_t = 0
        self._cur_corrupt = False

    def set_pause(self, p):
        self.mode = "pause" if p else "loop"
        self.reset()

    def inject(self, frames_ahead, idx, mask):
        self.injections.append([frames_ahead, idx, mask])

    async def wait_frame_start(self):
        for _ in range(2 * FRAME_SYMS * SYM_DIV + 16):
            await RisingEdge(self.dut.clk)
            if self.idx == 4:
                return
        raise AssertionError("far-end: no frame start observed")

    def _corrupt(self, idx, nib):
        hit = False
        for inj in self.injections:
            if inj[0] == 0 and inj[1] == idx:
                nib ^= inj[2]
                inj[0] = -1
                hit = True
        if hit:
            self._cur_corrupt = True
            if self._cur_seq is not None and self._cur_seq in self.records:
                self.records[self._cur_seq]["corrupt"] = True
        return nib

    async def run(self):
        d = self.dut
        d.rx_lane_data.value = 0
        d.rx_sym_valid.value = 0
        while True:
            await RisingEdge(d.clk)
            out_valid = 0
            out_nib = 0
            if (not self.state.get("rst_active", False)
                    and self.enabled and self.mode != "pause"
                    and int(d.tx_sym_tick.value) == 1):
                nib = int(d.tx_lane_data.value)
                if self.idx is None:
                    self.shift = ((self.shift << 4) | nib) & 0xFFFF
                    if self.shift == SYNC_WORD:
                        self.idx = 4
                        self.crc = CRC_INIT
                        self.hdr_nibs = []
                        self.pay_nibs = []
                else:
                    idx = self.idx
                    if idx == 4:
                        self.crc = CRC_INIT
                        self.hdr_nibs = []
                        self.pay_nibs = []
                        self._cur_seq = None
                        self._cur_corrupt = False
                    if 4 <= idx < 12:
                        if self.mode == "mismatch" and idx == 4:
                            nib = self.bad_major
                        self.hdr_nibs.append(nib)
                        self.crc = crc16_nib(self.crc, nib)
                    elif 12 <= idx < IDX_CRC_FIRST:
                        self.pay_nibs.append(nib)
                        self.crc = crc16_nib(self.crc, nib)
                    elif IDX_CRC_FIRST <= idx <= IDX_CRC_LAST:
                        if self.mode == "mismatch":
                            k = idx - IDX_CRC_FIRST
                            nib = (self.crc >> (12 - 4 * k)) & 0xF
                    if idx == 11:
                        hdr = 0
                        for x in self.hdr_nibs:
                            hdr = (hdr << 4) | x
                        self._cur_hdr = hdr
                        self._cur_seq = hdr & 0xFF
                        self._cur_t = get_sim_time(units="ps")
                    if idx == IDX_CRC_FIRST - 1:
                        samples = []
                        for c in range(N_CH):
                            v = 0
                            for j in range(6):
                                v = (v << 4) | self.pay_nibs[6 * c + j]
                            samples.append(v)
                        av = (self._cur_hdr >> HDR_AV_BIT) & 1
                        self.records[self._cur_seq] = {
                            "av": av, "samples": samples, "hdr": self._cur_hdr,
                            "t_ps": self._cur_t, "corrupt": self._cur_corrupt}
                        self.audit.append((self._cur_seq, av, samples))
                        while len(self.records) > 4096:
                            self.records.pop(next(iter(self.records)))
                    nib = self._corrupt(idx, nib)
                    self.idx = (idx + 1) % FRAME_SYMS
                    if self.idx == 0:
                        self.frame_no += 1
                        for inj in self.injections:
                            if inj[0] > 0:
                                inj[0] -= 1
                        self.injections = [i for i in self.injections if i[0] >= 0]
                out_valid = 1
                out_nib = nib
            d.rx_lane_data.value = out_nib
            d.rx_sym_valid.value = out_valid


async def tx_driver(dut, state):
    """Drive one frame per ready window; record handed-over samples in order."""
    dut.tx_valid.value = 0
    dut.tx_data.value = 0
    rng = random.Random(state.get("seed", 1))
    corners = [0x000000, 0x7FFFFF, 0x800000, 0x800001, 0xFFFFFF, 0x555555, 0xAAAAAA]
    while True:
        await FallingEdge(dut.clk)
        dut.tx_valid.value = 0
        if state.get("rst_active", False):
            continue
        if int(dut.prsnt_n.value) == 0 and int(dut.tx_ready.value) == 1:
            fi = state.get("frame_i", 0)
            if state.get("pattern") == "corner":
                samples = [corners[(fi + c) % len(corners)] for c in range(N_CH)]
            else:
                samples = [rng.getrandbits(24) for c in range(N_CH)]
            state["frame_i"] = fi + 1
            dut.tx_data.value = pack_samples(samples)
            dut.tx_valid.value = 1       # guaranteed handshake at next posedge
            state["tx_q"].append(samples)


async def rx_monitor(dut, state):
    """Fall-sampled transfer prediction (exact): transfer at next posedge iff
    rx_valid && rx_ready at fall. Also checks the RTL hold-under-stall property."""
    prev = None
    pending_sf = 0
    while True:
        await FallingEdge(dut.clk)
        if state.get("rst_active", False):
            prev = None
            continue
        v = int(dut.rx_valid.value)
        r = int(dut.rx_ready.value)
        data = int(dut.rx_data.value)
        hdr = int(dut.rx_hdr.value)
        sf = int(dut.superframe_sync.value)
        t = get_sim_time(units="ps")
        seq = hdr & 0xFF
        if prev is not None and prev["v"] and not prev["r"]:
            assert v == 1, "rx_valid dropped while stalled"
            assert data == prev["data"], "rx_data changed while stalled"
            assert hdr == prev["hdr"], "rx_hdr changed while stalled"
        if v and (prev is None or not prev["v"] or seq != prev["seq"]):
            pending_sf = sf
        if v and r:
            state["rx_log"].append({
                "seq": seq, "av": (hdr >> HDR_AV_BIT) & 1,
                "samples": unpack_samples(data), "hdr": hdr,
                "t_ps": t, "sf": pending_sf})
            if pending_sf:
                state["sf_times"].append(t)
        prev = {"v": v, "r": r, "data": data, "hdr": hdr, "seq": seq}


async def ready_toggle(dut):
    """Backpressure pattern driven at rising edges (stable at fall sampling)."""
    i = 0
    while True:
        await RisingEdge(dut.clk)
        dut.rx_ready.value = 1 if (i % 7) < 3 else 0
        i += 1


async def do_reset(dut, state):
    state["rst_active"] = True
    dut.rst.value = 1
    dut.prsnt_n.value = 1
    dut.tx_valid.value = 0
    dut.tx_data.value = 0
    dut.rx_ready.value = 0
    dut.tx_cap_flags.value = 0
    for _ in range(4):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    state["rst_active"] = False
    await FallingEdge(dut.clk)
    assert int(dut.tx_oe.value) == 0, "tx_oe not 0 after reset"
    assert int(dut.link_up.value) == 0, "link_up not 0 after reset"
    assert int(dut.rx_valid.value) == 0, "rx_valid not 0 after reset"
    assert int(dut.rx_data.value) == 0, "rx_data not 0 after reset"
    assert int(dut.crc_err_cnt.value) == 0
    assert int(dut.sync_loss_cnt.value) == 0
    assert int(dut.tx_underrun_cnt.value) == 0
    assert int(dut.rx_overrun_cnt.value) == 0


async def _setup(dut, seed=1):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, units="ns").start())
    state = {"tx_q": [], "rx_log": [], "sf_times": [], "rst_active": True,
             "frame_i": 0, "seed": seed, "pattern": "random"}
    fe = FarEnd(dut, state)
    cocotb.start_soon(fe.run())
    cocotb.start_soon(tx_driver(dut, state))
    cocotb.start_soon(rx_monitor(dut, state))
    await do_reset(dut, state)
    return state, fe


async def wait_link(dut, up=True, timeout_clks=None):
    if timeout_clks is None:
        timeout_clks = (LOCK_THRESH + 3) * FRAME_CLKS
    want = 1 if up else 0
    for _ in range(timeout_clks):
        await RisingEdge(dut.clk)
        if int(dut.link_up.value) == want:
            return
    raise AssertionError("link_up did not reach %d within %d clks" % (want, timeout_clks))


def check_stage1(fe, tx_q):
    """Fabric->wire: every transmitted av=1 frame matches handed-over samples."""
    qi = 0
    for (seq, av, samples) in fe.audit:
        if av:
            assert qi < len(tx_q), "stage1: more wire audio frames than handshakes"
            assert samples == tx_q[qi], \
                "stage1 BIT-EXACT FAIL seq=%d: %r != %r" % (seq, samples, tx_q[qi])
            qi += 1
    assert len(tx_q) - qi <= 2, "stage1: unexplained missing frames"


def check_stage2(state, fe, clean=True, allow_overrun=False):
    """Wire->fabric: delivered frames bit-exact vs far-end records; every seq
    gap must be explained (CRC-corrupted drop, or overrun if allowed)."""
    last = None
    gaps = 0
    for e in state["rx_log"]:
        s = e["seq"]
        rec = fe.records.get(s)
        assert rec is not None, "stage2: no far-end record for seq %d" % s
        assert not rec["corrupt"], "stage2: CRC-corrupt frame was delivered!"
        assert e["av"] == rec["av"], "stage2: audio_valid mismatch seq %d" % s
        if e["av"]:
            assert e["samples"] == rec["samples"], \
                "stage2 BIT-EXACT FAIL seq=%d" % s
        else:
            assert all(x == 0 for x in e["samples"]), "stage2: mute frame nonzero"
        assert (e["hdr"] >> 28) & 0xF == MAJOR
        assert (e["hdr"] >> 24) & 0xF == MINOR
        assert (e["hdr"] >> 16) & 0xFF == DEVICE_ID
        assert e["sf"] == ((e["hdr"] >> HDR_SF_BIT) & 1), "stage2: sf flag mismatch"
        if last is not None:
            g = (s - last - 1) & 0xFF
            if g:
                gaps += g
                if clean:
                    raise AssertionError("stage2: unexpected gap %d after seq %d" % (g, last))
                for kk in range(1, g + 1):
                    sk = (last + kk) & 0xFF
                    r2 = fe.records.get(sk)
                    assert r2 is not None and (r2["corrupt"] or allow_overrun), \
                        "stage2: unexplained dropped seq %d" % sk
        last = s
    return gaps


@cocotb.test()
async def test_reset_presence_gate(dut):
    """Reset clears everything; tx_oe/link_up stay 0 while absent; lock on plug."""
    state, fe = await _setup(dut)
    for _ in range(2 * FRAME_CLKS):
        await RisingEdge(dut.clk)
        assert int(dut.tx_oe.value) == 0
        assert int(dut.link_up.value) == 0
    await FallingEdge(dut.clk)
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    assert int(dut.tx_oe.value) == 1
    assert int(dut.proto_compat.value) == 1
    assert int(dut.crc_err_cnt.value) == 0
    assert int(dut.sync_loss_cnt.value) == 0


@cocotb.test()
async def test_loopback_superframes(dut):
    """Multi-superframe loopback: bit-exact audio, 2 kHz marker spacing,
    deterministic latency, zero CRC errors."""
    state, fe = await _setup(dut, seed=7)
    await FallingEdge(dut.clk)
    dut.rx_ready.value = 1
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    state["rx_log"].clear()
    state["sf_times"].clear()
    for _ in range(3 * FRAMES_PER_SF * FRAME_CLKS + 2 * FRAME_CLKS):
        await RisingEdge(dut.clk)
        assert int(dut.link_up.value) == 1, "link dropped in clean loopback"
    check_stage1(fe, state["tx_q"])
    assert check_stage2(state, fe, clean=True) == 0
    assert int(dut.crc_err_cnt.value) == 0
    sf = state["sf_times"]
    assert len(sf) >= 2, "superframe_sync markers missing"
    for a, b in zip(sf, sf[1:]):
        assert (b - a) == FRAMES_PER_SF * FRAME_CLKS * CLK_NS * 1000, \
            "superframe spacing %d ps != %d ps (sf=%r)" % (b - a, FRAMES_PER_SF * FRAME_CLKS * CLK_NS * 1000, sf)
    lat = [e["t_ps"] - fe.records[e["seq"]]["t_ps"]
           for e in state["rx_log"] if e["av"]]
    assert len(lat) >= FRAMES_PER_SF
    assert len(set(lat)) == 1, "non-deterministic round-trip latency: %r" % sorted(set(lat))


@cocotb.test()
async def test_crc_single_bit(dut):
    """Isolated single-bit payload errors: crc_err_cnt increments per hit,
    bad frames dropped, link stays up, all other audio bit-exact."""
    state, fe = await _setup(dut, seed=11)
    await FallingEdge(dut.clk)
    dut.rx_ready.value = 1
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    state["rx_log"].clear()
    # Wait 1 clean frame so rx_log has a baseline entry before the first drop
    for _ in range(FRAME_CLKS):
        await RisingEdge(dut.clk)
    n_inj = 5
    for _ in range(n_inj):
        await fe.wait_frame_start()
        fe.inject(0, IDX_CRC_FIRST - 3, 0x1)
        for _ in range((CRC_ERR_LIMIT + 2) * FRAME_CLKS):
            await RisingEdge(dut.clk)
            assert int(dut.link_up.value) == 1, "isolated CRC error dropped link"
    assert int(dut.crc_err_cnt.value) == n_inj
    assert int(dut.sync_loss_cnt.value) == 0
    check_stage1(fe, state["tx_q"])
    assert check_stage2(state, fe, clean=False) == n_inj


@cocotb.test()
async def test_crc_burst_lock_loss(dut):
    """CRC_ERR_LIMIT+1 consecutive corrupted frames -> clean lock loss,
    tx_oe deasserts, then re-lock on clean traffic."""
    state, fe = await _setup(dut, seed=13)
    await FallingEdge(dut.clk)
    dut.rx_ready.value = 1
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    loss_before = int(dut.sync_loss_cnt.value)
    await fe.wait_frame_start()
    for k in range(CRC_ERR_LIMIT + 1):
        fe.inject(k, IDX_CRC_FIRST + 1, 0xF)   # 4-bit burst in CRC field
    for _ in range((CRC_ERR_LIMIT + 1) * FRAME_CLKS):
        await RisingEdge(dut.clk)
    assert int(dut.link_up.value) == 0, "burst did not drop link"
    assert int(dut.tx_oe.value) == 0
    assert int(dut.sync_loss_cnt.value) == loss_before + 1
    assert int(dut.crc_err_cnt.value) == CRC_ERR_LIMIT + 1
    await wait_link(dut, True)
    assert int(dut.tx_oe.value) == 1
    state["rx_log"].clear()
    for _ in range(2 * FRAME_CLKS):
        await RisingEdge(dut.clk)
    check_stage2(state, fe, clean=True)


@cocotb.test()
async def test_hotplug(dut):
    """prsnt_n unplug mid-audio: immediate OE gate, counted lock loss,
    clean re-lock and bit-exact audio after replug."""
    state, fe = await _setup(dut, seed=17)
    await FallingEdge(dut.clk)
    dut.rx_ready.value = 1
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    for _ in range(FRAME_CLKS):
        await RisingEdge(dut.clk)
    loss_before = int(dut.sync_loss_cnt.value)
    await FallingEdge(dut.clk)
    dut.prsnt_n.value = 1
    fe.set_pause(True)
    await Timer(1, units="ns")
    assert int(dut.tx_oe.value) == 0, "tx_oe not immediately gated on unplug"
    await RisingEdge(dut.clk)
    await RisingEdge(dut.clk)
    assert int(dut.link_up.value) == 0
    assert int(dut.sync_loss_cnt.value) == loss_before + 1
    for _ in range(1000):
        await RisingEdge(dut.clk)
        assert int(dut.tx_oe.value) == 0
        assert int(dut.link_up.value) == 0
    await FallingEdge(dut.clk)
    state["tx_q"].clear()
    state["rx_log"].clear()
    dut.prsnt_n.value = 0
    fe.set_pause(False)
    await wait_link(dut, True)
    assert int(dut.tx_oe.value) == 1
    state["rx_log"].clear()
    for _ in range(2 * FRAME_CLKS):
        await RisingEdge(dut.clk)
    check_stage1(fe, state["tx_q"])
    check_stage2(state, fe, clean=True)


@cocotb.test()
async def test_version_mismatch(dut):
    """CRC-valid frames with wrong proto_major: never lock, never deliver,
    tx_oe stays 0, crc_err_cnt stays 0 (rejection is version-based)."""
    state, fe = await _setup(dut, seed=19)
    await FallingEdge(dut.clk)
    dut.rx_ready.value = 1
    fe.mode = "mismatch"
    dut.prsnt_n.value = 0
    for _ in range((LOCK_THRESH + 4) * FRAME_CLKS):
        await RisingEdge(dut.clk)
        assert int(dut.link_up.value) == 0, "locked onto incompatible version"
        assert int(dut.tx_oe.value) == 0
        assert int(dut.proto_compat.value) == 0
        assert int(dut.rx_valid.value) == 0, "version-mismatch frame delivered"
    assert int(dut.crc_err_cnt.value) == 0, "CRC-valid mismatch frames counted as CRC errors"
    fe.mode = "loop"
    await wait_link(dut, True)
    assert int(dut.tx_oe.value) == 1
    assert int(dut.proto_compat.value) == 1


@cocotb.test()
async def test_rx_timeout(dut):
    """RX symbol stream stops while prsnt_n stays 0 (RX_CLK stop):
    timeout drops lock, counts sync loss, re-locks on resume."""
    state, fe = await _setup(dut, seed=23)
    await FallingEdge(dut.clk)
    dut.rx_ready.value = 1
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    loss_before = int(dut.sync_loss_cnt.value)
    fe.set_pause(True)
    state["tx_q"].clear()
    state["rx_log"].clear()
    for _ in range(RX_TIMEOUT_CYC + 2 * SYM_DIV):
        await RisingEdge(dut.clk)
    assert int(dut.link_up.value) == 0, "RX timeout did not drop link"
    assert int(dut.sync_loss_cnt.value) == loss_before + 1
    assert int(dut.tx_oe.value) == 0
    fe.set_pause(False)
    await wait_link(dut, True)
    assert int(dut.tx_oe.value) == 1


@cocotb.test()
async def test_backpressure_overrun(dut):
    """rx_ready backpressure: held valid/data, bit-exact delivery, every
    seq gap accounted by rx_overrun_cnt (no CRC errors)."""
    state, fe = await _setup(dut, seed=29)
    await FallingEdge(dut.clk)
    dut.prsnt_n.value = 0
    await wait_link(dut, True)
    cocotb.start_soon(ready_toggle(dut))
    state["rx_log"].clear()
    for _ in range(12 * FRAME_CLKS):
        await RisingEdge(dut.clk)
        assert int(dut.link_up.value) == 1
    assert int(dut.crc_err_cnt.value) == 0
    check_stage1(fe, state["tx_q"])
    gaps = check_stage2(state, fe, clean=False, allow_overrun=True)
    assert gaps == int(dut.rx_overrun_cnt.value), \
        "seq gaps (%d) != rx_overrun_cnt (%d)" % (gaps, int(dut.rx_overrun_cnt.value))
