"""Cocotb/Verilator testbench for fpga/rtl/pcie_xdma_shim.sv (GAP-11 / ECO-004)."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools"))
import pcie_dma_host_bridge as pcie  # noqa: E402

N_CH = 4
B = 8
L = 20
RING_SLOTS = 16
NW = N_CH * B
MAGIC = pcie.XDMA_FRAME_MAGIC
ABI = pcie.BAR0_ABI_VERSION_VAL
GEOM = (L << 24) | (RING_SLOTS << 16) | (B << 8) | N_CH


def _clear_inputs(dut):
    dut.s_axil_awaddr.value = 0
    dut.s_axil_awvalid.value = 0
    dut.s_axil_wdata.value = 0
    dut.s_axil_wstrb.value = 0
    dut.s_axil_wvalid.value = 0
    dut.s_axil_bready.value = 0
    dut.s_axil_araddr.value = 0
    dut.s_axil_arvalid.value = 0
    dut.s_axil_rready.value = 0
    dut.m_axis_c2h_tready.value = 1
    dut.s_axis_h2c_tdata.value = 0
    dut.s_axis_h2c_tvalid.value = 0
    dut.s_axis_h2c_tlast.value = 0
    dut.dma_tx_data.value = 0
    dut.dma_tx_smp.value = 0
    dut.dma_tx_blk.value = 0
    dut.dma_tx_last.value = 0
    dut.dma_tx_valid.value = 0
    dut.dma_rx_ready.value = 1
    dut.wd_state.value = 0
    dut.wd_a_q.value = 0
    dut.miss_pulse.value = 0
    dut.recov_pulse.value = 0
    dut.dma_rx_discard.value = 0


async def _reset(dut):
    _clear_inputs(dut)
    dut.rst.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def _axil_write(dut, addr: int, data: int, wstrb: int = 0xF, order: str = "together") -> int:
    dut.s_axil_bready.value = 1
    if order == "together":
        dut.s_axil_awaddr.value = addr
        dut.s_axil_awvalid.value = 1
        dut.s_axil_wdata.value = data
        dut.s_axil_wstrb.value = wstrb
        dut.s_axil_wvalid.value = 1
        while True:
            await RisingEdge(dut.clk)
            if int(dut.s_axil_awready.value) and int(dut.s_axil_wready.value):
                break
        dut.s_axil_awvalid.value = 0
        dut.s_axil_wvalid.value = 0
    elif order == "aw_first":
        dut.s_axil_awaddr.value = addr
        dut.s_axil_awvalid.value = 1
        await RisingEdge(dut.clk)
        dut.s_axil_awvalid.value = 0
        dut.s_axil_wdata.value = data
        dut.s_axil_wstrb.value = wstrb
        dut.s_axil_wvalid.value = 1
        await RisingEdge(dut.clk)
        dut.s_axil_wvalid.value = 0
    else:
        dut.s_axil_wdata.value = data
        dut.s_axil_wstrb.value = wstrb
        dut.s_axil_wvalid.value = 1
        await RisingEdge(dut.clk)
        dut.s_axil_wvalid.value = 0
        dut.s_axil_awaddr.value = addr
        dut.s_axil_awvalid.value = 1
        await RisingEdge(dut.clk)
        dut.s_axil_awvalid.value = 0

    while not int(dut.s_axil_bvalid.value):
        await RisingEdge(dut.clk)
    bresp = int(dut.s_axil_bresp.value)
    await RisingEdge(dut.clk)
    dut.s_axil_bready.value = 0
    return bresp


async def _axil_read(dut, addr: int) -> tuple[int, int]:
    dut.s_axil_araddr.value = addr
    dut.s_axil_arvalid.value = 1
    dut.s_axil_rready.value = 1
    await RisingEdge(dut.clk)
    dut.s_axil_arvalid.value = 0
    while not int(dut.s_axil_rvalid.value):
        await RisingEdge(dut.clk)
    rdata = int(dut.s_axil_rdata.value)
    rresp = int(dut.s_axil_rresp.value)
    await RisingEdge(dut.clk)
    dut.s_axil_rready.value = 0
    return rdata, rresp


@cocotb.test()
async def test_bar0_abi_and_errors(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _reset(dut)

    assert int(dut.dma_tx_ready.value) == 1
    rdata, rresp = await _axil_read(dut, pcie.BAR0_ABI_VERSION)
    assert rresp == 0 and rdata == ABI
    rdata, rresp = await _axil_read(dut, pcie.BAR0_GEOMETRY)
    assert rresp == 0 and rdata == GEOM

    # RW across all three AW/W orderings and byte enables
    assert await _axil_write(dut, pcie.BAR0_TX_RING_BASE_LO, 0x11223344, 0xF, "together") == 0
    assert await _axil_write(dut, pcie.BAR0_TX_RING_BASE_HI, 0x55667788, 0xF, "aw_first") == 0
    assert await _axil_write(dut, pcie.BAR0_RX_RING_BASE_LO, 0xAABBCCDD, 0xF, "w_first") == 0
    assert await _axil_write(dut, pcie.BAR0_RX_RING_BASE_HI, 0x01020304, 0x3, "together") == 0
    assert int(dut.tx_ring_base.value) == 0x5566778811223344
    assert int(dut.rx_ring_base.value) == 0x00000304AABBCCDD

    # Doorbell write & readback
    assert await _axil_write(dut, pcie.BAR0_DOORBELL, 0x0000BEEF) == 0
    rdata, rresp = await _axil_read(dut, pcie.BAR0_DOORBELL)
    assert rresp == 0 and rdata == 0x0000BEEF

    # RO, unmapped, and misaligned writes -> SLVERR (2)
    for bad in (pcie.BAR0_ABI_VERSION, pcie.BAR0_GEOMETRY, pcie.BAR0_MISS_CNT, 0x3C, 0x02):
        assert await _axil_write(dut, bad, 0xDEADBEEF) == 2
    rdata, rresp = await _axil_read(dut, 0x40)
    assert rresp == 2 and rdata == 0
    rdata, rresp = await _axil_read(dut, 0x01)
    assert rresp == 2 and rdata == 0


@cocotb.test()
async def test_c2h_frame_transpose_and_host_unpack(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _reset(dut)

    # Disabled: dma_tx_ready remains 1, no C2H packet emitted
    dut.dma_tx_blk.value = 0x0010
    for smp in range(B):
        dut.dma_tx_valid.value = 1
        dut.dma_tx_smp.value = smp
        dut.dma_tx_last.value = int(smp == B - 1)
        dut.dma_tx_data.value = 0
        await RisingEdge(dut.clk)
        assert int(dut.dma_tx_ready.value) == 1
    dut.dma_tx_valid.value = 0
    for _ in range(5):
        await RisingEdge(dut.clk)
        assert int(dut.m_axis_c2h_tvalid.value) == 0

    # Enable streaming and send known Q1.23 pattern
    assert await _axil_write(dut, pcie.BAR0_CTRL, pcie.BAR0_CTRL_ENABLE) == 0
    rng = np.random.default_rng(7)
    slot_q = rng.integers(-pcie.DATA_MAX, pcie.DATA_MAX, size=(N_CH, B), endpoint=True)
    slot_f32 = np.zeros((N_CH, B), dtype=np.float32)
    for c in range(N_CH):
        for s in range(B):
            slot_f32[c, s] = pcie.dma_word_to_float32(pcie.q123_to_dma_word(int(slot_q[c, s])))

    blk_seq = 0x002A
    dut.dma_tx_blk.value = blk_seq
    for s in range(B):
        packed = 0
        for c in range(N_CH):
            packed |= pcie.q123_to_dma_word(int(slot_q[c, s])) << (32 * c)
        dut.dma_tx_data.value = packed
        dut.dma_tx_smp.value = s
        dut.dma_tx_last.value = int(s == B - 1)
        dut.dma_tx_valid.value = 1
        await RisingEdge(dut.clk)
    dut.dma_tx_valid.value = 0
    dut.dma_tx_last.value = 0

    # Capture with intermittent C2H backpressure
    words = []
    cyc = 0
    while len(words) <= NW:
        dut.m_axis_c2h_tready.value = 0 if (cyc % 3 == 1) else 1
        cyc += 1
        await RisingEdge(dut.clk)
        if int(dut.m_axis_c2h_tvalid.value) and int(dut.m_axis_c2h_tready.value):
            words.append(int(dut.m_axis_c2h_tdata.value))
            assert int(dut.m_axis_c2h_tlast.value) == (1 if len(words) == NW + 1 else 0)
    dut.m_axis_c2h_tready.value = 1

    seq_out, unpacked = pcie.unpack_c2h_frame(words, n_ch=N_CH, block_samples=B)
    assert seq_out == blk_seq
    assert np.array_equal(unpacked, slot_f32)

    await RisingEdge(dut.clk)
    tx_last, rresp = await _axil_read(dut, pcie.BAR0_TX_SEQ_LAST)
    assert rresp == 0 and tx_last == (0x80000000 | blk_seq)


@cocotb.test()
async def test_h2c_deframer_sat_and_errors(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await _reset(dut)
    assert await _axil_write(dut, pcie.BAR0_CTRL, pcie.BAR0_CTRL_ENABLE) == 0

    # 1. Valid H2C frame packed by Python host bridge with overdrive sat bit
    slot = np.zeros((N_CH, B), dtype=np.float32)
    slot[0, 0] = pcie.dma_word_to_float32(pcie.q123_to_dma_word(54321))
    slot[3, 7] = np.float32(1.5)  # sets sat bit [0]
    frame = pcie.pack_h2c_frame(slot, 0x0044)

    rx_seen = []
    dut.dma_rx_ready.value = 1
    for idx, w in enumerate(frame):
        dut.s_axis_h2c_tdata.value = w
        dut.s_axis_h2c_tvalid.value = 1
        dut.s_axis_h2c_tlast.value = int(idx == len(frame) - 1)
        await RisingEdge(dut.clk)
        if int(dut.dma_rx_valid.value):
            rx_seen.append((
                int(dut.dma_rx_data.value),
                int(dut.dma_rx_sat.value),
                int(dut.dma_rx_seq.value),
                int(dut.dma_rx_last.value),
            ))
    dut.s_axis_h2c_tvalid.value = 0
    dut.s_axis_h2c_tlast.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
        if int(dut.dma_rx_valid.value):
            rx_seen.append((
                int(dut.dma_rx_data.value),
                int(dut.dma_rx_sat.value),
                int(dut.dma_rx_seq.value),
                int(dut.dma_rx_last.value),
            ))

    assert len(rx_seen) == NW
    assert rx_seen[0] == (pcie.q123_to_dma_word(54321), 0, 0x0044, 0)
    assert rx_seen[-1] == (pcie.q123_to_dma_word(pcie.DATA_MAX), 1, 0x0044, 1)

    # 2. Bad-magic packet increments H2C error count
    for idx, (w, last) in enumerate([(0xBAD00001, 0), (0x12345600, 1)]):
        dut.s_axis_h2c_tdata.value = w
        dut.s_axis_h2c_tvalid.value = 1
        dut.s_axis_h2c_tlast.value = last
        await RisingEdge(dut.clk)
    dut.s_axis_h2c_tvalid.value = 0
    dut.s_axis_h2c_tlast.value = 0
    await RisingEdge(dut.clk)

    err, rresp = await _axil_read(dut, pcie.BAR0_SHIM_ERR_CNT)
    assert rresp == 0 and (err & 0xFFFF) == 1

    # 3. Telemetry pulse counting & CLR_COUNTERS
    dut.wd_state.value = 2
    dut.wd_a_q.value = 0x40000000
    dut.miss_pulse.value = 1
    dut.recov_pulse.value = 1
    dut.dma_rx_discard.value = 1
    await RisingEdge(dut.clk)
    dut.miss_pulse.value = 0
    dut.recov_pulse.value = 0
    dut.dma_rx_discard.value = 0
    await RisingEdge(dut.clk)

    assert (await _axil_read(dut, pcie.BAR0_WD_STATUS))[0] == 2
    assert (await _axil_read(dut, pcie.BAR0_WD_FADE_Q))[0] == 0x40000000
    assert (await _axil_read(dut, pcie.BAR0_MISS_CNT))[0] == 1
    assert (await _axil_read(dut, pcie.BAR0_RECOV_CNT))[0] == 1
    assert (await _axil_read(dut, pcie.BAR0_DISCARD_CNT))[0] == 1

    assert await _axil_write(dut, pcie.BAR0_CTRL, pcie.BAR0_CTRL_ENABLE | pcie.BAR0_CTRL_CLR_COUNTERS) == 0
    assert (await _axil_read(dut, pcie.BAR0_CTRL))[0] == pcie.BAR0_CTRL_ENABLE
    assert (await _axil_read(dut, pcie.BAR0_MISS_CNT))[0] == 0
    assert (await _axil_read(dut, pcie.BAR0_RECOV_CNT))[0] == 0
    assert (await _axil_read(dut, pcie.BAR0_DISCARD_CNT))[0] == 0
    assert (await _axil_read(dut, pcie.BAR0_SHIM_ERR_CNT))[0] == 0
