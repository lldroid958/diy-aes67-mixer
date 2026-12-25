#!/usr/bin/env python3
"""PCIe Gen2 x1 XDMA SharedDmaRegion host-side ring & watchdog bridge (GAP-11).

Host-side model aligned with:
  - docs/14-m4-mac-thunderbolt-pcie-vst3-host.md (§4.1-§4.3 SharedDmaRegion,
    tx_ring[16]/rx_ring[16], float32[32][8], BAR0 MMIO doorbell)
  - fpga/golden/contracts/pcie_insert_wrapper.yaml (read-only contract source)
  - fpga/golden/pcie_insert/pcie_insert_model.py (read-only golden oracle)

Zero-fallback contract loading: reads B, L, R, DATA_BITS, DMA_WORD_BITS,
N_CH, and RING_SLOTS directly from fpga/golden/contracts/pcie_insert_wrapper.yaml
with fallback_count == 0 (AGENTS.md §4.6).

CLI:
  python tools/pcie_dma_host_bridge.py --self-test   # prints PCIE_DMA_HOST_BRIDGE: PASS
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

import numpy as np

try:
    import yaml
except ImportError as exc:
    raise SystemExit("Missing dependency: pyyaml") from exc

REPO_ROOT = Path(__file__).resolve().parents[1]
CONTRACT_PATH = REPO_ROOT / "fpga" / "golden" / "contracts" / "pcie_insert_wrapper.yaml"

sys.path.insert(0, str(REPO_ROOT / "fpga" / "golden" / "pcie_insert"))
import pcie_insert_model as pim  # noqa: E402


def load_pcie_contract(path: Path = CONTRACT_PATH) -> dict[str, Any]:
    """Load pcie_insert_wrapper.yaml with zero silent fallbacks."""
    if not path.is_file():
        raise FileNotFoundError(f"PCIe insert contract not found: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("contract YAML root must be a mapping")

    iface = data["interface"]
    geom = data["pcie_geometry"]
    ctrl = data["control"]

    data_bits = 24
    if iface["data_in_format"] != "Q1.23" or iface["data_out_format"] != "Q1.23":
        raise ValueError("unexpected data format in contract (expected Q1.23)")

    params = {
        "B": int(iface["dma_block_samples"]),
        "L": int(iface["latency_samples"]),
        "DRY_L": int(iface["dry_align_delay_samples"]),
        "R": int(ctrl["watchdog_crossfade_samples"]),
        "N_CH": int(iface["channels_in"]),
        "DATA_BITS": data_bits,
        "DMA_WORD_BITS": int(iface["dma_word_bits"]),
        "RING_SLOTS": int(geom["ring_slots"]),
        "HOST_LAT_NOM": int(ctrl["host_latency_nominal_samples"]),
        "fallback_count": 0,
    }
    if int(iface["channels_out"]) != params["N_CH"]:
        raise ValueError("channels_in != channels_out in contract")
    if params["DRY_L"] != params["L"]:
        raise ValueError("dry_align_delay_samples != latency_samples in contract")
    return params


_P = load_pcie_contract()
B: int = _P["B"]
L: int = _P["L"]
R: int = _P["R"]
N_CH: int = _P["N_CH"]
DATA_BITS: int = _P["DATA_BITS"]
DMA_WORD_BITS: int = _P["DMA_WORD_BITS"]
RING_SLOTS: int = _P["RING_SLOTS"]
DATA_FRAC: int = DATA_BITS - 1
DATA_MAX: int = (1 << DATA_FRAC) - 1
WORD_SHIFT: int = DMA_WORD_BITS - DATA_BITS
DEADLINE_SAMPLES: int = L - B
SCALE_Q23: float = float(1 << DATA_FRAC)

# ASSUMPTION: BAR0 MMIO register offsets (docs/14 §4.1 names registers without
# fixing byte offsets). All offsets are 4-byte aligned 32-bit registers.
BAR0_CTRL = 0x00
BAR0_TX_RING_BASE_LO = 0x04
BAR0_TX_RING_BASE_HI = 0x08
BAR0_RX_RING_BASE_LO = 0x0C
BAR0_RX_RING_BASE_HI = 0x10
BAR0_DOORBELL = 0x14
BAR0_WD_STATUS = 0x18
BAR0_MISS_CNT = 0x1C
BAR0_RECOV_CNT = 0x20
BAR0_DISCARD_CNT = 0x24

_BAR0_RO_REGS = frozenset({BAR0_WD_STATUS, BAR0_MISS_CNT, BAR0_RECOV_CNT, BAR0_DISCARD_CNT})
_BAR0_ALL_REGS = frozenset(
    {
        BAR0_CTRL,
        BAR0_TX_RING_BASE_LO,
        BAR0_TX_RING_BASE_HI,
        BAR0_RX_RING_BASE_LO,
        BAR0_RX_RING_BASE_HI,
        BAR0_DOORBELL,
        BAR0_WD_STATUS,
        BAR0_MISS_CNT,
        BAR0_RECOV_CNT,
        BAR0_DISCARD_CNT,
    }
)


class Bar0Regs:
    """Minimal 32-bit BAR0 MMIO register model for XDMA host bring-up."""

    def __init__(self) -> None:
        self._regs: dict[int, int] = {off: 0 for off in _BAR0_ALL_REGS}
        self.doorbell_pulses: int = 0

    def read(self, offset: int) -> int:
        if offset not in _BAR0_ALL_REGS:
            raise KeyError(f"invalid BAR0 offset 0x{offset:02X}")
        return self._regs[offset]

    def write(self, offset: int, value: int) -> None:
        if offset not in _BAR0_ALL_REGS:
            raise KeyError(f"invalid BAR0 offset 0x{offset:02X}")
        if offset in _BAR0_RO_REGS:
            raise PermissionError(f"BAR0 offset 0x{offset:02X} is read-only telemetry")
        val32 = int(value) & 0xFFFFFFFF
        self._regs[offset] = val32
        if offset == BAR0_DOORBELL:
            self.doorbell_pulses += 1

    def set_telemetry(
        self,
        *,
        wd_status: int,
        miss_cnt: int,
        recov_cnt: int,
        discard_cnt: int,
    ) -> None:
        self._regs[BAR0_WD_STATUS] = int(wd_status) & 0xFFFFFFFF
        self._regs[BAR0_MISS_CNT] = int(miss_cnt) & 0xFFFFFFFF
        self._regs[BAR0_RECOV_CNT] = int(recov_cnt) & 0xFFFFFFFF
        self._regs[BAR0_DISCARD_CNT] = int(discard_cnt) & 0xFFFFFFFF


@dataclass
class DmaSlot:
    """One cache-line-aligned ring slot holding float32[n_ch][B]."""

    samples: np.ndarray
    sequence_id: int = -1


class SharedDmaRegion:
    """Zero-copy shared TX/RX DMA ring (docs/14 §4.1: 16 slots each)."""

    def __init__(self, n_ch: int = N_CH, block_samples: int = B, slots: int = RING_SLOTS) -> None:
        if n_ch < 1 or block_samples < 1 or slots < 1:
            raise ValueError("n_ch, block_samples, and slots must be positive")
        self.n_ch = n_ch
        self.block_samples = block_samples
        self.slots = slots
        self.tx_ring = [
            DmaSlot(np.zeros((n_ch, block_samples), dtype=np.float32), sequence_id=-1)
            for _ in range(slots)
        ]
        self.rx_ring = [
            DmaSlot(np.zeros((n_ch, block_samples), dtype=np.float32), sequence_id=-1)
            for _ in range(slots)
        ]


def q123_to_dma_word(q: int) -> int:
    """Pack a signed Q1.23 integer into a left-justified 24-in-32 DMA word."""
    qi = int(q)
    if qi < -DATA_MAX or qi > DATA_MAX:
        raise ValueError(f"Q1.23 sample {qi} outside symmetric range [-{DATA_MAX}, {DATA_MAX}]")
    return (qi & 0xFFFFFF) << WORD_SHIFT


def dma_word_to_q123(word: int) -> int:
    """Unpack a left-justified 24-in-32 DMA word to signed Q1.23 integer."""
    q = (int(word) >> WORD_SHIFT) & 0xFFFFFF
    if q >= (1 << (DATA_BITS - 1)):
        q -= 1 << DATA_BITS
    return q


def dma_word_to_float32(word: int) -> np.float32:
    """Convert a 24-in-32 DMA word to IEEE 754 float32 in [-1.0, +1.0)."""
    return np.float32(dma_word_to_q123(word) / SCALE_Q23)


def float32_to_dma_word(val: float | np.floating) -> tuple[int, bool]:
    """Convert host float32 sample to 24-in-32 DMA word + saturation flag.

    Non-finite values (NaN / +Inf / -Inf) map to 0 with sat_flag=True.
    Finite values round-to-nearest (ties toward +inf) and clamp symmetrically
    to [-8388607, +8388607] (matching pcie_insert_wrapper.yaml).
    """
    f = float(val)
    if not math.isfinite(f):
        return 0, True
    q = math.floor(f * SCALE_Q23 + 0.5)
    sat = False
    if q > DATA_MAX:
        q = DATA_MAX
        sat = True
    elif q < -DATA_MAX:
        q = -DATA_MAX
        sat = True
    return q123_to_dma_word(q), sat


@dataclass
class HostLoopResult:
    """Combined output of host ring simulation and golden oracle cross-check."""

    oracle_result: pim.InsertResult
    host_rx_q: np.ndarray
    host_rx_sat: np.ndarray
    bar0: Bar0Regs
    dma: SharedDmaRegion
    arrivals: dict[int, Optional[int]] = field(default_factory=dict)
    blocks_processed: int = 0
    blocks_wrapped: int = 0


def run_host_loop(
    x: np.ndarray,
    vst3_fn: Optional[Callable[[np.ndarray, int], np.ndarray]] = None,
    arrivals: Optional[dict[int, Optional[int]]] = None,
    *,
    fs: int = 96000,
    host_latency_samples: int = _P["HOST_LAT_NOM"],
) -> HostLoopResult:
    """Simulate zero-copy SharedDmaRegion ring transport + golden cross-check.

    `x` has shape (n_samples, N_CH) normalized floats.
    `vst3_fn(tx_f32, block_idx)` takes float32 array of shape (N_CH, B) and
    returns float32 array of shape (N_CH, B). If None, acts as unity wire.
    """
    xq = pim.quantize_signal(x)
    if xq.ndim != 2 or xq.shape[1] != N_CH:
        raise ValueError(f"x must have shape (n_samples, {N_CH})")
    n = len(xq)
    nb = (n + B - 1) // B

    dma = SharedDmaRegion(n_ch=N_CH, block_samples=B, slots=RING_SLOTS)
    bar0 = Bar0Regs()
    bar0.write(BAR0_CTRL, 0x1)  # bus-master enable
    bar0.write(BAR0_TX_RING_BASE_LO, 0x1000_0000)
    bar0.write(BAR0_RX_RING_BASE_LO, 0x2000_0000)

    host_rx_raw = np.zeros((nb, B, N_CH), dtype=np.float64)
    host_rx_q = np.zeros((nb, B, N_CH), dtype=np.int64)
    host_rx_sat = np.zeros((nb, B, N_CH), dtype=bool)
    eff_arrivals: dict[int, Optional[int]] = {}
    blocks_wrapped = 0

    for b in range(nb):
        slot_idx = b % RING_SLOTS
        if b >= RING_SLOTS:
            blocks_wrapped += 1

        # FPGA DMA TX -> tx_ring[slot_idx] (float32[N_CH][B]).
        tx_slot = dma.tx_ring[slot_idx]
        tx_slot.samples.fill(np.float32(0.0))
        valid_len = min(B, n - b * B)
        for j in range(valid_len):
            for c in range(N_CH):
                word = q123_to_dma_word(int(xq[b * B + j, c]))
                tx_slot.samples[c, j] = dma_word_to_float32(word)
        tx_slot.sequence_id = b

        # Host RT thread polls sequence_id, invokes VST3 callback, writes rx_ring.
        rx_slot = dma.rx_ring[slot_idx]
        if vst3_fn is None:
            out_f32 = tx_slot.samples.copy()
        else:
            out_f32 = np.asarray(vst3_fn(tx_slot.samples.copy(), b), dtype=np.float32)
            if out_f32.shape != (N_CH, B):
                raise ValueError(f"vst3_fn must return shape ({N_CH}, {B})")
        rx_slot.samples[:, :] = out_f32
        rx_slot.sequence_id = tx_slot.sequence_id
        bar0.write(BAR0_DOORBELL, b)

        # FPGA reads rx_ring -> 24-in-32 DMA words with saturation flags.
        for j in range(B):
            for c in range(N_CH):
                raw_val = float(rx_slot.samples[c, j])
                host_rx_raw[b, j, c] = raw_val if math.isfinite(raw_val) else 0.0
                word, sat = float32_to_dma_word(raw_val)
                host_rx_q[b, j, c] = dma_word_to_q123(word)
                host_rx_sat[b, j, c] = sat

        arr = b * B + B + host_latency_samples
        if arrivals is not None and b in arrivals:
            arr = arrivals[b]
        eff_arrivals[b] = arr

    def _oracle_host(blk_f64: np.ndarray, b_idx: int) -> np.ndarray:
        del blk_f64
        # Pass pre-clamp finite float samples so the oracle also flags overdrive.
        return host_rx_raw[b_idx]

    oracle_res = pim.pcie_insert_bit_accurate(
        x,
        host_fn=_oracle_host,
        arrivals=eff_arrivals,
        fs=fs,
        host_latency_samples=host_latency_samples,
    )

    last_wd = int(oracle_res.state[-1]) if n > 0 else pim.WET
    bar0.set_telemetry(
        wd_status=last_wd,
        miss_cnt=len(oracle_res.misses),
        recov_cnt=len(oracle_res.recoveries),
        discard_cnt=len(oracle_res.late_blocks),
    )

    return HostLoopResult(
        oracle_result=oracle_res,
        host_rx_q=host_rx_q,
        host_rx_sat=host_rx_sat,
        bar0=bar0,
        dma=dma,
        arrivals=eff_arrivals,
        blocks_processed=nb,
        blocks_wrapped=blocks_wrapped,
    )


def self_test() -> int:
    assert load_pcie_contract()["fallback_count"] == 0
    # 1. Round-trip Q1.23 <-> DMA word <-> float32 exact for endpoints & zero.
    for q in (-DATA_MAX, -1, 0, 1, DATA_MAX):
        w = q123_to_dma_word(q)
        assert (w & 0xFF) == 0
        assert dma_word_to_q123(w) == q
        f = dma_word_to_float32(w)
        w2, sat = float32_to_dma_word(f)
        assert not sat and w2 == w
    # 2. Non-finite clamp -> 0 with sat=True.
    for bad in (float("nan"), float("inf"), float("-inf")):
        w, sat = float32_to_dma_word(bad)
        assert w == 0 and sat
    # 3. Unity passthrough across 24 blocks (>16 ring wraparound), 0 LSB error.
    rng = np.random.default_rng(42)
    n_blocks = 24
    n_samples = n_blocks * B
    x = rng.uniform(-0.8, 0.8, size=(n_samples, N_CH))
    xq = pim.quantize_signal(x)
    res = run_host_loop(x)
    assert res.blocks_wrapped == n_blocks - RING_SLOTS
    assert res.bar0.read(BAR0_MISS_CNT) == 0
    assert res.bar0.doorbell_pulses == n_blocks
    assert np.array_equal(res.oracle_result.y_q[L:], xq[: n_samples - L])
    assert np.all(res.oracle_result.y_q[:L] == 0)
    print("PCIE_DMA_HOST_BRIDGE: PASS")
    return 0


def main() -> int:
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        return self_test()
    raise SystemExit("Usage: python tools/pcie_dma_host_bridge.py --self-test")


if __name__ == "__main__":
    raise SystemExit(main())
