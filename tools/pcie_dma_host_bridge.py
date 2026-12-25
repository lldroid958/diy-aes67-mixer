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
PARAMS_PATH = REPO_ROOT / "params" / "fpga_and_latency.yaml"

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


def load_bar0_map(path: Path = PARAMS_PATH) -> dict[str, Any]:
    """Load frozen ECO-004 BAR0 MMIO v1.0 register map with zero silent fallbacks."""
    if not path.is_file():
        raise FileNotFoundError(f"FPGA params file not found: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("params YAML root must be a mapping")
    bar0 = data["fpga"]["pcie_gtp_stream"]["bar0_mmio"]
    if bar0["status"] != "LOCKED":
        raise ValueError(f"bar0_mmio status must be LOCKED, got {bar0['status']!r}")
    required = (
        "ctrl",
        "tx_ring_base_lo",
        "tx_ring_base_hi",
        "rx_ring_base_lo",
        "rx_ring_base_hi",
        "doorbell",
        "wd_status",
        "miss_cnt",
        "recov_cnt",
        "discard_cnt",
        "wd_fade_q",
        "tx_seq_last",
        "geometry",
        "abi_version",
        "shim_err_cnt",
    )
    offsets = {name: int(bar0["offsets"][name]) for name in required}
    return {
        "abi_version": int(str(bar0["abi_version"]), 0),
        "frame_magic": int(str(bar0["frame_magic"]), 0),
        "register_width_bits": int(bar0["register_width_bits"]),
        "bar0_size_bytes": int(bar0["bar0_size_bytes"]),
        "offsets": offsets,
        "resolved_by": str(bar0["resolved_by"]),
        "fallback_count": 0,
    }


_P = load_pcie_contract()
_BAR0 = load_bar0_map()
_OFF = _BAR0["offsets"]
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

# Frozen BAR0 MMIO v1.0 register offsets & constants (ECO-004, params/fpga_and_latency.yaml).
BAR0_CTRL: int = _OFF["ctrl"]
BAR0_TX_RING_BASE_LO: int = _OFF["tx_ring_base_lo"]
BAR0_TX_RING_BASE_HI: int = _OFF["tx_ring_base_hi"]
BAR0_RX_RING_BASE_LO: int = _OFF["rx_ring_base_lo"]
BAR0_RX_RING_BASE_HI: int = _OFF["rx_ring_base_hi"]
BAR0_DOORBELL: int = _OFF["doorbell"]
BAR0_WD_STATUS: int = _OFF["wd_status"]
BAR0_MISS_CNT: int = _OFF["miss_cnt"]
BAR0_RECOV_CNT: int = _OFF["recov_cnt"]
BAR0_DISCARD_CNT: int = _OFF["discard_cnt"]
BAR0_WD_FADE_Q: int = _OFF["wd_fade_q"]
BAR0_TX_SEQ_LAST: int = _OFF["tx_seq_last"]
BAR0_GEOMETRY: int = _OFF["geometry"]
BAR0_ABI_VERSION: int = _OFF["abi_version"]
BAR0_SHIM_ERR_CNT: int = _OFF["shim_err_cnt"]

BAR0_ABI_VERSION_VAL: int = _BAR0["abi_version"]
XDMA_FRAME_MAGIC: int = _BAR0["frame_magic"]
BAR0_CTRL_ENABLE: int = 0x1
BAR0_CTRL_CLR_COUNTERS: int = 0x2
BAR0_GEOMETRY_VAL: int = (L << 24) | (RING_SLOTS << 16) | (B << 8) | N_CH

_BAR0_RO_REGS = frozenset(
    {
        BAR0_WD_STATUS,
        BAR0_MISS_CNT,
        BAR0_RECOV_CNT,
        BAR0_DISCARD_CNT,
        BAR0_WD_FADE_Q,
        BAR0_TX_SEQ_LAST,
        BAR0_GEOMETRY,
        BAR0_ABI_VERSION,
        BAR0_SHIM_ERR_CNT,
    }
)
_BAR0_ALL_REGS = frozenset(_OFF.values())


class Bar0Regs:
    """32-bit BAR0 MMIO v1.0 register model matching ECO-004 / pcie_xdma_shim.sv."""

    def __init__(
        self,
        *,
        n_ch: int = N_CH,
        block_samples: int = B,
        latency_samples: int = L,
        ring_slots: int = RING_SLOTS,
    ) -> None:
        self._regs: dict[int, int] = {off: 0 for off in _BAR0_ALL_REGS}
        self._regs[BAR0_ABI_VERSION] = BAR0_ABI_VERSION_VAL
        self._regs[BAR0_GEOMETRY] = (
            ((int(latency_samples) & 0xFF) << 24)
            | ((int(ring_slots) & 0xFF) << 16)
            | ((int(block_samples) & 0xFF) << 8)
            | (int(n_ch) & 0xFF)
        )
        self.doorbell_pulses: int = 0
        self.clear_pulses: int = 0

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
        if offset == BAR0_CTRL:
            self._regs[BAR0_CTRL] = val32 & BAR0_CTRL_ENABLE
            if val32 & BAR0_CTRL_CLR_COUNTERS:
                self.clear_pulses += 1
                self._regs[BAR0_MISS_CNT] = 0
                self._regs[BAR0_RECOV_CNT] = 0
                self._regs[BAR0_DISCARD_CNT] = 0
                self._regs[BAR0_SHIM_ERR_CNT] = 0
                self._regs[BAR0_TX_SEQ_LAST] = 0
            return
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
        wd_fade_q: int = 0,
        tx_seq_last: int = 0,
        shim_err_cnt: int = 0,
    ) -> None:
        self._regs[BAR0_WD_STATUS] = int(wd_status) & 0x3
        self._regs[BAR0_MISS_CNT] = int(miss_cnt) & 0xFFFFFFFF
        self._regs[BAR0_RECOV_CNT] = int(recov_cnt) & 0xFFFFFFFF
        self._regs[BAR0_DISCARD_CNT] = int(discard_cnt) & 0xFFFFFFFF
        self._regs[BAR0_WD_FADE_Q] = int(wd_fade_q) & 0xFFFFFFFF
        self._regs[BAR0_TX_SEQ_LAST] = int(tx_seq_last) & 0xFFFFFFFF
        self._regs[BAR0_SHIM_ERR_CNT] = int(shim_err_cnt) & 0xFFFFFFFF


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


def pack_h2c_frame(rx_slot_samples_f32: np.ndarray, seq_id: int) -> list[int]:
    """Pack a host RX slot (n_ch, block_samples) into ECO-004 H2C 32-bit words.

    Word 0 is {XDMA_FRAME_MAGIC, seq_id[15:0]}; words 1..n_ch*block_samples are
    channel-major (ch * B + smp) with Q1.23 in [31:8], sat in [0], [7:1] == 0.
    """
    arr = np.asarray(rx_slot_samples_f32, dtype=np.float32)
    if arr.ndim != 2:
        raise ValueError("rx_slot_samples_f32 must be 2-D (n_ch, block_samples)")
    n_ch, block_samples = arr.shape
    words: list[int] = [((XDMA_FRAME_MAGIC & 0xFFFF) << 16) | (int(seq_id) & 0xFFFF)]
    for ch in range(n_ch):
        for smp in range(block_samples):
            w, sat = float32_to_dma_word(arr[ch, smp])
            words.append(w | (1 if sat else 0))
    return words


def unpack_c2h_frame(
    words: list[int],
    n_ch: int = N_CH,
    block_samples: int = B,
) -> tuple[int, np.ndarray]:
    """Unpack ECO-004 C2H 32-bit words into (seq_id, float32[n_ch, block_samples])."""
    expected_len = 1 + n_ch * block_samples
    if len(words) != expected_len:
        raise ValueError(f"C2H frame length {len(words)} != expected {expected_len}")
    hdr = int(words[0]) & 0xFFFFFFFF
    magic = (hdr >> 16) & 0xFFFF
    if magic != XDMA_FRAME_MAGIC:
        raise ValueError(f"bad C2H frame magic 0x{magic:04X} (expected 0x{XDMA_FRAME_MAGIC:04X})")
    seq_id = hdr & 0xFFFF
    samples = np.zeros((n_ch, block_samples), dtype=np.float32)
    idx = 1
    for ch in range(n_ch):
        for smp in range(block_samples):
            samples[ch, smp] = dma_word_to_float32(int(words[idx]) & 0xFFFFFFFF)
            idx += 1
    return seq_id, samples


def self_test() -> int:
    assert load_pcie_contract()["fallback_count"] == 0
    bar0_meta = load_bar0_map()
    assert bar0_meta["fallback_count"] == 0
    assert bar0_meta["abi_version"] == BAR0_ABI_VERSION_VAL
    # 1. BAR0 ABI v1.0 identity & CLR_COUNTERS semantics.
    regs = Bar0Regs()
    assert regs.read(BAR0_ABI_VERSION) == BAR0_ABI_VERSION_VAL
    assert regs.read(BAR0_GEOMETRY) == BAR0_GEOMETRY_VAL
    regs.set_telemetry(wd_status=2, miss_cnt=3, recov_cnt=1, discard_cnt=2, tx_seq_last=0x80000005, shim_err_cnt=0x00010002)
    regs.write(BAR0_CTRL, BAR0_CTRL_ENABLE | BAR0_CTRL_CLR_COUNTERS)
    assert regs.read(BAR0_CTRL) == BAR0_CTRL_ENABLE
    assert regs.read(BAR0_MISS_CNT) == 0
    assert regs.read(BAR0_RECOV_CNT) == 0
    assert regs.read(BAR0_DISCARD_CNT) == 0
    assert regs.read(BAR0_SHIM_ERR_CNT) == 0
    assert regs.read(BAR0_TX_SEQ_LAST) == 0
    # 2. Round-trip Q1.23 <-> DMA word <-> float32 exact for endpoints & zero.
    for q in (-DATA_MAX, -1, 0, 1, DATA_MAX):
        w = q123_to_dma_word(q)
        assert (w & 0xFF) == 0
        assert dma_word_to_q123(w) == q
        f = dma_word_to_float32(w)
        w2, sat = float32_to_dma_word(f)
        assert not sat and w2 == w
    # 3. C2H/H2C ECO-004 frame pack/unpack round-trip.
    slot_f32 = np.zeros((N_CH, B), dtype=np.float32)
    slot_f32[0, 0] = dma_word_to_float32(q123_to_dma_word(12345))
    slot_f32[N_CH - 1, B - 1] = dma_word_to_float32(q123_to_dma_word(-54321))
    frame = pack_h2c_frame(slot_f32, 0x1234)
    assert len(frame) == 1 + N_CH * B
    seq_out, unpacked = unpack_c2h_frame(frame)
    assert seq_out == 0x1234
    assert np.array_equal(unpacked, slot_f32)
    # 4. Non-finite clamp -> 0 with sat=True.
    for bad in (float("nan"), float("inf"), float("-inf")):
        w, sat = float32_to_dma_word(bad)
        assert w == 0 and sat
    # 5. Unity passthrough across 24 blocks (>16 ring wraparound), 0 LSB error.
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
