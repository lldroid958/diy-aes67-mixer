# ECO-004: Freeze PCIe BAR0 MMIO v1.0 Register Map & XDMA Framing

- **Status:** `ACCEPTED`
- **Date:** 2026-12-25
- **Related Gap:** `GAP-11`
- **Affected Files:** `params/fpga_and_latency.yaml`, `spec/sections/c-fpga-dsp-and-routing.md`, `docs/14-m4-mac-thunderbolt-pcie-vst3-host.md`, `eco/BACKLOG.md`, `tools/pcie_dma_host_bridge.py`, `tools/test_pcie_dma_host_bridge.py`, `fpga/rtl/pcie_xdma_shim.sv`

## 1. Context & Problem Statement
PR #90 added the host-side `SharedDmaRegion` ring model (`tools/pcie_dma_host_bridge.py`) with provisional BAR0 offsets (`0x00..0x24`, marked `# ASSUMPTION:`). Meanwhile, `fpga/rtl/pcie_insert_wrapper.sv` exposes a verified sample-indexed DMA block interface (`dma_tx_*`, `dma_rx_*`, watchdog telemetry), but no synthesizable shim bridged it to Xilinx XDMA (AXI4-Lite BAR0 + 32-bit AXI-Stream C2H/H2C) or froze the host-visible register ABI and packet framing.

Without a frozen BAR0 v1.0 ABI and packet framing contract, host driver work (`PCIDriverKit` `.dext` on macOS and Windows `COM-MTHC6` driver) and XDMA FPGA integration risk silent register/framing drift.

## 2. Decision / Change
Freeze the **BAR0 MMIO v1.0 register map** (32-bit little-endian, 4-byte aligned, 256-byte aperture `0x00..0xFF`) and **32-bit XDMA AXI-Stream block framing** (`FRAME_MAGIC = 0xA601`), preserving 100% backward compatibility with all existing offsets `0x00..0x24` in `tools/pcie_dma_host_bridge.py`.

*(Note: `ECO-003` is assigned to `GAP-19` LVDS-EXP v1.0 DNA EEPROM manifest in PR #93; this ECO uses `ECO-004`.)*

### 2.1 BAR0 MMIO v1.0 Register Map (`0x00..0x38`, 256-byte Aperture)

| Offset | Name | Access | Reset | Description |
|---|---|---|---|---|
| `0x00` | `BAR0_CTRL` | RW / W1P | `0x0000_0000` | `[0]` `ENABLE` (RW, enables C2H/H2C streaming; `0` = safe drain, never stalls `dma_tx_ready`); `[1]` `CLR_COUNTERS` (W1P self-clearing pulse, resets `MISS_CNT`, `RECOV_CNT`, `DISCARD_CNT`, `SHIM_ERR_CNT`, and `TX_SEQ_LAST.tx_seen`); `[31:2]` reserved (read `0`). |
| `0x04` | `BAR0_TX_RING_BASE_LO` | RW | `0x0000_0000` | Lower 32 bits of 64-bit physical PCIe bus address for `tx_ring`. |
| `0x08` | `BAR0_TX_RING_BASE_HI` | RW | `0x0000_0000` | Upper 32 bits of 64-bit physical PCIe bus address for `tx_ring`. |
| `0x0C` | `BAR0_RX_RING_BASE_LO` | RW | `0x0000_0000` | Lower 32 bits of 64-bit physical PCIe bus address for `rx_ring`. |
| `0x10` | `BAR0_RX_RING_BASE_HI` | RW | `0x0000_0000` | Upper 32 bits of 64-bit physical PCIe bus address for `rx_ring`. |
| `0x14` | `BAR0_DOORBELL` | RW (side-effect) | `0x0000_0000` | Host writes completed RX block sequence ID (`[15:0]` = `doorbell_seq`, full 32-bit stored for readback). Any valid write with `|wstrb` generates a 1-cycle `doorbell_pulse` output. |
| `0x18` | `BAR0_WD_STATUS` | RO | `0x0000_0000` | `[1:0]` live `wd_state` (`0=WET`, `1=TO_DRY`, `2=DRY`, `3=TO_WET`); `[31:2]` `0`. |
| `0x1C` | `BAR0_MISS_CNT` | RO | `0x0000_0000` | 32-bit saturating count of `miss_pulse` (clears on `rst` or `CTRL.CLR_COUNTERS`). |
| `0x20` | `BAR0_RECOV_CNT` | RO | `0x0000_0000` | 32-bit saturating count of `recov_pulse`. |
| `0x24` | `BAR0_DISCARD_CNT` | RO | `0x0000_0000` | 32-bit saturating count of `dma_rx_discard`. |
| `0x28` | `BAR0_WD_FADE_Q` | RO | `0x0000_0000` | Live 32-bit Q2.30 watchdog fade word `wd_a_q` (`0..2^30`). |
| `0x2C` | `BAR0_TX_SEQ_LAST` | RO | `0x0000_0000` | `[31]` `tx_seen` (`1` after first completed TX block since `rst`/`CLR_COUNTERS`); `[30:16]` `0`; `[15:0]` last completed `dma_tx_blk`. |
| `0x30` | `BAR0_GEOMETRY` | RO | `{8'(L), 8'(RING_SLOTS), 8'(B), 8'(N_CH)}` | Frozen hardware geometry word (`0x1410_0820` at defaults `L=20`, `RING_SLOTS=16`, `B=8`, `N_CH=32`). |
| `0x34` | `BAR0_ABI_VERSION` | RO | `0x4136_0100` | ABI magic `"A6"` (`0x4136`) + v1.0 (`0x0100`). |
| `0x38` | `BAR0_SHIM_ERR_CNT` | RO | `0x0000_0000` | `[31:16]` saturating 16-bit C2H TX drop count (C2H busy when new block completes); `[15:0]` saturating 16-bit H2C framing error count (bad magic, short packet, or oversized packet). |

**AXI4-Lite Error Semantics:**
- Writes to RO registers (`0x18..0x38`) or unmapped offsets (`> 0x38` or misaligned `[1:0] != 2'b00`) return `SLVERR` (`2'b10`) and do NOT modify any register.
- Reads from unmapped offsets return `SLVERR` (`2'b10`) and `rdata = 32'd0`.
- Valid RW writes and valid reads return `OKAY` (`2'b00`).
- If a telemetry pulse (`miss_pulse`, `recov_pulse`, `dma_rx_discard`) or TX completion occurs on the same clock cycle as `CTRL.CLR_COUNTERS`, clear takes priority.

### 2.2 32-bit XDMA AXI-Stream Block Framing (`FRAME_MAGIC = 16'hA601`)
- **C2H (FPGA -> Host, `m_axis_c2h_*`):**
  - Word `0` (Header): `{16'hA601, blk_seq[15:0]}`, `tlast = 0`.
  - Words `1..N_CH*B` (Payload): channel-major `ch * B + smp` (`ch = 0..N_CH-1`, `smp = 0..B-1`) 24-in-32 audio words (left-justified Q1.23 in `[31:8]`, `[7:0] = 0`).
  - `tlast = 1` strictly on word `N_CH*B`.
- **H2C (Host -> FPGA, `s_axis_h2c_*`):**
  - Word `0` (Header): `{16'hA601, rx_seq[15:0]}`, `tlast = 0`.
  - Words `1..N_CH*B` (Payload): channel-major `ch * B + smp`, `[31:8]` = Q1.23 sample, `[0]` = host saturation flag (`dma_rx_sat`), `[7:1]` = `0`.
  - `tlast = 1` expected on word `N_CH*B`.

### 2.3 Audio-Domain Safety Rule
- `pcie_xdma_shim` holds `dma_tx_ready = ~rst` unconditionally. Neither `CTRL.ENABLE = 0` nor C2H backpressure (`m_axis_c2h_tready = 0`) can stall `pcie_insert_wrapper.sv`.

### 2.4 Alternatives Rejected
- **Direct raw AXI-Stream without header magic:** Rejected because short/oversized/misaligned host DMA packets could silently shift channel boundaries without detection or recovery.
- **Backpressuring `dma_tx_ready` on C2H stall:** Rejected because stalling `pcie_insert_wrapper` would halt the entire real-time audio pipeline instead of failing over cleanly via the `4`-sample hardware watchdog.
- **Moving existing `0x00..0x24` offsets:** Rejected to preserve compatibility with `tools/pcie_dma_host_bridge.py` and existing host tests.

### 2.5 Remaining Open Scope (`GAP-11`)
- Vivado `PCIE_2_1` / XDMA IP instantiation, `Bank 216` XDC pin constraints, and hardware validation on Mac TB4 / Windows `COM-MTHC6` remain `OPEN` under `GAP-11`. `fpga/rtl/pcie_insert_wrapper.sv` and `fpga/golden/` are untouched.

## 3. Verification & Parameter Impact
- [x] `params/fpga_and_latency.yaml` updated (`fpga.pcie_gtp_stream.bar0_mmio`, `status: LOCKED`, `resolved_by: ECO-004`) and `python tools/check_params.py` passes
- [x] `spec/sections/c-fpga-dsp-and-routing.md`, `docs/14-m4-mac-thunderbolt-pcie-vst3-host.md`, and `eco/BACKLOG.md` updated
- [x] `tools/pcie_dma_host_bridge.py` loads frozen BAR0 map with zero fallbacks and implements C2H/H2C framing helpers
- [x] `fpga/rtl/pcie_xdma_shim.sv` verified by Icarus 4-state reset + closed-loop integration TB, SymbiYosys formal (`bmc` + `cover`), Verilator lint, and cocotb/Verilator CI target (`rtl:pcie_xdma_shim`, `formal:pcie_xdma_shim`)
