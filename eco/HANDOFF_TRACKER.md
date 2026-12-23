# External Agent Handoff Tracker (`diy-aes67-mixer`)

Canonical tracker for external-agent (e.g., Qwen) handoffs. Per [AGENTS.md](../AGENTS.md) Section 4, **every agent must check both `gh pr list --state open` (live source of truth for open work) and this file before issuing or checking in a handoff, and update this file only in dedicated tracker-sync PRs (or post-merge)**.

**Public Repository:** `https://github.com/lldroid958/diy-aes67-mixer`  
**Current `main` Base:** `df9d5fa` (PRs `#1`–`#52`, `#56` merged)

---

## Active Handoffs (Batch 3 — `2026-12-23`)

| ID | Task | Target Files | Status | Verification | PR |
|---|---|---|---|---|---|
| **B3-T1** | Full CI Integration (`PRs #41–#52`) & `tdm8_i2s_framer` Formal/TX Fix | `.github/workflows/ci.yml`, `fpga/rtl/tdm8_i2s_framer.sv`, `fpga/sim/tdm8_i2s_framer_formal.sv`, `fpga/sim/tdm8_i2s_framer.sby` | `PR_OPEN` | CI running (`spec-and-bench-ci`) | `#53` (and `#55`) |
| **B3-T2** | `GAP-13` Control Surface Metadata Schema (`ECO-002`) | `params/control_metadata.yaml`, `tools/check_control_metadata.py`, `spec/sections/d-network-control-and-stacking.md`, `eco/ECO-002-control-surface-metadata.md` | `PR_OPEN` | CI queued | `#54` |
| **B3-T3** | `CH32H417` ↔ FPGA `SPI2` Control Bridge & `atomic_ctrl_regbank` Client | `fpga/rtl/spi_ctrl_bridge.sv`, `fpga/sim/tb_spi_ctrl_bridge.sv`, `fpga/sim/spi_ctrl_bridge.{sby,_formal.sv}`, `firmware/ch32h417/fpga_ctrl_spi.{h,c}`, `firmware/ch32h417/test_fpga_ctrl_spi.c` | `PR_OPEN` | CI queued | `#57` |

---

## Active Handoffs (Batch 4 — `2026-12-23`)

| ID | Task | Target Files | Status | Verification | PR |
|---|---|---|---|---|---|
| **B4-T1** | `M3A` Full-Chain System Integration (`tdm8_i2s_framer` ↔ `m3a_pilot_top` ↔ `atomic_ctrl_regbank` ↔ `unit_failover_crossfader`) | `fpga/rtl/m3a_system_top.sv`, `fpga/sim/tb_m3a_system_reset.sv`, `fpga/sim/test_m3a_system_top.py` | `PR_OPEN` | CI queued | `#58` |
| **B4-T2** | `GAP-19` Open LVDS Expansion Link RTL & Compliance Testbench | `fpga/rtl/lvds_expansion_link.sv`, `fpga/sim/tb_lvds_expansion_reset.sv`, `fpga/sim/test_lvds_expansion_link.py`, `fpga/sim/lvds_expansion_link.{sby,_formal.sv}` | `PR_OPEN` | Local check_params + py_compile + CRC/wire-order check PASS; EDA/formal PENDING CI | `#59` |
| **B4-T3** | `M1`/`M2` `CH32H417` C99 `AES67` `RTP L24` Codec & Jitter-Buffer Tests | `firmware/ch32h417/aes67_rtp_l24.{h,c}`, `firmware/ch32h417/test_aes67_rtp_l24.c`, `tools/test_aes67_rtp_c_interop.py` | `PR_OPEN` | `gcc -Wall -Wextra -Werror` + Python interop PASS; `PARAMS OK` | `#60` |

---

## Completed Handoffs

### Batch 2
| ID | Task | Status | PR |
|---|---|---|---|
| **B2-T1** | CI Integration & `tdm8_i2s_framer` Formal + `GAP-13` Audit | `MERGED` (partial) / rolled into **B3-T1** | `#40` |
| **B2-T2** | `M1` AES67 `SAP/SDP` C99 Core & `RTP/L24/PTPv2` Codec | `MERGED` | `#52` |
| **B2-T3** | `GAP-06` / `M3B` AFE Noise Budget & Bench Plan | `MERGED` | `#50` |
| **B2-T4** | `GAP-17` Atomic Shadow-Register Control Bank | `MERGED` | `#48` |
| **B2-T5** | `GAP-18` `spec.lock` Tool & `GAP-14/15/16` Latency Ledger | `MERGED` | `#51` |
| **B2-T6** | `GAP-12` Failover Crossfader & `GAP-15` Drum Hit Detector | `MERGED` | `#49` |

### Batch 1
| ID | Task | Status | PR |
|---|---|---|---|
| **B1-T1** | `GAP-11` `pcie_insert_wrapper` Phase 1 RTL | `MERGED` | `#41` |
| **B1-T2** | Nexys Video Gate B1 Pattern-RAM Wrapper | `MERGED` | `#42` |
| **B1-T3** | `m3a_pilot_top` SymbiYosys Formal Harness | `MERGED` | `#43` |
| **B1-T4** | `GAP-05` `UDP 0xDFAC` Protocol Core & Codec | `MERGED` | `#44` |
| **B1-T5** | `M2` PTPv2 VCXO 16-bit DAC PI Servo | `MERGED` | `#45` |
| **B1-T6** | `TDM8/I2S` Serial Audio Framer RTL | `MERGED` | `#46` |
