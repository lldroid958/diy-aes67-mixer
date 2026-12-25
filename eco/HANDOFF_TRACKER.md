# External Agent Handoff Tracker (`diy-aes67-mixer`)

Canonical tracker for external-agent (e.g., Qwen) handoffs. Per [AGENTS.md](../AGENTS.md) Section 4, **every agent must check both `gh pr list --state open` (live source of truth for open work) and this file before issuing or checking in a handoff, and update this file only in dedicated tracker-sync PRs (or post-merge)**.

**Lifecycle Statuses:** `DRAFTED` → `HANDED_OFF` → `IN_REVIEW` → `PR_OPEN` → `MERGED` (or `CLOSED` / `BLOCKED`)

**Public Repository:** `https://github.com/lldroid958/diy-aes67-mixer`  
**Current `main` Base:** `d53928c` (PRs `#1`–`#52`, `#54`–`#80` merged; `#53` closed)

---

## Active Handoffs (Batch 5 — `2026-12-25`, base `4a20920`)

| ID | Task | Target Files | Status | Verification | PR |
|---|---|---|---|---|---|
| **B5-T1** | `GAP-05` `UDP 0xDFAC` C99 ↔ Python Interop Cross-Check | `firmware/ch32h417/test_stack_dfac.c`, `tools/test_stack_dfac_c_interop.py` | `HANDED_OFF` | Running in detached Qwen worktree (`gcc` + `python`) | Pending |
| **B5-T2** | `M1` `AES67` `SAP/SDP` C99 ↔ Python Interop Cross-Check | `firmware/ch32h417/test_aes67_sdp_sap.c`, `tools/test_aes67_sdp_sap_c_interop.py` | `HANDED_OFF` | Running in detached Qwen worktree (`gcc` + `python`) | Pending |
| **B5-T3** | `GAP-17` `SPI2` C99 Driver ↔ `spi_ctrl_bridge.sv` Icarus Interop | `fpga/sim/tb_spi_ctrl_bridge_c_interop.sv`, `tools/test_spi_ctrl_bridge_interop.py` | `HANDED_OFF` | Running in detached Qwen worktree (`gcc` + `python` + `iverilog`/`vvp`) | Pending |
| **B5-T4** | `Gate B1` `gate_b1_uart_trx.sv` Icarus TB & `gate_b1_capture.py` Unit Tests | `fpga/sim/tb_gate_b1_uart_trx.sv`, `tools/test_gate_b1_capture.py` | `HANDED_OFF` | Running in detached Qwen worktree (`python` + `iverilog`/`vvp`) | Pending |

Local briefs (untracked in main worktree): `handoff/qwen-task-1-dfac-c-interop.md`, `handoff/qwen-task-2-sdp-sap-c-interop.md`, `handoff/qwen-task-3-spi-ctrl-bridge-interop.md`, `handoff/qwen-task-4-gate-b1-uart-and-capture-tests.md`.

---

## Completed Handoffs

### Post-Batch 4 Merges (`#64`–`#80`)
| PR | Title | Status |
|---|---|---|
| `#80` | `chore(hooks,agents)`: resolve main `build/` in linked worktrees and clarify tracker lifecycle | `MERGED` |
| `#79` | `docs(reports)`: add `m3a_system_top` CI bring-up audit (PR `#70`) | `MERGED` |
| `#78` | `chore(handoff)`: adopt native Windows worktree Qwen workflow | `MERGED` |
| `#77` | Resolve RTL width warnings and enforce `-Wall` without line-number waivers | `MERGED` |
| `#76` | Enforce exact elaborated property counts for every formal task | `MERGED` |
| `#75` | Integrate FPGA verification gates, targeted formal fixes and full PR matrices | `MERGED` |
| `#74` | `chore(ci,agents)`: shard crossbar targets, 6-day sweep, and runtime estimation rule | `MERGED` |
| `#73` | `feat(firmware)`: add `GAP-13`/`ECO-002` control-surface metadata map and sync tests | `MERGED` |
| `#72` | `feat(fpga)`: add `channel_meter_and_hit_det` RTL, Tier-1/reset TBs, and formal harness | `MERGED` |
| `#71` | `formal(pcie_insert)`: add SymbiYosys formal harness for `pcie_insert_wrapper` | `MERGED` |
| `#70` | `ci(sim,formal)`: add `m3a_system_top` targets and fix cocotb wait timeout | `MERGED` |
| `#69` | `fix(dfac)`: enter `ERROR_SAFE` on `SCENE_RELAY` TX exhaustion | `MERGED` |
| `#68` | `fix(fpga)`: close M3A audit findings and add `biquad_cascade_5band` formal | `MERGED` |
| `#67` | `docs(formal)`: record formal verification abstractions, pitfalls, and CI bring-up audit | `MERGED` |
| `#66` | `chore(ci)`: split `crossbar_wd_small` into parallel `crossbar_wd` and `crossbar_small` | `MERGED` |
| `#65` | `chore(ci)`: content-addressed per-target caching, parallel matrix & path filtering | `MERGED` |
| `#64` | `fix(formal)`: `ptp_vcxo_pi_servo` harness reset-window guard + slew precondition | `MERGED` |

### Batch 4
| ID | Task | Status | PR |
|---|---|---|---|
| **B4-T1** | `M3A` Full-Chain System Integration (`tdm8_i2s_framer` ↔ `m3a_pilot_top` ↔ `atomic_ctrl_regbank` ↔ `unit_failover_crossfader`) | `MERGED` | `#58` |
| **B4-T2** | `GAP-19` Open LVDS Expansion Link RTL & Compliance Testbench | `MERGED` | `#59` |
| **B4-T3** | `M1`/`M2` `CH32H417` C99 `AES67` `RTP L24` Codec & Jitter-Buffer Tests | `MERGED` | `#60` |

### Batch 3
| ID | Task | Status | PR |
|---|---|---|---|
| **B3-T1** | Full CI Integration (`PRs #41–#52`) & `tdm8_i2s_framer` Formal/TX Fix | `MERGED` | `#55` (`#53` closed) |
| **B3-T2** | `GAP-13` Control Surface Metadata Schema (`ECO-002`) | `MERGED` | `#54` |
| **B3-T3** | `CH32H417` ↔ FPGA `SPI2` Control Bridge & `atomic_ctrl_regbank` Client | `MERGED` | `#57` |

### Batch 2
| ID | Task | Status | PR |
|---|---|---|---|
| **B2-T1** | CI Integration & `tdm8_i2s_framer` Formal + `GAP-13` Audit | `MERGED` (partial) / completed in **B3-T1** | `#40` |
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
