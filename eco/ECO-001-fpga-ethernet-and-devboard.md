# ECO-001: FPGA AES67 Data-Plane, XC7A100T Production Default, Dual-PHY Stacking & Nexys Video Sign-Off

- **Status:** `ACCEPTED`
- **Date:** 2026-12-18
- **Related Gap:** `GAP-01`, `GAP-02`, `GAP-03`, `GAP-04` (reserves `GAP-11` pin/bank resources; `GAP-11` itself remains `OPEN`)
- **Affected Files:** `params/fpga_and_latency.yaml`, `params/system.yaml`, `params/clocking.yaml`,
  `spec/sections/c-fpga-dsp-and-routing.md`, `spec/sections/d-network-control-and-stacking.md`,
  `eco/BACKLOG.md`, NEW `fpga/constraints/nexys_video_gate_b1.xdc`, NEW `.github/workflows/hw-ci.yml`,
  NEW `reports/GATE-B1-template.md`. **No changes to `fpga/rtl/`, `fpga/sim/`, `fpga/golden/`.**

## 1. Context & Problem Statement
GAP-01..04 block mainboard RGMII wiring, production BOM, Ethernet schematic, and board XDC /
`openFPGALoader` CI. GAP-08/09/10 (and `tdm_crossbar_router` Gate A1) are DONE, so Gate B1 hardware
capture is blocked only by GAP-04. GAP-11 (docs/14) requires Bank 216 GTP `TX0/RX0` PCIe Gen2 ×1
(`MGTREFCLK0_216` `F6/E6`, `PCIE_PERST_N` on Bank 35) and Bank 34 `LVDS_25` WMAS retention
(10/24 pairs). Any resolution must preserve those reservations with zero bank conflicts.

## 2. Decision / Change
- **D1 (GAP-01) — Option B:** AES67 data-plane lives in the Artix-7:
  `alexforencich/verilog-ethernet` MAC + hardware PTP timestamps (`ptp_clock`/`ptp_perout`),
  RTP L24 / PTP servo / BMCA ported from `malarisch/AES67` (mixed Verilog/VHDL).
  `CH32H417` shrinks to console host: USB 2.0 HS 32×32 UAC2, UI, safety SPI1, I2C1, SPI2 bridge.
  - Boundary 1: Mixing Station / control plane on CH32H417 **internal 10/100M PHY as a dedicated
    control port**; SPI2 forwarding via `verilog-ethernet` is the fallback.
  - Boundary 2: **FPGA drives the 24.576 MHz VCXO 16-bit DAC directly**; `CS2100-CP` `CLK_IN`
    fallback (I2C `0x4E`) retained via CH32H417.
  - Rejected: Option A (32×32 TDM cap vs 64×64/116-ch target; SFD timestamp-correlation risk vs
    `ptp_offset_target_us: 1.0`; single CH32 MAC forces a switch IC for dual RJ45);
    Zynq `XC7Z020-CLG484` (4 PL HR banks / 200 I/O vs 5 needed; **0 GTP transceivers and no PCIe
    hard block** per DS190 Tables 1–2 → GAP-11 as specified is impossible).
- **D2 (GAP-02) — `XC7A100T-FGG484` default production populate.** Upgrade option
  `XC7A200T-FBG484` on the same FGG484/FBG484 footprint (verify migration vs UG475 before PCB
  release). Re-open trigger (policy, not measurement): post-route LUT > 80% (≈50.7k) or
  BRAM36 > 80% (≈108) or WNS < 0 @ 147.456 MHz after 3 Pareto iterations → ECO addendum flips
  to 200T. Initial speed grade **-2**; `-1` cost-down only after timing closure
  (`PENDING_MEASUREMENT`). All utilization figures remain `PENDING_MEASUREMENT` until Pareto
  sweeps run.
- **D3 (GAP-03) — 2× RGMII PHYs → FPGA Banks 14/15** (`RTL8211F-CG` primary, `DP83867IR`
  alternate; 2.5 V RGMII I/O strap to be verified against datasheet rev). FPGA implements the
  budgeted 3-port switch (2 external + internal DSP/CPU port) with per-port HW timestamps;
  ST 2022-7 merge remains available. Shared MDIO/MDC + 2× `PHY_RST_N` (+ optional 2× INT) fit
  the Bank 35 12–16-pin mgmt cap; escape hatch: move PHY mgmt to spare Bank 14/15 pins if the
  PHY mgmt I/O domain is 2.5 V-only. Rejected: 1× PHY + `KSZ9893`/`RTL8367` (PTP transparency
  unverified `PENDING`, per-hop store-and-forward jitter vs ≤1 µs target, single-MAC kills
  ST 2022-7, Realtek docs NDA conflicts with open-source repo).
- **D4 (GAP-04) — Digilent Nexys Video (`XC7A200T-1SBG484C`) + Pmod I2S2 signed off.**
  `openFPGALoader` board id `nexysVideo` (SRAM + flash OK). Gate B1 uses only
  clk100/UART/JTAG/LEDs/BRAM; Pmod I2S2 is for Gate B2. GAP-11 dev path: FMC LPC GTP `DP0` +
  `GBTCLK0` via FMC PCIe/TB adapter (procurement `PENDING`). Rejected: Nereid (no
  `openFPGALoader` board entry; PHY rev verification), QMTech 100T (boards.yml entry is FGG676
  variant; weaker docs).
- **Invariants (GAP-11 reservation, LOCKED by this ECO):** Bank 216 = PCIe Gen2 ×1 `TX0/RX0`
  + `MGTREFCLK0_216` (`F6/E6`, 100 MHz HCSL) + 3 spare GTP lanes (optional SFP+ stacking);
  `PCIE_PERST_N` on Bank 35 (3.3 V); Bank 34 = WMAS `LVDS_25` 4×TX + 4×RX + TX/RX_CLK
  (10/24 pairs, `DIFF_TERM = TRUE`, 2.5 V); Bank 16 = spare `LVDS_25` co-located link.
  `GAP-11` stays `OPEN` for XDMA RTL/schematic; `GAP-12` untouched.
- **Retreat path:** if RGMII/PTP bring-up stalls after the docs/12 ping-first checklist, a
  follow-up ECO may revert GAP-01 to Option A **and must then re-open GAP-03 to the switch-IC
  topology** (CH32 has one RGMII MAC).

## 3. Verification & Parameter Impact
- [x] `params/*.yaml` updated; `python3 tools/check_params.py` prints `PARAMS OK`
- [x] `python3 tools/export_json.py` run (no `build/` committed)
- [x] `spec/sections/*.md` & `eco/BACKLOG.md` updated (`GAP-01..04` → `DONE`)
- [ ] `fpga/constraints/nexys_video_gate_b1.xdc` passes Vivado DRC on `xc7a200tsbg484-1` (`PENDING` until run)
- [ ] `openFPGALoader -b nexysVideo --detect` logs xc7a200t IDCODE → `reports/HW-BRINGUP-001.md` (`PENDING`)
- [ ] First Gate B1 capture = `svf_tpt_band` @ 48 kHz (`PENDING` board arrival)
- [x] No diffs under `fpga/rtl/`, `fpga/sim/`, `fpga/golden/`
