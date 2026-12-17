# Section E — RTL Acceptance Standards & Verification Milestones

*(Detailed notes: `docs/09-verification-plan.md`, `docs/13-fpga-dsp-rtl-acceptance-standards.md`; contracts: `fpga/golden/contracts/`.)*

## E.1 Mandatory Pre-RTL Acceptance Standard
No RTL coding starts for any DSP module until its contract passes **Tier 2** software validation:
- **Tier 1 — Implementation (`Gate A2` / `B1`):** RTL (`Verilator` / Artix-7 pattern-RAM capture) vs. bit-accurate quantized model → **bit-exact (`0` mismatches, zero tolerance)**.
- **Tier 2 — Intent (`Gate A1`):** Bit-accurate quantized model vs. `float64` reference → **bottom-up derived error budget** ($\sigma_{\text{out}}^2 = \sum_i (q_i^2/12)\,\lVert h_i\rVert_2^2$ + deterministic biases, validated at both `48 kHz` and `96 kHz`; if it fails, add bits or change topology—never widen tolerance).
- **3-Axis Mask & Block-Class Metrics:** Level (`atol + rtol·|y_ref|` + `99.9%` + hard max), Frequency (no discrete spurs `> -125 dBFS`), Time/Latency (separate spec); block-specific metrics (`LTI`, `Static/Dynamic Nonlinear`, `Chaotic/Recursive` statistical invariants, `Approximated Math`, `Time-Varying Control` `< -90 dBc` zipper noise) plus `sat_flag == 0` and `< 1 LSB` idle assertions.
- **Governance:** Frozen `fpga/golden/`, hold-out seeds, mutation-tested scoreboards (`fpga/sim/scoreboard_template.py`), and `4`-state `Icarus` reset + `SymbiYosys` control-logic formal checks.

## E.2 System Verification Milestones (`Designed → Implemented → Bench-tested → Integration-tested → Validated`)
- **M1:** Standalone `1 Gbps` AES67 Node (`PTPv2`, `L24` RTP, `SAP/SDP`, independent endpoint interop).
- **M2:** `PTPv2` → `24.576 MHz` VCXO/DAC Servo (`< ±1 µs` offset, `< 1 ppm` drift, holdover, GM switchover).
- **M3A:** Artix-7 DSP & Crossbar Pilot (`biquad_cascade → compressor → tdm_crossbar_router` passing `Gate A1`, `A2`, `B1`, `fmax ≥ 98.304 MHz`).
- **M3B:** 1–2 Channel Analog Front-End Bench Coupon (`+24 dBu` `-20 dB` H-pad, EIN comparison, `+48 V` discharge timing, click-free `2× G6K-2F-Y` switching).
- **M4:** Complete System & Unit A/B Integration (`16×16` analog + AES67 + USB, inserts/PDC, failover, end-to-end latency).
