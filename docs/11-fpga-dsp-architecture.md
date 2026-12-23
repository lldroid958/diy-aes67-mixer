# Artix-7 FPGA DSP & Routing Architecture

> [!NOTE]
> The pre-pivot dual-MCU (`RP2354` / `STM32H723`) baseline is preserved at Git tag `v0.1-mcu-baseline`. This document defines the **AMD/Xilinx Artix-7** FPGA DSP + routing engine pivot, `CH32H417` vs. FPGA AES67 partitioning, and the oracle-first RTL verification pipeline.

---

## 1. Why Pivot to Artix-7 FPGA

1. **Arbitrary, Pin-Unconstrained Routing:** Eliminates the `STM32H723` `SAI` `8`-data-line cap (`~14+` TDM8/I2S lines needed for ADCs, DACs, Cue, and `CH32H417` connect directly to any Artix-7 I/O bank). Enables a full non-blocking sample-synchronous crossbar (`Any In / AES67 / USB / Insert` ↔ `Any Strip / Bus / Main / Matrix / Out`).
2. **Deterministic DSP Power:** A single Artix-7 (`XC7A35T` `90` DSP48E1 slices, `XC7A50T` `120` slices, or `XC7A100T` `240` slices) runs `32` strips (`HPF + 4 PEQ + comp + delay`), `32×32` send matrix, `32` buses (`4 PEQ + comp`), `Main`, and `8` matrix outputs sample-synchronously at `48 kHz` (with headroom for `96 kHz` and `48`-bit accumulation) with zero ISR/cache/DMA-contention jitter.
3. **Preserved System Hardware:** Analog front-end (`-20 dB` H-pad, `+48 V` interlocks, `4×2` vocal transformers, `THAT6263`/`THAT1580`), `4× TLV320ADC5140`, `2× PCM3168A`, `PCM5102A` + `TPA6120A2`, `24.576 MHz` VCXO + 16-bit DAC servo + `CDCLVC1108`, companion 1U patchbay, and `A:`/`B:` namespaces remain unchanged.

---

## 2. AES67 Partitioning (`CH32H417` vs. FPGA — Open Decision Gap)

> [!IMPORTANT]
> **Open Decision Gap:** Whether `1 Gbps` AES67 lives on `CH32H417` (Phase 1 below) or moves immediately into the Artix-7 FPGA (`verilog-ethernet` + `malarisch/AES67`, shrinking `CH32H417` to USB UAC2 + UI + relay safety) is tracked in [Artix-7 Chip, Dev Board & AES67 Stack Selection](12-fpga-chip-and-board-selection.md#4-decision-gaps-open--must-resolve-before-schematic-capture).

- **Option A (`CH32H417` owns AES67/USB/UI in Phase 1):**
  - **Artix-7 FPGA:** Owns `100%` of TDM8/I2S I/O, sample-synchronous crossbar routing, Pre/Post-DSP Insert loops, `32`-strip DSP, `32`-bus / `Main` / `Matrix` summing, and `SPI2` register/meter bridge.
  - **`CH32H417`:** Owns `1 Gbps` RGMII, `PTPv2`, `AES67` (`L24` RTP + `SAP/SDP`), `USB 2.0 HS` (`32×32` UAC2), `UDP 0xDFAC` stacking, `SPI1` (`74HC595` relays + preamp gain), `I2C1`, and `ST7789` UI.
  - *Why:* Avoids writing/debugging an FPGA Ethernet MAC + PTPv2 + IGMP + RTP + SAP/SDP stack from scratch (or licensing commercial IP like Intona AVALOT) during initial mixer bring-up.
- **Option B (FPGA owns AES67 Data-Plane via `verilog-ethernet` + `malarisch/AES67`):**
  - If desired later, move time-critical `1 Gbps` MAC + `PTPv2` hardware timestamping + `RTP L24` packetizer into Artix-7 RTL (similar to `malarisch/AES67`), leaving control/SAP/Mixing Station on `CH32H417` or a softcore/Zephyr host over SPI/Wishbone.

---

## 3. Oracle-First DSP SDK → FPGA Pipeline

All DSP modules (`biquad cascade → compressor → send-matrix/TDM router`, then `delay → SRC → reverb`) follow a two-stage oracle and frozen-gate workflow:

```text
SDK (float) ──[Gate A1: tolerance band]──► Quantized Golden (Python/C) ──[Gate A2: bit-exact]──► RTL Sim ──[Gate B1: bit-exact]──► HW Capture
```

### Core Pipeline Rules
*(Mandatory pre-RTL gate, bottom-up error budget, block-class metrics, and frozen contracts are defined in [FPGA DSP RTL Acceptance Standards](13-fpga-dsp-rtl-acceptance-standards.md).)*
1. **Two-Stage Oracle (`A1` / `A2`):**
   - **Gate A1 (Golden vs. SDK):** Quantized Python/C golden model locks down exact `Q`-format, rounding mode, saturation policy, operation order, and accumulator width (`SNR`, `THD+N`, frequency/phase/group-delay sweeps, `|a1| < 2.0` / pole radius `< 1` across all parameter corners).
   - **Gate A2 (RTL vs. Golden):** Bit-exact (`0` tolerance) in `Verilator` (`cocotb`) + 4-state `Icarus` reset/X checks; `SymbiYosys` formal verification on control logic (FIFOs, slot allocators, double-buffer atomicity, handshakes).
2. **Governance Against Reward Hacking:**
   - Freeze `fpga/golden/` vectors, models, and tolerance bands in protected paths separate from RTL implementation.
   - Generate hold-out seeds at gate time and mutation-test the suite (inject off-by-one TDM slot, truncation vs. rounding, missing saturation, wrong `Q` format) to verify every mutant is caught.
3. **Machine-Checkable Module Contracts:**
   - Every module declares `valid/ready` stream widths, exact latency in samples, double-buffered frame-boundary coefficient updates (zipper-free), reset/backpressure semantics, memory hierarchy (BRAM vs. external RAM for multi-second reverb/delay), and explicit folding factor (e.g., `~2,048` clocks/sample at `98.304 MHz`).
   - Runtime parameters (`EQ`, `comp`, `decay`, `LFO` modulation) remain runtime streams—constant-folding is forbidden.
4. **Split Hardware Gate (`B1` / `B2`):**
   - **Gate B1 (Digital Bit-Exact):** On-chip pattern RAM → DUT → capture RAM via JTAG/UART/USB (`openFPGALoader`), fabric sample-index latency timestamps, bit-exact against `fpga/golden/`.
   - **Gate B2 (Analog Audio Quality):** Codec loopback FFT / THD+N / noise-floor validation (Milestone `M3B` / `M4`).
5. **Pareto Folding Search & Pinned Assets:**
   - Sweep folding factor against DSP48E1, BRAM, latency, and `fmax ≥ 98.304 MHz` + margin; pin toolchain versions and per-module manifests in `fpga/`.

---

## 4. Insert Ping & Automatic Delay Compensation (PDC)

Because every FPGA DSP module has a deterministic, contract-defined pipeline latency in samples, the Artix-7 FPGA can align channels across internal DSP chains and external inserts:

1. **Internal DSP Latency ($L_{\text{DSP},i}$ — Exact by Construction):**
   - Each DSP module (`biquad_cascade`, `compressor`, `SRC`, etc.) reports its fixed sample latency. Keeping bypassed EQ/compressor stages **delay-matched** (`Direct Thru` with equal pipeline latency) prevents phase jumps or clicks when toggling processing live.
2. **External Insert Latency ($L_{\text{insert},i}$ — User-Triggered Fabric Ping):**
   - For external analog, `AES67`, or `USB` insert loops, a user-triggered **"Ping Insert"** (run during soundcheck/setup, never unprompted mid-show) mutes the channel downstream, injects a single sample impulse (or short MLS/chirp) into `Insert Send`, and latches the arrival sample index on `Insert Return` (`20.8 µs` resolution @ `48 kHz`) into that insert slot's latency register.
3. **Per-Channel Alignment & Compensation:**
   - For an aligned group or bus with $L_{\max} = \max_i (L_{\text{DSP},i} + L_{\text{insert},i})$, each channel's BRAM alignment delay line adds:
     $$D_i = \big(L_{\max} - (L_{\text{DSP},i} + L_{\text{insert},i})\big) + D_{\text{manual},i}$$
   - `32` channels × `1024` samples × `32-bit` = `128 KB` (`~8%` of `XC7A200T` BRAM), providing up to `21.3 ms` of alignment + PDC per channel at `48 kHz`.
4. **Live-Sound Guardrails:**
   - **Per-Bus / Opt-In PDC with Cap:** `USB` plugin inserts can add `5–20 ms` of round-trip latency; IEM/monitor buses must be able to **bypass global PDC** (or cap auto-PDC at e.g. `≤ 2–5 ms`) so one slow insert never delays all live channels.
   - **Wet/Dry Parallel Inserts:** If an insert includes a wet/dry blend, match the dry path delay to $L_{\text{insert},i}$ to avoid comb filtering.

---

## 5. Direct Synchronous WMAS & Co-Located Stacking Link (Future Expansion)

For ultra-low-latency **WMAS FPGA ↔ Mixer FPGA** IEM loops (or **co-located `Unit A` + `Unit B`** units sitting in the same rack):

- **Direct Synchronous Link vs. `AES67`:** Bypassing `AES67` (`1 ms` `ptime` + `2–3 ms` RX jitter buffer per hop) with a sample-synchronous **multi-lane LVDS TDM** or **Artix-7 GTP / SFP+ (`Aurora` / `8B/10B`)** link locked to the shared `24.576 MHz` VCXO / `AUDIO_FSYNC` reduces the FPGA → Mixer → FPGA round-trip from **`~6–8 ms`** down to **`~60–85 µs` (`3–4` samples @ `48 kHz`)**, with IEM buses bypassing global PDC and phase-locked to the WMAS air-frame boundary.
- **Multi-Unit Stacking Rule:**
  - **Remote Stagebox ↔ FOH (`10–100 m`, switches):** Keep **`1 Gbps` Ethernet (`AES67` + `PTPv2` + `UDP 0xDFAC`)**—LVDS/raw SerDes cannot traverse standard Ethernet switches.
  - **Co-Located Rack Stacking / WMAS (`< 2 m`):** Optionally use a `1× SFP+` / LVDS expansion port (`XC7A50T`/`100T`/`200T` GTP transceivers) for sub-`100 µs` deterministic audio + control transport.
- **Coherent Clocking & `500 µs` Superframe Sync (Future Decision for WMAS LVDS):**
  - Independent `±20 ppm` clocks (`PTPv2` `24.576 MHz` audio vs. `40.000 MHz` WMAS `AD9361` TDD clock) drift by `~0.96–1.92 samples/s` at `48 kHz` (causing periodic slips every `2.5–13 s`), while a free-running ASRC adds `~0.50 ms` and breaks a `3.00 ms` IEM latency ceiling.
  - Both `24.576 MHz` (`12,288` cycles) and `40.000 MHz` (`20,000` cycles) divide evenly into the **`500 µs` (`2 kHz`) superframe** (`48` samples @ `96 kHz`, `24` samples @ `48 kHz`, `4,800` samples @ `9.60 MSPS`).
  - *Later hardware decision:* Either export a `2 kHz` (`500 µs`) / `1 PPS` / `24.576 MHz` sync reference from the mixer into a **jitter-cleaning PLL (`Si5345` / `LMK04828` / `AD9528`)** on the WMAS board to synthesize ultra-low-phase-noise `40.000 MHz` for `AD9361` `CLKIN` (preserving `-34 dB` EVM margin), or use a shared `PTPv2`-disciplined dual-output jitter cleaner. Carry a **`2 kHz` (`500 µs`) `SUPERFRAME_SYNC`** strobe (from `ptp_perout`) alongside the LVDS link to phase-lock frame boundaries and save up to `0.50 ms` of latency.
- **Open Third-Party LVDS Expansion & Development Kit (`GAP-19`):** All LVDS expansion ports (`Bank 34` Port 1 and `Bank 16` Port 2) are open to third-party modules via a **published, versioned wire protocol** (clocking, framing, versioning, Device ID/DNA) behind connector-side **LVDS buffers + ESD protection**, backed by an official Development Kit—with WMAS and co-located stacking running as standard device profiles on the same interface. See [Open Third-Party LVDS Expansion Ports & Development Kit](16-open-lvds-expansion-and-devkit.md).
