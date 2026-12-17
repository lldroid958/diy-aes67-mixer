# Verification & Acceptance Plan

This document connects the architecture and subsystem specifications (`docs/01`–`docs/08`) to a structured, risk-first hardware and firmware validation process. Describing an implementation is not the same as demonstrating that it works under realistic operating conditions; each subsystem is considered **Validated** only when its acceptance criteria below are met with recorded test evidence.

---

## 1. Implementation Status Taxonomy

Every subsystem and milestone is tracked using five explicit states:

- **Designed:** Documented architecture or intended behavior.
- **Implemented:** Code, schematic, or hardware exists.
- **Bench-tested:** Isolated functionality has been measured on a dev board or test coupon.
- **Integration-tested:** Functionality has been tested with dependent subsystems.
- **Validated:** All acceptance criteria for the milestone have been demonstrated with recorded evidence.

---

## 2. Verification Milestones

### Milestone 1 — Standalone AES67 Node (`CH32H417`)

Establish a working, interoperable AES67 network audio endpoint independently of the mixer DSP architecture (see [Gigabit Ethernet & AES67 Bring-Up](06-gigabit-aes67-bringup.md)).

**Verification Scope:**
- `1 Gbps` RGMII Ethernet initialization (`DP83867IR` / `RTL8211F`) and sustained operation.
- `PTPv2` synchronization and hardware timestamping (`SFD` capture-FIFO correlation or native `1588v2` PHY).
- `RFC 3550` `RTP L24` packet transmission and reception (`1 ms` / `48`-sample `ptime` @ `48 kHz`).
- Correct RTP sequence numbers, timestamps, and IGMP multicast filtering (`239.69.x.x`, `239.255.255.255`).
- `SAP/SDP` stream discovery (`239.255.255.255:9875`).
- Multichannel audio integrity and interoperability with at least one independent AES67 endpoint (e.g., Dante Controller in AES67 mode, RAVENNA, or Behringer WING).

**Acceptance Criteria:**
- Successfully transmit and receive the intended 8-channel `L24` stream configuration.
- Demonstrate correct sample ordering and channel mapping (verified with per-channel test tones / impulse checks).
- Verify discovery and subscription with an independent AES67 implementation.
- Demonstrate sustained operation without unexplained audio discontinuities.
- Document packet loss, sequence errors, and receiver underruns during soak testing.

---

### Milestone 2 — Reliable Audio Clock Synchronization (`PTPv2` → `24.576 MHz` VCXO/DAC)

Demonstrate that the PTP clocking architecture maintains stable audio sample timing under realistic operating conditions (see [Analog Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)).

**Verification Scope:**
- `PTPv2` offset and frequency estimation (including calibrated RGMII TX/RX path asymmetry).
- `24.576 MHz` VCXO frequency discipline via 16-bit DAC servo (or `CS2100-CP` `CLK_IN` pulse-train fallback).
- Clock acquisition and convergence time.
- Steady-state frequency and phase stability.
- Holdover drift following PTP interruption and controlled recovery upon PTP restoration.
- Grandmaster changes, reacquisition, and thermal/operating-condition sensitivity.

**Acceptance Criteria:**
- Maintain steady-state `PTPv2` offset within AES67 interoperability limits (target `< ±1 µs` offset, `< 1 ppm` steady-state frequency error, zero sample slips over a multi-hour soak).
- Measure actual `48 kHz` sample-clock drift against an independent frequency reference / counter.
- Characterize holdover drift over defined PTP interruption windows.
- Demonstrate controlled recovery without audio discontinuities or uncontrolled clock jumps.

---

### Milestone 3A — FPGA DSP Engine & Oracle-First Pipeline (`Artix-7`)

Validate the **Artix-7 FPGA** DSP modules (`biquad_cascade → compressor → tdm_crossbar_router`) through the two-stage oracle and hardware-in-the-loop gates (see [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md)).

**Verification Scope:**
- **Gate A1 (Quantized Golden vs. SDK):** Numerical sweeps (`SNR`, `THD+N`, frequency/phase/group-delay, `|a1| < 2.0` / pole radius `< 1` across EQ corners, long compressor release tails, multitone/IMD).
- **Gate A2 (RTL Sim vs. Golden):** Bit-exact (`0` tolerance) in `Verilator`/`cocotb` + 4-state `Icarus` reset checks + `SymbiYosys` formal verification on FIFOs/double-buffering/handshakes + mutation-tested suite.
- **Gate B1 (Digital Bit-Exact on Artix-7 Dev Board):** Pattern RAM → DUT → capture RAM via `openFPGALoader`/JTAG/UART with fabric sample-index latency timestamps.
- **Resource & Timing Budget:** Pareto folding-factor search meeting `fmax ≥ 98.304 MHz` + margin, DSP48E1, and BRAM targets for `32` strips + `32` buses + `Main` + `8` matrix @ `48 kHz`.

**Acceptance Criteria:**
- Pass `Gate A1`, `Gate A2`, and `Gate B1` for `biquad_cascade`, `compressor`, and `tdm_crossbar_router` with frozen `fpga/golden/` vectors and zero mutant escapes.
- Demonstrate `fmax ≥ 98.304 MHz` timing closure and zero TDM slot collisions or zipper noise during frame-boundary coefficient updates.

---

### Milestone 3B — Analog Front-End Bench Coupon (1–2 Channels)

Validate the analog input/output front-end on a 1–2 channel test board before committing to a full 16-channel mainboard layout (see [Analog Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)).

**Verification Scope:**
- Unified `-20 dB` balanced H-pad (`4.99 kΩ` / `1.10 kΩ`, `0.1%`, `2× G6K-2F-Y` or `4PDT`) headroom at `+24 dBu`, bridging impedance (`≥ 10 kΩ`), CMRR, and bench noise floor.
- Mic preamp EIN and gain-staging comparison (`THAT6263` + `TLV320ADC5140` PGA vs. `THAT1580`/`PGA2500` for quiet dynamic mics).
- `+48 V` phantom power and DC-blocking cap discharge time through `6.81 kΩ` (verifying the `~200–500 ms` discharge window before `K_LINE` switching).
- Click-free `K_LINE` / `K_XFMR` relay switching and `4×2` Mu-metal vocal transformer loading.
- Balanced DAC output stage (`PCM3168A` + `OPA1679`) noise, THD+N, and mute-relay behavior.

**Acceptance Criteria:**
- Cleanly pass `+24 dBu` balanced line input in `PAD_IN` mode (`+1 dB` default gain → `~-3 dBFS`) without clipping.
- Confirm measured EIN and line noise floor meet project targets (deciding `THAT6263` vs. `THAT1580`/`PGA2500` before full PCB capture).
- Confirm zero destructive DC transients or audible switching pops during `+48 V` → `PAD_IN` transitions.

---

### Milestone 4 — Complete System Integration

Validate the integrated 1U mixer (and stacked Unit A/B pair) as a complete operating system (see [System Architecture](01-architecture.md), [Signal Layers & Latency](03-signal-and-latency.md), and [Stacking Protocol](05-stacking-protocol.md)).

**Verification Scope:**
- Analog I/O (`16 In / 16 Out` + Cue), `AES67` I/O, and `USB 2.0 HS` (`32×32` UAC2) audio.
- Arbitrary routing, Pre/Post-DSP Insert Send/Return + Bypass, feedback-loop guard, and `TDM8` slot budgeting.
- Multi-unit `Unit A` + `Unit B` operation over `1 Gbps` Ethernet (`PTPv2` sync, `AES67` streams, `A:`/`B:` namespaces).
- Network interruption, Unit B power-loss failover, and deterministic recovery.
- Reliable remote hardware control (`UDP 0xDFAC` `SCENE_RELAY` ACK/retry and safe-state behavior once specified).
- End-to-end latency and extended audio/network stress testing.

**Acceptance Criteria:**
- Verify all intended audio routing and insert paths without feedback loops or slot collisions.
- Measure end-to-end latency against [Signal Layers & Latency](03-signal-and-latency.md) budgets (`~0.35–0.65 ms` analog-to-analog, `~1.27–1.52 ms` AES67 wire-out).
- Demonstrate stable operation with two stacked units and clean local-audio survival when the `1 Gbps` link disconnects.
- Demonstrate reliable `SCENE_RELAY` synchronization (ACK, retry, and safe timeout state) across units.
- Complete extended multi-hour audio and network stress testing without crashes, stalls, or unhandled errors.

---

## 3. Cross-Cutting Requirements

1. **Failure Testing:** Every milestone must test fault conditions—not just happy paths—including packet loss, multicast congestion, `PTPv2` loss/Grandmaster switchover, DMA/buffer stress, and inter-unit link drops.
2. **Lightweight Test Evidence:** Keep evidence practical (avoid heavy paperwork). For each completed milestone, store a short log, scope capture, or benchmark readout (e.g., `DWT->CYCCNT` output, Wireshark/PTP log, APx/soundcard sweep) with hardware/firmware commit hashes and known limitations.
3. **Traceability:** Update the status table below as milestones advance from `Designed` to `Validated`.

---

## 4. Milestone Status Tracker

| Milestone | Scope | Primary Spec Ref | Current Status | Evidence / Notes |
|---|---|---|---|---|
| **M1** | Standalone AES67 Node (`CH32H417`) | [06-gigabit-aes67-bringup.md](06-gigabit-aes67-bringup.md) | `Designed` | Starter headers in `firmware/ch32h417/` |
| **M2** | `PTPv2` → `24.576 MHz` VCXO/DAC Servo | [08-analog-headroom-and-clock-servo.md](08-analog-headroom-and-clock-servo.md) | `Designed` | Pending `CH32H417` + VCXO bench build |
| **M3A** | Artix-7 DSP & Crossbar (`Gate A1/A2/B1`) | [11-fpga-dsp-architecture.md](11-fpga-dsp-architecture.md) | `In Progress` (`Gate A1` PASS) | `biquad_cascade` (`SVF/TPT`, `Q2.33`) passed `Gate A1` (`8/8` in [GATE-A1-svf-tpt.md](../reports/GATE-A1-svf-tpt.md)); next: `Gate A2` RTL & `compressor` `Gate A1` |
| **M3B** | Analog Front-End Coupon (1–2 Ch) | [08-analog-headroom-and-clock-servo.md](08-analog-headroom-and-clock-servo.md) | `Designed` | Pending 1–2 ch pad/preamp/phantom bench test |
| **M4** | Complete System & Unit A/B Integration | [01-architecture.md](01-architecture.md), [05-stacking-protocol.md](05-stacking-protocol.md) | `Designed` | Depends on M1–M3B + `UDP 0xDFAC` ACK/safe-state spec |
