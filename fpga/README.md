# Artix-7 FPGA DSP & Routing Workspace

Starter directory for the Artix-7 FPGA DSP + routing engine (see [docs/11-fpga-dsp-architecture.md](../docs/11-fpga-dsp-architecture.md)).

## Directory Layout
- `golden/` — **Frozen two-stage oracle:** quantized Python/C golden models, tolerance bands (`Gate A1`), hold-out vector generators, and mutation-test scripts.
- `rtl/` — Synthesizable SystemVerilog / Amaranth RTL modules (pilot order: `biquad_cascade` → `compressor` → `tdm_crossbar_router`), machine-checkable module contracts, and XDC constraints.
- `sim/` — `Verilator` + `cocotb` bit-exact testbenches (`Gate A2`), 4-state `Icarus` reset tests, and `SymbiYosys` formal properties for FIFOs/double-buffering/handshakes.

## Immediate Pilot TODO (Start Here)
- [ ] **0. Toolchain & Container Pinning:** Pin `Python`/`NumPy`/`SciPy`, `Verilator`, `cocotb`, `Icarus`, `SymbiYosys`, `Vivado` (Artix-7), and `openFPGALoader` versions.
- [ ] **1. HDL Benchmark (`SystemVerilog` vs. `Amaranth` vs. `HLS`):** Benchmark on `biquad_cascade` + `compressor` before locking HDL choice for the full library.
- [ ] **2. Pilot Module 1 — `biquad_cascade`:**
  - Complete **Pre-RTL Gate** per [docs/13-fpga-dsp-rtl-acceptance-standards.md](../docs/13-fpga-dsp-rtl-acceptance-standards.md): vet `fpga/golden/contracts/biquad_cascade.yaml` in Python (`Tier 2` bottom-up noise-gain + `|a1| < 2.0` / `b0+b1+b2==0` + pole-radius `< 1` sweeps) and freeze `fpga/golden/` before writing RTL.
  - Pass `Gate A2` (`Verilator` + `fpga/sim/scoreboard_template.py` + `Icarus` + mutation tests) and `Gate B1` (Artix-7 dev board pattern/capture RAM).
- [ ] **3. Pilot Module 2 — `compressor`:** Repeat `A1 → A2 → B1` including long-time-constant release tails and active GR sweeps.
- [ ] **4. Pilot Module 3 — `tdm_crossbar_router`:** TDM8/I2S framing + `32×32` non-blocking crossbar + `SymbiYosys` formal checks on slot allocation/handshakes.
