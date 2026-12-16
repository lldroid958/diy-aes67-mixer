# Artix-7 FPGA DSP & Routing Workspace

Starter directory for the Artix-7 FPGA DSP + routing engine (see [docs/11-fpga-dsp-architecture.md](../docs/11-fpga-dsp-architecture.md)).

## Directory Layout
- `golden/` — **Frozen two-stage oracle:** quantized Python/C golden models, tolerance bands (`Gate A1`), hold-out vector generators, and mutation-test scripts.
- `rtl/` — Synthesizable SystemVerilog / Amaranth RTL modules (pilot order: `biquad_cascade` → `compressor` → `tdm_crossbar_router`), machine-checkable module contracts, and XDC constraints.
- `sim/` — `Verilator` + `cocotb` bit-exact testbenches (`Gate A2`), 4-state `Icarus` reset tests, and `SymbiYosys` formal properties for FIFOs/double-buffering/handshakes.
