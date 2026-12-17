---
title: "Open 1U DSP Mixer & AES67 Audio Interface — System Specification"
subtitle: "Artix-7 FPGA DSP + CH32H417 Control Host"
date: "2026-12-17"
---

# Document Structure

This compiled specification is organized into five domain sections backed by single-source-of-truth parameters in `params/*.yaml` and open decisions in `eco/BACKLOG.md`:

- **Section A — Overall System Architecture & Latency** (`spec/sections/a-system.md`)
- **Section B — Analog Front-End, Converters & Clocking** (`spec/sections/b-analog-and-clocking.md`)
- **Section C — Artix-7 FPGA DSP, Crossbar & I/O Banks** (`spec/sections/c-fpga-dsp-and-routing.md`)
- **Section D — Control Host (`CH32H417`), AES67 Network & Stacking** (`spec/sections/d-network-control-and-stacking.md`)
- **Section E — RTL Acceptance Standards & Verification Milestones** (`spec/sections/e-verification-and-standards.md`)
