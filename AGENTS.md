# Agent & Contributor Guidelines (`diy-aes67-mixer`)

This file is the canonical instruction set for AI agents (Claude, Gemini, Antigravity, etc.) and human contributors working in this repository.

## 1. Where Data Lives (Single Source of Truth)
- **Numerical parameters & budgets (`params/*.yaml`):** Every numerical spec (sample rates, clocks, pad resistors, I/O bank pin budgets, FPGA resource estimates, latency targets) lives in `params/*.yaml` with an explicit `status` field:
  - `LOCKED` — Committed design choice; requires an ECO (`eco/TEMPLATE.md`) to change.
  - `PENDING_DECISION` — Tied to an open `GAP-XX` in `eco/BACKLOG.md`.
  - `PENDING_MEASUREMENT` — Analytically derived; awaiting bench, HIL, or synthesis proof.
  - `VALIDATED` — Proven by recorded hardware/sim evidence in `reports/`.
- **Master 5-section specification (`spec/sections/a..e.md`):** Concise, compiled specification (`make pdf` → `build/diy-aes67-mixer-spec.pdf`). Keep numbers consistent with `params/*.yaml`.
- **Detailed engineering notes (`docs/`):** Deep-dive design docs (`01`–`13`). Docs `07` and `10` are archived MCU-baseline rationale (`v0.1-mcu-baseline`).
- **Open decisions & change orders (`eco/`):** Track all open architectural gaps in `eco/BACKLOG.md` and major changes via `eco/TEMPLATE.md`.
- **Test evidence & logs (`reports/`):** Store dated bench captures, `Gate A1/A2/B1/B2` reports, and measurement logs here.
- **FPGA DSP workspace (`fpga/`):**
  - `fpga/golden/` — **Frozen oracle & contracts** (protected by `.github/CODEOWNERS`).
  - `fpga/rtl/` — Synthesizable RTL (Artix-7, vendor primitives isolated in wrappers).
  - `fpga/sim/` — `Verilator`/`cocotb` scoreboards, `Icarus` 4-state reset tests, `SymbiYosys` formal checks.

## 2. Hard Engineering Rules
1. **Never fabricate measurements:** Leave unrun toolchain, synthesis, or hardware numbers explicitly marked `PENDING` / `Pending Nucleo` / `PENDING_MEASUREMENT`.
2. **Never weaken gates to pass a red build:** Follow `docs/13-fpga-dsp-rtl-acceptance-standards.md`—Tier 1 (RTL vs. bit-accurate model) is **bit-exact (`0` tolerance)**; Tier 2 (bit-accurate model vs. `float64` intent) is derived bottom-up before coding. If Tier 2 fails, add bits or change topology.
3. **Never commit build artifacts:** Keep `build/`, `*.o`, `*.elf`, `*.disasm`, `host_test*`, and `__pycache__/` untracked (`.gitignore`).
4. **Always use feature branches & PRs:** Never push directly to `main`.

## 3. Required Checks Before Opening a PR
- Run `python3 tools/check_params.py` (must print `PARAMS OK` and valid status counts).
- Run `python3 tools/export_json.py` if `params/*.yaml` changed (do not commit `build/`).
- If modifying `benchmarks/stm32h723-dsp/`, keep `host_test.c` passing (`COVERAGE OK`).
