# Verification & Test Reports

Store dated hardware bench captures, `Gate A1 / A2 / B1 / B2` reports, and measurement logs here as milestones advance from `Designed` to `Validated` (see `spec/sections/e-verification-and-standards.md` and `docs/09-verification-plan.md`).

## Existing Reports
- [STM32H723 Pre-Nucleo Benchmark Log (Archived MCU Baseline)](../benchmarks/stm32h723-dsp/RESULTS.md) — `arm-none-eabi-gcc 14.2.1` section sizes, disassembly inner-loop counts, and `10,000`-block host coverage check (`COVERAGE OK`).
- [Formal & Tier-1 CI Bring-Up Audit (PR #55 & PR #64)](AUDIT-formal-ci-bringup.md) — Root causes, failure signatures, fixes, and CI outcomes for `m3a_pilot_top`, `ptp_vcxo_pi_servo`, `tdm8_i2s_framer`, `lvds_expansion_link`, `pcie_insert_wrapper`, and `gate_b1_m3a_wrapper`.
- [M3A Scoreboard & Formal Audit](AUDIT-m3a-scoreboards.md) — Prior M3A scoreboard audit and Yosys `return`-statement finding.
