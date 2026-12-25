# `m3a_system_top` Tier-1 & Formal CI Bring-Up Audit (PR #70)

Forensic log of the root causes, exact failure signatures, fixes, measured solver timings, and verification registry updates from bringing `m3a_system_top` into GitHub Actions CI ([PR #70](https://github.com/lldroid958/diy-aes67-mixer/pull/70), merged at `4a20920`). Canonical formal policy lives in [`docs/13-fpga-dsp-rtl-acceptance-standards.md` §8](../docs/13-fpga-dsp-rtl-acceptance-standards.md) and [`docs/18-verification-toolchain.md`](../docs/18-verification-toolchain.md).

## Summary Matrix

| Layer | Failure Signature | Root Cause | Fix | Final Outcome |
|---|---|---|---|---|
| CI dependency isolation | `test_per_target_dependency_isolation` FAIL: `m3a_system_top` hash changed when `svf_tpt_band.sv` was edited | `fpga/sim/targets/m3a_system_top.mk` listed unused `svf_tpt_band.sv` and `halfband_fir.sv` (copied from docstrings; `biquad_cascade_5band.sv` is self-contained) | Removed both unused files from `M3A_SYS_SRCS` and the `iverilog` command | **PASS** |
| Tier-1 cocotb (`test_m3a_system_top.py`) | `test_atomic_eq_route_commit` FAIL: `RuntimeError: tick timeout` (`51389677814`) | `wait_tx()` and `wait_tick()` capped at a fixed `80` frames while `RAMP=96` waits `106`/`128` frames | Changed caps to `max(80, n - len(self.tx) + 20)` and `max(80, n - self.tick + 20)` | **PASS** (`1m51s` in run `51704167446`) |
| Branch conflict | PR #70 marked `CONFLICTING` after `31e1e07` | `lvds_expansion_link.mk` and `test_lvds_expansion_link.py` fixes merged independently on `main` (`bc56b28`, `209e87f`, `b695f12`) | Rebased PR #70 to cover `m3a_system_top` only | **PASS** (`MERGEABLE`) |
| Formal `bmc` (2-state SMT) | `bmc` FAIL step 2: `a_rst_xfree` (`assert(^... !== 1'bx)`) (`51404605262`) | `!== 1'bx` is false-by-construction in 2-state Yosys/`smtbmc` formal (`docs/13` §8.2) | Removed `a_rst_xfree`; 4-state X-prop remains gated by `tb_m3a_system_reset.sv` | **PASS** |
| Formal `cover` (pipeline unroll) | `cover` TIMEOUT at 900s, step 51/300 (`51404605262`) | Unrolling full `m3a_pilot_top` (37-bit signed `/` and `%` in `ramp_div`, compressor config banks) + `2× unit_failover_crossfader` (24-bit multipliers) at `FRAME_CLK=128` exceeded Z3 | Replaced `m3a_pilot_top` with a 1-cycle registered `(* anyseq *)` stand-in (unused `gr_meter`/`sat_*` tied to `'0`); abstracted only `mix_clamp` in `unit_failover_crossfader` (FSM/watchdog/hold-off/fault-latch/single-step `xfade_pos` verbatim) | **PASS** |
| Formal Yosys elaboration | `ERROR: Assert 'arg->is_signed == sig.as_wire()->is_signed' failed in frontends/ast/genrtlil.cc:2132` (`51490548179`) | At `NC=1`, `$signed(unit_b_in[c*DW +: DW])` is a full-wire slice (`[0+:24]` on `[23:0]` unsigned), hitting Yosys #2575 | Kept `NC=2` (sub-slice `[c*24+:24]`), shrank to `SLOT_BITS=2, AUDIO_BITS=1, CPB=2` (`FRAME_CLK=8`, formal-only shrink), typed `PIPE_LAST` as `logic [3:0]` | **PASS** |
| Formal regbank model | Z3 stalled around step 8–12 (12m/step) | 3×160-bit `m_sh`/`m_snap`/`m_act` banks with variable-index byte muxes forced Z3 to re-prove full bank equivalence at system level (already owned by `formal:atomic_ctrl_regbank`) | Replaced with a control-state observer (`commit_applied`, `commit_pending`, `active_epoch`, `shadow_dirty`, `drop_conflict_cnt`, plus `a_apply_tick`, `a_apply_armed`, `a_apply_space`) | **PASS** |
| Formal `abc bmc3` engine | `aig: ERROR: Design contains 'x' or 'z' bits`; `ERROR: The options -init and -anyseq / -anyconst are exclusive` (`51501336942`, `51504504018`, `51507554448`) | `aig` backend rejects uninitialized FFs/undriven bits, and `setundef` is forbidden by `AGENTS.md` §5 | Removed `setundef` and returned to `smtbmc` | **PASS** |
| Formal `bmc` solver choice | `bmc` (depth 30) hit 900s wall-time limit on `smtbmc z3` at step 27/30 (local run; `cover` passed on `z3` in ~7.5m) | Z3 struggles on deep QF_BV unrollings even on the lean control model | Switched both `bmc` and `cover` to **`smtbmc bitwuzla`** (matching `spi_ctrl_bridge.sby` and `unit_failover_crossfader.sby`) | **PASS** (`55s` total in CI run `51704167446`) |
| Verification registry (PRs #75–#77) | `ValueError: proof inputs changed, strength review required: ['m3a_system_top']` (`51698011713`) | `main` merged `tools/verify.py`, `fpga_verification.yaml`, `strength.json`, `elaborated.json`, and `-Wall` unwaivable-width `policies.yaml` | Rebased onto `2709c12`, cast `N_DESC_LAST = IDXPW'(N_DESC - 1)` in `fpga/rtl/m3a_system_top.sv:184` (0 width warnings under `-Wall`), and updated all 4 metadata files (`17 assert / 1 assume / 17 cover`) | **PASS** |

## Measured Solver Performance (`formal:m3a_system_top`, `67a6d80`)

| Task | Config | `smtbmc z3` (local, Windows) | `smtbmc bitwuzla` (local, Windows) | `smtbmc bitwuzla` (CI, Ubuntu 24.04) |
|---|---|---|---|---|
| `bmc` | `depth 30`, `timeout 900` | `TIMEOUT` (900s, step 27/30) | **PASS** (`18.5s`, peak `265.3 MB`, `max_step=29`) | **PASS** (combined job: `55s`) |
| `cover` | `depth 28`, `timeout 900` | **PASS** (~4m58s–7m30s) | **PASS** (`34.92s`, peak `183.1 MB`, `max_step=21`) | **PASS** (combined job: `55s`) |

## Key Notes for Future Troubleshooting

1. **Yosys #2575 (`genrtlil.cc:2132`):** Never set `NC=1` on `m3a_system_top` under Yosys if `$signed(bus[c*W +: W])` degenerates to a full-wire slice; keep `NC >= 2` and shrink `SLOT_BITS`/`AUDIO_BITS`/`CPB` instead.
2. **Use `smtbmc bitwuzla` for multi-frame QF_BV formal harnesses:** `bitwuzla` is already pinned in `tools/verification/toolchain.yaml` (`0.9.1`) and whitelisted in `tools/verification_lib/manifest.py`. On `m3a_system_top`, it was >30× faster than `z3` for `bmc` and >8× faster for `cover` without `setundef`.
3. **Avoid re-proving leaf datapaths at system-top level:** Keep bank-content equivalence in `formal:atomic_ctrl_regbank`, DSP arithmetic in Tier-1 cocotb + leaf `.sby` harnesses, and system-top formal focused on handshake/commit/reset/framing glue.
4. **Windows Git `sh.exe` pre-push quirk:** When pushing from Windows with `.githooks/pre-push` enabled, `yosys.exe` can return empty stdout inside Git for Windows' MSYS `sh.exe` pipe, causing `PreflightTests.test_undriven` to fail `assertIn("no driver", ...)` even though it passes in `0.08s` in pinned PowerShell (`build/verify-env/Scripts/python.exe` + `build/cad/oss-cad-suite`). If encountered, run `python tools/check_params.py` and `python tools/verify.py check --level quick` directly in PowerShell before pushing, and rely on GitHub Actions Ubuntu 24.04 for the authoritative gate.
5. **Do not invalidate a passing CI run for docs:** Wait until the code PR merges before adding postmortem docs.

## Related Documents

- [`reports/AUDIT-formal-ci-bringup.md`](AUDIT-formal-ci-bringup.md) — Prior PR #55 / PR #64 formal & Tier-1 audit.
- [`docs/13-fpga-dsp-rtl-acceptance-standards.md` §8](../docs/13-fpga-dsp-rtl-acceptance-standards.md) — Canonical formal abstractions & pitfalls.
- [`docs/18-verification-toolchain.md`](../docs/18-verification-toolchain.md) — Pinned verification workflow and registry rules.
