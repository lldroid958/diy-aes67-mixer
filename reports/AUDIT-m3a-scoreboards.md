# AUDIT — M3A Tier-1 Scoreboards & Formal Readiness

Base commit: `9c7d05d` (`main`). Scope: `fpga/sim/test_tier1_m3a.py` vs
`docs/13-fpga-dsp-rtl-acceptance-standards.md` and `fpga/sim/scoreboard_template.py`,
plus Yosys-formal readiness of `fpga/rtl/m3a_pilot_top.sv`.
Status of `sby` execution: **NOT RUN — PENDING LOCAL VERIFICATION** (no local `sby`/`yosys`/`z3`
on this Windows host; run via GitHub Actions CI `rtl-formal` job after push).

## 1. Confirmed Findings (Verified Against Repo Source)
- **BLOCKER (verified locally):** `fpga/rtl/biquad_cascade_5band.sv` lines 121–138 use `return`
  in helper functions `rnd`, `sat_s`, `sat_hit`, `cx`, `sx`, `dx`. Yosys `read_verilog` does not
  support `return`; `svf_tpt_band.sv` avoids it by assigning the function name. Fix via ECO:
  replace `return X;` with `<funcname> = X;`. Until then, `m3a_pilot_top_formal.sv` supplies a
  control-faithful stand-in.
- **Minor (verified locally):** `fpga/rtl/m3a_pilot_top.sv:272` `.route_dst(cfg_chan[DSTW-1:0])`
  truncates without a `cfg_chan < N_DST` guard (inconsistent with COMP/EQ).
- **Minor (verified locally):** `fpga/rtl/m3a_pilot_top.sv:218` `.coef_band(cfg_band)` is
  unguarded against `cfg_band >= 5`.

## 2. Scoreboard Gaps (`test_tier1_m3a.py`)
- Unused `square` stimulus; missing `saw`, pink noise, controlled-crest, and soak cases.
- `N_SRC == NUM_CHANNELS` hard assert prevents testing `N_SRC > NUM_CHANNELS` (muted tie) and
  `N_SRC < NUM_CHANNELS` (unrouted strips).
- Commits driven during idle (`x_valid = 0`); add a same-edge `cfg_commit && in_fire` case.
- No negative-control/mutation test verifying `check()` fails on an injected word flip.
- Seeds hard-coded and not logged per test case.

## 3. Verification Status
- `python3 tools/check_params.py`: **PASS** (local)
- `sby --prefix build/m3a_formal -f fpga/sim/m3a_pilot_top.sby bmc cover`: **NOT RUN — PENDING CI**
