# Windows verification, 2026-12-24

M1 on 0d50f74 plus registry changes. Python 3.14.4.
- python tools/verify.py validate reported 20 rtl and 13 formal.
- python tools/verify.py list emitted 33 lines.
- python -m unittest tools.test_ci_plan tools.test_verify passed 12 tests in 43.199 s.
- python tools/check_params.py printed PARAMS OK, statuses 11 locked, 4 pending decision, 6 pending measurement, 0 validated.

No HDL or CI claim follows from these tests.

## M2, OSS CAD Suite Windows 2026-12-23

- python tools/verify.py preflight passed 33 targets including 32 formal task elaborations. Before repairs M3A had 117 undriven bits, PCIe failed parsing bind, halfband had 19176 mapped mux driver errors and Verilator rejected two declaration orders.
- python -m unittest tools.test_verify.PreflightTests passed both tests including a real Yosys undriven injection and symbolic control.
- iverilog -g2012 -o build/tb_pcie_insert_reset.vvp fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_insert_reset.sv followed by vvp build/tb_pcie_insert_reset.vvp passed with zero errors.
- sby -f -d build/control_test fpga/sim/atomic_ctrl_regbank.sby prove passed base and induction (SBY elapsed 7 seconds).
- Width diagnostics are inventoried, numerical review pending. No complete regression claim.
M3 python -m unittest tools.test_verify passed seven tests in 10.944 s. python tools/verify.py validate passed. Experimental PTP BMC design.log explicitly reports both product cutpoints. Results pending.

## M4

python -m unittest tools.test_verify.RunnerTests passed three tests including exhaustive crossbar shard membership and formal-only selection.
python tools/verify.py check rtl:atomic_ctrl_regbank passed (4.895 s simulation subprocess).
python tools/verify.py check rtl:ptp_vcxo_servo --seed 7 passed (0.686 s simulation subprocess).
These are Icarus tests. No cocotb replay claim.
Halfband BMC on Z3 reached assumption check at step 3. Windows did not terminate at the configured 300 s. Stopped its solver after the limit and SBY reported TIMEOUT. No pass or counterexample.

## M5

python tools/verify_config.py passed with pinned Python 3.12.10, cocotb 1.9.2 and the Windows suite. Get-FileHash on the release archive matched the GitHub digest. Linux pending.
python tools/verify.py check rtl:ptp_vcxo_servo --seed 7 measured 3.266 s, sampled peak RSS 30.828125 MiB (hash 2c0dd0ad9ba292d3 before CI history changes). Baseline PENDING.
python -m unittest tools.test_verify.PerformanceTests tools.test_ci_plan passed ten tests. After history wiring, workflow structure and performance tests passed again, three tests. python tools/check_params.py printed PARAMS OK.
The earlier atomic standard run returned TIMEOUT for BMC (stopped over-budget Z3 at step 24), PASS for induction and PASS for cover. Aggregate TIMEOUT. Isolated halfband ABC experiment rejected after AIG mapping treated undriven bits as anyseq. Experiment stopped, ERROR.

## M6

- python -m unittest tools.test_ci_plan tools.test_verify passed 20 tests in 125.234 s with pinned tools.
- python tools/mutations.py passed after correcting the matcher for named assertions. Flipping commit_applied fired atomic_ctrl_regbank_formal.sv assertions. Corrupting x_ready fired compressor_core.a_ready. Both produced VCD counterexamples in isolated build/mutations directories. The original compressor prove task passed k-induction.
- python tools/verify.py check rtl:ptp_vcxo_servo --seed 7 passed four consecutive runs at hash 7c897208460cf932. Seconds and sampled MiB were (1.781, 28.1484), (1.094, 32.2266), (1.188, 30.8789), (1.203, 29.5742). Fourth comparison OK on both measures. No other target inherits this baseline.
- python tools/verify.py check rtl:crossbar_b --seed 7 returned ERROR. After correcting the Windows include path, the linker could not find cocotbvpi_verilator. The pinned Windows wheel lacks that library. No test executed.
- PCIe BMC on Z3 returned TIMEOUT after stopping the solver beyond 900 seconds. M3A Z3 execution was interrupted during step 3, no status. Neither is a proof.
- Experimental PTP cutpoint BMC, sby -f -d build/cut_test build/ptp_cut.sby bmc, passed through step 63 in 992 seconds. This temporary config added only the two cutpoints and structural check to the original script. It establishes no concrete multiplication claim.

## Solver comparison and PCIe regression

The Bitwuzla 0.9.1 experiments kept the original tasks, assertions, depths,
reset policy and parameters. Use the named configs from the follow-up
branch to reproduce the selected settings. All RSS numbers below are
sampled process-tree MiB on Windows. Experiments ran alongside other work.
These are measurements of individual runs, not calibrated CI budgets.

Target and task | Result | Wall seconds | Peak MiB
---|---|---:|---:
atomic_ctrl_regbank BMC | PASS | 35.172 | 212.44
m3a_pilot_top BMC | PASS | 45.266 | 205.47
m3a_pilot_top cover | PASS, 19 covers | 45.500 | 139.18
halfband_fir BMC with native arrays | TIMEOUT at experimental cap | 60.000 | 232.52
halfband_fir BMC with frontend mem2reg | PASS | 69.172 | 325.88
halfband_fir prove with frontend mem2reg | PASS | 51.547 | 207.59
halfband_fir cover with frontend mem2reg | PASS, 13 covers | 38.469 | 142.95
pcie_insert_wrapper BMC before discard repair | FAIL step 11 | 28.813 | 183.10
pcie_insert_wrapper cover after repair | TIMEOUT at experimental cap | 120.047 | 278.88

The experimental caps terminated diagnostics only. They did not replace
the task limits. Run python tools/verify.py check formal:atomic_ctrl_regbank
to repeat the complete atomic gate. It passed BMC in 22.813 s, induction
in 12.375 s and cover in 4.406 s. Both mutations were still detected by
python tools/mutations.py after the engine change.

### Reproduce a_disc_det

The failing witness was build/pcie_insert_wrapper_bw/engine_0/trace.vcd.
On the failing final accepted beat the staging count was 7, staged sequence
0x8000, new sequence 0 and commit permission 0. The restart arm set count
to 1 and left discard 0. The property requires a one-cycle pulse.
The RTL now emits this pulse while preserving the new first word.
No assertion or assumption changed. The production-width regression
scales the same pattern to 256 words. Replay with

    iverilog -g2012 -o build/pcie_replay.vvp fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_insert_reset.sv
    vvp build/pcie_replay.vvp

With RTL from 15560fb the new regression returned FAIL (one error).
With repaired RTL it returned PASS (zero errors). The original 56-step
BMC remains a separate acceptance gate. Two existing width warnings
moved from lines 432/433 to 435/436 without message or column changes.

### Follow-up outcomes

PCIe with native arrays timed out after the repair. Frontend mem2reg
plus Bitwuzla passed BMC (56 steps, 320.64 s, sampled 840.95 MiB)
and all 17 cover statements (110.70 s, 382.99 MiB). The executable
sections match the tested build/pcie_regs.sby. Reproduce with
sby -f -d build/pcie_registers_bmc fpga/sim/pcie_insert_wrapper.sby bmc
and the corresponding cover task. No parameter or property changes.
python tools/verify.py check formal:halfband_fir and the same command
for formal:m3a_pilot_top both passed all tasks. The preflight sweep
produced 32 elaborated property inventories. The three PreflightTests
passed including rejection of an assumptions-only inventory.

# ASSUMPTION: Using Windows times as a planning proxy and 2.5x for a slow
runner, PCIe is roughly 7–18 min, M3A 2–4 min, halfband 3–7 min and atomic
1–2 min excluding installation. Re-measure on CI before release.

## Main integration bfd951e

- python tools/verify.py preflight passed 20 simulation and 14 formal targets. All 34 formal tasks produced elaborated property inventories.
- python tools/verify.py check formal:biquad_cascade_5band passed unchanged bounds with Bitwuzla, no setundef. BMC 265.03 s and 993.56 MiB, cover 30.09 s and 131.55 MiB. Preflight counted 75 assertions, six assumptions and 15 covers before backend lowering.
- # ASSUMPTION: Using measured wall time and a 2.5x slow-runner factor gives about 5–13 minutes of task execution excluding setup.
- python -m unittest tools.test_ci_plan tools.test_verify passed 21 tests in 155.944 s. python tools/check_params.py printed PARAMS OK. The additional missing-library test passed separately.
- All 14 standalone Icarus recipes with a PASS marker passed locally after moving g_cmp above its first use in tb_hb_reset.sv. These runs cover only the Icarus portions of mixed recipes.
- python tools/verify.py check --changed selected all 34 targets. Environment preflight reported ERROR for 13 Verilator targets because the Windows wheel lacks the Verilator VPI library. Remaining targets were skipped in that invocation. A separate Linux sweep is pending.

## Post-integration checks

- python tools/verify.py check formal:m3a_pilot_top passed on the merged RTL. BMC took 24.797 s and cover took 35.844 s.
- python tools/verify.py check rtl:channel_meter_and_hit_det --seed 7 passed both Icarus/cocotb XML gates (7 cases each) in addition to the reset bench.
- python tools/replay_meter_mutation.py observed the expected reset ready assertion twice at 10.001 ns with seed 7. Both isolated trials produced a failure XML and matching log.
- python -m unittest tools.test_verify.EvidenceTests tools.test_verify.RunnerTests passed five tests including missing, stale, empty and failed XML.
- python tools/verify.py validate reported 20 simulation and 14 formal targets. python tools/check_params.py returned PARAMS OK with counts 11/4/6/0.
- The local pre-push hook was enabled after confirming no active custom hook. A simulated main update was rejected with exit 1. No network push or live workflow run was performed.

Unrun after integration: full Verilator regression, remaining formal jobs
outside the named results, hardware workflow and independent Linux/cloud
verification. The Windows toolchain limitation still blocks overall acceptance.

## Channel meter solver comparison on Windows

Seed 1, parent 139399d. Ran python tools/verify.py check formal:channel_meter_and_hit_det.
Run 1798121027952525100 reached assertion step 19 and hit the 300 s wall
limit at 300.015 s. Z3 cover passed. The timeout establishes no proof.

In isolated copies of the same SBY, smtbmc --nomem bitwuzla passed BMC in
19 s and smtbmc bitwuzla with arrays passed in 82 s (SBY elapsed clocks).
Kept --nomem and selected Bitwuzla only for BMC. The registry parser accepts
that exact additional engine string. The ledger diff changes only the SBY
digest. No RTL, property, assumption, parameter, abstraction, clock,
lowering, timeout or depth changed. Reviewer sign-off remains open.

Reran the command with this diff applied to 139399d. Run 1798121425190512700
passed BMC depth 20 through step 19 in 16.50 s (112.25 MiB sampled peak).
Z3 cover depth 24 passed in 8.86 s (84.93 MiB), latest witness step 6.
Preflight counted 33 assertions, one assumption and eight covers.
This is bounded evidence. No induction result is claimed.
python tools/check_params.py returned PARAMS OK (11/4/6/0).

# ASSUMPTION: 1x to 2.5x measured task time gives 25 to 64 seconds
excluding setup on a native runner. Software emulation is outside that estimate.

## LVDS solver comparison on Windows

python -m unittest tools.test_ci_plan tools.test_verify passed 23 tests
in 162.967 s on 8e042ef before the LVDS change.

python tools/verify.py check formal:lvds_expansion_link with default seed 1
on 139399d (1798121518135964000) passed Z3 BMC in 253.53 s and induction
in 3.00 s. Cover was still searching step 45 at 643 s. An isolated
solver-only Bitwuzla experiment passed BMC, induction and cover in
12, 2 and 61 s respectively. The cover witness at step 70 exercises
link_up with a nonzero CRC error count.

The same runner command on 8e042ef plus this LVDS diff (1798122377110613700)
passed BMC depth 35 in 15.55 s, induction depth 6 in 3.53 s and cover
depth 80 in 56.77 s. All ten covers were reached. Preflight found
74 assertions and two assumptions. The existing CRC match abstraction
limits the claim to the control logic. Only the solver changed in the
executable configuration. Comments now match the pre-existing N_CH=1
and FRAME_SYMS=26 overrides. The proof ledger changes the SBY digest only.
Independent review and Linux verification remain outstanding.
python tools/check_params.py returned PARAMS OK (11/4/6/0).

# ASSUMPTION: At 1x to 2.5x measured time the three tasks should take
76 to 190 seconds excluding setup on a native runner.
