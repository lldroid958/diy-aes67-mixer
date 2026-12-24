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
