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
