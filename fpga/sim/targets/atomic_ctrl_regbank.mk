TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_atomic_ctrl_regbank.vvp \
	  fpga/rtl/atomic_ctrl_regbank.sv fpga/sim/tb_atomic_ctrl_regbank.sv
	vvp build/tb_atomic_ctrl_regbank.vvp | tee build/tb_atomic_ctrl_regbank.log
	grep -q "TB_ATOMIC_CTRL_REGBANK: PASS" build/tb_atomic_ctrl_regbank.log
