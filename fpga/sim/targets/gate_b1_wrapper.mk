TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	python3 fpga/sim/gen_comp_luts.py
	iverilog -g2012 -I fpga/rtl -o build/tb_gate_b1_wrapper.vvp \
	  fpga/rtl/biquad_cascade_5band.sv fpga/rtl/compressor_core.sv \
	  fpga/rtl/tdm_crossbar_router.sv fpga/rtl/m3a_pilot_top.sv \
	  fpga/rtl/gate_b1_uart_trx.sv fpga/rtl/gate_b1_m3a_wrapper.sv \
	  fpga/sim/tb_gate_b1_wrapper.sv
	vvp build/tb_gate_b1_wrapper.vvp | tee build/tb_gate_b1_wrapper.log
	grep -q "TB_GATE_B1_WRAPPER: PASS" build/tb_gate_b1_wrapper.log
