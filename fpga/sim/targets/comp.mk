TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	python3 fpga/sim/gen_comp_luts.py
	iverilog -g2012 -I fpga/rtl -o build/tb_comp_reset.vvp \
	  fpga/rtl/compressor_core.sv fpga/sim/tb_comp_reset.sv
	vvp build/tb_comp_reset.vvp | tee build/tb_comp_reset.log
	grep -q "TB_COMP_RESET: PASS" build/tb_comp_reset.log
	COCOTB_RESULTS_FILE=build/results_comp.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=compressor_core \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/compressor_core.sv" \
	  MODULE=test_tier1_comp PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_comp EXTRA_ARGS="+incdir+$(CURDIR)/fpga/rtl -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_comp.xml
