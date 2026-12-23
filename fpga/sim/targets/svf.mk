TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_svf_reset.vvp \
	  fpga/rtl/svf_tpt_band.sv fpga/sim/tb_svf_reset.sv
	vvp build/tb_svf_reset.vvp | tee build/tb_svf_reset.log
	grep -q "TB_SVF_RESET: PASS" build/tb_svf_reset.log
	COCOTB_RESULTS_FILE=build/results_svf.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=svf_tpt_band \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/svf_tpt_band.sv" \
	  MODULE=test_tier1_svf PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_svf EXTRA_ARGS="-Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_svf.xml
