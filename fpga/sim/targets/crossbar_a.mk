TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_crossbar_reset.vvp \
	  fpga/rtl/tdm_crossbar_router.sv fpga/sim/tb_crossbar_reset.sv
	vvp build/tb_crossbar_reset.vvp | tee build/tb_crossbar_reset.log
	grep -q "TB_CROSSBAR_RESET: PASS" build/tb_crossbar_reset.log
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_crossbar_a.xml \
	TESTCASE=test_unity_passthrough,test_bus_summing_headroom \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=tdm_crossbar_router \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/tdm_crossbar_router.sv" \
	  MODULE=test_tier1_crossbar PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_crossbar_a EXTRA_ARGS="-Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_crossbar_a.xml
