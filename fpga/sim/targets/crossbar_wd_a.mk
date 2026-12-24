TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_crossbar_wd_a.xml CROSSBAR_RAMP=4 \
	TESTCASE=test_unity_passthrough,test_bus_summing_headroom \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=tdm_crossbar_router \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/tdm_crossbar_router.sv" \
	  MODULE=test_tier1_crossbar PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_crossbar_wd_a EXTRA_ARGS="-GRAMP_SAMPLES=4 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_crossbar_wd_a.xml
