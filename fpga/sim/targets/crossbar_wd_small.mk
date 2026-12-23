TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_crossbar_wd.xml CROSSBAR_RAMP=4 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=tdm_crossbar_router \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/tdm_crossbar_router.sv" \
	  MODULE=test_tier1_crossbar PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_crossbar_wd EXTRA_ARGS="-GRAMP_SAMPLES=4 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_crossbar_wd.xml
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_crossbar_small.xml CROSSBAR_N_SRC=4 CROSSBAR_N_DST=3 CROSSBAR_RAMP=8 CROSSBAR_SEQ=3 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=tdm_crossbar_router \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/tdm_crossbar_router.sv" \
	  MODULE=test_tier1_crossbar PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_crossbar_small \
	  EXTRA_ARGS="-GN_SRC=4 -GN_DST=3 -GRAMP_SAMPLES=8 -GSEQ_CYCLES_PER_MAC=3 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_crossbar_small.xml
