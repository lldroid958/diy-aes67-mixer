TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	COCOTB_RESULTS_FILE=build/results_cascade.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=biquad_cascade_5band \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/biquad_cascade_5band.sv" \
	  MODULE=test_tier1_cascade PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_cascade EXTRA_ARGS="-Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_cascade.xml
	COCOTB_RESULTS_FILE=build/results_cascade_tdm.xml NUM_CHANNELS=2 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=biquad_cascade_5band \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/biquad_cascade_5band.sv" \
	  MODULE=test_tier1_cascade PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_cascade_tdm EXTRA_ARGS="-GNUM_CHANNELS=2 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_cascade_tdm.xml
