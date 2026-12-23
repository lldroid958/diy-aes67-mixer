TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

M3A_SRCS := \
  $(CURDIR)/fpga/rtl/biquad_cascade_5band.sv \
  $(CURDIR)/fpga/rtl/compressor_core.sv \
  $(CURDIR)/fpga/rtl/tdm_crossbar_router.sv \
  $(CURDIR)/fpga/rtl/m3a_pilot_top.sv

all:
	mkdir -p build
	python3 fpga/sim/gen_comp_luts.py
	COCOTB_RESULTS_FILE=build/results_m3a_32ch.xml M3A_NUM_CHANNELS=32 M3A_N_SRC=32 M3A_N_DST=32 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_pilot_top \
	  VERILOG_SOURCES="$(M3A_SRCS)" \
	  MODULE=test_tier1_m3a PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_m3a_32ch EXTRA_ARGS="+incdir+$(CURDIR)/fpga/rtl -GNUM_CHANNELS=32 -GN_SRC=32 -GN_DST=32 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_m3a_32ch.xml
