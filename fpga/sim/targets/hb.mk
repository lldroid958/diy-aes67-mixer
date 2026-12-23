TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_hb_reset.vvp \
	  fpga/rtl/halfband_fir.sv fpga/sim/tb_hb_reset.sv
	vvp build/tb_hb_reset.vvp | tee build/tb_hb_reset.log
	grep -q "TB_HB_RESET: PASS" build/tb_hb_reset.log
	COCOTB_RESULTS_FILE=build/results_hb.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=halfband_fir \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/halfband_fir.sv" \
	  MODULE=test_tier1_hb PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_hb EXTRA_ARGS="-Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_hb.xml
	COCOTB_RESULTS_FILE=build/results_hb_tdm.xml NUM_CHANNELS=2 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=halfband_fir \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/halfband_fir.sv" \
	  MODULE=test_tier1_hb PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_hb_tdm EXTRA_ARGS="-GNUM_CHANNELS=2 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_hb_tdm.xml
	COCOTB_RESULTS_FILE=build/results_hb_fold.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=halfband_fir \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/halfband_fir.sv" \
	  MODULE=test_tier1_hb PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_hb_fold EXTRA_ARGS="-GSEQ_CYCLES_PER_PAIR=3 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_hb_fold.xml
