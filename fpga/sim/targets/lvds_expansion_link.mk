TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_lvds_expansion_reset.vvp \
	  fpga/rtl/lvds_expansion_link.sv fpga/sim/tb_lvds_expansion_reset.sv
	vvp build/tb_lvds_expansion_reset.vvp | tee build/tb_lvds_expansion_reset.log
	grep -q "TB_LVDS_EXPANSION_RESET: PASS" build/tb_lvds_expansion_reset.log
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_lvds.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=lvds_expansion_link \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/lvds_expansion_link.sv" \
	  MODULE=test_lvds_expansion_link PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_lvds EXTRA_ARGS="-Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_lvds.xml
